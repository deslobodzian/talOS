"""Tests bundle_builder.py's Python node runfiles staging, path traversal
confinement, shared Python runtime deduplication, wheel stripping, and ELF
libpython stripping."""

import importlib.util
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles
from talOS.build.bundle_builder_test_support import (
    BundleBuilderTestCase,
    HARDWARE_NODE,
    RUNTIME,
    RUNTIME_DIR,
    node,
    put,
    put_bytes,
)


def make_elf(needed=(), *, bits=64, endian="<", e_type=3, vaddr_base=0x400000):
    """Builds a minimal valid ELF32/ELF64 image with PT_LOAD + PT_DYNAMIC
    listing `needed` as DT_NEEDED entries (or an ET_REL object with no
    program headers when e_type == 1)."""
    ei_class = 2 if bits == 64 else 1
    ei_data = 1 if endian == "<" else 2
    ident = b"\x7fELF" + bytes([ei_class, ei_data, 1]) + b"\x00" * 9
    ehdr_size = 64 if bits == 64 else 52
    phentsize = 56 if bits == 64 else 32
    if e_type == 1:
        if bits == 64:
            hdr = struct.pack(endian + "HHIQQQIHHHHHH",
                              e_type, 62, 1, 0, 0, 0, 0, ehdr_size, 0, 0, 0, 0, 0)
        else:
            hdr = struct.pack(endian + "HHIIIIIHHHHHH",
                              e_type, 3, 1, 0, 0, 0, 0, ehdr_size, 0, 0, 0, 0, 0)
        return ident + hdr

    dynstr = bytearray(b"\x00")
    offsets = []
    for name in needed:
        offsets.append(len(dynstr))
        dynstr.extend(name.encode("utf-8") + b"\x00")

    phoff = ehdr_size
    phnum = 2
    dyn_off = phoff + phnum * phentsize
    dyn_entry_size = 16 if bits == 64 else 8
    dyn_entries = [(1, off) for off in offsets]  # DT_NEEDED
    dyn_entries.append((5, 0))   # DT_STRTAB placeholder
    dyn_entries.append((10, len(dynstr)))  # DT_STRSZ
    dyn_entries.append((0, 0))   # DT_NULL
    dyn_size = len(dyn_entries) * dyn_entry_size
    dynstr_off = dyn_off + dyn_size
    dyn_entries[-3] = (5, vaddr_base + dynstr_off)
    total = dynstr_off + len(dynstr)

    if bits == 64:
        hdr = struct.pack(endian + "HHIQQQIHHHHHH",
                          e_type, 62, 1, 0, phoff, 0, 0,
                          ehdr_size, phentsize, phnum, 0, 0, 0)
        ph_load = struct.pack(endian + "IIQQQQQQ",
                              1, 5, 0, vaddr_base, vaddr_base, total, total, 0x1000)
        ph_dyn = struct.pack(endian + "IIQQQQQQ",
                             2, 6, dyn_off, vaddr_base + dyn_off,
                             vaddr_base + dyn_off, dyn_size, dyn_size, 8)
        dyn_bytes = b"".join(struct.pack(endian + "qQ", t, v)
                             for t, v in dyn_entries)
    else:
        hdr = struct.pack(endian + "HHIIIIIHHHHHH",
                          e_type, 3, 1, 0, phoff, 0, 0,
                          ehdr_size, phentsize, phnum, 0, 0, 0)
        ph_load = struct.pack(endian + "IIIIIIII",
                              1, 0, vaddr_base, vaddr_base, total, total, 5, 0x1000)
        ph_dyn = struct.pack(endian + "IIIIIIII",
                             2, dyn_off, vaddr_base + dyn_off,
                             vaddr_base + dyn_off, dyn_size, dyn_size, 6, 4)
        dyn_bytes = b"".join(struct.pack(endian + "iI", t, v)
                             for t, v in dyn_entries)
    return ident + hdr + ph_load + ph_dyn + dyn_bytes + bytes(dynstr)


class BundleBuilderPythonRuntimeTest(BundleBuilderTestCase):
    def test_runfiles_the_bundle_cannot_hold_fail(self):
        # A Python node imports from its runfiles only on the robot. A link
        # Bazel left unresolved (a py_binary venv's bin/python3) points into
        # the runfiles tree, so what it names must be in the bundle.
        interpreter = "rules_python++python+python_3_11/bin/python3"
        venv_python = "_main/py/_node_bin.venv/bin/python3"
        gone = "_main/py/gone.py"
        for staged, problem in (((venv_python,), venv_python),
                                ((gone,), gone)):
            with self.subTest(staged=staged), tempfile.TemporaryDirectory() as tmp:
                put(os.path.join(tmp, "src", "python3"), "")
                # Up from the venv's bin/ to the runfiles root, as Bazel
                # declares it; from src/venv/bin it resolves nowhere.
                link = os.path.join(tmp, "src", "venv", "bin", "python3")
                os.makedirs(os.path.dirname(link))
                os.symlink("../../../../" + interpreter, link)
                sources = {interpreter: os.path.join(tmp, "src", "python3"),
                           venv_python: link,
                           gone: os.path.join(tmp, "src", "gone.py")}
                py = dict(node(tmp, "py"), language="python", runfiles=[
                    {"src_path": sources[rel], "rf_rel": rel} for rel in staged])
                proc = self.assemble(tmp, {"c/robot.toml": "[robot]\n"},
                                     [node(tmp, "hardware_node", HARDWARE_NODE), py],
                                     ["//py:node"])
                self.assertNotEqual(proc.returncode, 0)
                self.assertIn(problem, proc.stderr)

    # Runfile links, runfile relative paths, and config files
    # using parent-directory segments must fail closed instead of reading or
    # writing outside the bundle or config/.
    def test_parent_traversal_in_runfiles_and_config_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            secret = os.path.join(tmp, "outside_secret.txt")
            put(secret, "host-secret\n")
            link = os.path.join(tmp, "src", "venv", "bin", "escape")
            os.makedirs(os.path.dirname(link))
            # 4 segments up out of _main/py/_node_bin.venv/bin, plus 3 up out
            # of out/bin/py.runfiles to tmp/outside_secret.txt.
            os.symlink("../../../../../../../outside_secret.txt", link)
            py = dict(node(tmp, "py"), language="python", runfiles=[
                {"src_path": link,
                 "rf_rel": "_main/py/_node_bin.venv/bin/escape"}])
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//py:node"])
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertFalse(os.path.exists(os.path.join(
                tmp, "out", "bin", "py.runfiles", "_main", "py",
                "_node_bin.venv", "bin", "escape")))

        with tempfile.TemporaryDirectory() as tmp:
            src_file = os.path.join(tmp, "src", "escaped.py")
            put(src_file, "x = 1\n")
            py = dict(node(tmp, "py"), language="python", runfiles=[
                {"src_path": src_file, "rf_rel": "../../escaped.py"}])
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//py:node"])
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertFalse(os.path.exists(os.path.join(tmp, "out", "escaped.py")))

        with tempfile.TemporaryDirectory() as tmp:
            cfg = os.path.join(tmp, "src", "robot.toml")
            ext = os.path.join(tmp, "ext", "defaults.toml")
            put(cfg, "[robot]\n")
            put(ext, "[subsystem]\n")
            launcher = os.path.join(tmp, "src", "launcher")
            put(launcher, "")
            spec = os.path.join(tmp, "spec.json")
            with open(spec, "w", encoding="utf-8") as f:
                json.dump({
                    "launcher_path": launcher,
                    "config": {"src_path": cfg, "short_path": "robot.toml"},
                    "config_files": [{"src_path": ext,
                                      "short_path": "../ext/defaults.toml"}],
                    "nodes": [node(tmp, "hardware_node", HARDWARE_NODE)],
                    "default_hardware_node": HARDWARE_NODE,
                    "studio": None,
                }, f)
            resolved = os.path.join(tmp, "resolved.json")
            with open(resolved, "w", encoding="utf-8") as f:
                json.dump({"nodes": [], "effective": {"robot": {}}}, f)
            builder = runfiles.Create().Rlocation(
                "_main/talOS/build/bundle_builder.py")
            proc = subprocess.run(
                [sys.executable, builder, "--spec", spec, "--resolved",
                 resolved, "--out", os.path.join(tmp, "out")],
                capture_output=True, text=True)
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertFalse(
                os.path.exists(os.path.join(tmp, "out", "ext", "defaults.toml")))

    # REQ-OPS-48
    def test_a_bundle_restored_from_a_cache_runs_its_python_nodes(self):
        # A bundle is a tree artifact, and Bazel may hand one back from its
        # disk or remote cache with each symlink inside it replaced by a copy
        # of its target (a `bazel test` that restores the bundle as a test's
        # input did). The venv's bin/python3, a link to the
        # bundled interpreter, then became a copy that looks for its standard
        # library beside itself, and every Python node died at start with
        # "No module named 'encodings'". The bundle must run the same whether
        # built or restored: it holds no symlink, and the venv's interpreter,
        # run from a copy that dereferences every link, finds its library.
        interpreter = "rules_python++python+python_3_11/bin/python3"
        stdlib = "rules_python++python+python_3_11/lib/python3.11/encodings/__init__.py"
        venv_python = "_main/py/_node_bin.venv/bin/python3"
        with tempfile.TemporaryDirectory() as tmp:
            # As CPython does, the stand-in resolves its own links and looks
            # for its library from where its file is.
            real = os.path.join(tmp, "src", "python3")
            put(real, '#!/bin/sh\nhome="$(dirname "$(realpath "$0")")/.."\n'
                'test -d "$home/lib/python3.11/encodings" || {\n'
                '  echo "No module named encodings" >&2; exit 1; }\n'
                'echo "ran $*"\n')
            os.chmod(real, 0o755)
            put(os.path.join(tmp, "src", "encodings.py"), "")
            # Up from the venv's bin/ to the runfiles root, as Bazel
            # declares it; from src/venv/bin it resolves nowhere.
            link = os.path.join(tmp, "src", "venv", "bin", "python3")
            os.makedirs(os.path.dirname(link))
            os.symlink("../../../../" + interpreter, link)
            py = dict(node(tmp, "py"), language="python", runfiles=[
                {"src_path": real, "rf_rel": interpreter},
                {"src_path": os.path.join(tmp, "src", "encodings.py"),
                 "rf_rel": stdlib},
                {"src_path": link, "rf_rel": venv_python}])
            proc = self.assemble(tmp, {"c/robot.toml": "[robot]\n"},
                                 [node(tmp, "hardware_node", HARDWARE_NODE), py],
                                 ["//py:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            built = os.path.join(tmp, "out")
            links = [os.path.relpath(os.path.join(parent, name), built)
                     for parent, dirs, files in os.walk(built)
                     for name in dirs + files
                     if os.path.islink(os.path.join(parent, name))]
            self.assertEqual(links, [])
            restored = os.path.join(tmp, "restored")
            shutil.copytree(built, restored, symlinks=False)
            for tree in (built, restored):
                with self.subTest(tree=os.path.basename(tree)):
                    run = subprocess.run(
                        [os.path.join(tree, "bin", "py.runfiles", venv_python),
                         "-c", "pass"],
                        capture_output=True, text=True, timeout=60)
                    self.assertEqual((run.returncode, run.stdout),
                                     (0, "ran -c pass\n"), run.stderr)

    def python_nodes(self, tmp, interpreters):
        """Specs of Python nodes, one per {name: interpreter text}, each
        carrying the runtime repository RUNTIME as rules_python's runfiles
        do: the interpreter as bin/python3 and again, as copies, under its
        other names, its standard library, and a venv whose bin/python3 is a
        link Bazel declared to it."""
        venv_python = "_main/{0}/_node_bin.venv/bin/python3"
        specs = []
        for name, text in interpreters.items():
            src = os.path.join(tmp, "src", name)
            real = os.path.join(src, "python3")
            put(real, text)
            os.chmod(real, 0o755)
            put(os.path.join(src, "encodings.py"), "")
            link = os.path.join(src, "venv", "bin", "python3")
            os.makedirs(os.path.dirname(link))
            os.symlink("../../../../" + RUNTIME + "/bin/python3", link)
            rf = [{"src_path": real, "rf_rel": f"{RUNTIME}/bin/{alias}"}
                  for alias in ("python", "python3", "python3.11")]
            rf += [{"src_path": os.path.join(src, "encodings.py"),
                    "rf_rel": RUNTIME + "/lib/python3.11/encodings/__init__.py"},
                   {"src_path": link, "rf_rel": venv_python.format(name)}]
            specs.append(dict(node(tmp, name, f"//{name}:node"),
                              language="python", runfiles=rf))
        return specs

    # REQ-OPS-48
    def test_python_nodes_share_one_interpreter(self):
        # Each Python node's runfiles carry the whole interpreter (rules_python
        # copies it under python, python3 and python3.11): a 52 MB file six
        # times over for two nodes, most of a 749 MB bundle copied to the
        # robot on every deploy. The bundle holds its bytes once, and each
        # node's venv runs that file in the built tree.
        interpreter = ('#!/bin/sh\nhome="$(dirname "$(realpath "$0")")/.."\n'
                       'test -d "$home/lib/python3.11/encodings" || {\n'
                       '  echo "No module named encodings" >&2; exit 1; }\n'
                       'echo "ran $$ $0"\n')
        with tempfile.TemporaryDirectory() as tmp:
            nodes = self.python_nodes(tmp, {"a": interpreter, "b": interpreter})
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE)] + nodes,
                ["//a:node", "//b:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            built = os.path.join(tmp, "out")
            held = []
            for parent, _, files in os.walk(built):
                for name in files:
                    path = os.path.join(parent, name)
                    with open(path, encoding="utf-8", errors="replace") as f:
                        if f.read() == interpreter:
                            held.append(os.path.relpath(path, built))
            self.assertEqual(held, [RUNTIME_DIR + "/" + RUNTIME + "/bin/python3"])
            for name in ("a", "b"):
                venv = os.path.join(built, "bin", f"{name}.runfiles", "_main",
                                    name, "_node_bin.venv", "bin", "python3")
                with self.subTest(node=name):
                    run = subprocess.Popen([venv], stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, text=True)
                    out, err = run.communicate(timeout=60)
                    self.assertEqual(run.returncode, 0, err)
                    _, pid_str, exe_path = out.strip().split(" ", 2)
                    # The venv wrapper execs the interpreter in place.
                    self.assertEqual(int(pid_str), run.pid, out)
                    self.assertEqual(
                        os.path.realpath(exe_path),
                        os.path.realpath(os.path.join(built, held[0])))

    # REQ-OPS-48
    def test_a_runtime_no_venv_link_selects_fails(self):
        # A runtime repository a venv link selects is staged once, in
        # python/. One that no link selects (a venv built without its
        # declared symlink) was staged whole inside the node's runfiles
        # again: the build passed and the bundle grew by the runtime, 242 MB
        # per node.
        with tempfile.TemporaryDirectory() as tmp:
            (py,) = self.python_nodes(tmp, {"a": "#!/bin/sh\n"})
            py["runfiles"] = [rf for rf in py["runfiles"]
                              if not rf["rf_rel"].startswith("_main/")]
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//a:node"])
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("node 'a'", proc.stderr)
            self.assertIn(RUNTIME, proc.stderr)
            self.assertIn("no venv link", proc.stderr)

    # REQ-OPS-48
    def test_two_different_runtimes_under_one_name_fail(self):
        # One runtime directory serves every node, so two nodes that carry
        # different interpreters under one repository name cannot share it.
        with tempfile.TemporaryDirectory() as tmp:
            nodes = self.python_nodes(tmp, {"a": "#!/bin/sh\necho 3.11.1\n",
                                            "b": "#!/bin/sh\necho 3.11.2\n"})
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE)] + nodes,
                ["//a:node", "//b:node"])
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn(RUNTIME, proc.stderr)
            self.assertIn("'a'", proc.stderr)

    def test_strips_test_only_wheels_from_python_node_runfiles(self):
        # gtsam's wheel metadata pulls in pytest and its four dependencies
        # (pluggy, iniconfig, pygments, packaging) as test-only wheels (~7 MB).
        # The bundler strips those external site-packages wheel directories while
        # keeping real wheels (including numpy/_pytesttester.py), runtime files,
        # and any user code under _main/.
        with tempfile.TemporaryDirectory() as tmp:
            (py,) = self.python_nodes(tmp, {"a": "#!/bin/sh\n"})
            stripped = (
                "rules_python++pip+pypi_311_pytest_py3_none_any_07acdcf8/site-packages/pytest/__init__.py",
                "rules_python++pip+pypi_311_pytest_py3_none_any_07acdcf8/site-packages/_pytest/main.py",
                "rules_python++pip+pypi_311_pytest_py3_none_any_07acdcf8/site-packages/py.py",
                "rules_python++pip+pypi_311_pytest_py3_none_any_07acdcf8/site-packages/pytest-9.2.0.dist-info/METADATA",
                "rules_python++pip+pypi_311_pluggy_py3_none_any_7dd7b0d8/site-packages/pluggy/__init__.py",
                "rules_python++pip+pypi_311_pluggy_py3_none_any_7dd7b0d8/site-packages/pluggy-1.7.0.dist-info/METADATA",
                "rules_python++pip+pypi_311_iniconfig_py3_none_any_9121e2c1/site-packages/iniconfig/__init__.py",
                "rules_python++pip+pypi_311_iniconfig_py3_none_any_9121e2c1/site-packages/iniconfig-2.3.1.dist-info/METADATA",
                "rules_python++pip+pypi_311_pygments_py3_none_any_2363c69b/site-packages/pygments/__init__.py",
                "rules_python++pip+pypi_311_pygments_py3_none_any_2363c69b/site-packages/pygments-2.21.0.dist-info/METADATA",
                "rules_python++pip+pypi_311_packaging_py3_none_any_d7193f7c/site-packages/packaging/__init__.py",
                "rules_python++pip+pypi_311_packaging_py3_none_any_d7193f7c/site-packages/packaging-26.3.dist-info/METADATA",
            )
            kept_in_runfiles = (
                "rules_python++pip+pypi_311_gtsam_cp311_manylinux/site-packages/gtsam/__init__.py",
                "rules_python++pip+pypi_311_numpy_cp311_manylinux/site-packages/numpy/_pytesttester.py",
                "_main/packaging/node.py",
                "_main/site-packages/pytest/user_code.py",
            )
            kept_in_runtime = (
                RUNTIME + "/lib/python3.11/site-packages/pip/_vendor/packaging/__init__.py",
            )
            for idx, rf_rel in enumerate(stripped + kept_in_runfiles + kept_in_runtime):
                src = os.path.join(tmp, "src", "extra", f"f{idx}.py")
                put(src, f"# {rf_rel}\n")
                py["runfiles"].append({"src_path": src, "rf_rel": rf_rel})
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//a:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            built = os.path.join(tmp, "out")
            rf_root = os.path.join(built, "bin", "a.runfiles")
            for rf_rel in stripped:
                self.assertFalse(
                    os.path.exists(os.path.join(rf_root, rf_rel)),
                    f"test-only wheel file was not stripped: {rf_rel}")
            for rf_rel in kept_in_runfiles:
                self.assertTrue(
                    os.path.isfile(os.path.join(rf_root, rf_rel)),
                    f"non-test runfile was stripped: {rf_rel}")
            for rf_rel in kept_in_runtime:
                self.assertTrue(
                    os.path.isfile(os.path.join(built, RUNTIME_DIR, rf_rel)),
                    f"runtime file was stripped: {rf_rel}")

    def _elf_python_node(self, tmp, interpreter_bytes, extra_runfiles=()):
        """Builds a single Python node spec whose bundled interpreter carries
        `interpreter_bytes` (under python, python3 and python3.11) plus
        libpython3.11.so.1.0, libpython3.so (which itself needs
        libpython3.11.so.1.0), and libother.so in the runtime's lib/."""
        src = os.path.join(tmp, "src", "py")
        real = os.path.join(src, "python3")
        put_bytes(real, interpreter_bytes)
        os.chmod(real, 0o755)
        put(os.path.join(src, "encodings.py"), "")
        link = os.path.join(src, "venv", "bin", "python3")
        os.makedirs(os.path.dirname(link))
        os.symlink("../../../../" + RUNTIME + "/bin/python3", link)
        libpy11 = os.path.join(src, "libpython3.11.so.1.0")
        put_bytes(libpy11, make_elf(["libc.so.6"]))
        os.chmod(libpy11, 0o755)
        libpy3 = os.path.join(src, "libpython3.so")
        put_bytes(libpy3, make_elf(["$ORIGIN/../lib/libpython3.11.so.1.0"]))
        os.chmod(libpy3, 0o755)
        libother = os.path.join(src, "libother.so")
        put_bytes(libother, make_elf(["libc.so.6"]))
        os.chmod(libother, 0o755)
        rf = [{"src_path": real, "rf_rel": f"{RUNTIME}/bin/{alias}"}
              for alias in ("python", "python3", "python3.11")]
        rf += [
            {"src_path": os.path.join(src, "encodings.py"),
             "rf_rel": f"{RUNTIME}/lib/python3.11/encodings/__init__.py"},
            {"src_path": libpy11,
             "rf_rel": f"{RUNTIME}/lib/libpython3.11.so.1.0"},
            {"src_path": libpy3,
             "rf_rel": f"{RUNTIME}/lib/libpython3.so"},
            {"src_path": libother,
             "rf_rel": f"{RUNTIME}/lib/libother.so"},
            {"src_path": link,
             "rf_rel": "_main/a/_node_bin.venv/bin/python3"},
        ]
        for idx, (rf_rel, data) in enumerate(extra_runfiles):
            p = os.path.join(src, f"extra_{idx}")
            put_bytes(p, data)
            rf.append({"src_path": p, "rf_rel": rf_rel})
        return dict(node(tmp, "a", "//a:node"), language="python", runfiles=rf)

    def test_strips_unused_libpython_shared_libs_when_statically_linked(self):
        # On Linux, rules_python's python3 binary statically links libpython
        # (no libpython* in DT_NEEDED) yet ships a 51 MB libpython3.11.so.1.0
        # and libpython3.so beside it. When neither python3 nor any other ELF
        # file in the bundle needs libpython*, the bundler omits them while
        # keeping unrelated runtime and extension .so files.
        with tempfile.TemporaryDirectory() as tmp:
            py = self._elf_python_node(
                tmp, make_elf(["libpthread.so.0", "libc.so.6"]),
                extra_runfiles=[(
                    "wheel/site-packages/pkg/_ext.cpython-311.so",
                    make_elf(["libc.so.6", "libm.so.6"]),
                )])
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//a:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            built = os.path.join(tmp, "out")
            rt_lib = os.path.join(built, RUNTIME_DIR, RUNTIME, "lib")
            self.assertFalse(os.path.exists(
                os.path.join(rt_lib, "libpython3.11.so.1.0")))
            self.assertFalse(os.path.exists(
                os.path.join(rt_lib, "libpython3.so")))
            self.assertTrue(os.path.isfile(
                os.path.join(rt_lib, "libother.so")))
            self.assertTrue(os.path.isfile(os.path.join(
                built, "bin", "a.runfiles",
                "wheel/site-packages/pkg/_ext.cpython-311.so")))
            # Interpreter copies are still aliased after stripping.
            with open(os.path.join(built, RUNTIME_DIR, RUNTIME, "bin",
                                   "python3.11"), "rb") as f:
                self.assertTrue(f.read(2) == b"#!")

    def test_keeps_libpython_when_needed_or_non_elf_or_corrupt_elf(self):
        # Fail-closed safety checks: keep libpython3*.so* whenever python3
        # itself links libpython, any extension or shared library in the bundle
        # links libpython, the runtime is non-ELF (macOS Mach-O + .dylib), or
        # any ELF file in the bundle cannot be parsed.
        macho = b"\xcf\xfa\xed\xfe" + b"\x00" * 60
        cases = (
            ("dynamic python3",
             make_elf(["$ORIGIN/../lib/libpython3.11.so.1.0", "libc.so.6"]),
             (), (), True),
            ("wheel needs libpython3.so",
             make_elf(["libc.so.6"]),
             [("wheel/site-packages/abi3/_ext.abi3.so",
               make_elf(["libpython3.so", "libc.so.6"]))],
             (), True),
            ("cpp shared_lib needs libpython",
             make_elf(["libc.so.6"]),
             (), [("libembed.so", make_elf(["libpython3.11.so.1.0"]))], True),
            ("macos macho and dylib",
             macho,
             [(f"{RUNTIME}/lib/libpython3.11.dylib", macho)],
             (), True),
            ("corrupt elf fails closed",
             make_elf(["libc.so.6"]),
             [("wheel/site-packages/pkg/bad.so", b"\x7fELF\x02\x01\x01")],
             (), True),
        )
        for label, interp, extra_rf, cpp_libs, kept in cases:
            with self.subTest(label), tempfile.TemporaryDirectory() as tmp:
                py = self._elf_python_node(tmp, interp, extra_rf)
                hw = node(tmp, "hardware_node", HARDWARE_NODE)
                for lib_name, lib_bytes in cpp_libs:
                    p = os.path.join(tmp, "src", "solib", lib_name)
                    put_bytes(p, lib_bytes)
                    hw["shared_libs"].append({"src_path": p, "name": lib_name})
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"}, [hw, py], ["//a:node"])
                self.assertEqual(proc.returncode, 0, proc.stderr)
                rt_lib = os.path.join(tmp, "out", RUNTIME_DIR, RUNTIME, "lib")
                self.assertEqual(
                    os.path.isfile(os.path.join(rt_lib, "libpython3.11.so.1.0")),
                    kept, label)
                self.assertEqual(
                    os.path.isfile(os.path.join(rt_lib, "libpython3.so")),
                    kept, label)
                if label == "macos macho and dylib":
                    self.assertTrue(os.path.isfile(
                        os.path.join(rt_lib, "libpython3.11.dylib")))

    def test_elf_needed_libraries_parses_formats_and_fails_closed(self):
        builder_path = runfiles.Create().Rlocation(
            "_main/talOS/build/bundle_builder.py")
        spec = importlib.util.spec_from_file_location(
            "bundle_builder", builder_path)
        bb = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bb)
        with tempfile.TemporaryDirectory() as tmp:
            p64 = os.path.join(tmp, "e64")
            put_bytes(p64, make_elf(["libc.so.6", "libm.so.6"], bits=64, endian="<"))
            self.assertEqual(bb.elf_needed_libraries(p64), ["libc.so.6", "libm.so.6"])

            p32 = os.path.join(tmp, "e32be")
            put_bytes(p32, make_elf(["libpython3.so"], bits=32, endian=">"))
            self.assertEqual(bb.elf_needed_libraries(p32), ["libpython3.so"])

            prel = os.path.join(tmp, "obj.o")
            put_bytes(prel, make_elf(e_type=1))
            self.assertEqual(bb.elf_needed_libraries(prel), [])

            ptext = os.path.join(tmp, "script.sh")
            put(ptext, "#!/bin/sh\n")
            self.assertIsNone(bb.elf_needed_libraries(ptext))

            pbad = os.path.join(tmp, "bad.elf")
            put_bytes(pbad, b"\x7fELF" + b"\x00" * 12)
            with self.assertRaises(bb.ElfParseError):
                bb.elf_needed_libraries(pbad)

            # Corrupt ELF with zero-length PT_DYNAMIC must fail closed.
            valid = bytearray(make_elf(["libc.so.6"], bits=64, endian="<"))
            # Second program header (index 1, offset 64 + 56 = 120) is PT_DYNAMIC;
            # p_filesz is at +32 within the 56-byte Elf64_Phdr.
            pzero = os.path.join(tmp, "zero_dyn.elf")
            z = bytearray(valid)
            z[64 + 56 + 32 : 64 + 56 + 40] = (0).to_bytes(8, "little")
            put_bytes(pzero, bytes(z))
            with self.assertRaises(bb.ElfParseError):
                bb.elf_needed_libraries(pzero)

            # Truncated PT_DYNAMIC without DT_NULL terminator must fail closed.
            pnoterm = os.path.join(tmp, "noterm_dyn.elf")
            nt = bytearray(valid)
            # Shrink PT_DYNAMIC p_filesz to 16 bytes (1 entry, before DT_NULL).
            nt[64 + 56 + 32 : 64 + 56 + 40] = (16).to_bytes(8, "little")
            put_bytes(pnoterm, bytes(nt))
            with self.assertRaises(bb.ElfParseError):
                bb.elf_needed_libraries(pnoterm)

    # REQ-OPS-48: Python nodes' repo_mapping_manifest passed in the
    # node spec is staged to both bin/<name>.runfiles/_repo_mapping and
    # bin/<name>.repo_mapping, so the node resolves its runfiles from wherever
    # the bundle is installed, and a missing repo_mapping fails closed.
    def test_python_node_stages_repo_mapping_from_spec(self):
        with tempfile.TemporaryDirectory() as tmp:
            (py,) = self.python_nodes(tmp, {"a": "#!/bin/sh\n"})
            rm_src = os.path.join(tmp, "src", "a.repo_mapping")
            rm_text = ",my_talos,talos+\n,wrist,wrist+\n"
            put(rm_src, rm_text)
            py["repo_mapping"] = rm_src
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//a:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            out = os.path.join(tmp, "out")
            for rel in (os.path.join("bin", "a.runfiles", "_repo_mapping"),
                        os.path.join("bin", "a.repo_mapping")):
                staged = os.path.join(out, rel)
                self.assertTrue(os.path.isfile(staged), rel)
                with open(staged, encoding="utf-8") as f:
                    self.assertEqual(f.read(), rm_text)

        with tempfile.TemporaryDirectory() as tmp:
            (py,) = self.python_nodes(tmp, {"a": "#!/bin/sh\n"})
            py["repo_mapping"] = os.path.join(tmp, "src", "missing.repo_mapping")
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py], ["//a:node"])
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("repo_mapping", proc.stderr)

    # REQ-OPS-48: unresolved symlinks inside a Python runtime repo stage once
    # under python/<runtime>/ (deduplicated, failing closed on conflict), and
    # only executable bin/ targets of external links enter `interpreters` so
    # non-executable links do not disable libpython stripping and lib/ .so
    # links cannot cause alias_interpreter_copies to overwrite .so files.
    def test_runtime_symlink_staging_and_interpreter_collection(self):
        with tempfile.TemporaryDirectory() as tmp:
            py_a = self._elf_python_node(tmp, make_elf(["libc.so.6"]))
            src_a = os.path.join(tmp, "src", "py")

            # Byte-identical sibling of libother.so in runtime lib/: if
            # libother.so were added to `interpreters`, alias_interpreter_copies
            # would overwrite libother_dup.so with a #!/bin/sh script!
            libother_dup = os.path.join(src_a, "libother_dup.so")
            with open(os.path.join(src_a, "libother.so"), "rb") as f:
                libother_bytes = f.read()
            put_bytes(libother_dup, libother_bytes)
            os.chmod(libother_dup, 0o755)
            py_a["runfiles"].append({
                "src_path": libother_dup,
                "rf_rel": f"{RUNTIME}/lib/libother_dup.so",
            })

            # Non-executable runtime data file + external symlink to it.
            note_file = os.path.join(src_a, "note.txt")
            put(note_file, "runtime note\n")
            py_a["runfiles"].append({
                "src_path": note_file,
                "rf_rel": f"{RUNTIME}/lib/note.txt",
            })
            ext_note_link = os.path.join(src_a, "links", "note.txt")
            os.makedirs(os.path.dirname(ext_note_link), exist_ok=True)
            os.symlink(f"../../{RUNTIME}/lib/note.txt", ext_note_link)
            py_a["runfiles"].append({
                "src_path": ext_note_link,
                "rf_rel": "_main/a/note.txt",
            })

            # External symlink to executable lib/libother.so.
            ext_so_link = os.path.join(src_a, "links", "libother.so")
            os.symlink(f"../../{RUNTIME}/lib/libother.so", ext_so_link)
            py_a["runfiles"].append({
                "src_path": ext_so_link,
                "rf_rel": "_main/a/libother.so",
            })

            # Unresolved symlink inside the runtime repository itself.
            rt_link = os.path.join(src_a, "links", "libother.so.1")
            os.symlink("libother.so", rt_link)
            py_a["runfiles"].append({
                "src_path": rt_link,
                "rf_rel": f"{RUNTIME}/lib/libother.so.1",
            })

            # Second Python node sharing the exact same runtime + runtime link.
            py_b = dict(node(tmp, "b", "//b:node"), language="python",
                        runfiles=list(py_a["runfiles"]))
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py_a, py_b],
                ["//a:node", "//b:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            built = os.path.join(tmp, "out")
            rt_lib = os.path.join(built, RUNTIME_DIR, RUNTIME, "lib")

            # Runtime-owned symlink landed in shared python/<runtime>/lib/,
            # NOT inside either node's runfiles tree.
            self.assertTrue(os.path.isfile(os.path.join(rt_lib, "libother.so.1")))
            self.assertFalse(os.path.exists(os.path.join(
                built, "bin", "a.runfiles", RUNTIME, "lib", "libother.so.1")))
            self.assertFalse(os.path.exists(os.path.join(
                built, "bin", "b.runfiles", RUNTIME, "lib", "libother.so.1")))

            # Non-executable external link into runtime did NOT disable
            # strip_unused_libpython.
            self.assertFalse(os.path.exists(
                os.path.join(rt_lib, "libpython3.11.so.1.0")))
            self.assertFalse(os.path.exists(
                os.path.join(rt_lib, "libpython3.so")))

            # Executable .so link in lib/ was NOT treated as an interpreter:
            # byte-identical sibling libother_dup.so kept its ELF bytes rather
            # than being overwritten by an exec script.
            with open(os.path.join(rt_lib, "libother_dup.so"), "rb") as f:
                self.assertEqual(f.read(), libother_bytes)

        # Conflicting runtime symlinks across two nodes must fail closed.
        with tempfile.TemporaryDirectory() as tmp:
            py_a = self._elf_python_node(tmp, make_elf(["libc.so.6"]))
            src_a = os.path.join(tmp, "src", "py")
            note_a = os.path.join(src_a, "note_a.txt")
            note_b = os.path.join(src_a, "note_b.txt")
            put(note_a, "a\n")
            put(note_b, "b\n")
            link_a = os.path.join(src_a, "link_a")
            link_b = os.path.join(src_a, "link_b")
            os.symlink("note_a.txt", link_a)
            os.symlink("note_b.txt", link_b)
            shared_extra = [
                {"src_path": note_a, "rf_rel": f"{RUNTIME}/lib/note_a.txt"},
                {"src_path": note_b, "rf_rel": f"{RUNTIME}/lib/note_b.txt"},
            ]
            py_a["runfiles"] = list(py_a["runfiles"]) + shared_extra + [
                {"src_path": link_a, "rf_rel": f"{RUNTIME}/lib/active.txt"},
            ]
            py_b = dict(node(tmp, "b", "//b:node"), language="python",
                        runfiles=list(py_a["runfiles"][:-1]) + [
                            {"src_path": link_b,
                             "rf_rel": f"{RUNTIME}/lib/active.txt"},
                        ])
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), py_a, py_b],
                ["//a:node", "//b:node"])
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("active.txt", proc.stderr)


if __name__ == "__main__":
    unittest.main()
