"""Installed relocation bundle: config relocation, native wheels, and lib/ rpath.

The subject is `:relocation_bundle`, a test-only bundle whose config reaches
its files through `include`, a parent-directory `defaults`, a custom `path`
and an entry `node`, and adds:
- a Python node importing numpy, gtsam and robotpy-wpimath (the bench robot's
  own nodes import no native wheel, and no other talOS target loads the gtsam
  and robotpy-wpimath talOS pins for robot repositories), whose extension
  modules and bundled libraries must load from the installed files and nowhere
  else; and
- a C++ node whose binary links a shared library dynamically, which the
  installed node must map from the bundle's own `lib/` (the bench robot's C++
  nodes link statically, so no other bundle has a `lib/`)."""

import glob
import json
import os
import signal
import subprocess
import sys
import unittest

from bench.main_processor.bundle_test_support import (
    CLEAN_ENV,
    assert_bundle_holds_no_symlinks,
    assert_installed_bundle_describes,
    assert_single_python_interpreter,
    python_venvs,
)

BUNDLE = "bench/main_processor/relocation_bundle"

# Python nodes whose bundle holds native wheels, and the modules of them
# that must load from the installed files: each package, and the extension
# module that links the libraries the wheel bundles (gtsam.libs/) or its
# robotpy-native wheel holds (native/wpimath/, native/wpiutil/). On Linux
# and macOS each module's first name must also name a mapped file.
NATIVE_IMPORTS = {
    "native_wheel": ("numpy", "numpy._core._multiarray_umath",
                     "gtsam", "gtsam.gtsam",
                     "wpimath.geometry", "wpimath.geometry._geometry",
                     "wpiutil._wpiutil"),
}

# Run by a node's venv interpreter: adds the site-packages directory it is
# given, imports each module named after it and prints, as JSON, the real
# path of each module's file and (on Linux from /proc/self/maps, on macOS
# from _dyld_get_image_name) of every mapped file whose path names one of
# their packages.
IMPORT_PROBE = """
import ctypes, importlib, json, os, site, sys
site.addsitedir(sys.argv[1])
modules = sys.argv[2:]
files = [os.path.realpath(importlib.import_module(m).__file__)
         for m in modules]
roots = {m.split(".")[0] for m in modules}
mapped = set()
if os.path.exists("/proc/self/maps"):
    with open("/proc/self/maps") as maps:
        for line in maps:
            fields = line.split(maxsplit=5)
            path = fields[5].strip() if len(fields) == 6 else ""
            if path.startswith("/") and any(r in path for r in roots):
                mapped.add(os.path.realpath(path))
elif sys.platform == "darwin":
    lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
    lib._dyld_image_count.argtypes = []
    lib._dyld_image_count.restype = ctypes.c_uint32
    lib._dyld_get_image_name.argtypes = [ctypes.c_uint32]
    lib._dyld_get_image_name.restype = ctypes.c_char_p
    for i in range(lib._dyld_image_count()):
        raw = lib._dyld_get_image_name(i)
        if not raw:
            continue
        path = os.fsdecode(raw)
        if path.startswith("/") and any(r in path for r in roots):
            mapped.add(os.path.realpath(path))
print(json.dumps({"files": files, "mapped": sorted(mapped)}))
"""

# C++ nodes whose binary links a shared library the bundle stages in lib/,
# and that library's file name.
LINKED_LIBRARIES = {
    "linked_library": "libfixture_library.so",
}


def mapped_library(argv, library, cwd):
    """The real path of the file named `library` that the process `argv`
    loads, or None where this host has no probe. Linux: the node runs until
    its /proc/<pid>/maps shows the library (the loader maps it before main)
    or it exits, then is stopped. macOS: the node is described with dyld
    printing each image it loads, one line each: "dyld[PID]: <UUID> PATH",
    PATH absolute."""
    env = {k: v for k, v in CLEAN_ENV.items()
           if not k.startswith(("LD_", "DYLD_"))}
    suffix = os.sep + library
    if sys.platform == "darwin":
        proc = subprocess.run([argv[0], "--describe", *argv[1:]], cwd=cwd,
                              env=dict(env, DYLD_PRINT_LIBRARIES="1"),
                              capture_output=True, text=True, timeout=120)
        assert proc.returncode == 0, proc.stderr
        paths = [line[line.index(" /") + 1:].rstrip()
                 for line in proc.stderr.splitlines()
                 if line.startswith("dyld[") and line.rstrip().endswith(suffix)]
        assert paths, proc.stderr
        return os.path.realpath(paths[0])
    if not os.path.exists("/proc/self/maps"):
        return None
    proc = subprocess.Popen(argv, cwd=cwd, env=env, stdout=subprocess.DEVNULL,
                            stderr=subprocess.PIPE, text=True)
    path = None
    try:
        while path is None and proc.poll() is None:
            try:
                with open(f"/proc/{proc.pid}/maps", encoding="utf-8") as maps:
                    lines = maps.read().splitlines()
            except OSError:
                break
            path = next((line.split(maxsplit=5)[5] for line in lines
                         if line.endswith(suffix)
                         and len(line.split(maxsplit=5)) == 6), None)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            _, err = proc.communicate(timeout=60)
        except subprocess.TimeoutExpired:
            proc.kill()
            _, err = proc.communicate()
    assert path is not None, f"{argv[0]} exited {proc.returncode}: {err}"
    return os.path.realpath(path)


class RelocationBundleTest(unittest.TestCase):
    # REQ-OPS-48, REQ-OPS-53: the installed relocation bundle keeps its config
    # identity, holds no symlink, marks itself testonly, and loads its native
    # Python wheels and staged C++ shared libraries solely from the install.
    def test_installed_relocation_bundle_describes_and_loads_from_install(self):
        def check_loaded(installed_root, manifest, tmp):
            self.assert_native_wheels_load_from(installed_root, manifest)
            self.assert_linked_libraries_load_from(
                installed_root, manifest, tmp)

        assert_installed_bundle_describes(
            self, BUNDLE, expect_testonly=True, check_installed=check_loaded)

    def assert_linked_libraries_load_from(self, installed, manifest, tmp):
        """Each LINKED_LIBRARIES node, started from `installed` with the
        installed config, maps its library from `installed`/lib/: the copy
        the bundle staged for talos_cc_node's rpath, not one in Bazel's
        tree."""
        for node in manifest["nodes"]:
            library = LINKED_LIBRARIES.get(node["name"])
            if not library:
                continue
            staged = os.path.join(installed, "lib", library)
            self.assertTrue(os.path.isfile(staged), staged)
            mapped = mapped_library(
                [os.path.join(installed, node["binary"]),
                 "--config", os.path.join(installed, manifest["config_path"]),
                 "--log", os.path.join(tmp, node["name"] + ".tlog")],
                library, installed)
            if mapped is None:  # No /proc/<pid>/maps or dyld probe here.
                continue
            self.assertEqual(mapped, staged, node["name"])

    def assert_native_wheels_load_from(self, installed, manifest):
        """Each NATIVE_IMPORTS node's modules, imported by its installed venv
        with the import path its bootstrap gives it (rules_python's stage 2:
        RUNFILES_DIR, then the venv's site-packages, whose bazel.pth adds the
        node's imports), load from files under `installed`, as does every
        library of the wheel they map."""
        for node in manifest["nodes"]:
            modules = NATIVE_IMPORTS.get(node["name"])
            if not modules:
                continue
            venvs = python_venvs(installed, node)
            self.assertEqual(len(venvs), 1, (node["name"], venvs))
            sites = glob.glob(os.path.join(
                os.path.dirname(os.path.dirname(venvs[0])),
                "lib", "python3.*", "site-packages"))
            self.assertEqual(len(sites), 1, (node["name"], sites))
            proc = subprocess.run(
                [venvs[0], "-c", IMPORT_PROBE, sites[0], *modules],
                capture_output=True, text=True, timeout=120,
                env=dict(CLEAN_ENV, RUNFILES_DIR=os.path.join(
                    installed, node["binary"] + ".runfiles")),
                cwd=os.path.dirname(installed))
            self.assertEqual(proc.returncode, 0,
                             f"{node['name']}: {proc.stderr}")
            loaded = json.loads(proc.stdout)
            if sys.platform in ("linux", "darwin"):
                for root in {module.split(".")[0] for module in modules}:
                    self.assertTrue(
                        [path for path in loaded["mapped"] if root in path],
                        (node["name"], root, loaded))
            for path in loaded["files"] + loaded["mapped"]:
                self.assertTrue(path.startswith(installed + os.sep),
                                f"{node['name']}: {path} is not under "
                                f"{installed}")

    # REQ-OPS-48
    def test_every_python_node_runs_its_runtimes_one_interpreter(self):
        assert_single_python_interpreter(self, BUNDLE)

    # REQ-OPS-48: every real talos_bundle tree artifact holds zero symlinks.
    def test_bundle_holds_no_symlinks(self):
        assert_bundle_holds_no_symlinks(self, BUNDLE)


if __name__ == "__main__":
    unittest.main()
