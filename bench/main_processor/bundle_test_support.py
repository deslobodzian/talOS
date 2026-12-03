"""Shared bundle-installation assertions for bundle_test and relocation_bundle_test.

Each bundle is installed the way the robot gets it: `tools/deploy.sh install`
into a fresh prefix (copying it as real files and running every member's warm-up
without a warning), then described from there.
"""

import filecmp
import json
import os
import plistlib
import shlex
import subprocess
import sys
import tempfile
import tomllib

from python.runfiles import runfiles

from bench.main_processor.deploy_test_support import deploy_script

# What a Python node's interpreter must not inherit from the test: the
# installed venv alone decides what it imports.
CLEAN_ENV = {k: v for k, v in os.environ.items()
             if k not in ("PYTHONHOME", "PYTHONPATH", "VIRTUAL_ENV",
                          "RUNFILES_DIR", "RUNFILES_MANIFEST_FILE",
                          "PYTHON_RUNFILES", "TEST_SRCDIR")}


def enable_boot(prefix, system):
    """What `deploy.sh enable-boot --dry-run` prints on `system` ("Linux"
    or "Darwin"), with uname and FileVault faked."""
    with tempfile.TemporaryDirectory() as fake:
        for name, body in (("uname", f"echo {system}"),
                           ("fdesetup", "echo 'FileVault is Off.'")):
            with open(os.path.join(fake, name), "w", encoding="utf-8") as f:
                f.write(f"#!/bin/sh\n{body}\n")
            os.chmod(os.path.join(fake, name), 0o755)
        env = dict(os.environ, PATH=fake + os.pathsep + os.environ["PATH"])
        return subprocess.run(
            ["bash", deploy_script(), "enable-boot", "--dry-run",
             "--prefix", prefix],
            check=True, capture_output=True, text=True, env=env,
            timeout=60).stdout


def boot_command(prefix, system):
    """The argv enable-boot writes into the boot service on `system`
    ("Linux": the systemd unit's ExecStart; "Darwin": the LaunchDaemon's
    ProgramArguments)."""
    out = enable_boot(prefix, system)
    if system == "Darwin":
        plist = plistlib.loads(
            out[out.index("<?xml"):out.index("</plist>") + 8].encode())
        return plist["ProgramArguments"]
    line = next(line for line in out.splitlines()
                if line.startswith("ExecStart="))
    return shlex.split(line.removeprefix("ExecStart="))


def python_venvs(bundle, node):
    """The venv interpreters under a Python node's runfiles in `bundle`."""
    return [os.path.join(parent, "python3")
            for parent, _, files in os.walk(os.path.join(
                bundle, node["binary"] + ".runfiles"))
            if parent.endswith(".venv/bin") and "python3" in files]


def describe(bundle, prefix, command, *args):
    """Installs `bundle` under `prefix` with deploy.sh and runs `command`
    (an argv starting with the installed run.sh) with --describe-only and
    `args`. Returns the process, the session's graph, the installed
    bundle's directory and the install's stderr."""
    install = subprocess.run(["bash", deploy_script(), "install", bundle,
                              "--prefix", prefix], env=CLEAN_ENV, check=True,
                             capture_output=True, text=True, timeout=120)
    where = os.path.join(prefix, "current")
    log_dir = os.path.join(prefix, "logs")
    env = dict(CLEAN_ENV, TALOS_LOG_DIR=log_dir)
    proc = subprocess.run([*command, "--describe-only", *args], cwd=where,
                          env=env, capture_output=True, text=True, timeout=120)
    sessions = sorted(
        (os.path.join(log_dir, name) for name in os.listdir(log_dir)
         if os.path.isdir(os.path.join(log_dir, name))),
        key=os.path.getmtime, reverse=True)
    graph = os.path.join(sessions[0], "graph.json") if sessions else ""
    if not os.path.isfile(graph):
        return proc, None, where, install.stderr
    with open(graph, encoding="utf-8") as f:
        return proc, json.load(f), where, install.stderr


def assert_installed_bundle_describes(test, name, *, expect_testonly,
                                      check_installed=None):
    """Install `name` into a fresh prefix under TEST_TMPDIR, describe it, and
    assert identity, warm-up cleanliness, Studio presence/absence, and zero
    installed symlinks; if given, run `check_installed(installed_root, manifest,
    tmp)` before cleanup."""
    r = runfiles.Create()
    # deploy.sh installs read-only, so cleanup cannot remove it all; Bazel
    # clears TEST_TMPDIR. Inside it, since deploy.sh installs a test-only
    # bundle nowhere else.
    with tempfile.TemporaryDirectory(
            dir=os.environ["TEST_TMPDIR"],
            ignore_cleanup_errors=True) as tmp:
        src = r.Rlocation(f"_main/{name}")
        test.assertTrue(src and os.path.isdir(src), src)
        with open(os.path.join(src, "bundle_manifest.toml"), "rb") as f:
            manifest = tomllib.load(f)
        # Only the deployable bundle is not testonly, and each manifest says
        # which, for deploy.sh install to refuse.
        test.assertEqual(manifest.get("testonly", False), expect_testonly, name)
        studio = manifest.get("studio")
        prefix = os.path.join(tmp, "prefix")
        if studio:
            # A booted robot serves Studio. Both boot services run the same
            # command, with no argument that asks for or declines the bridge.
            command = boot_command(prefix, "Linux")
            test.assertEqual(command, boot_command(prefix, "Darwin"))
            args = ()
        else:
            # Asked for Studio, a bundle without it still describes.
            command = [os.path.join(prefix, "current", "run.sh")]
            args = ("--start-studio-bridge",)
        proc, graph, where, installed = describe(src, prefix, command, *args)
        out = proc.stdout + "\n" + proc.stderr
        # Install ran every member the way the probe will, so each one's first
        # exec is paid before the first launch.
        test.assertNotIn("warning: warm-up", installed)
        test.assertEqual(proc.returncode, 0, out)
        test.assertIsNotNone(graph, out)
        # The bundle holds exactly the nodes its config launches, so the graph
        # lists each of them, and its Studio bridge.
        test.assertEqual(len(graph["nodes"]),
                         len(manifest["nodes"]) + bool(studio), out)
        if studio:
            test.assertIn("studio_bridge",
                          [node.get("name") for node in graph["nodes"]], out)
            test.assertTrue(os.path.isfile(os.path.join(
                where, studio["webroot"], "index.html")), studio)
            test.assertTrue(os.path.isfile(os.path.join(
                where, studio["webroot"], "drive.html")), studio)
        for node in graph["nodes"]:
            test.assertTrue(
                node.get("described"),
                f"{node.get('name')}: {node.get('describe_error')}\n{out}")
        # The copy keeps the identity the bundle was built with.
        test.assertTrue(manifest["config_sha256"])
        test.assertEqual(graph["config_sha256"], manifest["config_sha256"])
        # An installed bundle holds zero symlinks anywhere (deploy.sh preserves
        # any in-bundle symlink, so an internal link left by bundle_builder
        # would survive here).
        installed_root = os.path.realpath(where)
        installed_links = [
            os.path.relpath(os.path.join(parent, entry), installed_root)
            for parent, dirs, files in os.walk(installed_root)
            for entry in dirs + files
            if os.path.islink(os.path.join(parent, entry))
        ]
        test.assertEqual(installed_links, [], (name, installed_links[:10]))
        if check_installed is not None:
            check_installed(installed_root, manifest, tmp)


def assert_single_python_interpreter(test, name):
    """Assert every Python node in `name` execs its runtime's one interpreter
    under `python/<repo>/`, with no duplicate binary or unused libpython.so."""
    r = runfiles.Create()
    env = {k: v for k, v in os.environ.items()
           if k not in ("PYTHONHOME", "PYTHONPATH", "VIRTUAL_ENV")}
    src = r.Rlocation(f"_main/{name}")
    with open(os.path.join(src, "bundle_manifest.toml"), "rb") as f:
        manifest = tomllib.load(f)
    ran = set()
    for node in manifest["nodes"]:
        if node["language"] != "python":
            continue
        venvs = python_venvs(src, node)
        test.assertTrue(venvs, node["name"])
        for venv in venvs:
            proc = subprocess.Popen(
                [venv, "-I", "-S", "-c",
                 "import os, sys; "
                 "print(os.getpid(), os.path.normpath(sys.executable))"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, env=env)
            out, err = proc.communicate(timeout=60)
            test.assertEqual(proc.returncode, 0, err)
            pid_str, executable = out.strip().split(" ", 1)
            # The venv wrapper execs the interpreter in place.
            test.assertEqual(int(pid_str), proc.pid,
                             f"{venv} did not exec its interpreter")
            ran.add(executable)
    # Each runtime repository the nodes run is held once, under
    # python/<repo>/, and all its nodes run that one file.
    by_repo = {}
    for interpreter in ran:
        rel = os.path.relpath(interpreter, src)
        parts = rel.split(os.sep)
        test.assertEqual(parts[0], "python", rel)
        by_repo.setdefault(parts[1], set()).add(interpreter)
    for repo, interpreters in by_repo.items():
        test.assertEqual(len(interpreters), 1, (repo, interpreters))
        interpreter = interpreters.pop()
        size = os.path.getsize(interpreter)
        copies = [
            os.path.relpath(path, src)
            for parent, _, files in os.walk(src)
            for path in (os.path.join(parent, f) for f in files)
            if os.path.getsize(path) == size
            and filecmp.cmp(path, interpreter, shallow=False)]
        test.assertEqual(len(copies), 1, (repo, copies))
        # On Linux, rules_python's python3 statically links libpython; unused
        # libpython3*.so* (~51 MB) must be omitted from the bundled runtime's
        # lib/.
        if sys.platform.startswith("linux"):
            rt_lib = os.path.join(src, "python", repo, "lib")
            if os.path.isdir(rt_lib):
                leftovers = [
                    f for f in os.listdir(rt_lib)
                    if f.startswith("libpython3") and ".so" in f]
                test.assertEqual(leftovers, [], (name, repo))


def assert_bundle_holds_no_symlinks(test, name):
    """Assert the real `talos_bundle` tree artifact for `name` holds zero
    symlinks. Bazel's sandbox mounts each file of a tree artifact as a symlink
    into bazel-out; resolving `bundle_manifest.toml` locates the real tree
    artifact directory (or `src` itself when unsandboxed)."""
    r = runfiles.Create()
    src = r.Rlocation(f"_main/{name}")
    test.assertTrue(src and os.path.isdir(src), src)
    manifest = os.path.join(src, "bundle_manifest.toml")
    root = (os.path.dirname(os.path.realpath(manifest))
            if os.path.islink(manifest) else src)
    test.assertTrue(os.path.isdir(root), root)
    links = [
        os.path.relpath(os.path.join(parent, entry), root)
        for parent, dirs, files in os.walk(root)
        for entry in dirs + files
        if os.path.islink(os.path.join(parent, entry))
    ]
    test.assertEqual(links, [], (name, links[:10]))
