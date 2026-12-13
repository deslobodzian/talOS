"""Shared bundle-installation helpers and assertions for bench deploy tests.

Used by bundle_test, relocation_bundle_test, install_check_test, and
warm_up_test: `tools/deploy.sh` invocation, stub bundle/script writers,
symlink & process-exit assertions, and installed-bundle describe verification.
"""

import filecmp
import json
import os
import plistlib
import shlex
import signal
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

DEFAULT_DEPLOY_TIMEOUT_S = 120
SHORT_DEPLOY_TIMEOUT_S = 60


def write_file(path, text, *, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


def write_executable(path, body):
    script = body if body.startswith("#!") else "#!/bin/sh\n" + body
    write_file(path, script, mode=0o755)
    return path


def make_minimal_bundle(root, extra=None):
    """Creates a minimal stub bundle with an executable `run.sh` (exit 0)
    plus optional `{rel_path: (text, mode)}` entries."""
    write_executable(os.path.join(root, "run.sh"), "exit 0\n")
    for rel, spec in (extra or {}).items():
        text, mode = spec if isinstance(spec, tuple) else (spec, None)
        write_file(os.path.join(root, rel), text, mode=mode)
    return root


def replace_in_file(test, path, old, new, *, count=-1):
    """Makes `path` writable, asserts `old` is present, and writes `new`."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    test.assertIn(old, text, path)
    os.chmod(path, 0o644)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text.replace(old, new, count))


def run_deploy(*args, prefix=None, env=None, timeout=DEFAULT_DEPLOY_TIMEOUT_S,
               check=False):
    cmd = ["bash", deploy_script(), *args]
    if prefix is not None:
        cmd += ["--prefix", prefix]
    return subprocess.run(cmd, env=env, check=check, capture_output=True,
                          text=True, timeout=timeout)


def stop_and_drain(proc, timeout_s=30):
    """Sends SIGINT if `proc` is still running and collects remaining output,
    escalating to SIGKILL on timeout."""
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    try:
        return proc.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        proc.kill()
        return proc.communicate()


def assert_empty_install(test, prefix, msg):
    """Asserts no bundle was left under `prefix/bundles` and `prefix/current`
    does not exist."""
    test.assertEqual(os.listdir(os.path.join(prefix, "bundles")), [], msg)
    test.assertFalse(os.path.lexists(os.path.join(prefix, "current")), msg)


def assert_process_dead(test, pid, msg):
    """Asserts `pid` is gone (or a SIGKILLed zombie awaiting init reap)."""
    def _cleanup_kill(p=pid):
        try:
            os.kill(p, signal.SIGKILL)
        except ProcessLookupError:
            pass
    test.addCleanup(_cleanup_kill)
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return
    if sys.platform.startswith("linux"):
        try:
            with open(f"/proc/{pid}/stat", encoding="utf-8") as f:
                state = f.read().rsplit(")", 1)[1].split()[0]
            if state == "Z":
                return
        except OSError:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                return
    else:
        ps = subprocess.run(
            ["ps", "-o", "stat=", "-p", str(pid)],
            capture_output=True,
            text=True,
            check=False,
        )
        stat = ps.stdout.strip()
        if ps.returncode != 0 or not stat or stat.startswith("Z"):
            return
    test.fail(f"{msg} (pid {pid} still alive)")


def find_symlinks(root):
    return [
        os.path.relpath(os.path.join(parent, entry), root)
        for parent, dirs, files in os.walk(root)
        for entry in dirs + files
        if os.path.islink(os.path.join(parent, entry))
    ]


def parse_launchd_plist(out):
    return plistlib.loads(
        out[out.index("<?xml"):out.index("</plist>") + 8].encode())


def enable_boot(prefix, system):
    """What `deploy.sh enable-boot --dry-run` prints on `system` ("Linux"
    or "Darwin"), with uname and FileVault faked."""
    with tempfile.TemporaryDirectory() as fake:
        write_executable(os.path.join(fake, "uname"), f"echo {system}\n")
        write_executable(os.path.join(fake, "fdesetup"),
                         "echo 'FileVault is Off.'\n")
        env = dict(os.environ, PATH=fake + os.pathsep + os.environ["PATH"])
        return run_deploy("enable-boot", "--dry-run", prefix=prefix,
                          env=env, timeout=SHORT_DEPLOY_TIMEOUT_S,
                          check=True).stdout


def boot_command(prefix, system):
    """The argv enable-boot writes into the boot service on `system`."""
    out = enable_boot(prefix, system)
    if system == "Darwin":
        return parse_launchd_plist(out)["ProgramArguments"]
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
    with --describe-only and `args`."""
    install = run_deploy("install", bundle, prefix=prefix, env=CLEAN_ENV,
                         check=True)
    where = os.path.join(prefix, "current")
    log_dir = os.path.join(prefix, "logs")
    env = dict(CLEAN_ENV, TALOS_LOG_DIR=log_dir)
    proc = subprocess.run([*command, "--describe-only", *args], cwd=where,
                          env=env, capture_output=True, text=True,
                          timeout=DEFAULT_DEPLOY_TIMEOUT_S)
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
    installed symlinks."""
    r = runfiles.Create()
    with tempfile.TemporaryDirectory(
            dir=os.environ["TEST_TMPDIR"],
            ignore_cleanup_errors=True) as tmp:
        src = r.Rlocation(f"_main/{name}")
        test.assertTrue(src and os.path.isdir(src), src)
        with open(os.path.join(src, "bundle_manifest.toml"), "rb") as f:
            manifest = tomllib.load(f)
        test.assertEqual(manifest.get("testonly", False), expect_testonly, name)
        studio = manifest.get("studio")
        prefix = os.path.join(tmp, "prefix")
        if studio:
            command = boot_command(prefix, "Linux")
            test.assertEqual(command, boot_command(prefix, "Darwin"))
            args = ()
        else:
            command = [os.path.join(prefix, "current", "run.sh")]
            args = ("--start-studio-bridge",)
        proc, graph, where, installed = describe(src, prefix, command, *args)
        out = proc.stdout + "\n" + proc.stderr
        test.assertNotIn("warning: warm-up", installed)
        test.assertEqual(proc.returncode, 0, out)
        test.assertIsNotNone(graph, out)
        test.assertEqual(len(graph["nodes"]),
                         len(manifest["nodes"]) + bool(studio), out)
        if studio:
            test.assertIn("studio_bridge",
                          [node.get("name") for node in graph["nodes"]], out)
            for page in ("index.html", "drive.html"):
                test.assertTrue(
                    os.path.isfile(os.path.join(where, studio["webroot"], page)),
                    studio)
        for node in graph["nodes"]:
            test.assertTrue(
                node.get("described"),
                f"{node.get('name')}: {node.get('describe_error')}\n{out}")
        test.assertTrue(manifest["config_sha256"])
        test.assertEqual(graph["config_sha256"], manifest["config_sha256"])
        installed_root = os.path.realpath(where)
        installed_links = find_symlinks(installed_root)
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
            out, err = proc.communicate(timeout=SHORT_DEPLOY_TIMEOUT_S)
            test.assertEqual(proc.returncode, 0, err)
            pid_str, executable = out.strip().split(" ", 1)
            test.assertEqual(int(pid_str), proc.pid,
                             f"{venv} did not exec its interpreter")
            ran.add(executable)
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
        if sys.platform.startswith("linux"):
            rt_lib = os.path.join(src, "python", repo, "lib")
            if os.path.isdir(rt_lib):
                leftovers = [
                    f for f in os.listdir(rt_lib)
                    if f.startswith("libpython3") and ".so" in f]
                test.assertEqual(leftovers, [], (name, repo))


def assert_bundle_holds_no_symlinks(test, name):
    """Assert the real `talos_bundle` tree artifact for `name` holds zero
    symlinks."""
    r = runfiles.Create()
    src = r.Rlocation(f"_main/{name}")
    test.assertTrue(src and os.path.isdir(src), src)
    manifest = os.path.join(src, "bundle_manifest.toml")
    root = (os.path.dirname(os.path.realpath(manifest))
            if os.path.islink(manifest) else src)
    test.assertTrue(os.path.isdir(root), root)
    links = find_symlinks(root)
    test.assertEqual(links, [], (name, links[:10]))
