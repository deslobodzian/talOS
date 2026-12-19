"""Shared bundle-installation helpers and assertions for bench deploy tests.

Used by bundle_test, relocation_bundle_test, install_check_test, and
warm_up_test: `tools/deploy.sh` invocation, stub bundle/script writers,
symlink & process-exit assertions, and installed-bundle describe verification.
"""

import hashlib
import json
import os
import plistlib
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import tomllib

from bench.main_processor.deploy_test_support import deploy_script
from talOS.build import bundle_smoke_test as bst

# What a Python node's interpreter must not inherit from the test: the
# installed venv alone decides what it imports.
CLEAN_ENV = bst.clean_env()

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


def refresh_bundle_config_sha256(bundle_dir):
    """Recomputes `config_sha256` over `bundle_dir/config/` and updates
    `bundle_manifest.toml` after a test mutates a copied bundle's config."""
    config_dir = os.path.join(bundle_dir, "config")
    entries = []
    for parent, _dirs, files in os.walk(config_dir):
        for name in files:
            full = os.path.join(parent, name)
            rel = os.path.relpath(full, config_dir).replace(os.sep, "/")
            entries.append((rel, full))
    entries.sort()
    hasher = hashlib.sha256()
    for rel, full in entries:
        with open(full, "rb") as f:
            content = f.read()
        hasher.update(f"{rel}\0{len(content)}\0".encode("utf-8"))
        hasher.update(content)
    digest = hasher.hexdigest()

    manifest_path = os.path.join(bundle_dir, "bundle_manifest.toml")
    with open(manifest_path, encoding="utf-8") as f:
        manifest_text = f.read()
    updated, count = re.subn(
        r'(?m)^config_sha256 = "[^"]*"$',
        f'config_sha256 = "{digest}"',
        manifest_text,
        count=1,
    )
    if count != 1:
        raise AssertionError(
            f"expected config_sha256 line in {manifest_path}")
    os.chmod(manifest_path, 0o644)
    with open(manifest_path, "w", encoding="utf-8") as f:
        f.write(updated)
    return digest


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


python_venvs = bst.python_venvs


def _bundle_tree_root(name):
    """Real filesystem root of the `talos_bundle` tree artifact for `name`."""
    src = bst.rlocation(f"_main/{name}")
    manifest = os.path.join(src, "bundle_manifest.toml")
    return (os.path.dirname(os.path.realpath(manifest))
            if os.path.islink(manifest) else os.path.realpath(src))


def assert_installed_bundle_describes(test, name, *, expect_testonly,
                                      check_installed=None):
    """Install `name` into a fresh prefix under TEST_TMPDIR, describe it, and
    assert identity, warm-up cleanliness, Studio presence/absence, and zero
    installed symlinks."""
    with tempfile.TemporaryDirectory(
            dir=os.environ["TEST_TMPDIR"],
            ignore_cleanup_errors=True) as tmp:
        prefix = os.path.join(tmp, "prefix")
        try:
            install, installed_root, manifest, _ = bst.install_bundle(
                f"_main/{name}",
                prefix,
                tmp_dir=tmp,
                deploy_sh=deploy_script(),
                dereference_symlinks=False,
                env=CLEAN_ENV,
                timeout_s=DEFAULT_DEPLOY_TIMEOUT_S,
            )
            bst.check_install_ok(test, install)
            test.assertEqual(
                manifest.get("testonly", False), expect_testonly, name)
            studio = manifest.get("studio")
            if studio:
                command = boot_command(prefix, "Linux")
                test.assertEqual(command, boot_command(prefix, "Darwin"))
                bst.check_boot_command_describes_all_nodes(
                    test,
                    prefix,
                    manifest,
                    tmp,
                    deploy_sh=deploy_script(),
                    use_boot_command=True,
                    install_output=install.stdout + install.stderr,
                    timeout_s=DEFAULT_DEPLOY_TIMEOUT_S,
                )
                for page in ("index.html", "drive.html"):
                    test.assertTrue(
                        os.path.isfile(os.path.join(
                            installed_root, studio["webroot"], page)),
                        studio)
            else:
                # Non-studio bundles must still accept --start-studio-bridge
                # cleanly and describe only their configured nodes.
                log_dir = tempfile.mkdtemp(prefix="logs_", dir=tmp)
                proc = subprocess.run(
                    [os.path.join(prefix, "current", "run.sh"),
                     "--describe-only", "--start-studio-bridge"],
                    cwd=installed_root,
                    env=dict(CLEAN_ENV, TALOS_LOG_DIR=log_dir),
                    capture_output=True, text=True,
                    timeout=DEFAULT_DEPLOY_TIMEOUT_S)
                out = proc.stdout + "\n" + proc.stderr
                test.assertEqual(proc.returncode, 0, out)
                sessions = [os.path.join(log_dir, entry)
                            for entry in os.listdir(log_dir)]
                test.assertEqual(len(sessions), 1, out)
                with open(os.path.join(sessions[0], "graph.json"),
                          encoding="utf-8") as f:
                    graph = json.load(f)
                test.assertEqual(
                    sorted(node["name"] for node in graph["nodes"]),
                    sorted(node["name"] for node in manifest["nodes"]), out)
                for node in graph["nodes"]:
                    test.assertTrue(
                        node.get("described"),
                        f"{node.get('name')}: {node.get('describe_error')}\n{out}")
                test.assertTrue(manifest["config_sha256"])
                test.assertEqual(
                    graph["config_sha256"], manifest["config_sha256"])
            installed_links = find_symlinks(installed_root)
            test.assertEqual(installed_links, [], (name, installed_links[:10]))
            if check_installed is not None:
                check_installed(installed_root, manifest, tmp)
        finally:
            bst.chmod_dirs_writable(tmp)


def assert_single_python_interpreter(test, name):
    """Assert every Python node in `name` execs its runtime's one interpreter
    under `python/<repo>/`, with no duplicate binary or unused libpython.so."""
    root = _bundle_tree_root(name)
    with open(os.path.join(root, "bundle_manifest.toml"), "rb") as f:
        manifest = tomllib.load(f)
    bst.check_single_python_interpreter(
        test, root, manifest, timeout_s=SHORT_DEPLOY_TIMEOUT_S)
    for node in manifest["nodes"]:
        if node["language"] != "python":
            continue
        for venv in python_venvs(root, node):
            proc = subprocess.Popen(
                [venv, "-I", "-S", "-c", "import os; print(os.getpid())"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, env=CLEAN_ENV)
            out, err = proc.communicate(timeout=SHORT_DEPLOY_TIMEOUT_S)
            test.assertEqual(proc.returncode, 0, err)
            test.assertEqual(
                int(out.strip()), proc.pid,
                f"{venv} did not exec its interpreter")
    if sys.platform.startswith("linux"):
        python_dir = os.path.join(root, "python")
        if os.path.isdir(python_dir):
            for repo in os.listdir(python_dir):
                rt_lib = os.path.join(python_dir, repo, "lib")
                if os.path.isdir(rt_lib):
                    leftovers = [
                        f for f in os.listdir(rt_lib)
                        if f.startswith("libpython3") and ".so" in f]
                    test.assertEqual(leftovers, [], (name, repo))


def assert_bundle_holds_no_symlinks(test, name):
    """Assert the real `talos_bundle` tree artifact for `name` holds zero
    symlinks."""
    root = _bundle_tree_root(name)
    test.assertTrue(os.path.isdir(root), root)
    links = find_symlinks(root)
    test.assertEqual(links, [], (name, links[:10]))
