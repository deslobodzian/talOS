"""Reusable smoke-test library for installed talOS robot bundles.

Installs a `talos_bundle` into a fresh scratch prefix using `tools/deploy.sh
install` and verifies the installed copy away from the build:

- `deploy.sh install` exits 0 without a warm-up warning (every member ran once
  from its installed path and the installed launcher accepted the graph);
- the boot service command (`deploy.sh enable-boot --dry-run`) describes every
  node the bundle holds (plus `studio_bridge` when `[studio]` is present), with
  the `config_sha256` the bundle was built with;
- optional build-tree isolation: no dangling or escaping symlinks and no file
  naming Bazel's output tree or source checkouts;
- optional lazy native wheel imports: Python nodes that import native extensions
  only after `--describe` resolve every listed module from inside the install;
- Python runtime deduplication: every Python node's venv runs its runtime's
  single interpreter under `python/<repo>/`, held once in the bundle;
- optional Studio smoke check: when `[studio]` is present in
  `bundle_manifest.toml`, the webroot pages are installed as regular files and
  the installed `run.sh --sim` serves `/drive` (HTTP 200 HTML) on loopback
  ephemeral ports and stops cleanly on SIGINT.

Typical usage in a robot repository's `bundle_test.py`:

    import unittest
    from talOS.build.bundle_smoke_test import make_bundle_smoke_test_case

    InstalledBundleTest = make_bundle_smoke_test_case(
        "_main/main_processor/robot_bundle",
        lazy_native_imports={"pose_estimator": ("gtsam", "wpimath.estimator")},
        cleanup_shm_objects=("/autonomous/progress",),
    )

    if __name__ == "__main__":
        unittest.main()
"""

from collections.abc import Callable, Iterable, Mapping
import filecmp
import glob
import json
import os
import shlex
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import threading
import tomllib
import unittest
import urllib.error
import urllib.request
import uuid

if sys.platform != "win32":
    from _posixshmem import shm_unlink
else:
    shm_unlink = None

from python.runfiles import runfiles

from talOS.build.udp_ports import udp_ports
from talOS.memory.shm_name import shm_name

DEFAULT_DEPLOY_SH_RLOCATION = "talos/tools/deploy.sh"
DEFAULT_INSTALL_TIMEOUT_S = 300
DEFAULT_DESCRIBE_TIMEOUT_S = 120
DEFAULT_BOOT_CMD_TIMEOUT_S = 60
DEFAULT_IMPORT_TIMEOUT_S = 120
DEFAULT_PYTHON_PROBE_TIMEOUT_S = 60
# Bounds only a hang of the Studio session, inside Bazel's 60 s small-test
# budget: the launcher declares the bridge up shortly after spawn.
DEFAULT_HANG_S = 30
DEFAULT_STOP_WAIT_S = 10
HTTP_PORT_POLL_INTERVAL_S = 0.05
HTTP_PORT_POLL_STEPS_PER_S = 20
STUDIO_LOG_TAIL_CHARS = 4000
OUTPUT_TAIL_LINES = 60
ARTIFACT_DIR_MAX_INDEX = 1000
DEFAULT_STUDIO_PAGES = ("index.html", "drive.html", "STUDIO_STAMP.txt")
DEFAULT_DRIVE_PATH = "/drive"
STUDIO_BRIDGE_NAME = "studio_bridge"

# Environment variables a Bazel test or developer shell hands its children that
# a robot boot service never sets: the installed bundle and its venvs must be
# self-contained without host/build overrides.
STRIPPED_ENV_VARS = frozenset({
    "PYTHONHOME",
    "PYTHONPATH",
    "PYTHONUSERBASE",
    "VIRTUAL_ENV",
    "RUNFILES_DIR",
    "RUNFILES_MANIFEST_FILE",
    "RUNFILES_MANIFEST_ONLY",
    "PYTHON_RUNFILES",
    "JAVA_RUNFILES",
    "TEST_SRCDIR",
    "TEST_WORKSPACE",
    "BUILD_WORKSPACE_DIRECTORY",
    "BUILD_WORKING_DIRECTORY",
    "TALOS_SHM_NAMESPACE",
})
STRIPPED_ENV_PREFIXES = ("LD_", "DYLD_")


def clean_env(*, strip_talos_log_dir: bool = False) -> dict[str, str]:
    """Return `os.environ` stripped of Bazel, Python, linker, and session vars."""
    blocked = (
        STRIPPED_ENV_VARS | {"TALOS_LOG_DIR"}
        if strip_talos_log_dir
        else STRIPPED_ENV_VARS
    )
    return {
        k: v
        for k, v in os.environ.items()
        if k not in blocked and not k.startswith(STRIPPED_ENV_PREFIXES)
    }


def rlocation(path: str) -> str:
    """Resolve `path` through Bazel runfiles, raising if missing."""
    resolver = runfiles.Create()
    found = resolver.Rlocation(path) if resolver is not None else None
    if not found or not os.path.exists(found):
        raise FileNotFoundError(f"{path} is not in the runfiles ({found})")
    return found


def deploy_script(
    env_var: str = "DEPLOY_SH",
    default_rlocation: str = DEFAULT_DEPLOY_SH_RLOCATION,
) -> str:
    """Resolve `tools/deploy.sh` from `env_var` (if set) or `default_rlocation`."""
    rel = os.environ.get(env_var) if env_var else None
    return rlocation(rel or default_rlocation)


def boot_command(
    prefix: str,
    *,
    deploy_sh: str | None = None,
    timeout_s: int = DEFAULT_BOOT_CMD_TIMEOUT_S,
) -> list[str]:
    """Return the argv `deploy.sh enable-boot --dry-run` writes to ExecStart.

    Fakes `uname` to print `Linux` so the systemd unit path is exercised on any
    host OS.
    """
    script = deploy_sh or deploy_script()
    with tempfile.TemporaryDirectory() as fake:
        uname_path = os.path.join(fake, "uname")
        with open(uname_path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write("#!/bin/sh\necho Linux\n")
        os.chmod(uname_path, 0o755)
        if os.name == "nt":
            py3_path = os.path.join(fake, "python3")
            with open(py3_path, "w", encoding="utf-8", newline="\n") as handle:
                handle.write(f'#!/bin/sh\nexec "{_sh_path(sys.executable)}" "$@"\n')
            os.chmod(py3_path, 0o755)
        env = dict(os.environ, PATH=fake + os.pathsep + os.environ["PATH"])
        out = subprocess.run(
            [_bash_exe(), _sh_path(script), "enable-boot", "--dry-run", "--prefix", _sh_path(prefix)],
            check=True,
            capture_output=True,
            text=True,
            env=env,
            timeout=timeout_s,
        ).stdout
    line = next(
        line for line in out.splitlines() if line.startswith("ExecStart=")
    )
    return shlex.split(line.removeprefix("ExecStart="))


def python_venvs(bundle_dir: str, node: Mapping[str, object]) -> list[str]:
    """Return venv `python3` paths under a Python node's installed runfiles."""
    runfiles_root = os.path.join(bundle_dir, f"{node['binary']}.runfiles")
    return [
        os.path.join(parent, "python3")
        for parent, _, files in os.walk(runfiles_root)
        if parent.endswith(".venv/bin") and "python3" in files
    ]


def chmod_dirs_writable(root: str) -> None:
    """Restore write permission on non-symlink directories and files under `root`."""
    if os.path.isdir(root) and not os.path.islink(root):
        os.chmod(root, 0o755)
    for parent, dirs, files in os.walk(root):
        for name in dirs:
            path = os.path.join(parent, name)
            if not os.path.islink(path):
                os.chmod(path, 0o755)
        for name in files:
            path = os.path.join(parent, name)
            if not os.path.islink(path):
                try:
                    os.chmod(path, os.stat(path).st_mode | stat.S_IWUSR)
                except OSError:
                    pass


def _rmtree_onerror(func, path, _exc_info) -> None:
    try:
        os.chmod(path, stat.S_IWRITE)
        func(path)
    except OSError:
        raise


def remove_readonly_tree(tree: str) -> None:
    """Remove a directory tree whose directories or files may be read-only."""
    chmod_dirs_writable(tree)
    shutil.rmtree(tree, onerror=_rmtree_onerror)


def _copy_tree_best_effort(src: str, dst: str) -> None:
    if not os.path.isdir(src):
        return
    try:
        os.makedirs(dst, exist_ok=True)
    except OSError:
        return
    for root, dirs, files in os.walk(src):
        rel = os.path.relpath(root, src)
        target_root = dst if rel == "." else os.path.join(dst, rel)
        for name in dirs:
            try:
                os.makedirs(os.path.join(target_root, name), exist_ok=True)
            except OSError:
                pass
        for name in files:
            src_path = os.path.join(root, name)
            dst_path = os.path.join(target_root, name)
            if os.path.islink(src_path) and not os.path.exists(src_path):
                continue
            try:
                os.makedirs(os.path.dirname(dst_path), exist_ok=True)
                shutil.copyfile(src_path, dst_path)
            except OSError:
                pass


def preserve_failure_artifacts(
    logs_dir: str | None,
    *,
    install_output: str = "",
    describe_output: str = "",
    extra_logs: Mapping[str, str] | None = None,
    subdir: str = "bundle_smoke_failure",
) -> str | None:
    """Best-effort copy of logs into `TEST_UNDECLARED_OUTPUTS_DIR` on failure.

    Never raises so copy errors cannot mask the original test failure.
    """
    outputs_dir = os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR")
    if not outputs_dir:
        return None
    has_logs = False
    if logs_dir and os.path.isdir(logs_dir):
        try:
            has_logs = bool(os.listdir(logs_dir))
        except OSError:
            has_logs = False
    if not has_logs and not install_output and not describe_output and not extra_logs:
        return None
    try:
        os.makedirs(outputs_dir, exist_ok=True)
        dest = None
        for index in range(1, ARTIFACT_DIR_MAX_INDEX):
            name = subdir if index == 1 else f"{subdir}_{index}"
            candidate = os.path.join(outputs_dir, name)
            try:
                os.makedirs(candidate, exist_ok=False)
                dest = candidate
                break
            except FileExistsError:
                continue
        if dest is None:
            dest = tempfile.mkdtemp(prefix=f"{subdir}_", dir=outputs_dir)
    except OSError:
        return None
    sections = []
    if install_output:
        sections.append(f"=== deploy.sh install ===\n{install_output}")
    if describe_output:
        sections.append(f"=== describe ===\n{describe_output}")
    if extra_logs:
        for title, body in extra_logs.items():
            if body:
                sections.append(f"=== {title} ===\n{body}")
    if sections:
        try:
            with open(
                os.path.join(dest, "launch.log"),
                "w",
                encoding="utf-8",
                errors="replace",
            ) as handle:
                handle.write("\n".join(sections))
        except OSError:
            pass
    if has_logs and logs_dir:
        _copy_tree_best_effort(logs_dir, os.path.join(dest, "sessions"))
    return dest


def build_tree_paths(
    bundle_dir: str,
    deploy_sh: str,
    extra_files: Iterable[str] = (),
) -> list[str]:
    """Directories an installed bundle must not reference (Bazel & checkouts)."""
    paths: set[str] = set()
    # Resolve a file inside the bundle, not just the bundle directory itself:
    # inside Bazel's Linux sandbox the directory is a real directory holding
    # symlinks into the output base.
    manifest = os.path.join(bundle_dir, "bundle_manifest.toml")
    candidates = [os.path.realpath(bundle_dir)]
    if os.path.exists(manifest):
        candidates.insert(0, os.path.dirname(os.path.realpath(manifest)))
    for candidate in candidates:
        if "/execroot/" in candidate:
            output_base = candidate.split("/execroot/", 1)[0]
            paths |= {output_base + "/execroot/", output_base + "/external/"}
    paths.add(os.path.dirname(os.path.dirname(os.path.realpath(deploy_sh))) + "/")
    for path in extra_files:
        paths.add(os.path.dirname(os.path.realpath(path)) + "/")
    return sorted(paths)


def _sh_path(path: str) -> str:
    """Convert a Windows path (`C:\\foo\\bar`) to an MSYS/Git Bash POSIX path."""
    if os.name != "nt":
        return path
    p = path.replace("\\", "/")
    if len(p) >= 2 and p[1] == ":" and p[0].isalpha():
        return f"/{p[0].lower()}{p[2:]}"
    return p


def _bash_exe() -> str:
    """Locate bash (honoring BAZEL_SH on Windows under strict action env)."""
    if os.name == "nt":
        bazel_sh = os.environ.get("BAZEL_SH")
        if bazel_sh and os.path.isfile(bazel_sh):
            return bazel_sh
    return shutil.which("bash") or "bash"


def unlink_shm_objects(namespace: str, objects: Iterable[str]) -> None:
    """Unlink each named POSIX shared-memory object in `namespace` if present."""
    if shm_unlink is None:
        return
    for obj in objects:
        try:
            shm_unlink(shm_name(obj, namespace))
        except FileNotFoundError:
            pass


def install_bundle(
    bundle_rlocation: str,
    prefix: str,
    *,
    tmp_dir: str,
    deploy_sh: str | None = None,
    dereference_symlinks: bool = True,
    remove_staging: bool = False,
    env: Mapping[str, str] | None = None,
    timeout_s: int = DEFAULT_INSTALL_TIMEOUT_S,
) -> tuple[subprocess.CompletedProcess[str], str, dict, str]:
    """Install `bundle_rlocation` into `prefix` with `deploy.sh install`.

    Returns `(completed_proc, installed_dir, manifest_dict, src_dir)`.
    """
    src = rlocation(bundle_rlocation)
    if not os.path.isdir(src):
        raise NotADirectoryError(f"bundle path is not a directory: {src}")
    with open(os.path.join(src, "bundle_manifest.toml"), "rb") as handle:
        manifest = tomllib.load(handle)

    bundle = src
    staging_root = None
    if dereference_symlinks and os.path.islink(os.path.join(src, "run.sh")):
        # Bazel's Linux sandbox links each file of the bundle into runfiles,
        # and install copies links as links (`cp -RP`). Copy targets so the
        # install matches what the robot receives.
        staging_root = tempfile.mkdtemp(prefix="staging_", dir=tmp_dir)
        bundle = os.path.join(staging_root, "robot_bundle")
        shutil.copytree(src, bundle, symlinks=False)
    elif remove_staging:
        # Stage a copy of the built bundle preserving internal symlinks so the
        # staging directory can be removed immediately after install.
        built = os.path.dirname(
            os.path.realpath(os.path.join(src, "bundle_manifest.toml"))
        )
        staging_root = tempfile.mkdtemp(prefix="staging_", dir=tmp_dir)
        bundle = os.path.join(staging_root, "robot_bundle")
        shutil.copytree(built, bundle, symlinks=True)

    script = deploy_sh or deploy_script()
    install_env = dict(clean_env() if env is None else env)
    if os.name == "nt":
        install_env.setdefault("MSYS", "winsymlinks:nativestrict")
        shim_dir = tempfile.mkdtemp(prefix="py3shim_", dir=tmp_dir)
        py3_path = os.path.join(shim_dir, "python3")
        with open(py3_path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(f'#!/bin/sh\nexec "{_sh_path(sys.executable)}" "$@"\n')
        os.chmod(py3_path, 0o755)
        install_env["PATH"] = shim_dir + os.pathsep + install_env.get("PATH", "")
    proc = subprocess.run(
        [_bash_exe(), _sh_path(script), "install", _sh_path(bundle), "--prefix", _sh_path(prefix)],
        capture_output=True,
        text=True,
        env=install_env,
        timeout=timeout_s,
    )
    if remove_staging and staging_root is not None and os.path.isdir(staging_root):
        remove_readonly_tree(staging_root)
    installed = os.path.realpath(os.path.join(prefix, "current"))
    return proc, installed, manifest, src


def check_install_ok(
    case: unittest.TestCase,
    install_proc: subprocess.CompletedProcess[str],
) -> None:
    """Assert `deploy.sh install` exited 0 with no warm-up warning."""
    out = install_proc.stdout + install_proc.stderr
    case.assertEqual(install_proc.returncode, 0, out)
    case.assertNotIn("warning: warm-up", install_proc.stderr, out)


def check_no_build_tree_references(
    case: unittest.TestCase,
    installed_dir: str,
    avoid_paths: Iterable[str],
) -> None:
    """Assert no symlink escapes `installed_dir` and no file names `avoid_paths`."""
    avoid_bytes = [(p, p.encode("utf-8")) for p in avoid_paths]
    where = os.path.realpath(installed_dir)
    for parent, dirs, files in os.walk(where):
        for name in dirs + files:
            path = os.path.join(parent, name)
            if os.path.islink(path):
                case.assertTrue(
                    os.path.exists(path),
                    f"{path} is a dangling link to {os.readlink(path)}",
                )
                target = os.path.realpath(path)
                case.assertTrue(
                    target == where or target.startswith(where + os.sep),
                    f"{path} links to {os.readlink(path)}, outside the install",
                )
            elif name in files:
                with open(path, "rb") as handle:
                    data = handle.read()
                for avoided, encoded in avoid_bytes:
                    case.assertNotIn(
                        encoded,
                        data,
                        f"{path} names {avoided}, which the robot does not have",
                    )


def check_boot_command_describes_all_nodes(
    case: unittest.TestCase,
    prefix: str,
    manifest: Mapping[str, object],
    tmp_dir: str,
    *,
    deploy_sh: str | None = None,
    use_boot_command: bool = True,
    expected_node_names: Iterable[str] | None = None,
    install_output: str = "",
    timeout_s: int = DEFAULT_DESCRIBE_TIMEOUT_S,
) -> dict:
    """Run installed `--describe-only` and verify `graph.json` & `config_sha256`."""
    log_dir = tempfile.mkdtemp(prefix="logs_", dir=tmp_dir)
    if use_boot_command:
        cmd = [*boot_command(prefix, deploy_sh=deploy_sh), "--describe-only"]
    else:
        cmd = [os.path.join(prefix, "current", "run.sh"), "--describe-only"]
    if os.name == "nt":
        cmd = [_bash_exe(), _sh_path(cmd[0]), *cmd[1:]]
    proc = subprocess.run(
        cmd,
        cwd=os.path.join(prefix, "current"),
        env=dict(clean_env(), TALOS_LOG_DIR=log_dir),
        capture_output=True,
        text=True,
        timeout=timeout_s,
    )
    out = proc.stdout + "\n" + proc.stderr
    try:
        case.assertEqual(proc.returncode, 0, out)
        sessions = [
            os.path.join(log_dir, name) for name in os.listdir(log_dir)
        ]
        case.assertEqual(len(sessions), 1, out)
        with open(
            os.path.join(sessions[0], "graph.json"), encoding="utf-8"
        ) as handle:
            graph = json.load(handle)
        if expected_node_names is None:
            expected = [node["name"] for node in manifest["nodes"]]
            if "studio" in manifest:
                expected.append(STUDIO_BRIDGE_NAME)
        else:
            expected = list(expected_node_names)
        case.assertEqual(
            sorted(node["name"] for node in graph["nodes"]),
            sorted(expected),
            out,
        )
        for node in graph["nodes"]:
            case.assertTrue(
                node.get("described"),
                f"{node['name']}: {node.get('describe_error')}\n{out}",
            )
        case.assertTrue(manifest["config_sha256"])
        case.assertEqual(graph["config_sha256"], manifest["config_sha256"])
        return graph
    except AssertionError:
        kept = preserve_failure_artifacts(
            log_dir, install_output=install_output, describe_output=out
        )
        if kept:
            print(
                f"bundle_smoke_test: failure artifacts preserved: {kept}",
                file=sys.stderr,
            )
        raise


def check_lazy_native_imports(
    case: unittest.TestCase,
    installed_dir: str,
    manifest: Mapping[str, object],
    lazy_native_imports: Mapping[str, Iterable[str]],
    tmp_dir: str,
    *,
    timeout_s: int = DEFAULT_IMPORT_TIMEOUT_S,
) -> None:
    """Verify lazy native modules import from inside `installed_dir`."""
    python_nodes = {
        n["name"]: n
        for n in manifest["nodes"]
        if n["language"] == "python"
    }
    case.assertLessEqual(set(lazy_native_imports), set(python_nodes))
    env_base = clean_env()
    for name, modules in lazy_native_imports.items():
        module_list = list(modules)
        venvs = python_venvs(installed_dir, python_nodes[name])
        case.assertEqual(len(venvs), 1, (name, venvs))
        # Match rules_python's stage-2 bootstrap: RUNFILES_DIR plus the venv's
        # site-packages, whose bazel.pth wires up the node's imports.
        runfiles_dir = os.path.join(
            installed_dir, f"{python_nodes[name]['binary']}.runfiles"
        )
        sites = glob.glob(
            os.path.join(
                os.path.dirname(os.path.dirname(venvs[0])),
                "lib",
                "python3.*",
                "site-packages",
            )
        )
        case.assertEqual(len(sites), 1, (name, sites))
        proc = subprocess.run(
            [
                venvs[0],
                "-c",
                "import importlib, json, os, site, sys; "
                "site.addsitedir(sys.argv[1]); print(json.dumps("
                "[os.path.realpath(importlib.import_module(m).__file__) "
                "for m in sys.argv[2:]]))",
                sites[0],
                *module_list,
            ],
            capture_output=True,
            text=True,
            env=dict(env_base, RUNFILES_DIR=runfiles_dir),
            cwd=tmp_dir,
            timeout=timeout_s,
        )
        case.assertEqual(proc.returncode, 0, f"{name}: {proc.stderr}")
        for module, path in zip(module_list, json.loads(proc.stdout)):
            case.assertTrue(
                path.startswith(installed_dir + os.sep),
                f"{name}: {module} from {path}",
            )


def check_single_python_interpreter(
    case: unittest.TestCase,
    installed_dir: str,
    manifest: Mapping[str, object],
    *,
    timeout_s: int = DEFAULT_PYTHON_PROBE_TIMEOUT_S,
) -> None:
    """Verify every Python node runs its runtime's one deduplicated binary."""
    env_base = clean_env()
    ran: set[str] = set()
    for node in manifest["nodes"]:
        if node["language"] != "python":
            continue
        venvs = python_venvs(installed_dir, node)
        case.assertTrue(venvs, node["name"])
        for venv in venvs:
            proc = subprocess.run(
                [
                    venv,
                    "-I",
                    "-S",
                    "-c",
                    "import os, sys; print(os.path.normpath(sys.executable))",
                ],
                capture_output=True,
                text=True,
                env=env_base,
                timeout=timeout_s,
            )
            case.assertEqual(proc.returncode, 0, proc.stderr)
            ran.add(os.path.realpath(proc.stdout.strip()))
    case.assertTrue(ran)
    by_repo: dict[str, set[str]] = {}
    for interpreter in ran:
        rel = os.path.relpath(interpreter, installed_dir)
        parts = rel.split(os.sep)
        case.assertEqual(parts[0], "python", rel)
        by_repo.setdefault(parts[1], set()).add(interpreter)
    for repo, interpreters in by_repo.items():
        case.assertEqual(len(interpreters), 1, (repo, interpreters))
        interpreter = interpreters.pop()
        size = os.path.getsize(interpreter)
        copies = [
            os.path.relpath(path, installed_dir)
            for parent, _, files in os.walk(installed_dir)
            for path in (os.path.join(parent, filename) for filename in files)
            if os.path.getsize(path) == size
            and filecmp.cmp(path, interpreter, shallow=False)
        ]
        case.assertEqual(len(copies), 1, (repo, copies))


def check_studio_drive_dashboard(
    case: unittest.TestCase,
    prefix: str,
    installed_dir: str,
    manifest: Mapping[str, object],
    tmp_dir: str,
    *,
    hang_s: int = DEFAULT_HANG_S,
    stop_wait_s: int = DEFAULT_STOP_WAIT_S,
    pages: Iterable[str] = DEFAULT_STUDIO_PAGES,
    drive_path: str = DEFAULT_DRIVE_PATH,
    cleanup_shm_objects: Iterable[str] = (),
    on_session_cleanup: Callable[[str], None] | None = None,
) -> None:
    """Verify installed Studio webroot pages and `/drive` HTTP 200 in `--sim`."""
    studio = manifest.get("studio")
    if not studio:
        case.skipTest("this bundle carries no Studio")
    for page in pages:
        path = os.path.join(installed_dir, studio["webroot"], page)
        case.assertTrue(
            os.path.isfile(path) and not os.path.islink(path), path
        )

    out = tempfile.mkdtemp(prefix="studio_session_", dir=tmp_dir)
    gateway_port, bridge_port = udp_ports()
    ns = f"bundle-studio-{uuid.uuid4().hex}"
    launch_env = clean_env(strip_talos_log_dir=True)
    launch_env["TALOS_SHM_NAMESPACE"] = ns
    # Loopback remote: `--sim` refuses any non-loopback target.
    run_cmd = [
        os.path.join(prefix, "current", "run.sh"),
        "--sim",
        "--remote",
        "127.0.0.1",
        "--remote-port",
        str(gateway_port),
        "--local-port",
        str(bridge_port),
        "--studio-http-port",
        "0",
        "--output-dir",
        out,
        "--duration-s",
        str(hang_s),
    ]
    if os.name == "nt":
        run_cmd = [_bash_exe(), _sh_path(run_cmd[0]), *run_cmd[1:]]
    popen_kw = dict(
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=launch_env,
    )
    if os.name == "nt":
        popen_kw["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
    else:
        popen_kw["start_new_session"] = True
    launch = subprocess.Popen(run_cmd, **popen_kw)
    output: list[str] = []
    up = threading.Event()

    def _read_output() -> None:
        assert launch.stdout is not None
        for line in launch.stdout:
            output.append(line)
            if (
                "Started studio_bridge" in line
                or "studio_bridge will not be restarted again" in line
                or "restarts are disabled" in line
                or "studio_bridge not executable" in line
            ):
                up.set()
        up.set()  # Process exited: nothing more will arrive.

    def _read_http_port() -> int | None:
        for path in glob.glob(os.path.join(out, "*", "manifest.json")):
            try:
                with open(path, encoding="utf-8") as handle:
                    nodes = {n["name"]: n for n in json.load(handle)["nodes"]}
                port = nodes.get(STUDIO_BRIDGE_NAME, {}).get("http_port")
                if isinstance(port, int) and port > 0:
                    return port
            except (OSError, json.JSONDecodeError, KeyError):
                pass
        return None

    reader = threading.Thread(target=_read_output, daemon=True)
    reader.start()
    try:
        try:
            case.assertTrue(
                up.wait(hang_s),
                "no studio_bridge line; the launch printed:\n"
                + "".join(output[-OUTPUT_TAIL_LINES:]),
            )
            log = "".join(output)
            case.assertIn("Started studio_bridge", log, log)
            http_port = _read_http_port()
            if http_port is None:
                wait = threading.Event()
                for _ in range(hang_s * HTTP_PORT_POLL_STEPS_PER_S):
                    http_port = _read_http_port()
                    if http_port is not None or launch.poll() is not None:
                        break
                    wait.wait(HTTP_PORT_POLL_INTERVAL_S)
            case.assertIsNotNone(
                http_port,
                f"manifest.json did not record studio_bridge http_port:\n{log}",
            )
            url = f"http://127.0.0.1:{http_port}{drive_path}"
            try:
                with urllib.request.urlopen(url, timeout=hang_s) as answer:
                    status, body = answer.status, answer.read().decode()
            except urllib.error.HTTPError as error:
                status, body = error.code, error.read().decode()
            case.assertEqual(status, 200, body)
            case.assertIn("<html", body.lower())

            launch.send_signal(signal.SIGINT)
            case.assertEqual(
                launch.wait(timeout=stop_wait_s), 0, "".join(output)
            )
            manifests = glob.glob(os.path.join(out, "*", "manifest.json"))
            case.assertEqual(len(manifests), 1, manifests)
            with open(manifests[0], encoding="utf-8") as handle:
                nodes = {n["name"]: n for n in json.load(handle)["nodes"]}
            case.assertIn(STUDIO_BRIDGE_NAME, nodes, sorted(nodes))
            case.assertEqual(
                nodes[STUDIO_BRIDGE_NAME].get("http_port"),
                http_port,
                nodes[STUDIO_BRIDGE_NAME],
            )
            runs = [
                (r["exit_code"], r["exit_signal"])
                for r in nodes[STUDIO_BRIDGE_NAME].get("runs", [])
            ]
            case.assertEqual(runs, [(0, 0)], nodes[STUDIO_BRIDGE_NAME])
        except AssertionError as error:
            logs = glob.glob(os.path.join(out, "*", "studio_bridge.log"))
            text = ""
            for log_path in logs:
                with open(log_path, encoding="utf-8", errors="replace") as handle:
                    text += handle.read()[-STUDIO_LOG_TAIL_CHARS:]
            kept = preserve_failure_artifacts(
                out,
                extra_logs={
                    "studio_launch": "".join(output),
                    "studio_bridge.log": text,
                },
                subdir="bundle_studio_failure",
            )
            if kept:
                print(
                    f"bundle_smoke_test: failure artifacts preserved: {kept}",
                    file=sys.stderr,
                )
            raise AssertionError(
                f"{error}\n--- studio_bridge.log ---\n"
                f"{text or '(none written)'}"
            ) from None
    finally:
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
        reader.join(timeout=stop_wait_s)
        if launch.stdout is not None:
            launch.stdout.close()
        unlink_shm_objects(ns, cleanup_shm_objects)
        if on_session_cleanup is not None:
            on_session_cleanup(ns)


class BundleSmokeTestMixin:
    """Reusable `unittest.TestCase` mixin for installed `talos_bundle` checks.

    Combine with `unittest.TestCase` or construct via
    `make_bundle_smoke_test_case(...)`.
    """

    BUNDLE_RLOCATION: str = ""
    BUNDLE_ENV_VAR: str = "BUNDLE"
    DEPLOY_SH_ENV_VAR: str = "DEPLOY_SH"
    DEFAULT_DEPLOY_SH_RLOCATION: str = DEFAULT_DEPLOY_SH_RLOCATION
    LAZY_NATIVE_IMPORTS: Mapping[str, Iterable[str]] = {}
    CHECK_DRIVE: bool = True
    CHECK_BOOT_COMMAND: bool = True
    CHECK_SINGLE_INTERPRETER: bool = True
    CHECK_NO_BUILD_TREE_REFS: bool = False
    DEREFERENCE_SYMLINKS: bool = True
    CLEANUP_SHM_OBJECTS: tuple[str, ...] = ()
    ON_SESSION_CLEANUP: Callable[[str], None] | None = None
    STUDIO_PAGES: tuple[str, ...] = DEFAULT_STUDIO_PAGES
    DRIVE_PATH: str = DEFAULT_DRIVE_PATH
    HANG_S: int = DEFAULT_HANG_S
    STOP_WAIT_S: int = DEFAULT_STOP_WAIT_S
    INSTALL_TIMEOUT_S: int = DEFAULT_INSTALL_TIMEOUT_S

    @classmethod
    def setUpClass(cls) -> None:
        bundle_rel = (
            os.environ.get(cls.BUNDLE_ENV_VAR) if cls.BUNDLE_ENV_VAR else None
        ) or cls.BUNDLE_RLOCATION
        if not bundle_rel:
            raise ValueError(
                "BUNDLE_RLOCATION (or BUNDLE_ENV_VAR) must be configured"
            )
        cls.deploy_sh = deploy_script(
            cls.DEPLOY_SH_ENV_VAR, cls.DEFAULT_DEPLOY_SH_RLOCATION
        )
        cls.tmp = tempfile.TemporaryDirectory(
            dir=os.environ.get("TEST_TMPDIR")
        )
        cls.prefix = os.path.join(cls.tmp.name, "prefix")
        cls.install, cls.installed, cls.manifest, cls.src = install_bundle(
            bundle_rel,
            cls.prefix,
            tmp_dir=cls.tmp.name,
            deploy_sh=cls.deploy_sh,
            dereference_symlinks=cls.DEREFERENCE_SYMLINKS,
            remove_staging=cls.CHECK_NO_BUILD_TREE_REFS,
            timeout_s=cls.INSTALL_TIMEOUT_S,
        )
        cls.avoid_paths = (
            build_tree_paths(cls.src, cls.deploy_sh)
            if cls.CHECK_NO_BUILD_TREE_REFS
            else []
        )

    @classmethod
    def tearDownClass(cls) -> None:
        # deploy.sh installs read-only; make directories removable again.
        chmod_dirs_writable(cls.tmp.name)
        cls.tmp.cleanup()

    def setUp(self) -> None:
        check_install_ok(self, self.install)

    def test_boot_command_describes_every_node_from_the_install(self) -> None:
        if self.CHECK_NO_BUILD_TREE_REFS:
            check_no_build_tree_references(
                self, self.installed, self.avoid_paths
            )
        check_boot_command_describes_all_nodes(
            self,
            self.prefix,
            self.manifest,
            self.tmp.name,
            deploy_sh=self.deploy_sh,
            use_boot_command=self.CHECK_BOOT_COMMAND,
            install_output=self.install.stdout + self.install.stderr,
        )

    def test_native_wheels_import_from_the_install(self) -> None:
        if not self.LAZY_NATIVE_IMPORTS:
            return
        check_lazy_native_imports(
            self,
            self.installed,
            self.manifest,
            self.LAZY_NATIVE_IMPORTS,
            self.tmp.name,
        )

    def test_every_python_node_runs_its_runtimes_one_interpreter(self) -> None:
        if not self.CHECK_SINGLE_INTERPRETER:
            return
        check_single_python_interpreter(self, self.installed, self.manifest)

    def test_installed_bridge_serves_the_driver_dashboard(self) -> None:
        if not self.CHECK_DRIVE:
            return
        check_studio_drive_dashboard(
            self,
            self.prefix,
            self.installed,
            self.manifest,
            self.tmp.name,
            hang_s=self.HANG_S,
            stop_wait_s=self.STOP_WAIT_S,
            pages=self.STUDIO_PAGES,
            drive_path=self.DRIVE_PATH,
            cleanup_shm_objects=self.CLEANUP_SHM_OBJECTS,
            on_session_cleanup=self.ON_SESSION_CLEANUP,
        )


def make_bundle_smoke_test_case(
    bundle_rlocation: str,
    *,
    bundle_env_var: str = "BUNDLE",
    deploy_sh_env_var: str = "DEPLOY_SH",
    default_deploy_sh_rlocation: str = DEFAULT_DEPLOY_SH_RLOCATION,
    lazy_native_imports: Mapping[str, Iterable[str]] | None = None,
    check_drive: bool = True,
    check_boot_command: bool = True,
    check_single_interpreter: bool = True,
    check_no_build_tree_refs: bool = False,
    dereference_symlinks: bool = True,
    cleanup_shm_objects: Iterable[str] = (),
    on_session_cleanup: Callable[[str], None] | None = None,
    studio_pages: Iterable[str] = DEFAULT_STUDIO_PAGES,
    drive_path: str = DEFAULT_DRIVE_PATH,
    hang_s: int = DEFAULT_HANG_S,
    stop_wait_s: int = DEFAULT_STOP_WAIT_S,
    install_timeout_s: int = DEFAULT_INSTALL_TIMEOUT_S,
    class_name: str = "InstalledBundleTest",
) -> type[unittest.TestCase]:
    """Build a parameterized `unittest.TestCase` for an installed talOS bundle."""
    frozen_imports = {
        name: tuple(mods)
        for name, mods in (lazy_native_imports or {}).items()
    }
    attrs = {
        "BUNDLE_RLOCATION": bundle_rlocation,
        "BUNDLE_ENV_VAR": bundle_env_var,
        "DEPLOY_SH_ENV_VAR": deploy_sh_env_var,
        "DEFAULT_DEPLOY_SH_RLOCATION": default_deploy_sh_rlocation,
        "LAZY_NATIVE_IMPORTS": frozen_imports,
        "CHECK_DRIVE": check_drive,
        "CHECK_BOOT_COMMAND": check_boot_command,
        "CHECK_SINGLE_INTERPRETER": check_single_interpreter,
        "CHECK_NO_BUILD_TREE_REFS": check_no_build_tree_refs,
        "DEREFERENCE_SYMLINKS": dereference_symlinks,
        "CLEANUP_SHM_OBJECTS": tuple(cleanup_shm_objects),
        "ON_SESSION_CLEANUP": staticmethod(on_session_cleanup)
        if on_session_cleanup is not None
        else None,
        "STUDIO_PAGES": tuple(studio_pages),
        "DRIVE_PATH": drive_path,
        "HANG_S": hang_s,
        "STOP_WAIT_S": stop_wait_s,
        "INSTALL_TIMEOUT_S": install_timeout_s,
    }
    return type(class_name, (BundleSmokeTestMixin, unittest.TestCase), attrs)
