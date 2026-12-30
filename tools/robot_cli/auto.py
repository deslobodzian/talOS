"""`robot auto` verb: launch the local Autonomous & Spatial Path Builder.

Starts `//studio/auto:auto_builder` on loopback, waits for its `listening
127.0.0.1:<port>` readiness line, and opens a chromeless Chromium/Edge app
window (macOS, Linux, and Windows) with automatic default-browser fallback.

Strictly Python 3.9+ stdlib syntax (REQ-OPS-56).
"""

import argparse
import ntpath
import os
import posixpath
import re
import shutil
import signal
import subprocess
import sys
from typing import Callable, List, Mapping, Optional, Tuple
import webbrowser

from . import config, workspace

# 5807 avoids Studio (5800), Studio agent (5804), review (5805), and Theia
# (5806) while keeping a stable origin so browser localStorage persists.
DEFAULT_AUTO_PORT = 5807
MIN_AUTO_PORT = 0
SHUTDOWN_TIMEOUT_S = 5.0

AUTO_CONFIG_CANDIDATES: Tuple[Tuple[str, ...], ...] = (
    ("main_processor", "configuration", "robot.toml"),
    ("configuration", "robot.toml"),
    ("robot.toml",),
)

_LISTENING_RE = re.compile(r"^listening\s+(127\.0\.0\.1:(\d+))$")

_MACOS_APP_BROWSERS: Tuple[str, ...] = (
    "Google Chrome.app/Contents/MacOS/Google Chrome",
    "Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
    "Chromium.app/Contents/MacOS/Chromium",
    "Brave Browser.app/Contents/MacOS/Brave Browser",
)

_POSIX_PATH_BROWSERS: Tuple[str, ...] = (
    "google-chrome",
    "google-chrome-stable",
    "chromium",
    "chromium-browser",
    "microsoft-edge",
    "microsoft-edge-stable",
    "brave-browser",
)

_WINDOWS_PATH_BROWSERS: Tuple[str, ...] = (
    "msedge",
    "msedge.exe",
    "chrome",
    "chrome.exe",
    "chromium",
    "chromium.exe",
    "brave",
    "brave.exe",
)

_WINDOWS_INSTALL_BROWSERS: Tuple[Tuple[str, ...], ...] = (
    ("Microsoft", "Edge", "Application", "msedge.exe"),
    ("Google", "Chrome", "Application", "chrome.exe"),
    ("Chromium", "Application", "chrome.exe"),
    ("BraveSoftware", "Brave-Browser", "Application", "brave.exe"),
)

_WINDOWS_INSTALL_ENV_KEYS: Tuple[str, ...] = (
    "PROGRAMFILES",
    "PROGRAMFILES(X86)",
    "LOCALAPPDATA",
)


def _validate_auto_port(port: Optional[int]) -> int:
    if port is None:
        return DEFAULT_AUTO_PORT
    if (isinstance(port, bool) or not isinstance(port, int)
            or not (MIN_AUTO_PORT <= port <= config.MAX_TCP_PORT)):
        raise ValueError(
            f"invalid --port {port!r}: must be an integer in "
            f"[{MIN_AUTO_PORT}, {config.MAX_TCP_PORT}]"
        )
    return port


def _find_robot_toml(robot_dir: str) -> Optional[str]:
    for rel_parts in AUTO_CONFIG_CANDIDATES:
        candidate = os.path.join(robot_dir, *rel_parts)
        if os.path.isfile(candidate):
            return candidate
    return None


def _resolve_user_path(raw_path: str, base_cwd: str) -> str:
    if os.path.isabs(raw_path):
        return os.path.abspath(raw_path)
    return os.path.abspath(os.path.join(base_cwd, raw_path))


def _resolve_workspace_args(
    args: argparse.Namespace, repo_abs: str, base_cwd: str
) -> Tuple[List[str], str]:
    """Validate flags and return `(auto_builder_flags, display_label)`."""
    demo = bool(getattr(args, "demo", False))
    raw_dir = getattr(args, "dir", None)
    raw_config = getattr(args, "config", None)

    if demo and (raw_dir or raw_config):
        raise ValueError("cannot combine --demo with a directory or --config")

    if demo:
        return ["--demo"], "demo"

    builder_args: List[str] = []
    if raw_dir:
        robot_dir = _resolve_user_path(raw_dir, base_cwd)
        if not os.path.isdir(robot_dir):
            raise FileNotFoundError(f"robot directory not found: {robot_dir}")
        builder_args.extend(["--robot-dir", robot_dir])
    else:
        robot_dir = repo_abs

    if raw_config:
        config_abs = _resolve_user_path(raw_config, base_cwd)
        if not os.path.isfile(config_abs):
            raise FileNotFoundError(f"robot config not found: {config_abs}")
        builder_args.extend(["--config", config_abs])
        return builder_args, f"config: {config_abs}"

    if not raw_dir:
        builder_args.extend(["--robot-dir", robot_dir])

    if _find_robot_toml(robot_dir) is None:
        raise FileNotFoundError(
            f"no robot.toml found under {robot_dir} "
            "(checked main_processor/configuration/robot.toml, "
            "configuration/robot.toml, robot.toml); "
            "pass a robot directory, --config PATH, or --demo"
        )
    return builder_args, f"workspace: {robot_dir}"


def find_app_browser(
    *,
    platform_name: Optional[str] = None,
    environ: Optional[Mapping[str, str]] = None,
    which: Callable[[str], Optional[str]] = shutil.which,
    isfile: Callable[[str], bool] = os.path.isfile,
) -> Optional[str]:
    """Locate a Chromium-family browser supporting `--app=<url>`.

    Checks `$TALOS_BROWSER` first, then platform-standard app bundles / install
    locations and `PATH` across macOS, Windows, and Linux.
    """
    plat = sys.platform if platform_name is None else platform_name
    env = os.environ if environ is None else environ

    override = (env.get("TALOS_BROWSER") or "").strip()
    if override:
        if isfile(override):
            return override
        resolved = which(override)
        if resolved:
            return resolved
        config.warn(
            f"TALOS_BROWSER={override!r} was not found; falling back to auto-detection"
        )

    if plat == "darwin":
        roots = ["/Applications"]
        home = env.get("HOME", "")
        if home:
            roots.append(posixpath.join(home, "Applications"))
        for root in roots:
            for rel in _MACOS_APP_BROWSERS:
                cand = posixpath.join(root, rel)
                if isfile(cand):
                    return cand
        for name in _POSIX_PATH_BROWSERS:
            found = which(name)
            if found:
                return found
        return None

    if plat == "win32":
        for name in _WINDOWS_PATH_BROWSERS:
            found = which(name)
            if found:
                return found
        for env_key in _WINDOWS_INSTALL_ENV_KEYS:
            root = env.get(env_key, "")
            if not root:
                continue
            for rel_parts in _WINDOWS_INSTALL_BROWSERS:
                cand = ntpath.join(root, *rel_parts)
                if isfile(cand):
                    return cand
        return None

    for name in _POSIX_PATH_BROWSERS:
        found = which(name)
        if found:
            return found
    return None


def parse_listening_url(line: str) -> Optional[str]:
    """Parse `listening 127.0.0.1:<port>` into a validated loopback HTTP URL."""
    match = _LISTENING_RE.match(line.strip())
    if not match:
        return None
    port = int(match.group(2))
    if not (1 <= port <= config.MAX_TCP_PORT):
        return None
    return f"http://{match.group(1)}"


def _detached_spawn_kwargs(platform_name: str) -> dict:
    kwargs: dict = {
        "stdin": subprocess.DEVNULL,
        "stdout": subprocess.DEVNULL,
        "stderr": subprocess.DEVNULL,
    }
    if platform_name == "win32":
        create_group = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        detached = getattr(subprocess, "DETACHED_PROCESS", 0)
        kwargs["creationflags"] = create_group | detached
    else:
        kwargs["start_new_session"] = True
    return kwargs


def open_auto_ui(
    url: str,
    *,
    prefer_browser: bool = False,
    platform_name: Optional[str] = None,
    environ: Optional[Mapping[str, str]] = None,
    which: Callable[[str], Optional[str]] = shutil.which,
    isfile: Callable[[str], bool] = os.path.isfile,
    popen: Callable[..., subprocess.Popen] = subprocess.Popen,
    browser_open: Callable[[str], bool] = webbrowser.open,
) -> str:
    """Launch Auto Builder UI in an app window or fallback browser tab.

    Returns `"app"`, `"browser"`, or `"none"`.
    """
    plat = sys.platform if platform_name is None else platform_name

    if not prefer_browser:
        browser = find_app_browser(
            platform_name=plat, environ=environ, which=which, isfile=isfile
        )
        if browser:
            try:
                popen([browser, f"--app={url}"], **_detached_spawn_kwargs(plat))
                return "app"
            except OSError as exc:
                config.warn(
                    f"could not launch app window via {browser}: {exc}; "
                    "falling back to default browser"
                )

    try:
        if browser_open(url):
            return "browser"
    except OSError as exc:
        config.warn(f"could not open default browser: {exc}")
    config.warn(f"open {url} manually in your browser")
    return "none"


def _server_spawn_kwargs(platform_name: str) -> dict:
    """Spawn `bazel run` in its own process group so shutdown stops both
    bazelisk and its child `auto_builder` without leaving port-holding orphans.
    """
    if platform_name == "win32":
        return {"creationflags": getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)}
    return {"start_new_session": True}


def _stop_process(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    use_pgroup = os.name != "nt" and getattr(proc, "pid", None) is not None
    try:
        if use_pgroup:
            os.killpg(proc.pid, signal.SIGTERM)
        else:
            proc.terminate()
    except OSError:
        return
    try:
        proc.wait(timeout=SHUTDOWN_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        try:
            if use_pgroup:
                os.killpg(proc.pid, signal.SIGKILL)
            else:
                proc.kill()
        except OSError:
            pass
        proc.wait()


def cmd_auto(args: argparse.Namespace, repo_dir: str) -> int:
    port = _validate_auto_port(getattr(args, "port", None))
    prefer_browser = bool(getattr(args, "browser", False))
    no_open = bool(getattr(args, "no_open", False))

    repo_abs = os.path.realpath(repo_dir)
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    builder_args, label = _resolve_workspace_args(args, repo_abs, base_cwd)

    siblings = workspace.discover_sibling_deps(repo_abs)
    talos_dir = workspace._find_talos_dir(repo_abs, siblings)
    if not talos_dir:
        raise RuntimeError(
            "could not locate local talOS checkout containing "
            "//studio/auto:auto_builder"
        )

    cmd = [
        workspace.resolve_bazel_exe(), "run", "//studio/auto:auto_builder", "--",
        *builder_args,
        "--port", str(port),
    ]
    config.say(f"starting Auto Builder ({label})...")

    proc = subprocess.Popen(
        cmd,
        cwd=talos_dir,
        stdout=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
        bufsize=1,
        **_server_spawn_kwargs(sys.platform),
    )
    opened = False
    try:
        if proc.stdout is not None:
            for line in proc.stdout:
                url = parse_listening_url(line)
                if url is not None and not opened:
                    opened = True
                    config.say(f"Auto Builder: {url} ({label}; Ctrl+C to stop)")
                    if not no_open:
                        open_auto_ui(url, prefer_browser=prefer_browser)
                    continue
                sys.stdout.write(line)
                sys.stdout.flush()
        return proc.wait()
    except KeyboardInterrupt:
        _stop_process(proc)
        if opened:
            config.say("Auto Builder stopped")
            return 0
        raise
    finally:
        if proc.stdout is not None:
            proc.stdout.close()
        _stop_process(proc)
