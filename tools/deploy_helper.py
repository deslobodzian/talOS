#!/usr/bin/env python3
"""Standalone stdlib-only helper for `tools/deploy.sh`.

Runs on companion and pit hosts without Bazel under the `python3` on PATH
(which may be macOS's system Python 3.9), so this file uses strictly Python
3.9+ stdlib syntax and zero non-stdlib imports. Invoked under isolated mode
(`python3 -I deploy_helper.py <subcommand> ...`) so `cwd`, `PYTHONPATH`, and
user site-packages cannot hijack imports.
"""

from __future__ import annotations

import collections
import datetime
import json
import os
import re
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import time
import uuid
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

pwd = None if sys.platform == "win32" else __import__("pwd")

DEFAULT_WARM_UP_TIMEOUT_S = 60.0
STDERR_TAIL_BYTES = 4096
WARM_UP_WARN_EXIT_CODE = 42
INTERRUPTED_EXIT_CODE = 130
DEFAULT_NODE_TAIL_LINES = 80
DEFAULT_LAUNCHD_TAIL_LINES = 20
NS_PER_S = 1e9
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16
LOGS_DIR_MODE = 0o755

SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
STOP_SIGNALS = tuple(s for s in (signal.SIGTERM, signal.SIGINT, getattr(signal, "SIGHUP", None)) if s is not None)
WARM_UP_STRIPPED_ENV_VARS = (
    "BUILD_WORKSPACE_DIRECTORY", "RUNFILES_DIR", "RUNFILES_MANIFEST_FILE",
    "JAVA_RUNFILES", "PYTHON_RUNFILES", "PYTHONPATH", "VIRTUAL_ENV", "PYTHONHOME",
)
PMSET_BOOT_EXPECTED: Tuple[Tuple[str, str], ...] = (("autorestart", "1"), ("sleep", "0"))
NON_DARWIN_BOOT_CHECK_NOTE = (
    "boot-check covers macOS only; on Linux set the firmware to power on after AC loss"
)

# Child loader run on macOS so every .so/.dylib pays dyld's first-load charge
# from its installed path before selection; writes one line per load to argv[2].
NATIVE_LOADER_SCRIPT = (
    "import ctypes, os, sys\n"
    "for root, _, files in os.walk(sys.argv[1]):\n"
    "    for name in sorted(files):\n"
    "        path = os.path.join(root, name)\n"
    "        if name.endswith(('.so', '.dylib')) and not os.path.islink(path):\n"
    "            try:\n"
    "                ctypes.CDLL(path, mode=os.RTLD_LAZY | os.RTLD_LOCAL)\n"
    "            except OSError:\n"
    "                pass\n"
    "            os.write(int(sys.argv[2]), b'loaded\\n')\n"
    "os._exit(0)\n"
)


def _contains_path(outer: str, path: str) -> bool:
    try:
        return os.path.commonpath([outer, path]) == outer
    except ValueError:
        return False


def select_bundle(target: str, link: str) -> int:
    """Atomically replace symlink `link` so it points to `target`."""
    temporary = link + ".tmp." + uuid.uuid4().hex
    try:
        is_dir = os.path.isdir(os.path.join(os.path.dirname(link), target))
        os.symlink(target, temporary, target_is_directory=is_dir)
        if os.name == "nt" and os.path.lexists(link):
            os.unlink(link)
        os.replace(temporary, link)
    finally:
        if os.path.lexists(temporary):
            os.unlink(temporary)
    return 0


def path_contains(outer_raw: str, inner_raw: str) -> int:
    """Return 0 iff realpath(inner) lies within realpath(outer), else 1."""
    return 0 if _contains_path(os.path.realpath(outer_raw), os.path.realpath(inner_raw)) else 1


# --- warm-up ----------------------------------------------------------------


class _WarmUpRefused(Exception):
    pass


class _WarmUpInterrupted(Exception):
    pass


def _warm_up_warn(message: str) -> None:
    print(f"deploy: warning: warm-up: {message}", file=sys.stderr, flush=True)


def _inside_bundle(field: str, raw: Any) -> str:
    """Validate `raw` as a normalized relative path staying inside the bundle."""
    if not isinstance(raw, str) or not raw or os.path.isabs(raw):
        raise _WarmUpRefused(f"{field} is not a relative path inside the bundle: {raw!r}")
    norm = os.path.normpath(raw)
    if norm == os.pardir or norm.startswith(os.pardir + os.sep):
        raise _WarmUpRefused(f"{field} escapes the bundle: {raw!r}")
    return norm


def parse_warm_up_members(bundle: str) -> List[Tuple[str, str, List[str]]]:
    """Parse `bundle_manifest.toml` into `(label, binary, argv)` warm-up targets.

    Matches `talOS/launcher/roster.cc LoadBundle` refusals so no untrusted or
    escaping path ever executes during warm-up.
    """
    manifest_path = os.path.join(bundle, "bundle_manifest.toml")
    if not os.path.isfile(manifest_path):
        raise _WarmUpRefused("is missing or not a regular file")
    try:
        with open(manifest_path, encoding="utf-8") as handle:
            lines = handle.read().splitlines()
    except (OSError, ValueError) as exc:
        raise _WarmUpRefused(f"cannot be read ({exc})")

    config: Any = None
    tables: List[Tuple[str, Dict[str, Any]]] = []
    section: Optional[str] = None
    for raw_line in lines:
        line = raw_line.strip()
        if line.startswith("["):
            section = line
            if section in ("[[nodes]]", "[studio]"):
                tables.append((section, {}))
            continue
        key, sep, value_raw = line.partition(" = ")
        if not sep:
            continue
        try:
            value = json.loads(value_raw)
        except ValueError:
            continue
        if section is None and key == "config_path":
            config = value
        elif section in ("[[nodes]]", "[studio]"):
            tables[-1][1][key] = value

    if not isinstance(config, str):
        raise _WarmUpRefused("names no config_path")
    _inside_bundle("config_path", config)

    pairs: List[Tuple[str, str]] = []
    for sec_name, table in tables:
        if sec_name == "[[nodes]]":
            if isinstance(table.get("name"), str) and isinstance(table.get("binary"), str):
                pairs.append((table["name"], _inside_bundle("nodes.binary", table["binary"])))
            continue
        if not isinstance(table.get("bridge"), str) or not isinstance(table.get("webroot"), str):
            raise _WarmUpRefused("has a [studio] without both bridge and webroot")
        _inside_bundle("[studio].webroot", table["webroot"])
        pairs.append(("studio_bridge", _inside_bundle("[studio].bridge", table["bridge"])))

    members: List[Tuple[str, str, List[str]]] = [
        (label, binary, ["--describe", "--config", config]) for label, binary in pairs
    ]
    members.append(("launcher", "launcher", ["--help"]))
    return members


def _count_native_libraries(bundle: str) -> int:
    return sum(
        1
        for root, _, files in os.walk(bundle)
        for name in files
        if name.endswith((".so", ".dylib")) and not os.path.islink(os.path.join(root, name))
    )


def _format_exit_code(code: int) -> str:
    if code < 0:
        try:
            return f"killed by {signal.Signals(-code).name}"
        except ValueError:
            return f"killed by signal {-code}"
    return f"exited {code}"


def _format_count(done: int, total: int) -> str:
    return f"{done}" if done == total else f"{done} of {total}"


def run_warm_up(
    bundle: str,
    bound_text: str,
    *,
    platform_name: Optional[str] = None,
    monotonic: Callable[[], float] = time.monotonic,
    install_signals: bool = True,
) -> int:
    """Warm every bundle member sequentially under a per-member timeout bound."""
    try:
        bound_s = float(bound_text)
    except ValueError:
        bound_s = 0.0
    if not bound_s > 0.0:
        _warm_up_warn(
            f"bound {bound_text!r} is not a positive number of seconds; "
            f"using {int(DEFAULT_WARM_UP_TIMEOUT_S)}"
        )
        bound_s = DEFAULT_WARM_UP_TIMEOUT_S

    try:
        members = parse_warm_up_members(bundle)
    except _WarmUpRefused as exc:
        _warm_up_warn(f"bundle_manifest.toml {exc}; nothing warmed, the graph check judges the bundle")
        return WARM_UP_WARN_EXIT_CODE

    eff_platform = sys.platform if platform_name is None else platform_name
    natives = _count_native_libraries(bundle) if eff_platform == "darwin" else 0
    if natives:
        members.append(("native libraries", sys.executable, ["-c", NATIVE_LOADER_SCRIPT, bundle]))

    env = {k: v for k, v in os.environ.items() if k not in WARM_UP_STRIPPED_ENV_VARS}
    env["PATH"] = os.path.join(bundle, "bin") + os.pathsep + env.get("PATH", "")
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    state: Dict[str, Any] = {"interrupted_by": None, "defer_interrupt": False}

    def on_signal(signum: int, _frame: Any) -> None:
        state["interrupted_by"] = signum
        if not state["defer_interrupt"]:
            state["defer_interrupt"] = True
            raise _WarmUpInterrupted(signum)

    previous_handlers: Dict[int, Any] = (
        {num: signal.signal(num, on_signal) for num in STOP_SIGNALS} if install_signals else {}
    )

    def kill_group(proc: subprocess.Popen) -> None:
        was_deferred = state["defer_interrupt"]
        state["defer_interrupt"] = True
        try:
            if proc.poll() is None:
                try:
                    if os.name == "nt":
                        proc.kill()
                    else:
                        os.killpg(proc.pid, signal.SIGKILL)
                except (OSError, ProcessLookupError):
                    pass
            proc.wait()
        finally:
            state["defer_interrupt"] = was_deferred

    def warm_one(
        label: str, binary: str, args: List[str], err_file: Any, marks_file: Optional[Any] = None,
    ) -> Optional[str]:
        if state["interrupted_by"] is not None:
            raise _WarmUpInterrupted(state["interrupted_by"])
        proc: Optional[subprocess.Popen] = None
        passed = (marks_file.fileno(),) if marks_file is not None else ()
        why: Optional[str] = None
        code: Optional[int] = None
        # Defer raising outside proc.wait() so interrupts always reach kill_group(proc).
        state["defer_interrupt"] = True
        try:
            try:
                popen_kw: Dict[str, Any] = {"cwd": bundle, "env": env, "stdin": subprocess.DEVNULL,
                                            "stdout": subprocess.DEVNULL, "stderr": err_file}
                if os.name == "nt":
                    popen_kw["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
                else:
                    popen_kw["pass_fds"], popen_kw["start_new_session"] = passed, True
                proc = subprocess.Popen(
                    [os.path.join(bundle, binary)] + args + [str(fd) for fd in passed],
                    **popen_kw,
                )
            except OSError as exc:
                _warm_up_warn(f"{label}: cannot run {binary}: {exc}")
                why = "could not run"
            else:
                try:
                    state["defer_interrupt"] = False
                    try:
                        if state["interrupted_by"] is not None:
                            raise _WarmUpInterrupted(state["interrupted_by"])
                        code = proc.wait(timeout=bound_s)
                    finally:
                        state["defer_interrupt"] = True
                except subprocess.TimeoutExpired:
                    _warm_up_warn(f"{label}: still running after {bound_s:g} s; killed")
                    why = f"killed at the {bound_s:g} s bound"
        finally:
            if proc is not None:
                kill_group(proc)
            state["defer_interrupt"] = False
        if state["interrupted_by"] is not None:
            raise _WarmUpInterrupted(state["interrupted_by"])
        if why is not None:
            return why
        if code == 0:
            return None
        assert code is not None
        err_file.seek(0)
        said = [
            ln.strip()
            for ln in err_file.read()[-STDERR_TAIL_BYTES:].decode(errors="replace").splitlines()
            if ln.strip()
        ]
        cause = next((ln for ln in reversed(said) if "error" in ln.lower()), said[-1] if said else "")
        ended_text = _format_exit_code(code)
        _warm_up_warn(f"{label}: {ended_text}" + (f": {cause}" if cause else ""))
        return ended_text

    began_s = monotonic()
    finished = loaded = 0
    missed: List[str] = []
    try:
        for index, (label, binary, member_args) in enumerate(members):
            is_native = bool(natives) and index == len(members) - 1
            with tempfile.TemporaryFile() as marks, tempfile.TemporaryFile() as err:
                why = warm_one(label, binary, member_args, err, marks if is_native else None)
                if is_native:
                    marks.seek(0)
                    loaded = marks.read().count(b"\n")
            if why is not None:
                missed.append(f"{label} ({why})")
            elif not is_native:
                finished += 1
    except _WarmUpInterrupted:
        print("deploy: warm-up interrupted; its member was killed", file=sys.stderr, flush=True)
        return INTERRUPTED_EXIT_CODE
    finally:
        for num, handler in previous_handlers.items():
            signal.signal(num, handler)

    summary = f"deploy: warmed {_format_count(finished, len(members) - bool(natives))} members"
    if natives:
        summary += f" and {_format_count(loaded, natives)} native libraries"
    summary += f" in {monotonic() - began_s:.1f} s"
    if missed:
        summary += "; not warmed: " + ", ".join(missed)
    print(summary, flush=True)
    return WARM_UP_WARN_EXIT_CODE if missed else 0


# --- copy-bundle ------------------------------------------------------------


class _CopyStopped(Exception):
    pass


def inspect_bundle_links(bundle: str, dest: str) -> Tuple[List[str], List[str]]:
    """Return `(leaving_relpaths, refusals)` for symlinks in `bundle`."""
    install = os.path.join(os.path.realpath(os.path.dirname(dest)), os.path.basename(dest))
    refusals: List[str] = []

    def check_link(rel: str, path: str, holders: List[str], checked: Set[str]) -> None:
        target = os.readlink(path)
        try:
            mode = os.stat(path).st_mode
        except OSError as exc:
            refusals.append(f"{rel} -> {target}: names nothing ({exc.strerror})")
            return
        if stat.S_ISREG(mode):
            return
        if not stat.S_ISDIR(mode):
            refusals.append(f"{rel} -> {target}: names neither a regular file nor a directory")
            return
        real = os.path.realpath(path)
        ancestors = [bundle, install, os.path.realpath(os.path.dirname(path))] + holders
        if any(_contains_path(real, d) for d in ancestors):
            refusals.append(
                f"{rel} -> {target}: names a directory holding the link, the bundle or the install"
            )
            return
        if real not in checked:
            checked.add(real)
            check_directory(rel, real, holders + [real], checked)

    def check_directory(rel: str, real: str, holders: List[str], checked: Set[str]) -> None:
        try:
            entries = sorted(os.scandir(real), key=lambda e: e.name)
        except OSError as exc:
            refusals.append(f"{rel}: cannot be read ({exc.strerror})")
            return
        for entry in entries:
            sub = os.path.join(rel, entry.name)
            if entry.is_symlink():
                check_link(sub, entry.path, holders, checked)
            elif entry.is_dir(follow_symlinks=False):
                check_directory(sub, entry.path, holders + [entry.path], checked)
            elif not entry.is_file(follow_symlinks=False):
                refusals.append(f"{sub}: is neither a regular file nor a directory")

    leaving: List[str] = []
    checked: Set[str] = set()
    for parent, dirs, files in os.walk(bundle):
        for name in dirs + files:
            path = os.path.join(parent, name)
            if not os.path.islink(path):
                continue
            rel, target = os.path.relpath(path, bundle), os.readlink(path)
            if not os.path.exists(path):
                refusals.append(f"{rel} -> {target}: names nothing")
                continue
            named = os.path.normpath(os.path.join(os.path.dirname(rel), target))
            if (
                os.path.isabs(target) or named == os.pardir
                or named.startswith(os.pardir + os.sep)
                or not _contains_path(bundle, os.path.realpath(path))
            ):
                before = len(refusals)
                check_link(rel, path, [], checked)
                if len(refusals) == before:
                    leaving.append(rel)
    return leaving, refusals


def run_copy_bundle(bundle: str, dest: str, *, install_signals: bool = True) -> int:
    """Validate and copy `bundle` to `dest`, dereferencing links that leave it."""
    def on_stop(signum: int, _frame: Any) -> None:
        for num in STOP_SIGNALS:
            signal.signal(num, signal.SIG_IGN)
        raise _CopyStopped(signum)

    previous_handlers: Dict[int, Any] = (
        {num: signal.signal(num, on_stop) for num in STOP_SIGNALS} if install_signals else {}
    )
    try:
        leaving, refusals = inspect_bundle_links(bundle, dest)
        for refusal in refusals:
            print(f"deploy: error: {refusal}", file=sys.stderr)
        if refusals:
            return 1

        copier: Optional[subprocess.Popen] = None
        try:
            if os.name == "nt":
                shutil.copytree(bundle, dest, symlinks=True)
            else:
                # Block stop signals across Popen so `copier` is always set before raising.
                signal.pthread_sigmask(signal.SIG_BLOCK, STOP_SIGNALS)
                try:
                    copier = subprocess.Popen(["cp", "-RP", bundle, dest])
                finally:
                    signal.pthread_sigmask(signal.SIG_UNBLOCK, STOP_SIGNALS)
                if copier.wait() != 0:
                    return 1
            for rel in leaving:
                path = os.path.join(dest, rel)
                parent = os.path.dirname(path)
                os.chmod(parent, os.stat(parent).st_mode | stat.S_IWUSR)
                os.unlink(path)
                source = os.path.join(bundle, rel)
                if os.path.isdir(source):
                    shutil.copytree(source, path, symlinks=False)
                else:
                    shutil.copy2(source, path)
        except _CopyStopped:
            if copier is not None and copier.poll() is None:
                copier.kill()
                copier.wait()
            return 1
        except (OSError, shutil.Error) as exc:
            print(f"deploy: error: copying a link's target: {exc}", file=sys.stderr)
            return 1
        if leaving:
            print(f"deploy: copied {len(leaving)} links that leave the bundle as the files they name", flush=True)
        return 0
    finally:
        for num, handler in previous_handlers.items():
            signal.signal(num, handler)


# --- boot-check -------------------------------------------------------------


def parse_pmset_value(settings_text: str, key: str) -> str:
    """Extract the value token for `key` from `pmset -g` output."""
    for line in settings_text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0] == key:
            return parts[1]
    return ""


def evaluate_boot_check(
    os_name: str,
    *,
    filevault_status: str = "",
    pmset_output: str = "",
    su_check: str = "not set",
    su_download: str = "not set",
    su_auto_install: str = "not set",
    su_critical: str = "not set",
) -> Tuple[bool, Dict[str, Any], List[str]]:
    """Evaluate host boot readiness; return `(ok, json_payload, text_lines)`."""
    if os_name != "Darwin":
        payload: Dict[str, Any] = {
            "platform": os_name, "ok": True, "checks": [],
            "software_update": {}, "note": NON_DARWIN_BOOT_CHECK_NOTE,
        }
        return True, payload, [f"deploy: {NON_DARWIN_BOOT_CHECK_NOTE}"]

    lines: List[str] = []
    checks: List[Dict[str, Any]] = []
    fv_ok = filevault_status == "FileVault is Off."
    ok = fv_ok
    if fv_ok:
        lines.append("deploy: ok    FileVault is off")
    else:
        detail = filevault_status or "fdesetup status gave no answer"
        lines.append(
            f"deploy: FAIL  {detail}: the LaunchDaemon cannot start before a login; turn FileVault off"
        )
    checks.append({
        "id": "filevault", "ok": fv_ok,
        "actual": filevault_status or "unknown", "expected": "FileVault is Off.",
    })

    for key, want in PMSET_BOOT_EXPECTED:
        have = parse_pmset_value(pmset_output, key)
        passed = have == want
        ok = ok and passed
        if passed:
            lines.append(f"deploy: ok    pmset {key} {have}")
        else:
            lines.append(
                f"deploy: FAIL  pmset {key} is {have or 'not reported'}, want {want} "
                "(deploy.sh enable-boot sets it with sudo pmset -a)"
            )
        checks.append({
            "id": f"pmset.{key}", "ok": passed, "actual": have or "not reported", "expected": want,
        })

    software_update = {
        "AutomaticCheckEnabled": su_check,
        "AutomaticDownload": su_download,
        "AutomaticallyInstallMacOSUpdates": su_auto_install,
        "CriticalUpdateInstall": su_critical,
    }
    for key, have in software_update.items():
        lines.append(f"deploy: info  automatic updates: {key} = {have}")
        if key == "AutomaticallyInstallMacOSUpdates" and have == "1":
            lines.append(
                "deploy: WARN  macOS updates install (and restart the Mini) on their own; "
                "turn off in System Settings > General > Software Update"
            )
    return ok, {"platform": os_name, "ok": ok, "checks": checks, "software_update": software_update}, lines


def cmd_boot_check(args: Sequence[str]) -> int:
    """Evaluate boot-check inputs and print either JSON or human lines."""
    json_out = False
    opts = {
        "--platform": "", "--filevault": "", "--pmset": "",
        "--su-check": "not set", "--su-download": "not set",
        "--su-auto-install": "not set", "--su-critical": "not set",
    }
    for arg in args:
        if arg == "--json":
            json_out = True
            continue
        flag, sep, val = arg.partition("=")
        if sep and flag in opts:
            opts[flag] = val
            continue
        sys.stderr.write(f"deploy: error: unknown boot-check argument: {arg}\n")
        return 2
    if not opts["--platform"]:
        sys.stderr.write("deploy: error: boot-check requires --platform=OS\n")
        return 2

    ok, payload, text_lines = evaluate_boot_check(
        opts["--platform"],
        filevault_status=opts["--filevault"],
        pmset_output=opts["--pmset"],
        su_check=opts["--su-check"],
        su_download=opts["--su-download"],
        su_auto_install=opts["--su-auto-install"],
        su_critical=opts["--su-critical"],
    )
    print(json.dumps(payload) if json_out else "\n".join(text_lines))
    return 0 if ok else 1


# --- ensure-logs-dir --------------------------------------------------------


def ensure_logs_dir(raw_prefix: str, user: str) -> int:
    """Create/verify `<prefix>/logs` without following symlinks across `prefix`."""
    if os.name == "nt":
        logs = os.path.join(raw_prefix, "logs")
        if os.path.islink(logs):
            sys.exit("deploy: error: refusing symlink " + logs)
        os.makedirs(logs, exist_ok=True)
        return 0
    prefix = raw_prefix.rstrip("/")
    if not prefix.startswith("/") or not prefix or "//" in prefix:
        sys.exit("deploy: error: invalid prefix " + raw_prefix)
    parts = prefix.split("/")[1:]
    if not parts or any(seg in ("", ".", "..") for seg in parts):
        sys.exit("deploy: error: invalid prefix " + raw_prefix)

    is_root = os.geteuid() == 0
    uid = gid = 0
    if is_root:
        pw = pwd.getpwnam(user)
        uid, gid = pw.pw_uid, pw.pw_gid

    dflags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
    cur = os.open("/", dflags)
    try:
        for seg in parts:
            try:
                st = os.stat(seg, dir_fd=cur, follow_symlinks=False)
            except FileNotFoundError:
                sys.exit("deploy: error: prefix component missing: " + seg)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                sys.exit("deploy: error: refusing symlink or non-directory in prefix " + prefix)
            nxt = os.open(seg, dflags, dir_fd=cur)
            os.close(cur)
            cur = nxt
        created = False
        try:
            st = os.stat("logs", dir_fd=cur, follow_symlinks=False)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                sys.exit("deploy: error: refusing symlink or non-directory " + os.path.join(prefix, "logs"))
        except FileNotFoundError:
            os.mkdir("logs", LOGS_DIR_MODE, dir_fd=cur)
            created = True
        lfd = os.open("logs", dflags, dir_fd=cur)
        try:
            lst = os.fstat(lfd)
            if not stat.S_ISDIR(lst.st_mode):
                sys.exit("deploy: error: refusing non-directory " + os.path.join(prefix, "logs"))
            os.fchmod(lfd, LOGS_DIR_MODE)
            if is_root and (created or lst.st_uid == 0) and (lst.st_uid != uid or lst.st_gid != gid):
                os.fchown(lfd, uid, gid)
        finally:
            os.close(lfd)
    finally:
        os.close(cur)
    return 0


# --- logs & fetch -----------------------------------------------------------


def _validate_safe_id(value: str, flag: str) -> None:
    if not SAFE_ID_RE.match(value) or ".." in value:
        sys.exit(f"deploy: error: invalid {flag} {value!r}")


def _parse_positive_int(raw: str, flag: str) -> Optional[int]:
    if not raw:
        return None
    if not raw.isdigit() or int(raw) <= 0:
        sys.exit(f"deploy: error: invalid {flag} {raw!r}")
    return int(raw)


def _manifest_of(path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(os.path.join(path, "manifest.json"), encoding="utf-8") as handle:
            manifest = json.load(handle)
    except (OSError, ValueError):
        return None
    return manifest if isinstance(manifest, dict) else None


def _scan_sessions(root: str) -> List[Tuple[int, str, Optional[Dict[str, Any]], bool]]:
    """Return `(start_ns, path, manifest, from_manifest)` sorted oldest-first."""
    sessions: List[Tuple[int, str, Optional[Dict[str, Any]], bool]] = []
    for entry in os.scandir(root):
        if not entry.is_dir(follow_symlinks=False):
            continue
        manifest = _manifest_of(entry.path)
        start = manifest.get("start_wall_ns") if manifest else None
        from_manifest = isinstance(start, int) and not isinstance(start, bool) and start > 0
        start_ns = start if from_manifest else entry.stat(follow_symlinks=False).st_mtime_ns
        sessions.append((start_ns, entry.path, manifest, from_manifest))
    sessions.sort(key=lambda item: (item[0], item[1]))
    return sessions


def _session_class(path: str) -> str:
    try:
        with open(os.path.join(path, "session_class"), encoding="utf-8") as handle:
            words = handle.read().split()
    except OSError:
        words = []
    return words[0] if words else "unclassified"


def _format_wall_ns(ns: int) -> str:
    return datetime.datetime.fromtimestamp(ns / NS_PER_S).strftime("%Y-%m-%d %H:%M:%S")


def _format_revision(manifest: Dict[str, Any]) -> str:
    rev = str(manifest.get("git_revision") or "")[:REV_DISPLAY_LEN] or "unstamped"
    text = rev + (" dirty" if manifest.get("git_dirty") else "")
    talos_rev = str(manifest.get("talos_git_revision") or "")[:REV_DISPLAY_LEN]
    if talos_rev:
        text += " talos " + talos_rev + (" dirty" if manifest.get("talos_git_dirty") else "")
    return text


def _format_outcomes(manifest: Dict[str, Any]) -> str:
    reasons: collections.Counter = collections.Counter()
    for node in manifest.get("nodes", []):
        for run in node.get("runs", []):
            reasons[str(run.get("reason"))] += 1
    dropped = sum(int(node.get("runs_dropped") or 0) for node in manifest.get("nodes", []))
    text = ", ".join(f"{count} {reason}" for reason, count in sorted(reasons.items()))
    if dropped:
        text += f", {dropped} not kept"
    return text or "none recorded"


def _print_manifest_summary(start_ns: int, path: str, manifest: Dict[str, Any], label: str) -> None:
    print(f"deploy: {label}: {path}/manifest.json")
    print(
        f"session {manifest.get('session_id')} started {_format_wall_ns(start_ns)} "
        f"config {manifest.get('config_path')} "
        f"sha {str(manifest.get('config_sha256') or '')[:SHA_DISPLAY_LEN]} "
        f"revision {_format_revision(manifest)} class {_session_class(path)}"
    )
    for node in manifest.get("nodes", []):
        sig = node.get("exit_signal") or 0
        ended = f" (signal {sig})" if sig else ""
        runs = node.get("runs") or [{}]
        print(
            f"  {node.get('name')}: exit={node.get('exit_code')}{ended} "
            f"last={runs[-1].get('reason')} restarts={node.get('restart_count')} "
            f"failed={node.get('recorder_failed')} records={node.get('record_count')} "
            f"{node.get('log_path')} "
            f"output={os.path.join(path, str(node.get('name')) + '.log')}"
        )


def run_logs(
    root: str, launchd_log: str, session_id: str, node_name: str, tail_raw: str,
) -> int:
    """Inspect session directories, node output tails, and launchd stderr."""
    if session_id:
        _validate_safe_id(session_id, "--session")
    if node_name:
        _validate_safe_id(node_name, "--node")
    tail_count = _parse_positive_int(tail_raw, "--tail")

    if not os.path.isdir(root):
        if session_id or node_name:
            sys.exit(f"deploy: error: no session directories at {root}")
        print(f"deploy: no session directories at {root}")
        return 0

    sessions = _scan_sessions(root)
    with_manifest = [item for item in sessions if item[2] is not None]

    def resolve_selected() -> Tuple[int, str, Optional[Dict[str, Any]], bool]:
        if session_id:
            candidate = os.path.join(root, session_id)
            if os.path.islink(candidate):
                sys.exit(f"deploy: error: refusing symlink session {candidate}")
            for item in sessions:
                if os.path.basename(item[1]) == session_id:
                    return item
            avail = [os.path.basename(item[1]) for item in sessions]
            sys.exit(
                f"deploy: error: session {session_id!r} not found under {root} "
                f"(available: {', '.join(avail) or 'none'})"
            )
        if not sessions:
            sys.exit(f"deploy: error: no session directories at {root}")
        if node_name:
            newest_any = sessions[-1]
            cand_any = os.path.join(newest_any[1], f"{node_name}.log")
            if os.path.isfile(cand_any) and not os.path.islink(cand_any):
                return newest_any
            return with_manifest[-1] if with_manifest else newest_any
        return with_manifest[-1] if with_manifest else sessions[-1]

    if node_name:
        _, target_path, _, _ = resolve_selected()
        log_path = os.path.join(target_path, f"{node_name}.log")
        if os.path.islink(log_path):
            sys.exit(f"deploy: error: refusing symlink log {log_path}")
        if not os.path.isfile(log_path):
            avail = sorted(
                e.name[:-4] for e in os.scandir(target_path)
                if e.name.endswith(".log") and e.is_file(follow_symlinks=False)
            )
            sys.exit(
                f"deploy: error: no log for node {node_name!r} in {target_path} "
                f"(available: {', '.join(avail) or 'none'})"
            )
        limit = tail_count if tail_count is not None else DEFAULT_NODE_TAIL_LINES
        total = 0
        kept: collections.deque = collections.deque(maxlen=limit)
        with open(log_path, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                total += 1
                kept.append(line)
        if total == 0:
            print(f"deploy: {log_path} (empty)")
        elif total > len(kept):
            print(f"deploy: {log_path} (last {len(kept)} of {total} lines):")
        else:
            print(f"deploy: {log_path} ({total} lines):")
        if kept:
            sys.stdout.writelines(kept)
            if not kept[-1].endswith("\n"):
                sys.stdout.write("\n")
        return 0

    if session_id:
        start_ns, target_path, manifest, _ = resolve_selected()
        if manifest is None:
            print(f"deploy: {target_path}  modified {_format_wall_ns(start_ns)}  no manifest")
        else:
            _print_manifest_summary(start_ns, target_path, manifest, "session manifest")
        return 0

    shown = sessions[-tail_count:] if tail_count is not None else sessions
    print(f"deploy: sessions under {root}, oldest first:")
    for start_ns, path, manifest, from_manifest in shown:
        if manifest is None:
            print(f"  {path}  modified {_format_wall_ns(start_ns)}  no manifest")
            continue
        started = _format_wall_ns(start_ns) + ("" if from_manifest else " (modified)")
        print(
            f"  {path}  started {started}  {_format_revision(manifest)}  "
            f"{_session_class(path)}  runs: {_format_outcomes(manifest)}"
        )

    newest = with_manifest[-1] if with_manifest else None
    if not sessions:
        print("deploy: no sessions yet")
    elif sessions[-1][2] is None:
        print(
            "deploy: the newest launch left no manifest (a bad config, a "
            "refused graph, or a launch still starting)"
        )
    if sessions and newest is None:
        print("deploy: no session manifest yet")
    elif newest is not None:
        start_ns, path, manifest, _ = newest
        assert manifest is not None
        _print_manifest_summary(start_ns, path, manifest, "newest session manifest")

    launchd_tail = tail_count if tail_count is not None else DEFAULT_LAUNCHD_TAIL_LINES
    if os.path.isfile(launchd_log):
        if newest is None or os.stat(launchd_log).st_mtime_ns > newest[0]:
            after = "," if newest is None else " was written after the newest session started;"
            print(f"deploy: {launchd_log}{after} its last lines:")
            with open(launchd_log, encoding="utf-8", errors="replace") as handle:
                for line in collections.deque(handle, maxlen=launchd_tail):
                    print(f"  | {line.rstrip()}")
        else:
            print(f"deploy: launcher stderr under launchd: {launchd_log}")
    elif not sessions or sessions[-1][2] is None:
        print(
            "deploy: launcher errors are in the boot service's log "
            f"(macOS: {launchd_log}; Linux: journalctl -u talos)"
        )
    return 0


def _sync_symlink(src: str, dst: str) -> int:
    link_target = os.readlink(src)
    if os.path.islink(dst) and os.readlink(dst) == link_target:
        return 0
    if os.path.lexists(dst):
        sys.exit(f"deploy: error: destination path conflicts with symlink: {dst}")
    os.symlink(link_target, dst)
    return 1


def _sync_session_incremental(src_dir: str, dst_dir: str) -> int:
    updated = 0
    for cur_root, dirs, files in os.walk(src_dir, followlinks=False):
        rel = os.path.relpath(cur_root, src_dir)
        dst_cur = dst_dir if rel == "." else os.path.join(dst_dir, rel)
        if os.path.lexists(dst_cur):
            if os.path.islink(dst_cur) or not os.path.isdir(dst_cur):
                sys.exit(f"deploy: error: refusing non-directory destination path: {dst_cur}")
        else:
            os.makedirs(dst_cur, exist_ok=True)
        for dirname in list(dirs):
            src_sub = os.path.join(cur_root, dirname)
            if os.path.islink(src_sub):
                dirs.remove(dirname)
                updated += _sync_symlink(src_sub, os.path.join(dst_cur, dirname))
        for filename in files:
            src_f = os.path.join(cur_root, filename)
            dst_f = os.path.join(dst_cur, filename)
            if os.path.islink(src_f):
                updated += _sync_symlink(src_f, dst_f)
                continue
            if os.path.lexists(dst_f):
                if os.path.islink(dst_f) or not os.path.isfile(dst_f):
                    sys.exit(f"deploy: error: refusing non-file destination path: {dst_f}")
                s_st, d_st = os.lstat(src_f), os.lstat(dst_f)
                if s_st.st_size == d_st.st_size and s_st.st_mtime_ns == d_st.st_mtime_ns:
                    continue
            shutil.copy2(src_f, dst_f)
            updated += 1
    return updated


def run_fetch(root_raw: str, dest_raw: str, last_raw: str, inc_raw: str) -> int:
    """Copy whole sessions (all, newest N, or incremental) into `dest_raw`."""
    root, dest = os.path.realpath(root_raw), os.path.realpath(dest_raw)
    last_count = _parse_positive_int(last_raw, "--last")
    incremental = inc_raw == "1"

    if not os.path.isdir(root):
        sys.exit(f"deploy: error: no session directories at {root}")
    if _contains_path(root, dest):
        sys.exit("deploy: error: fetch destination must be outside the log root")

    sessions = _scan_sessions(root)
    if not sessions:
        sys.exit(f"deploy: error: no session directories at {root}")
    if last_count is not None:
        selected = [os.path.basename(item[1]) for item in sessions[-last_count:]]
    else:
        selected = sorted(os.path.basename(item[1]) for item in sessions)

    for name in selected:
        target = os.path.join(dest, name)
        if not incremental:
            if os.path.lexists(target):
                sys.exit(f"deploy: error: destination session already exists: {name}")
        elif os.path.lexists(target) and (os.path.islink(target) or not os.path.isdir(target)):
            sys.exit(f"deploy: error: destination session path is not a directory: {name}")

    os.makedirs(dest, exist_ok=True)
    for name in selected:
        src, dst = os.path.join(root, name), os.path.join(dest, name)
        if incremental and os.path.isdir(dst) and not os.path.islink(dst):
            changed = _sync_session_incremental(src, dst)
            print(f"deploy: updated {dst} ({changed} file(s))" if changed else f"deploy: skipped existing {dst}")
        else:
            shutil.copytree(src, dst, symlinks=True)
            print(f"deploy: fetched {dst}")
    return 0


def _fixed(
    arity: int, usage: str, fn: Callable[..., int],
) -> Callable[[Sequence[str]], int]:
    def _runner(args: Sequence[str]) -> int:
        if len(args) != arity:
            sys.stderr.write(f"deploy: error: usage: deploy_helper.py {usage}\n")
            return 2
        return fn(*args)
    return _runner


SUBCOMMANDS: Dict[str, Callable[[Sequence[str]], int]] = {
    "select-bundle": _fixed(2, "select-bundle TARGET LINK", select_bundle),
    "path-contains": _fixed(2, "path-contains OUTER INNER", path_contains),
    "warm-up": _fixed(2, "warm-up BUNDLE TIMEOUT_S", run_warm_up),
    "copy-bundle": _fixed(2, "copy-bundle BUNDLE DEST", run_copy_bundle),
    "boot-check": cmd_boot_check,
    "ensure-logs-dir": _fixed(2, "ensure-logs-dir PREFIX USER", ensure_logs_dir),
    "logs": _fixed(5, "logs ROOT LAUNCHD_LOG SESSION NODE TAIL", run_logs),
    "fetch": _fixed(4, "fetch ROOT DEST LAST_N INCREMENTAL", run_fetch),
}


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args[0] not in SUBCOMMANDS:
        known = ", ".join(sorted(SUBCOMMANDS))
        sys.stderr.write(f"deploy: error: usage: deploy_helper.py <{known}> [args...]\n")
        return 2
    return SUBCOMMANDS[args[0]](args[1:])


if __name__ == "__main__":
    sys.exit(main())
