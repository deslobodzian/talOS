"""Host identity, dropped-privilege user ops, service inspection, and live status.

Strictly Python 3.9 stdlib syntax.
"""

import json
import os
import platform
import pwd
import subprocess
import sys
from typing import Any, Dict, List, Optional, Tuple

from . import common, parsers

USER_OP_TIMEOUT_S = 60.0
RUN_AS_USER_TIMEOUT_S = 300.0
LIVE_HTTP_TIMEOUT_S = 1.5
SYSTEMCORE_MRCCAN_PATH = "/dev/mrccan/enabledro"
SYSTEMCORE_MRCLIB_CANDIDATES = (
    "/usr/lib/libMrcLib.so",
    "/usr/lib/aarch64-linux-gnu/libMrcLib.so",
    "/usr/local/lib/libMrcLib.so",
)


def host_os() -> str:
    p = common.run_cmd(["uname", "-s"])
    out = p.stdout.strip()
    return out if p.returncode == 0 and out else platform.system()


def host_arch() -> str:
    p = common.run_cmd(["uname", "-m"])
    out = p.stdout.strip()
    return out if p.returncode == 0 and out else platform.machine()


def systemcore_path(abs_path: str) -> str:
    """Resolve a SystemCore OS path, honoring TALOS_SYSTEMCORE_ROOT in tests."""
    root = os.environ.get("TALOS_SYSTEMCORE_ROOT", "")
    if root:
        return os.path.join(root, abs_path.lstrip("/"))
    return abs_path


def is_systemcore() -> bool:
    """Return True when running on a Linux WPILib SystemCore controller."""
    override = os.environ.get("TALOS_SYSTEMCORE_OVERRIDE", "")
    if override in ("1", "true", "yes"):
        return True
    if override in ("0", "false", "no"):
        return False
    if host_os() != "Linux":
        return False
    if os.path.exists(systemcore_path(SYSTEMCORE_MRCCAN_PATH)):
        return True
    return any(os.path.exists(systemcore_path(p)) for p in SYSTEMCORE_MRCLIB_CANDIDATES)


def user_home_dir(user: str) -> str:
    override = os.environ.get("TALOS_HOME_OVERRIDE")
    if override:
        return override
    if host_os() == "Darwin":
        p = common.run_cmd(["dscl", ".", "-read", f"/Users/{user}", "NFSHomeDirectory"])
        if p.returncode == 0 and ":" in p.stdout:
            val = p.stdout.split(":", 1)[1].strip()
            if val:
                return val
    else:
        try:
            return pwd.getpwnam(user).pw_dir
        except KeyError:
            pass
    if os.environ.get("HOME"):
        return os.environ["HOME"]
    return f"/Users/{user}" if host_os() == "Darwin" else f"/home/{user}"


def user_uid(user: str) -> int:
    override = os.environ.get("TALOS_UID_OVERRIDE")
    if override and override.isdigit():
        return int(override)
    return pwd.getpwnam(user).pw_uid


def user_gid(user: str) -> int:
    override = os.environ.get("TALOS_GID_OVERRIDE")
    if override and override.isdigit():
        return int(override)
    try:
        return pwd.getpwnam(user).pw_gid
    except KeyError:
        if os.environ.get("TALOS_UID_OVERRIDE"):
            return os.getgid()
        raise


def user_primary_group(user: str) -> str:
    p = common.run_cmd(["id", "-gn", user])
    if p.returncode == 0 and p.stdout.strip():
        return p.stdout.strip()
    return "staff" if host_os() == "Darwin" else user


def current_user_name() -> str:
    override = os.environ.get("TALOS_CURRENT_USER_OVERRIDE")
    if override:
        return override
    p = common.run_cmd(["id", "-un"])
    return p.stdout.strip() if p.returncode == 0 else ""


def _need_privilege_drop(user: str) -> bool:
    return bool(user and user != "root" and os.geteuid() == 0)


def _run_as_dropped_user_op(user: str, op: str, payload: Dict[str, Any]) -> Dict[str, Any]:
    """Execute a user-home filesystem op with dropped uid/gid under python3 -I."""
    user = common.validate_user(user)
    is_root = (os.geteuid() == 0)
    uid = user_uid(user) if is_root else os.geteuid()
    gid = user_gid(user) if is_root else os.getegid()
    home = user_home_dir(user)
    child_env = dict(os.environ)
    child_env.pop("TMPDIR", None)
    child_env["HOME"] = home
    child_env["USER"] = user
    child_env["LOGNAME"] = user
    child_env["TALOS_HOME_OVERRIDE"] = home
    child_env["TALOS_CURRENT_USER_OVERRIDE"] = user
    child_env["TALOS_UID_OVERRIDE"] = str(uid)
    child_env["TALOS_GID_OVERRIDE"] = str(gid)

    # Always stream standalone source over stdin into isolated mode (-I) so
    # cwd, PYTHONPATH, and user site-packages can never hijack imports.
    agent_bytes = common.get_standalone_source().encode("utf-8")
    req_bytes = json.dumps(payload, ensure_ascii=True).encode("utf-8")
    cmd_argv = [sys.executable, "-I", "-c", common._USER_OP_STDIN_LOADER, op]
    stdin_bytes = (
        f"TALOS_USEROP_STDIN_V1 {len(agent_bytes)} {len(req_bytes)}\n".encode("ascii")
        + agent_bytes
        + req_bytes
    )
    run_kwargs: Dict[str, Any] = {
        "input": stdin_bytes,
        "stdout": subprocess.PIPE,
        "stderr": subprocess.PIPE,
        "timeout": USER_OP_TIMEOUT_S,
        "env": child_env,
    }
    if is_root:
        run_kwargs["user"] = uid
        run_kwargs["group"] = gid
        run_kwargs["extra_groups"] = []
    p = subprocess.run(cmd_argv, **run_kwargs)
    out_text = (p.stdout or b"").decode("utf-8", "replace")
    err_text = (p.stderr or b"").decode("utf-8", "replace")
    data: Optional[Dict[str, Any]] = None
    if out_text.strip():
        try:
            parsed = json.loads(out_text)
            if isinstance(parsed, dict):
                data = parsed
        except ValueError:
            data = None
    if p.returncode != 0 or not (data and data.get("ok")):
        err = (data or {}).get("error") or (err_text or out_text).strip() or f"_user-op {op} failed (exit {p.returncode})"
        raise RuntimeError(err)
    return data


def resolve_robot_user(req: Dict[str, Any]) -> str:
    u = req.get("user") or ""
    if not u:
        inv = current_user_name()
        if inv == "root":
            su = os.environ.get("SUDO_USER", "")
            if su and su != "root":
                u = su
            else:
                raise ValueError("refusing root as robot account; specify --user or main_processor.ssh_user")
        else:
            u = inv
    return common.validate_user(u)


def run_as_user(user: str, argv: List[str], timeout: float = RUN_AS_USER_TIMEOUT_S) -> subprocess.CompletedProcess:
    if current_user_name() == user:
        return common.run_cmd(argv, timeout=timeout)
    return common.run_cmd(["sudo", "-H", "-u", user] + argv, timeout=timeout)


def current_user_uid() -> int:
    override = os.environ.get("TALOS_UID_OVERRIDE")
    if override and override.isdigit():
        return int(override)
    return os.getuid()


def detect_service_state(prefix: str, hint_bundle: str = "") -> Dict[str, Any]:
    """Inspect launchd (macOS user LaunchAgent or system LaunchDaemon) or systemd state."""
    sysname = host_os()
    loaded = False
    running = False
    pid = ""
    state_str = "not_loaded"
    service_domain = ""
    raw = ""
    if sysname == "Darwin":
        uid = current_user_uid()
        gui_domain = f"gui/{uid}"
        lc = common.run_cmd(["launchctl", "print", f"{gui_domain}/org.talos.robot"])
        gui_fields = parsers.parse_launchctl_print(lc.stdout) if lc.returncode == 0 else {}
        if lc.returncode == 0 and gui_fields.get("state"):
            service_domain = gui_domain
            fields = gui_fields
            raw = lc.stdout
            loaded = True
        else:
            lc = common.run_cmd(["launchctl", "print", "system/org.talos.robot"])
            raw = lc.stdout
            if lc.returncode == 0:
                service_domain = "system"
                fields = parsers.parse_launchctl_print(lc.stdout)
                loaded = True
            else:
                fields = {}
        if loaded:
            state_str = fields.get("state", "unknown")
            pid = fields.get("pid", "")
            running = (state_str == "running")
    else:
        sc = common.run_cmd(["systemctl", "show", "-p", "LoadState,ActiveState,MainPID", "talos.service"])
        raw = sc.stdout
        kv: Dict[str, str] = {}
        for line in sc.stdout.splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                kv[k.strip()] = v.strip()
        if kv.get("LoadState") == "loaded":
            loaded = True
            service_domain = "systemd"
            state_str = kv.get("ActiveState", "unknown")
            pid = kv.get("MainPID", "")
            running = state_str in ("active", "activating", "reloading")

    running_bundle = ""
    if hint_bundle and os.path.isdir(hint_bundle):
        running_bundle = os.path.realpath(hint_bundle)
    elif pid.isdigit() and int(pid) > 0:
        ps = common.run_cmd(["ps", "-p", pid, "-o", "args="])
        if ps.returncode == 0:
            toks = ps.stdout.strip().split()
            for idx, tok in enumerate(toks):
                if tok == "--bundle" and idx + 1 < len(toks) and os.path.isdir(toks[idx + 1]):
                    running_bundle = os.path.realpath(toks[idx + 1])
                    break
    if not running_bundle:
        cur = os.path.join(prefix, "current")
        if os.path.exists(cur):
            running_bundle = os.path.realpath(cur)

    cur_link = os.path.join(prefix, "current")
    prev_link = os.path.join(prefix, "previous")
    return {
        "platform": sysname,
        "loaded": loaded,
        "running": running,
        "state": state_str,
        "service_domain": service_domain,
        "pid": pid,
        "running_bundle": running_bundle,
        "current": os.readlink(cur_link) if os.path.islink(cur_link) else "",
        "previous": os.readlink(prev_link) if os.path.islink(prev_link) else "",
        "raw": raw,
    }


def newest_disk_manifest(prefix: str) -> Optional[Dict[str, Any]]:
    logs_dir = os.path.join(prefix, "logs")
    if not os.path.isdir(logs_dir):
        return None
    best: Optional[Dict[str, Any]] = None
    best_start = -1
    for entry in os.scandir(logs_dir):
        if not entry.is_dir(follow_symlinks=False):
            continue
        mpath = os.path.join(entry.path, "manifest.json")
        try:
            with open(mpath, encoding="utf-8") as f:
                m = json.load(f)
        except (OSError, ValueError):
            continue
        if not isinstance(m, dict):
            continue
        sw = m.get("start_wall_ns")
        if isinstance(sw, int) and sw > best_start:
            best_start = sw
            best = m
    return best


def snapshot_session(port: int, prefix: str) -> Tuple[str, int, Optional[Dict[str, Any]]]:
    sid = ""
    start_ns = 0
    live_m: Optional[Dict[str, Any]] = None
    if port > 0:
        code, data, _ = common.fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=LIVE_HTTP_TIMEOUT_S)
        if code == 200 and isinstance(data, dict):
            live_m = data
            sid = str(data.get("session_id") or "")
            sw = data.get("start_wall_ns")
            if isinstance(sw, int):
                start_ns = sw
    disk_m = newest_disk_manifest(prefix)
    if isinstance(disk_m, dict):
        sw = disk_m.get("start_wall_ns")
        if isinstance(sw, int) and sw > start_ns:
            start_ns = sw
            sid = str(disk_m.get("session_id") or sid)
    return sid, start_ns, live_m or disk_m


def run_deploy_boot_check(deploy_sh: str) -> Dict[str, Any]:
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}", "checks": []}
    p = common.run_cmd(["bash", deploy_sh, "boot-check", "--json"])
    try:
        parsed = json.loads(p.stdout)
        if isinstance(parsed, dict):
            parsed["returncode"] = p.returncode
            return parsed
    except ValueError:
        pass
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "raw": (p.stdout + p.stderr).strip(),
        "checks": [],
    }


def _service_and_live_status(prefix: str, port: int) -> Dict[str, Any]:
    svc = detect_service_state(prefix)
    cur_manifest = common.parse_bundle_manifest(os.path.join(prefix, "current", "bundle_manifest.toml"))
    live_manifest = None
    telemetry = None
    if port > 0:
        c1, d1, _ = common.fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=LIVE_HTTP_TIMEOUT_S)
        if c1 == 200 and isinstance(d1, dict):
            live_manifest = d1
        c2, d2, _ = common.fetch_json(f"http://127.0.0.1:{port}/telemetry.json", timeout=LIVE_HTTP_TIMEOUT_S)
        if c2 == 200 and isinstance(d2, dict):
            ch = d2.get("channels") if isinstance(d2.get("channels"), dict) else {}
            en = ch.get("hw/state/driver_station/enabled")
            proto_mm = ch.get("hw/status/alert_error_protocol_mismatch")
            proto_ver = ch.get("hw/status/protocol_version_id")
            mismatch_ver = ch.get("hw/status/mismatched_protocol_version_id")
            telemetry = {
                "age_ms": d2.get("age_ms"),
                "enabled": en.get("value") if isinstance(en, dict) else en,
                "protocol_version_id": proto_ver.get("value") if isinstance(proto_ver, dict) else proto_ver,
                "protocol_mismatch": proto_mm.get("value") if isinstance(proto_mm, dict) else proto_mm,
                "mismatched_protocol_version_id": mismatch_ver.get("value") if isinstance(mismatch_ver, dict) else mismatch_ver,
            }
    return {
        "service": {k: v for k, v in svc.items() if k != "raw"},
        "bundle_manifest": cur_manifest,
        "live_manifest": live_manifest,
        "telemetry": telemetry,
    }
