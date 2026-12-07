#!/usr/bin/env python3
"""Self-contained Python 3.9 stdlib agent that runs on a talOS main processor.

Exchanges structured JSON via --request / --result files so no user values ever
touch a remote shell command line. Can also be invoked directly on the host:

    sudo /usr/bin/python3 remote_agent.py probe --request req.json --result res.json

Strictly Python 3.9 syntax (no tomllib, no match, no runtime `X | Y` unions).
"""

import argparse
import collections
import ipaddress
import json
import math
import os
import platform
import re
import shutil
import socket
import stat
import subprocess
import sys
import time
import urllib.error
import urllib.request
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Tuple


# --- Constants & validation (fail closed) ------------------------------------

PMSET_EXTRA_TARGETS = (
    ("displaysleep", "0"),
    ("disksleep", "0"),
    ("powernap", "0"),
    ("standby", "0"),
    ("womp", "0"),
    ("tcpkeepalive", "0"),
    ("ttyskeepawake", "1"),
)

SU_PREFS = "/Library/Preferences/com.apple.SoftwareUpdate"
SU_REQUIRED_OFF = (
    "AutomaticDownload",
    "AutomaticallyInstallMacOSUpdates",
    "CriticalUpdateInstall",
    "SplatEnabled",
)
SU_RECOMMENDED_OFF = (
    "AutomaticCheckEnabled",
    "ConfigDataInstall",
)

SAFE_PATH_RE = re.compile(r"^[A-Za-z0-9._/+-]+$")
REPO_NAME_RE = re.compile(r"^[A-Za-z0-9._-]+$")
TARGET_RE = re.compile(r"^(?:@[A-Za-z0-9_.-]*)?//[A-Za-z0-9_./-]*(?::[A-Za-z0-9_./+-]+)?$")
USER_RE = re.compile(r"^[a-z_][a-z0-9_.-]*$")
HOSTNAME_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?$")
TX_ID_RE = re.compile(r"^[a-z0-9]{8,40}$")
IFACE_RE = re.compile(r"^[A-Za-z0-9 ._()/-]{1,64}$")

NET_TX_DIR = "/tmp"


def _force_writable(func: Any, p: str, _exc: Any) -> None:
    parent = os.path.dirname(p)
    if parent and os.path.isdir(parent) and not os.path.islink(parent):
        os.chmod(parent, 0o700)
    if not os.path.islink(p):
        os.chmod(p, 0o700)
    func(p)


def _with_brew_path(base_env: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    parts = [p for p in env.get("PATH", "").split(os.pathsep) if p]
    for extra in ("/opt/homebrew/bin", "/usr/local/bin"):
        if extra not in parts:
            parts.append(extra)
    env["PATH"] = os.pathsep.join(parts)
    return env


def _resolve_home_rel(rel: str, field: str = "path") -> str:
    if not isinstance(rel, str) or not rel or rel.startswith("/") or not SAFE_PATH_RE.match(rel):
        raise ValueError(f"invalid {field} {rel!r}: must be a safe relative path")
    if "/../" in ("/" + rel + "/") or rel in (".", ".."):
        raise ValueError(f"invalid {field} {rel!r}: parent traversal disallowed")
    home = os.path.realpath(os.path.expanduser("~"))
    full = os.path.realpath(os.path.join(home, rel))
    if not full.startswith(home + os.sep):
        raise ValueError(f"invalid {field} {rel!r}: escapes home directory")
    return full


def validate_repo_name(name: str) -> str:
    if not isinstance(name, str) or name in ("", ".", "..") or not REPO_NAME_RE.match(name):
        raise ValueError(f"invalid repo_name {name!r}")
    return name


def validate_target(target: str) -> str:
    if (not isinstance(target, str) or not TARGET_RE.match(target)
            or target.endswith("//") or target.endswith("/") or target.endswith(":")):
        raise ValueError(f"invalid Bazel target {target!r}")
    return target


def log(msg: str) -> None:
    sys.stderr.write("remote-agent: " + msg + "\n")
    sys.stderr.flush()


def validate_prefix(prefix: str) -> str:
    if not isinstance(prefix, str) or not prefix.startswith("/"):
        raise ValueError(f"invalid prefix {prefix!r}: must be absolute")
    if "/../" in ("/" + prefix + "/") or not SAFE_PATH_RE.match(prefix):
        raise ValueError(f"invalid prefix {prefix!r}: unsafe path")
    return prefix


def validate_user(user: str) -> str:
    if not isinstance(user, str) or user == "root" or not USER_RE.match(user):
        raise ValueError(f"invalid robot user {user!r}: must be a non-root POSIX username")
    return user


def validate_ipv4_host(addr: str, field: str = "ip") -> str:
    if not isinstance(addr, str) or not addr:
        raise ValueError(f"invalid {field}: empty")
    parts = addr.split(".")
    if len(parts) != 4:
        raise ValueError(f"invalid {field} {addr!r}: must be dotted IPv4")
    for p in parts:
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > 255:
            raise ValueError(f"invalid {field} {addr!r}: bad octet {p!r}")
    ip = ipaddress.IPv4Address(addr)
    first = int(parts[0])
    if first in (0, 127) or first >= 224 or addr == "255.255.255.255":
        raise ValueError(f"invalid {field} {addr!r}: reserved or loopback range disallowed")
    return str(ip)


def validate_netmask(mask: str) -> str:
    if not isinstance(mask, str) or len(mask.split(".")) != 4:
        raise ValueError(f"invalid netmask {mask!r}")
    for p in mask.split("."):
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > 255:
            raise ValueError(f"invalid netmask {mask!r}")
    o1, o2, o3, o4 = [int(p) for p in mask.split(".")]
    v = (o1 << 24) | (o2 << 16) | (o3 << 8) | o4
    if v in (0, 0xFFFFFFFF):
        raise ValueError(f"invalid netmask {mask!r}: trivial mask")
    inv = 0xFFFFFFFF - v
    if ((inv + 1) & inv) != 0:
        raise ValueError(f"invalid netmask {mask!r}: mask bits must be contiguous")
    return mask


def validate_hostname(name: str) -> str:
    if not isinstance(name, str) or not HOSTNAME_RE.match(name):
        raise ValueError(f"invalid hostname {name!r}: must be an RFC-1123 label")
    return name


def validate_interface(iface: str) -> str:
    if not isinstance(iface, str) or iface.startswith("-") or not IFACE_RE.match(iface):
        raise ValueError(f"invalid interface {iface!r}")
    return iface


def run_cmd(argv: List[str], timeout: float = 30.0, env: Optional[Dict[str, str]] = None,
            cwd: Optional[str] = None) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(
            argv,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout,
            env=env,
            cwd=cwd,
        )
    except FileNotFoundError:
        return subprocess.CompletedProcess(argv, 127, "", f"not found: {argv[0]}")
    except subprocess.TimeoutExpired:
        return subprocess.CompletedProcess(argv, 124, "", f"timed out after {timeout}s")


def parse_bundle_manifest(path: str) -> Dict[str, Any]:
    """Parse bundle_manifest.toml top-level keys and detect [studio] table."""
    info: Dict[str, Any] = {"has_studio": False}
    try:
        with open(path, encoding="utf-8") as f:
            in_top = True
            for raw in f:
                line = raw.strip()
                if not line or line.startswith("#"):
                    continue
                if line.startswith("["):
                    in_top = False
                    if line == "[studio]":
                        info["has_studio"] = True
                    continue
                if not in_top:
                    continue
                k, sep, v = line.partition("=")
                if not sep:
                    continue
                k = k.strip()
                try:
                    info[k] = json.loads(v.strip())
                except ValueError:
                    pass
    except OSError:
        pass
    return info


def fetch_json(url: str, timeout: float = 2.0) -> Tuple[Optional[int], Optional[Any], str]:
    """Fetch JSON over loopback HTTP; catches Python 3.9 socket.timeout safely."""
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            code = getattr(resp, "status", 200)
            body = resp.read().decode("utf-8")
            return code, json.loads(body), ""
    except urllib.error.HTTPError as exc:
        return exc.code, None, f"http_{exc.code}"
    except (urllib.error.URLError, OSError, socket.timeout, TimeoutError) as exc:
        return None, None, str(exc)
    except ValueError:
        return 200, None, "bad_json"


# --- macOS host parsers (tested against captured M4 outputs) -----------------

def parse_pmset_g(text: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) >= 2 and parts[0] not in ("System-wide", "Currently"):
            out[parts[0]] = parts[1]
    return out


def parse_hardware_ports(text: str) -> Dict[str, str]:
    """Map macOS Hardware Port name -> BSD device (e.g. {'Wi-Fi': 'en1'})."""
    ports: Dict[str, str] = {}
    current_port = ""
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("Hardware Port:"):
            current_port = s.split(":", 1)[1].strip()
        elif s.startswith("Device:") and current_port:
            ports[current_port] = s.split(":", 1)[1].strip()
            current_port = ""
        elif not s:
            current_port = ""
    return ports


def parse_network_services(text: str) -> Dict[str, str]:
    """Map macOS network service name -> 'enabled' | 'disabled'."""
    out: Dict[str, str] = {}
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("An asterisk"):
            continue
        if s.startswith("*"):
            name = s[1:].lstrip()
            out[name] = "disabled"
        else:
            out[s] = "enabled"
    return out


def parse_networksetup_getinfo(text: str) -> Dict[str, Any]:
    mode = "unknown"
    ip = ""
    mask = ""
    router = ""
    for line in text.splitlines():
        s = line.strip()
        if s == "Manual Configuration":
            mode = "manual"
        elif s == "DHCP Configuration":
            mode = "dhcp"
        elif s.startswith("IP address:"):
            ip = s.split(":", 1)[1].strip()
        elif s.startswith("Subnet mask:"):
            mask = s.split(":", 1)[1].strip()
        elif s.startswith("Router:"):
            router = s.split(":", 1)[1].strip()
    return {"mode": mode, "ip": ip, "mask": mask, "router": router}


def parse_bluetooth_profiler(text: str) -> str:
    for line in text.splitlines():
        m = re.match(r"^\s*State:\s*(On|Off)\b", line)
        if m:
            return m.group(1)
    return "Unknown"


def parse_launchctl_print(text: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for line in text.splitlines():
        s = line.strip()
        if " = " in s:
            k, v = s.split(" = ", 1)
            out[k.strip()] = v.strip()
    return out


def parse_df_free_gib(text: str) -> Optional[int]:
    lines = text.splitlines()
    if len(lines) < 2:
        return None
    parts = lines[1].split()
    if len(parts) >= 4 and parts[3].isdigit():
        return int(parts[3]) // 1048576
    return None


def parse_macos_version(ver: str) -> Optional[Tuple[int, int]]:
    parts = ver.strip().split(".")
    if not parts or not parts[0].isdigit():
        return None
    major = int(parts[0])
    minor = int(parts[1]) if len(parts) >= 2 and parts[1].isdigit() else 0
    return (major, minor)


# --- User / Home / Service helpers -------------------------------------------

def host_os() -> str:
    p = run_cmd(["uname", "-s"])
    out = p.stdout.strip()
    return out if p.returncode == 0 and out else platform.system()


def host_arch() -> str:
    p = run_cmd(["uname", "-m"])
    out = p.stdout.strip()
    return out if p.returncode == 0 and out else platform.machine()


def user_home_dir(user: str) -> str:
    if host_os() == "Darwin":
        p = run_cmd(["dscl", ".", "-read", f"/Users/{user}", "NFSHomeDirectory"])
        if p.returncode == 0 and ":" in p.stdout:
            val = p.stdout.split(":", 1)[1].strip()
            if val:
                return val
    else:
        try:
            import pwd
            return pwd.getpwnam(user).pw_dir
        except KeyError:
            pass
    if os.environ.get("HOME"):
        return os.environ["HOME"]
    return f"/Users/{user}" if host_os() == "Darwin" else f"/home/{user}"


def user_primary_group(user: str) -> str:
    p = run_cmd(["id", "-gn", user])
    if p.returncode == 0 and p.stdout.strip():
        return p.stdout.strip()
    return "staff" if host_os() == "Darwin" else user


def current_user_name() -> str:
    p = run_cmd(["id", "-un"])
    return p.stdout.strip() if p.returncode == 0 else ""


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
    return validate_user(u)


def run_as_user(user: str, argv: List[str], timeout: float = 300.0) -> subprocess.CompletedProcess:
    if current_user_name() == user:
        return run_cmd(argv, timeout=timeout)
    return run_cmd(["sudo", "-H", "-u", user] + argv, timeout=timeout)


def detect_service_state(prefix: str, hint_bundle: str = "") -> Dict[str, Any]:
    """Inspect launchd (macOS) or systemd (Linux) service state + running bundle."""
    sysname = host_os()
    loaded = False
    running = False
    pid = ""
    state_str = "not_loaded"
    raw = ""
    if sysname == "Darwin":
        lc = run_cmd(["launchctl", "print", "system/org.talos.robot"])
        raw = lc.stdout
        if lc.returncode == 0:
            loaded = True
            fields = parse_launchctl_print(lc.stdout)
            state_str = fields.get("state", "unknown")
            pid = fields.get("pid", "")
            running = (state_str == "running")
    else:
        sc = run_cmd(["systemctl", "show", "-p", "LoadState,ActiveState,MainPID", "talos.service"])
        raw = sc.stdout
        kv: Dict[str, str] = {}
        for line in sc.stdout.splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                kv[k.strip()] = v.strip()
        if kv.get("LoadState") == "loaded":
            loaded = True
            state_str = kv.get("ActiveState", "unknown")
            pid = kv.get("MainPID", "")
            running = state_str in ("active", "activating", "reloading")

    running_bundle = ""
    if hint_bundle and os.path.isdir(hint_bundle):
        running_bundle = os.path.realpath(hint_bundle)
    elif pid.isdigit() and int(pid) > 0:
        ps = run_cmd(["ps", "-p", pid, "-o", "args="])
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
        code, data, _ = fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=1.5)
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
    p = run_cmd(["bash", deploy_sh, "boot-check", "--json"])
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


# --- Platform item table (flat, no OOP hierarchy) ----------------------------

class Item(NamedTuple):
    id: str
    probe: Callable[[Dict[str, Any], Dict[str, Any]], Dict[str, Any]]
    apply: Optional[Callable[[Dict[str, Any], Dict[str, Any]], Optional[str]]]
    manual: str


def _item_res(item_id: str, status: str, actual: Any, expected: Any = None,
              detail: str = "", fix: str = "") -> Dict[str, Any]:
    # status in: "ok", "warn", "fail", "info", "unmanaged"
    return {
        "id": item_id,
        "status": status,
        "actual": actual,
        "expected": expected,
        "detail": detail,
        "fix": fix,
    }


# Shared macOS probe context (computed once per probe pass).
def build_macos_ctx(req: Dict[str, Any]) -> Dict[str, Any]:
    pm = run_cmd(["pmset", "-g"])
    hp = run_cmd(["networksetup", "-listallhardwareports"])
    ns = run_cmd(["networksetup", "-listallnetworkservices"])
    iface = req.get("interface") or "Ethernet"
    ni = run_cmd(["networksetup", "-getinfo", iface])
    ports = parse_hardware_ports(hp.stdout)
    wifi_dev = ports.get("Wi-Fi", "")
    return {
        "pmset": parse_pmset_g(pm.stdout),
        "hwports": ports,
        "wifi_dev": wifi_dev,
        "services": parse_network_services(ns.stdout),
        "eth_info": parse_networksetup_getinfo(ni.stdout) if ni.returncode == 0 else None,
        "user": resolve_robot_user(req),
        "prefix": validate_prefix(req.get("prefix") or "/opt/talos"),
    }


def _mac_probe_platform(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    arch = host_arch()
    sv = run_cmd(["sw_vers", "-productVersion"])
    ver_str = sv.stdout.strip()
    parsed = parse_macos_version(ver_str)
    if parsed is None:
        return _item_res("platform.os", "fail", f"{arch} macOS {ver_str or 'unknown'}", ">= 13.4",
                         "could not read macOS version via sw_vers")
    if parsed < (13, 4):
        return _item_res("platform.os", "fail", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4",
                         "older than minimum deployment target 13.4")
    if arch != "arm64":
        return _item_res("platform.os", "warn", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4",
                         "Apple Silicon (arm64) recommended")
    return _item_res("platform.os", "ok", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4")


def _probe_disk(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    min_gib = int(req.get("min_free_gib") or 30)
    df = run_cmd(["df", "-k", "/"])
    free_gib = parse_df_free_gib(df.stdout)
    if free_gib is None:
        return _item_res("disk.free_gib", "warn", "unknown", f">= {min_gib} GiB")
    if free_gib < 10:
        return _item_res("disk.free_gib", "fail", f"{free_gib} GiB", f">= {min_gib} GiB",
                         "critically low free disk space", "run: ./robot clean")
    if free_gib < min_gib:
        return _item_res("disk.free_gib", "warn", f"{free_gib} GiB", f">= {min_gib} GiB",
                         "below recommended headroom", "run: ./robot clean")
    return _item_res("disk.free_gib", "ok", f"{free_gib} GiB", f">= {min_gib} GiB")


def _mac_probe_clt(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    p = run_cmd(["xcode-select", "-p"])
    py_bin = os.environ.get("TALOS_BOOT_PYTHON3", "/usr/bin/python3")
    py = run_cmd([py_bin, "--version"])
    if p.returncode != 0 or not p.stdout.strip():
        return _item_res("macos.clt", "fail", "missing", "Xcode CLT + boot python3",
                         "launchd needs /usr/bin/python3 from Command Line Tools",
                         "run: xcode-select --install")
    if py.returncode != 0:
        return _item_res("macos.clt", "fail", f"{p.stdout.strip()} (boot python3 broken)",
                         "working /usr/bin/python3", py.stderr.strip(),
                         "run: xcode-select --install")
    return _item_res("macos.clt", "ok", f"{p.stdout.strip()} ({(py.stdout or py.stderr).strip()})")


def _mac_probe_account(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    user = ctx["user"]
    idu = run_cmd(["id", "-u", user])
    if idu.returncode != 0:
        return _item_res("account.single", "fail", f"missing user {user}", user)
    ds = run_cmd(["dscl", ".", "list", "/Users", "UniqueID"])
    accts: List[str] = []
    for line in ds.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1].isdigit():
            uid = int(parts[1])
            if 500 <= uid < 65534 and not parts[0].startswith("_"):
                accts.append(parts[0])
    if len(accts) > 1:
        return _item_res("account.single", "warn", ", ".join(accts), "1 interactive account",
                         "POSIX shm segments use mode 0666; keep competition host single-account (FIELD-5)")
    return _item_res("account.single", "ok", accts[0] if accts else user, "1 interactive account")


def _probe_boot_check(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    bc = run_deploy_boot_check(req.get("deploy_sh") or "")
    ctx["boot_check"] = bc
    is_darwin = (bc.get("platform") == "Darwin") or (host_os() == "Darwin")
    if bc.get("ok"):
        if is_darwin:
            return _item_res("boot.deploy_sh", "ok", "passed", "FileVault Off, autorestart=1, sleep=0")
        note = str(bc.get("note") or "Linux (no macOS boot checks required)")
        return _item_res("boot.deploy_sh", "ok", note)
    failed = [c for c in bc.get("checks", []) if not c.get("ok")]
    summary = "; ".join(f"{c['id']}={c['actual']}" for c in failed) or bc.get("error") or bc.get("raw", "failed")
    fv_bad = any(c.get("id") == "filevault" and not c.get("ok") for c in failed)
    fix = ("Turn off FileVault: System Settings > Privacy & Security > FileVault > Turn Off, decrypt, reboot"
           if fv_bad else "run: ./robot provision")
    exp = "FileVault Off, autorestart=1, sleep=0" if is_darwin else ""
    return _item_res("boot.deploy_sh", "fail", summary, exp,
                     "deploy.sh boot-check failed", fix)


def _mac_probe_pmset_extra(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    pm = ctx["pmset"]
    mismatches: List[str] = []
    for k, want in PMSET_EXTRA_TARGETS:
        have = pm.get(k, "unset")
        if have != want:
            mismatches.append(f"{k}={have} (want {want})")
    if "powermode" in pm:
        if pm["powermode"] == "1":
            mismatches.append("powermode=1 (Low Power Mode active, want 0)")
    elif "lowpowermode" in pm and pm["lowpowermode"] != "0":
        mismatches.append(f"lowpowermode={pm['lowpowermode']} (want 0)")
    if mismatches:
        return _item_res("macos.pmset", "fail", "; ".join(mismatches), "deterministic AC power",
                         "power settings allow sleep/throttling", "run: ./robot provision")
    return _item_res("macos.pmset", "ok", "all deterministic AC settings active", "deterministic AC power")


def _mac_apply_pmset(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    argv = ["pmset", "-a", "autorestart", "1", "sleep", "0"]
    for k, v in PMSET_EXTRA_TARGETS:
        argv.extend([k, v])
    argv.extend(["lowpowermode", "0"])
    p = run_cmd(argv)
    if p.returncode != 0:
        return f"pmset failed: {p.stderr.strip()}"
    return None


def _mac_probe_software_update(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    bad_req: List[str] = []
    bad_rec: List[str] = []
    for k in SU_REQUIRED_OFF:
        p = run_cmd(["defaults", "read", SU_PREFS, k])
        val = p.stdout.strip() if p.returncode == 0 else "unset"
        if val != "0":
            bad_req.append(f"{k}={val}")
    for k in SU_RECOMMENDED_OFF:
        p = run_cmd(["defaults", "read", SU_PREFS, k])
        val = p.stdout.strip() if p.returncode == 0 else "unset"
        if val != "0":
            bad_rec.append(f"{k}={val}")
    if bad_req:
        return _item_res("macos.software_update", "fail", ", ".join(bad_req + bad_rec), "all 0",
                         "automatic macOS updates/restarts enabled", "run: ./robot provision")
    if bad_rec:
        return _item_res("macos.software_update", "warn", ", ".join(bad_rec), "all 0",
                         "background update checks enabled", "run: ./robot provision")
    return _item_res("macos.software_update", "ok", "all disabled (0)", "all 0")


def _mac_apply_software_update(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    for k in SU_REQUIRED_OFF + SU_RECOMMENDED_OFF:
        p = run_cmd(["defaults", "write", SU_PREFS, k, "-bool", "false"])
        if p.returncode != 0:
            return f"defaults write SoftwareUpdate {k} failed: {p.stderr.strip()}"
    return None


def _mac_probe_apfs_bg(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    notes: List[str] = []
    fix_parts: List[str] = []
    md = run_cmd(["mdutil", "-s", "/"])
    if "Indexing enabled" in (md.stdout + md.stderr):
        notes.append("Spotlight indexing enabled (INC-3)")
        fix_parts.append("run: ./robot provision")
    tm_auto = run_cmd(["defaults", "read", "/Library/Preferences/com.apple.TimeMachine", "AutoBackup"])
    if tm_auto.returncode == 0 and tm_auto.stdout.strip() != "0":
        notes.append(f"Time Machine AutoBackup={tm_auto.stdout.strip()}")
        if "run: ./robot provision" not in fix_parts:
            fix_parts.append("run: ./robot provision")
    tm_snaps = run_cmd(["tmutil", "listlocalsnapshots", "/"])
    snaps = [ln.strip() for ln in tm_snaps.stdout.splitlines() if ln.strip().startswith("com.apple.")]
    if snaps:
        notes.append(f"{len(snaps)} APFS local snapshot(s)")
        fix_parts.append("sudo tmutil deletelocalsnapshots /")
    if notes:
        return _item_res("macos.apfs_background", "warn", "; ".join(notes),
                         "Spotlight off, Time Machine off, 0 local snapshots",
                         "background indexing/snapshots can spike APFS latency (INC-3)",
                         "; ".join(fix_parts))
    return _item_res("macos.apfs_background", "ok", "Spotlight off, Time Machine off, 0 snapshots")


def _mac_apply_apfs_bg(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    errs: List[str] = []
    if shutil.which("mdutil"):
        p = run_cmd(["mdutil", "-i", "off", "/"])
        if p.returncode != 0:
            errs.append(f"mdutil -i off / failed: {(p.stderr or p.stdout).strip()}")
    if shutil.which("tmutil"):
        p = run_cmd(["tmutil", "disable"])
        if p.returncode != 0:
            errs.append(f"tmutil disable failed: {(p.stderr or p.stdout).strip()}")
    return "; ".join(errs) if errs else None


def _mac_probe_user_prefs(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    user = ctx["user"]
    home = user_home_dir(user)
    if current_user_name() == user:
        an = run_cmd(["defaults", "read", "-g", "NSAppSleepDisabled"])
        cr = run_cmd(["defaults", "read", "com.apple.CrashReporter", "DialogType"])
    else:
        an = run_cmd(["defaults", "read", os.path.join(home, "Library/Preferences/.GlobalPreferences"), "NSAppSleepDisabled"])
        cr = run_cmd(["defaults", "read", os.path.join(home, "Library/Preferences/com.apple.CrashReporter"), "DialogType"])
    an_v = an.stdout.strip() if an.returncode == 0 else "unset"
    cr_v = cr.stdout.strip() if cr.returncode == 0 else "unset"
    bad: List[str] = []
    if an_v != "1":
        bad.append(f"NSAppSleepDisabled={an_v}")
    if cr_v != "none":
        bad.append(f"CrashReporter={cr_v}")
    if bad:
        return _item_res("macos.user_prefs", "warn", ", ".join(bad), "NSAppSleepDisabled=1, CrashReporter=none",
                         fix="run: ./robot provision")
    return _item_res("macos.user_prefs", "ok", "App Nap off, CrashReporter none")


def _mac_apply_user_prefs(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    user = ctx["user"]
    p1 = run_as_user(user, ["defaults", "write", "-g", "NSAppSleepDisabled", "-bool", "true"])
    if p1.returncode != 0:
        return f"NSAppSleepDisabled failed: {p1.stderr.strip()}"
    p2 = run_as_user(user, ["defaults", "write", "com.apple.CrashReporter", "DialogType", "none"])
    if p2.returncode != 0:
        return f"CrashReporter DialogType failed: {p2.stderr.strip()}"
    return None


def _mac_probe_ssh(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    lc = run_cmd(["launchctl", "print", "system/com.openssh.sshd"])
    if lc.returncode != 0:
        return _item_res("ssh.remote_login", "fail", "disabled", "enabled",
                         "Remote Login (sshd) is off",
                         "System Settings > General > Sharing > Remote Login")
    home = user_home_dir(ctx["user"])
    ak = os.path.join(home, ".ssh", "authorized_keys")
    if not os.path.isfile(ak) or os.path.getsize(ak) == 0:
        return _item_res("ssh.remote_login", "warn", "sshd on, no authorized_keys", "sshd on + key",
                         fix="run: ./robot provision")
    return _item_res("ssh.remote_login", "ok", f"sshd on ({ak})")


def _apply_authorized_key(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    pubkey = (req.get("ssh_public_key") or "").strip()
    if not pubkey:
        return None
    if "\n" in pubkey or "\r" in pubkey:
        return "refusing multi-line ssh_public_key"
    user = ctx["user"]
    home = user_home_dir(user)
    ssh_dir = os.path.join(home, ".ssh")
    ak = os.path.join(ssh_dir, "authorized_keys")
    os.makedirs(ssh_dir, mode=0o700, exist_ok=True)
    existing = ""
    if os.path.isfile(ak):
        with open(ak, encoding="utf-8") as f:
            existing = f.read()
    if pubkey not in [ln.strip() for ln in existing.splitlines()]:
        with open(ak, "a", encoding="utf-8") as f:
            if existing and not existing.endswith("\n"):
                f.write("\n")
            f.write(pubkey + "\n")
    os.chmod(ssh_dir, 0o700)
    os.chmod(ak, 0o600)
    grp = user_primary_group(user)
    if current_user_name() == "root":
        run_cmd(["chown", "-R", f"{user}:{grp}", ssh_dir])
    return None


def _wifi_ssh_is_active(wifi_dev: str, req: Optional[Dict[str, Any]] = None) -> bool:
    """True if the active SSH session's server IP matches the Wi-Fi interface IP.

    Checks `req['ssh_connection']` first because `sudo` (Defaults env_reset)
    strips `SSH_CONNECTION` before starting the privileged agent.
    """
    raw = str((req or {}).get("ssh_connection") or "") or os.environ.get("SSH_CONNECTION", "")
    conn = raw.split()
    if len(conn) < 3 or not wifi_dev:
        return False
    server_ip = conn[2]
    p = run_cmd(["ipconfig", "getifaddr", wifi_dev])
    wifi_ip = p.stdout.strip() if p.returncode == 0 else ""
    return bool(wifi_ip and wifi_ip == server_ip)


def _mac_probe_radios(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    strict = bool(req.get("competition_radios_off"))
    wifi_dev = ctx["wifi_dev"]
    issues: List[str] = []
    if wifi_dev:
        wp = run_cmd(["networksetup", "-getairportpower", wifi_dev])
        out = (wp.stdout + wp.stderr).strip()
        if ": Off" in out:
            pass
        elif ": On" in out:
            issues.append(f"Wi-Fi ({wifi_dev}) is On")
        else:
            issues.append(f"Wi-Fi ({wifi_dev}) state unreadable: {out or 'no output'}")
    bt_state = "Unknown"
    if shutil.which("blueutil"):
        bp = run_cmd(["blueutil", "--power"])
        if bp.returncode == 0:
            bt_state = "Off" if bp.stdout.strip() == "0" else ("On" if bp.stdout.strip() == "1" else "Unknown")
    else:
        sp = run_cmd(["system_profiler", "SPBluetoothDataType"])
        bt_state = parse_bluetooth_profiler(sp.stdout)
    if bt_state != "Off":
        issues.append(f"Bluetooth is {bt_state}")
    if issues:
        st = "fail" if strict else "warn"
        return _item_res("macos.radios", st, "; ".join(issues), "Wi-Fi Off, Bluetooth Off",
                         fix="run: ./robot provision --radios-off (and System Settings > Bluetooth > Off if needed)")
    return _item_res("macos.radios", "ok", "Wi-Fi Off, Bluetooth Off")


def _mac_apply_radios(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    if not req.get("competition_radios_off"):
        return None
    wifi_dev = ctx["wifi_dev"]
    if wifi_dev:
        if _wifi_ssh_is_active(wifi_dev, req):
            return (f"refusing to disable Wi-Fi ({wifi_dev}): current SSH session arrived over Wi-Fi; "
                    "connect over Ethernet first")
        p = run_cmd(["networksetup", "-setairportpower", wifi_dev, "off"])
        if p.returncode != 0:
            return f"networksetup -setairportpower {wifi_dev} off failed: {p.stderr.strip()}"
    if shutil.which("blueutil"):
        bp = run_cmd(["blueutil", "--power", "0"])
        if bp.returncode != 0:
            return f"blueutil --power 0 failed: {bp.stderr.strip()}"
    else:
        sp = run_cmd(["system_profiler", "SPBluetoothDataType"])
        if parse_bluetooth_profiler(sp.stdout) != "Off":
            log("WARN: Bluetooth is not Off and blueutil is not installed; turn off in System Settings > Bluetooth")
    return None


def _mac_probe_firewall(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    fw_bin = os.environ.get("TALOS_SOCKETFILTERFW", "/usr/libexec/ApplicationFirewall/socketfilterfw")
    if not os.path.isfile(fw_bin):
        return _item_res("macos.firewall", "info", "socketfilterfw absent")
    p = run_cmd([fw_bin, "--getglobalstate"])
    out = (p.stdout + p.stderr).strip()
    if "State = 0" in out or "disabled" in out.lower():
        return _item_res("macos.firewall", "ok", "disabled (trusted robot VLAN)")
    return _item_res("macos.firewall", "warn", out, "disabled or UDP 5803 / TCP 5800 allowed")


def _mac_probe_network(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    iface = req.get("interface") or "Ethernet"
    want_ip = req.get("ip") or ""
    want_mask = req.get("mask") or "255.255.255.0"
    want_router = req.get("router") or ""
    svc_state = ctx["services"].get(iface, "missing")
    want_desc = f"manual {want_ip}/{want_mask}" + (f" gw {want_router}" if want_router else "")
    if svc_state != "enabled":
        st = "fail" if want_ip else "warn"
        return _item_res("network.ethernet", st, f"{iface}: {svc_state}",
                         want_desc if want_ip else "enabled")
    info = ctx["eth_info"] or {}
    actual = f"{info.get('mode', '?')} {info.get('ip') or 'none'}/{info.get('mask') or 'none'} gw {info.get('router') or 'none'}"
    if not want_ip:
        return _item_res("network.ethernet", "info", actual)
    router_ok = (not want_router) or (info.get("router") == want_router)
    if (info.get("mode") == "manual" and info.get("ip") == want_ip
            and info.get("mask") == want_mask and router_ok):
        return _item_res("network.ethernet", "ok", actual, want_desc)
    return _item_res("network.ethernet", "fail", actual, want_desc,
                     fix="run: ./robot provision --network")


def _mac_probe_hostname(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    want = req.get("hostname") or ""
    if not want:
        return _item_res("network.hostname", "info", "not requested")
    lh = run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip()
    hn = run_cmd(["scutil", "--get", "HostName"]).stdout.strip()
    if lh == want and hn == want:
        return _item_res("network.hostname", "ok", want, want)
    return _item_res("network.hostname", "fail", f"LocalHostName={lh or 'unset'}, HostName={hn or 'unset'}",
                     want, fix="run: ./robot provision --network")


def _probe_storage(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    prefix = ctx["prefix"]
    missing = [d for d in (prefix, os.path.join(prefix, "bundles"), os.path.join(prefix, "logs"))
               if not os.path.isdir(d)]
    if missing:
        return _item_res("storage.prefix", "fail", f"missing: {', '.join(missing)}", prefix,
                         fix="run: ./robot provision")
    return _item_res("storage.prefix", "ok", f"{prefix}/{{bundles,logs}} present", prefix)


def _apply_storage(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    prefix = ctx["prefix"]
    user = ctx["user"]
    grp = user_primary_group(user)
    dirs = [prefix, os.path.join(prefix, "bundles"), os.path.join(prefix, "logs")]
    for d in dirs:
        os.makedirs(d, mode=0o755, exist_ok=True)
        os.chmod(d, 0o755)
        if current_user_name() == "root":
            p = run_cmd(["chown", f"{user}:{grp}", d])
            if p.returncode != 0:
                return f"chown {user}:{grp} {d} failed: {p.stderr.strip()}"
    return None


def _probe_build_host(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    if not req.get("build_host"):
        return _item_res("build_host.toolchain", "info", "not requested")
    setup_sh = req.get("setup_sh") or ""
    if not setup_sh or not os.path.isfile(setup_sh):
        return _item_res("build_host.toolchain", "fail", f"setup.sh missing at {setup_sh!r}")
    p = run_as_user(ctx["user"], ["bash", setup_sh, "--check", "--no-rio", "--no-studio", "--no-lint"])
    if p.returncode == 0:
        return _item_res("build_host.toolchain", "ok", "toolchain ready", "setup.sh --check ok")
    return _item_res("build_host.toolchain", "fail", "incomplete", "setup.sh --check ok",
                     (p.stdout + p.stderr).strip()[:300], "run: ./robot provision --build-host")


def _mac_probe_cameras(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    if not req.get("check_cameras"):
        return _item_res("cameras.inventory", "info", "not requested")
    p = run_cmd(["system_profiler", "SPCameraDataType"])
    lines = [ln.rstrip() for ln in p.stdout.splitlines()
             if re.match(r"^\s{4}\S", ln) or "Unique ID:" in ln or "Model ID:" in ln]
    if not lines:
        return _item_res("cameras.inventory", "warn", "no cameras detected",
                         detail="verify headless LaunchDaemon AVFoundation TCC after reboot (DEPLOY-1)")
    return _item_res("cameras.inventory", "ok", " | ".join(ln.strip() for ln in lines[:12]),
                     detail="verify headless LaunchDaemon AVFoundation TCC after reboot (DEPLOY-1)")


def _linux_build_ctx(req: Dict[str, Any]) -> Dict[str, Any]:
    return {
        "user": resolve_robot_user(req),
        "prefix": validate_prefix(req.get("prefix") or "/opt/talos"),
    }


def _linux_probe_platform(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    return _item_res("platform.os", "ok", f"Linux {host_arch()}")


def _linux_probe_account(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    user = ctx["user"]
    if run_cmd(["id", "-u", user]).returncode != 0:
        return _item_res("account.single", "fail", f"missing user {user}", user)
    return _item_res("account.single", "ok", user, user)


def _linux_probe_ssh_keys(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    ak = os.path.join(user_home_dir(ctx["user"]), ".ssh", "authorized_keys")
    if os.path.isfile(ak) and os.path.getsize(ak) > 0:
        return _item_res("ssh.authorized_keys", "ok", ak)
    return _item_res("ssh.authorized_keys", "warn", "no authorized_keys", ak, fix="run: ./robot provision")


def _linux_unmanaged(item_id: str, detail: str) -> Callable[[Dict[str, Any], Dict[str, Any]], Dict[str, Any]]:
    def _fn(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
        return _item_res(item_id, "unmanaged", "not managed on Linux yet", detail=detail)
    return _fn


# build_host.toolchain runs in its own user-TTY `setup-build-host` stage BEFORE
# root `apply` (so Homebrew can use the user's TTY and sudo -v cleanly); `apply`
# probes it read-only and hardens power/OS/SSH/storage.
MACOS_ITEMS: List[Item] = [
    Item("platform.os", _mac_probe_platform, None, ""),
    Item("disk.free_gib", _probe_disk, None, ""),
    Item("macos.clt", _mac_probe_clt, None, "Run: xcode-select --install"),
    Item("account.single", _mac_probe_account, None, "Keep one interactive macOS account (FIELD-5)"),
    Item("build_host.toolchain", _probe_build_host, None, ""),
    Item("boot.deploy_sh", _probe_boot_check, None, "Turn FileVault off in System Settings > Privacy & Security > FileVault"),
    Item("macos.pmset", _mac_probe_pmset_extra, _mac_apply_pmset, ""),
    Item("macos.software_update", _mac_probe_software_update, _mac_apply_software_update, ""),
    Item("macos.apfs_background", _mac_probe_apfs_bg, _mac_apply_apfs_bg, ""),
    Item("macos.user_prefs", _mac_probe_user_prefs, _mac_apply_user_prefs, ""),
    Item("ssh.remote_login", _mac_probe_ssh, _apply_authorized_key, "System Settings > General > Sharing > Remote Login"),
    Item("macos.radios", _mac_probe_radios, _mac_apply_radios, "Turn off Bluetooth in System Settings > Bluetooth"),
    Item("macos.firewall", _mac_probe_firewall, None, ""),
    Item("network.ethernet", _mac_probe_network, None, "Applied via transactional apply-network verb"),
    Item("network.hostname", _mac_probe_hostname, None, "Applied via transactional apply-network verb"),
    Item("storage.prefix", _probe_storage, _apply_storage, ""),
    Item("cameras.inventory", _mac_probe_cameras, None, ""),
]

LINUX_ITEMS: List[Item] = [
    Item("platform.os", _linux_probe_platform, None, ""),
    Item("disk.free_gib", _probe_disk, None, ""),
    Item("account.single", _linux_probe_account, None, ""),
    Item("build_host.toolchain", _probe_build_host, None, ""),
    Item("boot.deploy_sh", _probe_boot_check, None, ""),
    Item("ssh.authorized_keys", _linux_probe_ssh_keys, _apply_authorized_key, ""),
    Item("storage.prefix", _probe_storage, _apply_storage, ""),
    Item("linux.power", _linux_unmanaged("linux.power", "configure firmware AC-power-on manually"), None, ""),
    Item("linux.updates", _linux_unmanaged("linux.updates", "disable unattended-upgrades manually"), None, ""),
    Item("linux.network", _linux_unmanaged("linux.network", "configure static Ethernet via host network manager"), None, ""),
]


def _service_and_live_status(prefix: str, port: int) -> Dict[str, Any]:
    svc = detect_service_state(prefix)
    cur_manifest = parse_bundle_manifest(os.path.join(prefix, "current", "bundle_manifest.toml"))
    live_manifest = None
    telemetry = None
    if port > 0:
        c1, d1, _ = fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=1.5)
        if c1 == 200 and isinstance(d1, dict):
            live_manifest = d1
        c2, d2, _ = fetch_json(f"http://127.0.0.1:{port}/telemetry.json", timeout=1.5)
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


# --- Verb handlers -----------------------------------------------------------

def verb_probe(req: Dict[str, Any]) -> Dict[str, Any]:
    sysname = host_os()
    if sysname == "Darwin":
        ctx = build_macos_ctx(req)
        items = MACOS_ITEMS
    else:
        ctx = _linux_build_ctx(req)
        items = LINUX_ITEMS
    results = [it.probe(req, ctx) for it in items]
    ok = all(r["status"] != "fail" for r in results)
    port = int(req.get("studio_port", 5800))
    return {
        "ok": ok,
        "platform": sysname,
        "arch": host_arch(),
        "items": results,
        "boot_check": ctx.get("boot_check"),
        "runtime": _service_and_live_status(ctx["prefix"], port),
    }


def verb_apply(req: Dict[str, Any]) -> Dict[str, Any]:
    sysname = host_os()
    if sysname == "Darwin":
        ctx = build_macos_ctx(req)
        items = MACOS_ITEMS
    else:
        ctx = _linux_build_ctx(req)
        items = LINUX_ITEMS

    errors: List[str] = []
    applied: List[str] = []
    # Validate requested static network params early so apply fails before mutating anything.
    if req.get("ip"):
        validate_ipv4_host(req["ip"], "ip")
        validate_netmask(req.get("mask") or "255.255.255.0")
        if req.get("router"):
            validate_ipv4_host(req["router"], "router")
        validate_interface(req.get("interface") or "Ethernet")
    if req.get("hostname"):
        validate_hostname(req["hostname"])

    for it in items:
        if it.apply is None:
            continue
        err = it.apply(req, ctx)
        if err:
            errors.append(f"{it.id}: {err}")
        else:
            applied.append(it.id)

    # Fresh re-probe after apply (stateless Requested vs Actual verification).
    after = verb_probe(req)
    # Exclude network.ethernet/hostname from apply's pass verdict since those run
    # in the dedicated transactional `apply-network` stage after `apply`.
    non_net_fails = [
        r for r in after["items"]
        if r["status"] == "fail" and r["id"] not in ("network.ethernet", "network.hostname")
    ]
    return {
        "ok": (not errors) and (not non_net_fails),
        "platform": sysname,
        "applied": applied,
        "errors": errors,
        "items": after["items"],
        "boot_check": after.get("boot_check"),
        "runtime": after.get("runtime"),
    }


def _net_tx_path(tx_id: str) -> str:
    if not TX_ID_RE.match(tx_id):
        raise ValueError(f"invalid tx_id {tx_id!r}")
    return os.path.join(NET_TX_DIR, f"talos_net_tx_{tx_id}.pending")


def _net_ack_path(tx_id: str) -> str:
    if not TX_ID_RE.match(tx_id):
        raise ValueError(f"invalid tx_id {tx_id!r}")
    return os.path.join(NET_TX_DIR, f"talos_net_tx_{tx_id}.ack")


def _setmanual_argv(iface: str, ip: str, mask: str, router: str) -> List[str]:
    argv = ["networksetup", "-setmanual", iface, ip, mask]
    if router:
        argv.append(router)
    return argv


def _restore_network_state(iface: str, prev_net: Dict[str, Any], prev_host: Dict[str, Any],
                           restore_net: bool = True, restore_host: bool = True) -> None:
    if restore_net:
        if prev_net.get("mode") == "manual" and prev_net.get("ip"):
            run_cmd(_setmanual_argv(iface, prev_net["ip"], prev_net.get("mask") or "255.255.255.0",
                                    prev_net.get("router") or ""))
        elif prev_net.get("mode") == "dhcp":
            run_cmd(["networksetup", "-setdhcp", iface])
    if restore_host:
        for k in ("ComputerName", "LocalHostName", "HostName"):
            if prev_host.get(k):
                run_cmd(["scutil", "--set", k, prev_host[k]])


def _tx_is_confirmed(token_path: str, ack_path: str, tx_id: str) -> bool:
    if not os.path.exists(token_path):
        return True
    if not ack_path or not tx_id or not os.path.lexists(ack_path):
        return False
    try:
        st = os.lstat(ack_path)
        if not stat.S_ISREG(st.st_mode):
            return False
        fd = os.open(ack_path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
        with os.fdopen(fd, "r", encoding="utf-8") as f:
            return f.read().strip() == tx_id
    except OSError:
        return False


def _cleanup_tx_files(token_path: str, ack_path: str = "") -> None:
    for p in (token_path, ack_path):
        if p:
            try:
                os.unlink(p)
            except OSError:
                pass


def _run_rollback_timer(token_path: str, delay_s: int) -> int:
    if not os.path.exists(token_path):
        return 0
    try:
        with open(token_path, encoding="utf-8") as f:
            st = json.load(f)
    except OSError:
        return 0
    ack_path = str(st.get("ack_path") or "")
    tx_id = str(st.get("tx_id") or "")
    deadline = time.monotonic() + max(0, delay_s)
    while True:
        if _tx_is_confirmed(token_path, ack_path, tx_id):
            _cleanup_tx_files(token_path, ack_path)
            return 0
        rem = deadline - time.monotonic()
        if rem <= 0:
            break
        time.sleep(min(0.25, rem))
    if _tx_is_confirmed(token_path, ack_path, tx_id):
        _cleanup_tx_files(token_path, ack_path)
        return 0
    _restore_network_state(st["iface"], st.get("prev_net") or {}, st.get("prev_host") or {})
    _cleanup_tx_files(token_path, ack_path)
    return 0


def _run_commit_network(token_path: str, apply_delay_s: int, rollback_timeout_s: int) -> int:
    """Apply static Ethernet/hostname after apply-network returns its JSON result, then auto-rollback unless confirmed."""
    if apply_delay_s > 0:
        time.sleep(apply_delay_s)
    if not os.path.exists(token_path):
        return 0
    try:
        with open(token_path, encoding="utf-8") as f:
            st = json.load(f)
    except OSError:
        return 0
    iface = st["iface"]
    prev_net = st.get("prev_net") or {}
    prev_host = st.get("prev_host") or {}
    want_net = st.get("want_net") or {}
    want_host = str(st.get("want_host") or "")
    ack_path = str(st.get("ack_path") or "")

    host_dirty = False
    if want_host:
        for k in ("ComputerName", "LocalHostName", "HostName"):
            p = run_cmd(["scutil", "--set", k, want_host])
            if p.returncode != 0:
                if host_dirty:
                    _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
                _cleanup_tx_files(token_path, ack_path)
                return 1
            host_dirty = True
    if want_net.get("ip"):
        p = run_cmd(_setmanual_argv(iface, want_net["ip"], want_net["mask"], want_net.get("router") or ""))
        if p.returncode != 0:
            if host_dirty:
                _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
            _cleanup_tx_files(token_path, ack_path)
            return 1
    return _run_rollback_timer(token_path, rollback_timeout_s)


def verb_apply_network(req: Dict[str, Any]) -> Dict[str, Any]:
    """Transactional static Ethernet + hostname with detached timed rollback and non-root confirmation.

    By default (`apply_delay_s = 2`), spawns a detached `_commit-network` helper
    and returns immediately so the caller finishes downloading the JSON result
    and closing its SSH ControlMaster BEFORE the old Ethernet IP disappears.
    Creates a user-owned `.ack` file so `confirm-network` needs no second sudo
    prompt on the new IP.
    """
    sysname = host_os()
    if sysname != "Darwin":
        return {"ok": True, "unmanaged": True, "detail": "static network configuration is not managed on Linux yet"}

    iface = validate_interface(req.get("interface") or "Ethernet")
    want_ip = validate_ipv4_host(req["ip"], "ip") if req.get("ip") else ""
    want_mask = validate_netmask(req.get("mask") or "255.255.255.0") if want_ip else ""
    want_router = validate_ipv4_host(req["router"], "router") if (want_ip and req.get("router")) else ""
    want_host = validate_hostname(req["hostname"]) if req.get("hostname") else ""
    tx_id = str(req.get("tx_id") or "")
    timeout_s = int(req.get("rollback_timeout_s") or 45)
    if timeout_s < 1 or timeout_s > 300:
        raise ValueError(f"invalid rollback_timeout_s {timeout_s}")
    raw_delay = req.get("apply_delay_s")
    apply_delay_s = 2 if raw_delay is None else int(raw_delay)
    if apply_delay_s < 0 or apply_delay_s > 15:
        raise ValueError(f"invalid apply_delay_s {apply_delay_s}")
    token_path = _net_tx_path(tx_id)
    ack_path = _net_ack_path(tx_id)

    # Check service exists and is enabled.
    svcs = parse_network_services(run_cmd(["networksetup", "-listallnetworkservices"]).stdout)
    if want_ip and svcs.get(iface) != "enabled":
        return {"ok": False, "error": f"network service {iface!r} is {svcs.get(iface, 'missing')}"}

    prev_net = parse_networksetup_getinfo(run_cmd(["networksetup", "-getinfo", iface]).stdout)
    prev_host = {
        "ComputerName": run_cmd(["scutil", "--get", "ComputerName"]).stdout.strip(),
        "LocalHostName": run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip(),
        "HostName": run_cmd(["scutil", "--get", "HostName"]).stdout.strip(),
    }

    already_ok = True
    router_ok = (not want_router) or (prev_net["router"] == want_router)
    if want_ip and not (
        prev_net["mode"] == "manual"
        and prev_net["ip"] == want_ip
        and prev_net["mask"] == want_mask
        and router_ok
    ):
        already_ok = False
    if want_host and not (prev_host["LocalHostName"] == want_host and prev_host["HostName"] == want_host):
        already_ok = False
    if already_ok:
        return {"ok": True, "changed": False, "tx_id": tx_id, "previous": prev_net}

    # Create exclusive root-owned pending token + user-owned ack file (mode 0600, O_NOFOLLOW).
    flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_NOFOLLOW", 0)
    fd_ack = os.open(ack_path, flags, 0o600)
    os.close(fd_ack)
    if current_user_name() == "root":
        user = resolve_robot_user(req)
        grp = user_primary_group(user)
        p_ch = run_cmd(["chown", f"{user}:{grp}", ack_path])
        if p_ch.returncode != 0:
            _cleanup_tx_files("", ack_path)
            return {"ok": False, "error": f"chown {ack_path} failed: {p_ch.stderr.strip()}"}

    try:
        fd = os.open(token_path, flags, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({
                "tx_id": tx_id,
                "ack_path": ack_path,
                "iface": iface,
                "prev_net": prev_net,
                "prev_host": prev_host,
                "want_net": {"ip": want_ip, "mask": want_mask, "router": want_router},
                "want_host": want_host,
            }, f)
    except Exception:
        _cleanup_tx_files(token_path, ack_path)
        raise

    if apply_delay_s > 0:
        if not req.get("no_rollback_timer"):
            subprocess.Popen(
                [
                    sys.executable,
                    os.path.realpath(__file__),
                    "_commit-network",
                    token_path,
                    str(apply_delay_s),
                    str(timeout_s),
                ],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        return {
            "ok": True,
            "changed": True,
            "deferred": True,
            "apply_delay_s": apply_delay_s,
            "tx_id": tx_id,
            "rollback_timeout_s": timeout_s,
            "previous": prev_net,
            "requested": {"iface": iface, "ip": want_ip, "mask": want_mask, "router": want_router, "hostname": want_host},
        }

    timer_proc = None
    if not req.get("no_rollback_timer"):
        timer_proc = subprocess.Popen(
            [sys.executable, os.path.realpath(__file__), "_rollback-network", token_path, str(timeout_s)],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

    def _abort_tx(err_msg: str, host_dirty: bool) -> Dict[str, Any]:
        _cleanup_tx_files(token_path, ack_path)
        if timer_proc is not None:
            try:
                timer_proc.terminate()
            except OSError:
                pass
        if host_dirty:
            _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
        return {"ok": False, "error": err_msg}

    host_dirty = False
    if want_host:
        for k in ("ComputerName", "LocalHostName", "HostName"):
            p = run_cmd(["scutil", "--set", k, want_host])
            if p.returncode != 0:
                return _abort_tx(f"scutil --set {k} failed: {p.stderr.strip()}", host_dirty)
            host_dirty = True
    if want_ip:
        p = run_cmd(_setmanual_argv(iface, want_ip, want_mask, want_router))
        if p.returncode != 0:
            return _abort_tx(f"networksetup -setmanual failed: {p.stderr.strip()}", host_dirty)

    return {
        "ok": True,
        "changed": True,
        "deferred": False,
        "apply_delay_s": 0,
        "tx_id": tx_id,
        "rollback_timeout_s": timeout_s,
        "previous": prev_net,
        "requested": {"iface": iface, "ip": want_ip, "mask": want_mask, "router": want_router, "hostname": want_host},
    }


def verb_confirm_network(req: Dict[str, Any]) -> Dict[str, Any]:
    """Confirm a pending network transaction WITHOUT requiring root/sudo."""
    tx_id = str(req.get("tx_id") or "")
    token_path = _net_tx_path(tx_id)
    ack_path = _net_ack_path(tx_id)
    iface = validate_interface(req.get("interface") or "Ethernet")
    actual = parse_networksetup_getinfo(run_cmd(["networksetup", "-getinfo", iface]).stdout)
    if not (os.path.lexists(token_path) and os.path.lexists(ack_path)):
        return {
            "ok": False,
            "confirmed": False,
            "error": f"transaction {tx_id} is not pending (unknown or already rolled back)",
            "actual": actual,
        }
    want_ip = req.get("ip") or ""
    want_host = req.get("hostname") or ""
    matched = True
    if want_ip:
        matched = matched and (actual.get("mode") == "manual" and actual.get("ip") == want_ip)
    if want_host:
        lh = run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip()
        hn = run_cmd(["scutil", "--get", "HostName"]).stdout.strip()
        actual["LocalHostName"] = lh
        actual["HostName"] = hn
        matched = matched and (lh == want_host and hn == want_host)
    if not matched:
        return {
            "ok": False,
            "confirmed": False,
            "error": "actual network state does not match requested config; rollback remains armed",
            "actual": actual,
        }
    try:
        st = os.lstat(ack_path)
        if not stat.S_ISREG(st.st_mode):
            return {"ok": False, "confirmed": False, "error": "ack path is not a regular file", "actual": actual}
        fd = os.open(ack_path, os.O_WRONLY | os.O_TRUNC | getattr(os, "O_NOFOLLOW", 0))
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(tx_id + "\n")
            f.flush()
            os.fsync(f.fileno())
    except OSError as exc:
        return {"ok": False, "confirmed": False, "error": f"failed to write confirmation ack: {exc}", "actual": actual}
    return {"ok": True, "confirmed": True, "actual": actual}


def evaluate_safety_gate(prefix: str, port: int, hint_bundle: str = "") -> Dict[str, Any]:
    svc = detect_service_state(prefix, hint_bundle)
    pre_sid, pre_start, _ = snapshot_session(port, prefix)
    base = {
        "running_bundle": svc["running_bundle"],
        "service_loaded": svc["loaded"],
        "service_running": svc["running"],
        "session_id": pre_sid,
        "start_wall_ns": pre_start,
    }
    if not svc["loaded"]:
        return dict(base, classification="CONFIRMED_SAFE", code="NOT_LOADED", detail="")
    if not svc["running"]:
        return dict(base, classification="CONFIRMED_SAFE", code="STOPPED", detail="")
    if port == 0:
        return dict(base, classification="UNKNOWN_ENABLED", code="PORT_DISABLED",
                    detail="studio_port=0 disables telemetry probe")

    has_studio = False
    if svc["running_bundle"]:
        bm = parse_bundle_manifest(os.path.join(svc["running_bundle"], "bundle_manifest.toml"))
        has_studio = bool(bm.get("has_studio"))

    code, data, err = fetch_json(f"http://127.0.0.1:{port}/telemetry.json", timeout=2.5)
    if code == 503:
        return dict(base, classification="REFUSED", code="BRIDGE_NO_TELEMETRY", detail="http_503")
    if code is None:
        if not has_studio:
            return dict(base, classification="UNKNOWN_ENABLED", code="NO_STUDIO",
                        detail="running bundle carries no Studio bridge")
        return dict(base, classification="REFUSED", code="UNREACHABLE", detail=err)
    if code != 200 or not isinstance(data, dict):
        return dict(base, classification="REFUSED", code="UNKNOWN", detail=err or f"http_{code}")
    channels = data.get("channels")
    if not isinstance(channels, dict):
        return dict(base, classification="REFUSED", code="UNKNOWN", detail="missing_channels")

    age_ms = data.get("age_ms")
    if (not isinstance(age_ms, (int, float)) or isinstance(age_ms, bool)
            or not math.isfinite(age_ms) or age_ms < 0 or age_ms > 2000):
        return dict(base, classification="REFUSED", code="STALE", detail=f"age_ms={age_ms!r}")

    entry = channels.get("hw/state/driver_station/enabled")
    val = (entry.get("value") if isinstance(entry, dict) else entry) if entry is not None else None
    # TelemetryJson emits `"value": null` when a topic is absent or older than stale_timeout_us
    # (e.g., RoboRIO off or unplugged on the bench) -> treat as UNKNOWN_ENABLED (NO_DS).
    if entry is None or val is None:
        return dict(base, classification="UNKNOWN_ENABLED", code="NO_DS",
                    detail=f"no Driver Station packet (age_ms={age_ms})")
    if val in (1, True, "1"):
        return dict(base, classification="REFUSED", code="ENABLED", detail=f"age_ms={age_ms}")
    if val in (0, False, "0"):
        return dict(base, classification="CONFIRMED_SAFE", code="DISABLED", detail=f"age_ms={age_ms}")
    return dict(base, classification="REFUSED", code="UNKNOWN", detail=f"enabled={val!r}")


def _check_gate_allowed(prefix: str, port: int, hint_bundle: str,
                        force: bool, allow_unknown: bool) -> Tuple[bool, Dict[str, Any]]:
    gate = evaluate_safety_gate(prefix, port, hint_bundle)
    cls = gate["classification"]
    allowed = (
        cls == "CONFIRMED_SAFE"
        or (cls == "UNKNOWN_ENABLED" and (allow_unknown or force))
        or (cls == "REFUSED" and force)
    )
    return allowed, gate


def verb_gate_and_restart(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    port = int(req.get("studio_port", 5800))
    hint_bundle = str(req.get("hint_bundle") or "")
    action = str(req.get("action") or "none")
    force = bool(req.get("force"))
    allow_unknown = bool(req.get("allow_unknown_enabled"))

    allowed, gate = _check_gate_allowed(prefix, port, hint_bundle, force, allow_unknown)
    if not allowed:
        return {"ok": False, "gate": gate, "action_taken": "none"}

    if action == "none":
        return {"ok": True, "gate": gate, "action_taken": "none"}

    if action == "restart":
        if not gate["service_loaded"]:
            return {"ok": True, "gate": gate, "action_taken": "not_loaded"}
        if host_os() == "Darwin":
            p = run_cmd(["launchctl", "kickstart", "-k", "system/org.talos.robot"])
        else:
            p = run_cmd(["systemctl", "restart", "talos.service"])
        if p.returncode != 0:
            return {"ok": False, "gate": gate, "action_taken": "restart_failed",
                    "error": (p.stdout + p.stderr).strip()}
        return {"ok": True, "gate": gate, "action_taken": "restarted"}

    if action == "enable-boot":
        deploy_sh = str(req.get("deploy_sh") or "")
        if not deploy_sh or not os.path.isfile(deploy_sh):
            return {"ok": False, "gate": gate, "error": f"deploy.sh not found at {deploy_sh!r}"}
        user = resolve_robot_user(req)
        p = run_cmd(["bash", deploy_sh, "enable-boot", "--prefix", prefix, "--user", user], timeout=120.0)
        if p.returncode != 0:
            return {"ok": False, "gate": gate, "action_taken": "enable_boot_failed",
                    "error": (p.stdout + p.stderr).strip()}
        if host_os() != "Darwin":
            # Linux deploy.sh enable-boot installs/enables talos.service without starting it.
            sp = run_cmd(["systemctl", "restart", "talos.service"], timeout=60.0)
            if sp.returncode != 0:
                return {"ok": False, "gate": gate, "action_taken": "enable_boot_restart_failed",
                        "error": (sp.stdout + sp.stderr).strip()}
        return {"ok": True, "gate": gate, "action_taken": "enabled_boot", "output": p.stdout}

    raise ValueError(f"unknown action {action!r}")


def verb_verify_session(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    port = int(req.get("studio_port", 5800))
    timeout_s = float(req.get("timeout_s") or 20.0)
    pre_sid = str(req.get("pre_session_id") or "")
    pre_start = int(req.get("pre_start_wall_ns") or 0)

    bm = parse_bundle_manifest(os.path.join(prefix, "current", "bundle_manifest.toml"))
    want_sha = str(bm.get("config_sha256") or "")
    want_rev = str(bm.get("git_revision") or "")
    if not want_sha:
        return {"ok": False, "error": f"{prefix}/current/bundle_manifest.toml has no config_sha256"}

    def is_new(cand: Dict[str, Any]) -> bool:
        sid = str(cand.get("session_id") or "")
        sw = cand.get("start_wall_ns")
        if not pre_sid and pre_start == 0:
            return True
        if pre_sid and sid and sid != pre_sid:
            return True
        if isinstance(sw, int) and pre_start > 0 and sw > pre_start:
            return True
        return False

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        live = None
        if port > 0:
            sc, sdata, _ = fetch_json(f"http://127.0.0.1:{port}/drive/summary.json", timeout=1.5)
            if sc == 200 and isinstance(sdata, dict) and sdata.get("launch_refused"):
                return {
                    "ok": False,
                    "launch_refused": True,
                    "error": f"launcher refused session: {sdata.get('refusal_reason') or 'unknown'}",
                }
            mc, mdata, _ = fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=1.5)
            if mc == 200 and isinstance(mdata, dict):
                live = mdata
        disk = newest_disk_manifest(prefix)
        for cand in (live, disk):
            if not isinstance(cand, dict) or not is_new(cand):
                continue
            got_sha = str(cand.get("config_sha256") or "")
            got_rev = str(cand.get("git_revision") or "")
            if got_sha == want_sha and (not want_rev or got_rev == want_rev):
                # Confirm the boot service itself is still running (a manifest on disk
                # alone could belong to a launcher that already crashed).
                svc_now = detect_service_state(prefix)
                if not svc_now.get("running"):
                    continue
                cur_link = os.path.join(prefix, "current")
                bundle_name = os.path.basename(os.readlink(cur_link)) if os.path.islink(cur_link) else "current"
                return {
                    "ok": True,
                    "session_id": str(cand.get("session_id") or ""),
                    "bundle": bundle_name,
                    "config_sha256": got_sha,
                    "git_revision": got_rev,
                    "service_state": svc_now.get("state", "running"),
                }
        time.sleep(0.25)

    svc = detect_service_state(prefix)
    tail: List[str] = []
    stderr_log = "/Library/Logs/talos/launchd.stderr.log"
    if os.path.isfile(stderr_log):
        with open(stderr_log, encoding="utf-8", errors="replace") as f:
            tail = [ln.rstrip() for ln in collections.deque(f, maxlen=20)]
    return {
        "ok": False,
        "error": f"timed out waiting for live session matching config_sha256={want_sha[:16]}",
        "service_state": svc["state"],
        "stderr_tail": tail,
    }


def _dir_size_bytes(path: str) -> int:
    total = 0
    if not os.path.exists(path):
        return 0
    if os.path.isfile(path) or os.path.islink(path):
        try:
            return os.lstat(path).st_size
        except OSError:
            return 0
    for root, _dirs, files in os.walk(path):
        for fn in files:
            p = os.path.join(root, fn)
            try:
                total += os.lstat(p).st_size
            except OSError:
                pass
    return total


def verb_clean(req: Dict[str, Any]) -> Dict[str, Any]:
    """List sizes and optionally prune old bundles (via deploy.sh) & talOS build/disk caches.

    Always derives cache paths under `$HOME/.cache` (never accepts arbitrary paths
    from the request), reports what `deploy.sh prune` actually removed, and never
    deletes `<prefix>/logs`.
    """
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    keep = int(req.get("keep") if req.get("keep") is not None else 3)
    if keep < 0 or keep > 1000:
        raise ValueError(f"invalid keep count {keep}")
    apply_clean = bool(req.get("apply"))
    deploy_sh = str(req.get("deploy_sh") or "")
    home = os.path.realpath(os.path.expanduser("~"))
    build_root = os.path.join(home, ".cache", "talos-remote-build")
    disk_cache = os.path.join(home, ".cache", "talos-bazel-disk")
    cache_dir = os.path.join(home, ".cache", "talos")
    self_path = os.path.realpath(__file__)

    bundles_dir = os.path.join(prefix, "bundles")
    cur_real = os.path.realpath(os.path.join(prefix, "current")) if os.path.exists(os.path.join(prefix, "current")) else ""
    prev_real = os.path.realpath(os.path.join(prefix, "previous")) if os.path.exists(os.path.join(prefix, "previous")) else ""

    def _list_bundle_dirs() -> List[str]:
        if not os.path.isdir(bundles_dir):
            return []
        return sorted(
            [os.path.join(bundles_dir, e) for e in os.listdir(bundles_dir)
             if os.path.isdir(os.path.join(bundles_dir, e)) and not os.path.islink(os.path.join(bundles_dir, e))],
            reverse=True,
        )

    before_bundles = _list_bundle_dirs()
    prunable_bundles: List[Dict[str, Any]] = []
    for idx, d in enumerate(before_bundles, 1):
        rp = os.path.realpath(d)
        if idx <= keep or rp in (cur_real, prev_real):
            continue
        prunable_bundles.append({"path": d, "bytes": _dir_size_bytes(d)})

    cache_targets: List[Dict[str, Any]] = []
    for cpath in (build_root, disk_cache):
        if os.path.isdir(cpath) and not os.path.islink(cpath):
            cache_targets.append({"path": cpath, "bytes": _dir_size_bytes(cpath)})
    if os.path.isdir(cache_dir):
        for fn in sorted(os.listdir(cache_dir)):
            if fn.startswith("agent-") and fn.endswith(".py"):
                p = os.path.join(cache_dir, fn)
                if os.path.realpath(p) != self_path:
                    cache_targets.append({"path": p, "bytes": _dir_size_bytes(p)})

    removed: List[str] = []
    if apply_clean:
        if os.path.isdir(bundles_dir) and deploy_sh and os.path.isfile(deploy_sh):
            p = run_cmd(["bash", deploy_sh, "prune", "--prefix", prefix, "--keep", str(keep)], timeout=120.0)
            if p.returncode != 0:
                return {"ok": False, "error": f"deploy.sh prune failed: {(p.stdout + p.stderr).strip()}"}
            after_set = set(_list_bundle_dirs())
            removed.extend([d for d in before_bundles if d not in after_set])
        elif prunable_bundles:
            return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
        for c in cache_targets:
            p = c["path"]
            if os.path.isdir(p) and not os.path.islink(p):
                shutil.rmtree(p, onerror=_force_writable)
            elif os.path.lexists(p):
                os.unlink(p)
            removed.append(p)

    return {
        "ok": True,
        "applied": apply_clean,
        "prunable_bundles": prunable_bundles,
        "cache_targets": cache_targets,
        "total_bytes": sum(x["bytes"] for x in prunable_bundles) + sum(x["bytes"] for x in cache_targets),
        "removed": removed,
        "logs_preserved": os.path.join(prefix, "logs"),
    }


def verb_setup_build_host(req: Dict[str, Any]) -> Dict[str, Any]:
    """Run tools/setup.sh in the invoking user's own session, streaming live output."""
    setup_sh = str(req.get("setup_sh") or "")
    if not setup_sh or not os.path.isfile(setup_sh):
        return {"ok": False, "error": f"setup.sh not found at {setup_sh!r}"}
    env = _with_brew_path()
    p = subprocess.run(["bash", setup_sh, "--yes", "--no-rio", "--no-studio", "--no-lint"], env=env)
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"setup.sh failed (exit {p.returncode})",
    }


def verb_install(req: Dict[str, Any]) -> Dict[str, Any]:
    """Re-check enabled-robot safety gate right before install, stream deploy.sh install, and clean staging."""
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    stage_abs = _resolve_home_rel(str(req.get("stage_rel") or ""), "stage_rel")
    cleanup = True if req.get("cleanup_stage") is None else bool(req.get("cleanup_stage"))
    port = int(req.get("studio_port", 5800))
    hint_bundle = str(req.get("hint_bundle") or "")
    force = bool(req.get("force"))
    allow_unknown = bool(req.get("allow_unknown_enabled"))

    argv = ["bash", deploy_sh, "install", stage_abs, "--prefix", prefix]
    if req.get("no_warm_up"):
        argv.append("--no-warm-up")
    try:
        # Re-check gate right before install (warm-up/graph-check still run before the link flip).
        allowed, gate = _check_gate_allowed(prefix, port, hint_bundle, force, allow_unknown)
        if not allowed:
            return {
                "ok": False,
                "gate": gate,
                "error": f"REFUSED install (post-build safety gate): {gate['code']} ({gate.get('detail', '')})",
            }
        p = subprocess.run(argv, env=_with_brew_path())
        return {
            "ok": p.returncode == 0,
            "returncode": p.returncode,
            "error": "" if p.returncode == 0 else f"deploy.sh install failed (exit {p.returncode})",
        }
    finally:
        if cleanup and os.path.isdir(stage_abs) and not os.path.islink(stage_abs):
            shutil.rmtree(stage_abs, onerror=_force_writable)


def verb_remote_build(req: Dict[str, Any]) -> Dict[str, Any]:
    """Build a synced workspace natively via Bazel (streaming live) and optionally verify --nofetch or install."""
    repo_name = validate_repo_name(str(req.get("repo_name") or ""))
    bundle = validate_target(str(req.get("bundle") or ""))
    gc_gb = int(req.get("disk_cache_max_gb") or 20)
    if gc_gb < 1 or gc_gb > 500:
        raise ValueError(f"invalid disk_cache_max_gb {gc_gb}")
    verify_nofetch = bool(req.get("verify_nofetch"))
    do_install = bool(req.get("install"))

    work_dir = _resolve_home_rel(f".cache/talos-remote-build/{repo_name}", "repo_name")
    if not os.path.isdir(work_dir):
        return {"ok": False, "error": f"synced workspace not found at {work_dir}"}
    home = os.path.realpath(os.path.expanduser("~"))
    cache_dir = os.path.join(home, ".cache", "talos-bazel-disk")
    os.makedirs(cache_dir, exist_ok=True)
    env = _with_brew_path()

    base_flags = [
        "--config=release",
        f"--disk_cache={cache_dir}",
        f"--experimental_disk_cache_gc_max_size={gc_gb}G",
    ]
    p1 = subprocess.run(["bazel", "build"] + base_flags + [bundle], env=env, cwd=work_dir)
    if p1.returncode != 0:
        return {"ok": False, "returncode": p1.returncode, "error": f"bazel build failed (exit {p1.returncode})"}

    if verify_nofetch:
        p2 = subprocess.run(["bazel", "build", "--nofetch"] + base_flags + [bundle], env=env, cwd=work_dir)
        if p2.returncode != 0:
            return {"ok": False, "returncode": p2.returncode,
                    "error": f"offline --nofetch bazel build failed (exit {p2.returncode})"}

    if do_install:
        prefix = validate_prefix(req.get("prefix") or "/opt/talos")
        deploy_sh = str(req.get("deploy_sh") or "")
        if not deploy_sh or not os.path.isfile(deploy_sh):
            return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
        # Re-check gate right before install (warm-up/graph-check still run before the link flip).
        port = int(req.get("studio_port", 5800))
        hint_bundle = str(req.get("hint_bundle") or "")
        force = bool(req.get("force"))
        allow_unknown = bool(req.get("allow_unknown_enabled"))
        allowed, gate = _check_gate_allowed(prefix, port, hint_bundle, force, allow_unknown)
        if not allowed:
            return {
                "ok": False,
                "gate": gate,
                "error": f"REFUSED install (post-build safety gate): {gate['code']} ({gate.get('detail', '')})",
            }
        cq = run_cmd(["bazel", "cquery", "--config=release", "--output=files", bundle],
                     timeout=120.0, env=env, cwd=work_dir)
        rel_out = cq.stdout.splitlines()[0].strip() if cq.stdout.strip() else ""
        bundle_abs = os.path.join(work_dir, rel_out) if rel_out else ""
        if not (bundle_abs and os.path.isfile(os.path.join(bundle_abs, "run.sh"))
                and os.access(os.path.join(bundle_abs, "run.sh"), os.X_OK)):
            return {"ok": False, "error": f"no executable bundle produced at {bundle_abs!r}"}
        inst_argv = ["bash", deploy_sh, "install", bundle_abs, "--prefix", prefix]
        if req.get("no_warm_up"):
            inst_argv.append("--no-warm-up")
        ip = subprocess.run(inst_argv, env=env)
        if ip.returncode != 0:
            return {"ok": False, "returncode": ip.returncode,
                    "error": f"deploy.sh install failed (exit {ip.returncode})"}

    return {"ok": True, "returncode": 0}


def verb_rollback(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    argv = ["bash", deploy_sh, "rollback", "--prefix", prefix]
    if req.get("no_warm_up"):
        argv.append("--no-warm-up")
    p = subprocess.run(argv, env=_with_brew_path())
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"deploy.sh rollback failed (exit {p.returncode})",
    }


def verb_logs(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    p = subprocess.run(["bash", deploy_sh, "logs", "--prefix", prefix], env=_with_brew_path())
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"deploy.sh logs failed (exit {p.returncode})",
    }


def verb_qualify(req: Dict[str, Any]) -> Dict[str, Any]:
    """Run tools/mac_qualify.sh from a real synced talOS checkout."""
    talos_abs = _resolve_home_rel(str(req.get("talos_rel") or ".cache/talos-remote-build/talos"), "talos_rel")
    qualify_sh = os.path.join(talos_abs, "tools", "mac_qualify.sh")
    if not os.path.isfile(qualify_sh):
        return {"ok": False, "error": f"mac_qualify.sh not found in synced talOS checkout at {talos_abs}"}
    env = _with_brew_path()
    p = subprocess.run(["bash", qualify_sh], cwd=talos_abs, env=env)
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"mac_qualify.sh failed (exit {p.returncode})",
    }


VERBS = {
    "probe": verb_probe,
    "apply": verb_apply,
    "setup-build-host": verb_setup_build_host,
    "apply-network": verb_apply_network,
    "confirm-network": verb_confirm_network,
    "gate-and-restart": verb_gate_and_restart,
    "verify-session": verb_verify_session,
    "clean": verb_clean,
    "install": verb_install,
    "remote-build": verb_remote_build,
    "rollback": verb_rollback,
    "logs": verb_logs,
    "qualify": verb_qualify,
}


def main(argv: Optional[List[str]] = None) -> int:
    args_list = sys.argv[1:] if argv is None else list(argv)
    if args_list and args_list[0] == "_rollback-network":
        if len(args_list) != 3:
            sys.stderr.write("usage: remote_agent.py _rollback-network <token_path> <delay_s>\n")
            return 2
        return _run_rollback_timer(args_list[1], int(args_list[2]))
    if args_list and args_list[0] == "_commit-network":
        if len(args_list) != 4:
            sys.stderr.write("usage: remote_agent.py _commit-network <token_path> <apply_delay_s> <rollback_timeout_s>\n")
            return 2
        return _run_commit_network(args_list[1], int(args_list[2]), int(args_list[3]))

    parser = argparse.ArgumentParser(description="talOS main-processor remote agent")
    parser.add_argument("verb", choices=sorted(VERBS.keys()))
    parser.add_argument("--request", required=True, help="JSON request file path (or '-')")
    parser.add_argument("--result", required=True, help="JSON result file path (or '-')")
    args = parser.parse_args(args_list)

    try:
        if args.request == "-":
            req = json.load(sys.stdin)
        else:
            with open(args.request, encoding="utf-8") as f:
                req = json.load(f)
        if not isinstance(req, dict):
            raise ValueError("request JSON must be an object")
        res = VERBS[args.verb](req)
    except Exception as exc:  # noqa: BLE001 — fail closed into structured result
        res = {"ok": False, "error": str(exc)}

    out_text = json.dumps(res, indent=2) + "\n"
    if args.result == "-":
        sys.stdout.write(out_text)
    else:
        tmp = args.result + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(out_text)
        os.chmod(tmp, 0o644)
        os.replace(tmp, args.result)
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
