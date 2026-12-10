"""Shared constants, fail-closed validators, and low-level OS/HTTP helpers.

Strictly Python 3.9 stdlib syntax.
"""

import ipaddress
import json
import os
import re
import socket
import stat
import subprocess
import sys
import urllib.error
import urllib.request
from typing import Any, Callable, Dict, List, Optional, Tuple


# --- Constants ---------------------------------------------------------------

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
SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
REPO_NAME_RE = re.compile(r"^[A-Za-z0-9._-]+$")
TARGET_RE = re.compile(r"^(?:@[A-Za-z0-9_.-]*)?//[A-Za-z0-9_./-]*(?::[A-Za-z0-9_./+-]+)?$")
USER_RE = re.compile(r"^[a-z_][a-z0-9_.-]*$")
HOSTNAME_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?$")
TX_ID_RE = re.compile(r"^[a-z0-9]{8,40}$")
IFACE_RE = re.compile(r"^[A-Za-z0-9 ._()/-]{1,64}$")

DEFAULT_CMD_TIMEOUT_S = 30.0
DEFAULT_HTTP_TIMEOUT_S = 2.0
EXIT_CMD_NOT_FOUND = 127
EXIT_CMD_TIMEOUT = 124
IPV4_OCTET_COUNT = 4
IPV4_MAX_OCTET = 255
IPV4_FIRST_OCTET_MULTICAST = 224
IPV4_LOOPBACK_FIRST_OCTET = 127
IPV4_MASK_FULL = 0xFFFFFFFF
MAX_LOG_TAIL_LINES = 100000

_IN_MEMORY_AGENT_SOURCE: Optional[str] = None
_STANDALONE_SOURCE_BUILDER: Optional[Callable[[], str]] = None

_USER_OP_STDIN_LOADER = (
    "import json,sys\n"
    "def _rx(n):\n"
    " b=bytearray()\n"
    " while len(b)<n:\n"
    "  c=sys.stdin.buffer.read(n-len(b))\n"
    "  if not c:raise EOFError('truncated user-op stdin')\n"
    "  b.extend(c)\n"
    " return bytes(b)\n"
    "h=sys.stdin.buffer.readline().decode('ascii').split()\n"
    "assert len(h)==3 and h[0]=='TALOS_USEROP_STDIN_V1','bad user-op framing'\n"
    "ab=_rx(int(h[1]));rb=_rx(int(h[2]))\n"
    "ns={'__name__':'__talos_remote_agent__'}\n"
    "exec(compile(ab,'remote_agent.py','exec'),ns)\n"
    "sys.exit(ns['_handle_user_op_json'](sys.argv[1],json.loads(rb.decode('utf-8'))))\n"
)


def get_standalone_source() -> str:
    """Return standalone agent script source from memory or registered builder."""
    if _IN_MEMORY_AGENT_SOURCE is not None:
        return _IN_MEMORY_AGENT_SOURCE
    if _STANDALONE_SOURCE_BUILDER is not None:
        return _STANDALONE_SOURCE_BUILDER()
    raise RuntimeError("remote_agent source unavailable")


# --- Logging, paths, and validators (fail closed) ----------------------------

def log(msg: str) -> None:
    sys.stderr.write("remote-agent: " + msg + "\n")
    sys.stderr.flush()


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


def validate_prefix(prefix: str) -> str:
    if (not isinstance(prefix, str) or not prefix.startswith("/") or prefix == "/"
            or prefix.endswith("/") or "//" in prefix or not SAFE_PATH_RE.match(prefix)):
        raise ValueError(f"invalid prefix {prefix!r}: must be a normalized absolute path")
    parts = prefix.split("/")[1:]
    if not parts or any(seg in ("", ".", "..") for seg in parts):
        raise ValueError(f"invalid prefix {prefix!r}: '.' and '..' components disallowed")
    return prefix


def validate_user(user: str) -> str:
    if not isinstance(user, str) or user == "root" or not USER_RE.match(user):
        raise ValueError(f"invalid robot user {user!r}: must be a non-root POSIX username")
    return user


def validate_ipv4_host(addr: str, field: str = "ip") -> str:
    if not isinstance(addr, str) or not addr:
        raise ValueError(f"invalid {field}: empty")
    parts = addr.split(".")
    if len(parts) != IPV4_OCTET_COUNT:
        raise ValueError(f"invalid {field} {addr!r}: must be dotted IPv4")
    for p in parts:
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > IPV4_MAX_OCTET:
            raise ValueError(f"invalid {field} {addr!r}: bad octet {p!r}")
    ip = ipaddress.IPv4Address(addr)
    first = int(parts[0])
    if (first in (0, IPV4_LOOPBACK_FIRST_OCTET) or first >= IPV4_FIRST_OCTET_MULTICAST
            or addr == "255.255.255.255"):
        raise ValueError(f"invalid {field} {addr!r}: reserved or loopback range disallowed")
    return str(ip)


def validate_netmask(mask: str) -> str:
    if not isinstance(mask, str) or len(mask.split(".")) != IPV4_OCTET_COUNT:
        raise ValueError(f"invalid netmask {mask!r}")
    for p in mask.split("."):
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > IPV4_MAX_OCTET:
            raise ValueError(f"invalid netmask {mask!r}")
    o1, o2, o3, o4 = [int(p) for p in mask.split(".")]
    v = (o1 << 24) | (o2 << 16) | (o3 << 8) | o4
    if v in (0, IPV4_MASK_FULL):
        raise ValueError(f"invalid netmask {mask!r}: trivial mask")
    inv = IPV4_MASK_FULL - v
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


def validate_node_name(name: str) -> str:
    if not isinstance(name, str) or not SAFE_ID_RE.match(name) or ".." in name:
        raise ValueError(f"invalid node name {name!r}")
    return name


def validate_session_id(session_id: str) -> str:
    if not isinstance(session_id, str) or not SAFE_ID_RE.match(session_id) or ".." in session_id:
        raise ValueError(f"invalid session id {session_id!r}")
    return session_id


# --- Subprocess, manifest, HTTP, and symlink-safe directory helpers ----------

def run_cmd(argv: List[str], timeout: float = DEFAULT_CMD_TIMEOUT_S,
            env: Optional[Dict[str, str]] = None,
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
        return subprocess.CompletedProcess(argv, EXIT_CMD_NOT_FOUND, "", f"not found: {argv[0]}")
    except subprocess.TimeoutExpired:
        return subprocess.CompletedProcess(argv, EXIT_CMD_TIMEOUT, "", f"timed out after {timeout}s")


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


def fetch_json(url: str, timeout: float = DEFAULT_HTTP_TIMEOUT_S) -> Tuple[Optional[int], Optional[Any], str]:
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


def _open_dir_nofollow(path: str) -> int:
    flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
    return os.open(path, flags)


def _stat_in_dir_nofollow(dir_fd: int, name: str) -> Optional[os.stat_result]:
    try:
        return os.stat(name, dir_fd=dir_fd, follow_symlinks=False)
    except FileNotFoundError:
        return None


def _ensure_no_symlink_components_under(root_abs: str, target_abs: str,
                                        leaf_mode: int, ancestor_mode: int) -> None:
    if os.path.lexists(root_abs):
        st = os.lstat(root_abs)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
            raise RuntimeError(f"refusing symlink or non-directory path component {root_abs}")
    else:
        os.makedirs(root_abs, mode=0o755, exist_ok=True)
    rel = os.path.relpath(target_abs, root_abs)
    cur = root_abs
    parts = [] if rel == "." else rel.split(os.sep)
    for idx, part in enumerate(parts):
        cur = os.path.join(cur, part)
        if not os.path.lexists(cur):
            os.mkdir(cur, leaf_mode if idx == len(parts) - 1 else ancestor_mode)
        else:
            st = os.lstat(cur)
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                raise RuntimeError(f"refusing symlink or non-directory path component {cur}")
    dir_fd = _open_dir_nofollow(target_abs)
    try:
        os.fchmod(dir_fd, leaf_mode)
    finally:
        os.close(dir_fd)
