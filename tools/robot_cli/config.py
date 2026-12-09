"""Formatting, fail-closed validation, deploy.toml config, and shared CLI helpers.

Strictly Python 3.9+ stdlib syntax.
"""

import difflib
import ipaddress
import json
import os
import re
import subprocess
import sys
from typing import Any, Dict, List, Optional, Tuple


# --- Formatting (minimal ANSI bold/red, plain when non-TTY or NO_COLOR) ------

def _use_color() -> bool:
    return sys.stderr.isatty() and not os.environ.get("NO_COLOR")


def _bold(s: str) -> str:
    return f"\033[1m{s}\033[0m" if _use_color() else s


def _red(s: str) -> str:
    return f"\033[31;1m{s}\033[0m" if _use_color() else s


def _yellow(s: str) -> str:
    return f"\033[33m{s}\033[0m" if _use_color() else s


def say(msg: str) -> None:
    sys.stdout.write(f"robot: {msg}\n")
    sys.stdout.flush()


def warn(msg: str) -> None:
    sys.stderr.write(f"robot: {_yellow('WARN')} {msg}\n")
    sys.stderr.flush()


def fail(msg: str) -> None:
    sys.stderr.write(f"robot: {_red('error:')} {msg}\n")
    sys.stderr.flush()


# --- Strict validation -------------------------------------------------------

SAFE_PATH_RE = re.compile(r"^[A-Za-z0-9._/+-]+$")
USER_RE = re.compile(r"^[a-z_][a-z0-9_.-]*$")
HOST_RE = re.compile(r"^[A-Za-z0-9._:\[\]-]+$")
HOSTNAME_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?$")
TARGET_RE = re.compile(r"^(?:@[A-Za-z0-9_.-]*)?//[A-Za-z0-9_./-]*(?::[A-Za-z0-9_./+-]+)?$")
IFACE_RE = re.compile(r"^[A-Za-z0-9 ._()/-]{1,64}$")

ALLOWED_DEPLOY_TOML = {
    "robot": {"team"},
    "main_processor": {
        "address", "ssh_user", "hostname", "prefix", "interface", "mask",
        "router", "studio_port", "build_host", "disk_cache_max_gb",
    },
    "bundles": {"default", "no_studio"},
}

IPV4_OCTET_COUNT = 4
IPV4_MAX_OCTET = 255
IPV4_LOOPBACK_FIRST_OCTET = 127
IPV4_MULTICAST_FIRST_OCTET = 224
MIN_TEAM_NUMBER = 1
MAX_TEAM_NUMBER = 25599
DEFAULT_STUDIO_PORT = 5800
MAX_TCP_PORT = 65535
DEFAULT_DISK_CACHE_MAX_GB = 20
LOCAL_IP_PROBE_TIMEOUT_S = 5


def validate_prefix(p: str) -> str:
    if (not isinstance(p, str) or not p.startswith("/") or p == "/"
            or p.endswith("/") or "//" in p or not SAFE_PATH_RE.match(p)):
        raise ValueError(f"invalid prefix {p!r}: must be a normalized absolute path of A-Za-z0-9._/+-")
    parts = p.split("/")[1:]
    if not parts or any(seg in ("", ".", "..") for seg in parts):
        raise ValueError(f"invalid prefix {p!r}: '.' and '..' components disallowed")
    return p


def validate_user(u: str) -> str:
    if not isinstance(u, str) or u == "root" or not USER_RE.match(u):
        raise ValueError(f"invalid ssh_user {u!r}: must be a non-root POSIX username")
    return u


def validate_host(raw: str) -> str:
    if not isinstance(raw, str) or not raw or raw.startswith("-"):
        raise ValueError(f"invalid host {raw!r}")
    if raw.count("@") > 1:
        raise ValueError(f"invalid host {raw!r}: multiple '@'")
    h = raw
    if "@" in raw:
        u, h = raw.split("@", 1)
        validate_user(u)
    if not h or h.startswith("-") or not HOST_RE.match(h):
        raise ValueError(f"invalid host {raw!r}")
    return raw


def validate_ipv4_host(addr: str, field: str = "address") -> str:
    parts = addr.split(".")
    if len(parts) != IPV4_OCTET_COUNT:
        raise ValueError(f"invalid {field} {addr!r}: expected dotted IPv4")
    for p in parts:
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > IPV4_MAX_OCTET:
            raise ValueError(f"invalid {field} {addr!r}: bad octet {p!r}")
    first = int(parts[0])
    if (first in (0, IPV4_LOOPBACK_FIRST_OCTET) or first >= IPV4_MULTICAST_FIRST_OCTET
            or addr == "255.255.255.255"):
        raise ValueError(f"invalid {field} {addr!r}: reserved or loopback address")
    return str(ipaddress.IPv4Address(addr))


def is_ipv4_literal(s: str) -> bool:
    try:
        validate_ipv4_host(s)
        return True
    except ValueError:
        return False


def validate_target(t: str) -> str:
    if (not isinstance(t, str) or not TARGET_RE.match(t)
            or t.endswith("//") or t.endswith("/") or t.endswith(":")):
        raise ValueError(f"invalid Bazel bundle target {t!r}: expected //pkg:target")
    return t


def validate_team(team: Any) -> int:
    if isinstance(team, bool) or not isinstance(team, int) or not (MIN_TEAM_NUMBER <= team <= MAX_TEAM_NUMBER):
        raise ValueError(f"invalid team {team!r}: must be an integer in [{MIN_TEAM_NUMBER}, {MAX_TEAM_NUMBER}]")
    return team


# --- Tool path & deploy.toml resolution --------------------------------------

def find_tool_file(name: str) -> str:
    """Locate a sibling tool file under `tools/` (direct checkout or Bazel runfiles)."""
    for tools_dir in (
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
    ):
        direct = os.path.join(tools_dir, name)
        if os.path.isfile(direct):
            return direct
    try:
        from python.runfiles import runfiles  # type: ignore[import-not-found]
        rf = runfiles.Create()
        for repo in ("_main", "talos"):
            p = rf.Rlocation(f"{repo}/tools/{name}")
            if p and os.path.isfile(p):
                return p
    except Exception:
        pass
    here = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    raise FileNotFoundError(f"could not locate talOS tool '{name}' beside {here}")


def _strip_toml_comment(raw: str) -> str:
    in_str = False
    esc = False
    for idx, ch in enumerate(raw):
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
        else:
            if ch == '"':
                in_str = True
            elif ch == "#":
                return raw[:idx]
    return raw


def parse_deploy_toml(text: str) -> Dict[str, Any]:
    """Single deterministic strict TOML subset parser used across all Python 3.9+ versions."""
    root: Dict[str, Any] = {}
    cur: Optional[Dict[str, Any]] = None
    seen_sections: set = set()
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = _strip_toml_comment(raw).strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            sec = line[1:-1].strip()
            if not sec or sec in seen_sections:
                raise ValueError(f"deploy.toml:{lineno}: invalid or duplicate section [{sec}]")
            seen_sections.add(sec)
            cur = {}
            root[sec] = cur
            continue
        k, sep, v = line.partition("=")
        if not sep:
            raise ValueError(f"deploy.toml:{lineno}: invalid line {raw!r}")
        if cur is None:
            raise ValueError(f"deploy.toml:{lineno}: key {k.strip()!r} must be inside a [section]")
        k = k.strip()
        if not re.match(r"^[A-Za-z0-9_-]+$", k) or k in cur:
            raise ValueError(f"deploy.toml:{lineno}: invalid or duplicate key {k!r}")
        vs = v.strip()
        if vs in ("true", "false"):
            val: Any = (vs == "true")
        elif re.match(r"^-?\d+$", vs):
            val = int(vs)
        elif vs.startswith('"') and vs.endswith('"'):
            val = json.loads(vs)
        else:
            raise ValueError(f"deploy.toml:{lineno}: unsupported literal {vs!r}")
        cur[k] = val
    return root


def load_deploy_toml(repo_dir: str) -> Tuple[Dict[str, Any], str]:
    path = os.path.join(repo_dir, "deploy.toml")
    if not os.path.isfile(path):
        return {}, path
    with open(path, encoding="utf-8") as f:
        text = f.read()
    data = parse_deploy_toml(text)
    for sec, keys in data.items():
        if sec not in ALLOWED_DEPLOY_TOML:
            raise ValueError(f"{path}: unknown section [{sec}]")
        if not isinstance(keys, dict):
            raise ValueError(f"{path}: [{sec}] must be a table")
        unknown = set(keys.keys()) - ALLOWED_DEPLOY_TOML[sec]
        if unknown:
            raise ValueError(f"{path}: unknown key(s) in [{sec}]: {', '.join(sorted(unknown))}")
    return data, path


def resolve_config(repo_dir: str, host_override: Optional[str] = None,
                   target_override: Optional[str] = None,
                   no_studio: bool = False) -> Dict[str, Any]:
    raw, toml_path = load_deploy_toml(repo_dir)
    r_sec = raw.get("robot", {})
    m_sec = raw.get("main_processor", {})
    b_sec = raw.get("bundles", {})

    team = validate_team(r_sec["team"]) if "team" in r_sec else None
    configured_addr = str(m_sec.get("address") or "")
    address = host_override or configured_addr
    ssh_user = str(m_sec.get("ssh_user") or "")
    if ssh_user:
        validate_user(ssh_user)
    hostname = str(m_sec.get("hostname") or "")
    if hostname and not HOSTNAME_RE.match(hostname):
        raise ValueError(f"{toml_path}: invalid main_processor.hostname {hostname!r}")
    prefix = validate_prefix(str(m_sec.get("prefix") or "/opt/talos"))
    iface = str(m_sec.get("interface") or "Ethernet")
    if not IFACE_RE.match(iface) or iface.startswith("-"):
        raise ValueError(f"{toml_path}: invalid main_processor.interface {iface!r}")

    # No silent talOS IP defaults: static_ip and router come only from deploy.toml.
    static_ip = configured_addr if (configured_addr and is_ipv4_literal(configured_addr)) else ""
    mask = str(m_sec.get("mask") or "255.255.255.0")
    router = str(m_sec.get("router") or "")
    if router:
        validate_ipv4_host(router, "router")
    studio_port = int(m_sec.get("studio_port", DEFAULT_STUDIO_PORT))
    if not (0 <= studio_port <= MAX_TCP_PORT):
        raise ValueError(f"{toml_path}: invalid main_processor.studio_port {studio_port}")
    build_host = bool(m_sec.get("build_host", False))
    disk_cache_max_gb = int(m_sec.get("disk_cache_max_gb", DEFAULT_DISK_CACHE_MAX_GB))

    bundle = target_override or ""
    if not bundle:
        bundle = str(b_sec.get("no_studio") or "") if no_studio else str(b_sec.get("default") or "")
    if bundle:
        validate_target(bundle)

    return {
        "toml_path": toml_path,
        "raw": raw,
        "team": team,
        "address": address,
        "static_ip": static_ip,
        "mask": mask,
        "router": router,
        "ssh_user": ssh_user,
        "hostname": hostname,
        "prefix": prefix,
        "interface": iface,
        "studio_port": studio_port,
        "build_host": build_host,
        "disk_cache_max_gb": disk_cache_max_gb,
        "bundle": bundle,
        "no_studio_bundle": str(b_sec.get("no_studio") or ""),
        "updated_toml": False,
    }


def _format_toml_value(val: Any) -> str:
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, int):
        return str(val)
    return json.dumps(str(val))


def _insert_toml_key(old_text: str, section: str, key: str, val: Any) -> str:
    """Insert or update a single key in deploy.toml while preserving all comments and order."""
    assign_line = f"{key} = {_format_toml_value(val)}"
    if not old_text.strip():
        return f"[{section}]\n{assign_line}\n"

    lines = old_text.splitlines()
    sec_start = -1
    sec_end = len(lines)
    for idx, raw in enumerate(lines):
        stripped = _strip_toml_comment(raw).strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            name = stripped[1:-1].strip()
            if name == section:
                sec_start = idx
                continue
            if sec_start >= 0:
                sec_end = idx
                break

    if sec_start < 0:
        out = old_text.rstrip("\n")
        return f"{out}\n\n[{section}]\n{assign_line}\n"

    # Replace existing live key in this section if present.
    for idx in range(sec_start + 1, sec_end):
        stripped = _strip_toml_comment(lines[idx]).strip()
        if "=" in stripped and stripped.split("=", 1)[0].strip() == key:
            lines[idx] = assign_line
            return "\n".join(lines) + "\n"

    # Otherwise insert right after the [section] header (preserving comments below it).
    lines.insert(sec_start + 1, assign_line)
    return "\n".join(lines) + "\n"


def require_fact(cfg: Dict[str, Any], section: str, key: str, prompt_label: str,
                 override_hint: str, parse_fn: Any = str) -> Any:
    """Ask once in a TTY for a missing fact and offer to save a minimal diff to deploy.toml."""
    if not sys.stdin.isatty():
        raise ValueError(
            f"missing {section}.{key} in {cfg['toml_path']} (set it in deploy.toml or pass {override_hint})"
        )
    raw_in = input(f"{prompt_label}: ").strip()
    if not raw_in:
        raise ValueError(f"missing {section}.{key}")
    val = parse_fn(raw_in)

    old_text = ""
    if os.path.isfile(cfg["toml_path"]):
        with open(cfg["toml_path"], encoding="utf-8") as f:
            old_text = f.read()
    new_text = _insert_toml_key(old_text, section, key, val)
    diff = "".join(difflib.unified_diff(
        old_text.splitlines(keepends=True),
        new_text.splitlines(keepends=True),
        fromfile="deploy.toml (before)",
        tofile="deploy.toml (after)",
    ))
    sys.stdout.write("\n" + diff + "\n")
    ans = input(f"Write {section}.{key} to {cfg['toml_path']}? (never auto-committed) [y/N]: ").strip().lower()
    if ans in ("y", "yes"):
        with open(cfg["toml_path"], "w", encoding="utf-8") as f:
            f.write(new_text)
        cfg["raw"].setdefault(section, {})[key] = val
        cfg["updated_toml"] = True
        say(f"updated {cfg['toml_path']} (uncommitted)")
    return val


def confirm_action(prompt: str) -> bool:
    if not sys.stdin.isatty():
        return False
    ans = input(f"{prompt} [y/N]: ").strip().lower()
    return ans in ("y", "yes")


# --- Shared CLI helpers (addressing, probe display, gate, subnet check) ------

def _split_user_host(addr: str, default_user: str = "") -> Tuple[str, str]:
    if "@" in addr:
        user, host = addr.split("@", 1)
        return user, host
    return default_user, addr


def _ssh_target(cfg: Dict[str, Any]) -> str:
    addr = cfg["address"]
    if "@" in addr:
        return validate_host(addr)
    if cfg["ssh_user"]:
        return validate_host(f"{cfg['ssh_user']}@{addr}")
    return validate_host(addr)


def _print_probe_items(items: List[Dict[str, Any]]) -> None:
    for r in items:
        st = r.get("status", "info")
        tag = {"ok": "ok       ", "warn": _yellow("WARN     "), "fail": _red("FAIL     "),
               "unmanaged": "unmanaged", "info": "info     "}.get(st, st)
        exp = f" (want: {r['expected']})" if st in ("fail", "warn") and r.get("expected") else ""
        say(f"  {tag}  {r['id']}: {r.get('actual', '')}{exp}")
        if st in ("fail", "warn") and r.get("fix"):
            say(f"             fix: {r['fix']}")


def _handle_gate_verdict(gate: Dict[str, Any], force: bool, allow_unknown: bool, purpose: str) -> bool:
    """Return True if allowed to proceed; may prompt once for UNKNOWN_ENABLED in a TTY."""
    cls = gate["classification"]
    code = gate["code"]
    detail = gate.get("detail", "")
    if cls == "CONFIRMED_SAFE":
        say(f"safety gate: {code}{f' ({detail})' if detail else ''}")
        return True
    if cls == "UNKNOWN_ENABLED":
        warn(f"enabled state unknown ({code}{f': {detail}' if detail else ''}) before {purpose}")
        if allow_unknown or force:
            return True
        if confirm_action(f"Cannot confirm robot is disabled ({code}). Proceed with {purpose}?"):
            return True
        fail(f"refused {purpose}: enabled state unknown ({code}); pass --allow-unknown-enabled to confirm")
        return False
    # REFUSED (ENABLED / STALE / BRIDGE_NO_TELEMETRY / UNREACHABLE / UNKNOWN)
    if force:
        warn(f"bypassing safety refusal ({code}{f': {detail}' if detail else ''}) because --force was passed")
        return True
    fail(f"REFUSED {purpose}: {code}{f' ({detail})' if detail else ''}; disable the robot and run the same command again (or pass --force)")
    return False


def _local_ipv4_addresses() -> List[str]:
    ips: List[str] = []
    for cmd in (["ip", "-o", "-4", "addr", "show"], ["ifconfig"]):
        try:
            p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                               timeout=LOCAL_IP_PROBE_TIMEOUT_S)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue
        if p.returncode != 0:
            continue
        for m in re.finditer(r"\binet\s+(\d+\.\d+\.\d+\.\d+)", p.stdout):
            ip = m.group(1)
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
        if ips:
            break
    return ips


def _check_local_subnet_reachable(target_ip: str, mask: str) -> None:
    """Refuse --network before mutating the host if this laptop has no IP in target_ip/mask."""
    if os.environ.get("TALOS_SKIP_SUBNET_CHECK") == "1":
        return
    net = ipaddress.IPv4Network(f"{target_ip}/{mask}", strict=False)
    local_ips = _local_ipv4_addresses()
    if not local_ips:
        return
    for lip in local_ips:
        try:
            if ipaddress.IPv4Address(lip) in net:
                return
        except ValueError:
            continue
    raise ValueError(
        f"refusing --network: this workstation has no IPv4 address in {net} "
        f"(local addresses: {', '.join(local_ips)}); connect to the robot subnet first "
        "or omit --network while on a shop LAN"
    )
