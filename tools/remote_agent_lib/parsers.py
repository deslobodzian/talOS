"""Pure parsers for macOS and host command outputs (captured M4 fixtures).

Strictly Python 3.9 stdlib syntax.
"""

import re
from typing import Any, Dict, Optional, Tuple

KIB_PER_GIB = 1048576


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
    """Parse top-level `key = value` fields from `launchctl print` output.

    Ignores nested `{ ... }` blocks (such as macOS 26.5's
    `resource coalition = { state = active }`) so inner keys never overwrite
    the service's top-level `state = running` or `pid`.
    """
    out: Dict[str, str] = {}
    depth = 0
    has_outer_block = False
    for line in text.splitlines():
        s = line.strip()
        if not s:
            continue
        if s in ("}", "};"):
            depth = max(0, depth - 1)
            continue
        if " = " in s:
            k, v = s.split(" = ", 1)
            k, v = k.strip(), v.strip()
            if v.endswith("{"):
                if depth == 0 and not has_outer_block and not out:
                    has_outer_block = True
                depth += 1
                continue
            if v.startswith("{") and v.endswith("}"):
                continue
            top_depth = 1 if has_outer_block else 0
            if depth == top_depth:
                out[k] = v
        elif s.endswith("{"):
            if depth == 0 and not has_outer_block and not out:
                has_outer_block = True
            depth += 1
    return out


def parse_df_free_gib(text: str) -> Optional[int]:
    lines = text.splitlines()
    if len(lines) < 2:
        return None
    parts = lines[1].split()
    if len(parts) >= 4 and parts[3].isdigit():
        return int(parts[3]) // KIB_PER_GIB
    return None


def parse_macos_version(ver: str) -> Optional[Tuple[int, int]]:
    parts = ver.strip().split(".")
    if not parts or not parts[0].isdigit():
        return None
    major = int(parts[0])
    minor = int(parts[1]) if len(parts) >= 2 and parts[1].isdigit() else 0
    return (major, minor)
