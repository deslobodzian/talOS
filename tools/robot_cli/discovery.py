"""Auto-discovery for WPILib SystemCore and companion hosts (REQ-OPS-56).

Provides ordered discovery candidate lists and bounded-timeout TCP/SSH
reachability probing. Uses parallel daemon threads for default network probes
so slow macOS Bonjour `.local` NXDOMAIN lookups never stall past
`DISCOVERY_PROBE_TIMEOUT_S`, while preserving deterministic sequential probing
when a custom `probe_fn` is injected in unit tests.

Strictly Python 3.9+ stdlib syntax.
"""

import socket
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from . import config

SSH_PORT = 22
DISCOVERY_PROBE_TIMEOUT_S = 0.75
SYSTEMCORE_MDNS_HOST = "robot.local"
SYSTEMCORE_USB_MAC_IP = "172.27.0.1"
SYSTEMCORE_USB_WIN_IP = "172.26.0.1"
SYSTEMCORE_FRC_LAST_OCTET = 2

AUTO_ADDRESS_SENTINEL = "auto"
MDNS_SUFFIX = ".local"
COMPANION_FRC_LAST_OCTET = 11
COMPANION_DEFAULT_MDNS_HOSTS: Tuple[str, ...] = (
    "vision-mini.local",
    "companion.local",
)


def _team_ipv4(team: Optional[int], last_octet: int) -> Optional[str]:
    if (
        isinstance(team, int)
        and not isinstance(team, bool)
        and config.MIN_TEAM_NUMBER <= team <= config.MAX_TEAM_NUMBER
    ):
        return f"10.{team // 100}.{team % 100}.{last_octet}"
    return None


def _append_unique_ci(cands: List[str], seen_lower: set, host: str) -> None:
    cleaned = host.strip()
    if not cleaned:
        return
    key = cleaned.lower()
    if key not in seen_lower:
        seen_lower.add(key)
        cands.append(cleaned)


def _split_optional_user(addr: str) -> Tuple[str, str]:
    if "@" in addr:
        user, host = addr.split("@", 1)
        return user.strip(), host.strip()
    return "", addr.strip()


def _is_mdns_hostname(host: str) -> bool:
    lower = host.strip().lower()
    return lower.endswith(MDNS_SUFFIX) and len(lower) > len(MDNS_SUFFIX)


def _is_companion_auto_host(host: str) -> bool:
    lower = host.strip().lower()
    return not lower or lower == AUTO_ADDRESS_SENTINEL or _is_mdns_hostname(lower)


def systemcore_discovery_candidates(team: Optional[int]) -> List[str]:
    """Ordered WPILib SystemCore auto-discovery targets (mDNS, 10.TE.AM.2, USB-C)."""
    cands: List[str] = []
    seen: set = set()
    _append_unique_ci(cands, seen, SYSTEMCORE_MDNS_HOST)
    team_ip = _team_ipv4(team, SYSTEMCORE_FRC_LAST_OCTET)
    if team_ip:
        _append_unique_ci(cands, seen, team_ip)
    for ip in (SYSTEMCORE_USB_MAC_IP, SYSTEMCORE_USB_WIN_IP):
        _append_unique_ci(cands, seen, ip)
    return cands


def companion_discovery_candidates(
    team: Optional[int],
    hostname: str = "",
    configured_address: str = "",
) -> List[str]:
    """Ordered companion auto-discovery targets (explicit mDNS, 10.TE.AM.11, default mDNS)."""
    cands: List[str] = []
    seen: set = set()
    _, cfg_host = _split_optional_user(configured_address or "")
    if _is_mdns_hostname(cfg_host):
        _append_unique_ci(cands, seen, cfg_host)

    clean_hn = (hostname or "").strip()
    if clean_hn:
        if clean_hn.lower().endswith(MDNS_SUFFIX):
            mdns_hn = clean_hn
        else:
            mdns_hn = f"{clean_hn}{MDNS_SUFFIX}"
        _append_unique_ci(cands, seen, mdns_hn)

    team_ip = _team_ipv4(team, COMPANION_FRC_LAST_OCTET)
    if team_ip:
        _append_unique_ci(cands, seen, team_ip)

    for default_mdns in COMPANION_DEFAULT_MDNS_HOSTS:
        _append_unique_ci(cands, seen, default_mdns)
    return cands


def _tcp_ssh_reachable_sync(host: str, timeout_s: float) -> bool:
    try:
        with socket.create_connection((host, SSH_PORT), timeout=timeout_s):
            return True
    except OSError:
        return False


def _tcp_ssh_reachable(host: str, timeout_s: float = DISCOVERY_PROBE_TIMEOUT_S) -> bool:
    """Bounded TCP port-22 reachability probe (guards against slow mDNS getaddrinfo)."""
    result = [False]

    def _worker() -> None:
        result[0] = _tcp_ssh_reachable_sync(host, timeout_s)

    thread = threading.Thread(target=_worker, daemon=True)
    thread.start()
    thread.join(timeout=timeout_s)
    return result[0]


def _probe_candidates(
    cands: Sequence[str],
    probe_fn: Callable[[str, float], bool],
    timeout_s: float = DISCOVERY_PROBE_TIMEOUT_S,
) -> Optional[str]:
    if not cands:
        return None
    if probe_fn is not _tcp_ssh_reachable:
        for cand in cands:
            if probe_fn(cand, timeout_s):
                return cand
        return None

    # Probe all candidates concurrently with a shared deadline so unreachable
    # mDNS names never add serial latency, while strictly honoring candidate
    # priority order.
    n = len(cands)
    done = [False] * n
    reachable = [False] * n
    cond = threading.Condition()

    def _worker(idx: int, host: str) -> None:
        ok = _tcp_ssh_reachable_sync(host, timeout_s)
        with cond:
            reachable[idx] = ok
            done[idx] = True
            cond.notify_all()

    for idx, cand in enumerate(cands):
        threading.Thread(target=_worker, args=(idx, cand), daemon=True).start()

    deadline = time.monotonic() + timeout_s
    with cond:
        while True:
            # Return as soon as every higher-priority candidate before a hit
            # has finished failing.
            for idx in range(n):
                if reachable[idx]:
                    return cands[idx]
                if not done[idx]:
                    break
            if all(done):
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            cond.wait(timeout=remaining)
        for idx in range(n):
            if reachable[idx]:
                return cands[idx]
    return None


def resolve_systemcore_address(
    configured_address: str,
    host_override: Optional[str],
    team: Optional[int],
    dry_run: bool,
    probe_fn: Callable[[str, float], bool] = _tcp_ssh_reachable,
) -> Tuple[str, Optional[str]]:
    """Resolve `robot.local` / unset address via mDNS with 10.TE.AM.2 and USB-C fallback."""
    addr = (configured_address or "").strip()
    user, host_part = _split_optional_user(addr)
    if host_override or (
        host_part
        and host_part.lower() not in (SYSTEMCORE_MDNS_HOST, AUTO_ADDRESS_SENTINEL)
    ):
        return addr, None
    cands = systemcore_discovery_candidates(team)
    prefix = f"{user}@" if user else ""
    if dry_run:
        return f"{prefix}{SYSTEMCORE_MDNS_HOST}", f"auto-discover order: {', '.join(cands)}"
    found = _probe_candidates(cands, probe_fn)
    if found is not None:
        note = (
            None
            if found == SYSTEMCORE_MDNS_HOST
            else f"{SYSTEMCORE_MDNS_HOST} unreachable; discovered SystemCore at {found}"
        )
        return f"{prefix}{found}", note
    raise RuntimeError(
        f"could not auto-discover SystemCore over SSH (tried {', '.join(cands)}); "
        "pass an explicit host or check network/USB-C connection"
    )


def resolve_companion_address(
    configured_address: str,
    host_override: Optional[str],
    team: Optional[int],
    hostname: str = "",
    dry_run: bool = False,
    probe_fn: Callable[[str, float], bool] = _tcp_ssh_reachable,
) -> Tuple[str, Optional[str]]:
    """Resolve `auto`, unset, or `.local` companion address via FRC IP and mDNS."""
    addr = (configured_address or "").strip()
    user, host_part = _split_optional_user(addr)
    if host_override or not _is_companion_auto_host(host_part):
        return addr, None
    cands = companion_discovery_candidates(
        team, hostname=hostname, configured_address=host_part
    )
    prefix = f"{user}@" if user else ""
    if dry_run:
        return f"{prefix}{cands[0]}", f"auto-discover order: {', '.join(cands)}"
    found = _probe_candidates(cands, probe_fn)
    if found is not None:
        if host_part and host_part.lower() != AUTO_ADDRESS_SENTINEL:
            note = (
                None
                if found.lower() == host_part.lower()
                else f"{host_part} unreachable; discovered companion at {found}"
            )
        else:
            note = f"discovered companion at {found}"
        return f"{prefix}{found}", note
    raise RuntimeError(
        f"could not auto-discover companion over SSH (tried {', '.join(cands)}); "
        "pass an explicit host (`--companion <host>`) or check network connection"
    )


def resolve_host_address(
    cfg: Dict[str, Any],
    host_override: Optional[str],
    dry_run: bool,
    is_systemcore: bool = False,
    probe_fn: Callable[[str, float], bool] = _tcp_ssh_reachable,
) -> Tuple[str, Optional[str]]:
    """Resolve auto-discoverable addresses for SystemCore or companion hosts."""
    if is_systemcore:
        return resolve_systemcore_address(
            cfg.get("address", ""),
            host_override,
            cfg.get("team"),
            dry_run,
            probe_fn=probe_fn,
        )
    if cfg.get("role") == "companion":
        return resolve_companion_address(
            cfg.get("address", ""),
            host_override,
            cfg.get("team"),
            hostname=cfg.get("hostname", ""),
            dry_run=dry_run,
            probe_fn=probe_fn,
        )
    return (cfg.get("address") or "").strip(), None
