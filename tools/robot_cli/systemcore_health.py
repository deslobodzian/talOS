"""Read-only SystemCore CAN bus, Phoenix Pro, and hardware log health probing.

Zero third-party dependencies (Python 3.9+ stdlib only, REQ-OPS-56).
"""

import json
import re
import subprocess
from typing import Any, Dict, List, Optional, Tuple

HEALTH_PROBE_TIMEOUT_S = 4.0
HEALTH_LOG_TAIL_BYTES = 65536
HEALTH_SAMPLE_ERRORS_MAX = 2
HEALTH_UNLICENSED_PREVIEW_MAX = 4
SYSTEMCORE_FD_CAN_BUS = "can_s2"
# SetSystemcoreCANSpeed() transitioning can_s2 from CAN 2.0 -> CAN FD on cold
# boot can increment the cumulative since-boot bus-error/frame-drop counter by
# 1-2 frames even while live berr-counter is 0/0 and state is ERROR-ACTIVE.
CAN_FD_SWITCH_TRANSIENT_ERR_MAX = 2
HZ_PER_MHZ = 1_000_000.0
HZ_PER_KHZ = 1_000.0

_CAN_NATIVE_PORT_RE = re.compile(r"^can_s\d+$")

# Single-shot, read-only SystemCore health collector run over SSH after deploy
# or during `./robot status`. Uses `http.client` (no proxies, avoids colliding
# with urllib test matchers) and fails open per section so an absent diagnostic
# service never aborts deploy.
SYSTEMCORE_HEALTH_PROBE_SCRIPT = (
    "import http.client, json, os, re, subprocess, sys\n"
    "prefix = sys.argv[1] if len(sys.argv) > 1 else '/opt/talos'\n"
    "session_id = sys.argv[2] if len(sys.argv) > 2 else ''\n"
    "out = {'can': [], 'configured_buses': [], 'can_s2_fd_expected': False, 'phoenix': None, 'hardware_log': None}\n"
    "try:\n"
    "    p = subprocess.run(['ip', '-s', '-details', 'link', 'show', 'type', 'can'],\n"
    "                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=1.5)\n"
    "    if p.returncode == 0 and p.stdout:\n"
    "        blocks = re.split(r'(?=^\\d+:\\s+)', p.stdout, flags=re.M)\n"
    "        for blk in blocks:\n"
    "            m_if = re.match(r'^\\d+:\\s+([^:@]+):\\s+<([^>]*)>.*\\bstate\\s+(\\S+)', blk)\n"
    "            if not m_if:\n"
    "                continue\n"
    "            iface, flags, oper = m_if.group(1).strip(), m_if.group(2), m_if.group(3)\n"
    "            if 'UP' not in flags.split(',') and oper != 'UP':\n"
    "                continue\n"
    "            m_st = re.search(r'\\bcan\\s+(?:<([^>]*)>\\s+)?state\\s+(\\S+)', blk)\n"
    "            can_flags = (m_st.group(1) or '') if m_st else ''\n"
    "            can_state = m_st.group(2) if m_st else oper\n"
    "            m_br = re.search(r'\\bbitrate\\s+(\\d+)', blk)\n"
    "            m_dbr = re.search(r'\\bdbitrate\\s+(\\d+)', blk)\n"
    "            errs = 0\n"
    "            rx_pkts = 0\n"
    "            tx_pkts = 0\n"
    "            m_rx = re.search(r'RX:\\s+bytes\\s+packets\\s+errors\\s+dropped[^\\n]*\\n\\s*\\d+\\s+(\\d+)\\s+(\\d+)\\s+(\\d+)', blk)\n"
    "            if m_rx:\n"
    "                rx_pkts = int(m_rx.group(1))\n"
    "                errs += int(m_rx.group(2)) + int(m_rx.group(3))\n"
    "            m_tx = re.search(r'TX:\\s+bytes\\s+packets\\s+errors\\s+dropped[^\\n]*\\n\\s*\\d+\\s+(\\d+)\\s+(\\d+)\\s+(\\d+)', blk)\n"
    "            if m_tx:\n"
    "                tx_pkts = int(m_tx.group(1))\n"
    "                errs += int(m_tx.group(2)) + int(m_tx.group(3))\n"
    "            m_be = re.search(r're-started\\s+bus-errors[^\\n]*\\n\\s*\\d+\\s+(\\d+)', blk)\n"
    "            if m_be:\n"
    "                errs += int(m_be.group(1))\n"
    "            m_bc = re.search(r'\\bberr-counter\\s+tx\\s+(\\d+)\\s+rx\\s+(\\d+)', blk)\n"
    "            tx_err = int(m_bc.group(1)) if m_bc else None\n"
    "            rx_err = int(m_bc.group(2)) if m_bc else None\n"
    "            out['can'].append({\n"
    "                'name': iface,\n"
    "                'fd': 'FD' in can_flags.split(','),\n"
    "                'state': can_state,\n"
    "                'bitrate': int(m_br.group(1)) if m_br else 0,\n"
    "                'dbitrate': int(m_dbr.group(1)) if m_dbr else 0,\n"
    "                'errors': errs,\n"
    "                'rx_packets': rx_pkts,\n"
    "                'tx_packets': tx_pkts,\n"
    "                'tx_err': tx_err,\n"
    "                'rx_err': rx_err,\n"
    "            })\n"
    "except Exception:\n"
    "    pass\n"
    "try:\n"
    "    def _strip_toml_comment(ln):\n"
    "        in_s = False\n"
    "        in_d = False\n"
    "        esc = False\n"
    "        for i, ch in enumerate(ln):\n"
    "            if esc:\n"
    "                esc = False\n"
    "            elif in_d:\n"
    "                if ch == '\\\\':\n"
    "                    esc = True\n"
    "                elif ch == '\"':\n"
    "                    in_d = False\n"
    "            elif in_s:\n"
    "                if ch == \"'\":\n"
    "                    in_s = False\n"
    "            elif ch == '\"':\n"
    "                in_d = True\n"
    "            elif ch == \"'\":\n"
    "                in_s = True\n"
    "            elif ch == '#':\n"
    "                return ln[:i]\n"
    "        return ln\n"
    "    cur_dir = os.path.join(prefix, 'current')\n"
    "    toml_paths = []\n"
    "    if os.path.isdir(cur_dir):\n"
    "        for fn in sorted(os.listdir(cur_dir)):\n"
    "            if fn.endswith('.toml') and fn != 'bundle_manifest.toml':\n"
    "                p_top = os.path.join(cur_dir, fn)\n"
    "                if os.path.isfile(p_top):\n"
    "                    toml_paths.append(p_top)\n"
    "        cfg_dir = os.path.join(cur_dir, 'config')\n"
    "        if os.path.isdir(cfg_dir):\n"
    "            for root, dirs, files in os.walk(cfg_dir):\n"
    "                dirs.sort()\n"
    "                for fn in sorted(files):\n"
    "                    if fn.endswith('.toml'):\n"
    "                        toml_paths.append(os.path.join(root, fn))\n"
    "    buses = set()\n"
    "    can_s2_fd = False\n"
    "    bus_re = re.compile(r'(?:^|[{,])\\s*bus\\s*=\\s*(?:\"([^\"]*)\"|\\'([^\\']*)\\')')\n"
    "    fd_re = re.compile(r'(?:^|[{,])\\s*systemcore_can_s2_fd\\s*=\\s*true(?:\\s*(?:[,}]|$))')\n"
    "    for tp in toml_paths:\n"
    "        try:\n"
    "            with open(tp, 'r', encoding='utf-8', errors='replace') as fh:\n"
    "                for raw_ln in fh:\n"
    "                    code = _strip_toml_comment(raw_ln)\n"
    "                    if not code.strip():\n"
    "                        continue\n"
    "                    for m_bus in bus_re.finditer(code):\n"
    "                        b = (m_bus.group(1) if m_bus.group(1) is not None else m_bus.group(2)).strip()\n"
    "                        if b in ('', 'rio'):\n"
    "                            b = 'can_s2'\n"
    "                        buses.add(b)\n"
    "                    if fd_re.search(code):\n"
    "                        can_s2_fd = True\n"
    "        except Exception:\n"
    "            continue\n"
    "    out['configured_buses'] = sorted(buses)\n"
    "    out['can_s2_fd_expected'] = can_s2_fd\n"
    "except Exception:\n"
    "    pass\n"
    "try:\n"
    "    conn = http.client.HTTPConnection('127.0.0.1', 1250, timeout=1.5)\n"
    "    conn.request('GET', '/?action=getdevices')\n"
    "    resp = conn.getresponse()\n"
    "    body = resp.read()\n"
    "    conn.close()\n"
    "    if resp.status == 200:\n"
    "        devs = json.loads(body.decode('utf-8', 'replace')).get('DeviceArray') or []\n"
    "        pro = sum(1 for d in devs if d.get('IsPROLicensed'))\n"
    "        fd = sum(1 for d in devs if d.get('IsCANFD'))\n"
    "        unlic = [\n"
    "            str(d.get('Name') or f\"{d.get('Model', 'dev')}#{d.get('ID', '?')}\")\n"
    "            for d in devs if not d.get('IsPROLicensed')\n"
    "        ]\n"
    "        out['phoenix'] = {'total': len(devs), 'pro': pro, 'fd': fd, 'unlicensed': unlic}\n"
    "except Exception:\n"
    "    pass\n"
    "if session_id:\n"
    "    log_path = os.path.join(prefix, 'logs', session_id, 'hardware_node.log')\n"
    "    if os.path.isfile(log_path):\n"
    "        try:\n"
    "            with open(log_path, 'rb') as fh:\n"
    "                fh.seek(0, os.SEEK_END)\n"
    "                size = fh.tell()\n"
    "                fh.seek(max(0, size - 65536))\n"
    "                text = fh.read().decode('utf-8', 'replace')\n"
    "            err_re = re.compile(r'\\b(error|failed|unlicensed|UsingProFeatureOnUnlicensedDevice|fatal)\\b', re.I)\n"
    "            errs = [ln.strip() for ln in text.splitlines() if ln.strip() and err_re.search(ln)]\n"
    "            out['hardware_log'] = {'error_count': len(errs), 'samples': errs[:2]}\n"
    "        except Exception:\n"
    "            pass\n"
    "sys.stdout.write(json.dumps(out, separators=(',', ':')) + '\\n')\n"
)


def format_bitrate(bps: int) -> str:
    """Format CAN bitrates concisely (`1M`, `10M`, `500k`)."""
    if bps <= 0:
        return "?"
    if bps >= HZ_PER_MHZ:
        val = bps / HZ_PER_MHZ
        return f"{int(val)}M" if val.is_integer() else f"{val:.1f}M"
    if bps >= HZ_PER_KHZ:
        val = bps / HZ_PER_KHZ
        return f"{int(val)}k" if val.is_integer() else f"{val:.1f}k"
    return f"{bps}"


def parse_systemcore_health(raw_stdout: str) -> Optional[Dict[str, Any]]:
    """Parse JSON emitted by `SYSTEMCORE_HEALTH_PROBE_SCRIPT`; None on empty/invalid data."""
    text = (raw_stdout or "").strip()
    if not text:
        return None
    try:
        data = json.loads(text)
    except ValueError:
        return None
    return data if isinstance(data, dict) else None


def _optional_int(value: Any) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    return int(value)


def _normalize_can_entry(entry: Dict[str, Any]) -> Dict[str, Any]:
    return {
        "name": str(entry.get("name") or "can"),
        "fd": bool(entry.get("fd")),
        "state": str(entry.get("state") or "UNKNOWN"),
        "bitrate": int(entry.get("bitrate") or 0),
        "dbitrate": int(entry.get("dbitrate") or 0),
        "errors": int(entry.get("errors") or 0),
        "rx_packets": _optional_int(entry.get("rx_packets")),
        "tx_packets": _optional_int(entry.get("tx_packets")),
        "tx_err": _optional_int(entry.get("tx_err")),
        "rx_err": _optional_int(entry.get("rx_err")),
    }


def _is_can_entry_healthy(entry: Dict[str, Any], *, need_fd: bool) -> bool:
    state = entry["state"]
    is_fd = entry["fd"]
    errs = entry["errors"]
    tx_err = entry["tx_err"]
    rx_err = entry["rx_err"]
    rx_packets = entry["rx_packets"]

    live_berr_active = (
        (tx_err is not None and tx_err > 0) or (rx_err is not None and rx_err > 0)
    )
    if state != "ERROR-ACTIVE" or live_berr_active or (need_fd and not is_fd):
        return False
    if errs <= 0:
        return True

    live_berr_zero = (tx_err == 0 and rx_err == 0)
    has_live_rx = (rx_packets is not None and rx_packets > 0)
    return (
        is_fd
        and (live_berr_zero or has_live_rx)
        and errs <= CAN_FD_SWITCH_TRANSIENT_ERR_MAX
    )


def _format_can_entry(entry: Dict[str, Any]) -> str:
    name = entry["name"]
    is_fd = entry["fd"]
    br = entry["bitrate"]
    dbr = entry["dbitrate"]
    state = entry["state"]
    errs = entry["errors"]
    tx_err = entry["tx_err"]
    rx_err = entry["rx_err"]
    speed = (
        f"CAN FD {format_bitrate(br)}/{format_bitrate(dbr)}"
        if is_fd and dbr > 0
        else (f"CAN 2.0 {format_bitrate(br)}" if br > 0 else "CAN")
    )
    detail = f"{speed}, {state}, {errs} err"
    if (tx_err is not None and tx_err > 0) or (rx_err is not None and rx_err > 0):
        detail += f", berr {tx_err or 0}/{rx_err or 0}"
    return f"{name} ({detail})"


def _format_can_health_row(health: Dict[str, Any]) -> Optional[Tuple[str, str, str]]:
    can_list = health.get("can")
    if not isinstance(can_list, list) or not can_list:
        return None
    entries = [_normalize_can_entry(e) for e in can_list if isinstance(e, dict)]
    if not entries:
        return None

    raw_configured = health.get("configured_buses")
    configured_set = (
        {str(b).strip() for b in raw_configured if isinstance(b, str) and b.strip()}
        if isinstance(raw_configured, list)
        else set()
    )
    raw_fd_expected = health.get("can_s2_fd_expected")
    can_s2_fd_expected: Optional[bool] = (
        raw_fd_expected if isinstance(raw_fd_expected, bool) else None
    )
    expected_set = set(configured_set)
    if can_s2_fd_expected is True:
        expected_set.add(SYSTEMCORE_FD_CAN_BUS)

    selected: List[Dict[str, Any]] = []
    idle_count = 0
    if expected_set:
        for entry in entries:
            has_rx = (entry["rx_packets"] is not None and entry["rx_packets"] > 0)
            if entry["name"] in expected_set or entry["fd"] or has_rx:
                selected.append(entry)
            else:
                idle_count += 1
    else:
        has_active = any(
            (e["rx_packets"] is not None and e["rx_packets"] > 0)
            or e["fd"]
            or e["state"] == "ERROR-ACTIVE"
            for e in entries
        )
        for entry in entries:
            is_unplugged_idle = (
                has_active
                and entry["rx_packets"] == 0
                and entry["errors"] == 0
                and not entry["fd"]
                and entry["state"] == "ERROR-PASSIVE"
            )
            if is_unplugged_idle:
                idle_count += 1
            else:
                selected.append(entry)

    present_names = {e["name"] for e in entries}
    missing_native = sorted(
        bus for bus in (expected_set - present_names) if _CAN_NATIVE_PORT_RE.match(bus)
    )

    parts: List[str] = []
    all_healthy = True
    for entry in selected:
        if can_s2_fd_expected is True:
            need_fd = (entry["name"] == SYSTEMCORE_FD_CAN_BUS)
        elif can_s2_fd_expected is False:
            need_fd = False
        else:
            need_fd = not expected_set
        if not _is_can_entry_healthy(entry, need_fd=need_fd):
            all_healthy = False
        parts.append(_format_can_entry(entry))

    for bus in missing_native:
        all_healthy = False
        parts.append(f"{bus} (down)")

    if idle_count > 0:
        noun = "port" if idle_count == 1 else "ports"
        parts.append(f"+{idle_count} idle {noun}" if parts else f"{idle_count} idle {noun}")

    if not parts:
        return None
    return ("CAN bus", "; ".join(parts), "ok" if all_healthy else "warn")


def format_health_rows(health: Optional[Dict[str, Any]]) -> Tuple[List[Tuple[str, str, str]], List[str]]:
    """Convert parsed SystemCore health snapshot into `(summary_rows, warning_notices)`."""
    rows: List[Tuple[str, str, str]] = []
    notices: List[str] = []
    if not isinstance(health, dict):
        return rows, notices

    can_row = _format_can_health_row(health)
    if can_row is not None:
        rows.append(can_row)

    phoenix = health.get("phoenix")
    if isinstance(phoenix, dict) and int(phoenix.get("total") or 0) > 0:
        total = int(phoenix["total"])
        pro = int(phoenix.get("pro") or 0)
        fd = int(phoenix.get("fd") or 0)
        unlic = [str(u) for u in (phoenix.get("unlicensed") or []) if u]
        ok = (pro == total and fd == total)
        val = f"{pro}/{total} Pro licensed, {fd}/{total} CAN FD"
        rows.append(("Phoenix", val, "ok" if ok else "warn"))
        if unlic:
            preview = ", ".join(unlic[:HEALTH_UNLICENSED_PREVIEW_MAX])
            extra = (
                f" (+{len(unlic) - HEALTH_UNLICENSED_PREVIEW_MAX} more)"
                if len(unlic) > HEALTH_UNLICENSED_PREVIEW_MAX
                else ""
            )
            notices.append(f"Unlicensed Phoenix device(s): {preview}{extra}")

    hw_log = health.get("hardware_log")
    if isinstance(hw_log, dict) and "error_count" in hw_log:
        err_count = int(hw_log.get("error_count") or 0)
        samples = [str(s) for s in (hw_log.get("samples") or []) if s]
        if err_count == 0:
            rows.append(("Hardware", "0 errors in hardware_node.log", "ok"))
        else:
            noun = "error" if err_count == 1 else "errors"
            rows.append(("Hardware", f"{err_count} {noun} in hardware_node.log", "warn"))
            for sample in samples[:HEALTH_SAMPLE_ERRORS_MAX]:
                notices.append(f"hardware_node.log: {sample}")

    return rows, notices


def probe_systemcore_health(ssh: Any, prefix: str, session_id: str) -> Optional[Dict[str, Any]]:
    """Best-effort read-only snapshot of CAN bus, Phoenix licensing, and hardware_node.log."""
    try:
        res = ssh.run_const(
            ["python3", "-I", "-c", SYSTEMCORE_HEALTH_PROBE_SCRIPT, prefix, session_id],
            timeout=HEALTH_PROBE_TIMEOUT_S,
        )
    except (OSError, RuntimeError, subprocess.TimeoutExpired):
        return None
    if res.returncode != 0:
        return None
    raw = (res.stdout or b"").decode("utf-8", "replace")
    return parse_systemcore_health(raw)
