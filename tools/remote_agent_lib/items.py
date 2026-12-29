"""macOS and Linux host hardening probe/apply item tables (`probe`, `apply`).

Strictly Python 3.9 stdlib syntax.
"""

import os
import re
import shutil
import stat
import sys
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Tuple

from . import common, host, parsers

DEFAULT_MIN_FREE_GIB = 30
CRITICAL_MIN_FREE_GIB = 10
SYSTEMCORE_MIN_FREE_GIB = 4
SYSTEMCORE_CRITICAL_FREE_GIB = 1
SYSTEMCORE_CAN_SERVICES = (
    "limelight_canbusprocess.service",
    "limelight_canbusconfig.service",
)
MIN_MACOS_VERSION = (13, 4)
MACOS_INTERACTIVE_UID_MIN = 500
MACOS_INTERACTIVE_UID_MAX = 65534
DEFAULT_STUDIO_PORT = 5800
MAX_CAMERA_LINES = 12
BUILD_HOST_DETAIL_MAX_CHARS = 300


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


def build_macos_ctx(req: Dict[str, Any]) -> Dict[str, Any]:
    """Build shared macOS probe context (computed once per probe pass)."""
    pm = common.run_cmd(["pmset", "-g"])
    hp = common.run_cmd(["networksetup", "-listallhardwareports"])
    ns = common.run_cmd(["networksetup", "-listallnetworkservices"])
    iface = req.get("interface") or "Ethernet"
    ni = common.run_cmd(["networksetup", "-getinfo", iface])
    ports = parsers.parse_hardware_ports(hp.stdout)
    wifi_dev = ports.get("Wi-Fi", "")
    return {
        "pmset": parsers.parse_pmset_g(pm.stdout),
        "hwports": ports,
        "wifi_dev": wifi_dev,
        "services": parsers.parse_network_services(ns.stdout),
        "eth_info": parsers.parse_networksetup_getinfo(ni.stdout) if ni.returncode == 0 else None,
        "user": host.resolve_robot_user(req),
        "prefix": common.validate_prefix(req.get("prefix") or "/opt/talos"),
    }


def _mac_probe_platform(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    arch = host.host_arch()
    sv = common.run_cmd(["sw_vers", "-productVersion"])
    ver_str = sv.stdout.strip()
    parsed = parsers.parse_macos_version(ver_str)
    if parsed is None:
        return _item_res("platform.os", "fail", f"{arch} macOS {ver_str or 'unknown'}", ">= 13.4",
                         "could not read macOS version via sw_vers")
    if parsed < MIN_MACOS_VERSION:
        return _item_res("platform.os", "fail", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4",
                         "older than minimum deployment target 13.4")
    if arch != "arm64":
        return _item_res("platform.os", "warn", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4",
                         "Apple Silicon (arm64) recommended")
    return _item_res("platform.os", "ok", f"{arch} macOS {ver_str}", "arm64 macOS >= 13.4")


def _probe_disk(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    is_sc = bool(ctx.get("systemcore"))
    default_min = SYSTEMCORE_MIN_FREE_GIB if is_sc else DEFAULT_MIN_FREE_GIB
    crit_gib = SYSTEMCORE_CRITICAL_FREE_GIB if is_sc else CRITICAL_MIN_FREE_GIB
    min_gib = int(req.get("min_free_gib") or default_min)
    df = common.run_cmd(["df", "-k", "/"])
    free_gib = parsers.parse_df_free_gib(df.stdout)
    if free_gib is None:
        return _item_res("disk.free_gib", "warn", "unknown", f">= {min_gib} GiB")
    if free_gib < crit_gib:
        return _item_res("disk.free_gib", "fail", f"{free_gib} GiB", f">= {min_gib} GiB",
                         "critically low free disk space", "run: ./robot clean")
    if free_gib < min_gib:
        return _item_res("disk.free_gib", "warn", f"{free_gib} GiB", f">= {min_gib} GiB",
                         "below recommended headroom", "run: ./robot clean")
    return _item_res("disk.free_gib", "ok", f"{free_gib} GiB", f">= {min_gib} GiB")


def _mac_probe_clt(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    p = common.run_cmd(["xcode-select", "-p"])
    py_bin = os.environ.get("TALOS_BOOT_PYTHON3", "/usr/bin/python3")
    py = common.run_cmd([py_bin, "-I", "--version"])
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
    idu = common.run_cmd(["id", "-u", user])
    if idu.returncode != 0:
        return _item_res("account.single", "fail", f"missing user {user}", user)
    ds = common.run_cmd(["dscl", ".", "list", "/Users", "UniqueID"])
    accts: List[str] = []
    for line in ds.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1].isdigit():
            uid = int(parts[1])
            if MACOS_INTERACTIVE_UID_MIN <= uid < MACOS_INTERACTIVE_UID_MAX and not parts[0].startswith("_"):
                accts.append(parts[0])
    if len(accts) > 1:
        return _item_res("account.single", "warn", ", ".join(accts), "1 interactive account",
                         "POSIX shm segments use mode 0666; keep competition host single-account (FIELD-5)")
    return _item_res("account.single", "ok", accts[0] if accts else user, "1 interactive account")


def _probe_boot_check(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    bc = host.run_deploy_boot_check(req.get("deploy_sh") or "")
    ctx["boot_check"] = bc
    is_darwin = (bc.get("platform") == "Darwin") or (host.host_os() == "Darwin")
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
    for k, want in common.PMSET_EXTRA_TARGETS:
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
    for k, v in common.PMSET_EXTRA_TARGETS:
        argv.extend([k, v])
    argv.extend(["lowpowermode", "0"])
    p = common.run_cmd(argv)
    if p.returncode != 0:
        return f"pmset failed: {p.stderr.strip()}"
    return None


def _mac_probe_software_update(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    bad_req: List[str] = []
    bad_rec: List[str] = []
    for k in common.SU_REQUIRED_OFF:
        p = common.run_cmd(["defaults", "read", common.SU_PREFS, k])
        val = p.stdout.strip() if p.returncode == 0 else "unset"
        if val != "0":
            bad_req.append(f"{k}={val}")
    for k in common.SU_RECOMMENDED_OFF:
        p = common.run_cmd(["defaults", "read", common.SU_PREFS, k])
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
    for k in common.SU_REQUIRED_OFF + common.SU_RECOMMENDED_OFF:
        p = common.run_cmd(["defaults", "write", common.SU_PREFS, k, "-bool", "false"])
        if p.returncode != 0:
            return f"defaults write SoftwareUpdate {k} failed: {p.stderr.strip()}"
    return None


def _mac_probe_apfs_bg(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    notes: List[str] = []
    fix_parts: List[str] = []
    md = common.run_cmd(["mdutil", "-s", "/"])
    if "Indexing enabled" in (md.stdout + md.stderr):
        notes.append("Spotlight indexing enabled (INC-3)")
        fix_parts.append("run: ./robot provision")
    tm_auto = common.run_cmd(["defaults", "read", "/Library/Preferences/com.apple.TimeMachine", "AutoBackup"])
    if tm_auto.returncode == 0 and tm_auto.stdout.strip() != "0":
        notes.append(f"Time Machine AutoBackup={tm_auto.stdout.strip()}")
        if "run: ./robot provision" not in fix_parts:
            fix_parts.append("run: ./robot provision")
    tm_snaps = common.run_cmd(["tmutil", "listlocalsnapshots", "/"])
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
        p = common.run_cmd(["mdutil", "-i", "off", "/"])
        if p.returncode != 0:
            errs.append(f"mdutil -i off / failed: {(p.stderr or p.stdout).strip()}")
    if shutil.which("tmutil"):
        p = common.run_cmd(["tmutil", "disable"])
        if p.returncode != 0:
            errs.append(f"tmutil disable failed: {(p.stderr or p.stdout).strip()}")
    return "; ".join(errs) if errs else None


def _mac_probe_user_prefs(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    user = ctx["user"]
    home = host.user_home_dir(user)
    if host.current_user_name() == user:
        an = common.run_cmd(["defaults", "read", "-g", "NSAppSleepDisabled"])
        cr = common.run_cmd(["defaults", "read", "com.apple.CrashReporter", "DialogType"])
    else:
        an = common.run_cmd(["defaults", "read", os.path.join(home, "Library/Preferences/.GlobalPreferences"), "NSAppSleepDisabled"])
        cr = common.run_cmd(["defaults", "read", os.path.join(home, "Library/Preferences/com.apple.CrashReporter"), "DialogType"])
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
    p1 = host.run_as_user(user, ["defaults", "write", "-g", "NSAppSleepDisabled", "-bool", "true"])
    if p1.returncode != 0:
        return f"NSAppSleepDisabled failed: {p1.stderr.strip()}"
    p2 = host.run_as_user(user, ["defaults", "write", "com.apple.CrashReporter", "DialogType", "none"])
    if p2.returncode != 0:
        return f"CrashReporter DialogType failed: {p2.stderr.strip()}"
    return None


def _mac_probe_ssh(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    lc = common.run_cmd(["launchctl", "print", "system/com.openssh.sshd"])
    if lc.returncode != 0:
        return _item_res("ssh.remote_login", "fail", "disabled", "enabled",
                         "Remote Login (sshd) is off",
                         "System Settings > General > Sharing > Remote Login")
    home = host.user_home_dir(ctx["user"])
    ak = os.path.join(home, ".ssh", "authorized_keys")
    if not os.path.isfile(ak) or os.path.getsize(ak) == 0:
        return _item_res("ssh.remote_login", "warn", "sshd on, no authorized_keys", "sshd on + key",
                         fix="run: ./robot provision")
    return _item_res("ssh.remote_login", "ok", f"sshd on ({ak})")


def _apply_authorized_key_local(user: str, pubkey: str, home: Optional[str] = None) -> None:
    home_dir = home or host.user_home_dir(user)
    home_abs = os.path.abspath(home_dir)
    ssh_dir = os.path.join(home_abs, ".ssh")
    common._ensure_no_symlink_components_under(home_abs, ssh_dir, leaf_mode=0o700, ancestor_mode=0o755)
    ssh_fd = common._open_dir_nofollow(ssh_dir)
    try:
        os.fchmod(ssh_fd, 0o700)
        ak_st = common._stat_in_dir_nofollow(ssh_fd, "authorized_keys")
        if ak_st is not None and (stat.S_ISLNK(ak_st.st_mode) or not stat.S_ISREG(ak_st.st_mode)):
            raise RuntimeError(f"refusing symlink or non-regular authorized_keys {os.path.join(ssh_dir, 'authorized_keys')}")
        open_flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0)
        fd = os.open("authorized_keys", open_flags, 0o600, dir_fd=ssh_fd)
        try:
            fst = os.fstat(fd)
            if not stat.S_ISREG(fst.st_mode):
                raise RuntimeError(f"refusing non-regular authorized_keys {os.path.join(ssh_dir, 'authorized_keys')}")
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "r+", encoding="utf-8") as f:
                fd = -1
                existing = f.read()
                if pubkey not in [ln.strip() for ln in existing.splitlines()]:
                    f.seek(0, os.SEEK_END)
                    if existing and not existing.endswith("\n"):
                        f.write("\n")
                    f.write(pubkey + "\n")
                    f.flush()
                    os.fsync(f.fileno())
        finally:
            if fd >= 0:
                os.close(fd)
    finally:
        os.close(ssh_fd)


def _apply_authorized_key(req: Dict[str, Any], ctx: Dict[str, Any]) -> Optional[str]:
    pubkey = (req.get("ssh_public_key") or "").strip()
    if not pubkey:
        return None
    if "\n" in pubkey or "\r" in pubkey:
        return "refusing multi-line ssh_public_key"
    user = ctx["user"]
    try:
        if host._need_privilege_drop(user):
            host._run_as_dropped_user_op(user, "apply-authorized-key", {"user": user, "pubkey": pubkey})
        else:
            _apply_authorized_key_local(user, pubkey)
    except (OSError, RuntimeError, ValueError) as exc:
        return str(exc)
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
    p = common.run_cmd(["ipconfig", "getifaddr", wifi_dev])
    wifi_ip = p.stdout.strip() if p.returncode == 0 else ""
    return bool(wifi_ip and wifi_ip == server_ip)


def _mac_probe_radios(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    strict = bool(req.get("competition_radios_off"))
    wifi_dev = ctx["wifi_dev"]
    issues: List[str] = []
    if wifi_dev:
        wp = common.run_cmd(["networksetup", "-getairportpower", wifi_dev])
        out = (wp.stdout + wp.stderr).strip()
        if ": Off" in out:
            pass
        elif ": On" in out:
            issues.append(f"Wi-Fi ({wifi_dev}) is On")
        else:
            issues.append(f"Wi-Fi ({wifi_dev}) state unreadable: {out or 'no output'}")
    bt_state = "Unknown"
    if shutil.which("blueutil"):
        bp = common.run_cmd(["blueutil", "--power"])
        if bp.returncode == 0:
            bt_state = "Off" if bp.stdout.strip() == "0" else ("On" if bp.stdout.strip() == "1" else "Unknown")
    else:
        sp = common.run_cmd(["system_profiler", "SPBluetoothDataType"])
        bt_state = parsers.parse_bluetooth_profiler(sp.stdout)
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
        p = common.run_cmd(["networksetup", "-setairportpower", wifi_dev, "off"])
        if p.returncode != 0:
            return f"networksetup -setairportpower {wifi_dev} off failed: {p.stderr.strip()}"
    if shutil.which("blueutil"):
        bp = common.run_cmd(["blueutil", "--power", "0"])
        if bp.returncode != 0:
            return f"blueutil --power 0 failed: {bp.stderr.strip()}"
    else:
        sp = common.run_cmd(["system_profiler", "SPBluetoothDataType"])
        if parsers.parse_bluetooth_profiler(sp.stdout) != "Off":
            common.log("WARN: Bluetooth is not Off and blueutil is not installed; turn off in System Settings > Bluetooth")
    return None


def _mac_probe_firewall(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    fw_bin = os.environ.get("TALOS_SOCKETFILTERFW", "/usr/libexec/ApplicationFirewall/socketfilterfw")
    if not os.path.isfile(fw_bin):
        return _item_res("macos.firewall", "info", "socketfilterfw absent")
    p = common.run_cmd([fw_bin, "--getglobalstate"])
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
    lh = common.run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip()
    hn = common.run_cmd(["scutil", "--get", "HostName"]).stdout.strip()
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
    try:
        prefix = common.validate_prefix(ctx["prefix"])
    except ValueError as exc:
        return str(exc)
    user = ctx["user"]
    is_root = (os.geteuid() == 0)
    dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)

    parts = prefix.split("/")[1:]
    cur_fd = -1
    prefix_created = False
    try:
        cur_fd = common._open_dir_nofollow("/")
        traversed = ""
        for idx, seg in enumerate(parts):
            traversed = f"{traversed}/{seg}"
            is_leaf = (idx == len(parts) - 1)
            st = common._stat_in_dir_nofollow(cur_fd, seg)
            created = False
            if st is not None:
                if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                    return f"refusing symlink or non-directory storage path {traversed}"
            else:
                try:
                    os.mkdir(seg, 0o755, dir_fd=cur_fd)
                    created = True
                except FileExistsError:
                    st = common._stat_in_dir_nofollow(cur_fd, seg)
                    if st is None or stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                        return f"refusing symlink or non-directory storage path {traversed}"
            try:
                nxt_fd = os.open(seg, dir_flags, dir_fd=cur_fd)
            except OSError as exc:
                return f"refusing symlink or non-directory storage path {traversed}: {exc}"
            os.close(cur_fd)
            cur_fd = nxt_fd
            if is_leaf:
                prefix_created = created

        pfst = os.fstat(cur_fd)
        if not stat.S_ISDIR(pfst.st_mode):
            return f"refusing non-directory storage path {prefix}"
        os.fchmod(cur_fd, 0o755)
        if is_root and (prefix_created or pfst.st_uid == 0):
            uid = host.user_uid(user)
            gid = host.user_gid(user)
            if pfst.st_uid != uid or pfst.st_gid != gid:
                os.fchown(cur_fd, uid, gid)

        for sub in ("bundles", "logs"):
            d = os.path.join(prefix, sub)
            st = common._stat_in_dir_nofollow(cur_fd, sub)
            if st is not None:
                if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                    return f"refusing symlink or non-directory storage path {d}"
                sub_created = False
            else:
                try:
                    os.mkdir(sub, 0o755, dir_fd=cur_fd)
                    sub_created = True
                except FileExistsError:
                    st = common._stat_in_dir_nofollow(cur_fd, sub)
                    if st is None or stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                        return f"refusing symlink or non-directory storage path {d}"
                    sub_created = False

            try:
                sub_fd = os.open(sub, dir_flags, dir_fd=cur_fd)
            except OSError as exc:
                return f"refusing symlink or non-directory storage path {d}: {exc}"
            try:
                sfst = os.fstat(sub_fd)
                if not stat.S_ISDIR(sfst.st_mode):
                    return f"refusing non-directory storage path {d}"
                os.fchmod(sub_fd, 0o755)
                if is_root and (sub_created or sfst.st_uid == 0):
                    uid = host.user_uid(user)
                    gid = host.user_gid(user)
                    if sfst.st_uid != uid or sfst.st_gid != gid:
                        os.fchown(sub_fd, uid, gid)
            finally:
                os.close(sub_fd)
    except (KeyError, OSError) as exc:
        return f"storage setup failed for {prefix}: {exc}"
    finally:
        if cur_fd >= 0:
            os.close(cur_fd)
    return None


def _probe_build_host(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    if not req.get("build_host"):
        return _item_res("build_host.toolchain", "info", "not requested")
    setup_path = req.get("setup_sh") or ""
    if not setup_path or not os.path.isfile(setup_path):
        return _item_res("build_host.toolchain", "fail", f"setup.py missing at {setup_path!r}")
    runner = [sys.executable, setup_path, "--check", "--no-studio", "--no-lint", "--no-cli"] if setup_path.endswith(".py") else ["bash", setup_path, "--check", "--no-studio", "--no-lint"]
    p = host.run_as_user(ctx["user"], runner)
    if p.returncode == 0:
        return _item_res("build_host.toolchain", "ok", "toolchain ready", "setup.py --check ok")
    return _item_res("build_host.toolchain", "fail", "incomplete", "setup.py --check ok",
                     (p.stdout + p.stderr).strip()[:BUILD_HOST_DETAIL_MAX_CHARS],
                     "run: robot provision --build-host")


def _mac_probe_cameras(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    if not req.get("check_cameras"):
        return _item_res("cameras.inventory", "info", "not requested")
    p = common.run_cmd(["system_profiler", "SPCameraDataType"])
    lines = [ln.rstrip() for ln in p.stdout.splitlines()
             if re.match(r"^\s{4}\S", ln) or "Unique ID:" in ln or "Model ID:" in ln]
    if not lines:
        return _item_res("cameras.inventory", "warn", "no cameras detected",
                         detail="verify headless LaunchDaemon AVFoundation TCC after reboot (DEPLOY-1)")
    return _item_res("cameras.inventory", "ok", " | ".join(ln.strip() for ln in lines[:MAX_CAMERA_LINES]),
                     detail="verify headless LaunchDaemon AVFoundation TCC after reboot (DEPLOY-1)")


def _linux_build_ctx(req: Dict[str, Any], is_sc: bool = False) -> Dict[str, Any]:
    return {
        "user": host.resolve_robot_user(req),
        "prefix": common.validate_prefix(req.get("prefix") or "/opt/talos"),
        "systemcore": is_sc,
    }


def _linux_probe_platform(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    arch = host.host_arch()
    if ctx.get("systemcore"):
        if arch not in ("aarch64", "arm64"):
            return _item_res("platform.os", "fail", f"Linux {arch} (SystemCore)", "Linux aarch64 (SystemCore)",
                             "SystemCore bundles target aarch64")
        return _item_res("platform.os", "ok", f"Linux {arch} (SystemCore)", "Linux aarch64 (SystemCore)")
    return _item_res("platform.os", "ok", f"Linux {arch}")


def _sc_probe_mrccan(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    path = host.systemcore_path(host.SYSTEMCORE_MRCCAN_PATH)
    if os.path.exists(path):
        return _item_res("systemcore.mrccan", "ok", host.SYSTEMCORE_MRCCAN_PATH)
    return _item_res(
        "systemcore.mrccan", "fail", "missing", host.SYSTEMCORE_MRCCAN_PATH,
        "kernel enable gate /dev/mrccan/enabledro is absent",
        "verify SystemCore OS image and limelight_canbusprocess.service",
    )


def _sc_probe_mrclib(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    for cand in host.SYSTEMCORE_MRCLIB_CANDIDATES:
        if os.path.exists(host.systemcore_path(cand)):
            return _item_res("systemcore.mrclib", "ok", cand)
    return _item_res(
        "systemcore.mrclib", "fail", "missing", "libMrcLib.so",
        "system libMrcLib.so required by hardware_node was not found",
        "reinstall or update the WPILib SystemCore OS image",
    )


def _sc_probe_can_services(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    states: List[str] = []
    inactive: List[str] = []
    for svc in SYSTEMCORE_CAN_SERVICES:
        p = common.run_cmd(["systemctl", "is-active", svc])
        st = (p.stdout or "").strip() or f"exit={p.returncode}"
        states.append(f"{svc}={st}")
        if p.returncode != 0 or st not in ("active", "activating"):
            inactive.append(svc)
    summary = ", ".join(states)
    if not inactive:
        return _item_res("systemcore.can_services", "ok", summary, "active")
    return _item_res(
        "systemcore.can_services", "warn", summary, "active",
        "CAN bus daemon(s) not active",
        f"check: sudo systemctl status {' '.join(inactive)}",
    )


def _linux_probe_account(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    user = ctx["user"]
    if common.run_cmd(["id", "-u", user]).returncode != 0:
        return _item_res("account.single", "fail", f"missing user {user}", user)
    return _item_res("account.single", "ok", user, user)


def _linux_probe_ssh_keys(req: Dict[str, Any], ctx: Dict[str, Any]) -> Dict[str, Any]:
    ak = os.path.join(host.user_home_dir(ctx["user"]), ".ssh", "authorized_keys")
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


SYSTEMCORE_ITEMS: List[Item] = [
    Item("platform.os", _linux_probe_platform, None, ""),
    Item("systemcore.mrccan", _sc_probe_mrccan, None, ""),
    Item("systemcore.mrclib", _sc_probe_mrclib, None, ""),
    Item("systemcore.can_services", _sc_probe_can_services, None, ""),
    Item("disk.free_gib", _probe_disk, None, ""),
    Item("account.single", _linux_probe_account, None, ""),
    Item("boot.deploy_sh", _probe_boot_check, None, ""),
    Item("ssh.authorized_keys", _linux_probe_ssh_keys, _apply_authorized_key, ""),
    Item("storage.prefix", _probe_storage, _apply_storage, ""),
    Item("linux.network", _linux_unmanaged("linux.network", "configure static Ethernet via SystemCore UI/network manager"), None, ""),
]


def _select_platform_items(req: Dict[str, Any]) -> Tuple[str, Dict[str, Any], List[Item]]:
    sysname = host.host_os()
    if sysname == "Darwin":
        return sysname, build_macos_ctx(req), MACOS_ITEMS
    if host.is_systemcore():
        return sysname, _linux_build_ctx(req, is_sc=True), SYSTEMCORE_ITEMS
    return sysname, _linux_build_ctx(req, is_sc=False), LINUX_ITEMS


def verb_probe(req: Dict[str, Any]) -> Dict[str, Any]:
    sysname, ctx, items = _select_platform_items(req)
    results = [it.probe(req, ctx) for it in items]
    ok = all(r["status"] != "fail" for r in results)
    port = int(req.get("studio_port", DEFAULT_STUDIO_PORT))
    return {
        "ok": ok,
        "platform": sysname,
        "arch": host.host_arch(),
        "systemcore": bool(ctx.get("systemcore")),
        "items": results,
        "boot_check": ctx.get("boot_check"),
        "runtime": host._service_and_live_status(ctx["prefix"], port),
    }


def verb_apply(req: Dict[str, Any]) -> Dict[str, Any]:
    sysname, ctx, items = _select_platform_items(req)

    errors: List[str] = []
    applied: List[str] = []
    # Validate requested static network params early so apply fails before mutating anything.
    if req.get("ip"):
        common.validate_ipv4_host(req["ip"], "ip")
        common.validate_netmask(req.get("mask") or "255.255.255.0")
        if req.get("router"):
            common.validate_ipv4_host(req["router"], "router")
        common.validate_interface(req.get("interface") or "Ethernet")
    if req.get("hostname"):
        common.validate_hostname(req["hostname"])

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
