"""Safety gate, boot-service restart, session verification, deploy, and clean verbs.

Strictly Python 3.9 stdlib syntax.
"""

import collections
import json
import math
import os
import shutil
import subprocess
import sys
import time
from typing import Any, Dict, List, Tuple

from . import common, host

DEFAULT_STUDIO_PORT = 5800
TELEMETRY_TIMEOUT_S = 2.5
TELEMETRY_STALE_MS = 2000
VERIFY_HTTP_TIMEOUT_S = 1.5
DEFAULT_VERIFY_TIMEOUT_S = 20.0
VERIFY_POLL_INTERVAL_S = 0.25
STDERR_TAIL_LINES = 20
ENABLE_BOOT_TIMEOUT_S = 120.0
SYSTEMCTL_RESTART_TIMEOUT_S = 60.0
PRUNE_TIMEOUT_S = 120.0
CQUERY_TIMEOUT_S = 120.0
LOGS_TIMEOUT_S = 60.0
DEFAULT_CLEAN_KEEP = 3
MAX_CLEAN_KEEP = 1000
DEFAULT_DISK_CACHE_MAX_GB = 20
MAX_DISK_CACHE_GB = 500
SHA_PREFIX_LEN = 16


def evaluate_safety_gate(prefix: str, port: int, hint_bundle: str = "") -> Dict[str, Any]:
    svc = host.detect_service_state(prefix, hint_bundle)
    pre_sid, pre_start, _ = host.snapshot_session(port, prefix)
    base = {
        "running_bundle": svc["running_bundle"],
        "service_loaded": svc["loaded"],
        "service_running": svc["running"],
        "service_domain": svc.get("service_domain", ""),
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
        bm = common.parse_bundle_manifest(os.path.join(svc["running_bundle"], "bundle_manifest.toml"))
        has_studio = bool(bm.get("has_studio"))

    code, data, err = common.fetch_json(f"http://127.0.0.1:{port}/telemetry.json", timeout=TELEMETRY_TIMEOUT_S)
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
            or not math.isfinite(age_ms) or age_ms < 0 or age_ms > TELEMETRY_STALE_MS):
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


LAUNCH_AGENT_LABEL = "org.talos.robot"
STANDALONE_VISION_AGENT_LABEL = "com.frc.vision"
VISION_BUNDLE_IDENTIFIER = "com.frc.vision.server"
LAUNCH_AGENT_BOOTOUT_POLL_COUNT = 150
LAUNCH_AGENT_BOOTOUT_POLL_INTERVAL_S = 0.1
LAUNCH_AGENT_TEARDOWN_GRACE_S = 0.25
LAUNCH_AGENT_MAX_OPEN_FILES = 4096
LAUNCH_AGENT_THROTTLE_INTERVAL_S = 2
LAUNCH_AGENT_EXIT_TIMEOUT_S = 90


def _handover_peer_macos_agent(gui_domain: str, home: str, peer_label: str) -> Tuple[bool, str]:
    """Stop and persistently disable a conflicting user LaunchAgent (e.g. standalone Theia), zero sudo."""
    peer_plist = os.path.join(home, "Library", "LaunchAgents", f"{peer_label}.plist")
    if not os.path.exists(peer_plist):
        return True, ""
    peer_target = f"{gui_domain}/{peer_label}"
    common.run_cmd(["launchctl", "disable", peer_target])
    if common.run_cmd(["launchctl", "print", peer_target]).returncode == 0:
        common.run_cmd(["launchctl", "bootout", peer_target])
        for _ in range(LAUNCH_AGENT_BOOTOUT_POLL_COUNT):
            if common.run_cmd(["launchctl", "print", peer_target]).returncode != 0:
                break
            time.sleep(LAUNCH_AGENT_BOOTOUT_POLL_INTERVAL_S)
        else:
            return False, f"conflicting LaunchAgent {peer_target} did not finish unloading after launchctl bootout"
        time.sleep(LAUNCH_AGENT_TEARDOWN_GRACE_S)
    return True, ""


def _xml_escape(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def _enable_macos_user_agent(prefix: str, user: str) -> Tuple[bool, str]:
    """Install and bootstrap a zero-sudo Aqua user LaunchAgent on macOS."""
    run_sh = os.path.join(prefix, "current", "run.sh")
    if not (os.path.isfile(run_sh) and os.access(run_sh, os.R_OK | os.X_OK)):
        return False, f"selected bundle missing executable run.sh at {run_sh}"
    # Refuse symlinks across prefix components before touching logs_dir.
    cur_path = ""
    for part in prefix.split("/")[1:]:
        cur_path = f"{cur_path}/{part}"
        if os.path.islink(cur_path):
            return False, f"refusing symlink in prefix path: {cur_path}"
    logs_dir = os.path.join(prefix, "logs")
    if os.path.islink(logs_dir):
        return False, f"refusing symlink logs directory: {logs_dir}"
    try:
        os.makedirs(logs_dir, exist_ok=True)
    except OSError as exc:
        return False, f"cannot create logs directory {logs_dir}: {exc}"
    if not os.access(logs_dir, os.W_OK):
        return False, f"logs directory {logs_dir} is not writable by {user}"

    uid = host.current_user_uid()
    gui_domain = f"gui/{uid}"
    gui_check = common.run_cmd(["launchctl", "print", gui_domain])
    if gui_check.returncode != 0:
        return (
            False,
            f"no active Aqua GUI session ({gui_domain}); enable macOS Auto-Login "
            f"for {user} so the LaunchAgent can run without sudo and access cameras",
        )
    sys_check = common.run_cmd(["launchctl", "print", f"system/{LAUNCH_AGENT_LABEL}"])
    if sys_check.returncode == 0:
        return (
            False,
            f"conflicting root LaunchDaemon system/{LAUNCH_AGENT_LABEL} is loaded; "
            f"unload it once with `sudo launchctl bootout system/{LAUNCH_AGENT_LABEL}`",
        )

    home = host.user_home_dir(user)
    agents_dir = os.path.join(home, "Library", "LaunchAgents")
    try:
        os.makedirs(agents_dir, exist_ok=True)
    except OSError as exc:
        return False, f"cannot create {agents_dir}: {exc}"
    plist_path = os.path.join(agents_dir, f"{LAUNCH_AGENT_LABEL}.plist")
    if os.path.islink(plist_path):
        return False, f"refusing symlink LaunchAgent plist: {plist_path}"

    stderr_log = os.path.join(logs_dir, "launchd.stderr.log")
    plist_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" '
        '"http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n'
        '<plist version="1.0">\n'
        "<dict>\n"
        f"  <key>Label</key><string>{LAUNCH_AGENT_LABEL}</string>\n"
        "  <key>AssociatedBundleIdentifiers</key>\n"
        f"  <array><string>{VISION_BUNDLE_IDENTIFIER}</string></array>\n"
        "  <key>ProgramArguments</key>\n"
        f"  <array><string>{_xml_escape(run_sh)}</string><string>--serve-refusal</string></array>\n"
        "  <key>EnvironmentVariables</key>\n"
        f"  <dict><key>TALOS_LOG_DIR</key><string>{_xml_escape(logs_dir)}</string></dict>\n"
        "  <key>LimitLoadToSessionType</key><string>Aqua</string>\n"
        "  <key>RunAtLoad</key><true/>\n"
        "  <key>KeepAlive</key><true/>\n"
        f"  <key>ThrottleInterval</key><integer>{LAUNCH_AGENT_THROTTLE_INTERVAL_S}</integer>\n"
        "  <key>ProcessType</key><string>Interactive</string>\n"
        f"  <key>SoftResourceLimits</key><dict><key>NumberOfFiles</key><integer>{LAUNCH_AGENT_MAX_OPEN_FILES}</integer></dict>\n"
        f"  <key>HardResourceLimits</key><dict><key>NumberOfFiles</key><integer>{LAUNCH_AGENT_MAX_OPEN_FILES}</integer></dict>\n"
        f"  <key>ExitTimeOut</key><integer>{LAUNCH_AGENT_EXIT_TIMEOUT_S}</integer>\n"
        "  <key>StandardOutPath</key><string>/dev/null</string>\n"
        f"  <key>StandardErrorPath</key><string>{_xml_escape(stderr_log)}</string>\n"
        "</dict>\n"
        "</plist>\n"
    )
    tmp_plist = f"{plist_path}.tmp.{os.getpid()}"
    try:
        with open(tmp_plist, "w", encoding="utf-8") as fh:
            fh.write(plist_xml)
        os.chmod(tmp_plist, 0o644)
        os.replace(tmp_plist, plist_path)
    except OSError as exc:
        try:
            os.unlink(tmp_plist)
        except OSError:
            pass
        return False, f"failed to write {plist_path}: {exc}"

    service_target = f"{gui_domain}/{LAUNCH_AGENT_LABEL}"
    handover_ok, handover_err = _handover_peer_macos_agent(
        gui_domain, home, STANDALONE_VISION_AGENT_LABEL
    )
    if not handover_ok:
        return False, handover_err
    common.run_cmd(["launchctl", "enable", service_target])
    common.run_cmd(["launchctl", "bootout", service_target])
    for _ in range(LAUNCH_AGENT_BOOTOUT_POLL_COUNT):
        if common.run_cmd(["launchctl", "print", service_target]).returncode != 0:
            break
        time.sleep(LAUNCH_AGENT_BOOTOUT_POLL_INTERVAL_S)
    else:
        return False, f"{service_target} did not finish unloading after launchctl bootout"

    bp = common.run_cmd(["launchctl", "bootstrap", gui_domain, plist_path], timeout=ENABLE_BOOT_TIMEOUT_S)
    if bp.returncode != 0:
        return False, (bp.stdout + bp.stderr).strip() or f"launchctl bootstrap {gui_domain} failed"
    return True, f"Aqua LaunchAgent enabled ({plist_path} in {gui_domain})"


def verb_gate_and_restart(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    port = int(req.get("studio_port", DEFAULT_STUDIO_PORT))
    hint_bundle = str(req.get("hint_bundle") or "")
    action = str(req.get("action") or "none")
    force = bool(req.get("force"))
    allow_unknown = bool(req.get("allow_unknown_enabled"))
    user_agent = bool(req.get("user_agent"))

    allowed, gate = _check_gate_allowed(prefix, port, hint_bundle, force, allow_unknown)
    if not allowed:
        return {"ok": False, "gate": gate, "action_taken": "none"}

    if action == "none":
        return {"ok": True, "gate": gate, "action_taken": "none"}

    if action == "restart":
        if not gate["service_loaded"]:
            return {"ok": True, "gate": gate, "action_taken": "not_loaded"}
        if host.host_os() == "Darwin":
            domain = str(gate.get("service_domain") or "")
            if domain.startswith("gui/"):
                req_user = str(req.get("user") or "")
                agent_home = (
                    host.user_home_dir(req_user)
                    if req_user
                    else (os.environ.get("TALOS_HOME_OVERRIDE") or os.path.expanduser("~"))
                )
                handover_ok, handover_err = _handover_peer_macos_agent(
                    domain, agent_home, STANDALONE_VISION_AGENT_LABEL
                )
                if not handover_ok:
                    return {
                        "ok": False,
                        "gate": gate,
                        "action_taken": "restart_failed",
                        "error": handover_err,
                    }
                plist_path = os.path.join(
                    agent_home, "Library", "LaunchAgents", f"{LAUNCH_AGENT_LABEL}.plist"
                )
                needs_plist_refresh = False
                if req_user and os.path.isfile(plist_path) and not os.path.islink(plist_path):
                    try:
                        with open(plist_path, encoding="utf-8", errors="replace") as fh:
                            plist_text = fh.read()
                        needs_plist_refresh = (
                            "AssociatedBundleIdentifiers" not in plist_text
                            or VISION_BUNDLE_IDENTIFIER not in plist_text
                        )
                    except OSError:
                        needs_plist_refresh = False
                if needs_plist_refresh:
                    ok, msg = _enable_macos_user_agent(prefix, common.validate_user(req_user))
                    if not ok:
                        return {
                            "ok": False,
                            "gate": gate,
                            "action_taken": "restart_failed",
                            "error": msg,
                        }
                    return {"ok": True, "gate": gate, "action_taken": "restarted", "output": msg}
                common.run_cmd(["launchctl", "enable", f"{domain}/{LAUNCH_AGENT_LABEL}"])
                p = common.run_cmd(["launchctl", "kickstart", "-k", f"{domain}/{LAUNCH_AGENT_LABEL}"])
            elif user_agent and domain == "system":
                return {
                    "ok": False,
                    "gate": gate,
                    "action_taken": "restart_failed",
                    "error": (
                        f"conflicting root LaunchDaemon system/{LAUNCH_AGENT_LABEL} is loaded; "
                        f"unload it once with `sudo launchctl bootout system/{LAUNCH_AGENT_LABEL}`"
                    ),
                }
            else:
                p = common.run_cmd(["launchctl", "kickstart", "-k", f"system/{LAUNCH_AGENT_LABEL}"])
        else:
            p = common.run_cmd(["systemctl", "restart", "talos.service"])
        if p.returncode != 0:
            return {"ok": False, "gate": gate, "action_taken": "restart_failed",
                    "error": (p.stdout + p.stderr).strip()}
        return {"ok": True, "gate": gate, "action_taken": "restarted"}

    if action == "enable-boot":
        if host.host_os() == "Darwin" and user_agent:
            user = host.resolve_robot_user(req)
            ok, msg = _enable_macos_user_agent(prefix, user)
            if not ok:
                return {"ok": False, "gate": gate, "action_taken": "enable_boot_failed", "error": msg}
            return {"ok": True, "gate": gate, "action_taken": "enabled_boot", "output": msg}
        deploy_sh = str(req.get("deploy_sh") or "")
        if not deploy_sh or not os.path.isfile(deploy_sh):
            return {"ok": False, "gate": gate, "error": f"deploy.sh not found at {deploy_sh!r}"}
        user = host.resolve_robot_user(req)
        p = common.run_cmd(["bash", deploy_sh, "enable-boot", "--prefix", prefix, "--user", user],
                           timeout=ENABLE_BOOT_TIMEOUT_S)
        if p.returncode != 0:
            return {"ok": False, "gate": gate, "action_taken": "enable_boot_failed",
                    "error": (p.stdout + p.stderr).strip()}
        if host.host_os() != "Darwin":
            # Linux deploy.sh enable-boot installs/enables talos.service without starting it.
            sp = common.run_cmd(["systemctl", "restart", "talos.service"], timeout=SYSTEMCTL_RESTART_TIMEOUT_S)
            if sp.returncode != 0:
                return {"ok": False, "gate": gate, "action_taken": "enable_boot_restart_failed",
                        "error": (sp.stdout + sp.stderr).strip()}
        return {"ok": True, "gate": gate, "action_taken": "enabled_boot", "output": p.stdout}

    raise ValueError(f"unknown action {action!r}")


def verb_verify_session(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    port = int(req.get("studio_port", DEFAULT_STUDIO_PORT))
    timeout_s = float(req.get("timeout_s") or DEFAULT_VERIFY_TIMEOUT_S)
    pre_sid = str(req.get("pre_session_id") or "")
    pre_start = int(req.get("pre_start_wall_ns") or 0)

    bm = common.parse_bundle_manifest(os.path.join(prefix, "current", "bundle_manifest.toml"))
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
            sc, sdata, _ = common.fetch_json(f"http://127.0.0.1:{port}/drive/summary.json", timeout=VERIFY_HTTP_TIMEOUT_S)
            if sc == 200 and isinstance(sdata, dict) and sdata.get("launch_refused"):
                return {
                    "ok": False,
                    "launch_refused": True,
                    "error": f"launcher refused session: {sdata.get('refusal_reason') or 'unknown'}",
                }
            mc, mdata, _ = common.fetch_json(f"http://127.0.0.1:{port}/manifest.json", timeout=VERIFY_HTTP_TIMEOUT_S)
            if mc == 200 and isinstance(mdata, dict):
                live = mdata
        disk = host.newest_disk_manifest(prefix)
        for cand in (live, disk):
            if not isinstance(cand, dict) or not is_new(cand):
                continue
            got_sha = str(cand.get("config_sha256") or "")
            got_rev = str(cand.get("git_revision") or "")
            if got_sha == want_sha and (not want_rev or got_rev == want_rev):
                # Confirm the boot service itself is still running (a manifest on disk
                # alone could belong to a launcher that already crashed).
                svc_now = host.detect_service_state(prefix)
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
        time.sleep(VERIFY_POLL_INTERVAL_S)

    svc = host.detect_service_state(prefix)
    tail: List[str] = []
    for stderr_log in (
        os.path.join(prefix, "logs", "launchd.stderr.log"),
        "/Library/Logs/talos/launchd.stderr.log",
    ):
        if os.path.isfile(stderr_log):
            with open(stderr_log, encoding="utf-8", errors="replace") as f:
                tail = [ln.rstrip() for ln in collections.deque(f, maxlen=STDERR_TAIL_LINES)]
            break
    return {
        "ok": False,
        "error": f"timed out waiting for live session matching config_sha256={want_sha[:SHA_PREFIX_LEN]}",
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
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    keep = int(req.get("keep") if req.get("keep") is not None else DEFAULT_CLEAN_KEEP)
    if keep < 0 or keep > MAX_CLEAN_KEEP:
        raise ValueError(f"invalid keep count {keep}")
    apply_clean = bool(req.get("apply"))
    deploy_sh = str(req.get("deploy_sh") or "")
    home = os.path.realpath(os.path.expanduser("~"))
    build_root = os.path.join(home, ".cache", "talos-remote-build")
    disk_cache = os.path.join(home, ".cache", "talos-bazel-disk")
    cache_dir = os.path.join(home, ".cache", "talos")
    self_path = os.path.realpath(__file__) if "__file__" in globals() else ""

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
            p = common.run_cmd(["bash", deploy_sh, "prune", "--prefix", prefix, "--keep", str(keep)],
                               timeout=PRUNE_TIMEOUT_S)
            if p.returncode != 0:
                return {"ok": False, "error": f"deploy.sh prune failed: {(p.stdout + p.stderr).strip()}"}
            after_set = set(_list_bundle_dirs())
            removed.extend([d for d in before_bundles if d not in after_set])
        elif prunable_bundles:
            return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
        for c in cache_targets:
            p = c["path"]
            if os.path.isdir(p) and not os.path.islink(p):
                shutil.rmtree(p, onerror=common._force_writable)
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
    """Run tools/setup.py in the invoking user's own session, streaming live output."""
    setup_path = str(req.get("setup_sh") or "")
    if not setup_path or not os.path.isfile(setup_path):
        return {"ok": False, "error": f"setup.py not found at {setup_path!r}"}
    env = common._with_brew_path()
    cmd = [sys.executable, setup_path, "--yes", "--no-studio", "--no-lint", "--no-cli"] if setup_path.endswith(".py") else ["bash", setup_path, "--yes", "--no-studio", "--no-lint"]
    p = subprocess.run(cmd, env=env)
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"setup failed (exit {p.returncode})",
    }


def verb_install(req: Dict[str, Any]) -> Dict[str, Any]:
    """Re-check enabled-robot safety gate right before install, stream deploy.sh install, and clean staging."""
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    stage_abs = common._resolve_home_rel(str(req.get("stage_rel") or ""), "stage_rel")
    cleanup = True if req.get("cleanup_stage") is None else bool(req.get("cleanup_stage"))
    port = int(req.get("studio_port", DEFAULT_STUDIO_PORT))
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
        p = subprocess.run(argv, env=common._with_brew_path())
        return {
            "ok": p.returncode == 0,
            "returncode": p.returncode,
            "error": "" if p.returncode == 0 else f"deploy.sh install failed (exit {p.returncode})",
        }
    finally:
        if cleanup and os.path.isdir(stage_abs) and not os.path.islink(stage_abs):
            shutil.rmtree(stage_abs, onerror=common._force_writable)


def verb_remote_build(req: Dict[str, Any]) -> Dict[str, Any]:
    """Build a synced workspace natively via Bazel (streaming live) and optionally verify --nofetch or install."""
    repo_name = common.validate_repo_name(str(req.get("repo_name") or ""))
    bundle = common.validate_target(str(req.get("bundle") or ""))
    gc_gb = int(req.get("disk_cache_max_gb") or DEFAULT_DISK_CACHE_MAX_GB)
    if gc_gb < 1 or gc_gb > MAX_DISK_CACHE_GB:
        raise ValueError(f"invalid disk_cache_max_gb {gc_gb}")
    verify_nofetch = bool(req.get("verify_nofetch"))
    do_install = bool(req.get("install"))

    work_dir = common._resolve_home_rel(f".cache/talos-remote-build/{repo_name}", "repo_name")
    if not os.path.isdir(work_dir):
        return {"ok": False, "error": f"synced workspace not found at {work_dir}"}
    home = os.path.realpath(os.path.expanduser("~"))
    cache_dir = os.path.join(home, ".cache", "talos-bazel-disk")
    os.makedirs(cache_dir, exist_ok=True)
    env = common._with_brew_path()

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
        prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
        deploy_sh = str(req.get("deploy_sh") or "")
        if not deploy_sh or not os.path.isfile(deploy_sh):
            return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
        # Re-check gate right before install (warm-up/graph-check still run before the link flip).
        port = int(req.get("studio_port", DEFAULT_STUDIO_PORT))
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
        cq = common.run_cmd(["bazel", "cquery", "--config=release", "--output=files", bundle],
                            timeout=CQUERY_TIMEOUT_S, env=env, cwd=work_dir)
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
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    argv = ["bash", deploy_sh, "rollback", "--prefix", prefix]
    if req.get("no_warm_up"):
        argv.append("--no-warm-up")
    p = subprocess.run(argv, env=common._with_brew_path())
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"deploy.sh rollback failed (exit {p.returncode})",
    }


def verb_logs(req: Dict[str, Any]) -> Dict[str, Any]:
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    deploy_sh = str(req.get("deploy_sh") or "")
    if not deploy_sh or not os.path.isfile(deploy_sh):
        return {"ok": False, "error": f"deploy.sh not found at {deploy_sh!r}"}
    argv = ["bash", deploy_sh, "logs", "--prefix", prefix]
    session = req.get("session")
    if session is not None and session != "":
        argv.extend(["--session", common.validate_session_id(str(session))])
    node = req.get("node")
    if node is not None and node != "":
        argv.extend(["--node", common.validate_node_name(str(node))])
    tail = req.get("tail")
    if tail is not None:
        if isinstance(tail, bool) or not isinstance(tail, int) or not (1 <= tail <= common.MAX_LOG_TAIL_LINES):
            raise ValueError(f"invalid tail count {tail!r}")
        argv.extend(["--tail", str(tail)])
    p = common.run_cmd(argv, timeout=LOGS_TIMEOUT_S, env=common._with_brew_path())
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "output": p.stdout,
        "error": "" if p.returncode == 0 else ((p.stderr or p.stdout).strip() or f"deploy.sh logs failed (exit {p.returncode})"),
    }


def verb_list_sessions(req: Dict[str, Any]) -> Dict[str, Any]:
    """List session directories under `<prefix>/logs` oldest-first by recorded start time."""
    prefix = common.validate_prefix(req.get("prefix") or "/opt/talos")
    logs_dir = os.path.join(prefix, "logs")
    if os.path.islink(logs_dir):
        return {"ok": False, "error": f"refusing symlinked logs directory {logs_dir}"}
    if not os.path.isdir(logs_dir):
        return {"ok": True, "logs_dir": logs_dir, "sessions": []}
    rows: List[Tuple[int, str, bool]] = []
    for entry in os.scandir(logs_dir):
        if not entry.is_dir(follow_symlinks=False):
            continue
        if not common.SAFE_ID_RE.match(entry.name) or ".." in entry.name:
            continue
        manifest = None
        mpath = os.path.join(entry.path, "manifest.json")
        if os.path.isfile(mpath) and not os.path.islink(mpath):
            try:
                with open(mpath, encoding="utf-8") as fh:
                    parsed = json.load(fh)
                if isinstance(parsed, dict):
                    manifest = parsed
            except (OSError, ValueError):
                manifest = None
        start = manifest.get("start_wall_ns") if manifest else None
        if isinstance(start, int) and not isinstance(start, bool) and start > 0:
            start_ns = start
        else:
            start_ns = entry.stat(follow_symlinks=False).st_mtime_ns
        rows.append((start_ns, entry.name, manifest is not None))
    rows.sort(key=lambda r: (r[0], r[1]))
    return {
        "ok": True,
        "logs_dir": logs_dir,
        "sessions": [
            {"id": name, "start_wall_ns": start_ns, "has_manifest": has_m}
            for start_ns, name, has_m in rows
        ],
    }


def verb_qualify(req: Dict[str, Any]) -> Dict[str, Any]:
    """Run tools/mac_qualify.sh from a real synced talOS checkout."""
    talos_abs = common._resolve_home_rel(str(req.get("talos_rel") or ".cache/talos-remote-build/talos"), "talos_rel")
    qualify_sh = os.path.join(talos_abs, "tools", "mac_qualify.sh")
    if not os.path.isfile(qualify_sh):
        return {"ok": False, "error": f"mac_qualify.sh not found in synced talOS checkout at {talos_abs}"}
    env = common._with_brew_path()
    p = subprocess.run(["bash", qualify_sh], cwd=talos_abs, env=env)
    return {
        "ok": p.returncode == 0,
        "returncode": p.returncode,
        "error": "" if p.returncode == 0 else f"mac_qualify.sh failed (exit {p.returncode})",
    }
