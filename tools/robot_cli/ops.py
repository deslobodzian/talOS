"""Operational and local dev verbs: `status`, `check`, `rollback`, `logs`, `fetch`, `clean`, `sim`, `review`.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional

from . import config, transport, workspace

RESTART_TIMEOUT_S = 180.0
VERIFY_TIMEOUT_S = 20
VERIFY_RPC_TIMEOUT_S = 60.0
LOGS_TIMEOUT_S = 60.0
BYTES_PER_MIB = 1024.0 * 1024.0
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16
DEFAULT_LOCAL_LOG_DIR = "/tmp/talos_logs"
DEFAULT_REVIEW_PORT = 5805
DEFAULT_THEIA_PORT = 5806
DEFAULT_THEIA_NT4_PORT = 5810
DEFAULT_THEIA_SIM_POSE_TOPIC = "/vision/sim/robot_pose"
THEIA_START_TIMEOUT_S = 5.0
THEIA_STOP_GRACE_S = 3.0


def cmd_status(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    if args.dry_run:
        config.say(
            f"[dry-run] would read main-processor service, live manifest, "
            f"protocol version, and boot-check on {target}"
        )
        return 0
    with transport.SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        config.say(f"host:     {target} ({s0['os']} {s0['arch']})")
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            config.warn("Xcode Command Line Tools missing; run `./robot provision`")
            return 1
        res = ssh.call_agent("probe", {
            "prefix": cfg["prefix"],
            "user": cfg["ssh_user"],
            "studio_port": cfg["studio_port"],
            "interface": cfg["interface"],
            "ip": cfg["static_ip"],
            "mask": cfg["mask"],
            "router": cfg["router"],
            "hostname": cfg["hostname"],
        }, use_sudo=False)
        rt = res.get("runtime", {})
        svc = rt.get("service", {})
        bm = rt.get("bundle_manifest", {})
        lm = rt.get("live_manifest") or {}
        tel = rt.get("telemetry") or {}
        config.say(f"current:  {svc.get('current') or '(none)'}")
        if svc.get("previous"):
            config.say(f"previous: {svc.get('previous')}")
        config.say(f"service:  state={svc.get('state')} pid={svc.get('pid') or '-'}")
        if bm.get("config_sha256"):
            config.say(
                f"bundle:   config_sha256={str(bm['config_sha256'])[:SHA_DISPLAY_LEN]} "
                f"revision={str(bm.get('git_revision') or 'unstamped')[:REV_DISPLAY_LEN]}"
            )
        if lm:
            config.say(
                f"live:     session={lm.get('session_id')} "
                f"config_sha256={str(lm.get('config_sha256') or '')[:SHA_DISPLAY_LEN]}"
            )
        if tel:
            config.say(
                f"robot:    enabled={tel.get('enabled')} "
                f"telemetry_age_ms={tel.get('age_ms')} protocol={tel.get('protocol_version_id')}"
            )
            if tel.get("protocol_mismatch") in (1, True, "1"):
                config.warn(
                    f"PROTOCOL MISMATCH (main processor={tel.get('protocol_version_id')}, "
                    f"RoboRIO={tel.get('mismatched_protocol_version_id')}); fix: ./robot deploy --rio"
                )
        bc = res.get("boot_check") or {}
        config.say(f"boot:     {'ok' if bc.get('ok') else 'FAIL'}")
        return 0 if bc.get("ok") else 1


def cmd_check(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    with transport.SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        config.say(f"auditing {target} ({s0['os']} {s0['arch']}, read-only)")
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            config.fail("Xcode Command Line Tools missing; fix: ./robot provision")
            return 1
        need_setup = bool(args.build_host or cfg["build_host"])
        res = ssh.call_agent("probe", {
            "prefix": cfg["prefix"],
            "user": cfg["ssh_user"],
            "studio_port": cfg["studio_port"],
            "interface": cfg["interface"],
            "ip": cfg["static_ip"],
            "mask": cfg["mask"],
            "router": cfg["router"],
            "hostname": cfg["hostname"],
            "competition_radios_off": bool(args.radios_off),
            "check_cameras": bool(args.cameras),
            "build_host": need_setup,
        }, use_sudo=False, need_setup_sh=need_setup)
        config._print_probe_items(res.get("items", []))
        if args.qualify:
            if s0["os"] != "Darwin":
                config.warn("--qualify runs tools/mac_qualify.sh (macOS only)")
            else:
                repo_abs = os.path.realpath(repo_dir)
                siblings = workspace.discover_sibling_deps(repo_abs)
                talos_dir = workspace._find_talos_dir(repo_abs, siblings, require_qualify=True)
                if not talos_dir:
                    config.fail("--qualify requires a local talOS checkout containing tools/mac_qualify.sh")
                    return 1
                talos_rel = ".cache/talos-remote-build/talos"
                ssh.run_const(["mkdir", "-p", ".cache/talos-remote-build"], check=True)
                excludes = list(workspace.RSYNC_WORKSPACE_EXCLUDES)
                config.say(f"syncing talOS checkout for qualification -> {target}:{talos_rel}")
                ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", talos_dir + "/", f"{target}:{talos_rel}/"])
                qres = ssh.call_agent(
                    "qualify",
                    {"talos_rel": talos_rel},
                    use_sudo=False,
                    timeout=None,
                    tty_if_interactive=True,
                )
                if not qres.get("ok"):
                    config.fail(qres.get("error") or "mac_qualify.sh failed")
                    return 1
        if res.get("ok"):
            config.say("all required checks passed")
            return 0
        config.fail("one or more required checks failed (see fix lines above)")
        return 1


def cmd_rollback(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    config.say(config._bold("Plan (rollback):"))
    config.say(f"  - Target: {target} (prefix {cfg['prefix']})")
    config.say("  - Pre-flight enabled-robot safety gate BEFORE swapping current/previous")
    if args.no_restart:
        config.say("  - remote deploy.sh rollback (--no-restart: boot service untouched)")
    else:
        config.say("  - remote deploy.sh rollback + [sudo] atomic gate + service restart + live verify")
    if args.dry_run:
        config.say("dry-run complete: no changes made")
        return 0

    with transport.SshSession(target) as ssh:
        pre_res = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "action": "none",
            "force": True,
            "allow_unknown_enabled": True,
        }, use_sudo=False)
        gate = pre_res.get("gate", {})
        purpose = "rollback (--no-restart)" if args.no_restart else "rollback"
        if not config._handle_gate_verdict(gate, args.force, args.allow_unknown_enabled, purpose):
            return 1
        allow_unknown_confirmed = (args.allow_unknown_enabled or gate.get("classification") == "UNKNOWN_ENABLED")

        rb_res = ssh.call_agent("rollback", {
            "prefix": cfg["prefix"],
            "no_warm_up": bool(args.no_warm_up),
        }, use_sudo=False, timeout=None)
        if not rb_res.get("ok"):
            config.fail(rb_res.get("error") or "remote deploy.sh rollback failed")
            return 1

        if args.no_restart:
            config.say(f"rolled back {cfg['prefix']}/current (--no-restart: boot service untouched)")
            return 0

        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": "restart",
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=True, timeout=RESTART_TIMEOUT_S)
        if not rres.get("ok"):
            config.fail(f"restart after rollback refused or failed: {rres.get('error') or rres.get('gate')}")
            return 1
        if rres.get("action_taken") == "not_loaded":
            config.warn(
                "boot service is not loaded yet; rolled back current — "
                "run `./robot deploy --enable-boot` to start on boot"
            )
            return 0

        vres = ssh.call_agent("verify-session", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "timeout_s": VERIFY_TIMEOUT_S,
            "pre_session_id": gate.get("session_id", ""),
            "pre_start_wall_ns": gate.get("start_wall_ns", 0),
        }, use_sudo=False, timeout=VERIFY_RPC_TIMEOUT_S)
        if not vres.get("ok"):
            config.fail(vres.get("error", "live verification after rollback failed"))
            return 1
        config.say(
            f"service running rolled-back bundle {vres.get('bundle')}, session {vres.get('session_id')}, "
            f"config_sha256 {vres.get('config_sha256', '')[:SHA_DISPLAY_LEN]} matches"
        )
        return 0


def cmd_logs(args: argparse.Namespace, repo_dir: str) -> int:
    node = getattr(args, "node", None)
    session = getattr(args, "session", None)
    tail = getattr(args, "tail", None)
    if node is not None:
        node = config.validate_node_name(node)
    if session is not None:
        session = config.validate_session_id(session)
    if tail is not None:
        if isinstance(tail, bool) or not isinstance(tail, int) or not (1 <= tail <= config.MAX_LOG_TAIL_LINES):
            raise ValueError(f"invalid --tail count {tail!r}: must be between 1 and {config.MAX_LOG_TAIL_LINES}")
    elif node is not None:
        tail = config.DEFAULT_LOG_TAIL_LINES

    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    if args.dry_run:
        parts: List[str] = []
        if session is not None:
            parts.append(f"--session {session}")
        if node is not None:
            parts.append(f"--node {node}")
        if tail is not None:
            parts.append(f"--tail {tail}")
        extra = f" ({' '.join(parts)})" if parts else ""
        config.say(f"[dry-run] would read session logs under {target}:{cfg['prefix']}/logs via deploy.sh logs{extra}")
        return 0
    req: Dict[str, Any] = {"prefix": cfg["prefix"]}
    if session is not None:
        req["session"] = session
    if node is not None:
        req["node"] = node
    if tail is not None:
        req["tail"] = tail
    with transport.SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            config.fail("Command Line Tools missing on target; run `./robot provision` first")
            return 1
        lres = ssh.call_agent("logs", req, use_sudo=False, timeout=LOGS_TIMEOUT_S)
        if lres.get("output"):
            sys.stdout.write(str(lres["output"]))
            sys.stdout.flush()
        if not lres.get("ok"):
            config.fail(str(lres.get("error") or "remote deploy.sh logs failed"))
            return int(lres.get("returncode") or 1)
        return 0


def cmd_fetch(args: argparse.Namespace, repo_dir: str) -> int:
    latest = bool(getattr(args, "latest", False))
    last_n = getattr(args, "last", None)
    if latest and last_n is not None:
        raise ValueError("--latest and --last cannot be combined")
    if last_n is not None and (isinstance(last_n, bool) or last_n < 1):
        raise ValueError(f"invalid --last count {last_n!r}: must be >= 1")
    count = 1 if latest else last_n

    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    # Resolve relative paths against BUILD_WORKING_DIRECTORY under `bazel run`.
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    dest = args.dest if os.path.isabs(args.dest) else os.path.normpath(os.path.join(base_cwd, args.dest))
    if count is None:
        if not args.dry_run:
            os.makedirs(dest, exist_ok=True)
        with transport.SshSession(target, dry_run=args.dry_run) as ssh:
            config.say(f"fetching sessions from {target}:{cfg['prefix']}/logs/ -> {dest}")
            ssh.rsync_cmd(["-a", "--", f"{target}:{cfg['prefix']}/logs/", dest + "/"])
        return 0

    if args.dry_run:
        scope = "latest session" if count == 1 else f"newest {count} session(s)"
        config.say(f"[dry-run] would fetch {scope} from {target}:{cfg['prefix']}/logs/ -> {dest}")
        return 0

    os.makedirs(dest, exist_ok=True)
    with transport.SshSession(target, dry_run=False) as ssh:
        s0 = ssh.stage0_probe()
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            config.fail("Command Line Tools missing on target; run `./robot provision` first")
            return 1
        sres = ssh.call_agent("list-sessions", {"prefix": cfg["prefix"]}, use_sudo=False, timeout=LOGS_TIMEOUT_S)
        if not sres.get("ok"):
            config.fail(str(sres.get("error") or "failed to list remote sessions"))
            return 1
        sessions = sres.get("sessions") or []
        if not sessions:
            config.fail(f"no session directories at {target}:{cfg['prefix']}/logs")
            return 1
        chosen = sessions[-count:]
        for item in chosen:
            sid = config.validate_session_id(str(item.get("id") or ""))
            sub_dest = os.path.join(dest, sid)
            os.makedirs(sub_dest, exist_ok=True)
            config.say(f"fetching session {sid} from {target}:{cfg['prefix']}/logs/{sid}/ -> {sub_dest}")
            ssh.rsync_cmd(["-a", "--", f"{target}:{cfg['prefix']}/logs/{sid}/", sub_dest + "/"])
    return 0


def cmd_clean(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    target = config._ssh_target(cfg)
    with transport.SshSession(target) as ssh:
        preview = ssh.call_agent("clean", {
            "prefix": cfg["prefix"],
            "keep": args.keep,
            "apply": False,
        }, use_sudo=False)
        if not preview.get("ok"):
            config.fail(preview.get("error", "clean preview failed"))
            return 1
        bundles = preview.get("prunable_bundles", [])
        caches = preview.get("cache_targets", [])
        total_mb = preview.get("total_bytes", 0) / BYTES_PER_MIB
        if not bundles and not caches:
            config.say("nothing to clean (logs are always preserved)")
            return 0
        config.say(
            config._bold(
                f"Clean preview ({total_mb:.1f} MiB total; logs at {preview.get('logs_preserved')} are preserved):"
            )
        )
        for b in bundles:
            config.say(
                f"  bundle (deploy.sh prune --keep {args.keep}): "
                f"{b['path']} ({b['bytes'] / BYTES_PER_MIB:.1f} MiB)"
            )
        for c in caches:
            config.say(f"  cache:  {c['path']} ({c['bytes'] / BYTES_PER_MIB:.1f} MiB)")
        if args.dry_run:
            config.say("dry-run complete: nothing deleted")
            return 0
        if not args.yes and not config.confirm_action(
            f"Remove {len(bundles)} old bundle(s) and {len(caches)} cache path(s)?"
        ):
            config.say("cancelled; nothing deleted")
            return 1
        res = ssh.call_agent("clean", {
            "prefix": cfg["prefix"],
            "keep": args.keep,
            "apply": True,
        }, use_sudo=False)
        if not res.get("ok"):
            config.fail(res.get("error", "clean failed"))
            return 1
        config.say(
            f"removed {len(res.get('removed', []))} item(s) ({total_mb:.1f} MiB); "
            f"logs preserved at {res.get('logs_preserved')}"
        )
        return 0


def _discover_theia_sim(repo_abs: str) -> Optional[Dict[str, Any]]:
    vision_server_build = os.path.join(repo_abs, "vision", "server", "BUILD.bazel")
    bridge_build = os.path.join(repo_abs, "tools", "theia_sim", "BUILD")
    if not (os.path.isfile(vision_server_build) and os.path.isfile(bridge_build)):
        return None

    cfg_path = os.path.join(repo_abs, "tools", "theia_sim", "sim_config.json")
    config_path: Optional[str] = cfg_path if os.path.isfile(cfg_path) else None
    demo_cameras = 4
    if config_path is not None:
        try:
            with open(config_path, encoding="utf-8") as fh:
                parsed = json.load(fh)
            cams = parsed.get("cameras")
            if isinstance(cams, list) and cams:
                demo_cameras = max(1, min(4, len(cams)))
        except (OSError, ValueError):
            pass

    layout_path: Optional[str] = None
    mujoco_dir = os.path.join(repo_abs, "main_processor", "configuration", "mujoco")
    if os.path.isdir(mujoco_dir):
        candidates = sorted(
            fn for fn in os.listdir(mujoco_dir) if fn.endswith("-welded.json")
        )
        if not candidates:
            candidates = sorted(
                fn for fn in os.listdir(mujoco_dir) if fn.endswith(".json")
            )
        if candidates:
            layout_path = os.path.join(mujoco_dir, candidates[0])

    web_dir = os.path.join(repo_abs, "vision", "web")
    vision_web_dir = (
        web_dir if os.path.isfile(os.path.join(web_dir, "package.json")) else None
    )
    return {
        "config_path": config_path,
        "demo_cameras": demo_cameras,
        "layout_path": layout_path,
        "vision_web_dir": vision_web_dir,
    }


def _ensure_theia_web_built(vision_web_dir: str) -> None:
    dist_index = os.path.join(vision_web_dir, "dist", "index.html")
    if os.path.isfile(dist_index):
        return
    pnpm = shutil.which("pnpm")
    if not pnpm:
        raise RuntimeError(
            "Theia web UI dist is missing and `pnpm` was not found on PATH "
            "(install pnpm or run `./robot sim --no-vision`)"
        )
    config.say("building Theia vision UI (vision/web/dist)...")
    if not os.path.isdir(os.path.join(vision_web_dir, "node_modules")):
        inst = subprocess.run([pnpm, "install", "--frozen-lockfile"], cwd=vision_web_dir)
        if inst.returncode != 0:
            raise RuntimeError(
                f"pnpm install failed in {vision_web_dir} (exit {inst.returncode})"
            )
    bld = subprocess.run([pnpm, "build"], cwd=vision_web_dir)
    if bld.returncode != 0:
        raise RuntimeError(
            f"pnpm build failed in {vision_web_dir} (exit {bld.returncode})"
        )


def _resolve_vision_server_bin(repo_abs: str) -> str:
    for rel in (
        os.path.join("bazel-bin", "external", "vision+", "server", "vision_server"),
        os.path.join("bazel-bin", "external", "vision", "server", "vision_server"),
    ):
        cand = os.path.join(repo_abs, rel)
        if os.path.isfile(cand):
            return cand
    raise FileNotFoundError(
        "built Theia vision_server binary not found under bazel-bin/external/vision[+]/server/vision_server"
    )


def _wait_tcp_ready(
    proc: Any, host: str, port: int, timeout_s: float, label: str
) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rc = proc.poll()
        if rc is not None:
            raise RuntimeError(f"{label} exited early with status {rc}")
        try:
            with socket.create_connection((host, port), timeout=0.15):
                return
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"timed out waiting for {label} on {host}:{port}")


def _stop_proc(proc: Any) -> None:
    if proc is None or proc.poll() is not None:
        return
    for sig, wait_s in (
        (signal.SIGINT, THEIA_STOP_GRACE_S),
        (signal.SIGTERM, 2.0),
    ):
        try:
            proc.send_signal(sig)
        except OSError:
            return
        try:
            proc.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            continue
    try:
        proc.kill()
        proc.wait(timeout=2.0)
    except (OSError, subprocess.TimeoutExpired):
        pass


def cmd_sim(args: argparse.Namespace, repo_dir: str) -> int:
    repo_abs = os.path.realpath(repo_dir)
    siblings = workspace.discover_sibling_deps(repo_abs)
    headless = bool(getattr(args, "headless", False))
    no_studio = bool(getattr(args, "no_studio", False))
    no_vision = bool(getattr(args, "no_vision", False))
    if not headless and not no_studio:
        workspace._ensure_studio_web_built(repo_abs, siblings, no_studio=False)

    extra = list(getattr(args, "extra_args", []) or [])
    if extra and extra[0] == "--":
        extra = extra[1:]

    sim_args: List[str] = []
    if not headless:
        if "--start-studio-bridge" not in extra:
            sim_args.append("--start-studio-bridge")
        config.say(
            f"Studio: http://localhost:{config.DEFAULT_STUDIO_PORT} "
            f"(driver view: http://localhost:{config.DEFAULT_STUDIO_PORT}/drive)"
        )
    sim_args.extend(extra)

    theia = None if (headless or no_vision) else _discover_theia_sim(repo_abs)
    if theia is None:
        cmd = ["bazel", "run", "//:sim"]
        if sim_args:
            cmd.append("--")
            cmd.extend(sim_args)
        p = subprocess.run(cmd, cwd=repo_abs)
        return p.returncode

    if theia["vision_web_dir"]:
        _ensure_theia_web_built(theia["vision_web_dir"])

    build_cmd = [
        "bazel",
        "build",
        "//:sim",
        "@vision//server:vision_server",
        "//tools/theia_sim:pose_bridge",
    ]
    bld = subprocess.run(build_cmd, cwd=repo_abs)
    if bld.returncode != 0:
        return bld.returncode

    sim_bin = os.path.join(repo_abs, "bazel-bin", "sim")
    bridge_bin = os.path.join(repo_abs, "bazel-bin", "tools", "theia_sim", "pose_bridge")
    vision_bin = _resolve_vision_server_bin(repo_abs)

    tmp_cfg_path: Optional[str] = None
    bridge_proc: Any = None
    vision_proc: Any = None
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(_signum: int, _frame: Any) -> None:
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        if theia["config_path"]:
            with tempfile.NamedTemporaryFile(
                prefix="theia_sim_cfg_", suffix=".json", delete=False
            ) as tf:
                tmp_cfg_path = tf.name
            shutil.copyfile(theia["config_path"], tmp_cfg_path)

        bridge_cmd = [
            bridge_bin,
            "--nt-port",
            str(DEFAULT_THEIA_NT4_PORT),
            "--telemetry-port",
            str(config.DEFAULT_STUDIO_PORT),
            "--sim-pose-topic",
            DEFAULT_THEIA_SIM_POSE_TOPIC,
        ]
        bridge_proc = subprocess.Popen(
            bridge_cmd, cwd=repo_abs, start_new_session=True
        )
        _wait_tcp_ready(
            bridge_proc, "127.0.0.1", DEFAULT_THEIA_NT4_PORT, THEIA_START_TIMEOUT_S,
            "theia pose_bridge",
        )

        vision_cmd = [
            vision_bin,
            "--sim",
            "--demo-cameras",
            str(theia["demo_cameras"]),
            "--port",
            str(DEFAULT_THEIA_PORT),
            "--nt-host",
            "127.0.0.1",
            "--nt-port",
            str(DEFAULT_THEIA_NT4_PORT),
            "--sim-pose-topic",
            DEFAULT_THEIA_SIM_POSE_TOPIC,
        ]
        if theia["vision_web_dir"]:
            vision_cmd.extend(["--web-dir", os.path.join(theia["vision_web_dir"], "dist")])
        if theia["layout_path"]:
            vision_cmd.extend(["--layout", theia["layout_path"]])
        if tmp_cfg_path:
            vision_cmd.extend(["--config", tmp_cfg_path])

        vision_proc = subprocess.Popen(
            vision_cmd, cwd=repo_abs, start_new_session=True
        )
        _wait_tcp_ready(
            vision_proc, "127.0.0.1", DEFAULT_THEIA_PORT, THEIA_START_TIMEOUT_S,
            "theia vision_server",
        )
        config.say(
            f"Theia:  http://localhost:{DEFAULT_THEIA_PORT} "
            f"(vision sim <- talOS pose via NT4 :{DEFAULT_THEIA_NT4_PORT})"
        )

        sim_env = dict(os.environ)
        sim_env["BUILD_WORKSPACE_DIRECTORY"] = repo_abs
        try:
            p = subprocess.run([sim_bin] + sim_args, cwd=repo_abs, env=sim_env)
            return p.returncode
        except KeyboardInterrupt:
            return 130
        except SystemExit as exc:
            return int(exc.code) if isinstance(exc.code, int) else 143
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        _stop_proc(vision_proc)
        _stop_proc(bridge_proc)
        if tmp_cfg_path and os.path.exists(tmp_cfg_path):
            try:
                os.unlink(tmp_cfg_path)
            except OSError:
                pass


def cmd_review(args: argparse.Namespace, repo_dir: str) -> int:
    port = getattr(args, "port", None)
    if port is not None:
        if isinstance(port, bool) or not isinstance(port, int) or not (1 <= port <= config.MAX_TCP_PORT):
            raise ValueError(f"invalid --port {port!r}: must be an integer in [1, {config.MAX_TCP_PORT}]")

    repo_abs = os.path.realpath(repo_dir)
    siblings = workspace.discover_sibling_deps(repo_abs)
    talos_dir = workspace._find_talos_dir(repo_abs, siblings)
    if not talos_dir:
        raise RuntimeError(
            "could not locate local talOS checkout containing //studio/review:studio_review"
        )

    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    raw_dir = getattr(args, "dir", None)
    if raw_dir:
        library_dir = raw_dir if os.path.isabs(raw_dir) else os.path.normpath(os.path.join(base_cwd, raw_dir))
    else:
        local_logs = os.path.normpath(os.path.join(base_cwd, "logs"))
        library_dir = local_logs if os.path.isdir(local_logs) else DEFAULT_LOCAL_LOG_DIR
    library_dir = os.path.abspath(library_dir)

    cmd = ["bazel", "run", "//studio/review:studio_review", "--", "--library", library_dir]
    if port is not None:
        cmd.extend(["--port", str(port)])
    display_port = port if port is not None else DEFAULT_REVIEW_PORT
    config.say(f"Studio review: http://localhost:{display_port} (library: {library_dir})")
    p = subprocess.run(cmd, cwd=talos_dir)
    return p.returncode
