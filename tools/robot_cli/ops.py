"""Operational and local dev verbs: `status`, `check`, `rollback`, `logs`, `fetch`, `clean`, `sim`, `review`.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import ipaddress
import os
import shutil
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple

from . import config, deploy_ui, systemcore, transport, web_prebuilt, workspace

RESTART_TIMEOUT_S = 180.0
VERIFY_TIMEOUT_S = 20
VERIFY_RPC_TIMEOUT_S = 60.0
LOGS_TIMEOUT_S = 60.0
BYTES_PER_MIB = 1024.0 * 1024.0
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16
DEFAULT_LOCAL_LOG_DIR = (
    os.path.join(tempfile.gettempdir(), "talos_logs")
    if os.name == "nt"
    else "/tmp/talos_logs"
)
DEFAULT_REVIEW_PORT = 5805
DEFAULT_THEIA_PORT = 5806
TAILSCALE_IP_TIMEOUT_S = 1.0


def _host_role(args: argparse.Namespace) -> str:
    return "companion" if getattr(args, "companion", False) else "main_processor"


def _selected_roles(args: argparse.Namespace, repo_dir: str) -> List[str]:
    use_all = bool(getattr(args, "all_hosts", False))
    use_companion = bool(getattr(args, "companion", False))
    if use_all and use_companion:
        raise ValueError("--all and --companion cannot be combined")
    if use_all:
        if getattr(args, "host", None):
            raise ValueError("--all cannot be combined with an explicit host override")
        raw, toml_path = config.load_deploy_toml(repo_dir)
        if "companion" not in raw:
            raise ValueError(f"--all requires a [companion] section in {toml_path}")
        return list(config.HOST_ROLES)
    return ["companion" if use_companion else "main_processor"]


def _resolve_target(
    cfg: Dict[str, Any],
    host_override: Optional[str],
    role: str,
    host_label: str,
    *,
    dry_run: bool = False,
) -> Tuple[str, bool]:
    is_sc_cfg = systemcore.is_systemcore_config(cfg)
    if is_sc_cfg and "studio_port" not in cfg["raw"].get(role, {}):
        cfg["studio_port"] = systemcore.SYSTEMCORE_DEFAULT_STUDIO_PORT
    cfg["address"], disc_note = systemcore.resolve_host_address(
        cfg, host_override, dry_run
    )
    if disc_note:
        config.say(f"discover: {disc_note}")
    if is_sc_cfg and not cfg["ssh_user"] and "@" not in cfg["address"]:
        cfg["ssh_user"] = systemcore.SYSTEMCORE_DEFAULT_USER
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, role, "address", f"{host_label} IP or SSH host",
            "<host>", config.validate_host,
        )
    return config._ssh_target(cfg), is_sc_cfg


def _status_one(args: argparse.Namespace, repo_dir: str, role: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    host_label = "Companion" if role == "companion" else "Main processor"
    target, is_sc_cfg = _resolve_target(
        cfg, args.host, role, host_label, dry_run=bool(args.dry_run)
    )
    if args.dry_run:
        config.say(
            f"[dry-run] would read {host_label.lower()} service, live manifest, "
            f"protocol version, and boot-check on {target}"
        )
        return 0
    with systemcore.open_host_ssh(cfg, target) as ssh:
        s0 = ssh.stage0_probe()
        sc_live = is_sc_cfg or bool(s0.get("systemcore"))
        sc_tag = " [SystemCore]" if sc_live else ""
        config.say(f"host:     {target} ({s0['os']} {s0['arch']}{sc_tag})")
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
                    f"gateway={tel.get('mismatched_protocol_version_id')}); fix: redeploy matching bundle"
                )
        bc = res.get("boot_check") or {}
        config.say(f"boot:     {'ok' if bc.get('ok') else 'FAIL'}")
        if sc_live:
            health = deploy_ui.probe_systemcore_health(
                ssh, cfg["prefix"], str(lm.get("session_id") or "")
            )
            h_rows, h_notices = deploy_ui.format_health_rows(health)
            for key, val, _tone in h_rows:
                config.say(f"{key.lower() + ':':<10}{val}")
            for notice in h_notices:
                config.warn(notice)
        return 0 if bc.get("ok") else 1


def cmd_status(args: argparse.Namespace, repo_dir: str) -> int:
    roles = _selected_roles(args, repo_dir)
    rc = 0
    for role in roles:
        if len(roles) > 1:
            config.say(config._bold(f"=== {role} ==="))
        one_rc = _status_one(args, repo_dir, role)
        if one_rc != 0:
            rc = one_rc
    return rc


def _check_one(args: argparse.Namespace, repo_dir: str, role: str) -> int:
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    host_label = "Companion" if role == "companion" else "Main processor"
    target, _ = _resolve_target(cfg, args.host, role, host_label, dry_run=False)
    with systemcore.open_host_ssh(cfg, target) as ssh:
        s0 = ssh.stage0_probe()
        sc_tag = " [SystemCore]" if s0.get("systemcore") else ""
        config.say(f"auditing {target} ({s0['os']} {s0['arch']}{sc_tag}, read-only)")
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


def cmd_check(args: argparse.Namespace, repo_dir: str) -> int:
    roles = _selected_roles(args, repo_dir)
    rc = 0
    for role in roles:
        if len(roles) > 1:
            config.say(config._bold(f"=== {role} ==="))
        one_rc = _check_one(args, repo_dir, role)
        if one_rc != 0:
            rc = one_rc
    return rc


def cmd_rollback(args: argparse.Namespace, repo_dir: str) -> int:
    role = _host_role(args)
    host_label = "Companion" if role == "companion" else "Main processor"
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    target, _ = _resolve_target(
        cfg, args.host, role, host_label, dry_run=bool(args.dry_run)
    )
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

    with systemcore.open_host_ssh(cfg, target) as ssh:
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

        use_user_agent = str(gate.get("service_domain") or "").startswith("gui/")
        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": "restart",
            "user_agent": use_user_agent,
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=(not use_user_agent), timeout=RESTART_TIMEOUT_S)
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

    role = _host_role(args)
    host_label = "Companion" if role == "companion" else "Main processor"
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    target, _ = _resolve_target(
        cfg, args.host, role, host_label, dry_run=bool(args.dry_run)
    )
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
    with systemcore.open_host_ssh(cfg, target) as ssh:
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

    role = _host_role(args)
    host_label = "Companion" if role == "companion" else "Main processor"
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    target, _ = _resolve_target(
        cfg, args.host, role, host_label, dry_run=bool(args.dry_run)
    )
    # Resolve relative paths against BUILD_WORKING_DIRECTORY under `bazel run`.
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    dest = args.dest if os.path.isabs(args.dest) else os.path.normpath(os.path.join(base_cwd, args.dest))
    if count is None:
        if not args.dry_run:
            os.makedirs(dest, exist_ok=True)
        with systemcore.open_host_ssh(cfg, target, dry_run=args.dry_run) as ssh:
            config.say(f"fetching sessions from {target}:{cfg['prefix']}/logs/ -> {dest}")
            if not args.dry_run and shutil.which("rsync") is None:
                ssh.download_dir(f"{cfg['prefix']}/logs", dest)
            else:
                ssh.rsync_cmd(["-a", "--", f"{target}:{cfg['prefix']}/logs/", dest + "/"])
        return 0

    if args.dry_run:
        scope = "latest session" if count == 1 else f"newest {count} session(s)"
        config.say(f"[dry-run] would fetch {scope} from {target}:{cfg['prefix']}/logs/ -> {dest}")
        return 0

    os.makedirs(dest, exist_ok=True)
    with systemcore.open_host_ssh(cfg, target, dry_run=False) as ssh:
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
            if shutil.which("rsync") is None:
                ssh.download_dir(f"{cfg['prefix']}/logs/{sid}", sub_dest)
            else:
                ssh.rsync_cmd(["-a", "--", f"{target}:{cfg['prefix']}/logs/{sid}/", sub_dest + "/"])
    return 0


def cmd_clean(args: argparse.Namespace, repo_dir: str) -> int:
    role = _host_role(args)
    if bool(getattr(args, "systemcore", False)):
        return systemcore.cleanup_systemcore(args, repo_dir, role=role)
    host_label = "Companion" if role == "companion" else "Main processor"
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    target, _ = _resolve_target(cfg, args.host, role, host_label, dry_run=False)
    with systemcore.open_host_ssh(cfg, target) as ssh:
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


def _detect_tailscale_ipv4() -> Optional[str]:
    try:
        res = subprocess.run(
            ["tailscale", "ip", "-4"],
            capture_output=True,
            text=True,
            timeout=TAILSCALE_IP_TIMEOUT_S,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if res.returncode != 0:
        return None
    for line in (res.stdout or "").splitlines():
        cand = line.strip()
        if not cand:
            continue
        try:
            ipaddress.IPv4Address(cand)
            return cand
        except ValueError:
            continue
    return None


_THEIA_SUBMODULE_DIRS = ("theia", "vision")


def _find_theia_web_dir(repo_abs: str) -> Optional[str]:
    for sub in _THEIA_SUBMODULE_DIRS:
        web_dir = os.path.join(repo_abs, sub, "web")
        if os.path.isfile(os.path.join(web_dir, "package.json")):
            return web_dir
    return None


def _has_theia_vision(repo_abs: str) -> bool:
    if _find_theia_web_dir(repo_abs) is not None:
        return True
    for name in _THEIA_SUBMODULE_DIRS:
        if os.path.isfile(
            os.path.join(
                repo_abs,
                "main_processor",
                "configuration",
                "subsystems",
                f"{name}.toml",
            )
        ) or os.path.isfile(os.path.join(repo_abs, "subsystems", f"{name}.toml")):
            return True
    return False


def _ensure_theia_web_built(vision_web_dir: str) -> None:
    if web_prebuilt.theia_dist_is_current(vision_web_dir):
        return
    if web_prebuilt.fetch_theia_web(vision_web_dir):
        sub_name = os.path.basename(os.path.dirname(vision_web_dir))
        config.say(f"Theia vision UI ready from prebuilt cache ({sub_name}/web/dist)")
        return
    pnpm = shutil.which("pnpm")
    if not pnpm:
        raise RuntimeError(
            "Theia web UI dist is missing, no prebuilt bundle was available, "
            "and `pnpm` was not found on PATH "
            "(install pnpm via `robot setup` or run `robot sim --headless`)"
        )
    sub_name = os.path.basename(os.path.dirname(vision_web_dir))
    config.say(f"building Theia vision UI ({sub_name}/web/dist)...")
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


def cmd_sim(args: argparse.Namespace, repo_dir: str) -> int:
    repo_abs = os.path.realpath(repo_dir)
    siblings = workspace.discover_sibling_deps(repo_abs)
    headless = bool(getattr(args, "headless", False))
    no_studio = bool(getattr(args, "no_studio", False))
    if not headless and not no_studio:
        workspace._ensure_studio_web_built(repo_abs, siblings, no_studio=False)

    theia_web_dir = _find_theia_web_dir(repo_abs)
    if not headless and theia_web_dir is not None:
        _ensure_theia_web_built(theia_web_dir)

    extra = list(getattr(args, "extra_args", []) or [])
    if extra and extra[0] == "--":
        extra = extra[1:]

    sim_args: List[str] = []
    if not headless:
        if "--start-studio-bridge" not in extra:
            sim_args.append("--start-studio-bridge")
        ts_ip = _detect_tailscale_ipv4()
        studio_port = config.DEFAULT_STUDIO_PORT
        if ts_ip:
            config.say(
                f"Studio: http://localhost:{studio_port} | http://{ts_ip}:{studio_port} "
                f"(driver view: http://localhost:{studio_port}/drive | http://{ts_ip}:{studio_port}/drive)"
            )
        else:
            config.say(
                f"Studio: http://localhost:{studio_port} "
                f"(driver view: http://localhost:{studio_port}/drive)"
            )
        if _has_theia_vision(repo_abs):
            if ts_ip:
                config.say(
                    f"Theia:  http://localhost:{DEFAULT_THEIA_PORT} | http://{ts_ip}:{DEFAULT_THEIA_PORT}"
                )
            else:
                config.say(f"Theia:  http://localhost:{DEFAULT_THEIA_PORT}")
    sim_args.extend(extra)

    # Share the default fastbuild (-O1 C++, -O2 MuJoCo C) cache with
    # `bazel test --config=fast //...` so alternating tests and sim does not
    # discard Bazel's analysis cache or recompile @talos/@mujoco twice.
    # Pass `--opt` when -O3 profiling is explicitly desired.
    use_opt = bool(getattr(args, "opt", False))
    bazel_exe = workspace.resolve_bazel_exe()
    cmd = [bazel_exe, "run"] + (["--config=opt"] if use_opt else []) + ["//:sim"]
    if sim_args:
        cmd.append("--")
        cmd.extend(sim_args)
    p = subprocess.run(cmd, cwd=repo_abs)
    return p.returncode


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

    cmd = [workspace.resolve_bazel_exe(), "run", "//studio/review:studio_review", "--", "--library", library_dir]
    if port is not None:
        cmd.extend(["--port", str(port)])
    display_port = port if port is not None else DEFAULT_REVIEW_PORT
    config.say(f"Studio review: http://localhost:{display_port} (library: {library_dir})")
    p = subprocess.run(cmd, cwd=talos_dir)
    return p.returncode
