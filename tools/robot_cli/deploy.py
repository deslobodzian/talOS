"""`robot deploy` verb: RoboRIO (--rio) and main-processor bundle deployment.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import os
import platform
import secrets
import subprocess
import sys
from typing import Any, Dict

from . import config, transport, workspace

STAGE_TOKEN_BYTES = 6
RESTART_TIMEOUT_S = 180.0
VERIFY_TIMEOUT_S = 20
VERIFY_RPC_TIMEOUT_S = 60.0
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16


def _cmd_deploy_rio(args: argparse.Namespace, repo_dir: str, cfg: Dict[str, Any]) -> int:
    team = cfg["team"]
    if team is None:
        team = config.require_fact(
            cfg, "robot", "team", "FRC team number (1..25599)",
            "deploy.toml [robot].team", lambda s: config.validate_team(int(s)),
        )
    # Companion IPv4 must be explicitly stated (either CLI host IPv4 or deploy.toml IPv4), never silently derived.
    _, bare_override = config._split_user_host(args.host or "")
    companion = bare_override if (bare_override and config.is_ipv4_literal(bare_override)) else cfg["static_ip"]
    if not companion:
        if cfg["address"] and not config.is_ipv4_literal(config._split_user_host(cfg["address"])[1]):
            config.fail(
                f"deploy --rio requires an explicit IPv4 companion address (got {cfg['address']!r}); "
                "set an IPv4 [main_processor].address in deploy.toml or pass an IPv4 host argument"
            )
            return 1
        companion = config.require_fact(
            cfg, "main_processor", "address", "Main processor IPv4 address for -Pcompanion",
            "deploy.toml [main_processor].address", config.validate_ipv4_host,
        )
    config.validate_ipv4_host(companion, "companion")
    if not cfg["address"]:
        cfg["address"] = companion
    target = config._ssh_target(cfg)
    repo_abs = os.path.realpath(repo_dir)
    gradlew_target = f"{workspace.talos_bazel_prefix(repo_abs)}//controller_processor/rio:gradlew"
    cmd = [
        "bazel", "run", gradlew_target, "--",
        "deploy", f"-Pcompanion={companion}", f"-PteamNumber={team}",
    ]
    config.say(config._bold("Plan (RoboRIO):"))
    config.say(f"  - Pre-flight enabled-robot safety gate on {target} (prefix {cfg['prefix']})")
    config.say(f"  - {' '.join(cmd)}")
    if args.dry_run:
        config.say("dry-run complete: RoboRIO untouched")
        return 0
    try:
        with transport.SshSession(target) as ssh:
            s0 = ssh.stage0_probe()
            if s0["os"] == "Darwin" and not s0["clt_ok"]:
                gate: Dict[str, Any] = {
                    "classification": "UNKNOWN_ENABLED",
                    "code": "NO_CLT",
                    "detail": "Xcode Command Line Tools missing on main processor",
                }
            else:
                pre_res = ssh.call_agent("gate-and-restart", {
                    "prefix": cfg["prefix"],
                    "studio_port": cfg["studio_port"],
                    "action": "none",
                    "force": True,
                    "allow_unknown_enabled": True,
                }, use_sudo=False)
                if not pre_res.get("ok") or not isinstance(pre_res.get("gate"), dict):
                    gate = {
                        "classification": "REFUSED",
                        "code": "GATE_ERROR",
                        "detail": str(pre_res.get("error") or "safety gate probe failed"),
                    }
                else:
                    gate = pre_res["gate"]
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        gate = {
            "classification": "UNKNOWN_ENABLED",
            "code": "HOST_UNREACHABLE",
            "detail": str(exc),
        }
    if not config._handle_gate_verdict(gate, args.force, args.allow_unknown_enabled, "RoboRIO deploy"):
        return 1
    p = subprocess.run(cmd, cwd=repo_dir)
    if p.returncode != 0:
        config.fail(f"RoboRIO deploy failed (exit {p.returncode})")
        return p.returncode
    config.say(f"RoboRIO program deployed (team={team}, companion={companion})")
    return 0


def cmd_deploy(args: argparse.Namespace, repo_dir: str) -> int:
    if args.enable_boot and args.no_restart:
        config.fail("--enable-boot loads and starts the boot service and cannot be combined with --no-restart")
        return 2
    cfg = config.resolve_config(
        repo_dir, host_override=args.host,
        target_override=args.target, no_studio=args.no_studio,
    )
    if args.rio:
        return _cmd_deploy_rio(args, repo_dir, cfg)

    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, "main_processor", "address", "Main processor IP or SSH host",
            "<host>", config.validate_host,
        )
    if not cfg["bundle"]:
        cfg["bundle"] = config.require_fact(
            cfg, "bundles", "default", "Bazel bundle target (e.g. //main_processor:robot_bundle_studio)",
            "--target", config.validate_target,
        )

    repo_abs = os.path.realpath(repo_dir)
    if not (os.path.isfile(os.path.join(repo_abs, "MODULE.bazel"))
            or os.path.isfile(os.path.join(repo_abs, "WORKSPACE"))):
        config.fail(f"not a Bazel workspace: {repo_abs}")
        return 1

    siblings = workspace.discover_sibling_deps(repo_abs)
    ignore_dirty = {"deploy.toml"} if cfg.get("updated_toml") else set()
    workspace.check_git_clean(repo_abs, args.allow_dirty, ignore_paths=ignore_dirty)
    for s in siblings:
        workspace.check_git_clean(s, args.allow_dirty)

    target = config._ssh_target(cfg)
    local_os, local_arch = platform.system(), platform.machine()

    with transport.SshSession(target, dry_run=args.dry_run) as ssh:
        if args.dry_run:
            mode_desc = (
                args.mode
                if args.mode != "auto"
                else f"auto (push if remote matches {local_os}/{local_arch}, else remote-build)"
            )
            config.say(config._bold("Plan:"))
            config.say(f"  - Target: {target} (prefix {cfg['prefix']})")
            config.say(f"  - Mode: {mode_desc}, bundle: {cfg['bundle']}")
            config.say("  - Pre-flight enabled-robot safety gate (blocks build & symlink flip if enabled)")
            config.say("  - Build + remote tools/deploy.sh install (warm-up + graph check + atomic flip)")
            if not args.no_restart:
                config.say(
                    "  - [sudo] atomic post-auth safety gate + "
                    + ("enable-boot" if args.enable_boot else "service restart")
                    + " + live manifest verification"
                )
            config.say("dry-run complete: no changes made")
            return 0

        s0 = ssh.stage0_probe()
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            config.fail("Command Line Tools missing on target; run `./robot provision` first")
            return 1

        mode = args.mode
        if mode == "auto":
            mode = "push" if (local_os == s0["os"] and local_arch == s0["arch"]) else "remote-build"

        config.say(config._bold("Plan:"))
        config.say(f"  - Target: {target} ({s0['os']} {s0['arch']}, prefix {cfg['prefix']})")
        config.say(f"  - Mode: {mode}, bundle: {cfg['bundle']}")
        if not args.no_restart:
            config.say(
                "  - [sudo] atomic enabled-robot gate + "
                + ("deploy.sh enable-boot" if args.enable_boot else "service restart")
                + " + live manifest verification"
            )

        # Pre-flight safety gate BEFORE remote-build CPU load or any current/previous flip
        # (including --no-restart, which still flips current/previous).
        pre_res = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "action": "none",
            "force": True,
            "allow_unknown_enabled": True,
        }, use_sudo=False)
        gate = pre_res.get("gate", {})
        purpose = (
            "remote build + deploy"
            if mode == "remote-build"
            else ("deploy (--no-restart)" if args.no_restart else "deploy")
        )
        if not config._handle_gate_verdict(gate, args.force, args.allow_unknown_enabled, purpose):
            return 1
        allow_unknown_confirmed = (args.allow_unknown_enabled or gate.get("classification") == "UNKNOWN_ENABLED")

        # Optional local Studio page build when bundle expects studio_web.
        is_no_studio = bool(args.no_studio) or bool(cfg["no_studio_bundle"] and cfg["bundle"] == cfg["no_studio_bundle"])
        workspace._ensure_studio_web_built(repo_abs, siblings, no_studio=is_no_studio)

        if mode == "push":
            config.say(f"building {cfg['bundle']} locally (--config=release)")
            p = subprocess.run(["bazel", "build", "--config=release", cfg["bundle"]], cwd=repo_abs)
            if p.returncode != 0:
                config.fail("local bazel build failed")
                return 1
            cq = subprocess.run(["bazel", "cquery", "--config=release", "--output=files", cfg["bundle"]],
                                cwd=repo_abs, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            rel_out = cq.stdout.splitlines()[0].strip() if cq.stdout.strip() else ""
            bundle_dir = os.path.join(repo_abs, rel_out) if rel_out else ""
            if not (bundle_dir and os.path.isfile(os.path.join(bundle_dir, "run.sh"))
                    and os.path.isfile(os.path.join(bundle_dir, "launcher"))):
                config.fail(f"built target {cfg['bundle']} produced no valid bundle at {bundle_dir!r}")
                return 1
            workspace.verify_launcher_binary(os.path.join(bundle_dir, "launcher"), s0["os"], s0["arch"])
            stage_rel = f".cache/talos-remote-build/stage_{secrets.token_hex(STAGE_TOKEN_BYTES)}"
            ssh.run_const(["mkdir", "-p", stage_rel], check=True)
            config.say(f"uploading bundle -> {target}:{stage_rel}")
            ssh.rsync_cmd(["-a", "--delete", "--", bundle_dir + "/", f"{target}:{stage_rel}/"])
            ires = ssh.call_agent("install", {
                "prefix": cfg["prefix"],
                "stage_rel": stage_rel,
                "no_warm_up": bool(args.no_warm_up),
                "cleanup_stage": True,
                "studio_port": cfg["studio_port"],
                "hint_bundle": gate.get("running_bundle", ""),
                "force": bool(args.force),
                "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False, timeout=None)
            if not ires.get("ok"):
                config.fail(ires.get("error") or "remote deploy.sh install failed")
                return 1
        else:
            workspace._sync_workspace_for_remote_build(ssh, repo_dir)
            repo_name = os.path.basename(repo_abs)
            config.say(f"building {cfg['bundle']} natively on {target} (--config=release)")
            bres = ssh.call_agent("remote-build", {
                "repo_name": repo_name,
                "bundle": cfg["bundle"],
                "disk_cache_max_gb": cfg["disk_cache_max_gb"],
                "verify_nofetch": False,
                "install": True,
                "prefix": cfg["prefix"],
                "no_warm_up": bool(args.no_warm_up),
                "studio_port": cfg["studio_port"],
                "hint_bundle": gate.get("running_bundle", ""),
                "force": bool(args.force),
                "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False, timeout=None)
            if not bres.get("ok"):
                config.fail(bres.get("error") or "remote build/install failed")
                return 1

        if args.no_restart:
            config.say(f"bundle installed at {cfg['prefix']}/current (--no-restart: boot service untouched)")
            return 0

        # Atomic in-sudo safety gate + restart (or enable-boot), then live session verification.
        eff_user, _ = config._split_user_host(target, cfg["ssh_user"])
        action = "enable-boot" if args.enable_boot else "restart"
        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": action,
            "user": eff_user,
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=True, timeout=RESTART_TIMEOUT_S)
        if not rres.get("ok"):
            config.fail(f"restart/enable-boot refused or failed: {rres.get('error') or rres.get('gate')}")
            return 1
        if rres.get("action_taken") == "not_loaded":
            config.warn(
                "boot service is not loaded yet; bundle selected at current — "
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
            config.fail(vres.get("error", "live verification failed"))
            for ln in vres.get("stderr_tail", []):
                sys.stderr.write(f"  | {ln}\n")
            return 1
        rev = (vres.get("git_revision") or "unstamped")[:REV_DISPLAY_LEN]
        config.say(
            f"service running bundle {vres.get('bundle')}, session {vres.get('session_id')}, "
            f"revision {rev}, config_sha256 {vres.get('config_sha256', '')[:SHA_DISPLAY_LEN]} matches"
        )
        return 0
