"""`robot deploy` verb: main-processor bundle deployment.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import os
import platform
import secrets
import subprocess
import sys
from typing import Any, Dict

from . import config, ops, systemcore, transport, workspace

STAGE_TOKEN_BYTES = 6
RESTART_TIMEOUT_S = 180.0
VERIFY_TIMEOUT_S = 20
VERIFY_RPC_TIMEOUT_S = 60.0
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16


def _deploy_one(args: argparse.Namespace, repo_dir: str, role: str) -> int:
    cleanup = bool(getattr(args, "cleanup", False))
    build_only = bool(getattr(args, "build_only", False))
    yes_flag = bool(getattr(args, "yes", False))
    explicit_sc = bool(getattr(args, "systemcore", False))

    if yes_flag and not cleanup:
        config.fail("--yes is only valid with --cleanup")
        return 2
    if cleanup and (build_only or args.no_restart or args.enable_boot or args.no_studio or args.target is not None):
        config.fail("--cleanup cannot be combined with --build-only, --no-restart, --enable-boot, --no-studio, or --target")
        return 2
    if cleanup:
        return systemcore.cleanup_systemcore(args, repo_dir, role=role)

    if args.enable_boot and args.no_restart:
        config.fail("--enable-boot loads and starts the boot service and cannot be combined with --no-restart")
        return 2
    cfg = config.resolve_config(
        repo_dir, host_override=args.host,
        target_override=args.target, no_studio=args.no_studio,
        role=role,
    )
    if build_only or systemcore.is_systemcore_config(cfg, explicit_flag=explicit_sc):
        return systemcore.deploy_systemcore(args, repo_dir, role=role)

    host_label = "Companion" if role == "companion" else "Main processor"
    bundle_sec = "companion" if role == "companion" else "bundles"
    bundle_key = "bundle" if role == "companion" else "default"
    cfg["address"], disc_note = systemcore.resolve_host_address(
        cfg, args.host, bool(args.dry_run)
    )
    if disc_note and not args.dry_run:
        config.say(f"discover: {disc_note}")
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, role, "address", f"{host_label} IP or SSH host",
            "<host>", config.validate_host,
        )
    if not cfg["bundle"]:
        cfg["bundle"] = config.require_fact(
            cfg, bundle_sec, bundle_key, "Bazel bundle target (e.g. //main_processor:robot_bundle_studio)",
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
    declared_sc = (cfg["platform"] == "systemcore")
    declared_mac_companion = (role == "companion" and cfg["platform"] == "macos")

    with systemcore.open_host_ssh(cfg, target, dry_run=args.dry_run) as ssh:
        if args.dry_run:
            if declared_sc and args.mode == "remote-build":
                config.fail(
                    "SystemCore does not support --mode remote-build; "
                    "use --mode push (cross-compiles locally with --config=systemcore)"
                )
                return 1
            if declared_sc:
                mode_desc = "cross-compile push (--config=systemcore)"
            elif args.mode != "auto":
                mode_desc = args.mode
            else:
                mode_desc = f"auto (push if remote matches {local_os}/{local_arch} or is SystemCore, else remote-build)"
            config.say(config._bold(f"Plan ({role}):"))
            config.say(f"  - Target: {target} (prefix {cfg['prefix']})")
            if disc_note:
                config.say(f"  - Discovery: {disc_note}")
            config.say(f"  - Mode: {mode_desc}, bundle: {cfg['bundle']}")
            config.say("  - Pre-flight enabled-robot safety gate (blocks build & symlink flip if enabled)")
            config.say("  - Build + remote tools/deploy.sh install (warm-up + graph check + atomic flip)")
            if not args.no_restart:
                if declared_mac_companion:
                    config.say(
                        "  - [no sudo] Aqua LaunchAgent "
                        + ("enable-boot" if args.enable_boot else "enable-boot/restart")
                        + " + live manifest verification"
                    )
                else:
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

        if declared_sc and not (s0["os"] == "Linux" and s0["arch"] in ("aarch64", "arm64")):
            config.fail(
                f"{role}.platform = 'systemcore' requires a Linux aarch64 target, "
                f"but {target} reported {s0['os']} {s0['arch']}"
            )
            return 1
        is_systemcore = declared_sc or (cfg["platform"] == "auto" and bool(s0.get("systemcore")))

        mode = args.mode
        if is_systemcore and mode == "remote-build":
            config.fail(
                "SystemCore is an embedded controller and does not support --mode remote-build; "
                "use --mode push (cross-compiles locally with --config=systemcore)"
            )
            return 1
        if mode == "auto":
            if is_systemcore or (local_os == s0["os"] and local_arch == s0["arch"]):
                mode = "push"
            else:
                mode = "remote-build"

        bazel_configs = ["--config=release"] + (["--config=systemcore"] if is_systemcore else [])
        plat_tag = " [SystemCore]" if is_systemcore else ""
        mode_tag = "push (--config=systemcore)" if (mode == "push" and is_systemcore) else mode

        is_mac_user_agent = (s0["os"] == "Darwin" and role == "companion")
        config.say(config._bold(f"Plan ({role}):"))
        config.say(f"  - Target: {target} ({s0['os']} {s0['arch']}{plat_tag}, prefix {cfg['prefix']})")
        config.say(f"  - Mode: {mode_tag}, bundle: {cfg['bundle']}")
        if not args.no_restart:
            if is_mac_user_agent:
                config.say(
                    "  - [no sudo] Aqua LaunchAgent "
                    + ("enable-boot" if args.enable_boot else "enable-boot/restart")
                    + " + live manifest verification"
                )
            else:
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
        if role == "companion":
            theia_web_dir = ops._find_theia_web_dir(repo_abs)
            if theia_web_dir is not None:
                ops._ensure_theia_web_built(theia_web_dir)

        if mode == "push":
            cfg_str = " ".join(bazel_configs)
            config.say(f"building {cfg['bundle']} locally ({cfg_str})")
            bazel_exe = workspace.resolve_bazel_exe()
            p = subprocess.run([bazel_exe, "build"] + bazel_configs + [cfg["bundle"]], cwd=repo_abs)
            if p.returncode != 0:
                config.fail("local bazel build failed")
                return 1
            cq = subprocess.run(
                [bazel_exe, "cquery"] + bazel_configs + ["--output=files", cfg["bundle"]],
                cwd=repo_abs, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            )
            rel_out = cq.stdout.splitlines()[0].strip() if cq.stdout.strip() else ""
            bundle_dir = os.path.join(repo_abs, rel_out) if rel_out else ""
            if not (bundle_dir and os.path.isfile(os.path.join(bundle_dir, "run.sh"))
                    and os.path.isfile(os.path.join(bundle_dir, "launcher"))):
                config.fail(f"built target {cfg['bundle']} produced no valid bundle at {bundle_dir!r}")
                return 1
            workspace.verify_launcher_binary(os.path.join(bundle_dir, "launcher"), s0["os"], s0["arch"])
            if is_systemcore:
                systemcore.verify_systemcore_bundle(bundle_dir)
            stage_rel = f".cache/talos-remote-build/stage_{secrets.token_hex(STAGE_TOKEN_BYTES)}"
            ssh.run_const(["mkdir", "-p", stage_rel], check=True)
            config.say(f"uploading bundle -> {target}:{stage_rel}")
            ssh.upload_dir(bundle_dir, stage_rel, chmod_u_w=is_systemcore)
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

        # Atomic safety gate + restart (or enable-boot), then live session verification.
        # macOS companions run as a user-session Aqua LaunchAgent (zero sudo, camera TCC works).
        eff_user, _ = config._split_user_host(target, cfg["ssh_user"])
        use_user_agent = (
            s0["os"] == "Darwin"
            and (
                role == "companion"
                or str(gate.get("service_domain") or "").startswith("gui/")
            )
        )
        if use_user_agent:
            action = "enable-boot" if (args.enable_boot or not gate.get("service_loaded")) else "restart"
        else:
            action = "enable-boot" if args.enable_boot else "restart"
        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": action,
            "user": eff_user,
            "user_agent": use_user_agent,
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=(not use_user_agent), timeout=RESTART_TIMEOUT_S)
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


def cmd_deploy(args: argparse.Namespace, repo_dir: str) -> int:
    use_all = bool(getattr(args, "all_hosts", False))
    use_companion = bool(getattr(args, "companion", False))
    if use_all and use_companion:
        raise ValueError("--all and --companion cannot be combined")
    if use_all:
        if args.host or args.target:
            raise ValueError("--all cannot be combined with an explicit host or --target override")
        raw, toml_path = config.load_deploy_toml(repo_dir)
        if "companion" not in raw:
            raise ValueError(f"--all requires a [companion] section in {toml_path}")
        for role in config.HOST_ROLES:
            config.say(config._bold(f"=== {role} ==="))
            rc = _deploy_one(args, repo_dir, role)
            if rc != 0:
                return rc
        return 0
    return _deploy_one(args, repo_dir, "companion" if use_companion else "main_processor")
