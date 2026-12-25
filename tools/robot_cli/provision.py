"""`robot provision` verb: preflight, build-host setup, hardening, and static network.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import os
import secrets
import subprocess
import sys
import time
from typing import List

from . import config, systemcore, transport, workspace

APPLY_TIMEOUT_S = 300.0
APPLY_NETWORK_TIMEOUT_S = 60.0
CONFIRM_NETWORK_TIMEOUT_S = 15.0
CONFIRM_DEADLINE_S = 35.0
CONFIRM_RETRY_INTERVAL_S = 1.0
ROLLBACK_TIMEOUT_S = 45
TX_ID_BYTES = 12


def cmd_provision(args: argparse.Namespace, repo_dir: str) -> int:
    role = "companion" if getattr(args, "companion", False) else "main_processor"
    host_label = "Companion" if role == "companion" else "Main processor"
    cfg = config.resolve_config(repo_dir, host_override=args.host, role=role)
    is_sc_cfg = systemcore.is_systemcore_config(cfg)
    cfg["address"], disc_note = systemcore.resolve_host_address(
        cfg, args.host, bool(args.dry_run)
    )
    if disc_note and not args.dry_run:
        config.say(f"discover: {disc_note}")
    if is_sc_cfg and not cfg["ssh_user"] and "@" not in cfg["address"]:
        cfg["ssh_user"] = systemcore.SYSTEMCORE_DEFAULT_USER
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, role, "address", f"{host_label} IP or SSH host",
            "<host>", config.validate_host,
        )
    build_host = bool(args.build_host or cfg["build_host"])
    if build_host and cfg["platform"] == "systemcore":
        config.fail(
            "SystemCore does not support --build-host; "
            "cross-compile bundles from your workstation via ./robot deploy"
        )
        return 1
    do_network = bool(args.network)
    if do_network and not (cfg["static_ip"] or cfg["hostname"]):
        config.fail(f"--network requires an IPv4 [{role}].address and/or hostname in deploy.toml")
        return 1
    if do_network and cfg["static_ip"]:
        config._check_local_subnet_reachable(cfg["static_ip"], cfg["mask"])
    target = config._ssh_target(cfg)

    plan = [
        f"Target {host_label.lower()}: {target} (prefix {cfg['prefix']})",
    ]
    if disc_note and args.dry_run:
        plan.append(f"Discovery: {disc_note}")
    plan.append("Stage 0: constant-command preflight (OS, arch, SystemCore/macOS probes)")
    if build_host:
        plan.append("Stage 1 [user TTY, streaming]: install build toolchain via tools/setup.sh --yes")
    plan.append(
        "Stage 2 [sudo]: append SSH public key, harden power/OS/storage"
        + (" + disable competition radios" if args.radios_off else "")
    )
    if build_host and cfg["bundle"]:
        plan.append(f"Stage 3 [streaming]: warm Bazel cache and verify offline `--nofetch` build of {cfg['bundle']}")
    if do_network:
        plan.append(
            f"Stage 4 [sudo apply + non-root confirm, {ROLLBACK_TIMEOUT_S}s auto-rollback]: set {cfg['interface']} "
            f"{cfg['static_ip'] or '(unchanged)'} / {cfg['mask']}"
            + (f" gw {cfg['router']}" if cfg["router"] else "")
            + (f", hostname={cfg['hostname']}" if cfg["hostname"] else "")
        )
    if args.write_ssh_config:
        plan.append("Write ~/.ssh/config.d/talos-<hostname>.conf snippet")
    config.say(config._bold("Plan:"))
    for step in plan:
        config.say(f"  - {step}")

    if args.dry_run:
        config.say("dry-run complete: no changes made to laptop or main processor")
        return 0

    with systemcore.open_host_ssh(cfg, target, dry_run=False) as ssh:
        s0 = ssh.stage0_probe()
        sc_tag = " [SystemCore]" if s0.get("systemcore") else ""
        config.say(
            f"connected: {s0['os']} {s0['arch']}{sc_tag}"
            + (f" macOS {s0.get('macos_version', '')}" if s0["os"] == "Darwin" else "")
        )
        if build_host and s0.get("systemcore"):
            config.fail(
                "SystemCore does not support --build-host; "
                "cross-compile bundles from your workstation via ./robot deploy"
            )
            return 1

        if s0["os"] == "Darwin":
            manual_items: List[str] = []
            if s0.get("filevault") and s0["filevault"] != "FileVault is Off.":
                manual_items.append(
                    f"FileVault is '{s0['filevault']}': turn off in System Settings > Privacy & Security > FileVault, "
                    "wait for decryption, reboot, then run the same command again."
                )
            if not s0["clt_ok"]:
                config.say("Xcode Command Line Tools are not installed (macOS /usr/bin/python3 stub cannot run yet).")
                if args.yes or config.confirm_action(
                    "Attempt headless Command Line Tools install via softwareupdate (needs internet + sudo)?"
                ):
                    clt_script = (
                        "f=/tmp/.com.apple.dt.CommandLineTools.installondemand.in-progress; "
                        "[ ! -L \"$f\" ] || exit 1; "
                        "touch \"$f\" && "
                        "pkg=$(softwareupdate -l 2>/dev/null | awk -F'* ' '/Command Line Tools/{print $2}' | sed 's/^Label: //' | tail -n 1) && "
                        "[ -n \"$pkg\" ] && softwareupdate -i \"$pkg\" --verbose; "
                        "rc=$?; [ ! -L \"$f\" ] && rm -f \"$f\"; exit $rc"
                    )
                    tty = ["-tt"] if sys.stdin.isatty() else []
                    sudo_argv = (["sudo"] if sys.stdin.isatty() else ["sudo", "-n"]) + ["sh", "-c", clt_script]
                    p = subprocess.run(
                        ["ssh"] + tty + ssh.ssh_opts() + ["--", target, transport._quote_remote_argv(sudo_argv)]
                    )
                    if p.returncode != 0:
                        config.fail("headless CLT install failed; run `xcode-select --install` on the Mini, then run the same command again")
                        return 1
                else:
                    config.fail("run `xcode-select --install` on the Mini, then run the same command again")
                    return 1
            if manual_items:
                config.warn("Manual macOS steps still required (cannot be bypassed by script):")
                for m in manual_items:
                    config.warn("  * " + m)

        # Stage 1: build-host toolchain in the user's own TTY session (streams live;
        # Homebrew needs non-root user + own sudo -v, and must run before SoftwareUpdate off).
        if build_host:
            config.say("installing/checking build toolchain via tools/setup.sh (user session)...")
            bh_res = ssh.call_agent(
                "setup-build-host",
                {},
                use_sudo=False,
                need_setup_sh=True,
                timeout=None,
                tty_if_interactive=True,
            )
            if not bh_res.get("ok"):
                config.fail(bh_res.get("error") or "tools/setup.sh failed")
                return 1

        key_path, pubkey = workspace._find_local_ssh_pubkey()
        if key_path:
            config.say(f"using existing SSH public key {key_path}")

        eff_user, _ = config._split_user_host(target, cfg["ssh_user"])
        apply_req = {
            "prefix": cfg["prefix"],
            "user": eff_user,
            "ip": cfg["static_ip"] if do_network else "",
            "mask": cfg["mask"],
            "router": cfg["router"] if do_network else "",
            "interface": cfg["interface"],
            "hostname": cfg["hostname"] if do_network else "",
            "competition_radios_off": bool(args.radios_off),
            "build_host": build_host,
            "check_cameras": bool(args.cameras),
            "studio_port": cfg["studio_port"],
            "ssh_public_key": pubkey,
            "ssh_connection": s0.get("ssh_connection", ""),
        }
        res = ssh.call_agent("apply", apply_req, use_sudo=True, need_setup_sh=build_host, timeout=APPLY_TIMEOUT_S)
        config._print_probe_items(res.get("items", []))
        for err in res.get("errors", []):
            config.fail(err)

        # Stage 3: verify offline pit build if --build-host and bundle known (streams live).
        if build_host and cfg["bundle"] and not res.get("errors"):
            repo_abs = os.path.realpath(repo_dir)
            siblings = workspace.discover_sibling_deps(repo_abs)
            workspace._ensure_studio_web_built(
                repo_abs,
                siblings,
                no_studio=bool(cfg["no_studio_bundle"] and cfg["bundle"] == cfg["no_studio_bundle"]),
            )
            config.say(f"warming Bazel cache and proving offline `--nofetch` build of {cfg['bundle']} on {target}")
            workspace._sync_workspace_for_remote_build(ssh, repo_dir)
            repo_name = os.path.basename(repo_abs)
            bres = ssh.call_agent("remote-build", {
                "repo_name": repo_name,
                "bundle": cfg["bundle"],
                "disk_cache_max_gb": cfg["disk_cache_max_gb"],
                "verify_nofetch": True,
                "install": False,
            }, use_sudo=False, timeout=None)
            if not bres.get("ok"):
                config.fail(f"offline --nofetch verification build failed: {bres.get('error', 'unknown error')}")
                return 1
            config.say("verified offline `--nofetch` bundle build succeeded")

        # Stage 4: transactional static Ethernet + hostname ONLY when explicitly requested via --network.
        if do_network and s0["os"] == "Darwin" and (cfg["static_ip"] or cfg["hostname"]):
            tx_id = secrets.token_hex(TX_ID_BYTES)
            apply_delay_s = int(os.environ.get("TALOS_TEST_APPLY_DELAY_S", "2"))
            net_req = {
                "user": eff_user,
                "interface": cfg["interface"],
                "ip": cfg["static_ip"],
                "mask": cfg["mask"],
                "router": cfg["router"],
                "hostname": cfg["hostname"],
                "tx_id": tx_id,
                "rollback_timeout_s": ROLLBACK_TIMEOUT_S,
                "apply_delay_s": apply_delay_s,
            }
            config.say(f"applying transactional network change (auto-reverts in {ROLLBACK_TIMEOUT_S}s unless confirmed)...")
            nres = ssh.call_agent("apply-network", net_req, use_sudo=True, timeout=APPLY_NETWORK_TIMEOUT_S)
            if not nres.get("ok"):
                config.fail(f"network change failed: {nres.get('error')}")
                return 1
            if nres.get("changed"):
                # Close old ControlMaster cleanly while the previous Ethernet IP is still alive
                # (the detached _commit-network helper applies the new IP after apply_delay_s).
                ssh.close()
                if apply_delay_s > 0:
                    time.sleep(apply_delay_s)
                if cfg["static_ip"]:
                    new_target = f"{eff_user}@{cfg['static_ip']}" if eff_user else cfg["static_ip"]
                else:
                    new_target = target
                config.say(f"reconnecting to {new_target} to confirm network transaction {tx_id} (no sudo required)...")
                confirmed = False
                last_err = "no response before deadline"
                deadline = time.monotonic() + CONFIRM_DEADLINE_S
                while time.monotonic() < deadline:
                    try:
                        with systemcore.open_host_ssh(cfg, new_target) as ssh2:
                            cres = ssh2.call_agent("confirm-network", {
                                "tx_id": tx_id,
                                "user": eff_user,
                                "interface": cfg["interface"],
                                "ip": cfg["static_ip"],
                                "hostname": cfg["hostname"],
                            }, use_sudo=False, timeout=CONFIRM_NETWORK_TIMEOUT_S)
                            if cres.get("ok") and cres.get("confirmed"):
                                confirmed = True
                                config.say(f"confirmed static network on {new_target}: {cres.get('actual')}")
                                break
                            last_err = str(cres.get("error") or cres)
                    except Exception as exc:
                        last_err = str(exc)
                    time.sleep(CONFIRM_RETRY_INTERVAL_S)
                if not confirmed:
                    config.fail(
                        f"could not confirm network at {new_target} ({last_err}); "
                        f"main processor will auto-revert in <= {ROLLBACK_TIMEOUT_S}s"
                    )
                    return 1
        elif do_network and s0["os"] != "Darwin":
            config.warn("--network static Ethernet configuration is not managed on Linux yet")

        if cfg["hostname"] and (cfg["static_ip"] or cfg["address"]):
            workspace._write_or_print_ssh_stanza(
                cfg["hostname"], cfg["static_ip"] or cfg["address"],
                eff_user, bool(args.write_ssh_config),
            )

        if not res.get("ok"):
            config.fail("provisioning finished with failing check(s) above; resolve them and run the same command again")
            return 1
        config.say(f"main processor {target} provisioned and all required checks passed")
        return 0
