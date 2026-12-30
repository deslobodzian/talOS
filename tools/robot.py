#!/usr/bin/env python3
"""Universal talOS robot provisioning, deployment, and operations front door.

Invoked from any robot repository via its `./robot` launcher (or directly via
`bazel run @talos//tools:robot -- ...` or `python3 tools/robot.py ...`).
Reads static robot facts from `<repo>/deploy.toml` (outside `robot.toml` so
`config_sha256` never changes) and probes host capabilities automatically.

Verbs:
  provision [host]   Harden main processor, bootstrap SSH key, transactional net
  deploy [host]      Build, gate, install, restart & verify bundle
  status [host]      Read-only main processor, live session & protocol status
  check [host]       Read-only audit with exact fix commands (--qualify runs mac_qualify)
  rollback [host]    Safe pre-gated rollback to previous bundle + live verify
  logs [host]        Inspect remote session logs (--node, --tail, --session)
  fetch <dest> [h]   Fetch remote session directories (--latest, --last N)
  diagnose [dir]     One-command pit triage (nodes, alerts, gaps, crash logs)
  clean [host]       Show sizes and prune old bundles (or --systemcore to restore stock WPILib)
  systemcore-cleanup Remove talOS service/artifacts from SystemCore and restore stock WPILib
  sim [args...]      Run //:sim locally (with Studio unless --headless)
  review [dir]       Open Studio review over recorded sessions (./logs or /tmp/talos_logs)
  auto [dir]         Open the Autonomous & Spatial Path Builder locally (app window)
  controls           Print operator controls map by joystick port and check for collisions
  lint               Run no-Bazel source, link, layer, trace, and commissioning lints
  prepush            Run commissioning check or install git pre-push hook (--install)
  setup              Check/install developer prerequisites and the `robot` CLI package

Implementation is organized into cohesive, acyclic modules under
`tools/robot_cli/`:
- `config.py`: formatting, validators, `deploy.toml` parsing/editing, gate/subnet helpers.
- `transport.py`: SSH ControlMaster session management, OpenSSH fixed-argv quoting, tar fallback.
- `workspace.py`: sibling deps, git clean check, Mach-O/ELF check, rsync, SSH config.
- `deploy_ui.py`: pretty terminal UI cards, spinners, timers, and SystemCore CAN/Phoenix health formatting.
- `systemcore.py`: WPILib SystemCore auto-discovery, cross-compile deploy, handover, and cleanup engine.
- `provision.py`: `provision` verb.
- `deploy.py`: `deploy` verb (SystemCore cross-compile push + companion push/remote-build).
- `ops.py`: `status`, `check`, `rollback`, `logs`, `fetch`, `clean`, `sim`, and `review` verbs.
- `auto.py`: `auto` verb (local `auto_builder` launcher and cross-platform app window).
- `diagnose.py`: `diagnose` verb.
- `controls.py`: `controls` verb (operator controls map and collision detection).

Zero third-party dependencies (stdlib only; hermetic Python 3.11 under Bazel,
compatible with Python 3.9+ when invoked directly).
"""

import argparse
import os
import subprocess
import sys
from typing import List, Optional

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "robot_cli")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools.robot_cli import (
    auto as _auto,
    config as _config,
    controls as _controls,
    deploy as _deploy,
    diagnose as _diagnose,
    lint as _lint,
    ops as _ops,
    prepush as _prepush,
    provision as _provision,
    systemcore as _systemcore,
)


# --- CLI parser --------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="robot", description="Universal talOS provisioning and deployment front door")
    p.add_argument("--repo", default="", help="Robot repository root (defaults to BUILD_WORKSPACE_DIRECTORY or cwd)")
    p.add_argument("--companion", action="store_true", default=False, help="Target [companion] host (e.g. Mac Mini vision) instead of [main_processor]")
    sub = p.add_subparsers(dest="verb", required=True)

    p_prov = sub.add_parser("provision", help="Harden main processor, SSH key, build host, and optional static network")
    p_prov.add_argument("host", nargs="?", default=None, help="Override host address")
    p_prov.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Target [companion] host from deploy.toml")
    p_prov.add_argument("--dry-run", action="store_true")
    p_prov.add_argument("--build-host", action="store_true", help="Install Bazel/C++/Python toolchain via setup.py")
    p_prov.add_argument("--network", action="store_true", help="Apply static Ethernet IP/hostname from deploy.toml (45s rollback)")
    p_prov.add_argument("--radios-off", action="store_true", help="Disable competition radios (Wi-Fi/BT)")
    p_prov.add_argument("--cameras", action="store_true", help="Print camera inventory and TCC reminder")
    p_prov.add_argument("--write-ssh-config", action="store_true", help="Write ~/.ssh/config.d/talos-<host>.conf")
    p_prov.add_argument("--yes", action="store_true", help="Accept non-destructive prompts (e.g. headless CLT)")

    p_dep = sub.add_parser("deploy", help="Build (cross-compiling SystemCore automatically), gate, install, restart and verify bundle")
    p_dep.add_argument("host", nargs="?", default=None, help="Override host address")
    p_dep.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Deploy [companion] host from deploy.toml")
    p_dep.add_argument("--all", dest="all_hosts", action="store_true", help="Deploy both [main_processor] and [companion] hosts")
    p_dep.add_argument("--systemcore", action="store_true", help="Force WPILib SystemCore cross-compile deploy pipeline")
    p_dep.add_argument("--no-studio", action="store_true", help="Use bundles.no_studio target")
    p_dep.add_argument("--target", default=None, help="Override Bazel bundle target")
    p_dep.add_argument("--mode", choices=("auto", "push", "remote-build"), default="auto")
    p_dep.add_argument("--build-only", action="store_true", help="Cross-compile and verify SystemCore ELF binaries without SSH")
    p_dep.add_argument("--enable-boot", action="store_true", help="Enable/update boot service via deploy.sh enable-boot")
    p_dep.add_argument("--no-restart", action="store_true", help="Install bundle without restarting service")
    p_dep.add_argument("--no-warm-up", action="store_true", help="Pass --no-warm-up to deploy.sh install")
    p_dep.add_argument("--no-default-password", action="store_true", help="Disable WPILib SystemCore default password SSH_ASKPASS fallback")
    p_dep.add_argument("--strict-host-key", action="store_true", help="Enforce OpenSSH known_hosts checks on SystemCore")
    p_dep.add_argument("--allow-dirty", action="store_true", help="Allow deploying from dirty working tree")
    p_dep.add_argument("--allow-unknown-enabled", action="store_true", help="Confirm restart when enabled state is unknown")
    p_dep.add_argument("--force", action="store_true", help="Override confirmed ENABLED/STALE/503/UNREACHABLE refusal")
    p_dep.add_argument("--cleanup", "--restore-wpilib", action="store_true", dest="cleanup", help="Remove talOS from SystemCore and restore stock WPILib robot.service")
    p_dep.add_argument("--yes", action="store_true", help="Confirm non-interactive --cleanup")
    p_dep.add_argument("--dry-run", action="store_true")
    p_dep.add_argument("--no-color", action="store_true", help="Disable ANSI colors and animated spinners")

    p_st = sub.add_parser("status", help="Inspect main processor (or companion), live session, protocol version, and boot-check")
    p_st.add_argument("host", nargs="?", default=None)
    p_st.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Inspect [companion] host from deploy.toml")
    p_st.add_argument("--all", dest="all_hosts", action="store_true", help="Inspect both [main_processor] and [companion] hosts")
    p_st.add_argument("--dry-run", action="store_true")

    p_chk = sub.add_parser("check", help="Read-only host audit with exact fix commands")
    p_chk.add_argument("host", nargs="?", default=None)
    p_chk.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Audit [companion] host from deploy.toml")
    p_chk.add_argument("--all", dest="all_hosts", action="store_true", help="Audit both [main_processor] and [companion] hosts")
    p_chk.add_argument("--qualify", action="store_true", help="Also run tools/mac_qualify.sh")
    p_chk.add_argument("--radios-off", action="store_true")
    p_chk.add_argument("--cameras", action="store_true")
    p_chk.add_argument("--build-host", action="store_true")

    p_rb = sub.add_parser("rollback", help="Safe pre-gated rollback to previous bundle + live verify")
    p_rb.add_argument("host", nargs="?", default=None)
    p_rb.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Roll back [companion] host from deploy.toml")
    p_rb.add_argument("--no-restart", action="store_true")
    p_rb.add_argument("--no-warm-up", action="store_true")
    p_rb.add_argument("--allow-unknown-enabled", action="store_true")
    p_rb.add_argument("--force", action="store_true")
    p_rb.add_argument("--dry-run", action="store_true")

    p_logs = sub.add_parser("logs", help="List and summarize remote session logs, or inspect one node's .log")
    p_logs.add_argument("host", nargs="?", default=None)
    p_logs.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Read logs from [companion] host")
    p_logs.add_argument("--node", default=None, help="Print <node>.log from the latest or --session session")
    p_logs.add_argument(
        "--tail",
        nargs="?",
        const=_config.DEFAULT_LOG_TAIL_LINES,
        default=None,
        type=int,
        help=f"Limit output to the last N lines (default: {_config.DEFAULT_LOG_TAIL_LINES} with --node)",
    )
    p_logs.add_argument("--session", default=None, help="Session ID to inspect (defaults to latest session)")
    p_logs.add_argument("--dry-run", action="store_true")

    p_fetch = sub.add_parser("fetch", help="Fetch remote session directories to local destination")
    p_fetch.add_argument("dest", help="Local destination directory")
    p_fetch.add_argument("host", nargs="?", default=None)
    p_fetch.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Fetch logs from [companion] host")
    p_fetch_sel = p_fetch.add_mutually_exclusive_group()
    p_fetch_sel.add_argument("--latest", action="store_true", help="Fetch only the newest session directory")
    p_fetch_sel.add_argument("--last", type=int, default=None, metavar="N", help="Fetch only the newest N sessions")
    p_fetch.add_argument("--dry-run", action="store_true")

    p_diag = sub.add_parser(
        "diagnose",
        help="One-command pit triage: node exit statuses, alerts, hardware gaps, and crashed node logs",
    )
    p_diag.add_argument(
        "session",
        nargs="?",
        default=None,
        help="Local session directory (or 'latest' / omit to fetch latest remote session)",
    )
    p_diag.add_argument("--remote", action="store_true", help="Fetch the latest session from the remote host")
    p_diag.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Fetch/diagnose [companion] host")
    p_diag.add_argument("--host", default=None, help="Override host address when fetching remotely")
    p_diag.add_argument("--dest", default=None, help="Keep fetched remote session in this directory")
    p_diag.add_argument(
        "--full",
        action="store_true",
        help="Also fetch *.tlog and frames/ when diagnosing remotely (slower over pit Wi-Fi)",
    )
    p_diag.add_argument(
        "--tail",
        type=int,
        default=_config.DEFAULT_DIAGNOSE_TAIL_LINES,
        help=f"Lines of each crashed node's .log to print (default: {_config.DEFAULT_DIAGNOSE_TAIL_LINES})",
    )
    p_diag.add_argument("--dry-run", action="store_true")

    p_clean = sub.add_parser("clean", help="Preview sizes and prune old bundles & build caches (or --systemcore to restore stock WPILib)")
    p_clean.add_argument("host", nargs="?", default=None)
    p_clean.add_argument("--companion", action="store_true", default=argparse.SUPPRESS, help="Clean [companion] host")
    p_clean.add_argument("--systemcore", action="store_true", help="Remove talOS from SystemCore and restore stock WPILib robot.service")
    p_clean.add_argument("--keep", type=int, default=3, help="Number of newest bundles to keep (default: 3)")
    p_clean.add_argument("--no-default-password", action="store_true", help="Disable WPILib SystemCore default password SSH_ASKPASS fallback")
    p_clean.add_argument("--strict-host-key", action="store_true", help="Enforce OpenSSH known_hosts checks on SystemCore")
    p_clean.add_argument("--yes", action="store_true")
    p_clean.add_argument("--dry-run", action="store_true")
    p_clean.add_argument("--no-color", action="store_true", help="Disable ANSI colors and animated spinners")

    p_sc_clean = sub.add_parser(
        "systemcore-cleanup",
        aliases=["cleanup-systemcore"],
        help="Remove talOS service/artifacts from SystemCore and restore stock WPILib robot.service",
    )
    p_sc_clean.add_argument("host", nargs="?", default=None)
    p_sc_clean.add_argument("--no-default-password", action="store_true", help="Disable WPILib SystemCore default password SSH_ASKPASS fallback")
    p_sc_clean.add_argument("--strict-host-key", action="store_true", help="Enforce OpenSSH known_hosts checks on SystemCore")
    p_sc_clean.add_argument("--yes", action="store_true")
    p_sc_clean.add_argument("--dry-run", action="store_true")
    p_sc_clean.add_argument("--no-color", action="store_true", help="Disable ANSI colors and animated spinners")

    p_sim = sub.add_parser("sim", help="Run //:sim locally (fetches prebuilt Studio/Theia UIs and starts bridge unless --headless)")
    p_sim.add_argument("--headless", action="store_true", help="Omit --start-studio-bridge and skip Studio/Theia UI builds")
    p_sim.add_argument("--no-studio", action="store_true", help="Skip fetching/rebuilding //studio:web_dist")
    p_sim.add_argument("--opt", action="store_true", help="Build //:sim with --config=opt (-O3) instead of default fastbuild (-O1 C++ / -O2 MuJoCo)")
    p_sim.add_argument("extra_args", nargs=argparse.REMAINDER, help="Extra arguments forwarded to //:sim")

    p_rev = sub.add_parser("review", help="Open Studio review over recorded session logs")
    p_rev.add_argument("dir", nargs="?", default=None, help="Session log library directory (default: ./logs or /tmp/talos_logs)")
    p_rev.add_argument("--port", type=int, default=None, help="HTTP port for studio_review (default: 5805)")

    p_auto = sub.add_parser("auto", help="Open the Autonomous & Spatial Path Builder locally (app window by default)")
    p_auto.add_argument("dir", nargs="?", default=None, help="Robot workspace directory containing robot.toml (defaults to current repo)")
    p_auto.add_argument("--config", default=None, help="Explicit path to robot.toml (overrides workspace discovery)")
    p_auto.add_argument("--demo", action="store_true", help="Start in read-only demo workspace mode (no robot.toml required)")
    p_auto.add_argument(
        "--port",
        type=int,
        default=None,
        help=f"Loopback HTTP port for auto_builder (default: {_auto.DEFAULT_AUTO_PORT}; 0 = ephemeral)",
    )
    p_auto_open = p_auto.add_mutually_exclusive_group()
    p_auto_open.add_argument(
        "--browser",
        action="store_true",
        help="Open in the default web browser tab instead of a standalone app window",
    )
    p_auto_open.add_argument(
        "--no-open",
        action="store_true",
        help="Start the local server without opening a browser or app window",
    )

    p_ctrl = sub.add_parser("controls", help="Print operator controls map grouped by joystick port and detect collisions")
    p_ctrl.add_argument("--config", default=None, help="Path to robot.toml (defaults to deploy.toml bundle or workspace discovery)")

    p_lint = sub.add_parser("lint", help="Run no-Bazel source, link, layer, trace, and commissioning lints")
    p_lint.add_argument("--repo-root", default=None, help="Repository root directory (defaults to git root or cwd)")
    p_lint.add_argument("--base", default=None, help="Git base revision for diff-scoped lints (default: origin/main)")
    p_lint.add_argument("--allowlist", default=None, help="Path to lint_test_time allowlist file")
    p_lint.add_argument("--file-sizes-baseline", default=None, help="Path to check_file_sizes baseline file")
    p_lint.add_argument("--node-matrix-path", action="append", default=[], help="Path(s) to scan for check_node_matrix")
    p_lint.add_argument("--node-matrix-baseline", default=None, help="Path to check_node_matrix baseline file")

    p_pp = sub.add_parser("prepush", help="Run commissioning check on commits or install git pre-push hook")
    p_pp.add_argument("--repo-root", default=None, help="Repository root directory (defaults to git root or cwd)")
    p_pp.add_argument("--base", default=None, help="Git base revision for manual run (default: origin/main)")
    p_pp.add_argument("--install", action="store_true", help="Install pure-Python git pre-push hook")
    p_pp.add_argument("--hook", action="store_true", help="Git pre-push hook entry point (reads pushed refs from stdin)")
    p_pp.add_argument("hook_args", nargs="*", help="Optional [REMOTE [URL]] arguments passed by git pre-push hook")

    p_setup = sub.add_parser("setup", help="Check/install developer prerequisites and install the robot CLI onto PATH")
    p_setup.add_argument("--check", action="store_true", help="Report component status without installing anything")
    p_setup.add_argument("--yes", "-y", action="store_true", help="Accept prompts non-interactively")
    p_setup.add_argument("--no-studio", action="store_true", help="Skip Node 22 + pnpm checks/install")
    p_setup.add_argument("--no-lint", action="store_true", help="Skip clang-format/clang-tidy 18 and buildifier")
    p_setup.add_argument("--no-cli", action="store_true", help="Skip checking/installing talos-cli package")
    p_setup.add_argument("--verify", action="store_true", help="Build launcher + bench nodes and run --describe-only")

    return p


def _parse_args(parser: argparse.ArgumentParser, argv: Optional[List[str]]) -> argparse.Namespace:
    raw = list(sys.argv[1:] if argv is None else argv)
    idx = 0
    while idx < len(raw):
        tok = raw[idx]
        if tok == "--repo":
            idx += 2
            continue
        if tok.startswith("--repo="):
            idx += 1
            continue
        if tok == "--companion":
            idx += 1
            continue
        break
    if idx < len(raw) and raw[idx] == "sim":
        # Parse robot sim's own flags before `--`, preserving all forwarded
        # //:sim arguments (including leading `--flags`) in exact order.
        prefix = raw[:idx + 1]
        sim_flags: List[str] = []
        extra: List[str] = []
        after_sep = False
        for tok in raw[idx + 1:]:
            if after_sep:
                extra.append(tok)
            elif tok == "--":
                after_sep = True
            elif tok in ("--headless", "--no-studio", "--opt", "-h", "--help"):
                sim_flags.append(tok)
            else:
                extra.append(tok)
        args = parser.parse_args(prefix + sim_flags)
        args.extra_args = extra
        return args
    return parser.parse_args(raw)


def _cmd_setup(args: argparse.Namespace, repo_dir: str) -> int:
    from tools import setup as _setup

    own_talos = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    cand = os.path.join(repo_dir, "talos")
    talos_root = cand if os.path.isfile(os.path.join(cand, "pyproject.toml")) else own_talos
    return _setup.SetupRunner(talos_root, args).execute()


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = _parse_args(parser, argv)
    repo_dir = args.repo or os.environ.get("BUILD_WORKSPACE_DIRECTORY") or os.getcwd()
    handlers = {
        "provision": _provision.cmd_provision,
        "deploy": _deploy.cmd_deploy,
        "status": _ops.cmd_status,
        "check": _ops.cmd_check,
        "rollback": _ops.cmd_rollback,
        "logs": _ops.cmd_logs,
        "fetch": _ops.cmd_fetch,
        "diagnose": _diagnose.cmd_diagnose,
        "clean": _ops.cmd_clean,
        "systemcore-cleanup": _systemcore.cleanup_systemcore,
        "cleanup-systemcore": _systemcore.cleanup_systemcore,
        "sim": _ops.cmd_sim,
        "review": _ops.cmd_review,
        "auto": _auto.cmd_auto,
        "controls": _controls.cmd_controls,
        "lint": _lint.cmd_lint,
        "prepush": _prepush.cmd_prepush,
        "setup": _cmd_setup,
    }
    try:
        return handlers[args.verb](args, repo_dir)
    except (ValueError, RuntimeError, FileNotFoundError, subprocess.TimeoutExpired) as exc:
        _config.fail(str(exc))
        return 1
    except KeyboardInterrupt:
        _config.fail("interrupted")
        return 130


if __name__ == "__main__":
    sys.exit(main())
