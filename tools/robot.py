#!/usr/bin/env python3
"""Universal talOS robot provisioning, deployment, and operations front door.

Invoked from any robot repository via its `./robot` launcher (or directly via
`bazel run @talos//tools:robot -- ...` or `python3 tools/robot.py ...`).
Reads static robot facts from `<repo>/deploy.toml` (outside `robot.toml` so
`config_sha256` never changes) and probes host capabilities automatically.

Verbs:
  provision [host]   Harden main processor, bootstrap SSH key, transactional net
  deploy [host]      Build, gate, install, restart & verify (or --rio for RoboRIO)
  status [host]      Read-only main processor, live session & protocol status
  check [host]       Read-only audit with exact fix commands (--qualify runs mac_qualify)
  rollback [host]    Safe pre-gated rollback to previous bundle + live verify
  logs [host]        Inspect remote session logs (--node, --tail, --session)
  fetch <dest> [h]   Fetch remote session directories (--latest, --last N)
  diagnose [dir]     One-command pit triage (nodes, alerts, gaps, crash logs)
  clean [host]       Show sizes and prune old bundles (via deploy.sh) & build caches

Implementation is organized into cohesive, acyclic modules under
`tools/robot_cli/`:
- `config.py`: formatting, validators, `deploy.toml` parsing/editing, gate/subnet helpers.
- `transport.py`: SSH ControlMaster + stdin-framed `python3 -I` remote-agent RPC.
- `workspace.py`: sibling deps, git clean check, Mach-O/ELF check, rsync, SSH config.
- `provision.py`: `provision` verb.
- `deploy.py`: `deploy` verb (`--rio` and main-processor push/remote-build).
- `ops.py`: `status`, `check`, `rollback`, `logs`, `fetch`, and `clean` verbs.
- `diagnose.py`: `diagnose` verb.

Zero third-party dependencies (stdlib only; hermetic Python 3.11 under Bazel,
compatible with Python 3.9+ when invoked directly).
"""

import argparse
import getpass
import os
import subprocess
import sys
import types
from typing import Any, Dict, List, Optional, Tuple

if __package__:
    from .robot_cli import (
        config as _config,
        deploy as _deploy,
        diagnose as _diagnose,
        ops as _ops,
        provision as _provision,
        transport as _transport,
        workspace as _workspace,
    )
else:
    try:
        from tools.robot_cli import (
            config as _config,
            deploy as _deploy,
            diagnose as _diagnose,
            ops as _ops,
            provision as _provision,
            transport as _transport,
            workspace as _workspace,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.robot_cli"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "robot_cli")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from robot_cli import (
            config as _config,
            deploy as _deploy,
            diagnose as _diagnose,
            ops as _ops,
            provision as _provision,
            transport as _transport,
            workspace as _workspace,
        )


# --- Re-exports with facade setattr propagation for unit-test patching -------

_MODULE_EXPORTS: Tuple[Tuple[types.ModuleType, Tuple[str, ...]], ...] = (
    (_config, (
        "ALLOWED_DEPLOY_TOML",
        "HOSTNAME_RE",
        "HOST_RE",
        "IFACE_RE",
        "SAFE_ID_RE",
        "SAFE_PATH_RE",
        "TARGET_RE",
        "USER_RE",
        "_bold",
        "_check_local_subnet_reachable",
        "_format_toml_value",
        "_handle_gate_verdict",
        "_insert_toml_key",
        "_local_ipv4_addresses",
        "_print_probe_items",
        "_red",
        "_split_user_host",
        "_ssh_target",
        "_strip_toml_comment",
        "_use_color",
        "_yellow",
        "confirm_action",
        "fail",
        "find_tool_file",
        "is_ipv4_literal",
        "load_deploy_toml",
        "parse_deploy_toml",
        "require_fact",
        "resolve_config",
        "say",
        "validate_host",
        "validate_hostname",
        "validate_ipv4_host",
        "validate_node_name",
        "validate_prefix",
        "validate_session_id",
        "validate_target",
        "validate_team",
        "validate_user",
        "warn",
    )),
    (_transport, (
        "SshSession",
        "_DEPLOY_SH_VERBS",
        "_REMOTE_STDIN_LOADER",
        "_STREAMING_VERBS",
        "_build_framed_agent_stdin",
        "_load_standalone_agent_bytes",
        "_quote_remote_argv",
    )),
    (_workspace, (
        "_ensure_studio_web_built",
        "_find_local_ssh_pubkey",
        "_find_talos_dir",
        "_sync_workspace_for_remote_build",
        "_write_or_print_ssh_stanza",
        "check_git_clean",
        "discover_sibling_deps",
        "discover_studio_web_dir",
        "talos_bazel_prefix",
        "verify_launcher_binary",
    )),
    (_provision, (
        "cmd_provision",
    )),
    (_deploy, (
        "_cmd_deploy_rio",
        "cmd_deploy",
    )),
    (_ops, (
        "cmd_check",
        "cmd_clean",
        "cmd_fetch",
        "cmd_logs",
        "cmd_rollback",
        "cmd_status",
    )),
    (_diagnose, (
        "cmd_diagnose",
        "resolve_launcher_tool",
    )),
)

_SYMBOL_OWNER: Dict[str, types.ModuleType] = {}
for _mod, _names in _MODULE_EXPORTS:
    for _name in _names:
        globals()[_name] = getattr(_mod, _name)
        _SYMBOL_OWNER[_name] = _mod


class _SyncedFacadeModule(types.ModuleType):
    """Propagates attribute patches on `tools.robot` to the owning submodule."""

    def __setattr__(self, name: str, value: Any) -> None:
        owner = _SYMBOL_OWNER.get(name)
        if owner is not None:
            setattr(owner, name, value)
        super().__setattr__(name, value)


if __name__ in sys.modules:
    sys.modules[__name__].__class__ = _SyncedFacadeModule


# --- CLI parser (8 verbs, <= 6 primary override flags each) ------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="robot", description="Universal talOS provisioning and deployment front door")
    p.add_argument("--repo", default="", help="Robot repository root (defaults to BUILD_WORKSPACE_DIRECTORY or cwd)")
    sub = p.add_subparsers(dest="verb", required=True)

    p_prov = sub.add_parser("provision", help="Harden main processor, SSH key, build host, and optional static network")
    p_prov.add_argument("host", nargs="?", default=None, help="Override main_processor.address")
    p_prov.add_argument("--dry-run", action="store_true")
    p_prov.add_argument("--build-host", action="store_true", help="Install Bazel/C++/Python toolchain via setup.sh")
    p_prov.add_argument("--network", action="store_true", help="Apply static Ethernet IP/hostname from deploy.toml (45s rollback)")
    p_prov.add_argument("--radios-off", action="store_true", help="Disable competition radios (Wi-Fi/BT)")
    p_prov.add_argument("--cameras", action="store_true", help="Print camera inventory and TCC reminder")
    p_prov.add_argument("--write-ssh-config", action="store_true", help="Write ~/.ssh/config.d/talos-<host>.conf")
    p_prov.add_argument("--yes", action="store_true", help="Accept non-destructive prompts (e.g. headless CLT)")

    p_dep = sub.add_parser("deploy", help="Build, gate, install, restart and verify bundle (or --rio for RoboRIO)")
    p_dep.add_argument("host", nargs="?", default=None, help="Override main_processor.address")
    p_dep.add_argument("--rio", action="store_true", help="Deploy RoboRIO program with derived -Pcompanion/-PteamNumber")
    p_dep.add_argument("--no-studio", action="store_true", help="Use bundles.no_studio target")
    p_dep.add_argument("--target", default=None, help="Override Bazel bundle target")
    p_dep.add_argument("--mode", choices=("auto", "push", "remote-build"), default="auto")
    p_dep.add_argument("--enable-boot", action="store_true", help="Enable/update boot service via deploy.sh enable-boot")
    p_dep.add_argument("--no-restart", action="store_true", help="Install bundle without restarting service")
    p_dep.add_argument("--no-warm-up", action="store_true", help="Pass --no-warm-up to deploy.sh install")
    p_dep.add_argument("--allow-dirty", action="store_true", help="Allow deploying from dirty working tree")
    p_dep.add_argument("--allow-unknown-enabled", action="store_true", help="Confirm restart when enabled state is unknown")
    p_dep.add_argument("--force", action="store_true", help="Override confirmed ENABLED/STALE/503/UNREACHABLE refusal")
    p_dep.add_argument("--dry-run", action="store_true")

    p_st = sub.add_parser("status", help="Inspect main processor, live session, protocol version, and boot-check")
    p_st.add_argument("host", nargs="?", default=None)
    p_st.add_argument("--dry-run", action="store_true")

    p_chk = sub.add_parser("check", help="Read-only host audit with exact fix commands")
    p_chk.add_argument("host", nargs="?", default=None)
    p_chk.add_argument("--qualify", action="store_true", help="Also run tools/mac_qualify.sh")
    p_chk.add_argument("--radios-off", action="store_true")
    p_chk.add_argument("--cameras", action="store_true")
    p_chk.add_argument("--build-host", action="store_true")

    p_rb = sub.add_parser("rollback", help="Safe pre-gated rollback to previous bundle + live verify")
    p_rb.add_argument("host", nargs="?", default=None)
    p_rb.add_argument("--no-restart", action="store_true")
    p_rb.add_argument("--no-warm-up", action="store_true")
    p_rb.add_argument("--allow-unknown-enabled", action="store_true")
    p_rb.add_argument("--force", action="store_true")
    p_rb.add_argument("--dry-run", action="store_true")

    p_logs = sub.add_parser("logs", help="List and summarize remote session logs, or inspect one node's .log")
    p_logs.add_argument("host", nargs="?", default=None)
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
    p_diag.add_argument("--remote", action="store_true", help="Fetch the latest session from the remote main processor")
    p_diag.add_argument("--host", default=None, help="Override main_processor.address when fetching remotely")
    p_diag.add_argument("--dest", default=None, help="Keep fetched remote session in this directory")
    p_diag.add_argument(
        "--tail",
        type=int,
        default=_config.DEFAULT_DIAGNOSE_TAIL_LINES,
        help=f"Lines of each crashed node's .log to print (default: {_config.DEFAULT_DIAGNOSE_TAIL_LINES})",
    )
    p_diag.add_argument("--dry-run", action="store_true")

    p_clean = sub.add_parser("clean", help="Preview sizes and prune old bundles & build caches (never logs)")
    p_clean.add_argument("host", nargs="?", default=None)
    p_clean.add_argument("--keep", type=int, default=3, help="Number of newest bundles to keep (default: 3)")
    p_clean.add_argument("--yes", action="store_true")
    p_clean.add_argument("--dry-run", action="store_true")

    return p


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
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
