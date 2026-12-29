"""Verb dispatch, stdin-framed execution, dropped-privilege ops, and CLI main.

Strictly Python 3.9 stdlib syntax.
"""

import json
import os
import shutil
import sys
import tempfile
from typing import Any, Dict, List, Optional

from . import common, host, items, lifecycle, network_tx

VERBS = {
    "probe": items.verb_probe,
    "apply": items.verb_apply,
    "setup-build-host": lifecycle.verb_setup_build_host,
    "apply-network": network_tx.verb_apply_network,
    "confirm-network": network_tx.verb_confirm_network,
    "gate-and-restart": lifecycle.verb_gate_and_restart,
    "verify-session": lifecycle.verb_verify_session,
    "clean": lifecycle.verb_clean,
    "install": lifecycle.verb_install,
    "remote-build": lifecycle.verb_remote_build,
    "rollback": lifecycle.verb_rollback,
    "logs": lifecycle.verb_logs,
    "list-sessions": lifecycle.verb_list_sessions,
    "qualify": lifecycle.verb_qualify,
}


def _handle_user_op_json(op: str, payload: Any) -> int:
    try:
        if not isinstance(payload, dict):
            raise ValueError("user-op payload must be a JSON object")
        out: Dict[str, Any] = {"ok": True}
        if op == "apply-authorized-key":
            user = common.validate_user(str(payload["user"]))
            items._apply_authorized_key_local(user, str(payload["pubkey"]))
        elif op == "write-net-ack":
            user = common.validate_user(str(payload["user"]))
            home = str(payload.get("home") or host.user_home_dir(user))
            network_tx._write_net_ack_local(home, str(payload["ack_dir"]), str(payload["ack_path"]), str(payload["tx_id"]))
        else:
            raise ValueError(f"unknown _user-op {op!r}")
        sys.stdout.write(json.dumps(out))
        sys.stdout.flush()
        return 0
    except Exception as exc:  # noqa: BLE001 — fail closed into structured result
        sys.stdout.write(json.dumps({"ok": False, "error": str(exc)}))
        sys.stdout.flush()
        return 1


def _handle_user_op_cli(op: str) -> int:
    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
    except Exception as exc:  # noqa: BLE001 — fail closed into structured result
        sys.stdout.write(json.dumps({"ok": False, "error": str(exc)}))
        sys.stdout.flush()
        return 1
    return _handle_user_op_json(op, payload)


def run_stdin_framed(verb: str, req: Any, agent_source: str = "") -> int:
    """Execute one agent verb from an in-memory stdin-framed invocation.

    Materializes any inline helper script sources (`deploy_sh_source`,
    `deploy_helper_py_source`, `setup_sh_source`, `clang18_sh_source`) into
    private temporary directories
    owned by the current process (root under sudo) and deletes them before
    returning, so root never executes user-owned files from `~/.cache/talos`.
    """
    prev_source = common._IN_MEMORY_AGENT_SOURCE
    if agent_source:
        common._IN_MEMORY_AGENT_SOURCE = agent_source
    saved_fd = os.dup(1)
    temp_dirs: List[str] = []
    try:
        sys.stdout.flush()
        os.dup2(2, 1)
        try:
            if verb not in VERBS:
                raise ValueError(f"unknown verb {verb!r}")
            if not isinstance(req, dict):
                raise ValueError("request JSON must be an object")
            eff_req = dict(req)
            root_tmp = "/tmp" if os.geteuid() == 0 else None
            deploy_src = eff_req.pop("deploy_sh_source", None)
            deploy_helper_src = eff_req.pop("deploy_helper_py_source", None)
            deploy_vision_sign_src = eff_req.pop("deploy_vision_sign_py_source", None)
            if isinstance(deploy_src, str) and deploy_src:
                td = tempfile.mkdtemp(prefix="talos-deploy-", dir=root_tmp)
                os.chmod(td, 0o700)
                temp_dirs.append(td)
                dp = os.path.join(td, "deploy.sh")
                with open(dp, "w", encoding="utf-8") as f:
                    f.write(deploy_src)
                os.chmod(dp, 0o700)
                if isinstance(deploy_helper_src, str) and deploy_helper_src:
                    hp = os.path.join(td, "deploy_helper.py")
                    with open(hp, "w", encoding="utf-8") as f:
                        f.write(deploy_helper_src)
                    os.chmod(hp, 0o600)
                if isinstance(deploy_vision_sign_src, str) and deploy_vision_sign_src:
                    vp = os.path.join(td, "deploy_vision_sign.py")
                    with open(vp, "w", encoding="utf-8") as f:
                        f.write(deploy_vision_sign_src)
                    os.chmod(vp, 0o600)
                eff_req["deploy_sh"] = dp
            setup_src = eff_req.pop("setup_sh_source", None)
            clang18_src = eff_req.pop("clang18_sh_source", None)
            if isinstance(setup_src, str) and setup_src:
                td = tempfile.mkdtemp(prefix="talos-setup-", dir=root_tmp)
                # Readable/traversable by the non-root robot user for
                # `run_as_user(user, ["bash", setup_sh, "--check", ...])`,
                # while root owns the directory so the user cannot tamper with it.
                os.chmod(td, 0o755)
                temp_dirs.append(td)
                tdir = os.path.join(td, "tools")
                os.mkdir(tdir, 0o755)
                is_py = ("python" in setup_src.splitlines()[0].lower()) if setup_src.splitlines() else True
                sp = os.path.join(tdir, "setup.py" if is_py else "setup.sh")
                with open(sp, "w", encoding="utf-8") as f:
                    f.write(setup_src)
                os.chmod(sp, 0o755)
                if isinstance(clang18_src, str) and clang18_src:
                    cp = os.path.join(tdir, "clang18.sh")
                    with open(cp, "w", encoding="utf-8") as f:
                        f.write(clang18_src)
                    os.chmod(cp, 0o644)
                eff_req["setup_sh"] = sp
            res = VERBS[verb](eff_req)
        except Exception as exc:  # noqa: BLE001 — fail closed into structured result
            res = {"ok": False, "error": str(exc)}
        sys.stdout.flush()
        sys.stderr.flush()
    finally:
        for td in temp_dirs:
            shutil.rmtree(td, ignore_errors=True)
        os.dup2(saved_fd, 1)
        os.close(saved_fd)
        common._IN_MEMORY_AGENT_SOURCE = prev_source
    sys.stdout.write(json.dumps(res, sort_keys=True) + "\n")
    sys.stdout.flush()
    return 0 if res.get("ok") else 1


def main(argv: Optional[List[str]] = None) -> int:
    args_list = sys.argv[1:] if argv is None else list(argv)
    if len(args_list) >= 2 and args_list[0] == "_user-op":
        return _handle_user_op_cli(args_list[1])
    if args_list and args_list[0] == "_rollback-network":
        if len(args_list) != 3:
            sys.stderr.write("usage: remote_agent.py _rollback-network <token_path> <delay_s>\n")
            return 2
        return network_tx._run_rollback_timer(args_list[1], int(args_list[2]))
    if args_list and args_list[0] == "_commit-network":
        if len(args_list) != 4:
            sys.stderr.write("usage: remote_agent.py _commit-network <token_path> <apply_delay_s> <rollback_timeout_s>\n")
            return 2
        return network_tx._run_commit_network(args_list[1], int(args_list[2]), int(args_list[3]))

    sys.stderr.write(
        "remote-agent: direct --request/--result invocation was removed; "
        "use tools/robot.py stdin framing or internal rollback verbs.\n"
    )
    return 2
