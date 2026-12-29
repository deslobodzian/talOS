"""One-command pit-triage verb (`robot diagnose`).

Fetches the latest remote session (with `--remote` or when no local path is
given and `[main_processor].address` is configured) or inspects a local session
directory, runs `session_report --json` and `log_dump --format summary` when
available (or prints a crisp repo-mode build hint if unbuilt), and prints node
exit statuses, verdicts, alerts, hardware/log gaps, and the tail of any crashed
node's `<node>.log`.

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import collections
import datetime
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple

from . import config, systemcore, transport, workspace

TOOL_TIMEOUT_S = 60.0
FETCH_TIMEOUT_S = 60.0
SHA_DISPLAY_LEN = 16
REV_DISPLAY_LEN = 12
ERROR_TAIL_LINES = 8
MAX_FALLBACK_LOGS = 5
NS_PER_S = 1e9
DEFAULT_LOCAL_LOG_DIR = (
    os.path.join(tempfile.gettempdir(), "talos_logs")
    if os.name == "nt"
    else "/tmp/talos_logs"
)

# Default pit-Wi-Fi rsync filter: pull lightweight triage metadata and node
# logs only, excluding heavy *.tlog recordings and frames/ unless --full.
RSYNC_TRIAGE_FILTERS: Tuple[str, ...] = (
    "--include", "manifest.json",
    "--include", "graph.json",
    "--include", "session_class",
    "--include", "*.log",
    "--include", "*.txt",
    "--exclude", "*",
)

_NORMAL_RUN_REASONS = frozenset({"", "stop", "clean", "running"})


def _is_executable_file(path: str) -> bool:
    return bool(path) and os.path.isfile(path) and os.access(path, os.X_OK)


def resolve_launcher_tool(tool_name: str, repo_abs: str, siblings: List[str]) -> Optional[str]:
    """Locate a built/bundled `talOS/launcher` tool (`session_report` or `log_dump`)."""
    tool_names = [tool_name + ".exe", tool_name] if (os.name == "nt" and not tool_name.endswith(".exe")) else [tool_name]
    env_key = f"TALOS_{tool_name.upper()}"
    env_path = os.environ.get(env_key, "")
    if _is_executable_file(env_path):
        return env_path

    try:
        from python.runfiles import runfiles  # type: ignore[import-not-found]
        rf = runfiles.Create()
        if rf is not None:
            cur_repo = rf.CurrentRepository() if hasattr(rf, "CurrentRepository") else ""
            seen_repos: List[str] = []
            for repo in (cur_repo, "_main", "talos"):
                if repo and repo not in seen_repos:
                    seen_repos.append(repo)
            for repo in seen_repos:
                for tname in tool_names:
                    rpath = f"{repo}/talOS/launcher/{tname}"
                    try:
                        cand = rf.Rlocation(rpath, source_repo=cur_repo) if cur_repo else rf.Rlocation(rpath)
                    except TypeError:
                        cand = rf.Rlocation(rpath)
                    if cand and _is_executable_file(cand):
                        return cand
    except Exception:
        pass

    candidates: List[str] = [
        os.path.join(repo_abs, "bazel-bin", "talOS", "launcher", tname)
        for tname in tool_names
    ]
    ext_root = os.path.join(repo_abs, "bazel-bin", "external")
    if os.path.isdir(ext_root):
        try:
            ext_dirs = sorted(os.listdir(ext_root))
        except OSError:
            ext_dirs = []
        talos_first = [d for d in ext_dirs if "talos" in d.lower()] + [
            d for d in ext_dirs if "talos" not in d.lower()
        ]
        for entry in talos_first:
            for tname in tool_names:
                candidates.append(os.path.join(ext_root, entry, "talOS", "launcher", tname))

    talos_dir = workspace._find_talos_dir(repo_abs, siblings)
    if talos_dir:
        for tname in tool_names:
            candidates.append(os.path.join(talos_dir, "bazel-bin", "talOS", "launcher", tname))

    for cand in candidates:
        if _is_executable_file(cand):
            return cand

    for tname in tool_names:
        on_path = shutil.which(tname)
        if on_path and _is_executable_file(on_path):
            return on_path
    return None


def _session_start_ns(path: str) -> int:
    mpath = os.path.join(path, "manifest.json")
    if os.path.isfile(mpath) and not os.path.islink(mpath):
        try:
            with open(mpath, encoding="utf-8") as fh:
                parsed = json.load(fh)
            if isinstance(parsed, dict):
                start = parsed.get("start_wall_ns")
                if isinstance(start, int) and not isinstance(start, bool) and start > 0:
                    return start
        except (OSError, ValueError):
            pass
    return os.lstat(path).st_mtime_ns


def _has_local_sessions(path: str) -> bool:
    if not path or not os.path.isdir(path):
        return False
    if os.path.isfile(os.path.join(path, "manifest.json")):
        return True
    try:
        for entry in os.scandir(path):
            if entry.is_dir(follow_symlinks=False):
                return True
            if entry.is_file(follow_symlinks=False) and entry.name.endswith((".tlog", ".log")):
                return True
    except OSError:
        return False
    return False


def _resolve_local_session_dir(path: str) -> str:
    if not os.path.isdir(path):
        raise FileNotFoundError(f"session directory not found: {path}")
    manifest = os.path.join(path, "manifest.json")
    if os.path.isfile(manifest):
        return path
    has_session_files = False
    subdirs: List[Tuple[int, str]] = []
    for entry in os.scandir(path):
        if entry.is_file(follow_symlinks=False) and entry.name.endswith((".tlog", ".log")):
            has_session_files = True
        elif entry.is_dir(follow_symlinks=False):
            subdirs.append((_session_start_ns(entry.path), entry.path))
    if has_session_files or not subdirs:
        return path
    subdirs.sort(key=lambda item: (item[0], item[1]))
    selected = subdirs[-1][1]
    config.say(f"selected latest session under {path}: {selected}")
    return selected


def _load_manifest(session_dir: str) -> Optional[Dict[str, Any]]:
    mpath = os.path.join(session_dir, "manifest.json")
    if not os.path.isfile(mpath) or os.path.islink(mpath):
        return None
    try:
        with open(mpath, encoding="utf-8") as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _read_session_class(session_dir: str) -> str:
    cpath = os.path.join(session_dir, "session_class")
    if not os.path.isfile(cpath) or os.path.islink(cpath):
        return "unclassified"
    try:
        with open(cpath, encoding="utf-8", errors="replace") as fh:
            words = fh.read().split()
        return words[0] if words else "unclassified"
    except OSError:
        return "unclassified"


def _format_wall_ns(ns: Any) -> str:
    if isinstance(ns, int) and not isinstance(ns, bool) and ns > 0:
        return datetime.datetime.fromtimestamp(ns / NS_PER_S).strftime("%Y-%m-%d %H:%M:%S")
    return "unknown"


def _format_ms(val: Any) -> str:
    if isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val):
        return f"{val:.6g} ms"
    return "NOT MEASURED"


def _is_abnormal_node(node: Dict[str, Any]) -> bool:
    if node.get("exit_code") not in (None, 0):
        return True
    sig = node.get("exit_signal") or 0
    if isinstance(sig, int) and not isinstance(sig, bool) and sig != 0:
        return True
    restarts = node.get("restart_count") or 0
    if isinstance(restarts, int) and not isinstance(restarts, bool) and restarts > 0:
        return True
    if node.get("quarantined") or node.get("recorder_failed"):
        return True
    for run in node.get("runs") or ():
        if not isinstance(run, dict):
            continue
        reason = str(run.get("reason") or "")
        if reason not in _NORMAL_RUN_REASONS:
            return True
    return False


def _read_tail(path: str, limit: int) -> Tuple[int, List[str]]:
    total = 0
    kept: collections.deque = collections.deque(maxlen=limit)
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            total += 1
            kept.append(line.rstrip("\r\n"))
    return total, list(kept)


def _print_session_report_section(report: Dict[str, Any]) -> None:
    verdicts = report.get("verdicts") or []
    passed = [v for v in verdicts if isinstance(v, dict) and v.get("verdict") == "PASS"]
    non_pass = [v for v in verdicts if isinstance(v, dict) and v.get("verdict") != "PASS"]
    config.say(config._bold("Verdicts:"))
    if non_pass:
        for v in non_pass:
            tag = config._red("FAIL") if v.get("verdict") == "FAIL" else config._yellow(str(v.get("verdict")))
            config.say(f"  {tag}  {v.get('measurement')}: {v.get('detail', '')}")
    if passed:
        config.say(f"  ok    {len(passed)} verdict(s) passed")
    if not verdicts:
        config.say("  (none recorded)")

    alerts = report.get("alerts") or {}
    config.say(config._bold("Alerts:"))
    if isinstance(alerts, dict) and alerts:
        for name, info in sorted(alerts.items()):
            if not isinstance(info, dict):
                continue
            level = str(info.get("level") or "warn").upper()
            tag = config._red(level) if level == "ERROR" else config._yellow(level)
            active_end = " [ACTIVE AT END]" if info.get("active_at_end") else ""
            config.say(
                f"  {tag}  {name}: activations={info.get('activations')} "
                f"first={_format_ms(info.get('first_active_ms'))} "
                f"total={_format_ms(info.get('total_ms'))}{active_end}"
            )
    else:
        config.say("  none")

    config.say(config._bold("Hardware & Log Gaps:"))
    any_gap = False
    seq = report.get("state_sequence_gaps")
    if isinstance(seq, dict):
        missed = seq.get("missed") or 0
        if missed:
            any_gap = True
            config.say(
                f"  {config._red('GAP')}   /hw/state sequence: {missed} missed across {seq.get('gaps')} gap(s) "
                f"(longest={seq.get('longest_run')} at {_format_ms(seq.get('longest_at_ms'))})"
            )
        else:
            config.say(f"  ok    /hw/state sequence: 0 missed across {seq.get('intervals', 0)} interval(s)")
    elif report.get("hardware_not_decoded"):
        any_gap = True
        config.say(f"  {config._yellow('WARN')}  hardware packets not decoded: {report['hardware_not_decoded']}")
    else:
        config.say("  info  /hw/state sequence: NOT MEASURED")

    enabled_gaps = report.get("enabled_gaps")
    if isinstance(enabled_gaps, int) and enabled_gaps > 0:
        any_gap = True
        bound = _format_ms(report.get("enabled_gap_bound_ms"))
        config.say(f"  {config._red('GAP')}   enabled /hw/state gaps >= {bound}: {enabled_gaps}")

    sock = report.get("bridge_socket_counters")
    if isinstance(sock, dict):
        nonzero_sock = [
            f"{k}=delta:{v.get('delta')}/last:{v.get('last')}"
            for k, v in sorted(sock.items())
            if isinstance(v, dict) and ((v.get("delta") or 0) > 0 or (v.get("last") or 0) > 0)
        ]
        if nonzero_sock:
            any_gap = True
            config.say(f"  {config._yellow('WARN')}  bridge socket loss: {', '.join(nonzero_sock)}")

    records_lost = report.get("records_lost")
    if isinstance(records_lost, dict) and records_lost:
        any_gap = True
        for proc_name, lost in sorted(records_lost.items()):
            if isinstance(lost, dict):
                config.say(
                    f"  {config._yellow('GAP')}   log gaps ({proc_name}): "
                    f"{lost.get('records', 0)} record(s) lost across {lost.get('gaps', 0)} gap(s)"
                )

    for label, key in (
        ("session issue", "session_issues"),
        ("realtime issue", "realtime_issues"),
        ("delivery issue", "delivery_issues"),
    ):
        for issue in report.get(key) or ():
            any_gap = True
            config.say(f"  {config._yellow('WARN')}  {label}: {issue}")
    if not any_gap and not isinstance(seq, dict):
        config.say("  ok    no hardware or log gaps detected")


def _print_triage_report(session_dir: str, repo_abs: str, siblings: List[str], tail_lines: int) -> int:
    manifest = _load_manifest(session_dir)
    config.say(config._bold(f"Session Diagnosis: {session_dir}"))
    if manifest is not None:
        rev = str(manifest.get("git_revision") or "")[:REV_DISPLAY_LEN] or "unstamped"
        if manifest.get("git_dirty"):
            rev += " dirty"
        talos_rev = str(manifest.get("talos_git_revision") or "")[:REV_DISPLAY_LEN]
        if talos_rev:
            rev += f" talos {talos_rev}" + (" dirty" if manifest.get("talos_git_dirty") else "")
        config.say(
            f"  session={manifest.get('session_id') or os.path.basename(session_dir)} "
            f"started={_format_wall_ns(manifest.get('start_wall_ns'))} "
            f"class={_read_session_class(session_dir)}"
        )
        config.say(
            f"  config={manifest.get('config_path') or '-'} "
            f"sha={str(manifest.get('config_sha256') or '')[:SHA_DISPLAY_LEN] or '-'} "
            f"rev={rev}"
        )
    else:
        config.warn(f"no manifest.json in {session_dir} (launch may have failed before session startup)")

    # 1. Node exit statuses from manifest.json.
    crashed_nodes: List[str] = []
    config.say(config._bold("Nodes:"))
    if manifest is not None and isinstance(manifest.get("nodes"), list):
        nodes = [n for n in manifest["nodes"] if isinstance(n, dict)]
        if not nodes:
            config.say("  (no nodes listed in manifest)")
        for n in nodes:
            name = str(n.get("name") or "")
            sig = n.get("exit_signal") or 0
            sig_str = f" (signal {sig})" if sig else ""
            runs = n.get("runs") or [{}]
            last_reason = runs[-1].get("reason") if isinstance(runs[-1], dict) else None
            abnormal = _is_abnormal_node(n)
            if abnormal and name:
                crashed_nodes.append(name)
            tag = config._red("CRASH") if abnormal else "ok   "
            flags: List[str] = []
            if n.get("quarantined"):
                flags.append("quarantined")
            if n.get("recorder_failed"):
                flags.append("recorder_failed")
            if n.get("log_capped"):
                flags.append("log_capped")
            extra = f" [{', '.join(flags)}]" if flags else ""
            config.say(
                f"  {tag}  {name}: exit={n.get('exit_code')}{sig_str} "
                f"restarts={n.get('restart_count', 0)} last={last_reason} "
                f"records={n.get('record_count', '-')}{extra}"
            )
    else:
        config.say("  (unavailable: manifest.json missing)")

    # 2. session_report --json and log_dump --format summary.
    sr_bin = resolve_launcher_tool("session_report", repo_abs, siblings)
    ld_bin = resolve_launcher_tool("log_dump", repo_abs, siblings)
    missing_targets: List[str] = []
    prefix = workspace.talos_bazel_prefix(repo_abs)

    if sr_bin and manifest is not None:
        try:
            sr_proc = subprocess.run(
                [sr_bin, "--json", session_dir],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=TOOL_TIMEOUT_S,
            )
            if sr_proc.returncode == 0 and sr_proc.stdout.strip():
                try:
                    report_data = json.loads(sr_proc.stdout)
                except ValueError as exc:
                    config.warn(f"session_report returned invalid JSON: {exc}")
                else:
                    if isinstance(report_data, dict):
                        _print_session_report_section(report_data)
            else:
                err_lines = (sr_proc.stderr or sr_proc.stdout).strip().splitlines()[-ERROR_TAIL_LINES:]
                config.warn(f"session_report exited {sr_proc.returncode}: {' | '.join(err_lines)}")
        except subprocess.TimeoutExpired:
            config.warn(f"session_report timed out after {TOOL_TIMEOUT_S:g}s")
    elif not sr_bin:
        missing_targets.append(f"{prefix}//talOS/launcher:session_report")

    if ld_bin:
        config.say(config._bold("Log Summary (log_dump --format summary):"))
        try:
            ld_proc = subprocess.run(
                [ld_bin, "--format", "summary", session_dir],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=TOOL_TIMEOUT_S,
            )
            if ld_proc.returncode == 0:
                summary_txt = ld_proc.stdout.strip()
                if summary_txt:
                    for line in summary_txt.splitlines():
                        sys.stdout.write(f"  {line}\n")
                    sys.stdout.flush()
                else:
                    config.say("  (no event records)")
            else:
                err_lines = (ld_proc.stderr or ld_proc.stdout).strip().splitlines()[-ERROR_TAIL_LINES:]
                config.warn(f"log_dump exited {ld_proc.returncode}: {' | '.join(err_lines)}")
        except subprocess.TimeoutExpired:
            config.warn(f"log_dump timed out after {TOOL_TIMEOUT_S:g}s")
    else:
        missing_targets.append(f"{prefix}//talOS/launcher:log_dump")

    if missing_targets:
        config.warn(
            "analysis binary not built yet; for full alerts/gaps/topic summaries run:\n"
            f"  bazel build {' '.join(missing_targets)}"
        )

    # 3. Tail of crashed / abnormal node output logs (<node>.log).
    config.say(config._bold("Crashed Node Logs:"))
    log_targets: List[Tuple[str, str]] = []
    for name in crashed_nodes:
        try:
            safe_name = config.validate_node_name(name)
        except ValueError:
            continue
        log_targets.append((safe_name, os.path.join(session_dir, f"{safe_name}.log")))

    if manifest is None and not log_targets:
        # When startup failed before writing manifest.json, inspect talos.log and any non-empty *.log.
        talos_log = os.path.join(session_dir, "talos.log")
        if os.path.isfile(talos_log) and not os.path.islink(talos_log):
            log_targets.append(("talos", talos_log))
        for entry in sorted(os.scandir(session_dir), key=lambda e: e.name):
            if len(log_targets) >= MAX_FALLBACK_LOGS:
                break
            if (entry.name.endswith(".log") and entry.name != "talos.log"
                    and entry.is_file(follow_symlinks=False) and entry.stat(follow_symlinks=False).st_size > 0):
                log_targets.append((entry.name[:-4], entry.path))

    if not log_targets:
        config.say("  none (all nodes exited cleanly)")
        return 0

    for label, log_path in log_targets:
        if os.path.islink(log_path):
            config.warn(f"  {label}: refusing symlink {log_path}")
            continue
        if not os.path.isfile(log_path):
            config.say(f"  {label}: no output log at {log_path}")
            continue
        total, lines = _read_tail(log_path, tail_lines)
        if total == 0:
            config.say(f"  --- {label}.log (empty) ---")
            continue
        span = f"last {len(lines)} of {total} lines" if total > len(lines) else f"{total} lines"
        config.say(f"  --- {label}.log ({span}) ---")
        for line in lines:
            sys.stdout.write(f"  | {line}\n")
        sys.stdout.flush()
    return 0


def cmd_diagnose(args: argparse.Namespace, repo_dir: str) -> int:
    tail_lines = args.tail
    if isinstance(tail_lines, bool) or not isinstance(tail_lines, int) or not (1 <= tail_lines <= config.MAX_LOG_TAIL_LINES):
        raise ValueError(f"invalid --tail count {tail_lines!r}: must be between 1 and {config.MAX_LOG_TAIL_LINES}")

    repo_abs = os.path.realpath(repo_dir)
    siblings = workspace.discover_sibling_deps(repo_abs)
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    raw_session = getattr(args, "session", None)

    use_remote = bool(args.remote or args.host)
    host_override = args.host
    local_target: Optional[str] = None

    role = "companion" if getattr(args, "companion", False) else "main_processor"
    host_label = "Companion" if role == "companion" else "Main processor"
    if use_remote:
        if host_override is None and raw_session and raw_session != "latest":
            host_override = raw_session
    elif raw_session and raw_session != "latest":
        local_target = raw_session if os.path.isabs(raw_session) else os.path.normpath(os.path.join(base_cwd, raw_session))
    else:
        latest_local = os.path.normpath(os.path.join(base_cwd, "latest"))
        if raw_session == "latest" and os.path.isdir(latest_local):
            local_target = latest_local
        else:
            cfg_probe = config.resolve_config(repo_dir, role=role)
            if cfg_probe["address"]:
                use_remote = True
            else:
                env_log_dir = os.environ.get("TALOS_LOG_DIR", "")
                if os.path.isdir(latest_local):
                    local_target = latest_local
                elif env_log_dir and os.path.isdir(env_log_dir):
                    local_target = env_log_dir
                elif _has_local_sessions(DEFAULT_LOCAL_LOG_DIR):
                    local_target = DEFAULT_LOCAL_LOG_DIR
                else:
                    raise ValueError(
                        f"no session directory given, no [{role}].address in deploy.toml, "
                        f"and no local sessions in ./latest, $TALOS_LOG_DIR, or {DEFAULT_LOCAL_LOG_DIR}; "
                        "pass a local session dir or `--remote --host <host>`"
                    )

    if not use_remote:
        assert local_target is not None
        session_dir = _resolve_local_session_dir(local_target)
        if args.dry_run:
            sr_bin = resolve_launcher_tool("session_report", repo_abs, siblings)
            ld_bin = resolve_launcher_tool("log_dump", repo_abs, siblings)
            config.say(f"[dry-run] would diagnose local session {session_dir}")
            config.say(f"  session_report: {sr_bin or '(unbuilt)'}")
            config.say(f"  log_dump:       {ld_bin or '(unbuilt)'}")
            return 0
        return _print_triage_report(session_dir, repo_abs, siblings, tail_lines)

    cfg = config.resolve_config(repo_dir, host_override=host_override, role=role)
    is_sc_cfg = systemcore.is_systemcore_config(cfg)
    cfg["address"], disc_note = systemcore.resolve_host_address(
        cfg, host_override, bool(args.dry_run)
    )
    if disc_note:
        config.say(f"discover: {disc_note}")
    if is_sc_cfg and not cfg["ssh_user"] and "@" not in cfg["address"]:
        cfg["ssh_user"] = systemcore.SYSTEMCORE_DEFAULT_USER
    if not cfg["address"]:
        cfg["address"] = config.require_fact(
            cfg, role, "address", f"{host_label} IP or SSH host",
            "--host", config.validate_host,
        )
    target = config._ssh_target(cfg)
    full_fetch = bool(getattr(args, "full", False))
    if args.dry_run:
        scope = "full session (including *.tlog and frames/)" if full_fetch else "triage files (pass --full for *.tlog and frames/)"
        config.say(f"[dry-run] would fetch latest session {scope} from {target}:{cfg['prefix']}/logs/ and diagnose it")
        return 0

    temp_holder: Optional[tempfile.TemporaryDirectory] = None
    try:
        if args.dest:
            dest_root = args.dest if os.path.isabs(args.dest) else os.path.normpath(os.path.join(base_cwd, args.dest))
            os.makedirs(dest_root, exist_ok=True)
        else:
            temp_holder = tempfile.TemporaryDirectory(prefix="talos-diagnose-")
            dest_root = temp_holder.name

        with systemcore.open_host_ssh(cfg, target, dry_run=False) as ssh:
            s0 = ssh.stage0_probe()
            if s0["os"] == "Darwin" and not s0["clt_ok"]:
                config.fail("Command Line Tools missing on target; run `./robot provision` first")
                return 1
            sres = ssh.call_agent("list-sessions", {"prefix": cfg["prefix"]}, use_sudo=False, timeout=FETCH_TIMEOUT_S)
            if not sres.get("ok"):
                config.fail(str(sres.get("error") or "failed to list remote sessions"))
                return 1
            sessions = sres.get("sessions") or []
            if not sessions:
                config.fail(f"no session directories at {target}:{cfg['prefix']}/logs")
                return 1
            sid = config.validate_session_id(str(sessions[-1].get("id") or ""))
            session_dir = os.path.join(dest_root, sid)
            os.makedirs(session_dir, exist_ok=True)
            mode_note = "full session" if full_fetch else "triage files; pass --full for *.tlog and frames/"
            config.say(f"fetching latest session {sid} ({mode_note}) from {target}:{cfg['prefix']}/logs/{sid}/ -> {session_dir}")
            if shutil.which("rsync") is None:
                ssh.download_dir(
                    f"{cfg['prefix']}/logs/{sid}",
                    session_dir,
                    triage_only=(not full_fetch),
                )
            else:
                rsync_args = ["-a"]
                if not full_fetch:
                    rsync_args.extend(RSYNC_TRIAGE_FILTERS)
                rsync_args.extend(["--", f"{target}:{cfg['prefix']}/logs/{sid}/", session_dir + "/"])
                ssh.rsync_cmd(rsync_args)
        return _print_triage_report(session_dir, repo_abs, siblings, tail_lines)
    finally:
        if temp_holder is not None:
            temp_holder.cleanup()
