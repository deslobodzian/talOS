"""Parameterized Linux <-> mac-mini cross-host RTMS-over-UDP runner.

Builds Linux and mac-mini targets (syncing local edits via sync_repo.sh into
~/Documents/Projects/talOS-sync without touching ~/Documents/Projects/talOS),
validates both graphs with --describe-only, runs the live bidirectional session,
optionally executes a SIGKILL/restart failover drill on Mac's rtms_udp_node,
and verifies log_dump metrics on both hosts.
"""

import argparse
import glob
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import tempfile
import time

DEFAULT_LINUX_IP = "10.0.0.165"
DEFAULT_MAC_IP = "10.0.0.37"
DEFAULT_LINUX_PORT = 5810
DEFAULT_MAC_PORT = 5811
DEFAULT_MAC_HOST = "mac-mini"
DEFAULT_MAC_REPO = "Documents/Projects/talOS-sync"
DEFAULT_THEIA_REPO = "Documents/Projects/theia"
DEFAULT_GPU_APRILTAGS_REPO = "Documents/Projects/gpu-apriltags"
DEFAULT_LINUX_REPO = "/home/odin/Documents/talOS"
DEFAULT_SYNC_SCRIPT = "/home/odin/.agents/skills/mac-mini/scripts/sync_repo.sh"
DEFAULT_DURATION_S = 60
THEIA_TRUE_X_M = 2.0
THEIA_TRUE_Y_M = 4.0
THEIA_TRUE_YAW_RAD = 0.0
THEIA_MAX_POS_ERROR_M = 0.05
THEIA_MAX_YAW_ERROR_RAD = 0.05
SSH_CONNECT_TIMEOUT_S = 5
BUILD_TIMEOUT_S = 900
DESCRIBE_TIMEOUT_S = 120
FAILOVER_WARMUP_S = 6.0
FAILOVER_KILL_COUNT = 3
FAILOVER_KILL_POLL_S = 0.03
FAILOVER_KILL_WAIT_S = 2.0
MAX_RESYNC_LATENCY_MS = 500.0
MAX_CLOCK_UNCERTAINTY_US = 2000
MAX_DROP_RATIO = 0.001
MAX_DRIVETRAIN_GAP_MS = 25.0
SIM_PORT_BASE = 20000
SIM_PORT_SPAN = 12000
MAC_TEARDOWN_MARGIN_S = 5
MAC_SYNC_TAIL_GUARD_SAMPLES = 25
MIN_MAC_SYNCED_RECS = 10


def find_two_free_udp_ports(excluded=()):
    """Returns two distinct free local UDP ports below the ephemeral range."""
    held = []
    ports = []
    excluded_set = set(excluded)
    try:
        for port in range(SIM_PORT_BASE, SIM_PORT_BASE + SIM_PORT_SPAN):
            if port in excluded_set:
                continue
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.bind(("0.0.0.0", port))
            except OSError:
                sock.close()
                continue
            held.append(sock)
            ports.append(port)
            if len(ports) == 2:
                return ports[0], ports[1]
    finally:
        for sock in held:
            sock.close()
    raise RuntimeError("failed to allocate two free UDP ports")


def patch_toml_text(text, *, bind_port, peer_address, peer_port,
                    controller_port, local_port):
    """Updates bridge and sim_gateway ports/addresses in a TOML template."""
    replacements = [
        (r'(?m)^controller_port\s*=\s*\d+',
         f'controller_port = {controller_port}'),
        (r'(?m)^local_port\s*=\s*\d+', f'local_port = {local_port}'),
        (r'(?m)^bind_port\s*=\s*\d+', f'bind_port = {bind_port}'),
        (r'(?m)^peer_address\s*=\s*"[^"]+"',
         f'peer_address = "{peer_address}"'),
        (r'(?m)^peer_port\s*=\s*\d+', f'peer_port = {peer_port}'),
    ]
    out = text
    for pattern, repl in replacements:
        out, count = re.subn(pattern, repl, out, count=1)
        if count != 1:
            raise RuntimeError(f"expected 1 match for {pattern}, got {count}")
    return out


def ssh_cmd(mac_host, remote_cmd):
    return [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        f"ConnectTimeout={SSH_CONNECT_TIMEOUT_S}",
        mac_host,
        f"zsh -lc {sh_quote(remote_cmd)}",
    ]


def sh_quote(value):
    return "'" + value.replace("'", "'\"'\"'") + "'"


def run_checked(cmd, *, cwd=None, env=None, timeout_s=None, input_text=None):
    proc = subprocess.run(
        cmd,
        cwd=cwd,
        env=env,
        input=input_text,
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return proc


def dump_tlog_records(log_dump_bin, tlog_paths, *, topic=None, node=None):
    """Runs log_dump --format structured-jsonl and returns parsed records."""
    if not tlog_paths:
        return []
    cmd = [str(log_dump_bin), "--format", "structured-jsonl"]
    if topic:
        cmd.extend(["--topic", topic])
    if node:
        cmd.extend(["--node", node])
    cmd.extend(str(p) for p in tlog_paths)
    proc = run_checked(cmd, timeout_s=DESCRIBE_TIMEOUT_S)
    records = []
    for line in proc.stdout.splitlines():
        line = line.strip()
        if line:
            records.append(json.loads(line))
    return records


def find_session_dir(output_root):
    candidates = [
        p for p in Path(output_root).iterdir()
        if p.is_dir() and (p / "manifest.json").is_file()
    ]
    if len(candidates) != 1:
        raise RuntimeError(
            f"expected 1 session dir under {output_root}, found {candidates}"
        )
    return candidates[0]


def verify_linux_logs(linux_repo, session_dir, failover, *, theia=False):
    log_dump = Path(linux_repo) / "bazel-bin/talOS/launcher/log_dump"
    rtms_tlogs = sorted(glob.glob(str(session_dir / "rtms_udp*.tlog")))
    world_tlogs = sorted(glob.glob(str(session_dir / "world_observer*.tlog")))
    drive_tlogs = sorted(glob.glob(str(session_dir / "drivetrain*.tlog")))
    pose_tlogs = sorted(glob.glob(str(session_dir / "pose_estimator*.tlog")))

    status_recs = [
        r for r in dump_tlog_records(
            log_dump, rtms_tlogs, topic="/rtms_udp/status")
        if r.get("kind") == "SEND" and r.get("decoded")
    ]
    if not status_recs:
        raise RuntimeError("no /rtms_udp/status SEND records on Linux")

    final = status_recs[-1]["decoded"]
    print(f"[linux] rtms_udp final status: {json.dumps(final)}")

    if final["schema_mismatch_drops_count"] != 0:
        raise RuntimeError(
            f"Linux schema_mismatch_drops_count={final['schema_mismatch_drops_count']}"
        )
    if final["decode_errors_count"] != 0:
        raise RuntimeError(
            f"Linux decode_errors_count={final['decode_errors_count']}"
        )
    if final["messages_exported_count"] <= 0:
        raise RuntimeError("Linux messages_exported_count == 0")
    if final["messages_imported_count"] <= 0:
        raise RuntimeError("Linux messages_imported_count == 0")

    synced_recs = [
        r for r in status_recs if r["decoded"].get("clock_synced")
    ]
    if not synced_recs or not final.get("clock_synced"):
        raise RuntimeError("Linux rtms_udp not clock_synced at end of session")
    steady_uncert = max(
        r["decoded"]["clock_uncertainty_us"] for r in synced_recs[-10:]
    )
    if steady_uncert >= MAX_CLOCK_UNCERTAINTY_US:
        raise RuntimeError(
            f"Linux steady max clock_uncertainty_us={steady_uncert} >= {MAX_CLOCK_UNCERTAINTY_US}"
        )

    total_rx = max(1, final["frames_received_count"])
    drop_count = (
        final["reassembly_drops_count"]
        + final["reassembly_evictions_count"]
    )
    drop_ratio = drop_count / total_rx
    if not failover and drop_ratio >= MAX_DROP_RATIO:
        raise RuntimeError(
            f"Linux drop ratio {drop_ratio:.5f} >= {MAX_DROP_RATIO} "
            f"(drops={drop_count}, frames={total_rx})"
        )

    # Check WorldObserver received valid WorldState with monotonic timestamps.
    world_recs = [
        r for r in dump_tlog_records(
            log_dump, world_tlogs, topic="/world/state")
        if r.get("kind") in ("READ", "MESSAGE") and r.get("decoded")
    ]
    if theia:
        # Theia's default test layout contains AprilTags only (no ML object
        # detections), so verify valid WorldState snapshots with pose_valid=true
        # and monotonic timestamps crossed the 2072 B 2-chunk UDP bridge.
        valid_world = [
            r["decoded"] for r in world_recs
            if r["decoded"].get("valid") and r["decoded"].get("pose_valid")
        ]
        if not valid_world:
            raise RuntimeError(
                "Linux world_observer received no valid WorldState in --theia mode"
            )
        last_ts = 0
        for w in valid_world:
            ts = w["sample_time_ns"]
            if ts < last_ts:
                raise RuntimeError(
                    f"non-monotonic WorldState sample_time_ns: {ts} < {last_ts}"
                )
            last_ts = ts
        print(
            f"[linux] world_observer valid WorldState frames={len(valid_world)}, "
            f"last_object_count={valid_world[-1]['object_count']}"
        )
    else:
        valid_world = [
            r["decoded"] for r in world_recs
            if r["decoded"].get("valid") and r["decoded"].get("pose_valid")
            and r["decoded"].get("object_count", 0) >= 1
        ]
        if not valid_world:
            raise RuntimeError("Linux world_observer received no valid WorldState")
        last_ts = 0
        for w in valid_world:
            ts = w["sample_time_ns"]
            if ts < last_ts:
                raise RuntimeError(
                    f"non-monotonic WorldState sample_time_ns: {ts} < {last_ts}"
                )
            last_ts = ts
            obj0 = w["objects"][0]
            if obj0["last_seen_ns"] <= 0:
                raise RuntimeError("WorldState objects[0].last_seen_ns <= 0")
        print(
            f"[linux] world_observer valid WorldState frames={len(valid_world)}, "
            f"last_object_count={valid_world[-1]['object_count']}, "
            f"last_seen_ns={valid_world[-1]['objects'][0]['last_seen_ns']}"
        )

    # Check PoseEstimator accepted Mac vision PoseObservation messages.
    pose_recs = [
        r for r in dump_tlog_records(
            log_dump, pose_tlogs, topic="/pose_estimator/state")
        if r.get("kind") == "SEND" and r.get("decoded")
    ]
    if not pose_recs or pose_recs[-1]["decoded"].get(
        "observation_accepted_count", 0
    ) <= 0:
        raise RuntimeError(
            "Linux pose_estimator accepted 0 observations from vision"
        )
    final_pose = pose_recs[-1]["decoded"]
    print(
        "[linux] pose_estimator observation_accepted_count="
        f"{final_pose['observation_accepted_count']} "
        f"pose=({final_pose['pose']['x_m']:.4f}, "
        f"{final_pose['pose']['y_m']:.4f}, "
        f"{final_pose['pose']['yaw_rad']:.4f})"
    )
    if theia:
        dx = abs(final_pose["pose"]["x_m"] - THEIA_TRUE_X_M)
        dy = abs(final_pose["pose"]["y_m"] - THEIA_TRUE_Y_M)
        dyaw = abs(final_pose["pose"]["yaw_rad"] - THEIA_TRUE_YAW_RAD)
        if (
            dx > THEIA_MAX_POS_ERROR_M
            or dy > THEIA_MAX_POS_ERROR_M
            or dyaw > THEIA_MAX_YAW_ERROR_RAD
        ):
            raise RuntimeError(
                f"Linux pose_estimator failed to converge to Theia truth "
                f"(dx={dx:.4f}m, dy={dy:.4f}m, dyaw={dyaw:.4f}rad)"
            )

    # Check Linux drivetrain RT ticks (no missed ticks > MAX_DRIVETRAIN_GAP_MS).
    drive_recs = [
        r for r in dump_tlog_records(
            log_dump, drive_tlogs, topic="/drivetrain/state")
        if r.get("kind") == "SEND"
    ]
    if len(drive_recs) < 20:
        raise RuntimeError("too few Linux drivetrain SEND records")
    max_gap_ms = max(
        drive_recs[i]["now_ms"] - drive_recs[i - 1]["now_ms"]
        for i in range(1, len(drive_recs))
    )
    print(f"[linux] drivetrain ticks={len(drive_recs)}, max_gap_ms={max_gap_ms:.2f}")
    if max_gap_ms > MAX_DRIVETRAIN_GAP_MS:
        raise RuntimeError(
            f"Linux drivetrain RT tick gap {max_gap_ms:.2f} ms > {MAX_DRIVETRAIN_GAP_MS} ms"
        )

    if failover:
        if final["peer_boot_resets_count"] < 1:
            raise RuntimeError(
                f"expected peer_boot_resets_count >= 1, got {final['peer_boot_resets_count']}"
            )
        first_sync_idx = next(
            i for i, r in enumerate(status_recs)
            if r["decoded"].get("clock_synced")
        )
        offline_indices = [
            i for i, r in enumerate(status_recs)
            if i > first_sync_idx
            and r["decoded"].get("alert_warning_peer_offline")
        ]
        if not offline_indices:
            raise RuntimeError(
                "alert_warning_peer_offline never went true after mid-run kill"
            )
        first_offline_idx = offline_indices[0]
        last_offline_idx = offline_indices[-1]
        resynced_recs = [
            r for r in status_recs[last_offline_idx + 1:]
            if r["decoded"].get("clock_synced")
            and not r["decoded"].get("alert_warning_peer_offline")
        ]
        if not resynced_recs:
            raise RuntimeError("Linux rtms_udp did not resync after restart")
        resync_ms = (
            resynced_recs[0]["now_ms"] - status_recs[last_offline_idx]["now_ms"]
        )
        print(
            f"[linux] failover verified: offline_at={status_recs[first_offline_idx]['now_ms']:.1f}ms, "
            f"resync_ms={resync_ms:.1f}ms, peer_boot_resets_count={final['peer_boot_resets_count']}"
        )
        if resync_ms > MAX_RESYNC_LATENCY_MS:
            raise RuntimeError(
                f"resync latency {resync_ms:.1f} ms > {MAX_RESYNC_LATENCY_MS} ms"
            )


def verify_mac_logs(mac_host, mac_repo, mac_out, failover):
    remote_py = (
        f"cd {mac_repo} && "
        f"SESS=$(ls -d {mac_out}/*/) && "
        "bazel-bin/talOS/launcher/log_dump --format structured-jsonl "
        "--topic /rtms_udp/status ${SESS}rtms_udp*.tlog"
    )
    proc = run_checked(ssh_cmd(mac_host, remote_py), timeout_s=DESCRIBE_TIMEOUT_S)
    recs = [
        json.loads(line) for line in proc.stdout.splitlines()
        if line.strip()
    ]
    send_recs = [
        r["decoded"] for r in recs
        if r.get("kind") == "SEND" and r.get("decoded")
    ]
    if not send_recs:
        raise RuntimeError("no /rtms_udp/status SEND records on mac-mini")
    final = send_recs[-1]
    print(f"[mac] rtms_udp final status: {json.dumps(final)}")
    if final["schema_mismatch_drops_count"] != 0:
        raise RuntimeError(
            f"Mac schema_mismatch_drops_count={final['schema_mismatch_drops_count']}"
        )
    if final["decode_errors_count"] != 0:
        raise RuntimeError(
            f"Mac decode_errors_count={final['decode_errors_count']}"
        )
    if final["messages_exported_count"] <= 0:
        raise RuntimeError("Mac messages_exported_count == 0")
    if final["messages_imported_count"] <= 0:
        raise RuntimeError("Mac messages_imported_count == 0")

    synced_recs = [r for r in send_recs if r.get("clock_synced")]
    if len(synced_recs) < MIN_MAC_SYNCED_RECS:
        raise RuntimeError(
            f"Mac rtms_udp reached clock_synced for only {len(synced_recs)} samples"
        )
    first_sync_idx = next(
        i for i, r in enumerate(send_recs) if r.get("clock_synced")
    )
    tail_guard_end = max(
        first_sync_idx + 1, len(send_recs) - MAC_SYNC_TAIL_GUARD_SAMPLES
    )
    if not failover:
        lost_sync = [
            i for i in range(first_sync_idx, tail_guard_end)
            if not send_recs[i].get("clock_synced")
        ]
        if lost_sync:
            raise RuntimeError(
                f"Mac rtms_udp lost clock_synced mid-run at indices {lost_sync[:5]}"
            )
    steady_uncert = max(
        r["clock_uncertainty_us"] for r in synced_recs[-10:]
    )
    if steady_uncert >= MAX_CLOCK_UNCERTAINTY_US:
        raise RuntimeError(
            f"Mac steady max clock_uncertainty_us={steady_uncert} >= {MAX_CLOCK_UNCERTAINTY_US}"
        )

    total_rx = max(1, final["frames_received_count"])
    drop_count = (
        final["reassembly_drops_count"] + final["reassembly_evictions_count"]
    )
    drop_ratio = drop_count / total_rx
    if drop_ratio >= MAX_DROP_RATIO:
        raise RuntimeError(
            f"Mac drop ratio {drop_ratio:.5f} >= {MAX_DROP_RATIO} "
            f"(drops={drop_count}, frames={total_rx})"
        )


def wait_for_linux_sync(
    linux_repo, linux_out, linux_proc, mac_proc, timeout_s=20.0
):
    """Waits until Linux rtms_udp logs clock_synced=true before failover."""
    log_dump = Path(linux_repo) / "bazel-bin/talOS/launcher/log_dump"
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if linux_proc.poll() is not None or mac_proc.poll() is not None:
            l_out = linux_proc.stdout.read() if linux_proc.stdout else ""
            m_out = mac_proc.stdout.read() if mac_proc.stdout else ""
            raise RuntimeError(
                f"launcher exited before initial sync "
                f"(linux_rc={linux_proc.poll()}, mac_rc={mac_proc.poll()}):\n"
                f"linux:\n{l_out}\nmac:\n{m_out}"
            )
        tlogs = sorted(glob.glob(str(linux_out / "*" / "rtms_udp*.tlog")))
        if tlogs:
            try:
                recs = dump_tlog_records(
                    log_dump, tlogs, topic="/rtms_udp/status"
                )
            except RuntimeError:
                recs = []
            for rec in recs:
                decoded = rec.get("decoded")
                if rec.get("kind") == "SEND" and decoded and decoded.get(
                    "clock_synced"
                ):
                    return
        time.sleep(0.1)
    raise RuntimeError("Linux rtms_udp did not reach initial clock_synced=true")


def stop_mac_launcher(mac_host, mac_pid_file):
    """Gracefully SIGTERMs remote Mac launcher PID after Linux completes."""
    stop_cmd = (
        f"if [ -f {mac_pid_file} ]; then "
        f"read -r pid _pgid < {mac_pid_file} || true; "
        'if [ -n "${pid:-}" ]; then kill -TERM "$pid" 2>/dev/null || true; fi; '
        "fi"
    )
    run_checked(ssh_cmd(mac_host, stop_cmd), timeout_s=15)


def cleanup_mac_remote(mac_host, mac_toml, mac_out, mac_desc, mac_pid_file):
    """Kills any remaining remote Mac PGID/children and deletes temp files."""
    cleanup_cmd = (
        f"if [ -f {mac_pid_file} ]; then "
        f"read -r _pid pgid < {mac_pid_file} || true; "
        'if [ -n "${pgid:-}" ]; then '
        'kill -TERM -"$pgid" 2>/dev/null || true; '
        'if kill -0 -"$pgid" 2>/dev/null; then sleep 0.5; '
        'kill -KILL -"$pgid" 2>/dev/null || true; fi; '
        "fi; "
        "fi; "
        f"pkill -KILL -f {sh_quote(mac_out)} 2>/dev/null || true; "
        f"pkill -KILL -f {sh_quote(mac_toml)} 2>/dev/null || true; "
        f"rm -rf {mac_toml} {mac_out} {mac_desc} {mac_pid_file}"
    )
    run_checked(ssh_cmd(mac_host, cleanup_cmd), timeout_s=20)


def trigger_mac_failover(mac_host, mac_out):
    """SIGKILLs Mac's rtms_udp_node repeatedly to trigger >200 ms peer offline
    before launcher automatically respawns it with a new boot_id."""
    for attempt in range(FAILOVER_KILL_COUNT):
        deadline = time.monotonic() + FAILOVER_KILL_WAIT_S
        killed = False
        while time.monotonic() < deadline:
            cmd = (
                f"pkill -KILL -f "
                f"{sh_quote('rtms_udp_node.*' + mac_out)} || true"
            )
            # Check with pgrep first so we know a process was actually killed.
            check_cmd = (
                f"pids=$(pgrep -f {sh_quote('rtms_udp_node.*' + mac_out)} || true); "
                "if [ -n \"$pids\" ]; then kill -KILL $pids && echo KILLED:$pids; fi"
            )
            proc = run_checked(ssh_cmd(mac_host, check_cmd), timeout_s=10)
            if "KILLED:" in proc.stdout:
                print(
                    f"[failover] attempt {attempt + 1}/{FAILOVER_KILL_COUNT}: "
                    f"{proc.stdout.strip()}"
                )
                killed = True
                break
            time.sleep(FAILOVER_KILL_POLL_S)
        if not killed:
            raise RuntimeError(
                f"could not locate Mac rtms_udp_node for failover kill #{attempt + 1}"
            )
        time.sleep(FAILOVER_KILL_POLL_S)


def main():
    parser = argparse.ArgumentParser(
        description="Run Linux <-> mac-mini cross-host RTMS-over-UDP session."
    )
    parser.add_argument("--linux-ip", default=DEFAULT_LINUX_IP)
    parser.add_argument("--mac-ip", default=DEFAULT_MAC_IP)
    parser.add_argument("--linux-port", type=int, default=DEFAULT_LINUX_PORT)
    parser.add_argument("--mac-port", type=int, default=DEFAULT_MAC_PORT)
    parser.add_argument("--mac-host", default=DEFAULT_MAC_HOST)
    parser.add_argument("--mac-repo", default=DEFAULT_MAC_REPO)
    parser.add_argument("--theia", action="store_true")
    parser.add_argument("--theia-repo", default=DEFAULT_THEIA_REPO)
    parser.add_argument("--gpu-apriltags-repo", default=DEFAULT_GPU_APRILTAGS_REPO)
    parser.add_argument("--no-rasterize", action="store_true")
    parser.add_argument("--linux-repo", default=DEFAULT_LINUX_REPO)
    parser.add_argument("--duration-s", type=int, default=DEFAULT_DURATION_S)
    parser.add_argument("--failover", action="store_true")
    parser.add_argument("--asan", action="store_true")
    parser.add_argument("--skip-sync", action="store_true")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--output-dir", default="")
    args = parser.parse_args()

    linux_repo = Path(args.linux_repo)
    linux_targets = [
        "//talOS/launcher:launcher",
        "//talOS/bridge:hardware_node",
        "//talOS/simulation:sim_gateway",
        "//talOS/launcher:log_dump",
        "//talOS/rtms_udp:rtms_udp_node",
        "//frc/integration/cross_host:drivetrain",
        "//frc/integration/cross_host:pose_estimator",
        "//frc/integration/cross_host:ego_pose3d",
        "//frc/integration/cross_host:world_observer",
    ]
    mac_targets = [
        "//talOS/launcher:launcher",
        "//talOS/bridge:hardware_node",
        "//talOS/simulation:sim_gateway",
        "//talOS/launcher:log_dump",
        "//talOS/rtms_udp:rtms_udp_node",
        "//frc/integration/cross_host:world",
    ]
    if not args.theia:
        mac_targets.append("//frc/integration/cross_host:vision")

    if not args.skip_sync:
        print(f"Syncing {linux_repo} -> {args.mac_host}:{args.mac_repo}...")
        run_checked(
            ["bash", DEFAULT_SYNC_SCRIPT, str(linux_repo), args.mac_repo],
            timeout_s=BUILD_TIMEOUT_S,
        )

    if not args.skip_build:
        linux_build_cmd = ["bazel", "build"]
        if args.asan:
            linux_build_cmd.append("--config=asan")
        linux_build_cmd.extend(linux_targets)
        print("Building Linux targets...")
        run_checked(linux_build_cmd, cwd=linux_repo, timeout_s=BUILD_TIMEOUT_S)

        mac_build_cmd = (
            f"cd {args.mac_repo} && bazel build " + " ".join(mac_targets)
        )
        print(f"Building mac-mini targets in {args.mac_repo}...")
        run_checked(
            ssh_cmd(args.mac_host, mac_build_cmd),
            timeout_s=BUILD_TIMEOUT_S,
        )
        if args.theia:
            theia_build_cmd = (
                f"cd $HOME/{args.theia_repo}/adapters/talos && "
                f"bazel --bazelrc=$HOME/{args.mac_repo}/talos.bazelrc build "
                f"--override_module=talos=$HOME/{args.mac_repo} "
                f"--override_module=gpu_apriltags=$HOME/{args.gpu_apriltags_repo} "
                "--experimental_cc_implementation_deps //:vision_server"
            )
            print(f"Building Theia vision_server on {args.mac_host}...")
            run_checked(
                ssh_cmd(args.mac_host, theia_build_cmd),
                timeout_s=BUILD_TIMEOUT_S,
            )

    ctrl_l, local_l = find_two_free_udp_ports(
        excluded=(args.linux_port, args.mac_port)
    )
    linux_template = (
        "frc/integration/cross_host/testdata/linux_rt_theia.toml"
        if args.theia
        else "frc/integration/cross_host/testdata/linux_rt.toml"
    )
    mac_template = (
        "frc/integration/cross_host/testdata/mac_theia_vision.toml"
        if args.theia
        else "frc/integration/cross_host/testdata/mac_vision.toml"
    )
    linux_toml_text = patch_toml_text(
        (linux_repo / linux_template).read_text(encoding="utf-8"),
        bind_port=args.linux_port,
        peer_address=args.mac_ip,
        peer_port=args.mac_port,
        controller_port=ctrl_l,
        local_port=local_l,
    )
    mac_toml_text = patch_toml_text(
        (linux_repo / mac_template).read_text(encoding="utf-8"),
        bind_port=args.mac_port,
        peer_address=args.linux_ip,
        peer_port=args.linux_port,
        controller_port=5822,
        local_port=5823,
    )
    if args.theia:
        mac_home = run_checked(
            ssh_cmd(args.mac_host, "printf %s \"$HOME\""),
            timeout_s=15,
        ).stdout.strip()
        theia_bin = (
            f"{mac_home}/{args.theia_repo}/adapters/talos/bazel-bin/vision_server"
        )
        theia_layout = (
            f"{mac_home}/{args.theia_repo}/adapters/talos/testdata/test_field_layout.json"
        )
        mac_toml_text = (
            mac_toml_text.replace("__THEIA_VISION_SERVER_BIN__", theia_bin)
            .replace("__THEIA_FIELD_LAYOUT_PATH__", theia_layout)
            .replace(
                "__THEIA_RASTERIZE__",
                "false" if args.no_rasterize else "true",
            )
        )

    run_id = int(time.time())
    with tempfile.TemporaryDirectory(prefix="cross_host_") as tmp_str:
        tmp_dir = Path(tmp_str)
        linux_toml = tmp_dir / "linux_rt.toml"
        linux_toml.write_text(linux_toml_text, encoding="utf-8")
        linux_out = (
            Path(args.output_dir) / "linux"
            if args.output_dir
            else tmp_dir / "linux_out"
        )
        linux_out.mkdir(parents=True, exist_ok=True)
        mac_toml = f"/tmp/cross_host_mac_{run_id}.toml"
        mac_out = f"/tmp/cross_host_mac_out_{run_id}"
        mac_desc = f"/tmp/cross_host_mac_desc_{run_id}"
        mac_pid_file = f"/tmp/cross_host_mac_{run_id}.pid"

        linux_proc = None
        mac_proc = None
        try:
            run_checked(
                ssh_cmd(
                    args.mac_host,
                    f"cat > {mac_toml} && mkdir -p {mac_out}",
                ),
                input_text=mac_toml_text,
                timeout_s=30,
            )

            linux_launcher = str(
                linux_repo / "bazel-bin/talOS/launcher/launcher"
            )
            linux_env = dict(os.environ)
            linux_env["TALOS_SHM_NAMESPACE"] = f"ch_linux_{run_id}"

            print("Running --describe-only on Linux and mac-mini...")
            linux_desc_cmd = [
                linux_launcher,
                "--config",
                str(linux_toml),
                "--describe-only",
                "--output-dir",
                str(tmp_dir / "linux_desc"),
            ]
            if args.theia:
                linux_desc_cmd.extend(
                    ["--sim", "--start-sim-gateway", "--sim-gateway-arg", "--physics"]
                )
            run_checked(
                linux_desc_cmd,
                cwd=linux_repo,
                env=linux_env,
                timeout_s=DESCRIBE_TIMEOUT_S,
            )
            mac_desc_sim = "--sim --allow-graph-errors " if args.theia else ""
            mac_desc_proc = run_checked(
                ssh_cmd(
                    args.mac_host,
                    f"cd {args.mac_repo} && TALOS_SHM_NAMESPACE=ch_mac_{run_id} "
                    f"bazel-bin/talOS/launcher/launcher --config {mac_toml} "
                    f"{mac_desc_sim}--describe-only --output-dir {mac_desc}",
                ),
                timeout_s=DESCRIBE_TIMEOUT_S,
            )
            if args.theia:
                # Only the standalone //:vision_server rule-vs-node-name lint is
                # expected; any topic/schema/node-probe error must still fail.
                for line in mac_desc_proc.stderr.splitlines():
                    stripped = line.strip()
                    if stripped.startswith("error:") and (
                        "is built by '//:vision_server'" not in stripped
                    ):
                        raise RuntimeError(
                            f"unexpected Mac --describe-only error: {stripped}\n"
                            f"{mac_desc_proc.stderr}"
                        )

            print(
                f"Starting {args.duration_s}s cross-host run "
                f"({args.linux_ip}:{args.linux_port} <-> "
                f"{args.mac_ip}:{args.mac_port})..."
            )
            linux_run_cmd = [
                linux_launcher,
                "--config",
                str(linux_toml),
                "--sim",
                "--start-sim-gateway",
                "--duration-s",
                str(args.duration_s),
                "--output-dir",
                str(linux_out),
            ]
            if args.theia:
                linux_run_cmd.extend(["--sim-gateway-arg", "--physics"])
            linux_proc = subprocess.Popen(
                linux_run_cmd,
                cwd=linux_repo,
                env=linux_env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            py_pgid_wrapper = (
                "import os, signal, subprocess, sys; "
                "p = subprocess.Popen(sys.argv[2:], start_new_session=True); "
                "f = open(sys.argv[1], 'w'); "
                "f.write(f'{p.pid} {p.pid}\\n'); "
                "f.close(); "
                "fwd = lambda s, _: os.killpg(p.pid, s) if p.poll() is None else None; "
                "signal.signal(signal.SIGTERM, fwd); "
                "signal.signal(signal.SIGHUP, fwd); "
                "sys.exit(p.wait())"
            )
            mac_duration_s = args.duration_s + MAC_TEARDOWN_MARGIN_S
            mac_sim_gateway_flag = (
                "--allow-graph-errors " if args.theia else "--start-sim-gateway "
            )
            mac_launch_cmd = (
                f"cd {args.mac_repo} && TALOS_SHM_NAMESPACE=ch_mac_{run_id} "
                f"python3 -c {sh_quote(py_pgid_wrapper)} {mac_pid_file} "
                f"bazel-bin/talOS/launcher/launcher --config {mac_toml} "
                f"--sim {mac_sim_gateway_flag}--duration-s {mac_duration_s} "
                f"--output-dir {mac_out}"
            )
            mac_proc = subprocess.Popen(
                ssh_cmd(args.mac_host, mac_launch_cmd),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )

            if args.failover:
                wait_for_linux_sync(linux_repo, linux_out, linux_proc, mac_proc)
                time.sleep(min(FAILOVER_WARMUP_S, 2.0))
                trigger_mac_failover(args.mac_host, mac_out)

            linux_out_text, _ = linux_proc.communicate(
                timeout=args.duration_s + DESCRIBE_TIMEOUT_S
            )
            if linux_proc.returncode != 0:
                raise RuntimeError(
                    f"Linux launcher failed ({linux_proc.returncode}):\n{linux_out_text}"
                )
            stop_mac_launcher(args.mac_host, mac_pid_file)
            mac_out_text, _ = mac_proc.communicate(timeout=DESCRIBE_TIMEOUT_S)
            if mac_proc.returncode != 0:
                raise RuntimeError(
                    f"Mac launcher failed ({mac_proc.returncode}):\n{mac_out_text}"
                )

            linux_session = find_session_dir(linux_out)
            verify_linux_logs(
                linux_repo, linux_session, args.failover, theia=args.theia
            )
            verify_mac_logs(
                args.mac_host, args.mac_repo, mac_out, args.failover
            )
        finally:
            for proc in (linux_proc, mac_proc):
                if proc is not None and proc.poll() is None:
                    proc.kill()
                    proc.wait()
            try:
                cleanup_mac_remote(
                    args.mac_host, mac_toml, mac_out, mac_desc, mac_pid_file
                )
            except Exception as cleanup_err:
                print(
                    f"Warning: remote macOS cleanup failed: {cleanup_err}",
                    file=sys.stderr,
                )

    print("Cross-host verification PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
