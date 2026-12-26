"""Standalone loopback e2e soak and failover test for rtms_udp_node.

Exercises sustained multi-chunk traffic (WorldState 2072 B,
ObjectDetectionFrame 1432 B, PoseObservation 64 B, Pose3d 112 B) between two
full launcher sessions over localhost UDP, plus mid-run SIGKILL and automatic
boot_id restart recovery (REQ-SAFE-27, REQ-CONTRACT-03, REQ-RT-06).
"""

import glob
import json
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles
from talOS.build.udp_ports import udp_ports

SESSION_DURATION_S = 14
LAUNCH_TIMEOUT_S = 90
DESCRIBE_TIMEOUT_S = 60
WARMUP_POLL_INTERVAL_S = 0.05
WARMUP_MAX_POLLS = 180
WARMUP_MIN_IMPORTED = 30
FAILOVER_KILL_COUNT = 3
FAILOVER_POLL_INTERVAL_S = 0.05
FAILOVER_MAX_POLLS = 120
MAX_RESYNC_LATENCY_MS = 500.0
MAX_CLOCK_UNCERTAINTY_US = 2000


def build_runfiles_workspace(tmp_dir, r):
    """Creates a bazel-bin symlink layout over Bazel runfiles for launcher."""
    launcher_path = r.Rlocation("_main/talOS/launcher/launcher")
    if not launcher_path or not os.path.exists(launcher_path):
        raise RuntimeError("missing launcher in runfiles")
    root = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(launcher_path)))
    )
    main_dir = os.path.join(root, "_main")
    work_dir = os.path.join(tmp_dir, "ws")
    bazel_bin = os.path.join(work_dir, "bazel-bin")
    os.makedirs(bazel_bin)
    for entry in os.listdir(main_dir):
        if entry == "bazel-bin":
            continue
        src = os.path.join(main_dir, entry)
        os.symlink(src, os.path.join(work_dir, entry))
        if entry != "external":
            os.symlink(src, os.path.join(bazel_bin, entry))
    os.symlink(root, os.path.join(bazel_bin, "external"))
    env = dict(os.environ, **(r.EnvVars() or {}))
    env["RUNFILES_DIR"] = root
    env.pop("BUILD_WORKSPACE_DIRECTORY", None)
    return work_dir, launcher_path, env


def make_toml(*, name, ctrl_port, local_port, bind_port, peer_port, role,
              period_us, export_topics, import_topics):
    exports = ", ".join(f'"{t}"' for t in export_topics)
    imports = ", ".join(f'"{t}"' for t in import_topics)
    return f"""[robot]
name = "{name}"
period_us = 20000
command_timeout_us = 100000
commissioned = false
simulation_only = true
controller_address = "127.0.0.1"
controller_port = {ctrl_port}
local_port = {local_port}
sim_gateway = "//talOS/simulation:sim_gateway"

[subsystems.synthetic_peer_node]
node = "//talOS/rtms_udp/cross_host:synthetic_peer_node"
period_us = {period_us}
role = "{role}"

[subsystems.rtms_udp]
node = "//talOS/rtms_udp:rtms_udp_node"
critical = false
period_us = 20000
bind_address = "127.0.0.1"
bind_port = {bind_port}
peer_address = "127.0.0.1"
peer_port = {peer_port}
export_topics = [{exports}]
import_topics = [{imports}]
sync_stale_timeout_us = 200000
max_rtt_us = 50000
"""


def wait_for_session_start(proc, name):
    """Reads unbuffered launcher stdout until the supervision session starts."""
    lines = []
    while True:
        raw = proc.stdout.readline()
        if not raw:
            break
        line = raw.decode("utf-8", errors="replace")
        lines.append(line)
        if "[launcher] Starting session" in line:
            return lines
    rc = proc.wait(timeout=10)
    raise RuntimeError(
        f"launcher {name} exited early ({rc}):\n{''.join(lines)}"
    )


def wait_step_on_pipes(procs, log_buffers, interval_s):
    """Waits up to interval_s on active launcher pipes without bare sleep."""
    fd_map = {}
    for idx, proc in enumerate(procs):
        if proc.stdout is not None and not proc.stdout.closed and proc.poll() is None:
            fd_map[proc.stdout] = idx
    if not fd_map:
        return
    readable, _, _ = select.select(list(fd_map.keys()), [], [], interval_s)
    for stream in readable:
        idx = fd_map[stream]
        raw = stream.readline()
        if raw:
            log_buffers[idx].append(raw.decode("utf-8", errors="replace"))


def find_session_dir(out_root):
    dirs = [
        p for p in Path(out_root).iterdir()
        if p.is_dir() and (p / "manifest.json").is_file()
    ]
    if len(dirs) != 1:
        raise RuntimeError(f"expected 1 session dir in {out_root}, got {dirs}")
    return dirs[0]


def dump_records(log_dump, tlog_paths, *, topic=None):
    if not tlog_paths:
        return []
    cmd = [log_dump, "--format", "structured-jsonl"]
    if topic:
        cmd.extend(["--topic", topic])
    cmd.extend(str(p) for p in tlog_paths)
    proc = subprocess.run(
        cmd, capture_output=True, text=True, timeout=DESCRIBE_TIMEOUT_S,
        check=False
    )
    if proc.returncode != 0:
        return []
    records = []
    for line in proc.stdout.splitlines():
        line = line.strip()
        if line:
            records.append(json.loads(line))
    return records


def while_peer_ran(status):
    """The records up to the last in which a relay's last boot heard its peer.

    The sessions do not end together. The host still running then rightly
    reports its peer offline and the clock unsynced. Empty if that boot never
    heard the peer.
    """
    boot_id = status[-1]["decoded"]["local_boot_id"]
    end = 0
    frames = 0
    for i, rec in enumerate(status):
        decoded = rec["decoded"]
        if decoded["local_boot_id"] != boot_id:
            continue
        if decoded["frames_received_count"] > frames:
            frames = decoded["frames_received_count"]
            end = i + 1
    return status[:end]


def read_rtms_pid(manifest_path):
    data = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    for node in data.get("nodes", []):
        if node.get("name") == "rtms_udp":
            return node.get("pid", 0), node.get("restart_count", 0)
    return 0, 0


def preserve_artifacts(out_a, out_b, test_name):
    dest_root = os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR")
    if not dest_root:
        return
    dest = Path(dest_root) / test_name
    if dest.exists():
        shutil.rmtree(dest)
    dest.mkdir(parents=True, exist_ok=True)
    if Path(out_a).exists():
        shutil.copytree(out_a, dest / "host_a")
    if Path(out_b).exists():
        shutil.copytree(out_b, dest / "host_b")


class RtmsUdpCrossHostSoakTest(unittest.TestCase):

    def test_loopback_soak_and_sigkill_failover(self):
        r = runfiles.Create()
        log_dump = r.Rlocation("_main/talOS/launcher/log_dump")
        self.assertTrue(log_dump and os.path.exists(log_dump))

        with tempfile.TemporaryDirectory() as tmp:
            work_dir, launcher, base_env = build_runfiles_workspace(tmp, r)
            udp_a, udp_b = udp_ports()
            ctrl_a, local_a = udp_ports()
            ctrl_b, local_b = udp_ports()

            toml_a = Path(tmp) / "host_a.toml"
            toml_b = Path(tmp) / "host_b.toml"
            out_a = Path(tmp) / "out_a"
            out_b = Path(tmp) / "out_b"
            out_a.mkdir()
            out_b.mkdir()

            toml_a.write_text(
                make_toml(
                    name="soak_host_a",
                    ctrl_port=ctrl_a,
                    local_port=local_a,
                    bind_port=udp_a,
                    peer_port=udp_b,
                    role="rt",
                    period_us=20000,
                    export_topics=["/synthetic_peer_node/state"],
                    import_topics=[
                        "/synthetic_peer_node/status",
                        "/synthetic_peer_node/event",
                        "/synthetic_peer_node/state/se2",
                    ],
                ),
                encoding="utf-8",
            )
            toml_b.write_text(
                make_toml(
                    name="soak_host_b",
                    ctrl_port=ctrl_b,
                    local_port=local_b,
                    bind_port=udp_b,
                    peer_port=udp_a,
                    role="vision",
                    period_us=16667,
                    export_topics=[
                        "/synthetic_peer_node/status",
                        "/synthetic_peer_node/event",
                        "/synthetic_peer_node/state/se2",
                    ],
                    import_topics=["/synthetic_peer_node/state"],
                ),
                encoding="utf-8",
            )

            env_a = dict(base_env)
            env_a["TALOS_SHM_NAMESPACE"] = "rtms_soak_a"
            env_b = dict(base_env)
            env_b["TALOS_SHM_NAMESPACE"] = "rtms_soak_b"

            for cfg, env, label in (
                (toml_a, env_a, "host_a"),
                (toml_b, env_b, "host_b"),
            ):
                desc = subprocess.run(
                    [
                        launcher, "--config", str(cfg), "--describe-only",
                        "--output-dir", str(Path(tmp) / f"desc_{label}"),
                    ],
                    cwd=work_dir,
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=DESCRIBE_TIMEOUT_S,
                    check=False,
                )
                self.assertEqual(
                    desc.returncode, 0,
                    f"--describe-only failed for {label}:\n{desc.stdout}\n{desc.stderr}",
                )

            proc_a = subprocess.Popen(
                [
                    launcher, "--config", str(toml_a), "--sim",
                    "--start-sim-gateway", "--duration-s",
                    str(SESSION_DURATION_S), "--output-dir", str(out_a),
                ],
                cwd=work_dir,
                env=env_a,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
            )
            proc_b = subprocess.Popen(
                [
                    launcher, "--config", str(toml_b), "--sim",
                    "--start-sim-gateway", "--duration-s",
                    str(SESSION_DURATION_S), "--output-dir", str(out_b),
                ],
                cwd=work_dir,
                env=env_b,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
            )

            try:
                logs_a = wait_for_session_start(proc_a, "host_a")
                logs_b = wait_for_session_start(proc_b, "host_b")
                log_buffers = [logs_a, logs_b]
                sess_a = find_session_dir(out_a)
                sess_b = find_session_dir(out_b)

                # Wait via pipe-paced log_dump probes until Host A imports >=
                # WARMUP_MIN_IMPORTED multi-chunk messages before SIGKILL failover.
                warmed = False
                for _ in range(WARMUP_MAX_POLLS):
                    if proc_a.poll() is not None or proc_b.poll() is not None:
                        break
                    recs = dump_records(
                        log_dump,
                        sorted(glob.glob(str(sess_a / "rtms_udp*.tlog"))),
                        topic="/rtms_udp/status",
                    )
                    sends = [
                        rec["decoded"] for rec in recs
                        if rec.get("kind") == "SEND" and rec.get("decoded")
                    ]
                    if sends and sends[-1].get("clock_synced") and sends[-1].get(
                        "messages_imported_count", 0
                    ) >= WARMUP_MIN_IMPORTED:
                        warmed = True
                        break
                    wait_step_on_pipes(
                        (proc_a, proc_b), log_buffers, WARMUP_POLL_INTERVAL_S
                    )
                self.assertTrue(
                    warmed,
                    "Host A did not sync and import warmup traffic.\n"
                    f"Host A:\n{''.join(logs_a)}\nHost B:\n{''.join(logs_b)}",
                )

                # Repeatedly SIGKILL Host B's rtms_udp_node across restarts so
                # launcher backoff crosses sync_stale_timeout_us (200 ms) and
                # Host A raises alert_warning_peer_offline before auto-recovery.
                manifest_b = sess_b / "manifest.json"
                last_killed_pid = 0
                for _ in range(FAILOVER_KILL_COUNT):
                    killed = False
                    for _ in range(FAILOVER_MAX_POLLS):
                        pid, _ = read_rtms_pid(manifest_b)
                        if pid > 0 and pid != last_killed_pid:
                            try:
                                os.kill(pid, signal.SIGKILL)
                                last_killed_pid = pid
                                killed = True
                                break
                            except ProcessLookupError:
                                pass
                        wait_step_on_pipes(
                            (proc_a, proc_b),
                            log_buffers,
                            FAILOVER_POLL_INTERVAL_S,
                        )
                    self.assertTrue(killed, "failed to SIGKILL Host B rtms_udp_node")

                out_a_bytes, _ = proc_a.communicate(timeout=LAUNCH_TIMEOUT_S)
                out_b_bytes, _ = proc_b.communicate(timeout=LAUNCH_TIMEOUT_S)
                out_a_text = "".join(logs_a) + out_a_bytes.decode(
                    "utf-8", errors="replace"
                )
                out_b_text = "".join(logs_b) + out_b_bytes.decode(
                    "utf-8", errors="replace"
                )
                self.assertEqual(proc_a.returncode, 0, f"Host A failed:\n{out_a_text}")
                self.assertEqual(proc_b.returncode, 0, f"Host B failed:\n{out_b_text}")

                status_a = [
                    rec for rec in dump_records(
                        log_dump,
                        sorted(glob.glob(str(sess_a / "rtms_udp*.tlog"))),
                        topic="/rtms_udp/status",
                    )
                    if rec.get("kind") == "SEND" and rec.get("decoded")
                ]
                status_b = [
                    rec for rec in dump_records(
                        log_dump,
                        sorted(glob.glob(str(sess_b / "rtms_udp*.tlog"))),
                        topic="/rtms_udp/status",
                    )
                    if rec.get("kind") == "SEND" and rec.get("decoded")
                ]
                self.assertTrue(status_a)
                self.assertTrue(status_b)

                status_a = while_peer_ran(status_a)
                status_b = while_peer_ran(status_b)
                self.assertTrue(status_a, "host_a never heard host_b")
                self.assertTrue(status_b, "host_b never heard host_a")
                final_a = status_a[-1]["decoded"]
                final_b = status_b[-1]["decoded"]
                # Each ended up following the other's last boot.
                self.assertEqual(final_a["clock_boot_id"], final_b["local_boot_id"])
                self.assertEqual(final_b["clock_boot_id"], final_a["local_boot_id"])

                for label, final in (("host_a", final_a), ("host_b", final_b)):
                    self.assertEqual(
                        final["schema_mismatch_drops_count"], 0, label
                    )
                    self.assertEqual(final["decode_errors_count"], 0, label)
                    self.assertGreater(
                        final["messages_exported_count"], 0, label
                    )
                    self.assertGreater(
                        final["messages_imported_count"], 0, label
                    )

                self.assertGreaterEqual(final_a["peer_boot_resets_count"], 1)
                for label, final in (("host_a", final_a), ("host_b", final_b)):
                    self.assertTrue(final["clock_synced"], label)
                    self.assertLess(
                        final["clock_uncertainty_us"],
                        MAX_CLOCK_UNCERTAINTY_US,
                        label,
                    )

                first_sync_idx = next(
                    i for i, rec in enumerate(status_a)
                    if rec["decoded"].get("clock_synced")
                )
                offline_indices = [
                    i for i, rec in enumerate(status_a)
                    if i > first_sync_idx
                    and rec["decoded"].get("alert_warning_peer_offline")
                ]
                self.assertTrue(
                    offline_indices,
                    "Host A never raised alert_warning_peer_offline after kill",
                )
                last_offline_idx = offline_indices[-1]
                resynced = [
                    rec for rec in status_a[last_offline_idx + 1:]
                    if rec["decoded"].get("clock_synced")
                    and not rec["decoded"].get("alert_warning_peer_offline")
                ]
                self.assertTrue(resynced, "Host A did not resync after restart")
                resync_ms = (
                    resynced[0]["now_ms"] - status_a[last_offline_idx]["now_ms"]
                )
                self.assertLessEqual(resync_ms, MAX_RESYNC_LATENCY_MS)

                # Verify Host A received multi-chunk WorldState + ObjectDetectionFrame
                # and single-chunk PoseObservation with valid translated timestamps.
                peer_a_tlogs = sorted(
                    glob.glob(str(sess_a / "synthetic_peer_node*.tlog"))
                )
                ws_recs = [
                    rec["decoded"] for rec in dump_records(
                        log_dump, peer_a_tlogs,
                        topic="/synthetic_peer_node/status",
                    )
                    if rec.get("kind") in ("READ", "MESSAGE")
                    and rec.get("decoded")
                ]
                self.assertGreater(len(ws_recs), 10)
                last_ws_ns = 0
                for ws in ws_recs:
                    self.assertTrue(ws["valid"])
                    self.assertTrue(ws["pose_valid"])
                    self.assertEqual(ws["object_count"], 2)
                    self.assertGreaterEqual(ws["sample_time_ns"], last_ws_ns)
                    last_ws_ns = ws["sample_time_ns"]
                    self.assertGreater(ws["objects"][0]["last_seen_ns"], 0)
                    self.assertGreater(ws["objects"][1]["last_seen_ns"], 0)

                det_recs = [
                    rec for rec in dump_records(
                        log_dump, peer_a_tlogs,
                        topic="/synthetic_peer_node/event",
                    )
                    if rec.get("kind") in ("READ", "MESSAGE")
                ]
                self.assertGreater(len(det_recs), 10)

                obs_recs = [
                    rec for rec in dump_records(
                        log_dump, peer_a_tlogs,
                        topic="/synthetic_peer_node/state/se2",
                    )
                    if rec.get("kind") in ("READ", "MESSAGE")
                ]
                self.assertGreater(len(obs_recs), 10)

                peer_b_tlogs = sorted(
                    glob.glob(str(sess_b / "synthetic_peer_node*.tlog"))
                )
                pose_recs = [
                    rec for rec in dump_records(
                        log_dump, peer_b_tlogs,
                        topic="/synthetic_peer_node/state",
                    )
                    if rec.get("kind") in ("READ", "MESSAGE")
                ]
                self.assertGreater(len(pose_recs), 10)

            except Exception:
                preserve_artifacts(out_a, out_b, "soak_failure")
                raise
            finally:
                for proc in (proc_a, proc_b):
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()


if __name__ == "__main__":
    unittest.main()
