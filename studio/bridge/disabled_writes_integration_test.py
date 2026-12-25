"""Loopback HTTP + real RTMS integration tests for studio_bridge disabled-only
writes (REQ-SAFE-35, REQ-SAFE-49)."""

from _posixshmem import shm_unlink
import json
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge_client import (LOOPBACK_HOST, TEXT, bridge_binaries, frame_of, http_json,
                           http_request, running_bridge, stop, upgrade)

REGISTRY_TOPIC = "/talos_registry.7"
MAX_REFRESHES = 20
DISABLED_WRITES_TOPICS = (
    "/hw/state",
    "/hw/state/driver_station",
    "/talos/status/tuning",
    "/autonomous/state",
    "/autonomous/command/select",
    "/talos/command/tuning",
    "/talos/command/param",
)

try:
    from talOS.memory.shm_name import shm_name as _shm_name
except ModuleNotFoundError:
    def _shm_name(topic, namespace):
        """Matches talos::ShmObjectName (talOS/memory/shared_memory_ptr.h)."""
        if topic.startswith("/~"):
            return topic
        mapped = "/" + topic.lstrip("/").replace("/", ".")
        if not namespace:
            return mapped
        value = 0xCBF29CE484222325
        for byte in namespace.encode() + b"\0" + mapped.encode():
            value = ((value ^ byte) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
        return f"/~{value:016x}"


def _unlink_shm(topic, namespace):
    try:
        shm_unlink(_shm_name(topic, namespace))
    except FileNotFoundError:
        pass


def _isolated_env(test_case, prefix, topics):
    run_id = secrets.token_hex(6)
    namespace = f"{prefix}_{run_id}"
    telemetry_topic = f"/test/{prefix}/tlm_{run_id}"
    for topic in (telemetry_topic, REGISTRY_TOPIC, *topics):
        test_case.addCleanup(_unlink_shm, topic, namespace)
    env = dict(os.environ)
    env["TALOS_SHM_NAMESPACE"] = namespace
    return env, telemetry_topic

ROBOT_TOML_TEMPLATE = """\
# Integration test robot comment
[robot]
name = "integration_bot"
period_us = 10000
command_timeout_us = 500000
commissioned = false # safety flag

[studio]
allow_disabled_writes = true

[field]
length_m = 16.25
width_m = 8.25

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["DoNothing", "TwoPieceCenter"]
default_routine = "TwoPieceCenter"
start_pose_tolerance_m = 0.6
start_heading_tolerance_rad = 0.4

[subsystems.autonomous.pose.midfield]
x_m = 4.5
y_m = 2.25
yaw_rad = 0.0

[subsystems.autonomous.routine.TwoPieceCenter]
start_x_m = 1.5
start_y_m = 2.25
start_yaw_rad = 0.5
steps = ["drive_to midfield", "wait 0.5"]

[subsystems.arm]
node = "//example/arm:node"
period_us = 10000
setpoint_rad = 0.75 # keep setpoint comment

[subsystems.arm.motors.shoulder]
type = "TalonFX"
bus = "can_s2"
can_id = 11 # hardware CAN ID
max_velocity_rps = 80.0
slot0 = { p = 1.5, i = 0.0, d = 0.1, s = 0.2, v = 0.12, a = 0.01, g = 0.35, gravity_type = "ElevatorStatic" } # slot0 comment
cruise_velocity_rps = 40.0
acceleration_rps2 = 80.0
"""

ALLOWED_ORIGIN = "http://127.0.0.1:5173"


def post_json(port, path, payload, extra_headers=None):
    headers = {"Origin": ALLOWED_ORIGIN}
    if extra_headers:
        headers.update(extra_headers)
    return http_json(port, "POST", path, payload, headers=headers, timeout=10)


class RtmsPeer:
    """Synchronous stdin/stdout driver for disabled_writes_rtms_peer."""

    def __init__(self, binary, env):
        self.proc = subprocess.Popen(
            [str(binary)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
        )
        ready = self.proc.stdout.readline().strip()
        if ready != "ready":
            err = self.proc.stderr.read()
            raise AssertionError(
                f"disabled_writes_rtms_peer failed to start: {ready!r}, stderr={err!r}"
            )

    def cmd(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        reply = self.proc.stdout.readline().strip()
        if not reply:
            err = self.proc.stderr.read()
            raise AssertionError(f"peer closed stdout on {line!r}, stderr={err!r}")
        return reply

    def close(self):
        if self.proc.poll() is None:
            try:
                self.proc.stdin.write("quit\n")
                self.proc.stdin.flush()
            except BrokenPipeError:
                pass
        stop([self.proc])
        if self.proc.stdin:
            self.proc.stdin.close()
        if self.proc.stderr:
            self.proc.stderr.close()


class DisabledWritesIntegrationTest(unittest.TestCase):
    # REQ-SAFE-35, REQ-SAFE-49
    def test_describe_default_vs_opt_in(self):
        binaries = bridge_binaries()
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "robot.toml"
            cfg.write_text(ROBOT_TOML_TEMPLATE, encoding="utf-8")

            default_proc = subprocess.run(
                [str(binaries / "studio_bridge"), "--describe", "--config", str(cfg)],
                capture_output=True, text=True, timeout=30,
            )
            self.assertEqual(default_proc.returncode, 0, default_proc.stderr)
            default_sources = json.loads(default_proc.stdout)["sources"]
            for src in default_sources:
                self.assertNotEqual(src["kind"], "SENDER", src)
                self.assertNotEqual(src["name"], "/hw/state", src)

            opt_in_proc = subprocess.run(
                [
                    str(binaries / "studio_bridge"),
                    "--describe",
                    "--config", str(cfg),
                    "--allow-disabled-writes",
                ],
                capture_output=True, text=True, timeout=30,
            )
            self.assertEqual(opt_in_proc.returncode, 0, opt_in_proc.stderr)
            opt_in_sources = json.loads(opt_in_proc.stdout)["sources"]
            by_name = {src["name"]: src for src in opt_in_sources}

            for sender_topic in (
                "/autonomous/command/select",
                "/talos/command/tuning",
                "/talos/command/param",
            ):
                self.assertIn(sender_topic, by_name)
                self.assertEqual(by_name[sender_topic]["kind"], "SENDER")

            for fetcher_topic in (
                "/hw/state",
                "/hw/state/driver_station",
                "/talos/status/tuning",
                "/autonomous/state",
            ):
                self.assertIn(fetcher_topic, by_name)
                self.assertEqual(by_name[fetcher_topic]["kind"], "FETCHER")
                self.assertTrue(by_name[fetcher_topic]["observer"])
                self.assertTrue(by_name[fetcher_topic]["optional"])

            # talos::Node topics use talos::kMessageAlignment (8 B);
            # hardware_node Packet topics use alignof(Packet) (4 B).
            NODE_MESSAGE_ALIGNMENT_BYTES = 8
            HARDWARE_PACKET_ALIGNMENT_BYTES = 4
            for topic, expected_align in (
                ("/autonomous/state", NODE_MESSAGE_ALIGNMENT_BYTES),
                ("/autonomous/command/select", NODE_MESSAGE_ALIGNMENT_BYTES),
                ("/talos/command/param", NODE_MESSAGE_ALIGNMENT_BYTES),
                ("/talos/command/tuning", NODE_MESSAGE_ALIGNMENT_BYTES),
                ("/talos/status/tuning", NODE_MESSAGE_ALIGNMENT_BYTES),
                ("/hw/state", HARDWARE_PACKET_ALIGNMENT_BYTES),
                ("/hw/state/driver_station", HARDWARE_PACKET_ALIGNMENT_BYTES),
            ):
                self.assertEqual(by_name[topic]["alignment"], expected_align, topic)

            # Never write /hw/request/* or /*/target/* from studio_bridge.
            for src in opt_in_sources:
                self.assertFalse(src["name"].startswith("/hw/request/"), src)
                self.assertNotIn("/target/", src["name"], src)

    # REQ-SAFE-35
    def test_default_read_only_mode_refuses_all_writes(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "robot.toml"
            webroot = Path(tmp) / "web"
            webroot.mkdir()
            cfg.write_text(ROBOT_TOML_TEMPLATE, encoding="utf-8")

            env, telemetry_topic = _isolated_env(self, "ro", ())
            with running_bridge(
                telemetry_topic, webroot, "--config", cfg, env=env
            ) as (_, port, _):
                for path in ("/api/capabilities", "/api/auto", "/api/tuning"):
                    status, _, doc = http_json(port, "GET", path, timeout=10)
                    self.assertEqual(status, 200, path)
                    self.assertFalse(doc["writes_enabled"], path)
                    self.assertFalse(doc["disabled_gate"]["allowed"], path)
                    self.assertEqual(doc["disabled_gate"]["reason"], "writes disabled")

                for path in (
                    "/api/auto/select",
                    "/api/tuning/apply",
                    "/api/tuning/reset",
                    "/api/tuning/patch",
                    "/api/tuning/save",
                ):
                    status, headers, doc = post_json(port, path, {})
                    self.assertEqual(status, 405, path)
                    self.assertEqual(headers.get("allow"), "GET", path)
                    self.assertFalse(doc["ok"], path)
                    self.assertEqual(doc["error"], "disabled writes are not enabled")

                opt_status, _, _ = http_request(port, "OPTIONS", "/api/tuning/apply")
                self.assertEqual(opt_status, 405)

    # REQ-SAFE-35, REQ-SAFE-49
    def test_opt_in_disabled_writes_end_to_end_over_rtms_and_disk(self):
        binaries = bridge_binaries()
        peer = None
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "robot.toml"
            webroot = Path(tmp) / "web"
            webroot.mkdir()
            cfg.write_text(ROBOT_TOML_TEMPLATE, encoding="utf-8")

            env, telemetry_topic = _isolated_env(self, "dw", DISABLED_WRITES_TOPICS)
            try:
                peer = RtmsPeer(binaries / "disabled_writes_rtms_peer", env)
                with running_bridge(
                    telemetry_topic,
                    webroot,
                    "--config", cfg,
                    "--allow-disabled-writes",
                    "--config-write-root", tmp,
                    env=env,
                ) as (_, port, _):
                    self.assertEqual(peer.cmd("attach_readers"), "ok")

                    # 1. Security guards on POST / OPTIONS.
                    status, _, _ = post_json(
                        port, "/api/auto/select", {"routine_index": 0},
                        extra_headers={"Origin": "https://evil.example"},
                    )
                    self.assertEqual(status, 403)

                    status, _, _ = http_request(
                        port, "POST", "/api/auto/select",
                        body=b'{"routine_index":0}',
                        headers={"Content-Type": "text/plain", "Origin": ALLOWED_ORIGIN},
                    )
                    self.assertEqual(status, 415)

                    status, _, _ = http_request(
                        port, "POST", "/api/auto/select",
                        body=(b" " * 20_000),
                        headers={
                            "Content-Type": "application/json",
                            "Origin": ALLOWED_ORIGIN,
                        },
                    )
                    self.assertEqual(status, 413)

                    status, headers, _ = http_request(
                        port, "OPTIONS", "/api/tuning/apply",
                        headers={"Origin": ALLOWED_ORIGIN},
                    )
                    self.assertEqual(status, 204)
                    self.assertEqual(
                        headers.get("access-control-allow-origin"), ALLOWED_ORIGIN
                    )

                    # 2. Authoritative disabled gate transitions over real RTMS.
                    for cmds, expected_error in (
                        ((), "hw state stale"),
                        (("hw 1 0",), "ds state stale"),
                        (("hw 0 0", "ds 1 0"), "hw not configured"),
                        (("hw 1 0", "ds 0 0"), "ds disconnected"),
                        (("hw 1 1", "ds 1 0"), "robot enabled"),
                        (("hw 1 0", "ds 1 1"), "robot enabled"),
                    ):
                        for cmd in cmds:
                            self.assertEqual(peer.cmd(cmd), "ok")
                        status, _, doc = post_json(
                            port, "/api/auto/select", {"routine_index": 0}
                        )
                        self.assertEqual(status, 409, expected_error)
                        self.assertEqual(doc["error"], expected_error)

                    # 3. Fresh + configured + connected + disabled: full live flow.
                    def refresh_disabled():
                        self.assertEqual(peer.cmd("hw 1 0"), "ok")
                        self.assertEqual(peer.cmd("ds 1 0"), "ok")

                    refresh_disabled()
                    status, _, caps = http_json(port, "GET", "/api/capabilities", timeout=10)
                    self.assertEqual(status, 200)
                    self.assertTrue(caps["writes_enabled"])
                    self.assertTrue(caps["auto_selector_available"])
                    self.assertTrue(caps["tuning_available"])
                    self.assertTrue(caps["save_toml_supported"])
                    self.assertTrue(caps["disabled_gate"]["allowed"])

                    # /autonomous/state -> GET /api/auto + POST /api/auto/select.
                    self.assertEqual(peer.cmd("auto_state 1 0"), "ok")
                    refresh_disabled()
                    status, _, auto_doc = http_json(port, "GET", "/api/auto", timeout=10)
                    self.assertEqual(status, 200)
                    self.assertEqual(auto_doc["default_index"], 1)
                    self.assertEqual(auto_doc["active_index"], 1)
                    self.assertTrue(auto_doc["active_fresh"])
                    self.assertEqual(auto_doc["phase"], "IDLE")
                    self.assertAlmostEqual(auto_doc["field"]["length_m"], 16.25)
                    self.assertAlmostEqual(auto_doc["field"]["width_m"], 8.25)
                    self.assertEqual(auto_doc["field"]["alliance_flip"], "rotate")
                    self.assertAlmostEqual(auto_doc["start_pose_tolerance_m"], 0.6)
                    self.assertAlmostEqual(auto_doc["start_heading_tolerance_rad"], 0.4)
                    two_piece = auto_doc["routines"][1]
                    self.assertEqual(two_piece["start_pose"]["x_m"], 1.5)
                    self.assertEqual(len(two_piece["steps"]), 2)
                    self.assertEqual(two_piece["steps"][0]["kind"], "drive")
                    self.assertEqual(two_piece["steps"][0]["target_name"], "midfield")
                    self.assertEqual(two_piece["steps"][1]["kind"], "wait")
                    self.assertEqual(len(two_piece["waypoints"]), 2)
                    self.assertEqual(two_piece["waypoints"][0]["kind"], "start")
                    self.assertEqual(two_piece["waypoints"][1]["kind"], "goal")
                    self.assertGreater(len(two_piece["trajectory"]), 2)
                    self.assertLessEqual(len(two_piece["trajectory"]), 200)
                    self.assertGreater(two_piece["estimated_duration_s"], 0.5)

                    status, _, sel = post_json(
                        port, "/api/auto/select", {"routine_index": 0, "seed_pose": True}
                    )
                    self.assertEqual(status, 200, sel)
                    rx_auto = json.loads(peer.cmd("read_auto_select"))
                    self.assertEqual(rx_auto["routine_index"], 0)
                    self.assertEqual(rx_auto["request_id"], sel["request_id"])
                    self.assertTrue(rx_auto["seed_pose"])

                    # Discover assigned motor ID from GET /api/tuning.
                    refresh_disabled()
                    status, _, init_tuning = http_json(port, "GET", "/api/tuning", timeout=10)
                    self.assertEqual(status, 200)
                    motor_id = init_tuning["motors"][0]["id"]

                    # Motor tuning apply -> RTMS MotorTuningCommand -> MotorTuningStatus.
                    refresh_disabled()
                    status, _, apply_m = post_json(
                        port,
                        "/api/tuning/apply",
                        {
                            "kind": "motor",
                            "motor_id": motor_id,
                            "slot": 0,
                            "gains": {
                                "p": 3.25,
                                "i": 0.01,
                                "d": 0.2,
                                "s": 0.25,
                                "v": 0.14,
                                "a": 0.02,
                                "g": 0.4,
                                "gravity_type": "arm_cosine",
                            },
                            "cruise_velocity_rps": 50.0,
                            "acceleration_rps2": 100.0,
                            "jerk_rps3": 200.0,
                            "motion_magic_expo_kv": 0.15,
                            "motion_magic_expo_ka": 0.05,
                        },
                    )
                    self.assertEqual(status, 200, apply_m)
                    rx_motor = json.loads(peer.cmd("read_motor_tuning"))
                    self.assertEqual(rx_motor["request_id"], apply_m["request_id"])
                    self.assertEqual(rx_motor["motor_id"], motor_id)
                    self.assertEqual(rx_motor["slot_index"], 0)
                    self.assertEqual(rx_motor["gravity_type"], 1)  # ARM_COSINE
                    self.assertAlmostEqual(rx_motor["kp_ratio"], 3.25)
                    self.assertAlmostEqual(rx_motor["cruise_velocity_rps"], 50.0)

                    self.assertEqual(
                        peer.cmd(
                            f"tuning_status {apply_m['request_id']} {motor_id} 0 0 1 "
                            "3.25 0.01 0.2 0.25 0.14 0.02 0.4 50.0 100.0 200.0 0.15 0.05"
                        ),
                        "ok",
                    )
                    refresh_disabled()
                    status, _, tuning_doc = http_json(port, "GET", "/api/tuning", timeout=10)
                    self.assertEqual(status, 200)
                    motor = tuning_doc["motors"][0]
                    self.assertEqual(motor["id"], motor_id)
                    self.assertTrue(motor["dirty"])
                    self.assertEqual(motor["last_status"], "OK")
                    self.assertAlmostEqual(motor["actual"]["slots"][0]["p"], 3.25)
                    self.assertEqual(
                        motor["actual"]["slots"][0]["gravity_type"], "arm_cosine"
                    )
                    initial_sha = tuning_doc["config_sha256"]

                    # Param tuning apply -> RTMS ParamTuningCommand. The bridge
                    # refuses it until a refresh has seen the peer's reader, and
                    # sends telemetry clients a graph message after each refresh.
                    with socket.create_connection(
                        (LOOPBACK_HOST, port), timeout=10
                    ) as graph_client:
                        self.assertIn(b"101 ", upgrade(graph_client))
                        for _ in range(MAX_REFRESHES):
                            if tuning_doc["params"][0]["live_tunable"]:
                                break
                            frame_of(graph_client, TEXT)
                            status, _, tuning_doc = http_json(
                                port, "GET", "/api/tuning", timeout=10
                            )
                            self.assertEqual(status, 200)
                    self.assertTrue(
                        tuning_doc["params"][0]["live_tunable"], tuning_doc["params"]
                    )
                    refresh_disabled()
                    status, _, apply_p = post_json(
                        port,
                        "/api/tuning/apply",
                        {
                            "kind": "param",
                            "subsystem": "arm",
                            "key": "setpoint_rad",
                            "value": 1.25,
                        },
                    )
                    self.assertEqual(status, 200, apply_p)
                    rx_param = json.loads(peer.cmd("read_param_tuning"))
                    self.assertEqual(rx_param["request_id"], apply_p["request_id"])
                    self.assertEqual(rx_param["key_id"], tuning_doc["params"][0]["key_id"])
                    self.assertAlmostEqual(rx_param["value_ratio"], 1.25)
                    self.assertFalse(rx_param["reset_to_saved"])

                    # Patch preview (motor + param).
                    status, _, patch_m = post_json(
                        port, "/api/tuning/patch", {"kind": "motor", "motor_id": motor_id, "slot": 0}
                    )
                    self.assertEqual(status, 200, patch_m)
                    self.assertIn("ArmCosine", patch_m["toml_patch"])

                    # Save with stale SHA -> 409 disk_conflict.
                    refresh_disabled()
                    status, _, conflict = post_json(
                        port,
                        "/api/tuning/save",
                        {
                            "kind": "motor",
                            "motor_id": motor_id,
                            "slot": 0,
                            "expected_sha256": "deadbeef",
                        },
                    )
                    self.assertEqual(status, 409, conflict)
                    self.assertEqual(conflict["code"], "disk_conflict")

                    # Save with matching SHA -> 200, updates disk preserving comments.
                    refresh_disabled()
                    status, _, saved_m = post_json(
                        port,
                        "/api/tuning/save",
                        {
                            "kind": "motor",
                            "motor_id": motor_id,
                            "slot": 0,
                            "expected_sha256": initial_sha,
                        },
                    )
                    self.assertEqual(status, 200, saved_m)
                    self.assertNotEqual(saved_m["sha256"], initial_sha)
                    disk_text = cfg.read_text(encoding="utf-8")
                    self.assertIn("# Integration test robot comment", disk_text)
                    self.assertIn("# slot0 comment", disk_text)
                    self.assertIn("commissioned = false", disk_text)
                    self.assertIn("can_id = 11", disk_text)
                    self.assertIn("ArmCosine", disk_text)

                    # Reset motor + param -> RTMS commands received.
                    refresh_disabled()
                    status, _, rst_m = post_json(
                        port, "/api/tuning/reset", {"kind": "motor", "motor_id": motor_id, "slot": 0}
                    )
                    self.assertEqual(status, 200, rst_m)
                    rx_rst_m = json.loads(peer.cmd("read_motor_tuning"))
                    self.assertEqual(rx_rst_m["request_id"], rst_m["request_id"])
                    self.assertAlmostEqual(rx_rst_m["kp_ratio"], 3.25)

                    refresh_disabled()
                    status, _, rst_p = post_json(
                        port,
                        "/api/tuning/reset",
                        {"kind": "param", "subsystem": "arm", "key": "setpoint_rad"},
                    )
                    self.assertEqual(status, 200, rst_p)
                    rx_rst_p = json.loads(peer.cmd("read_param_tuning"))
                    self.assertEqual(rx_rst_p["request_id"], rst_p["request_id"])
                    self.assertTrue(rx_rst_p["reset_to_saved"])
                    self.assertAlmostEqual(rx_rst_p["value_ratio"], 0.75)
            finally:
                if peer is not None:
                    peer.close()

    # REQ-SAFE-49
    def test_opt_in_without_config_write_root_allows_patch_and_returns_501_on_save(self):
        binaries = bridge_binaries()
        peer = None
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "robot.toml"
            webroot = Path(tmp) / "web"
            webroot.mkdir()
            cfg.write_text(ROBOT_TOML_TEMPLATE, encoding="utf-8")

            env, telemetry_topic = _isolated_env(self, "dw501", DISABLED_WRITES_TOPICS)
            try:
                peer = RtmsPeer(binaries / "disabled_writes_rtms_peer", env)
                with running_bridge(
                    telemetry_topic,
                    webroot,
                    "--config", cfg,
                    "--allow-disabled-writes",
                    env=env,
                ) as (_, port, _):
                    self.assertEqual(peer.cmd("hw 1 0"), "ok")
                    self.assertEqual(peer.cmd("ds 1 0"), "ok")

                    status, _, caps = http_json(port, "GET", "/api/capabilities", timeout=10)
                    self.assertEqual(status, 200)
                    self.assertTrue(caps["writes_enabled"])
                    self.assertFalse(caps["save_toml_supported"])

                    status, _, patch = post_json(
                        port,
                        "/api/tuning/patch",
                        {"kind": "param", "subsystem": "arm", "key": "setpoint_rad"},
                    )
                    self.assertEqual(status, 200, patch)
                    self.assertIn("setpoint_rad", patch["toml_patch"])

                    self.assertEqual(peer.cmd("hw 1 0"), "ok")
                    self.assertEqual(peer.cmd("ds 1 0"), "ok")
                    status, _, save = post_json(
                        port,
                        "/api/tuning/save",
                        {"kind": "param", "subsystem": "arm", "key": "setpoint_rad"},
                    )
                    self.assertEqual(status, 501, save)
                    self.assertFalse(save["ok"])
            finally:
                if peer is not None:
                    peer.close()


if __name__ == "__main__":
    unittest.main()
