"""Hermetic unit tests for frc/simulation/sim_harness.py.

Covers reflection struct and hardware JSONL decoding, robot.toml sorted logical
device layout, synthetic v7/v8 binary `.tlog` header/record walking, actuation
window assertions, POSIX SHM cleanup (including autonomous progress), workspace
and runfile resolution, `bazel-bin` staging, and macOS realtime grant checks.
"""

import _posixshmem
import json
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock
import uuid

from frc.simulation import sim_harness
from talOS.memory.shm_name import shm_name

# talOS/events/log/format.h v7/v8 binary fixture framing constants.
_TLOG_MAGIC = b"TALOSLOG"
_TLOG_V7 = 7
_TLOG_V8 = 8
_TLOG_HEADER_BYTES = 120
_TLOG_MANIFEST_ENTRY_BYTES = 112
_TLOG_RECORD_HEADER_BYTES = 64
_TLOG_RECORD_MAGIC = 0x54524543
_TLOG_ORIGIN_OFFSET_BYTES = 24
_TLOG_MANIFEST_COUNT_OFFSET_BYTES = 40
_TLOG_SCHEMA_BYTES_OFFSET_BYTES = 112
_TLOG_MANIFEST_NAME_OFFSET_BYTES = 32
_TLOG_MANIFEST_NAME_CAPACITY_BYTES = 64
_TLOG_REC_KIND_OFFSET_BYTES = 4
_TLOG_REC_EVENT_TIME_OFFSET_BYTES = 16
_TLOG_REC_NOW_OFFSET_BYTES = 24
_TLOG_REC_STORED_OFFSET_BYTES = 60
_TLOG_EVENT_KIND_TIMER = 1
_TLOG_EVENT_KIND_MESSAGE = 2
_TLOG_EVENT_KIND_SEND = 4
_SHM_CREATE_FLAGS = os.O_CREAT | os.O_EXCL | os.O_RDWR
_SHM_MODE = 0o600

_UINT64_ABOVE_FLOAT_EXACT = (1 << 63) + 123456789
_NS_PER_MS = 1_000_000


def _build_tlog_bytes(
    *,
    version: int = _TLOG_V8,
    magic: bytes = _TLOG_MAGIC,
    header_bytes: int = _TLOG_HEADER_BYTES,
    origin_ns: int = 1000,
    manifests: list[tuple[int, str]] | None = None,
    schema_payload: bytes = b"",
    records: list[tuple[int, int, int, int, bytes]] | None = None,
    trailing_bytes: bytes = b"",
) -> bytes:
    """Build a synthetic talOS v7/v8 `.tlog` binary stream.

    Each manifest entry is `(source_id, topic_name)`. Each record is
    `(event_kind, source_id, event_time_ns, now_ns, stored_payload)`.
    """
    manifest_list = manifests or []
    record_list = records or []
    header = bytearray(max(header_bytes, _TLOG_HEADER_BYTES))
    struct.pack_into("<8sII", header, 0, magic, version, header_bytes)
    struct.pack_into("<q", header, _TLOG_ORIGIN_OFFSET_BYTES, origin_ns)
    struct.pack_into(
        "<I", header, _TLOG_MANIFEST_COUNT_OFFSET_BYTES, len(manifest_list)
    )
    struct.pack_into(
        "<Q", header, _TLOG_SCHEMA_BYTES_OFFSET_BYTES, len(schema_payload)
    )

    chunks = [bytes(header[:header_bytes])]
    for source_id, topic_name in manifest_list:
        entry = bytearray(_TLOG_MANIFEST_ENTRY_BYTES)
        struct.pack_into("<H", entry, 0, source_id)
        encoded = topic_name.encode("utf-8")[:_TLOG_MANIFEST_NAME_CAPACITY_BYTES]
        entry[
            _TLOG_MANIFEST_NAME_OFFSET_BYTES : _TLOG_MANIFEST_NAME_OFFSET_BYTES
            + len(encoded)
        ] = encoded
        chunks.append(bytes(entry))
    chunks.append(schema_payload)

    for event_kind, source_id, event_time_ns, now_ns, payload in record_list:
        rec = bytearray(_TLOG_RECORD_HEADER_BYTES)
        struct.pack_into("<I", rec, 0, _TLOG_RECORD_MAGIC)
        struct.pack_into(
            "<HH", rec, _TLOG_REC_KIND_OFFSET_BYTES, event_kind, source_id
        )
        struct.pack_into(
            "<q", rec, _TLOG_REC_EVENT_TIME_OFFSET_BYTES, event_time_ns
        )
        struct.pack_into("<q", rec, _TLOG_REC_NOW_OFFSET_BYTES, now_ns)
        struct.pack_into(
            "<I", rec, _TLOG_REC_STORED_OFFSET_BYTES, len(payload)
        )
        chunks.append(bytes(rec))
        chunks.append(payload)

    if trailing_bytes:
        chunks.append(trailing_bytes)
    return b"".join(chunks)


def _motor_row(
    now_ms: float, motors: list[tuple[int, str, int, float, float]]
) -> dict:
    return {
        "now_ms": now_ms,
        "hardware": {
            "motors": [
                {
                    "id": motor_id,
                    "mode": mode,
                    "slot": slot,
                    "demand": demand,
                    "feedforward_v": ff_v,
                }
                for motor_id, mode, slot, demand, ff_v in motors
            ]
        },
    }


def _create_shm_segment(name: str) -> None:
    fd = _posixshmem.shm_open(name, _SHM_CREATE_FLAGS, _SHM_MODE)
    os.close(fd)


def _shm_exists(name: str) -> bool:
    try:
        fd = _posixshmem.shm_open(name, os.O_RDONLY, 0)
    except FileNotFoundError:
        return False
    os.close(fd)
    return True


# REQ-DEV-05
class DecodeAndHardwareTest(unittest.TestCase):

    def test_decode_struct_nested_arrays_bools_and_exact_uint64(self):
        text = (
            "{pose: {x_m: 1.5, y_m: -0.25, yaw_rad: 0.0}, "
            f"valid: true, active: false, sample_time_ns: {_UINT64_ABOVE_FLOAT_EXACT}, "
            "wheels: [1, -2, 3.5]}"
        )
        decoded = sim_harness.decode_struct(text)
        self.assertEqual(decoded["pose"], {"x_m": 1.5, "y_m": -0.25, "yaw_rad": 0.0})
        self.assertTrue(decoded["valid"])
        self.assertFalse(decoded["active"])
        self.assertEqual(decoded["sample_time_ns"], _UINT64_ABOVE_FLOAT_EXACT)
        self.assertEqual(decoded["wheels"], [1, -2, 3.5])

    def test_decode_struct_rejects_malformed_text(self):
        with self.assertRaises(json.JSONDecodeError):
            sim_harness.decode_struct("{valid: unquoted_enum}")

    def test_hardware_extracts_valid_and_rejects_missing_or_error(self):
        payload = {"motors": [], "flags": 1}
        self.assertEqual(sim_harness.hardware({"hardware": payload}), payload)
        for bad_row in (
            {},
            {"hardware": None},
            {"hardware": "not_a_dict"},
            {"hardware": {"error": "protocol_mismatch"}},
        ):
            with self.subTest(row=bad_row):
                with self.assertRaises(ValueError):
                    sim_harness.hardware(bad_row)

    def test_motor_requests_maps_by_id(self):
        row = _motor_row(
            10.0,
            [
                (1, "velocity", 0, 12.5, 0.75),
                (4, "neutral", 0, 0.0, 0.0),
            ],
        )
        self.assertEqual(
            sim_harness.motor_requests(row),
            {
                1: ("velocity", 0, 12.5, 0.75),
                4: sim_harness.NEUTRAL,
            },
        )
        with self.assertRaises(ValueError):
            sim_harness.motor_requests({"hardware": {"error": "truncated"}})

    def test_joystick_ds_snapshot_and_ds_buttons(self):
        row = {
            "hardware": {
                "flags": 21,
                "joysticks": [
                    {"port": 0, "axes": [0.1, -0.6, 0.0], "buttons": 5},
                    {"port": 1, "axes": [0.0, 0.4], "buttons": 2},
                ],
            }
        }
        data, stick0 = sim_harness.joystick(row)
        self.assertEqual(data["flags"], 21)
        self.assertEqual(stick0["port"], 0)
        _, stick1 = sim_harness.joystick(row, port=1)
        self.assertEqual(stick1["buttons"], 2)
        self.assertEqual(sim_harness.ds_snapshot(row), (21, -0.6))
        self.assertEqual(sim_harness.ds_buttons(row), 5)

    def test_joystick_raises_when_disconnected_or_port_missing(self):
        disconnected = {"hardware": {"flags": 1, "joysticks": []}}
        wrong_port = {
            "hardware": {
                "flags": 1,
                "joysticks": [{"port": 2, "axes": [0.0, 0.0], "buttons": 0}],
            }
        }
        for row in (disconnected, wrong_port):
            with self.subTest(row=row):
                with self.assertRaisesRegex(ValueError, "disconnected"):
                    sim_harness.joystick(row, port=0)
                with self.assertRaisesRegex(ValueError, "disconnected"):
                    sim_harness.ds_snapshot(row)
                with self.assertRaisesRegex(ValueError, "disconnected"):
                    sim_harness.ds_buttons(row)


# REQ-DEV-05
class DeviceLayoutTest(unittest.TestCase):

    def test_sorted_logical_ids_across_multiple_subsystem_tomls(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sub_dir = root / "subsystems"
            sub_dir.mkdir()
            (sub_dir / "zeta.toml").write_text(
                "[motors.wheel_b]\n"
                "can_id = 2\n"
                "[motors.wheel_a]\n"
                "can_id = 1\n"
                "[sensors.imu]\n"
                "can_id = 10\n"
                "[pwm_outputs.servo]\n"
                "channel = 0\n",
                encoding="utf-8",
            )
            (sub_dir / "alpha.toml").write_text(
                "[digital_inputs.limit_sw]\n"
                "dio = 0\n"
                "[digital_outputs.led]\n"
                "dio = 1\n"
                "[analog_inputs.pot]\n"
                "channel = 0\n"
                "[encoders.arm_enc]\n"
                "dio_a = 2\n"
                "[motors.arm]\n"
                "can_id = 3\n",
                encoding="utf-8",
            )
            # Manifest lists zeta before alpha; IDs must still sort by
            # (subsystem, device_name) identically to talOS config parser.
            robot_toml = root / "robot.toml"
            robot_toml.write_text(
                "[[subsystems]]\n"
                'name = "zeta"\n'
                'path = "subsystems/zeta.toml"\n'
                "[[subsystems]]\n"
                'name = "alpha"\n'
                'path = "subsystems/alpha.toml"\n',
                encoding="utf-8",
            )
            expected = [
                (1, "alpha", "arm", "motors"),
                (2, "alpha", "arm_enc", "encoders"),
                (3, "alpha", "led", "digital_outputs"),
                (4, "alpha", "limit_sw", "digital_inputs"),
                (5, "alpha", "pot", "analog_inputs"),
                (6, "zeta", "imu", "sensors"),
                (7, "zeta", "servo", "pwm_outputs"),
                (8, "zeta", "wheel_a", "motors"),
                (9, "zeta", "wheel_b", "motors"),
            ]
            self.assertEqual(sim_harness.device_layout(robot_toml), expected)

    def test_inline_subsystems_table(self):
        with tempfile.TemporaryDirectory() as tmp:
            robot_toml = Path(tmp) / "robot.toml"
            robot_toml.write_text(
                "[subsystems.beta.motors.drive]\n"
                "can_id = 1\n"
                "[subsystems.alpha.sensors.gyro]\n"
                "can_id = 2\n",
                encoding="utf-8",
            )
            self.assertEqual(
                sim_harness.device_layout(robot_toml),
                [
                    (1, "alpha", "gyro", "sensors"),
                    (2, "beta", "drive", "motors"),
                ],
            )


# REQ-DEV-05
class TlogParsingTest(unittest.TestCase):

    def test_log_baseline_ns_across_v7_and_v8_session_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            # v7 log with non-empty schema block and stored record payloads.
            v7_bytes = _build_tlog_bytes(
                version=_TLOG_V7,
                origin_ns=500 * _NS_PER_MS,
                manifests=[(1, "/hw/command")],
                schema_payload=b"\xaa" * 19,
                records=[
                    (_TLOG_EVENT_KIND_TIMER, 0, 520 * _NS_PER_MS, 521 * _NS_PER_MS, b"abc"),
                    (_TLOG_EVENT_KIND_SEND, 1, 505 * _NS_PER_MS, 506 * _NS_PER_MS, b"12345"),
                ],
            )
            # v8 log with forward-compatible larger header_bytes and earlier record.
            v8_bytes = _build_tlog_bytes(
                version=_TLOG_V8,
                header_bytes=_TLOG_HEADER_BYTES + 16,
                origin_ns=480 * _NS_PER_MS,
                manifests=[(1, "/hw/state"), (2, "/hw/request/drive")],
                schema_payload=b"\xbb" * 33,
                records=[
                    (_TLOG_EVENT_KIND_MESSAGE, 1, 490 * _NS_PER_MS, 491 * _NS_PER_MS, b"xy"),
                    (_TLOG_EVENT_KIND_SEND, 2, 510 * _NS_PER_MS, 511 * _NS_PER_MS, b""),
                ],
            )
            v7_path = session / "node_a.tlog"
            v8_path = session / "node_b.tlog"
            v7_path.write_bytes(v7_bytes)
            v8_path.write_bytes(v8_bytes)

            self.assertEqual(sim_harness.log_baseline_ns(session), 490 * _NS_PER_MS)
            self.assertEqual(sim_harness.log_baseline_ns(str(session)), 490 * _NS_PER_MS)
            self.assertEqual(sim_harness.log_baseline_ns(v7_path), 505 * _NS_PER_MS)
            self.assertEqual(
                sim_harness.log_baseline_ns([v7_path, v8_path]), 490 * _NS_PER_MS
            )

    def test_log_baseline_ns_rejects_bad_magic_version_truncation_and_empty(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cases = {
                "truncated_header.tlog": b"TALOSLOG" + b"\x00" * 10,
                "bad_magic.tlog": _build_tlog_bytes(magic=b"WRONGMAG"),
                "bad_version_6.tlog": _build_tlog_bytes(version=6),
                "bad_version_9.tlog": _build_tlog_bytes(version=9),
                "short_header_bytes.tlog": _build_tlog_bytes(
                    header_bytes=_TLOG_HEADER_BYTES - 8
                )
                + b"\x00" * 8,
                "truncated_record.tlog": _build_tlog_bytes(
                    records=[(_TLOG_EVENT_KIND_TIMER, 0, 100, 100, b"")],
                    trailing_bytes=b"\x01" * 12,
                ),
                "no_records.tlog": _build_tlog_bytes(records=[]),
            }
            for filename, data in cases.items():
                path = root / filename
                path.write_bytes(data)
                with self.subTest(case=filename):
                    with self.assertRaises(ValueError):
                        sim_harness.log_baseline_ns(path)

            empty_dir = root / "empty"
            empty_dir.mkdir()
            with self.assertRaisesRegex(ValueError, "no recorded events"):
                sim_harness.log_baseline_ns(empty_dir)

    def test_restart_timeline_finds_origin_first_record_and_first_send(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            tlog = root / "drive.tlog"
            tlog.write_bytes(
                _build_tlog_bytes(
                    version=_TLOG_V8,
                    origin_ns=100 * _NS_PER_MS,
                    manifests=[
                        (1, "/hw/state"),
                        (2, "/hw/request/drive"),
                        (3, "/other/topic"),
                    ],
                    schema_payload=b"schema-bytes",
                    records=[
                        (_TLOG_EVENT_KIND_TIMER, 0, 101 * _NS_PER_MS, 102 * _NS_PER_MS, b"t"),
                        # MESSAGE on target topic must not count as SEND.
                        (_TLOG_EVENT_KIND_MESSAGE, 2, 103 * _NS_PER_MS, 104 * _NS_PER_MS, b"m"),
                        # SEND on another topic must not match.
                        (_TLOG_EVENT_KIND_SEND, 3, 105 * _NS_PER_MS, 106 * _NS_PER_MS, b"o"),
                        # First SEND on target topic.
                        (_TLOG_EVENT_KIND_SEND, 2, 107 * _NS_PER_MS, 108 * _NS_PER_MS, b"ok"),
                        # Subsequent SEND must not overwrite first SEND.
                        (_TLOG_EVENT_KIND_SEND, 2, 110 * _NS_PER_MS, 111 * _NS_PER_MS, b"later"),
                    ],
                )
            )
            self.assertEqual(
                sim_harness.restart_timeline(tlog, "/hw/request/drive"),
                (100 * _NS_PER_MS, 102 * _NS_PER_MS, 108 * _NS_PER_MS),
            )
            # Topic never sent still reports origin and first record.
            self.assertEqual(
                sim_harness.restart_timeline(tlog, "/never/sent"),
                (100 * _NS_PER_MS, 102 * _NS_PER_MS, None),
            )

    def test_restart_timeline_empty_and_partial_tail_and_truncated_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            empty_tlog = root / "empty.tlog"
            empty_tlog.write_bytes(
                _build_tlog_bytes(version=_TLOG_V7, origin_ns=777, records=[])
            )
            self.assertEqual(
                sim_harness.restart_timeline(empty_tlog, "/hw/request/drive"),
                (777, None, None),
            )

            # Truncated tail record (e.g. after SIGKILL) stops cleanly without raising.
            killed_tlog = root / "killed.tlog"
            killed_tlog.write_bytes(
                _build_tlog_bytes(
                    origin_ns=500,
                    manifests=[(1, "/hw/request/drive")],
                    records=[(_TLOG_EVENT_KIND_TIMER, 0, 510, 515, b"")],
                    trailing_bytes=b"\x00" * 16,
                )
            )
            self.assertEqual(
                sim_harness.restart_timeline(killed_tlog, "/hw/request/drive"),
                (500, 515, None),
            )

            # Truncated manifest entry fails closed.
            bad_manifest = root / "bad_manifest.tlog"
            raw = _build_tlog_bytes(manifests=[(1, "/hw/request/drive")])
            bad_manifest.write_bytes(raw[: _TLOG_HEADER_BYTES + 20])
            with self.assertRaises(ValueError):
                sim_harness.restart_timeline(bad_manifest, "/hw/request/drive")


# REQ-DEV-05
class WindowAssertionsTest(unittest.TestCase):

    def test_assert_window_passes_dense_samples_and_filters_half_open_bounds(self):
        rows = [
            {"now_ms": 95.0},
            {"now_ms": 100.0},
            {"now_ms": 120.0},
            {"now_ms": 140.0},
            {"now_ms": 160.0},
        ]
        selected = sim_harness.assert_window(self, rows, 100.0, 160.0)
        self.assertEqual([r["now_ms"] for r in selected], [100.0, 120.0, 140.0])

    def test_assert_window_fails_on_too_few_samples_or_gap(self):
        few_rows = [{"now_ms": 110.0}, {"now_ms": 120.0}]
        with self.assertRaises(AssertionError):
            sim_harness.assert_window(self, few_rows, 100.0, 130.0)

        # Leading gap (100 -> 140 = 40 ms > 30 ms).
        leading_gap = [{"now_ms": 140.0}, {"now_ms": 145.0}, {"now_ms": 150.0}]
        with self.assertRaises(AssertionError):
            sim_harness.assert_window(self, leading_gap, 100.0, 160.0)

        # Middle gap (110 -> 150 = 40 ms > 30 ms).
        middle_gap = [{"now_ms": 110.0}, {"now_ms": 150.0}, {"now_ms": 160.0}]
        with self.assertRaises(AssertionError):
            sim_harness.assert_window(self, middle_gap, 100.0, 170.0)

        # Trailing gap (125 -> 160 = 35 ms > 30 ms).
        trailing_gap = [{"now_ms": 105.0}, {"now_ms": 115.0}, {"now_ms": 125.0}]
        with self.assertRaises(AssertionError):
            sim_harness.assert_window(self, trailing_gap, 100.0, 160.0)

        # Tight custom max_gap_ms rejects 20 ms spacing.
        rows = [{"now_ms": 100.0}, {"now_ms": 120.0}, {"now_ms": 140.0}]
        with self.assertRaises(AssertionError):
            sim_harness.assert_window(self, rows, 100.0, 150.0, max_gap_ms=15.0)

    def test_assert_driving_pass_and_fail_cases(self):
        good_rows = [
            _motor_row(t, [(1, "velocity", 0, 1.5, 0.0), (2, "velocity", 0, -0.5, 0.0)])
            for t in (100.0, 115.0, 130.0, 145.0)
        ]
        sim_harness.assert_driving(self, good_rows, 100.0, 160.0, [1, 2])

        # Zero / below-threshold velocity fails.
        slow_rows = [
            _motor_row(
                t,
                [
                    (1, "velocity", 0, 1.5, 0.0),
                    (2, "velocity", 0, sim_harness.MIN_DRIVE_VELOCITY_RPS, 0.0),
                ],
            )
            for t in (100.0, 115.0, 130.0)
        ]
        with self.assertRaises(AssertionError):
            sim_harness.assert_driving(self, slow_rows, 100.0, 150.0, [1, 2])

        # Wrong control mode fails even with nonzero demand.
        voltage_rows = [
            _motor_row(t, [(1, "voltage", 0, 6.0, 0.0)])
            for t in (100.0, 115.0, 130.0)
        ]
        with self.assertRaises(AssertionError):
            sim_harness.assert_driving(self, voltage_rows, 100.0, 150.0, [1])

        # Non-finite velocity demand fails closed.
        for bad_demand in (float("nan"), float("inf"), float("-inf")):
            non_finite_rows = [
                _motor_row(t, [(1, "velocity", 0, bad_demand, 0.0)])
                for t in (100.0, 115.0, 130.0)
            ]
            with self.subTest(demand=bad_demand):
                with self.assertRaises(AssertionError):
                    sim_harness.assert_driving(
                        self, non_finite_rows, 100.0, 150.0, [1]
                    )

        # Empty drive_ids or missing motor ID fails closed.
        with self.assertRaises(AssertionError):
            sim_harness.assert_driving(self, good_rows, 100.0, 160.0, [])
        with self.assertRaises(AssertionError):
            sim_harness.assert_driving(self, good_rows, 100.0, 160.0, [1, 99])

    def test_assert_neutral_pass_and_fail_cases(self):
        neutral_rows = [
            _motor_row(
                t,
                [
                    (1, "neutral", 0, 0.0, 0.0),
                    (2, "neutral", 0, 0.0, 0.0),
                    (3, "velocity", 0, 4.0, 0.0),
                ],
            )
            for t in (100.0, 115.0, 130.0, 145.0)
        ]
        sim_harness.assert_neutral(self, neutral_rows, 100.0, 160.0, [1, 2])

        # Non-neutral motor fails.
        with self.assertRaises(AssertionError):
            sim_harness.assert_neutral(self, neutral_rows, 100.0, 160.0, [1, 3])

        # Nonzero feedforward on neutral mode still fails strict NEUTRAL check.
        ff_rows = [
            _motor_row(t, [(1, "neutral", 0, 0.0, 0.1)])
            for t in (100.0, 115.0, 130.0)
        ]
        with self.assertRaises(AssertionError):
            sim_harness.assert_neutral(self, ff_rows, 100.0, 150.0, [1])

        # Empty motor_ids or missing motor ID fails closed.
        with self.assertRaises(AssertionError):
            sim_harness.assert_neutral(self, neutral_rows, 100.0, 160.0, [])
        with self.assertRaises(AssertionError):
            sim_harness.assert_neutral(self, neutral_rows, 100.0, 160.0, [42])


# REQ-DEV-05
class ShmAndWorkspaceTest(unittest.TestCase):

    def test_unlink_shm_and_remove_autonomous_progress(self):
        namespace = f"sim-harness-test-{uuid.uuid4().hex}"
        topic = "/test/sim_harness_segment"
        topic_shm = shm_name(topic, namespace)
        progress_shm = shm_name(
            sim_harness.AUTONOMOUS_PROGRESS_OBJECT, namespace
        )
        self.addCleanup(sim_harness.unlink_shm, topic, namespace)
        self.addCleanup(sim_harness.remove_autonomous_progress, namespace)

        # Safe no-op when absent.
        sim_harness.unlink_shm(topic, namespace)
        sim_harness.remove_autonomous_progress(namespace)
        self.assertFalse(_shm_exists(topic_shm))
        self.assertFalse(_shm_exists(progress_shm))

        # Unlinks when present.
        _create_shm_segment(topic_shm)
        _create_shm_segment(progress_shm)
        self.assertTrue(_shm_exists(topic_shm))
        self.assertTrue(_shm_exists(progress_shm))

        sim_harness.unlink_shm(topic, namespace)
        sim_harness.remove_autonomous_progress(namespace)
        self.assertFalse(_shm_exists(topic_shm))
        self.assertFalse(_shm_exists(progress_shm))

    def test_isolated_shm_env_configures_env_and_registers_cleanups(self):
        namespace = f"sim-harness-iso-{uuid.uuid4().hex}"
        topics = ("/sim/test_a", "/sim/test_b")
        created_names = [shm_name(topic, namespace) for topic in topics]
        for topic in topics:
            self.addCleanup(sim_harness.unlink_shm, topic, namespace)
        for seg_name in created_names:
            _create_shm_segment(seg_name)

        class _FakeTest:
            def __init__(self):
                self.cleanups = []

            def addCleanup(self, fn, *args, **kwargs):
                self.cleanups.append((fn, args, kwargs))

        fake = _FakeTest()
        with mock.patch.dict(
            os.environ, {"TALOS_SHM_NAMESPACE": "outer-ns"}, clear=False
        ):
            env = sim_harness.isolated_shm_env(fake, namespace, topics=topics)

        self.assertNotIn("TALOS_SHM_NAMESPACE", env)
        self.assertEqual(env["TEST_TMPDIR"], namespace)
        self.assertEqual(len(fake.cleanups), len(topics))

        for fn, args, kwargs in reversed(fake.cleanups):
            fn(*args, **kwargs)
        for seg_name in created_names:
            self.assertFalse(_shm_exists(seg_name))

    def test_workspace_resolution_precedence(self):
        with mock.patch.dict(
            os.environ,
            {
                "TEST_SRCDIR": "/runfiles/root",
                "TEST_WORKSPACE": "robot_repo",
                "BUILD_WORKSPACE_DIRECTORY": "/build/ws",
            },
            clear=True,
        ):
            self.assertEqual(
                sim_harness.workspace(fallback_root=Path("/explicit/fallback")),
                Path("/runfiles/root/robot_repo"),
            )

        with mock.patch.dict(
            os.environ, {"BUILD_WORKSPACE_DIRECTORY": "/build/ws"}, clear=True
        ):
            self.assertEqual(
                sim_harness.workspace(fallback_root=Path("/explicit/fallback")),
                Path("/explicit/fallback"),
            )
            self.assertEqual(sim_harness.workspace(), Path("/build/ws"))

        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(sim_harness.workspace(), Path.cwd())

    def test_link_bazel_bin_symlinks_entries_and_external(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            runfiles_parent = base / "runfiles"
            source_root = runfiles_parent / "_main"
            (source_root / "pkg").mkdir(parents=True)
            (source_root / "README.txt").write_text("hi", encoding="utf-8")
            stage = base / "stage"
            stage.mkdir()

            sim_harness.link_bazel_bin(stage, root=source_root)
            bazel_bin = stage / "bazel-bin"
            self.assertTrue((bazel_bin / "pkg").is_symlink())
            self.assertEqual((bazel_bin / "pkg").resolve(), (source_root / "pkg").resolve())
            self.assertTrue((bazel_bin / "README.txt").is_symlink())
            self.assertTrue((bazel_bin / "external").is_symlink())
            self.assertEqual(
                (bazel_bin / "external").resolve(), runfiles_parent.resolve()
            )

    def test_talos_binary_resolution_and_errors(self):
        fake_resolver = mock.Mock()
        fake_resolver.Rlocation.return_value = "/resolved/path/to/launcher"
        with mock.patch.dict(
            os.environ, {"LAUNCHER": "talos/talOS/launcher/launcher"}, clear=True
        ), mock.patch.object(
            sim_harness.runfiles, "Create", return_value=fake_resolver
        ):
            self.assertEqual(
                sim_harness.talos_binary("LAUNCHER"),
                Path("/resolved/path/to/launcher"),
            )
            fake_resolver.Rlocation.assert_called_once_with(
                "talos/talOS/launcher/launcher"
            )

        with mock.patch.dict(
            os.environ, {"LAUNCHER": "talos/missing"}, clear=True
        ), mock.patch.object(sim_harness.runfiles, "Create", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "unavailable"):
                sim_harness.talos_binary("LAUNCHER")

        missing_resolver = mock.Mock()
        missing_resolver.Rlocation.return_value = None
        with mock.patch.dict(
            os.environ, {"LAUNCHER": "talos/missing"}, clear=True
        ), mock.patch.object(
            sim_harness.runfiles, "Create", return_value=missing_resolver
        ):
            with self.assertRaisesRegex(RuntimeError, "not found"):
                sim_harness.talos_binary("LAUNCHER")

    def test_launcher_env_sets_realtime_only_on_darwin(self):
        with mock.patch.dict(os.environ, {"EXISTING": "1"}, clear=True):
            with mock.patch.object(sim_harness.sys, "platform", "linux"):
                env = sim_harness.launcher_env(EXTRA="val")
                self.assertEqual(env, {"EXISTING": "1", "EXTRA": "val"})
            with mock.patch.object(sim_harness.sys, "platform", "darwin"):
                env = sim_harness.launcher_env(EXTRA="val")
                self.assertEqual(
                    env,
                    {"EXISTING": "1", "EXTRA": "val", "TALOS_REALTIME": "1"},
                )

    # REQ-RT-07
    def test_assert_realtime_checks_macos_grants_and_skips_linux(self):
        bad_manifest = {
            "nodes": [
                {"name": "hardware_node", "loop_tier": "bridge", "realtime": "partial"},
                {"name": "drivetrain", "loop_tier": "control", "realtime": "full"},
            ]
        }
        good_manifest = {
            "nodes": [
                {"name": "hardware_node", "loop_tier": "bridge", "realtime": "full"},
                {"name": "drivetrain", "loop_tier": "control", "realtime": "full"},
                {"name": "telemetry", "loop_tier": "telemetry", "realtime": "none"},
            ]
        }

        with mock.patch.object(sim_harness.sys, "platform", "linux"):
            sim_harness.assert_realtime(
                self, "talos: realtime scheduling incomplete", bad_manifest
            )

        with mock.patch.object(sim_harness.sys, "platform", "darwin"):
            sim_harness.assert_realtime(self, "all ok", good_manifest)
            sim_harness.assert_realtime(self, "all ok")
            with self.assertRaises(AssertionError):
                sim_harness.assert_realtime(
                    self, "talos: realtime scheduling incomplete", good_manifest
                )
            with self.assertRaises(AssertionError):
                sim_harness.assert_realtime(self, "all ok", bad_manifest)
            no_bridge = {
                "nodes": [
                    {"name": "drivetrain", "loop_tier": "control", "realtime": "full"}
                ]
            }
            with self.assertRaises(AssertionError):
                sim_harness.assert_realtime(self, "all ok", no_bridge)


if __name__ == "__main__":
    unittest.main()
