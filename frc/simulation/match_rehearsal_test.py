"""Hermetic unit tests for frc/simulation/match_rehearsal.py.

Covers config validation, robot TOML loading, startup/schedule-start helpers,
restart timeline formatting, manifest verification, Driver Station phase/lag
checks, owner rate & disabled-neutrality checks, restarted-node stale-target
rejection & deadline checks, and full `run_match_rehearsal` happy/failure
paths using fake clocks, signals, and sessions (REQ-DEV-05, REQ-SAFE-31).
"""

import io
import json
from pathlib import Path
import signal
import tempfile
import unittest

from frc.simulation import match_rehearsal
from talOS.launcher import tlog_read

_BASE_NS = 5_000_000_000
_NS_PER_MS = 1_000_000
_NS_PER_S = 1_000_000_000
_NAME_FIELD_BYTES = 64
_TOPIC_SOURCE_ID = 7
_DRIVE_MOTOR_ID = 1
_STEER_MOTOR_ID = 2
_MECHANISM_MOTOR_ID = 3
_FLAG_DISABLED = 1
_FLAG_AUTO = 13
_FLAG_TELEOP = 21


def _motor_entry(
    motor_id: int, mode: str = "neutral", demand: float = 0.0
) -> dict[str, object]:
    return {
        "id": motor_id,
        "mode": mode,
        "slot": 0,
        "demand": demand,
        "feedforward_v": 0.0,
    }


def _ds_row(process: str, now_ms: float, flags: int, kind: str = "MESSAGE") -> dict:
    return {
        "process": process,
        "topic": "/hw/state/driver_station",
        "kind": kind,
        "now_ms": now_ms,
        "hardware": {
            "flags": flags,
            "joysticks": [{"port": 0, "axes": [0.0, 0.0, 0.0], "buttons": 0}],
        },
    }


def _request_row(
    process: str, now_ms: float, motors: list[dict[str, object]]
) -> dict:
    return {
        "process": process,
        "topic": f"/hw/request/{process}",
        "kind": "SEND",
        "now_ms": now_ms,
        "hardware": {"motors": motors},
    }


def _command_row(now_ms: float, motors: list[dict[str, object]]) -> dict:
    return {
        "process": "hardware_node",
        "topic": "/hw/command",
        "kind": "SEND",
        "now_ms": now_ms,
        "hardware": {"motors": motors},
    }


def _target_row(
    now_ms: float, publish_ms: float, active: bool, topic: str = "/drivetrain/target/teleop"
) -> dict:
    return {
        "process": "drivetrain",
        "topic": topic,
        "kind": "MESSAGE",
        "now_ms": now_ms,
        "publish_ms": publish_ms,
        "decoded": f"{{ active: {'true' if active else 'false'} }}",
    }


def _make_tlog(
    process: str,
    topic: str,
    origin_ns: int,
    first_record_ns: int,
    first_send_ns: int,
) -> bytes:
    """Build a minimal v8 `.tlog` with a SEND record on `topic`."""
    entry = tlog_read.ENTRY.pack(
        _TOPIC_SOURCE_ID,
        tlog_read.SEND,
        0,
        0,
        1,
        0,
        0,
        topic.encode("utf-8").ljust(_NAME_FIELD_BYTES, b"\0"),
        0,
        0,
        0,
    )
    out = bytearray(
        tlog_read.FILE.pack(
            b"TALOSLOG",
            tlog_read.VERSIONS[-1],
            tlog_read.FILE.size,
            0,
            origin_ns,
            0,
            1,
            0,
            process.encode("utf-8").ljust(_NAME_FIELD_BYTES, b"\0"),
            0,
        )
    )
    out += entry
    records = [
        (tlog_read.TIMER, 1, first_record_ns),
        (tlog_read.SEND, _TOPIC_SOURCE_ID, first_send_ns),
    ]
    for index, (kind, source_id, now_ns) in enumerate(records):
        out += tlog_read.RECORD.pack(
            tlog_read.RECORD_MAGIC,
            kind,
            source_id,
            index,
            now_ns,
            now_ns,
            0,
            0,
            0,
            0,
            0,
            0,
        )
    return bytes(out)


def _write_test_robot_configs(root: Path) -> Path:
    cfg_dir = root / "config"
    sub_dir = cfg_dir / "subsystems"
    sub_dir.mkdir(parents=True)
    (sub_dir / "drivetrain.toml").write_text(
        "[subsystem]\nperiod_us = 20000\n"
        "[motors.fl_drive]\ncan_id = 1\n"
        "[motors.fl_steer]\ncan_id = 2\n",
        encoding="utf-8",
    )
    (sub_dir / "intake.toml").write_text(
        "[subsystem]\nperiod_us = 20000\n"
        "[motors.roller]\ncan_id = 3\n",
        encoding="utf-8",
    )
    (cfg_dir / "robot.toml").write_text(
        "[robot]\nperiod_us = 20000\ncommand_timeout_us = 100000\n"
        '[[subsystems]]\nname = "drivetrain"\npath = "subsystems/drivetrain.toml"\n'
        '[[subsystems]]\nname = "intake"\npath = "subsystems/intake.toml"\n',
        encoding="utf-8",
    )
    sim_cfg = cfg_dir / "robot_sim.toml"
    sim_cfg.write_text('include = "robot.toml"\n', encoding="utf-8")
    return sim_cfg


# REQ-DEV-05, REQ-SAFE-31
class MatchRehearsalConfigAndHelpersTest(unittest.TestCase):

    def test_validate_config_rejects_invalid_fields(self):
        valid = match_rehearsal.MatchRehearsalConfig(
            config_rel="config/robot_sim.toml",
            actuator_owners=("drivetrain", "intake"),
        )
        match_rehearsal.validate_config(valid)

        invalid_cases = [
            {"config_rel": ""},
            {"killed_node": ""},
            {"killed_node": "arm", "actuator_owners": ("drivetrain",)},
            {"paused_producer": ""},
            {"target_topic": ""},
            {"actuator_owners": ()},
            {"expected_phase_flags": (1,)},
            {"kill_at_s": float("nan")},
            {"pause_s": 0.0},
            {"kill_at_s": 10.0, "pause_s": 3.0, "match_end_s": 13.0},
            {"restart_deadline_ms": -5.0},
            {"min_restarted_requests": -1},
        ]
        for overrides in invalid_cases:
            base = {
                "config_rel": "config/robot_sim.toml",
                "actuator_owners": ("drivetrain",),
            }
            base.update(overrides)
            with self.assertRaises(ValueError, msg=str(overrides)):
                match_rehearsal.validate_config(
                    match_rehearsal.MatchRehearsalConfig(**base)
                )

    def test_load_robot_config_and_owner_periods(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sim_cfg = _write_test_robot_configs(root)
            robot_path, robot = match_rehearsal.load_robot_config(sim_cfg)
            self.assertEqual(robot_path.name, "robot.toml")
            self.assertEqual(
                match_rehearsal.resolve_owner_period_us(
                    robot_path, robot, "drivetrain"
                ),
                20000,
            )
            inline = root / "inline.toml"
            inline.write_text(
                "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
                "[subsystems.drivetrain]\nperiod_us = 5000\n"
                "[subsystems.arm]\n",
                encoding="utf-8",
            )
            in_path, in_robot = match_rehearsal.load_robot_config(inline)
            self.assertEqual(
                match_rehearsal.resolve_owner_period_us(
                    in_path, in_robot, "drivetrain"
                ),
                5000,
            )
            self.assertEqual(
                match_rehearsal.resolve_owner_period_us(in_path, in_robot, "arm"),
                10000,
            )

    def test_all_nodes_started_and_atomic_schedule_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            log_a = tmp_dir / "a.tlog"
            log_b = tmp_dir / "b.tlog"
            manifest = {
                "nodes": [
                    {"name": "sim_gateway", "pid": 0, "log_paths": []},
                    {"name": "drivetrain", "pid": 100, "log_paths": [str(log_a)]},
                    {"name": "intake", "pid": 101, "log_paths": [str(log_b)]},
                ]
            }
            self.assertFalse(match_rehearsal.all_nodes_started(manifest))
            manifest["nodes"][0]["pid"] = 99
            log_a.write_bytes(b"")
            self.assertFalse(match_rehearsal.all_nodes_started(manifest))
            log_b.write_bytes(b"")
            self.assertTrue(match_rehearsal.all_nodes_started(manifest))

            start_file = tmp_dir / "schedule_start"
            match_rehearsal.write_schedule_start(start_file, 123_456_789)
            self.assertEqual(start_file.read_text(encoding="utf-8"), "123456789")
            self.assertFalse(start_file.with_suffix(".tmp").exists())

    def test_print_restart_timeline_formats_deltas_and_handles_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            tlog_path = tmp_dir / "drivetrain_2.tlog"
            kill_ns = _BASE_NS
            origin_ns = _BASE_NS + 40 * _NS_PER_MS
            first_ns = _BASE_NS + 55 * _NS_PER_MS
            send_ns = _BASE_NS + 75 * _NS_PER_MS
            tlog_path.write_bytes(
                _make_tlog(
                    "drivetrain",
                    "/hw/request/drivetrain",
                    origin_ns,
                    first_ns,
                    send_ns,
                )
            )
            manifest_path = tmp_dir / "manifest.json"
            manifest_path.write_text(
                json.dumps(
                    {
                        "nodes": [
                            {
                                "name": "drivetrain",
                                "log_paths": [str(tlog_path)],
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )
            buf = io.StringIO()
            line = match_rehearsal.print_restart_timeline(
                manifest_path, kill_ns, out=buf
            )
            self.assertIn("kill->loop origin 40.0 ms", line)
            self.assertIn("origin->run() 15.0 ms", line)
            self.assertIn("run()->first request 20.0 ms", line)
            self.assertIn(line, buf.getvalue())

            missing_buf = io.StringIO()
            missing_line = match_rehearsal.print_restart_timeline(
                tmp_dir / "missing.json", kill_ns, out=missing_buf
            )
            self.assertIn("timeline unavailable", missing_line)


# REQ-SAFE-31
class MatchRehearsalVerificationTest(unittest.TestCase):

    def test_verify_manifest_enforces_single_node_restart_isolation(self):
        good = {
            "start_wall_ns": 100,
            "end_wall_ns": 200,
            "nodes": [
                {
                    "name": "drivetrain",
                    "pid": 202,
                    "exit_code": 0,
                    "recorder_failed": False,
                    "quarantined": False,
                    "restart_count": 1,
                    "log_paths": ["a.tlog", "b.tlog"],
                },
                {
                    "name": "intake",
                    "pid": 105,
                    "exit_code": 0,
                    "recorder_failed": False,
                    "quarantined": False,
                    "restart_count": 0,
                    "log_paths": ["c.tlog"],
                },
            ],
        }
        nodes = match_rehearsal.verify_manifest(
            self, good, killed_node="drivetrain", killed_pid=101
        )
        self.assertEqual(nodes["drivetrain"]["pid"], 202)

        # Peer unexpectedly restarted -> fail.
        peer_restarted = json.loads(json.dumps(good))
        peer_restarted["nodes"][1]["restart_count"] = 1
        with self.assertRaises(AssertionError):
            match_rehearsal.verify_manifest(
                self, peer_restarted, killed_node="drivetrain", killed_pid=101
            )

        # Killed node kept same PID -> fail.
        with self.assertRaises(AssertionError):
            match_rehearsal.verify_manifest(
                self, good, killed_node="drivetrain", killed_pid=202
            )

    def test_verify_driver_station_phases_and_lag(self):
        cfg = match_rehearsal.MatchRehearsalConfig(
            config_rel="config/robot_sim.toml"
        )
        ds_rows = [
            _ds_row("intake", 500.0, _FLAG_DISABLED),
            _ds_row("intake", 1020.0, _FLAG_AUTO),
            _ds_row("intake", 2000.0, _FLAG_AUTO),
            _ds_row("intake", 2900.0, _FLAG_AUTO),
            _ds_row("intake", 3800.0, _FLAG_AUTO),
            _ds_row("intake", 4700.0, _FLAG_AUTO),
            _ds_row("intake", 5020.0, _FLAG_DISABLED),
            _ds_row("intake", 5900.0, _FLAG_DISABLED),
            _ds_row("intake", 6020.0, _FLAG_TELEOP),
            _ds_row("intake", 6900.0, _FLAG_TELEOP),
            _ds_row("intake", 7800.0, _FLAG_TELEOP),
            _ds_row("intake", 8700.0, _FLAG_TELEOP),
            _ds_row("intake", 9600.0, _FLAG_TELEOP),
            _ds_row("intake", 10500.0, _FLAG_TELEOP),
            _ds_row("intake", 11020.0, _FLAG_DISABLED),
            _ds_row("intake", 11800.0, _FLAG_DISABLED),
        ]
        phases, gap = match_rehearsal.verify_driver_station_phases(
            self, ds_rows, start_ms=0.0, config=cfg, out=io.StringIO()
        )
        self.assertEqual([f for _, f in phases], [1, 13, 1, 21, 1])
        self.assertLess(gap, 1000.0)

        # Autonomous starting BEFORE schedule start+1000 ms fails.
        early_auto = list(ds_rows)
        early_auto[1] = _ds_row("intake", 950.0, _FLAG_AUTO)
        with self.assertRaises(AssertionError):
            match_rehearsal.verify_driver_station_phases(
                self, early_auto, start_ms=0.0, config=cfg, out=io.StringIO()
            )

    def test_verify_owner_disabled_neutrality_rejects_disabled_actuation(self):
        cfg = match_rehearsal.MatchRehearsalConfig(
            config_rel="config/robot_sim.toml",
            actuator_owners=("drivetrain",),
        )
        rows = [
            _ds_row("drivetrain", 0.0, _FLAG_DISABLED),
            _request_row("drivetrain", 20.0, [_motor_entry(1, "neutral", 0.0)]),
            _request_row(
                "drivetrain", 40.0, [_motor_entry(1, "velocity", 2.0)]
            ),
        ]
        commands = [_command_row(60.0, [_motor_entry(1, "neutral", 0.0)])]
        with self.assertRaises(AssertionError) as ctx:
            match_rehearsal.verify_owner_rates_and_disabled_neutrality(
                self,
                rows,
                owners=("drivetrain",),
                owner_periods_us={"drivetrain": 20000},
                killed_node="drivetrain",
                commands=commands,
                ds_start_ms=0.0,
                config=cfg,
            )
        self.assertIn("non-neutral while disabled", str(ctx.exception))

    def test_verify_restarted_node_isolation_rejects_stale_and_late_restart(
        self,
    ):
        cfg = match_rehearsal.MatchRehearsalConfig(
            config_rel="config/robot_sim.toml",
            restart_deadline_ms=150.0,
        )
        neutral_motors = [
            _motor_entry(_DRIVE_MOTOR_ID, "neutral", 0.0),
            _motor_entry(_STEER_MOTOR_ID, "neutral", 0.0),
        ]
        driving_motors = [
            _motor_entry(_DRIVE_MOTOR_ID, "velocity", 3.0),
            _motor_entry(_STEER_MOTOR_ID, "position", 0.1),
        ]
        # Clean restarted log: neutral during [8060, 8300), then active after
        # fresh post-kill target at publish_ms=8310.
        restarted_rows = [
            _request_row("drivetrain", 8060.0 + i * 20.0, neutral_motors)
            for i in range(12)
        ] + [
            _target_row(8315.0, 8310.0, active=True),
            _request_row("drivetrain", 8320.0, driving_motors),
        ]
        first_ms = match_rehearsal.verify_restarted_node_isolation(
            self,
            restarted_rows,
            killed_node="drivetrain",
            target_topic="/drivetrain/target/teleop",
            motor_ids=[_DRIVE_MOTOR_ID, _STEER_MOTOR_ID],
            kill_ms=8000.0,
            first_resume_ms=8300.0,
            timeout_ms=100.0,
            config=cfg,
        )
        self.assertAlmostEqual(first_ms, 8060.0)

        # Stale target (published BEFORE kill_ms=8000) must fail.
        stale_rows = [
            _request_row("drivetrain", 8060.0 + i * 20.0, neutral_motors)
            for i in range(12)
        ] + [
            _target_row(8315.0, 7990.0, active=True),
            _request_row("drivetrain", 8320.0, driving_motors),
        ]
        with self.assertRaises(AssertionError) as ctx:
            match_rehearsal.verify_restarted_node_isolation(
                self,
                stale_rows,
                killed_node="drivetrain",
                target_topic="/drivetrain/target/teleop",
                motor_ids=[_DRIVE_MOTOR_ID, _STEER_MOTOR_ID],
                kill_ms=8000.0,
                first_resume_ms=8300.0,
                timeout_ms=100.0,
                config=cfg,
            )
        self.assertIn("fresh post-crash target", str(ctx.exception))

        # Missed restart_deadline_ms must fail.
        tight_cfg = match_rehearsal.MatchRehearsalConfig(
            config_rel="config/robot_sim.toml",
            restart_deadline_ms=30.0,
        )
        with self.assertRaises(AssertionError) as deadline_ctx:
            match_rehearsal.verify_restarted_node_isolation(
                self,
                restarted_rows,
                killed_node="drivetrain",
                target_topic="/drivetrain/target/teleop",
                motor_ids=[_DRIVE_MOTOR_ID, _STEER_MOTOR_ID],
                kill_ms=8000.0,
                first_resume_ms=8300.0,
                timeout_ms=100.0,
                config=tight_cfg,
            )
        self.assertIn("restarted in 60.0 ms", str(deadline_ctx.exception))


# REQ-DEV-05, REQ-SAFE-31
class RunMatchRehearsalEndToEndFakeTest(unittest.TestCase):

    def _build_full_session_data(
        self, start_ms: float
    ) -> tuple[list[dict], list[dict]]:
        """Synthesize dense, consistent main + restarted JSONL rows."""
        neutral_dt = [
            _motor_entry(_DRIVE_MOTOR_ID, "neutral", 0.0),
            _motor_entry(_STEER_MOTOR_ID, "neutral", 0.0),
        ]
        drive_dt = [
            _motor_entry(_DRIVE_MOTOR_ID, "velocity", 2.5),
            _motor_entry(_STEER_MOTOR_ID, "position", 0.0),
        ]
        neutral_in = [_motor_entry(_MECHANISM_MOTOR_ID, "neutral", 0.0)]
        active_in = [_motor_entry(_MECHANISM_MOTOR_ID, "velocity", 4.0)]

        def phase_flag(t_ms: float) -> int:
            rel = t_ms - start_ms
            if rel < 1000.0:
                return _FLAG_DISABLED
            if rel < 5000.0:
                return _FLAG_AUTO
            if rel < 6000.0:
                return _FLAG_DISABLED
            if rel < 11000.0:
                return _FLAG_TELEOP
            return _FLAG_DISABLED

        rows: list[dict] = []
        kill_ms = start_ms + 8000.0
        resume_ms = start_ms + 8300.0
        for step in range(0, 13000, 20):
            t = start_ms + float(step)
            flag = phase_flag(t)
            rows.append(_ds_row("intake", t, flag))
            rows.append(_ds_row("drivetrain", t, flag))

            rel = t - start_ms
            dt_motors = (
                drive_dt
                if (1200.0 <= rel < 4800.0 or 6500.0 <= rel < 8000.0)
                else neutral_dt
            )
            in_motors = active_in if 6900.0 <= rel < 8000.0 else neutral_in
            rows.append(_request_row("intake", t, in_motors))
            if t < kill_ms or t >= resume_ms:
                rows.append(_request_row("drivetrain", t, dt_motors))
            cmd_motors = (
                drive_dt
                if (6500.0 <= rel < 8000.0)
                else neutral_dt
            )
            rows.append(_command_row(t, cmd_motors + in_motors))

        # Restarted drivetrain log shifted relative to restarted_origin.
        restarted_origin_offset = kill_ms + 40.0
        restarted_rows: list[dict] = []
        for t in range(int(kill_ms + 60), int(resume_ms), 20):
            restarted_rows.append(
                _request_row(
                    "drivetrain", float(t) - restarted_origin_offset, neutral_dt
                )
            )
        restarted_rows.append(
            _target_row(
                resume_ms + 15.0 - restarted_origin_offset,
                resume_ms + 10.0 - restarted_origin_offset,
                active=True,
            )
        )
        restarted_rows.append(
            _request_row(
                "drivetrain",
                resume_ms + 20.0 - restarted_origin_offset,
                drive_dt,
            )
        )
        return rows, restarted_rows

    def test_run_match_rehearsal_happy_path_and_failure_cleanup(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _write_test_robot_configs(root)
            session_dir = root / "sessions" / "s1"
            session_dir.mkdir(parents=True)
            log_dt_1 = session_dir / "drivetrain_1.tlog"
            log_dt_2 = session_dir / "drivetrain_2.tlog"
            log_in = session_dir / "intake.tlog"
            log_dt_1.write_bytes(b"old")
            log_in.write_bytes(b"in")
            manifest_path = session_dir / "manifest.json"

            now_ns = [_BASE_NS]
            mono_ns = [_BASE_NS]
            signals_sent: list[tuple[int, int]] = []
            marked_success = [False]
            captured_start_file: list[Path] = []
            host_sleep_inject_ns = [0]
            fail_on_kill = [False]

            def fake_clock_ns() -> int:
                return now_ns[0]

            def fake_mono_ns() -> int:
                return mono_ns[0]

            def fake_sleep(seconds: float) -> None:
                delta_ns = round(seconds * _NS_PER_S)
                now_ns[0] += delta_ns + host_sleep_inject_ns[0]
                mono_ns[0] += delta_ns

            def fake_send_signal(pid: int, sig: int) -> None:
                signals_sent.append((pid, sig))
                if fail_on_kill[0] and sig == signal.SIGKILL:
                    raise RuntimeError("injected kill failure")

            start_ms = 1000.0  # start_ns = _BASE_NS + 1 s, baseline = _BASE_NS
            main_rows, restarted_rows = self._build_full_session_data(start_ms)
            kill_ns_expected = _BASE_NS + 9 * _NS_PER_S
            log_dt_2.write_bytes(
                _make_tlog(
                    "drivetrain",
                    "/hw/request/drivetrain",
                    kill_ns_expected + 40 * _NS_PER_MS,
                    kill_ns_expected + 50 * _NS_PER_MS,
                    kill_ns_expected + 60 * _NS_PER_MS,
                )
            )

            initial_manifest = {
                "start_wall_ns": 1000,
                "end_wall_ns": 2000,
                "nodes": [
                    {"name": "sim_gateway", "pid": 50, "log_paths": []},
                    {"name": "driver", "pid": 51, "log_paths": []},
                    {
                        "name": "drivetrain",
                        "pid": 52,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 0,
                        "log_paths": [str(log_dt_1)],
                    },
                    {
                        "name": "intake",
                        "pid": 53,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 0,
                        "log_paths": [str(log_in)],
                    },
                ],
            }
            final_manifest = {
                "start_wall_ns": 1000,
                "end_wall_ns": 5000,
                "nodes": [
                    {
                        "name": "sim_gateway",
                        "pid": 50,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 0,
                        "log_paths": [],
                    },
                    {
                        "name": "driver",
                        "pid": 51,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 0,
                        "log_paths": [],
                    },
                    {
                        "name": "drivetrain",
                        "pid": 99,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 1,
                        "log_paths": [str(log_dt_1), str(log_dt_2)],
                    },
                    {
                        "name": "intake",
                        "pid": 53,
                        "exit_code": 0,
                        "recorder_failed": False,
                        "quarantined": False,
                        "restart_count": 0,
                        "log_paths": [str(log_in)],
                    },
                ],
            }
            manifest_path.write_text(
                json.dumps(final_manifest), encoding="utf-8"
            )

            class FakeProc:
                def poll(self) -> None:
                    return None

            class FakeSession:
                def __init__(self, _cfg: Path, **kwargs: object) -> None:
                    gw_args = kwargs["gateway_args"]
                    idx = gw_args.index("--schedule-start-file")
                    captured_start_file.append(Path(gw_args[idx + 1]))
                    self.proc = FakeProc()
                    self.tmp_dir = root
                    self.session_dir = session_dir
                    self.diagnostics = "launcher ok\n"

                def __enter__(self) -> "FakeSession":
                    return self

                def __exit__(self, *_exc: object) -> None:
                    return None

                def wait_for_manifest(
                    self, *, timeout_s: float, predicate: object
                ) -> tuple[Path, dict]:
                    self.predicate_ok = predicate(
                        manifest_path, initial_manifest
                    )
                    return manifest_path, initial_manifest

                def stop(self, *, timeout_s: float) -> int:
                    return 0

                def read_manifest(self) -> dict:
                    return final_manifest

                def read_launcher_log(self) -> str:
                    return self.diagnostics

                def mark_success(self) -> None:
                    marked_success[0] = True

                def dump_jsonl(self, **kwargs: object) -> list[dict]:
                    if kwargs.get("log_paths"):
                        return [dict(r) for r in restarted_rows]
                    return [dict(r) for r in main_rows]

            def fake_baseline(path: Path) -> int:
                if path == log_dt_2:
                    return kill_ns_expected + 40 * _NS_PER_MS
                return _BASE_NS

            cfg = match_rehearsal.MatchRehearsalConfig(
                config_rel="config/robot_sim.toml",
                actuator_owners=("drivetrain", "intake"),
                verify_mechanism_owners=("intake",),
                restart_deadline_ms=150.0,
            )
            out = io.StringIO()
            result = match_rehearsal.run_match_rehearsal(
                self,
                cfg,
                workspace_root=root,
                session_factory=FakeSession,
                node_clock_ns=fake_clock_ns,
                monotonic_ns=fake_mono_ns,
                sleep=fake_sleep,
                send_signal=fake_send_signal,
                assert_realtime_fn=lambda *_a: None,
                log_baseline_fn=fake_baseline,
                out=out,
            )
            self.assertTrue(marked_success[0])
            self.assertEqual(
                signals_sent,
                [
                    (51, signal.SIGSTOP),
                    (52, signal.SIGKILL),
                    (51, signal.SIGCONT),
                ],
            )
            self.assertEqual(len(captured_start_file), 1)
            self.assertAlmostEqual(result.kill_ms, 9000.0)
            self.assertAlmostEqual(result.first_resume_ms, 9300.0)
            self.assertAlmostEqual(result.restarted_first_request_ms, 9060.0)

            # Failure during SIGKILL must SIGCONT paused producer and print
            # restart timeline diagnostics.
            signals_sent.clear()
            marked_success[0] = False
            now_ns[0] = _BASE_NS
            mono_ns[0] = _BASE_NS
            fail_on_kill[0] = True
            err_out = io.StringIO()
            with self.assertRaises(RuntimeError):
                match_rehearsal.run_match_rehearsal(
                    self,
                    cfg,
                    workspace_root=root,
                    session_factory=FakeSession,
                    node_clock_ns=fake_clock_ns,
                    monotonic_ns=fake_mono_ns,
                    sleep=fake_sleep,
                    send_signal=fake_send_signal,
                    assert_realtime_fn=lambda *_a: None,
                    log_baseline_fn=fake_baseline,
                    out=err_out,
                )
            self.assertFalse(marked_success[0])
            self.assertEqual(
                signals_sent,
                [
                    (51, signal.SIGSTOP),
                    (52, signal.SIGKILL),
                    (51, signal.SIGCONT),
                ],
            )
            self.assertIn("drivetrain restart:", err_out.getvalue())
            self.assertIn("launcher ok", err_out.getvalue())

            # Host sleep exceeding max_host_sleep_ms fails cleanly.
            fail_on_kill[0] = False
            host_sleep_inject_ns[0] = 200 * _NS_PER_MS
            now_ns[0] = _BASE_NS
            mono_ns[0] = _BASE_NS
            with self.assertRaises(AssertionError) as sleep_ctx:
                match_rehearsal.run_match_rehearsal(
                    self,
                    cfg,
                    workspace_root=root,
                    session_factory=FakeSession,
                    node_clock_ns=fake_clock_ns,
                    monotonic_ns=fake_mono_ns,
                    sleep=fake_sleep,
                    send_signal=fake_send_signal,
                    assert_realtime_fn=lambda *_a: None,
                    log_baseline_fn=fake_baseline,
                    out=io.StringIO(),
                )
            self.assertIn("host slept", str(sleep_ctx.exception))


if __name__ == "__main__":
    unittest.main()
