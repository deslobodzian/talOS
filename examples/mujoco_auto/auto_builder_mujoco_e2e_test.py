"""Headless end-to-end Auto Builder + MuJoCo physics verification.

Every scenario starts from the real `//studio/auto:auto_builder` HTTP APIs
writing paths and `autonomous.toml` into an isolated temp workspace copy, then
launches headless `//talOS/launcher --sim` against
`//talOS/simulation/mujoco/arena:sim_gateway` and real C++ robot nodes
(`drivetrain`, `shooter_intake`, `autonomous`, `telemetry`).

Completion is judged strictly from recorded node/schedule-clock logs
(`/sim/state/match`, `/autonomous/state`, `/drivetrain/state/pose`,
`/sim/state/chassis`, `/shooter_intake/state`, `/hw/request/shooter_intake`,
`/hw/state`), never from blind wall-clock sleeps. On any failure, launch logs
and session directories are preserved in `TEST_UNDECLARED_OUTPUTS_DIR`.
"""

import http.client
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from talOS.build import sim_check

FIELD_LENGTH_M = 16.0
FIELD_WIDTH_M = 8.0

BLUE_START_X_M = 4.6
BLUE_START_Y_M = -1.3
BLUE_START_YAW_RAD = -0.4366

BLUE_SCORE_X_M = 6.093
BLUE_SCORE_Y_M = -1.302
BLUE_SCORE_YAW_RAD = -0.4366

POSE_TOLERANCE_M = 0.30
YAW_TOLERANCE_RAD = 0.25
SLOW_ZONE_X_MIN_M = 5.15
SLOW_ZONE_X_MAX_M = 5.75
SLOW_ZONE_LIMIT_MPS = 1.0
SLOW_ZONE_MEASURED_CAP_MPS = 1.65

MIN_SHOTS_LAUNCHED = 4
MIN_BLUE_POINTS = 3
MIN_FLYWHEEL_RPS = 35.0
MIN_FEEDER_RPS = 15.0
MIN_ROLLER_RPS = 5.0

POLL_S = 0.25
READY_TIMEOUT_S = 60
LOG_DUMP_TIMEOUT_S = 30
HTTP_TIMEOUT_S = 15
BUILDER_STOP_TIMEOUT_S = 5

MATCH_TOPIC = "/sim/state/match"
CHASSIS_TOPIC = "/sim/state/chassis"
POSE_TOPIC = "/drivetrain/state/pose"
AUTO_STATE_TOPIC = "/autonomous/state"
AUTO_STATUS_TOPIC = "/autonomous/status"
SHOOTER_STATE_TOPIC = "/shooter_intake/state"
SHOOTER_REQUEST_TOPIC = "/hw/request/shooter_intake"
HW_STATE_TOPIC = "/hw/state"

_BARE_KEY_RE = re.compile(r"\b([A-Za-z_]\w*)\s*:")
_LISTENING_RE = re.compile(r"listening\s+127\.0\.0\.1:(\d+)")


def rlocation(path):
    found = runfiles.Create().Rlocation(path, source_repo="")
    if not found or not os.path.exists(found):
        raise FileNotFoundError(f"missing runfile: {path}")
    return found


def wrap_angle_rad(angle_rad):
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def angle_diff_rad(a_rad, b_rad):
    return abs(wrap_angle_rad(a_rad - b_rad))


def write_schedule_start(path, start_ns):
    pending = f"{path}.pending"
    with open(pending, "w", encoding="utf-8") as handle:
        handle.write(str(int(start_ns)))
    os.replace(pending, path)


def copy_robot_workspace(config_sim_path, actions_path, dst_root):
    """Copy configuration files as regular files into an isolated workspace."""
    src_cfg = Path(config_sim_path).parent
    dst_cfg = Path(dst_root) / "main_processor" / "configuration"
    dst_cfg.mkdir(parents=True, exist_ok=True)
    for rel in (
        "robot.toml",
        "robot_sim.toml",
        "mujoco/field.xml",
        "mujoco/robot.xml",
        "subsystems/autonomous.toml",
        "subsystems/drivetrain.toml",
        "subsystems/shooter_intake.toml",
        "subsystems/telemetry.toml",
        "trajectories/baseline_score.path.json",
        "trajectories/choreo_approach.traj",
    ):
        src = src_cfg / rel
        dst = dst_cfg / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    shutil.copy2(actions_path, dst_cfg / "auto_actions.json")
    return Path(dst_root), dst_cfg


def dump_topic(log_dump, inputs, topic, node):
    if isinstance(inputs, (str, os.PathLike)):
        inputs = [str(inputs)]
    proc = subprocess.run(
        [
            log_dump,
            "--format",
            "jsonl",
            "--node",
            node,
            "--topic",
            topic,
            "--",
            *inputs,
        ],
        capture_output=True,
        text=True,
        timeout=LOG_DUMP_TIMEOUT_S,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"log_dump exited {proc.returncode}: {proc.stderr}")
    return [
        json.loads(line)
        for line in proc.stdout.splitlines()
        if line.startswith("{")
    ]


def flat_fields(record):
    out = {}
    body = record["decoded"].strip("{}").strip()
    if not body:
        return out
    for item in body.split(", "):
        key, value = item.split(": ", 1)
        out[key] = value
    return out


def decode_nested_struct(record):
    return json.loads(_BARE_KEY_RE.sub(r'"\1":', record["decoded"]))


def live_telemetry_records(log_dump, session_dir, topic):
    logs = sorted(str(p) for p in Path(session_dir).glob("telemetry*.tlog"))
    if not logs:
        return []
    return [
        r
        for r in dump_topic(log_dump, logs, topic, "telemetry")
        if r["kind"] == "MESSAGE"
    ]


class AutoBuilderClient:
    """Context manager launching real //studio/auto:auto_builder on loopback."""

    def __init__(self, binary_path, robot_dir):
        self._binary = str(binary_path)
        self._robot_dir = str(robot_dir)
        self._proc = None
        self.port = None

    def __enter__(self):
        self._proc = subprocess.Popen(
            [self._binary, "--robot-dir", self._robot_dir, "--port", "0"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        if self._proc.stdout is None:
            raise RuntimeError("auto_builder started without stdout pipe")
        for line in self._proc.stdout:
            match = _LISTENING_RE.search(line)
            if match:
                self.port = int(match.group(1))
                return self
        stderr = self._proc.stderr.read() if self._proc.stderr else ""
        raise RuntimeError(
            f"auto_builder exited before listening (rc={self._proc.poll()}): "
            f"{stderr}"
        )

    def __exit__(self, *_exc):
        if self._proc is None:
            return
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=BUILDER_STOP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=BUILDER_STOP_TIMEOUT_S)
        for stream in (self._proc.stdout, self._proc.stderr):
            if stream is not None:
                stream.close()

    def request_json(self, method, path, payload=None):
        conn = http.client.HTTPConnection(
            "127.0.0.1", self.port, timeout=HTTP_TIMEOUT_S
        )
        headers = {
            "Host": f"127.0.0.1:{self.port}",
            "Origin": f"http://127.0.0.1:{self.port}",
        }
        body = None
        if payload is not None:
            headers["Content-Type"] = "application/json"
            body = json.dumps(payload).encode("utf-8")
        try:
            conn.request(method, path, body=body, headers=headers)
            resp = conn.getresponse()
            raw = resp.read().decode("utf-8")
            return resp.status, json.loads(raw)
        finally:
            conn.close()


def make_choreo_segment_json(name, x0_m, y0_m, x1_m, y1_m, yaw_rad, duration_s):
    """Build a smooth quintic Choreo v3 swerve trajectory JSON string."""
    steps = 16
    samples = []
    for i in range(steps + 1):
        u = i / steps
        t = duration_s * u
        poly = u**3 * (10.0 - 15.0 * u + 6.0 * u * u)
        dpoly = 30.0 * u * u * (1.0 - u) * (1.0 - u) / duration_s
        ddpoly = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / (duration_s**2)
        dx = x1_m - x0_m
        dy = y1_m - y0_m
        samples.append(
            {
                "t": round(t, 6),
                "x": round(x0_m + dx * poly, 6),
                "y": round(y0_m + dy * poly, 6),
                "heading": yaw_rad,
                "vx": round(dx * dpoly, 6),
                "vy": round(dy * dpoly, 6),
                "omega": 0.0,
                "ax": round(dx * ddpoly, 6),
                "ay": round(dy * ddpoly, 6),
                "alpha": 0.0,
                "fx": [0.0, 0.0, 0.0, 0.0],
                "fy": [0.0, 0.0, 0.0, 0.0],
            }
        )
    return json.dumps(
        {
            "name": name,
            "version": 3,
            "trajectory": {
                "config": None,
                "sampleType": "Swerve",
                "waypoints": [0.0, duration_s],
                "samples": samples,
                "splits": [0],
            },
            "events": [],
        }
    )


class AutoBuilderMujocoE2eTest(unittest.TestCase):
    """REQ-DEV-13, REQ-DEV-14, REQ-DEV-37, REQ-DEV-39, REQ-DEV-40, REQ-DEV-41,
    REQ-DEV-46: Full Auto Builder -> MuJoCo rigid-body physics E2E suite."""

    @classmethod
    def setUpClass(cls):
        cls.auto_builder = rlocation(os.environ["AUTO_BUILDER"])
        cls.auto_actions = rlocation(os.environ["AUTO_ACTIONS"])
        cls.config_sim = rlocation(os.environ["CONFIG"])
        cls.launcher = rlocation(os.environ["LAUNCHER"])
        cls.log_dump = rlocation(os.environ["LOG_DUMP"])
        cls.registry_unlink = rlocation(os.environ["REGISTRY_UNLINK"])
        cls.report = sim_check.load_session_report(
            rlocation(os.environ["SESSION_REPORT"])
        )
        cls.runfiles_root = Path(cls.launcher).parents[2]

    def _run_mujoco_session(
        self,
        cfg_dir,
        *,
        mode_schedule,
        extra_gateway_args=(),
        stop_predicate,
        latest_schedule_s,
    ):
        """Launch headless launcher + MuJoCo arena gateway and stop on record."""
        timeout_s = int(os.environ.get("TEST_TIMEOUT") or 300)
        backstop_s = max(
            sim_check.MIN_READY_S, timeout_s - sim_check.HANG_MARGIN_S
        )
        ready_timeout_s = min(READY_TIMEOUT_S, backstop_s)

        previous_sigterm = signal.signal(
            signal.SIGTERM, lambda *_: sys.exit(128 + signal.SIGTERM)
        )
        try:
            with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")
            ) as tmp:
                work = os.path.join(tmp, "work")
                os.makedirs(work)
                os.symlink(
                    str(self.runfiles_root), os.path.join(work, "bazel-bin")
                )
                output = os.path.join(tmp, "sessions")
                os.makedirs(output)
                log = os.path.join(tmp, "launch.log")
                start_file = os.path.join(tmp, "schedule_start")

                env = os.environ.copy()
                env.pop("TALOS_SHM_NAMESPACE", None)
                env["TEST_TMPDIR"] = tmp

                gateway_args = [
                    "--mode-schedule",
                    mode_schedule,
                    "--schedule-start-file",
                    start_file,
                    *extra_gateway_args,
                ]
                gateway_port, bridge_port = sim_check.udp_ports()
                args = [
                    self.launcher,
                    "--config",
                    str(Path(cfg_dir) / "robot_sim.toml"),
                    "--sim",
                    "--start-sim-gateway",
                    "--remote",
                    "127.0.0.1",
                    "--remote-port",
                    str(gateway_port),
                    "--local-port",
                    str(bridge_port),
                    "--output-dir",
                    output,
                    "--duration-s",
                    str(backstop_s),
                ]
                for arg in gateway_args:
                    args += ["--sim-gateway-arg", arg]

                failed = True
                try:
                    sessions = []
                    session = None
                    schedule_started = False
                    stopped_by_record = False
                    try:
                        with open(log, "wb") as out, sim_check.Launch(
                            args, out, cwd=work, env=env
                        ) as launch:
                            unready = sim_check.wait_ready(
                                launch, output, ready_timeout_s
                            )
                            ended = launch.process.poll()
                            if not unready and ended is None:
                                sessions = [
                                    os.path.join(output, d)
                                    for d in os.listdir(output)
                                    if os.path.isdir(os.path.join(output, d))
                                ]
                                if len(sessions) == 1:
                                    session = sessions[0]
                                    while launch.process.poll() is None:
                                        match_recs = [
                                            flat_fields(r)
                                            for r in live_telemetry_records(
                                                self.log_dump,
                                                session,
                                                MATCH_TOPIC,
                                            )
                                        ]
                                        if not schedule_started:
                                            if match_recs:
                                                start_ns = int(
                                                    match_recs[-1][
                                                        "sample_time_ns"
                                                    ]
                                                )
                                                write_schedule_start(
                                                    start_file, start_ns
                                                )
                                                schedule_started = True
                                        else:
                                            auto_recs = [
                                                flat_fields(r)
                                                for r in live_telemetry_records(
                                                    self.log_dump,
                                                    session,
                                                    AUTO_STATE_TOPIC,
                                                )
                                            ]
                                            now_s = (
                                                int(
                                                    match_recs[-1][
                                                        "schedule_time_us"
                                                    ]
                                                )
                                                * 1e-6
                                                if match_recs
                                                else 0.0
                                            )
                                            if now_s >= latest_schedule_s or (
                                                stop_predicate(
                                                    match_recs, auto_recs
                                                )
                                            ):
                                                stopped_by_record = True
                                                break
                                        try:
                                            launch.process.wait(timeout=POLL_S)
                                        except subprocess.TimeoutExpired:
                                            pass
                                ended = launch.process.poll()
                            in_order, killed = launch.finish()
                    finally:
                        subprocess.run(
                            [self.registry_unlink], env=env, check=False
                        )

                    with open(log, encoding="utf-8", errors="replace") as f:
                        launch_output = f.read()
                    diagnostics = (
                        f"{' '.join(args)}\nports {gateway_port}, "
                        f"{bridge_port}\nlaunch output:\n{launch_output}"
                    )
                    self.assertEqual(unready, "", diagnostics)
                    if ended is not None and ended != 0:
                        self.fail(
                            f"launch exited early ({ended}):\n{diagnostics}"
                        )
                    self.assertTrue(in_order, diagnostics)
                    self.assertEqual(killed, [], diagnostics)
                    self.assertEqual(launch.process.returncode, 0, diagnostics)
                    self.assertEqual(len(sessions), 1, diagnostics)
                    self.assertTrue(schedule_started, diagnostics)
                    self.assertTrue(stopped_by_record, diagnostics)
                    self.assertIsNone(ended, diagnostics)
                    self.assertEqual(
                        sim_check.judge(session, self.log_dump, self.report),
                        [],
                        diagnostics,
                    )

                    result = {
                        "launch_output": launch_output,
                        "diagnostics": diagnostics,
                        "match": [
                            flat_fields(r)
                            for r in dump_topic(
                                self.log_dump, session, MATCH_TOPIC, "telemetry"
                            )
                            if r["kind"] == "MESSAGE"
                        ],
                        "chassis": [
                            decode_nested_struct(r)
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                CHASSIS_TOPIC,
                                "telemetry",
                            )
                            if r["kind"] == "MESSAGE"
                        ],
                        "pose": [
                            decode_nested_struct(r)
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                POSE_TOPIC,
                                "drivetrain",
                            )
                            if r["kind"] == "SEND"
                        ],
                        "auto_state": [
                            flat_fields(r)
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                AUTO_STATE_TOPIC,
                                "autonomous",
                            )
                            if r["kind"] == "SEND"
                        ],
                        "auto_status": [
                            flat_fields(r)
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                AUTO_STATUS_TOPIC,
                                "autonomous",
                            )
                            if r["kind"] == "SEND"
                        ],
                        "shooter_state": [
                            decode_nested_struct(r)
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                SHOOTER_STATE_TOPIC,
                                "shooter_intake",
                            )
                            if r["kind"] == "SEND"
                        ],
                        "shooter_requests": [
                            r
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                SHOOTER_REQUEST_TOPIC,
                                "shooter_intake",
                            )
                            if r["kind"] == "SEND"
                        ],
                        "hw_state": [
                            r
                            for r in dump_topic(
                                self.log_dump,
                                session,
                                HW_STATE_TOPIC,
                                "hardware_node",
                            )
                            if r["kind"] == "SEND"
                        ],
                    }
                    failed = False
                    return result
                finally:
                    if failed:
                        kept = sim_check.preserve_failure_artifacts(log, output)
                        if kept:
                            print(
                                f"failure artifacts preserved: {kept}",
                                file=sys.stderr,
                            )
        finally:
            signal.signal(signal.SIGTERM, previous_sigterm)

    # REQ-DEV-13, REQ-DEV-14, REQ-DEV-37, REQ-DEV-39, REQ-DEV-40, REQ-DEV-41,
    # REQ-DEV-46
    def test_scenario_1_auto_builder_author_validate_save_drive_and_shoot(self):
        with tempfile.TemporaryDirectory(
            dir=os.environ.get("TEST_TMPDIR")
        ) as ws_tmp:
            ws_root, cfg_dir = copy_robot_workspace(
                self.config_sim, self.auto_actions, ws_tmp
            )

            with AutoBuilderClient(self.auto_builder, ws_root) as client:
                status, proj = client.request_json("GET", "/api/project")
                self.assertEqual(status, 200, proj)
                self.assertEqual(proj["mode"], "workspace")
                self.assertAlmostEqual(
                    proj["field"]["length_m"], FIELD_LENGTH_M, places=3
                )
                self.assertAlmostEqual(
                    proj["field"]["width_m"], FIELD_WIDTH_M, places=3
                )
                action_names = {a["name"] for a in proj["actions"]}
                self.assertTrue(
                    {
                        "spin_flywheel",
                        "feed_shots",
                        "intake_on",
                        "hold_intake",
                        "spin_wait",
                    }.issubset(action_names),
                    action_names,
                )
                self.assertTrue(
                    {"drivetrain", "shooter_intake", "autonomous"}.issubset(
                        set(proj["subsystems"])
                    ),
                    proj["subsystems"],
                )
                self.assertTrue(
                    any(p["name"] == "baseline_score" for p in proj["paths"])
                )
                self.assertTrue(
                    any(
                        r["name"] == "baseline_score" for r in proj["routines"]
                    )
                )

                # Author and save a brand-new path with slow zone + event marker.
                authored_spec = {
                    "version": 2,
                    "name": "authored_score",
                    "sample_spacing_m": 0.05,
                    "default_corridor_m": 0.25,
                    "default_max_speed_mps": 2.4,
                    "default_max_accel_mps2": 3.0,
                    "waypoints": [
                        {
                            "x_m": BLUE_START_X_M,
                            "y_m": BLUE_START_Y_M,
                            "yaw_rad": BLUE_START_YAW_RAD,
                            "stop": True,
                        },
                        {
                            "x_m": 5.35,
                            "y_m": -1.45,
                            "yaw_rad": BLUE_START_YAW_RAD,
                        },
                        {
                            "x_m": BLUE_SCORE_X_M,
                            "y_m": BLUE_SCORE_Y_M,
                            "yaw_rad": BLUE_SCORE_YAW_RAD,
                            "stop": True,
                            "stop_dwell_s": 0.25,
                        },
                    ],
                    "zones": [
                        {
                            "name": "approach_slow_zone",
                            "s_start_m": 0.5,
                            "s_end_m": 1.2,
                            "max_linear_mps": SLOW_ZONE_LIMIT_MPS,
                        }
                    ],
                    "obstacles": [],
                    "events": [
                        {
                            "name": "spin_up_marker",
                            "s_m": 0.35,
                            "action": "spin_flywheel",
                        }
                    ],
                }

                status, saved_path = client.request_json(
                    "POST",
                    "/api/path/save",
                    {
                        "file_path": "trajectories/authored_score.path.json",
                        "spec": authored_spec,
                    },
                )
                self.assertEqual(status, 200, saved_path)
                self.assertTrue(saved_path["ok"], saved_path)
                self.assertTrue(
                    (cfg_dir / "trajectories/authored_score.path.json").is_file()
                )

                status, eval_path = client.request_json(
                    "POST",
                    "/api/evaluate",
                    {"spec": authored_spec, "alliance": "blue"},
                )
                self.assertEqual(status, 200, eval_path)
                self.assertTrue(eval_path["ok"], eval_path)
                self.assertTrue(math.isfinite(eval_path["duration_s"]))
                self.assertGreater(eval_path["duration_s"], 0.5)
                self.assertGreater(len(eval_path["samples"]), 10)
                for sample in eval_path["samples"]:
                    self.assertTrue(math.isfinite(sample["x_m"]))
                    self.assertTrue(math.isfinite(sample["y_m"]))
                    self.assertTrue(math.isfinite(sample["speed_mps"]))
                    self.assertTrue(math.isfinite(sample["heading_rad"]))
                self.assertTrue(eval_path["markers"], eval_path)
                self.assertEqual(
                    eval_path["markers"][0]["action"], "spin_flywheel"
                )
                self.assertAlmostEqual(
                    eval_path["markers"][0]["s_m"], 0.35, places=2
                )

                # Validate rejection of duplicate and shared-subsystem conflicts.
                status, bad_dup = client.request_json(
                    "POST",
                    "/api/routine/validate",
                    {
                        "name": "baseline_score",
                        "steps": [
                            "parallel do spin_flywheel & do spin_flywheel"
                        ],
                    },
                )
                self.assertEqual(status, 200, bad_dup)
                self.assertFalse(bad_dup["ok"], bad_dup)
                self.assertTrue(bad_dup["errors"], bad_dup)

                status, bad_sub = client.request_json(
                    "POST",
                    "/api/routine/validate",
                    {
                        "name": "baseline_score",
                        "steps": ["parallel do spin_flywheel & do spin_wait"],
                    },
                )
                self.assertEqual(status, 200, bad_sub)
                self.assertFalse(bad_sub["ok"], bad_sub)
                self.assertTrue(
                    any(
                        e.get("kind") == "requirement_conflict"
                        for e in bad_sub["errors"]
                    ),
                    bad_sub,
                )

                # Validate, evaluate, and save the valid compound routine.
                # Spatial marker on `authored_score` launches `spin_flywheel`
                # (requires `flywheel`), disjoint from `hold_intake` (`intake`).
                routine_req = {
                    "name": "baseline_score",
                    "start_pose": {
                        "x_m": BLUE_START_X_M,
                        "y_m": BLUE_START_Y_M,
                        "yaw_rad": BLUE_START_YAW_RAD,
                    },
                    "steps": [
                        "parallel mpcc authored_score & start hold_intake",
                        "wait 0.4",
                        "deadline do feed_shots timeout 6.0 & do intake_on timeout 6.0",
                        "stop flywheel",
                        "stop intake",
                    ],
                }
                status, val_ok = client.request_json(
                    "POST", "/api/routine/validate", routine_req
                )
                self.assertEqual(status, 200, val_ok)
                self.assertTrue(val_ok["ok"], val_ok)
                self.assertEqual(val_ok["errors"], [], val_ok)
                self.assertIn("authored_score", val_ok["unified_diff"])

                status, eval_rt = client.request_json(
                    "POST",
                    "/api/routine/evaluate",
                    {**routine_req, "alliance": "blue"},
                )
                self.assertEqual(status, 200, eval_rt)
                self.assertTrue(eval_rt["ok"], eval_rt)
                self.assertTrue(math.isfinite(eval_rt["total_duration_s"]))
                self.assertGreater(eval_rt["total_duration_s"], 1.0)

                status, save_rt = client.request_json(
                    "POST",
                    "/api/routine/save",
                    {**routine_req, "op": "upsert"},
                )
                self.assertEqual(status, 200, save_rt)
                self.assertTrue(save_rt["ok"], save_rt)
                auto_toml_disk = (
                    cfg_dir / "subsystems/autonomous.toml"
                ).read_text(encoding="utf-8")
                self.assertEqual(save_rt["autonomous_toml_text"], auto_toml_disk)
                self.assertIn("authored_score", auto_toml_disk)

            # Stop once routine finishes into HOLD and flight time settles.
            def stop_when_scored(match_recs, auto_recs):
                if not match_recs or not auto_recs:
                    return False
                if auto_recs[-1].get("phase") != "HOLD":
                    return False
                now_s = int(match_recs[-1]["schedule_time_us"]) * 1e-6
                hold_recs = [
                    r for r in auto_recs if r.get("phase") == "HOLD"
                ]
                if len(hold_recs) < 10:
                    return False
                shots = int(match_recs[-1]["shots_count"])
                if shots == 0:
                    return now_s >= 12.0
                last_shot_s = max(
                    int(m["schedule_time_us"]) * 1e-6
                    for m in match_recs
                    if int(m["shots_count"]) == shots
                )
                first_at_max_s = min(
                    int(m["schedule_time_us"]) * 1e-6
                    for m in match_recs
                    if int(m["shots_count"]) == shots
                )
                return (
                    int(match_recs[-1]["blue_points_count"]) >= 8
                    or now_s - first_at_max_s >= 2.5
                    or now_s - last_shot_s >= 2.5
                )

            run = self._run_mujoco_session(
                cfg_dir,
                mode_schedule="disabled:0.5,auto:20,disabled:0.5",
                stop_predicate=stop_when_scored,
                latest_schedule_s=19.0,
            )

            phases = [r["phase"] for r in run["auto_state"]]
            self.assertIn("IDLE", phases)
            self.assertIn("DRIVE", phases)
            self.assertIn("FEED", phases)
            self.assertIn("HOLD", phases)
            self.assertNotIn("ABORTED", phases)
            self.assertFalse(
                any(
                    r.get("alert_warning_start_pose_mismatch") == "true"
                    for r in run["auto_status"]
                )
            )

            # Verify finite chassis dynamics, slow-zone compliance, and arrival.
            self.assertTrue(run["chassis"])
            self.assertTrue(run["pose"])
            slow_zone_speeds = []
            for ch in run["chassis"]:
                for key in ("x_m", "y_m", "yaw_rad", "vx_mps", "vy_mps"):
                    self.assertTrue(math.isfinite(ch[key]), ch)
                if SLOW_ZONE_X_MIN_M <= ch["x_m"] <= SLOW_ZONE_X_MAX_M:
                    slow_zone_speeds.append(
                        math.hypot(ch["vx_mps"], ch["vy_mps"])
                    )
            self.assertTrue(slow_zone_speeds, "chassis never crossed slow zone")
            max_slow_speed = max(slow_zone_speeds)
            self.assertLessEqual(
                max_slow_speed,
                SLOW_ZONE_MEASURED_CAP_MPS,
                f"slow zone speed {max_slow_speed:.2f} m/s exceeded cap",
            )

            final_ch = run["chassis"][-1]
            ch_pos_err = math.hypot(
                final_ch["x_m"] - BLUE_SCORE_X_M,
                final_ch["y_m"] - BLUE_SCORE_Y_M,
            )
            ch_yaw_err = angle_diff_rad(final_ch["yaw_rad"], BLUE_SCORE_YAW_RAD)
            self.assertLess(ch_pos_err, POSE_TOLERANCE_M, final_ch)
            self.assertLess(ch_yaw_err, YAW_TOLERANCE_RAD, final_ch)

            final_pose = run["pose"][-1]["pose"]
            odom_pos_err = math.hypot(
                final_pose["x_m"] - BLUE_SCORE_X_M,
                final_pose["y_m"] - BLUE_SCORE_Y_M,
            )
            odom_yaw_err = angle_diff_rad(
                final_pose["yaw_rad"], BLUE_SCORE_YAW_RAD
            )
            self.assertLess(odom_pos_err, POSE_TOLERANCE_M, final_pose)
            self.assertLess(odom_yaw_err, YAW_TOLERANCE_RAD, final_pose)

            # Verify flywheel spinup, feeder actuation, and post-stop neutral.
            max_fw = max(s["flywheel_rps"] for s in run["shooter_state"])
            max_fd = max(s["feeder_rps"] for s in run["shooter_state"])
            self.assertGreaterEqual(max_fw, MIN_FLYWHEEL_RPS)
            self.assertGreaterEqual(max_fd, MIN_FEEDER_RPS)

            tail_reqs = run["shooter_requests"][-5:]
            self.assertTrue(tail_reqs)
            for req in tail_reqs:
                for motor in req["hardware"]["motors"]:
                    self.assertEqual(motor["mode"], "neutral", motor)

            # Verify real MuJoCo game-piece physics + beam breaks.
            last_match = run["match"][-1]
            shots = int(last_match["shots_count"])
            points = int(last_match["blue_points_count"])
            self.assertGreaterEqual(shots, MIN_SHOTS_LAUNCHED, last_match)
            self.assertGreaterEqual(points, MIN_BLUE_POINTS, last_match)

            beam_readings = {}
            for rec in run["hw_state"]:
                for dio in rec["hardware"]["digital_inputs"]:
                    beam_readings.setdefault(dio["name"], set()).add(
                        dio["value"]
                    )
            self.assertEqual(
                beam_readings.get("beam_break"), {False, True}, beam_readings
            )

            print(
                f"[SCENARIO_1_METRICS] chassis_err_m={ch_pos_err:.4f} "
                f"chassis_yaw_err_rad={ch_yaw_err:.4f} "
                f"odom_err_m={odom_pos_err:.4f} "
                f"slow_zone_max_mps={max_slow_speed:.3f} "
                f"shots={shots} blue_points={points} "
                f"max_flywheel_rps={max_fw:.2f}",
                file=sys.stderr,
            )

    # REQ-DEV-13, REQ-DEV-14, REQ-DEV-37, REQ-DEV-46
    def test_scenario_2_choreo_import_rename_follow_drive_to_and_race(self):
        with tempfile.TemporaryDirectory(
            dir=os.environ.get("TEST_TMPDIR")
        ) as ws_tmp:
            ws_root, cfg_dir = copy_robot_workspace(
                self.config_sim, self.auto_actions, ws_tmp
            )

            with AutoBuilderClient(self.auto_builder, ws_root) as client:
                # Import a Choreo trajectory covering the second leg, save, and
                # rename it via Auto Builder APIs.
                # Choreo writes the Blue-corner frame; the import turns it.
                choreo_json = make_choreo_segment_json(
                    "choreo_leg_two",
                    x0_m=2.4,
                    y0_m=5.3,
                    x1_m=2.15,
                    y1_m=5.3,
                    yaw_rad=BLUE_SCORE_YAW_RAD + math.pi,
                    duration_s=0.8,
                )
                status, imported = client.request_json(
                    "POST",
                    "/api/path/import-choreo",
                    {"choreo_json": choreo_json, "name": "choreo_temp"},
                )
                self.assertEqual(status, 200, imported)
                self.assertTrue(imported["ok"], imported)
                imported_spec = imported["spec"]
                self.assertGreaterEqual(len(imported_spec["waypoints"]), 2)

                status, saved = client.request_json(
                    "POST",
                    "/api/path/save",
                    {
                        "file_path": "trajectories/choreo_temp.path.json",
                        "spec": imported_spec,
                    },
                )
                self.assertEqual(status, 200, saved)
                self.assertTrue(saved["ok"], saved)

                status, renamed = client.request_json(
                    "POST",
                    "/api/path/rename",
                    {
                        "from_file_path": "trajectories/choreo_temp.path.json",
                        "to_file_path": "trajectories/choreo_renamed.path.json",
                        "name": "choreo_renamed",
                    },
                )
                self.assertEqual(status, 200, renamed)
                self.assertTrue(renamed["ok"], renamed)
                self.assertFalse(
                    (cfg_dir / "trajectories/choreo_temp.path.json").exists()
                )
                self.assertTrue(
                    (cfg_dir / "trajectories/choreo_renamed.path.json").is_file()
                )

                # Save routine exercising follow (.traj) + mpcc (renamed
                # imported Choreo path) + drive_to (named pose) + race + stop.
                routine_req = {
                    "name": "baseline_score",
                    "op": "upsert",
                    "start_pose": {
                        "x_m": BLUE_START_X_M,
                        "y_m": BLUE_START_Y_M,
                        "yaw_rad": BLUE_START_YAW_RAD,
                    },
                    "steps": [
                        "follow choreo_approach",
                        "mpcc choreo_renamed",
                        "drive_to score_pose",
                        "race wait 0.4 & do intake_on timeout 2.0",
                        "stop intake",
                    ],
                }
                status, save_rt = client.request_json(
                    "POST", "/api/routine/save", routine_req
                )
                self.assertEqual(status, 200, save_rt)
                self.assertTrue(save_rt["ok"], save_rt)

            def stop_on_hold(_match_recs, auto_recs):
                return (
                    sum(1 for r in auto_recs if r.get("phase") == "HOLD") >= 5
                )

            run = self._run_mujoco_session(
                cfg_dir,
                mode_schedule="disabled:0.5,auto:15,disabled:0.5",
                stop_predicate=stop_on_hold,
                latest_schedule_s=14.0,
            )

            phases = [r["phase"] for r in run["auto_state"]]
            self.assertIn("IDLE", phases)
            self.assertIn("DRIVE", phases)
            self.assertIn("HOLD", phases)
            self.assertNotIn("ABORTED", phases)

            final_ch = run["chassis"][-1]
            ch_pos_err = math.hypot(
                final_ch["x_m"] - BLUE_SCORE_X_M,
                final_ch["y_m"] - BLUE_SCORE_Y_M,
            )
            ch_yaw_err = angle_diff_rad(final_ch["yaw_rad"], BLUE_SCORE_YAW_RAD)
            self.assertLess(ch_pos_err, POSE_TOLERANCE_M, final_ch)
            self.assertLess(ch_yaw_err, YAW_TOLERANCE_RAD, final_ch)

            final_pose = run["pose"][-1]["pose"]
            odom_pos_err = math.hypot(
                final_pose["x_m"] - BLUE_SCORE_X_M,
                final_pose["y_m"] - BLUE_SCORE_Y_M,
            )
            self.assertLess(odom_pos_err, POSE_TOLERANCE_M, final_pose)

            # Intake ran during race, then wait 0.4 won and stopped intake.
            max_roller = max(s["roller_rps"] for s in run["shooter_state"])
            self.assertGreaterEqual(max_roller, MIN_ROLLER_RPS)
            for req in run["shooter_requests"][-5:]:
                for motor in req["hardware"]["motors"]:
                    self.assertEqual(motor["mode"], "neutral", motor)

            print(
                f"[SCENARIO_2_METRICS] chassis_err_m={ch_pos_err:.4f} "
                f"chassis_yaw_err_rad={ch_yaw_err:.4f} "
                f"odom_err_m={odom_pos_err:.4f} "
                f"max_roller_rps={max_roller:.2f}",
                file=sys.stderr,
            )

    # REQ-DEV-13, REQ-DEV-37, REQ-DEV-40, REQ-DEV-46
    def test_scenario_3_red_alliance_flip_parity_in_mujoco(self):
        red_start_x_m = -BLUE_START_X_M
        red_start_y_m = -BLUE_START_Y_M
        red_start_yaw_rad = wrap_angle_rad(BLUE_START_YAW_RAD + math.pi)

        red_goal_x_m = -BLUE_SCORE_X_M
        red_goal_y_m = -BLUE_SCORE_Y_M
        red_goal_yaw_rad = wrap_angle_rad(BLUE_SCORE_YAW_RAD + math.pi)

        with tempfile.TemporaryDirectory(
            dir=os.environ.get("TEST_TMPDIR")
        ) as ws_tmp:
            ws_root, cfg_dir = copy_robot_workspace(
                self.config_sim, self.auto_actions, ws_tmp
            )

            with AutoBuilderClient(self.auto_builder, ws_root) as client:
                blue_spec = {
                    "version": 2,
                    "name": "flip_parity_path",
                    "sample_spacing_m": 0.05,
                    "default_corridor_m": 0.25,
                    "default_max_speed_mps": 2.4,
                    "default_max_accel_mps2": 3.0,
                    "waypoints": [
                        {
                            "x_m": BLUE_START_X_M,
                            "y_m": BLUE_START_Y_M,
                            "yaw_rad": BLUE_START_YAW_RAD,
                            "stop": True,
                        },
                        {
                            "x_m": BLUE_SCORE_X_M,
                            "y_m": BLUE_SCORE_Y_M,
                            "yaw_rad": BLUE_SCORE_YAW_RAD,
                            "stop": True,
                            "stop_dwell_s": 0.2,
                        },
                    ],
                    "zones": [],
                    "obstacles": [],
                    "events": [],
                }
                status, saved = client.request_json(
                    "POST",
                    "/api/path/save",
                    {
                        "file_path": "trajectories/flip_parity_path.path.json",
                        "spec": blue_spec,
                    },
                )
                self.assertEqual(status, 200, saved)
                self.assertTrue(saved["ok"], saved)

                # Confirm Auto Builder Blue vs Red evaluation symmetry.
                status, blue_eval = client.request_json(
                    "POST",
                    "/api/evaluate",
                    {"spec": blue_spec, "alliance": "blue"},
                )
                self.assertEqual(status, 200, blue_eval)
                status, red_eval = client.request_json(
                    "POST",
                    "/api/evaluate",
                    {"spec": blue_spec, "alliance": "red"},
                )
                self.assertEqual(status, 200, red_eval)
                self.assertTrue(blue_eval["ok"] and red_eval["ok"])
                self.assertAlmostEqual(
                    blue_eval["samples"][-1]["x_m"]
                    + red_eval["samples"][-1]["x_m"],
                    0.0,
                    places=2,
                )
                self.assertAlmostEqual(
                    blue_eval["samples"][-1]["y_m"]
                    + red_eval["samples"][-1]["y_m"],
                    0.0,
                    places=2,
                )

                status, save_rt = client.request_json(
                    "POST",
                    "/api/routine/save",
                    {
                        "name": "baseline_score",
                        "op": "upsert",
                        "start_pose": {
                            "x_m": BLUE_START_X_M,
                            "y_m": BLUE_START_Y_M,
                            "yaw_rad": BLUE_START_YAW_RAD,
                        },
                        "steps": ["mpcc flip_parity_path"],
                    },
                )
                self.assertEqual(status, 200, save_rt)
                self.assertTrue(save_rt["ok"], save_rt)

            def stop_on_hold(_match_recs, auto_recs):
                return (
                    sum(1 for r in auto_recs if r.get("phase") == "HOLD") >= 5
                )

            run = self._run_mujoco_session(
                cfg_dir,
                mode_schedule="disabled:0.5,auto:12,disabled:0.5",
                extra_gateway_args=(
                    "--alliance",
                    "red",
                    "--start-pose",
                    f"{red_start_x_m:.6f},{red_start_y_m:.6f},{red_start_yaw_rad:.6f}",
                ),
                stop_predicate=stop_on_hold,
                latest_schedule_s=11.0,
            )

            phases = [r["phase"] for r in run["auto_state"]]
            self.assertIn("IDLE", phases)
            self.assertIn("DRIVE", phases)
            self.assertIn("HOLD", phases)
            self.assertNotIn("ABORTED", phases)
            self.assertFalse(
                any(
                    r.get("alert_warning_start_pose_mismatch") == "true"
                    for r in run["auto_status"]
                )
            )

            first_ch = run["chassis"][0]
            self.assertLess(
                math.hypot(
                    first_ch["x_m"] - red_start_x_m,
                    first_ch["y_m"] - red_start_y_m,
                ),
                0.15,
                first_ch,
            )

            final_ch = run["chassis"][-1]
            ch_pos_err = math.hypot(
                final_ch["x_m"] - red_goal_x_m,
                final_ch["y_m"] - red_goal_y_m,
            )
            ch_yaw_err = angle_diff_rad(final_ch["yaw_rad"], red_goal_yaw_rad)
            self.assertLess(ch_pos_err, POSE_TOLERANCE_M, final_ch)
            self.assertLess(ch_yaw_err, YAW_TOLERANCE_RAD, final_ch)

            final_pose = run["pose"][-1]["pose"]
            odom_pos_err = math.hypot(
                final_pose["x_m"] - red_goal_x_m,
                final_pose["y_m"] - red_goal_y_m,
            )
            odom_yaw_err = angle_diff_rad(
                final_pose["yaw_rad"], red_goal_yaw_rad
            )
            self.assertLess(odom_pos_err, POSE_TOLERANCE_M, final_pose)
            self.assertLess(odom_yaw_err, YAW_TOLERANCE_RAD, final_pose)

            print(
                f"[SCENARIO_3_METRICS] red_chassis_err_m={ch_pos_err:.4f} "
                f"red_chassis_yaw_err_rad={ch_yaw_err:.4f} "
                f"red_odom_err_m={odom_pos_err:.4f} "
                f"final_xy=({final_ch['x_m']:.3f},{final_ch['y_m']:.3f})",
                file=sys.stderr,
            )


if __name__ == "__main__":
    unittest.main()
