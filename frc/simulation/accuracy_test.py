"""Hermetic unit tests for frc/simulation/accuracy.py (REQ-DEV-05)."""

from contextlib import redirect_stdout
import io
import json
import math
import os
from pathlib import Path
import tempfile
import tomllib
import unittest
from unittest.mock import patch

from frc.simulation.accuracy import (
    BACKENDS,
    RUNS,
    AccuracyConfig,
    CameraTiming,
    Metrics,
    assert_accuracy_gate,
    camera_health_issues,
    camera_timing,
    interpolate_truth,
    overlay_config,
    replay_config,
    scenario_config,
    score,
    score_cameras,
    summary_markdown,
)

TEST_CAMERAS = (
    "front_left_camera",
    "front_right_camera",
    "rear_left_camera",
    "rear_right_camera",
)

TEST_CONFIG = AccuracyConfig(
    config_rel="configuration/robot_physics_sim.toml",
    cameras=TEST_CAMERAS,
    mount_error_preset={name: {} for name in TEST_CAMERAS},
)


def row(topic, message, event_ms=0, kind="MESSAGE"):
    return {
        "topic": topic,
        "kind": kind,
        "event_ms": event_ms,
        "decoded": json.dumps(message),
    }


def drivetrain(enabled, event_ms):
    return row("/drivetrain/state", {"enabled": enabled}, event_ms, "SEND")


def estimate(timestamp, x, yaw, valid=True):
    return {
        "sample_time_ns": timestamp,
        "pose": {"x_m": x, "y_m": 0, "yaw_rad": yaw},
        "valid": valid,
        "observation_accepted_count": 7,
        "observation_rejected_count": 2,
    }


# REQ-DEV-05
class ScoringTest(unittest.TestCase):

    def test_interpolation_wraps_heading_and_never_extrapolates(self):
        times = [10, 30]
        poses = [(0, 0, math.radians(179)), (2, 4, math.radians(-179))]
        x, y, yaw = interpolate_truth(times, poses, 20)
        self.assertEqual((x, y), (1, 2))
        self.assertAlmostEqual(abs(yaw), math.pi)
        self.assertEqual(interpolate_truth(times, poses, 10), poses[0])
        self.assertIsNone(interpolate_truth(times, poses, 9))
        self.assertIsNone(interpolate_truth(times, poses, 31))

    def test_filters_disabled_stale_invalid_and_unbracketed_samples(self):
        records = [
            row("/sim/state", estimate(10, 0, math.radians(179))),
            row("/sim/state", estimate(30, 2, math.radians(179))),
            drivetrain(False, 0),
            drivetrain(True, 10),
            row("/pose_estimator/state", estimate(11, 99, 0), 5, "SEND"),
            row("/pose_estimator/state", estimate(12, 99, 0, False), 12, "SEND"),
            row(
                "/pose_estimator/state",
                estimate(20, 1.3, math.radians(-179)),
                20,
                "SEND",
            ),
            # A second publication of this odometry sample replaces the first.
            row(
                "/pose_estimator/state",
                estimate(20, 1.5, math.radians(-179)),
                21,
                "SEND",
            ),
            row("/pose_estimator/state", estimate(21, 99, 0), 110, "SEND"),
            row("/pose_estimator/state", estimate(31, 99, 0), 25, "SEND"),
        ]
        result = score(records)
        self.assertEqual(result.samples, 1)
        self.assertAlmostEqual(result.position_rms_m, 0.5)
        self.assertAlmostEqual(result.position_max_m, 0.5)
        self.assertAlmostEqual(result.heading_rms_deg, 2)
        self.assertAlmostEqual(result.heading_max_deg, 2)
        self.assertAlmostEqual(result.final_position_m, 0.5)
        self.assertAlmostEqual(result.final_heading_deg, 2)
        self.assertEqual((result.accepted, result.rejected), (7, 2))

    def test_camera_normalized_errors_use_sample_time_and_absolute_p95(self):
        def observation(timestamp, x, y, yaw, valid=True, std=0.5):
            return {
                "sample_time_ns": timestamp,
                "pose": {"x_m": x, "y_m": y, "yaw_rad": yaw},
                "x_std_m": std,
                "y_std_m": 0.25,
                "yaw_std_rad": 0.1,
                "valid": valid,
            }

        topic = "/front_left_camera/state"
        records = [
            row("/sim/state", estimate(10, 0, math.radians(179))),
            row("/sim/state", estimate(30, 2, math.radians(-179))),
            drivetrain(False, 0),
            drivetrain(True, 10),
            row(topic, observation(11, 99, 0, 0), 5, "SEND"),
            row(topic, observation(12, 99, 0, 0, False), 12, "SEND"),
            row(topic, observation(20, 99, 0, 0), 20, "SEND"),
            # Duplicate timestamp takes the last SEND, not the first.
            row(topic, observation(20, 0.5, 0.5, math.pi + 0.2), 21, "SEND"),
            row(
                topic,
                observation(30, 3, -0.25, math.radians(-179) - 0.4),
                30,
                "SEND",
            ),
            row(topic, observation(21, 99, 0, 0), 110, "SEND"),
            row(topic, observation(31, 99, 0, 0), 25, "SEND"),
        ]
        result = score_cameras(records, TEST_CAMERAS)["front_left_camera"]
        self.assertEqual(result.samples, 2)
        for actual, expected in zip(
            result.normalized_rms,
            (math.sqrt(2.5), math.sqrt(2.5), math.sqrt(10)),
        ):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(result.normalized_abs_p95, (1.95, 1.95, 3.9)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(result.yaw_rms_deg, math.degrees(math.sqrt(0.1)))
        self.assertAlmostEqual(result.consistent_yaw_floor_rad, math.sqrt(0.1))

        records.append(
            row(topic, observation(25, 1.5, 0, math.pi, std=0), 25, "SEND")
        )
        with self.assertRaises(ValueError):
            score_cameras(records, TEST_CAMERAS)

    def test_camera_timing_uses_latest_send_and_reports_real_drop_counts(self):
        def status(period, dropped, captured):
            return {
                "frame_period_us": period,
                "frames_dropped_count": dropped,
                "frames_captured_count": captured,
                "frames_processed_count": captured,
            }

        records = [
            row(f"/{camera}/status", status(16667, 2, 61), 100, "SEND")
            for camera in TEST_CAMERAS
        ]
        records.append(
            row("/front_left_camera/status", status(20000, 0, 50), 90, "SEND")
        )
        records.append(
            row("/front_left_camera/status", status(99999, 99, 1), 110)
        )
        timing = camera_timing(records, TEST_CAMERAS)
        for camera in TEST_CAMERAS:
            self.assertEqual(timing[camera].frame_period_us, 16667)
            self.assertEqual(timing[camera].dropped, 2)
            self.assertEqual(timing[camera].captured, 61)
            self.assertEqual(timing[camera].processed, 61)
        with self.assertRaises(ValueError):
            camera_timing([], TEST_CAMERAS)

    def test_camera_health_is_per_camera_and_independent_of_fusion_error(self):
        healthy = {
            camera: CameraTiming(25_000, 110, 200, 190)
            for camera in TEST_CAMERAS
        }
        self.assertEqual(camera_health_issues(healthy, TEST_CAMERAS), [])
        for timing in (
            CameraTiming(25_001, 110, 200, 190),
            CameraTiming(25_000, 111, 200, 190),
            CameraTiming(25_000, 110, 200, 189),
            CameraTiming(0, 0, 0, 0),
            CameraTiming(58_710, 353, 141, 141),
        ):
            with self.subTest(timing=timing):
                timings = dict(healthy, rear_right_camera=timing)
                issues = camera_health_issues(timings, TEST_CAMERAS)
                self.assertEqual(len(issues), 1)

    def test_health_condition_reports_inversion_and_capable_host_fails(self):
        # A worse fused RMS from any backend must fail on healthy inputs, but
        # is not evidence of a fusion regression when the capture prerequisite
        # is unmet. Only factor_graph's fused replay is worse.
        def make_metrics(run, backend):
            rms = (
                0.10
                if run == "odometry-only"
                else 0.11 if (run, backend) == ("fused", "factor_graph") else 0.09
            )
            return Metrics(10, rms, 0.12, 1, 2, 0.1, 1, 1, 0)

        results = {
            "metrics": {
                (run, backend): make_metrics(run, backend)
                for run in RUNS
                for backend in BACKENDS
            }
        }
        timings = {
            camera: CameraTiming(16_667, 0, 500, 500) for camera in TEST_CAMERAS
        }
        results["timing"] = {
            name: timings
            for name in (
                "fused-live",
                "fused-lag-uncorrected",
                "fused-lag-corrected",
            )
        }

        class _GateHarness(unittest.TestCase):
            def test_gate(self):
                assert_accuracy_gate(
                    self,
                    TEST_CONFIG,
                    run_scenario_fn=lambda *_args, **_kwargs: (
                        current_results[0],
                        None,
                    ),
                )

        current_results = [results]

        def run_case():
            scenario = _GateHarness("test_gate")
            outcome = unittest.TestResult()
            scenario.run(outcome)
            return outcome

        with patch.dict(
            os.environ, TALOS_ACCURACY_REQUIRE_CAMERA_HEALTH="0"
        ), redirect_stdout(io.StringIO()):
            healthy_outcome = run_case()
            self.assertFalse(healthy_outcome.wasSuccessful())
            self.assertEqual(len(healthy_outcome.failures), 1)
            self.assertEqual(healthy_outcome.errors, [])
            self.assertEqual(healthy_outcome.skipped, [])

            timings["rear_right_camera"] = CameraTiming(58_710, 353, 141, 141)
            unhealthy_outcome = run_case()
            self.assertTrue(
                unhealthy_outcome.wasSuccessful(),
                unhealthy_outcome.failures + unhealthy_outcome.errors,
            )
            self.assertEqual(len(unhealthy_outcome.skipped), len(BACKENDS))
            for _, reason in unhealthy_outcome.skipped:
                self.assertIn("NOT EVALUATED", reason)
                self.assertIn("rear_right_camera", reason)

            # Unconditional absolute RMS limits still fail when camera health
            # is unmet.
            bad_rms = dict(results["metrics"])
            bad_rms[("fused", "kalman")] = Metrics(
                10, 0.20, 0.25, 1, 2, 0.1, 1, 1, 0
            )
            current_results[0] = dict(results, metrics=bad_rms)
            unconditional_outcome = run_case()
            self.assertFalse(unconditional_outcome.wasSuccessful())
            self.assertEqual(len(unconditional_outcome.failures), 1)
            self.assertEqual(unconditional_outcome.errors, [])

            current_results[0] = results
            with patch.dict(
                os.environ, TALOS_ACCURACY_REQUIRE_CAMERA_HEALTH="1"
            ):
                required_outcome = run_case()
                self.assertFalse(required_outcome.wasSuccessful())
                self.assertEqual(len(required_outcome.failures), 1)
                self.assertEqual(required_outcome.errors, [])
                self.assertEqual(required_outcome.skipped, [])

    def test_missing_data_is_a_tool_failure(self):
        with self.assertRaises(ValueError):
            score([])
        with self.assertRaises(ValueError):
            summary_markdown([])

    def test_overlay_drops_the_studio_meshes_with_the_physics_plant(self):
        with tempfile.TemporaryDirectory() as tmp:
            physics = Path(tmp) / "robot_physics_sim.toml"
            physics.write_text(
                'include = "robot.toml"\n'
                "[studio]\n"
                'field_glb = "field.glb"\n'
                'robot_glb = "robot.glb"\n',
                encoding="utf-8",
            )
            overlay = tomllib.loads(overlay_config(physics, {}))
        self.assertNotIn("studio", overlay)

    def test_single_vision_node_scoring_timing_and_overlays(self):
        cams = ("front_left", "rear_right")
        records = [
            row("/sim/state", estimate(10, 1.0, 0.0)),
            row("/sim/state", estimate(30, 3.0, 0.0)),
            drivetrain(True, 10),
            row(
                "/vision/state/front_left",
                {
                    "sample_time_ns": 20,
                    "pose": {"x_m": 2.1, "y_m": 0.0, "yaw_rad": 0.0},
                    "x_std_m": 0.1,
                    "y_std_m": 0.1,
                    "yaw_std_rad": 0.05,
                    "valid": True,
                },
                20,
                "SEND",
            ),
            row(
                "/vision/status",
                {
                    "frame_period_us": 20_000,
                    "frames_dropped_count": 0,
                    "frames_captured_count": 100,
                    "frames_processed_count": 100,
                },
                25,
                "SEND",
            ),
        ]
        scored = score_cameras(records, cams, vision_node="vision")
        self.assertIn("front_left", scored)
        self.assertAlmostEqual(scored["front_left"].normalized_rms[0], 1.0)
        timings = camera_timing(records, cams, vision_node="vision")
        self.assertEqual(timings["front_left"], CameraTiming(20_000, 0, 100, 100))
        self.assertEqual(timings["rear_right"], CameraTiming(20_000, 0, 100, 100))

        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp) / "robot_physics_sim.toml"
            base.write_text('include = "robot.toml"\n', encoding="utf-8")
            rep = tomllib.loads(
                replay_config(base, "ekf", cams, vision_node="vision")
            )
            self.assertEqual(
                rep["subsystems"]["pose_estimator"]["remap"],
                {
                    "/vision/state/front_left": "/vision/state/front_left/none",
                    "/vision/state/rear_right": "/vision/state/rear_right/none",
                },
            )
            scen = tomllib.loads(
                scenario_config(
                    base,
                    {"front_left": {"sim_mount_error_x_m": 0.01}},
                    min_yaw_std_rad=0.04,
                    timestamp_lag_us=40_000,
                    latency_offset_us=40_000,
                    vision_node="vision",
                )
            )
            vis = scen["subsystems"]["vision"]
            self.assertAlmostEqual(vis["min_yaw_std_rad"], 0.04)
            self.assertEqual(vis["cameras"]["front_left"]["sim_mount_error_x_m"], 0.01)
            self.assertEqual(vis["cameras"]["front_left"]["sim_timestamp_lag_us"], 40_000)
            self.assertEqual(vis["cameras"]["front_left"]["latency_offset_us"], 40_000)


if __name__ == "__main__":
    unittest.main()
