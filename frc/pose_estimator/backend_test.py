"""Factor-graph backend unit tests and pose_estimator binary/replay tests.

Covers GTSAM-specific rate scaling, nanosecond sample-time survival,
exception containment, --describe probing, and bit-identical --replay-inputs
determinism. Observer node matrix cases live in node_test.py.
"""

# matrix: n/a 1, 3, 9 (factor-graph backend and binary/replay tests; observer matrix cases are in node_test.py)

import json
import math
import os
import subprocess
import tempfile
import unittest

from drivetrain import topics as drivetrain_topics
from frc.pose_estimator.pose_estimator_test_support import (
    BACKENDS,
    CONFIG,
    DRIVETRAIN_DT,
    DT,
    EstimatorTestCase,
    RaisingSmoother,
    estimator,
    robot_toml,
)
from pose_estimator import topics
from python.runfiles import runfiles


class FactorGraphBackendTest(EstimatorTestCase):
    # REQ-CONTRACT-26
    def test_factor_graph_survives_sample_time_steps_of_a_nanosecond(self):
        """A state's sample time is its oldest reading, so when the
        most-lagging device changes, the sample time can advance by a
        microsecond or a nanosecond while the wheels moved a refresh's
        worth. Here every other 5 ms state does so. Each step's odometry
        sigma is floored at the drivetrain's period, so the smoother never
        fails (/pose_estimator/status failure counters stay 0 and alert
        stays false) and a 1 ns step fuses as a 1 us one does: the same
        observations correct the pose alike."""
        fused = {}
        for step_ns in (1000, 1):
            chassis = self.start("factor_graph")
            sample_ns = self.estimate().sample_time_ns
            states = 0
            for tick in range(204):
                chassis.advance(1.0, 0.0, 0.0, 0.9, dt=DRIVETRAIN_DT)
                states += 1
                sample_ns = (sample_ns + step_ns if states % 2
                             else self.sim.now_ns)
                chassis.publish(sample_time_ns=sample_ns)
                self.sim.step(DRIVETRAIN_DT)
                if tick % 20 == 19 and tick < 200:
                    self.observe(x=chassis.x, y=0.0, yaw=0.0,
                                 time_ns=sample_ns,
                                 std=(0.05, 0.05, 0.05))
            self.assertEqual(self.counts(), (10, 0))
            self.assertEqual(self.node.odometry_rejected_count, 0)
            status = self.status()
            self.assertIsNotNone(status)
            self.assertEqual(status.factor_graph_odometry_failure_count, 0)
            self.assertEqual(status.factor_graph_observation_failure_count, 0)
            self.assertFalse(status.alert_warning_factor_graph_failure)
            fused[step_ns] = self.pose()[0] - chassis.x
        self.assertAlmostEqual(fused[1], fused[1000], delta=0.001,
                               msg=f"error from truth by step: {fused}")

    # REQ-CONTRACT-26
    def test_factor_graph_fusion_does_not_depend_on_the_drivetrain_rate(self):
        """odometry_std_* is the odometry's uncertainty over one update
        period, whatever the drivetrain's rate: the same motion (wheels
        reporting 90% of the travel) and the same observations of the true
        pose, with states every 20 ms or every 5 ms, fuse to the same pose.
        One configured sigma per 5 ms factor instead would double the
        odometry's sigma per period and pull the estimate further toward
        the cameras."""
        fused = {}
        for dt in (DT, DRIVETRAIN_DT):
            chassis = self.start("factor_graph")
            for _ in range(10):
                chassis.drive(1.0, 0.0, 0.0, 0.1, slip=0.9, dt=dt)
                self.observe(x=chassis.x, y=0.0, yaw=0.0,
                             std=(0.05, 0.05, 0.05))
            chassis.drive(1.0, 0.0, 0.0, DT, slip=0.9, dt=dt)
            self.assertEqual(self.counts(), (10, 0))
            fused[dt] = self.pose()[0] - chassis.x
        self.assertAlmostEqual(fused[DRIVETRAIN_DT], fused[DT], delta=0.001,
                               msg=f"error from truth by state period: "
                                   f"{fused}")

    def test_a_raising_factor_graph_update_is_contained(self):
        """GTSAM raising inside update() costs that observation (rejected)
        and none of the odometry, never the node; /pose_estimator/status
        counts each failure kind and raises alert_warning_factor_graph_failure
        only on ticks where recovery ran (cleared on clean ticks); stale input
        still invalidates the estimate afterwards. Kalman has no such path."""
        chassis = self.start("factor_graph")
        chassis.drive(1.0, 0.0, 0.0, 0.2)
        status = self.status()
        self.assertIsNotNone(status)
        self.assertEqual(status.factor_graph_odometry_failure_count, 0)
        self.assertEqual(status.factor_graph_observation_failure_count, 0)
        self.assertFalse(status.alert_warning_factor_graph_failure)
        backend = self.node.backend
        before = self.pose()
        # No new drivetrain sample: this tick's only update is the observation.
        backend.smoother = RaisingSmoother()
        self.observe(x=chassis.x + 0.3)
        self.sim.step(DT)
        self.assertEqual(self.counts(), (0, 1))
        self.assertTrue(self.estimate().valid)
        self.assertPoseHeld(before)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 0)
        self.assertEqual(status.factor_graph_observation_failure_count, 1)
        self.assertTrue(status.alert_warning_factor_graph_failure)
        # Clean tick clears the alert (not latched).
        chassis.hold(DT)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 0)
        self.assertEqual(status.factor_graph_observation_failure_count, 1)
        self.assertFalse(status.alert_warning_factor_graph_failure)
        # The odometry step whose update raised is kept, on a new smoother.
        backend.smoother = RaisingSmoother()
        chassis.drive(1.0, 0.0, 0.0, DT)
        self.assertTrue(self.estimate().valid)
        self.assertAlmostEqual(self.pose()[0], chassis.x, places=4)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 1)
        self.assertEqual(status.factor_graph_observation_failure_count, 1)
        self.assertTrue(status.alert_warning_factor_graph_failure)
        chassis.drive(1.0, 0.0, 0.0, 0.2)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 1)
        self.assertEqual(status.factor_graph_observation_failure_count, 1)
        self.assertFalse(status.alert_warning_factor_graph_failure)
        # An observation taken before that restart is fused at a live key.
        self.observe(age_s=0.25, x=chassis.x - 0.25 + 0.3)
        chassis.drive(1.0, 0.0, 0.0, DT)
        self.assertEqual(self.counts(), (1, 1))
        self.assertGreater(self.pose()[0], chassis.x + 0.2)
        held = self.pose()
        for _ in range(10):  # the drivetrain falls silent
            chassis.advance(1.0, 0.0, 0.0)
            self.sim.step(DT)
        self.assertFalse(self.estimate().valid)
        self.assertPoseHeld(held)

    # REQ-CONTRACT-26
    def test_factor_graph_restart_handles_non_finite_guess_and_reset_pose(self):
        """A non-finite odometry guess, corrupted estimate, or non-finite
        reset() pose never escapes FactorGraphBackend._restart(); the smoother
        falls back cleanly to the last finite estimate (or origin), counts the
        failure, and resumes normal estimation on the next valid tick."""
        class _NanTwistKinematics:
            def toTwist2d(self, *_):
                return estimator.Twist2d(math.nan, 0.0, 0.0)

        chassis = self.start("factor_graph")
        chassis.drive(1.0, 0.0, 0.0, 0.2)
        backend = self.node.backend
        before = self.pose()

        # 1. Non-finite twist/guess in add_odometry() falls back to last finite estimate.
        orig_kinematics = backend.kinematics
        backend.kinematics = _NanTwistKinematics()
        chassis.drive(1.0, 0.0, 0.0, DT)
        backend.kinematics = orig_kinematics
        self.assertTrue(self.estimate().valid)
        self.assertPoseHeld(before)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 1)
        self.assertTrue(status.alert_warning_factor_graph_failure)
        # Next valid ticks work normally and clear the alert.
        chassis.drive(1.0, 0.0, 0.0, 0.1)
        self.assertAlmostEqual(self.pose()[0], before[0] + 0.1, places=3)
        self.assertFalse(self.status().alert_warning_factor_graph_failure)

        # 2. Both guess and estimate non-finite fall back to origin Pose2d().
        backend.estimate = estimator.Pose2d(math.nan, 0.0, estimator.Rotation2d())
        chassis.drive(1.0, 0.0, 0.0, DT)
        self.assertTrue(self.estimate().valid)
        self.assertPoseHeld((0.0, 0.0, 0.0))
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 2)
        self.assertTrue(status.alert_warning_factor_graph_failure)
        chassis.drive(1.0, 0.0, 0.0, 0.1)
        self.assertAlmostEqual(self.pose()[0], 0.1, places=3)
        self.assertFalse(self.status().alert_warning_factor_graph_failure)

        # 3. Non-finite reset() pose is contained and leaves the last good pose intact.
        before_reset = self.pose()
        backend.reset(backend.yaw, backend.positions,
                      estimator.Pose2d(math.inf, 0.0, estimator.Rotation2d()))
        chassis.hold(DT)
        self.assertPoseHeld(before_reset)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count, 3)
        self.assertTrue(status.alert_warning_factor_graph_failure)

    # REQ-CONTRACT-26
    def test_factor_graph_survives_raising_restart_and_recovers(self):
        """Even when GTSAM raises inside _restart() itself (during add_odometry,
        add_observation, or reset), no exception escapes, failure counters
        increment, and the backend recovers cleanly on the next valid tick."""
        class _FailingRestartGtsam:
            def __init__(self, real_gtsam):
                self.ISAM2Params = real_gtsam.ISAM2Params
                self.NonlinearFactorGraph = real_gtsam.NonlinearFactorGraph
                self.Values = real_gtsam.Values
                self.FixedLagSmootherKeyTimestampMap = (
                    real_gtsam.FixedLagSmootherKeyTimestampMap)
                self.PriorFactorPose2 = real_gtsam.PriorFactorPose2
                self.BetweenFactorPose2 = real_gtsam.BetweenFactorPose2
                self.Pose2 = real_gtsam.Pose2
                self.noiseModel = real_gtsam.noiseModel

            def IncrementalFixedLagSmoother(self, *_):
                return RaisingSmoother()

        chassis = self.start("factor_graph")
        chassis.drive(1.0, 0.0, 0.0, 0.2)
        backend = self.node.backend
        before = self.pose()
        orig_gtsam = backend.gtsam

        # Both _update() and _restart() raise on odometry.
        backend.smoother = RaisingSmoother()
        backend.gtsam = _FailingRestartGtsam(orig_gtsam)
        chassis.drive(1.0, 0.0, 0.0, DT)
        self.assertTrue(self.estimate().valid)
        self.assertPoseHeld(before)
        status = self.status()
        self.assertGreaterEqual(status.factor_graph_odometry_failure_count, 2)
        self.assertTrue(status.alert_warning_factor_graph_failure)

        # Observation while smoother is down counts observation failure cleanly.
        self.observe(x=chassis.x + 0.3)
        self.sim.step(DT)
        self.assertEqual(self.counts(), (0, 1))
        self.assertPoseHeld(before)
        status = self.status()
        self.assertEqual(status.factor_graph_observation_failure_count, 1)
        self.assertTrue(status.alert_warning_factor_graph_failure)

        # reset() while smoother creation raises is also contained.
        odom_before_reset = status.factor_graph_odometry_failure_count
        backend.reset(backend.yaw, backend.positions,
                      estimator.Pose2d(1.0, 1.0, estimator.Rotation2d()))
        self.sim.step(DT)
        self.assertPoseHeld(before)
        status = self.status()
        self.assertEqual(status.factor_graph_odometry_failure_count,
                         odom_before_reset + 1)
        self.assertTrue(status.alert_warning_factor_graph_failure)

        # Restoring GTSAM lets the next valid tick rebuild and fuse normally.
        backend.gtsam = orig_gtsam
        chassis.drive(1.0, 0.0, 0.0, DT)
        self.assertTrue(self.estimate().valid)
        self.assertAlmostEqual(self.pose()[0], before[0] + DT, places=4)
        self.assertFalse(self.status().alert_warning_factor_graph_failure)
        chassis.drive(1.0, 0.0, 0.0, 0.1)
        self.observe(x=self.pose()[0] + 0.3)
        chassis.hold(DT)
        self.assertEqual(self.counts(), (1, 1))
        self.assertGreater(self.pose()[0], before[0] + DT + 0.2)


class BinaryTest(unittest.TestCase):
    def start_binary(self, *argv, **extra_env):
        resolver = runfiles.Create()
        binary = resolver.Rlocation(os.environ["POSE_ESTIMATOR_BINARY"])
        env = dict(os.environ, **resolver.EnvVars(), **extra_env)
        env.pop("PYTHONPATH", None)
        with tempfile.TemporaryDirectory() as cwd:
            return subprocess.run([binary, *argv], cwd=cwd, env=env,
                                  capture_output=True, text=True, timeout=120)

    def run_binary(self, *argv):
        proc = self.start_binary(*argv)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        return proc.stdout

    def test_describe_validates_the_config_without_loading_a_backend(self):
        """The launcher's --describe probe must answer within its deadline
        under load: wpimath and gtsam are most of a cold describe, so the
        probe declares the endpoints without importing either, and still
        refuses a configuration the backend would refuse."""
        proc = self.start_binary("--describe", "--config", CONFIG,
                                 PYTHONPROFILEIMPORTTIME="1")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        imported = {line.rsplit("|", 1)[-1].strip().split(".")[0]
                    for line in proc.stderr.splitlines()
                    if line.startswith("import time:")}
        self.assertIn("talos", imported)  # import profiling took effect
        self.assertNotIn("wpimath", imported)
        self.assertNotIn("gtsam", imported)

        with tempfile.TemporaryDirectory() as tmp:
            config = os.path.join(tmp, "robot.toml")
            with open(config, "w", encoding="utf-8") as f:
                f.write(robot_toml("factor_graph",
                                   extra="factor_graph.prior_std_x_m = 0.0"))
            proc = self.start_binary("--describe", "--config", config)
        self.assertNotEqual(proc.returncode, 0, proc.stdout)
        self.assertIn("prior_std_x_m", proc.stderr)

        with tempfile.TemporaryDirectory() as tmp:
            config = os.path.join(tmp, "robot.toml")
            with open(config, "w", encoding="utf-8") as f:
                f.write(robot_toml("kalman",
                                   extra='alliance_flip = "invalid"'))
            proc = self.start_binary("--describe", "--config", config)
        self.assertNotEqual(proc.returncode, 0, proc.stdout)
        self.assertIn("alliance_flip", proc.stderr)

    def test_describe_lists_the_drivetrain_and_camera_inputs(self):
        doc = json.loads(self.run_binary("--describe", "--config", CONFIG))
        sources = {(s["kind"], s["name"]): s for s in doc["sources"]}
        self.assertFalse(
            sources[("WATCHER", drivetrain_topics.STATE)]["optional"])
        for camera in ("/front_camera/state", "/back_camera/state"):
            self.assertTrue(sources[("WATCHER", camera)]["optional"])
        self.assertIn(("SENDER", topics.STATE), sources)
        self.assertIn(("SENDER", topics.STATUS), sources)
        self.assertEqual(topics.SEED, "/pose_estimator/command/seed")
        self.assertTrue(sources[("WATCHER", topics.SEED)]["optional"])
        self.assertNotIn(("SENDER", "/hw/request/pose_estimator"), sources)

    def test_sim_run_replays_without_divergence(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = os.path.join(tmp, "pose_estimator.tlog")
            self.run_binary("--sim", "--duration-s", "1", "--config", CONFIG,
                            "--log", log)
            self.run_binary("--replay", log, "--config", CONFIG)

    def test_replay_inputs_determinism_and_observation_handling(self):
        resolver = runfiles.Create()
        tool_binary = resolver.Rlocation(
            os.environ["REPLAY_SESSION_TOOL_BINARY"])
        binary = resolver.Rlocation(os.environ["POSE_ESTIMATOR_BINARY"])
        env = dict(os.environ, **resolver.EnvVars())
        env.pop("PYTHONPATH", None)

        with tempfile.TemporaryDirectory() as tmp:
            session_dir = os.path.join(tmp, "session")
            proc = subprocess.run([tool_binary, "generate", session_dir],
                                  capture_output=True, text=True, timeout=30)
            self.assertEqual(proc.returncode, 0, proc.stderr)

            for backend in BACKENDS:
                with self.subTest(backend=backend):
                    cfg_path = os.path.join(tmp, f"robot_{backend}.toml")
                    with open(cfg_path, "w") as f:
                        f.write(robot_toml(backend))

                    log1 = os.path.join(tmp, f"{backend}_1.tlog")
                    log2 = os.path.join(tmp, f"{backend}_2.tlog")

                    for log_path in (log1, log2):
                        proc = subprocess.run(
                            [binary, "--replay-inputs", session_dir,
                             "--config", cfg_path, "--log", log_path,
                             "--session-id", "42"],
                            cwd=tmp, env=env, capture_output=True, text=True,
                            timeout=30)
                        self.assertEqual(proc.returncode, 0, proc.stderr)

                    # (a) outputs are bit-identical for both estimates and record stream
                    records1 = subprocess.run(
                        [tool_binary, "records", log1],
                        capture_output=True, text=True, check=True).stdout
                    records2 = subprocess.run(
                        [tool_binary, "records", log2],
                        capture_output=True, text=True, check=True).stdout
                    self.assertTrue(records1)
                    self.assertEqual(records1, records2)

                    estimates1_raw = subprocess.run(
                        [tool_binary, "estimates", log1],
                        capture_output=True, text=True, check=True).stdout
                    estimates2_raw = subprocess.run(
                        [tool_binary, "estimates", log2],
                        capture_output=True, text=True, check=True).stdout
                    self.assertEqual(estimates1_raw, estimates2_raw)

                    estimates = [json.loads(line) for line in estimates1_raw.splitlines() if line.strip()]
                    self.assertGreater(len(estimates), 40)
                    self.assertTrue(all(
                        not estimate["localized"] for estimate in estimates))

                    # (b) the pose moves over the run
                    self.assertGreater(estimates[-1]["pose_x_m"], 0.5)
                    self.assertGreater(estimates[-1]["pose_yaw_rad"], 0.4)

                    # (c) Delayed vision shifts the estimate toward observation.
                    # A camera callback queues an observation published on an
                    # update boundary for the next update(): locate the
                    # acceptance transition, not a fixed tick index.
                    accepted_index = next(
                        (index for index, estimate in enumerate(estimates)
                         if estimate["observation_accepted_count"] > 0), None)
                    self.assertIsNotNone(accepted_index)
                    self.assertGreater(accepted_index, 0)
                    before_obs = estimates[accepted_index - 1]
                    after_obs = estimates[accepted_index]
                    self.assertEqual(before_obs["observation_accepted_count"], 0)
                    self.assertEqual(after_obs["observation_accepted_count"], 1)
                    step_forward = after_obs["pose_x_m"] - before_obs["pose_x_m"]
                    self.assertGreater(step_forward, 0.04)

                    # (d) the stale observation is rejected, the invalid one skipped
                    self.assertEqual(estimates[-1]["observation_accepted_count"], 1)
                    self.assertEqual(estimates[-1]["observation_rejected_count"], 1)


if __name__ == "__main__":
    unittest.main()
