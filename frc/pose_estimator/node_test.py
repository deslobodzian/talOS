"""Pose estimator node tests: both backends on talos.testing.Sim.

Every scenario runs once per backend. A simulated swerve chassis publishes
DrivetrainState the way the drivetrain does (module positions, gyro yaw,
sample time); the expected poses are closed-form, not another estimator.
Factor-graph-specific and binary/replay tests live in backend_test.py.
"""

import math
import types
import unittest

import talos
from frc.pose_estimator.pose_estimator_test_support import (
    BACKENDS,
    DRIVETRAIN_DT,
    DT,
    FIELD_LENGTH_M,
    FIELD_WIDTH_M,
    MODULES,
    Chassis,
    EstimatorTestCase,
    estimator,
    robot_toml,
)
from talos.testing import Sim, SimHardware


class EstimatorTest(EstimatorTestCase):
    def test_implausible_odometry_jump_is_rejected_and_recovers(self):
        for backend in BACKENDS:
            for jump in ("wheel", "yaw"):
                for enabled in (False, True):
                    with self.subTest(backend=backend, jump=jump, enabled=enabled):
                        chassis = self.start(
                            backend, enabled=enabled,
                            extra="max_odometry_speed_mps = 6.0")
                        chassis.drive(1.0, 0.0, 0.0, 0.1)
                        before = self.pose()
                        previous_ns = self.estimate().sample_time_ns
                        if jump == "wheel":
                            chassis.distances[0] += 100.0
                        else:
                            chassis.yaw += 2.0
                        rejected_ns = self.sim.now_ns
                        chassis.publish()
                        self.sim.step(DT)
                        self.assertPoseHeld(before)
                        self.assertFalse(self.estimate().valid)
                        self.assertEqual(self.node.odometry_rejected_count, 1)
                        # Replaying the rejected frame (or an older one) must
                        # neither count twice nor move the adopted baseline.
                        for timestamp in (rejected_ns, previous_ns):
                            chassis.publish(sample_time_ns=timestamp)
                            self.sim.step(DT)
                            self.assertPoseHeld(before)
                            self.assertFalse(self.estimate().valid)
                            self.assertEqual(self.node.odometry_rejected_count, 1)
                        self.assertEqual(self.counts(), (0, 0))
                        # Wheel/yaw coordinates retain their new frame. The
                        # next physical translation is still field-forward.
                        chassis.drive(1.0, 0.0, 0.0, DT)
                        self.assertTrue(self.estimate().valid)
                        self.assertAlmostEqual(
                            self.pose()[0], before[0] + DT, delta=1e-6)
                        self.assertAlmostEqual(
                            self.pose()[1], before[1], delta=1e-6)
                        self.assertAlmostEqual(
                            self.pose()[2], before[2], delta=1e-6)

    def test_enabled_restart_accepts_vision_before_field_localization(self):
        for backend in BACKENDS:
            for x, yaw in ((2.1, 1.05), (8.0, 2.0)):
                with self.subTest(backend=backend, x=x, yaw=yaw):
                    chassis = self.start(backend, enabled=True, extra=(
                        "initial_x_m = 2.0\ninitial_y_m = 3.0\n"
                        "initial_yaw_rad = 1.0"))
                    self.assertPoseHeld((2.0, 3.0, 1.0))
                    self.assertTrue(self.estimate().valid)
                    self.assertFalse(self.estimate().localized)
                    for index, camera in enumerate(
                            ("front_camera", "back_camera", "front_camera")):
                        self.observe(camera, x=x, y=3.0, yaw=yaw,
                                     std=(0.001, 0.001, 0.001))
                        chassis.hold(DT)
                        self.assertEqual(self.counts(), (index + 1, 0))
                        self.assertTrue(self.estimate().valid)
                        self.assertEqual(self.estimate().localized, index == 2)
                    self.assertAlmostEqual(self.pose()[0], x, delta=0.1)
                    self.assertAlmostEqual(self.pose()[2], yaw, delta=0.02)
                    # Localization restores the normal innovation gate.
                    self.observe(x=x, y=3.0, yaw=yaw - 1.0)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (3, 1))

    def test_restart_needs_independent_camera_confirmation_even_after_disable(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend, enabled=True)
                self.hw.set_driver_station(enabled=False, teleop=True,
                                           alliance=talos.Alliance.BLUE)
                for index in range(5):
                    self.observe(x=6.0, std=(0.001, 0.001, 0.001))
                    chassis.hold(DT)
                    self.assertFalse(self.estimate().localized)
                    self.assertEqual(self.counts(), (index + 1, 0))
                self.observe("back_camera", x=6.0,
                             std=(0.001, 0.001, 0.001))
                chassis.hold(DT)
                self.assertTrue(self.estimate().localized)
                self.assertEqual(self.counts(), (6, 0))

    def test_one_configured_camera_can_confirm_startup_localization(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(
                    backend, enabled=True, cameras=("front_camera",))
                for index in range(3):
                    self.observe(x=6.0)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (index + 1, 0))
                    self.assertEqual(self.estimate().localized, index == 2)

    def test_unlocalized_measurements_still_require_usable_field_observations(self):
        for backend in BACKENDS:
            for fields in (dict(x=-0.01), dict(y=FIELD_WIDTH_M + 0.01),
                           dict(yaw=math.nan), dict(std=(0.0, 0.05, 0.05))):
                with self.subTest(backend=backend, fields=fields):
                    chassis = self.start(backend, enabled=True)
                    self.observe(**fields)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 1))
                    self.assertFalse(self.estimate().localized)
                    self.assertTrue(self.estimate().valid)
                    self.assertPoseHeld((0.0, 0.0, 0.0))

    def test_startup_localization_requires_consistent_recent_distinct_evidence(self):
        for backend in BACKENDS:
            for interruption in ("inconsistent", "capture_timeout",
                                 "arrival_timeout", "replay"):
                with self.subTest(backend=backend, interruption=interruption):
                    chassis = self.start(backend, enabled=True)
                    timestamp = self.estimate().sample_time_ns
                    self.observe(x=6.0, time_ns=(
                        timestamp + round(DT * 1e9)
                        if interruption == "arrival_timeout" else None))
                    chassis.hold(DT)
                    if interruption == "capture_timeout":
                        chassis.hold(0.52)
                    elif interruption == "arrival_timeout":
                        chassis.hold(0.50)
                    self.observe("back_camera",
                                 x=10.0 if interruption == "inconsistent" else 6.0,
                                 time_ns=(timestamp if interruption == "replay"
                                          else None))
                    chassis.hold(DT)
                    self.observe(x=6.0, time_ns=(
                        timestamp if interruption == "replay" else None))
                    chassis.hold(DT)
                    self.assertFalse(self.estimate().localized)

    def test_unseen_or_detached_ds_does_not_trust_the_seed(self):
        for backend in BACKENDS:
            for driver_station in (False, True):
                with self.subTest(backend=backend, driver_station=driver_station):
                    chassis = self.start(
                        backend, driver_station=driver_station, attached=False)
                    self.assertTrue(self.estimate().valid)
                    self.assertFalse(self.estimate().localized)
                    self.hw.set_driver_station(enabled=True, teleop=True)
                    chassis.hold(DT)
                    self.assertFalse(self.estimate().localized)
                    self.hw.set_driver_station(enabled=False, teleop=True,
                                               alliance=talos.Alliance.BLUE)
                    chassis.hold(DT)
                    self.assertFalse(self.estimate().localized)

    def test_disabled_first_ds_can_arrive_after_odometry(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend, driver_station=False)
                self.assertFalse(self.estimate().localized)
                self.hw.set_driver_station(enabled=False, teleop=True,
                                           alliance=talos.Alliance.BLUE)
                # A DS packet published on a tick boundary can be polled just
                # after that update; allow the following update to publish it.
                chassis.hold(2 * DT)
                self.assertTrue(self.estimate().localized)

    def test_seed_follows_the_alliance_until_enabled(self):
        """The configured seed is the blue-origin pose: untrusted until a
        disabled Driver Station names an alliance, field-flipped on red (as
        autonomous flips its targets), re-decided by an alliance change while
        disabled, and fixed from the first enabled view."""
        seed = (2.0, 3.0, 0.5)
        red = (FIELD_LENGTH_M - seed[0], FIELD_WIDTH_M - seed[1],
               seed[2] + math.pi)
        push = 0.2  # metres pushed forward while disabled, robot frame
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(
                    backend, alliance=talos.Alliance.UNKNOWN,
                    extra=f"initial_x_m = {seed[0]}\ninitial_y_m = {seed[1]}\n"
                          f"initial_yaw_rad = {seed[2]}")
                chassis.hold(2 * DT)
                self.assertTrue(self.estimate().valid)
                self.assertFalse(self.estimate().localized)
                self.hw.set_driver_station(enabled=False, teleop=True,
                                           alliance=talos.Alliance.RED)
                chassis.hold(2 * DT)
                self.assertTrue(self.estimate().localized)
                self.assertPose(red)
                self.assertEqual(self.counts(), (0, 0))
                # Motion since startup is kept, mirrored with the seed.
                chassis.drive(1.0, 0.0, 0.0, push)
                self.assertPose((red[0] + push * math.cos(red[2]),
                                 red[1] + push * math.sin(red[2]), red[2]))
                self.hw.set_driver_station(enabled=False, teleop=True,
                                           alliance=talos.Alliance.BLUE)
                chassis.hold(2 * DT)
                blue = (seed[0] + push * math.cos(seed[2]),
                        seed[1] + push * math.sin(seed[2]), seed[2])
                self.assertPose(blue)
                self.hw.set_driver_station(enabled=True, teleop=True,
                                           alliance=talos.Alliance.BLUE)
                chassis.hold(2 * DT)
                self.hw.set_driver_station(enabled=False, teleop=True,
                                           alliance=talos.Alliance.RED)
                chassis.hold(2 * DT)
                self.assertTrue(self.estimate().localized)
                self.assertPose(blue)

    def test_localization_survives_enable_disable_ds_loss_and_stale_odometry(self):
        for backend in BACKENDS:
            for enabled in (False, True):
                with self.subTest(backend=backend, enabled=enabled):
                    chassis = self.start(backend, enabled=enabled)
                    if enabled:
                        for camera in ("front_camera", "back_camera",
                                       "front_camera"):
                            self.observe(camera, x=6.0)
                            chassis.hold(DT)
                    self.assertTrue(self.estimate().localized)
                    for mode in (True, False, True):
                        self.hw.set_driver_station(enabled=mode, teleop=True)
                        chassis.hold(DT)
                        self.assertTrue(self.estimate().localized)
                    self.hw.stop_driver_station()
                    self.sim.step(0.2)
                    self.assertFalse(self.estimate().valid)
                    self.assertTrue(self.estimate().localized)
                    chassis.hold(DT)
                    self.assertTrue(self.estimate().valid)
                    self.assertTrue(self.estimate().localized)

    def test_tag_bounds_and_innovation_gates(self):
        for backend in BACKENDS:
            for observation in (dict(x=-0.01),
                                dict(x=FIELD_LENGTH_M + 0.01),
                                dict(y=-0.01),
                                dict(y=FIELD_WIDTH_M + 0.01),
                                dict(x=4.0, tag_count=1),
                                dict(x=4.0, tag_count=2)):
                with self.subTest(backend=backend, observation=observation):
                    chassis = self.start(backend)
                    self.observe(**observation)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 1))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

    def test_yaw_innovation_gate_applies_to_all_tag_counts(self):
        for backend in BACKENDS:
            for yaw, count, extra, accepted in (
                    (0.2, 1, "", True), (0.3, 1, "", False),
                    (-0.3, 1, "", False), (0.6, 2, "", False),
                    (0.11, 1, "max_yaw_innovation_rad = 0.1", False)):
                with self.subTest(backend=backend, yaw=yaw, tag_count=count,
                                  extra=extra):
                    chassis = self.start(backend, extra=extra)
                    before = self.pose()
                    self.observe(yaw=yaw, tag_count=count)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (1, 0) if accepted else (0, 1))
                    if not accepted:
                        self.assertPoseHeld(before)

    def test_three_consistent_measurements_relocalize_while_disabled(self):
        for backend in BACKENDS:
            for tag_count in (1, 2):
                for cameras in (("front_camera",),
                                ("front_camera", "back_camera")):
                    with self.subTest(backend=backend, tag_count=tag_count,
                                      cameras=cameras):
                        chassis = self.start(
                            backend, cameras=cameras)
                        for index in range(3):
                            self.observe(cameras[index % len(cameras)],
                                         x=4.0, yaw=0.6, tag_count=tag_count,
                                         std=(0.001, 0.001, 0.001))
                            chassis.hold(DT)
                            if index < 2:
                                self.assertEqual(self.counts(), (0, index + 1))
                                self.assertPoseHeld((0.0, 0.0, 0.0))
                        self.assertEqual(self.counts(), (1, 2))
                        self.assertAlmostEqual(self.pose()[0], 4.0, delta=0.1)
                        self.assertAlmostEqual(self.pose()[2], 0.6, delta=0.02)

    def test_multiple_cameras_require_independent_relocalization_confirmation(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                # Repeated, stable errors from one camera cannot relocalize,
                # even after more than the three required observations.
                for index in range(5):
                    self.observe(x=4.0, std=(0.001, 0.001, 0.001))
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, index + 1))
                    self.assertPoseHeld((0.0, 0.0, 0.0))
                self.observe("back_camera", x=4.0, std=(0.001, 0.001, 0.001))
                chassis.hold(DT)
                self.assertEqual(self.counts(), (1, 5))
                self.assertAlmostEqual(self.pose()[0], 4.0, delta=0.1)

    def test_synchronized_cameras_confirm_localization(self):
        """Independent cameras capturing at the same instant are independent
        evidence (simulated cameras all render one physics sample); only a
        camera repeating its own capture time is a replay. Enabled start:
        first localization; disabled start: a large-innovation relocalization."""
        for backend in BACKENDS:
            for enabled in (True, False):
                with self.subTest(backend=backend, enabled=enabled):
                    chassis = self.start(backend, enabled=enabled)
                    # One camera repeating a capture time adds nothing.
                    time_ns = self.estimate().sample_time_ns
                    for _ in range(4):
                        self.observe("front_camera", x=4.0, time_ns=time_ns)
                        chassis.hold(DT)
                    if enabled:  # an untrusted seed accepts, but cannot confirm
                        self.assertFalse(self.estimate().localized)
                    else:
                        self.assertPoseHeld((0.0, 0.0, 0.0))
                    for _ in range(2):
                        for camera in ("front_camera", "back_camera"):
                            self.observe(camera, x=4.0,
                                         std=(0.001, 0.001, 0.001))
                        chassis.hold(DT)
                    self.assertTrue(self.estimate().localized)
                    self.assertAlmostEqual(self.pose()[0], 4.0, delta=0.1)

    def test_inconsistent_relocalization_candidates_do_not_move_pose(self):
        for backend in BACKENDS:
            # The last sequence agrees with its neighbours but not pairwise.
            for observations in ((4.0, 8.0, 4.0), (4.0, 6.0, 8.0)):
                with self.subTest(backend=backend, observations=observations):
                    chassis = self.start(backend)
                    for index, x in enumerate(observations):
                        self.observe("back_camera" if index == 1
                                     else "front_camera", x=x)
                        chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 3))
                    self.assertPoseHeld((0.0, 0.0, 0.0))
            with self.subTest(backend=backend, inconsistent_yaw=True):
                chassis = self.start(backend)
                for index, yaw in enumerate((0.6, 1.2, 0.6)):
                    self.observe("back_camera" if index == 1
                                 else "front_camera", x=4.0, yaw=yaw)
                    chassis.hold(DT)
                self.assertEqual(self.counts(), (0, 3))
                self.assertPoseHeld((0.0, 0.0, 0.0))

    def test_relocalization_requires_recent_distinct_consecutive_evidence(self):
        for backend in BACKENDS:
            for interruption in ("timeout", "replay", "accepted"):
                with self.subTest(backend=backend, interruption=interruption):
                    chassis = self.start(backend, cameras=("front_camera",))
                    timestamp = self.estimate().sample_time_ns
                    self.observe(x=4.0)
                    chassis.hold(DT)
                    if interruption == "timeout":
                        chassis.hold(0.52)
                    elif interruption == "accepted":
                        self.observe()
                        chassis.hold(DT)
                    for _ in range(2):
                        self.observe(x=4.0, time_ns=(
                            timestamp if interruption == "replay" else None))
                        chassis.hold(DT)
                    self.assertEqual(self.counts(),
                                     (1, 3) if interruption == "accepted"
                                     else (0, 3))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

    # REQ-CONTRACT-26
    def test_rejected_frame_from_other_camera_does_not_wipe_relocalization(self):
        """With 2+ cameras, a single rejected frame (stale, future, pre-odometry,
        out-of-field, NaN, or tiny std) from camera B is counted as rejected
        without wiping valid relocalization candidates from cameras A and C."""
        bad_frames = (
            ("stale", dict(age_s=0.55)),
            ("future", dict(age_s=-0.1)),
            ("pre_odometry", dict(time_ns=1)),
            ("out_of_field", dict(x=FIELD_LENGTH_M + 1.0)),
            ("nan", dict(x=math.nan)),
            ("tiny_std", dict(std=(0.0, 0.05, 0.05))),
        )
        cameras = ("front_camera", "side_camera", "back_camera")
        for backend in BACKENDS:
            for name, bad_frame in bad_frames:
                with self.subTest(backend=backend, bad_frame=name):
                    chassis = self.start(backend, cameras=cameras)
                    chassis.hold(0.6)
                    self.observe("front_camera", x=4.0, std=(0.001, 0.001, 0.001))
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 1))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

                    self.observe("side_camera", **bad_frame)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 2))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

                    self.observe("back_camera", x=4.0, std=(0.001, 0.001, 0.001))
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 3))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

                    self.observe("front_camera", x=4.0, std=(0.001, 0.001, 0.001))
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (1, 3))
                    self.assertAlmostEqual(self.pose()[0], 4.0, delta=0.1)

    def test_relocalization_compensates_for_odometry_between_candidates(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                for index in range(3):
                    self.observe("back_camera" if index == 1
                                 else "front_camera",
                                 x=4.0, yaw=chassis.yaw + 0.6)
                    chassis.drive(0.0, 0.0, 3.0, 0.1)
                    if index < 2:
                        self.assertEqual(self.counts(), (0, index + 1))
                self.assertEqual(self.counts(), (1, 2))

    def test_relocalization_outweighs_a_full_window_at_the_production_lag(self):
        """1.5 s of accepted observations of the old pose (for the factor
        graph, a window of priors) must not hold back a confirmed
        relocalization: the estimate is at the new pose on that tick."""
        old, new = (2.0, 2.0, 0.0), (6.0, 2.0, 0.6)
        window_ticks = 75  # 1.5 s at DT
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(
                    backend, max_observation_age_us=1_500_000,
                    extra=f"initial_x_m = {old[0]}\ninitial_y_m = {old[1]}")
                for _ in range(window_ticks):
                    for camera in ("front_camera", "back_camera"):
                        self.observe(camera, x=old[0], y=old[1], yaw=old[2])
                    chassis.hold(DT)
                self.assertEqual(self.counts(), (2 * window_ticks, 0))
                for camera in ("front_camera", "back_camera", "front_camera"):
                    self.observe(camera, x=new[0], y=new[1], yaw=new[2])
                    chassis.hold(DT)
                self.assertEqual(self.counts(), (2 * window_ticks + 1, 2))
                x, y, yaw = self.pose()
                self.assertLess(math.hypot(x - new[0], y - new[1]), 0.1)
                self.assertAlmostEqual(yaw, new[2], delta=0.02)

    def test_every_observation_between_ticks_is_fused(self):
        """Frames arriving faster than update() runs are all fused; an
        invalid frame after them hides none."""
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 0.2, slip=0.9)
                truth = chassis.x
                drift = truth - self.pose()[0]
                self.assertGreater(drift, 0.01)
                # One camera, three frames before the next update(): the
                # newer valid one published first, then the older, then an
                # invalid frame.
                for age_s in (0.0, DT):
                    self.observe(age_s=age_s, x=truth - 1.0 * age_s, y=0.0,
                                 yaw=0.0, std=(0.01, 0.01, 0.01))
                self.observe(valid=False)
                chassis.drive(1.0, 0.0, 0.0, DT, slip=0.9)
                self.assertEqual(self.counts(), (2, 0))
                self.assertLess(chassis.x - self.pose()[0], 0.5 * drift)

    def test_invalid_and_no_tag_camera_states_are_not_measurements(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                for fields in (dict(valid=False), dict(tag_count=0),
                               dict(valid=False, tag_count=0, y=math.nan)):
                    self.observe(**fields)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (0, 0))
                    self.assertPoseHeld((0.0, 0.0, 0.0))

    def test_single_tag_yaw_innovation_wraps_at_pi(self):
        for backend in BACKENDS:
            for sign in (-1, 1):
                with self.subTest(backend=backend, sign=sign):
                    initial = sign * (math.pi - 0.03)
                    chassis = self.start(
                        backend, extra=f"initial_yaw_rad = {initial}")
                    self.observe(yaw=-initial, tag_count=1)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (1, 0))

    def test_delayed_single_tag_matches_historical_yaw_during_fast_rotation(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                chassis.drive(0.0, 0.0, 3.5, 0.2)
                historical_yaw = chassis.yaw
                historical_ns = self.estimate().sample_time_ns
                chassis.drive(0.0, 0.0, 3.5, 0.1)
                self.assertEqual(self.estimate().sample_time_ns - historical_ns,
                                 100_000_000)
                self.assertGreater(chassis.yaw - historical_yaw,
                                   math.radians(20))
                self.observe(time_ns=historical_ns, yaw=historical_yaw,
                             tag_count=1)
                chassis.drive(0.0, 0.0, 3.5, DT)
                self.assertEqual(self.counts(), (1, 0))
                self.assertAlmostEqual(self.pose()[2], chassis.yaw, places=4)

    # REQ-CONTRACT-26
    def test_publishes_from_a_live_input(self):
        # Odometry along a straight line, then an arc. Runs disabled: the estimator owns no actuators and estimates
        # (and accepts vision) regardless of enable.
        for backend in BACKENDS:
            with self.subTest(backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 1.0)
                x, y, yaw = self.pose()
                self.assertAlmostEqual(x, 1.0, places=4)
                self.assertAlmostEqual(y, 0.0, places=4)
                self.assertAlmostEqual(yaw, 0.0, places=4)

                chassis.drive(1.0, 0.0, 1.0, 1.0)  # radius 1 m, 1 rad
                x, y, yaw = self.pose()
                self.assertAlmostEqual(x, 1.0 + math.sin(1.0), places=3)
                self.assertAlmostEqual(y, 1.0 - math.cos(1.0), places=3)
                self.assertAlmostEqual(yaw, 1.0, places=4)
                e = self.estimate()
                self.assertTrue(e.valid)
                self.assertEqual(e.sample_time_ns,
                                 self.sim.now_ns - round(DT * 1e9))
                self.assertEqual((e.velocity_vx_mps, e.velocity_omega_radps),
                                 (1.0, 1.0))
                self.assertEqual(self.counts(), (0, 0))

    # REQ-CONTRACT-26
    def test_every_drivetrain_sample_is_integrated(self):
        """Spinning at 6 rad/s while translating at 2 m/s, the drivetrain
        publishing every 5 ms: the estimate integrates all four samples per
        tick and stays on the straight line (1.1 cm off it after 1 s).
        Integrating only each tick's newest sample, 20 ms twists, ends
        5.6 cm off it."""
        speed, omega, seconds = 2.0, 6.0, 1.0
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                start = (chassis.x, chassis.y, chassis.yaw)
                integrated = self.node.odometry_integrated_count
                chassis.spin_while_translating(speed, omega, seconds)
                x, y, yaw = self.pose()
                error = math.hypot(x - (start[0] + speed * seconds),
                                   y - start[1])
                self.assertLess(error, 0.02, f"{backend}: pose ({x}, {y})")
                self.assertAlmostEqual(
                    math.remainder(yaw - (start[2] + omega * seconds),
                                   2 * math.pi), 0.0, delta=1e-6)
                self.assertEqual(
                    self.node.odometry_integrated_count - integrated,
                    round(seconds / DRIVETRAIN_DT))
                e = self.estimate()
                self.assertTrue(e.valid)
                self.assertEqual(e.sample_time_ns,
                                 self.sim.now_ns - round(DRIVETRAIN_DT * 1e9))

    # REQ-CONTRACT-26
    def test_a_single_sample_jump_is_rejected_at_the_drivetrain_rate(self):
        """With a state every 5 ms, one wheel reading 30 cm ahead in one
        state is implausible over any update period (10 m/s x 20 ms =
        20 cm), as it was when one state per tick was checked: rejected at
        that state, its jump not integrated."""
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 0.1, dt=DRIVETRAIN_DT)
                before = self.pose()[0]
                chassis.advance(1.0, 0.0, 0.0, dt=DRIVETRAIN_DT)
                chassis.distances[0] += 0.30
                chassis.publish()
                self.sim.step(DRIVETRAIN_DT)
                chassis.drive(1.0, 0.0, 0.0, DT, dt=DRIVETRAIN_DT)
                self.assertEqual(self.node.odometry_rejected_count, 1)
                self.assertLess(self.pose()[0], before + 0.05)

    # REQ-CONTRACT-26
    def test_a_late_wheel_catching_up_is_not_rejected(self):
        """sample_time_ns is the oldest reading in a state, and wheels are
        read at their own times. Wheels 0 and 1 read 2.6 and 2.5 ms before
        each 5 ms state; once wheel 1 misses a refresh, its old reading
        makes the state's sample time advance 0.1 ms while wheel 0 advanced
        5 ms (4.5 cm at 4.5 m/s, below the 10 m/s limit over an update
        period, far above it over 0.1 ms). Judged over an update period,
        that is plausible: nothing is rejected and the pose follows the
        wheels."""
        speed = 4.5
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend, enabled=True)
                # The start state: every wheel at 0, read at first_ns.
                t0 = self.node.first_ns
                mean_by_sample = {t0: 0.0}
                read_ns = [0] * len(MODULES)
                for step in range(40):
                    now = self.sim.now_ns
                    for i in range(len(MODULES)):
                        if not (step == 20 and i == 1):  # wheel 1 misses
                            read_ns[i] = now - (2_600_000 if i == 0
                                                else 2_500_000)
                        chassis.distances[i] = speed * (read_ns[i] - t0) / 1e9
                    sample_ns = min(read_ns)
                    mean_by_sample[sample_ns] = (sum(chassis.distances)
                                                 / len(MODULES))
                    chassis.publish(sample_time_ns=sample_ns)
                    self.sim.step(DRIVETRAIN_DT)
                self.assertEqual(self.node.odometry_rejected_count, 0)
                e = self.estimate()
                self.assertTrue(e.valid)
                self.assertAlmostEqual(
                    e.pose_x_m, mean_by_sample[e.sample_time_ns], delta=1e-6)

    # REQ-CONTRACT-26
    def test_microsecond_skew_after_start_or_reset_is_not_rejected(self):
        """Right after startup or a rejected step, the plausibility window
        holds only the baseline sample. A 1 us advance in sample_time_ns
        (oldest reading changing under CAN skew) with realistic wheel travel
        (6.75 cm: 15 ms catch-up at 4.5 m/s, inside signal_anchor.h's 20 ms
        skew bound and under the 20 cm update-period limit) must be accepted
        rather than rejected and cascading into invalid estimates, while
        genuine single-sample and cumulative jumps within the update period
        are still rejected."""
        skew_ns = 1_000  # 1 us oldest-reading step
        catchup_m = 0.0675  # 15 ms at 4.5 m/s, within kMaxMeasurementSkewNs
        for backend in BACKENDS:
            with self.subTest(backend=backend, phase="startup"):
                chassis = self.start(backend, enabled=True)
                t0 = self.node.first_ns
                # First sample after startup: 1 us sample_time advance with
                # realistic wheel travel.
                chassis.distances[0] += catchup_m
                chassis.publish(sample_time_ns=t0 + skew_ns)
                self.sim.step(DT)
                self.assertEqual(self.node.odometry_rejected_count, 0)
                e = self.estimate()
                self.assertTrue(e.valid)
                self.assertAlmostEqual(e.pose_x_m, catchup_m / len(MODULES),
                                       delta=1e-6)
            with self.subTest(backend=backend, phase="after_reset"):
                chassis = self.start(backend, enabled=True)
                chassis.drive(1.0, 0.0, 0.0, 0.1, dt=DRIVETRAIN_DT)
                # Inject a genuine 30 cm jump -> rejected, resetting the
                # plausibility window back to a single baseline sample.
                before_jump = self.pose()
                t_jump = self.sim.now_ns
                chassis.distances[0] += 0.30
                chassis.publish(sample_time_ns=t_jump)
                self.sim.step(DT)
                self.assertEqual(self.node.odometry_rejected_count, 1)
                self.assertFalse(self.estimate().valid)
                self.assertPoseHeld(before_jump)
                # First sample after reset: 1 us sample_time advance with
                # realistic wheel travel must recover, not cascade-reject.
                chassis.distances[0] += catchup_m
                chassis.publish(sample_time_ns=t_jump + skew_ns)
                self.sim.step(DT)
                self.assertEqual(self.node.odometry_rejected_count, 1)
                e = self.estimate()
                self.assertTrue(e.valid)
                self.assertAlmostEqual(
                    e.pose_x_m, before_jump[0] + catchup_m / len(MODULES),
                    delta=1e-6)
            for kind in ("wheel_jump", "yaw_jump", "cumulative_jump"):
                with self.subTest(backend=backend, phase=kind):
                    chassis = self.start(backend, enabled=True)
                    t0 = self.node.first_ns
                    if kind == "wheel_jump":
                        chassis.distances[0] += 0.30  # > 10 m/s * 20 ms
                        chassis.publish(sample_time_ns=t0 + skew_ns)
                        self.sim.step(DT)
                        self.assertEqual(self.node.odometry_rejected_count, 1)
                        self.assertFalse(self.estimate().valid)
                        self.assertPoseHeld((0.0, 0.0, 0.0))
                    elif kind == "yaw_jump":
                        chassis.yaw += 0.60  # > 25 rad/s * 20 ms
                        chassis.publish(sample_time_ns=t0 + skew_ns)
                        self.sim.step(DT)
                        self.assertEqual(self.node.odometry_rejected_count, 1)
                        self.assertFalse(self.estimate().valid)
                        self.assertPoseHeld((0.0, 0.0, 0.0))
                    else:
                        # Two 12 cm steps 1 us apart stay under 20 cm alone
                        # but reach 24 cm > 20 cm from the baseline sample.
                        chassis.distances[0] += 0.12
                        chassis.publish(sample_time_ns=t0 + skew_ns)
                        chassis.distances[0] += 0.12
                        chassis.publish(sample_time_ns=t0 + 2 * skew_ns)
                        self.sim.step(DT)
                        self.assertEqual(self.node.odometry_rejected_count, 1)
                        self.assertFalse(self.estimate().valid)
                        self.assertAlmostEqual(
                            self.pose()[0], 0.12 / len(MODULES), delta=1e-6)

    # REQ-CONTRACT-26
    def test_a_stall_backlog_is_integrated_in_order_unless_stale(self):
        """The node paused while the drivetrain keeps publishing: on resume
        the drain delivers the backlog in sequence. A backlog younger than
        drivetrain_timeout_us (100 ms) is integrated whole. From a longer
        one only the samples delivered within that timeout of their
        publication are (the 20 of its last 100 ms, then the ones after
        the resume): an older sample is stale, and the first fresh one
        folds in its wheel travel in one step, as after a silent
        drivetrain (test_stale_input_clears_validity)."""
        speed, omega, timeout_s = 2.0, 3.0, 0.1
        for backend in BACKENDS:
            for pause_s in (0.06, 0.25):
                with self.subTest(backend=backend, pause_s=pause_s):
                    chassis = self.start(backend)
                    chassis.spin_while_translating(speed, omega, 0.1)
                    before = self.node.odometry_integrated_count
                    self.sim.pause("pose_estimator", pause_s)
                    chassis.spin_while_translating(speed, omega, pause_s + DT)
                    integrated = self.node.odometry_integrated_count - before
                    published = round((pause_s + DT) / DRIVETRAIN_DT)
                    if pause_s < timeout_s:
                        self.assertEqual(integrated, published)
                        self.assertPose((chassis.x, chassis.y, chassis.yaw),
                                        delta=0.02)
                    else:
                        self.assertGreaterEqual(
                            integrated, round(timeout_s / DRIVETRAIN_DT))
                        self.assertLessEqual(
                            integrated,
                            round((timeout_s + DT) / DRIVETRAIN_DT))
                    self.assertEqual(self.node.odometry_rejected_count, 0)
                    self.assertTrue(self.estimate().valid)

    # REQ-CONTRACT-26
    def test_camera_frames_from_a_long_stall_are_fused(self):
        """A 450 ms pause queues 90 drivetrain states and frames from both
        cameras. The drain after it delivers only the 64 oldest states (all
        stale) before the due update(), but every frame: a frame ahead of
        odometry only because the rest of the states are still to come
        waits one tick for them instead of being rejected as future, and is
        fused once they arrive."""
        pause_s = 0.45
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                chassis.hold(0.1, dt=DRIVETRAIN_DT)
                self.assertTrue(self.estimate().localized)
                self.sim.pause("pose_estimator", pause_s)
                frames = 0
                for step in range(round(pause_s / DRIVETRAIN_DT)):
                    chassis.publish()
                    if step % 4 == 0:
                        for camera in ("front_camera", "back_camera"):
                            self.observe(camera, time_ns=self.sim.now_ns)
                            frames += 1
                    self.sim.step(DRIVETRAIN_DT)
                chassis.hold(2 * DT, dt=DRIVETRAIN_DT)
                self.assertEqual(self.counts(), (frames, 0))
                self.assertTrue(self.estimate().valid)

    def test_a_delayed_observation_corrects_the_estimate(self):
        for backend in BACKENDS:
            with self.subTest(backend):
                chassis = self.start(backend)
                # The wheels report 90% of the travel: odometry falls behind.
                chassis.drive(1.0, 0.0, 0.0, 1.5, slip=0.9)
                truth_then = chassis.x
                chassis.drive(1.0, 0.0, 0.0, 0.3, slip=0.9)
                before = self.pose()
                error_before = chassis.x - before[0]
                self.assertAlmostEqual(error_before, 0.18, places=3)

                # The camera saw the true pose 0.3 s ago (15 samples back).
                self.observe(age_s=0.3, x=truth_then, y=0.0, yaw=0.0)
                chassis.drive(1.0, 0.0, 0.0, DT, slip=0.9)
                after = self.pose()
                error_after = chassis.x - after[0]
                self.assertEqual(self.counts(), (1, 0))
                self.assertLess(error_after, 0.6 * error_before)
                self.assertGreater(error_after, -0.05)  # no overshoot
                self.assertAlmostEqual(after[1], 0.0, places=2)

                # Processed once: later ticks neither recount nor reapply.
                chassis.hold(0.1)
                self.assertEqual(self.counts(), (1, 0))

    def test_an_observation_between_samples_is_placed_at_its_own_time(self):
        # Exact odometry and an exact, confident observation taken 9 ms
        # after a sample: placed at its own time it agrees with the
        # estimate. Placed at the nearer sample without moving it by the
        # odometry in between, it would drag the pose 9 mm back.
        for backend in BACKENDS:
            with self.subTest(backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 0.6)
                age_s = 0.2 - 0.009
                self.observe(age_s=age_s, x=chassis.x - 1.0 * age_s,
                             std=(0.001, 0.001, 0.001))
                chassis.drive(1.0, 0.0, 0.0, DT)
                self.assertEqual(self.counts(), (1, 0))
                self.assertAlmostEqual(self.pose()[0], chassis.x, delta=1e-3)

    # REQ-CONTRACT-26
    def test_bad_observations_are_rejected_and_leave_the_pose_alone(self):
        nan, inf = math.nan, math.inf
        cases = [
            ("non-finite pose", dict(y=nan)),
            ("infinite yaw", dict(yaw=inf)),
            ("non-finite std", dict(std=(0.05, nan, 0.05))),
            ("std below the physical floor", dict(std=(0.05, 0.05, 1e-5))),
            ("negative std", dict(std=(-0.05, 0.05, 0.05))),
            ("from the future", dict(age_s=-0.1)),
            ("older than the age limit", dict(age_s=0.55)),
            ("before the first odometry sample", dict(time_ns=1)),
        ]
        for backend in BACKENDS:
            for name, observation in cases:
                with self.subTest(backend=backend, case=name):
                    chassis = self.start(backend)
                    chassis.drive(1.0, 0.0, 0.0, 0.6)
                    chassis.hold(0.1)
                    before = self.pose()
                    self.observe(x=chassis.x + 1.0, **observation)
                    chassis.hold(0.1)
                    self.assertEqual(self.counts(), (0, 1))
                    self.assertPoseHeld(before)
                    self.assertTrue(self.estimate().valid)

    def test_an_observation_inside_the_limits_is_accepted(self):
        # The edges the rejection cases sit just past.
        for backend in BACKENDS:
            for age_s in (0.45, -0.01):
                with self.subTest(backend=backend, age_s=age_s):
                    chassis = self.start(backend)
                    chassis.drive(1.0, 0.0, 0.0, 0.6)
                    chassis.hold(0.1)
                    before = self.pose()
                    self.observe(x=chassis.x + 0.5, age_s=age_s)
                    chassis.hold(DT)
                    self.assertEqual(self.counts(), (1, 0))
                    self.assertGreater(self.pose()[0], before[0] + 0.1)

    def test_an_observation_before_any_odometry_is_rejected(self):
        for backend in BACKENDS:
            with self.subTest(backend):
                self.sim = Sim.from_toml(robot_toml(backend))
                self.sim.add(estimator.PoseEstimator, "pose_estimator")
                self.hw = SimHardware(self.sim)
                self.hw.enable(False)
                self.hw.set_driver_station(enabled=False, teleop=True)
                self.chassis = Chassis(self.sim)
                self.sim.step(DT)
                self.observe(time_ns=self.sim.now_ns)
                self.sim.step(DT)
                e = self.estimate()
                self.assertFalse(e.valid)
                self.assertFalse(e.localized)
                self.assertEqual(self.counts(), (0, 1))
                self.assertEqual(self.pose(), (0.0, 0.0, 0.0))

    # REQ-CONTRACT-26
    def test_stale_input_clears_validity(self):
        # The drivetrain input goes stale: /pose_estimator/state keeps
        # publishing, invalid, with the pose held.
        for backend in BACKENDS:
            with self.subTest(backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 0.4)
                held = self.pose()
                self.assertTrue(self.estimate().valid)

                # The drivetrain falls silent (past drivetrain_timeout_us).
                for _ in range(10):
                    chassis.advance(1.0, 0.0, 0.0)
                    self.sim.step(DT)
                e = self.estimate()
                self.assertFalse(e.valid)
                self.assertPoseHeld(held)
                self.assertEqual((e.velocity_vx_mps, e.velocity_omega_radps),
                                 (0.0, 0.0))

                # Back: the wheel travel of the gap is folded in at once.
                chassis.drive(1.0, 0.0, 0.0, DT)
                self.assertTrue(self.estimate().valid)
                self.assertAlmostEqual(self.pose()[0], chassis.x, places=4)

    def test_a_sample_the_gateway_stopped_refreshing_goes_invalid(self):
        for backend in BACKENDS:
            with self.subTest(backend):
                chassis = self.start(backend)
                chassis.drive(1.0, 0.0, 0.0, 0.2)
                held = self.pose()
                stuck = self.estimate().sample_time_ns
                # Fresh messages, but the hardware sample never advances.
                chassis.drive(1.0, 0.0, 0.0, 0.2, sample_time_ns=stuck)
                self.assertFalse(self.estimate().valid)
                self.assertPoseHeld(held)

    def test_invalid_drivetrain_samples_are_not_integrated(self):
        """Unusable states for longer than drivetrain_timeout_us (100 ms):
        nothing is integrated, the pose is held and the estimate goes
        invalid; the first usable state folds in the travel since."""
        cases = [("modules invalid", dict(modules_valid=False)),
                 ("yaw invalid", dict(yaw_valid=False)),
                 ("non-finite module", dict(distance_m=math.nan)),
                 ("no sample time", dict(sample_time_ns=0))]
        for backend in BACKENDS:
            for name, publish in cases:
                with self.subTest(backend=backend, case=name):
                    chassis = self.start(backend)
                    chassis.drive(1.0, 0.0, 0.0, 0.2)
                    held = self.pose()
                    chassis.drive(1.0, 0.0, 0.0, 0.16, **publish)
                    self.assertFalse(self.estimate().valid)
                    self.assertPoseHeld(held)
                    chassis.drive(1.0, 0.0, 0.0, DT)
                    self.assertTrue(self.estimate().valid)
                    self.assertAlmostEqual(self.pose()[0], chassis.x,
                                           places=4)

    # REQ-CONTRACT-26
    def test_non_finite_drivetrain_velocities_are_never_republished(self):
        """Drivetrain samples with NaN/Inf velocities are rejected by integrate()
        (never integrated or held as velocity), sustained bad samples fail closed
        to invalid with zero velocity, and update() itself fails closed to 0.0 if
        drive_sample holds a non-finite velocity."""
        cases = (
            ("vx_nan", dict(vx_mps=math.nan)),
            ("vy_inf", dict(vy_mps=math.inf)),
            ("omega_ninf", dict(omega_radps=-math.inf)),
        )
        for backend in BACKENDS:
            for name, bad_vel in cases:
                with self.subTest(backend=backend, case=name):
                    chassis = self.start(backend)
                    chassis.drive(1.0, 0.0, 0.0, 0.2)
                    held = self.pose()

                    # Single bad sample is rejected by integrate(): pose and
                    # finite velocity remain held.
                    chassis.advance(1.0, 0.0, 0.0)
                    chassis.publish(**bad_vel)
                    self.sim.step(DT)
                    e = self.estimate()
                    self.assertTrue(all(map(math.isfinite, (
                        e.velocity_vx_mps, e.velocity_vy_mps,
                        e.velocity_omega_radps))))
                    self.assertPoseHeld(held)

                    # Sustained bad samples past drivetrain_timeout_us go invalid
                    # and report zero velocity.
                    chassis.drive(1.0, 0.0, 0.0, 0.16, **bad_vel)
                    e = self.estimate()
                    self.assertFalse(e.valid)
                    self.assertPoseHeld(held)
                    self.assertEqual(
                        (e.velocity_vx_mps, e.velocity_vy_mps,
                         e.velocity_omega_radps), (0.0, 0.0, 0.0))

                    # Next finite sample restores validity and velocity.
                    chassis.drive(1.0, 0.0, 0.0, DT)
                    e = self.estimate()
                    self.assertTrue(e.valid)
                    self.assertEqual(
                        (e.velocity_vx_mps, e.velocity_vy_mps,
                         e.velocity_omega_radps), (1.0, 0.0, 0.0))
                    self.assertAlmostEqual(self.pose()[0], chassis.x, places=4)

                    # Defense-in-depth: update() itself fails closed to 0.0 if
                    # drive_sample carries a non-finite velocity.
                    self.node.drive_sample = types.SimpleNamespace(
                        vx_mps=bad_vel.get("vx_mps", 1.0),
                        vy_mps=bad_vel.get("vy_mps", 0.5),
                        omega_radps=bad_vel.get("omega_radps", 0.2),
                    )
                    self.sim.step(DT)
                    e = self.estimate()
                    self.assertTrue(e.valid)
                    self.assertEqual(
                        (e.velocity_vx_mps, e.velocity_vy_mps,
                         e.velocity_omega_radps), (0.0, 0.0, 0.0))

    # REQ-CONTRACT-26
    def test_a_gap_shorter_than_the_timeout_holds_the_last_sample(self):
        """A whole-bus CAN silence at 2 m/s: the drivetrain keeps
        publishing every 5 ms, but with modules and yaw invalid and no
        sample time. Through 70 ms of such states, shorter than
        drivetrain_timeout_us (100 ms), every estimate stays valid with
        the last usable sample's pose, velocity and sample_time_ns, and
        nothing is integrated: no motion is invented. Once that sample is
        older than the timeout the estimate is invalid, the pose still
        held. The first usable state after the gap folds in its wheel
        travel in one step. Then the boundary rows: an estimator tick at
        which the held sample is exactly the timeout old publishes valid,
        one at which it is a nanosecond older publishes invalid."""
        gap = dict(sample_time_ns=0, modules_valid=False, yaw_valid=False)
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(backend)
                chassis.drive(2.0, 0.0, 0.0, 0.2, dt=DRIVETRAIN_DT)
                held_ns = self.sim.now_ns - round(DRIVETRAIN_DT * 1e9)
                held = (chassis.x, chassis.y, chassis.yaw)
                integrated = self.node.odometry_integrated_count
                for _ in range(14):  # 70 ms
                    chassis.publish(**gap)
                    self.sim.step(DRIVETRAIN_DT)
                    self.assertTrue(
                        self.estimate().valid,
                        f"{backend}: invalid with the held sample "
                        f"{(self.sim.now_ns - held_ns) / 1e6:.1f} ms old")
                e = self.estimate()
                self.assertEqual(e.sample_time_ns, held_ns)
                self.assertPoseHeld(held)
                self.assertEqual((e.velocity_vx_mps, e.velocity_vy_mps,
                                  e.velocity_omega_radps), (2.0, 0.0, 0.0))
                self.assertEqual(self.node.odometry_integrated_count,
                                 integrated)
                for _ in range(12):  # to 130 ms: past the timeout and a tick
                    chassis.publish(**gap)
                    self.sim.step(DRIVETRAIN_DT)
                e = self.estimate()
                self.assertFalse(e.valid)
                self.assertEqual(e.sample_time_ns, held_ns)
                self.assertPoseHeld(held)
                # The wheels kept turning through the gap.
                chassis.advance(2.0, 0.0, 0.0, dt=0.13)
                chassis.drive(2.0, 0.0, 0.0, DT)
                self.assertTrue(self.estimate().valid)
                self.assertPose((chassis.x, chassis.y, chassis.yaw))
                self.assertEqual(self.node.odometry_rejected_count, 0)
        # The boundary: an estimator tick at which the held sample is
        # exactly drivetrain_timeout_us old publishes valid, one at which it
        # is a nanosecond older publishes invalid (the closed-loop test's
        # stand-in, StandInValid, assumes this boundary).
        for backend in BACKENDS:
            for late_ns, valid in ((0, True), (1, False)):
                with self.subTest(backend=backend, late_ns=late_ns):
                    chassis = self.start(backend)
                    chassis.drive(1.0, 0.0, 0.0, 0.2)
                    chassis.advance(1.0, 0.0, 0.0)
                    held_ns = self.sim.now_ns - late_ns
                    chassis.publish(sample_time_ns=held_ns)
                    self.sim.step(DT)
                    # To the tick at which the sample is 100 ms (+ late_ns)
                    # old.
                    while self.sim.now_ns - held_ns < 100_000_000:
                        chassis.publish(**gap)
                        self.sim.step(DT)
                    e = self.estimate()
                    self.assertEqual(e.sample_time_ns, held_ns)
                    self.assertEqual(
                        e.valid, valid,
                        f"{backend}: the held sample "
                        f"{self.sim.now_ns - held_ns} ns old")

    # REQ-CONTRACT-26
    def test_a_catchup_gap_past_drivetrain_timeout_invalidates_the_estimate(self):
        """The drivetrain re-anchors wheel travel across gaps over
        kMaxBridgedGapNs (100 ms). A catch-up sample 70 ms or exactly 100 ms
        after the held sample keeps the estimate valid;
        one 105 ms or 115 ms after it invalidates the estimate on that tick
        even when a tick at 100 ms stayed valid and further 5 ms samples arrive
        in the same drain before update(), stays invalid if no newer sample
        follows, and recovers on the next continuous sample."""
        gap = dict(sample_time_ns=0, modules_valid=False, yaw_valid=False)
        for backend in BACKENDS:
            for gap_ms, expect_valid in ((70, True), (100, True),
                                         (105, False), (115, False)):
                with self.subTest(backend=backend, gap_ms=gap_ms):
                    chassis = self.start(backend)
                    chassis.drive(2.0, 0.0, 0.0, 0.2, dt=DRIVETRAIN_DT)
                    # Publish a usable sample right on the estimator's tick
                    # grid so a tick lands at held_ns + 100 ms (still valid).
                    chassis.advance(2.0, 0.0, 0.0, dt=DRIVETRAIN_DT)
                    held_ns = self.sim.now_ns
                    chassis.publish(sample_time_ns=held_ns)
                    self.sim.step(DRIVETRAIN_DT)
                    # Run invalid states across the silence until gap_ms - 5 ms.
                    elapsed_ms = 5
                    while elapsed_ms < gap_ms:
                        chassis.publish(**gap)
                        self.sim.step(DRIVETRAIN_DT)
                        elapsed_ms += 5
                        if elapsed_ms <= 100:
                            self.assertTrue(
                                self.estimate().valid,
                                f"{backend}: went invalid at {elapsed_ms} ms")
                    # Bus returns at held_ns + gap_ms; drivetrain keeps
                    # publishing every 5 ms through the next estimator tick
                    # (at 120 ms for 105/115 ms gaps, so 105 ms puts 105, 110,
                    # and 115 ms into the same drain before update()).
                    while True:
                        chassis.advance(2.0, 0.0, 0.0, dt=DRIVETRAIN_DT)
                        chassis.publish(sample_time_ns=self.sim.now_ns)
                        self.sim.step(DRIVETRAIN_DT)
                        if (self.sim.now_ns - held_ns) % 20_000_000 == 0:
                            break
                    e = self.estimate()
                    self.assertEqual(
                        e.valid, expect_valid,
                        f"{backend}: gap {gap_ms} ms valid={e.valid}")
                    self.assertEqual(self.node.odometry_rejected_count, 0)
                    if not expect_valid:
                        self.assertEqual(
                            (e.velocity_vx_mps, e.velocity_vy_mps,
                             e.velocity_omega_radps), (0.0, 0.0, 0.0))
                        # Without a newer usable sample, the next tick must not
                        # revive validity from the post-gap sample.
                        chassis.publish(**gap)
                        self.sim.step(DT)
                        self.assertFalse(self.estimate().valid)
                        # Fresh continuous samples restore validity cleanly.
                        chassis.drive(2.0, 0.0, 0.0, DT, dt=DRIVETRAIN_DT)
                        self.assertTrue(self.estimate().valid)

    def test_only_the_listed_cameras_are_used(self):
        for backend in BACKENDS:
            for cameras in (("front_camera", "back_camera"), ()):
                with self.subTest(backend=backend, cameras=cameras):
                    chassis = self.start(backend, cameras=cameras)
                    chassis.drive(1.0, 0.0, 0.0, 0.4)
                    for camera in ("side_camera", "back_camera",
                                   "front_camera"):
                        self.observe(camera, x=chassis.x + 0.3)
                        chassis.hold(DT)
                    self.assertEqual(self.counts(), (len(cameras), 0))

    def test_module_offsets_come_from_the_drivetrain_geometry(self):
        modules = ((-0.25, 0.35), (-0.25, -0.35), (0.4, 0.35), (0.4, -0.35))
        seen = []

        class Reader:
            def __init__(self, node):
                seen.extend(estimator._module_offsets(node))

        sim = Sim.from_toml(robot_toml("kalman", modules=modules))
        sim.add(Reader, "pose_estimator")
        self.assertEqual(seen, list(modules))

    # REQ-CONTRACT-18
    def test_bad_parameter_fails_construction(self):
        """Each row: the key the error must name, and the config."""
        cases = [
            ("backend", robot_toml("particle_filter")),
            ("alliance_flip",
             robot_toml("kalman", extra='alliance_flip = "diagonal"')),
            ("backend", robot_toml("kalman").replace(
                'backend = "kalman"', "")),
            ("max_observation_age_us",
             robot_toml("kalman", max_observation_age_us=2_000_000)),
            ("geometry", robot_toml("kalman", modules=MODULES[:3])),
            ("geometry.modules[0]",
             robot_toml("kalman", modules=(("nan", 0.3),) + MODULES[1:])),
            ("cameras", robot_toml("kalman").replace(
                'cameras = ["front_camera", "back_camera"]', "cameras = [1]")),
            ("cameras", robot_toml("kalman").replace(
                'cameras = ["front_camera", "back_camera"]', "")),
            ("kalman.state_std_x_m",
             robot_toml("kalman", extra="kalman.state_std_x_m = 0.0")),
            ("factor_graph.odometry_std_yaw_rad",
             robot_toml("factor_graph",
                        extra="factor_graph.odometry_std_yaw_rad = -1.0")),
            # No stand-in: the estimator's own period is another number.
            ("period_us", robot_toml("factor_graph").replace(
                "[subsystems.drivetrain]\nperiod_us = 5000\n",
                "[subsystems.drivetrain]\n")),
        ]
        for axis in ("x_m", "y_m", "yaw_rad"):
            key = f"factor_graph.prior_std_{axis}"
            cases.append((key, robot_toml("factor_graph",
                                          extra=f"{key} = 0.0")))
        for key in ("initial_x_m", "initial_y_m", "initial_yaw_rad",
                    "max_innovation_m"):
            cases.append((key, robot_toml("kalman", extra=f"{key} = nan")))
        for value in ("0.0", "-0.1", "nan", "inf"):
            cases.append(("max_yaw_innovation_rad", robot_toml(
                "kalman", extra=f"max_yaw_innovation_rad = {value}")))
        cases.extend([
            ("field", robot_toml("kalman", field="")),
            ("max_observation_age_us", robot_toml("kalman", max_observation_age_us="true")),
            ("initial_x_m", robot_toml("kalman", extra="initial_x_m = true")),
            ("max_innovation_m", robot_toml("kalman", extra="max_innovation_m = true")),
            ("geometry.modules[0]", robot_toml("kalman", modules=(("true", 0.3),) + MODULES[1:])),
        ])
        for key, toml in cases:
            with self.subTest(key=key, config=toml):
                sim = Sim.from_toml(toml)
                with self.assertRaises(Exception) as raised:
                    sim.add(estimator.PoseEstimator, "pose_estimator")
                self.assertIn(key, str(raised.exception))
        # The framework parser already rejects a boolean drivetrain period_us;
        # test both config loading and the estimator's own guard.
        bool_period_toml = robot_toml("factor_graph").replace(
            "[subsystems.drivetrain]\nperiod_us = 5000\n",
            "[subsystems.drivetrain]\nperiod_us = true\n")
        with self.assertRaises(Exception) as raised:
            Sim.from_toml(bool_period_toml)
        self.assertIn("period_us", str(raised.exception))
        fake_node = type("Node", (), {"param_of": staticmethod(lambda *_: True)})()
        with self.assertRaises(ValueError) as raised:
            estimator._drivetrain_period_s(fake_node)
        self.assertIn("period_us", str(raised.exception))

    # REQ-CONTRACT-26
    # REQ-DEV-14
    def test_mirror_alliance_flip_reflects_red_seed_and_preserves_push(self):
        """With alliance_flip = 'mirror', Red reflects (L - x, y, pi - yaw)
        across x = L / 2 while keeping subsequent robot-frame motion/gyro."""
        seed = (2.0, 3.0, 0.5)
        red = (FIELD_LENGTH_M - seed[0], seed[1], math.pi - seed[2])
        push = 0.2
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                chassis = self.start(
                    backend, alliance=talos.Alliance.RED,
                    extra=(f'alliance_flip = "mirror"\n'
                           f"initial_x_m = {seed[0]}\n"
                           f"initial_y_m = {seed[1]}\n"
                           f"initial_yaw_rad = {seed[2]}"))
                chassis.hold(2 * DT)
                self.assertTrue(self.estimate().localized)
                self.assertPose(red)
                # Robot drives forward + turns CCW; mirror must preserve both.
                chassis.drive(1.0, 0.0, 0.0, push)
                self.assertPose((red[0] + push * math.cos(red[2]),
                                 red[1] + push * math.sin(red[2]), red[2]))
                chassis.drive(0.0, 0.0, 1.0, 0.2)
                self.assertAlmostEqual(
                    math.remainder(self.pose()[2] - (red[2] + 0.2),
                                   2 * math.pi),
                    0.0, delta=1e-3)

    # REQ-CONTRACT-26
    # REQ-DEV-14
    def test_runtime_pose_seed_applies_only_while_disabled_and_finite(self):
        """Runtime PoseSeed re-seeds while disabled (with or without
        alliance_flip, under rotate or mirror, and across multi-start switches),
        ignores non-finite values, and never fires while enabled or detached."""
        for backend in BACKENDS:
            for flip_mode in ("rotate", "mirror"):
                with self.subTest(backend=backend, flip_mode=flip_mode):
                    chassis = self.start(
                        backend, alliance=talos.Alliance.RED,
                        extra=f'alliance_flip = "{flip_mode}"')
                    # Push away from origin before seeding; runtime seed must
                    # replace current pose rather than replay pre-seed motion.
                    chassis.drive(1.0, 0.0, 0.0, 0.4)

                    # 1. Disabled runtime seed with alliance_flip=True on Red.
                    s1 = (2.5, 6.0, 0.4)
                    expected_s1 = (
                        (FIELD_LENGTH_M - s1[0], s1[1], math.pi - s1[2])
                        if flip_mode == "mirror"
                        else (FIELD_LENGTH_M - s1[0], FIELD_WIDTH_M - s1[1],
                              s1[2] + math.pi))
                    self.send_seed(*s1, alliance_flip=True)
                    chassis.hold(2 * DT)
                    self.assertTrue(self.estimate().localized)
                    self.assertPose(expected_s1)

                    # 2. Disabled runtime seed with alliance_flip=False applies
                    # exact coordinates even on Red.
                    s2 = (11.5, 2.25, -0.75)
                    self.send_seed(*s2, alliance_flip=False)
                    chassis.hold(2 * DT)
                    self.assertPose(s2)

                    # 3. Non-finite seeds fail closed and leave pose untouched.
                    for bad in ((math.nan, 1.0, 0.0), (1.0, math.inf, 0.0),
                                (1.0, 1.0, -math.inf)):
                        self.send_seed(*bad, alliance_flip=True)
                        chassis.hold(2 * DT)
                        self.assertPose(s2)

                    # 4. Enabled: PoseSeed must be ignored and never buffered.
                    self.hw.set_driver_station(enabled=True, teleop=True,
                                               alliance=talos.Alliance.RED)
                    chassis.hold(DT)
                    self.send_seed(1.0, 1.0, 0.0, alliance_flip=False)
                    chassis.hold(2 * DT)
                    self.assertPose(s2)
                    # Disabling afterward must not apply the ignored seed.
                    self.hw.set_driver_station(enabled=False, teleop=True,
                                               alliance=talos.Alliance.RED)
                    chassis.hold(2 * DT)
                    self.assertPose(s2)

                    # 5. Re-seeding while disabled AFTER an enable cycle works.
                    s3 = (3.0, 1.5, 0.2)
                    self.send_seed(*s3, alliance_flip=False)
                    chassis.hold(2 * DT)
                    self.assertPose(s3)

                    # 6. Disconnected DS refuses PoseSeed fail-closed.
                    self.hw.stop_driver_station()
                    self.sim.step(0.2)
                    self.send_seed(7.0, 4.0, 0.0, alliance_flip=False)
                    chassis.hold(2 * DT)
                    self.assertPose(s3)


if __name__ == "__main__":
    unittest.main()
