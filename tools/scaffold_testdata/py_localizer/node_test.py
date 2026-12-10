"""Node tests: the class on talos.testing.Sim.

PyLocalizerTest is the node test matrix for an observer
(tools/check_node_matrix.py in the talos repository): the case names are the
matrix's, which talos's //tools:check_node_matrix looks for.
"""

import math
import os
import unittest

import talos
from geometry.PoseEstimate import PoseEstimate
from geometry.PoseObservation import PoseObservation
from py_localizer import topics
from talos.testing import Sim, SimHardware

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "testdata", "robot.toml")
node_py = talos.load(os.path.join(HERE, "py_localizer.py"))


class PyLocalizerTest(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(CONFIG)
        self.sim.add(node_py.PyLocalizer, "py_localizer")
        self.hw = SimHardware(self.sim)

    def observe(self, camera, x, y, valid=True, std_m=0.1):
        """A camera's observation of (x, y), taken now."""
        self.sim.publish(
            PoseObservation, f"/{camera}/state",
            sample_time_ns=self.sim.now_ns, pose_x_m=x, pose_y_m=y,
            pose_yaw_rad=0.5, x_std_m=std_m, y_std_m=std_m, yaw_std_rad=0.05,
            tag_count=2, valid=valid)

    def state(self):
        return self.sim.latest(PoseEstimate, topics.STATE)

    def test_publishes_from_a_live_input(self):
        self.sim.step(0.02)
        self.observe("front_camera", 1.0, 2.0)
        self.sim.step(0.04)
        state = self.state()
        self.assertTrue(state.valid)
        self.assertEqual((state.pose_x_m, state.pose_y_m), (1.0, 2.0))
        self.assertEqual(state.observation_accepted_count, 1)  # counted once

    def test_estimates_while_the_robot_is_disabled(self):
        self.hw.enable(False)  # nothing here is actuation-gated
        self.sim.step(0.02)
        self.observe("back_camera", 3.0, 1.0)
        self.sim.step(0.04)
        self.assertTrue(self.state().valid)
        self.assertEqual(self.state().pose_x_m, 3.0)

    # REQ-CONTRACT-25
    def test_stale_input_clears_validity(self):
        self.sim.step(0.02)
        self.observe("front_camera", 1.0, 2.0)
        self.sim.step(0.04)
        self.assertTrue(self.state().valid)
        self.sim.step(0.6)  # past observation_timeout_us
        self.assertFalse(self.state().valid)
        self.assertEqual(self.state().pose_x_m, 1.0)

    def test_rejects_unusable_observations(self):
        self.sim.step(0.02)
        self.observe("front_camera", 1.0, 2.0, valid=False)
        self.sim.step(0.04)
        self.observe("front_camera", 1.0, 2.0, std_m=math.nan)
        self.sim.step(0.04)
        state = self.state()
        self.assertFalse(state.valid)
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (0, 2))

    def test_reads_only_the_listed_cameras(self):
        self.sim.step(0.02)
        self.observe("side_camera", 1.0, 2.0)  # not in `cameras`
        self.sim.step(0.04)
        self.assertFalse(self.state().valid)
        self.assertEqual(self.state().observation_accepted_count, 0)

    def test_counts_every_observation_between_ticks(self):
        self.sim.step(0.02)
        self.observe("front_camera", 1.0, 2.0)
        self.observe("front_camera", 1.0, 2.0, valid=False)
        self.observe("front_camera", 1.5, 2.0)
        self.sim.step(0.04)
        state = self.state()
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (2, 1))

    # REQ-DEV-01
    def test_follows_the_most_certain_observation(self):
        # It follows the tick's most certain observation, from whichever
        # camera: the certain one comes first in one tick and last in the
        # next.
        self.sim.step(0.02)
        self.observe("front_camera", 1.0, 2.0, std_m=0.5)
        self.observe("back_camera", 3.0, 4.0, std_m=0.05)
        self.sim.step(0.04)
        self.assertEqual((self.state().pose_x_m, self.state().pose_y_m),
                         (3.0, 4.0))
        self.observe("front_camera", 5.0, 6.0, std_m=0.05)
        self.observe("back_camera", 7.0, 8.0, std_m=0.5)
        self.sim.step(0.04)
        self.assertEqual((self.state().pose_x_m, self.state().pose_y_m),
                         (5.0, 6.0))

    # REQ-DEV-01
    def test_full_queue_drops_the_oldest(self):
        # A full queue keeps the newest MAX_PENDING_OBSERVATIONS (64) and
        # counts the dropped oldest as rejected. The first observation is
        # the most certain of all, so following it would show it was kept;
        # the rest grow more certain, so the node follows the newest.
        self.assertEqual(node_py.MAX_PENDING_OBSERVATIONS, 64)
        self.sim.step(0.02)
        self.observe("front_camera", 0.0, 0.0, std_m=0.001)
        for i in range(1, 65):
            self.observe("front_camera", float(i), 0.0, std_m=1.0 / i)
        self.sim.step(0.04)
        state = self.state()
        self.assertEqual(state.pose_x_m, 64.0)
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (64, 1))

    # REQ-CONTRACT-18
    def test_bad_parameter_fails_construction(self):
        for key, settings in (
                ("cameras", "observation_timeout_us = 500000"),
                ("cameras", "cameras = 3"),
                ("observation_timeout_us",
                 'cameras = ["front_camera"]\nobservation_timeout_us = 0')):
            with self.subTest(settings=settings):
                sim = Sim.from_toml(
                    "[robot]\nperiod_us = 20000\n"
                    "command_timeout_us = 100000\n"
                    f"[subsystems.py_localizer]\n{settings}\n"
                    "[subsystems.chassis.motors.chassis_motor]\n"
                    'type = "TalonFX"\ncan_id = 1\n')
                with self.assertRaisesRegex((ValueError, talos.TalosError),
                                            key):
                    sim.add(node_py.PyLocalizer, "py_localizer")

    # matrix: n/a 12 (a Python tick allocates in the interpreter)


if __name__ == "__main__":
    unittest.main()
