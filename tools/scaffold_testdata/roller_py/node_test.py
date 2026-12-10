"""Node tests: the class on talos.testing.Sim.

RollerPyTest is the node test matrix (tools/check_node_matrix.py in the talos
repository): the case names are the matrix's, which talos's
//tools:check_node_matrix looks for.
"""

import os
import unittest

import talos
from roller_py import topics
from roller_py.RollerPyCommand import RollerPyCommand
from roller_py.RollerPyPhase import RollerPyPhase
from roller_py.RollerPyState import RollerPyState
from roller_py.RollerPyTarget import RollerPyTarget
from talos.testing import Sim, SimHardware

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "testdata", "robot.toml")
node_py = talos.load(os.path.join(HERE, "roller_py.py"))


class RollerPyTest(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(CONFIG)
        self.sim.add(node_py.RollerPy, "roller_py")
        self.hw = SimHardware(self.sim)
        self.set_piece(False)

    def teleop(self, enabled=True):
        """Robot enabled (or not) in teleop: the default policy reads the
        teleop lane. Steps so the mode is current before any lane."""
        self.hw.enable(enabled)
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.01)

    def set_piece(self, present):
        self.hw.set_digital_input("roller_py", "roller_py_sensor", present)

    def send(self, command, source="teleop", mode_since_us=None):
        """One target on a lane, stamped like a producer that has drained
        the newest Driver Station packet, or with `mode_since_us`."""
        self.sim.publish_target(RollerPyTarget, "roller_py", source,
                                mode_since_us=mode_since_us,
                                command=command)

    def hold(self, command, seconds, source="teleop"):
        """Republishes a lane every 20 ms, as a producer does."""
        for _ in range(round(seconds / 0.02)):
            self.send(command, source)
            self.sim.step(0.02)

    def mode(self):
        """What the node asked for (the flush sends neutral for an unset
        motor)."""
        return self.hw.motor_request("roller_py", "roller_py").mode

    def applied(self):
        """What the gateway applies, after its enable and expiry gates."""
        return self.hw.applied_motor("roller_py", "roller_py").mode

    def state(self):
        return self.sim.latest(RollerPyState, topics.STATE)

    # REQ-SAFE-07, REQ-SAFE-38
    def test_drives_at_a_live_lane(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.06)
        applied = self.hw.applied_motor("roller_py", "roller_py")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 6.0)
        state = self.state()
        self.assertTrue(state.enabled)
        self.assertFalse(state.piece_present)
        self.assertTrue(state.sensor_connected)
        self.assertEqual(state.phase, RollerPyPhase.INTAKING)
        self.assertEqual(state.output_v, 6.0)

        self.set_piece(True)
        self.hold(RollerPyCommand.INTAKE, 0.04)
        applied = self.hw.applied_motor("roller_py", "roller_py")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 1.0)
        state = self.state()
        self.assertTrue(state.enabled)
        self.assertTrue(state.piece_present)
        self.assertEqual(state.phase, RollerPyPhase.HOLDING)

        self.hold(RollerPyCommand.EJECT, 0.04)
        applied = self.hw.applied_motor("roller_py", "roller_py")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, -8.0)
        self.assertEqual(self.state().phase, RollerPyPhase.EJECTING)

        self.set_piece(False)
        self.hold(RollerPyCommand.EJECT, 0.10)  # past eject_us (100 ms)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().phase, RollerPyPhase.IDLE)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 2, `state` still published
    # with `enabled` false while disabled.
    def test_disabled_robot_goes_neutral(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.applied(), talos.Mode.VOLTAGE)
        self.hw.enable(False)
        self.hold(RollerPyCommand.INTAKE, 0.06)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)  # state keeps publishing

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 3, stale lane goes neutral.
    def test_stale_lane_goes_neutral(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.sim.step(0.15)  # past command_timeout_us
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.
    def test_released_lane_goes_neutral(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.sim.release_target(RollerPyTarget, "roller_py", "teleop")
        self.sim.step(0.04)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 5, never-sent lane stays
    # neutral.
    def test_never_sent_goes_neutral(self):
        self.teleop()
        self.sim.step(0.06)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 6, Driver Station loss goes
    # neutral.
    def test_driver_station_loss_goes_neutral(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hw.stop_driver_station()
        self.hold(RollerPyCommand.INTAKE, 0.16)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38, REQ-SAFE-46: intaking stays neutral while
    # the piece sensor is disconnected and reports sensor_connected False.
    def test_disconnected_feedback_goes_neutral(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.assertTrue(self.state().sensor_connected)
        self.hw.set_connected("roller_py", "roller_py_sensor", False)
        self.hold(RollerPyCommand.INTAKE, 0.04)
        # The neighbor's motor keeps the robot enabled (testdata/robot.toml),
        # so the roller's own sensor-validity gate is what stops intaking.
        self.assertTrue(talos.robot_enabled(self.sim.node("roller_py")))
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        state = self.state()
        self.assertFalse(state.sensor_connected)
        self.assertFalse(state.enabled)

    # matrix: n/a 8 (command is an enum; no numeric demand to be non-finite)
    # matrix: n/a 9 (RollerWithSensor parameters, tested in talos)
    # Once this node calls node.param(...), replace n/a 9 above with a
    # test_bad_parameter_fails_construction test.

    # REQ-SAFE-07: matrix case 10, only the current mode's lane drives the
    # node.
    def test_other_modes_lane_is_ignored(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04, source="auto")
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.sim.release_target(RollerPyTarget, "roller_py", "auto")
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hw.set_driver_station(enabled=True, autonomous=True)
        self.sim.step(0.02)
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.hold(RollerPyCommand.INTAKE, 0.04, source="auto")
        request = self.hw.motor_request("roller_py", "roller_py")
        self.assertEqual(request.mode, talos.Mode.VOLTAGE)
        self.assertEqual(request.demand, 6.0)

    # Matrix case 11: the node drives again on a target of the current
    # generation (REQ-SAFE-09 in talOS/devices/target_test.cc, REQ-SAFE-41).
    def test_earlier_generation_target_is_ignored(self):
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        before = self.sim.driver_station_generation
        self.hw.set_driver_station(teleop=True)  # disabled
        self.sim.step(0.04)
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.02)
        self.assertNotEqual(self.sim.driver_station_generation, before)
        self.send(RollerPyCommand.INTAKE, mode_since_us=before)
        self.sim.step(0.02)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.send(RollerPyCommand.INTAKE)
        self.sim.step(0.02)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)

    # REQ-SAFE-38: feeding a held piece drives feed_v for feed_us, then idles.
    def test_feeds_a_held_piece(self):
        self.set_piece(True)
        self.teleop()
        self.hold(RollerPyCommand.INTAKE, 0.04)
        self.assertEqual(self.state().phase, RollerPyPhase.HOLDING)
        self.hold(RollerPyCommand.FEED, 0.04)
        applied = self.hw.applied_motor("roller_py", "roller_py")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 10.0)
        self.assertEqual(self.state().phase, RollerPyPhase.FEEDING)

        self.set_piece(False)
        self.hold(RollerPyCommand.FEED, 0.10)  # past feed_us (100 ms)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().phase, RollerPyPhase.IDLE)

    # matrix: n/a 12 (a Python tick allocates in the interpreter)


if __name__ == "__main__":
    unittest.main()
