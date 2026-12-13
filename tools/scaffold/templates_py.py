"""Python mechanism BUILD, node, and unittest templates."""

PY_BUILD = """\
load("@rules_python//python:defs.bzl", "py_test")
load("@TALOS@//talOS/build:contract.bzl", "talos_messages", "talos_py_node")

@MESSAGES@
talos_py_node(
    name = "node",
    class_name = "@PASCAL@",
    main = "@NAME@.py",
    node_name = "@NAME@",
    deps = @NODE_DEPS@,
)

py_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.py"],
    data = @DATA@,
    legacy_create_init = False,
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = @TEST_DEPS@,
)
"""

PY_NODE = '''\
"""@PASCAL@: one motor driven at the velocity its target asks for.

Every tick the @NAME@ drives the motor at the target's velocity while a lane
of its target policy is live (robot enabled, lane active and fresh), the motor
is connected and the demand is finite, and reports what it did on
/@NAME@/state. Gains live in the robot config ([motors.@NAME@_motor] slot0);
the motor controller closes the velocity loop onboard. For at_speed readiness
or spin-down limiting, see talOS/mechanisms/velocity_mechanism.h.

Nothing asks yet. A teleop or autonomous producer writes its own lane,
/@NAME@/target/<source>, with talos.TargetLane; talos.Target picks the live
lane by the policy in [robot.targets] or the subsystem's [targets].
"""

import math

import talos
from @NAME@ import topics
from @NAME@.@PASCAL@State import @PASCAL@State
from @NAME@.@PASCAL@Target import @PASCAL@Target


class @PASCAL@:
    def __init__(self, node):
        self.motor = talos.Motor(node, "@NAME@_motor")
        self.target = talos.Target(node, @PASCAL@Target)
        self.state = node.publish(@PASCAL@State, topics.STATE)

    def update(self):
        t = self.target.get()  # None: disabled, stale or released
        drive = (t is not None and self.motor.connected
                 and math.isfinite(t.velocity_rps))
        if drive:
            # Otherwise nothing is set and the flush sends neutral.
            self.motor.set_velocity(t.velocity_rps)
        self.state.send(enabled=drive, velocity_rps=self.motor.velocity,
                        connected=self.motor.connected)
'''

# The first paragraphs of a position node's docstring, both kinds.
PY_POSITION_DOC = '''\
"""@PASCAL@: drives the mechanism to the position its target asks for.

Reports what it did on /@NAME@/state. Producers write lanes
/@NAME@/target/<source> with talos.TargetLane; the policy comes from
[robot.targets] or the subsystem's [targets].

'''

PY_POSITION_NODE = PY_POSITION_DOC + '''\
The control is a talos.mechanisms.PositionMechanism (the C++
talos::mechanisms::PositionMechanism), configured by the subsystem file: the
motor [motors.@NAME@] and the parameter table [@NAME@] (keys and units in
the talos repository's talOS/mechanisms/position_mechanism.h). It runs Motion
Magic to the goal, clamped to min_rot..max_rot, and homes on the switch
@NAME@_home: positions count from that switch, not from where the motor powered
on.
Until the switch has zeroed the motor, and again after a motor reset or a
RoboRIO reboot drops that zero, a live goal drives toward the switch at
homing_v instead. A homing timeout, a homing push that does not move, or the
switch reading closed well into the travel (stuck) latches FAILED, neutral,
until the Driver Station reports disabled.
"""

import talos
@FROM_IMPORTS@


class @PASCAL@:
    def __init__(self, node):
        # A helper, not a requirement: it homes, clamps goals to the travel
        # and latches faults. The node may drive its talos.Motor directly
        # instead (or scaffold with --type position --raw; docs/BRINGUP.md).
        self.mechanism = PositionMechanism(node, "@NAME@")
        self.target = talos.Target(node, @PASCAL@Target)
        self.state = node.publish(@PASCAL@State, topics.STATE)

    def update(self):
        # The mechanism drives only on this tick's request. Without a live
        # target (disabled, stale, released, another mode's lane) stop(): the
        # motor goes neutral rather than holding an old goal.
        t = self.target.get()
        if t is not None:
            self.mechanism.set_goal(t.position_rot)  # homes first
        else:
            self.mechanism.stop()
        self.mechanism.update()
        m = self.mechanism
        if m.phase == PositionPhase.FAULTED:
            homing = @PASCAL@Homing.FAILED
        elif m.homed:
            homing = @PASCAL@Homing.HOMED
        else:
            homing = @PASCAL@Homing.HOMING
        self.state.send(enabled=m.driving, position_rot=m.position_rot,
                        connected=m.connected, at_goal=m.at_goal,
                        homing=homing)
'''

# --type position --raw in Python: CC_POSITION_RAW_HEADER's control, line for
# line.
PY_POSITION_RAW_NODE = PY_POSITION_DOC + '''\
Every line of the control is here, in this file: it homes on the switch
@NAME@_home, then runs Motion Magic inside a fixed travel.
Positions count from that switch, not from where the motor powered on. Until
the switch has zeroed the motor, and again after a motor reset or a RoboRIO
reboot drops that zero, a live goal pushes toward the switch at HOMING_VOLTS
instead. A push that runs past its bound, or the switch still reading closed
after the first move off it, latches FAILED, neutral, until the Driver
Station reports disabled. docs/BRINGUP.md in the talos repository covers
bring-up and safety checks for the mechanism.
"""

import math

import talos
@FROM_IMPORTS@

# PLACEHOLDER values, sized for the simulation new_subsystem's `Next:`
# describes. Set each for your mechanism before the robot drives it.
#
# Travel above the switch, in rotations: goals clamp to 0..MAX_ROT. Measure
# it on the mechanism.
MAX_ROT = 2.0
# The homing push, in volts; negative drives toward the switch. Keep it low:
# with the motor's stator_limit_a it bounds how hard the push meets the stop.
# Check its direction before the first enable.
HOMING_VOLTS = -0.5
# The push bound, in ticks of the subsystem's period_us: time a push across
# the full travel at HOMING_VOLTS and allow about twice that. 50 ticks is 1 s
# at period_us = 20000.
MAX_PUSH_TICKS = 50
# The switch must read open by here after each zero, in rotations: the
# distance from the zero at which it reliably opens, plus a little. Keep it
# small: from a wrong zero the mechanism can still move this far.
HOME_MARGIN_ROT = 0.15
# Within this of the goal, /@NAME@/state reports at_goal.
TOLERANCE_ROT = 0.05
# Slower than this the motor is at rest, and the switch may zero it.
REST_RPS = 0.05


class @PASCAL@:
    def __init__(self, node):
        self.motor = talos.Motor(node, "@NAME@")
        self.home = talos.DigitalInput(node, "@NAME@_home")
        self.ds = talos.DriverStation(node)
        self.target = talos.Target(node, @PASCAL@Target)
        self.state = node.publish(@PASCAL@State, topics.STATE)
        self.failed = False
        self.left_switch = False
        self.push_ticks = 0

    def update(self):
        motor = self.motor
        # The switch reads False when closed, True when open.
        home_connected = self.home.connected
        on_switch = home_connected and not self.home.value
        off_switch = home_connected and self.home.value
        # Zero on the switch once the motor is at rest, so the first move
        # does not start at homing speed.
        if (not motor.zeroed and on_switch
                and abs(motor.velocity) < REST_RPS):
            motor.rezero(0.0)
        zeroed = motor.zeroed
        if zeroed:
            self.push_ticks = 0  # homed: a later re-home pushes from zero
            if off_switch:
                self.left_switch = True
        else:
            self.left_switch = False  # a dropped zero homes and checks again
        # Only a Driver Station that reports disabled clears a failure: not a
        # release, a stale lane or a feedback blip, any of which would
        # otherwise start another push into the stop.
        if self.ds.connected and not self.ds.enabled:
            self.failed = False
            self.push_ticks = 0
        # Still closed after the first move off it: the switch is stuck, or
        # the zero is wrong. Stop before the move reaches HOME_MARGIN_ROT.
        if (zeroed and not self.left_switch
                and motor.position > HOME_MARGIN_ROT - TOLERANCE_ROT):
            self.failed = True
        t = self.target.get()  # None: disabled, stale or released
        connected = motor.connected
        live = (t is not None and connected
                and math.isfinite(t.position_rot) and not self.failed)
        drove = False
        goal = 0.0
        if live and zeroed:
            # Until the switch has opened, no farther than HOME_MARGIN_ROT.
            top = MAX_ROT if self.left_switch else HOME_MARGIN_ROT
            goal = min(max(t.position_rot, 0.0), top)
            motor.set_motion_magic(goal)
            drove = True
        elif live and not on_switch:
            # The push is bounded: a switch that never closes (a cut wire
            # reads open) would otherwise push into the stop while the
            # button is held. The bound counts every push since the last
            # zero or disable, so releasing and pressing again does not
            # start a new one.
            self.push_ticks += 1
            if self.push_ticks > MAX_PUSH_TICKS:
                # Pushed long enough to cross the travel: no switch.
                self.failed = True
            else:
                motor.set_voltage(HOMING_VOLTS)  # toward the switch
                drove = True
        # Otherwise nothing is set and the flush sends neutral.
        position = motor.position
        at_goal = drove and zeroed and abs(position - goal) < TOLERANCE_ROT
        if self.failed:
            homing = @PASCAL@Homing.FAILED
        elif zeroed:
            homing = @PASCAL@Homing.HOMED
        else:
            homing = @PASCAL@Homing.HOMING
        self.state.send(enabled=drove, position_rot=position,
                        connected=connected, at_goal=at_goal, homing=homing)
'''

# Fragments of every node_test.py (PY_TEST, PY_ESTIMATOR_TEST): its imports
# from `os` on, through setUp's SimHardware, and its end.
PY_TEST_SETUP = '''\
import os
import unittest

import talos
@FROM_IMPORTS@

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "testdata", "robot.toml")
node_py = talos.load(os.path.join(HERE, "@NAME@.py"))


class @PASCAL@Test(unittest.TestCase):
    def setUp(self):
        self.sim = Sim(CONFIG)
        self.sim.add(node_py.@PASCAL@, "@NAME@")
        self.hw = SimHardware(self.sim)
'''

PY_TEST_END = '''\
    # matrix: n/a 12 (a Python tick allocates in the interpreter)


if __name__ == "__main__":
    unittest.main()
'''


def _py_scalar_drives_test(motor_name, active_mode, state_field,
                           state_expected, demand="30.0", pre_hold=""):
    return f"""\
    # REQ-SAFE-07
    def test_drives_at_a_live_lane(self):
        self.teleop()
{pre_hold}        self.hold({demand}, 0.06)
        request = self.hw.applied_motor("@NAME@", "{motor_name}")
        self.assertEqual(request.mode, {active_mode})
        self.assertEqual(request.demand, {demand})
        state = self.state()
        self.assertTrue(state.enabled)
        self.assertEqual(state.{state_field}, {state_expected})
        self.assertTrue(state.connected)
"""


def _py_scalar_cases_8_9(active_mode, state_field, case_9):
    return f"""\
    # REQ-SAFE-04: NaN and either infinity, each sent while driving, go
    # neutral. The flush neutralizes a non-finite demand of any node, so
    # `enabled` false is what shows this node refused it (a check for NaN
    # alone would not), and the state it publishes stays finite.
    def test_non_finite_demand_goes_neutral(self):
        self.teleop()
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(demand=bad):
                self.hold(30.0, 0.04)
                # Driving before the bad demand.
                self.assertEqual(self.applied(), {active_mode})
                self.hold(bad, 0.04)
                self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
                self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
                state = self.state()
                self.assertFalse(state.enabled)
                self.assertTrue(math.isfinite(state.{state_field}))

{case_9}"""


_PY_NO_PARAMS_CASE_9 = """\
    # matrix: n/a 9 (the @NAME@ reads no parameters)
    # Once this node calls node.param(...), replace the line above with a
    # test_bad_parameter_fails_construction test.
"""

_PY_VELOCITY_DRIVES_TEST = _py_scalar_drives_test(
    "@NAME@_motor", "talos.Mode.VELOCITY", "velocity_rps", "12.5")
_PY_VELOCITY_CASES_8_9 = _py_scalar_cases_8_9(
    "talos.Mode.VELOCITY", "velocity_rps", _PY_NO_PARAMS_CASE_9)

_PY_DEFAULT_COMMENTS = {
    2: "    # REQ-CONTRACT-25: matrix case 2, `state` still published with\n"
       "    # `enabled` false while disabled. The neutral request is the\n"
       "    # devices flush's (REQ-SAFE-02, proved in talOS/devices), not this\n"
       "    # node's evidence.",
    3: "    # REQ-CONTRACT-25: matrix case 3, the node's `state` still published,\n"
       "    # `enabled` false, once its lane is stale. The neutral request is the\n"
       "    # devices flush's (Target::get returns no target: REQ-SAFE-41, proved in\n"
       "    # talOS/devices), not this node's evidence.",
    4: "    # REQ-CONTRACT-25: matrix case 4, the node's `state` still published,\n"
       "    # `enabled` false, once its lane is released. The neutral request is the\n"
       "    # devices flush's (Target::get returns no target: REQ-SAFE-41, proved in\n"
       "    # talOS/devices), not this node's evidence.",
    5: "    # REQ-CONTRACT-25: matrix case 5, the node's `state` published, `enabled`\n"
       "    # false, while no target was ever sent. The neutral request is the devices\n"
       "    # flush's (Target::get returns no target: REQ-SAFE-41, proved in\n"
       "    # talOS/devices), not this node's evidence.",
    6: "    # REQ-CONTRACT-25: matrix case 6, the node's `state` still published,\n"
       "    # `enabled` false, once the Driver Station view is stale. The neutral\n"
       "    # request is the devices flush's (Target::get returns no target:\n"
       "    # REQ-SAFE-41, proved in talOS/devices), not this node's evidence.",
    7: "    # REQ-CONTRACT-25",
    10: "    # REQ-SAFE-07: matrix case 10, the current mode's lane drives the node end\n"
        "    # to end through its Target; the other mode's lane going neutral is the\n"
        "    # flush's (REQ-SAFE-41).",
    11: "    # Matrix case 11: the node drives again on a target of the current\n"
        "    # generation. Refusing the earlier one is Target's and the\n"
        "    # flush's (REQ-SAFE-09 in talOS/devices/target_test.cc, and REQ-SAFE-41).",
}


def build_py_actuator_test(
    *,
    setup_head=None,
    setup_extra='self.hw.set_motor("@NAME@", "@NAME@_motor", 0.0, 12.5)',
    teleop_step="        self.sim.step(0.01)\n",
    send_arg=("demand", "velocity_rps"),
    motor_name="@NAME@_motor",
    active_mode="talos.Mode.VELOCITY",
    cmd="30.0",
    auto_cmd="20.0",
    auto_demand="20.0",
    drives_test=_PY_VELOCITY_DRIVES_TEST,
    cases_8_9=_PY_VELOCITY_CASES_8_9,
    comments=None,
    feedback_device="@NAME@_motor",
    feedback_field="connected",
    feedback_gate_comment="        # The neighbor's motor keeps the robot enabled (testdata/robot.toml),\n"
                          "        # so the node's own feedback gate is what stops it.\n",
    helper_extra="",
    feedback_pre_assert="",
    other_mode_pre_hold="",
    verbose_notes=True,
    extra_tests="",
    post_matrix_tests="",
):
    """Build the Python actuator node test matrix template (defaults to velocity)."""
    if setup_head is None:
        setup_head = PY_TEST_SETUP.replace("import os\n", "import math\nimport os\n")
    c = comments if comments is not None else _PY_DEFAULT_COMMENTS
    send_param, send_kwarg = send_arg
    dis_note = "        # Driving before the disable.\n" if verbose_notes else ""
    stale_note = "  # state keeps publishing" if verbose_notes else ""
    rel_note = "        # The node's own evidence: it stopped driving the moment the lane went.\n" if verbose_notes else ""
    ds_hold = "  # past command_timeout_us: the DS is stale" if verbose_notes else ""
    ds_note = "        # The node's own evidence: it does not keep driving on its last target.\n" if verbose_notes else ""
    om_c1 = "  # autonomous's lane, in teleop" if verbose_notes else ""
    om_c2 = "  # teleop's lane drives in teleop" if verbose_notes else ""
    om_c3 = "  # teleop's lane, live, in autonomous" if verbose_notes else ""
    reenable_note = (
        "        # Re-enabled. SimHardware publishes the packet at its next 20 ms hook,\n"
        "        # which the Sim runs after the node's tick at that instant, so the\n"
        "        # packet waits for the node's next drain; a target its producer\n"
        "        # queued under the earlier enable, published before that drain,\n"
        "        # arrives in the same one.\n"
        if verbose_notes else ""
    )
    current_note = (
        "        # The same target stamped with the current generation drives at once.\n"
        if verbose_notes else ""
    )
    end = (
        PY_TEST_END.replace("\n\nif __name__", post_matrix_tests + "\n\nif __name__")
        if post_matrix_tests else PY_TEST_END
    )
    return (
        '''\
"""Node tests: the class on talos.testing.Sim.

@PASCAL@Test is the node test matrix (tools/check_node_matrix.py in the talos
repository): the case names are the matrix's, which talos's
//tools:check_node_matrix looks for.
"""

'''
        + setup_head
        + f'''\
        {setup_extra}

    def teleop(self, enabled=True):
        """Robot enabled (or not) in teleop: the default policy reads the
        teleop lane. Steps so the mode is current before any lane."""
        self.hw.enable(enabled)
        self.hw.set_driver_station(enabled=True, teleop=True)
{teleop_step}
{helper_extra}    def send(self, {send_param}, source="teleop", mode_since_us=None):
        """One target on a lane, stamped like a producer that has drained
        the newest Driver Station packet, or with `mode_since_us`."""
        self.sim.publish_target(@PASCAL@Target, "@NAME@", source,
                                mode_since_us=mode_since_us,
                                {send_kwarg}={send_param})

    def hold(self, {send_param}, seconds, source="teleop"):
        """Republishes a lane every 20 ms, as a producer does."""
        for _ in range(round(seconds / 0.02)):
            self.send({send_param}, source)
            self.sim.step(0.02)

    def mode(self):
        """What the node asked for (the flush sends neutral for an unset
        motor)."""
        return self.hw.motor_request("@NAME@", "{motor_name}").mode

    def applied(self):
        """What the gateway applies, after its enable and expiry gates."""
        return self.hw.applied_motor("@NAME@", "{motor_name}").mode

    def state(self):
        return self.sim.latest(@PASCAL@State, topics.STATE)

{drives_test}
{c[2]}
    def test_disabled_robot_goes_neutral(self):
        self.teleop()
        self.hold({cmd}, 0.04)
{dis_note}        self.assertEqual(self.applied(), {active_mode})
        self.hw.enable(False)
        self.hold({cmd}, 0.06)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)  # state keeps publishing

{c[3]}
    def test_stale_lane_goes_neutral(self):
        self.teleop()
        self.hold({cmd}, 0.04)
        self.assertEqual(self.mode(), {active_mode})
        self.sim.step(0.15)  # past command_timeout_us
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled){stale_note}

{c[4]}
    def test_released_lane_goes_neutral(self):
        self.teleop()
        self.hold({cmd}, 0.04)
        self.assertEqual(self.mode(), {active_mode})
        self.sim.release_target(@PASCAL@Target, "@NAME@", "teleop")
        self.sim.step(0.04)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
{rel_note}        self.assertFalse(self.state().enabled)

{c[5]}
    def test_never_sent_goes_neutral(self):
        self.teleop()
        self.sim.step(0.06)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

{c[6]}
    def test_driver_station_loss_goes_neutral(self):
        self.teleop()
        self.hold({cmd}, 0.04)
        self.assertEqual(self.mode(), {active_mode})
        self.hw.stop_driver_station()
        self.hold({cmd}, 0.16){ds_hold}
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
{ds_note}        self.assertFalse(self.state().enabled)

{c[7]}
    def test_disconnected_feedback_goes_neutral(self):
        self.teleop()
        self.hold({cmd}, 0.04)
        self.assertEqual(self.mode(), {active_mode})
{feedback_pre_assert}        self.hw.set_connected("@NAME@", "{feedback_device}", False)
        self.hold({cmd}, 0.04)
{feedback_gate_comment}        self.assertTrue(talos.robot_enabled(self.sim.node("@NAME@")))
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        state = self.state()
        self.assertFalse(state.{feedback_field})
        self.assertFalse(state.enabled)

{cases_8_9}
{c[10]}
    def test_other_modes_lane_is_ignored(self):
        self.teleop()
{other_mode_pre_hold}        self.hold({cmd}, 0.04, source="auto"){om_c1}
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.sim.release_target(@PASCAL@Target, "@NAME@", "auto")
        self.hold({cmd}, 0.04){om_c2}
        self.assertEqual(self.mode(), {active_mode})
        self.hw.set_driver_station(enabled=True, autonomous=True)
        self.sim.step(0.02)
        self.hold({cmd}, 0.04){om_c3}
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.hold({auto_cmd}, 0.04, source="auto")
        request = self.hw.motor_request("@NAME@", "{motor_name}")
        self.assertEqual(request.mode, {active_mode})
        self.assertEqual(request.demand, {auto_demand})

{c[11]}
    def test_earlier_generation_target_is_ignored(self):
        self.teleop()
        self.hold({cmd}, 0.04)
        self.assertEqual(self.mode(), {active_mode})
        before = self.sim.driver_station_generation
        self.hw.set_driver_station(teleop=True)  # disabled
        self.sim.step(0.04)
{reenable_note}        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.02)
        self.assertNotEqual(self.sim.driver_station_generation, before)
        self.send({cmd}, mode_since_us=before)
        self.sim.step(0.02)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
{current_note}        self.send({cmd})
        self.sim.step(0.02)
        self.assertEqual(self.mode(), {active_mode})

{extra_tests}'''
        + end
    )


PY_TEST = build_py_actuator_test()

# Replaces PY_TEST's case 9 for a position mechanism.
PY_POSITION_PARAMETERS = '''\
    # matrix: n/a 9 (PositionMechanism parameters, tested in talos)
'''

# Inserted into PY_TEST for a position mechanism at its end: the
# node's own logic over the mechanism (the config homes it, and the
# mechanism's phase reaches /@NAME@/state). The homing rules themselves are
# talOS/mechanisms' and tested there.
PY_POSITION_TESTS = '''
    # The mechanism library's behaviour. The tests from here to the end
    # cover what talos.mechanisms.PositionMechanism does for this node: it
    # homes on the switch before the first goal, counts positions from
    # there, clamps goals to min_rot..max_rot and latches FAILED when homing
    # does not move. If you drive the Motor yourself instead, replace them
    # with tests of your own behaviour. The tests above are the node test
    # matrix (tools/check_node_matrix.py in the talos repository) that every
    # actuator node keeps; they expect Motion Magic requests
    # (talos.Mode.MOTION_MAGIC), PositionMechanism's mode, so change that if
    # your node drives another, and replace the matrix's n/a 9 with
    # test_bad_parameter_fails_construction once the node reads parameters of
    # its own.
    #
    # The values are testdata/robot.toml's (homing_v = -1.0,
    # max_rot = 100.0, homing_stall_us = 200000). setUp leaves the motor
    # at rest.

    def set_home(self, closed):
        """Normally open to ground behind the input's pull-up: closed reads
        False."""
        self.hw.set_digital_input("@NAME@", "@NAME@_home", not closed)

    # REQ-SAFE-36
    def test_homes_before_the_first_goal(self):
        self.set_home(False)
        self.hw.ideal_motors()
        self.teleop()
        self.hold(30.0, 0.06)  # toward the switch, not to 30 unhomed
        request = self.hw.motor_request("@NAME@", "@NAME@")
        self.assertEqual(request[:2], (talos.Mode.VOLTAGE, -1.0))
        self.assertEqual(self.state().homing, @PASCAL@Homing.HOMING)

        # The switch closes 0.5 rotations below the power-on position: that
        # is 0, and targets go out in that frame, clamped to the travel.
        self.hw.set_motor("@NAME@", "@NAME@", -0.5, 0.0)
        self.set_home(True)
        self.hold(30.0, 0.06)  # home_samples (3) consecutive closed readings
        self.set_home(False)  # the motor leaves the switch
        self.hold(30.0, 0.02)
        request = self.hw.motor_request("@NAME@", "@NAME@")
        self.assertEqual(request[:2], (talos.Mode.MOTION_MAGIC, 29.5))
        self.assertEqual(self.state().homing, @PASCAL@Homing.HOMED)
        self.hold(1000.0, 0.04)
        self.assertEqual(
            self.hw.motor_request("@NAME@", "@NAME@").demand, 99.5)
        self.hold(-5.0, 0.04)  # position 0
        self.assertEqual(
            self.hw.motor_request("@NAME@", "@NAME@").demand, -0.5)

    # REQ-SAFE-36
    def test_homing_that_does_not_move_fails(self):
        self.set_home(False)
        self.hw.set_motor("@NAME@", "@NAME@", 0.0, 0.0)
        self.teleop()
        self.hold(30.0, 0.1)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hold(30.0, 0.2)  # past homing_stall_us
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)
'''

# Replaces PY_POSITION_TESTS for --raw: the node's own homing bounds.
PY_POSITION_RAW_TESTS = '''
    # The node's own homing bounds. The tests above are the node test
    # matrix (tools/check_node_matrix.py in the talos repository) that every
    # actuator node keeps; these guard the rules this node adds. Their
    # times and positions follow the constants in
    # @NAME@.py: MAX_PUSH_TICKS (50 ticks, 1 s),
    # HOME_MARGIN_ROT (0.15) and MAX_ROT (2.0); change them together.
    # setUp starts the motor at rest on its switch.

    def set_home(self, closed):
        """Normally open to ground behind the input's pull-up: closed reads
        False."""
        self.hw.set_digital_input("@NAME@", "@NAME@_home",
                                  not closed)

    def start_off_home(self):
        """Powered on off the switch, unzeroed, and moving when pushed."""
        self.set_home(False)
        self.hw.set_motor("@NAME@", "@NAME@", 0.0, -1.0)

    # REQ-DEV-01
    def test_homing_that_never_reaches_the_switch_fails(self):
        self.start_off_home()  # the switch never closes, as with a cut wire
        self.teleop()
        self.hold(1.0, 0.9)
        # Still pushing toward the switch.
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hold(1.0, 0.2)  # past the 1 s bound
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)

    # REQ-DEV-01
    def test_failure_latches_until_disabled(self):
        self.start_off_home()
        self.teleop()
        self.hold(1.0, 1.1)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)
        self.sim.step(0.15)  # the lane goes stale while the button is held
        self.hold(1.0, 0.2)  # live again: no second push
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)
        self.hw.set_driver_station(teleop=True)  # disabled
        self.sim.step(0.04)
        self.teleop()  # enabled again: a new homing run
        self.hold(1.0, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)

    # REQ-DEV-01: the push bound counts every press since the last zero or
    # disable. Short presses, each released before the bound, must not add
    # up to more than MAX_PUSH_TICKS of pushing into the stop with a cut
    # wire.
    def test_short_presses_share_one_push_bound(self):
        self.start_off_home()  # the switch never closes, as with a cut wire
        self.teleop()
        pushing_ticks = 0
        for _ in range(5):
            for _ in range(15):  # a 0.3 s press
                self.hold(1.0, 0.02)
                if self.mode() == talos.Mode.VOLTAGE:
                    pushing_ticks += 1
            self.sim.release_target(@PASCAL@Target, "@NAME@", "teleop")
            self.sim.step(0.04)
        # MAX_PUSH_TICKS, across all five presses.
        self.assertLessEqual(pushing_ticks, 50)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)

    # REQ-DEV-01
    def test_stuck_switch_stops_within_the_margin(self):
        self.hw.ideal_motors()
        # Powered on near the top; the switch, stuck closed, zeroes it there.
        self.hw.set_motor("@NAME@", "@NAME@", 1.9, 0.0)
        self.teleop()
        for _ in range(10):
            self.hold(1.5, 0.02)
            # Never more than HOME_MARGIN_ROT (0.15) above the false zero.
            demand = self.hw.motor_request("@NAME@", "@NAME@").demand
            self.assertLessEqual(demand, 1.9 + 0.15 + 1e-9)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)

        # Recover by disabling, leave the switch and drive past
        # HOME_MARGIN_ROT, then drop the zero (motor reset) at a non-zero
        # position with the switch stuck closed: the second zero must
        # enforce HOME_MARGIN_ROT again.
        self.set_home(False)
        self.hw.set_driver_station(teleop=True)  # disabled
        self.sim.step(0.04)
        self.teleop()
        self.hold(1.0, 0.06)
        self.assertEqual(self.mode(), talos.Mode.MOTION_MAGIC)
        self.assertAlmostEqual(self.state().position_rot, 1.0, places=9)

        self.set_home(True)
        self.hw.reset_device("@NAME@", "@NAME@")
        self.sim.step(0.08)  # past masked reset states; re-zeroes on switch
        self.assertEqual(self.state().homing, @PASCAL@Homing.HOMED)
        for _ in range(10):
            self.hold(1.5, 0.02)
            demand = self.hw.motor_request("@NAME@", "@NAME@").demand
            self.assertLessEqual(demand, 2.9 + 0.15 + 1e-9)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().homing, @PASCAL@Homing.FAILED)

    # REQ-DEV-01: off the switch, a goal past either end of the travel
    # demands that end, MAX_ROT (2.0) or 0.
    def test_goal_outside_the_travel_clamps_to_it(self):
        self.hw.ideal_motors()
        self.teleop()
        self.set_home(False)  # zeroed on the switch, it leaves it
        self.hold(5.0, 0.06)
        demand = self.hw.motor_request("@NAME@", "@NAME@").demand
        self.assertEqual(demand, 2.0)
        self.hold(-1.0, 0.06)
        demand = self.hw.motor_request("@NAME@", "@NAME@").demand
        self.assertEqual(demand, 0.0)

    # REQ-DEV-01: the switch zeroes the motor only once it moves slower
    # than REST_RPS (0.05).
    def test_zero_waits_for_rest(self):
        self.hw.set_motor("@NAME@", "@NAME@", 0.0, -1.0)  # on it, moving
        self.teleop()
        self.hold(1.0, 0.06)
        self.assertEqual(self.state().homing, @PASCAL@Homing.HOMING)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)  # no push on it
        self.hw.set_motor("@NAME@", "@NAME@", 0.0, 0.0)  # at rest
        self.hold(1.0, 0.06)
        self.assertEqual(self.state().homing, @PASCAL@Homing.HOMED)
        self.assertEqual(self.mode(), talos.Mode.MOTION_MAGIC)
'''

_PY_POSITION_SETUP_EXTRA = (
    'self.hw.set_motor("@NAME@", "@NAME@", 0.0, 0.0)\n'
    '        # Starts at rest on its home switch (closed reads\n'
    '        # False, see set_home): zeroed without moving.\n'
    '        self.hw.set_digital_input("@NAME@", "@NAME@_home", False)'
)

def _py_position_test(*, raw):
    auto_val = "1.0" if raw else "20.0"
    return build_py_actuator_test(
        setup_extra=_PY_POSITION_SETUP_EXTRA,
        teleop_step=(
            "        self.sim.step(0.06)  # at rest on a switch: zeroed\n"
            if raw else
            "        self.sim.step(0.06)  # home_samples ticks on a switch\n"
        ),
        send_arg=("demand", "position_rot"),
        motor_name="@NAME@",
        active_mode="talos.Mode.MOTION_MAGIC",
        auto_cmd=auto_val,
        auto_demand=auto_val,
        feedback_device="@NAME@",
        drives_test=_py_scalar_drives_test(
            "@NAME@", "talos.Mode.MOTION_MAGIC", "position_rot", "0.0",
            demand="1.5" if raw else "30.0",
            pre_hold=(
                "        self.set_home(False)  # zeroed on the switch, it leaves it\n"
                if raw else ""
            )),
        cases_8_9=_py_scalar_cases_8_9(
            "talos.Mode.MOTION_MAGIC", "position_rot",
            _PY_NO_PARAMS_CASE_9 if raw else PY_POSITION_PARAMETERS),
        other_mode_pre_hold=(
            "        self.set_home(False)  # until it opens, no farther than HOME_MARGIN_ROT\n"
            if raw else ""
        ),
        post_matrix_tests=PY_POSITION_RAW_TESTS if raw else PY_POSITION_TESTS,
    )


PY_POSITION_TEST = _py_position_test(raw=False)
PY_POSITION_RAW_TEST = _py_position_test(raw=True)
