"""RollerWithSensor archetype BUILD, C++/Python node, test, and TOML templates."""

from .templates_cpp import (
    CC_TEST_HEAD,
    build_cc_actuator_test,
)
from .templates_py import (
    PY_TEST_SETUP,
    build_py_actuator_test,
)
from .templates_toml import (
    CC_TESTDATA_SUBSYSTEM_TABLE,
    MOTOR_CAN_ID,
    MOTOR_LIMIT_CEILINGS,
    PY_TESTDATA_NEIGHBOR,
    STANDALONE_MOTOR_HEAD,
    STANDALONE_SUBSYSTEM_TABLE,
    SUBSYSTEM_FILE_HEADER,
    SUBSYSTEM_TABLE,
    TARGETS_COMMENT,
    TELEOP_BINDING_COMMENT,
    TESTDATA_NEIGHBOR_ROBOT,
)

ROLLER_FBS = """\
namespace @NAME@;

// What a producer asks for on its lane, /@NAME@/target/<source>. Values match
// talos::mechanisms::RollerCommand (talOS/mechanisms/roller_with_sensor.h).
enum @PASCAL@Command : ubyte {
  IDLE = 0,
  INTAKE = 1,
  EJECT = 2,
  FEED = 3
}

// Target published on /@NAME@/target/<source>. The node drives the roller only
// while the robot is enabled and a lane of its target policy is live.
struct @PASCAL@Target {
  command:@PASCAL@Command;
}

// What the roller state machine is doing (matches RollerPhase).
enum @PASCAL@Phase : ubyte {
  IDLE = 0,
  INTAKING = 1,
  HOLDING = 2,
  EJECTING = 3,
  FEEDING = 4
}

// What the @NAME@ is doing, published every tick (REQ-SAFE-38, REQ-SAFE-46).
// sensor_connected reports whether the piece sensor sample is valid;
// piece_present keeps its last valid reading while disconnected, and intaking
// stays neutral until valid readings resume.
struct @PASCAL@State {
  enabled:bool;
  piece_present:bool;
  sensor_connected:bool;
  phase:@PASCAL@Phase;
  output_v:double;
}
"""

CC_ROLLER_HEADER = """\
#pragma once

@INCLUDES@

namespace @NAME@ {

// Drives a roller with a piece sensor using talos::mechanisms::RollerWithSensor
// and reports what it did on /@NAME@/state. Producers write lanes
// /@NAME@/target/<source> with talos::TargetLane; the policy comes from
// [robot.targets] or the subsystem's [targets].
//
// Configured by the subsystem file: the motor [motors.@NAME@], the piece
// sensor [digital_inputs.@NAME@_sensor], and the parameter table
// [@NAME@] (keys and units in talOS/mechanisms/roller_with_sensor.h).
class @PASCAL@ {
 public:
  using Command = @PASCAL@Command;
  using Target = @PASCAL@Target;
  using Phase = @PASCAL@Phase;
  using State = @PASCAL@State;

  explicit @PASCAL@(talos::Node& node);

  void update();

 private:
  static talos::mechanisms::RollerCommand ToRollerCommand(Command command);
  static Phase ToPhase(talos::mechanisms::RollerPhase phase);

  talos::mechanisms::RollerWithSensor roller_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_;
};

}  // namespace @NAME@
"""

CC_ROLLER_IMPL = """\
#include "@NAME@/@NAME@.h"

@INCLUDES@

namespace @NAME@ {

@PASCAL@::@PASCAL@(talos::Node& node)
    : roller_{node, "@NAME@"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void @PASCAL@::update() {
  // The mechanism drives only on this tick's request. Without a live target
  // (disabled, stale, released, another mode's lane) stop(): the motor goes
  // neutral rather than holding an old command.
  if (const Target* t = target_.get()) {
    roller_.set_goal(ToRollerCommand(t->command()));
  } else {
    roller_.stop();
  }
  roller_.update();
  state_.send(State{roller_.driving(), roller_.has_piece(),
                    roller_.sensor_connected(), ToPhase(roller_.phase()),
                    roller_.output_v()});
}

talos::mechanisms::RollerCommand @PASCAL@::ToRollerCommand(Command command) {
  using RollerCommand = talos::mechanisms::RollerCommand;
  switch (command) {
    case Command::IDLE:
      return RollerCommand::kIdle;
    case Command::INTAKE:
      return RollerCommand::kIntake;
    case Command::EJECT:
      return RollerCommand::kEject;
    case Command::FEED:
      return RollerCommand::kFeed;
  }
  return RollerCommand::kIdle;
}

@PASCAL@::Phase @PASCAL@::ToPhase(talos::mechanisms::RollerPhase phase) {
  using RollerPhase = talos::mechanisms::RollerPhase;
  switch (phase) {
    case RollerPhase::kIdle:
      return Phase::IDLE;
    case RollerPhase::kIntaking:
      return Phase::INTAKING;
    case RollerPhase::kHolding:
      return Phase::HOLDING;
    case RollerPhase::kEjecting:
      return Phase::EJECTING;
    case RollerPhase::kFeeding:
      return Phase::FEEDING;
  }
  return Phase::IDLE;
}

}  // namespace @NAME@
"""

CC_ROLLER_TEST = build_cc_actuator_test(
    head=CC_TEST_HEAD,
    fixture_aliases=(
        "  using Command = @PASCAL@::Command;\n"
        "  using Target = @PASCAL@::Target;\n"
        "  using Phase = @PASCAL@::Phase;\n"
        "  using State = @PASCAL@::State;\n"
    ),
    hold_param=("Command", "command"),
    motor_name="@NAME@",
    active_mode="Mode::kVoltage",
    cmd="Command::INTAKE",
    auto_cmd="Command::INTAKE",
    auto_demand="6.0",
    verbose_notes=False,
    fixture_extra=(
        "  void SetPiece(bool present) {\n"
        '    hw.set_digital_input("@NAME@", "@NAME@_sensor", present);\n'
        "  }\n"
    ),
    drives_test="""\
// REQ-SAFE-07, REQ-SAFE-38
TEST_F(@PASCAL@Test, DrivesAtALiveLane) {
  Teleop();
  Hold(Command::INTAKE, 60ms);
  auto applied = hw.applied_motor("@NAME@", "@NAME@");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, 6.0);
  State state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_FALSE(state.piece_present());
  EXPECT_TRUE(state.sensor_connected());
  EXPECT_EQ(state.phase(), Phase::INTAKING);
  EXPECT_DOUBLE_EQ(state.output_v(), 6.0);

  SetPiece(true);
  Hold(Command::INTAKE, 40ms);
  applied = hw.applied_motor("@NAME@", "@NAME@");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, 1.0);
  state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_TRUE(state.piece_present());
  EXPECT_EQ(state.phase(), Phase::HOLDING);

  Hold(Command::EJECT, 40ms);
  applied = hw.applied_motor("@NAME@", "@NAME@");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, -8.0);
  EXPECT_EQ(Latest().phase(), Phase::EJECTING);

  SetPiece(false);
  Hold(Command::EJECT, 100ms);  // past eject_us (100 ms)
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().phase(), Phase::IDLE);
  EXPECT_FALSE(Latest().enabled());
}
""",
    cases_8_9="""\
// matrix: n/a 8 (command is an enum; no numeric demand to be non-finite)
// matrix: n/a 9 (RollerWithSensor parameters, tested in talos)
// Once this node calls node.param(...), replace n/a 9 above with a
// BadParameterFailsConstruction test.
""",
    comments={
        2: (
            "// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 2, `state` still published with\n"
            "// `enabled == false` while disabled."
        ),
        3: "// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 3, stale lane goes neutral.",
        4: "// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.",
        5: "// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 5, never-sent lane stays neutral.",
        6: (
            "// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 6, Driver Station loss goes\n"
            "// neutral."
        ),
        7: (
            "// REQ-CONTRACT-25, REQ-SAFE-38, REQ-SAFE-46: intaking stays neutral while the\n"
            "// piece sensor is disconnected and reports sensor_connected == false."
        ),
        10: "// REQ-SAFE-07: matrix case 10, only the current mode's lane drives the node.",
        12: (
            "// REQ-RT-06: the steady-state tick (target read, request, flush, state\n"
            "// publish) allocates nothing."
        ),
    },
    feedback_device="@NAME@_sensor",
    feedback_field="sensor_connected",
    feedback_pre_assert="  ASSERT_TRUE(Latest().sensor_connected());\n",
    feedback_gate_comment=(
        "  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so the\n"
        "  // roller's own sensor-validity gate is what stops intaking.\n"
    ),
    extra_tests="""
// REQ-SAFE-38: feeding a held piece drives feed_v for feed_us, then idles.
TEST_F(@PASCAL@Test, FeedsAHeldPiece) {
  SetPiece(true);
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Latest().phase(), Phase::HOLDING);
  Hold(Command::FEED, 40ms);
  const auto applied = hw.applied_motor("@NAME@", "@NAME@");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, 10.0);
  EXPECT_EQ(Latest().phase(), Phase::FEEDING);

  SetPiece(false);
  Hold(Command::FEED, 100ms);  // past feed_us (100 ms)
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().phase(), Phase::IDLE);
}
""",
)

PY_ROLLER_NODE = '''\
"""@PASCAL@: drives a roller with a piece sensor using RollerWithSensor.

Reports what it did on /@NAME@/state. Producers write lanes
/@NAME@/target/<source> with talos.TargetLane; the policy comes from
[robot.targets] or the subsystem's [targets].

Configured by the subsystem file: the motor [motors.@NAME@], the piece sensor
[digital_inputs.@NAME@_sensor], and the parameter table [@NAME@] (keys and
units in talOS/mechanisms/roller_with_sensor.h).
"""

import talos
@FROM_IMPORTS@

COMMAND_MAP = {
    @PASCAL@Command.IDLE: RollerCommand.IDLE,
    @PASCAL@Command.INTAKE: RollerCommand.INTAKE,
    @PASCAL@Command.EJECT: RollerCommand.EJECT,
    @PASCAL@Command.FEED: RollerCommand.FEED,
}

PHASE_MAP = {
    RollerPhase.IDLE: @PASCAL@Phase.IDLE,
    RollerPhase.INTAKING: @PASCAL@Phase.INTAKING,
    RollerPhase.HOLDING: @PASCAL@Phase.HOLDING,
    RollerPhase.EJECTING: @PASCAL@Phase.EJECTING,
    RollerPhase.FEEDING: @PASCAL@Phase.FEEDING,
}


class @PASCAL@:
    def __init__(self, node):
        self.roller = RollerWithSensor(node, "@NAME@")
        self.target = talos.Target(node, @PASCAL@Target)
        self.state = node.publish(@PASCAL@State, topics.STATE)

    def update(self):
        # The mechanism drives only on this tick's request. Without a live
        # target (disabled, stale, released, another mode's lane) stop(): the
        # motor goes neutral rather than holding an old command.
        t = self.target.get()
        if t is not None:
            self.roller.set_goal(
                COMMAND_MAP.get(t.command, RollerCommand.IDLE))
        else:
            self.roller.stop()
        self.roller.update()
        r = self.roller
        self.state.send(enabled=r.driving, piece_present=r.has_piece,
                        sensor_connected=r.sensor_connected,
                        phase=PHASE_MAP.get(r.phase, @PASCAL@Phase.IDLE),
                        output_v=r.output_v)
'''

PY_ROLLER_TEST = build_py_actuator_test(
    setup_head=PY_TEST_SETUP,
    setup_extra="self.set_piece(False)",
    send_arg=("command", "command"),
    motor_name="@NAME@",
    active_mode="talos.Mode.VOLTAGE",
    cmd="@PASCAL@Command.INTAKE",
    auto_cmd="@PASCAL@Command.INTAKE",
    auto_demand="6.0",
    verbose_notes=False,
    helper_extra=(
        "    def set_piece(self, present):\n"
        '        self.hw.set_digital_input("@NAME@", "@NAME@_sensor", present)\n\n'
    ),
    drives_test="""\
    # REQ-SAFE-07, REQ-SAFE-38
    def test_drives_at_a_live_lane(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.06)
        applied = self.hw.applied_motor("@NAME@", "@NAME@")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 6.0)
        state = self.state()
        self.assertTrue(state.enabled)
        self.assertFalse(state.piece_present)
        self.assertTrue(state.sensor_connected)
        self.assertEqual(state.phase, @PASCAL@Phase.INTAKING)
        self.assertEqual(state.output_v, 6.0)

        self.set_piece(True)
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        applied = self.hw.applied_motor("@NAME@", "@NAME@")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 1.0)
        state = self.state()
        self.assertTrue(state.enabled)
        self.assertTrue(state.piece_present)
        self.assertEqual(state.phase, @PASCAL@Phase.HOLDING)

        self.hold(@PASCAL@Command.EJECT, 0.04)
        applied = self.hw.applied_motor("@NAME@", "@NAME@")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, -8.0)
        self.assertEqual(self.state().phase, @PASCAL@Phase.EJECTING)

        self.set_piece(False)
        self.hold(@PASCAL@Command.EJECT, 0.10)  # past eject_us (100 ms)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().phase, @PASCAL@Phase.IDLE)
        self.assertFalse(self.state().enabled)
""",
    cases_8_9="""\
    # matrix: n/a 8 (command is an enum; no numeric demand to be non-finite)
    # matrix: n/a 9 (RollerWithSensor parameters, tested in talos)
    # Once this node calls node.param(...), replace n/a 9 above with a
    # test_bad_parameter_fails_construction test.
""",
    comments={
        2: (
            "    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 2, `state` still published\n"
            "    # with `enabled` false while disabled."
        ),
        3: "    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 3, stale lane goes neutral.",
        4: "    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.",
        5: (
            "    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 5, never-sent lane stays\n"
            "    # neutral."
        ),
        6: (
            "    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 6, Driver Station loss goes\n"
            "    # neutral."
        ),
        7: (
            "    # REQ-CONTRACT-25, REQ-SAFE-38, REQ-SAFE-46: intaking stays neutral while\n"
            "    # the piece sensor is disconnected and reports sensor_connected False."
        ),
        10: (
            "    # REQ-SAFE-07: matrix case 10, only the current mode's lane drives the\n"
            "    # node."
        ),
        11: (
            "    # Matrix case 11: the node drives again on a target of the current\n"
            "    # generation (REQ-SAFE-09 in talOS/devices/target_test.cc, REQ-SAFE-41)."
        ),
    },
    feedback_device="@NAME@_sensor",
    feedback_field="sensor_connected",
    feedback_pre_assert="        self.assertTrue(self.state().sensor_connected)\n",
    feedback_gate_comment=(
        "        # The neighbor's motor keeps the robot enabled (testdata/robot.toml),\n"
        "        # so the roller's own sensor-validity gate is what stops intaking.\n"
    ),
    extra_tests="""\
    # REQ-SAFE-38: feeding a held piece drives feed_v for feed_us, then idles.
    def test_feeds_a_held_piece(self):
        self.set_piece(True)
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.state().phase, @PASCAL@Phase.HOLDING)
        self.hold(@PASCAL@Command.FEED, 0.04)
        applied = self.hw.applied_motor("@NAME@", "@NAME@")
        self.assertEqual(applied.mode, talos.Mode.VOLTAGE)
        self.assertEqual(applied.demand, 10.0)
        self.assertEqual(self.state().phase, @PASCAL@Phase.FEEDING)

        self.set_piece(False)
        self.hold(@PASCAL@Command.FEED, 0.10)  # past feed_us (100 ms)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.state().phase, @PASCAL@Phase.IDLE)

""",
)

TESTDATA_ROLLER_PARAMETERS = """\
sensor = "@NAME@_sensor"
sensor_inverted = false
sensor_debounce_us = 0
intake_v = 6.0
hold_v = 1.0
eject_v = -8.0
eject_us = 100000
feed_v = 10.0
feed_us = 100000
idle_runs = false
"""

CC_ROLLER_TESTDATA_SUBSYSTEM = (
    CC_TESTDATA_SUBSYSTEM_TABLE + "[@NAME@]\n" + TESTDATA_ROLLER_PARAMETERS
    + """
[motors.@NAME@]
type = "TalonFX"
bus = "rio"
can_id = 1
slot0 = { p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }

[digital_inputs.@NAME@_sensor]
dio = 0
""")

PY_ROLLER_TESTDATA_ROBOT = """\
# @PASCAL@ test robot: one roller motor, one piece sensor, and a neighbor.
""" + TESTDATA_NEIGHBOR_ROBOT + "\n[subsystems.@NAME@.@NAME@]\n" + (
    TESTDATA_ROLLER_PARAMETERS + """
[subsystems.@NAME@.motors.@NAME@]
type = "TalonFX"
bus = "test"
can_id = 1
slot0 = { p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }

[subsystems.@NAME@.digital_inputs.@NAME@_sensor]
dio = 0

""" + PY_TESTDATA_NEIGHBOR)

ROLLER_SUBSYSTEM_TOML = (SUBSYSTEM_FILE_HEADER + "\n" + SUBSYSTEM_TABLE + """
# The @NAME@'s talos::mechanisms::RollerWithSensor parameters (keys and
# units: talOS/mechanisms/roller_with_sensor.h in the talos repository).
# Voltages are 0.0 (UNTUNED placeholders): set them on the mechanism before
# uncommenting [[teleop.bindings]].
[@NAME@]
sensor = "@NAME@_sensor"
# Flip `sensor_inverted` if a piece reads false on the digital input.
sensor_inverted = false
# Time the sensor must read present continuously before holding (us).
sensor_debounce_us = 20000
# Voltages: ALL ZERO means UNTUNED (the roller will not spin).
intake_v = 0.0
# Optional holding voltage while a piece stays present; omit for neutral.
# hold_v = 1.0
eject_v = 0.0
eject_us = 500000
feed_v = 0.0
feed_us = 500000
# Allow EJECT or FEED to run directly from IDLE without a piece present.
idle_runs = false

""" + TELEOP_BINDING_COMMENT + """\
# while_held = { command = "INTAKE" }

""" + TARGETS_COMMENT + """
# Device names are robot-wide, so the motor is named after the subsystem.
[motors.@NAME@]
""" + MOTOR_CAN_ID + """\
# Flip `inverted` if positive voltage spins the roller the wrong way;
# `brake` holds a piece when neutral, coast lets it spin down freely.
inverted = false
brake = true
""" + MOTOR_LIMIT_CEILINGS + """\
supply_limit_a = 40.0
stator_limit_a = 60.0
max_voltage = 12.0
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
# Unused by voltage control; kept zero until closed-loop control is added.
slot0 = { p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }

# Piece sensor (e.g. beam break or proximity switch). PLACEHOLDER: the lowest
# DIO channel the robot config does not use yet, not the sensor's. Replace it
# with the physical channel.
[digital_inputs.@NAME@_sensor]
dio = @DIO@
""")

STANDALONE_ROLLER_DEFAULTS_TOML = """\
# @PASCAL@ subsystem defaults, shipped by the @@NAME@ repository.
# The robot's own subsystem file starts as a copy of this one, with the
# motor's physical can_id and the piece sensor's dio added; inversions,
# voltages (intake_v, hold_v, eject_v, feed_v), and sensor_inverted go there.
# See talOS/mechanisms/roller_with_sensor.h in the talos repository for the
# [@NAME@] keys.
""" + STANDALONE_SUBSYSTEM_TABLE + """
[@NAME@]
sensor = "@NAME@_sensor"
sensor_inverted = false
sensor_debounce_us = 20000
intake_v = 0.0
eject_v = 0.0
eject_us = 500000
feed_v = 0.0
feed_us = 500000
idle_runs = false

[motors.@NAME@]
""" + STANDALONE_MOTOR_HEAD + """\
stator_limit_a = 60.0
max_voltage = 12.0
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
slot0 = { p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }

# Piece sensor; the robot's file adds its dio.
[digital_inputs.@NAME@_sensor]
"""
