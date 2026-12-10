"""RollerWithSensor archetype BUILD, C++/Python node, test, and TOML templates."""

from .templates_cpp import (
    CC_TEST_FIXTURE_END,
    CC_TEST_HEAD,
    CC_TEST_RUNFILE,
)
from .templates_py import (
    PY_TEST_END,
    PY_TEST_SETUP,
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

CC_ROLLER_TEST = CC_TEST_HEAD + """\
using talos::hardware::Mode;
using talos::testing::AllocationProbe;
using talos::testing::DriverStationGeneration;
using talos::testing::DsPacket;
using talos::testing::PublishTarget;
using talos::testing::ReleaseTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

""" + CC_TEST_RUNFILE + """
// The node test matrix (tools/check_node_matrix.py in the talos repository):
// the case names are the matrix's, which //tools:check_node_matrix checks.
class @PASCAL@Test : public ::testing::Test {
 protected:
  using Command = @PASCAL@::Command;
  using Target = @PASCAL@::Target;
  using Phase = @PASCAL@::Phase;
  using State = @PASCAL@::State;

  // An enabled teleop robot: the default policy reads the teleop lane.
  void Teleop() {
    hw.enable();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);  // the mode is current before any lane arrives
  }
  // Holds a lane the way a producer does: republished every 20 ms.
  void Hold(Command command, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      PublishTarget(sim, "@NAME@", source, Target{command});
      sim.step(20ms);
    }
  }
  void SetPiece(bool present) {
    hw.set_digital_input("@NAME@", "@NAME@_sensor", present);
  }
  Mode Request() const {
    // What the node asked for (the flush sends neutral for an unset motor).
    return hw.motor_request("@NAME@", "@NAME@").mode;
  }
  Mode Applied() const {
    // What the gateway applies, after its enable and expiry gates.
    return hw.applied_motor("@NAME@", "@NAME@").mode;
  }
""" + CC_TEST_FIXTURE_END + """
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

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 2, `state` still published with
// `enabled == false` while disabled.
TEST_F(@PASCAL@Test, DisabledRobotGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Applied(), Mode::kVoltage);  // driving before the disable
  hw.enable(false);
  Hold(Command::INTAKE, 60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 3, stale lane goes neutral.
TEST_F(@PASCAL@Test, StaleLaneGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);

  sim.step(150ms);  // past command_timeout_us: the lane is stale
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.
TEST_F(@PASCAL@Test, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);

  ReleaseTarget<Target>(sim, "@NAME@", "teleop");
  sim.step(40ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 5, never-sent lane stays neutral.
TEST_F(@PASCAL@Test, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 6, Driver Station loss goes
// neutral.
TEST_F(@PASCAL@Test, DriverStationLossGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);

  hw.stop_driver_station();  // the bridge stops forwarding DS packets
  Hold(Command::INTAKE, 160ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25, REQ-SAFE-38, REQ-SAFE-46: intaking stays neutral while the
// piece sensor is disconnected and reports sensor_connected == false.
TEST_F(@PASCAL@Test, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  ASSERT_TRUE(Latest().sensor_connected());

  hw.set_connected("@NAME@", "@NAME@_sensor", false);
  Hold(Command::INTAKE, 40ms);
  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so the
  // roller's own sensor-validity gate is what stops intaking.
  ASSERT_TRUE(talos::robot_enabled(sim.node("@NAME@")));
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  const State state = Latest();
  EXPECT_FALSE(state.sensor_connected());
  EXPECT_FALSE(state.enabled());
}

// matrix: n/a 8 (command is an enum; no numeric demand to be non-finite)
// matrix: n/a 9 (RollerWithSensor parameters, tested in talos)
// Once this node calls node.param(...), replace n/a 9 above with a
// BadParameterFailsConstruction test.

// REQ-SAFE-07: matrix case 10, only the current mode's lane drives the node.
TEST_F(@PASCAL@Test, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(Command::INTAKE, 40ms, "auto");  // autonomous's lane, live, in teleop
  EXPECT_EQ(Request(), Mode::kNeutral);
  ReleaseTarget<Target>(sim, "@NAME@", "auto");
  Hold(Command::INTAKE, 40ms);  // teleop's lane drives in teleop
  ASSERT_EQ(Request(), Mode::kVoltage);

  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold(Command::INTAKE, 40ms);  // teleop's lane, live, in autonomous
  EXPECT_EQ(Request(), Mode::kNeutral);
  Hold(Command::INTAKE, 40ms, "auto");
  const auto request = hw.motor_request("@NAME@", "@NAME@");
  EXPECT_EQ(request.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(request.demand, 6.0);
}

// Matrix case 11: the node drives again on a target of the current generation.
// Refusing the earlier one is Target's and the flush's (REQ-SAFE-09 in
// talOS/devices/target_test.cc, and REQ-SAFE-41).
TEST_F(@PASCAL@Test, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  const std::uint64_t before = DriverStationGeneration(sim);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(DriverStationGeneration(sim), before);
  PublishTarget(sim, "@NAME@", "teleop", Target{Command::INTAKE}, before);
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  PublishTarget(sim, "@NAME@", "teleop", Target{Command::INTAKE});
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kVoltage);
}

// REQ-RT-06: the steady-state tick (target read, request, flush, state
// publish) allocates nothing.
TEST_F(@PASCAL@Test, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  Hold(Command::INTAKE, 40ms);
  PublishTarget(sim, "@NAME@", "teleop", Target{Command::INTAKE});
  AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Request(), Mode::kVoltage);
}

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

}  // namespace
}  // namespace @NAME@
"""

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

PY_ROLLER_TEST = '''\
"""Node tests: the class on talos.testing.Sim.

@PASCAL@Test is the node test matrix (tools/check_node_matrix.py in the talos
repository): the case names are the matrix's, which talos's
//tools:check_node_matrix looks for.
"""

''' + PY_TEST_SETUP + '''\
        self.set_piece(False)

    def teleop(self, enabled=True):
        """Robot enabled (or not) in teleop: the default policy reads the
        teleop lane. Steps so the mode is current before any lane."""
        self.hw.enable(enabled)
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.01)

    def set_piece(self, present):
        self.hw.set_digital_input("@NAME@", "@NAME@_sensor", present)

    def send(self, command, source="teleop", mode_since_us=None):
        """One target on a lane, stamped like a producer that has drained
        the newest Driver Station packet, or with `mode_since_us`."""
        self.sim.publish_target(@PASCAL@Target, "@NAME@", source,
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
        return self.hw.motor_request("@NAME@", "@NAME@").mode

    def applied(self):
        """What the gateway applies, after its enable and expiry gates."""
        return self.hw.applied_motor("@NAME@", "@NAME@").mode

    def state(self):
        return self.sim.latest(@PASCAL@State, topics.STATE)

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

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 2, `state` still published
    # with `enabled` false while disabled.
    def test_disabled_robot_goes_neutral(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.applied(), talos.Mode.VOLTAGE)
        self.hw.enable(False)
        self.hold(@PASCAL@Command.INTAKE, 0.06)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)  # state keeps publishing

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 3, stale lane goes neutral.
    def test_stale_lane_goes_neutral(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.sim.step(0.15)  # past command_timeout_us
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.
    def test_released_lane_goes_neutral(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.sim.release_target(@PASCAL@Target, "@NAME@", "teleop")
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
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hw.stop_driver_station()
        self.hold(@PASCAL@Command.INTAKE, 0.16)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.assertEqual(self.applied(), talos.Mode.NEUTRAL)
        self.assertFalse(self.state().enabled)

    # REQ-CONTRACT-25, REQ-SAFE-38, REQ-SAFE-46: intaking stays neutral while
    # the piece sensor is disconnected and reports sensor_connected False.
    def test_disconnected_feedback_goes_neutral(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.assertTrue(self.state().sensor_connected)
        self.hw.set_connected("@NAME@", "@NAME@_sensor", False)
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        # The neighbor's motor keeps the robot enabled (testdata/robot.toml),
        # so the roller's own sensor-validity gate is what stops intaking.
        self.assertTrue(talos.robot_enabled(self.sim.node("@NAME@")))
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
        self.hold(@PASCAL@Command.INTAKE, 0.04, source="auto")
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.sim.release_target(@PASCAL@Target, "@NAME@", "auto")
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        self.hw.set_driver_station(enabled=True, autonomous=True)
        self.sim.step(0.02)
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.hold(@PASCAL@Command.INTAKE, 0.04, source="auto")
        request = self.hw.motor_request("@NAME@", "@NAME@")
        self.assertEqual(request.mode, talos.Mode.VOLTAGE)
        self.assertEqual(request.demand, 6.0)

    # Matrix case 11: the node drives again on a target of the current
    # generation (REQ-SAFE-09 in talOS/devices/target_test.cc, REQ-SAFE-41).
    def test_earlier_generation_target_is_ignored(self):
        self.teleop()
        self.hold(@PASCAL@Command.INTAKE, 0.04)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)
        before = self.sim.driver_station_generation
        self.hw.set_driver_station(teleop=True)  # disabled
        self.sim.step(0.04)
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(0.02)
        self.assertNotEqual(self.sim.driver_station_generation, before)
        self.send(@PASCAL@Command.INTAKE, mode_since_us=before)
        self.sim.step(0.02)
        self.assertEqual(self.mode(), talos.Mode.NEUTRAL)
        self.send(@PASCAL@Command.INTAKE)
        self.sim.step(0.02)
        self.assertEqual(self.mode(), talos.Mode.VOLTAGE)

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

''' + PY_TEST_END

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
