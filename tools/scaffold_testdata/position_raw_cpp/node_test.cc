#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "position_raw_cpp/position_raw_cpp.h"
#include "position_raw_cpp/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace position_raw_cpp {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::AllocationProbe;
using talos::testing::DriverStationGeneration;
using talos::testing::DsPacket;
using talos::testing::PublishTarget;
using talos::testing::ReleaseTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}

// The node test matrix (tools/check_node_matrix.py in the talos repository):
// the case names are the matrix's, which //tools:check_node_matrix checks.
class PositionRawCppTest : public ::testing::Test {
 protected:
  using Target = PositionRawCpp::Target;
  using State = PositionRawCpp::State;

  // An enabled teleop robot: the default policy reads the teleop lane.
  void Teleop() {
    hw.enable();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    // The mode is current before any lane arrives, and a motor at rest on
    // its home switch has zeroed.
    sim.step(60ms);
  }
  // Holds a lane the way a producer does: republished every 20 ms.
  void Hold(double demand, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      PublishTarget(sim, "position_raw_cpp", source, Target{demand});
      sim.step(20ms);
    }
  }
  Mode Request() const {
    // What the node asked for (the flush sends neutral for an unset motor).
    return hw.motor_request("position_raw_cpp", "position_raw_cpp").mode;
  }
  Mode Applied() const {
    // What the gateway applies, after its enable and expiry gates.
    return hw.applied_motor("position_raw_cpp", "position_raw_cpp").mode;
  }
  State Latest() const {
    const auto state = sim.latest<State>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(State{});
  }

  Sim sim{Runfile("TALOS_TEST_CONFIG")};
  PositionRawCpp& node = sim.add<PositionRawCpp>("position_raw_cpp");
  SimHardware hw{sim};

  // Starts on its home switch, so the motor zeroes without moving.
  PositionRawCppTest() { SetHome(true); }
  // Normally open to ground behind the input's pull-up: closed reads false.
  void SetHome(bool closed) {
    hw.set_digital_input("position_raw_cpp", "position_raw_cpp_home", !closed);
  }
  // Powered on off the switch, unzeroed, and moving when pushed.
  void StartOffHome() {
    SetHome(false);
    hw.set_motor("position_raw_cpp", "position_raw_cpp", 0.0, -1.0);
  }
};

// REQ-SAFE-07
TEST_F(PositionRawCppTest, DrivesAtALiveLane) {
  hw.ideal_motors();
  Teleop();
  SetHome(false);  // zeroed on the switch, it leaves it
  Hold(1.5, 60ms);

  const auto request = hw.applied_motor("position_raw_cpp", "position_raw_cpp");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 1.5);
  const State state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_DOUBLE_EQ(state.position_rot(), 1.5);
  EXPECT_TRUE(state.connected());
}

// REQ-CONTRACT-25: matrix case 2, `state` still published with
// `enabled == false` while disabled. The neutral request is the
// devices flush's (REQ-SAFE-02, proved in talOS/devices), not this
// node's evidence.
TEST_F(PositionRawCppTest, DisabledRobotGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Applied(), Mode::kMotionMagic);  // driving before the disable
  hw.enable(false);
  Hold(30.0, 60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}

// REQ-CONTRACT-25: matrix case 3, the node's `state` still published, `enabled`
// false, once its lane is stale. The neutral request is the devices flush's
// (Target::get returns no target: REQ-SAFE-41, proved in talOS/devices), not
// this node's evidence.
TEST_F(PositionRawCppTest, StaleLaneGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  sim.step(150ms);  // past command_timeout_us: the lane is stale
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}

// REQ-CONTRACT-25: matrix case 4, the node's `state` still published,
// `enabled` false, once its lane is released. The neutral request is the
// devices flush's (Target::get returns no target: REQ-SAFE-41, proved in
// talOS/devices), not this node's evidence.
TEST_F(PositionRawCppTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  ReleaseTarget<Target>(sim, "position_raw_cpp", "teleop");
  sim.step(40ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  // The node's own evidence: it stopped driving the moment the lane went.
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25: matrix case 5, the node's `state` published, `enabled`
// false, while no target was ever sent. The neutral request is the devices
// flush's (Target::get returns no target: REQ-SAFE-41, proved in
// talOS/devices), not this node's evidence.
TEST_F(PositionRawCppTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25: matrix case 6, the node's `state` still published,
// `enabled` false, once the Driver Station view is stale. The neutral request
// is the devices flush's (Target::get returns no target: REQ-SAFE-41, proved
// in talOS/devices), not this node's evidence.
TEST_F(PositionRawCppTest, DriverStationLossGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  hw.stop_driver_station();  // the bridge stops forwarding DS packets
  Hold(30.0, 160ms);         // past command_timeout_us: the DS is stale
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  // The node's own evidence: it does not keep driving on its last target.
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25
TEST_F(PositionRawCppTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  hw.set_connected("position_raw_cpp", "position_raw_cpp", false);
  Hold(30.0, 40ms);
  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so
  // the node's own feedback gate is what stops it.
  ASSERT_TRUE(talos::robot_enabled(sim.node("position_raw_cpp")));
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  const State state = Latest();
  EXPECT_FALSE(state.connected());
  EXPECT_FALSE(state.enabled());
}

// REQ-SAFE-04: NaN and either infinity, each sent while driving, go neutral.
// The flush neutralizes a non-finite demand of any node, so `enabled` false
// is what shows this node refused it (a check for NaN alone would not), and
// the state it publishes stays finite.
TEST_F(PositionRawCppTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(30.0, 40ms);
    ASSERT_EQ(Applied(), Mode::kMotionMagic);  // driving before the bad demand
    Hold(bad, 40ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    const State state = Latest();
    EXPECT_FALSE(state.enabled());
    EXPECT_TRUE(std::isfinite(state.position_rot()));
  }
}

// matrix: n/a 9 (the position_raw_cpp reads no parameters)
// Once this node calls node.param(...), replace the line above with a
// BadParameterFailsConstruction test.

// REQ-SAFE-07: matrix case 10, the current mode's lane drives the node end to
// end through its Target; the other mode's lane going neutral is the
// flush's (REQ-SAFE-41).
TEST_F(PositionRawCppTest, OtherModesLaneIsIgnored) {
  Teleop();
  // Until the switch opens, no farther than kHomeMarginRot.
  SetHome(false);
  Hold(30.0, 40ms, "auto");  // autonomous's lane, live, in teleop
  EXPECT_EQ(Request(), Mode::kNeutral);
  ReleaseTarget<Target>(sim, "position_raw_cpp", "auto");
  Hold(30.0, 40ms);  // teleop's lane drives in teleop
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold(30.0, 40ms);  // teleop's lane, live, in autonomous
  EXPECT_EQ(Request(), Mode::kNeutral);
  Hold(1.0, 40ms, "auto");
  const auto request = hw.motor_request("position_raw_cpp", "position_raw_cpp");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 1.0);
}

// Matrix case 11: the node drives again on a target of the current generation.
// Refusing the earlier one is Target's and the flush's (REQ-SAFE-09 in
// talOS/devices/target_test.cc, and REQ-SAFE-41).
TEST_F(PositionRawCppTest, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);
  const std::uint64_t before = DriverStationGeneration(sim);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  // Re-enabled. SimHardware publishes the packet at its next 20 ms hook,
  // which the Sim runs after the node's tick at that instant, so the packet
  // waits for the node's next drain; a target its producer queued under the
  // earlier enable, published before that drain, arrives in the same one.
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(DriverStationGeneration(sim), before);
  PublishTarget(sim, "position_raw_cpp", "teleop", Target{30.0}, before);
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  // The same target stamped with the current generation drives at once.
  PublishTarget(sim, "position_raw_cpp", "teleop", Target{30.0});
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

// REQ-RT-06: the steady-state tick (target read, request, flush, state
// publish) allocates nothing. The target is published before the window and
// stays fresh through it (60 ms < command_timeout_us).
TEST_F(PositionRawCppTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  Hold(30.0, 40ms);
  PublishTarget(sim, "position_raw_cpp", "teleop", Target{30.0});
  AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

// The node's own homing bounds. The tests above are the node test matrix
// (tools/check_node_matrix.py in the talos repository) that every actuator
// node keeps; these guard the rules this node adds. Their times and positions
// follow the constants in
// position_raw_cpp.h: kMaxPushTicks (50 ticks, 1 s),
// kHomeMarginRot (0.15) and kMaxRot (2.0); change them together.

// REQ-DEV-01
TEST_F(PositionRawCppTest, HomingThatNeverReachesTheSwitchFails) {
  StartOffHome();  // the switch never closes, as with a cut wire
  Teleop();
  Hold(1.0, 900ms);
  ASSERT_EQ(Request(), Mode::kVoltage);  // still pushing toward the switch
  Hold(1.0, 200ms);                      // past the 1 s bound
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);
}

// REQ-DEV-01
TEST_F(PositionRawCppTest, FailureLatchesUntilDisabled) {
  StartOffHome();
  Teleop();
  Hold(1.0, 1100ms);
  ASSERT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);
  sim.step(150ms);   // the lane goes stale while the button is held
  Hold(1.0, 200ms);  // live again: no second push
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  Teleop();  // enabled again: a new homing run
  Hold(1.0, 40ms);
  EXPECT_EQ(Request(), Mode::kVoltage);
}

// REQ-DEV-01: the push bound counts every press since the last zero or
// disable. Short presses, each released before the bound, must not add up
// to more than kMaxPushTicks of pushing into the stop with a cut wire.
TEST_F(PositionRawCppTest, ShortPressesShareOnePushBound) {
  StartOffHome();  // the switch never closes, as with a cut wire
  Teleop();
  int pushing_ticks = 0;
  for (int press = 0; press < 5; ++press) {
    for (int tick = 0; tick < 15; ++tick) {  // a 0.3 s press
      Hold(1.0, 20ms);
      if (Request() == Mode::kVoltage) ++pushing_ticks;
    }
    ReleaseTarget<Target>(sim, "position_raw_cpp", "teleop");
    sim.step(40ms);
  }
  EXPECT_LE(pushing_ticks, 50);  // kMaxPushTicks, across all five presses
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);
}

// REQ-DEV-01
TEST_F(PositionRawCppTest, StuckSwitchStopsWithinTheMargin) {
  hw.ideal_motors();
  // Powered on near the top; the switch, stuck closed, zeroes it there.
  hw.set_motor("position_raw_cpp", "position_raw_cpp", 1.9, 0.0);
  Teleop();
  for (int tick = 0; tick < 10; ++tick) {
    Hold(1.5, 20ms);
    // Never more than kHomeMarginRot (0.15) above the false zero.
    EXPECT_LE(hw.motor_request("position_raw_cpp", "position_raw_cpp").demand,
              1.9 + 0.15 + 1e-9);
  }
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);

  // Recover by disabling, leave the switch and drive past kHomeMarginRot,
  // then drop the zero (motor reset) at a non-zero position with the
  // switch stuck closed: the second zero must enforce kHomeMarginRot again.
  SetHome(false);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  Teleop();
  Hold(1.0, 60ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);
  ASSERT_NEAR(Latest().position_rot(), 1.0, 1e-9);

  SetHome(true);
  hw.reset_device("position_raw_cpp", "position_raw_cpp");
  sim.step(80ms);  // past the masked reset states; re-zeroes on the switch
  ASSERT_EQ(Latest().homing(), PositionRawCppHoming::HOMED);
  for (int tick = 0; tick < 10; ++tick) {
    Hold(1.5, 20ms);
    EXPECT_LE(hw.motor_request("position_raw_cpp", "position_raw_cpp").demand,
              2.9 + 0.15 + 1e-9);
  }
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::FAILED);
}

// REQ-DEV-01: off the switch, a goal past either end of the travel
// demands that end, kMaxRot (2.0) or 0.
TEST_F(PositionRawCppTest, GoalOutsideTheTravelClampsToIt) {
  hw.ideal_motors();
  Teleop();
  SetHome(false);  // zeroed on the switch, it leaves it
  Hold(5.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("position_raw_cpp", "position_raw_cpp").demand, 2.0);
  Hold(-1.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("position_raw_cpp", "position_raw_cpp").demand, 0.0);
}

// REQ-DEV-01: the switch zeroes the motor only once it moves slower than
// kRestRps (0.05).
TEST_F(PositionRawCppTest, ZeroWaitsForRest) {
  // On the switch, still moving.
  hw.set_motor("position_raw_cpp", "position_raw_cpp", 0.0, -1.0);
  Teleop();
  Hold(1.0, 60ms);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::HOMING);
  EXPECT_EQ(Request(), Mode::kNeutral);  // on the switch: no push
  hw.set_motor("position_raw_cpp", "position_raw_cpp", 0.0, 0.0);  // at rest
  Hold(1.0, 60ms);
  EXPECT_EQ(Latest().homing(), PositionRawCppHoming::HOMED);
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

}  // namespace
}  // namespace position_raw_cpp
