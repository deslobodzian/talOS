#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "position_cpp/position_cpp.h"
#include "position_cpp/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace position_cpp {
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
class PositionCppTest : public ::testing::Test {
 protected:
  using Target = PositionCpp::Target;
  using State = PositionCpp::State;

  // An enabled teleop robot: the default policy reads the teleop lane.
  void Teleop() {
    hw.enable();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    // The mode is current before any lane arrives, and a motor on its home
    // switch has zeroed (home_samples ticks).
    sim.step(60ms);
  }
  // Holds a lane the way a producer does: republished every 20 ms.
  void Hold(double demand, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      PublishTarget(sim, "position_cpp", source, Target{demand});
      sim.step(20ms);
    }
  }
  Mode Request() const {
    // What the node asked for (the flush sends neutral for an unset motor).
    return hw.motor_request("position_cpp", "position_cpp").mode;
  }
  Mode Applied() const {
    // What the gateway applies, after its enable and expiry gates.
    return hw.applied_motor("position_cpp", "position_cpp").mode;
  }
  State Latest() const {
    const auto state = sim.latest<State>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(State{});
  }

  Sim sim{Runfile("TALOS_TEST_CONFIG")};
  PositionCpp& node = sim.add<PositionCpp>("position_cpp");
  SimHardware hw{sim};

  // Starts on its home switch, so the motor zeroes without moving.
  PositionCppTest() { SetHome(true); }
  // Normally open to ground behind the input's pull-up: closed reads false.
  void SetHome(bool closed) {
    hw.set_digital_input("position_cpp", "position_cpp_home", !closed);
  }
  // Powered on off the switch, unzeroed, and moving when pushed.
  void StartOffHome() {
    SetHome(false);
    hw.set_motor("position_cpp", "position_cpp", 0.0, -1.0);
  }
};

// REQ-SAFE-07
TEST_F(PositionCppTest, DrivesAtALiveLane) {
  hw.ideal_motors();
  Teleop();
  SetHome(false);  // zeroed on the switch, it leaves it
  Hold(30.0, 60ms);

  const auto request = hw.applied_motor("position_cpp", "position_cpp");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 30.0);
  const State state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_DOUBLE_EQ(state.position_rot(), 30.0);
  EXPECT_TRUE(state.connected());
}

// REQ-CONTRACT-25: matrix case 2, `state` still published with
// `enabled == false` while disabled. The neutral request is the
// devices flush's (REQ-SAFE-02, proved in talOS/devices), not this
// node's evidence.
TEST_F(PositionCppTest, DisabledRobotGoesNeutral) {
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
TEST_F(PositionCppTest, StaleLaneGoesNeutral) {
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
TEST_F(PositionCppTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  ReleaseTarget<Target>(sim, "position_cpp", "teleop");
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
TEST_F(PositionCppTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25: matrix case 6, the node's `state` still published,
// `enabled` false, once the Driver Station view is stale. The neutral request
// is the devices flush's (Target::get returns no target: REQ-SAFE-41, proved
// in talOS/devices), not this node's evidence.
TEST_F(PositionCppTest, DriverStationLossGoesNeutral) {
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
TEST_F(PositionCppTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(30.0, 40ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  hw.set_connected("position_cpp", "position_cpp", false);
  Hold(30.0, 40ms);
  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so
  // the node's own feedback gate is what stops it.
  ASSERT_TRUE(talos::robot_enabled(sim.node("position_cpp")));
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
TEST_F(PositionCppTest, NonFiniteDemandGoesNeutral) {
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

// matrix: n/a 9 (PositionMechanism's parameters, tested in talos)

// REQ-SAFE-07: matrix case 10, the current mode's lane drives the node end to
// end through its Target; the other mode's lane going neutral is the
// flush's (REQ-SAFE-41).
TEST_F(PositionCppTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(30.0, 40ms, "auto");  // autonomous's lane, live, in teleop
  EXPECT_EQ(Request(), Mode::kNeutral);
  ReleaseTarget<Target>(sim, "position_cpp", "auto");
  Hold(30.0, 40ms);  // teleop's lane drives in teleop
  ASSERT_EQ(Request(), Mode::kMotionMagic);

  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold(30.0, 40ms);  // teleop's lane, live, in autonomous
  EXPECT_EQ(Request(), Mode::kNeutral);
  Hold(20.0, 40ms, "auto");
  const auto request = hw.motor_request("position_cpp", "position_cpp");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 20.0);
}

// Matrix case 11: the node drives again on a target of the current generation.
// Refusing the earlier one is Target's and the flush's (REQ-SAFE-09 in
// talOS/devices/target_test.cc, and REQ-SAFE-41).
TEST_F(PositionCppTest, EarlierGenerationTargetIsIgnored) {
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
  PublishTarget(sim, "position_cpp", "teleop", Target{30.0}, before);
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  // The same target stamped with the current generation drives at once.
  PublishTarget(sim, "position_cpp", "teleop", Target{30.0});
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

// REQ-RT-06: the steady-state tick (target read, request, flush, state
// publish) allocates nothing. The target is published before the window and
// stays fresh through it (60 ms < command_timeout_us).
TEST_F(PositionCppTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  Hold(30.0, 40ms);
  PublishTarget(sim, "position_cpp", "teleop", Target{30.0});
  AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

// The mechanism library's behaviour. The tests from here to the end
// cover what talos::mechanisms::PositionMechanism does for this node: it
// homes on the switch before the first goal, counts positions from there,
// clamps goals to min_rot..max_rot and latches FAILED when homing does not
// move. If you drive the Motor yourself instead, replace them with tests of
// your own behaviour. The tests above are the node test matrix
// (tools/check_node_matrix.py in the talos repository) that every actuator
// node keeps; they expect Motion Magic requests (Mode::kMotionMagic),
// PositionMechanism's mode, so change that if your node drives another, and
// replace the matrix's n/a 9 with BadParameterFailsConstruction once the node
// reads parameters of its own.
//
// The values are testdata/position_cpp.toml's.
constexpr double kHomingVolts = -1.0;
constexpr double kMaxRot = 100.0;

// REQ-SAFE-36
TEST_F(PositionCppTest, HomesBeforeTheFirstGoal) {
  StartOffHome();
  hw.ideal_motors();
  Teleop();
  Hold(30.0, 60ms);  // toward the switch, not to 30 in the power-on frame
  auto request = hw.motor_request("position_cpp", "position_cpp");
  EXPECT_EQ(request.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(request.demand, kHomingVolts);
  EXPECT_EQ(Latest().homing(), PositionCppHoming::HOMING);

  // The switch closes 0.5 rotations below where the motor powered on: that
  // is position 0, and targets go out in that frame, clamped to the travel.
  hw.set_motor("position_cpp", "position_cpp", -0.5, 0.0);
  // It zeroes after home_samples (3) consecutive closed readings.
  SetHome(true);
  Hold(30.0, 60ms);
  SetHome(false);  // the motor leaves the switch
  Hold(30.0, 20ms);
  request = hw.motor_request("position_cpp", "position_cpp");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 30.0 - 0.5);
  EXPECT_EQ(Latest().homing(), PositionCppHoming::HOMED);
  Hold(1000.0, 40ms);
  request = hw.motor_request("position_cpp", "position_cpp");
  EXPECT_DOUBLE_EQ(request.demand, kMaxRot - 0.5);
  Hold(-5.0, 40ms);
  request = hw.motor_request("position_cpp", "position_cpp");
  EXPECT_DOUBLE_EQ(request.demand, -0.5);  // position 0
}

// REQ-SAFE-36
TEST_F(PositionCppTest, HomingThatDoesNotMoveFails) {
  SetHome(false);  // velocity stays 0
  Teleop();
  Hold(30.0, 100ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  Hold(30.0, 200ms);  // past homing_stall_us (200 ms)
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), PositionCppHoming::FAILED);
}

}  // namespace
}  // namespace position_cpp
