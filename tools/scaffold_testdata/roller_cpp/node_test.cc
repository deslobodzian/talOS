#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "roller_cpp/roller_cpp.h"
#include "roller_cpp/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace roller_cpp {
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
class RollerCppTest : public ::testing::Test {
 protected:
  using Command = RollerCpp::Command;
  using Target = RollerCpp::Target;
  using Phase = RollerCpp::Phase;
  using State = RollerCpp::State;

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
      PublishTarget(sim, "roller_cpp", source, Target{command});
      sim.step(20ms);
    }
  }
  void SetPiece(bool present) {
    hw.set_digital_input("roller_cpp", "roller_cpp_sensor", present);
  }
  Mode Request() const {
    // What the node asked for (the flush sends neutral for an unset motor).
    return hw.motor_request("roller_cpp", "roller_cpp").mode;
  }
  Mode Applied() const {
    // What the gateway applies, after its enable and expiry gates.
    return hw.applied_motor("roller_cpp", "roller_cpp").mode;
  }
  State Latest() const {
    const auto state = sim.latest<State>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(State{});
  }

  Sim sim{Runfile("TALOS_TEST_CONFIG")};
  RollerCpp& node = sim.add<RollerCpp>("roller_cpp");
  SimHardware hw{sim};
};

// REQ-SAFE-07, REQ-SAFE-38
TEST_F(RollerCppTest, DrivesAtALiveLane) {
  Teleop();
  Hold(Command::INTAKE, 60ms);
  auto applied = hw.applied_motor("roller_cpp", "roller_cpp");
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
  applied = hw.applied_motor("roller_cpp", "roller_cpp");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, 1.0);
  state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_TRUE(state.piece_present());
  EXPECT_EQ(state.phase(), Phase::HOLDING);

  Hold(Command::EJECT, 40ms);
  applied = hw.applied_motor("roller_cpp", "roller_cpp");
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
TEST_F(RollerCppTest, DisabledRobotGoesNeutral) {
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
TEST_F(RollerCppTest, StaleLaneGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);

  sim.step(150ms);  // past command_timeout_us: the lane is stale
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 4, released lane goes neutral.
TEST_F(RollerCppTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);

  ReleaseTarget<Target>(sim, "roller_cpp", "teleop");
  sim.step(40ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 5, never-sent lane stays neutral.
TEST_F(RollerCppTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25, REQ-SAFE-38: matrix case 6, Driver Station loss goes
// neutral.
TEST_F(RollerCppTest, DriverStationLossGoesNeutral) {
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
TEST_F(RollerCppTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  ASSERT_TRUE(Latest().sensor_connected());

  hw.set_connected("roller_cpp", "roller_cpp_sensor", false);
  Hold(Command::INTAKE, 40ms);
  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so the
  // roller's own sensor-validity gate is what stops intaking.
  ASSERT_TRUE(talos::robot_enabled(sim.node("roller_cpp")));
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
TEST_F(RollerCppTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(Command::INTAKE, 40ms, "auto");  // autonomous's lane, live, in teleop
  EXPECT_EQ(Request(), Mode::kNeutral);
  ReleaseTarget<Target>(sim, "roller_cpp", "auto");
  Hold(Command::INTAKE, 40ms);  // teleop's lane drives in teleop
  ASSERT_EQ(Request(), Mode::kVoltage);

  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold(Command::INTAKE, 40ms);  // teleop's lane, live, in autonomous
  EXPECT_EQ(Request(), Mode::kNeutral);
  Hold(Command::INTAKE, 40ms, "auto");
  const auto request = hw.motor_request("roller_cpp", "roller_cpp");
  EXPECT_EQ(request.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(request.demand, 6.0);
}

// Matrix case 11: the node drives again on a target of the current generation.
// Refusing the earlier one is Target's and the flush's (REQ-SAFE-09 in
// talOS/devices/target_test.cc, and REQ-SAFE-41).
TEST_F(RollerCppTest, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  const std::uint64_t before = DriverStationGeneration(sim);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(DriverStationGeneration(sim), before);
  PublishTarget(sim, "roller_cpp", "teleop", Target{Command::INTAKE}, before);
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  PublishTarget(sim, "roller_cpp", "teleop", Target{Command::INTAKE});
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kVoltage);
}

// REQ-RT-06: the steady-state tick (target read, request, flush, state
// publish) allocates nothing.
TEST_F(RollerCppTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  Hold(Command::INTAKE, 40ms);
  PublishTarget(sim, "roller_cpp", "teleop", Target{Command::INTAKE});
  AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Request(), Mode::kVoltage);
}

// REQ-SAFE-38: feeding a held piece drives feed_v for feed_us, then idles.
TEST_F(RollerCppTest, FeedsAHeldPiece) {
  SetPiece(true);
  Teleop();
  Hold(Command::INTAKE, 40ms);
  ASSERT_EQ(Latest().phase(), Phase::HOLDING);
  Hold(Command::FEED, 40ms);
  const auto applied = hw.applied_motor("roller_cpp", "roller_cpp");
  EXPECT_EQ(applied.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(applied.demand, 10.0);
  EXPECT_EQ(Latest().phase(), Phase::FEEDING);

  SetPiece(false);
  Hold(Command::FEED, 100ms);  // past feed_us (100 ms)
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().phase(), Phase::IDLE);
}

}  // namespace
}  // namespace roller_cpp
