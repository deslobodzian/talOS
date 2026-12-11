#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string_view>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace mujoco_rig::testing {

// Shared node-matrix test harness for single-motor velocity nodes
// (examples/mujoco_rig/main_processor/{feeder,flywheel}).
template <typename NodeT, const char* kSubsystem, const char* kMotor,
          const char* kStateTopic>
class SingleMotorMatrixFixture : public ::testing::Test {
 protected:
  using Target = typename NodeT::Target;
  using State = typename NodeT::State;
  using Mode = talos::hardware::Mode;

  void Teleop() {
    using namespace std::chrono_literals;
    namespace ds = talos::driver_station;
    hw.enable();
    hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
  }

  void Hold(double demand, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    using namespace std::chrono_literals;
    for (auto t = 0ms; t < duration; t += 20ms) {
      talos::testing::PublishTarget(sim, kSubsystem, source, Target{demand});
      sim.step(20ms);
    }
  }

  Mode Request() const { return hw.motor_request(kSubsystem, kMotor).mode; }
  Mode Applied() const { return hw.applied_motor(kSubsystem, kMotor).mode; }

  State Latest() const {
    const auto state = sim.template latest<State>(kStateTopic);
    EXPECT_TRUE(state.has_value());
    return state.value_or(State{});
  }

  void CheckDrivesAtALiveLane() {
    using namespace std::chrono_literals;
    hw.ideal_motors();
    Teleop();
    Hold(30.0, 60ms);
    const auto request = hw.applied_motor(kSubsystem, kMotor);
    EXPECT_EQ(request.mode, Mode::kVelocity);
    EXPECT_DOUBLE_EQ(request.demand, 30.0);
    const State state = Latest();
    EXPECT_TRUE(state.enabled());
    EXPECT_DOUBLE_EQ(state.velocity_rps(), 30.0);
    EXPECT_TRUE(state.connected());
  }

  void CheckDisabledRobotGoesNeutral() {
    using namespace std::chrono_literals;
    namespace ds = talos::driver_station;
    hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
    hw.enable(false);
    sim.step(10ms);
    Hold(30.0, 60ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    EXPECT_FALSE(Latest().enabled());
  }

  void CheckStaleLaneGoesNeutral() {
    using namespace std::chrono_literals;
    Teleop();
    Hold(30.0, 40ms);
    ASSERT_EQ(Request(), Mode::kVelocity);
    sim.step(150ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    EXPECT_FALSE(Latest().enabled());
  }

  void CheckReleasedLaneGoesNeutral() {
    using namespace std::chrono_literals;
    Teleop();
    Hold(30.0, 40ms);
    ASSERT_EQ(Request(), Mode::kVelocity);
    talos::testing::ReleaseTarget<Target>(sim, kSubsystem, "teleop");
    sim.step(40ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    EXPECT_FALSE(Latest().enabled());
  }

  void CheckNeverSentGoesNeutral() {
    using namespace std::chrono_literals;
    Teleop();
    sim.step(60ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    EXPECT_FALSE(Latest().enabled());
  }

  void CheckDriverStationLossGoesNeutral() {
    using namespace std::chrono_literals;
    Teleop();
    Hold(30.0, 40ms);
    ASSERT_EQ(Request(), Mode::kVelocity);
    hw.stop_driver_station();
    Hold(30.0, 160ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    EXPECT_FALSE(Latest().enabled());
  }

  void CheckDisconnectedFeedbackGoesNeutral() {
    using namespace std::chrono_literals;
    Teleop();
    Hold(30.0, 40ms);
    ASSERT_EQ(Request(), Mode::kVelocity);
    hw.set_connected(kSubsystem, kMotor, false);
    Hold(30.0, 40ms);
    ASSERT_TRUE(talos::robot_enabled(sim.node(kSubsystem)));
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    const State state = Latest();
    EXPECT_FALSE(state.connected());
    EXPECT_FALSE(state.enabled());
  }

  void CheckNonFiniteDemandGoesNeutral() {
    using namespace std::chrono_literals;
    hw.ideal_motors();
    Teleop();
    for (const double demand : {std::numeric_limits<double>::quiet_NaN(),
                                std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity()}) {
      SCOPED_TRACE(demand);
      Hold(30.0, 40ms);
      ASSERT_EQ(Applied(), Mode::kVelocity);
      Hold(demand, 40ms);
      EXPECT_EQ(Request(), Mode::kNeutral);
      EXPECT_EQ(Applied(), Mode::kNeutral);
      const State state = Latest();
      EXPECT_FALSE(state.enabled());
      EXPECT_TRUE(std::isfinite(state.velocity_rps()));
    }
  }

  void CheckOtherModesLaneIsIgnored() {
    using namespace std::chrono_literals;
    namespace ds = talos::driver_station;
    Teleop();
    Hold(30.0, 40ms, "auto");
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    talos::testing::ReleaseTarget<Target>(sim, kSubsystem, "auto");

    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim.step(10ms);
    Hold(30.0, 40ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    Hold(20.0, 40ms, "auto");
    const auto request = hw.applied_motor(kSubsystem, kMotor);
    EXPECT_EQ(request.mode, Mode::kVelocity);
    EXPECT_DOUBLE_EQ(request.demand, 20.0);
  }

  void CheckEarlierGenerationTargetIsIgnored() {
    using namespace std::chrono_literals;
    namespace ds = talos::driver_station;
    Teleop();
    Hold(30.0, 40ms);
    ASSERT_EQ(Request(), Mode::kVelocity);
    const std::uint64_t before = talos::testing::DriverStationGeneration(sim);
    hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
    sim.step(40ms);
    hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(20ms);
    ASSERT_NE(talos::testing::DriverStationGeneration(sim), before);
    talos::testing::PublishTarget(sim, kSubsystem, "teleop", Target{30.0},
                                  before);
    sim.step(20ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    talos::testing::PublishTarget(sim, kSubsystem, "teleop", Target{30.0});
    sim.step(20ms);
    EXPECT_EQ(Request(), Mode::kVelocity);
    EXPECT_EQ(Applied(), Mode::kVelocity);
  }

  void CheckUpdateDoesNotAllocate() {
    using namespace std::chrono_literals;
    if (const auto why = talos::testing::AllocationProbe::Unsupported();
        !why.empty()) {
      GTEST_SKIP() << why;
    }
    Teleop();
    Hold(30.0, 40ms);
    talos::testing::PublishTarget(sim, kSubsystem, "teleop", Target{30.0});
    talos::testing::AllocationProbe probe;
    probe.start();
    sim.step(60ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    EXPECT_EQ(Request(), Mode::kVelocity);
  }

  talos::testing::Sim sim{talos::testing::RunfileFromEnv("TALOS_TEST_CONFIG")};
  NodeT& node = sim.template add<NodeT>(kSubsystem);
  talos::testing::SimHardware hw{sim};
};

}  // namespace mujoco_rig::testing
