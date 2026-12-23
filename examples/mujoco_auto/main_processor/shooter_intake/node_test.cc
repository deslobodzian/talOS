#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

#include "examples/mujoco_auto/main_processor/shooter_intake/shooter_intake.h"
#include "shooter_intake/shooter_intake_message_generated.h"
#include "shooter_intake/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace shooter_intake {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::ScopedTempDir;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr char kSubsystem[] = "shooter_intake";
constexpr double kRollerDemandRps = 20.0;
constexpr double kFeederDemandRps = 30.0;
constexpr double kFlywheelDemandRps = 42.0;

std::string ConfigPath() {
  return talos::testing::RunfileFromEnv("TALOS_TEST_CONFIG");
}

class ShooterIntakeNodeTest : public ::testing::Test {
 protected:
  void Teleop() {
    hw.enable();
    hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
  }

  void Auto() {
    hw.enable();
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim.step(10ms);
  }

  void Hold(const ShooterIntakeTarget& target,
            std::chrono::milliseconds duration, const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      talos::testing::PublishTarget(sim, kSubsystem, source, target);
      sim.step(20ms);
    }
  }

  ShooterIntakeState Latest() const {
    const auto state = sim.latest<ShooterIntakeState>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(ShooterIntakeState{});
  }

  void ExpectAllNeutral() const {
    for (const char* motor : {"roller", "feeder", "flywheel"}) {
      EXPECT_EQ(hw.motor_request(kSubsystem, motor).mode, Mode::kNeutral)
          << motor;
      EXPECT_EQ(hw.applied_motor(kSubsystem, motor).mode, Mode::kNeutral)
          << motor;
    }
  }

  Sim sim{ConfigPath()};
  ShooterIntake& node = sim.add<ShooterIntake>(kSubsystem);
  SimHardware hw{sim};
};

// REQ-SAFE-07
TEST_F(ShooterIntakeNodeTest, DrivesAtALiveLane) {
  hw.ideal_motors();
  Teleop();
  Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                           kFlywheelDemandRps},
       60ms);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "roller").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.applied_motor(kSubsystem, "roller").demand,
                   kRollerDemandRps);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "feeder").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.applied_motor(kSubsystem, "feeder").demand,
                   kFeederDemandRps);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.applied_motor(kSubsystem, "flywheel").demand,
                   kFlywheelDemandRps);
  const ShooterIntakeState state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_TRUE(state.connected());
  EXPECT_TRUE(state.flywheel_at_speed());
  EXPECT_DOUBLE_EQ(state.flywheel_rps(), kFlywheelDemandRps);
}

// REQ-CONTRACT-25
TEST_F(ShooterIntakeNodeTest, DisabledRobotGoesNeutral) {
  hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
  hw.enable(false);
  sim.step(10ms);
  Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                           kFlywheelDemandRps},
       60ms);
  ExpectAllNeutral();
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25
TEST_F(ShooterIntakeNodeTest, StaleLaneGoesNeutral) {
  Teleop();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms);
  ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  sim.step(150ms);
  ExpectAllNeutral();
  EXPECT_FALSE(Latest().enabled());
}

TEST_F(ShooterIntakeNodeTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms);
  ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  talos::testing::ReleaseTarget<ShooterIntakeTarget>(sim, kSubsystem, "teleop");
  sim.step(40ms);
  ExpectAllNeutral();
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25
TEST_F(ShooterIntakeNodeTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  ExpectAllNeutral();
  EXPECT_FALSE(Latest().enabled());
}

TEST_F(ShooterIntakeNodeTest, DriverStationLossGoesNeutral) {
  Teleop();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms);
  ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  hw.stop_driver_station();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 160ms);
  ExpectAllNeutral();
  EXPECT_FALSE(Latest().enabled());
}

// REQ-CONTRACT-25
TEST_F(ShooterIntakeNodeTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                           kFlywheelDemandRps},
       40ms);
  ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  hw.set_connected(kSubsystem, "feeder", false);
  Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                           kFlywheelDemandRps},
       40ms);
  ExpectAllNeutral();
  const ShooterIntakeState state = Latest();
  EXPECT_FALSE(state.connected());
  EXPECT_FALSE(state.enabled());
}

// REQ-SAFE-04
TEST_F(ShooterIntakeNodeTest, NonFiniteDemandGoesNeutral) {
  hw.ideal_motors();
  Teleop();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                             kFlywheelDemandRps},
         40ms);
    ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
    Hold(ShooterIntakeTarget{kRollerDemandRps, bad, kFlywheelDemandRps}, 40ms);
    ExpectAllNeutral();
    EXPECT_FALSE(Latest().enabled());
  }
}

// REQ-CONTRACT-18
TEST(ShooterIntakeParamTest, BadParameterFailsConstruction) {
  const std::filesystem::path src = ConfigPath();
  const std::string base =
      talos::testing::ReadTextFile(src.parent_path() / "shooter_intake.toml");
  for (const char* replace :
       {"flywheel_tolerance_rps = 0.0", "flywheel_tolerance_rps = -2.0",
        "flywheel_tolerance_rps = nan"}) {
    SCOPED_TRACE(replace);
    ScopedTempDir tmp;
    std::filesystem::copy_file(src, tmp.file("robot.toml"));
    std::string edited = base;
    const std::string find = "flywheel_tolerance_rps = 3.0";
    const std::size_t pos = edited.find(find);
    ASSERT_NE(pos, std::string::npos);
    edited.replace(pos, find.size(), replace);
    talos::testing::WriteTextFile(tmp.file("shooter_intake.toml"), edited);
    Sim bad_sim{tmp.file("robot.toml").string()};
    EXPECT_THROW(bad_sim.add<ShooterIntake>(kSubsystem), std::invalid_argument);
  }
}

// REQ-SAFE-07
TEST_F(ShooterIntakeNodeTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms, "auto");
  ExpectAllNeutral();
  talos::testing::ReleaseTarget<ShooterIntakeTarget>(sim, kSubsystem, "auto");

  Auto();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms, "teleop");
  ExpectAllNeutral();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms, "auto");
  EXPECT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "roller").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "feeder").mode, Mode::kNeutral);
}

TEST_F(ShooterIntakeNodeTest, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, 40ms);
  ASSERT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
  const std::uint64_t before = talos::testing::DriverStationGeneration(sim);
  hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
  sim.step(40ms);
  hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(talos::testing::DriverStationGeneration(sim), before);
  talos::testing::PublishTarget(
      sim, kSubsystem, "teleop",
      ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps}, before);
  sim.step(20ms);
  ExpectAllNeutral();
  talos::testing::PublishTarget(
      sim, kSubsystem, "teleop",
      ShooterIntakeTarget{0.0, 0.0, kFlywheelDemandRps});
  sim.step(20ms);
  EXPECT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
}

// REQ-RT-06
TEST_F(ShooterIntakeNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Teleop();
  Hold(ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                           kFlywheelDemandRps},
       40ms);
  talos::testing::PublishTarget(
      sim, kSubsystem, "teleop",
      ShooterIntakeTarget{kRollerDemandRps, kFeederDemandRps,
                          kFlywheelDemandRps});
  talos::testing::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(hw.applied_motor(kSubsystem, "flywheel").mode, Mode::kVelocity);
}

// REQ-DEV-37
TEST_F(ShooterIntakeNodeTest, ReportsActiveLowBeamBreakSensors) {
  hw.set_digital_input(kSubsystem, "intake_beam", true);
  hw.set_digital_input(kSubsystem, "beam_break", true);
  sim.step(20ms);
  EXPECT_FALSE(Latest().intake_beam_closed());
  EXPECT_FALSE(Latest().beam_break_closed());

  hw.set_digital_input(kSubsystem, "intake_beam", false);
  hw.set_digital_input(kSubsystem, "beam_break", false);
  sim.step(20ms);
  EXPECT_TRUE(Latest().intake_beam_closed());
  EXPECT_TRUE(Latest().beam_break_closed());
}

}  // namespace
}  // namespace shooter_intake
