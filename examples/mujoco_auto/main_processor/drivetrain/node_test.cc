#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "examples/mujoco_auto/main_processor/drivetrain/drivetrain.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace mujoco_auto {
namespace {

using namespace std::chrono_literals;
using ::drivetrain::BuildSwerveGeometry;
using ::drivetrain::ChassisTarget;
using ::drivetrain::DrivetrainState;
using ::drivetrain::SwerveGeometry;
using ::drivetrain::SwerveModule;
using talos::hardware::Mode;
using talos::testing::ScopedTempDir;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kTau = 2.0 * std::numbers::pi;
constexpr auto kClockConvergeMs = 60ms;
constexpr double kInitialXM = 3.4;
constexpr double kInitialYM = 5.3;
constexpr double kInitialYawRad = 2.705;
constexpr double kFieldLengthM = 16.0;
constexpr double kFieldWidthM = 8.0;

std::string ConfigPath() {
  return talos::testing::RunfileFromEnv("TALOS_TEST_CONFIG");
}

ds::DriverStationData DsState(std::uint32_t flags,
                              ds::Alliance alliance = ds::Alliance::kBlue) {
  ds::DriverStationData data = talos::testing::DsPacket(flags);
  data.fms.alliance = alliance;
  return data;
}

class DrivetrainNodeTest : public ::testing::Test {
 protected:
  void Teleop(ds::Alliance alliance = ds::Alliance::kBlue) {
    hw.enable();
    hw.set_driver_station(DsState(ds::kEnabled | ds::kTeleop, alliance));
    sim.step(10ms);
  }

  void Auto(ds::Alliance alliance = ds::Alliance::kBlue) {
    hw.enable();
    hw.set_driver_station(DsState(ds::kEnabled | ds::kAutonomous, alliance));
    sim.step(10ms);
  }

  void Hold(const ChassisTarget& target, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    for (auto t = 0ms; t < duration; t += 20ms) {
      talos::testing::PublishTarget(sim, "drivetrain", source, target);
      sim.step(20ms);
    }
  }

  DrivetrainState State() const {
    const auto state =
        sim.latest<DrivetrainState>(::drivetrain::topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(DrivetrainState{});
  }

  geometry::PoseEstimate Pose() const {
    const auto pose = sim.latest<geometry::PoseEstimate>(kDrivetrainPoseTopic);
    EXPECT_TRUE(pose.has_value());
    return pose.value_or(geometry::PoseEstimate{});
  }

  void ExpectAllNeutral() const {
    for (const SwerveModule& mod : geometry.modules) {
      EXPECT_EQ(hw.motor_request("drivetrain", mod.drive).mode, Mode::kNeutral)
          << mod.name;
      EXPECT_EQ(hw.motor_request("drivetrain", mod.steer).mode, Mode::kNeutral)
          << mod.name;
      EXPECT_EQ(hw.applied_motor("drivetrain", mod.drive).mode, Mode::kNeutral)
          << mod.name;
      EXPECT_EQ(hw.applied_motor("drivetrain", mod.steer).mode, Mode::kNeutral)
          << mod.name;
    }
  }

  Sim sim{ConfigPath()};
  Drivetrain& node = sim.add<Drivetrain>("drivetrain");
  SimHardware hw{sim};
  const SwerveGeometry geometry = BuildSwerveGeometry(
      talos::config::ParseRobotConfig(ConfigPath()), "drivetrain");
};

// REQ-SAFE-07
TEST_F(DrivetrainNodeTest, DrivesAtALiveLane) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  const double expected_rps = 1.0 / (kTau * geometry.modules[0].wheel_radius_m);
  for (const SwerveModule& mod : geometry.modules) {
    EXPECT_EQ(hw.applied_motor("drivetrain", mod.drive).mode, Mode::kVelocity)
        << mod.name;
    EXPECT_NEAR(hw.applied_motor("drivetrain", mod.drive).demand, expected_rps,
                1e-9)
        << mod.name;
    EXPECT_EQ(hw.applied_motor("drivetrain", mod.steer).mode, Mode::kPosition)
        << mod.name;
  }
  EXPECT_TRUE(State().enabled());
}

// REQ-CONTRACT-25
TEST_F(DrivetrainNodeTest, DisabledRobotGoesNeutral) {
  hw.set_driver_station(DsState(ds::kEnabled | ds::kTeleop));
  hw.enable(false);
  sim.step(10ms);
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 60ms);
  ExpectAllNeutral();
  EXPECT_FALSE(State().enabled());
}

// REQ-CONTRACT-25
TEST_F(DrivetrainNodeTest, StaleLaneGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
  sim.step(150ms);
  ExpectAllNeutral();
}

TEST_F(DrivetrainNodeTest, ReleasedLaneGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
  talos::testing::ReleaseTarget<ChassisTarget>(sim, "drivetrain", "teleop");
  sim.step(40ms);
  ExpectAllNeutral();
}

// REQ-CONTRACT-25
TEST_F(DrivetrainNodeTest, NeverSentGoesNeutral) {
  Teleop();
  sim.step(60ms);
  ExpectAllNeutral();
}

TEST_F(DrivetrainNodeTest, DriverStationLossGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
  hw.stop_driver_station();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 160ms);
  ExpectAllNeutral();
}

// REQ-CONTRACT-25
TEST_F(DrivetrainNodeTest, DisconnectedFeedbackGoesNeutral) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
  // Disconnect three modules so fewer than two remain live (fail-closed).
  hw.set_connected("drivetrain", "front_left_drive", false);
  hw.set_connected("drivetrain", "front_right_drive", false);
  hw.set_connected("drivetrain", "back_left_drive", false);
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ExpectAllNeutral();
}

// REQ-SAFE-04
TEST_F(DrivetrainNodeTest, NonFiniteDemandGoesNeutral) {
  Teleop();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
    ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
              Mode::kVelocity);
    Hold(ChassisTarget{bad, 0.0, 0.0}, 40ms);
    ExpectAllNeutral();
  }
}

// REQ-CONTRACT-18
TEST(DrivetrainParamTest, BadParameterFailsConstruction) {
  const std::filesystem::path src = ConfigPath();
  const std::string base_dt =
      talos::testing::ReadTextFile(src.parent_path() / "drivetrain.toml");
  const struct {
    const char* find;
    const char* replace;
  } cases[] = {
      {"max_steer_radps = 24.0", "max_steer_radps = 0.0"},
      {"max_steer_radps = 24.0", "max_steer_radps = nan"},
      {"initial_x_m = 3.4", "initial_x_m = nan"},
      {"alliance_flip = \"rotate\"", "alliance_flip = \"diagonal\""},
  };
  for (const auto& row : cases) {
    SCOPED_TRACE(row.replace);
    ScopedTempDir tmp;
    std::filesystem::copy_file(src, tmp.file("robot.toml"));
    std::string edited = base_dt;
    const std::size_t pos = edited.find(row.find);
    ASSERT_NE(pos, std::string::npos);
    edited.replace(pos, std::string_view{row.find}.size(), row.replace);
    talos::testing::WriteTextFile(tmp.file("drivetrain.toml"), edited);
    Sim bad_sim{tmp.file("robot.toml").string()};
    EXPECT_THROW(bad_sim.add<Drivetrain>("drivetrain"), std::invalid_argument);
  }
}

// REQ-SAFE-07
TEST_F(DrivetrainNodeTest, OtherModesLaneIsIgnored) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms, "auto");
  ExpectAllNeutral();
  talos::testing::ReleaseTarget<ChassisTarget>(sim, "drivetrain", "auto");

  Auto();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms, "teleop");
  ExpectAllNeutral();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms, "auto");
  EXPECT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
}

TEST_F(DrivetrainNodeTest, EarlierGenerationTargetIsIgnored) {
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  ASSERT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
  const std::uint64_t before = talos::testing::DriverStationGeneration(sim);
  hw.set_driver_station(DsState(ds::kTeleop));
  sim.step(40ms);
  hw.set_driver_station(DsState(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(talos::testing::DriverStationGeneration(sim), before);
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{1.0, 0.0, 0.0}, before);
  sim.step(20ms);
  ExpectAllNeutral();
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{1.0, 0.0, 0.0});
  sim.step(20ms);
  EXPECT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
}

// REQ-RT-06
TEST_F(DrivetrainNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  hw.ideal_motors();
  hw.set_driver_station(DsState(ds::kTeleop, ds::Alliance::kBlue));
  sim.step(kClockConvergeMs);
  Teleop();
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 40ms);
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{1.0, 0.0, 0.0});
  talos::testing::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(hw.applied_motor("drivetrain", "front_left_drive").mode,
            Mode::kVelocity);
}

// REQ-DEV-37
// REQ-DEV-41
TEST_F(DrivetrainNodeTest, SeedsPoseForBlueAndRedAndIntegratesWheelOdometry) {
  hw.ideal_motors();
  // Disabled Red alliance seeds the 180-deg rotated pose.
  hw.set_driver_station(DsState(ds::kAutonomous, ds::Alliance::kRed));
  sim.step(kClockConvergeMs);
  const geometry::PoseEstimate red_seed = Pose();
  EXPECT_TRUE(red_seed.valid());
  EXPECT_TRUE(red_seed.localized());
  EXPECT_NEAR(red_seed.pose().x_m(), kFieldLengthM - kInitialXM, 1e-4);
  EXPECT_NEAR(red_seed.pose().y_m(), kFieldWidthM - kInitialYM, 1e-4);
  EXPECT_NEAR(
      red_seed.pose().yaw_rad(),
      frc::pose_estimator::WrapAngleRad(kInitialYawRad + std::numbers::pi),
      1e-4);

  // Switching to Blue while still disabled updates the seed.
  hw.set_driver_station(DsState(ds::kAutonomous, ds::Alliance::kBlue));
  sim.step(20ms);
  const geometry::PoseEstimate blue_seed = Pose();
  EXPECT_TRUE(blue_seed.valid());
  EXPECT_TRUE(blue_seed.localized());
  EXPECT_NEAR(blue_seed.pose().x_m(), kInitialXM, 1e-4);
  EXPECT_NEAR(blue_seed.pose().y_m(), kInitialYM, 1e-4);
  EXPECT_NEAR(blue_seed.pose().yaw_rad(), kInitialYawRad, 1e-4);

  // Enable and drive forward (+vx in body frame): odometry moves along heading.
  Auto(ds::Alliance::kBlue);
  Hold(ChassisTarget{1.0, 0.0, 0.0}, 200ms, "auto");
  const geometry::PoseEstimate moved = Pose();
  EXPECT_TRUE(moved.valid());
  EXPECT_TRUE(moved.localized());
  const double dx = moved.pose().x_m() - blue_seed.pose().x_m();
  const double dy = moved.pose().y_m() - blue_seed.pose().y_m();
  EXPECT_GT(std::hypot(dx, dy), 0.10);
  // Heading is ~2.705 rad (quadrant II), so forward motion moves -X and +Y.
  EXPECT_LT(dx, -0.05);
  EXPECT_GT(dy, 0.02);
}

}  // namespace
}  // namespace mujoco_auto
