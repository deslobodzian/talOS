#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "drivetrain/drive_message_generated.h"
#include "examples/mujoco_auto/main_processor/autonomous/autonomous.h"
#include "frc/autonomous/progress.h"
#include "geometry/geometry_generated.h"
#include "nlohmann/json.hpp"
#include "shooter_intake/shooter_intake_message_generated.h"
#include "shooter_intake/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"

namespace mujoco_auto {
namespace {

using namespace std::chrono_literals;
using ::drivetrain::ChassisTarget;
using shooter_intake::ShooterIntakeState;
using shooter_intake::ShooterIntakeTarget;
using talos::testing::LatestTarget;
using talos::testing::ScopedTempDir;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kStartXM = 4.6;
constexpr double kStartYM = -1.3;
constexpr double kStartYawRad = -0.4366;
constexpr double kGoalXM = 5.6;
constexpr double kGoalYM = -1.3;

std::string g_progress_object;

struct ScopedProgressShm {
  ScopedProgressShm() {
    static std::atomic<std::uint64_t> counter{0};
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    name = "/mujoco_auto/" + std::string{info->test_suite_name()} + "/" +
           std::string{info->name()} + "/" + std::to_string(++counter);
    frc::autonomous::UnlinkProgressShm(name);
    g_progress_object = name;
  }
  ~ScopedProgressShm() {
    frc::autonomous::UnlinkProgressShm(name);
    g_progress_object.clear();
  }
  std::string name;
};

struct IsolatedAutonomous : Autonomous {
  explicit IsolatedAutonomous(talos::Node& node)
      : Autonomous(node, g_progress_object) {}
};

std::string ConfigPath() {
  return talos::testing::RunfileFromEnv("TALOS_TEST_CONFIG");
}

ds::DriverStationData DsState(std::uint32_t flags,
                              ds::Alliance alliance = ds::Alliance::kBlue) {
  ds::DriverStationData data = talos::testing::DsPacket(flags);
  data.fms.alliance = alliance;
  return data;
}

class AutonomousNodeTest : public ::testing::Test {
 protected:
  void PublishPose(double x_m, double y_m, double yaw_rad, bool valid = true,
                   bool localized = true) {
    sim.publish(kAutoPoseTopic,
                geometry::PoseEstimate{
                    static_cast<std::uint64_t>(sim.now().nanos()),
                    geometry::Pose2d{x_m, y_m, yaw_rad},
                    geometry::Twist2d{0.0, 0.0, 0.0},
                    valid,
                    localized,
                    0u,
                    0u,
                });
  }

  void ArmDisabledAtStart() {
    hw.set_driver_station(DsState(ds::kAutonomous));
    PublishPose(kStartXM, kStartYM, kStartYawRad);
    sim.step(40ms);
    ASSERT_EQ(LatestState().phase(), ::autonomous::Phase::IDLE);
  }

  void EnableAuto() {
    hw.enable(true);
    hw.set_driver_station(DsState(ds::kEnabled | ds::kAutonomous));
    PublishPose(kStartXM, kStartYM, kStartYawRad);
    sim.step(40ms);
  }

  ::autonomous::AutonomousState LatestState() const {
    const auto state =
        sim.latest<::autonomous::AutonomousState>(::autonomous::topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(::autonomous::AutonomousState{});
  }

  bool ChassisActive() const {
    const auto env = LatestTarget<ChassisTarget>(sim, "drivetrain", "auto");
    return env.has_value() && env->active != 0;
  }

  bool ShooterIntakeActive() const {
    const auto env =
        LatestTarget<ShooterIntakeTarget>(sim, "shooter_intake", "auto");
    return env.has_value() && env->active != 0;
  }

  ScopedProgressShm shm;
  Sim sim{ConfigPath()};
  IsolatedAutonomous& node = sim.add<IsolatedAutonomous>("autonomous");
  SimHardware hw{sim};
};

// REQ-DEV-37
// REQ-SAFE-07
TEST_F(AutonomousNodeTest, SendsAtALiveInput) {
  ArmDisabledAtStart();
  EnableAuto();
  EXPECT_EQ(LatestState().phase(), ::autonomous::Phase::DRIVE);
  EXPECT_TRUE(ChassisActive());
  EXPECT_TRUE(ShooterIntakeActive());

  const auto mech =
      LatestTarget<ShooterIntakeTarget>(sim, "shooter_intake", "auto");
  ASSERT_TRUE(mech.has_value());
  EXPECT_DOUBLE_EQ(mech->message.roller_rps(), 8.0);

  // Move to the path goal so the mpcc step completes and advances into
  // deadline feed_shots & intake_on, then stops flywheel and intake.
  for (int i = 0; i < 6; ++i) {
    PublishPose(kGoalXM, kGoalYM, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_EQ(LatestState().phase(), ::autonomous::Phase::FEED);
  const auto feed_mech =
      LatestTarget<ShooterIntakeTarget>(sim, "shooter_intake", "auto");
  ASSERT_TRUE(feed_mech.has_value());
  EXPECT_NE(feed_mech->active, 0);
  EXPECT_DOUBLE_EQ(feed_mech->message.feeder_rps(), 30.0);
  EXPECT_DOUBLE_EQ(feed_mech->message.roller_rps(), 20.0);

  // Let feed_duration_s (0.12 s) elapse -> deadline finishes -> stops run ->
  // routine enters HOLD and releases lanes.
  for (int i = 0; i < 10; ++i) {
    PublishPose(kGoalXM, kGoalYM, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_EQ(LatestState().phase(), ::autonomous::Phase::HOLD);
  EXPECT_FALSE(ChassisActive());
  EXPECT_FALSE(ShooterIntakeActive());
}

// REQ-CONTRACT-25
TEST_F(AutonomousNodeTest, DisabledRobotReleasesItsLanes) {
  ArmDisabledAtStart();
  EnableAuto();
  ASSERT_TRUE(ChassisActive());
  ASSERT_TRUE(ShooterIntakeActive());

  hw.enable(false);
  hw.set_driver_station(DsState(ds::kAutonomous));
  PublishPose(kStartXM, kStartYM, kStartYawRad);
  sim.step(40ms);
  EXPECT_FALSE(ChassisActive());
  EXPECT_FALSE(ShooterIntakeActive());
}

// REQ-CONTRACT-25
TEST_F(AutonomousNodeTest, DriverStationLossReleasesItsLanes) {
  ArmDisabledAtStart();
  EnableAuto();
  ASSERT_TRUE(ChassisActive());

  hw.stop_driver_station();
  for (int i = 0; i < 10; ++i) {
    PublishPose(kStartXM, kStartYM, kStartYawRad);
    sim.step(20ms);
  }
  EXPECT_FALSE(ChassisActive());
  EXPECT_FALSE(ShooterIntakeActive());
}

// REQ-CONTRACT-18
TEST(AutonomousParamTest, BadParameterFailsConstruction) {
  const std::filesystem::path src = ConfigPath();
  const std::string base =
      talos::testing::ReadTextFile(src.parent_path() / "autonomous.toml");
  const struct {
    const char* find;
    const char* replace;
  } cases[] = {
      {"flywheel_shoot_rps = 42.0", "flywheel_shoot_rps = 0.0"},
      {"feeder_feed_rps = 30.0", "feeder_feed_rps = -5.0"},
      {"intake_roller_rps = 20.0", "intake_roller_rps = nan"},
      {"feed_duration_s = 0.12", "feed_duration_s = 0.0"},
  };
  for (const auto& row : cases) {
    SCOPED_TRACE(row.replace);
    ScopedProgressShm shm;
    ScopedTempDir tmp;
    std::filesystem::copy_file(src, tmp.file("robot.toml"));
    std::filesystem::copy_file(src.parent_path() / "test_path.path.json",
                               tmp.file("test_path.path.json"));
    std::string edited = base;
    const std::size_t pos = edited.find(row.find);
    ASSERT_NE(pos, std::string::npos);
    edited.replace(pos, std::string_view{row.find}.size(), row.replace);
    talos::testing::WriteTextFile(tmp.file("autonomous.toml"), edited);
    Sim bad_sim{tmp.file("robot.toml").string()};
    EXPECT_THROW(bad_sim.add<IsolatedAutonomous>("autonomous"),
                 std::invalid_argument);
  }
}

// REQ-SAFE-31
TEST_F(AutonomousNodeTest, NewGenerationDisarms) {
  // Booting directly into enabled autonomous stays INHIBITED until disabled.
  hw.enable(true);
  hw.set_driver_station(DsState(ds::kEnabled | ds::kAutonomous));
  PublishPose(kStartXM, kStartYM, kStartYawRad);
  sim.step(40ms);
  EXPECT_EQ(LatestState().phase(), ::autonomous::Phase::INHIBITED);
  EXPECT_FALSE(ChassisActive());
  EXPECT_FALSE(ShooterIntakeActive());

  // Observing disabled arms autonomous; enabling runs the routine.
  ArmDisabledAtStart();
  EnableAuto();
  ASSERT_EQ(LatestState().phase(), ::autonomous::Phase::DRIVE);
  ASSERT_TRUE(ChassisActive());

  // A disable + new enable generation releases lanes while disabled and starts
  // cleanly on the new generation.
  hw.enable(false);
  hw.set_driver_station(DsState(ds::kAutonomous));
  PublishPose(kStartXM, kStartYM, kStartYawRad);
  sim.step(40ms);
  EXPECT_FALSE(ChassisActive());
  EXPECT_FALSE(ShooterIntakeActive());
}

// REQ-RT-06
TEST_F(AutonomousNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  ArmDisabledAtStart();
  EnableAuto();
  PublishPose(kStartXM, kStartYM, kStartYawRad);
  talos::testing::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_TRUE(ChassisActive());
}

// REQ-DEV-39
TEST_F(AutonomousNodeTest, ExportedManifestMatchesConfigActionsJson) {
  const std::string expected_text = talos::testing::ReadTextFile(
      talos::testing::RunfileFromEnv("TALOS_TEST_ACTIONS"));
  const nlohmann::json expected = nlohmann::json::parse(expected_text);
  const nlohmann::json actual =
      nlohmann::json::parse(node.coordinator().actions().ExportManifestJson());
  EXPECT_EQ(actual, expected);
}

}  // namespace
}  // namespace mujoco_auto
