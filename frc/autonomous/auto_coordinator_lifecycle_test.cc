// Additional AutoCoordinator drive, stall-cap, start-pose, POV-selection,
// match-boundary, and progress-store restart edge-case regressions promoted
// into the generic frc/autonomous suite (REQ-DEV-15, REQ-SAFE-31).

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "frc/autonomous/action.h"
#include "frc/autonomous/auto_coordinator.h"
#include "frc/autonomous/autonomous_test_support.h"
#include "frc/autonomous/progress.h"
#include "geometry/geometry_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace frc::autonomous {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;
using frc::autonomous::testing::ScopedShmObject;
using talos::testing::ScopedTempDir;

constexpr mode_t kTestShmMode = S_IRUSR | S_IWUSR;

std::filesystem::path SubDir(const ScopedTempDir& root, std::string_view name) {
  const auto p = root.file(name);
  std::filesystem::create_directories(p);
  return p;
}

void DamageProgressObject(
    std::string_view object_name,
    const std::function<void(ProgressFile<MatchProgress>&)>& mutate) {
  const std::string shm_name = ProgressShmName(object_name);
  const int fd = ::shm_open(shm_name.c_str(), O_RDWR | O_CREAT, kTestShmMode);
  ASSERT_GE(fd, 0);
  struct stat st {};
  ASSERT_EQ(::fstat(fd, &st), 0);
  if (st.st_size == 0) {
    ASSERT_EQ(::ftruncate(fd, sizeof(ProgressFile<MatchProgress>)), 0);
  }
  void* mem = ::mmap(nullptr, sizeof(ProgressFile<MatchProgress>),
                     PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  ::close(fd);
  ASSERT_NE(mem, MAP_FAILED);
  mutate(*static_cast<ProgressFile<MatchProgress>*>(mem));
  ::munmap(mem, sizeof(ProgressFile<MatchProgress>));
}

constexpr talos::Duration kTickPeriod = 20ms;
constexpr double kStartXM = 2.0;
constexpr double kStartYM = 2.0;
constexpr double kGoalXM = 6.0;
constexpr double kGoalYM = 4.0;
constexpr double kDisplacedXM = 3.0;
constexpr double kDisplacedYM = 2.0;
constexpr double kZeroVelTolMps = 1e-9;
constexpr talos::Duration kHoldDuration = 500ms;
constexpr talos::Duration kAutonomousPeriod = 20s;
constexpr talos::Duration kShortStall = 500ms;
constexpr talos::Duration kLongStall = 2000ms;

std::string MakeBaseToml(std::string_view auto_extra = "") {
  std::string out = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[field]
length_m = 16.0
width_m = 8.0
[subsystems.mechanism.motors.actuator]
can_id = 1
[subsystems.autonomous]
period_us = 20000
)";
  out += auto_extra;
  return out;
}

void PublishPose(talos::testing::Sim& sim, double x_m = kStartXM,
                 double y_m = kStartYM, double yaw_rad = 0.0, bool valid = true,
                 bool localized = true,
                 std::optional<talos::Time> sample_time = std::nullopt) {
  const auto sample_ns =
      static_cast<std::uint64_t>(sample_time.value_or(sim.now()).nanos());
  sim.publish(
      "/pose_estimator/state",
      geometry::PoseEstimate{sample_ns, geometry::Pose2d{x_m, y_m, yaw_rad},
                             geometry::Twist2d{}, valid, localized, 0, 0});
}

struct LifecycleNodeConfig {
  std::string progress_object;
  talos::Duration hold_duration = kHoldDuration;
};

LifecycleNodeConfig* g_pending_config = nullptr;

struct ScopedLifecycleConfig {
  explicit ScopedLifecycleConfig(LifecycleNodeConfig cfg)
      : owned(std::move(cfg)) {
    prev = g_pending_config;
    g_pending_config = &owned;
  }
  ~ScopedLifecycleConfig() { g_pending_config = prev; }
  LifecycleNodeConfig owned;
  LifecycleNodeConfig* prev = nullptr;
};

struct LifecycleAutoNode {
  explicit LifecycleAutoNode(talos::Node& n)
      : node(n),
        pose(n.subscribe<geometry::PoseEstimate>("/pose_estimator/state")),
        ds(n),
        config(g_pending_config != nullptr ? *g_pending_config
                                           : LifecycleNodeConfig{}),
        coordinator(n, BuildOptions()) {}

  AutoCoordinatorOptions BuildOptions() {
    AutoCoordinatorOptions opts{};
    opts.progress_object = config.progress_object;
    opts.subsystems = {"drivetrain", "mechanism"};
    opts.register_actions = [this](ActionRegistry& reg) {
      const ActionId wait_ready = reg.RegisterFn(
          "wait_ready", "Spin up until ready", nullptr,
          [this](const ActionContext&) {
            return mechanism_ready ? ActionStatus::kSucceeded
                                   : ActionStatus::kRunning;
          },
          nullptr, "mechanism");
      reg.SetPhaseTag(wait_ready,
                      static_cast<std::uint8_t>(::autonomous::Phase::SPINUP));

      const ActionId timed_act = reg.RegisterFn(
          "timed_act", "Run timed action with ActiveTimer", nullptr,
          [this](const ActionContext& ctx) {
            if (coordinator.active_timer().Completed(config.hold_duration)) {
              coordinator.active_timer().Reset();
              return ActionStatus::kSucceeded;
            }
            coordinator.active_timer().MarkActive(ctx.now);
            return ActionStatus::kRunning;
          },
          nullptr, "mechanism");
      reg.SetPhaseTag(timed_act,
                      static_cast<std::uint8_t>(::autonomous::Phase::FEED));
    };
    return opts;
  }

  void update() { last_result = coordinator.Step(ds, pose, node.now()); }

  talos::Node& node;
  talos::Subscription<geometry::PoseEstimate> pose;
  talos::DriverStation ds;
  LifecycleNodeConfig config;
  bool mechanism_ready = false;
  AutoStepResult last_result{};
  AutoCoordinator coordinator;
};

constexpr std::string_view kStandardRoutinesToml = R"(
routines = ["score_and_drive", "drive_only", "spin_only"]
default_routine = "score_and_drive"
[subsystems.autonomous.pose.goal]
x_m = 6.0
y_m = 4.0
yaw_rad = 0.0
[subsystems.autonomous.routine.score_and_drive]
steps = ["do wait_ready", "do timed_act", "drive_to goal"]
[subsystems.autonomous.routine.drive_only]
steps = ["drive_to goal"]
[subsystems.autonomous.routine.spin_only]
steps = ["do wait_ready"]
)";

talos::Duration RunFeedTicks(talos::testing::Sim& sim, LifecycleAutoNode& node,
                             int max_ticks) {
  talos::Duration fed = 0ns;
  node.mechanism_ready = true;
  for (int i = 0; i < max_ticks; ++i) {
    PublishPose(sim);
    sim.step(kTickPeriod);
    if (node.last_result.active &&
        node.last_result.phase == ::autonomous::Phase::FEED) {
      fed += kTickPeriod;
    }
  }
  return fed;
}

TEST(AutoCoordinatorLifecycleTest,
     ResumedDriveAfterDisabledDisplacementReplansFromCurrentPose) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(kStandardRoutinesToml));
  ScopedLifecycleConfig guard{
      LifecycleNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<LifecycleAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  ASSERT_EQ(RunFeedTicks(sim, node, 30), kHoldDuration);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  ASSERT_TRUE(node.last_result.drive.active);
  ASSERT_GT(node.last_result.drive.vx_mps, 0.0);

  // Disable mid-drive; robot is displaced while disabled.
  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  EXPECT_FALSE(node.last_result.active);
  EXPECT_FALSE(node.last_result.drive.active);

  // Re-enable from displaced pose: tick 1 replans at rest, tick 2 drives
  // toward (6, 4) with positive vx and vy.
  PublishPose(sim, kDisplacedXM, kDisplacedYM);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_TRUE(node.last_result.drive.active);
  EXPECT_NEAR(node.last_result.drive.vx_mps, 0.0, kZeroVelTolMps);
  EXPECT_NEAR(node.last_result.drive.vy_mps, 0.0, kZeroVelTolMps);

  PublishPose(sim, kDisplacedXM, kDisplacedYM);
  sim.step(kTickPeriod);
  EXPECT_GT(node.last_result.drive.vx_mps, 0.0);
  EXPECT_GT(node.last_result.drive.vy_mps, 0.0);
}

TEST(AutoCoordinatorLifecycleTest,
     UnusablePoseReleasesDriveThenReplansMatchingInitialSecondTick) {
  for (const bool pose_valid : {false, true}) {
    const bool pose_localized = !pose_valid;
    SCOPED_TRACE(pose_valid ? "unlocalized" : "invalid");
    ScopedShmObject shm;
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["drive_only"]
default_routine = "drive_only"
[subsystems.autonomous.pose.goal]
x_m = 6.0
y_m = 4.0
yaw_rad = 0.0
[subsystems.autonomous.routine.drive_only]
steps = ["drive_to goal"]
)"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& node = sim.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw{sim};

    hw.set_driver_station(talos::testing::DsPacket(0));
    sim.step(kTickPeriod);
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    PublishPose(sim);
    sim.step(kTickPeriod);  // Tick 0: plans from rest.
    ASSERT_TRUE(node.last_result.drive.active);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, 0.0);
    PublishPose(sim);
    sim.step(kTickPeriod);  // Tick 1: first nonzero drive tick.
    const auto initial_second_tick = node.last_result.drive;
    ASSERT_GT(initial_second_tick.vx_mps, 0.0);

    for (int i = 0; i < 10; ++i) {
      PublishPose(sim);
      sim.step(kTickPeriod);
    }

    // Invalid or unlocalized pose releases the drive lane cleanly.
    PublishPose(sim, kStartXM, kStartYM, 0.0, pose_valid, pose_localized);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
    EXPECT_FALSE(node.last_result.drive.active);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.omega_radps, 0.0);

    sim.step(1s);
    PublishPose(sim);
    sim.step(kTickPeriod);
    EXPECT_TRUE(node.last_result.drive.active);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vy_mps, 0.0);

    PublishPose(sim);
    sim.step(kTickPeriod);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, initial_second_tick.vx_mps);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vy_mps, initial_second_tick.vy_mps);
  }
}

// REQ-DEV-15: across a node pause longer than 2 * period, AutoCoordinator's
// follower path-time advance is capped at 2 * period regardless of stall
// duration, and the subsequent tick advances identically from there.
TEST(AutoCoordinatorLifecycleTest, StallCapsFollowerPathTimeAtTwoPeriods) {
  auto run_with_gap = [](talos::Duration gap) {
    ScopedShmObject shm;
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["drive_only"]
default_routine = "drive_only"
[subsystems.autonomous.pose.goal]
x_m = 6.0
y_m = 4.0
yaw_rad = 0.0
[subsystems.autonomous.routine.drive_only]
steps = ["drive_to goal"]
)"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& node = sim.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw{sim};

    hw.set_driver_station(talos::testing::DsPacket(0));
    sim.step(kTickPeriod);
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    // Tick 0 plans at t=0, tick 1 follows at t=20 ms.
    PublishPose(sim);
    sim.step(kTickPeriod);
    PublishPose(sim);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

    if (gap > kTickPeriod) {
      sim.pause("autonomous", gap);
      sim.step(gap - kTickPeriod);
    }
    PublishPose(sim);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
    EXPECT_TRUE(node.last_result.drive.active);
    const auto first_back = node.last_result.drive;
    PublishPose(sim);
    sim.step(kTickPeriod);
    EXPECT_TRUE(node.last_result.drive.active);
    return std::pair{first_back, node.last_result.drive};
  };

  const auto [one_period, one_period_next] = run_with_gap(kTickPeriod);
  const auto [two_periods, two_periods_next] = run_with_gap(2 * kTickPeriod);
  const auto [short_stall, short_stall_next] = run_with_gap(kShortStall);
  const auto [long_stall, long_stall_next] = run_with_gap(kLongStall);

  EXPECT_GT(one_period.vx_mps, 0.0);
  EXPECT_GT(two_periods.vx_mps, one_period.vx_mps);
  EXPECT_GT(two_periods.vy_mps, one_period.vy_mps);
  EXPECT_GT(two_periods_next.vx_mps, one_period_next.vx_mps);

  for (const auto& [first, next] : {std::pair{short_stall, short_stall_next},
                                    std::pair{long_stall, long_stall_next}}) {
    for (const auto& [got, want] :
         {std::pair{first, two_periods}, std::pair{next, two_periods_next}}) {
      EXPECT_DOUBLE_EQ(got.vx_mps, want.vx_mps);
      EXPECT_DOUBLE_EQ(got.vy_mps, want.vy_mps);
      EXPECT_DOUBLE_EQ(got.omega_radps, want.omega_radps);
    }
  }
}

TEST(AutoCoordinatorLifecycleTest,
     StartPoseGateRefusesMissingOrUnusablePoseAndDoesNotRecheckOnResume) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["guarded", "unguarded"]
default_routine = "guarded"
[subsystems.autonomous.pose.goal]
x_m = 6.0
y_m = 4.0
yaw_rad = 0.0
[subsystems.autonomous.routine.guarded]
start_x_m = 2.0
start_y_m = 2.0
start_yaw_rad = 0.0
steps = ["drive_to goal"]
[subsystems.autonomous.routine.unguarded]
steps = ["drive_to goal"]
)"));
  ScopedLifecycleConfig guard{
      LifecycleNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<LifecycleAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  auto blue_pkt = [](unsigned flags) {
    auto pkt = talos::testing::DsPacket(flags);
    pkt.fms.alliance = ds::Alliance::kBlue;
    return pkt;
  };

  // Disabled before any pose arrives: no false mismatch alert during boot.
  hw.set_driver_station(blue_pkt(ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);

  // Enabled with missing, invalid, unlocalized, or stale pose refuses to arm.
  hw.set_driver_station(blue_pkt(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);
  EXPECT_FALSE(node.last_result.active);

  PublishPose(sim, kStartXM, kStartYM, 0.0, false, true);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);

  PublishPose(sim, kStartXM, kStartYM, 0.0, true, false);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);

  PublishPose(sim, kStartXM, kStartYM, 0.0, true, true, sim.now() - 200ms);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);

  // Valid pose inside tolerance arms; driving away and disable/re-enable in
  // the same match does not re-check start pose or raise mismatch alert.
  PublishPose(sim, kStartXM, kStartYM, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);

  PublishPose(sim, kGoalXM - 1.0, kGoalYM - 0.5, 1.0);
  hw.set_driver_station(blue_pkt(0));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);

  PublishPose(sim, kGoalXM - 1.0, kGoalYM - 0.5, 1.0);
  hw.set_driver_station(blue_pkt(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);

  // New match -> select unguarded routine: arms immediately even far from any
  // start pose and with no pose at all.
  hw.set_driver_station(blue_pkt(ds::kTeleop));
  sim.step(kTickPeriod);
  ASSERT_TRUE(node.coordinator.SelectRoutine(1u, node.ds));
  sim.step(200ms);  // Expire earlier pose.
  hw.set_driver_station(blue_pkt(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);
}

// REQ-SAFE-31
TEST(AutoCoordinatorLifecycleTest,
     MatchDataArrivingAfterArmIsSameMatchUntilNextMatchNumber) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(kStandardRoutinesToml));
  ScopedLifecycleConfig guard{
      LifecycleNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<LifecycleAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  ASSERT_EQ(RunFeedTicks(sim, node, 30), kHoldDuration);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

  // Match number arrives after arming while disabled -> still same match.
  auto pkt = talos::testing::DsPacket(0);
  pkt.fms.match_number = 12;
  hw.set_driver_station(pkt);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

  pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
  pkt.fms.match_number = 12;
  hw.set_driver_station(pkt);
  EXPECT_EQ(RunFeedTicks(sim, node, 5), 0ns);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

  // Different match number -> new match, resets to IDLE.
  pkt = talos::testing::DsPacket(0);
  pkt.fms.match_number = 13;
  hw.set_driver_station(pkt);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
}

enum class Between {
  kDisabledTeleop,
  kTest,
  kAutonomousPeriod,
  kNextMatchNumber,
  kDriverStationLost,
  kMatchInfoLost,
};

class AutoCoordinatorMatchBoundaryTest
    : public ::testing::TestWithParam<Between> {};

// REQ-SAFE-31
TEST_P(AutoCoordinatorMatchBoundaryTest, OnlyANewMatchStartsFromFirstStep) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(kStandardRoutinesToml));
  ScopedLifecycleConfig guard{
      LifecycleNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<LifecycleAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  auto set_mode = [&](unsigned flags, std::uint16_t match_number) {
    auto pkt = talos::testing::DsPacket(flags);
    pkt.fms.match_number = match_number;
    hw.set_driver_station(pkt);
    sim.step(kTickPeriod);
  };

  set_mode(0, 12);
  set_mode(ds::kEnabled | ds::kAutonomous, 12);
  ASSERT_EQ(RunFeedTicks(sim, node, 30), kHoldDuration);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

  std::uint16_t resume_match = 12;
  switch (GetParam()) {
    case Between::kDisabledTeleop:
      set_mode(ds::kTeleop, 12);
      break;
    case Between::kTest:
      set_mode(ds::kTest, 12);
      break;
    case Between::kAutonomousPeriod:
      set_mode(0, 12);
      sim.step(kAutonomousPeriod);
      break;
    case Between::kNextMatchNumber:
      resume_match = 13;
      set_mode(0, resume_match);
      break;
    case Between::kDriverStationLost: {
      ds::DriverStationData packet{};
      packet.fms.flags = ds::kTeleop;  // ds_attached == false
      packet.fms.match_number = 12;
      hw.set_driver_station(packet);
      sim.step(kTickPeriod);
      break;
    }
    case Between::kMatchInfoLost:
      resume_match = 0;
      set_mode(0, resume_match);
      break;
  }

  const bool new_match = GetParam() == Between::kDisabledTeleop ||
                         GetParam() == Between::kTest ||
                         GetParam() == Between::kAutonomousPeriod ||
                         GetParam() == Between::kNextMatchNumber;
  EXPECT_FALSE(node.last_result.active);
  EXPECT_EQ(node.last_result.phase,
            new_match ? ::autonomous::Phase::IDLE : ::autonomous::Phase::DRIVE);

  node.mechanism_ready = false;
  set_mode(ds::kEnabled | ds::kAutonomous, resume_match);
  EXPECT_EQ(node.last_result.phase, new_match ? ::autonomous::Phase::SPINUP
                                              : ::autonomous::Phase::DRIVE);
  EXPECT_EQ(RunFeedTicks(sim, node, 30), new_match ? kHoldDuration : 0ns);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
}

INSTANTIATE_TEST_SUITE_P(
    MatchBoundaries, AutoCoordinatorMatchBoundaryTest,
    ::testing::Values(Between::kDisabledTeleop, Between::kTest,
                      Between::kAutonomousPeriod, Between::kNextMatchNumber,
                      Between::kDriverStationLost, Between::kMatchInfoLost));

TEST(AutoCoordinatorLifecycleTest,
     PovSelectionWorksInFmsPreMatchAndIgnoresHeldAcrossDisableAndReconnect) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(kStandardRoutinesToml));
  ScopedLifecycleConfig guard{
      LifecycleNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<LifecycleAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  auto pov = [&](int angle, unsigned flags) {
    auto pkt = talos::testing::DsPacket(flags);
    pkt.joysticks[0].connected = true;
    pkt.joysticks[0].pov_count = 1;
    pkt.joysticks[0].povs[0] = static_cast<std::int16_t>(angle);
    hw.set_driver_station(pkt);
    sim.step(kTickPeriod);
  };

  // FMS disabled autonomous allows routine selection.
  pov(-1, ds::kAutonomous);
  pov(90, ds::kAutonomous);
  EXPECT_EQ(node.last_result.routine_index, 1u);

  // Held POV across DS disconnect + reconnect is seeded, not a new edge.
  hw.stop_driver_station();
  sim.step(160ms);
  pov(90, ds::kAutonomous);
  EXPECT_EQ(node.last_result.routine_index, 1u);
  pov(-1, ds::kAutonomous);
  pov(90, ds::kAutonomous);
  EXPECT_EQ(node.last_result.routine_index, 2u);

  // Held POV across enabled -> disabled transition is not a new edge.
  pov(90, ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(node.last_result.routine_index, 2u);
  pov(90, ds::kTeleop);
  EXPECT_EQ(node.last_result.routine_index, 2u);
  pov(-1, ds::kTeleop);
  pov(90, ds::kTeleop);
  EXPECT_EQ(node.last_result.routine_index, 0u);
}

// REQ-SAFE-31
TEST(AutoCoordinatorLifecycleTest,
     RestartNearEndOfTimedActionAdvancesWithoutWaitingForReadiness) {
  ScopedTempDir sessions;
  ScopedShmObject shm;
  const std::string toml = MakeBaseToml(kStandardRoutinesToml);

  // Life 1: runs 22 ticks in FEED (420 ms elapsed + 100 ms command_timeout
  // write-ahead = 520 ms >= 500 ms persisted in FEED).
  {
    auto sim1 = talos::testing::Sim::FromToml(toml);
    sim1.set_session_dir(SubDir(sessions, "life1"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& n1 = sim1.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw1{sim1};
    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 12;
    hw1.set_driver_station(pkt);
    sim1.step(kTickPeriod);

    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 12;
    hw1.set_driver_station(pkt);
    // wait_ready succeeds immediately on tick 0 and enters FEED on the same
    // tick; 22 ticks in FEED = 440 ms commanded (420 ms elapsed + 100 ms
    // write-ahead = 520 ms >= 500 ms persisted).
    ASSERT_EQ(RunFeedTicks(sim1, n1, 22), 440ms);
    ASSERT_EQ(n1.last_result.phase, ::autonomous::Phase::FEED);
  }

  // Life 2: restarts without mechanism_ready == true; persisted write-ahead
  // completion advances straight into DRIVE without re-spinning up.
  {
    auto sim2 = talos::testing::Sim::FromToml(toml);
    sim2.set_session_dir(SubDir(sessions, "life2"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& n2 = sim2.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw2{sim2};
    sim2.step(1s);

    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 12;
    hw2.set_driver_station(pkt);
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::FEED);

    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 12;
    hw2.set_driver_station(pkt);
    PublishPose(sim2);
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::DRIVE);
    EXPECT_TRUE(n2.last_result.drive.active);
    EXPECT_EQ(RunFeedTicks(sim2, n2, 5), 0ns);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::DRIVE);
  }
}

// REQ-SAFE-31
TEST(AutoCoordinatorLifecycleTest,
     TornNewestProgressSlotResumesFromOtherWholeSlot) {
  ScopedTempDir sessions;
  ScopedShmObject shm;
  const std::string toml = MakeBaseToml(kStandardRoutinesToml);

  {
    auto sim1 = talos::testing::Sim::FromToml(toml);
    sim1.set_session_dir(SubDir(sessions, "torn1"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& n1 = sim1.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw1{sim1};
    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 12;
    hw1.set_driver_station(pkt);
    sim1.step(kTickPeriod);

    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 12;
    hw1.set_driver_station(pkt);
    // 10 ticks in FEED (200 ms commanded; 180 ms + 100 ms write-ahead in
    // newest slot, 160 ms + 100 ms = 260 ms in previous slot).
    ASSERT_EQ(RunFeedTicks(sim1, n1, 10), 200ms);
    ASSERT_EQ(n1.last_result.phase, ::autonomous::Phase::FEED);
  }

  // Tear the newest slot (simulating a kill mid-write): the previous slot
  // remains valid and carries 160 ms + 100 ms write-ahead = 260 ms elapsed.
  DamageProgressObject(shm.name(), [](ProgressFile<MatchProgress>& file) {
    auto& newest = file.slots[0].header.sequence > file.slots[1].header.sequence
                       ? file.slots[0]
                       : file.slots[1];
    newest.payload.user_elapsed_ns ^= 1;
  });

  {
    auto sim2 = talos::testing::Sim::FromToml(toml);
    sim2.set_session_dir(SubDir(sessions, "torn2"));
    ScopedLifecycleConfig guard{
        LifecycleNodeConfig{.progress_object = shm.name()}};
    auto& n2 = sim2.add<LifecycleAutoNode>("autonomous");
    talos::testing::SimHardware hw2{sim2};
    sim2.step(1s);

    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 12;
    hw2.set_driver_station(pkt);
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::FEED);

    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 12;
    hw2.set_driver_station(pkt);
    // Finishes remaining 500 - 260 = 240 ms of FEED and transitions to DRIVE.
    EXPECT_EQ(RunFeedTicks(sim2, n2, 30), 240ms);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::DRIVE);
  }
}

// REQ-SAFE-31
TEST(AutoCoordinatorLifecycleTest,
     RecordFromAnotherMatchIsIgnoredAndInhibitSurvivesDsDisconnect) {
  for (const bool period_elapsed : {false, true}) {
    SCOPED_TRACE(period_elapsed ? "period_elapsed" : "next_match_number");
    ScopedTempDir sessions;
    ScopedShmObject shm;
    const std::string toml = MakeBaseToml(kStandardRoutinesToml);

    {
      auto sim1 = talos::testing::Sim::FromToml(toml);
      sim1.set_session_dir(SubDir(sessions, "m1"));
      ScopedLifecycleConfig guard{
          LifecycleNodeConfig{.progress_object = shm.name()}};
      auto& n1 = sim1.add<LifecycleAutoNode>("autonomous");
      talos::testing::SimHardware hw1{sim1};
      auto pkt = talos::testing::DsPacket(0);
      pkt.fms.match_number = 12;
      hw1.set_driver_station(pkt);
      sim1.step(kTickPeriod);
      pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
      pkt.fms.match_number = 12;
      hw1.set_driver_station(pkt);
      ASSERT_EQ(RunFeedTicks(sim1, n1, 30), kHoldDuration);
    }

    {
      auto sim2 = talos::testing::Sim::FromToml(toml);
      sim2.set_session_dir(SubDir(sessions, "m2"));
      ScopedLifecycleConfig guard{
          LifecycleNodeConfig{.progress_object = shm.name()}};
      auto& n2 = sim2.add<LifecycleAutoNode>("autonomous");
      talos::testing::SimHardware hw2{sim2};
      const std::uint16_t match = period_elapsed ? 12u : 13u;
      sim2.step(period_elapsed ? 21s : 1s);

      auto pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
      pkt.fms.match_number = match;
      hw2.set_driver_station(pkt);
      sim2.step(kTickPeriod);
      EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::INHIBITED);
      EXPECT_FALSE(n2.last_result.active);

      // DS disconnect does not clear INHIBITED.
      hw2.stop_driver_station();
      sim2.step(200ms);
      EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::INHIBITED);

      // Disabled DS clears INHIBITED -> IDLE and runs fresh from step 0.
      pkt = talos::testing::DsPacket(0);
      pkt.fms.match_number = match;
      hw2.set_driver_station(pkt);
      sim2.step(kTickPeriod);
      EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::IDLE);

      pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
      pkt.fms.match_number = match;
      hw2.set_driver_station(pkt);
      EXPECT_EQ(RunFeedTicks(sim2, n2, 30), kHoldDuration);
      EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::DRIVE);
    }
  }
}

}  // namespace
}  // namespace frc::autonomous
