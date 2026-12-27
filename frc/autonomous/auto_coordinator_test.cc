#include "frc/autonomous/auto_coordinator.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "frc/autonomous/action.h"
#include "frc/autonomous/autonomous_test_support.h"
#include "frc/autonomous/drive_controller.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/match_session.h"
#include "frc/autonomous/params.h"
#include "frc/autonomous/progress.h"
#include "frc/autonomous/routine_runner.h"
#include "geometry/geometry_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/field_config.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace frc::autonomous {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;
using namespace frc::autonomous::testing;
using talos::testing::ScopedTempDir;
using talos::testing::ThrowsContaining;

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

// ============================================================================
// params.h tests
// ============================================================================

struct ParamProbeNode {
  explicit ParamProbeNode(talos::Node& n) : node(n) {}
  void update() {}
  talos::Node& node;
};

// REQ-CONTRACT-18
TEST(ParamsTest, ExactBadParameterFormatAndValidationHelpers) {
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
good_double = 3.5
nan_double = nan
neg_double = -1.0
zero_double = 0.0
huge_dim = 1e308
good_int = 42
zero_int = 0
neg_int = -5
out_box_x = 32.5
edge_box_x = 32.0
nested.key = 7.0
[subsystems.autonomous.routine.alpha]
rate = 25.0
bad_rate = nan
bad_pos = 0.0
bad_int = -1
bad_coord = -24.1
)"));
  auto& probe = sim.add<ParamProbeNode>("autonomous");
  const talos::Node& node = probe.node;
  const auto config = talos::config::ParseRobotConfig(node.config_path());

  // TOML key presence helpers.
  EXPECT_TRUE(HasSubsystemParam(config, "autonomous", "good_double"));
  EXPECT_TRUE(HasSubsystemParam(config, "autonomous", "nested.key"));
  EXPECT_FALSE(HasSubsystemParam(config, "autonomous", "missing_key"));
  EXPECT_TRUE(HasRoutineParam(config, "autonomous", "alpha", "rate"));
  EXPECT_FALSE(HasRoutineParam(config, "autonomous", "alpha", "missing"));
  EXPECT_FALSE(HasRoutineParam(config, "autonomous", "unknown", "rate"));

  EXPECT_DOUBLE_EQ(FiniteParam(node, "good_double", 1.0), 3.5);
  EXPECT_DOUBLE_EQ(FiniteParam(node, "neg_double", 1.0), -1.0);
  EXPECT_THROW(FiniteParam(node, "nan_double", 1.0), std::invalid_argument);

  EXPECT_DOUBLE_EQ(PositiveParam(node, "good_double", 1.0), 3.5);
  EXPECT_THROW(PositiveParam(node, "zero_double", 1.0), std::invalid_argument);
  EXPECT_THROW(PositiveParam(node, "neg_double", 1.0), std::invalid_argument);

  EXPECT_DOUBLE_EQ(PositiveFieldDimension(node, "good_double", 1.0), 3.5);
  EXPECT_THROW(PositiveFieldDimension(node, "huge_dim", 1.0),
               std::invalid_argument);

  EXPECT_EQ(PositiveIntParam(node, "good_int", 1), 42);
  EXPECT_THROW(PositiveIntParam(node, "zero_int", 1), std::invalid_argument);
  EXPECT_THROW(PositiveIntParam(node, "neg_int", 1), std::invalid_argument);

  EXPECT_NO_THROW(CheckUsableBox(node, "edge_box_x", 24.0, kFieldLengthM));
  EXPECT_NO_THROW(CheckUsableBox(node, "edge_box_x", -24.0, kFieldLengthM));
  EXPECT_THROW(CheckUsableBox(node, "out_box_x", 24.5, kFieldLengthM),
               std::invalid_argument);

  // Routine helpers validate both common and per-routine keys.
  EXPECT_DOUBLE_EQ(RoutineParam(node, "alpha", "rate", 10.0, true), 25.0);
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RoutineParam(node, "alpha", "bad_rate", 10.0, false); },
      "routine.alpha.bad_rate"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RoutineParam(node, "alpha", "zero_double", 10.0, true); },
      "'zero_double'"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RoutineParam(node, "alpha", "bad_pos", 10.0, true); },
      "routine.alpha.bad_pos"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RoutinePositiveIntParam(node, "alpha", "bad_int", 10); },
      "routine.alpha.bad_int"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)RoutineUsableCoordinate(node, "alpha", "bad_coord", 0.0,
                                      kFieldLengthM);
      },
      "routine.alpha.bad_coord"));

  // Exact BadParameter message contract.
  try {
    BadParameter(node, "sample_key", "must be positive");
  } catch (const std::invalid_argument& err) {
    EXPECT_EQ(std::string{err.what()},
              "autonomous: parameter 'sample_key' must be positive in "
              "[subsystems.autonomous]");
  }
}

// REQ-CONTRACT-18
TEST(ParamsTest, BoundedMotorVelocityLookupAndClampBehavior) {
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
explicit_over = 95.0
explicit_ok = 40.0
[subsystems.autonomous.routine.alpha]
routine_over = -85.0
routine_ok = 50.0
)"));
  auto& probe = sim.add<ParamProbeNode>("autonomous");
  const talos::Node& node = probe.node;
  const auto config = talos::config::ParseRobotConfig(node.config_path());

  EXPECT_EQ(FindSubsystemMotorMaxVelocityRps(config, "nonexistent", "actuator",
                                             node.name()),
            std::nullopt);

  const auto max_rps = FindSubsystemMotorMaxVelocityRps(
      config, "mechanism", "actuator", node.name());
  ASSERT_TRUE(max_rps.has_value());
  EXPECT_DOUBLE_EQ(*max_rps, 80.0);

  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)FindSubsystemMotorMaxVelocityRps(config, "mechanism",
                                               "renamed_motor", node.name());
      },
      {"mechanism", "renamed_motor"}));

  constexpr std::string_view kLimitLabel =
      "[subsystems.mechanism.motors.actuator] max_velocity_rps";

  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)LoadBoundedRoutineVelocity(node, config, "alpha", "explicit_over",
                                         60.0, max_rps, kLimitLabel);
      },
      {"explicit_over", "95", "max_velocity_rps", "80"}));

  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)LoadBoundedRoutineVelocity(node, config, "alpha", "routine_over",
                                         60.0, max_rps, kLimitLabel);
      },
      {"routine.alpha.routine_over", "-85", "80"}));

  // Implicit default above limit clamps and reports out_clamped_default = true.
  bool clamped = false;
  const double clamped_val = LoadBoundedRoutineVelocity(
      node, config, "alpha", "implicit_vel", 90.0, 50.0, kLimitLabel, &clamped);
  EXPECT_DOUBLE_EQ(clamped_val, 50.0);
  EXPECT_TRUE(clamped);

  // Explicit in-range value does not set out_clamped_default.
  clamped = true;
  const double ok_val = LoadBoundedRoutineVelocity(
      node, config, "alpha", "routine_ok", 90.0, 60.0, kLimitLabel, &clamped);
  EXPECT_DOUBLE_EQ(ok_val, 50.0);
  EXPECT_FALSE(clamped);

  // Unbounded (nullopt) passes through without clamping.
  clamped = true;
  EXPECT_DOUBLE_EQ(
      LoadBoundedRoutineVelocity(node, config, "alpha", "explicit_over", 60.0,
                                 std::nullopt, kLimitLabel, &clamped),
      95.0);
  EXPECT_FALSE(clamped);
}

// ============================================================================
// DriveController tests
// ============================================================================

struct DriveProbeNode {
  explicit DriveProbeNode(talos::Node& n)
      : node(n),
        controller(DriveController::LoadConfig(n, n.command_timeout())),
        pose(n.subscribe<geometry::PoseEstimate>("/pose_estimator/state")) {}
  void update() {
    last_usable = controller.HasUsableLocalizedPose(pose, node.now());
  }

  talos::Node& node;
  DriveController controller;
  talos::Subscription<geometry::PoseEstimate> pose;
  bool last_usable = false;
};

TEST(DriveControllerTest, SampleFreshDoubleFaultAndUsableBoxBoundaries) {
  DriveConfig cfg{};
  cfg.field_length_m = kFieldLengthM;
  cfg.field_width_m = kFieldWidthM;
  cfg.period = kTickPeriod;
  cfg.command_timeout = kCommandTimeout;
  DriveController ctrl{cfg};

  const talos::Time now = talos::Time::from_nanos(500'000'000LL);
  const auto make_est = [](std::uint64_t sample_ns) {
    return geometry::PoseEstimate{sample_ns,
                                  geometry::Pose2d{1.0, 1.0, 0.0},
                                  geometry::Twist2d{},
                                  true,
                                  true,
                                  0,
                                  0};
  };

  // Exact 140 ms bound passes; 1 ns past fails.
  const std::uint64_t at_bound_ns =
      static_cast<std::uint64_t>((now - kSampleFreshBound).nanos());
  EXPECT_TRUE(ctrl.SampleFresh(make_est(at_bound_ns), now));
  EXPECT_FALSE(ctrl.SampleFresh(make_est(at_bound_ns - 1u), now));

  // Zero, future, and uint64 overflow sample timestamps fail closed.
  EXPECT_FALSE(
      ctrl.SampleFresh(make_est(0u), talos::Time::from_nanos(60'000'000LL)));
  EXPECT_FALSE(ctrl.SampleFresh(
      make_est(static_cast<std::uint64_t>(now.nanos()) + 1u), now));
  EXPECT_FALSE(ctrl.SampleFresh(
      make_est(std::numeric_limits<std::uint64_t>::max()), now));
  EXPECT_FALSE(ctrl.SampleFresh(
      make_est(
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) +
          1u),
      now));

  // Exercise HasUsableLocalizedPose through Sim (publication freshness,
  // double-fault sample age, usable box +/-1.5 L x +/-1.5 W, finite velocity).
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml());
  auto& probe = sim.add<DriveProbeNode>("autonomous");
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);  // No pose yet.

  // Valid at exact usable box corners (-24, -12) and (24, 12).
  PublishPose(sim, -1.5 * kFieldLengthM, -1.5 * kFieldWidthM, 0.0);
  sim.step(kTickPeriod);
  EXPECT_TRUE(probe.last_usable);
  PublishPose(sim, 1.5 * kFieldLengthM, 1.5 * kFieldWidthM, 0.0);
  sim.step(kTickPeriod);
  EXPECT_TRUE(probe.last_usable);

  // Just outside usable box fails closed.
  PublishPose(sim, 1.5 * kFieldLengthM + 0.01, 0.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);
  PublishPose(sim, 0.0, -1.5 * kFieldWidthM - 0.01, 0.0);
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);

  // Non-finite velocity or pose fails closed.
  PublishPose(sim, 1.0, 1.0, 0.0, true, true, kNaN, 0.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);
  PublishPose(sim, 1.0, 1.0, kInf);
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);

  // Double fault: fresh publication carrying a sample > 140 ms old fails.
  const talos::Time old_sample = sim.now() - 150ms;
  PublishPose(sim, 2.0, 2.0, 0.0, true, true, 0.0, 0.0, 0.0, old_sample);
  sim.step(kTickPeriod);
  EXPECT_FALSE(probe.last_usable);

  // BuildRoutineMotionConfig propagates tolerances, stall cap, and phase tag.
  bool stop_called = false;
  const RoutineMotionConfig mcfg = ctrl.BuildRoutineMotionConfig(
      [&](std::string_view, std::string_view) { stop_called = true; },
      static_cast<std::uint8_t>(::autonomous::Phase::DRIVE));
  EXPECT_DOUBLE_EQ(mcfg.follower.max_step_s, 0.04);
  EXPECT_DOUBLE_EQ(mcfg.drive_to_replan_step_m, kDefaultReplanStepM);
  EXPECT_EQ(mcfg.motion_phase_tag,
            static_cast<std::uint8_t>(::autonomous::Phase::DRIVE));
  mcfg.on_stop_subsystem("mechanism", "");
  EXPECT_TRUE(stop_called);
}

// REQ-CONTRACT-18
TEST(DriveControllerTest, LoadConfigValidatesParamsAndRespectsFieldFallback) {
  auto field_sim = talos::testing::Sim::FromToml(
      MakeBaseToml("", "[field]\nlength_m = 14.0\nwidth_m = 7.0\n"));
  auto& probe = field_sim.add<ParamProbeNode>("autonomous");
  const DriveConfig cfg = DriveController::LoadConfig(
      probe.node, kCommandTimeout,
      talos::config::FieldConfig{.length_m = 12.0, .width_m = 6.0});
  // [field] takes precedence over default_field.
  EXPECT_DOUBLE_EQ(cfg.field_length_m, 14.0);
  EXPECT_DOUBLE_EQ(cfg.field_width_m, 7.0);

  auto fallback_sim = talos::testing::Sim::FromToml(MakeBaseToml());
  auto& fb_probe = fallback_sim.add<ParamProbeNode>("autonomous");
  const DriveConfig fb_cfg = DriveController::LoadConfig(
      fb_probe.node, kCommandTimeout,
      talos::config::FieldConfig{.length_m = 12.0, .width_m = 6.0});
  EXPECT_DOUBLE_EQ(fb_cfg.field_length_m, 12.0);
  EXPECT_DOUBLE_EQ(fb_cfg.field_width_m, 6.0);

  for (const char* bad :
       {"max_linear_mps = 0.0", "max_angular_accel_radps2 = inf",
        "replan_step_m = -0.1", "field_length_m = 1e308",
        "field_width_m = nan"}) {
    SCOPED_TRACE(bad);
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(bad));
    auto& p = sim.add<ParamProbeNode>("autonomous");
    EXPECT_THROW(DriveController::LoadConfig(p.node, kCommandTimeout),
                 std::invalid_argument);
  }
}

// ============================================================================
// MatchSession + ActiveTimer tests
// ============================================================================

TEST(MatchSessionTest, ActiveTimerAccumulatesOnlyActiveIntervals) {
  ActiveTimer timer;
  const talos::Time t0 = talos::Time::from_nanos(100'000'000LL);
  timer.BeginTick(t0);
  EXPECT_FALSE(timer.active());
  EXPECT_EQ(timer.elapsed(), 0ns);

  timer.MarkActive(t0);
  EXPECT_TRUE(timer.active());
  timer.BeginTick(t0 + 20ms);
  EXPECT_FALSE(timer.active());
  EXPECT_EQ(timer.elapsed(), 20ms);

  // Inactive gap (disabled / DS loss) does not advance elapsed.
  timer.BeginTick(t0 + 500ms);
  EXPECT_EQ(timer.elapsed(), 20ms);

  timer.MarkActive(t0 + 500ms);
  timer.BeginTick(t0 + 540ms);
  EXPECT_EQ(timer.elapsed(), 60ms);
  EXPECT_TRUE(timer.Completed(60ms));
  EXPECT_FALSE(timer.Completed(80ms));

  timer.RestoreElapsed(120ms);
  EXPECT_EQ(timer.elapsed(), 120ms);
  EXPECT_FALSE(timer.active());

  timer.Reset();
  EXPECT_EQ(timer.elapsed(), 0ns);
  EXPECT_FALSE(timer.active());
}

// REQ-CONTRACT-18
TEST(MatchSessionTest, LoadConfigRejectsInvalidParameters) {
  const struct {
    const char* key;
    const char* setting;
  } bad_cases[] = {
      {"autonomous_period_us", "autonomous_period_us = 0"},
      {"selection_port_index", "selection_port_index = 6"},
      {"selection_pov_index", "selection_pov_index = -1"},
      {"selection_next_direction_index", "selection_next_direction_index = 8"},
      {"selection_previous_direction_index",
       "selection_previous_direction_index = 2"},
      {"selection_next_deg", "selection_next_deg = -45"},
      {"selection_next_deg", "selection_next_deg = 30"},
      {"selection_next_deg", "selection_next_deg = 360"},
      {"selection_previous_deg", "selection_previous_deg = 405"},
      {"selection_previous_deg", "selection_previous_deg = 1"},
      {"selection_next_deg",
       "selection_next_direction_index = 2\nselection_next_deg = 90"},
      {"selection_previous_deg",
       "selection_previous_direction_index = 6\nselection_previous_deg = 270"},
      {"selection_previous_deg",
       "selection_next_deg = 180\nselection_previous_deg = 180"},
      {"selection_next_deg", "selection_next_deg = 270"},
      {"selection_previous_deg", "selection_previous_deg = 90"},
  };
  for (const auto& row : bad_cases) {
    SCOPED_TRACE(row.setting);
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(row.setting));
    auto& probe = sim.add<ParamProbeNode>("autonomous");
    try {
      (void)MatchSession::LoadConfig(probe.node, 1u, 3u, 0u, kCommandTimeout);
      ADD_FAILURE() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(row.key), std::string::npos)
          << err.what();
    }
  }
}

// REQ-CONTRACT-18: selection_next_deg and selection_previous_deg accept all
// 8 compass angles (0..315 in 45-deg steps) and keep legacy *_direction_index
// parameters working identically.
TEST(MatchSessionTest, LoadConfigAcceptsCompassDegreePovSelection) {
  for (int dir = 0; dir < 8; ++dir) {
    const int next_deg = dir * 45;
    const int prev_dir = (dir + 4) % 8;
    const int prev_deg = prev_dir * 45;
    const std::string setting =
        "selection_next_deg = " + std::to_string(next_deg) +
        "\nselection_previous_deg = " + std::to_string(prev_deg);
    SCOPED_TRACE(setting);
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(setting));
    auto& probe = sim.add<ParamProbeNode>("autonomous");
    const MatchSessionConfig cfg =
        MatchSession::LoadConfig(probe.node, 1u, 3u, 0u, kCommandTimeout);
    EXPECT_EQ(cfg.selection_next, dir);
    EXPECT_EQ(cfg.selection_previous, prev_dir);
  }

  // Legacy *_direction_index parameters remain backwards-compatible.
  const std::string legacy_toml = MakeBaseToml(
      "selection_next_direction_index = 0\n"
      "selection_previous_direction_index = 4");
  auto legacy_sim = talos::testing::Sim::FromToml(legacy_toml);
  auto& legacy_probe = legacy_sim.add<ParamProbeNode>("autonomous");
  const MatchSessionConfig legacy_cfg =
      MatchSession::LoadConfig(legacy_probe.node, 1u, 3u, 0u, kCommandTimeout);
  EXPECT_EQ(legacy_cfg.selection_next, 0);
  EXPECT_EQ(legacy_cfg.selection_previous, 4);
}

TEST(MatchSessionTest, StartPoseToleranceHandlesBlueRedRotateMirrorAndPiWrap) {
  const FieldMirror mirror{talos::config::FieldConfig{.length_m = kFieldLengthM,
                                                      .width_m = kFieldWidthM}};
  MatchSessionConfig cfg{};
  cfg.autonomous_period = 20s;
  cfg.command_timeout = kCommandTimeout;
  cfg.routine_signature = 1u;
  cfg.routine_count = 1u;
  cfg.alliance_flip = frc::trajectory::AllianceFlip::kRotate;
  MatchSession rotate_session{std::nullopt, cfg, mirror};

  const StartPoseCheck check{
      .pose = StartPose{.x_m = 2.0, .y_m = 2.0, .yaw_rad = 0.0},
      .pose_tolerance_m = 0.5,
      .heading_tolerance_rad = 0.35,
  };
  // Blue inside and outside tolerance.
  EXPECT_TRUE(rotate_session.PoseWithinStartTolerance(
      check, false, geometry::Pose2d{2.35, 2.35, 0.34}));
  EXPECT_FALSE(rotate_session.PoseWithinStartTolerance(
      check, false, geometry::Pose2d{2.51, 2.0, 0.0}));
  EXPECT_FALSE(rotate_session.PoseWithinStartTolerance(
      check, false, geometry::Pose2d{2.0, 2.0, 0.36}));

  // Red rotated 180 deg -> (-2, -2, pi), wrapped near -pi.
  EXPECT_TRUE(rotate_session.PoseWithinStartTolerance(
      check, true, geometry::Pose2d{-1.8, -2.2, -std::numbers::pi + 0.2}));
  EXPECT_FALSE(rotate_session.PoseWithinStartTolerance(
      check, true, geometry::Pose2d{-2.0, -2.0, std::numbers::pi - 0.36}));

  // Non-finite pose fails closed.
  EXPECT_FALSE(rotate_session.PoseWithinStartTolerance(
      check, false, geometry::Pose2d{kNaN, 2.0, 0.0}));

  // Mirror symmetry flips X and heading -> (-2, 2, pi).
  cfg.alliance_flip = frc::trajectory::AllianceFlip::kMirror;
  MatchSession mirror_session{std::nullopt, cfg, mirror};
  EXPECT_TRUE(mirror_session.PoseWithinStartTolerance(
      check, true, geometry::Pose2d{-2.0, 2.0, std::numbers::pi}));
  EXPECT_FALSE(mirror_session.PoseWithinStartTolerance(
      check, true, geometry::Pose2d{-2.0, -2.0, std::numbers::pi}));
}

// ============================================================================
// AutoCoordinator full lifecycle, zero-alloc, deadlines & restart tests
// ============================================================================

struct TestAutoConfig {
  std::string progress_object;
  std::vector<std::string> default_routines;
  bool allow_legacy = false;
};

// Thread-local config handed into TestAutoNode(talos::Node&) because
// talos::testing::Sim::add<T>(name) constructs T(Node&).
TestAutoConfig* g_pending_test_auto_config = nullptr;

struct ScopedTestAutoConfig {
  explicit ScopedTestAutoConfig(TestAutoConfig cfg) : owned(std::move(cfg)) {
    prev = g_pending_test_auto_config;
    g_pending_test_auto_config = &owned;
  }
  ~ScopedTestAutoConfig() { g_pending_test_auto_config = prev; }
  TestAutoConfig owned;
  TestAutoConfig* prev = nullptr;
};

struct TestAutoNode {
  struct RoutineData {
    double stage_a_timeout_s = 1.0;
    talos::Duration hold_duration = 60ms;
    double target_speed_rps = 40.0;
  };

  explicit TestAutoNode(talos::Node& n)
      : node(n),
        pose(n.subscribe<geometry::PoseEstimate>("/pose_estimator/state")),
        ds(n),
        state_pub(n.publish<::autonomous::AutonomousState>(
            ::autonomous::topics::kState)),
        status_pub(n.publish<::autonomous::AutonomousStatus>(
            ::autonomous::topics::kStatus)),
        coordinator(n, BuildOptions(g_pending_test_auto_config != nullptr
                                        ? *g_pending_test_auto_config
                                        : TestAutoConfig{})) {}

  AutoCoordinatorOptions BuildOptions(TestAutoConfig cfg) {
    AutoCoordinatorOptions opts{};
    opts.progress_object = std::move(cfg.progress_object);
    opts.default_routines = std::move(cfg.default_routines);
    opts.subsystems = {"drivetrain", "mechanism"};

    if (cfg.allow_legacy) {
      opts.is_built_in_routine = [](std::string_view name) {
        return name == "legacy_move" || name == "empty_hold";
      };
      opts.synthesize_legacy_steps =
          [](std::string_view name, talos::Node& n,
             const DriveController& drive,
             RoutineAssets& assets) -> std::vector<std::string> {
        if (name == "legacy_move") {
          const double gx = RoutineUsableCoordinate(n, name, "goal_x_m", 4.0,
                                                    drive.field_length_m());
          const double gy = RoutineUsableCoordinate(n, name, "goal_y_m", 2.0,
                                                    drive.field_width_m());
          const std::string pose_id = "__legacy_" + std::string{name};
          assets.poses.emplace(
              pose_id, talos::geometry::SE2<double>{
                           0.0, talos::geometry::SE2<double>::Vector2{gx, gy}});
          return {"drive_to " + pose_id};
        }
        return {};
      };
    }

    opts.on_load_routine = [this](const RoutineLoadContext& ctx) {
      RoutineData rd{};
      rd.stage_a_timeout_s =
          RoutineParam(ctx.node, ctx.name, "stage_timeout_s", 1.0, true);
      rd.hold_duration = std::chrono::microseconds{RoutinePositiveIntParam(
          ctx.node, ctx.name, "hold_duration_us", 60000)};
      rd.target_speed_rps =
          RoutineParam(ctx.node, ctx.name, "target_speed_rps", 40.0, false);
      routine_data.push_back(rd);
    };

    opts.register_actions = [this](ActionRegistry& reg) {
      const ActionId wait_ready = reg.RegisterFn(
          "wait_ready", "Spin up mechanism until ready", nullptr,
          [this](const ActionContext&) {
            staged_cmd_active = true;
            staged_cmd_rps = active_data.target_speed_rps;
            return mechanism_ready ? ActionStatus::kSucceeded
                                   : ActionStatus::kRunning;
          },
          [this](const ActionContext&) { staged_cmd_active = false; },
          "mechanism");
      reg.SetPhaseTag(wait_ready,
                      static_cast<std::uint8_t>(::autonomous::Phase::SPINUP));

      const ActionId timed_act = reg.RegisterFn(
          "timed_act", "Run timed action with persistent ActiveTimer", nullptr,
          [this](const ActionContext& ctx) {
            if (coordinator.active_timer().Completed(
                    active_data.hold_duration)) {
              coordinator.active_timer().Reset();
              staged_cmd_active = false;
              return ActionStatus::kSucceeded;
            }
            staged_cmd_active = true;
            staged_cmd_rps = -active_data.target_speed_rps;
            coordinator.active_timer().MarkActive(ctx.now);
            return ActionStatus::kRunning;
          },
          [this](const ActionContext&) { staged_cmd_active = false; },
          "mechanism");
      reg.SetPhaseTag(timed_act,
                      static_cast<std::uint8_t>(::autonomous::Phase::FEED));
    };

    opts.on_apply_routine = [this](std::size_t idx) {
      active_data = routine_data[idx];
      apply_count += 1;
    };

    opts.extra_deadline_expired =
        [this](::autonomous::Phase phase, talos::Time now,
               talos::Time action_started, std::size_t idx) {
          return (phase == ::autonomous::Phase::SPINUP ||
                  phase == ::autonomous::Phase::FEED) &&
                 std::chrono::duration<double>(now - action_started).count() >=
                     routine_data[idx].stage_a_timeout_s;
        };

    opts.on_stop_subsystem = [this](std::string_view subsystem,
                                    std::string_view /*source*/) {
      if (subsystem == "mechanism") {
        staged_cmd_active = false;
        stop_mechanism_calls += 1;
      }
    };

    opts.on_before_step_runner = [this]() {
      staged_cmd_active = false;
      staged_cmd_rps = 0.0;
    };

    opts.on_reset_routine = [this]() { reset_count += 1; };

    return opts;
  }

  void update() {
    last_result = coordinator.Step(ds, pose, node.now());
    flushed_active = last_result.active;
    flushed_cmd_active = last_result.active && staged_cmd_active;
    flushed_cmd_rps = flushed_cmd_active ? staged_cmd_rps : 0.0;
    state_pub.send(::autonomous::AutonomousState{
        last_result.phase, last_result.routine_index, last_result.step_index});
    status_pub.send(
        ::autonomous::AutonomousStatus{last_result.start_pose_mismatch});
  }

  talos::Node& node;
  talos::Subscription<geometry::PoseEstimate> pose;
  talos::DriverStation ds;
  talos::Publisher<::autonomous::AutonomousState> state_pub;
  talos::Publisher<::autonomous::AutonomousStatus> status_pub;
  std::vector<RoutineData> routine_data;
  RoutineData active_data{};
  bool mechanism_ready = false;
  bool staged_cmd_active = false;
  double staged_cmd_rps = 0.0;
  bool flushed_active = false;
  bool flushed_cmd_active = false;
  double flushed_cmd_rps = 0.0;
  int apply_count = 0;
  int reset_count = 0;
  int stop_mechanism_calls = 0;
  AutoStepResult last_result{};
  AutoCoordinator coordinator;
};

// REQ-CONTRACT-18
TEST(AutoCoordinatorTest, BadConfigFailsConstructionNamingExactKey) {
  const struct {
    const char* key;
    const char* auto_toml;
  } cases[] = {
      {"routines", "routines = []"},
      {"routines", "routines = ['unknown']"},
      {"routines",
       "routines = ['a', 'a']\n[subsystems.autonomous.routine.a]\nsteps = []"},
      {"default_routine",
       "routines = ['a']\ndefault_routine = 'missing'\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"routines",
       "routines = ['a']\n[subsystems.autonomous.routine.a]\n"
       "steps = ['do missing_action']"},
      {"routines",
       "routines = ['a']\n[subsystems.autonomous.routine.a]\n"
       "steps = ['drive_to missing_pose']"},
      {"routine.a.start_y_m",
       "routines = ['a']\n[subsystems.autonomous.routine.a]\n"
       "start_x_m = 2.0\nsteps = []"},
      {"pose.p1.x_m",
       "routines = ['a']\n[subsystems.autonomous.pose.p1]\n"
       "x_m = 100.0\ny_m = 2.0\nyaw_rad = 0.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"pose.p1.max_linear_mps",
       "routines = ['a']\n[subsystems.autonomous.pose.p1]\n"
       "x_m = 2.0\ny_m = 2.0\nyaw_rad = 0.0\nmax_linear_mps = 0.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"pose.p1.max_linear_mps",
       "routines = ['a']\n[subsystems.autonomous.pose.p1]\n"
       "x_m = 2.0\ny_m = 2.0\nyaw_rad = 0.0\nmax_linear_mps = 100.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"pose.p1.position_tolerance_m",
       "routines = ['a']\n[subsystems.autonomous.pose.p1]\n"
       "x_m = 2.0\ny_m = 2.0\nyaw_rad = 0.0\nposition_tolerance_m = 0.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"pose.p1.position_tolerance_m",
       "routines = ['a']\n[subsystems.autonomous.pose.p1]\n"
       "x_m = 2.0\ny_m = 2.0\nyaw_rad = 0.0\nposition_tolerance_m = 5.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"drive_timeout_s",
       "routines = ['a']\ndrive_timeout_s = 0.0\n"
       "[subsystems.autonomous.routine.a]\nsteps = []"},
      {"routine.a.start_pose_tolerance_m",
       "routines = ['a']\n[subsystems.autonomous.routine.a]\n"
       "start_pose_tolerance_m = 0.0\nsteps = []"},
  };
  for (const auto& row : cases) {
    SCOPED_TRACE(row.auto_toml);
    auto sim = talos::testing::Sim::FromToml(MakeBaseToml(row.auto_toml));
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<TestAutoNode>("autonomous"); }, row.key));
  }
}

// REQ-RT-06
// REQ-SAFE-31
TEST(AutoCoordinatorTest, FullLifecycleStartPoseGateAndZeroAllocStep) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["score_and_drive", "idle_only"]
default_routine = "score_and_drive"
[subsystems.autonomous.pose.goal]
x_m = 5.0
y_m = 2.0
yaw_rad = 0.0
[subsystems.autonomous.routine.score_and_drive]
start_x_m = 2.0
start_y_m = 2.0
start_yaw_rad = 0.0
hold_duration_us = 60000
steps = [
  "do wait_ready",
  "do timed_act",
  "stop mechanism",
  "drive_to goal",
]
[subsystems.autonomous.routine.idle_only]
steps = []
)"));
  ScopedTestAutoConfig cfg_guard{TestAutoConfig{.progress_object = shm.name()}};
  auto& node = sim.add<TestAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  // Booting directly into enabled auto must stay INHIBITED.
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::INHIBITED);
  EXPECT_FALSE(node.flushed_active);

  // Disabled with unknown alliance transitions INHIBITED -> IDLE without a
  // false mismatch alert; once Blue alliance is known, an out-of-tolerance pose
  // raises start_pose_mismatch.
  hw.set_driver_station(talos::testing::DsPacket(ds::kAutonomous));
  PublishPose(sim, 3.5, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);

  auto blue_disabled = talos::testing::DsPacket(ds::kAutonomous);
  blue_disabled.fms.alliance = ds::Alliance::kBlue;
  hw.set_driver_station(blue_disabled);
  PublishPose(sim, 3.5, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);

  // Enabled auto outside start pose refuses to arm and keeps lanes released.
  auto blue_auto = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
  blue_auto.fms.alliance = ds::Alliance::kBlue;
  hw.set_driver_station(blue_auto);
  PublishPose(sim, 3.5, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  EXPECT_TRUE(node.last_result.start_pose_mismatch);
  EXPECT_FALSE(node.flushed_active);

  // Move inside tolerance -> arms into SPINUP.
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::SPINUP);
  EXPECT_FALSE(node.last_result.start_pose_mismatch);
  EXPECT_TRUE(node.flushed_active);
  EXPECT_TRUE(node.flushed_cmd_active);
  EXPECT_DOUBLE_EQ(node.flushed_cmd_rps, 40.0);
  EXPECT_EQ(node.apply_count, 1);

  // Ready -> advances to FEED for 60 ms (3 ticks) -> stop mechanism -> DRIVE.
  node.mechanism_ready = true;
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::FEED);
  EXPECT_DOUBLE_EQ(node.flushed_cmd_rps, -40.0);

  for (int i = 0; i < 3; ++i) {
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
  }
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_EQ(node.stop_mechanism_calls, 1);
  EXPECT_FALSE(node.flushed_cmd_active);

  // Zero heap allocations across steady-state drive and replanning.
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      why.empty()) {
    PublishPose(sim, 2.0, 2.0, 0.0);
    talos::testing::AllocationProbe steady;
    steady.start();
    sim.step(kTickPeriod);
    EXPECT_EQ(steady.stop(), 0u) << steady.sites();
    EXPECT_TRUE(node.last_result.drive.active);
    EXPECT_GT(node.last_result.drive.vx_mps, 0.0);

    // Jump > replan_step_m triggers zero-alloc replan.
    PublishPose(sim, 2.4, 2.0, 0.0);
    talos::testing::AllocationProbe replan;
    replan.start();
    sim.step(kTickPeriod);
    EXPECT_EQ(replan.stop(), 0u) << replan.sites();
    EXPECT_TRUE(node.last_result.drive.active);
  }

  // Arriving at goal finishes cleanly in HOLD with all lanes released.
  for (int i = 0;
       i < 200 && node.last_result.phase != ::autonomous::Phase::HOLD; ++i) {
    PublishPose(sim, 5.0, 2.0, 0.0);
    sim.step(kTickPeriod);
  }
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::HOLD);
  EXPECT_FALSE(node.flushed_active);
  EXPECT_FALSE(node.last_result.drive.active);
}

TEST(AutoCoordinatorTest,
     PovSelectionAndSameMatchResumeWithoutRefiringOrCountingOutage) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["timed_run", "empty_a", "empty_b"]
default_routine = "timed_run"
[subsystems.autonomous.routine.timed_run]
hold_duration_us = 300000
steps = ["do wait_ready", "do timed_act"]
[subsystems.autonomous.routine.empty_a]
steps = []
[subsystems.autonomous.routine.empty_b]
steps = []
)"));
  ScopedTestAutoConfig cfg_guard{TestAutoConfig{.progress_object = shm.name()}};
  auto& node = sim.add<TestAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  const auto pov = [&](int angle, unsigned flags = 0) {
    auto pkt = talos::testing::DsPacket(flags);
    pkt.joysticks[0].connected = true;
    pkt.joysticks[0].pov_count = 1;
    pkt.joysticks[0].povs[0] = static_cast<std::int16_t>(angle);
    hw.set_driver_station(pkt);
    sim.step(kTickPeriod);
  };

  // Held POV on first connected packet is seeded, not an edge.
  pov(90);
  EXPECT_EQ(node.last_result.routine_index, 0u);
  pov(-1);
  pov(90);
  EXPECT_EQ(node.last_result.routine_index, 1u);
  pov(-1);
  pov(270);
  EXPECT_EQ(node.last_result.routine_index, 0u);
  // Wrap backward 0 -> 2, then forward 2 -> 0.
  pov(-1);
  pov(270);
  EXPECT_EQ(node.last_result.routine_index, 2u);
  pov(-1);
  pov(90);
  EXPECT_EQ(node.last_result.routine_index, 0u);

  // Start routine 0 in SPINUP, then ready -> enter FEED, then drop DS past
  // command_timeout_us (100 ms) so DS goes stale mid-action.
  pov(-1, ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::SPINUP);
  // POV pressed while enabled must not change latched routine.
  node.mechanism_ready = true;
  pov(90, ds::kEnabled | ds::kAutonomous);
  EXPECT_EQ(node.last_result.routine_index, 0u);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::FEED);

  talos::Duration commanded_feed = 20ms;
  hw.stop_driver_station();
  for (int i = 0; i < 15; ++i) {
    sim.step(kTickPeriod);
    if (node.flushed_active &&
        node.last_result.phase == ::autonomous::Phase::FEED) {
      commanded_feed += kTickPeriod;
    }
  }
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::FEED);
  EXPECT_FALSE(node.flushed_active);
  EXPECT_LT(commanded_feed, 300ms);

  // Re-enabling in the same match resumes FEED without refiring or counting
  // the released outage ticks; total commanded FEED time equals 300 ms.
  int guard = 0;
  while (node.last_result.phase != ::autonomous::Phase::HOLD && guard++ < 25) {
    pov(-1, ds::kEnabled | ds::kAutonomous);
    if (node.flushed_active &&
        node.last_result.phase == ::autonomous::Phase::FEED) {
      commanded_feed += kTickPeriod;
    }
  }
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::HOLD);
  EXPECT_EQ(commanded_feed, 300ms);
}

TEST(AutoCoordinatorTest, ExtraAndDriveDeadlinesAbortWithoutAbortingHold) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["stage_timeout", "drive_timeout", "empty"]
default_routine = "stage_timeout"
[subsystems.autonomous.pose.far]
x_m = 12.0
y_m = 4.0
yaw_rad = 0.0
[subsystems.autonomous.routine.stage_timeout]
stage_timeout_s = 0.5
steps = ["do wait_ready"]
[subsystems.autonomous.routine.drive_timeout]
drive_timeout_s = 0.5
steps = ["drive_to far"]
[subsystems.autonomous.routine.empty]
steps = []
)"));
  ScopedTestAutoConfig cfg_guard{TestAutoConfig{.progress_object = shm.name()}};
  auto& node = sim.add<TestAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  const auto pov = [&](int angle) {
    auto pkt = talos::testing::DsPacket(0);
    pkt.joysticks[0].connected = true;
    pkt.joysticks[0].pov_count = 1;
    pkt.joysticks[0].povs[0] = static_cast<std::int16_t>(angle);
    hw.set_driver_station(pkt);
    sim.step(kTickPeriod);
  };

  // Routine 0: extra deadline aborts SPINUP at 500 ms.
  pov(-1);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::SPINUP);
  sim.step(520ms);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED);
  EXPECT_FALSE(node.flushed_active);

  // New match via teleop -> select routine 1 (drive_timeout) via POV.
  hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
  sim.step(kTickPeriod);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
  pov(-1);
  pov(90);
  pov(-1);
  ASSERT_EQ(node.last_result.routine_index, 1u);

  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  // Even through a pose outage, wall deadline aborts DRIVE at 500 ms.
  sim.step(520ms);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED);
  EXPECT_FALSE(node.flushed_active);

  // New match -> select routine 2 (empty -> HOLD); long wait stays HOLD.
  hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
  sim.step(kTickPeriod);
  pov(-1);
  pov(90);
  pov(-1);
  ASSERT_EQ(node.last_result.routine_index, 2u);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::HOLD);
  sim.step(2s);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::HOLD);
}

// REQ-SAFE-31
TEST(AutoCoordinatorTest,
     WriteAheadPersistenceResumesMidActionAndCorruptOrMismatchHoldsForMatch) {
  ScopedTempDir sessions;
  ScopedShmObject shm;
  const std::string toml = MakeBaseToml(R"(
routines = ["timed_then_drive"]
default_routine = "timed_then_drive"
[subsystems.autonomous.pose.goal]
x_m = 6.0
y_m = 2.0
yaw_rad = 0.0
[subsystems.autonomous.routine.timed_then_drive]
hold_duration_us = 300000
steps = [
  "do wait_ready",
  "do timed_act",
  "drive_to goal",
]
)");

  // Life 1: runs 3 ticks in FEED (40 ms elapsed + 100 ms command_timeout
  // write-ahead = 140 ms persisted) and exits mid-step.
  {
    auto sim1 = talos::testing::Sim::FromToml(toml);
    sim1.set_session_dir(SubDir(sessions, "life1"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n1 = sim1.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw1{sim1};
    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 7;
    hw1.set_driver_station(pkt);
    sim1.step(kTickPeriod);

    n1.mechanism_ready = true;
    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 7;
    hw1.set_driver_station(pkt);
    for (int i = 0; i < 4; ++i) {
      PublishPose(sim1, 2.0, 2.0, 0.0);
      sim1.step(kTickPeriod);
    }
    ASSERT_EQ(n1.last_result.phase, ::autonomous::Phase::FEED);

    // Verify write-ahead: SHM record is already persisted with armed == 1 and
    // user_elapsed_ns >= 140 ms before Life 1 shuts down.
    ProgressStore<MatchProgress> reader{SubDir(sessions, "reader"), shm.name()};
    const auto saved = reader.Load();
    ASSERT_TRUE(saved.has_value());
    EXPECT_EQ(saved->armed, 1u);
    EXPECT_EQ(saved->action, 1u);
    // the published step is the one running, for Studio's list.
    EXPECT_EQ(sim1.latest<::autonomous::AutonomousState>("/autonomous/state")
                  ->step_index(),
              1u);
    EXPECT_EQ(saved->match_number, 7u);
    EXPECT_GE(saved->user_elapsed_ns, 140'000'000LL);
  }

  // Life 2: restarts in the same match -> restores action 1 (FEED) with
  // persisted credit, so it finishes FEED in <= 9 ticks rather than 15.
  {
    auto sim2 = talos::testing::Sim::FromToml(toml);
    sim2.set_session_dir(SubDir(sessions, "life2"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n2 = sim2.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw2{sim2};
    sim2.step(200ms);  // Advance monotonic clock past Life 1's armed_at.

    auto pkt = talos::testing::DsPacket(0);
    pkt.fms.match_number = 7;
    hw2.set_driver_station(pkt);
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::FEED);
    EXPECT_FALSE(n2.flushed_active);

    pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 7;
    hw2.set_driver_station(pkt);
    int feed_ticks = 0;
    for (int i = 0;
         i < 20 && n2.last_result.phase != ::autonomous::Phase::DRIVE; ++i) {
      PublishPose(sim2, 2.0, 2.0, 0.0);
      sim2.step(kTickPeriod);
      if (n2.last_result.phase == ::autonomous::Phase::FEED) {
        ++feed_ticks;
      }
    }
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::DRIVE);
    EXPECT_LE(feed_ticks, 9);
  }

  // Redeployed with a changed routine list mid-match -> signature mismatch
  // latches HOLD until a new match.
  {
    const std::string changed_toml = MakeBaseToml(R"(
routines = ["other_routine"]
default_routine = "other_routine"
[subsystems.autonomous.routine.other_routine]
steps = ["do wait_ready"]
)");
    auto sim_sig = talos::testing::Sim::FromToml(changed_toml);
    sim_sig.set_session_dir(SubDir(sessions, "life_sig"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n_sig = sim_sig.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw_sig{sim_sig};
    sim_sig.step(500ms);
    auto pkt = talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous);
    pkt.fms.match_number = 7;
    hw_sig.set_driver_station(pkt);
    sim_sig.step(kTickPeriod);
    EXPECT_EQ(n_sig.last_result.phase, ::autonomous::Phase::HOLD);
    EXPECT_FALSE(n_sig.flushed_active);
  }

  // Corrupt SHM record latches HOLD until a new match (teleop).
  DamageProgressObject(shm.name(), [](ProgressFile<MatchProgress>& file) {
    std::memset(static_cast<void*>(&file), 0xab, sizeof file);
  });
  {
    auto sim3 = talos::testing::Sim::FromToml(toml);
    sim3.set_session_dir(SubDir(sessions, "life3"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n3 = sim3.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw3{sim3};

    hw3.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim3.step(kTickPeriod);
    EXPECT_EQ(n3.last_result.phase, ::autonomous::Phase::HOLD);
    EXPECT_FALSE(n3.flushed_active);

    // Same match disable + re-enable stays in HOLD.
    hw3.set_driver_station(talos::testing::DsPacket(0));
    sim3.step(kTickPeriod);
    hw3.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim3.step(kTickPeriod);
    EXPECT_EQ(n3.last_result.phase, ::autonomous::Phase::HOLD);

    // New match (teleop) clears HOLD to IDLE and arms cleanly.
    hw3.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
    sim3.step(kTickPeriod);
    EXPECT_EQ(n3.last_result.phase, ::autonomous::Phase::IDLE);
    hw3.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim3.step(kTickPeriod);
    EXPECT_EQ(n3.last_result.phase, ::autonomous::Phase::SPINUP);
  }
}

// REQ-SAFE-31
TEST(AutoCoordinatorTest,
     UnarmedAndStaleBootRecordsStayInhibitedUntilDisabled) {
  ScopedTempDir sessions;
  ScopedShmObject shm;
  const std::string toml = MakeBaseToml(R"(
routines = ["simple"]
default_routine = "simple"
[subsystems.autonomous.routine.simple]
steps = ["do wait_ready"]
)");

  // Write an unarmed record (armed == 0) by running disabled.
  {
    auto sim1 = talos::testing::Sim::FromToml(toml);
    sim1.set_session_dir(SubDir(sessions, "unarmed1"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    sim1.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw1{sim1};
    hw1.set_driver_station(talos::testing::DsPacket(0));
    sim1.step(kTickPeriod);
  }
  {
    auto sim2 = talos::testing::Sim::FromToml(toml);
    sim2.set_session_dir(SubDir(sessions, "unarmed2"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n2 = sim2.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw2{sim2};
    hw2.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::INHIBITED);
    hw2.set_driver_station(talos::testing::DsPacket(0));
    sim2.step(kTickPeriod);
    EXPECT_EQ(n2.last_result.phase, ::autonomous::Phase::IDLE);
  }

  // Write an armed record, then rewrite boot_id to simulate a prior OS boot.
  {
    auto sim3 = talos::testing::Sim::FromToml(toml);
    sim3.set_session_dir(SubDir(sessions, "boot1"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    sim3.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw3{sim3};
    hw3.set_driver_station(talos::testing::DsPacket(0));
    sim3.step(kTickPeriod);
    hw3.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim3.step(kTickPeriod);
  }
  DamageProgressObject(shm.name(), [](ProgressFile<MatchProgress>& file) {
    for (auto& slot : file.slots) {
      if (slot.header.magic == kProgressMagic) {
        slot.header.boot_id ^= 0x10ULL;
        slot.checksum = ProgressStore<MatchProgress>::ComputeChecksum(slot);
      }
    }
  });
  {
    auto sim4 = talos::testing::Sim::FromToml(toml);
    sim4.set_session_dir(SubDir(sessions, "boot2"));
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& n4 = sim4.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw4{sim4};
    hw4.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim4.step(kTickPeriod);
    EXPECT_EQ(n4.last_result.phase, ::autonomous::Phase::INHIBITED);
    hw4.set_driver_station(talos::testing::DsPacket(0));
    sim4.step(kTickPeriod);
    EXPECT_EQ(n4.last_result.phase, ::autonomous::Phase::IDLE);
  }
}

TEST(AutoCoordinatorTest, LegacySynthesizedRoutinesWorkGenerically) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
goal_x_m = 4.5
goal_y_m = 2.0
)"));
  ScopedTestAutoConfig cfg_guard{TestAutoConfig{
      .progress_object = shm.name(),
      .default_routines = {"legacy_move", "empty_hold"},
      .allow_legacy = true,
  }};
  auto& node = sim.add<TestAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};
  EXPECT_EQ(node.coordinator.routine_count(), 2u);
  EXPECT_EQ(node.coordinator.routine_name(0), "legacy_move");
  EXPECT_EQ(node.coordinator.routine_name(1), "empty_hold");
  EXPECT_EQ(node.coordinator.robot_config().hardware.command_timeout_us,
            100000);

  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  PublishPose(sim, 2.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_TRUE(node.last_result.drive.active);
  EXPECT_GT(node.last_result.drive.vx_mps, 0.0);
}

// REQ-CONTRACT-18: compass-degree POV parameters cycle autonomous routines
// while disabled on matching POV angles and ignore unconfigured angles.
TEST(AutoCoordinatorTest, CompassDegreePovSelectsRoutines) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(MakeBaseToml(R"(
routines = ["alpha", "beta", "gamma"]
default_routine = "alpha"
selection_next_deg = 0
selection_previous_deg = 180
[subsystems.autonomous.routine.alpha]
steps = []
[subsystems.autonomous.routine.beta]
steps = []
[subsystems.autonomous.routine.gamma]
steps = []
)"));
  ScopedTestAutoConfig cfg_guard{TestAutoConfig{.progress_object = shm.name()}};
  auto& node = sim.add<TestAutoNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  auto push_pov = [&](std::int16_t pov_deg) {
    auto pkt = talos::testing::DsPacket(0);
    pkt.joysticks[0].connected = true;
    pkt.joysticks[0].pov_count = 1;
    pkt.joysticks[0].povs[0] = pov_deg;
    hw.set_driver_station(pkt);
    sim.step(kTickPeriod);
  };

  push_pov(-1);  // Seed selection state while centered.
  EXPECT_EQ(node.coordinator.selected_routine(), 0u);

  // Old default 90 deg does not advance when overridden to 0 deg.
  push_pov(90);
  EXPECT_EQ(node.coordinator.selected_routine(), 0u);
  push_pov(-1);

  // 0 deg advances 0 -> 1 -> 2.
  push_pov(0);
  EXPECT_EQ(node.coordinator.selected_routine(), 1u);
  push_pov(-1);
  push_pov(0);
  EXPECT_EQ(node.coordinator.selected_routine(), 2u);
  push_pov(-1);

  // 180 deg steps back 2 -> 1 -> 0 -> 2.
  push_pov(180);
  EXPECT_EQ(node.coordinator.selected_routine(), 1u);
  push_pov(-1);
  push_pov(180);
  EXPECT_EQ(node.coordinator.selected_routine(), 0u);
  push_pov(-1);
  push_pov(180);
  EXPECT_EQ(node.coordinator.selected_routine(), 2u);
}

// REQ-SAFE-31, REQ-RT-06: E-stop fails closed even if kEnabled | kAutonomous
// bits remain set, stopping any active routine, resetting runner/state,
// outputting zero drive with active == false, preventing same-match re-arm,
// and keeping INHIBITED / IDLE states safe with zero heap allocations.
TEST(AutoCoordinatorTest, EStopFailsClosedStopsActiveRoutineAndBlocksRearm) {
  ScopedShmObject shm;
  const std::string toml = MakeBaseToml(R"(
routines = ["drive_run", "empty"]
default_routine = "drive_run"
[subsystems.autonomous.pose.far]
x_m = 8.0
y_m = 2.0
yaw_rad = 0.0
[subsystems.autonomous.routine.drive_run]
steps = ["drive_to far"]
[subsystems.autonomous.routine.empty]
steps = []
)");

  // 1. Freshly booted INHIBITED coordinator receiving kEStop stays INHIBITED.
  {
    auto sim = talos::testing::Sim::FromToml(toml);
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm.name()}};
    auto& node = sim.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw{sim};

    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous | ds::kEStop));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::INHIBITED);
    EXPECT_FALSE(node.last_result.active);
    EXPECT_FALSE(node.last_result.drive.active);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.omega_radps, 0.0);
    EXPECT_FALSE(node.flushed_active);
  }

  // 2. Active routine interrupted by E-stop (with kEnabled | kAutonomous still
  //    set) aborts cleanly, cancels runner, zeroes drive, prevents re-arm in
  //    the same match, and recovers only on a new match.
  {
    ScopedShmObject shm2;
    auto sim = talos::testing::Sim::FromToml(toml);
    ScopedTestAutoConfig cfg_guard{
        TestAutoConfig{.progress_object = shm2.name()}};
    auto& node = sim.add<TestAutoNode>("autonomous");
    talos::testing::SimHardware hw{sim};

    // Clean disabled -> IDLE.
    hw.set_driver_station(talos::testing::DsPacket(0));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);

    // IDLE receiving kEnabled | kAutonomous | kEStop refuses to arm.
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous | ds::kEStop));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
    EXPECT_FALSE(node.last_result.active);
    EXPECT_FALSE(node.last_result.drive.active);
    EXPECT_FALSE(node.coordinator.SelectRoutine(1, node.ds));

    // Normal enabled autonomous arms into DRIVE with active velocity command.
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
    ASSERT_TRUE(node.last_result.active);
    ASSERT_TRUE(node.last_result.drive.active);
    ASSERT_GT(node.last_result.drive.vx_mps, 0.0);
    const int resets_before = node.reset_count;

    // E-stop asserted while kEnabled | kAutonomous remain set: fail-closed
    // immediately with zero heap allocations.
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous | ds::kEStop));
    PublishPose(sim, 2.0, 2.0, 0.0);
    if (const auto why = talos::testing::AllocationProbe::Unsupported();
        why.empty()) {
      talos::testing::AllocationProbe probe;
      probe.start();
      sim.step(kTickPeriod);
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    } else {
      sim.step(kTickPeriod);
    }
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED);
    EXPECT_FALSE(node.last_result.active);
    EXPECT_FALSE(node.last_result.drive.active);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(node.last_result.drive.omega_radps, 0.0);
    EXPECT_FALSE(node.flushed_active);
    EXPECT_EQ(node.reset_count, resets_before + 1);

    // Clearing kEStop within the same match never resumes or re-arms.
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED);
    EXPECT_FALSE(node.last_result.active);
    EXPECT_FALSE(node.last_result.drive.active);

    // New match (teleop -> enabled auto) resets to IDLE and runs cleanly.
    hw.set_driver_station(talos::testing::DsPacket(ds::kTeleop));
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    PublishPose(sim, 2.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
    EXPECT_TRUE(node.last_result.active);
  }
}

}  // namespace
}  // namespace frc::autonomous
