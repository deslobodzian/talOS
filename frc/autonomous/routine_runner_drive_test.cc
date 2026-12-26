#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/autonomous_test_support.h"
#include "frc/autonomous/drive_controller.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/se2.h"
#include "talOS/geometry/so2.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::FollowerConfig;
using frc::trajectory::FollowerOutput;
using frc::trajectory::HolonomicFollower;
using frc::trajectory::Interpolation;
using frc::trajectory::MakeStraightLine;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialSpeedLimits;
using frc::trajectory::SpatialWaypoint;
using frc::trajectory::SpeedsFrame;
using frc::trajectory::StraightLineLimits;
using frc::trajectory::Trajectory;
using frc::trajectory::TrajectorySample;
using talos::config::FieldConfig;
using talos::geometry::SE2;
using talos::testing::AllocationProbe;
using namespace frc::autonomous::testing;

constexpr std::uint8_t kPhaseDrive = 1;
constexpr std::uint8_t kPhaseScore = 2;
constexpr std::uint8_t kPhasePrepare = 3;
constexpr std::uint8_t kPhaseOther = 4;

class ObserverAction final : public AutoAction {
 public:
  explicit ObserverAction(int finish_after_ticks = 0)
      : finish_after_ticks_(finish_after_ticks) {}

  void Start(const ActionContext& ctx) override {
    ++starts;
    run_steps = 0;
    saw_red = ctx.alliance_red;
    last_motion_paused = ctx.motion_paused;
    saw_phase_tag_ptr = ctx.phase_tag_out != nullptr;
  }

  ActionStatus Step(const ActionContext& ctx) override {
    ++total_steps;
    ++run_steps;
    last_motion_paused = ctx.motion_paused;
    motion_paused_history.push_back(ctx.motion_paused);
    saw_phase_tag_ptr = ctx.phase_tag_out != nullptr;
    if (override_phase_tag.has_value()) {
      ctx.SetPhaseTag(*override_phase_tag);
    }
    if (finish_after_ticks_ > 0 && run_steps >= finish_after_ticks_) {
      return ActionStatus::kSucceeded;
    }
    return ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& /*ctx*/) override { ++cancels; }

  int starts = 0;
  int total_steps = 0;
  int run_steps = 0;
  int cancels = 0;
  bool saw_red = false;
  bool last_motion_paused = false;
  bool saw_phase_tag_ptr = false;
  std::optional<std::uint8_t> override_phase_tag;
  std::vector<bool> motion_paused_history;

 private:
  int finish_after_ticks_;
};

// Zero-allocation observer for AllocationProbe tests (no std::vector push).
class FixedObserverAction final : public AutoAction {
 public:
  void Start(const ActionContext& ctx) override {
    ++starts;
    last_motion_paused = ctx.motion_paused;
  }

  ActionStatus Step(const ActionContext& ctx) override {
    ++steps;
    last_motion_paused = ctx.motion_paused;
    if (override_phase_tag.has_value()) {
      ctx.SetPhaseTag(*override_phase_tag);
    }
    return should_finish ? ActionStatus::kSucceeded : ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& /*ctx*/) override { ++cancels; }

  int starts = 0;
  int steps = 0;
  int cancels = 0;
  bool last_motion_paused = false;
  bool should_finish = false;
  std::optional<std::uint8_t> override_phase_tag;
};

Trajectory MakeLinearTrajectory() {
  std::vector<TrajectorySample> samples = {
      {.t_s = 0.0, .x_m = 1.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 0.0},
      {.t_s = 0.5, .x_m = 2.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 2.0},
      {.t_s = 1.0, .x_m = 3.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 0.0},
  };
  return Trajectory(std::move(samples), Interpolation::kHermite);
}

RoutineMotionConfig MakeBaseMotionConfig() { return MakeTestMotionConfig(); }

// ---------------------------------------------------------------------------
// Motion config validation
// ---------------------------------------------------------------------------

TEST(RoutineRunnerDriveTest, RejectsInvalidReplanThresholdsAndHugeMaxStep) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(4.0, 2.0, 0.0);

  auto compiled = RoutineRunner::Compile({"r", {"drive_to goal"}}, assets);
  ASSERT_TRUE(compiled.has_value());

  const double bad_values[] = {
      -0.01,
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  for (const double bad : bad_values) {
    RoutineMotionConfig cfg_m = MakeBaseMotionConfig();
    cfg_m.drive_to_replan_step_m = bad;
    EXPECT_THROW((void)RoutineRunner({*compiled}, &registry, cfg_m),
                 std::invalid_argument);

    RoutineMotionConfig cfg_rad = MakeBaseMotionConfig();
    cfg_rad.drive_to_replan_step_rad = bad;
    EXPECT_THROW((void)RoutineRunner({*compiled}, &registry, cfg_rad),
                 std::invalid_argument);

    std::string err;
    EXPECT_FALSE(RoutineRunner::Create(
                     std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, assets,
                     cfg_m, &err)
                     .has_value());
    EXPECT_FALSE(err.empty());
  }

  // Huge finite follower.max_step_s exceeding int64_t ns bounds fails closed.
  {
    RoutineMotionConfig huge_step_cfg = MakeBaseMotionConfig();
    huge_step_cfg.follower.max_step_s = 1e12;
    EXPECT_THROW((void)RoutineRunner({*compiled}, &registry, huge_step_cfg),
                 std::invalid_argument);
  }
}

// ---------------------------------------------------------------------------
// Pose-outage replan-from-rest & unplannable-pose non-fatal release
// ---------------------------------------------------------------------------

TEST(RoutineRunnerDriveTest, DriveToPoseOutageReplansFromRestAndConverges) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(4.0, 2.0, 0.0);

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"drive", {"drive_to goal"}}}, assets,
      MakeBaseMotionConfig());
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  // Build up motion along the straight-line profile.
  RunnerOutput out{};
  for (int t = 0; t < 15; ++t) {
    out = StepPlant(*runner, plant, t);
    ASSERT_EQ(out.phase, RunnerPhase::kRunning);
    ASSERT_TRUE(out.drive.active);
  }
  ASSERT_GT(out.drive.vx_mps, 0.5);

  // Drop pose validity for 5 ticks: must release drive (active = false).
  for (int t = 15; t < 20; ++t) {
    ExpectReleasedDrive(
        runner->Step(PoseInput(t, plant.pose, /*pose_valid=*/false)));
  }

  // Robot drifted during outage. First valid tick must replan from rest at the
  // new pose (active = true, commanded speeds 0, 0, 0).
  plant.pose = MakePose(1.3, 2.8, 0.25);
  plant.vx_robot_mps = 0.0;
  plant.vy_robot_mps = 0.0;
  plant.omega_radps = 0.0;
  ExpectRestDrive(runner->Step(PoseInput(20, plant.pose)));

  // Subsequent ticks follow the replanned profile to the target.
  out = RunToFinish(*runner, plant, /*start_tick=*/21);
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 4.0, kPosTolM);
  EXPECT_NEAR(plant.pose.translation().y(), 2.0, kPosTolM);
  EXPECT_NEAR(talos::geometry::WrapAngle(plant.pose.angle()), 0.0, kYawTolRad);
}

// REQ-CONTRACT-18: a pose's own max_linear_mps holds for the drive to it alone.
TEST(RoutineRunnerDriveTest, PoseSpeedLimitAppliesToThatDriveOnly) {
  constexpr double kSlowMps = 0.6;
  constexpr double kTrackingMarginMps = 0.05;
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(4.0, 2.0, 0.0);
  assets.poses["slow_goal"] = MakePose(4.0, 2.0, 0.0);
  assets.pose_max_linear_mps["slow_goal"] = kSlowMps;

  const auto top_speed_mps = [&](const std::string& step) {
    auto runner = RoutineRunner::Create(std::vector<RoutineSpec>{{"r", {step}}},
                                        assets, MakeBaseMotionConfig());
    if (!runner.has_value()) return 0.0;
    KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    double top_mps = 0.0;
    constexpr int kMaxTicks = 1000;
    for (int t = 0; t < kMaxTicks; ++t) {
      const RunnerOutput out = StepPlant(*runner, plant, t);
      if (out.phase == RunnerPhase::kFinished) break;
      top_mps =
          std::max(top_mps, std::hypot(out.drive.vx_mps, out.drive.vy_mps));
    }
    EXPECT_NEAR(plant.pose.translation().x(), 4.0, kPosTolM);
    return top_mps;
  };
  EXPECT_NEAR(top_speed_mps("drive_to slow_goal"), kSlowMps,
              kTrackingMarginMps);
  EXPECT_GT(top_speed_mps("drive_to goal"), 2.0 * kSlowMps);

  assets.pose_max_linear_mps["slow_goal"] =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(RoutineRunner::Compile({"r", {"drive_to slow_goal"}}, assets)
                   .has_value());
}

// REQ-CONTRACT-18: a pose's own position_tolerance_m keeps the drive to it
// going until it is that close.
TEST(RoutineRunnerDriveTest, PoseToleranceHoldsTheStepUntilThatClose) {
  constexpr double kCoarseM = 0.20;
  constexpr double kFineM = 0.005;
  constexpr double kGoalXM = 4.0;
  constexpr double kShoveM = 0.10;
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(kGoalXM, 2.0, 0.0);
  assets.poses["fine_goal"] = MakePose(kGoalXM, 2.0, 0.0);
  assets.pose_position_tolerance_m["fine_goal"] = kFineM;
  RoutineMotionConfig motion = MakeBaseMotionConfig();
  motion.follower.position_tolerance_m = kCoarseM;

  // The error left when the step ends, after a shove just short of the pose.
  const auto final_error_m = [&](const std::string& step) {
    auto runner = RoutineRunner::Create(std::vector<RoutineSpec>{{"r", {step}}},
                                        assets, motion);
    if (!runner.has_value()) return kGoalXM;
    KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    bool shoved = false;
    constexpr int kMaxTicks = 1000;
    for (int t = 0; t < kMaxTicks; ++t) {
      const RunnerOutput out = StepPlant(*runner, plant, t);
      const double error_m = std::abs(plant.pose.translation().x() - kGoalXM);
      if (out.phase == RunnerPhase::kFinished) return error_m;
      if (!shoved && error_m < kFineM) {
        plant.pose = MakePose(kGoalXM - kShoveM, 2.0, 0.0);
        shoved = true;
      }
    }
    return kGoalXM;
  };
  EXPECT_GT(final_error_m("drive_to goal"), 2.0 * kFineM);
  EXPECT_LE(final_error_m("drive_to fine_goal"), kFineM);

  assets.pose_position_tolerance_m["fine_goal"] = 0.0;
  EXPECT_FALSE(RoutineRunner::Compile({"r", {"drive_to fine_goal"}}, assets)
                   .has_value());
}

TEST(RoutineRunnerDriveTest,
     UnplannablePoseIsNonFatalRecoversAndBoundsByDeadline) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(3.0, 2.0, 0.0);

  const std::vector<RoutineSpec> specs = {
      {"standalone", {"drive_to goal"}},
      {"bounded", {"deadline wait 0.10 & drive_to goal"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeBaseMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. Finite pose with overflowing distance causes MakeStraightLine to fail
  // with kUnrepresentable (hypot(1.5e308, 1.5e308) == +Inf); runner releases
  // drive without aborting and recovers on the next plannable pose.
  const SE2<double> unplannable = MakePose(1.5e308, 1.5e308, 0.0);
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 3; ++t) {
    ExpectReleasedDrive(runner->Step(PoseInput(t, unplannable)));
  }

  // Recovery on valid pose: replans from rest and reaches target cleanly.
  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  ExpectRestDrive(runner->Step(PoseInput(3, plant.pose)));

  RunnerOutput out = RunToFinish(*runner, plant, /*start_tick=*/4);
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 3.0, kPosTolM);

  // 2. Under a deadline, persistent unplannable poses remain non-fatal and exit
  // cleanly when the wall deadline expires.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 5; ++t) {
    ExpectReleasedDrive(runner->Step(PoseInput(t, unplannable)));
  }
  out = runner->Step(PoseInput(5, unplannable));
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_FALSE(out.drive.active);
}

TEST(RoutineRunnerDriveTest,
     ResetMotionContinuityForcesReplanWithoutResettingStep) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(4.0, 2.0, 0.0);

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"two_step", {"wait 0.04", "drive_to goal"}}},
      assets, MakeBaseMotionConfig());
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  RunnerOutput out{};
  for (int t = 0; t < 15; ++t) {
    out = StepPlant(*runner, plant, t);
  }
  ASSERT_EQ(out.phase, RunnerPhase::kRunning);
  ASSERT_EQ(out.step_index, 1u);
  ASSERT_GT(out.drive.vx_mps, 0.4);

  // Disabled/outage transition calls ResetMotionContinuity(): step_index stays
  // at 1, and next valid tick replans from rest at the current pose.
  runner->ResetMotionContinuity();
  EXPECT_EQ(runner->phase(), RunnerPhase::kRunning);
  EXPECT_EQ(runner->step_index(), 1u);

  const RunnerOutput resumed = runner->Step(PoseInput(30, plant.pose));
  EXPECT_EQ(resumed.step_index, 1u);
  ExpectRestDrive(resumed);

  out = RunToFinish(*runner, plant, /*start_tick=*/31);
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 4.0, kPosTolM);
}

// ---------------------------------------------------------------------------
// Velocity-explained jump replanning & held-sample / overflow fail-closed
// ---------------------------------------------------------------------------

TEST(RoutineRunnerDriveTest,
     JumpReplanTriggersOnUnexplainedStepAndRespectsDisable) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(5.0, 2.0, 0.0);

  // 1. Default thresholds (0.0) disable jump replanning for backwards compat.
  {
    auto runner = RoutineRunner::Create(
        std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, assets,
        MakeBaseMotionConfig());
    ASSERT_TRUE(runner.has_value());
    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    (void)runner->Step(PoseInput(0, MakePose(1.0, 2.0, 0.0)));
    (void)runner->Step(PoseInput(1, MakePose(1.0, 2.0, 0.0)));
    // Jump pose by +0.60 m: disabled threshold means follower commands nonzero
    // correction instead of resetting to rest (0, 0, 0).
    const RunnerOutput jumped =
        runner->Step(PoseInput(2, MakePose(1.6, 2.0, 0.0)));
    EXPECT_TRUE(jumped.drive.active);
    EXPECT_GT(std::abs(jumped.drive.vx_mps), 0.1);
  }

  // 2. Enabled thresholds trigger replan-from-rest on translational or angular
  // jumps exceeding the configured limits, keeping drive.active = true at rest.
  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.drive_to_replan_step_m = 0.25;
  cfg.drive_to_replan_step_rad = 0.25;
  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  RunnerOutput out{};
  for (int t = 0; t < 10; ++t) {
    out = StepPlant(*runner, plant, t,
                    kSampleBaseNs + static_cast<std::uint64_t>(t * kTickDtNs));
  }
  ASSERT_GT(out.drive.vx_mps, 0.3);

  // Unexplained translational snap (+0.50 m with zero velocity).
  const SE2<double> snapped_pos = MakePose(plant.pose.translation().x() + 0.50,
                                           plant.pose.translation().y(), 0.0);
  ExpectRestDrive(runner->Step(RunnerInput{
      .now = TickTime(10),
      .pose = snapped_pos,
      .pose_valid = true,
      .pose_sample_time_ns =
          kSampleBaseNs + static_cast<std::uint64_t>(10 * kTickDtNs),
  }));

  // Advance 5 ticks so drive is moving again, then inject an unexplained
  // heading snap (+0.60 rad with zero omega).
  plant.pose = snapped_pos;
  plant.vx_robot_mps = 0.0;
  for (int t = 11; t < 16; ++t) {
    out = StepPlant(*runner, plant, t,
                    kSampleBaseNs + static_cast<std::uint64_t>(t * kTickDtNs));
  }
  ASSERT_GT(out.drive.vx_mps, 0.2);

  const SE2<double> snapped_yaw =
      MakePose(plant.pose.translation().x(), plant.pose.translation().y(),
               plant.pose.angle() + 0.60);
  ExpectRestDrive(runner->Step(RunnerInput{
      .now = TickTime(16),
      .pose = snapped_yaw,
      .vx_mps = plant.vx_robot_mps,
      .vy_mps = plant.vy_robot_mps,
      .omega_radps = 0.0,
      .pose_valid = true,
      .pose_sample_time_ns =
          kSampleBaseNs + static_cast<std::uint64_t>(16 * kTickDtNs),
  }));
}

TEST(RoutineRunnerDriveTest,
     VelocityExplainedMotionAndHeldSampleCatchUpAvoidFalseReplan) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(1.0, 6.0, kHalfPiRad);

  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.drive_to_replan_step_m = 0.25;
  cfg.drive_to_replan_step_rad = 0.25;

  // 1. Robot-frame velocity rotated into field frame at yaw = +pi/2: moving
  // +0.50 m along +Y in 0.20 s at robot vx = 2.5 m/s exceeds 0.25 m raw step
  // but is fully velocity-explained -> no false replan.
  for (const SpeedsFrame frame : {SpeedsFrame::kRobot, SpeedsFrame::kField}) {
    SCOPED_TRACE(frame == SpeedsFrame::kRobot ? "kRobot" : "kField");
    auto runner = RoutineRunner::Create(
        std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, assets, cfg);
    ASSERT_TRUE(runner.has_value());

    const double vx_in = (frame == SpeedsFrame::kRobot) ? 1.0 : 0.0;
    const double vy_in = (frame == SpeedsFrame::kRobot) ? 0.0 : 1.0;
    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    (void)runner->Step(RunnerInput{
        .now = TickTime(0),
        .pose = MakePose(1.0, 2.0, kHalfPiRad),
        .vx_mps = vx_in,
        .vy_mps = vy_in,
        .pose_valid = true,
        .velocity_frame = frame,
        .pose_sample_time_ns = kSampleBaseNs,
    });
    // Advance 0.40 s with pose moving +0.40 m in +Y (> 0.25 m threshold, fully
    // explained by 1.0 m/s * 0.40 s). Must NOT replan to rest (0, 0, 0).
    const RunnerOutput moved = runner->Step(RunnerInput{
        .now = talos::Time::from_nanos(kStartTimeNs + 400'000'000LL),
        .pose = MakePose(1.0, 2.4, kHalfPiRad),
        .vx_mps = vx_in,
        .vy_mps = vy_in,
        .pose_valid = true,
        .velocity_frame = frame,
        .pose_sample_time_ns = kSampleBaseNs + 400'000'000ULL,
    });
    EXPECT_TRUE(moved.drive.active);
    EXPECT_GT(std::hypot(moved.drive.vx_mps, moved.drive.vy_mps), 0.5);
  }

  // 2. Held-sample catch-up: pose_sample_time_ns stays flat for 7 ticks
  // (dt_s = 0), then jumps +160 ms while wall step_ns is only 20 ms.
  // Displacement of 0.32 m (> 0.25 m threshold) is explained by 2.0 m/s *
  // 0.16s.
  {
    RoutineAssets x_assets;
    x_assets.actions = &registry;
    x_assets.poses["goal"] = MakePose(6.0, 2.0, 0.0);
    auto runner = RoutineRunner::Create(
        std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, x_assets, cfg);
    ASSERT_TRUE(runner.has_value());

    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    const RunnerOutput t0 = runner->Step(RunnerInput{
        .now = TickTime(0),
        .pose = MakePose(1.0, 2.0, 0.0),
        .vx_mps = 2.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs,
    });
    ASSERT_TRUE(t0.drive.active);

    // 7 held ticks with identical pose_sample_time_ns (dt_s == 0.0).
    for (int t = 1; t <= 7; ++t) {
      const RunnerOutput held = runner->Step(RunnerInput{
          .now = TickTime(t),
          .pose = MakePose(1.0, 2.0, 0.0),
          .vx_mps = 2.0,
          .pose_valid = true,
          .pose_sample_time_ns = kSampleBaseNs,
      });
      EXPECT_TRUE(held.drive.active);
      EXPECT_GT(held.drive.vx_mps, 0.01);
    }

    // Catch-up tick at t=8 (wall step = 20 ms, sample step = 160 ms):
    // 0.32 m displacement is explained by sample dt (0.16 s * 2.0 m/s),
    // NOT by wall dt (0.02 s * 2.0 m/s = 0.04 m). Must NOT replan.
    const RunnerOutput catch_up = runner->Step(RunnerInput{
        .now = TickTime(8),
        .pose = MakePose(1.32, 2.0, 0.0),
        .vx_mps = 2.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs + 160'000'000ULL,
    });
    EXPECT_TRUE(catch_up.drive.active);
    EXPECT_GT(catch_up.drive.vx_mps, 0.05);

    // Conversely, a pose jump while pose_sample_time_ns is held (dt_s == 0)
    // is unexplained and MUST replan from rest (0, 0, 0).
    const RunnerOutput held_jump = runner->Step(RunnerInput{
        .now = TickTime(9),
        .pose = MakePose(1.70, 2.0, 0.0),
        .vx_mps = 2.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs + 160'000'000ULL,
    });
    EXPECT_TRUE(held_jump.drive.active);
    EXPECT_NEAR(held_jump.drive.vx_mps, 0.0, kExactEps);
    EXPECT_NEAR(held_jump.drive.vy_mps, 0.0, kExactEps);
    EXPECT_NEAR(held_jump.drive.omega_radps, 0.0, kExactEps);

    // Non-increasing (backwards) pose_sample_time_ns also yields dt_s == 0, so
    // an unexplained displacement triggers replan.
    (void)runner->Step(RunnerInput{
        .now = TickTime(10),
        .pose = MakePose(1.70, 2.0, 0.0),
        .vx_mps = 2.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs + 160'000'000ULL,
    });
    const RunnerOutput backwards_ts = runner->Step(RunnerInput{
        .now = TickTime(11),
        .pose = MakePose(2.10, 2.0, 0.0),
        .vx_mps = 2.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs + 100'000'000ULL,
    });
    EXPECT_TRUE(backwards_ts.drive.active);
    EXPECT_NEAR(backwards_ts.drive.vx_mps, 0.0, kExactEps);

    // Mixed non-zero -> zero pose_sample_time_ns does NOT fall back to wall
    // step_ns (dt_s == 0 fail-closed), so 0.40 m move triggers replan.
    (void)runner->Step(RunnerInput{
        .now = TickTime(12),
        .pose = MakePose(2.10, 2.0, 0.0),
        .vx_mps = 1.0,
        .pose_valid = true,
        .pose_sample_time_ns = kSampleBaseNs + 200'000'000ULL,
    });
    const RunnerOutput mixed_ts = runner->Step(RunnerInput{
        .now = talos::Time::from_nanos(TickTime(12).nanos() + 400'000'000LL),
        .pose = MakePose(2.50, 2.0, 0.0),
        .vx_mps = 1.0,
        .pose_valid = true,
        .pose_sample_time_ns = 0,
    });
    EXPECT_TRUE(mixed_ts.drive.active);
    EXPECT_NEAR(mixed_ts.drive.vx_mps, 0.0, kExactEps);
  }

  // 3. When both pose_sample_time_ns values are 0, HasEstimateStepped falls
  // back to wall step_ns; angular wrap across +/-pi explained by omega avoids
  // false replanning.
  {
    RoutineAssets wrap_assets;
    wrap_assets.actions = &registry;
    wrap_assets.poses["goal"] = MakePose(6.0, 2.0, 0.0);
    auto runner = RoutineRunner::Create(
        std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, wrap_assets, cfg);
    ASSERT_TRUE(runner.has_value());

    constexpr double kYawBeforePi = 2.90;
    constexpr double kOmegaRadps = 2.0;
    constexpr double kStepS = 0.25;  // dyaw = +0.50 rad (> 0.25 rad threshold).
    const double yaw_after_pi =
        talos::geometry::WrapAngle(kYawBeforePi + kOmegaRadps * kStepS);

    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    (void)runner->Step(RunnerInput{
        .now = TickTime(0),
        .pose = MakePose(1.0, 2.0, kYawBeforePi),
        .vx_mps = 1.6,
        .omega_radps = kOmegaRadps,
        .pose_valid = true,
        .velocity_frame = SpeedsFrame::kField,
        .pose_sample_time_ns = 0,
    });
    const RunnerOutput wrapped_ok = runner->Step(RunnerInput{
        .now = talos::Time::from_nanos(kStartTimeNs + 250'000'000LL),
        .pose = MakePose(1.40, 2.0, yaw_after_pi),
        .vx_mps = 1.6,
        .omega_radps = kOmegaRadps,
        .pose_valid = true,
        .velocity_frame = SpeedsFrame::kField,
        .pose_sample_time_ns = 0,
    });
    EXPECT_TRUE(wrapped_ok.drive.active);
    EXPECT_GT(std::hypot(wrapped_ok.drive.vx_mps, wrapped_ok.drive.vy_mps),
              0.2);
  }
}

TEST(RoutineRunnerDriveTest, NonFiniteAndOverflowingVelocityFailClosed) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(5.0, 2.0, 0.0);

  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.drive_to_replan_step_m = 0.25;
  cfg.drive_to_replan_step_rad = 0.25;
  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"r", {"drive_to goal"}}}, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  // 1. Directly non-finite velocity releases drive and forces replan on next
  // valid tick.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  const RunnerOutput moving = runner->Step(RunnerInput{
      .now = TickTime(1),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  ASSERT_GT(moving.drive.vx_mps, 0.0);

  const RunnerOutput bad_vel = runner->Step(RunnerInput{
      .now = TickTime(2),
      .pose = MakePose(1.0, 2.0, 0.0),
      .vx_mps = std::numeric_limits<double>::quiet_NaN(),
      .pose_valid = true,
  });
  EXPECT_EQ(bad_vel.phase, RunnerPhase::kRunning);
  EXPECT_FALSE(bad_vel.drive.active);

  const RunnerOutput after_bad = runner->Step(RunnerInput{
      .now = TickTime(3),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_TRUE(after_bad.drive.active);
  EXPECT_NEAR(after_bad.drive.vx_mps, 0.0, kExactEps);

  // 2. Finite overflowing velocity with held sample (dt_s == 0): Inf * 0 = NaN
  // must NOT compare <= threshold; must fail closed and trigger replan to rest.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  constexpr double kHugeVel = 1.5e308;
  (void)runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.0, 2.0, 0.0),
      .vx_mps = kHugeVel,
      .pose_valid = true,
      .velocity_frame = SpeedsFrame::kField,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  // Second tick at same pose and same sample timestamp (dt_s = 0.0):
  // (kHugeVel + kHugeVel) / 2.0 overflows to +Inf, (+Inf) * 0.0 = NaN.
  const RunnerOutput overflow_x = runner->Step(RunnerInput{
      .now = TickTime(1),
      .pose = MakePose(1.0, 2.0, 0.0),
      .vx_mps = kHugeVel,
      .pose_valid = true,
      .velocity_frame = SpeedsFrame::kField,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  EXPECT_EQ(overflow_x.phase, RunnerPhase::kRunning);
  EXPECT_TRUE(overflow_x.drive.active);
  EXPECT_NEAR(overflow_x.drive.vx_mps, 0.0, kExactEps);

  // 3. Robot-frame rotation overflow (s * vx + c * vy -> +Inf) with dt_s == 0.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.0, 2.0, kQuarterPiRad),
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  const RunnerOutput pre_rot_ovf = runner->Step(RunnerInput{
      .now = TickTime(1),
      .pose = MakePose(1.0, 2.0, kQuarterPiRad),
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  ASSERT_GT(std::hypot(pre_rot_ovf.drive.vx_mps, pre_rot_ovf.drive.vy_mps),
            0.0);

  const RunnerOutput rot_ovf = runner->Step(RunnerInput{
      .now = TickTime(2),
      .pose = MakePose(1.0, 2.0, kQuarterPiRad),
      .vx_mps = kHugeVel,
      .vy_mps = kHugeVel,
      .pose_valid = true,
      .velocity_frame = SpeedsFrame::kRobot,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  EXPECT_TRUE(rot_ovf.drive.active);
  EXPECT_NEAR(rot_ovf.drive.vx_mps, 0.0, kExactEps);
  EXPECT_NEAR(rot_ovf.drive.vy_mps, 0.0, kExactEps);

  // 4. Overflowing omega with dt_s == 0 triggers angular fail-closed replan.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.0, 2.0, 0.0),
      .omega_radps = kHugeVel,
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  const RunnerOutput omega_ovf = runner->Step(RunnerInput{
      .now = TickTime(1),
      .pose = MakePose(1.0, 2.0, 0.0),
      .omega_radps = kHugeVel,
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  EXPECT_TRUE(omega_ovf.drive.active);
  EXPECT_NEAR(omega_ovf.drive.vx_mps, 0.0, kExactEps);
  EXPECT_NEAR(omega_ovf.drive.omega_radps, 0.0, kExactEps);
}

// ---------------------------------------------------------------------------
// 2*period stall path-time cap with uncapped follower dt (REQ-DEV-15)
// ---------------------------------------------------------------------------

// REQ-DEV-15: On a stalled tick longer than follower.max_step_s, both drive_to
// and follow cap path-time advance to max_step_s while passing uncapped dt_s to
// HolonomicFollower so integral and derivative reset (FF + P only).
TEST(RoutineRunnerDriveTest,
     StallCapsPathTimeWhilePassingUncappedDtToFollower) {
  constexpr double kMaxStepS = 0.04;                // 2 * 20 ms period.
  constexpr std::int64_t kStallNs = 500'000'000LL;  // 500 ms stall.

  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.follower.translation.kp = 1.5;
  cfg.follower.translation.ki = 4.0;
  cfg.follower.translation.kd = 0.2;
  cfg.follower.translation.integral_limit = 2.0;
  cfg.follower.heading.kp = 2.0;
  cfg.follower.max_linear_mps = 10.0;
  cfg.follower.max_step_s = kMaxStepS;

  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(5.0, 2.0, 0.0);
  assets.trajectories["line"] = MakeLinearTrajectory();

  const std::vector<RoutineSpec> specs = {
      {"drive", {"drive_to goal"}},
      {"follow", {"follow line"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  // 1. Verify StepDriveTo: run 5 normal ticks holding pose fixed at start so
  // significant I and D terms accumulate, then inject a 500 ms stall.
  {
    const SE2<double> start_pose = MakePose(1.0, 2.0, 0.0);
    Trajectory expected_traj;
    expected_traj.reserve(frc::trajectory::kStraightLineSamples);
    ASSERT_TRUE(MakeStraightLine(start_pose, assets.poses["goal"],
                                 cfg.straight_line, expected_traj));

    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    for (int t = 0; t < 5; ++t) {
      const RunnerOutput out = runner->Step(RunnerInput{
          .now = TickTime(t),
          .pose = start_pose,
          .pose_valid = true,
      });
      ASSERT_EQ(out.phase, RunnerPhase::kRunning);
      ASSERT_TRUE(out.drive.active);
    }
    // After ticks 0..4, elapsed_ns == 4 * 20 ms = 80 ms.
    // Stall tick at TickTime(4) + 500 ms:
    // - Capped path time: 0.08 + 0.04 = 0.12 s (NOT 0.58 s!).
    // - Uncapped follower dt: 0.50 s > 0.04 s -> stall reset (FF + P only!).
    const RunnerOutput stalled = runner->Step(RunnerInput{
        .now = talos::Time::from_nanos(TickTime(4).nanos() + kStallNs),
        .pose = start_pose,
        .pose_valid = true,
    });
    ASSERT_EQ(stalled.phase, RunnerPhase::kRunning);
    ASSERT_TRUE(stalled.drive.active);

    HolonomicFollower fresh_follower(cfg.follower);
    const FollowerOutput expected_capped_stall =
        fresh_follower.step(expected_traj, /*t_s=*/0.12, start_pose,
                            /*dt_s=*/0.50, SpeedsFrame::kRobot);
    const FollowerOutput uncapped_time =
        fresh_follower.step(expected_traj, /*t_s=*/0.58, start_pose,
                            /*dt_s=*/0.50, SpeedsFrame::kRobot);

    // Exact match to capped path time + reset I/D (FF + P only).
    EXPECT_NEAR(stalled.drive.vx_mps, expected_capped_stall.speeds.vx_mps,
                kExactEps);
    EXPECT_NEAR(stalled.drive.vy_mps, expected_capped_stall.speeds.vy_mps,
                kExactEps);
    // Distinct from uncapped path time (proves cap was applied).
    EXPECT_LT(stalled.drive.vx_mps, uncapped_time.speeds.vx_mps - 0.5);

    // Also prove I/D actually reset (a follower fed capped dt=0.04 would keep
    // its accumulated integral and command higher vx).
    HolonomicFollower no_stall_follower(cfg.follower);
    for (int t = 0; t < 5; ++t) {
      (void)no_stall_follower.step(expected_traj, t * kTickDtS, start_pose,
                                   t == 0 ? 0.0 : kTickDtS,
                                   SpeedsFrame::kRobot);
    }
    const FollowerOutput if_dt_were_capped =
        no_stall_follower.step(expected_traj, /*t_s=*/0.12, start_pose,
                               /*dt_s=*/kMaxStepS, SpeedsFrame::kRobot);
    EXPECT_GT(std::abs(stalled.drive.vx_mps - if_dt_were_capped.speeds.vx_mps),
              0.01);
  }

  // 2. Verify StepFollow with the exact same stall test.
  {
    const SE2<double> start_pose = MakePose(1.0, 1.5, 0.0);
    const Trajectory& traj = assets.trajectories["line"];

    runner->Start(1, TickTime(0), /*alliance_red=*/false);
    for (int t = 0; t < 5; ++t) {
      const RunnerOutput out = runner->Step(RunnerInput{
          .now = TickTime(t),
          .pose = start_pose,
          .pose_valid = true,
      });
      ASSERT_EQ(out.phase, RunnerPhase::kRunning);
      ASSERT_TRUE(out.drive.active);
    }
    const RunnerOutput stalled = runner->Step(RunnerInput{
        .now = talos::Time::from_nanos(TickTime(4).nanos() + kStallNs),
        .pose = start_pose,
        .pose_valid = true,
    });
    ASSERT_EQ(stalled.phase, RunnerPhase::kRunning);
    ASSERT_TRUE(stalled.drive.active);

    HolonomicFollower fresh_follower(cfg.follower);
    const FollowerOutput expected_capped_stall = fresh_follower.step(
        traj, /*t_s=*/0.12, start_pose, /*dt_s=*/0.50, SpeedsFrame::kRobot);
    const FollowerOutput uncapped_time = fresh_follower.step(
        traj, /*t_s=*/0.58, start_pose, /*dt_s=*/0.50, SpeedsFrame::kRobot);

    EXPECT_NEAR(stalled.drive.vx_mps, expected_capped_stall.speeds.vx_mps,
                kExactEps);
    EXPECT_LT(stalled.drive.vx_mps, uncapped_time.speeds.vx_mps - 0.5);
  }
}

// ---------------------------------------------------------------------------
// ResumeAt(routine_index, step_index, now, alliance_red)
// ---------------------------------------------------------------------------

TEST(RoutineRunnerDriveTest, ResumeAtValidEndOobMissingRedAssetsAndCancelPrev) {
  ActionRegistry registry;
  auto step0_uptr = std::make_unique<ObserverAction>(1);
  ObserverAction* step0 = step0_uptr.get();
  registry.Register("step0", "Step 0", std::move(step0_uptr));

  auto step1_uptr = std::make_unique<ObserverAction>(2);
  ObserverAction* step1 = step1_uptr.get();
  registry.Register("step1", "Step 1", std::move(step1_uptr));

  auto step3_uptr = std::make_unique<ObserverAction>(2);
  ObserverAction* step3 = step3_uptr.get();
  registry.Register("step3", "Step 3", std::move(step3_uptr));

  auto bg_uptr = std::make_unique<ObserverAction>(0);
  ObserverAction* bg = bg_uptr.get();
  registry.Register("bg", "Background", std::move(bg_uptr));

  const FieldMirror mirror(FieldConfig{kFieldLengthM, kFieldWidthM});

  RoutineAssets mirrored_assets;
  mirrored_assets.actions = &registry;
  mirrored_assets.field_mirror = mirror;
  mirrored_assets.alliance_flip = AllianceFlip::kRotate;
  mirrored_assets.poses["goal"] = MakePose(2.5, 2.0, 0.0);

  RoutineAssets unmirrored_assets;
  unmirrored_assets.actions = &registry;
  unmirrored_assets.poses["goal"] = MakePose(2.5, 2.0, 0.0);

  auto r_mirrored = RoutineRunner::Compile(
      {"mirrored",
       {"start bg", "do step0", "do step1", "drive_to goal", "do step3"}},
      mirrored_assets);
  auto r_unmirrored_motion = RoutineRunner::Compile(
      {"unmirrored_motion", {"do step0", "drive_to goal"}}, unmirrored_assets);
  auto r_action_only = RoutineRunner::Compile(
      {"action_only", {"do step0", "do step3"}}, unmirrored_assets);
  ASSERT_TRUE(r_mirrored.has_value());
  ASSERT_TRUE(r_unmirrored_motion.has_value());
  ASSERT_TRUE(r_action_only.has_value());

  RoutineRunner runner({*r_mirrored, *r_unmirrored_motion, *r_action_only},
                       &registry, MakeBaseMotionConfig());

  // 1. ResumeAt mid-routine skips earlier steps (0, 1, 2) and runs 3 & 4.
  runner.ResumeAt(0, /*step_index=*/3, TickTime(0), /*alliance_red=*/false);
  EXPECT_EQ(runner.phase(), RunnerPhase::kRunning);
  EXPECT_EQ(runner.step_index(), 3u);

  KinematicPlant plant{.pose = MakePose(1.5, 2.0, 0.0)};
  const RunnerOutput out = RunToFinish(runner, plant, /*start_tick=*/0);
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(bg->starts, 0);
  EXPECT_EQ(step0->starts, 0);
  EXPECT_EQ(step1->starts, 0);
  EXPECT_EQ(step3->starts, 1);
  EXPECT_NEAR(plant.pose.translation().x(), 2.5, kPosTolM);

  // 2. ResumeAt step_index == step_count() finishes cleanly on next Step().
  runner.ResumeAt(0, /*step_index=*/5, TickTime(0), /*alliance_red=*/false);
  EXPECT_EQ(runner.phase(), RunnerPhase::kRunning);
  EXPECT_EQ(runner.step_index(), 5u);
  const RunnerOutput end_out = runner.Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(end_out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(end_out.step_index, 5u);
  EXPECT_FALSE(end_out.drive.active);

  // 3. ResumeAt step_index > step_count() fails closed to kAborted and cancels
  // any running routine's foreground and background actions.
  runner.Start(0, TickTime(0), /*alliance_red=*/false);
  (void)runner.Step(
      RunnerInput{.now = TickTime(0)});  // starts bg + step0 -> step1
  ASSERT_EQ(runner.phase(), RunnerPhase::kRunning);
  ASSERT_EQ(runner.active_background_actions(), 1u);
  ASSERT_EQ(step1->starts, 1);

  runner.ResumeAt(0, /*step_index=*/6, TickTime(1), /*alliance_red=*/false);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);
  EXPECT_EQ(runner.active_background_actions(), 0u);
  EXPECT_EQ(bg->cancels, 1);
  EXPECT_EQ(step1->cancels, 1);

  // 4. Out-of-range routine_index fails closed to kAborted.
  runner.ResumeAt(99, 0, TickTime(2), /*alliance_red=*/false);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);

  // 5. Missing red assets on motion routine fails closed even at step_count().
  runner.ResumeAt(1, 0, TickTime(3), /*alliance_red=*/true);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);
  runner.ResumeAt(1, 2, TickTime(4), /*alliance_red=*/true);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);

  // 6. Action-only routine without FieldMirror succeeds on red alliance and
  // latches alliance_red == true.
  runner.ResumeAt(2, /*step_index=*/1, TickTime(5), /*alliance_red=*/true);
  EXPECT_EQ(runner.phase(), RunnerPhase::kRunning);
  (void)runner.Step(RunnerInput{.now = TickTime(5)});
  EXPECT_TRUE(step3->saw_red);
}

// ---------------------------------------------------------------------------
// Phase tagging & compound sibling motion_paused
// ---------------------------------------------------------------------------

TEST(RoutineRunnerDriveTest, PhaseTagStaticLookupAndDynamicOverride) {
  ActionRegistry registry;
  auto score_uptr = std::make_unique<ObserverAction>(4);
  ObserverAction* score = score_uptr.get();
  const ActionId score_id =
      registry.Register("score_act", "Score", std::move(score_uptr));
  registry.SetPhaseTag(score_id, kPhaseScore);

  auto untagged_uptr = std::make_unique<ObserverAction>(2);
  registry.Register("untagged", "No tag", std::move(untagged_uptr));

  auto other_uptr = std::make_unique<ObserverAction>(2);
  const ActionId other_id =
      registry.Register("other_act", "Other", std::move(other_uptr));
  registry.SetPhaseTag(other_id, kPhaseOther);

  auto bg_uptr = std::make_unique<ObserverAction>(0);
  ObserverAction* bg = bg_uptr.get();
  bg->override_phase_tag = kPhaseOther;
  const ActionId bg_id =
      registry.Register("bg_act", "Background", std::move(bg_uptr));
  registry.SetPhaseTag(bg_id, kPhaseOther);

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["leg"] = MakeSimpleSpatialPath();
  assets.poses["goal"] = MakePose(3.0, 2.0, 0.0);

  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.motion_phase_tag = kPhaseDrive;

  const std::vector<RoutineSpec> specs = {
      {"tagged",
       {
           "start bg_act",                           // 0: start -> nullopt
           "wait 0.04",                              // 1: wait -> nullopt
           "do score_act",                           // 2: kPhaseScore
           "parallel do untagged & do other_act",    // 3: first kDo -> nullopt
           "parallel do score_act & drive_to goal",  // 4: motion -> kPhaseDrive
           "mpcc leg",                               // 5: motion -> kPhaseDrive
       }},
  };
  auto runner = RoutineRunner::Create(specs, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  // Static StepPhaseTag lookup checks.
  EXPECT_EQ(runner->StepPhaseTag(0, 0), std::nullopt);
  EXPECT_EQ(runner->StepPhaseTag(0, 1), std::nullopt);
  EXPECT_EQ(runner->StepPhaseTag(0, 2),
            std::optional<std::uint8_t>{kPhaseScore});
  EXPECT_EQ(runner->StepPhaseTag(0, 3), std::nullopt);
  EXPECT_EQ(runner->StepPhaseTag(0, 4),
            std::optional<std::uint8_t>{kPhaseDrive});
  EXPECT_EQ(runner->StepPhaseTag(0, 5),
            std::optional<std::uint8_t>{kPhaseDrive});
  EXPECT_EQ(runner->StepPhaseTag(0, 6), std::nullopt);
  EXPECT_EQ(runner->StepPhaseTag(1, 0), std::nullopt);

  // Idle output carries no phase tag.
  EXPECT_EQ(runner->Step(RunnerInput{.now = TickTime(0)}).phase_tag,
            std::nullopt);

  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  // Step 0 (`start bg_act`) finishes immediately; step 1 (`wait 0.04`) runs.
  // Background action's phase_tag_out must be nullptr so it cannot override.
  const RunnerOutput wait_out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(wait_out.step_index, 1u);
  EXPECT_EQ(wait_out.phase_tag, std::nullopt);
  EXPECT_FALSE(bg->saw_phase_tag_ptr);

  (void)runner->Step(RunnerInput{.now = TickTime(1)});
  // Tick 2: wait finishes, enters step 2 (`do score_act`).
  // First tick: no dynamic override -> default kPhaseScore.
  const RunnerOutput s2_t0 = runner->Step(RunnerInput{.now = TickTime(2)});
  EXPECT_EQ(s2_t0.step_index, 2u);
  EXPECT_EQ(s2_t0.phase_tag, std::optional<std::uint8_t>{kPhaseScore});
  EXPECT_TRUE(score->saw_phase_tag_ptr);

  // Second tick: action dynamically overrides kPhaseScore -> kPhasePrepare.
  score->override_phase_tag = kPhasePrepare;
  const RunnerOutput s2_t1 = runner->Step(RunnerInput{.now = TickTime(3)});
  EXPECT_EQ(s2_t1.step_index, 2u);
  EXPECT_EQ(s2_t1.phase_tag, std::optional<std::uint8_t>{kPhasePrepare});

  // Third tick: override cleared -> reverts cleanly to default kPhaseScore.
  score->override_phase_tag = std::nullopt;
  const RunnerOutput s2_t2 = runner->Step(RunnerInput{.now = TickTime(4)});
  EXPECT_EQ(s2_t2.step_index, 2u);
  EXPECT_EQ(s2_t2.phase_tag, std::optional<std::uint8_t>{kPhaseScore});

  // Step 4 (`parallel do score_act & drive_to goal`): default is kPhaseDrive,
  // and sibling foreground kDo can dynamically override it too.
  runner->ResumeAt(0, /*step_index=*/4, TickTime(10), /*alliance_red=*/false);
  const RunnerOutput par_default = runner->Step(RunnerInput{
      .now = TickTime(10),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(par_default.phase_tag, std::optional<std::uint8_t>{kPhaseDrive});

  score->override_phase_tag = kPhasePrepare;
  const RunnerOutput par_override = runner->Step(RunnerInput{
      .now = TickTime(11),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(par_override.phase_tag, std::optional<std::uint8_t>{kPhasePrepare});
}

TEST(RoutineRunnerDriveTest,
     CompoundSiblingMotionPausedTracksExactMotionState) {
  ActionRegistry registry;
  auto obs_uptr = std::make_unique<ObserverAction>(0);
  ObserverAction* obs = obs_uptr.get();
  registry.Register("obs", "Observer", std::move(obs_uptr));

  auto other_uptr = std::make_unique<ObserverAction>(0);
  registry.Register("other", "Other", std::move(other_uptr));

  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["goal"] = MakePose(3.0, 2.0, 0.0);

  const std::vector<RoutineSpec> specs = {
      // Action listed BEFORE motion branch to verify motion runs first!
      {"action_first", {"parallel do obs & drive_to goal"}},
      // Non-motion compound step: motion_paused must always be false.
      {"no_motion", {"parallel do obs & do other"}},
      // Standalone action: motion_paused must always be false.
      {"standalone", {"do obs"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeBaseMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. Compound step with action BEFORE motion:
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  // Tick 0: valid plannable pose -> drive.active = true -> motion_paused =
  // false.
  RunnerOutput out = runner->Step(PoseInput(0, MakePose(1.0, 2.0, 0.0)));
  EXPECT_TRUE(out.drive.active);
  EXPECT_FALSE(obs->last_motion_paused);

  // Tick 1: invalid pose -> drive.active = false -> motion_paused = true on
  // the exact same tick even though `do obs` is branch 0.
  out = runner->Step(PoseInput(1, MakePose(1.0, 2.0, 0.0), false));
  EXPECT_FALSE(out.drive.active);
  EXPECT_TRUE(obs->last_motion_paused);

  // Tick 2: pose_valid = true, but pose is unplannable (MakeStraightLine fails)
  // -> drive.active = false -> motion_paused = true (proves exact !drive.active
  // check rather than just !in.pose_valid!).
  out = runner->Step(PoseInput(2, MakePose(1.5e308, 1.5e308, 0.0)));
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_FALSE(out.drive.active);
  EXPECT_TRUE(obs->last_motion_paused);

  // Tick 3: valid plannable pose recovers -> drive.active = true ->
  // motion_paused = false.
  out = runner->Step(PoseInput(3, MakePose(1.0, 2.0, 0.0)));
  EXPECT_TRUE(out.drive.active);
  EXPECT_FALSE(obs->last_motion_paused);

  // Tick 4: robot arrives directly at goal (`drive_to` finishes on this tick
  // after replan via ResetMotionContinuity): motion succeeded, NOT paused.
  runner->ResetMotionContinuity();
  out = runner->Step(PoseInput(4, MakePose(3.0, 2.0, 0.0)));
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);  // `obs` is still running
  EXPECT_FALSE(out.drive.active);               // motion branch finished
  EXPECT_FALSE(obs->last_motion_paused);        // pose_valid is true

  // Tick 5: motion already finished; valid pose -> motion_paused = false.
  (void)runner->Step(PoseInput(5, MakePose(3.0, 2.0, 0.0)));
  EXPECT_FALSE(obs->last_motion_paused);

  // Tick 6: motion already finished; invalid pose -> fallback !in.pose_valid =
  // true!
  (void)runner->Step(PoseInput(6, MakePose(3.0, 2.0, 0.0), false));
  EXPECT_TRUE(obs->last_motion_paused);

  // 2. Non-motion compound step and standalone action never set motion_paused.
  runner->Start(1, TickTime(10), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{.now = TickTime(10), .pose_valid = false});
  EXPECT_FALSE(obs->last_motion_paused);

  runner->Start(2, TickTime(11), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{.now = TickTime(11), .pose_valid = false});
  EXPECT_FALSE(obs->last_motion_paused);
}

// ---------------------------------------------------------------------------
// Zero-allocation RT safety across all new RoutineRunner paths (REQ-RT-06)
// ---------------------------------------------------------------------------

// REQ-RT-06: ResumeAt, ResetMotionContinuity, StepPhaseTag, jump replanning,
// unplannable-pose recovery, stall path-time cap, dynamic phase tags, and
// compound motion_paused allocate nothing on the RT loop thread.
TEST(RoutineRunnerDriveTest, NewDrivePathsAllocateNothing) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  ActionRegistry registry;
  auto obs_uptr = std::make_unique<FixedObserverAction>();
  FixedObserverAction* obs = obs_uptr.get();
  const ActionId obs_id =
      registry.Register("obs", "Fixed observer", std::move(obs_uptr));
  registry.SetPhaseTag(obs_id, kPhaseScore);

  RoutineAssets assets;
  assets.actions = &registry;
  assets.field_mirror = FieldMirror(FieldConfig{kFieldLengthM, kFieldWidthM});
  assets.poses["goal"] = MakePose(3.5, 2.0, 0.0);
  assets.trajectories["line"] = MakeLinearTrajectory();

  RoutineMotionConfig cfg = MakeBaseMotionConfig();
  cfg.follower.translation.ki = 1.0;
  cfg.follower.translation.integral_limit = 1.0;
  cfg.follower.max_step_s = 0.04;
  cfg.drive_to_replan_step_m = 0.25;
  cfg.drive_to_replan_step_rad = 0.25;
  cfg.motion_phase_tag = kPhaseDrive;

  const std::vector<RoutineSpec> specs = {
      {"rt_drive",
       {"wait 0.04", "parallel do obs & drive_to goal", "follow line"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  AllocationProbe probe;
  probe.start();

  // Exercise ResumeAt, StepPhaseTag, unplannable pose, jump replan,
  // ResetMotionContinuity, stall cap, dynamic phase tag, and completion.
  runner->ResumeAt(0, /*step_index=*/1, TickTime(0), /*alliance_red=*/false);
  const auto tag = runner->StepPhaseTag(0, 1);

  obs->override_phase_tag = kPhasePrepare;
  (void)runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.5e308, 1.5e308, 0.0),
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs,
  });
  obs->override_phase_tag = std::nullopt;

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  for (int t = 1; t < 10; ++t) {
    (void)StepPlant(*runner, plant, t,
                    kSampleBaseNs + static_cast<std::uint64_t>(t * kTickDtNs));
  }

  // Trigger jump replan.
  plant.pose = MakePose(plant.pose.translation().x() + 0.60, 2.0, 0.0);
  (void)runner->Step(RunnerInput{
      .now = TickTime(10),
      .pose = plant.pose,
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs + 10ULL * kTickDtNs,
  });

  // Trigger stall path-time cap.
  (void)runner->Step(RunnerInput{
      .now = talos::Time::from_nanos(TickTime(10).nanos() + 250'000'000LL),
      .pose = plant.pose,
      .pose_valid = true,
      .pose_sample_time_ns = kSampleBaseNs + 10ULL * kTickDtNs + 250'000'000ULL,
  });

  // Trigger ResetMotionContinuity + outage + recovery.
  runner->ResetMotionContinuity();
  (void)runner->Step(RunnerInput{
      .now = talos::Time::from_nanos(TickTime(10).nanos() + 270'000'000LL),
      .pose = plant.pose,
      .pose_valid = false,
  });
  obs->should_finish = true;
  (void)runner->Step(RunnerInput{
      .now = talos::Time::from_nanos(TickTime(10).nanos() + 290'000'000LL),
      .pose = MakePose(3.5, 2.0, 0.0),
      .pose_valid = true,
  });

  // ResumeAt end + Cancel + Reset.
  runner->ResumeAt(0, /*step_index=*/3, TickTime(50), /*alliance_red=*/false);
  const RunnerOutput fin = runner->Step(RunnerInput{.now = TickTime(50)});
  runner->Cancel(TickTime(51));
  runner->Reset();

  const std::uint64_t allocs = probe.stop();
  EXPECT_EQ(allocs, 0u) << probe.sites();
  EXPECT_EQ(tag, std::optional<std::uint8_t>{kPhaseDrive});
  EXPECT_EQ(fin.phase, RunnerPhase::kFinished);
  EXPECT_GT(obs->steps, 0);
}

// REQ-CONTRACT-29: DriveController::BuildRoutineMotionConfig decouples MPCC
// prediction dt_s (0.05 s -> >= 1.0 s lookahead horizon) from a fast 50 Hz
// (20 ms) control loop period while still bounding max_step_s to 2 * period
// and matching the shared pure BuildMpccConfig helper field-for-field.
TEST(RoutineRunnerDriveTest, MpccPredictionStepDecoupledFromControlPeriod) {
  DriveConfig drive_cfg{};
  drive_cfg.max_linear_mps = 3.4;
  drive_cfg.max_linear_accel_mps2 = 5.2;
  drive_cfg.max_angular_radps = 4.1;
  drive_cfg.max_angular_accel_radps2 = 8.5;
  drive_cfg.position_tolerance_m = 0.07;
  drive_cfg.yaw_tolerance_rad = 0.03;
  drive_cfg.period = std::chrono::milliseconds{20};
  drive_cfg.command_timeout = std::chrono::milliseconds{100};
  drive_cfg.delay_compensation_s = 0.02;
  drive_cfg.velocity_lag_compensation_s = 0.05;
  const DriveController controller(drive_cfg);
  const RoutineMotionConfig motion_cfg = controller.BuildRoutineMotionConfig();
  const frc::trajectory::MpccConfig direct_cfg =
      frc::trajectory::BuildMpccConfig(frc::trajectory::MpccDriveParams{
          .max_linear_mps = drive_cfg.max_linear_mps,
          .max_linear_accel_mps2 = drive_cfg.max_linear_accel_mps2,
          .max_angular_radps = drive_cfg.max_angular_radps,
          .max_angular_accel_radps2 = drive_cfg.max_angular_accel_radps2,
          .position_tolerance_m = drive_cfg.position_tolerance_m,
          .yaw_tolerance_rad = drive_cfg.yaw_tolerance_rad,
          .control_period_s = 0.02,
          .delay_compensation_s = drive_cfg.delay_compensation_s,
          .velocity_lag_compensation_s = drive_cfg.velocity_lag_compensation_s,
      });
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.dt_s, 0.05);
  EXPECT_GE(frc::trajectory::kMpccHorizon * motion_cfg.mpcc.dt_s, 1.0);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.max_step_s, 0.04);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.max_linear_mps, direct_cfg.max_linear_mps);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.max_linear_accel_mps2,
                   direct_cfg.max_linear_accel_mps2);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.max_angular_radps,
                   direct_cfg.max_angular_radps);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.max_angular_accel_radps2,
                   direct_cfg.max_angular_accel_radps2);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.position_tolerance_m,
                   direct_cfg.position_tolerance_m);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.yaw_tolerance_rad,
                   direct_cfg.yaw_tolerance_rad);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.delay_compensation_s,
                   direct_cfg.delay_compensation_s);
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.velocity_lag_compensation_s,
                   direct_cfg.velocity_lag_compensation_s);

  // Paths can take a limit of their own; drive_to lines keep the general one.
  constexpr double kPathAccelMps2 = 6.5;
  drive_cfg.path_max_linear_accel_mps2 = kPathAccelMps2;
  const RoutineMotionConfig path_cfg =
      DriveController(drive_cfg).BuildRoutineMotionConfig();
  EXPECT_DOUBLE_EQ(path_cfg.mpcc.max_linear_accel_mps2, kPathAccelMps2);
  EXPECT_DOUBLE_EQ(path_cfg.straight_line.max_linear_accel_mps2,
                   drive_cfg.max_linear_accel_mps2);
}

}  // namespace
}  // namespace frc::autonomous
