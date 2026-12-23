#include "frc/autonomous/routine_runner.h"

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
#include <string_view>
#include <utility>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/autonomous_test_support.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::EventMarker;
using frc::trajectory::FollowerConfig;
using frc::trajectory::Interpolation;
using frc::trajectory::MpccConfig;
using frc::trajectory::SpatialEventMarker;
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

// Stateful test action counting starts, steps, cancels, and recording context.
class RecordingAction final : public AutoAction {
 public:
  explicit RecordingAction(int ticks_to_finish,
                           ActionStatus terminal = ActionStatus::kSucceeded)
      : ticks_to_finish_(ticks_to_finish), terminal_(terminal) {}

  void Start(const ActionContext& ctx) override {
    ++starts;
    run_steps = 0;
    saw_red = ctx.alliance_red;
    last_start_time = ctx.now;
  }

  ActionStatus Step(const ActionContext& ctx) override {
    ++total_steps;
    ++run_steps;
    last_elapsed_s = ctx.elapsed_s();
    last_dt_s = ctx.dt_s();
    if (ticks_to_finish_ > 0 && run_steps >= ticks_to_finish_) {
      return terminal_;
    }
    return ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& ctx) override {
    ++cancels;
    last_cancel_elapsed_s = ctx.elapsed_s();
  }

  int starts = 0;
  int total_steps = 0;
  int run_steps = 0;
  int cancels = 0;
  bool saw_red = false;
  talos::Time last_start_time{};
  double last_elapsed_s = 0.0;
  double last_dt_s = 0.0;
  double last_cancel_elapsed_s = 0.0;

 private:
  // <= 0 means run forever until cancelled or timed out.
  int ticks_to_finish_;
  ActionStatus terminal_;
};

// Builds a 2-split timed trajectory with zero velocity at each split boundary:
// split 0: t in [0, 0.5], x: 1.0 -> 2.0; split 1: t in [0.5, 1.0], x: 2.0
// -> 3.0.
Trajectory MakeTwoSplitTrajectory(std::vector<EventMarker> events = {}) {
  constexpr double kPeakVxMps = 2.0;
  std::vector<TrajectorySample> samples = {
      {.t_s = 0.0, .x_m = 1.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 0.0},
      {.t_s = 0.25,
       .x_m = 1.5,
       .y_m = 1.5,
       .heading_rad = 0.0,
       .vx_mps = kPeakVxMps},
      {.t_s = 0.5, .x_m = 2.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 0.0},
      {.t_s = 0.75,
       .x_m = 2.5,
       .y_m = 1.5,
       .heading_rad = 0.0,
       .vx_mps = kPeakVxMps},
      {.t_s = 1.0, .x_m = 3.0, .y_m = 1.5, .heading_rad = 0.0, .vx_mps = 0.0},
  };
  return Trajectory(std::move(samples), Interpolation::kHermite,
                    std::move(events), {0, 2});
}

// ---------------------------------------------------------------------------
// Compile-time & startup fail-closed validation
// ---------------------------------------------------------------------------

TEST(RoutineRunnerCompileTest, RejectsMissingAssetsActionsSplitsAndDualMotion) {
  ActionRegistry registry;
  registry.RegisterInstant("intake_on", "Start intake", [] {}, "intake");
  registry.RegisterInstant("score", "Score piece", [] {}, "shooter");

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["leg_a"] = MakeSimpleSpatialPath();
  assets.trajectories["choreo_a"] = MakeTwoSplitTrajectory();
  assets.poses["home"] = MakePose(1.0, 1.0, 0.0);
  assets.field_mirror = FieldMirror(FieldConfig{kFieldLengthM, kFieldWidthM});

  std::string err;

  // Null ActionRegistry rejected.
  {
    RoutineAssets no_actions = assets;
    no_actions.actions = nullptr;
    EXPECT_FALSE(RoutineRunner::Compile({"r", {"wait 0.1"}}, no_actions, &err)
                     .has_value());
    EXPECT_FALSE(err.empty());
  }

  // Invalid FieldMirror dimensions rejected.
  {
    RoutineAssets bad_mirror = assets;
    bad_mirror.field_mirror = FieldMirror(FieldConfig{-1.0, kFieldWidthM});
    EXPECT_FALSE(RoutineRunner::Compile({"r", {"wait 0.1"}}, bad_mirror, &err)
                     .has_value());
    EXPECT_NE(err.find("FieldMirror"), std::string::npos);
  }

  // Syntax error names step index.
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"wait 0.1", "bogus_cmd foo"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("step 1"), std::string::npos);

  // Unknown spatial path.
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"mpcc unknown_path"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("step 0"), std::string::npos);
  EXPECT_NE(err.find("unknown_path"), std::string::npos);

  // Empty spatial path.
  {
    RoutineAssets empty_path_assets = assets;
    empty_path_assets.paths["empty_p"] = SpatialPath{};
    EXPECT_FALSE(
        RoutineRunner::Compile({"r", {"mpcc empty_p"}}, empty_path_assets, &err)
            .has_value());
    EXPECT_NE(err.find("empty_p"), std::string::npos);
  }

  // Unknown trajectory & out-of-range split index.
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"follow missing_traj"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("missing_traj"), std::string::npos);

  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"follow choreo_a split 2"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("step 0"), std::string::npos);
  EXPECT_NE(err.find("split index 2"), std::string::npos);

  // Unknown pose & non-finite pose.
  EXPECT_FALSE(RoutineRunner::Compile({"r", {"drive_to no_pose"}}, assets, &err)
                   .has_value());
  EXPECT_NE(err.find("no_pose"), std::string::npos);

  {
    RoutineAssets nan_pose_assets = assets;
    nan_pose_assets.poses["bad_pose"] =
        MakePose(std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0);
    EXPECT_FALSE(RoutineRunner::Compile({"r", {"drive_to bad_pose"}},
                                        nan_pose_assets, &err)
                     .has_value());
    EXPECT_NE(err.find("bad_pose"), std::string::npos);
  }

  // Unknown action in do / start / stop.
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"wait 0.1", "do ghost_act"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("step 1"), std::string::npos);
  EXPECT_NE(err.find("ghost_act"), std::string::npos);

  EXPECT_FALSE(RoutineRunner::Compile({"r", {"start ghost_act"}}, assets, &err)
                   .has_value());
  EXPECT_NE(err.find("ghost_act"), std::string::npos);

  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"stop ghost_target"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("ghost_target"), std::string::npos);

  // Unknown action inside SpatialEventMarker (bare, start, do, stop).
  for (const char* bad_marker_action :
       {"missing_mk", "start missing_mk", "do missing_mk timeout 1.0",
        "stop missing_mk"}) {
    RoutineAssets mk_assets = assets;
    mk_assets.paths["bad_mk_path"] = MakeSimpleSpatialPath({SpatialEventMarker{
        .name = "ev1", .s_m = 0.5, .action = bad_marker_action}});
    EXPECT_FALSE(
        RoutineRunner::Compile({"r", {"mpcc bad_mk_path"}}, mk_assets, &err)
            .has_value())
        << "expected compile failure for marker action: " << bad_marker_action;
    EXPECT_NE(err.find("step 0"), std::string::npos);
    EXPECT_NE(err.find("missing_mk"), std::string::npos);
  }

  // Dual-motion compound steps refused fail-closed.
  EXPECT_FALSE(RoutineRunner::Compile(
                   {"r", {"parallel mpcc leg_a & drive_to home"}}, assets, &err)
                   .has_value());
  EXPECT_NE(err.find("step 0"), std::string::npos);
  EXPECT_NE(err.find("motion"), std::string::npos);

  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"deadline follow choreo_a & mpcc leg_a"}},
                             assets, &err)
          .has_value());
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"race drive_to home & follow choreo_a"}},
                             assets, &err)
          .has_value());

  // Duplicate action in the same compound step refused.
  EXPECT_FALSE(RoutineRunner::Compile({"r", {"parallel do score & do score"}},
                                      assets, &err)
                   .has_value());
  EXPECT_NE(err.find("score"), std::string::npos);

  // Path marker action colliding with sibling branch in compound step refused.
  {
    RoutineAssets collide_assets = assets;
    collide_assets.paths["mk_leg"] = MakeSimpleSpatialPath(
        {SpatialEventMarker{.name = "m", .s_m = 0.5, .action = "score"}});
    EXPECT_FALSE(
        RoutineRunner::Compile({"r", {"parallel mpcc mk_leg & do score"}},
                               collide_assets, &err)
            .has_value());
    EXPECT_NE(err.find("score"), std::string::npos);
  }
}

TEST(RoutineRunnerCompileTest, ConstructorAndStartFailClosedChecks) {
  ActionRegistry registry;
  registry.RegisterInstant("act_a", "A", [] {});
  registry.RegisterInstant("act_b", "B", [] {});

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["leg_a"] = MakeSimpleSpatialPath();

  auto compiled =
      RoutineRunner::Compile({"r", {"mpcc leg_a", "do act_b"}}, assets);
  ASSERT_TRUE(compiled.has_value());

  // Null actions pointer throws.
  EXPECT_THROW(
      (void)RoutineRunner({*compiled}, nullptr, MakeTestMotionConfig()),
      std::invalid_argument);

  // Invalid StraightLineLimits throws.
  {
    RoutineMotionConfig bad_cfg = MakeTestMotionConfig();
    bad_cfg.straight_line.max_linear_mps = 0.0;
    EXPECT_THROW((void)RoutineRunner({*compiled}, &registry, bad_cfg),
                 std::invalid_argument);
  }

  // Mismatched smaller ActionRegistry (ActionId out of bounds) throws.
  {
    ActionRegistry smaller;
    smaller.RegisterInstant("act_a", "A", [] {});
    EXPECT_THROW(
        (void)RoutineRunner({*compiled}, &smaller, MakeTestMotionConfig()),
        std::invalid_argument);
  }

  // Start with out-of-range index or alliance_red without FieldMirror aborts.
  RoutineRunner runner({*compiled}, &registry, MakeTestMotionConfig());
  runner.Start(/*routine_index=*/5, TickTime(0), /*alliance_red=*/false);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);

  runner.Start(/*routine_index=*/0, TickTime(0), /*alliance_red=*/true);
  EXPECT_EQ(runner.phase(), RunnerPhase::kAborted);
  const RunnerOutput out = runner.Step(RunnerInput{
      .now = TickTime(1),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(out.phase, RunnerPhase::kAborted);
  EXPECT_FALSE(out.drive.active);
}

// ---------------------------------------------------------------------------
// MPCC execution with SpatialEventMarkers and stop_dwell_s
// ---------------------------------------------------------------------------

TEST(RoutineRunnerMotionTest, MpccFiresEventMarkersAndHonorsStopDwells) {
  ActionRegistry registry;
  auto intake_uptr = std::make_unique<RecordingAction>(/*ticks_to_finish=*/0);
  RecordingAction* intake = intake_uptr.get();
  registry.Register("intake_on", "Run intake", std::move(intake_uptr),
                    "intake");

  auto stamp_uptr = std::make_unique<RecordingAction>(/*ticks_to_finish=*/3);
  RecordingAction* stamp = stamp_uptr.get();
  registry.Register("stamp_piece", "Stamp piece", std::move(stamp_uptr),
                    "manipulator", /*default_timeout_s=*/1.0);

  constexpr double kMidDwellS = 0.30;
  constexpr double kEndDwellS = 0.20;
  const std::vector<SpatialWaypoint> wps = {
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
      {.x_m = 2.5,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kMidDwellS},
      {.x_m = 4.0,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kEndDwellS},
  };
  const std::vector<SpatialEventMarker> markers = {
      {.name = "visual_only", .s_m = 0.25, .action = ""},
      {.name = "start_intake", .s_m = 0.60, .action = "intake_on"},
      {.name = "at_stop_stamp",
       .s_m = 1.50,
       .action = "do stamp_piece timeout 0.5"},
      {.name = "stop_intake", .s_m = 2.20, .action = "stop intake_on"},
      {.name = "release_lane", .s_m = 2.50, .action = "stop roller:auto"},
  };
  const SpatialSpeedLimits limits{
      .max_linear_mps = 2.5,
      .max_linear_accel_mps2 = 3.5,
      .max_centripetal_accel_mps2 = 3.5,
  };

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["two_leg"] =
      SpatialPath::FromWaypoints(wps, {}, {}, markers, limits, kSampleStepM);

  std::vector<std::pair<std::string, std::string>> stopped_lanes;
  RoutineMotionConfig cfg = MakeTestMotionConfig();
  cfg.on_stop_subsystem = [&](std::string_view sub, std::string_view src) {
    stopped_lanes.emplace_back(std::string{sub}, std::string{src});
  };

  const std::vector<RoutineSpec> specs = {
      {"mpcc_dwell_test", {"mpcc two_leg"}}};
  std::string err;
  auto runner = RoutineRunner::Create(specs, assets, std::move(cfg), &err);
  ASSERT_TRUE(runner.has_value()) << err;

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  int mid_dwell_ticks = 0;
  int end_dwell_ticks = 0;
  bool intake_active_mid_path = false;
  RunnerOutput out{};
  for (int tick = 0; tick < kMaxSimTicks; ++tick) {
    out = runner->Step(RunnerInput{
        .now = TickTime(tick),
        .pose = plant.pose,
        .vx_mps = plant.vx_robot_mps,
        .vy_mps = plant.vy_robot_mps,
        .omega_radps = plant.omega_radps,
        .pose_valid = true,
    });
    if (out.active_background_actions > 0 && intake->starts == 1 &&
        intake->cancels == 0) {
      intake_active_mid_path = true;
    }
    if (out.phase == RunnerPhase::kRunning && out.drive.active &&
        std::hypot(out.drive.vx_mps, out.drive.vy_mps) < kDwellSpeedEpsMps &&
        std::abs(out.drive.omega_radps) < kDwellSpeedEpsMps) {
      if (std::abs(plant.pose.translation().x() - 2.5) <= 0.10) {
        ++mid_dwell_ticks;
      } else if (std::abs(plant.pose.translation().x() - 4.0) <= 0.12) {
        ++end_dwell_ticks;
      }
    }
    plant.Apply(out.drive, kTickDtS);
    if (out.phase != RunnerPhase::kRunning) {
      break;
    }
  }

  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 4.0, kPosTolM);
  EXPECT_NEAR(plant.pose.translation().y(), 2.0, kPosTolM);
  EXPECT_GE(mid_dwell_ticks, 15);  // 0.30 s / 0.02 s = 15 ticks
  EXPECT_GE(end_dwell_ticks, 10);  // 0.20 s / 0.02 s = 10 ticks
  EXPECT_TRUE(intake_active_mid_path);
  EXPECT_EQ(intake->starts, 1);
  EXPECT_EQ(intake->cancels, 1);
  EXPECT_EQ(stamp->starts, 1);
  EXPECT_EQ(stamp->total_steps, 3);
  EXPECT_EQ(stamp->cancels, 0);
  ASSERT_EQ(stopped_lanes.size(), 1u);
  EXPECT_EQ(stopped_lanes[0].first, "roller");
  EXPECT_EQ(stopped_lanes[0].second, "auto");
  EXPECT_EQ(runner->active_background_actions(), 0u);
}

TEST(RoutineRunnerMotionTest, MpccHonorsStartWaypointDwell) {
  ActionRegistry registry;
  int start_marker_calls = 0;
  registry.RegisterInstant("kickoff", "Start marker",
                           [&] { ++start_marker_calls; });

  constexpr double kStartDwellS = 0.20;
  const std::vector<SpatialWaypoint> wps = {
      {.x_m = 1.0,
       .y_m = 1.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kStartDwellS},
      {.x_m = 2.0, .y_m = 1.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
  };
  const std::vector<SpatialEventMarker> markers = {
      {.name = "at_zero", .s_m = 0.0, .action = "kickoff"},
  };
  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["start_dwell"] =
      SpatialPath::FromWaypoints(wps, {}, {}, markers, {}, kSampleStepM);

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"sd", {"mpcc start_dwell"}}}, assets,
      MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  // First 10 ticks (0.00..0.18 s) must dwell at zero velocity.
  for (int tick = 0; tick < 10; ++tick) {
    const RunnerOutput out = runner->Step(RunnerInput{
        .now = TickTime(tick),
        .pose = MakePose(1.0, 1.0, 0.0),
        .pose_valid = true,
    });
    ASSERT_EQ(out.phase, RunnerPhase::kRunning);
    EXPECT_TRUE(out.drive.active);
    EXPECT_DOUBLE_EQ(out.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.drive.vy_mps, 0.0);
  }
  EXPECT_EQ(start_marker_calls, 1);

  // At t = 0.20 s (tick 10), start dwell ends and robot begins moving +X.
  const RunnerOutput depart = runner->Step(RunnerInput{
      .now = TickTime(10),
      .pose = MakePose(1.0, 1.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(depart.phase, RunnerPhase::kRunning);
  EXPECT_TRUE(depart.drive.active);
  EXPECT_GT(depart.drive.vx_mps, 0.0);
}

// Guards: when MPCC finishes at the final waypoint while an earlier interior
// stop with positive dwell_s was never reached, the interior stop must never
// masquerade as a final-waypoint dwell; only a genuine final-waypoint dwell
// (at s_m >= total_len_m - eps) runs on completion.
// REQ-RT-06
TEST(RoutineRunnerMotionTest, MpccEndDwellIgnoresUnreachedEarlierInteriorStop) {
  ActionRegistry registry;
  constexpr double kInteriorDwellS = 0.50;
  constexpr double kEndDwellS = 0.06;

  const std::vector<SpatialWaypoint> no_end_dwell_wps = {
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
      {.x_m = 1.6,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kInteriorDwellS},
      {.x_m = 2.2, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
  };
  const std::vector<SpatialWaypoint> with_end_dwell_wps = {
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
      {.x_m = 1.6,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kInteriorDwellS},
      {.x_m = 2.2,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = kEndDwellS},
  };

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["no_end"] = SpatialPath::FromWaypoints(no_end_dwell_wps, {}, {},
                                                      {}, {}, kSampleStepM);
  assets.paths["with_end"] = SpatialPath::FromWaypoints(
      with_end_dwell_wps, {}, {}, {}, {}, kSampleStepM);

  const std::vector<RoutineSpec> specs = {
      {"skip_no_end", {"mpcc no_end"}},
      {"skip_with_end", {"mpcc with_end"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. Robot already at terminal pose (2.2, 2.0) with no final dwell: finishes
  // immediately without triggering the unreached 0.50 s interior stop dwell.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  const RunnerOutput immediate = runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(2.2, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(immediate.phase, RunnerPhase::kFinished);
  EXPECT_FALSE(immediate.drive.active);

  // 2. Robot at terminal pose with a 0.06 s final dwell: dwells for 0.06 s
  // (3 ticks), NOT the unreached 0.50 s (25 ticks) interior stop dwell.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  for (int tick = 0; tick < 3; ++tick) {
    const RunnerOutput dwelling = runner->Step(RunnerInput{
        .now = TickTime(tick),
        .pose = MakePose(2.2, 2.0, 0.0),
        .pose_valid = true,
    });
    EXPECT_EQ(dwelling.phase, RunnerPhase::kRunning);
    EXPECT_TRUE(dwelling.drive.active);
  }
  const RunnerOutput finished = runner->Step(RunnerInput{
      .now = TickTime(3),
      .pose = MakePose(2.2, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(finished.phase, RunnerPhase::kFinished);
  EXPECT_FALSE(finished.drive.active);
}

// ---------------------------------------------------------------------------
// Choreo follow (with split + event markers) and straight-line drive_to
// ---------------------------------------------------------------------------

TEST(RoutineRunnerMotionTest, FollowSplitAndTimedEventMarkers) {
  ActionRegistry registry;
  auto arm_uptr = std::make_unique<RecordingAction>(/*ticks_to_finish=*/2);
  RecordingAction* arm = arm_uptr.get();
  registry.Register("arm_raise", "Raise arm", std::move(arm_uptr), "arm");

  RoutineAssets assets;
  assets.actions = &registry;
  assets.trajectories["two_split"] = MakeTwoSplitTrajectory({
      {.name = "unmatched_note", .t_s = 0.20},
      {.name = "arm_raise", .t_s = 0.70},  // t = 0.20 s inside split 1
      {.name = "other_note", .t_s = 0.80},
  });

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"follow_split", {"follow two_split split 1"}}},
      assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(2.0, 1.5, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  int arm_started_tick = -1;
  RunnerOutput out{};
  for (int tick = 0; tick < kMaxSimTicks; ++tick) {
    out = runner->Step(RunnerInput{
        .now = TickTime(tick),
        .pose = plant.pose,
        .vx_mps = plant.vx_robot_mps,
        .vy_mps = plant.vy_robot_mps,
        .omega_radps = plant.omega_radps,
        .pose_valid = true,
    });
    if (arm->starts == 1 && arm_started_tick < 0) {
      arm_started_tick = tick;
    }
    plant.Apply(out.drive, kTickDtS);
    if (out.phase != RunnerPhase::kRunning) {
      break;
    }
  }

  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 3.0, kPosTolM);
  EXPECT_NEAR(plant.pose.translation().y(), 1.5, kPosTolM);
  EXPECT_EQ(arm->starts, 1);
  EXPECT_EQ(arm->total_steps, 2);
  // Split 1 runs from t=0.5 to 1.0, so marker at 0.70 fires at local t=0.20 s
  // (tick 10).
  EXPECT_EQ(arm_started_tick, 10);
}

TEST(RoutineRunnerMotionTest, DriveToReachesTargetPoseAndHandlesZeroMove) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.poses["score_pose"] = MakePose(2.5, 1.8, kHalfPiRad);
  assets.poses["start_pose"] = MakePose(1.0, 1.0, 0.0);

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{
          {"move", {"drive_to start_pose", "drive_to score_pose"}}},
      assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(1.0, 1.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  const RunnerOutput out = RunToFinish(*runner, plant, 0);

  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 2.5, kPosTolM);
  EXPECT_NEAR(plant.pose.translation().y(), 1.8, kPosTolM);
  EXPECT_NEAR(plant.pose.angle(), kHalfPiRad, kYawTolRad);
}

// ---------------------------------------------------------------------------
// wait, do (success, failure, timeout, default_timeout_s), start, stop
// ---------------------------------------------------------------------------

TEST(RoutineRunnerStepTest, WaitAndDoSuccessFailureAndTimeouts) {
  ActionRegistry registry;
  auto ok_uptr = std::make_unique<RecordingAction>(3, ActionStatus::kSucceeded);
  RecordingAction* ok_act = ok_uptr.get();
  registry.Register("ok_act", "Succeeds in 3 ticks", std::move(ok_uptr));

  auto fail_uptr = std::make_unique<RecordingAction>(2, ActionStatus::kFailed);
  RecordingAction* fail_act = fail_uptr.get();
  registry.Register("fail_act", "Fails on tick 2", std::move(fail_uptr));

  auto bg_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* bg_act = bg_uptr.get();
  registry.Register("bg_act", "Background runner", std::move(bg_uptr));

  auto slow_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* slow_act = slow_uptr.get();
  registry.Register("slow_act", "Never finishes", std::move(slow_uptr), "",
                    /*default_timeout_s=*/0.08);

  auto timed_ok_uptr = std::make_unique<RecordingAction>(6);
  RecordingAction* timed_ok = timed_ok_uptr.get();
  registry.Register("timed_ok", "Finishes in 6 ticks (0.10 s)",
                    std::move(timed_ok_uptr), "", /*default_timeout_s=*/0.06);

  RoutineAssets assets;
  assets.actions = &registry;

  const std::vector<RoutineSpec> specs = {
      {"wait_and_ok", {"wait 0.10", "do ok_act"}},
      {"fail_abort", {"start bg_act", "do fail_act", "wait 0.10"}},
      {"step_timeout", {"start bg_act", "do slow_act timeout 0.10"}},
      {"default_timeout", {"do slow_act"}},
      {"override_timeout", {"do timed_ok timeout 0.20"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. wait 0.10 (5 ticks of 20ms) + do ok_act (3 ticks).
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 5; ++t) {
    const auto out = runner->Step(RunnerInput{.now = TickTime(t)});
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
    EXPECT_EQ(out.step_index, 0u);
  }
  // Tick 5: wait finishes -> enters ok_act (step 1, step 1 of 3).
  auto out = runner->Step(RunnerInput{.now = TickTime(5)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(out.step_index, 1u);
  EXPECT_EQ(ok_act->starts, 1);
  out = runner->Step(RunnerInput{.now = TickTime(6)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  out = runner->Step(RunnerInput{.now = TickTime(7)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(ok_act->total_steps, 3);
  EXPECT_EQ(ok_act->cancels, 0);

  // 2. do failure -> abort, cancels active background action, does NOT cancel
  // the action that failed on its own.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(out.step_index, 1u);
  EXPECT_EQ(out.active_background_actions, 1u);
  out = runner->Step(RunnerInput{.now = TickTime(1)});
  EXPECT_EQ(out.phase, RunnerPhase::kAborted);
  EXPECT_EQ(out.step_index, 1u);
  EXPECT_EQ(fail_act->cancels, 0);
  EXPECT_EQ(bg_act->cancels, 1);
  EXPECT_EQ(out.active_background_actions, 0u);

  // 3. Step timeout -> calls Cancel() once on slow_act + cancels background +
  // aborts.
  runner->Start(2, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 5; ++t) {
    out = runner->Step(RunnerInput{.now = TickTime(t)});
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  }
  out = runner->Step(RunnerInput{.now = TickTime(5)});  // elapsed == 0.10 s
  EXPECT_EQ(out.phase, RunnerPhase::kAborted);
  EXPECT_EQ(slow_act->cancels, 1);
  EXPECT_NEAR(slow_act->last_cancel_elapsed_s, 0.10, kExactEps);
  EXPECT_EQ(bg_act->cancels, 2);

  // 4. Default timeout from ActionMetadata (0.08 s -> tick 4).
  runner->Start(3, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 4; ++t) {
    out = runner->Step(RunnerInput{.now = TickTime(t)});
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  }
  out = runner->Step(RunnerInput{.now = TickTime(4)});
  EXPECT_EQ(out.phase, RunnerPhase::kAborted);
  EXPECT_EQ(slow_act->cancels, 2);

  // 5. Explicit step timeout overrides shorter default_timeout_s.
  runner->Start(4, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 6; ++t) {
    out = runner->Step(RunnerInput{.now = TickTime(t)});
  }
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(timed_ok->cancels, 0);
}

TEST(RoutineRunnerStepTest, StartAndStopActionSubsystemAndAutoCleanup) {
  ActionRegistry registry;
  auto roller_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* roller = roller_uptr.get();
  registry.Register("roller_on", "Spin roller", std::move(roller_uptr),
                    "intake");

  RoutineAssets assets;
  assets.actions = &registry;
  assets.subsystems = {"elevator"};

  std::vector<std::pair<std::string, std::string>> stop_calls;
  RoutineMotionConfig cfg = MakeTestMotionConfig();
  cfg.on_stop_subsystem = [&](std::string_view sub, std::string_view src) {
    stop_calls.emplace_back(std::string{sub}, std::string{src});
  };

  const std::vector<RoutineSpec> specs = {
      {"explicit_stops",
       {"start roller_on", "wait 0.06", "stop roller_on", "stop intake",
        "stop elevator", "stop arm:auto"}},
      {"cleanup_on_finish", {"start roller_on", "wait 0.04"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, std::move(cfg));
  ASSERT_TRUE(runner.has_value());

  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 3; ++t) {
    const auto out = runner->Step(RunnerInput{.now = TickTime(t)});
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
    EXPECT_EQ(out.active_background_actions, 1u);
  }
  const auto done = runner->Step(RunnerInput{.now = TickTime(3)});
  EXPECT_EQ(done.phase, RunnerPhase::kFinished);
  EXPECT_EQ(done.active_background_actions, 0u);
  EXPECT_EQ(roller->starts, 1);
  EXPECT_EQ(roller->cancels, 1);
  ASSERT_EQ(stop_calls.size(), 3u);
  EXPECT_EQ(stop_calls[0], (std::pair<std::string, std::string>{"intake", ""}));
  EXPECT_EQ(stop_calls[1],
            (std::pair<std::string, std::string>{"elevator", ""}));
  EXPECT_EQ(stop_calls[2],
            (std::pair<std::string, std::string>{"arm", "auto"}));

  // Unstopped background action is cancelled cleanly on kFinished.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{.now = TickTime(0)});
  (void)runner->Step(RunnerInput{.now = TickTime(1)});
  const auto end2 = runner->Step(RunnerInput{.now = TickTime(2)});
  EXPECT_EQ(end2.phase, RunnerPhase::kFinished);
  EXPECT_EQ(end2.active_background_actions, 0u);
  EXPECT_EQ(roller->cancels, 2);
}

// ---------------------------------------------------------------------------
// Compound steps: parallel, deadline, race
// ---------------------------------------------------------------------------

TEST(RoutineRunnerCompoundTest, ParallelDeadlineAndRaceSemantics) {
  ActionRegistry registry;
  auto fast_uptr = std::make_unique<RecordingAction>(2);
  RecordingAction* fast = fast_uptr.get();
  registry.Register("fast", "2-tick action", std::move(fast_uptr));

  auto slow_uptr = std::make_unique<RecordingAction>(5);
  RecordingAction* slow = slow_uptr.get();
  registry.Register("slow", "5-tick action", std::move(slow_uptr));

  auto endless_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* endless = endless_uptr.get();
  registry.Register("endless", "Runs until cancelled", std::move(endless_uptr));

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["leg"] = MakeSimpleSpatialPath();

  const std::vector<RoutineSpec> specs = {
      {"par", {"parallel do fast & do slow"}},
      {"dead", {"deadline do fast & do endless"}},
      {"dead_drive", {"deadline wait 0.06 & mpcc leg"}},
      {"race_step", {"race do slow & do fast"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. parallel waits for ALL branches without cancelling the faster one.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  RunnerOutput out{};
  for (int t = 0; t < 4; ++t) {
    out = runner->Step(RunnerInput{.now = TickTime(t)});
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  }
  out = runner->Step(RunnerInput{.now = TickTime(4)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(fast->total_steps, 2);
  EXPECT_EQ(fast->cancels, 0);
  EXPECT_EQ(slow->total_steps, 5);
  EXPECT_EQ(slow->cancels, 0);

  // 2. deadline waits for branch 0 (fast) and cancels branch 1 (endless).
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(endless->starts, 1);
  out = runner->Step(RunnerInput{.now = TickTime(1)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(endless->cancels, 1);

  // 3. deadline with wait leader cancels active mpcc branch cleanly.
  runner->Start(2, TickTime(0), /*alliance_red=*/false);
  for (int t = 0; t < 3; ++t) {
    out = runner->Step(RunnerInput{
        .now = TickTime(t),
        .pose = MakePose(1.0, 2.0, 0.0),
        .pose_valid = true,
    });
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
    EXPECT_TRUE(out.drive.active);
  }
  out = runner->Step(RunnerInput{
      .now = TickTime(3),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_FALSE(out.drive.active);

  // 4. race finishes as soon as ANY branch finishes and cancels the others.
  const int slow_cancels_before = slow->cancels;
  runner->Start(3, TickTime(0), /*alliance_red=*/false);
  out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  out = runner->Step(RunnerInput{.now = TickTime(1)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(slow->cancels, slow_cancels_before + 1);
}

// ---------------------------------------------------------------------------
// Alliance flip (rotate & mirror), pose_valid fail-closed, and Cancel/Reset
// ---------------------------------------------------------------------------

TEST(RoutineRunnerSafetyTest, AllianceFlipRotateAndMirrorFlipPathAndPose) {
  for (const AllianceFlip flip :
       {AllianceFlip::kRotate, AllianceFlip::kMirror}) {
    SCOPED_TRACE(flip == AllianceFlip::kRotate ? "rotate" : "mirror");
    ActionRegistry registry;
    auto check_uptr = std::make_unique<RecordingAction>(1);
    RecordingAction* check_act = check_uptr.get();
    registry.Register("check_alliance", "Records alliance",
                      std::move(check_uptr));

    const FieldMirror mirror(FieldConfig{kFieldLengthM, kFieldWidthM});
    const SE2<double> blue_target = MakePose(4.0, 2.5, 0.0);
    const auto expected_red_target = (flip == AllianceFlip::kRotate)
                                         ? mirror.FlipPose(blue_target)
                                         : mirror.MirrorPose(blue_target);
    ASSERT_TRUE(expected_red_target.has_value());

    RoutineAssets assets;
    assets.actions = &registry;
    assets.field_mirror = mirror;
    assets.alliance_flip = flip;
    assets.paths["leg"] = MakeSimpleSpatialPath();
    assets.poses["goal"] = blue_target;

    auto runner = RoutineRunner::Create(
        std::vector<RoutineSpec>{
            {"red_test", {"do check_alliance", "mpcc leg", "drive_to goal"}}},
        assets, MakeTestMotionConfig());
    ASSERT_TRUE(runner.has_value());

    const auto red_start = (flip == AllianceFlip::kRotate)
                               ? mirror.FlipPose(MakePose(1.0, 2.0, 0.0))
                               : mirror.MirrorPose(MakePose(1.0, 2.0, 0.0));
    ASSERT_TRUE(red_start.has_value());

    KinematicPlant plant{.pose = *red_start};
    runner->Start(0, TickTime(0), /*alliance_red=*/true);

    RunnerOutput out{};
    for (int tick = 0; tick < kMaxSimTicks; ++tick) {
      out = runner->Step(RunnerInput{
          .now = TickTime(tick),
          .pose = plant.pose,
          .vx_mps = plant.vx_robot_mps,
          .vy_mps = plant.vy_robot_mps,
          .omega_radps = plant.omega_radps,
          .pose_valid = true,
      });
      plant.Apply(out.drive, kTickDtS);
      if (out.phase != RunnerPhase::kRunning) {
        break;
      }
    }

    EXPECT_EQ(out.phase, RunnerPhase::kFinished);
    EXPECT_TRUE(check_act->saw_red);
    EXPECT_NEAR(plant.pose.translation().x(),
                expected_red_target->translation().x(), kPosTolM);
    EXPECT_NEAR(plant.pose.translation().y(),
                expected_red_target->translation().y(), kPosTolM);
    const double yaw_err = frc::trajectory::WrapAngle(
        plant.pose.angle() - expected_red_target->angle());
    EXPECT_NEAR(yaw_err, 0.0, kYawTolRad);
  }
}

TEST(RoutineRunnerSafetyTest,
     PoseInvalidAndNonFiniteFailClosedAndCancelCleansUp) {
  ActionRegistry registry;
  auto bg_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* bg = bg_uptr.get();
  registry.Register("bg", "Background", std::move(bg_uptr));

  auto fg_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* fg = fg_uptr.get();
  registry.Register("fg", "Foreground", std::move(fg_uptr));

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["leg"] = MakeSimpleSpatialPath();
  assets.trajectories["traj"] = MakeTwoSplitTrajectory();
  assets.poses["goal"] = MakePose(2.5, 2.0, 0.0);

  const std::vector<RoutineSpec> specs = {
      {"pose_loss", {"follow traj split 0", "drive_to goal"}},
      {"cancel_test", {"start bg", "parallel mpcc leg & do fg"}},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  // 1. Drop pose_valid and inject NaN mid-follow; drive outputs neutral
  // (active = false) without advancing trajectory time.
  KinematicPlant plant{.pose = MakePose(1.0, 1.5, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);

  // Run 5 valid ticks.
  for (int t = 0; t < 5; ++t) {
    const auto out = runner->Step(RunnerInput{
        .now = TickTime(t),
        .pose = plant.pose,
        .vx_mps = plant.vx_robot_mps,
        .vy_mps = plant.vy_robot_mps,
        .omega_radps = plant.omega_radps,
        .pose_valid = true,
    });
    ASSERT_EQ(out.phase, RunnerPhase::kRunning);
    ASSERT_TRUE(out.drive.active);
    plant.Apply(out.drive, kTickDtS);
  }
  // 10 invalid-pose ticks + 2 NaN-pose ticks must command neutral and keep
  // step_index == 0.
  for (int t = 5; t < 15; ++t) {
    const auto out = runner->Step(RunnerInput{
        .now = TickTime(t),
        .pose = plant.pose,
        .pose_valid = false,
    });
    EXPECT_EQ(out.phase, RunnerPhase::kRunning);
    EXPECT_EQ(out.step_index, 0u);
    EXPECT_FALSE(out.drive.active);
    EXPECT_DOUBLE_EQ(out.drive.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.drive.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.drive.omega_radps, 0.0);
  }
  {
    const auto nan_out = runner->Step(RunnerInput{
        .now = TickTime(15),
        .pose = MakePose(std::numeric_limits<double>::quiet_NaN(), 1.5, 0.0),
        .pose_valid = true,
    });
    EXPECT_EQ(nan_out.phase, RunnerPhase::kRunning);
    EXPECT_FALSE(nan_out.drive.active);
  }

  // Restore pose_valid; routine finishes both follow and drive_to cleanly.
  RunnerOutput out{};
  for (int t = 16; t < kMaxSimTicks; ++t) {
    out = runner->Step(RunnerInput{
        .now = TickTime(t),
        .pose = plant.pose,
        .vx_mps = plant.vx_robot_mps,
        .vy_mps = plant.vy_robot_mps,
        .omega_radps = plant.omega_radps,
        .pose_valid = true,
    });
    plant.Apply(out.drive, kTickDtS);
    if (out.phase != RunnerPhase::kRunning) {
      break;
    }
  }
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_NEAR(plant.pose.translation().x(), 2.5, kPosTolM);

  // 2. Cancel() mid-compound step cancels foreground branch + background.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  const auto mid = runner->Step(RunnerInput{
      .now = TickTime(0),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(mid.phase, RunnerPhase::kRunning);
  EXPECT_EQ(mid.active_background_actions, 1u);
  EXPECT_TRUE(mid.drive.active);
  EXPECT_EQ(fg->starts, 1);

  runner->Cancel(TickTime(1));
  EXPECT_EQ(runner->phase(), RunnerPhase::kIdle);
  EXPECT_EQ(runner->active_background_actions(), 0u);
  EXPECT_EQ(bg->cancels, 1);
  EXPECT_EQ(fg->cancels, 1);

  const auto idle_out = runner->Step(RunnerInput{
      .now = TickTime(2),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  EXPECT_EQ(idle_out.phase, RunnerPhase::kIdle);
  EXPECT_FALSE(idle_out.drive.active);

  // Reset() also cancels cleanly back to kIdle.
  runner->Start(1, TickTime(3), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{
      .now = TickTime(3),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  runner->Reset();
  EXPECT_EQ(runner->phase(), RunnerPhase::kIdle);
  EXPECT_EQ(bg->cancels, 2);
  EXPECT_EQ(fg->cancels, 2);

  // Start() while already running cancels the previous routine cleanly.
  runner->Start(1, TickTime(4), /*alliance_red=*/false);
  (void)runner->Step(RunnerInput{
      .now = TickTime(4),
      .pose = MakePose(1.0, 2.0, 0.0),
      .pose_valid = true,
  });
  runner->Start(0, TickTime(5), /*alliance_red=*/false);
  EXPECT_EQ(bg->cancels, 3);
  EXPECT_EQ(fg->cancels, 3);
  EXPECT_EQ(runner->phase(), RunnerPhase::kRunning);
}

TEST(RoutineRunnerSafetyTest,
     EmptyRoutineSucceedsAndBackgroundOverflowAbortsFailClosed) {
  ActionRegistry registry;
  std::vector<std::string> overflow_steps;
  for (std::size_t i = 0; i <= kMaxBackgroundActions; ++i) {
    const std::string name = "bg_" + std::to_string(i);
    registry.Register(name, "Endless bg", std::make_unique<RecordingAction>(0));
    overflow_steps.push_back("start " + name);
  }
  overflow_steps.emplace_back("wait 0.10");

  RoutineAssets assets;
  assets.actions = &registry;
  const std::vector<RoutineSpec> specs = {
      {"do_nothing", {}},
      {"bg_overflow", std::move(overflow_steps)},
  };
  auto runner = RoutineRunner::Create(specs, assets, MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());
  EXPECT_EQ(runner->routine_count(), 2u);
  EXPECT_EQ(runner->routine_name(0), "do_nothing");
  EXPECT_EQ(runner->routine_name(99), "");

  // Empty routine transitions immediately to kFinished.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  const auto empty_out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(empty_out.phase, RunnerPhase::kFinished);
  EXPECT_FALSE(empty_out.drive.active);

  // Exceeding kMaxBackgroundActions fails closed to kAborted and cancels all.
  runner->Start(1, TickTime(0), /*alliance_red=*/false);
  const auto ovf_out = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(ovf_out.phase, RunnerPhase::kAborted);
  EXPECT_EQ(ovf_out.active_background_actions, 0u);
}

TEST(RoutineRunnerSafetyTest, SpatialMarkerDoTimeoutAbortsCleanly) {
  ActionRegistry registry;
  auto slow_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* slow = slow_uptr.get();
  registry.Register("slow_mk", "Never finishes", std::move(slow_uptr));

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["mk_timeout"] = MakeSimpleSpatialPath({SpatialEventMarker{
      .name = "trigger", .s_m = 0.0, .action = "do slow_mk timeout 0.06"}});

  auto runner = RoutineRunner::Create(
      std::vector<RoutineSpec>{{"mk_to", {"mpcc mk_timeout"}}}, assets,
      MakeTestMotionConfig());
  ASSERT_TRUE(runner.has_value());

  KinematicPlant plant{.pose = MakePose(1.0, 2.0, 0.0)};
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  RunnerOutput out{};
  for (int t = 0; t < 10; ++t) {
    out = runner->Step(RunnerInput{
        .now = TickTime(t),
        .pose = plant.pose,
        .vx_mps = plant.vx_robot_mps,
        .vy_mps = plant.vy_robot_mps,
        .omega_radps = plant.omega_radps,
        .pose_valid = true,
    });
    plant.Apply(out.drive, kTickDtS);
    if (out.phase != RunnerPhase::kRunning) {
      break;
    }
  }
  EXPECT_EQ(out.phase, RunnerPhase::kAborted);
  EXPECT_FALSE(out.drive.active);
  EXPECT_EQ(slow->starts, 1);
  EXPECT_EQ(slow->cancels, 1);
  EXPECT_EQ(runner->active_background_actions(), 0u);
}

// ---------------------------------------------------------------------------
// Zero heap allocations across Start(), full multi-step Step(), Cancel(), Reset
// ---------------------------------------------------------------------------

// REQ-RT-06: RoutineRunner performs zero heap allocations across Start(),
// full multi-step Step() execution (mpcc + event marker + stop dwell + follow +
// drive_to + deadline + do + start + stop + alliance flip), Cancel(), and
// Reset().
TEST(RoutineRunnerAllocationTest, FullRoutineExecutionAllocatesNothing) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  ActionRegistry registry;
  int marker_hits = 0;
  registry.RegisterInstant(
      "mk_act", "Marker instant", [&] { ++marker_hits; }, "intake");
  registry.Register("bg_act", "Background",
                    std::make_unique<RecordingAction>(0), "intake");
  registry.Register("do_act", "Multi-tick do",
                    std::make_unique<RecordingAction>(3), "arm");
  registry.Register("dead_act", "Deadline victim",
                    std::make_unique<RecordingAction>(0), "shooter");

  const std::vector<SpatialWaypoint> wps = {
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
      {.x_m = 2.0,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = kCorridorM,
       .stop = true,
       .stop_dwell_s = 0.06},
      {.x_m = 3.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = kCorridorM},
  };
  const std::vector<SpatialEventMarker> markers = {
      {.name = "mid", .s_m = 0.50, .action = "mk_act"},
  };
  const FieldMirror mirror(FieldConfig{kFieldLengthM, kFieldWidthM});

  RoutineAssets assets;
  assets.actions = &registry;
  assets.field_mirror = mirror;
  assets.alliance_flip = AllianceFlip::kRotate;
  assets.paths["rt_path"] =
      SpatialPath::FromWaypoints(wps, {}, {}, markers, {}, kSampleStepM);
  assets.trajectories["rt_traj"] =
      MakeTwoSplitTrajectory({{.name = "mk_act", .t_s = 0.20}});
  assets.poses["rt_pose"] = MakePose(4.0, 2.5, 0.0);

  int subsystem_stops = 0;
  RoutineMotionConfig cfg = MakeTestMotionConfig();
  cfg.on_stop_subsystem = [&](std::string_view, std::string_view) noexcept {
    ++subsystem_stops;
  };

  const std::vector<RoutineSpec> specs = {
      {"full_rt",
       {"start bg_act", "mpcc rt_path", "follow rt_traj split 0",
        "drive_to rt_pose", "deadline wait 0.06 & do dead_act", "do do_act",
        "stop bg_act", "stop intake:auto"}},
  };
  std::string err;
  auto runner = RoutineRunner::Create(specs, assets, std::move(cfg), &err);
  ASSERT_TRUE(runner.has_value()) << err;

  const auto red_start = mirror.FlipPose(MakePose(1.0, 2.0, 0.0));
  ASSERT_TRUE(red_start.has_value());

  AllocationProbe probe;
  probe.start();

  // 1. Full red-alliance routine run (0 allocs).
  KinematicPlant plant{.pose = *red_start};
  runner->Start(0, TickTime(0), /*alliance_red=*/true);
  const RunnerOutput out = RunToFinish(*runner, plant, 0);

  // 2. Restart on blue alliance, run a few ticks, then Cancel() and Reset().
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  for (int tick = 0; tick < 5; ++tick) {
    (void)runner->Step(RunnerInput{
        .now = TickTime(tick),
        .pose = MakePose(1.0, 2.0, 0.0),
        .pose_valid = true,
    });
  }
  runner->Cancel(TickTime(5));
  runner->Reset();

  const std::uint64_t allocs = probe.stop();
  EXPECT_EQ(allocs, 0u) << probe.sites();
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_GE(marker_hits, 2);
  EXPECT_EQ(subsystem_stops, 1);
}

// REQ-RT-06: `stop <subsystem>` and `stop <subsystem>:<source>` cancel active
// background `start <action>` entries requiring that subsystem (leaving
// unrelated background actions running), invoke `on_stop_subsystem`, and
// allocate zero heap memory in RT Step().
TEST(RoutineRunnerStepTest,
     StopSubsystemCancelsBoundBackgroundActionsZeroAlloc) {
  ActionRegistry registry;
  auto intake_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* intake_act = intake_uptr.get();
  registry.Register("spin_intake", "Spin intake", std::move(intake_uptr),
                    "intake");

  auto combo_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* combo_act = combo_uptr.get();
  const ActionId combo_id =
      registry.Register("index_and_intake", "Multi-subsystem bg",
                        std::move(combo_uptr), "indexer");
  registry.SetRequirements(combo_id, {"intake", "indexer"});

  auto shooter_uptr = std::make_unique<RecordingAction>(0);
  RecordingAction* shooter_act = shooter_uptr.get();
  registry.Register("spin_shooter", "Spin shooter", std::move(shooter_uptr),
                    "shooter");

  RoutineAssets assets;
  assets.actions = &registry;

  int stop_intake_calls = 0;
  int stop_intake_auto_calls = 0;
  RoutineMotionConfig cfg = MakeTestMotionConfig();
  cfg.on_stop_subsystem = [&](std::string_view sub,
                              std::string_view src) noexcept {
    if (sub == "intake" && src.empty()) {
      ++stop_intake_calls;
    } else if (sub == "intake" && src == "auto") {
      ++stop_intake_auto_calls;
    }
  };

  const std::vector<RoutineSpec> specs = {
      {"stop_bare",
       {"start spin_intake", "start spin_shooter", "wait 0.04", "stop intake",
        "wait 0.06"}},
      {"stop_sourced",
       {"start index_and_intake", "wait 0.02", "stop intake:auto",
        "wait 0.04"}},
  };
  std::string err;
  auto runner = RoutineRunner::Create(specs, assets, std::move(cfg), &err);
  ASSERT_TRUE(runner.has_value()) << err;

  // 1. Bare `stop intake` cancels `spin_intake` while `spin_shooter` continues.
  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  auto out = runner->Step(RunnerInput{.now = TickTime(0)});
  ASSERT_EQ(out.phase, RunnerPhase::kRunning);
  ASSERT_EQ(out.active_background_actions, 2u);
  out = runner->Step(RunnerInput{.now = TickTime(1)});
  ASSERT_EQ(out.active_background_actions, 2u);

  // Tick 2 completes wait 0.04 and executes `stop intake` (zero allocations).
  if (const auto why = AllocationProbe::Unsupported(); why.empty()) {
    AllocationProbe probe;
    probe.start();
    out = runner->Step(RunnerInput{.now = TickTime(2)});
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  } else {
    out = runner->Step(RunnerInput{.now = TickTime(2)});
  }
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(out.active_background_actions, 1u);
  EXPECT_EQ(intake_act->cancels, 1);
  EXPECT_EQ(shooter_act->cancels, 0);
  EXPECT_EQ(stop_intake_calls, 1);
  const int intake_steps_at_stop = intake_act->total_steps;
  const int shooter_steps_at_stop = shooter_act->total_steps;

  // Subsequent ticks must NOT step the cancelled intake action, while shooter
  // continues until routine completion.
  out = runner->Step(RunnerInput{.now = TickTime(3)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(intake_act->total_steps, intake_steps_at_stop);
  EXPECT_GT(shooter_act->total_steps, shooter_steps_at_stop);
  out = runner->Step(RunnerInput{.now = TickTime(4)});
  out = runner->Step(RunnerInput{.now = TickTime(5)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(intake_act->total_steps, intake_steps_at_stop);
  EXPECT_EQ(shooter_act->cancels, 1);

  // 2. Sourced `stop intake:auto` cancels multi-requirement background action.
  runner->Start(1, TickTime(10), /*alliance_red=*/false);
  out = runner->Step(RunnerInput{.now = TickTime(10)});
  ASSERT_EQ(out.active_background_actions, 1u);
  out = runner->Step(RunnerInput{.now = TickTime(11)});
  EXPECT_EQ(out.phase, RunnerPhase::kRunning);
  EXPECT_EQ(out.active_background_actions, 0u);
  EXPECT_EQ(combo_act->cancels, 1);
  EXPECT_EQ(stop_intake_auto_calls, 1);
  const int combo_steps_at_stop = combo_act->total_steps;
  out = runner->Step(RunnerInput{.now = TickTime(12)});
  out = runner->Step(RunnerInput{.now = TickTime(13)});
  EXPECT_EQ(out.phase, RunnerPhase::kFinished);
  EXPECT_EQ(combo_act->total_steps, combo_steps_at_stop);
}

}  // namespace
}  // namespace frc::autonomous
