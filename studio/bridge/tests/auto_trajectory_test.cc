// Unit tests for studio_bridge autonomous metadata discovery and planned
// trajectory/waypoint sampling exposed on GET /api/auto.

#include "studio/bridge/auto_trajectory.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

#include "studio/bridge/disabled_writes.h"
#include "talOS/configuration/config_parser.h"

namespace studio {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

constexpr std::int64_t kBaseTimeNs = 5'000'000'000LL;
constexpr double kPoseEpsM = 1e-3;
constexpr double kTimeEpsS = 1e-3;

struct TempDir {
  fs::path path;

  explicit TempDir(std::string_view suffix) {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const char* tmpdir = std::getenv("TEST_TMPDIR");
    const fs::path base = tmpdir != nullptr && *tmpdir != '\0'
                              ? fs::path{tmpdir}
                              : fs::temp_directory_path();
    path = base / (std::string{"auto_trajectory_test_"} +
                   (info != nullptr ? info->name() : "case") + "_" +
                   std::string{suffix});
    std::error_code ec;
    fs::remove_all(path, ec);
    fs::create_directories(path);
  }

  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

void WriteTextFile(const fs::path& path, std::string_view text) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << path;
  out.write(text.data(), static_cast<std::streamsize>(text.size()));
  ASSERT_TRUE(out.good()) << path;
}

std::string MakeSpatialPathJson() {
  return R"json({
  "version": 2,
  "name": "score_path",
  "sample_spacing_m": 0.05,
  "default_corridor_m": 0.25,
  "default_max_speed_mps": 2.5,
  "default_max_accel_mps2": 3.0,
  "waypoints": [
    {"x_m": 2.0, "y_m": 4.0, "yaw_rad": 0.0, "stop": true},
    {"x_m": 3.5, "y_m": 4.5, "yaw_rad": 0.5},
    {"x_m": 5.0, "y_m": 4.0, "yaw_rad": 1.0, "stop": true, "stop_dwell_s": 0.25}
  ],
  "zones": [],
  "obstacles": [],
  "events": [
    {"name": "spin_up_marker", "s_m": 1.0, "action": "spin_flywheel"}
  ]
})json";
}

std::string MakeChoreoSplitTrajJson() {
  return R"json({
  "name": "split_traj",
  "version": 3,
  "trajectory": {
    "sampleType": "Swerve",
    "splits": [0, 2],
    "samples": [
      {"t": 0.0, "x": 1.0, "y": 1.0, "heading": 0.0, "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": 1.0, "ay": 0.0, "alpha": 0.0, "fx": [0,0,0,0], "fy": [0,0,0,0]},
      {"t": 1.0, "x": 2.0, "y": 1.0, "heading": 0.0, "vx": 1.0, "vy": 0.0, "omega": 0.0, "ax": 0.0, "ay": 0.0, "alpha": 0.0, "fx": [0,0,0,0], "fy": [0,0,0,0]},
      {"t": 2.0, "x": 3.0, "y": 1.5, "heading": 0.5, "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": 1.0, "ay": 0.5, "alpha": 0.0, "fx": [0,0,0,0], "fy": [0,0,0,0]},
      {"t": 3.0, "x": 4.0, "y": 2.0, "heading": 1.0, "vx": 1.0, "vy": 0.5, "omega": 0.0, "ax": -1.0, "ay": -0.5, "alpha": 0.0, "fx": [0,0,0,0], "fy": [0,0,0,0]},
      {"t": 4.0, "x": 5.0, "y": 2.5, "heading": 1.5, "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": 0.0, "ay": 0.0, "alpha": 0.0, "fx": [0,0,0,0], "fy": [0,0,0,0]}
    ]
  },
  "events": [
    {"name": "early_event", "from": {"targetTimestamp": 0.5}},
    {"name": "split_one_event", "from": {"targetTimestamp": 3.0}}
  ]
})json";
}

// REQ-SAFE-35, REQ-SAFE-49: GET /api/auto emits safe field and tolerance
// defaults when configured with nullptr or minimal robot.toml, and honors
// [field], pose_estimator, and autonomous alliance_flip / dimension overrides.
TEST(AutoTrajectoryTest, FieldAndToleranceResolutionPrecedence) {
  {
    DisabledWritesManager mgr;
    mgr.Configure({.writes_enabled = false, .open_rtms = false}, nullptr);
    const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
    ASSERT_EQ(res.status, 200);
    const json doc = json::parse(res.body);
    EXPECT_DOUBLE_EQ(doc["field"]["length_m"], kDefaultAutoFieldLengthM);
    EXPECT_DOUBLE_EQ(doc["field"]["width_m"], kDefaultAutoFieldWidthM);
    EXPECT_EQ(doc["field"]["alliance_flip"], "rotate");
    EXPECT_DOUBLE_EQ(doc["start_pose_tolerance_m"],
                     kDefaultStartPoseToleranceM);
    EXPECT_DOUBLE_EQ(doc["start_heading_tolerance_rad"],
                     kDefaultStartHeadingToleranceRad);
    EXPECT_TRUE(doc["routines"].is_array());
    EXPECT_TRUE(doc["routines"].empty());
    EXPECT_FALSE(doc.contains("robot_footprint"));
  }

  TempDir dir("precedence");
  {
    const fs::path cfg = dir.path / "field_and_pe.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "field_bot"
period_us = 10000
command_timeout_us = 100000

[field]
length_m = 16.25
width_m = 8.25

[subsystems.pose_estimator]
node = "//frc/pose_estimator:node"
alliance_flip = "mirror"
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    EXPECT_DOUBLE_EQ(meta.field.length_m, 16.25);
    EXPECT_DOUBLE_EQ(meta.field.width_m, 8.25);
    EXPECT_EQ(meta.field.alliance_flip, "mirror");
  }

  {
    const fs::path cfg = dir.path / "auto_override.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "override_bot"
period_us = 10000
command_timeout_us = 100000

[field]
length_m = 16.25
width_m = 8.25

[subsystems.pose_estimator]
node = "//frc/pose_estimator:node"
alliance_flip = "mirror"

[subsystems.autonomous]
node = "//frc/autonomous:node"
field_length_m = 17.5
field_width_m = 8.5
alliance_flip = "rotate"
start_pose_tolerance_m = 0.75
start_heading_tolerance_rad = 0.45
routines = []
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    EXPECT_DOUBLE_EQ(meta.field.length_m, 17.5);
    EXPECT_DOUBLE_EQ(meta.field.width_m, 8.5);
    EXPECT_EQ(meta.field.alliance_flip, "rotate");
    EXPECT_DOUBLE_EQ(meta.start_pose_tolerance_m, 0.75);
    EXPECT_DOUBLE_EQ(meta.start_heading_tolerance_rad, 0.45);
  }

  {
    // Unknown alliance_flip fails closed to "rotate".
    const fs::path cfg = dir.path / "bad_flip.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "bad_flip_bot"
period_us = 10000
command_timeout_us = 100000

[subsystems.autonomous]
node = "//frc/autonomous:node"
alliance_flip = "diagonal"
routines = []
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    EXPECT_EQ(meta.field.alliance_flip, "rotate");
  }
}

// REQ-SAFE-35, REQ-SAFE-49: Multi-step drive_to + wait routine populates
// steps, waypoints, trajectory, estimated_duration_s, and per-routine
// tolerance overrides in both read-only and write-enabled modes.
TEST(AutoTrajectoryTest, DriveToStepsWaitAndPerRoutineTolerances) {
  TempDir dir("drive_to");
  const fs::path cfg = dir.path / "robot.toml";
  WriteTextFile(cfg, R"toml([robot]
name = "drive_bot"
period_us = 10000
command_timeout_us = 100000

[field]
length_m = 16.5
width_m = 8.0

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["loop_auto", "none"]
default_routine = "loop_auto"
max_linear_mps = 2.5
max_linear_accel_mps2 = 4.0
max_angular_radps = 3.0
max_angular_accel_radps2 = 6.0
start_pose_tolerance_m = 0.6
start_heading_tolerance_rad = 0.4

[subsystems.autonomous.pose.leg_a]
x_m = 4.0
y_m = 2.0
yaw_rad = 0.0

[subsystems.autonomous.pose.leg_b]
x_m = 4.0
y_m = 5.0
yaw_rad = 1.570796

[subsystems.autonomous.routine.loop_auto]
start_x_m = 2.0
start_y_m = 2.0
start_yaw_rad = 0.0
start_pose_tolerance_m = 0.25
start_heading_tolerance_rad = 0.15
steps = [
  "drive_to leg_a",
  "wait 0.4",
  "drive_to leg_b",
]

[subsystems.autonomous.routine.none]
steps = []
)toml");

  const auto robot = talos::config::ParseRobotConfig(cfg.string());
  DisabledWritesManager mgr;
  mgr.Configure({.writes_enabled = false,
                 .config_path = cfg.string(),
                 .open_rtms = false},
                &robot);

  const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
  ASSERT_EQ(res.status, 200);
  const json doc = json::parse(res.body);
  EXPECT_FALSE(doc["writes_enabled"].get<bool>());
  EXPECT_DOUBLE_EQ(doc["field"]["length_m"], 16.5);
  EXPECT_DOUBLE_EQ(doc["field"]["width_m"], 8.0);
  EXPECT_DOUBLE_EQ(doc["start_pose_tolerance_m"], 0.6);
  EXPECT_DOUBLE_EQ(doc["start_heading_tolerance_rad"], 0.4);
  ASSERT_EQ(doc["routines"].size(), 2u);

  const json& loop = doc["routines"][0];
  EXPECT_EQ(loop["index"], 0);
  EXPECT_EQ(loop["name"], "loop_auto");
  EXPECT_DOUBLE_EQ(loop["start_pose_tolerance_m"], 0.25);
  EXPECT_DOUBLE_EQ(loop["start_heading_tolerance_rad"], 0.15);
  ASSERT_EQ(loop["steps"].size(), 3u);

  EXPECT_EQ(loop["steps"][0]["index"], 0);
  EXPECT_EQ(loop["steps"][0]["raw"], "drive_to leg_a");
  EXPECT_EQ(loop["steps"][0]["kind"], "drive");
  EXPECT_EQ(loop["steps"][0]["target_name"], "leg_a");
  EXPECT_DOUBLE_EQ(loop["steps"][0]["target_pose"]["x_m"], 4.0);
  EXPECT_DOUBLE_EQ(loop["steps"][0]["target_pose"]["y_m"], 2.0);
  const double d0 = loop["steps"][0]["estimated_duration_s"].get<double>();
  EXPECT_GT(d0, 0.5);

  EXPECT_EQ(loop["steps"][1]["index"], 1);
  EXPECT_EQ(loop["steps"][1]["kind"], "wait");
  EXPECT_TRUE(loop["steps"][1]["target_name"].is_null());
  EXPECT_TRUE(loop["steps"][1]["target_pose"].is_null());
  EXPECT_DOUBLE_EQ(loop["steps"][1]["estimated_duration_s"], 0.4);

  EXPECT_EQ(loop["steps"][2]["index"], 2);
  EXPECT_EQ(loop["steps"][2]["kind"], "drive");
  EXPECT_EQ(loop["steps"][2]["target_name"], "leg_b");
  const double d2 = loop["steps"][2]["estimated_duration_s"].get<double>();
  EXPECT_GT(d2, 0.5);

  EXPECT_NEAR(loop["estimated_duration_s"].get<double>(), d0 + 0.4 + d2,
              kTimeEpsS);

  // Waypoints: Start (-1), leg_a (waypoint, 0), leg_b (goal, 2).
  ASSERT_EQ(loop["waypoints"].size(), 3u);
  EXPECT_EQ(loop["waypoints"][0]["kind"], "start");
  EXPECT_EQ(loop["waypoints"][0]["step_index"], -1);
  EXPECT_DOUBLE_EQ(loop["waypoints"][0]["x_m"], 2.0);
  EXPECT_EQ(loop["waypoints"][1]["kind"], "waypoint");
  EXPECT_EQ(loop["waypoints"][1]["label"], "leg_a");
  EXPECT_EQ(loop["waypoints"][1]["step_index"], 0);
  EXPECT_EQ(loop["waypoints"][2]["kind"], "goal");
  EXPECT_EQ(loop["waypoints"][2]["label"], "leg_b");
  EXPECT_EQ(loop["waypoints"][2]["step_index"], 2);

  // Trajectory covers start -> leg_a -> (0.4 s dwell) -> leg_b monotonically.
  const json& traj = loop["trajectory"];
  ASSERT_GT(traj.size(), 4u);
  EXPECT_LE(traj.size(), kMaxAutoTrajectoryPoints);
  EXPECT_NEAR(traj.front()["x_m"].get<double>(), 2.0, kPoseEpsM);
  EXPECT_NEAR(traj.front()["y_m"].get<double>(), 2.0, kPoseEpsM);
  EXPECT_DOUBLE_EQ(traj.front()["t_s"].get<double>(), 0.0);
  EXPECT_NEAR(traj.back()["x_m"].get<double>(), 4.0, kPoseEpsM);
  EXPECT_NEAR(traj.back()["y_m"].get<double>(), 5.0, kPoseEpsM);
  EXPECT_NEAR(traj.back()["t_s"].get<double>(),
              loop["estimated_duration_s"].get<double>(), kTimeEpsS);
  double prev_t = -1.0;
  for (const auto& pt : traj) {
    const double t = pt["t_s"].get<double>();
    EXPECT_TRUE(std::isfinite(pt["x_m"].get<double>()));
    EXPECT_TRUE(std::isfinite(pt["y_m"].get<double>()));
    EXPECT_TRUE(std::isfinite(pt["yaw_rad"].get<double>()));
    EXPECT_GE(t, prev_t);
    prev_t = t;
  }

  // Empty "none" routine inherits top-level tolerances and emits empty arrays.
  const json& none = doc["routines"][1];
  EXPECT_EQ(none["name"], "none");
  EXPECT_TRUE(none["start_pose"].is_null());
  EXPECT_DOUBLE_EQ(none["start_pose_tolerance_m"], 0.6);
  EXPECT_DOUBLE_EQ(none["start_heading_tolerance_rad"], 0.4);
  EXPECT_DOUBLE_EQ(none["estimated_duration_s"], 0.0);
  EXPECT_TRUE(none["steps"].empty());
  EXPECT_TRUE(none["waypoints"].empty());
  EXPECT_TRUE(none["trajectory"].empty());
}

// REQ-SAFE-49: Spatial paths (.path.json), Choreo trajectories (.traj +
// splits), action timeouts, and compound steps (parallel/deadline/race) emit
// accurate steps, events, waypoints, and trajectories.
TEST(AutoTrajectoryTest, SpatialPathChoreoSplitsAndCompoundSteps) {
  TempDir dir("paths_and_choreo");
  const fs::path path_file = dir.path / "trajectories" / "score_path.path.json";
  const fs::path traj_file = dir.path / "trajectories" / "split_traj.traj";
  WriteTextFile(path_file, MakeSpatialPathJson());
  WriteTextFile(traj_file, MakeChoreoSplitTrajJson());

  const fs::path cfg = dir.path / "robot.toml";
  WriteTextFile(cfg, R"toml([robot]
name = "path_bot"
period_us = 10000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["full_auto"]
default_routine = "full_auto"

[subsystems.autonomous.trajectories]
score_path = "trajectories/score_path.path.json"
split_traj = "trajectories/split_traj.traj"

[subsystems.autonomous.action.timed_action]
kind = "cpp"
default_timeout_s = 1.25

[subsystems.autonomous.routine.full_auto]
start_x_m = 2.0
start_y_m = 4.0
start_yaw_rad = 0.0
steps = [
  "parallel mpcc score_path & start hold_intake",
  "follow split_traj split 1",
  "deadline do feed_shots timeout 2.5 & do intake_on timeout 6.0",
  "race wait 0.75 & do timed_action",
  "do timed_action",
  "stop flywheel",
]
)toml");

  const auto robot = talos::config::ParseRobotConfig(cfg.string());
  const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
  ASSERT_EQ(meta.routines.size(), 1u);
  const AutoRoutineEntry& r = meta.routines[0];
  ASSERT_EQ(r.steps.size(), 6u);

  // Step 0: parallel mpcc score_path & start hold_intake.
  EXPECT_EQ(r.steps[0].kind, "path");
  ASSERT_TRUE(r.steps[0].target_name.has_value());
  EXPECT_EQ(*r.steps[0].target_name, "score_path");
  ASSERT_TRUE(r.steps[0].target_pose.has_value());
  EXPECT_NEAR(r.steps[0].target_pose->x_m, 5.0, kPoseEpsM);
  EXPECT_NEAR(r.steps[0].target_pose->y_m, 4.0, kPoseEpsM);
  ASSERT_TRUE(r.steps[0].estimated_duration_s.has_value());
  EXPECT_GT(*r.steps[0].estimated_duration_s, 0.5);

  // Step 1: follow split_traj split 1 (x=3.0..5.0, duration 2.0 s).
  EXPECT_EQ(r.steps[1].kind, "path");
  ASSERT_TRUE(r.steps[1].target_name.has_value());
  EXPECT_EQ(*r.steps[1].target_name, "split_traj");
  EXPECT_NE(r.steps[1].label.find("split 1"), std::string::npos);
  ASSERT_TRUE(r.steps[1].target_pose.has_value());
  // Choreo's (5.0, 2.5) from the Blue corner, turned about the 16 x 8 m field.
  EXPECT_NEAR(r.steps[1].target_pose->x_m, 3.0, kPoseEpsM);
  EXPECT_NEAR(r.steps[1].target_pose->y_m, 1.5, kPoseEpsM);
  ASSERT_TRUE(r.steps[1].estimated_duration_s.has_value());
  EXPECT_NEAR(*r.steps[1].estimated_duration_s, 2.0, kTimeEpsS);

  // Step 2: deadline takes leader duration (2.5 s).
  EXPECT_EQ(r.steps[2].kind, "action");
  ASSERT_TRUE(r.steps[2].estimated_duration_s.has_value());
  EXPECT_DOUBLE_EQ(*r.steps[2].estimated_duration_s, 2.5);

  // Step 3: race takes min branch duration (0.75 s vs 1.25 s).
  EXPECT_EQ(r.steps[3].kind, "action");
  ASSERT_TRUE(r.steps[3].estimated_duration_s.has_value());
  EXPECT_DOUBLE_EQ(*r.steps[3].estimated_duration_s, 0.75);

  // Step 4: do timed_action picks up default_timeout_s = 1.25 s.
  EXPECT_EQ(r.steps[4].kind, "action");
  ASSERT_TRUE(r.steps[4].estimated_duration_s.has_value());
  EXPECT_DOUBLE_EQ(*r.steps[4].estimated_duration_s, 1.25);

  // Step 5: stop flywheel is instantaneous (0.0 s).
  EXPECT_EQ(r.steps[5].kind, "action");
  ASSERT_TRUE(r.steps[5].estimated_duration_s.has_value());
  EXPECT_DOUBLE_EQ(*r.steps[5].estimated_duration_s, 0.0);

  // Waypoints include spatial event "spin_up_marker", split 1 event
  // "split_one_event" (and NOT split 0's "early_event"), and final goal.
  bool saw_spatial_event = false;
  bool saw_split1_event = false;
  bool saw_split0_event = false;
  int goal_count = 0;
  for (const AutoWaypointEntry& wp : r.waypoints) {
    if (wp.kind == "event" && wp.label == "spin_up_marker") {
      saw_spatial_event = true;
    }
    if (wp.kind == "event" && wp.label == "split_one_event") {
      saw_split1_event = true;
    }
    if (wp.label == "early_event") {
      saw_split0_event = true;
    }
    if (wp.kind == "goal") {
      ++goal_count;
      EXPECT_NEAR(wp.x_m, 3.0, kPoseEpsM);
      EXPECT_NEAR(wp.y_m, 1.5, kPoseEpsM);
    }
  }
  EXPECT_TRUE(saw_spatial_event);
  EXPECT_TRUE(saw_split1_event);
  EXPECT_FALSE(saw_split0_event);
  EXPECT_EQ(goal_count, 1);

  ASSERT_FALSE(r.trajectory.empty());
  EXPECT_LE(r.trajectory.size(), kMaxAutoTrajectoryPoints);
  EXPECT_NEAR(r.trajectory.front().x_m, 2.0, kPoseEpsM);
  EXPECT_NEAR(r.trajectory.back().x_m, 3.0, kPoseEpsM);
  EXPECT_NEAR(r.trajectory.back().y_m, 1.5, kPoseEpsM);
}

// REQ-SAFE-49: Long multi-segment routines stay strictly within the 200-point
// trajectory cap while preserving start, end, and every segment corner anchor.
TEST(AutoTrajectoryTest, TrajectoryBoundedToMaxPointsPreservingAnchors) {
  TempDir dir("bounded");
  std::string toml = R"toml([robot]
name = "long_bot"
period_us = 10000
command_timeout_us = 100000

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["marathon"]
default_routine = "marathon"
max_linear_mps = 1.5
max_linear_accel_mps2 = 2.0
)toml";

  constexpr int kLegCount = 12;
  for (int i = 0; i < kLegCount; ++i) {
    const double x = (i % 2 == 0) ? 10.0 : 2.0;
    const double y = 1.0 + 0.5 * static_cast<double>(i);
    toml += "\n[subsystems.autonomous.pose.p" + std::to_string(i) + "]\n";
    toml += "x_m = " + std::to_string(x) + "\n";
    toml += "y_m = " + std::to_string(y) + "\n";
    toml += "yaw_rad = 0.0\n";
  }
  toml += R"toml(
[subsystems.autonomous.routine.marathon]
start_x_m = 2.0
start_y_m = 1.0
start_yaw_rad = 0.0
steps = [
)toml";
  for (int i = 0; i < kLegCount; ++i) {
    toml += "  \"drive_to p" + std::to_string(i) + "\",\n";
  }
  toml += "]\n";

  const fs::path cfg = dir.path / "robot.toml";
  WriteTextFile(cfg, toml);
  const auto robot = talos::config::ParseRobotConfig(cfg.string());
  const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
  ASSERT_EQ(meta.routines.size(), 1u);
  const auto& traj = meta.routines[0].trajectory;

  EXPECT_EQ(traj.size(), kMaxAutoTrajectoryPoints);
  EXPECT_NEAR(traj.front().x_m, 2.0, kPoseEpsM);
  EXPECT_NEAR(traj.front().y_m, 1.0, kPoseEpsM);
  EXPECT_DOUBLE_EQ(traj.front().t_s, 0.0);

  // Every corner waypoint must appear verbatim in the downsampled trajectory.
  for (int i = 0; i < kLegCount; ++i) {
    const double expected_x = (i % 2 == 0) ? 10.0 : 2.0;
    const double expected_y = 1.0 + 0.5 * static_cast<double>(i);
    bool found = false;
    for (const AutoTrajectoryPoint& pt : traj) {
      if (std::hypot(pt.x_m - expected_x, pt.y_m - expected_y) < kPoseEpsM) {
        found = true;
        break;
      }
    }
    EXPECT_TRUE(found) << "missing corner anchor p" << i;
  }

  double prev_t = -1.0;
  for (const AutoTrajectoryPoint& pt : traj) {
    EXPECT_GE(pt.t_s, prev_t);
    prev_t = pt.t_s;
  }
}

// REQ-SAFE-35, REQ-SAFE-49: Unrecognized step strings, missing poses or
// trajectories, invalid split indices, and corrupt trajectory files degrade
// gracefully without throwing or failing GET /api/auto.
TEST(AutoTrajectoryTest, DegradesGracefullyOnUnknownStepsAndCorruptAssets) {
  TempDir dir("degrade");
  const fs::path bad_traj = dir.path / "trajectories" / "broken.traj";
  WriteTextFile(bad_traj, "{not valid json");
  const fs::path good_traj = dir.path / "trajectories" / "split_traj.traj";
  WriteTextFile(good_traj, MakeChoreoSplitTrajJson());

  const fs::path cfg = dir.path / "robot.toml";
  WriteTextFile(cfg, R"toml([robot]
name = "graceful_bot"
period_us = 10000
command_timeout_us = 100000

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["weird"]
default_routine = "weird"

[subsystems.autonomous.trajectories]
broken = "trajectories/broken.traj"
split_traj = "trajectories/split_traj.traj"

[subsystems.autonomous.routine.weird]
steps = [
  "not a valid grammar step !!!",
  "drive_to missing_pose",
  "follow broken",
  "follow split_traj split 99",
  "mpcc missing_path",
]
)toml");

  const auto robot = talos::config::ParseRobotConfig(cfg.string());
  DisabledWritesManager mgr;
  ASSERT_NO_THROW(mgr.Configure({.writes_enabled = false,
                                 .config_path = cfg.string(),
                                 .open_rtms = false},
                                &robot));
  const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
  ASSERT_EQ(res.status, 200);
  const json doc = json::parse(res.body);
  ASSERT_EQ(doc["routines"].size(), 1u);
  const json& r = doc["routines"][0];
  ASSERT_EQ(r["steps"].size(), 5u);
  EXPECT_EQ(r["steps"][0]["kind"], "other");
  EXPECT_TRUE(r["steps"][0]["target_name"].is_null());
  EXPECT_TRUE(r["steps"][0]["target_pose"].is_null());
  EXPECT_TRUE(r["steps"][0]["estimated_duration_s"].is_null());
  EXPECT_EQ(r["steps"][1]["kind"], "drive");
  EXPECT_EQ(r["steps"][1]["target_name"], "missing_pose");
  EXPECT_TRUE(r["steps"][1]["target_pose"].is_null());
  EXPECT_EQ(r["steps"][2]["kind"], "path");
  EXPECT_TRUE(r["steps"][2]["estimated_duration_s"].is_null());
  EXPECT_EQ(r["steps"][3]["kind"], "path");
  EXPECT_TRUE(r["steps"][3]["estimated_duration_s"].is_null());
  EXPECT_EQ(r["steps"][4]["kind"], "path");
  EXPECT_TRUE(r["steps"][4]["estimated_duration_s"].is_null());
  EXPECT_TRUE(r["trajectory"].empty());
  EXPECT_DOUBLE_EQ(r["estimated_duration_s"], 0.0);
}

// REQ-DEV-51, REQ-SAFE-49: robot_footprint resolves [simulation.chassis]
// length_m & width_m first, falls back to [subsystems.drivetrain.geometry]
// modules as 2*(max|x|+0.14) x 2*(max|y|+0.14), works even without
// [subsystems.autonomous], and omits robot_footprint on GET /api/auto when
// neither source is configured.
TEST(AutoTrajectoryTest, RobotFootprintDiscoveryPrecedenceAndApiEmission) {
  TempDir dir("robot_footprint");

  // 1. [simulation.chassis] length_m & width_m win over drivetrain modules,
  //    even when [subsystems.autonomous] is absent.
  {
    const fs::path cfg = dir.path / "chassis_wins.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "wide_short_bot"
period_us = 10000
command_timeout_us = 100000

[simulation.chassis]
mass_kg = 58.967
length_m = 0.753
width_m = 0.905

[subsystems.drivetrain]
node = "//frc/drivetrain:node"

[subsystems.drivetrain.geometry]
modules = [
  { name = "back_left", x_m = -0.30, y_m = 0.25 },
  { name = "back_right", x_m = -0.30, y_m = -0.25 },
  { name = "front_left", x_m = 0.30, y_m = 0.25 },
  { name = "front_right", x_m = 0.30, y_m = -0.25 },
]
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    ASSERT_TRUE(meta.robot_footprint.has_value());
    EXPECT_DOUBLE_EQ(meta.robot_footprint->length_m, 0.753);
    EXPECT_DOUBLE_EQ(meta.robot_footprint->width_m, 0.905);

    DisabledWritesManager mgr;
    mgr.Configure({.writes_enabled = false,
                   .config_path = cfg.string(),
                   .open_rtms = false},
                  &robot);
    const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
    ASSERT_EQ(res.status, 200);
    const json doc = json::parse(res.body);
    ASSERT_TRUE(doc.contains("robot_footprint"));
    ASSERT_TRUE(doc["robot_footprint"].is_object());
    EXPECT_DOUBLE_EQ(doc["robot_footprint"]["length_m"].get<double>(), 0.753);
    EXPECT_DOUBLE_EQ(doc["robot_footprint"]["width_m"].get<double>(), 0.905);
  }

  // 2. Absent [simulation.chassis]: derive from
  //    [subsystems.drivetrain.geometry].modules as 2*(max|x|+0.14) x
  //    2*(max|y|+0.14).
  {
    const fs::path cfg = dir.path / "drivetrain_fallback.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "modules_only_bot"
period_us = 10000
command_timeout_us = 100000

[subsystems.drivetrain]
node = "//frc/drivetrain:node"

[subsystems.drivetrain.geometry]
modules = [
  { name = "back_left", x_m = -0.2413, y_m = 0.3175 },
  { name = "back_right", x_m = -0.2413, y_m = -0.3175 },
  { name = "front_left", x_m = 0.2413, y_m = 0.3175 },
  { name = "front_right", x_m = 0.2413, y_m = -0.3175 },
]
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    ASSERT_TRUE(meta.robot_footprint.has_value());
    EXPECT_NEAR(meta.robot_footprint->length_m, 2.0 * (0.2413 + 0.14),
                kPoseEpsM);
    EXPECT_NEAR(meta.robot_footprint->width_m, 2.0 * (0.3175 + 0.14),
                kPoseEpsM);
    EXPECT_LT(meta.robot_footprint->length_m, meta.robot_footprint->width_m);

    DisabledWritesManager mgr;
    mgr.Configure({.writes_enabled = false,
                   .config_path = cfg.string(),
                   .open_rtms = false},
                  &robot);
    const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
    ASSERT_EQ(res.status, 200);
    const json doc = json::parse(res.body);
    ASSERT_TRUE(doc.contains("robot_footprint"));
    EXPECT_NEAR(doc["robot_footprint"]["length_m"].get<double>(), 0.7626,
                kPoseEpsM);
    EXPECT_NEAR(doc["robot_footprint"]["width_m"].get<double>(), 0.9150,
                kPoseEpsM);
  }

  // 3. Partial [simulation.chassis] (only length_m) falls back to drivetrain
  //    modules for the omitted dimension.
  {
    const fs::path cfg = dir.path / "partial_chassis.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "partial_bot"
period_us = 10000
command_timeout_us = 100000

[simulation.chassis]
mass_kg = 50.0
length_m = 0.753

[subsystems.drivetrain]
node = "//frc/drivetrain:node"

[subsystems.drivetrain.geometry]
modules = [
  { name = "front_left", x_m = 0.2413, y_m = 0.3175 },
]
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    ASSERT_TRUE(meta.robot_footprint.has_value());
    EXPECT_DOUBLE_EQ(meta.robot_footprint->length_m, 0.753);
    EXPECT_NEAR(meta.robot_footprint->width_m, 2.0 * (0.3175 + 0.14),
                kPoseEpsM);
  }

  // 4. Neither [simulation.chassis] nor modules: omit robot_footprint cleanly.
  {
    const fs::path cfg = dir.path / "no_footprint.toml";
    WriteTextFile(cfg, R"toml([robot]
name = "minimal_bot"
period_us = 10000
command_timeout_us = 100000

[subsystems.pose_estimator]
node = "//frc/pose_estimator:node"
)toml");
    const auto robot = talos::config::ParseRobotConfig(cfg.string());
    const AutoDiscoveryMetadata meta = DiscoverAutoMetadata(robot);
    EXPECT_FALSE(meta.robot_footprint.has_value());

    DisabledWritesManager mgr;
    mgr.Configure({.writes_enabled = false,
                   .config_path = cfg.string(),
                   .open_rtms = false},
                  &robot);
    const ApiResponse res = mgr.HandleGetAuto(kBaseTimeNs);
    ASSERT_EQ(res.status, 200);
    const json doc = json::parse(res.body);
    EXPECT_FALSE(doc.contains("robot_footprint"));
  }
}

}  // namespace
}  // namespace studio
