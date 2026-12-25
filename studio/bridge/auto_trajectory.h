#pragma once

// Autonomous routine metadata discovery and planned trajectory/waypoint
// sampling for Studio's GET /api/auto endpoint (REQ-SAFE-35, REQ-SAFE-49).
//
// Parses field geometry, start-pose tolerances, named poses, routine steps,
// spatial paths (.path.json), and Choreo trajectories (.traj) from RobotConfig
// once during DisabledWritesManager::Configure() so GET /api/auto serves
// precomputed Blue-alliance trajectories without disk I/O or planning work.

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace studio {

inline constexpr double kDefaultAutoFieldLengthM = 16.0;
inline constexpr double kDefaultAutoFieldWidthM = 8.0;
inline constexpr double kDefaultStartPoseToleranceM = 0.5;
inline constexpr double kDefaultStartHeadingToleranceRad = 0.35;
inline constexpr std::size_t kMaxAutoTrajectoryPoints = 200;

struct AutoStartPose {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
};

struct AutoFieldMetadata {
  double length_m{kDefaultAutoFieldLengthM};
  double width_m{kDefaultAutoFieldWidthM};
  std::string alliance_flip{"rotate"};
};

// Bumper-inclusive chassis footprint in robot-body frame (+X forward, +Y left).
struct RobotFootprint {
  double length_m{0.0};
  double width_m{0.0};
};

struct AutoStepEntry {
  int index{0};
  std::string raw;
  // One of: "drive", "path", "action", "wait", "other".
  std::string kind{"other"};
  std::string label;
  std::optional<std::string> target_name;
  std::optional<AutoStartPose> target_pose;
  std::optional<double> estimated_duration_s;
};

struct AutoWaypointEntry {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
  std::string label;
  // One of: "start", "waypoint", "event", "goal".
  std::string kind{"waypoint"};
  // -1 for the routine's configured start_pose; >= 0 for step-derived markers.
  int step_index{-1};
};

struct AutoTrajectoryPoint {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
  double t_s{0.0};
};

struct AutoRoutineEntry {
  int index{0};
  std::string name;
  std::optional<AutoStartPose> start_pose;
  double start_pose_tolerance_m{kDefaultStartPoseToleranceM};
  double start_heading_tolerance_rad{kDefaultStartHeadingToleranceRad};
  double estimated_duration_s{0.0};
  std::vector<AutoStepEntry> steps;
  std::vector<AutoWaypointEntry> waypoints;
  std::vector<AutoTrajectoryPoint> trajectory;
};

struct AutoDiscoveryMetadata {
  AutoFieldMetadata field;
  std::optional<RobotFootprint> robot_footprint;
  double start_pose_tolerance_m{kDefaultStartPoseToleranceM};
  double start_heading_tolerance_rad{kDefaultStartHeadingToleranceRad};
  std::vector<AutoRoutineEntry> routines;
  int default_routine_index{0};
};

// Extracts enriched autonomous metadata, steps, waypoints, and bounded
// Blue-alliance planned trajectories from `robot`. Never throws; malformed
// trajectory files or unrecognized step strings degrade cleanly so GET
// /api/auto remains available.
AutoDiscoveryMetadata DiscoverAutoMetadata(
    const talos::config::RobotConfig& robot);

}  // namespace studio
