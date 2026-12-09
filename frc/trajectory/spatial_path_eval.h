#pragma once

// Offline/preview physics evaluation of a `SpatialPath` against a
// `SwerveDynamicModel` (including quasi-static `cg_height_m` weight transfer,
// motor stator/supply/voltage limits, and battery sag) so Studio tooling and
// unit tests see the exact C++ physics the robot drives.

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"

namespace frc::trajectory {

// Evaluated dynamics sample along a SpatialPath.
struct SpatialEvalSample {
  double s_m = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double heading_rad = 0.0;
  double curvature_radpm = 0.0;
  double speed_mps = 0.0;
  double speed_limit_mps = 0.0;
  // Per-wheel tire grip utilization ||f_i|| / (mu * N_i) (FL, FR, RL, RR;
  // unused module slots are 0.0; 0.0 when traction_coefficient <= 0).
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_grip{};
  // Per-module robot-frame steering angle (rad, CCW+ from +X forward) and
  // wheel ground speed (m/s) for FL, FR, RL, RR. At exact rest (start/stop),
  // steering angle follows the limiting kinematic departure/arrival direction.
  std::array<double, SwerveDynamicModel::kMaxModules> module_angles_rad{};
  std::array<double, SwerveDynamicModel::kMaxModules> module_speeds_mps{};
  double voltage_v = 0.0;
  double t_s = 0.0;
  double accel_mps2 = 0.0;
  double omega_radps = 0.0;
};

// Evaluated minimum clearance to one circular obstacle along the path.
struct SpatialEvalObstacle {
  std::string name;
  double min_clearance_m = 0.0;
  bool collided = false;
};

// Evaluated field pose, trigger time, and action of one spatial event marker.
struct SpatialEvalMarker {
  std::string name;
  double s_m = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double t_s = 0.0;
  std::string action;
};

// Complete physics evaluation summary for a SpatialPath.
struct SpatialPathEvaluation {
  double duration_s = 0.0;
  double total_length_m = 0.0;
  double max_requested_speed_mps = 0.0;
  double max_actual_speed_mps = 0.0;
  double max_wheel_grip = 0.0;
  std::size_t clamped_samples = 0;
  std::vector<SpatialEvalSample> samples;
  std::vector<SpatialEvalObstacle> obstacles;
  std::vector<SpatialEvalMarker> markers;
};

// Evaluates `path` under `model` (solving a forward-backward dynamically
// feasible speed profile with quasi-static `cg_height_m` load transfer and
// battery sag at `supply_voltage_v`, <= 0 using resting battery voltage).
// Allocates; intended for offline preview, Studio evaluation, and tests.
SpatialPathEvaluation EvaluateSpatialPath(const SpatialPath& path,
                                          const SwerveDynamicModel& model,
                                          double supply_voltage_v = 0.0);

}  // namespace frc::trajectory
