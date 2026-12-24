#pragma once

// Pure closed-loop rollout of `MpccController` against a configurable plant
// combining pure transport dead-time delay and first-order velocity lag.
// Zero `talOS/node` dependency; intended for offline preview (Studio auto
// builder), path optimization, and deterministic regression tests.

#include <vector>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_types.h"
#include "frc/trajectory/spatial_path.h"

namespace frc::trajectory {

inline constexpr double kDefaultRolloutCmdDtS = 0.02;
inline constexpr int kDefaultRolloutMaxTicks = 1500;
inline constexpr int kMaxRolloutTicks = 20000;
inline constexpr double kMaxRolloutDelayS = 1.0;
inline constexpr double kMaxRolloutVelocityLagS = 2.0;

// Optional field-frame pose perturbation applied on top of
// `path.initial_pose()`.
struct PoseOffset2d {
  double dx_m = 0.0;
  double dy_m = 0.0;
  double dyaw_rad = 0.0;
};

// Plant and rollout simulation parameters for `RolloutMpcc`.
struct MpccRolloutOptions {
  // Controller execution period (s); must be finite and positive.
  double cmd_dt_s = kDefaultRolloutCmdDtS;
  // Upper bound on control ticks (`[1, kMaxRolloutTicks]`).
  int max_ticks = kDefaultRolloutMaxTicks;
  // Pure dead-time transport delay (s) in the command pipeline
  // (`[0.0, kMaxRolloutDelayS]`).
  double delay_s = 0.0;
  // First-order velocity lag time constant (s): `alpha = 1 - exp(-dt / tau)`
  // (`[0.0, kMaxRolloutVelocityLagS]`; `0.0` disables lag after any delay).
  double velocity_lag_s = 0.0;
  // Optional initial pose perturbation relative to `path.initial_pose()`.
  PoseOffset2d initial_pose_offset{};
  // Optional measured battery bus voltage in Volts; <= 0 uses battery model.
  double supply_voltage_v = 0.0;
  // Frame used for `MpccController::step()` velocity inputs and outputs.
  SpeedsFrame frame = SpeedsFrame::kField;
};

// Per-tick field-frame state and tracking telemetry from `RolloutMpcc`.
struct MpccRolloutSample {
  double t_s = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double heading_rad = 0.0;
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  double progress_s_m = 0.0;
  double contour_error_m = 0.0;
  double heading_error_rad = 0.0;
};

// Structured summary and trajectory of a closed-loop MPCC rollout.
struct MpccRolloutResult {
  std::vector<MpccRolloutSample> samples;
  double duration_s = 0.0;
  bool finished = false;
  bool any_fallback = false;
  double max_abs_contour_m = 0.0;
  int ticks = 0;
  double max_abs_heading_error_rad = 0.0;
  double max_linear_speed_mps = 0.0;
  double final_pos_err_m = 0.0;
  double final_yaw_err_rad = 0.0;
  int cap_hit_ticks = 0;
};

// Steps real `MpccController(config)` against a bounded closed-loop plant with
// pure dead-time delay `options.delay_s` and first-order velocity lag
// `options.velocity_lag_s`. Throws `std::invalid_argument` on invalid `config`
// or `options`. Returns an empty unfinished result when `path.empty()`.
MpccRolloutResult RolloutMpcc(const SpatialPath& path, const MpccConfig& config,
                              const MpccRolloutOptions& options = {});

}  // namespace frc::trajectory
