#pragma once

// Public configuration, input, output, and predicted-horizon types for
// `MpccController`. Shared with `mpcc_config_builder.h` and `mpcc_rollout.h`
// without pulling in Eigen solver internals.

#include <array>
#include <optional>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

// Prediction horizon steps (N * dt_s lookahead; default 20 * 0.05 = 1.0 s).
inline constexpr int kMpccHorizon = 20;

// Hard upper bound on MpccConfig::max_iterations to guarantee bounded per-tick
// worst-case compute time inside control loops (REQ-RT-07).
inline constexpr int kMaxMpccIterations = 100;

// Upper bounds on opt-in dead-time and velocity-lag compensation constants (s).
inline constexpr double kMaxMpccDelayCompensationS = 0.5;
inline constexpr double kMaxMpccVelocityLagCompensationS = 0.5;

// Configuration for MpccController. Validated by the constructor, which throws
// std::invalid_argument naming any invalid field.
struct MpccConfig {
  double dt_s = 0.05;
  double max_linear_mps = 3.0;
  double max_linear_accel_mps2 = 4.0;
  double max_angular_radps = 3.0;
  double max_angular_accel_radps2 = 6.0;
  double position_tolerance_m = 0.10;
  double yaw_tolerance_rad = 0.05;
  double end_speed_tolerance_mps = 0.10;
  double end_omega_tolerance_radps = 0.15;
  double contour_weight = 40.0;
  double lag_weight = 60.0;
  double heading_weight = 20.0;
  double progress_weight = 15.0;
  double accel_weight = 0.25;
  double angular_accel_weight = 0.25;
  double progress_rate_weight = 0.10;
  double terminal_position_weight = 120.0;
  double terminal_heading_weight = 60.0;
  double terminal_velocity_weight = 25.0;
  double corridor_slack_weight = 250.0;
  double obstacle_slack_weight = 400.0;
  double obstacle_margin_m = 0.05;
  double admm_rho = 10.0;
  int max_iterations = 30;  // validated in [1, kMaxMpccIterations]
  double primal_tolerance = 3e-3;
  double dual_tolerance = 3e-3;
  // Maximum integration step (s) applied to `cmd_dt_s` inside `step()`. A
  // stalled caller passing `cmd_dt_s > max_step_s` is clamped to `max_step_s`
  // so one delayed tick never integrates an unbounded velocity jump. Validated
  // finite in (0, 1.0].
  double max_step_s = 0.1;
  // How far the drivetrain's velocity may trail the command, as seconds of the
  // stage acceleration limit. The plan starts from the last command, kept
  // within this window of the measurement.
  double velocity_lag_s = 0.06;
  // Opt-in pure dead-time transport delay compensation (s), validated in
  // [0.0, kMaxMpccDelayCompensationS]. 0.0 disables state prediction
  // (bit-identical to uncompensated behavior).
  double delay_compensation_s = 0.0;
  // Opt-in first-order drivetrain velocity lag compensation time constant (s),
  // validated in [0.0, kMaxMpccVelocityLagCompensationS]. 0.0 disables lead
  // feedforward (bit-identical to uncompensated behavior).
  double velocity_lag_compensation_s = 0.0;
  double fallback_contour_gain = 2.0;
  double fallback_heading_gain = 2.0;

  // Additional safety scale in (0, 1] applied on top of
  // `dynamics->traction_margin` inside the per-wheel RTI-ADMM friction circle
  // (default 0.90 leaves 10% headroom for carpet/tire variation; set 1.0 for
  // exact 1:1 limit studies).
  double dynamics_margin = 0.90;

  // Optional non-negative penalty on wheel-force imbalance sum_i ||f_i -
  // f_mean||^2 (scaled by 1/(m/M)^2 to match `accel_weight`). Default 0.0 lets
  // the solver shift force freely to loaded wheels under weight transfer.
  double wheel_force_balance_weight = 0.0;

  // Optional 1:1 swerve dynamic model. When set, solves the bounded-iteration
  // convex per-wheel-force RTI-ADMM (`Disk ∩ Strip`) across the horizon and
  // caps speeds to the tighter of config and dynamic limits.
  std::optional<SwerveDynamicModel> dynamics;
};

// Convenience input bundle for MpccController::step().
struct MpccInput {
  talos::geometry::SE2<double> measured_pose;
  double measured_vx_mps = 0.0;
  double measured_vy_mps = 0.0;
  double measured_omega_radps = 0.0;
  double cmd_dt_s = 0.02;
  SpeedsFrame output_frame = SpeedsFrame::kField;
  // Frame of measured_vx_mps / measured_vy_mps (default field frame, matching
  // TrajectorySample and PhysicsSimBackend::truth(); pass SpeedsFrame::kRobot
  // if supplying robot-relative chassis velocity).
  SpeedsFrame measured_frame = SpeedsFrame::kField;
  // Measured battery bus voltage in Volts; <= 0 uses battery model resting /
  // sagged prediction when `config.dynamics` is set.
  double supply_voltage_v = 0.0;
  // What the robot can accelerate at now without tipping, which on a robot with
  // an arm changes as it moves; <= 0 leaves only the config's and path's
  // limits.
  double max_linear_accel_mps2 = 0.0;
};

// Result of one MpccController::step() call.
//
// Convergence and fallback contract:
// - `primal_residual` and `dual_residual` are dimensionless normalized
//   infinity-norm ADMM ratios:
//     `primal_residual = r_prim / (1 + norm_prim)`
//     `dual_residual   = r_dual / (1 + norm_dual)`
//   in the exact same units as `primal_tolerance` and `dual_tolerance`.
// - If bounded-iteration ADMM reaches `max_iterations` first,
//   `iteration_cap_hit` is true and the returned command still uses the
//   projected feasible iterate `z_u[0]` (`used_fallback = false`).
// - `used_fallback` is true only on invalid/non-finite inputs, an empty path,
//   or numerical breakdown (Cholesky failure / non-finite iterate), in which
//   case residuals are `+inf` and the controller falls back deterministically.
struct MpccOutput {
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  double progress_s_m = 0.0;
  double contour_error_m = 0.0;  // signed lateral error (left of path is +)
  double lag_error_m = 0.0;      // signed longitudinal error along tangent
  double heading_error_rad =
      0.0;  // reference minus measured, wrapped (-pi, pi]
  bool finished = false;
  bool used_fallback = false;
  int iterations = 0;
  double primal_residual = 0.0;
  double dual_residual = 0.0;
  bool iteration_cap_hit = false;

  ChassisSpeeds speeds() const noexcept {
    return {vx_mps, vy_mps, omega_radps};
  }
};

// One stage of the feasible predicted horizon computed by `step()`.
// Stages `0..kMpccHorizon` carry rolled-out states `x_k`; stages
// `0..kMpccHorizon-1` carry feasible controls and frozen per-wheel bounds.
struct MpccPredictedStep {
  double x_m = 0.0;
  double y_m = 0.0;
  double heading_rad = 0.0;
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  double s_m = 0.0;
  double ax_field_mps2 = 0.0;
  double ay_field_mps2 = 0.0;
  double alpha_radps2 = 0.0;
  double vs_mps = 0.0;
  std::array<WheelForce2D, SwerveDynamicModel::kMaxModules> wheel_forces{};
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_max_radius_n{};
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_min_long_n{};
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_max_long_n{};
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_dir_x{};
  std::array<double, SwerveDynamicModel::kMaxModules> wheel_dir_y{};
  double supply_voltage_v = 0.0;
};

}  // namespace frc::trajectory
