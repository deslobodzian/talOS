#pragma once

// Online Holonomic Model Predictive Contouring Controller (MPCC) solved via
// Single-Factorization Riccati-ADMM (README.md).
//
// Strictly fixed-size (Eigen fixed matrices, zero heap allocations per tick),
// unconditionally feasible via exact proximal operators for soft corridor and
// soft circular-obstacle half-spaces:
// - When `config.dynamics` is unset: fast 4-input field-acceleration
//   Riccati-ADMM (`u = [ax, ay, alpha, v_s]`).
// - When `config.dynamics` is set: exact convex per-wheel-force Real-Time
//   Iteration (RTI) TV-LQR Riccati-ADMM (`u = [f_0x, f_0y, ..., f_3x, f_3y,
//   v_s]`) with per-stage frozen `Disk ∩ Strip` projection
//   (`ProjectDiskIntersectStrip`), quasi-static `cg_height_m` weight transfer,
//   and battery sag modeling.

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <optional>
#include <span>

#include "talOS/geometry/se2.h"
#include "talOS/trajectory/holonomic_follower.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/swerve_dynamics.h"

namespace talos::trajectory {

// Prediction horizon steps (N * dt_s lookahead; default 20 * 0.05 = 1.0 s).
inline constexpr int kMpccHorizon = 20;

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
  int max_iterations = 30;
  double primal_tolerance = 1e-3;
  double dual_tolerance = 1e-3;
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

  // Optional 1:1 swerve dynamic model. When set, solves the exact convex
  // per-wheel-force RTI-ADMM (`Disk ∩ Strip`) across the horizon and caps
  // speeds to the tighter of config and dynamic limits.
  std::optional<SwerveDynamicModel> dynamics;
};

// Convenience input bundle for MpccController::step().
struct MpccInput {
  geometry::SE2<double> measured_pose;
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
};

// Result of one MpccController::step() call.
//
// Fallback contract:
// - If ADMM reaches `max_iterations` before both residuals drop below
//   `(primal_tolerance, dual_tolerance)`, `iteration_cap_hit` is true and
//   `primal_residual`/`dual_residual` record the final residuals; the returned
//   command still uses the projected feasible iterate `z_u[0]` (`used_fallback
//   = false`) because every ADMM iterate satisfies the exact dynamics/force
//   bounds.
// - `used_fallback` is true only on invalid/non-finite inputs, an empty path,
//   or numerical breakdown (Cholesky failure / non-finite iterate), in which
//   case `primal_residual` and `dual_residual` are set to `+inf` (never `0.0`,
//   so a breakdown is never indistinguishable from zero residual) and the
//   controller falls back deterministically to the closed-form contouring law
//   projected into the dynamic envelope (or zero speeds on invalid inputs).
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
// Stages `0..kMpccHorizon` carry the rolled-out states `x_k` satisfying
// `x_{k+1} = A x_k + B_k u_k` to machine precision; stages `0..kMpccHorizon-1`
// also carry the feasible controls and frozen per-wheel `Disk ∩ Strip` bounds.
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

class MpccController {
 public:
  using Config = MpccConfig;

  // Validates every field in `config` (also validates `config.dynamics` when
  // present). Throws std::invalid_argument naming the offending field.
  explicit MpccController(const MpccConfig& config = {});

  const MpccConfig& config() const noexcept { return config_; }

  // Clears warm-start horizon, dual variables, predicted horizon, and progress
  // projection hint. 0 allocations.
  void reset() noexcept;

  // Computes one MPCC control step.
  // `measured_vx_mps` and `measured_vy_mps` are interpreted in `measured_frame`
  // (default `SpeedsFrame::kField`, matching TrajectorySample and sim truth;
  // pass `SpeedsFrame::kRobot` if supplying robot-relative chassis velocity).
  // The output `(vx_mps, vy_mps, omega_radps)` is expressed in `frame`.
  // Strictly bounded, deterministic, 0 heap allocations.
  MpccOutput step(const SpatialPath& path,
                  const geometry::SE2<double>& measured_pose,
                  double measured_vx_mps, double measured_vy_mps,
                  double measured_omega_radps, double cmd_dt_s,
                  SpeedsFrame frame,
                  SpeedsFrame measured_frame = SpeedsFrame::kField,
                  double supply_voltage_v = 0.0) noexcept;

  MpccOutput step(const SpatialPath& path, const MpccInput& input) noexcept;

  // Read-only view of the feasible predicted horizon (`kMpccHorizon + 1`
  // stages) from the most recent non-fallback solve, or empty after `reset()`
  // / fallback / finished. 0 allocations.
  std::span<const MpccPredictedStep> predicted_horizon() const noexcept {
    return has_predicted_horizon_
               ? std::span<const MpccPredictedStep>(predicted_horizon_)
               : std::span<const MpccPredictedStep>{};
  }

 private:
  static constexpr int kNx = 7;
  static constexpr int kNu = 4;
  static constexpr int kDynNu =
      static_cast<int>(SwerveDynamicModel::kMaxModules) * 2 + 1;  // 9
  static constexpr int kN = kMpccHorizon;
  static constexpr int kMaxStageObstacles = 2;

  using StateVec = Eigen::Matrix<double, kNx, 1>;
  using ControlVec = Eigen::Matrix<double, kNu, 1>;
  using StateMat = Eigen::Matrix<double, kNx, kNx>;
  using InputMat = Eigen::Matrix<double, kNx, kNu>;
  using GainMat = Eigen::Matrix<double, kNu, kNx>;
  using ControlMat = Eigen::Matrix<double, kNu, kNu>;

  using DynControlVec = Eigen::Matrix<double, kDynNu, 1>;
  using DynInputMat = Eigen::Matrix<double, kNx, kDynNu>;
  using DynGainMat = Eigen::Matrix<double, kDynNu, kNx>;
  using DynControlMat = Eigen::Matrix<double, kDynNu, kDynNu>;
  using WrenchToAccelMat = Eigen::Matrix<double, 3, kDynNu - 1>;

  struct StageObstacle {
    double ax = 0.0;   // unit outward normal x
    double ay = 0.0;   // unit outward normal y
    double rhs = 0.0;  // a^T p >= rhs
  };

  struct StageConstraint {
    double ref_x = 0.0;
    double ref_y = 0.0;
    double nx = 0.0;  // unit left normal x
    double ny = 1.0;  // unit left normal y
    double corridor_m = 0.25;
    double v_max = 3.0;
    double a_max = 4.0;
    int obs_count = 0;
    std::array<StageObstacle, kMaxStageObstacles> obs{};
  };

  struct WheelStageBound {
    double ux = 1.0;
    double uy = 0.0;
    double v_long_mps = 0.0;
    double r_tire_n = 0.0;
    bool is_omni = false;
    double max_radius_n = 0.0;
    double min_long_n = 0.0;
    double max_long_n = 0.0;
  };

  struct DynStageConstraint {
    double yaw_rad = 0.0;
    double ax_b_lin = 0.0;
    double ay_b_lin = 0.0;
    double supply_v = 12.6;
    std::array<WheelStageBound, SwerveDynamicModel::kMaxModules> wheels{};
  };

  // Fixed-size pre-allocated solver scratch buffers (0 heap allocations).
  struct Workspace {
    std::array<SpatialSample, kN + 1> refs{};
    std::array<double, kN + 1> s_bar{};
    std::array<double, kN + 1> ws_px{};
    std::array<double, kN + 1> ws_py{};
    std::array<StageConstraint, kN + 1> stage{};

    std::array<StateMat, kN + 1> q_mat{};
    std::array<StateVec, kN + 1> q_vec{};
    std::array<StateMat, kN> a_cl_t{};

    // Shared ADMM state primal, consensus, and scaled dual trajectories.
    std::array<StateVec, kN + 1> x{};
    std::array<StateVec, kN + 1> z_x{};
    std::array<StateVec, kN + 1> y_x{};
    std::array<StateVec, kN + 1> z_x_prev{};

    // Scalar 4-input solver buffers (used when !config.dynamics).
    std::array<ControlMat, kN> r_mat{};
    std::array<ControlVec, kN> r_vec{};
    std::array<GainMat, kN> k_gain{};
    std::array<ControlMat, kN> h_inv{};
    std::array<ControlVec, kN> u{};
    std::array<ControlVec, kN> z_u{};
    std::array<ControlVec, kN> y_u{};
    std::array<ControlVec, kN> z_u_prev{};
    std::array<ControlVec, kN> d_ff{};

    // Dynamic 9-input per-wheel RTI-ADMM buffers (used when config.dynamics).
    std::array<DynStageConstraint, kN> dyn_stage{};
    std::array<DynInputMat, kN> dyn_b{};
    std::array<DynControlVec, kN> dyn_r_vec{};
    std::array<DynGainMat, kN> dyn_k_gain{};
    std::array<DynControlMat, kN> dyn_h_inv{};
    std::array<DynControlVec, kN> dyn_u{};
    std::array<DynControlVec, kN> dyn_z_u{};
    std::array<DynControlVec, kN> dyn_y_u{};
    std::array<DynControlVec, kN> dyn_z_u_prev{};
    std::array<DynControlVec, kN> dyn_d_ff{};
  };

  MpccConfig config_;
  StateMat a_dyn_ = StateMat::Identity();
  InputMat b_dyn_ = InputMat::Zero();

  // Precomputed constant dynamic-mode matrices (populated in constructor).
  WrenchToAccelMat w_body_ = WrenchToAccelMat::Zero();
  DynControlMat dyn_r_mat_ = DynControlMat::Zero();
  double force_scale_kg_ = 15.0;

  double s_hint_ = 0.0;
  std::size_t stop_index_ = 0;
  bool has_warm_start_ = false;
  bool has_predicted_horizon_ = false;
  const SpatialSample* last_path_data_ = nullptr;
  std::size_t last_path_size_ = 0;
  double last_path_length_ = 0.0;
  std::array<StateVec, kN + 1> warm_x_{};
  std::array<ControlVec, kN> warm_u_{};
  std::array<StateVec, kN + 1> warm_y_x_{};
  std::array<ControlVec, kN> warm_y_u_{};
  std::array<DynControlVec, kN> warm_dyn_u_{};
  std::array<DynControlVec, kN> warm_dyn_y_u_{};
  std::array<double, kN> warm_ax_b_{};
  std::array<double, kN> warm_ay_b_{};
  std::array<MpccPredictedStep, kN + 1> predicted_horizon_{};
  Workspace ws_{};
};

}  // namespace talos::trajectory
