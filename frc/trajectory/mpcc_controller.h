#pragma once

// Online Holonomic Model Predictive Contouring Controller (MPCC) solved via
// Single-Factorization Riccati-ADMM (README.md).
//
// Strictly fixed-size (Eigen fixed matrices, zero heap allocations per tick),
// unconditionally feasible via exact closed-form proximal operators for soft
// corridor and soft circular-obstacle half-spaces:
// - When `config.dynamics` is unset: fast 4-input field-acceleration
//   bounded-iteration Riccati-ADMM (`u = [ax, ay, alpha, v_s]`).
// - When `config.dynamics` is set (the acceleration limits below still hold):
//   bounded-iteration convex per-wheel-force
//   Real-Time Iteration (RTI) TV-LQR Riccati-ADMM (`u = [f_0x, f_0y, ...,
//   f_3x, f_3y, v_s]`, internally normalized by static wheel normal force
//   `mass_kg * g / module_count`) with per-stage frozen `Disk ∩ Strip`
//   projection (`ProjectDiskIntersectStrip`), quasi-static `cg_height_m` weight
//   transfer, and battery sag modeling.

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

namespace detail {
struct AdmmSolveStats;
}  // namespace detail

// Prediction horizon steps (N * dt_s lookahead; default 20 * 0.05 = 1.0 s).
inline constexpr int kMpccHorizon = 20;

// Hard upper bound on MpccConfig::max_iterations to guarantee bounded per-tick
// worst-case compute time inside control loops (REQ-RT-07).
inline constexpr int kMaxMpccIterations = 100;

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
  // within this window of the measurement: starting from the measurement alone
  // would lose the part of every planned acceleration the drivetrain still lags
  // by, and an unbounded command would wind up while the robot is held or
  // shoved.
  double velocity_lag_s = 0.06;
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
};

// Result of one MpccController::step() call.
//
// Convergence and fallback contract:
// - `primal_residual` and `dual_residual` are dimensionless normalized
//   infinity-norm ADMM ratios:
//     `primal_residual = r_prim / (1 + norm_prim)`
//     `dual_residual   = r_dual / (1 + norm_dual)`
//   evaluated in O(1) solver coordinates (local position/progress error in m,
//   velocity/progress rate in m/s, yaw rate in rad/s, scalar accelerations in
//   m/s^2 and rad/s^2, and dynamic wheel forces as dimensionless g-fractions
//   `f / (mass_kg * g / module_count)`), with dual scale `norm_dual =
//   max(||M y||_inf, ||Q x + q||_inf, ||R u + r||_inf)`. Both residuals are in
//   the exact same dimensionless units as `primal_tolerance` and
//   `dual_tolerance`, so convergence is directly
//   `primal_residual <= primal_tolerance && dual_residual <= dual_tolerance`.
// - If bounded-iteration ADMM reaches `max_iterations` first,
//   `iteration_cap_hit` is true and `primal_residual`/`dual_residual` record
//   the final normalized residuals; the returned command still uses the
//   projected feasible iterate `z_u[0]` (`used_fallback = false`), which
//   satisfies the linearized stage-0 dynamics/force bounds even though the
//   truncated iterate may be suboptimal relative to the converged QP solution.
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

  // Interior `stop = true` waypoint capture thresholds shared with
  // `frc::autonomous::RoutineRunner` so stop dwells intercept interior stops
  // before MPCC releases its internal stop latch.
  static constexpr double kStopReleaseRadius_m = 0.06;
  static constexpr double kStopReleaseSpeed_mps = 0.35;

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
                  const talos::geometry::SE2<double>& measured_pose,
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
  using ControlMat = Eigen::Matrix<double, kNu, kNu>;

  using DynControlVec = Eigen::Matrix<double, kDynNu, 1>;
  using DynInputMat = Eigen::Matrix<double, kNx, kDynNu>;
  using DynControlMat = Eigen::Matrix<double, kDynNu, kDynNu>;
  using WheelForceVec = Eigen::Matrix<double, kDynNu - 1, 1>;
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

  template <int Nu>
  struct ControlBuffers {
    using Vec = Eigen::Matrix<double, Nu, 1>;
    using Gain = Eigen::Matrix<double, Nu, kNx>;
    using Mat = Eigen::Matrix<double, Nu, Nu>;
    std::array<Vec, kN> r_vec{}, u{}, z_u{}, y_u{}, z_u_prev{}, d_ff{};
    std::array<Vec, kN> warm_u{}, warm_y_u{};
    std::array<Gain, kN> k_gain{};
    std::array<Mat, kN> h_inv{};
  };

  using AdmmControlVariant =
      std::variant<ControlBuffers<kNu>, ControlBuffers<kDynNu>>;

  // Fixed-size pre-allocated solver scratch buffers (0 heap allocations).
  struct Workspace {
    std::array<SpatialSample, kN + 1> refs{};
    std::array<double, kN + 1> s_bar{}, ws_px{}, ws_py{};
    std::array<StageConstraint, kN + 1> stage{};
    std::array<StateMat, kN + 1> q_mat{};
    std::array<StateVec, kN + 1> q_vec{};
    std::array<StateMat, kN> a_cl_t{};
    std::array<StateVec, kN + 1> x{}, z_x{}, y_x{}, z_x_prev{};
    // Inline union for scalar (4-input) or dynamic (9-input) ADMM buffers.
    AdmmControlVariant ctrl{std::in_place_type<ControlBuffers<kNu>>};
    std::array<DynStageConstraint, kN> dyn_stage{};
    std::array<DynInputMat, kN> dyn_b{};
  };

  StateMat StageRhoXMat(int k) const noexcept;
  StateVec ApplyStageRhoX(int k, const StateVec& v) const noexcept;
  // Moves normalized wheel forces the least distance that brings the chassis
  // acceleration inside a_max_mps2 and max_angular_accel_radps2.
  void LimitChassisAccel(double a_max_mps2, WheelForceVec& u) const noexcept;
  void ProjectStates(const StateVec& x0, double s0, double active_end_s,
                     double w_max_global, double& r_prim, double& r_dual,
                     double& norm_prim, double& norm_dual,
                     bool& nonfinite) noexcept;
  template <int Nu, typename GetBMat, typename ProjectControl>
  bool RunRiccatiAdmm(const StateVec& x0, double s0, double active_end_s,
                      double w_max_global,
                      const Eigen::Matrix<double, Nu, Nu>& r_mat,
                      const Eigen::Matrix<double, Nu, 1>& rho_u_vec,
                      ControlBuffers<Nu>& ctrl, const GetBMat& b_mat,
                      const ProjectControl& project_control,
                      detail::AdmmSolveStats& stats) noexcept;
  bool SolveDynamicAdmm(const StateVec& x0, double s0, double active_end_s,
                        double myaw, double vx_f, double vy_f,
                        double measured_omega_radps, double w_max_global,
                        double supply_voltage_v,
                        detail::AdmmSolveStats& stats) noexcept;
  bool SolveScalarAdmm(const StateVec& x0, double s0, double active_end_s,
                       double w_max_global,
                       detail::AdmmSolveStats& stats) noexcept;

  MpccConfig config_;
  StateMat a_dyn_ = StateMat::Identity();
  InputMat b_dyn_ = InputMat::Zero();
  ControlMat scalar_r_mat_ = ControlMat::Zero();

  // Precomputed constant dynamic-mode matrices in normalized wheel-force
  // coordinates (`u_scaled = f / force_scale_n_`, populated in constructor).
  WrenchToAccelMat w_body_scaled_ = WrenchToAccelMat::Zero();
  // Minimum-norm wheel forces for a chassis acceleration.
  Eigen::Matrix<double, kDynNu - 1, 3> accel_to_wheels_ =
      Eigen::Matrix<double, kDynNu - 1, 3>::Zero();
  DynControlMat dyn_r_mat_ = DynControlMat::Zero();
  double force_scale_n_ = 147.09975;

  // Field-frame velocity of the last command (see MpccConfig::velocity_lag_s).
  std::optional<ChassisSpeeds> last_command_;
  double s_hint_ = 0.0;
  std::size_t stop_index_ = 0;
  bool has_warm_start_ = false;
  bool has_predicted_horizon_ = false;
  std::uint64_t last_path_id_ = 0;
  std::array<StateVec, kN + 1> warm_x_{};
  std::array<StateVec, kN + 1> warm_y_x_{};
  std::array<double, kN> warm_ax_b_{};
  std::array<double, kN> warm_ay_b_{};
  std::array<MpccPredictedStep, kN + 1> predicted_horizon_{};
  Workspace ws_{};
};

}  // namespace frc::trajectory
