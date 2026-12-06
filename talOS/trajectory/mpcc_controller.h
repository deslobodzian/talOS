#pragma once

// Online Holonomic Model Predictive Contouring Controller (MPCC) solved via
// Single-Factorization Riccati-ADMM (README.md).
//
// Strictly fixed-size (Eigen fixed matrices, zero heap allocations per tick),
// unconditionally feasible via exact proximal operators for soft corridor and
// soft circular-obstacle half-spaces, with optional 1:1 SwerveDynamicModel
// feasibility projection across the prediction horizon.

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <optional>

#include "talOS/geometry/se2.h"
#include "talOS/trajectory/holonomic_follower.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/swerve_dynamics.h"

namespace talos::trajectory {

// Prediction horizon steps (N * dt_s lookahead; default 20 * 0.05 = 1.0 s).
inline constexpr int kMpccHorizon = 20;

// Configuration for MpccController. Every numeric field must be finite and
// positive (validated by the constructor, which throws std::invalid_argument
// naming the offending field).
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

  // Optional 1:1 swerve dynamic model. When set, replaces the scalar
  // acceleration disk with per-stage
  // SwerveDynamicModel::ProjectAccelerationField and caps speeds to the tighter
  // of config and dynamic limits.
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

  ChassisSpeeds speeds() const noexcept {
    return {vx_mps, vy_mps, omega_radps};
  }
};

class MpccController {
 public:
  using Config = MpccConfig;

  // Validates every field in `config` (finite and positive; also validates
  // `config.dynamics` when present). Throws std::invalid_argument naming the
  // offending field.
  explicit MpccController(const MpccConfig& config = {});

  const MpccConfig& config() const noexcept { return config_; }

  // Clears warm-start horizon, dual variables, and progress projection hint.
  // 0 allocations.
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

 private:
  static constexpr int kNx = 7;
  static constexpr int kNu = 4;
  static constexpr int kN = kMpccHorizon;
  static constexpr int kMaxStageObstacles = 2;

  using StateVec = Eigen::Matrix<double, kNx, 1>;
  using ControlVec = Eigen::Matrix<double, kNu, 1>;
  using StateMat = Eigen::Matrix<double, kNx, kNx>;
  using InputMat = Eigen::Matrix<double, kNx, kNu>;
  using GainMat = Eigen::Matrix<double, kNu, kNx>;
  using ControlMat = Eigen::Matrix<double, kNu, kNu>;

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

  // Fixed-size pre-allocated solver scratch & warm-start buffers.
  struct Workspace {
    std::array<SpatialSample, kN + 1> refs{};
    std::array<double, kN + 1> s_bar{};
    std::array<double, kN + 1> ws_px{};
    std::array<double, kN + 1> ws_py{};
    std::array<StageConstraint, kN + 1> stage{};

    std::array<StateMat, kN + 1> q_mat{};
    std::array<StateVec, kN + 1> q_vec{};
    std::array<ControlMat, kN> r_mat{};
    std::array<ControlVec, kN> r_vec{};

    // Pre-factored Riccati quantities (computed ONCE per tick).
    std::array<GainMat, kN> k_gain{};
    std::array<ControlMat, kN> h_inv{};
    std::array<StateMat, kN> a_cl_t{};

    // ADMM primal, consensus, and scaled dual trajectories.
    std::array<StateVec, kN + 1> x{};
    std::array<ControlVec, kN> u{};
    std::array<StateVec, kN + 1> z_x{};
    std::array<ControlVec, kN> z_u{};
    std::array<StateVec, kN + 1> y_x{};
    std::array<ControlVec, kN> y_u{};
    std::array<StateVec, kN + 1> z_x_prev{};
    std::array<ControlVec, kN> z_u_prev{};
    std::array<ControlVec, kN> d_ff{};
  };

  MpccConfig config_;
  StateMat a_dyn_ = StateMat::Identity();
  InputMat b_dyn_ = InputMat::Zero();

  double s_hint_ = 0.0;
  std::size_t stop_index_ = 0;
  bool has_warm_start_ = false;
  const SpatialSample* last_path_data_ = nullptr;
  std::size_t last_path_size_ = 0;
  double last_path_length_ = 0.0;
  std::array<StateVec, kN + 1> warm_x_{};
  std::array<ControlVec, kN> warm_u_{};
  std::array<StateVec, kN + 1> warm_y_x_{};
  std::array<ControlVec, kN> warm_y_u_{};
  Workspace ws_{};
};

}  // namespace talos::trajectory
