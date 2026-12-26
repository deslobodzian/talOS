#pragma once

// Online Holonomic Model Predictive Contouring Controller (MPCC) solved via
// Single-Factorization Riccati-ADMM (README.md).
//
// Strictly fixed-size (Eigen fixed matrices, zero heap allocations per tick),
// unconditionally feasible via exact closed-form proximal operators for soft
// corridor and soft circular-obstacle half-spaces:
// - When `config.dynamics` is unset: fast 4-input field-acceleration
//   bounded-iteration Riccati-ADMM (`u = [ax, ay, alpha, v_s]`).
// - When `config.dynamics` is set (the acceleration limits still hold):
//   bounded-iteration convex per-wheel-force RTI TV-LQR Riccati-ADMM with
//   per-stage frozen `Disk ∩ Strip` projection, quasi-static `cg_height_m`
//   weight transfer, and battery sag modeling.

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_types.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

namespace detail {
struct AdmmSolveStats;
}  // namespace detail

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

  // Clears warm-start horizon, dual variables, command history, predicted
  // horizon, and progress projection hint. 0 allocations.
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
                  double supply_voltage_v = 0.0,
                  double max_linear_accel_mps2 = 0.0) noexcept;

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
  // Covers up to 0.64 s at 100 Hz (> kMaxMpccDelayCompensationS) with 0 allocs.
  static constexpr std::size_t kCommandHistoryCapacity = 64;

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
    double corridor_left_m = 0.25;
    double corridor_right_m = 0.25;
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

  struct CommandHistoryEntry {
    double dt_s = 0.0;
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double omega_radps = 0.0;
  };

  struct PredictedKinematicState {
    double x_m = 0.0;
    double y_m = 0.0;
    double yaw_rad = 0.0;
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double omega_radps = 0.0;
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

  PredictedKinematicState PredictDelayedState(
      const PredictedKinematicState& measured, double max_linear_accel_mps2,
      double max_angular_accel_radps2) const noexcept;
  void RecordCommandHistory(double dt_s, double vx_mps, double vy_mps,
                            double omega_radps) noexcept;
  void ClearCommandHistory() noexcept;
  void ApplyLeadFeedforward(double vx_0, double vy_0, double omega_0,
                            double ax0, double ay0, double alpha0,
                            double step_dt_s, double v_max_0,
                            double w_max_global, ChassisSpeeds& out_plan,
                            ChassisSpeeds& out_cmd) const noexcept;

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

  // Field-frame velocity of the last un-leaded planned command
  // (see MpccConfig::velocity_lag_s).
  std::optional<ChassisSpeeds> last_command_;
  // Fixed-size ring buffer of recent emitted field-frame commands for opt-in
  // dead-time transport delay prediction (0 heap allocations, REQ-RT-06).
  std::array<CommandHistoryEntry, kCommandHistoryCapacity> cmd_history_{};
  std::size_t cmd_history_head_ = 0;
  std::size_t cmd_history_count_ = 0;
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
