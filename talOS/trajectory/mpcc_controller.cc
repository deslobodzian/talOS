#include "talOS/trajectory/mpcc_controller.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include "talOS/geometry/se2.h"
#include "talOS/trajectory/holonomic_follower.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/swerve_dynamics.h"
#include "talOS/trajectory/trajectory.h"

namespace talos::trajectory {
namespace {

constexpr double kMaxHeadingSlopeRadpm = 10.0;
constexpr double kEndSnapEps_m = 0.02;
constexpr double kStopReleaseRadius_m = 0.06;
constexpr double kStopReleaseSpeed_mps = 0.35;
constexpr double kObstacleInfluencePad_m = 0.70;
constexpr double kOmniPatchSpeedThresholdMps = 0.05;

void RequirePositive(double value, const char* name) {
  if (!(std::isfinite(value) && value > 0.0)) {
    throw std::invalid_argument(std::string("MpccController: ") + name +
                                " must be finite and positive");
  }
}

void RequireNonNegative(double value, const char* name) {
  if (!(std::isfinite(value) && value >= 0.0)) {
    throw std::invalid_argument(std::string("MpccController: ") + name +
                                " must be finite and non-negative");
  }
}

void ClampDisk2D(double& x, double& y, double radius) noexcept {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(radius) ||
      radius <= 0.0) {
    x = 0.0;
    y = 0.0;
    return;
  }
  const double max_abs = std::max(std::abs(x), std::abs(y));
  if (max_abs == 0.0) return;
  const double sx = x / max_abs;
  const double sy = y / max_abs;
  const double unit_norm = std::hypot(sx, sy);  // in [1, sqrt(2)]
  const double norm = max_abs * unit_norm;
  if (!std::isfinite(norm) || norm > radius) {
    const double inv_u = 1.0 / unit_norm;
    x = (sx * inv_u) * radius;
    y = (sy * inv_u) * radius;
  }
}

inline void AccumulateMaxResidual(double& acc, double val,
                                  bool& nonfinite) noexcept {
  if (!std::isfinite(val)) {
    nonfinite = true;
    return;
  }
  if (val > acc) acc = val;
}

template <typename Derived>
void AccumulateInfNormResidual(double& acc,
                               const Eigen::MatrixBase<Derived>& vec,
                               double scale, bool& nonfinite) noexcept {
  if (!vec.allFinite() || !std::isfinite(scale)) {
    nonfinite = true;
    return;
  }
  const double val = scale * vec.template lpNorm<Eigen::Infinity>();
  AccumulateMaxResidual(acc, val, nonfinite);
}

void RotateToField(double vx_r, double vy_r, double yaw_rad, double& vx_f,
                   double& vy_f) noexcept {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  vx_f = vx_r * c - vy_r * s;
  vy_f = vx_r * s + vy_r * c;
}

void RotateToRobot(double vx_f, double vy_f, double yaw_rad, double& vx_r,
                   double& vy_r) noexcept {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  vx_r = vx_f * c + vy_f * s;
  vy_r = -vx_f * s + vy_f * c;
}

struct HalfSpace2D {
  double ax = 0.0;
  double ay = 0.0;
  double rhs = 0.0;  // feasible region: ax * x + ay * y >= rhs
  double weight = 0.0;
};

double ProxObjective2D(double x, double y, double px, double py, double rho,
                       const std::array<HalfSpace2D, 4>& hs,
                       int count) noexcept {
  const double dx = x - px;
  const double dy = y - py;
  double val = 0.5 * rho * (dx * dx + dy * dy);
  for (int i = 0; i < count; ++i) {
    const double viol = hs[i].rhs - (hs[i].ax * x + hs[i].ay * y);
    if (viol > 0.0) val += hs[i].weight * viol;
  }
  return val;
}

void ProjectOntoLine(double qx, double qy, const HalfSpace2D& line, double& ox,
                     double& oy) noexcept {
  const double delta = line.rhs - (line.ax * qx + line.ay * qy);
  ox = qx + delta * line.ax;
  oy = qy + delta * line.ay;
}

// Exact closed-form 2D proximal operator for soft corridor band + up to 2 soft
// obstacle half-spaces. Strictly convex, unconditionally feasible, 0 heap
// allocations.
void ProjectPositionSoft2D(double px, double py, double rho, double ref_x,
                           double ref_y, double nx, double ny,
                           double corridor_m, double w_corr,
                           const std::array<double, 2>& obs_ax,
                           const std::array<double, 2>& obs_ay,
                           const std::array<double, 2>& obs_rhs, int obs_count,
                           double w_obs, double& out_x,
                           double& out_y) noexcept {
  if (obs_count == 0) {
    const double e = nx * (px - ref_x) + ny * (py - ref_y);
    const double tau = w_corr / rho;
    double e_star = e;
    if (e > corridor_m) {
      e_star = std::max(corridor_m, e - tau);
    } else if (e < -corridor_m) {
      e_star = std::min(-corridor_m, e + tau);
    }
    const double shift = e_star - e;
    out_x = px + shift * nx;
    out_y = py + shift * ny;
    return;
  }

  const double n_dot_ref = nx * ref_x + ny * ref_y;
  std::array<HalfSpace2D, 4> hs{};
  hs[0] = {-nx, -ny, -(n_dot_ref + corridor_m), w_corr};
  hs[1] = {nx, ny, n_dot_ref - corridor_m, w_corr};
  for (int j = 0; j < obs_count; ++j) {
    hs[2 + j] = {obs_ax[j], obs_ay[j], obs_rhs[j], w_obs};
  }
  const int total_hs = 2 + obs_count;

  double best_x = px;
  double best_y = py;
  double best_val = ProxObjective2D(px, py, px, py, rho, hs, total_hs);

  auto try_point = [&](double cx, double cy) noexcept {
    const double v = ProxObjective2D(cx, cy, px, py, rho, hs, total_hs);
    if (v < best_val) {
      best_val = v;
      best_x = cx;
      best_y = cy;
    }
  };

  const double inv_rho = 1.0 / rho;
  const std::array<double, 3> corr_sg = {-w_corr, 0.0, w_corr};
  const int obs_combos = (obs_count == 1) ? 2 : 4;

  // 1. Interior smooth candidates (0 active kink lines).
  for (const double sc : corr_sg) {
    for (int mask = 0; mask < obs_combos; ++mask) {
      double gx = sc * nx;
      double gy = sc * ny;
      for (int j = 0; j < obs_count; ++j) {
        if ((mask & (1 << j)) != 0) {
          gx += w_obs * obs_ax[j];
          gy += w_obs * obs_ay[j];
        }
      }
      try_point(px + inv_rho * gx, py + inv_rho * gy);
    }
  }

  // 2. Single active kink line: corridor walls.
  for (int ci = 0; ci < 2; ++ci) {
    for (int mask = 0; mask < obs_combos; ++mask) {
      double gx = 0.0;
      double gy = 0.0;
      for (int j = 0; j < obs_count; ++j) {
        if ((mask & (1 << j)) != 0) {
          gx += w_obs * obs_ax[j];
          gy += w_obs * obs_ay[j];
        }
      }
      double cx = 0.0;
      double cy = 0.0;
      ProjectOntoLine(px + inv_rho * gx, py + inv_rho * gy, hs[ci], cx, cy);
      try_point(cx, cy);
    }
  }

  // 3. Single active kink line: obstacle lines.
  for (int j = 0; j < obs_count; ++j) {
    const int other_obs = 1 - j;
    const int other_combos = (obs_count == 2) ? 2 : 1;
    for (const double sc : corr_sg) {
      for (int om = 0; om < other_combos; ++om) {
        double gx = sc * nx;
        double gy = sc * ny;
        if (obs_count == 2 && om == 1) {
          gx += w_obs * obs_ax[other_obs];
          gy += w_obs * obs_ay[other_obs];
        }
        double cx = 0.0;
        double cy = 0.0;
        ProjectOntoLine(px + inv_rho * gx, py + inv_rho * gy, hs[2 + j], cx,
                        cy);
        try_point(cx, cy);
      }
    }
  }

  // 4. Pairwise intersections of non-parallel lines.
  for (int i = 0; i < total_hs; ++i) {
    for (int j = i + 1; j < total_hs; ++j) {
      if (i == 0 && j == 1) continue;
      const double det = hs[i].ax * hs[j].ay - hs[i].ay * hs[j].ax;
      if (std::abs(det) <= 1e-9) continue;
      const double ix = (hs[i].rhs * hs[j].ay - hs[i].ay * hs[j].rhs) / det;
      const double iy = (hs[i].ax * hs[j].rhs - hs[i].rhs * hs[j].ax) / det;
      try_point(ix, iy);
    }
  }

  out_x = best_x;
  out_y = best_y;
}

}  // namespace

MpccController::MpccController(const MpccConfig& config) : config_(config) {
  RequirePositive(config_.dt_s, "dt_s");
  RequirePositive(config_.max_linear_mps, "max_linear_mps");
  RequirePositive(config_.max_linear_accel_mps2, "max_linear_accel_mps2");
  RequirePositive(config_.max_angular_radps, "max_angular_radps");
  RequirePositive(config_.max_angular_accel_radps2, "max_angular_accel_radps2");
  RequirePositive(config_.position_tolerance_m, "position_tolerance_m");
  RequirePositive(config_.yaw_tolerance_rad, "yaw_tolerance_rad");
  RequirePositive(config_.end_speed_tolerance_mps, "end_speed_tolerance_mps");
  RequirePositive(config_.end_omega_tolerance_radps,
                  "end_omega_tolerance_radps");
  RequirePositive(config_.contour_weight, "contour_weight");
  RequirePositive(config_.lag_weight, "lag_weight");
  RequirePositive(config_.heading_weight, "heading_weight");
  RequirePositive(config_.progress_weight, "progress_weight");
  RequirePositive(config_.accel_weight, "accel_weight");
  RequirePositive(config_.angular_accel_weight, "angular_accel_weight");
  RequirePositive(config_.progress_rate_weight, "progress_rate_weight");
  RequirePositive(config_.terminal_position_weight, "terminal_position_weight");
  RequirePositive(config_.terminal_heading_weight, "terminal_heading_weight");
  RequirePositive(config_.terminal_velocity_weight, "terminal_velocity_weight");
  RequirePositive(config_.corridor_slack_weight, "corridor_slack_weight");
  RequirePositive(config_.obstacle_slack_weight, "obstacle_slack_weight");
  RequirePositive(config_.obstacle_margin_m, "obstacle_margin_m");
  RequirePositive(config_.admm_rho, "admm_rho");
  if (config_.max_iterations <= 0 ||
      config_.max_iterations > kMaxMpccIterations) {
    throw std::invalid_argument(
        "MpccController: max_iterations must be in [1, " +
        std::to_string(kMaxMpccIterations) + "]");
  }
  RequirePositive(config_.primal_tolerance, "primal_tolerance");
  RequirePositive(config_.dual_tolerance, "dual_tolerance");
  if (!(std::isfinite(config_.max_step_s) && config_.max_step_s > 0.0 &&
        config_.max_step_s <= 1.0)) {
    throw std::invalid_argument(
        "MpccController: max_step_s must be finite in (0, 1.0]");
  }
  RequirePositive(config_.fallback_contour_gain, "fallback_contour_gain");
  RequirePositive(config_.fallback_heading_gain, "fallback_heading_gain");
  if (!(std::isfinite(config_.dynamics_margin) &&
        config_.dynamics_margin > 0.0 && config_.dynamics_margin <= 1.0)) {
    throw std::invalid_argument(
        "MpccController: dynamics_margin must be finite in (0, 1]");
  }
  RequireNonNegative(config_.wheel_force_balance_weight,
                     "wheel_force_balance_weight");

  if (config_.dynamics) {
    config_.dynamics->Validate();
  }

  // Exact Zero-Order Hold discrete double-integrator + arc-length integrator.
  const double dt = config_.dt_s;
  const double half_dt2 = 0.5 * dt * dt;
  a_dyn_.setIdentity();
  a_dyn_(0, 3) = dt;
  a_dyn_(1, 4) = dt;
  a_dyn_(2, 5) = dt;

  b_dyn_.setZero();
  b_dyn_(0, 0) = half_dt2;
  b_dyn_(1, 1) = half_dt2;
  b_dyn_(2, 2) = half_dt2;
  b_dyn_(3, 0) = dt;
  b_dyn_(4, 1) = dt;
  b_dyn_(5, 2) = dt;
  b_dyn_(6, 3) = dt;

  // Precompute constant body-frame wrench-to-acceleration map and wheel-force
  // cost matrix in normalized O(1) wheel-force coordinates
  // (`u_scaled = f / force_scale_n_`, where `force_scale_n_ = m*g / M`).
  w_body_scaled_.setZero();
  dyn_r_mat_.setZero();
  if (config_.dynamics) {
    const SwerveDynamicModel& dyn = *config_.dynamics;
    const std::size_t n_mod = dyn.module_count;
    const double inv_m = 1.0 / dyn.mass_kg;
    const double inv_moi = 1.0 / dyn.effective_moi_kg_m2();
    force_scale_n_ =
        dyn.mass_kg * dynamics::kGravityMps2 / static_cast<double>(n_mod);
    const double m_per_mod =
        std::max(1.0, dyn.mass_kg / static_cast<double>(n_mod));
    const double f_to_acc = force_scale_n_ / m_per_mod;

    for (std::size_t i = 0; i < n_mod; ++i) {
      const int c0 = static_cast<int>(2 * i);
      w_body_scaled_(0, c0) = force_scale_n_ * inv_m;
      w_body_scaled_(1, c0 + 1) = force_scale_n_ * inv_m;
      w_body_scaled_(2, c0) = -dyn.modules[i].y_m * force_scale_n_ * inv_moi;
      w_body_scaled_(2, c0 + 1) = dyn.modules[i].x_m * force_scale_n_ * inv_moi;
    }

    Eigen::Matrix3d acc_w = Eigen::Matrix3d::Zero();
    acc_w(0, 0) = config_.accel_weight;
    acc_w(1, 1) = config_.accel_weight;
    acc_w(2, 2) = config_.angular_accel_weight;

    dyn_r_mat_.topLeftCorner<kDynNu - 1, kDynNu - 1>() =
        w_body_scaled_.transpose() * acc_w * w_body_scaled_;

    // Optional wheel-force balance penalty sum_{i<M} ||f_i - f_mean||^2.
    if (config_.wheel_force_balance_weight > 0.0) {
      const double w_bal =
          config_.wheel_force_balance_weight * f_to_acc * f_to_acc;
      const double inv_n = 1.0 / static_cast<double>(n_mod);
      for (std::size_t i = 0; i < n_mod; ++i) {
        for (std::size_t j = 0; j < n_mod; ++j) {
          const double coeff = (i == j ? (1.0 - inv_n) : -inv_n) * w_bal;
          dyn_r_mat_(static_cast<int>(2 * i), static_cast<int>(2 * j)) += coeff;
          dyn_r_mat_(static_cast<int>(2 * i + 1),
                     static_cast<int>(2 * j + 1)) += coeff;
        }
      }
    }

    // Small SPD Tikhonov ridge on active wheel-force nullspace + unit ridge on
    // unused module slots (for 3-module layouts) so Cholesky is always SPD
    // without creating slow nullspace dual decay inside ADMM.
    const double ridge = 1e-4 * config_.accel_weight;
    for (std::size_t i = 0; i < SwerveDynamicModel::kMaxModules; ++i) {
      const double diag = (i < n_mod) ? ridge : 1.0;
      dyn_r_mat_(static_cast<int>(2 * i), static_cast<int>(2 * i)) += diag;
      dyn_r_mat_(static_cast<int>(2 * i + 1), static_cast<int>(2 * i + 1)) +=
          diag;
    }
    dyn_r_mat_(kDynNu - 1, kDynNu - 1) = config_.progress_rate_weight;
    dyn_r_mat_ = 0.5 * (dyn_r_mat_ + dyn_r_mat_.transpose());
  }

  reset();
}

void MpccController::reset() noexcept {
  s_hint_ = 0.0;
  stop_index_ = 0;
  has_warm_start_ = false;
  has_predicted_horizon_ = false;
  last_path_id_ = 0;
  for (auto& v : warm_x_) v.setZero();
  for (auto& v : warm_u_) v.setZero();
  for (auto& v : warm_y_x_) v.setZero();
  for (auto& v : warm_y_u_) v.setZero();
  for (auto& v : warm_dyn_u_) v.setZero();
  for (auto& v : warm_dyn_y_u_) v.setZero();
  warm_ax_b_.fill(0.0);
  warm_ay_b_.fill(0.0);
}

MpccOutput MpccController::step(const SpatialPath& path,
                                const MpccInput& input) noexcept {
  return step(path, input.measured_pose, input.measured_vx_mps,
              input.measured_vy_mps, input.measured_omega_radps, input.cmd_dt_s,
              input.output_frame, input.measured_frame, input.supply_voltage_v);
}

MpccOutput MpccController::step(const SpatialPath& path,
                                const geometry::SE2<double>& measured_pose,
                                double measured_vx_mps, double measured_vy_mps,
                                double measured_omega_radps, double cmd_dt_s,
                                SpeedsFrame frame, SpeedsFrame measured_frame,
                                double supply_voltage_v) noexcept {
  MpccOutput out;
  const double mx = measured_pose.translation().x();
  const double my = measured_pose.translation().y();
  const double myaw = measured_pose.angle();

  // 1. Validate inputs fail-closed.
  if (path.empty() || !std::isfinite(mx) || !std::isfinite(my) ||
      !std::isfinite(myaw) || !std::isfinite(measured_vx_mps) ||
      !std::isfinite(measured_vy_mps) || !std::isfinite(measured_omega_radps) ||
      !(std::isfinite(cmd_dt_s) && cmd_dt_s > 0.0) ||
      !std::isfinite(supply_voltage_v)) {
    has_predicted_horizon_ = false;
    out.used_fallback = true;
    out.primal_residual = std::numeric_limits<double>::infinity();
    out.dual_residual = std::numeric_limits<double>::infinity();
    return out;
  }
  // Clamp effective integration horizon to `max_step_s` so a stalled caller
  // (or extreme cmd_dt_s) integrates at most one bounded velocity step.
  const double step_dt_s = std::min(cmd_dt_s, config_.max_step_s);

  double vx_f = measured_vx_mps;
  double vy_f = measured_vy_mps;
  if (measured_frame == SpeedsFrame::kRobot) {
    RotateToField(measured_vx_mps, measured_vy_mps, myaw, vx_f, vy_f);
  }

  // Reset warm-start and projection hint automatically on any new path
  // generation (including in-place alliance flips or rebuilds with identical
  // sample count and length).
  const double total_len = path.total_length_m();
  if (path.id() != last_path_id_) {
    reset();
    last_path_id_ = path.id();
  }

  // 2. Monotone local projection onto the path.
  double s0 = path.project(mx, my, s_hint_);
  const SpatialSample ref0_init = path.sample(s0);
  const double cos_t0_init = std::cos(ref0_init.tangent_rad);
  const double sin_t0_init = std::sin(ref0_init.tangent_rad);
  const double dx0 = mx - ref0_init.x_m;
  const double dy0 = my - ref0_init.y_m;
  const double contour_err0 = -sin_t0_init * dx0 + cos_t0_init * dy0;
  const double lag_err0 = cos_t0_init * dx0 + sin_t0_init * dy0;
  const double heading_err0 = WrapAngle(ref0_init.heading_rad - myaw);

  out.progress_s_m = s0;
  out.contour_error_m = contour_err0;
  out.lag_error_m = lag_err0;
  out.heading_error_rad = heading_err0;

  // Effective speed ceilings (tighter of config and optional dynamic model).
  const double dyn_v_max =
      config_.dynamics
          ? config_.dynamics->max_linear_speed_mps(supply_voltage_v)
          : std::numeric_limits<double>::infinity();
  const double dyn_w_max =
      config_.dynamics
          ? config_.dynamics->max_angular_speed_radps(supply_voltage_v)
          : std::numeric_limits<double>::infinity();
  const double v_max_global = std::min(config_.max_linear_mps, dyn_v_max);
  const double w_max_global = std::min(config_.max_angular_radps, dyn_w_max);

  // 3. Terminal completion check.
  const SpatialSample end_ref = path.sample(total_len);
  const double dist_to_end = std::hypot(mx - end_ref.x_m, my - end_ref.y_m);
  const double yaw_to_end = std::abs(WrapAngle(myaw - end_ref.heading_rad));
  const double linear_speed = std::hypot(vx_f, vy_f);
  if (total_len - s0 <= config_.position_tolerance_m &&
      dist_to_end <= config_.position_tolerance_m &&
      yaw_to_end <= config_.yaw_tolerance_rad &&
      linear_speed <= config_.end_speed_tolerance_mps &&
      std::abs(measured_omega_radps) <= config_.end_omega_tolerance_radps) {
    s_hint_ = s0;
    has_predicted_horizon_ = false;
    out.finished = true;
    out.used_fallback = false;
    out.iterations = 0;
    return out;
  }

  // Latch interior `stop = true` waypoints until visited at low speed.
  const std::span<const double> stops = path.stop_arc_lengths();
  bool just_released_stop = false;
  while (stop_index_ < stops.size()) {
    const double s_stop = stops[stop_index_];
    const SpatialSample stop_ref = path.sample(s_stop);
    const double dist_to_stop =
        std::hypot(mx - stop_ref.x_m, my - stop_ref.y_m);
    if (s0 >= s_stop - kStopReleaseRadius_m &&
        dist_to_stop <= kStopReleaseRadius_m &&
        linear_speed <= kStopReleaseSpeed_mps) {
      ++stop_index_;
      s0 = std::min(total_len, s_stop + 1e-3);
      s_hint_ = s0;
      just_released_stop = true;
    } else {
      break;
    }
  }
  const double active_end_s =
      (stop_index_ < stops.size()) ? stops[stop_index_] : total_len;
  const SpatialSample active_end_ref = path.sample(active_end_s);
  const SpatialSample ref0 = just_released_stop ? path.sample(s0) : ref0_init;
  const double cos_t0 = std::cos(ref0.tangent_rad);
  const double sin_t0 = std::sin(ref0.tangent_rad);

  const double psi0_unwrapped =
      ref0.heading_rad + WrapAngle(myaw - ref0.heading_rad);
  StateVec x0;
  x0 << mx, my, psi0_unwrapped, vx_f, vy_f, measured_omega_radps, s0;

  // 4. Build warm-started linearization arc-lengths and trajectories.
  const double dt = config_.dt_s;
  const bool warm_close =
      has_warm_start_ && !just_released_stop &&
      std::hypot(mx - warm_x_[0](0), my - warm_x_[0](1)) <= 0.40 &&
      std::abs(s0 - warm_x_[0](6)) <= 0.50;

  if (warm_close) {
    const double shift_steps = std::clamp(step_dt_s / dt, 0.0, 1.0);
    ws_.s_bar[0] = s0;
    ws_.ws_px[0] = mx;
    ws_.ws_py[0] = my;
    ws_.z_x[0] = x0;
    ws_.y_x[0].setZero();
    for (int k = 1; k <= kN; ++k) {
      const double src = static_cast<double>(k) + shift_steps;
      const int idx0 = std::min(static_cast<int>(src), kN);
      const int idx1 = std::min(idx0 + 1, kN);
      const double frac = src - static_cast<double>(idx0);
      StateVec interp = (1.0 - frac) * warm_x_[idx0] + frac * warm_x_[idx1];
      if (idx0 == kN) {
        interp = warm_x_[kN];
      }
      const double yaw_shift =
          psi0_unwrapped -
          ((1.0 - shift_steps) * warm_x_[0](2) + shift_steps * warm_x_[1](2));
      const double two_pi_turns =
          std::round(yaw_shift / (2.0 * std::numbers::pi)) *
          (2.0 * std::numbers::pi);
      interp(2) += two_pi_turns;

      const double s_k = std::clamp(interp(6), ws_.s_bar[k - 1], active_end_s);
      ws_.s_bar[k] = s_k;
      ws_.ws_px[k] = interp(0);
      ws_.ws_py[k] = interp(1);
      ws_.z_x[k] = interp;
      ws_.z_x[k](6) = s_k;
      ws_.y_x[k] = (1.0 - frac) * warm_y_x_[idx0] + frac * warm_y_x_[idx1];
    }
    for (int k = 0; k < kN; ++k) {
      const double src = static_cast<double>(k) + shift_steps;
      const int idx0 = std::min(static_cast<int>(src), kN - 1);
      const int idx1 = std::min(idx0 + 1, kN - 1);
      const double frac = src - static_cast<double>(idx0);
      if (config_.dynamics) {
        ws_.dyn_z_u[k] =
            (1.0 - frac) * warm_dyn_u_[idx0] + frac * warm_dyn_u_[idx1];
        ws_.dyn_y_u[k] =
            (1.0 - frac) * warm_dyn_y_u_[idx0] + frac * warm_dyn_y_u_[idx1];
        ws_.dyn_stage[k].ax_b_lin =
            (1.0 - frac) * warm_ax_b_[idx0] + frac * warm_ax_b_[idx1];
        ws_.dyn_stage[k].ay_b_lin =
            (1.0 - frac) * warm_ay_b_[idx0] + frac * warm_ay_b_[idx1];
      } else {
        ws_.z_u[k] = (1.0 - frac) * warm_u_[idx0] + frac * warm_u_[idx1];
        ws_.y_u[k] = (1.0 - frac) * warm_y_u_[idx0] + frac * warm_y_u_[idx1];
      }
    }
  } else {
    ws_.s_bar[0] = s0;
    ws_.ws_px[0] = mx;
    ws_.ws_py[0] = my;
    ws_.z_x[0] = x0;
    ws_.y_x[0].setZero();
    double v_roll = std::max(0.0, cos_t0 * vx_f + sin_t0 * vy_f);
    double a_roll = config_.max_linear_accel_mps2;
    if (config_.dynamics) {
      const double mu = config_.dynamics->traction_coefficient;
      if (mu > 0.0) {
        a_roll = std::max(a_roll, 0.75 * mu * dynamics::kGravityMps2 *
                                      config_.dynamics->traction_margin *
                                      config_.dynamics_margin);
      }
    }
    for (int k = 0; k < kN; ++k) {
      const SpatialSample rk = path.sample(ws_.s_bar[k]);
      const double v_cap = std::min(v_max_global, rk.max_linear_mps);
      double v_target = std::min(v_cap, rk.speed_hint_mps);
      const double rem = active_end_s - ws_.s_bar[k];
      if (rem > config_.position_tolerance_m) {
        v_target = std::max(v_target, std::min(0.6, rem / dt));
      }
      const double v_prev = v_roll;
      if (v_roll < v_target) {
        v_roll = std::min(v_target, v_roll + a_roll * dt);
      } else {
        v_roll = std::max(v_target, v_roll - a_roll * dt);
      }
      const double s_next = std::min(active_end_s, ws_.s_bar[k] + v_roll * dt);
      ws_.s_bar[k + 1] = s_next;
      const SpatialSample rnext = path.sample(s_next);
      ws_.ws_px[k + 1] = rnext.x_m;
      ws_.ws_py[k + 1] = rnext.y_m;
      const double vx_next = v_roll * std::cos(rnext.tangent_rad);
      const double vy_next = v_roll * std::sin(rnext.tangent_rad);
      ws_.z_x[k + 1] << rnext.x_m, rnext.y_m, rnext.heading_rad, vx_next,
          vy_next, 0.0, s_next;
      ws_.y_x[k + 1].setZero();

      if (config_.dynamics) {
        ws_.dyn_z_u[k].setZero();
        ws_.dyn_z_u[k](kDynNu - 1) = (s_next - ws_.s_bar[k]) / dt;
        ws_.dyn_y_u[k].setZero();
        const double ax_f_est =
            (vx_next - v_prev * std::cos(rk.tangent_rad)) / dt;
        const double ay_f_est =
            (vy_next - v_prev * std::sin(rk.tangent_rad)) / dt;
        double ax_b_est = 0.0;
        double ay_b_est = 0.0;
        RotateToRobot(ax_f_est, ay_f_est, (k == 0) ? myaw : ws_.z_x[k](2),
                      ax_b_est, ay_b_est);
        ws_.dyn_stage[k].ax_b_lin = ax_b_est;
        ws_.dyn_stage[k].ay_b_lin = ay_b_est;
      } else {
        ws_.z_u[k] << 0.0, 0.0, 0.0, (s_next - ws_.s_bar[k]) / dt;
        ws_.y_u[k].setZero();
      }
    }
  }

  for (int k = 0; k <= kN; ++k) {
    ws_.refs[k] = path.sample(ws_.s_bar[k]);
  }

  // 5. Assemble stage constraints (corridor, velocity/accel caps, and active
  // obstacle half-spaces with consistent per-obstacle bypass side selection).
  const std::span<const SpatialObstacle> obstacles = path.obstacles();
  for (int k = 0; k <= kN; ++k) {
    const SpatialSample& rk = ws_.refs[k];
    StageConstraint& sc = ws_.stage[k];
    sc.ref_x = rk.x_m;
    sc.ref_y = rk.y_m;
    sc.nx = -std::sin(rk.tangent_rad);
    sc.ny = std::cos(rk.tangent_rad);
    const double curv_margin =
        std::min(0.15 * rk.corridor_m, 0.04 * std::abs(rk.curvature_radpm));
    sc.corridor_m = std::max(0.01, rk.corridor_m - curv_margin);
    sc.v_max = std::min(v_max_global, rk.max_linear_mps);
    sc.a_max =
        std::min(config_.max_linear_accel_mps2, rk.max_linear_accel_mps2);
    sc.obs_count = 0;
  }

  // Terminal braking speed cap so robot never enters an unstoppable state.
  {
    const double rem_n = std::max(0.0, active_end_s - ws_.s_bar[kN]);
    double a_brake_est = config_.max_linear_accel_mps2;
    if (config_.dynamics) {
      const double mu = config_.dynamics->traction_coefficient;
      a_brake_est = (mu > 0.0)
                        ? std::max(4.0, 0.75 * mu * dynamics::kGravityMps2 *
                                            config_.dynamics->traction_margin *
                                            config_.dynamics_margin)
                        : std::max(config_.max_linear_accel_mps2, 6.0);
    }
    const double v_brake_n = std::sqrt(2.0 * 0.9 * a_brake_est * rem_n);
    ws_.stage[kN].v_max = std::min(ws_.stage[kN].v_max, v_brake_n);
  }

  if (!obstacles.empty()) {
    for (const SpatialObstacle& obs : obstacles) {
      const double r_eff = obs.radius_m + config_.obstacle_margin_m;
      const double infl = r_eff + kObstacleInfluencePad_m;

      double best_d2 = std::numeric_limits<double>::infinity();
      int closest_k = 0;
      for (int k = 0; k <= kN; ++k) {
        const double d2_ws =
            (ws_.ws_px[k] - obs.x_m) * (ws_.ws_px[k] - obs.x_m) +
            (ws_.ws_py[k] - obs.y_m) * (ws_.ws_py[k] - obs.y_m);
        if (d2_ws < best_d2) {
          best_d2 = d2_ws;
          closest_k = k;
        }
      }
      if (best_d2 > infl * infl) {
        double best_path_d2 = std::numeric_limits<double>::infinity();
        for (int k = 1; k <= kN; ++k) {
          const double dx = ws_.refs[k].x_m - obs.x_m;
          const double dy = ws_.refs[k].y_m - obs.y_m;
          best_path_d2 = std::min(best_path_d2, dx * dx + dy * dy);
        }
        if (best_path_d2 > infl * infl) continue;
      }

      const StageConstraint& sc_cl = ws_.stage[closest_k];
      const double ws_lat = sc_cl.nx * (ws_.ws_px[closest_k] - obs.x_m) +
                            sc_cl.ny * (ws_.ws_py[closest_k] - obs.y_m);
      double side = 1.0;
      if (std::abs(ws_lat) > 0.02) {
        side = ws_lat >= 0.0 ? 1.0 : -1.0;
      } else {
        const double robot_lat = sc_cl.nx * (mx - obs.x_m) +
                                 sc_cl.ny * (my - obs.y_m) +
                                 0.25 * (sc_cl.nx * vx_f + sc_cl.ny * vy_f);
        side = robot_lat >= 0.0 ? 1.0 : -1.0;
      }

      for (int k = 1; k <= kN; ++k) {
        const double rx = ws_.ws_px[k] - obs.x_m;
        const double ry = ws_.ws_py[k] - obs.y_m;
        const double d_ws = std::hypot(rx, ry);
        const double d_ref =
            std::hypot(ws_.refs[k].x_m - obs.x_m, ws_.refs[k].y_m - obs.y_m);
        if (d_ws > infl && d_ref > infl) continue;

        StageConstraint& sc_k = ws_.stage[k];
        if (d_ref < r_eff + sc_k.corridor_m + 0.15) {
          const double obs_lat = std::abs(sc_k.nx * (obs.x_m - sc_k.ref_x) +
                                          sc_k.ny * (obs.y_m - sc_k.ref_y));
          sc_k.corridor_m = std::max(sc_k.corridor_m, r_eff + obs_lat + 0.15);
        }

        const double r_lat = sc_k.nx * rx + sc_k.ny * ry;
        const double bias = std::max(0.0, 1.10 * r_eff - side * r_lat);
        const double bx = rx + side * bias * sc_k.nx;
        const double by = ry + side * bias * sc_k.ny;
        const double bnorm = std::hypot(bx, by);
        double ax = side * sc_k.nx;
        double ay = side * sc_k.ny;
        if (bnorm > 1e-6) {
          ax = bx / bnorm;
          ay = by / bnorm;
        }
        const double rhs = ax * obs.x_m + ay * obs.y_m + r_eff;

        if (sc_k.obs_count < kMaxStageObstacles) {
          sc_k.obs[sc_k.obs_count++] = {ax, ay, rhs};
        } else {
          const double pen_new = rhs - (ax * ws_.ws_px[k] + ay * ws_.ws_py[k]);
          int replace_idx = -1;
          double worst_pen = pen_new;
          for (int j = 0; j < kMaxStageObstacles; ++j) {
            const double pen_j =
                sc_k.obs[j].rhs -
                (sc_k.obs[j].ax * ws_.ws_px[k] + sc_k.obs[j].ay * ws_.ws_py[k]);
            if (pen_j < worst_pen) {
              worst_pen = pen_j;
              replace_idx = j;
            }
          }
          if (replace_idx >= 0) {
            sc_k.obs[replace_idx] = {ax, ay, rhs};
          }
        }
      }
    }
  }

  // 6. Assemble stage state quadratic costs Q_k, q_k and control linear costs.
  const double qc = config_.contour_weight;
  const double ql = config_.lag_weight;
  const double qpsi = config_.heading_weight;
  const double qs = config_.progress_weight;
  const double ra = config_.accel_weight;
  const double ralpha = config_.angular_accel_weight;
  const double rvs = config_.progress_rate_weight;
  const double q_term_p = config_.terminal_position_weight;
  const double q_term_psi = config_.terminal_heading_weight;
  const double q_term_v = config_.terminal_velocity_weight;

  for (int k = 0; k <= kN; ++k) {
    const SpatialSample& rk = ws_.refs[k];
    const double s_k = ws_.s_bar[k];
    const double tx = std::cos(rk.tangent_rad);
    const double ty = std::sin(rk.tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double dpsi_ds = std::clamp(rk.dheading_ds, -kMaxHeadingSlopeRadpm,
                                      kMaxHeadingSlopeRadpm);

    StateMat Q = StateMat::Zero();
    StateVec q = StateVec::Zero();

    const bool is_terminal = (k == kN);
    const bool at_end = (s_k >= active_end_s - kEndSnapEps_m) ||
                        (is_terminal && active_end_s - s0 <= 0.35);

    if (at_end) {
      const double wp = is_terminal ? q_term_p : std::max(qc, ql);
      const double wh = is_terminal ? q_term_psi : qpsi;
      const double wv = is_terminal ? q_term_v : 0.4 * q_term_v;
      Q(0, 0) += wp;
      q(0) += -wp * active_end_ref.x_m;
      Q(1, 1) += wp;
      q(1) += -wp * active_end_ref.y_m;
      Q(2, 2) += wh;
      q(2) += -wh * active_end_ref.heading_rad;
      Q(3, 3) += wv;
      Q(4, 4) += wv;
      Q(5, 5) += wv;
      Q(6, 6) += wp;
      q(6) += -wp * active_end_s;
    } else {
      const double wp_c = is_terminal ? std::max(qc, q_term_p) : qc;
      const double wp_l = is_terminal ? std::max(ql, q_term_p) : ql;
      const double wh = is_terminal ? std::max(qpsi, q_term_psi) : qpsi;

      StateVec c_vec = StateVec::Zero();
      c_vec(0) = nx;
      c_vec(1) = ny;
      const double dc = -(nx * rk.x_m + ny * rk.y_m);
      Q.noalias() += wp_c * (c_vec * c_vec.transpose());
      q.noalias() += (wp_c * dc) * c_vec;

      StateVec l_vec = StateVec::Zero();
      l_vec(0) = tx;
      l_vec(1) = ty;
      l_vec(6) = -1.0;
      const double dl = -(tx * rk.x_m + ty * rk.y_m) + s_k;
      Q.noalias() += wp_l * (l_vec * l_vec.transpose());
      q.noalias() += (wp_l * dl) * l_vec;

      StateVec h_vec = StateVec::Zero();
      h_vec(2) = 1.0;
      h_vec(6) = -dpsi_ds;
      const double dh = -rk.heading_rad + dpsi_ds * s_k;
      Q.noalias() += wh * (h_vec * h_vec.transpose());
      q.noalias() += (wh * dh) * h_vec;
    }

    ws_.q_mat[k] = Q;
    ws_.q_vec[k] = q;

    if (k < kN) {
      const double rem_next = std::max(0.0, active_end_s - ws_.s_bar[k + 1]);
      const double qs_eff =
          at_end ? 0.0 : qs * std::clamp(rem_next / 0.25, 0.0, 1.0);
      if (config_.dynamics) {
        ws_.dyn_r_vec[k].setZero();
        ws_.dyn_r_vec[k](kDynNu - 1) = -qs_eff;
      } else {
        ControlMat R = ControlMat::Zero();
        R(0, 0) = ra;
        R(1, 1) = ra;
        R(2, 2) = ralpha;
        R(3, 3) = rvs;
        ws_.r_mat[k] = R;

        ControlVec r = ControlVec::Zero();
        r(3) = -qs_eff;
        ws_.r_vec[k] = r;
      }
    }
  }

  // Diagonal/block state ADMM metric matched to the Hessian scale of each state
  // block:
  // - Position (x, y): rank-1 normal-only penalty `rho_p * n * n^T` when no
  //   obstacle is active (zero artificial proximal drag along the unconstrained
  //   path tangent), and isotropic `rho_p * I_2` when obstacle half-spaces are
  //   active.
  // - Heading psi: zero (unconstrained, no splitting drag).
  // - Velocity (vx, vy): isotropic `rho_v * I_2` for the 2D speed disk.
  // - Angular velocity omega: `rho_w`.
  // - Arc-length progress s: `rho_s`.
  const double rho_p = 8.0 * config_.admm_rho;
  const double rho_v = 2.0 * config_.admm_rho;
  const double rho_w = 1.0 * config_.admm_rho;
  const double rho_s = 4.0 * config_.admm_rho;
  const double rho_a = 0.2 * config_.admm_rho;
  const double rho_f = 0.25 * config_.admm_rho;
  const double rho_vs = 0.35 * config_.admm_rho;
  constexpr double kAdmmRelax = 1.6;

  auto stage_rho_x_mat = [&](int k) noexcept -> StateMat {
    StateMat m = StateMat::Zero();
    const StageConstraint& st = ws_.stage[k];
    if (st.obs_count == 0) {
      m(0, 0) = rho_p * st.nx * st.nx;
      m(0, 1) = rho_p * st.nx * st.ny;
      m(1, 0) = m(0, 1);
      m(1, 1) = rho_p * st.ny * st.ny;
    } else {
      m(0, 0) = rho_p;
      m(1, 1) = rho_p;
    }
    m(3, 3) = rho_v;
    m(4, 4) = rho_v;
    m(5, 5) = rho_w;
    m(6, 6) = rho_s;
    return m;
  };

  auto apply_stage_rho_x = [&](int k, const StateVec& v) noexcept -> StateVec {
    StateVec out = StateVec::Zero();
    const StageConstraint& st = ws_.stage[k];
    if (st.obs_count == 0) {
      const double vn = st.nx * v(0) + st.ny * v(1);
      out(0) = rho_p * vn * st.nx;
      out(1) = rho_p * vn * st.ny;
    } else {
      out(0) = rho_p * v(0);
      out(1) = rho_p * v(1);
    }
    out(3) = rho_v * v(3);
    out(4) = rho_v * v(4);
    out(5) = rho_w * v(5);
    out(6) = rho_s * v(6);
    return out;
  };

  auto project_states = [&](double& r_prim, double& r_dual, double& norm_prim,
                            double& norm_dual, bool& nonfinite) noexcept {
    ws_.z_x[0] = x0;
    ws_.y_x[0].setZero();
    for (int k = 1; k <= kN && !nonfinite; ++k) {
      ws_.z_x_prev[k] = ws_.z_x[k];
      const StateVec x_hat =
          kAdmmRelax * ws_.x[k] + (1.0 - kAdmmRelax) * ws_.z_x_prev[k];
      const StateVec x_tilde = x_hat + ws_.y_x[k];
      if (!x_tilde.allFinite()) {
        nonfinite = true;
        break;
      }
      const StageConstraint& st = ws_.stage[k];

      double zx = x_tilde(0);
      double zy = x_tilde(1);
      double yx_new = 0.0;
      double yy_new = 0.0;
      if (st.obs_count == 0) {
        const double x_n = st.nx * ws_.x[k](0) + st.ny * ws_.x[k](1);
        const double z_prev_n =
            st.nx * ws_.z_x_prev[k](0) + st.ny * ws_.z_x_prev[k](1);
        const double y_prev_n = st.nx * ws_.y_x[k](0) + st.ny * ws_.y_x[k](1);
        const double x_hat_n = kAdmmRelax * x_n + (1.0 - kAdmmRelax) * z_prev_n;
        const double ref_n = st.nx * st.ref_x + st.ny * st.ref_y;
        const double e = (x_hat_n + y_prev_n) - ref_n;
        const double tau = config_.corridor_slack_weight / rho_p;
        double e_star = e;
        if (e > st.corridor_m) {
          e_star = std::max(st.corridor_m, e - tau);
        } else if (e < -st.corridor_m) {
          e_star = std::min(-st.corridor_m, e + tau);
        }
        const double z_n = ref_n + e_star;
        const double y_n_new = y_prev_n + (x_hat_n - z_n);
        zx = ws_.x[k](0) + (z_n - x_n) * st.nx;
        zy = ws_.x[k](1) + (z_n - x_n) * st.ny;
        yx_new = y_n_new * st.nx;
        yy_new = y_n_new * st.ny;
      } else {
        std::array<double, 2> obs_ax{};
        std::array<double, 2> obs_ay{};
        std::array<double, 2> obs_rhs{};
        for (int j = 0; j < st.obs_count; ++j) {
          obs_ax[j] = st.obs[j].ax;
          obs_ay[j] = st.obs[j].ay;
          obs_rhs[j] = st.obs[j].rhs;
        }
        ProjectPositionSoft2D(
            x_tilde(0), x_tilde(1), rho_p, st.ref_x, st.ref_y, st.nx, st.ny,
            st.corridor_m, config_.corridor_slack_weight, obs_ax, obs_ay,
            obs_rhs, st.obs_count, config_.obstacle_slack_weight, zx, zy);
        yx_new = ws_.y_x[k](0) + x_hat(0) - zx;
        yy_new = ws_.y_x[k](1) + x_hat(1) - zy;
      }

      double zvx = x_tilde(3);
      double zvy = x_tilde(4);
      ClampDisk2D(zvx, zvy, st.v_max);
      const double zomega = std::clamp(x_tilde(5), -w_max_global, w_max_global);
      const double zs = std::clamp(x_tilde(6), 0.0, active_end_s);
      ws_.z_x[k] << zx, zy, ws_.x[k](2), zvx, zvy, zomega, zs;

      ws_.y_x[k] += x_hat - ws_.z_x[k];
      ws_.y_x[k](0) = yx_new;
      ws_.y_x[k](1) = yy_new;
      ws_.y_x[k](2) = 0.0;

      StateVec x_diff = ws_.x[k] - ws_.z_x[k];
      x_diff(2) = 0.0;
      StateVec x_loc = ws_.x[k];
      x_loc(0) -= st.ref_x;
      x_loc(1) -= st.ref_y;
      x_loc(2) = 0.0;
      x_loc(6) -= s0;
      StateVec z_loc = ws_.z_x[k];
      z_loc(0) -= st.ref_x;
      z_loc(1) -= st.ref_y;
      z_loc(2) = 0.0;
      z_loc(6) -= s0;
      AccumulateInfNormResidual(r_prim, x_diff, 1.0, nonfinite);
      AccumulateInfNormResidual(norm_prim, x_loc, 1.0, nonfinite);
      AccumulateInfNormResidual(norm_prim, z_loc, 1.0, nonfinite);
      AccumulateInfNormResidual(
          r_dual, apply_stage_rho_x(k, ws_.z_x[k] - ws_.z_x_prev[k]), 1.0,
          nonfinite);
      AccumulateInfNormResidual(norm_dual, apply_stage_rho_x(k, ws_.y_x[k]),
                                1.0, nonfinite);
      StateVec grad_x = ws_.q_mat[k] * ws_.x[k] + ws_.q_vec[k];
      grad_x(2) = 0.0;
      AccumulateInfNormResidual(norm_dual, grad_x, 1.0, nonfinite);
    }
  };

  int iters_done = 0;
  double last_r_prim = 0.0;
  double last_r_dual = 0.0;
  bool converged = false;
  bool solve_ok = true;

  if (config_.dynamics) {
    // =========================================================================
    // 7D/8D. Bounded-Iteration Convex Per-Wheel-Force RTI-ADMM (`Disk ∩ Strip`)
    // in normalized O(1) wheel-force coordinates (`u_scaled = f / f_scale`).
    // =========================================================================
    const SwerveDynamicModel& dyn = *config_.dynamics;
    const std::size_t n_mod = dyn.module_count;
    const double half_dt2 = 0.5 * dt * dt;
    const double inv_f_scale = 1.0 / force_scale_n_;

    DynControlVec rho_dyn_u_vec;
    rho_dyn_u_vec.head<kDynNu - 1>().setConstant(rho_f);
    rho_dyn_u_vec(kDynNu - 1) = rho_vs;
    const DynControlMat rho_mat_u = rho_dyn_u_vec.asDiagonal();
    const DynControlMat dyn_r_tilde = dyn_r_mat_ + rho_mat_u;

    // 7D. Freeze per-stage kinematics, time-varying B_k(yaw_k) (scaled by
    // force_scale_n_), sagged bus voltage, and per-wheel Disk ∩ Strip sets
    // ONCE per tick.
    for (int k = 0; k < kN; ++k) {
      DynStageConstraint& ds = ws_.dyn_stage[k];
      const double yaw_k = (k == 0) ? myaw : ws_.z_x[k](2);
      const double vx_k = (k == 0) ? vx_f : ws_.z_x[k](3);
      const double vy_k = (k == 0) ? vy_f : ws_.z_x[k](4);
      const double omega_k = (k == 0) ? measured_omega_radps : ws_.z_x[k](5);
      ds.yaw_rad = yaw_k;

      // Build time-varying B_k(yaw_k) in R^(7x9) for normalized controls.
      const double c = std::cos(yaw_k);
      const double s = std::sin(yaw_k);
      WrenchToAccelMat w_field;
      w_field.row(0) = c * w_body_scaled_.row(0) - s * w_body_scaled_.row(1);
      w_field.row(1) = s * w_body_scaled_.row(0) + c * w_body_scaled_.row(1);
      w_field.row(2) = w_body_scaled_.row(2);

      DynInputMat& bk = ws_.dyn_b[k];
      bk.setZero();
      bk.block<3, kDynNu - 1>(0, 0) = half_dt2 * w_field;
      bk.block<3, kDynNu - 1>(3, 0) = dt * w_field;
      bk(6, kDynNu - 1) = dt;

      // Wheel patch velocities and rolling directions in body frame.
      double vx_b = 0.0;
      double vy_b = 0.0;
      RotateToRobot(vx_k, vy_k, yaw_k, vx_b, vy_b);

      std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
      std::array<double, SwerveDynamicModel::kMaxModules> warm_f_long{};
      std::array<bool, SwerveDynamicModel::kMaxModules> is_omni{};
      for (std::size_t i = 0; i < n_mod; ++i) {
        const SwerveModuleLayout& mod = dyn.modules[i];
        const double v_px = vx_b - omega_k * mod.y_m;
        const double v_py = vy_b + omega_k * mod.x_m;
        const double v_p = std::hypot(v_px, v_py);
        const double fx_w =
            ws_.dyn_z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
        const double fy_w =
            ws_.dyn_z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
        if (v_p >= kOmniPatchSpeedThresholdMps) {
          ds.wheels[i].ux = v_px / v_p;
          ds.wheels[i].uy = v_py / v_p;
          v_long[i] = v_p;
          warm_f_long[i] = ds.wheels[i].ux * fx_w + ds.wheels[i].uy * fy_w;
          is_omni[i] = false;
        } else {
          ds.wheels[i].ux = 1.0;
          ds.wheels[i].uy = 0.0;
          v_long[i] = 0.0;
          warm_f_long[i] = std::hypot(fx_w, fy_w);
          is_omni[i] = true;
        }
      }

      // Stage bus voltage (sagged by warm-start drive + non-drive current,
      // capped by measured supply voltage if supplied).
      ds.supply_v = dyn.PredictSupplyVoltageFromWheelForces(warm_f_long, v_long,
                                                            supply_voltage_v);
      const std::array<double, SwerveDynamicModel::kMaxModules> r_tires =
          dyn.max_tire_forces_n(ds.ax_b_lin, ds.ay_b_lin,
                                config_.dynamics_margin);

      for (std::size_t i = 0; i < SwerveDynamicModel::kMaxModules; ++i) {
        if (i >= n_mod) {
          ds.wheels[i] = {1.0, 0.0, 0.0, 0.0, false, 0.0, 0.0, 0.0};
          continue;
        }
        const double r_tire = r_tires[i];
        ds.wheels[i].v_long_mps = v_long[i];
        ds.wheels[i].r_tire_n = r_tire;
        ds.wheels[i].is_omni = is_omni[i];
        const WheelForceBounds bounds =
            dyn.WheelLongitudinalForceBounds(i, v_long[i], ds.supply_v);
        if (is_omni[i]) {
          // Near rest: swerve module can point in any direction -> exact
          // omnidirectional disk capped by tire friction and stall force.
          const double f_stall = std::max(
              0.0, std::min(std::abs(bounds.min_n), std::abs(bounds.max_n)));
          const double r_omni =
              std::isfinite(r_tire) ? std::min(r_tire, f_stall) : f_stall;
          ds.wheels[i].max_radius_n = r_omni;
          ds.wheels[i].min_long_n = -r_omni;
          ds.wheels[i].max_long_n = r_omni;
        } else {
          ds.wheels[i].max_radius_n = r_tire;
          ds.wheels[i].min_long_n = bounds.min_n;
          ds.wheels[i].max_long_n = bounds.max_n;
        }
      }
    }

    // Single TV-LQR Riccati matrix backward pass (ONCE per tick).
    StateMat P = ws_.q_mat[kN] + stage_rho_x_mat(kN);
    for (int k = kN - 1; k >= 0; --k) {
      const StateMat Q_tilde =
          (k == 0) ? ws_.q_mat[0] : (ws_.q_mat[k] + stage_rho_x_mat(k));
      const DynInputMat& bk = ws_.dyn_b[k];
      const Eigen::Matrix<double, kDynNu, kNx> BtP = bk.transpose() * P;
      DynControlMat H = dyn_r_tilde + BtP * bk;
      H = 0.5 * (H + H.transpose());

      const Eigen::LLT<DynControlMat> llt(H);
      if (llt.info() != Eigen::Success) {
        solve_ok = false;
        break;
      }
      const DynControlMat H_inv = llt.solve(DynControlMat::Identity());
      const DynGainMat K = H_inv * (BtP * a_dyn_);
      const StateMat A_cl = a_dyn_ - bk * K;

      ws_.dyn_h_inv[k] = H_inv;
      ws_.dyn_k_gain[k] = K;
      ws_.a_cl_t[k] = A_cl.transpose();

      P = Q_tilde + A_cl.transpose() * P * A_cl +
          K.transpose() * dyn_r_tilde * K;
      P = 0.5 * (P + P.transpose());
    }

    // 8D. ADMM loop using pre-factored TV-LQR Riccati gains.
    if (solve_ok) {
      for (int iter = 0; iter < config_.max_iterations; ++iter) {
        iters_done = iter + 1;

        // Backward vector sweep.
        StateVec p =
            ws_.q_vec[kN] - apply_stage_rho_x(kN, ws_.z_x[kN] - ws_.y_x[kN]);
        for (int k = kN - 1; k >= 0; --k) {
          const DynControlVec r_tilde =
              ws_.dyn_r_vec[k] -
              rho_dyn_u_vec.cwiseProduct(ws_.dyn_z_u[k] - ws_.dyn_y_u[k]);

          const DynControlVec g = r_tilde + ws_.dyn_b[k].transpose() * p;
          ws_.dyn_d_ff[k].noalias() = ws_.dyn_h_inv[k] * g;
          if (k > 0) {
            const StateVec q_tilde =
                ws_.q_vec[k] - apply_stage_rho_x(k, ws_.z_x[k] - ws_.y_x[k]);
            const StateVec p_next = p;
            p = q_tilde + ws_.a_cl_t[k] * p_next -
                ws_.dyn_k_gain[k].transpose() * r_tilde;
          }
        }

        // Forward rollout.
        ws_.x[0] = x0;
        for (int k = 0; k < kN; ++k) {
          ws_.dyn_u[k].noalias() =
              -ws_.dyn_k_gain[k] * ws_.x[k] - ws_.dyn_d_ff[k];
          ws_.x[k + 1].noalias() =
              a_dyn_ * ws_.x[k] + ws_.dyn_b[k] * ws_.dyn_u[k];
        }

        double r_prim = 0.0;
        double r_dual = 0.0;
        double norm_prim = 0.0;
        double norm_dual = 0.0;
        bool nonfinite = false;

        // Control consensus projection: normalized per-wheel Disk ∩ Strip +
        // v_s box.
        for (int k = 0; k < kN; ++k) {
          ws_.dyn_z_u_prev[k] = ws_.dyn_z_u[k];
          const DynControlVec u_hat = kAdmmRelax * ws_.dyn_u[k] +
                                      (1.0 - kAdmmRelax) * ws_.dyn_z_u_prev[k];
          const DynControlVec u_tilde = u_hat + ws_.dyn_y_u[k];
          if (!u_tilde.allFinite()) {
            nonfinite = true;
            break;
          }
          const DynStageConstraint& ds = ws_.dyn_stage[k];

          DynControlVec z_new = DynControlVec::Zero();
          for (std::size_t i = 0; i < n_mod; ++i) {
            const WheelStageBound& wb = ds.wheels[i];
            const double r_scaled = std::isfinite(wb.max_radius_n)
                                        ? wb.max_radius_n * inv_f_scale
                                        : wb.max_radius_n;
            const WheelForce2D proj = ProjectDiskIntersectStrip(
                u_tilde(static_cast<int>(2 * i)),
                u_tilde(static_cast<int>(2 * i + 1)), wb.ux, wb.uy, r_scaled,
                wb.min_long_n * inv_f_scale, wb.max_long_n * inv_f_scale);
            z_new(static_cast<int>(2 * i)) = proj.fx_n;
            z_new(static_cast<int>(2 * i + 1)) = proj.fy_n;
          }
          z_new(kDynNu - 1) =
              std::clamp(u_tilde(kDynNu - 1), 0.0, ws_.stage[k].v_max);
          ws_.dyn_z_u[k] = z_new;
          ws_.dyn_y_u[k] += u_hat - z_new;

          AccumulateInfNormResidual(r_prim, ws_.dyn_u[k] - z_new, 1.0,
                                    nonfinite);
          AccumulateInfNormResidual(norm_prim, ws_.dyn_u[k], 1.0, nonfinite);
          AccumulateInfNormResidual(norm_prim, z_new, 1.0, nonfinite);
          AccumulateInfNormResidual(
              r_dual, rho_dyn_u_vec.cwiseProduct(z_new - ws_.dyn_z_u_prev[k]),
              1.0, nonfinite);
          AccumulateInfNormResidual(norm_dual,
                                    rho_dyn_u_vec.cwiseProduct(ws_.dyn_y_u[k]),
                                    1.0, nonfinite);
          AccumulateInfNormResidual(
              norm_dual, dyn_r_mat_ * ws_.dyn_u[k] + ws_.dyn_r_vec[k], 1.0,
              nonfinite);
        }

        // State consensus projection (corridor, obstacles, velocity, progress).
        project_states(r_prim, r_dual, norm_prim, norm_dual, nonfinite);

        const double r_prim_norm = r_prim / (1.0 + norm_prim);
        const double r_dual_norm = r_dual / (1.0 + norm_dual);
        if (nonfinite || !std::isfinite(r_prim_norm) ||
            !std::isfinite(r_dual_norm)) {
          last_r_prim = std::numeric_limits<double>::infinity();
          last_r_dual = std::numeric_limits<double>::infinity();
          solve_ok = false;
          break;
        }
        last_r_prim = r_prim_norm;
        last_r_dual = r_dual_norm;
        if (r_prim_norm <= config_.primal_tolerance &&
            r_dual_norm <= config_.dual_tolerance) {
          converged = true;
          break;
        }
      }
    }

    if (solve_ok) {
      for (int k = 0; k <= kN && solve_ok; ++k) {
        if (!ws_.x[k].allFinite() || !ws_.z_x[k].allFinite() ||
            !ws_.y_x[k].allFinite()) {
          solve_ok = false;
        }
      }
      for (int k = 0; k < kN && solve_ok; ++k) {
        if (!ws_.dyn_z_u[k].allFinite() || !ws_.dyn_y_u[k].allFinite()) {
          solve_ok = false;
        }
      }
    }
    if (solve_ok) {
      // Self-consistent quasi-static load-transfer and battery-sag tightening:
      // if achieved body acceleration under cg_height_m > 0 unloads a wheel
      // further than the warm-start linearization assumed, or solved wheel
      // forces draw more current than the warm-start voltage assumed, tighten
      // `ws_.dyn_z_u[k]` onto the true sagged / load-transferred Disk ∩ Strip
      // set.
      const SwerveDynamicModel& dyn = *config_.dynamics;
      const std::size_t n_mod = dyn.module_count;
      for (int k = 0; k < kN; ++k) {
        DynStageConstraint& ds = ws_.dyn_stage[k];
        auto tighten_load_transfer = [&]() noexcept {
          if (!(dyn.cg_height_m > 0.0 && dyn.traction_coefficient > 0.0)) {
            return;
          }
          for (int lt_it = 0; lt_it < 4; ++lt_it) {
            const Eigen::Vector3d acc_b =
                w_body_scaled_ * ws_.dyn_z_u[k].head<kDynNu - 1>();
            const std::array<double, SwerveDynamicModel::kMaxModules> r_act =
                dyn.max_tire_forces_n(acc_b(0), acc_b(1),
                                      config_.dynamics_margin);
            bool needs_tighten = false;
            for (std::size_t i = 0; i < n_mod; ++i) {
              const double fx =
                  ws_.dyn_z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
              const double fy =
                  ws_.dyn_z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
              if (std::isfinite(r_act[i]) &&
                  std::hypot(fx, fy) > r_act[i] + 1e-4) {
                needs_tighten = true;
                break;
              }
            }
            if (!needs_tighten) break;
            for (std::size_t i = 0; i < n_mod; ++i) {
              WheelStageBound& wb = ds.wheels[i];
              wb.r_tire_n = r_act[i];
              if (wb.is_omni) {
                const WheelForceBounds bounds =
                    dyn.WheelLongitudinalForceBounds(i, wb.v_long_mps,
                                                     ds.supply_v);
                const double f_stall = std::max(
                    0.0,
                    std::min(std::abs(bounds.min_n), std::abs(bounds.max_n)));
                const double r_omni = std::isfinite(r_act[i])
                                          ? std::min(r_act[i], f_stall)
                                          : f_stall;
                wb.max_radius_n = r_omni;
                wb.min_long_n = -r_omni;
                wb.max_long_n = r_omni;
              } else {
                wb.max_radius_n = r_act[i];
              }
              const double fx =
                  ws_.dyn_z_u[k](static_cast<int>(2 * i)) * force_scale_n_;
              const double fy =
                  ws_.dyn_z_u[k](static_cast<int>(2 * i + 1)) * force_scale_n_;
              const WheelForce2D p = ProjectDiskIntersectStrip(
                  fx, fy, wb.ux, wb.uy, wb.max_radius_n, wb.min_long_n,
                  wb.max_long_n);
              ws_.dyn_z_u[k](static_cast<int>(2 * i)) = p.fx_n * inv_f_scale;
              ws_.dyn_z_u[k](static_cast<int>(2 * i + 1)) =
                  p.fy_n * inv_f_scale;
            }
          }
        };
        tighten_load_transfer();

        std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
        std::array<double, SwerveDynamicModel::kMaxModules> f_long{};
        const auto eval_sag = [&](const DynControlVec& z_cand) noexcept {
          for (std::size_t i = 0; i < n_mod; ++i) {
            const WheelStageBound& wb = ds.wheels[i];
            v_long[i] = wb.v_long_mps;
            const double fx = z_cand(static_cast<int>(2 * i)) * force_scale_n_;
            const double fy =
                z_cand(static_cast<int>(2 * i + 1)) * force_scale_n_;
            f_long[i] =
                wb.is_omni ? std::hypot(fx, fy) : (wb.ux * fx + wb.uy * fy);
          }
          return dyn.PredictSupplyVoltageFromWheelForces(f_long, v_long,
                                                         supply_voltage_v);
        };
        const double v_act0 = eval_sag(ws_.dyn_z_u[k]);
        if (v_act0 < ds.supply_v - 1e-4) {
          const DynControlVec z_orig = ws_.dyn_z_u[k];
          double lo = v_act0;
          double hi = ds.supply_v;
          auto project_at_v = [&](double v_bus, DynControlVec& z_out) noexcept {
            z_out = z_orig;
            for (std::size_t i = 0; i < n_mod; ++i) {
              WheelStageBound& wb = ds.wheels[i];
              const WheelForceBounds bounds =
                  dyn.WheelLongitudinalForceBounds(i, wb.v_long_mps, v_bus);
              if (wb.is_omni) {
                const double f_stall = std::max(
                    0.0,
                    std::min(std::abs(bounds.min_n), std::abs(bounds.max_n)));
                const double r_omni = std::isfinite(wb.r_tire_n)
                                          ? std::min(wb.r_tire_n, f_stall)
                                          : f_stall;
                wb.max_radius_n = r_omni;
                wb.min_long_n = -r_omni;
                wb.max_long_n = r_omni;
              } else {
                wb.max_radius_n = wb.r_tire_n;
                wb.min_long_n = bounds.min_n;
                wb.max_long_n = bounds.max_n;
              }
              const WheelForce2D p = ProjectDiskIntersectStrip(
                  z_orig(static_cast<int>(2 * i)) * force_scale_n_,
                  z_orig(static_cast<int>(2 * i + 1)) * force_scale_n_, wb.ux,
                  wb.uy, wb.max_radius_n, wb.min_long_n, wb.max_long_n);
              z_out(static_cast<int>(2 * i)) = p.fx_n * inv_f_scale;
              z_out(static_cast<int>(2 * i + 1)) = p.fy_n * inv_f_scale;
            }
          };
          DynControlVec z_mid = z_orig;
          for (int b_it = 0; b_it < 8; ++b_it) {
            const double mid = 0.5 * (lo + hi);
            project_at_v(mid, z_mid);
            const double v_mid = eval_sag(z_mid);
            if (v_mid >= mid) {
              lo = mid;
            } else {
              hi = mid;
            }
          }
          project_at_v(lo, ws_.dyn_z_u[k]);
          ds.supply_v = lo;
          // Re-check load transfer after sag clamping: shrinking wheel forces
          // only lowers current (never re-violating sag) while keeping unloaded
          // wheels strictly within the post-sag normal-force friction circle.
          tighten_load_transfer();
        }
        if (!ws_.dyn_z_u[k].allFinite()) {
          solve_ok = false;
          break;
        }
      }
    }
  } else {
    // =========================================================================
    // 7S/8S. Fast Scalar 4-Input Single-Factorization Riccati-ADMM.
    // =========================================================================
    ControlVec rho_scal_u_vec;
    rho_scal_u_vec << rho_a, rho_a, rho_a, rho_vs;
    const ControlMat rho_i_u = rho_scal_u_vec.asDiagonal();

    StateMat P = ws_.q_mat[kN] + stage_rho_x_mat(kN);
    for (int k = kN - 1; k >= 0; --k) {
      const StateMat Q_tilde =
          (k == 0) ? ws_.q_mat[0] : (ws_.q_mat[k] + stage_rho_x_mat(k));
      const ControlMat R_tilde = ws_.r_mat[k] + rho_i_u;
      const Eigen::Matrix<double, kNu, kNx> BtP = b_dyn_.transpose() * P;
      ControlMat H = R_tilde + BtP * b_dyn_;
      H = 0.5 * (H + H.transpose());

      const Eigen::LLT<ControlMat> llt(H);
      if (llt.info() != Eigen::Success) {
        solve_ok = false;
        break;
      }
      const ControlMat H_inv = llt.solve(ControlMat::Identity());
      const GainMat M = BtP * a_dyn_;
      const GainMat K = H_inv * M;
      const StateMat A_cl = a_dyn_ - b_dyn_ * K;

      ws_.h_inv[k] = H_inv;
      ws_.k_gain[k] = K;
      ws_.a_cl_t[k] = A_cl.transpose();

      P = Q_tilde + A_cl.transpose() * P * A_cl + K.transpose() * R_tilde * K;
      P = 0.5 * (P + P.transpose());
    }

    if (solve_ok) {
      for (int iter = 0; iter < config_.max_iterations; ++iter) {
        iters_done = iter + 1;

        StateVec p =
            ws_.q_vec[kN] - apply_stage_rho_x(kN, ws_.z_x[kN] - ws_.y_x[kN]);
        for (int k = kN - 1; k >= 0; --k) {
          const ControlVec r_tilde =
              ws_.r_vec[k] -
              rho_scal_u_vec.cwiseProduct(ws_.z_u[k] - ws_.y_u[k]);
          const ControlVec g = r_tilde + b_dyn_.transpose() * p;
          ws_.d_ff[k].noalias() = ws_.h_inv[k] * g;
          if (k > 0) {
            const StateVec q_tilde =
                ws_.q_vec[k] - apply_stage_rho_x(k, ws_.z_x[k] - ws_.y_x[k]);
            const StateVec p_next = p;
            p = q_tilde + ws_.a_cl_t[k] * p_next -
                ws_.k_gain[k].transpose() * r_tilde;
          }
        }

        ws_.x[0] = x0;
        for (int k = 0; k < kN; ++k) {
          ws_.u[k].noalias() = -ws_.k_gain[k] * ws_.x[k] - ws_.d_ff[k];
          ws_.x[k + 1].noalias() = a_dyn_ * ws_.x[k] + b_dyn_ * ws_.u[k];
        }

        double r_prim = 0.0;
        double r_dual = 0.0;
        double norm_prim = 0.0;
        double norm_dual = 0.0;
        bool nonfinite = false;

        for (int k = 0; k < kN; ++k) {
          ws_.z_u_prev[k] = ws_.z_u[k];
          const ControlVec u_hat =
              kAdmmRelax * ws_.u[k] + (1.0 - kAdmmRelax) * ws_.z_u_prev[k];
          const ControlVec u_tilde = u_hat + ws_.y_u[k];
          if (!u_tilde.allFinite()) {
            nonfinite = true;
            break;
          }
          double ax = u_tilde(0);
          double ay = u_tilde(1);
          double alpha = u_tilde(2);
          ClampDisk2D(ax, ay, ws_.stage[k].a_max);
          alpha = std::clamp(alpha, -config_.max_angular_accel_radps2,
                             config_.max_angular_accel_radps2);
          const double vs = std::clamp(u_tilde(3), 0.0, ws_.stage[k].v_max);
          ws_.z_u[k] << ax, ay, alpha, vs;

          ws_.y_u[k] += u_hat - ws_.z_u[k];
          AccumulateInfNormResidual(r_prim, ws_.u[k] - ws_.z_u[k], 1.0,
                                    nonfinite);
          AccumulateInfNormResidual(norm_prim, ws_.u[k], 1.0, nonfinite);
          AccumulateInfNormResidual(norm_prim, ws_.z_u[k], 1.0, nonfinite);
          AccumulateInfNormResidual(
              r_dual, rho_scal_u_vec.cwiseProduct(ws_.z_u[k] - ws_.z_u_prev[k]),
              1.0, nonfinite);
          AccumulateInfNormResidual(norm_dual,
                                    rho_scal_u_vec.cwiseProduct(ws_.y_u[k]),
                                    1.0, nonfinite);
          AccumulateInfNormResidual(norm_dual,
                                    ws_.r_mat[k] * ws_.u[k] + ws_.r_vec[k], 1.0,
                                    nonfinite);
        }

        project_states(r_prim, r_dual, norm_prim, norm_dual, nonfinite);

        const double r_prim_norm = r_prim / (1.0 + norm_prim);
        const double r_dual_norm = r_dual / (1.0 + norm_dual);
        if (nonfinite || !std::isfinite(r_prim_norm) ||
            !std::isfinite(r_dual_norm)) {
          last_r_prim = std::numeric_limits<double>::infinity();
          last_r_dual = std::numeric_limits<double>::infinity();
          solve_ok = false;
          break;
        }
        last_r_prim = r_prim_norm;
        last_r_dual = r_dual_norm;
        if (r_prim_norm <= config_.primal_tolerance &&
            r_dual_norm <= config_.dual_tolerance) {
          converged = true;
          break;
        }
      }
    }

    if (solve_ok) {
      for (int k = 0; k <= kN && solve_ok; ++k) {
        if (!ws_.x[k].allFinite() || !ws_.z_x[k].allFinite() ||
            !ws_.y_x[k].allFinite()) {
          solve_ok = false;
        }
      }
      for (int k = 0; k < kN && solve_ok; ++k) {
        if (!ws_.z_u[k].allFinite() || !ws_.y_u[k].allFinite()) {
          solve_ok = false;
        }
      }
    }
  }

  out.primal_residual =
      solve_ok ? last_r_prim : std::numeric_limits<double>::infinity();
  out.dual_residual =
      solve_ok ? last_r_dual : std::numeric_limits<double>::infinity();
  out.iteration_cap_hit =
      solve_ok && !converged && (iters_done >= config_.max_iterations);

  const double v_max_0 = ws_.stage[0].v_max;
  const double a_max_0 = ws_.stage[0].a_max;
  double vx_cmd_f = 0.0;
  double vy_cmd_f = 0.0;
  double omega_cmd = 0.0;

  if (solve_ok) {
    // 9. Roll out exact feasible predicted horizon and extract stage-0 command.
    StateVec x_roll = x0;
    for (int k = 0; k <= kN; ++k) {
      MpccPredictedStep& ps = predicted_horizon_[k];
      ps = {};
      ps.x_m = x_roll(0);
      ps.y_m = x_roll(1);
      ps.heading_rad = x_roll(2);
      ps.vx_mps = x_roll(3);
      ps.vy_mps = x_roll(4);
      ps.omega_radps = x_roll(5);
      ps.s_m = x_roll(6);
      if (k < kN) {
        if (config_.dynamics) {
          const DynControlVec& zk = ws_.dyn_z_u[k];
          const DynStageConstraint& ds = ws_.dyn_stage[k];
          const Eigen::Vector3d acc_b = w_body_scaled_ * zk.head<kDynNu - 1>();
          double ax_f = 0.0;
          double ay_f = 0.0;
          RotateToField(acc_b(0), acc_b(1), ds.yaw_rad, ax_f, ay_f);
          ps.ax_field_mps2 = ax_f;
          ps.ay_field_mps2 = ay_f;
          ps.alpha_radps2 = acc_b(2);
          ps.vs_mps = zk(kDynNu - 1);
          ps.supply_voltage_v = ds.supply_v;
          for (std::size_t i = 0; i < SwerveDynamicModel::kMaxModules; ++i) {
            ps.wheel_forces[i] = {
                zk(static_cast<int>(2 * i)) * force_scale_n_,
                zk(static_cast<int>(2 * i + 1)) * force_scale_n_};
            ps.wheel_max_radius_n[i] = ds.wheels[i].max_radius_n;
            ps.wheel_min_long_n[i] = ds.wheels[i].min_long_n;
            ps.wheel_max_long_n[i] = ds.wheels[i].max_long_n;
            ps.wheel_dir_x[i] = ds.wheels[i].ux;
            ps.wheel_dir_y[i] = ds.wheels[i].uy;
          }
          // Save damped achieved body accelerations for next tick's quasi-
          // static load-transfer linearization.
          warm_ax_b_[k] = 0.5 * ds.ax_b_lin + 0.5 * acc_b(0);
          warm_ay_b_[k] = 0.5 * ds.ay_b_lin + 0.5 * acc_b(1);
          x_roll = a_dyn_ * x_roll + ws_.dyn_b[k] * zk;
        } else {
          const ControlVec& zk = ws_.z_u[k];
          ps.ax_field_mps2 = zk(0);
          ps.ay_field_mps2 = zk(1);
          ps.alpha_radps2 = zk(2);
          ps.vs_mps = zk(3);
          x_roll = a_dyn_ * x_roll + b_dyn_ * zk;
        }
      }
    }
    has_predicted_horizon_ = true;

    const double ax0 = predicted_horizon_[0].ax_field_mps2;
    const double ay0 = predicted_horizon_[0].ay_field_mps2;
    const double alpha0 = predicted_horizon_[0].alpha_radps2;
    vx_cmd_f = vx_f + ax0 * step_dt_s;
    vy_cmd_f = vy_f + ay0 * step_dt_s;
    omega_cmd = measured_omega_radps + alpha0 * step_dt_s;
    ClampDisk2D(vx_cmd_f, vy_cmd_f, v_max_0);
    omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);

    // 10. Save horizon for next tick's warm-start.
    for (int k = 0; k <= kN; ++k) {
      warm_x_[k] = ws_.x[k];
      warm_y_x_[k] = ws_.y_x[k];
    }
    for (int k = 0; k < kN; ++k) {
      if (config_.dynamics) {
        warm_dyn_u_[k] = ws_.dyn_z_u[k];
        warm_dyn_y_u_[k] = ws_.dyn_y_u[k];
      } else {
        warm_u_[k] = ws_.z_u[k];
        warm_y_u_[k] = ws_.y_u[k];
      }
    }
    has_warm_start_ = true;
    out.used_fallback = false;
    out.iterations = iters_done;
  } else {
    // Deterministic closed-form spatial contouring fallback.
    const double rem = std::max(0.0, total_len - s0);
    const double v_fwd = std::min(
        {v_max_0, ref0.speed_hint_mps, std::sqrt(2.0 * a_max_0 * rem)});
    const double v_lat = -config_.fallback_contour_gain * contour_err0;
    const double nx0 = -sin_t0;
    const double ny0 = cos_t0;
    double vx_des = v_fwd * cos_t0 + v_lat * nx0;
    double vy_des = v_fwd * sin_t0 + v_lat * ny0;
    ClampDisk2D(vx_des, vy_des, v_max_0);
    const double omega_des =
        std::clamp(config_.fallback_heading_gain * heading_err0, -w_max_global,
                   w_max_global);

    if (step_dt_s < 1e-6) {
      // Sub-microsecond tick: avoid overflow in (v_des - v) / dt by clamping
      // velocity delta directly.
      double dvx = vx_des - vx_f;
      double dvy = vy_des - vy_f;
      ClampDisk2D(dvx, dvy, a_max_0 * step_dt_s);
      const double domega =
          std::clamp(omega_des - measured_omega_radps,
                     -config_.max_angular_accel_radps2 * step_dt_s,
                     config_.max_angular_accel_radps2 * step_dt_s);
      vx_cmd_f = vx_f + dvx;
      vy_cmd_f = vy_f + dvy;
      omega_cmd = measured_omega_radps + domega;
    } else {
      double ax0 = (vx_des - vx_f) / step_dt_s;
      double ay0 = (vy_des - vy_f) / step_dt_s;
      double alpha0 = (omega_des - measured_omega_radps) / step_dt_s;
      if (config_.dynamics) {
        const ChassisAccel proj = config_.dynamics->ProjectAccelerationField(
            myaw, vx_f, vy_f, measured_omega_radps, ax0, ay0, alpha0,
            supply_voltage_v);
        ax0 = proj.ax_mps2;
        ay0 = proj.ay_mps2;
        alpha0 = proj.alpha_radps2;
      } else {
        ClampDisk2D(ax0, ay0, a_max_0);
        alpha0 = std::clamp(alpha0, -config_.max_angular_accel_radps2,
                            config_.max_angular_accel_radps2);
      }
      vx_cmd_f = vx_f + ax0 * step_dt_s;
      vy_cmd_f = vy_f + ay0 * step_dt_s;
      omega_cmd = measured_omega_radps + alpha0 * step_dt_s;
    }
    ClampDisk2D(vx_cmd_f, vy_cmd_f, v_max_0);
    omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);
    has_warm_start_ = false;
    has_predicted_horizon_ = false;
    out.used_fallback = true;
    out.iterations = iters_done;
  }

  // Final fail-closed finiteness guard before publishing velocities.
  if (!std::isfinite(vx_cmd_f) || !std::isfinite(vy_cmd_f) ||
      !std::isfinite(omega_cmd)) {
    vx_cmd_f = 0.0;
    vy_cmd_f = 0.0;
    omega_cmd = 0.0;
    has_warm_start_ = false;
    has_predicted_horizon_ = false;
    out.used_fallback = true;
    out.primal_residual = std::numeric_limits<double>::infinity();
    out.dual_residual = std::numeric_limits<double>::infinity();
  }

  if (frame == SpeedsFrame::kRobot) {
    RotateToRobot(vx_cmd_f, vy_cmd_f, myaw, out.vx_mps, out.vy_mps);
  } else {
    out.vx_mps = vx_cmd_f;
    out.vy_mps = vy_cmd_f;
  }
  out.omega_radps = omega_cmd;
  if (!std::isfinite(out.vx_mps) || !std::isfinite(out.vy_mps) ||
      !std::isfinite(out.omega_radps)) {
    out.vx_mps = 0.0;
    out.vy_mps = 0.0;
    out.omega_radps = 0.0;
    has_warm_start_ = false;
    has_predicted_horizon_ = false;
    out.used_fallback = true;
    out.primal_residual = std::numeric_limits<double>::infinity();
    out.dual_residual = std::numeric_limits<double>::infinity();
  }
  s_hint_ = s0;
  return out;
}

}  // namespace talos::trajectory
