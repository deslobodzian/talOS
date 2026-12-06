#include "talOS/trajectory/mpcc_controller.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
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

void RequirePositive(double value, const char* name) {
  if (!(std::isfinite(value) && value > 0.0)) {
    throw std::invalid_argument(std::string("MpccController: ") + name +
                                " must be finite and positive");
  }
}

void ClampDisk2D(double& x, double& y, double radius) noexcept {
  const double norm = std::hypot(x, y);
  if (norm > radius && norm > 0.0) {
    const double scale = radius / norm;
    x *= scale;
    y *= scale;
  }
}

// Rotates a 2D vector from robot frame to field frame (by +yaw) or from field
// frame to robot frame (by -yaw).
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

// Evaluates exact 2D proximal objective:
//   0.5 * rho * ||p - p_tilde||^2 + sum_i weight_i * max(0, rhs_i - a_i^T p).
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
// allocations, exact to machine precision even when obstacle normal is
// collinear/opposing the corridor normal.
void ProjectPositionSoft2D(double px, double py, double rho, double ref_x,
                           double ref_y, double nx, double ny,
                           double corridor_m, double w_corr,
                           const std::array<double, 2>& obs_ax,
                           const std::array<double, 2>& obs_ay,
                           const std::array<double, 2>& obs_rhs, int obs_count,
                           double w_obs, double& out_x,
                           double& out_y) noexcept {
  // Fast path (no active obstacle): exact 1D soft-thresholding along normal.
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

  // Express corridor band |n^T(p - ref)| <= corridor_m as two unit half-spaces:
  //   0: (-n)^T p >= -(n^T ref + corridor_m)   (upper wall: e <= +corridor_m)
  //   1: (+n)^T p >=  (n^T ref - corridor_m)   (lower wall: e >= -corridor_m)
  // and obstacles as half-spaces 2..(2 + obs_count - 1).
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

  // 2. Single active kink line: corridor walls (hs[0], hs[1]).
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

  // 3. Single active kink line: obstacle lines (hs[2], hs[3]).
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
      if (i == 0 && j == 1) continue;  // parallel corridor walls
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
  if (config_.max_iterations <= 0) {
    throw std::invalid_argument(
        "MpccController: max_iterations must be positive");
  }
  RequirePositive(config_.primal_tolerance, "primal_tolerance");
  RequirePositive(config_.dual_tolerance, "dual_tolerance");
  RequirePositive(config_.fallback_contour_gain, "fallback_contour_gain");
  RequirePositive(config_.fallback_heading_gain, "fallback_heading_gain");

  if (config_.dynamics) {
    config_.dynamics->Validate();
  }

  // Exact Zero-Order Hold discrete double-integrator + arc-length integrator:
  // x = [px, py, psi, vx, vy, omega, s], u = [ax, ay, alpha, v_s].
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

  reset();
}

void MpccController::reset() noexcept {
  s_hint_ = 0.0;
  stop_index_ = 0;
  has_warm_start_ = false;
  last_path_data_ = nullptr;
  last_path_size_ = 0;
  last_path_length_ = 0.0;
  for (auto& v : warm_x_) v.setZero();
  for (auto& v : warm_u_) v.setZero();
  for (auto& v : warm_y_x_) v.setZero();
  for (auto& v : warm_y_u_) v.setZero();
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
    out.used_fallback = true;
    return out;
  }

  // Convert measured linear velocity into field frame if caller supplied it in
  // robot frame.
  double vx_f = measured_vx_mps;
  double vy_f = measured_vy_mps;
  if (measured_frame == SpeedsFrame::kRobot) {
    RotateToField(measured_vx_mps, measured_vy_mps, myaw, vx_f, vy_f);
  }

  // Reset warm-start automatically if switched to a different path instance.
  const double total_len = path.total_length_m();
  if (path.samples().data() != last_path_data_ ||
      path.samples().size() != last_path_size_ ||
      total_len != last_path_length_) {
    reset();
    last_path_data_ = path.samples().data();
    last_path_size_ = path.samples().size();
    last_path_length_ = total_len;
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
    out.finished = true;
    out.used_fallback = false;
    out.iterations = 0;
    return out;
  }

  // Respect the next unvisited interior `stop = true` waypoint as a latched
  // horizon cap (prevents shortcutting reversal apexes such as out-and-back).
  // Once the robot arrives at `s_stop` at low speed, latch it passed and step
  // s0 / s_hint_ cleanly onto the outgoing leg so it never chatters back.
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

  // Align initial continuous heading to ref0.heading_rad so heading across the
  // horizon never hits a +-pi wrap jump.
  const double psi0_unwrapped =
      ref0.heading_rad + WrapAngle(myaw - ref0.heading_rad);
  StateVec x0;
  x0 << mx, my, psi0_unwrapped, vx_f, vy_f, measured_omega_radps, s0;

  // 4. Build warm-started linearization arc-lengths s_bar[0..N] and warm
  // positions/velocities (used for obstacle half-spaces and dynamic
  // projection).
  const double dt = config_.dt_s;
  const bool warm_close =
      has_warm_start_ && !just_released_stop &&
      std::hypot(mx - warm_x_[0](0), my - warm_x_[0](1)) <= 0.40 &&
      std::abs(s0 - warm_x_[0](6)) <= 0.50;

  if (warm_close) {
    // Shift previous horizon forward by cmd_dt_s.
    const double shift_steps = std::clamp(cmd_dt_s / dt, 0.0, 1.0);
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
      ws_.z_u[k] = (1.0 - frac) * warm_u_[idx0] + frac * warm_u_[idx1];
      ws_.y_u[k] = (1.0 - frac) * warm_y_u_[idx0] + frac * warm_y_u_[idx1];
    }
  } else {
    // Cold start (first tick, path change, or large shove/vision jump): roll
    // s_bar forward along speed_hint_mps and clear duals.
    ws_.s_bar[0] = s0;
    ws_.ws_px[0] = mx;
    ws_.ws_py[0] = my;
    ws_.z_x[0] = x0;
    ws_.y_x[0].setZero();
    double v_roll = std::max(0.0, cos_t0 * vx_f + sin_t0 * vy_f);
    for (int k = 0; k < kN; ++k) {
      const SpatialSample rk = path.sample(ws_.s_bar[k]);
      const double v_cap = std::min(v_max_global, rk.max_linear_mps);
      double v_target = std::min(v_cap, rk.speed_hint_mps);
      const double rem = active_end_s - ws_.s_bar[k];
      if (rem > config_.position_tolerance_m) {
        v_target = std::max(v_target, std::min(0.6, rem / dt));
      }
      const double a_roll = config_.max_linear_accel_mps2;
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
      ws_.z_x[k + 1] << rnext.x_m, rnext.y_m, rnext.heading_rad,
          v_roll * std::cos(rnext.tangent_rad),
          v_roll * std::sin(rnext.tangent_rad), 0.0, s_next;
      ws_.y_x[k + 1].setZero();
      ws_.z_u[k] << 0.0, 0.0, 0.0, (s_next - ws_.s_bar[k]) / dt;
      ws_.y_u[k].setZero();
    }
  }

  // Sample path references along s_bar[0..N].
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
    // Account for tangent-linearization sagitta on high-curvature corners so
    // the continuous curve-projected contour error stays inside rk.corridor_m.
    const double curv_margin =
        std::min(0.15 * rk.corridor_m, 0.04 * std::abs(rk.curvature_radpm));
    sc.corridor_m = std::max(0.01, rk.corridor_m - curv_margin);
    sc.v_max = std::min(v_max_global, rk.max_linear_mps);
    sc.a_max =
        std::min(config_.max_linear_accel_mps2, rk.max_linear_accel_mps2);
    sc.obs_count = 0;
  }

  // Cap terminal stage speed when close to the active stop/end so the robot
  // cannot enter an unstoppable state even if v_max / a_max > horizon.
  {
    const double rem_n = std::max(0.0, active_end_s - ws_.s_bar[kN]);
    const double a_brake_est =
        config_.dynamics ? std::max(config_.max_linear_accel_mps2, 6.0)
                         : config_.max_linear_accel_mps2;
    const double v_brake_n = std::sqrt(2.0 * 0.9 * a_brake_est * rem_n);
    ws_.stage[kN].v_max = std::min(ws_.stage[kN].v_max, v_brake_n);
  }

  if (!obstacles.empty()) {
    for (const SpatialObstacle& obs : obstacles) {
      const double r_eff = obs.radius_m + config_.obstacle_margin_m;
      const double infl = r_eff + kObstacleInfluencePad_m;

      // Determine one consistent bypass side (+1 left / -1 right of path) for
      // this obstacle across the whole horizon.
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
        // When an obstacle intrudes into the corridor at stage k, relax the
        // corridor bound locally so the corridor wall never opposes the
        // obstacle bypass half-space.
        if (d_ref < r_eff + sc_k.corridor_m + 0.15) {
          const double obs_lat = std::abs(sc_k.nx * (obs.x_m - sc_k.ref_x) +
                                          sc_k.ny * (obs.y_m - sc_k.ref_y));
          sc_k.corridor_m = std::max(sc_k.corridor_m, r_eff + obs_lat + 0.15);
        }

        const double r_lat = sc_k.nx * rx + sc_k.ny * ry;
        // Bias radial vector decisively toward chosen bypass side whenever the
        // linearization point lies inside the obstacle's shadow, eliminating
        // dead-center brick-wall stalls while transitioning to the exact
        // radial tangent once clear laterally.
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

  // 6. Assemble stage quadratic costs Q_k, q_k, R_k, r_k.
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
      // Exact goal pose anchoring at end of path (or active stop waypoint):
      // (px, py, psi, s) -> active_end_ref and (vx, vy, omega) -> 0.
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

      // Contour error: c^T x + dc
      StateVec c_vec = StateVec::Zero();
      c_vec(0) = nx;
      c_vec(1) = ny;
      const double dc = -(nx * rk.x_m + ny * rk.y_m);
      Q.noalias() += wp_c * (c_vec * c_vec.transpose());
      q.noalias() += (wp_c * dc) * c_vec;

      // Lag error: l^T x + dl
      StateVec l_vec = StateVec::Zero();
      l_vec(0) = tx;
      l_vec(1) = ty;
      l_vec(6) = -1.0;
      const double dl = -(tx * rk.x_m + ty * rk.y_m) + s_k;
      Q.noalias() += wp_l * (l_vec * l_vec.transpose());
      q.noalias() += (wp_l * dl) * l_vec;

      // Heading error: h^T x + dh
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
      ControlMat R = ControlMat::Zero();
      R(0, 0) = ra;
      R(1, 1) = ra;
      R(2, 2) = ralpha;
      R(3, 3) = rvs;
      ws_.r_mat[k] = R;

      ControlVec r = ControlVec::Zero();
      // Linear progress reward while not yet at active stop/end.
      if (!at_end) {
        r(3) = -qs;
      }
      ws_.r_vec[k] = r;
    }
  }

  // 7. Single-Factorization Riccati matrix backward pass (ONCE per tick).
  // Scale control ADMM penalty rho_u relative to state penalty rho_x so R_tilde
  // is not dominated by rho_x when accel_weight << contour_weight.
  const double rho_x = config_.admm_rho;
  const double rho_u = 0.1 * config_.admm_rho;
  constexpr double kAdmmRelax = 1.5;
  const StateMat rho_i_x = rho_x * StateMat::Identity();
  const ControlMat rho_i_u = rho_u * ControlMat::Identity();

  StateMat P = ws_.q_mat[kN] + rho_i_x;
  bool factor_ok = true;
  for (int k = kN - 1; k >= 0; --k) {
    const StateMat Q_tilde = (k == 0) ? ws_.q_mat[0] : (ws_.q_mat[k] + rho_i_x);
    const ControlMat R_tilde = ws_.r_mat[k] + rho_i_u;
    const Eigen::Matrix<double, kNu, kNx> BtP = b_dyn_.transpose() * P;
    ControlMat H = R_tilde + BtP * b_dyn_;
    H = 0.5 * (H + H.transpose());

    const Eigen::LLT<ControlMat> llt(H);
    if (llt.info() != Eigen::Success) {
      factor_ok = false;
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

  // Freeze per-stage kinematics snapshot for dynamic-model projection inside
  // the ADMM loop so the projection set is fixed across iterations (stage 0
  // uses exact measured state).
  std::array<double, kN> dyn_yaw{};
  std::array<double, kN> dyn_vx{};
  std::array<double, kN> dyn_vy{};
  std::array<double, kN> dyn_omega{};
  if (config_.dynamics) {
    dyn_yaw[0] = myaw;
    dyn_vx[0] = vx_f;
    dyn_vy[0] = vy_f;
    dyn_omega[0] = measured_omega_radps;
    for (int k = 1; k < kN; ++k) {
      dyn_yaw[k] = ws_.z_x[k](2);
      dyn_vx[k] = ws_.z_x[k](3);
      dyn_vy[k] = ws_.z_x[k](4);
      dyn_omega[k] = ws_.z_x[k](5);
    }
  }

  // 8. ADMM loop using pre-factored Riccati gains (pure vector ops).
  int iters_done = 0;
  bool solve_ok = factor_ok;
  if (solve_ok) {
    for (int iter = 0; iter < config_.max_iterations; ++iter) {
      iters_done = iter + 1;

      // Backward vector sweep for affine LQR terms d_ff[k].
      StateVec p = ws_.q_vec[kN] - rho_x * (ws_.z_x[kN] - ws_.y_x[kN]);
      for (int k = kN - 1; k >= 0; --k) {
        const ControlVec r_tilde =
            ws_.r_vec[k] - rho_u * (ws_.z_u[k] - ws_.y_u[k]);
        const ControlVec g = r_tilde + b_dyn_.transpose() * p;
        ws_.d_ff[k].noalias() = ws_.h_inv[k] * g;
        if (k > 0) {
          const StateVec q_tilde =
              ws_.q_vec[k] - rho_x * (ws_.z_x[k] - ws_.y_x[k]);
          const StateVec p_next = p;
          p = q_tilde + ws_.a_cl_t[k] * p_next -
              ws_.k_gain[k].transpose() * r_tilde;
        }
      }

      // Forward rollout.
      ws_.x[0] = x0;
      for (int k = 0; k < kN; ++k) {
        ws_.u[k].noalias() = -ws_.k_gain[k] * ws_.x[k] - ws_.d_ff[k];
        ws_.x[k + 1].noalias() = a_dyn_ * ws_.x[k] + b_dyn_ * ws_.u[k];
      }

      // Over-relaxed z-projection and dual update.
      double r_prim = 0.0;
      double r_dual = 0.0;

      for (int k = 0; k < kN; ++k) {
        ws_.z_u_prev[k] = ws_.z_u[k];
        const ControlVec u_hat =
            kAdmmRelax * ws_.u[k] + (1.0 - kAdmmRelax) * ws_.z_u_prev[k];
        const ControlVec u_tilde = u_hat + ws_.y_u[k];
        double ax = u_tilde(0);
        double ay = u_tilde(1);
        double alpha = u_tilde(2);
        if (config_.dynamics) {
          const ChassisAccel proj = config_.dynamics->ProjectAccelerationField(
              dyn_yaw[k], dyn_vx[k], dyn_vy[k], dyn_omega[k], ax, ay, alpha,
              supply_voltage_v);
          ax = proj.ax_mps2;
          ay = proj.ay_mps2;
          alpha = proj.alpha_radps2;
        } else {
          ClampDisk2D(ax, ay, ws_.stage[k].a_max);
          alpha = std::clamp(alpha, -config_.max_angular_accel_radps2,
                             config_.max_angular_accel_radps2);
        }
        const double vs = std::clamp(u_tilde(3), 0.0, ws_.stage[k].v_max);
        ws_.z_u[k] << ax, ay, alpha, vs;

        ws_.y_u[k] += u_hat - ws_.z_u[k];
        r_prim =
            std::max(r_prim, (ws_.u[k] - ws_.z_u[k]).lpNorm<Eigen::Infinity>());
        r_dual = std::max(
            r_dual,
            rho_u * (ws_.z_u[k] - ws_.z_u_prev[k]).lpNorm<Eigen::Infinity>());
      }

      ws_.z_x[0] = x0;
      ws_.y_x[0].setZero();
      for (int k = 1; k <= kN; ++k) {
        ws_.z_x_prev[k] = ws_.z_x[k];
        const StateVec x_hat =
            kAdmmRelax * ws_.x[k] + (1.0 - kAdmmRelax) * ws_.z_x_prev[k];
        const StateVec x_tilde = x_hat + ws_.y_x[k];
        const StageConstraint& st = ws_.stage[k];

        double zx = x_tilde(0);
        double zy = x_tilde(1);
        std::array<double, 2> obs_ax{};
        std::array<double, 2> obs_ay{};
        std::array<double, 2> obs_rhs{};
        for (int j = 0; j < st.obs_count; ++j) {
          obs_ax[j] = st.obs[j].ax;
          obs_ay[j] = st.obs[j].ay;
          obs_rhs[j] = st.obs[j].rhs;
        }
        ProjectPositionSoft2D(
            x_tilde(0), x_tilde(1), rho_x, st.ref_x, st.ref_y, st.nx, st.ny,
            st.corridor_m, config_.corridor_slack_weight, obs_ax, obs_ay,
            obs_rhs, st.obs_count, config_.obstacle_slack_weight, zx, zy);

        double zvx = x_tilde(3);
        double zvy = x_tilde(4);
        ClampDisk2D(zvx, zvy, st.v_max);
        const double zomega =
            std::clamp(x_tilde(5), -w_max_global, w_max_global);
        const double zs = std::clamp(x_tilde(6), 0.0, active_end_s);
        ws_.z_x[k] << zx, zy, x_tilde(2), zvx, zvy, zomega, zs;

        ws_.y_x[k] += x_hat - ws_.z_x[k];
        r_prim =
            std::max(r_prim, (ws_.x[k] - ws_.z_x[k]).lpNorm<Eigen::Infinity>());
        r_dual = std::max(
            r_dual,
            rho_x * (ws_.z_x[k] - ws_.z_x_prev[k]).lpNorm<Eigen::Infinity>());
      }

      if (!std::isfinite(r_prim) || !std::isfinite(r_dual)) {
        solve_ok = false;
        break;
      }
      if (r_prim <= config_.primal_tolerance &&
          r_dual <= config_.dual_tolerance) {
        break;
      }
    }
  }

  // Verify solution finiteness.
  if (solve_ok) {
    if (!ws_.z_u[0].allFinite() || !ws_.x[1].allFinite()) {
      solve_ok = false;
    }
  }

  const double v_max_0 = ws_.stage[0].v_max;
  const double a_max_0 = ws_.stage[0].a_max;
  double vx_cmd_f = 0.0;
  double vy_cmd_f = 0.0;
  double omega_cmd = 0.0;

  if (solve_ok) {
    // 9. Extract exact feasible first acceleration and integrate over cmd_dt_s.
    double ax0 = ws_.z_u[0](0);
    double ay0 = ws_.z_u[0](1);
    double alpha0 = ws_.z_u[0](2);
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
    vx_cmd_f = vx_f + ax0 * cmd_dt_s;
    vy_cmd_f = vy_f + ay0 * cmd_dt_s;
    omega_cmd = measured_omega_radps + alpha0 * cmd_dt_s;
    ClampDisk2D(vx_cmd_f, vy_cmd_f, v_max_0);
    omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);
    if (config_.dynamics) {
      const ChassisAccel final_proj =
          config_.dynamics->ProjectAccelerationField(
              myaw, vx_f, vy_f, measured_omega_radps,
              (vx_cmd_f - vx_f) / cmd_dt_s, (vy_cmd_f - vy_f) / cmd_dt_s,
              (omega_cmd - measured_omega_radps) / cmd_dt_s, supply_voltage_v);
      vx_cmd_f = vx_f + final_proj.ax_mps2 * cmd_dt_s;
      vy_cmd_f = vy_f + final_proj.ay_mps2 * cmd_dt_s;
      omega_cmd = measured_omega_radps + final_proj.alpha_radps2 * cmd_dt_s;
    }

    // 10. Save horizon for next tick's warm-start.
    for (int k = 0; k <= kN; ++k) {
      warm_x_[k] = ws_.x[k];
      warm_y_x_[k] = ws_.y_x[k];
    }
    for (int k = 0; k < kN; ++k) {
      warm_u_[k] = ws_.z_u[k];
      warm_y_u_[k] = ws_.y_u[k];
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

    double ax0 = (vx_des - vx_f) / cmd_dt_s;
    double ay0 = (vy_des - vy_f) / cmd_dt_s;
    double alpha0 = (omega_des - measured_omega_radps) / cmd_dt_s;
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
    vx_cmd_f = vx_f + ax0 * cmd_dt_s;
    vy_cmd_f = vy_f + ay0 * cmd_dt_s;
    omega_cmd = measured_omega_radps + alpha0 * cmd_dt_s;
    ClampDisk2D(vx_cmd_f, vy_cmd_f, v_max_0);
    omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);
    if (config_.dynamics) {
      const ChassisAccel final_proj =
          config_.dynamics->ProjectAccelerationField(
              myaw, vx_f, vy_f, measured_omega_radps,
              (vx_cmd_f - vx_f) / cmd_dt_s, (vy_cmd_f - vy_f) / cmd_dt_s,
              (omega_cmd - measured_omega_radps) / cmd_dt_s, supply_voltage_v);
      vx_cmd_f = vx_f + final_proj.ax_mps2 * cmd_dt_s;
      vy_cmd_f = vy_f + final_proj.ay_mps2 * cmd_dt_s;
      omega_cmd = measured_omega_radps + final_proj.alpha_radps2 * cmd_dt_s;
    }
    has_warm_start_ = false;
    out.used_fallback = true;
    out.iterations = iters_done;
  }

  if (frame == SpeedsFrame::kRobot) {
    RotateToRobot(vx_cmd_f, vy_cmd_f, myaw, out.vx_mps, out.vy_mps);
  } else {
    out.vx_mps = vx_cmd_f;
    out.vy_mps = vy_cmd_f;
  }
  out.omega_radps = omega_cmd;
  s_hint_ = s0;
  return out;
}

}  // namespace talos::trajectory
