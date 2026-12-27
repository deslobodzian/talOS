#include "frc/trajectory/mpcc_controller.h"

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <variant>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller_internal.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {
namespace {

constexpr double kMaxHeadingSlopeRadpm = 10.0;
constexpr double kEndSnapEps_m = 0.02;
constexpr double kObstacleInfluencePad_m = 0.70;
constexpr double kProjectBackwardWindow_m = 0.5;
constexpr double kProjectForwardWindow_m = 1.5;
constexpr double kStopReleaseAdvance_m = 1e-3;

template <typename Variant, typename Fn>
void VisitControlBuffers(Variant& ctrl, Fn&& fn) noexcept {
  if (auto* s = std::get_if<0>(&ctrl)) {
    fn(*s);
  } else if (auto* d = std::get_if<1>(&ctrl)) {
    fn(*d);
  }
}

}  // namespace

MpccController::MpccController(const MpccConfig& config) : config_(config) {
  detail::ValidateMpccConfig(config_);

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

  scalar_r_mat_.setZero();
  scalar_r_mat_(0, 0) = config_.accel_weight;
  scalar_r_mat_(1, 1) = config_.accel_weight;
  scalar_r_mat_(2, 2) = config_.angular_accel_weight;
  scalar_r_mat_(3, 3) = config_.progress_rate_weight;

  // Precompute constant body-frame wrench-to-acceleration map and wheel-force
  // cost matrix in normalized O(1) wheel-force coordinates
  // (`u_scaled = f / force_scale_n_`, where `force_scale_n_ = m*g / M`).
  w_body_scaled_.setZero();
  dyn_r_mat_.setZero();
  if (config_.dynamics) {
    ws_.ctrl.emplace<ControlBuffers<kDynNu>>();
    const SwerveDynamicModel& dyn = *config_.dynamics;
    const std::size_t n_mod = dyn.module_count;
    const double inv_m = 1.0 / dyn.mass_kg;
    const double inv_moi = 1.0 / dyn.effective_moi_kg_m2();
    force_scale_n_ = dyn.mass_kg * talos::dynamics::kGravityMps2 /
                     static_cast<double>(n_mod);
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

    accel_to_wheels_ =
        w_body_scaled_.transpose() *
        Eigen::Matrix3d(w_body_scaled_ * w_body_scaled_.transpose()).inverse();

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
  last_command_.reset();
  ClearCommandHistory();
  last_path_id_ = 0;
  for (auto& v : warm_x_) v.setZero();
  for (auto& v : warm_y_x_) v.setZero();
  VisitControlBuffers(ws_.ctrl, [](auto& c) noexcept {
    for (auto& v : c.warm_u) v.setZero();
    for (auto& v : c.warm_y_u) v.setZero();
  });
  warm_ax_b_.fill(0.0);
  warm_ay_b_.fill(0.0);
}

MpccOutput MpccController::step(const SpatialPath& path,
                                const MpccInput& input) noexcept {
  return step(path, input.measured_pose, input.measured_vx_mps,
              input.measured_vy_mps, input.measured_omega_radps, input.cmd_dt_s,
              input.output_frame, input.measured_frame, input.supply_voltage_v,
              input.max_linear_accel_mps2);
}

MpccOutput MpccController::step(
    const SpatialPath& path, const talos::geometry::SE2<double>& measured_pose,
    double measured_vx_mps, double measured_vy_mps, double measured_omega_radps,
    double cmd_dt_s, SpeedsFrame frame, SpeedsFrame measured_frame,
    double supply_voltage_v, double max_linear_accel_mps2) noexcept {
  MpccOutput out;
  const double mx = measured_pose.translation().x();
  const double my = measured_pose.translation().y();
  const double myaw = measured_pose.angle();

  // 1. Validate inputs fail-closed.
  if (path.empty() || !std::isfinite(mx) || !std::isfinite(my) ||
      !std::isfinite(myaw) || !std::isfinite(measured_vx_mps) ||
      !std::isfinite(measured_vy_mps) || !std::isfinite(measured_omega_radps) ||
      !(std::isfinite(cmd_dt_s) && cmd_dt_s > 0.0) ||
      !std::isfinite(supply_voltage_v) ||
      !std::isfinite(max_linear_accel_mps2)) {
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
    detail::RotateToField(measured_vx_mps, measured_vy_mps, myaw, vx_f, vy_f);
  }

  // Reset warm-start and projection hint automatically on any new path
  // generation (including in-place alliance flips or rebuilds with identical
  // sample count and length).
  const double total_len = path.total_length_m();
  if (path.id() != last_path_id_) {
    reset();
    last_path_id_ = path.id();
  }

  // 2. Monotone local projection onto the path, bounded to [prev_stop_s,
  // pre_stop_end_s] so forward search never jumps past an unvisited interior
  // `stop = true` waypoint onto a later or self-crossing leg, nor slips back
  // behind an already-released stop.
  const std::span<const double> stops = path.stop_arc_lengths();
  const double prev_stop_s = (stop_index_ > 0) ? stops[stop_index_ - 1] : 0.0;
  const double pre_stop_end_s =
      (stop_index_ < stops.size()) ? stops[stop_index_] : total_len;
  const double max_backward_m =
      std::min(kProjectBackwardWindow_m, std::max(0.0, s_hint_ - prev_stop_s));
  const double max_forward_m = std::min(
      kProjectForwardWindow_m, std::max(0.0, pre_stop_end_s - s_hint_));
  double s0 = path.project(mx, my, s_hint_, max_backward_m, max_forward_m);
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

  const double a_max_global =
      max_linear_accel_mps2 > 0.0
          ? std::min(config_.max_linear_accel_mps2, max_linear_accel_mps2)
          : config_.max_linear_accel_mps2;

  // 3. Terminal completion check.
  const SpatialSample end_ref = path.sample(total_len);
  const double dist_to_end = std::hypot(mx - end_ref.x_m, my - end_ref.y_m);
  const double yaw_to_end = std::abs(WrapAngle(myaw - end_ref.heading_rad));
  const double linear_speed = std::hypot(vx_f, vy_f);
  const bool at_terminal_pose =
      dist_to_end <= config_.position_tolerance_m &&
      yaw_to_end <= config_.yaw_tolerance_rad &&
      linear_speed <= config_.end_speed_tolerance_mps &&
      std::abs(measured_omega_radps) <= config_.end_omega_tolerance_radps;
  // When an unvisited interior stop remains, forward projection stayed clamped
  // to [prev_stop_s, pre_stop_end_s] so short/self-crossing loops never skip
  // it. Only allow immediate completion past unvisited interior stops on the
  // initial tick (before tracking any leg) when the robot starts already parked
  // at the terminal pose clearly outside the pre-stop leg's corridor.
  const double dist_to_pre_stop_m = std::hypot(dx0, dy0);
  const bool started_at_terminal =
      !has_warm_start_ && stop_index_ < stops.size() && at_terminal_pose &&
      dist_to_pre_stop_m >
          std::max(ref0_init.corridor_m, config_.position_tolerance_m) &&
      total_len - path.project(mx, my, s_hint_) <= config_.position_tolerance_m;
  if (started_at_terminal || (stop_index_ >= stops.size() && at_terminal_pose &&
                              total_len - s0 <= config_.position_tolerance_m)) {
    if (started_at_terminal) {
      s0 = total_len;
      out.progress_s_m = total_len;
      stop_index_ = stops.size();
    }
    s_hint_ = s0;
    has_predicted_horizon_ = false;
    ClearCommandHistory();
    out.finished = true;
    out.used_fallback = false;
    out.iterations = 0;
    return out;
  }

  // Latch interior `stop = true` waypoints until visited at low speed.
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
      const double next_end_s =
          (stop_index_ < stops.size()) ? stops[stop_index_] : total_len;
      s0 = std::min(next_end_s, s_stop + kStopReleaseAdvance_m);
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

  // Opt-in dead-time state prediction or uncompensated velocity_lag_s window
  // (never double-counting velocity_lag_compensation_s; bit-identical when
  // both compensation fields are 0.0).
  double plan_x = mx;
  double plan_y = my;
  double plan_yaw = myaw;
  double plan_vx = vx_f;
  double plan_vy = vy_f;
  double plan_omega = measured_omega_radps;
  double s0_plan = s0;
  const SpatialSample* plan_ref_ptr = &ref0;
  SpatialSample plan_ref_storage{};

  const double stage_a_max = std::min(a_max_global, ref0.max_linear_accel_mps2);
  if (config_.delay_compensation_s > 0.0) {
    const PredictedKinematicState pred = PredictDelayedState(
        PredictedKinematicState{.x_m = mx,
                                .y_m = my,
                                .yaw_rad = myaw,
                                .vx_mps = vx_f,
                                .vy_mps = vy_f,
                                .omega_radps = measured_omega_radps},
        stage_a_max, config_.max_angular_accel_radps2);
    plan_x = pred.x_m;
    plan_y = pred.y_m;
    plan_yaw = pred.yaw_rad;
    plan_vx = pred.vx_mps;
    plan_vy = pred.vy_mps;
    plan_omega = pred.omega_radps;
    const double delay_fwd =
        std::max(kProjectForwardWindow_m,
                 v_max_global * config_.delay_compensation_s + 0.5);
    const double max_delay_fwd =
        std::min(delay_fwd, std::max(0.0, active_end_s - s0));
    s0_plan = path.project(plan_x, plan_y, s0, /*backward_window_m=*/0.0,
                           max_delay_fwd);
    plan_ref_storage = path.sample(s0_plan);
    plan_ref_ptr = &plan_ref_storage;
  }
  if (last_command_) {
    // Bridge any unmodeled velocity lag/mismatch between the predicted/measured
    // velocity and the last un-leaded planned velocity (`last_command_`),
    // bounded relative to the measurement so a held robot never winds up.
    // On a matched compensated plant `last_command_ == plan_v`, so this term
    // vanishes (zero double-counting); under/over-compensation is cleanly
    // absorbed and damped. Bit-identical when compensation fields are 0.0.
    const double eff_window_s =
        std::max(config_.velocity_lag_s, config_.delay_compensation_s);
    double dvx = last_command_->vx_mps - plan_vx;
    double dvy = last_command_->vy_mps - plan_vy;
    detail::ClampDisk2D(dvx, dvy, config_.velocity_lag_s * stage_a_max);
    plan_vx += dvx;
    plan_vy += dvy;
    const double window_radps =
        config_.velocity_lag_s * config_.max_angular_accel_radps2;
    plan_omega += std::clamp(last_command_->omega_radps - plan_omega,
                             -window_radps, window_radps);
    if (config_.delay_compensation_s > 0.0) {
      double tot_dvx = plan_vx - vx_f;
      double tot_dvy = plan_vy - vy_f;
      detail::ClampDisk2D(tot_dvx, tot_dvy, eff_window_s * stage_a_max);
      plan_vx = vx_f + tot_dvx;
      plan_vy = vy_f + tot_dvy;
      const double tot_w = eff_window_s * config_.max_angular_accel_radps2;
      plan_omega = measured_omega_radps +
                   std::clamp(plan_omega - measured_omega_radps, -tot_w, tot_w);
    }
  }
  const SpatialSample& plan_ref0 = *plan_ref_ptr;
  const double cos_t0 = std::cos(plan_ref0.tangent_rad);
  const double sin_t0 = std::sin(plan_ref0.tangent_rad);

  const double psi0_unwrapped =
      plan_ref0.heading_rad + WrapAngle(plan_yaw - plan_ref0.heading_rad);
  StateVec x0;
  x0 << plan_x, plan_y, psi0_unwrapped, plan_vx, plan_vy, plan_omega, s0_plan;

  // 4. Build warm-started linearization arc-lengths and trajectories.
  const double dt = config_.dt_s;
  const bool warm_close =
      has_warm_start_ && !just_released_stop &&
      std::hypot(plan_x - warm_x_[0](0), plan_y - warm_x_[0](1)) <= 0.40 &&
      std::abs(s0_plan - warm_x_[0](6)) <= 0.50;

  if (warm_close) {
    const double shift_steps = std::clamp(step_dt_s / dt, 0.0, 1.0);
    ws_.s_bar[0] = s0_plan;
    ws_.ws_px[0] = plan_x;
    ws_.ws_py[0] = plan_y;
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
      VisitControlBuffers(ws_.ctrl, [&](auto& c) noexcept {
        c.z_u[k] = (1.0 - frac) * c.warm_u[idx0] + frac * c.warm_u[idx1];
        c.y_u[k] = (1.0 - frac) * c.warm_y_u[idx0] + frac * c.warm_y_u[idx1];
      });
      if (config_.dynamics) {
        ws_.dyn_stage[k].ax_b_lin =
            (1.0 - frac) * warm_ax_b_[idx0] + frac * warm_ax_b_[idx1];
        ws_.dyn_stage[k].ay_b_lin =
            (1.0 - frac) * warm_ay_b_[idx0] + frac * warm_ay_b_[idx1];
      }
    }
  } else {
    ws_.s_bar[0] = s0_plan;
    ws_.ws_px[0] = plan_x;
    ws_.ws_py[0] = plan_y;
    ws_.z_x[0] = x0;
    ws_.y_x[0].setZero();
    double v_roll = std::max(0.0, cos_t0 * plan_vx + sin_t0 * plan_vy);
    double a_roll = a_max_global;
    if (config_.dynamics) {
      const double mu = config_.dynamics->traction_coefficient;
      if (mu > 0.0) {
        a_roll = std::min(a_roll, 0.75 * mu * talos::dynamics::kGravityMps2 *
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

      VisitControlBuffers(ws_.ctrl, [&](auto& c) noexcept {
        c.z_u[k].setZero();
        c.z_u[k](c.z_u[k].size() - 1) = (s_next - ws_.s_bar[k]) / dt;
        c.y_u[k].setZero();
      });
      if (config_.dynamics) {
        const double ax_f_est =
            (vx_next - v_prev * std::cos(rk.tangent_rad)) / dt;
        const double ay_f_est =
            (vy_next - v_prev * std::sin(rk.tangent_rad)) / dt;
        double ax_b_est = 0.0;
        double ay_b_est = 0.0;
        detail::RotateToRobot(ax_f_est, ay_f_est,
                              (k == 0) ? plan_yaw : ws_.z_x[k](2), ax_b_est,
                              ay_b_est);
        ws_.dyn_stage[k].ax_b_lin = ax_b_est;
        ws_.dyn_stage[k].ay_b_lin = ay_b_est;
      }
    }
  }

  for (int k = 0; k <= kN; ++k) {
    ws_.refs[k] = path.sample(ws_.s_bar[k]);
  }

  // 5. Assemble stage constraints (corridor, velocity/accel caps, and active
  // obstacle half-spaces with consistent per-obstacle bypass side selection).
  const std::span<const SpatialObstacle> obstacles = path.obstacles();
  // Braking is planned at this share of the limit, leaving some to steer with.
  constexpr double kBrakeShare = 0.9;
  const double plan_speed_mps = std::hypot(plan_vx, plan_vy);
  for (int k = 0; k <= kN; ++k) {
    const SpatialSample& rk = ws_.refs[k];
    StageConstraint& sc = ws_.stage[k];
    sc.ref_x = rk.x_m;
    sc.ref_y = rk.y_m;
    sc.nx = -std::sin(rk.tangent_rad);
    sc.ny = std::cos(rk.tangent_rad);
    const double curv_margin_l = std::min(0.15 * rk.corridor_left_m,
                                          0.04 * std::abs(rk.curvature_radpm));
    const double curv_margin_r = std::min(0.15 * rk.corridor_right_m,
                                          0.04 * std::abs(rk.curvature_radpm));
    sc.corridor_left_m = std::max(0.01, rk.corridor_left_m - curv_margin_l);
    sc.corridor_right_m = std::max(0.01, rk.corridor_right_m - curv_margin_r);
    sc.v_max = std::min(v_max_global, rk.max_linear_mps);
    sc.a_max = std::min(a_max_global, rk.max_linear_accel_mps2);
    // The fastest the bend can be driven at that acceleration. Without this the
    // solver, which only weighs leaving the corridor against progress, enters
    // bends too fast to hold them. A turn from the corridor's outer edge to its
    // inner one widens the radius by at least the corridor's width. A bend met
    // too fast is braked for within the limit, never harder.
    if (rk.curvature_radpm != 0.0) {
      const double radius_m = 1.0 / std::abs(rk.curvature_radpm) +
                              rk.corridor_left_m + rk.corridor_right_m;
      const double reachable_mps =
          plan_speed_mps - kBrakeShare * sc.a_max * dt * k;
      sc.v_max = std::min(
          sc.v_max, std::max(std::sqrt(sc.a_max * radius_m), reachable_mps));
    }
    sc.obs_count = 0;
  }

  // Terminal braking speed cap so robot never enters an unstoppable state.
  {
    const double rem_n = std::max(0.0, active_end_s - ws_.s_bar[kN]);
    double a_brake_est = ws_.stage[kN].a_max;
    if (config_.dynamics) {
      const double mu = config_.dynamics->traction_coefficient;
      if (mu > 0.0) {
        a_brake_est =
            std::min(a_brake_est, 0.75 * mu * talos::dynamics::kGravityMps2 *
                                      config_.dynamics->traction_margin *
                                      config_.dynamics_margin);
      }
    }
    const double v_brake_n = std::sqrt(2.0 * kBrakeShare * a_brake_est * rem_n);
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
        const double robot_lat =
            sc_cl.nx * (plan_x - obs.x_m) + sc_cl.ny * (plan_y - obs.y_m) +
            0.25 * (sc_cl.nx * plan_vx + sc_cl.ny * plan_vy);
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
        const double max_corr =
            std::max(sc_k.corridor_left_m, sc_k.corridor_right_m);
        if (d_ref < r_eff + max_corr + 0.15) {
          const double obs_lat = std::abs(sc_k.nx * (obs.x_m - sc_k.ref_x) +
                                          sc_k.ny * (obs.y_m - sc_k.ref_y));
          const double widened = r_eff + obs_lat + 0.15;
          sc_k.corridor_left_m = std::max(sc_k.corridor_left_m, widened);
          sc_k.corridor_right_m = std::max(sc_k.corridor_right_m, widened);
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
                        (is_terminal && active_end_s - s0_plan <= 0.35);
    const double qpsi_k = qpsi * std::max(1.0, rk.heading_weight_scale);

    if (at_end) {
      const double wp = is_terminal ? q_term_p : std::max(qc, ql);
      const double wh = is_terminal ? (rk.heading_weight_scale > 1.0
                                           ? std::max(qpsi_k, q_term_psi)
                                           : q_term_psi)
                                    : qpsi_k;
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
      const double wh = is_terminal ? std::max(qpsi_k, q_term_psi) : qpsi_k;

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
      VisitControlBuffers(ws_.ctrl, [&](auto& c) noexcept {
        c.r_vec[k].setZero();
        c.r_vec[k](c.r_vec[k].size() - 1) = -qs_eff;
      });
    }
  }

  // 7-8. Solve the Riccati-ADMM QP (dynamic per-wheel or scalar acceleration).
  detail::AdmmSolveStats stats{};
  const bool solve_ok =
      config_.dynamics
          ? SolveDynamicAdmm(x0, s0_plan, active_end_s, plan_yaw, plan_vx,
                             plan_vy, plan_omega, w_max_global,
                             supply_voltage_v, stats)
          : SolveScalarAdmm(x0, s0_plan, active_end_s, w_max_global, stats);

  out.primal_residual = solve_ok ? stats.primal_residual
                                 : std::numeric_limits<double>::infinity();
  out.dual_residual =
      solve_ok ? stats.dual_residual : std::numeric_limits<double>::infinity();
  out.iteration_cap_hit = solve_ok && !stats.converged &&
                          (stats.iterations >= config_.max_iterations);

  const double v_max_0 = ws_.stage[0].v_max;
  const double a_max_0 = ws_.stage[0].a_max;
  double vx_plan_f = 0.0;
  double vy_plan_f = 0.0;
  double omega_plan = 0.0;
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
        if (const auto* dyn_ctrl =
                std::get_if<ControlBuffers<kDynNu>>(&ws_.ctrl)) {
          const DynControlVec& zk = dyn_ctrl->z_u[k];
          const DynStageConstraint& ds = ws_.dyn_stage[k];
          const Eigen::Vector3d acc_b = w_body_scaled_ * zk.head<kDynNu - 1>();
          double ax_f = 0.0;
          double ay_f = 0.0;
          detail::RotateToField(acc_b(0), acc_b(1), ds.yaw_rad, ax_f, ay_f);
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
        } else if (const auto* scal_ctrl =
                       std::get_if<ControlBuffers<kNu>>(&ws_.ctrl)) {
          const ControlVec& zk = scal_ctrl->z_u[k];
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
    ChassisSpeeds cmd_plan{};
    ChassisSpeeds cmd_out{};
    ApplyLeadFeedforward(plan_vx, plan_vy, plan_omega, ax0, ay0, alpha0,
                         step_dt_s, v_max_0, w_max_global, cmd_plan, cmd_out);
    vx_plan_f = cmd_plan.vx_mps;
    vy_plan_f = cmd_plan.vy_mps;
    omega_plan = cmd_plan.omega_radps;
    vx_cmd_f = cmd_out.vx_mps;
    vy_cmd_f = cmd_out.vy_mps;
    omega_cmd = cmd_out.omega_radps;

    // 10. Save horizon for next tick's warm-start.
    for (int k = 0; k <= kN; ++k) {
      warm_x_[k] = ws_.x[k];
      warm_y_x_[k] = ws_.y_x[k];
    }
    VisitControlBuffers(ws_.ctrl, [&](auto& c) noexcept {
      for (int k = 0; k < kN; ++k) {
        c.warm_u[k] = c.z_u[k];
        c.warm_y_u[k] = c.y_u[k];
      }
    });
    has_warm_start_ = true;
    out.used_fallback = false;
    out.iterations = stats.iterations;
  } else {
    // Deterministic closed-form spatial contouring fallback.
    const double rem = std::max(0.0, active_end_s - s0_plan);
    const double v_fwd = std::min(
        {v_max_0, plan_ref0.speed_hint_mps, std::sqrt(2.0 * a_max_0 * rem)});
    const double v_lat = -config_.fallback_contour_gain * contour_err0;
    const double nx0 = -sin_t0;
    const double ny0 = cos_t0;
    double vx_des = v_fwd * cos_t0 + v_lat * nx0;
    double vy_des = v_fwd * sin_t0 + v_lat * ny0;
    detail::ClampDisk2D(vx_des, vy_des, v_max_0);
    const double omega_des =
        std::clamp(config_.fallback_heading_gain * heading_err0, -w_max_global,
                   w_max_global);

    if (step_dt_s < 1e-6) {
      // Sub-microsecond tick: avoid overflow in (v_des - v) / dt by clamping
      // velocity delta directly.
      double dvx = vx_des - plan_vx;
      double dvy = vy_des - plan_vy;
      detail::ClampDisk2D(dvx, dvy, a_max_0 * step_dt_s);
      const double domega = std::clamp(
          omega_des - plan_omega, -config_.max_angular_accel_radps2 * step_dt_s,
          config_.max_angular_accel_radps2 * step_dt_s);
      vx_cmd_f = plan_vx + dvx;
      vy_cmd_f = plan_vy + dvy;
      omega_cmd = plan_omega + domega;
    } else {
      double ax0 = (vx_des - plan_vx) / step_dt_s;
      double ay0 = (vy_des - plan_vy) / step_dt_s;
      double alpha0 = (omega_des - plan_omega) / step_dt_s;
      detail::ClampDisk2D(ax0, ay0, a_max_0);
      alpha0 = std::clamp(alpha0, -config_.max_angular_accel_radps2,
                          config_.max_angular_accel_radps2);
      if (config_.dynamics) {
        const ChassisAccel proj = config_.dynamics->ProjectAccelerationField(
            plan_yaw, plan_vx, plan_vy, plan_omega, ax0, ay0, alpha0,
            supply_voltage_v);
        ax0 = proj.ax_mps2;
        ay0 = proj.ay_mps2;
        alpha0 = proj.alpha_radps2;
        detail::ClampDisk2D(ax0, ay0, a_max_0);
        alpha0 = std::clamp(alpha0, -config_.max_angular_accel_radps2,
                            config_.max_angular_accel_radps2);
      }
      vx_cmd_f = plan_vx + ax0 * step_dt_s;
      vy_cmd_f = plan_vy + ay0 * step_dt_s;
      omega_cmd = plan_omega + alpha0 * step_dt_s;
    }
    detail::ClampDisk2D(vx_cmd_f, vy_cmd_f, v_max_0);
    omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);
    has_warm_start_ = false;
    has_predicted_horizon_ = false;
    out.used_fallback = true;
    out.iterations = stats.iterations;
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
    detail::RotateToRobot(vx_cmd_f, vy_cmd_f, plan_yaw, out.vx_mps, out.vy_mps);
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
  if (out.used_fallback) {
    last_command_.reset();
    ClearCommandHistory();
  } else {
    last_command_ = ChassisSpeeds{vx_plan_f, vy_plan_f, omega_plan};
    if (config_.delay_compensation_s > 0.0) {
      RecordCommandHistory(step_dt_s, vx_cmd_f, vy_cmd_f, omega_cmd);
    }
  }
  s_hint_ = s0;
  return out;
}

template <typename Variant, typename Fn>
void VisitControlBuffers(Variant& ctrl, Fn&& fn) noexcept {
  if (auto* s = std::get_if<0>(&ctrl)) {
    fn(*s);
  } else if (auto* d = std::get_if<1>(&ctrl)) {
    fn(*d);
  }
}

}  // namespace frc::trajectory
