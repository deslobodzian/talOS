#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory {
namespace {

constexpr double kMinAlphaEps = 1e-9;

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

}  // namespace

namespace detail {

void ValidateMpccConfig(MpccConfig& config) {
  RequirePositive(config.dt_s, "dt_s");
  RequirePositive(config.max_linear_mps, "max_linear_mps");
  RequirePositive(config.max_linear_accel_mps2, "max_linear_accel_mps2");
  RequirePositive(config.max_angular_radps, "max_angular_radps");
  RequirePositive(config.max_angular_accel_radps2, "max_angular_accel_radps2");
  RequirePositive(config.position_tolerance_m, "position_tolerance_m");
  RequirePositive(config.yaw_tolerance_rad, "yaw_tolerance_rad");
  RequirePositive(config.end_speed_tolerance_mps, "end_speed_tolerance_mps");
  RequirePositive(config.end_omega_tolerance_radps,
                  "end_omega_tolerance_radps");
  RequirePositive(config.contour_weight, "contour_weight");
  RequirePositive(config.lag_weight, "lag_weight");
  RequirePositive(config.heading_weight, "heading_weight");
  RequirePositive(config.progress_weight, "progress_weight");
  RequirePositive(config.accel_weight, "accel_weight");
  RequirePositive(config.angular_accel_weight, "angular_accel_weight");
  RequirePositive(config.progress_rate_weight, "progress_rate_weight");
  RequirePositive(config.terminal_position_weight, "terminal_position_weight");
  RequirePositive(config.terminal_heading_weight, "terminal_heading_weight");
  RequirePositive(config.terminal_velocity_weight, "terminal_velocity_weight");
  RequirePositive(config.corridor_slack_weight, "corridor_slack_weight");
  RequirePositive(config.obstacle_slack_weight, "obstacle_slack_weight");
  RequirePositive(config.obstacle_margin_m, "obstacle_margin_m");
  RequirePositive(config.admm_rho, "admm_rho");
  if (config.max_iterations <= 0 ||
      config.max_iterations > kMaxMpccIterations) {
    throw std::invalid_argument(
        "MpccController: max_iterations must be in [1, " +
        std::to_string(kMaxMpccIterations) + "]");
  }
  RequirePositive(config.primal_tolerance, "primal_tolerance");
  RequirePositive(config.dual_tolerance, "dual_tolerance");
  if (!(std::isfinite(config.max_step_s) && config.max_step_s > 0.0 &&
        config.max_step_s <= 1.0)) {
    throw std::invalid_argument(
        "MpccController: max_step_s must be finite in (0, 1.0]");
  }
  RequirePositive(config.velocity_lag_s, "velocity_lag_s");
  if (!(std::isfinite(config.delay_compensation_s) &&
        config.delay_compensation_s >= 0.0 &&
        config.delay_compensation_s <= kMaxMpccDelayCompensationS)) {
    throw std::invalid_argument(
        "MpccController: delay_compensation_s must be finite in [0.0, 0.5]");
  }
  if (!(std::isfinite(config.velocity_lag_compensation_s) &&
        config.velocity_lag_compensation_s >= 0.0 &&
        config.velocity_lag_compensation_s <=
            kMaxMpccVelocityLagCompensationS)) {
    throw std::invalid_argument(
        "MpccController: velocity_lag_compensation_s must be finite in "
        "[0.0, 0.5]");
  }
  RequirePositive(config.fallback_contour_gain, "fallback_contour_gain");
  RequirePositive(config.fallback_heading_gain, "fallback_heading_gain");
  if (!(std::isfinite(config.dynamics_margin) && config.dynamics_margin > 0.0 &&
        config.dynamics_margin <= 1.0)) {
    throw std::invalid_argument(
        "MpccController: dynamics_margin must be finite in (0, 1]");
  }
  RequireNonNegative(config.wheel_force_balance_weight,
                     "wheel_force_balance_weight");
  if (config.dynamics) {
    config.dynamics->Validate();
  }
}

}  // namespace detail

void MpccController::ClearCommandHistory() noexcept {
  cmd_history_head_ = 0;
  cmd_history_count_ = 0;
}

void MpccController::RecordCommandHistory(double dt_s, double vx_mps,
                                          double vy_mps,
                                          double omega_radps) noexcept {
  cmd_history_[cmd_history_head_] = CommandHistoryEntry{
      .dt_s = dt_s,
      .vx_mps = vx_mps,
      .vy_mps = vy_mps,
      .omega_radps = omega_radps,
  };
  cmd_history_head_ = (cmd_history_head_ + 1U) % kCommandHistoryCapacity;
  if (cmd_history_count_ < kCommandHistoryCapacity) {
    ++cmd_history_count_;
  }
}

MpccController::PredictedKinematicState MpccController::PredictDelayedState(
    const PredictedKinematicState& measured, double max_linear_accel_mps2,
    double max_angular_accel_radps2) const noexcept {
  const double delay_s = config_.delay_compensation_s;
  if (!(delay_s > 0.0)) return measured;

  // Locate the suffix of buffered commands spanning the last `delay_s` seconds.
  std::size_t used = 0;
  double covered_s = 0.0;
  double oldest_dt_s = 0.0;
  while (used < cmd_history_count_ && covered_s < delay_s) {
    const std::size_t idx =
        (cmd_history_head_ + kCommandHistoryCapacity - 1U - used) %
        kCommandHistoryCapacity;
    const double entry_dt = cmd_history_[idx].dt_s;
    const double remaining_s = delay_s - covered_s;
    oldest_dt_s = std::min(entry_dt, remaining_s);
    covered_s += oldest_dt_s;
    ++used;
  }
  const double pre_start_dt_s = std::max(0.0, delay_s - covered_s);
  const double tau_s = config_.velocity_lag_compensation_s;

  PredictedKinematicState st = measured;
  const auto advance = [&](double seg_dt_s, double cmd_vx, double cmd_vy,
                           double cmd_omega) noexcept {
    if (!(seg_dt_s > 0.0)) return;
    double next_vx = st.vx_mps;
    double next_vy = st.vy_mps;
    double next_omega = st.omega_radps;
    if (tau_s > 0.0) {
      const double alpha = -std::expm1(-seg_dt_s / tau_s);
      next_vx = st.vx_mps + alpha * (cmd_vx - st.vx_mps);
      next_vy = st.vy_mps + alpha * (cmd_vy - st.vy_mps);
      next_omega = st.omega_radps + alpha * (cmd_omega - st.omega_radps);
    } else {
      double dvx = cmd_vx - st.vx_mps;
      double dvy = cmd_vy - st.vy_mps;
      detail::ClampDisk2D(dvx, dvy, max_linear_accel_mps2 * seg_dt_s);
      const double max_dw = max_angular_accel_radps2 * seg_dt_s;
      const double domega =
          std::clamp(cmd_omega - st.omega_radps, -max_dw, max_dw);
      next_vx = st.vx_mps + dvx;
      next_vy = st.vy_mps + dvy;
      next_omega = st.omega_radps + domega;
    }
    st.x_m += 0.5 * (st.vx_mps + next_vx) * seg_dt_s;
    st.y_m += 0.5 * (st.vy_mps + next_vy) * seg_dt_s;
    st.yaw_rad =
        WrapAngle(st.yaw_rad + 0.5 * (st.omega_radps + next_omega) * seg_dt_s);
    st.vx_mps = next_vx;
    st.vy_mps = next_vy;
    st.omega_radps = next_omega;
  };

  if (pre_start_dt_s > 0.0) {
    advance(pre_start_dt_s, 0.0, 0.0, 0.0);
  }
  for (std::size_t i = used; i > 0; --i) {
    const std::size_t age = i - 1U;
    const std::size_t idx =
        (cmd_history_head_ + kCommandHistoryCapacity - 1U - age) %
        kCommandHistoryCapacity;
    const CommandHistoryEntry& entry = cmd_history_[idx];
    const double seg_dt_s = (i == used) ? oldest_dt_s : entry.dt_s;
    advance(seg_dt_s, entry.vx_mps, entry.vy_mps, entry.omega_radps);
  }

  // Bound total predicted velocity shift to physically achievable acceleration
  // over `delay_s` so a held/stalled robot never winds up its predicted state.
  double total_dvx = st.vx_mps - measured.vx_mps;
  double total_dvy = st.vy_mps - measured.vy_mps;
  detail::ClampDisk2D(total_dvx, total_dvy, max_linear_accel_mps2 * delay_s);
  st.vx_mps = measured.vx_mps + total_dvx;
  st.vy_mps = measured.vy_mps + total_dvy;
  const double max_total_dw = max_angular_accel_radps2 * delay_s;
  st.omega_radps =
      measured.omega_radps + std::clamp(st.omega_radps - measured.omega_radps,
                                        -max_total_dw, max_total_dw);
  return st;
}

void MpccController::ApplyLeadFeedforward(
    double vx_0, double vy_0, double omega_0, double ax0, double ay0,
    double alpha0, double step_dt_s, double v_max_0, double w_max_global,
    ChassisSpeeds& out_plan, ChassisSpeeds& out_cmd) const noexcept {
  double vx_plan = vx_0 + ax0 * step_dt_s;
  double vy_plan = vy_0 + ay0 * step_dt_s;
  double omega_plan = omega_0 + alpha0 * step_dt_s;
  detail::ClampDisk2D(vx_plan, vy_plan, v_max_0);
  omega_plan = std::clamp(omega_plan, -w_max_global, w_max_global);
  out_plan = {vx_plan, vy_plan, omega_plan};

  const double tau_s = config_.velocity_lag_compensation_s;
  if (!(tau_s > 0.0)) {
    out_cmd = out_plan;
    return;
  }

  // Exact discrete-time inverse of v_{k+1} = v_k + (1 - exp(-dt/tau))*(u - v_k)
  // produces lead extra time dt / (1 - exp(-dt/tau)) - dt (approaching
  // tau - dt/2 for dt << tau and 0 smoothly as tau -> 0).
  const double alpha = -std::expm1(-step_dt_s / tau_s);
  const double lead_extra_s =
      (alpha > kMinAlphaEps) ? std::max(0.0, (step_dt_s / alpha) - step_dt_s)
                             : tau_s;
  double vx_cmd = vx_plan + lead_extra_s * ax0;
  double vy_cmd = vy_plan + lead_extra_s * ay0;
  double omega_cmd = omega_plan + lead_extra_s * alpha0;
  detail::ClampDisk2D(vx_cmd, vy_cmd, v_max_0);
  omega_cmd = std::clamp(omega_cmd, -w_max_global, w_max_global);
  out_cmd = {vx_cmd, vy_cmd, omega_cmd};
}

}  // namespace frc::trajectory
