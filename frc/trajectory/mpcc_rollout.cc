#include "frc/trajectory/mpcc_rollout.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_controller_internal.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {
namespace {

void ValidateRolloutOptions(const MpccRolloutOptions& options) {
  if (!(std::isfinite(options.cmd_dt_s) && options.cmd_dt_s > 0.0)) {
    throw std::invalid_argument(
        "RolloutMpcc: cmd_dt_s must be finite and positive");
  }
  if (options.max_ticks <= 0 || options.max_ticks > kMaxRolloutTicks) {
    throw std::invalid_argument("RolloutMpcc: max_ticks must be in [1, " +
                                std::to_string(kMaxRolloutTicks) + "]");
  }
  if (!(std::isfinite(options.delay_s) && options.delay_s >= 0.0 &&
        options.delay_s <= kMaxRolloutDelayS)) {
    throw std::invalid_argument("RolloutMpcc: delay_s must be finite in [0, " +
                                std::to_string(kMaxRolloutDelayS) + "]");
  }
  if (!(std::isfinite(options.velocity_lag_s) &&
        options.velocity_lag_s >= 0.0 &&
        options.velocity_lag_s <= kMaxRolloutVelocityLagS)) {
    throw std::invalid_argument(
        "RolloutMpcc: velocity_lag_s must be finite in [0, " +
        std::to_string(kMaxRolloutVelocityLagS) + "]");
  }
  if (!std::isfinite(options.initial_pose_offset.dx_m) ||
      !std::isfinite(options.initial_pose_offset.dy_m) ||
      !std::isfinite(options.initial_pose_offset.dyaw_rad)) {
    throw std::invalid_argument(
        "RolloutMpcc: initial_pose_offset fields must be finite");
  }
  if (!std::isfinite(options.supply_voltage_v)) {
    throw std::invalid_argument("RolloutMpcc: supply_voltage_v must be finite");
  }
  if (options.frame != SpeedsFrame::kField &&
      options.frame != SpeedsFrame::kRobot) {
    throw std::invalid_argument("RolloutMpcc: invalid SpeedsFrame");
  }
}

ChassisSpeeds CommandToField(const ChassisSpeeds& cmd, SpeedsFrame frame,
                             double yaw_rad) noexcept {
  if (frame == SpeedsFrame::kField) return cmd;
  double vx_f = 0.0;
  double vy_f = 0.0;
  detail::RotateToField(cmd.vx_mps, cmd.vy_mps, yaw_rad, vx_f, vy_f);
  return {vx_f, vy_f, cmd.omega_radps};
}

}  // namespace

MpccRolloutResult RolloutMpcc(const SpatialPath& path, const MpccConfig& config,
                              const MpccRolloutOptions& options) {
  ValidateRolloutOptions(options);
  MpccController ctrl(config);

  MpccRolloutResult result{};
  if (path.empty()) return result;

  const talos::geometry::SE2<double> start = path.initial_pose();
  double x = start.translation().x() + options.initial_pose_offset.dx_m;
  double y = start.translation().y() + options.initial_pose_offset.dy_m;
  double yaw = WrapAngle(start.angle() + options.initial_pose_offset.dyaw_rad);
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;

  const double cmd_dt_s = options.cmd_dt_s;
  const double delay_ticks = options.delay_s / cmd_dt_s;
  const auto delay_whole = static_cast<std::size_t>(std::floor(delay_ticks));
  const double delay_frac =
      std::clamp(delay_ticks - static_cast<double>(delay_whole), 0.0, 1.0);

  result.samples.reserve(static_cast<std::size_t>(options.max_ticks) + 1U);
  std::vector<ChassisSpeeds> cmd_history;
  cmd_history.reserve(static_cast<std::size_t>(options.max_ticks));

  const auto lookup_cmd = [&](std::size_t tick_idx,
                              std::size_t lag_steps) noexcept -> ChassisSpeeds {
    if (tick_idx < lag_steps) return {};
    return cmd_history[tick_idx - lag_steps];
  };

  for (int tick = 0; tick < options.max_ticks; ++tick) {
    const double t_s = static_cast<double>(tick) * cmd_dt_s;
    const talos::geometry::SE2<double> pose(
        yaw, talos::geometry::SE2<double>::Vector2(x, y));

    double meas_vx = vx;
    double meas_vy = vy;
    if (options.frame == SpeedsFrame::kRobot) {
      detail::RotateToRobot(vx, vy, yaw, meas_vx, meas_vy);
    }

    const MpccOutput out =
        ctrl.step(path, pose, meas_vx, meas_vy, omega, cmd_dt_s, options.frame,
                  options.frame, options.supply_voltage_v);
    if (out.used_fallback) result.any_fallback = true;
    if (out.iteration_cap_hit) ++result.cap_hit_ticks;
    result.max_abs_contour_m =
        std::max(result.max_abs_contour_m, std::abs(out.contour_error_m));
    result.max_abs_heading_error_rad = std::max(
        result.max_abs_heading_error_rad, std::abs(out.heading_error_rad));
    result.max_linear_speed_mps =
        std::max(result.max_linear_speed_mps, std::hypot(vx, vy));

    result.samples.push_back(MpccRolloutSample{
        .t_s = t_s,
        .x_m = x,
        .y_m = y,
        .heading_rad = yaw,
        .vx_mps = vx,
        .vy_mps = vy,
        .omega_radps = omega,
        .progress_s_m = out.progress_s_m,
        .contour_error_m = out.contour_error_m,
        .heading_error_rad = out.heading_error_rad,
    });
    result.ticks = tick + 1;
    result.duration_s = t_s;

    if (out.finished) {
      result.finished = true;
      break;
    }

    const auto tick_idx = static_cast<std::size_t>(tick);
    cmd_history.push_back({out.vx_mps, out.vy_mps, out.omega_radps});
    const ChassisSpeeds cmd_newer = lookup_cmd(tick_idx, delay_whole);
    const ChassisSpeeds cmd_older = lookup_cmd(tick_idx, delay_whole + 1U);

    if (options.velocity_lag_s > 0.0) {
      const auto step_lag = [&](double sub_dt_s,
                                const ChassisSpeeds& raw_cmd) noexcept {
        if (!(sub_dt_s > 0.0)) return;
        const ChassisSpeeds u_f = CommandToField(raw_cmd, options.frame, yaw);
        const double alpha = -std::expm1(-sub_dt_s / options.velocity_lag_s);
        const double next_vx = vx + alpha * (u_f.vx_mps - vx);
        const double next_vy = vy + alpha * (u_f.vy_mps - vy);
        const double next_omega = omega + alpha * (u_f.omega_radps - omega);
        x += 0.5 * (vx + next_vx) * sub_dt_s;
        y += 0.5 * (vy + next_vy) * sub_dt_s;
        yaw = WrapAngle(yaw + 0.5 * (omega + next_omega) * sub_dt_s);
        vx = next_vx;
        vy = next_vy;
        omega = next_omega;
      };
      step_lag(delay_frac * cmd_dt_s, cmd_older);
      step_lag((1.0 - delay_frac) * cmd_dt_s, cmd_newer);
    } else {
      const ChassisSpeeds u_new = CommandToField(cmd_newer, options.frame, yaw);
      const ChassisSpeeds u_old = CommandToField(cmd_older, options.frame, yaw);
      const double next_vx =
          (1.0 - delay_frac) * u_new.vx_mps + delay_frac * u_old.vx_mps;
      const double next_vy =
          (1.0 - delay_frac) * u_new.vy_mps + delay_frac * u_old.vy_mps;
      const double next_omega = (1.0 - delay_frac) * u_new.omega_radps +
                                delay_frac * u_old.omega_radps;
      x += 0.5 * (vx + next_vx) * cmd_dt_s;
      y += 0.5 * (vy + next_vy) * cmd_dt_s;
      yaw = WrapAngle(yaw + 0.5 * (omega + next_omega) * cmd_dt_s);
      vx = next_vx;
      vy = next_vy;
      omega = next_omega;
    }
    result.max_linear_speed_mps =
        std::max(result.max_linear_speed_mps, std::hypot(vx, vy));
  }

  if (!result.finished) {
    result.duration_s = static_cast<double>(result.ticks) * cmd_dt_s;
  }
  const talos::geometry::SE2<double> goal = path.final_pose();
  result.final_pos_err_m =
      std::hypot(x - goal.translation().x(), y - goal.translation().y());
  result.final_yaw_err_rad = std::abs(WrapAngle(yaw - goal.angle()));
  return result;
}

}  // namespace frc::trajectory
