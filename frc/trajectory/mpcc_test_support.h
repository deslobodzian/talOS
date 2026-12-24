// Closed-loop fixtures shared by the MpccController tests.

#ifndef FRC_TRAJECTORY_MPCC_TEST_SUPPORT_H_
#define FRC_TRAJECTORY_MPCC_TEST_SUPPORT_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

inline SwerveDynamicModel MakeTestSwerveModel(double traction,
                                              double cg_height_m, double r_ohm,
                                              double stator_a = 80.0,
                                              double supply_a = 40.0,
                                              double traction_margin = 1.0) {
  SwerveDynamicModel dyn;
  dyn.mass_kg = 60.0;
  dyn.moment_of_inertia_kg_m2 = 6.0;
  dyn.traction_coefficient = traction;
  dyn.traction_margin = traction_margin;
  dyn.cg_height_m = cg_height_m;
  dyn.drive_motor =
      DriveMotorSpec::KrakenX60(6.75, stator_a, supply_a, 12.0, 0.0);
  dyn.battery = {12.6, r_ohm, 4.0, 6.75, 0.0};
  dyn.Validate();
  return dyn;
}

struct SimResult {
  bool finished = false;
  int ticks = 0;
  double final_pos_err_m = 0.0;
  double final_yaw_err_rad = 0.0;
  double final_speed_mps = 0.0;
  double final_omega_radps = 0.0;
  double max_linear_speed_mps = 0.0;
  double max_linear_accel_mps2 = 0.0;
  double max_angular_speed_radps = 0.0;
  double max_angular_accel_radps2 = 0.0;
  double max_abs_contour_m = 0.0;
  double min_obstacle_dist_m = std::numeric_limits<double>::infinity();
  bool any_fallback = false;
  bool any_infeasible_dynamic = false;
  int cap_hit_ticks = 0;
  int solved_ticks = 0;
  int total_iterations = 0;
  double max_primal_residual = 0.0;
  double max_dual_residual = 0.0;
  std::vector<talos::geometry::SE2<double>> poses;
};

inline SimResult SimulateClosedLoop(
    const SpatialPath& path, const MpccConfig& config, double cmd_dt_s = 0.02,
    int max_ticks = 600, SpeedsFrame frame = SpeedsFrame::kField,
    int shove_tick = -1, double shove_dy_m = 0.0, double start_dy_m = 0.0,
    double plant_lag_s = 0.0) {
  MpccController ctrl(config);
  const talos::geometry::SE2<double> start = path.initial_pose();
  double x = start.translation().x();
  double y = start.translation().y() + start_dy_m;
  double yaw = start.angle();
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;

  SimResult res;
  res.poses.reserve(static_cast<std::size_t>(max_ticks) + 1U);
  res.poses.emplace_back(yaw, talos::geometry::SE2<double>::Vector2(x, y));

  for (int tick = 0; tick < max_ticks; ++tick) {
    if (tick == shove_tick) {
      y += shove_dy_m;
    }
    const talos::geometry::SE2<double> pose(
        yaw, talos::geometry::SE2<double>::Vector2(x, y));
    double meas_vx = vx;
    double meas_vy = vy;
    if (frame == SpeedsFrame::kRobot) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      meas_vx = vx * c + vy * s;
      meas_vy = -vx * s + vy * c;
    }

    const MpccOutput out =
        ctrl.step(path, pose, meas_vx, meas_vy, omega, cmd_dt_s, frame, frame);
    if (out.used_fallback) res.any_fallback = true;
    res.max_abs_contour_m =
        std::max(res.max_abs_contour_m, std::abs(out.contour_error_m));
    for (const SpatialObstacle& obs : path.obstacles()) {
      res.min_obstacle_dist_m = std::min(res.min_obstacle_dist_m,
                                         std::hypot(x - obs.x_m, y - obs.y_m));
    }

    res.ticks = tick + 1;
    if (out.finished) {
      res.finished = true;
      break;
    }
    ++res.solved_ticks;
    res.total_iterations += out.iterations;
    if (out.iteration_cap_hit) ++res.cap_hit_ticks;
    if (std::isfinite(out.primal_residual)) {
      res.max_primal_residual =
          std::max(res.max_primal_residual, out.primal_residual);
    }
    if (std::isfinite(out.dual_residual)) {
      res.max_dual_residual =
          std::max(res.max_dual_residual, out.dual_residual);
    }

    double cmd_vx_f = out.vx_mps;
    double cmd_vy_f = out.vy_mps;
    if (frame == SpeedsFrame::kRobot) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      cmd_vx_f = out.vx_mps * c - out.vy_mps * s;
      cmd_vy_f = out.vx_mps * s + out.vy_mps * c;
    }

    double plant_omega = out.omega_radps;
    if (plant_lag_s > 0.0) {
      // A drivetrain that approaches each command with this time constant.
      const double gain = 1.0 - std::exp(-cmd_dt_s / plant_lag_s);
      cmd_vx_f = vx + gain * (cmd_vx_f - vx);
      cmd_vy_f = vy + gain * (cmd_vy_f - vy);
      plant_omega = omega + gain * (out.omega_radps - omega);
    }
    const double ax = (cmd_vx_f - vx) / cmd_dt_s;
    const double ay = (cmd_vy_f - vy) / cmd_dt_s;
    const double alpha = (plant_omega - omega) / cmd_dt_s;
    res.max_linear_speed_mps =
        std::max(res.max_linear_speed_mps, std::hypot(cmd_vx_f, cmd_vy_f));
    res.max_linear_accel_mps2 =
        std::max(res.max_linear_accel_mps2, std::hypot(ax, ay));
    res.max_angular_speed_radps =
        std::max(res.max_angular_speed_radps, std::abs(out.omega_radps));
    res.max_angular_accel_radps2 =
        std::max(res.max_angular_accel_radps2, std::abs(alpha));

    if (config.dynamics) {
      // Every tick's per-wheel forces in predicted_horizon()[0] must satisfy
      // exact Disk ∩ Strip at the actual sagged bus voltage (no motor,
      // battery, or tire friction-circle overshoot) and sum to the commanded
      // acceleration (up to velocity-ceiling clamping).
      const SwerveDynamicModel& dyn = *config.dynamics;
      const auto horizon = ctrl.predicted_horizon();
      if (horizon.size() != static_cast<std::size_t>(kMpccHorizon) + 1U) {
        res.any_infeasible_dynamic = true;
      } else {
        const MpccPredictedStep& h0 = horizon[0];
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double vx_b = c * vx + s * vy;
        const double vy_b = -s * vx + c * vy;
        std::array<double, SwerveDynamicModel::kMaxModules> f_long{};
        std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
        double fx_sum = 0.0;
        double fy_sum = 0.0;
        double tau_sum = 0.0;
        for (std::size_t i = 0; i < dyn.module_count; ++i) {
          const double fx_i = h0.wheel_forces[i].fx_n;
          const double fy_i = h0.wheel_forces[i].fy_n;
          fx_sum += fx_i;
          fy_sum += fy_i;
          tau_sum += dyn.modules[i].x_m * fy_i - dyn.modules[i].y_m * fx_i;
          const double v_px = vx_b - omega * dyn.modules[i].y_m;
          const double v_py = vy_b + omega * dyn.modules[i].x_m;
          const double v_p = std::hypot(v_px, v_py);
          if (v_p >= 0.05) {
            v_long[i] = v_p;
            f_long[i] = (v_px * fx_i + v_py * fy_i) / v_p;
          } else {
            v_long[i] = 0.0;
            f_long[i] = std::hypot(fx_i, fy_i);
          }
        }
        const double v_bus_act =
            dyn.PredictSupplyVoltageFromWheelForces(f_long, v_long);
        if (v_bus_act < dyn.battery.brownout_voltage_v - 1e-6) {
          res.any_infeasible_dynamic = true;
        }
        const double ax_b_h0 = fx_sum / dyn.mass_kg;
        const double ay_b_h0 = fy_sum / dyn.mass_kg;
        for (std::size_t i = 0; i < dyn.module_count; ++i) {
          const double fx_i = h0.wheel_forces[i].fx_n;
          const double fy_i = h0.wheel_forces[i].fy_n;
          const double r_tire = dyn.max_tire_force_for_module_n(
              i, ax_b_h0, ay_b_h0, /*extra_margin=*/1.0);
          if (std::isfinite(r_tire) && std::hypot(fx_i, fy_i) > r_tire + 1e-3) {
            res.any_infeasible_dynamic = true;
          }
          const WheelForceBounds wb =
              dyn.WheelLongitudinalForceBounds(i, v_long[i], v_bus_act);
          if (f_long[i] < wb.min_n - 1e-2 || f_long[i] > wb.max_n + 1e-2) {
            res.any_infeasible_dynamic = true;
          }
        }
        const double ax_f_h0 = c * ax_b_h0 - s * ay_b_h0;
        const double ay_f_h0 = s * ax_b_h0 + c * ay_b_h0;
        const double alpha_h0 = tau_sum / dyn.effective_moi_kg_m2();
        if (std::hypot(ax_f_h0 - h0.ax_field_mps2, ay_f_h0 - h0.ay_field_mps2) >
                1e-6 ||
            std::abs(alpha_h0 - h0.alpha_radps2) > 1e-6) {
          res.any_infeasible_dynamic = true;
        }
      }
    }

    // Exact double-integrator step over cmd_dt_s with constant acceleration.
    x += 0.5 * (vx + cmd_vx_f) * cmd_dt_s;
    y += 0.5 * (vy + cmd_vy_f) * cmd_dt_s;
    yaw = WrapAngle(yaw + 0.5 * (omega + plant_omega) * cmd_dt_s);
    vx = cmd_vx_f;
    vy = cmd_vy_f;
    omega = plant_omega;
    res.poses.emplace_back(yaw, talos::geometry::SE2<double>::Vector2(x, y));
  }

  const talos::geometry::SE2<double> goal = path.final_pose();
  res.final_pos_err_m =
      std::hypot(x - goal.translation().x(), y - goal.translation().y());
  res.final_yaw_err_rad = std::abs(WrapAngle(yaw - goal.angle()));
  res.final_speed_mps = std::hypot(vx, vy);
  res.final_omega_radps = std::abs(omega);
  return res;
}

}  // namespace frc::trajectory

#endif  // FRC_TRAJECTORY_MPCC_TEST_SUPPORT_H_
