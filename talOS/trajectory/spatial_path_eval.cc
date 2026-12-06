#include "talOS/trajectory/spatial_path_eval.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "talOS/dynamics/dc_motor_model.h"

namespace talos::trajectory {
namespace {

constexpr double kMinEvalSpeedMps = 0.15;

// Exact minimum-norm wrench distribution f = A^+ w for evaluation.
bool DistributeWrenchEval(
    const SwerveDynamicModel& model, double fx, double fy, double tau_z,
    std::array<double, SwerveDynamicModel::kMaxModules>& fx_i,
    std::array<double, SwerveDynamicModel::kMaxModules>& fy_i) noexcept {
  const std::size_t n = model.module_count;
  if (n < 2 || n > SwerveDynamicModel::kMaxModules) return false;
  double sx = 0.0;
  double sy = 0.0;
  double sr2 = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double x = model.modules[i].x_m;
    const double y = model.modules[i].y_m;
    sx += x;
    sy += y;
    sr2 += x * x + y * y;
  }
  const auto nd = static_cast<double>(n);
  const double cx = sx / nd;
  const double cy = sy / nd;
  const double denom = sr2 - (sx * sx + sy * sy) / nd;
  if (!(denom > 1e-9)) return false;
  const double lt = (tau_z + cy * fx - cx * fy) / denom;
  const double lx = fx / nd + cy * lt;
  const double ly = fy / nd - cx * lt;
  for (std::size_t i = 0; i < n; ++i) {
    fx_i[i] = lx - model.modules[i].y_m * lt;
    fy_i[i] = ly + model.modules[i].x_m * lt;
  }
  return true;
}

}  // namespace

SpatialPathEvaluation EvaluateSpatialPath(const SpatialPath& path,
                                          const SwerveDynamicModel& model,
                                          double supply_voltage_v) {
  SpatialPathEvaluation eval;
  if (path.empty()) return eval;

  const std::span<const SpatialSample> raw = path.samples();
  const std::size_t n = raw.size();
  eval.total_length_m = path.total_length_m();

  const double v_dyn_max = model.max_linear_speed_mps(supply_voltage_v);
  const bool has_mu = std::isfinite(model.traction_coefficient) &&
                      model.traction_coefficient > 0.0;

  // Compute maximum lateral centripetal acceleration respecting tire friction
  // and quasi-static rollover threshold when cg_height_m > 0.
  double a_lat_cap = std::numeric_limits<double>::infinity();
  if (has_mu) {
    a_lat_cap = model.traction_margin * model.traction_coefficient *
                dynamics::kGravityMps2;
    if (std::isfinite(model.cg_height_m) && model.cg_height_m > 0.0 &&
        model.module_count > 0) {
      double min_half_span = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < model.module_count; ++i) {
        const double r = std::max(std::abs(model.modules[i].x_m),
                                  std::abs(model.modules[i].y_m));
        if (r > 1e-6) min_half_span = std::min(min_half_span, r);
      }
      if (std::isfinite(min_half_span)) {
        // Static tipping limit g * half_span / cg_height_m (with 0.90 margin).
        a_lat_cap = std::min(a_lat_cap, 0.90 * dynamics::kGravityMps2 *
                                            min_half_span / model.cg_height_m);
      }
    }
  }

  std::vector<double> speed_limit(n, 0.0);
  std::vector<double> speed(n, 0.0);
  for (std::size_t k = 0; k < n; ++k) {
    eval.max_requested_speed_mps =
        std::max(eval.max_requested_speed_mps, raw[k].max_linear_mps);
    double v_lim = std::min(raw[k].max_linear_mps, v_dyn_max);
    const double abs_k = std::abs(raw[k].curvature_radpm);
    if (abs_k > 1e-9 && std::isfinite(a_lat_cap)) {
      v_lim = std::min(v_lim, std::sqrt(a_lat_cap / abs_k));
    }
    // Also honor omega limit when rotating along the path.
    const double abs_dpsi = std::abs(raw[k].dheading_ds);
    const double w_max = model.max_angular_speed_radps(supply_voltage_v);
    if (abs_dpsi > 1e-6 && w_max > 0.0) {
      v_lim = std::min(v_lim, w_max / abs_dpsi);
    }
    v_lim = std::max(0.0, v_lim);
    speed_limit[k] = v_lim;
    speed[k] = v_lim;
  }

  // Enforce rest at endpoints and interior stop waypoints.
  if (raw.front().speed_hint_mps <= 1e-6) speed.front() = 0.0;
  speed.back() = 0.0;
  const double step_m =
      (n > 1) ? (path.total_length_m() / static_cast<double>(n - 1)) : 0.0;
  if (step_m > 0.0) {
    for (const double s_stop : path.stop_arc_lengths()) {
      const auto idx = std::min<std::size_t>(
          static_cast<std::size_t>(std::llround(s_stop / step_m)), n - 1);
      speed[idx] = 0.0;
    }
  }

  // Forward acceleration pass using exact SwerveDynamicModel projection.
  for (std::size_t k = 1; k < n; ++k) {
    const double ds = std::max(1e-9, raw[k].s_m - raw[k - 1].s_m);
    const double v_prev = speed[k - 1];
    const double tx = std::cos(raw[k - 1].tangent_rad);
    const double ty = std::sin(raw[k - 1].tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double a_cent = v_prev * v_prev * raw[k - 1].curvature_radpm;
    const double a_req = std::min(raw[k - 1].max_linear_accel_mps2,
                                  raw[k].max_linear_accel_mps2);
    const double probe = std::max(a_req, 15.0);
    const ChassisAccel feas = model.ProjectAccelerationField(
        raw[k - 1].heading_rad, v_prev * tx, v_prev * ty,
        v_prev * raw[k - 1].dheading_ds, probe * tx + a_cent * nx,
        probe * ty + a_cent * ny, 0.0, supply_voltage_v);
    const double a_tan_dyn = feas.ax_mps2 * tx + feas.ay_mps2 * ty;
    const double a_fwd = std::clamp(a_tan_dyn, 0.0, a_req);
    const double v_next = std::sqrt(v_prev * v_prev + 2.0 * a_fwd * ds);
    speed[k] = std::min(speed[k], v_next);
  }

  // Backward braking pass using exact SwerveDynamicModel projection.
  for (std::size_t k = n - 1; k > 0; --k) {
    const double ds = std::max(1e-9, raw[k].s_m - raw[k - 1].s_m);
    const double v_next = speed[k];
    const double tx = std::cos(raw[k].tangent_rad);
    const double ty = std::sin(raw[k].tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double a_cent = v_next * v_next * raw[k].curvature_radpm;
    const double a_req = std::min(raw[k - 1].max_linear_accel_mps2,
                                  raw[k].max_linear_accel_mps2);
    const double probe = std::max(a_req, 15.0);
    const ChassisAccel feas = model.ProjectAccelerationField(
        raw[k].heading_rad, v_next * tx, v_next * ty,
        v_next * raw[k].dheading_ds, -probe * tx + a_cent * nx,
        -probe * ty + a_cent * ny, 0.0, supply_voltage_v);
    const double a_brake_dyn = -(feas.ax_mps2 * tx + feas.ay_mps2 * ty);
    const double a_brake = std::clamp(a_brake_dyn, 0.0, a_req);
    const double v_prev = std::sqrt(v_next * v_next + 2.0 * a_brake * ds);
    speed[k - 1] = std::min(speed[k - 1], v_prev);
  }

  // Evaluate per-sample wheel grip, sagged bus voltage, and total duration.
  eval.samples.resize(n);
  double duration = 0.0;
  const double moi = model.effective_moi_kg_m2();

  for (std::size_t k = 0; k < n; ++k) {
    const SpatialSample& rk = raw[k];
    const double vk = speed[k];
    eval.max_actual_speed_mps = std::max(eval.max_actual_speed_mps, vk);

    if (k + 1 < n) {
      const double ds = std::max(0.0, raw[k + 1].s_m - rk.s_m);
      const double v_mid = 0.5 * (vk + speed[k + 1]);
      duration += ds / std::max(v_mid, kMinEvalSpeedMps);
    }

    double a_tan = 0.0;
    double alpha = 0.0;
    if (n >= 2) {
      const std::size_t i0 = (k == 0) ? 0 : k - 1;
      const std::size_t i1 = (k + 1 < n) ? k + 1 : n - 1;
      const double ds = std::max(1e-9, raw[i1].s_m - raw[i0].s_m);
      a_tan = (speed[i1] * speed[i1] - speed[i0] * speed[i0]) / (2.0 * ds);
      const double w0 = speed[i0] * raw[i0].dheading_ds;
      const double w1 = speed[i1] * raw[i1].dheading_ds;
      const double v_avg = 0.5 * (speed[i0] + speed[i1]);
      alpha = v_avg * (w1 - w0) / ds;
    }

    const double tx = std::cos(rk.tangent_rad);
    const double ty = std::sin(rk.tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double a_cent = vk * vk * rk.curvature_radpm;
    const double ax_f = a_tan * tx + a_cent * nx;
    const double ay_f = a_tan * ty + a_cent * ny;
    const double vx_f = vk * tx;
    const double vy_f = vk * ty;
    const double omega = vk * rk.dheading_ds;

    const double c = std::cos(rk.heading_rad);
    const double s = std::sin(rk.heading_rad);
    const double vx_b = c * vx_f + s * vy_f;
    const double vy_b = -s * vx_f + c * vy_f;
    const double ax_b = c * ax_f + s * ay_f;
    const double ay_b = -s * ax_f + c * ay_f;

    SpatialEvalSample& out = eval.samples[k];
    out.s_m = rk.s_m;
    out.x_m = rk.x_m;
    out.y_m = rk.y_m;
    out.heading_rad = rk.heading_rad;
    out.curvature_radpm = rk.curvature_radpm;
    out.speed_mps = vk;
    out.speed_limit_mps = speed_limit[k];
    out.voltage_v = model.PredictSupplyVoltageBody(
        vx_b, vy_b, omega, ax_b, ay_b, alpha, supply_voltage_v);

    std::array<double, SwerveDynamicModel::kMaxModules> fx_i{};
    std::array<double, SwerveDynamicModel::kMaxModules> fy_i{};
    double sample_max_grip = 0.0;
    if (has_mu &&
        DistributeWrenchEval(model, model.mass_kg * ax_b, model.mass_kg * ay_b,
                             moi * alpha, fx_i, fy_i)) {
      for (std::size_t i = 0; i < model.module_count; ++i) {
        const double f_mag = std::hypot(fx_i[i], fy_i[i]);
        const double f_cap = model.max_tire_force_for_module_n(
            i, ax_b, ay_b, /*extra_margin=*/1.0);
        double grip = 0.0;
        if (f_cap > 1e-6) {
          grip = f_mag / f_cap;
        } else if (f_mag > 1e-6) {
          grip = 9.99;
        }
        out.wheel_grip[i] = grip;
        sample_max_grip = std::max(sample_max_grip, grip);
      }
    }
    eval.max_wheel_grip = std::max(eval.max_wheel_grip, sample_max_grip);
    if (speed_limit[k] < rk.max_linear_mps - 1e-3 || sample_max_grip > 0.99) {
      ++eval.clamped_samples;
    }
  }
  eval.duration_s = duration;

  // Obstacle clearances.
  eval.obstacles.reserve(path.obstacles().size());
  for (std::size_t oi = 0; oi < path.obstacles().size(); ++oi) {
    const SpatialObstacle& obs = path.obstacles()[oi];
    double min_clear = std::numeric_limits<double>::infinity();
    for (const SpatialSample& rk : raw) {
      const double d =
          std::hypot(rk.x_m - obs.x_m, rk.y_m - obs.y_m) - obs.radius_m;
      min_clear = std::min(min_clear, d);
    }
    if (!std::isfinite(min_clear)) min_clear = 0.0;
    eval.obstacles.push_back(
        {obs.name.empty() ? ("obstacle_" + std::to_string(oi)) : obs.name,
         min_clear, min_clear < 0.0});
  }

  // Event marker poses.
  eval.markers.reserve(path.events().size());
  for (const SpatialEventMarker& ev : path.events()) {
    const SpatialSample sp = path.sample(ev.s_m);
    eval.markers.push_back({ev.name, ev.s_m, sp.x_m, sp.y_m});
  }

  return eval;
}

}  // namespace talos::trajectory
