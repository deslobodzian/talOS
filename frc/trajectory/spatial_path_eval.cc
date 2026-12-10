#include "frc/trajectory/spatial_path_eval.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "talOS/dynamics/dc_motor_model.h"

namespace frc::trajectory {
namespace {

constexpr double kMinEvalSpeed_mps = 0.15;
constexpr double kMaxHeadingCurv_radpm2 = 50.0;
constexpr double kMinSegmentDs_m = 1e-9;
constexpr double kMinStopSpeedEps_mps = 1e-6;
constexpr double kMinModuleSpeedEps_mps = 1e-4;
constexpr double kMinModuleDirEps = 1e-9;
constexpr double kMinHeadingRateEps_radpm = 1e-6;
constexpr double kMinForceEps_n = 1e-6;
constexpr double kSaturatedGripCap = 9.99;
constexpr double kSpeedClampEps_mps = 1e-3;
constexpr double kGripClampThreshold = 0.99;
constexpr int kFeasibilityBisectIters = 12;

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

// Checks exact dynamic feasibility of field-frame state & acceleration under
// `model` (including cg_height_m weight transfer with exact weight
// conservation, traction_margin, motor voltage/stator/supply limits, and
// sagged bus voltage >= brownout).
bool IsFieldAccelFeasible(const SwerveDynamicModel& model, double heading_rad,
                          double vx_f, double vy_f, double omega, double ax_f,
                          double ay_f, double alpha,
                          double supply_voltage_v) noexcept {
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  const double vx_b = c * vx_f + s * vy_f;
  const double vy_b = -s * vx_f + c * vy_f;
  const double ax_b = c * ax_f + s * ay_f;
  const double ay_b = -s * ax_f + c * ay_f;
  return model.IsAccelerationFeasibleBody(vx_b, vy_b, omega, ax_b, ay_b, alpha,
                                          supply_voltage_v);
}

// Binary-searches the largest tangential acceleration magnitude `a` in
// [0, a_req] along the interval from `(sp_from, v_from)` to `sp_to` (with
// `v_to = sqrt(v_from^2 + 2 * a * ds)`) such that `a_tan = sign * a` is
// dynamically feasible at BOTH endpoints holding centripetal acceleration
// `a_cent = v^2 * kappa` and coupled yaw acceleration
// `alpha = a_tan * dpsi_ds + v^2 * d2psi_ds2` fixed.
double MaxFeasibleSegmentAccel(const SwerveDynamicModel& model,
                               const SpatialSample& sp_from, double d2psi_from,
                               const SpatialSample& sp_to, double d2psi_to,
                               double v_from, double ds, double sign,
                               double a_req, double supply_voltage_v) noexcept {
  if (!(a_req > 0.0)) return 0.0;

  const auto feasible_at_sample = [&](const SpatialSample& sp, double d2psi,
                                      double v, double a_tan) noexcept {
    const double tx = std::cos(sp.tangent_rad);
    const double ty = std::sin(sp.tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double vx_f = v * tx;
    const double vy_f = v * ty;
    const double omega = v * sp.dheading_ds;
    const double a_cent = v * v * sp.curvature_radpm;
    const double ax_f = a_tan * tx + a_cent * nx;
    const double ay_f = a_tan * ty + a_cent * ny;
    const double alpha = a_tan * sp.dheading_ds + v * v * d2psi;
    return IsFieldAccelFeasible(model, sp.heading_rad, vx_f, vy_f, omega, ax_f,
                                ay_f, alpha, supply_voltage_v);
  };

  const auto both_feasible = [&](double a_mag) noexcept {
    const double a_tan = sign * a_mag;
    const double v_to = std::sqrt(v_from * v_from + 2.0 * a_mag * ds);
    return feasible_at_sample(sp_from, d2psi_from, v_from, a_tan) &&
           feasible_at_sample(sp_to, d2psi_to, v_to, a_tan);
  };

  if (both_feasible(a_req)) return a_req;
  if (!both_feasible(0.0)) return 0.0;

  double lo = 0.0;
  double hi = a_req;
  for (int iter = 0; iter < kFeasibilityBisectIters; ++iter) {
    const double mid = 0.5 * (lo + hi);
    if (both_feasible(mid)) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return lo;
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

  // Precompute clamped d^2(heading)/ds^2 for coupled yaw acceleration
  // alpha = a_tan * dpsi_ds + v^2 * d2psi_ds2.
  std::vector<double> d2heading_ds2(n, 0.0);
  if (n >= 2) {
    for (std::size_t k = 0; k < n; ++k) {
      const std::size_t i0 = (k == 0) ? 0 : k - 1;
      const std::size_t i1 = (k + 1 < n) ? k + 1 : n - 1;
      const double ds = std::max(kMinSegmentDs_m, raw[i1].s_m - raw[i0].s_m);
      d2heading_ds2[k] =
          std::clamp((raw[i1].dheading_ds - raw[i0].dheading_ds) / ds,
                     -kMaxHeadingCurv_radpm2, kMaxHeadingCurv_radpm2);
    }
  }

  const double v_dyn_max = model.max_linear_speed_mps(supply_voltage_v);
  const double w_max = model.max_angular_speed_radps(supply_voltage_v);
  const bool has_mu = std::isfinite(model.traction_coefficient) &&
                      model.traction_coefficient > 0.0;
  const std::size_t n_mod =
      std::min(model.module_count, SwerveDynamicModel::kMaxModules);
  std::array<double, SwerveDynamicModel::kMaxModules> mod_xs{};
  std::array<double, SwerveDynamicModel::kMaxModules> mod_ys{};
  std::array<double, SwerveDynamicModel::kMaxModules> mod_v_max_mps{};
  for (std::size_t i = 0; i < n_mod; ++i) {
    mod_xs[i] = model.modules[i].x_m;
    mod_ys[i] = model.modules[i].y_m;
    mod_v_max_mps[i] = model.max_module_speed_mps(i, supply_voltage_v);
  }

  // Stage 1: exact steady-speed (a_tan = 0) feasibility ceiling at each sample,
  // accounting for combined translate+spin module speed caps, curvature,
  // cg_height_m lateral load transfer, yaw rate & angular acceleration, motor
  // limits, and battery sag.
  std::vector<double> speed_limit(n, 0.0);
  std::vector<double> speed(n, 0.0);
  for (std::size_t k = 0; k < n; ++k) {
    eval.max_requested_speed_mps =
        std::max(eval.max_requested_speed_mps, raw[k].max_linear_mps);
    double v_hi = std::min(raw[k].max_linear_mps, v_dyn_max);
    const double abs_dpsi = std::abs(raw[k].dheading_ds);
    if (abs_dpsi > kMinHeadingRateEps_radpm && w_max > 0.0) {
      v_hi = std::min(v_hi, w_max / abs_dpsi);
    }

    const double tx = std::cos(raw[k].tangent_rad);
    const double ty = std::sin(raw[k].tangent_rad);
    const double nx = -ty;
    const double ny = tx;
    const double c_h = std::cos(raw[k].heading_rad);
    const double s_h = std::sin(raw[k].heading_rad);
    const double tx_b = c_h * tx + s_h * ty;
    const double ty_b = -s_h * tx + c_h * ty;
    // Exact combined translation + rotation wheel speed bound:
    //   v * ||t_b + dheading_ds * (-y_i, x_i)|| <= v_wheel_max_i.
    for (std::size_t i = 0; i < n_mod; ++i) {
      const double gain_i = std::hypot(tx_b - raw[k].dheading_ds * mod_ys[i],
                                       ty_b + raw[k].dheading_ds * mod_xs[i]);
      if (gain_i > kMinModuleDirEps) {
        v_hi = std::min(v_hi, mod_v_max_mps[i] / gain_i);
      }
    }
    v_hi = std::max(0.0, v_hi);
    auto steady_ok = [&](double v) noexcept {
      const double a_cent = v * v * raw[k].curvature_radpm;
      const double omega = v * raw[k].dheading_ds;
      const double alpha = v * v * d2heading_ds2[k];
      return IsFieldAccelFeasible(model, raw[k].heading_rad, v * tx, v * ty,
                                  omega, a_cent * nx, a_cent * ny, alpha,
                                  supply_voltage_v);
    };

    double v_lim = v_hi;
    if (v_hi > 0.0 && !steady_ok(v_hi)) {
      double lo = 0.0;
      double hi = v_hi;
      for (int iter = 0; iter < kFeasibilityBisectIters; ++iter) {
        const double mid = 0.5 * (lo + hi);
        if (steady_ok(mid)) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      v_lim = lo;
    }
    speed_limit[k] = v_lim;
    speed[k] = v_lim;
  }

  // Enforce rest at endpoints and interior stop waypoints.
  if (raw.front().speed_hint_mps <= kMinStopSpeedEps_mps) speed.front() = 0.0;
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

  // Stage 2: Forward acceleration pass ensuring both ends of each interval are
  // dynamically feasible with centripetal & coupled yaw acceleration held
  // fixed.
  for (std::size_t k = 1; k < n; ++k) {
    const double v_prev = speed[k - 1];
    if (speed[k] <= v_prev) continue;
    const double ds = std::max(kMinSegmentDs_m, raw[k].s_m - raw[k - 1].s_m);
    const double a_needed =
        (speed[k] * speed[k] - v_prev * v_prev) / (2.0 * ds);
    const double a_req = std::min({raw[k - 1].max_linear_accel_mps2,
                                   raw[k].max_linear_accel_mps2, a_needed});
    const double a_fwd = MaxFeasibleSegmentAccel(
        model, raw[k - 1], d2heading_ds2[k - 1], raw[k], d2heading_ds2[k],
        v_prev, ds, +1.0, a_req, supply_voltage_v);
    const double v_next = std::sqrt(v_prev * v_prev + 2.0 * a_fwd * ds);
    speed[k] = std::min(speed[k], v_next);
  }

  // Stage 3: Backward braking pass ensuring both ends of each interval are
  // dynamically feasible with centripetal & coupled yaw acceleration held
  // fixed.
  for (std::size_t k = n - 1; k > 0; --k) {
    const double v_next = speed[k];
    if (speed[k - 1] <= v_next) continue;
    const double ds = std::max(kMinSegmentDs_m, raw[k].s_m - raw[k - 1].s_m);
    const double a_needed =
        (speed[k - 1] * speed[k - 1] - v_next * v_next) / (2.0 * ds);
    const double a_req = std::min({raw[k - 1].max_linear_accel_mps2,
                                   raw[k].max_linear_accel_mps2, a_needed});
    const double a_brake = MaxFeasibleSegmentAccel(
        model, raw[k], d2heading_ds2[k], raw[k - 1], d2heading_ds2[k - 1],
        v_next, ds, -1.0, a_req, supply_voltage_v);
    const double v_prev = std::sqrt(v_next * v_next + 2.0 * a_brake * ds);
    speed[k - 1] = std::min(speed[k - 1], v_prev);
  }

  // Map configured stop dwells onto their corresponding sample indices so
  // `t_s` and `duration_s` reflect every stop dwell.
  std::vector<double> dwell_at_sample(n, 0.0);
  if (step_m > 0.0) {
    for (const SpatialStop& stop : path.stops()) {
      if (std::isfinite(stop.dwell_s) && stop.dwell_s > 0.0) {
        const auto idx = std::min<std::size_t>(
            static_cast<std::size_t>(std::llround(stop.s_m / step_m)), n - 1);
        dwell_at_sample[idx] += stop.dwell_s;
      }
    }
  } else if (n == 1) {
    for (const SpatialStop& stop : path.stops()) {
      if (std::isfinite(stop.dwell_s) && stop.dwell_s > 0.0) {
        dwell_at_sample[0] += stop.dwell_s;
      }
    }
  }

  // Stage 4: Evaluate per-sample physical tire grip ||f_i|| / (mu * N_i),
  // sagged bus voltage, monotonic timestamps `t_s`, tangential acceleration,
  // yaw rate, and total cycle time.
  eval.samples.resize(n);
  double t_s = 0.0;
  const double moi = model.effective_moi_kg_m2();

  for (std::size_t k = 0; k < n; ++k) {
    const SpatialSample& rk = raw[k];
    const double vk = speed[k];
    eval.max_actual_speed_mps = std::max(eval.max_actual_speed_mps, vk);

    if (k > 0) {
      const double ds = std::max(0.0, rk.s_m - raw[k - 1].s_m);
      t_s += (2.0 * ds) / std::max(speed[k - 1] + vk, kMinEvalSpeed_mps);
      t_s += dwell_at_sample[k];
    } else if (n == 1) {
      t_s += dwell_at_sample[0];
    }

    double a_tan = 0.0;
    if (n >= 2) {
      const std::size_t i0 = (k == 0) ? 0 : k - 1;
      const std::size_t i1 = (k + 1 < n) ? k + 1 : n - 1;
      const double ds = std::max(kMinSegmentDs_m, raw[i1].s_m - raw[i0].s_m);
      a_tan = (speed[i1] * speed[i1] - speed[i0] * speed[i0]) / (2.0 * ds);
    }
    const double a_bound = std::max(0.0, rk.max_linear_accel_mps2);
    a_tan = std::isfinite(a_tan) ? std::clamp(a_tan, -a_bound, a_bound) : 0.0;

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
    const double alpha = a_tan * rk.dheading_ds + vk * vk * d2heading_ds2[k];

    const double c = std::cos(rk.heading_rad);
    const double s = std::sin(rk.heading_rad);
    const double tx_b = c * tx + s * ty;
    const double ty_b = -s * tx + c * ty;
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
    out.t_s = t_s;
    out.accel_mps2 = a_tan;
    out.omega_radps = omega;

    // Exact swerve inverse kinematics in robot body frame (+X fwd, +Y left).
    // At rest (v ~ 0), factor out v >= 0 to obtain the limiting departure /
    // arrival wheel steering angle u_i = t_b + dheading_ds * (-y_i, x_i).
    for (std::size_t i = 0; i < n_mod; ++i) {
      const double vx_i = vx_b - omega * mod_ys[i];
      const double vy_i = vy_b + omega * mod_xs[i];
      const double speed_i = std::hypot(vx_i, vy_i);
      out.module_speeds_mps[i] = std::isfinite(speed_i) ? speed_i : 0.0;
      if (speed_i > kMinModuleSpeedEps_mps) {
        out.module_angles_rad[i] = std::atan2(vy_i, vx_i);
      } else {
        const double ux_i = tx_b - rk.dheading_ds * mod_ys[i];
        const double uy_i = ty_b + rk.dheading_ds * mod_xs[i];
        const double u_mag = std::hypot(ux_i, uy_i);
        out.module_angles_rad[i] =
            (u_mag > kMinModuleDirEps) ? std::atan2(uy_i, ux_i) : 0.0;
      }
    }

    // A start-waypoint dwell delays departure from sample 0 while keeping
    // sample 0 stamped at t_s = 0.0 and preserving duration_s == back().t_s.
    if (k == 0 && n > 1) {
      t_s += dwell_at_sample[0];
    }

    std::array<double, SwerveDynamicModel::kMaxModules> fx_i{};
    std::array<double, SwerveDynamicModel::kMaxModules> fy_i{};
    std::array<double, SwerveDynamicModel::kMaxModules> normals{};
    double sample_max_grip = 0.0;
    if (has_mu &&
        DistributeWrenchEval(model, model.mass_kg * ax_b, model.mass_kg * ay_b,
                             moi * alpha, fx_i, fy_i)) {
      // Exact physical tire grip utilization ||f_i|| / (mu * N_i) using
      // weight-conserving quasi-static normal loads (without dividing by
      // traction_margin, matching SpatialEvalSample::wheel_grip).
      talos::dynamics::QuasiStaticNormalForces(
          model.mass_kg, model.cg_height_m, mod_xs.data(), mod_ys.data(), n_mod,
          ax_b, ay_b, normals.data());
      for (std::size_t i = 0; i < n_mod; ++i) {
        const double f_mag = std::hypot(fx_i[i], fy_i[i]);
        const double f_cap = model.traction_coefficient * normals[i];
        double grip = 0.0;
        if (f_cap > kMinForceEps_n) {
          grip = f_mag / f_cap;
        } else if (f_mag > kMinForceEps_n) {
          grip = kSaturatedGripCap;
        }
        out.wheel_grip[i] = grip;
        sample_max_grip = std::max(sample_max_grip, grip);
      }
    }
    eval.max_wheel_grip = std::max(eval.max_wheel_grip, sample_max_grip);
    if (speed_limit[k] < rk.max_linear_mps - kSpeedClampEps_mps ||
        sample_max_grip > kGripClampThreshold) {
      ++eval.clamped_samples;
    }
  }
  eval.duration_s = t_s;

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

  // Event marker poses, trigger times, and actions.
  eval.markers.reserve(path.events().size());
  for (const SpatialEventMarker& ev : path.events()) {
    const SpatialSample sp = path.sample(ev.s_m);
    double marker_t_s = 0.0;
    if (n == 1) {
      marker_t_s = eval.samples[0].t_s;
    } else if (ev.s_m <= raw.front().s_m) {
      marker_t_s = eval.samples.front().t_s;
    } else if (ev.s_m >= raw.back().s_m) {
      marker_t_s = eval.samples.back().t_s;
    } else if (step_m > 0.0) {
      const double scaled = ev.s_m / step_m;
      const auto idx =
          std::min<std::size_t>(static_cast<std::size_t>(scaled), n - 2);
      const double ds_seg = raw[idx + 1].s_m - raw[idx].s_m;
      const double alpha =
          ds_seg > 0.0 ? std::clamp((ev.s_m - raw[idx].s_m) / ds_seg, 0.0, 1.0)
                       : 0.0;
      const double t_depart =
          eval.samples[idx].t_s + (idx == 0 ? dwell_at_sample[0] : 0.0);
      const double t_arrive =
          eval.samples[idx + 1].t_s - dwell_at_sample[idx + 1];
      marker_t_s = (alpha >= 1.0 - kMinSegmentDs_m)
                       ? eval.samples[idx + 1].t_s
                       : t_depart + alpha * (t_arrive - t_depart);
    }
    eval.markers.push_back(
        {ev.name, ev.s_m, sp.x_m, sp.y_m, marker_t_s, ev.action});
  }

  return eval;
}

}  // namespace frc::trajectory
