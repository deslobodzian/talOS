#include <algorithm>
#include <cmath>

#include "frc/trajectory/swerve_dynamics.h"

namespace frc::trajectory {

WheelForce2D ProjectDiskIntersectStrip(double fx_n, double fy_n, double ux,
                                       double uy, double max_radius_n,
                                       double min_long_n,
                                       double max_long_n) noexcept {
  // Fail closed on any NaN input, non-finite direction, non-positive radius,
  // or impossible infinite strip side (min == +inf or max == -inf).
  if (!(std::isfinite(fx_n) && std::isfinite(fy_n) && std::isfinite(ux) &&
        std::isfinite(uy)) ||
      std::isnan(max_radius_n) || max_radius_n <= 0.0 ||
      std::isnan(min_long_n) || std::isnan(max_long_n) ||
      (!std::isfinite(min_long_n) && min_long_n > 0.0) ||
      (!std::isfinite(max_long_n) && max_long_n < 0.0)) {
    return {};
  }

  // Overflow-safe unit rolling direction u = (ux, uy); zero vector defaults to
  // (1, 0).
  double u_x = 1.0;
  double u_y = 0.0;
  const double u_max = std::max(std::abs(ux), std::abs(uy));
  if (u_max > 0.0) {
    const double sux = ux / u_max;
    const double suy = uy / u_max;
    const double sn = std::hypot(sux, suy);
    u_x = sux / sn;
    u_y = suy / sn;
  }
  const double v_x = -u_y;
  const double v_y = u_x;

  // Overflow-safe direction & magnitude scaling of (fx_n, fy_n) in (u, v).
  const double f_scale = std::max(std::abs(fx_n), std::abs(fy_n));
  double sa = 0.0;
  double sb = 0.0;
  double unit_a = 1.0;
  double unit_b = 0.0;
  if (f_scale > 0.0) {
    const double sfx = fx_n / f_scale;
    const double sfy = fy_n / f_scale;
    sa = u_x * sfx + u_y * sfy;
    sb = v_x * sfx + v_y * sfy;
    const double sr = std::hypot(sa, sb);
    if (sr > 0.0) {
      unit_a = sa / sr;
      unit_b = sb / sr;
    }
  }

  double a_p = 0.0;
  double b_p = 0.0;

  if (!std::isfinite(max_radius_n)) {
    // Infinite traction disk (+inf) -> pure strip projection.
    double lo = min_long_n;
    double hi = max_long_n;
    if (lo > hi) {
      const double mid = std::isfinite(hi - lo) ? (lo + 0.5 * (hi - lo))
                                                : (0.5 * lo + 0.5 * hi);
      lo = mid;
      hi = mid;
    }
    const double a = sa * f_scale;
    const double b = sb * f_scale;
    if (!std::isfinite(a) || !std::isfinite(b)) return {};
    a_p = std::clamp(a, lo, hi);
    b_p = b;
  } else {
    // Finite disk: normalize by r_max so no intermediate product (r_max^2,
    // r_max * a, a^2 + b^2) can ever overflow even at 1e308 inputs.
    const double r_max = max_radius_n;
    if (min_long_n >= r_max && max_long_n >= r_max) {
      a_p = r_max;
      b_p = 0.0;
    } else if (max_long_n <= -r_max && min_long_n <= -r_max) {
      a_p = -r_max;
      b_p = 0.0;
    } else {
      double lo = std::clamp(min_long_n, -r_max, r_max);
      double hi = std::clamp(max_long_n, -r_max, r_max);
      if (lo > hi) {
        const double mid = std::isfinite(hi - lo) ? (lo + 0.5 * (hi - lo))
                                                  : (0.5 * lo + 0.5 * hi);
        lo = mid;
        hi = mid;
      }
      const double lo_n = std::clamp(lo / r_max, -1.0, 1.0);
      const double hi_n = std::clamp(hi / r_max, -1.0, 1.0);
      const double ratio = f_scale / r_max;
      const double a_n = sa * ratio;
      const double b_n = sb * ratio;
      const double a_sn = std::clamp(a_n, lo_n, hi_n);

      if (std::isfinite(b_n) && std::abs(b_n) <= 1.0 &&
          a_sn * a_sn + b_n * b_n <= 1.0) {
        a_p = a_sn * r_max;
        b_p = b_n * r_max;
      } else if (unit_a >= lo_n && unit_a <= hi_n) {
        a_p = unit_a * r_max;
        b_p = unit_b * r_max;
      } else {
        const double a_pn = (unit_a < lo_n) ? lo_n : hi_n;
        double b_pn = std::sqrt(std::max(0.0, 1.0 - a_pn * a_pn));
        if (sb < 0.0) b_pn = -b_pn;
        a_p = a_pn * r_max;
        b_p = b_pn * r_max;
      }
    }
  }

  const double out_x = a_p * u_x + b_p * v_x;
  const double out_y = a_p * u_y + b_p * v_y;
  if (!std::isfinite(out_x) || !std::isfinite(out_y)) return {};
  return {out_x, out_y};
}

BatteryVoltageEstimator::BatteryVoltageEstimator(const BatterySpec& spec,
                                                 double tau_s) noexcept
    : spec_(spec),
      tau_s_((std::isfinite(tau_s) && tau_s >= 0.0) ? tau_s : 2.0),
      v_oc_est_(ClampVoc(spec.nominal_voltage_v)) {}

double BatteryVoltageEstimator::ClampVoc(double v) const noexcept {
  const double nom =
      (std::isfinite(spec_.nominal_voltage_v) && spec_.nominal_voltage_v > 0.0)
          ? spec_.nominal_voltage_v
          : 12.6;
  const double brown = (std::isfinite(spec_.brownout_voltage_v) &&
                        spec_.brownout_voltage_v >= 0.0)
                           ? spec_.brownout_voltage_v
                           : 6.75;
  const double lo = std::min(brown + 0.5, nom);
  const double hi = std::max(lo, nom + 1.0);
  if (!std::isfinite(v)) return std::clamp(nom, lo, hi);
  return std::clamp(v, lo, hi);
}

void BatteryVoltageEstimator::reset() noexcept {
  v_oc_est_ = ClampVoc(spec_.nominal_voltage_v);
}

void BatteryVoltageEstimator::reset(double initial_v_oc) noexcept {
  v_oc_est_ = ClampVoc(initial_v_oc);
}

double BatteryVoltageEstimator::update(double measured_battery_v,
                                       double estimated_total_current_a,
                                       double dt_s) noexcept {
  if (!(std::isfinite(measured_battery_v) && measured_battery_v > 0.0) ||
      !std::isfinite(estimated_total_current_a) ||
      !(std::isfinite(dt_s) && dt_s >= 0.0)) {
    return v_oc_est_;
  }
  const double r_int = (std::isfinite(spec_.internal_resistance_ohm) &&
                        spec_.internal_resistance_ohm > 0.0)
                           ? spec_.internal_resistance_ohm
                           : 0.0;
  const double i_load = std::max(0.0, estimated_total_current_a);
  const double v_oc_sample = ClampVoc(measured_battery_v + i_load * r_int);
  if (dt_s == 0.0) return v_oc_est_;
  const double alpha = (tau_s_ > 0.0) ? (1.0 - std::exp(-dt_s / tau_s_)) : 1.0;
  v_oc_est_ = ClampVoc(v_oc_est_ + alpha * (v_oc_sample - v_oc_est_));
  return v_oc_est_;
}

}  // namespace frc::trajectory
