#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace frc::trajectory {
namespace {

constexpr double kMinGramDeterminant = 1e-9;
constexpr double kMinEffectiveMoiKgM2 = 1e-6;
constexpr std::size_t kMinModuleCount = 3;

void RequireFinitePositive(double v, const char* name) {
  if (!(std::isfinite(v) && v > 0.0)) {
    throw std::invalid_argument(std::string("SwerveDynamicModel: ") + name +
                                " must be finite and positive");
  }
}

void RequireFiniteNonNegative(double v, const char* name) {
  if (!(std::isfinite(v) && v >= 0.0)) {
    throw std::invalid_argument(std::string("SwerveDynamicModel: ") + name +
                                " must be finite and non-negative");
  }
}

DriveMotorSpec FromDcSpec(const talos::dynamics::DcMotorSpec& dc,
                          double gear_ratio, double stator_limit_a,
                          double supply_limit_a, double max_voltage_v,
                          double max_wheel_rps) noexcept {
  DriveMotorSpec s;
  s.free_speed_rps_at_12v = dc.free_speed_rps_at_12v;
  s.stall_current_a_at_12v = dc.stall_current_a_at_12v;
  s.free_current_a_at_12v = dc.free_current_a_at_12v;
  s.stall_torque_nm_at_12v = dc.stall_torque_nm_at_12v;
  s.gear_ratio = gear_ratio;
  s.stator_limit_a = stator_limit_a;
  s.supply_limit_a = supply_limit_a;
  s.max_voltage_v = max_voltage_v;
  s.max_wheel_rps = max_wheel_rps;
  return s;
}

}  // namespace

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

DriveMotorSpec DriveMotorSpec::KrakenX60(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::KrakenX60(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::KrakenX60Foc(double gear_ratio,
                                            double stator_limit_a,
                                            double supply_limit_a,
                                            double max_voltage_v,
                                            double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::KrakenX60Foc(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::KrakenX44(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::KrakenX44(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::KrakenX44Foc(double gear_ratio,
                                            double stator_limit_a,
                                            double supply_limit_a,
                                            double max_voltage_v,
                                            double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::KrakenX44Foc(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::Falcon500(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::Falcon500(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

void SwerveDynamicModel::Validate() {
  RequireFinitePositive(mass_kg, "mass_kg");
  if (!std::isfinite(moment_of_inertia_kg_m2)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: moment_of_inertia_kg_m2 must be finite");
  }
  if (!std::isfinite(traction_coefficient)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: traction_coefficient must be finite");
  }
  if (!(std::isfinite(traction_margin) && traction_margin > 0.0 &&
        traction_margin <= 1.0)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: traction_margin must be finite in (0, 1]");
  }
  RequireFiniteNonNegative(cg_height_m, "cg_height_m");
  if (!std::isfinite(cg_offset_x_m)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: cg_offset_x_m must be finite");
  }
  if (!std::isfinite(cg_offset_y_m)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: cg_offset_y_m must be finite");
  }
  RequireFiniteNonNegative(drive_wheel_inertia_kg_m2,
                           "drive_wheel_inertia_kg_m2");
  RequireFinitePositive(max_steer_radps, "max_steer_radps");
  if (module_count < kMinModuleCount || module_count > kMaxModules) {
    throw std::invalid_argument(
        "SwerveDynamicModel: module_count must be 3 or 4");
  }

  RequireFinitePositive(drive_motor.free_speed_rps_at_12v,
                        "drive_motor.free_speed_rps_at_12v");
  RequireFinitePositive(drive_motor.stall_current_a_at_12v,
                        "drive_motor.stall_current_a_at_12v");
  RequireFiniteNonNegative(drive_motor.free_current_a_at_12v,
                           "drive_motor.free_current_a_at_12v");
  if (!(drive_motor.free_current_a_at_12v <
        drive_motor.stall_current_a_at_12v)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: drive_motor.free_current_a_at_12v must be below "
        "stall_current_a_at_12v");
  }
  RequireFinitePositive(drive_motor.stall_torque_nm_at_12v,
                        "drive_motor.stall_torque_nm_at_12v");
  RequireFinitePositive(drive_motor.gear_ratio, "drive_motor.gear_ratio");
  if (!std::isfinite(drive_motor.stator_limit_a)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: drive_motor.stator_limit_a must be finite");
  }
  if (!std::isfinite(drive_motor.supply_limit_a)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: drive_motor.supply_limit_a must be finite");
  }
  if (!std::isfinite(drive_motor.max_voltage_v)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: drive_motor.max_voltage_v must be finite");
  }
  if (!std::isfinite(drive_motor.max_wheel_rps)) {
    throw std::invalid_argument(
        "SwerveDynamicModel: drive_motor.max_wheel_rps must be finite");
  }

  RequireFinitePositive(battery.nominal_voltage_v, "battery.nominal_voltage_v");
  RequireFiniteNonNegative(battery.internal_resistance_ohm,
                           "battery.internal_resistance_ohm");
  RequireFiniteNonNegative(battery.base_current_a, "battery.base_current_a");
  RequireFiniteNonNegative(battery.non_drive_current_a,
                           "battery.non_drive_current_a");
  RequireFiniteNonNegative(battery.brownout_voltage_v,
                           "battery.brownout_voltage_v");

  Eigen::Matrix3d gram = Eigen::Matrix3d::Zero();
  double sum_x2 = 0.0;
  double sum_y2 = 0.0;
  for (std::size_t i = 0; i < module_count; ++i) {
    const SwerveModuleLayout& mod = modules[i];
    if (!(std::isfinite(mod.x_m) && std::isfinite(mod.y_m))) {
      throw std::invalid_argument("SwerveDynamicModel: module " +
                                  std::to_string(i) +
                                  " coordinates must be finite");
    }
    RequireFinitePositive(mod.wheel_radius_m, "modules[i].wheel_radius_m");
    sum_x2 += mod.x_m * mod.x_m;
    sum_y2 += mod.y_m * mod.y_m;
    gram(0, 0) += 1.0;
    gram(1, 1) += 1.0;
    gram(0, 2) -= mod.y_m;
    gram(2, 0) -= mod.y_m;
    gram(1, 2) += mod.x_m;
    gram(2, 1) += mod.x_m;
    gram(2, 2) += mod.x_m * mod.x_m + mod.y_m * mod.y_m;
  }

  const Eigen::LLT<Eigen::Matrix3d> llt(gram);
  if (llt.info() != Eigen::Success ||
      gram.determinant() <= kMinGramDeterminant) {
    throw std::invalid_argument(
        "SwerveDynamicModel: singular module layout (cannot generate yaw "
        "torque)");
  }
  wrench_gram_inv_ = llt.solve(Eigen::Matrix3d::Identity());
  sum_x2_ = sum_x2;
  sum_y2_ = sum_y2;
  has_precomputed_gram_inv_ = true;
}

void SwerveDynamicModel::ModuleSecondMoments(
    double& out_sum_x2, double& out_sum_y2) const noexcept {
  if (has_precomputed_gram_inv_) {
    out_sum_x2 = sum_x2_;
    out_sum_y2 = sum_y2_;
    return;
  }
  double sx2 = 0.0;
  double sy2 = 0.0;
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    sx2 += modules[i].x_m * modules[i].x_m;
    sy2 += modules[i].y_m * modules[i].y_m;
  }
  out_sum_x2 = sx2;
  out_sum_y2 = sy2;
}

double SwerveDynamicModel::effective_moi_kg_m2() const noexcept {
  if (moment_of_inertia_kg_m2 > 0.0 && std::isfinite(moment_of_inertia_kg_m2)) {
    return moment_of_inertia_kg_m2;
  }
  if (module_count == 0) return kMinEffectiveMoiKgM2;
  double sx2 = 0.0;
  double sy2 = 0.0;
  ModuleSecondMoments(sx2, sy2);
  const double mean_r2 =
      (sx2 + sy2) / static_cast<double>(std::min(module_count, kMaxModules));
  return std::max(kMinEffectiveMoiKgM2, mass_kg * mean_r2);
}

double SwerveDynamicModel::max_tire_force_per_module_n() const noexcept {
  if (!(traction_coefficient > 0.0) || module_count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return traction_margin * traction_coefficient * mass_kg *
         talos::dynamics::kGravityMps2 / static_cast<double>(module_count);
}

std::array<double, SwerveDynamicModel::kMaxModules>
SwerveDynamicModel::max_tire_forces_n(double ax_body_mps2, double ay_body_mps2,
                                      double extra_margin) const noexcept {
  std::array<double, kMaxModules> out{};
  const std::size_t n = std::min(module_count, kMaxModules);
  if (!(traction_coefficient > 0.0) || n == 0) {
    out.fill(std::numeric_limits<double>::infinity());
    return out;
  }
  std::array<double, kMaxModules> xs{};
  std::array<double, kMaxModules> ys{};
  std::array<double, kMaxModules> normals{};
  for (std::size_t i = 0; i < n; ++i) {
    xs[i] = modules[i].x_m;
    ys[i] = modules[i].y_m;
  }
  talos::dynamics::QuasiStaticNormalForces(
      mass_kg, cg_height_m, xs.data(), ys.data(), n, ax_body_mps2, ay_body_mps2,
      normals.data(), cg_offset_x_m, cg_offset_y_m);
  const double eff_margin = std::clamp(extra_margin, 0.0, 1.0) *
                            std::clamp(traction_margin, 0.0, 1.0);
  for (std::size_t i = 0; i < n; ++i) {
    out[i] = eff_margin * traction_coefficient * normals[i];
  }
  return out;
}

double SwerveDynamicModel::max_tire_force_for_module_n(
    std::size_t module_idx, double ax_body_mps2, double ay_body_mps2,
    double extra_margin) const noexcept {
  if (!(traction_coefficient > 0.0) || module_count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  if (module_idx >= module_count || module_idx >= kMaxModules) return 0.0;
  return max_tire_forces_n(ax_body_mps2, ay_body_mps2,
                           extra_margin)[module_idx];
}

}  // namespace frc::trajectory
