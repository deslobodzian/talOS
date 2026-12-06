#include "talOS/trajectory/swerve_dynamics.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include "talOS/dynamics/dc_motor_model.h"

namespace talos::trajectory {
namespace {

constexpr double kTau = 2.0 * std::numbers::pi;
constexpr double kPatchSpeedThresholdMps = 0.05;
constexpr double kMinGramDeterminant = 1e-9;

double LimitDriveVoltage(const DriveMotorSpec& m, double volts, double supply_v,
                         double rotor_velocity_rps) noexcept {
  return dynamics::LimitWindingVoltage(m.dc_spec(), volts, supply_v,
                                       rotor_velocity_rps, m.max_voltage_v,
                                       m.stator_limit_a, m.supply_limit_a);
}

// Resting open-circuit minus non-drive battery voltage.
double RestingSupplyVoltage(const BatterySpec& b) noexcept {
  const double v_oc =
      (std::isfinite(b.nominal_voltage_v) && b.nominal_voltage_v > 0.0)
          ? b.nominal_voltage_v
          : 12.6;
  const double r_int = (std::isfinite(b.internal_resistance_ohm) &&
                        b.internal_resistance_ohm > 0.0)
                           ? b.internal_resistance_ohm
                           : 0.0;
  const double non_drive_a = b.total_non_drive_current_a();
  return std::clamp(v_oc - r_int * non_drive_a, 0.0, 16.0);
}

// Exact minimum-norm wrench distribution f = A^+ w using analytical block
// Schur complement (identical to A^T (A A^T)^-1 w for any layout with >= 2
// distinct modules).
bool DistributeWrench(const SwerveDynamicModel& model, double fx, double fy,
                      double tau_z,
                      std::array<double, SwerveDynamicModel::kMaxModules>& fx_i,
                      std::array<double, SwerveDynamicModel::kMaxModules>& fy_i,
                      const Eigen::Matrix3d* precomputed_gram_inv) noexcept {
  const std::size_t n = model.module_count;
  if (n < 2 || n > SwerveDynamicModel::kMaxModules) return false;
  double lx = 0.0;
  double ly = 0.0;
  double lt = 0.0;
  if (precomputed_gram_inv != nullptr) {
    const Eigen::Vector3d lam =
        (*precomputed_gram_inv) * Eigen::Vector3d(fx, fy, tau_z);
    lx = lam(0);
    ly = lam(1);
    lt = lam(2);
  } else {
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
    if (!(denom > kMinGramDeterminant)) return false;
    lt = (tau_z + cy * fx - cx * fy) / denom;
    lx = fx / nd + cy * lt;
    ly = fy / nd - cx * lt;
  }
  for (std::size_t i = 0; i < n; ++i) {
    fx_i[i] = lx - model.modules[i].y_m * lt;
    fy_i[i] = ly + model.modules[i].x_m * lt;
  }
  return true;
}

double ModuleSupplyCurrentImpl(const DriveMotorSpec& m, double wheel_radius_m,
                               double f_long_n, double v_long_mps,
                               double supply_v) noexcept {
  if (!(supply_v > 0.0) || !(wheel_radius_m > 0.0)) return 0.0;
  const double omega_wheel = v_long_mps / wheel_radius_m;
  const double omega_r = omega_wheel * m.gear_ratio;
  const double rps = omega_r / kTau;
  const double tau_rotor = (f_long_n * wheel_radius_m) / m.gear_ratio;
  const dynamics::DcMotorSpec dc = m.dc_spec();
  const double kt = dc.torque_constant_nm_per_a();
  const double bm = dc.no_load_damping_nm_per_radps();
  const double i_stator_req = (tau_rotor + bm * omega_r) / kt;
  const double r_ohm = dc.resistance_ohm();
  const double v_bemf = dc.back_emf_v_per_rps() * rps;
  const double v_raw = v_bemf + i_stator_req * r_ohm;
  const double v_lim = LimitDriveVoltage(m, v_raw, supply_v, rps);
  const double i_stator = (v_lim - v_bemf) / r_ohm;
  const double current_a = (v_lim * i_stator) / supply_v;
  return (std::isfinite(m.supply_limit_a) && m.supply_limit_a > 0.0)
             ? std::min(m.supply_limit_a, current_a)
             : current_a;
}

struct ModuleKinematics {
  double ux = 1.0;
  double uy = 0.0;
  double v_long = 0.0;
  double f_long_req = 0.0;
  double f_lat_req = 0.0;
};

bool ComputeModuleKinematics(
    const SwerveDynamicModel& model, double vx_b, double vy_b, double omega,
    double ax_b, double ay_b, double alpha,
    const std::array<double, SwerveDynamicModel::kMaxModules>* wheel_angles_rad,
    const Eigen::Matrix3d* gram_inv,
    std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>&
        out) noexcept {
  const double moi = model.effective_moi_kg_m2();
  std::array<double, SwerveDynamicModel::kMaxModules> fx_i{};
  std::array<double, SwerveDynamicModel::kMaxModules> fy_i{};
  if (!DistributeWrench(model, model.mass_kg * ax_b, model.mass_kg * ay_b,
                        moi * alpha, fx_i, fy_i, gram_inv)) {
    return false;
  }
  for (std::size_t i = 0; i < model.module_count; ++i) {
    const SwerveModuleLayout& mod = model.modules[i];
    const double v_px = vx_b - omega * mod.y_m;
    const double v_py = vy_b + omega * mod.x_m;
    const double v_p = std::hypot(v_px, v_py);
    double ux = 1.0;
    double uy = 0.0;
    if (wheel_angles_rad != nullptr) {
      const double theta = (*wheel_angles_rad)[i];
      if (!std::isfinite(theta)) return false;
      ux = std::cos(theta);
      uy = std::sin(theta);
    } else if (v_p >= kPatchSpeedThresholdMps) {
      ux = v_px / v_p;
      uy = v_py / v_p;
    } else {
      const double f_mag = std::hypot(fx_i[i], fy_i[i]);
      if (f_mag > 1e-9) {
        ux = fx_i[i] / f_mag;
        uy = fy_i[i] / f_mag;
      }
    }
    const double lat_x = -uy;
    const double lat_y = ux;
    out[i].ux = ux;
    out[i].uy = uy;
    out[i].v_long = v_px * ux + v_py * uy;
    out[i].f_long_req = fx_i[i] * ux + fy_i[i] * uy;
    out[i].f_lat_req = fx_i[i] * lat_x + fy_i[i] * lat_y;
  }
  return true;
}

// Clamps each module's longitudinal force to motor bounds FIRST, then clamps
// (f_long, f_lat) to its per-module tire friction circle `f_trac[i]`, and
// returns total motor supply current at `supply_v`.
double ClampModulesAtSupply(
    const SwerveDynamicModel& model,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    double supply_v,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat) noexcept {
  const DriveMotorSpec& dm = model.drive_motor;
  const dynamics::DcMotorSpec dc = dm.dc_spec();
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(model.battery);
  const double v_ceil = dynamics::VoltageCeiling(dm.max_voltage_v, bus_v);
  const double r_ohm = dc.resistance_ohm();
  const double inv_r_ohm = 1.0 / r_ohm;
  const double ke_rps = dc.back_emf_v_per_rps();
  const double kt = dc.torque_constant_nm_per_a();
  const double inv_kt = 1.0 / kt;
  const double bm = dc.no_load_damping_nm_per_radps();
  const double gear = dm.gear_ratio;
  const double inv_gear = 1.0 / gear;
  const bool has_wheel_cap =
      std::isfinite(dm.max_wheel_rps) && dm.max_wheel_rps > 0.0;
  const bool has_supply_lim =
      std::isfinite(dm.supply_limit_a) && dm.supply_limit_a > 0.0;

  double total_motor_a = 0.0;
  for (std::size_t i = 0; i < model.module_count; ++i) {
    const double r_wheel = model.modules[i].wheel_radius_m;
    const double v_long = kin[i].v_long;
    const double omega_r = (v_long / r_wheel) * gear;
    const double rps = omega_r / kTau;
    const double v_bemf = ke_rps * rps;
    const double gear_over_r = gear / r_wheel;

    const double v_hi = LimitDriveVoltage(dm, v_ceil, bus_v, rps);
    const double v_lo = LimitDriveVoltage(dm, -v_ceil, bus_v, rps);
    double f_min =
        gear_over_r * (kt * (v_lo - v_bemf) * inv_r_ohm - bm * omega_r);
    double f_max =
        gear_over_r * (kt * (v_hi - v_bemf) * inv_r_ohm - bm * omega_r);
    if (f_min > f_max) std::swap(f_min, f_max);
    if (has_wheel_cap) {
      const double v_cap = kTau * r_wheel * dm.max_wheel_rps;
      if (v_long >= v_cap) f_max = std::min(f_max, 0.0);
      if (v_long <= -v_cap) f_min = std::max(f_min, 0.0);
    }

    double f_long = std::clamp(kin[i].f_long_req, f_min, f_max);
    double f_lat = kin[i].f_lat_req;
    if (std::isfinite(f_trac[i])) {
      const double f_mag = std::hypot(f_long, f_lat);
      if (f_mag > f_trac[i] && f_mag > 0.0) {
        const double scale = f_trac[i] / f_mag;
        f_long *= scale;
        f_lat *= scale;
      }
    }
    out_f_long[i] = f_long;
    out_f_lat[i] = f_lat;

    if (bus_v > 0.0) {
      const double tau_rotor = f_long * r_wheel * inv_gear;
      const double i_stator_req = (tau_rotor + bm * omega_r) * inv_kt;
      const double v_raw = v_bemf + i_stator_req * r_ohm;
      const double v_lim = LimitDriveVoltage(dm, v_raw, bus_v, rps);
      const double i_stator = (v_lim - v_bemf) * inv_r_ohm;
      double current_a = (v_lim * i_stator) / bus_v;
      if (has_supply_lim) current_a = std::min(dm.supply_limit_a, current_a);
      total_motor_a += current_a;
    }
  }
  return total_motor_a;
}

// Solves the battery sag equation V_bus = V_oc - R_int * max(0, I_non_drive +
// sum I_supply(V_bus)) deterministically, capped by `measured_supply_v` when
// > 0. Safeguarded secant-bisection converges in 2-5 passes to < 5 mV.
double SolveBusVoltageForClamped(
    const SwerveDynamicModel& model,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    double measured_supply_v,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat) noexcept {
  const double v_oc = model.battery.nominal_voltage_v;
  const double r_int = model.battery.internal_resistance_ohm;
  const double base_a = model.battery.total_non_drive_current_a();
  const bool has_measured =
      std::isfinite(measured_supply_v) && measured_supply_v > 0.0;

  double v_bus = v_oc;
  bool already_clamped_at_v_bus = false;
  if (r_int > 0.0) {
    if (r_int * base_a >= v_oc) {
      v_bus = 0.0;
    } else {
      const double v_rest = v_oc - r_int * base_a;
      const double motor_a_rest = ClampModulesAtSupply(
          model, kin, v_rest, f_trac, out_f_long, out_f_lat);
      const double res_rest = r_int * motor_a_rest;
      if (std::abs(res_rest) <= 5e-3) {
        v_bus = v_rest;
        already_clamped_at_v_bus = true;
      } else if (motor_a_rest < 0.0) {
        const double motor_a_voc = ClampModulesAtSupply(
            model, kin, v_oc, f_trac, out_f_long, out_f_lat);
        if (base_a + motor_a_voc <= 0.0) {
          v_bus = v_oc;
          already_clamped_at_v_bus = true;
        } else {
          double lo = v_rest;
          double hi = v_oc;
          for (int iter = 0; iter < 5; ++iter) {
            const double mid = 0.5 * (lo + hi);
            const double motor_a = ClampModulesAtSupply(model, kin, mid, f_trac,
                                                        out_f_long, out_f_lat);
            const double i_total = std::max(0.0, base_a + motor_a);
            if (mid + r_int * i_total - v_oc < 0.0) {
              lo = mid;
            } else {
              hi = mid;
            }
          }
          v_bus = 0.5 * (lo + hi);
        }
      } else {
        const double v_guess =
            std::max(0.0, v_oc - r_int * (base_a + motor_a_rest));
        const double motor_a_guess = ClampModulesAtSupply(
            model, kin, v_guess, f_trac, out_f_long, out_f_lat);
        const double i_guess = std::max(0.0, base_a + motor_a_guess);
        const double res_guess = v_guess + r_int * i_guess - v_oc;
        if (std::abs(res_guess) <= 5e-3) {
          v_bus = v_guess;
          already_clamped_at_v_bus = true;
        } else {
          double lo = (res_guess < 0.0) ? v_guess : 0.0;
          double f_lo = (res_guess < 0.0) ? res_guess : (r_int * base_a - v_oc);
          double hi = (res_guess < 0.0) ? v_rest : v_guess;
          double f_hi = (res_guess < 0.0) ? res_rest : res_guess;
          v_bus = 0.5 * (lo + hi);
          for (int iter = 0; iter < 6; ++iter) {
            double cand = 0.5 * (lo + hi);
            const double denom = f_hi - f_lo;
            if (denom > 1e-9 && (iter % 2 == 0)) {
              const double sec = (lo * f_hi - hi * f_lo) / denom;
              if (sec > lo + 0.05 * (hi - lo) && sec < hi - 0.05 * (hi - lo)) {
                cand = sec;
              }
            }
            const double motor_a = ClampModulesAtSupply(
                model, kin, cand, f_trac, out_f_long, out_f_lat);
            const double i_total = std::max(0.0, base_a + motor_a);
            const double f_cand = cand + r_int * i_total - v_oc;
            v_bus = cand;
            if (std::abs(f_cand) <= 5e-3) {
              already_clamped_at_v_bus = true;
              break;
            }
            if (f_cand < 0.0) {
              lo = cand;
              f_lo = f_cand;
            } else {
              hi = cand;
              f_hi = f_cand;
            }
          }
        }
      }
    }
  }
  const double v_clamped = std::clamp(v_bus, 0.0, 16.0);
  const double v_final =
      has_measured ? std::min(v_clamped, measured_supply_v) : v_clamped;
  if (!already_clamped_at_v_bus || v_final != v_bus) {
    ClampModulesAtSupply(model, kin, v_final, f_trac, out_f_long, out_f_lat);
  }
  return v_final;
}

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

DriveMotorSpec FromDcSpec(const dynamics::DcMotorSpec& dc, double gear_ratio,
                          double stator_limit_a, double supply_limit_a,
                          double max_voltage_v, double max_wheel_rps) noexcept {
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

DriveMotorSpec DriveMotorSpec::KrakenX60(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(dynamics::DcMotorSpec::KrakenX60(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::KrakenX44(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(dynamics::DcMotorSpec::KrakenX44(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

DriveMotorSpec DriveMotorSpec::Falcon500(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(dynamics::DcMotorSpec::Falcon500(), gear_ratio,
                    stator_limit_a, supply_limit_a, max_voltage_v,
                    max_wheel_rps);
}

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
  RequireFinitePositive(max_steer_radps, "max_steer_radps");
  if (module_count < 3 || module_count > kMaxModules) {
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
  if (module_count == 0) return 1e-6;
  double sx2 = 0.0;
  double sy2 = 0.0;
  ModuleSecondMoments(sx2, sy2);
  const double mean_r2 =
      (sx2 + sy2) / static_cast<double>(std::min(module_count, kMaxModules));
  return std::max(1e-6, mass_kg * mean_r2);
}

double SwerveDynamicModel::resting_supply_voltage_v() const noexcept {
  return RestingSupplyVoltage(battery);
}

double SwerveDynamicModel::max_tire_force_per_module_n() const noexcept {
  if (!(traction_coefficient > 0.0) || module_count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return traction_margin * traction_coefficient * mass_kg *
         dynamics::kGravityMps2 / static_cast<double>(module_count);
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
  dynamics::QuasiStaticNormalForces(mass_kg, cg_height_m, xs.data(), ys.data(),
                                    n, ax_body_mps2, ay_body_mps2,
                                    normals.data());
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

double SwerveDynamicModel::max_linear_speed_mps(
    double supply_v) const noexcept {
  if (module_count == 0) return 0.0;
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(battery);
  const double v_ceil =
      dynamics::VoltageCeiling(drive_motor.max_voltage_v, bus_v);
  double max_wheel_rps = (v_ceil / 12.0) * (drive_motor.free_speed_rps_at_12v /
                                            drive_motor.gear_ratio);
  if (std::isfinite(drive_motor.max_wheel_rps) &&
      drive_motor.max_wheel_rps > 0.0) {
    max_wheel_rps = std::min(max_wheel_rps, drive_motor.max_wheel_rps);
  }
  double v_max = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    v_max = std::min(v_max, kTau * modules[i].wheel_radius_m * max_wheel_rps);
  }
  return std::isfinite(v_max) ? std::max(0.0, v_max) : 0.0;
}

double SwerveDynamicModel::max_angular_speed_radps(
    double supply_v) const noexcept {
  if (module_count == 0) return 0.0;
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(battery);
  const double v_ceil =
      dynamics::VoltageCeiling(drive_motor.max_voltage_v, bus_v);
  double max_wheel_rps = (v_ceil / 12.0) * (drive_motor.free_speed_rps_at_12v /
                                            drive_motor.gear_ratio);
  if (std::isfinite(drive_motor.max_wheel_rps) &&
      drive_motor.max_wheel_rps > 0.0) {
    max_wheel_rps = std::min(max_wheel_rps, drive_motor.max_wheel_rps);
  }
  double omega_max = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    const double r_mod = std::hypot(modules[i].x_m, modules[i].y_m);
    if (r_mod > 1e-6) {
      const double v_wheel = kTau * modules[i].wheel_radius_m * max_wheel_rps;
      omega_max = std::min(omega_max, v_wheel / r_mod);
    }
  }
  return std::isfinite(omega_max) ? std::max(0.0, omega_max) : 0.0;
}

WheelForceBounds SwerveDynamicModel::WheelLongitudinalForceBounds(
    std::size_t module_idx, double wheel_speed_mps,
    double supply_v) const noexcept {
  if (module_idx >= module_count || module_idx >= kMaxModules ||
      !std::isfinite(wheel_speed_mps)) {
    return {};
  }
  const double r_wheel = modules[module_idx].wheel_radius_m;
  if (!(r_wheel > 0.0)) return {};
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(battery);
  const double v_ceil =
      dynamics::VoltageCeiling(drive_motor.max_voltage_v, bus_v);
  const double omega_wheel = wheel_speed_mps / r_wheel;
  const double omega_r = omega_wheel * drive_motor.gear_ratio;
  const double rps = omega_r / kTau;

  const dynamics::DcMotorSpec dc = drive_motor.dc_spec();
  const double r_ohm = dc.resistance_ohm();
  const double v_bemf = dc.back_emf_v_per_rps() * rps;
  const double kt = dc.torque_constant_nm_per_a();
  const double bm = dc.no_load_damping_nm_per_radps();

  const double v_hi = LimitDriveVoltage(drive_motor, v_ceil, bus_v, rps);
  const double v_lo = LimitDriveVoltage(drive_motor, -v_ceil, bus_v, rps);

  const auto force_at_v = [&](double v) {
    const double i_stator = (v - v_bemf) / r_ohm;
    const double tau_rotor = kt * i_stator - bm * omega_r;
    return (drive_motor.gear_ratio * tau_rotor) / r_wheel;
  };

  double f_min = force_at_v(v_lo);
  double f_max = force_at_v(v_hi);
  if (f_min > f_max) std::swap(f_min, f_max);

  if (std::isfinite(drive_motor.max_wheel_rps) &&
      drive_motor.max_wheel_rps > 0.0) {
    const double v_cap = kTau * r_wheel * drive_motor.max_wheel_rps;
    if (wheel_speed_mps >= v_cap) f_max = std::min(f_max, 0.0);
    if (wheel_speed_mps <= -v_cap) f_min = std::max(f_min, 0.0);
  }
  return {f_min, f_max};
}

double SwerveDynamicModel::ModuleSupplyCurrent(std::size_t module_idx,
                                               double f_long_n,
                                               double wheel_speed_mps,
                                               double supply_v) const noexcept {
  if (module_idx >= module_count || module_idx >= kMaxModules ||
      !std::isfinite(f_long_n) || !std::isfinite(wheel_speed_mps)) {
    return 0.0;
  }
  return ModuleSupplyCurrentImpl(drive_motor,
                                 modules[module_idx].wheel_radius_m, f_long_n,
                                 wheel_speed_mps, supply_v);
}

double SwerveDynamicModel::PredictSupplyVoltageFromWheelForces(
    const std::array<double, kMaxModules>& f_long_n,
    const std::array<double, kMaxModules>& v_long_mps,
    double measured_supply_v) const noexcept {
  const double v_oc = battery.nominal_voltage_v;
  const double r_int = battery.internal_resistance_ohm;
  const double base_a = battery.total_non_drive_current_a();
  const bool has_measured =
      std::isfinite(measured_supply_v) && measured_supply_v > 0.0;

  double v_bus = v_oc;
  if (r_int > 0.0) {
    const auto motor_supply_at = [&](double v) {
      double sum = 0.0;
      for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
        sum += ModuleSupplyCurrentImpl(drive_motor, modules[i].wheel_radius_m,
                                       f_long_n[i], v_long_mps[i], v);
      }
      return sum;
    };
    if (r_int * base_a >= v_oc) {
      v_bus = 0.0;
    } else if (base_a + motor_supply_at(v_oc) <= 0.0) {
      v_bus = v_oc;
    } else {
      double lo = 0.0;
      double hi = v_oc;
      for (int iter = 0; iter < 12; ++iter) {
        const double mid = 0.5 * (lo + hi);
        const double i_total = std::max(0.0, base_a + motor_supply_at(mid));
        if (mid + r_int * i_total - v_oc < 0.0) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      v_bus = 0.5 * (lo + hi);
    }
  }
  v_bus = std::clamp(v_bus, 0.0, 16.0);
  if (has_measured) v_bus = std::min(v_bus, measured_supply_v);
  return v_bus;
}

bool SwerveDynamicModel::IsAccelerationFeasibleBody(
    double vx_b, double vy_b, double omega, double ax_b, double ay_b,
    double alpha, double measured_supply_v,
    const std::array<double, kMaxModules>* wheel_angles_rad) const noexcept {
  if (!(std::isfinite(vx_b) && std::isfinite(vy_b) && std::isfinite(omega) &&
        std::isfinite(ax_b) && std::isfinite(ay_b) && std::isfinite(alpha))) {
    return false;
  }
  const Eigen::Matrix3d* gram_ptr =
      has_precomputed_gram_inv_ ? &wrench_gram_inv_ : nullptr;
  std::array<ModuleKinematics, kMaxModules> kin{};
  if (!ComputeModuleKinematics(*this, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                               wheel_angles_rad, gram_ptr, kin)) {
    return false;
  }

  const std::array<double, kMaxModules> f_trac = max_tire_forces_n(ax_b, ay_b);
  for (std::size_t i = 0; i < module_count; ++i) {
    if (std::isfinite(f_trac[i]) &&
        std::hypot(kin[i].f_long_req, kin[i].f_lat_req) > f_trac[i] + 1e-6) {
      return false;
    }
  }

  std::array<double, kMaxModules> f_long_req{};
  std::array<double, kMaxModules> v_long{};
  for (std::size_t i = 0; i < module_count; ++i) {
    f_long_req[i] = kin[i].f_long_req;
    v_long[i] = kin[i].v_long;
  }
  const double v_bus = PredictSupplyVoltageFromWheelForces(f_long_req, v_long,
                                                           measured_supply_v);
  if (v_bus < battery.brownout_voltage_v - 1e-6) return false;

  for (std::size_t i = 0; i < module_count; ++i) {
    const WheelForceBounds bounds =
        WheelLongitudinalForceBounds(i, kin[i].v_long, v_bus);
    if (kin[i].f_long_req < bounds.min_n - 1e-6 ||
        kin[i].f_long_req > bounds.max_n + 1e-6) {
      return false;
    }
  }
  return true;
}

ChassisAccel SwerveDynamicModel::ProjectAccelerationField(
    double yaw_rad, double vx_field, double vy_field, double omega,
    double ax_field, double ay_field, double alpha, double measured_supply_v,
    double* out_sagged_supply_v) const noexcept {
  if (!(std::isfinite(yaw_rad) && std::isfinite(vx_field) &&
        std::isfinite(vy_field) && std::isfinite(omega) &&
        std::isfinite(ax_field) && std::isfinite(ay_field) &&
        std::isfinite(alpha))) {
    if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = 0.0;
    return {};
  }
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  const double vx_b = c * vx_field + s * vy_field;
  const double vy_b = -s * vx_field + c * vy_field;
  const double ax_b = c * ax_field + s * ay_field;
  const double ay_b = -s * ax_field + c * ay_field;

  const Eigen::Matrix3d* gram_ptr =
      has_precomputed_gram_inv_ ? &wrench_gram_inv_ : nullptr;
  std::array<ModuleKinematics, kMaxModules> kin{};
  if (!ComputeModuleKinematics(*this, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                               nullptr, gram_ptr, kin)) {
    if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = 0.0;
    return {};
  }

  const bool has_cg = std::isfinite(cg_height_m) && cg_height_m > 0.0 &&
                      traction_coefficient > 0.0;
  const int max_cg_passes = has_cg ? 6 : 1;

  double ax_eff = ax_b;
  double ay_eff = ay_b;
  double ax_b_feas = 0.0;
  double ay_b_feas = 0.0;
  double alpha_feas = 0.0;
  double v_bus = 0.0;
  std::array<double, kMaxModules> f_trac{};
  std::array<double, kMaxModules> f_long{};
  std::array<double, kMaxModules> f_lat{};

  for (int pass = 0; pass < max_cg_passes; ++pass) {
    f_trac = max_tire_forces_n(ax_eff, ay_eff);
    v_bus = SolveBusVoltageForClamped(*this, kin, f_trac, measured_supply_v,
                                      f_long, f_lat);

    double fx_total = 0.0;
    double fy_total = 0.0;
    double tau_total = 0.0;
    for (std::size_t i = 0; i < module_count; ++i) {
      const double fx_i = f_long[i] * kin[i].ux - f_lat[i] * kin[i].uy;
      const double fy_i = f_long[i] * kin[i].uy + f_lat[i] * kin[i].ux;
      fx_total += fx_i;
      fy_total += fy_i;
      tau_total += modules[i].x_m * fy_i - modules[i].y_m * fx_i;
    }

    ax_b_feas = fx_total / mass_kg;
    ay_b_feas = fy_total / mass_kg;
    alpha_feas = tau_total / effective_moi_kg_m2();

    if (!has_cg || std::hypot(ax_b_feas - ax_eff, ay_b_feas - ay_eff) <= 1e-4) {
      break;
    }
    ax_eff = 0.5 * ax_eff + 0.5 * ax_b_feas;
    ay_eff = 0.5 * ay_eff + 0.5 * ay_b_feas;
  }

  if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = v_bus;
  return {c * ax_b_feas - s * ay_b_feas, s * ax_b_feas + c * ay_b_feas,
          alpha_feas};
}

double SwerveDynamicModel::PredictSupplyVoltageBody(
    double vx_b, double vy_b, double omega, double ax_b, double ay_b,
    double alpha, double measured_supply_v) const noexcept {
  double v_bus = 0.0;
  (void)ProjectAccelerationField(0.0, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                                 measured_supply_v, &v_bus);
  return v_bus;
}

}  // namespace talos::trajectory
