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

namespace talos::trajectory {
namespace {

constexpr double kGravityMps2 = 9.80665;
constexpr double kTau = 2.0 * std::numbers::pi;
constexpr double kPatchSpeedThresholdMps = 0.05;
constexpr double kMinGramDeterminant = 1e-9;

double VoltageCeiling(const DriveMotorSpec& m, double supply_v) noexcept {
  const double supply =
      (std::isfinite(supply_v) && supply_v > 0.0) ? supply_v : 0.0;
  const double max_v = (std::isfinite(m.max_voltage_v) && m.max_voltage_v > 0.0)
                           ? m.max_voltage_v
                           : 12.0;
  return std::min(max_v, supply);
}

// Exact match to `talOS/hardware/sim_physics.h::LimitWindingVoltageAt` for a
// positive-direction rotor.
double LimitWindingVoltage(const DriveMotorSpec& m, double volts,
                           double supply_v,
                           double rotor_velocity_rps) noexcept {
  if (!std::isfinite(volts) || !std::isfinite(rotor_velocity_rps)) return 0.0;
  const double supply =
      (std::isfinite(supply_v) && supply_v > 0.0) ? supply_v : 0.0;
  const double ceiling = VoltageCeiling(m, supply);
  double rotor_volts = std::clamp(volts, -ceiling, ceiling);
  const double back_emf_v = m.back_emf_v_per_rps() * rotor_velocity_rps;
  const double resistance_ohm = m.resistance_ohm();
  if (std::isfinite(m.stator_limit_a) && m.stator_limit_a > 0.0) {
    const double max_drop_v = m.stator_limit_a * resistance_ohm;
    rotor_volts = std::clamp(rotor_volts, back_emf_v - max_drop_v,
                             back_emf_v + max_drop_v);
    rotor_volts = std::clamp(rotor_volts, -ceiling, ceiling);
  }
  if (std::isfinite(m.supply_limit_a) && m.supply_limit_a > 0.0 &&
      supply > 0.0) {
    const double max_power_drop = m.supply_limit_a * supply * resistance_ohm;
    const double draw_drop = rotor_volts * (rotor_volts - back_emf_v);
    if (draw_drop > max_power_drop) {
      const double root =
          std::sqrt(back_emf_v * back_emf_v + 4.0 * max_power_drop);
      rotor_volts = rotor_volts > back_emf_v ? 0.5 * (back_emf_v + root)
                                             : 0.5 * (back_emf_v - root);
      rotor_volts = std::clamp(rotor_volts, -ceiling, ceiling);
    }
  }
  return rotor_volts;
}

// Resting open-circuit minus base-load battery voltage.
double RestingSupplyVoltage(const BatterySpec& b) noexcept {
  const double v_oc =
      (std::isfinite(b.nominal_voltage_v) && b.nominal_voltage_v > 0.0)
          ? b.nominal_voltage_v
          : 12.6;
  const double r_int = (std::isfinite(b.internal_resistance_ohm) &&
                        b.internal_resistance_ohm > 0.0)
                           ? b.internal_resistance_ohm
                           : 0.0;
  const double base_a =
      (std::isfinite(b.base_current_a) && b.base_current_a > 0.0)
          ? b.base_current_a
          : 0.0;
  return std::clamp(v_oc - r_int * base_a, 0.0, 16.0);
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

// Supply current drawn from `supply_v` by one module producing longitudinal
// force `f_long_n` at longitudinal ground speed `v_long_mps`, matching
// `sim_physics.h::SupplyCurrentAt`.
double ModuleSupplyCurrent(const DriveMotorSpec& m, double wheel_radius_m,
                           double f_long_n, double v_long_mps,
                           double supply_v) noexcept {
  if (!(supply_v > 0.0)) return 0.0;
  const double omega_wheel = v_long_mps / wheel_radius_m;
  const double omega_r = omega_wheel * m.gear_ratio;
  const double rps = omega_r / kTau;
  const double tau_rotor = (f_long_n * wheel_radius_m) / m.gear_ratio;
  const double kt = m.torque_constant_nm_per_a();
  const double bm = m.no_load_damping_nm_per_radps();
  const double i_stator_req = (tau_rotor + bm * omega_r) / kt;
  const double r_ohm = m.resistance_ohm();
  const double v_bemf = m.back_emf_v_per_rps() * rps;
  const double v_raw = v_bemf + i_stator_req * r_ohm;
  const double v_lim = LimitWindingVoltage(m, v_raw, supply_v, rps);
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
// (f_long, f_lat) to the tire friction circle, and returns the total motor
// supply current at `supply_v`. Precomputes motor constants once per pass.
double ClampModulesAtSupply(
    const SwerveDynamicModel& model,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    double supply_v, double f_trac,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat) noexcept {
  const DriveMotorSpec& dm = model.drive_motor;
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(model.battery);
  const double v_ceil = VoltageCeiling(dm, bus_v);
  const double r_ohm = dm.resistance_ohm();
  const double inv_r_ohm = 1.0 / r_ohm;
  const double ke_rps = dm.back_emf_v_per_rps();
  const double kt = dm.torque_constant_nm_per_a();
  const double inv_kt = 1.0 / kt;
  const double bm = dm.no_load_damping_nm_per_radps();
  const double gear = dm.gear_ratio;
  const double inv_gear = 1.0 / gear;
  const bool has_wheel_cap =
      std::isfinite(dm.max_wheel_rps) && dm.max_wheel_rps > 0.0;
  const bool has_supply_lim =
      std::isfinite(dm.supply_limit_a) && dm.supply_limit_a > 0.0;
  const bool has_f_trac = std::isfinite(f_trac);

  double total_motor_a = 0.0;
  for (std::size_t i = 0; i < model.module_count; ++i) {
    const double r_wheel = model.modules[i].wheel_radius_m;
    const double v_long = kin[i].v_long;
    const double omega_r = (v_long / r_wheel) * gear;
    const double rps = omega_r / kTau;
    const double v_bemf = ke_rps * rps;
    const double gear_over_r = gear / r_wheel;

    const double v_hi = LimitWindingVoltage(dm, v_ceil, bus_v, rps);
    const double v_lo = LimitWindingVoltage(dm, -v_ceil, bus_v, rps);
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
    if (has_f_trac) {
      const double f_mag = std::hypot(f_long, f_lat);
      if (f_mag > f_trac && f_mag > 0.0) {
        const double scale = f_trac / f_mag;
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
      const double v_lim = LimitWindingVoltage(dm, v_raw, bus_v, rps);
      const double i_stator = (v_lim - v_bemf) * inv_r_ohm;
      double current_a = (v_lim * i_stator) / bus_v;
      if (has_supply_lim) current_a = std::min(dm.supply_limit_a, current_a);
      total_motor_a += current_a;
    }
  }
  return total_motor_a;
}

// Solves the battery sag equation V_bus = V_oc - R_int * max(0, I_base +
// sum I_supply(V_bus)) deterministically (matching sim_physics.h:2715-2744),
// capped by `measured_supply_v` when > 0. Uses fast safeguarded secant-
// bisection so away from the voltage knee it converges in 2 passes and across
// the knee in 3-5 passes to < 5 mV.
double SolveBusVoltageForClamped(
    const SwerveDynamicModel& model,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    double f_trac, double measured_supply_v,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat) noexcept {
  const double v_oc = model.battery.nominal_voltage_v;
  const double r_int = model.battery.internal_resistance_ohm;
  const double base_a = model.battery.base_current_a;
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

}  // namespace

DriveMotorSpec DriveMotorSpec::KrakenX60(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  DriveMotorSpec s;
  s.free_speed_rps_at_12v = 6000.0 / 60.0;
  s.stall_current_a_at_12v = 366.0;
  s.free_current_a_at_12v = 2.0;
  s.stall_torque_nm_at_12v = 7.09;
  s.gear_ratio = gear_ratio;
  s.stator_limit_a = stator_limit_a;
  s.supply_limit_a = supply_limit_a;
  s.max_voltage_v = max_voltage_v;
  s.max_wheel_rps = max_wheel_rps;
  return s;
}

DriveMotorSpec DriveMotorSpec::KrakenX44(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  DriveMotorSpec s;
  s.free_speed_rps_at_12v = 7530.0 / 60.0;
  s.stall_current_a_at_12v = 275.0;
  s.free_current_a_at_12v = 2.0;
  s.stall_torque_nm_at_12v = 4.05;
  s.gear_ratio = gear_ratio;
  s.stator_limit_a = stator_limit_a;
  s.supply_limit_a = supply_limit_a;
  s.max_voltage_v = max_voltage_v;
  s.max_wheel_rps = max_wheel_rps;
  return s;
}

DriveMotorSpec DriveMotorSpec::Falcon500(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  DriveMotorSpec s;
  s.free_speed_rps_at_12v = 6380.0 / 60.0;
  s.stall_current_a_at_12v = 257.0;
  s.free_current_a_at_12v = 1.5;
  s.stall_torque_nm_at_12v = 4.69;
  s.gear_ratio = gear_ratio;
  s.stator_limit_a = stator_limit_a;
  s.supply_limit_a = supply_limit_a;
  s.max_voltage_v = max_voltage_v;
  s.max_wheel_rps = max_wheel_rps;
  return s;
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
  RequireFiniteNonNegative(battery.brownout_voltage_v,
                           "battery.brownout_voltage_v");

  Eigen::Matrix3d gram = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < module_count; ++i) {
    const SwerveModuleLayout& mod = modules[i];
    if (!(std::isfinite(mod.x_m) && std::isfinite(mod.y_m))) {
      throw std::invalid_argument("SwerveDynamicModel: module " +
                                  std::to_string(i) +
                                  " coordinates must be finite");
    }
    RequireFinitePositive(mod.wheel_radius_m, "modules[i].wheel_radius_m");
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
  has_precomputed_gram_inv_ = true;
}

double SwerveDynamicModel::effective_moi_kg_m2() const noexcept {
  if (moment_of_inertia_kg_m2 > 0.0 && std::isfinite(moment_of_inertia_kg_m2)) {
    return moment_of_inertia_kg_m2;
  }
  if (module_count == 0) return 1e-6;
  double mean_r2 = 0.0;
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    mean_r2 +=
        modules[i].x_m * modules[i].x_m + modules[i].y_m * modules[i].y_m;
  }
  mean_r2 /= static_cast<double>(std::min(module_count, kMaxModules));
  return std::max(1e-6, mass_kg * mean_r2);
}

double SwerveDynamicModel::max_tire_force_per_module_n() const noexcept {
  if (!(traction_coefficient > 0.0) || module_count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return traction_margin * traction_coefficient * mass_kg * kGravityMps2 /
         static_cast<double>(module_count);
}

double SwerveDynamicModel::max_linear_speed_mps(
    double supply_v) const noexcept {
  if (module_count == 0) return 0.0;
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(battery);
  const double v_ceil = VoltageCeiling(drive_motor, bus_v);
  // Exact electrical no-load free speed at v_ceil (matching k_e +
  // 2*pi*R*b_m/k_t
  // == 12 / free_speed_rps_at_12v).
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
  const double v_ceil = VoltageCeiling(drive_motor, bus_v);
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
  const double v_ceil = VoltageCeiling(drive_motor, bus_v);
  const double omega_wheel = wheel_speed_mps / r_wheel;
  const double omega_r = omega_wheel * drive_motor.gear_ratio;
  const double rps = omega_r / kTau;

  const double r_ohm = drive_motor.resistance_ohm();
  const double v_bemf = drive_motor.back_emf_v_per_rps() * rps;
  const double kt = drive_motor.torque_constant_nm_per_a();
  const double bm = drive_motor.no_load_damping_nm_per_radps();

  const double v_hi = LimitWindingVoltage(drive_motor, v_ceil, bus_v, rps);
  const double v_lo = LimitWindingVoltage(drive_motor, -v_ceil, bus_v, rps);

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

  const double f_trac = max_tire_force_per_module_n();
  for (std::size_t i = 0; i < module_count; ++i) {
    if (std::isfinite(f_trac) &&
        std::hypot(kin[i].f_long_req, kin[i].f_lat_req) > f_trac + 1e-6) {
      return false;
    }
  }

  // Solve sagged bus voltage for these exact requested forces.
  const double v_oc = battery.nominal_voltage_v;
  const double r_int = battery.internal_resistance_ohm;
  const double base_a = battery.base_current_a;
  const bool has_measured =
      std::isfinite(measured_supply_v) && measured_supply_v > 0.0;

  double v_bus = v_oc;
  if (r_int > 0.0) {
    // Evaluate motor supply current at a candidate bus voltage assuming
    // requested forces are produced.
    const auto motor_supply_at = [&](double v) {
      double sum = 0.0;
      for (std::size_t i = 0; i < module_count; ++i) {
        sum += ModuleSupplyCurrent(drive_motor, modules[i].wheel_radius_m,
                                   kin[i].f_long_req, kin[i].v_long, v);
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
      for (int iter = 0; iter < 16; ++iter) {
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

  const double f_trac = max_tire_force_per_module_n();
  std::array<double, kMaxModules> f_long{};
  std::array<double, kMaxModules> f_lat{};
  const double v_bus = SolveBusVoltageForClamped(
      *this, kin, f_trac, measured_supply_v, f_long, f_lat);
  if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = v_bus;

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

  const double ax_b_feas = fx_total / mass_kg;
  const double ay_b_feas = fy_total / mass_kg;
  const double alpha_feas = tau_total / effective_moi_kg_m2();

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
