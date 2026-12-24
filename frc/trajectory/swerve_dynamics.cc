#include "frc/trajectory/swerve_dynamics.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

#include "talOS/dynamics/dc_motor_model.h"

namespace frc::trajectory {
namespace {

constexpr double kTauRad = 2.0 * std::numbers::pi;
constexpr double kNominalMotorVoltageV = 12.0;
constexpr double kPatchSpeedThresholdMps = 0.05;
constexpr double kMinGramDeterminant = 1e-9;
constexpr double kMinForceDirN = 1e-9;
constexpr double kMinModuleRadiusM = 1e-6;
constexpr double kFeasibilityEps = 1e-6;
constexpr double kDefaultRestingBatteryV = 12.6;
constexpr double kMaxBatteryVoltageV = 16.0;
constexpr double kBatterySagTolV = 1e-4;
constexpr int kBatterySagMaxIters = 20;
constexpr double kBrownoutSafetyMarginV = 1e-4;
constexpr int kBrownoutBisectIters = 18;
constexpr int kMaxFixedPointPasses = 16;
constexpr double kFixedPointTolMps2 = 1e-5;
constexpr double kStripActiveTolN = 1e-6;
constexpr double kMinWheelRadiusSqM2 = 1e-12;

// Precomputed electrical/mechanical drive-motor parameters and hoisted
// reciprocals so `ClampModulesAtSupply`, `WheelLongitudinalForceBounds`, and
// `ModuleSupplyCurrentImpl` execute one authoritative physics implementation
// with zero heap allocations.
struct PrecomputedDriveMotor {
  talos::dynamics::DcMotorSpec dc{};
  double max_voltage_v = kNominalMotorVoltageV;
  double stator_limit_a = 0.0;
  double supply_limit_a = 0.0;
  double max_wheel_rps = 0.0;
  double r_ohm = 0.0;
  double inv_r_ohm = 0.0;
  double ke_rps = 0.0;
  double kt = 0.0;
  double inv_kt = 0.0;
  double bm = 0.0;
  double gear = 1.0;
  double inv_gear = 1.0;
  bool has_wheel_cap = false;
  bool has_supply_lim = false;

  struct RotorState {
    double omega_r = 0.0;
    double rps = 0.0;
    double v_bemf = 0.0;
  };

  static inline PrecomputedDriveMotor From(const DriveMotorSpec& dm) noexcept {
    PrecomputedDriveMotor p;
    p.dc = dm.dc_spec();
    p.max_voltage_v = dm.max_voltage_v;
    p.stator_limit_a = dm.stator_limit_a;
    p.supply_limit_a = dm.supply_limit_a;
    p.max_wheel_rps = dm.max_wheel_rps;
    p.r_ohm = p.dc.resistance_ohm();
    p.inv_r_ohm = (p.r_ohm > 0.0) ? (1.0 / p.r_ohm) : 0.0;
    p.ke_rps = p.dc.back_emf_v_per_rps();
    p.kt = p.dc.torque_constant_nm_per_a();
    p.inv_kt = (p.kt > 0.0) ? (1.0 / p.kt) : 0.0;
    p.bm = p.dc.no_load_damping_nm_per_radps();
    p.gear = dm.gear_ratio;
    p.inv_gear = (p.gear > 0.0) ? (1.0 / p.gear) : 0.0;
    p.has_wheel_cap = std::isfinite(dm.max_wheel_rps) && dm.max_wheel_rps > 0.0;
    p.has_supply_lim =
        std::isfinite(dm.supply_limit_a) && dm.supply_limit_a > 0.0;
    return p;
  }

  inline double LimitVoltage(double volts, double bus_v,
                             double rps) const noexcept {
    return talos::dynamics::LimitWindingVoltage(
        dc, volts, bus_v, rps, max_voltage_v, stator_limit_a, supply_limit_a);
  }

  inline RotorState EvalRotor(double wheel_radius_m,
                              double v_long_mps) const noexcept {
    if (!(wheel_radius_m > 0.0)) return {};
    const double omega_r = (v_long_mps / wheel_radius_m) * gear;
    const double rps = omega_r / kTauRad;
    return {omega_r, rps, ke_rps * rps};
  }

  inline WheelForceBounds ForceBounds(double wheel_radius_m, double v_long_mps,
                                      double bus_v, double v_ceil,
                                      const RotorState& rotor) const noexcept {
    if (!(wheel_radius_m > 0.0)) return {};
    const double v_hi = LimitVoltage(v_ceil, bus_v, rotor.rps);
    const double v_lo = LimitVoltage(-v_ceil, bus_v, rotor.rps);
    const double gear_over_r = gear / wheel_radius_m;
    double f_min = gear_over_r * (kt * (v_lo - rotor.v_bemf) * inv_r_ohm -
                                  bm * rotor.omega_r);
    double f_max = gear_over_r * (kt * (v_hi - rotor.v_bemf) * inv_r_ohm -
                                  bm * rotor.omega_r);
    if (f_min > f_max) std::swap(f_min, f_max);
    if (has_wheel_cap) {
      const double v_cap = kTauRad * wheel_radius_m * max_wheel_rps;
      if (v_long_mps >= v_cap) f_max = std::min(f_max, 0.0);
      if (v_long_mps <= -v_cap) f_min = std::max(f_min, 0.0);
    }
    return {f_min, f_max};
  }

  inline double SupplyCurrent(double wheel_radius_m, double f_long_n,
                              double bus_v,
                              const RotorState& rotor) const noexcept {
    if (!(bus_v > 0.0) || !(wheel_radius_m > 0.0)) return 0.0;
    const double tau_rotor = f_long_n * wheel_radius_m * inv_gear;
    const double i_stator_req = (tau_rotor + bm * rotor.omega_r) * inv_kt;
    const double v_raw = rotor.v_bemf + i_stator_req * r_ohm;
    const double v_lim = LimitVoltage(v_raw, bus_v, rotor.rps);
    const double i_stator = (v_lim - rotor.v_bemf) * inv_r_ohm;
    const double current_a = (v_lim * i_stator) / bus_v;
    return has_supply_lim ? std::min(supply_limit_a, current_a) : current_a;
  }
};

// Resting open-circuit minus non-drive battery voltage.
double RestingSupplyVoltage(const BatterySpec& b) noexcept {
  const double v_oc =
      (std::isfinite(b.nominal_voltage_v) && b.nominal_voltage_v > 0.0)
          ? b.nominal_voltage_v
          : kDefaultRestingBatteryV;
  const double r_int = (std::isfinite(b.internal_resistance_ohm) &&
                        b.internal_resistance_ohm > 0.0)
                           ? b.internal_resistance_ohm
                           : 0.0;
  const double non_drive_a = b.total_non_drive_current_a();
  return std::clamp(v_oc - r_int * non_drive_a, 0.0, kMaxBatteryVoltageV);
}

double ModuleSupplyCurrentImpl(const PrecomputedDriveMotor& motor,
                               double wheel_radius_m, double f_long_n,
                               double v_long_mps, double supply_v) noexcept {
  if (!(supply_v > 0.0) || !(wheel_radius_m > 0.0)) return 0.0;
  const PrecomputedDriveMotor::RotorState rotor =
      motor.EvalRotor(wheel_radius_m, v_long_mps);
  return motor.SupplyCurrent(wheel_radius_m, f_long_n, supply_v, rotor);
}

struct ModuleKinematics {
  double ux = 1.0;
  double uy = 0.0;
  double long_arm = 0.0;
  double v_patch = 0.0;
  double v_long = 0.0;
  double a_cor_long = 0.0;
  double a_long_req = 0.0;
  double f_long_req = 0.0;
  double f_lat_req = 0.0;
};

double ModuleReflectedMassKg(const SwerveDynamicModel& model,
                             std::size_t idx) noexcept {
  if (!(std::isfinite(model.drive_wheel_inertia_kg_m2) &&
        model.drive_wheel_inertia_kg_m2 > 0.0)) {
    return 0.0;
  }
  const double r = model.modules[idx].wheel_radius_m;
  const double r2 = r * r;
  return r2 > kMinWheelRadiusSqM2 ? model.drive_wheel_inertia_kg_m2 / r2 : 0.0;
}

bool ComputeModuleKinematics(
    const SwerveDynamicModel& model, double vx_b, double vy_b, double omega,
    double ax_b, double ay_b, double alpha,
    const std::array<double, SwerveDynamicModel::kMaxModules>* wheel_angles_rad,
    std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>&
        out) noexcept {
  const double moi = model.effective_moi_kg_m2();
  std::array<double, SwerveDynamicModel::kMaxModules> fx_i{};
  std::array<double, SwerveDynamicModel::kMaxModules> fy_i{};
  if (!model.DistributeWrenchBody(model.mass_kg * ax_b, model.mass_kg * ay_b,
                                  moi * alpha, fx_i, fy_i)) {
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
      if (f_mag > kMinForceDirN) {
        ux = fx_i[i] / f_mag;
        uy = fy_i[i] / f_mag;
      }
    }
    const double lat_x = -uy;
    const double lat_y = ux;
    const double long_arm = mod.x_m * uy - mod.y_m * ux;
    // Rotating-frame time derivative of v_long_i with body-fixed wheel heading:
    // d(v_long)/dt = (a_x - alpha*y)*u_x + (a_y + alpha*x)*u_y
    //                + omega*(v_y*u_x - v_x*u_y).
    const double a_cor = omega * (vy_b * ux - vx_b * uy);
    out[i].ux = ux;
    out[i].uy = uy;
    out[i].long_arm = long_arm;
    out[i].v_patch = v_p;
    out[i].v_long = v_px * ux + v_py * uy;
    out[i].a_cor_long = a_cor;
    out[i].a_long_req = ax_b * ux + ay_b * uy + alpha * long_arm + a_cor;
    out[i].f_long_req = fx_i[i] * ux + fy_i[i] * uy;
    out[i].f_lat_req = fx_i[i] * lat_x + fy_i[i] * lat_y;
  }
  return true;
}

// Projects each module's requested ground force onto the exact convex
// intersection of its tire friction circle `f_trac[i]` and its motor
// longitudinal ground-force strip `[bounds.min_n - inertial_n,
// bounds.max_n - inertial_n]`, returning total motor supply current at
// `supply_v`.
double ClampModulesAtSupply(
    const SwerveDynamicModel& model, const PrecomputedDriveMotor& motor,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    const std::array<double, SwerveDynamicModel::kMaxModules>& a_long_eff,
    double supply_v,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat,
    std::array<bool, SwerveDynamicModel::kMaxModules>* out_strip_active =
        nullptr) noexcept {
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(model.battery);
  const double v_ceil =
      talos::dynamics::VoltageCeiling(motor.max_voltage_v, bus_v);

  double total_motor_a = 0.0;
  for (std::size_t i = 0; i < model.module_count; ++i) {
    const double r_wheel = model.modules[i].wheel_radius_m;
    const double v_long = kin[i].v_long;
    const PrecomputedDriveMotor::RotorState rotor =
        motor.EvalRotor(r_wheel, v_long);
    const WheelForceBounds bounds =
        motor.ForceBounds(r_wheel, v_long, bus_v, v_ceil, rotor);
    const double m_w = ModuleReflectedMassKg(model, i);
    const double inertial_n = m_w * a_long_eff[i];
    const double min_ground = bounds.min_n - inertial_n;
    const double max_ground = bounds.max_n - inertial_n;

    // Project directly in wheel local (longitudinal, lateral) frame where
    // u = (1, 0), v = (0, 1).
    const WheelForce2D proj =
        ProjectDiskIntersectStrip(kin[i].f_long_req, kin[i].f_lat_req, 1.0, 0.0,
                                  f_trac[i], min_ground, max_ground);
    const double f_long = proj.fx_n;
    const double f_lat = proj.fy_n;
    out_f_long[i] = f_long;
    out_f_lat[i] = f_lat;

    if (out_strip_active != nullptr) {
      const bool on_strip = m_w > 0.0 && f_trac[i] > 0.0 &&
                            ((f_long <= min_ground + kStripActiveTolN &&
                              kin[i].f_long_req < min_ground) ||
                             (f_long >= max_ground - kStripActiveTolN &&
                              kin[i].f_long_req > max_ground));
      (*out_strip_active)[i] = on_strip;
    }

    const double f_long_motor = f_long + inertial_n;
    total_motor_a += motor.SupplyCurrent(r_wheel, f_long_motor, bus_v, rotor);
  }
  return total_motor_a;
}

// Solves V_bus = V_oc - R_int * max(0, I_non_drive + motor_current_at(V_bus))
// to < 5 mV, clamped to [0, kMaxBatteryVoltageV] and capped by
// `measured_supply_v` when finite and positive.
template <typename MotorCurrentFn>
double SolveBatterySagVoltage(const BatterySpec& battery,
                              double measured_supply_v,
                              MotorCurrentFn&& motor_current_at) noexcept {
  const double v_oc = battery.nominal_voltage_v;
  const double r_int = battery.internal_resistance_ohm;
  const double base_a = battery.total_non_drive_current_a();
  if (!std::isfinite(v_oc) || !std::isfinite(r_int) || !std::isfinite(base_a)) {
    return 0.0;
  }
  double v_bus = v_oc;
  if (r_int > 0.0) {
    if (r_int * base_a >= v_oc) {
      v_bus = 0.0;
    } else {
      const auto residual = [&](double v) noexcept {
        const double motor_a = motor_current_at(v);
        const double i_total =
            std::isfinite(motor_a) ? std::max(0.0, base_a + motor_a) : base_a;
        return v + r_int * i_total - v_oc;
      };
      const double v_rest = v_oc - r_int * base_a;
      const double f_rest = residual(v_rest);
      if (std::abs(f_rest) <= kBatterySagTolV) {
        v_bus = v_rest;
      } else if (f_rest < 0.0 && residual(v_oc) <= 0.0) {
        v_bus = v_oc;
      } else {
        double lo = f_rest < 0.0 ? v_rest : 0.0;
        double hi = f_rest < 0.0 ? v_oc : v_rest;
        for (int iter = 0;
             iter < kBatterySagMaxIters && (hi - lo) > kBatterySagTolV;
             ++iter) {
          const double mid = 0.5 * (lo + hi);
          const double f_mid = residual(mid);
          if (std::abs(f_mid) <= kBatterySagTolV) {
            lo = hi = mid;
            break;
          }
          (f_mid < 0.0 ? lo : hi) = mid;
        }
        v_bus = 0.5 * (lo + hi);
      }
    }
  }
  double v_final = std::clamp(v_bus, 0.0, kMaxBatteryVoltageV);
  if (std::isfinite(measured_supply_v) && measured_supply_v > 0.0) {
    v_final = std::min(v_final, measured_supply_v);
  }
  return v_final;
}

double SolveBusVoltageForClamped(
    const SwerveDynamicModel& model, const PrecomputedDriveMotor& motor,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    const std::array<double, SwerveDynamicModel::kMaxModules>& a_long_eff,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    double measured_supply_v,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat,
    std::array<bool, SwerveDynamicModel::kMaxModules>* out_strip_active =
        nullptr) noexcept {
  double last_clamped_v = std::numeric_limits<double>::quiet_NaN();
  const double v_final = SolveBatterySagVoltage(
      model.battery, measured_supply_v, [&](double v) noexcept {
        last_clamped_v = v;
        return ClampModulesAtSupply(model, motor, kin, a_long_eff, v, f_trac,
                                    out_f_long, out_f_lat, out_strip_active);
      });
  if (last_clamped_v != v_final) {
    ClampModulesAtSupply(model, motor, kin, a_long_eff, v_final, f_trac,
                         out_f_long, out_f_lat, out_strip_active);
  }
  return v_final;
}

// Scales down positive-current longitudinal motor forces so the resulting
// sagged bus voltage stays at or above `battery.brownout_voltage_v`. Returns
// false if even zero positive drive draw browns out the battery.
bool EnforceBrownoutVoltage(
    const SwerveDynamicModel& model, const PrecomputedDriveMotor& motor,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    const std::array<double, SwerveDynamicModel::kMaxModules>& a_long_eff,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    double measured_supply_v,
    std::array<double, SwerveDynamicModel::kMaxModules>& io_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& io_f_lat,
    double& io_v_bus) noexcept {
  const double v_brown = model.battery.brownout_voltage_v;
  if (!(std::isfinite(v_brown) && v_brown > 0.0) || io_v_bus >= v_brown) {
    return true;
  }
  const double v_oc = model.battery.nominal_voltage_v;
  const double r_int = model.battery.internal_resistance_ohm;
  const double base_a = model.battery.total_non_drive_current_a();
  if (!(std::isfinite(v_oc) && std::isfinite(r_int) && std::isfinite(base_a) &&
        r_int > 0.0)) {
    return false;
  }

  std::array<double, SwerveDynamicModel::kMaxModules> f_long_b{};
  std::array<double, SwerveDynamicModel::kMaxModules> f_lat_b{};
  ClampModulesAtSupply(model, motor, kin, a_long_eff, v_brown, f_trac, f_long_b,
                       f_lat_b);

  const double v_ceil_b =
      talos::dynamics::VoltageCeiling(motor.max_voltage_v, v_brown);
  std::array<PrecomputedDriveMotor::RotorState, SwerveDynamicModel::kMaxModules>
      rotors{};
  std::array<WheelForceBounds, SwerveDynamicModel::kMaxModules> bounds_b{};
  std::array<double, SwerveDynamicModel::kMaxModules> inertial_n{};
  std::array<double, SwerveDynamicModel::kMaxModules> f_motor_b{};
  std::array<bool, SwerveDynamicModel::kMaxModules> drawing{};
  for (std::size_t i = 0; i < model.module_count; ++i) {
    const double r_wheel = model.modules[i].wheel_radius_m;
    rotors[i] = motor.EvalRotor(r_wheel, kin[i].v_long);
    bounds_b[i] =
        motor.ForceBounds(r_wheel, kin[i].v_long, v_brown, v_ceil_b, rotors[i]);
    inertial_n[i] = ModuleReflectedMassKg(model, i) * a_long_eff[i];
    f_motor_b[i] = f_long_b[i] + inertial_n[i];
    drawing[i] =
        motor.SupplyCurrent(r_wheel, f_motor_b[i], v_brown, rotors[i]) > 0.0;
  }

  auto eval_at_scale =
      [&](double gamma,
          std::array<double, SwerveDynamicModel::kMaxModules>& f_long_out,
          std::array<double, SwerveDynamicModel::kMaxModules>& f_lat_out,
          std::array<double, SwerveDynamicModel::kMaxModules>&
              f_motor_out) noexcept {
        double sum_a = 0.0;
        for (std::size_t i = 0; i < model.module_count; ++i) {
          const double r_wheel = model.modules[i].wheel_radius_m;
          if (drawing[i]) {
            const double f_motor_cand = std::clamp(
                gamma * f_motor_b[i], bounds_b[i].min_n, bounds_b[i].max_n);
            const double f_ground_cand = f_motor_cand - inertial_n[i];
            const WheelForce2D proj = ProjectDiskIntersectStrip(
                f_ground_cand, f_lat_b[i], 1.0, 0.0, f_trac[i],
                bounds_b[i].min_n - inertial_n[i],
                bounds_b[i].max_n - inertial_n[i]);
            f_long_out[i] = proj.fx_n;
            f_lat_out[i] = proj.fy_n;
            f_motor_out[i] = f_long_out[i] + inertial_n[i];
          } else {
            f_long_out[i] = f_long_b[i];
            f_lat_out[i] = f_lat_b[i];
            f_motor_out[i] = f_motor_b[i];
          }
          sum_a +=
              motor.SupplyCurrent(r_wheel, f_motor_out[i], v_brown, rotors[i]);
        }
        return v_oc - r_int * std::max(0.0, base_a + sum_a);
      };

  std::array<double, SwerveDynamicModel::kMaxModules> f_long_try{};
  std::array<double, SwerveDynamicModel::kMaxModules> f_lat_try{};
  std::array<double, SwerveDynamicModel::kMaxModules> f_motor_try{};
  if (eval_at_scale(0.0, f_long_try, f_lat_try, f_motor_try) < v_brown) {
    return false;
  }

  double lo = 0.0;
  double hi = 1.0;
  for (int iter = 0; iter < kBrownoutBisectIters; ++iter) {
    const double mid = 0.5 * (lo + hi);
    const double v_at_mid =
        eval_at_scale(mid, f_long_try, f_lat_try, f_motor_try);
    if (v_at_mid >= v_brown + kBrownoutSafetyMarginV) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  eval_at_scale(lo, io_f_long, io_f_lat, f_motor_try);
  io_v_bus = SolveBatterySagVoltage(
      model.battery, measured_supply_v, [&](double v) noexcept {
        double sum = 0.0;
        for (std::size_t i = 0; i < model.module_count; ++i) {
          sum += motor.SupplyCurrent(model.modules[i].wheel_radius_m,
                                     f_motor_try[i], v, rotors[i]);
        }
        return sum;
      });
  return io_v_bus >= v_brown - kFeasibilityEps;
}

}  // namespace

double SwerveDynamicModel::resting_supply_voltage_v() const noexcept {
  return RestingSupplyVoltage(battery);
}

double SwerveDynamicModel::max_module_speed_mps(
    std::size_t module_idx, double supply_v) const noexcept {
  if (module_idx >= module_count || module_idx >= kMaxModules) return 0.0;
  const double r_wheel = modules[module_idx].wheel_radius_m;
  if (!(std::isfinite(r_wheel) && r_wheel > 0.0) ||
      !(std::isfinite(drive_motor.free_speed_rps_at_12v) &&
        drive_motor.free_speed_rps_at_12v > 0.0) ||
      !(std::isfinite(drive_motor.gear_ratio) &&
        drive_motor.gear_ratio > 0.0)) {
    return 0.0;
  }
  const double bus_v = (std::isfinite(supply_v) && supply_v > 0.0)
                           ? supply_v
                           : RestingSupplyVoltage(battery);
  const double v_ceil =
      talos::dynamics::VoltageCeiling(drive_motor.max_voltage_v, bus_v);
  double max_wheel_rps =
      (v_ceil / kNominalMotorVoltageV) *
      (drive_motor.free_speed_rps_at_12v / drive_motor.gear_ratio);
  if (std::isfinite(drive_motor.max_wheel_rps) &&
      drive_motor.max_wheel_rps > 0.0) {
    max_wheel_rps = std::min(max_wheel_rps, drive_motor.max_wheel_rps);
  }
  const double v_wheel = kTauRad * r_wheel * max_wheel_rps;
  return std::isfinite(v_wheel) ? std::max(0.0, v_wheel) : 0.0;
}

double SwerveDynamicModel::max_linear_speed_mps(
    double supply_v) const noexcept {
  if (module_count == 0) return 0.0;
  double v_max = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    v_max = std::min(v_max, max_module_speed_mps(i, supply_v));
  }
  return std::isfinite(v_max) ? std::max(0.0, v_max) : 0.0;
}

double SwerveDynamicModel::max_angular_speed_radps(
    double supply_v) const noexcept {
  if (module_count == 0) return 0.0;
  double omega_max = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
    const double r_mod = std::hypot(modules[i].x_m, modules[i].y_m);
    if (r_mod > kMinModuleRadiusM) {
      omega_max =
          std::min(omega_max, max_module_speed_mps(i, supply_v) / r_mod);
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
  const PrecomputedDriveMotor motor = PrecomputedDriveMotor::From(drive_motor);
  const double v_ceil =
      talos::dynamics::VoltageCeiling(motor.max_voltage_v, bus_v);
  const PrecomputedDriveMotor::RotorState rotor =
      motor.EvalRotor(r_wheel, wheel_speed_mps);
  return motor.ForceBounds(r_wheel, wheel_speed_mps, bus_v, v_ceil, rotor);
}

double SwerveDynamicModel::ModuleSupplyCurrent(std::size_t module_idx,
                                               double f_long_n,
                                               double wheel_speed_mps,
                                               double supply_v) const noexcept {
  if (module_idx >= module_count || module_idx >= kMaxModules ||
      !std::isfinite(f_long_n) || !std::isfinite(wheel_speed_mps)) {
    return 0.0;
  }
  const PrecomputedDriveMotor motor = PrecomputedDriveMotor::From(drive_motor);
  return ModuleSupplyCurrentImpl(motor, modules[module_idx].wheel_radius_m,
                                 f_long_n, wheel_speed_mps, supply_v);
}

double SwerveDynamicModel::PredictSupplyVoltageFromWheelForces(
    const std::array<double, kMaxModules>& f_long_n,
    const std::array<double, kMaxModules>& v_long_mps,
    double measured_supply_v) const noexcept {
  const PrecomputedDriveMotor motor = PrecomputedDriveMotor::From(drive_motor);
  return SolveBatterySagVoltage(
      battery, measured_supply_v, [&](double v) noexcept {
        double sum = 0.0;
        for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
          sum += ModuleSupplyCurrentImpl(motor, modules[i].wheel_radius_m,
                                         f_long_n[i], v_long_mps[i], v);
        }
        return sum;
      });
}

bool SwerveDynamicModel::DistributeWrenchBody(
    double fx_n, double fy_n, double tau_z_nm,
    std::array<double, kMaxModules>& fx_i_n,
    std::array<double, kMaxModules>& fy_i_n) const noexcept {
  const std::size_t n = module_count;
  if (n < 2 || n > kMaxModules ||
      !(std::isfinite(fx_n) && std::isfinite(fy_n) &&
        std::isfinite(tau_z_nm))) {
    return false;
  }
  double lx = 0.0;
  double ly = 0.0;
  double lt = 0.0;
  if (has_precomputed_gram_inv_) {
    const Eigen::Vector3d lam =
        wrench_gram_inv_ * Eigen::Vector3d(fx_n, fy_n, tau_z_nm);
    lx = lam(0);
    ly = lam(1);
    lt = lam(2);
  } else {
    double sx = 0.0;
    double sy = 0.0;
    double sr2 = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const double x = modules[i].x_m;
      const double y = modules[i].y_m;
      if (!(std::isfinite(x) && std::isfinite(y))) return false;
      sx += x;
      sy += y;
      sr2 += x * x + y * y;
    }
    const auto nd = static_cast<double>(n);
    const double cx = sx / nd;
    const double cy = sy / nd;
    const double denom = sr2 - (sx * sx + sy * sy) / nd;
    if (!(denom > kMinGramDeterminant)) return false;
    lt = (tau_z_nm + cy * fx_n - cx * fy_n) / denom;
    lx = fx_n / nd + cy * lt;
    ly = fy_n / nd - cx * lt;
  }
  if (!(std::isfinite(lx) && std::isfinite(ly) && std::isfinite(lt))) {
    return false;
  }
  for (std::size_t i = 0; i < n; ++i) {
    fx_i_n[i] = lx - modules[i].y_m * lt;
    fy_i_n[i] = ly + modules[i].x_m * lt;
  }
  return true;
}

bool SwerveDynamicModel::IsAccelerationFeasibleBody(
    double vx_b, double vy_b, double omega, double ax_b, double ay_b,
    double alpha, double measured_supply_v,
    const std::array<double, kMaxModules>* wheel_angles_rad) const noexcept {
  if (!(std::isfinite(vx_b) && std::isfinite(vy_b) && std::isfinite(omega) &&
        std::isfinite(ax_b) && std::isfinite(ay_b) && std::isfinite(alpha))) {
    return false;
  }
  std::array<ModuleKinematics, kMaxModules> kin{};
  if (!ComputeModuleKinematics(*this, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                               wheel_angles_rad, kin)) {
    return false;
  }

  // Reject states where any module's wheel ground speed exceeds its physical
  // speed ceiling (min of electrical free speed and `max_wheel_rps`), even at
  // steady cruise (`f_long_req == 0`).
  const double v_rest = RestingSupplyVoltage(battery);
  const double v_supply_cap =
      (std::isfinite(measured_supply_v) && measured_supply_v > 0.0)
          ? std::min(v_rest, measured_supply_v)
          : v_rest;
  for (std::size_t i = 0; i < module_count; ++i) {
    const double v_cap = max_module_speed_mps(i, v_supply_cap);
    if (kin[i].v_patch > v_cap + kFeasibilityEps ||
        std::abs(kin[i].v_long) > v_cap + kFeasibilityEps) {
      return false;
    }
  }

  const std::array<double, kMaxModules> f_trac = max_tire_forces_n(ax_b, ay_b);
  for (std::size_t i = 0; i < module_count; ++i) {
    if (std::isfinite(f_trac[i]) &&
        std::hypot(kin[i].f_long_req, kin[i].f_lat_req) >
            f_trac[i] + kFeasibilityEps) {
      return false;
    }
  }

  std::array<double, kMaxModules> f_long_motor{};
  std::array<double, kMaxModules> v_long{};
  for (std::size_t i = 0; i < module_count; ++i) {
    const double m_w = ModuleReflectedMassKg(*this, i);
    f_long_motor[i] = kin[i].f_long_req + m_w * kin[i].a_long_req;
    v_long[i] = kin[i].v_long;
  }
  const double v_bus = PredictSupplyVoltageFromWheelForces(f_long_motor, v_long,
                                                           measured_supply_v);
  if (v_bus < battery.brownout_voltage_v - kFeasibilityEps) return false;

  for (std::size_t i = 0; i < module_count; ++i) {
    const WheelForceBounds bounds =
        WheelLongitudinalForceBounds(i, kin[i].v_long, v_bus);
    if (f_long_motor[i] < bounds.min_n - kFeasibilityEps ||
        f_long_motor[i] > bounds.max_n + kFeasibilityEps) {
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
  const double v_rest = RestingSupplyVoltage(battery);
  const double v_supply_cap =
      (std::isfinite(measured_supply_v) && measured_supply_v > 0.0)
          ? std::min(v_rest, measured_supply_v)
          : v_rest;
  const double v_brown = (std::isfinite(battery.brownout_voltage_v) &&
                          battery.brownout_voltage_v > 0.0)
                             ? battery.brownout_voltage_v
                             : 0.0;
  if (v_brown > 0.0 && v_supply_cap < v_brown - kFeasibilityEps) {
    if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = v_supply_cap;
    return {};
  }

  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  const double vx_b = c * vx_field + s * vy_field;
  const double vy_b = -s * vx_field + c * vy_field;
  const double ax_b = c * ax_field + s * ay_field;
  const double ay_b = -s * ax_field + c * ay_field;

  std::array<ModuleKinematics, kMaxModules> kin{};
  if (!ComputeModuleKinematics(*this, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                               nullptr, kin)) {
    if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = 0.0;
    return {};
  }

  const PrecomputedDriveMotor motor = PrecomputedDriveMotor::From(drive_motor);
  const double moi = effective_moi_kg_m2();
  const bool has_cg = std::isfinite(cg_height_m) && cg_height_m > 0.0 &&
                      traction_coefficient > 0.0;
  const bool has_wheel_inertia = std::isfinite(drive_wheel_inertia_kg_m2) &&
                                 drive_wheel_inertia_kg_m2 > 0.0;
  const int max_passes =
      (has_cg || has_wheel_inertia) ? kMaxFixedPointPasses : 1;

  // Clamp the initial quasi-static CG load-transfer iterate inside the static
  // traction disk `mu_eff * g` so arbitrarily large infeasible requests start
  // near the physical manifold and converge reliably.
  double ax_eff = ax_b;
  double ay_eff = ay_b;
  double alpha_eff = alpha;
  if (has_cg) {
    const double a_trac_max = std::clamp(traction_margin, 0.0, 1.0) *
                              traction_coefficient *
                              talos::dynamics::kGravityMps2;
    const double a_mag = std::hypot(ax_eff, ay_eff);
    if (a_mag > a_trac_max && a_mag > 0.0) {
      const double scale = a_trac_max / a_mag;
      ax_eff *= scale;
      ay_eff *= scale;
    }
  }

  double ax_b_feas = 0.0;
  double ay_b_feas = 0.0;
  double alpha_feas = 0.0;
  double v_bus = 0.0;
  std::array<double, kMaxModules> f_trac{};
  std::array<double, kMaxModules> a_long_eff{};
  std::array<double, kMaxModules> f_long{};
  std::array<double, kMaxModules> f_lat{};
  std::array<bool, kMaxModules> strip_active{};

  for (int pass = 0; pass < max_passes; ++pass) {
    f_trac = max_tire_forces_n(ax_eff, ay_eff);
    for (std::size_t i = 0; i < module_count; ++i) {
      a_long_eff[i] = has_wheel_inertia
                          ? (ax_eff * kin[i].ux + ay_eff * kin[i].uy +
                             alpha_eff * kin[i].long_arm + kin[i].a_cor_long)
                          : 0.0;
    }

    strip_active.fill(false);
    v_bus = SolveBusVoltageForClamped(
        *this, motor, kin, a_long_eff, f_trac, measured_supply_v, f_long, f_lat,
        has_wheel_inertia ? &strip_active : nullptr);

    bool brownout_capped = false;
    if (v_brown > 0.0 && v_bus < v_brown) {
      brownout_capped = true;
      strip_active.fill(false);
      if (!EnforceBrownoutVoltage(*this, motor, kin, a_long_eff, f_trac,
                                  measured_supply_v, f_long, f_lat, v_bus)) {
        if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = v_bus;
        return {};
      }
    }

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

    bool solved_coupled = false;
    if (has_wheel_inertia && !brownout_capped) {
      bool any_strip = false;
      for (std::size_t i = 0; i < module_count; ++i) {
        if (strip_active[i]) {
          any_strip = true;
          break;
        }
      }
      if (any_strip) {
        Eigen::Matrix3d m_eff = Eigen::Matrix3d::Zero();
        m_eff(0, 0) = mass_kg;
        m_eff(1, 1) = mass_kg;
        m_eff(2, 2) = moi;
        Eigen::Vector3d rhs(fx_total, fy_total, tau_total);
        for (std::size_t i = 0; i < module_count; ++i) {
          if (!strip_active[i]) continue;
          const double m_w = ModuleReflectedMassKg(*this, i);
          const Eigen::Vector3d j_long(kin[i].ux, kin[i].uy, kin[i].long_arm);
          m_eff += m_w * (j_long * j_long.transpose());
          rhs += (m_w * (a_long_eff[i] - kin[i].a_cor_long)) * j_long;
        }
        const Eigen::LLT<Eigen::Matrix3d> llt(m_eff);
        if (llt.info() == Eigen::Success) {
          const Eigen::Vector3d acc = llt.solve(rhs);
          if (acc.allFinite()) {
            ax_b_feas = acc(0);
            ay_b_feas = acc(1);
            alpha_feas = acc(2);
            solved_coupled = true;
          }
        }
      }
    }
    if (!solved_coupled) {
      ax_b_feas = fx_total / mass_kg;
      ay_b_feas = fy_total / mass_kg;
      alpha_feas = tau_total / moi;
    }

    const bool lin_converged =
        std::hypot(ax_b_feas - ax_eff, ay_b_feas - ay_eff) <=
        kFixedPointTolMps2;
    const bool ang_converged =
        !has_wheel_inertia ||
        std::abs(alpha_feas - alpha_eff) <= kFixedPointTolMps2;
    if ((!has_cg && !has_wheel_inertia) || (lin_converged && ang_converged)) {
      break;
    }
    if (has_cg || brownout_capped) {
      ax_eff = 0.5 * ax_eff + 0.5 * ax_b_feas;
      ay_eff = 0.5 * ay_eff + 0.5 * ay_b_feas;
      alpha_eff = 0.5 * alpha_eff + 0.5 * alpha_feas;
    } else {
      ax_eff = ax_b_feas;
      ay_eff = ay_b_feas;
      alpha_eff = alpha_feas;
    }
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

}  // namespace frc::trajectory
