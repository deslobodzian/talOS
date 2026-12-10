#include "frc/trajectory/swerve_dynamics.h"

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

namespace frc::trajectory {
namespace {

constexpr double kTau = 2.0 * std::numbers::pi;
constexpr double kNominalMotorVoltageV = 12.0;
constexpr double kPatchSpeedThresholdMps = 0.05;
constexpr double kMinGramDeterminant = 1e-9;
constexpr double kMinForceDirN = 1e-9;
constexpr double kMinModuleRadiusM = 1e-6;
constexpr double kFeasibilityEps = 1e-6;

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
    const double rps = omega_r / kTau;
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
      const double v_cap = kTau * wheel_radius_m * max_wheel_rps;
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
          : 12.6;
  const double r_int = (std::isfinite(b.internal_resistance_ohm) &&
                        b.internal_resistance_ohm > 0.0)
                           ? b.internal_resistance_ohm
                           : 0.0;
  const double non_drive_a = b.total_non_drive_current_a();
  return std::clamp(v_oc - r_int * non_drive_a, 0.0, 16.0);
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
  double v_patch = 0.0;
  double v_long = 0.0;
  double f_long_req = 0.0;
  double f_lat_req = 0.0;
};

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
    out[i].ux = ux;
    out[i].uy = uy;
    out[i].v_patch = v_p;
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
    const SwerveDynamicModel& model, const PrecomputedDriveMotor& motor,
    const std::array<ModuleKinematics, SwerveDynamicModel::kMaxModules>& kin,
    double supply_v,
    const std::array<double, SwerveDynamicModel::kMaxModules>& f_trac,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_long,
    std::array<double, SwerveDynamicModel::kMaxModules>& out_f_lat) noexcept {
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

    double f_long = std::clamp(kin[i].f_long_req, bounds.min_n, bounds.max_n);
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

    total_motor_a += motor.SupplyCurrent(r_wheel, f_long, bus_v, rotor);
  }
  return total_motor_a;
}

// Solves the battery sag equation V_bus = V_oc - R_int * max(0, I_non_drive +
// sum I_supply(V_bus)) deterministically, capped by `measured_supply_v` when
// > 0. Safeguarded secant-bisection converges in 2-5 passes to < 5 mV.
double SolveBusVoltageForClamped(
    const SwerveDynamicModel& model, const PrecomputedDriveMotor& motor,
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
          model, motor, kin, v_rest, f_trac, out_f_long, out_f_lat);
      const double res_rest = r_int * motor_a_rest;
      if (std::abs(res_rest) <= 5e-3) {
        v_bus = v_rest;
        already_clamped_at_v_bus = true;
      } else if (motor_a_rest < 0.0) {
        const double motor_a_voc = ClampModulesAtSupply(
            model, motor, kin, v_oc, f_trac, out_f_long, out_f_lat);
        if (base_a + motor_a_voc <= 0.0) {
          v_bus = v_oc;
          already_clamped_at_v_bus = true;
        } else {
          double lo = v_rest;
          double hi = v_oc;
          for (int iter = 0; iter < 5; ++iter) {
            const double mid = 0.5 * (lo + hi);
            const double motor_a = ClampModulesAtSupply(
                model, motor, kin, mid, f_trac, out_f_long, out_f_lat);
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
            model, motor, kin, v_guess, f_trac, out_f_long, out_f_lat);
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
                model, motor, kin, cand, f_trac, out_f_long, out_f_lat);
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
    ClampModulesAtSupply(model, motor, kin, v_final, f_trac, out_f_long,
                         out_f_lat);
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

DriveMotorSpec DriveMotorSpec::KrakenX60(double gear_ratio,
                                         double stator_limit_a,
                                         double supply_limit_a,
                                         double max_voltage_v,
                                         double max_wheel_rps) noexcept {
  return FromDcSpec(talos::dynamics::DcMotorSpec::KrakenX60(), gear_ratio,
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
  talos::dynamics::QuasiStaticNormalForces(mass_kg, cg_height_m, xs.data(),
                                           ys.data(), n, ax_body_mps2,
                                           ay_body_mps2, normals.data());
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
  const double v_wheel = kTau * r_wheel * max_wheel_rps;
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
  const double v_oc = battery.nominal_voltage_v;
  const double r_int = battery.internal_resistance_ohm;
  const double base_a = battery.total_non_drive_current_a();
  const bool has_measured =
      std::isfinite(measured_supply_v) && measured_supply_v > 0.0;

  double v_bus = v_oc;
  if (r_int > 0.0) {
    const PrecomputedDriveMotor motor =
        PrecomputedDriveMotor::From(drive_motor);
    const auto motor_supply_at = [&](double v) {
      double sum = 0.0;
      for (std::size_t i = 0; i < module_count && i < kMaxModules; ++i) {
        sum += ModuleSupplyCurrentImpl(motor, modules[i].wheel_radius_m,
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

  std::array<ModuleKinematics, kMaxModules> kin{};
  if (!ComputeModuleKinematics(*this, vx_b, vy_b, omega, ax_b, ay_b, alpha,
                               nullptr, kin)) {
    if (out_sagged_supply_v != nullptr) *out_sagged_supply_v = 0.0;
    return {};
  }

  const PrecomputedDriveMotor motor = PrecomputedDriveMotor::From(drive_motor);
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
    v_bus = SolveBusVoltageForClamped(*this, motor, kin, f_trac,
                                      measured_supply_v, f_long, f_lat);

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

}  // namespace frc::trajectory
