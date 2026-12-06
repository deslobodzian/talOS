#pragma once

// Shared leaf electrical DC motor, winding voltage limiter, and quasi-static
// chassis load-transfer equations used by both `talOS/hardware/sim_physics.h`
// and `talOS/trajectory/swerve_dynamics.{h,cc}` so simulation and online
// trajectory/MPCC planning share one single source of truth.
//
// Zero external dependencies (pure C++ standard library, no Eigen).

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace talos::dynamics {

inline constexpr double kGravityMps2 = 9.80665;

// Published 12 V DC motor ratings (free speed, stall current, free current,
// stall torque) and derived winding / viscous-drag constants.
struct DcMotorSpec {
  double free_speed_rps_at_12v{100.0};
  double stall_current_a_at_12v{366.0};
  double free_current_a_at_12v{2.0};
  double stall_torque_nm_at_12v{7.09};

  // Published manufacturer specifications (CTRE / ReCalc):
  //   Kraken X60: 6000 rpm, 366 A stall, 2.0 A free, 7.09 N*m stall
  //   Kraken X44: 7530 rpm, 275 A stall, 2.0 A free, 4.05 N*m stall
  //   Falcon 500: 6380 rpm, 257 A stall, 1.5 A free, 4.69 N*m stall
  static constexpr DcMotorSpec KrakenX60() noexcept {
    return {6000.0 / 60.0, 366.0, 2.0, 7.09};
  }
  static constexpr DcMotorSpec KrakenX44() noexcept {
    return {7530.0 / 60.0, 275.0, 2.0, 4.05};
  }
  static constexpr DcMotorSpec Falcon500() noexcept {
    return {6380.0 / 60.0, 257.0, 1.5, 4.69};
  }

  double resistance_ohm() const noexcept {
    return 12.0 / stall_current_a_at_12v;
  }
  double back_emf_v_per_rps() const noexcept {
    return (12.0 - free_current_a_at_12v * resistance_ohm()) /
           free_speed_rps_at_12v;
  }
  double back_emf_v_per_radps() const noexcept {
    constexpr double kTau = 6.28318530717958647692;
    return back_emf_v_per_rps() / kTau;
  }
  double torque_constant_nm_per_a() const noexcept {
    return stall_torque_nm_at_12v / stall_current_a_at_12v;
  }
  // No-load internal viscous damping on the rotor shaft (N*m / (rad/s)),
  // chosen so 12 V unloaded steady state matches free_speed_rps_at_12v and
  // free_current_a_at_12v exactly.
  double no_load_damping_nm_per_radps() const noexcept {
    constexpr double kTau = 6.28318530717958647692;
    return torque_constant_nm_per_a() * free_current_a_at_12v /
           (kTau * free_speed_rps_at_12v);
  }
};

// Effective maximum motor winding voltage capped by both configured
// `max_voltage_v` (<= 0 defaults to 12.0 V) and live bus voltage `supply_v`.
inline double VoltageCeiling(double max_voltage_v, double supply_v) noexcept {
  const double supply =
      std::isfinite(supply_v) && supply_v > 0.0 ? supply_v : 0.0;
  const double max_v = std::isfinite(max_voltage_v) && max_voltage_v > 0.0
                           ? max_voltage_v
                           : 12.0;
  return std::min(max_v, supply);
}

// Effective rotor-frame winding voltage after enforcing voltage ceiling,
// stator current band (|V - V_bemf| / R <= stator_limit_a), and battery draw
// power cap (V * (V - V_bemf) / R <= supply_limit_a * supply_v). Regenerative
// braking (V * (V - V_bemf) <= 0) is not restricted by supply_limit_a.
inline double LimitWindingVoltage(const DcMotorSpec& motor,
                                  double rotor_volts_cmd, double supply_v,
                                  double rotor_velocity_rps,
                                  double max_voltage_v, double stator_limit_a,
                                  double supply_limit_a,
                                  bool* supply_limited = nullptr) noexcept {
  if (!std::isfinite(rotor_volts_cmd) || !std::isfinite(rotor_velocity_rps)) {
    return 0.0;
  }
  const double supply =
      std::isfinite(supply_v) && supply_v > 0.0 ? supply_v : 0.0;
  const double ceiling = VoltageCeiling(max_voltage_v, supply);
  double rotor_volts = std::clamp(rotor_volts_cmd, -ceiling, ceiling);
  const double back_emf_v = motor.back_emf_v_per_rps() * rotor_velocity_rps;
  const double resistance_ohm = motor.resistance_ohm();
  if (std::isfinite(stator_limit_a) && stator_limit_a > 0.0) {
    const double max_drop_v = stator_limit_a * resistance_ohm;
    rotor_volts = std::clamp(rotor_volts, back_emf_v - max_drop_v,
                             back_emf_v + max_drop_v);
    rotor_volts = std::clamp(rotor_volts, -ceiling, ceiling);
  }
  if (std::isfinite(supply_limit_a) && supply_limit_a > 0.0 && supply > 0.0) {
    const double max_power_drop = supply_limit_a * supply * resistance_ohm;
    const double draw_drop = rotor_volts * (rotor_volts - back_emf_v);
    if (draw_drop > max_power_drop) {
      const double root =
          std::sqrt(back_emf_v * back_emf_v + 4.0 * max_power_drop);
      rotor_volts = rotor_volts > back_emf_v ? 0.5 * (back_emf_v + root)
                                             : 0.5 * (back_emf_v - root);
      rotor_volts = std::clamp(rotor_volts, -ceiling, ceiling);
      if (supply_limited != nullptr) *supply_limited = true;
    }
  }
  return rotor_volts;
}

// Quasi-static per-wheel normal force (Newtons) under body-frame linear
// acceleration (ax_body_mps2, ay_body_mps2) for a chassis of mass `mass_kg`
// and center-of-gravity height `cg_height_m` above ground, at wheel offset
// `(x_m, y_m)` with layout second moments `sum_x2 = sum(x_j^2)` and
// `sum_y2 = sum(y_j^2)`. Forward acceleration (+x) unloads front wheels
// (x_m > 0) and loads rear wheels (x_m < 0); cg_height_m <= 0 reduces to
// uniform static load mass_kg * g / module_count.
inline double QuasiStaticNormalForce(double mass_kg, double cg_height_m,
                                     double x_m, double y_m, double sum_x2,
                                     double sum_y2, std::size_t module_count,
                                     double ax_body_mps2,
                                     double ay_body_mps2) noexcept {
  if (!(std::isfinite(mass_kg) && mass_kg > 0.0) || module_count == 0) {
    return 0.0;
  }
  double normal_n =
      (mass_kg * kGravityMps2) / static_cast<double>(module_count);
  if (std::isfinite(cg_height_m) && cg_height_m > 0.0) {
    if (std::isfinite(sum_x2) && sum_x2 > 1e-9 && std::isfinite(x_m) &&
        std::isfinite(ax_body_mps2)) {
      normal_n -= (mass_kg * cg_height_m * x_m / sum_x2) * ax_body_mps2;
    }
    if (std::isfinite(sum_y2) && sum_y2 > 1e-9 && std::isfinite(y_m) &&
        std::isfinite(ay_body_mps2)) {
      normal_n -= (mass_kg * cg_height_m * y_m / sum_y2) * ay_body_mps2;
    }
  }
  return std::max(0.0, normal_n);
}

}  // namespace talos::dynamics
