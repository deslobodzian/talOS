#pragma once

// Shared leaf electrical DC motor, winding voltage limiter, and quasi-static
// chassis load-transfer equations used by both `talOS/hardware/sim_physics.h`
// and `frc/trajectory/swerve_dynamics.{h,cc}` so simulation and online
// trajectory/MPCC planning share one single source of truth.
//
// Zero external dependencies (pure C++ standard library, no Eigen).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace talos::dynamics {

inline constexpr double kGravityMps2 = 9.80665;
inline constexpr double kNominalMotorVoltageV = 12.0;
inline constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
inline constexpr double kMaxQuasiStaticAccelMps2 = 1e6;
inline constexpr double kNormalMatrixEps = 1e-12;
inline constexpr double kNormalLiftoffTolN = 1e-9;
inline constexpr std::size_t kMaxChassisModules = 8;

// Published 12 V DC motor ratings (free speed, stall current, free current,
// stall torque) and derived winding / viscous-drag constants.
struct DcMotorSpec {
  double free_speed_rps_at_12v{100.0};
  double stall_current_a_at_12v{366.0};
  double free_current_a_at_12v{2.0};
  double stall_torque_nm_at_12v{7.09};

  // Published manufacturer specifications (CTRE / WestCoast Products datasheets
  // and ReCalc FRC motor database, 12.0 V nominal):
  //   Kraken X60 (CTRE/WCP, non-FOC): 6000 rpm free, 366 A stall, 2.0 A free,
  //     7.09 N*m stall (ReCalc / CTRE Kraken X60 datasheet).
  //   Kraken X60 FOC (CTRE/WCP, Phoenix Pro FOC): 5800 rpm free, 483 A stall,
  //     2.0 A free, 9.37 N*m stall (CTRE/WCP Kraken X60 FOC datasheet).
  //   Kraken X44 (CTRE/WCP, non-FOC): 7530 rpm free, 275 A stall, 2.0 A free,
  //     4.05 N*m stall (ReCalc / CTRE Kraken X44 datasheet).
  //   Kraken X44 FOC (CTRE/WCP, Phoenix Pro FOC): 7368 rpm free, 329 A stall,
  //     3.0 A free, 5.01 N*m stall (CTRE/WCP Kraken X44 FOC datasheet).
  //   Falcon 500 (CTRE/VEXpro, non-FOC): 6380 rpm free, 257 A stall, 1.5 A
  //     free, 4.69 N*m stall (ReCalc / CTRE Falcon 500 datasheet).
  //   Minion (CTRE/WCP, TalonFXS): 7200 rpm free, 200 A stall, 2.0 A free,
  //     3.1 N*m stall (CTRE Minion datasheet).
  //   NEO (REV): 5676 rpm free, 105 A stall, 1.8 A free, 2.6 N*m stall.
  //   NEO 550 (REV): 11000 rpm free, 100 A stall, 1.4 A free, 0.97 N*m stall.
  //   NEO Vortex (REV): 6784 rpm free, 211 A stall, 3.6 A free, 3.60 N*m stall.
  static constexpr DcMotorSpec KrakenX60() noexcept {
    return {6000.0 / 60.0, 366.0, 2.0, 7.09};
  }
  static constexpr DcMotorSpec KrakenX60Foc() noexcept {
    return {5800.0 / 60.0, 483.0, 2.0, 9.37};
  }
  static constexpr DcMotorSpec KrakenX44() noexcept {
    return {7530.0 / 60.0, 275.0, 2.0, 4.05};
  }
  static constexpr DcMotorSpec KrakenX44Foc() noexcept {
    return {7368.0 / 60.0, 329.0, 3.0, 5.01};
  }
  static constexpr DcMotorSpec Falcon500() noexcept {
    return {6380.0 / 60.0, 257.0, 1.5, 4.69};
  }
  static constexpr DcMotorSpec Minion() noexcept {
    return {7200.0 / 60.0, 200.0, 2.0, 3.1};
  }
  static constexpr DcMotorSpec Neo() noexcept {
    return {5676.0 / 60.0, 105.0, 1.8, 2.6};
  }
  static constexpr DcMotorSpec Neo550() noexcept {
    return {11000.0 / 60.0, 100.0, 1.4, 0.97};
  }
  static constexpr DcMotorSpec NeoVortex() noexcept {
    return {6784.0 / 60.0, 211.0, 3.6, 3.60};
  }

  double resistance_ohm() const noexcept {
    return kNominalMotorVoltageV / stall_current_a_at_12v;
  }
  double back_emf_v_per_rps() const noexcept {
    return (kNominalMotorVoltageV - free_current_a_at_12v * resistance_ohm()) /
           free_speed_rps_at_12v;
  }
  double back_emf_v_per_radps() const noexcept {
    return back_emf_v_per_rps() / kTwoPiRad;
  }
  double torque_constant_nm_per_a() const noexcept {
    return stall_torque_nm_at_12v / stall_current_a_at_12v;
  }
  // No-load internal viscous damping on the rotor shaft (N*m / (rad/s)),
  // chosen so 12 V unloaded steady state matches free_speed_rps_at_12v and
  // free_current_a_at_12v exactly.
  double no_load_damping_nm_per_radps() const noexcept {
    return torque_constant_nm_per_a() * free_current_a_at_12v /
           (kTwoPiRad * free_speed_rps_at_12v);
  }
};

// Effective maximum motor winding voltage capped by both configured
// `max_voltage_v` (<= 0 defaults to 12.0 V) and live bus voltage `supply_v`.
inline double VoltageCeiling(double max_voltage_v, double supply_v) noexcept {
  const double supply =
      std::isfinite(supply_v) && supply_v > 0.0 ? supply_v : 0.0;
  const double max_v = std::isfinite(max_voltage_v) && max_voltage_v > 0.0
                           ? max_voltage_v
                           : kNominalMotorVoltageV;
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

// Exact quasi-static per-wheel normal forces (Newtons) under body-frame linear
// acceleration `(ax_body_mps2, ay_body_mps2)` for a chassis of mass `mass_kg`,
// CG height `cg_height_m` above ground, and optional horizontal CG offset
// `(cg_offset_x_m, cg_offset_y_m)` in body frame over `module_count` wheels at
// body offsets `(xs[i], ys[i])`.
//
// Invariants (0 heap allocations, noexcept):
// - When `cg_height_m <= 0` and `(cg_offset_x_m, cg_offset_y_m) == (0, 0)`,
//   writes uniform static load `mass_kg * g / N`.
// - Otherwise shifts wheel positions into the CG-centered frame
//   `(xs[i] - cg_offset_x_m, ys[i] - cg_offset_y_m)` and solves exact static
//   pitch/roll moment equilibrium about the CG with active-set liftoff clipping
//   (at most `module_count` iterations): any wheel that would pull tension
//   (`N_i < 0`) is pinned to `0.0` and the remaining grounded wheels carry the
//   exact total weight (`sum(N_i) == mass_kg * g`, never creating phantom
//   traction `sum(N_i) > mg`, including on asymmetric layouts, non-zero
//   horizontal CG offsets, and during wheel liftoff).
inline void QuasiStaticNormalForces(double mass_kg, double cg_height_m,
                                    const double* xs, const double* ys,
                                    std::size_t module_count,
                                    double ax_body_mps2, double ay_body_mps2,
                                    double* out_normals,
                                    double cg_offset_x_m = 0.0,
                                    double cg_offset_y_m = 0.0) noexcept {
  if (out_normals == nullptr || module_count == 0) return;
  if (!(std::isfinite(mass_kg) && mass_kg > 0.0)) {
    for (std::size_t i = 0; i < module_count; ++i) out_normals[i] = 0.0;
    return;
  }
  const double total_weight = mass_kg * kGravityMps2;
  const double uniform_n = total_weight / static_cast<double>(module_count);
  if (!std::isfinite(cg_height_m) || !std::isfinite(cg_offset_x_m) ||
      !std::isfinite(cg_offset_y_m) || xs == nullptr || ys == nullptr ||
      !std::isfinite(ax_body_mps2) || !std::isfinite(ay_body_mps2) ||
      module_count > kMaxChassisModules) {
    for (std::size_t i = 0; i < module_count; ++i) out_normals[i] = uniform_n;
    return;
  }
  const double h_eff = cg_height_m > 0.0 ? cg_height_m : 0.0;
  if (h_eff == 0.0 && cg_offset_x_m == 0.0 && cg_offset_y_m == 0.0) {
    for (std::size_t i = 0; i < module_count; ++i) out_normals[i] = uniform_n;
    return;
  }
  std::array<double, kMaxChassisModules> rel_x{};
  std::array<double, kMaxChassisModules> rel_y{};
  for (std::size_t i = 0; i < module_count; ++i) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i])) {
      for (std::size_t j = 0; j < module_count; ++j) out_normals[j] = uniform_n;
      return;
    }
    rel_x[i] = xs[i] - cg_offset_x_m;
    rel_y[i] = ys[i] - cg_offset_y_m;
  }

  // Bound extreme non-physical accelerations before forming moments to prevent
  // overflow while preserving exact single-axle / single-corner liftoff.
  const double ax_eff =
      h_eff > 0.0 ? std::clamp(ax_body_mps2, -kMaxQuasiStaticAccelMps2,
                               kMaxQuasiStaticAccelMps2)
                  : 0.0;
  const double ay_eff =
      h_eff > 0.0 ? std::clamp(ay_body_mps2, -kMaxQuasiStaticAccelMps2,
                               kMaxQuasiStaticAccelMps2)
                  : 0.0;

  std::array<bool, kMaxChassisModules> active{};
  for (std::size_t i = 0; i < module_count; ++i) active[i] = true;

  for (std::size_t iter = 0; iter < module_count; ++iter) {
    std::size_t k = 0;
    double cx = 0.0;
    double cy = 0.0;
    for (std::size_t i = 0; i < module_count; ++i) {
      if (active[i]) {
        cx += rel_x[i];
        cy += rel_y[i];
        ++k;
      }
    }
    if (k == 0) {
      for (std::size_t i = 0; i < module_count; ++i) out_normals[i] = 0.0;
      return;
    }
    if (k == 1) {
      for (std::size_t i = 0; i < module_count; ++i) {
        out_normals[i] = active[i] ? total_weight : 0.0;
      }
      return;
    }

    const double inv_k = 1.0 / static_cast<double>(k);
    cx *= inv_k;
    cy *= inv_k;

    double s_xx = 0.0;
    double s_xy = 0.0;
    double s_yy = 0.0;
    for (std::size_t i = 0; i < module_count; ++i) {
      if (!active[i]) continue;
      const double dx = rel_x[i] - cx;
      const double dy = rel_y[i] - cy;
      s_xx += dx * dx;
      s_xy += dx * dy;
      s_yy += dy * dy;
    }

    // Target moments about grounded centroid (cx, cy) in the CG-centered frame:
    //   sum((x'_i - cx) * N_i) = -m * h * ax - cx * m * g
    //   sum((y'_i - cy) * N_i) = -m * h * ay - cy * m * g
    const double mx = -mass_kg * h_eff * ax_eff - cx * total_weight;
    const double my = -mass_kg * h_eff * ay_eff - cy * total_weight;
    const double base_n = total_weight * inv_k;
    const double det = s_xx * s_yy - s_xy * s_xy;
    const double trace = s_xx + s_yy;

    double alpha = 0.0;
    double beta = 0.0;
    if (det > kNormalMatrixEps * trace * trace && det > kNormalMatrixEps) {
      const double inv_det = 1.0 / det;
      alpha = (s_yy * mx - s_xy * my) * inv_det;
      beta = (-s_xy * mx + s_xx * my) * inv_det;
    } else if (trace > kNormalMatrixEps) {
      // Collinear grounded support (e.g. 2-wheel axle during pitch liftoff):
      // balance moment along the grounded line while conserving total weight.
      double dir_x = (s_xx >= s_yy) ? s_xx : s_xy;
      double dir_y = (s_xx >= s_yy) ? s_xy : s_yy;
      const double d_norm = std::hypot(dir_x, dir_y);
      if (d_norm > kNormalMatrixEps) {
        dir_x /= d_norm;
        dir_y /= d_norm;
        const double m_d = dir_x * mx + dir_y * my;
        const double slope = m_d / trace;
        alpha = slope * dir_x;
        beta = slope * dir_y;
      }
    }

    double min_val = 0.0;
    for (std::size_t i = 0; i < module_count; ++i) {
      if (!active[i]) {
        out_normals[i] = 0.0;
        continue;
      }
      const double n_i =
          base_n + alpha * (rel_x[i] - cx) + beta * (rel_y[i] - cy);
      out_normals[i] = n_i;
      if (n_i < min_val) min_val = n_i;
    }

    if (min_val >= -kNormalLiftoffTolN) {
      double sum = 0.0;
      for (std::size_t i = 0; i < module_count; ++i) {
        if (out_normals[i] < 0.0) out_normals[i] = 0.0;
        sum += out_normals[i];
      }
      if (sum > 0.0) {
        const double scale = total_weight / sum;
        for (std::size_t i = 0; i < module_count; ++i) out_normals[i] *= scale;
      }
      return;
    }

    // Pin the most-negative wheel(s) (symmetric ties pinned together).
    const double pin_thresh =
        min_val + kNormalLiftoffTolN * std::max(1.0, std::abs(min_val));
    std::size_t remaining = 0;
    for (std::size_t i = 0; i < module_count; ++i) {
      if (active[i] && out_normals[i] <= pin_thresh) {
        active[i] = false;
      }
      if (active[i]) ++remaining;
    }
    if (remaining == 0) {
      for (std::size_t i = 0; i < module_count; ++i) out_normals[i] = 0.0;
      return;
    }
  }
}

}  // namespace talos::dynamics
