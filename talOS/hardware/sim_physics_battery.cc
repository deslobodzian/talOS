#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "sim_models.h"
#include "sim_physics.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace talos::hardware::sim {
namespace {

constexpr std::size_t kGainSlotCount = 3;
// Warm-started bracketed secant / Illinois-regula-falsi solver constants for
// battery bus voltage V + R_int * max(0, I_base + I_motor(V)) - V_oc = 0.
// Periodic bisection fallback guarantees deterministic convergence even on
// discontinuous load curves or when equivalent load resistance < R_int.
constexpr int kBatterySolveMaxIterations = 64;
constexpr int kBatteryBisectStride = 6;
constexpr double kBatteryBracketEpsScale = 2.0;
constexpr double kBatteryResidualEpsScale = 1.0;
constexpr double kBatteryInteriorMarginFrac = 0.25;
constexpr double kBatteryMinScaleV = 1.0;
constexpr double kIllinoisDampingFactor = 0.5;

template <typename EvalMotorCurrent>
double SolveBatteryVoltageV(double v_oc_v, double r_int_ohm, double base_a,
                            double warm_guess_v,
                            EvalMotorCurrent&& eval_motor_a) {
  if (!std::isfinite(v_oc_v) || !std::isfinite(r_int_ohm) ||
      !std::isfinite(base_a) || !(v_oc_v > 0.0) || !(r_int_ohm > 0.0) ||
      !(r_int_ohm * base_a < v_oc_v)) {
    return 0.0;
  }
  const double eps = std::numeric_limits<double>::epsilon();
  const double scale_v = std::max(kBatteryMinScaleV, v_oc_v);
  const double bracket_tol_v = kBatteryBracketEpsScale * eps * scale_v;
  const double residual_tol_v = kBatteryResidualEpsScale * eps * scale_v;
  const double interior_margin_v = kBatteryInteriorMarginFrac * bracket_tol_v;

  const auto eval_residual = [&](double v_v) {
    const double motor_a = eval_motor_a(v_v);
    const double i_total_a = std::max(0.0, base_a + motor_a);
    return v_v + r_int_ohm * i_total_a - v_oc_v;
  };

  // At V = 0, both SupplyCurrentAt and PlantSupplyCurrent return 0 A, so
  // f(0) = R_int * max(0, I_base) - V_oc < 0 without an evaluation.
  double lo_v = 0.0;
  double f_lo_v = r_int_ohm * std::max(0.0, base_a) - v_oc_v;
  double hi_v = v_oc_v;
  double f_hi_v = 0.0;
  bool have_hi = false;

  double x_prev_v = lo_v;
  double f_prev_v = f_lo_v;
  double x_curr_v = lo_v;
  double f_curr_v = f_lo_v;
  bool have_pair = false;

  const auto record_probe = [&](double x_v, double f_v, bool push_pair) {
    if (f_v < 0.0) {
      lo_v = x_v;
      f_lo_v = f_v;
    } else {
      hi_v = x_v;
      f_hi_v = f_v;
      have_hi = true;
    }
    if (push_pair) {
      x_prev_v = x_curr_v;
      f_prev_v = f_curr_v;
      have_pair = true;
    }
    x_curr_v = x_v;
    f_curr_v = f_v;
  };

  // Warm start from the previous tick's solved bus voltage when strictly
  // inside (0, V_oc), then take one fixed-point probe v1 = v0 - f(v0) (exact
  // when f'(V) == 1, and otherwise forms a tight local secant pair).
  if (std::isfinite(warm_guess_v) && warm_guess_v > 0.0 &&
      warm_guess_v < v_oc_v) {
    const double f0_v = eval_residual(warm_guess_v);
    if (std::isfinite(f0_v)) {
      if (std::abs(f0_v) <= residual_tol_v) return warm_guess_v;
      record_probe(warm_guess_v, f0_v, /*push_pair=*/false);
      const double fp_cand_v = warm_guess_v - f0_v;
      const double upper_v = have_hi ? hi_v : v_oc_v;
      if (std::isfinite(fp_cand_v) && fp_cand_v > lo_v && fp_cand_v < upper_v) {
        const double f1_v = eval_residual(fp_cand_v);
        if (std::isfinite(f1_v)) {
          if (std::abs(f1_v) <= residual_tol_v) return fp_cand_v;
          record_probe(fp_cand_v, f1_v, /*push_pair=*/true);
        }
      }
    }
  }

  if (!have_hi) {
    const double motor_a_at_voc = eval_motor_a(v_oc_v);
    if (!std::isfinite(motor_a_at_voc) || base_a + motor_a_at_voc <= 0.0) {
      return v_oc_v;
    }
    hi_v = v_oc_v;
    f_hi_v = r_int_ohm * (base_a + motor_a_at_voc);
    if (!have_pair) {
      x_prev_v = lo_v;
      f_prev_v = f_lo_v;
      x_curr_v = hi_v;
      f_curr_v = f_hi_v;
      have_pair = true;
    }
  }

  double w_lo_v = f_lo_v;
  double w_hi_v = f_hi_v;
  int last_side = 0;  // -1 when lo moved, +1 when hi moved
  for (int iter = 0; iter < kBatterySolveMaxIterations; ++iter) {
    if (hi_v - lo_v <= bracket_tol_v) break;

    double cand_v = 0.5 * (lo_v + hi_v);
    bool picked = false;
    const bool force_bisect =
        iter > 0 && ((iter + 1) % kBatteryBisectStride == 0);
    if (!force_bisect && have_pair) {
      const double df_v = f_curr_v - f_prev_v;
      if (std::isfinite(df_v) && std::abs(df_v) > 0.0) {
        const double secant_v =
            x_curr_v - f_curr_v * (x_curr_v - x_prev_v) / df_v;
        if (std::isfinite(secant_v) && secant_v > lo_v + interior_margin_v &&
            secant_v < hi_v - interior_margin_v) {
          cand_v = secant_v;
          picked = true;
        }
      }
    }
    if (!force_bisect && !picked) {
      const double denom_v = w_hi_v - w_lo_v;
      if (std::isfinite(denom_v) && std::abs(denom_v) > 0.0) {
        const double regula_v = (lo_v * w_hi_v - hi_v * w_lo_v) / denom_v;
        if (std::isfinite(regula_v) && regula_v > lo_v + interior_margin_v &&
            regula_v < hi_v - interior_margin_v) {
          cand_v = regula_v;
        }
      }
    }

    const double f_cand_v = eval_residual(cand_v);
    if (!std::isfinite(f_cand_v)) {
      hi_v = cand_v;
      have_pair = false;
      continue;
    }
    if (std::abs(f_cand_v) <= residual_tol_v) return cand_v;

    x_prev_v = x_curr_v;
    f_prev_v = f_curr_v;
    x_curr_v = cand_v;
    f_curr_v = f_cand_v;
    have_pair = true;

    if (f_cand_v < 0.0) {
      lo_v = cand_v;
      f_lo_v = f_cand_v;
      w_lo_v = f_cand_v;
      if (last_side == -1) w_hi_v *= kIllinoisDampingFactor;
      last_side = -1;
    } else {
      hi_v = cand_v;
      f_hi_v = f_cand_v;
      w_hi_v = f_cand_v;
      if (last_side == 1) w_lo_v *= kIllinoisDampingFactor;
      last_side = 1;
    }
  }
  return 0.5 * (lo_v + hi_v);
}

}  // namespace

void PhysicsSimBackend::ApplyRestingBattery() {
  const double v_oc = battery_model_.nominal_voltage_v;
  const double r_int = battery_model_.internal_resistance_ohm;
  const double base_a = battery_model_.base_current_a;
  supply_v_ =
      std::clamp(v_oc - r_int * base_a, 0.0, BatteryModel::kMaxSupplyVoltageV);
  UpdateBrownout();
}

// The one brownout rule, whatever set the supply: the battery model's sag,
// a SetSupplyVoltage override, or SetPowerHealth. When
// brownout_disables_outputs is true, latches brownout below brownout_voltage_v
// until supply recovers to >= brownout_recovery_voltage_v (REQ-DEV-55).
void PhysicsSimBackend::UpdateBrownout() {
  if (!battery_model_.brownout_disables_outputs) {
    brownout_latched_ = false;
    brownout_neutral_tick_ = false;
    brownout_ = SimBrownout(explicit_brownout_, supply_v_,
                            battery_model_.brownout_voltage_v);
    return;
  }
  if (explicit_brownout_ || supply_v_ < battery_model_.brownout_voltage_v) {
    brownout_latched_ = true;
  } else if (brownout_latched_ &&
             supply_v_ >= battery_model_.brownout_recovery_voltage_v) {
    brownout_latched_ = false;
  }
  brownout_ = brownout_latched_;
}

bool PhysicsSimBackend::OutputsNeutralizedByBrownout() const {
  return battery_model_.brownout_disables_outputs &&
         (brownout_latched_ || brownout_neutral_tick_);
}

double PhysicsSimBackend::PeakTorqueCurrent(const MotorConfig& m) {
  if (!std::isfinite(m.max_torque_current_a) || m.max_torque_current_a <= 0.0) {
    return 0.0;
  }
  if (std::isfinite(m.stator_limit_a) && m.stator_limit_a > 0.0) {
    return std::min(m.max_torque_current_a, m.stator_limit_a);
  }
  return m.max_torque_current_a;
}

double PhysicsSimBackend::LimitWindingVoltageAt(std::size_t i,
                                                const MotorConfig& m,
                                                double volts, double supply_v,
                                                double rotor_velocity_rps,
                                                bool* supply_limited) const {
  if (!std::isfinite(volts) || !std::isfinite(rotor_velocity_rps)) return 0.0;
  const MotorModel motor = MotorModelFor(m.motor_type.value);
  const double dir = Direction(i);
  const double rotor_volts = dynamics::LimitWindingVoltage(
      motor.dc_spec(), dir * volts, supply_v, rotor_velocity_rps, m.max_voltage,
      m.stator_limit_a, m.supply_limit_a, supply_limited);
  return dir * rotor_volts;
}

double PhysicsSimBackend::LimitWindingVoltage(std::size_t i,
                                              const MotorConfig& m,
                                              double volts) const {
  return LimitWindingVoltageAt(i, m, volts, supply_v_,
                               axes_[i].rotor_velocity_rps);
}

double PhysicsSimBackend::SignedStatorCurrentAt(
    std::size_t i, const MotorConfig& m, double applied_v, bool powered,
    double rotor_velocity_rps) const {
  if (!powered) return 0.0;
  const MotorModel motor = MotorModelFor(m.motor_type.value);
  const double back_emf_v = motor.back_emf_v_per_rps() * rotor_velocity_rps;
  const double rotor_volts = Direction(i) * applied_v;
  return (rotor_volts - back_emf_v) / motor.resistance_ohm();
}

double PhysicsSimBackend::SignedStatorCurrent(std::size_t i,
                                              const MotorConfig& m) const {
  return SignedStatorCurrentAt(i, m, applied_volts_[i], powered_[i],
                               axes_[i].rotor_velocity_rps);
}

// Stator current magnitude from the actual applied_volts_ and back-EMF:
// |rotor_volts - back_emf| / R. A powered bound motor reports what its drive
// carried (PlantCurrentAt).
double PhysicsSimBackend::StatorCurrent(std::size_t i,
                                        const MotorConfig& m) const {
  if (owned_[i] && powered_[i]) return std::abs(plant_amperes_[i]);
  return std::abs(SignedStatorCurrent(i, m));
}

double PhysicsSimBackend::SupplyCurrentAt(std::size_t i, const MotorConfig& m,
                                          double applied_v, bool powered,
                                          double supply_v,
                                          double rotor_velocity_rps) const {
  if (!powered || supply_v <= 0.0) return 0.0;
  const double rotor_volts = Direction(i) * applied_v;
  const double current_a =
      rotor_volts *
      SignedStatorCurrentAt(i, m, applied_v, powered, rotor_velocity_rps) /
      supply_v;
  return m.supply_limit_a > 0.0 ? std::min(m.supply_limit_a, current_a)
                                : current_a;
}

double PhysicsSimBackend::SupplyCurrent(std::size_t i,
                                        const MotorConfig& m) const {
  if (owned_[i] && powered_[i]) {
    return PlantSupplyCurrent(
        m, {plant_amperes_[i], Direction(i) * applied_volts_[i]}, supply_v_);
  }
  return SupplyCurrentAt(i, m, applied_volts_[i], powered_[i], supply_v_,
                         axes_[i].rotor_velocity_rps);
}

double PhysicsSimBackend::TorqueCurrentVoltsAt(
    std::size_t i, const MotorConfig& m, double amperes, double supply_v,
    double rotor_velocity_rps) const {
  if (!std::isfinite(amperes) || !std::isfinite(rotor_velocity_rps)) {
    return 0.0;
  }
  const MotorModel motor = MotorModelFor(m.motor_type.value);
  const double peak_a = PeakTorqueCurrent(m);
  const double current_a = std::clamp(amperes, -peak_a, peak_a);
  const double back_emf_v = motor.back_emf_v_per_rps() * rotor_velocity_rps;
  const double ceiling = dynamics::VoltageCeiling(m.max_voltage, supply_v);
  return std::clamp(
      current_a * motor.resistance_ohm() + Direction(i) * back_emf_v, -ceiling,
      ceiling);
}

double PhysicsSimBackend::TorqueCurrentVolts(std::size_t i,
                                             const MotorConfig& m,
                                             double amperes) const {
  return TorqueCurrentVoltsAt(i, m, amperes, supply_v_,
                              axes_[i].rotor_velocity_rps);
}

// Resolves master and follower command voltages and current-limited winding
// voltages at an explicit candidate bus voltage, without mutating backend
// state. Returns the signed sum of motor supply currents (amperes).
double PhysicsSimBackend::ResolveCommandsAtSupply(
    double supply_v, const std::array<double, kMaxMotors>& profile_accel,
    const std::array<bool, kMaxMotors>& profiled,
    std::array<bool, kMaxMotors>& powered_out,
    std::array<double, kMaxMotors>& raw_volts_out,
    std::array<double, kMaxMotors>& applied_volts_out) const {
  powered_out.fill(false);
  raw_volts_out.fill(0.0);
  applied_volts_out.fill(0.0);
  std::array<bool, kMaxMotors> resolved{};
  const double supply = std::max(0.0, supply_v);
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    if (m.master_id != 0) continue;
    resolved[i] = true;
    double volts = 0.0;
    const double mech_pos = FramePosition(i);
    const double mech_vel = MechVelocity(i);
    const auto& req = commands_[i];
    bool want_power = false;
    if (IsTorqueCurrentMode(req.mode)) {
      if (std::isfinite(torque_demand_a_[i]) && std::isfinite(req.demand) &&
          std::isfinite(req.feedforward_v)) {
        // Powered at any finite demand: 0 A is zero torque, not neutral.
        volts = TorqueCurrentVoltsAt(i, m, torque_demand_a_[i], supply,
                                     axes_[i].rotor_velocity_rps);
        want_power = FeedbackValid(i);
      }
    } else if (profiled[i]) {
      const auto& profile = profiles_[i];
      const auto& gains = m.slots[req.slot < kGainSlotCount ? req.slot : 0];
      const double velocity = profile.profile_vel_rps;
      const double sign = velocity > 0.0 ? 1.0 : velocity < 0.0 ? -1.0 : 0.0;
      const double ceiling = dynamics::VoltageCeiling(m.max_voltage, supply);
      const double pos_error =
          m.continuous_wrap
              ? std::remainder(profile.profile_pos_rot - mech_pos, 1.0)
              : (profile.profile_pos_rot - mech_pos);
      const double raw_v = req.feedforward_v + gains.p * pos_error +
                           gains.v * velocity + gains.a * profile_accel[i] +
                           gains.s * sign + gains.d * (velocity - mech_vel) +
                           GravityVoltage(gains, mech_pos);
      if (!std::isnan(raw_v)) {
        volts = std::clamp(raw_v, -ceiling, ceiling);
        want_power = FeedbackValid(i);
      }
    } else {
      want_power = FeedbackValid(i) &&
                   DriveVoltage(req, m, mech_pos, mech_vel, supply, volts);
    }
    want_power = want_power && !LimitSwitchBlocks(i, volts) &&
                 !SoftLimitBlocks(i, volts) &&
                 !ReadingSoftLimitBlocks(i, volts);
    powered_out[i] = want_power;
    raw_volts_out[i] = want_power ? volts : 0.0;
    applied_volts_out[i] =
        want_power ? LimitWindingVoltageAt(i, m, volts, supply,
                                           axes_[i].rotor_velocity_rps)
                   : 0.0;
  }
  // Resolve follower chains before integrating any axis: configuration order
  // cannot introduce a one-step delay. Missing masters/cycles stay neutral.
  for (std::size_t pass = 0; pass < config_.motors.size(); ++pass) {
    bool progress = false;
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (resolved[i]) continue;
      const auto& m = config_.motors[i];
      const int master = MotorIndex(m.master_id);
      if (master < 0 || !resolved[master]) continue;
      resolved[i] = true;
      progress = true;
      powered_out[i] = commands_[i].mode != Mode::kNeutral &&
                       FeedbackValid(i) && powered_out[master] &&
                       !ReadingSoftLimitBlocks(i, raw_volts_out[master]);
      const double follower_raw =
          applied_volts_out[master] * (m.oppose_master ? -1.0 : 1.0);
      raw_volts_out[i] = powered_out[i] ? follower_raw : 0.0;
      applied_volts_out[i] =
          powered_out[i] ? LimitWindingVoltageAt(i, m, follower_raw, supply,
                                                 axes_[i].rotor_velocity_rps)
                         : 0.0;
    }
    if (!progress) break;
  }
  double total_supply_a = 0.0;
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (owned_[i] && powered_out[i]) {
      // What the plant's drive carries at the tick-start speed.
      total_supply_a += PlantSupplyCurrent(
          config_.motors[i],
          PlantCurrentAt(i, DriveFor(i, raw_volts_out, powered_out, supply),
                         axes_[i].rotor_velocity_rps, supply),
          supply);
      continue;
    }
    total_supply_a +=
        SupplyCurrentAt(i, config_.motors[i], applied_volts_out[i],
                        powered_out[i], supply, axes_[i].rotor_velocity_rps);
  }
  return total_supply_a;
}

void PhysicsSimBackend::SolveSupplyAndResolveCommands(
    const std::array<double, kMaxMotors>& profile_accel,
    const std::array<bool, kMaxMotors>& profiled,
    std::array<double, kMaxMotors>& raw_volts_out) {
  // Solve battery sag & auto-brownout when no explicit supply override is
  // active.
  const bool brownout_gate_before =
      battery_model_.brownout_disables_outputs && brownout_latched_;
  brownout_neutral_tick_ = false;
  raw_volts_out.fill(0.0);
  std::array<bool, kMaxMotors> cached_powered{};
  std::array<double, kMaxMotors> cached_raw{};
  std::array<double, kMaxMotors> cached_applied{};
  bool has_cached_resolve = false;
  double cached_resolve_v = 0.0;
  if (!supply_voltage_override_) {
    const double v_oc = battery_model_.nominal_voltage_v;
    const double r_int = battery_model_.internal_resistance_ohm;
    const double base_a = battery_model_.base_current_a;
    if (brownout_gate_before) {
      // Outputs are disabled while latched browned-out, so only base load
      // draws from the battery.
      supply_v_ = std::clamp(v_oc - r_int * base_a, 0.0,
                             BatteryModel::kMaxSupplyVoltageV);
    } else if (r_int > 0.0) {
      const double v_solved = SolveBatteryVoltageV(
          v_oc, r_int, base_a, supply_v_, [&](double candidate_v) {
            has_cached_resolve = true;
            cached_resolve_v = candidate_v;
            return ResolveCommandsAtSupply(candidate_v, profile_accel, profiled,
                                           cached_powered, cached_raw,
                                           cached_applied);
          });
      supply_v_ = std::clamp(v_solved, 0.0, BatteryModel::kMaxSupplyVoltageV);
    } else {
      supply_v_ = v_oc;
    }
    UpdateBrownout();
  }
  if (battery_model_.brownout_disables_outputs &&
      (brownout_gate_before || brownout_latched_)) {
    brownout_neutral_tick_ = true;
    powered_.fill(false);
    raw_volts_out.fill(0.0);
    applied_volts_.fill(0.0);
    profiles_.fill(Profile{});
  } else if (has_cached_resolve && cached_resolve_v == supply_v_) {
    powered_ = cached_powered;
    raw_volts_out = cached_raw;
    applied_volts_ = cached_applied;
  } else {
    ResolveCommandsAtSupply(supply_v_, profile_accel, profiled, powered_,
                            raw_volts_out, applied_volts_);
  }
}

}  // namespace talos::hardware::sim
