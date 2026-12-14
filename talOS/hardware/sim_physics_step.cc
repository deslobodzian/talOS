#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

#include "sim_models.h"
#include "sim_physics.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace talos::hardware::sim {
namespace {

constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
constexpr double kNominalVoltageV = 12.0;
constexpr double kDefaultAxisTimeConstantS = 0.02;
constexpr double kMinInertiaScale = 0.1;
constexpr double kZeroSpeedEpsRps = 1e-9;
constexpr double kBrakeMaxTimeConstantS = 0.02;
constexpr double kFlywheelCoastMinTimeConstantS = 1.5;
constexpr double kRollerCoastMinTimeConstantS = 0.6;
constexpr double kMinTimeConstantS = 1e-4;
constexpr double kStandstillSnapRps = 0.01;
constexpr double kNonZeroDemandEpsRps = 1e-9;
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

MotorModel MotorModelFor(MotorType type) {
  dynamics::DcMotorSpec spec = dynamics::DcMotorSpec::KrakenX60();
  switch (type) {
    case MotorType::kKrakenX60:
      spec = dynamics::DcMotorSpec::KrakenX60();
      break;
    case MotorType::kKrakenX44:
      spec = dynamics::DcMotorSpec::KrakenX44();
      break;
    case MotorType::kFalcon500:
      spec = dynamics::DcMotorSpec::Falcon500();
      break;
    case MotorType::kMinion:
      spec = dynamics::DcMotorSpec::Minion();
      break;
    case MotorType::kNeo:
      spec = dynamics::DcMotorSpec::Neo();
      break;
    case MotorType::kNeo550:
      spec = dynamics::DcMotorSpec::Neo550();
      break;
    case MotorType::kVortex:
      spec = dynamics::DcMotorSpec::NeoVortex();
      break;
  }
  MotorModel model;
  model.free_speed_rps_at_12v = spec.free_speed_rps_at_12v;
  model.stall_current_a_at_12v = spec.stall_current_a_at_12v;
  model.free_current_a_at_12v = spec.free_current_a_at_12v;
  model.stall_torque_nm_at_12v = spec.stall_torque_nm_at_12v;
  return model;
}

AxisState StepAxis(const MotorModel& motor, const MechanismModel& mech,
                   const AxisState& state, double volts, bool powered,
                   double supply_v, double dt_s) {
  AxisState out = state;
  if (!std::isfinite(dt_s) || dt_s <= 0.0) return out;
  const double supply =
      std::isfinite(supply_v) && supply_v > 0.0 ? supply_v : 0.0;
  const double effective_volts =
      std::isfinite(volts) ? std::clamp(volts, -supply, supply) : 0.0;
  const double inertia_scale =
      std::isfinite(mech.inertia_kg_m2) && mech.inertia_kg_m2 > 0.0 &&
              std::isfinite(motor.nominal_inertia_kg_m2) &&
              motor.nominal_inertia_kg_m2 > 0.0
          ? mech.inertia_kg_m2 / motor.nominal_inertia_kg_m2
          : 1.0;
  const double base_tau =
      std::isfinite(motor.time_constant_s) && motor.time_constant_s > 0.0
          ? motor.time_constant_s
          : kDefaultAxisTimeConstantS;
  double tau = base_tau * std::max(kMinInertiaScale, inertia_scale);
  double target = 0.0;
  if (powered) {
    const double bemf_slope =
        std::isfinite(motor.free_speed_rps_at_12v) &&
                motor.free_speed_rps_at_12v > 0.0
            ? kNominalVoltageV / motor.free_speed_rps_at_12v
            : 0.0;
    const double viscous = std::isfinite(motor.viscous_friction_vs_per_rps) &&
                                   motor.viscous_friction_vs_per_rps > 0.0
                               ? motor.viscous_friction_vs_per_rps
                               : 0.0;
    const double damping_v_per_rps = bemf_slope + viscous;
    target =
        damping_v_per_rps > 0.0 ? effective_volts / damping_v_per_rps : 0.0;
    const double static_v =
        std::isfinite(motor.static_friction_v) && motor.static_friction_v > 0.0
            ? motor.static_friction_v
            : 0.0;
    if (std::abs(out.rotor_velocity_rps) < kZeroSpeedEpsRps &&
        std::abs(effective_volts) < static_v) {
      target = 0.0;
    }
  } else {
    // Unpowered decay: brake shorts the motor (fast stop), coast lets the
    // load roll. Flywheels carry more energy, so they coast longer.
    tau = mech.brake ? std::min(tau, kBrakeMaxTimeConstantS)
                     : std::max(tau, mech.load == LoadKind::kFlywheel
                                         ? kFlywheelCoastMinTimeConstantS
                                         : kRollerCoastMinTimeConstantS);
  }
  const double alpha = std::min(1.0, dt_s / std::max(tau, kMinTimeConstantS));
  out.rotor_velocity_rps += (target - out.rotor_velocity_rps) * alpha;
  if (!powered && std::abs(out.rotor_velocity_rps) < kStandstillSnapRps) {
    // Standstill snap: friction holds a nearly-stopped unpowered rotor rather
    // than creeping forever. Powered holds never snap; the loop drives them.
    out.rotor_velocity_rps = 0.0;
  }
  out.rotor_position_rot += out.rotor_velocity_rps * dt_s;
  return out;
}

bool DriveVoltage(const MotorRequest& req, const MotorConfig& cfg,
                  double mech_pos, double mech_vel, double supply_v,
                  double& volts_out) {
  if (req.mode == Mode::kNeutral || IsTorqueCurrentMode(req.mode)) {
    return false;
  }
  if (!std::isfinite(req.demand) || !std::isfinite(req.feedforward_v) ||
      !std::isfinite(mech_pos) || !std::isfinite(mech_vel) ||
      !std::isfinite(supply_v)) {
    return false;
  }
  const double supply = std::max(0.0, supply_v);
  const double max_v = std::isfinite(cfg.max_voltage) && cfg.max_voltage > 0.0
                           ? cfg.max_voltage
                           : kNominalVoltageV;
  const double ceiling = std::min(max_v, supply);
  const auto finish = [&](double raw) {
    if (std::isnan(raw)) return false;
    volts_out = std::clamp(raw, -ceiling, ceiling);
    return true;
  };
  switch (req.mode) {
    case Mode::kNeutral:
    case Mode::kTorqueCurrent:
    case Mode::kVelocityTorqueCurrent:
    case Mode::kPositionTorqueCurrent:
    case Mode::kMotionMagicTorqueCurrent:
    case Mode::kMotionMagicExpoTorqueCurrent:
      return false;
    case Mode::kDutyCycle:
      return finish(req.demand * supply);
    case Mode::kVoltage:
      return finish(req.demand);
    case Mode::kVelocity: {
      const auto& gains = cfg.slots[req.slot < kGainSlotCount ? req.slot : 0];
      const double error = req.demand - mech_vel;
      return finish(
          req.feedforward_v + gains.p * error +
          gains.s * (req.demand >= 0.0 ? 1.0 : -1.0) *
              (std::abs(req.demand) > kNonZeroDemandEpsRps ? 1.0 : 0.0) +
          gains.v * req.demand + GravityVoltage(gains, mech_pos));
    }
    case Mode::kPosition:
    case Mode::kMotionMagic:
    case Mode::kMotionMagicExpo: {
      // Without positive profile limits, MotionMagic/Expo falls back
      // to position control. Profiled requests are handled by the backend.
      const auto& gains = cfg.slots[req.slot < kGainSlotCount ? req.slot : 0];
      const double error = cfg.continuous_wrap
                               ? std::remainder(req.demand - mech_pos, 1.0)
                               : (req.demand - mech_pos);
      return finish(req.feedforward_v + gains.p * error - gains.d * mech_vel +
                    GravityVoltage(gains, mech_pos));
    }
  }
  return false;
}

// Exact acceleration/cruise/deceleration segments, with a stationary goal.
// Replanning from the current setpoint handles demand changes, goal
// shortening inside the stopping distance, and initial speeds above cruise
// without teleporting or exceeding acceleration_rps2.
double PhysicsSimBackend::AdvanceProfile(Profile& p, const MotorConfig& cfg,
                                         double goal, double dt) {
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(goal)) return 0.0;
  const double accel = cfg.acceleration_rps2;
  const double cruise = cfg.cruise_velocity_rps;
  if (!std::isfinite(accel) || accel <= 0.0 || !std::isfinite(cruise) ||
      cruise <= 0.0) {
    return 0.0;
  }
  const double previous_vel = p.profile_vel_rps;
  const double stop_pos = p.profile_pos_rot + p.profile_vel_rps *
                                                  std::abs(p.profile_vel_rps) /
                                                  (2.0 * accel);
  const double stop_error = goal - stop_pos;
  const double direction =
      (stop_error > 0.0 || (stop_error == 0.0 && p.profile_vel_rps < 0.0))
          ? 1.0
          : -1.0;
  double pos = p.profile_pos_rot * direction;
  double vel = p.profile_vel_rps * direction;
  const double target = goal * direction;
  double rem_dt = dt;

  // Moving away from target (including overshoot braking): brake at +accel
  // until velocity reaches 0.
  if (vel < 0.0) {
    const double t_stop = -vel / accel;
    if (rem_dt < t_stop) {
      pos += vel * rem_dt + 0.5 * accel * rem_dt * rem_dt;
      vel = std::min(0.0, vel + accel * rem_dt);
      p.profile_pos_rot = pos * direction;
      p.profile_vel_rps = vel * direction;
      return (p.profile_vel_rps - previous_vel) / dt;
    }
    pos += vel * t_stop + 0.5 * accel * t_stop * t_stop;
    vel = 0.0;
    rem_dt -= t_stop;
  }

  // Moving toward target faster than cruise: decelerate at -accel down to
  // cruise. By choice of direction, target - pos >= vel^2 / (2 * accel), so
  // decelerating to cruise never overshoots target.
  if (vel > cruise) {
    const double t_slow = (vel - cruise) / accel;
    if (rem_dt < t_slow) {
      pos += vel * rem_dt - 0.5 * accel * rem_dt * rem_dt;
      vel = std::max(cruise, vel - accel * rem_dt);
      p.profile_pos_rot = pos * direction;
      p.profile_vel_rps = vel * direction;
      return (p.profile_vel_rps - previous_vel) / dt;
    }
    pos += 0.5 * (vel + cruise) * t_slow;
    vel = cruise;
    rem_dt -= t_slow;
  }

  // Standard trapezoid with 0 <= vel <= cruise and
  // rem_dist >= vel^2 / (2 * accel).
  const double rem_dist = std::max(0.0, target - pos);
  const double v_peak_tri =
      std::sqrt(std::max(0.0, rem_dist * accel + 0.5 * vel * vel));
  const double v_peak = std::clamp(v_peak_tri, vel, cruise);
  const double t_accel = (v_peak - vel) / accel;
  const double d_accel = 0.5 * (vel + v_peak) * t_accel;
  const double t_decel = v_peak / accel;
  const double d_decel = 0.5 * v_peak * t_decel;
  const double d_cruise = std::max(0.0, rem_dist - d_accel - d_decel);
  const double t_cruise = d_cruise > 0.0 ? d_cruise / cruise : 0.0;
  const double end_cruise = t_accel + t_cruise;
  const double end_decel = end_cruise + t_decel;

  double next_pos = target;
  double next_vel = 0.0;
  if (rem_dt < t_accel) {
    next_vel = vel + rem_dt * accel;
    next_pos = pos + (vel + 0.5 * rem_dt * accel) * rem_dt;
  } else if (rem_dt < end_cruise) {
    next_vel = cruise;
    next_pos = pos + d_accel + cruise * (rem_dt - t_accel);
  } else if (rem_dt < end_decel) {
    const double remaining = end_decel - rem_dt;
    next_vel = remaining * accel;
    next_pos = target - 0.5 * remaining * next_vel;
  }
  p.profile_pos_rot = next_pos * direction;
  p.profile_vel_rps = next_vel * direction;
  return (p.profile_vel_rps - previous_vel) / dt;
}

// Motion Magic Expo profile: exponential voltage-headroom acceleration governed
// by motion_magic_expo_kv (V/rps) and motion_magic_expo_ka (V/rps^2), with
// optional cruise_velocity_rps ceiling and exact overshoot-free deceleration.
double PhysicsSimBackend::AdvanceExpoProfile(Profile& p, const MotorConfig& cfg,
                                             double goal, double dt) {
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(goal)) return 0.0;
  const double kv = cfg.motion_magic_expo_kv;
  const double ka = cfg.motion_magic_expo_ka;
  if (!std::isfinite(kv) || kv <= 0.0 || !std::isfinite(ka) || ka <= 0.0) {
    return 0.0;
  }
  const double v_max_v = std::isfinite(cfg.max_voltage) && cfg.max_voltage > 0.0
                             ? cfg.max_voltage
                             : kNominalVoltageV;
  double v_cruise = v_max_v / kv;
  if (std::isfinite(cfg.cruise_velocity_rps) && cfg.cruise_velocity_rps > 0.0) {
    v_cruise = std::min(v_cruise, cfg.cruise_velocity_rps);
  }
  if (std::isfinite(cfg.max_velocity_rps) && cfg.max_velocity_rps > 0.0) {
    v_cruise = std::min(v_cruise, cfg.max_velocity_rps);
  }
  const double a_brake = v_max_v / ka;
  const double previous_vel = p.profile_vel_rps;
  const double stop_pos = p.profile_pos_rot + p.profile_vel_rps *
                                                  std::abs(p.profile_vel_rps) /
                                                  (2.0 * a_brake);
  const double stop_error = goal - stop_pos;
  const double dir =
      (stop_error > 0.0 || (stop_error == 0.0 && p.profile_vel_rps < 0.0))
          ? 1.0
          : -1.0;
  double pos = p.profile_pos_rot * dir;
  double vel = p.profile_vel_rps * dir;
  const double target = goal * dir;
  double rem_dt = dt;
  // Moving away from target (including overshoot braking): brake at +a_brake
  // and explicitly snap vel = 0 when braking completes so FMA/subnormal
  // residuals cannot wedge vel < 0 across subsequent ticks.
  if (vel < 0.0) {
    const double t_stop = -vel / a_brake;
    if (rem_dt < t_stop) {
      pos += vel * rem_dt + 0.5 * a_brake * rem_dt * rem_dt;
      vel = std::min(0.0, vel + a_brake * rem_dt);
      p.profile_pos_rot = pos * dir;
      p.profile_vel_rps = vel * dir;
      return (p.profile_vel_rps - previous_vel) / dt;
    }
    pos += vel * t_stop + 0.5 * a_brake * t_stop * t_stop;
    vel = 0.0;
    rem_dt -= t_stop;
  }
  if (rem_dt > 0.0) {
    const double rem_dist = std::max(0.0, target - pos);
    if (rem_dist <= (vel * vel) / (2.0 * a_brake) + kZeroSpeedEpsRps) {
      const double decel =
          rem_dist > kZeroSpeedEpsRps
              ? std::min(a_brake, (vel * vel) / (2.0 * rem_dist))
              : a_brake;
      const double t_stop =
          decel > 0.0 ? std::min(rem_dt, vel / decel) : rem_dt;
      pos += vel * t_stop - 0.5 * decel * t_stop * t_stop;
      vel = std::max(0.0, vel - decel * t_stop);
      if (t_stop < rem_dt || pos >= target) {
        pos = target;
        vel = 0.0;
      }
    } else {
      // Exponential velocity step: dv/dt = (v_max_v - kv * v) / ka.
      const double tau = ka / kv;
      const double v_inf = v_max_v / kv;
      const double decay = std::exp(-rem_dt / tau);
      const double next_vel = std::min(v_cruise, v_inf - (v_inf - vel) * decay);
      const double next_pos = pos + 0.5 * (vel + next_vel) * rem_dt;
      if (next_pos >= target) {
        pos = target;
        vel = 0.0;
      } else {
        pos = next_pos;
        vel = next_vel;
      }
    }
  }
  p.profile_pos_rot = pos * dir;
  p.profile_vel_rps = vel * dir;
  return (p.profile_vel_rps - previous_vel) / dt;
}

std::optional<double> PhysicsSimBackend::TorqueCurrentDemandA(
    std::size_t i, bool profiled, double profile_accel) const {
  const auto& req = commands_[i];
  const auto& m = config_.motors[i];
  if (!IsTorqueCurrentMode(req.mode) || !std::isfinite(req.demand) ||
      !std::isfinite(req.feedforward_v)) {
    return std::nullopt;
  }
  if (req.mode == Mode::kTorqueCurrent) return req.demand;
  const auto& gains = m.slots[req.slot < kGainSlotCount ? req.slot : 0];
  const double mech_pos = FramePosition(i);
  const double mech_vel = MechVelocity(i);
  double raw_a = 0.0;
  if (profiled) {
    const auto& profile = profiles_[i];
    const double velocity = profile.profile_vel_rps;
    const double sign = velocity > 0.0 ? 1.0 : velocity < 0.0 ? -1.0 : 0.0;
    const double pos_error =
        m.continuous_wrap
            ? std::remainder(profile.profile_pos_rot - mech_pos, 1.0)
            : (profile.profile_pos_rot - mech_pos);
    raw_a = req.feedforward_v + gains.p * pos_error + gains.v * velocity +
            gains.a * profile_accel + gains.s * sign +
            gains.d * (velocity - mech_vel) + GravityVoltage(gains, mech_pos);
  } else if (req.mode == Mode::kVelocityTorqueCurrent) {
    const double error = req.demand - mech_vel;
    raw_a = req.feedforward_v + gains.p * error +
            gains.s * (req.demand >= 0.0 ? 1.0 : -1.0) *
                (std::abs(req.demand) > kNonZeroDemandEpsRps ? 1.0 : 0.0) +
            gains.v * req.demand + GravityVoltage(gains, mech_pos);
  } else {
    const double error = m.continuous_wrap
                             ? std::remainder(req.demand - mech_pos, 1.0)
                             : (req.demand - mech_pos);
    raw_a = req.feedforward_v + gains.p * error - gains.d * mech_vel +
            GravityVoltage(gains, mech_pos);
  }
  return std::isfinite(raw_a) ? std::optional<double>(raw_a) : std::nullopt;
}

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

void PhysicsSimBackend::StepModels(double dt_s, int plant_steps) {
  if (!std::isfinite(dt_s) || dt_s < 0.0) return;

  // Advance Motion Magic / Expo profiles and evaluate closed-loop torque
  // demands once per tick before battery sag iteration.
  std::array<double, kMaxMotors> profile_accel{};
  std::array<bool, kMaxMotors> profiled{};
  torque_demand_a_.fill(0.0);
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    if (m.master_id != 0) continue;
    const auto& req = commands_[i];
    const bool valid_trapezoid =
        IsProfiledMode(req.mode) && !IsExpoMode(req.mode) &&
        std::isfinite(req.demand) && std::isfinite(req.feedforward_v) &&
        std::isfinite(m.cruise_velocity_rps) && m.cruise_velocity_rps > 0.0 &&
        std::isfinite(m.acceleration_rps2) && m.acceleration_rps2 > 0.0;
    const bool valid_expo =
        IsExpoMode(req.mode) && std::isfinite(req.demand) &&
        std::isfinite(req.feedforward_v) &&
        std::isfinite(m.motion_magic_expo_kv) && m.motion_magic_expo_kv > 0.0 &&
        std::isfinite(m.motion_magic_expo_ka) && m.motion_magic_expo_ka > 0.0;
    if (valid_trapezoid || valid_expo) {
      const double mech_pos = FramePosition(i);
      const double mech_vel = MechVelocity(i);
      auto& profile = profiles_[i];
      if (!profile.active) profile = {mech_pos, mech_vel, true};
      const double goal =
          m.continuous_wrap
              ? profile.profile_pos_rot +
                    std::remainder(req.demand - profile.profile_pos_rot, 1.0)
              : req.demand;
      profile_accel[i] = valid_expo ? AdvanceExpoProfile(profile, m, goal, dt_s)
                                    : AdvanceProfile(profile, m, goal, dt_s);
      profiled[i] = true;
    } else {
      profiles_[i].active = false;
    }
    if (IsTorqueCurrentMode(req.mode)) {
      const auto demand_a =
          TorqueCurrentDemandA(i, profiled[i], profile_accel[i]);
      torque_demand_a_[i] =
          demand_a.value_or(std::numeric_limits<double>::quiet_NaN());
    }
  }

  // Solve battery sag & auto-brownout when no explicit supply override is
  // active.
  const bool brownout_gate_before =
      battery_model_.brownout_disables_outputs && brownout_latched_;
  brownout_neutral_tick_ = false;
  std::array<double, kMaxMotors> raw_volts{};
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
    raw_volts.fill(0.0);
    applied_volts_.fill(0.0);
    profiles_.fill(Profile{});
  } else if (has_cached_resolve && cached_resolve_v == supply_v_) {
    powered_ = cached_powered;
    raw_volts = cached_raw;
    applied_volts_ = cached_applied;
  } else {
    ResolveCommandsAtSupply(supply_v_, profile_accel, profiled, powered_,
                            raw_volts, applied_volts_);
  }

  std::array<bool, kMaxMotors> stepped{};
  bool plant_chassis = false;
  if (plant_ != nullptr) {
    if (!StepPlant(plant_steps, raw_volts)) return;
    stepped = owned_;
    plant_chassis = plant_->chassis().has_value();
  }
  const bool dynamic_chassis = !plant_chassis && DynamicChassisActive();
  if (dynamic_chassis) {
    // Dynamic swerve drive motors are integrated together with chassis mass
    // and wheel traction in StepChassisDynamic().
    for (const auto& module : modules_) {
      stepped[module.drive] = true;
    }
  }

  // Step rigid-body mechanisms (master + followers on shared shaft).
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (stepped[i] || config_.motors[i].master_id != 0) continue;
    if (bound_mechanisms_[i].active) {
      StepRigidBodyShaft(i, raw_volts, dt_s, stepped);
    }
  }

  // Legacy StepAxis for all motors without a MechanismSpec (and not driven
  // by dynamic chassis).
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (stepped[i]) continue;
    const auto& m = config_.motors[i];
    const MotorModel motor = MotorModelFor(m.motor_type.value);
    MechanismModel mech;
    mech.gear_ratio = Gear(i);
    mech.brake = m.brake;
    const double volts = applied_volts_[i];
    // A follower's applied volts are its master's, reversed if opposed, so
    // this is OutputDirection(i) times the master's volts.
    const double rotor_volts = Direction(i) * volts;
    axes_[i] = StepAxis(motor, mech, axes_[i], rotor_volts, powered_[i],
                        supply_v_, dt_s);
    const bool stopped = EnforceHardStop(i);
    if (powered_[i]) {
      if (IsTorqueCurrentMode(commands_[i].mode) && m.master_id == 0) {
        applied_volts_[i] = LimitWindingVoltage(
            i, m, TorqueCurrentVolts(i, m, torque_demand_a_[i]));
      } else if (stopped) {
        applied_volts_[i] = LimitWindingVoltage(i, m, applied_volts_[i]);
      }
    }
  }

  // A model-owned chassis: StepPlant read it into truth_.
  if (dynamic_chassis) {
    StepChassisDynamic(raw_volts, dt_s);
  } else if (!plant_chassis) {
    StepChassis(dt_s);
  }
  elapsed_s_ += dt_s;
  if (gyro_override_) {
    yaw_rot_ += yaw_rate_rps_ * dt_s;
  } else {
    if (dt_s > 0.0 && noise_model_.gyro_bias_walk_radps_per_sqrt_s > 0.0) {
      const double prev_bias = gyro_bias_radps_;
      gyro_bias_radps_ += gyro_rng_.NextNormal() *
                          noise_model_.gyro_bias_walk_radps_per_sqrt_s *
                          std::sqrt(dt_s);
      gyro_bias_integrated_rad_ += 0.5 * (prev_bias + gyro_bias_radps_) * dt_s;
    }
    if (noise_model_.gyro_rate_noise_radps > 0.0) {
      gyro_rate_noise_sample_radps_ =
          gyro_rng_.NextNormal() * noise_model_.gyro_rate_noise_radps;
      if (dt_s > 0.0) {
        gyro_noise_integrated_rad_ += gyro_rate_noise_sample_radps_ * dt_s;
      }
    } else {
      gyro_rate_noise_sample_radps_ = 0.0;
    }
    yaw_rot_ = (truth_.yaw_rad - gyro_zero_yaw_rad_ +
                options_.gyro_drift_radps * elapsed_s_ +
                gyro_bias_integrated_rad_ + gyro_noise_integrated_rad_) /
               kTwoPiRad;
    yaw_rate_rps_ = (truth_.omega_radps + options_.gyro_drift_radps +
                     gyro_bias_radps_ + gyro_rate_noise_sample_radps_) /
                    kTwoPiRad;
  }
  if (!gyro_attitude_override_) {
    pitch_rot_ = truth_.pitch_rad / kTwoPiRad;
    roll_rot_ = truth_.roll_rad / kTwoPiRad;
  }
}

}  // namespace talos::hardware::sim
