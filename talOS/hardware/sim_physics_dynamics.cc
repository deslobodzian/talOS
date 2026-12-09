#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <utility>

#include "sim_physics.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace talos::hardware::sim {
namespace {

constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
constexpr int kIntegrationSubSteps = 10;
constexpr int kMaxRegimeSegments = 4;
constexpr std::size_t kMaxExitsPerMotor = 3;
constexpr double kExpAsymptoteThreshold = 40.0;
constexpr double kPhi1TaylorThreshold = 1e-5;
constexpr double kPhi2TaylorThreshold = 1e-4;
constexpr double kLinearCrossingThreshold = 1e-5;
constexpr double kTaylorDenom3 = 6.0;
constexpr double kTaylorDenom4 = 24.0;
constexpr double kTaylorDenom5 = 120.0;
constexpr double kZeroSlopeEps = 1e-18;
constexpr double kMinRemainingStepS = 1e-12;
constexpr double kZeroOmegaEpsRadS = 1e-9;
constexpr double kZeroDemandEpsA = 1e-12;
constexpr double kCurrentLimitTolV = 1e-9;
constexpr double kZeroBackEmfEps = 1e-12;
constexpr double kZeroStatorCurrentEpsA = 1e-9;
constexpr double kExitOmegaMarginRadS = 1e-7;
constexpr double kExitOmegaNudgeRadS = 1e-6;
constexpr double kDefaultWheelInertiaKgM2 = 0.004;
constexpr double kMinPositiveGeom = 1e-6;
constexpr double kSmallAngleThresholdRad = 1e-6;
constexpr double kMinCenteredLeverM2 = 1e-12;

// Exact analytical solution of J * d(omega)/dt + B * omega = T over step h.
// Unconditionally stable for all J > 0, B >= 0, h >= 0.
std::pair<double, double> ExponentialStep(double omega, double torque,
                                          double damping, double inertia,
                                          double h) {
  if (h <= 0.0) return {omega, 0.0};
  const double rate = damping / inertia;
  const double x = rate * h;
  if (x > kExpAsymptoteThreshold && damping > 0.0) {
    const double omega_inf = torque / damping;
    const double dtheta =
        omega_inf * h + (omega - omega_inf) * (inertia / damping);
    return {omega_inf, dtheta};
  }
  const double phi1 =
      x < kPhi1TaylorThreshold
          ? 1.0 - x * (0.5 - x * (1.0 / kTaylorDenom3 - x / kTaylorDenom4))
          : -std::expm1(-x) / x;
  const double phi2 =
      x < kPhi2TaylorThreshold
          ? 0.5 - x * (1.0 / kTaylorDenom3 -
                       x * (1.0 / kTaylorDenom4 - x / kTaylorDenom5))
          : (1.0 - phi1) / x;
  const double accel0 = (torque - damping * omega) / inertia;
  const double omega_next = omega + accel0 * h * phi1;
  const double dtheta = omega * h + accel0 * h * h * phi2;
  return {omega_next, dtheta};
}

// Time in (0, rem_h) when J * d(omega)/dt + B * omega = T crosses
// omega_target, given omega_target lies strictly between omega and
// omega_cand.
double TimeToCrossOmega(double omega, double omega_target, double torque,
                        double damping, double inertia, double rem_h) {
  const double rate = damping / inertia;
  if (rate * rem_h < kLinearCrossingThreshold) {
    const double accel0 = (torque - damping * omega) / inertia;
    if (std::abs(accel0) > kZeroSlopeEps) {
      return std::clamp((omega_target - omega) / accel0, 0.0, rem_h);
    }
    return rem_h;
  }
  const double omega_inf = torque / damping;
  const double denom = omega - omega_inf;
  if (std::abs(denom) <= kZeroSlopeEps) return rem_h;
  const double ratio = (omega_target - omega_inf) / denom;
  if (ratio <= 0.0 || ratio >= 1.0) return rem_h;
  return std::clamp(-std::log(ratio) / rate, 0.0, rem_h);
}

}  // namespace

bool PhysicsSimBackend::DynamicChassisActive() const {
  return chassis_dynamics_.mass_kg > 0.0 && !modules_.empty();
}

// Integrates one rigid-body mechanism shaft (root master + all followers on
// its chain) over dt_s using fixed sub-steps and unconditionally stable
// exponential stepping with exact current-limit exit and static-friction
// zero-crossing splits.
void PhysicsSimBackend::StepRigidBodyShaft(
    std::size_t root, const std::array<double, kMaxMotors>& raw_volts,
    double dt_s, std::array<bool, kMaxMotors>& stepped) {
  const BoundMechanism& spec = bound_mechanisms_[root];
  const double gear = Gear(root);
  const double j_rotor = spec.inertia_kg_m2 / (gear * gear);
  if (!std::isfinite(j_rotor) || j_rotor <= 0.0) return;
  const double b_ext = spec.viscous_damping_nm_per_radps / (gear * gear);
  const double tau_static = spec.static_friction_nm / gear;

  // Gather root + all followers in its chain without heap allocation.
  std::array<std::pair<std::size_t, double>, kMaxMotors> members{};
  std::size_t member_count = 0;
  members[member_count++] = {root, 1.0};
  stepped[root] = true;
  for (std::size_t k = 0; k < config_.motors.size(); ++k) {
    if (k == root || config_.motors[k].master_id == 0) continue;
    const auto [resolved_root, oppose_sign] = ResolveRootMaster(k);
    if (resolved_root == root) {
      members[member_count++] = {k, oppose_sign};
      stepped[k] = true;
    }
  }

  if (dt_s <= 0.0) {
    const bool stopped = EnforceHardStop(root);
    for (std::size_t m_idx = 1; m_idx < member_count; ++m_idx) {
      const auto [k, s_k] = members[m_idx];
      axes_[k].rotor_position_rot = s_k * axes_[root].rotor_position_rot;
      axes_[k].rotor_velocity_rps = s_k * axes_[root].rotor_velocity_rps;
    }
    if (stopped && powered_[root]) {
      const auto& m_root = config_.motors[root];
      if (commands_[root].mode == Mode::kTorqueCurrent) {
        applied_volts_[root] = LimitWindingVoltage(
            root, m_root,
            TorqueCurrentVolts(root, m_root, commands_[root].demand));
      } else {
        applied_volts_[root] =
            LimitWindingVoltage(root, m_root, raw_volts[root]);
      }
      for (std::size_t m_idx = 1; m_idx < member_count; ++m_idx) {
        const auto [k, s_k] = members[m_idx];
        if (powered_[k]) {
          applied_volts_[k] = LimitWindingVoltage(k, config_.motors[k],
                                                  applied_volts_[root] * s_k);
        }
      }
    }
    return;
  }

  const double h = dt_s / static_cast<double>(kIntegrationSubSteps);
  const double supply = std::max(0.0, supply_v_);

  for (int sub = 0; sub < kIntegrationSubSteps; ++sub) {
    double omega = axes_[root].rotor_velocity_rps * kTwoPiRad;
    double dtheta_rot = 0.0;
    double rem_h = h;

    for (int seg = 0; seg < kMaxRegimeSegments && rem_h > kMinRemainingStepS;
         ++seg) {
      double total_torque = 0.0;
      double total_damping = b_ext;
      double root_v_lim_cfg = 0.0;

      // Collect candidate current-limit exit speeds (rotor rad/s).
      std::array<double, kMaxMotors * kMaxExitsPerMotor> exit_omegas{};
      std::size_t exit_count = 0;
      bool any_current_limited = false;
      double max_ceil_omega = std::numeric_limits<double>::infinity();
      double min_ceil_omega = -std::numeric_limits<double>::infinity();

      for (std::size_t idx = 0; idx < member_count; ++idx) {
        const auto [k, s_k] = members[idx];
        const auto& mk = config_.motors[k];
        const MotorModel motor = MotorModelFor(mk.motor_type.value);
        const double r_ohm = motor.resistance_ohm();
        const double ke_rad = motor.back_emf_v_per_radps();
        const double kt = motor.torque_constant_nm_per_a();
        const double b_m = motor.no_load_damping_nm_per_radps();
        const double b_em = (kt * ke_rad) / r_ohm;
        const double omega_k = s_k * omega;
        const double rps_k = omega_k / kTwoPiRad;

        total_damping += b_m;

        if (!powered_[k]) {
          if (mk.brake) {
            // Shorted-winding back-EMF braking (V = 0).
            total_damping += b_em;
          }
          // Coast neutral: I = 0, decays via b_m + b_ext + static_friction.
          continue;
        }

        const double ceiling = dynamics::VoltageCeiling(mk.max_voltage, supply);
        const double dir_k = Direction(k);
        const bool is_tc =
            (k == root && commands_[k].mode == Mode::kTorqueCurrent);
        double cmd_v_cfg = 0.0;
        if (k == root) {
          cmd_v_cfg = is_tc ? TorqueCurrentVoltsAt(k, mk, commands_[k].demand,
                                                   supply, rps_k)
                            : raw_volts[k];
        } else {
          cmd_v_cfg = root_v_lim_cfg * s_k;
        }
        const double v_lim_cfg =
            LimitWindingVoltageAt(k, mk, cmd_v_cfg, supply, rps_k);
        if (k == root) root_v_lim_cfg = v_lim_cfg;

        const double v_lim_rotor = dir_k * v_lim_cfg;
        const double v_bemf = ke_rad * omega_k;
        double v_ceil_rotor = std::clamp(dir_k * cmd_v_cfg, -ceiling, ceiling);
        bool current_limited = false;
        if (is_tc) {
          const double peak_a = PeakTorqueCurrent(mk);
          const double i_req =
              std::isfinite(commands_[k].demand)
                  ? std::clamp(commands_[k].demand, -peak_a, peak_a)
                  : 0.0;
          if (std::abs(i_req) > kZeroDemandEpsA) {
            v_ceil_rotor = dir_k * (i_req > 0.0 ? ceiling : -ceiling);
            current_limited =
                std::abs(v_lim_rotor - v_ceil_rotor) > kCurrentLimitTolV;
          } else {
            // 0 A torque-current demand: zero electromagnetic torque unless
            // overspeeding past the voltage ceiling.
            if (std::abs(v_bemf) <= ceiling + kCurrentLimitTolV) {
              continue;
            }
            v_ceil_rotor = std::clamp(v_bemf, -ceiling, ceiling);
            current_limited = false;
          }
        } else {
          current_limited =
              std::abs(v_lim_rotor - v_ceil_rotor) > kCurrentLimitTolV;
        }

        if (!current_limited) {
          total_torque += s_k * (kt / r_ohm) * v_lim_rotor;
          total_damping += b_em;
        } else {
          any_current_limited = true;
          const double i_stator = (v_lim_rotor - v_bemf) / r_ohm;
          total_torque += s_k * kt * i_stator;

          if (ke_rad > kZeroBackEmfEps) {
            // Stator/TC ceiling exit: where back-EMF + I*R hits v_ceil_rotor.
            const double w_exit_stat =
                s_k * (v_ceil_rotor - i_stator * r_ohm) / ke_rad;
            exit_omegas[exit_count++] = w_exit_stat;
            // Supply-limit exit: where v_ceil_rotor * (v_ceil_rotor - bemf)
            // equals supply_limit_a * supply * R.
            if (mk.supply_limit_a > 0.0 && supply > 0.0 &&
                std::abs(v_ceil_rotor) > kCurrentLimitTolV) {
              const double p_max_r = mk.supply_limit_a * supply * r_ohm;
              const double v_bemf_sup = v_ceil_rotor - p_max_r / v_ceil_rotor;
              exit_omegas[exit_count++] = s_k * v_bemf_sup / ke_rad;
              // Stator-to-supply transition: where |v_lim * i_stator| = Pmax.
              if (std::abs(i_stator) > kZeroStatorCurrentEpsA) {
                const double v_lim_s2s = p_max_r / (i_stator * r_ohm);
                const double v_bemf_s2s = v_lim_s2s - i_stator * r_ohm;
                exit_omegas[exit_count++] = s_k * v_bemf_s2s / ke_rad;
              }
            }
            const double w_ceil = s_k * v_ceil_rotor / ke_rad;
            if (s_k * i_stator > 0.0) {
              max_ceil_omega = std::min(max_ceil_omega, w_ceil);
            } else if (s_k * i_stator < 0.0) {
              min_ceil_omega = std::max(min_ceil_omega, w_ceil);
            }
          }
        }
      }

      // Static friction (Coulomb + stiction at zero velocity).
      bool stuck_at_zero = false;
      if (tau_static > 0.0) {
        if (std::abs(omega) < kZeroOmegaEpsRadS) {
          if (std::abs(total_torque) <= tau_static) {
            omega = 0.0;
            stuck_at_zero = true;
          } else {
            total_torque -= std::copysign(tau_static, total_torque);
          }
        } else {
          total_torque -= std::copysign(tau_static, omega);
        }
      }
      if (stuck_at_zero) break;

      const auto [omega_cand, dtheta_cand] =
          ExponentialStep(omega, total_torque, total_damping, j_rotor, rem_h);

      // Find the earliest regime event inside (0, rem_h).
      double event_h = rem_h;
      bool is_zero_cross = false;
      double nudge = 0.0;

      if (tau_static > 0.0 && std::abs(omega) >= kZeroOmegaEpsRadS &&
          omega * omega_cand <= 0.0) {
        const double hz = TimeToCrossOmega(omega, 0.0, total_torque,
                                           total_damping, j_rotor, rem_h);
        if (hz < event_h) {
          event_h = hz;
          is_zero_cross = true;
          nudge = 0.0;
        }
      }

      if (any_current_limited) {
        const double delta_w = omega_cand - omega;
        for (std::size_t e = 0; e < exit_count; ++e) {
          const double w_e = exit_omegas[e];
          const bool between =
              (delta_w > 0.0 && w_e > omega + kExitOmegaMarginRadS &&
               w_e < omega_cand) ||
              (delta_w < 0.0 && w_e < omega - kExitOmegaMarginRadS &&
               w_e > omega_cand);
          if (!between) continue;
          const double he = TimeToCrossOmega(omega, w_e, total_torque,
                                             total_damping, j_rotor, rem_h);
          if (he < event_h) {
            event_h = he;
            is_zero_cross = false;
            nudge = std::copysign(kExitOmegaNudgeRadS, delta_w);
          }
        }
      }

      if (event_h < rem_h && seg < kMaxRegimeSegments - 1) {
        const auto [w_step, dth_step] = ExponentialStep(
            omega, total_torque, total_damping, j_rotor, event_h);
        dtheta_rot += dth_step / kTwoPiRad;
        omega = is_zero_cross ? 0.0 : (w_step + nudge);
        rem_h -= event_h;
      } else {
        double w_final = omega_cand;
        if (any_current_limited) {
          if (omega <= max_ceil_omega && w_final > max_ceil_omega) {
            w_final = max_ceil_omega;
          }
          if (omega >= min_ceil_omega && w_final < min_ceil_omega) {
            w_final = min_ceil_omega;
          }
        }
        dtheta_rot += dtheta_cand / kTwoPiRad;
        omega = w_final;
        rem_h = 0.0;
      }
    }

    if (!powered_[root] && std::abs(omega) < kZeroOmegaEpsRadS) {
      omega = 0.0;
    }
    axes_[root].rotor_position_rot += dtheta_rot;
    axes_[root].rotor_velocity_rps = omega / kTwoPiRad;
    EnforceHardStop(root);
    for (std::size_t idx = 1; idx < member_count; ++idx) {
      const auto [k, s_k] = members[idx];
      axes_[k].rotor_position_rot = s_k * axes_[root].rotor_position_rot;
      axes_[k].rotor_velocity_rps = s_k * axes_[root].rotor_velocity_rps;
    }
  }

  // Re-evaluate final applied_volts_ at the post-step rotor velocity so
  // reported voltage, stator current, and supply current are mutually
  // consistent.
  if (powered_[root]) {
    const auto& m_root = config_.motors[root];
    if (commands_[root].mode == Mode::kTorqueCurrent) {
      applied_volts_[root] = LimitWindingVoltage(
          root, m_root,
          TorqueCurrentVolts(root, m_root, commands_[root].demand));
    } else {
      applied_volts_[root] = LimitWindingVoltage(root, m_root, raw_volts[root]);
    }
  }
  for (std::size_t idx = 1; idx < member_count; ++idx) {
    const auto [k, s_k] = members[idx];
    if (powered_[k]) {
      applied_volts_[k] =
          LimitWindingVoltage(k, config_.motors[k], applied_volts_[root] * s_k);
    }
  }
}

// Coupled 2D rigid-body swerve chassis + wheel friction-circle dynamics.
void PhysicsSimBackend::StepChassisDynamic(
    const std::array<double, kMaxMotors>& raw_volts, double dt_s) {
  if (!std::isfinite(dt_s) || dt_s <= 0.0 || modules_.empty()) return;

  const std::size_t n_mod = modules_.size();
  const double n_mod_d = static_cast<double>(n_mod);
  const double mass = chassis_dynamics_.mass_kg;
  const double r_true =
      std::max(kMinPositiveGeom, options_.wheel_radius_m *
                                     (1.0 + options_.wheel_radius_error_frac));

  double moi = chassis_dynamics_.moment_of_inertia_kg_m2;
  if (moi <= 0.0) {
    double mean_r2 = 0.0;
    for (const auto& mod : modules_) {
      mean_r2 += mod.x_m * mod.x_m + mod.y_m * mod.y_m;
    }
    mean_r2 /= n_mod_d;
    moi = std::max(kMinPositiveGeom, mass * mean_r2);
  }

  const bool has_traction_limit = chassis_dynamics_.traction_coefficient > 0.0;
  std::array<double, kMaxMotors> mod_xs{};
  std::array<double, kMaxMotors> mod_ys{};
  for (std::size_t idx = 0; idx < n_mod; ++idx) {
    mod_xs[idx] = modules_[idx].x_m;
    mod_ys[idx] = modules_[idx].y_m;
  }

  const double h = dt_s / static_cast<double>(kIntegrationSubSteps);
  const double supply = std::max(0.0, supply_v_);

  double vx = chassis_vx_body_mps_;
  double vy = chassis_vy_body_mps_;
  double omega = chassis_omega_radps_;
  double ax_b_prev = chassis_ax_body_mps2_;
  double ay_b_prev = chassis_ay_body_mps2_;

  for (int sub = 0; sub < kIntegrationSubSteps; ++sub) {
    double fx_total = 0.0;
    double fy_total = 0.0;
    double tau_z_total = 0.0;
    double d_xx = 0.0;
    double d_yy = 0.0;
    double d_ww = 0.0;

    // Per-module sub-step workspace (fixed stack arrays, zero heap alloc).
    std::array<bool, kMaxMotors> slipping{};
    std::array<bool, kMaxMotors> curr_limited{};
    std::array<double, kMaxMotors> tau_wheel_arr{};
    std::array<double, kMaxMotors> f_long_arr{};
    std::array<double, kMaxMotors> j_wheel_arr{};
    std::array<double, kMaxMotors> b_wheel_em_arr{};
    std::array<double, kMaxMotors> v_long_old_arr{};
    std::array<double, kMaxMotors> v_wheel_old_arr{};
    std::array<double, kMaxMotors> w_ceil_wheel_arr{};
    std::array<double, kMaxMotors> ux_arr{};
    std::array<double, kMaxMotors> uy_arr{};
    std::array<double, kMaxMotors> normal_n{};
    if (has_traction_limit) {
      dynamics::QuasiStaticNormalForces(mass, chassis_dynamics_.cg_height_m,
                                        mod_xs.data(), mod_ys.data(), n_mod,
                                        ax_b_prev, ay_b_prev, normal_n.data());
    }

    for (std::size_t idx = 0; idx < n_mod; ++idx) {
      const auto& mod = modules_[idx];
      const std::size_t d = mod.drive;
      const auto& md = config_.motors[d];
      const MotorModel motor = MotorModelFor(md.motor_type.value);
      const double r_ohm = motor.resistance_ohm();
      const double ke_rad = motor.back_emf_v_per_radps();
      const double kt = motor.torque_constant_nm_per_a();
      const double b_m = motor.no_load_damping_nm_per_radps();
      const double b_em = (kt * ke_rad) / r_ohm;
      const double dir_d = Direction(d);
      const double gear_d = Gear(d);
      const double j_wheel = bound_mechanisms_[d].active
                                 ? bound_mechanisms_[d].inertia_kg_m2
                                 : kDefaultWheelInertiaKgM2;
      j_wheel_arr[idx] = j_wheel;

      const double angle = MechPosition(mod.steer) * kTwoPiRad;
      const double ux = std::cos(angle);
      const double uy = std::sin(angle);
      const double vx_lat_dir = -uy;
      const double vy_lat_dir = ux;
      ux_arr[idx] = ux;
      uy_arr[idx] = uy;

      const double v_patch_x = vx - omega * mod.y_m;
      const double v_patch_y = vy + omega * mod.x_m;
      const double v_long = v_patch_x * ux + v_patch_y * uy;
      const double v_lat = v_patch_x * vx_lat_dir + v_patch_y * vy_lat_dir;
      v_long_old_arr[idx] = v_long;

      const double rps_d = axes_[d].rotor_velocity_rps;
      const double omega_r = rps_d * kTwoPiRad;
      const double omega_wheel = dir_d * omega_r / gear_d;
      const double v_wheel = omega_wheel * r_true;
      v_wheel_old_arr[idx] = v_wheel;

      double tau_rotor = 0.0;
      bool is_cl = false;
      double wheel_em_damp = 0.0;
      double w_ceil_wheel = std::numeric_limits<double>::infinity();

      if (powered_[d]) {
        const double ceiling = dynamics::VoltageCeiling(md.max_voltage, supply);
        const bool is_tc = (commands_[d].mode == Mode::kTorqueCurrent);
        const double cmd_v =
            is_tc ? TorqueCurrentVoltsAt(d, md, commands_[d].demand, supply,
                                         rps_d)
                  : raw_volts[d];
        const double v_lim_cfg =
            LimitWindingVoltageAt(d, md, cmd_v, supply, rps_d);
        const double v_lim_rotor = dir_d * v_lim_cfg;
        const double v_bemf = ke_rad * omega_r;
        const double i_stator = (v_lim_rotor - v_bemf) / r_ohm;
        tau_rotor = kt * i_stator - b_m * omega_r;

        double v_ceil_rotor = std::clamp(dir_d * cmd_v, -ceiling, ceiling);
        if (is_tc) {
          const double peak_a = PeakTorqueCurrent(md);
          const double i_req =
              std::isfinite(commands_[d].demand)
                  ? std::clamp(commands_[d].demand, -peak_a, peak_a)
                  : 0.0;
          v_ceil_rotor = dir_d * (i_req > 0.0   ? ceiling
                                  : i_req < 0.0 ? -ceiling
                                                : 0.0);
        }
        is_cl = std::abs(v_lim_rotor - v_ceil_rotor) > kCurrentLimitTolV;
        wheel_em_damp = gear_d * gear_d * (is_cl ? b_m : (b_em + b_m));
        if (ke_rad > kZeroBackEmfEps) {
          w_ceil_wheel = std::abs(v_ceil_rotor / ke_rad) / gear_d;
        }
      } else {
        if (md.brake) {
          tau_rotor = -(b_em + b_m) * omega_r;
          wheel_em_damp = gear_d * gear_d * (b_em + b_m);
        } else {
          tau_rotor = -b_m * omega_r;
          wheel_em_damp = gear_d * gear_d * b_m;
        }
      }

      double tau_wheel = dir_d * gear_d * tau_rotor;
      if (bound_mechanisms_[d].active) {
        tau_wheel -=
            bound_mechanisms_[d].viscous_damping_nm_per_radps * omega_wheel;
        wheel_em_damp += bound_mechanisms_[d].viscous_damping_nm_per_radps;
        const double sf = bound_mechanisms_[d].static_friction_nm;
        if (sf > 0.0) {
          if (std::abs(omega_wheel) < kZeroOmegaEpsRadS) {
            if (std::abs(tau_wheel) <= sf) {
              tau_wheel = 0.0;
            } else {
              tau_wheel -= std::copysign(sf, tau_wheel);
            }
          } else {
            tau_wheel -= std::copysign(sf, omega_wheel);
          }
        }
      }

      curr_limited[idx] = is_cl;
      tau_wheel_arr[idx] = tau_wheel;
      b_wheel_em_arr[idx] = wheel_em_damp;
      w_ceil_wheel_arr[idx] = w_ceil_wheel;

      // Longitudinal force: wheel drive torque plus any slip reconciliation
      // impulse when the wheel is currently spinning relative to ground.
      const double inv_m_eff_long =
          (r_true * r_true) / j_wheel + n_mod_d / mass;
      const double f_sync = (v_wheel - v_long) / (inv_m_eff_long * h);
      const double f_long_des = tau_wheel / r_true + f_sync;

      // Lateral scrub resistance opposing perpendicular patch velocity.
      const double lat_arm = mod.x_m * vy_lat_dir - mod.y_m * vx_lat_dir;
      const double inv_m_lat =
          n_mod_d * (1.0 / mass + (lat_arm * lat_arm) / moi);
      const double f_lat_des = -v_lat / (inv_m_lat * h);

      double f_long = f_long_des;
      double f_lat = f_lat_des;
      bool is_slip = false;
      if (has_traction_limit) {
        const double f_max_i =
            chassis_dynamics_.traction_coefficient * normal_n[idx];
        const double f_mag = std::hypot(f_long_des, f_lat_des);
        if (f_mag > f_max_i && f_mag > 0.0) {
          const double scale = f_max_i / f_mag;
          f_long = f_long_des * scale;
          f_lat = f_lat_des * scale;
          is_slip = true;
        }
      }
      slipping[idx] = is_slip;
      f_long_arr[idx] = f_long;

      const double fx_i = f_long * ux + f_lat * vx_lat_dir;
      const double fy_i = f_long * uy + f_lat * vy_lat_dir;
      fx_total += fx_i;
      fy_total += fy_i;
      tau_z_total += mod.x_m * fy_i - mod.y_m * fx_i;

      // Implicit linear back-EMF damping for non-slipping, voltage-clamped
      // wheels keeps integration unconditionally stable even at small mass.
      if (!is_slip && !is_cl) {
        const double c_long = wheel_em_damp / (r_true * r_true);
        const double long_arm = mod.x_m * uy - mod.y_m * ux;
        d_xx += c_long * ux * ux;
        d_yy += c_long * uy * uy;
        d_ww += c_long * long_arm * long_arm;
      }
    }

    const double vx_old = vx;
    const double vy_old = vy;
    const double omega_old = omega;

    const double vx_step = vx + (fx_total * h) / (mass + d_xx * h);
    const double vy_step = vy + (fy_total * h) / (mass + d_yy * h);
    const double omega_new = omega + (tau_z_total * h) / (moi + d_ww * h);

    // Update damped quasi-static body linear acceleration for next substep's
    // normal-force weight transfer.
    const double ax_sub = (vx_step - vx_old) / h;
    const double ay_sub = (vy_step - vy_old) / h;
    ax_b_prev = 0.5 * ax_b_prev + 0.5 * ax_sub;
    ay_b_prev = 0.5 * ay_b_prev + 0.5 * ay_sub;

    // Exact constant-twist SE(2) pose step using midpoint twist over h.
    const double vx_avg = 0.5 * (vx_old + vx_step);
    const double vy_avg = 0.5 * (vy_old + vy_step);
    const double omega_avg = 0.5 * (omega_old + omega_new);
    const double d_yaw = omega_avg * h;
    const double sinc = std::abs(d_yaw) < kSmallAngleThresholdRad
                            ? 1.0 - d_yaw * d_yaw / kTaylorDenom3
                            : std::sin(d_yaw) / d_yaw;
    const double cosc =
        std::abs(d_yaw) < kSmallAngleThresholdRad
            ? d_yaw / 2.0 - d_yaw * d_yaw * d_yaw / kTaylorDenom4
            : (1.0 - std::cos(d_yaw)) / d_yaw;
    const double dx = h * (sinc * vx_avg - cosc * vy_avg);
    const double dy = h * (cosc * vx_avg + sinc * vy_avg);
    const double c_yaw = std::cos(truth_.yaw_rad);
    const double s_yaw = std::sin(truth_.yaw_rad);
    truth_.x_m += c_yaw * dx - s_yaw * dy;
    truth_.y_m += s_yaw * dx + c_yaw * dy;
    truth_.yaw_rad += d_yaw;

    // Rotate body velocity by -d_yaw so inertial field momentum is preserved
    // as the robot body frame rotates.
    const double cd = std::cos(d_yaw);
    const double sd = std::sin(d_yaw);
    vx = cd * vx_step + sd * vy_step;
    vy = -sd * vx_step + cd * vy_step;
    omega = omega_new;

    // Update each drive motor's wheel speed and integrate encoder position.
    for (std::size_t idx = 0; idx < n_mod; ++idx) {
      const auto& mod = modules_[idx];
      const std::size_t d = mod.drive;
      const double dir_d = Direction(d);
      const double gear_d = Gear(d);
      const double old_rps = axes_[d].rotor_velocity_rps;
      const double v_patch_x = vx - omega * mod.y_m;
      const double v_patch_y = vy + omega * mod.x_m;
      const double v_long_new =
          v_patch_x * ux_arr[idx] + v_patch_y * uy_arr[idx];

      double v_wheel_new = v_long_new;
      if (slipping[idx]) {
        // Excess torque spins the wheel independently of ground speed.
        const double omega_w_old = v_wheel_old_arr[idx] / r_true;
        const double tau_excess = tau_wheel_arr[idx] - f_long_arr[idx] * r_true;
        const double damp = curr_limited[idx] ? 0.0 : b_wheel_em_arr[idx];
        double omega_w_new =
            omega_w_old + (tau_excess * h) / (j_wheel_arr[idx] + damp * h);
        const double w_ceil = w_ceil_wheel_arr[idx];
        if (std::isfinite(w_ceil)) {
          if (omega_w_old <= w_ceil && omega_w_new > w_ceil) {
            omega_w_new = w_ceil;
          } else if (omega_w_old >= -w_ceil && omega_w_new < -w_ceil) {
            omega_w_new = -w_ceil;
          }
        }
        v_wheel_new = omega_w_new * r_true;
        // Clean re-adhesion if the slipping wheel crossed ground speed.
        const double slip_old = v_wheel_old_arr[idx] - v_long_old_arr[idx];
        const double slip_new = v_wheel_new - v_long_new;
        if (slip_old * slip_new < 0.0) {
          v_wheel_new = v_long_new;
        }
      }

      const double new_rps =
          (v_wheel_new / r_true) * gear_d / (dir_d * kTwoPiRad);
      axes_[d].rotor_velocity_rps = new_rps;
      axes_[d].rotor_position_rot += 0.5 * (old_rps + new_rps) * h;
    }
  }

  chassis_vx_body_mps_ = vx;
  chassis_vy_body_mps_ = vy;
  chassis_omega_radps_ = omega;
  chassis_ax_body_mps2_ = ax_b_prev;
  chassis_ay_body_mps2_ = ay_b_prev;
  const double c_end = std::cos(truth_.yaw_rad);
  const double s_end = std::sin(truth_.yaw_rad);
  truth_.vx_mps = c_end * vx - s_end * vy;
  truth_.vy_mps = s_end * vx + c_end * vy;
  truth_.omega_radps = omega;
  truth_.z_m = 0.0;
  truth_.roll_rad = 0.0;
  truth_.pitch_rad = 0.0;
  truth_.vz_mps = 0.0;
  truth_.wx_radps = 0.0;
  truth_.wy_radps = 0.0;
  truth_.wz_radps = omega;

  // Update final applied_volts_ on each dynamic drive motor for consistent
  // voltage/current reporting.
  for (auto& mod : modules_) {
    const std::size_t d = mod.drive;
    mod.previous_surface_speed_mps = axes_[d].rotor_velocity_rps *
                                     Direction(d) / Gear(d) * kTwoPiRad *
                                     r_true;
    if (powered_[d]) {
      const auto& md = config_.motors[d];
      if (commands_[d].mode == Mode::kTorqueCurrent && md.master_id == 0) {
        applied_volts_[d] = LimitWindingVoltage(
            d, md, TorqueCurrentVolts(d, md, commands_[d].demand));
      } else {
        applied_volts_[d] = LimitWindingVoltage(d, md, raw_volts[d]);
      }
    }
  }
}

void PhysicsSimBackend::StepChassis(double dt_s) {
  if (!std::isfinite(dt_s) || dt_s <= 0.0) return;
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_vx = 0.0;
  double sum_vy = 0.0;
  double moment = 0.0;
  double lever_squared = 0.0;
  for (auto& module : modules_) {
    const double surface_speed = axes_[module.drive].rotor_velocity_rps *
                                 Direction(module.drive) / Gear(module.drive) *
                                 kTwoPiRad * options_.wheel_radius_m *
                                 (1.0 + options_.wheel_radius_error_frac);
    const double acceleration =
        (surface_speed - module.previous_surface_speed_mps) / dt_s;
    module.previous_surface_speed_mps = surface_speed;
    const double slip =
        std::clamp(options_.wheel_slip_gain * std::abs(acceleration) /
                       dynamics::kGravityMps2,
                   0.0, 1.0);
    const double speed = surface_speed * (1.0 - slip);
    const double angle = MechPosition(module.steer) * kTwoPiRad;
    const double vx = speed * std::cos(angle);
    const double vy = speed * std::sin(angle);
    sum_x += module.x_m;
    sum_y += module.y_m;
    sum_vx += vx;
    sum_vy += vy;
    moment += module.x_m * vy - module.y_m * vx;
    lever_squared += module.x_m * module.x_m + module.y_m * module.y_m;
  }
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;
  if (!modules_.empty()) {
    // Eliminate translation from the rigid-body least-squares equations
    // vx - y*omega = wheel_vx, vy + x*omega = wheel_vy. Centering is
    // essential for module layouts whose centroid is not the robot origin.
    const double n = static_cast<double>(modules_.size());
    const double centered_lever =
        lever_squared - (sum_x * sum_x + sum_y * sum_y) / n;
    if (centered_lever > kMinCenteredLeverM2) {
      omega = (moment - (sum_x * sum_vy - sum_y * sum_vx) / n) / centered_lever;
    }
    vx = (sum_vx + sum_y * omega) / n;
    vy = (sum_vy - sum_x * omega) / n;
  }
  // Exact constant-twist integration over this step avoids an arc's
  // translation depending on the gateway tick size.
  const double angle = omega * dt_s;
  const double sinc = std::abs(angle) < kSmallAngleThresholdRad
                          ? 1.0 - angle * angle / kTaylorDenom3
                          : std::sin(angle) / angle;
  const double cosc = std::abs(angle) < kSmallAngleThresholdRad
                          ? angle / 2.0 - angle * angle * angle / kTaylorDenom4
                          : (1.0 - std::cos(angle)) / angle;
  const double dx = dt_s * (sinc * vx - cosc * vy);
  const double dy = dt_s * (cosc * vx + sinc * vy);
  const double c = std::cos(truth_.yaw_rad);
  const double s = std::sin(truth_.yaw_rad);
  truth_.x_m += c * dx - s * dy;
  truth_.y_m += s * dx + c * dy;
  truth_.yaw_rad += angle;
  truth_.vx_mps = std::cos(truth_.yaw_rad) * vx - std::sin(truth_.yaw_rad) * vy;
  truth_.vy_mps = std::sin(truth_.yaw_rad) * vx + std::cos(truth_.yaw_rad) * vy;
  truth_.omega_radps = omega;
  truth_.z_m = 0.0;
  truth_.roll_rad = 0.0;
  truth_.pitch_rad = 0.0;
  truth_.vz_mps = 0.0;
  truth_.wx_radps = 0.0;
  truth_.wy_radps = 0.0;
  truth_.wz_radps = omega;
}

}  // namespace talos::hardware::sim
