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
constexpr double kLateralSlipSaturationMps = 0.4;
constexpr double kLongitudinalSlipSaturationMps = 0.25;
constexpr double kSlipHoldEpsMps = 1e-4;
constexpr double kWeightTransferFilterTauS = 0.00072;
constexpr double kMaxWeightTransferFilterAlpha = 0.65;
constexpr double kCholeskyMinPivot = 1e-18;
constexpr double kMinPositiveGeom = 1e-6;
constexpr double kSmallAngleThresholdRad = 1e-6;
constexpr double kMinCenteredLeverM2 = 1e-12;

// Exact Cholesky (L * L^T) solve for a 3x3 symmetric positive-definite matrix
// given by upper triangle (a00, a01, a02, a11, a12, a22). Zero heap
// allocations; fails closed to {0, 0, 0} on non-SPD or non-finite inputs.
std::array<double, 3> SolveSpd3x3(double a00, double a01, double a02,
                                  double a11, double a12, double a22, double b0,
                                  double b1, double b2) noexcept {
  if (!(a00 > kCholeskyMinPivot)) return {};
  const double l00 = std::sqrt(a00);
  const double l10 = a01 / l00;
  const double l20 = a02 / l00;
  const double d11 = a11 - l10 * l10;
  if (!(d11 > kCholeskyMinPivot)) return {};
  const double l11 = std::sqrt(d11);
  const double l21 = (a12 - l20 * l10) / l11;
  const double d22 = a22 - l20 * l20 - l21 * l21;
  if (!(d22 > kCholeskyMinPivot)) return {};
  const double l22 = std::sqrt(d22);

  const double y0 = b0 / l00;
  const double y1 = (b1 - l10 * y0) / l11;
  const double y2 = (b2 - l20 * y0 - l21 * y1) / l22;

  const double x2 = y2 / l22;
  const double x1 = (y1 - l21 * x2) / l11;
  const double x0 = (y0 - l10 * x1 - l20 * x2) / l00;
  if (!(std::isfinite(x0) && std::isfinite(x1) && std::isfinite(x2))) {
    return {};
  }
  return {x0, x1, x2};
}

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
      if (IsTorqueCurrentMode(commands_[root].mode)) {
        applied_volts_[root] = LimitWindingVoltage(
            root, m_root,
            TorqueCurrentVolts(root, m_root, torque_demand_a_[root]));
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
        const MotorModel motor = MotorModelFor(mk);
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
            (k == root && IsTorqueCurrentMode(commands_[k].mode));
        double cmd_v_cfg = 0.0;
        if (k == root) {
          cmd_v_cfg = is_tc ? TorqueCurrentVoltsAt(k, mk, torque_demand_a_[k],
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
              std::isfinite(torque_demand_a_[k])
                  ? std::clamp(torque_demand_a_[k], -peak_a, peak_a)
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
    if (IsTorqueCurrentMode(commands_[root].mode)) {
      applied_volts_[root] = LimitWindingVoltage(
          root, m_root,
          TorqueCurrentVolts(root, m_root, torque_demand_a_[root]));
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
    // Per-module sub-step workspace (fixed stack arrays, zero heap alloc).
    std::array<bool, kMaxMotors> slipping{};
    std::array<bool, kMaxMotors> readhering{};
    std::array<bool, kMaxMotors> curr_limited{};
    std::array<double, kMaxMotors> tau_wheel_arr{};
    std::array<double, kMaxMotors> f_long_drive{};
    std::array<double, kMaxMotors> f_lat_des_arr{};
    std::array<double, kMaxMotors> f_long_slip{};
    std::array<double, kMaxMotors> f_lat_slip{};
    std::array<double, kMaxMotors> f_long_arr{};
    std::array<double, kMaxMotors> f_max_arr{};
    std::array<double, kMaxMotors> k_lat_arr{};
    std::array<double, kMaxMotors> m_w_arr{};
    std::array<double, kMaxMotors> c_em_arr{};
    std::array<double, kMaxMotors> j_wheel_arr{};
    std::array<double, kMaxMotors> b_wheel_em_arr{};
    std::array<double, kMaxMotors> v_long_old_arr{};
    std::array<double, kMaxMotors> v_wheel_old_arr{};
    std::array<double, kMaxMotors> w_ceil_wheel_arr{};
    std::array<double, kMaxMotors> ux_arr{};
    std::array<double, kMaxMotors> uy_arr{};
    std::array<double, kMaxMotors> long_arm_arr{};
    std::array<double, kMaxMotors> lat_arm_arr{};
    std::array<double, kMaxMotors> normal_n{};
    if (has_traction_limit) {
      dynamics::QuasiStaticNormalForces(mass, chassis_dynamics_.cg_height_m,
                                        mod_xs.data(), mod_ys.data(), n_mod,
                                        ax_b_prev, ay_b_prev, normal_n.data());
    }

    const double r_true_sq = r_true * r_true;
    for (std::size_t idx = 0; idx < n_mod; ++idx) {
      const auto& mod = modules_[idx];
      const std::size_t d = mod.drive;
      const auto& md = config_.motors[d];
      const MotorModel motor = MotorModelFor(md);
      const double r_ohm = motor.resistance_ohm();
      const double ke_rad = motor.back_emf_v_per_radps();
      const double kt = motor.torque_constant_nm_per_a();
      const double b_m = motor.no_load_damping_nm_per_radps();
      const double b_em = (kt * ke_rad) / r_ohm;
      const double dir_d = Direction(d);
      const double gear_d = Gear(d);
      const double j_wheel_slip =
          bound_mechanisms_[d].active
              ? std::max(kMinPositiveGeom, bound_mechanisms_[d].inertia_kg_m2)
              : kDefaultWheelInertiaKgM2;
      const double j_wheel_coupled =
          bound_mechanisms_[d].active
              ? std::max(0.0, bound_mechanisms_[d].inertia_kg_m2)
              : 0.0;
      j_wheel_arr[idx] = j_wheel_slip;
      m_w_arr[idx] = j_wheel_coupled / r_true_sq;

      const double angle = MechPosition(mod.steer) * kTwoPiRad;
      const double ux = std::cos(angle);
      const double uy = std::sin(angle);
      const double vx_lat_dir = -uy;
      const double vy_lat_dir = ux;
      const double long_arm = mod.x_m * uy - mod.y_m * ux;
      const double lat_arm = mod.x_m * vy_lat_dir - mod.y_m * vx_lat_dir;
      ux_arr[idx] = ux;
      uy_arr[idx] = uy;
      long_arm_arr[idx] = long_arm;
      lat_arm_arr[idx] = lat_arm;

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
        const bool is_tc = IsTorqueCurrentMode(commands_[d].mode);
        const double cmd_v =
            is_tc ? TorqueCurrentVoltsAt(d, md, torque_demand_a_[d], supply,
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
              std::isfinite(torque_demand_a_[d])
                  ? std::clamp(torque_demand_a_[d], -peak_a, peak_a)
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
      c_em_arr[idx] = wheel_em_damp / r_true_sq;
      w_ceil_wheel_arr[idx] = w_ceil_wheel;

      // dt-independent lateral tire cornering stiffness (AOS linear-saturating
      // brush model): saturates at kLateralSlipSaturationMps regardless of h.
      const double f_max_i =
          has_traction_limit
              ? chassis_dynamics_.traction_coefficient * normal_n[idx]
              : std::numeric_limits<double>::infinity();
      f_max_arr[idx] = f_max_i;
      const double k_lat =
          has_traction_limit
              ? (f_max_i > 0.0 ? f_max_i / kLateralSlipSaturationMps : 0.0)
              : (mass * dynamics::kGravityMps2 / n_mod_d) /
                    kLateralSlipSaturationMps;
      k_lat_arr[idx] = k_lat;
      const double f_lat_des = -k_lat * v_lat;
      f_lat_des_arr[idx] = f_lat_des;

      // Rotating-frame Coriolis contribution to longitudinal wheel acceleration
      // when reflected wheel inertia is coupled.
      const double a_cor = omega * (vy * ux - vx * uy);
      f_long_drive[idx] = tau_wheel / r_true - m_w_arr[idx] * a_cor;

      const double s_long = v_wheel - v_long;
      if (has_traction_limit) {
        if (f_max_i <= 0.0) {
          slipping[idx] = true;
          f_long_slip[idx] = 0.0;
          f_lat_slip[idx] = 0.0;
        } else if (std::abs(s_long) > kSlipHoldEpsMps) {
          // Wheel is already sliding longitudinally: check whether momentum-
          // conserving re-adhesion fits inside the friction circle over h;
          // otherwise apply dt-independent combined-slip Coulomb friction.
          const double inv_m_sync = r_true_sq / j_wheel_slip + 1.0 / mass +
                                    (long_arm * long_arm) / moi;
          const double f_long_sync =
              tau_wheel / r_true + s_long / (inv_m_sync * h);
          if (std::hypot(f_long_sync, f_lat_des) <= f_max_i) {
            readhering[idx] = true;
            f_long_drive[idx] = f_long_sync;
          } else {
            slipping[idx] = true;
            const double k_long_slide =
                f_max_i / kLongitudinalSlipSaturationMps;
            const double f_slide_long = k_long_slide * s_long;
            const double f_driven_long =
                (tau_wheel * s_long > 0.0) ? (f_slide_long + tau_wheel / r_true)
                                           : f_slide_long;
            const double f_long_trial = std::copysign(
                std::max(std::abs(f_driven_long), f_max_i), s_long);
            const double f_mag = std::hypot(f_long_trial, f_lat_des);
            const double scale =
                (f_mag > f_max_i && f_mag > 0.0) ? (f_max_i / f_mag) : 1.0;
            f_long_slip[idx] = f_long_trial * scale;
            f_lat_slip[idx] = f_lat_des * scale;
          }
        }
      }
    }

    // Active-set coupled 3x3 implicit solve (full off-diagonal u_x*u_y and
    // r x u back-EMF, lateral cornering, and configured reflected wheel inertia
    // couplings). Monotonic gripped -> slipping transitions converge in at most
    // n_mod + 1 passes (1 pass when all gripped).
    std::array<double, 3> dq{};
    for (std::size_t pass = 0; pass <= n_mod; ++pass) {
      double a00 = mass;
      double a01 = 0.0;
      double a02 = 0.0;
      double a11 = mass;
      double a12 = 0.0;
      double a22 = moi;
      double fx_rhs = 0.0;
      double fy_rhs = 0.0;
      double tz_rhs = 0.0;

      for (std::size_t idx = 0; idx < n_mod; ++idx) {
        const double ux = ux_arr[idx];
        const double uy = uy_arr[idx];
        const double l_arm = long_arm_arr[idx];
        const double lx = -uy;
        const double ly = ux;
        const double t_arm = lat_arm_arr[idx];

        if (slipping[idx]) {
          const double fl = f_long_slip[idx];
          const double ft = f_lat_slip[idx];
          fx_rhs += fl * ux + ft * lx;
          fy_rhs += fl * uy + ft * ly;
          tz_rhs += fl * l_arm + ft * t_arm;
        } else {
          const double fl = f_long_drive[idx];
          const double ft = f_lat_des_arr[idx];
          fx_rhs += fl * ux + ft * lx;
          fy_rhs += fl * uy + ft * ly;
          tz_rhs += fl * l_arm + ft * t_arm;

          const double k_long_lhs =
              (readhering[idx] ? 0.0 : m_w_arr[idx]) + h * c_em_arr[idx];
          const double k_lat_lhs = h * k_lat_arr[idx];
          a00 += k_long_lhs * ux * ux + k_lat_lhs * lx * lx;
          a01 += k_long_lhs * ux * uy + k_lat_lhs * lx * ly;
          a02 += k_long_lhs * ux * l_arm + k_lat_lhs * lx * t_arm;
          a11 += k_long_lhs * uy * uy + k_lat_lhs * ly * ly;
          a12 += k_long_lhs * uy * l_arm + k_lat_lhs * ly * t_arm;
          a22 += k_long_lhs * l_arm * l_arm + k_lat_lhs * t_arm * t_arm;
        }
      }

      dq = SolveSpd3x3(a00, a01, a02, a11, a12, a22, h * fx_rhs, h * fy_rhs,
                       h * tz_rhs);

      bool any_new_slip = false;
      for (std::size_t idx = 0; idx < n_mod; ++idx) {
        if (slipping[idx]) {
          f_long_arr[idx] = f_long_slip[idx];
          continue;
        }
        const double ux = ux_arr[idx];
        const double uy = uy_arr[idx];
        const double l_arm = long_arm_arr[idx];
        const double lx = -uy;
        const double ly = ux;
        const double t_arm = lat_arm_arr[idx];
        const double dv_long = ux * dq[0] + uy * dq[1] + l_arm * dq[2];
        const double dv_lat = lx * dq[0] + ly * dq[1] + t_arm * dq[2];
        const double m_w_eff = readhering[idx] ? 0.0 : m_w_arr[idx];
        const double f_long_ground = f_long_drive[idx] -
                                     c_em_arr[idx] * dv_long -
                                     m_w_eff * (dv_long / h);
        const double f_lat_ground =
            f_lat_des_arr[idx] - k_lat_arr[idx] * dv_lat;

        if (has_traction_limit) {
          const double f_max_i = f_max_arr[idx];
          const double f_mag = std::hypot(f_long_ground, f_lat_ground);
          if (f_mag > f_max_i && f_mag > 0.0) {
            const double scale = f_max_i / f_mag;
            slipping[idx] = true;
            f_long_slip[idx] = f_long_ground * scale;
            f_lat_slip[idx] = f_lat_ground * scale;
            f_long_arr[idx] = f_long_slip[idx];
            any_new_slip = true;
            continue;
          }
        }
        f_long_arr[idx] = f_long_ground;
      }
      if (!any_new_slip) break;
    }

    const double vx_old = vx;
    const double vy_old = vy;
    const double omega_old = omega;

    const double vx_step = vx + dq[0];
    const double vy_step = vy + dq[1];
    const double omega_new = omega + dq[2];

    // Update dt-independent smoothed quasi-static body linear acceleration for
    // the next substep's normal-force weight transfer.
    const double ax_sub = dq[0] / h;
    const double ay_sub = dq[1] / h;
    const double wt_alpha =
        std::min(kMaxWeightTransferFilterAlpha,
                 -std::expm1(-h / kWeightTransferFilterTauS));
    ax_b_prev = (1.0 - wt_alpha) * ax_b_prev + wt_alpha * ax_sub;
    ay_b_prev = (1.0 - wt_alpha) * ay_b_prev + wt_alpha * ay_sub;

    // Integrate midpoint inertial velocity linearly in the start-of-substep
    // body frame; body velocity is rotated by -d_yaw immediately afterward, so
    // applying SE(2) Exp here would double-rotate and cause phantom drift.
    const double vx_avg = 0.5 * (vx_old + vx_step);
    const double vy_avg = 0.5 * (vy_old + vy_step);
    const double omega_avg = 0.5 * (omega_old + omega_new);
    const double d_yaw = omega_avg * h;
    const double dx = h * vx_avg;
    const double dy = h * vy_avg;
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
        // Clean re-adhesion if the slipping wheel crossed ground speed, or if a
        // wheel breaking away from grip cannot out-accelerate the ground in the
        // direction of its excess torque.
        const double slip_old = v_wheel_old_arr[idx] - v_long_old_arr[idx];
        const double slip_new = v_wheel_new - v_long_new;
        if (std::abs(slip_old) <= kSlipHoldEpsMps) {
          if (tau_excess * slip_new < 0.0) {
            v_wheel_new = v_long_new;
          }
        } else if (slip_old * slip_new < 0.0) {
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
      if (IsTorqueCurrentMode(commands_[d].mode) && md.master_id == 0) {
        applied_volts_[d] = LimitWindingVoltage(
            d, md, TorqueCurrentVolts(d, md, torque_demand_a_[d]));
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
