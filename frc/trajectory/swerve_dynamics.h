#pragma once

// Canonical 2D rigid-body swerve dynamic model sharing electrical DC motor,
// winding voltage limiter, and quasi-static weight-transfer equations with
// `talOS/hardware/sim_physics.h` via `talOS/dynamics/dc_motor_model.h` for
// 1:1 simulation-to-real parity.
//
// Depends within talOS/ only on talOS/dynamics and talOS/geometry (and Eigen
// via geometry) plus the C++ standard library. All runtime queries are
// noexcept and perform zero heap allocations.

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "talOS/dynamics/dc_motor_model.h"

namespace frc::trajectory {

// Drive motor electrical/mechanical specification and current/voltage limits,
// delegating electrical constants to `talos::dynamics::DcMotorSpec`.
struct DriveMotorSpec {
  double free_speed_rps_at_12v = 100.0;
  double stall_current_a_at_12v = 366.0;
  double free_current_a_at_12v = 2.0;
  double stall_torque_nm_at_12v = 7.09;
  double gear_ratio = 6.75;      // rotor rev per wheel rev
  double stator_limit_a = 80.0;  // <= 0 disables stator current limit
  double supply_limit_a = 40.0;  // <= 0 disables supply current limit
  double max_voltage_v = 12.0;   // <= 0 defaults to 12.0 V
  double max_wheel_rps = 0.0;    // <= 0 means electrical free speed only

  static DriveMotorSpec KrakenX60(double gear_ratio = 6.75,
                                  double stator_limit_a = 80.0,
                                  double supply_limit_a = 40.0,
                                  double max_voltage_v = 12.0,
                                  double max_wheel_rps = 0.0) noexcept;
  static DriveMotorSpec KrakenX60Foc(double gear_ratio = 6.75,
                                     double stator_limit_a = 80.0,
                                     double supply_limit_a = 40.0,
                                     double max_voltage_v = 12.0,
                                     double max_wheel_rps = 0.0) noexcept;
  static DriveMotorSpec KrakenX44(double gear_ratio = 6.75,
                                  double stator_limit_a = 80.0,
                                  double supply_limit_a = 40.0,
                                  double max_voltage_v = 12.0,
                                  double max_wheel_rps = 0.0) noexcept;
  static DriveMotorSpec KrakenX44Foc(double gear_ratio = 6.75,
                                     double stator_limit_a = 80.0,
                                     double supply_limit_a = 40.0,
                                     double max_voltage_v = 12.0,
                                     double max_wheel_rps = 0.0) noexcept;
  static DriveMotorSpec Falcon500(double gear_ratio = 6.75,
                                  double stator_limit_a = 80.0,
                                  double supply_limit_a = 40.0,
                                  double max_voltage_v = 12.0,
                                  double max_wheel_rps = 0.0) noexcept;

  talos::dynamics::DcMotorSpec dc_spec() const noexcept {
    return {free_speed_rps_at_12v, stall_current_a_at_12v,
            free_current_a_at_12v, stall_torque_nm_at_12v};
  }
  double resistance_ohm() const noexcept { return dc_spec().resistance_ohm(); }
  double back_emf_v_per_rps() const noexcept {
    return dc_spec().back_emf_v_per_rps();
  }
  double torque_constant_nm_per_a() const noexcept {
    return dc_spec().torque_constant_nm_per_a();
  }
  double no_load_damping_nm_per_radps() const noexcept {
    return dc_spec().no_load_damping_nm_per_radps();
  }
};

// Swerve module mounting offset in robot body frame (x forward, y left) and
// effective wheel radius.
struct SwerveModuleLayout {
  double x_m = 0.0;
  double y_m = 0.0;
  double wheel_radius_m = 0.0508;
};

// Battery internal-resistance sag and brownout specification, matching
// `talOS/hardware/sim_physics.h::BatteryModel`, plus optional non-drive
// mechanism current headroom (`non_drive_current_a`) reserved for concurrent
// superstructure loads (e.g. shooter/intake spinup during auto).
struct BatterySpec {
  double nominal_voltage_v = 12.6;
  double internal_resistance_ohm = 0.018;
  double base_current_a = 4.0;
  double brownout_voltage_v = 6.75;
  double non_drive_current_a = 0.0;

  double total_non_drive_current_a() const noexcept {
    const double base = (std::isfinite(base_current_a) && base_current_a > 0.0)
                            ? base_current_a
                            : 0.0;
    const double mech =
        (std::isfinite(non_drive_current_a) && non_drive_current_a > 0.0)
            ? non_drive_current_a
            : 0.0;
    return base + mech;
  }
};

// Longitudinal wheel ground-force bounds [min_n, max_n] at a wheel speed and
// bus voltage.
struct WheelForceBounds {
  double min_n = 0.0;
  double max_n = 0.0;
};

// 2D wheel ground contact force in robot body frame (Newtons).
struct WheelForce2D {
  double fx_n = 0.0;
  double fy_n = 0.0;
};

// Planar chassis acceleration in field or body frame.
struct ChassisAccel {
  double ax_mps2 = 0.0;
  double ay_mps2 = 0.0;
  double alpha_radps2 = 0.0;
};

// Exact closed-form Euclidean projection of 2D force vector `(fx_n, fy_n)` onto
// the convex intersection of the tire friction disk and motor longitudinal
// force strip:
//   C = { f in R^2 : ||f||_2 <= max_radius_n,
//                    min_long_n <= u^T f <= max_long_n }
// where `u = (ux, uy)` is the wheel's longitudinal rolling unit direction.
// If `max_radius_n` is +inf, projects onto the strip alone. If the intersection
// is empty (`min_long_n > max_radius_n` or `max_long_n < -max_radius_n`),
// returns the closest point on the disk to the strip. Strictly closed-form,
// 0 heap allocations, noexcept.
WheelForce2D ProjectDiskIntersectStrip(double fx_n, double fy_n, double ux,
                                       double uy, double max_radius_n,
                                       double min_long_n,
                                       double max_long_n) noexcept;

// First-order low-pass open-circuit battery voltage estimator.
// Reconstructs open-circuit voltage V_oc = V_meas + I_total * R_int and
// low-pass filters it with time constant `tau_s` (clamped to
// [brownout_voltage_v + 0.5, nominal_voltage_v + 1.0]) so instantaneous
// drive-current sag never creates a destabilizing positive feedback loop when
// fed into MPCC. Strictly 0 heap allocations, noexcept.
class BatteryVoltageEstimator {
 public:
  explicit BatteryVoltageEstimator(const BatterySpec& spec = {},
                                   double tau_s = 2.0) noexcept;

  void reset() noexcept;
  void reset(double initial_v_oc) noexcept;

  // Incorporates a measured bus voltage sample (V), total estimated current
  // draw (A, drive + non-drive), and sample period `dt_s` (s). Non-finite or
  // non-positive voltages or negative `dt_s` leave the estimate unchanged.
  double update(double measured_battery_v, double estimated_total_current_a,
                double dt_s) noexcept;

  double estimated_open_circuit_v() const noexcept { return v_oc_est_; }
  const BatterySpec& spec() const noexcept { return spec_; }
  double tau_s() const noexcept { return tau_s_; }

 private:
  double ClampVoc(double v) const noexcept;

  BatterySpec spec_{};
  double tau_s_ = 2.0;
  double v_oc_est_ = 12.6;
};

struct SwerveDynamicModel {
  static constexpr std::size_t kMaxModules = 4;

  double mass_kg{60.0};
  // <= 0 defaults to mass_kg * mean(x_i^2 + y_i^2), matching sim_physics.h.
  double moment_of_inertia_kg_m2{0.0};
  // <= 0 disables the tire friction circle.
  double traction_coefficient{1.1};
  // Scale in (0, 1] on traction_coefficient (e.g. 0.95 for carpet margin,
  // 1.0 for exact 1:1 sim parity).
  double traction_margin{1.0};
  // Center-of-gravity height above ground (m) for quasi-static load transfer.
  // 0.0 with zero horizontal CG offset reduces to uniform static load m*g/N.
  double cg_height_m{0.0};
  // Optional horizontal CG offset in robot body frame (+x forward, +y left, m)
  // passed to QuasiStaticNormalForces. 0.0 centers the CG at the body origin.
  double cg_offset_x_m{0.0};
  double cg_offset_y_m{0.0};
  // Optional reflected drive-wheel + rotor inertia at the wheel shaft (kg*m^2)
  // per module (J_wheel + gear_ratio^2 * J_rotor). 0.0 disables reflected wheel
  // rotational inertia coupling for backward compatibility.
  double drive_wheel_inertia_kg_m2{0.0};
  // Config-level azimuth steer rate limit (rad/s); preserved for TOML config
  // compatibility (not applied in instantaneous planar force bounds).
  double max_steer_radps{20.0};
  std::size_t module_count{4};
  std::array<SwerveModuleLayout, kMaxModules> modules{{
      {0.30, 0.30, 0.0508},
      {0.30, -0.30, 0.0508},
      {-0.30, 0.30, 0.0508},
      {-0.30, -0.30, 0.0508},
  }};
  DriveMotorSpec drive_motor{};
  BatterySpec battery{};

  // Validates every field (finite, in-range) and verifies the module layout is
  // non-singular, precomputing the exact 3x3 wrench-distribution inverse
  // (A * A^T)^-1 and layout second moments (sum_x2, sum_y2). Throws
  // std::invalid_argument on error.
  void Validate();

  // Effective moment of inertia (explicit when > 0, else mass * mean(r_i^2)).
  double effective_moi_kg_m2() const noexcept;

  // Resting open-circuit minus non-drive load battery voltage (V).
  double resting_supply_voltage_v() const noexcept;

  // Per-module static tire friction circle radius in Newtons (ax = ay = 0), or
  // +inf when traction_coefficient <= 0.
  double max_tire_force_per_module_n() const noexcept;

  // Per-module quasi-static tire friction circle radii in Newtons under body
  // acceleration `(ax_body_mps2, ay_body_mps2)`, scaled by `traction_margin *
  // extra_margin`, conserving exact total weight `sum(N_i) == mass * g` across
  // liftoff and asymmetric layouts. Returns +inf entries when
  // `traction_coefficient <= 0`.
  std::array<double, kMaxModules> max_tire_forces_n(
      double ax_body_mps2 = 0.0, double ay_body_mps2 = 0.0,
      double extra_margin = 1.0) const noexcept;

  // Per-module quasi-static tire friction circle radius in Newtons under body
  // acceleration `(ax_body_mps2, ay_body_mps2)`, scaled by `traction_margin *
  // extra_margin`. Returns +inf when `traction_coefficient <= 0`.
  double max_tire_force_for_module_n(std::size_t module_idx,
                                     double ax_body_mps2 = 0.0,
                                     double ay_body_mps2 = 0.0,
                                     double extra_margin = 1.0) const noexcept;

  // Maximum wheel ground speed (m/s) for module `module_idx` at `supply_v`
  // (<= 0 uses resting battery voltage), respecting `max_wheel_rps`,
  // `max_voltage_v`, and bus voltage. Returns 0.0 for invalid index/params.
  double max_module_speed_mps(std::size_t module_idx,
                              double supply_v = 0.0) const noexcept;

  // Maximum chassis linear speed (m/s) at `supply_v` (<= 0 uses resting
  // battery voltage), respecting `max_wheel_rps`, `max_voltage_v`, and bus
  // voltage.
  double max_linear_speed_mps(double supply_v = 0.0) const noexcept;

  // Maximum chassis angular speed (rad/s) at `supply_v` (<= 0 uses resting
  // battery voltage).
  double max_angular_speed_radps(double supply_v = 0.0) const noexcept;

  // Exact wheel longitudinal ground-force bounds [min_n, max_n] for module
  // `module_idx` at longitudinal wheel speed `wheel_speed_mps` and bus voltage
  // `supply_v` (<= 0 uses resting battery voltage), delegating directly to
  // `talos::dynamics::LimitWindingVoltage`.
  WheelForceBounds WheelLongitudinalForceBounds(std::size_t module_idx,
                                                double wheel_speed_mps,
                                                double supply_v) const noexcept;

  // Supply current drawn from `supply_v` by module `module_idx` producing
  // longitudinal force `f_long_n` at longitudinal ground speed
  // `wheel_speed_mps`.
  double ModuleSupplyCurrent(std::size_t module_idx, double f_long_n,
                             double wheel_speed_mps,
                             double supply_v) const noexcept;

  // Predicted sagged battery bus voltage for per-module longitudinal forces
  // and wheel speeds (including `battery.total_non_drive_current_a()`),
  // capped by `measured_supply_v` when > 0.
  double PredictSupplyVoltageFromWheelForces(
      const std::array<double, kMaxModules>& f_long_n,
      const std::array<double, kMaxModules>& v_long_mps,
      double measured_supply_v = 0.0) const noexcept;

  // Exact minimum-norm body-frame wrench distribution f = A^+ w onto the active
  // modules (using the precomputed `(A * A^T)^-1` when `Validate()` has run,
  // else the equivalent analytical Schur complement). Returns false when the
  // module layout is invalid/singular or any input wrench component is
  // non-finite. 0 heap allocations, noexcept.
  bool DistributeWrenchBody(
      double fx_n, double fy_n, double tau_z_nm,
      std::array<double, kMaxModules>& fx_i_n,
      std::array<double, kMaxModules>& fy_i_n) const noexcept;

  // Returns true iff body-frame acceleration `(ax_b, ay_b, alpha)` at body
  // velocity `(vx_b, vy_b, omega)` satisfies per-module tire friction circles
  // (including `cg_height_m` quasi-static load transfer), motor
  // voltage/stator/supply limits at sagged bus voltage (capped by
  // `measured_supply_v` when > 0), and bus voltage >= brownout_voltage_v.
  bool IsAccelerationFeasibleBody(
      double vx_b, double vy_b, double omega, double ax_b, double ay_b,
      double alpha, double measured_supply_v = 0.0,
      const std::array<double, kMaxModules>* wheel_angles_rad =
          nullptr) const noexcept;

  // Projects field-frame acceleration `(ax_field, ay_field, alpha)` at yaw
  // `yaw_rad` and field velocity `(vx_field, vy_field, omega)` into the
  // feasible dynamic envelope (clamping per-module longitudinal motor force
  // BEFORE the tire friction circle to preserve lateral cornering traction,
  // with quasi-static weight transfer and battery sag iteration). Acts as the
  // identity on every already-feasible acceleration.
  ChassisAccel ProjectAccelerationField(
      double yaw_rad, double vx_field, double vy_field, double omega,
      double ax_field, double ay_field, double alpha,
      double measured_supply_v = 0.0,
      double* out_sagged_supply_v = nullptr) const noexcept;

  // Predicted sagged battery voltage for the given body velocity and
  // acceleration (exact fixed-point under `BatterySpec` and motor power draw).
  double PredictSupplyVoltageBody(
      double vx_b, double vy_b, double omega, double ax_b, double ay_b,
      double alpha, double measured_supply_v = 0.0) const noexcept;

 private:
  void ModuleSecondMoments(double& out_sum_x2,
                           double& out_sum_y2) const noexcept;

  // Precomputed (A * A^T)^-1 and layout second moments populated by Validate().
  Eigen::Matrix3d wrench_gram_inv_ = Eigen::Matrix3d::Zero();
  double sum_x2_ = 0.0;
  double sum_y2_ = 0.0;
  bool has_precomputed_gram_inv_ = false;
};

}  // namespace frc::trajectory
