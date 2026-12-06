#pragma once

// Canonical 2D rigid-body swerve dynamic model matching
// `talOS/hardware/sim_physics.h` (`MotorModel`, `LimitWindingVoltageAt`,
// `StepChassisDynamic`, `BatteryModel`) equation-for-equation for 1:1
// simulation-to-real parity.
//
// Depends within talOS/ only on talOS/geometry (and Eigen via geometry) plus
// the C++ standard library. All runtime queries are noexcept and perform
// zero heap allocations.

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <numbers>

namespace talos::trajectory {

// Drive motor electrical/mechanical specification and current/voltage limits,
// matching `talOS/hardware/sim_physics.h` (`MotorModel` and `MotorConfig`).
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
  static DriveMotorSpec KrakenX44(double gear_ratio = 6.75,
                                  double stator_limit_a = 80.0,
                                  double supply_limit_a = 40.0,
                                  double max_voltage_v = 12.0,
                                  double max_wheel_rps = 0.0) noexcept;
  static DriveMotorSpec Falcon500(double gear_ratio = 6.75,
                                  double stator_limit_a = 80.0,
                                  double supply_limit_a = 40.0,
                                  double max_voltage_v = 12.0,
                                  double max_wheel_rps = 0.0) noexcept;

  double resistance_ohm() const noexcept {
    return 12.0 / stall_current_a_at_12v;
  }
  double back_emf_v_per_rps() const noexcept {
    return (12.0 - free_current_a_at_12v * resistance_ohm()) /
           free_speed_rps_at_12v;
  }
  double torque_constant_nm_per_a() const noexcept {
    return stall_torque_nm_at_12v / stall_current_a_at_12v;
  }
  double no_load_damping_nm_per_radps() const noexcept {
    constexpr double kTau = 2.0 * std::numbers::pi;
    return torque_constant_nm_per_a() * free_current_a_at_12v /
           (kTau * free_speed_rps_at_12v);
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
// `talOS/hardware/sim_physics.h::BatteryModel`.
struct BatterySpec {
  double nominal_voltage_v = 12.6;
  double internal_resistance_ohm = 0.018;
  double base_current_a = 4.0;
  double brownout_voltage_v = 6.75;
};

// Longitudinal wheel ground-force bounds [min_n, max_n] at a wheel speed and
// bus voltage.
struct WheelForceBounds {
  double min_n = 0.0;
  double max_n = 0.0;
};

// Planar chassis acceleration in field or body frame.
struct ChassisAccel {
  double ax_mps2 = 0.0;
  double ay_mps2 = 0.0;
  double alpha_radps2 = 0.0;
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
  // (A * A^T)^-1 so A * A^+ = I. Throws std::invalid_argument on error.
  void Validate();

  // Effective moment of inertia (explicit when > 0, else mass * mean(r_i^2)).
  double effective_moi_kg_m2() const noexcept;

  // Per-module tire friction circle radius in Newtons, or +inf when
  // traction_coefficient <= 0.
  double max_tire_force_per_module_n() const noexcept;

  // Maximum chassis linear speed (m/s) at `supply_v` (<= 0 uses resting
  // battery voltage), respecting `max_wheel_rps`, `max_voltage_v`, and bus
  // voltage.
  double max_linear_speed_mps(double supply_v = 0.0) const noexcept;

  // Maximum chassis angular speed (rad/s) at `supply_v` (<= 0 uses resting
  // battery voltage).
  double max_angular_speed_radps(double supply_v = 0.0) const noexcept;

  // Exact wheel longitudinal ground-force bounds [min_n, max_n] for module
  // `module_idx` at longitudinal wheel speed `wheel_speed_mps` and bus voltage
  // `supply_v` (<= 0 uses resting battery voltage), matching
  // `sim_physics.h::LimitWindingVoltageAt`.
  WheelForceBounds WheelLongitudinalForceBounds(std::size_t module_idx,
                                                double wheel_speed_mps,
                                                double supply_v) const noexcept;

  // Returns true iff body-frame acceleration `(ax_b, ay_b, alpha)` at body
  // velocity `(vx_b, vy_b, omega)` satisfies per-module tire friction circles,
  // motor voltage/stator/supply limits at sagged bus voltage (capped by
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
  // with battery sag iteration when internal_resistance_ohm > 0). Acts as the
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
  // Precomputed (A * A^T)^-1 populated by Validate().
  Eigen::Matrix3d wrench_gram_inv_ = Eigen::Matrix3d::Zero();
  bool has_precomputed_gram_inv_ = false;
};

}  // namespace talos::trajectory
