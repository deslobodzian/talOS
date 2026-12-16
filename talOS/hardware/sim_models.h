#pragma once

// Reusable motor, mechanism, battery, swerve, hard-stop, chassis, and options
// models shared across PhysicsSimBackend and simulation tests.

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <string>

#include "config.h"
#include "messages.h"
#include "sim_backend.h"
#include "sim_world_state.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace talos::hardware::sim {

// Load reflected onto the rotor shaft. Roller/flywheel first; arm/elevator
// gravity loads are future work.
enum class LoadKind : uint8_t { kRoller = 0, kFlywheel };

// One reusable motor/mechanism model.
struct MotorModel {
  static constexpr dynamics::DcMotorSpec kDefaultSpec =
      dynamics::DcMotorSpec::KrakenX60();
  static constexpr double kDefaultTimeConstantS = 0.02;
  static constexpr double kDefaultNominalInertiaKgM2 = 0.002;

  // Rotor free speed at 12 V. Kraken X60 default; matches the PhoenixBackend
  // desktop model so both sims agree on unloaded speed.
  double free_speed_rps_at_12v{kDefaultSpec.free_speed_rps_at_12v};
  // Stall current at 12 V, which sets the winding resistance,
  // R = 12 V / stall current.
  double stall_current_a_at_12v{kDefaultSpec.stall_current_a_at_12v};
  // Free (no-load) stator current at 12 V, which sets the back-EMF constant,
  // k_e = (12 V - free current * R) / free speed.
  double free_current_a_at_12v{kDefaultSpec.free_current_a_at_12v};
  // Stall torque at 12 V, which sets the torque constant,
  // k_t = stall_torque_nm_at_12v / stall_current_a_at_12v.
  double stall_torque_nm_at_12v{kDefaultSpec.stall_torque_nm_at_12v};
  // First-order lag at nominal_inertia_kg_m2.
  double time_constant_s{kDefaultTimeConstantS};
  double nominal_inertia_kg_m2{kDefaultNominalInertiaKgM2};
  // Extra viscous damping in V per rotor rps, beyond the back-EMF slope.
  double viscous_friction_vs_per_rps{0.0};
  // Deadband: a standing-still rotor will not break away while |volts| is
  // below this. Kept at 0 by default so small signals stay observable.
  double static_friction_v{0.0};

  dynamics::DcMotorSpec dc_spec() const {
    return {free_speed_rps_at_12v, stall_current_a_at_12v,
            free_current_a_at_12v, stall_torque_nm_at_12v};
  }
  double resistance_ohm() const { return dc_spec().resistance_ohm(); }
  double back_emf_v_per_rps() const { return dc_spec().back_emf_v_per_rps(); }
  double back_emf_v_per_radps() const {
    return dc_spec().back_emf_v_per_radps();
  }
  double torque_constant_nm_per_a() const {
    return dc_spec().torque_constant_nm_per_a();
  }
  // No-load internal viscous damping on the rotor shaft (N*m / (rad/s)),
  // chosen so 12 V unloaded steady state matches free_speed_rps_at_12v and
  // free_current_a_at_12v exactly.
  double no_load_damping_nm_per_radps() const {
    return dc_spec().no_load_damping_nm_per_radps();
  }
};

// The published 12 V free speed, stall current, free current, and stall torque
// of each motor type (shared via talOS/dynamics/dc_motor_model.h):
//   Kraken X60:     6000 rpm, 366 A stall, 2.0 A free, 7.09 N*m stall
//   Kraken X60 FOC: 5800 rpm, 483 A stall, 2.0 A free, 9.37 N*m stall
//   Kraken X44:     7530 rpm, 275 A stall, 2.0 A free, 4.05 N*m stall
//   Kraken X44 FOC: 7368 rpm, 329 A stall, 3.0 A free, 5.01 N*m stall
//   Falcon 500:     6380 rpm, 257 A stall, 1.5 A free, 4.69 N*m stall
MotorModel MotorModelFor(MotorType type, bool foc = false);
inline MotorModel MotorModelFor(const MotorConfig& cfg) {
  return MotorModelFor(cfg.motor_type.value, cfg.foc);
}

struct MechanismModel {
  static constexpr double kDefaultInertiaKgM2 = 0.005;

  // Rotor revolutions per mechanism revolution, normally
  // rotor_to_sensor_ratio * sensor_to_mechanism_ratio from MotorConfig.
  double gear_ratio{1.0};
  // Reflected load inertia at the mechanism shaft.
  double inertia_kg_m2{kDefaultInertiaKgM2};
  LoadKind load{LoadKind::kRoller};
  // From MotorConfig::brake: brake stops quickly, coast rolls on.
  bool brake{true};
};

struct PhysicsOptions {
  static constexpr double kDefaultWheelRadiusM = 0.0508;
  double start_x_m{0.0};
  double start_y_m{0.0};
  double start_yaw_rad{0.0};
  // Nominal wheel radius in meters. Non-positive or non-finite values fall
  // back to kDefaultWheelRadiusM.
  double wheel_radius_m{kDefaultWheelRadiusM};
  double wheel_radius_error_frac{0.0};
  // Deterministic traction simplification: both acceleration and braking
  // only reduce ground travel; wheel odometry over-reports either way.
  double wheel_slip_gain{0.0};
  double gyro_drift_radps{0.0};
};

// Single deterministic integration step (rotor side). Returns the new state.
// `powered` is false for commanded neutral: the rotor decays per brake/coast
// instead of tracking a voltage.
AxisState StepAxis(const MotorModel& motor, const MechanismModel& mech,
                   const AxisState& state, double volts, bool powered,
                   double supply_v, double dt_s);

inline double GravityVoltage(const Gains& gains, double mech_pos) {
  constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
  return gains.g * (gains.gravity_type == GravityType::kArmCosine
                        ? std::cos(mech_pos * kTwoPiRad)
                        : 1.0);
}

// Emulated controller voltage. Closed-loop modes run a P+FF loop on
// the configured gain slot and clamp to the motor's voltage ceiling, so
// missing gains honestly produce ~0 V. Returns false for commanded neutral
// (unpowered); otherwise writes volts. Torque current needs the rotor's
// speed and motor type, so PhysicsSimBackend computes it
// (TorqueCurrentVolts); here it returns false.
bool DriveVoltage(const MotorRequest& req, const MotorConfig& cfg,
                  double mech_pos, double mech_vel, double supply_v,
                  double& volts_out);

// A home switch the mechanism closes: the RoboRIO digital input named
// `input` is closed while the motor named `motor` is at `closed_at_rot` or
// beyond it, below it (`closed_above` false) or above it (true). The
// position is the one the motor reports, in mechanism rotations of its own
// hardware frame (before any node's rezero), taken from the physical axis
// whether or not the motor's feedback is valid. The boundary is exact and
// has no hysteresis. A closed switch reads `closed_reads` (false: normally
// open to ground behind the RoboRIO's pull-up, as PositionMechanism's
// limit_switch_closed_reads defaults), an open one the opposite. The switch
// only reports: it stops nothing.
struct HomeSwitch {
  std::string input;
  std::string motor;
  double closed_at_rot{};
  bool closed_above{false};
  bool closed_reads{false};
};

// One swerve module's drive/steer motor names and robot-frame coordinates
// (+x forward, +y left, meters). Bound by motor name so it survives every
// later Configure(), including a config pushed by the bridge.
struct SwerveModuleSpec {
  std::string drive;
  std::string steer;
  double x_m{};
  double y_m{};
};

// Mechanical end-of-travel hard stops for a named master motor, in mechanism
// rotations of its own hardware frame (before any node's rezero), matching
// HomeSwitch. Enforced even when MotorConfig::soft_limits is false (as
// required for rezero-frame mechanisms): clamps position into [min_rot,
// max_rot] and zeroes velocity when driven into a stop (for the master and
// every follower in its chain), so back-EMF drops to 0 and stator current rises
// while motion away from the stop stays free. Bound by motor name so it
// survives every later Configure().
struct HardStop {
  std::string motor;
  std::optional<double> min_rot;
  std::optional<double> max_rot;
};

// Battery internal-resistance sag and automatic brownout model.
// Default values (internal_resistance_ohm == 0, nominal_voltage_v == 12.8,
// brownout_disables_outputs == false) preserve bit-for-bit legacy resting
// supply behavior.
struct BatteryModel {
  static constexpr double kMaxSupplyVoltageV = 16.0;
  static constexpr double kDefaultBrownoutRecoveryMarginV = 0.75;

  double nominal_voltage_v{kSimRestingSupplyV};
  double internal_resistance_ohm{0.0};
  double base_current_a{0.0};
  double brownout_voltage_v{kSimBrownoutVoltageV};
  // When true, latches brownout once supply_v < brownout_voltage_v and
  // neutralizes motors, DIO, and PWM until supply_v >=
  // brownout_recovery_voltage_v (REQ-DEV-55).
  bool brownout_disables_outputs{false};
  // <= brownout_voltage_v or non-finite defaults to
  // brownout_voltage_v + kDefaultBrownoutRecoveryMarginV in SetBatteryModel.
  double brownout_recovery_voltage_v{0.0};
};

// Coupled 2D rigid-body chassis mass and wheel traction model for swerve.
// Survives every Configure().
struct ChassisDynamics {
  double mass_kg{
      0.0};  // > 0 activates dynamic chassis; <= 0 keeps legacy kinematics
  double moment_of_inertia_kg_m2{
      0.0};  // <= 0 defaults to mass_kg * mean(x_i^2 + y_i^2)
  double traction_coefficient{
      0.0};  // <= 0 means infinite traction (mass-only limit)
  double cg_height_m{
      0.0};  // > 0 activates quasi-static weight transfer under acceleration
};

// Mechanism inertia and friction parameters for rigid-body rotor ODE on a
// named master motor and its follower chain. Bound by motor name so it
// survives every later Configure(), including a config pushed by the bridge.
struct MechanismSpec {
  std::string motor;
  double inertia_kg_m2{
      0.0};  // > 0 activates rigid-body ODE on this master motor
  LoadKind load{LoadKind::kRoller};
  double viscous_damping_nm_per_radps{0.0};
  double static_friction_nm{0.0};
};

}  // namespace talos::hardware::sim
