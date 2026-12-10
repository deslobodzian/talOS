#pragma once

// The gateway's rules for an invalid feedback sample and for total feedback
// loss. The gateway, testing::SimHardware and the simulated backends call
// these, so a node test and a simulated gateway see what the robot reports
// for the same condition.

// Relative, as in the rest of the gateway: the RoboRIO's GradleRIO build
// compiles the gateway with talOS/, not the repository root, on its path.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

#include "messages.h"

namespace talos::hardware {

// PhoenixBackend::Read reports a motor's temperature as 0 once its signal is
// this old (Fresh(temperature, 500_ms), controller_processor/rio/src/main/
// cpp/PhoenixBackend.cpp). testing::SimHardware and PhysicsSimBackend
// age a device that stopped answering by it.
inline constexpr uint64_t kTemperatureMaxAgeUs = 500'000;
// Baseline diagnostic freshness bound (50 ms = 2.5 periods at the 50 Hz
// diagnostic rate cap). PhoenixBackend::Read scales this with status_hz via
// DiagnosticMaxAgeUs so valid slow buses (< 50 Hz) do not clear limit/limiter
// bits or zero effort every period.
inline constexpr uint64_t kFaultFieldMaxAgeUs = 50'000;

// Maximum age for motor diagnostic signals (FaultField, MotorVoltage,
// StatorCurrent, SupplyCurrent), which PhoenixBackend requests at
// min(status_hz, 50.0) Hz: 50 ms at status_hz >= 50 Hz, scaling to 2.5
// diagnostic periods for slower valid rates (8..50 Hz, staying strictly below
// the 4-period command_timeout_us floor).
inline uint64_t DiagnosticMaxAgeUs(double status_hz) {
  if (!std::isfinite(status_hz) || status_hz <= 0.0) {
    return kFaultFieldMaxAgeUs;
  }
  const double diag_hz = std::min(status_hz, 50.0);
  const double scaled_us = std::ceil(2'500'000.0 / diag_hz);
  if (!std::isfinite(scaled_us) ||
      scaled_us >= static_cast<double>(std::numeric_limits<uint64_t>::max())) {
    return std::numeric_limits<uint64_t>::max();
  }
  return std::max(kFaultFieldMaxAgeUs, static_cast<uint64_t>(scaled_us));
}

// An invalid motor or CAN-sensor sample: `valid` false and zero in every
// measured field (position, velocity, applied voltage, stator and supply
// current), so no consumer can read a stale measurement as current. Ages,
// temperature and fault flags are left as they are.
inline void MarkInvalid(MotorSample& sample) {
  sample.valid = false;
  sample.position_rot = 0;
  sample.velocity_rps = 0;
  sample.voltage = 0;
  sample.stator_current_a = 0;
  sample.supply_current_a = 0;
}
inline void MarkInvalid(SensorSample& sample) {
  sample.valid = false;
  sample.position_rot = 0;
  sample.velocity_rps = 0;
  sample.pitch_rot = 0;
  sample.roll_rot = 0;
  sample.detected = false;
}

// A CANcoder's absolute position as the RoboRIO reports it: Phoenix 6
// GetAbsolutePosition with AbsoluteSensorDiscontinuityPoint = 0.5 (set for
// every CANcoder by PhoenixBackend), so in [-0.5, 0.5) rotations. A remote
// CANcoder motor's own position is continuous and is not wrapped.
inline double CANcoderAbsoluteRot(double rot) {
  double wrapped = rot - std::floor(rot + 0.5);
  if (wrapped >= 0.5) wrapped -= 1.0;  // rounding at the discontinuity
  return wrapped;
}

// The motor whose motion turns CANcoder `sensor_id` in a simulated backend,
// as an index into `motors`: of the motors whose feedback is that remote
// CANcoder, the first that follows no motor, else the first; nullopt when
// none reads it. A CANcoder has one reading, which the RoboRIO reports for
// every TalonFX on it over that TalonFX's own sensor_to_mechanism_ratio (an
// opposed follower's not negated), so SimBackend and PhysicsSimBackend
// derive it, and the CANcoder's own sample, from this motor alone, whatever
// the manifest order. A follower moves with its master's mechanism, and
// config load refuses follower chains, so when only followers read the
// CANcoder its reading comes from the first one's master, which is the same
// motion for every follower of that master.
inline std::optional<std::size_t> CANcoderDriver(
    std::span<const MotorConfig> motors, uint16_t sensor_id) {
  std::optional<std::size_t> first;
  for (std::size_t i = 0; i < motors.size(); ++i) {
    if (!UsesCANcoder(motors[i].feedback) ||
        motors[i].feedback_sensor_id != sensor_id) {
      continue;
    }
    if (motors[i].master_id == 0) return i;
    if (!first) first = i;
  }
  return first;
}

// Whether any motor or CAN sensor in `state` has a valid sample, or none is
// configured. The gateway and testing::SimHardware ask it of the State they
// publish, after the age bound and their masks; false is total feedback
// loss: kHardwareFault, a new epoch (when it was healthy or a command was in
// force) and every output neutral until a published sample is valid again.
inline bool AnyFeedbackValid(const State& state) {
  if (state.motor_count == 0 && state.sensor_count == 0) return true;
  for (std::size_t i = 0; i < state.motor_count; ++i) {
    if (state.motors[i].valid) return true;
  }
  for (std::size_t i = 0; i < state.sensor_count; ++i) {
    if (state.sensors[i].valid) return true;
  }
  return false;
}

// Whether a restore of `ids` (Backend::BeginRestoreAfterReset) reapplies
// motor `i`, as PhoenixBackend widens it: a listed motor, a motor fed by a
// listed remote CANcoder, and a follower of either. PhoenixBackend::Read
// reports each such motor invalid from that call until PollRestore completes
// its restore (a failed device stays invalid until a later one does);
// SimBackend and PhysicsSimBackend do the same. A CANcoder's own sample stays
// valid while it restores. The gateway masks the whole chain, the CANcoder
// included, either way.
inline bool RestoredWith(std::span<const MotorConfig> motors, std::size_t i,
                         std::span<const uint16_t> ids) {
  const auto listed = [ids](uint16_t id) {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
  };
  const auto reapplied = [&listed](const MotorConfig& m) {
    return listed(m.id) ||
           (UsesCANcoder(m.feedback) && listed(m.feedback_sensor_id));
  };
  if (reapplied(motors[i])) return true;
  // Config refuses follower chains, so a master is never a follower.
  return motors[i].master_id != 0 &&
         std::any_of(motors.begin(), motors.end(), [&](const MotorConfig& m) {
           return m.id == motors[i].master_id && reapplied(m);
         });
}

// The supply both simulated backends report at rest: a charged 12 V
// lead-acid battery's open-circuit voltage, so a healthy simulated robot
// passes a pre-match battery check. SetPowerHealth and the physics backend's
// SetSupplyVoltage override it.
inline constexpr double kSimRestingSupplyV = 12.8;
// The default supply below which a simulated backend reports brownout; the
// physics backend's battery model ([simulation.battery] brownout_voltage_v)
// may set another. The robot reports frc::RobotController::IsBrownedOut()
// (HAL_GetBrownedOut), whose threshold the roboRIO 2 takes from
// SetBrownoutVoltage ("the voltage the roboRIO will brownout and disable
// all outputs", WPILib 2026 RobotController.h); this value is not checked
// against the roboRIO's default.
inline constexpr double kSimBrownoutVoltageV = 6.75;
// The brownout flag both simulated backends report: set explicitly
// (SetPowerHealth), or a supply below the brownout voltage, whatever set it.
// A plain threshold with no hysteresis: the flag clears as soon as the
// supply is back at or above it. The roboRIO's exit condition and its
// disabling of outputs are not modelled.
inline bool SimBrownout(bool explicit_brownout, double supply_v,
                        double brownout_voltage_v) {
  return explicit_brownout || supply_v < brownout_voltage_v;
}
// The power health a simulated backend reports (HealthSample's power fields).
struct SimPower {
  bool valid{};
  double battery_v{};
  bool brownout{};
};
inline void ReadPower(HealthSample& health, const SimPower& power) {
  health.valid = power.valid;
  health.battery_v = power.battery_v;
  health.brownout = power.brownout;
}
// A simulated gateway has no CAN bus to read: the slot the gateway asks for,
// one of `bus_count` (CanBuses of the applied config), reads kSimulated with
// every figure 0.
inline void ReadSimulatedCanBus(HealthSample& health, std::size_t bus_count) {
  if (health.can_bus_index < bus_count) {
    health.can_bus = {.read_state = CanBusReadState::kSimulated};
  }
}
// The State sample of a simulated PWM output: valid, with its pulse's output,
// or 0 while it sends no pulse, as the RoboRIO's PWM::GetSpeed() reads after
// SetDisabled().
inline PwmSample PwmSampleOf(const PwmRequest& request) {
  return {request.id, true,
          request.mode == PwmMode::kPulse ? request.output : 0.0};
}
// The ideal motion of a follower whose request is not neutral (its master's
// mode, ResolveFollowers in gate.h): its master's position, velocity and
// voltage, sign-flipped for oppose_master. SimBackend and
// testing::SimHardware's ideal_motors() report it alike, and both report a
// follower on a remote CANcoder at that CANcoder's reading instead
// (REQ-DEV-47).
inline void FollowMasterSample(const MotorConfig& follower,
                               const MotorSample& master, MotorSample& sample) {
  const double sign = follower.oppose_master ? -1.0 : 1.0;
  sample.position_rot = master.position_rot * sign;
  sample.velocity_rps = master.velocity_rps * sign;
  sample.voltage = master.voltage * sign;
}
// The voltage the ideal SimBackend reports applied by a motor that follows
// none, from the request it applies: a voltage demand as applied, 0 in every
// other mode (not modelled) and while neutral. A follower reports its
// master's (FollowMasterSample). testing::SimHardware reports it alike.
inline double IdealAppliedVoltage(const MotorRequest& request) {
  return request.mode == Mode::kVoltage ? request.demand : 0.0;
}
// CANcoder rotations per mechanism rotation of a motor with remote-CANcoder
// feedback: its sensor_to_mechanism_ratio, 1 when that is not a positive
// finite number. SimBackend turns a CANcoder by its driver's motion times
// the driver's ratio, and reports a motor reading it over its own ratio
// (CANcoderReading); testing::SimHardware's ideal_motors() uses it alike.
inline double SensorToMechanism(const MotorConfig& m) {
  return std::isfinite(m.sensor_to_mechanism_ratio) &&
                 m.sensor_to_mechanism_ratio > 0.0
             ? m.sensor_to_mechanism_ratio
             : 1.0;
}
// The reading a simulated CAN sensor at rest starts at: a CANcoder its
// offset_rot (its magnet at 0; reported wrapped, CANcoderAbsoluteRot), a
// Pigeon2 its mount yaw offset_rot, negated when inverted ((raw yaw +
// offset_rot) * sign, raw yaw 0), a CANrange 0.0 m. SimBackend starts every
// sensor there and testing::SimHardware alike.
inline double SimSensorStartRot(const SensorConfig& sensor) {
  if (sensor.kind == SensorKind::kCANrange) return 0.0;
  return sensor.kind == SensorKind::kPigeon2 && sensor.inverted
             ? -sensor.offset_rot
             : sensor.offset_rot;
}
// The position SimBackend starts a motor at: on a CANcoder feedback mode, that
// CANcoder's start over the motor's ratio (SensorToMechanism); on its rotor,
// 0. testing::SimHardware starts it alike.
inline double SimMotorStartRot(const Config& config, const MotorConfig& motor) {
  if (!UsesCANcoder(motor.feedback)) return 0.0;
  for (const auto& sensor : config.sensors) {
    if (sensor.id == motor.feedback_sensor_id) {
      return SimSensorStartRot(sensor) / SensorToMechanism(motor);
    }
  }
  return 0.0;
}

}  // namespace talos::hardware
