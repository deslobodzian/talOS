#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

#include "feedback.h"
#include "gateway.h"

namespace talos::hardware {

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
// offset_rot) * sign, raw yaw 0). SimBackend starts every sensor there and
// testing::SimHardware alike.
inline double SimSensorStartRot(const SensorConfig& sensor) {
  return sensor.kind == SensorKind::kPigeon2 && sensor.inverted
             ? -sensor.offset_rot
             : sensor.offset_rot;
}
// The position SimBackend starts a motor at: on a remote CANcoder, that
// CANcoder's start over the motor's ratio (SensorToMechanism); on its rotor,
// 0. testing::SimHardware starts it alike.
inline double SimMotorStartRot(const Config& config, const MotorConfig& motor) {
  if (motor.feedback != Feedback::kRemoteCANcoder) return 0.0;
  for (const auto& sensor : config.sensors) {
    if (sensor.id == motor.feedback_sensor_id) {
      return SimSensorStartRot(sensor) / SensorToMechanism(motor);
    }
  }
  return 0.0;
}
// What both simulated backends, the ideal SimBackend and the physics-backed
// sim::PhysicsSimBackend, do alike with what the gateway hands them: latch
// the motor requests, keep each digital and PWM output's last request,
// report every apply as succeeded, hand over the device resets
// SimulateDeviceReset queued, and finish a restore at once (or fail every
// restore while SetRestoreFails(true) holds). Each backend reads and clears
// these members in its own Configure, Read, Neutral and
// BeginRestoreAfterReset.
class SimBackendBase : public Backend {
 public:
  bool Apply(std::span<const MotorRequest> commands) override {
    std::copy(commands.begin(), commands.end(), commands_.begin());
    return true;
  }
  std::span<const uint16_t> ApplyFailedDevices() const override { return {}; }
  bool ApplyOutputs(std::span<const DigitalOutputRequest> digital_outputs,
                    std::span<const PwmRequest> pwm_outputs) override {
    for (const auto& d : digital_outputs) {
      digital_outputs_[d.id] = d.value;
    }
    for (const auto& p : pwm_outputs) {
      pwm_outputs_[p.id] = p;
    }
    return true;
  }

  // Fault injection: the next Tick reports the device as reset, and the
  // gateway restores it (BeginRestoreAfterReset, PollRestore). Virtual: the
  // physics backend also restarts the reset motor's reported frame.
  virtual void SimulateDeviceReset(uint16_t id) {
    pending_resets_.push_back(id);
  }
  bool PollDeviceResets(std::vector<uint16_t>& reset_ids) override {
    reset_ids = pending_resets_;
    pending_resets_.clear();
    return !reset_ids.empty();
  }
  RestoreStatus PollRestore() override {
    if (restore_fails_) return RestoreStatus::kFailed;
    restoring_.fill(false);
    return RestoreStatus::kDone;
  }
  void SetRestoreFails(bool fails) { restore_fails_ = fails; }

  bool GetDigitalOutput(uint16_t id) const {
    auto it = digital_outputs_.find(id);
    return it != digital_outputs_.end() ? it->second : false;
  }
  // The request the output last applied; off ({.id = id}) when none has
  // been applied since the last Neutral().
  PwmRequest GetPwm(uint16_t id) const {
    auto it = pwm_outputs_.find(id);
    return it != pwm_outputs_.end() ? it->second : PwmRequest{.id = id};
  }

 protected:
  std::array<MotorRequest, kMaxMotors> commands_{};
  // A motor whose chain a restore reapplies reads invalid while set.
  std::array<bool, kMaxMotors> restoring_{};
  std::vector<uint16_t> pending_resets_;
  bool restore_fails_{false};
  std::unordered_map<uint16_t, bool> digital_outputs_{};
  std::unordered_map<uint16_t, PwmRequest> pwm_outputs_{};
};
// A deterministic ideal-actuator fake for integration tests, not a motor or
// tire physics model. Real hardware always uses the Phoenix backend.
// Velocity, position and motion-magic demands are reached at once and a
// voltage demand is reported as applied; duty-cycle and torque-current
// demands are not modelled (velocity 0, voltage 0): the physics backend
// (sim_physics.h) models them.
class SimBackend final : public SimBackendBase {
 public:
  bool Configure(const Config& config) override {
    config_ = config;
    can_bus_count_ = CanBuses(config_).count;
    pending_resets_.clear();
    restoring_.fill(false);
    commands_.fill(MotorRequest{});
    samples_.fill(MotorSample{});
    previous_time_ = 0;
    motor_sensor_.fill(-1);
    sensor_driver_.fill(-1);
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      samples_[i].position_rot = SimMotorStartRot(config_, config_.motors[i]);
      if (config_.motors[i].feedback == Feedback::kRemoteCANcoder) {
        for (std::size_t s = 0; s < config_.sensors.size(); ++s) {
          const auto& sensor = config_.sensors[s];
          if (sensor.id == config_.motors[i].feedback_sensor_id) {
            if (sensor.kind == SensorKind::kCANcoder) {
              motor_sensor_[i] = static_cast<int>(s);
            }
            break;
          }
        }
      }
    }
    for (std::size_t s = 0; s < config_.sensors.size() && s < kMaxSensors;
         ++s) {
      if (config_.sensors[s].kind != SensorKind::kCANcoder) continue;
      if (const auto driver =
              CANcoderDriver(config_.motors, config_.sensors[s].id)) {
        sensor_driver_[s] = static_cast<int>(*driver);
      }
    }
    return true;
  }
  bool Read(State& state) override {
    ReadPower(state.health, power_);
    ReadSimulatedCanBus(state.health, can_bus_count_);
    const double dt =
        previous_time_
            ? static_cast<double>(state.sample_time_us - previous_time_) * 1e-6
            : 0;
    previous_time_ = state.sample_time_us;
    std::array<bool, kMaxMotors> resolved{};
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      auto& m = samples_[i];
      const auto& r = commands_[i];
      m.id = config_.motors[i].id;
      m.valid = true;
      if (config_.motors[i].master_id != 0) continue;
      resolved[i] = true;
      m.velocity_rps = r.mode == Mode::kVelocity ? r.demand : 0;
      if (r.mode == Mode::kPosition || r.mode == Mode::kMotionMagic)
        m.position_rot = r.demand;
      else
        m.position_rot += m.velocity_rps * dt;
      m.voltage = IdealAppliedVoltage(r);
    }
    // Resolve current samples, not last tick's samples, even when a follower
    // precedes its master in the configuration.
    for (std::size_t pass = 0; pass < config_.motors.size(); ++pass) {
      bool progress = false;
      for (std::size_t i = 0; i < config_.motors.size(); ++i) {
        if (resolved[i]) continue;
        const auto& cfg = config_.motors[i];
        for (std::size_t j = 0; j < config_.motors.size(); ++j) {
          if (config_.motors[j].id != cfg.master_id || !resolved[j]) continue;
          if (commands_[i].mode == Mode::kNeutral) {
            samples_[i].velocity_rps = 0;
            samples_[i].voltage = 0;
          } else {
            FollowMasterSample(cfg, samples_[j], samples_[i]);
          }
          resolved[i] = true;
          progress = true;
          break;
        }
      }
      if (!progress) break;
    }
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (!resolved[i]) {
        samples_[i].velocity_rps = 0.0;
        samples_[i].voltage = 0.0;
      }
      // Placeholder effort current and constant ambient; not electrical or
      // thermal models. The ideal backend only models explicit voltage.
      samples_[i].temperature_c = 25.0;
      samples_[i].supply_current_a = std::abs(samples_[i].voltage) / 12.0 *
                                     config_.motors[i].supply_limit_a;
      state.motors[i] = samples_[i];
      // A motor whose CANcoder another motor turns, a follower on its
      // master's or on its own, reports that CANcoder's one reading over
      // its own ratio, neutral or not, as a TalonFX on a RemoteCANcoder does.
      if (const int s = motor_sensor_[i]; s >= 0 && !ReadsOwnPosition(i)) {
        const Reading reading = CANcoderReading(static_cast<std::size_t>(s));
        const double ratio = SensorToMechanism(config_.motors[i]);
        state.motors[i].position_rot = reading.position_rot / ratio;
        state.motors[i].velocity_rps = reading.velocity_rps / ratio;
      }
      if (restoring_[i]) MarkInvalid(state.motors[i]);
    }
    for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
      const auto& sensor = config_.sensors[i];
      state.sensors[i] = {sensor.id, true, 0, 0};
      if (sensor.kind == SensorKind::kPigeon2) {
        state.sensors[i].position_rot = SimSensorStartRot(sensor);
        continue;  // The ideal fake has no chassis motion.
      }
      if (sensor_driver_[i] >= 0) {
        // Absolute on the sensor shaft, as the RoboRIO reports a CANcoder;
        // the motors' own mechanism positions stay continuous.
        const Reading reading = CANcoderReading(i);
        state.sensors[i].position_rot =
            CANcoderAbsoluteRot(reading.position_rot);
        state.sensors[i].velocity_rps = reading.velocity_rps;
      } else {
        state.sensors[i].position_rot =
            CANcoderAbsoluteRot(SimSensorStartRot(sensor));
      }
    }
    for (std::size_t i = 0; i < config_.digital_inputs.size(); ++i) {
      const auto id = config_.digital_inputs[i].id;
      state.digital_inputs[i] = {id, true, digital_inputs_[id]};
    }
    for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i) {
      const auto id = config_.digital_outputs[i].id;
      state.digital_outputs[i] = {id, true, digital_outputs_[id]};
    }
    for (std::size_t i = 0; i < config_.analog_inputs.size(); ++i) {
      const auto id = config_.analog_inputs[i].id;
      state.analog_inputs[i] = {id, true, analog_inputs_[id], 0};
    }
    for (std::size_t i = 0; i < config_.encoders.size(); ++i) {
      const auto id = config_.encoders[i].id;
      const auto& enc = encoders_[id];
      state.encoders[i] = {id, true, enc.position_rot, enc.velocity_rps, 0};
    }
    for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i) {
      const auto id = config_.pwm_outputs[i].id;
      state.pwm_outputs[i] = PwmSampleOf(GetPwm(id));
    }
    return AnyFeedbackValid(state);
  }
  // Safe-state policy: every output type turns off on disable, command
  // timeout, and failure. The gateway invokes this Neutral() identically for
  // all three transitions, so they share one safe state: motors fall back to
  // kNeutral with zero demand, PWM outputs send no pulse (PwmMode::kOff), and
  // digital outputs go to false (de-energized). Nothing holds its last demand
  // and nothing takes a configured value — DigitalOutputConfig/PwmConfig
  // carry no safe-state field. Clearing the maps reads back as off: a missing
  // digital entry reports false and a missing PWM entry reports off.
  void Neutral() override {
    commands_ = {};
    digital_outputs_ = {};
    pwm_outputs_ = {};
  }

  // Reset handling (SimulateDeviceReset): the gateway restores
  // configuration and drops obsolete demand. Restore clears latched commands
  // without zeroing mechanism positions (documented ideal-fake limit:
  // positions re-acquire from the next command, they are not re-measured
  // from hardware). The restored chain reads invalid until a PollRestore that
  // succeeds (RestoredWith), as on the robot; SetRestoreFails(true) fails
  // every restore until cleared.
  void BeginRestoreAfterReset(std::span<const uint16_t> ids) override {
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (std::find(ids.begin(), ids.end(), config_.motors[i].id) != ids.end())
        commands_[i] = MotorRequest{};
      if (RestoredWith(config_.motors, i, ids)) restoring_[i] = true;
    }
  }
  // Position demands teleport, so a step says nothing about a reset.
  bool PositionsArePhysical() const override { return false; }
  void SetPowerHealth(double battery_v, bool brownout) {
    power_ = {true, battery_v,
              SimBrownout(brownout, battery_v, kSimBrownoutVoltageV)};
  }

  void SetDigitalInput(uint16_t id, bool value) { digital_inputs_[id] = value; }
  void SetAnalogInput(uint16_t id, double voltage) {
    analog_inputs_[id] = voltage;
  }
  void SetEncoder(uint16_t id, double position_rot, double velocity_rps) {
    encoders_[id] = {position_rot, velocity_rps};
  }

 private:
  // Motor i's master's index, or i for an independent motor (config refuses
  // follower chains).
  std::size_t MechanismOf(std::size_t i) const {
    const uint16_t master_id = config_.motors[i].master_id;
    if (master_id == 0) return i;
    for (std::size_t j = 0; j < config_.motors.size(); ++j) {
      if (config_.motors[j].id == master_id) return j;
    }
    return i;
  }
  // Whether motor i's own sample is its position: rotor feedback, or the
  // remote CANcoder it turns itself (CANcoderDriver) as an independent motor.
  bool ReadsOwnPosition(std::size_t i) const {
    const int s = motor_sensor_[i];
    return s < 0 ||
           (sensor_driver_[s] == static_cast<int>(i) && MechanismOf(i) == i);
  }
  // A CANcoder's continuous reading: sensor-shaft rotations and rps.
  struct Reading {
    double position_rot{};
    double velocity_rps{};
  };
  // From its driver (CANcoderDriver). An independent driver's position is
  // the reading over its ratio: Configure starts it at offset_rot / ratio and
  // the ideal fake models no inversion. A CANcoder only followers read turns
  // with their master's mechanism: that master's travel from its own
  // feedback's zero, in the physical direction (its own `inverted`, or its
  // CANcoder's), times the driver's ratio, in the CANcoder's own direction
  // with its own offset, as PhysicsSimBackend turns it.
  Reading CANcoderReading(std::size_t s) const {
    const auto driver = static_cast<std::size_t>(sensor_driver_[s]);
    const double ratio = SensorToMechanism(config_.motors[driver]);
    const std::size_t root = MechanismOf(driver);
    if (root == driver) {
      return {samples_[driver].position_rot * ratio,
              samples_[driver].velocity_rps * ratio};
    }
    const auto& root_config = config_.motors[root];
    bool root_inverted = root_config.inverted;
    double root_offset_rot = 0.0;
    if (const int rs = motor_sensor_[root]; rs >= 0) {
      root_inverted = config_.sensors[rs].inverted;
      root_offset_rot =
          config_.sensors[rs].offset_rot / SensorToMechanism(root_config);
    }
    const auto& sensor = config_.sensors[s];
    const double sign =
        (root_inverted ? -1.0 : 1.0) * (sensor.inverted ? -1.0 : 1.0);
    return {sign * (samples_[root].position_rot - root_offset_rot) * ratio +
                sensor.offset_rot,
            sign * samples_[root].velocity_rps * ratio};
  }
  struct SimEncoder {
    double position_rot{};
    double velocity_rps{};
  };
  Config config_;
  std::size_t can_bus_count_{};
  SimPower power_{true, kSimRestingSupplyV, false};
  uint64_t previous_time_{};
  std::array<MotorSample, kMaxMotors> samples_{};
  // Each motor's remote CANcoder, as an index into config_.sensors, and each
  // CANcoder's CANcoderDriver, as an index into config_.motors; -1 for none.
  std::array<int, kMaxMotors> motor_sensor_{};
  std::array<int, kMaxSensors> sensor_driver_{};
  std::unordered_map<uint16_t, bool> digital_inputs_{};
  std::unordered_map<uint16_t, double> analog_inputs_{};
  std::unordered_map<uint16_t, SimEncoder> encoders_{};
};
}  // namespace talos::hardware
