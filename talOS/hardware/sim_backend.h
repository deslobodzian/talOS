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
// testing::SimHardware's ideal_motors() report it alike.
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
  // gateway restores it (BeginRestoreAfterReset, PollRestore).
  void SimulateDeviceReset(uint16_t id) { pending_resets_.push_back(id); }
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
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (config_.motors[i].feedback == Feedback::kRemoteCANcoder) {
        for (const auto& sensor : config_.sensors) {
          if (sensor.id == config_.motors[i].feedback_sensor_id) {
            samples_[i].position_rot =
                sensor.offset_rot / SensorToMechanism(config_.motors[i]);
            break;
          }
        }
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
      if (restoring_[i]) MarkInvalid(state.motors[i]);
    }
    for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
      const auto& sensor = config_.sensors[i];
      state.sensors[i] = {sensor.id, true, 0, 0};
      if (sensor.kind == SensorKind::kPigeon2) {
        state.sensors[i].position_rot =
            sensor.offset_rot * (sensor.inverted ? -1.0 : 1.0);
        continue;  // The ideal fake has no chassis motion.
      }
      bool linked = false;
      for (std::size_t j = 0; j < config_.motors.size(); ++j) {
        if (config_.motors[j].feedback == Feedback::kRemoteCANcoder &&
            config_.motors[j].feedback_sensor_id == sensor.id) {
          // Absolute on the sensor shaft (mechanism *
          // sensor_to_mechanism_ratio), as the RoboRIO reports a CANcoder; the
          // motor's own mechanism position stays continuous.
          const double sensor_to_mech = SensorToMechanism(config_.motors[j]);
          state.sensors[i].position_rot =
              CANcoderAbsoluteRot(samples_[j].position_rot * sensor_to_mech);
          state.sensors[i].velocity_rps =
              samples_[j].velocity_rps * sensor_to_mech;
          linked = true;
          break;
        }
      }
      if (!linked) {
        state.sensors[i].position_rot = CANcoderAbsoluteRot(sensor.offset_rot);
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
    power_ = {true, battery_v, brownout};
  }

  void SetDigitalInput(uint16_t id, bool value) { digital_inputs_[id] = value; }
  void SetAnalogInput(uint16_t id, double voltage) {
    analog_inputs_[id] = voltage;
  }
  void SetEncoder(uint16_t id, double position_rot, double velocity_rps) {
    encoders_[id] = {position_rot, velocity_rps};
  }

 private:
  static double SensorToMechanism(const MotorConfig& m) {
    return std::isfinite(m.sensor_to_mechanism_ratio) &&
                   m.sensor_to_mechanism_ratio > 0.0
               ? m.sensor_to_mechanism_ratio
               : 1.0;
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
  std::unordered_map<uint16_t, bool> digital_inputs_{};
  std::unordered_map<uint16_t, double> analog_inputs_{};
  std::unordered_map<uint16_t, SimEncoder> encoders_{};
};
}  // namespace talos::hardware
