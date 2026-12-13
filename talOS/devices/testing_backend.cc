#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "talOS/devices/testing_internal.h"
#include "talOS/hardware/feedback.h"

namespace talos::testing {
namespace {

using Kind = detail::DeviceKind;

// Neutral decay, first order: brake stops the rotor quickly, coast rolls on;
// friction snaps a nearly-stopped unpowered rotor to standstill. Coast's tau
// and the standstill snap are the Phoenix desktop sim's (PhoenixBackend
// kSimNeutralCoastTauS, kSimNeutralStandstillRps). Brake's 50 ms approximates
// shorted-winding braking of a Kraken X60 (DCMotorSystem at 0 V, ~45 ms).
constexpr double kNeutralBrakeTauS = 0.05;
constexpr double kNeutralCoastTauS = 1.0;
constexpr double kNeutralStandstillRps = 0.01;
constexpr double kUsToS = 1e-6;

template <class Configs, class Map>
void IndexDeviceSlots(const Configs& configs, Map& map) {
  for (std::size_t i = 0; i < configs.size(); ++i) map[configs[i].id] = i;
}

template <class Map, class Array, class Fn>
void WithSlot(const Map& map, std::uint16_t id, Array& arr, Fn&& fn) {
  if (const auto it = map.find(id); it != map.end()) fn(arr[it->second]);
}

}  // namespace

bool TestBackend::Configure(const hardware::Config& config) {
  pending_resets_.clear();
  restoring_.fill(false);
  if (configured_once_) {
    // reboot(): keep scripted/ideal feedback without re-initializing positions;
    // clear only per-boot frame and temperature history (testing.h).
    motor_last_frame_.fill(LastFrame{});
    sensor_last_frame_.fill(LastFrame{});
    motor_has_temp_read_.fill(false);
    motor_temp_read_us_.fill(0);
    Neutral();
    return true;
  }
  configured_once_ = true;
  config_ = config;
  can_bus_count_ = hardware::CanBuses(config_).count;

  motor_connected_.fill(true);
  sensor_connected_.fill(true);
  di_connected_.fill(true);
  do_connected_.fill(true);
  ai_connected_.fill(true);
  enc_connected_.fill(true);
  pwm_connected_.fill(true);
  led_connected_.fill(true);
  master_slot_.fill(-1);

  IndexDeviceSlots(config_.motors, motor_slot_);
  IndexDeviceSlots(config_.sensors, sensor_slot_);
  IndexDeviceSlots(config_.digital_inputs, di_slot_);
  IndexDeviceSlots(config_.digital_outputs, do_slot_);
  IndexDeviceSlots(config_.analog_inputs, ai_slot_);
  IndexDeviceSlots(config_.encoders, enc_slot_);
  IndexDeviceSlots(config_.pwm_outputs, pwm_slot_);
  IndexDeviceSlots(config_.leds, led_slot_);

  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    motors_[i].position =
        hardware::SimMotorStartRot(config_, config_.motors[i]);
    if (config_.motors[i].master_id != 0) {
      if (const auto it = motor_slot_.find(config_.motors[i].master_id);
          it != motor_slot_.end()) {
        master_slot_[i] = static_cast<int>(it->second);
      }
    }
  }
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    const auto& sensor = config_.sensors[i];
    const double start_rot = hardware::SimSensorStartRot(sensor);
    sensors_[i].position = sensor.kind == hardware::SensorKind::kCANcoder
                               ? hardware::CANcoderAbsoluteRot(start_rot)
                               : start_rot;
    if (sensor.kind == hardware::SensorKind::kPigeon2) {
      sensors_[i].pitch_rot = sensor.mount_pitch_rot;
      sensors_[i].roll_rot = sensor.mount_roll_rot;
    }
  }

  // Pre-build remote CANcoder links so ideal ticks allocate nothing.
  const auto cancoder_of =
      [&](const hardware::MotorConfig& motor) -> const hardware::SensorConfig* {
    if (!hardware::UsesCANcoder(motor.feedback)) return nullptr;
    const auto it = sensor_slot_.find(motor.feedback_sensor_id);
    if (it == sensor_slot_.end()) return nullptr;
    const auto& sensor = config_.sensors[it->second];
    return sensor.kind == hardware::SensorKind::kCANcoder ? &sensor : nullptr;
  };
  for (std::size_t s = 0; s < config_.sensors.size(); ++s) {
    const auto& sensor = config_.sensors[s];
    if (sensor.kind != hardware::SensorKind::kCANcoder) continue;
    const auto driver_index =
        hardware::CANcoderDriver(config_.motors, sensor.id);
    if (!driver_index) continue;
    const std::size_t driver_slot = *driver_index;
    const std::size_t turning_slot =
        master_slot_[driver_slot] >= 0
            ? static_cast<std::size_t>(master_slot_[driver_slot])
            : driver_slot;
    RemoteCANcoder link{
        .sensor_slot = s,
        .turning_slot = turning_slot,
        .ratio = hardware::SensorToMechanism(config_.motors[driver_slot]),
    };
    if (turning_slot != driver_slot) {
      const auto& turning = config_.motors[turning_slot];
      const auto* turning_cancoder = cancoder_of(turning);
      const bool turning_inverted = turning_cancoder != nullptr
                                        ? turning_cancoder->inverted
                                        : turning.inverted;
      link.sign =
          (turning_inverted ? -1.0 : 1.0) * (sensor.inverted ? -1.0 : 1.0);
    }
    for (std::size_t m = 0; m < config_.motors.size(); ++m) {
      if (cancoder_of(config_.motors[m]) != &sensor) continue;
      if (m == driver_slot && turning_slot == driver_slot) continue;
      link.readers.push_back(
          {.motor_slot = m,
           .ratio = hardware::SensorToMechanism(config_.motors[m])});
    }
    remote_cancoders_.push_back(std::move(link));
  }

  Neutral();
  return true;
}

void TestBackend::OnReboot() {
  pending_resets_.clear();
  restoring_.fill(false);
  motor_last_frame_.fill(LastFrame{});
  sensor_last_frame_.fill(LastFrame{});
  motor_has_temp_read_.fill(false);
  motor_temp_read_us_.fill(0);
  Neutral();
}

void TestBackend::Neutral() {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    applied_motors_[i] = hardware::MotorRequest{.id = config_.motors[i].id};
  }
  for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i) {
    applied_dos_[i] = false;
  }
  for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i) {
    applied_pwms_[i] = hardware::PwmRequest{.id = config_.pwm_outputs[i].id};
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    applied_leds_[i] = hardware::LedRequest{.id = config_.leds[i].id};
  }
}

bool TestBackend::Apply(std::span<const hardware::MotorRequest> commands) {
  const std::size_t n = std::min(commands.size(), applied_motors_.size());
  for (std::size_t i = 0; i < n; ++i) applied_motors_[i] = commands[i];
  return true;
}

bool TestBackend::ApplyOutputs(
    std::span<const hardware::DigitalOutputRequest> digital_outputs,
    std::span<const hardware::PwmRequest> pwm_outputs,
    std::span<const hardware::LedRequest> leds) {
  for (std::size_t i = 0; i < digital_outputs.size() && i < applied_dos_.size();
       ++i) {
    applied_dos_[i] = digital_outputs[i].value;
  }
  for (std::size_t i = 0; i < pwm_outputs.size() && i < applied_pwms_.size();
       ++i) {
    applied_pwms_[i] = pwm_outputs[i];
  }
  for (std::size_t i = 0; i < leds.size() && i < applied_leds_.size(); ++i) {
    applied_leds_[i] = leds[i];
  }
  return true;
}

bool TestBackend::PollDeviceResets(std::vector<std::uint16_t>& reset_ids) {
  if (pending_resets_.empty()) {
    reset_ids.clear();
    return false;
  }
  reset_ids.swap(pending_resets_);
  pending_resets_.clear();
  return true;
}

void TestBackend::BeginRestoreAfterReset(std::span<const std::uint16_t> ids) {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (std::find(ids.begin(), ids.end(), config_.motors[i].id) != ids.end()) {
      applied_motors_[i] = hardware::MotorRequest{.id = config_.motors[i].id};
    }
    if (hardware::RestoredWith(config_.motors, i, ids)) restoring_[i] = true;
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    if (std::find(ids.begin(), ids.end(), config_.leds[i].id) != ids.end()) {
      applied_leds_[i] = hardware::LedRequest{.id = config_.leds[i].id};
    }
  }
}

hardware::Backend::RestoreStatus TestBackend::PollRestore() {
  restoring_.fill(false);
  return RestoreStatus::kDone;
}

void TestBackend::Reanchor(Kind kind, std::size_t slot) {
  for (auto& link : remote_cancoders_) {
    if (kind == Kind::kMotor ? link.turning_slot == slot
                             : link.sensor_slot == slot) {
      link.anchor_pending = true;
    }
  }
}

void TestBackend::SetMotor(std::uint16_t id, double position_rot,
                           double velocity_rps, std::uint32_t position_age_us,
                           std::uint32_t velocity_age_us, double temperature_c,
                           double supply_current_a, double stator_current_a) {
  const auto it = motor_slot_.find(id);
  if (it == motor_slot_.end()) return;
  MotorAxis& axis = motors_[it->second];
  axis.position = position_rot;
  axis.velocity = velocity_rps;
  axis.position_age_us = position_age_us;
  axis.velocity_age_us = velocity_age_us;
  axis.temperature_c = temperature_c;
  axis.supply_current_a = supply_current_a;
  axis.stator_current_a = stator_current_a;
  Reanchor(Kind::kMotor, it->second);
}

void TestBackend::SetLimitSwitches(std::uint16_t id, std::uint32_t flags) {
  WithSlot(motor_slot_, id, motors_,
           [flags](MotorAxis& a) { a.limit_flags = flags; });
}

void TestBackend::SetDigitalInput(std::uint16_t id, bool value) {
  WithSlot(di_slot_, id, digital_inputs_, [value](bool& v) { v = value; });
}

void TestBackend::SetAnalogInput(std::uint16_t id, double volts) {
  WithSlot(ai_slot_, id, analog_inputs_, [volts](double& v) { v = volts; });
}

void TestBackend::SetEncoder(std::uint16_t id, double position_rot,
                             double velocity_rps) {
  WithSlot(enc_slot_, id, encoders_, [&](Axis& a) {
    a.position = position_rot;
    a.velocity = velocity_rps;
  });
}

void TestBackend::SetCancoder(std::uint16_t id, double position_rot,
                              double velocity_rps,
                              std::uint32_t position_age_us,
                              std::uint32_t velocity_age_us) {
  const auto it = sensor_slot_.find(id);
  if (it == sensor_slot_.end()) return;
  SensorAxis& axis = sensors_[it->second];
  axis.position = hardware::CANcoderAbsoluteRot(position_rot);
  axis.velocity = velocity_rps;
  axis.position_age_us = position_age_us;
  axis.velocity_age_us = velocity_age_us;
  Reanchor(Kind::kCANcoder, it->second);
}

void TestBackend::SetGyro(std::uint16_t id, double yaw_rot, double yaw_rate_rps,
                          std::uint32_t yaw_age_us,
                          std::uint32_t yaw_rate_age_us) {
  WithSlot(sensor_slot_, id, sensors_, [&](SensorAxis& a) {
    a.position = yaw_rot;
    a.velocity = yaw_rate_rps;
    a.position_age_us = yaw_age_us;
    a.velocity_age_us = yaw_rate_age_us;
  });
}

void TestBackend::SetGyroAttitude(std::uint16_t id, double pitch_rot,
                                  double roll_rot) {
  WithSlot(sensor_slot_, id, sensors_, [&](SensorAxis& a) {
    a.pitch_rot = pitch_rot;
    a.roll_rot = roll_rot;
  });
}

void TestBackend::SetCanrange(std::uint16_t id, double distance_m,
                              bool detected, double signal_strength,
                              double std_dev_m) {
  WithSlot(sensor_slot_, id, sensors_, [&](SensorAxis& a) {
    a.position = distance_m;
    a.velocity = signal_strength;
    a.pitch_rot = std_dev_m;
    a.roll_rot = 0.0;
    a.detected = detected;
  });
}

void TestBackend::SetConnected(Kind table_kind, std::uint16_t id,
                               bool connected) {
  const auto set = [id, connected](const auto& slots, auto& flags) {
    WithSlot(slots, id, flags, [connected](bool& f) { f = connected; });
  };
  switch (table_kind) {
    case Kind::kMotor:
      set(motor_slot_, motor_connected_);
      break;
    case Kind::kCANcoder:
    case Kind::kGyro:
    case Kind::kCANrange:
      set(sensor_slot_, sensor_connected_);
      break;
    case Kind::kDigitalInput:
      set(di_slot_, di_connected_);
      break;
    case Kind::kDigitalOutput:
      set(do_slot_, do_connected_);
      break;
    case Kind::kAnalogInput:
      set(ai_slot_, ai_connected_);
      break;
    case Kind::kEncoder:
      set(enc_slot_, enc_connected_);
      break;
    case Kind::kPwm:
      set(pwm_slot_, pwm_connected_);
      break;
    case Kind::kCANdle:
      set(led_slot_, led_connected_);
      break;
  }
}

void TestBackend::SimulateDeviceReset(std::uint16_t id) {
  pending_resets_.push_back(id);
}

hardware::MotorRequest TestBackend::AppliedMotor(std::uint16_t id) const {
  const auto it = motor_slot_.find(id);
  return it != motor_slot_.end() ? applied_motors_[it->second]
                                 : hardware::MotorRequest{.id = id};
}

bool TestBackend::AppliedDigitalOutput(std::uint16_t id) const {
  const auto it = do_slot_.find(id);
  return it != do_slot_.end() ? applied_dos_[it->second] : false;
}

std::optional<double> TestBackend::AppliedPwm(std::uint16_t id) const {
  const auto it = pwm_slot_.find(id);
  if (it == pwm_slot_.end()) return std::nullopt;
  const hardware::PwmRequest& req = applied_pwms_[it->second];
  if (req.mode == hardware::PwmMode::kOff) return std::nullopt;
  return req.output;
}

hardware::LedRequest TestBackend::AppliedLed(std::uint16_t id) const {
  const auto it = led_slot_.find(id);
  return it != led_slot_.end() ? applied_leds_[it->second]
                               : hardware::LedRequest{.id = id};
}

void TestBackend::ApplyIdeal(const hardware::MotorConfig& motor,
                             const hardware::MotorRequest& request, double dt_s,
                             Axis& axis) {
  switch (request.mode) {
    case hardware::Mode::kNeutral: {
      const double tau_s = motor.brake ? kNeutralBrakeTauS : kNeutralCoastTauS;
      axis.velocity *= 1.0 - std::min(1.0, dt_s / tau_s);
      if (std::abs(axis.velocity) < kNeutralStandstillRps) axis.velocity = 0.0;
      axis.position += axis.velocity * dt_s;
      break;
    }
    case hardware::Mode::kVelocity:
    case hardware::Mode::kVelocityTorqueCurrent:
      axis.velocity = request.demand;
      axis.position += request.demand * dt_s;
      break;
    case hardware::Mode::kPosition:
    case hardware::Mode::kMotionMagic:
    case hardware::Mode::kPositionTorqueCurrent:
    case hardware::Mode::kMotionMagicTorqueCurrent:
    case hardware::Mode::kMotionMagicExpo:
    case hardware::Mode::kMotionMagicExpoTorqueCurrent:
      axis.position = request.demand;
      axis.velocity = 0.0;
      break;
    case hardware::Mode::kDutyCycle:
    case hardware::Mode::kVoltage:
    case hardware::Mode::kTorqueCurrent:
      break;  // not modeled: the axis keeps its velocity and position
  }
}

void TestBackend::StepIdealMotors() {
  for (auto& link : remote_cancoders_) {
    if (!link.anchor_pending) continue;
    link.anchor_pending = false;
    link.sensor_rot = sensors_[link.sensor_slot].position;
    link.motor_rot = motors_[link.turning_slot].position;
  }
  const double dt_s = static_cast<double>(config_.period_us) * kUsToS;
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (master_slot_[i] < 0) {
      ApplyIdeal(config_.motors[i], applied_motors_[i], dt_s, motors_[i]);
    }
  }
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (master_slot_[i] < 0) continue;
    if (applied_motors_[i].mode == hardware::Mode::kNeutral) {
      ApplyIdeal(config_.motors[i], applied_motors_[i], dt_s, motors_[i]);
      continue;
    }
    const MotorAxis& master =
        motors_[static_cast<std::size_t>(master_slot_[i])];
    hardware::MotorSample sample{};
    hardware::FollowMasterSample(
        config_.motors[i],
        {.position_rot = master.position, .velocity_rps = master.velocity},
        sample);
    motors_[i].position = sample.position_rot;
    motors_[i].velocity = sample.velocity_rps;
  }
  for (const auto& link : remote_cancoders_) {
    const MotorAxis& turning = motors_[link.turning_slot];
    const double position_rot =
        link.sensor_rot +
        link.sign * (turning.position - link.motor_rot) * link.ratio;
    const double velocity_rps = link.sign * turning.velocity * link.ratio;
    SensorAxis& sensor = sensors_[link.sensor_slot];
    sensor.position = hardware::CANcoderAbsoluteRot(position_rot);
    sensor.velocity = velocity_rps;
    for (const auto& reader : link.readers) {
      MotorAxis& axis = motors_[reader.motor_slot];
      axis.position = position_rot / reader.ratio;
      axis.velocity = velocity_rps / reader.ratio;
    }
  }
}

double TestBackend::AppliedVoltage(std::size_t motor_slot) const {
  const hardware::MotorRequest& request = applied_motors_[motor_slot];
  const int master = master_slot_[motor_slot];
  if (master < 0) return hardware::IdealAppliedVoltage(request);
  if (request.mode == hardware::Mode::kNeutral) return 0.0;
  hardware::MotorSample sample{};
  hardware::FollowMasterSample(
      config_.motors[motor_slot],
      {.voltage = hardware::IdealAppliedVoltage(
           applied_motors_[static_cast<std::size_t>(master)])},
      sample);
  return sample.voltage;
}

TestBackend::LastFrame TestBackend::StoppedFrame(
    const LastFrame& last, std::uint64_t sample_time_us) const {
  constexpr auto kUnknown = std::numeric_limits<std::uint32_t>::max();
  if (!last.valid) {
    return {.position_age_us = kUnknown, .velocity_age_us = kUnknown};
  }
  LastFrame frame = last;
  const std::uint64_t since_us =
      sample_time_us - std::min(sample_time_us, frame.sample_time_us);
  const auto grow = [since_us](std::uint32_t age_us) {
    if (age_us == kUnknown) return kUnknown;
    return static_cast<std::uint32_t>(
        std::min<std::uint64_t>(age_us + since_us, kUnknown));
  };
  frame.position_age_us = grow(frame.position_age_us);
  frame.velocity_age_us = grow(frame.velocity_age_us);
  if (since_us >= hardware::DiagnosticMaxAgeUs(config_.status_hz)) {
    frame.fault_flags &= ~hardware::kMotorNotFaultFlags;
  }
  return frame;
}

bool TestBackend::Read(hardware::State& state) {
  if (ideal_) StepIdealMotors();
  hardware::ReadSimulatedCanBus(state.health, can_bus_count_);

  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const std::uint16_t id = config_.motors[i].id;
    const MotorAxis& axis = motors_[i];
    std::uint32_t pos_age_us = axis.position_age_us;
    std::uint32_t vel_age_us = axis.velocity_age_us;
    std::uint32_t fault_flags = axis.limit_flags;
    double temperature_c = axis.temperature_c;
    if (motor_connected_[i]) {
      motor_has_temp_read_[i] = true;
      motor_temp_read_us_[i] = sim_now_us_;
      motor_last_frame_[i] = {.valid = true,
                              .sample_time_us = state.sample_time_us,
                              .position_age_us = pos_age_us,
                              .velocity_age_us = vel_age_us,
                              .fault_flags = fault_flags};
    } else {
      const LastFrame frame =
          StoppedFrame(motor_last_frame_[i], state.sample_time_us);
      pos_age_us = frame.position_age_us;
      vel_age_us = frame.velocity_age_us;
      fault_flags = frame.fault_flags;
      const std::uint64_t temp_age_us =
          sim_now_us_ - std::min(sim_now_us_, motor_temp_read_us_[i]);
      if (!motor_has_temp_read_[i] ||
          temp_age_us >= hardware::kTemperatureMaxAgeUs) {
        temperature_c = 0.0;
      }
    }
    hardware::MotorSample sample{.id = id,
                                 .valid = true,
                                 .position_rot = axis.position,
                                 .velocity_rps = axis.velocity,
                                 .voltage = AppliedVoltage(i),
                                 .stator_current_a = axis.stator_current_a,
                                 .position_age_us = pos_age_us,
                                 .velocity_age_us = vel_age_us,
                                 .fault_flags = fault_flags,
                                 .temperature_c = temperature_c,
                                 .supply_current_a = axis.supply_current_a};
    if (!motor_connected_[i] || restoring_[i]) hardware::MarkInvalid(sample);
    state.motors[i] = sample;
  }

  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    const std::uint16_t id = config_.sensors[i].id;
    const SensorAxis& axis = sensors_[i];
    std::uint32_t pos_age_us = axis.position_age_us;
    std::uint32_t vel_age_us = axis.velocity_age_us;
    if (sensor_connected_[i]) {
      sensor_last_frame_[i] = {.valid = true,
                               .sample_time_us = state.sample_time_us,
                               .position_age_us = pos_age_us,
                               .velocity_age_us = vel_age_us};
    } else {
      const LastFrame frame =
          StoppedFrame(sensor_last_frame_[i], state.sample_time_us);
      pos_age_us = frame.position_age_us;
      vel_age_us = frame.velocity_age_us;
    }
    hardware::SensorSample sample{.id = id,
                                  .valid = true,
                                  .position_rot = axis.position,
                                  .velocity_rps = axis.velocity,
                                  .position_age_us = pos_age_us,
                                  .velocity_age_us = vel_age_us,
                                  .pitch_rot = axis.pitch_rot,
                                  .roll_rot = axis.roll_rot,
                                  .detected = axis.detected};
    if (!sensor_connected_[i]) hardware::MarkInvalid(sample);
    state.sensors[i] = sample;
  }

  for (std::size_t i = 0; i < config_.digital_inputs.size(); ++i) {
    state.digital_inputs[i] = {config_.digital_inputs[i].id, di_connected_[i],
                               di_connected_[i] ? digital_inputs_[i] : false};
  }
  for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i) {
    state.digital_outputs[i] = {config_.digital_outputs[i].id, do_connected_[i],
                                do_connected_[i] ? applied_dos_[i] : false};
  }
  for (std::size_t i = 0; i < config_.analog_inputs.size(); ++i) {
    state.analog_inputs[i] = {
        .id = config_.analog_inputs[i].id,
        .valid = ai_connected_[i],
        .voltage = ai_connected_[i] ? analog_inputs_[i] : 0.0};
  }
  for (std::size_t i = 0; i < config_.encoders.size(); ++i) {
    state.encoders[i] = {
        .id = config_.encoders[i].id,
        .valid = enc_connected_[i],
        .position_rot = enc_connected_[i] ? encoders_[i].position : 0.0,
        .velocity_rps = enc_connected_[i] ? encoders_[i].velocity : 0.0};
  }
  for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i) {
    state.pwm_outputs[i] =
        pwm_connected_[i]
            ? hardware::PwmSampleOf(applied_pwms_[i])
            : hardware::PwmSample{config_.pwm_outputs[i].id, false, 0.0};
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    state.leds[i] = {.id = config_.leds[i].id, .valid = led_connected_[i]};
  }
  return hardware::AnyFeedbackValid(state);
}

}  // namespace talos::testing
