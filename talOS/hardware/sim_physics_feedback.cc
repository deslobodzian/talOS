#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include "feedback.h"
#include "sim_physics.h"

namespace talos::hardware::sim {
namespace {

constexpr double kSecondsPerMicrosecond = 1e-6;
constexpr double kMicrosecondsPerSecond = 1e6;
constexpr double kAmbientTemperatureC = 25.0;
constexpr double kDefaultStatusHz = 200.0;
constexpr uint64_t kCanScheduleSkipThresholdPeriods = 16;
constexpr int kCanScheduleMaxCatchupSteps = 32;
// A CANrange's return falls with the square of distance. Scaled to meet
// Phoenix's default MinSignalStrengthForValidMeasurement at the sensor's rated
// range; the device reports it as an unsigned 16-bit value. An approximation:
// CTRE publishes no curve, and a real return also depends on the surface.
constexpr double kCanRangeRatedRangeM = 3.0;
constexpr double kCanRangeSignalAtRatedRange = 2500.0;
constexpr double kCanRangeMaxSignal = 65535.0;
// Domain-separation tags mixed with noise_model_.seed for per-device PRNGs.
constexpr uint64_t kGyroRngSeedTag = 0x100000001ULL;
constexpr uint64_t kMotorRngSeedTag = 0x200000000ULL;
constexpr uint64_t kSensorRngSeedTag = 0x300000000ULL;
constexpr uint64_t kEncoderRngSeedTag = 0x400000000ULL;

// The age of a signal last read at `read_at_us`, as PhoenixBackend's Age
// reports it, below its UINT32_MAX "unknown".
uint32_t AgeUs(uint64_t now_us, uint64_t read_at_us) {
  return static_cast<uint32_t>(
      std::min<uint64_t>(now_us - std::min(now_us, read_at_us),
                         std::numeric_limits<uint32_t>::max() - 1));
}

uint32_t SaturateAgeUs(uint32_t a, uint32_t b) {
  constexpr uint32_t kMaxKnownAgeUs = std::numeric_limits<uint32_t>::max() - 1;
  return b > kMaxKnownAgeUs - a ? kMaxKnownAgeUs : a + b;
}

double CanRangeSignalStrength(double distance_m) {
  if (distance_m <= 0.0) return kCanRangeMaxSignal;
  const double ratio = kCanRangeRatedRangeM / distance_m;
  return std::min(kCanRangeSignalAtRatedRange * ratio * ratio,
                  kCanRangeMaxSignal);
}

}  // namespace

// Sets each plant-bound CANrange from the plant's rangefinder. Phoenix trips
// proximity below threshold - hysteresis, clears it above threshold +
// hysteresis, and never trips on a return weaker than min_signal_strength.
// A failed plant's CANranges hold their last reading (Read reports them
// invalid).
void PhysicsSimBackend::UpdateWorldRanges() {
  if (plant_failed_) return;
  for (BoundWorldRange& w : bound_world_ranges_) {
    const SensorConfig& s = config_.sensors[w.sensor];
    SimCanRange& range = canranges_[s.id];
    const std::optional<double> distance_m =
        plant_->input_distance_m(w.plant_input);
    if (!distance_m || !std::isfinite(*distance_m) || *distance_m < 0.0) {
      w.detected = false;
      range = {};
      continue;
    }
    const double signal_strength = CanRangeSignalStrength(*distance_m);
    const double limit_m =
        s.proximity_threshold_m +
        (w.detected ? s.proximity_hysteresis_m : -s.proximity_hysteresis_m);
    w.detected =
        signal_strength >= s.min_signal_strength && *distance_m < limit_m;
    range = {.distance_m = *distance_m,
             .detected = w.detected,
             .signal_strength = signal_strength,
             .std_dev_m = 0.0};
  }
}

// Without a plant, the models advance by the time since the last Read, at
// most kMaxReadStepUs; time past that is dropped and counted in plant_time()
// as a plant's is. With one, by the plant time AdvancePlantTime steps, and
// every motor and CAN sensor sample is as old as the plant lags the sample
// time; after the plant failed, every one reads invalid and Read returns false.
bool PhysicsSimBackend::Read(State& state) {
  if (restart_reads_ > 0) --restart_reads_;
  ReadSimulatedCanBus(state.health, can_bus_count_);
  uint64_t delta_us = 0;
  if (previous_time_ && state.sample_time_us > *previous_time_) {
    delta_us = state.sample_time_us - *previous_time_;
  }
  previous_time_ = state.sample_time_us;
  if (plant_ == nullptr) {
    const uint64_t stepped_us = std::min(delta_us, kMaxReadStepUs);
    if (delta_us > stepped_us) {
      plant_time_.dropped_us += delta_us - stepped_us;
      ++plant_time_.dropped_ticks;
    }
    plant_time_.stepped_us += stepped_us;
    StepModels(static_cast<double>(stepped_us) * kSecondsPerMicrosecond);
  } else {
    AdvancePlantTime(delta_us);
  }
  const uint32_t sample_age_us =
      plant_ != nullptr
          ? static_cast<uint32_t>(std::max<int32_t>(plant_time_.lag_us, 0))
          : 0;
  ReadPower(state.health, {true, supply_v_, brownout_});
  bool healthy = config_.motors.empty() && config_.sensors.empty();
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    auto& out = state.motors[i];
    out.id = m.id;
    out.position_age_us = sample_age_us;
    out.velocity_age_us = sample_age_us;
    if (!motor_connected_[i]) {
      motor_can_schedule_[i].initialized = false;
      out = HeldSample(i, state.sample_time_us);
      MarkInvalid(out);
      continue;
    }
    if (restoring_[i]) {
      motor_can_schedule_[i].initialized = false;
      MarkInvalid(out);
      out.temperature_c = kAmbientTemperatureC;
      out.fault_flags = 0;
      continue;
    }
    healthy = true;
    if (frozen_[i]) {
      motor_can_schedule_[i].initialized = false;
      // Stale, as a Phoenix signal that stops updating, but still valid.
      out = HeldSample(i, state.sample_time_us);
      continue;
    }
    if (noise_model_.can_status_jitter_us > 0) {
      if (!AdvanceCanSchedule(motor_can_schedule_[i], motor_rng_[i],
                              state.sample_time_us)) {
        out = HeldSample(i, state.sample_time_us, sample_age_us);
        continue;
      }
    }
    out.valid = true;
    out.position_rot = FramePosition(i);
    out.velocity_rps = MechVelocity(i);
    if (noise_model_.encoder_position_noise_rot > 0.0) {
      out.position_rot +=
          motor_rng_[i].NextNormal() * noise_model_.encoder_position_noise_rot;
    }
    if (noise_model_.encoder_velocity_noise_rps > 0.0) {
      out.velocity_rps +=
          motor_rng_[i].NextNormal() * noise_model_.encoder_velocity_noise_rps;
    }
    out.voltage = powered_[i] ? applied_volts_[i] : 0.0;
    out.temperature_c = kAmbientTemperatureC;
    out.fault_flags = HardLimitFlags(i);
    // Soft limits gate output (SoftLimitBlocks, ReadingSoftLimitBlocks) and
    // never move an axis; a motor a hard stop holds is stalled.
    out.stator_current_a = StatorCurrent(i, m);
    out.supply_current_a = SupplyCurrent(i, m);
    if (noise_model_.can_status_jitter_us > 0) {
      const uint32_t can_age_us = SaturateAgeUs(
          AgeUs(state.sample_time_us, motor_can_schedule_[i].sample_time_us),
          sample_age_us);
      out.position_age_us = can_age_us;
      out.velocity_age_us = can_age_us;
      held_[i] = out;
      held_at_us_[i] = motor_can_schedule_[i].sample_time_us;
    } else {
      held_[i] = out;
      held_at_us_[i] = state.sample_time_us;
    }
  }
  UpdateWorldRanges();
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    const auto& s = config_.sensors[i];
    auto& out = state.sensors[i];
    out.id = s.id;
    out.position_age_us = sample_age_us;
    out.velocity_age_us = sample_age_us;
    if (!sensor_connected_[i]) {
      sensor_can_schedule_[i].initialized = false;
      // Its frames stopped: its ages grow from its last sample.
      const uint32_t age_us =
          AgeUs(state.sample_time_us, sensor_read_at_us_[i]);
      out.position_age_us = age_us;
      out.velocity_age_us = age_us;
      MarkInvalid(out);
      continue;
    }
    healthy = true;
    if (noise_model_.can_status_jitter_us > 0) {
      if (!AdvanceCanSchedule(sensor_can_schedule_[i], sensor_rng_[i],
                              state.sample_time_us)) {
        out = held_sensor_[i];
        const uint32_t can_age_us = SaturateAgeUs(
            AgeUs(state.sample_time_us, sensor_can_schedule_[i].sample_time_us),
            sample_age_us);
        out.position_age_us = can_age_us;
        out.velocity_age_us = can_age_us;
        continue;
      }
    }
    if (s.kind == SensorKind::kPigeon2) {
      out.valid = true;
      const double sign = s.inverted ? -1.0 : 1.0;
      out.position_rot = (yaw_rot_ + s.offset_rot) * sign;
      out.velocity_rps = yaw_rate_rps_ * sign;
      out.pitch_rot = pitch_rot_ + s.mount_pitch_rot;
      out.roll_rot = roll_rot_ + s.mount_roll_rot;
      out.detected = false;
    } else if (s.kind == SensorKind::kCANrange) {
      out.valid = true;
      const auto it = canranges_.find(s.id);
      if (it != canranges_.end()) {
        out.position_rot = it->second.distance_m;
        out.velocity_rps = it->second.signal_strength;
        out.pitch_rot = it->second.std_dev_m;
        out.roll_rot = 0.0;
        out.detected = it->second.detected;
      } else {
        out.position_rot = 0.0;
        out.velocity_rps = 0.0;
        out.pitch_rot = 0.0;
        out.roll_rot = 0.0;
        out.detected = false;
      }
    } else {
      // CANcoder sits on the sensor shaft its driver turns (CANcoderReading).
      out.valid = true;
      const SensorReading reading = CANcoderReading(i);
      double pos = reading.position_rot;
      double vel = reading.velocity_rps;
      if (noise_model_.encoder_position_noise_rot > 0.0) {
        pos += sensor_rng_[i].NextNormal() *
               noise_model_.encoder_position_noise_rot;
      }
      if (noise_model_.encoder_velocity_noise_rps > 0.0) {
        vel += sensor_rng_[i].NextNormal() *
               noise_model_.encoder_velocity_noise_rps;
      }
      out.position_rot = CANcoderAbsoluteRot(pos);
      out.velocity_rps = vel;
      out.pitch_rot = 0.0;
      out.roll_rot = 0.0;
      out.detected = false;
    }
    if (noise_model_.can_status_jitter_us > 0) {
      const uint32_t can_age_us = SaturateAgeUs(
          AgeUs(state.sample_time_us, sensor_can_schedule_[i].sample_time_us),
          sample_age_us);
      out.position_age_us = can_age_us;
      out.velocity_age_us = can_age_us;
      held_sensor_[i] = out;
      sensor_read_at_us_[i] = sensor_can_schedule_[i].sample_time_us;
    } else {
      sensor_read_at_us_[i] = state.sample_time_us;
    }
  }
  for (std::size_t i = 0; i < config_.digital_inputs.size(); ++i) {
    const auto id = config_.digital_inputs[i].id;
    const auto it = digital_inputs_.find(id);
    state.digital_inputs[i] = {
        id, true, it != digital_inputs_.end() ? it->second : false};
  }
  for (const BoundHomeSwitch& s : bound_home_switches_) {
    const double position_rot = MechPosition(s.motor);
    const bool closed = s.closed_above ? position_rot >= s.closed_at_rot
                                       : position_rot <= s.closed_at_rot;
    state.digital_inputs[s.input].value =
        closed ? s.closed_reads : !s.closed_reads;
  }
  // A failed plant's inputs hold their last reading.
  for (std::size_t k = 0; k < bound_world_inputs_.size(); ++k) {
    BoundWorldInput& w = bound_world_inputs_[k];
    if (!plant_failed_) w.closed = plant_->input_closed(k);
    state.digital_inputs[w.input].value =
        w.closed ? w.closed_reads : !w.closed_reads;
  }
  for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i) {
    const auto id = config_.digital_outputs[i].id;
    state.digital_outputs[i] = {id, true, GetDigitalOutput(id)};
  }
  for (std::size_t i = 0; i < config_.analog_inputs.size(); ++i) {
    const auto id = config_.analog_inputs[i].id;
    const auto it = analog_inputs_.find(id);
    state.analog_inputs[i] = {id, true,
                              it != analog_inputs_.end() ? it->second : 0.0, 0};
  }
  for (std::size_t i = 0; i < config_.encoders.size(); ++i) {
    const auto id = config_.encoders[i].id;
    const auto it = encoders_.find(id);
    double pos = it != encoders_.end() ? it->second.position_rot : 0.0;
    double vel = it != encoders_.end() ? it->second.velocity_rps : 0.0;
    if (noise_model_.encoder_position_noise_rot > 0.0) {
      pos += encoder_rng_[i].NextNormal() *
             noise_model_.encoder_position_noise_rot;
    }
    if (noise_model_.encoder_velocity_noise_rps > 0.0) {
      vel += encoder_rng_[i].NextNormal() *
             noise_model_.encoder_velocity_noise_rps;
    }
    state.encoders[i] = {id, true, pos, vel, 0};
  }
  for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i) {
    state.pwm_outputs[i] = PwmSampleOf(GetPwm(config_.pwm_outputs[i].id));
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    state.leds[i] = {config_.leds[i].id, led_connected_[i]};
  }
  if (plant_failed_) {
    // No motion sample can be trusted: the gateway's total loss.
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      MarkInvalid(state.motors[i]);
    }
    for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
      MarkInvalid(state.sensors[i]);
    }
    return false;
  }
  return healthy;
}

// Phoenix 6 output direction of motor i in the physical rotor frame. A
// follower's own Inverted does not apply: the Follower request takes the
// master's configured direction, reversed when opposed.
double PhysicsSimBackend::OutputDirection(std::size_t i) const {
  double sign = 1.0;
  for (std::size_t hop = 0; hop <= config_.motors.size(); ++hop) {
    const auto& m = config_.motors[i];
    const int master = m.master_id != 0 ? MotorIndex(m.master_id) : -1;
    if (master < 0) return m.inverted ? -sign : sign;
    if (m.oppose_master) sign = -sign;
    i = static_cast<std::size_t>(master);
  }
  return sign;  // A follower cycle is never powered.
}

// The frame motor i's voltage and rotor feedback are reported in, in the
// physical rotor frame: its configured direction, or for a follower its
// master's, matching PhoenixBackend, which undoes the opposition Phoenix
// applies to an opposed follower's signals.
double PhysicsSimBackend::Direction(std::size_t i) const {
  const auto& m = config_.motors[i];
  return m.master_id != 0 && m.oppose_master ? -OutputDirection(i)
                                             : OutputDirection(i);
}

// The direction of motor i's position and velocity feedback in the physical
// rotor frame: a remote CANcoder's own direction, else Direction(i).
double PhysicsSimBackend::FeedbackDirection(std::size_t i) const {
  const int sensor = motor_to_sensor_[i];
  if (sensor < 0) return Direction(i);
  return config_.sensors[sensor].inverted ? -1.0 : 1.0;
}

// Offset of motor i's position feedback in mechanism rotations: a remote
// CANcoder's magnet offset divided by sensor_to_mechanism_ratio (matching
// Phoenix 6, which divides the remote CANcoder reading once), else 0.
double PhysicsSimBackend::FeedbackOffset(std::size_t i) const {
  const int sensor = motor_to_sensor_[i];
  if (sensor < 0) return 0.0;
  const double offset = config_.sensors[sensor].offset_rot;
  return std::isfinite(offset) ? offset / SensorToMechanism(i) : 0.0;
}

// Whether motor i's position and velocity come from its own axis: rotor
// feedback, or a remote CANcoder it turns itself (CANcoderDriver) as an
// independent motor. Otherwise it reports the CANcoder's one reading, as
// every TalonFX on that CANcoder does, and no clamp of its own axis moves
// that reading.
bool PhysicsSimBackend::ReadsOwnAxis(std::size_t i) const {
  const int sensor = motor_to_sensor_[i];
  return sensor < 0 || (sensor_driver_[sensor] == static_cast<int>(i) &&
                        ResolveRootMaster(i).first == i);
}

// The shaft is its driver's (CANcoderDriver): an independent driver's rotor
// / rotor_to_sensor_ratio. A CANcoder that only followers read turns with
// their master's mechanism, that mechanism's travel times the driver's
// sensor_to_mechanism_ratio, so the follower's own rotor, which turns
// against its master's when opposed, never turns a CANcoder. Read by no
// motor, it reads its offset.
PhysicsSimBackend::SensorReading PhysicsSimBackend::CANcoderReading(
    std::size_t sensor) const {
  const auto& s = config_.sensors[sensor];
  double position_rot = 0.0;
  double velocity_rps = 0.0;
  if (const int d = sensor_driver_[sensor]; d >= 0) {
    const auto driver = static_cast<std::size_t>(d);
    const std::size_t root = ResolveRootMaster(driver).first;
    if (root == driver) {
      const double rotor_to_sensor = RotorToSensor(driver);
      position_rot = axes_[driver].rotor_position_rot / rotor_to_sensor;
      velocity_rps = axes_[driver].rotor_velocity_rps / rotor_to_sensor;
    } else {
      const double scale = SensorToMechanism(driver) / Gear(root);
      position_rot = axes_[root].rotor_position_rot * scale;
      velocity_rps = axes_[root].rotor_velocity_rps * scale;
    }
  }
  if (s.inverted) {
    position_rot = -position_rot;
    velocity_rps = -velocity_rps;
  }
  return {position_rot + s.offset_rot, velocity_rps};
}

double PhysicsSimBackend::MechPosition(std::size_t i) const {
  if (!ReadsOwnAxis(i)) {
    return CANcoderReading(static_cast<std::size_t>(motor_to_sensor_[i]))
               .position_rot /
           SensorToMechanism(i);
  }
  return axes_[i].rotor_position_rot * FeedbackDirection(i) / Gear(i) +
         FeedbackOffset(i);
}

double PhysicsSimBackend::FramePosition(std::size_t i) const {
  return MechPosition(i) - frame_origin_rot_[i];
}

double PhysicsSimBackend::MechVelocity(std::size_t i) const {
  if (!ReadsOwnAxis(i)) {
    return CANcoderReading(static_cast<std::size_t>(motor_to_sensor_[i]))
               .velocity_rps /
           SensorToMechanism(i);
  }
  return axes_[i].rotor_velocity_rps * FeedbackDirection(i) / Gear(i);
}

bool PhysicsSimBackend::FeedbackValid(std::size_t i) const {
  if (!motor_connected_[i]) return false;
  if (!UsesCANcoder(config_.motors[i].feedback)) return true;
  const int sensor = motor_to_sensor_[i];
  return sensor >= 0 && sensor_connected_[sensor];
}

// A motor's soft limits as the TalonFX applies them, analytic or bound:
// output toward a limit its position has reached is neutral, and the axis or
// joint is left to its dynamics. Only a hard stop stops an axis.
bool PhysicsSimBackend::SoftLimitBlocks(std::size_t i, double volts) const {
  const auto& m = config_.motors[i];
  if (!ReadsOwnAxis(i) || !m.soft_limits ||
      !std::isfinite(m.reverse_limit_rot) ||
      !std::isfinite(m.forward_limit_rot)) {
    return false;
  }
  const double output =
      IsTorqueCurrentMode(commands_[i].mode) ? torque_demand_a_[i] : volts;
  const double lo = std::min(m.reverse_limit_rot, m.forward_limit_rot);
  const double hi = std::max(m.reverse_limit_rot, m.forward_limit_rot);
  const double position_rot = FramePosition(i);
  return (output > 0.0 && position_rot >= hi) ||
         (output < 0.0 && position_rot <= lo);
}

// Soft limits of a motor that reports a CANcoder reading no axis of its own
// turns (a follower on its master's CANcoder, or on its own). Follows
// PhoenixBackend's reading frame (TODO.md SIM-27).
bool PhysicsSimBackend::ReadingSoftLimitBlocks(std::size_t i,
                                               double root_volts) const {
  const auto& m = config_.motors[i];
  if (ReadsOwnAxis(i) || !m.soft_limits ||
      !std::isfinite(m.reverse_limit_rot) ||
      !std::isfinite(m.forward_limit_rot)) {
    return false;
  }
  const std::size_t root = ResolveRootMaster(i).first;
  const double output = IsTorqueCurrentMode(commands_[root].mode)
                            ? torque_demand_a_[root]
                            : root_volts;
  const double sensor_direction =
      config_.sensors[static_cast<std::size_t>(motor_to_sensor_[i])].inverted
          ? -1.0
          : 1.0;
  const double toward = output * Direction(root) * sensor_direction;
  const double lo = std::min(m.reverse_limit_rot, m.forward_limit_rot);
  const double hi = std::max(m.reverse_limit_rot, m.forward_limit_rot);
  const double position_rot = MechPosition(i);
  return (toward > 0.0 && position_rot >= hi) ||
         (toward < 0.0 && position_rot <= lo);
}

// Enforces physical end-of-travel hard stops on axis i regardless of
// MotorConfig::soft_limits. Returns true when a stop zeroed velocity.
bool PhysicsSimBackend::EnforceHardStop(std::size_t i) {
  const auto [root, oppose_sign] = ResolveRootMaster(i);
  const BoundHardStop& stop = bound_hard_stops_[root];
  if (!stop.min_rot && !stop.max_rot) return false;
  const double gear = Gear(root);
  const double dir = FeedbackDirection(root) * oppose_sign;
  const double offset = FeedbackOffset(root);
  double mech_pos = axes_[i].rotor_position_rot * dir / gear + offset;
  double mech_vel = axes_[i].rotor_velocity_rps * dir / gear;
  bool stopped = false;
  if (stop.min_rot && mech_pos <= *stop.min_rot) {
    mech_pos = *stop.min_rot;
    if (mech_vel < 0.0) {
      mech_vel = 0.0;
      stopped = true;
    }
  }
  if (stop.max_rot && mech_pos >= *stop.max_rot) {
    mech_pos = *stop.max_rot;
    if (mech_vel > 0.0) {
      mech_vel = 0.0;
      stopped = true;
    }
  }
  axes_[i].rotor_position_rot = (mech_pos - offset) * dir * gear;
  axes_[i].rotor_velocity_rps = mech_vel * dir * gear;
  return stopped;
}

bool PhysicsSimBackend::LimitSwitchBlocks(std::size_t i, double volts) const {
  const auto& m = config_.motors[i];
  const double output =
      IsTorqueCurrentMode(commands_[i].mode) ? torque_demand_a_[i] : volts;
  return (output > 0.0 && forward_pressed_[i] &&
          m.forward_limit_switch != LimitSwitch::kDisabled) ||
         (output < 0.0 && reverse_pressed_[i] &&
          m.reverse_limit_switch != LimitSwitch::kDisabled);
}

uint64_t PhysicsSimBackend::CanStatusPeriodUs() const {
  const double hz = std::isfinite(config_.status_hz) && config_.status_hz > 0.0
                        ? config_.status_hz
                        : kDefaultStatusHz;
  return std::max<uint64_t>(
      1ULL, static_cast<uint64_t>(std::llround(kMicrosecondsPerSecond / hz)));
}

void PhysicsSimBackend::ResetNoiseState() {
  gyro_rng_ = SplitMix64{SplitMix64::Mix(noise_model_.seed, kGyroRngSeedTag)};
  gyro_bias_radps_ = 0.0;
  gyro_bias_integrated_rad_ = 0.0;
  gyro_rate_noise_sample_radps_ = 0.0;
  gyro_noise_integrated_rad_ = 0.0;
  motor_can_schedule_.fill(CanFrameSchedule{});
  sensor_can_schedule_.fill(CanFrameSchedule{});
  for (std::size_t i = 0; i < config_.motors.size() && i < kMaxMotors; ++i) {
    motor_rng_[i] = SplitMix64{SplitMix64::Mix(
        noise_model_.seed, kMotorRngSeedTag | config_.motors[i].id)};
  }
  for (std::size_t i = 0; i < config_.sensors.size() && i < kMaxSensors; ++i) {
    sensor_rng_[i] = SplitMix64{SplitMix64::Mix(
        noise_model_.seed, kSensorRngSeedTag | config_.sensors[i].id)};
  }
  for (std::size_t i = 0; i < config_.encoders.size() && i < kMaxEncoders;
       ++i) {
    encoder_rng_[i] = SplitMix64{SplitMix64::Mix(
        noise_model_.seed, kEncoderRngSeedTag | config_.encoders[i].id)};
  }
}

// Deterministic per-device asynchronous CAN status-frame arrival schedule
// (REQ-DEV-55).
bool PhysicsSimBackend::AdvanceCanSchedule(CanFrameSchedule& sched,
                                           SplitMix64& rng,
                                           uint64_t now_us) const {
  const uint64_t period_us = CanStatusPeriodUs();
  if (!sched.initialized) {
    sched.initialized = true;
    sched.sample_time_us = now_us;
    const uint32_t phase_span = static_cast<uint32_t>(
        std::min<uint64_t>(period_us > 0 ? period_us - 1 : 0,
                           std::numeric_limits<uint32_t>::max()));
    const uint64_t phase_us = 1ULL + rng.NextBoundedU32(phase_span);
    const uint64_t jitter_us =
        rng.NextBoundedU32(noise_model_.can_status_jitter_us);
    sched.nominal_next_us = now_us + phase_us;
    sched.next_arrival_us = sched.nominal_next_us + jitter_us;
    return true;
  }
  if (now_us < sched.next_arrival_us) return false;
  uint64_t last_arrival_us = sched.next_arrival_us;
  if (now_us > sched.nominal_next_us &&
      (now_us - sched.nominal_next_us) / period_us >
          kCanScheduleSkipThresholdPeriods) {
    const uint64_t skip = (now_us - sched.nominal_next_us) / period_us - 1;
    sched.nominal_next_us += skip * period_us;
    const uint64_t jitter_us =
        rng.NextBoundedU32(noise_model_.can_status_jitter_us);
    sched.next_arrival_us =
        std::max(last_arrival_us + 1, sched.nominal_next_us + jitter_us);
  }
  for (int step = 0;
       step < kCanScheduleMaxCatchupSteps && sched.next_arrival_us <= now_us;
       ++step) {
    last_arrival_us = sched.next_arrival_us;
    sched.nominal_next_us += period_us;
    const uint64_t jitter_us =
        rng.NextBoundedU32(noise_model_.can_status_jitter_us);
    sched.next_arrival_us =
        std::max(last_arrival_us + 1, sched.nominal_next_us + jitter_us);
  }
  if (sched.next_arrival_us <= now_us) {
    last_arrival_us = now_us;
    sched.nominal_next_us = now_us + period_us;
    sched.next_arrival_us =
        sched.nominal_next_us +
        rng.NextBoundedU32(noise_model_.can_status_jitter_us);
  }
  sched.sample_time_us = last_arrival_us;
  return true;
}

// Motor i's last connected sample as PhoenixBackend reads a device whose
// frames stopped then: its ages grow from it, limit/limiter bits clear and
// effort fields zero at DiagnosticMaxAgeUs, and temperature reads 0 at
// kTemperatureMaxAgeUs.
MotorSample PhysicsSimBackend::HeldSample(std::size_t i, uint64_t now_us,
                                          uint32_t extra_age_us) const {
  MotorSample out = held_[i];
  const uint32_t age_us =
      SaturateAgeUs(AgeUs(now_us, held_at_us_[i]), extra_age_us);
  out.position_age_us = age_us;
  out.velocity_age_us = age_us;
  if (age_us >= DiagnosticMaxAgeUs(config_.status_hz)) {
    out.fault_flags &= ~kMotorNotFaultFlags;
    out.voltage = 0.0;
    out.stator_current_a = 0.0;
    out.supply_current_a = 0.0;
  }
  if (age_us >= kTemperatureMaxAgeUs) out.temperature_c = 0;
  return out;
}

uint32_t PhysicsSimBackend::HardLimitFlags(std::size_t i) const {
  const auto& m = config_.motors[i];
  if (m.master_id != 0) return 0;
  uint32_t flags = 0;
  if (forward_pressed_[i] && m.forward_limit_switch != LimitSwitch::kDisabled) {
    flags |= kMotorForwardHardLimitFlag;
  }
  if (reverse_pressed_[i] && m.reverse_limit_switch != LimitSwitch::kDisabled) {
    flags |= kMotorReverseHardLimitFlag;
  }
  return flags;
}

}  // namespace talos::hardware::sim
