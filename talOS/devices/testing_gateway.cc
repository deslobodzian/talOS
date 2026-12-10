#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing_internal.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/packet.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/protocol/types.h"

namespace talos::testing {
namespace {

using detail::SimAccess;
using hardware::Packet;
using Kind = detail::DeviceKind;

// Neutral decay, first order: brake stops the rotor quickly, coast rolls on;
// friction snaps a nearly-stopped unpowered rotor to standstill. Coast's tau
// and the standstill snap are the Phoenix desktop sim's (PhoenixBackend
// kSimNeutralCoastTauS, kSimNeutralStandstillRps). Brake's 50 ms is this
// helper's own, near that sim's shorted-winding braking of a Kraken X60
// (DCMotorSystem at 0 V, about 45 ms; other motors differ).
constexpr double kNeutralBrakeTauS = 0.05;
constexpr double kNeutralCoastTauS = 1.0;
constexpr double kNeutralStandstillRps = 0.01;

std::uint64_t Micros(Time time) {
  return static_cast<std::uint64_t>(time.nanos() / 1000);
}

}  // namespace

// The gateway clock, in its microseconds, `before` ago.
std::uint64_t SimHardware::Impl::GatewayUs(Duration before) const {
  const std::int64_t now_ns = sim.now().nanos();
  const std::int64_t offset_ns = gateway_offset.count();
  const std::int64_t before_ns = before.count();
  if ((offset_ns > 0 &&
       now_ns > std::numeric_limits<std::int64_t>::max() - offset_ns) ||
      (offset_ns < 0 &&
       now_ns < std::numeric_limits<std::int64_t>::min() - offset_ns)) {
    throw std::overflow_error("SimHardware: gateway clock overflow");
  }
  const std::int64_t clock_ns = now_ns + offset_ns;
  if ((before_ns > 0 &&
       clock_ns < std::numeric_limits<std::int64_t>::min() + before_ns) ||
      (before_ns < 0 &&
       clock_ns > std::numeric_limits<std::int64_t>::max() + before_ns) ||
      clock_ns - before_ns < 0) {
    throw std::overflow_error("SimHardware: gateway clock before 0");
  }
  return static_cast<std::uint64_t>((clock_ns - before_ns) / 1000);
}

bool SimHardware::Impl::Connected(Kind kind, std::uint16_t id) const {
  return !disconnected.contains({TableOf(kind), id});
}

// The gateway's feedback age bound (Gateway::JudgeFeedbackAge), by its own
// rule: a motor or CAN sensor sample is valid only while both its ages
// are.
bool SimHardware::Impl::Fresh(const Axis& axis) const {
  const std::uint64_t bound = config.hardware.command_timeout_us;
  return hardware::FeedbackFresh(axis.position_age_us, bound) &&
         hardware::FeedbackFresh(axis.velocity_age_us, bound);
}

// The ages and fault field of a device whose frames stopped, in the State
// sampled at `sample_time_us`, as PhoenixBackend::Read reports them: its
// ages grow from its last frame (an unknown one stays unknown), its limit
// and limiter bits clear once that frame is
// hardware::DiagnosticMaxAgeUs(status_hz) old and its fault bits stay. A
// device not read this boot has unknown ages and no bits.
SimHardware::Impl::LastFrame SimHardware::Impl::StoppedFrame(
    Kind kind, std::uint16_t id, std::uint64_t sample_time_us) const {
  constexpr auto kUnknown = std::numeric_limits<std::uint32_t>::max();
  const auto it = last_frames.find({TableOf(kind), id});
  if (it == last_frames.end()) {
    return {.position_age_us = kUnknown, .velocity_age_us = kUnknown};
  }
  LastFrame frame = it->second;
  const std::uint64_t since_us =
      sample_time_us - std::min(sample_time_us, frame.sample_time_us);
  const auto grow = [&](std::uint32_t age_us) {
    if (age_us == kUnknown) return kUnknown;
    return static_cast<std::uint32_t>(
        std::min<std::uint64_t>(age_us + since_us, kUnknown));
  };
  frame.position_age_us = grow(frame.position_age_us);
  frame.velocity_age_us = grow(frame.velocity_age_us);
  if (since_us >= hardware::DiagnosticMaxAgeUs(config.hardware.status_hz)) {
    frame.fault_flags &= ~hardware::kMotorNotFaultFlags;
  }
  return frame;
}

// The configuration of motor `id`; a motor the config does not hold has
// none (no master).
hardware::MotorConfig SimHardware::Impl::MotorConfigOf(std::uint16_t id) const {
  for (const auto& motor : config.hardware.motors) {
    if (motor.id == id) return motor;
  }
  return hardware::MotorConfig{.id = id};
}

void SimHardware::Impl::Neutralize(const hardware::Devices& devices) {
  for (const auto id : devices.motors) {
    applied_motors[id] = hardware::MotorRequest{.id = id};
  }
  for (const auto id : devices.digital_outputs) {
    applied_digital_outputs[id] = false;
  }
  for (const auto id : devices.pwm_outputs) {
    applied_pwm_outputs.erase(id);
  }
  for (const auto id : devices.leds) {
    applied_leds[id] = hardware::LedRequest{.id = id};
  }
}

// Records `request` in `outputs`: its pulse, or no entry when it is off.
void SimHardware::Impl::SetPwm(std::map<std::uint16_t, double>& outputs,
                               const hardware::PwmRequest& request) {
  if (request.mode == hardware::PwmMode::kOff) {
    outputs.erase(request.id);
  } else {
    outputs[request.id] = request.output;
  }
}

// Every request each subsystem flushed since the last look, in order,
// merged as the bridge merges them. Inspection calls this too, so it
// changes nothing the bridge would not when the requests arrive.
void SimHardware::Impl::Collect() {
  const std::uint64_t timeout_us = config.hardware.command_timeout_us;
  for (auto& [subsystem, tracker] : requests) {
    const hardware::Devices& devices = config.subsystems.at(subsystem);
    const std::uint64_t count =
        SimAccess::message_count(sim, tracker.topic, sizeof(Packet));
    for (; tracker.cursor < count; ++tracker.cursor) {
      Packet packet{};
      SimAccess::read_raw(sim, tracker.topic, sizeof packet, tracker.cursor,
                          &packet);
      hardware::Command command{};
      if (!hardware::Decode(packet.bytes(), command)) continue;
      // Like the bridge, a request built from another boot's or epoch's
      // State, or with an observation its owner does not admit, never
      // merges and does not keep its owner merged.
      if (command.boot_id != boot_id || command.epoch != epoch ||
          !tracker.owner.Admits(command.observed_time_us, latest_sample_us,
                                timeout_us)) {
        continue;
      }
      for (std::size_t i = 0; i < command.count; ++i) {
        motor_requests[command.motors[i].id] = command.motors[i];
      }
      for (std::size_t i = 0; i < command.digital_output_count; ++i) {
        digital_outputs[command.digital_outputs[i].id] =
            command.digital_outputs[i].value;
      }
      for (std::size_t i = 0; i < command.pwm_output_count; ++i) {
        SetPwm(pwm_outputs, command.pwm_outputs[i]);
      }
      for (std::size_t i = 0; i < command.led_count; ++i) {
        led_requests[command.leds[i].id] = command.leds[i];
      }
      // The gateway refuses every request while the latest State showed
      // total feedback loss, so none enters the merge.
      if (!healthy) continue;
      tracker.owner.Accept(
          Micros(SimAccess::publish_time(sim, tracker.topic, sizeof packet,
                                         tracker.cursor)),
          command.observed_time_us);
      // Like the bridge, each request replaces this node's entire output.
      // Raw inspection still retains the last explicitly requested values.
      Neutralize(devices);
      // As the gateway does (Gateway::Accept), a motor that could not
      // drive in the latest State, or in one this request observed or
      // followed, applies neutral. The gateway's total-loss cutoff
      // (outputs_drive_from_) needs no term of its own: a State of total
      // loss has no valid motor, so it sets every motor's cutoff, and
      // SimHardware has no failed read pass with valid samples.
      const std::span<hardware::MotorConfig> motor_configs{
          request_configs.data(), command.count};
      const std::span<hardware::MotorRequest> resolved{resolved_requests.data(),
                                                       command.count};
      const auto may_drive = [&](std::size_t i) {
        const std::uint16_t id = command.motors[i].id;
        return !unable.contains(id) &&
               command.observed_time_us >=
                   ValueOr(motor_drives_from, id, std::uint64_t{0});
      };
      for (std::size_t i = 0; i < command.count; ++i) {
        const hardware::MotorRequest& request = command.motors[i];
        motor_configs[i] = MotorConfigOf(request.id);
        resolved[i] =
            may_drive(i) ? request : hardware::MotorRequest{.id = request.id};
      }
      // Then each follower takes its master's mode, whatever it was sent
      // (hardware::ResolveFollowers, the gateway's own rule). Config
      // refuses a master in another subsystem, so a follower's master is in
      // this request.
      hardware::ResolveFollowers(motor_configs, resolved, may_drive);
      for (const auto& request : resolved) {
        applied_motors[request.id] = request;
      }
      for (std::size_t i = 0; i < command.digital_output_count; ++i) {
        applied_digital_outputs[command.digital_outputs[i].id] =
            command.digital_outputs[i].value;
      }
      for (std::size_t i = 0; i < command.pwm_output_count; ++i) {
        SetPwm(applied_pwm_outputs, command.pwm_outputs[i]);
      }
      for (std::size_t i = 0; i < command.led_count; ++i) {
        const auto& req = command.leds[i];
        applied_leds[req.id] = masked.contains({Kind::kCANdle, req.id})
                                   ? hardware::LedRequest{.id = req.id}
                                   : req;
      }
    }
    if (tracker.owner.Expire(Micros(sim.now())) || !enabled) {
      Neutralize(devices);
    }
  }
}

// The gateway's tick: the merged command carries the oldest observation of
// any owner still merged, and the gateway invalidates every output once
// that is command_timeout_us old (or from its future). Only Publish() runs
// it, so inspecting outputs between ticks never invalidates.
void SimHardware::Impl::CheckMergedObservation() {
  if (!enabled) return;
  const auto merged = hardware::MergedObservationUs(
      requests, [](const auto& entry) -> const hardware::MergeOwner& {
        return entry.second.owner;
      });
  const std::uint64_t now_us = GatewayUs();
  if (merged && (*merged > now_us ||
                 now_us - *merged >= config.hardware.command_timeout_us)) {
    Invalidate();
  }
}

// The gateway's Invalidate, and the bridge's answer to its new epoch:
// every output neutral, every owner out of the merge until it sends a
// request built from a State of the new epoch.
void SimHardware::Impl::Invalidate() {
  ++epoch;
  for (auto& [subsystem, tracker] : requests) {
    tracker.owner.Reset();
    Neutralize(config.subsystems.at(subsystem));
  }
}

// Masters (and motors that follow none) move by their applied request
// first; then a follower whose applied request is not neutral (its
// master's mode) takes its master's motion, as SimBackend reports it
// (hardware::FollowMasterSample), and a neutral follower decays as any
// neutral motor does; then each remote CANcoder moves with its motor.
void SimHardware::Impl::ApplyIdealMotors() {
  // A link scripted since the last ideal tick anchors where the CANcoder
  // and its turning motor are before this tick moves the motor.
  for (auto& link : remote_cancoders) {
    if (!link.anchor_pending) continue;
    link.anchor_pending = false;
    link.sensor_rot = sensors[link.sensor_id].position;
    link.motor_rot = motors[link.turning_id].position;
  }
  const double dt = std::chrono::duration<double>(period).count();
  const auto& configs = config.hardware.motors;
  const auto request_of = [&](const hardware::MotorConfig& motor) {
    return ValueOr(applied_motors, motor.id,
                   hardware::MotorRequest{.id = motor.id});
  };
  const auto master_of =
      [&](const hardware::MotorConfig& motor) -> const hardware::MotorConfig* {
    if (motor.master_id == 0) return nullptr;
    for (const auto& master : configs) {
      if (master.id == motor.master_id) return &master;
    }
    return nullptr;
  };
  for (const auto& motor : configs) {
    if (master_of(motor) == nullptr) {
      ApplyIdeal(motor, request_of(motor), dt, motors[motor.id]);
    }
  }
  for (const auto& motor : configs) {
    const auto* master = master_of(motor);
    if (master == nullptr) continue;
    const auto request = request_of(motor);
    MotorAxis& axis = motors[motor.id];
    if (request.mode == hardware::Mode::kNeutral) {
      ApplyIdeal(motor, request, dt, axis);
      continue;
    }
    const MotorAxis& followed = motors[master->id];
    hardware::MotorSample sample{};
    hardware::FollowMasterSample(
        motor,
        {.position_rot = followed.position, .velocity_rps = followed.velocity},
        sample);
    axis.position = sample.position_rot;
    axis.velocity = sample.velocity_rps;
  }
  // Each remote CANcoder's one reading after its turning motor moved, from
  // its anchor (RemoteCANcoder); its ages stay as scripted.
  for (const auto& link : remote_cancoders) {
    const MotorAxis& turning = motors[link.turning_id];
    const double position_rot =
        link.sensor_rot +
        link.sign * (turning.position - link.motor_rot) * link.ratio;
    const double velocity_rps = link.sign * turning.velocity * link.ratio;
    Axis& sensor = sensors[link.sensor_id];
    sensor.position = hardware::CANcoderAbsoluteRot(position_rot);
    sensor.velocity = velocity_rps;
    for (const auto& reader : link.readers) {
      MotorAxis& axis = motors[reader.id];
      axis.position = position_rot / reader.ratio;
      axis.velocity = velocity_rps / reader.ratio;
    }
  }
}

// The voltage motor `motor` applies, as SimBackend reports it, with or
// without ideal motion: by its applied request
// (hardware::IdealAppliedVoltage); a follower whose applied request is not
// neutral its master's, sign-flipped for oppose_master
// (hardware::FollowMasterSample); a neutral follower 0. Reads the applied
// requests without inserting, so a tick allocates nothing.
double SimHardware::Impl::AppliedVoltage(
    const hardware::MotorConfig& motor) const {
  const auto request_of = [&](std::uint16_t id) {
    return ValueOr(applied_motors, id, hardware::MotorRequest{.id = id});
  };
  const hardware::MotorRequest request = request_of(motor.id);
  if (motor.master_id == 0) return hardware::IdealAppliedVoltage(request);
  if (request.mode == hardware::Mode::kNeutral) return 0;
  hardware::MotorSample sample{};
  hardware::FollowMasterSample(
      motor,
      {.voltage = hardware::IdealAppliedVoltage(request_of(motor.master_id))},
      sample);
  return sample.voltage;
}

// Moves `axis` by `request` for one period `dt`.
void SimHardware::Impl::ApplyIdeal(const hardware::MotorConfig& motor,
                                   const hardware::MotorRequest& request,
                                   double dt, Axis& axis) {
  switch (request.mode) {
    case hardware::Mode::kNeutral: {
      const double tau = motor.brake ? kNeutralBrakeTauS : kNeutralCoastTauS;
      axis.velocity *= 1.0 - std::min(1.0, dt / tau);
      if (std::abs(axis.velocity) < kNeutralStandstillRps) {
        axis.velocity = 0;
      }
      axis.position += axis.velocity * dt;
      break;
    }
    case hardware::Mode::kVelocity:
    case hardware::Mode::kVelocityTorqueCurrent:
      axis.velocity = request.demand;
      axis.position += request.demand * dt;
      break;
    case hardware::Mode::kPosition:
    case hardware::Mode::kMotionMagic:
    case hardware::Mode::kPositionTorqueCurrent:
    case hardware::Mode::kMotionMagicTorqueCurrent:
    case hardware::Mode::kMotionMagicExpo:
    case hardware::Mode::kMotionMagicExpoTorqueCurrent:
      axis.position = request.demand;
      axis.velocity = 0;
      break;
    case hardware::Mode::kDutyCycle:
    case hardware::Mode::kVoltage:
    case hardware::Mode::kTorqueCurrent:
      break;  // not modeled: the axis keeps its velocity and position
  }
}

// The chain the gateway restores with the reset devices, by its own rule
// (hardware::RestoredWith; logical ids are unique across device tables).
void SimHardware::Impl::MaskResets() {
  masked.clear();
  std::vector<std::uint16_t> ids;
  for (const auto& [key, states] : resetting) {
    masked.insert(key);
    ids.push_back(key.second);
  }
  const auto& motors = config.hardware.motors;
  for (std::size_t i = 0; i < motors.size(); ++i) {
    if (hardware::RestoredWith(motors, i, ids)) {
      masked.insert({Kind::kMotor, motors[i].id});
    }
  }
  std::erase_if(resetting, [](auto& entry) { return --entry.second <= 0; });
}

// The gateway's masks (MaskUnavailable, NeutralUnavailable), before its
// total-loss judgment: a reset CANcoder's or gyro's sample is invalid, and a
// follower's while its master's is; a motor that cannot drive in this State
// (hardware::MotorMayDrive) applies neutral now, not at the next request,
// and only a request observing a later State drives it again. Other motors
// and the epoch are untouched.
void SimHardware::Impl::MaskUnable(hardware::State& state) {
  const auto& motors = config.hardware.motors;
  for (std::size_t i = 0; i < state.sensor_count; ++i) {
    if (masked.contains({Kind::kCANcoder, state.sensors[i].id})) {
      hardware::MarkInvalid(state.sensors[i]);
    }
  }
  for (std::size_t i = 0; i < state.led_count; ++i) {
    if (masked.contains({Kind::kCANdle, state.leds[i].id})) {
      state.leds[i].valid = false;
      applied_leds[state.leds[i].id] =
          hardware::LedRequest{.id = state.leds[i].id};
    }
  }
  unable.clear();
  hardware::MaskFollowersAndDriveCutoffs(
      motors, state, [](std::size_t) {},
      [&](std::size_t i, std::uint64_t drives_from_us) {
        const std::uint16_t id = state.motors[i].id;
        unable.insert(id);
        motor_drives_from[id] = drives_from_us;
        applied_motors[id] = hardware::MotorRequest{.id = id};
      });
}

// The gateway's total-loss rule (Gateway::Tick), judged as the gateway
// judges it: on the State as published, after the age bound and after
// MaskUnable. A State with no valid motor or CAN sensor sample carries
// kHardwareFault, and the first such State (or one while a request is
// merged) starts a new epoch with every output neutral. Recovery clears the
// fault in the same epoch.
void SimHardware::Impl::JudgeTotalLoss(hardware::State& state) {
  const bool was_healthy = healthy;
  healthy = hardware::AnyFeedbackValid(state);
  if (healthy) return;
  state.flags |= hardware::kHardwareFault;
  const bool active = std::any_of(
      requests.begin(), requests.end(),
      [](const auto& entry) { return !entry.second.owner.timed_out; });
  if (was_healthy || active) Invalidate();
  state.epoch = epoch;
  for (std::size_t i = 0; i < state.digital_output_count; ++i) {
    state.digital_outputs[i].value = false;
  }
  for (std::size_t i = 0; i < state.pwm_output_count; ++i) {
    state.pwm_outputs[i].output = 0.0;
  }
}

void SimHardware::Impl::Publish() {
  // As Gateway::Tick: a tick that finds the enable changed since the last
  // one starts a new epoch before it takes a request, so no request built
  // from a State before an enable or disable drives after it.
  if (ticked_enabled && *ticked_enabled != enabled) Invalidate();
  ticked_enabled = enabled;
  Collect();
  CheckMergedObservation();
  if (ideal) ApplyIdealMotors();
  MaskResets();
  const auto& hw = config.hardware;
  hardware::State state{};
  state.config_id = config_id;
  state.boot_id = boot_id;
  state.sequence = ++sequence;
  state.counters.device_reset_count = device_reset_count;
  state.epoch = epoch;
  state.sample_time_us = GatewayUs(latency);
  state.flags = hardware::kConfigured | (enabled ? hardware::kEnabled : 0u);
  // A simulated gateway's CAN bus slot, one bus per State in turn, as
  // Gateway::Tick and the simulated backends report it.
  state.health.can_bus_count = can_bus_count;
  state.health.can_bus_index =
      static_cast<std::uint8_t>(state.sequence % can_bus_count);
  state.health.can_bus = {.read_state = hardware::CanBusReadState::kSimulated};

  auto fill = [](auto& samples, auto& count, const auto& configs,
                 auto sample_of) {
    count =
        static_cast<std::uint16_t>(std::min(configs.size(), samples.size()));
    for (std::size_t i = 0; i < count; ++i) {
      samples[i] = sample_of(configs[i]);
    }
  };
  // A disconnected motor or CAN sensor reads as the gateway publishes a
  // device that stopped answering: hardware::MarkInvalid (every measurement
  // zero) of what its last frame left (StoppedFrame: its ages grown since,
  // its limit bits held for DiagnosticMaxAgeUs). Its temperature reads 0
  // once its signal is kTemperatureMaxAgeUs old, as PhoenixBackend reports
  // a stale one. A connected device carries its injected ages unchanged.
  const std::uint64_t sampled_us = Micros(sim.now());
  fill(state.motors, state.motor_count, hw.motors, [&](const auto& c) {
    const bool connected = Connected(Kind::kMotor, c.id);
    MotorAxis axis = ValueOr(motors, c.id, MotorAxis{});
    std::uint32_t fault_flags = ValueOr(motor_limit_flags, c.id, 0u);
    if (connected) {
      temperature_read_us[c.id] = sampled_us;
      last_frames[{Kind::kMotor, c.id}] = {
          .sample_time_us = state.sample_time_us,
          .position_age_us = axis.position_age_us,
          .velocity_age_us = axis.velocity_age_us,
          .fault_flags = fault_flags};
    } else {
      const LastFrame frame =
          StoppedFrame(Kind::kMotor, c.id, state.sample_time_us);
      axis.position_age_us = frame.position_age_us;
      axis.velocity_age_us = frame.velocity_age_us;
      fault_flags = frame.fault_flags;
      if (const auto read = temperature_read_us.find(c.id);
          read == temperature_read_us.end() ||
          sampled_us - read->second >= kTemperatureMaxAgeUs) {
        axis.temperature_c = 0;  // never read, or too old
      }
    }
    hardware::MotorSample sample{.id = c.id,
                                 .valid = true,
                                 .position_rot = axis.position,
                                 .velocity_rps = axis.velocity,
                                 .voltage = AppliedVoltage(c),
                                 .stator_current_a = axis.stator_current_a,
                                 .position_age_us = axis.position_age_us,
                                 .velocity_age_us = axis.velocity_age_us,
                                 .fault_flags = fault_flags,
                                 .temperature_c = axis.temperature_c,
                                 .supply_current_a = axis.supply_current_a};
    if (!connected || !Fresh(axis) || masked.contains({Kind::kMotor, c.id})) {
      hardware::MarkInvalid(sample);
    }
    return sample;
  });
  fill(state.sensors, state.sensor_count, hw.sensors, [&](const auto& c) {
    const bool connected = Connected(Kind::kCANcoder, c.id);
    SensorAxis axis = ValueOr(sensors, c.id, SensorAxis{});
    if (connected) {
      last_frames[{Kind::kCANcoder, c.id}] = {
          .sample_time_us = state.sample_time_us,
          .position_age_us = axis.position_age_us,
          .velocity_age_us = axis.velocity_age_us};
    } else {
      const LastFrame frame =
          StoppedFrame(Kind::kCANcoder, c.id, state.sample_time_us);
      axis.position_age_us = frame.position_age_us;
      axis.velocity_age_us = frame.velocity_age_us;
    }
    hardware::SensorSample sample{.id = c.id,
                                  .valid = true,
                                  .position_rot = axis.position,
                                  .velocity_rps = axis.velocity,
                                  .position_age_us = axis.position_age_us,
                                  .velocity_age_us = axis.velocity_age_us,
                                  .pitch_rot = axis.pitch_rot,
                                  .roll_rot = axis.roll_rot,
                                  .detected = axis.detected};
    if (!connected || !Fresh(axis)) {
      hardware::MarkInvalid(sample);
    }
    return sample;
  });
  fill(state.digital_inputs, state.digital_input_count, hw.digital_inputs,
       [&](const auto& c) {
         if (!Connected(Kind::kDigitalInput, c.id)) {
           return hardware::DigitalInputSample{c.id, false, false};
         }
         return hardware::DigitalInputSample{
             c.id, true, ValueOr(digital_inputs, c.id, false)};
       });
  fill(state.digital_outputs, state.digital_output_count, hw.digital_outputs,
       [&](const auto& c) {
         if (!Connected(Kind::kDigitalOutput, c.id)) {
           return hardware::DigitalOutputSample{c.id, false, false};
         }
         return hardware::DigitalOutputSample{
             c.id, true, ValueOr(applied_digital_outputs, c.id, false)};
       });
  fill(state.analog_inputs, state.analog_input_count, hw.analog_inputs,
       [&](const auto& c) {
         if (!Connected(Kind::kAnalogInput, c.id)) {
           return hardware::AnalogInputSample{.id = c.id};
         }
         return hardware::AnalogInputSample{
             .id = c.id,
             .valid = true,
             .voltage = ValueOr(analog_inputs, c.id, 0.0)};
       });
  fill(state.encoders, state.encoder_count, hw.encoders, [&](const auto& c) {
    if (!Connected(Kind::kEncoder, c.id)) {
      return hardware::EncoderSample{.id = c.id};
    }
    const Axis axis = ValueOr(encoders, c.id, Axis{});
    return hardware::EncoderSample{.id = c.id,
                                   .valid = true,
                                   .position_rot = axis.position,
                                   .velocity_rps = axis.velocity};
  });
  fill(state.pwm_outputs, state.pwm_output_count, hw.pwm_outputs,
       [&](const auto& c) {
         if (!Connected(Kind::kPwm, c.id)) {
           return hardware::PwmSample{c.id, false, 0.0};
         }
         return hardware::PwmSample{c.id, true,
                                    ValueOr(applied_pwm_outputs, c.id, 0.0)};
       });
  fill(state.leds, state.led_count, hw.leds, [&](const auto& c) {
    return hardware::LedSample{.id = c.id,
                               .valid = Connected(Kind::kCANdle, c.id)};
  });
  // Where the gateway applies it: after Backend::Read, before its masks.
  hardware::ReplaceNonFinite(state);
  MaskUnable(state);
  JudgeTotalLoss(state);

  if (lost_states > 0) {
    // The RoboRIO samples the Driver Station mode every tick whether or not
    // the packet arrives, so a mode change inside an outage still starts a
    // new generation.
    if (ds_packet) ds_mode.Observe(ds_packet->fms.flags, GatewayUs(latency));
    --lost_states;
    return;
  }
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
  sim.publish(hardware::kStateTopic, packet);
  ++states_sent;
  if (ds_packet) PublishDriverStation(*ds_packet);

  // In-process SimHardware knows the exact clock relation. Keep the normal
  // convergence gate, but publish truth rather than a one-way delay guess.
  // Its States are its own gateway's, which answers by construction.
  if (clock.Observe(state.boot_id, state.sample_time_us, Micros(sim.now()),
                    /*answers_probe=*/true)) {
    latest_sample_us = state.sample_time_us;
  }
  can_buses.Observe(state);
  ::bridge::BridgeStatus status{
      states_sent,
      0,
      0,
      0,
      ds_packets_sent,
      0,
      0,
      0,
      true,
      true,   // commissioned, as under --sim
      false,  // alert_error_link_lost: a State goes with each status
      false,  // alert_error_not_configured
      false,  // alert_error_uncommissioned
      false,  // alert_error_motor_fault: the mask is 0
      false,  // alert_warning_owner_timed_out: timed_out_mask is 0
      state.health.valid && state.health.brownout,
      clock.boot_id(),
      -gateway_offset.count() / 1000,
      clock.spread_us(),
      clock.resets_count(),
      clock.ignored_count(),
      static_cast<std::uint32_t>(clock.window_count()),
      clock.converged(),
      state.health.valid,
      (state.flags & hardware::kHardwareFault) != 0,
      false,  // alert_error_config_refused_enabled
      state.health.battery_v,
      state.health.brownout,
      false,  // alert_warning_can_bus_unread: can_buses.Fill
      0,      // can_bus_count: can_buses.Fill
      false,  // alert_error_protocol_mismatch
      0,
      0,
      0,
      state.counters.rejected_command_count,
      state.counters.neutralized_motor_count,
      state.counters.apply_failure_count,
      state.counters.device_reset_count,
      static_cast<::bridge::GatewayProgram>(state.build.program),
      state.build.dirty,
      protocol::kProtocolVersion,
      0,  // mismatched_protocol_version_id
      state.build.revision,
      0,
      0,
      0,  // socket_send_failures_count
      0,  // socket_reopens_count
      0,  // state_sequence_gaps_count
      0,  // state_decode_failures_count
      0};
  can_buses.Fill(status);
  sim.publish(::bridge::topics::kStatus, status);
}

// The tick's packet, sampled at its State's sample time: a gateway samples
// the Driver Station at its tick's start, no later than that tick's State
// and after the last one's, which Target's enable-spell gate relies on
// (ARCHITECTURE.md "Two processors").
void SimHardware::Impl::PublishDriverStation(
    driver_station::DriverStationData data) {
  data.sample_time_us = GatewayUs(latency);
  data.boot_id = boot_id;
  ds_mode.Stamp(data);
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  if (packet.size == 0) {
    throw std::invalid_argument(
        "SimHardware: the Driver Station packet does not encode");
  }
  sim.publish(hardware::kDriverStationTopic, packet);
  ++ds_packets_sent;
}

}  // namespace talos::testing
