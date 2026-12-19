#include "gateway.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "feedback.h"
#include "gate.h"

namespace talos::hardware {
namespace {
// Whether `c` addresses exactly the configured outputs, in manifest order, and
// drives none of them: motors neutral with zero demand and feedforward, digital
// outputs off, PWM outputs sending no pulse (a pulse of 0 is the centre pulse,
// which drives). The bridge forwards this merge while every node's devices
// layer flushes neutral.
bool DrivesNothing(const Command& c, const Config& config) {
  if (c.count != config.motors.size() ||
      c.digital_output_count != config.digital_outputs.size() ||
      c.pwm_output_count != config.pwm_outputs.size() ||
      c.led_count != config.leds.size()) {
    return false;
  }
  if (!CommandDrivesNothing(c)) return false;
  for (std::size_t i = 0; i < c.count; ++i) {
    if (c.motors[i].id != config.motors[i].id) return false;
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    if (c.digital_outputs[i].id != config.digital_outputs[i].id) return false;
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    if (c.pwm_outputs[i].id != config.pwm_outputs[i].id) return false;
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    if (c.leds[i].id != config.leds[i].id) return false;
  }
  return true;
}
}  // namespace

// Sizes `state_`'s device tables and CAN bus count to `config_` and gives each
// slot its device's id, in manifest order: what a Read under `config_` fills.
void Gateway::PlaceConfiguredDevices() {
  state_.motor_count = config_.motors.size();
  state_.sensor_count = config_.sensors.size();
  state_.digital_input_count = config_.digital_inputs.size();
  state_.digital_output_count = config_.digital_outputs.size();
  state_.analog_input_count = config_.analog_inputs.size();
  state_.encoder_count = config_.encoders.size();
  state_.pwm_output_count = config_.pwm_outputs.size();
  state_.led_count = config_.leds.size();
  state_.health.can_bus_count = static_cast<uint8_t>(CanBuses(config_).count);
  for (std::size_t i = 0; i < config_.motors.size(); ++i)
    state_.motors[i].id = config_.motors[i].id;
  for (std::size_t i = 0; i < config_.sensors.size(); ++i)
    state_.sensors[i].id = config_.sensors[i].id;
  for (std::size_t i = 0; i < config_.digital_inputs.size(); ++i)
    state_.digital_inputs[i].id = config_.digital_inputs[i].id;
  for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i)
    state_.digital_outputs[i].id = config_.digital_outputs[i].id;
  for (std::size_t i = 0; i < config_.analog_inputs.size(); ++i)
    state_.analog_inputs[i].id = config_.analog_inputs[i].id;
  for (std::size_t i = 0; i < config_.encoders.size(); ++i)
    state_.encoders[i].id = config_.encoders[i].id;
  for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i)
    state_.pwm_outputs[i].id = config_.pwm_outputs[i].id;
  for (std::size_t i = 0; i < config_.leds.size(); ++i)
    state_.leds[i].id = config_.leds[i].id;
}

void Gateway::MarkUnread(State& state) {
  for (auto& m : state.motors) MarkInvalid(m);
  for (auto& sensor : state.sensors) MarkInvalid(sensor);
  for (auto& input : state.digital_inputs) input.valid = false;
  for (auto& output : state.digital_outputs) output.valid = false;
  for (auto& input : state.analog_inputs) input.valid = false;
  for (auto& encoder : state.encoders) encoder.valid = false;
  for (auto& output : state.pwm_outputs) output.valid = false;
  for (auto& led : state.leds) led.valid = false;
  state.health.valid = false;
  state.health.can_bus = {};
}

Gateway::Gateway(Config config, Backend& backend, uint64_t boot_id)
    : config_{std::move(config)}, backend_{backend} {
  state_.config_id = ConfigurationId(config_);
  if (boot_id == 0) {
    throw std::invalid_argument("gateway boot ID must be nonzero");
  }
  state_.boot_id = boot_id;
  state_.epoch = 1;
  PlaceConfiguredDevices();
  configured_ = backend_.Configure(config_);
  configuration_fault_ = !configured_;
  if (!configured_) config_error_ = backend_.last_config_error();
  backend_.Neutral();
  unavailable_.clear();
  for (const uint16_t id : backend_.UnavailableDevices()) {
    MarkUnavailable(id, kRestoreInitialBackoffUs);
  }
}

Gateway::Gateway(Backend& backend, uint64_t boot_id) : backend_{backend} {
  if (boot_id == 0) {
    throw std::invalid_argument("gateway boot ID must be nonzero");
  }
  state_.boot_id = boot_id;
  state_.epoch = 1;
  configured_ = false;
  configuration_fault_ = false;
  backend_.Neutral();
}

void Gateway::Invalidate() {
  active_ = false;
  have_sequence_ = false;
  ++state_.epoch;
  backend_.Neutral();
}

void Gateway::ExpireCommand(uint64_t at_us) {
  if (active_ && (at_us < accepted_at_ || at_us < observed_at_ ||
                  at_us - accepted_at_ >= config_.command_timeout_us ||
                  at_us - observed_at_ >= config_.command_timeout_us)) {
    last_command_expiry_ = {last_command_expiry_.count + 1, at_us, observed_at_,
                            accepted_at_};
    Invalidate();
  }
}

bool Gateway::ApplyMotors(std::span<const MotorRequest> requests) {
  if (!backend_.Apply(requests)) return false;
  const auto failed = backend_.ApplyFailedDevices();
  // An empty motor configuration still allows independent DIO/PWM owners.
  return requests.empty() ||
         !std::all_of(requests.begin(), requests.end(), [&](const auto& r) {
           return std::find(failed.begin(), failed.end(), r.id) != failed.end();
         });
}

void Gateway::FailApply() {
  ++state_.counters.apply_failure_count;
  ++consecutive_apply_failures_;
  Invalidate();
}

// The rule is stated at its declaration (gateway.h). Why it exists: Decode
// refuses a whole State for one non-finite value (and raw encoding one for a
// non-finite current or temperature), so one device's NaN on the wire would
// read at the bridge as total loss. Why a CAN bus slot becomes a failed read
// rather than kNone: the bridge keeps a kNone slot's last report, however
// long the reads failed.
void ReplaceNonFinite(State& state) {
  const auto finite = [](double x) { return std::isfinite(x); };
  const auto finite_f32 = [](double x) {
    return std::isfinite(x) && std::isfinite(static_cast<float>(x));
  };
  const std::size_t motors =
      std::min<std::size_t>(state.motor_count, state.motors.size());
  for (std::size_t i = 0; i < motors; ++i) {
    auto& m = state.motors[i];
    if (!finite(m.position_rot) || !finite_f32(m.velocity_rps)) MarkInvalid(m);
    for (double* x : {&m.voltage, &m.stator_current_a, &m.temperature_c,
                      &m.supply_current_a}) {
      if (!finite(*x)) *x = 0;
    }
  }
  const std::size_t sensors =
      std::min<std::size_t>(state.sensor_count, state.sensors.size());
  for (std::size_t i = 0; i < sensors; ++i) {
    auto& sensor = state.sensors[i];
    if (!finite(sensor.position_rot) || !finite_f32(sensor.velocity_rps) ||
        !finite_f32(sensor.pitch_rot) || !finite_f32(sensor.roll_rot)) {
      MarkInvalid(sensor);
    }
  }
  const std::size_t analog_inputs = std::min<std::size_t>(
      state.analog_input_count, state.analog_inputs.size());
  for (std::size_t i = 0; i < analog_inputs; ++i) {
    auto& input = state.analog_inputs[i];
    if (!finite(input.voltage)) input = {input.id, false, 0, input.age_us};
  }
  const std::size_t encoders =
      std::min<std::size_t>(state.encoder_count, state.encoders.size());
  for (std::size_t i = 0; i < encoders; ++i) {
    auto& encoder = state.encoders[i];
    if (!finite(encoder.position_rot) || !finite_f32(encoder.velocity_rps)) {
      encoder = {encoder.id, false, 0, 0, encoder.age_us};
    }
  }
  const std::size_t pwm_outputs =
      std::min<std::size_t>(state.pwm_output_count, state.pwm_outputs.size());
  for (std::size_t i = 0; i < pwm_outputs; ++i) {
    auto& output = state.pwm_outputs[i];
    if (!finite_f32(output.output)) output = {output.id, false, 0};
  }
  if (!finite(state.health.battery_v)) {
    state.health.valid = false;
    state.health.battery_v = 0;
  }
  auto& bus = state.health.can_bus;
  if (!std::isfinite(bus.utilization_frac)) {
    bus.utilization_frac = 0;
    if (bus.read_state == CanBusReadState::kOk ||
        bus.read_state == CanBusReadState::kPending) {
      bus.read_state = CanBusReadState::kFailed;
    }
  }
}

// The backend judged each sample's status, value and isolation; the age bound
// is the gateway's, the same for every backend. Returns whether any configured
// motor or CAN sensor still has valid feedback (true with none configured)
// before the gateway's masks: false is total loss already, which Tick acts on
// before PollResets. Tick judges the State again after the masks.
bool Gateway::JudgeFeedbackAge() {
  const uint64_t bound = config_.command_timeout_us;
  const auto fresh = [bound](const auto& sample) {
    return FeedbackFresh(sample.position_age_us, bound) &&
           FeedbackFresh(sample.velocity_age_us, bound);
  };
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    auto& sample = state_.motors[i];
    sample.valid = sample.valid && fresh(sample);
  }
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    auto& sample = state_.sensors[i];
    sample.valid = sample.valid && fresh(sample);
  }
  return AnyFeedbackValid(state_);
}

// Total loss is judged on the State as published, the gateway's masks
// included (an unavailable, restoring or send-failed device, a follower or
// remote-feedback motor of one, a chain whose restore ends this tick): a
// reset of every motor and CAN sensor is total loss from the tick that finds
// it through the tick whose PollRestore ends the restore, whatever Read
// reported for a restoring device.
void Gateway::JudgeMaskedLoss(bool was_healthy) {
  if (healthy_ && !AnyFeedbackValid(state_)) {
    healthy_ = false;
    if (was_healthy || active_) Invalidate();
  }
  if (!healthy_) outputs_drive_from_ = state_.sample_time_us + 1;
}

void Gateway::Tick(uint64_t now, bool enabled) {
  // Every tick, whether or not its State reaches the link, so a consumer
  // that sees sequence + 1 knows it missed nothing in between.
  ++state_.sequence;
  state_.sample_time_us = now;
  tick_us_ = now;
  if (configuring_) {
    const auto status = backend_.PollConfigure();
    if (status == Backend::ConfigureStatus::kPending) {
      enabled_ = enabled;
      PlaceCanBusSlot();
      return;
    }
    configuring_ = false;
    if (status == Backend::ConfigureStatus::kDone) {
      CommitConfiguration(pending_config_);
    } else {
      configuration_fault_ = true;
      config_error_ = backend_.last_config_error();
      backend_.Neutral();
    }
  }
  if (tuning_pending_) {
    PollTuning();
  }
  // After the configure block: a configuration committed in this tick
  // (CommitConfiguration) sets the count this State's slot comes from.
  PlaceCanBusSlot();
  const uint8_t buses = state_.health.can_bus_count;
  const uint8_t bus_index = state_.health.can_bus_index;
  if (enabled != enabled_) {
    // An enable clears a fault only when its one cause is the apply-failure
    // latch of the configuration in force (a successful configure restarts
    // the count), so an enable retries that configuration's outputs. It
    // resets the count and nothing else: a failed configuration's fault
    // (configuration_fault_) survives every enable, and only a configuration
    // in force again clears it (CommitConfiguration, or an identical push of
    // the one still in force).
    if (enabled && !enabled_ &&
        consecutive_apply_failures_ >= kConsecutiveApplyFailureLimit) {
      consecutive_apply_failures_ = 0;
    }
    enabled_ = enabled;
    Invalidate();
  }
  ExpireCommand(clock_ != nullptr ? std::max(now, clock_()) : now);
  state_.sample_time_us = now;
  const bool was_healthy = healthy_;
  const bool read = configured_ && backend_.Read(state_);
  // The slot's place is the gateway's, whatever Read wrote over it.
  state_.health.can_bus_count = buses;
  state_.health.can_bus_index = bus_index;
  if (configured_) ReplaceNonFinite(state_);
  // A failed read pass, or no valid sample in what Read reported: total loss
  // before any mask, ended here so PollResets applies nothing more.
  healthy_ = configured_ && JudgeFeedbackAge() && read;
  read_us_ = clock_ != nullptr ? std::max(now, clock_()) : now;
  // Advance sample_time_us to read_us_ so the emitted State timestamp matches
  // the post-Read instant at which feedback was sampled and command expiry is
  // evaluated (avoiding a State that shows kCommandActive cleared at a
  // sample_time_us earlier than command_expiry_us).
  state_.sample_time_us = read_us_;
  ExpireCommand(read_us_);
  // Total loss starts a new epoch whether or not a command is in force: a
  // request built from a State before it must never drive after it.
  if (!healthy_ && (was_healthy || active_)) Invalidate();
  PollResets();
  JudgeMaskedLoss(was_healthy);
  if (tuning_pending_ && active_) Invalidate();
  // A watchdog stop is not a one-shot: with no accepted command in force,
  // refresh neutral every tick (as disabled/fault do) so a dropped neutral is
  // retried until a fresh command supersedes it.
  if (!active_ || !enabled_ || !config_.commissioned || faulted() ||
      !healthy_ || !configured_ || tuning_pending_) {
    backend_.Neutral();
  }
}

void Gateway::PlaceCanBusSlot() {
  const uint8_t buses = state_.health.can_bus_count;
  state_.health.can_bus_index =
      buses == 0 ? 0 : static_cast<uint8_t>(state_.sequence % buses);
  state_.health.can_bus = {};
}

bool Gateway::Accept(const Command& c, uint64_t sequence, uint64_t now) {
  // Wrong whether or not the gateway takes commands now: another identity, an
  // expired or future observation, a replayed sequence or another manifest
  // size; then another epoch.
  const uint64_t check_now = clock_ != nullptr ? std::max(now, clock_()) : now;
  const bool matched_but_epoch =
      c.config_id == state_.config_id && c.boot_id == state_.boot_id &&
      c.observed_time_us <= state_.sample_time_us &&
      c.observed_time_us <= check_now &&
      check_now - c.observed_time_us < config_.command_timeout_us &&
      !(have_sequence_ && sequence <= state_.last_command_sequence) &&
      c.count == config_.motors.size();
  const bool mismatched = !matched_but_epoch || c.epoch != state_.epoch;
  // A neutral the bridge built from a State read before this epoch began,
  // with no command accepted since: an enable or a disable, for example,
  // starts the epoch in the tick that drains it. Refusing it is the epoch
  // rule working, not a rejection, so it is not counted. Epoch 0 is never
  // issued.
  const bool superseded_neutral = matched_but_epoch && c.epoch != 0 &&
                                  c.epoch < state_.epoch && !active_ &&
                                  DrivesNothing(c, config_);
  if (!configured_ || !config_.commissioned || !enabled_) {
    // While the robot cannot drive, every node flushes neutral and the bridge
    // keeps forwarding the merge. Refusing that is this gate working, not a
    // rejection: counting it would bury the real ones.
    if (!superseded_neutral && (mismatched || !DrivesNothing(c, config_))) {
      ++state_.counters.rejected_command_count;
    }
    return false;
  }
  if (faulted() || configuring_ || tuning_pending_ || !healthy_ || mismatched) {
    // During total loss, a latched fault, or an in-progress configure/tuning
    // every node flushes neutral (the State carries the hardware fault or
    // unconfigured flags) and the bridge forwards the merge with that state's
    // own epoch: refusing that is the gate working too.
    const bool loss_neutral =
        (!healthy_ || faulted() || configuring_ || tuning_pending_) &&
        !mismatched && DrivesNothing(c, config_);
    if (!superseded_neutral && !loss_neutral) {
      ++state_.counters.rejected_command_count;
    }
    return false;
  }
  // Motor `i` may drive on this command only with valid feedback, observed
  // after the last State in which it could not drive and after the last
  // State of total loss: a failed read pass is total loss whatever samples
  // the backend left valid.
  const auto may_drive = [&](std::size_t i) {
    return MotorFeedbackValid(config_.motors, state_, i) &&
           c.observed_time_us >= motor_drives_from_[i] &&
           c.observed_time_us >= outputs_drive_from_;
  };
  // Structure errors reject the transaction; range/feedback errors isolate a
  // motor.
  std::array<MotorRequest, kMaxMotors> requests{};
  for (std::size_t i = 0; i < c.count; ++i) {
    const auto& r = c.motors[i];
    const auto& m = config_.motors[i];
    if (r.id != m.id || r.slot > 2 || r.mode > kLastMode) {
      ++state_.counters.rejected_command_count;
      return false;
    }
    requests[i] = r;
    const double ff_limit =
        IsTorqueCurrentMode(r.mode) ? m.max_torque_current_a : m.max_voltage;
    const bool invalid =
        (r.mode != Mode::kNeutral && !may_drive(i)) ||
        !std::isfinite(r.demand) || !std::isfinite(r.feedforward_v) ||
        std::abs(r.feedforward_v) > ff_limit ||
        (r.mode == Mode::kDutyCycle && std::abs(r.demand) > 1) ||
        (r.mode == Mode::kVoltage && std::abs(r.demand) > m.max_voltage) ||
        (IsVelocityMode(r.mode) && std::abs(r.demand) > m.max_velocity_rps) ||
        (IsPositionMode(r.mode) && m.soft_limits &&
         (r.demand < m.reverse_limit_rot || r.demand > m.forward_limit_rot)) ||
        (IsTorqueCurrentMode(r.mode) && !TorqueCurrentAllowed(m, r)) ||
        (!IsClosedLoopMode(r.mode) && r.feedforward_v != 0);
    if (invalid) requests[i] = MotorRequest{m.id, Mode::kNeutral, 0, 0, 0};
  }
  // Resolve followers after every master has been sanitized (gate.h).
  ResolveFollowers({config_.motors.data(), c.count}, {requests.data(), c.count},
                   may_drive);
  if (c.digital_output_count != config_.digital_outputs.size() ||
      c.pwm_output_count != config_.pwm_outputs.size() ||
      c.led_count != config_.leds.size()) {
    ++state_.counters.rejected_command_count;
    return false;
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    if (c.digital_outputs[i].id != config_.digital_outputs[i].id) {
      ++state_.counters.rejected_command_count;
      return false;
    }
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    const auto& p = c.pwm_outputs[i];
    if (p.id != config_.pwm_outputs[i].id || p.mode > kLastPwmMode ||
        (p.mode == PwmMode::kPulse &&
         (!std::isfinite(p.output) || p.output < -1.0 || p.output > 1.0))) {
      ++state_.counters.rejected_command_count;
      return false;
    }
  }
  constexpr uint32_t kOnboardLedCount = 8;
  constexpr float kMaxLedRateHz = 1000.0f;
  for (std::size_t i = 0; i < c.led_count; ++i) {
    const auto& l = c.leds[i];
    const uint32_t total_leds = kOnboardLedCount + config_.leds[i].led_count;
    const bool animated = l.mode != LedMode::kOff && l.mode != LedMode::kSolid;
    if (l.id != config_.leds[i].id || l.mode > kLastLedMode ||
        (l.mode != LedMode::kOff &&
         (l.start_index >= total_leds ||
          (l.count != 0 &&
           static_cast<uint32_t>(l.start_index) + l.count > total_leds))) ||
        (animated && (!std::isfinite(l.rate_hz) || l.rate_hz <= 0.0f ||
                      l.rate_hz > kMaxLedRateHz))) {
      ++state_.counters.rejected_command_count;
      return false;
    }
  }
  for (std::size_t i = 0; i < c.count; ++i) {
    if (requests[i].mode == Mode::kNeutral && requests[i] != c.motors[i])
      ++state_.counters.neutralized_motor_count;
  }
  auto digital_outputs = c.digital_outputs;
  auto pwm_outputs = c.pwm_outputs;
  auto leds = c.leds;
  for (std::size_t i = 0; i < c.led_count; ++i) {
    if (leds[i].mode == LedMode::kOff || DeviceUnavailable(config_.leds[i].id))
      leds[i] = LedRequest{leds[i].id};
  }
  if (c.observed_time_us < outputs_drive_from_) {
    for (std::size_t i = 0; i < c.digital_output_count; ++i)
      digital_outputs[i] = DigitalOutputRequest{digital_outputs[i].id};
    for (std::size_t i = 0; i < c.pwm_output_count; ++i)
      pwm_outputs[i] = PwmRequest{pwm_outputs[i].id};
    for (std::size_t i = 0; i < c.led_count; ++i)
      leds[i] = LedRequest{leds[i].id};
  }
  if (!ApplyMotors({requests.data(), c.count}) ||
      !backend_.ApplyOutputs({digital_outputs.data(), c.digital_output_count},
                             {pwm_outputs.data(), c.pwm_output_count},
                             {leds.data(), c.led_count})) {
    FailApply();
    return false;
  }
  last_requests_ = requests;
  active_ = true;
  have_sequence_ = true;
  accepted_at_ = check_now;
  observed_at_ = c.observed_time_us;
  state_.last_command_sequence = sequence;
  // Device-local send failures quarantine only the failed chain; the rest of
  // this command stays applied.
  if (IsolateFailedMotors()) {
    MaskUnavailable();
    NeutralUnavailable();
    // The Endpoint publishes the State as Accept leaves it.
    JudgeMaskedLoss(true);
  }
  if (active_) consecutive_apply_failures_ = 0;
  return active_;
}
State Gateway::snapshot() const {
  State s = state_;
  if (!configured_) MarkUnread(s);
  // A motor or CAN sensor sample marked invalid carries zero in every
  // measured field, wherever it was invalidated (the backend, the age bound,
  // a mask), so no reader takes a frozen value for a measurement. Only the
  // published copy: reset detection skips invalid samples either way.
  for (auto& m : s.motors) {
    if (!m.valid) MarkInvalid(m);
  }
  for (auto& sensor : s.sensors) {
    if (!sensor.valid) MarkInvalid(sensor);
  }
  ReplaceNonFinite(s);
  s.flags = (configured_ && config_.commissioned ? kConfigured : 0u) |
            (configured_ && enabled_ ? kEnabled : 0u) |
            (active_ ? kCommandActive : 0u) |
            (faulted() || (!healthy_ && configured_) ? kHardwareFault : 0u);
  return s;
}

namespace detail {
CommandIdentity CurrentCommandIdentity(const Gateway& gateway) {
  const auto state = gateway.snapshot();
  return {state.config_id,
          state.boot_id,
          state.epoch,
          state.sample_time_us,
          gateway.config().motors.size(),
          gateway.config().command_timeout_us};
}

bool RefusedOnIdentity(const Command& c, const CommandIdentity& id,
                       uint64_t now_us) {
  return c.config_id != id.config_id || c.boot_id != id.boot_id ||
         c.epoch != id.epoch || c.count != id.motor_count ||
         c.observed_time_us > id.sample_time_us ||
         (c.observed_time_us <= now_us &&
          now_us - c.observed_time_us >= id.command_timeout_us);
}
}  // namespace detail
}  // namespace talos::hardware
