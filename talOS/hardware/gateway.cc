#include "gateway.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <utility>

#include "config_wire.h"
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

// Sizes `state`'s device tables and CAN bus count to `config` and gives each
// slot its device's id, in manifest order: what a Read under `config` fills.
void PlaceConfiguredDevices(State& state, const Config& config) {
  state.motor_count = config.motors.size();
  state.sensor_count = config.sensors.size();
  state.digital_input_count = config.digital_inputs.size();
  state.digital_output_count = config.digital_outputs.size();
  state.analog_input_count = config.analog_inputs.size();
  state.encoder_count = config.encoders.size();
  state.pwm_output_count = config.pwm_outputs.size();
  state.led_count = config.leds.size();
  state.health.can_bus_count = static_cast<uint8_t>(CanBuses(config).count);
  for (std::size_t i = 0; i < config.motors.size(); ++i)
    state.motors[i].id = config.motors[i].id;
  for (std::size_t i = 0; i < config.sensors.size(); ++i)
    state.sensors[i].id = config.sensors[i].id;
  for (std::size_t i = 0; i < config.digital_inputs.size(); ++i)
    state.digital_inputs[i].id = config.digital_inputs[i].id;
  for (std::size_t i = 0; i < config.digital_outputs.size(); ++i)
    state.digital_outputs[i].id = config.digital_outputs[i].id;
  for (std::size_t i = 0; i < config.analog_inputs.size(); ++i)
    state.analog_inputs[i].id = config.analog_inputs[i].id;
  for (std::size_t i = 0; i < config.encoders.size(); ++i)
    state.encoders[i].id = config.encoders[i].id;
  for (std::size_t i = 0; i < config.pwm_outputs.size(); ++i)
    state.pwm_outputs[i].id = config.pwm_outputs[i].id;
  for (std::size_t i = 0; i < config.leds.size(); ++i)
    state.leds[i].id = config.leds[i].id;
}

void MarkUnread(State& state) {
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
}  // namespace

Gateway::Gateway(Config config, Backend& backend, uint64_t boot_id)
    : config_{std::move(config)}, backend_{backend} {
  state_.config_id = ConfigurationId(config_);
  if (boot_id == 0) {
    throw std::invalid_argument("gateway boot ID must be nonzero");
  }
  state_.boot_id = boot_id;
  state_.epoch = 1;
  PlaceConfiguredDevices(state_, config_);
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
bool Gateway::Reconfigure(const Config& config) {
  if (configuring_) return false;
  // Repeated pushes never touch devices, including after a restart enabled
  // and while a restore's worker owns the devices it restores.
  if (configured_ && config == config_) {
    if (enabled_ && faulted()) return false;
    configuration_fault_ = false;
    consecutive_apply_failures_ = 0;
    config_error_.reset();
    return true;
  }
  if (restoring_) return false;
  if (enabled_) {
    RecordEnabledRefusal(config);
    return false;
  }
  if (!IsValid(config) || !CheckCeilingsInto(config, {})) {
    configuration_fault_ = true;
    return false;
  }
  // Neutralize outputs BEFORE changing devices so no stale setpoint survives
  // across the device change. Neutral is a nonblocking one-shot.
  backend_.Neutral();
  if (!backend_.Configure(config)) {
    configured_ = false;
    configuration_fault_ = true;
    config_error_ = backend_.last_config_error();
    backend_.Neutral();
    return false;
  }
  CommitConfiguration(config);
  return true;
}

bool Gateway::BeginReconfigure(const Config& config) {
  if (configuring_) return false;
  if (configured_ && config == config_) return Reconfigure(config);
  if (restoring_) return false;
  if (enabled_) {
    RecordEnabledRefusal(config);
    return false;
  }
  if (!IsValid(config) || !CheckCeilingsInto(config, {})) return false;
  Invalidate();
  configured_ = false;
  healthy_ = false;
  pending_config_ = config;
  configuring_ = true;
  backend_.BeginConfigure(pending_config_);
  return true;
}

void Gateway::CommitConfiguration(const Config& config) {
  config_ = config;
  state_.config_id = TryConfigurationId(config_);
  PlaceConfiguredDevices(state_, config_);
  configured_ = true;
  configuration_fault_ = false;
  consecutive_apply_failures_ = 0;
  config_error_.reset();
  unavailable_.clear();
  // The slots now name this configuration's devices.
  restore_timers_.fill(RestoreTimer{});
  for (const uint16_t id : backend_.UnavailableDevices()) {
    MarkUnavailable(id, state_.sample_time_us + kRestoreInitialBackoffUs);
  }
  last_requests_.fill(MotorRequest{});
  motor_drives_from_.fill(0);
  position_reference_.fill(PositionReference{});
  // What the slots hold was read under the old configuration, maybe for
  // other devices: nothing is a sample until this one's first Read.
  MarkUnread(state_);
  Invalidate();
}
void Gateway::RecordEnabledRefusal(const Config& refused) {
  const uint64_t refused_id = TryConfigurationId(refused);
  last_enabled_refusal_ = {last_enabled_refusal_.count + 1, refused_id,
                           configured_ ? state_.config_id : 0};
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
bool Gateway::DeviceUnavailable(uint16_t id) const {
  return std::find(unavailable_.begin(), unavailable_.end(), id) !=
         unavailable_.end();
}

Gateway::RestoreTimer* Gateway::RestoreTimerOf(uint16_t id) {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].id == id) return &restore_timers_[i];
  }
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    if (config_.sensors[i].id == id) return &restore_timers_[kMaxMotors + i];
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    if (config_.leds[i].id == id) {
      return &restore_timers_[kMaxMotors + kMaxSensors + i];
    }
  }
  return nullptr;
}

bool Gateway::WithinRepeatRestoreWindow(const RestoreTimer& timer,
                                        uint64_t now_us) {
  return timer.has_restored && now_us - std::min(now_us, timer.restored_at_us) <
                                   kRepeatRestoreWindowUs;
}

void Gateway::MarkUnavailable(uint16_t id, uint64_t retry_at_us) {
  if (!DeviceUnavailable(id)) {
    if (unavailable_.size() == unavailable_.capacity()) return;
    unavailable_.push_back(id);
  }
  if (RestoreTimer* timer = RestoreTimerOf(id); timer != nullptr) {
    timer->retry_at_us = retry_at_us;
    timer->backoff_us = kRestoreInitialBackoffUs;
  }
}

void Gateway::MaskMotor(std::size_t i) {
  state_.motors[i].valid = false;
  // Its frame may restart before it returns: the first sample after that
  // is a new reference, not a jump from this one.
  position_reference_[i].valid = false;
}

void Gateway::MaskUnavailable() {
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    if (DeviceUnavailable(config_.sensors[i].id))
      state_.sensors[i].valid = false;
  }
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    if (DeviceUnavailable(config_.leds[i].id)) state_.leds[i].valid = false;
  }
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& motor = config_.motors[i];
    if (DeviceUnavailable(motor.id) ||
        (UsesCANcoder(motor.feedback) &&
         DeviceUnavailable(motor.feedback_sensor_id))) {
      MaskMotor(i);
    }
  }
  MaskFollowersAndDriveCutoffs(
      config_.motors, state_, [&](std::size_t i) { MaskMotor(i); },
      [&](std::size_t i, uint64_t drives_from_us) {
        motor_drives_from_[i] = drives_from_us;
      });
}

bool Gateway::MayDrive(std::size_t i) const {
  return MotorMayDrive(config_.motors, state_, i);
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

void Gateway::NeutralUnavailable() {
  // A neutral pass may expose another failing motor. A pass that does not
  // end here added a configured motor to unavailable_ (IsolateFailedMotors
  // returns true only then), which nothing in the loop removes, so at most
  // one pass more than the motor count runs. Past that bound nothing has
  // isolated the failing motors, and every output goes neutral.
  for (std::size_t pass = 0; pass <= config_.motors.size(); ++pass) {
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (!MayDrive(i)) {
        last_requests_[i] = MotorRequest{config_.motors[i].id, Mode::kNeutral};
      }
    }
    if (!active_) return;
    if (!ApplyMotors({last_requests_.data(), config_.motors.size()})) {
      FailApply();
      return;
    }
    if (!IsolateFailedMotors()) return;
    MaskUnavailable();
  }
  if (active_) FailApply();
}

bool Gateway::IsolateFailedMotors() {
  const uint64_t now = state_.sample_time_us;
  bool isolated = false;
  bool unmasked = false;
  for (const auto id : backend_.ApplyFailedDevices()) {
    const bool motor =
        std::any_of(config_.motors.begin(), config_.motors.end(),
                    [id](const MotorConfig& m) { return m.id == id; });
    if (!motor || DeviceUnavailable(id)) continue;
    // The set has room for every configured motor and CAN sensor; only ids a
    // backend named outside the configuration can fill it.
    if (unavailable_.size() == unavailable_.capacity()) {
      unmasked = true;
      continue;
    }
    // Same quarantine as a device reset: masked, dependents neutral, restored
    // with backoff, and only a post-isolation observation re-authorizes it.
    restoring_ids_.erase_value(id);
    RestoreTimer* timer = RestoreTimerOf(id);
    if (timer == nullptr) {
      unmasked = true;
      continue;
    }
    if (!WithinRepeatRestoreWindow(*timer, now)) {
      // A first failure (or outside the sustained-healthy window): restored
      // at once.
      MarkUnavailable(id, now);
    } else {
      // It failed again inside kRepeatRestoreWindowUs of its last restore
      // (even if driving sends succeeded in between): retried as a failed
      // restore is, after its backoff, which doubles.
      unavailable_.push_back(id);
      timer->retry_at_us = now + timer->backoff_us;
      timer->backoff_us = std::min(timer->backoff_us * 2, kRestoreMaxBackoffUs);
    }
    // Isolated means masked from now on: what NeutralUnavailable's passes
    // count as progress.
    if (DeviceUnavailable(id)) {
      isolated = true;
    } else {
      unmasked = true;
    }
  }
  // A failing motor left unmasked is not held neutral (MayDrive), so its
  // failure is a global one: every output neutral.
  if (unmasked) FailApply();
  return isolated;
}

void Gateway::PollResets() {
  if (!configured_) return;
  if (restoring_) {
    const auto result = backend_.PollRestore();
    if (result != Backend::RestoreStatus::kPending) {
      restoring_ = false;
      // This tick's State was read before the restore ended, whatever the
      // backend reported for the chain in it. Masked here, the chain may
      // drive again only on a command observing a State read after the
      // restore (MaskUnavailable sets motor_drives_from_ past this one).
      for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
        if (std::find(restoring_ids_.begin(), restoring_ids_.end(),
                      config_.sensors[i].id) != restoring_ids_.end()) {
          state_.sensors[i].valid = false;
        }
      }
      for (std::size_t i = 0; i < config_.leds.size(); ++i) {
        if (std::find(restoring_ids_.begin(), restoring_ids_.end(),
                      config_.leds[i].id) != restoring_ids_.end()) {
          state_.leds[i].valid = false;
        }
      }
      for (std::size_t i = 0; i < config_.motors.size(); ++i) {
        if (RestoredWith(config_.motors, i, restoring_ids_)) MaskMotor(i);
      }
      const uint64_t now = state_.sample_time_us;
      if (result == Backend::RestoreStatus::kDone) {
        const auto remaining = backend_.UnavailableDevices();
        unavailable_.erase_if([&](uint16_t id) {
          return std::find(restoring_ids_.begin(), restoring_ids_.end(), id) !=
                     restoring_ids_.end() &&
                 std::find(remaining.begin(), remaining.end(), id) ==
                     remaining.end();
        });
        for (auto id : remaining) {
          if (!DeviceUnavailable(id)) {
            MarkUnavailable(id, now + kRestoreInitialBackoffUs);
          }
        }
      }
      // A restored device keeps its backoff and records when its restore
      // ended (a send failure or reset within kRepeatRestoreWindowUs waits
      // out that backoff); one this restore left unavailable is retried after
      // it, and it doubles. A device reset or isolated during the restore left
      // restoring_ids_ and keeps the schedule that gave it.
      for (const auto id : restoring_ids_) {
        RestoreTimer* timer = RestoreTimerOf(id);
        if (timer == nullptr) continue;
        timer->restored_at_us = now;
        timer->has_restored = true;
        if (!DeviceUnavailable(id)) continue;
        timer->retry_at_us = now + timer->backoff_us;
        timer->backoff_us =
            std::min(timer->backoff_us * 2, kRestoreMaxBackoffUs);
      }
    }
  }
  // Keep detecting new resets even while a previous device is being restored.
  std::vector<uint16_t> reset_ids;
  if (!backend_.PollDeviceResets(reset_ids)) reset_ids.clear();
  FindPositionJumps(reset_ids);
  bool unknown_reset = false;
  if (!reset_ids.empty()) {
    const uint64_t now = state_.sample_time_us;
    state_.counters.device_reset_count += reset_ids.size();
    for (auto id : reset_ids) {
      const bool was_restoring =
          std::find(restoring_ids_.begin(), restoring_ids_.end(), id) !=
          restoring_ids_.end();
      if (was_restoring) restoring_ids_.erase_value(id);
      const bool already_unavailable = DeviceUnavailable(id);
      RestoreTimer* timer = RestoreTimerOf(id);
      if (timer == nullptr) {
        // Unknown device id has no restore slot: fail closed by neutralizing
        // all outputs instead of aliasing another device's restore timer.
        unknown_reset = true;
        continue;
      }
      if (already_unavailable && !was_restoring) {
        // Already masked and waiting out its scheduled restore: preserve the
        // schedule so flapping resets neither bypass backoff nor defer a due
        // retry forever.
        continue;
      }
      if (!WithinRepeatRestoreWindow(*timer, now)) {
        // First reset (or outside kRepeatRestoreWindowUs): restore at once.
        // If it interrupted an in-flight restore, record this attempt so
        // further resets inside the window back off rather than spinning.
        if (was_restoring) {
          timer->restored_at_us = now;
          timer->has_restored = true;
        }
        MarkUnavailable(id, now);
      } else {
        // Repeat reset inside kRepeatRestoreWindowUs: rate-limit restores by
        // exponential backoff while keeping the device isolated and neutral.
        if (!already_unavailable) {
          if (unavailable_.size() == unavailable_.capacity()) continue;
          unavailable_.push_back(id);
        }
        if (was_restoring) {
          timer->restored_at_us = now;
          timer->has_restored = true;
        }
        timer->retry_at_us = now + timer->backoff_us;
        timer->backoff_us =
            std::min(timer->backoff_us * 2, kRestoreMaxBackoffUs);
      }
    }
  }
  if (unknown_reset) Invalidate();
  MaskUnavailable();
  // A motor that cannot drive goes neutral in this tick, not at the next
  // command: between commands the backend keeps the last request it sent.
  bool neutralize = !reset_ids.empty();
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    neutralize = neutralize ||
                 (last_requests_[i].mode != Mode::kNeutral && !MayDrive(i));
  }
  if (neutralize) NeutralUnavailable();
  // One restore at a time, of every unavailable device whose own retry time
  // has come; the others stay masked until theirs.
  if (!restoring_) {
    restoring_ids_.clear();
    for (const auto id : unavailable_) {
      const RestoreTimer* timer = RestoreTimerOf(id);
      if (timer != nullptr && state_.sample_time_us >= timer->retry_at_us) {
        restoring_ids_.push_back(id);
      }
    }
    if (!restoring_ids_.empty()) {
      restoring_ = true;
      ++restore_attempt_count_;
      backend_.BeginRestoreAfterReset(restoring_ids_);
    }
  }
}

// A TalonFX reset restarts its rotor position at zero wherever the mechanism
// is, and Phoenix can deliver the restarted position frames before
// HasResetOccurred() reports the reset. A rotor-feedback motor (always a
// "rezero" position frame) whose valid position moved farther since its last
// valid sample than kMaxRotorRps allows is therefore a reset too. The
// interval runs from the earliest time the earlier sample can have been taken
// (the start of its tick, before its Read reported the age, minus that age),
// so a held frame, a gap of invalid samples or a late read widens the bound
// instead of tripping it, to when this tick's feedback was read. A step is
// taken modulo kPositionSpanRot, so a wrap of Phoenix's fixed-point position is
// never a jump. Remote CANcoder motors are not checked: the gateway cannot tell
// an absolute frame from a rezero one, and their position can step legitimately
// when the TalonFX's remote sensor frames resume.
void Gateway::FindPositionJumps(std::vector<uint16_t>& reset_ids) {
  if (!backend_.PositionsArePhysical()) return;
  const uint64_t now = tick_us_;
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    const auto& sample = state_.motors[i];
    auto& reference = position_reference_[i];
    // An invalid sample keeps the reference, so a reset is still caught when
    // feedback returns; a masked motor's reference is dropped when masked.
    if (m.feedback != Feedback::kRotor || DeviceUnavailable(m.id) ||
        !sample.valid || !std::isfinite(sample.position_rot) ||
        std::find(reset_ids.begin(), reset_ids.end(), m.id) !=
            reset_ids.end()) {
      continue;
    }
    if (reference.valid && read_us_ >= reference.earliest_us) {
      // Phoenix applies only SensorToMechanismRatio to rotor feedback; the
      // physics simulator divides by both ratios, faster when the rotor
      // ratio is below 1.
      const double rotor_per_mechanism =
          m.sensor_to_mechanism_ratio * std::min(1.0, m.rotor_to_sensor_ratio);
      const double interval_s =
          static_cast<double>(read_us_ - reference.earliest_us +
                              kPositionJumpSlackUs) *
          1e-6;
      const double step = std::remainder(
          sample.position_rot - reference.position_rot, kPositionSpanRot);
      if (std::abs(step) > kMaxRotorRps / rotor_per_mechanism * interval_s) {
        reset_ids.push_back(m.id);
        reference.valid = false;
        continue;
      }
    }
    reference = {
        .valid = true,
        .position_rot = sample.position_rot,
        .earliest_us = now - std::min<uint64_t>(now, sample.position_age_us)};
  }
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
  ExpireCommand(now);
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
  // A watchdog stop is not a one-shot: with no accepted command in force,
  // refresh neutral every tick (as disabled/fault do) so a dropped neutral is
  // retried until a fresh command supersedes it.
  if (!active_ || !enabled_ || !config_.commissioned || faulted() ||
      !healthy_ || !configured_) {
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
  if (faulted() || configuring_ || !healthy_ || mismatched) {
    // During total loss, a latched fault, or an in-progress configure every
    // node flushes neutral (the State carries the hardware fault or
    // unconfigured flags) and the bridge forwards the merge with that state's
    // own epoch: refusing that is the gate working too.
    const bool loss_neutral = (!healthy_ || faulted() || configuring_) &&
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

ConfigAckPayload BuildCompletedConfigAck(
    const Gateway& gateway, uint64_t config_id, bool ok,
    std::optional<uint64_t> enabled_refusals_before,
    const char* fallback_reason) {
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  if (ok) {
    ack.status = ConfigAckStatus::kOk;
    return ack;
  }
  ack.status = ConfigAckStatus::kBackendFailed;
  // Compact "device: cause" summary so both survive truncation to the 64-byte
  // reason; snprintf always NUL-terminates.
  const auto& refusal = gateway.last_enabled_refusal();
  const auto& error = gateway.config_error();
  if (enabled_refusals_before.has_value() &&
      refusal.count != *enabled_refusals_before &&
      refusal.refused_id == config_id) {
    std::snprintf(ack.reason, sizeof(ack.reason),
                  "disable to accept the new configuration");
  } else if (error.has_value()) {
    std::snprintf(ack.reason, sizeof(ack.reason), "%s: %s",
                  error->device_name.c_str(), error->message.c_str());
  } else if (fallback_reason != nullptr) {
    std::snprintf(ack.reason, sizeof(ack.reason), "%s", fallback_reason);
  }
  return ack;
}

ConfigAckPayload BuildRejectedConfigAck(uint64_t config_id,
                                        ConfigAssembler::Status status,
                                        const char* reason) {
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  if (status == ConfigAssembler::Status::kCeilingExceeded) {
    ack.status = ConfigAckStatus::kCeilingExceeded;
  } else if (status == ConfigAssembler::Status::kCrcMismatch) {
    ack.status = ConfigAckStatus::kInvalidCrc;
  } else {
    ack.status = ConfigAckStatus::kMalformed;
  }
  if (reason != nullptr) {
    std::snprintf(ack.reason, sizeof(ack.reason), "%s", reason);
  }
  return ack;
}
}  // namespace detail
}  // namespace talos::hardware
