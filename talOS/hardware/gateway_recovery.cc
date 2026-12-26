#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "config_wire.h"
#include "gate.h"
#include "gateway.h"
#include "tuning.h"

namespace talos::hardware {

bool Gateway::Reconfigure(const Config& config) {
  if (configuring_ || tuning_pending_) return false;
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
  if (configuring_ || tuning_pending_) return false;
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
  tuning_pending_ = false;
  completed_tuning_ack_.reset();
  config_ = config;
  state_.config_id = TryConfigurationId(config_);
  PlaceConfiguredDevices();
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

bool Gateway::PrepareTuningRequest(const MotorTuningRequest& req,
                                   MotorTuningAck& ack) const {
  ack = {};
  ack.config_id = state_.config_id;
  ack.boot_id = state_.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  if (configuring_ || restoring_ || tuning_pending_) {
    ack.status = TuningAckStatus::kBusyConfiguring;
    return false;
  }
  if (!configured_ || req.config_id != state_.config_id ||
      req.boot_id != state_.boot_id) {
    ack.status = TuningAckStatus::kRefusedIdentity;
    return false;
  }
  if (enabled_) {
    ack.status = TuningAckStatus::kRefusedEnabled;
    return false;
  }
  const MotorConfig* found = nullptr;
  for (const auto& motor : config_.motors) {
    if (motor.id == req.motor_id) {
      found = &motor;
      break;
    }
  }
  if (found == nullptr) {
    ack.status = TuningAckStatus::kUnknownMotor;
    return false;
  }
  if (!ValidateMotorTuning(*found, req)) {
    ack.status = TuningAckStatus::kInvalidValue;
    return false;
  }
  return true;
}

MotorTuningAck Gateway::ApplyTuning(const MotorTuningRequest& req) {
  MotorTuningAck ack{};
  if (!PrepareTuningRequest(req, ack)) return ack;
  if (!backend_.ApplyMotorTuning(req, ack)) {
    ack.config_id = state_.config_id;
    ack.boot_id = state_.boot_id;
    ack.sequence = req.sequence;
    ack.motor_id = req.motor_id;
    ack.slot = req.slot;
    if (ack.status != TuningAckStatus::kBusyConfiguring) {
      ack.status = TuningAckStatus::kBackendFailed;
    }
    return ack;
  }
  ack.config_id = state_.config_id;
  ack.boot_id = state_.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  ack.status = TuningAckStatus::kOk;
  return ack;
}

bool Gateway::BeginApplyTuning(const MotorTuningRequest& req,
                               MotorTuningAck& out_ack) {
  if (!PrepareTuningRequest(req, out_ack)) return false;
  backend_.Neutral();
  if (!backend_.BeginApplyMotorTuning(req, out_ack)) {
    out_ack.config_id = state_.config_id;
    out_ack.boot_id = state_.boot_id;
    out_ack.sequence = req.sequence;
    out_ack.motor_id = req.motor_id;
    out_ack.slot = req.slot;
    if (out_ack.status != TuningAckStatus::kBusyConfiguring) {
      out_ack.status = TuningAckStatus::kBackendFailed;
    }
    return false;
  }
  pending_tuning_request_ = req;
  tuning_pending_ = true;
  completed_tuning_ack_.reset();
  PollTuning();
  return true;
}

void Gateway::PollTuning() {
  if (!tuning_pending_) return;
  MotorTuningAck ack{};
  const auto status = backend_.PollApplyMotorTuning(ack);
  if (status == Backend::TuningStatus::kPending) return;
  tuning_pending_ = false;
  if (status == Backend::TuningStatus::kIdle) return;
  ack.config_id = state_.config_id;
  ack.boot_id = state_.boot_id;
  ack.sequence = pending_tuning_request_.sequence;
  ack.motor_id = pending_tuning_request_.motor_id;
  ack.slot = pending_tuning_request_.slot;
  ack.status = status == Backend::TuningStatus::kDone
                   ? TuningAckStatus::kOk
                   : TuningAckStatus::kBackendFailed;
  completed_tuning_ack_ = ack;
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
  // has come; the others stay masked until theirs. Never start a restore while
  // async CAN tuning is in flight (REQ-SAFE-49).
  if (!restoring_ && !tuning_pending_) {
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
  if (!backend_.PositionsArePhysical()) {
    // What moved without turning is no reference for the next step either.
    for (auto& reference : position_reference_) reference.valid = false;
    return;
  }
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

namespace detail {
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
