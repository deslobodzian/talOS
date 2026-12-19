#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "config.h"
#include "config_error.h"
#include "messages.h"
#include "tuning.h"

namespace talos::hardware {
// Leaves no non-finite value in `state`'s configured samples, the gateway's
// rule for every backend (Gateway::Tick, after Backend::Read),
// testing::SimHardware, and Encode(const State&, ...) (messages.h). A motor or
// CAN sensor whose position or velocity is not finite is invalid (MarkInvalid);
// a motor's non-finite voltage, current or temperature is 0 and does not by
// itself change its validity; an analog input, encoder or PWM output sample
// with one is invalid with 0; a non-finite battery voltage is 0 with the
// health sample invalid; and a CAN bus slot with a non-finite utilization is
// a failed read: utilization 0, a kOk or kPending read state kFailed, its
// counters kept.
void ReplaceNonFinite(State& state);

// Platform-specific code owns device objects. Configure runs at startup or
// disabled and may block; Read/Apply/Neutral and reset polling must not block.
class Backend {
 public:
  virtual ~Backend() = default;
  virtual bool Configure(const Config&) = 0;
  enum class ConfigureStatus { kPending, kDone, kFailed };
  // The default is suitable only for bounded, nonblocking backends.
  virtual void BeginConfigure(const Config& config) {
    configure_result_ = Configure(config);
  }
  virtual ConfigureStatus PollConfigure() {
    return configure_result_ ? ConfigureStatus::kDone
                             : ConfigureStatus::kFailed;
  }
  // A successful Configure may leave individual devices unavailable.
  virtual std::vector<uint16_t> UnavailableDevices() const { return {}; }
  // A backend marks a sample invalid only for a signal error, a non-finite
  // value or an isolated device, and reports each sample's ages. The gateway
  // invalidates a motor or CAN-sensor sample whose position or velocity age is
  // at least `command_timeout_us` (UINT32_MAX: unknown; FeedbackFresh in
  // gate.h), and replaces any non-finite value Read leaves, whatever the
  // backend (ReplaceNonFinite, above). Return false for a failed read pass or
  // total motor/CAN-sensor feedback loss, not an individual dropout. With no
  // such devices configured, return true. An invalid sample gates only the
  // affected motor and its followers and dependents: neutral from the Tick that
  // finds it, and driven again only by a command observing a later State. Read
  // also fills `state.health.can_bus`, the health of CAN bus
  // `state.health.can_bus_index` (CanBuses order), or leaves it kNone; the
  // gateway sets the index and count and clears the slot before each Read.
  // Total loss is judged on the State as published (AnyFeedbackValid,
  // feedback.h): after the age bound and after the gateway's own masks (an
  // unavailable, restoring or send-failed device, a follower or
  // remote-feedback motor of one, a chain whose restore ends that tick). A
  // reset that masks every motor and CAN sensor is total loss until its
  // restore ends, whatever Read reports for a restoring device (PhoenixBackend
  // and both simulated backends read a restoring motor invalid and a
  // restoring CAN sensor valid).
  virtual bool Read(State&) = 0;
  // Followers ignore demand values, but kNeutral explicitly gates their output.
  // Gateway resolves a live follower's mode from its sanitized master.
  // Return false only for a global failure (no motor output can be trusted).
  // A send failure on an individual motor is device-local: try neutral on that
  // motor, keep applying the rest, return true and report it through
  // ApplyFailedDevices().
  virtual bool Apply(std::span<const MotorRequest>) = 0;
  // Logical motor IDs whose control send failed during the last Apply() that
  // returned true; valid until the next Apply(). Gateway isolates them (and
  // their dependents) exactly like unavailable devices and restores them
  // through BeginRestoreAfterReset(). Backends whose sends cannot fail per
  // device return an empty span.
  virtual std::span<const uint16_t> ApplyFailedDevices() const = 0;
  // Each PWM request, in config order, is off (PwmMode::kOff) or a pulse in
  // [-1, 1]; each LED request is kOff or a bounded CANdle request; the gateway
  // has refused any other. Neutral() turns every PWM output and LED off.
  virtual bool ApplyOutputs(
      std::span<const DigitalOutputRequest> /*digital_outputs*/,
      std::span<const PwmRequest> /*pwm_outputs*/,
      std::span<const LedRequest> /*leds*/) {
    return true;
  }
  bool ApplyOutputs(std::span<const DigitalOutputRequest> digital_outputs,
                    std::span<const PwmRequest> pwm_outputs) {
    return ApplyOutputs(digital_outputs, pwm_outputs, {});
  }
  // Called every Tick while no accepted command is active (and on every
  // safe-state transition); a dropped neutral is retried on the next Tick.
  virtual void Neutral() = 0;
  // Disabled-only ephemeral PID/MotionMagic update for one motor (REQ-SAFE-49).
  virtual bool ApplyMotorTuning(const MotorTuningRequest& /*request*/,
                                MotorTuningAck& /*out_ack*/) {
    return false;
  }
  enum class TuningStatus { kIdle, kPending, kDone, kFailed };
  // Nonblocking tuning offload (REQ-RT-20, REQ-SAFE-49); default adapts
  // synchronous ApplyMotorTuning so existing mocks compile unchanged.
  virtual bool BeginApplyMotorTuning(const MotorTuningRequest& request,
                                     MotorTuningAck& out_ack) {
    tuning_pending_ = true;
    tuning_ok_ = ApplyMotorTuning(request, out_ack);
    tuning_ack_ = out_ack;
    return true;
  }
  virtual TuningStatus PollApplyMotorTuning(MotorTuningAck& out_ack) {
    if (!tuning_pending_) return TuningStatus::kIdle;
    tuning_pending_ = false;
    out_ack = tuning_ack_;
    return tuning_ok_ ? TuningStatus::kDone : TuningStatus::kFailed;
  }
  // Precise failure behind the last false Configure(). Absent when
  // the backend cannot say more than "it failed".
  virtual std::optional<ConfigError> last_config_error() const {
    return std::nullopt;
  }
  // Individual device resets. Returns true and fills reset_ids with
  // the logical IDs of devices that reset since the last poll. The gateway
  // neutralizes only affected motors and their dependents before restoring
  // (every output, when the masks leave no valid motion sample: total loss);
  // their old observations cannot authorize motion after recovery. It masks
  // the restored chain in every State read before PollRestore reports the
  // restore ended, that tick's included, whatever Read reported for it, so
  // only a command observing a State read after the restore drives it.
  virtual bool PollDeviceResets(std::vector<uint16_t>& reset_ids) {
    reset_ids.clear();
    return false;
  }
  enum class RestoreStatus { kPending, kDone, kFailed };
  // Start nonblocking restoration; PollRestore never waits for device traffic.
  // Failed restoration is retried by Gateway with capped exponential backoff.
  virtual void BeginRestoreAfterReset(std::span<const uint16_t>) {}
  virtual RestoreStatus PollRestore() { return RestoreStatus::kDone; }
  // Whether a valid motor position moves only as fast as the motor turns it,
  // so the gateway can read a larger step as a reset (Gateway::kMaxRotorRps).
  virtual bool PositionsArePhysical() const { return true; }
  virtual BackendHealth Health() const { return {}; }

 private:
  bool configure_result_{false};
  bool tuning_pending_{false};
  bool tuning_ok_{false};
  MotorTuningAck tuning_ack_{};
};

class Gateway {
 public:
  static constexpr uint32_t kConsecutiveApplyFailureLimit = 3;
  // Per-device restore backoff starts at kRestoreInitialBackoffUs and doubles
  // on repeat failure/reset within kRepeatRestoreWindowUs up to
  // kRestoreMaxBackoffUs; only due devices are restored.
  static constexpr uint64_t kRestoreInitialBackoffUs = 250000;
  static constexpr uint64_t kRestoreMaxBackoffUs = 2000000;
  static constexpr uint64_t kRepeatRestoreWindowUs = kRestoreMaxBackoffUs;
  // A rotor-feedback motor's valid position step exceeding kMaxRotorRps over
  // its interval + kPositionJumpSlackUs (modulo kPositionSpanRot) is a reset.
  static constexpr double kMaxRotorRps = 250;
  static constexpr uint64_t kPositionJumpSlackUs = 20000;
  static constexpr double kPositionSpanRot = 32768;
  // Optional clock read after Backend::Read for jump windows and Accept() age.
  void SetClock(uint64_t (*clock)()) { clock_ = clock; }
  Gateway(Config config, Backend& backend, uint64_t boot_id);
  Gateway(Backend& backend, uint64_t boot_id);
  void SetBuild(const GatewayBuild& build) { state_.build = build; }
  // Replaces the active configuration: changed configs require disabled, no
  // restore/tuning in progress; identical pushes clear faults without device
  // traffic. Neutralizes outputs before Configure().
  bool Reconfigure(const Config& config);
  // Nonblocking configuration path used by Endpoint. Completion is polled on
  // Tick; no backend reads or writes race device construction.
  bool BeginReconfigure(const Config& config);
  MotorTuningAck ApplyTuning(const MotorTuningRequest& request);
  // Nonblocking tuning path used by Endpoint (REQ-RT-20, REQ-SAFE-49). Returns
  // false with out_ack populated on immediate refusal; otherwise sets
  // tuning_pending() until PollApplyMotorTuning finishes on Tick().
  bool BeginApplyTuning(const MotorTuningRequest& request,
                        MotorTuningAck& out_ack);
  bool tuning_pending() const { return tuning_pending_; }
  std::optional<MotorTuningAck> TakeCompletedTuningAck() {
    auto ack = completed_tuning_ack_;
    completed_tuning_ack_.reset();
    return ack;
  }
  bool configuring() const { return configuring_; }
  void Tick(uint64_t now_us, bool driver_station_enabled);
  // Accepts a valid command matching current boot/config/epoch and age bounds;
  // isolates range/feedback errors and device-local send failures, and fails
  // closed on total loss, global apply failure, configuring, or tuning.
  bool Accept(const Command& command, uint64_t sequence, uint64_t now_us);
  // A command frame whose payload Decode refused (Endpoint::Tick): counted in
  // rejected_command_count like a command Accept refuses; nothing else
  // changes, so the command in force keeps its own expiry.
  void CountUndecodableCommand() { ++state_.counters.rejected_command_count; }
  // The State to publish. Every invalid motor or CAN-sensor sample carries
  // zero measurements (MarkInvalid), and no floating field is non-finite
  // (ReplaceNonFinite); while unconfigured (configuring, or the last configure
  // failed) every sample is invalid, since no Read ran.
  State snapshot() const;
  const Config& config() const { return config_; }
  bool configured() const { return configured_; }
  // While a command is in force, the time (on Tick's clock) from which Tick
  // invalidates it: its acceptance or the State it was built from, whichever
  // is older, plus command_timeout_us. 0 while none is. The RoboRIO's loop
  // watchdog arms on it.
  uint64_t command_expiry_us() const {
    if (!active_) return 0;
    return (accepted_at_ < observed_at_ ? accepted_at_ : observed_at_) +
           config_.command_timeout_us;
  }
  // The last command expiry: a Tick that found the command in force at or
  // past command_expiry_us() (or its clock behind that command) and
  // invalidated it. `count` is the expiries since construction, `neutral_us`
  // that Tick's time, and `observed_us` and `accepted_us` the expired
  // command's observation and acceptance, all on Tick's clock. Reporting
  // only (the RoboRIO's console line); nothing in the gateway reads it.
  struct CommandExpiry {
    uint64_t count{};
    uint64_t neutral_us{};
    uint64_t observed_us{};
    uint64_t accepted_us{};
  };
  const CommandExpiry& last_command_expiry() const {
    return last_command_expiry_;
  }
  // The last changed configuration refused because the gateway was enabled
  // (Reconfigure, BeginReconfigure): `count` such refusals since
  // construction, `refused_id` its ConfigurationId (0 when it would not
  // validate) and `active_id` the configuration in force then (0 with
  // none). Reporting only (the RoboRIO's console line); nothing in the
  // gateway reads it.
  struct EnabledRefusal {
    uint64_t count{};
    uint64_t refused_id{};
    uint64_t active_id{};
  };
  const EnabledRefusal& last_enabled_refusal() const {
    return last_enabled_refusal_;
  }
  // Precise failure behind the last rejected configuration, if available.
  const std::optional<ConfigError>& config_error() const {
    return config_error_;
  }
  uint32_t restore_attempt_count() const { return restore_attempt_count_; }
  GatewayHealth BuildGatewayHealth(uint64_t now_us,
                                   const GatewayLoopHealth& loop = {}) const;

 private:
  void Invalidate();
  void ExpireCommand(uint64_t at_us);
  void RecordEnabledRefusal(const Config& refused);
  // Sets this tick's CAN bus slot (`sequence % count`) and clears it for Read.
  void PlaceCanBusSlot();
  void PlaceConfiguredDevices();
  static void MarkUnread(State& state);
  bool JudgeFeedbackAge();
  // Total loss on this tick's State after the gateway's masks
  // (AnyFeedbackValid): healthy_ false and, when `was_healthy` or a command
  // is in force, Invalidate. While healthy_ is false, moves
  // outputs_drive_from_ past this tick's State.
  void JudgeMaskedLoss(bool was_healthy);
  void PollResets();
  void FindPositionJumps(std::vector<uint16_t>& reset_ids);
  bool DeviceUnavailable(uint16_t id) const;
  struct RestoreTimer;
  RestoreTimer* RestoreTimerOf(uint16_t id);
  static bool WithinRepeatRestoreWindow(const RestoreTimer& timer,
                                        uint64_t now_us);
  // Adds `id` to the unavailable set afresh: its restore may start at
  // `retry_at_us`, and its backoff starts over.
  void MarkUnavailable(uint16_t id, uint64_t retry_at_us);
  // Marks motor `i`'s sample in this tick's State invalid and drops its
  // position reference.
  void MaskMotor(std::size_t i);
  void MaskUnavailable();
  // MotorMayDrive (gate.h) in this tick's State.
  bool MayDrive(std::size_t i) const;
  // A global apply failure: counted, a fault at the consecutive limit, and
  // every output neutral (Invalidate).
  void FailApply();
  // Sends neutral to every motor that may not drive while a command is in
  // force, isolating each motor that fails that send, in at most one pass
  // more than the motor count.
  void NeutralUnavailable();
  bool ApplyMotors(std::span<const MotorRequest> requests);
  // Adds each configured motor whose last send failed (ApplyFailedDevices)
  // to unavailable_, and returns whether it added one. A failed motor it
  // cannot add is a global apply failure (FailApply).
  bool IsolateFailedMotors();
  void CommitConfiguration(const Config& config);
  bool PrepareTuningRequest(const MotorTuningRequest& req,
                            MotorTuningAck& ack) const;
  void PollTuning();
  Config config_;
  Backend& backend_;
  State state_{};
  // A hardware fault has two causes, each kept on its own so that clearing
  // one never clears the other: the last configuration failed (refused as
  // invalid, or its Configure failed), and kConsecutiveApplyFailureLimit
  // consecutive global apply failures under the configuration in force.
  bool faulted() const {
    return configuration_fault_ ||
           consecutive_apply_failures_ >= kConsecutiveApplyFailureLimit;
  }
  bool configured_{false}, enabled_{false}, active_{false};
  bool configuration_fault_{false};
  bool have_sequence_{false};
  bool healthy_{false};
  bool restoring_{false};
  bool configuring_{false};
  bool tuning_pending_{false};
  MotorTuningRequest pending_tuning_request_{};
  std::optional<MotorTuningAck> completed_tuning_ack_;
  Config pending_config_;
  FixedVector<uint16_t, kMaxMotors + kMaxSensors + kMaxLeds> unavailable_;
  FixedVector<uint16_t, kMaxMotors + kMaxSensors + kMaxLeds> restoring_ids_;
  // One device's restore schedule: when its next restore may start, the
  // delay after that one if it leaves the device unavailable or fails/resets
  // again inside kRepeatRestoreWindowUs, and when its last restore ended (or
  // was interrupted by a reset).
  struct RestoreTimer {
    uint64_t retry_at_us{};
    uint64_t backoff_us{kRestoreInitialBackoffUs};
    uint64_t restored_at_us{};
    bool has_restored{false};
  };
  // By configuration slot (motors, sensors, LEDs).
  std::array<RestoreTimer, kMaxMotors + kMaxSensors + kMaxLeds>
      restore_timers_{};
  std::array<MotorRequest, kMaxMotors> last_requests_{};
  // Per motor, the earliest observation time a command may drive it on: one
  // past the last State in which it could not drive (MayDrive false), the
  // State of the tick its restore ended included (PollResets masks it).
  std::array<uint64_t, kMaxMotors> motor_drives_from_{};
  // The earliest observation time a command drives any output on: one past
  // the last State of total loss (healthy_ false), whatever samples the
  // backend left valid in it. Before it its motors are sent neutral, digital
  // outputs false and PWM outputs off.
  uint64_t outputs_drive_from_{};
  // A rotor-feedback motor's last valid position since the gateway last
  // masked it, and the earliest time that sample can have been taken.
  struct PositionReference {
    bool valid{false};
    double position_rot{};
    uint64_t earliest_us{};
  };
  std::array<PositionReference, kMaxMotors> position_reference_{};
  uint64_t (*clock_)() = nullptr;
  uint64_t tick_us_{};  // This tick's `now`, before its Backend::Read began.
  uint64_t read_us_{};  // When this tick's Backend::Read returned.
  uint32_t restore_attempt_count_{};
  uint32_t consecutive_apply_failures_{};
  uint64_t accepted_at_{}, observed_at_{};
  CommandExpiry last_command_expiry_{};
  EnabledRefusal last_enabled_refusal_{};
  std::optional<ConfigError> config_error_;
};

namespace detail {
// What a command must match before Gateway::Accept looks further.
struct CommandIdentity {
  uint64_t config_id{}, boot_id{}, epoch{}, sample_time_us{};
  std::size_t motor_count{};
  uint64_t command_timeout_us{};
};
CommandIdentity CurrentCommandIdentity(const Gateway& gateway);
// True only for a command Gateway::Accept refuses whatever else holds: it
// fails a term of Accept's identity check (another configuration, boot,
// epoch or manifest size, an observation newer than the State published,
// or one at least command_timeout_us old at `now_us`, which Accept's clock
// is never behind). A configure finishing within the Tick advances the
// epoch, which no command of that Tick can carry, so judging against the
// identity of the Tick's first command refuses nothing Accept would take.
bool RefusedOnIdentity(const Command& c, const CommandIdentity& id,
                       uint64_t now_us);
}  // namespace detail
}  // namespace talos::hardware
