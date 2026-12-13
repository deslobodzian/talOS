#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

#include "config.h"
#include "gateway.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "messages.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)

// REQ-SAFE-23: only consecutive global apply failures latch a fault (a
// successful apply restarts the count), and re-enable clears it
TEST_F(SwerveGatewayTest, ApplyFailureRetriesThenLatchesAndReenableClears) {
  constexpr uint32_t kLimit = Gateway::kConsecutiveApplyFailureLimit;
  g.Tick(1000, true);
  uint32_t sequence = 0;
  // One short of the limit, a success, then one short again: never latched.
  for (int run = 0; run < 2; ++run) {
    backend.apply_ok = false;
    for (uint32_t i = 0; i + 1 < kLimit; ++i) {
      EXPECT_FALSE(g.Accept(Request(g), ++sequence, 1000));
    }
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    backend.apply_ok = true;
    EXPECT_TRUE(g.Accept(Request(g), ++sequence, 1000));
  }
  // The limit reached consecutively latches.
  backend.apply_ok = false;
  for (uint32_t i = 0; i < kLimit; ++i) {
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    EXPECT_FALSE(g.Accept(Request(g), ++sequence, 1000));
  }
  EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
  EXPECT_EQ(g.snapshot().counters.apply_failure_count, 3 * kLimit - 2);
  backend.apply_ok = true;
  EXPECT_FALSE(g.Accept(Request(g), ++sequence, 1000));
  g.Tick(2000, false);
  g.Tick(3000, true);
  EXPECT_TRUE(g.Accept(Request(g), ++sequence, 3000));
}
// REQ-SAFE-18: a backend stop (a global apply failure) advances the epoch, so
// a command built before it never actuates once the backend applies again;
// only a command built on the new epoch does.
TEST_F(SwerveGatewayTest, ABackendStopRefusesACommandBuiltBeforeIt) {
  g.Tick(1000, true);
  const auto before = Request(g);
  ASSERT_TRUE(g.Accept(before, 1, 1000));
  backend.apply_ok = false;
  EXPECT_FALSE(g.Accept(Request(g), 2, 1000));  // the backend stops
  EXPECT_GT(g.snapshot().epoch, before.epoch);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  backend.apply_ok = true;
  const int applied = backend.applied;
  EXPECT_FALSE(g.Accept(before, 3, 1000));
  EXPECT_EQ(backend.applied, applied);
  EXPECT_TRUE(g.Accept(Request(g), 4, 1000));
}

// REQ-SAFE-23: clearing a latched apply-failure fault via disable->enable or
// disabled identical Reconfigure + enable also resets the consecutive failure
// counter, so kHardwareFault stays clear until the 3rd consecutive failure.
TEST(Gateway, IdenticalEnabledConfigPreservesLatchedApplyFault) {
  for (bool reconfigure_disabled : {false, true}) {
    SCOPED_TRACE(reconfigure_disabled);
    FakeBackend backend;
    const auto config = SwerveConfig(true);
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    backend.apply_ok = false;
    for (uint32_t i = 0; i < Gateway::kConsecutiveApplyFailureLimit; ++i) {
      EXPECT_FALSE(g.Accept(Request(g), i + 1, 1000));
    }
    ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
    const int applied = backend.applied;
    const int configures = backend.configure_calls;
    const auto epoch = g.snapshot().epoch;
    EXPECT_FALSE(g.Reconfigure(config));
    EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
    EXPECT_EQ(g.snapshot().epoch, epoch);
    EXPECT_EQ(backend.configure_calls, configures);
    backend.apply_ok = true;
    EXPECT_FALSE(g.Accept(Request(g), 10, 1000));
    EXPECT_EQ(backend.applied, applied);

    g.Tick(2000, false);
    if (reconfigure_disabled) {
      EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
      EXPECT_TRUE(g.Reconfigure(config));
      EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    }
    g.Tick(3000, true);
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);

    // Inject 2 consecutive failing Accepts: kHardwareFault must remain clear
    // until the 3rd consecutive failure re-latches it.
    backend.apply_ok = false;
    uint64_t seq = 11;
    for (uint32_t i = 0; i + 1 < Gateway::kConsecutiveApplyFailureLimit; ++i) {
      EXPECT_FALSE(g.Accept(Request(g), seq++, 3000));
      EXPECT_FALSE(g.snapshot().flags & kHardwareFault) << "failure " << i + 1;
    }
    EXPECT_FALSE(g.Accept(Request(g), seq++, 3000));
    EXPECT_TRUE(g.snapshot().flags & kHardwareFault);

    backend.apply_ok = true;
    g.Tick(4000, false);
    g.Tick(5000, true);
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    EXPECT_TRUE(g.Accept(Request(g), seq++, 5000));
  }
}
// REQ-SAFE-23: an enable clears only the apply-failure latch. The fault of a
// failed configuration (refused as invalid, a failed Configure, or a failed
// asynchronous configure) survives it, whether or not the latch had tripped
// under the configuration before: the State keeps kHardwareFault and no
// command drives. Only a configuration in force again clears it: an identical
// push of the one still in force after a refused change, or a successful
// configure, which also clears the latch with no failure between (kNone).
TEST(Gateway, AnEnableKeepsTheFaultOfAFailedConfiguration) {
  enum class Failure { kNone, kInvalid, kConfigure, kAsyncConfigure };
  constexpr uint32_t kLimit = Gateway::kConsecutiveApplyFailureLimit;
  for (const auto failure : {Failure::kNone, Failure::kInvalid,
                             Failure::kConfigure, Failure::kAsyncConfigure}) {
    for (const bool latched : {true, false}) {
      SCOPED_TRACE(::testing::Message()
                   << "failure " << static_cast<int>(failure) << " latched "
                   << latched);
      FakeBackend backend;
      const auto config = SwerveConfig(true);
      Gateway g{config, backend, 1};
      g.Tick(1000, true);
      uint64_t sequence = 0;
      if (latched) {
        backend.apply_ok = false;
        for (uint32_t i = 0; i < kLimit; ++i) {
          EXPECT_FALSE(g.Accept(Request(g), ++sequence, 1000));
        }
        ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
        backend.apply_ok = true;
      }
      g.Tick(2000, false);
      auto changed = config;
      changed.motors[0].slots[0].p = 1;
      switch (failure) {
        case Failure::kNone:
          ASSERT_TRUE(g.Reconfigure(changed));
          break;
        case Failure::kInvalid:
          changed.motors[0].stator_limit_a = 200.0;
          ASSERT_FALSE(g.Reconfigure(changed));
          break;
        case Failure::kConfigure:
          backend.configure_ok = false;
          ASSERT_FALSE(g.Reconfigure(changed));
          break;
        case Failure::kAsyncConfigure:
          backend.configure_ok = false;
          ASSERT_TRUE(g.BeginReconfigure(changed));
          g.Tick(2500, false);
          ASSERT_FALSE(g.configuring());
          break;
      }
      backend.configure_ok = true;
      g.Tick(3000, true);
      const auto state = g.snapshot();
      const int applied = backend.applied;
      if (failure == Failure::kNone) {
        EXPECT_FALSE(state.flags & kHardwareFault);
        EXPECT_TRUE(g.Accept(Request(g), ++sequence, 3000));
        continue;
      }
      EXPECT_TRUE(state.flags & kHardwareFault);
      // A refused change leaves the configuration in force; a failed
      // configure leaves none. Either way the State still names the
      // configuration last in force.
      EXPECT_EQ(g.configured(), failure == Failure::kInvalid);
      EXPECT_EQ((state.flags & kConfigured) != 0u,
                failure == Failure::kInvalid);
      EXPECT_EQ(state.config_id, ConfigurationId(config));
      EXPECT_FALSE(g.Accept(Request(g), ++sequence, 3000));
      EXPECT_FALSE(g.snapshot().flags & kCommandActive);
      EXPECT_EQ(backend.applied, applied);
      // Enabled, the configuration last in force is refused: faulted when it
      // is still in force, a change when it is not.
      EXPECT_FALSE(g.Reconfigure(config));
      EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
      g.Tick(4000, false);
      const int configures = backend.configure_calls;
      ASSERT_TRUE(g.Reconfigure(config));
      // Still in force after a refused change: no device traffic.
      EXPECT_EQ(backend.configure_calls,
                configures + (failure == Failure::kInvalid ? 0 : 1));
      g.Tick(5000, true);
      EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
      EXPECT_TRUE(g.Accept(Request(g), ++sequence, 5000));
    }
  }
}

// The Endpoint publishes the State taken after Accept, so Accept judges total
// loss on it too. Two motors and a solenoid: the first motor's reset masks
// it, then a command's send to the second fails, which isolates and masks
// that one as well. The State Accept leaves has no valid sample: the
// hardware fault, a new epoch, the command ended and every output neutral,
// the solenoid included.
// REQ-SAFE-22, REQ-SAFE-23
TEST(Gateway, ASendFailureThatMasksTheLastValidSampleIsTotalLoss) {
  Config config;
  config.commissioned = true;
  MotorConfig motor;
  motor.name = "left";
  motor.id = 1;
  motor.can_id = 1;
  config.motors.push_back(motor);
  motor.name = "right";
  motor.id = 2;
  motor.can_id = 2;
  config.motors.push_back(motor);
  config.digital_outputs = {{21, "solenoid", 1}};
  // Holds the solenoid as a backend does: as last applied, until Neutral
  // turns every output off (the Backend contract).
  class SolenoidBackend : public FakeBackend {
   public:
    bool ApplyOutputs(std::span<const DigitalOutputRequest> digital,
                      std::span<const PwmRequest> pwm,
                      std::span<const LedRequest> leds) override {
      solenoid_on = !digital.empty() && digital[0].value;
      return FakeBackend::ApplyOutputs(digital, pwm, leds);
    }
    void Neutral() override {
      solenoid_on = false;
      FakeBackend::Neutral();
    }
    bool solenoid_on{false};
  };
  SolenoidBackend backend;
  Gateway g{config, backend, 1};
  const auto drive = [&g] {
    auto command = Request(g);
    command.motors[0] = {1, Mode::kVoltage, 0, 2};
    command.motors[1] = {2, Mode::kVoltage, 0, 2};
    command.digital_output_count = 1;
    command.digital_outputs[0] = {21, true};
    return command;
  };
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(drive(), 1, 1000));
  ASSERT_TRUE(backend.solenoid_on);
  backend.resets = {1};
  g.Tick(2000, true);
  ASSERT_FALSE(g.snapshot().motors[0].valid);
  ASSERT_TRUE(g.snapshot().motors[1].valid);
  ASSERT_FALSE(g.snapshot().flags & kHardwareFault);
  const auto epoch = g.snapshot().epoch;
  const int neutrals = backend.neutral;
  backend.failing_motors = {2};
  EXPECT_FALSE(g.Accept(drive(), 2, 2000));
  const auto s = g.snapshot();
  EXPECT_FALSE(s.motors[1].valid);
  EXPECT_TRUE(s.flags & kHardwareFault);
  EXPECT_FALSE(s.flags & kCommandActive);
  EXPECT_EQ(s.epoch, epoch + 1);
  EXPECT_GT(backend.neutral, neutrals);
  EXPECT_FALSE(backend.solenoid_on);
}

TEST(Gateway, FailedDeviceConfigureAndRestoreLeaveOthersDriving) {
  FakeBackend backend;
  const auto config = SwerveConfig(true);
  const auto failed_id = config.motors[0].id;
  backend.unavailable = {failed_id};
  backend.restore_ok = false;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(g.configured());
  auto command = DutyCommand(g);
  ASSERT_TRUE(g.Accept(command, 1, 1000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kDutyCycle);
  EXPECT_FALSE(g.snapshot().motors[0].valid);
  EXPECT_GT(g.snapshot().counters.neutralized_motor_count, 0u);
  g.Tick(250000, true);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{failed_id});
  g.Tick(251000, true);
  command.observed_time_us = 251000;
  command.epoch = g.snapshot().epoch;
  ASSERT_TRUE(g.Accept(command, 2, 251000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kDutyCycle);
  backend.restore_ok = true;
  g.Tick(501000, true);
  g.Tick(502000, true);  // Restored, in a State read before it was.
  g.Tick(503000, true);
  command.observed_time_us = 503000;
  command.epoch = g.snapshot().epoch;
  ASSERT_TRUE(g.Accept(command, 3, 503000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kDutyCycle);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kDutyCycle);
}

// A control-send failure on one motor quarantines only that motor and its
// follower; the rest of the command, DIO and PWM keep applying and no global
// fault latches however often it repeats. Restore brings the motor back.
// REQ-SAFE-23: a device-local apply failure neutralizes only its motor chain
TEST(Gateway, DeviceLocalApplyFailureIsolatesOnlyThatChain) {
  FakeBackend backend;
  auto config = WithSolenoidAndServo();
  config.motors[1].master_id = config.motors[0].id;
  const auto failed_id = config.motors[0].id;
  Gateway g{config, backend, 1};
  const auto command_at = [&](uint64_t now) {
    auto c = WithOutputs(DutyCommand(g), true, PwmMode::kPulse, 0.5);
    c.observed_time_us = now;
    return c;
  };
  const auto expect_isolated = [&](const char* phase) {
    SCOPED_TRACE(phase);
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);
    for (std::size_t m = 2; m < config.motors.size(); ++m)
      EXPECT_EQ(backend.last_requests[m].mode, Mode::kDutyCycle) << m;
    ASSERT_EQ(backend.last_digital_outputs.size(), 1u);
    EXPECT_TRUE(backend.last_digital_outputs[0].value);
    ASSERT_EQ(backend.last_pwm_outputs.size(), 1u);
    EXPECT_EQ(backend.last_pwm_outputs[0],
              (PwmRequest{41, PwmMode::kPulse, 0.5}));
    const auto s = g.snapshot();
    EXPECT_FALSE(s.motors[0].valid);
    EXPECT_FALSE(s.motors[1].valid);
    EXPECT_FALSE(s.flags & kHardwareFault);
    EXPECT_TRUE(s.flags & kCommandActive);
    EXPECT_EQ(s.counters.apply_failure_count, 0u);
  };
  backend.failing_motors = {failed_id};
  uint64_t now = 1000;
  uint64_t sequence = 0;
  g.Tick(now, true);
  const auto epoch = g.snapshot().epoch;
  for (uint32_t i = 0; i < 2 * Gateway::kConsecutiveApplyFailureLimit; ++i) {
    const int neutrals = backend.neutral;
    ASSERT_TRUE(g.Accept(command_at(now), ++sequence, now)) << i;
    expect_isolated("repeated failure");
    EXPECT_EQ(backend.neutral, neutrals);  // No whole-robot neutral.
    now += 5000;
    g.Tick(now, true);
  }
  EXPECT_EQ(g.snapshot().epoch, epoch);

  // Restore is attempted, after its backoff, while the motor still fails:
  // the next fresh observation retries it once and re-isolates it, still
  // without a fault. The first failure (1 ms) restored it at 6 ms; that
  // restore ended at 11 ms and the neutral send of that tick failed again,
  // so the next restore waits the first backoff: 261 ms.
  const auto attempts = g.restore_attempt_count();
  while (g.restore_attempt_count() == attempts && now < 3000000) {
    EXPECT_FALSE(g.snapshot().motors[0].valid);  // Neutral until restored.
    now += 5000;
    g.Tick(now, true);
  }
  ASSERT_GT(g.restore_attempt_count(), attempts);
  EXPECT_EQ(now, 11000 + Gateway::kRestoreInitialBackoffUs);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{failed_id});
  now += 5000;
  g.Tick(now, true);  // Restored, in a State read before it was.
  now += 5000;
  g.Tick(now, true);
  EXPECT_TRUE(g.snapshot().motors[0].valid);
  ASSERT_TRUE(g.Accept(command_at(now), ++sequence, now));
  expect_isolated("failure after restore");

  // Once sends succeed, the backed-off restore recovers the chain: the send
  // at 271 ms failed 5 ms after the 261 ms restore ended, so the restore
  // waits the doubled backoff.
  const uint64_t failed_again = now;
  backend.failing_motors.clear();
  const auto restores = g.restore_attempt_count();
  while (g.restore_attempt_count() == restores && now < 3000000) {
    EXPECT_FALSE(g.snapshot().motors[0].valid);  // Neutral until restored.
    now += 5000;
    g.Tick(now, true);
  }
  ASSERT_GT(g.restore_attempt_count(), restores);
  EXPECT_EQ(now, failed_again + 2 * Gateway::kRestoreInitialBackoffUs);
  now += 5000;
  g.Tick(now, true);  // Restored, in a State read before it was.
  now += 5000;
  g.Tick(now, true);
  ASSERT_TRUE(g.snapshot().motors[0].valid);
  ASSERT_TRUE(g.Accept(command_at(now), ++sequence, now));
  for (std::size_t m = 0; m < config.motors.size(); ++m)
    EXPECT_EQ(backend.last_requests[m].mode, Mode::kDutyCycle) << m;
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);

  // Neither a stale observation nor disable can revive recovered outputs.
  const auto stale = command_at(now);
  now += config.command_timeout_us;
  const int before_timeout = backend.neutral;
  g.Tick(now, true);
  EXPECT_GT(backend.neutral, before_timeout);
  EXPECT_FALSE(g.Accept(stale, ++sequence, now));
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  g.Tick(++now, false);
  const int applied = backend.applied;
  EXPECT_FALSE(g.Accept(command_at(now), ++sequence, now));
  EXPECT_EQ(backend.applied, applied);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
}

// The gateway's unavailable set holds every configured motor and CAN sensor,
// but a backend may name other ids. A send-failed motor the gateway cannot
// add to the set (full of such ids) cannot be masked, so its send is a global
// apply failure: Accept returns (no endless isolation pass), every output goes
// neutral, the command is refused, and the consecutive limit latches a fault.
// REQ-SAFE-23: a device-local send failure isolates that motor chain, a
// global apply failure neutralizes every output
TEST(Gateway, ASendFailedMotorTheUnavailableSetCannotHoldNeutralizesAll) {
  FakeBackend backend;
  for (std::size_t i = 0; i < kMaxMotors + kMaxSensors + kMaxLeds; ++i) {
    backend.unavailable.push_back(static_cast<uint16_t>(100 + i));
  }
  const auto config = SwerveConfig(true);
  Gateway g{config, backend, 1};
  backend.failing_motors = {config.motors[0].id};
  uint64_t now = 1000;
  for (uint32_t i = 1; i <= Gateway::kConsecutiveApplyFailureLimit; ++i) {
    g.Tick(now, true);
    ASSERT_TRUE(g.snapshot().motors[0].valid) << i;
    const int neutrals = backend.neutral;
    EXPECT_FALSE(g.Accept(Request(g), i, now)) << i;
    EXPECT_GT(backend.neutral, neutrals) << i;
    const auto s = g.snapshot();
    EXPECT_FALSE(s.flags & kCommandActive) << i;
    EXPECT_EQ(s.counters.apply_failure_count, i);
    EXPECT_EQ((s.flags & kHardwareFault) != 0,
              i == Gateway::kConsecutiveApplyFailureLimit)
        << i;
    now += 5000;
  }
}

// A motor whose sends keep failing (every send, or only those that drive it)
// is retried by restore at once after its first failure, then at the restore
// backoff rate (250 ms, doubling to 2 s), not at the rate restores finish,
// and reads invalid in every State but one read after a restore ended; the
// other motors drive on throughout.
// REQ-SAFE-23: a device-local apply failure neutralizes only its motor chain
TEST(Gateway, RepeatedSendFailureRetriesAtTheRestoreBackoffRate) {
  class DriveFailingBackend : public FakeBackend {
   public:
    bool Apply(std::span<const MotorRequest> requests) override {
      const bool ok = FakeBackend::Apply(requests);
      if (!neutral_sends_fail) {
        std::erase_if(apply_failed, [&](uint16_t id) {
          return std::any_of(requests.begin(), requests.end(),
                             [id](const auto& r) {
                               return r.id == id && r.mode == Mode::kNeutral;
                             });
        });
      }
      return ok;
    }
    bool neutral_sends_fail{true};
  };
  for (const bool neutral_sends_fail : {true, false}) {
    SCOPED_TRACE(neutral_sends_fail ? "every send fails"
                                    : "only driving sends fail");
    DriveFailingBackend backend;
    backend.neutral_sends_fail = neutral_sends_fail;
    const auto config = SwerveConfig(true);
    Gateway g{config, backend, 1};
    backend.failing_motors = {config.motors[0].id};
    std::vector<uint64_t> starts;
    std::size_t valid_states = 0;
    uint64_t sequence = 0;
    for (uint64_t now = 1000; now <= 3001000; now += 5000) {
      const auto restores = g.restore_attempt_count();
      g.Tick(now, true);
      if (g.restore_attempt_count() != restores) starts.push_back(now);
      if (g.snapshot().motors[0].valid) ++valid_states;
      ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
      EXPECT_FALSE(g.snapshot().motors[0].valid) << now;
      for (std::size_t m = 1; m < config.motors.size(); ++m)
        ASSERT_EQ(backend.last_requests[m].mode, Mode::kDutyCycle) << now;
    }
    // The first failure (the Accept at 1 ms) restores on the next tick. Each
    // restore takes one tick; the send that fails next is that tick's neutral
    // (every send fails) or the next tick's drive (only driving sends fail),
    // and the next restore starts on the tick its backoff from that failure
    // ends: 6, 261, 766 and 1771 ms, or 6, 266, 776 and 1786 ms (the next at
    // 3776 or 3796 ms). The first backoff is 250 ms, then each doubles.
    ASSERT_EQ(starts.size(), 4u);
    EXPECT_EQ(starts[0], 6000u);
    const uint64_t restore_to_failure_us = neutral_sends_fail ? 5000 : 10000;
    uint64_t backoff = Gateway::kRestoreInitialBackoffUs;
    for (std::size_t i = 1; i < starts.size(); ++i) {
      EXPECT_EQ(starts[i] - starts[i - 1], restore_to_failure_us + backoff)
          << i;
      backoff = std::min(backoff * 2, Gateway::kRestoreMaxBackoffUs);
    }
    // Valid only before the first send and once after each restore.
    EXPECT_LE(valid_states, starts.size() + 1);
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    EXPECT_EQ(g.snapshot().counters.apply_failure_count, 0u);
  }
}

// A motor whose restore backed off to 2 s, then recovered (restored, valid,
// no send failing for more than kRestoreMaxBackoffUs after that restore
// ended), fails afresh: one later send failure restores it on the next tick,
// whether the robot was disabled meanwhile or its node only sent neutral.
// REQ-SAFE-23: a device-local apply failure neutralizes only its motor chain
TEST(Gateway, OneSendFailureLongAfterARecoveryRestoresAtOnce) {
  for (const bool disable : {true, false}) {
    SCOPED_TRACE(disable ? "disabled meanwhile" : "neutral meanwhile");
    FakeBackend backend;
    const auto config = SwerveConfig(true);
    const uint16_t a = config.motors[0].id;
    Gateway g{config, backend, 1};
    uint64_t sequence = 0;
    uint64_t now = FailSendsUntil(g, backend, a, 1000, 2001000, sequence);
    ASSERT_EQ(g.restore_attempt_count(), 4u);
    // The bus recovers while nothing drives the motor; its restore due at
    // 3776 ms succeeds.
    for (; now <= 10001000; now += 5000) {
      g.Tick(now, !disable);
      if (disable) continue;
      ASSERT_TRUE(g.Accept(AllMotorsNeutral(Request(g)), ++sequence, now))
          << now;
    }
    ASSERT_EQ(g.restore_attempt_count(), 5u);
    ASSERT_TRUE(g.snapshot().motors[0].valid);

    // One transient failure of its first driving send.
    g.Tick(now, true);
    backend.failing_motors = {a};
    ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now));
    EXPECT_FALSE(g.snapshot().motors[0].valid);
    backend.failing_motors.clear();
    now += 5000;
    g.Tick(now, true);
    EXPECT_EQ(g.restore_attempt_count(), 6u);
    EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{a});
    now += 5000;
    g.Tick(now, true);  // Restored, in a State read before it was.
    now += 5000;
    g.Tick(now, true);
    EXPECT_TRUE(g.snapshot().motors[0].valid);
    ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kDutyCycle);
  }
}

// A send-failed motor whose restore ended at R fails its next driving send at
// R + 2 s (kRepeatRestoreWindowUs) less one 5 ms tick or at exactly R + 2 s.
// The window is half-open: the first is a repeat failure, whose restore waits
// out its backoff (250 ms after the failure, not on the next tick); the second
// is outside it, a first failure, restored on the next tick.
// REQ-SAFE-23: a device-local apply failure neutralizes only its motor chain
TEST(Gateway, RepeatSendFailureWindowEndsExactlyAtItsLength) {
  for (const bool inside : {true, false}) {
    SCOPED_TRACE(inside ? "one tick inside the window" : "at the window's end");
    FakeBackend backend;
    const auto config = SwerveConfig(true);
    const uint16_t a = config.motors[0].id;
    Gateway g{config, backend, 1};
    uint64_t sequence = 0;
    const auto drive_failing = [&](uint64_t now) {
      backend.failing_motors = {a};
      const bool accepted = g.Accept(DutyCommand(g), ++sequence, now);
      backend.failing_motors.clear();
      return accepted;
    };
    g.Tick(1000, true);
    ASSERT_TRUE(drive_failing(1000));  // A first failure: restored at once.
    g.Tick(6000, true);
    ASSERT_EQ(g.restore_attempt_count(), 1u);
    const uint64_t restored_at = 11000;
    g.Tick(restored_at, true);  // The restore ends.
    // The 2 s the README states, not the constant, so a changed window
    // fails here.
    const uint64_t failure_at = restored_at + 2000000 - (inside ? 5000 : 0);
    uint64_t now = restored_at;
    while (now < failure_at) {
      now += 5000;
      g.Tick(now, true);
    }
    ASSERT_EQ(now, failure_at);
    ASSERT_TRUE(g.snapshot().motors[0].valid);
    ASSERT_EQ(g.restore_attempt_count(), 1u);
    ASSERT_TRUE(drive_failing(now));
    EXPECT_FALSE(g.snapshot().motors[0].valid);
    uint64_t restore_started = 0;
    while (restore_started == 0 && now < failure_at + 1000000) {
      now += 5000;
      g.Tick(now, true);
      if (g.restore_attempt_count() == 2) restore_started = now;
    }
    EXPECT_EQ(restore_started,
              failure_at + (inside ? Gateway::kRestoreInitialBackoffUs : 5000));
    EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{a});
  }
}

// A single successful driving send does not reset restore backoff: a motor
// whose driving sends alternate between failing and succeeding restores at
// once on its first failure, then backs off exponentially (250 ms, 500 ms,
// 1 s, capped at 2 s) for each repeat failure inside kRepeatRestoreWindowUs
// (2 s) of its last restore. Once driving sends stay healthy for the full
// 2 s window, a subsequent single failure restores at once again.
// REQ-SAFE-23: a device-local apply failure neutralizes only its motor chain
TEST(Gateway, AlternatingSendFailuresBackOffUntilSustainedHealthyWindow) {
  class AlternatingBackend : public FakeBackend {
   public:
    bool Apply(std::span<const MotorRequest> requests) override {
      const bool ok = FakeBackend::Apply(requests);
      if (!alternating) return ok;
      for (const auto& r : requests) {
        if (r.id == motor && r.mode != Mode::kNeutral &&
            driving_sends++ % 2 == 0)
          apply_failed.push_back(r.id);
      }
      return ok;
    }
    uint16_t motor{};
    uint64_t driving_sends{};
    bool alternating{true};
  };
  AlternatingBackend backend;
  const auto config = SwerveConfig(true);
  backend.motor = config.motors[0].id;
  Gateway g{config, backend, 1};
  std::vector<uint64_t> starts;
  uint64_t sequence = 0;
  for (uint64_t now = 1000; now <= 3821000; now += 5000) {
    const auto restores = g.restore_attempt_count();
    g.Tick(now, true);
    if (g.restore_attempt_count() != restores) starts.push_back(now);
    ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
  }
  // Failure 1 at 1 ms -> restore 1 at 6 ms (ends 11 ms); 16 ms drives OK;
  // Failure 2 at 21 ms -> +250 ms -> restore 2 at 271 ms (ends 276 ms);
  // 281 ms drives OK; Failure 3 at 286 ms -> +500 ms -> restore 3 at 786 ms;
  // 796 ms drives OK; Failure 4 at 801 ms -> +1000 ms -> restore 4 at 1801 ms;
  // 1811 ms drives OK; Failure 5 at 1816 ms -> +2000 ms -> restore 5 at 3816
  // (ends 3821 ms).
  EXPECT_EQ(starts,
            (std::vector<uint64_t>{6000, 271000, 786000, 1801000, 3816000}));
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
  EXPECT_EQ(g.snapshot().counters.apply_failure_count, 0u);

  // Stop alternating right after restore 5 ended at 3821 ms and drive cleanly
  // through the 2 s sustained-healthy window; a fresh single failure at
  // 5821 ms then restores at once on the next tick.
  backend.alternating = false;
  uint64_t now = 3826000;
  for (; now < 5821000; now += 5000) {
    g.Tick(now, true);
    ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
  }
  ASSERT_EQ(now, 5821000u);
  g.Tick(now, true);
  ASSERT_EQ(g.restore_attempt_count(), 5u);
  ASSERT_TRUE(g.snapshot().motors[0].valid);
  backend.failing_motors = {backend.motor};
  ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now));
  backend.failing_motors.clear();
  now += 5000;
  g.Tick(now, true);
  EXPECT_EQ(g.restore_attempt_count(), 6u);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{backend.motor});
}

// Only a genuinely global failure keeps invalidate + three-strike latch.
// REQ-SAFE-23
TEST(Gateway, EveryMotorOrOutputApplyFailureStillLatches) {
  for (bool outputs : {false, true}) {
    SCOPED_TRACE(outputs ? "outputs" : "every motor");
    FakeBackend backend;
    const auto config = SwerveConfig(true);
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    if (outputs) {
      backend.outputs_ok = false;
    } else {
      for (const auto& motor : config.motors)
        backend.failing_motors.push_back(motor.id);
    }
    const int neutrals = backend.neutral;
    for (uint32_t i = 0; i < Gateway::kConsecutiveApplyFailureLimit; ++i)
      EXPECT_FALSE(g.Accept(Request(g), i + 1, 1000));
    EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
    EXPECT_FALSE(g.snapshot().flags & kCommandActive);
    EXPECT_EQ(g.snapshot().counters.apply_failure_count,
              Gateway::kConsecutiveApplyFailureLimit);
    EXPECT_GE(
        backend.neutral,
        neutrals + static_cast<int>(Gateway::kConsecutiveApplyFailureLimit));
  }
}

// REQ-SAFE-23: a global apply failure latches even while a chain is isolated
TEST_F(SwerveGatewayTest, GlobalFailureDuringIsolationStillLatches) {
  g.Tick(1000, true);
  backend.failing_motors = {config.motors[0].id};
  backend.fail_all_after_neutral = true;
  for (uint32_t i = 0; i < Gateway::kConsecutiveApplyFailureLimit; ++i) {
    EXPECT_FALSE(g.Accept(DutyCommand(g), i + 1, 1000));
  }
  EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.snapshot().counters.apply_failure_count,
            Gateway::kConsecutiveApplyFailureLimit);
}

// Another device's restore backoff, at 2 s when that device recovered, does
// not carry over: a later device-local apply failure on a healthy motor
// starts its first restore immediately instead of waiting up to 2 s.
// REQ-SAFE-23, REQ-SAFE-24
TEST_F(SwerveGatewayTest,
       DeviceLocalIsolationDoesNotInheritStaleRestoreBackoff) {
  const uint16_t motor0 = config.motors[0].id;
  const uint16_t motor1 = config.motors[1].id;

  // Drive restore backoff up to kRestoreMaxBackoffUs (2 s) on motor0, then let
  // motor0 recover so unavailable_ becomes empty.
  uint64_t now = 1000;
  g.Tick(now, true);
  backend.restore_ok = false;
  backend.resets = {motor0};
  now += 5000;
  g.Tick(now, true);  // Attempt 1 (backoff 250 ms after failure).
  while (g.restore_attempt_count() < 5 && now < 5000000) {
    now += 5000;
    g.Tick(now, true);
  }
  ASSERT_EQ(g.restore_attempt_count(), 5u);
  backend.restore_ok = true;
  now += 5000;
  g.Tick(now, true);  // Attempt 5 finishes kDone -> unavailable_ empty.
  now += 5000;
  g.Tick(now, true);
  ASSERT_TRUE(g.snapshot().motors[0].valid);
  ASSERT_TRUE(g.snapshot().motors[1].valid);

  // Immediately after recovery, motor1 hits a transient device-local apply
  // failure. Its first restore must begin on the very next tick, not 2 s later.
  backend.failing_motors = {motor1};
  ASSERT_TRUE(g.Accept(Request(g), 1, now));
  EXPECT_FALSE(g.snapshot().motors[1].valid);
  backend.failing_motors.clear();
  const uint32_t attempts_before = g.restore_attempt_count();
  now += 5000;
  g.Tick(now, true);
  EXPECT_EQ(g.restore_attempt_count(), attempts_before + 1);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{motor1});
}

// While one offline device is in the middle of a backed-off restore, a newly
// reset healthy device queued into `unavailable_` must be attempted as soon as
// the in-flight restore finishes instead of being pushed behind the offline
// device's 2 s backoff.
// REQ-SAFE-23, REQ-SAFE-24
TEST_F(SwerveGatewayTest,
       PendingRestoreCompletionDoesNotPushNewlyResetDeviceBehindBackoff) {
  const uint16_t motor0 = config.motors[0].id;
  const uint16_t motor1 = config.motors[1].id;

  uint64_t now = 1000;
  g.Tick(now, true);
  backend.restore_ok = false;
  backend.resets = {motor0};
  now += 5000;
  g.Tick(now, true);  // Attempt 1 starts.
  while (g.restore_attempt_count() < 4 && now < 5000000) {
    now += 5000;
    g.Tick(now, true);
  }
  ASSERT_EQ(g.restore_attempt_count(), 4u);
  // Let attempt 4 finish (pending_ticks == 0 -> kFailed) before arming
  // pending_ticks = 2 for attempt 5 so attempt 5 stays in flight while motor1
  // resets.
  now += 5000;
  g.Tick(now, true);  // Attempt 4 polls kFailed; backoff is now 2 s.
  backend.pending_ticks = 2;
  while (g.restore_attempt_count() < 5 && now < 10000000) {
    now += 5000;
    g.Tick(now, true);
  }
  ASSERT_EQ(g.restore_attempt_count(), 5u);
  ASSERT_EQ(backend.restoring_ids, std::vector<uint16_t>{motor0});

  // Motor1 resets while motor0's restore is pending.
  backend.resets = {motor1};
  now += 5000;
  g.Tick(now, true);  // pending_ticks: 2 -> 1 (kPending); motor1 queued.
  EXPECT_EQ(g.restore_attempt_count(), 5u);

  // Next tick still pending (pending_ticks: 1 -> 0).
  now += 5000;
  g.Tick(now, true);
  EXPECT_EQ(g.restore_attempt_count(), 5u);

  // Next tick finishes motor0's restore (kFailed): motor1 has never been
  // attempted yet, so a new restore including motor1 must start on THIS tick
  // rather than waiting motor0's 2 s backoff.
  now += 5000;
  g.Tick(now, true);
  EXPECT_EQ(g.restore_attempt_count(), 6u);
  EXPECT_NE(std::find(backend.restoring_ids.begin(),
                      backend.restoring_ids.end(), motor1),
            backend.restoring_ids.end());
}

}  // namespace
}  // namespace talos::hardware
