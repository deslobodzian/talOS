#include "gateway.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "config.h"
#include "config_wire.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "sim_backend.h"
#include "sim_physics.h"
#include "talOS/process/test_support.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)
using talos::testing::ThrowsContaining;

// One motor on each of `buses`, for the CAN bus tests.
Config BusConfig(const std::vector<std::string>& buses) {
  Config c;
  uint16_t id = 1;
  for (const auto& bus : buses) {
    MotorConfig m;
    m.id = id;
    m.name = "motor" + std::to_string(id);
    m.can_id = id;
    m.bus = bus;
    c.motors.push_back(m);
    ++id;
  }
  return c;
}

// /hw/status's slot i is the same bus on the RoboRIO and the bridge: "can_s2"
// first whether or not a device names it, then every other bus once, in byte
// order. More than three besides "can_s2" do not fit and are refused, naming
// each bus.
// REQ-OPS-20
TEST(Config, CanBusesListRioThenTheOthersInByteOrderAndRefuseAFifth) {
  const auto names = [](const Config& c) {
    const CanBusList list = CanBuses(c);
    return std::vector<std::string>{
        list.names.begin(),
        list.names.begin() + static_cast<std::ptrdiff_t>(list.count)};
  };
  EXPECT_EQ(names(Config{}), std::vector<std::string>{"can_s2"});
  auto c = BusConfig({"b", "can_s2", "C", "b"});
  SensorConfig sensor;
  sensor.id = 99;
  sensor.name = "encoder";
  sensor.can_id = 1;
  sensor.bus = "a";
  c.sensors.push_back(sensor);
  EXPECT_NO_THROW(Validate(c));
  EXPECT_EQ(names(c), (std::vector<std::string>{"can_s2", "C", "a", "b"}));

  c.motors[1].bus = "Shooter";
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { Validate(c); }, {"C", "Shooter", "a", "b"}));
}

// Bus names are compared byte for byte (the wire carries them so), but
// "Shooter" and "shooter" may be one CANivore to Phoenix: two status slots
// and two load estimates for it would split its load. Config load refuses
// two names that differ only by case, naming both and a device on each;
// "can_s2" counts as named even when no device names it.
// REQ-OPS-20
TEST(Config, RefusesCanBusNamesThatDifferOnlyByCase) {
  auto c = BusConfig({"Shooter", "can_s2", "shooter"});
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { Validate(c); }, {"Shooter", "shooter", "motor1", "motor3"}));
  c = BusConfig({"RIO"});
  EXPECT_THROW(Validate(c), std::invalid_argument);
}

// The gateway reports one bus per State, in turn (index = sequence % count),
// so each bus's slot comes every `count` States, and the slot is what the
// backend read for that bus: a simulated backend reads kSimulated, one that
// reads no bus leaves it kNone rather than an idle bus's zeros.
// REQ-OPS-20
TEST(Gateway, ReportsEachCanBusInTurn) {
  const Config config = BusConfig({"Shooter", "can_s2", "Arm"});
  SimBackend simulated;
  FakeBackend unread;
  const std::pair<Backend*, CanBusReadState> cases[] = {
      {&simulated, CanBusReadState::kSimulated},
      {&unread, CanBusReadState::kNone}};
  for (const auto& [backend, expected] : cases) {
    Gateway g{config, *backend, 1};
    std::vector<int> indices;
    for (uint64_t tick = 1; tick <= 6; ++tick) {
      g.Tick(tick * 5000, false);
      const State s = g.snapshot();
      SCOPED_TRACE(tick);
      EXPECT_EQ(s.health.can_bus_count, 3);
      indices.push_back(s.health.can_bus_index);
      EXPECT_EQ(s.health.can_bus.read_state, expected);
    }
    EXPECT_EQ(indices, (std::vector<int>{1, 2, 0, 1, 2, 0}));
  }
}

// The RoboRIO's backend configures asynchronously: PollConfigure reports
// kPending for some ticks, then kDone, and the gateway commits the new
// configuration inside that tick. Scenario (bench, a 60 s session): every
// State then carried can_bus_count 0, the count from before the commit
// written back over the committed one, so /hw/status showed no CAN bus at
// all. The committed configuration's buses must be in the commit tick's
// State and every later one, and a reconfiguration to fewer buses (or to no
// device) must never leave an index at or past the new count, which would
// not even encode.
// REQ-OPS-20
TEST(Gateway, AnAsynchronousConfigureReportsItsOwnCanBuses) {
  class AsyncBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config&) override {
      status = ConfigureStatus::kPending;
    }
    ConfigureStatus PollConfigure() override { return status; }
    ConfigureStatus status{ConfigureStatus::kPending};
  } backend;
  Gateway g{backend, 1};
  uint64_t now = 0;
  const auto tick = [&] {
    now += 5000;
    g.Tick(now, false);
    const State s = g.snapshot();
    std::array<uint8_t, kMaxStateSize> bytes{};
    EXPECT_NE(Encode(s, bytes), 0u) << "count " << int{s.health.can_bus_count}
                                    << " index " << int{s.health.can_bus_index};
    return s;
  };
  const auto configure = [&](const Config& config, int expected) {
    SCOPED_TRACE(expected);
    ASSERT_TRUE(g.BeginReconfigure(config));
    tick();  // pending
    backend.status = Backend::ConfigureStatus::kDone;
    std::vector<int> indices;
    for (int i = 0; i < 4; ++i) {
      const State s = tick();  // the first is the commit tick
      EXPECT_EQ(int{s.health.can_bus_count}, expected) << "tick " << i;
      indices.push_back(s.health.can_bus_index);
    }
    for (const int index : indices) EXPECT_LT(index, expected);
    if (expected > 1) EXPECT_NE(indices[0], indices[1]) << "no rotation";
  };
  configure(BusConfig({"can_s2", "Shooter"}), 2);
  configure(BusConfig({"can_s2"}), 1);
  configure(Config{}, 1);  // "can_s2" has a slot even with no device
}

// Consumers tell consecutive States from a gap by sequence + 1, so every
// tick counts, across a reconfigure too.
TEST_F(SwerveGatewayTest, SequenceCountsEveryTick) {
  EXPECT_EQ(g.snapshot().sequence, 0u);
  g.Tick(1000, false);
  EXPECT_EQ(g.snapshot().sequence, 1u);
  ASSERT_TRUE(g.Reconfigure(SwerveConfig(false)));
  g.Tick(2000, true);
  g.Tick(3000, true);
  EXPECT_EQ(g.snapshot().sequence, 3u);
}

// REQ-SAFE-20, REQ-CONTRACT-05: refused while disabled, uncommissioned or
// mismatched
TEST_F(SwerveGatewayTest, RequiresEnableCommissioningAndMatchingManifest) {
  g.Tick(1000, false);
  EXPECT_FALSE(g.Accept(Request(g), 1, 1000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
  g.Tick(2000, true);
  auto c = Request(g);
  ++c.config_id;
  EXPECT_FALSE(g.Accept(c, 1, 2000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 2u);
  EXPECT_EQ(backend.applied, 0);
  EXPECT_TRUE(g.Accept(Request(g), 1, 2000));
  FakeBackend other;
  Gateway uncommissioned{SwerveConfig(false), other, 2};
  uncommissioned.Tick(2000, true);
  EXPECT_FALSE(uncommissioned.Accept(Request(uncommissioned), 1, 2000));
  EXPECT_EQ(other.applied, 0);
  EXPECT_EQ(uncommissioned.snapshot().counters.rejected_command_count, 1u);
}
// While the robot cannot drive, every node flushes neutral and the bridge
// keeps forwarding the merge. Counting those refusals would bury every real
// rejection under a steady climb; a command that asks for output or carries
// another identity still counts.
// REQ-SAFE-17
TEST(Gateway, NeutralRefusedWhileUnableToDriveIsNotARejection) {
  for (const bool commissioned : {true, false}) {
    SCOPED_TRACE(commissioned ? "disabled" : "enabled, uncommissioned");
    FakeBackend backend;
    Gateway g{SwerveConfig(commissioned), backend, 1};
    g.Tick(1000, !commissioned);
    const auto neutral = AllMotorsNeutral(Request(g));
    for (uint64_t sequence = 1; sequence <= 3; ++sequence) {
      EXPECT_FALSE(g.Accept(neutral, sequence, 1000));
    }
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
    auto misidentified = neutral;
    ++misidentified.config_id;
    EXPECT_FALSE(g.Accept(misidentified, 4, 1000));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
    EXPECT_FALSE(g.Accept(Request(g), 5, 1000));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 2u);
    // A neutral motor request carrying a demand or a feedforward is not the
    // flush's neutral.
    auto with_demand = neutral;
    with_demand.motors[0].demand = 1;
    EXPECT_FALSE(g.Accept(with_demand, 6, 1000));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 3u);
    auto with_feedforward = neutral;
    with_feedforward.motors[0].feedforward_v = 1;
    EXPECT_FALSE(g.Accept(with_feedforward, 7, 1000));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 4u);
    // Nor is one of the right identity whose observation has expired: only
    // a current neutral is exempt.
    EXPECT_FALSE(
        g.Accept(neutral, 8, 1000 + SwerveConfig().command_timeout_us));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 5u);
    EXPECT_EQ(backend.applied, 0);
  }
}
// REQ-SAFE-17: a command with a wrong boot, epoch, sequence or age is rejected
TEST_F(SwerveGatewayTest, RejectsOldBootEpochSequenceAndDelayedCommands) {
  g.Tick(1000, true);
  auto command = Request(g);
  EXPECT_TRUE(g.Accept(command, 7, 1000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  uint32_t expected_rejections = 0;
  const auto expect_rejected = [&](const Command& c, uint64_t seq,
                                   uint64_t now) {
    const int applied_before = backend.applied;
    EXPECT_FALSE(g.Accept(c, seq, now));
    EXPECT_EQ(backend.applied, applied_before);
    EXPECT_EQ(g.snapshot().counters.rejected_command_count,
              ++expected_rejections);
  };
  expect_rejected(command, 7, 1001);
  expect_rejected(command, 6, 1001);
  auto bad = command;
  ++bad.boot_id;
  expect_rejected(bad, 8, 1001);
  bad = command;
  ++bad.epoch;
  expect_rejected(bad, 8, 1001);
  bad = command;
  bad.observed_time_us = 2000;
  expect_rejected(bad, 8, 1001);
  // sample_time_us < observed_time_us < now: future vs the gateway's last
  // State even though strictly earlier than Accept's `now`.
  bad = command;
  bad.observed_time_us = 1500;
  expect_rejected(bad, 8, 2000);
  bad.observed_time_us = 2000;
  expect_rejected(bad, 8, 5000);
  expect_rejected(command, 8, 101000);
  g.Tick(101000, true);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_NE(g.snapshot().epoch, command.epoch);
  expect_rejected(command, 100, 101000);
  EXPECT_TRUE(
      g.Accept(Request(g), 0, 101000));  // A restarted companion can reconnect.
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, expected_rejections);
}
// The bridge keeps forwarding the neutral merge it built from the last State
// it saw. The tick that first sees an enable or a disable starts a new epoch
// before it accepts the commands drained with it, so a neutral already sent
// is refused there for its epoch. That is the epoch rule working, not a
// rejection: counting it would raise the counter at about one clean enable
// in ten, where operators expect it flat.
// REQ-SAFE-17
TEST(Gateway, NeutralInFlightAcrossAnEpochChangeIsNotARejection) {
  // Every output is addressed and off: all-neutral covers digital and PWM.
  const auto config = WithSolenoidAndServo();
  for (const bool enabling : {true, false}) {
    SCOPED_TRACE(enabling ? "enable edge" : "disable edge");
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, !enabling);
    if (!enabling) {
      ASSERT_TRUE(
          g.Accept(WithOutputs(Request(g), false, PwmMode::kOff), 1, 1000));
    }
    const auto in_flight =
        WithOutputs(AllMotorsNeutral(Request(g)), false, PwmMode::kOff);
    g.Tick(2000, enabling);
    ASSERT_GT(g.snapshot().epoch, in_flight.epoch);
    const auto applied = backend.applied;
    EXPECT_FALSE(g.Accept(in_flight, 2, 2000));
    EXPECT_EQ(backend.applied, applied);
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  }
}
// Only a neutral that can have been in flight across the epoch change is
// exempt. An older-epoch command that drives any output (the counter's
// safety case; a PWM pulse of 0 is the 1.5 ms centre pulse, so it drives),
// one arriving while a command of the new epoch is in force,
// one of a newer or never-issued epoch, and one that fails another check too
// are each refused and counted.
// REQ-SAFE-17
TEST(Gateway, RefusedCommandsAroundAnEpochChangeStillCount) {
  const auto config = WithSolenoidAndServo();
  // Neutral, its outputs off, observing `g`'s State.
  const auto neutral = [](const Gateway& g) {
    return WithOutputs(AllMotorsNeutral(Request(g)), false, PwmMode::kOff);
  };
  enum class Epoch { kOlder, kNewer, kNeverIssued };
  struct Row {
    const char* name;
    Epoch epoch;
    bool command_in_force;
    bool expired;
    void (*change)(Command&);
  };
  const auto none = [](Command&) {};
  const Row rows[] = {
      {"older epoch, a motor driven", Epoch::kOlder, false, false,
       [](Command& c) {
         c.motors[0] = {c.motors[0].id, Mode::kVelocity, 0, 1};
       }},
      {"older epoch, digital output on", Epoch::kOlder, false, false,
       [](Command& c) { c.digital_outputs[0].value = true; }},
      {"older epoch, PWM pulsing at its centre", Epoch::kOlder, false, false,
       [](Command& c) { c.pwm_outputs[0].mode = PwmMode::kPulse; }},
      {"older epoch, a command in force", Epoch::kOlder, true, false, none},
      {"newer epoch", Epoch::kNewer, false, false, none},
      {"epoch never issued", Epoch::kNeverIssued, false, false, none},
      {"older epoch, another boot", Epoch::kOlder, false, false,
       [](Command& c) { ++c.boot_id; }},
      {"older epoch, expired observation", Epoch::kOlder, false, true, none},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.name);
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, false);
    auto command = neutral(g);
    row.change(command);
    g.Tick(2000, true);
    if (row.epoch == Epoch::kNewer) command.epoch = g.snapshot().epoch + 1;
    if (row.epoch == Epoch::kNeverIssued) command.epoch = 0;
    if (row.command_in_force) {
      ASSERT_TRUE(g.Accept(neutral(g), 1, 2000));
    }
    const uint64_t now = row.expired ? 1000 + config.command_timeout_us : 2000;
    const auto applied = backend.applied;
    EXPECT_FALSE(g.Accept(command, 2, now));
    EXPECT_EQ(backend.applied, applied);
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
  }
}
// The gateway hands each PWM request to the backend as the command carries
// it: off as off (no pulse), a pulse of 0 as a pulse (the centre). A pulse
// outside [-1, 1] or not finite, or a mode the wire does not define, rejects
// the whole command and applies nothing.
// REQ-SAFE-03, REQ-SAFE-17
TEST(Gateway, PwmRequestsReachTheBackendAsSentAndABadOneRejectsTheCommand) {
  auto config = SwerveConfig(true);
  config.pwm_outputs.push_back({41, "servo", 0});
  const struct {
    const char* label;
    PwmRequest request;
    bool accepted;
  } rows[] = {
      {"off", {41, PwmMode::kOff, 0.0}, true},
      {"a pulse of 0", {41, PwmMode::kPulse, 0.0}, true},
      {"a pulse of -1", {41, PwmMode::kPulse, -1.0}, true},
      {"a pulse above 1", {41, PwmMode::kPulse, 1.5}, false},
      {"a pulse below -1", {41, PwmMode::kPulse, -1.5}, false},
      {"a pulse not finite", {41, PwmMode::kPulse, std::nan("")}, false},
      {"mode 2", {41, static_cast<PwmMode>(2), 0.0}, false},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.label);
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    auto command = Request(g);
    command.pwm_output_count = 1;
    command.pwm_outputs[0] = row.request;
    const int applied = backend.applied;
    EXPECT_EQ(g.Accept(command, 1, 1000), row.accepted);
    EXPECT_EQ(backend.applied - applied, row.accepted ? 1 : 0);
    EXPECT_EQ(g.snapshot().counters.rejected_command_count,
              row.accepted ? 0u : 1u);
    if (row.accepted) {
      ASSERT_EQ(backend.last_pwm_outputs.size(), 1u);
      EXPECT_EQ(backend.last_pwm_outputs[0], row.request);
    } else {
      EXPECT_TRUE(backend.last_pwm_outputs.empty());
    }
  }
}
// The RoboRIO's loop watchdog arms on command_expiry_us, so it must be the
// first tick time that invalidates the command, counted from the older of its
// acceptance and the State it was built from.
// REQ-SAFE-16
TEST_F(SwerveGatewayTest,
       CommandExpiryIsTheFirstTickThatInvalidatesTheCommand) {
  g.Tick(1000, true);
  EXPECT_EQ(g.command_expiry_us(), 0u);
  ASSERT_TRUE(g.Accept(Request(g), 1, 30000));
  const uint64_t expiry = g.command_expiry_us();
  EXPECT_EQ(expiry, 1000 + g.config().command_timeout_us);
  g.Tick(expiry - 1, true);
  EXPECT_TRUE(g.snapshot().flags & kCommandActive);
  g.Tick(expiry, true);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.command_expiry_us(), 0u);
}
// REQ-SAFE-18
TEST_F(SwerveGatewayTest,
       DisableAndTelemetryFailureInvalidateOutstandingCommands) {
  g.Tick(1000, true);
  auto command = Request(g);
  ASSERT_TRUE(g.Accept(command, 1, 1000));
  g.Tick(2000, false);
  g.Tick(3000, true);
  EXPECT_FALSE(g.Accept(command, 2, 3000));
  ASSERT_TRUE(g.Accept(Request(g), 0, 3000));
  command = Request(g);
  backend.healthy = false;
  g.Tick(4000, true);
  EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  backend.healthy = true;
  g.Tick(5000, true);
  EXPECT_FALSE(g.Accept(command, 1, 5000));
  EXPECT_TRUE(g.Accept(Request(g), 0, 5000));
}

void ExpectCurrentNeutralExemptWhileFaulted(Gateway& g, FakeBackend& backend,
                                            uint64_t& seq, uint64_t now) {
  const int applied_before = backend.applied;
  const auto neutral = AllMotorsNeutral(Request(g));
  ASSERT_EQ(neutral.epoch, g.snapshot().epoch);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(g.Accept(neutral, seq++, now));
  }
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  EXPECT_FALSE(g.Accept(Request(g), seq++, now));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
  auto misidentified = neutral;
  ++misidentified.config_id;
  EXPECT_FALSE(g.Accept(misidentified, seq++, now));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 2u);
  const uint64_t timeout = SwerveConfig().command_timeout_us;
  EXPECT_FALSE(g.Accept(neutral, seq++, now + timeout - 1));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 2u);
  EXPECT_FALSE(g.Accept(neutral, seq++, now + timeout));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 3u);
  auto miscounted = neutral;
  --miscounted.count;
  EXPECT_FALSE(g.Accept(miscounted, seq++, now));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 4u);
  EXPECT_EQ(backend.applied, applied_before);
}

// During total loss every node flushes neutral (its State carries
// kHardwareFault, so robot_enabled is false) and the bridge keeps forwarding
// that merge, stamped with the loss's own epoch. Refusing it is the gate
// working, as while disabled, so it is not counted; a command of the same
// epoch that drives an output is still refused and counted.
// REQ-SAFE-17
TEST_F(SwerveGatewayTest, NeutralRefusedDuringTotalLossIsNotARejection) {
  g.Tick(1000, true);
  backend.healthy = false;
  g.Tick(6000, true);
  ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
  uint64_t seq = 1;
  ExpectCurrentNeutralExemptWhileFaulted(g, backend, seq, 6000);
}

// While enabled and faulted (e.g. after consecutive global apply failures
// latch a fault), State carries kHardwareFault, so every node flushes neutral
// and the bridge forwards that merge with the fault's epoch. Refusing those
// current neutrals is the gate working and must not inflate
// rejected_command_count; a driving or misidentified command still counts.
// REQ-OPS-20, REQ-SAFE-17
TEST_F(SwerveGatewayTest, NeutralRefusedWhileFaultedIsNotARejection) {
  g.Tick(1000, true);
  backend.apply_ok = false;
  uint64_t seq = 1;
  uint64_t now = 1000;
  for (uint32_t i = 0; i < Gateway::kConsecutiveApplyFailureLimit; ++i) {
    now += 5000;
    g.Tick(now, true);
    EXPECT_FALSE(g.Accept(Request(g), seq++, now));
  }
  ASSERT_TRUE((g.snapshot().flags & kHardwareFault) != 0u);
  ASSERT_EQ(g.snapshot().counters.apply_failure_count,
            Gateway::kConsecutiveApplyFailureLimit);
  ASSERT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  ExpectCurrentNeutralExemptWhileFaulted(g, backend, seq, now);
}

// While a configure is in progress, enabled or not, the gateway takes no
// command and every node flushes neutral: a current neutral (its
// observation one microsecond inside command_timeout_us) is refused
// without counting, while one expired at the timeout, or of another motor
// count, is counted.
// REQ-SAFE-17
TEST(Gateway, NeutralRefusedWhileConfiguringIsNotARejection) {
  struct PendingConfigure : FakeBackend {
    void BeginConfigure(const Config&) override {}
    ConfigureStatus PollConfigure() override {
      return ConfigureStatus::kPending;
    }
  } backend;
  const auto config = SwerveConfig(true);
  Gateway g{config, backend, 1};
  g.Tick(1000, false);
  auto changed = config;
  changed.motors[0].slots[0].p = 1;
  ASSERT_TRUE(g.BeginReconfigure(changed));
  g.Tick(2000, true);
  ASSERT_TRUE(g.configuring());
  const auto neutral = AllMotorsNeutral(Request(g));
  const uint64_t timeout = config.command_timeout_us;
  EXPECT_FALSE(g.Accept(neutral, 1, 2000));
  EXPECT_FALSE(g.Accept(neutral, 2, 2000 + timeout - 1));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  EXPECT_FALSE(g.Accept(neutral, 3, 2000 + timeout));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
  auto miscounted = neutral;
  --miscounted.count;
  EXPECT_FALSE(g.Accept(miscounted, 4, 2000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 2u);
  EXPECT_EQ(backend.applied, 0);
}

// A gateway whose configure failed is unconfigured: enabled and
// commissioned, it still takes no command, and every node flushes neutral.
// A current all-neutral command is refused without counting; a command that
// asks for output counts once. Neither drives: nothing reaches the backend,
// no command is in force, and each tick sends neutral.
// REQ-SAFE-17
TEST(Gateway, NeutralRefusedWhileUnconfiguredIsNotARejection) {
  FakeBackend backend;
  backend.configure_ok = false;
  Gateway g{SwerveConfig(true), backend, 1};
  g.Tick(1000, true);
  ASSERT_FALSE(g.configured());
  const auto neutral = AllMotorsNeutral(Request(g));
  EXPECT_FALSE(g.Accept(neutral, 1, 1000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
  EXPECT_FALSE(g.Accept(Request(g), 2, 1000));
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);
  const int neutral_before = backend.neutral;
  g.Tick(2000, true);
  EXPECT_EQ(backend.applied, 0);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_GT(backend.neutral, neutral_before);
}

// A structure error in any motor, digital output or PWM output refuses the
// whole command before anything applies, and each refusal is counted.
// REQ-SAFE-17
TEST(Gateway, RejectsWholeTransactionBeforeApplyingAnyMotor) {
  const auto config = WithSolenoidAndServo();
  FakeBackend backend;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  constexpr uint64_t kCases = 10;
  for (uint64_t invalid = 0; invalid < kCases; ++invalid) {
    SCOPED_TRACE(invalid);
    auto c = WithOutputs(Request(g), false, PwmMode::kOff);
    auto& m = c.motors[c.count - 1];
    if (invalid == 0) m.id = 65535;
    if (invalid == 1) m.id = c.motors[0].id;
    if (invalid == 2) m.slot = 3;
    if (invalid == 3) m.slot = 255;
    if (invalid == 4) m.mode = static_cast<Mode>(255);
    if (invalid == 5) --c.count;
    if (invalid == 6) c.digital_output_count = 0;
    if (invalid == 7) c.digital_outputs[0].id = 42;
    if (invalid == 8) c.pwm_output_count = 0;
    if (invalid == 9) c.pwm_outputs[0].id = 42;
    EXPECT_FALSE(g.Accept(c, 1, 1000));
    EXPECT_EQ(g.snapshot().counters.rejected_command_count, invalid + 1);
  }
  EXPECT_EQ(backend.applied, 0);
  EXPECT_TRUE(backend.last_digital_outputs.empty());
  EXPECT_TRUE(backend.last_pwm_outputs.empty());
}
// REQ-SAFE-21: outputs are neutralized before devices are reconfigured
TEST_F(SwerveGatewayTest, NeutralizesOutputsBeforeReconfiguringDevices) {
  g.Tick(1000, false);
  backend.events
      .clear();  // Tick neutralizes while disabled; isolate Reconfigure.
  auto cfg = SwerveConfig(true);
  cfg.motors[0].slots[0].p = 1.0;  // Genuine change, not an idempotent push.
  ASSERT_TRUE(g.Reconfigure(cfg));
  ASSERT_GE(backend.events.size(), 2u);
  EXPECT_EQ(backend.events[0], "neutral");
  EXPECT_EQ(backend.events[1], "configure");
  // A failed backend configuration neutralizes again, so no stale drive
  // persists after the failed device change.
  backend.configure_ok = false;
  backend.events.clear();
  auto bad = cfg;
  bad.motors[0].slots[0].p = 2.0;
  EXPECT_FALSE(g.Reconfigure(bad));
  ASSERT_GE(backend.events.size(), 3u);
  EXPECT_EQ(backend.events[0], "neutral");
  EXPECT_EQ(backend.events[1], "configure");
  EXPECT_EQ(backend.events[2], "neutral");
  // The Endpoint's asynchronous path neutralizes before the backend begins.
  FakeBackend async;
  Gateway pending{SwerveConfig(true), async, 2};
  pending.Tick(1000, false);
  async.events.clear();
  ASSERT_TRUE(pending.BeginReconfigure(cfg));
  ASSERT_GE(async.events.size(), 2u);
  EXPECT_EQ(async.events[0], "neutral");
  EXPECT_EQ(async.events[1], "begin_configure");
}
// REQ-SAFE-21: an identical push succeeds with no device traffic
TEST_F(SwerveGatewayTest, RepeatedConfigurationPushIsIdempotent) {
  g.Tick(1000, false);
  const int configures = backend.configure_calls;
  const int neutrals = backend.neutral;
  const auto epoch = g.snapshot().epoch;
  const auto config_id = g.snapshot().config_id;
  // Identical push: succeeds with no device traffic and no epoch change, so a
  // retried push never re-blocks on Phoenix configuration calls.
  EXPECT_TRUE(g.Reconfigure(SwerveConfig(true)));
  EXPECT_EQ(backend.configure_calls, configures);
  EXPECT_EQ(backend.neutral, neutrals);
  EXPECT_EQ(g.snapshot().epoch, epoch);
  EXPECT_EQ(g.snapshot().config_id, config_id);
  EXPECT_TRUE(g.configured());
  // A genuine change still applies exactly once and invalidates commands.
  auto changed = SwerveConfig(true);
  changed.motors[0].slots[0].p = 1.0;
  EXPECT_TRUE(g.Reconfigure(changed));
  EXPECT_EQ(backend.configure_calls, configures + 1);
  EXPECT_NE(g.snapshot().epoch, epoch);
}
// While a device restore runs, its worker owns the devices: a changed push is
// refused, disabled too, until PollRestore ends it. An identical push touches
// no device, so it succeeds, enabled or not, and the restore runs on.
// REQ-SAFE-21
TEST_F(SwerveGatewayTest, OnlyAnIdenticalPushSucceedsWhileARestoreRuns) {
  auto changed = config;
  changed.motors[0].slots[0].p = 1.0;
  g.Tick(1000, true);
  backend.resets = {config.motors[0].id};
  backend.pending_ticks = 1;
  g.Tick(2000, true);  // Finds the reset and begins its restore.
  ASSERT_EQ(backend.restoring_ids, std::vector<uint16_t>{config.motors[0].id});
  const int configures = backend.configure_calls;
  const int neutrals = backend.neutral;
  const auto epoch = g.snapshot().epoch;
  EXPECT_TRUE(g.Reconfigure(config));
  EXPECT_TRUE(g.BeginReconfigure(config));
  EXPECT_FALSE(g.configuring());
  EXPECT_EQ(backend.neutral, neutrals);
  EXPECT_EQ(g.snapshot().epoch, epoch);
  g.Tick(3000, false);  // Disabled, still restoring.
  EXPECT_FALSE(g.Reconfigure(changed));
  EXPECT_FALSE(g.BeginReconfigure(changed));
  EXPECT_EQ(g.config(), config);
  EXPECT_EQ(backend.configure_calls, configures);
  g.Tick(4000, false);  // The restore ends.
  EXPECT_EQ(g.restore_attempt_count(), 1u);
  EXPECT_EQ(CountFinishedRestores(backend), 1);
  EXPECT_TRUE(g.Reconfigure(changed));
  EXPECT_EQ(backend.configure_calls, configures + 1);
}
// REQ-SAFE-21: a config change applies only while disabled
TEST_F(SwerveGatewayTest, ReconfigurationRequiresDisabledOperation) {
  g.Tick(1000, true);  // Enabled: hardware configuration is refused.
  auto changed = SwerveConfig(true);
  changed.motors[0].slots[0].p = 1.0;
  const int configures = backend.configure_calls;
  const int neutrals = backend.neutral;
  const std::size_t events = backend.events.size();
  const auto epoch = g.snapshot().epoch;
  EXPECT_FALSE(g.Reconfigure(changed));
  // The refused interlock touches nothing: no device traffic, no neutralize
  // glitch on live outputs, no epoch or fault/configured change.
  EXPECT_EQ(backend.configure_calls, configures);
  EXPECT_EQ(backend.neutral, neutrals);
  EXPECT_EQ(backend.events.size(), events);
  EXPECT_EQ(g.snapshot().epoch, epoch);
  EXPECT_TRUE(g.configured());
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
  // Disabled, the same push applies.
  g.Tick(2000, false);
  EXPECT_TRUE(g.Reconfigure(changed));
  EXPECT_EQ(backend.configure_calls, configures + 1);
}

TEST(Gateway, StartsUnconfiguredAndRefusesEnableUntilReconfigured) {
  SimBackend backend;
  Gateway g{backend, 1001};
  EXPECT_FALSE(g.configured());
  EXPECT_EQ(g.snapshot().config_id, 0u);

  g.Tick(1000, true);
  // Refuses to enable or set kConfigured
  EXPECT_FALSE(g.snapshot().flags & kConfigured);
  EXPECT_FALSE(g.snapshot().flags & kEnabled);

  // Hardware configuration requires disabled: refused while enabled, with no
  // state change.
  auto valid_cfg = SwerveConfig(true);
  EXPECT_FALSE(g.Reconfigure(valid_cfg));
  EXPECT_FALSE(g.configured());

  g.Tick(1500, false);

  // Ceiling violation rejected
  auto invalid_cfg = SwerveConfig(true);
  invalid_cfg.motors[0].stator_limit_a = 200.0;
  EXPECT_FALSE(g.Reconfigure(invalid_cfg));
  EXPECT_FALSE(g.configured());

  g.Tick(2000, false);
  EXPECT_TRUE(g.snapshot().flags & kHardwareFault);

  // Valid config accepted
  EXPECT_TRUE(g.Reconfigure(valid_cfg));
  EXPECT_TRUE(g.configured());

  g.Tick(3000, true);
  EXPECT_TRUE(g.snapshot().flags & kConfigured);
  EXPECT_TRUE(g.snapshot().flags & kEnabled);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
}

// A robot is brought up (link, Driver Station, telemetry) before its first
// mechanism: a config with no device, or with digital/PWM outputs and no motor,
// configures on either simulated backend, publishes States, enables, and
// raises no fault, since with no motor or CAN sensor there is no feedback to
// lose (AnyFeedbackValid). Commands drive the outputs when enabled and
// disable/neutral turns them off.
// REQ-CONTRACT-35
TEST(Gateway, ARobotWithNoMotorConfiguresAndEnables) {
  Config outputs_only;
  outputs_only.commissioned = true;
  outputs_only.digital_outputs.push_back({40, "solenoid", 1});
  outputs_only.pwm_outputs.push_back({41, "servo", 0});
  Config empty;
  empty.commissioned = true;
  {
    Config decoded_empty;
    ASSERT_TRUE(DeserializeConfig(SerializeConfig(empty), decoded_empty));
    EXPECT_EQ(decoded_empty, empty);
  }
  for (const auto& [label, config] :
       {std::pair<const char*, Config>{"no device", empty},
        std::pair<const char*, Config>{"digital and PWM outputs",
                                       outputs_only}}) {
    Config decoded;
    ASSERT_TRUE(DeserializeConfig(SerializeConfig(config), decoded));
    EXPECT_EQ(decoded, config);
    for (const bool physics : {false, true}) {
      SCOPED_TRACE(std::string{label} + (physics ? ", physics" : ", ideal"));
      SimBackend ideal;
      sim::PhysicsSimBackend physical;
      SimBackendBase& sim_base =
          physics ? static_cast<SimBackendBase&>(physical) : ideal;
      Gateway g{sim_base, 1};
      g.Tick(1000, false);
      ASSERT_TRUE(g.Reconfigure(config));
      g.Tick(2000, true);
      const auto s = g.snapshot();
      EXPECT_EQ(s.config_id, ConfigurationId(config));
      EXPECT_EQ(s.motor_count, 0u);
      EXPECT_EQ(s.flags & (kConfigured | kEnabled | kHardwareFault),
                kConfigured | kEnabled);
      Command c = Request(g);
      c.digital_output_count = config.digital_outputs.size();
      if (c.digital_output_count > 0) c.digital_outputs[0] = {40, true};
      c.pwm_output_count = config.pwm_outputs.size();
      if (c.pwm_output_count > 0) {
        c.pwm_outputs[0] = {41, PwmMode::kPulse, 0.75};
      }
      EXPECT_TRUE(g.Accept(c, 1, 2000));
      g.Tick(3000, true);
      const auto after = g.snapshot();
      EXPECT_EQ(after.flags & (kCommandActive | kHardwareFault),
                kCommandActive);
      if (config.digital_outputs.empty()) continue;
      ASSERT_TRUE(after.digital_outputs[0].valid);
      EXPECT_TRUE(after.digital_outputs[0].value);
      EXPECT_TRUE(sim_base.GetDigitalOutput(40));
      ASSERT_TRUE(after.pwm_outputs[0].valid);
      EXPECT_DOUBLE_EQ(after.pwm_outputs[0].output, 0.75);
      EXPECT_EQ(sim_base.GetPwm(41), (PwmRequest{41, PwmMode::kPulse, 0.75}));

      // Disabling neutralizes both digital and PWM outputs to off.
      g.Tick(4000, false);
      const auto disabled = g.snapshot();
      EXPECT_FALSE(disabled.flags & kEnabled);
      EXPECT_FALSE(disabled.flags & kCommandActive);
      EXPECT_FALSE(sim_base.GetDigitalOutput(40));
      EXPECT_EQ(sim_base.GetPwm(41), (PwmRequest{.id = 41}));
      EXPECT_FALSE(disabled.digital_outputs[0].value);
      EXPECT_DOUBLE_EQ(disabled.pwm_outputs[0].output, 0.0);
    }
  }
}

// While a configure runs, or after one fails, the gateway reads no device, so
// a State it publishes then has no measurement in it: every motor and CAN
// sensor sample invalid with zero measurements, every RIO device sample and
// the health sample invalid. Scenario: a gateway read at 30 rotations, then
// reconfigured over several ticks, or failing its configure; published as
// valid, those 30 rotations are a frozen position a node takes for a live one
// for as long as the configure lasts. An in-progress configure raises no fault
// (every boot runs one); the first State after a successful one is read
// again.
// REQ-CONTRACT-32
TEST(Gateway, UnconfiguredStatesCarryNoValidSample) {
  class PendingBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config&) override {}
    ConfigureStatus PollConfigure() override { return status; }
    bool Read(State& s) override {
      const bool ok = FakeBackend::Read(s);
      for (std::size_t i = 0; i < s.digital_output_count; ++i) {
        s.digital_outputs[i].valid = true;
        s.digital_outputs[i].value = true;
      }
      for (std::size_t i = 0; i < s.analog_input_count; ++i) {
        s.analog_inputs[i].valid = true;
        s.analog_inputs[i].voltage = 3.3;
      }
      for (std::size_t i = 0; i < s.encoder_count; ++i) {
        s.encoders[i].valid = true;
        s.encoders[i].position_rot = 12.0;
        s.encoders[i].velocity_rps = 4.0;
      }
      for (std::size_t i = 0; i < s.pwm_output_count; ++i) {
        s.pwm_outputs[i].valid = true;
        s.pwm_outputs[i].output = 0.5;
      }
      return ok;
    }
    ConfigureStatus status{ConfigureStatus::kPending};
  } backend;
  backend.measurement = 3;
  auto config = SwerveConfig(true);
  config.digital_inputs.push_back({40, "beam", 1});
  config.digital_outputs.push_back({41, "solenoid", 2});
  config.analog_inputs.push_back({42, "pressure", 0});
  config.encoders.push_back(
      {43, "wheel", EncoderKind::kQuadrature, 3, 4, 2048, 0});
  config.pwm_outputs.push_back({44, "servo", 0});
  for (const auto& motor : config.motors) backend.positions[motor.id] = 30;
  const auto read = [&config](const State& s) {
    EXPECT_EQ(s.motor_count, config.motors.size());
    for (std::size_t i = 0; i < s.motor_count; ++i) {
      SCOPED_TRACE(config.motors[i].name);
      EXPECT_TRUE(s.motors[i].valid);
      EXPECT_EQ(s.motors[i].position_rot, 30.0);
    }
    for (std::size_t i = 0; i < s.sensor_count; ++i) {
      EXPECT_TRUE(s.sensors[i].valid) << config.sensors[i].name;
    }
    EXPECT_TRUE(s.digital_inputs[0].valid);
    EXPECT_TRUE(s.digital_outputs[0].valid);
    EXPECT_TRUE(s.analog_inputs[0].valid);
    EXPECT_TRUE(s.encoders[0].valid);
    EXPECT_TRUE(s.pwm_outputs[0].valid);
    EXPECT_TRUE(s.health.valid);
  };
  const auto unread = [&config](const State& s) {
    for (std::size_t i = 0; i < s.motor_count; ++i) {
      SCOPED_TRACE(config.motors[i].name);
      EXPECT_FALSE(s.motors[i].valid);
      EXPECT_EQ(s.motors[i].position_rot, 0.0);
      EXPECT_EQ(s.motors[i].velocity_rps, 0.0);
      EXPECT_EQ(s.motors[i].voltage, 0.0);
      EXPECT_EQ(s.motors[i].stator_current_a, 0.0);
      EXPECT_EQ(s.motors[i].supply_current_a, 0.0);
    }
    for (std::size_t i = 0; i < s.sensor_count; ++i) {
      SCOPED_TRACE(config.sensors[i].name);
      EXPECT_FALSE(s.sensors[i].valid);
      EXPECT_EQ(s.sensors[i].position_rot, 0.0);
      EXPECT_EQ(s.sensors[i].velocity_rps, 0.0);
    }
    EXPECT_FALSE(s.digital_inputs[0].valid);
    EXPECT_FALSE(s.digital_outputs[0].valid);
    EXPECT_FALSE(s.analog_inputs[0].valid);
    EXPECT_FALSE(s.encoders[0].valid);
    EXPECT_FALSE(s.pwm_outputs[0].valid);
    EXPECT_FALSE(s.health.valid);
  };
  Gateway g{config, backend, 1};
  g.Tick(1000, false);
  read(g.snapshot());

  auto changed = config;
  changed.motors[0].slots[0].p = 1;
  ASSERT_TRUE(g.BeginReconfigure(changed));
  for (const uint64_t now : {uint64_t{2000}, uint64_t{3000}, uint64_t{4000}}) {
    SCOPED_TRACE("configuring at " + std::to_string(now));
    g.Tick(now, false);
    ASSERT_TRUE(g.configuring());
    unread(g.snapshot());
    EXPECT_FALSE(g.snapshot().flags & kConfigured);
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
  }
  backend.status = Backend::ConfigureStatus::kDone;
  g.Tick(5000, false);
  ASSERT_TRUE(g.configured());
  {
    SCOPED_TRACE("first State after the configure");
    read(g.snapshot());
    EXPECT_TRUE(g.snapshot().flags & kConfigured);
  }

  config.motors[0].slots[0].p = 2;
  backend.status = Backend::ConfigureStatus::kPending;
  ASSERT_TRUE(g.BeginReconfigure(config));
  backend.status = Backend::ConfigureStatus::kFailed;
  for (const uint64_t now : {uint64_t{6000}, uint64_t{7000}}) {
    SCOPED_TRACE("after a failed configure, at " + std::to_string(now));
    g.Tick(now, false);
    ASSERT_FALSE(g.configured());
    unread(g.snapshot());
    EXPECT_FALSE(g.snapshot().flags & kConfigured);
    EXPECT_TRUE(g.snapshot().flags & kHardwareFault);
  }

  // A configure that completes within one call publishes nothing read under
  // the configuration before it either, until its own first Read.
  ASSERT_TRUE(g.Reconfigure(changed));
  {
    SCOPED_TRACE("configured, not yet read");
    unread(g.snapshot());
  }
  g.Tick(8000, false);
  read(g.snapshot());
}

// A dropped watchdog neutral must not leave the last demand in force: every
// Tick without an accepted command refreshes neutral until a fresh command
// supersedes it, matching the disabled and unhealthy paths.
// REQ-SAFE-17
TEST_F(SwerveGatewayTest, WatchdogNeutralRefreshesEveryTickUntilFreshCommand) {
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  g.Tick(6000, true);
  int neutrals = backend.neutral;
  // Active command: no neutral refresh.
  g.Tick(11000, true);
  EXPECT_EQ(backend.neutral, neutrals);
  uint64_t now = 1000 + config.command_timeout_us;
  g.Tick(now, true);
  ASSERT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_GT(backend.neutral, neutrals);
  for (int i = 0; i < 5; ++i) {
    neutrals = backend.neutral;
    now += 5000;
    g.Tick(now, true);
    EXPECT_EQ(backend.neutral, neutrals + 1) << "tick " << i;
  }
  // A fresh accepted command supersedes the refresh.
  ASSERT_TRUE(g.Accept(Request(g), 2, now));
  neutrals = backend.neutral;
  now += 5000;
  g.Tick(now, true);
  EXPECT_EQ(backend.neutral, neutrals);
  EXPECT_TRUE(g.snapshot().flags & kCommandActive);

  // Backend-unhealthy and disabled paths keep refreshing neutral too.
  backend.healthy = false;
  for (int i = 0; i < 3; ++i) {
    neutrals = backend.neutral;
    now += 5000;
    g.Tick(now, true);
    EXPECT_GE(backend.neutral, neutrals + 1);
  }
  backend.healthy = true;
  for (int i = 0; i < 3; ++i) {
    neutrals = backend.neutral;
    now += 5000;
    g.Tick(now, false);
    EXPECT_GE(backend.neutral, neutrals + 1);
    EXPECT_FALSE(g.Accept(Request(g), 10 + i, now));
  }
}

// Each request that breaks its row of the request table (README "Supported
// Hardware Requests") neutralizes its motor alone and counts once in
// neutralized_motor_count, on an enabled gateway: a nonzero feedforward in
// a mode whose row says zero included, and on a neutral request too, which
// the gateway sends as the zero-feedforward neutral.
// REQ-SAFE-47
TEST(Gateway, RangeErrorsNeutralizeOnlyTheirMotor) {
  SimBackend backend;
  auto config = SwerveConfig(true);
  config.motors[0].soft_limits = true;
  config.motors[0].reverse_limit_rot = -2;
  config.motors[0].forward_limit_rot = 2;
  Gateway g{config, backend, 1};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::array<MotorRequest, 11> invalid{{
      {config.motors[0].id, Mode::kVelocity, 0, nan, 0},
      {config.motors[0].id, Mode::kVelocity, 0, 21, 0},
      {config.motors[0].id, Mode::kDutyCycle, 0, 1.1, 0},
      {config.motors[0].id, Mode::kVoltage, 0, 13, 0},
      {config.motors[0].id, Mode::kPosition, 0, -3, 0},
      {config.motors[0].id, Mode::kMotionMagic, 0, 3, 0},
      {config.motors[0].id, Mode::kVelocity, 0, 1, nan},
      {config.motors[0].id, Mode::kVelocity, 0, 1, 13},
      {config.motors[0].id, Mode::kDutyCycle, 0, 0.5, 1},
      {config.motors[0].id, Mode::kVoltage, 0, 6, 2},
      {config.motors[0].id, Mode::kNeutral, 0, 0, 1},
  }};
  uint64_t now = 1000, sequence = 1;
  for (const auto& request : invalid) {
    SCOPED_TRACE(::testing::Message()
                 << "mode " << static_cast<int>(request.mode) << " demand "
                 << request.demand << " feedforward " << request.feedforward_v);
    g.Tick(now, true);
    const auto neutralized = g.snapshot().counters.neutralized_motor_count;
    auto command = Request(g);
    command.motors[0] = request;
    ASSERT_TRUE(g.Accept(command, sequence++, now));
    EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, neutralized + 1);
    g.Tick(++now, true);
    // SimBackend reports velocity and voltage demands as applied (not duty).
    EXPECT_DOUBLE_EQ(g.snapshot().motors[0].velocity_rps, 0);
    EXPECT_DOUBLE_EQ(g.snapshot().motors[0].voltage, 0);
    EXPECT_DOUBLE_EQ(g.snapshot().motors[1].velocity_rps, 1);
  }
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, invalid.size());
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
}

// Every bound of the request table is inclusive: a request at exactly its
// bound reaches the backend as sent and counts nothing (the devices layer
// clamps a demand to exactly its limit, REQ-SAFE-04), and the first
// representable value beyond it neutralizes that motor alone, counted once.
// REQ-SAFE-47
TEST(Gateway, RangeBoundsAreInclusive) {
  FakeBackend backend;
  auto config = SwerveConfig(true);
  auto& m = config.motors[0];
  m.soft_limits = true;
  m.reverse_limit_rot = -2;
  m.forward_limit_rot = 2;
  m.foc = true;
  m.max_torque_current_a = 10;
  Gateway g{config, backend, 1};
  const auto beyond = [](double bound) {
    return std::nextafter(bound, bound * 2);
  };
  const double v = m.max_voltage, rps = m.max_velocity_rps,
               amps = m.max_torque_current_a;
  const struct {
    Mode mode;
    double demand, feedforward_v;
    bool sent;
  } rows[] = {
      {Mode::kVelocity, rps, 0, true},
      {Mode::kVelocity, -rps, 0, true},
      {Mode::kVelocity, beyond(rps), 0, false},
      {Mode::kVelocity, beyond(-rps), 0, false},
      {Mode::kVoltage, v, 0, true},
      {Mode::kVoltage, -v, 0, true},
      {Mode::kVoltage, beyond(v), 0, false},
      {Mode::kVoltage, beyond(-v), 0, false},
      {Mode::kDutyCycle, 1, 0, true},
      {Mode::kDutyCycle, -1, 0, true},
      {Mode::kDutyCycle, beyond(1), 0, false},
      {Mode::kDutyCycle, beyond(-1), 0, false},
      {Mode::kPosition, m.reverse_limit_rot, 0, true},
      {Mode::kPosition, m.forward_limit_rot, 0, true},
      {Mode::kPosition, beyond(m.reverse_limit_rot), 0, false},
      {Mode::kPosition, beyond(m.forward_limit_rot), 0, false},
      {Mode::kTorqueCurrent, amps, 0, true},
      {Mode::kTorqueCurrent, -amps, 0, true},
      {Mode::kTorqueCurrent, beyond(amps), 0, false},
      {Mode::kTorqueCurrent, beyond(-amps), 0, false},
      {Mode::kVelocity, 1, v, true},
      {Mode::kVelocity, 1, -v, true},
      {Mode::kVelocity, 1, beyond(v), false},
      {Mode::kPosition, 0, -v, true},
      {Mode::kPosition, 0, v, true},
      {Mode::kPosition, 0, beyond(-v), false},
  };
  uint64_t now = 1000, sequence = 1;
  for (const auto& row : rows) {
    SCOPED_TRACE(::testing::Message()
                 << "mode " << static_cast<int>(row.mode) << " demand "
                 << row.demand << " feedforward " << row.feedforward_v);
    g.Tick(now, true);
    const auto neutralized = g.snapshot().counters.neutralized_motor_count;
    auto command = Request(g);
    const MotorRequest request{m.id, row.mode, 0, row.demand,
                               row.feedforward_v};
    command.motors[0] = request;
    ASSERT_TRUE(g.Accept(command, sequence++, now++));
    ASSERT_EQ(backend.last_requests.size(), config.motors.size());
    const MotorRequest neutral{m.id, Mode::kNeutral, 0, 0, 0};
    EXPECT_EQ(backend.last_requests[0], row.sent ? request : neutral);
    EXPECT_EQ(backend.last_requests[1], command.motors[1]);
    EXPECT_EQ(g.snapshot().counters.neutralized_motor_count,
              neutralized + (row.sent ? 0 : 1));
  }
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
}

// A torque-current request reaches the backend as sent only for a motor with
// foc and a positive max_torque_current_a, within that limit and with no
// feedforward; 0 A is a driving request, applied as sent, not neutral. Any
// other torque-current request neutralizes that motor alone (counted), while
// the rest of the command drives. (A torque-current motor has no follower:
// config load refuses one.)
// REQ-SAFE-43
TEST(Gateway, TorqueCurrentDrivesOnlyAFocMotorWithinItsLimit) {
  FakeBackend backend;
  auto config = SwerveConfig(true);
  config.motors[0].foc = true;
  config.motors[0].max_torque_current_a = 10;
  config.motors[2].foc = true;  // No limit: the mode stays refused.
  Gateway g{config, backend, 1};
  const struct {
    const char* label;
    std::size_t motor;
    double demand, feedforward_v;
    bool sent;
  } rows[] = {
      {"at the limit", 0, -10, 0, true},
      {"0 A", 0, 0, 0, true},
      {"over the limit", 0, 10.5, 0, false},
      {"with feedforward", 0, 5, 0.5, false},
      {"no foc, no limit", 1, 0, 0, false},
      {"foc, no limit", 2, 0, 0, false},
  };
  uint64_t now = 1000, sequence = 1;
  uint32_t neutralized = 0;
  for (const auto& row : rows) {
    SCOPED_TRACE(row.label);
    g.Tick(now, true);
    auto command = Request(g);
    const MotorRequest torque{config.motors[row.motor].id, Mode::kTorqueCurrent,
                              0, row.demand, row.feedforward_v};
    command.motors[row.motor] = torque;
    ASSERT_TRUE(g.Accept(command, sequence++, now++));
    ASSERT_EQ(backend.last_requests.size(), config.motors.size());
    const MotorRequest neutral{torque.id, Mode::kNeutral, 0, 0, 0};
    EXPECT_EQ(backend.last_requests[row.motor], row.sent ? torque : neutral);
    neutralized += row.sent ? 0 : 1;
    EXPECT_EQ(backend.last_requests[3], command.motors[3]);
  }
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, neutralized);
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 0u);
}

uint64_t stalling_clock_us = 0;
uint64_t StallingClock() { return stalling_clock_us; }

// If Backend::Read() stalls or the loop is preempted past command_timeout_us
// after Tick's entry timestamp `now`, Tick() must re-check command expiry
// against the post-Read clock and neutralize the active command, and Accept()
// must reject a command whose observation is already aged >= command_timeout_us
// at the current clock even when called with the stale pre-Read `now`.
// REQ-SAFE-17, REQ-SAFE-18
TEST(Gateway,
     ClockAdvancingAcrossReadExpiresActiveCommandAndRejectsAgedAccept) {
  class StallingReadBackend : public FakeBackend {
   public:
    bool Read(State& s) override {
      if (stall_us != 0) stalling_clock_us += stall_us;
      return FakeBackend::Read(s);
    }
    uint64_t stall_us{0};
  } backend;

  const auto config = SwerveConfig(true);
  Gateway g{config, backend, 1};
  g.SetClock(StallingClock);

  // 1. Active command expires during a stalled Backend::Read().
  stalling_clock_us = 1000;
  g.Tick(1000, true);
  const auto cmd_t1000 = Request(g);
  ASSERT_TRUE(g.Accept(cmd_t1000, 1, 1000));
  ASSERT_TRUE(g.snapshot().flags & kCommandActive);
  const uint64_t epoch_before = g.snapshot().epoch;
  const int neutrals_before = backend.neutral;

  // Tick enters at 90000 (< 101000 expiry), but Read() stalls 20000 us so the
  // clock reaches 110000 (>= 101000) before Read() returns.
  stalling_clock_us = 90000;
  backend.stall_us = 20000;
  g.Tick(90000, true);
  EXPECT_EQ(g.snapshot().sample_time_us, 110000u);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_GT(g.snapshot().epoch, epoch_before);
  EXPECT_GT(backend.neutral, neutrals_before);
  EXPECT_EQ(g.last_command_expiry().count, 1u);
  EXPECT_EQ(g.last_command_expiry().neutral_us, 110000u);
  EXPECT_EQ(g.command_expiry_us(), 0u);

  // 2. Accept() called with the stale pre-Read `now` rejects a command whose
  // observation is already >= command_timeout_us old at the post-Read clock.
  backend.stall_us = 0;
  stalling_clock_us = 200000;
  g.Tick(200000, true);
  const auto cmd_t200000 = Request(g);
  stalling_clock_us = 290000;
  backend.stall_us = 20000;  // Post-Read clock = 310000 (>= 200000 + 100000).
  g.Tick(290000, true);
  ASSERT_EQ(g.snapshot().epoch, cmd_t200000.epoch);
  const int applied_before = backend.applied;
  EXPECT_FALSE(g.Accept(cmd_t200000, 2, 290000));
  EXPECT_EQ(backend.applied, applied_before);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.snapshot().counters.rejected_command_count, 1u);

  // 3. A command that is still fresh at the post-Read clock is accepted and
  // records accepted_at_ = check_now (the post-Read clock).
  backend.stall_us = 0;
  stalling_clock_us = 400000;
  g.Tick(400000, true);
  const auto fresh = Request(g);
  stalling_clock_us = 405000;
  EXPECT_TRUE(g.Accept(fresh, 3, 400000));
  EXPECT_TRUE(g.snapshot().flags & kCommandActive);
  // Advance past expiry and verify last_command_expiry_ reports accepted_us =
  // 405000 (check_now), not the stale 400000.
  stalling_clock_us = 400000 + config.command_timeout_us;
  g.Tick(stalling_clock_us, true);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.last_command_expiry().accepted_us, 405000u);
}

// A Tick whose clock is behind the command in force expires it, even when it
// is behind only the command's acceptance and not the State it observed: no
// age is measured on a clock that went back. At the acceptance instant the
// command stays in force.
// REQ-SAFE-18
TEST_F(SwerveGatewayTest, ATickBehindTheCommandsAcceptanceExpiresIt) {
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 5000));
  g.Tick(5000, true);
  ASSERT_TRUE(g.snapshot().flags & kCommandActive);
  const auto epoch = g.snapshot().epoch;
  g.Tick(4999, true);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.snapshot().epoch, epoch + 1);
  EXPECT_EQ(g.last_command_expiry().count, 1u);
  EXPECT_EQ(g.last_command_expiry().neutral_us, 4999u);
  EXPECT_EQ(g.last_command_expiry().observed_us, 1000u);
  EXPECT_EQ(g.last_command_expiry().accepted_us, 5000u);
}

}  // namespace
}  // namespace talos::hardware
