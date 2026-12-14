// Command and clock-probe cadence, heartbeat boundaries, and owner-timeout
// edge cases on HardwareNode through the in-process gateway on synthetic time
// (docs/TESTING.md §2, §9).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_fixture.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/ipc/publisher.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)

// Ticks `node` as Run() does while no input arrives before `until_us`: at
// each duty NextDutyUs() names before it. `now_us` ends at the last one.
void TickDutiesBefore(HardwareNode& node, uint64_t& now_us, uint64_t until_us) {
  for (uint64_t due_us = node.NextDutyUs(now_us); due_us < until_us;
       due_us = node.NextDutyUs(now_us)) {
    now_us = due_us;
    node.Tick(now_us);
  }
}

// A disabled robot: every State says the gateway cannot take a command, so
// each owner flushes neutral requests (NeutralCommand, as the devices layer
// does), stamped with the latest State each one observed. Between
// transitions only the merged observation changes. The bridge sends one
// command per heartbeat (plus the first at once), whatever the owners'
// phases against the State cadence. Sending every change of the
// observation made the rate follow the phases: 51 commands a second when
// both owners observed the same State, 101 when a State landed between the
// drivetrain's tick and the intake's.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, NotReadyCommandRateIsOnePerHeartbeat) {
  const auto rate_cfg =
      config::ParseRobotConfigString(TwoOwnerToml("rate_robot", 5000, 20000));
  const uint64_t rate_config_id = NodeConfigId(rate_cfg);
  const std::vector<uint16_t>& drive_ids =
      rate_cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids =
      rate_cfg.subsystems.at("intake").motors;
  constexpr uint64_t kStartUs = 1'000'000;
  // The gateway clock runs this far behind the bridge's.
  constexpr uint64_t kBehindUs = 900'000;
  constexpr uint64_t kStatePeriodUs = 5'000;
  constexpr uint64_t kWindowUs = 1'000'000;
  // Phases are offset from the States' instants by 500 us, so an owner's
  // tick never coincides with a State's receipt.
  for (uint64_t drive_phase_us = 500; drive_phase_us < 5'000;
       drive_phase_us += 1'000) {
    for (uint64_t intake_phase_us = 500; intake_phase_us < 20'000;
         intake_phase_us += 1'000) {
      SCOPED_TRACE(::testing::Message()
                   << "drivetrain phase " << drive_phase_us
                   << " us, intake phase " << intake_phase_us << " us");
      Bridge bridge{rate_cfg};
      HardwareNode& node = bridge.node;
      ASSERT_EQ(node.heartbeat_us(), 20'000u);
      ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
      ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
      State state = TrustState(rate_config_id, 11, 1, 0);
      state.flags = kConfigured;  // disabled
      uint64_t now_us = kStartUs;
      uint64_t next_state_us = kStartUs;
      uint64_t next_drive_us = kStartUs + drive_phase_us;
      uint64_t next_intake_us = kStartUs + intake_phase_us;
      const uint64_t end_us = kStartUs + 20'000 + kWindowUs;
      for (;;) {
        const uint64_t event_us =
            std::min({next_state_us, next_drive_us, next_intake_us});
        if (event_us > end_us) break;
        TickDutiesBefore(node, now_us, event_us);
        now_us = event_us;
        if (event_us == next_state_us) {
          state.sample_time_us = now_us - kBehindUs;
          ASSERT_TRUE(bridge.gateway.Deliver(state, now_us));
          next_state_us += kStatePeriodUs;
        }
        bool published = false;
        if (event_us == next_drive_us) {
          PublishCommand(drive_pub, NeutralCommand(state, drive_ids));
          next_drive_us += 5'000;
          published = true;
        }
        if (event_us == next_intake_us) {
          PublishCommand(intake_pub, NeutralCommand(state, roller_ids));
          next_intake_us += 20'000;
          published = true;
        }
        if (published) node.Tick(now_us);
      }
      ASSERT_EQ(node.identity_rejected(), 0u);

      std::vector<uint64_t> sent_us;
      for (const auto& frame : bridge.gateway.TakeSent()) {
        if (frame.type == protocol::FrameType::kHardwareCommand) {
          sent_us.push_back(frame.sent_us);
        }
      }
      ASSERT_FALSE(sent_us.empty());
      const uint64_t first_us = sent_us.front();
      const auto in_window = std::count_if(
          sent_us.begin(), sent_us.end(),
          [first_us](uint64_t us) { return us <= first_us + kWindowUs; });
      const auto expected =
          static_cast<std::ptrdiff_t>(1 + (kWindowUs / node.heartbeat_us()));
      EXPECT_GE(in_window, expected - 1) << "in the second from " << first_us;
      EXPECT_LE(in_window, expected + 1) << "in the second from " << first_us;
    }
  }
}

// NotReadyNextDutyUsIsTheHeartbeat's case for States carrying `flags`.
void NotReadyObservationWaitsForTheHeartbeat(const config::RobotConfig& cfg,
                                             uint32_t flags) {
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Subscriber<bridge::BridgeStatus> statuses{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  constexpr uint64_t kStartUs = 1'000'000;
  constexpr uint64_t kRequestUs = kStartUs + 7'000;
  const uint64_t heartbeat_us = node.heartbeat_us();
  ASSERT_EQ(heartbeat_us, 20'000u);

  State state = TrustState(NodeConfigId(cfg), 11, 1, 1000);
  state.flags = flags;
  ASSERT_TRUE(gateway.Deliver(state, kStartUs));
  PublishCommand(pub, NeutralCommand(state, roller));
  node.Tick(kRequestUs);
  ASSERT_EQ(node.commands_sent(), 1u);
  state.sample_time_us = 2000;
  ASSERT_TRUE(gateway.Deliver(state, kStartUs + 8'000));
  PublishCommand(pub, NeutralCommand(state, roller));
  uint64_t now_us = kStartUs + 9'000;
  node.Tick(now_us);
  EXPECT_EQ(node.commands_sent(), 1u) << "an observation alone sent at once";
  gateway.TakeSent();
  Drain(statuses);

  // Every duty before the intake's owner timeout (at kStartUs + 59'001,
  // whose Tick changes only the bridge's own merge).
  std::vector<SentCommand> commands;
  for (uint64_t due_us = node.NextDutyUs(now_us); due_us < kStartUs + 50'000;
       due_us = node.NextDutyUs(now_us)) {
    ASSERT_GT(due_us, now_us) << "nothing is pending at " << now_us;
    if (due_us - 1 > now_us) {
      node.Tick(due_us - 1);
      EXPECT_TRUE(gateway.TakeSent().empty()) << "early, at " << due_us - 1;
      EXPECT_FALSE(statuses.read()) << "early, at " << due_us - 1;
    }
    now_us = due_us;
    node.Tick(now_us);
    const auto frames = gateway.TakeSent();
    const bool status = statuses.read().has_value();
    EXPECT_TRUE(!frames.empty() || status) << "no work at " << now_us;
    for (const auto& command : Commands(frames)) {
      commands.push_back({now_us, command});
    }
  }

  ASSERT_EQ(commands.size(), 2u);
  for (std::size_t i = 0; i < commands.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(commands[i].sent_us, kRequestUs + ((i + 1) * heartbeat_us));
    EXPECT_EQ(commands[i].command.observed_time_us, 2000u);
  }
}

// NextDutyUsIsWhenTickNextHasWork (hardware_node_test.cc) while the gateway
// cannot take a command, for each State that says so (disabled; unconfigured,
// which an uncommissioned gateway also reports; faulted): a request that
// changes only the merged observation does not send, and NextDutyUs() names
// the heartbeat that carries it rather than now. Ticking just before each
// duty does nothing, and each duty it names has work (a frame to the gateway
// or a /hw/status), so the loop neither sends early nor wakes every
// millisecond for a send Tick will not make.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, NotReadyNextDutyUsIsTheHeartbeat) {
  struct Row {
    const char* name;
    uint32_t flags;
  };
  for (const Row row :
       {Row{"disabled", kConfigured}, Row{"unconfigured", kEnabled},
        Row{"faulted", kConfigured | kEnabled | kHardwareFault}}) {
    SCOPED_TRACE(row.name);
    NotReadyObservationWaitsForTheHeartbeat(cfg, row.flags);
  }
}

// While the gateway cannot take a command, a change of a motor demand, a
// digital output or a PWM output still sends at once; only a change of the
// observation alone waits for the heartbeat. The devices layer flushes
// neutral then, so the change comes from a request published as is, as a
// node outside the devices layer could: the bridge forwards an output
// whatever the State says and the gateway refuses it while disabled, but the
// neutral that replaces it must not wait a heartbeat. The duties NextDutyUs()
// names afterwards count the heartbeat from that send.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, NotReadyOutputChangeSendsAtOnce) {
  const std::vector<uint16_t>& roller_ids = cfg.subsystems.at("intake").motors;
  struct Row {
    const char* name;
    // Makes `request` drive the row's output.
    void (*drive)(Command& request, uint16_t beacon, uint16_t strip);
    // Whether `command` drives it.
    bool (*driven)(const Command& command, uint16_t roller);
  };
  const Row rows[] = {
      {"motor demand",
       [](Command& request, uint16_t, uint16_t) {
         request.motors[0].mode = Mode::kVoltage;
         request.motors[0].demand = 4.0;
       },
       [](const Command& command, uint16_t id) {
         return MotorOf(command, id).mode == Mode::kVoltage;
       }},
      {"digital output",
       [](Command& request, uint16_t b, uint16_t) {
         request.digital_output_count = 1;
         request.digital_outputs[0] = {b, true};
       },
       [](const Command& command, uint16_t) {
         return command.digital_outputs[0].value;
       }},
      {"PWM output",
       [](Command& request, uint16_t, uint16_t s) {
         request.pwm_output_count = 1;
         request.pwm_outputs[0] = {s, PwmMode::kPulse, 0.5};
       },
       [](const Command& command, uint16_t) {
         return command.pwm_outputs[0].mode == PwmMode::kPulse;
       }},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    Bridge rig{cfg};
    HardwareNode& node = rig.node;
    InProcessGateway& gateway = rig.gateway;
    ipc::Publisher<Packet> pub{RequestTopic("intake")};
    constexpr uint64_t kStartUs = 1'000'000;
    const uint64_t heartbeat_us = node.heartbeat_us();
    ASSERT_EQ(heartbeat_us, 20'000u);

    State disabled = TrustState(config_id, 11, 1, 1000);
    disabled.flags = kConfigured;
    ASSERT_TRUE(gateway.Deliver(disabled, kStartUs));
    const Command neutral = NeutralCommand(disabled, roller_ids);
    PublishCommand(pub, neutral);
    node.Tick(kStartUs + 7'000);
    ASSERT_EQ(node.commands_sent(), 1u);
    gateway.TakeSent();

    // The same observation, each time: only the output changes.
    Command driven = neutral;
    row.drive(driven, beacon, strip);
    std::vector<SentCommand> commands;
    constexpr uint64_t kDrivenUs = kStartUs + 9'000;
    constexpr uint64_t kNeutralUs = kStartUs + 10'000;
    PublishCommand(pub, driven);
    TickCollectCommands(rig, kDrivenUs, commands);
    PublishCommand(pub, neutral);
    TickCollectCommands(rig, kNeutralUs, commands);

    // Up to just before the intake's owner timeout at kNeutralUs + 50'001.
    uint64_t now_us = kNeutralUs;
    for (uint64_t due_us = node.NextDutyUs(now_us); due_us < kStartUs + 55'000;
         due_us = node.NextDutyUs(now_us)) {
      ASSERT_GT(due_us, now_us) << "nothing is pending at " << now_us;
      now_us = due_us;
      TickCollectCommands(rig, now_us, commands);
    }

    const std::array<uint64_t, 4> expected_us = {
        kDrivenUs, kNeutralUs, kNeutralUs + heartbeat_us,
        kNeutralUs + (2 * heartbeat_us)};
    ASSERT_EQ(commands.size(), expected_us.size());
    for (std::size_t i = 0; i < commands.size(); ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(commands[i].sent_us, expected_us[i]);
      EXPECT_EQ(row.driven(commands[i].command, roller), i == 0);
      EXPECT_EQ(commands[i].command.observed_time_us, 1000u);
    }
  }
}

// While the gateway cannot take a command (!GatewayReady), a change of any
// identity word (epoch, boot_id, or config_id transition) still sends at once
// without waiting for the heartbeat period, whereas a change of the
// observation alone right before it does not; subsequent heartbeats count from
// that immediate send.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, NotReadyIdentityChangeSendsAtOnce) {
  const std::vector<uint16_t>& roller_ids = cfg.subsystems.at("intake").motors;
  enum class IdentityChange { kEpoch, kBootId, kConfigId };
  struct Row {
    const char* name;
    IdentityChange kind;
  };
  for (const Row row : {Row{"epoch", IdentityChange::kEpoch},
                        Row{"boot_id", IdentityChange::kBootId},
                        Row{"config_id", IdentityChange::kConfigId}}) {
    SCOPED_TRACE(row.name);
    Bridge rig{cfg};
    HardwareNode& node = rig.node;
    InProcessGateway& gateway = rig.gateway;
    ipc::Publisher<Packet> pub{RequestTopic("intake")};
    constexpr uint64_t kStartUs = 1'000'000;
    const uint64_t heartbeat_us = node.heartbeat_us();
    ASSERT_EQ(heartbeat_us, 20'000u);

    // Initial disabled State and neutral request: establishes last_sent_cmd_.
    State state = TrustState(config_id, 11, 1, 1'000);
    state.flags = kConfigured;
    ASSERT_TRUE(gateway.Deliver(state, kStartUs));
    PublishCommand(pub, NeutralCommand(state, roller_ids));
    node.Tick(kStartUs + 1'000);
    ASSERT_EQ(node.commands_sent(), 1u);
    gateway.TakeSent();

    // Control: an observation-only change while disabled waits for the
    // heartbeat (due at kStartUs + 21'000).
    state.sample_time_us = 2'000;
    ASSERT_TRUE(gateway.Deliver(state, kStartUs + 2'000));
    PublishCommand(pub, NeutralCommand(state, roller_ids));
    node.Tick(kStartUs + 3'000);
    EXPECT_EQ(node.commands_sent(), 1u)
        << "observation-only change while disabled must wait for heartbeat";
    EXPECT_TRUE(Commands(gateway.TakeSent()).empty());

    // Now change the row's identity word well before the heartbeat is due.
    State next_state = state;
    if (row.kind == IdentityChange::kEpoch) {
      next_state.epoch = 2;
      next_state.sample_time_us = 3'000;
      ASSERT_TRUE(gateway.Deliver(next_state, kStartUs + 4'000));
    } else if (row.kind == IdentityChange::kBootId) {
      // Keep epoch and sample_time_us unchanged so only boot_id differs.
      next_state.boot_id = 12;
      next_state.sample_time_us = 1'000;
      next_state = Answering(node, next_state);
      ASSERT_TRUE(gateway.Deliver(next_state, kStartUs + 4'000));
    } else {
      // Gateway briefly reports a foreign config_id, then returns to ours
      // while still unconfigured (!GatewayReady), keeping boot_id and epoch.
      State foreign = state;
      foreign.config_id = config_id + 1;
      foreign.flags = 0;
      foreign.sample_time_us = 2'500;
      ASSERT_TRUE(gateway.Deliver(foreign, kStartUs + 3'500));
      next_state.config_id = config_id;
      next_state.flags = 0;
      next_state.sample_time_us = 3'000;
      ASSERT_TRUE(gateway.Deliver(next_state, kStartUs + 4'000));
    }
    gateway.TakeSent();

    std::vector<SentCommand> commands;
    constexpr uint64_t kChangedUs = kStartUs + 5'000;
    PublishCommand(pub, NeutralCommand(next_state, roller_ids));
    TickCollectCommands(rig, kChangedUs, commands);
    ASSERT_EQ(commands.size(), 1u)
        << "identity change while !GatewayReady must send immediately";
    EXPECT_EQ(commands[0].sent_us, kChangedUs);
    EXPECT_EQ(commands[0].command.config_id, next_state.config_id);
    EXPECT_EQ(commands[0].command.boot_id, next_state.boot_id);
    EXPECT_EQ(commands[0].command.epoch, next_state.epoch);
    EXPECT_EQ(commands[0].command.observed_time_us, next_state.sample_time_us);

    // Subsequent heartbeats count from kChangedUs, up to before intake's
    // 50 ms owner timeout at kChangedUs + 50'001.
    uint64_t now_us = kChangedUs;
    for (uint64_t due_us = node.NextDutyUs(now_us);
         due_us < kChangedUs + 48'000; due_us = node.NextDutyUs(now_us)) {
      ASSERT_GT(due_us, now_us) << "nothing is pending at " << now_us;
      now_us = due_us;
      TickCollectCommands(rig, now_us, commands);
    }

    const std::array<uint64_t, 3> expected_us = {
        kChangedUs, kChangedUs + heartbeat_us, kChangedUs + (2 * heartbeat_us)};
    ASSERT_EQ(commands.size(), expected_us.size());
    for (std::size_t i = 0; i < commands.size(); ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(commands[i].sent_us, expected_us[i]);
      EXPECT_EQ(commands[i].command.boot_id, next_state.boot_id);
      EXPECT_EQ(commands[i].command.epoch, next_state.epoch);
      EXPECT_EQ(commands[i].command.config_id, next_state.config_id);
    }
  }
}

// Clock probes run on their 20 ms cadence (at most one outstanding, replaced
// after 100 ms unanswered) regardless of whether the gateway has sent a State,
// is configured, commissioned, faulted, disabled, or enabled, and without any
// active subsystem requests.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, ClockProbeCadenceIsIndependentOfGatewayReady) {
  constexpr uint64_t kStartUs = 1'000'000;
  constexpr uint64_t kProbePeriodUs = 20'000;
  constexpr uint64_t kProbeRetryUs = 100'000;

  // 1. Before any State has been observed (no requests either): initial probe
  // sends immediately, stays at one outstanding through kProbeRetryUs, and
  // retries at kProbeRetryUs + 1.
  {
    SCOPED_TRACE("before any state");
    Bridge rig{cfg};
    rig.node.Tick(kStartUs);
    EXPECT_EQ(ClockProbes(rig.gateway.TakeSent()),
              std::vector<uint64_t>{kStartUs});
    rig.node.Tick(kStartUs + kProbePeriodUs);
    rig.node.Tick(kStartUs + kProbeRetryUs);
    EXPECT_TRUE(ClockProbes(rig.gateway.TakeSent()).empty());
    rig.node.Tick(kStartUs + kProbeRetryUs + 1);
    EXPECT_EQ(ClockProbes(rig.gateway.TakeSent()),
              std::vector<uint64_t>{kStartUs + kProbeRetryUs + 1});
    EXPECT_EQ(rig.node.commands_sent(), 0u);
  }

  // 2. Across every readiness state (disabled, unconfigured, faulted,
  // uncommissioned, and enabled): echoed probes advance on the 20 ms cadence
  // and never send a second probe while one is outstanding.
  struct Row {
    const char* name;
    bool simulation;
    uint32_t flags;
  };
  for (const Row row :
       {Row{"disabled", true, kConfigured}, Row{"unconfigured", true, 0},
        Row{"faulted", true, kConfigured | kEnabled | kHardwareFault},
        Row{"uncommissioned", false, kConfigured | kEnabled},
        Row{"enabled", true, kConfigured | kEnabled}}) {
    SCOPED_TRACE(row.name);
    HardwareNode node{cfg, "127.0.0.1", 5802, 5803, row.simulation};
    InProcessGateway gateway{node};
    const uint64_t row_config_id =
        row.simulation ? config_id : ConfigurationId(cfg.hardware);

    // Probe 1 at kStartUs.
    node.Tick(kStartUs);
    ASSERT_EQ(ClockProbes(gateway.TakeSent()), std::vector<uint64_t>{kStartUs});

    // Echo probe 1 in a State carrying this row's readiness flags.
    State state = TrustState(row_config_id, 11, 1, 5'000);
    state.flags = row.flags;
    state.clock_probe_time_us = kStartUs;
    ASSERT_TRUE(gateway.Deliver(state, kStartUs + 5'000));
    EXPECT_TRUE(ClockProbes(gateway.TakeSent()).empty());

    // 1 us before the 20 ms period: no probe yet; at 20 ms: probe 2 sends.
    node.Tick(kStartUs + kProbePeriodUs - 1);
    EXPECT_TRUE(ClockProbes(gateway.TakeSent()).empty());
    const uint64_t probe2_us = kStartUs + kProbePeriodUs;
    node.Tick(probe2_us);
    EXPECT_EQ(ClockProbes(gateway.TakeSent()),
              std::vector<uint64_t>{probe2_us});

    // While probe 2 is unanswered, another 20 ms passing sends no probe.
    node.Tick(probe2_us + kProbePeriodUs);
    EXPECT_TRUE(ClockProbes(gateway.TakeSent()).empty());

    // Echoing probe 2 after >= 20 ms completes it and immediately sends probe
    // 3; echoing probe 3 then advances to probe 4 exactly 20 ms later.
    const uint64_t echo2_us = probe2_us + kProbePeriodUs + 5'000;
    state.sample_time_us = 45'000;
    state.clock_probe_time_us = probe2_us;
    ASSERT_TRUE(gateway.Deliver(state, echo2_us));
    EXPECT_EQ(ClockProbes(gateway.TakeSent()), std::vector<uint64_t>{echo2_us});

    state.sample_time_us = 50'000;
    state.clock_probe_time_us = echo2_us;
    ASSERT_TRUE(gateway.Deliver(state, echo2_us + 5'000));
    EXPECT_TRUE(ClockProbes(gateway.TakeSent()).empty());

    node.Tick(echo2_us + kProbePeriodUs - 1);
    EXPECT_TRUE(ClockProbes(gateway.TakeSent()).empty());
    node.Tick(echo2_us + kProbePeriodUs);
    EXPECT_EQ(ClockProbes(gateway.TakeSent()),
              std::vector<uint64_t>{echo2_us + kProbePeriodUs});
    EXPECT_EQ(node.commands_sent(), 0u);
  }
}

// While the gateway can take a command, a request that changes only the
// merged observation sends at once: the gateway ages every output from that
// observation, and holding it for a heartbeat would spend up to 20 ms of the
// silent-owner tolerance ARCHITECTURE.md "The tick" states.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, ReadyObservationChangeSendsAtOnce) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1'000'000));
  PublishCommand(pub, IntakeRequest(cfg, 4.0));
  node.Tick(1'001'000);
  ASSERT_EQ(node.commands_sent(), 1u);
  gateway.TakeSent();

  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 2000), 1'002'000));
  Command request = IntakeRequest(cfg, 4.0);
  request.observed_time_us = 2000;
  PublishCommand(pub, request);
  node.Tick(1'003'000);
  EXPECT_EQ(node.commands_sent(), 2u);
  const auto commands = Commands(gateway.TakeSent());
  ASSERT_EQ(commands.size(), 1u);
  EXPECT_EQ(commands[0].observed_time_us, 2000u);
}

// Until a State has been observed nothing is commanded, even while a
// request is merged and active (one stamped with the identity of no State,
// which the merge admits): there is no boot, epoch or observation a command
// could carry that the gateway would accept.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, NoCommandBeforeTheFirstState) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  Command request = IntakeRequest(cfg, 4.0);
  request.boot_id = 0;
  request.epoch = 0;
  request.observed_time_us = 0;
  PublishCommand(pub, request);
  constexpr uint64_t kStartUs = 1'000'000;
  node.Tick(kStartUs);
  ASSERT_EQ(MotorOf(node.current_command(), request.motors[0].id).mode,
            Mode::kVoltage)
      << "the request did not merge, so nothing could have been sent";
  // Every millisecond up to the intake's 50 ms owner timeout.
  for (uint64_t now_us = kStartUs; now_us < kStartUs + 50'000;
       now_us += 1'000) {
    node.Tick(now_us);
    EXPECT_TRUE(Commands(bridge.gateway.TakeSent()).empty()) << "at " << now_us;
  }
  EXPECT_EQ(node.commands_sent(), 0u);
}

// The unchanged-merge heartbeat is a fifth of command_timeout_us, at most
// 20 ms (DATA_FLOW.md "Link rates and endpoints"): the gateway hears a live
// merge at least five times per timeout whatever the config chose. Rows span
// the timeouts config load accepts at a 5 ms [robot] period, 50 ms to 500 ms.
// REQ-RT-13
TEST_F(HardwareNodeTrustTest, TheHeartbeatIsAFifthOfTheTimeoutAtMost20Ms) {
  struct Row {
    uint32_t command_timeout_us;
    uint64_t heartbeat_us;
  };
  for (const Row row : {Row{50'000, 10'000}, Row{60'000, 12'000},
                        Row{100'000, 20'000}, Row{500'000, 20'000}}) {
    SCOPED_TRACE(::testing::Message()
                 << "command_timeout_us " << row.command_timeout_us);
    std::string toml{kTrustToml};
    const std::string period = "period_us = 5000\n";
    toml.insert(toml.find(period) + period.size(),
                "command_timeout_us = " +
                    std::to_string(row.command_timeout_us) + "\n");
    const auto row_cfg = config::ParseRobotConfigString(toml);
    ASSERT_EQ(row_cfg.hardware.command_timeout_us, row.command_timeout_us);
    const HardwareNode node{row_cfg, "127.0.0.1", 5802, 5803, true};
    EXPECT_EQ(node.heartbeat_us(), row.heartbeat_us);
  }
}

// A controller transition resets every owner in the merge until its next
// request, which must keep dropping their demands; /hw/status must not
// report it as an owner timeout. Seen: a timed_out_mask bit for one status
// at the disabled-to-enabled edge in 3 to 5 of 10 sim runs, which Studio's
// link-timeout-mask detector warns on (REQ-OPS-20). An owner that does go
// silent sets its bit one microsecond past its owner timeout, clears it with
// its next accepted request, and counts one owner-timeout episode however
// many ticks pass in it.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest,
       EnableEdgeSetsNoTimedOutBitAndASilentOwnerCountsOneTimeout) {
  const std::vector<uint16_t>& drive_ids =
      cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids = cfg.subsystems.at("intake").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kStartUs = 1'000'000;

  // Disabled, both owners flushing neutral every 5 ms.
  State disabled = TrustState(config_id, 11, 1, 1000);
  disabled.flags = kConfigured;
  Acknowledge(rig, config_id, kStartUs - 500);
  ASSERT_TRUE(rig.gateway.Deliver(disabled, kStartUs));
  for (uint64_t now_us = kStartUs + 1000; now_us < kStartUs + 20'000;
       now_us += 5000) {
    PublishCommand(drive_pub, NeutralCommand(disabled, drive_ids));
    PublishCommand(intake_pub, NeutralCommand(disabled, roller_ids));
    node.Tick(now_us);
  }
  ASSERT_EQ(node.Status(kStartUs + 19'000).timed_out_mask(), 0u);

  // The enable edge: a new epoch, which times both owners out in the merge.
  constexpr uint64_t kEnableUs = kStartUs + 20'000;
  const State enabled = TrustState(config_id, 11, 2, 20'000);
  ASSERT_TRUE(rig.gateway.Deliver(enabled, kEnableUs));
  ASSERT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(TimedOutMask(node, kEnableUs), 0u);

  // Both owners' first requests of the new epoch, then the intake falls
  // silent while the drivetrain keeps its period.
  constexpr uint64_t kLastIntakeUs = kEnableUs + 1000;
  PublishCommand(drive_pub, NeutralCommand(enabled, drive_ids));
  PublishCommand(intake_pub, NeutralCommand(enabled, roller_ids));
  node.Tick(kLastIntakeUs);
  EXPECT_EQ(node.Status(kLastIntakeUs).timed_out_mask(), 0u);
  uint64_t now_us = kLastIntakeUs;
  while (now_us < kLastIntakeUs + owner_timeout_us + 30'000) {
    now_us += 5000;
    PublishCommand(drive_pub, NeutralCommand(enabled, drive_ids));
    node.Tick(now_us);
  }
  EXPECT_EQ(TimedOutMask(node, kLastIntakeUs + owner_timeout_us), 0u);
  EXPECT_EQ(TimedOutMask(node, kLastIntakeUs + owner_timeout_us + 1), 0b10u);
  EXPECT_EQ(node.owner_timeouts("intake"), 1u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);

  // A transition while the intake is silent keeps its bit: no transition
  // hides an owner already silent.
  const State next = TrustState(config_id, 11, 3, 30'000);
  now_us += 1000;
  ASSERT_TRUE(rig.gateway.Deliver(next, now_us));
  EXPECT_EQ(TimedOutMask(node, now_us), 0b10u);

  // The intake's next request clears its bit; the episode stays counted.
  now_us += 4000;
  PublishCommand(drive_pub, NeutralCommand(next, drive_ids));
  PublishCommand(intake_pub, NeutralCommand(next, roller_ids));
  node.Tick(now_us);
  EXPECT_EQ(node.Status(now_us).timed_out_mask(), 0u);
  EXPECT_EQ(node.owner_timeouts("intake"), 1u);
  EXPECT_EQ(node.identity_rejected(), 0u);
}

// A new-epoch State lands just after both owners drained for their next
// tick, so the requests they flush in it carry the old epoch and are
// refused, and each owner's next accepted request comes two periods (its
// whole owner timeout) after its last, plus any jitter. Measured from the
// last accepted request, that raised alert_warning_owner_timed_out (and a
// timed_out_mask bit) for one status at any jitter, and the dashboard
// latches an alert for the match. Silence counts from the transition
// instead; an owner that stays silent for its owner timeout after the
// transition still raises, at exactly that boundary.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest, TransitionAtTwoPeriodsOfSilenceRaisesNoTimeout) {
  const auto q_cfg = config::ParseRobotConfigString(
      TwoOwnerToml("quarter_robot", 25000, 25000));
  const uint64_t q_config_id = NodeConfigId(q_cfg);
  constexpr uint64_t kPeriodUs = 25'000;
  ASSERT_EQ(kPeriodUs * 4, q_cfg.hardware.command_timeout_us);
  const uint64_t q_owner_timeout_us =
      OwnerTimeoutUs(kPeriodUs, q_cfg.hardware.command_timeout_us);
  ASSERT_EQ(q_owner_timeout_us, 2 * kPeriodUs);
  const std::vector<uint16_t>& drive_ids =
      q_cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids =
      q_cfg.subsystems.at("intake").motors;
  Bridge rig{q_cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kStartUs = 1'000'000;

  const State first = TrustState(q_config_id, 11, 1, 1000);
  Acknowledge(rig, q_config_id, kStartUs - 500);
  ASSERT_TRUE(rig.gateway.Deliver(first, kStartUs));
  constexpr uint64_t kAcceptedUs = kStartUs + 1000;
  PublishCommand(drive_pub, NeutralCommand(first, drive_ids));
  PublishCommand(intake_pub, NeutralCommand(first, roller_ids));
  node.Tick(kAcceptedUs);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));

  // The new epoch, 1 us before both owners' next flush, which it refuses
  // without merging (superseded all-neutral requests do not count in
  // identity_rejected).
  constexpr uint64_t kTransitionUs = kAcceptedUs + kPeriodUs - 1;
  const State second = TrustState(q_config_id, 11, 2, 1000 + kPeriodUs);
  ASSERT_TRUE(rig.gateway.Deliver(second, kTransitionUs));
  PublishCommand(drive_pub, NeutralCommand(first, drive_ids));
  PublishCommand(intake_pub, NeutralCommand(first, roller_ids));
  node.Tick(kAcceptedUs + kPeriodUs);
  ASSERT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.identity_rejected(), 0u);

  // Two periods and one microsecond since each owner's last accepted
  // request: no timeout.
  EXPECT_EQ(TimedOutMask(node, kAcceptedUs + q_owner_timeout_us + 1), 0u);
  // The intake's next tick, a millisecond late, merges; the drivetrain's
  // node has stopped.
  constexpr uint64_t kIntakeBackUs = kAcceptedUs + (2 * kPeriodUs) + 1000;
  PublishCommand(intake_pub, NeutralCommand(second, roller_ids));
  node.Tick(kIntakeBackUs);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  // Another transition restarts the silence of the intake, heard since the
  // first, but not of the drivetrain: one per accepted request.
  const State third = TrustState(q_config_id, 11, 3, 2000 + kPeriodUs);
  ASSERT_TRUE(rig.gateway.Deliver(third, kIntakeBackUs + 1000));
  EXPECT_EQ(TimedOutMask(node, kTransitionUs + q_owner_timeout_us), 0u);
  EXPECT_EQ(TimedOutMask(node, kTransitionUs + q_owner_timeout_us + 1), 0b01u);
  node.Tick(kTransitionUs + q_owner_timeout_us + 1);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 1u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
  EXPECT_EQ(TimedOutMask(node, kIntakeBackUs + 1000 + q_owner_timeout_us + 1),
            0b11u);
}

// The session's start is no owner timeout: until a State is accepted and the
// gateway has acknowledged the configuration (alert_error_link_lost and
// alert_error_not_configured speak meanwhile), no owner is reported silent,
// and an owner this bridge has never received a request from is never
// reported, however long the link has been ready: the launcher reports a
// node that does not start (REQ-OPS-05). An owner once heard stays heard
// across a gateway reboot: silent through it, it is not reported while the
// new boot has not acknowledged, however long that takes, and is reported
// one owner timeout after the acknowledgement, with no request since, and
// counts an episode.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest,
       NeverHeardOwnerIsNotReportedAHeardOneIsAfterReboot) {
  const std::vector<uint16_t>& drive_ids =
      cfg.subsystems.at("drivetrain").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  constexpr uint64_t kStartUs = 1'000'000;
  // The drivetrain flushing every 5 ms on `state` from now_us up to
  // `to_us`; the intake's node never started.
  uint64_t now_us = kStartUs;
  const auto drive_until = [&](const State& state, uint64_t to_us) {
    for (; now_us + 5000 <= to_us;) {
      now_us += 5000;
      PublishCommand(drive_pub, NeutralCommand(state, drive_ids));
      node.Tick(now_us);
      EXPECT_EQ(TimedOutMask(node, now_us), 0u);
    }
  };

  // No State, then a State of a boot that has not acknowledged.
  node.Tick(kStartUs);
  EXPECT_TRUE(node.Status(kStartUs).alert_error_link_lost());
  EXPECT_EQ(TimedOutMask(node, kStartUs + owner_timeout_us + 1), 0u);
  const State boot11 = TrustState(config_id, 11, 1, 1000);
  ASSERT_TRUE(rig.gateway.Deliver(boot11, kStartUs + 1000));
  now_us = kStartUs + 1000;
  drive_until(boot11, kStartUs + 100'000);
  EXPECT_TRUE(node.Status(now_us).alert_error_not_configured());

  // Acknowledged: the link is ready. Neither the drivetrain, heard every
  // 5 ms, nor the intake, never heard, is reported, for many owner timeouts.
  const uint64_t ready_us = now_us + 500;
  Acknowledge(rig, config_id, ready_us);
  drive_until(boot11, ready_us + (5 * owner_timeout_us));
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);

  // The drivetrain's node stops, then the gateway reboots: nothing is
  // reported until boot 12 acknowledges, though that takes longer than the
  // owner timeout (boot 12 keeps publishing States every 5 ms throughout).
  State boot12 = TrustState(config_id, 12, 1, 500);
  now_us += 1000;
  // Boot 12 answers the probe the bridge sends once it hears an unanswered
  // boot (every kProbePeriodUs while it does).
  ASSERT_TRUE(rig.gateway.Deliver(boot12, now_us));
  EXPECT_EQ(node.clock().boot_id(), 11u);
  now_us += 20'000;
  node.Tick(now_us);
  boot12.sample_time_us += 20'000;
  ASSERT_TRUE(rig.gateway.Deliver(Answering(node, boot12), now_us));
  ASSERT_EQ(node.clock().boot_id(), 12u);
  EXPECT_TRUE(node.Status(now_us).alert_error_not_configured());
  EXPECT_EQ(TimedOutMask(node, now_us), 0u);
  const uint64_t reready_us = now_us + (2 * owner_timeout_us);
  for (now_us += 5000; now_us < reready_us; now_us += 5000) {
    boot12.sample_time_us += 5000;
    ASSERT_TRUE(rig.gateway.Deliver(boot12, now_us));
    EXPECT_EQ(TimedOutMask(node, now_us), 0u) << "at " << now_us;
  }
  node.Tick(reready_us - 1);
  EXPECT_EQ(TimedOutMask(node, reready_us - 1), 0u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
  Acknowledge(rig, config_id, reready_us);
  boot12.sample_time_us += 5000;
  ASSERT_TRUE(rig.gateway.Deliver(boot12, reready_us));
  // Once ready again on a live link, the drivetrain (bit 0), heard before the
  // reboot, is reported one owner timeout later; the intake still is not.
  EXPECT_EQ(TimedOutMask(node, reready_us + owner_timeout_us), 0u);
  EXPECT_EQ(TimedOutMask(node, reready_us + owner_timeout_us + 1), 0b01u);
  node.Tick(reready_us + owner_timeout_us + 1);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 1u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
  for (uint64_t t = reready_us + owner_timeout_us + 5000;
       t <= reready_us + (10 * owner_timeout_us); t += 5000) {
    boot12.sample_time_us += 5000;
    ASSERT_TRUE(rig.gateway.Deliver(boot12, t));
  }
  EXPECT_EQ(TimedOutMask(node, reready_us + (10 * owner_timeout_us)), 0b01u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 1u);
}

// A Python node's first request reached the bridge about 157 ms into every
// simulated session, three owner timeouts after the link became ready, and
// set its timed_out_mask bit and alert_warning_owner_timed_out at every
// start-up (11 of 11 sessions, macOS): the dashboard latches that alert for
// the match. An owner is not reported before the bridge has received a
// request from it, however long after the link became ready that is.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest,
       AnOwnerSilentUntilItsFirstRequestRaisesNoTimeout) {
  const std::vector<uint16_t>& drive_ids =
      cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids = cfg.subsystems.at("intake").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kReadyUs = 1'000'000;
  constexpr uint64_t kFirstIntakeUs = kReadyUs + 155'000;
  ASSERT_GT(kFirstIntakeUs - kReadyUs, 3 * owner_timeout_us);

  Acknowledge(rig, config_id, kReadyUs - 500);
  State state = TrustState(config_id, 11, 1, 1000);
  ASSERT_TRUE(rig.gateway.Deliver(state, kReadyUs));
  // A State every 5 ms; the drivetrain flushes on each from the start, the
  // intake sends nothing before its first request at kFirstIntakeUs, then
  // flushes on each.
  for (uint64_t now_us = kReadyUs + 5000;
       now_us <= kFirstIntakeUs + (3 * owner_timeout_us); now_us += 5000) {
    PublishCommand(drive_pub, NeutralCommand(state, drive_ids));
    if (now_us >= kFirstIntakeUs) {
      PublishCommand(intake_pub, NeutralCommand(state, roller_ids));
    }
    state.sample_time_us += 5000;
    ASSERT_TRUE(rig.gateway.Deliver(state, now_us));
    EXPECT_EQ(TimedOutMask(node, now_us), 0u) << "at " << now_us;
  }
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
}

// A node's first request may be refused and its next accepted: built on a
// State it drained before the link moved on (here, one older than the
// command timeout), then on the current one a period later. That is no
// owner timeout, however long after the link became ready the first came:
// the silence counts from the first received request, not from link-ready.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest,
       ARefusedFirstRequestThenAnAcceptedOneIsNoTimeout) {
  const auto su_cfg = config::ParseRobotConfigString(
      TwoOwnerToml("start_up_robot", 5000, 20000));
  const uint64_t su_config_id = NodeConfigId(su_cfg);
  const uint64_t su_timeout_us = su_cfg.hardware.command_timeout_us;
  ASSERT_EQ(OwnerTimeoutUs(5000, su_timeout_us), 50'000u);
  ASSERT_EQ(OwnerTimeoutUs(20'000, su_timeout_us), 50'000u);
  const std::vector<uint16_t>& drive_ids =
      su_cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids =
      su_cfg.subsystems.at("intake").motors;
  Bridge rig{su_cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kReadyUs = 1'000'000;
  // Each node's refused first request, three owner timeouts after the link
  // became ready, then its next tick's.
  constexpr uint64_t kDriveFirstUs = kReadyUs + 150'000;
  constexpr uint64_t kIntakeFirstUs = kReadyUs + 152'000;

  Acknowledge(rig, su_config_id, kReadyUs - 500);
  State state = TrustState(su_config_id, 11, 1, 1000);
  const State first = state;
  ASSERT_TRUE(rig.gateway.Deliver(state, kReadyUs));
  // A State every 5 ms, a Tick every millisecond.
  for (uint64_t now_us = kReadyUs + 1000; now_us <= kReadyUs + 400'000;
       now_us += 1000) {
    if (now_us == kDriveFirstUs) {
      PublishCommand(drive_pub, NeutralCommand(first, drive_ids));
    } else if (now_us > kDriveFirstUs && (now_us - kDriveFirstUs) % 5000 == 0) {
      PublishCommand(drive_pub, NeutralCommand(state, drive_ids));
    }
    if (now_us == kIntakeFirstUs) {
      PublishCommand(intake_pub, NeutralCommand(first, roller_ids));
    } else if (now_us > kIntakeFirstUs &&
               (now_us - kIntakeFirstUs) % 20'000 == 0) {
      PublishCommand(intake_pub, NeutralCommand(state, roller_ids));
    }
    if ((now_us - kReadyUs) % 5000 == 0) {
      state.sample_time_us += 5000;
      ASSERT_TRUE(rig.gateway.Deliver(state, now_us));
    } else {
      node.Tick(now_us);
    }
    EXPECT_EQ(TimedOutMask(node, now_us), 0u) << "at " << now_us;
  }
  ASSERT_EQ(node.identity_rejected(), 2u);
  ASSERT_EQ(node.ownership_rejected(), 0u);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
}

// A node alive and sending, every request of which the bridge refuses, is
// not commanding its subsystem: its timed_out_mask bit and
// alert_warning_owner_timed_out are set one owner timeout after its first
// received request (not after the link became ready), and stay set, one
// episode, while every request is refused, whether for ownership (it
// addresses another subsystem's device) or identity (its view of /hw/state
// lags: an earlier epoch). Counted from an accepted request only, such a
// node raised neither while the launcher showed it up.
// REQ-OPS-20
TEST_F(HardwareNodeTrustTest, AnOwnerWhoseEveryRequestIsRefusedIsReported) {
  const std::vector<uint16_t>& drive_ids =
      cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller_ids = cfg.subsystems.at("intake").motors;
  constexpr uint64_t kReadyUs = 1'000'000;
  // Two owner timeouts after the link became ready.
  const uint64_t first_us = kReadyUs + (2 * owner_timeout_us);
  for (const bool identity : {false, true}) {
    SCOPED_TRACE(identity ? "refused for identity" : "refused for ownership");
    Bridge rig{cfg};
    HardwareNode& node = rig.node;
    ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
    ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
    Acknowledge(rig, config_id, kReadyUs - 500);
    State state = TrustState(config_id, 11, 1, 1000);
    ASSERT_TRUE(rig.gateway.Deliver(state, kReadyUs));
    // A State every 5 ms; the drivetrain flushes on each, the intake on each
    // from first_us, every one of its requests refused.
    uint64_t refused = 0;
    for (uint64_t now_us = kReadyUs + 5000;
         now_us <= first_us + (4 * owner_timeout_us); now_us += 5000) {
      PublishCommand(drive_pub, NeutralCommand(state, drive_ids));
      if (now_us >= first_us) {
        Command request =
            NeutralCommand(state, identity ? roller_ids : drive_ids);
        if (identity) request.epoch = state.epoch - 1;
        PublishCommand(intake_pub, request);
        ++refused;
      }
      state.sample_time_us += 5000;
      ASSERT_TRUE(rig.gateway.Deliver(state, now_us));
      EXPECT_EQ(TimedOutMask(node, now_us),
                now_us > first_us + owner_timeout_us ? 0b10u : 0u)
          << "at " << now_us;
    }
    EXPECT_EQ(node.identity_rejected(), identity ? refused : 0u);
    EXPECT_EQ(node.ownership_rejected(), identity ? 0u : refused);
    EXPECT_EQ(TimedOutMask(node, first_us + owner_timeout_us), 0u);
    EXPECT_EQ(TimedOutMask(node, first_us + owner_timeout_us + 1), 0b10u);
    EXPECT_EQ(node.owner_timeouts("intake"), 1u);
    EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
  }
}

// Configure-time sorted subsystem vectors and dense actuator id tables preserve
// exact alphabetical timed_out_mask bit ordering, --describe source order,
// sparse CAN/DIO/PWM slot indexing, and out-of-range id rejection (REQ-RT-06,
// REQ-RT-20).
TEST_F(HardwareNodeTrustTest, DenseLookupAndSubsystemOrderingParity) {
  constexpr std::string_view kSparseToml = R"(
[robot]
name = "dense_robot"
period_us = 5000

[subsystems.zebra]
period_us = 5000
[subsystems.zebra.motors.tail]
type = "TalonFX"
bus = "rio"
can_id = 42
[subsystems.zebra.pwm_outputs.chute]
channel = 5

[subsystems.alpha]
period_us = 5000
[subsystems.alpha.motors.front]
type = "TalonFX"
bus = "rio"
can_id = 7
[subsystems.alpha.digital_outputs.lamp]
dio = 9

[subsystems.observer_only]
period_us = 5000
[subsystems.observer_only.digital_inputs.beam]
dio = 2

[subsystems.middle]
period_us = 5000
[subsystems.middle.motors.center]
type = "TalonFX"
bus = "rio"
can_id = 19
)";
  const auto dense_cfg = config::ParseRobotConfigString(kSparseToml);
  const uint64_t dense_config_id = NodeConfigId(dense_cfg);
  const uint16_t alpha_motor = dense_cfg.subsystems.at("alpha").motors[0];
  const uint16_t alpha_dio =
      dense_cfg.subsystems.at("alpha").digital_outputs[0];
  const uint16_t middle_motor = dense_cfg.subsystems.at("middle").motors[0];
  const uint16_t zebra_motor = dense_cfg.subsystems.at("zebra").motors[0];
  const uint16_t zebra_pwm = dense_cfg.subsystems.at("zebra").pwm_outputs[0];

  Bridge rig{dense_cfg};
  HardwareNode& node = rig.node;
  const introspect::Description description = node.Describe();
  std::vector<std::string> request_topics;
  for (const auto& source : description.sources) {
    if (source.kind == event::SourceKind::FETCHER) {
      request_topics.push_back(source.name);
    }
  }
  EXPECT_EQ(request_topics, (std::vector<std::string>{RequestTopic("alpha"),
                                                      RequestTopic("middle"),
                                                      RequestTopic("zebra")}));

  constexpr uint64_t kStartUs = 1'000'000;
  Acknowledge(rig, dense_config_id, kStartUs - 500);
  ASSERT_TRUE(
      rig.gateway.Deliver(TrustState(dense_config_id, 11, 1, 1'000), kStartUs));
  EXPECT_EQ(node.Status(kStartUs).subsystem_count(), 3u);
  EXPECT_FALSE(node.is_subsystem_timed_out("observer_only"));
  EXPECT_EQ(node.owner_timeouts("observer_only"), 0u);

  ipc::Publisher<Packet> alpha_pub{RequestTopic("alpha")};
  ipc::Publisher<Packet> middle_pub{RequestTopic("middle")};
  ipc::Publisher<Packet> zebra_pub{RequestTopic("zebra")};

  Command alpha_cmd = MotorCmd(dense_config_id, 11, 1, 1'000,
                               {alpha_motor, Mode::kVoltage, 0, 3.0, 0.0});
  alpha_cmd.digital_output_count = 1;
  alpha_cmd.digital_outputs[0] = {alpha_dio, true};
  const Command middle_cmd =
      MotorCmd(dense_config_id, 11, 1, 1'000,
               {middle_motor, Mode::kVelocity, 0, 20.0, 0.0});
  Command zebra_cmd = MotorCmd(dense_config_id, 11, 1, 1'000,
                               {zebra_motor, Mode::kDutyCycle, 0, 0.5, 0.0});
  zebra_cmd.pwm_output_count = 1;
  zebra_cmd.pwm_outputs[0] = {zebra_pwm, PwmMode::kPulse, 0.25};

  PublishCommand(alpha_pub, alpha_cmd);
  PublishCommand(middle_pub, middle_cmd);
  PublishCommand(zebra_pub, zebra_cmd);
  node.Tick(kStartUs + 1'000);

  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), alpha_motor).demand, 3.0);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), middle_motor).demand, 20.0);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), zebra_motor).demand, 0.5);
  ASSERT_EQ(node.current_command().digital_output_count, 1u);
  EXPECT_TRUE(node.current_command().digital_outputs[0].value);
  ASSERT_EQ(node.current_command().pwm_output_count, 1u);
  EXPECT_DOUBLE_EQ(node.current_command().pwm_outputs[0].output, 0.25);

  // Out-of-range id above max configured CAN id is rejected by ownership gate
  // without touching dense tables out of bounds.
  const Command out_of_range = MotorCmd(
      dense_config_id, 11, 1, 1'000,
      {static_cast<uint16_t>(zebra_motor + 100), Mode::kVoltage, 0, 9.0, 0.0});
  PublishCommand(alpha_pub, out_of_range);
  node.Tick(kStartUs + 2'000);
  EXPECT_EQ(node.ownership_rejected(), 1u);

  // Keep only `middle` (bit 1) alive past owner timeout; `alpha` (bit 0) and
  // `zebra` (bit 2) expire and set mask 0b101 while middle stays driven.
  const uint64_t dense_owner_timeout_us =
      OwnerTimeoutUs(5'000, dense_cfg.hardware.command_timeout_us);
  for (uint64_t t = kStartUs + 6'000;
       t <= kStartUs + 1'000 + dense_owner_timeout_us; t += 5'000) {
    PublishCommand(middle_pub, middle_cmd);
    node.Tick(t);
  }
  const uint64_t expire_us = kStartUs + 1'000 + dense_owner_timeout_us + 1;
  PublishCommand(middle_pub, middle_cmd);
  node.Tick(expire_us);

  EXPECT_TRUE(node.is_subsystem_timed_out("alpha"));
  EXPECT_FALSE(node.is_subsystem_timed_out("middle"));
  EXPECT_TRUE(node.is_subsystem_timed_out("zebra"));
  EXPECT_EQ(TimedOutMask(node, expire_us), 0b101u);
  EXPECT_EQ(node.owner_timeouts("alpha"), 1u);
  EXPECT_EQ(node.owner_timeouts("middle"), 0u);
  EXPECT_EQ(node.owner_timeouts("zebra"), 1u);
  EXPECT_EQ(MotorOf(node.current_command(), alpha_motor).mode, Mode::kNeutral);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), middle_motor).demand, 20.0);
  EXPECT_EQ(MotorOf(node.current_command(), zebra_motor).mode, Mode::kNeutral);
  EXPECT_FALSE(node.current_command().digital_outputs[0].value);
  EXPECT_EQ(node.current_command().pwm_outputs[0].mode, PwmMode::kOff);
}

// Multi-owner UDP TX coalescing (REQ-RT-06, REQ-RT-20): while the gateway is
// ready and multiple owners are active, staggered requests observing a fresh
// State coalesce into one UDP command as soon as all active owners report or
// kCommandCoalesceWindowUs (1.5 ms) elapses. Single active owner, owner
// expiry, and post-transition first sends still transmit immediately (0 us).
TEST_F(HardwareNodeTrustTest,
       MultiOwnerCoalescingBatchesStaggeredUpdatesAndFlushesAtDeadline) {
  constexpr std::string_view kThreeOwnerToml = R"(
[robot]
name = "coalesce_robot"
period_us = 5000

[subsystems.alpha]
period_us = 5000
[subsystems.alpha.motors.m1]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.beta]
period_us = 5000
[subsystems.beta.motors.m2]
type = "TalonFX"
bus = "rio"
can_id = 2

[subsystems.gamma]
period_us = 5000
[subsystems.gamma.motors.m3]
type = "TalonFX"
bus = "rio"
can_id = 3
)";
  const auto multi_cfg = config::ParseRobotConfigString(kThreeOwnerToml);
  const uint64_t multi_config_id = NodeConfigId(multi_cfg);
  const uint16_t m1 = multi_cfg.subsystems.at("alpha").motors[0];
  const uint16_t m2 = multi_cfg.subsystems.at("beta").motors[0];
  const uint16_t m3 = multi_cfg.subsystems.at("gamma").motors[0];
  const uint64_t multi_owner_timeout_us =
      OwnerTimeoutUs(5'000, multi_cfg.hardware.command_timeout_us);
  constexpr uint64_t kCoalesceUs = HardwareNode::kCommandCoalesceWindowUs;
  ASSERT_EQ(kCoalesceUs, 1'500u);

  Bridge rig{multi_cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> alpha_pub{RequestTopic("alpha")};
  ipc::Publisher<Packet> beta_pub{RequestTopic("beta")};
  ipc::Publisher<Packet> gamma_pub{RequestTopic("gamma")};

  constexpr uint64_t kStartUs = 1'000'000;
  Acknowledge(rig, multi_config_id, kStartUs - 500);
  ASSERT_TRUE(
      gateway.Deliver(TrustState(multi_config_id, 11, 1, 1'000), kStartUs));

  // Initial active baseline for all 3 owners: sends immediately.
  PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 1, 1'000,
                                     {m1, Mode::kVoltage, 0, 1.0, 0.0}));
  PublishCommand(beta_pub, MotorCmd(multi_config_id, 11, 1, 1'000,
                                    {m2, Mode::kVoltage, 0, 2.0, 0.0}));
  PublishCommand(gamma_pub, MotorCmd(multi_config_id, 11, 1, 1'000,
                                     {m3, Mode::kVoltage, 0, 3.0, 0.0}));
  node.Tick(kStartUs + 1'000);
  ASSERT_EQ(Commands(gateway.TakeSent()).size(), 1u);

  // 1. All 3 owners report staggered within 1.5 ms -> exactly 1 UDP packet
  // sent immediately when the last active owner reports.
  constexpr uint64_t kCycle2StateUs = kStartUs + 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(multi_config_id, 11, 1, 6'000),
                              kCycle2StateUs));
  gateway.TakeSent();

  constexpr uint64_t kFirstPendingUs = kCycle2StateUs + 200;
  PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 1, 6'000,
                                     {m1, Mode::kVoltage, 0, 11.0, 0.0}));
  node.Tick(kFirstPendingUs);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());
  EXPECT_EQ(node.NextDutyUs(kFirstPendingUs), kFirstPendingUs + kCoalesceUs);

  PublishCommand(beta_pub, MotorCmd(multi_config_id, 11, 1, 6'000,
                                    {m2, Mode::kVoltage, 0, 22.0, 0.0}));
  node.Tick(kCycle2StateUs + 700);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());
  // Coalescing deadline stays anchored to kFirstPendingUs (never slides).
  EXPECT_EQ(node.NextDutyUs(kCycle2StateUs + 700),
            kFirstPendingUs + kCoalesceUs);

  PublishCommand(gamma_pub, MotorCmd(multi_config_id, 11, 1, 6'000,
                                     {m3, Mode::kVoltage, 0, 33.0, 0.0}));
  node.Tick(kCycle2StateUs + 1'100);
  const auto coalesced = Commands(gateway.TakeSent());
  ASSERT_EQ(coalesced.size(), 1u);
  EXPECT_EQ(coalesced[0].observed_time_us, 6'000u);
  EXPECT_DOUBLE_EQ(MotorOf(coalesced[0], m1).demand, 11.0);
  EXPECT_DOUBLE_EQ(MotorOf(coalesced[0], m2).demand, 22.0);
  EXPECT_DOUBLE_EQ(MotorOf(coalesced[0], m3).demand, 33.0);

  // 2. Partial owner reporting flushes cleanly at the 1.5 ms deadline.
  constexpr uint64_t kCycle3StateUs = kStartUs + 10'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(multi_config_id, 11, 1, 11'000),
                              kCycle3StateUs));
  gateway.TakeSent();

  constexpr uint64_t kPartialStartUs = kCycle3StateUs + 300;
  PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 1, 11'000,
                                     {m1, Mode::kVoltage, 0, 12.0, 0.0}));
  node.Tick(kPartialStartUs);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());
  EXPECT_EQ(node.NextDutyUs(kPartialStartUs), kPartialStartUs + kCoalesceUs);

  node.Tick(kPartialStartUs + kCoalesceUs - 1);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());

  node.Tick(kPartialStartUs + kCoalesceUs);
  const auto flushed = Commands(gateway.TakeSent());
  ASSERT_EQ(flushed.size(), 1u);
  EXPECT_DOUBLE_EQ(MotorOf(flushed[0], m1).demand, 12.0);
  EXPECT_EQ(flushed[0].observed_time_us, 6'000u);

  // 3. Owner expiry neutralizes and transmits immediately (0 us wait).
  // Keep alpha and beta alive while gamma goes quiet past owner timeout.
  const uint64_t gamma_last_us = kCycle2StateUs + 1'100;
  const uint64_t gamma_expire_us = gamma_last_us + multi_owner_timeout_us + 1;
  uint64_t sample_us = 11'000;
  for (uint64_t t = kCycle3StateUs + 5'000; t < gamma_expire_us; t += 5'000) {
    sample_us += 5'000;
    ASSERT_TRUE(
        gateway.Deliver(TrustState(multi_config_id, 11, 1, sample_us), t));
    PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 1, sample_us,
                                       {m1, Mode::kVoltage, 0, 12.0, 0.0}));
    PublishCommand(beta_pub, MotorCmd(multi_config_id, 11, 1, sample_us,
                                      {m2, Mode::kVoltage, 0, 22.0, 0.0}));
    node.Tick(t + 100);
  }
  gateway.TakeSent();
  node.Tick(gamma_expire_us);
  const auto expired_cmds = Commands(gateway.TakeSent());
  ASSERT_EQ(expired_cmds.size(), 1u);
  EXPECT_EQ(MotorOf(expired_cmds[0], m3).mode, Mode::kNeutral);

  // 4. Transition (epoch bump) clears coalescing and sends the first
  // post-transition request immediately (0 us wait).
  const uint64_t epoch2_us = gamma_expire_us + 5'000;
  sample_us += 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(multi_config_id, 11, 2, sample_us),
                              epoch2_us));
  gateway.TakeSent();
  PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 2, sample_us,
                                     {m1, Mode::kVoltage, 0, 5.0, 0.0}));
  node.Tick(epoch2_us + 100);
  const auto post_transition = Commands(gateway.TakeSent());
  ASSERT_EQ(post_transition.size(), 1u);
  EXPECT_EQ(post_transition[0].epoch, 2u);
  EXPECT_DOUBLE_EQ(MotorOf(post_transition[0], m1).demand, 5.0);

  // 5. Single active owner (`alpha` only) sends immediately on every new State
  // with 0 us coalescing delay.
  sample_us += 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(multi_config_id, 11, 2, sample_us),
                              epoch2_us + 5'000));
  gateway.TakeSent();
  PublishCommand(alpha_pub, MotorCmd(multi_config_id, 11, 2, sample_us,
                                     {m1, Mode::kVoltage, 0, 6.0, 0.0}));
  node.Tick(epoch2_us + 5'100);
  const auto single_owner = Commands(gateway.TakeSent());
  ASSERT_EQ(single_owner.size(), 1u);
  EXPECT_EQ(single_owner[0].observed_time_us, sample_us);
  EXPECT_DOUBLE_EQ(MotorOf(single_owner[0], m1).demand, 6.0);
}

}  // namespace
}  // namespace talos::hardware
