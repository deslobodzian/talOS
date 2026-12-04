// The bridge's request trust at component tier (docs/TESTING.md §2): which
// requests merge (identity, age, ownership, transitions), what a request
// leaves out and what an owner timeout neutralizes, and which gateway frames
// reach the merge. Each HardwareNode is driven through an in-process gateway
// (in_process_gateway.h) on the synthetic clock Tick() takes: no socket, no
// wall clock. hardware_node_test.cc covers the UDP path into the same
// handler.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"

namespace talos::hardware {
int RunHardwareNodeMain(int argc, char** argv);

namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)

// A bridge as --sim launches it (so its config id forces commissioning,
// NodeConfigId), with the gateway end of its link in process.
struct Bridge {
  explicit Bridge(const config::RobotConfig& cfg)
      : node{cfg, "127.0.0.1", 5802, 5803, /*simulation=*/true},
        gateway{node} {}
  HardwareNode node;
  InProcessGateway gateway;
};

// The commands among `frames`, in the order sent.
std::vector<Command> Commands(
    const std::vector<InProcessGateway::Frame>& frames) {
  std::vector<Command> commands;
  for (const auto& frame : frames) {
    if (frame.type != protocol::FrameType::kHardwareCommand) continue;
    Command command{};
    EXPECT_TRUE(Decode(std::span<const uint8_t>{frame.payload}, command));
    commands.push_back(command);
  }
  return commands;
}

// The send times of clock probes among `frames`, in the order sent, checking
// that each carries an empty payload (DATA_FLOW.md "Link rates and endpoints").
std::vector<uint64_t> ClockProbes(
    const std::vector<InProcessGateway::Frame>& frames) {
  std::vector<uint64_t> sent_us;
  for (const auto& frame : frames) {
    if (frame.type != protocol::FrameType::kClockProbe) continue;
    EXPECT_TRUE(frame.payload.empty());
    sent_us.push_back(frame.sent_us);
  }
  return sent_us;
}

// How many configuration frames are among `frames`: one per push of the
// test configs, which fit one chunk.
unsigned ConfigPushes(const std::vector<InProcessGateway::Frame>& frames) {
  unsigned count = 0;
  for (const auto& frame : frames) {
    count += frame.type == protocol::FrameType::kHardwareConfig ? 1 : 0;
  }
  return count;
}

// /hw/status's timed_out_mask as of `now_us`, checking that
// alert_warning_owner_timed_out, which reads the same rule, agrees.
uint32_t TimedOutMask(const HardwareNode& node, uint64_t now_us) {
  const bridge::BridgeStatus status = node.Status(now_us);
  EXPECT_EQ(status.alert_warning_owner_timed_out(),
            status.timed_out_mask() != 0)
      << "at " << now_us;
  return status.timed_out_mask();
}

// The gateway acknowledging configuration `config_id` at `now_us`, and the
// Tick that takes it in.
void Acknowledge(Bridge& rig, uint64_t config_id, uint64_t now_us) {
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  ack.status = ConfigAckStatus::kOk;
  std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
  ASSERT_EQ(EncodeConfigAck(ack, bytes), sizeof(ConfigAckPayload));
  rig.gateway.Receive(protocol::FrameType::kHardwareConfigAck, now_us, bytes);
  rig.node.Tick(now_us);
}

// REQ-SAFE-15
TEST(HardwareNodeTrustTest, LastSubsystemTimeoutSendsOneFreshNeutralFrame) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  const auto config_id = NodeConfigId(cfg);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  Command request{};
  request.config_id = config_id;
  request.boot_id = 11;
  request.epoch = 1;
  request.observed_time_us = 1000;
  request.count = 1;
  request.motors[0] = {cfg.subsystems.at("intake").motors[0], Mode::kVoltage, 0,
                       4.0, 1.0};
  request.digital_output_count = 1;
  request.digital_outputs[0] = {cfg.hardware.digital_outputs[0].id, true};
  request.pwm_output_count = 1;
  request.pwm_outputs[0] = {cfg.hardware.pwm_outputs[0].id, PwmMode::kPulse,
                            0.7};
  PublishCommand(pub, request);
  node.Tick(1001000);
  ASSERT_EQ(node.commands_sent(), 1u);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 12000), 1011000));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));

  // The last active subsystem expires after its 50 ms owner timeout. Its
  // neutral command must reference the new state, not the old request's
  // observation.
  node.Tick(1051001);
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.commands_sent(), 2u);

  const auto commands = Commands(gateway.TakeSent());
  ASSERT_EQ(commands.size(), 2u);
  EXPECT_EQ(commands[0].motors[1].mode, Mode::kVoltage);
  const auto& neutral = commands[1];
  EXPECT_EQ(neutral.config_id, config_id);
  EXPECT_EQ(neutral.boot_id, 11u);
  EXPECT_EQ(neutral.epoch, 1u);
  EXPECT_EQ(neutral.observed_time_us, 12000u);
  for (std::size_t i = 0; i < neutral.count; ++i) {
    EXPECT_EQ(neutral.motors[i].mode, Mode::kNeutral);
    EXPECT_DOUBLE_EQ(neutral.motors[i].demand, 0);
    EXPECT_DOUBLE_EQ(neutral.motors[i].feedforward_v, 0);
  }
  ASSERT_EQ(neutral.digital_output_count, 1u);
  EXPECT_FALSE(neutral.digital_outputs[0].value);
  ASSERT_EQ(neutral.pwm_output_count, 1u);
  // No pulse, not a pulse of 0 (a servo's centre).
  EXPECT_EQ(neutral.pwm_outputs[0],
            (PwmRequest{.id = cfg.hardware.pwm_outputs[0].id}));

  for (uint64_t now_us = 1052000; now_us <= 1152000; now_us += 1000) {
    node.Tick(now_us);
  }
  EXPECT_EQ(node.commands_sent(), 2u);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());
}

// REQ-SAFE-03, REQ-SAFE-19: omitted DIO, PWM and motors go neutral. A PWM
// output its owner pulses at 0 (the 1.5 ms centre) merges as that pulse; once
// omitted it sends no pulse, not that pulse.
TEST(HardwareNodeTrustTest, LatestRequestNeutralizesOmittedOutputs) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  node.Tick(1000000);
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  Command request{};
  request.config_id = NodeConfigId(cfg);
  request.count = 1;
  request.motors[0] = {cfg.subsystems.at("intake").motors[0], Mode::kVoltage, 0,
                       4.0, 0.0};
  request.digital_output_count = 1;
  request.digital_outputs[0] = {cfg.hardware.digital_outputs[0].id, true};
  request.pwm_output_count = 1;
  const PwmRequest centred{cfg.hardware.pwm_outputs[0].id, PwmMode::kPulse,
                           0.0};
  request.pwm_outputs[0] = centred;
  PublishCommand(pub, request);
  node.Tick(1001000);
  EXPECT_TRUE(node.current_command().digital_outputs[0].value);
  EXPECT_EQ(node.current_command().pwm_outputs[0], centred);
  // Driven before it is omitted, so the neutral below is the omission's.
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kVoltage);
  request.count = 0;
  request.digital_output_count = 0;
  request.pwm_output_count = 0;
  PublishCommand(pub, request);
  node.Tick(1002000);
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_FALSE(node.current_command().digital_outputs[0].value);
  EXPECT_EQ(node.current_command().pwm_outputs[0],
            (PwmRequest{.id = centred.id}));
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kNeutral);
}

// REQ-SAFE-19: a request for another subsystem's device is rejected whole
TEST(HardwareNodeTrustTest, RejectsRequestsForDevicesOwnedByAnotherSubsystem) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  ASSERT_EQ(cfg.hardware.motors.size(), 2u);
  ASSERT_EQ(cfg.hardware.digital_outputs.size(), 1u);
  ASSERT_EQ(cfg.hardware.pwm_outputs.size(), 1u);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint16_t beacon = cfg.hardware.digital_outputs[0].id;
  const uint16_t strip = cfg.hardware.pwm_outputs[0].id;
  ASSERT_TRUE(cfg.subsystems.at("drivetrain").motors.size() == 1u &&
              cfg.subsystems.at("drivetrain").motors[0] == drive);
  ASSERT_TRUE(cfg.subsystems.at("intake").motors.size() == 1u &&
              cfg.subsystems.at("intake").motors[0] == roller);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  const uint64_t config_id = NodeConfigId(cfg);
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));

  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};

  // An intake request that accidentally addresses the drivetrain motor: the
  // whole request is rejected, so neither the stray drive demand nor the
  // intake's own roller demand merges.
  Command cross{};
  cross.config_id = config_id;
  cross.boot_id = 11;
  cross.epoch = 1;
  cross.observed_time_us = 1000;
  cross.count = 2;
  cross.motors[0] = {roller, Mode::kVelocity, 0, 30.0, 0.0};
  cross.motors[1] = {drive, Mode::kVelocity, 0, 99.0, 0.0};
  PublishCommand(intake_pub, cross);
  node.Tick(1001000);

  EXPECT_EQ(node.ownership_rejected(), 1u);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  const Command& cmd1 = node.current_command();
  EXPECT_EQ(cmd1.motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(cmd1.motors[1].mode, Mode::kNeutral);

  // Same for the other actuator kinds: drivetrain must not drive the intake's
  // digital output or PWM channel.
  Command cross_do{};
  cross_do.config_id = config_id;
  cross_do.boot_id = 11;
  cross_do.epoch = 1;
  cross_do.observed_time_us = 1000;
  cross_do.count = 1;
  cross_do.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  cross_do.digital_output_count = 1;
  cross_do.digital_outputs[0] = {beacon, true};
  PublishCommand(drive_pub, cross_do);
  node.Tick(1002000);

  EXPECT_EQ(node.ownership_rejected(), 2u);
  EXPECT_EQ(cmd1.motors[0].mode, Mode::kNeutral);
  EXPECT_FALSE(node.current_command().digital_outputs[0].value);

  Command cross_pwm{};
  cross_pwm.config_id = config_id;
  cross_pwm.boot_id = 11;
  cross_pwm.epoch = 1;
  cross_pwm.observed_time_us = 1000;
  cross_pwm.count = 1;
  cross_pwm.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  cross_pwm.pwm_output_count = 1;
  cross_pwm.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.9};
  PublishCommand(drive_pub, cross_pwm);
  node.Tick(1003000);

  EXPECT_EQ(node.ownership_rejected(), 3u);
  EXPECT_EQ(node.current_command().pwm_outputs[0], (PwmRequest{.id = strip}));

  // Positive control: requests that stay inside their own ownership still
  // merge.
  Command intake_ok{};
  intake_ok.config_id = config_id;
  intake_ok.boot_id = 11;
  intake_ok.epoch = 1;
  intake_ok.observed_time_us = 1000;
  intake_ok.count = 1;
  intake_ok.motors[0] = {roller, Mode::kVelocity, 0, 30.0, 0.0};
  intake_ok.digital_output_count = 1;
  intake_ok.digital_outputs[0] = {beacon, true};
  intake_ok.pwm_output_count = 1;
  intake_ok.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.5};
  PublishCommand(intake_pub, intake_ok);
  Command drive_ok{};
  drive_ok.config_id = config_id;
  drive_ok.boot_id = 11;
  drive_ok.epoch = 1;
  drive_ok.observed_time_us = 1000;
  drive_ok.count = 1;
  drive_ok.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  PublishCommand(drive_pub, drive_ok);
  node.Tick(1004000);

  EXPECT_EQ(node.ownership_rejected(), 3u);
  // /hw/status reports the three refused requests, and not the two merged.
  EXPECT_EQ(node.Status(1004000).ownership_rejected_count(), 3u);
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  const Command& cmd2 = node.current_command();
  EXPECT_DOUBLE_EQ(cmd2.motors[0].demand, 15.0);
  EXPECT_DOUBLE_EQ(cmd2.motors[1].demand, 30.0);
  EXPECT_TRUE(cmd2.digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(cmd2.pwm_outputs[0].output, 0.5);
}

// REQ-SAFE-16
TEST(HardwareNodeTrustTest, FreshSubsystemCannotRefreshStaleSubsystem) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint64_t config_id = NodeConfigId(cfg);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 5000), 1000000));

  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};

  Command d{};
  d.config_id = config_id;
  d.boot_id = 11;
  d.epoch = 1;
  d.observed_time_us = 5000;
  d.count = 1;
  d.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  Command r{};
  r.config_id = config_id;
  r.boot_id = 11;
  r.epoch = 1;
  r.observed_time_us = 5000;
  r.count = 1;
  r.motors[0] = {roller, Mode::kVelocity, 0, 30.0, 0.0};
  PublishCommand(drive_pub, d);
  PublishCommand(intake_pub, r);
  node.Tick(1001000);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().observed_time_us, 5000u);

  // A newer sample arrives. Only drivetrain publishes from it; intake stays
  // quiet but within its bridge liveness timeout, so its cached demand still
  // drives the merge. The merged observation must stay at intake's 5000:
  // drivetrain's freshness must not refresh intake's stale demand.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 6000), 1002000));
  Command d_new = d;
  d_new.observed_time_us = 6000;
  d_new.motors[0].demand = 16.0;
  PublishCommand(drive_pub, d_new);
  node.Tick(1002500);

  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 16.0);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 30.0);
  EXPECT_EQ(node.current_command().observed_time_us, 5000u);

  // Intake catches up from the newer sample; now both agree and the merge
  // advances.
  Command r_new = r;
  r_new.observed_time_us = 6000;
  r_new.motors[0].demand = 31.0;
  PublishCommand(intake_pub, r_new);
  node.Tick(1003000);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 31.0);
  EXPECT_EQ(node.current_command().observed_time_us, 6000u);

  // Monotonicity is per subsystem: drivetrain replaying its own older demand
  // is rejected without disturbing intake's merged demand.
  Command d_replay = d;
  d_replay.motors[0].demand = 99.0;
  PublishCommand(drive_pub, d_replay);
  node.Tick(1003500);
  EXPECT_EQ(node.identity_rejected(), 1u);
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 16.0);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 31.0);
  EXPECT_EQ(node.current_command().observed_time_us, 6000u);
}

TEST(HardwareNodeTrustTest, RejectsWrongIdentityWordsEvenWithinBound) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint64_t config_id = NodeConfigId(cfg);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 5000), 1000000));

  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};

  // Age zero (observed == last_sample): freshness passes, so each rejection
  // below proves the config/boot/epoch words are still exact-match, and a
  // future observation is still rejected.
  Command base{};
  base.config_id = config_id;
  base.boot_id = 11;
  base.epoch = 1;
  base.observed_time_us = 5000;
  base.count = 1;
  base.motors[0] = {roller, Mode::kVelocity, 0, 30.0, 0.0};

  Command bad_config = base;
  bad_config.config_id = config_id + 1;
  PublishCommand(intake_pub, bad_config);
  node.Tick(1001000);

  Command bad_boot = base;
  bad_boot.boot_id = 12;
  PublishCommand(intake_pub, bad_boot);
  node.Tick(1002000);

  Command bad_epoch = base;
  bad_epoch.epoch = 2;
  PublishCommand(intake_pub, bad_epoch);
  node.Tick(1003000);

  Command bad_future = base;
  bad_future.observed_time_us = 6000;
  PublishCommand(intake_pub, bad_future);
  node.Tick(1004000);

  EXPECT_EQ(node.identity_rejected(), 4u);
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kNeutral);

  PublishCommand(intake_pub, base);
  node.Tick(1005000);
  EXPECT_EQ(node.identity_rejected(), 4u);
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 30.0);
  EXPECT_EQ(node.current_command().observed_time_us, 5000u);
}

// A request merges only while the State it was built from is younger than
// command_timeout_us against the latest State (MergeOwner::Admits, given
// HardwareNode's bound): the age bound the gateway itself applies to a
// command's observation, except that the gateway counts from its own clock,
// later than the latest State's sample by up to a RoboRIO tick and the
// transit. So a request just inside the bound can still merge and be refused
// there (the cost ARCHITECTURE.md "The tick" accepts); a wider bound would
// merge requests the gateway always refuses, whose observation, the oldest
// merged, makes it refuse every owner's outputs; a narrower one, such as the
// 50 ms owner timeout, would drop a live owner whose request lags the latest
// State by less than the timeout. One request built from the State sampled at
// 1000: admitted while the latest State is command_timeout_us - 1 newer,
// refused once it is command_timeout_us newer, its demand left out.
// REQ-SAFE-16, REQ-SAFE-39
TEST(HardwareNodeTrustTest,
     AdmitsARequestOnlyWhileItsStateIsYoungerThanTheTimeout) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  ASSERT_LT(OwnerTimeoutUs(5000, timeout_us), timeout_us)
      << "the owner timeout must differ from the bound for this to tell them "
         "apart";
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  // IntakeRequest is built from boot 11, epoch 1, sample 1000.
  constexpr uint64_t kBuiltUs = 1000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, kBuiltUs), 1000000));
  ipc::Publisher<Packet> intake{RequestTopic("intake")};

  ASSERT_TRUE(gateway.Deliver(
      TrustState(config_id, 11, 1, kBuiltUs + timeout_us - 1), 1001000));
  PublishCommand(intake, IntakeRequest(cfg, 4.0));
  node.Tick(1002000);
  EXPECT_EQ(node.identity_rejected(), 0u)
      << "built " << timeout_us - 1 << " us before the latest State";
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(MotorOf(node.current_command(), roller).mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 4.0);

  ASSERT_TRUE(gateway.Deliver(
      TrustState(config_id, 11, 1, kBuiltUs + timeout_us), 1003000));
  PublishCommand(intake, IntakeRequest(cfg, 5.0));
  node.Tick(1004000);
  EXPECT_EQ(node.identity_rejected(), 1u)
      << "built " << timeout_us << " us before the latest State";
  EXPECT_DOUBLE_EQ(MotorOf(node.current_command(), roller).demand, 4.0);
}

// A reboot, an epoch change and a disable edge each drop every cached
// demand: motors neutral and the intake's PWM output, which it pulsed at its
// centre, sending no pulse, until fresh requests of the new identity.
// REQ-SAFE-18, REQ-SAFE-03
TEST(HardwareNodeTrustTest, RequiresFreshRequestsAfterControllerTransitions) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint16_t strip = cfg.hardware.pwm_outputs[0].id;
  const uint64_t config_id = NodeConfigId(cfg);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};

  const auto publish_valid = [&](uint64_t boot, uint64_t epoch,
                                 uint64_t observed, double drive_demand,
                                 double roller_demand) {
    Command d{};
    d.config_id = config_id;
    d.boot_id = boot;
    d.epoch = epoch;
    d.observed_time_us = observed;
    d.count = 1;
    d.motors[0] = {drive, Mode::kVelocity, 0, drive_demand, 0.0};
    PublishCommand(drive_pub, d);
    Command r{};
    r.config_id = config_id;
    r.boot_id = boot;
    r.epoch = epoch;
    r.observed_time_us = observed;
    r.count = 1;
    r.motors[0] = {roller, Mode::kVelocity, 0, roller_demand, 0.0};
    r.pwm_output_count = 1;
    r.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.0};
    PublishCommand(intake_pub, r);
  };
  const auto pwm_mode = [&] {
    return node.current_command().pwm_outputs[0].mode;
  };

  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));
  publish_valid(11, 1, 1000, 15.0, 30.0);
  node.Tick(1001000);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 15.0);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 30.0);
  EXPECT_EQ(pwm_mode(), PwmMode::kPulse);
  // Single tick, single send. Later phases count from the sends after each
  // State's own tick.
  const uint64_t sent_after_first_merge = node.commands_sent();
  EXPECT_EQ(sent_after_first_merge, 1u);

  // Reboot: new boot id. Without fresh requests nothing merges and nothing is
  // sent; the cached demands are neutralized.
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id, 12, 1, 2000)), 1002000));
  const uint64_t sent_after_reboot = node.commands_sent();
  node.Tick(1003000);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kNeutral);
  EXPECT_EQ(pwm_mode(), PwmMode::kOff);
  EXPECT_EQ(node.commands_sent(), sent_after_reboot);

  // Fresh requests stamped with the new identity resume motion.
  publish_valid(12, 1, 2000, 16.0, 31.0);
  node.Tick(1004000);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 16.0);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 31.0);
  const uint64_t sent_after_resume = node.commands_sent();
  EXPECT_EQ(sent_after_resume, sent_after_reboot + 1);

  // Disable/re-enable surfaces as an epoch bump: same treatment.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 12, 2, 3000), 1005000));
  const uint64_t sent_after_epoch = node.commands_sent();
  node.Tick(1006000);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(pwm_mode(), PwmMode::kOff);
  EXPECT_EQ(node.commands_sent(), sent_after_epoch);

  publish_valid(12, 2, 3000, 17.0, 32.0);
  node.Tick(1007000);
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 17.0);
  const uint64_t sent_after_second_resume = node.commands_sent();
  EXPECT_EQ(sent_after_second_resume, sent_after_epoch + 1);

  // A bare enabled->disabled edge invalidates even when the epoch has not
  // moved yet.
  State disabled = TrustState(config_id, 12, 2, 4000);
  disabled.flags = kConfigured;
  ASSERT_TRUE(gateway.Deliver(disabled, 1008000));
  const uint64_t sent_after_disable = node.commands_sent();
  node.Tick(1009000);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(pwm_mode(), PwmMode::kOff);
  EXPECT_EQ(node.commands_sent(), sent_after_disable);

  // Re-enable (enabled bit returns, epoch advances) needs fresh requests too.
  State recovered = TrustState(config_id, 12, 3, 5000);
  ASSERT_TRUE(gateway.Deliver(recovered, 1010000));
  const uint64_t sent_after_recovery = node.commands_sent();
  node.Tick(1011000);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_EQ(node.commands_sent(), sent_after_recovery);

  publish_valid(12, 3, 5000, 18.0, 33.0);
  node.Tick(1012000);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 18.0);
  EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 33.0);
  EXPECT_EQ(node.commands_sent(), sent_after_recovery + 1);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_EQ(node.ownership_rejected(), 0u);
}

// A State is accepted only when it is newer than the last one accepted in its
// gateway boot, or opens a boot the bridge has not seen with an answer to one
// of its probes. A duplicate, a reordered sample (even one carrying an older
// epoch or enable edge) and a datagram delayed from a boot the gateway has
// since left, even one echoing a probe the bridge just sent (as the left
// boot's gateway did until it stopped), are dropped before they reach
// identity, freshness, the cached requests, /hw/state or the config push. A
// genuine new boot still recovers.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest, ReorderedAndRetiredBootStatesChangeNothing) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint64_t config_id = NodeConfigId(cfg);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Subscriber<talos::hardware::Packet> state_sub{kStateTopic};
  const auto drain_configs = [&] { return ConfigPushes(gateway.TakeSent()); };
  const auto publish = [&](uint64_t boot, uint64_t epoch, uint64_t observed,
                           double demand) {
    Command d{};
    d.config_id = config_id;
    d.boot_id = boot;
    d.epoch = epoch;
    d.observed_time_us = observed;
    d.count = 1;
    d.motors[0] = {drive, Mode::kVelocity, 0, demand, 0.0};
    PublishCommand(drive_pub, d);
    Command r = d;
    r.motors[0] = {roller, Mode::kVelocity, 0, demand, 0.0};
    PublishCommand(intake_pub, r);
  };

  // Boot 10 ran for a long time; boot 11 restarts the gateway clock low.
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, 10, 1, 900'000'000), 1000000));
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id, 11, 2, 1000)), 1001000));
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 2000), 1002000));
  // Configured, so nothing but a transition pushes the configuration again.
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  ack.status = ConfigAckStatus::kOk;
  std::array<uint8_t, 128> ack_bytes{};
  const auto ack_size = EncodeConfigAck(ack, ack_bytes);
  ASSERT_GT(ack_size, 0u);
  gateway.Receive(protocol::FrameType::kHardwareConfigAck, 1002000,
                  std::span<const uint8_t>{ack_bytes.data(), ack_size});
  node.Tick(1002000);
  ASSERT_TRUE(node.is_configured());
  publish(11, 2, 2000, 15.0);
  node.Tick(1002500);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_DOUBLE_EQ(node.current_command().motors[0].demand, 15.0);
  while (state_sub.read()) {
  }
  drain_configs();
  const uint64_t ignored_before = node.Status(1002500).clock_ignored_count();

  State duplicate_new_epoch = TrustState(config_id, 11, 3, 2000);
  State older_disabled = TrustState(config_id, 11, 1, 1500);
  older_disabled.flags = kConfigured;
  const State retired =
      Answering(node, TrustState(config_id, 10, 1, 900'005'000));
  ASSERT_NE(retired.clock_probe_time_us, 0u);
  uint64_t now_us = 1003000;
  for (const State& stale : {duplicate_new_epoch, older_disabled, retired}) {
    ASSERT_TRUE(gateway.Deliver(stale, now_us));
    EXPECT_FALSE(state_sub.read()) << "boot " << stale.boot_id << " sample "
                                   << stale.sample_time_us << " published";
    EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
    EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
    EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 15.0);
    EXPECT_DOUBLE_EQ(node.current_command().motors[1].demand, 15.0);
    EXPECT_TRUE(node.is_configured());
    EXPECT_EQ(drain_configs(), 0u);
    now_us += 500;
  }
  const bridge::BridgeStatus status = node.Status(now_us);
  EXPECT_EQ(status.clock_ignored_count(), ignored_before + 3);
  EXPECT_EQ(status.clock_boot_id(), 11u);
  // Freshness was not refreshed by the dropped frames.
  EXPECT_EQ(status.state_age_us(), now_us - 1002000);
  // The identity still is boot 11, epoch 2, sample 2000: a request built from
  // it merges, and one built from a dropped frame's words does not.
  const uint64_t rejected_before = node.identity_rejected();
  publish(11, 2, 2000, 16.0);
  node.Tick(now_us);
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 16.0);
  EXPECT_EQ(node.identity_rejected(), rejected_before);
  publish(11, 3, 2000, 17.0);
  node.Tick(now_us + 100);
  EXPECT_EQ(node.identity_rejected(), rejected_before + 2);
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 16.0);

  // A genuine reboot: a boot never seen before, answering a probe sent after
  // the one boot 11 was entered on (as a gateway started since then does), is
  // accepted, published, pushes the configuration and invalidates every
  // cached request.
  const uint64_t entered_on_us = node.last_probe_send_us();
  node.Tick(1020000);
  ASSERT_GT(node.last_probe_send_us(), entered_on_us);
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id, 12, 1, 500)), 1021000));
  EXPECT_TRUE(state_sub.read());
  EXPECT_EQ(drain_configs(), 1u);
  node.Tick(1021100);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(node.Status(1021100).clock_boot_id(), 12u);
  publish(12, 1, 500, 18.0);
  node.Tick(1021200);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_DOUBLE_EQ(node.current_command().motors[0].demand, 18.0);
}

// Driver Station packets carry the gateway boot id. The bridge forwards only
// the accepted State's boot, so a low-uptime boot B's packets go through
// right after the reboot, and a boot-A packet delayed past it, or one from a
// boot whose State has not arrived, does not.
// REQ-SAFE-11: only Driver Station packets of the accepted boot are forwarded
TEST(HardwareNodeTrustTest,
     ForwardsDriverStationPacketsOnlyFromTheCurrentBoot) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Subscriber<talos::hardware::Packet> ds_sub{kDriverStationTopic};

  // Hands the node one packet, ticks, and returns the boot id of what it
  // forwarded (nullopt: nothing).
  const auto send = [&](uint64_t boot_id, uint64_t sample_time_us,
                        uint64_t now_us) -> std::optional<uint64_t> {
    driver_station::DriverStationData data{};
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    data.mode_since_us = sample_time_us;
    data.fms.flags = driver_station::kDsAttached;
    std::array<uint8_t, driver_station::kMaxEncodedSize> payload{};
    const auto size = driver_station::Encode(data, payload);
    EXPECT_GT(size, 0u);
    gateway.Receive(protocol::FrameType::kDriverStation, now_us,
                    std::span<const uint8_t>{payload.data(), size});
    node.Tick(now_us);
    const auto pkt = ds_sub.read();
    if (!pkt) return std::nullopt;
    driver_station::DriverStationData forwarded{};
    EXPECT_TRUE(driver_station::Decode(pkt->bytes(), forwarded));
    return forwarded.boot_id;
  };
  constexpr uint64_t kBootA = 0xA1, kBootB = 0xB1, kBootC = 0xC1;

  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, kBootA, 1, 900'000'000), 1000000));
  EXPECT_EQ(send(kBootA, 900'000'000, 1001000), kBootA);
  // Boot C has sent no State: its packet is not forwarded yet.
  EXPECT_EQ(send(kBootC, 500, 1002000), std::nullopt);

  // Boot B: its State is accepted, so its low-uptime packets go through.
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id, kBootB, 1, 1000)), 1003000));
  EXPECT_EQ(send(kBootB, 1000, 1004000), kBootB);
  EXPECT_EQ(send(kBootB, 21000, 1005000), kBootB);
  // A's packet, delayed past the reboot, and B's own reordered one: dropped.
  EXPECT_EQ(send(kBootA, 900'020'000, 1006000), std::nullopt);
  EXPECT_EQ(send(kBootB, 11000, 1007000), std::nullopt);
  EXPECT_EQ(send(kBootB, 41000, 1008000), kBootB);
  EXPECT_EQ(node.driver_station_packets_received(), 4u);
}

// The gateway end of the boot-admission cases below: a State stream of one
// boot every 5 ms, each State echoing the bridge's latest clock probe as a
// gateway at the bridge's peer address does, and a merged intake demand
// renewed on every State, so a boot switch shows as a neutral merge.
struct BootRig {
  explicit BootRig(const config::RobotConfig& cfg)
      : cfg{cfg}, bridge{cfg}, config_id{NodeConfigId(cfg)} {
    Acknowledge(bridge, config_id, now_us - 500);
  }
  // Boot `boot` sampled at `sample_us`, received now; false when the node
  // did not count it received.
  bool Stream(uint64_t boot, uint64_t sample_us, bool answering = true) {
    State state = TrustState(config_id, boot, 1, sample_us);
    if (answering) state = Answering(bridge.node, state);
    return bridge.gateway.Deliver(state, now_us);
  }
  void Request(uint64_t boot, uint64_t observed_us, double demand) {
    Command request = IntakeRequest(cfg, demand);
    request.boot_id = boot;
    request.observed_time_us = observed_us;
    PublishCommand(intake_pub, request);
    bridge.node.Tick(now_us);
  }
  double Demand() const {
    return MotorOf(bridge.node.current_command(),
                   cfg.subsystems.at("intake").motors[0])
        .demand;
  }
  // A Driver Station packet of `boot`, received now; whether it was
  // forwarded.
  bool DriverStationPacket(uint64_t boot, uint64_t sample_us) {
    driver_station::DriverStationData data{};
    data.boot_id = boot;
    data.sample_time_us = sample_us;
    data.mode_since_us = sample_us;
    data.fms.flags = driver_station::kDsAttached;
    std::array<uint8_t, driver_station::kMaxEncodedSize> payload{};
    const auto size = driver_station::Encode(data, payload);
    EXPECT_GT(size, 0u);
    bridge.gateway.Receive(protocol::FrameType::kDriverStation, now_us,
                           std::span<const uint8_t>{payload.data(), size});
    bridge.node.Tick(now_us);
    return ds_sub.read().has_value();
  }

  const config::RobotConfig& cfg;
  Bridge bridge;
  const uint64_t config_id;
  uint64_t now_us = 1'000'000;
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  ipc::Subscriber<Packet> state_sub{kStateTopic};
  ipc::Subscriber<Packet> ds_sub{kDriverStationTopic};
};

// One State of an unseen boot, from a host that forged the gateway's address
// or a second gateway that never received this bridge's probes, does not cut
// the robot off its live boot: it echoes no probe this bridge sent (here
// none, then a guessed one), so it is dropped whole and every later State of
// the live boot is published as before, with no reboot handling (merged
// demands kept, no configuration push) and no Driver Station packet of the
// stray boot forwarded.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest, OneStrayStateOfAnUnseenBootDoesNotCutOffTheBoot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  uint64_t sample_us = 1000;
  ASSERT_TRUE(rig.Stream(3, sample_us));
  rig.Request(3, sample_us, 4.0);
  ASSERT_DOUBLE_EQ(rig.Demand(), 4.0);
  (void)rig.bridge.gateway.TakeSent();
  while (rig.state_sub.read()) {
  }
  const uint64_t ignored_before = node.Status(rig.now_us).clock_ignored_count();

  State stray = TrustState(rig.config_id, 99, 1, 7);
  rig.now_us += 1000;
  ASSERT_TRUE(rig.bridge.gateway.Deliver(stray, rig.now_us));
  stray.clock_probe_time_us = node.last_probe_send_us() + 1;  // a guess
  stray.sample_time_us = 8;
  rig.now_us += 1000;
  ASSERT_TRUE(rig.bridge.gateway.Deliver(stray, rig.now_us));
  EXPECT_FALSE(rig.DriverStationPacket(99, 8));
  EXPECT_FALSE(rig.state_sub.read().has_value());

  for (int i = 0; i < 200; ++i) {
    rig.now_us += 5000;
    sample_us += 5000;
    ASSERT_TRUE(rig.Stream(3, sample_us, /*answering=*/i % 2 == 0));
    ASSERT_TRUE(rig.state_sub.read().has_value()) << "State " << i;
    rig.Request(3, sample_us, 4.0);
    ASSERT_DOUBLE_EQ(rig.Demand(), 4.0) << "State " << i;
  }
  EXPECT_TRUE(rig.DriverStationPacket(3, sample_us));
  const bridge::BridgeStatus status = node.Status(rig.now_us);
  EXPECT_EQ(status.clock_boot_id(), 3u);
  EXPECT_EQ(status.clock_resets_count(), 0u);
  EXPECT_EQ(status.clock_ignored_count(), ignored_before + 2);
  EXPECT_FALSE(status.alert_error_link_lost());
  EXPECT_TRUE(status.configured());
  EXPECT_EQ(ConfigPushes(rig.bridge.gateway.TakeSent()), 0u);
}

// Strays of unseen boots during a link outage longer than command_timeout_us
// (one every 50 ms, each a new boot id, one echoing a probe sent before the
// outage) do not retire the boot: when it returns, its next State is
// published at once. A rule that entered an unseen boot once the current one
// had been silent for the timeout would have retired it here. The strays'
// episode ends command_timeout_us after the last: an unanswered probe is then
// replaced after kProbeRetryUs again, not every kProbePeriodUs.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest, StraysDuringAnOutageDoNotRetireTheBoot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  uint64_t sample_us = 1000;
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.now_us += 5000;
    sample_us += 5000;
  }
  const uint64_t old_probe_us = node.last_probe_send_us();
  ASSERT_NE(old_probe_us, 0u);
  // 300 ms of silence from boot 3, a stray every 50 ms throughout.
  uint64_t last_stray_us = 0;
  for (uint64_t k = 1; k <= 6; ++k) {
    rig.now_us += 50'000;
    last_stray_us = rig.now_us;
    State stray = TrustState(rig.config_id, 100 + k, 1, 10 * k);
    if (k == 3) stray.clock_probe_time_us = old_probe_us;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(stray, rig.now_us));
    EXPECT_EQ(node.clock().boot_id(), 3u) << "stray " << k;
  }
  EXPECT_TRUE(node.Status(rig.now_us).alert_error_link_lost());
  while (rig.state_sub.read()) {
  }
  rig.now_us += 5000;
  sample_us += 305'000;
  ASSERT_TRUE(rig.Stream(3, sample_us, /*answering=*/false));
  EXPECT_TRUE(rig.state_sub.read().has_value());
  EXPECT_FALSE(node.Status(rig.now_us).alert_error_link_lost());
  EXPECT_EQ(node.Status(rig.now_us).clock_resets_count(), 0u);

  // Boot 3 answers no probe for 500 ms: past the episode, its probes go out
  // kProbeRetryUs apart.
  const uint64_t episode_end_us =
      last_stray_us + cfg.hardware.command_timeout_us;
  std::vector<uint64_t> retries;
  for (int i = 0; i < 100; ++i) {
    rig.now_us += 5000;
    sample_us += 5000;
    ASSERT_TRUE(rig.Stream(3, sample_us, /*answering=*/false));
    for (const uint64_t probe_us : ClockProbes(rig.bridge.gateway.TakeSent())) {
      if (probe_us >= episode_end_us) retries.push_back(probe_us);
    }
  }
  ASSERT_GE(retries.size(), 3u);
  for (std::size_t i = 1; i < retries.size(); ++i) {
    EXPECT_GE(retries[i] - retries[i - 1], 100'000u) << "retry " << i;
  }
}

// A real reboot: the new boot's States are dropped until one answers a probe
// of this bridge's, which it sends within kProbePeriodUs of the first, the
// old boot having stopped answering. That State is published, pushes the
// configuration and drops every merged demand; a late datagram of the boot
// left is dropped even when it echoes a recent probe, and so is its Driver
// Station packet. Entering the boot ends the unanswered episode, so the probe
// retry is kProbeRetryUs again at once.
// REQ-SAFE-11, REQ-SAFE-18
TEST(HardwareNodeTrustTest, ARebootIsEnteredOnTheFirstStateAnsweringAProbe) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  uint64_t sample_us = 900'000'000;
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.Request(3, sample_us, 4.0);
    rig.now_us += 5000;
    sample_us += 5000;
  }
  ASSERT_DOUBLE_EQ(rig.Demand(), 4.0);
  // Boot 3 stops; 250 ms later boot 4, its clock restarted low, sends States
  // every 5 ms that answer no probe until it has received one.
  rig.now_us += 250'000;
  (void)rig.bridge.gateway.TakeSent();
  while (rig.state_sub.read()) {
  }
  const uint64_t first_us = rig.now_us;
  uint64_t boot4_us = 1000;
  ASSERT_TRUE(rig.Stream(4, boot4_us, /*answering=*/false));
  EXPECT_FALSE(rig.state_sub.read().has_value());
  EXPECT_EQ(node.clock().boot_id(), 3u);
  EXPECT_EQ(ConfigPushes(rig.bridge.gateway.TakeSent()), 0u);
  // The bridge probes within kProbePeriodUs; boot 4 answers on its next State.
  const uint64_t probe_before = node.last_probe_send_us();
  while (node.last_probe_send_us() == probe_before) {
    rig.now_us += 1000;
    ASSERT_LE(rig.now_us - first_us, 20'000u + 1000u) << "no probe";
    if ((rig.now_us - first_us) % 5000 == 0) {
      boot4_us += 5000;
      ASSERT_TRUE(rig.Stream(4, boot4_us, /*answering=*/false));
    } else {
      node.Tick(rig.now_us);
    }
  }
  rig.now_us += 1000;
  boot4_us += 5000;
  ASSERT_TRUE(rig.Stream(4, boot4_us));
  EXPECT_TRUE(rig.state_sub.read().has_value());
  EXPECT_EQ(node.clock().boot_id(), 4u);
  EXPECT_EQ(ConfigPushes(rig.bridge.gateway.TakeSent()), 1u);
  EXPECT_EQ(rig.Demand(), 0.0);
  EXPECT_TRUE(rig.DriverStationPacket(4, boot4_us));

  // Boot 3's late datagrams: dropped, whatever probe they echo.
  State late = Answering(node, TrustState(rig.config_id, 3, 1, sample_us));
  rig.now_us += 1000;
  ASSERT_TRUE(rig.bridge.gateway.Deliver(late, rig.now_us));
  EXPECT_FALSE(rig.state_sub.read().has_value());
  EXPECT_EQ(node.clock().boot_id(), 4u);
  EXPECT_FALSE(rig.DriverStationPacket(3, sample_us));
  rig.Request(4, boot4_us, 5.0);
  EXPECT_DOUBLE_EQ(rig.Demand(), 5.0);

  // Entered, boot 4 ends the unanswered episode: when it then answers no
  // probe, one is replaced after kProbeRetryUs, not kProbePeriodUs.
  (void)rig.bridge.gateway.TakeSent();
  std::vector<uint64_t> probes;
  for (int i = 0; i < 40; ++i) {
    rig.now_us += 5000;
    boot4_us += 5000;
    ASSERT_TRUE(rig.Stream(4, boot4_us, /*answering=*/false));
    for (const uint64_t probe_us : ClockProbes(rig.bridge.gateway.TakeSent())) {
      probes.push_back(probe_us);
    }
  }
  ASSERT_GE(probes.size(), 2u);
  EXPECT_GE(probes[1] - probes[0], 100'000u);
}

// An unseen boot's State answers a probe only while that probe was sent less
// than command_timeout_us before the State arrived: echoing one sent exactly
// the timeout earlier, it is dropped and the live boot kept; echoing the next
// probe 1 us inside the timeout, it enters its boot, though that probe is no
// longer the latest the bridge sent (a newer one may be in flight when the
// echo of an older one returns).
// REQ-SAFE-11
TEST(HardwareNodeTrustTest, AnEchoAnswersOnlyWhileItsProbeIsInsideTheTimeout) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  uint64_t sample_us = 1000;
  (void)rig.bridge.gateway.TakeSent();
  for (int i = 0; i < 80; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.now_us += 5000;
    sample_us += 5000;
  }
  const std::vector<uint64_t> probes =
      ClockProbes(rig.bridge.gateway.TakeSent());
  // The oldest probe sent within the timeout of now, and the one after it;
  // a later one follows both.
  std::size_t first = 0;
  while (first < probes.size() && probes[first] + timeout_us < rig.now_us) {
    ++first;
  }
  ASSERT_LT(first + 2, probes.size());
  const uint64_t old_probe_us = probes[first];
  const uint64_t next_probe_us = probes[first + 1];
  while (rig.state_sub.read()) {
  }
  const uint64_t ignored_before = node.Status(rig.now_us).clock_ignored_count();

  State reboot = TrustState(rig.config_id, 4, 1, 1000);
  reboot.clock_probe_time_us = old_probe_us;
  rig.now_us = old_probe_us + timeout_us;
  ASSERT_TRUE(rig.bridge.gateway.Deliver(reboot, rig.now_us));
  EXPECT_FALSE(rig.state_sub.read().has_value());
  EXPECT_EQ(node.clock().boot_id(), 3u);
  EXPECT_EQ(node.Status(rig.now_us).clock_ignored_count(), ignored_before + 1);

  reboot.clock_probe_time_us = next_probe_us;
  reboot.sample_time_us += 5000;
  rig.now_us = next_probe_us + timeout_us - 1;
  ASSERT_NE(node.last_probe_send_us(), next_probe_us);
  ASSERT_TRUE(rig.bridge.gateway.Deliver(reboot, rig.now_us));
  EXPECT_TRUE(rig.state_sub.read().has_value());
  EXPECT_EQ(node.clock().boot_id(), 4u);
  EXPECT_EQ(node.Status(rig.now_us).clock_resets_count(), 1u);
}

// An unseen boot's echo answers only when it is newer than the probe that
// entered the current boot: after boot 5 enters on probe p2, a delayed State
// of boot 4 echoing the older p1, and one of boot 6 echoing p2 itself, are
// dropped though both probes are inside the timeout, so a gateway that died
// before the live one started cannot retire it; boot 6 echoing p3 enters.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest,
     AnEchoNoNewerThanTheOneThatEnteredTheBootIsRefused) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  uint64_t sample_us = 1000;
  (void)rig.bridge.gateway.TakeSent();
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.now_us += 5000;
    sample_us += 5000;
  }
  const std::vector<uint64_t> probes =
      ClockProbes(rig.bridge.gateway.TakeSent());
  ASSERT_GE(probes.size(), 3u);
  const uint64_t p1 = probes[probes.size() - 3];
  const uint64_t p2 = probes[probes.size() - 2];
  const uint64_t p3 = probes[probes.size() - 1];
  ASSERT_LT(rig.now_us + 2000 - p1, cfg.hardware.command_timeout_us);
  while (rig.state_sub.read()) {
  }
  const auto deliver = [&](uint64_t boot, uint64_t echo_us) {
    State state = TrustState(rig.config_id, boot, 1, 1000);
    state.clock_probe_time_us = echo_us;
    rig.now_us += 1000;
    EXPECT_TRUE(rig.bridge.gateway.Deliver(state, rig.now_us));
    return rig.state_sub.read().has_value();
  };

  EXPECT_TRUE(deliver(5, p2));
  EXPECT_EQ(node.clock().boot_id(), 5u);
  EXPECT_FALSE(deliver(4, p1)) << "an older echo entered boot 4";
  EXPECT_EQ(node.clock().boot_id(), 5u);
  EXPECT_FALSE(deliver(6, p2)) << "the echo that entered boot 5 entered 6";
  EXPECT_EQ(node.clock().boot_id(), 5u);
  EXPECT_TRUE(deliver(6, p3));
  EXPECT_EQ(node.clock().boot_id(), 6u);
}

// Even for the very first boot a bridge enters (last_boot_id_ == 0), if that
// boot's first accepted State echoed one of this bridge's recent probes p1,
// an unseen boot replaying p1 cannot retire it; only a newer probe p2 can.
// Conversely, an unvalidated/bogus echo on boot 1's first State (which does
// not match any recent probe) must not lock out future reboots.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest,
     FirstBootEchoingRecentProbeCannotBeRetiredByReplayingIt) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  {
    BootRig rig{cfg};
    HardwareNode& node = rig.bridge.node;
    (void)rig.bridge.gateway.TakeSent();
    node.Tick(rig.now_us);
    const std::vector<uint64_t> first_probes =
        ClockProbes(rig.bridge.gateway.TakeSent());
    ASSERT_FALSE(first_probes.empty());
    const uint64_t p1 = first_probes.back();

    State boot1 = TrustState(rig.config_id, 1, 1, 1000);
    boot1.clock_probe_time_us = p1;
    rig.now_us += 1000;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(boot1, rig.now_us));
    ASSERT_TRUE(rig.state_sub.read().has_value());
    ASSERT_EQ(node.clock().boot_id(), 1u);

    // Replaying p1 under an unseen boot_id must be rejected.
    State stray = TrustState(rig.config_id, 2, 1, 1000);
    stray.clock_probe_time_us = p1;
    rig.now_us += 1000;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(stray, rig.now_us));
    EXPECT_FALSE(rig.state_sub.read().has_value());
    EXPECT_EQ(node.clock().boot_id(), 1u);

    // A newer probe sent after boot 1 allows a real reboot to enter.
    rig.now_us += 25'000;
    node.Tick(rig.now_us);
    const std::vector<uint64_t> later_probes =
        ClockProbes(rig.bridge.gateway.TakeSent());
    ASSERT_FALSE(later_probes.empty());
    const uint64_t p2 = later_probes.back();
    ASSERT_GT(p2, p1);
    State reboot = TrustState(rig.config_id, 2, 1, 2000);
    reboot.clock_probe_time_us = p2;
    rig.now_us += 1000;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(reboot, rig.now_us));
    EXPECT_TRUE(rig.state_sub.read().has_value());
    EXPECT_EQ(node.clock().boot_id(), 2u);
  }
  {
    BootRig rig{cfg};
    HardwareNode& node = rig.bridge.node;
    State bogus_boot1 = TrustState(rig.config_id, 1, 1, 1000);
    bogus_boot1.clock_probe_time_us = UINT64_MAX;
    rig.now_us += 1000;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(bogus_boot1, rig.now_us));
    ASSERT_TRUE(rig.state_sub.read().has_value());
    ASSERT_EQ(node.clock().boot_id(), 1u);

    (void)rig.bridge.gateway.TakeSent();
    rig.now_us += 100'000;
    node.Tick(rig.now_us);
    const std::vector<uint64_t> probes =
        ClockProbes(rig.bridge.gateway.TakeSent());
    ASSERT_FALSE(probes.empty());
    State reboot = TrustState(rig.config_id, 2, 1, 2000);
    reboot.clock_probe_time_us = probes.back();
    rig.now_us += 1000;
    ASSERT_TRUE(rig.bridge.gateway.Deliver(reboot, rig.now_us));
    EXPECT_TRUE(rig.state_sub.read().has_value());
    EXPECT_EQ(node.clock().boot_id(), 2u);
  }
}

// Probes lost on their way to the gateway while its States still arrive
// (loss in one direction only): a rebooted gateway, which has received no
// probe, answers none, so its boot is not entered and nothing of it is
// published however long that lasts, while the bridge keeps a probe going
// out every kProbePeriodUs. Once probes get through, the gateway echoes the
// first it drains on its next tick (as hardware::Endpoint does), and the
// boot is entered within kProbePeriodUs plus two gateway ticks of that.
// REQ-SAFE-11
TEST(HardwareNodeTrustTest, ARebootWhoseProbesAreLostIsEnteredOnceOneArrives) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  constexpr uint64_t kGatewayPeriodUs = 5000;
  uint64_t sample_us = 900'000'000;
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.now_us += kGatewayPeriodUs;
    sample_us += kGatewayPeriodUs;
  }
  while (rig.state_sub.read()) {
  }
  (void)rig.bridge.gateway.TakeSent();

  // Boot 4 ticks every 5 ms, the bridge every 1 ms. Its State echoes the
  // probe it drained on an earlier tick (0: none yet), and it drains the
  // probes sent since its last tick only while `probes_arrive`.
  uint64_t boot4_us = 1000;
  uint64_t drained_probe_us = 0;
  std::vector<uint64_t> probes_sent;
  const auto run_until = [&](uint64_t until_us, bool probes_arrive) {
    for (; rig.now_us < until_us; rig.now_us += 1000) {
      if (rig.now_us % kGatewayPeriodUs != 0) {
        node.Tick(rig.now_us);
        continue;
      }
      State state = TrustState(rig.config_id, 4, 1, boot4_us);
      state.clock_probe_time_us = drained_probe_us;
      boot4_us += kGatewayPeriodUs;
      for (const uint64_t probe_us :
           ClockProbes(rig.bridge.gateway.TakeSent())) {
        probes_sent.push_back(probe_us);
        if (probes_arrive) drained_probe_us = probe_us;
      }
      ASSERT_TRUE(rig.bridge.gateway.Deliver(state, rig.now_us));
      if (node.clock().boot_id() == 4) return;
    }
  };
  const uint64_t lossy_from_us = rig.now_us;
  run_until(lossy_from_us + 2'000'000, /*probes_arrive=*/false);
  for (const uint64_t probe_us : ClockProbes(rig.bridge.gateway.TakeSent())) {
    probes_sent.push_back(probe_us);  // lost too
  }
  EXPECT_EQ(node.clock().boot_id(), 3u);
  EXPECT_FALSE(rig.state_sub.read().has_value());
  // A probe every kProbePeriodUs (plus the 1 ms tick) to the end.
  ASSERT_GE(probes_sent.size(), 2u);
  for (std::size_t i = 1; i < probes_sent.size(); ++i) {
    EXPECT_LE(probes_sent[i] - probes_sent[i - 1], 20'000u + 1000u)
        << "probe " << i << " at " << probes_sent[i] - lossy_from_us;
  }
  // The last tick ran 1 ms ago.
  EXPECT_LE(rig.now_us - probes_sent.back(), 20'000u + 2000u);

  const uint64_t healed_us = rig.now_us;
  run_until(healed_us + 200'000, /*probes_arrive=*/true);
  ASSERT_EQ(node.clock().boot_id(), 4u);
  EXPECT_TRUE(rig.state_sub.read().has_value());
  // The bridge's 1 ms tick adds up to one step.
  EXPECT_LE(rig.now_us - healed_us, 20'000u + (2 * kGatewayPeriodUs) + 1000u);
}

// A timed-out subsystem neutralizes exactly its own motors, digital outputs
// and PWM channels; another subsystem's merged demand stays in place.
// REQ-SAFE-15
TEST(HardwareNodeTrustTest,
     TimeoutNeutralizesOnlyTheSilentSubsystemsActuators) {
  auto cfg = talos::config::ParseRobotConfigString(kTrustToml);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint16_t beacon = cfg.hardware.digital_outputs[0].id;
  const uint16_t strip = cfg.hardware.pwm_outputs[0].id;
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  const uint64_t config_id = NodeConfigId(cfg);
  Acknowledge(bridge, config_id, 999'500);
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));

  ipc::Publisher<talos::hardware::Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<talos::hardware::Packet> intake_pub{RequestTopic("intake")};
  Command drive_ok{};
  drive_ok.config_id = config_id;
  drive_ok.boot_id = 11;
  drive_ok.epoch = 1;
  drive_ok.observed_time_us = 1000;
  drive_ok.count = 1;
  drive_ok.motors[0] = {drive, Mode::kVelocity, 0, 15.0, 0.0};
  Command intake_ok = drive_ok;
  intake_ok.motors[0] = {roller, Mode::kDutyCycle, 0, 0.4, 0.0};
  intake_ok.digital_output_count = 1;
  intake_ok.digital_outputs[0] = {beacon, true};
  intake_ok.pwm_output_count = 1;
  intake_ok.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.5};
  PublishCommand(drive_pub, drive_ok);
  PublishCommand(intake_pub, intake_ok);
  node.Tick(1001000);

  const Command& merged = node.current_command();
  ASSERT_EQ(merged.count, 2u);
  EXPECT_EQ(merged.motors[0].id, drive);
  EXPECT_EQ(merged.motors[0].mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(merged.motors[0].demand, 15.0);
  EXPECT_EQ(merged.motors[1].id, roller);
  EXPECT_EQ(merged.motors[1].mode, Mode::kDutyCycle);
  EXPECT_DOUBLE_EQ(merged.motors[1].demand, 0.4);
  EXPECT_TRUE(merged.digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(merged.pwm_outputs[0].output, 0.5);

  // The intake goes quiet past its 50 ms owner timeout; the drivetrain keeps
  // publishing every 5 ms.
  for (uint64_t now_us = 1006000; now_us <= 1051000; now_us += 5000) {
    PublishCommand(drive_pub, drive_ok);
    node.Tick(now_us);
  }
  PublishCommand(drive_pub, drive_ok);
  node.Tick(1051001);

  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  const Command& neutral = node.current_command();
  EXPECT_EQ(neutral.motors[0].id, drive);
  EXPECT_EQ(neutral.motors[0].mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(neutral.motors[0].demand, 15.0);
  EXPECT_EQ(neutral.motors[1].id, roller);
  EXPECT_EQ(neutral.motors[1].mode, Mode::kNeutral);
  EXPECT_DOUBLE_EQ(neutral.motors[1].demand, 0.0);
  EXPECT_EQ(neutral.digital_outputs[0].id, beacon);
  EXPECT_FALSE(neutral.digital_outputs[0].value);
  EXPECT_EQ(neutral.pwm_outputs[0], (PwmRequest{.id = strip}));
  EXPECT_EQ(node.Status(1051001).timed_out_mask(), 0b10u);
  PublishCommand(intake_pub, intake_ok);
  node.Tick(1052000);
  EXPECT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kDutyCycle);
  EXPECT_TRUE(node.current_command().digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(node.current_command().pwm_outputs[0].output, 0.5);
}

// The 2026 robot's mix of owner periods: one 5 ms and one 20 ms actuator
// owner.
constexpr std::string_view kMixedPeriodsToml = R"(
[robot]
name = "rate_robot"
period_us = 5000

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.motors.drive]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.intake]
period_us = 20000

[subsystems.intake.motors.roller]
type = "TalonFX"
bus = "rio"
can_id = 2
)";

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
TEST(HardwareNodeTrustTest, NotReadyCommandRateIsOnePerHeartbeat) {
  auto cfg = config::ParseRobotConfigString(kMixedPeriodsToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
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
      Bridge bridge{cfg};
      HardwareNode& node = bridge.node;
      ASSERT_EQ(node.heartbeat_us(), 20'000u);
      ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
      ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
      State state = TrustState(config_id, 11, 1, 0);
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
          PublishCommand(drive_pub, NeutralCommand(state, drive));
          next_drive_us += 5'000;
          published = true;
        }
        if (event_us == next_intake_us) {
          PublishCommand(intake_pub, NeutralCommand(state, roller));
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
void NotReadyObservationWaitsForTheHeartbeat(uint32_t flags) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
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
  while (statuses.read()) {
  }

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
TEST(HardwareNodeTrustTest, NotReadyNextDutyUsIsTheHeartbeat) {
  struct Row {
    const char* name;
    uint32_t flags;
  };
  for (const Row row :
       {Row{"disabled", kConfigured}, Row{"unconfigured", kEnabled},
        Row{"faulted", kConfigured | kEnabled | kHardwareFault}}) {
    SCOPED_TRACE(row.name);
    NotReadyObservationWaitsForTheHeartbeat(row.flags);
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
TEST(HardwareNodeTrustTest, NotReadyOutputChangeSendsAtOnce) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  const uint16_t beacon = cfg.hardware.digital_outputs[0].id;
  const uint16_t strip = cfg.hardware.pwm_outputs[0].id;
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
       [](const Command& command, uint16_t roller) {
         return MotorOf(command, roller).mode == Mode::kVoltage;
       }},
      {"digital output",
       [](Command& request, uint16_t beacon, uint16_t) {
         request.digital_output_count = 1;
         request.digital_outputs[0] = {beacon, true};
       },
       [](const Command& command, uint16_t) {
         return command.digital_outputs[0].value;
       }},
      {"PWM output",
       [](Command& request, uint16_t, uint16_t strip) {
         request.pwm_output_count = 1;
         request.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.5};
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

    State disabled = TrustState(NodeConfigId(cfg), 11, 1, 1000);
    disabled.flags = kConfigured;
    ASSERT_TRUE(gateway.Deliver(disabled, kStartUs));
    const Command neutral = NeutralCommand(disabled, roller);
    PublishCommand(pub, neutral);
    node.Tick(kStartUs + 7'000);
    ASSERT_EQ(node.commands_sent(), 1u);
    gateway.TakeSent();

    // The same observation, each time: only the output changes.
    Command driven = neutral;
    row.drive(driven, beacon, strip);
    std::vector<SentCommand> commands;
    const auto tick = [&](uint64_t now_us) {
      node.Tick(now_us);
      for (const auto& command : Commands(gateway.TakeSent())) {
        commands.push_back({now_us, command});
      }
    };
    constexpr uint64_t kDrivenUs = kStartUs + 9'000;
    constexpr uint64_t kNeutralUs = kStartUs + 10'000;
    PublishCommand(pub, driven);
    tick(kDrivenUs);
    PublishCommand(pub, neutral);
    tick(kNeutralUs);

    // Up to just before the intake's owner timeout at kNeutralUs + 50'001.
    uint64_t now_us = kNeutralUs;
    for (uint64_t due_us = node.NextDutyUs(now_us); due_us < kStartUs + 55'000;
         due_us = node.NextDutyUs(now_us)) {
      ASSERT_GT(due_us, now_us) << "nothing is pending at " << now_us;
      now_us = due_us;
      tick(now_us);
    }

    const std::array<uint64_t, 4> expected_us = {
        kDrivenUs, kNeutralUs, kNeutralUs + heartbeat_us,
        kNeutralUs + (2 * heartbeat_us)};
    ASSERT_EQ(commands.size(), expected_us.size());
    for (std::size_t i = 0; i < commands.size(); ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(commands[i].sent_us, expected_us[i]);
      EXPECT_EQ(row.driven(commands[i].command, roller[0]), i == 0);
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
TEST(HardwareNodeTrustTest, NotReadyIdentityChangeSendsAtOnce) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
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
    PublishCommand(pub, NeutralCommand(state, roller));
    node.Tick(kStartUs + 1'000);
    ASSERT_EQ(node.commands_sent(), 1u);
    gateway.TakeSent();

    // Control: an observation-only change while disabled waits for the
    // heartbeat (due at kStartUs + 21'000).
    state.sample_time_us = 2'000;
    ASSERT_TRUE(gateway.Deliver(state, kStartUs + 2'000));
    PublishCommand(pub, NeutralCommand(state, roller));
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
    const auto tick = [&](uint64_t now_us) {
      node.Tick(now_us);
      for (const auto& command : Commands(gateway.TakeSent())) {
        commands.push_back({now_us, command});
      }
    };

    constexpr uint64_t kChangedUs = kStartUs + 5'000;
    PublishCommand(pub, NeutralCommand(next_state, roller));
    tick(kChangedUs);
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
      tick(now_us);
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
TEST(HardwareNodeTrustTest, ClockProbeCadenceIsIndependentOfGatewayReady) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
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
    const uint64_t config_id =
        row.simulation ? NodeConfigId(cfg) : ConfigurationId(cfg.hardware);

    // Probe 1 at kStartUs.
    node.Tick(kStartUs);
    ASSERT_EQ(ClockProbes(gateway.TakeSent()), std::vector<uint64_t>{kStartUs});

    // Echo probe 1 in a State carrying this row's readiness flags.
    State state = TrustState(config_id, 11, 1, 5'000);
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
TEST(HardwareNodeTrustTest, ReadyObservationChangeSendsAtOnce) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  const uint64_t config_id = NodeConfigId(cfg);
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
TEST(HardwareNodeTrustTest, NoCommandBeforeTheFirstState) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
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
TEST(HardwareNodeTrustTest, TheHeartbeatIsAFifthOfTheTimeoutAtMost20Ms) {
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
    const auto cfg = config::ParseRobotConfigString(toml);
    ASSERT_EQ(cfg.hardware.command_timeout_us, row.command_timeout_us);
    const HardwareNode node{cfg, "127.0.0.1", 5802, 5803, true};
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
TEST(HardwareNodeTrustTest,
     EnableEdgeSetsNoTimedOutBitAndASilentOwnerCountsOneTimeout) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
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
    PublishCommand(drive_pub, NeutralCommand(disabled, drive));
    PublishCommand(intake_pub, NeutralCommand(disabled, roller));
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
  PublishCommand(drive_pub, NeutralCommand(enabled, drive));
  PublishCommand(intake_pub, NeutralCommand(enabled, roller));
  node.Tick(kLastIntakeUs);
  EXPECT_EQ(node.Status(kLastIntakeUs).timed_out_mask(), 0u);
  uint64_t now_us = kLastIntakeUs;
  while (now_us < kLastIntakeUs + owner_timeout_us + 30'000) {
    now_us += 5000;
    PublishCommand(drive_pub, NeutralCommand(enabled, drive));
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
  PublishCommand(drive_pub, NeutralCommand(next, drive));
  PublishCommand(intake_pub, NeutralCommand(next, roller));
  node.Tick(now_us);
  EXPECT_EQ(node.Status(now_us).timed_out_mask(), 0u);
  EXPECT_EQ(node.owner_timeouts("intake"), 1u);
  EXPECT_EQ(node.identity_rejected(), 0u);
}

// Two actuator owners at the longest period config load allows, a quarter
// of the command timeout, so each owner timeout is exactly two periods.
constexpr std::string_view kQuarterTimeoutToml = R"(
[robot]
name = "quarter_robot"
period_us = 5000

[subsystems.drivetrain]
period_us = 25000

[subsystems.drivetrain.motors.drive]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.intake]
period_us = 25000

[subsystems.intake.motors.roller]
type = "TalonFX"
bus = "rio"
can_id = 2
)";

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
TEST(HardwareNodeTrustTest, TransitionAtTwoPeriodsOfSilenceRaisesNoTimeout) {
  auto cfg = config::ParseRobotConfigString(kQuarterTimeoutToml);
  const uint64_t config_id = NodeConfigId(cfg);
  constexpr uint64_t kPeriodUs = 25'000;
  ASSERT_EQ(kPeriodUs * 4, cfg.hardware.command_timeout_us);
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(kPeriodUs, cfg.hardware.command_timeout_us);
  ASSERT_EQ(owner_timeout_us, 2 * kPeriodUs);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kStartUs = 1'000'000;

  const State first = TrustState(config_id, 11, 1, 1000);
  Acknowledge(rig, config_id, kStartUs - 500);
  ASSERT_TRUE(rig.gateway.Deliver(first, kStartUs));
  constexpr uint64_t kAcceptedUs = kStartUs + 1000;
  PublishCommand(drive_pub, NeutralCommand(first, drive));
  PublishCommand(intake_pub, NeutralCommand(first, roller));
  node.Tick(kAcceptedUs);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));

  // The new epoch, 1 us before both owners' next flush, which it refuses
  // without merging (superseded all-neutral requests do not count in
  // identity_rejected).
  constexpr uint64_t kTransitionUs = kAcceptedUs + kPeriodUs - 1;
  const State second = TrustState(config_id, 11, 2, 1000 + kPeriodUs);
  ASSERT_TRUE(rig.gateway.Deliver(second, kTransitionUs));
  PublishCommand(drive_pub, NeutralCommand(first, drive));
  PublishCommand(intake_pub, NeutralCommand(first, roller));
  node.Tick(kAcceptedUs + kPeriodUs);
  ASSERT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.identity_rejected(), 0u);

  // Two periods and one microsecond since each owner's last accepted
  // request: no timeout.
  EXPECT_EQ(TimedOutMask(node, kAcceptedUs + owner_timeout_us + 1), 0u);
  // The intake's next tick, a millisecond late, merges; the drivetrain's
  // node has stopped.
  constexpr uint64_t kIntakeBackUs = kAcceptedUs + (2 * kPeriodUs) + 1000;
  PublishCommand(intake_pub, NeutralCommand(second, roller));
  node.Tick(kIntakeBackUs);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  // Another transition restarts the silence of the intake, heard since the
  // first, but not of the drivetrain: one per accepted request.
  const State third = TrustState(config_id, 11, 3, 2000 + kPeriodUs);
  ASSERT_TRUE(rig.gateway.Deliver(third, kIntakeBackUs + 1000));
  EXPECT_EQ(TimedOutMask(node, kTransitionUs + owner_timeout_us), 0u);
  EXPECT_EQ(TimedOutMask(node, kTransitionUs + owner_timeout_us + 1), 0b01u);
  node.Tick(kTransitionUs + owner_timeout_us + 1);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 1u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
  EXPECT_EQ(TimedOutMask(node, kIntakeBackUs + 1000 + owner_timeout_us + 1),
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
TEST(HardwareNodeTrustTest,
     NeverHeardOwnerIsNotReportedAHeardOneIsAfterReboot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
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
      PublishCommand(drive_pub, NeutralCommand(state, drive));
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
TEST(HardwareNodeTrustTest, AnOwnerSilentUntilItsFirstRequestRaisesNoTimeout) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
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
    PublishCommand(drive_pub, NeutralCommand(state, drive));
    if (now_us >= kFirstIntakeUs) {
      PublishCommand(intake_pub, NeutralCommand(state, roller));
    }
    state.sample_time_us += 5000;
    ASSERT_TRUE(rig.gateway.Deliver(state, now_us));
    EXPECT_EQ(TimedOutMask(node, now_us), 0u) << "at " << now_us;
  }
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
}

// Two actuator owners at the 2026 robot's periods: a 5 ms drivetrain and a
// 20 ms intake, each with a 50 ms owner timeout at the default 100 ms
// command timeout.
constexpr std::string_view kStartUpToml = R"(
[robot]
name = "start_up_robot"
period_us = 5000

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.motors.drive]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.intake]
period_us = 20000

[subsystems.intake.motors.roller]
type = "TalonFX"
bus = "rio"
can_id = 2
)";

// A node's first request may be refused and its next accepted: built on a
// State it drained before the link moved on (here, one older than the
// command timeout), then on the current one a period later. That is no
// owner timeout, however long after the link became ready the first came:
// the silence counts from the first received request, not from link-ready.
// REQ-OPS-20
TEST(HardwareNodeTrustTest, ARefusedFirstRequestThenAnAcceptedOneIsNoTimeout) {
  auto cfg = config::ParseRobotConfigString(kStartUpToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  ASSERT_EQ(OwnerTimeoutUs(5000, timeout_us), 50'000u);
  ASSERT_EQ(OwnerTimeoutUs(20'000, timeout_us), 50'000u);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  constexpr uint64_t kReadyUs = 1'000'000;
  // Each node's refused first request, three owner timeouts after the link
  // became ready, then its next tick's.
  constexpr uint64_t kDriveFirstUs = kReadyUs + 150'000;
  constexpr uint64_t kIntakeFirstUs = kReadyUs + 152'000;

  Acknowledge(rig, config_id, kReadyUs - 500);
  State state = TrustState(config_id, 11, 1, 1000);
  const State first = state;
  ASSERT_TRUE(rig.gateway.Deliver(state, kReadyUs));
  // A State every 5 ms, a Tick every millisecond.
  for (uint64_t now_us = kReadyUs + 1000; now_us <= kReadyUs + 400'000;
       now_us += 1000) {
    if (now_us == kDriveFirstUs) {
      PublishCommand(drive_pub, NeutralCommand(first, drive));
    } else if (now_us > kDriveFirstUs && (now_us - kDriveFirstUs) % 5000 == 0) {
      PublishCommand(drive_pub, NeutralCommand(state, drive));
    }
    if (now_us == kIntakeFirstUs) {
      PublishCommand(intake_pub, NeutralCommand(first, roller));
    } else if (now_us > kIntakeFirstUs &&
               (now_us - kIntakeFirstUs) % 20'000 == 0) {
      PublishCommand(intake_pub, NeutralCommand(state, roller));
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
TEST(HardwareNodeTrustTest, AnOwnerWhoseEveryRequestIsRefusedIsReported) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const std::vector<uint16_t>& drive = cfg.subsystems.at("drivetrain").motors;
  const std::vector<uint16_t>& roller = cfg.subsystems.at("intake").motors;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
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
      PublishCommand(drive_pub, NeutralCommand(state, drive));
      if (now_us >= first_us) {
        Command request = NeutralCommand(state, identity ? roller : drive);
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

// The alerts `status` raises, by name, in field order.
std::vector<std::string> Alerts(const bridge::BridgeStatus& status) {
  std::vector<std::string> active;
  if (status.alert_error_link_lost()) active.emplace_back("link_lost");
  if (status.alert_error_not_configured()) {
    active.emplace_back("not_configured");
  }
  if (status.alert_error_uncommissioned()) {
    active.emplace_back("uncommissioned");
  }
  if (status.alert_error_motor_fault()) active.emplace_back("motor_fault");
  if (status.alert_warning_owner_timed_out()) {
    active.emplace_back("owner_timed_out");
  }
  if (status.alert_warning_brownout()) active.emplace_back("brownout");
  if (status.alert_error_hardware_fault()) {
    active.emplace_back("hardware_fault");
  }
  if (status.alert_error_config_refused_enabled()) {
    active.emplace_back("config_refused_enabled");
  }
  if (status.alert_warning_can_bus_unread()) {
    active.emplace_back("can_bus_unread");
  }
  if (status.alert_error_protocol_mismatch()) {
    active.emplace_back("protocol_mismatch");
  }
  return active;
}

// Each /hw/status alert is raised while its condition holds and cleared in
// the first status after it stops, at the condition's own boundary; a
// controller transition, which times every owner out in the merge until its
// next request, raises none, and before the link is ready only the link and
// configuration alerts speak.
// REQ-OPS-20, REQ-OPS-37
TEST(HardwareNodeTrustTest, StatusAlertsFollowTheirConditions) {
  using Names = std::vector<std::string>;
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  const uint64_t owner_timeout_us = OwnerTimeoutUs(5000, timeout_us);
  ASSERT_LT(owner_timeout_us, timeout_us);

  // Not --sim, so the config's own commissioned (false) stands.
  const HardwareNode uncommissioned{cfg};
  EXPECT_FALSE(uncommissioned.Status(1000000).commissioned());
  EXPECT_EQ(Alerts(uncommissioned.Status(1000000)),
            (Names{"link_lost", "not_configured", "uncommissioned"}));

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  const uint64_t config_id = NodeConfigId(cfg);
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  // A request from `pub`'s subsystem built on the State of boot 11 at
  // `epoch` sampled at `observed_us`.
  const auto request = [&](ipc::Publisher<Packet>& pub, uint64_t epoch,
                           uint64_t observed_us) {
    Command command{};
    command.config_id = config_id;
    command.boot_id = 11;
    command.epoch = epoch;
    command.observed_time_us = observed_us;
    PublishCommand(pub, command);
  };
  const auto acknowledge = [&](uint64_t now_us) {
    ConfigAckPayload ack{};
    ack.config_id = config_id;
    std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
    ASSERT_EQ(EncodeConfigAck(ack, bytes), sizeof(ConfigAckPayload));
    gateway.Receive(protocol::FrameType::kHardwareConfigAck, now_us, bytes);
  };

  // Before the link: no State, no acknowledgement, no request.
  node.Tick(1000000);
  EXPECT_TRUE(node.Status(1000000).commissioned());
  EXPECT_EQ(Alerts(node.Status(1000000)),
            (Names{"link_lost", "not_configured"}));

  // The link up, the configuration acknowledged, both owners merged.
  acknowledge(1000500);
  request(drive_pub, 1, 1000);
  request(intake_pub, 1, 1000);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1001000));
  EXPECT_EQ(Alerts(node.Status(1001000)), Names{});

  // Both owners silent: the alert at their owner timeout's boundary.
  EXPECT_EQ(Alerts(node.Status(1001000 + owner_timeout_us)), Names{});
  EXPECT_EQ(Alerts(node.Status(1001000 + owner_timeout_us + 1)),
            Names{"owner_timed_out"});
  // One silent owner is enough; its next request clears it.
  request(drive_pub, 1, 60000);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 60000), 1060000));
  EXPECT_EQ(Alerts(node.Status(1060000)), Names{"owner_timed_out"});
  request(intake_pub, 1, 60000);
  node.Tick(1061000);
  EXPECT_EQ(Alerts(node.Status(1061000)), Names{});

  // A new epoch resets the merge, not the alert or timed_out_mask.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 62000), 1062000));
  ASSERT_TRUE(node.is_subsystem_timed_out("drivetrain"));
  EXPECT_EQ(Alerts(node.Status(1062000)), Names{});

  // No State for at least the command timeout, while both owners keep
  // publishing on the last one: the link alert alone, from its boundary.
  uint64_t now_us = 1062000;
  for (; now_us + 5000 <= 1062000 + timeout_us; now_us += 5000) {
    request(drive_pub, 2, 62000);
    request(intake_pub, 2, 62000);
    node.Tick(now_us + 5000);
  }
  EXPECT_EQ(Alerts(node.Status(1062000 + timeout_us - 1)), Names{});
  EXPECT_EQ(Alerts(node.Status(1062000 + timeout_us)), Names{"link_lost"});
  now_us = 1062000 + timeout_us + 2000;
  request(drive_pub, 2, 200000);
  request(intake_pub, 2, 200000);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 200000), now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});

  // A State reporting an invalid motor sample and a brownout, then one
  // reporting neither, then a brownout in a health sample that is not valid.
  State state = TrustState(config_id, 11, 2, 201000);
  state.motor_count = 1;
  state.motors[0].id = cfg.hardware.motors[0].id;
  state.motors[0].valid = false;
  state.health = {true, 6.5, true};
  now_us += 1000;
  request(drive_pub, 2, 201000);
  request(intake_pub, 2, 201000);
  ASSERT_TRUE(gateway.Deliver(state, now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), (Names{"motor_fault", "brownout"}));
  state.sample_time_us = 202000;
  state.motors[0].valid = true;
  state.health = {true, 12.5, false};
  now_us += 1000;
  request(drive_pub, 2, 202000);
  request(intake_pub, 2, 202000);
  ASSERT_TRUE(gateway.Deliver(state, now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});
  state.sample_time_us = 203000;
  state.health = {false, 0.0, true};
  now_us += 1000;
  request(drive_pub, 2, 203000);
  request(intake_pub, 2, 203000);
  ASSERT_TRUE(gateway.Deliver(state, now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});

  // A State whose CAN bus slot reads FAILED, one reporting another bus, then
  // that bus reading OK again.
  const auto can_bus = [&](uint64_t sample_time_us, uint8_t index,
                           CanBusReadState read_state) {
    state.sample_time_us = sample_time_us;
    state.health = {.valid = true,
                    .battery_v = 12.5,
                    .can_bus_count = 2,
                    .can_bus_index = index,
                    .can_bus = {.read_state = read_state}};
    now_us += 100;
    request(drive_pub, 2, sample_time_us);
    request(intake_pub, 2, sample_time_us);
    return gateway.Deliver(state, now_us);
  };
  ASSERT_TRUE(can_bus(203100, 1, CanBusReadState::kFailed));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"can_bus_unread"});
  ASSERT_TRUE(can_bus(203200, 0, CanBusReadState::kOk));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"can_bus_unread"});
  ASSERT_TRUE(can_bus(203300, 1, CanBusReadState::kOk));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});

  // The gateway names another configuration, then ours again, which only
  // its acknowledgement restores.
  now_us += 1000;
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id + 1, 11, 3, 204000), now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"not_configured"});
  now_us += 1000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 4, 205000), now_us));
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"not_configured"});
  acknowledge(now_us);
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});
}

// REQ-CONTRACT-04: a refused ConfigAck logs status and NUL-bounded reason to
// stderr once per distinct (status, reason) until a kOk ack clears it, so
// config-push retries do not spam stderr.
TEST(HardwareNodeTrustTest, LogsRefusedConfigAckOncePerDistinctReason) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;

  const auto send_ack = [&](ConfigAckStatus status, const char* reason,
                            std::size_t reason_bytes, uint64_t now_us) {
    ConfigAckPayload ack{};
    ack.config_id = config_id;
    ack.status = status;
    std::memcpy(ack.reason, reason, std::min(reason_bytes, sizeof(ack.reason)));
    std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
    ASSERT_EQ(EncodeConfigAck(ack, bytes), sizeof(ConfigAckPayload));
    gateway.Receive(protocol::FrameType::kHardwareConfigAck, now_us, bytes);
    node.Tick(now_us);
  };

  ::testing::internal::CaptureStderr();
  // First refusal (also full 64 bytes without NUL terminator).
  std::array<char, sizeof(ConfigAckPayload::reason)> full_reason{};
  full_reason.fill('X');
  send_ack(ConfigAckStatus::kBackendFailed, full_reason.data(),
           full_reason.size(), 1000);
  // Identical retry: must be deduplicated (not logged again).
  send_ack(ConfigAckStatus::kBackendFailed, full_reason.data(),
           full_reason.size(), 2000);
  // Different reason: logged once.
  const char other[] = "motor 3 offline";
  send_ack(ConfigAckStatus::kBackendFailed, other, sizeof(other) - 1, 3000);
  send_ack(ConfigAckStatus::kBackendFailed, other, sizeof(other) - 1, 4000);
  // kOk clears deduplication; a subsequent refusal with the same reason logs
  // again.
  Acknowledge(bridge, config_id, 5000);
  send_ack(ConfigAckStatus::kBackendFailed, other, sizeof(other) - 1, 6000);
  const std::string err = ::testing::internal::GetCapturedStderr();

  const std::string sixty_four_x(64, 'X');
  auto count_substr = [&](const std::string& needle) {
    std::size_t count = 0;
    for (auto pos = err.find(needle); pos != std::string::npos;
         pos = err.find(needle, pos + needle.size())) {
      ++count;
    }
    return count;
  };
  EXPECT_EQ(count_substr(sixty_four_x), 1u) << err;
  EXPECT_EQ(count_substr("motor 3 offline"), 2u) << err;
  EXPECT_NE(err.find("backend_failed"), std::string::npos) << err;
}

// A gateway sending States that do not decode sends them every tick: the
// bridge reports the first of a stretch with one stderr line, and none for
// the rest, until a State decodes; the next undecodable one is reported
// again.
// REQ-OPS-21
TEST(HardwareNodeTrustTest, ReportsAnUndecodableStateOncePerStretch) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  Bridge bridge{cfg};
  InProcessGateway& gateway = bridge.gateway;
  const std::array<uint8_t, 3> truncated{1, 2, 3};
  const auto lines = [](const std::string& text) {
    return std::count(text.begin(), text.end(), '\n');
  };

  ::testing::internal::CaptureStderr();
  for (uint64_t now_us = 1000; now_us <= 3000; now_us += 1000) {
    gateway.Receive(protocol::FrameType::kHardwareState, now_us, truncated);
  }
  const std::string stretch = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(lines(stretch), 1) << stretch;

  ASSERT_TRUE(gateway.Deliver(TrustState(NodeConfigId(cfg), 11, 1, 1000),
                              4000));  // its stderr is the gateway build's

  ::testing::internal::CaptureStderr();
  gateway.Receive(protocol::FrameType::kHardwareState, 5000, truncated);
  gateway.Receive(protocol::FrameType::kHardwareState, 6000, truncated);
  const std::string after = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(lines(after), 1) << after;
}

// REQ-SAFE-11: Driver Station packets arriving before any State (even with
// boot_id == 0) and duplicate timestamps within a boot are dropped; the first
// packet of a boot is admitted even at sample_time_us == 0.
TEST(HardwareNodeTrustTest, DropsDriverStationPacketsBeforeStateAndDuplicates) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Subscriber<talos::hardware::Packet> ds_sub{kDriverStationTopic};

  const auto send_ds = [&](uint64_t boot_id, uint64_t sample_time_us,
                           uint64_t now_us) -> bool {
    driver_station::DriverStationData data{};
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    data.mode_since_us = sample_time_us;
    data.fms.flags = driver_station::kDsAttached;
    std::array<uint8_t, driver_station::kMaxEncodedSize> payload{};
    const auto size = driver_station::Encode(data, payload);
    EXPECT_GT(size, 0u);
    gateway.Receive(protocol::FrameType::kDriverStation, now_us,
                    std::span<const uint8_t>{payload.data(), size});
    node.Tick(now_us);
    return ds_sub.read().has_value();
  };

  // Before any State arrives, boot_id == 0 must not match initial
  // last_boot_id_ == 0.
  EXPECT_FALSE(send_ds(0, 1000, 1000));
  EXPECT_EQ(node.driver_station_packets_received(), 0u);

  // After a State arrives, sample_time_us == 0 is admitted as first packet of
  // the boot, then duplicate timestamps are dropped.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 0xA1, 1, 1000), 1000000));
  EXPECT_TRUE(send_ds(0xA1, 0, 1001000));
  EXPECT_FALSE(send_ds(0xA1, 0, 1002000));
  EXPECT_TRUE(send_ds(0xA1, 1000, 1003000));
  EXPECT_FALSE(send_ds(0xA1, 1000, 1004000));
  EXPECT_TRUE(send_ds(0xA1, 2000, 1005000));
  EXPECT_EQ(node.driver_station_packets_received(), 3u);
}

// Guards REQ-OPS-20: when the gateway link goes stale (state_age_us >=
// command_timeout_us), timed_out_mask and alert_warning_owner_timed_out must
// not raise (link_lost explains the outage), and when fresh States of the same
// boot return, owner silence restarts from the return so owners get a full
// owner-timeout window to react before raising an alert.
// REQ-OPS-20
TEST(HardwareNodeTrustTest,
     OwnerTimeoutDoesNotRaiseWhileStateIsStaleOrOnLinkReturn) {
  using Names = std::vector<std::string>;
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  const uint64_t owner_timeout_us = OwnerTimeoutUs(5000, timeout_us);
  ASSERT_LT(owner_timeout_us, timeout_us);

  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  const auto publish_both = [&](uint64_t observed_us) {
    Command cmd{};
    cmd.config_id = config_id;
    cmd.boot_id = 11;
    cmd.epoch = 1;
    cmd.observed_time_us = observed_us;
    PublishCommand(drive_pub, cmd);
    PublishCommand(intake_pub, cmd);
  };

  constexpr uint64_t kStartUs = 1'000'000;
  Acknowledge(rig, config_id, kStartUs - 500);
  publish_both(1000);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), kStartUs));
  EXPECT_EQ(TimedOutMask(node, kStartUs), 0u);

  // Owners keep publishing while State is still fresh (within owner_timeout_us
  // each step, ending at kStartUs + timeout_us - 10'000).
  publish_both(1000);
  node.Tick(kStartUs + (owner_timeout_us - 5'000));
  const uint64_t last_req_us = kStartUs + timeout_us - 10'000;
  publish_both(1000);
  node.Tick(last_req_us);
  EXPECT_EQ(TimedOutMask(node, last_req_us), 0u);
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);

  // No new State arrives and owners stop publishing once the link drops.
  // At state_age_us == timeout_us and beyond (including well past
  // last_req_us + owner_timeout_us), State is stale: timed_out_mask and
  // alert_warning_owner_timed_out must stay clear, and Tick must not record
  // owner-timeout episodes.
  const uint64_t stale_edge_us = kStartUs + timeout_us;
  const uint64_t long_outage_us = last_req_us + (3 * owner_timeout_us);
  ASSERT_GT(long_outage_us, stale_edge_us);
  node.Tick(stale_edge_us);
  EXPECT_EQ(TimedOutMask(node, stale_edge_us), 0u);
  node.Tick(long_outage_us);
  EXPECT_EQ(TimedOutMask(node, long_outage_us), 0u);
  EXPECT_EQ(Alerts(node.Status(long_outage_us)), Names{"link_lost"});
  EXPECT_EQ(node.owner_timeouts("drivetrain"), 0u);
  EXPECT_EQ(node.owner_timeouts("intake"), 0u);

  // Same-boot State returns after the outage: silence restarts from recovery,
  // so no immediate owner_timed_out fires on the recovery tick; it fires only
  // if owners stay silent past owner_timeout_us while States stay fresh.
  const uint64_t recover_us = long_outage_us + 10'000;
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, 11, 1, 500000), recover_us));
  EXPECT_EQ(TimedOutMask(node, recover_us), 0u);
  EXPECT_EQ(Alerts(node.Status(recover_us)), Names{});
  EXPECT_EQ(TimedOutMask(node, recover_us + owner_timeout_us), 0u);
  // Keep State fresh through owner_timeout_us + 1 so silence IS reported when
  // an owner really stays quiet on a healthy link.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 550000),
                              recover_us + owner_timeout_us));
  EXPECT_EQ(TimedOutMask(node, recover_us + owner_timeout_us + 1), 0b11u);
}

// REQ-OPS-20: alert_error_hardware_fault is active only while
// State is fresh, configured is true, and kHardwareFault is set;
// alert_error_config_refused_enabled is active only while State is fresh,
// configured is false, and the gateway refused configuration because the robot
// is enabled, clearing on kOk, a new boot, another refusal reason, or a stale
// link.
TEST(HardwareNodeTrustTest,
     HardwareFaultAndConfigRefusedEnabledAlertsActivateAndClear) {
  using Names = std::vector<std::string>;
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;

  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;

  const auto send_ack = [&](ConfigAckStatus status, std::string_view reason,
                            uint64_t now_us) {
    ConfigAckPayload ack{};
    ack.config_id = config_id;
    ack.status = status;
    std::memcpy(ack.reason, reason.data(),
                std::min(reason.size(), sizeof(ack.reason)));
    std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
    ASSERT_EQ(EncodeConfigAck(ack, bytes), sizeof(ConfigAckPayload));
    gateway.Receive(protocol::FrameType::kHardwareConfigAck, now_us, bytes);
    node.Tick(now_us);
  };

  uint64_t now_us = 1'000'000;
  // 1. Fresh State, unconfigured: a generic backend failure does NOT raise
  // config_refused_enabled.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id + 1, 11, 1, 1000), now_us));
  send_ack(ConfigAckStatus::kBackendFailed, "motor 1 offline", now_us + 1000);
  now_us += 1000;
  EXPECT_FALSE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"not_configured"});

  // 2. Enabled refusal raises alert_error_config_refused_enabled alongside
  // not_configured.
  now_us += 1000;
  send_ack(ConfigAckStatus::kBackendFailed,
           "disable to accept the new configuration", now_us);
  EXPECT_TRUE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_EQ(Alerts(node.Status(now_us)),
            (Names{"not_configured", "config_refused_enabled"}));

  // 3. Stale link clears alert_error_config_refused_enabled (and link return
  // does not resurrect the pre-outage refusal).
  const uint64_t stale_us = 1'000'000 + timeout_us;
  EXPECT_FALSE(node.Status(stale_us).alert_error_config_refused_enabled());
  now_us = stale_us + 5000;
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id + 1, 11, 1, 200000), now_us));
  EXPECT_FALSE(node.Status(now_us).alert_error_config_refused_enabled());

  // 4. Re-raise on same boot, then a new boot clears it.
  now_us += 1000;
  send_ack(ConfigAckStatus::kBackendFailed,
           "disable to accept the new configuration", now_us);
  ASSERT_TRUE(node.Status(now_us).alert_error_config_refused_enabled());
  now_us += 1000;
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id + 1, 12, 1, 1000)), now_us));
  EXPECT_FALSE(node.Status(now_us).alert_error_config_refused_enabled());

  // 5. Re-raise on boot 12, then kOk clears it; hardware_fault does not raise
  // while unconfigured even if State carries kHardwareFault.
  now_us += 1000;
  State faulted = TrustState(config_id + 1, 12, 1, 2000);
  faulted.flags |= kHardwareFault;
  ASSERT_TRUE(gateway.Deliver(faulted, now_us));
  send_ack(ConfigAckStatus::kBackendFailed,
           "disable to accept the new configuration", now_us + 1000);
  now_us += 1000;
  EXPECT_TRUE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_FALSE(node.Status(now_us).alert_error_hardware_fault());

  // 6. Configure and deliver fresh configured State with kHardwareFault:
  // config_refused_enabled clears, hardware_fault activates.
  now_us += 1000;
  Acknowledge(rig, config_id, now_us);
  State configured_fault = TrustState(config_id, 12, 2, 3000);
  configured_fault.flags |= kHardwareFault;
  ASSERT_TRUE(gateway.Deliver(configured_fault, now_us + 1000));
  now_us += 1000;
  EXPECT_FALSE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_TRUE(node.Status(now_us).alert_error_hardware_fault());
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"hardware_fault"});

  // 7. Stale link clears alert_error_hardware_fault.
  EXPECT_FALSE(node.Status(now_us + timeout_us).alert_error_hardware_fault());

  // 8. Fresh healthy State clears alert_error_hardware_fault cleanly.
  now_us += 5000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 12, 2, 8000), now_us));
  EXPECT_FALSE(node.Status(now_us).alert_error_hardware_fault());
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{});
}

// Guards REQ-OPS-20: at a fresh enable edge (epoch bump, before any request is
// accepted from a subsystem in the new epoch), an in-flight all-neutral request
// carrying the earlier nonzero epoch is still refused (never merges or
// refreshes silence), but does not increment identity_rejected_count. Any
// driving output, wrong device ownership, or stale-epoch neutral arriving after
// a new-epoch request was already accepted still increments
// identity_rejected_count.
TEST(
    HardwareNodeTrustTest,
    SupersededNeutralAtEnableEdgeIsRefusedWithoutIncrementingIdentityRejected) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint16_t beacon = cfg.hardware.digital_outputs[0].id;
  const uint16_t strip = cfg.hardware.pwm_outputs[0].id;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);

  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  constexpr uint64_t kStartUs = 1'000'000;
  Acknowledge(rig, config_id, kStartUs - 500);
  State disabled = TrustState(config_id, 11, 1, 1'000);
  disabled.flags = kConfigured;
  ASSERT_TRUE(gateway.Deliver(disabled, kStartUs));

  auto make_stale_neutral = [&]() {
    Command cmd{};
    cmd.config_id = config_id;
    cmd.boot_id = 11;
    cmd.epoch = 1;
    cmd.observed_time_us = 1'000;
    cmd.count = 1;
    cmd.motors[0] = {roller, Mode::kNeutral, 0, 0.0, 0.0};
    cmd.digital_output_count = 1;
    cmd.digital_outputs[0] = {beacon, false};
    cmd.pwm_output_count = 1;
    cmd.pwm_outputs[0] = {strip, PwmMode::kOff, 0.0};
    return cmd;
  };

  // Accept one neutral request while disabled in epoch 1 so intake is heard.
  PublishCommand(intake_pub, make_stale_neutral());
  node.Tick(kStartUs + 1'000);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.identity_rejected(), 0u);

  // Enable edge: gateway bumps epoch 1 -> 2.
  const uint64_t enable_us = kStartUs + 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 6'000), enable_us));
  ASSERT_TRUE(node.is_subsystem_timed_out("intake"));
  const uint64_t commands_before = node.commands_sent();

  // (i) All-neutral stale-epoch request racing the enable edge: refused
  // (never merges, no command sent, silence_from_us not refreshed), yet
  // identity_rejected_count stays 0.
  PublishCommand(intake_pub, make_stale_neutral());
  node.Tick(enable_us + 2'000);
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));
  EXPECT_EQ(node.commands_sent(), commands_before);
  EXPECT_EQ(node.identity_rejected(), 0u);
  EXPECT_EQ(node.Status(enable_us + 2'000).identity_rejected_count(), 0u);
  // Silence was NOT refreshed at enable_us + 2'000: it still expires at
  // enable_us + owner_timeout_us + 1.
  EXPECT_EQ(TimedOutMask(node, enable_us + owner_timeout_us), 0u);
  EXPECT_EQ(TimedOutMask(node, enable_us + owner_timeout_us + 1), 0b10u);

  // (ii) Driving stale-epoch requests (motor, DIO, PWM pulse) STILL increment
  // identity_rejected_count.
  Command driving_motor = make_stale_neutral();
  driving_motor.motors[0] = {roller, Mode::kVoltage, 0, 3.0, 0.0};
  PublishCommand(intake_pub, driving_motor);
  node.Tick(enable_us + 3'000);
  EXPECT_EQ(node.identity_rejected(), 1u);

  Command driving_dio = make_stale_neutral();
  driving_dio.digital_outputs[0] = {beacon, true};
  PublishCommand(intake_pub, driving_dio);
  node.Tick(enable_us + 4'000);
  EXPECT_EQ(node.identity_rejected(), 2u);

  Command driving_pwm = make_stale_neutral();
  driving_pwm.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.0};
  PublishCommand(intake_pub, driving_pwm);
  node.Tick(enable_us + 5'000);
  EXPECT_EQ(node.identity_rejected(), 3u);

  // (iii) Stale-epoch neutral request addressing another subsystem's device
  // STILL increments identity_rejected_count.
  Command wrong_owner = make_stale_neutral();
  wrong_owner.motors[0] = {drive, Mode::kNeutral, 0, 0.0, 0.0};
  PublishCommand(intake_pub, wrong_owner);
  node.Tick(enable_us + 6'000);
  EXPECT_EQ(node.identity_rejected(), 4u);
  EXPECT_EQ(node.ownership_rejected(), 0u);
  EXPECT_TRUE(node.is_subsystem_timed_out("intake"));

  // (iv) Once a new-epoch request is accepted, a subsequent stale-epoch
  // all-neutral request STILL increments identity_rejected_count.
  Command epoch2_ok = make_stale_neutral();
  epoch2_ok.epoch = 2;
  epoch2_ok.observed_time_us = 6'000;
  PublishCommand(intake_pub, epoch2_ok);
  node.Tick(enable_us + 7'000);
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_EQ(node.identity_rejected(), 4u);

  PublishCommand(intake_pub, make_stale_neutral());
  node.Tick(enable_us + 8'000);
  EXPECT_EQ(node.identity_rejected(), 5u);
  EXPECT_EQ(node.Status(enable_us + 8'000).identity_rejected_count(), 5u);
}

// A malformed State carrying boot_id == 0 must be dropped before entering the
// clock estimator or incrementing states_received_: otherwise BootHistory would
// retire the active gateway boot (locking out all subsequent valid States) or
// leave state_accepted_ true with last_boot_id_ == 0 and bogus state_age_us.
// REQ-SAFE-11, REQ-OPS-20
TEST(HardwareNodeTrustTest,
     ZeroBootIdStateIsDroppedWithoutPoisoningActiveBootOrStateAge) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Subscriber<Packet> state_sub{
      kStateTopic,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};

  // 1. Before any valid boot, a boot_id == 0 State is dropped whole: no state
  // received, no link ready, state_age_us stays 0 (never now_us).
  constexpr uint64_t kStartUs = 1'000'000;
  EXPECT_FALSE(gateway.Deliver(TrustState(config_id, /*boot_id=*/0, 1, 1'000),
                               kStartUs));
  EXPECT_EQ(node.states_received(), 0u);
  EXPECT_EQ(node.clock().boot_id(), 0u);
  EXPECT_FALSE(state_sub.read().has_value());
  const auto status_before = node.Status(kStartUs + 50'000);
  EXPECT_TRUE(status_before.alert_error_link_lost());
  EXPECT_EQ(status_before.state_age_us(), 0u);

  // 2. Once boot 11 is active, a stray boot_id == 0 State must not retire boot
  // 11: later States from boot 11 must still be accepted and published.
  const uint64_t boot11_t1 = kStartUs + 60'000;
  Acknowledge(rig, config_id, boot11_t1 - 500);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 2'000), boot11_t1));
  ASSERT_EQ(node.states_received(), 1u);
  ASSERT_EQ(node.clock().boot_id(), 11u);
  ASSERT_TRUE(state_sub.read().has_value());

  EXPECT_FALSE(gateway.Deliver(TrustState(config_id, /*boot_id=*/0, 1, 3'000),
                               boot11_t1 + 5'000));
  EXPECT_EQ(node.states_received(), 1u);
  EXPECT_EQ(node.clock().boot_id(), 11u);
  EXPECT_FALSE(state_sub.read().has_value());

  const uint64_t boot11_t2 = boot11_t1 + 10'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 12'000), boot11_t2));
  EXPECT_EQ(node.states_received(), 2u);
  EXPECT_EQ(node.clock().boot_id(), 11u);
  const auto published = state_sub.read();
  ASSERT_TRUE(published.has_value());
  State decoded{};
  ASSERT_TRUE(Decode(published->bytes(), decoded));
  EXPECT_EQ(decoded.boot_id, 11u);
  EXPECT_EQ(decoded.sample_time_us, 12'000u);
}

// While the gateway is running a different configuration (for example, a
// persisted configuration refused-while-enabled), requests stamped with the
// bridge's own config_id must not pass HasRequestIdentity or
// IsSupersededNeutral and must not be merged or transmitted to the gateway.
// REQ-SAFE-17, REQ-SAFE-21, REQ-CONTRACT-05
TEST(HardwareNodeTrustTest, RequestsRejectedWhileGatewayRunsDifferentConfig) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t drive = cfg.hardware.motors[0].id;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};

  constexpr uint64_t kStartUs = 1'000'000;
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id + 1, 11, 2, 2'000), kStartUs));
  const uint64_t commands_before = node.commands_sent();

  // Request carries bridge's config_id + gateway's boot/epoch, but gateway is
  // actually running config_id + 1: must be rejected and not transmitted.
  Command mismatched{};
  mismatched.config_id = config_id;
  mismatched.boot_id = 11;
  mismatched.epoch = 2;
  mismatched.observed_time_us = 2'000;
  mismatched.count = 1;
  mismatched.motors[0] = {drive, Mode::kVoltage, 0, 4.0, 0.0};
  PublishCommand(drive_pub, mismatched);
  node.Tick(kStartUs + 1'000);
  EXPECT_EQ(node.identity_rejected(), 1u);
  EXPECT_EQ(node.commands_sent(), commands_before);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));

  // A superseded-epoch neutral while gateway runs a different config must also
  // count as identity_rejected_ (not excused by IsSupersededNeutral).
  Command neutral_old_epoch{};
  neutral_old_epoch.config_id = config_id;
  neutral_old_epoch.boot_id = 11;
  neutral_old_epoch.epoch = 1;
  neutral_old_epoch.observed_time_us = 2'000;
  neutral_old_epoch.count = 1;
  neutral_old_epoch.motors[0] = {drive, Mode::kNeutral, 0, 0.0, 0.0};
  PublishCommand(drive_pub, neutral_old_epoch);
  node.Tick(kStartUs + 2'000);
  EXPECT_EQ(node.identity_rejected(), 2u);
  EXPECT_EQ(node.commands_sent(), commands_before);

  // Once the gateway runs the matching config, a matching request merges.
  Acknowledge(rig, config_id, kStartUs + 4'000);
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, 11, 3, 7'000), kStartUs + 5'000));
  mismatched.epoch = 3;
  mismatched.observed_time_us = 7'000;
  PublishCommand(drive_pub, mismatched);
  node.Tick(kStartUs + 6'000);
  EXPECT_EQ(node.identity_rejected(), 2u);
  EXPECT_EQ(node.commands_sent(), commands_before + 1);
  EXPECT_FALSE(node.is_subsystem_timed_out("drivetrain"));
}

// Neutralizing a motor via omission, owner timeout, controller transition
// (InvalidateRequests), or SendShutdownNeutral must clear motor.slot to 0 so
// no stale non-zero closed-loop slot leaks into neutral commands.
// REQ-SAFE-01, REQ-RT-13
TEST(HardwareNodeTrustTest, NeutralizationClearsStaleMotorSlot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint16_t drive = cfg.hardware.motors[0].id;
  const uint16_t roller = cfg.hardware.motors[1].id;
  const uint64_t owner_timeout_us =
      OwnerTimeoutUs(5000, cfg.hardware.command_timeout_us);
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  uint64_t now_us = 1'000'000;
  Acknowledge(rig, config_id, now_us - 500);
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1'000), now_us));

  auto send_motor = [&](ipc::Publisher<Packet>& pub, uint16_t id, uint8_t slot,
                        uint64_t epoch, uint64_t obs_us) {
    Command cmd{};
    cmd.config_id = config_id;
    cmd.boot_id = 11;
    cmd.epoch = epoch;
    cmd.observed_time_us = obs_us;
    cmd.count = 1;
    cmd.motors[0] = {id, Mode::kVelocity, slot, 5.0, 0.5};
    PublishCommand(pub, cmd);
  };

  // Drive both motors on non-zero slots.
  send_motor(drive_pub, drive, /*slot=*/2, 1, 1'000);
  send_motor(intake_pub, roller, /*slot=*/1, 1, 1'000);
  now_us += 1'000;
  node.Tick(now_us);
  ASSERT_EQ(node.current_command().motors[0].slot, 2u);
  ASSERT_EQ(node.current_command().motors[1].slot, 1u);

  // (a) Omission neutralization clears drivetrain's slot to 0.
  Command omit_drive{};
  omit_drive.config_id = config_id;
  omit_drive.boot_id = 11;
  omit_drive.epoch = 1;
  omit_drive.observed_time_us = 1'000;
  omit_drive.count = 0;
  PublishCommand(drive_pub, omit_drive);
  now_us += 1'000;
  node.Tick(now_us);
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(node.current_command().motors[0].slot, 0u);

  // (b) Owner timeout clears intake's slot to 0.
  now_us += owner_timeout_us + 1;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 2'000), now_us));
  node.Tick(now_us);
  EXPECT_EQ(node.current_command().motors[1].mode, Mode::kNeutral);
  EXPECT_EQ(node.current_command().motors[1].slot, 0u);

  // (c) Controller transition (InvalidateRequests -> NeutralizeAll) clears
  // non-zero slot to 0.
  send_motor(drive_pub, drive, /*slot=*/2, 1, 2'000);
  now_us += 1'000;
  node.Tick(now_us);
  ASSERT_EQ(node.current_command().motors[0].slot, 2u);
  now_us += 1'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 4'000), now_us));
  EXPECT_EQ(node.current_command().motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(node.current_command().motors[0].slot, 0u);

  // (d) SendShutdownNeutral transmits canonical neutral with slot == 0.
  send_motor(drive_pub, drive, /*slot=*/2, 2, 4'000);
  now_us += 1'000;
  node.Tick(now_us);
  ASSERT_EQ(node.current_command().motors[0].slot, 2u);
  (void)gateway.TakeSent();
  ASSERT_TRUE(node.SendShutdownNeutral(now_us + 500));
  const auto frames = gateway.TakeSent();
  ASSERT_EQ(frames.size(), 1u);
  ASSERT_EQ(frames[0].type, protocol::FrameType::kHardwareCommand);
  Command shutdown{};
  ASSERT_TRUE(Decode(frames[0].payload, shutdown));
  EXPECT_EQ(shutdown.motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(shutdown.motors[0].slot, 0u);
  EXPECT_DOUBLE_EQ(shutdown.motors[0].demand, 0.0);
  EXPECT_DOUBLE_EQ(shutdown.motors[0].feedforward_v, 0.0);
}

// Backward clock readings must not underflow elapsed-time guards into spurious
// status publications or config pushes, and deadlines near UINT64_MAX must
// saturate rather than wrap into the past.
// REQ-RT-20, REQ-OPS-20
TEST(HardwareNodeTrustTest, NextDutyAndPassGuardBackwardAndNearMaxClocks) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Subscriber<bridge::BridgeStatus> status_sub{
      bridge::topics::kStatus,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};

  // Tick at 10 s, establishing last_status_us_, last_probe_send_us_, and
  // last_push_time_us_ (via mismatched-config State).
  constexpr uint64_t kTenSec = 10'000'000;
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id + 1, 11, 1, 1'000), kTenSec));
  node.Tick(kTenSec);
  ASSERT_TRUE(status_sub.read().has_value());

  // A backward clock reading (5 s < 10 s) must not underflow and publish
  // another /hw/status immediately.
  node.Tick(5'000'000);
  EXPECT_FALSE(status_sub.read().has_value());

  // Near UINT64_MAX: NextDutyUs and Pass must saturate without wrapping below
  // now_us.
  constexpr uint64_t kNearMax = std::numeric_limits<uint64_t>::max() - 500;
  const uint64_t duty = node.NextDutyUs(kNearMax);
  EXPECT_GE(duty, kNearMax);
  const HardwareNode::Wait wait = node.Pass(kNearMax);
  EXPECT_GE(wait.until_us, kNearMax);
}

// At state_age_us == command_timeout_us, StateFresh() becomes false (clearing
// freshness-gated alerts like hardware_fault and disabling link_ready_);
// alert_error_link_lost must flip true at that exact same boundary so there is
// no 1 us window where the link is stale yet link_lost is still false.
// REQ-OPS-20
TEST(HardwareNodeTrustTest, LinkLostAlertMatchesStateFreshBoundary) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  const uint64_t timeout_us = cfg.hardware.command_timeout_us;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;

  constexpr uint64_t kStartUs = 1'000'000;
  Acknowledge(rig, config_id, kStartUs - 500);
  State faulted = TrustState(config_id, 11, 1, 1'000);
  faulted.flags |= kHardwareFault;
  ASSERT_TRUE(gateway.Deliver(faulted, kStartUs));

  const auto fresh = node.Status(kStartUs + timeout_us - 1);
  EXPECT_FALSE(fresh.alert_error_link_lost());
  EXPECT_TRUE(fresh.alert_error_hardware_fault());

  const auto exact = node.Status(kStartUs + timeout_us);
  EXPECT_TRUE(exact.alert_error_link_lost());
  EXPECT_FALSE(exact.alert_error_hardware_fault());
}

// When ConfigAck(kOk) precedes the first State of the session and that State
// already carries our config_id, the bridge stays configured and must not push
// the configuration redundantly. A subsequent boot change, a mismatched first
// State, or an unacknowledged first State still pushes immediately.
// REQ-CONTRACT-04
TEST(HardwareNodeTrustTest, ConfigAckBeforeFirstStateSuppressesRedundantPush) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  constexpr uint64_t kStartUs = 1'000'000;

  // 1. ConfigAck(kOk) before first State matching config_id: no redundant push,
  // then a real boot change (boot 11 -> 12) clears configured and pushes once.
  {
    Bridge rig{cfg};
    Acknowledge(rig, config_id, kStartUs - 500);
    ASSERT_TRUE(rig.node.is_configured());
    (void)rig.gateway.TakeSent();

    ASSERT_TRUE(
        rig.gateway.Deliver(TrustState(config_id, 11, 1, 1'000), kStartUs));
    EXPECT_TRUE(rig.node.is_configured());
    EXPECT_EQ(ConfigPushes(rig.gateway.TakeSent()), 0u);

    ASSERT_TRUE(rig.gateway.Deliver(
        Answering(rig.node, TrustState(config_id, 12, 1, 1'000)),
        kStartUs + 1'000));
    EXPECT_FALSE(rig.node.is_configured());
    EXPECT_EQ(ConfigPushes(rig.gateway.TakeSent()), 1u);
  }

  // 2. ConfigAck(kOk) before first State naming another config_id: clears
  // configured and pushes immediately.
  {
    Bridge rig{cfg};
    Acknowledge(rig, config_id, kStartUs - 500);
    (void)rig.gateway.TakeSent();

    ASSERT_TRUE(
        rig.gateway.Deliver(TrustState(config_id + 1, 11, 1, 1'000), kStartUs));
    EXPECT_FALSE(rig.node.is_configured());
    EXPECT_EQ(ConfigPushes(rig.gateway.TakeSent()), 1u);
  }

  // 3. No prior ConfigAck: first State matching config_id still pushes once.
  {
    Bridge rig{cfg};
    (void)rig.gateway.TakeSent();

    ASSERT_TRUE(
        rig.gateway.Deliver(TrustState(config_id, 11, 1, 1'000), kStartUs));
    EXPECT_FALSE(rig.node.is_configured());
    EXPECT_EQ(ConfigPushes(rig.gateway.TakeSent()), 1u);
  }
}

// A corrupt Driver Station packet with a far-future sample_time_us or
// mode_since_us must be dropped without latching last_ds_sample_time_us_ (or
// wedging downstream DriverStationLink::OnPacket), while normal packets,
// post-outage packets, and live packets right after a delayed post-outage State
// are still forwarded.
// REQ-SAFE-11, REQ-RT-27
TEST(HardwareNodeTrustTest,
     FarFutureDriverStationTimestampIsDroppedWithoutLockingOutBoot) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint64_t config_id = NodeConfigId(cfg);
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Subscriber<talos::hardware::Packet> ds_sub{kDriverStationTopic};

  const auto send_ds = [&](uint64_t boot_id, uint64_t sample_time_us,
                           uint64_t mode_since_us, uint64_t now_us) -> bool {
    driver_station::DriverStationData data{};
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    data.mode_since_us = mode_since_us;
    data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                     driver_station::kTeleop;
    std::array<uint8_t, driver_station::kMaxEncodedSize> payload{};
    const auto size = driver_station::Encode(data, payload);
    EXPECT_GT(size, 0u);
    gateway.Receive(protocol::FrameType::kDriverStation, now_us,
                    std::span<const uint8_t>{payload.data(), size});
    node.Tick(now_us);
    return ds_sub.read().has_value();
  };

  constexpr uint64_t kBoot = 11;
  constexpr uint64_t kInitialSampleUs = 10'000;
  constexpr uint64_t kInitialReceiptUs = 1'000'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, kBoot, 1, kInitialSampleUs),
                              kInitialReceiptUs));
  ASSERT_TRUE(send_ds(kBoot, kInitialSampleUs, kInitialSampleUs,
                      kInitialReceiptUs + 1'000));
  ASSERT_EQ(node.driver_station_packets_received(), 1u);

  // The newest timestamp forwarded at bridge time `now_us`, while the only
  // State is the prompt first one: its sample time plus the bridge time
  // elapsed since its receipt, 2000 ppm of that, and the 1 s margin; the
  // bound itself forwards.
  constexpr auto max_valid_us = [](uint64_t now_us) {
    const uint64_t elapsed_us = now_us - kInitialReceiptUs;
    return kInitialSampleUs + elapsed_us +
           elapsed_us / ClockOffsetEstimator::kMaxClockDriftDivisor +
           ClockOffsetEstimator::kMaxSampleJumpMarginUs;
  };
  // At receipt + 2 ms, any timestamp past elapsed + drift + 1 s margin is
  // dropped without updating last_ds_sample_time_us_.
  constexpr uint64_t kCheckReceiptUs = kInitialReceiptUs + 2'000;
  constexpr uint64_t kMaxValidUs = max_valid_us(kCheckReceiptUs);
  constexpr uint64_t kMaxU64 = std::numeric_limits<uint64_t>::max();
  EXPECT_FALSE(send_ds(kBoot, kMaxU64, kInitialSampleUs, kCheckReceiptUs));
  EXPECT_FALSE(send_ds(kBoot, kInitialSampleUs + 60'000'000, kInitialSampleUs,
                       kCheckReceiptUs));
  EXPECT_FALSE(
      send_ds(kBoot, kMaxValidUs + 1, kInitialSampleUs, kCheckReceiptUs));
  EXPECT_FALSE(send_ds(kBoot, 30'000, kMaxU64, kCheckReceiptUs));
  EXPECT_FALSE(send_ds(kBoot, 30'000, kMaxValidUs + 1, kCheckReceiptUs));
  EXPECT_EQ(node.driver_station_packets_received(), 1u);

  // A normal packet at the exact same sample_time_us as the rejected
  // mode_since_us packets still forwards, proving last_ds_sample_time_us_ was
  // not latched.
  EXPECT_TRUE(
      send_ds(kBoot, 30'000, kInitialSampleUs, kInitialReceiptUs + 3'000));
  EXPECT_EQ(node.driver_station_packets_received(), 2u);

  // Both timestamps exactly at the bound forward.
  constexpr uint64_t kBoundReceiptUs = kInitialReceiptUs + 4'000;
  constexpr uint64_t kBoundUs = max_valid_us(kBoundReceiptUs);
  EXPECT_TRUE(send_ds(kBoot, kBoundUs, kBoundUs, kBoundReceiptUs));
  EXPECT_EQ(node.driver_station_packets_received(), 3u);

  // After a 10 s outage, a live Driver Station packet arriving before any new
  // State is within elapsed bridge time + drift + margin and forwards.
  constexpr uint64_t kOutageUs = 10'000'000;
  EXPECT_TRUE(send_ds(kBoot, kInitialSampleUs + kOutageUs,
                      kInitialSampleUs + kOutageUs,
                      kInitialReceiptUs + kOutageUs));
  EXPECT_EQ(node.driver_station_packets_received(), 4u);

  // A delayed buffered State from before the outage arrives, followed 1 ms
  // later by a live Driver Station packet: accounting for the delayed State's
  // lag against clock_.offset_us() keeps the live packet flowing while still
  // rejecting a corrupt far-future packet.
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, kBoot, 1, kInitialSampleUs + 5'000),
                      kInitialReceiptUs + kOutageUs + 1'000));
  EXPECT_TRUE(send_ds(kBoot, kInitialSampleUs + kOutageUs + 20'000,
                      kInitialSampleUs + kOutageUs,
                      kInitialReceiptUs + kOutageUs + 2'000));
  EXPECT_EQ(node.driver_station_packets_received(), 5u);
  EXPECT_FALSE(send_ds(kBoot, kInitialSampleUs + kOutageUs + 60'020'000,
                       kInitialSampleUs + kOutageUs,
                       kInitialReceiptUs + kOutageUs + 3'000));
  EXPECT_EQ(node.driver_station_packets_received(), 5u);
}

// hardware_node CLI numeric flags (--duration-s, --log-max-bytes, --session-id)
// must parse the entire string strictly as a non-negative integer, rejecting
// negative values, trailing garbage, whitespace, leading '+', empty strings,
// and overflow with a clean nonzero exit; string value flags (--config,
// --remote, --local-address, --log) must also reject empty values rather than
// silently falling back or disabling recording.
// REQ-CONTRACT-17
TEST(HardwareNodeTrustTest, CliRejectsMalformedAndNegativeNumericFlags) {
  const std::filesystem::path config_path =
      std::filesystem::path{::testing::TempDir()} /
      ("bridge_cli_test_" + std::to_string(::getpid()) + ".toml");
  {
    std::ofstream out(config_path);
    ASSERT_TRUE(out.is_open());
    out << kTrustToml;
  }

  const auto run_cli = [](std::vector<std::string> args) {
    std::vector<char*> argv;
    argv.reserve(args.size() + 1);
    for (auto& arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    const int rc =
        RunHardwareNodeMain(static_cast<int>(args.size()), argv.data());
    const std::string out = ::testing::internal::GetCapturedStdout();
    const std::string err = ::testing::internal::GetCapturedStderr();
    return std::tuple<int, std::string, std::string>{rc, out, err};
  };

  // Positive controls: valid non-negative integers and non-empty string flags
  // succeed under --describe.
  {
    const auto [rc, out, err] = run_cli(
        {"hardware_node", "--config", config_path.string(), "--describe",
         "--duration-s", "0", "--log-max-bytes", "0", "--session-id", "0"});
    EXPECT_EQ(rc, 0) << err;
    EXPECT_NE(out.find("\"describe_version\""), std::string::npos) << out;
  }
  {
    const auto [rc, out, err] = run_cli(
        {"hardware_node", "--config", config_path.string(), "--describe",
         "--remote", "127.0.0.1", "--local-address", "127.0.0.1", "--log",
         "unused.tlog", "--duration-s", "30", "--log-max-bytes", "1048576",
         "--session-id", "18446744073709551615"});
    EXPECT_EQ(rc, 0) << err;
    EXPECT_NE(out.find("\"describe_version\""), std::string::npos) << out;
  }

  struct BadCase {
    const char* flag;
    const char* value;
  };
  const BadCase bad_cases[] = {
      {"--config", ""},
      {"--remote", ""},
      {"--local-address", ""},
      {"--log", ""},
      {"--duration-s", "-5"},
      {"--duration-s", "-1"},
      {"--duration-s", "5abc"},
      {"--duration-s", ""},
      {"--duration-s", "+5"},
      {"--duration-s", " 5"},
      {"--duration-s", "5 "},
      {"--duration-s", "99999999999999999999"},
      {"--log-max-bytes", "-1"},
      {"--log-max-bytes", "100abc"},
      {"--log-max-bytes", ""},
      {"--log-max-bytes", "+10"},
      {"--log-max-bytes", " 10"},
      {"--log-max-bytes", "10 "},
      {"--log-max-bytes", "18446744073709551616"},
      {"--session-id", "-1"},
      {"--session-id", "42xyz"},
      {"--session-id", ""},
      {"--session-id", "+1"},
      {"--session-id", " 1"},
      {"--session-id", "1 "},
      {"--session-id", "18446744073709551616"},
  };
  for (const BadCase& tc : bad_cases) {
    SCOPED_TRACE(::testing::Message() << tc.flag << " '" << tc.value << "'");
    const auto [rc, out, err] =
        run_cli({"hardware_node", "--config", config_path.string(),
                 "--describe", tc.flag, tc.value});
    EXPECT_EQ(rc, 1);
    EXPECT_TRUE(out.empty()) << out;
    EXPECT_NE(err.find(tc.flag), std::string::npos) << err;
  }
  {
    const auto [rc, out, err] =
        run_cli({"hardware_node", "--config", "", "--describe"});
    EXPECT_EQ(rc, 1);
    EXPECT_TRUE(out.empty()) << out;
    EXPECT_NE(err.find("--config"), std::string::npos) << err;
  }

  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

}  // namespace
}  // namespace talos::hardware
