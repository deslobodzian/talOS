// The bridge's request trust at component tier (docs/TESTING.md §2): which
// requests merge (identity, age, ownership, transitions), what a request
// leaves out and what an owner timeout neutralizes, and which gateway frames
// reach the merge. Each HardwareNode is driven through an in-process gateway
// (in_process_gateway.h) on the synthetic clock Tick() takes: no socket, no
// wall clock. hardware_node_test.cc covers the UDP path into the same
// handler.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_fixture.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)

// REQ-SAFE-15
TEST_F(HardwareNodeTrustTest, LastSubsystemTimeoutSendsOneFreshNeutralFrame) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  Command request =
      MotorCmd(config_id, 11, 1, 1000, {roller, Mode::kVoltage, 0, 4.0, 1.0});
  request.digital_output_count = 1;
  request.digital_outputs[0] = {beacon, true};
  request.pwm_output_count = 1;
  request.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.7};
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
  EXPECT_EQ(neutral.pwm_outputs[0], (PwmRequest{.id = strip}));

  for (uint64_t now_us = 1052000; now_us <= 1152000; now_us += 1000) {
    node.Tick(now_us);
  }
  EXPECT_EQ(node.commands_sent(), 2u);
  EXPECT_TRUE(Commands(gateway.TakeSent()).empty());
}

// REQ-SAFE-03, REQ-SAFE-19: omitted DIO, PWM and motors go neutral. A PWM
// output its owner pulses at 0 (the 1.5 ms centre) merges as that pulse; once
// omitted it sends no pulse, not that pulse.
TEST_F(HardwareNodeTrustTest, LatestRequestNeutralizesOmittedOutputs) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  node.Tick(1000000);
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  Command request =
      MotorCmd(config_id, 0, 0, 0, {roller, Mode::kVoltage, 0, 4.0, 0.0});
  request.digital_output_count = 1;
  request.digital_outputs[0] = {beacon, true};
  request.pwm_output_count = 1;
  const PwmRequest centred{strip, PwmMode::kPulse, 0.0};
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
TEST_F(HardwareNodeTrustTest,
       RejectsRequestsForDevicesOwnedByAnotherSubsystem) {
  ASSERT_EQ(cfg.hardware.motors.size(), 2u);
  ASSERT_EQ(cfg.hardware.digital_outputs.size(), 1u);
  ASSERT_EQ(cfg.hardware.pwm_outputs.size(), 1u);
  ASSERT_TRUE(cfg.subsystems.at("drivetrain").motors.size() == 1u &&
              cfg.subsystems.at("drivetrain").motors[0] == drive);
  ASSERT_TRUE(cfg.subsystems.at("intake").motors.size() == 1u &&
              cfg.subsystems.at("intake").motors[0] == roller);

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));

  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};

  // An intake request that accidentally addresses the drivetrain motor: the
  // whole request is rejected, so neither the stray drive demand nor the
  // intake's own roller demand merges.
  Command cross =
      MotorCmd(config_id, 11, 1, 1000, {roller, Mode::kVelocity, 0, 30.0, 0.0});
  cross.count = 2;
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
  const Command drive_base =
      MotorCmd(config_id, 11, 1, 1000, {drive, Mode::kVelocity, 0, 15.0, 0.0});
  Command cross_do = drive_base;
  cross_do.digital_output_count = 1;
  cross_do.digital_outputs[0] = {beacon, true};
  PublishCommand(drive_pub, cross_do);
  node.Tick(1002000);

  EXPECT_EQ(node.ownership_rejected(), 2u);
  EXPECT_EQ(cmd1.motors[0].mode, Mode::kNeutral);
  EXPECT_FALSE(node.current_command().digital_outputs[0].value);

  Command cross_pwm = drive_base;
  cross_pwm.pwm_output_count = 1;
  cross_pwm.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.9};
  PublishCommand(drive_pub, cross_pwm);
  node.Tick(1003000);

  EXPECT_EQ(node.ownership_rejected(), 3u);
  EXPECT_EQ(node.current_command().pwm_outputs[0], (PwmRequest{.id = strip}));

  // Positive control: requests that stay inside their own ownership still
  // merge.
  Command intake_ok =
      MotorCmd(config_id, 11, 1, 1000, {roller, Mode::kVelocity, 0, 30.0, 0.0});
  intake_ok.digital_output_count = 1;
  intake_ok.digital_outputs[0] = {beacon, true};
  intake_ok.pwm_output_count = 1;
  intake_ok.pwm_outputs[0] = {strip, PwmMode::kPulse, 0.5};
  PublishCommand(intake_pub, intake_ok);
  PublishCommand(drive_pub, drive_base);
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
TEST_F(HardwareNodeTrustTest, FreshSubsystemCannotRefreshStaleSubsystem) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 5000), 1000000));

  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  const Command d =
      MotorCmd(config_id, 11, 1, 5000, {drive, Mode::kVelocity, 0, 15.0, 0.0});
  const Command r =
      MotorCmd(config_id, 11, 1, 5000, {roller, Mode::kVelocity, 0, 30.0, 0.0});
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

TEST_F(HardwareNodeTrustTest, RejectsWrongIdentityWordsEvenWithinBound) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 5000), 1000000));

  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  // Age zero (observed == last_sample): freshness passes, so each rejection
  // below proves the config/boot/epoch words are still exact-match, and a
  // future observation is still rejected.
  const Command base =
      MotorCmd(config_id, 11, 1, 5000, {roller, Mode::kVelocity, 0, 30.0, 0.0});
  const std::array<Command, 4> bad_cmds = {
      MotorCmd(config_id + 1, 11, 1, 5000, base.motors[0]),
      MotorCmd(config_id, 12, 1, 5000, base.motors[0]),
      MotorCmd(config_id, 11, 2, 5000, base.motors[0]),
      MotorCmd(config_id, 11, 1, 6000, base.motors[0]),
  };
  uint64_t now_us = 1001000;
  for (const Command& bad : bad_cmds) {
    PublishCommand(intake_pub, bad);
    node.Tick(now_us);
    now_us += 1000;
  }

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
TEST_F(HardwareNodeTrustTest,
       AdmitsARequestOnlyWhileItsStateIsYoungerThanTheTimeout) {
  ASSERT_LT(owner_timeout_us, timeout_us)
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
TEST_F(HardwareNodeTrustTest, RequiresFreshRequestsAfterControllerTransitions) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};

  const auto publish_valid = [&](uint64_t boot, uint64_t epoch,
                                 uint64_t observed, double drive_demand,
                                 double roller_demand) {
    PublishCommand(drive_pub,
                   MotorCmd(config_id, boot, epoch, observed,
                            {drive, Mode::kVelocity, 0, drive_demand, 0.0}));
    Command r = MotorCmd(config_id, boot, epoch, observed,
                         {roller, Mode::kVelocity, 0, roller_demand, 0.0});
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
TEST_F(HardwareNodeTrustTest, ReorderedAndRetiredBootStatesChangeNothing) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Subscriber<Packet> state_sub{kStateTopic};
  const auto drain_configs = [&] { return ConfigPushes(gateway.TakeSent()); };
  const auto publish = [&](uint64_t boot, uint64_t epoch, uint64_t observed,
                           double demand) {
    PublishCommand(drive_pub,
                   MotorCmd(config_id, boot, epoch, observed,
                            {drive, Mode::kVelocity, 0, demand, 0.0}));
    PublishCommand(intake_pub,
                   MotorCmd(config_id, boot, epoch, observed,
                            {roller, Mode::kVelocity, 0, demand, 0.0}));
  };

  // Boot 10 ran for a long time; boot 11 restarts the gateway clock low.
  ASSERT_TRUE(
      gateway.Deliver(TrustState(config_id, 10, 1, 900'000'000), 1000000));
  ASSERT_TRUE(gateway.Deliver(
      Answering(node, TrustState(config_id, 11, 2, 1000)), 1001000));
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 2, 2000), 1002000));
  // Configured, so nothing but a transition pushes the configuration again.
  Acknowledge(bridge, config_id, 1002000);
  ASSERT_TRUE(node.is_configured());
  publish(11, 2, 2000, 15.0);
  node.Tick(1002500);
  ASSERT_FALSE(node.is_subsystem_timed_out("drivetrain"));
  ASSERT_FALSE(node.is_subsystem_timed_out("intake"));
  ASSERT_DOUBLE_EQ(node.current_command().motors[0].demand, 15.0);
  Drain(state_sub);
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
TEST_F(HardwareNodeTrustTest,
       ForwardsDriverStationPacketsOnlyFromTheCurrentBoot) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Subscriber<Packet> ds_sub{kDriverStationTopic};
  const auto send = [&](uint64_t boot_id, uint64_t sample_time_us,
                        uint64_t now_us) -> std::optional<uint64_t> {
    const auto fwd = SendDsPacket(bridge, ds_sub, boot_id, sample_time_us,
                                  sample_time_us, now_us);
    return fwd ? std::optional<uint64_t>{fwd->boot_id} : std::nullopt;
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
    return SendDsPacket(bridge, ds_sub, boot, sample_us, sample_us, now_us)
        .has_value();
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
TEST_F(HardwareNodeTrustTest, OneStrayStateOfAnUnseenBootDoesNotCutOffTheBoot) {
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  uint64_t sample_us = 1000;
  ASSERT_TRUE(rig.Stream(3, sample_us));
  rig.Request(3, sample_us, 4.0);
  ASSERT_DOUBLE_EQ(rig.Demand(), 4.0);
  (void)rig.bridge.gateway.TakeSent();
  Drain(rig.state_sub);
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
TEST_F(HardwareNodeTrustTest, StraysDuringAnOutageDoNotRetireTheBoot) {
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
  Drain(rig.state_sub);
  rig.now_us += 5000;
  sample_us += 305'000;
  ASSERT_TRUE(rig.Stream(3, sample_us, /*answering=*/false));
  EXPECT_TRUE(rig.state_sub.read().has_value());
  EXPECT_FALSE(node.Status(rig.now_us).alert_error_link_lost());
  EXPECT_EQ(node.Status(rig.now_us).clock_resets_count(), 0u);

  // Boot 3 answers no probe for 500 ms: past the episode, its probes go out
  // kProbeRetryUs apart.
  const uint64_t episode_end_us = last_stray_us + timeout_us;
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
TEST_F(HardwareNodeTrustTest, ARebootIsEnteredOnTheFirstStateAnsweringAProbe) {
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
  Drain(rig.state_sub);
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
TEST_F(HardwareNodeTrustTest,
       AnEchoAnswersOnlyWhileItsProbeIsInsideTheTimeout) {
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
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
  Drain(rig.state_sub);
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
TEST_F(HardwareNodeTrustTest,
       AnEchoNoNewerThanTheOneThatEnteredTheBootIsRefused) {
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
  ASSERT_LT(rig.now_us + 2000 - p1, timeout_us);
  Drain(rig.state_sub);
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
TEST_F(HardwareNodeTrustTest,
       FirstBootEchoingRecentProbeCannotBeRetiredByReplayingIt) {
  auto deliver_echo = [&](BootRig& rig, uint64_t boot, uint64_t sample_us,
                          uint64_t echo_us) {
    State state = TrustState(rig.config_id, boot, 1, sample_us);
    state.clock_probe_time_us = echo_us;
    rig.now_us += 1000;
    EXPECT_TRUE(rig.bridge.gateway.Deliver(state, rig.now_us));
    return rig.state_sub.read().has_value();
  };
  {
    BootRig rig{cfg};
    HardwareNode& node = rig.bridge.node;
    // BootRig's constructor already ticked at now_us - 500, sending probe p1
    // before any gateway State arrived.
    const uint64_t p1 = node.last_probe_send_us();
    ASSERT_NE(p1, 0u);
    ASSERT_TRUE(deliver_echo(rig, 1, 1000, p1));
    ASSERT_EQ(node.clock().boot_id(), 1u);

    // Replaying p1 under an unseen boot_id must be rejected.
    EXPECT_FALSE(deliver_echo(rig, 2, 1000, p1));
    EXPECT_EQ(node.clock().boot_id(), 1u);

    // A newer probe sent after boot 1 allows a real reboot to enter.
    rig.now_us += 25'000;
    node.Tick(rig.now_us);
    const uint64_t p2 = node.last_probe_send_us();
    ASSERT_GT(p2, p1);
    EXPECT_TRUE(deliver_echo(rig, 2, 2000, p2));
    EXPECT_EQ(node.clock().boot_id(), 2u);
  }
  {
    BootRig rig{cfg};
    HardwareNode& node = rig.bridge.node;
    ASSERT_TRUE(deliver_echo(rig, 1, 1000, UINT64_MAX));
    ASSERT_EQ(node.clock().boot_id(), 1u);

    rig.now_us += 120'000;
    node.Tick(rig.now_us);
    const uint64_t p_valid = node.last_probe_send_us();
    ASSERT_NE(p_valid, 0u);
    EXPECT_TRUE(deliver_echo(rig, 2, 2000, p_valid));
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
TEST_F(HardwareNodeTrustTest,
       ARebootWhoseProbesAreLostIsEnteredOnceOneArrives) {
  BootRig rig{cfg};
  HardwareNode& node = rig.bridge.node;
  constexpr uint64_t kGatewayPeriodUs = 5000;
  uint64_t sample_us = 900'000'000;
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(rig.Stream(3, sample_us));
    rig.now_us += kGatewayPeriodUs;
    sample_us += kGatewayPeriodUs;
  }
  Drain(rig.state_sub);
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
TEST_F(HardwareNodeTrustTest,
       TimeoutNeutralizesOnlyTheSilentSubsystemsActuators) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  Acknowledge(bridge, config_id, 999'500);
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 11, 1, 1000), 1000000));

  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  const Command drive_ok =
      MotorCmd(config_id, 11, 1, 1000, {drive, Mode::kVelocity, 0, 15.0, 0.0});
  Command intake_ok =
      MotorCmd(config_id, 11, 1, 1000, {roller, Mode::kDutyCycle, 0, 0.4, 0.0});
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

}  // namespace
}  // namespace talos::hardware
