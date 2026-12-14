// /hw/status alerts, config-ack and decode-failure logging, Driver Station
// boundary checks, clock-limit guards, and CLI flag validation on HardwareNode
// through the in-process gateway on synthetic time (docs/TESTING.md §2, §9).

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_fixture.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/messages.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/process/test_support.h"

namespace talos::hardware {
int RunHardwareNodeMain(int argc, char** argv);

namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;

// The alerts `status` raises, by name, in field order.
std::vector<std::string> Alerts(const bridge::BridgeStatus& status) {
  std::vector<std::string> active;
  const std::pair<bool, const char*> flags[] = {
      {status.alert_error_link_lost(), "link_lost"},
      {status.alert_error_not_configured(), "not_configured"},
      {status.alert_error_uncommissioned(), "uncommissioned"},
      {status.alert_error_motor_fault(), "motor_fault"},
      {status.alert_warning_owner_timed_out(), "owner_timed_out"},
      {status.alert_warning_brownout(), "brownout"},
      {status.alert_error_hardware_fault(), "hardware_fault"},
      {status.alert_error_config_refused_enabled(), "config_refused_enabled"},
      {status.alert_warning_can_bus_unread(), "can_bus_unread"},
      {status.alert_error_protocol_mismatch(), "protocol_mismatch"},
  };
  for (const auto& [on, name] : flags) {
    if (on) active.emplace_back(name);
  }
  return active;
}

// Each /hw/status alert is raised while its condition holds and cleared in
// the first status after it stops, at the condition's own boundary; a
// controller transition, which times every owner out in the merge until its
// next request, raises none, and before the link is ready only the link and
// configuration alerts speak.
// REQ-OPS-20, REQ-OPS-37
TEST_F(HardwareNodeTrustTest, StatusAlertsFollowTheirConditions) {
  using Names = std::vector<std::string>;
  ASSERT_LT(owner_timeout_us, timeout_us);

  // Not --sim, so the config's own commissioned (false) stands.
  const HardwareNode uncommissioned{cfg};
  EXPECT_FALSE(uncommissioned.Status(1000000).commissioned());
  EXPECT_EQ(Alerts(uncommissioned.Status(1000000)),
            (Names{"link_lost", "not_configured", "uncommissioned"}));

  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};
  const auto request = [&](ipc::Publisher<Packet>& pub, uint64_t epoch,
                           uint64_t observed_us) {
    PublishCommand(pub, MakeCmd(config_id, 11, epoch, observed_us));
  };
  const auto acknowledge = [&](uint64_t now_us) {
    SendConfigAck(bridge, config_id, ConfigAckStatus::kOk, "", now_us,
                  /*tick=*/false);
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
  state.motors[0].id = drive;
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
TEST_F(HardwareNodeTrustTest, LogsRefusedConfigAckOncePerDistinctReason) {
  Bridge bridge{cfg};

  ::testing::internal::CaptureStderr();
  // First refusal (also full 64 bytes without NUL terminator).
  const std::string sixty_four_x(sizeof(ConfigAckPayload::reason), 'X');
  SendConfigAck(bridge, config_id, ConfigAckStatus::kBackendFailed,
                sixty_four_x, 1000);
  // Identical retry: must be deduplicated (not logged again).
  SendConfigAck(bridge, config_id, ConfigAckStatus::kBackendFailed,
                sixty_four_x, 2000);
  // Different reason: logged once.
  constexpr std::string_view kOther = "motor 3 offline";
  SendConfigAck(bridge, config_id, ConfigAckStatus::kBackendFailed, kOther,
                3000);
  SendConfigAck(bridge, config_id, ConfigAckStatus::kBackendFailed, kOther,
                4000);
  // kOk clears deduplication; a subsequent refusal with the same reason logs
  // again.
  Acknowledge(bridge, config_id, 5000);
  SendConfigAck(bridge, config_id, ConfigAckStatus::kBackendFailed, kOther,
                6000);
  const std::string err = ::testing::internal::GetCapturedStderr();

  auto count_substr = [&](std::string_view needle) {
    std::size_t count = 0;
    for (auto pos = err.find(needle); pos != std::string::npos;
         pos = err.find(needle, pos + needle.size())) {
      ++count;
    }
    return count;
  };
  EXPECT_EQ(count_substr(sixty_four_x), 1u) << err;
  EXPECT_EQ(count_substr(kOther), 2u) << err;
  EXPECT_NE(err.find("backend_failed"), std::string::npos) << err;
}

// A gateway sending States that do not decode sends them every tick: the
// bridge reports the first of a stretch with one stderr line, and none for
// the rest, until a State decodes; the next undecodable one is reported
// again.
// REQ-OPS-21
TEST_F(HardwareNodeTrustTest, ReportsAnUndecodableStateOncePerStretch) {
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

  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 11, 1, 1000),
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
TEST_F(HardwareNodeTrustTest,
       DropsDriverStationPacketsBeforeStateAndDuplicates) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  ipc::Subscriber<Packet> ds_sub{kDriverStationTopic};
  const auto send_ds = [&](uint64_t boot_id, uint64_t sample_time_us,
                           uint64_t now_us) {
    return SendDsPacket(bridge, ds_sub, boot_id, sample_time_us, sample_time_us,
                        now_us)
        .has_value();
  };

  // Before any State arrives, boot_id == 0 must not match initial
  // last_boot_id_ == 0.
  EXPECT_FALSE(send_ds(0, 1000, 1000));
  EXPECT_EQ(node.driver_station_packets_received(), 0u);

  // After a State arrives, sample_time_us == 0 is admitted as first packet of
  // the boot, then duplicate timestamps are dropped.
  ASSERT_TRUE(
      bridge.gateway.Deliver(TrustState(config_id, 0xA1, 1, 1000), 1000000));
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
TEST_F(HardwareNodeTrustTest,
       OwnerTimeoutDoesNotRaiseWhileStateIsStaleOrOnLinkReturn) {
  using Names = std::vector<std::string>;
  ASSERT_LT(owner_timeout_us, timeout_us);

  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;
  ipc::Publisher<Packet> drive_pub{RequestTopic("drivetrain")};
  ipc::Publisher<Packet> intake_pub{RequestTopic("intake")};

  const auto publish_both = [&](uint64_t observed_us) {
    const Command cmd = MakeCmd(config_id, 11, 1, observed_us);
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
TEST_F(HardwareNodeTrustTest,
       HardwareFaultAndConfigRefusedEnabledAlertsActivateAndClear) {
  using Names = std::vector<std::string>;
  Bridge rig{cfg};
  HardwareNode& node = rig.node;
  InProcessGateway& gateway = rig.gateway;

  uint64_t now_us = 1'000'000;
  constexpr std::string_view kRefuseEnabled =
      "disable to accept the new configuration";
  // 1. Fresh State, unconfigured: a generic backend failure does NOT raise
  // config_refused_enabled.
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id + 1, 11, 1, 1000), now_us));
  now_us += 1000;
  SendConfigAck(rig, config_id, ConfigAckStatus::kBackendFailed,
                "motor 1 offline", now_us);
  EXPECT_FALSE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_EQ(Alerts(node.Status(now_us)), Names{"not_configured"});

  // 2. Enabled refusal raises alert_error_config_refused_enabled alongside
  // not_configured.
  now_us += 1000;
  SendConfigAck(rig, config_id, ConfigAckStatus::kBackendFailed, kRefuseEnabled,
                now_us);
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
  SendConfigAck(rig, config_id, ConfigAckStatus::kBackendFailed, kRefuseEnabled,
                now_us);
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
  now_us += 1000;
  SendConfigAck(rig, config_id, ConfigAckStatus::kBackendFailed, kRefuseEnabled,
                now_us);
  EXPECT_TRUE(node.Status(now_us).alert_error_config_refused_enabled());
  EXPECT_FALSE(node.Status(now_us).alert_error_hardware_fault());

  // 6. Configure and deliver fresh configured State with kHardwareFault:
  // config_refused_enabled clears, hardware_fault activates.
  now_us += 1000;
  Acknowledge(rig, config_id, now_us);
  State configured_fault = TrustState(config_id, 12, 2, 3000);
  configured_fault.flags |= kHardwareFault;
  now_us += 1000;
  ASSERT_TRUE(gateway.Deliver(configured_fault, now_us));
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
TEST_F(
    HardwareNodeTrustTest,
    SupersededNeutralAtEnableEdgeIsRefusedWithoutIncrementingIdentityRejected) {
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
    Command cmd = MotorCmd(config_id, 11, 1, 1'000,
                           {roller, Mode::kNeutral, 0, 0.0, 0.0});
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
TEST_F(HardwareNodeTrustTest,
       ZeroBootIdStateIsDroppedWithoutPoisoningActiveBootOrStateAge) {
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
TEST_F(HardwareNodeTrustTest, RequestsRejectedWhileGatewayRunsDifferentConfig) {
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
  Command mismatched =
      MotorCmd(config_id, 11, 2, 2'000, {drive, Mode::kVoltage, 0, 4.0, 0.0});
  PublishCommand(drive_pub, mismatched);
  node.Tick(kStartUs + 1'000);
  EXPECT_EQ(node.identity_rejected(), 1u);
  EXPECT_EQ(node.commands_sent(), commands_before);
  EXPECT_TRUE(node.is_subsystem_timed_out("drivetrain"));

  // A superseded-epoch neutral while gateway runs a different config must also
  // count as identity_rejected_ (not excused by IsSupersededNeutral).
  PublishCommand(drive_pub, MotorCmd(config_id, 11, 1, 2'000,
                                     {drive, Mode::kNeutral, 0, 0.0, 0.0}));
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
TEST_F(HardwareNodeTrustTest, NeutralizationClearsStaleMotorSlot) {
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
    PublishCommand(pub, MotorCmd(config_id, 11, epoch, obs_us,
                                 {id, Mode::kVelocity, slot, 5.0, 0.5}));
  };

  // Drive both motors on non-zero slots.
  send_motor(drive_pub, drive, /*slot=*/2, 1, 1'000);
  send_motor(intake_pub, roller, /*slot=*/1, 1, 1'000);
  now_us += 1'000;
  node.Tick(now_us);
  ASSERT_EQ(node.current_command().motors[0].slot, 2u);
  ASSERT_EQ(node.current_command().motors[1].slot, 1u);

  // (a) Omission neutralization clears drivetrain's slot to 0.
  PublishCommand(drive_pub, MakeCmd(config_id, 11, 1, 1'000));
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
TEST_F(HardwareNodeTrustTest, NextDutyAndPassGuardBackwardAndNearMaxClocks) {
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
TEST_F(HardwareNodeTrustTest, LinkLostAlertMatchesStateFreshBoundary) {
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
TEST_F(HardwareNodeTrustTest,
       ConfigAckBeforeFirstStateSuppressesRedundantPush) {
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
TEST_F(HardwareNodeTrustTest,
       FarFutureDriverStationTimestampIsDroppedWithoutLockingOutBoot) {
  Bridge bridge{cfg};
  HardwareNode& node = bridge.node;
  InProcessGateway& gateway = bridge.gateway;
  ipc::Subscriber<Packet> ds_sub{kDriverStationTopic};
  const auto send_ds = [&](uint64_t boot_id, uint64_t sample_time_us,
                           uint64_t mode_since_us, uint64_t now_us) {
    return SendDsPacket(bridge, ds_sub, boot_id, sample_time_us, mode_since_us,
                        now_us,
                        driver_station::kDsAttached | driver_station::kEnabled |
                            driver_station::kTeleop)
        .has_value();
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
TEST_F(HardwareNodeTrustTest, CliRejectsMalformedAndNegativeNumericFlags) {
  ScopedTempDir dir;
  const auto config_path = dir.path() / "robot.toml";
  WriteTextFile(config_path, kTrustToml);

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
  for (const std::vector<std::string>& ok_args : {
           std::vector<std::string>{"hardware_node", "--config",
                                    config_path.string(), "--describe",
                                    "--duration-s", "0", "--log-max-bytes", "0",
                                    "--session-id", "0"},
           std::vector<std::string>{
               "hardware_node", "--config", config_path.string(), "--describe",
               "--remote", "127.0.0.1", "--local-address", "127.0.0.1", "--log",
               "unused.tlog", "--duration-s", "30", "--log-max-bytes",
               "1048576", "--session-id", "18446744073709551615"},
       }) {
    const auto [rc, out, err] = run_cli(ok_args);
    EXPECT_EQ(rc, 0) << err;
    EXPECT_NE(out.find("\"describe_version\""), std::string::npos) << out;
  }

  for (const char* flag :
       {"--config", "--remote", "--local-address", "--log"}) {
    SCOPED_TRACE(flag);
    const auto [rc, out, err] =
        run_cli({"hardware_node", "--config", config_path.string(),
                 "--describe", flag, ""});
    EXPECT_EQ(rc, 1);
    EXPECT_TRUE(out.empty()) << out;
    EXPECT_NE(err.find(flag), std::string::npos) << err;
  }
  for (const char* flag : {"--duration-s", "--log-max-bytes", "--session-id"}) {
    for (const char* bad :
         {"-5", "-1", "5abc", "", "+5", " 5", "5 ", "18446744073709551616"}) {
      SCOPED_TRACE(::testing::Message() << flag << " '" << bad << "'");
      const auto [rc, out, err] =
          run_cli({"hardware_node", "--config", config_path.string(),
                   "--describe", flag, bad});
      EXPECT_EQ(rc, 1);
      EXPECT_TRUE(out.empty()) << out;
      EXPECT_NE(err.find(flag), std::string::npos) << err;
    }
  }
  {
    const auto [rc, out, err] =
        run_cli({"hardware_node", "--config", "", "--describe"});
    EXPECT_EQ(rc, 1);
    EXPECT_TRUE(out.empty()) << out;
    EXPECT_NE(err.find("--config"), std::string::npos) << err;
  }
}

// REQ-OPS-20, REQ-SAFE-07, REQ-OPS-51: FrameType::kGatewayHealth populates
// BridgeStatus health counters/masks and alerts, rejects foreign boot, wrong
// config, malformed/out-of-order frames, and clears on stale link, config
// change, or gateway reboot.
TEST_F(HardwareNodeTrustTest,
       GatewayHealthIngestAlertsAndResetsOnBootConfigAndStaleLink) {
  Bridge rig{cfg};
  auto& node = rig.node;
  auto& gateway = rig.gateway;

  const auto send_health = [&](const GatewayHealth& h, uint64_t now_us) {
    std::array<uint8_t, kGatewayHealthSize> wire{};
    ASSERT_EQ(Encode(h, wire), kGatewayHealthSize);
    gateway.Receive(protocol::FrameType::kGatewayHealth, now_us, wire);
    node.Tick(now_us);
  };

  // Before any State: ignored.
  GatewayHealth h{};
  h.boot_id = 100;
  h.config_id = config_id;
  h.sample_time_us = 10'000;
  h.loop_overrun_count = 2;
  send_health(h, 10'000);
  EXPECT_FALSE(node.Status(10'000).gateway_health_valid());
  EXPECT_FALSE(node.Status(10'000).alert_warning_rio_overrun());

  // Establish boot 100 and configure it.
  uint64_t now = 20'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 100, 1, now), now));
  Acknowledge(rig, config_id, now);
  (void)gateway.TakeSent();

  // Foreign boot and wrong config (both 0 and mismatched id while configured)
  // are rejected.
  GatewayHealth foreign_boot = h;
  foreign_boot.boot_id = 999;
  foreign_boot.sample_time_us = now;
  send_health(foreign_boot, now);
  EXPECT_FALSE(node.Status(now).gateway_health_valid());

  for (const uint64_t bad_cfg : {uint64_t{0}, config_id ^ 1u}) {
    GatewayHealth wrong_cfg = h;
    wrong_cfg.config_id = bad_cfg;
    wrong_cfg.sample_time_us = now;
    send_health(wrong_cfg, now);
    EXPECT_FALSE(node.Status(now).gateway_health_valid());
  }

  // Truncated payload is rejected cleanly.
  const std::array<uint8_t, kGatewayHealthSize - 1> truncated{};
  gateway.Receive(protocol::FrameType::kGatewayHealth, now, truncated);
  node.Tick(now);
  EXPECT_FALSE(node.Status(now).gateway_health_valid());

  // Valid health frame populates every field and raises matching alerts.
  h.boot_id = 100;
  h.config_id = config_id;
  h.sample_time_us = now;
  h.loop_overrun_count = 3;
  h.max_tick_us = 6'500;
  h.watchdog_stall_count = 1;
  h.neutral_send_failure_count = 4;
  h.restore_attempt_count = 2;
  h.sensor_fault_mask = 0x1u;
  h.encoder_fault_mask = 0x2u;
  h.motor_unlicensed_mask = 0x4u;
  h.flags = kGatewayHealthDiagnosticZeroed;
  send_health(h, now);
  {
    const auto st = node.Status(now);
    EXPECT_TRUE(st.gateway_health_valid());
    EXPECT_EQ(st.rio_overrun_count(), 3u);
    EXPECT_EQ(st.rio_max_tick_us(), 6'500u);
    EXPECT_EQ(st.rio_watchdog_stall_count(), 1u);
    EXPECT_EQ(st.rio_neutral_send_failure_count(), 4u);
    EXPECT_EQ(st.rio_restore_attempt_count(), 2u);
    EXPECT_EQ(st.sensor_fault_mask(), 0x1u);
    EXPECT_EQ(st.encoder_fault_mask(), 0x2u);
    EXPECT_EQ(st.motor_unlicensed_mask(), 0x4u);
    EXPECT_TRUE(st.alert_warning_sensor_fault());
    EXPECT_TRUE(st.alert_warning_rio_overrun());
    EXPECT_TRUE(st.alert_error_motor_unlicensed());
  }

  // Out-of-order / duplicate sample_time_us does not overwrite newer health.
  GatewayHealth stale_sample = h;
  stale_sample.loop_overrun_count = 99;
  send_health(stale_sample, now);
  EXPECT_EQ(node.Status(now).rio_overrun_count(), 3u);

  // Newer health clearing faults clears all three alerts while remaining valid.
  now += 100'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 100, 1, now), now));
  GatewayHealth clean{};
  clean.boot_id = 100;
  clean.config_id = config_id;
  clean.sample_time_us = now;
  clean.max_tick_us = 1'200;
  send_health(clean, now);
  {
    const auto st = node.Status(now);
    EXPECT_TRUE(st.gateway_health_valid());
    EXPECT_EQ(st.rio_max_tick_us(), 1'200u);
    EXPECT_FALSE(st.alert_warning_sensor_fault());
    EXPECT_FALSE(st.alert_warning_rio_overrun());
    EXPECT_FALSE(st.alert_error_motor_unlicensed());
  }

  // Individual fault sources raise their alerts independently.
  now += 100'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 100, 1, now), now));
  GatewayHealth enc_and_wd = clean;
  enc_and_wd.sample_time_us = now;
  enc_and_wd.encoder_fault_mask = 0x1u;
  enc_and_wd.watchdog_stall_count = 1u;
  send_health(enc_and_wd, now);
  {
    const auto st = node.Status(now);
    EXPECT_TRUE(st.alert_warning_sensor_fault());
    EXPECT_TRUE(st.alert_warning_rio_overrun());
    EXPECT_FALSE(st.alert_error_motor_unlicensed());
  }

  // Stale link clears gateway_health_valid, zeroes fields, and clears alerts;
  // recovering the link keeps it cleared until a fresh health frame arrives.
  const uint64_t stale_us = now + timeout_us;
  {
    const auto st = node.Status(stale_us);
    EXPECT_FALSE(st.gateway_health_valid());
    EXPECT_EQ(st.rio_watchdog_stall_count(), 0u);
    EXPECT_EQ(st.encoder_fault_mask(), 0u);
    EXPECT_FALSE(st.alert_warning_sensor_fault());
    EXPECT_FALSE(st.alert_warning_rio_overrun());
    EXPECT_FALSE(st.alert_error_motor_unlicensed());
  }
  now = stale_us + 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 100, 1, now), now));
  EXPECT_FALSE(node.Status(now).gateway_health_valid());

  // Re-establish health, then verify a config change clears it.
  h.sample_time_us = now;
  send_health(h, now);
  ASSERT_TRUE(node.Status(now).gateway_health_valid());
  now += 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id ^ 0xFFu, 100, 1, now), now));
  EXPECT_FALSE(node.Status(now).gateway_health_valid());

  // Re-establish on matching config, then verify a new gateway boot clears it.
  now += 5'000;
  ASSERT_TRUE(gateway.Deliver(TrustState(config_id, 100, 1, now), now));
  Acknowledge(rig, config_id, now);
  h.sample_time_us = now;
  send_health(h, now);
  ASSERT_TRUE(node.Status(now).gateway_health_valid());

  // Trigger a clock probe and enter boot 200 echoing that probe.
  now += 50'000;
  node.Tick(now);
  const auto probes = ClockProbes(gateway.TakeSent());
  ASSERT_FALSE(probes.empty());
  State reboot_state = TrustState(config_id, 200, 1, 5'000);
  reboot_state.clock_probe_time_us = probes.back();
  ASSERT_TRUE(gateway.Deliver(reboot_state, now));
  EXPECT_FALSE(node.Status(now).gateway_health_valid());
  EXPECT_FALSE(node.Status(now).alert_error_motor_unlicensed());
}

}  // namespace
}  // namespace talos::hardware
