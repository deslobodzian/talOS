// Component tests for HardwareNode disabled-only motor tuning forwarding and
// ACK readback (REQ-SAFE-35, REQ-SAFE-49).

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/tuning.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/protocol/types.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos::hardware::bridge_test {
namespace {

constexpr uint64_t kBootId = 0x55aa112233445566ull;
constexpr uint64_t kEpoch = 1u;
constexpr uint64_t kStepUs = 5'000u;

config::RobotConfig MakeConfig(bool allow_disabled_writes) {
  std::string toml{kTrustToml};
  if (allow_disabled_writes) {
    toml += "\n[studio]\nallow_disabled_writes = true\n";
  }
  return config::ParseRobotConfigString(toml);
}

::tuning::MotorTuningCommand SampleCommand(uint32_t seq, uint16_t motor_id) {
  return ::tuning::MotorTuningCommand{
      seq,   motor_id, 0u,   ::tuning::GravityKind::ELEVATOR_STATIC,
      2.5,   0.1,      0.05, 0.25,
      0.12,  0.02,     0.35, 60.0,
      120.0, 400.0,    0.12, 0.01};
}

// REQ-SAFE-35: When allow_disabled_writes is false, HardwareNode opens no
// tuning topics at all (preserving read-only manifests).
TEST(TuningBridgeTest, DefaultConfigOpensNoTuningEndpoints) {
  const auto cfg = MakeConfig(/*allow_disabled_writes=*/false);
  HardwareNode node{cfg, "127.0.0.1", 0, 0, /*simulation=*/true};
  const auto desc = node.Describe();
  for (const auto& ep : desc.sources) {
    EXPECT_NE(ep.name, ::tuning::topics::kMotorCommand);
    EXPECT_NE(ep.name, ::tuning::topics::kMotorStatus);
  }
}

// REQ-SAFE-49: When allow_disabled_writes is true, HardwareNode forwards
// kHardwareTuning strictly while link_ready && fresh && disabled, refuses when
// enabled with REFUSED_ENABLED, and publishes gateway kHardwareTuningAck
// readback on /talos/status/tuning.
TEST(TuningBridgeTest, ForwardsDisabledRefusesEnabledAndPublishesAck) {
  const auto cfg = MakeConfig(/*allow_disabled_writes=*/true);
  const uint64_t cfg_id = NodeConfigId(cfg);
  HardwareNode node{cfg, "127.0.0.1", 0, 0, /*simulation=*/true};
  const auto desc = node.Describe();
  bool saw_cmd = false;
  bool saw_status = false;
  for (const auto& ep : desc.sources) {
    if (ep.name == ::tuning::topics::kMotorCommand) saw_cmd = true;
    if (ep.name == ::tuning::topics::kMotorStatus) saw_status = true;
  }
  ASSERT_TRUE(saw_cmd);
  ASSERT_TRUE(saw_status);

  InProcessGateway gw{node};
  ipc::Publisher<::tuning::MotorTuningCommand> cmd_pub{
      ::tuning::topics::kMotorCommand};
  ipc::Subscriber<::tuning::MotorTuningStatus> status_sub{
      ::tuning::topics::kMotorStatus};
  ASSERT_TRUE(status_sub.registered());

  // Establish link with a disabled state + kHardwareConfigAck so link_ready_.
  uint64_t now = 100'000u;
  node.Tick(now);
  State disabled = TrustState(cfg_id, kBootId, kEpoch, now);
  disabled.flags = kConfigured;  // NOT enabled
  ASSERT_TRUE(gw.Deliver(Answering(node, disabled), now));

  // Before config ack, tuning fails closed with REFUSED_IDENTITY.
  now += kStepUs;
  ASSERT_EQ(cmd_pub.write(SampleCommand(6u, 0u)), WriteResult::SUCCESS);
  node.Tick(now);
  auto out = status_sub.read();
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->request_id(), 6u);
  EXPECT_EQ(out->status(), ::tuning::TuningStatus::REFUSED_IDENTITY);

  // Acknowledge config so is_configured_ && link_ready_ become true.
  ConfigAckPayload cfg_ack{};
  cfg_ack.config_id = cfg_id;
  cfg_ack.status = ConfigAckStatus::kOk;
  std::uint8_t cfg_ack_wire[sizeof(ConfigAckPayload)]{};
  ASSERT_EQ(EncodeConfigAck(cfg_ack, cfg_ack_wire), sizeof(ConfigAckPayload));
  now += kStepUs;
  gw.Receive(protocol::FrameType::kHardwareConfigAck, now, cfg_ack_wire);
  node.Tick(now);
  gw.TakeSent();

  // Disabled command is forwarded as kHardwareTuning.
  now += kStepUs;
  ASSERT_EQ(cmd_pub.write(SampleCommand(7u, 0u)), WriteResult::SUCCESS);
  node.Tick(now);
  const auto frames = gw.TakeSent();
  bool forwarded = false;
  for (const auto& frame : frames) {
    if (frame.type != protocol::FrameType::kHardwareTuning) continue;
    MotorTuningRequest decoded{};
    ASSERT_TRUE(Decode(frame.payload, decoded));
    EXPECT_EQ(decoded.config_id, cfg_id);
    EXPECT_EQ(decoded.boot_id, kBootId);
    EXPECT_EQ(decoded.sequence, 7u);
    EXPECT_EQ(decoded.motor_id, 0u);
    EXPECT_DOUBLE_EQ(decoded.gains.p, 2.5);
    EXPECT_DOUBLE_EQ(decoded.cruise_velocity_rps, 60.0);
    forwarded = true;
  }
  EXPECT_TRUE(forwarded);

  // Gateway ACK is published on /talos/status/tuning with applied readback.
  MotorTuningAck ack{};
  ack.config_id = cfg_id;
  ack.boot_id = kBootId;
  ack.sequence = 7u;
  ack.motor_id = 0u;
  ack.slot = 0u;
  ack.status = TuningAckStatus::kOk;
  ack.gains.p = 2.5;
  ack.cruise_velocity_rps = 60.0;
  std::uint8_t wire[kMotorTuningAckSize]{};
  ASSERT_EQ(Encode(ack, wire), kMotorTuningAckSize);
  now += kStepUs;
  gw.Receive(protocol::FrameType::kHardwareTuningAck, now, wire);
  node.Tick(now);

  out = status_sub.read();
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->request_id(), 7u);
  EXPECT_EQ(out->status(), ::tuning::TuningStatus::OK);
  EXPECT_DOUBLE_EQ(out->kp_ratio(), 2.5);
  EXPECT_DOUBLE_EQ(out->cruise_velocity_rps(), 60.0);

  // While enabled, HardwareNode refuses locally with REFUSED_ENABLED and sends
  // zero kHardwareTuning frames to the gateway.
  now += kStepUs;
  State enabled = TrustState(cfg_id, kBootId, kEpoch, now);
  enabled.flags = kConfigured | kEnabled;
  ASSERT_TRUE(gw.Deliver(Answering(node, enabled), now));
  gw.TakeSent();

  now += kStepUs;
  ASSERT_EQ(cmd_pub.write(SampleCommand(8u, 0u)), WriteResult::SUCCESS);
  node.Tick(now);
  for (const auto& frame : gw.TakeSent()) {
    EXPECT_NE(frame.type, protocol::FrameType::kHardwareTuning);
  }
  out = status_sub.read();
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->request_id(), 8u);
  EXPECT_EQ(out->status(), ::tuning::TuningStatus::REFUSED_ENABLED);
}

}  // namespace
}  // namespace talos::hardware::bridge_test
