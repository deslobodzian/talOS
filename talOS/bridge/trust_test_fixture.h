#pragma once

// Shared fixture and in-process gateway helpers for HardwareNode trust tests
// (trust_test.cc, trust_cadence_test.cc, trust_alerts_and_edge_test.cc).
// Uses synthetic time only: no socket, no wall clock (fast component lane).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "talOS/bridge/in_process_gateway.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/ipc/subscriber.h"

namespace talos::hardware::bridge_test {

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
inline std::vector<Command> Commands(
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
inline std::vector<uint64_t> ClockProbes(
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
inline unsigned ConfigPushes(
    const std::vector<InProcessGateway::Frame>& frames) {
  unsigned count = 0;
  for (const auto& frame : frames) {
    count += frame.type == protocol::FrameType::kHardwareConfig ? 1 : 0;
  }
  return count;
}

// /hw/status's timed_out_mask as of `now_us`, checking that
// alert_warning_owner_timed_out, which reads the same rule, agrees.
inline uint32_t TimedOutMask(const HardwareNode& node, uint64_t now_us) {
  const bridge::BridgeStatus status = node.Status(now_us);
  EXPECT_EQ(status.alert_warning_owner_timed_out(),
            status.timed_out_mask() != 0)
      << "at " << now_us;
  return status.timed_out_mask();
}

inline void SendConfigAck(Bridge& rig, uint64_t config_id,
                          ConfigAckStatus status, std::string_view reason,
                          uint64_t now_us, bool tick = true) {
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  ack.status = status;
  if (!reason.empty()) {
    std::memcpy(ack.reason, reason.data(),
                std::min(reason.size(), sizeof(ack.reason)));
  }
  std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
  ASSERT_EQ(EncodeConfigAck(ack, bytes), sizeof(ConfigAckPayload));
  rig.gateway.Receive(protocol::FrameType::kHardwareConfigAck, now_us, bytes);
  if (tick) rig.node.Tick(now_us);
}

// The gateway acknowledging configuration `config_id` at `now_us`, and the
// Tick that takes it in.
inline void Acknowledge(Bridge& rig, uint64_t config_id, uint64_t now_us) {
  SendConfigAck(rig, config_id, ConfigAckStatus::kOk, "", now_us);
}

inline Command MakeCmd(uint64_t config_id, uint64_t boot_id, uint64_t epoch,
                       uint64_t observed_us) {
  Command cmd{};
  cmd.config_id = config_id;
  cmd.boot_id = boot_id;
  cmd.epoch = epoch;
  cmd.observed_time_us = observed_us;
  return cmd;
}

inline Command MotorCmd(uint64_t config_id, uint64_t boot_id, uint64_t epoch,
                        uint64_t observed_us, MotorRequest motor) {
  Command cmd = MakeCmd(config_id, boot_id, epoch, observed_us);
  cmd.count = 1;
  cmd.motors[0] = motor;
  return cmd;
}

template <typename Sub>
inline void Drain(Sub& sub) {
  while (sub.read()) {
  }
}

inline void TickCollectCommands(Bridge& rig, uint64_t now_us,
                                std::vector<SentCommand>& out) {
  rig.node.Tick(now_us);
  for (const auto& command : Commands(rig.gateway.TakeSent())) {
    out.push_back({now_us, command});
  }
}

inline std::optional<driver_station::DriverStationData> SendDsPacket(
    Bridge& rig, ipc::Subscriber<Packet>& ds_sub, uint64_t boot_id,
    uint64_t sample_time_us, uint64_t mode_since_us, uint64_t now_us,
    uint32_t flags = driver_station::kDsAttached) {
  driver_station::DriverStationData data{};
  data.boot_id = boot_id;
  data.sample_time_us = sample_time_us;
  data.mode_since_us = mode_since_us;
  data.fms.flags = flags;
  std::array<uint8_t, driver_station::kMaxEncodedSize> payload{};
  const auto size = driver_station::Encode(data, payload);
  EXPECT_GT(size, 0u);
  rig.gateway.Receive(protocol::FrameType::kDriverStation, now_us,
                      std::span<const uint8_t>{payload.data(), size});
  rig.node.Tick(now_us);
  const auto pkt = ds_sub.read();
  if (!pkt) return std::nullopt;
  driver_station::DriverStationData forwarded{};
  EXPECT_TRUE(driver_station::Decode(pkt->bytes(), forwarded));
  return forwarded;
}

inline std::string TwoOwnerToml(std::string_view name, uint32_t drive_period_us,
                                uint32_t intake_period_us) {
  return "[robot]\nname = \"" + std::string{name} +
         "\"\nperiod_us = 5000\n\n"
         "[subsystems.drivetrain]\nperiod_us = " +
         std::to_string(drive_period_us) +
         "\n\n[subsystems.drivetrain.motors.drive]\n"
         "type = \"TalonFX\"\nbus = \"can_s2\"\ncan_id = 1\n\n"
         "[subsystems.intake]\nperiod_us = " +
         std::to_string(intake_period_us) +
         "\n\n[subsystems.intake.motors.roller]\n"
         "type = \"TalonFX\"\nbus = \"can_s2\"\ncan_id = 2\n";
}

class HardwareNodeTrustTest : public ::testing::Test {
 protected:
  config::RobotConfig cfg = config::ParseRobotConfigString(kTrustToml);
  uint64_t config_id = NodeConfigId(cfg);
  uint16_t drive = cfg.hardware.motors[0].id;
  uint16_t roller = cfg.hardware.motors[1].id;
  uint16_t beacon = cfg.hardware.digital_outputs[0].id;
  uint16_t strip = cfg.hardware.pwm_outputs[0].id;
  uint64_t timeout_us = cfg.hardware.command_timeout_us;
  uint64_t owner_timeout_us = OwnerTimeoutUs(5000, timeout_us);
};

}  // namespace talos::hardware::bridge_test
