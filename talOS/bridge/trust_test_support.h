#pragma once

// Helpers for the bridge's tests that wait on nothing: the trust config, and
// requests, States and commands as the bridge and gateway exchange them.
// trust_test.cc uses only these; node_test_support.h includes them for the
// tests that drive the bridge over UDP.

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/ipc/publisher.h"

namespace talos::hardware::bridge_test {

// A --sim node forces commissioned, which participates in the config ID.
inline uint64_t NodeConfigId(const talos::config::RobotConfig& cfg) {
  Config hw = cfg.hardware;
  hw.commissioned = true;
  return ConfigurationId(hw);
}

inline constexpr std::string_view kTrustToml = R"(
[robot]
name = "trust_robot"
period_us = 5000

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.motors.drive]
type = "TalonFX"
bus = "can_s2"
can_id = 1

[subsystems.intake]
period_us = 5000

[subsystems.intake.motors.roller]
type = "TalonFX"
bus = "can_s2"
can_id = 2

[subsystems.intake.digital_outputs.beacon]
dio = 1

[subsystems.intake.pwm_outputs.strip]
channel = 0
)";

inline void PublishCommand(ipc::Publisher<talos::hardware::Packet>& pub,
                           const Command& cmd) {
  talos::hardware::Packet pkt{};
  pkt.size = static_cast<uint32_t>(Encode(cmd, pkt.data));
  pub.write(pkt);
}

inline State TrustState(uint64_t config_id, uint64_t boot_id, uint64_t epoch,
                        uint64_t sample_time_us) {
  State state{};
  state.config_id = config_id;
  state.boot_id = boot_id;
  state.epoch = epoch;
  state.sample_time_us = sample_time_us;
  state.flags = kConfigured | kEnabled;
  return state;
}

// `state` as a gateway that has received `node`'s latest clock probe sends
// it: echoing that probe, which a new boot must do before the bridge enters
// it (ClockOffsetEstimator::Observe's answers_probe).
inline State Answering(const HardwareNode& node, State state) {
  state.clock_probe_time_us = node.last_probe_send_us();
  return state;
}

// A command the fake gateway received, with the bridge-clock time it was
// sent at (the frame header's).
struct SentCommand {
  uint64_t sent_us;
  Command command;
};

// The merged command's entry for motor `id`; a neutral default when absent.
inline MotorRequest MotorOf(const Command& command, uint16_t id) {
  for (std::size_t i = 0; i < command.count; ++i) {
    if (command.motors[i].id == id) return command.motors[i];
  }
  return MotorRequest{};
}

// An intake request built on the State of boot 11, epoch 1, sampled at 1000.
inline Command IntakeRequest(const config::RobotConfig& cfg, double demand) {
  Command request{};
  request.config_id = NodeConfigId(cfg);
  request.boot_id = 11;
  request.epoch = 1;
  request.observed_time_us = 1000;
  request.count = 1;
  request.motors[0] = {cfg.subsystems.at("intake").motors[0], Mode::kVoltage, 0,
                       demand, 0.0};
  return request;
}

}  // namespace talos::hardware::bridge_test
