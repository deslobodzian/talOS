#ifndef TALOS_DEVICES_TESTING_TEST_SUPPORT_H_
#define TALOS_DEVICES_TESTING_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <cstdint>
#include <string_view>

#include "talOS/devices/testing.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"

namespace talos::testing::testing_test_support {

inline constexpr std::string_view kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000

[subsystems.mech.motors.braked]
can_id = 1
brake = true
[subsystems.mech.motors.coasting]
can_id = 2
brake = false
[subsystems.mech.digital_outputs.led]
dio = 0
[subsystems.mech.pwm_outputs.servo]
channel = 0
[subsystems.mech.sensors.angle]
type = "CANcoder"
can_id = 4
[subsystems.mech.motors.remote]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "angle"
[subsystems.mech.motors.follower]
can_id = 6
follow = "braked"

[subsystems.other.motors.motor]
can_id = 3
[subsystems.other.digital_outputs.other_led]
dio = 1
[subsystems.other.pwm_outputs.other_servo]
channel = 1
)";

inline constexpr double kDriveAllVelocityRps = 40.0;
inline constexpr double kDriveAllPwmOutput = 0.75;

inline hardware::State LatestState(const Sim& sim) {
  const auto packet = sim.latest<hardware::Packet>(hardware::kStateTopic);
  EXPECT_TRUE(packet.has_value());
  hardware::State state{};
  if (packet) {
    EXPECT_TRUE(hardware::Decode(packet->bytes(), state));
  }
  return state;
}

// A request observing `state` that drives every output of `devices`.
inline hardware::Command DriveAll(const hardware::State& state,
                                  const hardware::Devices& devices) {
  hardware::Command command{};
  command.config_id = state.config_id;
  command.boot_id = state.boot_id;
  command.epoch = state.epoch;
  command.observed_time_us = state.sample_time_us;
  for (const auto id : devices.motors) {
    command.motors[command.count++] = {.id = id,
                                       .mode = hardware::Mode::kVelocity,
                                       .demand = kDriveAllVelocityRps};
  }
  for (const auto id : devices.digital_outputs) {
    command.digital_outputs[command.digital_output_count++] = {id, true};
  }
  for (const auto id : devices.pwm_outputs) {
    command.pwm_outputs[command.pwm_output_count++] = {
        .id = id,
        .mode = hardware::PwmMode::kPulse,
        .output = kDriveAllPwmOutput};
  }
  return command;
}

// Stand in for a node that can stop publishing entirely. No hosted node
// remains alive to keep flushing neutral requests on its behalf.
inline void SendRequest(Sim& sim, std::string_view node,
                        const hardware::Command& command) {
  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  sim.publish(hardware::RequestTopic(node), packet);
}

}  // namespace talos::testing::testing_test_support

#endif  // TALOS_DEVICES_TESTING_TEST_SUPPORT_H_
