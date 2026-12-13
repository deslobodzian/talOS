#ifndef TALOS_DEVICES_DEVICES_TEST_SUPPORT_H_
#define TALOS_DEVICES_DEVICES_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace talos::devices_test_support {

using hardware::Mode;
using hardware::Packet;
using testing::Sim;
using testing::SimHardware;
using testing::ThrowsContaining;

inline constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mech.motors.a]
can_id = 1
[subsystems.mech.motors.b]
can_id = 2
[subsystems.mech.digital_outputs.led]
dio = 1
[subsystems.mech.pwm_outputs.servo]
channel = 0
[subsystems.mech.digital_inputs.beam]
dio = 0
[subsystems.mech.analog_inputs.pressure]
channel = 0
[subsystems.mech.encoders.enc]
type = "DutyCycleEncoder"
dio = 2
[subsystems.mech.sensors.cc]
type = "CANcoder"
can_id = 3
[subsystems.mech.sensors.gyro]
type = "Pigeon2"
can_id = 4

[subsystems.watcher.digital_inputs.switch]
dio = 3
)";

inline constexpr const char* kRequestTopic = "/hw/request/mech";

// Config load accepts soft limits only in a remote CANcoder's absolute frame,
// inside its [-0.5, 0.5) rotation window.
inline constexpr std::string_view kAbsoluteFrame =
    "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"cc\"\n"
    "position_frame = \"absolute\"\n";

inline constexpr std::chrono::milliseconds kManualStateStepMs{5};
inline constexpr std::uint64_t kDefaultManualBootId = 7;

// Every handle kind, with what update() commands switched from the test.
struct Mech {
  explicit Mech(Node& n)
      : node{n},
        a{n, "a"},
        b{n, "b"},
        led{n, "led"},
        servo{n, "servo"},
        beam{n, "beam"},
        pressure{n, "pressure"},
        enc{n, "enc"},
        cc{n, "cc"},
        gyro{n, "gyro"} {
    AllowUntargetedOutputs(n);
  }

  void update() {
    if (a_velocity) a.set_velocity(*a_velocity, 0.5, 1);
    if (b_motion_magic) b.set_motion_magic(*b_motion_magic);
    if (led_on) led.set(*led_on);
    if (servo_out) servo.set(*servo_out);
    if (servo_stop) servo.stop();
    enabled_in_update = robot_enabled(node);
  }

  Node& node;
  Motor a, b;
  DigitalOutput led;
  PwmOutput servo;
  DigitalInput beam;
  AnalogInput pressure;
  Encoder enc;
  CANcoder cc;
  Gyro gyro;

  std::optional<double> a_velocity, b_motion_magic, servo_out;
  std::optional<bool> led_on;
  bool servo_stop = false;
  bool enabled_in_update = false;
};

// Requests flushed on `topic` so far.
inline std::uint64_t Sent(const Sim& sim,
                          std::string_view topic = kRequestTopic) {
  return detail::SimAccess::message_count(sim, topic, sizeof(Packet));
}

inline std::optional<hardware::Command> LastCommand(const Sim& sim) {
  const auto packet = sim.latest<Packet>(kRequestTopic);
  if (!packet) return std::nullopt;
  hardware::Command command{};
  EXPECT_TRUE(hardware::Decode(packet->bytes(), command));
  return command;
}

// The newest /hw/state SimHardware published, decoded.
inline hardware::State LatestState(const Sim& sim) {
  const auto packet = sim.latest<Packet>(hardware::kStateTopic);
  hardware::State state{};
  EXPECT_TRUE(packet && hardware::Decode(packet->bytes(), state));
  return state;
}

inline void PublishState(Sim& sim, const hardware::State& state) {
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
  sim.publish(hardware::kStateTopic, packet);
}

inline void PublishDs(Sim& sim, const driver_station::DriverStationData& data) {
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  sim.publish(hardware::kDriverStationTopic, packet);
}

struct MechTest : public ::testing::Test {
  Sim sim = Sim::FromToml(kRobotToml);
  Mech& mech = sim.add<Mech>("mech");
  Node& node = sim.node("mech");
  const HardwareLink& link = node.extension<HardwareLink>();
  std::unique_ptr<SimHardware> hw = std::make_unique<SimHardware>(sim);
};

inline void PublishManualState(Sim& sim, std::uint64_t config_id,
                               std::uint64_t sample_time_us,
                               std::uint32_t flags,
                               std::uint64_t boot_id = kDefaultManualBootId) {
  hardware::State state{};
  state.config_id = config_id;
  state.boot_id = boot_id;
  state.sample_time_us = sample_time_us;
  state.flags = flags;
  PublishState(sim, state);
  sim.step(kManualStateStepMs);
}

}  // namespace talos::devices_test_support

#endif  // TALOS_DEVICES_DEVICES_TEST_SUPPORT_H_
