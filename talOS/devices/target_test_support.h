#ifndef TALOS_DEVICES_TARGET_TEST_SUPPORT_H_
#define TALOS_DEVICES_TARGET_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "talOS/devices/devices.h"
#include "talOS/devices/target.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"
#include "target_test/target_test_message_generated.h"

namespace talos::target_test_support {

using target_test::Goal;
using target_test::Small;

inline constexpr std::uint64_t kPeriodUs = 5'000;
inline constexpr std::uint64_t kCommandTimeoutUs = 100'000;
inline constexpr std::uint64_t kNanosPerUs = 1'000;
inline constexpr std::uint64_t kNanosPerMs = 1'000'000;
inline constexpr std::chrono::milliseconds kTickStepMs{5};
inline constexpr std::chrono::milliseconds kDefaultStartStepMs{10};
inline constexpr std::chrono::milliseconds kGridOffsetMs{1};
inline constexpr std::chrono::milliseconds kReenableStepMs{4};
inline constexpr std::uint32_t kTeleop =
    driver_station::kEnabled | driver_station::kTeleop;
inline constexpr std::uint32_t kAuto =
    driver_station::kEnabled | driver_station::kAutonomous;
inline constexpr std::uint32_t kTestMode =
    driver_station::kEnabled | driver_station::kTest;
inline constexpr std::uint32_t kButtonBit0 = 1u;
inline constexpr double kOperatorDemandRot = 0.5;

// The lift lets auto-align preempt the driver in teleop (robot default); the
// wrist overrides teleop and opts into test mode.
inline constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[robot.targets]
teleop = ["align", "teleop"]

[subsystems.lift.motors.m]
can_id = 1

[subsystems.wrist.targets]
teleop = ["driver"]
test = ["pit"]
[subsystems.wrist.motors.w]
can_id = 2
)";

// The lift's teleop lane comes from a topic of the config's choosing; its
// align lane, and every other node's lanes, stay where they were. The
// blind producer's Driver Station is remapped onto a topic nothing writes.
inline constexpr const char* kRemapToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[robot.targets]
teleop = ["align", "teleop"]

[subsystems.lift.motors.m]
can_id = 1
[subsystems.lift.remap]
"target/teleop" = "/left_lift/target/teleop"

[subsystems.blind_producer.remap]
"/hw/state/driver_station" = "/hw/state/driver_station_unplugged"
)";

inline constexpr const char* kOperatorPeriodToml =
    "[subsystems.operator]\nperiod_us = 20000\n";

// What a consumer saw on its last update().
template <class M>
struct Consumer {
  explicit Consumer(Node& node) : target{node} {}
  void update() {
    const M* t = target.get();
    seen = t != nullptr ? std::optional<M>{*t} : std::nullopt;
    source = std::string{target.source()};
  }
  Target<M> target;
  std::optional<M> seen;
  std::string source;
};

struct EmptyNode {
  explicit EmptyNode(Node&) {}
};

struct ActuatingConsumer {
  explicit ActuatingConsumer(Node& node) : target{node}, motor{node, "m"} {}
  void update() {
    if (const auto* goal = target.get())
      motor.set_duty_cycle(goal->position_rot());
    ++updates;
  }
  Target<Goal> target;
  Motor motor;
  int updates = 0;
};

// An operator producer that sends whenever joystick 0's button 1 is held and
// ignores what evaluate() says: its arming alone holds the lane released.
// Its 20 ms period samples the Driver Station less often than the 5 ms
// packets arrive.
struct Operator {
  explicit Operator(Node& node)
      : ds{node}, arming{node}, lane{node, "lift", "teleop", arming} {}
  void update() {
    if (!ds.connected()) saw_stale = true;
    if (!ds.enabled()) saw_disabled = true;
    const bool held = ds.joystick(0).button(1);
    if (disarm_next) {
      arming.disarm();
      disarm_next = false;
    }
    if (!paused) arming.evaluate(/*neutral=*/!held);
    if (held) {
      lane.send(Goal{kOperatorDemandRot});
    } else {
      lane.release();
    }
  }
  DriverStation ds;
  OperatorArming arming;
  TargetLane<Goal> lane;
  bool paused = false;
  bool saw_stale = false;
  bool saw_disabled = false;
  bool disarm_next = false;  // disarm() on the next update(), then evaluate
};

inline void StartTeleop(testing::Sim& sim, testing::SimHardware& hw,
                        std::chrono::milliseconds step = kDefaultStartStepMs) {
  hw.enable();
  hw.set_driver_station(testing::DsPacket(kTeleop));
  sim.step(step);
}

inline void PublishState(testing::Sim& sim, const hardware::State& state) {
  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
  sim.publish(hardware::kStateTopic, packet);
}

inline void PublishDs(testing::Sim& sim,
                      const driver_station::DriverStationData& data) {
  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  sim.publish(hardware::kDriverStationTopic, packet);
}

inline std::optional<hardware::State> LatestState(const testing::Sim& sim) {
  const auto pkt = sim.latest<hardware::Packet>(hardware::kStateTopic);
  hardware::State state{};
  if (!pkt || !hardware::Decode(pkt->bytes(), state)) return std::nullopt;
  return state;
}

inline std::optional<driver_station::DriverStationData> LatestDs(
    const testing::Sim& sim) {
  const auto pkt = sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
  driver_station::DriverStationData data{};
  if (!pkt || !driver_station::Decode(pkt->bytes(), data)) return std::nullopt;
  return data;
}

inline driver_station::DriverStationData ButtonDs(
    std::uint32_t flags, bool held, std::optional<float> axis0 = std::nullopt) {
  auto data = testing::DsPacket(flags);
  data.joysticks[0].connected = true;
  data.joysticks[0].button_count = 1;
  data.joysticks[0].buttons = held ? kButtonBit0 : 0u;
  if (axis0.has_value()) {
    data.joysticks[0].axis_count = 1;
    data.joysticks[0].axes[0] = *axis0;
  }
  return data;
}

// Captures a valid configured State from an isolated throwaway Sim without
// advancing the caller's Sim.
inline std::optional<hardware::State> CaptureTemplateState(
    std::string_view toml = kRobotToml,
    std::chrono::milliseconds step = kDefaultStartStepMs) {
  auto template_sim = testing::Sim::FromToml(toml);
  testing::SimHardware template_hw{template_sim};
  template_hw.enable();
  template_sim.step(step);
  return LatestState(template_sim);
}

// Runs a temporary SimHardware on `sim` to publish a configured State, then
// tears it down so the test can publish /hw/state directly.
inline std::optional<hardware::State> BootstrapManualState(
    testing::Sim& sim, std::chrono::milliseconds step = kDefaultStartStepMs) {
  auto hw = std::make_unique<testing::SimHardware>(sim);
  hw->enable();
  sim.step(step);
  return LatestState(sim);
}

template <class Fn>
bool ThrowsLogicError(Fn&& fn) {
  try {
    fn();
    return false;
  } catch (const std::logic_error&) {
    return true;
  }
}

template <class Fn>
bool ThrowsLogicErrorOffThread(Fn&& fn) {
  bool refused = false;
  std::thread worker{[&] { refused = ThrowsLogicError(fn); }};
  worker.join();
  return refused;
}

inline std::size_t CountOccurrences(std::string_view hay,
                                    std::string_view needle) {
  std::size_t count = 0;
  for (std::size_t at = hay.find(needle); at != std::string_view::npos;
       at = hay.find(needle, at + 1)) {
    ++count;
  }
  return count;
}

class TargetTest : public ::testing::Test {
 protected:
  TargetTest() {
    hw.enable();
    Mode(kTeleop);
  }
  // SimHardware forwards the packet every robot period from now on.
  void Mode(std::uint32_t flags) {
    hw.set_driver_station(testing::DsPacket(flags));
    sim.step(kDefaultStartStepMs);
  }
  // A producer's lane, republished every 5 ms for `duration`.
  void Hold(const char* source, double position, std::chrono::milliseconds d) {
    for (auto t = std::chrono::milliseconds{0}; t < d; t += kTickStepMs) {
      testing::PublishTarget(sim, "lift", source, Goal{position});
      sim.step(kTickStepMs);
    }
  }
  // Disabled, then teleop again: the packet that re-enables lands just
  // after the lift's tick, so it waits for the next drain with whatever the
  // producers queued meanwhile.
  void ReenableBetweenTicks() {
    Mode(0);
    sim.step(kGridOffsetMs);  // off the 5 ms grid the packets and ticks share
    hw.set_driver_station(testing::DsPacket(kTeleop));
    sim.step(kReenableStepMs);
  }
  std::optional<double> Seen() const {
    return lift.seen ? std::optional{lift.seen->position_rot()} : std::nullopt;
  }

  testing::Sim sim = testing::Sim::FromToml(kRobotToml);
  Consumer<Goal>& lift = sim.add<Consumer<Goal>>("lift");
  testing::SimHardware hw{sim};
};

}  // namespace talos::target_test_support

#endif  // TALOS_DEVICES_TARGET_TEST_SUPPORT_H_
