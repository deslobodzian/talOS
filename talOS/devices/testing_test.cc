#include "talOS/devices/testing.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/sim_access.h"
#include "target_test/target_test_message_generated.h"

namespace talos::testing {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using Kind = detail::DeviceKind;

constexpr std::string_view kRobotToml = R"(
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

hardware::State LatestState(const Sim& sim) {
  const auto packet = sim.latest<hardware::Packet>(hardware::kStateTopic);
  EXPECT_TRUE(packet.has_value());
  hardware::State state{};
  if (packet) {
    EXPECT_TRUE(hardware::Decode(packet->bytes(), state));
  }
  return state;
}

// A request observing `state` that drives every output of `devices`.
hardware::Command DriveAll(const hardware::State& state,
                           const hardware::Devices& devices) {
  hardware::Command command{};
  command.config_id = state.config_id;
  command.boot_id = state.boot_id;
  command.epoch = state.epoch;
  command.observed_time_us = state.sample_time_us;
  for (const auto id : devices.motors) {
    command.motors[command.count++] = {
        .id = id, .mode = Mode::kVelocity, .demand = 40.0};
  }
  for (const auto id : devices.digital_outputs) {
    command.digital_outputs[command.digital_output_count++] = {id, true};
  }
  for (const auto id : devices.pwm_outputs) {
    command.pwm_outputs[command.pwm_output_count++] = {
        .id = id, .mode = hardware::PwmMode::kPulse, .output = 0.75};
  }
  return command;
}

// Stand in for a node that can stop publishing entirely. No hosted node
// remains alive to keep flushing neutral requests on its behalf.
void SendRequest(Sim& sim, std::string_view node,
                 const hardware::Command& command) {
  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  sim.publish(hardware::RequestTopic(node), packet);
}

class SimHardwareTest : public ::testing::Test {
 protected:
  void SetUp() override {
    hw.enable();
    sim.step(0ms);
  }

  std::uint16_t Id(std::string_view node, Kind kind,
                   std::string_view device) const {
    return detail::HardwareAccess::device_id(config, node, kind, device);
  }

  hardware::State State() const { return LatestState(sim); }

  hardware::MotorSample Motor(std::string_view device) const {
    const auto state = State();
    const auto id = Id("mech", Kind::kMotor, device);
    for (std::size_t i = 0; i < state.motor_count; ++i) {
      if (state.motors[i].id == id) return state.motors[i];
    }
    ADD_FAILURE() << "No state for motor " << device;
    return {};
  }

  hardware::SensorSample Sensor(std::string_view device) const {
    const auto state = State();
    const auto id = Id("mech", Kind::kCANcoder, device);
    for (std::size_t i = 0; i < state.sensor_count; ++i) {
      if (state.sensors[i].id == id) return state.sensors[i];
    }
    ADD_FAILURE() << "No state for sensor " << device;
    return {};
  }

  hardware::Command Drive(std::string_view node = "mech") const {
    return DriveAll(State(), config.subsystems.at(std::string{node}));
  }

  void Send(std::string_view node, const hardware::Command& command) {
    SendRequest(sim, node, command);
  }

  Sim sim = Sim::FromToml(kRobotToml);
  config::RobotConfig config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  SimHardware hw{sim};
};

// The bridge's owner timeout here is max(2 x 5 ms, 50 ms / 2) = 25 ms: a
// silent node is held while its last request is at most that old.
TEST_F(SimHardwareTest, SilenceExpiresAllAppliedOutputsAtTheOwnerTimeout) {
  hw.ideal_motors();
  Send("mech", Drive());
  sim.step(25ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  EXPECT_TRUE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), 0.75);
  EXPECT_DOUBLE_EQ(Motor("braked").velocity_rps, 40.0);
  EXPECT_DOUBLE_EQ(Motor("coasting").velocity_rps, 40.0);

  sim.step(1ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
  sim.step(4ms);  // the first hardware tick after the deadline
  EXPECT_NEAR(Motor("braked").velocity_rps, 40.0 * (1.0 - 0.005 / 0.05), 1e-12);
  EXPECT_NEAR(Motor("coasting").velocity_rps, 40.0 * (1.0 - 0.005 / 1.0),
              1e-12);
  const auto state = State();
  EXPECT_FALSE(state.digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(state.pwm_outputs[0].output, 0.0);

  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_LT(Motor("braked").velocity_rps, 36.0);
  EXPECT_EQ(hw.motor_request("mech", "braked").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "braked").demand, 40.0);
  EXPECT_TRUE(hw.digital_output("mech", "led"));
  EXPECT_EQ(hw.pwm("mech", "servo"), 0.75);
}

TEST_F(SimHardwareTest, OneNodesPublicationsCannotRefreshAnotherNodesRequest) {
  Send("mech", Drive());
  sim.step(20ms);
  Send("other", Drive("other"));
  sim.step(6ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  EXPECT_TRUE(hw.applied_digital_output("other", "other_led"));
  EXPECT_EQ(hw.applied_pwm("other", "other_servo"), 0.75);

  sim.step(19ms);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  sim.step(1ms);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("other", "other_led"));
  EXPECT_EQ(hw.applied_pwm("other", "other_servo"), std::nullopt);
}

TEST_F(SimHardwareTest, IdenticalPublicationRenewsOnlyItsOwnDeadline) {
  const auto command = Drive();
  Send("mech", command);
  sim.step(10ms);
  Send("mech", command);
  sim.step(25ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  EXPECT_TRUE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), 0.75);
  sim.step(1ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
}

TEST_F(SimHardwareTest,
       LateCollectionAndInspectionDoNotRefreshPublicationTime) {
  sim.step(
      1ms);  // Publish between hardware ticks; first collection is at 5 ms.
  Send("mech", Drive());
  sim.step(24ms);
  EXPECT_EQ(hw.motor_request("mech", "braked").mode, Mode::kVelocity);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  sim.step(1ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  sim.step(1ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  sim.step(3ms);  // First hardware tick after the deadline also sees neutral.
  EXPECT_FALSE(State().digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(State().pwm_outputs[0].output, 0.0);
}

// REQ-SAFE-18, REQ-SAFE-07: as on the gateway (Gateway::Tick), a tick that
// finds the enable changed starts a new epoch, so a request built from a
// State before a disable never drives after the re-enable, however young
// its observation; one built from a State of the new spell drives.
TEST_F(SimHardwareTest, AnEnableEdgeStartsANewEpoch) {
  sim.step(5ms);
  const auto before = Drive();
  Send("mech", before);
  ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  hw.enable(false);
  sim.step(5ms);
  hw.enable(true);
  sim.step(5ms);
  Send("mech", before);  // observed 10 ms ago: younger than the timeout
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
  Send("mech", Drive());
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
}

// The merged command carries the oldest observation of any node still merged,
// so a silent node whose last request observed an old State stops every
// output once that observation is command_timeout_us old, as the gateway
// does; only requests built from a State of the new epoch drive again.
TEST_F(SimHardwareTest, SilentOwnerWithAnOldObservationStopsEveryOutput) {
  const auto old = Drive();  // observed at 0 ms
  sim.step(30ms);
  Send("mech", old);  // admitted: 30 ms old, merged until 55 ms
  for (int tick = 0; tick < 3; ++tick) {
    Send("other", Drive("other"));
    sim.step(5ms);
  }
  ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  ASSERT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  const auto before = Drive("other");
  Send("other", before);
  sim.step(5ms);  // 50 ms: the merged observation is 50 ms old
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("other", "other_led"));
  EXPECT_EQ(hw.applied_pwm("other", "other_servo"), std::nullopt);

  Send("other", before);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kNeutral);
  Send("other", Drive("other"));
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
}

// The merged-observation check is the gateway's, on its tick: an inspection
// at the instant a merged observation turns command_timeout_us old, between
// ticks, stops nothing when that owner has left the merge by the next tick.
TEST_F(SimHardwareTest, InspectionBetweenTicksNeverInvalidates) {
  sim.step(5ms);
  hw.set_gateway_clock(0ms, 3ms);  // States sampled 3 ms before each tick
  sim.step(5ms);
  const auto old = Drive();  // observed at gateway 7 ms
  sim.step(22ms);
  Send("mech", old);  // 32 ms: merged through 57 ms, when 7 ms is 50 ms old
  sim.step(25ms);
  Send("other", Drive("other"));
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  sim.step(3ms);  // 60 ms: the tick finds mech already out of the merge
  EXPECT_EQ(State().epoch, 1u);
  EXPECT_EQ(hw.applied_motor("other", "motor").mode, Mode::kVelocity);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
}

TEST_F(SimHardwareTest, LatestRequestNeutralizesOmittedOutputsButPreservesRaw) {
  Send("mech", Drive());
  sim.step(5ms);
  ASSERT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kVelocity);
  ASSERT_TRUE(hw.applied_digital_output("mech", "led"));
  ASSERT_EQ(hw.applied_pwm("mech", "servo"), 0.75);

  auto command = Drive();
  command.count = 1;
  command.motors[0].demand = 11.0;
  command.digital_output_count = 0;
  command.pwm_output_count = 0;
  Send("mech", command);
  sim.step(5ms);
  EXPECT_DOUBLE_EQ(hw.applied_motor("mech", "braked").demand, 11.0);
  EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
  EXPECT_EQ(hw.motor_request("mech", "coasting").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "coasting").demand, 40.0);
  EXPECT_TRUE(hw.digital_output("mech", "led"));
  EXPECT_EQ(hw.pwm("mech", "servo"), 0.75);
  EXPECT_FALSE(State().digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(State().pwm_outputs[0].output, 0.0);

  command.count = 0;
  Send("mech", command);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "braked").demand, 11.0);
}

// A PWM request is off (no pulse) or a pulse, and a pulse of 0 is the centre
// pulse, not off: inspection keeps them apart, while the State's sample
// reads 0 for both, as the RoboRIO's PWM::GetSpeed does.
// REQ-SAFE-03
TEST_F(SimHardwareTest, PwmOffIsNoPulseAndAPulseOfZeroIsCentre) {
  auto command = Drive();
  command.pwm_outputs[0].output = 0.0;
  Send("mech", command);
  sim.step(5ms);
  EXPECT_EQ(hw.pwm("mech", "servo"), 0.0);
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), 0.0);

  command = Drive();
  command.pwm_outputs[0] = {.id = command.pwm_outputs[0].id};
  Send("mech", command);
  sim.step(5ms);
  EXPECT_EQ(hw.pwm("mech", "servo"), std::nullopt);
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
  EXPECT_TRUE(State().pwm_outputs[0].valid);
  EXPECT_EQ(State().pwm_outputs[0].output, 0.0);
}

// Disabled hardware applies neutral, so even ideal motors decay instead of
// following the raw request it keeps.
TEST_F(SimHardwareTest, DisableNeutralizesAppliedOutputsWithoutChangingRaw) {
  hw.ideal_motors();
  Send("mech", Drive());
  sim.step(5ms);
  ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  ASSERT_DOUBLE_EQ(Motor("braked").velocity_rps, 40.0);
  ASSERT_DOUBLE_EQ(Motor("coasting").velocity_rps, 40.0);
  hw.enable(false);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
  EXPECT_EQ(hw.motor_request("mech", "braked").mode, Mode::kVelocity);
  EXPECT_TRUE(hw.digital_output("mech", "led"));
  EXPECT_EQ(hw.pwm("mech", "servo"), 0.75);
  sim.step(5ms);
  EXPECT_NEAR(Motor("braked").velocity_rps, 36.0, 1e-12);
  EXPECT_NEAR(Motor("coasting").velocity_rps, 39.8, 1e-12);
  EXPECT_FALSE(State().digital_outputs[0].value);
  EXPECT_DOUBLE_EQ(State().pwm_outputs[0].output, 0.0);
}

TEST_F(SimHardwareTest, ExplicitNeutralDecaysBrakeFasterThanCoast) {
  hw.ideal_motors();
  Send("mech", Drive());
  sim.step(5ms);
  const auto braked = Motor("braked");
  const auto coasting = Motor("coasting");
  ASSERT_DOUBLE_EQ(braked.velocity_rps, 40.0);
  ASSERT_DOUBLE_EQ(coasting.velocity_rps, 40.0);

  auto command = Drive();
  for (std::size_t i = 0; i < command.count; ++i) {
    command.motors[i].mode = Mode::kNeutral;
    command.motors[i].demand = 0.0;
  }
  Send("mech", command);
  sim.step(5ms);
  EXPECT_NEAR(Motor("braked").velocity_rps, 40.0 * (1.0 - 0.005 / 0.05), 1e-12);
  EXPECT_NEAR(Motor("coasting").velocity_rps, 40.0 * (1.0 - 0.005 / 1.0),
              1e-12);
  EXPECT_NEAR(Motor("braked").position_rot, braked.position_rot + 36.0 * 0.005,
              1e-12);
  EXPECT_GT(Motor("coasting").position_rot, coasting.position_rot);
  EXPECT_EQ(hw.motor_request("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  sim.step(500ms);  // 101 brake ticks: 40 * 0.9^101 < 0.01 rps snaps to 0.
  EXPECT_DOUBLE_EQ(Motor("braked").velocity_rps, 0.0);
  EXPECT_GT(Motor("coasting").velocity_rps, 20.0);  // ~40 * 0.995^101
}

TEST_F(SimHardwareTest, NeutralDecaysEvenBeforeAnyMotorRequest) {
  hw.ideal_motors();
  hw.set_motor("mech", "braked", 1.0, -40.0);
  hw.set_motor("mech", "coasting", 1.0, 40.0);
  sim.step(5ms);
  EXPECT_NEAR(Motor("braked").velocity_rps, -36.0, 1e-12);
  EXPECT_NEAR(Motor("braked").position_rot, 1.0 - 36.0 * 0.005, 1e-12);
  EXPECT_GT(Motor("coasting").velocity_rps, 39.0);
  EXPECT_GT(Motor("coasting").position_rot, 1.0);
}

TEST_F(SimHardwareTest, ZeroVelocityIsAnActiveStopRatherThanNeutralDecay) {
  hw.ideal_motors();
  Send("mech", Drive());
  sim.step(5ms);
  const auto position = Motor("braked").position_rot;
  auto command = Drive();
  command.motors[0].demand = 0.0;
  command.motors[1].mode = Mode::kNeutral;
  command.motors[1].demand = 0.0;
  Send("mech", command);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(Motor("braked").velocity_rps, 0.0);
  EXPECT_DOUBLE_EQ(Motor("braked").position_rot, position);
  EXPECT_GT(Motor("coasting").velocity_rps, 39.0);
}

TEST_F(SimHardwareTest, ResetAndRebootRefuseRequestsAsTheGatewayDoes) {
  Send("mech", Drive());
  sim.step(5ms);
  ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
  const hardware::Command before_reset = Drive();
  hw.reset_device("mech", "braked");
  sim.step(5ms);  // the first of two masking States
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kVelocity);
  sim.step(5ms);  // the second
  const hardware::Command while_masked = Drive();
  sim.step(5ms);  // restored
  ASSERT_TRUE(Motor("braked").valid);
  // A request observed before the reset, or on the last State that masked
  // the motor, never drives it.
  Send("mech", before_reset);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kVelocity);
  Send("mech", while_masked);
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  Send("mech", Drive());
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);

  // A request built from the previous boot's State is ignored.
  hardware::Command old_boot = Drive();
  old_boot.motors[0].demand = 10.0;
  hw.reboot();  // the rebooted gateway starts neutral
  EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
  sim.step(5ms);
  Send("mech", old_boot);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "braked").demand, 40.0);

  EXPECT_THROW(hw.reset_device("mech", "led"), std::invalid_argument);
}

// REQ-SAFE-22: the gateway's feedback age bound (hardware::FeedbackFresh),
// applied here too: a motor or CAN sensor whose position or velocity sample
// is command_timeout_us (50 ms here) old or older, or of unknown age, is
// invalid in the State; a microsecond younger is valid. Only that device.
TEST_F(SimHardwareTest, FeedbackAsOldAsTheCommandTimeoutIsInvalid) {
  constexpr std::uint32_t kUnknown = std::numeric_limits<std::uint32_t>::max();
  struct Case {
    std::uint32_t position_age_us;
    std::uint32_t velocity_age_us;
    bool valid;
  };
  for (const Case c : {Case{49'999, 49'999, true}, Case{50'000, 0, false},
                       Case{0, 50'000, false}, Case{kUnknown, 0, false},
                       Case{0, kUnknown, false}}) {
    SCOPED_TRACE(std::to_string(c.position_age_us) + " " +
                 std::to_string(c.velocity_age_us));
    hw.set_motor("mech", "braked", 1.0, 2.0, c.position_age_us,
                 c.velocity_age_us);
    hw.set_cancoder("mech", "angle", 0.25, 0.5, c.position_age_us,
                    c.velocity_age_us);
    sim.step(5ms);
    EXPECT_EQ(Motor("braked").valid, c.valid);
    EXPECT_EQ(Sensor("angle").valid, c.valid);
    EXPECT_TRUE(Motor("coasting").valid);
  }
}

// REQ-SAFE-22: as on the gateway, a motor that cannot drive in a State (its
// feedback disconnected or too old, its remote CANcoder's, or a follower's
// master's) applies neutral from that tick, with no new request, and so does
// a request built while it could not; the others keep driving in the same
// epoch. A follower's sample reads invalid while its master's does, as the
// gateway publishes it. After recovery the request in force, or one observed
// on the last State that showed it unable, still leaves it neutral; one
// observing a later State drives it.
TEST_F(SimHardwareTest, AMotorThatCannotDriveIsNeutralFromThatTick) {
  struct Case {
    const char* name;
    std::function<void(bool)> lose;
    std::vector<std::string_view> unable;
  };
  const std::vector<Case> cases = {
      {"disconnected",
       [&](bool lost) { hw.set_connected("mech", "braked", !lost); },
       {"braked", "follower"}},
      {"aged",
       [&](bool lost) {
         hw.set_motor("mech", "braked", 0, 0, lost ? 50'000 : 0, 0);
       },
       {"braked", "follower"}},
      {"remote CANcoder aged",
       [&](bool lost) {
         hw.set_cancoder("mech", "angle", 0, 0, lost ? 50'000 : 0, 0);
       },
       {"remote"}},
  };
  const auto expect = [&](std::string_view motor, Mode mode) {
    EXPECT_EQ(hw.applied_motor("mech", motor).mode, mode) << motor;
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    Send("mech", Drive());
    for (const auto motor : {"braked", "follower", "remote"}) {
      expect(motor, Mode::kVelocity);
    }
    const std::uint64_t epoch = State().epoch;
    c.lose(true);
    sim.step(5ms);  // the first State that shows it
    EXPECT_EQ(Motor("follower").valid, Motor("braked").valid);
    for (const auto motor : c.unable) expect(motor, Mode::kNeutral);
    expect("coasting", Mode::kVelocity);
    EXPECT_EQ(State().epoch, epoch);
    const hardware::Command while_unable = Drive();
    Send("mech", while_unable);
    for (const auto motor : c.unable) expect(motor, Mode::kNeutral);
    expect("coasting", Mode::kVelocity);

    c.lose(false);
    sim.step(5ms);  // recovered, the last request still in force
    for (const auto motor : c.unable) expect(motor, Mode::kNeutral);
    Send("mech", while_unable);
    for (const auto motor : c.unable) expect(motor, Mode::kNeutral);
    Send("mech", Drive());
    for (const auto motor : c.unable) expect(motor, Mode::kVelocity);
  }
}

// REQ-DEV-07: a disconnected motor's temperature is a signal that stopped
// updating, as PhoenixBackend::Read reads it: its last value while younger
// than 500 ms, then 0 (docs/DATA_FLOW.md). Its age counts from the last
// State that read the motor connected.
TEST_F(SimHardwareTest, ADisconnectedMotorsTemperatureReadsZeroAt500Ms) {
  hw.set_motor("mech", "braked", 0, 0, 0, 0, 62.5);
  sim.step(5ms);
  const std::uint64_t read_us = State().sample_time_us;
  ASSERT_DOUBLE_EQ(Motor("braked").temperature_c, 62.5);
  hw.set_connected("mech", "braked", false);
  sim.step(495ms);
  ASSERT_EQ(State().sample_time_us - read_us, 495'000u);
  EXPECT_FALSE(Motor("braked").valid);
  EXPECT_DOUBLE_EQ(Motor("braked").temperature_c, 62.5);
  sim.step(5ms);
  ASSERT_EQ(State().sample_time_us - read_us, 500'000u);
  EXPECT_DOUBLE_EQ(Motor("braked").temperature_c, 0.0);
  hw.set_connected("mech", "braked", true);
  sim.step(5ms);
  EXPECT_DOUBLE_EQ(Motor("braked").temperature_c, 62.5);
}

// REQ-DEV-07, REQ-CONTRACT-32: a disconnected motor's frames stopped, as
// PhoenixBackend::Read reads it: its FaultField's limit bits hold until that
// field is DiagnosticMaxAgeUs (50 ms at this config's 200 Hz) old, then
// clear; its position and velocity ages, and a disconnected CANcoder's, grow
// from the last State that read it connected (the age injected then, plus
// the sample time since).
// Reconnected, it reads its injected ages and switches again.
TEST_F(SimHardwareTest, ADisconnectedDeviceAgesAsPhoenixReportsIt) {
  hw.set_motor("mech", "braked", 0, 0, 3000, 1000);
  hw.set_cancoder("mech", "angle", 0, 0, 2000, 4000);
  hw.set_limit_switches("mech", "braked", true, false);
  sim.step(5ms);
  const std::uint64_t read_us = State().sample_time_us;
  ASSERT_EQ(Motor("braked").fault_flags, hardware::kMotorForwardHardLimitFlag);
  hw.set_connected("mech", "braked", false);
  hw.set_connected("mech", "angle", false);
  // The sample time steps 1 µs from 49 999 to 50 000 across one 5 ms tick:
  // the latency grows by 4999 µs, under a period.
  sim.step(45ms);
  hw.set_gateway_clock(0us, 1us);
  sim.step(5ms);
  ASSERT_EQ(State().sample_time_us - read_us, 49'999u);
  EXPECT_FALSE(Motor("braked").valid);
  EXPECT_EQ(Motor("braked").fault_flags, hardware::kMotorForwardHardLimitFlag);
  EXPECT_EQ(Motor("braked").position_age_us, 3000u + 49'999u);
  EXPECT_EQ(Motor("braked").velocity_age_us, 1000u + 49'999u);
  EXPECT_EQ(Sensor("angle").position_age_us, 2000u + 49'999u);
  EXPECT_EQ(Sensor("angle").velocity_age_us, 4000u + 49'999u);
  hw.set_gateway_clock(0us, 5000us);
  sim.step(5ms);
  ASSERT_EQ(State().sample_time_us - read_us, 50'000u);
  EXPECT_EQ(Motor("braked").fault_flags, 0u);
  EXPECT_EQ(Motor("braked").position_age_us, 3000u + 50'000u);
  EXPECT_EQ(Sensor("angle").velocity_age_us, 4000u + 50'000u);
  hw.set_connected("mech", "braked", true);
  hw.set_connected("mech", "angle", true);
  sim.step(5ms);
  EXPECT_EQ(Motor("braked").fault_flags, hardware::kMotorForwardHardLimitFlag);
  EXPECT_EQ(Motor("braked").position_age_us, 3000u);
  EXPECT_EQ(Sensor("angle").velocity_age_us, 4000u);
}

// REQ-DEV-07, REQ-CONTRACT-32: on a slow status bus the limit bits of a
// disconnected motor clear at the bound PhoenixBackend::Read and
// PhysicsSimBackend use, DiagnosticMaxAgeUs(status_hz) (250 ms at 10 Hz),
// not at the 50 ms of a 50 Hz bus.
TEST(SimHardwareDiagnosticAge, ASlowBusHoldsLimitBitsForItsScaledBound) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 400000
status_hz = 10.0
[subsystems.mech.motors.braked]
can_id = 1
[subsystems.mech.motors.other]
can_id = 2
)");
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto id =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "braked");
  const auto flags = [&] {
    const auto state = LatestState(sim);
    for (std::size_t i = 0; i < state.motor_count; ++i) {
      if (state.motors[i].id == id) return state.motors[i].fault_flags;
    }
    ADD_FAILURE() << "no sample of motor braked";
    return ~0u;
  };
  SimHardware hw{sim};
  sim.step(0ms);
  hw.enable();
  hw.set_limit_switches("mech", "braked", true, false);
  sim.step(5ms);
  const std::uint64_t read_us = LatestState(sim).sample_time_us;
  ASSERT_EQ(flags(), hardware::kMotorForwardHardLimitFlag);
  ASSERT_EQ(hardware::DiagnosticMaxAgeUs(10.0), 250'000u);
  hw.set_connected("mech", "braked", false);
  // As in ADisconnectedDeviceAgesAsPhoenixReportsIt: 1 µs of latency puts
  // the sample 1 µs before the bound.
  sim.step(245ms);
  hw.set_gateway_clock(0us, 1us);
  sim.step(5ms);
  ASSERT_EQ(LatestState(sim).sample_time_us - read_us, 249'999u);
  EXPECT_EQ(flags(), hardware::kMotorForwardHardLimitFlag);
  hw.set_gateway_clock(0us, 5000us);
  sim.step(5ms);
  ASSERT_EQ(LatestState(sim).sample_time_us - read_us, 250'000u);
  EXPECT_EQ(flags(), 0u);
}

// REQ-DEV-07: a rebooted RoboRIO has never received a frame from a device
// that has been disconnected since before the reboot: its temperature reads
// 0, its limit bits clear and its ages are unknown at once.
TEST_F(SimHardwareTest, ARebootForgetsADisconnectedMotorsLastSample) {
  hw.set_motor("mech", "braked", 0, 0, 0, 0, 62.5);
  hw.set_limit_switches("mech", "braked", true, true);
  sim.step(5ms);
  ASSERT_DOUBLE_EQ(Motor("braked").temperature_c, 62.5);
  hw.set_connected("mech", "braked", false);
  hw.reboot();
  sim.step(5ms);
  EXPECT_DOUBLE_EQ(Motor("braked").temperature_c, 0.0);
  EXPECT_EQ(Motor("braked").fault_flags, 0u);
  EXPECT_EQ(Motor("braked").position_age_us,
            std::numeric_limits<std::uint32_t>::max());
}

// The RoboRIO reports a CANcoder's absolute position with
// AbsoluteSensorDiscontinuityPoint = 0.5, so in [-0.5, 0.5) rotations;
// set_cancoder's position goes out wrapped the same way.
TEST_F(SimHardwareTest, CancoderPositionWrapsAsTheRoboRioReportsIt) {
  struct Case {
    double set;
    double reported;
  };
  for (const Case c : {Case{0.25, 0.25}, Case{0.75, -0.25}, Case{0.5, -0.5},
                       Case{-0.5, -0.5}, Case{-0.75, 0.25}, Case{2.25, 0.25}}) {
    SCOPED_TRACE(c.set);
    hw.set_cancoder("mech", "angle", c.set, 1.0);
    sim.step(5ms);
    EXPECT_DOUBLE_EQ(Sensor("angle").position_rot, c.reported);
    EXPECT_DOUBLE_EQ(Sensor("angle").velocity_rps, 1.0);
  }
}

// REQ-SAFE-22, REQ-SAFE-18: as on the gateway (Gateway::Tick), the State
// that finds every motor and CAN sensor invalid raises kHardwareFault and
// starts a new epoch, every output goes neutral, including digital and PWM
// outputs no feedback gates, and the node's robot_enabled() falls. An invalid
// sample reads zero. When feedback returns, the fault clears in the same
// epoch and a request built from a State after it drives again.
TEST(SimHardwareTotalLoss, LosingEveryFeedbackSampleFaultsAndNeutralizesAll) {
  struct Other {
    explicit Other(Node& n)
        : node{n},
          motor{n, "motor"},
          led{n, "other_led"},
          servo{n, "other_servo"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      enabled = robot_enabled(node);
      motor.set_voltage(3.0);
      led.set(true);
      servo.set(0.5);
    }
    Node& node;
    Motor motor;
    DigitalOutput led;
    PwmOutput servo;
    bool enabled = false;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& other = sim.add<Other>("other");
  SimHardware hw{sim};
  hw.enable();
  hw.set_motor("other", "motor", 2.0, 3.0, 0, 0, 30.0, 4.0, 5.0);
  const auto state = [&] {
    const auto packet = sim.latest<hardware::Packet>(hardware::kStateTopic);
    hardware::State s{};
    if (packet) {
      EXPECT_TRUE(hardware::Decode(packet->bytes(), s));
    }
    return s;
  };
  const auto faulted = [&] {
    return (state().flags & hardware::kHardwareFault) != 0;
  };
  const auto expect_outputs = [&](bool driving) {
    EXPECT_EQ(hw.applied_motor("other", "motor").mode,
              driving ? Mode::kVoltage : Mode::kNeutral);
    EXPECT_EQ(hw.applied_digital_output("other", "other_led"), driving);
    EXPECT_EQ(hw.applied_pwm("other", "other_servo"),
              driving ? std::optional{0.5} : std::nullopt);
  };
  sim.step(20ms);
  ASSERT_TRUE(other.enabled);
  ASSERT_FALSE(faulted());
  expect_outputs(true);
  const std::uint64_t epoch = state().epoch;

  // Every motor and the CANcoder: one aged, the rest disconnected.
  hw.set_motor("other", "motor", 2.0, 3.0, 50'000, 0, 30.0, 4.0, 5.0);
  for (const auto device :
       {"braked", "coasting", "remote", "follower", "angle"}) {
    hw.set_connected("mech", device, false);
  }
  sim.step(5ms);  // the State that finds total loss
  EXPECT_TRUE(faulted());
  EXPECT_EQ(state().epoch, epoch + 1);
  const std::uint16_t aged_id = detail::HardwareAccess::device_id(
      config::ParseRobotConfig(detail::SimAccess::config_path(sim)), "other",
      Kind::kMotor, "motor");
  hardware::MotorSample aged{.valid = true};
  for (std::size_t i = 0; i < state().motor_count; ++i) {
    if (state().motors[i].id == aged_id) aged = state().motors[i];
  }
  EXPECT_FALSE(aged.valid);
  EXPECT_EQ(aged.position_rot, 0.0);
  EXPECT_EQ(aged.velocity_rps, 0.0);
  EXPECT_EQ(aged.stator_current_a, 0.0);
  EXPECT_EQ(aged.supply_current_a, 0.0);
  expect_outputs(false);
  sim.step(10ms);  // every output stays neutral while the fault holds
  EXPECT_FALSE(other.enabled);
  expect_outputs(false);
  for (const auto& sample : state().digital_outputs) EXPECT_FALSE(sample.value);
  for (const auto& sample : state().pwm_outputs) {
    EXPECT_DOUBLE_EQ(sample.output, 0.0);
  }
  EXPECT_EQ(state().epoch, epoch + 1);  // one new epoch, not one per tick

  hw.set_motor("other", "motor", 2.0, 3.0);
  sim.step(5ms);  // recovered: no fault, same epoch
  EXPECT_FALSE(faulted());
  EXPECT_EQ(state().epoch, epoch + 1);
  sim.step(10ms);
  EXPECT_TRUE(other.enabled);
  expect_outputs(true);
}

// Whether every floating-point field encoded in a hardware::State is finite.
bool AllFinite(const hardware::State& state) {
  const auto finite = [](std::initializer_list<double> values) {
    return std::all_of(values.begin(), values.end(),
                       [](double x) { return std::isfinite(x); });
  };
  for (std::size_t i = 0; i < state.motor_count; ++i) {
    const auto& m = state.motors[i];
    if (!finite({m.position_rot, m.velocity_rps, m.voltage, m.stator_current_a,
                 m.temperature_c, m.supply_current_a})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < state.sensor_count; ++i) {
    if (!finite(
            {state.sensors[i].position_rot, state.sensors[i].velocity_rps})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < state.analog_input_count; ++i) {
    if (!finite({state.analog_inputs[i].voltage})) return false;
  }
  for (std::size_t i = 0; i < state.encoder_count; ++i) {
    if (!finite(
            {state.encoders[i].position_rot, state.encoders[i].velocity_rps})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < state.pwm_output_count; ++i) {
    if (!finite({state.pwm_outputs[i].output})) return false;
  }
  return finite(
      {state.health.battery_v, state.health.can_bus.utilization_frac});
}

// REQ-SAFE-22, REQ-CONTRACT-32, REQ-CONTRACT-43: as on the gateway
// (hardware::ReplaceNonFinite), no State SimHardware publishes carries a
// non-finite value (NaN, +Inf, -Inf) across motors, CANcoders, Pigeon2 gyros,
// analog inputs or encoders. A non-finite reading invalidates and zeroes only
// its sample (plus dependent followers / remote-CANcoder motors, or total loss
// when every motor and CAN sensor is non-finite), while non-finite motor
// effort/temperature fields read 0 without invalidating motion feedback; the
// State still decodes and unaffected devices stay valid and driving.
TEST(SimHardwareNonFinite,
     NonFiniteFeedbackSanitizesOnlyAffectedSamplesAcrossAllDevices) {
  constexpr std::string_view kAllDevicesToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000

[subsystems.mech.motors.braked]
can_id = 1
brake = true
[subsystems.mech.motors.coasting]
can_id = 2
brake = false
[subsystems.mech.motors.remote]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "angle"
[subsystems.mech.motors.follower]
can_id = 6
follow = "braked"
[subsystems.mech.sensors.angle]
type = "CANcoder"
can_id = 4
[subsystems.mech.sensors.gyro]
type = "Pigeon2"
can_id = 7
[subsystems.mech.analog_inputs.pressure]
channel = 0
[subsystems.mech.encoders.wheel]
type = "DutyCycleEncoder"
dio = 2
[subsystems.mech.pwm_outputs.servo]
channel = 0
)";
  struct Mech {
    explicit Mech(Node& n)
        : node{n},
          braked{n, "braked"},
          coasting{n, "coasting"},
          remote{n, "remote"},
          follower{n, "follower"},
          angle{n, "angle"},
          gyro{n, "gyro"},
          pressure{n, "pressure"},
          wheel{n, "wheel"},
          servo{n, "servo"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      enabled = robot_enabled(node);
      braked.set_duty_cycle(0.4);
      coasting.set_duty_cycle(0.3);
      remote.set_duty_cycle(0.2);
      servo.set(0.5);
    }
    Node& node;
    Motor braked, coasting, remote, follower;
    CANcoder angle;
    Gyro gyro;
    AnalogInput pressure;
    Encoder wheel;
    PwmOutput servo;
    bool enabled = false;
  };

  constexpr std::array<std::pair<const char*, double>, 3> kSentinels = {{
      {"NaN", std::numeric_limits<double>::quiet_NaN()},
      {"+Inf", std::numeric_limits<double>::infinity()},
      {"-Inf", -std::numeric_limits<double>::infinity()},
  }};

  enum class Case {
    kMotorPosition,
    kMotorVelocity,
    kMotorEffortAndTemp,
    kCANcoderPosition,
    kCANcoderVelocity,
    kPigeon2Yaw,
    kPigeon2YawRate,
    kAnalogInput,
    kEncoderPosition,
    kEncoderVelocity,
    kAllMotionTotalLoss,
  };
  constexpr std::array<std::pair<const char*, Case>, 11> kCases = {{
      {"motor position", Case::kMotorPosition},
      {"motor velocity", Case::kMotorVelocity},
      {"motor effort/temp", Case::kMotorEffortAndTemp},
      {"CANcoder position", Case::kCANcoderPosition},
      {"CANcoder velocity", Case::kCANcoderVelocity},
      {"Pigeon2 yaw", Case::kPigeon2Yaw},
      {"Pigeon2 yaw_rate", Case::kPigeon2YawRate},
      {"analog input", Case::kAnalogInput},
      {"encoder position", Case::kEncoderPosition},
      {"encoder velocity", Case::kEncoderVelocity},
      {"every motor and CAN sensor", Case::kAllMotionTotalLoss},
  }};

  for (const auto& [sentinel_name, bad] : kSentinels) {
    SCOPED_TRACE(sentinel_name);
    for (const auto& [case_name, test_case] : kCases) {
      SCOPED_TRACE(case_name);
      auto sim = Sim::FromToml(kAllDevicesToml);
      const auto config =
          config::ParseRobotConfig(detail::SimAccess::config_path(sim));
      auto& mech = sim.add<Mech>("mech");
      SimHardware hw{sim};
      hw.enable();
      hw.set_motor("mech", "braked", 2.0, 3.0, 0, 0, 30.0, 4.0, 5.0);
      hw.set_motor("mech", "coasting", 1.5, -0.5, 0, 0, 28.0, 2.0, 3.0);
      hw.set_motor("mech", "remote", 0.5, 1.0, 0, 0, 25.0, 1.0, 1.5);
      hw.set_motor("mech", "follower", 2.0, 3.0, 0, 0, 29.0, 3.5, 4.5);
      hw.set_cancoder("mech", "angle", 0.25, 0.75);
      hw.set_gyro("mech", "gyro", 1.25, -0.25);
      hw.set_analog_input("mech", "pressure", 2.5);
      hw.set_encoder("mech", "wheel", 4.0, 1.5);
      sim.step(20ms);
      ASSERT_TRUE(mech.enabled);
      ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kDutyCycle);
      ASSERT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kDutyCycle);
      ASSERT_EQ(hw.applied_motor("mech", "remote").mode, Mode::kDutyCycle);
      ASSERT_EQ(hw.applied_pwm("mech", "servo"), 0.5);

      const auto id_of = [&](Kind kind, std::string_view device) {
        return detail::HardwareAccess::device_id(config, "mech", kind, device);
      };
      const auto motor_sample = [&](const hardware::State& s,
                                    std::string_view device) {
        const auto id = id_of(Kind::kMotor, device);
        for (std::size_t i = 0; i < s.motor_count; ++i) {
          if (s.motors[i].id == id) return s.motors[i];
        }
        ADD_FAILURE() << "missing motor sample " << device;
        return hardware::MotorSample{};
      };
      const auto sensor_sample = [&](const hardware::State& s, Kind kind,
                                     std::string_view device) {
        const auto id = id_of(kind, device);
        for (std::size_t i = 0; i < s.sensor_count; ++i) {
          if (s.sensors[i].id == id) return s.sensors[i];
        }
        ADD_FAILURE() << "missing sensor sample " << device;
        return hardware::SensorSample{};
      };

      switch (test_case) {
        case Case::kMotorPosition:
          hw.set_motor("mech", "braked", bad, 3.0, 0, 0, 30.0, 4.0, 5.0);
          break;
        case Case::kMotorVelocity:
          hw.set_motor("mech", "braked", 2.0, bad, 0, 0, 30.0, 4.0, 5.0);
          break;
        case Case::kMotorEffortAndTemp:
          hw.set_motor("mech", "coasting", 1.5, -0.5, 0, 0, bad, bad, bad);
          break;
        case Case::kCANcoderPosition:
          hw.set_cancoder("mech", "angle", bad, 0.75);
          break;
        case Case::kCANcoderVelocity:
          hw.set_cancoder("mech", "angle", 0.25, bad);
          break;
        case Case::kPigeon2Yaw:
          hw.set_gyro("mech", "gyro", bad, -0.25);
          break;
        case Case::kPigeon2YawRate:
          hw.set_gyro("mech", "gyro", 1.25, bad);
          break;
        case Case::kAnalogInput:
          hw.set_analog_input("mech", "pressure", bad);
          break;
        case Case::kEncoderPosition:
          hw.set_encoder("mech", "wheel", bad, 1.5);
          break;
        case Case::kEncoderVelocity:
          hw.set_encoder("mech", "wheel", 4.0, bad);
          break;
        case Case::kAllMotionTotalLoss:
          hw.set_motor("mech", "braked", bad, 3.0);
          hw.set_motor("mech", "coasting", 1.5, bad);
          hw.set_motor("mech", "remote", bad, 1.0);
          hw.set_motor("mech", "follower", 2.0, bad);
          hw.set_cancoder("mech", "angle", bad, 0.75);
          hw.set_gyro("mech", "gyro", 1.25, bad);
          break;
      }

      // Step twice command_timeout_us: a State that failed to decode would drop
      // robot_enabled() rather than keeping unaffected devices live.
      sim.step(100ms);
      const hardware::State state = LatestState(sim);
      EXPECT_TRUE(AllFinite(state));

      if (test_case == Case::kAllMotionTotalLoss) {
        EXPECT_NE(state.flags & hardware::kHardwareFault, 0u);
        for (std::size_t i = 0; i < state.motor_count; ++i) {
          EXPECT_FALSE(state.motors[i].valid);
          EXPECT_DOUBLE_EQ(state.motors[i].position_rot, 0.0);
          EXPECT_DOUBLE_EQ(state.motors[i].velocity_rps, 0.0);
          EXPECT_DOUBLE_EQ(state.motors[i].stator_current_a, 0.0);
          EXPECT_DOUBLE_EQ(state.motors[i].supply_current_a, 0.0);
        }
        for (std::size_t i = 0; i < state.sensor_count; ++i) {
          EXPECT_FALSE(state.sensors[i].valid);
          EXPECT_DOUBLE_EQ(state.sensors[i].position_rot, 0.0);
          EXPECT_DOUBLE_EQ(state.sensors[i].velocity_rps, 0.0);
        }
        EXPECT_FALSE(mech.enabled);
        EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
        EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kNeutral);
        EXPECT_EQ(hw.applied_motor("mech", "remote").mode, Mode::kNeutral);
        EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
        continue;
      }

      EXPECT_EQ(state.flags & hardware::kHardwareFault, 0u);
      EXPECT_TRUE(mech.enabled);

      const bool bad_braked = test_case == Case::kMotorPosition ||
                              test_case == Case::kMotorVelocity;
      const auto braked_s = motor_sample(state, "braked");
      const auto follower_s = motor_sample(state, "follower");
      EXPECT_EQ(braked_s.valid, !bad_braked);
      EXPECT_EQ(follower_s.valid, !bad_braked);
      EXPECT_EQ(mech.braked.connected(), !bad_braked);
      EXPECT_EQ(mech.follower.connected(), !bad_braked);
      if (bad_braked) {
        EXPECT_DOUBLE_EQ(braked_s.position_rot, 0.0);
        EXPECT_DOUBLE_EQ(braked_s.velocity_rps, 0.0);
        EXPECT_DOUBLE_EQ(braked_s.voltage, 0.0);
        EXPECT_DOUBLE_EQ(braked_s.stator_current_a, 0.0);
        EXPECT_DOUBLE_EQ(braked_s.supply_current_a, 0.0);
        EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
      } else {
        EXPECT_DOUBLE_EQ(braked_s.position_rot, 2.0);
        EXPECT_DOUBLE_EQ(braked_s.velocity_rps, 3.0);
        EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kDutyCycle);
      }

      const auto coasting_s = motor_sample(state, "coasting");
      EXPECT_TRUE(coasting_s.valid);
      EXPECT_TRUE(mech.coasting.connected());
      EXPECT_DOUBLE_EQ(coasting_s.position_rot, 1.5);
      EXPECT_DOUBLE_EQ(coasting_s.velocity_rps, -0.5);
      EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kDutyCycle);
      if (test_case == Case::kMotorEffortAndTemp) {
        EXPECT_DOUBLE_EQ(coasting_s.temperature_c, 0.0);
        EXPECT_DOUBLE_EQ(coasting_s.supply_current_a, 0.0);
        EXPECT_DOUBLE_EQ(coasting_s.stator_current_a, 0.0);
        EXPECT_DOUBLE_EQ(mech.coasting.temperature_c(), 0.0);
        EXPECT_DOUBLE_EQ(mech.coasting.supply_current_a(), 0.0);
        EXPECT_DOUBLE_EQ(mech.coasting.current(), 0.0);
      }

      const bool bad_cancoder = test_case == Case::kCANcoderPosition ||
                                test_case == Case::kCANcoderVelocity;
      const auto angle_s = sensor_sample(state, Kind::kCANcoder, "angle");
      EXPECT_EQ(angle_s.valid, !bad_cancoder);
      EXPECT_EQ(mech.angle.connected(), !bad_cancoder);
      if (bad_cancoder) {
        EXPECT_DOUBLE_EQ(angle_s.position_rot, 0.0);
        EXPECT_DOUBLE_EQ(angle_s.velocity_rps, 0.0);
        EXPECT_EQ(hw.applied_motor("mech", "remote").mode, Mode::kNeutral);
      } else {
        EXPECT_DOUBLE_EQ(angle_s.position_rot, 0.25);
        EXPECT_DOUBLE_EQ(angle_s.velocity_rps, 0.75);
        EXPECT_EQ(hw.applied_motor("mech", "remote").mode, Mode::kDutyCycle);
      }

      const bool bad_gyro =
          test_case == Case::kPigeon2Yaw || test_case == Case::kPigeon2YawRate;
      const auto gyro_s = sensor_sample(state, Kind::kGyro, "gyro");
      EXPECT_EQ(gyro_s.valid, !bad_gyro);
      EXPECT_EQ(mech.gyro.connected(), !bad_gyro);
      if (bad_gyro) {
        EXPECT_DOUBLE_EQ(gyro_s.position_rot, 0.0);
        EXPECT_DOUBLE_EQ(gyro_s.velocity_rps, 0.0);
      } else {
        EXPECT_DOUBLE_EQ(gyro_s.position_rot, 1.25);
        EXPECT_DOUBLE_EQ(gyro_s.velocity_rps, -0.25);
      }

      const bool bad_analog = test_case == Case::kAnalogInput;
      ASSERT_EQ(state.analog_input_count, 1u);
      EXPECT_EQ(state.analog_inputs[0].valid, !bad_analog);
      EXPECT_EQ(mech.pressure.connected(), !bad_analog);
      EXPECT_DOUBLE_EQ(state.analog_inputs[0].voltage, bad_analog ? 0.0 : 2.5);
      EXPECT_DOUBLE_EQ(mech.pressure.voltage(), bad_analog ? 0.0 : 2.5);

      const bool bad_encoder = test_case == Case::kEncoderPosition ||
                               test_case == Case::kEncoderVelocity;
      ASSERT_EQ(state.encoder_count, 1u);
      EXPECT_EQ(state.encoders[0].valid, !bad_encoder);
      EXPECT_EQ(mech.wheel.connected(), !bad_encoder);
      EXPECT_DOUBLE_EQ(state.encoders[0].position_rot, bad_encoder ? 0.0 : 4.0);
      EXPECT_DOUBLE_EQ(state.encoders[0].velocity_rps, bad_encoder ? 0.0 : 1.5);
    }
  }
}

// REQ-SAFE-03, REQ-SAFE-04, REQ-CONTRACT-43: non-finite motor duty-cycle and
// PWM outputs (NaN, +Inf, -Inf) fail closed on SimHardware: node setters
// neutralize only the affected motor / turn off only the affected PWM, raw
// Command packets carrying non-finite demands or PWM pulses are rejected on
// decode, and every published State remains finite and decodable.
TEST(SimHardwareNonFinite,
     NonFiniteMotorDutyCycleAndPwmCommandsFailClosedAndKeepStateFinite) {
  struct Outputs {
    explicit Outputs(Node& n)
        : braked{n, "braked"}, coasting{n, "coasting"}, servo{n, "servo"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      braked.set_duty_cycle(0.4);
      coasting.set_duty_cycle(coasting_duty);
      servo.set(servo_output);
    }
    Motor braked, coasting;
    PwmOutput servo;
    double coasting_duty = 0.3;
    double servo_output = 0.5;
  };

  constexpr std::array<std::pair<const char*, double>, 3> kSentinels = {{
      {"NaN", std::numeric_limits<double>::quiet_NaN()},
      {"+Inf", std::numeric_limits<double>::infinity()},
      {"-Inf", -std::numeric_limits<double>::infinity()},
  }};

  for (const auto& [name, bad] : kSentinels) {
    SCOPED_TRACE(name);
    // Node handle path: non-finite duty cycle neutralizes only that motor and
    // non-finite PWM turns off only that PWM, keeping the published State
    // finite.
    {
      auto sim = Sim::FromToml(kRobotToml);
      auto& out = sim.add<Outputs>("mech");
      SimHardware hw{sim};
      hw.enable();
      sim.step(20ms);
      ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kDutyCycle);
      ASSERT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kDutyCycle);
      ASSERT_EQ(hw.applied_pwm("mech", "servo"), 0.5);

      out.coasting_duty = bad;
      out.servo_output = bad;
      sim.step(15ms);
      EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kDutyCycle);
      EXPECT_DOUBLE_EQ(hw.applied_motor("mech", "braked").demand, 0.4);
      EXPECT_EQ(hw.applied_motor("mech", "coasting").mode, Mode::kNeutral);
      EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);

      const hardware::State state = LatestState(sim);
      EXPECT_TRUE(AllFinite(state));
      ASSERT_GE(state.pwm_output_count, 1u);
      EXPECT_DOUBLE_EQ(state.pwm_outputs[0].output, 0.0);
    }

    // Raw Command path: a packet carrying a non-finite motor duty-cycle demand
    // or PWM pulse is refused on decode by SimHardware::Collect so it never
    // enters applied outputs or the published State.
    {
      auto sim = Sim::FromToml(kRobotToml);
      const auto config =
          config::ParseRobotConfig(detail::SimAccess::config_path(sim));
      const auto& devices = config.subsystems.at("mech");
      SimHardware hw{sim};
      hw.enable();
      sim.step(5ms);

      const hardware::State baseline = LatestState(sim);
      SendRequest(sim, "mech", DriveAll(baseline, devices));
      sim.step(5ms);
      ASSERT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
      ASSERT_EQ(hw.applied_pwm("mech", "servo"), 0.75);

      const hardware::State active = LatestState(sim);
      hardware::Command bad_motor = DriveAll(active, devices);
      bad_motor.motors[0].mode = Mode::kDutyCycle;
      bad_motor.motors[0].demand = bad;
      hardware::Packet rejected{};
      EXPECT_EQ(hardware::Encode(bad_motor, rejected.data), 0u);

      hardware::Command bad_pwm = DriveAll(active, devices);
      bad_pwm.pwm_outputs[0].mode = hardware::PwmMode::kPulse;
      bad_pwm.pwm_outputs[0].output = bad;
      EXPECT_EQ(hardware::Encode(bad_pwm, rejected.data), 0u);

      // Corrupt the raw wire double bytes of an otherwise valid Command so
      // SimHardware::Collect's decode-side rejection is also exercised.
      const auto send_corrupted_double = [&](const hardware::Command& valid,
                                             std::size_t byte_offset,
                                             double expected_original,
                                             double corrupted_value) {
        hardware::Packet packet{};
        packet.data.fill(0);
        packet.size =
            static_cast<std::uint32_t>(hardware::Encode(valid, packet.data));
        ASSERT_GE(packet.size, byte_offset + sizeof(double));
        double encoded_value = 0.0;
        std::memcpy(&encoded_value, packet.data.data() + byte_offset,
                    sizeof(double));
        ASSERT_DOUBLE_EQ(encoded_value, expected_original);
        std::memcpy(packet.data.data() + byte_offset, &corrupted_value,
                    sizeof(double));
        sim.publish(hardware::RequestTopic("mech"), packet);
      };
      const hardware::Command base_cmd = DriveAll(active, devices);
      constexpr std::size_t kCommandHeaderBytes = hardware::kCommandBaseSize;
      constexpr std::size_t kMotorRecordBytes = 20;
      constexpr std::size_t kDigitalOutputRecordBytes = 3;
      // Motor 0 demand follows id (2) + mode (1) + slot (1).
      send_corrupted_double(base_cmd, kCommandHeaderBytes + 4, 40.0, bad);
      // PWM 0 output follows header + motors + digital outputs + id (2) + mode
      // (1).
      const std::size_t pwm0_output_offset =
          kCommandHeaderBytes + base_cmd.count * kMotorRecordBytes +
          base_cmd.digital_output_count * kDigitalOutputRecordBytes + 3;
      send_corrupted_double(base_cmd, pwm0_output_offset, 0.75, bad);

      sim.step(5ms);
      EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kVelocity);
      EXPECT_DOUBLE_EQ(hw.applied_motor("mech", "braked").demand, 40.0);
      EXPECT_EQ(hw.applied_pwm("mech", "servo"), 0.75);
      const hardware::State state = LatestState(sim);
      EXPECT_TRUE(AllFinite(state));
      ASSERT_GE(state.pwm_output_count, 1u);
      EXPECT_DOUBLE_EQ(state.pwm_outputs[0].output, 0.75);

      // The rejected non-finite commands did not renew the owner's deadline:
      // once the owner timeout elapses from the last valid request, outputs
      // neutralize and the published State remains finite.
      sim.step(25ms);
      EXPECT_EQ(hw.applied_motor("mech", "braked").mode, Mode::kNeutral);
      EXPECT_EQ(hw.applied_pwm("mech", "servo"), std::nullopt);
      const hardware::State expired = LatestState(sim);
      EXPECT_TRUE(AllFinite(expired));
      ASSERT_GE(expired.pwm_output_count, 1u);
      EXPECT_DOUBLE_EQ(expired.pwm_outputs[0].output, 0.0);
    }
  }
}

// A simulated robot has no CAN bus to read: SimHardware's /hw/status lists
// every bus the config names, "rio" first, as SIMULATED, never as a failing
// bus or an idle one, so no test under Sim raises
// alert_warning_can_bus_unread.
// REQ-OPS-20
TEST(SimHardware, ReportsEachConfiguredCanBusSimulated) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 50000

[subsystems.shooter.motors.flywheel]
can_id = 1
bus = "Shooter"
)");
  SimHardware hw{sim};
  sim.step(20ms);
  const auto status =
      sim.latest<::bridge::BridgeStatus>(::bridge::topics::kStatus);
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->can_bus_count(), 2);
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(status->can_buses()->Get(i)->read_state(),
              ::bridge::CanBusReadState::SIMULATED)
        << "slot " << i;
  }
  EXPECT_FALSE(status->alert_warning_can_bus_unread());
}

// A robot brought up before its first mechanism: a config with no motor and
// no CAN sensor loads, and with nothing whose feedback could be lost there is
// no total-loss fault (Gateway.ARobotWithNoMotorConfiguresAndEnables is the
// gateway's side), so robot_enabled() follows enable and a digital output
// drives.
// REQ-CONTRACT-35
TEST(SimHardwareTotalLoss, ARobotWithNoMotorIsNoFeedbackLoss) {
  struct Lights {
    explicit Lights(Node& n) : node{n}, led{n, "led"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      enabled = robot_enabled(node);
      led.set(true);
    }
    Node& node;
    DigitalOutput led;
    bool enabled = false;
  };
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 50000

[subsystems.lights.digital_outputs.led]
dio = 0
)");
  auto& lights = sim.add<Lights>("lights");
  SimHardware hw{sim};
  hw.enable();
  sim.step(20ms);
  EXPECT_EQ(LatestState(sim).flags & hardware::kHardwareFault, 0u);
  EXPECT_TRUE(lights.enabled);
  EXPECT_TRUE(hw.applied_digital_output("lights", "led"));
}

// REQ-SAFE-22, REQ-DEV-07: the gateway judges total loss on the State as
// published, after it masks a follower of an invalid master or the motor a
// reset CANcoder feeds. With such a pair as the only CAN devices,
// disconnecting the master or resetting the CANcoder leaves no valid sample:
// the dependent reads invalid, the State carries kHardwareFault and a new
// epoch, and the digital output goes neutral. The gateway's side of the same
// two scenarios: Gateway.EverySampleMaskedIsTotalLoss.
TEST(SimHardwareTotalLoss, EverySampleMaskedIsTotalLoss) {
  struct Case {
    const char* name;
    std::string_view toml;
    const char* lost;       // disconnected (a motor) or reset (a CANcoder)
    const char* dependent;  // masked with it by the gateway
  };
  constexpr std::string_view kFollowed = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.master]
can_id = 1
[subsystems.mech.motors.follower]
can_id = 2
follow = "master"
[subsystems.mech.digital_outputs.led]
dio = 0
)";
  constexpr std::string_view kRemote = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.sensors.angle]
type = "CANcoder"
can_id = 4
[subsystems.mech.motors.remote]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "angle"
[subsystems.mech.digital_outputs.led]
dio = 0
)";
  for (const Case& c :
       {Case{"master disconnected", kFollowed, "master", "follower"},
        Case{"remote CANcoder reset", kRemote, "angle", "remote"}}) {
    SCOPED_TRACE(c.name);
    auto sim = Sim::FromToml(c.toml);
    const auto config =
        config::ParseRobotConfig(detail::SimAccess::config_path(sim));
    const auto& devices = config.subsystems.at("mech");
    SimHardware hw{sim};
    hw.enable();
    sim.step(0ms);
    SendRequest(sim, "mech", DriveAll(LatestState(sim), devices));
    sim.step(5ms);
    ASSERT_TRUE(hw.applied_digital_output("mech", "led"));
    const std::uint64_t epoch = LatestState(sim).epoch;

    if (std::string_view{c.lost} == "master") {
      hw.set_connected("mech", c.lost, false);
    } else {
      hw.reset_device("mech", c.lost);
    }
    sim.step(5ms);
    const auto state = LatestState(sim);
    const auto dependent = detail::HardwareAccess::device_id(
        config, "mech", Kind::kMotor, c.dependent);
    for (std::size_t i = 0; i < state.motor_count; ++i) {
      if (state.motors[i].id == dependent) {
        EXPECT_FALSE(state.motors[i].valid) << c.dependent;
      }
    }
    EXPECT_NE(state.flags & hardware::kHardwareFault, 0u);
    EXPECT_EQ(state.epoch, epoch + 1);
    EXPECT_FALSE(hw.applied_digital_output("mech", "led"));
  }
}

// REQ-SAFE-22: followers resolve as Gateway::Accept resolves them. A
// follower applies its master's mode whatever it was sent itself, neutral
// while the pair may not drive, and its ideal axis moves with its master's,
// sign-opposed for oppose_master.
TEST(SimHardwareFollowers, AFollowerAppliesItsMastersModeNotItsOwn) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.master]
can_id = 1
[subsystems.mech.motors.same]
can_id = 2
follow = "master"
[subsystems.mech.motors.opposed]
can_id = 3
follow = "master"
oppose_master = true
)";
  auto sim = Sim::FromToml(kToml);
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto& devices = config.subsystems.at("mech");
  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  sim.step(0ms);
  const auto id = [&](std::string_view motor) {
    return detail::HardwareAccess::device_id(config, "mech", Kind::kMotor,
                                             motor);
  };
  const auto velocity = [&](std::string_view motor) {
    const auto state = LatestState(sim);
    for (std::size_t i = 0; i < state.motor_count; ++i) {
      if (state.motors[i].id == id(motor)) return state.motors[i].velocity_rps;
    }
    ADD_FAILURE() << "No state for motor " << motor;
    return 0.0;
  };
  // One velocity demand for the master and one for both followers, neutral
  // where it is 0.
  const auto send = [&](double master, double follower) {
    auto command = DriveAll(LatestState(sim), devices);
    for (std::size_t i = 0; i < command.count; ++i) {
      const double demand =
          command.motors[i].id == id("master") ? master : follower;
      command.motors[i].mode = demand != 0 ? Mode::kVelocity : Mode::kNeutral;
      command.motors[i].demand = demand;
    }
    SendRequest(sim, "mech", command);
  };

  // The master set, its followers left unset (neutral): they follow.
  send(40.0, 0.0);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "same").mode, Mode::kVelocity);
  EXPECT_EQ(hw.applied_motor("mech", "opposed").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(velocity("same"), 40.0);
  EXPECT_DOUBLE_EQ(velocity("opposed"), -40.0);

  // A follower's own demand with its master neutral is ignored.
  send(0.0, 20.0);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "same").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "opposed").mode, Mode::kNeutral);
  EXPECT_NE(velocity("same"), 20.0);

  // A master that may not drive leaves its followers neutral.
  send(40.0, 40.0);
  sim.step(5ms);
  ASSERT_EQ(hw.applied_motor("mech", "same").mode, Mode::kVelocity);
  hw.set_connected("mech", "master", false);
  sim.step(5ms);
  EXPECT_EQ(hw.applied_motor("mech", "same").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "opposed").mode, Mode::kNeutral);
}

// REQ-SAFE-22, REQ-SAFE-24, REQ-DEV-07: a CAN brownout resets every CAN
// device at once. The RoboRIO reads the restoring Pigeon valid, but the
// gateway masks it with the motor until the restore ends, so no State in
// between carries a valid motion sample: total loss. The State carries
// kHardwareFault and one new epoch, the node's robot_enabled() is false, and
// every output is neutral, the digital and PWM outputs no feedback gates
// included. The first State after the restore clears the fault, and the node
// drives everything again. The gateway's side:
// SimBackend.EveryDeviceResetIsTotalLoss.
TEST(SimHardwareTotalLoss, EveryDeviceResetIsTotalLossUntilTheRestoreEnds) {
  struct Mech {
    explicit Mech(Node& n)
        : node{n},
          roller{n, "roller"},
          imu{n, "imu"},
          led{n, "led"},
          servo{n, "servo"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      enabled = robot_enabled(node);
      roller.set_voltage(3.0);
      led.set(true);
      servo.set(0.5);
    }
    Node& node;
    Motor roller;
    Gyro imu;
    DigitalOutput led;
    PwmOutput servo;
    bool enabled = false;
  };
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 50000

[subsystems.mech.motors.roller]
can_id = 1
[subsystems.mech.sensors.imu]
type = "Pigeon2"
can_id = 30
[subsystems.mech.digital_outputs.led]
dio = 0
[subsystems.mech.pwm_outputs.servo]
channel = 0
)");
  auto& mech = sim.add<Mech>("mech");
  SimHardware hw{sim};
  hw.enable();
  const auto faulted = [&] {
    return (LatestState(sim).flags & hardware::kHardwareFault) != 0;
  };
  const auto expect_outputs = [&](bool driving) {
    EXPECT_EQ(hw.applied_motor("mech", "roller").mode,
              driving ? Mode::kVoltage : Mode::kNeutral);
    EXPECT_EQ(hw.applied_digital_output("mech", "led"), driving);
    EXPECT_EQ(hw.applied_pwm("mech", "servo"),
              driving ? std::optional{0.5} : std::nullopt);
  };
  sim.step(20ms);
  ASSERT_TRUE(mech.enabled);
  ASSERT_FALSE(faulted());
  expect_outputs(true);
  const std::uint64_t epoch = LatestState(sim).epoch;

  hw.reset_device("mech", "roller");
  hw.reset_device("mech", "imu");
  sim.step(5ms);  // the first of two masking States
  EXPECT_TRUE(faulted());
  EXPECT_EQ(LatestState(sim).epoch, epoch + 1);
  EXPECT_FALSE(LatestState(sim).sensors[0].valid);
  expect_outputs(false);
  sim.step(5ms);  // the second
  EXPECT_TRUE(faulted());
  EXPECT_FALSE(mech.enabled);
  expect_outputs(false);
  for (const auto& sample : LatestState(sim).digital_outputs) {
    EXPECT_FALSE(sample.value);
  }
  for (const auto& sample : LatestState(sim).pwm_outputs) {
    EXPECT_DOUBLE_EQ(sample.output, 0.0);
  }
  EXPECT_EQ(LatestState(sim).epoch, epoch + 1);  // one new epoch

  sim.step(5ms);  // restored: no fault, same epoch
  EXPECT_FALSE(faulted());
  EXPECT_EQ(LatestState(sim).epoch, epoch + 1);
  sim.step(10ms);
  EXPECT_TRUE(mech.enabled);
  expect_outputs(true);
}

// The RoboRIO observes the mode every tick, delivered or not: a disable lost
// in transit still ends the generation, so the next enabled packet is not
// mistaken for a continuation of the one before the outage.
TEST_F(SimHardwareTest, ModeChangeOnALostTickStartsANewGeneration) {
  const auto mode_since_us = [&] {
    const auto packet =
        sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
    EXPECT_TRUE(packet.has_value());
    driver_station::DriverStationData data{};
    if (packet) {
      EXPECT_TRUE(driver_station::Decode(packet->bytes(), data));
    }
    return data.mode_since_us;
  };
  driver_station::DriverStationData teleop{};
  teleop.fms.flags = driver_station::kEnabled | driver_station::kTeleop |
                     driver_station::kDsAttached;
  driver_station::DriverStationData disabled = teleop;
  disabled.fms.flags &= ~driver_station::kEnabled;

  hw.set_driver_station(teleop);
  sim.step(10ms);
  const std::uint64_t before = mode_since_us();
  ASSERT_NE(before, 0u);
  hw.set_driver_station(disabled);
  hw.lose_states(1);
  sim.step(5ms);
  hw.set_driver_station(teleop);
  sim.step(5ms);
  EXPECT_GT(mode_since_us(), before);
}

// REQ-SAFE-31: an actuator node stopped and re-added mid-run inside
// command_timeout_us (and inside the bridge's owner timeout) never drives on a
// pre-restart target even though that target is still younger than
// command_timeout_us and in the same mode generation: its subscriptions deliver
// only what is published after attach, so its first flush neutralizes the motor
// until a new target arrives. Kept stopped past the owner timeout, the bridge
// neutralizes the motor before the node is re-added, and SimHardware cleanly
// reads the restarted node's /hw/request/<node> once it returns.
TEST(SimHardwareRestart,
     RestartedActuatorNodeStaysNeutralOnPreRestartTargetAndResumesOnNewTarget) {
  struct Lift {
    explicit Lift(Node& n) : node{n}, target{n}, motor{n, "m"} {}
    void update() {
      if (const auto* goal = target.get()) {
        motor.set_duty_cycle(goal->position_rot());
      }
      ++updates;
    }
    Node& node;
    Target<target_test::Goal> target;
    Motor motor;
    int updates = 0;
  };
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.lift.motors.m]
can_id = 1
)";
  constexpr std::uint32_t kTeleop =
      driver_station::kEnabled | driver_station::kTeleop;

  auto sim = Sim::FromToml(kToml);
  sim.add<Lift>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(kTeleop));
  sim.step(10ms);

  // Part 1: restart inside the 50 ms owner timeout and 100 ms command_timeout.
  const Time published = sim.now();
  const std::uint64_t generation = DriverStationGeneration(sim);
  ASSERT_NE(generation, 0u);
  PublishTarget(sim, "lift", "teleop", target_test::Goal{0.5});
  sim.step(10ms);  // now = 20 ms
  ASSERT_EQ(hw.applied_motor("lift", "m").mode, Mode::kDutyCycle);
  ASSERT_DOUBLE_EQ(hw.applied_motor("lift", "m").demand, 0.5);

  sim.remove("lift");
  sim.step(10ms);  // now = 30 ms: still inside the 50 ms owner timeout
  ASSERT_EQ(hw.applied_motor("lift", "m").mode, Mode::kDutyCycle);

  auto& restarted = sim.add<Lift>("lift");
  EXPECT_EQ(sim.now(), Time{} + 30ms);
  EXPECT_EQ(sim.node("lift").now(), sim.now());
  // At 35 ms restarted ticks before SimHardware publishes (no State yet);
  // at 40 ms it drains the 35 ms State & DS packet (robot_enabled == true)
  // and flushes neutral, neutralizing the motor inside the owner timeout.
  sim.step(10ms);  // now = 40 ms
  EXPECT_EQ(DriverStationGeneration(sim), generation);
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(restarted.updates, 2);
  EXPECT_EQ(restarted.target.get(), nullptr);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kNeutral);

  // Stay neutral for the entire remaining lifetime of the pre-restart target.
  for (; sim.now() - published < 95ms; sim.step(5ms)) {
    EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kNeutral)
        << "target age " << (sim.now() - published).count() / 1'000'000
        << " ms";
  }

  // A new target published after attach drives the restarted node immediately.
  PublishTarget(sim, "lift", "teleop", target_test::Goal{0.75});
  sim.step(10ms);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kDutyCycle);
  EXPECT_DOUBLE_EQ(hw.applied_motor("lift", "m").demand, 0.75);

  // Part 2: stopped past command_timeout_us (and owner timeout), the motor
  // goes neutral before re-add; re-adding resumes cleanly on a new target.
  sim.remove("lift");
  sim.step(105ms);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kNeutral);

  sim.add<Lift>("lift");
  sim.step(10ms);
  EXPECT_TRUE(robot_enabled(sim.node("lift")));
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kNeutral);

  PublishTarget(sim, "lift", "teleop", target_test::Goal{0.25});
  sim.step(10ms);
  EXPECT_EQ(hw.applied_motor("lift", "m").mode, Mode::kDutyCycle);
  EXPECT_DOUBLE_EQ(hw.applied_motor("lift", "m").demand, 0.25);
}

// REQ-DEV-07: a voltage demand reads back as the motor's applied voltage on
// the next State, as the ideal SimBackend reports it: clamped to the motor's
// max_voltage by the devices layer, and 0 once the robot is disabled.
TEST(SimHardwareVoltage, AVoltageDemandReadsBackAsAppliedVoltage) {
  struct Lift {
    explicit Lift(Node& n) : target{n}, motor{n, "m"} {}
    void update() {
      if (const auto* goal = target.get()) {
        motor.set_voltage(goal->position_rot());
      }
    }
    Target<target_test::Goal> target;
    Motor motor;
  };
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.lift.motors.m]
can_id = 1
max_voltage = 8
)";
  auto sim = Sim::FromToml(kToml);
  auto& lift = sim.add<Lift>("lift");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(
      DsPacket(driver_station::kEnabled | driver_station::kTeleop));
  sim.step(10ms);

  PublishTarget(sim, "lift", "teleop", target_test::Goal{6.0});
  sim.step(20ms);
  EXPECT_DOUBLE_EQ(lift.motor.voltage(), 6.0);

  PublishTarget(sim, "lift", "teleop", target_test::Goal{-20.0});
  sim.step(20ms);
  EXPECT_DOUBLE_EQ(lift.motor.voltage(), -8.0);

  hw.enable(false);
  sim.step(20ms);
  EXPECT_EQ(lift.motor.voltage(), 0.0);
}

// REQ-SAFE-31: a node restarted during a link outage, while no hardware
// State or Driver Station packet is published, never acts on the ones
// published before it attached, though they are younger than
// command_timeout_us: it reads the robot disabled and the Driver Station
// absent until post-attach ones arrive.
TEST(SimHardwareRestart, RestartedNodeIgnoresStateAndDriverStationFromBefore) {
  struct Probe {
    // Asking once here opens its /hw/state subscription now, as attaching.
    explicit Probe(Node& n) : node{n}, ds{n} {
      static_cast<void>(robot_enabled(n));
    }
    void update() {
      ++updates;
      if (robot_enabled(node)) ++enabled;
      if (ds.connected()) ++connected;
    }
    Node& node;
    DriverStation ds;
    int updates = 0;
    int enabled = 0;
    int connected = 0;
  };
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Probe>("mech");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(
      DsPacket(driver_station::kEnabled | driver_station::kTeleop));
  sim.step(20ms);
  ASSERT_TRUE(robot_enabled(sim.node("mech")));

  // Restarted while the next four ticks' States and packets are lost: the
  // newest one published is at most 20 ms old throughout, inside the 50 ms
  // command_timeout_us.
  sim.remove("mech");
  hw.lose_states(4);
  auto& restarted = sim.add<Probe>("mech");
  sim.step(20ms);
  ASSERT_GE(restarted.updates, 3);
  EXPECT_EQ(restarted.enabled, 0);
  EXPECT_EQ(restarted.connected, 0);

  sim.step(10ms);
  EXPECT_TRUE(robot_enabled(restarted.node));
  EXPECT_TRUE(restarted.ds.connected());
}

// REQ-DEV-08: PublishTarget stamps the newest Driver Station mode generation
// (0 before any Driver Station packet or when the newest packet names no
// active mode), or the explicit mode_since_us when given.
TEST(PublishTargetTest, StampsNewestDriverStationGenerationOrExplicitMode) {
  auto sim = Sim::FromToml(kRobotToml);
  SimHardware hw{sim};

  auto expect_envelope = [&](std::string_view source,
                             std::uint64_t expected_gen,
                             std::uint8_t expected_active,
                             double expected_pos) {
    const std::string topic = "/mech/target/" + std::string{source};
    const auto raw = sim.latest<TargetEnvelope<target_test::Goal>>(topic);
    ASSERT_TRUE(raw.has_value());
    EXPECT_EQ(raw->mode_since_us(), expected_gen);
    EXPECT_EQ(raw->active, expected_active);
    EXPECT_EQ(raw->padding, (std::array<std::uint8_t, 7>{}));
    if (expected_active != 0) {
      EXPECT_DOUBLE_EQ(raw->message.position_rot(), expected_pos);
    }

    const auto decoded = LatestTarget<target_test::Goal>(sim, "mech", source);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->mode_since_us(), expected_gen);
    EXPECT_EQ(decoded->active, expected_active);
    if (expected_active != 0) {
      EXPECT_DOUBLE_EQ(decoded->message.position_rot(), expected_pos);
    }
  };

  // Before any Driver Station packet is published, generation is 0.
  EXPECT_EQ(DriverStationGeneration(sim), 0u);
  PublishTarget(sim, "mech", "teleop", target_test::Goal{1.0});
  expect_envelope("teleop", 0u, 1u, 1.0);

  // First active mode (teleop): default PublishTarget stamps the DS generation.
  hw.set_driver_station(
      DsPacket(driver_station::kEnabled | driver_station::kTeleop));
  sim.step(10ms);
  const std::uint64_t teleop_gen = DriverStationGeneration(sim);
  ASSERT_GT(teleop_gen, 0u);
  PublishTarget(sim, "mech", "teleop", target_test::Goal{2.0});
  expect_envelope("teleop", teleop_gen, 1u, 2.0);

  // Disabled DS packet carries a nonzero raw mode_since_us, yet names no
  // active mode: default PublishTarget stamps 0.
  hw.set_driver_station(DsPacket(driver_station::kTeleop));
  sim.step(10ms);
  {
    const auto raw_ds =
        sim.latest<hardware::Packet>(hardware::kDriverStationTopic);
    ASSERT_TRUE(raw_ds.has_value());
    driver_station::DriverStationData decoded{};
    ASSERT_TRUE(driver_station::Decode(raw_ds->bytes(), decoded));
    ASSERT_GT(decoded.mode_since_us, 0u);
  }
  EXPECT_EQ(DriverStationGeneration(sim), 0u);
  PublishTarget(sim, "mech", "teleop", target_test::Goal{2.5});
  expect_envelope("teleop", 0u, 1u, 2.5);

  // Mode transition to autonomous increments generation: default PublishTarget
  // stamps the newest generation rather than an earlier one.
  hw.set_driver_station(
      DsPacket(driver_station::kEnabled | driver_station::kAutonomous));
  sim.step(10ms);
  const std::uint64_t auto_gen = DriverStationGeneration(sim);
  ASSERT_GT(auto_gen, teleop_gen);
  PublishTarget(sim, "mech", "auto", target_test::Goal{3.0});
  expect_envelope("auto", auto_gen, 1u, 3.0);

  // Explicit mode_since_us overrides the newest DS generation: earlier
  // generation, explicit 0, and a full-width 64-bit value.
  for (const std::uint64_t explicit_gen :
       {teleop_gen, std::uint64_t{0}, std::uint64_t{0x123456789ABCDEF0ULL}}) {
    PublishTarget(sim, "mech", "auto", target_test::Goal{4.0}, explicit_gen);
    expect_envelope("auto", explicit_gen, 1u, 4.0);
  }

  // ReleaseTarget clears active and stamps the newest DS generation.
  ReleaseTarget<target_test::Goal>(sim, "mech", "auto");
  expect_envelope("auto", auto_gen, 0u, 0.0);
}

// REQ-SAFE-04: HardwareAccess::motor_set rejects invalid Mode values and
// normalizes Mode::kNeutral to zero demand and slot 0 so neutral requests
// satisfy Gateway::DrivesNothing.
TEST(SimHardwareBounds, MotorSetNormalizesNeutralAndRejectsInvalidMode) {
  struct NeutralProbe {
    explicit NeutralProbe(Node& n) : link{n.extension<HardwareLink>()} {
      AllowUntargetedOutputs(n);
      motor_index = detail::HardwareAccess::add_device(
          link, detail::DeviceKind::kMotor, "braked");
    }
    void update() {
      if (send_invalid_mode) {
        EXPECT_THROW(
            detail::HardwareAccess::motor_set(
                link, motor_index, static_cast<hardware::Mode>(99), 0, 0, 0),
            std::invalid_argument);
        send_invalid_mode = false;
        return;
      }
      detail::HardwareAccess::motor_set(link, motor_index,
                                        hardware::Mode::kNeutral, 5.0, 0.0, 2);
    }
    HardwareLink& link;
    std::size_t motor_index = 0;
    bool send_invalid_mode = true;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& probe = sim.add<NeutralProbe>("mech");
  SimHardware hw{sim};
  hw.enable();
  sim.step(15ms);
  const auto req = hw.motor_request("mech", "braked");
  EXPECT_EQ(req.mode, Mode::kNeutral);
  EXPECT_DOUBLE_EQ(req.demand, 0.0);
  EXPECT_EQ(req.slot, 0);
  EXPECT_GE(detail::HardwareAccess::motor_clamped_count(probe.link,
                                                        probe.motor_index),
            1u);
}

// REQ-CONTRACT-23: SimHardware::set_gateway_clock and lose_states reject
// signed integer overflow instead of triggering UB.
TEST(SimHardwareBounds, SetGatewayClockAndLoseStatesRejectOverflow) {
  auto sim = Sim::FromToml(kRobotToml);
  SimHardware hw{sim};
  sim.step(10ms);
  EXPECT_THROW(hw.set_gateway_clock(Duration::min(), 1ns),
               std::invalid_argument);
  EXPECT_THROW(hw.set_gateway_clock(Duration::max(), 0ns),
               std::invalid_argument);
  hw.lose_states(std::numeric_limits<int>::max());
  EXPECT_THROW(hw.lose_states(1), std::invalid_argument);
}

}  // namespace
}  // namespace talos::testing
