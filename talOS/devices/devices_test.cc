#include "talOS/devices/devices.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using devices_test_support::kAbsoluteFrame;
using devices_test_support::kRobotToml;
using devices_test_support::LastCommand;
using devices_test_support::LatestState;
using devices_test_support::Mech;
using devices_test_support::MechTest;
using devices_test_support::Mode;
using devices_test_support::Packet;
using devices_test_support::PublishManualState;
using devices_test_support::PublishState;
using devices_test_support::Sent;
using devices_test_support::Sim;
using devices_test_support::SimHardware;

// REQ-CONTRACT-34
TEST(Devices, NothingIsSentBeforeTheFirstAcceptedState) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<Mech>("mech");
  const auto& link = sim.node("mech").extension<HardwareLink>();
  mech.a_velocity = 10;
  sim.step(50ms);
  EXPECT_EQ(Sent(sim), 0u);
  EXPECT_FALSE(link.fresh());
  EXPECT_FALSE(link.fresh(Duration::max()));
  EXPECT_EQ(link.age(), Duration::max());
  EXPECT_FALSE(mech.a.connected());
  EXPECT_EQ(mech.a.position(), 0.0);
  EXPECT_EQ(mech.a.velocity(), 0.0);
  EXPECT_EQ(mech.a.voltage(), 0.0);
  EXPECT_EQ(mech.a.current(), 0.0);
  EXPECT_EQ(mech.a.supply_current_a(), 0.0);
  EXPECT_FALSE(mech.cc.connected());
  EXPECT_EQ(mech.cc.position(), 0.0);
  EXPECT_EQ(mech.cc.velocity(), 0.0);
  EXPECT_FALSE(mech.enc.connected());
  EXPECT_EQ(mech.enc.position(), 0.0);
  EXPECT_EQ(mech.enc.velocity(), 0.0);
  EXPECT_FALSE(mech.gyro.connected());
  EXPECT_EQ(mech.gyro.yaw(), 0.0);
  EXPECT_EQ(mech.gyro.yaw_rate(), 0.0);

  SimHardware hw{sim};  // the first state goes out now
  sim.step(10ms);
  EXPECT_GT(Sent(sim), 0u);
  EXPECT_TRUE(link.fresh());
  EXPECT_FALSE(link.fresh(0ns));
  EXPECT_FALSE(link.fresh(link.age()));
  EXPECT_TRUE(link.fresh(link.age() + 1ns));
  EXPECT_LT(link.age(), 100ms);
  EXPECT_TRUE(mech.a.connected());
}

// REQ-SAFE-01: a motor update() did not set (b throughout, a once its demand
// is dropped) goes out neutral in that tick's request.
// REQ-SAFE-02
// REQ-SAFE-42: the opt-out keeps the robot_enabled half of the gate.
TEST_F(MechTest, MotorsAreNeutralUntilEnabledAndEchoTheStateIdentity) {
  mech.a_velocity = 12.5;
  sim.step(20ms);

  EXPECT_FALSE(mech.enabled_in_update);
  EXPECT_EQ(hw->motor_request("mech", "a").mode, Mode::kNeutral);
  const auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value()) << "no command sent";
  EXPECT_EQ(command->count, 2);  // every owned motor, every flush
  EXPECT_EQ(command->boot_id, 1u);
  EXPECT_EQ(command->epoch, 1u);
  EXPECT_EQ(command->config_id,
            hardware::ConfigurationId(link.config().hardware));
  EXPECT_GT(command->observed_time_us, 0u);
  EXPECT_LE(command->observed_time_us, 20000u);

  hw->enable();
  sim.step(10ms);
  EXPECT_TRUE(mech.enabled_in_update);
  const auto a = hw->motor_request("mech", "a");
  EXPECT_EQ(a.mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(a.demand, 12.5);
  EXPECT_DOUBLE_EQ(a.feedforward_v, 0.5);
  EXPECT_EQ(a.slot, 1);
  EXPECT_EQ(hw->motor_request("mech", "b").mode, Mode::kNeutral);  // unset

  mech.a_velocity.reset();  // no longer set: neutral on the next flush
  sim.step(10ms);
  EXPECT_EQ(hw->motor_request("mech", "a").mode, Mode::kNeutral);

  hw->enable(false);
  mech.a_velocity = 3;
  sim.step(10ms);
  EXPECT_EQ(hw->motor_request("mech", "a").mode, Mode::kNeutral);
}

// REQ-SAFE-02: robot_enabled() is false and every motor command goes out
// neutral when the gateway is not configured (even with kEnabled) or has a
// hardware fault latched (even with kConfigured | kEnabled).
TEST(Devices, UnconfiguredOrFaultedStateForcesNeutralEvenWhenEnabled) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<Mech>("mech");
  Node& node = sim.node("mech");
  const std::uint64_t id = hardware::ConfigurationId(
      node.extension<HardwareLink>().config().hardware);
  mech.a_velocity = 12.5;

  PublishManualState(sim, id, 1000, hardware::kConfigured | hardware::kEnabled);
  ASSERT_TRUE(robot_enabled(node));
  ASSERT_TRUE(mech.enabled_in_update);
  auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  ASSERT_EQ(command->motors[0].mode, Mode::kVelocity);

  PublishManualState(sim, id, 2000, hardware::kEnabled);  // missing kConfigured
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(mech.enabled_in_update);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(command->motors[0].demand, 0.0);

  PublishManualState(sim, id, 3000, hardware::kConfigured | hardware::kEnabled);
  ASSERT_TRUE(robot_enabled(node));
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  ASSERT_EQ(command->motors[0].mode, Mode::kVelocity);

  PublishManualState(
      sim, id, 4000,
      hardware::kConfigured | hardware::kEnabled | hardware::kHardwareFault);
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(mech.enabled_in_update);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(command->motors[0].demand, 0.0);
}

// REQ-SAFE-02: robot_enabled(node) is false and outputs stay neutral (a) before
// any /hw/state is published, and (b) when a kConfigured | kEnabled /hw/state
// arrives carrying a mismatched config_id (both before and after an accepted
// disabled State).
TEST(Devices,
     NoAcceptedStateOrMismatchedConfigIdDisablesAndKeepsOutputsNeutral) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<Mech>("mech");
  Node& node = sim.node("mech");
  const std::uint64_t id = hardware::ConfigurationId(
      node.extension<HardwareLink>().config().hardware);
  mech.a_velocity = 12.5;
  mech.led_on = true;
  mech.servo_out = 0.75;

  // (a) Before any /hw/state is published: disabled and nothing sent.
  EXPECT_FALSE(robot_enabled(node));
  sim.step(20ms);
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(mech.enabled_in_update);
  EXPECT_EQ(Sent(sim), 0u);

  // (b) A kConfigured | kEnabled /hw/state with a mismatched config_id is
  // rejected before any accepted state: still disabled and nothing sent.
  PublishManualState(sim, id ^ 1u, 1000,
                     hardware::kConfigured | hardware::kEnabled);
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(mech.enabled_in_update);
  EXPECT_EQ(Sent(sim), 0u);

  // Accept a matching disabled state so flushes emit /hw/request/mech, then
  // send a mismatched kConfigured | kEnabled state: robot_enabled stays false
  // and every flushed output (motor, DIO, PWM) stays neutral.
  PublishManualState(sim, id, 2000, hardware::kConfigured);
  ASSERT_FALSE(robot_enabled(node));
  ASSERT_FALSE(mech.enabled_in_update);
  ASSERT_GT(Sent(sim), 0u);

  PublishManualState(sim, id ^ 1u, 3000,
                     hardware::kConfigured | hardware::kEnabled);
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(mech.enabled_in_update);
  auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->observed_time_us, 2000u);
  EXPECT_EQ(command->motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(command->motors[0].demand, 0.0);
  EXPECT_EQ(command->motors[1].mode, Mode::kNeutral);
  ASSERT_EQ(command->digital_output_count, 1);
  EXPECT_FALSE(command->digital_outputs[0].value);
  ASSERT_EQ(command->pwm_output_count, 1);
  EXPECT_EQ(command->pwm_outputs[0],
            hardware::PwmRequest{.id = command->pwm_outputs[0].id});

  // Control check: a matching kConfigured | kEnabled state enables and drives.
  PublishManualState(sim, id, 4000, hardware::kConfigured | hardware::kEnabled);
  EXPECT_TRUE(robot_enabled(node));
  EXPECT_TRUE(mech.enabled_in_update);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->observed_time_us, 4000u);
  EXPECT_EQ(command->motors[0].mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(command->motors[0].demand, 12.5);
  ASSERT_EQ(command->digital_output_count, 1);
  EXPECT_TRUE(command->digital_outputs[0].value);
  ASSERT_EQ(command->pwm_output_count, 1);
  EXPECT_EQ(command->pwm_outputs[0].mode, hardware::PwmMode::kPulse);
  EXPECT_DOUBLE_EQ(command->pwm_outputs[0].output, 0.75);
}

// REQ-SAFE-02
TEST_F(MechTest, StaleStateForcesNeutralButKeepsFlushing) {
  hw->enable();
  hw->set_motor("mech", "a", 1.5, -2.0);
  mech.a_velocity = 20;
  sim.step(20ms);
  const auto first = LastCommand(sim);
  ASSERT_TRUE(first.has_value()) << "no command sent";
  ASSERT_EQ(first->motors[0].mode, Mode::kVelocity);
  EXPECT_TRUE(link.fresh());
  EXPECT_TRUE(mech.a.connected());
  EXPECT_TRUE(mech.cc.connected());
  EXPECT_TRUE(mech.gyro.connected());
  EXPECT_TRUE(mech.beam.connected());
  EXPECT_TRUE(mech.pressure.connected());
  EXPECT_TRUE(mech.enc.connected());

  hw.reset();       // the bridge goes silent
  sim.step(150ms);  // past [robot] command_timeout_us
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(link.fresh());
  EXPECT_GE(link.age(), 100ms);
  EXPECT_TRUE(link.fresh(1s));
  EXPECT_FALSE(mech.a.connected());
  EXPECT_FALSE(mech.cc.connected());
  EXPECT_FALSE(mech.gyro.connected());
  EXPECT_FALSE(mech.beam.connected());
  EXPECT_FALSE(mech.pressure.connected());
  EXPECT_FALSE(mech.enc.connected());
  EXPECT_DOUBLE_EQ(mech.a.position(), 1.5);
  const std::uint64_t sent = Sent(sim);
  sim.step(10ms);
  EXPECT_EQ(Sent(sim), sent + 2);
  const auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value()) << "no command sent";
  EXPECT_EQ(command->motors[0].mode, Mode::kNeutral);
  EXPECT_EQ(command->motors[0].demand, 0.0);
}

// REQ-SAFE-02: the flush drives on the last accepted State while it is younger
// than command_timeout_us and sends neutral from the tick at which it is that
// old, not some margin later. States stop (a link outage) while the node keeps
// ticking every 5 ms; each tick's request is judged against the State's age at
// that tick.
TEST_F(MechTest, StaleStateBoundaryIsTheCommandTimeout) {
  hw->enable();
  mech.a_velocity = 20;
  sim.step(20ms);
  ASSERT_EQ(hw->motor_request("mech", "a").mode, Mode::kVelocity);

  hw->lose_states(1000);
  bool drove_late = false;
  bool went_neutral = false;
  for (int tick = 0; tick < 40; ++tick) {
    const std::uint64_t sent = Sent(sim);
    sim.step(5ms);
    ASSERT_GT(Sent(sim), sent) << "the flush stopped at tick " << tick;
    const auto age = link.age();
    const Mode mode =
        LastCommand(sim).value_or(hardware::Command{}).motors[0].mode;
    if (age < 100ms) {
      EXPECT_EQ(mode, Mode::kVelocity)
          << "a State " << age.count() << " ns old must still drive";
      drove_late = drove_late || age >= 95ms;
    } else {
      EXPECT_EQ(mode, Mode::kNeutral)
          << "a State " << age.count() << " ns old must not drive";
      went_neutral = true;
    }
  }
  EXPECT_TRUE(drove_late) << "no tick sampled the last 5 ms before the bound";
  EXPECT_TRUE(went_neutral);
}

// REQ-SAFE-04: demands clamp to each motor's own limits (velocity to
// max_velocity_rps, a motion-magic target to its soft limit), and a non-finite
// demand neutralizes only its motor. clamped_count() is judged exactly in
// ClampedCountRisesOncePerAdjustedCall.
TEST(Devices, MotorDemandsClampPerDevice) {
  std::string toml{kRobotToml};
  toml.insert(toml.find("[subsystems.mech.digital_outputs"),
              std::string{kAbsoluteFrame} +
                  "soft_limits = true\nreverse_limit_rot = -0.5\n"
                  "forward_limit_rot = 0.4\n");
  auto sim = Sim::FromToml(toml);
  auto& mech = sim.add<Mech>("mech");
  SimHardware hw{sim};
  mech.a_velocity = 120;
  mech.b_motion_magic = 2;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kNeutral);
  mech.b.rezero();
  hw.enable();
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 100);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "b").demand, 0.4);
  mech.a_velocity = 50;
  sim.step(10ms);
  mech.a_velocity = std::numeric_limits<double>::quiet_NaN();
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kMotionMagic);
}

// REQ-SAFE-04: clamped_count() rises exactly once per adjusted setter call,
// counted per call, not per tick or per clamped field and whether or not the
// robot is enabled: two calls in one update() that each clamp both demand and
// feedforward add two, and an in-range call adds none.
TEST(Devices, ClampedCountRisesOncePerAdjustedCall) {
  struct Twice {
    explicit Twice(Node& node) : motor{node, "a"} {
      AllowUntargetedOutputs(node);
    }
    void update() {
      for (int i = 0; i < calls; ++i) motor.set_velocity(demand, ff);
      ++updates;
    }
    Motor motor;
    int updates = 0;
    int calls = 2;
    double demand = 1000;  // past max_velocity_rps
    double ff = 1000;      // past max_voltage
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& twice = sim.add<Twice>("mech");
  SimHardware hw{sim};
  sim.step(5ms);
  ASSERT_EQ(twice.updates, 1);  // disabled: sent neutral, still counted
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kNeutral);
  EXPECT_EQ(twice.motor.clamped_count(), 2u);
  hw.enable();
  sim.step(5ms);
  const std::uint64_t before = twice.motor.clamped_count();
  const int updates = twice.updates;
  sim.step(5ms);  // one update(), two clamping calls
  ASSERT_EQ(twice.updates, updates + 1);
  EXPECT_EQ(twice.motor.clamped_count(), before + 2);
  twice.calls = 1;
  twice.demand = 1;
  twice.ff = 0.5;
  sim.step(5ms);  // in range
  EXPECT_EQ(twice.motor.clamped_count(), before + 2);
}

// REQ-SAFE-04, REQ-SAFE-43: every clamp holds on both sides. A demand or
// feedforward beyond a bound goes out at that bound in its own mode and
// counts once; one exactly at the bound goes out unchanged and does not
// count. A missing side would not show on the robot as a smaller demand:
// the gateway neutralizes an out-of-range request, so full reverse would
// become stop, while SimHardware applies it as sent.
TEST(Devices, EveryClampHoldsAtBothBounds) {
  struct Limited {
    explicit Limited(Node& node) : motor{node, "a"} {
      AllowUntargetedOutputs(node);
    }
    void update() {
      switch (mode) {
        case Mode::kDutyCycle:
          motor.set_duty_cycle(demand);
          break;
        case Mode::kVoltage:
          motor.set_voltage(demand);
          break;
        case Mode::kVelocity:
          motor.set_velocity(demand, ff);
          break;
        case Mode::kPosition:
          motor.set_position(demand, ff);
          break;
        case Mode::kTorqueCurrent:
          motor.set_torque_current(demand);
          break;
        default:
          motor.stop();
          break;
      }
    }
    Motor motor;
    Mode mode = Mode::kNeutral;
    double demand = 0;
    double ff = 0;
  };
  // Duty cycle +-1; voltage and feedforward +-6 V; velocity +-80 rps;
  // position [-0.2, 0.3] rot (absolute frame, so no rezero); torque +-5 A.
  std::string toml{kRobotToml};
  toml.insert(toml.find("[subsystems.mech.motors.b]"),
              std::string{kAbsoluteFrame} +
                  "max_voltage = 6\nmax_velocity_rps = 80\n"
                  "soft_limits = true\nreverse_limit_rot = -0.2\n"
                  "forward_limit_rot = 0.3\n"
                  "foc = true\nmax_torque_current_a = 5\n");
  auto sim = Sim::FromToml(toml);
  auto& limited = sim.add<Limited>("mech");
  SimHardware hw{sim};
  hw.enable();
  sim.step(10ms);
  struct Row {
    const char* label;
    Mode mode;
    double demand;
    double ff;
    double sent;
    double sent_ff;
    std::uint64_t counted;
  };
  for (const Row& row : {
           Row{"duty at +1", Mode::kDutyCycle, 1, 0, 1, 0, 0},
           Row{"duty at -1", Mode::kDutyCycle, -1, 0, -1, 0, 0},
           Row{"duty above +1", Mode::kDutyCycle, 2, 0, 1, 0, 1},
           Row{"duty below -1", Mode::kDutyCycle, -2, 0, -1, 0, 1},
           Row{"voltage at +6", Mode::kVoltage, 6, 0, 6, 0, 0},
           Row{"voltage at -6", Mode::kVoltage, -6, 0, -6, 0, 0},
           Row{"voltage above +6", Mode::kVoltage, 12, 0, 6, 0, 1},
           Row{"voltage below -6", Mode::kVoltage, -12, 0, -6, 0, 1},
           Row{"velocity at +80", Mode::kVelocity, 80, 0, 80, 0, 0},
           Row{"velocity at -80", Mode::kVelocity, -80, 0, -80, 0, 0},
           Row{"velocity above +80", Mode::kVelocity, 120, 0, 80, 0, 1},
           Row{"velocity below -80", Mode::kVelocity, -120, 0, -80, 0, 1},
           Row{"position at forward", Mode::kPosition, 0.3, 0, 0.3, 0, 0},
           Row{"position at reverse", Mode::kPosition, -0.2, 0, -0.2, 0, 0},
           Row{"position past forward", Mode::kPosition, 10, 0, 0.3, 0, 1},
           Row{"position past reverse", Mode::kPosition, -10, 0, -0.2, 0, 1},
           Row{"feedforward at +6", Mode::kVelocity, 0, 6, 0, 6, 0},
           Row{"feedforward at -6", Mode::kVelocity, 0, -6, 0, -6, 0},
           Row{"feedforward above +6", Mode::kVelocity, 0, 20, 0, 6, 1},
           Row{"feedforward below -6", Mode::kVelocity, 0, -20, 0, -6, 1},
           Row{"torque at +5", Mode::kTorqueCurrent, 5, 0, 5, 0, 0},
           Row{"torque at -5", Mode::kTorqueCurrent, -5, 0, -5, 0, 0},
           Row{"torque above +5", Mode::kTorqueCurrent, 5.5, 0, 5, 0, 1},
           Row{"torque below -5", Mode::kTorqueCurrent, -80, 0, -5, 0, 1},
       }) {
    SCOPED_TRACE(row.label);
    const std::uint64_t before = limited.motor.clamped_count();
    limited.mode = row.mode;
    limited.demand = row.demand;
    limited.ff = row.ff;
    sim.step(5ms);  // one tick
    const auto a = hw.motor_request("mech", "a");
    EXPECT_EQ(a.mode, row.mode);
    EXPECT_EQ(a.demand, row.sent);
    EXPECT_EQ(a.feedforward_v, row.sent_ff);
    EXPECT_EQ(limited.motor.clamped_count() - before, row.counted);
  }
}

// REQ-SAFE-03: DIO goes false and PWM off (no pulse) while disabled or after
// requests stop
TEST_F(MechTest, DigitalAndPwmOutputsNeutralizeWhileDisabledOrStale) {
  mech.led_on = true;
  mech.servo_out = 0.75;
  sim.step(10ms);
  EXPECT_FALSE(hw->digital_output("mech", "led"));
  EXPECT_EQ(hw->pwm("mech", "servo"), std::nullopt);
  hw->enable();
  sim.step(10ms);
  EXPECT_TRUE(hw->digital_output("mech", "led"));
  EXPECT_EQ(hw->pwm("mech", "servo"), 0.75);
  hw->enable(false);
  sim.step(10ms);
  EXPECT_FALSE(hw->digital_output("mech", "led"));
  EXPECT_EQ(hw->pwm("mech", "servo"), std::nullopt);
  hw->enable();
  sim.step(10ms);
  hw.reset();
  sim.step(150ms);
  const auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  ASSERT_EQ(command->digital_output_count, 1);
  ASSERT_EQ(command->pwm_output_count, 1);
  EXPECT_FALSE(command->digital_outputs[0].value);
  EXPECT_EQ(command->pwm_outputs[0],
            hardware::PwmRequest{.id = command->pwm_outputs[0].id});
}

// REQ-SAFE-03: in a tick that drives, a finite set() pulses, clamped to
// [-1, 1], and 0 is the centre pulse; stop() and a non-finite set() send no
// pulse. None of them touches the motor command beside it.
TEST_F(MechTest, PwmPulsesOnlyForAFiniteSetAndStopSendsNoPulse) {
  hw->enable();
  mech.a_velocity = 10;
  struct Case {
    const char* label;
    std::optional<double> set;
    bool stop;
    std::optional<double> pulse;  // nullopt: no pulse
  };
  constexpr double kInf = std::numeric_limits<double>::infinity();
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  for (const auto& [label, set, stop, pulse] :
       {Case{"above range", 2.0, false, 1.0},
        Case{"below range", -2.0, false, -1.0},
        Case{"in range", 0.25, false, 0.25}, Case{"centre", 0.0, false, 0.0},
        Case{"stop", {}, true, {}}, Case{"infinite", kInf, false, {}},
        Case{"NaN", kNaN, false, {}}, Case{"set then stop", 0.5, true, {}}}) {
    SCOPED_TRACE(label);
    mech.servo_out = set;
    mech.servo_stop = stop;
    sim.step(10ms);
    EXPECT_EQ(hw->pwm("mech", "servo"), pulse);
    EXPECT_EQ(hw->applied_pwm("mech", "servo"), pulse);
    EXPECT_EQ(hw->motor_request("mech", "a").mode, Mode::kVelocity);
    EXPECT_DOUBLE_EQ(hw->motor_request("mech", "a").demand, 10);
    const auto command = LastCommand(sim);
    ASSERT_TRUE(command.has_value());
    ASSERT_EQ(command->pwm_output_count, 1);
    const hardware::PwmRequest& request = command->pwm_outputs[0];
    hardware::PwmRequest expected{.id = request.id};
    if (pulse) {
      expected.mode = hardware::PwmMode::kPulse;
      expected.output = *pulse;
    }
    EXPECT_EQ(request, expected);
  }
}

// REQ-SAFE-03: an output update() did not set is omitted from the request,
// and the bridge applies it neutral
TEST_F(MechTest, DigitalAndPwmOutputsRideAlongOnlyWhenSet) {
  hw->enable();
  mech.led_on = true;
  mech.servo_out = 0.25;
  sim.step(10ms);

  auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value()) << "no command sent";
  EXPECT_EQ(command->digital_output_count, 1);
  EXPECT_EQ(command->pwm_output_count, 1);

  mech.led_on.reset();
  mech.servo_out.reset();
  sim.step(10ms);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value()) << "no command sent";
  EXPECT_EQ(command->digital_output_count, 0);
  EXPECT_EQ(command->pwm_output_count, 0);
  // The bridge applies an omitted PWM output as no pulse.
  EXPECT_EQ(hw->applied_pwm("mech", "servo"), std::nullopt);
}

TEST_F(MechTest, MotorHealthFeedbackRoundTripsWithoutEnablingOutputs) {
  hw->set_motor("mech", "a", 1.5, -2.0, 0, 0, 62.5, 18.25, 40.04);
  sim.step(10ms);
  EXPECT_FALSE(mech.enabled_in_update);
  EXPECT_TRUE(mech.a.connected());
  EXPECT_DOUBLE_EQ(mech.a.temperature_c(), 62.5);
  EXPECT_DOUBLE_EQ(mech.a.supply_current_a(), 18.3);
  EXPECT_DOUBLE_EQ(mech.a.current(), 40.0);  // stator amps, in tenths

  hw->set_connected("mech", "a", false);
  sim.step(10ms);
  EXPECT_FALSE(mech.a.connected());
  EXPECT_DOUBLE_EQ(mech.a.temperature_c(), 62.5);  // as last read
  EXPECT_DOUBLE_EQ(mech.a.supply_current_a(), 0);

  hw->set_connected("mech", "a", true);
  hw->set_motor("mech", "a", 2.0, 3.0, 0, 0, 75.0, 9.5);
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(mech.a.temperature_c(), 75.0);
  EXPECT_DOUBLE_EQ(mech.a.supply_current_a(), 9.5);
  hw.reset();
  sim.step(150ms);
  EXPECT_FALSE(mech.a.connected());
  // A stale link keeps the last temperature, as the gateway's invalid sample
  // does (hardware::MarkInvalid); its supply current reads zero.
  EXPECT_DOUBLE_EQ(mech.a.temperature_c(), 75.0);
  EXPECT_DOUBLE_EQ(mech.a.supply_current_a(), 0);
}

// The TalonFX's own limit switches read as asserted only from a connected
// sample; a stale or invalid one reads no limit.
TEST_F(MechTest, MotorLimitSwitchesReadOnlyFromAConnectedSample) {
  sim.step(10ms);
  EXPECT_TRUE(mech.a.connected());
  EXPECT_FALSE(mech.a.forward_limit());
  EXPECT_FALSE(mech.a.reverse_limit());

  hw->set_limit_switches("mech", "a", true, false);
  sim.step(10ms);
  EXPECT_TRUE(mech.a.forward_limit());
  EXPECT_FALSE(mech.a.reverse_limit());
  EXPECT_FALSE(mech.b.forward_limit());

  hw->set_limit_switches("mech", "a", false, true);
  sim.step(10ms);
  EXPECT_FALSE(mech.a.forward_limit());
  EXPECT_TRUE(mech.a.reverse_limit());

  hw->set_connected("mech", "a", false);
  sim.step(10ms);
  EXPECT_FALSE(mech.a.reverse_limit());
  hw->set_connected("mech", "a", true);
  sim.step(10ms);
  EXPECT_TRUE(mech.a.reverse_limit());

  hw.reset();
  sim.step(150ms);
  EXPECT_FALSE(mech.a.connected());
  EXPECT_FALSE(mech.a.reverse_limit());
}

// REQ-CONTRACT-23
// REQ-DEV-22: Motor::*_age() reads the State's age, without the mapping.
TEST_F(MechTest, AcquisitionTimesSubtractEachSignalsAge) {
  hw->set_gateway_clock(1250ms, 0ms);
  hw->set_motor("mech", "a", 1.5, -2.0, 1000, 3000);
  hw->set_cancoder("mech", "cc", 0.2, 0.3, 2000, 4000);
  hw->set_gyro("mech", "gyro", 0.125, -0.5, 5000, 6000);
  sim.step(10ms);
  EXPECT_EQ(mech.a.position_time(), std::nullopt);
  EXPECT_EQ(mech.cc.velocity_time(), std::nullopt);
  EXPECT_EQ(mech.gyro.yaw_time(), std::nullopt);
  // A motor's and CANcoder's ages come from the State itself: known before the
  // mapping.
  EXPECT_EQ(mech.a.position_age(), 1ms);
  EXPECT_EQ(mech.a.velocity_age(), 3ms);
  EXPECT_EQ(mech.cc.position_age(), 2ms);
  EXPECT_EQ(mech.cc.velocity_age(), 4ms);
  sim.step(40ms);
  ASSERT_TRUE(link.sample_time());
  const Time sampled = *link.sample_time();
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_EQ(mech.a.position_time(), sampled - 1ms);
  EXPECT_EQ(mech.a.velocity_time(), sampled - 3ms);
  EXPECT_EQ(mech.cc.position_time(), sampled - 2ms);
  EXPECT_EQ(mech.cc.velocity_time(), sampled - 4ms);
  EXPECT_EQ(mech.gyro.yaw_time(), sampled - 5ms);
  EXPECT_EQ(mech.gyro.yaw_rate_time(), sampled - 6ms);
  // An unknown age invalidates the whole sample, as at the gateway.
  hw->set_motor("mech", "a", 1.5, -2.0, UINT32_MAX, 0);
  hw->set_cancoder("mech", "cc", 0.2, 0.3, 0, UINT32_MAX);
  hw->set_gyro("mech", "gyro", 0.125, -0.5, UINT32_MAX, 0);
  sim.step(10ms);
  EXPECT_FALSE(mech.a.connected());
  EXPECT_EQ(mech.a.velocity_time(), std::nullopt);
  EXPECT_EQ(mech.a.velocity_age(), std::nullopt);
  EXPECT_FALSE(mech.cc.connected());
  EXPECT_EQ(mech.cc.position_time(), std::nullopt);
  EXPECT_EQ(mech.cc.position_age(), std::nullopt);
  EXPECT_EQ(mech.cc.velocity_age(), std::nullopt);
  EXPECT_EQ(mech.gyro.yaw_rate_time(), std::nullopt);
  hw->set_motor("mech", "a", 1.5, -2.0, 1000, 3000);
  hw->set_cancoder("mech", "cc", 0.2, 0.3, 2000, 4000);
  hw->set_connected("mech", "a", false);
  hw->set_connected("mech", "cc", false);
  sim.step(10ms);
  EXPECT_EQ(mech.a.velocity_time(), std::nullopt);
  EXPECT_EQ(mech.a.position_age(), std::nullopt);
  EXPECT_EQ(mech.cc.position_age(), std::nullopt);
  EXPECT_EQ(mech.cc.velocity_age(), std::nullopt);
  hw->set_connected("mech", "a", true);
  hw->set_connected("mech", "cc", true);
  sim.step(10ms);
  ASSERT_EQ(mech.a.velocity_age(), 3ms);
  ASSERT_EQ(mech.cc.position_age(), 2ms);
  ASSERT_EQ(mech.cc.velocity_age(), 4ms);
  hw.reset();
  sim.step(150ms);
  EXPECT_EQ(mech.a.position_time(), std::nullopt);
  EXPECT_EQ(mech.a.velocity_age(), std::nullopt) << "stale State";
  EXPECT_EQ(mech.cc.position_time(), std::nullopt);
  EXPECT_EQ(mech.cc.position_age(), std::nullopt) << "stale State";
  EXPECT_EQ(mech.cc.velocity_age(), std::nullopt) << "stale State";
  EXPECT_EQ(mech.gyro.yaw_rate_time(), std::nullopt);
}

TEST_F(MechTest, DisconnectedDevicesReadInvalidAndZero) {
  hw->set_motor("mech", "a", 1.5, -2.0);
  hw->set_motor("mech", "b", 0.5, 0.0);
  hw->set_cancoder("mech", "cc", 0.2, 0.3);
  hw->set_gyro("mech", "gyro", 0.125, -0.5);
  hw->set_connected("mech", "a", false);
  hw->set_connected("mech", "cc", false);
  hw->set_connected("mech", "beam", false);
  sim.step(10ms);

  EXPECT_FALSE(mech.a.connected());
  EXPECT_EQ(mech.a.position(), 0.0);
  EXPECT_EQ(mech.a.velocity(), 0.0);
  EXPECT_TRUE(mech.b.connected());
  EXPECT_DOUBLE_EQ(mech.b.position(), 0.5);
  EXPECT_FALSE(mech.cc.connected());
  EXPECT_EQ(mech.cc.position(), 0.0);
  EXPECT_TRUE(mech.gyro.connected());  // the same sensors table, its own id
  EXPECT_DOUBLE_EQ(mech.gyro.yaw(), 0.125);
  EXPECT_FALSE(mech.beam.connected());
  EXPECT_TRUE(mech.pressure.connected());

  hw->set_connected("mech", "a", true);
  sim.step(10ms);
  EXPECT_TRUE(mech.a.connected());
  EXPECT_DOUBLE_EQ(mech.a.position(), 1.5);
}

// Publishes a valid State derived from the latest SimHardware State with a
// non-zero applied voltage on `motor_name`, skipping one SimHardware publish
// so the node drains it before disconnect or link staleness.
void PublishLiveMotorVoltage(Sim& sim, SimHardware& hw,
                             std::string_view motor_name, double voltage) {
  const auto& motors =
      sim.node("mech").extension<HardwareLink>().config().hardware.motors;
  std::uint16_t motor_id = 0;
  for (const auto& cfg : motors) {
    if (cfg.name == motor_name) motor_id = cfg.id;
  }
  ASSERT_NE(motor_id, 0u);
  hardware::State live = LatestState(sim);
  bool found = false;
  for (std::size_t i = 0; i < live.motor_count; ++i) {
    if (live.motors[i].id == motor_id) {
      ASSERT_TRUE(live.motors[i].valid);
      live.motors[i].voltage = voltage;
      found = true;
      break;
    }
  }
  ASSERT_TRUE(found);
  live.sample_time_us += 1000;
  ++live.sequence;
  Packet packet{};
  packet.size = static_cast<std::uint32_t>(hardware::Encode(live, packet.data));
  ASSERT_GT(packet.size, 0u);
  hw.lose_states(1);
  sim.publish(hardware::kStateTopic, packet);
  sim.step(5ms);
}

void SeedRezeroedDevices(Sim& sim, Mech& mech, SimHardware& hw,
                         double gyro_rate) {
  hw.set_motor("mech", "b", 3, 2, 0, 0, 40.0, 18.0, 30.0);
  hw.set_gyro("mech", "gyro", 0.25, gyro_rate);
  hw.set_cancoder("mech", "cc", 0.2, 0.3);
  hw.set_encoder("mech", "enc", 0.4, 0.6);
  sim.step(10ms);
  mech.b.rezero(1);
  mech.gyro.rezero();
  ASSERT_TRUE(mech.b.zeroed());
  ASSERT_TRUE(mech.gyro.zeroed());
  PublishLiveMotorVoltage(sim, hw, "b", 11.5);
  ASSERT_DOUBLE_EQ(mech.b.voltage(), 11.5);
  ASSERT_DOUBLE_EQ(mech.b.current(), 30.0);
  ASSERT_DOUBLE_EQ(mech.b.supply_current_a(), 18.0);
}

void ExpectHeldPositionsAndZeroedRates(const Mech& mech) {
  ASSERT_FALSE(mech.b.connected());
  ASSERT_FALSE(mech.gyro.connected());
  ASSERT_FALSE(mech.cc.connected());
  ASSERT_FALSE(mech.enc.connected());
  EXPECT_DOUBLE_EQ(mech.b.position(), 1);
  EXPECT_DOUBLE_EQ(mech.gyro.yaw(), 0);
  EXPECT_DOUBLE_EQ(mech.cc.position(), 0.2);
  EXPECT_DOUBLE_EQ(mech.enc.position(), 0.4);
  EXPECT_EQ(mech.b.velocity(), 0.0);
  EXPECT_EQ(mech.b.voltage(), 0.0);
  EXPECT_EQ(mech.b.current(), 0.0);
  EXPECT_EQ(mech.b.supply_current_a(), 0.0);
  EXPECT_EQ(mech.gyro.yaw_rate(), 0.0);
  EXPECT_EQ(mech.cc.velocity(), 0.0);
  EXPECT_EQ(mech.enc.velocity(), 0.0);
}

// An invalid sample carries zero (hardware::MarkInvalid), which is no
// position: read through a rezero it would be a jump to -offset, and on any
// position a jump to 0, that a display, a log or an odometry delta takes for
// motion. Scenario: a rezeroed motor at 1 (raw 3) with non-zero voltage and
// currents, a rezeroed gyro at 0 (raw 0.25), a CANcoder at 0.2 and an encoder
// at 0.4 all stop answering. Each position reads the last valid value it had,
// connected() reads false, and the rates and efforts read the State's zero;
// the next valid sample is read as it is.
// REQ-CONTRACT-34
TEST_F(MechTest, InvalidSampleHoldsTheLastValidPosition) {
  ASSERT_NO_FATAL_FAILURE(SeedRezeroedDevices(sim, mech, *hw, 0.5));
  for (const char* device : {"b", "gyro", "cc", "enc"}) {
    hw->set_connected("mech", device, false);
  }
  sim.step(10ms);
  ExpectHeldPositionsAndZeroedRates(mech);

  hw->set_motor("mech", "b", 5, 2);
  hw->set_gyro("mech", "gyro", 0.5, 0.5);
  for (const char* device : {"b", "gyro", "cc", "enc"}) {
    hw->set_connected("mech", device, true);
  }
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(mech.b.position(), 3);
  EXPECT_DOUBLE_EQ(mech.gyro.yaw(), 0.25);
}

// A stale link is an invalid sample too: connected() reads false, and a node
// cannot tell it from the gateway's. Scenario: a rezeroed motor at 1 (raw 3)
// turning at 2 rot/s with 11.5 V applied and drawing current, a rezeroed gyro
// turning at -0.5 rot/s, a CANcoder at 0.2 turning at 0.3 rot/s and a RoboRIO
// encoder at 0.4 turning at 0.6 rot/s, then no State for longer than
// command_timeout_us. Each position holds its last valid value through its
// rezero offset, and every rate and effort reads zero, not the last live value
// (a yaw rate of -0.5 rot/s on a gyro reported disconnected).
// REQ-CONTRACT-34
TEST_F(MechTest, StaleLinkHoldsPositionsAndZeroesRatesAndEfforts) {
  ASSERT_NO_FATAL_FAILURE(SeedRezeroedDevices(sim, mech, *hw, -0.5));
  ASSERT_DOUBLE_EQ(mech.b.velocity(), 2);
  ASSERT_DOUBLE_EQ(mech.gyro.yaw_rate(), -0.5);
  ASSERT_DOUBLE_EQ(mech.enc.velocity(), 0.6);

  hw.reset();       // the bridge goes silent
  sim.step(150ms);  // past [robot] command_timeout_us
  ExpectHeldPositionsAndZeroedRates(mech);
}

// A backend whose every Read returns `read`, as PhoenixBackend reports a
// device that stopped answering: its last readings, their ages grown since,
// marked invalid.
class FixedReadBackend final : public hardware::Backend {
 public:
  explicit FixedReadBackend(const hardware::State& read) : read_{read} {}
  bool Configure(const hardware::Config& /*config*/) override { return true; }
  bool Read(hardware::State& state) override {
    state.motors = read_.motors;
    state.sensors = read_.sensors;
    return true;
  }
  bool Apply(std::span<const hardware::MotorRequest> /*requests*/) override {
    return true;
  }
  std::span<const std::uint16_t> ApplyFailedDevices() const override {
    return {};
  }
  void Neutral() override {}

 private:
  hardware::State read_;
};

// A disconnected motor or CAN sensor in SimHardware publishes the sample the
// gateway publishes for the same readings marked invalid
// (hardware::MarkInvalid): every measurement zero, its ages grown from its
// last frame by the sample time since (as Phoenix reports a signal that
// stopped) and, while the signal is younger than 500 ms, its temperature as
// last read, so a node reads in a Sim test what it reads on the robot.
// Scenario: motor a at 1.5 rot, -2 rot/s, 62.5 C, 18.25 A supply and 40.04 A
// stator, with 300 and 400 us ages, and CANcoder cc at 0.2 rot, 0.3 rot/s,
// with 500 and 600 us ages, stop answering.
// REQ-CONTRACT-34
TEST_F(MechTest, ADisconnectedDeviceIsTheGatewaysInvalidSample) {
  hw->set_motor("mech", "a", 1.5, -2.0, 300, 400, 62.5, 18.25, 40.04);
  hw->set_cancoder("mech", "cc", 0.2, 0.3, 500, 600);
  sim.step(5ms);
  hardware::State read = LatestState(sim);  // as the devices last answered
  ASSERT_TRUE(read.motors[0].valid);
  ASSERT_TRUE(read.sensors[0].valid);

  hw->set_connected("mech", "a", false);
  hw->set_connected("mech", "cc", false);
  sim.step(10ms);  // a State the node has drained
  const hardware::State simulated = LatestState(sim);

  // The gateway, reading the same devices since they stopped answering.
  const auto since_us = static_cast<std::uint32_t>(simulated.sample_time_us -
                                                   read.sample_time_us);
  ASSERT_EQ(since_us, 10'000u);
  read.motors[0].valid = false;  // motor a, the config's first
  read.motors[0].position_age_us += since_us;
  read.motors[0].velocity_age_us += since_us;
  read.sensors[0].valid = false;  // CANcoder cc, its first sensor
  read.sensors[0].position_age_us += since_us;
  read.sensors[0].velocity_age_us += since_us;
  FixedReadBackend backend{read};
  hardware::Gateway gateway{link.config().hardware, backend, 1};
  gateway.Tick(1'000'000, false);
  Packet packet{};
  packet.size = static_cast<std::uint32_t>(
      hardware::Encode(gateway.snapshot(), packet.data));
  hardware::State published{};
  ASSERT_TRUE(hardware::Decode(packet.bytes(), published));

  EXPECT_EQ(simulated.motors[0], published.motors[0]);
  EXPECT_EQ(simulated.sensors[0], published.sensors[0]);
  EXPECT_FALSE(mech.a.connected());
  EXPECT_DOUBLE_EQ(mech.a.temperature_c(), 62.5);
  EXPECT_EQ(mech.a.velocity(), 0.0);
}

// REQ-OPS-20: Motor::hardware_index returns the motor's slot in configured
// motor order (config.hardware.motors / /hw/status motor_fault_mask),
// independent of the
// order handles are opened on a node or non-motor handles opened before them.
TEST(Devices, MotorHardwareIndexMatchesConfiguredMotorOrder) {
  constexpr const char* kMultiMotorToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.alpha.motors.first]
can_id = 10

[subsystems.beta.digital_inputs.beam]
dio = 0
[subsystems.beta.motors.second]
can_id = 11
[subsystems.beta.motors.third]
can_id = 12
)";
  struct Alpha {
    explicit Alpha(Node& n) : first{n, "first"} { AllowUntargetedOutputs(n); }
    Motor first;
  };
  struct Beta {
    // Open a non-motor handle first and motors in reverse order so per-node
    // device indices differ from configured hardware motor indices.
    explicit Beta(Node& n)
        : beam{n, "beam"},
          third{n, "third"},
          second{n, "second"},
          second_dup{n, "second"} {
      AllowUntargetedOutputs(n);
    }
    DigitalInput beam;
    Motor third;
    Motor second;
    Motor second_dup;
  };
  auto sim = Sim::FromToml(kMultiMotorToml);
  auto& alpha = sim.add<Alpha>("alpha");
  auto& beta = sim.add<Beta>("beta");
  const auto& motors =
      sim.node("beta").extension<HardwareLink>().config().hardware.motors;
  ASSERT_EQ(motors.size(), 3u);
  const auto expect_slot = [&](const Motor& motor, std::string_view name) {
    const std::uint8_t idx = motor.hardware_index();
    ASSERT_LT(idx, motors.size());
    EXPECT_EQ(motors[idx].name, name);
  };
  expect_slot(alpha.first, "first");
  expect_slot(beta.second, "second");
  expect_slot(beta.third, "third");
  EXPECT_EQ(beta.second.hardware_index(), beta.second_dup.hardware_index());
  EXPECT_NE(alpha.first.hardware_index(), beta.second.hardware_index());
  EXPECT_NE(beta.second.hardware_index(), beta.third.hardware_index());
  EXPECT_NE(alpha.first.hardware_index(), beta.third.hardware_index());
}

}  // namespace
}  // namespace talos
