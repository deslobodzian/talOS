#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/devices/testing_test_support.h"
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
using testing_test_support::DriveAll;
using testing_test_support::kRobotToml;
using testing_test_support::LatestState;
using testing_test_support::SendRequest;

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

}  // namespace
}  // namespace talos::testing
