#include "talOS/hardware/config.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_test_support.h"
#include "talOS/configuration/config_toml.h"

namespace talos::config {
namespace {

TEST(ConfigTest, RejectsNonBooleanCriticalFlag) {
  for (const auto value : {"0", "\"false\"", "[]", "{}"}) {
    EXPECT_THROW(
        ParseRobotConfigString(std::string{"[subsystems.test]\ncritical = "} +
                               value + std::string{kMotor}),
        std::invalid_argument);
  }
}

// REQ-CONTRACT-17
TEST(ConfigTest, RejectsMalformedStructuralTablesAndUnknownMotorKeys) {
  for (const auto* text :
       {"robot = 1\n[subsystems.test]\n", "[subsystems]\ntest = 1\n"}) {
    EXPECT_THROW(ParseRobotConfigString(text), std::invalid_argument);
  }
  for (const auto* section :
       {"motors", "sensors", "digital_inputs", "digital_outputs",
        "analog_inputs", "encoders", "pwm_outputs"}) {
    EXPECT_THROW(ParseRobotConfigString(std::string("[subsystems.test]\n") +
                                        section + " = 1\n"),
                 std::invalid_argument);
  }
  ExpectRejected("canid = 2\n");
  for (int slot = 0; slot < 3; ++slot) {
    ExpectRejected("slot" + std::to_string(slot) + " = 1\n");
    ExpectRejected("[subsystems.test.motors.m1.slot" + std::to_string(slot) +
                   "]\nunknown = 1\n");
  }
}

TEST(ConfigTest, RejectsInvalidFollowerAndGravityDeclarations) {
  ExpectRejected("oppose_master = false\n");
  ExpectRejected("follow = \"missing\"\n");
  ExpectRejected("[subsystems.test.motors.m1.slot0]\ngravity_type = \"bad\"\n");
  ExpectRejected(
      "follow = \"sensor\"\n[subsystems.test.sensors.sensor]\ncan_id = 2\n");
  ExpectRejected(
      "follow = \"other\"\n[subsystems.other.motors.other]\ncan_id = 2\n");
}

// REQ-CONTRACT-39: foc defaults off, so a config written before the key
// sends no Phoenix Pro request; a follower copies its master's output, so
// foc on one is refused, naming the follower, the key and the master.
TEST(ConfigTest, MotorFocDefaultsOffAndIsRefusedOnAFollower) {
  EXPECT_FALSE(Parse("").hardware.motors.at(0).foc);
  EXPECT_TRUE(Parse("foc = true\n").hardware.motors.at(0).foc);
  ExpectRejected("foc = 1\n");
  constexpr std::string_view kFollower =
      "foc = true\n[subsystems.test.motors.m2]\ncan_id = 2\nfollow = \"m1\"\n";
  EXPECT_FALSE(Parse(kFollower).hardware.motors.at(1).foc);
  // The key, the follower and its master, whatever the wording.
  ExpectRejectedNaming(std::string(kFollower) + "foc = true\n",
                       {"foc", "m2", "m1"});
}

// REQ-SAFE-43: max_torque_current_a defaults to 0, which refuses the
// torque-current mode, so a config written before the key drives no motor in
// it. Config load refuses a value that is negative, non-finite, above
// stator_limit_a, set without foc = true (TorqueCurrentFOC is a Phoenix Pro
// request), set on a follower, or set on a master (a follower copies its
// torque current but not its duty cap, so max_voltage would not hold the
// pair), naming the motors and the key.
TEST(ConfigTest, MotorTorqueCurrentLimitNeedsFocAndStaysWithinTheStatorLimit) {
  EXPECT_EQ(Parse("").hardware.motors.at(0).max_torque_current_a, 0.0);
  EXPECT_EQ(Parse("foc = true\nstator_limit_a = 30.0\n"
                  "max_torque_current_a = 30.0\n")
                .hardware.motors.at(0)
                .max_torque_current_a,
            30.0);
  for (const auto* value : {"-1.0", "nan", "inf", "-inf"}) {
    ExpectRejectedNaming(
        std::string("foc = true\nmax_torque_current_a = ") + value + "\n",
        {"max_torque_current_a", "m1"});
  }
  ExpectRejectedNaming(
      "foc = true\nstator_limit_a = 30.0\nmax_torque_current_a = 30.5\n",
      {"max_torque_current_a", "m1"});
  ExpectRejectedNaming("max_torque_current_a = 5.0\n",
                       {"max_torque_current_a", "m1"});
  ExpectRejectedNaming(
      "foc = true\n[subsystems.test.motors.m2]\ncan_id = 2\n"
      "follow = \"m1\"\nmax_torque_current_a = 5.0\n",
      {"max_torque_current_a", "m2", "m1"});
  ExpectRejectedNaming(
      "foc = true\nmax_torque_current_a = 5.0\n"
      "[subsystems.test.motors.m2]\ncan_id = 2\nfollow = \"m1\"\n",
      {"max_torque_current_a", "'m1'", "'m2'"});
}

// An absent key keeps Phoenix's default (an enabled normally open switch), so
// a robot that never names its limit inputs behaves as before the keys existed.
TEST(ConfigTest, MotorLimitSwitchesDefaultToPhoenixAndRejectUnknownTypes) {
  using hardware::LimitSwitch;
  const auto defaults = Parse("").hardware.motors.at(0);
  EXPECT_EQ(defaults.forward_limit_switch, LimitSwitch::kNormallyOpen);
  EXPECT_EQ(defaults.reverse_limit_switch, LimitSwitch::kNormallyOpen);
  const auto set = Parse(
                       "forward_limit_switch = \"NormallyClosed\"\n"
                       "reverse_limit_switch = \"Disabled\"\n")
                       .hardware.motors.at(0);
  EXPECT_EQ(set.forward_limit_switch, LimitSwitch::kNormallyClosed);
  EXPECT_EQ(set.reverse_limit_switch, LimitSwitch::kDisabled);
  ExpectRejected("forward_limit_switch = \"normally_open\"\n");
  ExpectRejected("reverse_limit_switch = false\n");
}

TEST(ConfigTest, DeterministicOrderingIndependentOfTomlTableOrder) {
  const auto config = ParseRobotConfigString(R"(
[subsystems.sub_z.motors.z_motor]
can_id = 1
[subsystems.sub_a.motors.b_motor]
can_id = 2
[subsystems.sub_a.motors.a_motor]
can_id = 3
[subsystems.sub_a.sensors.s_sensor]
can_id = 4
)");
  ASSERT_EQ(config.hardware.motors.size(), 3u);
  const auto reordered = ParseRobotConfigString(R"(
[subsystems.sub_a.sensors.s_sensor]
can_id = 4
[subsystems.sub_a.motors.a_motor]
can_id = 3
[subsystems.sub_a.motors.b_motor]
can_id = 2
[subsystems.sub_z.motors.z_motor]
can_id = 1
)");
  EXPECT_EQ(config.hardware, reordered.hardware);
  EXPECT_EQ(config.subsystems.at("sub_a").motors,
            reordered.subsystems.at("sub_a").motors);
}

// REQ-SAFE-26: position_frame = "absolute" without RemoteCANcoder feedback
// is refused, naming position_frame.
TEST(ConfigTest, RejectsParserOwnedErrors) {
  ExpectRejected(
      "[subsystems.test.motors.m2]\nbus = \"can_s2\"\n");  // no can_id
  ExpectRejected("[subsystems.test.motors.m2]\ncan_id = \"2\"\n");
  ExpectRejected(
      "[subsystems.test.motors.m2]\ncan_id = 2\ntype = \"SparkMax\"\n");
  ExpectRejected(
      "[subsystems.test.sensors.s]\ncan_id = 2\ntype = \"kCANcoder\"\n");
  ExpectRejected(
      "[subsystems.test.encoders.e]\ntype = \"Quadrature\"\ndio_a = 0\ndio_b = "
      "1\n");
  ExpectRejected("[subsystems.test.encoders.e]\ndio_a = 0\n");  // no dio_b
  ExpectRejected("[subsystems.test.analog_inputs.a]\nanalog = 0\n");
  ExpectRejected("[subsystems.test.pwm_outputs.p]\npwm = 0\n");
  ExpectRejected(
      "[subsystems.test.motors.m2]\ncan_id = 2\nfeedback = \"rotor\"\n");
  ExpectRejected(
      "[subsystems.test.motors.m2]\ncan_id = 2\nfeedback = "
      "\"RemoteCANcoder\"\n");
  ExpectRejected(R"(
[subsystems.test.sensors.enc]
can_id = 2
[subsystems.test.motors.m2]
can_id = 3
feedback_sensor = "enc"
)");  // Rotor feedback naming a sensor.
  // A rotor frame restarts with the TalonFX, so it is never absolute.
  ExpectRejectedNaming(
      "[subsystems.test.motors.m2]\ncan_id = 2\nposition_frame = "
      "\"absolute\"\n",
      "position_frame");
  ExpectRejectedNaming(
      "[subsystems.test.motors.m2]\ncan_id = 2\nposition_frame = "
      "\"power_on\"\n",
      "position_frame");
  ExpectRejected(R"(
[subsystems.test.motors.steer]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "ghost_encoder"
)");
  ExpectRejected("[unknown_top_level]\nfoo = 1\n");
  EXPECT_THROW(
      ParseRobotConfigString("typo_key = \"val\"\n" + std::string(kMotor)),
      std::invalid_argument);
}

TEST(ConfigTest, RejectsCrossSubsystemClaims) {
  ExpectRejected(R"(
[subsystems.subA.sensors.encA]
can_id = 20
[subsystems.subB.motors.steerB]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "encA"
)");
  ExpectRejected(R"(
[subsystems.drivetrain.motors.steer]
can_id = 2
[subsystems.drivetrain.geometry]
modules = [{ name = "m1", drive = "m1", steer = "steer" }]
)");
  ExpectRejected(R"(
[subsystems.drivetrain.motors.steer]
can_id = 2
[subsystems.drivetrain.geometry]
modules = [{ name = "m1", drive = "steer", steer = "nonexistent_steer" }]
)");
}

// Ranges and exclusive ownership belong to hardware::Validate; these prove the
// parsed fields reach it.
TEST(ConfigTest, ValidateRunsOnParsedConfig) {
  ExpectRejected("[subsystems.other.motors.m2]\ncan_id = 1\n");
  ExpectRejected(R"(
[subsystems.test.digital_inputs.d]
dio = 3
[subsystems.test.encoders.e]
dio_a = 3
dio_b = 4
)");
  ExpectRejected("[robot]\nperiod_us = 500\n");
  ExpectRejected(
      "[subsystems.test.sensors.s]\ncan_id = 20\noffset_rot = 0.5\n");
  // A refused gain names its motor, slot, key and value.
  for (const auto& [body, named] :
       {std::pair{"slot0 = { p = -0.5 }\n", "slot0.p = -0.5"},
        std::pair{"slot2 = { v = -0.25 }\n", "slot2.v = -0.25"}}) {
    ExpectRejectedNaming(
        std::string("[subsystems.test.motors.m2]\ncan_id = 2\n") + body,
        {"m2", named});
  }
  // Negative finite s and g are accepted (e.g., over-sprung arms).
  EXPECT_NO_THROW(
      static_cast<void>(Parse("[subsystems.test.motors.m2]\ncan_id = 2\n"
                              "slot2 = { s = -0.1, g = -0.25 }\n")));
  ExpectRejected(R"(
[subsystems.test.sensors.imu]
type = "Pigeon2"
can_id = 30
[subsystems.test.motors.steer]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "imu"
)");
  // A robot with no motor is valid (REQ-CONTRACT-35).
  EXPECT_NO_THROW(
      ParseRobotConfigString("[subsystems.test.sensors.s]\ncan_id = 1\n"));
}

// A motor's limits, gearing and Motion Magic profile, each at its edge.
// Cruise above max_velocity_rps would let a Motion Magic move run faster
// than the velocity the motor is limited to: only velocity demands are
// clamped to it.
// REQ-CONTRACT-17
TEST(ConfigTest, MotorLimitsGearingAndProfileAreRefusedPastTheirBounds) {
  std::vector<Bound> rows;
  for (const std::string_view key :
       {"supply_limit_a", "stator_limit_a", "max_voltage",
        "rotor_to_sensor_ratio", "sensor_to_mechanism_ratio",
        "max_velocity_rps", "cruise_velocity_rps", "acceleration_rps2"}) {
    rows.push_back(
        MotorBound(std::string{key} + " > 0", key, kSmallestPositive, "0"));
    rows.push_back(MotorBound(std::string{key} + " finite", key, "", "nan"));
  }
  rows.push_back(MotorBound("max_voltage <= 12", "max_voltage", "12",
                            "12.000000000000002"));
  rows.push_back(MotorBound("cruise_velocity_rps <= max_velocity_rps",
                            "cruise_velocity_rps", "10", "10.000000000000002",
                            "max_velocity_rps = 10\n"));
  rows.push_back(
      MotorBound("jerk_rps3 >= 0", "jerk_rps3", "0", kSmallestNegative));
  rows.push_back(MotorBound("jerk_rps3 finite", "jerk_rps3", "", "inf"));
  for (const auto& row : rows) ExpectBound(row);
}

// The RoboRIO's and Phoenix's ranges, each at its edge: CAN ids 0..62 (63
// is Phoenix's broadcast), analog channels 0..7, PWM channels 0..19
// (onboard and MXP), every key that claims a digital channel 0..30 (DIO
// header, MXP and SPI header), status_hz up to 1000 (Phoenix's fastest
// signal update), each device kind's cap (tools/data_flow_sizes_test.cc), an
// offset_rot in [-0.5, 0.5) and a quadrature encoder's counts_per_rev above 0
// (a count is divided by it). REQ-CONTRACT-17
TEST(ConfigTest, HardwareRangesAreRefusedPastTheirBounds) {
  constexpr std::string_view kMotorCan = "[subsystems.test.motors.lift]\n";
  constexpr std::string_view kCancoder =
      "[subsystems.test.sensors.enc]\ncan_id = 1\n";
  constexpr std::string_view kAnalog = "[subsystems.test.analog_inputs.pot]\n";
  constexpr std::string_view kPwm = "[subsystems.test.pwm_outputs.light]\n";
  constexpr std::string_view kDutyCycle =
      "[subsystems.test.encoders.abs]\ntype = \"DutyCycleEncoder\"\n"
      "dio = 0\n";
  constexpr std::string_view kQuadrature =
      "[subsystems.test.encoders.quad]\ndio_a = 0\ndio_b = 1\n";
  constexpr std::string_view kRobot =
      "[subsystems.test.sensors.enc]\ncan_id = 1\n[robot]\n";
  const auto row = [](std::string rule, std::string_view base,
                      std::string_view key, std::string_view accepted,
                      std::string_view refused, std::string_view device) {
    std::vector<std::string> named{std::string{key} + " = " +
                                   std::string{refused}};
    if (!device.empty()) named.emplace_back(device);
    return Bound{std::move(rule),
                 std::string{base} + std::string{key} + " = @\n",
                 std::string{accepted}, std::string{refused}, std::move(named)};
  };
  std::vector<Bound> rows = {
      row("motor can_id <= 62", kMotorCan, "can_id", "62", "63", "lift"),
      row("motor can_id >= 0", kMotorCan, "can_id", "0", "-1", "lift"),
      row("sensor offset_rot >= -0.5", kCancoder, "offset_rot", "-0.5",
          "-0.5000000000000001", "enc"),
      row("sensor offset_rot < 0.5", kCancoder, "offset_rot",
          "0.49999999999999994", "0.5", "enc"),
      row("analog channel <= 7", kAnalog, "channel", "7", "8", "pot"),
      row("analog channel >= 0", kAnalog, "channel", "0", "-1", "pot"),
      row("PWM channel <= 19", kPwm, "channel", "19", "20", "light"),
      row("PWM channel >= 0", kPwm, "channel", "0", "-1", "light"),
      row("status_hz <= 1000", kRobot, "status_hz", "1000",
          "1000.0000000000001", ""),
      row("duty-cycle offset_rot >= -0.5", kDutyCycle, "offset_rot", "-0.5",
          "-0.5000000000000001", "abs"),
      row("duty-cycle offset_rot < 0.5", kDutyCycle, "offset_rot",
          "0.49999999999999994", "0.5", "abs"),
      row("counts_per_rev > 0", kQuadrature, "counts_per_rev",
          kSmallestPositive, "0", "quad"),
  };
  // Every key that claims a RoboRIO digital channel, in 0..30.
  const struct {
    std::string_view base;
    std::string_view key;
    std::string_view device;
  } kDioKeys[] = {
      {"[subsystems.test.digital_inputs.home]\n", "dio", "home"},
      {"[subsystems.test.digital_outputs.light]\n", "dio", "light"},
      {"[subsystems.test.encoders.quad]\ndio_b = 1\n", "dio_a", "quad"},
      {"[subsystems.test.encoders.quad]\ndio_a = 1\n", "dio_b", "quad"},
      {"[subsystems.test.encoders.abs]\ntype = \"DutyCycleEncoder\"\n", "dio",
       "abs"},
  };
  for (const auto& dio : kDioKeys) {
    rows.push_back(
        row(std::string{dio.device} + " " + std::string{dio.key} + " <= 30",
            dio.base, dio.key, "30", "31", dio.device));
    rows.push_back(
        row(std::string{dio.device} + " " + std::string{dio.key} + " >= 0",
            dio.base, dio.key, "0", "-1", dio.device));
  }
  // The parser's own refusal, before Validate.
  rows.push_back({"status_hz > 0",
                  std::string{kRobot} + "status_hz = @\n",
                  "",
                  "0",
                  {"status_hz"}});
  // `count` devices of `section`, the i-th set up by `keys(i)`.
  const auto devices = [](std::string_view section, std::size_t count,
                          const auto& keys) {
    std::string text;
    for (std::size_t i = 0; i < count; ++i) {
      text += "[subsystems.test." + std::string{section} + ".d" +
              std::to_string(i) + "]\n" + keys(i);
    }
    return text;
  };
  // One past each kind's cap is refused naming the kind, the count and the
  // cap. `documented` is the cap tools/data_flow_sizes_test.cc asserts (its
  // size tags are held to the constants by tools/data_flow_sizes.cc).
  const auto cap = [&](std::string_view section, std::string_view kind,
                       std::size_t documented, std::size_t max,
                       const auto& keys) {
    EXPECT_EQ(max, documented) << section;
    rows.push_back(
        {std::string{section} + " count <= " + std::to_string(max),
         "@",
         devices(section, max, keys),
         devices(section, max + 1, keys),
         {"device count", std::to_string(max + 1) + " " + std::string{kind},
          "the gateway carries at most " + std::to_string(max)}});
  };
  const auto numbered = [](const std::string& key, int first) {
    return [key, first](std::size_t i) {
      return key + " = " + std::to_string(static_cast<int>(i) + first) + "\n";
    };
  };
  cap("motors", "motors", 20, hardware::kMaxMotors, numbered("can_id", 1));
  cap("sensors", "sensors", 12, hardware::kMaxSensors, numbered("can_id", 1));
  cap("digital_inputs", "digital inputs", 8, hardware::kMaxDigitalInputs,
      numbered("dio", 0));
  cap("digital_outputs", "digital outputs", 4, hardware::kMaxDigitalOutputs,
      numbered("dio", 0));
  cap("analog_inputs", "analog inputs", 4, hardware::kMaxAnalogInputs,
      numbered("channel", 0));
  cap("encoders", "encoders", 4, hardware::kMaxEncoders, [](std::size_t i) {
    return "dio_a = " + std::to_string(2 * i) +
           "\ndio_b = " + std::to_string(2 * i + 1) + "\n";
  });
  cap("pwm_outputs", "PWM outputs", 4, hardware::kMaxPwmOutputs,
      numbered("channel", 0));
  cap("leds", "LEDs", 2, hardware::kMaxLeds, numbered("can_id", 1));
  for (const auto& bound : rows) ExpectBound(bound);
}

struct MotorCeilingCase {
  std::string_view key;
  std::string_view at_ceiling;
  std::string_view past_ceiling;
  std::string_view ceiling;
};

class MotorCeilingBoundTest
    : public ::testing::TestWithParam<MotorCeilingCase> {};

// The gateway refuses a configuration whose motor limits pass its ceilings
// (hardware::CheckCeilings), and then nothing configures and the robot never
// drives. Config load refuses the same limits, naming the motor, the key,
// the value and the ceiling, and what it accepts at a ceiling the gateway
// accepts too.
// REQ-CONTRACT-17
TEST_P(MotorCeilingBoundTest, RefusedAboveGatewayCeilingAtLoad) {
  const auto& row = GetParam();
  const auto config = [&](std::string_view value) {
    return std::string{kLift} + std::string{row.key} + " = " +
           std::string{value} + "\n";
  };
  SCOPED_TRACE(config(row.past_ceiling));
  const auto at = ParseRobotConfigString(config(row.at_ceiling));
  EXPECT_TRUE(hardware::CheckCeilings(at.hardware).ok)
      << hardware::CheckCeilings(at.hardware).reason;
  ExpectInvalidNaming(
      [&] {
        const auto past = ParseRobotConfigString(config(row.past_ceiling));
        ADD_FAILURE() << "config load accepted what the gateway refuses: "
                      << hardware::CheckCeilings(past.hardware).reason;
      },
      {"lift", std::string{row.key} + " = " + std::string{row.past_ceiling},
       row.ceiling});
}

INSTANTIATE_TEST_SUITE_P(
    GatewayCeilings, MotorCeilingBoundTest,
    ::testing::Values(
        MotorCeilingCase{"supply_limit_a", "80", "80.00000000000001", "80"},
        MotorCeilingCase{"stator_limit_a", "160", "160.00000000000003", "160"},
        MotorCeilingCase{"stator_limit_a", "160", "180", "160"},
        MotorCeilingCase{"max_velocity_rps", "130", "130.00000000000003",
                         "130"}));

// Every node's Driver Station view expires at command_timeout_us, and a packet
// can follow the previous one by 20000 us plus a gateway period: the timeout
// spans two such gaps, 2 * (20000 + period_us).
// REQ-SAFE-26
TEST(ConfigTest, CommandTimeoutSpansTwoDriverStationPacketGaps) {
  const auto robot_toml = [](int period_us, int timeout_us) {
    return "[robot]\nperiod_us = " + std::to_string(period_us) +
           "\ncommand_timeout_us = " + std::to_string(timeout_us) + "\n";
  };
  ExpectRejectedNaming(robot_toml(5000, 49999), "command_timeout_us");
  EXPECT_NO_THROW(Parse(robot_toml(5000, 50000)));
  ExpectRejectedNaming(robot_toml(20000, 79999), "command_timeout_us");
  EXPECT_NO_THROW(Parse(robot_toml(20000, 80000)));
}

// The RoboRIO loop ticks at [robot] period_us and arms its watchdog from it,
// so a period past 20000 us would neutralize an expired command, or a stalled
// loop, that much later; config load refuses a period outside
// [1000, 20000] us, naming the key and the value. The timeout leaves both
// the timeout and the actuator owner rules satisfied at every period here.
// REQ-CONTRACT-17
TEST(ConfigTest, GatewayPeriodIsBetweenOneAndTwentyMilliseconds) {
  const auto robot_toml = [](int period_us) {
    return "[robot]\nperiod_us = " + std::to_string(period_us) +
           "\ncommand_timeout_us = 100000\n";
  };
  EXPECT_NO_THROW(Parse(robot_toml(1000)));
  EXPECT_NO_THROW(Parse(robot_toml(20000)));
  ExpectRejectedNaming(robot_toml(999), "period_us = 999");
  ExpectRejectedNaming(robot_toml(20001), "period_us = 20001");
}

// The bridge holds an actuator owner's last request for at least two of its
// periods and at least half the command timeout, and the gateway refuses a
// merged command whose oldest observation is command_timeout_us old, so every
// owner's period is at most a quarter of it.
// REQ-SAFE-26
TEST(ConfigTest, ActuatorOwnerPeriodIsAtMostAQuarterOfTheCommandTimeout) {
  const auto parse = [](const std::string& subsystems) {
    return ParseRobotConfigString("[robot]\ncommand_timeout_us = 100000\n" +
                                  subsystems);
  };
  // Each output kind alone makes its subsystem an actuator owner (the config
  // needs a motor somewhere, so the others sit beside kMotor's).
  for (const std::string device :
       {"motors.m]\ncan_id = 2\n", "digital_outputs.d]\ndio = 0\n",
        "pwm_outputs.p]\nchannel = 0\n"}) {
    const auto owner = [&](int period_us) {
      return parse(
          "[subsystems.arm]\nperiod_us = " + std::to_string(period_us) +
          "\n[subsystems.arm." + device + std::string{kMotor});
    };
    EXPECT_NO_THROW(owner(25000)) << device;
    ExpectInvalidNaming([&] { static_cast<void>(owner(25001)); },
                        {"period_us", "command_timeout_us"});
  }
  // A node that only reads may be slow.
  EXPECT_NO_THROW(
      parse("[subsystems.camera]\nperiod_us = 200000\n"
            "[subsystems.camera.digital_inputs.d]\ndio = 0\n" +
            std::string{kMotor}));
}

// REQ-CONTRACT-17
TEST(ConfigTest, ControllerAddressOverridesAndRejectsInvalidEndpoints) {
  const auto config = Parse(R"(
[robot]
controller_address = "10.56.87.2"
controller_port = 5804
local_port = 5805
)");

  // CLI override wins over the deployment configuration.
  EXPECT_EQ(ResolveControllerAddress(config, "10.0.0.5"), "10.0.0.5");
  EXPECT_EQ(ResolveControllerAddress(config, ""), "10.56.87.2");
  EXPECT_EQ(ResolveControllerPort(config, 5900), 5900);
  EXPECT_EQ(ResolveControllerPort(config, 0), 5804);
  EXPECT_EQ(ResolveLocalPort(config, 5901), 5901);
  EXPECT_EQ(ResolveLocalPort(config, 0), 5805);

  ExpectRejected("[robot]\ncontroller_port = 0\n");
  ExpectRejected("[robot]\ncontroller_address = \"\"\n");
  // The bridge's socket takes an IPv4 literal and resolves no hostname.
  ExpectRejected("[robot]\ncontroller_address = \"roborio-5687-frc.local\"\n");
  EXPECT_THROW(ResolveControllerAddress(config, "roborio.local"),
               std::invalid_argument);
  // Port flags: a decimal port in range, never wrapped or truncated.
  EXPECT_EQ(ParsePortFlag("--remote-port", "5802"), 5802);
  for (const char* bad : {"0", "65536", "70000", "-1", "5802x", ""}) {
    EXPECT_THROW(ParsePortFlag("--remote-port", bad), std::invalid_argument)
        << bad;
  }
  // Ephemeral port 0 is accepted only when the flag opts in
  // (--studio-http-port).
  EXPECT_EQ(ParsePortFlag("--studio-http-port", "0", /*allow_zero=*/true), 0);
  EXPECT_EQ(ParsePortFlag("--studio-http-port", "65535", /*allow_zero=*/true),
            65535);
  for (const char* bad : {"65536", "70000", "-1", "0x", ""}) {
    EXPECT_THROW(ParsePortFlag("--studio-http-port", bad, /*allow_zero=*/true),
                 std::invalid_argument)
        << bad;
  }
}

// REQ-OPS-25, REQ-CONTRACT-17: [robot] local_address defaults to empty
// (wildcard), validates IPv4 literals strictly when set, and yields to a
// non-empty CLI --local-address override.
TEST(ConfigTest, LocalAddressDefaultsEmptyValidatesIpv4AndPrefersCliOverride) {
  const auto omitted = Parse("");
  EXPECT_TRUE(omitted.local_address.empty());
  EXPECT_EQ(ResolveLocalAddress(omitted, ""), "");
  EXPECT_EQ(ResolveLocalAddress(omitted, "10.56.87.6"), "10.56.87.6");

  const auto configured = Parse("[robot]\nlocal_address = \"10.56.87.5\"\n");
  EXPECT_EQ(configured.local_address, "10.56.87.5");
  EXPECT_EQ(ResolveLocalAddress(configured, ""), "10.56.87.5");
  EXPECT_EQ(ResolveLocalAddress(configured, "10.0.0.9"), "10.0.0.9");

  for (const char* bad : {"\"\"", "123", "\"roborio.local\"", "\"10.0.0\"",
                          "\"256.0.0.1\"", "\"10.0.0.1.2\"", "\"::1\"",
                          "\"fe80::1\"", "\"010.56.87.5\"", "\"10.00.87.5\""}) {
    ExpectRejectedNaming(std::string("[robot]\nlocal_address = ") + bad + "\n",
                         "local_address");
  }

  for (const char* bad_cli :
       {"roborio.local", "10.0.0", "256.0.0.1", "::1", "010.56.87.5"}) {
    SCOPED_TRACE(bad_cli);
    ExpectInvalidNaming(
        [&] { static_cast<void>(ResolveLocalAddress(configured, bad_cli)); },
        {"--local-address"});
  }

  RobotConfig invalid_config = omitted;
  invalid_config.local_address = "010.0.0.1";
  ExpectInvalidNaming(
      [&] { static_cast<void>(ResolveLocalAddress(invalid_config, "")); },
      {"local_address"});
}

// REQ-CONTRACT-17
// Log retention keys of the wrong type or sign are refused, not defaulted.
TEST(ConfigTest, RejectsInvalidLogRetention) {
  EXPECT_EQ(Parse("[robot]\nlog_keep_sessions = 3\n").log_keep_sessions, 3);
  ExpectKeyBadValues("[robot]\n", "log_keep_sessions", {"\"3\"", "0"});
  ExpectKeyBadValues("[robot]\n", "log_max_bytes", {"1.5", "0", "-1"});
}

TEST(ConfigTest, RejectsNonBooleanTargetCoverage) {
  ExpectKeyBadValues("[robot]\n", "require_target_coverage", {"1", "\"true\""});
}

// REQ-CONTRACT-09: a commissioned robot requires target coverage, so a
// config that commissions it and turns coverage off contradicts itself and
// is refused, naming both keys; either key alone loads.
TEST(ConfigTest, CommissionedRefusesTargetCoverageTurnedOff) {
  ExpectRejectedNaming(
      "[robot]\ncommissioned = true\nrequire_target_coverage = false\n",
      {"commissioned", "require_target_coverage"});
  EXPECT_NO_THROW(Parse(
      "[robot]\ncommissioned = false\nrequire_target_coverage = false\n"));
  EXPECT_NO_THROW(
      Parse("[robot]\ncommissioned = true\nrequire_target_coverage = true\n"));
}

TEST(ConfigTest, RejectsInvalidStudioOptions) {
  ExpectRejected("[studio]\nhttp_port = 0\n");
  ExpectRejected("[studio]\nhttp_port = 70000\n");
  ExpectRejected("[studio]\nmax_clients = 0\n");
  ExpectRejected("[studio]\nmax_clients = 65\n");
  ExpectRejected("[studio]\nmax_clients = \"4\"\n");
  ExpectRejected("[studio]\nbridge = \"\"\n");
}

using Sources = std::vector<std::string>;

TEST(ConfigTest, TargetPolicyDefaultsAndOverrides) {
  const auto defaults = ParseRobotConfigString(kMotor);
  EXPECT_EQ(defaults.targets.teleop, (Sources{"teleop"}));
  EXPECT_EQ(defaults.targets.autonomous, (Sources{"auto"}));
  EXPECT_TRUE(defaults.targets.test.empty());
  EXPECT_EQ(defaults.TargetsFor("test"), defaults.targets);
  EXPECT_EQ(defaults.TargetsFor("not_configured"), defaults.targets);

  const auto cfg = Parse(R"(
[robot.targets]
autonomous = ["auto", "align"]
test = ["test"]
[subsystems.wrist]
[subsystems.wrist.targets]
teleop = ["align", "teleop"]
test = []
[subsystems.roller]
)");
  EXPECT_EQ(cfg.targets.teleop, (Sources{"teleop"}));
  EXPECT_EQ(cfg.targets.autonomous, (Sources{"auto", "align"}));
  const TargetPolicy& wrist = cfg.TargetsFor("wrist");
  EXPECT_EQ(wrist.teleop, (Sources{"align", "teleop"}));
  EXPECT_EQ(wrist.autonomous, (Sources{"auto", "align"}));  // the robot's
  EXPECT_TRUE(wrist.test.empty());
  EXPECT_EQ(wrist.Sources(), (Sources{"align", "teleop", "auto"}));
  EXPECT_EQ(cfg.TargetsFor("roller"), cfg.targets);
}

class BadTargetPolicyTest : public ::testing::TestWithParam<const char*> {};

TEST_P(BadTargetPolicyTest, RejectsInvalidPolicy) {
  const char* body = GetParam();
  EXPECT_THROW(ParseRobotConfigString(std::string(body) + std::string(kMotor)),
               std::invalid_argument)
      << body;
}

INSTANTIATE_TEST_SUITE_P(
    InvalidTargetPolicies, BadTargetPolicyTest,
    ::testing::Values(
        "[robot.targets]\nteleoperated = [\"teleop\"]\n",  // unknown mode
        "[robot.targets]\nteleop = \"teleop\"\n",          // not an array
        "[robot.targets]\nteleop = [1]\n",                 // not a name
        "[robot.targets]\nteleop = [\"Teleop\"]\n",        // not a segment
        "[robot.targets]\nteleop = [\"tgt\"]\n",           // abbreviation
        "[robot.targets]\nteleop = [\"a\", \"a\"]\n",      // twice
        "[robot]\ntargets = 3\n",
        "[subsystems.test.targets]\nauto = [\"auto\"]\n",
        "[subsystems.test]\ntargets = [\"teleop\"]\n"));

// A CANcoder reset or boot rereads its absolute angle in [-0.5, 0.5)
// CANcoder rotations (the discontinuity the RoboRIO program configures), so
// an absolute frame's soft limits hold only inside that window: limits of
// [0, 3] at ratio 1 reread at 2.2 as 0.2 and allow 2.8 more rotations up. The
// window is in CANcoder rotations, the limits in mechanism rotations times
// sensor_to_mechanism_ratio.
// REQ-SAFE-26
TEST(ConfigTest, RefusesAbsoluteFrameSoftLimitsOutsideTheCANcoderWindow) {
  const auto config = [](double ratio, double reverse, double forward) {
    std::ostringstream body;
    body << "[subsystems.test.sensors.encoder]\ncan_id = 2\n"
            "[subsystems.test.motors.winch]\ncan_id = 3\n"
            "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"encoder\"\n"
            "position_frame = \"absolute\"\nsoft_limits = true\n"
         << "sensor_to_mechanism_ratio = " << ratio << "\n"
         << "reverse_limit_rot = " << reverse << "\n"
         << "forward_limit_rot = " << forward << "\n";
    return body.str();
  };
  // Inside the window, at both edges: the reverse edge is in it, the
  // forward edge is not.
  EXPECT_NO_THROW(Parse(config(1, -0.5, 0.4999)));
  EXPECT_NO_THROW(Parse(config(2, -0.25, 0.2499)));
  EXPECT_NO_THROW(Parse(config(0.5, -1, 0.999)));
  for (const auto& [ratio, reverse, forward, key] : {
           std::tuple{1.0, 0.0, 3.0, "forward_limit_rot"},
           std::tuple{1.0, -1.0, 1.0, "reverse_limit_rot"},
           std::tuple{1.0, -0.5, 0.5, "forward_limit_rot"},
           std::tuple{1.0, -0.5001, 0.0, "reverse_limit_rot"},
           std::tuple{2.0, -0.25, 0.25, "forward_limit_rot"},
           std::tuple{2.0, -0.2501, 0.0, "reverse_limit_rot"},
       }) {
    ExpectRejectedNaming(config(ratio, reverse, forward),
                         {"winch", key, "sensor_to_mechanism_ratio"});
  }
}

TEST(ConfigTest, RejectsInvalidTeleopDefaultTypes) {
  for (const std::string value :
       {"3", "[]", "{ position_rot = [] }", "{ nested = { value = 1 } }"}) {
    ExpectRejected("[subsystems.test.teleop]\ndefaults = " + value);
  }
}

// REQ-CONTRACT-17: unknown keys in [robot] (such as a misspelled safety or
// timing key) are refused naming the key instead of silently using defaults.
TEST(ConfigTest, RejectsUnknownRobotKeys) {
  ExpectRejectedNaming("[robot]\ncommand_timout_us = 100000\n",
                       {"[robot]", "command_timout_us"});
  // Every known [robot] key still loads.
  EXPECT_NO_THROW(Parse(R"(
[robot]
name = "bench"
period_us = 5000
command_timeout_us = 100000
status_hz = 200.0
commissioned = false
require_target_coverage = false
simulation_only = false
controller_address = "10.56.87.2"
controller_port = 5802
local_port = 5803
log_keep_sessions = 5
log_max_bytes = 1048576
max_restarts = 3
hardware_node = "//talOS/bridge:hardware_node"
sim_gateway = "//talOS/simulation:sim_gateway"
[robot.targets]
teleop = ["teleop"]
)"));
}

// REQ-CONTRACT-17: non-finite floats in teleop scale or defaults are refused
// at config load instead of propagating NaN/Inf into teleop targets.
TEST(ConfigTest, RejectsNonFiniteTeleopScaleAndDefaults) {
  for (const std::string_view bad : {"nan", "inf", "-inf"}) {
    SCOPED_TRACE(bad);
    ExpectRejected(
        "[[subsystems.test.teleop.bindings]]\naxis = 0\n"
        "field = \"velocity_rps\"\nscale = " +
        std::string{bad} + "\n");
    ExpectRejected("[subsystems.test.teleop.defaults]\nvelocity_rps = " +
                   std::string{bad} + "\n");
  }
}

// Other binding shapes are cases in testdata/.
TEST(ConfigTest, RejectsNegativePovAndFractionalPovIndex) {
  for (const std::string binding : {"pov = -45\nwhile_held = { x = 1 }",
                                    "pov = 90\npov_index = 0.0\nwhile_held = "
                                    "{ x = 1 }"}) {
    ExpectRejected("[[subsystems.test.teleop.bindings]]\n" + binding);
  }
}

// REQ-CONTRACT-24, REQ-SAFE-14: an axis binding's deadband is both its output
// dead zone and the band it must return to before teleop arms; one below the
// floor let a stick resting off zero arm and send that as its first command.
// Config load refuses it, naming the binding, the value and the floor; the
// value as written, so one just under the floor never reads as the floor.
TEST(ConfigTest, RejectsTeleopAxisDeadbandBelowTheFloor) {
  const auto binding = [](std::string_view deadband) {
    return "[[subsystems.test.teleop.bindings]]\naxis = 1\n"
           "field = \"velocity_rps\"\nscale = 12.0\ndeadband_frac = " +
           std::string{deadband} + "\n";
  };
  EXPECT_NO_THROW(Parse(binding("0.05")));
  for (const std::string_view deadband : {"0.049", "0.0499999999", "nan"}) {
    ExpectRejectedNaming(
        binding(deadband),
        {"[subsystems.test] teleop.bindings[0]", deadband, "0.05"});
  }
}

// talOS/configuration/testdata: each case is a config tree plus expect.toml
// (`config`, default "robot.toml"; `accept`; `nodes`; `files`, every file the
// config reads besides itself). //tools:sync_manifest_test runs the same
// cases, so the parser and the Bazel manifest cannot disagree untested.
namespace fs = std::filesystem;

std::vector<std::string> Strings(const toml::table& t, const char* key) {
  std::vector<std::string> out;
  if (const auto* arr = t[key].as_array()) {
    for (auto&& v : *arr) {
      const auto value = v.value<std::string>();
      EXPECT_TRUE(value.has_value());
      if (value.has_value()) {
        out.emplace_back(*value);
      }
    }
  }
  return out;
}

std::vector<std::string> Nodes(const RobotConfig& cfg) {
  std::vector<std::string> out;
  for (auto&& [name, sub] :
       *talos::config::TomlData(cfg)["subsystems"].as_table()) {
    if (auto node = (*sub.as_table())["node"].value<std::string>()) {
      out.push_back(*node);
    }
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

TEST(ConfigTest, SharedResolutionCases) {
  const fs::path testdata = "talOS/configuration/testdata";
  for (const auto& dir : fs::directory_iterator(testdata)) {
    const std::string name = dir.path().filename().string();
    SCOPED_TRACE(name);
    const toml::table expect =
        toml::parse_file((dir.path() / "expect.toml").string());
    const std::string config = expect["config"].value_or("robot.toml");
    // A private copy, so files can be deleted to prove which are read.
    ScopedTempDir tmp;
    const fs::path copy = tmp.path() / name;
    fs::create_directories(copy);
    fs::copy(dir.path(), copy, fs::copy_options::recursive);
    const std::string path = (copy / config).string();
    if (!expect["accept"].value_or(false)) {
      EXPECT_THROW(ParseRobotConfig(path), std::invalid_argument);
      continue;
    }
    EXPECT_EQ(Nodes(ParseRobotConfig(path)), Strings(expect, "nodes"));

    const auto files = Strings(expect, "files");
    // Every listed file is read: without it the config does not load.
    for (const auto& file : files) {
      const fs::path saved = copy / (file + ".saved");
      fs::rename(copy / file, saved);
      EXPECT_THROW(ParseRobotConfig(path), std::invalid_argument) << file;
      fs::rename(saved, copy / file);
    }
    // No other file is read: the config loads with all of them gone.
    std::vector<fs::path> others;
    for (const auto& f : fs::recursive_directory_iterator(copy)) {
      const std::string rel = fs::relative(f.path(), copy).generic_string();
      if (f.is_regular_file() && rel != config && rel != "expect.toml" &&
          std::find(files.begin(), files.end(), rel) == files.end()) {
        others.push_back(f.path());
      }
    }
    for (const auto& f : others) fs::remove(f);
    EXPECT_EQ(Nodes(ParseRobotConfig(path)), Strings(expect, "nodes"));
  }
}

// REQ-CONTRACT-17: [robot] max_restarts is validated at config load as an exact
// integer in [1, INT_MAX], and [robot] name/hardware_node/sim_gateway must be
// non-empty strings when present.
TEST(ConfigTest, RejectsInvalidRobotMaxRestartsAndEmptyIdentityStrings) {
  EXPECT_NO_THROW(Parse("[robot]\nmax_restarts = 1\n"));
  EXPECT_NO_THROW(Parse("[robot]\nmax_restarts = " +
                        std::to_string(std::numeric_limits<int>::max()) +
                        "\n"));
  const int64_t above_int_max =
      static_cast<int64_t>(std::numeric_limits<int>::max()) + 1;
  for (const std::string& bad :
       {std::string{"0"}, std::string{"-1"}, std::string{"1.0"},
        std::string{"1.5"}, std::string{"\"3\""}, std::string{"true"},
        std::to_string(above_int_max)}) {
    SCOPED_TRACE(bad);
    ExpectRejectedNaming("[robot]\nmax_restarts = " + bad + "\n",
                         "max_restarts");
  }
  for (const char* key : {"name", "hardware_node", "sim_gateway"}) {
    for (const char* bad : {"\"\"", "123", "true"}) {
      SCOPED_TRACE(std::string(key) + " = " + bad);
      ExpectRejectedNaming(std::string("[robot]\n") + key + " = " + bad + "\n",
                           key);
    }
  }
}

// REQ-SAFE-26, REQ-CONTRACT-17: subsystem period_us must be a positive exact
// integer on every subsystem, and integral floats are rejected for all integer
// configuration fields.
TEST(ConfigTest,
     RejectsNonPositiveSubsystemPeriodAndIntegralFloatsForIntegerFields) {
  for (const std::string_view bad :
       {"0", "-5000", "5000.0", "\"5000\"", "true"}) {
    SCOPED_TRACE(bad);
    // Non-actuator subsystem.
    ExpectRejectedNaming(
        "[subsystems.observer]\nperiod_us = " + std::string{bad} + "\n",
        "period_us");
    // Actuator-owning subsystem.
    ExpectRejectedNaming(
        "[subsystems.test]\nperiod_us = " + std::string{bad} + "\n",
        "period_us");
    // Also enforced when validate_hardware = false (build-time resolve.cc).
    EXPECT_THROW(ParseRobotConfigTable(
                     toml::parse("[subsystems.observer]\nperiod_us = " +
                                 std::string{bad} + "\n"),
                     /*validate_hardware=*/false),
                 std::invalid_argument);
  }
}

class IntegralFloatRejectionTest
    : public ::testing::TestWithParam<std::string_view> {};

// REQ-CONTRACT-17: integral floats are rejected for every integer config field.
TEST_P(IntegralFloatRejectionTest, RejectsIntegralFloat) {
  ExpectRejected(GetParam());
}

INSTANTIATE_TEST_SUITE_P(
    IntegerFields, IntegralFloatRejectionTest,
    ::testing::Values(
        "[robot]\nperiod_us = 5000.0\n",
        "[robot]\ncommand_timeout_us = 100000.0\n",
        "[robot]\ncontroller_port = 5802.0\n", "[robot]\nlocal_port = 5803.0\n",
        "[robot]\nlog_keep_sessions = 5.0\n",
        "[robot]\nlog_max_bytes = 1024.0\n", "[studio]\nhttp_port = 5800.0\n",
        "[studio]\nmax_clients = 4.0\n",
        "[subsystems.test.motors.m2]\ncan_id = 2.0\n",
        "[subsystems.test.sensors.s]\ncan_id = 2.0\n",
        "[subsystems.test.digital_inputs.d]\ndio = 0.0\n",
        "[subsystems.test.digital_outputs.d]\ndio = 0.0\n",
        "[subsystems.test.analog_inputs.a]\nchannel = 0.0\n",
        "[subsystems.test.pwm_outputs.p]\nchannel = 0.0\n",
        "[subsystems.test.encoders.e]\ndio_a = 0.0\ndio_b = 1\n"));

// REQ-CONTRACT-17: duplicate device names are refused naming both subsystems
// (even with validate_hardware = false), follower motors are refused in
// [[simulation.swerve_modules]], and explicit empty follow/feedback_sensor
// strings are rejected.
TEST(ConfigTest,
     RejectsDuplicateDeviceNamesFollowersInSwerveAndEmptyMotorRefs) {
  const std::string dup_across_subs = R"(
[subsystems.arm.motors.shared_name]
can_id = 1
[subsystems.intake.motors.shared_name]
can_id = 2
)";
  for (const bool validate_hw : {true, false}) {
    SCOPED_TRACE(validate_hw ? "validate_hardware=true"
                             : "validate_hardware=false");
    ExpectInvalidNaming(
        [&] {
          static_cast<void>(
              ParseRobotConfigTable(toml::parse(dup_across_subs), validate_hw));
        },
        {"shared_name", "arm", "intake"});
  }

  // Same subsystem, different device tables.
  ExpectInvalidNaming(
      [&] {
        static_cast<void>(ParseRobotConfigTable(
            toml::parse("[subsystems.arm.motors.dup]\ncan_id = 1\n"
                        "[subsystems.arm.sensors.dup]\ncan_id = 2\n"),
            /*validate_hardware=*/false));
      },
      {"dup", "arm"});

  // Follower motor named as swerve_modules drive or steer.
  const std::string swerve_devices = R"(
[subsystems.drive.motors]
m_d0 = { can_id = 10 }
m_s0 = { can_id = 11 }
m_d_follow = { can_id = 12, follow = "m_d0" }
m_s_follow = { can_id = 13, follow = "m_s0" }
)";
  for (const auto& [toml_entry, follower, master] : {
           std::tuple{"[[simulation.swerve_modules]]\n"
                      "drive = \"m_d_follow\"\nsteer = \"m_s0\"\n"
                      "x_m = 0.3\ny_m = 0.3\n",
                      "m_d_follow", "m_d0"},
           std::tuple{"[[simulation.swerve_modules]]\n"
                      "drive = \"m_d0\"\nsteer = \"m_s_follow\"\n"
                      "x_m = 0.3\ny_m = 0.3\n",
                      "m_s_follow", "m_s0"},
       }) {
    SCOPED_TRACE(follower);
    ExpectRejectedNaming(swerve_devices + toml_entry, {follower, master});
  }

  // Explicit empty follow or feedback_sensor strings.
  ExpectRejectedNaming("follow = \"\"\n", "follow");
  ExpectRejectedNaming("feedback_sensor = \"\"\n", "feedback_sensor");
  ExpectRejectedNaming(
      "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"\"\n",
      "feedback_sensor");
}

// REQ-SAFE-26, REQ-CONTRACT-17: RemoteCANcoder + rezero + soft_limits
// combinations fail closed, continuous_wrap contradicts soft_limits, soft limit
// bounds must be finite and ordered (even with validate_hardware = false), and
// RemoteCANcoder feedback_sensor must name a CANcoder.
TEST(ConfigTest,
     RejectsContradictorySoftLimitsContinuousWrapAndInvalidLimitBounds) {
  const std::string remote_prefix = R"(
[subsystems.test.sensors.enc]
can_id = 2
[subsystems.test.motors.arm]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "enc"
)";
  // RemoteCANcoder defaults to position_frame = "rezero", which refuses
  // soft_limits = true whether position_frame is omitted or explicit.
  ExpectRejectedNaming(remote_prefix + "soft_limits = true\n", "soft_limits");
  ExpectRejectedNaming(
      remote_prefix + "position_frame = \"rezero\"\nsoft_limits = true\n",
      "soft_limits");

  // continuous_wrap and soft_limits contradict each other.
  ExpectRejectedNaming(remote_prefix +
                           "position_frame = \"absolute\"\n"
                           "soft_limits = true\ncontinuous_wrap = true\n",
                       {"soft_limits", "continuous_wrap", "arm"});

  // Inverted, equal, and non-finite soft limit bounds are refused for both
  // runtime (validate_hardware = true) and build-time (validate_hardware =
  // false) parsing, naming the limit key and motor.
  for (const auto& [limits_toml, expected_key] : {
           std::pair{"reverse_limit_rot = 2.0\nforward_limit_rot = 1.0\n",
                     "reverse_limit_rot"},
           std::pair{"reverse_limit_rot = 1.0\nforward_limit_rot = 1.0\n",
                     "reverse_limit_rot"},
           std::pair{"reverse_limit_rot = nan\nforward_limit_rot = 1.0\n",
                     "reverse_limit_rot"},
           std::pair{"reverse_limit_rot = -1.0\nforward_limit_rot = inf\n",
                     "forward_limit_rot"},
           std::pair{"reverse_limit_rot = -inf\nforward_limit_rot = 1.0\n",
                     "reverse_limit_rot"},
       }) {
    SCOPED_TRACE(limits_toml);
    const std::string full = std::string(kMotor) + remote_prefix +
                             "position_frame = \"absolute\"\n"
                             "soft_limits = true\n" +
                             limits_toml;
    for (const bool validate_hw : {true, false}) {
      ExpectInvalidNaming(
          [&] {
            static_cast<void>(
                ParseRobotConfigTable(toml::parse(full), validate_hw));
          },
          {expected_key, "arm"});
    }
  }

  // Non-CANcoder feedback_sensor is rejected even when validate_hardware =
  // false.
  for (const std::string_view bad_sensor : {
           "[subsystems.test.sensors.imu]\ntype = \"Pigeon2\"\ncan_id = 2\n"
           "[subsystems.test.motors.arm]\ncan_id = 3\n"
           "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"imu\"\n",
           "[subsystems.test.motors.arm]\ncan_id = 3\n"
           "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"m1\"\n",
       }) {
    SCOPED_TRACE(bad_sensor);
    ExpectInvalidNaming(
        [&] {
          static_cast<void>(ParseRobotConfigTable(
              toml::parse(std::string(kMotor) + std::string(bad_sensor)),
              /*validate_hardware=*/false));
        },
        {"feedback_sensor", "arm"});
  }

  // Valid absolute RemoteCANcoder motor with ordered soft limits parses.
  const auto valid = Parse(remote_prefix +
                           "position_frame = \"absolute\"\n"
                           "soft_limits = true\n"
                           "reverse_limit_rot = -0.25\n"
                           "forward_limit_rot = 0.25\n");
  const auto arm =
      std::find_if(valid.hardware.motors.begin(), valid.hardware.motors.end(),
                   [](const auto& motor) { return motor.name == "arm"; });
  ASSERT_NE(arm, valid.hardware.motors.end());
  EXPECT_TRUE(arm->soft_limits);
  EXPECT_DOUBLE_EQ(arm->reverse_limit_rot, -0.25);
  EXPECT_DOUBLE_EQ(arm->forward_limit_rot, 0.25);
}

}  // namespace
}  // namespace talos::config
