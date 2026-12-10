#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "config_parser.h"
#include "talOS/hardware/config_wire.h"

namespace talos::config {
namespace {

// One valid motor, so a fixture only spells out what it is testing.
constexpr std::string_view kMotor = R"(
[subsystems.test.motors.m1]
can_id = 1
)";

RobotConfig Parse(std::string_view body) {
  return ParseRobotConfigString(std::string(kMotor) + std::string(body));
}

void ExpectRejected(std::string_view body) {
  EXPECT_THROW(Parse(body), std::invalid_argument) << body;
}

void ExpectRejectedNaming(std::string_view body, std::string_view key) {
  try {
    static_cast<void>(Parse(body));
    ADD_FAILURE() << "accepted:\n" << body;
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string{error.what()}.find(key), std::string::npos)
        << error.what();
  }
}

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
  try {
    Parse(std::string(kFollower) + "foc = true\n");
    ADD_FAILURE() << "loaded a follower with foc";
  } catch (const std::invalid_argument& e) {
    // The key, the follower and its master, whatever the wording.
    const std::string what = e.what();
    for (const auto* name : {"foc", "m2", "m1"})
      EXPECT_NE(what.find(name), std::string::npos) << name << ": " << what;
  }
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
  const auto expect_refused =
      [](std::string_view body,
         std::initializer_list<std::string_view> motors) {
        try {
          Parse(body);
          ADD_FAILURE() << "loaded " << body;
        } catch (const std::invalid_argument& e) {
          const std::string what = e.what();
          EXPECT_NE(what.find("max_torque_current_a"), std::string::npos)
              << what;
          for (const auto motor : motors)
            EXPECT_NE(what.find(motor), std::string::npos)
                << motor << ": " << what;
        }
      };
  for (const auto* value : {"-1.0", "nan", "inf", "-inf"}) {
    expect_refused(
        std::string("foc = true\nmax_torque_current_a = ") + value + "\n",
        {"m1"});
  }
  expect_refused(
      "foc = true\nstator_limit_a = 30.0\nmax_torque_current_a = 30.5\n",
      {"m1"});
  expect_refused("max_torque_current_a = 5.0\n", {"m1"});
  expect_refused(
      "foc = true\n[subsystems.test.motors.m2]\ncan_id = 2\n"
      "follow = \"m1\"\nmax_torque_current_a = 5.0\n",
      {"m2", "m1"});
  expect_refused(
      "foc = true\nmax_torque_current_a = 5.0\n"
      "[subsystems.test.motors.m2]\ncan_id = 2\nfollow = \"m1\"\n",
      {"'m1'", "'m2'"});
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
  ExpectRejected("[subsystems.test.motors.m2]\nbus = \"rio\"\n");  // no can_id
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
    const std::string config =
        std::string("[subsystems.test.motors.m2]\ncan_id = 2\n") + body;
    try {
      static_cast<void>(Parse(config));
      ADD_FAILURE() << "accepted:\n" << config;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("m2"), std::string::npos) << what;
      EXPECT_NE(what.find(named), std::string::npos) << what;
    }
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

// One key of a minimal valid config at its last accepted value, and just
// past it. `config` holds '@' where the value goes; a refusal names each of
// `named`. A row with no `accepted` value checks the refusal only.
struct Bound {
  std::string rule;
  std::string config;
  std::string accepted;
  std::string refused;
  std::vector<std::string> named;
};

void ExpectBound(const Bound& row) {
  SCOPED_TRACE("row " + row.rule);
  const auto with = [&](std::string_view value) {
    std::string text = row.config;
    text.replace(text.find('@'), 1, value);
    return text;
  };
  if (!row.accepted.empty()) {
    EXPECT_NO_THROW(ParseRobotConfigString(with(row.accepted)))
        << with(row.accepted);
  }
  try {
    static_cast<void>(ParseRobotConfigString(with(row.refused)));
    ADD_FAILURE() << "accepted:\n" << with(row.refused);
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    for (const auto& named : row.named) {
      EXPECT_NE(what.find(named), std::string::npos) << named << ": " << what;
    }
  }
}

// TOML spellings of the doubles next to a bound: the smallest normal
// doubles, since a subnormal's parse is the host C++ library's (libc++'s
// stream refuses one, libstdc++'s accepts it) and config load promises
// nothing of it.
constexpr std::string_view kSmallestPositive = "2.2250738585072014e-308";
constexpr std::string_view kSmallestNegative = "-2.2250738585072014e-308";
constexpr std::string_view kLift =
    "[subsystems.test.motors.lift]\ncan_id = 1\n";

// A row for one key of motor `lift`, set after `base`.
Bound MotorBound(std::string rule, std::string_view key,
                 std::string_view accepted, std::string_view refused,
                 std::string_view base = "") {
  return {std::move(rule),
          std::string{kLift} + std::string{base} + std::string{key} + " = @\n",
          std::string{accepted},
          std::string{refused},
          {"lift", std::string{key}}};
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
// signal update), each device kind's cap (docs/DATA_FLOW.md), an offset_rot
// in [-0.5, 0.5) and a quadrature encoder's counts_per_rev above 0 (a count
// is divided by it).
// REQ-CONTRACT-17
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
  // cap. `documented` is the cap docs/DATA_FLOW.md states (its size tags
  // are held to the constants by tools/data_flow_sizes.cc).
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

// The gateway refuses a configuration whose motor limits pass its ceilings
// (hardware::CheckCeilings), and then nothing configures and the robot never
// drives. Config load refuses the same limits, naming the motor, the key,
// the value and the ceiling, and what it accepts at a ceiling the gateway
// accepts too.
// REQ-CONTRACT-17
TEST(ConfigTest, MotorLimitsAboveTheGatewayCeilingsAreRefusedAtLoad) {
  const struct {
    std::string_view key;
    std::string_view at_ceiling;
    std::string_view past_ceiling;
    std::string_view ceiling;
  } kCeilings[] = {
      {"supply_limit_a", "80", "80.00000000000001", "80"},
      {"stator_limit_a", "160", "160.00000000000003", "160"},
      {"stator_limit_a", "160", "180", "160"},
      {"max_velocity_rps", "130", "130.00000000000003", "130"},
  };
  for (const auto& row : kCeilings) {
    const auto config = [&](std::string_view value) {
      return std::string{kLift} + std::string{row.key} + " = " +
             std::string{value} + "\n";
    };
    SCOPED_TRACE(config(row.past_ceiling));
    const auto at = ParseRobotConfigString(config(row.at_ceiling));
    EXPECT_TRUE(hardware::CheckCeilings(at.hardware).ok)
        << hardware::CheckCeilings(at.hardware).reason;
    try {
      const auto past = ParseRobotConfigString(config(row.past_ceiling));
      ADD_FAILURE() << "config load accepted what the gateway refuses: "
                    << hardware::CheckCeilings(past.hardware).reason;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const auto& named :
           {std::string{"lift"},
            std::string{row.key} + " = " + std::string{row.past_ceiling},
            std::string{row.ceiling}}) {
        EXPECT_NE(what.find(named), std::string::npos) << named << ": " << what;
      }
    }
  }
}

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
    try {
      static_cast<void>(owner(25001));
      ADD_FAILURE() << "accepted period_us = 25001 for " << device;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("period_us"), std::string::npos) << what;
      EXPECT_NE(what.find("command_timeout_us"), std::string::npos) << what;
    }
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
    SCOPED_TRACE(bad);
    try {
      Parse(std::string("[robot]\nlocal_address = ") + bad + "\n");
      ADD_FAILURE() << "accepted invalid local_address " << bad;
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string_view{error.what()}.find("local_address"),
                std::string_view::npos)
          << error.what();
    }
  }

  for (const char* bad_cli :
       {"roborio.local", "10.0.0", "256.0.0.1", "::1", "010.56.87.5"}) {
    SCOPED_TRACE(bad_cli);
    try {
      (void)ResolveLocalAddress(configured, bad_cli);
      ADD_FAILURE() << "accepted invalid --local-address " << bad_cli;
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string_view{error.what()}.find("--local-address"),
                std::string_view::npos)
          << error.what();
    }
  }

  RobotConfig invalid_config = omitted;
  invalid_config.local_address = "010.0.0.1";
  try {
    (void)ResolveLocalAddress(invalid_config, "");
    ADD_FAILURE() << "accepted invalid config.local_address";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string_view{error.what()}.find("local_address"),
              std::string_view::npos)
        << error.what();
  }
}

// REQ-CONTRACT-17
// Log retention keys of the wrong type or sign are refused, not defaulted.
TEST(ConfigTest, RejectsInvalidLogRetention) {
  EXPECT_EQ(Parse("[robot]\nlog_keep_sessions = 3\n").log_keep_sessions, 3);
  ExpectRejected("[robot]\nlog_keep_sessions = \"3\"\n");
  ExpectRejected("[robot]\nlog_keep_sessions = 0\n");
  ExpectRejected("[robot]\nlog_max_bytes = 1.5\n");
  ExpectRejected("[robot]\nlog_max_bytes = 0\n");
  ExpectRejected("[robot]\nlog_max_bytes = -1\n");
}

TEST(ConfigTest, RejectsNonBooleanTargetCoverage) {
  ExpectRejected("[robot]\nrequire_target_coverage = 1\n");
  ExpectRejected("[robot]\nrequire_target_coverage = \"true\"\n");
}

// REQ-CONTRACT-09: a commissioned robot requires target coverage, so a
// config that commissions it and turns coverage off contradicts itself and
// is refused, naming both keys; either key alone loads.
TEST(ConfigTest, CommissionedRefusesTargetCoverageTurnedOff) {
  try {
    Parse("[robot]\ncommissioned = true\nrequire_target_coverage = false\n");
    ADD_FAILURE() << "loaded a commissioned config without coverage";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("commissioned"), std::string::npos) << what;
    EXPECT_NE(what.find("require_target_coverage"), std::string::npos) << what;
  }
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

TEST(ConfigTest, RejectsBadTargetPolicies) {
  for (const char* body : {
           "[robot.targets]\nteleoperated = [\"teleop\"]\n",  // unknown mode
           "[robot.targets]\nteleop = \"teleop\"\n",          // not an array
           "[robot.targets]\nteleop = [1]\n",                 // not a name
           "[robot.targets]\nteleop = [\"Teleop\"]\n",        // not a segment
           "[robot.targets]\nteleop = [\"tgt\"]\n",           // abbreviation
           "[robot.targets]\nteleop = [\"a\", \"a\"]\n",      // twice
           "[robot]\ntargets = 3\n",
           "[subsystems.test.targets]\nauto = [\"auto\"]\n",
           "[subsystems.test]\ntargets = [\"teleop\"]\n",
       }) {
    EXPECT_THROW(
        ParseRobotConfigString(std::string(body) + std::string(kMotor)),
        std::invalid_argument)
        << body;
  }
}

class ManifestTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::path(::testing::TempDir()) /
           ::testing::UnitTest::GetInstance()->current_test_info()->name();
    std::filesystem::create_directories(dir_ / "subsystems");
  }
  void Write(const std::string& rel, std::string_view content) {
    std::ofstream(dir_ / rel) << content;
  }
  std::string Robot() const { return (dir_ / "robot.toml").string(); }

  std::filesystem::path dir_;
};

TEST_F(ManifestTest, RejectsUnknownDeviceKeysInDefaults) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"test\"\npath = \"subsystems/test.toml\"\n");
  Write("subsystems/test.toml",
        "[subsystem]\nname = \"test\"\ndefaults = \"defaults.toml\"\n"
        "[sensors.encoder]\ncan_id = 2\n");
  Write("subsystems/defaults.toml", "[sensors.encoder]\noffest_rot = 0.25\n");
  EXPECT_THROW(ParseRobotConfig(Robot()), std::invalid_argument);
}

// tools/check_commissioning.py finds robot configs by the `.toml` suffix, so
// a robot config, include, subsystem or defaults file of another name would
// load with nothing judging a commit that commissions it. Each is refused
// naming the file; the same layout with `.toml` names loads.
// REQ-DEV-33
TEST_F(ManifestTest, RefusesAConfigFileWhoseNameDoesNotEndInToml) {
  const auto layout = [this](std::string_view ext) {
    const std::string e(ext);
    Write("robot" + e, "include = \"base" + e +
                           "\"\n[[subsystems]]\nname = \"arm\"\n"
                           "path = \"subsystems/arm" +
                           e + "\"\n");
    Write("base" + e, "[robot]\ncommissioned = false\n");
    Write("subsystems/arm" + e, "[subsystem]\nname = \"arm\"\ndefaults = \"d" +
                                    e + "\"\n[motors.m]\ncan_id = 1\n");
    Write("subsystems/d" + e, "[motors.m]\ninverted = false\n");
    return (dir_ / ("robot" + e)).string();
  };
  ParseRobotConfig(layout(".toml"));
  const auto expect_refused = [](const std::string& config,
                                 const std::string& file) {
    try {
      ParseRobotConfig(config);
      ADD_FAILURE() << file << " was read";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(file), std::string::npos) << what;
      EXPECT_NE(what.find(".toml"), std::string::npos) << what;
    }
  };
  for (const std::string ext : {".conf", ".toml.in", ".TOML", ""}) {
    SCOPED_TRACE(ext);
    expect_refused(layout(ext), "robot" + ext);
  }
  // Each file a .toml robot config points at, in turn.
  const std::string robot = layout(".toml");
  Write("robot.toml",
        "include = \"base.inc\"\n[[subsystems]]\nname = \"arm\"\n"
        "path = \"subsystems/arm.toml\"\n");
  Write("base.inc", "[robot]\ncommissioned = false\n");
  expect_refused(robot, "base.inc");
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.conf\"\n");
  Write("subsystems/arm.conf", "[subsystem]\nname = \"arm\"\n");
  expect_refused(robot, "subsystems/arm.conf");
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n"
        "defaults = \"subsystems/d.txt\"\n");
  Write("subsystems/d.txt", "[motors.m]\ninverted = false\n");
  expect_refused(robot, "subsystems/d.txt");
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"d.txt\"\n"
        "[motors.m]\ncan_id = 1\n");
  expect_refused(robot, "subsystems/d.txt");
}

// `[target]` for `[targets]` would otherwise parse as a node parameter and
// leave the subsystem on the default target policy.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesASingularSectionNamingTheKeyAndFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  const auto expect_refused = [this](const std::string& file) {
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "a [target] section in " << file << " was accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(file), std::string::npos) << what;
      EXPECT_NE(what.find("'target'"), std::string::npos) << what;
    }
  };
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[target]\nteleop = [\"align\"]\n");
  expect_refused("subsystems/arm.toml");
  // In a defaults file, the error names the defaults file, not the
  // subsystem file the key would have been merged into.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml", "[target]\nteleop = [\"align\"]\n");
  expect_refused("subsystems/base.toml");
  // The single-file form is refused too.
  EXPECT_THROW(ParseRobotConfigString("[subsystems.arm.target]\nteleop = "
                                      "[\"align\"]\n" +
                                      std::string(kMotor)),
               std::invalid_argument);
}

// [simulation] is the robot config's: in a subsystem's table it would be a
// node parameter that no simulator reads (the MuJoCo gateway then says the
// config sets no robot model). Refused naming the file (or table) that sets
// it and saying where it belongs, in a subsystem file, its [subsystem]
// header, its defaults file and the single-file form; the robot config's own
// [simulation] still loads.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesSimulationInASubsystemNamingTheFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  const auto expect_refused = [this](const std::string& file) {
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "a [simulation] section in " << file << " was accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(file), std::string::npos) << what;
      EXPECT_NE(what.find("[simulation]"), std::string::npos) << what;
      EXPECT_NE(what.find("robot config"), std::string::npos) << what;
    }
  };
  constexpr std::string_view kPose = "x_m = 1.0\ny_m = 2.0\nyaw_rad = 0.0\n";
  for (const std::string& section :
       {std::string("[simulation]\nwheel_radius_m = 0.05\n"),
        std::string("[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"),
        "[simulation.start_pose]\n" + std::string(kPose)}) {
    Write("subsystems/arm.toml", "[subsystem]\nname = \"arm\"\n" + section);
    expect_refused("subsystems/arm.toml");
  }
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n"
        "[subsystem.simulation]\nwheel_radius_m = 0.05\n");
  expect_refused("subsystems/arm.toml");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml",
        "[simulation.start_pose]\n" + std::string(kPose));
  expect_refused("subsystems/base.toml");
  try {
    ParseRobotConfigString("[subsystems.arm.simulation.start_pose]\n" +
                           std::string(kPose) + std::string(kMotor));
    ADD_FAILURE() << "a [simulation] section in [subsystems.arm] was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("[subsystems.arm]"), std::string::npos) << what;
    EXPECT_NE(what.find("robot config"), std::string::npos) << what;
  }
  // The robot config's own [simulation] loads, in either layout.
  Write("subsystems/arm.toml", "[subsystem]\nname = \"arm\"\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n"
        "[simulation.start_pose]\n" +
            std::string(kPose));
  EXPECT_DOUBLE_EQ(ParseRobotConfig(Robot()).simulation.start_pose->x_m, 1.0);
  EXPECT_NO_THROW(ParseRobotConfigString(
      "[simulation.start_pose]\n" + std::string(kPose) + std::string(kMotor)));
}

// A `remap` that is not a table would remap nothing, silently: the node
// reads its entries only from a table. Refused naming the key and the file
// (or table) that sets it, in a subsystem file, its [subsystem] header, its
// defaults file and the single-file form.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesARemapThatIsNotATableNamingTheKeyAndFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  const auto expect_refused = [this](const std::string& file) {
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "a remap array in " << file << " was accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(file), std::string::npos) << what;
      EXPECT_NE(what.find("'remap'"), std::string::npos) << what;
    }
  };
  Write("subsystems/arm.toml",
        "remap = [\"state\", \"/arm/state\"]\n"
        "[subsystem]\nname = \"arm\"\n");
  expect_refused("subsystems/arm.toml");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\nremap = \"/arm/state\"\n");
  expect_refused("subsystems/arm.toml");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml", "remap = []\n");
  expect_refused("subsystems/base.toml");
  try {
    ParseRobotConfigString("[subsystems.arm]\nremap = [\"state\"]\n" +
                           std::string(kMotor));
    ADD_FAILURE() << "a remap array in [subsystems.arm] was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("[subsystems.arm]"), std::string::npos) << what;
    EXPECT_NE(what.find("'remap'"), std::string::npos) << what;
  }
  // A table is accepted.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[remap]\nstate = \"/arm/state\"\n");
  EXPECT_NO_THROW(ParseRobotConfig(Robot()));
}

// A [trajectories] entry a node could not open on the robot fails config load
// instead, naming the file that sets it and the key (REQ-CONTRACT-10).
// REQ-CONTRACT-31
TEST_F(ManifestTest, RefusesABadTrajectoryEntryNamingTheFileAndKey) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  const std::string missing =
      (dir_ / "trajectories" / "two_piece.traj").lexically_normal().string();
  struct Case {
    const char* name;
    const char* section;
    std::vector<std::string> named;  // what the error must contain
    bool top_level = false;  // a bare key, so written before [subsystem]
  };
  const Case cases[] = {
      {"missing file",
       "[trajectories]\ntwo_piece = \"../trajectories/"
       "two_piece.traj\"\n",
       {"trajectories.two_piece", missing}},
      {"not a string",
       "[trajectories]\ntwo_piece = 3\n",
       {"trajectories.two_piece"}},
      {"empty path",
       "[trajectories]\ntwo_piece = \"\"\n",
       {"trajectories.two_piece"}},
      {"not a segment name",
       "[trajectories]\nTwoPiece = \"a.traj\"\n",
       {"trajectories.TwoPiece"}},
      {"not a table",
       "trajectories = \"a.traj\"\n",
       {"'trajectories'"},
       /*top_level=*/true},
      {"singular section",
       "[trajectory]\ntwo_piece = \"a.traj\"\n",
       {"'trajectory'"}},
      // Merged into the subsystem's table and then replaced by a top-level
      // [trajectories], it would be resolved and bundled but never read.
      {"under the header",
       "[subsystem.trajectories]\ntwo_piece = \"a.traj\"\n",
       {"[subsystem.trajectories]"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    const std::string header = "[subsystem]\nname = \"auto\"\n";
    Write("subsystems/auto.toml",
          c.top_level ? c.section + header : header + c.section);
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("subsystems/auto.toml"), std::string::npos) << what;
      for (const auto& part : c.named) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }
}

// Paths resolve against the subsystem file, not robot.toml, so the node opens
// the same file the manifest lists; an undeclared name throws naming it
// (REQ-CONTRACT-19).
// REQ-CONTRACT-31
TEST_F(ManifestTest, TrajectoryPathResolvesAgainstTheSubsystemFile) {
  std::filesystem::create_directories(dir_ / "trajectories");
  Write("trajectories/two_piece.traj", "{}\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n"
        "[trajectories]\ntwo_piece = \"../trajectories/two_piece.traj\"\n"
        "[motors.m]\ncan_id = 1\n");
  const auto cfg = ParseRobotConfig(Robot());
  const auto path = cfg.TrajectoryPath("auto", "two_piece");
  EXPECT_TRUE(path.is_absolute()) << path;
  EXPECT_TRUE(
      std::filesystem::equivalent(path, dir_ / "trajectories/two_piece.traj"))
      << path;
  for (const auto& [subsystem, name] :
       {std::pair{"auto", "three_piece"}, std::pair{"other", "two_piece"}}) {
    try {
      cfg.TrajectoryPath(subsystem, name);
      ADD_FAILURE() << subsystem << " " << name << " was found";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(std::string("trajectories.") + name),
                std::string::npos)
          << what;
      EXPECT_NE(what.find(subsystem), std::string::npos) << what;
    }
  }
}

// The bridge and the telemetry node open the dashboard layout at the path
// config load resolved: against the file that set the key, the including
// file's setting winning, and a missing file is refused naming that file and
// the key. (Shared cases accept_studio_dashboard and
// reject_studio_dashboard_missing_file prove it is a listed dependency.)
// REQ-OPS-39
TEST_F(ManifestTest, StudioDashboardResolvesAgainstTheFileThatSetsIt) {
  std::filesystem::create_directories(dir_ / "base" / "layouts");
  Write("base/layouts/dashboard.toml", "");
  Write("subsystems/test.toml",
        "[subsystem]\nname = \"test\"\n[motors.m]\ncan_id = 1\n");
  Write(
      "base/robot.toml",
      "[studio]\ndashboard = \"layouts/dashboard.toml\"\n"
      "[[subsystems]]\nname = \"test\"\npath = \"../subsystems/test.toml\"\n");
  Write("robot.toml", "include = \"base/robot.toml\"\n");
  EXPECT_TRUE(
      std::filesystem::equivalent(ParseRobotConfig(Robot()).studio.dashboard,
                                  dir_ / "base/layouts/dashboard.toml"));

  Write("drive.toml", "");
  Write("robot.toml",
        "include = \"base/robot.toml\"\n[studio]\ndashboard = "
        "\"drive.toml\"\n");
  EXPECT_TRUE(std::filesystem::equivalent(
      ParseRobotConfig(Robot()).studio.dashboard, dir_ / "drive.toml"));

  Write("robot.toml",
        "include = \"base/robot.toml\"\n[studio]\ndashboard = "
        "\"missing.toml\"\n");
  try {
    ParseRobotConfig(Robot());
    ADD_FAILURE() << "a missing dashboard layout was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find(Robot()), std::string::npos) << what;
    EXPECT_NE(what.find("[studio] dashboard"), std::string::npos) << what;
  }
}

// The TalonFX applies soft limits in its own position frame, which a reset
// restarts unless it is a remote CANcoder's absolute frame.
// REQ-SAFE-26
TEST_F(ManifestTest, RefusesSoftLimitsOutsideAnAbsolutePositionFrame) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "soft_limits = true\n");
  try {
    ParseRobotConfig(Robot());
    ADD_FAILURE() << "soft limits on a rezero-frame motor were accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("soft_limits"), std::string::npos) << what;
    EXPECT_NE(what.find("winch"), std::string::npos) << what;
    EXPECT_NE(what.find("position_frame = \"absolute\""), std::string::npos)
        << what;
  }
  ExpectRejectedNaming("soft_limits = true\n", "soft_limits");
  const auto absolute = Parse(R"(
[subsystems.test.sensors.encoder]
can_id = 2
[subsystems.test.motors.arm]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "encoder"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.5
forward_limit_rot = 0.25
)");
  const auto arm = std::find_if(
      absolute.hardware.motors.begin(), absolute.hardware.motors.end(),
      [](const auto& motor) { return motor.name == "arm"; });
  ASSERT_NE(arm, absolute.hardware.motors.end());
  EXPECT_TRUE(arm->soft_limits);
}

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
    const std::string body = config(ratio, reverse, forward);
    SCOPED_TRACE(body);
    try {
      static_cast<void>(Parse(body));
      ADD_FAILURE() << "absolute-frame soft limits outside the window were "
                       "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("winch"), std::string::npos) << what;
      EXPECT_NE(what.find(key), std::string::npos) << what;
      EXPECT_NE(what.find("sensor_to_mechanism_ratio"), std::string::npos)
          << what;
    }
  }
}

// The physics simulator models each motor's windings by its type, so a bench
// Kraken X44 must not stall at a Kraken X60's current. An absent key is a
// Kraken X60; any other value is refused naming the key, the motor and its
// file.
TEST_F(ManifestTest, MotorTypeSetsThePhysicsModelAndRefusesUnknownTypes) {
  using hardware::MotorType;
  EXPECT_EQ(Parse("").hardware.motors.at(0).motor_type.value,
            MotorType::kKrakenX60);
  for (const auto& [value, type] :
       {std::pair{"kraken_x60", MotorType::kKrakenX60},
        std::pair{"kraken_x44", MotorType::kKrakenX44},
        std::pair{"falcon_500", MotorType::kFalcon500}}) {
    SCOPED_TRACE(value);
    EXPECT_EQ(Parse(std::string{"motor_type = \""} + value + "\"\n")
                  .hardware.motors.at(0)
                  .motor_type.value,
              type);
  }
  ExpectRejected("motor_type = 60\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "motor_type = \"KrakenX44\"\n");
  try {
    ParseRobotConfig(Robot());
    ADD_FAILURE() << "an unknown motor_type was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    for (const char* part : {"motor_type", "winch", "subsystems/lift.toml"}) {
      EXPECT_NE(what.find(part), std::string::npos) << what;
    }
  }
}

TEST_F(ManifestTest, UnknownMotorKeyReportsSubsystemFilePath) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "unknown_key = 1\n");
  try {
    ParseRobotConfig(Robot());
    ADD_FAILURE() << "an unknown motor key was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    for (const char* part : {"unknown_key", "winch", "subsystems/lift.toml"}) {
      EXPECT_NE(what.find(part), std::string::npos) << what;
    }
  }
}

// A simulated home switch is bound in configuration, but only sim_gateway
// --physics reads it: the RoboRIO's config, and so its ConfigurationId, is
// the same with and without it, and a key that could not bind is refused
// naming the key and the input.
// REQ-DEV-10
TEST(ConfigTest, SimHomeSwitchKeysStayOffTheWireAndRefuseWhatCannotBind) {
  const std::string input = "[subsystems.test.digital_inputs.home]\ndio = 3\n";
  const auto plain = Parse(input);
  const auto with = Parse(input +
                          "sim_motor = \"m1\"\nsim_closed_at_rot = -0.1\n"
                          "sim_closed_above = true\nsim_closed_reads = true\n");
  const auto& sim = with.hardware.digital_inputs.at(0).sim_home_switch;
  EXPECT_EQ(sim.motor, "m1");
  EXPECT_EQ(sim.closed_at_rot, -0.1);
  EXPECT_TRUE(sim.closed_above);
  EXPECT_TRUE(sim.closed_reads);
  EXPECT_TRUE(
      plain.hardware.digital_inputs.at(0).sim_home_switch.motor.empty());
  EXPECT_EQ(hardware::ConfigurationId(with.hardware),
            hardware::ConfigurationId(plain.hardware));

  const auto expect_refused = [&](const std::string& body,
                                  std::initializer_list<const char*> parts) {
    SCOPED_TRACE(body);
    try {
      Parse(input + body);
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  };
  for (const char* key : {"sim_closed_at_rot", "sim_closed_above"}) {
    const std::string value =
        std::string_view{key} == "sim_closed_at_rot" ? "0.0" : "true";
    expect_refused(std::string{key} + " = " + value + "\n",
                   {key, "home", "sim_motor"});
  }
  expect_refused("sim_motor = \"m1\"\n", {"sim_closed_at_rot", "home"});
  for (const char* value : {"nan", "inf"}) {
    expect_refused(
        std::string{"sim_motor = \"m1\"\nsim_closed_at_rot = "} + value + "\n",
        {"sim_closed_at_rot", "home", "finite"});
  }
  // A motor of another subsystem, and a device that is no motor.
  expect_refused(
      "sim_motor = \"m2\"\nsim_closed_at_rot = 0.0\n"
      "[subsystems.other.motors.m2]\ncan_id = 2\n",
      {"sim_motor", "m2", "home"});
  expect_refused("sim_motor = \"home\"\nsim_closed_at_rot = 0.0\n",
                 {"sim_motor", "'home'"});
}

// A digital input bound to a MuJoCo model sensor: only the MuJoCo gateway
// reads it, so the config the RoboRIO receives is the same bytes with and
// without it, and a binding that could not mean one thing is refused naming
// the key and the input.
// REQ-DEV-37
TEST(ConfigTest, SimSensorStaysOffTheWireAndExcludesSimMotor) {
  const std::string input = "[subsystems.test.digital_inputs.home]\ndio = 3\n";
  const auto plain = Parse(input);
  const auto with =
      Parse(input + "sim_sensor = \"beam\"\nsim_closed_reads = true\n");
  const auto& sim = with.hardware.digital_inputs.at(0).sim_sensor;
  EXPECT_EQ(sim.sensor, "beam");
  EXPECT_TRUE(sim.closed_reads);
  EXPECT_TRUE(with.hardware.digital_inputs.at(0).sim_home_switch.motor.empty());
  EXPECT_EQ(hardware::SerializeConfig(with.hardware),
            hardware::SerializeConfig(plain.hardware));
  EXPECT_EQ(hardware::ConfigurationId(with.hardware),
            hardware::ConfigurationId(plain.hardware));

  struct Case {
    const char* body;
    std::vector<const char*> parts;
  };
  const std::vector<Case> cases = {
      {"sim_sensor = \"\"\n", {"sim_sensor", "home"}},
      {"sim_sensor = 1\n", {"sim_sensor", "home"}},
      {"sim_sensor = \"beam\"\nsim_motor = \"m1\"\nsim_closed_at_rot = 0.0\n",
       {"sim_sensor", "sim_motor", "home"}},
      {"sim_sensor = \"beam\"\nsim_closed_at_rot = 0.0\n",
       {"sim_closed_at_rot", "sim_motor", "home"}},
      {"sim_sensor = \"beam\"\nsim_closed_above = true\n",
       {"sim_closed_above", "sim_motor", "home"}},
      {"sim_closed_reads = true\n",
       {"sim_closed_reads", "sim_motor", "sim_sensor", "home"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.body);
    try {
      Parse(input + c.body);
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : c.parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }
}

// [simulation.mujoco] parses to resolved paths, against the include that sets
// the model, with robot.toml's field and seed (0, a valid seed) over the
// include's. (Which files the build lists is the shared cases' `files`,
// SharedResolutionCases.)
// REQ-DEV-37, REQ-DEV-40
TEST(ConfigTest, SimulationMujocoResolvesPathsAgainstTheFileThatSetsThem) {
  const std::string root =
      "talOS/configuration/testdata/accept_simulation_mujoco";
  const auto config = ParseRobotConfig(root + "/robot.toml");
  ASSERT_TRUE(config.simulation.mujoco.has_value());
  EXPECT_EQ(*config.simulation.mujoco,
            (SimulationMujocoConfig{
                .robot_model = root + "/base/mujoco/robot.xml",
                .robot_model_files = {root + "/base/mujoco/meshes/a.stl",
                                      root + "/base/mujoco/meshes/b.stl"},
                .field_model = root + "/field/arena.xml",
                .field_model_files = {root + "/field/asset.stl"},
                .seed = 0}));
  const auto& input = config.hardware.digital_inputs.at(0);
  EXPECT_EQ(input.sim_sensor.sensor, "intake_beam");
  EXPECT_TRUE(input.sim_sensor.closed_reads);

  // Child field_model = "" clears base's field_model and field_model_files.
  const std::string override_root =
      "talOS/configuration/testdata/accept_simulation_mujoco_override";
  const auto overridden = ParseRobotConfig(override_root + "/robot.toml");
  ASSERT_TRUE(overridden.simulation.mujoco.has_value());
  EXPECT_EQ(*overridden.simulation.mujoco,
            (SimulationMujocoConfig{
                .robot_model = override_root + "/mujoco/robot.xml",
                .field_model = "",
                .field_model_files = {}}));
}

// [simulation.mujoco] seed, the draws of a field's game rules: 1 when no file
// sets it, and the whole range of a TOML integer that is not negative.
// REQ-DEV-40
TEST_F(ManifestTest, SimulationMujocoSeedDefaultsToOneAndTakesTheFullRange) {
  Write("robot.xml", "<mujoco/>\n");
  const struct {
    const char* seed_line;
    std::uint64_t seed;
  } cases[] = {
      {"", 1},
      {"seed = 9223372036854775807\n", 9223372036854775807u},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.seed_line);
    Write("robot.toml", "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
                            std::string(c.seed_line) + std::string(kMotor));
    const auto config = ParseRobotConfig(Robot());
    ASSERT_TRUE(config.simulation.mujoco.has_value());
    EXPECT_EQ(config.simulation.mujoco->seed, c.seed);
  }
}

// [simulation.mujoco] sleeping: on by default when no file sets it, off when
// a file sets sleeping = false, and an include's value is kept unless
// robot.toml sets its own.
// REQ-DEV-37
TEST_F(ManifestTest, SimulationMujocoSleepingIsOnUnlessAFileSetsIt) {
  Write("robot.xml", "<mujoco/>\n");
  const struct {
    const char* robot_line;  // robot.toml's, after robot_model
    const char* base;        // base.toml, included when set
    bool sleeping;
  } cases[] = {
      {"", nullptr, true},
      {"sleeping = true\n", nullptr, true},
      {"sleeping = false\n", nullptr, false},
      {"", "[simulation.mujoco]\nsleeping = false\n", false},
      {"sleeping = true\n", "[simulation.mujoco]\nsleeping = false\n", true},
      {"sleeping = false\n", "[simulation.mujoco]\nsleeping = true\n", false},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(std::string(c.robot_line) + (c.base ? c.base : ""));
    if (c.base != nullptr) Write("base.toml", c.base);
    Write("robot.toml",
          std::string(c.base != nullptr ? "include = \"base.toml\"\n" : "") +
              "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
              c.robot_line + std::string(kMotor));
    const auto config = ParseRobotConfig(Robot());
    ASSERT_TRUE(config.simulation.mujoco.has_value());
    EXPECT_EQ(config.simulation.mujoco->sleeping, c.sleeping);
  }
}

// Each refusal of [simulation.mujoco] names the key and the file that set it
// (an include's own name when the include set it).
// REQ-DEV-37, REQ-DEV-40
TEST_F(ManifestTest, SimulationMujocoRefusalsNameTheKeyAndFile) {
  Write("robot.xml", "<mujoco/>\n");
  Write("field.xml", "<mujoco/>\n");
  struct Case {
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::vector<const char*> parts;
  };
  const std::vector<Case> cases = {
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nmodel = 1\n",
       nullptr,
       {"'model'", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field = \"arena\"\n",
       nullptr,
       {"'field'", "robot.toml"}},
      {"[simulation.mujoco]\nfield_model = \"field.xml\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = 1\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = \"robot.xml\"\n",
       nullptr,
       {"robot_model_files", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = [\"robot.xml\", 2]\n",
       nullptr,
       {"robot_model_files[1]", "robot.toml"}},
      // An absolute path to a file that exists.
      {"[simulation.mujoco]\nrobot_model = \"" +
           (dir_ / "robot.xml").generic_string() + "\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"absent.xml\"\n",
       nullptr,
       {"robot_model", "absent.xml", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = [\"robot.xml\", \"absent.stl\"]\n",
       nullptr,
       {"robot_model_files[1]", "absent.stl", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nfield_model = 3\n",
       nullptr,
       {"field_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"" +
           (dir_ / "field.xml").generic_string() + "\"\n",
       nullptr,
       {"field_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"absent_field.xml\"\n",
       nullptr,
       {"field_model", "absent_field.xml", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field.xml\"\nfield_model_files = \"field.xml\"\n",
       nullptr,
       {"field_model_files", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field.xml\"\n"
       "field_model_files = [\"field.xml\", 2]\n",
       nullptr,
       {"field_model_files[1]", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field.xml\"\n"
       "field_model_files = [\"field.xml\", \"absent_field.stl\"]\n",
       nullptr,
       {"field_model_files[1]", "absent_field.stl", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"\"\nfield_model_files = [\"field.xml\"]\n",
       nullptr,
       {"field_model_files", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nseed = -1\n",
       nullptr,
       {"seed", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nseed = 1.0\n",
       nullptr,
       {"seed", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nseed = \"1\"\n",
       nullptr,
       {"seed", "robot.toml"}},
      // Past a TOML integer: the TOML parser refuses it, naming the file.
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "seed = 9223372036854775808\n",
       nullptr,
       {"robot.toml"}},
      // An include's negative seed names the include.
      {"include = \"base.toml\"\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\nseed = -1\n",
       {"seed", "base.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\nsleeping = 1\n",
       nullptr,
       {"sleeping", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "sleeping = \"true\"\n",
       nullptr,
       {"sleeping", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\nsleeping = 1\n",
       {"sleeping", "base.toml"}},
      {"[simulation]\nmujoco = 1\n",
       nullptr,
       {"[simulation.mujoco]", "robot.toml"}},
      // robot.toml sets field_model only; the include's model is missing.
      {"include = \"base.toml\"\n[simulation.mujoco]\nfield_model = \"\"\n",
       "[simulation.mujoco]\nrobot_model = \"absent.xml\"\n",
       {"robot_model", "absent.xml", "base.toml"}},
      // The file that sets robot_model sets its files: a list without a
      // model would travel with the include's model.
      {"include = \"base.toml\"\n[simulation.mujoco]\n"
       "robot_model_files = [\"robot.xml\"]\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n",
       {"robot_model_files", "robot.toml"}},
      // Same for field_model_files without a non-empty field_model in the same
      // file.
      {"include = \"base.toml\"\n[simulation.mujoco]\n"
       "field_model_files = [\"field.xml\"]\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field.xml\"\n",
       {"field_model_files", "robot.toml"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.robot);
    Write("robot.toml", c.robot + std::string(kMotor));
    if (c.base != nullptr) Write("base.toml", c.base);
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : c.parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }
}

// [simulation.start_pose]: unset when no file sets it (the gateway then
// starts at SimulationStartPose's 2, 2, 0); a file's whole pose, integers
// read as metres, over its include's; an include's when the file sets none.
// REQ-DEV-37
TEST_F(ManifestTest, SimulationStartPoseParsesTheFileThatSetsIt) {
  EXPECT_EQ(SimulationStartPose{}, (SimulationStartPose{2.0, 2.0, 0.0}));
  struct Case {
    const char* what;
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::optional<SimulationStartPose> pose;
  };
  const std::vector<Case> cases = {
      {"unset", "", nullptr, std::nullopt},
      {"set",
       "[simulation.start_pose]\nx_m = 1.907\ny_m = 5.302\n"
       "yaw_rad = -2.705\n",
       nullptr, SimulationStartPose{1.907, 5.302, -2.705}},
      {"integers", "[simulation.start_pose]\nx_m = 3\ny_m = 4\nyaw_rad = 0\n",
       nullptr, SimulationStartPose{3.0, 4.0, 0.0}},
      {"over the include's",
       "include = \"base.toml\"\n[simulation.start_pose]\nx_m = 1.0\n"
       "y_m = 1.5\nyaw_rad = 0.5\n",
       "[simulation.start_pose]\nx_m = 9.0\ny_m = 9.0\nyaw_rad = 9.0\n",
       SimulationStartPose{1.0, 1.5, 0.5}},
      {"the include's", "include = \"base.toml\"\n",
       "[simulation.start_pose]\nx_m = 9.0\ny_m = 3.0\nyaw_rad = 1.0\n",
       SimulationStartPose{9.0, 3.0, 1.0}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.what);
    Write("robot.toml", c.robot + std::string(kMotor));
    if (c.base != nullptr) Write("base.toml", c.base);
    EXPECT_EQ(ParseRobotConfig(Robot()).simulation.start_pose, c.pose);
  }
}

// Each refusal of [simulation.start_pose] names the key and the file that set
// it (an include's own name when the include set it; "config" for a parsed
// string): not a table, an unknown or missing key, or a value that is not a
// finite number.
// REQ-DEV-37
TEST_F(ManifestTest, SimulationStartPoseRefusalsNameTheKeyAndFile) {
  const std::string pose = "[simulation.start_pose]\n";
  struct Case {
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::vector<const char*> parts;
  };
  const std::vector<Case> cases = {
      {"[simulation]\nstart_pose = [1.0, 2.0, 0.0]\n",
       nullptr,
       {"[simulation.start_pose]", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\nyaw_rad = 0.0\nz_m = 0.0\n",
       nullptr,
       {"'z_m'", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\n", nullptr, {"yaw_rad", "robot.toml"}},
      {pose + "x_m = \"1.0\"\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = true\nyaw_rad = 0.0\n",
       nullptr,
       {"y_m", "robot.toml"}},
      {pose + "x_m = nan\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "finite", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\nyaw_rad = -inf\n",
       nullptr,
       {"yaw_rad", "finite", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[simulation.start_pose]\nx_m = 1.0\ny_m = inf\nyaw_rad = 0.0\n",
       {"y_m", "base.toml"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.robot);
    Write("robot.toml", c.robot + std::string(kMotor));
    if (c.base != nullptr) Write("base.toml", c.base);
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : c.parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }
  // A parsed string names "config".
  try {
    Parse("[simulation.start_pose]\nx_m = 1.0\ny_m = 1.0\n");
    ADD_FAILURE() << "accepted";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(
        std::string_view(error.what()).find("config: [simulation.start_pose]"),
        std::string_view::npos)
        << error.what();
  }
}

// [field]: unset when no file sets it; a file's whole floor, integers read as
// metres, over its include's; an include's when the file sets none; in the
// single-file form too. A start pose on the floor's edges loads.
// REQ-DEV-51
TEST_F(ManifestTest, FieldParsesTheFileThatSetsIt) {
  struct Case {
    const char* what;
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::optional<FieldConfig> field;
  };
  const std::string pose = "[simulation.start_pose]\n";
  const std::vector<Case> cases = {
      {"unset", "", nullptr, std::nullopt},
      {"set", "[field]\nlength_m = 16.5\nwidth_m = 8.25\n", nullptr,
       FieldConfig{16.5, 8.25}},
      {"integers, just above 0", "[field]\nlength_m = 18\nwidth_m = 1e-9\n",
       nullptr, FieldConfig{18.0, 1e-9}},
      {"over the include's",
       "include = \"base.toml\"\n[field]\nlength_m = 10.0\nwidth_m = 5.0\n",
       "[field]\nlength_m = 20.0\nwidth_m = 9.0\n", FieldConfig{10.0, 5.0}},
      {"the include's", "include = \"base.toml\"\n",
       "[field]\nlength_m = 20.0\nwidth_m = 9.0\n", FieldConfig{20.0, 9.0}},
      {"a pose on the far corner",
       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n" + pose +
           "x_m = 10.0\ny_m = 5.0\nyaw_rad = 0.0\n",
       nullptr, FieldConfig{10.0, 5.0}},
      {"a pose on the origin",
       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n" + pose +
           "x_m = 0.0\ny_m = 0.0\nyaw_rad = 0.0\n",
       nullptr, FieldConfig{10.0, 5.0}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.what);
    Write("robot.toml", c.robot + std::string(kMotor));
    if (c.base != nullptr) Write("base.toml", c.base);
    EXPECT_EQ(ParseRobotConfig(Robot()).field, c.field);
  }
  EXPECT_EQ(Parse("[field]\nlength_m = 10.0\nwidth_m = 5.0\n").field,
            (FieldConfig{10.0, 5.0}));
}

// Each refusal of [field] names the key and the file that set it: not a
// table, a missing or unknown key, a value that is not a finite number above
// 0; and a start pose off its floor, naming the pose's file, the key, its
// value and the bound ("config" for a parsed string).
// REQ-DEV-51
TEST_F(ManifestTest, FieldRefusalsNameTheKeyAndFile) {
  const std::string field = "[field]\nlength_m = 10.0\nwidth_m = 5.0\n";
  const std::string pose = "[simulation.start_pose]\n";
  struct Case {
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::vector<const char*> parts;
  };
  const std::vector<Case> cases = {
      {"field = 16.5\n", nullptr, {"[field]", "table", "robot.toml"}},
      {"[field]\nlength_m = 10.0\n", nullptr, {"width_m", "robot.toml"}},
      {"[field]\nwidth_m = 5.0\n", nullptr, {"length_m", "robot.toml"}},
      {field + "height_m = 1.0\n", nullptr, {"'height_m'", "robot.toml"}},
      {"[field]\nlength_m = \"10\"\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "robot.toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = nan\n",
       nullptr,
       {"width_m", "finite", "robot.toml"}},
      {"[field]\nlength_m = inf\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "finite", "robot.toml"}},
      {"[field]\nlength_m = 0.0\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "above 0", "robot.toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = -1\n",
       nullptr,
       {"width_m", "above 0", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[field]\nlength_m = 10.0\nwidth_m = 0\n",
       {"width_m", "base.toml"}},
      // Off the floor, just past either axis's edges.
      {field + pose + "x_m = -0.01\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "-0.01", "[field]", "10", "robot.toml"}},
      {field + pose + "x_m = 10.01\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "10.01", "[field]", "10", "robot.toml"}},
      {field + pose + "x_m = 1.0\ny_m = 5.01\nyaw_rad = 0.0\n",
       nullptr,
       {"y_m", "5.01", "[field]", "5", "robot.toml"}},
      // The include's field and robot.toml's pose: the pose's file.
      {"include = \"base.toml\"\n" + pose + "x_m = 1.0\ny_m = 6.0\n" +
           "yaw_rad = 0.0\n",
       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n",
       {"y_m", "[field]", "robot.toml"}},
      // The include's pose and robot.toml's field: the include.
      {"include = \"base.toml\"\n" + field,
       "[simulation.start_pose]\nx_m = 11.0\ny_m = 1.0\nyaw_rad = 0.0\n",
       {"x_m", "[field]", "base.toml"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.robot);
    Write("robot.toml", c.robot + std::string(kMotor));
    if (c.base != nullptr) Write("base.toml", c.base);
    try {
      ParseRobotConfig(Robot());
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : c.parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }
  // A parsed string names "config", and its pose check runs too.
  for (const std::string& body :
       {std::string("[field]\nlength_m = 10.0\n"),
        field + pose + "x_m = 1.0\ny_m = 5.5\nyaw_rad = 0.0\n"}) {
    SCOPED_TRACE(body);
    try {
      Parse(body);
      ADD_FAILURE() << "accepted";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string_view(error.what()).find("config: "),
                std::string_view::npos)
          << error.what();
    }
  }
}

TEST_F(ManifestTest, MergesSubsystemFilesAndKeepsTopLevelTables) {
  Write("robot.toml", R"(
[robot]
period_us = 10000
[studio]
http_port = 9000
topic = "/talos/telemetry"
[[subsystems]]
name = "shooter"
path = "subsystems/shooter.toml"
[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
)");
  Write("subsystems/shooter.toml", R"(
[subsystem]
name = "shooter"
topic = "/shooter/state"
[motors.flywheel]
can_id = 2
)");
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
[motors.roller]
can_id = 1
)");
  const auto cfg = ParseRobotConfig(Robot());
  EXPECT_EQ(cfg.hardware.period_us, 10000u);
  EXPECT_EQ(cfg.studio.http_port, 9000);
  EXPECT_EQ(cfg.GetDevices("intake")->motors, (std::vector<uint16_t>{1}));
  EXPECT_EQ(cfg.GetDevices("shooter")->motors, (std::vector<uint16_t>{2}));
  const auto* shooter = cfg.GetSubsystemTable("shooter");
  ASSERT_NE(shooter, nullptr);
  EXPECT_EQ((*shooter)["topic"].value_or(std::string{}), "/shooter/state");
  EXPECT_FALSE(shooter->contains("name"));
}

TEST_F(ManifestTest, EntryNodeOverridesSubsystemFileNode) {
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
node = "//cpp:intake"
period_us = 20000
[motors.roller]
can_id = 1
)");
  Write("subsystems/planner.toml", R"(
[subsystem]
name = "planner"
gain = 2.0
)");
  Write("robot.toml", R"(
[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
node = "//py:intake"
[[subsystems]]
name = "planner"
path = "subsystems/planner.toml"
node = "//py:planner"
)");
  const auto cfg = ParseRobotConfig(Robot());
  const auto* intake = cfg.GetSubsystemTable("intake");
  ASSERT_NE(intake, nullptr);
  EXPECT_EQ((*intake)["node"].value_or(std::string{}), "//py:intake");
  EXPECT_EQ((*intake)["period_us"].value_or(0), 20000);
  EXPECT_EQ(cfg.GetDevices("intake")->motors, (std::vector<uint16_t>{1}));
  // The file has no `node`; the entry supplies it.
  const auto* planner = cfg.GetSubsystemTable("planner");
  ASSERT_NE(planner, nullptr);
  EXPECT_EQ((*planner)["node"].value_or(std::string{}), "//py:planner");
  EXPECT_EQ((*planner)["gain"].value_or(0.0), 2.0);

  // Without the override the file's own label stands.
  Write(
      "robot.toml",
      "[[subsystems]]\nname = \"intake\"\npath = \"subsystems/intake.toml\"\n");
  EXPECT_EQ(
      (*ParseRobotConfig(Robot()).GetSubsystemTable("intake"))["node"].value_or(
          std::string{}),
      "//cpp:intake");
}

TEST_F(ManifestTest, TopLevelIncludeMergesTablesAndSubsystemOverrides) {
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
node = "//cpp:intake"
[motors.roller]
can_id = 1
)");
  Write("subsystems/elevator.toml", R"(
[subsystem]
name = "elevator"
node = "//cpp:elevator"
[motors.lift]
can_id = 2
)");
  Write("subsystems/extra.toml", R"(
[subsystem]
name = "extra"
[motors.aux]
can_id = 3
)");
  Write("robot.toml", R"(
[robot]
name = "base_robot"
period_us = 10000
controller_port = 5804

[studio]
http_port = 8080
webroot = "base/dist"
topic = "/talos/telemetry"

[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
node = "//cpp:intake"

[[subsystems]]
name = "elevator"
path = "subsystems/elevator.toml"
node = "//cpp:elevator"
)");
  Write("robot_py.toml", R"(
include = "robot.toml"

[robot]
period_us = 5000

[studio]
http_port = 9090
topic = "/talos/telemetry"

[[subsystems]]
name = "intake"
node = "//py:intake"

[[subsystems]]
name = "extra"
path = "subsystems/extra.toml"
node = "//py:extra"
)");
  const auto cfg = ParseRobotConfig((dir_ / "robot_py.toml").string());
  EXPECT_EQ(cfg.hardware.period_us, 5000u);
  EXPECT_EQ(cfg.controller_port, 5804);
  EXPECT_EQ(cfg.studio.http_port, 9090);
  EXPECT_EQ(cfg.studio.webroot, "base/dist");
  EXPECT_FALSE(cfg.toml_data.contains("include"));

  const auto* intake = cfg.GetSubsystemTable("intake");
  ASSERT_NE(intake, nullptr);
  EXPECT_EQ((*intake)["node"].value_or(std::string{}), "//py:intake");
  const auto* elevator = cfg.GetSubsystemTable("elevator");
  ASSERT_NE(elevator, nullptr);
  EXPECT_EQ((*elevator)["node"].value_or(std::string{}), "//cpp:elevator");
  const auto* extra = cfg.GetSubsystemTable("extra");
  ASSERT_NE(extra, nullptr);
  EXPECT_EQ((*extra)["node"].value_or(std::string{}), "//py:extra");

  // An empty include names no file.
  Write("bad_empty.toml", "include = \"\"\n");
  EXPECT_THROW(ParseRobotConfig((dir_ / "bad_empty.toml").string()),
               std::invalid_argument);
  Write("bad_missing.toml", "include = \"missing.toml\"\n");
  EXPECT_THROW(ParseRobotConfig((dir_ / "bad_missing.toml").string()),
               std::invalid_argument);
}

// An include takes the whole robot whichever form either file lists its
// subsystems in: a base of [subsystems.<name>] tables keeps them under a
// file that adds [[subsystems]] entries, and a name both files define is
// refused, naming both, since neither form says which one wins.
// REQ-CONTRACT-46
TEST_F(ManifestTest, IncludeKeepsBaseSubsystemTablesUnderAManifest) {
  Write("subsystems/probe.toml",
        "[subsystem]\nname = \"probe\"\n[motors.spin]\ncan_id = 2\n");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[motors.other]\ncan_id = 3\n");
  Write("robot.toml",
        "[subsystems.arm]\nnode = \"//robot/arm:node\"\n"
        "[subsystems.arm.motors.lift]\ncan_id = 1\n");
  Write("robot_bench.toml",
        "include = \"robot.toml\"\n[[subsystems]]\nname = \"probe\"\n"
        "path = \"subsystems/probe.toml\"\n");
  const auto cfg = ParseRobotConfig((dir_ / "robot_bench.toml").string());
  const auto* arm = cfg.GetSubsystemTable("arm");
  ASSERT_NE(arm, nullptr) << "the base's [subsystems.arm] was dropped";
  EXPECT_EQ((*arm)["node"].value_or(std::string{}), "//robot/arm:node");
  EXPECT_NE(cfg.GetSubsystemTable("probe"), nullptr);
  std::vector<std::string> motors;
  for (const auto& motor : cfg.hardware.motors) {
    motors.emplace_back(motor.name.str());
  }
  EXPECT_NE(std::find(motors.begin(), motors.end(), "lift"), motors.end());
  EXPECT_NE(std::find(motors.begin(), motors.end(), "spin"), motors.end());

  Write("robot_clash.toml",
        "include = \"robot.toml\"\n[[subsystems]]\nname = \"arm\"\n"
        "path = \"subsystems/arm.toml\"\n");
  try {
    ParseRobotConfig((dir_ / "robot_clash.toml").string());
    ADD_FAILURE() << "a subsystem defined in both forms was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("arm"), std::string::npos) << what;
    EXPECT_NE(what.find("robot_clash.toml"), std::string::npos) << what;
    EXPECT_NE(what.find("robot.toml"), std::string::npos) << what;
  }
}

// `[robot] simulation_only` reaches the config through an
// include like any [robot] key, and an including file may set it true over a
// deployable base. Once a file sets it true, a file including that one
// cannot set it back to false: refused, naming the key and both files.
// REQ-SAFE-40
TEST_F(ManifestTest, SimulationOnlyIsInheritedAndNeverUnsetByAnInclude) {
  Write("deployable.toml", "[robot]\nperiod_us = 5000\n" + std::string{kMotor});
  Write("sim.toml",
        "include = \"deployable.toml\"\n[robot]\n"
        "simulation_only = true\n");
  Write("sim_only_base.toml",
        "[robot]\nsimulation_only = true\n" + std::string{kMotor});
  Write("inherits.toml", "include = \"sim_only_base.toml\"\n");
  Write("unsets.toml",
        "include = \"sim_only_base.toml\"\n[robot]\n"
        "simulation_only = false\n");
  const auto parse = [this](std::string_view file) {
    return ParseRobotConfig((dir_ / file).string());
  };
  EXPECT_FALSE(parse("deployable.toml").simulation_only);
  EXPECT_TRUE(parse("sim.toml").simulation_only);
  EXPECT_TRUE(parse("inherits.toml").simulation_only);
  try {
    parse("unsets.toml");
    ADD_FAILURE() << "unsets.toml loaded as a deployable config";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("simulation_only"), std::string::npos) << what;
    EXPECT_NE(what.find("unsets.toml"), std::string::npos) << what;
    EXPECT_NE(what.find("sim_only_base.toml"), std::string::npos) << what;
  }
  Write("not_bool.toml",
        "[robot]\nsimulation_only = 1\n" + std::string{kMotor});
  EXPECT_THROW(parse("not_bool.toml"), std::invalid_argument);
}

TEST_F(ManifestTest, SubsystemDefaultsLayerDeviceAndSubsystemTables) {
  Write("subsystems/mech_defaults.toml", R"(
[subsystem]
period_us = 20000
feed_volts = 6.0
hold_volts = 1.5

[motors.roller]
type = "TalonFX"
supply_limit_a = 40.0
stator_limit_a = 80.0
sensor_to_mechanism_ratio = 3.0
slot0 = { p = 1.0, v = 0.2 }
)");
  // Defaults referenced inside [subsystem].
  Write("subsystems/mech.toml", R"(
[subsystem]
name = "mech"
defaults = "mech_defaults.toml"
feed_volts = 8.0

[motors.roller]
can_id = 21
supply_limit_a = 35.0
slot0 = { p = 2.5, d = 0.05 }
)");
  // Defaults referenced on the [[subsystems]] manifest entry.
  Write("robot.toml", R"(
[[subsystems]]
name = "mech"
path = "subsystems/mech.toml"
)");
  const auto cfg = ParseRobotConfig(Robot());
  ASSERT_EQ(cfg.hardware.motors.size(), 1u);
  const auto& m1 = cfg.hardware.motors[0];
  EXPECT_EQ(m1.can_id, 21);
  EXPECT_DOUBLE_EQ(m1.supply_limit_a, 35.0);
  EXPECT_DOUBLE_EQ(m1.stator_limit_a, 80.0);
  EXPECT_DOUBLE_EQ(m1.sensor_to_mechanism_ratio, 3.0);
  EXPECT_DOUBLE_EQ(m1.slots[0].p, 2.5);
  EXPECT_DOUBLE_EQ(m1.slots[0].v, 0.2);
  EXPECT_DOUBLE_EQ(m1.slots[0].d, 0.05);

  // Defaults referenced on the [[subsystems]] manifest entry.
  Write("subsystems/mech2.toml", R"(
[subsystem]
name = "mech2"

[motors.roller]
can_id = 22
)");
  Write("robot2.toml", R"(
[[subsystems]]
name = "mech2"
path = "subsystems/mech2.toml"
defaults = "subsystems/mech_defaults.toml"
)");
  const auto cfg2 = ParseRobotConfig((dir_ / "robot2.toml").string());
  ASSERT_EQ(cfg2.hardware.motors.size(), 1u);
  const auto& m2 = cfg2.hardware.motors[0];
  EXPECT_EQ(m2.can_id, 22);
  EXPECT_DOUBLE_EQ(m2.supply_limit_a, 40.0);
  EXPECT_DOUBLE_EQ(m2.sensor_to_mechanism_ratio, 3.0);
  EXPECT_DOUBLE_EQ(m2.slots[0].p, 1.0);
  const auto* mech_tbl = cfg.GetSubsystemTable("mech");
  ASSERT_NE(mech_tbl, nullptr);
  EXPECT_FALSE(mech_tbl->contains("name"));
  EXPECT_FALSE(mech_tbl->contains("defaults"));
  EXPECT_EQ((*mech_tbl)["period_us"].value_or(0), 20000);
  EXPECT_DOUBLE_EQ((*mech_tbl)["feed_volts"].value_or(0.0), 8.0);
  EXPECT_DOUBLE_EQ((*mech_tbl)["hold_volts"].value_or(0.0), 1.5);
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
  try {
    Parse("[robot]\ncommand_timout_us = 100000\n");
    ADD_FAILURE() << "unknown [robot] key was accepted";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("[robot]"), std::string::npos) << what;
    EXPECT_NE(what.find("command_timout_us"), std::string::npos) << what;
  }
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
    SCOPED_TRACE(deadband);
    try {
      Parse(binding(deadband));
      ADD_FAILURE() << "deadband_frac = " << deadband << " accepted";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const std::string_view named :
           {std::string_view{"[subsystems.test] teleop.bindings[0]"}, deadband,
            std::string_view{"0.05"}}) {
        EXPECT_NE(what.find(named), std::string::npos) << what;
      }
    }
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
  for (auto&& [name, sub] : *cfg.toml_data["subsystems"].as_table()) {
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
    const fs::path copy = fs::path(::testing::TempDir()) / "cases" / name;
    fs::remove_all(copy);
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

// REQ-DEV-05, REQ-DEV-23: [simulation] configures physics wheel radius and
// swerve module placement, defaults when omitted, stays off the hardware wire
// (ConfigurationId unchanged), and rejects invalid keys, values or motor refs.
TEST(ConfigTest, SimulationTableParsesDefaultsStaysOffWireAndValidates) {
  const std::string devices = R"(
[subsystems.drive.motors]
m_d0 = { can_id = 10 }
m_s0 = { can_id = 11 }
m_d1 = { can_id = 12 }
m_s1 = { can_id = 13 }
[subsystems.drive.sensors.imu]
type = "Pigeon2"
can_id = 20
)";
  const auto plain = Parse(devices);
  EXPECT_DOUBLE_EQ(plain.simulation.wheel_radius_m, 0.0508);
  EXPECT_TRUE(plain.simulation.swerve_modules.empty());

  const auto with_sim = Parse(devices + R"(
[simulation]
wheel_radius_m = 0.06
[[simulation.swerve_modules]]
drive = "m_d0"
steer = "m_s0"
x_m = 0.40
y_m = 0.25
[[simulation.swerve_modules]]
drive = "m_d1"
steer = "m_s1"
x_m = -0.40
y_m = -0.25
)");
  EXPECT_DOUBLE_EQ(with_sim.simulation.wheel_radius_m, 0.06);
  ASSERT_EQ(with_sim.simulation.swerve_modules.size(), 2u);
  EXPECT_EQ(with_sim.simulation.swerve_modules[0],
            (SimulationSwerveModule{"m_d0", "m_s0", 0.40, 0.25}));
  EXPECT_EQ(with_sim.simulation.swerve_modules[1],
            (SimulationSwerveModule{"m_d1", "m_s1", -0.40, -0.25}));
  EXPECT_EQ(hardware::ConfigurationId(with_sim.hardware),
            hardware::ConfigurationId(plain.hardware));

  // Invalid [simulation] table shapes, keys and wheel_radius_m values.
  for (const std::string_view bad : {
           "simulation = 1\n",
           "[simulation]\nunknown = 1\n",
           "[simulation]\nwheel_radius_m = 0.0\n",
           "[simulation]\nwheel_radius_m = -0.05\n",
           "[simulation]\nwheel_radius_m = nan\n",
           "[simulation]\nwheel_radius_m = inf\n",
           "[simulation]\nwheel_radius_m = -inf\n",
           "[simulation]\nwheel_radius_m = \"0.05\"\n",
           "[simulation]\nswerve_modules = {}\n",
           "[simulation]\nswerve_modules = [1]\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(devices + std::string{bad});
  }

  // Invalid [[simulation.swerve_modules]] entries.
  for (const std::string_view bad : {
           // Unknown key.
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\nz_m = "
           "0\n",
           // Missing required keys.
           "[[simulation.swerve_modules]]\n"
           "steer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nx_m = 0.3\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\n",
           // Empty motor names.
           "[[simulation.swerve_modules]]\n"
           "drive = \"\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"\"\nx_m = 0.3\ny_m = 0.3\n",
           // Non-finite or zero coordinates.
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = nan\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = inf\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.0\ny_m = 0.0\n",
           // Unknown motor or non-motor device.
           "[[simulation.swerve_modules]]\n"
           "drive = \"missing\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"imu\"\nx_m = 0.3\ny_m = 0.3\n",
           // Same motor as drive and steer, or reused across modules.
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_d0\"\nx_m = 0.3\ny_m = 0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n"
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s1\"\nx_m = -0.3\ny_m = -0.3\n",
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n"
           "[[simulation.swerve_modules]]\n"
           "drive = \"m_s0\"\nsteer = \"m_s1\"\nx_m = -0.3\ny_m = -0.3\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(devices + std::string{bad});
  }
}

TEST_F(ManifestTest, SimulationTableMergesAcrossIncludeOverlays) {
  Write("robot.toml", R"(
[robot]
period_us = 5000

[simulation]
wheel_radius_m = 0.055

[[simulation.swerve_modules]]
drive = "d0"
steer = "s0"
x_m = 0.35
y_m = 0.25

[subsystems.drive.motors]
d0 = { can_id = 1 }
s0 = { can_id = 2 }
d1 = { can_id = 3 }
s1 = { can_id = 4 }
)");
  // Overlay overrides only wheel_radius_m and inherits swerve_modules.
  Write("override_radius.toml", R"(
include = "robot.toml"

[simulation]
wheel_radius_m = 0.065
)");
  const auto radius_only =
      ParseRobotConfig((dir_ / "override_radius.toml").string());
  EXPECT_DOUBLE_EQ(radius_only.simulation.wheel_radius_m, 0.065);
  ASSERT_EQ(radius_only.simulation.swerve_modules.size(), 1u);
  EXPECT_EQ(radius_only.simulation.swerve_modules[0],
            (SimulationSwerveModule{"d0", "s0", 0.35, 0.25}));

  // Overlay replaces swerve_modules while inheriting wheel_radius_m.
  Write("override_modules.toml", R"(
include = "robot.toml"

[[simulation.swerve_modules]]
drive = "d1"
steer = "s1"
x_m = -0.40
y_m = -0.20
)");
  const auto modules_only =
      ParseRobotConfig((dir_ / "override_modules.toml").string());
  EXPECT_DOUBLE_EQ(modules_only.simulation.wheel_radius_m, 0.055);
  ASSERT_EQ(modules_only.simulation.swerve_modules.size(), 1u);
  EXPECT_EQ(modules_only.simulation.swerve_modules[0],
            (SimulationSwerveModule{"d1", "s1", -0.40, -0.20}));
}

// REQ-DEV-10: [[simulation.hard_stops]] configures physical end-of-travel
// bounds per motor off the hardware wire (ConfigurationId unchanged) and
// rejects invalid shapes, bounds, unknown keys, unknown/non-motor devices, and
// duplicate motors.
TEST(ConfigTest, SimulationHardStopsParseStayOffWireAndValidate) {
  const std::string devices = R"(
[subsystems.lift.motors]
m_lift = { can_id = 10 }
m_arm = { can_id = 11 }
m_wrist = { can_id = 12 }
[subsystems.lift.sensors.enc]
can_id = 20
)";
  const auto plain = Parse(devices);
  EXPECT_TRUE(plain.simulation.hard_stops.empty());

  const auto with_stops = Parse(devices + R"(
[simulation]
[[simulation.hard_stops]]
motor = "m_lift"
min_rot = -0.3
max_rot = 5.0
[[simulation.hard_stops]]
motor = "m_arm"
min_rot = 0.0
[[simulation.hard_stops]]
motor = "m_wrist"
max_rot = 1.5
)");
  ASSERT_EQ(with_stops.simulation.hard_stops.size(), 3u);
  EXPECT_EQ(with_stops.simulation.hard_stops[0],
            (SimulationHardStop{"m_lift", -0.3, 5.0}));
  EXPECT_EQ(with_stops.simulation.hard_stops[1],
            (SimulationHardStop{"m_arm", 0.0, std::nullopt}));
  EXPECT_EQ(with_stops.simulation.hard_stops[2],
            (SimulationHardStop{"m_wrist", std::nullopt, 1.5}));
  EXPECT_EQ(hardware::ConfigurationId(with_stops.hardware),
            hardware::ConfigurationId(plain.hardware));

  for (const std::string_view bad : {
           "[simulation]\nhard_stops = {}\n",
           "[simulation]\nhard_stops = [1]\n",
           // Unknown key.
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 0.0\n"
           "extra = 1\n",
           // Missing or empty motor.
           "[[simulation.hard_stops]]\nmin_rot = 0.0\n",
           "[[simulation.hard_stops]]\nmotor = \"\"\nmin_rot = 0.0\n",
           // Neither min_rot nor max_rot set.
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\n",
           // Non-finite bounds or wrong type.
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = nan\n",
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmax_rot = inf\n",
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = \"0\"\n",
           // min_rot >= max_rot.
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 1.0\n"
           "max_rot = 1.0\n",
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 2.0\n"
           "max_rot = 1.0\n",
           // Unknown motor or non-motor device.
           "[[simulation.hard_stops]]\nmotor = \"missing\"\nmin_rot = 0.0\n",
           "[[simulation.hard_stops]]\nmotor = \"enc\"\nmin_rot = 0.0\n",
           // Duplicate motor.
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 0.0\n"
           "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmax_rot = 2.0\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(devices + std::string{bad});
  }

  // A hard stop targeting a follower motor is refused, naming both follower and
  // master so the user configures the stop on the master instead.
  try {
    Parse(devices +
          "[subsystems.lift.motors.m_follower]\ncan_id = 13\n"
          "follow = \"m_lift\"\n"
          "[[simulation.hard_stops]]\nmotor = \"m_follower\"\nmin_rot = 0.0\n");
    ADD_FAILURE() << "accepted hard stop on follower motor";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("m_follower"), std::string::npos) << what;
    EXPECT_NE(what.find("m_lift"), std::string::npos) << what;
  }
}

// REQ-CONTRACT-17, REQ-DEV-10, REQ-DEV-55: [simulation.battery] defaults to
// unset when omitted, applies default battery parameters when present, stays
// off the hardware wire (ConfigurationId unchanged), and rejects invalid
// shapes, keys, types, and voltage/resistance/current/hysteresis bounds.
TEST(ConfigTest, SimulationBatteryParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.battery, std::nullopt);

  const auto empty_table = Parse("[simulation.battery]\n");
  ASSERT_TRUE(empty_table.simulation.battery.has_value());
  EXPECT_EQ(*empty_table.simulation.battery,
            (SimulationBatteryConfig{12.8, 0.0, 0.0, 6.75, false, 7.5}));
  EXPECT_EQ(hardware::ConfigurationId(empty_table.hardware),
            hardware::ConfigurationId(plain.hardware));

  const auto custom = Parse(R"(
[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.018
base_current_a = 2.5
brownout_voltage_v = 6.5
)");
  ASSERT_TRUE(custom.simulation.battery.has_value());
  EXPECT_EQ(*custom.simulation.battery,
            (SimulationBatteryConfig{12.6, 0.018, 2.5, 6.5, false, 7.25}));
  EXPECT_EQ(hardware::ConfigurationId(custom.hardware),
            hardware::ConfigurationId(plain.hardware));

  // Boundary values: nominal_voltage_v == 16.0 and zeros for resistance,
  // base current, and brownout voltage are valid.
  const auto bounds = Parse(R"(
[simulation.battery]
nominal_voltage_v = 16.0
internal_resistance_ohm = 0.0
base_current_a = 0.0
brownout_voltage_v = 0.0
)");
  ASSERT_TRUE(bounds.simulation.battery.has_value());
  EXPECT_EQ(*bounds.simulation.battery,
            (SimulationBatteryConfig{16.0, 0.0, 0.0, 0.0, false, 0.75}));

  // Opt-in brownout_disables_outputs and explicit brownout_recovery_voltage_v
  // stay off the hardware wire.
  const auto hysteresis = Parse(R"(
[simulation.battery]
brownout_voltage_v = 6.5
brownout_disables_outputs = true
brownout_recovery_voltage_v = 7.8
)");
  ASSERT_TRUE(hysteresis.simulation.battery.has_value());
  EXPECT_EQ(*hysteresis.simulation.battery,
            (SimulationBatteryConfig{12.8, 0.0, 0.0, 6.5, true, 7.8}));
  EXPECT_EQ(hardware::ConfigurationId(hysteresis.hardware),
            hardware::ConfigurationId(plain.hardware));

  for (const std::string_view bad : {
           "[simulation]\nbattery = 1\n",
           "[simulation]\nbattery = []\n",
           "[simulation.battery]\nunknown = 1\n",
           "[simulation.battery]\nnominal_voltage_v = 0.0\n",
           "[simulation.battery]\nnominal_voltage_v = -1.0\n",
           "[simulation.battery]\nnominal_voltage_v = 16.01\n",
           "[simulation.battery]\nnominal_voltage_v = nan\n",
           "[simulation.battery]\nnominal_voltage_v = inf\n",
           "[simulation.battery]\nnominal_voltage_v = -inf\n",
           "[simulation.battery]\nnominal_voltage_v = \"12.8\"\n",
           "[simulation.battery]\nnominal_voltage_v = true\n",
           "[simulation.battery]\ninternal_resistance_ohm = -0.001\n",
           "[simulation.battery]\ninternal_resistance_ohm = nan\n",
           "[simulation.battery]\ninternal_resistance_ohm = inf\n",
           "[simulation.battery]\ninternal_resistance_ohm = -inf\n",
           "[simulation.battery]\ninternal_resistance_ohm = \"0.02\"\n",
           "[simulation.battery]\ninternal_resistance_ohm = false\n",
           "[simulation.battery]\nbase_current_a = -0.1\n",
           "[simulation.battery]\nbase_current_a = nan\n",
           "[simulation.battery]\nbase_current_a = inf\n",
           "[simulation.battery]\nbase_current_a = -inf\n",
           "[simulation.battery]\nbase_current_a = \"1.5\"\n",
           "[simulation.battery]\nbase_current_a = true\n",
           "[simulation.battery]\nbrownout_voltage_v = -0.1\n",
           "[simulation.battery]\nbrownout_voltage_v = 12.8\n",
           "[simulation.battery]\nbrownout_voltage_v = 13.0\n",
           "[simulation.battery]\nnominal_voltage_v = 6.75\n",
           "[simulation.battery]\nnominal_voltage_v = 6.0\n",
           "[simulation.battery]\nbrownout_voltage_v = nan\n",
           "[simulation.battery]\nbrownout_voltage_v = inf\n",
           "[simulation.battery]\nbrownout_voltage_v = -inf\n",
           "[simulation.battery]\nbrownout_voltage_v = \"6.75\"\n",
           "[simulation.battery]\nbrownout_voltage_v = true\n",
           "[simulation.battery]\nbrownout_disables_outputs = \"true\"\n",
           "[simulation.battery]\nbrownout_disables_outputs = 1\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = 6.75\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = 6.5\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = nan\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = inf\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = -inf\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = \"7.5\"\n",
           "[simulation.battery]\nbrownout_recovery_voltage_v = true\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(bad);
  }
  ExpectRejected(
      "[simulation.battery]\nnominal_voltage_v = 12.0\n"
      "brownout_voltage_v = 12.0\n");
}

// REQ-CONTRACT-17, REQ-DEV-10: [simulation.chassis] defaults to unset when
// omitted, requires positive finite mass_kg when present, stays off the
// hardware wire (ConfigurationId unchanged), and rejects invalid shapes, keys,
// types, and non-positive or non-finite values.
TEST(ConfigTest, SimulationChassisParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.chassis, std::nullopt);

  const auto minimal = Parse("[simulation.chassis]\nmass_kg = 52.0\n");
  ASSERT_TRUE(minimal.simulation.chassis.has_value());
  EXPECT_EQ(*minimal.simulation.chassis,
            (SimulationChassisConfig{52.0, std::nullopt, std::nullopt}));
  EXPECT_EQ(hardware::ConfigurationId(minimal.hardware),
            hardware::ConfigurationId(plain.hardware));

  const auto full = Parse(R"(
[simulation.chassis]
mass_kg = 54.5
moment_of_inertia_kg_m2 = 6.2
traction_coefficient = 1.15
cg_height_m = 0.25
)");
  ASSERT_TRUE(full.simulation.chassis.has_value());
  EXPECT_EQ(*full.simulation.chassis,
            (SimulationChassisConfig{54.5, 6.2, 1.15, 0.25}));
  EXPECT_EQ(hardware::ConfigurationId(full.hardware),
            hardware::ConfigurationId(plain.hardware));

  const auto zero_cg =
      Parse("[simulation.chassis]\nmass_kg = 52.0\ncg_height_m = 0.0\n");
  ASSERT_TRUE(zero_cg.simulation.chassis.has_value());
  EXPECT_EQ(zero_cg.simulation.chassis->cg_height_m, 0.0);

  for (const std::string_view bad : {
           "[simulation]\nchassis = 1\n",
           "[simulation]\nchassis = []\n",
           "[simulation.chassis]\n",
           "[simulation.chassis]\ntraction_coefficient = 1.1\n",
           "[simulation.chassis]\nmass_kg = 50.0\nunknown = 1\n",
           "[simulation.chassis]\nmass_kg = 0.0\n",
           "[simulation.chassis]\nmass_kg = -5.0\n",
           "[simulation.chassis]\nmass_kg = nan\n",
           "[simulation.chassis]\nmass_kg = inf\n",
           "[simulation.chassis]\nmass_kg = -inf\n",
           "[simulation.chassis]\nmass_kg = \"50\"\n",
           "[simulation.chassis]\nmass_kg = true\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = 0.0\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = -1.0\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = nan\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = -inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = \"6.0\"\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "moment_of_inertia_kg_m2 = false\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = 0.0\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = -0.5\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = nan\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = -inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = \"1.1\"\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "traction_coefficient = true\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = -0.1\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = nan\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = -inf\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = \"0.25\"\n",
           "[simulation.chassis]\nmass_kg = 50.0\n"
           "cg_height_m = true\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(bad);
  }
}

// REQ-CONTRACT-17, REQ-DEV-10: [[simulation.mechanisms]] configures per-motor
// mechanism inertia and losses off the hardware wire (ConfigurationId
// unchanged) and rejects invalid shapes, keys, types, bounds, unknown/non-motor
// devices, duplicate motors, and follower motors.
TEST(ConfigTest, SimulationMechanismsParseStayOffWireAndValidate) {
  const std::string devices = R"(
[subsystems.shooter.motors]
m_roller = { can_id = 10 }
m_flywheel = { can_id = 11 }
[subsystems.shooter.sensors.enc]
can_id = 20
)";
  const auto plain = Parse(devices);
  EXPECT_TRUE(plain.simulation.mechanisms.empty());

  const auto with_mechs = Parse(devices + R"(
[[simulation.mechanisms]]
motor = "m_roller"
inertia_kg_m2 = 0.02

[[simulation.mechanisms]]
motor = "m_flywheel"
inertia_kg_m2 = 0.08
load = "flywheel"
viscous_damping_nm_per_radps = 0.005
static_friction_nm = 0.04
)");
  ASSERT_EQ(with_mechs.simulation.mechanisms.size(), 2u);
  EXPECT_EQ(with_mechs.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m_roller", 0.02,
                                       SimulationLoadKind::kRoller, 0.0, 0.0}));
  EXPECT_EQ(
      with_mechs.simulation.mechanisms[1],
      (SimulationMechanismConfig{"m_flywheel", 0.08,
                                 SimulationLoadKind::kFlywheel, 0.005, 0.04}));
  EXPECT_EQ(hardware::ConfigurationId(with_mechs.hardware),
            hardware::ConfigurationId(plain.hardware));

  // Explicit "roller" and explicit zero damping/friction are accepted.
  const auto explicit_defaults = Parse(devices + R"(
[[simulation.mechanisms]]
motor = "m_roller"
inertia_kg_m2 = 0.01
load = "roller"
viscous_damping_nm_per_radps = 0.0
static_friction_nm = 0.0
)");
  ASSERT_EQ(explicit_defaults.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(explicit_defaults.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m_roller", 0.01,
                                       SimulationLoadKind::kRoller, 0.0, 0.0}));

  for (const std::string_view bad : {
           "[simulation]\nmechanisms = {}\n",
           "[simulation]\nmechanisms = [1]\n",
           // Unknown key.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nextra = 1\n",
           // Missing, empty, or wrong-type motor.
           "[[simulation.mechanisms]]\ninertia_kg_m2 = 0.02\n",
           "[[simulation.mechanisms]]\nmotor = \"\"\ninertia_kg_m2 = 0.02\n",
           "[[simulation.mechanisms]]\nmotor = 1\ninertia_kg_m2 = 0.02\n",
           // Missing, non-positive, non-finite, or wrong-type inertia_kg_m2.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.0\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = -0.02\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = nan\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = inf\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = -inf\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = \"0.02\"\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = true\n",
           // Invalid load kind or type.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nload = \"arm\"\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nload = \"\"\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nload = 1\n",
           // Invalid viscous_damping_nm_per_radps.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nviscous_damping_nm_per_radps = -0.01\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nviscous_damping_nm_per_radps = nan\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nviscous_damping_nm_per_radps = inf\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nviscous_damping_nm_per_radps = \"0\"\n",
           // Invalid static_friction_nm.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nstatic_friction_nm = -0.01\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nstatic_friction_nm = nan\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nstatic_friction_nm = -inf\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nstatic_friction_nm = false\n",
           // Unknown motor or non-motor device.
           "[[simulation.mechanisms]]\nmotor = \"missing\"\n"
           "inertia_kg_m2 = 0.02\n",
           "[[simulation.mechanisms]]\nmotor = \"enc\"\n"
           "inertia_kg_m2 = 0.02\n",
           // Duplicate motor.
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\n"
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.05\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(devices + std::string{bad});
  }

  // A mechanism targeting a follower motor is refused, naming both follower
  // and master so the user configures it on the master instead.
  try {
    Parse(devices +
          "[subsystems.shooter.motors.m_follower]\ncan_id = 12\n"
          "follow = \"m_flywheel\"\n"
          "[[simulation.mechanisms]]\nmotor = \"m_follower\"\n"
          "inertia_kg_m2 = 0.05\n");
    ADD_FAILURE() << "accepted mechanism on follower motor";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("m_follower"), std::string::npos) << what;
    EXPECT_NE(what.find("m_flywheel"), std::string::npos) << what;
  }
}

// REQ-CONTRACT-17, REQ-DEV-10: [simulation.battery] and [simulation.chassis]
// merge key-by-key across include overlays while [[simulation.mechanisms]]
// replaces the base list.
TEST_F(ManifestTest,
       SimulationBatteryChassisAndMechanismsMergeAcrossIncludeOverlays) {
  Write("robot.toml", R"(
[robot]
period_us = 5000

[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.02
base_current_a = 1.5
brownout_voltage_v = 6.5

[simulation.chassis]
mass_kg = 54.0
moment_of_inertia_kg_m2 = 6.0
traction_coefficient = 1.1

[[simulation.mechanisms]]
motor = "m0"
inertia_kg_m2 = 0.03
load = "roller"

[subsystems.mech.motors]
m0 = { can_id = 1 }
m1 = { can_id = 2 }
)");

  Write("override_tables.toml", R"(
include = "robot.toml"

[simulation.battery]
nominal_voltage_v = 12.0

[simulation.chassis]
traction_coefficient = 0.9
)");
  const auto tables_only =
      ParseRobotConfig((dir_ / "override_tables.toml").string());
  ASSERT_TRUE(tables_only.simulation.battery.has_value());
  EXPECT_EQ(*tables_only.simulation.battery,
            (SimulationBatteryConfig{12.0, 0.02, 1.5, 6.5, false, 7.25}));
  ASSERT_TRUE(tables_only.simulation.chassis.has_value());
  EXPECT_EQ(*tables_only.simulation.chassis,
            (SimulationChassisConfig{54.0, 6.0, 0.9}));
  ASSERT_EQ(tables_only.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(tables_only.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m0", 0.03, SimulationLoadKind::kRoller,
                                       0.0, 0.0}));

  Write("override_mechanisms.toml", R"(
include = "robot.toml"

[[simulation.mechanisms]]
motor = "m1"
inertia_kg_m2 = 0.09
load = "flywheel"
viscous_damping_nm_per_radps = 0.01
static_friction_nm = 0.02
)");
  const auto mechs_only =
      ParseRobotConfig((dir_ / "override_mechanisms.toml").string());
  ASSERT_TRUE(mechs_only.simulation.battery.has_value());
  EXPECT_EQ(*mechs_only.simulation.battery,
            (SimulationBatteryConfig{12.6, 0.02, 1.5, 6.5, false, 7.25}));
  ASSERT_TRUE(mechs_only.simulation.chassis.has_value());
  EXPECT_EQ(*mechs_only.simulation.chassis,
            (SimulationChassisConfig{54.0, 6.0, 1.1}));
  ASSERT_EQ(mechs_only.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(mechs_only.simulation.mechanisms[0],
            (SimulationMechanismConfig{
                "m1", 0.09, SimulationLoadKind::kFlywheel, 0.01, 0.02}));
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

// REQ-CONTRACT-17, REQ-CONTRACT-31: when a table-based overlay includes a
// [[subsystems]] manifest base, [subsystems.<sub>.trajectories] overrides take
// effect before trajectory files are listed or required to exist.
TEST_F(ManifestTest,
       TableOverlayOverridesIncludedManifestTrajectoryBeforeValidation) {
  Write("override.traj", "{}\n");
  Write("subsystems/kept.traj", "{}\n");
  Write("subsystems/auto.toml", R"(
[subsystem]
name = "auto"
node = "//bot/auto:node"
[trajectories]
taxi = "missing_base.traj"
keep = "kept.traj"
[motors.m]
can_id = 1
)");
  Write("base.toml", R"(
[[subsystems]]
name = "auto"
path = "subsystems/auto.toml"
)");
  Write("robot.toml", R"(
include = "base.toml"
[subsystems.auto.trajectories]
taxi = "override.traj"
)");

  std::vector<std::string> seen_data;
  const toml::table resolved = ResolveRobotConfig(
      Robot(), detail::ParseTomlFile,
      [&](const std::string& path, const std::string& /*label*/) {
        seen_data.push_back(path);
      });
  ASSERT_EQ(seen_data.size(), 2u);
  for (const auto& p : seen_data) {
    EXPECT_EQ(p.find("missing_base.traj"), std::string::npos) << p;
  }
  const auto cfg = ParseRobotConfig(Robot());
  EXPECT_TRUE(std::filesystem::equivalent(cfg.TrajectoryPath("auto", "taxi"),
                                          dir_ / "override.traj"));
  EXPECT_TRUE(std::filesystem::equivalent(cfg.TrajectoryPath("auto", "keep"),
                                          dir_ / "subsystems/kept.traj"));

  // Unoverridden base trajectory missing -> error names the subsystem file.
  std::filesystem::remove(dir_ / "subsystems/kept.traj");
  try {
    static_cast<void>(ParseRobotConfig(Robot()));
    ADD_FAILURE() << "accepted missing unoverridden base trajectory";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("subsystems/auto.toml"), std::string::npos) << what;
    EXPECT_NE(what.find("trajectories.keep"), std::string::npos) << what;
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
  for (const std::string_view bad : {
           "[robot]\nperiod_us = 5000.0\n",
           "[robot]\ncommand_timeout_us = 100000.0\n",
           "[robot]\ncontroller_port = 5802.0\n",
           "[robot]\nlocal_port = 5803.0\n",
           "[robot]\nlog_keep_sessions = 5.0\n",
           "[robot]\nlog_max_bytes = 1024.0\n",
           "[studio]\nhttp_port = 5800.0\n",
           "[studio]\nmax_clients = 4.0\n",
           "[subsystems.test.motors.m2]\ncan_id = 2.0\n",
           "[subsystems.test.sensors.s]\ncan_id = 2.0\n",
           "[subsystems.test.digital_inputs.d]\ndio = 0.0\n",
           "[subsystems.test.digital_outputs.d]\ndio = 0.0\n",
           "[subsystems.test.analog_inputs.a]\nchannel = 0.0\n",
           "[subsystems.test.pwm_outputs.p]\nchannel = 0.0\n",
           "[subsystems.test.encoders.e]\ndio_a = 0.0\ndio_b = 1\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(bad);
  }
}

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
    try {
      static_cast<void>(
          ParseRobotConfigTable(toml::parse(dup_across_subs), validate_hw));
      ADD_FAILURE() << "accepted duplicate device name across subsystems";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("shared_name"), std::string::npos) << what;
      EXPECT_NE(what.find("arm"), std::string::npos) << what;
      EXPECT_NE(what.find("intake"), std::string::npos) << what;
    }
  }

  // Same subsystem, different device tables.
  try {
    static_cast<void>(ParseRobotConfigTable(
        toml::parse("[subsystems.arm.motors.dup]\ncan_id = 1\n"
                    "[subsystems.arm.sensors.dup]\ncan_id = 2\n"),
        /*validate_hardware=*/false));
    ADD_FAILURE() << "accepted duplicate device name in same subsystem";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("dup"), std::string::npos) << what;
    EXPECT_NE(what.find("arm"), std::string::npos) << what;
  }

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
    try {
      static_cast<void>(Parse(swerve_devices + toml_entry));
      ADD_FAILURE() << "accepted follower motor in swerve_modules: "
                    << follower;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find(follower), std::string::npos) << what;
      EXPECT_NE(what.find(master), std::string::npos) << what;
    }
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
  try {
    static_cast<void>(Parse(remote_prefix + "position_frame = \"absolute\"\n"
                                            "soft_limits = true\n"
                                            "continuous_wrap = true\n"));
    ADD_FAILURE() << "accepted soft_limits = true with continuous_wrap = true";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("soft_limits"), std::string::npos) << what;
    EXPECT_NE(what.find("continuous_wrap"), std::string::npos) << what;
    EXPECT_NE(what.find("arm"), std::string::npos) << what;
  }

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
      try {
        static_cast<void>(
            ParseRobotConfigTable(toml::parse(full), validate_hw));
        ADD_FAILURE() << "accepted invalid limits with validate_hardware="
                      << validate_hw;
      } catch (const std::invalid_argument& error) {
        const std::string what = error.what();
        EXPECT_NE(what.find(expected_key), std::string::npos) << what;
        EXPECT_NE(what.find("arm"), std::string::npos) << what;
      }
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
    try {
      static_cast<void>(ParseRobotConfigTable(
          toml::parse(std::string(kMotor) + std::string(bad_sensor)),
          /*validate_hardware=*/false));
      ADD_FAILURE() << "accepted non-CANcoder feedback_sensor";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("feedback_sensor"), std::string::npos) << what;
      EXPECT_NE(what.find("arm"), std::string::npos) << what;
    }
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

// REQ-DEV-37, REQ-CONTRACT-17: [simulation.mujoco] robot_model and
// robot_model_files refuse '..' path traversal, embedded NUL bytes, and
// absolute paths (both in files and in string-parsed configs).
TEST_F(ManifestTest,
       SimulationMujocoRejectsPathTraversalAbsoluteStringAndNulPaths) {
  std::filesystem::create_directories(dir_ / "sub" / "nested");
  Write("outside.xml", "<mujoco/>\n");
  Write("outside.stl", "solid\n");
  Write("sub/robot.xml", "<mujoco/>\n");

  const struct {
    const char* name;
    const char* config_rel;
    std::string content;
    std::vector<const char*> parts;
  } cases[] = {
      {"robot_model parent traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"../outside.xml\"\n",
       {"robot_model", "sub/robot.toml"}},
      {"robot_model interior parent traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"nested/../robot.xml\"\n",
       {"robot_model", "sub/robot.toml"}},
      {"robot_model_files parent traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = [\"../outside.stl\"]\n",
       {"robot_model_files[0]", "sub/robot.toml"}},
      {"robot_model_files interior traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = [\"nested/../../outside.stl\"]\n",
       {"robot_model_files[0]", "sub/robot.toml"}},
      {"robot_model NUL byte",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot\\u0000.xml\"\n",
       {"robot_model", "NUL"}},
      {"robot_model_files NUL byte",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "robot_model_files = [\"mesh\\u0000.stl\"]\n",
       {"robot_model_files[0]", "NUL"}},
      {"field_model parent traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"../outside.xml\"\n",
       {"field_model", "sub/robot.toml"}},
      {"field_model_files parent traversal",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"robot.xml\"\n"
       "field_model_files = [\"../outside.stl\"]\n",
       {"field_model_files[0]", "sub/robot.toml"}},
      {"field_model NUL byte",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field\\u0000.xml\"\n",
       {"field_model", "NUL"}},
      {"field_model_files NUL byte",
       "sub/robot.toml",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"robot.xml\"\n"
       "field_model_files = [\"asset\\u0000.stl\"]\n",
       {"field_model_files[0]", "NUL"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    Write(c.config_rel, c.content + std::string(kMotor));
    try {
      static_cast<void>(ParseRobotConfig((dir_ / c.config_rel).string()));
      ADD_FAILURE() << "accepted " << c.name;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const char* part : c.parts) {
        EXPECT_NE(what.find(part), std::string::npos) << what;
      }
    }
  }

  // String-parsed configs also refuse absolute paths and '..' traversal in
  // [simulation.mujoco].
  const std::string abs_model = (dir_ / "outside.xml").generic_string();
  for (const auto& [toml_body, key] : {
           std::pair{
               "[simulation.mujoco]\nrobot_model = \"" + abs_model + "\"\n",
               "robot_model"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"../outside.xml\"\n"),
                     "robot_model"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"robot.xml\"\n"
                                 "robot_model_files = [\"../outside.stl\"]\n"),
                     "robot_model_files[0]"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"robot.xml\"\n"
                                 "field_model = \"" +
                                 abs_model + "\"\n"),
                     "field_model"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"robot.xml\"\n"
                                 "field_model = \"../outside.xml\"\n"),
                     "field_model"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"robot.xml\"\n"
                                 "field_model = \"robot.xml\"\n"
                                 "field_model_files = [\"../outside.stl\"]\n"),
                     "field_model_files[0]"},
       }) {
    SCOPED_TRACE(toml_body);
    try {
      static_cast<void>(Parse(toml_body));
      ADD_FAILURE() << "accepted string config: " << toml_body;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("config: [simulation.mujoco]"), std::string::npos)
          << what;
      EXPECT_NE(what.find(key), std::string::npos) << what;
    }
  }
}

// REQ-CONTRACT-31, REQ-OPS-39, REQ-CONTRACT-17: [trajectories] and [studio]
// dashboard paths reject embedded NUL bytes before the data callback runs,
// while preserving existing absolute-path resolution for test/temp configs.
TEST_F(ManifestTest, RejectsNulTrajectoryAndDashboardPathsInFiles) {
  Write("existing.traj", "{}\n");
  Write("existing_dashboard.toml", "[dashboard]\n");
  const std::string abs_traj = (dir_ / "existing.traj").generic_string();
  const std::string abs_dash =
      (dir_ / "existing_dashboard.toml").generic_string();

  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n"
        "[studio]\ndashboard = \"" +
            abs_dash + "\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n[trajectories]\ntaxi = \"" + abs_traj +
            "\"\n[motors.m]\ncan_id = 1\n");
  const toml::table resolved =
      ResolveRobotConfig(Robot(), detail::ParseTomlFile);
  EXPECT_EQ(resolved["studio"]["dashboard"].value_or(std::string{}),
            (dir_ / "existing_dashboard.toml").lexically_normal().string());
  EXPECT_EQ(resolved["subsystems"]["auto"]["trajectories"]["taxi"].value_or(
                std::string{}),
            (dir_ / "existing.traj").lexically_normal().string());
  EXPECT_NO_THROW(static_cast<void>(ParseRobotConfig(Robot())));

  // NUL bytes fail before the ResolveRobotConfig data callback is invoked.
  Write("robot.toml",
        "[studio]\ndashboard = \"a\\u0000b.toml\"\n" + std::string(kMotor));
  bool data_called = false;
  EXPECT_THROW(
      static_cast<void>(ResolveRobotConfig(
          Robot(), detail::ParseTomlFile,
          [&](const std::string&, const std::string&) { data_called = true; })),
      std::invalid_argument);
  EXPECT_FALSE(data_called);

  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n[trajectories]\ntaxi = "
        "\"a\\u0000b.traj\"\n[motors.m]\ncan_id = 1\n");
  data_called = false;
  EXPECT_THROW(
      static_cast<void>(ResolveRobotConfig(
          Robot(), detail::ParseTomlFile,
          [&](const std::string&, const std::string&) { data_called = true; })),
      std::invalid_argument);
  EXPECT_FALSE(data_called);
}

// REQ-CONTRACT-10, REQ-CONTRACT-17: malformed singular sections in an included
// base file cannot be silently overwritten by an overlay; subsystem files
// refuse framework sections under [subsystem], duplicate keys across
// [subsystem] and top level, and nested defaults; unexpanded include and
// non-positive [robot] rates are rejected.
TEST_F(ManifestTest,
       RejectsMalformedBaseSectionsHeaderCollisionsAndNestedDefaults) {
  const std::string valid_overlay = R"(
include = "base.toml"
[robot]
period_us = 5000
[robot.targets]
teleop = ["teleop"]
[studio]
http_port = 5800
[simulation.battery]
nominal_voltage_v = 12.6
[simulation.chassis]
mass_kg = 50.0
[subsystems.arm.motors.m]
can_id = 1
)";
  Write("robot.toml", valid_overlay);
  for (const char* broken_base : {
           "robot = 1\n",
           "studio = 1\n",
           "simulation = 1\n",
           "subsystems = 1\n",
           "[robot]\ntargets = 1\n",
           "[simulation]\nbattery = 1\n",
           "[simulation]\nchassis = 1\n",
           "[simulation]\nswerve_modules = {}\n",
           "[subsystems]\narm = 1\n",
           "[subsystems.arm]\nmotors = 1\n",
       }) {
    SCOPED_TRACE(broken_base);
    Write("base.toml", broken_base);
    try {
      static_cast<void>(ParseRobotConfig(Robot()));
      ADD_FAILURE() << "silently overwrote broken base: " << broken_base;
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string_view{error.what()}.find("base.toml"),
                std::string_view::npos)
          << error.what();
    }
  }

  // Subsystem files refuse framework section tables placed under [subsystem]
  // and keys duplicated between [subsystem] and top level.
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  for (const auto& [sub_toml, expected] : {
           std::pair{"[subsystem]\nname = \"arm\"\n"
                     "[subsystem.targets]\nteleop = [\"teleop\"]\n",
                     "[subsystem.targets]"},
           std::pair{"[subsystem]\nname = \"arm\"\n"
                     "[subsystem.motors.m]\ncan_id = 1\n",
                     "[subsystem.motors]"},
           std::pair{"period_us = 5000\n[subsystem]\nname = \"arm\"\n"
                     "period_us = 10000\n",
                     "duplicate key 'period_us'"},
       }) {
    SCOPED_TRACE(sub_toml);
    Write("subsystems/arm.toml", sub_toml);
    try {
      static_cast<void>(ParseRobotConfig(Robot()));
      ADD_FAILURE() << "accepted invalid subsystem file:\n" << sub_toml;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("subsystems/arm.toml"), std::string::npos) << what;
      EXPECT_NE(what.find(expected), std::string::npos) << what;
    }
  }

  // Nested defaults and non-table [subsystem] in a defaults file are refused.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"defaults.toml\"\n"
        "[motors.m]\ncan_id = 1\n");
  for (const auto& [def_toml, expected] : {
           std::pair{"[subsystem]\ndefaults = \"grandparent.toml\"\n",
                     "nested [subsystem] defaults"},
           std::pair{"subsystem = 1\n", "[subsystem]"},
       }) {
    SCOPED_TRACE(def_toml);
    Write("subsystems/defaults.toml", def_toml);
    try {
      static_cast<void>(ParseRobotConfig(Robot()));
      ADD_FAILURE() << "accepted invalid defaults file:\n" << def_toml;
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("defaults.toml"), std::string::npos) << what;
      EXPECT_NE(what.find(expected), std::string::npos) << what;
    }
  }

  // Unexpanded top-level include in ParseRobotConfigString is refused.
  try {
    static_cast<void>(ParseRobotConfigString("include = \"base.toml\"\n" +
                                             std::string(kMotor)));
    ADD_FAILURE() << "accepted unexpanded top-level include in string config";
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("include"), std::string::npos) << what;
    EXPECT_NE(what.find("ParseRobotConfig"), std::string::npos) << what;
  }

  // Empty field name in teleop assignments is refused.
  ExpectRejected("[subsystems.test.teleop.defaults]\n\"\" = 1.0\n");

  // Non-positive or non-finite [robot] timing/status fields fail even when
  // validate_hardware = false (build-time resolve.cc).
  for (const std::string_view bad_robot : {
           "[robot]\nperiod_us = 0\n",
           "[robot]\ncommand_timeout_us = 0\n",
           "[robot]\nstatus_hz = 0.0\n",
           "[robot]\nstatus_hz = -10.0\n",
           "[robot]\nstatus_hz = nan\n",
           "[robot]\nstatus_hz = inf\n",
       }) {
    SCOPED_TRACE(bad_robot);
    EXPECT_THROW(ParseRobotConfigTable(
                     toml::parse(std::string(bad_robot) + std::string(kMotor)),
                     /*validate_hardware=*/false),
                 std::invalid_argument);
  }
}

// REQ-DEV-55: [simulation.noise] defaults to unset when omitted, parses all
// zeroed defaults when empty, stays off the hardware wire (ConfigurationId
// unchanged), and fails closed on unknown keys, negative/non-finite/overflow
// values, and wrong types.
TEST(ConfigTest, SimulationNoiseParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.noise, std::nullopt);

  const auto empty_table = Parse("[simulation.noise]\n");
  ASSERT_TRUE(empty_table.simulation.noise.has_value());
  EXPECT_EQ(*empty_table.simulation.noise,
            (SimulationNoiseConfig{0, 0, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_EQ(hardware::ConfigurationId(empty_table.hardware),
            hardware::ConfigurationId(plain.hardware));

  const auto custom = Parse(R"(
[simulation.noise]
seed = 123456789
can_status_jitter_us = 1500
gyro_rate_noise_radps = 0.004
gyro_bias_walk_radps_per_sqrt_s = 0.0005
encoder_position_noise_rot = 0.0002
encoder_velocity_noise_rps = 0.01
)");
  ASSERT_TRUE(custom.simulation.noise.has_value());
  EXPECT_EQ(
      *custom.simulation.noise,
      (SimulationNoiseConfig{123456789u, 1500u, 0.004, 0.0005, 0.0002, 0.01}));
  EXPECT_EQ(hardware::ConfigurationId(custom.hardware),
            hardware::ConfigurationId(plain.hardware));

  for (const std::string_view bad : {
           "[simulation]\nnoise = 1\n",
           "[simulation.noise]\nunknown = 1\n",
           "[simulation.noise]\nseed = -1\n",
           "[simulation.noise]\nseed = 1.5\n",
           "[simulation.noise]\nseed = \"1\"\n",
           "[simulation.noise]\ncan_status_jitter_us = -1\n",
           "[simulation.noise]\ncan_status_jitter_us = 4294967296\n",
           "[simulation.noise]\ncan_status_jitter_us = 1.5\n",
           "[simulation.noise]\ncan_status_jitter_us = \"100\"\n",
           "[simulation.noise]\ngyro_rate_noise_radps = -0.01\n",
           "[simulation.noise]\ngyro_rate_noise_radps = nan\n",
           "[simulation.noise]\ngyro_rate_noise_radps = inf\n",
           "[simulation.noise]\ngyro_rate_noise_radps = \"0.1\"\n",
           "[simulation.noise]\ngyro_bias_walk_radps_per_sqrt_s = -0.01\n",
           "[simulation.noise]\ngyro_bias_walk_radps_per_sqrt_s = nan\n",
           "[simulation.noise]\ngyro_bias_walk_radps_per_sqrt_s = inf\n",
           "[simulation.noise]\nencoder_position_noise_rot = -0.001\n",
           "[simulation.noise]\nencoder_position_noise_rot = nan\n",
           "[simulation.noise]\nencoder_position_noise_rot = inf\n",
           "[simulation.noise]\nencoder_velocity_noise_rps = -0.001\n",
           "[simulation.noise]\nencoder_velocity_noise_rps = nan\n",
           "[simulation.noise]\nencoder_velocity_noise_rps = inf\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(bad);
  }
}

// REQ-DEV-54: [simulation.mujoco.vision] resolves field_layout relative to the
// setting config file, registers it with ResolveRobotConfig's data callback
// (CONFIG_FILES manifest tracking), merges cleanly across include overlays,
// defaults tag_size_m to 0.1651, and fails closed on invalid paths, sizes, or
// camera subsystem names.
TEST_F(ManifestTest, SimulationMujocoVisionResolvesTracksAndValidates) {
  std::filesystem::create_directories(dir_ / "models");
  std::filesystem::create_directories(dir_ / "vision");
  Write("models/robot.xml", "<mujoco/>");
  Write("vision/field_tags.json", "{\"tags\":[]}");

  Write("base.toml", R"(
[simulation.mujoco]
robot_model = "models/robot.xml"

[simulation.mujoco.vision]
field_layout = "vision/field_tags.json"
cameras = ["front_camera", "rear_camera"]

[subsystems.arm.motors.m]
can_id = 1
)");

  std::vector<std::pair<std::string, std::string>> tracked_files;
  const toml::table resolved = ResolveRobotConfig(
      (dir_ / "base.toml").string(), detail::ParseTomlFile,
      [&](const std::string& path, const std::string& label) {
        tracked_files.emplace_back(path, label);
      });
  const RobotConfig base_cfg = ParseRobotConfigTable(resolved);
  ASSERT_TRUE(base_cfg.simulation.mujoco.has_value());
  ASSERT_TRUE(base_cfg.simulation.mujoco->vision.has_value());
  const auto& v = *base_cfg.simulation.mujoco->vision;
  const std::string expected_layout =
      (dir_ / "vision/field_tags.json").lexically_normal().string();
  EXPECT_EQ(v.field_layout, expected_layout);
  EXPECT_DOUBLE_EQ(v.tag_size_m, 0.1651);
  EXPECT_EQ(v.cameras,
            (std::vector<std::string>{"front_camera", "rear_camera"}));
  bool saw_layout = false;
  for (const auto& [path, label] : tracked_files) {
    if (path == expected_layout &&
        label.find("[simulation.mujoco.vision] field_layout") !=
            std::string::npos) {
      saw_layout = true;
    }
  }
  EXPECT_TRUE(saw_layout);

  // Overlay inherits field_layout from base and overrides tag_size_m.
  Write("overlay.toml", R"(
include = "base.toml"

[simulation.mujoco.vision]
tag_size_m = 0.2
)");
  const RobotConfig overlay_cfg =
      ParseRobotConfig((dir_ / "overlay.toml").string());
  ASSERT_TRUE(overlay_cfg.simulation.mujoco.has_value());
  ASSERT_TRUE(overlay_cfg.simulation.mujoco->vision.has_value());
  EXPECT_EQ(overlay_cfg.simulation.mujoco->vision->field_layout,
            expected_layout);
  EXPECT_DOUBLE_EQ(overlay_cfg.simulation.mujoco->vision->tag_size_m, 0.2);
  EXPECT_EQ(overlay_cfg.simulation.mujoco->vision->cameras,
            (std::vector<std::string>{"front_camera", "rear_camera"}));

  // Fail-closed validation cases.
  for (const std::string_view bad_vision : {
           "vision = 1\n",
           "[simulation.mujoco.vision]\n",  // missing field_layout
           "[simulation.mujoco.vision]\nfield_layout = \"\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"vision/tags.toml\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"/abs/tags.json\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"../tags.json\"\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/missing.json\"\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "unknown = 1\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "tag_size_m = 0.0\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "tag_size_m = -0.1\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "tag_size_m = nan\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "cameras = \"front_camera\"\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "cameras = [\"\"]\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "cameras = [\"Bad-Camera\"]\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "cameras = [\"sim\"]\n",
           "[simulation.mujoco.vision]\nfield_layout = "
           "\"vision/field_tags.json\"\n"
           "cameras = [\"front_camera\", \"front_camera\"]\n",
       }) {
    SCOPED_TRACE(bad_vision);
    Write("bad.toml",
          "[simulation.mujoco]\nrobot_model = \"models/robot.xml\"\n" +
              std::string(bad_vision) +
              "\n[subsystems.arm.motors.m]\ncan_id = 1\n");
    EXPECT_THROW(
        static_cast<void>(ParseRobotConfig((dir_ / "bad.toml").string())),
        std::invalid_argument);
  }
}

}  // namespace
}  // namespace talos::config
