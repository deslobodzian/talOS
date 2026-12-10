// Wave 2 CTRE Phoenix 6 TOML configuration parser tests: TalonFXS,
// Fused/SyncCANcoder, MotionMagicExpo kV/kA, Pigeon2 mount pitch/roll,
// CANrange, CANdle LEDs, and raised motor ceilings/caps.

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/config.h"

namespace talos::config {
namespace {

// REQ-CONTRACT-17
TEST(Phoenix6ConfigTest, ParsesTalonFxsFusedSyncCANcoderExpoAndNewMotorTypes) {
  const std::string toml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.arm.sensors.arm_enc]
type = "CANcoder"
can_id = 1

[subsystems.arm.sensors.wrist_enc]
type = "CANcoder"
can_id = 5

[subsystems.arm.motors.shoulder]
type = "TalonFX"
can_id = 2
feedback = "FusedCANcoder"
feedback_sensor = "arm_enc"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.25
forward_limit_rot = 0.25
supply_limit_a = 80.0
stator_limit_a = 160.0
max_velocity_rps = 130.0
motion_magic_expo_kv = 0.15
motion_magic_expo_ka = 0.08
foc = true
max_torque_current_a = 100.0

[subsystems.arm.motors.wrist]
type = "TalonFXS"
motor_arrangement = "minion_jst"
can_id = 3
feedback = "SyncCANcoder"
feedback_sensor = "wrist_enc"
position_frame = "absolute"

[subsystems.arm.motors.roller]
type = "TalonFXS"
motor_arrangement = "neo550_jst"
can_id = 4
)";
  const RobotConfig cfg = ParseRobotConfigString(toml);
  ASSERT_EQ(cfg.hardware.motors.size(), 3u);
  // Sorted alphabetically by device name: roller, shoulder, wrist.
  EXPECT_EQ(cfg.hardware.motors[0].name, "roller");
  EXPECT_EQ(cfg.hardware.motors[0].controller,
            hardware::ControllerKind::kTalonFXS);
  EXPECT_EQ(cfg.hardware.motors[0].motor_arrangement,
            hardware::MotorArrangement::kNeo550Jst);
  EXPECT_EQ(cfg.hardware.motors[0].motor_type.value,
            hardware::MotorType::kNeo550);

  EXPECT_EQ(cfg.hardware.motors[1].name, "shoulder");
  EXPECT_EQ(cfg.hardware.motors[1].controller,
            hardware::ControllerKind::kTalonFX);
  EXPECT_EQ(cfg.hardware.motors[1].feedback,
            hardware::Feedback::kFusedCANcoder);
  EXPECT_DOUBLE_EQ(cfg.hardware.motors[1].motion_magic_expo_kv, 0.15);
  EXPECT_DOUBLE_EQ(cfg.hardware.motors[1].motion_magic_expo_ka, 0.08);
  EXPECT_DOUBLE_EQ(cfg.hardware.motors[1].stator_limit_a, 160.0);

  EXPECT_EQ(cfg.hardware.motors[2].name, "wrist");
  EXPECT_EQ(cfg.hardware.motors[2].feedback, hardware::Feedback::kSyncCANcoder);
  EXPECT_EQ(cfg.hardware.motors[2].motor_type.value,
            hardware::MotorType::kMinion);
}

// REQ-CONTRACT-17
TEST(Phoenix6ConfigTest, RefusesInvalidTalonFxsKeysAndFoc) {
  // Missing motor_arrangement on TalonFXS.
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.intake.motors.m]
type = "TalonFXS"
can_id = 1
)"),
               std::invalid_argument);
  // motor_arrangement on TalonFX.
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.intake.motors.m]
type = "TalonFX"
motor_arrangement = "minion_jst"
can_id = 1
)"),
               std::invalid_argument);
  // foc = true on TalonFXS.
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.intake.motors.m]
type = "TalonFXS"
motor_arrangement = "neo_jst"
can_id = 1
foc = true
)"),
               std::invalid_argument);
}

// REQ-CONTRACT-17
TEST(Phoenix6ConfigTest, ParsesPigeonMountPitchRollCanRangeAndRefusesMismatch) {
  const std::string toml = R"(
[subsystems.vision.sensors.imu]
type = "Pigeon2"
can_id = 1
offset_rot = 0.25
mount_pitch_rot = 0.02
mount_roll_rot = -0.03

[subsystems.vision.sensors.beam]
type = "CANrange"
can_id = 2
proximity_threshold_m = 0.30
proximity_hysteresis_m = 0.02
min_signal_strength = 3000.0
fov_center_x_deg = 1.5
fov_center_y_deg = -1.5
fov_range_x_deg = 22.0
fov_range_y_deg = 20.0
)";
  const RobotConfig cfg = ParseRobotConfigString(toml);
  ASSERT_EQ(cfg.hardware.sensors.size(), 2u);
  EXPECT_EQ(cfg.hardware.sensors[0].name, "beam");
  EXPECT_EQ(cfg.hardware.sensors[0].kind, hardware::SensorKind::kCANrange);
  EXPECT_DOUBLE_EQ(cfg.hardware.sensors[0].proximity_threshold_m, 0.30);
  EXPECT_DOUBLE_EQ(cfg.hardware.sensors[0].fov_range_x_deg, 22.0);
  EXPECT_EQ(cfg.hardware.sensors[1].name, "imu");
  EXPECT_DOUBLE_EQ(cfg.hardware.sensors[1].mount_pitch_rot, 0.02);
  EXPECT_DOUBLE_EQ(cfg.hardware.sensors[1].mount_roll_rot, -0.03);

  // CANcoder refuses Pigeon2/CANrange keys; CANrange refuses inverted/offset.
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.s.sensors.e]
type = "CANcoder"
can_id = 1
mount_pitch_rot = 0.01
)"),
               std::invalid_argument);
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.s.sensors.r]
type = "CANrange"
can_id = 1
inverted = true
)"),
               std::invalid_argument);
}

// REQ-CONTRACT-17, REQ-SAFE-03
TEST(Phoenix6ConfigTest, ParsesCandleLedsAsActuatorsAndRefusesSingularKey) {
  const std::string toml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.lights]
period_us = 20000

[subsystems.lights.leds.strip]
type = "CANdle"
can_id = 40
strip_type = "RGBW"
brightness = 0.6
led_count = 48
)";
  const RobotConfig cfg = ParseRobotConfigString(toml);
  ASSERT_EQ(cfg.hardware.leds.size(), 1u);
  EXPECT_EQ(cfg.hardware.leds[0].strip_type, hardware::LedStripType::kRgbw);
  EXPECT_DOUBLE_EQ(cfg.hardware.leds[0].brightness, 0.6);
  EXPECT_EQ(cfg.hardware.leds[0].led_count, 48u);
  const hardware::Devices* devs = cfg.GetDevices("lights");
  ASSERT_NE(devs, nullptr);
  EXPECT_TRUE(devs->owns_actuators());
  EXPECT_EQ(devs->leds.size(), 1u);

  // Actuator-owning LED subsystem obeys the period_us <= command_timeout_us / 4
  // rule.
  EXPECT_THROW(ParseRobotConfigString(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.lights]
period_us = 30000
[subsystems.lights.leds.strip]
can_id = 40
)"),
               std::invalid_argument);

  // Singular [subsystems.lights.led] is refused with a suggestion.
  EXPECT_THROW(ParseRobotConfigString(R"(
[subsystems.lights.led.strip]
can_id = 40
)"),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::config
