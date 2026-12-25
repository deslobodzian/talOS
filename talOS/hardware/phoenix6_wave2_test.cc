// Wave 2 CTRE Phoenix 6 expansion tests: TalonFXS, Fused/SyncCANcoder,
// closed-loop TorqueCurrentFOC & MotionMagicExpo, Pigeon2 pitch/roll, CANrange,
// CANdle, and raised hardware caps/ceilings.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/hardware/sim_physics.h"

namespace talos::hardware {
namespace {

MotorConfig BaseMotor(uint16_t id, const char* name, int can_id) {
  MotorConfig m;
  m.id = id;
  m.name = name;
  m.can_id = can_id;
  return m;
}

// REQ-CONTRACT-02, REQ-SAFE-43
TEST(Phoenix6Wave2, TalonFxsValidationAndRefusalOfFocAndTorqueCurrent) {
  Config c;
  auto m = BaseMotor(1, "intake", 10);
  m.controller = ControllerKind::kTalonFXS;
  m.motor_arrangement = MotorArrangement::kMinionJst;
  c.motors.push_back(m);
  EXPECT_NO_THROW(Validate(c));

  // TalonFXS requires a motor arrangement other than kNone.
  c.motors[0].motor_arrangement = MotorArrangement::kNone;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c.motors[0].motor_arrangement = MotorArrangement::kNeoJst;
  EXPECT_NO_THROW(Validate(c));

  // TalonFXS refuses foc and max_torque_current_a.
  c.motors[0].foc = true;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c.motors[0].foc = false;
  c.motors[0].max_torque_current_a = 20.0;
  EXPECT_THROW(Validate(c), std::invalid_argument);

  // Defense in depth: TorqueCurrentAllowed rejects TalonFXS even if forced.
  MotorConfig forced_fxs = m;
  forced_fxs.foc = true;
  forced_fxs.max_torque_current_a = 40.0;
  EXPECT_FALSE(TorqueCurrentAllowed(
      forced_fxs, MotorRequest{1, Mode::kTorqueCurrent, 0, 10.0, 0.0}));
  EXPECT_FALSE(TorqueCurrentAllowed(
      forced_fxs, MotorRequest{1, Mode::kVelocityTorqueCurrent, 0, 10.0, 1.0}));

  // TalonFX refuses a non-kNone motor arrangement.
  c.motors[0] = BaseMotor(1, "drive", 10);
  c.motors[0].motor_arrangement = MotorArrangement::kMinionJst;
  EXPECT_THROW(Validate(c), std::invalid_argument);
}

// REQ-CONTRACT-02, REQ-DEV-47
TEST(Phoenix6Wave2, FusedAndSyncCANcoderValidationAndIsolation) {
  for (const Feedback fb :
       {Feedback::kFusedCANcoder, Feedback::kSyncCANcoder}) {
    EXPECT_TRUE(UsesCANcoder(fb));
    EXPECT_TRUE(FeedbackNeedsPro(fb));
    Config c;
    c.commissioned = true;
    SensorConfig enc{1, "steer_enc", SensorKind::kCANcoder, 20, "can_s2"};
    enc.offset_rot = 0.25;
    c.sensors.push_back(enc);
    auto m = BaseMotor(2, "steer", 21);
    m.feedback = fb;
    m.feedback_sensor_id = 1;
    m.rotor_to_sensor_ratio = 12.8;
    m.sensor_to_mechanism_ratio = 1.0;
    c.motors.push_back(m);
    ASSERT_NO_THROW(Validate(c));

    sim::PhysicsSimBackend backend;
    Gateway gw{c, backend, 42};
    gw.Tick(1000, true);
    const State s0 = gw.snapshot();
    EXPECT_TRUE(s0.motors[0].valid);
    EXPECT_NEAR(s0.motors[0].position_rot, 0.25, 1e-6);

    // Losing the CANcoder isolates its Fused/Sync motor just like Remote.
    backend.SetSensorConnected(1, false);
    gw.Tick(6000, true);
    EXPECT_FALSE(MotorFeedbackValid(c.motors, gw.snapshot(), 0));
  }
  EXPECT_TRUE(UsesCANcoder(Feedback::kRemoteCANcoder));
  EXPECT_FALSE(FeedbackNeedsPro(Feedback::kRemoteCANcoder));
  EXPECT_FALSE(UsesCANcoder(Feedback::kRotor));
}

// REQ-SAFE-43, REQ-DEV-47
TEST(Phoenix6Wave2, ClosedLoopTorqueCurrentAndExpoGatingAndPhysics) {
  Config c;
  c.commissioned = true;
  auto m = BaseMotor(1, "flywheel", 1);
  m.foc = true;
  m.max_torque_current_a = 60.0;
  m.stator_limit_a = 120.0;
  m.max_velocity_rps = 120.0;
  m.cruise_velocity_rps = 40.0;
  m.acceleration_rps2 = 80.0;
  m.motion_magic_expo_kv = 0.12;
  m.motion_magic_expo_ka = 0.08;
  // Slot 0: voltage gains (V/rot, V/rps); Slot 1: torque-current gains (A/rot).
  m.slots[0].p = 6.0;
  m.slots[0].d = 0.2;
  m.slots[0].v = 0.12;
  m.slots[1].p = 15.0;
  m.slots[1].d = 2.0;
  m.slots[1].v = 0.5;
  c.motors.push_back(m);
  ASSERT_NO_THROW(Validate(c));

  sim::PhysicsSimBackend backend;
  Gateway gw{c, backend, 7};
  gw.Tick(5000, true);

  auto make_cmd = [&](Mode mode, uint8_t slot, double demand, double ff) {
    const State s = gw.snapshot();
    Command cmd{};
    cmd.config_id = s.config_id;
    cmd.boot_id = s.boot_id;
    cmd.epoch = s.epoch;
    cmd.observed_time_us = s.sample_time_us;
    cmd.count = 1;
    cmd.motors[0] = {1, mode, slot, demand, ff};
    return cmd;
  };

  // Closed-loop torque-current velocity: feedforward > max_torque_current_a
  // neutralizes the motor; within bounds drives it smoothly to speed.
  uint64_t seq = 0;
  ASSERT_TRUE(gw.Accept(make_cmd(Mode::kVelocityTorqueCurrent, 1, 20.0, 61.0),
                        ++seq, 5000));
  EXPECT_EQ(gw.snapshot().counters.neutralized_motor_count, 1u);

  uint64_t t_us = 10000;
  for (int step = 0; step < 60; ++step) {
    gw.Tick(t_us, true);
    ASSERT_TRUE(gw.Accept(make_cmd(Mode::kVelocityTorqueCurrent, 1, 20.0, 2.0),
                          ++seq, t_us));
    t_us += 5000;
  }
  gw.Tick(t_us, true);
  EXPECT_GT(gw.snapshot().motors[0].velocity_rps, 15.0);

  // MotionMagicExpo (voltage slot 0) settles accurately onto 2.0 rot.
  for (int step = 0; step < 160; ++step) {
    gw.Tick(t_us, true);
    ASSERT_TRUE(
        gw.Accept(make_cmd(Mode::kMotionMagicExpo, 0, 2.0, 0.0), ++seq, t_us));
    t_us += 5000;
  }
  gw.Tick(t_us, true);
  EXPECT_NEAR(gw.snapshot().motors[0].position_rot, 2.0, 0.02);

  // MotionMagicExpoTorqueCurrent (current slot 1) settles accurately onto 4.0.
  for (int step = 0; step < 250; ++step) {
    gw.Tick(t_us, true);
    ASSERT_TRUE(
        gw.Accept(make_cmd(Mode::kMotionMagicExpoTorqueCurrent, 1, 4.0, 0.0),
                  ++seq, t_us));
    t_us += 5000;
  }
  gw.Tick(t_us, true);
  EXPECT_NEAR(gw.snapshot().motors[0].position_rot, 4.0, 0.02);
}

// REQ-CONTRACT-03, REQ-DEV-47
TEST(Phoenix6Wave2, PigeonPitchRollAndCanRangeRoundTripAndSim) {
  Config c;
  c.commissioned = true;
  SensorConfig gyro{1, "imu", SensorKind::kPigeon2, 10, "can_s2"};
  gyro.mount_pitch_rot = 0.05;
  gyro.mount_roll_rot = -0.025;
  c.sensors.push_back(gyro);

  SensorConfig range{2, "intake_range", SensorKind::kCANrange, 11, "can_s2"};
  range.proximity_threshold_m = 0.35;
  range.proximity_hysteresis_m = 0.02;
  range.min_signal_strength = 3000.0;
  range.fov_center_x_deg = 2.0;
  range.fov_center_y_deg = -1.5;
  range.fov_range_x_deg = 20.0;
  range.fov_range_y_deg = 18.0;
  c.sensors.push_back(range);
  ASSERT_NO_THROW(Validate(c));

  // Invalid Pigeon2 pitch/roll and CANrange bounds are refused.
  Config bad = c;
  bad.sensors[0].mount_pitch_rot = 0.5;
  EXPECT_THROW(Validate(bad), std::invalid_argument);
  bad = c;
  bad.sensors[1].fov_range_x_deg = 28.0;
  EXPECT_THROW(Validate(bad), std::invalid_argument);
  bad = c;
  bad.sensors[1].proximity_threshold_m = 0.0;
  EXPECT_THROW(Validate(bad), std::invalid_argument);

  // PhysicsSimBackend reports Pigeon2 pitch/roll + mount pose and CANrange.
  sim::PhysicsSimBackend backend;
  Gateway gw{c, backend, 99};
  backend.SetGyroAttitude(0.1, -0.05);
  backend.SetCanRange(2, 0.25, true, 4500.0, 0.005);
  gw.Tick(5000, true);
  const State s = gw.snapshot();
  EXPECT_NEAR(s.sensors[0].pitch_rot, 0.15, 1e-6);
  EXPECT_NEAR(s.sensors[0].roll_rot, -0.075, 1e-6);
  EXPECT_FALSE(s.sensors[0].detected);
  EXPECT_NEAR(s.sensors[1].position_rot, 0.25, 1e-6);
  EXPECT_NEAR(s.sensors[1].velocity_rps, 4500.0, 1e-3);
  EXPECT_NEAR(s.sensors[1].pitch_rot, 0.005, 1e-6);
  EXPECT_TRUE(s.sensors[1].detected);

  // Wire round-trip preserves sensor pitch/roll/detected, and huge doubles
  // overflowing f32 sanitize safely via ReplaceNonFinite.
  std::array<uint8_t, kMaxStateSize> buf{};
  const std::size_t n = Encode(s, buf);
  ASSERT_GT(n, 0u);
  State decoded{};
  ASSERT_TRUE(Decode(std::span{buf}.first(n), decoded));
  EXPECT_TRUE(decoded.sensors[1].detected);
  EXPECT_NEAR(decoded.sensors[0].pitch_rot, 0.15, 1e-5);
  EXPECT_NEAR(decoded.sensors[0].roll_rot, -0.075, 1e-5);

  State nonfinite = s;
  nonfinite.sensors[0].pitch_rot = 1e300;
  ReplaceNonFinite(nonfinite);
  EXPECT_FALSE(nonfinite.sensors[0].valid);
  EXPECT_EQ(nonfinite.sensors[0].pitch_rot, 0.0);
  EXPECT_FALSE(nonfinite.sensors[0].detected);
}

// REQ-SAFE-03, REQ-CONTRACT-03
TEST(Phoenix6Wave2, CandleValidationWireCodecAndFailClosedNeutral) {
  Config c;
  c.commissioned = true;
  LedConfig led{1, "status", 30, "can_s2", LedStripType::kGrb, 0.75, 24};
  c.leds.push_back(led);
  ASSERT_NO_THROW(Validate(c));

  // Duplicate CAN ID on another CANdle on the same bus is refused, while a
  // motor on the same numeric ID is valid (distinct FRC CAN device types).
  Config dup = c;
  dup.leds.push_back(
      LedConfig{2, "other", 30, "can_s2", LedStripType::kGrb, 0.5, 8});
  EXPECT_THROW(Validate(dup), std::invalid_argument);
  Config coexists = c;
  coexists.motors.push_back(BaseMotor(2, "m", 30));
  EXPECT_NO_THROW(Validate(coexists));

  // Brightness outside [0, 1] is refused.
  Config bad = c;
  bad.leds[0].brightness = 1.1;
  EXPECT_THROW(Validate(bad), std::invalid_argument);

  sim::PhysicsSimBackend backend;
  Gateway gw{c, backend, 123};
  gw.Tick(5000, true);
  const State s = gw.snapshot();
  EXPECT_EQ(s.led_count, 1u);
  EXPECT_TRUE(s.leds[0].valid);

  Command cmd{};
  cmd.config_id = s.config_id;
  cmd.boot_id = s.boot_id;
  cmd.epoch = s.epoch;
  cmd.observed_time_us = s.sample_time_us;
  cmd.led_count = 1;
  cmd.leds[0] = {1, LedMode::kSolid, 0, 255, 128, 0, 0, 32, 0.0f, 255};
  EXPECT_FALSE(CommandDrivesNothing(cmd));
  ASSERT_TRUE(gw.Accept(cmd, 1, 5000));
  EXPECT_EQ(backend.GetLed(1).mode, LedMode::kSolid);
  EXPECT_EQ(backend.GetLed(1).g, 255u);

  // Out-of-bounds strip index or non-positive animation rate is rejected.
  Command bad_cmd = cmd;
  bad_cmd.leds[0].start_index =
      32;  // 8 onboard + 24 external = 32 max index 31
  EXPECT_FALSE(gw.Accept(bad_cmd, 2, 5000));
  bad_cmd = cmd;
  bad_cmd.leds[0].mode = LedMode::kStrobe;
  bad_cmd.leds[0].rate_hz = 0.0f;
  EXPECT_FALSE(gw.Accept(bad_cmd, 3, 5000));

  // Disable immediately neutralizes CANdle back to kOff.
  gw.Tick(10000, false);
  EXPECT_EQ(backend.GetLed(1).mode, LedMode::kOff);

  // Wire round-trip canonicalizes kOff and kSolid rate_hz.
  Command wire_cmd = cmd;
  wire_cmd.leds[0] = {1, LedMode::kOff, 99, 88, 77, 66, 5, 4, 3.0f, 200};
  std::array<uint8_t, kMaxCommandSize> bytes{};
  const std::size_t encoded = Encode(wire_cmd, bytes);
  ASSERT_GT(encoded, 0u);
  Command decoded{};
  ASSERT_TRUE(Decode(std::span{bytes}.first(encoded), decoded));
  EXPECT_EQ(decoded.leds[0], LedRequest{.id = 1});
}

// REQ-CONTRACT-03
TEST(Phoenix6Wave2, WireStatePreservesDoubleVelocityAnd24BitAges) {
  State s{};
  s.motor_count = 1;
  s.motors[0].id = 1;
  s.motors[0].valid = true;
  s.motors[0].velocity_rps = 0.3;  // Not exact in binary32.
  s.motors[0].position_age_us = 0xFFFFFEu;
  s.motors[0].velocity_age_us = std::numeric_limits<uint32_t>::max();
  s.encoder_count = 1;
  s.encoders[0].id = 2;
  s.encoders[0].valid = true;
  s.encoders[0].velocity_rps = 0.6;    // Not exact in binary32.
  s.encoders[0].age_us = 0x02000000u;  // Saturates to max finite 24-bit age.

  std::array<uint8_t, kMaxStateSize> bytes{};
  const std::size_t size = Encode(s, bytes);
  ASSERT_GT(size, 0u);
  State decoded{};
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_DOUBLE_EQ(decoded.motors[0].velocity_rps, 0.3);
  EXPECT_EQ(decoded.motors[0].position_age_us, 0xFFFFFEu);
  EXPECT_EQ(decoded.motors[0].velocity_age_us,
            std::numeric_limits<uint32_t>::max());
  EXPECT_DOUBLE_EQ(decoded.encoders[0].velocity_rps, 0.6);
  EXPECT_EQ(decoded.encoders[0].age_us, 0xFFFFFEu);
}

// REQ-DEV-47
TEST(Phoenix6Wave2, NewMotorModelsHaveDistinctFiniteSpecs) {
  for (const MotorType t : {MotorType::kMinion, MotorType::kNeo,
                            MotorType::kNeo550, MotorType::kVortex}) {
    const sim::MotorModel model = sim::MotorModelFor(t);
    EXPECT_GT(model.free_speed_rps_at_12v, 50.0);
    EXPECT_GT(model.stall_current_a_at_12v, 50.0);
    EXPECT_GT(model.stall_torque_nm_at_12v, 0.5);
    EXPECT_GT(model.resistance_ohm(), 0.0);
  }
}

}  // namespace
}  // namespace talos::hardware
