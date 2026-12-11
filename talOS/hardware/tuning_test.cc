// Disabled-only motor PID/MotionMagic wire codec, Gateway::ApplyTuning, and
// PhysicsSimBackend tuning tests (Protocol v14, REQ-SAFE-21, REQ-SAFE-49).

#include "talOS/hardware/tuning.h"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <span>

#include "talOS/hardware/config.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/sim_physics.h"

namespace talos::hardware {
namespace {

Config MakeTuningConfig() {
  Config c;
  c.commissioned = true;
  c.period_us = 5000;
  c.command_timeout_us = 100000;
  c.status_hz = 200;

  MotorConfig m{};
  m.id = 1;
  m.name = "elevator";
  m.can_id = 10;
  m.max_velocity_rps = 80.0;
  m.slots[0].p = 2.0;
  c.motors.push_back(m);

  MotorConfig follower{};
  follower.id = 2;
  follower.name = "elevator_follower";
  follower.can_id = 11;
  follower.master_id = 1;
  c.motors.push_back(follower);

  return c;
}

// REQ-CONTRACT-03, REQ-SAFE-49
TEST(HardwareTuning, CodecRoundTripsAndRejectsNonFiniteOrOutOfRange) {
  MotorTuningRequest req{};
  req.config_id = 0x1122334455667788ull;
  req.boot_id = 99;
  req.sequence = 7;
  req.motor_id = 1;
  req.slot = 2;
  req.gains = {10.5, 0.1, 0.2, 0.3, 0.4, 0.05, 0.6, GravityType::kArmCosine};
  req.cruise_velocity_rps = 30.0;
  req.acceleration_rps2 = 60.0;
  req.jerk_rps3 = 120.0;
  req.motion_magic_expo_kv = 0.15;
  req.motion_magic_expo_ka = 0.08;

  std::array<uint8_t, kMotorTuningRequestSize> bytes{};
  ASSERT_EQ(Encode(req, bytes), kMotorTuningRequestSize);
  MotorTuningRequest decoded{};
  ASSERT_TRUE(Decode(bytes, decoded));
  EXPECT_EQ(decoded, req);

  // Truncated / non-finite / bad slot rejected.
  EXPECT_FALSE(
      Decode(std::span{bytes}.first(kMotorTuningRequestSize - 1), decoded));
  MotorTuningRequest bad = req;
  bad.slot = 3;
  EXPECT_EQ(Encode(bad, bytes), 0u);
  bad = req;
  bad.gains.p = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(Encode(bad, bytes), 0u);

  MotorTuningAck ack{};
  ack.config_id = req.config_id;
  ack.boot_id = req.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  ack.status = TuningAckStatus::kRefusedEnabled;
  ack.gains = req.gains;
  std::array<uint8_t, kMotorTuningAckSize> ack_bytes{};
  ASSERT_EQ(Encode(ack, ack_bytes), kMotorTuningAckSize);
  MotorTuningAck decoded_ack{};
  ASSERT_TRUE(Decode(ack_bytes, decoded_ack));
  EXPECT_EQ(decoded_ack, ack);
}

// REQ-SAFE-21, REQ-SAFE-49
TEST(HardwareTuning, GatewayAppliesDisabledOnlyAndPreservesConfigId) {
  const Config cfg = MakeTuningConfig();
  sim::PhysicsSimBackend backend;
  Gateway gw{cfg, backend, /*boot_id=*/42};
  gw.Tick(/*now_us=*/5000, /*driver_station_enabled=*/false);
  const uint64_t config_id = gw.snapshot().config_id;

  MotorTuningRequest req{};
  req.config_id = config_id;
  req.boot_id = 42;
  req.sequence = 1;
  req.motor_id = 1;
  req.slot = 0;
  req.gains = {18.0, 0.0, 0.5,  0.2,
               0.12, 0.0, 0.35, GravityType::kElevatorStatic};
  req.cruise_velocity_rps = 50.0;
  req.acceleration_rps2 = 100.0;
  req.jerk_rps3 = 0.0;

  const MotorTuningAck ok_ack = gw.ApplyTuning(req);
  EXPECT_EQ(ok_ack.status, TuningAckStatus::kOk);
  EXPECT_DOUBLE_EQ(ok_ack.gains.p, 18.0);
  EXPECT_DOUBLE_EQ(ok_ack.cruise_velocity_rps, 50.0);
  EXPECT_EQ(gw.snapshot().config_id, config_id);

  // Follower, unknown motor, negative gain, over-max velocity, bad identity all
  // fail closed.
  MotorTuningRequest bad = req;
  bad.motor_id = 2;  // follower
  EXPECT_EQ(gw.ApplyTuning(bad).status, TuningAckStatus::kInvalidValue);
  bad = req;
  bad.motor_id = 99;
  EXPECT_EQ(gw.ApplyTuning(bad).status, TuningAckStatus::kUnknownMotor);
  bad = req;
  bad.gains.p = -1.0;
  EXPECT_EQ(gw.ApplyTuning(bad).status, TuningAckStatus::kInvalidValue);
  bad = req;
  bad.cruise_velocity_rps = 100.0;  // exceeds max_velocity_rps = 80
  EXPECT_EQ(gw.ApplyTuning(bad).status, TuningAckStatus::kInvalidValue);
  bad = req;
  bad.boot_id = 999;
  EXPECT_EQ(gw.ApplyTuning(bad).status, TuningAckStatus::kRefusedIdentity);

  // Enabling blocks tuning, while identical Reconfigure still passes.
  gw.Tick(/*now_us=*/10000, /*driver_station_enabled=*/true);
  EXPECT_EQ(gw.ApplyTuning(req).status, TuningAckStatus::kRefusedEnabled);
  EXPECT_TRUE(gw.Reconfigure(cfg));
}

}  // namespace
}  // namespace talos::hardware
