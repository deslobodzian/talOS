// Disabled-only live PID/MotionMagic tuning tests for PhoenixBackend + Gateway
// (Protocol v14, REQ-SAFE-21, REQ-SAFE-49).

#include <gtest/gtest.h>

#include "PhoenixBackend.h"
#include "hardware/config.h"
#include "hardware/gateway.h"
#include "hardware/tuning.h"

namespace {

namespace hw = talos::hardware;

hw::Config TuningTestConfig() {
  hw::Config cfg;
  cfg.commissioned = true;
  cfg.period_us = 5000;
  cfg.command_timeout_us = 100000;
  cfg.status_hz = 200;

  hw::MotorConfig fx{};
  fx.id = 1;
  fx.name = "arm_fx";
  fx.can_id = 57;
  fx.controller = hw::ControllerKind::kTalonFX;
  fx.max_velocity_rps = 80.0;
  fx.slots[0].p = 1.0;
  cfg.motors.push_back(fx);

  hw::MotorConfig fxs{};
  fxs.id = 2;
  fxs.name = "wrist_fxs";
  fxs.can_id = 58;
  fxs.controller = hw::ControllerKind::kTalonFXS;
  fxs.motor_arrangement = hw::MotorArrangement::kMinionJst;
  fxs.max_velocity_rps = 60.0;
  fxs.slots[1].p = 0.5;
  cfg.motors.push_back(fxs);

  return cfg;
}

// REQ-SAFE-21, REQ-SAFE-49
TEST(PhoenixBackendTuning, AppliesSlotAndMotionMagicOnlyWhileDisabled) {
  const hw::Config cfg = TuningTestConfig();
  PhoenixBackend backend(/*simulation=*/true);
  hw::Gateway gateway{cfg, backend, /*boot_id=*/77};
  gateway.Tick(/*now_us=*/5000, /*driver_station_enabled=*/false);
  const uint64_t initial_config_id = gateway.snapshot().config_id;
  ASSERT_NE(initial_config_id, 0u);

  hw::MotorTuningRequest fx_req{};
  fx_req.config_id = initial_config_id;
  fx_req.boot_id = 77;
  fx_req.sequence = 1;
  fx_req.motor_id = 1;
  fx_req.slot = 0;
  fx_req.gains = {12.5, 0.25, 0.75, 0.3,
                  0.12, 0.02, 0.4,  hw::GravityType::kArmCosine};
  fx_req.cruise_velocity_rps = 45.0;
  fx_req.acceleration_rps2 = 90.0;
  fx_req.jerk_rps3 = 400.0;
  fx_req.motion_magic_expo_kv = 0.14;
  fx_req.motion_magic_expo_ka = 0.09;

  const hw::MotorTuningAck fx_ack = gateway.ApplyTuning(fx_req);
  EXPECT_EQ(fx_ack.status, hw::TuningAckStatus::kOk);
  EXPECT_EQ(fx_ack.sequence, 1u);
  EXPECT_EQ(fx_ack.motor_id, 1u);
  EXPECT_EQ(fx_ack.slot, 0u);
  EXPECT_NEAR(fx_ack.gains.p, 12.5, 1e-3);
  EXPECT_NEAR(fx_ack.gains.i, 0.25, 1e-3);
  EXPECT_NEAR(fx_ack.gains.d, 0.75, 1e-3);
  EXPECT_NEAR(fx_ack.gains.g, 0.4, 1e-3);
  EXPECT_EQ(fx_ack.gains.gravity_type, hw::GravityType::kArmCosine);
  EXPECT_NEAR(fx_ack.cruise_velocity_rps, 45.0, 1e-2);
  EXPECT_NEAR(fx_ack.acceleration_rps2, 90.0, 1e-2);
  EXPECT_NEAR(fx_ack.jerk_rps3, 400.0, 1e-1);
  // config_id is unchanged so running nodes never drop /hw/state.
  EXPECT_EQ(gateway.snapshot().config_id, initial_config_id);

  // TalonFXS tuning on slot 1 succeeds while disabled too.
  hw::MotorTuningRequest fxs_req = fx_req;
  fxs_req.sequence = 2;
  fxs_req.motor_id = 2;
  fxs_req.slot = 1;
  fxs_req.gains.p = 4.5;
  fxs_req.gains.gravity_type = hw::GravityType::kElevatorStatic;
  fxs_req.cruise_velocity_rps = 30.0;
  const hw::MotorTuningAck fxs_ack = gateway.ApplyTuning(fxs_req);
  EXPECT_EQ(fxs_ack.status, hw::TuningAckStatus::kOk);
  EXPECT_NEAR(fxs_ack.gains.p, 4.5, 1e-3);
  EXPECT_NEAR(fxs_ack.cruise_velocity_rps, 30.0, 1e-2);

  // Enabling refuses tuning (REQ-SAFE-21, REQ-SAFE-49).
  gateway.Tick(/*now_us=*/10000, /*driver_station_enabled=*/true);
  fx_req.sequence = 3;
  fx_req.gains.p = 99.0;
  const hw::MotorTuningAck enabled_ack = gateway.ApplyTuning(fx_req);
  EXPECT_EQ(enabled_ack.status, hw::TuningAckStatus::kRefusedEnabled);

  // Identical config push while enabled still succeeds without device traffic.
  EXPECT_TRUE(gateway.Reconfigure(cfg));
}

}  // namespace
