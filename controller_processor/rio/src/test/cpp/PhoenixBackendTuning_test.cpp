// Disabled-only live PID/MotionMagic tuning tests for PhoenixBackend + Gateway
// (Protocol v14, REQ-SAFE-21, REQ-SAFE-49).

#include <gtest/gtest.h>

#include <future>
#include <mutex>
#include <optional>

#include "PhoenixBackend.h"
#include "PhoenixBackend_test_support.h"
#include "PhoenixTestSupport.h"
#include "hardware/config.h"
#include "hardware/gateway.h"
#include "hardware/tuning.h"

namespace {

namespace hw = talos::hardware;
using talos::rio::testing::EnsureHal;
using talos::rio::testing::MakeFxsMotorConfig;
using talos::rio::testing::MakeMotorConfig;
using talos::rio::testing::RefreshTalonConfig;

hw::Config TuningTestConfig() {
  hw::Config cfg;
  cfg.commissioned = true;
  cfg.period_us = 5000;
  cfg.command_timeout_us = 100000;
  cfg.status_hz = 200;

  auto fx = MakeMotorConfig(1, "arm_fx", 57);
  fx.max_velocity_rps = 80.0;
  fx.slots[0].p = 1.0;
  cfg.motors.push_back(fx);

  auto fxs =
      MakeFxsMotorConfig(2, "wrist_fxs", 58, hw::MotorArrangement::kMinionJst);
  fxs.max_velocity_rps = 60.0;
  fxs.slots[1].p = 0.5;
  cfg.motors.push_back(fxs);

  return cfg;
}

// REQ-SAFE-21, REQ-SAFE-49
TEST(PhoenixBackendTuning, AppliesSlotAndMotionMagicOnlyWhileDisabled) {
  const hw::Config cfg = TuningTestConfig();
  PhoenixBackend backend(/*is_simulation=*/true);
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

class PhoenixBackendTuningAsync : public ::testing::Test {
 protected:
  static void MarkUnavailable(PhoenixBackend& backend, uint16_t id) {
    backend.unavailable_.push_back(id);
  }
  static void SetProLicensed(
      PhoenixBackend& backend,
      std::function<std::optional<bool>(std::size_t)> fn) {
    backend.pro_licensed_ = std::move(fn);
  }
  static void SetConfigurePending(PhoenixBackend& backend,
                                  std::future<bool> future) {
    backend.configure_ = std::move(future);
  }
  static void SetRestorePending(
      PhoenixBackend& backend,
      std::future<std::optional<std::vector<uint16_t>>> future) {
    backend.restore_ = std::move(future);
  }
  static auto& Motor(PhoenixBackend& backend, std::size_t i) {
    return *backend.motors_[i];
  }
  static void WaitTuningWorkerFinished(PhoenixBackend& backend) {
    std::unique_lock lock{backend.tuning_mutex_};
    backend.tuning_cv_.wait(lock, [&] {
      return backend.tuning_state_ != hw::Backend::TuningStatus::kPending;
    });
  }
};

// REQ-RT-20, REQ-SAFE-49: Async BeginApplyMotorTuning / PollApplyMotorTuning
// executes off-loop, rejects blocked (unavailable or unlicensed) motors fail-
// closed without partial writes, and rejects concurrent configure/restore.
TEST_F(PhoenixBackendTuningAsync, AsyncOffloadBlockedAndConcurrencyGuards) {
  EnsureHal();
  hw::Config cfg = TuningTestConfig();
  cfg.motors[0].foc = true;  // Require Pro licence so pro_licensed_ runs.

  PhoenixBackend backend(/*is_simulation=*/true);
  SetProLicensed(backend,
                 [](std::size_t) { return std::optional<bool>{true}; });
  hw::Gateway gateway{cfg, backend, /*boot_id=*/88};
  gateway.Tick(/*now_us=*/5000, /*driver_station_enabled=*/false);
  const uint64_t config_id = gateway.snapshot().config_id;

  // 1. Async Gateway::BeginApplyTuning completes via Tick() off-loop.
  hw::MotorTuningRequest req{};
  req.config_id = config_id;
  req.boot_id = 88;
  req.sequence = 10;
  req.motor_id = 1;
  req.slot = 0;
  req.gains = {9.5,  0.1,  0.2, -0.25,
               0.12, 0.01, 0.3, hw::GravityType::kArmCosine};
  req.cruise_velocity_rps = 35.0;
  req.acceleration_rps2 = 70.0;
  req.jerk_rps3 = 0.0;

  hw::MotorTuningAck immediate{};
  ASSERT_TRUE(gateway.BeginApplyTuning(req, immediate));
  if (gateway.tuning_pending()) {
    WaitTuningWorkerFinished(backend);
    gateway.Tick(/*now_us=*/10'000, /*driver_station_enabled=*/false);
  }
  EXPECT_FALSE(gateway.tuning_pending());
  const auto ack = gateway.TakeCompletedTuningAck();
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, hw::TuningAckStatus::kOk);
  EXPECT_NEAR(ack->gains.p, 9.5, 1e-3);
  EXPECT_NEAR(ack->gains.s, -0.25, 1e-3);
  EXPECT_NEAR(ack->cruise_velocity_rps, 35.0, 1e-2);

  // 2. Unavailable motor is rejected fail-closed with no partial slot writes.
  MarkUnavailable(backend, 1);
  hw::MotorTuningRequest blocked_req = req;
  blocked_req.sequence = 11;
  blocked_req.gains.p = 77.0;
  ASSERT_TRUE(backend.BeginApplyMotorTuning(blocked_req, immediate));
  WaitTuningWorkerFinished(backend);
  hw::MotorTuningAck blocked_ack{};
  EXPECT_EQ(backend.PollApplyMotorTuning(blocked_ack),
            hw::Backend::TuningStatus::kFailed);
  EXPECT_EQ(blocked_ack.status, hw::TuningAckStatus::kBackendFailed);
  ctre::phoenix6::configs::TalonFXConfiguration applied;
  ASSERT_TRUE(RefreshTalonConfig(Motor(backend, 0), applied));
  EXPECT_NEAR(applied.Slot0.kP, 9.5, 1e-3);

  // 3. Unlicensed motor (IsMotorBlocked via foc_unlicensed_) is also rejected.
  PhoenixBackend unlicensed_backend(/*is_simulation=*/true);
  SetProLicensed(unlicensed_backend,
                 [](std::size_t) { return std::optional<bool>{false}; });
  ASSERT_TRUE(unlicensed_backend.Configure(cfg));
  hw::MotorTuningAck unlicensed_ack{};
  EXPECT_FALSE(
      unlicensed_backend.ApplyMotorTuning(blocked_req, unlicensed_ack));
  EXPECT_EQ(unlicensed_ack.status, hw::TuningAckStatus::kBackendFailed);

  // 4. Concurrent tuning during active configure or restore fails closed with
  // kBusyConfiguring without touching devices.
  {
    std::promise<bool> cfg_promise;
    SetConfigurePending(unlicensed_backend, cfg_promise.get_future());
    hw::MotorTuningAck busy_ack{};
    EXPECT_FALSE(unlicensed_backend.BeginApplyMotorTuning(req, busy_ack));
    EXPECT_EQ(busy_ack.status, hw::TuningAckStatus::kBusyConfiguring);
    cfg_promise.set_value(true);
  }
  {
    std::promise<std::optional<std::vector<uint16_t>>> restore_promise;
    SetRestorePending(unlicensed_backend, restore_promise.get_future());
    hw::MotorTuningAck busy_ack{};
    EXPECT_FALSE(unlicensed_backend.BeginApplyMotorTuning(req, busy_ack));
    EXPECT_EQ(busy_ack.status, hw::TuningAckStatus::kBusyConfiguring);
    restore_promise.set_value(std::vector<uint16_t>{});
  }
}
