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

// REQ-SAFE-09, REQ-CONTRACT-03: ValidateMotorTuning must match Config::Validate
// (allow signed finite kS/kG; require > 0 for MotionMagic cruise/accel/expo).
TEST(HardwareTuning, ValidateMotorTuningMatchesConfigValidate) {
  Config cfg = MakeTuningConfig();
  const MotorConfig& motor = cfg.motors[0];

  auto make_req = [&](const MotorConfig& m) {
    MotorTuningRequest req{};
    req.motor_id = m.id;
    req.slot = 0;
    req.gains = m.slots[0];
    req.cruise_velocity_rps = m.cruise_velocity_rps;
    req.acceleration_rps2 = m.acceleration_rps2;
    req.jerk_rps3 = m.jerk_rps3;
    req.motion_magic_expo_kv = m.motion_magic_expo_kv;
    req.motion_magic_expo_ka = m.motion_magic_expo_ka;
    return req;
  };

  // Negative finite kS (e.g. over-sprung mechanism) is accepted by both.
  Config neg_ks_cfg = cfg;
  neg_ks_cfg.motors[0].slots[0].s = -0.35;
  EXPECT_TRUE(IsValid(neg_ks_cfg));
  EXPECT_TRUE(ValidateMotorTuning(motor, make_req(neg_ks_cfg.motors[0])));

  // Zero MotionMagic cruise, acceleration, expo_kv, expo_ka are all rejected
  // by both Validate(Config) and ValidateMotorTuning.
  for (auto mutate : {+[](MotorConfig& m) { m.cruise_velocity_rps = 0.0; },
                      +[](MotorConfig& m) { m.acceleration_rps2 = 0.0; },
                      +[](MotorConfig& m) { m.motion_magic_expo_kv = 0.0; },
                      +[](MotorConfig& m) { m.motion_magic_expo_ka = 0.0; }}) {
    Config bad_cfg = cfg;
    mutate(bad_cfg.motors[0]);
    EXPECT_FALSE(IsValid(bad_cfg));
    EXPECT_FALSE(ValidateMotorTuning(motor, make_req(bad_cfg.motors[0])));
  }

  // Zero jerk (unlimited) is accepted by both; negative jerk is rejected.
  Config zero_jerk_cfg = cfg;
  zero_jerk_cfg.motors[0].jerk_rps3 = 0.0;
  EXPECT_TRUE(IsValid(zero_jerk_cfg));
  EXPECT_TRUE(ValidateMotorTuning(motor, make_req(zero_jerk_cfg.motors[0])));

  Config neg_jerk_cfg = cfg;
  neg_jerk_cfg.motors[0].jerk_rps3 = -1.0;
  EXPECT_FALSE(IsValid(neg_jerk_cfg));
  EXPECT_FALSE(ValidateMotorTuning(motor, make_req(neg_jerk_cfg.motors[0])));
}

// REQ-RT-20, REQ-SAFE-49: BeginApplyTuning offloads to async Backend without
// blocking and keeps Tick/Accept/BeginReconfigure/Reconfigure/PollResets
// failing closed while tuning_pending() is true.
TEST(HardwareTuning, AsyncBeginApplyTuningFailsClosedWhilePending) {
  class AsyncTuningBackend final : public Backend {
   public:
    bool Configure(const Config&) override { return true; }
    std::vector<uint16_t> UnavailableDevices() const override {
      return unavailable;
    }
    bool Read(State& s) override {
      for (std::size_t i = 0; i < s.motor_count; ++i) {
        s.motors[i].valid = true;
        s.motors[i].position_age_us = 0;
        s.motors[i].velocity_age_us = 0;
      }
      s.health = {.valid = true, .battery_v = 12.0};
      return true;
    }
    bool Apply(std::span<const MotorRequest>) override { return true; }
    std::span<const uint16_t> ApplyFailedDevices() const override { return {}; }
    void Neutral() override { ++neutral; }
    bool PollDeviceResets(std::vector<uint16_t>& ids) override {
      ids = resets;
      resets.clear();
      return !ids.empty();
    }
    void BeginRestoreAfterReset(std::span<const uint16_t> ids) override {
      restoring_ids.assign(ids.begin(), ids.end());
    }
    bool BeginApplyMotorTuning(const MotorTuningRequest& req,
                               MotorTuningAck& /*out_ack*/) override {
      ++begin_calls;
      last_req = req;
      status = TuningStatus::kPending;
      return begin_ok;
    }
    TuningStatus PollApplyMotorTuning(MotorTuningAck& out_ack) override {
      if (status == TuningStatus::kDone) {
        out_ack.gains = last_req.gains;
        out_ack.cruise_velocity_rps = last_req.cruise_velocity_rps;
        out_ack.acceleration_rps2 = last_req.acceleration_rps2;
        out_ack.jerk_rps3 = last_req.jerk_rps3;
        out_ack.motion_magic_expo_kv = last_req.motion_magic_expo_kv;
        out_ack.motion_magic_expo_ka = last_req.motion_magic_expo_ka;
      }
      const auto current = status;
      if (current != TuningStatus::kPending) status = TuningStatus::kIdle;
      return current;
    }
    int begin_calls{0};
    int neutral{0};
    bool begin_ok{true};
    std::vector<uint16_t> resets;
    std::vector<uint16_t> unavailable;
    std::vector<uint16_t> restoring_ids;
    MotorTuningRequest last_req{};
    TuningStatus status{TuningStatus::kIdle};
  };

  const Config cfg = MakeTuningConfig();
  AsyncTuningBackend backend;
  Gateway gw{cfg, backend, /*boot_id=*/42};
  gw.Tick(/*now_us=*/5000, /*driver_station_enabled=*/false);
  const uint64_t config_id = gw.snapshot().config_id;

  MotorTuningRequest req{};
  req.config_id = config_id;
  req.boot_id = 42;
  req.sequence = 11;
  req.motor_id = 1;
  req.slot = 0;
  req.gains = {6.0, 0.1, 0.2, -0.1, 0.12, 0.01, 0.3, GravityType::kArmCosine};
  req.cruise_velocity_rps = 40.0;
  req.acceleration_rps2 = 80.0;

  MotorTuningAck immediate{};
  ASSERT_TRUE(gw.BeginApplyTuning(req, immediate));
  EXPECT_TRUE(gw.tuning_pending());
  EXPECT_EQ(backend.begin_calls, 1);
  EXPECT_FALSE(gw.TakeCompletedTuningAck().has_value());

  // Concurrent tuning request while pending fails closed with kBusyConfiguring.
  MotorTuningAck busy_ack{};
  EXPECT_FALSE(gw.BeginApplyTuning(req, busy_ack));
  EXPECT_EQ(busy_ack.status, TuningAckStatus::kBusyConfiguring);
  EXPECT_EQ(gw.ApplyTuning(req).status, TuningAckStatus::kBusyConfiguring);

  // Reconfigure, BeginReconfigure, and PollResets (restore) must fail closed
  // while tuning_pending_ is true; Tick keeps backend neutral even if DS
  // enables mid-tuning, and Accept refuses driving commands.
  EXPECT_FALSE(gw.Reconfigure(cfg));
  EXPECT_FALSE(gw.BeginReconfigure(cfg));
  backend.resets = {1};
  backend.unavailable = {1};
  const int neutral_before = backend.neutral;
  gw.Tick(/*now_us=*/10000, /*driver_station_enabled=*/true);
  EXPECT_TRUE(gw.tuning_pending());
  EXPECT_GT(backend.neutral, neutral_before);
  EXPECT_TRUE(backend.restoring_ids.empty());
  Command cmd{};
  cmd.config_id = gw.snapshot().config_id;
  cmd.boot_id = gw.snapshot().boot_id;
  cmd.epoch = gw.snapshot().epoch;
  cmd.observed_time_us = gw.snapshot().sample_time_us;
  cmd.count = gw.snapshot().motor_count;
  for (std::size_t i = 0; i < cmd.count; ++i) {
    cmd.motors[i] = {gw.snapshot().motors[i].id, Mode::kVelocity, 0, 1, 0};
  }
  EXPECT_FALSE(gw.Accept(cmd, 1, 10000));

  // Complete tuning -> TakeCompletedTuningAck yields kOk; subsequent tick
  // restores the previously queued reset now that tuning_pending_ cleared.
  backend.status = Backend::TuningStatus::kDone;
  gw.Tick(/*now_us=*/15000, /*driver_station_enabled=*/false);
  EXPECT_FALSE(gw.tuning_pending());
  const auto done_ack = gw.TakeCompletedTuningAck();
  ASSERT_TRUE(done_ack.has_value());
  EXPECT_EQ(done_ack->status, TuningAckStatus::kOk);
  EXPECT_EQ(done_ack->sequence, 11u);
  EXPECT_DOUBLE_EQ(done_ack->gains.p, 6.0);
  EXPECT_FALSE(gw.TakeCompletedTuningAck().has_value());
  EXPECT_FALSE(backend.restoring_ids.empty());

  // Async failure maps to kBackendFailed.
  gw.Tick(/*now_us=*/20000, /*driver_station_enabled=*/false);
  req.sequence = 12;
  ASSERT_TRUE(gw.BeginApplyTuning(req, immediate));
  EXPECT_TRUE(gw.tuning_pending());
  backend.status = Backend::TuningStatus::kFailed;
  gw.Tick(/*now_us=*/25000, /*driver_station_enabled=*/false);
  EXPECT_FALSE(gw.tuning_pending());
  const auto fail_ack = gw.TakeCompletedTuningAck();
  ASSERT_TRUE(fail_ack.has_value());
  EXPECT_EQ(fail_ack->status, TuningAckStatus::kBackendFailed);
  EXPECT_EQ(fail_ack->sequence, 12u);
}

}  // namespace
}  // namespace talos::hardware
