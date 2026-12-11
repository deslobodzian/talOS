// Wave 2 C ABI v46 tests: new motor modes, Pigeon2 pitch/roll, CANrange,
// CANdle, SimHardware hooks, error boundaries, and zero-allocation RT ticks.

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <string>

#include "talOS/node/allocation_probe.h"
#include "talOS/node_api/node_api.h"

namespace {

using talos::testing::AllocationProbe;

constexpr int64_t kMs = 1'000'000;

constexpr const char* kPhoenix6Toml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mech.sensors.cc]
type = "CANcoder"
can_id = 1

[subsystems.mech.motors.foc_motor]
type = "TalonFX"
can_id = 2
feedback = "FusedCANcoder"
feedback_sensor = "cc"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.45
forward_limit_rot = 0.45
max_voltage = 10.0
max_velocity_rps = 80.0
foc = true
max_torque_current_a = 35.0

[subsystems.mech.motors.fxs_motor]
type = "TalonFXS"
motor_arrangement = "minion_jst"
can_id = 3

[subsystems.mech.sensors.imu]
type = "Pigeon2"
can_id = 10
mount_pitch_rot = 0.02
mount_roll_rot = -0.01

[subsystems.mech.sensors.range]
type = "CANrange"
can_id = 11

[subsystems.mech.leds.strip]
type = "CANdle"
can_id = 20
led_count = 8
)";

// REQ-CONTRACT-13, REQ-SAFE-43, REQ-SAFE-04
TEST(Phoenix6ApiTest, AbiVersionAndClosedLoopTorqueExpoModes) {
  ASSERT_GE(talos_abi_version(), 46u);
  ASSERT_EQ(talos_abi_version(), TALOS_NODE_ABI_VERSION);

  struct State {
    TalosNode* node = nullptr;
    int64_t foc_motor = -1;
    int64_t fxs_motor = -1;
    int32_t mode = TALOS_MODE_NEUTRAL;
    double demand = 0.0;
    double ff = 0.0;
    int32_t slot = 0;
    bool use_fxs = false;
    int32_t last_rc = TALOS_OK;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& s = *static_cast<State*>(user);
    s.node = node;
    s.foc_motor = talos_device(node, TALOS_DEVICE_MOTOR, "foc_motor");
    s.fxs_motor = talos_device(node, TALOS_DEVICE_MOTOR, "fxs_motor");
    if (s.foc_motor < 0 || s.fxs_motor < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& st = *static_cast<State*>(u);
          st.last_rc =
              talos_motor_set(st.node, st.use_fxs ? st.fxs_motor : st.foc_motor,
                              st.mode, st.demand, st.ff, st.slot);
          return 0;
        },
        &s);
  };

  TalosSim* sim = talos_sim_from_toml(kPhoenix6Toml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  State st;
  ASSERT_NE(talos_sim_add(sim, "mech", build, &st), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr);
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);

  struct Case {
    int32_t mode;
    double demand;
    double ff;
    int32_t slot;
    double expected_demand;
    double expected_ff;
  };
  for (const Case& c : {
           Case{TALOS_MODE_VELOCITY_TORQUE_CURRENT, 90.0, 40.0, 1, 80.0, 35.0},
           Case{TALOS_MODE_POSITION_TORQUE_CURRENT, 0.3, -20.0, 2, 0.3, -20.0},
           Case{TALOS_MODE_MOTION_MAGIC_TORQUE_CURRENT, 2.0, 10.0, 0, 0.45,
                10.0},
           Case{TALOS_MODE_MOTION_MAGIC_EXPO, 0.25, 15.0, 1, 0.25, 10.0},
           Case{TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT, -0.3, 30.0, 2,
                -0.3, 30.0},
       }) {
    st.mode = c.mode;
    st.demand = c.demand;
    st.ff = c.ff;
    st.slot = c.slot;
    ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
    EXPECT_EQ(st.last_rc, TALOS_OK);
    TalosMotorRequest req{};
    ASSERT_EQ(talos_sim_hardware_applied_motor(hw, "mech", "foc_motor", &req),
              TALOS_OK);
    EXPECT_EQ(req.mode, c.mode);
    EXPECT_DOUBLE_EQ(req.demand, c.expected_demand);
    EXPECT_DOUBLE_EQ(req.ff_volts, c.expected_ff);
    EXPECT_EQ(req.slot, c.slot);
  }

  // Unknown mode past TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT returns ERR.
  st.mode = TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT + 1;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
  EXPECT_EQ(st.last_rc, TALOS_ERR);

  // TalonFXS refuses torque-current modes with TALOS_ERR.
  st.use_fxs = true;
  st.mode = TALOS_MODE_VELOCITY_TORQUE_CURRENT;
  st.demand = 10.0;
  st.ff = 0.0;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
  EXPECT_EQ(st.last_rc, TALOS_ERR);

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// REQ-CONTRACT-13, REQ-DEV-47, REQ-SAFE-03, REQ-SAFE-06
TEST(Phoenix6ApiTest, GyroAttitudeCanRangeAndCandleAbi) {
  struct Handles {
    TalosNode* node = nullptr;
    int64_t imu = -1;
    int64_t range = -1;
    int64_t strip = -1;
    int32_t led_op = 0;
    int32_t anim_mode = TALOS_LED_MODE_STROBE;
    float rate_hz = 5.0f;
    int32_t start_index = 0;
    int32_t count = 0;
    int32_t last_rc = TALOS_OK;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& h = *static_cast<Handles*>(user);
    h.node = node;
    h.imu = talos_device(node, TALOS_DEVICE_GYRO, "imu");
    h.range = talos_device(node, TALOS_DEVICE_CANRANGE, "range");
    h.strip = talos_device(node, TALOS_DEVICE_CANDLE, "strip");
    if (h.imu < 0 || h.range < 0 || h.strip < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& ctx = *static_cast<Handles*>(u);
          if (ctx.led_op == 1) {
            ctx.last_rc = talos_candle_set_off(ctx.node, ctx.strip);
          } else if (ctx.led_op == 2) {
            ctx.last_rc =
                talos_candle_set_solid(ctx.node, ctx.strip, 100, 150, 200, 50,
                                       ctx.start_index, ctx.count, 240);
          } else if (ctx.led_op == 3) {
            ctx.last_rc = talos_candle_set_animation(
                ctx.node, ctx.strip, ctx.anim_mode, 255, 0, 128, 0, ctx.rate_hz,
                ctx.start_index, ctx.count, 220);
          }
          return 0;
        },
        &h);
  };

  TalosSim* sim = talos_sim_from_toml(kPhoenix6Toml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Handles h;
  ASSERT_NE(talos_sim_add(sim, "mech", build, &h), nullptr)
      << talos_last_error();

  // Outside update(), CANdle setters fail closed with TALOS_ERR.
  EXPECT_EQ(talos_candle_set_off(h.node, h.strip), TALOS_ERR);
  EXPECT_EQ(talos_candle_set_solid(h.node, h.strip, 1, 2, 3, 0, 0, 0, 255),
            TALOS_ERR);
  EXPECT_EQ(talos_candle_set_animation(h.node, h.strip, TALOS_LED_MODE_RAINBOW,
                                       0, 0, 0, 0, 4.0f, 0, 0, 255),
            TALOS_ERR);

  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr);
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_gyro_attitude(hw, "mech", "imu", 0.2, -0.15),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_canrange(hw, "mech", "range", 0.33, 1,
                                            5200.0, 0.006),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);

  TalosSample imu_s{};
  TalosSample range_s{};
  ASSERT_EQ(talos_sensor_sample(h.node, h.imu, &imu_s), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(h.node, h.range, &range_s), TALOS_OK);
  EXPECT_EQ(imu_s.valid, 1);
  EXPECT_NEAR(imu_s.pitch_rot, 0.2, 1e-6);
  EXPECT_NEAR(imu_s.roll_rot, -0.15, 1e-6);
  EXPECT_EQ(range_s.valid, 1);
  EXPECT_DOUBLE_EQ(range_s.position, 0.33);
  EXPECT_DOUBLE_EQ(range_s.velocity, 5200.0);
  EXPECT_NEAR(range_s.pitch_rot, 0.006, 1e-6);
  EXPECT_EQ(range_s.detected, 1);
  EXPECT_EQ(talos_candle_valid(h.node, h.strip), 1);

  // CANdle solid and animation round-trip through SimHardware.
  h.led_op = 2;
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  EXPECT_EQ(h.last_rc, TALOS_OK);
  TalosLedRequest led{};
  ASSERT_EQ(talos_sim_hardware_applied_led(hw, "mech", "strip", &led),
            TALOS_OK);
  EXPECT_EQ(led.mode, TALOS_LED_MODE_SOLID);
  EXPECT_EQ(led.r, 100u);
  EXPECT_EQ(led.g, 150u);
  EXPECT_EQ(led.b, 200u);
  EXPECT_EQ(led.w, 50u);
  EXPECT_EQ(led.brightness, 240);

  h.led_op = 3;
  h.anim_mode = TALOS_LED_MODE_COLOR_FLOW;
  h.rate_hz = 8.0f;
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_applied_led(hw, "mech", "strip", &led),
            TALOS_OK);
  EXPECT_EQ(led.mode, TALOS_LED_MODE_COLOR_FLOW);
  EXPECT_FLOAT_EQ(led.rate_hz, 8.0f);

  // Unknown LED mode and negative start_index return TALOS_ERR.
  h.anim_mode = TALOS_LED_MODE_COLOR_FLOW + 1;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
  EXPECT_EQ(h.last_rc, TALOS_ERR);

  h.anim_mode = TALOS_LED_MODE_STROBE;
  h.start_index = -1;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
  EXPECT_EQ(h.last_rc, TALOS_ERR);

  // Non-finite animation rate fails closed to OFF.
  h.start_index = 0;
  h.rate_hz = std::numeric_limits<float>::quiet_NaN();
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK);
  EXPECT_EQ(h.last_rc, TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_applied_led(hw, "mech", "strip", &led),
            TALOS_OK);
  EXPECT_EQ(led.mode, TALOS_LED_MODE_OFF);

  // Disconnect zeroes sensors and marks CANdle invalid.
  ASSERT_EQ(talos_sim_hardware_set_connected(hw, "mech", "range", 0), TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_connected(hw, "mech", "strip", 0), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(h.node, h.range, &range_s), TALOS_OK);
  EXPECT_EQ(range_s.valid, 0);
  EXPECT_EQ(range_s.detected, 0);
  EXPECT_DOUBLE_EQ(range_s.position, 0.0);
  EXPECT_EQ(talos_candle_valid(h.node, h.strip), 0);

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// REQ-RT-06: Wave 2 C ABI calls allocate nothing in steady state.
TEST(Phoenix6ApiTest, SteadyStateTicksDoNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  struct RtRig {
    TalosNode* node = nullptr;
    int64_t motor = -1;
    int64_t imu = -1;
    int64_t range = -1;
    int64_t strip = -1;
    int32_t tick = 0;
    int32_t errors = 0;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& r = *static_cast<RtRig*>(user);
    r.node = node;
    r.motor = talos_device(node, TALOS_DEVICE_MOTOR, "foc_motor");
    r.imu = talos_device(node, TALOS_DEVICE_GYRO, "imu");
    r.range = talos_device(node, TALOS_DEVICE_CANRANGE, "range");
    r.strip = talos_device(node, TALOS_DEVICE_CANDLE, "strip");
    if (r.motor < 0 || r.imu < 0 || r.range < 0 || r.strip < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& ctx = *static_cast<RtRig*>(u);
          TalosSample s{};
          if (talos_sensor_sample(ctx.node, ctx.imu, &s) != TALOS_OK) {
            ++ctx.errors;
          }
          if (talos_sensor_sample(ctx.node, ctx.range, &s) != TALOS_OK) {
            ++ctx.errors;
          }
          if (talos_candle_valid(ctx.node, ctx.strip) < 0) ++ctx.errors;
          if (talos_motor_set(ctx.node, ctx.motor,
                              TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT, 0.25,
                              2.0, 1) != TALOS_OK) {
            ++ctx.errors;
          }
          const int32_t rc =
              (ctx.tick % 3 == 0)
                  ? talos_candle_set_solid(ctx.node, ctx.strip, 0, 255, 0, 0, 0,
                                           0, 255)
              : (ctx.tick % 3 == 1)
                  ? talos_candle_set_animation(ctx.node, ctx.strip,
                                               TALOS_LED_MODE_STROBE, 255, 0, 0,
                                               0, 4.0f, 0, 0, 200)
                  : talos_candle_set_off(ctx.node, ctx.strip);
          if (rc != TALOS_OK) ++ctx.errors;
          ++ctx.tick;
          return 0;
        },
        &r);
  };

  TalosSim* sim = talos_sim_from_toml(kPhoenix6Toml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  RtRig rig;
  ASSERT_NE(talos_sim_add(sim, "mech", build, &rig), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr);
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 60 * kMs), TALOS_OK);
  {
    AllocationProbe probe;
    probe.start();
    const int32_t stepped = talos_sim_step(sim, 100 * kMs);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    ASSERT_EQ(stepped, TALOS_OK) << talos_last_error();
  }
  EXPECT_EQ(rig.errors, 0);
  EXPECT_GE(rig.tick, 10);
  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

}  // namespace
