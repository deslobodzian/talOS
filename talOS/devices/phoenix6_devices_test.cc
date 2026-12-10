// Wave 2 CTRE Phoenix 6 devices layer tests: closed-loop TorqueCurrentFOC &
// MotionMagicExpo motor methods, Fused/SyncCANcoder, TalonFXS gating, Pigeon2
// pitch/roll, CANrange, CANdle, and SimHardware support.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/messages.h"
#include "talOS/node/testing.h"

namespace talos::testing {
namespace {

using namespace std::chrono_literals;
using hardware::LedMode;
using hardware::Mode;

constexpr const char* kPhoenix6Toml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.arm.sensors.arm_cc]
type = "CANcoder"
can_id = 1
offset_rot = 0.25

[subsystems.arm.sensors.wrist_cc]
type = "CANcoder"
can_id = 2
offset_rot = -0.1

[subsystems.arm.motors.shoulder]
type = "TalonFX"
can_id = 3
feedback = "FusedCANcoder"
feedback_sensor = "arm_cc"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.45
forward_limit_rot = 0.45
max_voltage = 10.0
max_velocity_rps = 80.0
foc = true
max_torque_current_a = 40.0

[subsystems.arm.motors.elbow]
type = "TalonFX"
can_id = 4
max_voltage = 10.0
max_velocity_rps = 60.0
foc = true
max_torque_current_a = 30.0

[subsystems.arm.motors.no_foc]
type = "TalonFX"
can_id = 5
max_voltage = 12.0

[subsystems.arm.motors.no_limit]
type = "TalonFX"
can_id = 6
foc = true

[subsystems.arm.motors.wrist]
type = "TalonFXS"
motor_arrangement = "minion_jst"
can_id = 7
feedback = "SyncCANcoder"
feedback_sensor = "wrist_cc"
position_frame = "absolute"

[subsystems.arm.sensors.imu]
type = "Pigeon2"
can_id = 10
offset_rot = 0.1
mount_pitch_rot = 0.05
mount_roll_rot = -0.025

[subsystems.arm.sensors.range]
type = "CANrange"
can_id = 11

[subsystems.arm.leds.strip]
type = "CANdle"
can_id = 20
led_count = 16
)";

// REQ-SAFE-43, REQ-DEV-47
TEST(Phoenix6DevicesTest, ClosedLoopTorqueCurrentAndExpoModesClampingAndFrame) {
  struct Rig {
    explicit Rig(Node& n) : shoulder{n, "shoulder"}, elbow{n, "elbow"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      if (drive_elbow) {
        switch (elbow_mode) {
          case Mode::kVelocityTorqueCurrent:
            elbow.set_velocity_torque_current(demand, ff, slot);
            break;
          case Mode::kPositionTorqueCurrent:
            elbow.set_position_torque_current(demand, ff, slot);
            break;
          case Mode::kMotionMagicTorqueCurrent:
            elbow.set_motion_magic_torque_current(demand, ff, slot);
            break;
          case Mode::kMotionMagicExpo:
            elbow.set_motion_magic_expo(demand, ff, slot);
            break;
          case Mode::kMotionMagicExpoTorqueCurrent:
            elbow.set_motion_magic_expo_torque_current(demand, ff, slot);
            break;
          default:
            elbow.stop();
            break;
        }
      }
      if (drive_shoulder) {
        shoulder.set_motion_magic_expo_torque_current(shoulder_demand, 15.0, 2);
      }
    }
    Motor shoulder;
    Motor elbow;
    bool drive_elbow = false;
    bool drive_shoulder = false;
    double shoulder_demand = 0.4;
    Mode elbow_mode = Mode::kNeutral;
    double demand = 0.0;
    double ff = 0.0;
    int slot = 0;
  };

  auto sim = Sim::FromToml(kPhoenix6Toml);
  auto& rig = sim.add<Rig>("arm");
  SimHardware hw{sim};
  hw.enable();
  sim.step(10ms);

  // Absolute-frame FusedCANcoder motor drives immediately without rezero(),
  // and clamps position demands to hardware soft limits [-0.45, 0.45].
  rig.drive_shoulder = true;
  rig.shoulder_demand = 0.4;
  sim.step(10ms);
  const auto sh_req = hw.applied_motor("arm", "shoulder");
  EXPECT_EQ(sh_req.mode, Mode::kMotionMagicExpoTorqueCurrent);
  EXPECT_DOUBLE_EQ(sh_req.demand, 0.4);
  EXPECT_DOUBLE_EQ(sh_req.feedforward_v, 15.0);
  EXPECT_EQ(sh_req.slot, 2);
  const std::uint64_t sh_clamps = rig.shoulder.clamped_count();
  rig.shoulder_demand = 1.5;
  sim.step(5ms);
  EXPECT_DOUBLE_EQ(hw.applied_motor("arm", "shoulder").demand, 0.45);
  EXPECT_EQ(rig.shoulder.clamped_count(), sh_clamps + 1);
  rig.drive_shoulder = false;

  // Unzeroed rezero-frame motor holds all 4 new position modes neutral, while
  // velocity torque-current drives immediately.
  rig.drive_elbow = true;
  rig.demand = 1.0;
  rig.ff = 5.0;
  rig.slot = 1;
  for (const Mode pos_mode :
       {Mode::kPositionTorqueCurrent, Mode::kMotionMagicTorqueCurrent,
        Mode::kMotionMagicExpo, Mode::kMotionMagicExpoTorqueCurrent}) {
    rig.elbow_mode = pos_mode;
    sim.step(10ms);
    EXPECT_EQ(hw.applied_motor("arm", "elbow").mode, Mode::kNeutral);
  }
  rig.elbow_mode = Mode::kVelocityTorqueCurrent;
  rig.demand = 25.0;
  rig.ff = 8.0;
  sim.step(10ms);
  auto vel_req = hw.applied_motor("arm", "elbow");
  EXPECT_EQ(vel_req.mode, Mode::kVelocityTorqueCurrent);
  EXPECT_DOUBLE_EQ(vel_req.demand, 25.0);
  EXPECT_DOUBLE_EQ(vel_req.feedforward_v, 8.0);
  EXPECT_EQ(vel_req.slot, 1);

  // Rezero at 0.0 with hardware at 0.5 -> position_offset = 0.5.
  hw.set_motor("arm", "elbow", 0.5, 0.0);
  sim.step(10ms);
  rig.elbow.rezero(0.0);
  ASSERT_TRUE(rig.elbow.zeroed());

  // Demand clamping, feedforward clamping (amps vs volts), and offset
  // translation before soft limits.
  struct ClampCase {
    Mode mode;
    double demand;
    double ff;
    int slot;
    double expected_demand;
    double expected_ff;
    std::uint64_t expected_clamp_inc;
  };
  for (const ClampCase& c : {
           ClampCase{Mode::kVelocityTorqueCurrent, 100.0, 50.0, 1, 60.0, 30.0,
                     1},
           ClampCase{Mode::kPositionTorqueCurrent, 0.5, -45.0, 2, 1.0, -30.0,
                     1},
           ClampCase{Mode::kMotionMagicTorqueCurrent, 1.25, 12.0, 0, 1.75, 12.0,
                     0},
           ClampCase{Mode::kMotionMagicExpo, 0.25, 15.0, 1, 0.75, 10.0, 1},
           ClampCase{Mode::kMotionMagicExpoTorqueCurrent, 0.25, 25.0, 2, 0.75,
                     25.0, 0},
       }) {
    const std::uint64_t before = rig.elbow.clamped_count();
    rig.elbow_mode = c.mode;
    rig.demand = c.demand;
    rig.ff = c.ff;
    rig.slot = c.slot;
    sim.step(5ms);
    const auto req = hw.applied_motor("arm", "elbow");
    EXPECT_EQ(req.mode, c.mode);
    EXPECT_DOUBLE_EQ(req.demand, c.expected_demand);
    EXPECT_DOUBLE_EQ(req.feedforward_v, c.expected_ff);
    EXPECT_EQ(req.slot, c.slot);
    EXPECT_EQ(rig.elbow.clamped_count() - before, c.expected_clamp_inc);
  }

  // Non-finite demand or feedforward neutralizes and increments clamped_count.
  for (const Mode m :
       {Mode::kVelocityTorqueCurrent, Mode::kPositionTorqueCurrent,
        Mode::kMotionMagicTorqueCurrent, Mode::kMotionMagicExpo,
        Mode::kMotionMagicExpoTorqueCurrent}) {
    for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}) {
      const std::uint64_t before = rig.elbow.clamped_count();
      rig.elbow_mode = m;
      rig.demand = bad;
      rig.ff = 0.0;
      sim.step(10ms);
      EXPECT_EQ(hw.applied_motor("arm", "elbow").mode, Mode::kNeutral);
      EXPECT_GT(rig.elbow.clamped_count(), before);

      const std::uint64_t before_ff = rig.elbow.clamped_count();
      rig.demand = 0.2;
      rig.ff = bad;
      sim.step(10ms);
      EXPECT_EQ(hw.applied_motor("arm", "elbow").mode, Mode::kNeutral);
      EXPECT_GT(rig.elbow.clamped_count(), before_ff);
    }
  }
}

// REQ-SAFE-43, REQ-DEV-47
TEST(Phoenix6DevicesTest,
     TorqueCurrentModesRefuseMissingFocLimitOrTalonFxsWhileExpoWorks) {
  auto check_refusal = [](int motor_idx, const char* motor_name, Mode mode,
                          const char* expected_substring) {
    struct BadNode {
      explicit BadNode(Node& n)
          : motors{Motor{n, "no_foc"}, Motor{n, "no_limit"},
                   Motor{n, "wrist"}} {
        AllowUntargetedOutputs(n);
      }
      void update() {
        Motor& motor = motors[idx];
        switch (mode) {
          case Mode::kVelocityTorqueCurrent:
            motor.set_velocity_torque_current(5.0, 1.0, 0);
            break;
          case Mode::kPositionTorqueCurrent:
            motor.set_position_torque_current(0.1, 1.0, 0);
            break;
          case Mode::kMotionMagicTorqueCurrent:
            motor.set_motion_magic_torque_current(0.1, 1.0, 0);
            break;
          case Mode::kMotionMagicExpoTorqueCurrent:
            motor.set_motion_magic_expo_torque_current(0.1, 1.0, 0);
            break;
          default:
            break;
        }
      }
      Motor motors[3];
      int idx = 0;
      Mode mode = Mode::kNeutral;
    };
    auto sim = Sim::FromToml(kPhoenix6Toml);
    auto& bad = sim.add<BadNode>("arm");
    bad.idx = motor_idx;
    bad.mode = mode;
    SimHardware hw{sim};
    hw.enable();
    try {
      sim.step(10ms);
      FAIL() << "expected invalid_argument for " << motor_name;
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string{e.what()}.find(motor_name), std::string::npos);
      EXPECT_NE(std::string{e.what()}.find(expected_substring),
                std::string::npos);
    }
  };

  for (const Mode m :
       {Mode::kVelocityTorqueCurrent, Mode::kPositionTorqueCurrent,
        Mode::kMotionMagicTorqueCurrent, Mode::kMotionMagicExpoTorqueCurrent}) {
    check_refusal(0, "no_foc", m, "foc = true");
    check_refusal(1, "no_limit", m, "max_torque_current_a > 0");
    check_refusal(2, "wrist", m, "TalonFX");
  }

  // Voltage-based MotionMagicExpo works on TalonFXS (with SyncCANcoder
  // absolute frame).
  struct FxsExpo {
    explicit FxsExpo(Node& n) : wrist{n, "wrist"} { AllowUntargetedOutputs(n); }
    void update() { wrist.set_motion_magic_expo(0.35, 0.5, 1); }
    Motor wrist;
  };
  auto sim = Sim::FromToml(kPhoenix6Toml);
  sim.add<FxsExpo>("arm");
  SimHardware hw{sim};
  hw.enable();
  sim.step(10ms);
  const auto req = hw.applied_motor("arm", "wrist");
  EXPECT_EQ(req.mode, Mode::kMotionMagicExpo);
  EXPECT_DOUBLE_EQ(req.demand, 0.35);
  EXPECT_DOUBLE_EQ(req.feedforward_v, 0.5);
  EXPECT_EQ(req.slot, 1);
}

// REQ-DEV-07, REQ-DEV-47
TEST(Phoenix6DevicesTest, IdealMotorsTrackNewModesAndFusedSyncCANcoders) {
  struct IdealRig {
    explicit IdealRig(Node& n)
        : shoulder{n, "shoulder"},
          wrist{n, "wrist"},
          arm_cc{n, "arm_cc"},
          wrist_cc{n, "wrist_cc"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      if (use_vel) {
        shoulder.set_velocity_torque_current(10.0, 2.0, 0);
      } else {
        shoulder.set_motion_magic_expo_torque_current(0.4, 0.0, 0);
      }
      wrist.set_motion_magic_expo(0.2, 0.0, 0);
    }
    Motor shoulder;
    Motor wrist;
    CANcoder arm_cc;
    CANcoder wrist_cc;
    bool use_vel = true;
  };

  auto sim = Sim::FromToml(kPhoenix6Toml);
  auto& rig = sim.add<IdealRig>("arm");
  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  sim.step(20ms);

  EXPECT_DOUBLE_EQ(rig.shoulder.velocity(), 10.0);
  EXPECT_GT(rig.shoulder.position(), 0.25);
  EXPECT_NEAR(rig.arm_cc.velocity(), 10.0, 1e-5);
  EXPECT_NEAR(rig.wrist.position(), 0.2, 1e-6);
  EXPECT_NEAR(rig.wrist_cc.position(), 0.2, 1e-6);

  // Switch to expo torque-current position mode: ideal motor reaches goal.
  rig.use_vel = false;
  sim.step(15ms);
  EXPECT_NEAR(rig.shoulder.position(), 0.4, 1e-6);
  EXPECT_DOUBLE_EQ(rig.shoulder.velocity(), 0.0);
  EXPECT_NEAR(rig.arm_cc.position(), 0.4, 1e-6);

  // Disconnecting SyncCANcoder isolates the TalonFXS motor driving from it.
  hw.set_connected("arm", "wrist_cc", false);
  sim.step(10ms);
  EXPECT_FALSE(rig.wrist_cc.connected());
  EXPECT_EQ(hw.applied_motor("arm", "wrist").mode, Mode::kNeutral);
}

// REQ-DEV-47, REQ-SAFE-04
TEST(Phoenix6DevicesTest, PigeonPitchRollAndCANrangeRoundTripAndFailClosed) {
  struct Sensors {
    explicit Sensors(Node& n) : imu{n, "imu"}, range{n, "range"} {}
    Gyro imu;
    CANrange range;
  };

  auto sim = Sim::FromToml(kPhoenix6Toml);
  auto& s = sim.add<Sensors>("arm");
  SimHardware hw{sim};

  // Before any state: invalid and zero/false.
  EXPECT_FALSE(s.imu.connected());
  EXPECT_DOUBLE_EQ(s.imu.pitch(), 0.0);
  EXPECT_DOUBLE_EQ(s.imu.roll(), 0.0);
  EXPECT_FALSE(s.range.valid());
  EXPECT_DOUBLE_EQ(s.range.distance_m(), 0.0);
  EXPECT_FALSE(s.range.detected());
  EXPECT_DOUBLE_EQ(s.range.signal_strength(), 0.0);
  EXPECT_DOUBLE_EQ(s.range.distance_std_dev_m(), 0.0);

  // Initial state carries mount pitch/roll from config.
  sim.step(10ms);
  EXPECT_TRUE(s.imu.connected());
  EXPECT_NEAR(s.imu.pitch(), 0.05, 1e-6);
  EXPECT_NEAR(s.imu.roll(), -0.025, 1e-6);
  EXPECT_TRUE(s.range.valid());
  EXPECT_DOUBLE_EQ(s.range.distance_m(), 0.0);
  EXPECT_FALSE(s.range.detected());

  // Script attitude + yaw independently; neither clobbers the other.
  hw.set_gyro("arm", "imu", 0.75, -1.5);
  hw.set_gyro_attitude("arm", "imu", 0.125, -0.0625);
  hw.set_canrange("arm", "range", 0.275, true, 4800.0, 0.004);
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(s.imu.yaw(), 0.75);
  EXPECT_DOUBLE_EQ(s.imu.yaw_rate(), -1.5);
  EXPECT_NEAR(s.imu.pitch(), 0.125, 1e-6);
  EXPECT_NEAR(s.imu.roll(), -0.0625, 1e-6);
  EXPECT_TRUE(s.range.valid());
  EXPECT_DOUBLE_EQ(s.range.distance_m(), 0.275);
  EXPECT_TRUE(s.range.detected());
  EXPECT_DOUBLE_EQ(s.range.signal_strength(), 4800.0);
  EXPECT_NEAR(s.range.distance_std_dev_m(), 0.004, 1e-6);

  // Updating yaw alone preserves pitch/roll.
  hw.set_gyro("arm", "imu", 0.85, 0.25);
  sim.step(10ms);
  EXPECT_NEAR(s.imu.pitch(), 0.125, 1e-6);
  EXPECT_NEAR(s.imu.roll(), -0.0625, 1e-6);

  // Disconnect zeroes pitch, roll, and all CANrange fields (no held distance).
  hw.set_connected("arm", "imu", false);
  hw.set_connected("arm", "range", false);
  sim.step(10ms);
  EXPECT_FALSE(s.imu.connected());
  EXPECT_DOUBLE_EQ(s.imu.pitch(), 0.0);
  EXPECT_DOUBLE_EQ(s.imu.roll(), 0.0);
  EXPECT_FALSE(s.range.valid());
  EXPECT_DOUBLE_EQ(s.range.distance_m(), 0.0);
  EXPECT_FALSE(s.range.detected());
  EXPECT_DOUBLE_EQ(s.range.signal_strength(), 0.0);
  EXPECT_DOUBLE_EQ(s.range.distance_std_dev_m(), 0.0);

  // Reconnect then inject NaN -> ReplaceNonFinite marks invalid and zeroes.
  hw.set_connected("arm", "imu", true);
  hw.set_connected("arm", "range", true);
  hw.set_gyro_attitude("arm", "imu", std::numeric_limits<double>::quiet_NaN(),
                       0.1);
  hw.set_canrange("arm", "range", std::numeric_limits<double>::quiet_NaN(),
                  true, 5000.0, 0.01);
  sim.step(10ms);
  EXPECT_FALSE(s.imu.connected());
  EXPECT_DOUBLE_EQ(s.imu.pitch(), 0.0);
  EXPECT_DOUBLE_EQ(s.imu.roll(), 0.0);
  EXPECT_FALSE(s.range.valid());
  EXPECT_DOUBLE_EQ(s.range.distance_m(), 0.0);
  EXPECT_FALSE(s.range.detected());

  // Wrong kind lookup fails cleanly.
  struct WrongKind {
    explicit WrongKind(Node& n) : bad{n, "imu"} {}
    CANrange bad;
  };
  auto sim2 = Sim::FromToml(kPhoenix6Toml);
  EXPECT_THROW(sim2.add<WrongKind>("arm"), std::invalid_argument);
}

// REQ-SAFE-03, REQ-SAFE-04, REQ-SAFE-06
TEST(Phoenix6DevicesTest, CandleCommandsBoundsAnimationsAndFailClosed) {
  struct Lights {
    explicit Lights(Node& n) : strip{n, "strip"} { AllowUntargetedOutputs(n); }
    void update() {
      switch (action) {
        case 0:
          break;  // omitted -> applied_led neutralizes to kOff
        case 1:
          strip.set_off();
          break;
        case 2:
          strip.set_solid(10, 20, 30, 40, start_index, count, 200);
          break;
        case 3:
          strip.set_animation(anim_mode, 255, 128, 0, 16, rate_hz, start_index,
                              count, 180);
          break;
        default:
          break;
      }
    }
    CANdle strip;
    int action = 0;
    talos::LedMode anim_mode = talos::LedMode::kStrobe;
    float rate_hz = 6.0f;
    std::uint16_t start_index = 0;
    std::uint16_t count = 0;
  };

  auto sim = Sim::FromToml(kPhoenix6Toml);
  auto& lights = sim.add<Lights>("arm");

  // Calling CANdle setters outside update() throws std::logic_error naming it.
  EXPECT_THROW(lights.strip.set_off(), std::logic_error);
  EXPECT_THROW(lights.strip.set_solid(255, 0, 0), std::logic_error);
  EXPECT_THROW(lights.strip.set_animation(talos::LedMode::kRainbow),
               std::logic_error);

  SimHardware hw{sim};
  EXPECT_FALSE(lights.strip.valid());
  sim.step(10ms);
  EXPECT_TRUE(lights.strip.valid());

  // Disabled: command fails closed to kOff.
  lights.action = 2;
  sim.step(10ms);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);

  // Enabled: set_solid reaches raw and applied.
  hw.enable();
  sim.step(10ms);
  const auto solid = hw.applied_led("arm", "strip");
  EXPECT_EQ(solid.mode, LedMode::kSolid);
  EXPECT_EQ(solid.r, 10u);
  EXPECT_EQ(solid.g, 20u);
  EXPECT_EQ(solid.b, 30u);
  EXPECT_EQ(solid.w, 40u);
  EXPECT_EQ(solid.start_index, 0u);
  EXPECT_EQ(solid.count, 0u);
  EXPECT_FLOAT_EQ(solid.rate_hz, 0.0f);
  EXPECT_EQ(solid.brightness, 200u);

  // Every animated mode reaches applied_led.
  lights.action = 3;
  lights.start_index = 8;
  lights.count = 16;  // 8 onboard + 16 external = 24 total; 8 + 16 == 24 ok
  for (const talos::LedMode m :
       {talos::LedMode::kStrobe, talos::LedMode::kRainbow,
        talos::LedMode::kSingleFade, talos::LedMode::kLarson,
        talos::LedMode::kColorFlow}) {
    lights.anim_mode = m;
    sim.step(10ms);
    const auto anim = hw.applied_led("arm", "strip");
    EXPECT_EQ(static_cast<std::uint8_t>(anim.mode),
              static_cast<std::uint8_t>(m));
    EXPECT_EQ(anim.start_index, 8u);
    EXPECT_EQ(anim.count, 16u);
    EXPECT_FLOAT_EQ(anim.rate_hz, 6.0f);
    EXPECT_EQ(anim.brightness, 180u);
  }

  // Omitting command neutralizes applied_led to kOff while raw retains last.
  lights.action = 0;
  sim.step(10ms);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);
  EXPECT_EQ(hw.led("arm", "strip").mode, LedMode::kColorFlow);

  // Explicit set_off clears both raw and applied to kOff.
  lights.action = 1;
  sim.step(10ms);
  EXPECT_EQ(hw.led("arm", "strip").mode, LedMode::kOff);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);

  // Out-of-bounds strip range or invalid rate_hz fails closed to kOff.
  lights.action = 2;
  lights.start_index = 24;  // >= 8 + 16
  lights.count = 0;
  sim.step(10ms);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);

  lights.start_index = 10;
  lights.count = 15;  // 10 + 15 = 25 > 24
  sim.step(10ms);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);

  lights.action = 3;
  lights.start_index = 0;
  lights.count = 8;
  lights.anim_mode = talos::LedMode::kStrobe;
  for (const float bad_rate :
       {0.0f, -2.0f, 1001.0f, std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity()}) {
    lights.rate_hz = bad_rate;
    sim.step(10ms);
    EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);
  }

  // Disable neutralizes an active animation immediately.
  lights.rate_hz = 5.0f;
  sim.step(10ms);
  ASSERT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kStrobe);
  hw.enable(false);
  EXPECT_EQ(hw.applied_led("arm", "strip").mode, LedMode::kOff);

  // Disconnect and reset reflect on CANdle::valid().
  hw.set_connected("arm", "strip", false);
  sim.step(10ms);
  EXPECT_FALSE(lights.strip.valid());
  hw.set_connected("arm", "strip", true);
  sim.step(10ms);
  EXPECT_TRUE(lights.strip.valid());
  hw.reset_device("arm", "strip");
  sim.step(10ms);
  EXPECT_FALSE(lights.strip.valid());
  sim.step(10ms);
  EXPECT_TRUE(lights.strip.valid());
}

}  // namespace
}  // namespace talos::testing
