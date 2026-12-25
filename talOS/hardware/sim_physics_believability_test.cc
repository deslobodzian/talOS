// Believability and sensor-feedback tests for PhysicsSimBackend (and ideal
// SimBackend parity): closed-loop tracking, gearing/limits, inversion, remote
// CANcoders, Pigeon mount/reset, neutral decay, disconnect/freeze aging,
// Motion Magic, continuous wrap, and deterministic noise / CAN status jitter.
// All tests step an explicit sim clock; no wall-clock, no sockets, no live sim.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "gateway.h"
#include "sim_backend.h"
#include "sim_physics.h"
#include "sim_physics_test_support.h"

namespace talos::hardware {
namespace {

using namespace sim_physics_test;  // NOLINT(google-build-using-namespace)

// The last two positions motor `i` reads while driven, stepping until it
// first reads neutral (voltage 0): a TalonFX soft limit makes a step's output
// neutral when the position it starts from has reached the limit, so for a
// forward limit the second is the first at or past it and the first is short
// of it. `velocity_rps` is what the second Read reported.
struct LastDriven {
  double before_rot = 0.0;
  double at_rot = 0.0;
  double velocity_rps = 0.0;
};
LastDriven StepUntilNeutral(Backend& backend, State& s, uint64_t& now_us,
                            std::size_t i, int max_steps) {
  LastDriven last{std::numeric_limits<double>::quiet_NaN(),
                  std::numeric_limits<double>::quiet_NaN(), 0.0};
  for (int n = 0; n < max_steps; ++n) {
    StepBackend(backend, s, now_us, 5000, 1);
    if (s.motors[i].voltage == 0.0) return last;
    last = {last.at_rot, s.motors[i].position_rot, s.motors[i].velocity_rps};
  }
  ADD_FAILURE() << "motor " << i << " still driven after " << max_steps
                << " steps";
  return last;
}

// Voltage ramps the mechanism rather than snapping it to demand; position
// integrates velocity.
TEST(SimBelievability, VoltageRampsMechanismAndPositionIntegrates) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  ASSERT_TRUE(rig.Apply(Duty(1, 0.5)));
  // Two Reads: the first establishes the timestamp (dt = 0), the second
  // advances one 5 ms step, which only starts the ramp.
  rig.Step(2);
  EXPECT_GT(rig.state.motors[0].velocity_rps, 0.0);
  EXPECT_LT(rig.state.motors[0].velocity_rps, 50.0);  // Far from ~50 rps.
  rig.Step(198);                                      // 1 s at ~6 V.
  const double pos_1s = rig.state.motors[0].position_rot;
  const double vel_1s = rig.state.motors[0].velocity_rps;
  EXPECT_GT(vel_1s, 5.0);
  EXPECT_GT(pos_1s, 0.0);
  rig.Step(200);  // Another second.
  // Near steady state, the second second adds ~vel * 1 s.
  EXPECT_NEAR(rig.state.motors[0].position_rot - pos_1s, vel_1s,
              vel_1s * 0.25 + 1.0);
  EXPECT_NEAR(rig.state.motors[0].voltage, 0.5 * kSimRestingSupplyV, 1e-9);
}

// Honesty: zero gains yield ~0 V, so velocity/position demands stall.
TEST(SimBelievability, ZeroGainsStallInsteadOfTeleporting) {
  for (const auto mode : {Mode::kVelocity, Mode::kPosition}) {
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
    ASSERT_TRUE(
        rig.Apply({1, mode, 0, mode == Mode::kVelocity ? 10.0 : 5.0, 0.0}));
    rig.Step(200);
    EXPECT_LT(std::abs(rig.state.motors[0].velocity_rps), 0.5);
    EXPECT_LT(std::abs(rig.state.motors[0].position_rot), 0.5);
    EXPECT_LT(std::abs(rig.state.motors[0].voltage), 0.5);
  }
}

// With tuned gains the loop settles where its gains put it, which the ideal
// backend would not. kV is under the motor's 12 / 100 V per rps, so P carries
// the rest. Derivation (StepAxis, DriveVoltage): each 5 ms tick moves v by
// a = dt / tau = 0.1 (0.02 s lag times 0.005 / 0.002 inertia) toward V / k,
// k = 12 / 100 V per rps, V = P (D - v) + kV D, so v* = (P + kV) D / (P + k)
// = 21 / 2.12 rps; off the 12 V clamp the error shrinks 0.77 a tick
// (|1 - a (1 + P / k)|), so 600 ticks leave only rounding: 1e-9 rps.
// REQ-DEV-10
TEST(SimBelievability, TunedVelocityLoopTracksDemand) {
  constexpr double kP = 2.0;               // V per rps of error.
  constexpr double kV = 0.1;               // V per rps of demand.
  constexpr double kDemand = 10.0;         // rps.
  constexpr double kSlope = 12.0 / 100.0;  // Kraken X60, V per rps.
  Config c = SingleMotorConfig();
  c.motors[0].slots[0].p = kP;
  c.motors[0].slots[0].v = kV;
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  ASSERT_TRUE(rig.Apply(VelocityReq(1, kDemand)));
  rig.Step(600);  // 3 s to settle.
  EXPECT_NEAR(rig.state.motors[0].velocity_rps,
              (kP + kV) * kDemand / (kP + kSlope), 1e-9);
}

// Gearing divides rotor speed into mechanism speed. A soft limit gates
// output as the TalonFX does: output toward the limit goes neutral from the
// first step that starts at or past it, never before, and the axis carries
// on by its momentum; output away from it drives.
// REQ-DEV-10
TEST(SimBelievability, GearingAndLimits) {
  // Gearing: identical volts, gear 2 must run half mechanism speed of gear 1.
  {
    PhysicsRig geared, direct;
    Config g = SingleMotorConfig();
    g.motors[0].rotor_to_sensor_ratio = 2.0;
    ASSERT_TRUE(geared.Configure(g));
    ASSERT_TRUE(direct.Configure(SingleMotorConfig()));
    ASSERT_TRUE(geared.Apply(Duty(1, 0.5)));
    ASSERT_TRUE(direct.Apply(Duty(1, 0.5)));
    geared.Step(200);
    direct.Step(200);
    EXPECT_NEAR(geared.state.motors[0].velocity_rps * 2.0,
                direct.state.motors[0].velocity_rps,
                std::abs(direct.state.motors[0].velocity_rps) * 0.05 + 1e-6);
  }
  // Limits: forward output goes neutral at the forward soft limit; the axis
  // is not stopped there, braked or coasting.
  for (const bool brake : {true, false}) {
    SCOPED_TRACE(brake ? "brake" : "coast");
    Config c = SingleMotorConfig();
    c.motors[0].brake = brake;
    c.motors[0].soft_limits = true;
    c.motors[0].reverse_limit_rot = -1.0;
    c.motors[0].forward_limit_rot = 1.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    ASSERT_TRUE(rig.Apply(Duty(1, 1.0)));
    const LastDriven last =
        StepUntilNeutral(rig.backend, rig.state, rig.now_us, 0, 600);
    EXPECT_LT(last.before_rot, 1.0);
    EXPECT_GE(last.at_rot, 1.0);
    EXPECT_GT(last.velocity_rps, 1.0);
    EXPECT_GT(rig.state.motors[0].position_rot,
              last.at_rot);  // momentum carries it
    rig.Step(600);
    EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
    EXPECT_GT(rig.state.motors[0].position_rot, 1.0);
    // Reverse output, away from the limit, drives.
    ASSERT_TRUE(rig.Apply(Duty(1, -1.0)));
    rig.Step(2);
    EXPECT_LT(rig.backend.applied_voltage(0), 0.0);
    EXPECT_LT(rig.state.motors[0].velocity_rps, 0.0);
  }
}

// Phoenix 6's MotorOutput.Inverted flips the rotor sensor with the output, so
// a TalonFX reports position and velocity in its configured positive
// direction: inverted or not, a closed loop converges.
TEST(SimBelievability, InvertedMotorReportsItsConfiguredDirection) {
  for (const bool inverted : {false, true}) {
    for (const auto mode : {Mode::kPosition, Mode::kMotionMagic}) {
      Config c = SingleMotorConfig();
      c.motors[0].inverted = inverted;
      c.motors[0].cruise_velocity_rps = 2.0;
      c.motors[0].acceleration_rps2 = 4.0;
      c.motors[0].slots[0].p = 1.0;
      c.motors[0].slots[0].d = 0.05;
      c.motors[0].slots[0].v = 0.12;
      PhysicsRig rig;
      ASSERT_TRUE(rig.Configure(c));
      ASSERT_TRUE(rig.Apply({1, mode, 0, 2.0, 0.0}));
      rig.Step(1000);
      EXPECT_NEAR(rig.state.motors[0].position_rot, 2.0, 0.01)
          << "inverted=" << inverted << " mode=" << static_cast<int>(mode);
      EXPECT_NEAR(rig.state.motors[0].velocity_rps, 0.0, 0.01);
    }
  }
}

// A remote CANcoder keeps its own direction, and a TalonFX fed back from it
// reports and closes its loops on that reading. A loop whose motor and
// CANcoder directions agree converges; a mismatch is positive feedback and
// runs away, as it would on a robot.
TEST(SimBelievability, RemoteCancoderFeedbackKeepsTheEncoderDirection) {
  for (const bool motor_inverted : {false, true}) {
    for (const bool sensor_inverted : {false, true}) {
      Config c = SingleMotorConfig();
      c.motors[0].inverted = motor_inverted;
      c.sensors.push_back(CancoderSensor(2, "encoder", 20, sensor_inverted));
      c.motors[0].feedback = Feedback::kRemoteCANcoder;
      c.motors[0].feedback_sensor_id = 2;
      c.motors[0].slots[0].p = 1.0;
      c.motors[0].slots[0].d = 0.05;
      PhysicsRig rig;
      ASSERT_TRUE(rig.Configure(c));
      ASSERT_TRUE(rig.Apply(PositionReq(1, 2.0)));
      rig.Step(1000);
      // The CANcoder's absolute position, wrapped; the motor's continuous.
      EXPECT_NEAR(std::remainder(rig.state.motors[0].position_rot -
                                     rig.state.sensors[0].position_rot,
                                 1.0),
                  0.0, 1e-9);
      if (motor_inverted == sensor_inverted) {
        EXPECT_NEAR(rig.state.motors[0].position_rot, 2.0, 0.01)
            << "motor_inverted=" << motor_inverted;
      } else {
        EXPECT_LT(rig.state.motors[0].position_rot, -100.0)
            << "motor_inverted=" << motor_inverted;
      }
    }
  }
}

TEST(SimBelievability, PigeonMountOffsetPrecedesInversion) {
  for (const bool inverted : {false, true}) {
    Config config = SingleMotorConfig();
    config.sensors.push_back(PigeonSensor(9, "imu", 30, inverted, 0.125));
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(config));
    rig.backend.SetChassisYawRate(0.25);
    rig.Step(201);
    const double sign = inverted ? -1.0 : 1.0;
    EXPECT_NEAR(rig.state.sensors[0].position_rot, sign * 0.375, 1e-9);
    EXPECT_NEAR(rig.state.sensors[0].velocity_rps, sign * 0.25, 1e-9);
  }
}

// A reset TalonFX on its own rotor reports its position from 0 where the
// reset found the mechanism, which moves on: restored, the motor is neutral
// (no old demand drives it) and reads the travel since the reset at the
// speed it kept, then brakes to rest past it. A restore with no reset (a
// reconnected device) moves neither the axis nor the frame. The reset is
// injected through SimBackendBase, the interface both simulated backends
// share, so a caller holding only that gets the physics backend's reset.
// REQ-DEV-10
TEST(SimBelievability, ResetRestartsTheReportedFrameAndKeepsTheMotion) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));  // brake
  ASSERT_TRUE(rig.Apply(Duty(1, 0.5)));
  rig.Step(201);
  const double position = rig.state.motors[0].position_rot;
  const double velocity = rig.state.motors[0].velocity_rps;
  ASSERT_GT(position, 1.0);
  ASSERT_GT(velocity, 10.0);
  SimBackendBase& simulated = rig.backend;
  simulated.SimulateDeviceReset(1);
  std::vector<uint16_t> resets;
  ASSERT_TRUE(rig.backend.PollDeviceResets(resets));
  rig.backend.BeginRestoreAfterReset(resets);
  ASSERT_EQ(rig.backend.PollRestore(), Backend::RestoreStatus::kDone);
  rig.Step(1);
  ASSERT_TRUE(rig.state.motors[0].valid);
  EXPECT_GT(rig.state.motors[0].position_rot, 0.0);
  EXPECT_LE(rig.state.motors[0].position_rot, velocity * 0.005);
  EXPECT_GT(rig.state.motors[0].velocity_rps, 0.5 * velocity);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].voltage, 0.0);
  const double restarted = rig.state.motors[0].position_rot;
  rig.Step(40);
  EXPECT_GT(rig.state.motors[0].position_rot, restarted);
  EXPECT_LT(rig.state.motors[0].position_rot, position);
  EXPECT_NEAR(rig.state.motors[0].velocity_rps, 0.0, 1e-3);

  const double settled = rig.state.motors[0].position_rot;
  const std::array<uint16_t, 1> restored{1};
  rig.backend.BeginRestoreAfterReset(restored);
  ASSERT_EQ(rig.backend.PollRestore(), Backend::RestoreStatus::kDone);
  ASSERT_TRUE(rig.backend.Read(rig.state));
  EXPECT_NEAR(rig.state.motors[0].position_rot, settled, 1e-6);
}

// CANcoders mirror the linked sensor shaft through the boundary, reporting its
// absolute position as the RoboRIO does (AbsoluteSensorDiscontinuityPoint =
// 0.5): wrapped to [-0.5, 0.5) rotations on the sensor shaft (mechanism *
// sensor_to_mechanism_ratio), while the remote-CANcoder motor's own mechanism
// position stays continuous.
TEST(SimBelievability, CancoderMirrorsLinkedMechanism) {
  constexpr double kSensorToMechanism = 2.0;
  Config c = SingleMotorConfig();
  c.sensors.push_back(CancoderSensor(2, "encoder", 20));
  c.motors[0].feedback = Feedback::kRemoteCANcoder;
  c.motors[0].feedback_sensor_id = 2;
  c.motors[0].sensor_to_mechanism_ratio = kSensorToMechanism;
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  ASSERT_TRUE(rig.Apply(Duty(1, 0.5)));
  rig.Step(200);
  EXPECT_TRUE(rig.state.sensors[0].valid);
  ASSERT_GT(rig.state.motors[0].position_rot, 1.0);
  EXPECT_GE(rig.state.sensors[0].position_rot, -0.5);
  EXPECT_LT(rig.state.sensors[0].position_rot, 0.5);
  EXPECT_NEAR(
      std::remainder(rig.state.sensors[0].position_rot -
                         rig.state.motors[0].position_rot * kSensorToMechanism,
                     1.0),
      0.0, 1e-9);
  EXPECT_NEAR(rig.state.sensors[0].velocity_rps,
              rig.state.motors[0].velocity_rps * kSensorToMechanism, 1e-9);
  // Backwards past -0.5 wraps the other way.
  ASSERT_TRUE(rig.Apply(Duty(1, -0.5)));
  rig.Step(400);
  ASSERT_LT(rig.state.motors[0].position_rot, -1.0);
  EXPECT_GE(rig.state.sensors[0].position_rot, -0.5);
  EXPECT_LT(rig.state.sensors[0].position_rot, 0.5);
  EXPECT_NEAR(
      std::remainder(rig.state.sensors[0].position_rot -
                         rig.state.motors[0].position_rot * kSensorToMechanism,
                     1.0),
      0.0, 1e-9);
}

// Commanded neutral coasts/brakes per model; it never teleports to a
// stop. A zero-velocity demand instead holds an active standstill.
TEST(SimBelievability, NeutralDecaysPerBrakeWhileZeroVelocityHolds) {
  auto spin_up = [](bool brake) {
    Config c = SingleMotorConfig();
    c.motors[0].brake = brake;
    auto rig = std::make_unique<PhysicsRig>();
    EXPECT_TRUE(rig->Configure(c));
    EXPECT_TRUE(rig->Apply(Duty(1, 1.0)));
    rig->Step(400);
    EXPECT_GT(rig->state.motors[0].velocity_rps, 50.0);
    return rig;
  };
  // Brake: neutral stops quickly.
  {
    auto rig = spin_up(true);
    EXPECT_TRUE(rig->Apply(MotorRequest{}));  // kNeutral default.
    rig->Step(100);                           // 0.5 s coasting down.
    EXPECT_DOUBLE_EQ(rig->state.motors[0].velocity_rps, 0.0);
    EXPECT_DOUBLE_EQ(rig->state.motors[0].voltage, 0.0);
  }
  // Coast: neutral keeps the roller moving well past the brake stop time.
  {
    auto rig = spin_up(false);
    EXPECT_TRUE(rig->Apply(MotorRequest{}));
    rig->Step(100);
    EXPECT_GT(rig->state.motors[0].velocity_rps, 5.0);
    EXPECT_GT(rig->state.motors[0].position_rot, 0.0);
  }
  // Standstill: a tuned zero-velocity demand holds at zero without rolling.
  {
    Config c = SingleMotorConfig();
    c.motors[0].slots[0].p = 2.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    ASSERT_TRUE(rig.Apply(Duty(1, 0.25)));  // Gentle spin-up for 80 A stop.
    rig.Step(400);
    ASSERT_TRUE(rig.Apply(VelocityReq(1, 0.0)));
    const double pos_at_hold = rig.state.motors[0].position_rot;
    rig.Step(200);
    EXPECT_LT(std::abs(rig.state.motors[0].velocity_rps), 0.5);
    EXPECT_LT(std::abs(rig.state.motors[0].position_rot - pos_at_hold), 1.0);
  }
}

// Through the Gateway: disable neutralizes drive but the rotor decays,
// it does not snap to zero.
TEST(SimBelievability, GatewayDisableDecaysRatherThanSnaps) {
  PhysicsSimBackend backend;
  Gateway g{SingleMotorConfig(), backend, 7};
  uint64_t seq = 1;
  // Production re-sends the latest command every tick; a one-shot Accept
  // would age out mid-test and invalidate before the disable edge.
  auto send = [&](uint64_t now) {
    Command c{};
    const State snap = g.snapshot();
    c.config_id = snap.config_id;
    c.boot_id = snap.boot_id;
    c.epoch = snap.epoch;
    c.observed_time_us = snap.sample_time_us;
    c.count = 1;
    c.motors[0] = Duty(1, 1.0);
    return g.Accept(c, seq++, now);
  };
  g.Tick(1000, true);
  ASSERT_TRUE(send(1000));
  for (uint64_t t = 6000; t <= 1000000; t += 5000) {
    g.Tick(t, true);
    ASSERT_TRUE(send(t));
  }
  const double spinning = g.snapshot().motors[0].velocity_rps;
  ASSERT_GT(spinning, 50.0);
  g.Tick(1005000, false);  // Disable: drive removed, rotor still turning.
  const double at_disable = g.snapshot().motors[0].velocity_rps;
  EXPECT_GT(at_disable, 0.0);
  EXPECT_LT(at_disable, spinning);  // One brake step has already decayed it.
  for (uint64_t t = 1010000; t <= 3005000; t += 5000) g.Tick(t, false);
  EXPECT_DOUBLE_EQ(g.snapshot().motors[0].velocity_rps, 0.0);
}

// Frozen feedback holds stale samples while physics keeps moving.
TEST(SimBelievability, FrozenFeedbackHoldsStaleSamples) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  ASSERT_TRUE(rig.Apply(Duty(1, 0.5)));
  rig.Step(100);
  rig.backend.FreezeFeedback(1);
  const double held_pos = rig.state.motors[0].position_rot;
  rig.Step(100);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, held_pos);
  EXPECT_TRUE(rig.state.motors[0].valid);  // Frozen is stale, not disconnected.
  // Its age says so, so the gateway's reset check widens its bound by the
  // freeze instead of reading the unfreeze as a reset.
  EXPECT_EQ(rig.state.motors[0].position_age_us, 500000u);
  rig.backend.UnfreezeFeedback(1);
  rig.Step(100);
  EXPECT_GT(rig.state.motors[0].position_rot, held_pos);
}

// Individual disconnects invalidate only that sample; total bus loss fails.
TEST(SimBelievability, DisconnectIsIsolatedUntilAllDevicesAreLost) {
  Config c = SingleMotorConfig();
  c.sensors.push_back(PigeonSensor(9, "imu", 30));
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  ASSERT_TRUE(rig.ReadAt(5000));
  rig.backend.SetMotorConnected(1, false);
  EXPECT_TRUE(rig.ReadAt(10000));
  EXPECT_FALSE(rig.state.motors[0].valid);
  rig.backend.SetMotorConnected(1, true);
  EXPECT_TRUE(rig.ReadAt(15000));
  EXPECT_TRUE(rig.state.motors[0].valid);
  rig.backend.SetSensorConnected(9, false);
  EXPECT_TRUE(rig.ReadAt(20000));
  EXPECT_FALSE(rig.state.sensors[0].valid);
  rig.backend.SetMotorConnected(1, false);
  EXPECT_FALSE(rig.backend.Read(rig.state));
  rig.backend.SetSensorConnected(9, true);
  EXPECT_TRUE(rig.ReadAt(25000));
}

// REQ-CONTRACT-32, REQ-DEV-10
// A disconnected device reads as PhoenixBackend reports one whose frames
// stopped: invalid, its ages growing from its last sample, its limit bits
// held until the FaultField is DiagnosticMaxAgeUs(status_hz) old
// (kFaultFieldMaxAgeUs at this config's 200 Hz; the simulator models no
// fault bits, only limit switches) and its temperature held until it is
// kTemperatureMaxAgeUs old, then 0. A node's age rule then sees in
// simulation what it would see on the robot.
TEST(SimBelievability, ADisconnectedDeviceAgesAsPhoenixReportsIt) {
  Config c = SingleMotorConfig();
  c.sensors.push_back(PigeonSensor(9, "imu", 30));
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  rig.backend.SetForwardLimitPressed(1, true);
  constexpr uint64_t kLastReadUs = 5000;
  ASSERT_TRUE(rig.ReadAt(kLastReadUs));
  ASSERT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  ASSERT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);
  rig.backend.SetMotorConnected(1, false);
  rig.backend.SetSensorConnected(9, false);
  const auto read_at = [&](uint64_t age_us) {
    rig.ReadAt(kLastReadUs + age_us);
    EXPECT_FALSE(rig.state.motors[0].valid);
    EXPECT_EQ(rig.state.motors[0].position_age_us, age_us);
    EXPECT_EQ(rig.state.motors[0].velocity_age_us, age_us);
    EXPECT_FALSE(rig.state.sensors[0].valid);
    EXPECT_EQ(rig.state.sensors[0].position_age_us, age_us);
    EXPECT_EQ(rig.state.sensors[0].velocity_age_us, age_us);
  };
  read_at(kFaultFieldMaxAgeUs - 1);
  EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  read_at(kFaultFieldMaxAgeUs);
  EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
  read_at(kTemperatureMaxAgeUs - 1);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);
  read_at(kTemperatureMaxAgeUs);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 0.0);
  // Reconnected, it reads current again.
  rig.backend.SetMotorConnected(1, true);
  rig.backend.SetSensorConnected(9, true);
  ASSERT_TRUE(rig.ReadAt(rig.state.sample_time_us + 5000));
  EXPECT_EQ(rig.state.motors[0].position_age_us, 0u);
  EXPECT_EQ(rig.state.sensors[0].position_age_us, 0u);
  EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);
}

// REQ-CONTRACT-32, REQ-DEV-10
// Frozen feedback is a device whose frames stopped while its sample stays
// valid: its held limit bits clear and its held temperature reads 0 by the
// same ages as a disconnected one's.
TEST(SimBelievability, FrozenFeedbackAgesItsTemperatureAndLimitBits) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  rig.backend.SetForwardLimitPressed(1, true);
  constexpr uint64_t kLastReadUs = 5000;
  ASSERT_TRUE(rig.ReadAt(kLastReadUs));
  rig.backend.FreezeFeedback(1);
  ASSERT_TRUE(rig.ReadAt(kLastReadUs + kFaultFieldMaxAgeUs - 1));
  EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  ASSERT_TRUE(rig.ReadAt(kLastReadUs + kFaultFieldMaxAgeUs));
  EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
  ASSERT_TRUE(rig.ReadAt(kLastReadUs + kTemperatureMaxAgeUs - 1));
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);
  ASSERT_TRUE(rig.ReadAt(kLastReadUs + kTemperatureMaxAgeUs));
  EXPECT_TRUE(rig.state.motors[0].valid);
  EXPECT_EQ(rig.state.motors[0].position_age_us, kTemperatureMaxAgeUs);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 0.0);
}

TEST(SimBelievability, EmptyBusRemainsHealthy) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(Config{}));
  EXPECT_TRUE(rig.backend.Read(rig.state));
}

TEST(SimBelievability, MotionMagicProfilesCruiseAndSettlesInBothDirections) {
  for (double direction : {-1.0, 1.0}) {
    Config config = SingleMotorConfig();
    auto& motor = config.motors[0];
    motor.cruise_velocity_rps = 2.0;
    motor.acceleration_rps2 = 4.0;
    motor.slots[0].p = 1.0;
    motor.slots[0].v = 0.12;
    motor.slots[0].a = 0.006;  // 50 ms mechanism time constant times kV.
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(config));
    ASSERT_TRUE(rig.Apply(MotionMagicReq(1, direction * 6.0)));
    double peak_velocity = 0.0;
    for (int i = 0; i < 1600; ++i) {
      rig.Step(1);
      peak_velocity =
          std::max(peak_velocity, std::abs(rig.state.motors[0].velocity_rps));
    }
    EXPECT_GT(peak_velocity, 1.9);
    EXPECT_LT(peak_velocity, 2.1);
    EXPECT_NEAR(rig.state.motors[0].position_rot, direction * 6.0, 0.01);
    EXPECT_NEAR(rig.state.motors[0].velocity_rps, 0.0, 0.01);
  }
}

// Conventional module names infer swerve geometry, so wheel motion alone
// rotates the chassis that the Pigeon reports.
TEST(SimBelievability, SwerveRotationDrivesPigeonAndExplicitOverrideWins) {
  Config config;
  const std::array<double, 4> angles{0.375, 0.125, -0.375, -0.125};
  std::array<MotorRequest, kMaxMotors> commands{};
  for (std::size_t i = 0; i < kSwerveCornerNames.size(); ++i) {
    auto drive = TestMotor(2 * i + 1, "drive", static_cast<int>(2 * i + 1));
    drive.name = std::string(kSwerveCornerNames[i]) + "_drive";
    auto steer = TestMotor(2 * i + 2, "steer", static_cast<int>(2 * i + 2));
    steer.name = std::string(kSwerveCornerNames[i]) + "_steer";
    steer.slots[0].p = 1.0;
    config.motors.push_back(drive);
    config.motors.push_back(steer);
    commands[2 * i + 1] = PositionReq(steer.id, angles[i]);
  }
  config.sensors.push_back(PigeonSensor(20, "imu", 30));
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(config));
  ASSERT_TRUE(rig.Apply(commands));
  rig.Step(400);
  for (std::size_t i = 0; i < kSwerveCornerNames.size(); ++i) {
    commands[2 * i] = Duty(2 * i + 1, 0.02);
  }
  ASSERT_TRUE(rig.Apply(commands));
  rig.Step(201);
  EXPECT_GT(rig.state.sensors[0].position_rot, 0.15);
  EXPECT_GT(rig.state.sensors[0].velocity_rps, 0.2);
  rig.backend.SetGyro(2.0, -0.25);
  rig.Step(200);
  EXPECT_NEAR(rig.state.sensors[0].position_rot, 1.75, 1e-9);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].velocity_rps, -0.25);
}

// Supply-voltage change scales speed; restart clears motion safely.
TEST(SimBelievability, SupplyVoltageScalesSpeedAndRestartZeroesMotion) {
  PhysicsRig low, high;
  const Config c = SingleMotorConfig();
  ASSERT_TRUE(low.Configure(c));
  ASSERT_TRUE(high.Configure(c));
  low.backend.SetSupplyVoltage(6.0);
  ASSERT_TRUE(low.Apply(Duty(1, 1.0)));  // Full duty: 6 V vs 12 V rails.
  ASSERT_TRUE(high.Apply(Duty(1, 1.0)));
  low.Step(400);
  high.Step(400);
  EXPECT_NEAR(low.state.motors[0].velocity_rps,
              high.state.motors[0].velocity_rps / 2.0,
              std::abs(high.state.motors[0].velocity_rps) * 0.1 + 1e-6);
  high.backend.RestartController();
  ASSERT_TRUE(high.ReadAt(high.now_us + 5000));
  EXPECT_DOUBLE_EQ(high.state.motors[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(high.state.motors[0].velocity_rps, 0.0);
}

// Deterministic stepping: the same timestamps always give the same
// state, and a lone Step() matches timestamp-driven Reads.
TEST(SimBelievability, SteppingIsDeterministic) {
  auto run = [] {
    PhysicsRig rig;
    EXPECT_TRUE(rig.Configure(SingleMotorConfig()));
    EXPECT_TRUE(rig.Apply(Duty(1, 0.7)));
    rig.Step(123);
    return rig.state.motors[0];
  };
  const MotorSample a = run();
  const MotorSample b = run();
  EXPECT_DOUBLE_EQ(a.position_rot, b.position_rot);
  EXPECT_DOUBLE_EQ(a.velocity_rps, b.velocity_rps);
  // Direct Step() agrees with timestamp-driven Reads for the same dt.
  PhysicsRig stepped, stamped;
  ASSERT_TRUE(stepped.Configure(SingleMotorConfig()));
  ASSERT_TRUE(stamped.Configure(SingleMotorConfig()));
  ASSERT_TRUE(stepped.Apply(Duty(1, 0.7)));
  ASSERT_TRUE(stamped.Apply(Duty(1, 0.7)));
  for (int i = 0; i < 50; ++i) stepped.backend.Step(0.005);
  // 51 Reads: the first establishes the timestamp (dt = 0), the next 50 step.
  stamped.Step(51);
  ASSERT_TRUE(stepped.ReadAt(1));  // No previous timestamp: dt = 0, as-is.
  EXPECT_NEAR(stamped.state.motors[0].position_rot,
              stepped.state.motors[0].position_rot, 1e-6);
  EXPECT_NEAR(stamped.state.motors[0].velocity_rps,
              stepped.state.motors[0].velocity_rps, 1e-6);
}

// REQ-DEV-10, REQ-DEV-05: Both PhysicsSimBackend and SimBackend apply CANcoder
// offset_rot (after sensor inversion, matching Phoenix 6 MagnetOffset) to
// standalone CANcoders, linked CANcoders, and remote-CANcoder motor feedback.
TEST(SimBelievability, CancoderOffsetAppliesInPhysicsAndIdealBackends) {
  for (const bool sensor_inverted : {false, true}) {
    SCOPED_TRACE(sensor_inverted);
    Config cfg = SingleMotorConfig();
    cfg.motors[0].inverted = sensor_inverted;
    cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
    cfg.motors[0].feedback_sensor_id = 2;
    cfg.motors[0].slots[0].p = 10.0;
    cfg.motors[0].slots[0].d = 0.2;
    SensorConfig linked{2, "linked", SensorKind::kCANcoder, 20, "can_s2"};
    linked.inverted = sensor_inverted;
    linked.offset_rot = 0.25;
    SensorConfig unlinked{3, "unlinked", SensorKind::kCANcoder, 21, "can_s2"};
    unlinked.inverted = sensor_inverted;
    unlinked.offset_rot = -0.375;
    cfg.sensors.push_back(linked);
    cfg.sensors.push_back(unlinked);

    // PhysicsSimBackend: resting offset, closed-loop convergence, and soft
    // limit clamping all respect offset_rot without drifting.
    {
      PhysicsSimBackend physics;
      ASSERT_TRUE(physics.Configure(cfg));
      State s{};
      uint64_t now_us = 0;
      StepBackend(physics, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot, 0.25);
      EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, 0.25);
      EXPECT_DOUBLE_EQ(s.sensors[1].position_rot, -0.375);

      std::array<MotorRequest, 1> cmd{{{1, Mode::kPosition, 0, 0.6, 0.0}}};
      ASSERT_TRUE(physics.Apply(cmd));
      StepBackend(physics, s, now_us, 5000, 400);
      EXPECT_NEAR(s.motors[0].position_rot, 0.6, 0.01);
      EXPECT_NEAR(s.sensors[0].position_rot, -0.4, 0.01);
      EXPECT_NEAR(
          std::remainder(s.motors[0].position_rot - s.sensors[0].position_rot,
                         1.0),
          0.0, 1e-9);

      // The soft limit gates output at 0.45 in the reported frame, offset
      // included, and the CANcoder reads the motor's position, wrapped.
      Config limited = cfg;
      limited.motors[0].soft_limits = true;
      limited.motors[0].reverse_limit_rot = -0.4;
      limited.motors[0].forward_limit_rot = 0.45;
      ASSERT_TRUE(physics.Configure(limited));
      cmd[0] = {1, Mode::kVoltage, 0, 2.0, 0.0};
      ASSERT_TRUE(physics.Apply(cmd));
      const LastDriven last = StepUntilNeutral(physics, s, now_us, 0, 100);
      EXPECT_LT(last.before_rot, 0.45);
      EXPECT_GE(last.at_rot, 0.45);
      EXPECT_NEAR(
          std::remainder(s.motors[0].position_rot - s.sensors[0].position_rot,
                         1.0),
          0.0, 1e-9);
    }

    // SimBackend: resting offset on linked and unlinked CANcoders, velocity
    // integration from offset, and position demand matching CANcoder wrap.
    {
      SimBackend ideal;
      ASSERT_TRUE(ideal.Configure(cfg));
      State s{};
      uint64_t now_us = 0;
      StepBackend(ideal, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot, 0.25);
      EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, 0.25);
      EXPECT_DOUBLE_EQ(s.sensors[1].position_rot, -0.375);

      std::array<MotorRequest, 1> vel_cmd{{{1, Mode::kVelocity, 0, 2.0, 0.0}}};
      ASSERT_TRUE(ideal.Apply(vel_cmd));
      StepBackend(ideal, s, now_us, 100000, 1);  // +0.2 rot -> 0.45
      EXPECT_NEAR(s.motors[0].position_rot, 0.45, 1e-9);
      EXPECT_NEAR(s.sensors[0].position_rot, 0.45, 1e-9);

      std::array<MotorRequest, 1> pos_cmd{{{1, Mode::kPosition, 0, 0.75, 0.0}}};
      ASSERT_TRUE(ideal.Apply(pos_cmd));
      StepBackend(ideal, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot, 0.75);
      EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, -0.25);
    }
  }
}

// REQ-DEV-10: continuous_wrap = true wraps closed-loop position and profiled
// Motion Magic errors across the +/-0.5 rot seam, taking the shortest angular
// path instead of rotating 345 degrees the long way around.
TEST(SimBelievability, ContinuousWrapTakesShortestPathAcrossHalfTurnSeam) {
  MotorConfig wrap_cfg = TestMotor(1, "steer", 1);
  wrap_cfg.slots[0].p = 10.0;
  wrap_cfg.continuous_wrap = true;
  double volts_wrap = 0.0;
  ASSERT_TRUE(sim::DriveVoltage({1, Mode::kPosition, 0, -0.48, 0.0}, wrap_cfg,
                                0.48, 0.0, 12.0, volts_wrap));
  EXPECT_NEAR(volts_wrap, 0.4, 1e-9);

  wrap_cfg.continuous_wrap = false;
  double volts_nowrap = 0.0;
  ASSERT_TRUE(sim::DriveVoltage({1, Mode::kPosition, 0, -0.48, 0.0}, wrap_cfg,
                                0.48, 0.0, 12.0, volts_nowrap));
  EXPECT_NEAR(volts_nowrap, -9.6, 1e-9);

  for (const auto mode : {Mode::kPosition, Mode::kMotionMagic}) {
    SCOPED_TRACE(static_cast<int>(mode));
    Config c = SingleMotorConfig();
    c.motors[0].continuous_wrap = true;
    c.motors[0].cruise_velocity_rps = 5.0;
    c.motors[0].acceleration_rps2 = 20.0;
    c.motors[0].slots[0].p = 12.0;
    c.motors[0].slots[0].d = 0.2;
    c.motors[0].slots[0].v = 0.12;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));

    ASSERT_TRUE(rig.Apply({1, mode, 0, 0.48, 0.0}));
    rig.Step(400);
    ASSERT_NEAR(rig.state.motors[0].position_rot, 0.48, 0.01);

    // Cross the +0.5 seam: 0.48 -> -0.48 must travel +0.04 to +0.52.
    ASSERT_TRUE(rig.Apply({1, mode, 0, -0.48, 0.0}));
    double min_pos = rig.state.motors[0].position_rot;
    for (int i = 0; i < 400; ++i) {
      rig.Step(1);
      min_pos = std::min(min_pos, rig.state.motors[0].position_rot);
    }
    EXPECT_GT(min_pos, 0.45);
    EXPECT_NEAR(rig.state.motors[0].position_rot, 0.52, 0.01);

    // Cross back across the seam: 0.52 -> +0.48 must travel -0.04 to +0.48.
    ASSERT_TRUE(rig.Apply({1, mode, 0, 0.48, 0.0}));
    double max_pos = rig.state.motors[0].position_rot;
    for (int i = 0; i < 400; ++i) {
      rig.Step(1);
      max_pos = std::max(max_pos, rig.state.motors[0].position_rot);
    }
    EXPECT_LT(max_pos, 0.55);
    EXPECT_NEAR(rig.state.motors[0].position_rot, 0.48, 0.01);
  }
}

// REQ-DEV-10: Shortening a Motion Magic goal inside the current stopping
// distance (vel^2 / (2 * accel) > goal - pos) decelerates smoothly at most
// acceleration_rps2 without teleporting backwards or spiking acceleration,
// then turns around and settles at the new goal.
TEST(SimBelievability,
     MotionMagicGoalShorteningDeceleratesSmoothlyWithoutTeleport) {
  // Isolate AdvanceProfile's returned acceleration through kA feedforward:
  // with only kA = 1.0 (unclamped voltage), applied_voltage == profile accel.
  {
    Config c = SingleMotorConfig();
    auto& m = c.motors[0];
    m.cruise_velocity_rps = 10.0;
    m.acceleration_rps2 = 10.0;
    m.max_voltage = 12.0;
    m.stator_limit_a = 400.0;
    m.supply_limit_a = 400.0;
    m.slots[0].p = 10.0;
    m.slots[0].v = 0.12;
    m.slots[0].a = 0.05;
    m.slots[0].d = 0.1;

    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    ASSERT_TRUE(rig.Apply(MotionMagicReq(1, 20.0)));
    // Accelerate to cruise (~10 rps); stopping distance is ~5 rot.
    rig.Step(250);
    ASSERT_GT(rig.state.motors[0].velocity_rps, 8.0);

    const double pos_at_change = rig.state.motors[0].position_rot;
    const double vel_at_change = rig.state.motors[0].velocity_rps;
    const double shortened_goal = pos_at_change + 0.5;
    ASSERT_TRUE(rig.Apply(MotionMagicReq(1, shortened_goal)));

    // First step after shortening: must continue forward and not spike accel
    // (old code teleported profile_pos backwards and spiked voltage to -12 V).
    rig.Step(1);
    EXPECT_GT(rig.state.motors[0].position_rot, pos_at_change);
    EXPECT_GT(rig.state.motors[0].velocity_rps, 0.5 * vel_at_change);
    EXPECT_GT(rig.backend.applied_voltage(0), -6.0);

    // Continue stepping: must settle cleanly at the shortened goal.
    rig.Step(1200);
    EXPECT_NEAR(rig.state.motors[0].position_rot, shortened_goal, 0.02);
    EXPECT_NEAR(rig.state.motors[0].velocity_rps, 0.0, 0.02);
  }

  // Direct acceleration bound check: kA = 0.5, kP = kV = kD = 0 so applied
  // voltage is strictly 0.5 * profile_accel; must never exceed 0.5 * accel
  // even when entering Motion Magic faster than cruise_velocity_rps or
  // reversing goal inside stopping distance.
  {
    Config c = SingleMotorConfig();
    auto& m = c.motors[0];
    m.cruise_velocity_rps = 5.0;
    m.acceleration_rps2 = 10.0;
    m.max_voltage = 12.0;
    m.stator_limit_a = 400.0;
    m.supply_limit_a = 400.0;
    m.slots[0].a = 0.5;  // Expected |applied_voltage| <= 5.0 V.

    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    // Spin rotor to > 20 rps (above cruise = 5 rps), then engage Motion Magic.
    ASSERT_TRUE(rig.Apply(Duty(1, 0.4)));
    rig.Step(100);
    ASSERT_GT(rig.state.motors[0].velocity_rps, 20.0);

    ASSERT_TRUE(
        rig.Apply(MotionMagicReq(1, rig.state.motors[0].position_rot + 0.5)));
    for (int i = 0; i < 400; ++i) {
      rig.Step(1);
      EXPECT_LE(std::abs(rig.backend.applied_voltage(0)), 5.0 + 1e-6)
          << "step " << i;
    }
  }
}

// REQ-DEV-10: Explicitly setting supply voltage to 0 V clamps output to 0 V
// across every control mode rather than falling back to 12 V.
TEST(SimBelievability, ZeroSupplyVoltageAppliesZeroVoltsAcrossAllModes) {
  MotorConfig cfg = TestMotor(1, "roller", 1);
  cfg.slots[0].p = 10.0;
  cfg.slots[0].v = 0.5;
  for (const auto mode : {Mode::kDutyCycle, Mode::kVoltage, Mode::kVelocity,
                          Mode::kPosition, Mode::kMotionMagic}) {
    double volts = 99.0;
    ASSERT_TRUE(
        sim::DriveVoltage({1, mode, 0, 5.0, 2.0}, cfg, 0.0, 0.0, 0.0, volts));
    EXPECT_DOUBLE_EQ(volts, 0.0) << "mode=" << static_cast<int>(mode);
  }

  const sim::AxisState stepped =
      sim::StepAxis(sim::MotorModel{}, sim::MechanismModel{}, sim::AxisState{},
                    12.0, true, 0.0, 0.05);
  EXPECT_DOUBLE_EQ(stepped.rotor_velocity_rps, 0.0);
  EXPECT_DOUBLE_EQ(stepped.rotor_position_rot, 0.0);

  for (const auto mode :
       {Mode::kDutyCycle, Mode::kVoltage, Mode::kVelocity, Mode::kPosition,
        Mode::kMotionMagic, Mode::kTorqueCurrent}) {
    SCOPED_TRACE(static_cast<int>(mode));
    Config c = SingleMotorConfig();
    c.motors[0].foc = true;
    c.motors[0].max_torque_current_a = 40.0;
    c.motors[0].slots[0].p = 10.0;
    c.motors[0].slots[0].v = 0.5;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    rig.backend.SetSupplyVoltage(0.0);
    ASSERT_TRUE(rig.Apply({1, mode, 0, 5.0, 0.0}));
    rig.Step(20);
    EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].voltage, 0.0);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 0.0);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].supply_current_a, 0.0);
  }
}

// REQ-DEV-10: Disconnecting or freezing a remote-CANcoder motor
// does not teleport its independent, healthy CANcoder to 0.0 rot.
TEST(SimBelievability,
     DisconnectingOrFreezingMotorKeepsHealthyCancoderReading) {
  Config c = SingleMotorConfig();
  c.sensors.push_back(CancoderSensor(2, "encoder", 20, false, 0.1));
  c.motors[0].feedback = Feedback::kRemoteCANcoder;
  c.motors[0].feedback_sensor_id = 2;
  c.motors[0].sensor_to_mechanism_ratio = 2.0;

  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  ASSERT_TRUE(rig.Apply(Voltage(1, 2.0)));
  rig.Step(10);
  // Stop motor away from 0.0 rot on the CANcoder.
  rig.backend.Neutral();
  rig.Step(50);
  const double settled_sensor = rig.state.sensors[0].position_rot;
  ASSERT_GT(std::abs(settled_sensor), 0.05);

  rig.backend.SetMotorConnected(1, false);
  rig.Step(2);
  EXPECT_FALSE(rig.state.motors[0].valid);
  EXPECT_TRUE(rig.state.sensors[0].valid);
  EXPECT_NEAR(rig.state.sensors[0].position_rot, settled_sensor, 1e-9);

  rig.backend.SetMotorConnected(1, true);
  rig.backend.FreezeFeedback(1);
  rig.Step(2);
  EXPECT_TRUE(rig.state.motors[0].valid);
  EXPECT_TRUE(rig.state.sensors[0].valid);
  EXPECT_NEAR(rig.state.sensors[0].position_rot, settled_sensor, 1e-9);
}

// REQ-DEV-05, REQ-DEV-06, REQ-DEV-10: With remote CANcoder feedback and
// sensor_to_mechanism_ratio != 1, the CANcoder sits on the sensor shaft
// (rotor / rotor_to_sensor_ratio = mechanism * sensor_to_mechanism_ratio) and
// the TalonFX divides the CANcoder reading (including offset_rot) by
// sensor_to_mechanism_ratio once, matching Phoenix 6 and PhoenixBackend.
TEST(SimBelievability,
     RemoteCancoderScalesBySensorToMechanismRatioInPhysicsAndIdealBackends) {
  constexpr double kRotorToSensor = 4.0;
  constexpr double kSensorToMechanism = 2.0;
  constexpr double kTotalRatio = kRotorToSensor * kSensorToMechanism;
  constexpr double kOffsetRot = 0.25;

  for (const bool sensor_inverted : {false, true}) {
    SCOPED_TRACE(sensor_inverted);
    Config cfg = SingleMotorConfig();
    cfg.motors[0].inverted = sensor_inverted;
    cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
    cfg.motors[0].feedback_sensor_id = 2;
    cfg.motors[0].rotor_to_sensor_ratio = kRotorToSensor;
    cfg.motors[0].sensor_to_mechanism_ratio = kSensorToMechanism;
    cfg.motors[0].slots[0].p = 10.0;
    cfg.motors[0].slots[0].d = 0.2;
    // Reference 1:1 rotor-feedback motor driven identically in
    // PhysicsSimBackend to verify exact rotor-to-sensor and rotor-to-mechanism
    // ratios.
    auto ref = TestMotor(3, "rotor_ref", 3);
    ref.inverted = sensor_inverted;
    cfg.motors.push_back(ref);
    SensorConfig enc{2, "encoder", SensorKind::kCANcoder, 20, "can_s2"};
    enc.inverted = sensor_inverted;
    enc.offset_rot = kOffsetRot;
    cfg.sensors.push_back(enc);

    // PhysicsSimBackend: resting offset, open-loop rotor/sensor/mechanism
    // consistency, closed-loop position convergence, and soft limits.
    {
      PhysicsSimBackend physics;
      ASSERT_TRUE(physics.Configure(cfg));
      State s{};
      uint64_t now_us = 0;
      StepBackend(physics, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot,
                       kOffsetRot / kSensorToMechanism);
      EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, kOffsetRot);

      std::array<MotorRequest, 2> open_loop{
          {{1, Mode::kVoltage, 0, 6.0, 0.0}, {3, Mode::kVoltage, 0, 6.0, 0.0}}};
      ASSERT_TRUE(physics.Apply(open_loop));
      StepBackend(physics, s, now_us, 5000, 60);
      ASSERT_GT(s.motors[1].velocity_rps, 10.0);
      ASSERT_GT(s.motors[1].position_rot, 1.0);
      EXPECT_NEAR(s.motors[0].velocity_rps,
                  s.motors[1].velocity_rps / kTotalRatio, 1e-9);
      EXPECT_NEAR(s.sensors[0].velocity_rps,
                  s.motors[1].velocity_rps / kRotorToSensor, 1e-9);
      EXPECT_NEAR(s.sensors[0].velocity_rps,
                  s.motors[0].velocity_rps * kSensorToMechanism, 1e-9);
      EXPECT_NEAR(s.motors[0].position_rot,
                  s.motors[1].position_rot / kTotalRatio +
                      kOffsetRot / kSensorToMechanism,
                  1e-9);
      EXPECT_NEAR(
          std::remainder(
              s.sensors[0].position_rot -
                  (s.motors[1].position_rot / kRotorToSensor + kOffsetRot),
              1.0),
          0.0, 1e-9);
      EXPECT_NEAR(
          std::remainder(s.sensors[0].position_rot -
                             s.motors[0].position_rot * kSensorToMechanism,
                         1.0),
          0.0, 1e-9);

      // Closed-loop position convergence: 0.6 mech rot -> 1.2 sensor rot ->
      // +0.2 wrapped CANcoder reading.
      ASSERT_TRUE(physics.Configure(cfg));
      std::array<MotorRequest, 2> pos_cmd{{{1, Mode::kPosition, 0, 0.6, 0.0},
                                           {3, Mode::kNeutral, 0, 0.0, 0.0}}};
      ASSERT_TRUE(physics.Apply(pos_cmd));
      StepBackend(physics, s, now_us, 5000, 600);
      EXPECT_NEAR(s.motors[0].position_rot, 0.6, 0.01);
      EXPECT_NEAR(s.sensors[0].position_rot, 0.2, 0.02);
      EXPECT_NEAR(
          std::remainder(s.sensors[0].position_rot -
                             s.motors[0].position_rot * kSensorToMechanism,
                         1.0),
          0.0, 1e-9);

      // The soft limit gates output at 0.45 mech rot (0.90 sensor rot),
      // judged in the mechanism frame through the ratio and offset, and the
      // CANcoder reads the mechanism position times the ratio, wrapped.
      Config limited = cfg;
      limited.motors[0].soft_limits = true;
      limited.motors[0].reverse_limit_rot = -0.4;
      limited.motors[0].forward_limit_rot = 0.45;
      ASSERT_TRUE(physics.Configure(limited));
      std::array<MotorRequest, 2> drive_cmd{
          {{1, Mode::kVoltage, 0, 2.0, 0.0}, {3, Mode::kNeutral, 0, 0.0, 0.0}}};
      ASSERT_TRUE(physics.Apply(drive_cmd));
      const LastDriven last = StepUntilNeutral(physics, s, now_us, 0, 400);
      EXPECT_LT(last.before_rot, 0.45);
      EXPECT_GE(last.at_rot, 0.45);
      EXPECT_NEAR(
          std::remainder(s.sensors[0].position_rot -
                             s.motors[0].position_rot * kSensorToMechanism,
                         1.0),
          0.0, 1e-9);
    }

    // SimBackend: resting offset divided by S, velocity and position mirrored
    // onto sensor shaft (* S).
    {
      SimBackend ideal;
      ASSERT_TRUE(ideal.Configure(cfg));
      State s{};
      uint64_t now_us = 0;
      StepBackend(ideal, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot,
                       kOffsetRot / kSensorToMechanism);
      EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, kOffsetRot);

      std::array<MotorRequest, 2> vel_cmd{{{1, Mode::kVelocity, 0, 2.0, 0.0},
                                           {3, Mode::kNeutral, 0, 0.0, 0.0}}};
      ASSERT_TRUE(ideal.Apply(vel_cmd));
      StepBackend(ideal, s, now_us, 100000, 1);  // +0.2 mech rot -> 0.325
      EXPECT_NEAR(s.motors[0].position_rot, 0.325, 1e-9);
      EXPECT_DOUBLE_EQ(s.motors[0].velocity_rps, 2.0);
      EXPECT_NEAR(s.sensors[0].position_rot, -0.35, 1e-9);  // wrap(0.65)
      EXPECT_DOUBLE_EQ(s.sensors[0].velocity_rps, 4.0);

      std::array<MotorRequest, 2> pos_cmd{{{1, Mode::kPosition, 0, 0.6, 0.0},
                                           {3, Mode::kNeutral, 0, 0.0, 0.0}}};
      ASSERT_TRUE(ideal.Apply(pos_cmd));
      StepBackend(ideal, s, now_us, 5000, 1);
      EXPECT_DOUBLE_EQ(s.motors[0].position_rot, 0.6);
      EXPECT_NEAR(s.sensors[0].position_rot, 0.2, 1e-9);  // wrap(1.2)
      EXPECT_DOUBLE_EQ(s.sensors[0].velocity_rps, 0.0);
    }
  }
}

// REQ-CONTRACT-32, REQ-DEV-10: On a slow-status bus (status_hz = 10 Hz,
// DiagnosticMaxAgeUs = 250 ms), HeldSample keeps limit-switch flags and
// frozen effort fields (voltage, stator/supply current) past 50 ms until
// 250 ms, then clears limit flags and zeroes frozen effort fields at 250 ms
// while keeping temperature until kTemperatureMaxAgeUs (500 ms).
TEST(SimBelievability, LowStatusHzHeldSampleScalesDiagnosticMaxAge) {
  Config c = SingleMotorConfig();
  c.command_timeout_us = 500'000;
  c.status_hz = 10.0;
  const uint64_t diag_max_us = DiagnosticMaxAgeUs(c.status_hz);
  ASSERT_EQ(diag_max_us, 250'000u);

  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(c));
  rig.backend.SetForwardLimitPressed(1, true);
  // Reverse voltage is not blocked by the pressed forward switch, so voltage
  // and currents are non-zero before freezing.
  ASSERT_TRUE(rig.Apply(Voltage(1, -6.0)));
  constexpr uint64_t kLastReadUs = 5000;
  ASSERT_TRUE(rig.ReadAt(kLastReadUs));
  ASSERT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  ASSERT_LT(rig.state.motors[0].voltage, -1.0);
  ASSERT_GT(rig.state.motors[0].stator_current_a, 1.0);
  ASSERT_GT(rig.state.motors[0].supply_current_a, 0.1);

  // Frozen feedback: past 50 ms but below 250 ms, diagnostics stay held.
  rig.backend.FreezeFeedback(1);
  for (const uint64_t age_us : {kFaultFieldMaxAgeUs, diag_max_us - 1}) {
    SCOPED_TRACE(age_us);
    ASSERT_TRUE(rig.ReadAt(kLastReadUs + age_us));
    EXPECT_TRUE(rig.state.motors[0].valid);
    EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
    EXPECT_LT(rig.state.motors[0].voltage, -1.0);
    EXPECT_GT(rig.state.motors[0].stator_current_a, 1.0);
    EXPECT_GT(rig.state.motors[0].supply_current_a, 0.1);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);
  }
  ASSERT_TRUE(rig.ReadAt(kLastReadUs + diag_max_us));
  EXPECT_TRUE(rig.state.motors[0].valid);
  EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].voltage, 0.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].stator_current_a, 0.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].supply_current_a, 0.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 25.0);

  ASSERT_TRUE(rig.ReadAt(kLastReadUs + kTemperatureMaxAgeUs));
  EXPECT_DOUBLE_EQ(rig.state.motors[0].temperature_c, 0.0);

  // Disconnected feedback uses the same DiagnosticMaxAgeUs bound for limits.
  rig.backend.UnfreezeFeedback(1);
  const uint64_t reconnect_us = kLastReadUs + kTemperatureMaxAgeUs + 5000;
  ASSERT_TRUE(rig.ReadAt(reconnect_us));
  ASSERT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  rig.backend.SetMotorConnected(1, false);
  EXPECT_FALSE(rig.ReadAt(reconnect_us + diag_max_us - 1));
  EXPECT_FALSE(rig.state.motors[0].valid);
  EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
  EXPECT_FALSE(rig.ReadAt(reconnect_us + diag_max_us));
  EXPECT_FALSE(rig.state.motors[0].valid);
  EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
}

// REQ-DEV-55: Opt-in [simulation.noise] uses deterministic SplitMix64 +
// Box-Muller sampling (same seed -> bit-identical readings, different seed ->
// distinct readings), injects gyro rate noise and bias walk without altering
// truth(), adds encoder position/velocity noise across motors/CANcoders/RIO
// encoders, and holds CAN status frames with growing position_age_us and
// velocity_age_us when can_status_jitter_us > 0.
TEST(SimPhysics, NoiseModelDeterministicSeedGyroEncoderAndCanJitter) {
  auto make_cfg = [] {
    Config cfg = SingleMotorConfig();
    cfg.status_hz = 200.0;  // 5000 us nominal CAN frame period.
    cfg.sensors.push_back(PigeonSensor(10, "gyro", 10));
    cfg.sensors.push_back(CancoderSensor(11, "steer_encoder", 11));
    cfg.encoders.push_back(EncoderConfig{.id = 20,
                                         .name = "rio_enc",
                                         .kind = EncoderKind::kQuadrature,
                                         .dio_a = 1,
                                         .dio_b = 2});
    return cfg;
  };

  const sim::NoiseModel noise{
      .seed = 42,
      .can_status_jitter_us = 3500,
      .gyro_rate_noise_radps = 0.05,
      .gyro_bias_walk_radps_per_sqrt_s = 0.02,
      .encoder_position_noise_rot = 0.005,
      .encoder_velocity_noise_rps = 0.05,
  };

  auto run_trace = [&](const sim::NoiseModel& model) {
    PhysicsRig rig;
    rig.backend.SetNoiseModel(model);
    EXPECT_TRUE(rig.Configure(make_cfg()));
    rig.backend.SetEncoder(20, 1.25, 3.5);
    EXPECT_TRUE(rig.Apply(Voltage(1, 4.0)));
    std::vector<State> trace;
    for (int i = 0; i < 40; ++i) {
      rig.Step(1, 2500);
      trace.push_back(rig.state);
    }
    return std::pair{trace, rig.backend.truth()};
  };

  const auto [trace_a, truth_a] = run_trace(noise);
  const auto [trace_b, truth_b] = run_trace(noise);
  sim::NoiseModel other_seed = noise;
  other_seed.seed = 99;
  const auto [trace_c, truth_c] = run_trace(other_seed);

  // Bit-identical across runs with identical seed.
  ASSERT_EQ(trace_a.size(), trace_b.size());
  for (std::size_t i = 0; i < trace_a.size(); ++i) {
    EXPECT_DOUBLE_EQ(trace_a[i].motors[0].position_rot,
                     trace_b[i].motors[0].position_rot);
    EXPECT_DOUBLE_EQ(trace_a[i].motors[0].velocity_rps,
                     trace_b[i].motors[0].velocity_rps);
    EXPECT_EQ(trace_a[i].motors[0].position_age_us,
              trace_b[i].motors[0].position_age_us);
    EXPECT_EQ(trace_a[i].motors[0].velocity_age_us,
              trace_b[i].motors[0].velocity_age_us);
    EXPECT_DOUBLE_EQ(trace_a[i].sensors[0].position_rot,
                     trace_b[i].sensors[0].position_rot);
    EXPECT_DOUBLE_EQ(trace_a[i].sensors[0].velocity_rps,
                     trace_b[i].sensors[0].velocity_rps);
    EXPECT_EQ(trace_a[i].sensors[0].position_age_us,
              trace_b[i].sensors[0].position_age_us);
    EXPECT_DOUBLE_EQ(trace_a[i].sensors[1].position_rot,
                     trace_b[i].sensors[1].position_rot);
    EXPECT_DOUBLE_EQ(trace_a[i].encoders[0].position_rot,
                     trace_b[i].encoders[0].position_rot);
    EXPECT_DOUBLE_EQ(trace_a[i].encoders[0].velocity_rps,
                     trace_b[i].encoders[0].velocity_rps);
  }

  // Noise never alters physical ground truth.
  EXPECT_DOUBLE_EQ(truth_a.yaw_rad, 0.0);
  EXPECT_DOUBLE_EQ(truth_a.omega_radps, 0.0);
  EXPECT_DOUBLE_EQ(truth_c.yaw_rad, 0.0);

  // Different seed produces distinct samples; noise & CAN jitter are active.
  bool saw_gyro_noise = false;
  bool saw_seed_diff = false;
  bool saw_motor_held = false;
  bool saw_sensor_held = false;
  bool saw_rio_enc_noise = false;
  for (std::size_t i = 1; i < trace_a.size(); ++i) {
    if (trace_a[i].sensors[0].velocity_rps != 0.0) saw_gyro_noise = true;
    if (trace_a[i].motors[0].position_rot !=
        trace_c[i].motors[0].position_rot) {
      saw_seed_diff = true;
    }
    if (trace_a[i].motors[0].position_rot ==
            trace_a[i - 1].motors[0].position_rot &&
        trace_a[i].motors[0].position_age_us >
            trace_a[i - 1].motors[0].position_age_us) {
      saw_motor_held = true;
      EXPECT_EQ(trace_a[i].motors[0].position_age_us,
                trace_a[i].motors[0].velocity_age_us);
    }
    if (trace_a[i].sensors[0].position_rot ==
            trace_a[i - 1].sensors[0].position_rot &&
        trace_a[i].sensors[0].position_age_us >
            trace_a[i - 1].sensors[0].position_age_us) {
      saw_sensor_held = true;
      EXPECT_EQ(trace_a[i].sensors[0].position_age_us,
                trace_a[i].sensors[0].velocity_age_us);
    }
    // CANcoder absolute position stays wrapped inside [-0.5, 0.5).
    EXPECT_GE(trace_a[i].sensors[1].position_rot, -0.5);
    EXPECT_LT(trace_a[i].sensors[1].position_rot, 0.5);
    if (trace_a[i].encoders[0].position_rot != 1.25 ||
        trace_a[i].encoders[0].velocity_rps != 3.5) {
      saw_rio_enc_noise = true;
    }
  }
  EXPECT_TRUE(saw_gyro_noise);
  EXPECT_TRUE(saw_seed_diff);
  EXPECT_TRUE(saw_motor_held);
  EXPECT_TRUE(saw_sensor_held);
  EXPECT_TRUE(saw_rio_enc_noise);

  // Default zero noise produces zero CAN ages and exact unperturbed readings.
  const auto [clean, clean_truth] = run_trace(sim::NoiseModel{});
  EXPECT_DOUBLE_EQ(clean_truth.yaw_rad, 0.0);
  for (const auto& st : clean) {
    EXPECT_EQ(st.motors[0].position_age_us, 0u);
    EXPECT_EQ(st.motors[0].velocity_age_us, 0u);
    EXPECT_EQ(st.sensors[0].position_age_us, 0u);
    EXPECT_DOUBLE_EQ(st.sensors[0].position_rot, 0.0);
    EXPECT_DOUBLE_EQ(st.sensors[0].velocity_rps, 0.0);
    EXPECT_DOUBLE_EQ(st.encoders[0].position_rot, 1.25);
    EXPECT_DOUBLE_EQ(st.encoders[0].velocity_rps, 3.5);
  }
}

// REQ-DEV-10, REQ-DEV-26, REQ-DEV-53: A 2 deg module steer misalignment at
// driving speed must produce dt-independent acceleration across dt in
// [1 ms, 20 ms] (< 2% divergence) without false wheel spinout from 1/h scrub
// impulses.
TEST(SimBelievability,
     MisalignedSwerveModulesAreStepSizeInvariantWithoutFalseSpinout) {
  constexpr double kGear = 6.75;
  constexpr double kWheelRadiusM = sim::PhysicsOptions::kDefaultWheelRadiusM;
  constexpr double kMassKg = 60.0;
  constexpr double kMoiKgM2 = 6.0;
  constexpr double kMu = 1.1;
  constexpr double kStatorLimitA = 55.0;
  constexpr double kSupplyLimitA = 400.0;
  constexpr double kMisalignRot = 2.0 / 360.0;
  constexpr double kWindowS = 0.04;

  auto run_window = [&](uint64_t step_us) {
    Config cfg;
    cfg.commissioned = true;
    cfg.command_timeout_us = kDefaultCommandTimeoutUs;
    for (std::size_t i = 0; i < kSwerveCornerNames.size(); ++i) {
      auto drive = TestMotor(static_cast<uint16_t>(2 * i + 1), "drive",
                             static_cast<int>(2 * i + 1));
      drive.name = std::string(kSwerveCornerNames[i]) + "_drive";
      drive.sensor_to_mechanism_ratio = kGear;
      drive.stator_limit_a = kStatorLimitA;
      drive.supply_limit_a = kSupplyLimitA;
      drive.max_voltage = 12.0;

      auto steer = TestMotor(static_cast<uint16_t>(2 * i + 2), "steer",
                             static_cast<int>(2 * i + 2));
      steer.name = std::string(kSwerveCornerNames[i]) + "_steer";
      steer.continuous_wrap = true;
      steer.slots[0].p = 60.0;
      steer.slots[0].d = 0.6;
      steer.stator_limit_a = 80.0;
      steer.supply_limit_a = 80.0;

      cfg.motors.push_back(drive);
      cfg.motors.push_back(steer);
    }
    cfg.sensors.push_back(PigeonSensor(20, "imu", 30));

    PhysicsRig rig;
    rig.backend.SetChassisDynamics({.mass_kg = kMassKg,
                                    .moment_of_inertia_kg_m2 = kMoiKgM2,
                                    .traction_coefficient = kMu});
    EXPECT_TRUE(rig.Configure(cfg));

    // Accelerate identically to ~3.0 m/s along +x with wheels aligned at 0 deg.
    std::array<MotorRequest, kMaxMotors> cmd{};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i] = Voltage(static_cast<uint16_t>(2 * i + 1), 12.0);
      cmd[2 * i + 1] = PositionReq(static_cast<uint16_t>(2 * i + 2), 0.0);
    }
    EXPECT_TRUE(rig.Apply(cmd));
    rig.Step(1);
    for (int step = 0; step < 120 && rig.backend.truth().vx_mps < 3.0; ++step) {
      rig.Step(1);
    }
    EXPECT_GT(rig.backend.truth().vx_mps, 2.9);

    // Introduce symmetric +-2 deg module misalignment (FL/RR +2 deg, FR/RL
    // -2 deg) so the chassis sustains a genuine ~2 deg lateral slip angle on
    // every wheel throughout the test window without steering into it, then
    // hold the azimuths in brake neutral while comparing dt = 1, 5, 20 ms.
    const std::array<double, 4> toe_rot{kMisalignRot, -kMisalignRot,
                                        -kMisalignRot, kMisalignRot};
    for (std::size_t i = 0; i < 4; ++i) {
      cmd[2 * i + 1] =
          PositionReq(static_cast<uint16_t>(2 * i + 2), toe_rot[i]);
    }
    EXPECT_TRUE(rig.Apply(cmd));
    rig.Step(30, 1000);  // Identical 30 ms settle into +-2 deg azimuths.
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_NEAR(rig.state.motors[2 * i + 1].position_rot, toe_rot[i], 3e-4);
      cmd[2 * i + 1] = {static_cast<uint16_t>(2 * i + 2), Mode::kNeutral, 0,
                        0.0, 0.0};
    }
    EXPECT_TRUE(rig.Apply(cmd));

    const double start_angle_rad = rig.state.motors[1].position_rot * kTauRad;
    const double start_v_lat =
        std::abs(-rig.backend.truth().vx_mps * std::sin(start_angle_rad) +
                 rig.backend.truth().vy_mps * std::cos(start_angle_rad));
    EXPECT_GT(start_v_lat, 0.08);

    const double vx0 = rig.backend.truth().vx_mps;
    const int steps = static_cast<int>(
        std::llround(kWindowS * 1e6 / static_cast<double>(step_us)));
    rig.Step(steps, step_us);
    const double ax_avg = (rig.backend.truth().vx_mps - vx0) / kWindowS;
    const double angle_rad = rig.state.motors[1].position_rot * kTauRad;
    const double v_long = rig.backend.truth().vx_mps * std::cos(angle_rad) +
                          rig.backend.truth().vy_mps * std::sin(angle_rad);
    const double enc_mps =
        rig.state.motors[0].velocity_rps * kTauRad * kWheelRadiusM;
    return std::pair{ax_avg, std::abs(enc_mps - v_long)};
  };

  const auto [ax_1ms, slip_1ms] = run_window(1000);
  const auto [ax_5ms, slip_5ms] = run_window(5000);
  const auto [ax_20ms, slip_20ms] = run_window(20000);
  EXPECT_GT(ax_1ms, 3.0);
  EXPECT_GT(ax_5ms, 3.0);
  EXPECT_GT(ax_20ms, 3.0);
  EXPECT_LT(std::abs(ax_5ms - ax_20ms) / std::max(std::abs(ax_5ms), 1e-6),
            0.02);
  EXPECT_LT(std::abs(ax_1ms - ax_20ms) / std::max(std::abs(ax_1ms), 1e-6),
            0.02);
  // No false wheel spinout at 2 deg misalignment under 55 A drive.
  EXPECT_LT(slip_1ms, 1e-3);
  EXPECT_LT(slip_5ms, 1e-3);
  EXPECT_LT(slip_20ms, 1e-3);
}

}  // namespace
}  // namespace talos::hardware
