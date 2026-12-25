// Core PhysicsSimBackend tests: motor diagnostics, gravity feedforward,
// voltage ceilings, followers, limit switches, restoring-chain invalidation,
// power health, and non-finite/bounds hardening.
// All tests step an explicit sim clock; no wall-clock, no sockets, no live sim.
#include "sim_physics.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "config_wire.h"
#include "gateway.h"
#include "sim_backend.h"
#include "sim_physics_test_support.h"

namespace talos::hardware {
namespace {

using namespace sim_physics_test;  // NOLINT(google-build-using-namespace)

TEST(SimMotorDiagnostics, AmbientAndEffortPlaceholdersAcrossNeutral) {
  auto cfg = SingleMotorConfig();
  cfg.motors[0].supply_limit_a = 40.0;
  SimBackend ideal;
  PhysicsSimBackend physics;
  for (Backend* backend :
       {static_cast<Backend*>(&ideal), static_cast<Backend*>(&physics)}) {
    ASSERT_TRUE(backend->Configure(cfg));
    std::array<MotorRequest, 1> command{{{1, Mode::kVoltage, 0, 6.0, 0.0}}};
    ASSERT_TRUE(backend->Apply(command));
    State state;
    state.motor_count = 1;
    uint64_t now_us = 0;
    StepBackend(*backend, state, now_us, 5000, 2);
    EXPECT_DOUBLE_EQ(state.motors[0].temperature_c, 25.0);
    if (backend == &ideal) {
      EXPECT_DOUBLE_EQ(state.motors[0].supply_current_a, 20.0);
    } else {
      EXPECT_GT(state.motors[0].supply_current_a, 0.0);
      EXPECT_LE(state.motors[0].supply_current_a, 40.0);
      // At 6 V command on a 12.6 V bus, step-down power conservation keeps
      // battery draw strictly below winding (stator) current.
      EXPECT_LT(state.motors[0].supply_current_a,
                state.motors[0].stator_current_a);
    }
    backend->Neutral();
    StepBackend(*backend, state, now_us, 5000, 1);
    EXPECT_DOUBLE_EQ(state.motors[0].temperature_c, 25.0);
    EXPECT_DOUBLE_EQ(state.motors[0].supply_current_a, 0.0);
  }
}

TEST(SimGravity, ClosedLoopUsesSelectedSlotAndMechanismAngle) {
  MotorConfig cfg = TestMotor(1, "arm", 1);
  cfg.slots[1].g = 3.0;
  for (const auto mode :
       {Mode::kVelocity, Mode::kPosition, Mode::kMotionMagic}) {
    MotorRequest req{1, mode, 1, 0.0, 0.5};
    for (const double position : {0.0, 0.25, 0.5, 0.75, 1.0}) {
      double volts = 0.0;
      cfg.slots[1].gravity_type = GravityType::kElevatorStatic;
      ASSERT_TRUE(sim::DriveVoltage(req, cfg, position, 0.0, 12.0, volts));
      EXPECT_DOUBLE_EQ(volts, 3.5);
      cfg.slots[1].gravity_type = GravityType::kArmCosine;
      ASSERT_TRUE(sim::DriveVoltage(req, cfg, position, 0.0, 12.0, volts));
      EXPECT_NEAR(volts, 0.5 + 3.0 * std::cos(position * kTauRad), 1e-12);
    }
    req.slot = 0;
    double volts = 0.0;
    ASSERT_TRUE(sim::DriveVoltage(req, cfg, 0.0, 0.0, 12.0, volts));
    EXPECT_DOUBLE_EQ(volts, 0.5);
  }
}

// A velocity request whose feedforward alone (slot v times demand) exceeds
// max_voltage applies max_voltage, as the Talon's peak voltage holds
// VelocityVoltage: 0.1 V/rps at ±30 rps asks ±3 V of a 2 V motor.
// REQ-DEV-10
TEST(SimVoltageCeiling, VelocityIsClampedToMaxVoltage) {
  MotorConfig cfg = TestMotor(1, "roller", 1);
  cfg.max_voltage = 2.0;
  cfg.slots[0].v = 0.1;
  for (const double sign : {1.0, -1.0}) {
    const MotorRequest req{1, Mode::kVelocity, 0, sign * 30.0, 0.0};
    double volts = 0.0;
    ASSERT_TRUE(sim::DriveVoltage(req, cfg, 0.0, 0.0, 12.0, volts));
    EXPECT_DOUBLE_EQ(volts, sign * 2.0);
  }
}

TEST(SimGravity, ProfiledMotionMagicIncludesGravityAndClampsVoltage) {
  for (const auto type :
       {GravityType::kElevatorStatic, GravityType::kArmCosine}) {
    auto cfg = SingleMotorConfig();
    cfg.motors[0].slots[0].g = 20.0;
    cfg.motors[0].slots[0].gravity_type = type;
    cfg.motors[0].cruise_velocity_rps = 1.0;
    cfg.motors[0].acceleration_rps2 = 2.0;
    cfg.motors[0].max_voltage = 5.0;
    // Above stall so max_voltage, not current limiting, is the binding clamp.
    cfg.motors[0].stator_limit_a = 400.0;
    cfg.motors[0].supply_limit_a = 400.0;
    PhysicsSimBackend backend;
    ASSERT_TRUE(backend.Configure(cfg));
    std::array<MotorRequest, kMaxMotors> commands{};
    commands[0] = {1, Mode::kMotionMagic, 0, 1.0, 0.0};
    ASSERT_TRUE(backend.Apply(commands));
    backend.Step(0.001);
    EXPECT_DOUBLE_EQ(backend.applied_voltage(0), 5.0);
    backend.Neutral();
    backend.Step(0.001);
    EXPECT_DOUBLE_EQ(backend.applied_voltage(0), 0.0);
  }
}

TEST(SimFollowers, PhysicsResolvesOrderOppositionAndNeutral) {
  for (const bool follower_first : {false, true}) {
    for (const bool oppose : {false, true}) {
      auto cfg = SingleMotorConfig();
      // Above stall so duty scaling to 0.5 * supply_v is not current-limited.
      cfg.motors[0].stator_limit_a = 400.0;
      cfg.motors[0].supply_limit_a = 400.0;
      auto follower = TestMotor(2, "follower", 2);
      follower.master_id = 1;
      follower.oppose_master = oppose;
      follower.stator_limit_a = 400.0;
      follower.supply_limit_a = 400.0;
      cfg.motors.push_back(follower);
      if (follower_first) std::swap(cfg.motors[0], cfg.motors[1]);
      const std::size_t master = follower_first ? 1 : 0;
      const std::size_t slave = 1 - master;
      PhysicsSimBackend backend;
      ASSERT_TRUE(backend.Configure(cfg));
      std::array<MotorRequest, kMaxMotors> commands{};
      commands[master] = Duty(1, 0.5);
      commands[slave] = Duty(2, -0.9);  // Followers ignore independent demands.
      ASSERT_TRUE(backend.Apply(commands));
      backend.Step(0.005);
      const double half = 0.5 * kSimRestingSupplyV;  // Duty scales the bus.
      EXPECT_DOUBLE_EQ(backend.applied_voltage(master), half);
      EXPECT_DOUBLE_EQ(backend.applied_voltage(slave), oppose ? -half : half);
      State state{};
      ASSERT_TRUE(backend.Read(state));
      EXPECT_DOUBLE_EQ(state.motors[slave].velocity_rps,
                       state.motors[master].velocity_rps * (oppose ? -1 : 1));
      backend.SetMotorConnected(1, false);
      backend.Step(0.005);
      EXPECT_DOUBLE_EQ(backend.applied_voltage(slave), 0.0);
      backend.SetMotorConnected(1, true);
      commands[master] = {};
      ASSERT_TRUE(backend.Apply(commands));
      backend.Step(0.005);
      EXPECT_DOUBLE_EQ(backend.applied_voltage(slave), 0.0);
      commands[master] = Duty(1, 0.5);
      ASSERT_TRUE(backend.Apply(commands));
      backend.Step(0.005);
      backend.Neutral();
      backend.Step(0.005);
      EXPECT_DOUBLE_EQ(backend.applied_voltage(slave), 0.0);
    }
  }
}

TEST(SimFollowers, InvalidRemoteMasterFeedbackNeutralizesFollower) {
  auto cfg = SingleMotorConfig();
  cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
  cfg.motors[0].feedback_sensor_id = 99;  // Missing sensor is invalid.
  auto follower = TestMotor(2, "follower", 2);
  follower.master_id = 1;
  cfg.motors.push_back(follower);
  PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(cfg));
  std::array<MotorRequest, kMaxMotors> commands{};
  commands[0] = Duty(1, 0.5);
  ASSERT_TRUE(backend.Apply(commands));
  backend.Step(0.005);
  EXPECT_DOUBLE_EQ(backend.applied_voltage(0), 0.0);
  EXPECT_DOUBLE_EQ(backend.applied_voltage(1), 0.0);
}

TEST(SimFollowers, IdealMirrorsPositionVelocityAndNeutralInEitherOrder) {
  for (const bool follower_first : {false, true}) {
    for (const bool oppose : {false, true}) {
      auto cfg = SingleMotorConfig();
      auto follower = TestMotor(2, "follower", 2);
      follower.master_id = 1;
      follower.oppose_master = oppose;
      cfg.motors.push_back(follower);
      if (follower_first) std::swap(cfg.motors[0], cfg.motors[1]);
      const std::size_t master = follower_first ? 1 : 0;
      const std::size_t slave = 1 - master;
      const double sign = oppose ? -1.0 : 1.0;
      SimBackend backend;
      ASSERT_TRUE(backend.Configure(cfg));
      std::array<MotorRequest, kMaxMotors> commands{};
      commands[master] = {1, Mode::kPosition, 0, 2.0, 0.0};
      commands[slave] = Duty(2, 1.0);
      ASSERT_TRUE(backend.Apply(commands));
      State state{};
      state.sample_time_us = 1000;
      ASSERT_TRUE(backend.Read(state));
      EXPECT_DOUBLE_EQ(state.motors[slave].position_rot, 2.0 * sign);
      commands[master] = {1, Mode::kVelocity, 0, 3.0, 0.0};
      ASSERT_TRUE(backend.Apply(commands));
      state.sample_time_us += 10000;
      ASSERT_TRUE(backend.Read(state));
      EXPECT_DOUBLE_EQ(state.motors[slave].velocity_rps, 3.0 * sign);
      EXPECT_DOUBLE_EQ(state.motors[slave].position_rot,
                       state.motors[master].position_rot * sign);
      backend.Neutral();
      state.sample_time_us += 10000;
      ASSERT_TRUE(backend.Read(state));
      EXPECT_DOUBLE_EQ(state.motors[slave].velocity_rps, 0.0);
    }
  }
}

// The RoboRIO reports a CANcoder's absolute position in [-0.5, 0.5)
// rotations (CANcoderAbsoluteRot); the ideal backend's CANcoder, which
// mirrors its motor's position, wraps the same way, so an absolute-homing
// node under sim_gateway sees the reading the robot gives.
// REQ-DEV-05
TEST(SimBackend, CancoderReadsItsAbsolutePositionWrapped) {
  auto cfg = SingleMotorConfig();
  cfg.sensors.push_back({2, "angle", SensorKind::kCANcoder, 2, "can_s2"});
  cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
  cfg.motors[0].feedback_sensor_id = 2;
  SimBackend backend;
  ASSERT_TRUE(backend.Configure(cfg));
  for (const auto& [demand, reported] :
       {std::pair{0.25, 0.25}, std::pair{0.75, -0.25}, std::pair{0.5, -0.5},
        std::pair{-0.75, 0.25}, std::pair{2.25, 0.25}}) {
    SCOPED_TRACE(demand);
    std::array<MotorRequest, 1> command{{{1, Mode::kPosition, 0, demand, 0}}};
    ASSERT_TRUE(backend.Apply(command));
    State s{};
    ASSERT_TRUE(backend.Read(s));
    EXPECT_DOUBLE_EQ(s.motors[0].position_rot, demand);  // continuous
    EXPECT_DOUBLE_EQ(s.sensors[0].position_rot, reported);
  }
}

// What each simulated backend's own Read reports for the chain a restore
// reapplies, before the gateway's mask: a motor fed by the reset CANcoder and
// its follower read invalid, zero in every measured field, from
// BeginRestoreAfterReset until a PollRestore that succeeds (through failed
// ones), while an unrelated motor and the CANcoder itself stay valid. The
// gateway tests cannot see this, since the gateway masks the chain anyway.
template <typename Sim>
void CheckRestoringChainReadsInvalid() {
  auto cfg = SingleMotorConfig();
  cfg.sensors.push_back({10, "angle", SensorKind::kCANcoder, 10, "can_s2"});
  cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
  cfg.motors[0].feedback_sensor_id = 10;
  cfg.motors.push_back(TestMotor(2, "follower", 2));
  cfg.motors[1].master_id = 1;
  cfg.motors.push_back(TestMotor(3, "unrelated", 3));
  Sim backend;
  ASSERT_TRUE(backend.Configure(cfg));
  std::array<MotorRequest, 3> command{{{1, Mode::kVoltage, 0, 6.0, 0.0},
                                       {2, Mode::kVoltage, 0, 6.0, 0.0},
                                       {3, Mode::kVoltage, 0, 6.0, 0.0}}};
  ASSERT_TRUE(backend.Apply(command));
  State s;
  s.motor_count = 3;
  s.sensor_count = 1;
  uint64_t now_us = 0;
  StepBackend(backend, s, now_us, 5000, 4);
  for (std::size_t i = 0; i < 3; ++i) ASSERT_TRUE(s.motors[i].valid) << i;
  const auto expect_chain_invalid = [&s](const char* phase) {
    for (std::size_t i = 0; i < 2; ++i) {
      SCOPED_TRACE(testing::Message() << phase << ", motor " << i);
      EXPECT_FALSE(s.motors[i].valid);
      EXPECT_EQ(s.motors[i].position_rot, 0.0);
      EXPECT_EQ(s.motors[i].velocity_rps, 0.0);
      EXPECT_EQ(s.motors[i].voltage, 0.0);
      EXPECT_EQ(s.motors[i].stator_current_a, 0.0);
      EXPECT_EQ(s.motors[i].supply_current_a, 0.0);
    }
    EXPECT_TRUE(s.motors[2].valid) << phase;
    EXPECT_TRUE(s.sensors[0].valid) << phase;
  };
  const std::array<uint16_t, 1> reset{10};
  backend.BeginRestoreAfterReset(reset);
  StepBackend(backend, s, now_us, 5000, 1);
  expect_chain_invalid("restoring");
  backend.SetRestoreFails(true);
  EXPECT_EQ(backend.PollRestore(), Backend::RestoreStatus::kFailed);
  StepBackend(backend, s, now_us, 5000, 1);
  expect_chain_invalid("after a failed restore");
  backend.SetRestoreFails(false);
  EXPECT_EQ(backend.PollRestore(), Backend::RestoreStatus::kDone);
  StepBackend(backend, s, now_us, 5000, 1);
  for (std::size_t i = 0; i < 3; ++i) EXPECT_TRUE(s.motors[i].valid) << i;
}

// REQ-DEV-24
TEST(SimBackend, ReadReportsTheRestoringChainInvalid) {
  CheckRestoringChainReadsInvalid<SimBackend>();
}

// REQ-DEV-24
TEST(PhysicsSimBackend, ReadReportsTheRestoringChainInvalid) {
  CheckRestoringChainReadsInvalid<PhysicsSimBackend>();
}

template <typename Sim>
void CheckPowerHealth() {
  Sim backend;
  Gateway gateway{SingleMotorConfig(), backend, 1};
  gateway.Tick(1000, false);
  // One bus, "can_s2", simulated: its slot in every State.
  const CanBusSample simulated{.read_state = CanBusReadState::kSimulated};
  EXPECT_EQ(gateway.snapshot().health,
            (HealthSample{true, kSimRestingSupplyV, false, 1, 0, simulated}));
  backend.SetPowerHealth(6.5, true);
  gateway.Tick(2000, true);
  EXPECT_EQ(gateway.snapshot().health,
            (HealthSample{true, 6.5, true, 1, 0, simulated}));
  // Health remains observable without a live command, including
  // timeout/disable.
  gateway.Tick(200000, true);
  EXPECT_TRUE(gateway.snapshot().health.brownout);
  EXPECT_EQ(gateway.snapshot().flags & kCommandActive, 0u);
  gateway.Tick(201000, false);
  EXPECT_DOUBLE_EQ(gateway.snapshot().health.battery_v, 6.5);
}

TEST(SimHealth, PowerVisibleWhileDisabledAndStale) {
  CheckPowerHealth<SimBackend>();
  CheckPowerHealth<PhysicsSimBackend>();
}

// Stator current is the winding model, (applied volts - back-EMF) / R with
// R = 12 V / the motor type's stall current, with LimitWindingVoltage enforcing
// stator_limit_a within the voltage ceiling: a stalled rotor draws
// stall_current / 12 per volt (a 1 V homing push into a stop reads loaded), one
// at its free speed for the applied volts draws none, and 12 V at half the 12 V
// free speed draws half the stall current.
TEST(SimMotorDiagnostics, StatorCurrentIsTheWindingModel) {
  struct Case {
    MotorType type;
    double stall_a;
  };
  for (const Case c :
       {Case{MotorType::kKrakenX60, 366.0}, Case{MotorType::kKrakenX44, 275.0},
        Case{MotorType::kFalcon500, 257.0}}) {
    SCOPED_TRACE(c.stall_a);
    auto cfg = SingleMotorConfig();
    cfg.motors[0].stator_limit_a = 1000.0;  // above stall: unclamped
    cfg.motors[0].supply_limit_a = 1000.0;
    cfg.motors[0].motor_type.value = c.type;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(Voltage(1, 1.0)));
    rig.Step(1);  // the first Read: at rest
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, c.stall_a / 12.0, 1e-9);
    ASSERT_TRUE(rig.Apply(Voltage(1, 6.0)));
    rig.Step(400);  // 2 s: free speed for 6 V
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 0.0, 0.01 * c.stall_a);
    ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(1, 1);  // 1 us later: still that speed
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, c.stall_a / 2.0,
                0.01 * c.stall_a);
  }
  auto cfg = SingleMotorConfig();
  cfg.motors[0].stator_limit_a = 80.0;
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
  rig.Step(1);
  EXPECT_NEAR(rig.state.motors[0].stator_current_a, 80.0, 1e-9);
}

// A soft limit is no stop: a motor driven into it goes neutral there, as the
// TalonFX makes output toward a reached limit neutral, so it comes to rest
// past the limit drawing no current, and stall homing cannot use it (a hard
// stop stalls: HardStopsStallWithoutSoftLimitsAndSurviveReconfigure). A
// motor that rests outside its limits when configured is not moved into
// them.
// REQ-DEV-10
TEST(SimMotorDiagnostics, MotorAtASoftLimitIsNeutralNotStalled) {
  auto cfg = SingleMotorConfig();
  cfg.motors[0].soft_limits = true;
  cfg.motors[0].reverse_limit_rot = -1.0;
  cfg.motors[0].forward_limit_rot = 1.0;
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Apply(Voltage(1, 1.0)));
  rig.Step(400);  // 2 s at ~8 rps: at the limit
  EXPECT_GT(rig.state.motors[0].position_rot, 1.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);  // brake: at rest
  EXPECT_DOUBLE_EQ(rig.state.motors[0].voltage, 0.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].stator_current_a, 0.0);

  cfg.motors[0].reverse_limit_rot = 1.5;
  cfg.motors[0].forward_limit_rot = 2.0;
  PhysicsRig outside;
  ASSERT_TRUE(outside.Configure(cfg));
  outside.Step(1);
  EXPECT_DOUBLE_EQ(outside.state.motors[0].position_rot, 0.0);
}

// A torque-current demand passes that stator current through the winding at
// the rotor's speed, in the motor's configured direction, so a free rotor
// accelerates under it and levels at the speed of max_voltage, as
// TorqueCurrentFOC's duty cap (max_voltage over the battery) holds it on the
// robot; the current never exceeds max_torque_current_a. 0 A is zero torque,
// powered: the rotor spins on rather than braking as neutral does.
// REQ-DEV-10
TEST(SimMotorDiagnostics, TorqueCurrentAcceleratesToTheVoltageCeiling) {
  for (const bool inverted : {false, true}) {
    SCOPED_TRACE(inverted);
    auto cfg = SingleMotorConfig();  // Kraken X60, brake
    cfg.motors[0].inverted = inverted;
    cfg.motors[0].foc = true;
    cfg.motors[0].max_torque_current_a = 5.0;
    cfg.motors[0].max_voltage = 4.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, 8.0)));
    rig.Step(1);  // At rest: clamped to 5 A.
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 5.0, 1e-9);
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, 2.0)));
    rig.Step(200);  // 1 s: still accelerating
    EXPECT_GT(rig.state.motors[0].velocity_rps, 1.0);
    EXPECT_LT(rig.state.motors[0].velocity_rps, 30.0);
    EXPECT_GT(rig.state.motors[0].stator_current_a, 1.5);
    EXPECT_LE(rig.state.motors[0].stator_current_a, 2.0 + 1e-9);
    rig.Step(800);  // 5 s: at the 4 V ceiling (Kraken X60 FOC free speed)
    const double ceiling_rps =
        4.0 / 12.0 *
        sim::MotorModelFor(MotorType::kKrakenX60, /*foc=*/true)
            .free_speed_rps_at_12v;
    const double vel_at_ceiling = rig.state.motors[0].velocity_rps;
    EXPECT_NEAR(vel_at_ceiling, ceiling_rps, 0.01 * ceiling_rps);
    EXPECT_NEAR(rig.state.motors[0].voltage, 4.0, 1e-9);
    EXPECT_LE(rig.state.motors[0].stator_current_a, 2.0 + 1e-9);
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, 0.0)));
    rig.Step(200);  // 1 s of zero stator current
    // At 0 A electromagnetic torque, only no-load drag slows the rotor slightly
    // (rather than braking to 0 as Neutral() does on a brake-mode motor).
    EXPECT_GT(rig.state.motors[0].velocity_rps, 0.85 * vel_at_ceiling);
    EXPECT_LT(rig.state.motors[0].velocity_rps, vel_at_ceiling);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 0.0, 1e-9);
  }
}

// The wire config carries no motor type, so a config the bridge pushes to
// sim_gateway that differs from the one it holds reconfigures the physics
// backend with every motor a Kraken X60. Each motor keeps the type of the
// motor of the same name in sim_gateway's own parse: after such a push, a
// Kraken X44 still stalls at the X44's current.
// REQ-DEV-10
TEST(SimMotorDiagnostics, PushedConfigKeepsTheLocalMotorType) {
  auto local = SingleMotorConfig();  // 80 A stator limit: 1 V stays under it
  local.motors[0].motor_type.value = MotorType::kKrakenX44;
  PhysicsRig rig;
  rig.backend.SetLocalMotorTypes(local);  // as sim_gateway does from its parse
  Gateway gateway{rig.backend, 1};
  ASSERT_TRUE(gateway.Reconfigure(local));
  auto pushed = local;
  pushed.motors[0].max_voltage = 11.0;  // differs: Configure runs again
  Config wire;
  ASSERT_TRUE(DeserializeConfig(SerializeConfig(pushed), wire));
  ASSERT_EQ(wire.motors[0].motor_type.value, MotorType::kKrakenX60);
  ASSERT_TRUE(gateway.Reconfigure(wire));
  ASSERT_TRUE(rig.Apply(Voltage(1, 1.0)));
  rig.Step(1);  // the first Read: at rest
  EXPECT_NEAR(rig.state.motors[0].stator_current_a, 275.0 / 12.0, 1e-9);
}

// Under Phoenix 6's Follower request a follower drives in its master's
// configured direction, reversed when opposed; its own Inverted does not
// apply. On one rigid shaft (opposed: mounted against its master) such a
// follower adds its master's torque, so the shaft turns exactly as the
// master alone turns half its inertia; one that took its own Inverted, or
// ignored oppose_master, would fight it. A CANcoder on the master's rotor
// shows the master's physical direction.
// REQ-DEV-10
TEST(SimFollowers, FollowerTakesItsMasterDirectionNotItsOwnInverted) {
  constexpr double kInertia = 0.01;
  const auto make = [](bool master_inverted) {
    Config c = SingleMotorConfig();
    c.motors[0].inverted = master_inverted;
    c.motors[0].stator_limit_a = c.motors[0].supply_limit_a = 0.0;
    c.sensors.push_back(
        {10, "master_encoder", SensorKind::kCANcoder, 20, "can_s2"});
    c.motors[0].feedback = Feedback::kRemoteCANcoder;
    c.motors[0].feedback_sensor_id = 10;
    return c;
  };
  const auto run = [](const Config& c, double inertia) {
    PhysicsSimBackend backend;
    backend.SetMechanisms({{.motor = "roller", .inertia_kg_m2 = inertia}});
    EXPECT_TRUE(backend.Configure(c));
    std::array<MotorRequest, kMaxMotors> cmd{};
    cmd[0] = Duty(1, 0.5);
    cmd[1] = Duty(2, 0.0);  // A follower runs only while not neutral.
    EXPECT_TRUE(backend.Apply(cmd));
    State s{};
    uint64_t now_us = 0;
    StepBackend(backend, s, now_us, 5000, 20);
    return s.sensors[0].velocity_rps;
  };
  for (const bool master_inverted : {false, true}) {
    const double alone_rps = run(make(master_inverted), kInertia / 2.0);
    EXPECT_GT(alone_rps * (master_inverted ? -1.0 : 1.0), 10.0);
    for (const bool follower_inverted : {false, true}) {
      for (const bool oppose : {false, true}) {
        Config c = make(master_inverted);
        auto follower = TestMotor(2, "follower", 2);
        follower.master_id = 1;
        follower.oppose_master = oppose;
        follower.inverted = follower_inverted;
        follower.stator_limit_a = follower.supply_limit_a = 0.0;
        c.motors.push_back(follower);
        EXPECT_NEAR(run(c, kInertia), alone_rps, 1e-9 * std::abs(alone_rps))
            << "master_inverted=" << master_inverted
            << " follower_inverted=" << follower_inverted
            << " oppose=" << oppose;
      }
    }
  }
}

// A pressed switch on the TalonFX's forward input holds forward output
// neutral in every mode (here duty cycle, which soft limits in the gateway do
// not check) while reverse output still drives off it; a disabled input does
// nothing. Forward is the configured positive direction, inverted or not.
// The asserted switch is reported as the FaultField's ForwardHardLimit bit.
TEST(SimLimitSwitches, PressedForwardSwitchStopsOnlyForwardOutput) {
  for (const bool disabled : {false, true}) {
    Config c = SingleMotorConfig();
    c.motors[0].inverted = true;
    if (disabled) c.motors[0].forward_limit_switch = LimitSwitch::kDisabled;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(c));
    rig.backend.SetForwardLimitPressed(1, true);
    ASSERT_TRUE(rig.Apply(Duty(1, 0.5)));
    rig.Step(100);
    if (disabled) {
      EXPECT_GT(rig.backend.applied_voltage(0), 5.0);
      EXPECT_GT(std::abs(rig.state.motors[0].velocity_rps), 10.0);
      EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
      continue;
    }
    EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
    EXPECT_EQ(rig.state.motors[0].fault_flags, kMotorForwardHardLimitFlag);
    EXPECT_FALSE(MotorFaulted(rig.state.motors[0].fault_flags));
    ASSERT_TRUE(rig.Apply(Duty(1, -0.5)));
    rig.Step(100);
    EXPECT_LT(rig.backend.applied_voltage(0), -5.0);
    EXPECT_GT(std::abs(rig.state.motors[0].velocity_rps), 10.0);
    rig.backend.SetForwardLimitPressed(1, false);
    rig.Step(1);
    EXPECT_EQ(rig.state.motors[0].fault_flags, 0u);
  }
}

// A home switch reads closed exactly while the motor's reported position is
// at its point or beyond it, with no hysteresis either way: "bottom"
// (normally open, closed at or below -0.3) and "top" (closed reads true,
// closed at or above 0.25) as the mechanism sweeps down into its -0.3 hard
// stop and back up. At the stop the position is exactly -0.3: "bottom" is
// closed there, and "below" (closed one ulp further down) is open. The
// binding survives a reconfigure, as a config the bridge pushes to
// sim_gateway.
// REQ-DEV-10
TEST(SimLimitSwitches, HomeSwitchClosesAtItsPositionExactly) {
  Config c = SingleMotorConfig();
  for (const auto& [id, name] : {std::pair<uint16_t, const char*>{1, "bottom"},
                                 {2, "top"},
                                 {3, "below"}}) {
    c.digital_inputs.push_back({.id = id, .name = name, .dio = id});
  }
  const double below = std::nextafter(-0.3, -1.0);
  PhysicsRig rig;
  rig.backend.SetHardStops(
      {{.motor = "roller", .min_rot = -0.3, .max_rot = 0.3}});
  rig.backend.SetHomeSwitches(
      {{.input = "bottom", .motor = "roller", .closed_at_rot = -0.3},
       {.input = "top",
        .motor = "roller",
        .closed_at_rot = 0.25,
        .closed_above = true,
        .closed_reads = true},
       {.input = "below", .motor = "roller", .closed_at_rot = below}});
  ASSERT_TRUE(rig.Configure(c));
  int bottom_closed = 0;
  int top_closed = 0;
  const auto sweep = [&](double volts) {
    ASSERT_TRUE(rig.Apply(Voltage(1, volts)));
    for (int i = 0; i < 100; ++i) {  // 0.5 s at about 8 rps: limit to limit
      rig.Step(1);
      const double p = rig.state.motors[0].position_rot;
      EXPECT_EQ(rig.state.digital_inputs[0].value, !(p <= -0.3)) << p;
      EXPECT_EQ(rig.state.digital_inputs[1].value, p >= 0.25) << p;
      EXPECT_EQ(rig.state.digital_inputs[2].value, !(p <= below)) << p;
      bottom_closed += p <= -0.3 ? 1 : 0;
      top_closed += p >= 0.25 ? 1 : 0;
    }
  };
  sweep(-1.0);
  ASSERT_EQ(rig.state.motors[0].position_rot, -0.3);
  EXPECT_FALSE(rig.state.digital_inputs[0].value);  // closed at its point
  EXPECT_TRUE(
      rig.state.digital_inputs[2].value);  // open an ulp short of its point
  sweep(1.0);
  EXPECT_EQ(rig.state.motors[0].position_rot, 0.3);
  EXPECT_GT(bottom_closed, 0);
  EXPECT_GT(top_closed, 0);

  // Reconfigured, the axis restarts at 0, between the switches: open.
  c.motors[0].max_voltage = 11.0;
  ASSERT_TRUE(rig.Configure(c));
  rig.Step(1);
  EXPECT_TRUE(rig.state.digital_inputs[0].value);
  EXPECT_FALSE(rig.state.digital_inputs[1].value);
}

// REQ-DEV-10: At 12 V, each motor type draws its manufacturer stall current at
// rest and its free current at free speed, and supply current obeys power
// conservation |applied_volts * stator_current| / supply_v.
TEST(SimMotorDiagnostics, FreeCurrentAndSupplyCurrentMatchMotorSpecs) {
  struct Spec {
    MotorType type;
    double free_rps;
    double stall_a;
    double free_a;
  };
  for (const Spec s :
       {Spec{MotorType::kKrakenX60, 6000.0 / 60.0, 366.0, 2.0},
        Spec{MotorType::kKrakenX44, 7530.0 / 60.0, 275.0, 2.0},
        Spec{MotorType::kFalcon500, 6380.0 / 60.0, 257.0, 1.5}}) {
    SCOPED_TRACE(s.stall_a);
    auto cfg = SingleMotorConfig();
    cfg.motors[0].motor_type.value = s.type;
    cfg.motors[0].stator_limit_a = 1000.0;
    cfg.motors[0].supply_limit_a = 1000.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(1);  // At rest: 12 V stall.
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, s.stall_a, 1e-9);
    EXPECT_NEAR(rig.state.motors[0].supply_current_a,
                12.0 * s.stall_a / kSimRestingSupplyV, 1e-9);
    rig.Step(400);  // 2 s: 12 V free speed.
    EXPECT_NEAR(rig.state.motors[0].velocity_rps, s.free_rps, 1e-4);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, s.free_a, 1e-3);
    EXPECT_NEAR(rig.state.motors[0].supply_current_a,
                12.0 * s.free_a / kSimRestingSupplyV, 1e-3);
  }
}

// REQ-DEV-10: stator_limit_a feeds back into rotor dynamics by clamping
// effective winding voltage around back-EMF before StepAxis, slowing spin-up
// and capping applied voltage and reported stator current.
TEST(SimMotorDiagnostics, StatorLimitClampsAppliedVoltageAndSlowsSpinUp) {
  auto make_cfg = [](double stator_limit_a) {
    auto cfg = SingleMotorConfig();
    cfg.motors[0].stator_limit_a = stator_limit_a;
    cfg.motors[0].supply_limit_a = 400.0;
    return cfg;
  };
  PhysicsRig tight, loose;
  ASSERT_TRUE(tight.Configure(make_cfg(20.0)));
  ASSERT_TRUE(loose.Configure(make_cfg(200.0)));
  ASSERT_TRUE(tight.Apply(Voltage(1, 12.0)));
  ASSERT_TRUE(loose.Apply(Voltage(1, 12.0)));
  const double r_ohm = 12.0 / 366.0;
  tight.Step(1);  // dt = 0, at rest.
  loose.Step(1);
  EXPECT_NEAR(tight.state.motors[0].voltage, 20.0 * r_ohm, 1e-9);
  EXPECT_NEAR(tight.state.motors[0].stator_current_a, 20.0, 1e-9);
  EXPECT_NEAR(loose.state.motors[0].voltage, 200.0 * r_ohm, 1e-9);
  tight.Step(10);  // 50 ms of acceleration.
  loose.Step(10);
  EXPECT_LT(tight.state.motors[0].velocity_rps,
            loose.state.motors[0].velocity_rps * 0.25);
  EXPECT_LE(tight.state.motors[0].stator_current_a, 20.0 + 1e-9);
  EXPECT_LT(tight.state.motors[0].voltage, 12.0);
}

// REQ-DEV-10: supply_limit_a caps power drawn from the battery consistently
// with applied voltage and stator current, and supply current drops to 0 when
// unpowered or when supply_v <= 0.
TEST(SimMotorDiagnostics, SupplyLimitCapsPowerAndDropsToZeroWhenUnpowered) {
  auto cfg = SingleMotorConfig();
  cfg.motors[0].stator_limit_a = 1000.0;
  cfg.motors[0].supply_limit_a = 15.0;
  PhysicsRig limited, unlimited;
  ASSERT_TRUE(limited.Configure(cfg));
  auto unlimited_cfg = cfg;
  unlimited_cfg.motors[0].supply_limit_a = 400.0;
  ASSERT_TRUE(unlimited.Configure(unlimited_cfg));
  ASSERT_TRUE(limited.Apply(Voltage(1, 12.0)));
  ASSERT_TRUE(unlimited.Apply(Voltage(1, 12.0)));
  limited.Step(1);
  unlimited.Step(1);
  EXPECT_NEAR(limited.state.motors[0].supply_current_a, 15.0, 1e-9);
  EXPECT_NEAR(std::abs(limited.state.motors[0].voltage *
                       limited.state.motors[0].stator_current_a) /
                  kSimRestingSupplyV,
              15.0, 1e-9);
  EXPECT_LT(limited.state.motors[0].voltage, 12.0);
  limited.Step(10);
  unlimited.Step(10);
  EXPECT_LE(limited.state.motors[0].supply_current_a, 15.0 + 1e-9);
  EXPECT_LT(limited.state.motors[0].velocity_rps,
            unlimited.state.motors[0].velocity_rps);

  limited.backend.SetSupplyVoltage(0.0);
  limited.Step(1);
  EXPECT_DOUBLE_EQ(limited.state.motors[0].supply_current_a, 0.0);

  limited.backend.SetSupplyVoltage(kSimRestingSupplyV);
  limited.backend.Neutral();
  limited.Step(1);
  EXPECT_DOUBLE_EQ(limited.state.motors[0].supply_current_a, 0.0);
  EXPECT_DOUBLE_EQ(limited.state.motors[0].stator_current_a, 0.0);
}

// REQ-DEV-10: End-of-travel hard stops clamp position, zero velocity when
// driven into the stop (raising stator current to stall), allow motion away
// from the stop, work even when soft_limits = false, and survive Configure().
TEST(SimMotorDiagnostics,
     HardStopsStallWithoutSoftLimitsAndSurviveReconfigure) {
  for (const bool inverted : {false, true}) {
    SCOPED_TRACE(inverted);
    auto cfg = SingleMotorConfig();
    cfg.motors[0].soft_limits = false;
    cfg.motors[0].inverted = inverted;
    cfg.motors[0].sensor_to_mechanism_ratio = 5.0;
    PhysicsRig rig;
    rig.backend.SetHardStops(
        {{.motor = "roller", .min_rot = -0.3, .max_rot = 0.5}});
    ASSERT_TRUE(rig.Configure(cfg));
    // Reconfigure (as a config pushed by the bridge): hard stops survive.
    cfg.motors[0].max_voltage = 11.0;
    ASSERT_TRUE(rig.Configure(cfg));

    ASSERT_TRUE(rig.Apply(Voltage(1, -1.5)));
    rig.Step(200);  // 1 s into min_rot stop.
    EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, -0.3);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 1.5 * 366.0 / 12.0, 1e-9);

    // Reversing drives freely off min_rot and stalls at max_rot.
    ASSERT_TRUE(rig.Apply(Voltage(1, 1.5)));
    rig.Step(5);
    EXPECT_GT(rig.state.motors[0].position_rot, -0.3);
    EXPECT_GT(rig.state.motors[0].velocity_rps, 0.0);
    rig.Step(200);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 0.5);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 1.5 * 366.0 / 12.0, 1e-9);
  }

  // One-sided hard stop (min_rot only): clamps below, free above.
  auto cfg = SingleMotorConfig();
  cfg.motors[0].soft_limits = false;
  PhysicsRig rig;
  rig.backend.SetHardStops({{.motor = "roller", .min_rot = -0.2}});
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Apply(Voltage(1, 2.0)));
  rig.Step(100);
  EXPECT_GT(rig.state.motors[0].position_rot, 5.0);
}

// REQ-DEV-10: SupplyCurrent is signed (positive when drawing from the battery,
// negative during regenerative braking when applied voltage lies between 0 and
// back-EMF), caps only positive draw at supply_limit_a (leaving regen signed
// and unclamped), and StatorCurrent reports the true winding current from
// applied_volts_ even when brownout lowers the voltage ceiling and forces
// current above stator_limit_a.
TEST(SimMotorDiagnostics,
     RegenSupplyCurrentIsSignedAndBrownoutStatorCurrentIsNotHidden) {
  for (const bool inverted : {false, true}) {
    SCOPED_TRACE(inverted);
    auto cfg = SingleMotorConfig();
    cfg.motors[0].inverted = inverted;
    cfg.motors[0].stator_limit_a = 40.0;
    cfg.motors[0].supply_limit_a = 15.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));

    // Motoring from rest: positive battery draw capped at supply_limit_a.
    ASSERT_TRUE(rig.Apply(Voltage(1, 12.0)));
    rig.Step(1);
    EXPECT_GT(rig.state.motors[0].supply_current_a, 0.0);
    EXPECT_LE(rig.state.motors[0].supply_current_a, 15.0 + 1e-9);

    // Spin up to 12 V free speed (~100 rps, back-EMF ~11.93 V).
    rig.Step(400);
    ASSERT_GT(rig.state.motors[0].velocity_rps, 95.0);
    EXPECT_GT(rig.state.motors[0].supply_current_a, 0.0);

    // Regenerative braking: commanding 6 V below ~11.93 V back-EMF holds
    // applied voltage at back-EMF - 40 A * R (~10.62 V), returning ~33.7 A to
    // the battery (negative, and not clamped to -15 A by supply_limit_a).
    ASSERT_TRUE(rig.Apply(Voltage(1, 6.0)));
    rig.Step(1, 1);  // 1 us later: still near 100 rps.
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 40.0, 0.5);
    EXPECT_LT(rig.state.motors[0].supply_current_a, -25.0);

    // Brownout while still near 100 rps: voltage ceiling drops to 6.0 V, which
    // is ~5.93 V below back-EMF (~181 A). StatorCurrent must report the actual
    // winding current rather than hiding it behind a second stator_limit_a cap.
    rig.backend.SetSupplyVoltage(6.0);
    rig.Step(1, 1);
    EXPECT_GT(rig.state.motors[0].stator_current_a, 100.0);
    EXPECT_LT(rig.state.motors[0].supply_current_a, -100.0);
  }
}

// REQ-DEV-10: A hard stop on a master motor clamps every follower in its chain
// (aligned or opposed, regardless of master inversion or follower gear ratio),
// so followers stall with their master instead of spinning freely past the stop
// and reverse freely off it.
TEST(SimMotorDiagnostics, HardStopOnMasterClampsAndStallsFollowers) {
  for (const bool master_inverted : {false, true}) {
    for (const bool oppose : {false, true}) {
      for (const double follower_gear : {5.0, 1.0}) {
        SCOPED_TRACE(testing::Message() << "master_inverted=" << master_inverted
                                        << " oppose=" << oppose
                                        << " follower_gear=" << follower_gear);
        auto cfg = SingleMotorConfig();
        cfg.motors[0].soft_limits = false;
        cfg.motors[0].inverted = master_inverted;
        cfg.motors[0].sensor_to_mechanism_ratio = 5.0;
        auto follower = TestMotor(2, "follower", 2);
        follower.master_id = 1;
        follower.oppose_master = oppose;
        follower.soft_limits = false;
        follower.sensor_to_mechanism_ratio = follower_gear;
        cfg.motors.push_back(follower);

        PhysicsRig rig;
        rig.backend.SetHardStops(
            {{.motor = "roller", .min_rot = -0.3, .max_rot = 0.5}});
        ASSERT_TRUE(rig.Configure(cfg));

        const double sign = oppose ? -1.0 : 1.0;
        const double scale = 5.0 / follower_gear;
        ASSERT_TRUE(rig.Apply(std::array{Voltage(1, -1.5), Duty(2, 0.0)}));
        rig.Step(200);  // 1 s into min_rot stop.
        EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, -0.3);
        EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
        EXPECT_DOUBLE_EQ(rig.state.motors[1].position_rot, -0.3 * sign * scale);
        EXPECT_DOUBLE_EQ(rig.state.motors[1].velocity_rps, 0.0);
        EXPECT_NEAR(rig.state.motors[1].stator_current_a,
                    rig.state.motors[0].stator_current_a, 1e-9);
        EXPECT_NEAR(rig.state.motors[1].stator_current_a, 1.5 * 366.0 / 12.0,
                    1e-9);

        // Reversing drives both master and follower freely off min_rot to
        // max_rot.
        ASSERT_TRUE(rig.Apply(std::array{Voltage(1, 1.5), Duty(2, 0.0)}));
        rig.Step(5);
        EXPECT_GT(rig.state.motors[0].position_rot, -0.3);
        EXPECT_GT(rig.state.motors[1].position_rot * sign, -0.3 * scale);
        EXPECT_GT(rig.state.motors[1].velocity_rps * sign, 0.0);
        rig.Step(200);
        EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 0.5);
        EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
        EXPECT_DOUBLE_EQ(rig.state.motors[1].position_rot, 0.5 * sign * scale);
        EXPECT_DOUBLE_EQ(rig.state.motors[1].velocity_rps, 0.0);
        EXPECT_NEAR(rig.state.motors[1].stator_current_a,
                    rig.state.motors[0].stator_current_a, 1e-9);
      }
    }
  }
}

// REQ-DEV-10: Hard stops evaluate position and velocity in FeedbackDirection
// (the remote CANcoder's frame when configured), not the motor's output
// Direction. With motor inverted=false (Direction=+1) and remote CANcoder
// inverted=true (FeedbackDirection=-1), asymmetric stops [-0.3, 0.5] stop
// positive voltage at reported -0.3 and negative voltage at reported +0.5.
TEST(SimMotorDiagnostics, HardStopUsesRemoteCancoderFeedbackDirection) {
  auto cfg = SingleMotorConfig();
  cfg.motors[0].soft_limits = false;
  cfg.motors[0].inverted = false;
  cfg.motors[0].sensor_to_mechanism_ratio = 5.0;
  cfg.sensors.push_back(CancoderSensor(2, "encoder", 20, /*inverted=*/true));
  cfg.motors[0].feedback = Feedback::kRemoteCANcoder;
  cfg.motors[0].feedback_sensor_id = 2;

  PhysicsRig rig;
  rig.backend.SetHardStops(
      {{.motor = "roller", .min_rot = -0.3, .max_rot = 0.5}});
  ASSERT_TRUE(rig.Configure(cfg));

  // Positive motor voltage moves the inverted CANcoder reading negatively into
  // min_rot = -0.3 (not -0.5, which Direction would clamp it to).
  ASSERT_TRUE(rig.Apply(Voltage(1, 1.5)));
  rig.Step(200);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, -0.3);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
  EXPECT_NEAR(rig.state.motors[0].stator_current_a, 1.5 * 366.0 / 12.0, 1e-9);

  // Negative motor voltage moves the inverted CANcoder reading positively into
  // max_rot = +0.5 (not +0.3).
  ASSERT_TRUE(rig.Apply(Voltage(1, -1.5)));
  rig.Step(200);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 0.5);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 0.0);
  EXPECT_NEAR(rig.state.motors[0].stator_current_a, 1.5 * 366.0 / 12.0, 1e-9);
}

// REQ-DEV-10: Configure() and RestartController() both clear an explicit
// brownout (SetPowerHealth's flag), here at 7 V, above the brownout voltage.
TEST(SimHealth, ConfigureAndRestartControllerClearBrownout) {
  const Config cfg = SingleMotorConfig();
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(cfg));

  rig.backend.SetPowerHealth(7.0, true);
  rig.Step(1);
  ASSERT_TRUE(rig.state.health.brownout);
  ASSERT_DOUBLE_EQ(rig.state.health.battery_v, 7.0);

  rig.backend.RestartController();
  rig.Step(1);
  EXPECT_FALSE(rig.state.health.brownout);

  rig.backend.SetPowerHealth(7.0, true);
  rig.Step(1);
  ASSERT_TRUE(rig.state.health.brownout);

  ASSERT_TRUE(rig.Configure(cfg));
  rig.Step(1);
  EXPECT_FALSE(rig.state.health.brownout);
  EXPECT_DOUBLE_EQ(rig.state.health.battery_v, kSimRestingSupplyV);
}

// REQ-DEV-10: both simulated backends report brownout below the brownout
// voltage whatever the explicit flag says, as the RoboRIO's IsBrownedOut()
// does below its threshold, and not at it.
TEST(SimHealth, BothBackendsReportBrownoutBelowTheBrownoutVoltage) {
  const double below = std::nextafter(kSimBrownoutVoltageV, 0.0);
  SimBackend ideal;
  PhysicsSimBackend physics;
  for (Backend* backend :
       {static_cast<Backend*>(&ideal), static_cast<Backend*>(&physics)}) {
    SCOPED_TRACE(backend == &ideal ? "ideal" : "physics");
    ASSERT_TRUE(backend->Configure(SingleMotorConfig()));
    const auto brownout_at = [&](double volts) {
      if (backend == &ideal) {
        ideal.SetPowerHealth(volts, false);
      } else {
        physics.SetPowerHealth(volts, false);
      }
      State s{};
      EXPECT_TRUE(backend->Read(s));
      return s.health.brownout;
    };
    EXPECT_FALSE(brownout_at(kSimBrownoutVoltageV));
    EXPECT_TRUE(brownout_at(below));
  }
}

// REQ-DEV-10: Configure rejects configs with more than kMaxMotors
// motors without overwriting a prior valid configuration, and Apply rejects
// spans longer than kMaxMotors.
TEST(SimHardening, ConfigureAndApplyRejectOutOfBoundsMotorCount) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  ASSERT_TRUE(rig.Apply(Voltage(1, 2.0)));

  Config oversized;
  for (std::size_t i = 0; i <= kMaxMotors; ++i) {
    const std::string name = "m" + std::to_string(i);
    oversized.motors.push_back(TestMotor(static_cast<uint16_t>(i + 1),
                                         name.c_str(), static_cast<int>(i)));
  }
  EXPECT_FALSE(rig.Configure(oversized));
  const auto err = rig.backend.last_config_error();
  ASSERT_TRUE(err.has_value());
  EXPECT_NE(err.value().message.find("kMaxMotors"), std::string::npos);

  std::vector<MotorRequest> oversized_cmd(kMaxMotors + 1);
  EXPECT_FALSE(rig.Apply(oversized_cmd));

  // The previously configured motor still runs cleanly after both refusals.
  ASSERT_TRUE(rig.ReadAt(5000));
  EXPECT_TRUE(rig.state.motors[0].valid);
  EXPECT_NEAR(rig.state.motors[0].voltage, 2.0, 1e-9);
}

// REQ-DEV-10: Non-finite demands, feedforwards, supply voltages,
// and non-finite or huge step sizes never poison StepAxis, DriveVoltage,
// Motion Magic profiles, battery sag, or chassis state.
TEST(SimHardening, NonFiniteCommandsSupplyAndExtremeDtStayFinite) {
  const double kNan = std::numeric_limits<double>::quiet_NaN();
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);
  const sim::MechanismModel mech{};
  const sim::AxisState start{1.5, 2.0};
  for (const double bad_dt : {kNan, kInf, -kInf, -0.01}) {
    const sim::AxisState out =
        sim::StepAxis(x60, mech, start, 6.0, true, 12.0, bad_dt);
    EXPECT_DOUBLE_EQ(out.rotor_position_rot, start.rotor_position_rot);
    EXPECT_DOUBLE_EQ(out.rotor_velocity_rps, start.rotor_velocity_rps);
  }
  for (const double bad_v : {kNan, kInf, -kInf}) {
    const sim::AxisState out =
        sim::StepAxis(x60, mech, start, bad_v, true, 12.0, 0.005);
    EXPECT_TRUE(std::isfinite(out.rotor_position_rot));
    EXPECT_TRUE(std::isfinite(out.rotor_velocity_rps));
  }

  MotorConfig mcfg = TestMotor(1, "roller", 1);
  mcfg.slots[0].p = 1.0;
  mcfg.slots[0].v = 0.1;
  for (const Mode mode : {Mode::kDutyCycle, Mode::kVoltage, Mode::kVelocity,
                          Mode::kPosition, Mode::kMotionMagic}) {
    for (const double bad : {kNan, kInf, -kInf}) {
      double v = 42.0;
      EXPECT_FALSE(
          sim::DriveVoltage({1, mode, 0, bad, 0.0}, mcfg, 0.0, 0.0, 12.0, v));
      EXPECT_FALSE(
          sim::DriveVoltage({1, mode, 0, 1.0, bad}, mcfg, 0.0, 0.0, 12.0, v));
    }
  }

  Config cfg = SingleMotorConfig();
  cfg.motors[0].foc = true;
  cfg.motors[0].max_torque_current_a = 40.0;
  cfg.motors[0].slots[0].p = 1.0;
  cfg.motors[0].slots[0].v = 0.12;
  cfg.motors[0].cruise_velocity_rps = 5.0;
  cfg.motors[0].acceleration_rps2 = 10.0;
  PhysicsRig rig;
  rig.backend.SetBatteryModel({.internal_resistance_ohm = 0.05});
  ASSERT_TRUE(rig.Configure(cfg));

  for (const Mode mode :
       {Mode::kDutyCycle, Mode::kVoltage, Mode::kVelocity, Mode::kPosition,
        Mode::kMotionMagic, Mode::kTorqueCurrent}) {
    for (const double bad : {kNan, kInf, -kInf}) {
      ASSERT_TRUE(rig.Apply({1, mode, 0, bad, 0.0}));
      rig.backend.Step(0.005);
      EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
    }
  }
  rig.backend.SetSupplyVoltage(kNan);
  EXPECT_DOUBLE_EQ(rig.backend.supply_voltage(), 0.0);
  rig.backend.ClearSupplyVoltageOverride();
  ASSERT_TRUE(rig.Apply(MotionMagicReq(1, 2.0)));
  for (const double dt : {kNan, kInf, -kInf, 1e300}) rig.backend.Step(dt);
  ASSERT_TRUE(rig.ReadAt(5000));
  EXPECT_TRUE(std::isfinite(rig.state.motors[0].position_rot));
  EXPECT_TRUE(std::isfinite(rig.state.motors[0].velocity_rps));
  EXPECT_TRUE(std::isfinite(rig.state.motors[0].voltage));
  EXPECT_TRUE(std::isfinite(rig.state.motors[0].stator_current_a));
  EXPECT_TRUE(std::isfinite(rig.backend.supply_voltage()));
  // Motion Magic profile was not poisoned and still converges to 2.0 rot.
  rig.now_us = 5000;
  rig.Step(600);
  EXPECT_NEAR(rig.state.motors[0].position_rot, 2.0, 0.05);
}

// REQ-DEV-10: A TorqueCurrent motor driven into its soft limit never draws
// more than its demand and goes neutral there, judged by its demand's sign,
// while a demand away from the limit drives at its current; hardware limit
// switches judge TorqueCurrent by its demand sign even while back-driven.
TEST(SimHardening, TorqueCurrentSoftLimitAndBackdrivenLimitSwitch) {
  // Part A: TorqueCurrent into a soft limit keeps stator current <= demand
  // and is gated at the limit.
  {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].foc = true;
    cfg.motors[0].max_torque_current_a = 5.0;
    cfg.motors[0].stator_limit_a = 80.0;
    cfg.motors[0].soft_limits = true;
    cfg.motors[0].reverse_limit_rot = -1.0;
    cfg.motors[0].forward_limit_rot = 1.0;
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, 2.0)));
    bool gated = false;
    for (int step = 0; step < 400; ++step) {
      rig.Step(1);
      EXPECT_LE(rig.state.motors[0].stator_current_a, 2.0 + 1e-6)
          << "step " << step;
      if (rig.state.motors[0].voltage == 0.0) {
        gated = true;
        EXPECT_GE(rig.state.motors[0].position_rot, 1.0);
        EXPECT_DOUBLE_EQ(rig.state.motors[0].stator_current_a, 0.0);
        break;
      }
    }
    EXPECT_TRUE(gated);
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, -2.0)));
    rig.Step(1);
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 2.0, 1e-6);
  }
  // Part B: Back-driven at -30 rps, +10 A demands negative winding volts but
  // forward torque, so forward limit switch blocks it and reverse allows it.
  {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].foc = true;
    cfg.motors[0].max_torque_current_a = 40.0;
    PlantRig rig;
    rig.plant.binds = {"roller"};
    rig.plant.rotors[0] = {0.0, -30.0};
    ASSERT_TRUE(rig.Configure(cfg));
    rig.backend.SetForwardLimitPressed(1, true);
    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, 10.0)));
    ASSERT_TRUE(rig.Read());
    EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
    EXPECT_DOUBLE_EQ(rig.plant.last_drives[0].volts, 0.0);

    rig.backend.SetForwardLimitPressed(1, false);
    rig.backend.SetReverseLimitPressed(1, true);
    ASSERT_TRUE(rig.Read(5000));
    // Forward torque (+10 A) drives off the pressed reverse limit switch.
    EXPECT_NEAR(rig.state.motors[0].stator_current_a, 10.0, 1e-6);

    ASSERT_TRUE(rig.Apply(TorqueCurrent(1, -10.0)));
    ASSERT_TRUE(rig.Read(10000));
    EXPECT_DOUBLE_EQ(rig.backend.applied_voltage(0), 0.0);
  }
}

// REQ-DEV-10: Configuring foc = true on Kraken X60 or X44 selects the higher
// stall-torque / lower-resistance FOC winding spec across MotorModelFor,
// PlantMotors, stator-current diagnostics, and rigid-body acceleration.
TEST(SimMotorDiagnostics, FocConfigSelectsHigherStallTorqueMotorModel) {
  const sim::MotorModel x60_trap =
      sim::MotorModelFor(MotorType::kKrakenX60, /*foc=*/false);
  const sim::MotorModel x60_foc =
      sim::MotorModelFor(MotorType::kKrakenX60, /*foc=*/true);
  EXPECT_GT(x60_foc.stall_torque_nm_at_12v, x60_trap.stall_torque_nm_at_12v);
  EXPECT_LT(x60_foc.resistance_ohm(), x60_trap.resistance_ohm());

  const sim::MotorModel x44_trap =
      sim::MotorModelFor(MotorType::kKrakenX44, /*foc=*/false);
  const sim::MotorModel x44_foc =
      sim::MotorModelFor(MotorType::kKrakenX44, /*foc=*/true);
  EXPECT_GT(x44_foc.stall_torque_nm_at_12v, x44_trap.stall_torque_nm_at_12v);
  EXPECT_LT(x44_foc.resistance_ohm(), x44_trap.resistance_ohm());

  // PlantMotors (MuJoCo) also receives the FOC winding constants.
  Config cfg_trap = SingleMotorConfig();
  cfg_trap.motors[0].motor_type.value = MotorType::kKrakenX60;
  cfg_trap.motors[0].foc = false;
  Config cfg_foc = cfg_trap;
  cfg_foc.motors[0].foc = true;
  const auto plant_trap = sim::PhysicsSimBackend::PlantMotors(cfg_trap);
  const auto plant_foc = sim::PhysicsSimBackend::PlantMotors(cfg_foc);
  ASSERT_EQ(plant_trap.size(), 1u);
  ASSERT_EQ(plant_foc.size(), 1u);
  EXPECT_LT(plant_foc[0].resistance_ohm, plant_trap[0].resistance_ohm);
  EXPECT_GT(
      plant_foc[0].torque_constant_nm_per_a / plant_foc[0].resistance_ohm,
      plant_trap[0].torque_constant_nm_per_a / plant_trap[0].resistance_ohm);

  // At stall under 12 V without current limits, FOC delivers strictly more
  // stator current and rigid-body launch acceleration than non-FOC.
  const auto run_launch = [](bool foc) {
    Config cfg = SingleMotorConfig();
    cfg.motors[0].motor_type.value = MotorType::kKrakenX60;
    cfg.motors[0].foc = foc;
    cfg.motors[0].stator_limit_a = 0.0;
    cfg.motors[0].supply_limit_a = 0.0;
    PhysicsRig rig;
    rig.backend.SetMechanisms({{.motor = "roller", .inertia_kg_m2 = 0.05}});
    EXPECT_TRUE(rig.Configure(cfg));
    EXPECT_TRUE(rig.Apply(Voltage(1, 12.0)));
    // Step 1 initializes previous_time_; step 2 integrates 5 ms of launch.
    rig.Step(2);
    return rig.state.motors[0];
  };
  const MotorSample trap = run_launch(false);
  const MotorSample foc = run_launch(true);
  EXPECT_GT(foc.stator_current_a, trap.stator_current_a);
  EXPECT_GT(foc.velocity_rps, trap.velocity_rps);
  EXPECT_GT(trap.velocity_rps, 0.0);
}

}  // namespace
}  // namespace talos::hardware
