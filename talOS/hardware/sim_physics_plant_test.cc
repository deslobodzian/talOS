// ExternalPlant (sim_plant.h) integration tests for PhysicsSimBackend:
// step quantization/capping, winding-model drive torque across all control
// modes, post-step speed reporting, battery sag, binding/ownership validation,
// soft limits, failure latching, 6-DoF chassis sync, and world inputs.
// All tests step an explicit sim clock; no wall-clock, no sockets, no live sim.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "sim_physics.h"
#include "sim_physics_test_support.h"

namespace talos::hardware {
namespace {

using namespace sim_physics_test;  // NOLINT(google-build-using-namespace)

// The torque the plant law (sim_plant.h) gives at rotor speed `rps`, less
// the no-load drag both models add on their own.
double DriveTorqueNm(const sim::PlantDrive& drive, double rps,
                     MotorType type = MotorType::kKrakenX60, bool foc = false) {
  const sim::MotorModel motor = sim::MotorModelFor(type, foc);
  const double emf =
      drive.back_emf ? motor.back_emf_v_per_radps() * rps * kTauRad : 0.0;
  return std::clamp(motor.torque_constant_nm_per_a() / motor.resistance_ohm() *
                        (drive.volts - emf),
                    drive.min_torque_nm, drive.max_torque_nm);
}

void ExpectBound(double actual, double expected, const char* what) {
  if (std::isinf(expected)) {
    EXPECT_EQ(actual, expected) << what;
  } else {
    EXPECT_NEAR(actual, expected, 1e-9) << what;
  }
}

void AddFollower(Config& c, bool oppose) {
  auto f = TestMotor(2, "roller_follower", 2);
  f.master_id = 1;
  f.oppose_master = oppose;
  c.motors.push_back(f);
  for (auto& m : c.motors) m.stator_limit_a = m.supply_limit_a = 0.0;
}

void AddSwerveModule(Config& c) {
  c.motors.push_back(TestMotor(2, "front_left_drive", 2));
  c.motors.push_back(TestMotor(3, "front_left_steer", 3));
}

// REQ-DEV-37: with a plant, each Read steps it the nearest whole number of
// its steps to the sample time not yet stepped, at most
// 2 * ceil(period_us / step_us); time past that cap is dropped and counted,
// never caught up. Everything the backend models advances by the same plant
// time (here the Pigeon's drift), and every motion sample is as old as the
// plant lags the sample time. Floor stepping would give 0 then 2 steps under
// 4900/5100 µs jitter.
TEST(SimPlant, StepsTheNearestWholeStepsAndDropsTimePastTheCap) {
  struct Case {
    const char* name;
    std::vector<uint64_t> ticks_us;
    std::vector<int> steps;
    std::vector<int32_t> lag_us;
    uint64_t dropped_us;
    uint64_t dropped_ticks;
  };
  std::vector<Case> cases{
      {"catch-up past the cap",
       {0, 4900, 10100, 15000, 33000},
       {0, 1, 1, 1, 2},
       {0, -100, 100, 0, -2000},
       10000,
       1},
      {"jitter", {0}, {0}, {0}, 0, 0},
  };
  for (int k = 0; k < 10; ++k) {
    Case& jitter = cases.back();
    jitter.ticks_us.push_back(jitter.ticks_us.back() +
                              (k % 2 != 0 ? 5100 : 4900));
    jitter.steps.push_back(1);
    jitter.lag_us.push_back(k % 2 != 0 ? 0 : -100);
  }
  constexpr double kDriftRadps = 0.1;
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    Config cfg = SingleMotorConfig();
    cfg.period_us = 5000;
    cfg.sensors.push_back(PigeonSensor(20, "gyro", 20));
    PlantRig rig({.gyro_drift_radps = kDriftRadps});
    rig.plant.binds = {"roller"};
    ASSERT_TRUE(rig.Configure(cfg));
    EXPECT_EQ(rig.backend.plant_time().max_steps, 2u);
    for (std::size_t t = 0; t < c.ticks_us.size(); ++t) {
      SCOPED_TRACE(testing::Message() << "tick at " << c.ticks_us[t] << " us");
      ASSERT_TRUE(rig.Read(c.ticks_us[t]));
      ASSERT_EQ(rig.plant.step_log.size(), t + 1);
      EXPECT_EQ(rig.plant.step_log.back(), c.steps[t]);
      EXPECT_EQ(rig.backend.plant_time().lag_us, c.lag_us[t]);
      const auto age_us =
          static_cast<uint32_t>(std::max<int32_t>(c.lag_us[t], 0));
      EXPECT_EQ(rig.state.motors[0].position_age_us, age_us);
      EXPECT_EQ(rig.state.motors[0].velocity_age_us, age_us);
      EXPECT_EQ(rig.state.sensors[0].position_age_us, age_us);
    }
    const auto& time = rig.backend.plant_time();
    EXPECT_EQ(time.dropped_us, c.dropped_us);
    EXPECT_EQ(time.dropped_ticks, c.dropped_ticks);
    EXPECT_EQ(
        static_cast<int64_t>(time.stepped_us + time.dropped_us) + time.lag_us,
        static_cast<int64_t>(c.ticks_us.back()));
    EXPECT_NEAR(
        rig.state.sensors[0].position_rot,
        kDriftRadps * static_cast<double>(time.stepped_us) * 1e-6 / kTauRad,
        1e-12);
  }
  // A step longer than the period still allows two steps a tick: 32-bit
  // arithmetic would wrap period + step - 1 and allow none.
  PlantRig rig;
  rig.plant.step = 4294967294u;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  EXPECT_EQ(rig.backend.plant_time().max_steps, 2u);
}

// REQ-DEV-10: without a plant, a Read advances the models by the time since
// the last Read, at most 50 ms; time past that (a host stall) is dropped and
// counted in plant_time(), as a plant's is, so a run can tell a stall from a
// slow mechanism. A 50 ms interval drops nothing, one 1 µs longer drops 1 µs.
TEST(SimPhysics, AnalyticReadCountsTimePastItsCapAsDropped) {
  PhysicsRig rig;
  ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
  const std::vector<uint64_t> ticks_us{0, 50000, 100001, 300001, 305001};
  for (const uint64_t t : ticks_us) ASSERT_TRUE(rig.ReadAt(t));
  const auto& time = rig.backend.plant_time();
  EXPECT_EQ(time.dropped_us, 1u + 150000u);
  EXPECT_EQ(time.dropped_ticks, 2u);
  EXPECT_EQ(time.stepped_us, 50000u + 50000u + 50000u + 5000u);
  EXPECT_EQ(time.lag_us, 0);
  EXPECT_EQ(time.stepped_us + time.dropped_us, ticks_us.back());
}

// REQ-DEV-37: the drive a bound motor's winding gets gives, at the
// tick-start rotor speed, the torque k_t times the stator current the
// analytic winding model gives there, in every control mode, and the State
// reports that current. Each expected current is worked from the motor's
// constants. Catches a sign or direction error, 0 A torque current taken as
// neutral, brake and coast swapped, and the supply limit judged before the
// stator band (the drive's held volts).
TEST(SimPlant, DriveTorqueIsTheWindingModelsInEveryMode) {
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);
  const double r_ohm = x60.resistance_ohm();
  const double kt = x60.torque_constant_nm_per_a();
  const sim::MotorModel x60_foc =
      sim::MotorModelFor(MotorType::kKrakenX60, /*foc=*/true);
  const double r_foc = x60_foc.resistance_ohm();
  const double kt_foc = x60_foc.torque_constant_nm_per_a();
  const double w = 30.0;  // rotor rps
  const double emf = x60.back_emf_v_per_rps() * w;
  const double bus = kSimRestingSupplyV;
  const double brake_nm = -kt * x60.back_emf_v_per_radps() / r_ohm *
                          (w * kTauRad);  // shorted winding
  const double supply_v =
      0.5 * (emf + std::sqrt(emf * emf + 4.0 * 30.0 * bus * r_ohm));
  const auto amps = [&](double rotor_volts, double rotor_rps) {
    return (rotor_volts - x60.back_emf_v_per_rps() * rotor_rps) / r_ohm;
  };
  const auto amps_foc = [&](double rotor_volts, double rotor_rps) {
    return (rotor_volts - x60_foc.back_emf_v_per_rps() * rotor_rps) / r_foc;
  };
  struct Motor {
    double rps;
    sim::PlantDrive drive;
    double torque_nm;
    double stator_a;
  };
  // Motor 0's drive torque at another speed within the tick.
  struct Probe {
    double rps;
    double torque_nm;
    std::size_t motor{0};
  };
  struct Case {
    const char* name;
    void (*arrange)(Config&);
    std::vector<MotorRequest> commands;
    std::vector<Motor> motors;
    std::vector<Probe> probes{};
    // A motor's reported voltage at its tick-start speed.
    std::vector<std::pair<std::size_t, double>> reported_volts{};
  };
  const auto voltage = [](uint16_t id, double v) {
    return MotorRequest{id, Mode::kVoltage, 0, v, 0.0};
  };
  const auto torque_current = [](double a) {
    return MotorRequest{1, Mode::kTorqueCurrent, 0, a, 0.0};
  };
  const auto unlimited = [](Config& c) {
    c.motors[0].stator_limit_a = c.motors[0].supply_limit_a = 0.0;
  };
  const auto tc = [](Config& c) {
    c.motors[0].foc = true;
    c.motors[0].max_torque_current_a = 60.0;
  };
  const double i6 = amps(6.0, w);
  // Supply-limited winding volts at rotor speed `rps` for supply_limit_a.
  const auto supply_held = [&](const sim::MotorModel& model, double limit_a,
                               double rps) {
    const double e = model.back_emf_v_per_rps() * rps;
    return 0.5 * (e + std::sqrt(e * e +
                                4.0 * limit_a * bus * model.resistance_ohm()));
  };
  const double held_tc = supply_held(x60_foc, 10.0, 80.0);
  const double held_follower = supply_held(x60, 30.0, 10.0);
  // The X60 master's stator-banded volts at 30 rps, which an X44 follower
  // holds; and its current through the X44's own winding.
  const sim::MotorModel x44 = sim::MotorModelFor(MotorType::kKrakenX44);
  const double banded_30 = emf + 40.0 * r_ohm;
  const double x44_a =
      (banded_30 - x44.back_emf_v_per_rps() * w) / x44.resistance_ohm();
  const double i_opposed = amps(-40.0 * r_ohm, -1.0);
  const std::vector<Case> cases{
      {"duty cycle",
       unlimited,
       {Duty(1, 0.5)},
       {{w,
         {0.5 * bus, true, -kInf, kInf},
         kt * amps(0.5 * bus, w),
         std::abs(amps(0.5 * bus, w))}}},
      {"voltage, inverted",
       [](Config& c) {
         c.motors[0].inverted = true;
         c.motors[0].stator_limit_a = c.motors[0].supply_limit_a = 0.0;
       },
       {voltage(1, 6.0)},
       {{-w, {-6.0, true, -kInf, kInf}, -kt * i6, i6}}},
      {"velocity",
       [](Config& c) {
         c.motors[0].slots[0].p = 0.2;
         c.motors[0].slots[0].v = 0.1;
         c.motors[0].stator_limit_a = c.motors[0].supply_limit_a = 0.0;
       },
       {{1, Mode::kVelocity, 0, 40.0, 0.0}},  // 0.1 * 40 + 0.2 * (40 - 30)
       {{w, {6.0, true, -kInf, kInf}, kt * i6, i6}}},
      {"motion magic",
       unlimited,
       {{1, Mode::kMotionMagic, 0, 5.0, 2.0}},  // zero gains: feedforward
       {{w,
         {2.0, true, -kInf, kInf},
         kt * amps(2.0, w),
         std::abs(amps(2.0, w))}}},
      {"remote CANcoder, inverted",
       [](Config& c) {
         SensorConfig s;
         s.id = 10;
         s.name = "roller_encoder";
         s.can_id = 10;
         s.inverted = true;  // reads -30 rps: error +30
         c.sensors.push_back(s);
         c.motors[0].feedback = Feedback::kRemoteCANcoder;
         c.motors[0].feedback_sensor_id = 10;
         c.motors[0].slots[0].p = 0.2;
         c.motors[0].stator_limit_a = c.motors[0].supply_limit_a = 0.0;
       },
       {{1, Mode::kVelocity, 0, 0.0, 0.0}},
       {{w, {6.0, true, -kInf, kInf}, kt * i6, i6}}},
      {"torque current forward",
       tc,
       {torque_current(20.0)},
       {{w, {12.0, true, -kt_foc * 80.0, kt_foc * 20.0}, kt_foc * 20.0, 20.0}}},
      {"torque current reverse",
       tc,
       {torque_current(-20.0)},
       {{w,
         {-12.0, true, -kt_foc * 20.0, kt_foc * 80.0},
         -kt_foc * 20.0,
         20.0}}},
      {"torque current, inverted",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].inverted = true;
       },
       {torque_current(20.0)},
       {{-w,
         {-12.0, true, -kt_foc * 20.0, kt_foc * 80.0},
         -kt_foc * 20.0,
         20.0}}},
      {"torque current 0 A turning",
       tc,
       {torque_current(0.0)},
       {{w, {12.0, true, -kt_foc * 80.0, 0.0}, 0.0, 0.0}}},
      {"torque current, max_voltage below the supply",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].max_voltage = 8.0;
       },
       {torque_current(20.0)},
       {{w, {8.0, true, -kt_foc * 80.0, kt_foc * 20.0}, kt_foc * 20.0, 20.0}}},
      // Held ~10.20 V passes ~12.5 A at 80 rps; slowing within the tick must
      // not take it past the 20 A demanded.
      {"torque current, supply limited",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].stator_limit_a = 60.0;
         c.motors[0].supply_limit_a = 10.0;
       },
       {torque_current(20.0)},
       {{80.0,
         {held_tc, true, -kt_foc * 60.0, kt_foc * 20.0},
         kt_foc * amps_foc(held_tc, 80.0),
         amps_foc(held_tc, 80.0)}},
       {{70.0, kt_foc * 20.0}, {0.0, kt_foc * 20.0}}},
      // Back-driven past the opposite ceiling the controller saturates at
      // -12 V and carries more than the demand (~24.5 A at -102 rps), up to
      // the stator limit; once the rotor slows out of it, the demand again.
      {"torque current, back-driven past the opposite ceiling",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].stator_limit_a = 40.0;
       },
       {torque_current(10.0)},
       {{-102.0,
         {-12.0, true, kt_foc * 10.0, kt_foc * 40.0},
         kt_foc * amps_foc(-12.0, -102.0),
         amps_foc(-12.0, -102.0)}},
       {{-90.0, kt_foc * 10.0}, {-140.0, kt_foc * 40.0}}},
      {"torque current reverse, driven past the ceiling",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].stator_limit_a = 40.0;
       },
       {torque_current(-10.0)},
       {{102.0,
         {12.0, true, -kt_foc * 40.0, -kt_foc * 10.0},
         kt_foc * amps_foc(12.0, 102.0),
         -amps_foc(12.0, 102.0)}},
       {{90.0, -kt_foc * 10.0}, {140.0, -kt_foc * 40.0}}},
      // The same two, inverted: +10 A asks for physical -10 A.
      {"torque current, inverted, back-driven past the opposite ceiling",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].stator_limit_a = 40.0;
         c.motors[0].inverted = true;
       },
       {torque_current(10.0)},
       {{102.0,
         {12.0, true, -kt_foc * 40.0, -kt_foc * 10.0},
         kt_foc * amps_foc(12.0, 102.0),
         -amps_foc(12.0, 102.0)}},
       {{90.0, -kt_foc * 10.0}, {140.0, -kt_foc * 40.0}}},
      {"torque current reverse, inverted, driven past the ceiling",
       [](Config& c) {
         c.motors[0].foc = true;
         c.motors[0].max_torque_current_a = 60.0;
         c.motors[0].stator_limit_a = 40.0;
         c.motors[0].inverted = true;
       },
       {torque_current(-10.0)},
       {{-102.0,
         {-12.0, true, kt_foc * 10.0, kt_foc * 40.0},
         kt_foc * amps_foc(-12.0, -102.0),
         amps_foc(-12.0, -102.0)}},
       {{-90.0, kt_foc * 10.0}, {-140.0, kt_foc * 40.0}}},
      {"torque current 0 A at rest",
       tc,
       {torque_current(0.0)},
       {{0.0, {0.0, true, 0.0, 0.0}, 0.0, 0.0}}},
      {"brake neutral",
       [](Config& c) { c.motors[0].brake = true; },
       {MotorRequest{.id = 1}},
       {{w, {0.0, true, -kInf, kInf}, brake_nm, 0.0}}},
      {"coast neutral",
       [](Config& c) { c.motors[0].brake = false; },
       {MotorRequest{.id = 1}},
       {{w, {0.0, false, -kInf, kInf}, 0.0, 0.0}}},
      {"stator limit",
       [](Config& c) {
         c.motors[0].stator_limit_a = 40.0;
         c.motors[0].supply_limit_a = 0.0;
       },
       {voltage(1, 12.0)},
       {{w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0}}},
      {"supply limit",
       [](Config& c) {
         c.motors[0].stator_limit_a = 0.0;
         c.motors[0].supply_limit_a = 30.0;
       },
       {voltage(1, 12.0)},
       {{w,
         {supply_v, true, -kInf, kInf},
         kt * amps(supply_v, w),
         amps(supply_v, w)}}},
      {"stator band before the supply limit",
       [](Config& c) {
         c.motors[0].stator_limit_a = 40.0;
         c.motors[0].supply_limit_a = 30.0;
       },
       {voltage(1, 12.0)},
       {{w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0}}},
      {"follower aligned",
       [](Config& c) { AddFollower(c, false); },
       {voltage(1, 6.0), voltage(2, 0.0)},
       {{w, {6.0, true, -kInf, kInf}, kt * i6, i6},
        {w, {6.0, true, -kInf, kInf}, kt * i6, i6}}},
      {"follower opposed",
       [](Config& c) { AddFollower(c, true); },
       {voltage(1, 6.0), voltage(2, 0.0)},
       {{w, {6.0, true, -kInf, kInf}, kt * i6, i6},
        {-w, {-6.0, true, -kInf, kInf}, -kt * i6, i6}}},
      // A follower holds its master's regime (here the stator limit), not
      // the master's tick-start banded volts: speeding up within the tick
      // keeps both at 40 A.
      {"follower of a stator-limited master",
       [](Config& c) {
         AddFollower(c, false);
         for (auto& m : c.motors) m.stator_limit_a = 40.0;
       },
       {voltage(1, 12.0), voltage(2, 0.0)},
       {{w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0},
        {w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0}},
       {{40.0, kt * 40.0, 0}, {40.0, kt * 40.0, 1}}},
      {"opposed follower of a stator-limited master",
       [](Config& c) {
         AddFollower(c, true);
         for (auto& m : c.motors) m.stator_limit_a = 40.0;
       },
       {voltage(1, 12.0), voltage(2, 0.0)},
       {{w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0},
        {-w, {-12.0, true, -kt * 40.0, kt * 40.0}, -kt * 40.0, 40.0}},
       {{-40.0, -kt * 40.0, 1}}},
      // On its own joint the follower takes what the master applies
      // (1.31 V, the master stalled against its stator limit) at its own
      // 30 rps: 2.27 V, braking at -40 A, as the analytic model gives; the
      // master's 12 V regime would push +40 A.
      {"follower on another shaft, master stalled",
       [](Config& c) {
         AddFollower(c, false);
         for (auto& m : c.motors) m.stator_limit_a = 40.0;
       },
       {voltage(1, 12.0), voltage(2, 0.0)},
       {{0.0, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0},
        {w, {40.0 * r_ohm, true, -kt * 40.0, kt * 40.0}, -kt * 40.0, 40.0}},
       {{35.0, -kt * 40.0, 1}},
       {{1, -40.0 * r_ohm + emf}}},
      // An opposed follower ignores its own inverted; at -1 rps it carries
      // -36.4 A of the master's -1.31 V, inside its band.
      {"opposed, inverted follower at another speed",
       [](Config& c) {
         AddFollower(c, true);
         c.motors[1].inverted = true;
         for (auto& m : c.motors) m.stator_limit_a = 40.0;
       },
       {voltage(1, 12.0), voltage(2, 0.0)},
       {{0.0, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0},
        {-1.0,
         {-40.0 * r_ohm, true, -kt * 40.0, kt * 40.0},
         kt * i_opposed,
         std::abs(i_opposed)}}},
      // An X44 follower with no stator limit of its own takes no bound from
      // the X60 master's: it holds the master's banded volts.
      {"follower of another motor type, no stator limit of its own",
       [](Config& c) {
         AddFollower(c, false);
         c.motors[0].stator_limit_a = 40.0;
         c.motors[1].motor_type.value = MotorType::kKrakenX44;
       },
       {voltage(1, 12.0), voltage(2, 0.0)},
       {{w, {12.0, true, -kt * 40.0, kt * 40.0}, kt * 40.0, 40.0},
        {w,
         {banded_30, true, -kInf, kInf},
         x44.torque_constant_nm_per_a() * x44_a,
         x44_a}}},
      // Its master's applied volts, limited at its own speed (10 rps).
      {"follower at its own speed, supply limited",
       [](Config& c) {
         AddFollower(c, false);
         c.motors[1].supply_limit_a = 30.0;
       },
       {voltage(1, 6.0), voltage(2, 0.0)},
       {{w, {6.0, true, -kInf, kInf}, kt * i6, i6},
        {10.0,
         {held_follower, true, -kInf, kInf},
         kt * amps(held_follower, 10.0),
         amps(held_follower, 10.0)}}},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    Config cfg = SingleMotorConfig();
    c.arrange(cfg);
    FakePlant plant;
    plant.binds = {"roller", "roller_follower"};
    for (std::size_t i = 0; i < c.motors.size(); ++i) {
      plant.rotors[i] = {0.0, c.motors[i].rps};
    }
    PhysicsSimBackend backend;
    backend.SetPlant(&plant);
    ASSERT_TRUE(backend.Configure(cfg));
    ASSERT_TRUE(backend.Apply(c.commands));
    State state{};
    ASSERT_TRUE(backend.Read(state));
    ASSERT_EQ(plant.last_drives.size(), c.motors.size());
    for (std::size_t i = 0; i < c.motors.size(); ++i) {
      SCOPED_TRACE(testing::Message() << "motor " << i);
      const Motor& want = c.motors[i];
      const sim::PlantDrive& drive = plant.last_drives[i];
      EXPECT_NEAR(drive.volts, want.drive.volts, 1e-9);
      EXPECT_EQ(drive.back_emf, want.drive.back_emf);
      ExpectBound(drive.min_torque_nm, want.drive.min_torque_nm, "min");
      ExpectBound(drive.max_torque_nm, want.drive.max_torque_nm, "max");
      EXPECT_NEAR(DriveTorqueNm(drive, want.rps, cfg.motors[i].motor_type.value,
                                cfg.motors[i].foc),
                  want.torque_nm, 1e-9);
      EXPECT_NEAR(state.motors[i].stator_current_a, want.stator_a, 1e-9);
    }
    for (const Probe& probe : c.probes) {
      EXPECT_NEAR(DriveTorqueNm(plant.last_drives[probe.motor], probe.rps,
                                cfg.motors[probe.motor].motor_type.value,
                                cfg.motors[probe.motor].foc),
                  probe.torque_nm, 1e-9)
          << "motor " << probe.motor << " at " << probe.rps << " rps";
    }
    for (const auto& [motor, volts] : c.reported_volts) {
      EXPECT_NEAR(state.motors[motor].voltage, volts, 1e-9)
          << "motor " << motor;
    }
  }
}

// REQ-DEV-37: a bound motor reports the voltage and currents of the drive
// the plant integrated, at the speed the plant reached: a 12 V drive whose
// stator limit bound at 30 rps draws only (12 V - back-EMF) / R at 100 rps,
// at the full 12 V. Where the drive caps regeneration at the stator limit
// (back-EMF beyond the ceiling plus 40 A * R, at 150 rps), the controller
// is at its ceiling: the voltage reads the ceiling, the stator current the
// cap, the supply current their power over the bus. Catches reports left
// at the tick-start speed's banded voltage, and a voltage back-solved past
// the ceiling (16.6 V).
TEST(SimPlant, ReportsTheDriveAtThePostStepSpeed) {
  const sim::MotorModel x60 =
      sim::MotorModelFor(MotorType::kKrakenX60, /*foc=*/true);
  const double bus = kSimRestingSupplyV;
  const double free_rps = x60.free_speed_rps_at_12v;
  const double free_a =
      (12.0 - x60.back_emf_v_per_rps() * free_rps) / x60.resistance_ohm();
  struct Case {
    const char* name;
    MotorRequest command;
    double rps_before;
    double rps_after;
    double voltage;
    double stator_a;
    double supply_a;
    double supply_limit_a{0.0};
  };
  const std::vector<Case> cases{
      {"stator limit released",
       {1, Mode::kVoltage, 0, 12.0, 0.0},
       30.0,
       free_rps,
       12.0,
       free_a,
       12.0 * free_a / bus},
      {"regeneration capped",
       {1, Mode::kVoltage, 0, 12.0, 0.0},
       150.0,
       150.0,
       12.0,
       40.0,
       -12.0 * 40.0 / bus},
      {"regeneration capped, reverse",
       {1, Mode::kVoltage, 0, -12.0, 0.0},
       -150.0,
       -150.0,
       -12.0,
       40.0,
       -12.0 * 40.0 / bus},
      // Regeneration is never clamped by supply_limit_a.
      {"regeneration capped, supply limit set",
       {1, Mode::kVoltage, 0, 12.0, 0.0},
       150.0,
       150.0,
       12.0,
       40.0,
       -12.0 * 40.0 / bus,
       30.0},
      {"torque current back-driven past the stator limit",
       {1, Mode::kTorqueCurrent, 0, 10.0, 0.0},
       -110.0,
       -150.0,
       -12.0,
       40.0,
       -12.0 * 40.0 / bus},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    Config cfg = SingleMotorConfig();
    cfg.motors[0].stator_limit_a = 40.0;
    cfg.motors[0].supply_limit_a = c.supply_limit_a;
    cfg.motors[0].foc = true;
    cfg.motors[0].max_torque_current_a = 40.0;
    FakePlant plant;
    plant.binds = {"roller"};
    plant.rotors[0] = {0.0, c.rps_before};
    plant.rps_after_step = c.rps_after;
    PhysicsSimBackend backend;
    backend.SetPlant(&plant);
    ASSERT_TRUE(backend.Configure(cfg));
    ASSERT_TRUE(backend.Apply(std::array{c.command}));
    State state{};
    ASSERT_TRUE(backend.Read(state));
    EXPECT_LE(std::abs(state.motors[0].voltage), 12.0);
    EXPECT_NEAR(state.motors[0].voltage, c.voltage, 1e-9);
    EXPECT_NEAR(state.motors[0].stator_current_a, c.stator_a, 1e-9);
    EXPECT_NEAR(state.motors[0].supply_current_a, c.supply_a, 1e-9);
  }
}

// REQ-DEV-37: bound motors draw from the battery as analytic ones do: two
// bound motors sag the solved supply exactly as two analytic motors at the
// same speeds do, stalled and turning, whatever speed the plant reaches in
// the step. Catches bound motors left out of the sag sum, or summed at a
// speed other than their tick-start speed (such as the post-step speed).
TEST(SimPlant, BoundMotorsSagTheBatteryAsAnalyticOnes) {
  Config cfg = SingleMotorConfig();
  cfg.motors.push_back(TestMotor(2, "intake", 2));
  const std::array commands{MotorRequest{1, Mode::kVoltage, 0, 12.0, 0.0},
                            MotorRequest{2, Mode::kVoltage, 0, 6.0, 0.0}};
  for (const int ticks : {0, 40}) {
    SCOPED_TRACE(testing::Message() << ticks << " ticks spun up");
    // Analytic: spun up for `ticks`, then the sag of the next tick, solved
    // at the speeds the last Read reported.
    PhysicsSimBackend analytic;
    analytic.SetBatteryModel({.internal_resistance_ohm = 0.05});
    ASSERT_TRUE(analytic.Configure(cfg));
    ASSERT_TRUE(analytic.Apply(commands));
    State state{};
    uint64_t now_us = 0;
    ASSERT_TRUE(analytic.Read(state));
    StepBackend(analytic, state, now_us, 5000, ticks);
    FakePlant plant;
    plant.binds = {"roller", "intake"};
    for (std::size_t i = 0; i < 2; ++i) {
      plant.rotors[i] = {0.0, state.motors[i].velocity_rps};  // gear 1
    }
    plant.rps_after_step = ticks == 0 ? 50.0 : 0.0;
    StepBackend(analytic, state, now_us, 5000, 1);
    ASSERT_LT(analytic.supply_voltage(), kSimRestingSupplyV - 0.5);
    PhysicsSimBackend bound;
    bound.SetBatteryModel({.internal_resistance_ohm = 0.05});
    bound.SetPlant(&plant);
    ASSERT_TRUE(bound.Configure(cfg));
    ASSERT_TRUE(bound.Apply(commands));
    State bound_state{};
    ASSERT_TRUE(bound.Read(bound_state));
    EXPECT_DOUBLE_EQ(bound.supply_voltage(), analytic.supply_voltage());
  }
  // Regeneration capped at 40 A at 150 rps, against a 100 A base load: the
  // ceiling is the sagged supply V itself, so the motor returns
  // V * 40 A / V = 40 A and V = 12.8 - 0.05 * (100 - 40) = 9.8 V. The
  // uncapped winding would return about 250 A.
  Config regen = SingleMotorConfig();
  regen.motors[0].stator_limit_a = 40.0;
  regen.motors[0].supply_limit_a = 0.0;
  FakePlant plant;
  plant.binds = {"roller"};
  plant.rotors[0] = {0.0, 150.0};
  PhysicsSimBackend backend;
  backend.SetBatteryModel(
      {.internal_resistance_ohm = 0.05, .base_current_a = 100.0});
  backend.SetPlant(&plant);
  ASSERT_TRUE(backend.Configure(regen));
  ASSERT_TRUE(
      backend.Apply(std::array{MotorRequest{1, Mode::kVoltage, 0, 12.0, 0.0}}));
  State state{};
  ASSERT_TRUE(backend.Read(state));
  EXPECT_NEAR(backend.supply_voltage(), 12.8 - 0.05 * (100.0 - 40.0), 1e-6);
}

// REQ-DEV-37: PlantMotors gives a program building a plant the motor list
// Configure hands Bind: each motor's name, gear (rotor_to_sensor_ratio *
// sensor_to_mechanism_ratio, a non-positive ratio taken as 1), its motor
// type's winding constants, and inversion polarity. The second motor's
// remote-CANcoder feedback and CAN bus change none of them; the list still
// matches.
TEST(SimPlant, PlantMotorsIsWhatBindReceives) {
  Config cfg = SingleMotorConfig();
  cfg.motors[0].rotor_to_sensor_ratio = 3.0;
  cfg.motors[0].sensor_to_mechanism_ratio = 4.0;
  cfg.motors[0].motor_type.value = MotorType::kKrakenX44;
  MotorConfig arm = TestMotor(2, "arm", 2);
  arm.bus = "canivore";
  arm.inverted = true;
  arm.feedback = Feedback::kRemoteCANcoder;
  arm.feedback_sensor_id = 10;
  arm.rotor_to_sensor_ratio = 50.0;
  arm.sensor_to_mechanism_ratio = 0.0;  // not positive: 1
  cfg.motors.push_back(arm);
  SensorConfig encoder;
  encoder.id = 10;
  encoder.name = "arm_encoder";
  encoder.can_id = 10;
  encoder.bus = "canivore";
  cfg.sensors.push_back(encoder);

  const std::vector<sim::PlantMotor> motors =
      PhysicsSimBackend::PlantMotors(cfg);
  const sim::MotorModel x44 = sim::MotorModelFor(MotorType::kKrakenX44);
  const sim::MotorModel x60 = sim::MotorModelFor(MotorType::kKrakenX60);
  ASSERT_EQ(motors.size(), 2u);
  EXPECT_EQ(motors[0].name, "roller");
  EXPECT_EQ(motors[0].gear, 12.0);
  EXPECT_FALSE(motors[0].inverted);
  EXPECT_EQ(motors[0].torque_constant_nm_per_a, x44.torque_constant_nm_per_a());
  EXPECT_EQ(motors[0].back_emf_v_per_radps, x44.back_emf_v_per_radps());
  EXPECT_EQ(motors[0].resistance_ohm, x44.resistance_ohm());
  EXPECT_EQ(motors[0].no_load_damping_nm_per_radps,
            x44.no_load_damping_nm_per_radps());
  EXPECT_EQ(motors[1].name, "arm");
  EXPECT_EQ(motors[1].gear, 50.0);
  EXPECT_TRUE(motors[1].inverted);
  EXPECT_EQ(motors[1].torque_constant_nm_per_a, x60.torque_constant_nm_per_a());

  FakePlant plant;
  PhysicsSimBackend backend;
  backend.SetPlant(&plant);
  ASSERT_TRUE(backend.Configure(cfg));
  ASSERT_EQ(plant.bound_motors.size(), motors.size());
  for (std::size_t i = 0; i < motors.size(); ++i) {
    SCOPED_TRACE(testing::Message() << "motor " << i);
    EXPECT_EQ(plant.bound_names[i], motors[i].name);
    const sim::PlantMotor& got = plant.bound_motors[i];
    EXPECT_EQ(got.gear, motors[i].gear);
    EXPECT_EQ(got.inverted, motors[i].inverted);
    EXPECT_EQ(got.torque_constant_nm_per_a, motors[i].torque_constant_nm_per_a);
    EXPECT_EQ(got.back_emf_v_per_radps, motors[i].back_emf_v_per_radps);
    EXPECT_EQ(got.resistance_ohm, motors[i].resistance_ohm);
    EXPECT_EQ(got.no_load_damping_nm_per_radps,
              motors[i].no_load_damping_nm_per_radps);
  }
}

// REQ-DEV-37: a motor no plant actuator binds behaves as under the analytic
// backend alone: with motor A bound and B not, B's samples equal those of a
// backend with no plant running the same config, commands and whole-step
// tick times, every tick. With an ideal battery the supply is 12.8 V
// whatever A draws, and B is equal bit for bit. With internal resistance A
// stalls on both sides (a hard stop in the analytic backend, the plant
// holding it at 0 rps) and draws its 80 A stator limit, so A's share of the
// sag reaches B; B is then equal within 1e-6, because the plant path forms
// A's current as R * (V / R), not bit-equal to V, and the 28-step sag
// bisection can settle one step (12.8 V / 2^28) apart.
TEST(SimPlant, AnUnboundMotorBehavesAsWithoutAPlant) {
  for (const double r_int : {0.0, 0.05}) {
    SCOPED_TRACE(testing::Message() << "battery " << r_int << " ohm");
    Config cfg = SingleMotorConfig();
    cfg.motors.push_back(TestMotor(2, "intake", 2));
    const std::array commands{MotorRequest{1, Mode::kVoltage, 0, 3.0, 0.0},
                              MotorRequest{2, Mode::kVoltage, 0, 6.0, 0.0}};
    FakePlant plant;
    plant.binds = {"roller"};
    plant.rotors[0] = {0.0, r_int > 0.0 ? 0.0 : 20.0};
    PhysicsSimBackend with_plant;
    with_plant.SetPlant(&plant);
    PhysicsSimBackend analytic;
    if (r_int > 0.0) analytic.SetHardStops({{"roller", std::nullopt, 0.0}});
    for (PhysicsSimBackend* backend : {&with_plant, &analytic}) {
      backend->SetBatteryModel({.internal_resistance_ohm = r_int});
      ASSERT_TRUE(backend->Configure(cfg));
      ASSERT_TRUE(backend->Apply(commands));
    }
    State a{}, b{};
    for (uint64_t now_us = 0; now_us <= 100000; now_us += 5000) {
      SCOPED_TRACE(testing::Message() << "tick at " << now_us << " us");
      a.sample_time_us = b.sample_time_us = now_us;
      ASSERT_TRUE(with_plant.Read(a));
      ASSERT_TRUE(analytic.Read(b));
      if (r_int == 0.0) {
        EXPECT_EQ(a.motors[1], b.motors[1]);
        continue;
      }
      ASSERT_EQ(b.motors[0].velocity_rps, 0.0);  // A stalled
      EXPECT_NEAR(a.motors[1].position_rot, b.motors[1].position_rot, 1e-6);
      EXPECT_NEAR(a.motors[1].velocity_rps, b.motors[1].velocity_rps, 1e-6);
      EXPECT_NEAR(a.motors[1].voltage, b.motors[1].voltage, 1e-6);
      EXPECT_NEAR(a.motors[1].stator_current_a, b.motors[1].stator_current_a,
                  1e-6);
      EXPECT_NEAR(a.motors[1].supply_current_a, b.motors[1].supply_current_a,
                  1e-6);
    }
    EXPECT_GT(b.motors[1].velocity_rps, 1.0);
    if (r_int > 0.0) {
      EXPECT_LT(analytic.supply_voltage(), kSimRestingSupplyV - 0.5);
    }
  }
}

// REQ-DEV-37: what a bound motor or a model-owned chassis cannot keep is
// refused at Configure, naming the config key and the motor, and the plant
// is then not stepped.
TEST(SimPlant, ConfigureRefusesWhatTheModelOwnsNamingTheKey) {
  struct Case {
    const char* name;
    void (*arrange)(Config&, PhysicsSimBackend&, FakePlant&);
    const char* device;
    const char* key;
  };
  const std::vector<Case> cases{
      {"partly bound follower chain",
       [](Config& c, PhysicsSimBackend&, FakePlant&) { AddFollower(c, false); },
       "roller_follower", "[motors.roller_follower] follow = 'roller'"},
      {"mechanism on a bound motor",
       [](Config&, PhysicsSimBackend& b, FakePlant&) {
         b.SetMechanisms({{.motor = "roller", .inertia_kg_m2 = 0.01}});
       },
       "roller", "[[simulation.mechanisms]]"},
      {"hard stop on a bound motor",
       [](Config&, PhysicsSimBackend& b, FakePlant&) {
         b.SetHardStops({{"roller", -1.0, 1.0}});
       },
       "roller", "[[simulation.hard_stops]]"},
      {"unbound module motor while the model owns the chassis",
       [](Config& c, PhysicsSimBackend&, FakePlant& p) {
         AddSwerveModule(c);
         p.binds.emplace_back("front_left_drive");
         p.chassis_state = sim::PlantChassis{};
       },
       "front_left_steer", "[motors.front_left_steer]"},
      {"swerve module on a welded root body",
       [](Config& c, PhysicsSimBackend&, FakePlant& p) {
         AddSwerveModule(c);
         p.binds.emplace_back("front_left_drive");
         p.binds.emplace_back("front_left_steer");
       },
       "front_left_drive", "[motors.front_left_drive]"},
      {"odd plant step",
       [](Config&, PhysicsSimBackend&, FakePlant& p) { p.step = 4999; },
       "plant", "step_us"},
      {"the plant's own refusal",
       [](Config&, PhysicsSimBackend&, FakePlant& p) {
         p.refusal = ConfigError{.device_name = "robot_model",
                                 .operation = "bind",
                                 .message = "robot.xml: actuator 'arm'"};
       },
       "robot_model", "robot.xml: actuator 'arm'"},
      {"a digital input bound twice",
       [](Config& c, PhysicsSimBackend& b, FakePlant&) {
         DigitalInputConfig beam;
         beam.id = 3;
         beam.name = "intake_beam";
         c.digital_inputs.push_back(beam);
         b.SetWorldInputs({{"intake_beam", "beam_rangefinder", false},
                           {"intake_beam", "beam_touch", false}});
       },
       "intake_beam", "[digital_inputs.intake_beam] sim_sensor"},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    Config cfg = SingleMotorConfig();
    FakePlant plant;
    plant.binds = {"roller"};
    PhysicsSimBackend backend;
    backend.SetPlant(&plant);
    c.arrange(cfg, backend, plant);
    EXPECT_FALSE(backend.Configure(cfg));
    const auto error = backend.last_config_error();
    ASSERT_TRUE(error.has_value());
    EXPECT_EQ(error->device_name, c.device);
    EXPECT_NE(error->message.find(c.key), std::string::npos) << error->message;
    // A refused configuration never steps the plant.
    State state{};
    backend.Read(state);
    state.sample_time_us = 5000;
    backend.Read(state);
    EXPECT_TRUE(plant.step_log.empty());
  }
}

// REQ-DEV-37: a device reset restarts a bound motor's controller but not its
// joint: the next tick's closed loop runs at the speed the plant has, and
// the position reads on without a jump.
TEST(SimPlant, DeviceResetLeavesTheJointMoving) {
  Config cfg = SingleMotorConfig();
  cfg.motors[0].slots[0].p = 0.2;
  cfg.motors[0].stator_limit_a = cfg.motors[0].supply_limit_a = 0.0;
  PlantRig rig;
  rig.plant.binds = {"roller"};
  rig.plant.rotors[0] = {3.0, 30.0};
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Read());
  const std::array<uint16_t, 1> reset_ids{1};
  rig.backend.BeginRestoreAfterReset(reset_ids);
  ASSERT_EQ(rig.backend.PollRestore(), Backend::RestoreStatus::kDone);
  ASSERT_TRUE(rig.Apply(VelocityReq(1, 40.0)));
  ASSERT_TRUE(rig.Read(5000));
  EXPECT_NEAR(rig.plant.last_drives[0].volts, 0.2 * (40.0 - 30.0), 1e-12);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 3.0);
  EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, 30.0);
}

// REQ-DEV-37, REQ-SAFE-48: a bound motor's soft limit stops its output toward
// the limit and leaves the joint where the plant has it (the analytic model
// clamps it); output away from the limit still drives. Torque current is judged
// by its demand: +10 A while back-driven at -30 rps asks for negative volts
// but forward torque.
TEST(SimPlant, SoftLimitGatesOutputAndLeavesTheJoint) {
  struct Case {
    MotorRequest command;
    double rps;
    bool gated;
  };
  const std::vector<Case> cases{
      {Voltage(1, 6.0), 10.0, true},
      {Voltage(1, -6.0), 10.0, false},
      {TorqueCurrent(1, 10.0), -30.0, true},
      {TorqueCurrent(1, -10.0), -30.0, false},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(testing::Message()
                 << "mode " << static_cast<int>(c.command.mode) << ", demand "
                 << c.command.demand);
    Config cfg = SingleMotorConfig();
    cfg.motors[0].soft_limits = true;
    cfg.motors[0].reverse_limit_rot = -1.0;
    cfg.motors[0].forward_limit_rot = 1.0;
    cfg.motors[0].supply_limit_a = 0.0;
    cfg.motors[0].foc = true;
    cfg.motors[0].max_torque_current_a = 60.0;
    PlantRig rig;
    rig.plant.binds = {"roller"};
    rig.plant.rotors[0] = {1.5, c.rps};  // past the forward limit
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Apply(c.command));
    ASSERT_TRUE(rig.Read());
    const sim::PlantDrive& drive = rig.plant.last_drives[0];
    if (c.gated) {  // the brake neutral drive
      EXPECT_EQ(drive.volts, 0.0);
      EXPECT_EQ(drive.min_torque_nm, -kInf);
      EXPECT_EQ(drive.max_torque_nm, kInf);
    } else {
      EXPECT_LT(drive.volts, 0.0);
    }
    EXPECT_DOUBLE_EQ(rig.state.motors[0].position_rot, 1.5);
    EXPECT_DOUBLE_EQ(rig.state.motors[0].velocity_rps, c.rps);
  }
}

// REQ-DEV-37: a plant that fails is total loss for good: that Read and every
// later one returns false with every motor and CAN sensor invalid, world
// inputs hold their last reading, the plant is never called again, and a
// Configure refuses naming its failure.
TEST(SimPlant, PlantFailureLatchesTotalLoss) {
  Config cfg = SingleMotorConfig();
  cfg.sensors.push_back(CancoderSensor(10, "roller_encoder", 10));
  cfg.digital_inputs.push_back({.id = 3, .name = "intake_beam"});
  PlantRig rig;
  rig.plant.binds = {"roller"};
  rig.plant.rotors[0] = {0.25, 1.0};
  rig.plant.closed[0] = true;
  rig.backend.SetWorldInputs({{"intake_beam", "beam_rangefinder", false}});
  ASSERT_TRUE(rig.Configure(cfg));
  ASSERT_TRUE(rig.Read());
  rig.plant.fail_next_step = true;
  for (const uint64_t now_us : {5000, 10000}) {
    SCOPED_TRACE(testing::Message() << "tick at " << now_us << " us");
    EXPECT_FALSE(rig.Read(now_us));
    EXPECT_FALSE(rig.state.motors[0].valid);
    EXPECT_FALSE(rig.state.sensors[0].valid);
    EXPECT_FALSE(rig.state.digital_inputs[0].value);  // closed reads false
    EXPECT_EQ(rig.plant.step_log.size(), 2u);
    rig.plant.closed[0] = false;
  }
  rig.backend.RestartController();
  EXPECT_FALSE(rig.Configure(cfg));
  const auto error = rig.backend.last_config_error();
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->message.find("BADQACC at 1.2 s"), std::string::npos)
      << error->message;
  EXPECT_EQ(rig.plant.calls_after_failure, 0);
}

// REQ-DEV-37: a model that owns the chassis is the field truth and the
// Pigeon's source: truth() is the plant's chassis from the bind on, the gyro
// zeroes on its heading there, the Pigeon reads its yaw and rate after, and
// the analytic chassis is not stepped (a bound swerve module spinning would
// move it).
TEST(SimPlant, AModelOwnedChassisIsTheTruthAndThePigeons) {
  Config cfg = SingleMotorConfig();
  AddSwerveModule(cfg);
  cfg.sensors.push_back(PigeonSensor(20, "gyro", 20));
  PlantRig rig({.start_x_m = 5.0, .start_yaw_rad = -1.0});
  rig.plant.binds = {"front_left_drive", "front_left_steer"};
  rig.plant.rotors[1] = {0.0, 50.0};  // front_left_drive, spinning
  const sim::PlantChassis start{1.0, 2.0, 0.5, 0.0, 0.0, 0.0};
  const sim::PlantChassis moved{1.2, 2.1, 0.8, 0.4, 0.2, 0.6};
  rig.plant.chassis_state = start;
  rig.plant.chassis_after_step = moved;
  ASSERT_TRUE(rig.Configure(cfg));
  EXPECT_DOUBLE_EQ(rig.backend.truth().x_m, start.x_m);
  EXPECT_DOUBLE_EQ(rig.backend.truth().yaw_rad, start.yaw_rad);
  ASSERT_TRUE(rig.Read(0));
  const sim::WorldState& truth = rig.backend.truth();
  EXPECT_DOUBLE_EQ(truth.x_m, moved.x_m);
  EXPECT_DOUBLE_EQ(truth.y_m, moved.y_m);
  EXPECT_DOUBLE_EQ(truth.yaw_rad, moved.yaw_rad);
  EXPECT_DOUBLE_EQ(truth.vx_mps, moved.vx_mps);
  EXPECT_DOUBLE_EQ(truth.vy_mps, moved.vy_mps);
  EXPECT_DOUBLE_EQ(truth.omega_radps, moved.omega_radps);
  EXPECT_NEAR(rig.state.sensors[0].position_rot, (0.8 - 0.5) / kTauRad, 1e-12);
  EXPECT_NEAR(rig.state.sensors[0].velocity_rps, 0.6 / kTauRad, 1e-12);
  ASSERT_TRUE(rig.Read(5000));
  EXPECT_DOUBLE_EQ(rig.backend.truth().x_m, moved.x_m);
  EXPECT_DOUBLE_EQ(rig.backend.truth().yaw_rad, moved.yaw_rad);
}

// REQ-DEV-37: a world input reads the plant's sensor of that name through
// its closed_reads, over SetDigitalInput; one whose input the config does
// not name is not bound.
TEST(SimPlant, WorldInputReadsThePlantSensor) {
  Config cfg = SingleMotorConfig();
  cfg.digital_inputs.push_back({.id = 3, .name = "intake_beam"});
  PlantRig rig;
  rig.backend.SetWorldInputs({{"intake_beam", "beam_rangefinder", false},
                              {"missing_input", "other_sensor", true}});
  ASSERT_TRUE(rig.Configure(cfg));
  EXPECT_EQ(rig.plant.sensors, std::vector<std::string>{"beam_rangefinder"});
  rig.backend.SetDigitalInput(3, true);
  for (const bool closed : {true, false}) {
    rig.plant.closed[0] = closed;
    ASSERT_TRUE(rig.Read());
    EXPECT_EQ(rig.state.digital_inputs[0].value, !closed)
        << "closed " << closed;
  }
}

Config CanRangeConfig() {
  Config cfg = SingleMotorConfig();
  cfg.digital_inputs.push_back({.id = 3, .name = "intake_beam"});
  SensorConfig range{};
  range.id = 4;
  range.name = "coral_back";
  range.kind = SensorKind::kCANrange;
  range.can_id = 1;
  range.bus = "can_s2";
  range.proximity_threshold_m = 0.07;
  range.proximity_hysteresis_m = 0.01;
  range.min_signal_strength = 8000.0;
  cfg.sensors.push_back(range);
  return cfg;
}

// REQ-DEV-37: a CANrange bound to a plant rangefinder reports its distance,
// and its proximity trips below threshold - hysteresis and clears above
// threshold + hysteresis, overriding SetCanRange. It is bound after the world
// inputs, whose readings it leaves alone.
TEST(SimPlant, WorldRangeReadsThePlantRangefinder) {
  const Config cfg = CanRangeConfig();
  PlantRig rig;
  rig.backend.SetWorldInputs({{"intake_beam", "beam_rangefinder", false}});
  rig.backend.SetWorldRanges(
      {{"coral_back", "back_ray"}, {"missing_range", "other_ray"}});
  ASSERT_TRUE(rig.Configure(cfg)) << rig.backend.last_config_error()->message;
  EXPECT_EQ(rig.plant.sensors,
            (std::vector<std::string>{"beam_rangefinder", "back_ray"}));
  EXPECT_EQ(rig.plant.ranging, (std::vector<bool>{false, true}));
  rig.plant.closed[0] = true;
  rig.backend.SetCanRange(4, 1.5, true);
  struct Case {
    std::optional<double> distance_m;
    double reported_m;
    bool detected;
  };
  for (const Case& c : std::vector<Case>{{0.13, 0.13, false},
                                         {0.065, 0.065, false},
                                         {0.055, 0.055, true},
                                         {0.075, 0.075, true},
                                         {0.085, 0.085, false},
                                         {0.0, 0.0, true},
                                         {std::nullopt, 0.0, false}}) {
    SCOPED_TRACE(testing::Message()
                 << "plant distance " << c.distance_m.value_or(-1.0));
    rig.plant.distance_m[1] = c.distance_m;
    ASSERT_TRUE(rig.Read());
    const SensorSample& s = rig.state.sensors[0];
    EXPECT_TRUE(s.valid);
    EXPECT_DOUBLE_EQ(s.position_rot, c.reported_m);
    EXPECT_EQ(s.detected, c.detected);
    EXPECT_FALSE(rig.state.digital_inputs[0].value);  // closed reads false
  }
}

// REQ-DEV-37: the return falls with distance, so a surface inside the
// proximity threshold but weaker than min_signal_strength is not detected.
TEST(SimPlant, WorldRangeNeedsItsMinimumSignal) {
  Config cfg = CanRangeConfig();
  cfg.sensors[0].proximity_threshold_m = 2.5;
  PlantRig rig;
  rig.backend.SetWorldRanges({{"coral_back", "back_ray"}});
  ASSERT_TRUE(rig.Configure(cfg));
  rig.plant.distance_m[0] = 1.0;
  ASSERT_TRUE(rig.Read());
  EXPECT_TRUE(rig.state.sensors[0].detected);
  const double near_signal = rig.state.sensors[0].velocity_rps;
  rig.plant.distance_m[0] = 2.0;
  ASSERT_TRUE(rig.Read());
  EXPECT_FALSE(rig.state.sensors[0].detected);
  EXPECT_LT(rig.state.sensors[0].velocity_rps, near_signal);
  EXPECT_GT(rig.state.sensors[0].velocity_rps, 0.0);
}

// REQ-DEV-37
TEST(SimPlant, RefusesACanRangeBoundTwice) {
  PlantRig rig;
  rig.backend.SetWorldRanges({{"coral_back", "a"}, {"coral_back", "b"}});
  EXPECT_FALSE(rig.Configure(CanRangeConfig()));
  const auto error = rig.backend.last_config_error();
  ASSERT_TRUE(error.has_value());
  EXPECT_EQ(error->device_name, "coral_back");
  EXPECT_NE(error->message.find("[sensors.coral_back] sim_sensor"),
            std::string::npos)
      << error->message;
}

// REQ-DEV-37: Large period_us / small step_us cannot wrap PlantMaxSteps to 0 or
// negative int, and extreme sample_time_us jumps advance cleanly without signed
// overflow.
TEST(SimPlant, HugeTimestampJumpAndLargePeriodDoNotOverflow) {
  {
    Config cfg = SingleMotorConfig();
    cfg.period_us = std::numeric_limits<uint32_t>::max();
    PlantRig rig;
    rig.plant.step = 2;
    ASSERT_TRUE(rig.Configure(cfg));
    EXPECT_EQ(rig.backend.plant_time().max_steps,
              static_cast<uint32_t>(std::numeric_limits<int>::max()));
  }
  {
    Config cfg = SingleMotorConfig();
    cfg.period_us = 5000;
    PlantRig rig;
    rig.plant.binds = {"roller"};
    rig.plant.step = 5000;
    ASSERT_TRUE(rig.Configure(cfg));
    ASSERT_TRUE(rig.Read(5000));
    ASSERT_TRUE(rig.Read(
        5000u + static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) +
        100'000u));
    ASSERT_FALSE(rig.plant.step_log.empty());
    EXPECT_EQ(rig.plant.step_log.back(), 2);
    EXPECT_GE(rig.backend.plant_time().lag_us, -2500);
    EXPECT_LT(rig.backend.plant_time().lag_us, 2500);
    EXPECT_EQ(rig.backend.plant_time().dropped_ticks, 1u);

    ASSERT_TRUE(rig.Read(std::numeric_limits<uint64_t>::max()));
    EXPECT_EQ(rig.plant.step_log.back(), 2);
    EXPECT_GE(rig.backend.plant_time().lag_us, -2500);
    EXPECT_LT(rig.backend.plant_time().lag_us, 2500);
    EXPECT_EQ(rig.backend.plant_time().dropped_ticks, 2u);
  }
}

// REQ-DEV-53: 6-DoF PlantChassis fields propagate through PhysicsSimBackend's
// truth() without loss, a legacy 2D PlantChassis defaults wz_radps to
// omega_radps, and the 2D analytic chassis zeroes the out-of-plane axes.
TEST(SimPlant, Syncs6DofPlantChassisAndDefaults2DLegacyWz) {
  auto expect_zero_out_of_plane = [](const sim::WorldState& t,
                                     double expected_wz) {
    EXPECT_DOUBLE_EQ(t.z_m, 0.0);
    EXPECT_DOUBLE_EQ(t.roll_rad, 0.0);
    EXPECT_DOUBLE_EQ(t.pitch_rad, 0.0);
    EXPECT_DOUBLE_EQ(t.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(t.wx_radps, 0.0);
    EXPECT_DOUBLE_EQ(t.wy_radps, 0.0);
    EXPECT_DOUBLE_EQ(t.wz_radps, expected_wz);
  };
  {
    PlantRig rig;
    rig.plant.binds = {"roller"};
    rig.plant.chassis_state = sim::PlantChassis{
        .x_m = 3.5,
        .y_m = 2.25,
        .yaw_rad = 0.75,
        .vx_mps = 1.2,
        .vy_mps = -0.4,
        .omega_radps = 0.9,
        .z_m = 0.14,
        .roll_rad = 0.08,
        .pitch_rad = -0.11,
        .vz_mps = -0.25,
        .wx_radps = 0.3,
        .wy_radps = -0.2,
        .wz_radps = 0.95,
    };
    ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
    const auto& t = rig.backend.truth();
    EXPECT_DOUBLE_EQ(t.x_m, 3.5);
    EXPECT_DOUBLE_EQ(t.y_m, 2.25);
    EXPECT_DOUBLE_EQ(t.z_m, 0.14);
    EXPECT_DOUBLE_EQ(t.roll_rad, 0.08);
    EXPECT_DOUBLE_EQ(t.pitch_rad, -0.11);
    EXPECT_DOUBLE_EQ(t.yaw_rad, 0.75);
    EXPECT_DOUBLE_EQ(t.vx_mps, 1.2);
    EXPECT_DOUBLE_EQ(t.vy_mps, -0.4);
    EXPECT_DOUBLE_EQ(t.vz_mps, -0.25);
    EXPECT_DOUBLE_EQ(t.wx_radps, 0.3);
    EXPECT_DOUBLE_EQ(t.wy_radps, -0.2);
    EXPECT_DOUBLE_EQ(t.wz_radps, 0.95);
    EXPECT_DOUBLE_EQ(t.omega_radps, 0.9);
  }
  {
    // Legacy 2D plant leaves all 7 3D fields at 0; wz_radps falls back to
    // omega_radps.
    PlantRig rig;
    rig.plant.binds = {"roller"};
    rig.plant.chassis_state = sim::PlantChassis{
        .x_m = 1.0,
        .y_m = 2.0,
        .yaw_rad = 0.5,
        .vx_mps = 0.6,
        .vy_mps = -0.3,
        .omega_radps = 1.4,
    };
    ASSERT_TRUE(rig.Configure(SingleMotorConfig()));
    expect_zero_out_of_plane(rig.backend.truth(), 1.4);
  }
  {
    // 2D analytic chassis zeroes out-of-plane axes and sets wz_radps = omega.
    Config cfg;
    cfg.commissioned = true;
    cfg.command_timeout_us = 100000;
    cfg.motors.push_back(TestMotor(1, "front_left_drive", 1));
    cfg.motors.push_back(TestMotor(2, "front_left_steer", 2));
    cfg.motors.push_back(TestMotor(3, "back_right_drive", 3));
    cfg.motors.push_back(TestMotor(4, "back_right_steer", 4));
    PhysicsRig rig;
    ASSERT_TRUE(rig.Configure(cfg));
    const std::array cmds{Voltage(1, 6.0), MotorRequest{.id = 2},
                          Voltage(3, 6.0), MotorRequest{.id = 4}};
    ASSERT_TRUE(rig.Apply(cmds));
    rig.Step(10);
    EXPECT_GT(rig.backend.truth().vx_mps, 0.0);
    expect_zero_out_of_plane(rig.backend.truth(),
                             rig.backend.truth().omega_radps);
  }
}

// REQ-DEV-05, REQ-SAFE-24: putting the simulated mechanisms back at the start
// of a match is no device reset, so a mechanism keeps the zero it was given and
// can move in the next run. The same jump at any other time still is one.
TEST(SimPlant, RestartMatchIsNoDeviceResetButALaterJumpIs) {
  constexpr double kExtendedRot = 100.0;
  constexpr uint64_t kTickUs = 5000;
  PlantRig rig;
  rig.plant.binds = {"roller"};
  rig.plant.chassis_state = sim::PlantChassis{};
  Gateway gateway{SingleMotorConfig(), rig.backend, 1};
  uint64_t now_us = 0;
  const auto resets_after_tick = [&] {
    gateway.Tick(now_us += kTickUs, false);
    return gateway.snapshot().counters.device_reset_count;
  };
  rig.plant.rotors[0].position_rot = kExtendedRot;
  ASSERT_EQ(resets_after_tick(), 0u);
  const double extended_rot = gateway.snapshot().motors[0].position_rot;
  ASSERT_GT(extended_rot, 0.0);

  ASSERT_TRUE(rig.backend.RestartMatch(1.0, 2.0, 0.5));
  EXPECT_EQ(resets_after_tick(), 0u);
  EXPECT_TRUE(gateway.snapshot().motors[0].valid);
  EXPECT_EQ(gateway.snapshot().motors[0].position_rot, 0.0);
  EXPECT_EQ(resets_after_tick(), 0u);

  rig.plant.rotors[0].position_rot = kExtendedRot;
  EXPECT_EQ(resets_after_tick(), 1u);
}

// REQ-DEV-05, REQ-SAFE-24, REQ-DEV-55: RestartMatch neutralizes active drive,
// clears CAN-jitter held caches/schedules, frame_origin_rot_, frozen_, and
// unbound analytic mechanism axes so CAN status jitter cannot carry a stale
// pre-reset sample past the restart window and trip a spurious device reset on
// tick 3; Configure() and RestartController() also reset restart_reads_.
TEST(SimPlant, RestartMatchWithCanJitterClearsStateWithoutSpuriousReset) {
  constexpr double kExtendedRot = 100.0;
  constexpr double kDriveVoltsV = 6.0;
  constexpr uint64_t kTickUs = 5000;
  constexpr uint32_t kJitterUs = 20'000;
  constexpr uint64_t kNoiseSeed = 42;
  constexpr int kPostRestartTicks = 8;

  Config cfg = SingleMotorConfig();
  cfg.motors.push_back(TestMotor(2, "arm", 2));
  cfg.sensors.push_back(PigeonSensor(10, "imu", 10));

  PlantRig rig;
  rig.plant.binds = {"roller"};
  rig.plant.chassis_state = sim::PlantChassis{};
  rig.backend.SetNoiseModel(
      {.seed = kNoiseSeed, .can_status_jitter_us = kJitterUs});
  Gateway gateway{cfg, rig.backend, 1};
  uint64_t now_us = 0;

  // Drive both the bound motor and the unbound analytic motor through Gateway,
  // extend the bound rotor, shift frame_origin_rot_ and freeze the analytic
  // motor, and advance several ticks so held_ and CAN schedules contain
  // pre-reset state.
  uint64_t seq = 0;
  auto accept_drive = [&] {
    const State& snap = gateway.snapshot();
    Command cmd{};
    cmd.config_id = snap.config_id;
    cmd.boot_id = snap.boot_id;
    cmd.epoch = snap.epoch;
    cmd.observed_time_us = snap.sample_time_us;
    cmd.count = 2;
    cmd.motors[0] = Voltage(1, kDriveVoltsV);
    cmd.motors[1] = Voltage(2, kDriveVoltsV);
    ASSERT_TRUE(gateway.Accept(cmd, ++seq, now_us));
  };
  gateway.Tick(now_us += kTickUs, true);
  rig.plant.rotors[0].position_rot = kExtendedRot;
  for (int i = 0; i < 6; ++i) {
    accept_drive();
    gateway.Tick(now_us += kTickUs, true);
  }
  ASSERT_GT(gateway.snapshot().motors[0].position_rot, 0.0);
  ASSERT_GT(gateway.snapshot().motors[1].position_rot, 0.0);
  rig.backend.SimulateDeviceReset(2);
  rig.backend.FreezeFeedback(2);
  // Drain the simulated reset on motor 2 before testing RestartMatch.
  gateway.Tick(now_us += kTickUs, false);
  gateway.Tick(now_us += kTickUs, false);
  gateway.Tick(now_us += kTickUs, false);
  const uint32_t resets_before = gateway.snapshot().counters.device_reset_count;
  // Re-enable and drive right before RestartMatch (no manual Neutral()).
  gateway.Tick(now_us += kTickUs, true);
  accept_drive();
  gateway.Tick(now_us += kTickUs, true);

  ASSERT_TRUE(rig.backend.RestartMatch(1.0, 2.0, 0.5));
  EXPECT_FALSE(rig.backend.PositionsArePhysical());
  for (int t = 1; t <= kPostRestartTicks; ++t) {
    gateway.Tick(now_us += kTickUs, false);
    const State& snap = gateway.snapshot();
    EXPECT_EQ(snap.counters.device_reset_count, resets_before)
        << "spurious reset on post-restart tick " << t;
    EXPECT_DOUBLE_EQ(snap.motors[0].position_rot, 0.0) << "tick " << t;
    EXPECT_DOUBLE_EQ(snap.motors[1].position_rot, 0.0) << "tick " << t;
    EXPECT_DOUBLE_EQ(snap.motors[0].voltage, 0.0) << "tick " << t;
    EXPECT_DOUBLE_EQ(snap.motors[1].voltage, 0.0) << "tick " << t;
  }

  // RestartController() and Configure() both clear restart_reads_.
  ASSERT_TRUE(rig.backend.RestartMatch(1.0, 2.0, 0.5));
  ASSERT_FALSE(rig.backend.PositionsArePhysical());
  rig.backend.RestartController();
  EXPECT_TRUE(rig.backend.PositionsArePhysical());

  ASSERT_TRUE(rig.backend.RestartMatch(1.0, 2.0, 0.5));
  ASSERT_FALSE(rig.backend.PositionsArePhysical());
  ASSERT_TRUE(rig.backend.Configure(cfg));
  EXPECT_TRUE(rig.backend.PositionsArePhysical());
}

// REQ-DEV-37: a plant-bound CANrange ignores prior SetCanRange() hysteresis
// state and std_dev_m, and fails closed to no surface on negative plant
// distances instead of clamping to 0 m.
TEST(SimPlant, WorldRangeIgnoresSetCanRangeAndFailsClosedOnNegativeDistance) {
  const Config cfg = CanRangeConfig();
  PlantRig rig;
  rig.backend.SetWorldRanges({{"coral_back", "back_ray"}});
  ASSERT_TRUE(rig.Configure(cfg)) << rig.backend.last_config_error()->message;

  // Pollute canranges_ via SetCanRange with detected=true and non-zero std_dev.
  // A plant reading inside [threshold - hysteresis, threshold + hysteresis]
  // (0.065 m for threshold=0.07, hysteresis=0.01) must remain undetected and
  // report std_dev_m == 0.0.
  constexpr double kMidBandM = 0.065;
  constexpr double kPollutedStdDevM = 0.25;
  rig.backend.SetCanRange(4, 0.01, /*detected=*/true, 5000.0, kPollutedStdDevM);
  rig.plant.distance_m[0] = kMidBandM;
  ASSERT_TRUE(rig.Read());
  EXPECT_TRUE(rig.state.sensors[0].valid);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].position_rot, kMidBandM);
  EXPECT_FALSE(rig.state.sensors[0].detected);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].pitch_rot, 0.0);

  // Trip detection below threshold - hysteresis, then feed a negative distance
  // sentinel: must fail closed to no surface (detected=false, distance=0,
  // signal=0) rather than clamping to 0 m and staying detected.
  rig.plant.distance_m[0] = 0.05;
  ASSERT_TRUE(rig.Read());
  ASSERT_TRUE(rig.state.sensors[0].detected);

  rig.plant.distance_m[0] = -1.0;
  ASSERT_TRUE(rig.Read());
  EXPECT_TRUE(rig.state.sensors[0].valid);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].position_rot, 0.0);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].velocity_rps, 0.0);
  EXPECT_FALSE(rig.state.sensors[0].detected);
  EXPECT_DOUBLE_EQ(rig.state.sensors[0].pitch_rot, 0.0);
}

}  // namespace
}  // namespace talos::hardware
