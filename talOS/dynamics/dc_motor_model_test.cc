#include "talOS/dynamics/dc_motor_model.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

namespace talos::dynamics {
namespace {

// REQ-DEV-10
TEST(DcMotorModel, MotorConstantsAndSteadyStateBalance) {
  for (const DcMotorSpec spec :
       {DcMotorSpec::KrakenX60(), DcMotorSpec::KrakenX60Foc(),
        DcMotorSpec::KrakenX44(), DcMotorSpec::KrakenX44Foc(),
        DcMotorSpec::Falcon500()}) {
    const double r = spec.resistance_ohm();
    const double ke = spec.back_emf_v_per_rps();
    const double kt = spec.torque_constant_nm_per_a();
    const double b = spec.no_load_damping_nm_per_radps();
    EXPECT_NEAR(12.0 / r, spec.stall_current_a_at_12v, 1e-9);
    const double i_free = (12.0 - ke * spec.free_speed_rps_at_12v) / r;
    EXPECT_NEAR(i_free, spec.free_current_a_at_12v, 1e-9);
    constexpr double kTau = 6.28318530717958647692;
    EXPECT_NEAR(kt * i_free, b * kTau * spec.free_speed_rps_at_12v, 1e-12);
  }
}

// REQ-DEV-10
TEST(DcMotorModel, KrakenFocSpecsDeliverHigherStallTorqueAndLowerResistance) {
  const auto x60 = DcMotorSpec::KrakenX60();
  const auto x60_foc = DcMotorSpec::KrakenX60Foc();
  EXPECT_NEAR(x60_foc.free_speed_rps_at_12v, 5800.0 / 60.0, 1e-12);
  EXPECT_DOUBLE_EQ(x60_foc.stall_current_a_at_12v, 483.0);
  EXPECT_DOUBLE_EQ(x60_foc.stall_torque_nm_at_12v, 9.37);
  EXPECT_DOUBLE_EQ(x60_foc.free_current_a_at_12v, 2.0);
  EXPECT_GT(x60_foc.stall_torque_nm_at_12v, x60.stall_torque_nm_at_12v);
  EXPECT_GT(x60_foc.stall_current_a_at_12v, x60.stall_current_a_at_12v);
  EXPECT_LT(x60_foc.resistance_ohm(), x60.resistance_ohm());
  EXPECT_LT(x60_foc.free_speed_rps_at_12v, x60.free_speed_rps_at_12v);

  const auto x44 = DcMotorSpec::KrakenX44();
  const auto x44_foc = DcMotorSpec::KrakenX44Foc();
  EXPECT_NEAR(x44_foc.free_speed_rps_at_12v, 7368.0 / 60.0, 1e-12);
  EXPECT_DOUBLE_EQ(x44_foc.stall_current_a_at_12v, 329.0);
  EXPECT_DOUBLE_EQ(x44_foc.stall_torque_nm_at_12v, 5.01);
  EXPECT_GT(x44_foc.stall_torque_nm_at_12v, x44.stall_torque_nm_at_12v);
  EXPECT_GT(x44_foc.stall_current_a_at_12v, x44.stall_current_a_at_12v);
  EXPECT_LT(x44_foc.resistance_ohm(), x44.resistance_ohm());
  EXPECT_LT(x44_foc.free_speed_rps_at_12v, x44.free_speed_rps_at_12v);
}

// REQ-DEV-10
TEST(DcMotorModel, LimitWindingVoltageEnforcesStatorSupplyAndLeavesRegenFree) {
  const auto motor = DcMotorSpec::KrakenX60();
  bool supply_limited = false;
  const double v_stall = LimitWindingVoltage(motor, 12.0, 12.6, 0.0, 12.0, 80.0,
                                             40.0, &supply_limited);
  EXPECT_NEAR(v_stall / motor.resistance_ohm(), 80.0, 1e-9);
  EXPECT_FALSE(supply_limited);

  supply_limited = false;
  const double v_high = LimitWindingVoltage(motor, 12.0, 12.0, 50.0, 12.0, 80.0,
                                            20.0, &supply_limited);
  EXPECT_TRUE(supply_limited);
  const double bemf = motor.back_emf_v_per_rps() * 50.0;
  const double p_draw = v_high * (v_high - bemf) / motor.resistance_ohm();
  EXPECT_NEAR(p_draw, 20.0 * 12.0, 1e-6);

  supply_limited = false;
  const double v_regen = LimitWindingVoltage(motor, 0.0, 12.0, 50.0, 12.0, 80.0,
                                             5.0, &supply_limited);
  EXPECT_FALSE(supply_limited);
  EXPECT_NEAR(v_regen, bemf - 80.0 * motor.resistance_ohm(), 1e-9);

  EXPECT_DOUBLE_EQ(
      LimitWindingVoltage(motor, std::numeric_limits<double>::quiet_NaN(), 12.0,
                          0.0, 12.0, 80.0, 40.0),
      0.0);
}

// REQ-DEV-10
TEST(DcMotorModel,
     QuasiStaticNormalForcesConservesWeightOnLiftoffAndAsymmetricLayouts) {
  const double mass = 60.0;
  const double h = 0.25;
  const double mg = mass * kGravityMps2;
  const std::array<double, 4> xs{0.30, 0.30, -0.30, -0.30};
  const std::array<double, 4> ys{0.30, -0.30, 0.30, -0.30};
  std::array<double, 4> n{};

  // 1. cg_height_m == 0 reduces to uniform static load mg / 4.
  QuasiStaticNormalForces(mass, 0.0, xs.data(), ys.data(), 4, 8.0, 4.0,
                          n.data());
  for (double ni : n) EXPECT_DOUBLE_EQ(ni, mg / 4.0);

  // 2. Moderate forward launch ax = 8 m/s^2 (all 4 grounded): front unloads
  // by 100 N (~68% drop), rear gains 100 N, sum == mg.
  QuasiStaticNormalForces(mass, h, xs.data(), ys.data(), 4, 8.0, 0.0, n.data());
  EXPECT_NEAR(n[0], mg / 4.0 - 100.0, 1e-9);
  EXPECT_NEAR(n[1], mg / 4.0 - 100.0, 1e-9);
  EXPECT_NEAR(n[2], mg / 4.0 + 100.0, 1e-9);
  EXPECT_NEAR(n[3], mg / 4.0 + 100.0, 1e-9);
  EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], mg, 1e-6);

  // 3. Hard launch ax = 20 m/s^2 (past pitch liftoff threshold 11.77 m/s^2):
  // front wheels lift off (N_front == 0), rear wheels share mg exactly (ZERO
  // phantom traction > mg).
  QuasiStaticNormalForces(mass, h, xs.data(), ys.data(), 4, 20.0, 0.0,
                          n.data());
  EXPECT_DOUBLE_EQ(n[0], 0.0);
  EXPECT_DOUBLE_EQ(n[1], 0.0);
  EXPECT_NEAR(n[2], 0.5 * mg, 1e-6);
  EXPECT_NEAR(n[3], 0.5 * mg, 1e-6);
  EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], mg, 1e-6);

  // 4. Diagonal decel ax = 7.7, ay = 7.7 m/s^2: FL lifts off (0), remaining 3
  // wheels satisfy exact vertical + pitch + roll equilibrium with sum == mg.
  QuasiStaticNormalForces(mass, h, xs.data(), ys.data(), 4, 7.7, 7.7, n.data());
  EXPECT_DOUBLE_EQ(n[0], 0.0);
  EXPECT_GT(n[1], 0.0);
  EXPECT_GT(n[2], 0.0);
  EXPECT_GT(n[3], 0.0);
  EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], mg, 1e-6);
  double pitch_m = 0.0;
  double roll_m = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    pitch_m += xs[i] * n[i];
    roll_m += ys[i] * n[i];
  }
  EXPECT_NEAR(pitch_m, -mass * h * 7.7, 1e-6);
  EXPECT_NEAR(roll_m, -mass * h * 7.7, 1e-6);

  // 5. Extreme diagonal ax = 20, ay = 20 m/s^2: single loaded corner carries
  // mg exactly (no negative loads, sum == mg).
  QuasiStaticNormalForces(mass, h, xs.data(), ys.data(), 4, 20.0, 20.0,
                          n.data());
  EXPECT_DOUBLE_EQ(n[0], 0.0);
  EXPECT_DOUBLE_EQ(n[1], 0.0);
  EXPECT_DOUBLE_EQ(n[2], 0.0);
  EXPECT_NEAR(n[3], mg, 1e-6);

  // 6. Asymmetric 3-wheel delta (0.35, 0), (-0.25, +0.30), (-0.25, -0.30) at
  // ax = 8.0 m/s^2: exact weight conservation sum == mg and exact pitch moment.
  const std::array<double, 3> tri_x{0.35, -0.25, -0.25};
  const std::array<double, 3> tri_y{0.0, 0.30, -0.30};
  std::array<double, 3> tri_n{};
  QuasiStaticNormalForces(mass, h, tri_x.data(), tri_y.data(), 3, 8.0, 0.0,
                          tri_n.data());
  for (double ni : tri_n) EXPECT_GE(ni, 0.0);
  EXPECT_NEAR(tri_n[0] + tri_n[1] + tri_n[2], mg, 1e-6);
  EXPECT_NEAR(tri_x[0] * tri_n[0] + tri_x[1] * tri_n[1] + tri_x[2] * tri_n[2],
              -mass * h * 8.0, 1e-6);
  EXPECT_NEAR(tri_y[0] * tri_n[0] + tri_y[1] * tri_n[1] + tri_y[2] * tri_n[2],
              0.0, 1e-6);
}

// REQ-DEV-10, REQ-DEV-53
TEST(DcMotorModel, QuasiStaticNormalForcesHandlesHorizontalCgOffsetAndLiftoff) {
  constexpr double kMassKg = 60.0;
  constexpr double kCgHeightM = 0.25;
  const double mg = kMassKg * kGravityMps2;
  const std::array<double, 4> xs{0.30, 0.30, -0.30, -0.30};
  const std::array<double, 4> ys{0.30, -0.30, 0.30, -0.30};
  std::array<double, 4> n{};

  // 1. Forward horizontal CG offset (cg_x = +0.10 m) even with cg_height = 0:
  // front axle carries 2/3 mg (1/3 mg per wheel), rear carries 1/3 mg (1/6 mg).
  QuasiStaticNormalForces(kMassKg, 0.0, xs.data(), ys.data(), 4, 0.0, 0.0,
                          n.data(), /*cg_offset_x_m=*/0.10,
                          /*cg_offset_y_m=*/0.0);
  EXPECT_NEAR(n[0], mg / 3.0, 1e-9);
  EXPECT_NEAR(n[1], mg / 3.0, 1e-9);
  EXPECT_NEAR(n[2], mg / 6.0, 1e-9);
  EXPECT_NEAR(n[3], mg / 6.0, 1e-9);
  EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], mg, 1e-9);

  // 2. Combined 2D CG offset + vertical load transfer satisfies exact moment
  // equilibrium about the CG (cg_x, cg_y, cg_height).
  constexpr double kCgX = 0.10;
  constexpr double kCgY = -0.05;
  constexpr double kAx = 4.0;
  constexpr double kAy = -3.0;
  QuasiStaticNormalForces(kMassKg, kCgHeightM, xs.data(), ys.data(), 4, kAx,
                          kAy, n.data(), kCgX, kCgY);
  double sum_n = 0.0;
  double pitch_about_cg = 0.0;
  double roll_about_cg = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_GT(n[i], 0.0);
    sum_n += n[i];
    pitch_about_cg += (xs[i] - kCgX) * n[i];
    roll_about_cg += (ys[i] - kCgY) * n[i];
  }
  EXPECT_NEAR(sum_n, mg, 1e-6);
  EXPECT_NEAR(pitch_about_cg, -kMassKg * kCgHeightM * kAx, 1e-6);
  EXPECT_NEAR(roll_about_cg, -kMassKg * kCgHeightM * kAy, 1e-6);

  // 3. CG offset beyond front axle (+0.40 m > +0.30 m) pins rear wheels to 0
  // and conserves exact weight mg across front wheels without phantom traction.
  QuasiStaticNormalForces(kMassKg, 0.0, xs.data(), ys.data(), 4, 0.0, 0.0,
                          n.data(), /*cg_offset_x_m=*/0.40,
                          /*cg_offset_y_m=*/0.0);
  EXPECT_NEAR(n[0], 0.5 * mg, 1e-6);
  EXPECT_NEAR(n[1], 0.5 * mg, 1e-6);
  EXPECT_DOUBLE_EQ(n[2], 0.0);
  EXPECT_DOUBLE_EQ(n[3], 0.0);
  EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], mg, 1e-6);
}

}  // namespace
}  // namespace talos::dynamics
