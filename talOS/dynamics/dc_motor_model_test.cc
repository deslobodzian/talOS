#include "talOS/dynamics/dc_motor_model.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace talos::dynamics {
namespace {

// REQ-DEV-10
TEST(DcMotorModel, MotorConstantsAndSteadyStateBalance) {
  for (const DcMotorSpec spec :
       {DcMotorSpec::KrakenX60(), DcMotorSpec::KrakenX44(),
        DcMotorSpec::Falcon500()}) {
    const double r = spec.resistance_ohm();
    const double ke = spec.back_emf_v_per_rps();
    const double kt = spec.torque_constant_nm_per_a();
    const double b = spec.no_load_damping_nm_per_radps();
    EXPECT_NEAR(12.0 / r, spec.stall_current_a_at_12v, 1e-9);
    // At 12 V unloaded free speed, stator current equals free_current_a_at_12v
    // and electromagnetic torque exactly balances no-load viscous damping.
    const double i_free = (12.0 - ke * spec.free_speed_rps_at_12v) / r;
    EXPECT_NEAR(i_free, spec.free_current_a_at_12v, 1e-9);
    constexpr double kTau = 6.28318530717958647692;
    EXPECT_NEAR(kt * i_free, b * kTau * spec.free_speed_rps_at_12v, 1e-12);
  }
}

// REQ-DEV-10
TEST(DcMotorModel, LimitWindingVoltageEnforcesStatorSupplyAndLeavesRegenFree) {
  const auto motor = DcMotorSpec::KrakenX60();
  // Stator cap at stall.
  bool supply_limited = false;
  const double v_stall = LimitWindingVoltage(motor, 12.0, 12.6, 0.0, 12.0, 80.0,
                                             40.0, &supply_limited);
  EXPECT_NEAR(v_stall / motor.resistance_ohm(), 80.0, 1e-9);
  EXPECT_FALSE(supply_limited);

  // Supply cap at high speed (50 rps -> V_bemf ~ 5.97 V, supply_limit 20 A at
  // 12 V limits power to 240 W, tighter than 80 A stator).
  supply_limited = false;
  const double v_high = LimitWindingVoltage(motor, 12.0, 12.0, 50.0, 12.0, 80.0,
                                            20.0, &supply_limited);
  EXPECT_TRUE(supply_limited);
  const double bemf = motor.back_emf_v_per_rps() * 50.0;
  const double p_draw = v_high * (v_high - bemf) / motor.resistance_ohm();
  EXPECT_NEAR(p_draw, 20.0 * 12.0, 1e-6);

  // Regenerative braking (V opposite to V - bemf) is not throttled by
  // supply_limit_a.
  supply_limited = false;
  const double v_regen = LimitWindingVoltage(motor, 0.0, 12.0, 50.0, 12.0, 80.0,
                                             5.0, &supply_limited);
  EXPECT_FALSE(supply_limited);
  // Bounded only by stator_limit_a (80 A * R below bemf).
  EXPECT_NEAR(v_regen, bemf - 80.0 * motor.resistance_ohm(), 1e-9);

  // Non-finite inputs return 0 safely.
  EXPECT_DOUBLE_EQ(
      LimitWindingVoltage(motor, std::numeric_limits<double>::quiet_NaN(), 12.0,
                          0.0, 12.0, 80.0, 40.0),
      0.0);
}

// REQ-DEV-10
TEST(DcMotorModel, QuasiStaticNormalForceUnloadsFrontAndConservesWeight) {
  // 60 kg robot, CG height 0.25 m, 4 symmetric wheels at (+-0.30, +-0.30).
  const double mass = 60.0;
  const double h = 0.25;
  const double sum_x2 = 4.0 * 0.30 * 0.30;
  const double sum_y2 = 4.0 * 0.30 * 0.30;
  const double n_static = mass * kGravityMps2 / 4.0;

  // cg_height_m == 0 reduces to uniform static load regardless of accel.
  EXPECT_DOUBLE_EQ(QuasiStaticNormalForce(mass, 0.0, 0.30, 0.30, sum_x2, sum_y2,
                                          4, 8.0, 4.0),
                   n_static);

  // Forward acceleration ax = 8 m/s^2 unloads front by m*h*x/sum_x2 * ax =
  // 60 * 0.25 * 0.30 / 0.36 * 8 = 100 N (~68% drop from 147.1 N to 47.1 N).
  const double n_fl =
      QuasiStaticNormalForce(mass, h, 0.30, 0.30, sum_x2, sum_y2, 4, 8.0, 0.0);
  const double n_rl =
      QuasiStaticNormalForce(mass, h, -0.30, 0.30, sum_x2, sum_y2, 4, 8.0, 0.0);
  EXPECT_NEAR(n_fl, n_static - 100.0, 1e-9);
  EXPECT_NEAR(n_rl, n_static + 100.0, 1e-9);
  EXPECT_NEAR(2.0 * n_fl + 2.0 * n_rl, mass * kGravityMps2, 1e-9);

  // Extreme acceleration floors unloaded normal force at 0 (no negative grip).
  EXPECT_DOUBLE_EQ(
      QuasiStaticNormalForce(mass, h, 0.30, 0.30, sum_x2, sum_y2, 4, 20.0, 0.0),
      0.0);
}

}  // namespace
}  // namespace talos::dynamics
