#include "talOS/systemcore/can_budget.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

#include "talOS/systemcore/voltage_duty_cap.h"

namespace talos::systemcore::can_budget {
namespace {

// REQ-DEV-34, REQ-CONTRACT-40
TEST(CanBudgetTest, CapsNonCriticalSignalRatesWhileKeepingYawAndMotionAt250Hz) {
  constexpr double kStatusHz = 250.0;
  EXPECT_DOUBLE_EQ(MotorDiagnosticHz(kStatusHz, /*is_master_output=*/false),
                   10.0);
  EXPECT_DOUBLE_EQ(MotorDiagnosticHz(kStatusHz, /*is_master_output=*/true),
                   20.0);
  EXPECT_DOUBLE_EQ(MotorDiagnosticHz(8.0, /*is_master_output=*/true), 8.0);
  EXPECT_DOUBLE_EQ(MotorTempHz(kStatusHz), 2.0);
  EXPECT_DOUBLE_EQ(DiagnosticMaxAgeS(kStatusHz), 0.25);
  EXPECT_DOUBLE_EQ(TempMaxAgeS(kStatusHz), 1.25);
  EXPECT_DOUBLE_EQ(TempMaxAgeS(1.0), 2.5);

  EXPECT_DOUBLE_EQ(
      SensorSignalHz(hardware::SensorKind::kCANcoder, false, kStatusHz), 50.0);
  EXPECT_DOUBLE_EQ(
      SensorSignalHz(hardware::SensorKind::kPigeon2, false, kStatusHz), 250.0);
  EXPECT_DOUBLE_EQ(
      SensorSignalHz(hardware::SensorKind::kPigeon2, true, kStatusHz), 100.0);
  EXPECT_DOUBLE_EQ(
      SensorSignalHz(hardware::SensorKind::kCANrange, false, kStatusHz), 100.0);

  EXPECT_DOUBLE_EQ(OptimizeHzForSensor(hardware::SensorKind::kCANcoder), 4.0);
  EXPECT_DOUBLE_EQ(OptimizeHzForSensor(hardware::SensorKind::kPigeon2), 0.0);
  EXPECT_DOUBLE_EQ(OptimizeHzForSensor(hardware::SensorKind::kCANrange), 0.0);
}

// REQ-SAFE-01
TEST(CanBudgetTest, NeutralSendsImmediatelyOnTransitionAndRefreshesAt25Hz) {
  MotorTxThrottle throttle;
  constexpr std::size_t kSlot = 0;

  // First neutral after boot/reset sends immediately.
  EXPECT_TRUE(throttle.ShouldSendNeutral(kSlot, 100'000));
  throttle.RecordNeutral(kSlot, 100'000, /*ok=*/true);

  // Within 40 ms refresh window, redundant neutral is suppressed.
  EXPECT_FALSE(throttle.ShouldSendNeutral(kSlot, 104'000));
  EXPECT_FALSE(throttle.ShouldSendNeutral(kSlot, 139'999));

  // At 40 ms, neutral heartbeat refreshes.
  EXPECT_TRUE(throttle.ShouldSendNeutral(kSlot, 140'000));
  throttle.RecordNeutral(kSlot, 140'000, /*ok=*/true);
  EXPECT_FALSE(throttle.ShouldSendNeutral(kSlot, 144'000));

  // Force (shutdown) always sends immediately.
  EXPECT_TRUE(throttle.ShouldSendNeutral(kSlot, 144'000, /*force=*/true));

  // Send failure invalidates slot so next tick retries immediately.
  throttle.RecordNeutral(kSlot, 144'000, /*ok=*/false);
  EXPECT_TRUE(throttle.ShouldSendNeutral(kSlot, 148'000));
}

// REQ-SAFE-01
TEST(CanBudgetTest,
     ActiveSendsImmediatelyOnAnyChangeAndNeutralizesWithZeroDelay) {
  MotorTxThrottle throttle;
  constexpr std::size_t kSlot = 2;
  const hardware::MotorRequest vel_cmd{
      .id = 4,
      .mode = hardware::Mode::kVelocity,
      .slot = 0,
      .demand = 5.0,
      .feedforward_v = 0.2,
  };

  // Start confirmed neutral.
  throttle.RecordNeutral(kSlot, 10'000, /*ok=*/true);

  // Transition neutral -> active sends immediately.
  EXPECT_TRUE(throttle.ShouldSendActive(kSlot, vel_cmd, 0.0, 14'000));
  throttle.RecordActive(kSlot, vel_cmd, 0.0, 14'000, /*ok=*/true);

  // Identical command suppressed within 20 ms (50 Hz refresh).
  EXPECT_FALSE(throttle.ShouldSendActive(kSlot, vel_cmd, 0.0, 18'000));
  EXPECT_FALSE(throttle.ShouldSendActive(kSlot, vel_cmd, 0.0, 33'999));
  EXPECT_TRUE(throttle.ShouldSendActive(kSlot, vel_cmd, 0.0, 34'000));

  // Any demand, feedforward, slot, or duty_cap change sends immediately at 4
  // ms.
  hardware::MotorRequest changed = vel_cmd;
  changed.demand = 5.01;
  EXPECT_TRUE(throttle.ShouldSendActive(kSlot, changed, 0.0, 18'000));
  EXPECT_TRUE(throttle.ShouldSendActive(kSlot, vel_cmd, 0.95, 18'000));

  // Transition active -> neutral sends immediately (0 ms stop latency).
  EXPECT_TRUE(throttle.ShouldSendNeutral(kSlot, 18'000));
}

// REQ-SAFE-07, REQ-SAFE-09, REQ-SAFE-44
TEST(CanBudgetTest, VoltageDutyCapFailsClosedAndClampsToUnitRange) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(VoltageDutyCap(nan, 12.0), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(inf, 12.0), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(6.0, nan), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(6.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(6.0, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(-2.0, 12.0), 0.0);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(6.0, 12.0), 0.5);
  EXPECT_DOUBLE_EQ(VoltageDutyCap(15.0, 12.0), 1.0);
}

}  // namespace
}  // namespace talos::systemcore::can_budget
