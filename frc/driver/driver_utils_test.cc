#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "frc/driver/field_oriented.h"
#include "frc/driver/heading_hold.h"
#include "frc/driver/stick_shaper.h"

namespace driver {
namespace {

constexpr double kQuarterTurnRad = std::numbers::pi / 2.0;

// --- StickShaper ------------------------------------------------------------

TEST(StickShaper, RadialDeadbandAndUnitCircleCapPreserveDirection) {
  const StickShaperConfig cfg{.deadband_frac = 0.05};
  const ShapedStick inside = ShapeStick({0.03, 0.03, 0.04}, cfg, 4.0, 6.0);
  EXPECT_TRUE(inside.finite);
  EXPECT_TRUE(inside.translation_neutral);
  EXPECT_TRUE(inside.rotation_neutral);
  EXPECT_DOUBLE_EQ(inside.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(inside.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(inside.omega_radps, 0.0);

  // Diagonal full stick (1, 1) clamps to unit circle -> 4 / sqrt(2) per axis.
  const ShapedStick diag = ShapeStick({1.0, 1.0, 0.0}, cfg, 4.0, 6.0);
  EXPECT_TRUE(diag.finite);
  EXPECT_FALSE(diag.translation_neutral);
  EXPECT_NEAR(diag.vx_mps, 4.0 / std::sqrt(2.0), 1e-12);
  EXPECT_NEAR(diag.vy_mps, 4.0 / std::sqrt(2.0), 1e-12);
}

TEST(StickShaper, ExponentAndSlowModeScaleOutputsSmoothly) {
  const StickShaperConfig squared{
      .deadband_frac = 0.1,
      .translation_exponent = 2.0,
      .rotation_exponent = 2.0,
  };
  // Halfway past deadband: raw = 0.55 -> deadbanded = 0.5 -> squared = 0.25.
  const ShapedStick slow =
      ShapeStick({0.55, 0.0, -0.55}, squared, 4.0, 8.0, 0.5, 0.25);
  EXPECT_TRUE(slow.finite);
  EXPECT_NEAR(slow.vx_mps, 0.25 * 4.0 * 0.5, 1e-12);
  EXPECT_NEAR(slow.vy_mps, 0.0, 1e-12);
  EXPECT_NEAR(slow.omega_radps, -0.25 * 8.0 * 0.25, 1e-12);

  // Full stick still reaches full scaled speed regardless of exponent.
  const ShapedStick full = ShapeStick({1.0, 0.0, 1.0}, squared, 4.0, 8.0);
  EXPECT_NEAR(full.vx_mps, 4.0, 1e-12);
  EXPECT_NEAR(full.omega_radps, 8.0, 1e-12);
}

TEST(StickShaper, FailsClosedOnNonFiniteOrNegativeScale) {
  const StickShaperConfig cfg{.deadband_frac = 0.05};
  EXPECT_FALSE(ShapeStick({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
                          cfg, 4.0, 6.0)
                   .finite);
  EXPECT_FALSE(ShapeStick({0.5, 0.0, 0.0}, cfg, 4.0, 6.0, -0.5, 1.0).finite);
  EXPECT_FALSE(ShapeStick({0.5, 0.0, 0.0}, cfg, 4.0, 6.0,
                          std::numeric_limits<double>::infinity(), 1.0)
                   .finite);
}

// --- HeadingHold ------------------------------------------------------------

TEST(HeadingHold, RejectsNegativeOrNonFiniteParams) {
  EXPECT_THROW((HeadingHold{-1.0}), std::invalid_argument);
  EXPECT_THROW((HeadingHold{std::numeric_limits<double>::quiet_NaN()}),
               std::invalid_argument);
  EXPECT_THROW((HeadingHold{1.0, -0.1}), std::invalid_argument);
}

TEST(HeadingHold, SettlesUntilTurnStopsThenHoldsWrappedHeading) {
  HeadingHold hold{4.0, 0.1};
  // First tick latches after seeing stopped measured omega.
  EXPECT_DOUBLE_EQ(hold.Apply(0.0, true, 1.0, 0.0, 6.0), 0.0);
  EXPECT_FALSE(hold.settling());
  EXPECT_DOUBLE_EQ(hold.hold_yaw_rad(), 1.0);

  // Perturbation of -0.2 rad produces +0.8 rad/s correction.
  EXPECT_NEAR(hold.Apply(0.0, true, 0.8, 0.0, 6.0), 0.8, 1e-12);

  // Manual turn re-enters settling; coasting omega >= 0.1 keeps following yaw.
  EXPECT_DOUBLE_EQ(hold.Apply(2.0, true, 1.2, 2.0, 6.0), 2.0);
  EXPECT_TRUE(hold.settling());
  EXPECT_DOUBLE_EQ(hold.Apply(0.0, true, 1.4, 0.5, 6.0), 0.0);
  EXPECT_TRUE(hold.settling());
  EXPECT_DOUBLE_EQ(hold.Apply(0.0, true, 1.5, 0.05, 6.0), 0.0);
  EXPECT_FALSE(hold.settling());
  EXPECT_DOUBLE_EQ(hold.hold_yaw_rad(), 1.5);

  // Stale heading releases hold immediately without commanding.
  EXPECT_DOUBLE_EQ(hold.Apply(0.0, false, 1.0, 0.0, 6.0), 0.0);
  EXPECT_FALSE(hold.holding());
}

// --- FieldOrientedFrame -----------------------------------------------------

TEST(FieldOrientedFrame, WaitsForNeutralOnHeadingDropAndRotatesByOffset) {
  FieldOrientedFrame frame{true};
  frame.OnUnarmedStep(true, true, true);
  EXPECT_EQ(frame.frame(), DriveFrame::kField);

  // Robot rotated +90 deg CCW: driver +X maps to robot -Y.
  const auto [vx1, vy1] =
      frame.Resolve(2.0, 0.0, false, true, kQuarterTurnRad, true);
  EXPECT_NEAR(vx1, 0.0, 1e-12);
  EXPECT_NEAR(vy1, -2.0, 1e-12);

  // Re-zero at +90 deg: driver +X now maps to robot +X.
  frame.Rezero(kQuarterTurnRad);
  const auto [vx2, vy2] =
      frame.Resolve(2.0, 0.0, false, true, kQuarterTurnRad, true);
  EXPECT_NEAR(vx2, 2.0, 1e-12);
  EXPECT_NEAR(vy2, 0.0, 1e-12);

  // Heading drops while stick is held -> translation zeroed until neutral.
  const auto [vx3, vy3] =
      frame.Resolve(2.0, 0.0, false, false, kQuarterTurnRad, true);
  EXPECT_EQ(frame.frame(), DriveFrame::kWaitingForNeutral);
  EXPECT_DOUBLE_EQ(vx3, 0.0);
  EXPECT_DOUBLE_EQ(vy3, 0.0);

  // Neutral stick switches cleanly to robot-relative while heading stays stale.
  (void)frame.Resolve(0.0, 0.0, true, false, kQuarterTurnRad, true);
  EXPECT_EQ(frame.frame(), DriveFrame::kRobot);
  const auto [vx4, vy4] =
      frame.Resolve(2.0, 0.0, false, false, kQuarterTurnRad, true);
  EXPECT_DOUBLE_EQ(vx4, 2.0);
  EXPECT_DOUBLE_EQ(vy4, 0.0);

  // Temporary robot-relative override bypasses field rotation cleanly.
  frame.OnFreshHeading(true, true);
  frame.SetFrame(DriveFrame::kField);
  const auto [vx5, vy5] =
      frame.Resolve(2.0, 0.0, false, true, std::numbers::pi, false);
  EXPECT_DOUBLE_EQ(vx5, 2.0);
  EXPECT_DOUBLE_EQ(vy5, 0.0);
}

}  // namespace
}  // namespace driver
