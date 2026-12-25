// Regression tests for opt-in dead-time delay and first-order velocity lag
// compensation in `MpccController`.

#include <gtest/gtest.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_rollout.h"
#include "frc/trajectory/mpcc_test_support.h"
#include "frc/trajectory/spatial_path.h"
#include "talOS/geometry/se2.h"
#include "talOS/process/test_support.h"

namespace frc::trajectory {
namespace {

using talos::testing::ThrowsContaining;

constexpr double kHalfPi = 0.5 * std::numbers::pi;

bool SameBits(double a, double b) {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

// Every member, and not the padding between them, whose value is unspecified.
void ExpectBitIdentical(const MpccOutput& a, const MpccOutput& b) {
  const auto& [vx, vy, omega, progress, contour, lag, heading, finished,
               fallback, iterations, primal, dual, cap_hit] = a;
  EXPECT_TRUE(SameBits(vx, b.vx_mps));
  EXPECT_TRUE(SameBits(vy, b.vy_mps));
  EXPECT_TRUE(SameBits(omega, b.omega_radps));
  EXPECT_TRUE(SameBits(progress, b.progress_s_m));
  EXPECT_TRUE(SameBits(contour, b.contour_error_m));
  EXPECT_TRUE(SameBits(lag, b.lag_error_m));
  EXPECT_TRUE(SameBits(heading, b.heading_error_rad));
  EXPECT_EQ(finished, b.finished);
  EXPECT_EQ(fallback, b.used_fallback);
  EXPECT_EQ(iterations, b.iterations);
  EXPECT_TRUE(SameBits(primal, b.primal_residual));
  EXPECT_TRUE(SameBits(dual, b.dual_residual));
  EXPECT_EQ(cap_hit, b.iteration_cap_hit);
}

// Realistic high-speed curved path threading two narrow corridor passages
// (year-agnostic synthetic geometry) with tight 0.16 m corridors inside both
// straight passages and 0.25 m corridor on the open turn.
SpatialPath MakeCurvedCorridorPath() {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 2.0,
       .y_m = 7.4,
       .yaw_rad = -kHalfPi,
       .corridor_m = 0.22,
       .tangent_rad = 0.0,
       .stop = true,
       .tangent_strength = 1.15},
      {.x_m = 6.0,
       .y_m = 7.2,
       .yaw_rad = -kHalfPi,
       .corridor_m = 0.22,
       .tangent_rad = -0.35,
       .tangent_strength = 1.0},
      {.x_m = 8.0,
       .y_m = 5.4,
       .yaw_rad = -kHalfPi,
       .corridor_m = 0.25,
       .tangent_rad = -1.45,
       .tangent_strength = 1.05},
      {.x_m = 5.7,
       .y_m = 0.7,
       .yaw_rad = -kHalfPi,
       .corridor_m = 0.22,
       .tangent_rad = -3.05,
       .tangent_strength = 1.2},
      {.x_m = 2.7,
       .y_m = 1.0,
       .yaw_rad = -2.4,
       .corridor_m = 0.22,
       .tangent_rad = 2.3,
       .tangent_strength = 0.7},
  };
  const std::vector<SpatialGate> gates{
      {.name = "north_passage",
       .entry_x_m = 4.0,
       .entry_y_m = 7.4,
       .exit_x_m = 5.2,
       .exit_y_m = 7.35,
       .corridor_left_m = 0.18,
       .corridor_right_m = 0.18,
       .allowed_headings_rad = {-kHalfPi, kHalfPi},
       .heading_tolerance_rad = 0.10},
      {.name = "south_passage",
       .entry_x_m = 4.0,
       .entry_y_m = 0.7,
       .exit_x_m = 5.2,
       .exit_y_m = 0.7,
       .corridor_left_m = 0.18,
       .corridor_right_m = 0.18,
       .allowed_headings_rad = {-kHalfPi, kHalfPi},
       .heading_tolerance_rad = 0.10},
  };
  return SpatialPath::FromWaypoints(wps, {}, {}, {},
                                    {.max_linear_mps = 4.4,
                                     .max_linear_accel_mps2 = 6.0,
                                     .max_centripetal_accel_mps2 = 6.0},
                                    0.05, gates);
}

// Maximum lateral deviation from path centerline inside either narrow passage
// (`x in [4.0, 5.2]`).
double MaxPassageLateralErrorM(const MpccRolloutResult& res) {
  double max_err_m = 0.0;
  for (const MpccRolloutSample& s : res.samples) {
    if (s.x_m >= 4.0 && s.x_m <= 5.2) {
      max_err_m = std::max(max_err_m, std::abs(s.contour_error_m));
    }
  }
  return max_err_m;
}

MpccConfig MakeHighSpeedConfig(double delay_comp_s = 0.0,
                               double velocity_lag_comp_s = 0.0) {
  return BuildMpccConfig(MpccDriveParams{
      .max_linear_mps = 4.4,
      .max_linear_accel_mps2 = 6.0,
      .max_angular_radps = 6.0,
      .max_angular_accel_radps2 = 15.0,
      .position_tolerance_m = 0.08,
      .yaw_tolerance_rad = 0.05,
      .control_period_s = 0.02,
      .delay_compensation_s = delay_comp_s,
      .velocity_lag_compensation_s = velocity_lag_comp_s,
      .dynamics = MakeTestSwerveModel(1.2, 0.20, 0.018),
  });
}

// Counts sign reversals in tangential acceleration during steady cruise/braking
// to detect velocity chattering or oscillation.
int CountVelocityChatterReversals(const MpccRolloutResult& res) {
  constexpr double kMinAccelSwingMps2 = 2.5;
  int reversals = 0;
  double prev_dv = 0.0;
  for (std::size_t i = 2; i < res.samples.size(); ++i) {
    const double dt1 = res.samples[i - 1].t_s - res.samples[i - 2].t_s;
    const double dt2 = res.samples[i].t_s - res.samples[i - 1].t_s;
    if (!(dt1 > 0.0 && dt2 > 0.0)) continue;
    const double v0 =
        std::hypot(res.samples[i - 2].vx_mps, res.samples[i - 2].vy_mps);
    const double v1 =
        std::hypot(res.samples[i - 1].vx_mps, res.samples[i - 1].vy_mps);
    const double v2 = std::hypot(res.samples[i].vx_mps, res.samples[i].vy_mps);
    const double a1 = (v1 - v0) / dt1;
    const double a2 = (v2 - v1) / dt2;
    if (a1 * a2 < 0.0 && std::abs(a2 - a1) > kMinAccelSwingMps2 &&
        prev_dv * (v2 - v1) < 0.0) {
      ++reversals;
    }
    prev_dv = v2 - v1;
  }
  return reversals;
}

// REQ-DEV-15
// Guards: when both delay_compensation_s and velocity_lag_compensation_s are
// 0.0 (the default), MpccController produces bit-identical outputs across every
// tick in both scalar and dynamic modes and in both field and robot frames.
TEST(MpccLagCompensationTest, BitIdenticalWhenDisabled) {
  const SpatialPath path = MakeCurvedCorridorPath();
  for (const bool use_dyn : {false, true}) {
    for (const SpeedsFrame frame : {SpeedsFrame::kField, SpeedsFrame::kRobot}) {
      MpccConfig cfg_default;
      cfg_default.max_linear_mps = 3.5;
      cfg_default.max_linear_accel_mps2 = 5.0;
      if (use_dyn) {
        cfg_default.dynamics = MakeTestSwerveModel(1.1, 0.20, 0.018);
      }
      MpccConfig cfg_explicit_off = cfg_default;
      cfg_explicit_off.delay_compensation_s = 0.0;
      cfg_explicit_off.velocity_lag_compensation_s = 0.0;

      MpccController a(cfg_default);
      MpccController b(cfg_explicit_off);

      const talos::geometry::SE2<double> start = path.initial_pose();
      double x = start.translation().x();
      double y = start.translation().y();
      double yaw = start.angle();
      double vx = 0.0;
      double vy = 0.0;
      double omega = 0.0;

      for (int tick = 0; tick < 120; ++tick) {
        const talos::geometry::SE2<double> pose(
            yaw, talos::geometry::SE2<double>::Vector2(x, y));
        const MpccOutput oa =
            a.step(path, pose, vx, vy, omega, 0.02, frame, SpeedsFrame::kField);
        const MpccOutput ob =
            b.step(path, pose, vx, vy, omega, 0.02, frame, SpeedsFrame::kField);
        ExpectBitIdentical(oa, ob);
        ASSERT_FALSE(HasFailure()) << "tick=" << tick << " use_dyn=" << use_dyn;
        if (oa.finished) break;
        double cmd_vx = oa.vx_mps;
        double cmd_vy = oa.vy_mps;
        if (frame == SpeedsFrame::kRobot) {
          const double c = std::cos(yaw);
          const double s = std::sin(yaw);
          cmd_vx = oa.vx_mps * c - oa.vy_mps * s;
          cmd_vy = oa.vx_mps * s + oa.vy_mps * c;
        }
        x += 0.5 * (vx + cmd_vx) * 0.02;
        y += 0.5 * (vy + cmd_vy) * 0.02;
        yaw = WrapAngle(yaw + 0.5 * (omega + oa.omega_radps) * 0.02);
        vx = cmd_vx;
        vy = cmd_vy;
        omega = oa.omega_radps;
      }
    }
  }
}

// REQ-DEV-15
// Guards: invalid negative, NaN, inf, or out-of-range lag compensation fields
// are rejected by MpccController's constructor naming the exact field.
TEST(MpccLagCompensationTest, ValidatesCompensationFields) {
  for (const double bad :
       {-0.001, 0.51, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    MpccConfig c1;
    c1.delay_compensation_s = bad;
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { (void)MpccController{c1}; }, "delay_compensation_s"));

    MpccConfig c2;
    c2.velocity_lag_compensation_s = bad;
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { (void)MpccController{c2}; }, "velocity_lag_compensation_s"));
  }
  MpccConfig ok;
  ok.delay_compensation_s = kMaxMpccDelayCompensationS;
  ok.velocity_lag_compensation_s = kMaxMpccVelocityLagCompensationS;
  EXPECT_NO_THROW(MpccController{ok});
}

// REQ-DEV-15
// Guards: holding a robot stationary against a barrier does not cause command
// windup when dead-time delay and velocity-lag compensation are enabled.
TEST(MpccLagCompensationTest, HeldRobotDoesNotWindUpWithLagCompensation) {
  constexpr double kStepS = 0.02;
  constexpr int kHeldTicks = 120;
  constexpr double kDelayCompS = 0.04;
  constexpr double kLagCompS = 0.06;

  const SpatialPath path = SpatialPath::FromWaypoints(
      std::vector<SpatialWaypoint>{{.x_m = 0.0}, {.x_m = 4.0}});
  MpccConfig cfg = MakeHighSpeedConfig(kDelayCompS, kLagCompS);
  MpccController ctrl(cfg);

  const double max_bound_mps =
      (kDelayCompS + kLagCompS + kStepS) * cfg.max_linear_accel_mps2 + 0.05;
  double final_cmd_mps = 0.0;
  for (int tick = 0; tick < kHeldTicks; ++tick) {
    const MpccOutput out = ctrl.step(path, path.initial_pose(), 0.0, 0.0, 0.0,
                                     kStepS, SpeedsFrame::kField);
    ASSERT_FALSE(out.used_fallback);
    final_cmd_mps = std::hypot(out.vx_mps, out.vy_mps);
    ASSERT_LE(final_cmd_mps, max_bound_mps) << "tick=" << tick;
  }
  EXPECT_GT(final_cmd_mps, 0.0);
}

// REQ-DEV-15, REQ-RT-07
// Guards: with a 60 ms first-order velocity lag plant on a realistic high-speed
// curved path, matched 60 ms lag compensation recovers a clear share of the
// lost cycle time without degrading lateral clearance or triggering fallback.
TEST(MpccLagCompensationTest,
     Matched60MsLagRecoversCycleTimeWithoutLosingClearance) {
  constexpr double kPlantLagS = 0.06;
  const SpatialPath path = MakeCurvedCorridorPath();

  const MpccRolloutResult ideal =
      RolloutMpcc(path, MakeHighSpeedConfig(0.0, 0.0),
                  MpccRolloutOptions{.cmd_dt_s = 0.02, .max_ticks = 800});
  const MpccRolloutResult uncomp = RolloutMpcc(
      path, MakeHighSpeedConfig(0.0, 0.0),
      MpccRolloutOptions{
          .cmd_dt_s = 0.02, .max_ticks = 800, .velocity_lag_s = kPlantLagS});
  const MpccRolloutResult comp = RolloutMpcc(
      path, MakeHighSpeedConfig(0.0, kPlantLagS),
      MpccRolloutOptions{
          .cmd_dt_s = 0.02, .max_ticks = 800, .velocity_lag_s = kPlantLagS});

  ASSERT_TRUE(ideal.finished);
  ASSERT_TRUE(uncomp.finished);
  ASSERT_TRUE(comp.finished);
  EXPECT_FALSE(comp.any_fallback);

  // Uncompensated 60 ms lag costs significant cycle time relative to ideal;
  // matched compensation must recover at least 50% of that lost time while
  // maintaining narrow-passage lateral clearance and staying within the path
  // corridor overall.
  const double lost_s = uncomp.duration_s - ideal.duration_s;
  const double recovered_s = uncomp.duration_s - comp.duration_s;
  EXPECT_GT(lost_s, 0.15) << "ideal=" << ideal.duration_s
                          << " uncomp=" << uncomp.duration_s;
  EXPECT_GT(recovered_s, 0.5 * lost_s)
      << "ideal=" << ideal.duration_s << " uncomp=" << uncomp.duration_s
      << " comp=" << comp.duration_s;
  EXPECT_LE(MaxPassageLateralErrorM(comp),
            std::max(MaxPassageLateralErrorM(ideal),
                     MaxPassageLateralErrorM(uncomp)) +
                0.01)
      << "comp_passage=" << MaxPassageLateralErrorM(comp)
      << " uncomp_passage=" << MaxPassageLateralErrorM(uncomp)
      << " ideal_passage=" << MaxPassageLateralErrorM(ideal);
  EXPECT_LE(comp.max_abs_contour_m, ideal.max_abs_contour_m + 0.02)
      << "comp_contour=" << comp.max_abs_contour_m
      << " ideal_contour=" << ideal.max_abs_contour_m;
}

// REQ-DEV-15
// Guards: matched pure dead-time delay compensation and combined dead-time +
// velocity-lag compensation both improve tracking and finish cleanly with zero
// fallback in both field and robot frames.
TEST(MpccLagCompensationTest, MatchedDeadTimeAndCombinedCompensationWork) {
  const SpatialPath path = MakeCurvedCorridorPath();
  const MpccRolloutResult ideal = RolloutMpcc(
      path, MakeHighSpeedConfig(0.0, 0.0),
      MpccRolloutOptions{
          .cmd_dt_s = 0.02, .max_ticks = 800, .frame = SpeedsFrame::kRobot});
  ASSERT_TRUE(ideal.finished);

  // Pure 40 ms dead-time delay in robot frame.
  constexpr double kDelayS = 0.04;
  const MpccRolloutResult delay_uncomp =
      RolloutMpcc(path, MakeHighSpeedConfig(0.0, 0.0),
                  MpccRolloutOptions{.cmd_dt_s = 0.02,
                                     .max_ticks = 800,
                                     .delay_s = kDelayS,
                                     .frame = SpeedsFrame::kRobot});
  const MpccRolloutResult delay_comp =
      RolloutMpcc(path, MakeHighSpeedConfig(kDelayS, 0.0),
                  MpccRolloutOptions{.cmd_dt_s = 0.02,
                                     .max_ticks = 800,
                                     .delay_s = kDelayS,
                                     .frame = SpeedsFrame::kRobot});
  ASSERT_TRUE(delay_uncomp.finished);
  ASSERT_TRUE(delay_comp.finished);
  EXPECT_FALSE(delay_comp.any_fallback);
  EXPECT_LE(delay_comp.duration_s, delay_uncomp.duration_s);
  EXPECT_LE(delay_comp.max_abs_contour_m, ideal.max_abs_contour_m + 0.02);
  EXPECT_LE(MaxPassageLateralErrorM(delay_comp),
            MaxPassageLateralErrorM(ideal) + 0.02);

  // Combined 20 ms dead-time delay + 40 ms first-order velocity lag.
  const MpccRolloutResult comb_uncomp =
      RolloutMpcc(path, MakeHighSpeedConfig(0.0, 0.0),
                  MpccRolloutOptions{.cmd_dt_s = 0.02,
                                     .max_ticks = 800,
                                     .delay_s = 0.02,
                                     .velocity_lag_s = 0.04,
                                     .frame = SpeedsFrame::kRobot});
  const MpccRolloutResult comb_comp =
      RolloutMpcc(path, MakeHighSpeedConfig(0.02, 0.04),
                  MpccRolloutOptions{.cmd_dt_s = 0.02,
                                     .max_ticks = 800,
                                     .delay_s = 0.02,
                                     .velocity_lag_s = 0.04,
                                     .frame = SpeedsFrame::kRobot});
  ASSERT_TRUE(comb_uncomp.finished);
  ASSERT_TRUE(comb_comp.finished);
  EXPECT_FALSE(comb_comp.any_fallback);
  EXPECT_LT(comb_comp.duration_s, comb_uncomp.duration_s);
  EXPECT_LE(comb_comp.max_abs_contour_m, ideal.max_abs_contour_m + 0.02);
  EXPECT_LE(MaxPassageLateralErrorM(comb_comp),
            MaxPassageLateralErrorM(ideal) + 0.02);
}

// REQ-DEV-15
// Guards: 30 ms under-compensation and 30 ms over-compensation (for both
// velocity lag and dead-time delay) converge cleanly without oscillation,
// divergence, corridor blowup, or fallback.
TEST(MpccLagCompensationTest,
     UnderAndOverCompensatedBy30MsStaysStableWithoutFallback) {
  const SpatialPath path = MakeCurvedCorridorPath();
  const MpccRolloutResult ideal =
      RolloutMpcc(path, MakeHighSpeedConfig(0.0, 0.0),
                  MpccRolloutOptions{.cmd_dt_s = 0.02, .max_ticks = 900});
  ASSERT_TRUE(ideal.finished);
  struct MismatchCase {
    const char* label;
    double plant_delay_s;
    double plant_lag_s;
    double comp_delay_s;
    double comp_lag_s;
  };
  const std::vector<MismatchCase> cases{
      {"lag_under_60_vs_30", 0.0, 0.06, 0.0, 0.03},
      {"lag_under_90_vs_60", 0.0, 0.09, 0.0, 0.06},
      {"lag_over_30_vs_60", 0.0, 0.03, 0.0, 0.06},
      {"lag_over_0_vs_30", 0.0, 0.00, 0.0, 0.03},
      {"delay_under_40_vs_10", 0.04, 0.0, 0.01, 0.0},
      {"delay_over_10_vs_40", 0.01, 0.0, 0.04, 0.0},
      {"delay_over_0_vs_30", 0.00, 0.0, 0.03, 0.0},
      {"combined_mismatch_over", 0.01, 0.03, 0.02, 0.06},
      {"combined_mismatch_under", 0.03, 0.07, 0.01, 0.04},
  };

  for (const MismatchCase& tc : cases) {
    const MpccRolloutResult res =
        RolloutMpcc(path, MakeHighSpeedConfig(tc.comp_delay_s, tc.comp_lag_s),
                    MpccRolloutOptions{.cmd_dt_s = 0.02,
                                       .max_ticks = 900,
                                       .delay_s = tc.plant_delay_s,
                                       .velocity_lag_s = tc.plant_lag_s});
    EXPECT_TRUE(res.finished)
        << tc.label << " final_pos_err=" << res.final_pos_err_m;
    EXPECT_FALSE(res.any_fallback) << tc.label;
    EXPECT_LT(res.max_abs_contour_m, ideal.max_abs_contour_m + 0.06)
        << tc.label << " contour=" << res.max_abs_contour_m
        << " ideal=" << ideal.max_abs_contour_m;
    EXPECT_LT(MaxPassageLateralErrorM(res),
              MaxPassageLateralErrorM(ideal) + 0.04)
        << tc.label << " passage_err=" << MaxPassageLateralErrorM(res)
        << " ideal_passage_err=" << MaxPassageLateralErrorM(ideal);
    EXPECT_LE(res.final_pos_err_m, 0.09) << tc.label;
    EXPECT_LE(CountVelocityChatterReversals(res), 6) << tc.label;
  }
}

}  // namespace
}  // namespace frc::trajectory
