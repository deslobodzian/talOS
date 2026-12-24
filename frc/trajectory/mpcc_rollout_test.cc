// Pure `BuildMpccConfig` and `RolloutMpcc` unit tests covering dead-time
// transport delay, first-order velocity lag, initial pose perturbations,
// supply voltage limits, and bounded tick execution.

#include "frc/trajectory/mpcc_rollout.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/mpcc_test_support.h"
#include "frc/trajectory/spatial_path.h"
#include "talOS/process/test_support.h"

namespace frc::trajectory {
namespace {

using talos::testing::ThrowsContaining;

// REQ-CONTRACT-29
// Guards: BuildMpccConfig keeps prediction dt_s decoupled from control period,
// clamps max_step_s around 2 * control_period_s, and propagates limits,
// tolerances, lag compensation, and optional swerve dynamics.
TEST(MpccRolloutTest, BuildMpccConfigMapsDriveParamsAuthoritatively) {
  const SwerveDynamicModel dyn = MakeTestSwerveModel(1.1, 0.20, 0.018);
  const MpccConfig cfg = BuildMpccConfig(MpccDriveParams{
      .max_linear_mps = 3.8,
      .max_linear_accel_mps2 = 5.5,
      .max_angular_radps = 4.2,
      .max_angular_accel_radps2 = 9.0,
      .position_tolerance_m = 0.07,
      .yaw_tolerance_rad = 0.03,
      .control_period_s = 0.02,
      .delay_compensation_s = 0.02,
      .velocity_lag_compensation_s = 0.05,
      .dynamics = dyn,
  });
  EXPECT_DOUBLE_EQ(cfg.dt_s, MpccConfig{}.dt_s);
  EXPECT_DOUBLE_EQ(cfg.max_step_s, 0.04);
  EXPECT_DOUBLE_EQ(cfg.max_linear_mps, 3.8);
  EXPECT_DOUBLE_EQ(cfg.max_linear_accel_mps2, 5.5);
  EXPECT_DOUBLE_EQ(cfg.max_angular_radps, 4.2);
  EXPECT_DOUBLE_EQ(cfg.max_angular_accel_radps2, 9.0);
  EXPECT_DOUBLE_EQ(cfg.position_tolerance_m, 0.07);
  EXPECT_DOUBLE_EQ(cfg.yaw_tolerance_rad, 0.03);
  EXPECT_DOUBLE_EQ(cfg.delay_compensation_s, 0.02);
  EXPECT_DOUBLE_EQ(cfg.velocity_lag_compensation_s, 0.05);
  ASSERT_TRUE(cfg.dynamics.has_value());
  EXPECT_DOUBLE_EQ(cfg.dynamics->mass_kg, dyn.mass_kg);

  // Extreme or non-finite control periods clamp safely into [1e-3, 1.0].
  EXPECT_DOUBLE_EQ(
      BuildMpccConfig(MpccDriveParams{.control_period_s = 0.0}).max_step_s,
      kMinMpccMaxStepS);
  EXPECT_DOUBLE_EQ(
      BuildMpccConfig(MpccDriveParams{.control_period_s = 2.0}).max_step_s,
      kMaxMpccMaxStepS);
  EXPECT_DOUBLE_EQ(
      BuildMpccConfig(
          MpccDriveParams{.control_period_s =
                              std::numeric_limits<double>::quiet_NaN()})
          .max_step_s,
      kMinMpccMaxStepS);
}

// REQ-DEV-15
// Guards: pure dead-time delay buffers commands for exact `delay_s` before
// plant actuation, supports fractional delays, and combines cleanly with
// first-order velocity lag.
TEST(MpccRolloutTest, DeadTimeDelayAndVelocityLagPlantDynamics) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 3.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps);
  const MpccConfig cfg = BuildMpccConfig(MpccDriveParams{
      .max_linear_mps = 3.0,
      .max_linear_accel_mps2 = 4.0,
      .position_tolerance_m = 0.05,
      .yaw_tolerance_rad = 0.05,
  });

  // Pure 60 ms dead-time delay (3 ticks at 20 ms): plant velocity must stay
  // strictly zero through t = 0.06 s (samples[0..3]) and move at t = 0.08 s.
  const MpccRolloutResult delayed = RolloutMpcc(
      path, cfg,
      MpccRolloutOptions{.cmd_dt_s = 0.02, .max_ticks = 600, .delay_s = 0.06});
  EXPECT_TRUE(delayed.finished);
  EXPECT_FALSE(delayed.any_fallback);
  ASSERT_GT(delayed.samples.size(), 5U);
  for (std::size_t k = 0; k <= 3; ++k) {
    EXPECT_DOUBLE_EQ(delayed.samples[k].vx_mps, 0.0) << "tick=" << k;
    EXPECT_DOUBLE_EQ(delayed.samples[k].x_m, 0.0) << "tick=" << k;
  }
  EXPECT_GT(delayed.samples[4].vx_mps, 0.0);

  // Fractional dead-time delay (30 ms = 1.5 ticks at 20 ms) + first-order lag.
  const MpccRolloutResult combined =
      RolloutMpcc(path, cfg,
                  MpccRolloutOptions{.cmd_dt_s = 0.02,
                                     .max_ticks = 600,
                                     .delay_s = 0.03,
                                     .velocity_lag_s = 0.04,
                                     .frame = SpeedsFrame::kRobot});
  EXPECT_TRUE(combined.finished);
  EXPECT_FALSE(combined.any_fallback);
  ASSERT_GT(combined.samples.size(), 3U);
  EXPECT_DOUBLE_EQ(combined.samples[1].vx_mps, 0.0);
  EXPECT_GT(combined.samples[2].vx_mps, 0.0);
  EXPECT_NEAR(combined.samples.back().t_s, combined.duration_s, 1e-12);

  // Ideal zero-delay, zero-lag rollout finishes faster than lagged rollout.
  const MpccRolloutResult ideal = RolloutMpcc(path, cfg);
  EXPECT_TRUE(ideal.finished);
  EXPECT_LT(ideal.duration_s, combined.duration_s);
}

// REQ-DEV-15
// Guards: RolloutMpcc honors initial_pose_offset, supply_voltage_v, max_ticks
// cap, empty paths, and rejects invalid options fail-closed.
TEST(MpccRolloutTest, PoseOffsetVoltageBoundAndValidation) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps);
  const SwerveDynamicModel dyn = MakeTestSwerveModel(1.1, 0.20, 0.018);
  const MpccConfig cfg = BuildMpccConfig(MpccDriveParams{
      .max_linear_mps = 4.4,
      .max_linear_accel_mps2 = 6.0,
      .position_tolerance_m = 0.06,
      .yaw_tolerance_rad = 0.05,
      .dynamics = dyn,
  });

  // Initial pose offset starts shifted and converges back onto the path.
  const MpccRolloutResult offset_res = RolloutMpcc(
      path, cfg,
      MpccRolloutOptions{
          .initial_pose_offset = {.dx_m = -0.10, .dy_m = 0.15, .dyaw_rad = 0.2},
      });
  EXPECT_TRUE(offset_res.finished);
  ASSERT_FALSE(offset_res.samples.empty());
  EXPECT_DOUBLE_EQ(offset_res.samples[0].x_m, -0.10);
  EXPECT_DOUBLE_EQ(offset_res.samples[0].y_m, 0.15);
  EXPECT_NEAR(offset_res.samples[0].heading_rad, 0.2, 1e-9);
  EXPECT_LE(offset_res.final_pos_err_m, cfg.position_tolerance_m);

  // Lower supply voltage reduces achievable speed and increases cycle time
  // under dynamic model on a cruise-length path.
  const SpatialPath long_path = SpatialPath::FromWaypoints(
      std::vector<SpatialWaypoint>{{.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
                                   {.x_m = 8.0, .y_m = 0.0, .yaw_rad = 0.0}});
  const MpccRolloutResult full_v =
      RolloutMpcc(long_path, cfg, MpccRolloutOptions{.supply_voltage_v = 12.6});
  const MpccRolloutResult low_v =
      RolloutMpcc(long_path, cfg, MpccRolloutOptions{.supply_voltage_v = 9.0});
  EXPECT_TRUE(full_v.finished);
  EXPECT_TRUE(low_v.finished);
  EXPECT_LT(low_v.max_linear_speed_mps, full_v.max_linear_speed_mps);
  EXPECT_GT(low_v.duration_s, full_v.duration_s);

  // Bounded max_ticks stops cleanly and reports unfinished.
  constexpr int kShortTicks = 12;
  const MpccRolloutResult bounded =
      RolloutMpcc(path, cfg, MpccRolloutOptions{.max_ticks = kShortTicks});
  EXPECT_FALSE(bounded.finished);
  EXPECT_EQ(bounded.ticks, kShortTicks);
  EXPECT_DOUBLE_EQ(bounded.duration_s,
                   static_cast<double>(kShortTicks) * kDefaultRolloutCmdDtS);

  // Empty path returns empty unfinished result.
  const MpccRolloutResult empty_res = RolloutMpcc(SpatialPath{}, cfg);
  EXPECT_FALSE(empty_res.finished);
  EXPECT_TRUE(empty_res.samples.empty());

  // Invalid options fail closed naming the offending field.
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RolloutMpcc(path, cfg, {.cmd_dt_s = 0.0}); }, "cmd_dt_s"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RolloutMpcc(path, cfg, {.max_ticks = 0}); }, "max_ticks"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RolloutMpcc(path, cfg, {.delay_s = -0.01}); }, "delay_s"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)RolloutMpcc(path, cfg, {.velocity_lag_s = -0.01}); },
      "velocity_lag_s"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)RolloutMpcc(
            path, cfg,
            {.initial_pose_offset = {
                 .dx_m = std::numeric_limits<double>::quiet_NaN()}});
      },
      "initial_pose_offset"));
}

}  // namespace
}  // namespace frc::trajectory
