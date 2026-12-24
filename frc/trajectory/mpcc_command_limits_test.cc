// MpccController commands stay within the configured limits, on a drivetrain
// that lags them (REQ-DEV-15).

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_test_support.h"
#include "frc/trajectory/spatial_path.h"

namespace frc::trajectory {
namespace {

// REQ-DEV-15: a limit the solver ignores lets a routine tuned gentle for a tall
// robot drive at the tires' limit. The path's own limit applies as well.
TEST(MpccControllerTest, DynamicModelHonorsConfiguredAccelerationLimits) {
  constexpr double kPathAccelMps2 = 2.5;
  constexpr double kTolerance = 1e-6;
  MpccConfig cfg;
  cfg.max_linear_mps = 3.0;
  cfg.max_linear_accel_mps2 = 4.0;
  cfg.max_angular_accel_radps2 = 5.0;
  cfg.dynamics = MakeTestSwerveModel(1.1, 0.0, 0.018);
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.8},
      {.x_m = 3.0, .y_m = 1.5, .yaw_rad = 1.6},
      {.x_m = 5.0, .y_m = 1.5, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(
      wps, {}, {}, {},
      {.max_linear_mps = 3.0, .max_linear_accel_mps2 = kPathAccelMps2});
  const SimResult r = SimulateClosedLoop(path, cfg, 0.02, 500);
  EXPECT_TRUE(r.finished);
  EXPECT_FALSE(r.any_fallback);
  EXPECT_FALSE(r.any_infeasible_dynamic);
  EXPECT_LE(r.max_linear_accel_mps2, kPathAccelMps2 + kTolerance);
  EXPECT_LE(r.max_angular_accel_radps2,
            cfg.max_angular_accel_radps2 + kTolerance);
}

// REQ-DEV-15: a drivetrain trails its command. Planning from the measured
// velocity alone loses that part of every acceleration, so the robot leaves the
// corridor in curves the plan holds.
TEST(MpccControllerTest, HoldsCorridorWithLaggingDrivetrain) {
  constexpr double kPlantLagS = 0.04;
  constexpr double kCorridorM = 0.20;
  MpccConfig cfg;
  cfg.max_linear_mps = 2.6;
  cfg.max_linear_accel_mps2 = 3.5;
  cfg.position_tolerance_m = 0.08;
  cfg.dynamics = MakeTestSwerveModel(1.1, 0.0, 0.018);
  std::vector<SpatialWaypoint> wps{
      {.x_m = 6.0, .y_m = 7.3, .yaw_rad = -1.6, .tangent_rad = -0.3},
      {.x_m = 8.0, .y_m = 5.5, .yaw_rad = -1.5, .tangent_rad = -1.5},
      {.x_m = 5.7, .y_m = 0.7, .yaw_rad = -1.6, .tangent_rad = -3.1},
  };
  for (SpatialWaypoint& wp : wps) wp.corridor_m = kCorridorM;
  const SimResult r = SimulateClosedLoop(
      SpatialPath::FromWaypoints(wps), cfg, 0.02, 500, SpeedsFrame::kField,
      /*shove_tick=*/-1, /*shove_dy_m=*/0.0, /*start_dy_m=*/0.0, kPlantLagS);
  EXPECT_TRUE(r.finished);
  EXPECT_LT(r.max_abs_contour_m, kCorridorM);
}

// REQ-DEV-15: while the robot is held still (a wall, another robot) the command
// must not build up into a lunge on release.
TEST(MpccControllerTest, HeldRobotDoesNotWindUpTheCommand) {
  constexpr double kStepS = 0.02;
  constexpr int kHeldTicks = 100;
  constexpr double kTolerance = 1e-6;
  MpccConfig cfg;
  cfg.dynamics = MakeTestSwerveModel(1.1, 0.0, 0.018);
  const SpatialPath path = SpatialPath::FromWaypoints(
      std::vector<SpatialWaypoint>{{.x_m = 0.0}, {.x_m = 4.0}});
  MpccController ctrl(cfg);
  double command_mps = 0.0;
  for (int tick = 0; tick < kHeldTicks; ++tick) {
    const MpccOutput out = ctrl.step(path, path.initial_pose(), 0.0, 0.0, 0.0,
                                     kStepS, SpeedsFrame::kField);
    command_mps = std::hypot(out.vx_mps, out.vy_mps);
    ASSERT_LE(
        command_mps,
        (cfg.velocity_lag_s + kStepS) * cfg.max_linear_accel_mps2 + kTolerance);
  }
  EXPECT_GT(command_mps, 0.0);
}

}  // namespace
}  // namespace frc::trajectory
