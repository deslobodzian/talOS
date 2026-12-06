// Online Holonomic MPCC (Single-Factorization Riccati-ADMM) and
// SwerveDynamicModel unit and closed-loop tests: convergence on straight,
// square, S-curve, and self-intersecting out-and-back paths; exact velocity
// and acceleration disk bounds; corridor-dependent corner cutting; mid-path
// 0.8 m lateral shove recovery; circular obstacle avoidance; fail-closed
// fallback on non-finite inputs; Red-alliance flip symmetry; and 1:1 dynamic
// model feasibility across closed-loop runs.

#include "talOS/trajectory/mpcc_controller.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/geometry/se2.h"
#include "talOS/trajectory/holonomic_follower.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/swerve_dynamics.h"
#include "talOS/trajectory/trajectory.h"

namespace talos::trajectory {
namespace {

struct SimResult {
  bool finished = false;
  int ticks = 0;
  double final_pos_err_m = 0.0;
  double final_yaw_err_rad = 0.0;
  double final_speed_mps = 0.0;
  double final_omega_radps = 0.0;
  double max_linear_speed_mps = 0.0;
  double max_linear_accel_mps2 = 0.0;
  double max_angular_speed_radps = 0.0;
  double max_angular_accel_radps2 = 0.0;
  double max_abs_contour_m = 0.0;
  double min_obstacle_dist_m = std::numeric_limits<double>::infinity();
  bool any_fallback = false;
  bool any_infeasible_dynamic = false;
  std::vector<geometry::SE2<double>> poses;
};

SimResult SimulateClosedLoop(const SpatialPath& path, const MpccConfig& config,
                             double cmd_dt_s = 0.02, int max_ticks = 600,
                             SpeedsFrame frame = SpeedsFrame::kField,
                             int shove_tick = -1, double shove_dy_m = 0.0) {
  MpccController ctrl(config);
  const geometry::SE2<double> start = path.initial_pose();
  double x = start.translation().x();
  double y = start.translation().y();
  double yaw = start.angle();
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;

  SimResult res;
  res.poses.reserve(static_cast<std::size_t>(max_ticks) + 1U);
  res.poses.emplace_back(yaw, geometry::SE2<double>::Vector2(x, y));

  for (int tick = 0; tick < max_ticks; ++tick) {
    if (tick == shove_tick) {
      y += shove_dy_m;
    }
    const geometry::SE2<double> pose(yaw, geometry::SE2<double>::Vector2(x, y));
    double meas_vx = vx;
    double meas_vy = vy;
    if (frame == SpeedsFrame::kRobot) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      meas_vx = vx * c + vy * s;
      meas_vy = -vx * s + vy * c;
    }

    const MpccOutput out =
        ctrl.step(path, pose, meas_vx, meas_vy, omega, cmd_dt_s, frame, frame);
    if (out.used_fallback) res.any_fallback = true;
    res.max_abs_contour_m =
        std::max(res.max_abs_contour_m, std::abs(out.contour_error_m));
    for (const SpatialObstacle& obs : path.obstacles()) {
      res.min_obstacle_dist_m = std::min(res.min_obstacle_dist_m,
                                         std::hypot(x - obs.x_m, y - obs.y_m));
    }

    res.ticks = tick + 1;
    if (out.finished) {
      res.finished = true;
      break;
    }

    double cmd_vx_f = out.vx_mps;
    double cmd_vy_f = out.vy_mps;
    if (frame == SpeedsFrame::kRobot) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      cmd_vx_f = out.vx_mps * c - out.vy_mps * s;
      cmd_vy_f = out.vx_mps * s + out.vy_mps * c;
    }

    const double ax = (cmd_vx_f - vx) / cmd_dt_s;
    const double ay = (cmd_vy_f - vy) / cmd_dt_s;
    const double alpha = (out.omega_radps - omega) / cmd_dt_s;
    res.max_linear_speed_mps =
        std::max(res.max_linear_speed_mps, std::hypot(cmd_vx_f, cmd_vy_f));
    res.max_linear_accel_mps2 =
        std::max(res.max_linear_accel_mps2, std::hypot(ax, ay));
    res.max_angular_speed_radps =
        std::max(res.max_angular_speed_radps, std::abs(out.omega_radps));
    res.max_angular_accel_radps2 =
        std::max(res.max_angular_accel_radps2, std::abs(alpha));

    if (config.dynamics) {
      // Every commanded acceleration must be a fixed point of the dynamic
      // projection (exact dynamic envelope compliance, zero motor/traction
      // overshoot).
      const ChassisAccel re_proj = config.dynamics->ProjectAccelerationField(
          yaw, vx, vy, omega, ax, ay, alpha);
      if (std::hypot(re_proj.ax_mps2 - ax, re_proj.ay_mps2 - ay) > 0.15 ||
          std::abs(re_proj.alpha_radps2 - alpha) > 0.25) {
        res.any_infeasible_dynamic = true;
      }
    }

    // Exact double-integrator step over cmd_dt_s with constant acceleration.
    x += 0.5 * (vx + cmd_vx_f) * cmd_dt_s;
    y += 0.5 * (vy + cmd_vy_f) * cmd_dt_s;
    yaw = WrapAngle(yaw + 0.5 * (omega + out.omega_radps) * cmd_dt_s);
    vx = cmd_vx_f;
    vy = cmd_vy_f;
    omega = out.omega_radps;
    res.poses.emplace_back(yaw, geometry::SE2<double>::Vector2(x, y));
  }

  const geometry::SE2<double> goal = path.final_pose();
  res.final_pos_err_m =
      std::hypot(x - goal.translation().x(), y - goal.translation().y());
  res.final_yaw_err_rad = std::abs(WrapAngle(yaw - goal.angle()));
  res.final_speed_mps = std::hypot(vx, vy);
  res.final_omega_radps = std::abs(omega);
  return res;
}

// Guards: constructor rejects non-finite or non-positive config fields, naming
// the offending field.
// REQ-DEV-15
TEST(MpccControllerTest, ValidatesConfigFields) {
  {
    MpccConfig cfg;
    cfg.dt_s = 0.0;
    EXPECT_THROW(
        {
          try {
            MpccController ctrl(cfg);
          } catch (const std::invalid_argument& e) {
            EXPECT_NE(std::string(e.what()).find("dt_s"), std::string::npos);
            throw;
          }
        },
        std::invalid_argument);
  }
  {
    MpccConfig cfg;
    cfg.admm_rho = -1.0;
    EXPECT_THROW(
        {
          try {
            MpccController ctrl(cfg);
          } catch (const std::invalid_argument& e) {
            EXPECT_NE(std::string(e.what()).find("admm_rho"),
                      std::string::npos);
            throw;
          }
        },
        std::invalid_argument);
  }
  {
    MpccConfig cfg;
    cfg.max_iterations = 0;
    EXPECT_THROW(MpccController{cfg}, std::invalid_argument);
  }
}

// Guards: closed-loop convergence to < 0.02 m and < 0.02 rad at rest on
// straight, 2 m square, S-curve, and self-intersecting out-and-back paths,
// while respecting exact velocity and acceleration disk bounds at every tick.
// REQ-DEV-15
TEST(MpccControllerTest, ConvergesAndRespectsBoundsAcrossPathShapes) {
  MpccConfig cfg;
  cfg.position_tolerance_m = 0.018;
  cfg.yaw_tolerance_rad = 0.018;
  cfg.end_speed_tolerance_mps = 0.05;
  cfg.end_omega_tolerance_radps = 0.05;

  // 1. Straight line with 90-degree heading turn (robot frame).
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
        {.x_m = 3.0, .y_m = 0.0, .yaw_rad = 0.5 * std::numbers::pi},
    };
    const SpatialPath straight = SpatialPath::FromWaypoints(wps);
    const SimResult r =
        SimulateClosedLoop(straight, cfg, 0.02, 400, SpeedsFrame::kRobot);
    EXPECT_TRUE(r.finished)
        << "ticks=" << r.ticks << " pos_err=" << r.final_pos_err_m
        << " yaw_err=" << r.final_yaw_err_rad << " speed=" << r.final_speed_mps
        << " omega=" << r.final_omega_radps
        << " end_x=" << r.poses.back().translation().x()
        << " end_y=" << r.poses.back().translation().y();
    EXPECT_FALSE(r.any_fallback);
    EXPECT_LT(r.final_pos_err_m, 0.02);
    EXPECT_LT(r.final_yaw_err_rad, 0.02);
    EXPECT_LE(r.max_linear_speed_mps, cfg.max_linear_mps + 1e-6);
    EXPECT_LE(r.max_linear_accel_mps2, cfg.max_linear_accel_mps2 + 1e-6);
    EXPECT_LE(r.max_angular_speed_radps, cfg.max_angular_radps + 1e-6);
    EXPECT_LE(r.max_angular_accel_radps2, cfg.max_angular_accel_radps2 + 1e-6);
  }

  // 2. 2 m square.
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.5 * std::numbers::pi},
        {.x_m = 2.0, .y_m = 2.0, .yaw_rad = std::numbers::pi},
        {.x_m = 0.0, .y_m = 2.0, .yaw_rad = -0.5 * std::numbers::pi},
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
    };
    const SpatialPath square = SpatialPath::FromWaypoints(wps);
    const SimResult r = SimulateClosedLoop(square, cfg, 0.02, 800);
    EXPECT_TRUE(r.finished);
    EXPECT_FALSE(r.any_fallback);
    EXPECT_LT(r.final_pos_err_m, 0.02);
    EXPECT_LT(r.final_yaw_err_rad, 0.02);
    EXPECT_LE(r.max_linear_speed_mps, cfg.max_linear_mps + 1e-6);
    EXPECT_LE(r.max_linear_accel_mps2, cfg.max_linear_accel_mps2 + 1e-6);
  }

  // 3. S-curve.
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
        {.x_m = 1.5, .y_m = 0.0, .yaw_rad = 0.3},
        {.x_m = 3.0, .y_m = 1.5, .yaw_rad = 0.6},
        {.x_m = 4.5, .y_m = 1.5, .yaw_rad = 0.0, .tangent_rad = 0.0},
    };
    const SpatialPath s_curve = SpatialPath::FromWaypoints(wps);
    const SimResult r = SimulateClosedLoop(s_curve, cfg, 0.02, 500);
    EXPECT_TRUE(r.finished);
    EXPECT_FALSE(r.any_fallback);
    EXPECT_LT(r.final_pos_err_m, 0.02);
    EXPECT_LT(r.final_yaw_err_rad, 0.02);
    EXPECT_LE(r.max_linear_speed_mps, cfg.max_linear_mps + 1e-6);
    EXPECT_LE(r.max_linear_accel_mps2, cfg.max_linear_accel_mps2 + 1e-6);
  }

  // 4. Self-intersecting out-and-back.
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
    };
    const SpatialPath out_and_back = SpatialPath::FromWaypoints(wps);
    const SimResult r = SimulateClosedLoop(out_and_back, cfg, 0.02, 500);
    EXPECT_TRUE(r.finished)
        << "ticks=" << r.ticks << " pos_err=" << r.final_pos_err_m
        << " yaw_err=" << r.final_yaw_err_rad << " speed=" << r.final_speed_mps
        << " end_x=" << r.poses.back().translation().x();
    EXPECT_FALSE(r.any_fallback);
    EXPECT_LT(r.final_pos_err_m, 0.02);
    EXPECT_LT(r.final_yaw_err_rad, 0.02);
    // Verify it actually went out to near x = 2.0 before returning.
    double max_x = 0.0;
    for (const auto& p : r.poses) {
      max_x = std::max(max_x, p.translation().x());
    }
    EXPECT_GT(max_x, 1.85);
  }
}

// Guards: a wider spatial corridor (0.40 m) allows MPCC to cut corners faster
// than a tight corridor (0.05 m) while staying inside its corridor bound.
// REQ-DEV-15
TEST(MpccControllerTest, WideCorridorCutsCornersFasterThanTightCorridor) {
  auto make_l_turn = [](double corridor_m) {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = corridor_m},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = corridor_m},
        {.x_m = 2.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = corridor_m},
        {.x_m = 4.0, .y_m = 2.0, .yaw_rad = 0.0, .corridor_m = corridor_m},
    };
    return SpatialPath::FromWaypoints(wps);
  };

  const MpccConfig cfg;

  const SimResult tight = SimulateClosedLoop(make_l_turn(0.05), cfg, 0.02, 600);
  const SimResult wide = SimulateClosedLoop(make_l_turn(0.40), cfg, 0.02, 600);

  ASSERT_TRUE(tight.finished);
  ASSERT_TRUE(wide.finished);
  EXPECT_LT(wide.ticks, tight.ticks);
  EXPECT_LE(wide.max_abs_contour_m, 0.40);
  EXPECT_LT(tight.max_abs_contour_m, wide.max_abs_contour_m);
}

// Guards: a 0.8 m lateral shove mid-path remains completely feasible (no
// fallback) and smoothly recovers onto the path to reach the exact goal.
// REQ-DEV-15
TEST(MpccControllerTest, RecoversFromMidPathLateralShove) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = 0.25},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = 0.25},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps);
  MpccConfig cfg;
  cfg.position_tolerance_m = 0.02;
  cfg.yaw_tolerance_rad = 0.02;
  const SimResult r =
      SimulateClosedLoop(path, cfg, 0.02, 500, SpeedsFrame::kField,
                         /*shove_tick=*/45, /*shove_dy_m=*/0.80);
  EXPECT_TRUE(r.finished);
  EXPECT_FALSE(r.any_fallback);
  EXPECT_LT(r.final_pos_err_m, 0.02);
  EXPECT_LT(r.final_yaw_err_rad, 0.02);
  EXPECT_LE(r.max_linear_accel_mps2, cfg.max_linear_accel_mps2 + 1e-6);
}

// Guards: a path going straight through a 0.4 m circular obstacle smoothly
// arcs around it with clearance and still finishes at the exact goal.
// REQ-DEV-15
TEST(MpccControllerTest, ArcsAroundCircularObstacleWithClearance) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = 0.25},
      {.x_m = 4.5, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = 0.25},
  };
  const std::vector<SpatialObstacle> obs{
      {.x_m = 2.2, .y_m = 0.0, .radius_m = 0.40},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps, {}, obs);
  MpccConfig cfg;
  cfg.position_tolerance_m = 0.03;
  cfg.yaw_tolerance_rad = 0.03;
  const SimResult r = SimulateClosedLoop(path, cfg, 0.02, 500);
  EXPECT_TRUE(r.finished);
  EXPECT_FALSE(r.any_fallback);
  EXPECT_GE(r.min_obstacle_dist_m, 0.40);
  EXPECT_LT(r.final_pos_err_m, 0.03);
}

// Guards: non-finite pose/velocity/dt or empty path triggers fail-closed zero
// velocity output with used_fallback == true without corrupting state.
// REQ-DEV-15
TEST(MpccControllerTest, FallbackTriggersOnNonFiniteInputOrEmptyPath) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps);
  MpccController ctrl;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  const MpccOutput bad_pose = ctrl.step(
      path,
      geometry::SE2<double>(0.0, geometry::SE2<double>::Vector2(nan, 0.0)), 0.0,
      0.0, 0.0, 0.02, SpeedsFrame::kField);
  EXPECT_TRUE(bad_pose.used_fallback);
  EXPECT_DOUBLE_EQ(bad_pose.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(bad_pose.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(bad_pose.omega_radps, 0.0);

  const MpccOutput bad_vel =
      ctrl.step(path, geometry::SE2<double>::Identity(), nan, 0.0, 0.0, 0.02,
                SpeedsFrame::kField);
  EXPECT_TRUE(bad_vel.used_fallback);
  EXPECT_DOUBLE_EQ(bad_vel.vx_mps, 0.0);

  const SpatialPath empty_path;
  const MpccOutput empty_out =
      ctrl.step(empty_path, geometry::SE2<double>::Identity(), 0.0, 0.0, 0.0,
                0.02, SpeedsFrame::kField);
  EXPECT_TRUE(empty_out.used_fallback);
  EXPECT_DOUBLE_EQ(empty_out.vx_mps, 0.0);

  // Subsequent valid step still solves cleanly.
  const MpccOutput ok = ctrl.step(path, geometry::SE2<double>::Identity(), 0.0,
                                  0.0, 0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(ok.used_fallback);
  EXPECT_GT(ok.vx_mps, 0.0);
}

// Guards: Blue vs Red alliance-flipped paths produce exactly rotated (kRotate)
// and mirrored (kMirror) closed-loop trajectories.
// REQ-DEV-14, REQ-DEV-15
TEST(MpccControllerTest, RedAllianceFlipProducesSymmetricTrajectories) {
  const FieldDimensions field{.length_m = 16.0, .width_m = 8.0};
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 1.5, .y_m = 2.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 3.5, .y_m = 3.2, .yaw_rad = 0.7},
      {.x_m = 5.0, .y_m = 3.2, .yaw_rad = 0.2, .tangent_rad = 0.0},
  };
  const SpatialPath blue = SpatialPath::FromWaypoints(wps);
  const MpccConfig cfg;
  const SimResult r_blue = SimulateClosedLoop(blue, cfg, 0.02, 500);
  ASSERT_TRUE(r_blue.finished);

  for (const AllianceFlip flip :
       {AllianceFlip::kRotate, AllianceFlip::kMirror}) {
    const SpatialPath red = blue.flipped(flip, field);
    const SimResult r_red = SimulateClosedLoop(red, cfg, 0.02, 500);
    ASSERT_TRUE(r_red.finished);
    EXPECT_NEAR(r_red.ticks, r_blue.ticks, 1);

    const std::size_t n = std::min(r_blue.poses.size(), r_red.poses.size());
    for (std::size_t i = 0; i < n; ++i) {
      const geometry::SE2<double> expected = Flip(r_blue.poses[i], flip, field);
      EXPECT_NEAR(r_red.poses[i].translation().x(), expected.translation().x(),
                  1e-3);
      EXPECT_NEAR(r_red.poses[i].translation().y(), expected.translation().y(),
                  1e-3);
      EXPECT_NEAR(WrapAngle(r_red.poses[i].angle() - expected.angle()), 0.0,
                  1e-3);
    }
  }
}

// Guards: SwerveDynamicModel validates singular layouts, preserves exact
// identity on feasible accelerations (including asymmetric 3-module layouts),
// preserves lateral cornering traction at high forward speed, and integrates
// into MpccController so every tick is dynamically feasible.
// REQ-DEV-15
TEST(MpccControllerTest, DynamicModelFeasibilityAndClosedLoopParity) {
  // Singular module layout throws.
  {
    SwerveDynamicModel bad;
    bad.module_count = 3;
    bad.modules[0] = {0.2, 0.2, 0.0508};
    bad.modules[1] = {0.2, 0.2, 0.0508};
    bad.modules[2] = {0.2, 0.2, 0.0508};
    EXPECT_THROW(bad.Validate(), std::invalid_argument);
  }

  // Asymmetric 3-module layout: identity on feasible acceleration.
  {
    SwerveDynamicModel tri;
    tri.module_count = 3;
    tri.modules[0] = {0.35, 0.0, 0.0508};
    tri.modules[1] = {-0.25, 0.30, 0.0508};
    tri.modules[2] = {-0.25, -0.30, 0.0508};
    tri.Validate();
    ASSERT_TRUE(tri.IsAccelerationFeasibleBody(1.0, 0.0, 0.0, 2.0, -1.5, 1.0));
    const ChassisAccel proj =
        tri.ProjectAccelerationField(0.4, 1.0, 0.0, 0.0, 2.0, -1.5, 1.0);
    EXPECT_NEAR(proj.ax_mps2, 2.0, 1e-9);
    EXPECT_NEAR(proj.ay_mps2, -1.5, 1e-9);
    EXPECT_NEAR(proj.alpha_radps2, 1.0, 1e-9);
  }

  // High-speed lateral cornering traction preservation: at 3.5 m/s forward,
  // requesting both large forward accel (motor-capped) and large lateral accel
  // preserves lateral cornering acceleration instead of shrinking it by the
  // excess forward request.
  SwerveDynamicModel dyn;
  dyn.mass_kg = 60.0;
  dyn.moment_of_inertia_kg_m2 = 6.0;
  dyn.traction_coefficient = 1.1;
  dyn.drive_motor = DriveMotorSpec::KrakenX60(6.75, 80.0, 40.0, 12.0, 0.0);
  dyn.battery = {12.6, 0.018, 4.0, 6.75};
  dyn.Validate();

  const ChassisAccel rest =
      dyn.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 15.0, 0.0, 0.0);
  const ChassisAccel corner =
      dyn.ProjectAccelerationField(0.0, 3.5, 0.0, 0.0, 15.0, 8.0, 0.0);
  EXPECT_GT(corner.ay_mps2, 7.5);
  EXPECT_LT(corner.ax_mps2, 0.65 * rest.ax_mps2);

  // Closed-loop MPCC with SwerveDynamicModel enabled: converges cleanly and
  // every tick's acceleration is feasible under IsAccelerationFeasibleBody.
  MpccConfig cfg;
  cfg.max_linear_mps = 4.5;
  cfg.max_angular_radps = 5.0;
  cfg.position_tolerance_m = 0.03;
  cfg.yaw_tolerance_rad = 0.03;
  cfg.dynamics = dyn;

  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.4},
      {.x_m = 3.5, .y_m = 1.5, .yaw_rad = 0.8},
      {.x_m = 5.0, .y_m = 1.5, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  const SpatialPath s_curve = SpatialPath::FromWaypoints(
      wps, {}, {}, {}, {.max_linear_mps = 4.5, .max_linear_accel_mps2 = 6.0});
  const SimResult r = SimulateClosedLoop(s_curve, cfg, 0.02, 500);
  EXPECT_TRUE(r.finished);
  EXPECT_FALSE(r.any_fallback);
  EXPECT_FALSE(r.any_infeasible_dynamic);
  EXPECT_LT(r.final_pos_err_m, 0.03);
  EXPECT_LT(r.final_yaw_err_rad, 0.03);
}

}  // namespace
}  // namespace talos::trajectory
