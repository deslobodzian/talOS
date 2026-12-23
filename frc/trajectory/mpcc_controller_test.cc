// Online Holonomic MPCC (Single-Factorization Riccati-ADMM) and
// SwerveDynamicModel unit and closed-loop tests: convergence on straight,
// square, S-curve, and self-intersecting out-and-back paths; exact velocity
// and acceleration disk bounds; corridor-dependent corner cutting; mid-path
// 0.8 m lateral shove recovery; circular obstacle avoidance; fail-closed
// fallback on non-finite inputs; Red-alliance flip symmetry; and 1:1 dynamic
// model feasibility across closed-loop runs.

#include "frc/trajectory/mpcc_controller.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"
#include "talOS/process/test_support.h"

namespace frc::trajectory {
namespace {

using talos::testing::ThrowsContaining;

SwerveDynamicModel MakeTestSwerveModel(double traction, double cg_height_m,
                                       double r_ohm, double stator_a = 80.0,
                                       double supply_a = 40.0,
                                       double traction_margin = 1.0) {
  SwerveDynamicModel dyn;
  dyn.mass_kg = 60.0;
  dyn.moment_of_inertia_kg_m2 = 6.0;
  dyn.traction_coefficient = traction;
  dyn.traction_margin = traction_margin;
  dyn.cg_height_m = cg_height_m;
  dyn.drive_motor =
      DriveMotorSpec::KrakenX60(6.75, stator_a, supply_a, 12.0, 0.0);
  dyn.battery = {12.6, r_ohm, 4.0, 6.75, 0.0};
  dyn.Validate();
  return dyn;
}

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
  int cap_hit_ticks = 0;
  int solved_ticks = 0;
  int total_iterations = 0;
  double max_primal_residual = 0.0;
  double max_dual_residual = 0.0;
  std::vector<talos::geometry::SE2<double>> poses;
};

SimResult SimulateClosedLoop(const SpatialPath& path, const MpccConfig& config,
                             double cmd_dt_s = 0.02, int max_ticks = 600,
                             SpeedsFrame frame = SpeedsFrame::kField,
                             int shove_tick = -1, double shove_dy_m = 0.0,
                             double start_dy_m = 0.0) {
  MpccController ctrl(config);
  const talos::geometry::SE2<double> start = path.initial_pose();
  double x = start.translation().x();
  double y = start.translation().y() + start_dy_m;
  double yaw = start.angle();
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;

  SimResult res;
  res.poses.reserve(static_cast<std::size_t>(max_ticks) + 1U);
  res.poses.emplace_back(yaw, talos::geometry::SE2<double>::Vector2(x, y));

  for (int tick = 0; tick < max_ticks; ++tick) {
    if (tick == shove_tick) {
      y += shove_dy_m;
    }
    const talos::geometry::SE2<double> pose(
        yaw, talos::geometry::SE2<double>::Vector2(x, y));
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
    ++res.solved_ticks;
    res.total_iterations += out.iterations;
    if (out.iteration_cap_hit) ++res.cap_hit_ticks;
    if (std::isfinite(out.primal_residual)) {
      res.max_primal_residual =
          std::max(res.max_primal_residual, out.primal_residual);
    }
    if (std::isfinite(out.dual_residual)) {
      res.max_dual_residual =
          std::max(res.max_dual_residual, out.dual_residual);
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
      // Every tick's per-wheel forces in predicted_horizon()[0] must satisfy
      // exact Disk ∩ Strip at the actual sagged bus voltage (no motor,
      // battery, or tire friction-circle overshoot) and sum to the commanded
      // acceleration (up to velocity-ceiling clamping).
      const SwerveDynamicModel& dyn = *config.dynamics;
      const auto horizon = ctrl.predicted_horizon();
      if (horizon.size() != static_cast<std::size_t>(kMpccHorizon) + 1U) {
        res.any_infeasible_dynamic = true;
      } else {
        const MpccPredictedStep& h0 = horizon[0];
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double vx_b = c * vx + s * vy;
        const double vy_b = -s * vx + c * vy;
        std::array<double, SwerveDynamicModel::kMaxModules> f_long{};
        std::array<double, SwerveDynamicModel::kMaxModules> v_long{};
        double fx_sum = 0.0;
        double fy_sum = 0.0;
        double tau_sum = 0.0;
        for (std::size_t i = 0; i < dyn.module_count; ++i) {
          const double fx_i = h0.wheel_forces[i].fx_n;
          const double fy_i = h0.wheel_forces[i].fy_n;
          fx_sum += fx_i;
          fy_sum += fy_i;
          tau_sum += dyn.modules[i].x_m * fy_i - dyn.modules[i].y_m * fx_i;
          const double v_px = vx_b - omega * dyn.modules[i].y_m;
          const double v_py = vy_b + omega * dyn.modules[i].x_m;
          const double v_p = std::hypot(v_px, v_py);
          if (v_p >= 0.05) {
            v_long[i] = v_p;
            f_long[i] = (v_px * fx_i + v_py * fy_i) / v_p;
          } else {
            v_long[i] = 0.0;
            f_long[i] = std::hypot(fx_i, fy_i);
          }
        }
        const double v_bus_act =
            dyn.PredictSupplyVoltageFromWheelForces(f_long, v_long);
        if (v_bus_act < dyn.battery.brownout_voltage_v - 1e-6) {
          res.any_infeasible_dynamic = true;
        }
        const double ax_b_h0 = fx_sum / dyn.mass_kg;
        const double ay_b_h0 = fy_sum / dyn.mass_kg;
        for (std::size_t i = 0; i < dyn.module_count; ++i) {
          const double fx_i = h0.wheel_forces[i].fx_n;
          const double fy_i = h0.wheel_forces[i].fy_n;
          const double r_tire = dyn.max_tire_force_for_module_n(
              i, ax_b_h0, ay_b_h0, /*extra_margin=*/1.0);
          if (std::isfinite(r_tire) && std::hypot(fx_i, fy_i) > r_tire + 1e-3) {
            res.any_infeasible_dynamic = true;
          }
          const WheelForceBounds wb =
              dyn.WheelLongitudinalForceBounds(i, v_long[i], v_bus_act);
          if (f_long[i] < wb.min_n - 1e-2 || f_long[i] > wb.max_n + 1e-2) {
            res.any_infeasible_dynamic = true;
          }
        }
        const double ax_f_h0 = c * ax_b_h0 - s * ay_b_h0;
        const double ay_f_h0 = s * ax_b_h0 + c * ay_b_h0;
        const double alpha_h0 = tau_sum / dyn.effective_moi_kg_m2();
        if (std::hypot(ax_f_h0 - h0.ax_field_mps2, ay_f_h0 - h0.ay_field_mps2) >
                1e-6 ||
            std::abs(alpha_h0 - h0.alpha_radps2) > 1e-6) {
          res.any_infeasible_dynamic = true;
        }
      }
    }

    // Exact double-integrator step over cmd_dt_s with constant acceleration.
    x += 0.5 * (vx + cmd_vx_f) * cmd_dt_s;
    y += 0.5 * (vy + cmd_vy_f) * cmd_dt_s;
    yaw = WrapAngle(yaw + 0.5 * (omega + out.omega_radps) * cmd_dt_s);
    vx = cmd_vx_f;
    vy = cmd_vy_f;
    omega = out.omega_radps;
    res.poses.emplace_back(yaw, talos::geometry::SE2<double>::Vector2(x, y));
  }

  const talos::geometry::SE2<double> goal = path.final_pose();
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
  const auto expect_bad_cfg = [](auto mutate, std::string_view field) {
    MpccConfig cfg;
    mutate(cfg);
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { (void)MpccController{cfg}; }, field));
  };
  expect_bad_cfg([](MpccConfig& c) { c.dt_s = 0.0; }, "dt_s");
  expect_bad_cfg([](MpccConfig& c) { c.admm_rho = -1.0; }, "admm_rho");
  expect_bad_cfg([](MpccConfig& c) { c.max_iterations = 0; }, "max_iterations");
  expect_bad_cfg(
      [](MpccConfig& c) { c.max_iterations = kMaxMpccIterations + 1; },
      "max_iterations");
  {
    MpccConfig ok_cfg;
    ok_cfg.max_iterations = kMaxMpccIterations;
    EXPECT_NO_THROW(MpccController{ok_cfg});
  }
  for (const double bad_step :
       {0.0, -0.05, 1.01, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    expect_bad_cfg([bad_step](MpccConfig& c) { c.max_step_s = bad_step; },
                   "max_step_s");
  }
  {
    MpccConfig ok_cfg;
    ok_cfg.max_step_s = 1.0;
    EXPECT_NO_THROW(MpccController{ok_cfg});
  }
  for (const double bad_margin :
       {0.0, 1.05, std::numeric_limits<double>::quiet_NaN()}) {
    MpccConfig cfg;
    cfg.dynamics_margin = bad_margin;
    EXPECT_THROW(MpccController{cfg}, std::invalid_argument);
  }
  for (const double bad_w : {-0.1, std::numeric_limits<double>::quiet_NaN()}) {
    MpccConfig cfg;
    cfg.wheel_force_balance_weight = bad_w;
    EXPECT_THROW(MpccController{cfg}, std::invalid_argument);
  }
  {
    SwerveDynamicModel dyn;
    for (const double bad_cg :
         {-0.05, std::numeric_limits<double>::quiet_NaN()}) {
      dyn.cg_height_m = bad_cg;
      EXPECT_THROW(dyn.Validate(), std::invalid_argument);
    }
    dyn.cg_height_m = 0.25;
    for (const double bad_i :
         {-1.0, std::numeric_limits<double>::quiet_NaN()}) {
      dyn.battery.non_drive_current_a = bad_i;
      EXPECT_THROW(dyn.Validate(), std::invalid_argument);
    }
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

  auto expect_fallback_zero = [](const MpccOutput& o) {
    EXPECT_TRUE(o.used_fallback);
    EXPECT_DOUBLE_EQ(o.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(o.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(o.omega_radps, 0.0);
    EXPECT_TRUE(std::isinf(o.primal_residual) && o.primal_residual > 0.0);
    EXPECT_TRUE(std::isinf(o.dual_residual) && o.dual_residual > 0.0);
  };
  expect_fallback_zero(ctrl.step(path,
                                 talos::geometry::SE2<double>(0.0, {nan, 0.0}),
                                 0.0, 0.0, 0.0, 0.02, SpeedsFrame::kField));
  expect_fallback_zero(ctrl.step(path, talos::geometry::SE2<double>::Identity(),
                                 nan, 0.0, 0.0, 0.02, SpeedsFrame::kField));
  expect_fallback_zero(ctrl.step(SpatialPath{},
                                 talos::geometry::SE2<double>::Identity(), 0.0,
                                 0.0, 0.0, 0.02, SpeedsFrame::kField));

  // Extreme finite cmd_dt_s values (1e308, 1e-308) must never overflow or
  // produce NaN speeds in either scalar or dynamic RTI mode.
  MpccConfig dyn_cfg;
  SwerveDynamicModel dyn;
  dyn.Validate();
  dyn_cfg.dynamics = dyn;
  auto expect_finite_bounded = [&](MpccController& c, double extreme_dt) {
    const MpccOutput o = c.step(path, talos::geometry::SE2<double>::Identity(),
                                0.0, 0.0, 0.0, extreme_dt, SpeedsFrame::kField);
    EXPECT_TRUE(std::isfinite(o.vx_mps));
    EXPECT_TRUE(std::isfinite(o.vy_mps));
    EXPECT_TRUE(std::isfinite(o.omega_radps));
    EXPECT_LE(std::hypot(o.vx_mps, o.vy_mps), 3.0 + 1e-6);
  };
  for (const double extreme_dt : {1e308, 1e-308}) {
    expect_finite_bounded(ctrl, extreme_dt);
    MpccController dyn_ctrl(dyn_cfg);
    expect_finite_bounded(dyn_ctrl, extreme_dt);
  }

  // Subsequent valid step still solves cleanly.
  ctrl.reset();
  const MpccOutput ok =
      ctrl.step(path, talos::geometry::SE2<double>::Identity(), 0.0, 0.0, 0.0,
                0.02, SpeedsFrame::kField);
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
      const talos::geometry::SE2<double> expected =
          Flip(r_blue.poses[i], flip, field);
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
  const SwerveDynamicModel dyn = MakeTestSwerveModel(1.1, 0.0, 0.018);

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

// Guards: ProjectDiskIntersectStrip computes the exact Euclidean projection
// onto Disk(0, R) ∩ Strip(u, [L, U]) verified via the convex variational
// inequality <x - p, q - p> <= 0 across 2000 randomized inputs plus edge cases
// (empty intersection, infinite disk, zero radius, NaN).
// REQ-DEV-15
TEST(MpccControllerTest,
     ProjectDiskIntersectStripSatisfiesVariationalInequality) {
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> angle_dist(-std::numbers::pi,
                                                    std::numbers::pi);
  std::uniform_real_distribution<double> radius_dist(10.0, 250.0);
  std::uniform_real_distribution<double> force_dist(-400.0, 400.0);
  std::uniform_real_distribution<double> frac_dist(-1.3, 1.3);

  for (int trial = 0; trial < 2000; ++trial) {
    const double theta = angle_dist(rng);
    const double ux = std::cos(theta);
    const double uy = std::sin(theta);
    const double R = radius_dist(rng);
    double L = frac_dist(rng) * R;
    double U = frac_dist(rng) * R;
    if (L > U) std::swap(L, U);
    if (L >= R) L = 0.8 * R;
    if (U <= -R) U = -0.8 * R;
    if (L > U) std::swap(L, U);

    const double fx = force_dist(rng);
    const double fy = force_dist(rng);
    const WheelForce2D p = ProjectDiskIntersectStrip(fx, fy, ux, uy, R, L, U);

    EXPECT_LE(std::hypot(p.fx_n, p.fy_n), R + 1e-9) << "trial=" << trial;
    const double p_long = ux * p.fx_n + uy * p.fy_n;
    EXPECT_GE(p_long, L - 1e-9) << "trial=" << trial;
    EXPECT_LE(p_long, U + 1e-9) << "trial=" << trial;

    const double lo_eff = std::max(L, -R);
    const double hi_eff = std::min(U, R);
    const double vx = -uy;
    const double vy = ux;
    const auto check_q = [&](double a_q, double b_q) {
      const double qx = a_q * ux + b_q * vx;
      const double qy = a_q * uy + b_q * vy;
      const double dot =
          (fx - p.fx_n) * (qx - p.fx_n) + (fy - p.fy_n) * (qy - p.fy_n);
      EXPECT_LE(dot, 1e-7) << "trial=" << trial;
    };
    const double b_lo = std::sqrt(std::max(0.0, R * R - lo_eff * lo_eff));
    const double b_hi = std::sqrt(std::max(0.0, R * R - hi_eff * hi_eff));
    check_q(lo_eff, b_lo);
    check_q(lo_eff, -b_lo);
    check_q(hi_eff, b_hi);
    check_q(hi_eff, -b_hi);
    check_q(0.5 * (lo_eff + hi_eff), 0.0);
    const double rx = std::hypot(fx, fy);
    if (rx > 1e-9) {
      const double a_r =
          std::clamp((fx * ux + fy * uy) * R / rx, lo_eff, hi_eff);
      const double b_lim = std::sqrt(std::max(0.0, R * R - a_r * a_r));
      const double b_r =
          std::clamp((fx * vx + fy * vy) * R / rx, -b_lim, b_lim);
      check_q(a_r, b_r);
    }
  }

  // Edge cases: empty intersections, infinite radius, zero radius, NaN.
  {
    const WheelForce2D p_right =
        ProjectDiskIntersectStrip(0.0, 50.0, 1.0, 0.0, 100.0, 150.0, 200.0);
    EXPECT_NEAR(p_right.fx_n, 100.0, 1e-12);
    EXPECT_NEAR(p_right.fy_n, 0.0, 1e-12);

    const WheelForce2D p_left =
        ProjectDiskIntersectStrip(0.0, -50.0, 1.0, 0.0, 100.0, -250.0, -150.0);
    EXPECT_NEAR(p_left.fx_n, -100.0, 1e-12);
    EXPECT_NEAR(p_left.fy_n, 0.0, 1e-12);

    const WheelForce2D p_inf = ProjectDiskIntersectStrip(
        300.0, 500.0, 1.0, 0.0, std::numeric_limits<double>::infinity(), -100.0,
        120.0);
    EXPECT_NEAR(p_inf.fx_n, 120.0, 1e-12);
    EXPECT_NEAR(p_inf.fy_n, 500.0, 1e-12);

    const WheelForce2D p_zero =
        ProjectDiskIntersectStrip(50.0, 50.0, 1.0, 0.0, 0.0, -100.0, 100.0);
    EXPECT_DOUBLE_EQ(p_zero.fx_n, 0.0);
    EXPECT_DOUBLE_EQ(p_zero.fy_n, 0.0);

    const WheelForce2D p_nan =
        ProjectDiskIntersectStrip(std::numeric_limits<double>::quiet_NaN(),
                                  10.0, 1.0, 0.0, 100.0, -50.0, 50.0);
    EXPECT_DOUBLE_EQ(p_nan.fx_n, 0.0);
    EXPECT_DOUBLE_EQ(p_nan.fy_n, 0.0);

    // Non-finite bounds/radius/direction fail closed to (0, 0), and huge
    // finite inputs stay overflow-free and exact.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (const WheelForce2D& bad_p : {
             ProjectDiskIntersectStrip(10.0, 10.0, 1.0, 0.0, 100.0, nan, 50.0),
             ProjectDiskIntersectStrip(10.0, 10.0, 1.0, 0.0, 100.0, -50.0, nan),
             ProjectDiskIntersectStrip(10.0, 10.0, 1.0, 0.0, nan, -50.0, 50.0),
             ProjectDiskIntersectStrip(10.0, 10.0, nan, 0.0, 100.0, -50.0,
                                       50.0),
             ProjectDiskIntersectStrip(10.0, 10.0, 1.0, 0.0, 100.0, inf, inf),
             ProjectDiskIntersectStrip(10.0, 10.0, 1.0, 0.0, 100.0, -inf, -inf),
         }) {
      EXPECT_DOUBLE_EQ(bad_p.fx_n, 0.0);
      EXPECT_DOUBLE_EQ(bad_p.fy_n, 0.0);
    }

    const WheelForce2D p_huge =
        ProjectDiskIntersectStrip(1e306, 1e306, 1.0, 0.0, 100.0, -1e308, 1e308);
    EXPECT_TRUE(std::isfinite(p_huge.fx_n));
    EXPECT_TRUE(std::isfinite(p_huge.fy_n));
    EXPECT_NEAR(std::hypot(p_huge.fx_n, p_huge.fy_n), 100.0, 1e-6);

    const WheelForce2D p_big_r =
        ProjectDiskIntersectStrip(3e200, 4e200, 1.0, 0.0, 1e200, -1e200, 1e200);
    EXPECT_TRUE(std::isfinite(p_big_r.fx_n));
    EXPECT_TRUE(std::isfinite(p_big_r.fy_n));
    EXPECT_NEAR(p_big_r.fx_n, 0.6e200, 1e194);
    EXPECT_NEAR(p_big_r.fy_n, 0.8e200, 1e194);
  }
}

// Guards: BatteryVoltageEstimator filters open-circuit voltage smoothly across
// sharp load-sag steps and measurement noise without chatter/oscillation,
// clamps to [brownout + 0.5, nominal + 1.0], and
// BatterySpec::non_drive_current_a reserves bus headroom for concurrent
// mechanisms.
// REQ-DEV-15
TEST(MpccControllerTest, BatteryVoltageEstimatorRejectsSagStepAndNoise) {
  const BatterySpec bat{12.6, 0.018, 4.0, 6.75, 0.0};

  BatteryVoltageEstimator est(bat, /*tau_s=*/2.0);
  EXPECT_DOUBLE_EQ(est.estimated_open_circuit_v(), 12.6);

  const double true_voc = 12.1;
  double prev = est.estimated_open_circuit_v();
  double max_step_delta = 0.0;
  for (int tick = 0; tick < 500; ++tick) {
    const double load_a = (tick >= 50 && tick < 200) ? 150.0 : 10.0;
    const double noise_v = (tick % 2 == 0) ? 0.35 : -0.35;
    const double v_meas =
        true_voc - load_a * bat.internal_resistance_ohm + noise_v;
    const double reported_i = (tick == 50) ? 10.0 : load_a;
    const double cur = est.update(v_meas, reported_i, 0.02);
    max_step_delta = std::max(max_step_delta, std::abs(cur - prev));
    prev = cur;
  }
  EXPECT_NEAR(est.estimated_open_circuit_v(), true_voc, 0.05);
  EXPECT_LT(max_step_delta, 0.04);

  est.reset(1.0);
  EXPECT_DOUBLE_EQ(est.estimated_open_circuit_v(), 7.25);
  est.reset(20.0);
  EXPECT_DOUBLE_EQ(est.estimated_open_circuit_v(), 13.6);
  EXPECT_DOUBLE_EQ(
      est.update(std::numeric_limits<double>::quiet_NaN(), 50.0, 0.02), 13.6);

  SwerveDynamicModel m_base;
  m_base.battery = bat;
  m_base.Validate();
  SwerveDynamicModel m_mech = m_base;
  m_mech.battery.non_drive_current_a = 60.0;
  m_mech.Validate();
  EXPECT_NEAR(
      m_base.resting_supply_voltage_v() - m_mech.resting_supply_voltage_v(),
      60.0 * bat.internal_resistance_ohm, 1e-9);
  EXPECT_LT(
      m_mech.PredictSupplyVoltageBody(3.0, 0.0, 0.0, 5.0, 0.0, 0.0),
      m_base.PredictSupplyVoltageBody(3.0, 0.0, 0.0, 5.0, 0.0, 0.0) - 0.5);
}

// Guards: exact convex per-wheel RTI-ADMM satisfies discrete dynamics
// x_{k+1} = A x_k + B_k u_k (< 1e-9) and every wheel's Disk ∩ Strip (< 1e-6),
// shifts launch force onto loaded rear wheels under cg_height_m = 0.25 to
// exceed the equal-load ~5.63 m/s^2 front-slip limit without slipping front
// wheels, and exposes residual + iteration_cap_hit diagnostics accurately.
// REQ-DEV-15
TEST(MpccControllerTest,
     DynamicRtiAdmmExactDynamicsDiskStripAndWeightTransfer) {
  const SwerveDynamicModel dyn = MakeTestSwerveModel(1.1, 0.25, 0.018);

  MpccConfig cfg;
  cfg.max_linear_mps = 4.5;
  cfg.max_angular_radps = 5.0;
  cfg.dynamics_margin = 1.0;
  cfg.wheel_force_balance_weight = 0.0;
  cfg.dynamics = dyn;

  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  const SpatialPath straight =
      SpatialPath::FromWaypoints(wps, {}, {}, {},
                                 {.max_linear_mps = 4.5,
                                  .max_linear_accel_mps2 = 9.5,
                                  .max_centripetal_accel_mps2 = 9.5});

  MpccController ctrl(cfg);
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;
  double max_launch_ax = 0.0;
  bool observed_rear_shift = false;

  for (int tick = 0; tick < 18; ++tick) {
    const talos::geometry::SE2<double> pose(
        yaw, talos::geometry::SE2<double>::Vector2(x, y));
    const MpccOutput out =
        ctrl.step(straight, pose, vx, vy, omega, 0.02, SpeedsFrame::kField);
    ASSERT_FALSE(out.used_fallback);
    EXPECT_TRUE(std::isfinite(out.primal_residual));
    EXPECT_TRUE(std::isfinite(out.dual_residual));
    EXPECT_GE(out.primal_residual, 0.0);
    EXPECT_GE(out.dual_residual, 0.0);

    const auto horizon = ctrl.predicted_horizon();
    ASSERT_EQ(horizon.size(), static_cast<std::size_t>(kMpccHorizon) + 1U);

    const double dt = cfg.dt_s;
    const double half_dt2 = 0.5 * dt * dt;
    for (int k = 0; k < kMpccHorizon; ++k) {
      const MpccPredictedStep& cur = horizon[k];
      const MpccPredictedStep& nxt = horizon[k + 1];
      EXPECT_NEAR(nxt.x_m,
                  cur.x_m + dt * cur.vx_mps + half_dt2 * cur.ax_field_mps2,
                  1e-9);
      EXPECT_NEAR(nxt.y_m,
                  cur.y_m + dt * cur.vy_mps + half_dt2 * cur.ay_field_mps2,
                  1e-9);
      EXPECT_NEAR(
          nxt.heading_rad,
          cur.heading_rad + dt * cur.omega_radps + half_dt2 * cur.alpha_radps2,
          1e-9);
      EXPECT_NEAR(nxt.vx_mps, cur.vx_mps + dt * cur.ax_field_mps2, 1e-9);
      EXPECT_NEAR(nxt.vy_mps, cur.vy_mps + dt * cur.ay_field_mps2, 1e-9);
      EXPECT_NEAR(nxt.omega_radps, cur.omega_radps + dt * cur.alpha_radps2,
                  1e-9);
      EXPECT_NEAR(nxt.s_m, cur.s_m + dt * cur.vs_mps, 1e-9);

      for (std::size_t i = 0; i < dyn.module_count; ++i) {
        const double fx = cur.wheel_forces[i].fx_n;
        const double fy = cur.wheel_forces[i].fy_n;
        if (std::isfinite(cur.wheel_max_radius_n[i])) {
          EXPECT_LE(std::hypot(fx, fy), cur.wheel_max_radius_n[i] + 1e-6)
              << "tick=" << tick << " k=" << k << " mod=" << i;
        }
        const double f_long = cur.wheel_dir_x[i] * fx + cur.wheel_dir_y[i] * fy;
        EXPECT_GE(f_long, cur.wheel_min_long_n[i] - 1e-6)
            << "tick=" << tick << " k=" << k << " mod=" << i;
        EXPECT_LE(f_long, cur.wheel_max_long_n[i] + 1e-6)
            << "tick=" << tick << " k=" << k << " mod=" << i;
      }
    }

    const MpccPredictedStep& h0 = horizon[0];
    if (tick >= 4 && tick <= 12) {
      max_launch_ax = std::max(max_launch_ax, h0.ax_field_mps2);
      const double f_front =
          0.5 * (h0.wheel_forces[0].fx_n + h0.wheel_forces[1].fx_n);
      const double f_rear =
          0.5 * (h0.wheel_forces[2].fx_n + h0.wheel_forces[3].fx_n);
      if (f_rear > 1.5 * f_front && h0.ax_field_mps2 > 6.2) {
        observed_rear_shift = true;
      }
      const double true_front_cap =
          dyn.max_tire_force_for_module_n(0, h0.ax_field_mps2, 0.0, 1.0);
      EXPECT_LE(std::hypot(h0.wheel_forces[0].fx_n, h0.wheel_forces[0].fy_n),
                true_front_cap + 2.0)
          << "tick=" << tick;
    }

    x += 0.5 * (vx + out.vx_mps) * 0.02;
    y += 0.5 * (vy + out.vy_mps) * 0.02;
    yaw = WrapAngle(yaw + 0.5 * (omega + out.omega_radps) * 0.02);
    vx = out.vx_mps;
    vy = out.vy_mps;
    omega = out.omega_radps;
  }

  EXPECT_GT(max_launch_ax, 6.5);
  EXPECT_TRUE(observed_rear_shift);

  // Verify iteration_cap_hit diagnostic: tiny cap hits cap yet still returns
  // a feasible non-fallback iterate; generous cap converges cleanly.
  MpccConfig cap_cfg = cfg;
  cap_cfg.max_iterations = 2;
  MpccController cap_ctrl(cap_cfg);
  const MpccOutput cap_out =
      cap_ctrl.step(straight, talos::geometry::SE2<double>(0.0, {0.0, 0.4}),
                    0.0, 0.0, 0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(cap_out.used_fallback);
  EXPECT_TRUE(cap_out.iteration_cap_hit);
  EXPECT_EQ(cap_out.iterations, 2);

  MpccConfig conv_cfg;
  conv_cfg.max_iterations = 80;
  conv_cfg.primal_tolerance = 1e-2;
  conv_cfg.dual_tolerance = 1e-2;
  MpccController conv_ctrl(conv_cfg);
  const MpccOutput conv_out =
      conv_ctrl.step(straight, talos::geometry::SE2<double>(0.0, {0.0, 0.0}),
                     0.0, 0.0, 0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(conv_out.used_fallback);
  EXPECT_FALSE(conv_out.iteration_cap_hit);
  EXPECT_LE(conv_out.primal_residual, conv_cfg.primal_tolerance);
  EXPECT_LE(conv_out.dual_residual, conv_cfg.dual_tolerance);
}

// Guards: default MpccConfig (max_iterations = 30) converges cleanly on the
// vast majority of ticks in closed loop across both dynamic mode (with
// cg_height_m = 0.25) and scalar mode on a ~100-tick curved path both without
// obstacles and with 2 active obstacles, maintaining tight tracking error and
// bounded normalized residuals.
// REQ-DEV-15
TEST(MpccControllerTest, NominalClosedLoopConvergenceAtDefaultIterations) {
  // Tight-corridor (0.04 m) S-curve testing exact tracking (< 0.05 m) plus
  // default-corridor (0.25 m) S-curve with 2 active obstacles.
  const std::vector<SpatialWaypoint> default_wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 1.8, .y_m = 0.2, .yaw_rad = 0.35},
      {.x_m = 3.4, .y_m = 1.4, .yaw_rad = 0.70},
      {.x_m = 5.0, .y_m = 1.6, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  std::vector<SpatialWaypoint> tight_wps = default_wps;
  for (SpatialWaypoint& wp : tight_wps) wp.corridor_m = 0.04;
  const std::vector<SpatialObstacle> two_obs{
      {.x_m = 1.6, .y_m = 0.82, .radius_m = 0.35, .name = "obs_left"},
      {.x_m = 3.5, .y_m = 0.62, .radius_m = 0.35, .name = "obs_right"},
  };
  const SpatialPath tight_clear = SpatialPath::FromWaypoints(tight_wps);
  const SpatialPath tight_obstacles =
      SpatialPath::FromWaypoints(tight_wps, {}, two_obs);
  const SpatialPath default_clear = SpatialPath::FromWaypoints(default_wps);
  const SpatialPath default_obstacles =
      SpatialPath::FromWaypoints(default_wps, {}, two_obs);

  const SwerveDynamicModel dyn = MakeTestSwerveModel(1.1, 0.25, 0.018);

  const MpccConfig scalar_cfg;  // Default MpccConfig (max_iterations = 30)
  MpccConfig dyn_cfg;           // Default MpccConfig + dynamics
  dyn_cfg.dynamics = dyn;

  struct Case {
    const char* name;
    const SpatialPath* path;
    const MpccConfig* cfg;
    double max_cap_hit_frac;
    double max_contour_m;
  };
  const std::array<Case, 8> cases{{
      {"scalar_tight_clear", &tight_clear, &scalar_cfg, 0.05, 0.05},
      {"dynamic_tight_clear", &tight_clear, &dyn_cfg, 0.05, 0.05},
      {"scalar_tight_two_obstacles", &tight_obstacles, &scalar_cfg, 0.10, 0.05},
      {"dynamic_tight_two_obstacles", &tight_obstacles, &dyn_cfg, 0.10, 0.05},
      {"scalar_default_clear", &default_clear, &scalar_cfg, 0.05, 0.25},
      {"dynamic_default_clear", &default_clear, &dyn_cfg, 0.05, 0.25},
      {"scalar_default_two_obstacles", &default_obstacles, &scalar_cfg, 0.10,
       0.25},
      {"dynamic_default_two_obstacles", &default_obstacles, &dyn_cfg, 0.10,
       0.25},
  }};

  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    const SimResult r = SimulateClosedLoop(*c.path, *c.cfg, 0.02, 500);
    ASSERT_TRUE(r.finished)
        << "ticks=" << r.ticks << " pos_err=" << r.final_pos_err_m;
    EXPECT_FALSE(r.any_fallback);
    EXPECT_FALSE(r.any_infeasible_dynamic);
    ASSERT_GT(r.solved_ticks, 80);
    const double cap_hit_frac = static_cast<double>(r.cap_hit_ticks) /
                                static_cast<double>(r.solved_ticks);
    const double mean_iters = static_cast<double>(r.total_iterations) /
                              static_cast<double>(r.solved_ticks);
    EXPECT_LE(cap_hit_frac, c.max_cap_hit_frac)
        << c.name << ": cap_hits=" << r.cap_hit_ticks << "/" << r.solved_ticks
        << " (" << cap_hit_frac << "), mean_iters=" << mean_iters
        << ", max_r_prim=" << r.max_primal_residual
        << ", max_r_dual=" << r.max_dual_residual
        << ", max_contour=" << r.max_abs_contour_m;
    EXPECT_LT(r.max_abs_contour_m, c.max_contour_m) << c.name;
    EXPECT_LT(r.max_primal_residual, 0.05) << c.name;
    EXPECT_LT(r.max_dual_residual, 0.05) << c.name;
  }
}

// Guards: a stalled caller passing cmd_dt_s = 0.5 s integrates at most
// MpccConfig::max_step_s (default 0.1 s), matching an identical controller
// stepped with cmd_dt_s = max_step_s rather than integrating 0.5 s of velocity.
// REQ-DEV-15
TEST(MpccControllerTest, ClampsStalledCallerStepToMaxStepS) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  const SpatialPath straight = SpatialPath::FromWaypoints(wps);

  auto verify_mode = [&](const MpccConfig& cfg) {
    MpccController stalled_ctrl(cfg);
    MpccController clamped_ctrl(cfg);
    const talos::geometry::SE2<double> start = straight.initial_pose();

    const MpccOutput stalled_out =
        stalled_ctrl.step(straight, start, 0.0, 0.0, 0.0,
                          /*cmd_dt_s=*/0.5, SpeedsFrame::kField);
    const MpccOutput clamped_out =
        clamped_ctrl.step(straight, start, 0.0, 0.0, 0.0,
                          /*cmd_dt_s=*/cfg.max_step_s, SpeedsFrame::kField);

    ASSERT_FALSE(stalled_out.used_fallback);
    ASSERT_FALSE(clamped_out.used_fallback);
    const auto horizon = stalled_ctrl.predicted_horizon();
    ASSERT_FALSE(horizon.empty());
    const double a0 =
        std::hypot(horizon[0].ax_field_mps2, horizon[0].ay_field_mps2);
    ASSERT_GT(a0, 2.0);

    const double v_stalled = std::hypot(stalled_out.vx_mps, stalled_out.vy_mps);
    EXPECT_NEAR(stalled_out.vx_mps, clamped_out.vx_mps, 1e-12);
    EXPECT_NEAR(stalled_out.vy_mps, clamped_out.vy_mps, 1e-12);
    EXPECT_NEAR(stalled_out.omega_radps, clamped_out.omega_radps, 1e-12);
    EXPECT_LE(v_stalled, a0 * cfg.max_step_s + 1e-9);
    // Without the max_step_s clamp, 0.5 s * a0 would exceed 1.0 m/s.
    EXPECT_LT(v_stalled, 0.5 * a0 * 0.5);
  };

  MpccConfig scalar_cfg;
  EXPECT_DOUBLE_EQ(scalar_cfg.max_step_s, 0.1);
  verify_mode(scalar_cfg);

  MpccConfig dyn_cfg;
  SwerveDynamicModel dyn;
  dyn.cg_height_m = 0.25;
  dyn.Validate();
  dyn_cfg.dynamics = dyn;
  verify_mode(dyn_cfg);
}

// Guards: MpccController detects path identity via monotonic SpatialPath::id()
// and immediately resets s_hint_ and warm-start when a SpatialPath is flipped
// or rebuilt in-place with the exact same sample buffer address, size, and
// total length.
// REQ-DEV-14, REQ-DEV-15
TEST(MpccControllerTest, ResetsStateOnInPlacePathFlipWithSameBufferAndLength) {
  const FieldDimensions field{.length_m = 16.0, .width_m = 8.0};
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 1.0, .y_m = 2.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 5.0, .y_m = 2.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
  };
  SpatialPath path = SpatialPath::FromWaypoints(wps);
  ASSERT_GT(path.id(), 0U);

  MpccController ctrl;
  // Walk controller forward to s ~= 2.5 m so s_hint_ is far past the 0.5 m
  // backward projection window from s = 0.
  double x = 1.0;
  double vx = 0.0;
  MpccOutput mid_out;
  for (int tick = 0; tick < 60; ++tick) {
    mid_out = ctrl.step(path, talos::geometry::SE2<double>(0.0, {x, 2.0}), vx,
                        0.0, 0.0, 0.02, SpeedsFrame::kField);
    x += 0.5 * (vx + mid_out.vx_mps) * 0.02;
    vx = mid_out.vx_mps;
    if (mid_out.progress_s_m > 2.2) break;
  }
  ASSERT_GT(mid_out.progress_s_m, 2.0);

  const SpatialSample* old_data = path.samples().data();
  const std::size_t old_size = path.samples().size();
  const double old_length = path.total_length_m();
  const std::uint64_t old_id = path.id();

  // Copy-assign an in-place alliance flip into the same SpatialPath object so
  // std::vector reuses the existing sample buffer address with identical count
  // and total length.
  const SpatialPath flipped = path.flipped(AllianceFlip::kRotate, field);
  path = flipped;
  EXPECT_EQ(path.samples().data(), old_data);
  EXPECT_EQ(path.samples().size(), old_size);
  EXPECT_DOUBLE_EQ(path.total_length_m(), old_length);
  EXPECT_GT(path.id(), old_id);

  // First step at the flipped path's start (s = 0) must reset s_hint_ and
  // warm-start immediately rather than projecting near stale s_hint_ >= 2.0 m.
  const MpccOutput after_flip = ctrl.step(path, path.initial_pose(), 0.0, 0.0,
                                          0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(after_flip.used_fallback);
  EXPECT_LT(after_flip.progress_s_m, 0.05);
  EXPECT_LT(after_flip.vx_mps, 0.0);

  // Same guarantee for an in-place rebuild via FromWaypoints.
  const std::uint64_t flipped_id = path.id();
  const SpatialPath rebuilt = SpatialPath::FromWaypoints(wps);
  path = rebuilt;
  EXPECT_EQ(path.samples().data(), old_data);
  EXPECT_EQ(path.samples().size(), old_size);
  EXPECT_GT(path.id(), flipped_id);
  const MpccOutput after_rebuild = ctrl.step(
      path, path.initial_pose(), 0.0, 0.0, 0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(after_rebuild.used_fallback);
  EXPECT_LT(after_rebuild.progress_s_m, 0.05);
  EXPECT_GT(after_rebuild.vx_mps, 0.0);
}

// Guards: SwerveDynamicModel::max_module_speed_mps respects both electrical
// free speed (scaled by bus voltage) and drive_motor.max_wheel_rps, and
// IsAccelerationFeasibleBody rejects steady-cruise and combined
// translate+rotate states whose wheel ground speed exceeds that ceiling.
// REQ-DEV-15
TEST(MpccControllerTest, DynamicModelEnforcesCombinedPerModuleWheelSpeedCap) {
  constexpr double kTau = 2.0 * std::numbers::pi;
  constexpr double kWheelRadiusM = 0.0508;
  constexpr double kGearRatio = 6.75;

  SwerveDynamicModel x60;
  x60.drive_motor =
      DriveMotorSpec::KrakenX60(kGearRatio, 80.0, 40.0, 12.0, 0.0);
  x60.battery = {12.6, 0.018, 4.0, 6.75, 0.0};
  x60.Validate();

  SwerveDynamicModel x44 = x60;
  x44.drive_motor =
      DriveMotorSpec::KrakenX44(kGearRatio, 80.0, 40.0, 12.0, 0.0);
  x44.Validate();

  SwerveDynamicModel f500 = x60;
  f500.drive_motor =
      DriveMotorSpec::Falcon500(kGearRatio, 80.0, 40.0, 12.0, 0.0);
  f500.Validate();

  EXPECT_DOUBLE_EQ(x60.max_module_speed_mps(99), 0.0);
  const double v_x60 = x60.max_module_speed_mps(0);
  const double v_f500 = f500.max_module_speed_mps(0);
  const double v_x44 = x44.max_module_speed_mps(0);
  EXPECT_NEAR(v_x60, kTau * kWheelRadiusM * (100.0 / kGearRatio), 1e-9);
  EXPECT_GT(v_f500, v_x60);
  EXPECT_GT(v_x44, v_f500);
  EXPECT_NEAR(x60.max_module_speed_mps(0, 10.0), v_x60 * (10.0 / 12.0), 1e-9);

  // Electrical free speed rejects combined translate + rotate whose outer
  // corner exceeds v_x60 even though vx_b < v_x60 and omega < w_max alone.
  const double r_mod = std::hypot(0.30, 0.30);
  ASSERT_TRUE(x60.IsAccelerationFeasibleBody(3.5, 0.0, 0.0, 0.0, 0.0, 0.0));
  ASSERT_TRUE(x60.IsAccelerationFeasibleBody(0.0, 0.0, 4.0, 0.0, 0.0, 0.0));
  ASSERT_GT(std::hypot(3.5 + 4.0 * 0.30, 4.0 * 0.30), v_x60);
  EXPECT_FALSE(x60.IsAccelerationFeasibleBody(3.5, 0.0, 4.0, 0.0, 0.0, 0.0));

  // Explicit max_wheel_rps tighter than electrical free speed must reject
  // steady-state cruise (f_long_req == 0) and combined translate + rotate.
  SwerveDynamicModel capped = x60;
  capped.drive_motor.max_wheel_rps = 10.0;
  capped.Validate();
  const double v_cap = kTau * kWheelRadiusM * 10.0;
  EXPECT_NEAR(capped.max_module_speed_mps(0), v_cap, 1e-9);
  EXPECT_NEAR(capped.max_linear_speed_mps(), v_cap, 1e-9);
  EXPECT_NEAR(capped.max_angular_speed_radps(), v_cap / r_mod, 1e-9);

  EXPECT_TRUE(
      capped.IsAccelerationFeasibleBody(v_cap - 0.01, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(
      capped.IsAccelerationFeasibleBody(v_cap + 0.05, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(capped.IsAccelerationFeasibleBody(-(v_cap + 0.05), 0.0, 0.0, 0.0,
                                                 0.0, 0.0));
  // Combined translate (2.5 m/s) + rotate (3.0 rad/s): outer corner at
  // hypot(2.5 + 0.9, 0.9) = 3.517 m/s > v_cap (~3.192 m/s) must be rejected.
  EXPECT_TRUE(capped.IsAccelerationFeasibleBody(2.5, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_TRUE(capped.IsAccelerationFeasibleBody(0.0, 0.0, 3.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(capped.IsAccelerationFeasibleBody(2.5, 0.0, 3.0, 0.0, 0.0, 0.0));
  EXPECT_TRUE(capped.IsAccelerationFeasibleBody(2.0, 0.0, 2.0, 0.0, 0.0, 0.0));
}

// Guards: SwerveDynamicModel::DistributeWrenchBody produces identical exact
// minimum-norm wheel forces whether validated (precomputed Gram inverse) or
// unvalidated (analytical Schur complement), and fails closed on singular or
// non-finite inputs.
// REQ-DEV-15
TEST(SwerveDynamicModelTest,
     DistributeWrenchBodyMatchesValidatedAndFailsClosed) {
  SwerveDynamicModel unvalidated;
  unvalidated.module_count = 3;
  unvalidated.modules[0] = {0.35, 0.25, 0.0508};
  unvalidated.modules[1] = {0.35, -0.30, 0.0508};
  unvalidated.modules[2] = {-0.25, 0.05, 0.0508};
  SwerveDynamicModel validated = unvalidated;
  validated.Validate();

  std::array<double, SwerveDynamicModel::kMaxModules> fx_u{};
  std::array<double, SwerveDynamicModel::kMaxModules> fy_u{};
  std::array<double, SwerveDynamicModel::kMaxModules> fx_v{};
  std::array<double, SwerveDynamicModel::kMaxModules> fy_v{};
  ASSERT_TRUE(unvalidated.DistributeWrenchBody(180.0, -90.0, 42.0, fx_u, fy_u));
  ASSERT_TRUE(validated.DistributeWrenchBody(180.0, -90.0, 42.0, fx_v, fy_v));

  double sum_fx = 0.0;
  double sum_fy = 0.0;
  double sum_tau = 0.0;
  for (std::size_t i = 0; i < validated.module_count; ++i) {
    EXPECT_NEAR(fx_u[i], fx_v[i], 1e-11);
    EXPECT_NEAR(fy_u[i], fy_v[i], 1e-11);
    sum_fx += fx_v[i];
    sum_fy += fy_v[i];
    sum_tau +=
        validated.modules[i].x_m * fy_v[i] - validated.modules[i].y_m * fx_v[i];
  }
  EXPECT_NEAR(sum_fx, 180.0, 1e-10);
  EXPECT_NEAR(sum_fy, -90.0, 1e-10);
  EXPECT_NEAR(sum_tau, 42.0, 1e-10);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validated.DistributeWrenchBody(nan, 0.0, 0.0, fx_v, fy_v));
  EXPECT_FALSE(validated.DistributeWrenchBody(0.0, 0.0, nan, fx_v, fy_v));

  SwerveDynamicModel singular = unvalidated;
  for (std::size_t i = 0; i < singular.module_count; ++i) {
    singular.modules[i] = {0.1, 0.1, 0.0508};
  }
  EXPECT_FALSE(singular.DistributeWrenchBody(10.0, 0.0, 5.0, fx_u, fy_u));
}

// Guards: ProjectAccelerationField converges to the exact CG-load-transfer
// fixed point for arbitrarily large infeasible requests (ax = 20, 100, 200
// m/s^2), enforces exact Euclidean disk-strip projection at overspeed
// (v_long > v_free), and enforces brownout_voltage_v consistently with
// IsAccelerationFeasibleBody.
// REQ-DEV-15, REQ-DEV-53
TEST(SwerveDynamicModelTest,
     ProjectAccelerationFieldCgConvergenceOverspeedAndBrownout) {
  // 1. CG load-transfer convergence across huge infeasible requests.
  {
    const SwerveDynamicModel tall =
        MakeTestSwerveModel(1.1, 0.25, 0.0, 55.0, 400.0);

    const ChassisAccel p20 =
        tall.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 20.0, 0.0, 0.0);
    const ChassisAccel p100 =
        tall.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0);
    const ChassisAccel p200 =
        tall.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 200.0, 0.0, 0.0);
    EXPECT_NEAR(p20.ax_mps2, 6.94, 0.15);
    EXPECT_NEAR(p100.ax_mps2, p20.ax_mps2, 1e-3);
    EXPECT_NEAR(p200.ax_mps2, p20.ax_mps2, 1e-3);

    // Below equal-effort front-slip onset (30 A stator), projected acceleration
    // for huge requests must also pass IsAccelerationFeasibleBody.
    SwerveDynamicModel moderate = tall;
    moderate.drive_motor.stator_limit_a = 30.0;
    moderate.Validate();
    for (const double req_ax : {20.0, 100.0, 200.0}) {
      const ChassisAccel p = moderate.ProjectAccelerationField(
          0.0, 0.0, 0.0, 0.0, req_ax, 0.0, 0.0);
      EXPECT_TRUE(moderate.IsAccelerationFeasibleBody(
          0.0, 0.0, 0.0, p.ax_mps2, p.ay_mps2, p.alpha_radps2));
    }
  }

  // 2. Overspeed strip bounds (v_long > v_free): ProjectDiskIntersectStrip must
  // keep longitudinal braking inside [min_n, max_n] when disk and strip
  // intersect (moderate overspeed), and project to (-mu*g, 0) when the strip
  // lies completely beyond the friction disk (severe overspeed).
  {
    const SwerveDynamicModel model =
        MakeTestSwerveModel(1.0, 0.0, 0.0, 80.0, 400.0);
    const double f_trac = model.max_tire_force_per_module_n();

    // Moderate overspeed (v = 5.05 m/s): -f_trac < bounds.max_n < 0.
    constexpr double kModerateOverspeedMps = 5.05;
    double sagged_v = 0.0;
    const ChassisAccel proj_mod = model.ProjectAccelerationField(
        0.0, kModerateOverspeedMps, 0.0, 0.0, 0.0, 15.0, 0.0, 0.0, &sagged_v);
    const WheelForceBounds bounds_mod =
        model.WheelLongitudinalForceBounds(0, kModerateOverspeedMps, sagged_v);
    ASSERT_LT(bounds_mod.max_n, -10.0);
    ASSERT_GT(bounds_mod.max_n, -f_trac);
    const double max_ax_mod = 4.0 * bounds_mod.max_n / model.mass_kg;
    EXPECT_NEAR(proj_mod.ax_mps2, max_ax_mod, 1e-3);
    EXPECT_LE(std::hypot(0.25 * model.mass_kg * proj_mod.ax_mps2,
                         0.25 * model.mass_kg * proj_mod.ay_mps2),
              f_trac + 1e-4);

    // Severe overspeed (v = 6.0 m/s): bounds.max_n < -f_trac (empty disk cap
    // strip -> closest point on disk is pure braking at -mu * g).
    constexpr double kSevereOverspeedMps = 6.0;
    const ChassisAccel proj_sev = model.ProjectAccelerationField(
        0.0, kSevereOverspeedMps, 0.0, 0.0, 0.0, 15.0, 0.0, 0.0, &sagged_v);
    EXPECT_NEAR(proj_sev.ax_mps2, -talos::dynamics::kGravityMps2, 1e-4);
    EXPECT_NEAR(proj_sev.ay_mps2, 0.0, 1e-4);
  }

  // 3. Brownout consistency: ProjectAccelerationField must never return an
  // acceleration whose sagged bus voltage drops below brownout_voltage_v, and
  // its projected acceleration must satisfy IsAccelerationFeasibleBody.
  {
    // High internal resistance so full launch sags below 6.75 V brownout.
    const SwerveDynamicModel weak_batt =
        MakeTestSwerveModel(1.5, 0.0, 0.08, 120.0, 120.0);

    double sagged_v = 0.0;
    const ChassisAccel proj = weak_batt.ProjectAccelerationField(
        0.0, 2.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0.0, &sagged_v);
    EXPECT_GE(sagged_v, weak_batt.battery.brownout_voltage_v - 1e-6);
    EXPECT_GT(proj.ax_mps2, 0.0);
    EXPECT_TRUE(weak_batt.IsAccelerationFeasibleBody(
        2.0, 0.0, 0.0, proj.ax_mps2, proj.ay_mps2, proj.alpha_radps2));

    // Already-browned-out measured supply fails closed to zero acceleration.
    double low_v = 0.0;
    const ChassisAccel zero = weak_batt.ProjectAccelerationField(
        0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 6.0, &low_v);
    EXPECT_DOUBLE_EQ(zero.ax_mps2, 0.0);
    EXPECT_DOUBLE_EQ(zero.ay_mps2, 0.0);
    EXPECT_DOUBLE_EQ(zero.alpha_radps2, 0.0);
  }
}

// Guards: optional horizontal CG offset (cg_offset_x_m, cg_offset_y_m) shifts
// static/dynamic tire friction radii with exact weight conservation, and
// optional drive_wheel_inertia_kg_m2 couples reflected wheel+rotor inertia
// consistently between IsAccelerationFeasibleBody and ProjectAccelerationField.
// REQ-DEV-15, REQ-DEV-53
TEST(SwerveDynamicModelTest, CgOffsetAndDriveWheelInertiaCoupleAccurately) {
  // 1. Horizontal CG offset validation and static normal-force distribution.
  {
    SwerveDynamicModel model;
    model.mass_kg = 60.0;
    model.traction_coefficient = 1.0;
    model.cg_height_m = 0.0;
    model.cg_offset_x_m = 0.10;
    model.cg_offset_y_m = 0.0;
    model.Validate();

    const auto f_trac = model.max_tire_forces_n(0.0, 0.0);
    const double mg = model.mass_kg * talos::dynamics::kGravityMps2;
    EXPECT_NEAR(f_trac[0], mg / 3.0, 1e-6);
    EXPECT_NEAR(f_trac[1], mg / 3.0, 1e-6);
    EXPECT_NEAR(f_trac[2], mg / 6.0, 1e-6);
    EXPECT_NEAR(f_trac[3], mg / 6.0, 1e-6);

    SwerveDynamicModel bad = model;
    bad.cg_offset_x_m = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(bad.Validate(), std::invalid_argument);
    bad = model;
    bad.drive_wheel_inertia_kg_m2 = -0.001;
    EXPECT_THROW(bad.Validate(), std::invalid_argument);
  }

  // 2. Reflected drive-wheel inertia reduces motor-limited acceleration by the
  // exact factor m / (m + 4 * J_w / r^2) and stays consistent between
  // ProjectAccelerationField and IsAccelerationFeasibleBody.
  {
    constexpr double kWheelInertiaKgM2 = 0.015;
    constexpr double kWheelRadiusM = 0.0508;
    SwerveDynamicModel no_jw = MakeTestSwerveModel(1.5, 0.0, 0.0, 60.0, 400.0);
    no_jw.drive_motor =
        DriveMotorSpec::KrakenX60Foc(6.75, 60.0, 400.0, 12.0, 0.0);
    no_jw.Validate();

    SwerveDynamicModel with_jw = no_jw;
    with_jw.drive_wheel_inertia_kg_m2 = kWheelInertiaKgM2;
    with_jw.Validate();

    const ChassisAccel a0 =
        no_jw.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 50.0, 0.0, 0.0);
    const ChassisAccel a_jw =
        with_jw.ProjectAccelerationField(0.0, 0.0, 0.0, 0.0, 50.0, 0.0, 0.0);
    const double reflected_mass_kg =
        4.0 * kWheelInertiaKgM2 / (kWheelRadiusM * kWheelRadiusM);
    const double expected_ratio =
        no_jw.mass_kg / (no_jw.mass_kg + reflected_mass_kg);
    EXPECT_NEAR(a_jw.ax_mps2 / a0.ax_mps2, expected_ratio, 1e-6);

    // Feasibility boundary matches ProjectAccelerationField to < 0.1%.
    EXPECT_TRUE(with_jw.IsAccelerationFeasibleBody(
        0.0, 0.0, 0.0, 0.999 * a_jw.ax_mps2, 0.0, 0.0));
    EXPECT_FALSE(with_jw.IsAccelerationFeasibleBody(
        0.0, 0.0, 0.0, 1.001 * a_jw.ax_mps2, 0.0, 0.0));

    // Identity on feasible acceleration with wheel inertia enabled.
    const ChassisAccel id =
        with_jw.ProjectAccelerationField(0.3, 1.0, -0.5, 0.8, 1.5, -1.0, 0.6);
    EXPECT_NEAR(id.ax_mps2, 1.5, 1e-6);
    EXPECT_NEAR(id.ay_mps2, -1.0, 1e-6);
    EXPECT_NEAR(id.alpha_radps2, 0.6, 1e-6);
  }
}

// Guards: on a short self-crossing/out-and-back loop whose total length is
// shorter than the default 1.5 m forward projection window, forward search
// never jumps past an unvisited interior `stop = true` waypoint onto the
// return leg or declares early completion before visiting and slowing at it.
// REQ-DEV-15
TEST(MpccControllerTest, ShortLoopNeverSkipsUnvisitedInteriorStopWaypoint) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 0.55, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
      {.x_m = 0.0, .y_m = 0.06, .yaw_rad = 0.0, .stop = true},
  };
  const SpatialPath loop = SpatialPath::FromWaypoints(wps);
  ASSERT_EQ(loop.stop_arc_lengths().size(), 1U);
  const double s_stop = loop.stop_arc_lengths()[0];
  ASSERT_LT(loop.total_length_m(), 1.5);

  MpccConfig cfg;
  cfg.position_tolerance_m = 0.025;
  cfg.yaw_tolerance_rad = 0.025;
  // Start at (0.0, 0.04): closer to final WP2 (0.0, 0.06) than start WP0
  // (0.0, 0.0). Projection must stay on [0, s_stop] and drive toward WP1.
  MpccController ctrl(cfg);
  const MpccOutput first =
      ctrl.step(loop, talos::geometry::SE2<double>(0.0, {0.0, 0.04}), 0.0, 0.0,
                0.0, 0.02, SpeedsFrame::kField);
  EXPECT_FALSE(first.finished);
  EXPECT_FALSE(first.used_fallback);
  EXPECT_LE(first.progress_s_m, s_stop + 1e-9);
  EXPECT_GT(first.vx_mps, 0.0);

  // Closed-loop run must actually visit WP1 (0.55, 0.0) at low speed before
  // returning to WP2 (0.0, 0.06) and finishing cleanly.
  const SimResult r = SimulateClosedLoop(loop, cfg, 0.02, 500,
                                         SpeedsFrame::kField, -1, 0.0, 0.04);
  EXPECT_TRUE(r.finished);
  EXPECT_FALSE(r.any_fallback);
  EXPECT_LT(r.final_pos_err_m, 0.03);
  bool stopped_at_interior = false;
  double max_x_m = 0.0;
  for (std::size_t i = 1; i < r.poses.size(); ++i) {
    const double px = r.poses[i].translation().x();
    const double py = r.poses[i].translation().y();
    max_x_m = std::max(max_x_m, px);
    const double v_mps = std::hypot(px - r.poses[i - 1].translation().x(),
                                    py - r.poses[i - 1].translation().y()) /
                         0.02;
    if (std::hypot(px - 0.55, py) <= MpccController::kStopReleaseRadius_m &&
        v_mps <= MpccController::kStopReleaseSpeed_mps) {
      stopped_at_interior = true;
    }
  }
  EXPECT_TRUE(stopped_at_interior) << "max_x_m=" << max_x_m;
  EXPECT_GT(max_x_m, 0.49);
}

}  // namespace
}  // namespace frc::trajectory
