// sample(), EventCursor::advance(), Flip(sample), HolonomicFollower::step(),
// Trajectory::assign() within its reserve() and MakeStraightLine() into a
// reserved trajectory run in a control node's update() and must not
// allocate in real-time update() loops (REQ-RT-07).

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/test_fixtures.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/allocation_probe.h"

namespace frc::trajectory {
namespace {

using talos::testing::AllocationProbe;

// REQ-RT-06, REQ-DEV-20
// Guards: a control tick on a loaded trajectory (sample, marker cursor,
// follower step with integral and derivative terms on translation and heading
// in both frames, flip of one sample, rebuilding a reserved trajectory in both
// constant-acceleration and Hermite modes, and generating or refusing a
// straight line from the live pose into a reserved trajectory) allocates
// nothing; loading and construction may.
TEST(NoAllocationTest, ControlTickDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  const LoadResult loaded =
      LoadChoreoFile(testing::FixturePath("TALOS_TRAJECTORY_SPLITS_EVENTS"),
                     testing::kFixtureField);
  ASSERT_TRUE(loaded) << loaded.error;
  const Trajectory& trajectory = loaded.trajectory;
  FollowerConfig config;
  config.translation.ki = 0.5;
  config.translation.integral_limit = 1.0;
  config.translation.kd = 0.1;
  config.heading.ki = 0.3;
  config.heading.integral_limit = 1.0;
  config.heading.kd = 0.05;
  config.max_step_s = 0.04;  // two of its 20 ms steps
  HolonomicFollower follower(config);
  const FieldDimensions field{16.0, 8.0};

  double sink = 0;
  std::size_t events = 0;
  EventCursor cursor;
  Trajectory rebuilt;
  rebuilt.reserve(4);
  Trajectory hermite;
  hermite.reserve(4);
  std::vector<TrajectorySample> fresh(4);
  Trajectory line;
  line.reserve(kStraightLineSamples);
  Trajectory small_line;
  small_line.reserve(kStraightLineSamples - 1);
  const StraightLineLimits limits{2.0, 3.0, 3.0, 6.0};
  const StraightLineLimits bad_limits{0.0, 3.0, 3.0, 6.0};
  const talos::geometry::SE2<double> goal(
      2.0, talos::geometry::SE2<double>::Vector2(4, 3));
  const talos::geometry::SE2<double> nan_pose(
      0.0, talos::geometry::SE2<double>::Vector2(
               std::numeric_limits<double>::quiet_NaN(), 0.0));
  const talos::geometry::SE2<double> far_start(
      0.0, talos::geometry::SE2<double>::Vector2(-1e308, 0.0));
  const talos::geometry::SE2<double> far_end(
      0.0, talos::geometry::SE2<double>::Vector2(1e308, 0.0));
  std::size_t lines = 0;
  std::size_t refused_non_finite = 0;
  std::size_t refused_limits = 0;
  std::size_t refused_capacity = 0;
  std::size_t refused_unrepresentable = 0;
  AllocationProbe probe;
  probe.start();
  for (int tick = 0; tick < 300; ++tick) {
    const double t_s = 0.02 * tick - 0.5;
    const TrajectorySample reference = trajectory.sample(t_s);
    events += cursor.advance(trajectory, t_s).size();
    for (std::size_t i = 0; i < fresh.size(); ++i) {
      fresh[i] = reference;
      fresh[i].t_s = static_cast<double>(i);
    }
    rebuilt.assign(fresh);
    sink += rebuilt.sample(1.5).x_m;
    hermite.assign(fresh, Interpolation::kHermite);
    sink += hermite.sample(1.5).x_m;
    const talos::geometry::SE2<double> measured(
        reference.heading_rad + 0.01, talos::geometry::SE2<double>::Vector2(
                                          reference.x_m + 0.02, reference.y_m));
    const FollowerOutput out = follower.step(
        trajectory, t_s, measured, 0.02,
        tick % 2 == 0 ? SpeedsFrame::kRobot : SpeedsFrame::kField);
    sink += out.speeds.vx_mps + out.speeds.omega_radps +
            Flip(reference, AllianceFlip::kRotate, field).x_m;
    if (MakeStraightLine(measured, goal, limits, line)) ++lines;
    sink += line.sample(0.3).x_m;
    if (MakeStraightLine(nan_pose, goal, limits, line).error ==
            StraightLineError::kNonFinitePose &&
        line.empty()) {
      ++refused_non_finite;
    }
    if (MakeStraightLine(measured, goal, bad_limits, line).error ==
            StraightLineError::kInvalidLimits &&
        line.empty()) {
      ++refused_limits;
    }
    if (MakeStraightLine(measured, goal, limits, small_line).error ==
            StraightLineError::kCapacity &&
        small_line.empty()) {
      ++refused_capacity;
    }
    if (MakeStraightLine(far_start, far_end, limits, line).error ==
            StraightLineError::kUnrepresentable &&
        line.empty()) {
      ++refused_unrepresentable;
    }
  }
  const std::uint64_t allocations = probe.stop();
  EXPECT_EQ(allocations, 0U) << probe.sites();
  EXPECT_EQ(events, 2U);
  EXPECT_EQ(lines, 300U);
  EXPECT_EQ(refused_non_finite, 300U);
  EXPECT_EQ(refused_limits, 300U);
  EXPECT_EQ(refused_capacity, 300U);
  EXPECT_EQ(refused_unrepresentable, 300U);
  EXPECT_TRUE(std::isfinite(sink));
}

// REQ-RT-06, REQ-DEV-14, REQ-DEV-15
// Guards: per-tick SpatialPath::sample, project, SpatialEventCursor::advance,
// SwerveDynamicModel queries, MpccController::reset, and MpccController::step
// (both scalar-disk and SwerveDynamicModel modes, with corridor, circular
// obstacles, and a mid-path lateral shove) perform zero heap allocations.
TEST(NoAllocationTest, SpatialMpccAndDynamicModelDoNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .corridor_m = 0.25},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.3, .corridor_m = 0.20},
      {.x_m = 4.5,
       .y_m = 0.5,
       .yaw_rad = 0.0,
       .corridor_m = 0.25,
       .stop = true,
       .stop_dwell_s = 0.25},
  };
  const std::vector<SpatialZone> zones{
      {.s_start_m = 1.0, .s_end_m = 3.0, .corridor_m = 0.15},
  };
  const std::vector<SpatialObstacle> obstacles{
      {.x_m = 2.2, .y_m = 0.0, .radius_m = 0.40},
      {.x_m = 3.2, .y_m = 0.4, .radius_m = 0.30},
  };
  const std::vector<SpatialEventMarker> markers{
      {.name = "start", .s_m = 0.0, .action = "start intake"},
      {.name = "mid", .s_m = 2.0, .action = "do aim timeout 1.0"},
      {.name = "end", .s_m = 4.0, .action = "stop intake"},
  };
  const std::vector<SpatialGate> gates{
      {.name = "narrow_gate",
       .entry_x_m = 1.0,
       .entry_y_m = 0.0,
       .exit_x_m = 2.2,
       .exit_y_m = 0.0,
       .corridor_left_m = 0.22,
       .corridor_right_m = 0.12,
       .allowed_headings_rad = {0.0, 0.3},
       .heading_tolerance_rad = 0.08,
       .max_linear_mps = 2.5},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps, zones, obstacles,
                                                      markers, {}, 0.02, gates);

  SwerveDynamicModel dyn;
  dyn.mass_kg = 60.0;
  dyn.moment_of_inertia_kg_m2 = 6.0;
  dyn.traction_coefficient = 1.1;
  dyn.cg_height_m = 0.25;
  dyn.drive_motor = DriveMotorSpec::KrakenX60(6.75, 80.0, 40.0, 12.0, 0.0);
  dyn.battery = {12.6, 0.018, 4.0, 6.75, 15.0};
  dyn.Validate();
  SwerveDynamicModel dyn_coupled = dyn;
  dyn_coupled.cg_offset_x_m = 0.08;
  dyn_coupled.cg_offset_y_m = -0.04;
  dyn_coupled.drive_wheel_inertia_kg_m2 = 0.01;
  dyn_coupled.battery.internal_resistance_ohm = 0.08;
  dyn_coupled.Validate();
  BatteryVoltageEstimator voltage_est(dyn.battery, 2.0);

  MpccConfig scalar_cfg;
  MpccController scalar_ctrl(scalar_cfg);

  MpccConfig dyn_cfg;
  dyn_cfg.max_linear_mps = 4.5;
  dyn_cfg.dynamics = dyn;
  MpccController dyn_ctrl(dyn_cfg);

  MpccConfig lag_cfg = dyn_cfg;
  lag_cfg.delay_compensation_s = 0.04;
  lag_cfg.velocity_lag_compensation_s = 0.06;
  MpccController lag_ctrl(lag_cfg);

  SpatialEventCursor cursor(path);
  std::size_t fired_events = 0;
  double sink = 0.0;

  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;
  double s_hint = 0.0;

  AllocationProbe probe;
  probe.start();
  for (int tick = 0; tick < 120; ++tick) {
    if (tick == 40) {
      y += 0.80;  // mid-path lateral shove
    }
    const double s_proj = path.project(x, y, s_hint);
    s_hint = s_proj;
    const SpatialSample sp = path.sample(s_proj);
    sink += sp.x_m + sp.curvature_radpm;
    for (const SpatialStop& st : path.stops()) {
      sink += st.s_m + st.dwell_s;
    }
    cursor.advance(s_proj, [&](const SpatialEventMarker& m) {
      ++fired_events;
      sink += static_cast<double>(m.action.size());
    });

    const talos::geometry::SE2<double> pose(
        yaw, talos::geometry::SE2<double>::Vector2(x, y));
    const MpccOutput out_scalar = scalar_ctrl.step(
        path, pose, vx, vy, omega, 0.02,
        tick % 2 == 0 ? SpeedsFrame::kField : SpeedsFrame::kRobot);
    const MpccOutput out_dyn =
        dyn_ctrl.step(path, {.measured_pose = pose,
                             .measured_vx_mps = vx,
                             .measured_vy_mps = vy,
                             .measured_omega_radps = omega,
                             .cmd_dt_s = 0.02,
                             .output_frame = SpeedsFrame::kField,
                             .measured_frame = SpeedsFrame::kField,
                             .supply_voltage_v = 12.0});
    const MpccOutput out_lag =
        lag_ctrl.step(path, {.measured_pose = pose,
                             .measured_vx_mps = vx,
                             .measured_vy_mps = vy,
                             .measured_omega_radps = omega,
                             .cmd_dt_s = 0.02,
                             .output_frame = SpeedsFrame::kRobot,
                             .measured_frame = SpeedsFrame::kField,
                             .supply_voltage_v = 12.0});
    sink += out_scalar.vx_mps + out_dyn.vy_mps + out_lag.vx_mps;

    const ChassisAccel proj =
        dyn.ProjectAccelerationField(yaw, vx, vy, omega, 6.0, 4.0, 2.0, 11.8);
    const ChassisAccel proj_coupled = dyn_coupled.ProjectAccelerationField(
        yaw, vx, vy, omega, 100.0, 20.0, 5.0, 0.0);
    const WheelForce2D wf =
        ProjectDiskIntersectStrip(180.0, 90.0, 0.8, 0.6, 150.0, -200.0, 110.0);
    const double v_oc = voltage_est.update(11.4, 75.0, 0.02);
    std::array<double, SwerveDynamicModel::kMaxModules> dist_fx{};
    std::array<double, SwerveDynamicModel::kMaxModules> dist_fy{};
    const bool dist_ok =
        dyn.DistributeWrenchBody(120.0, -60.0, 25.0, dist_fx, dist_fy);
    const auto horizon = dyn_ctrl.predicted_horizon();
    sink +=
        proj.ax_mps2 + proj_coupled.ax_mps2 + wf.fx_n + wf.fy_n + v_oc +
        (dist_ok ? dist_fx[0] + dist_fy[0] : 0.0) +
        (horizon.empty() ? 0.0 : horizon[0].wheel_forces[0].fx_n) +
        (dyn.IsAccelerationFeasibleBody(vx, vy, omega, 1.0, 0.5, 0.2) ? 1.0
                                                                      : 0.0) +
        (dyn_coupled.IsAccelerationFeasibleBody(vx, vy, omega, 1.0, 0.5, 0.2)
             ? 1.0
             : 0.0);

    x += 0.5 * (vx + out_dyn.vx_mps) * 0.02;
    y += 0.5 * (vy + out_dyn.vy_mps) * 0.02;
    yaw = WrapAngle(yaw + 0.5 * (omega + out_dyn.omega_radps) * 0.02);
    vx = out_dyn.vx_mps;
    vy = out_dyn.vy_mps;
    omega = out_dyn.omega_radps;

    if (tick == 90) {
      scalar_ctrl.reset();
      dyn_ctrl.reset();
      lag_ctrl.reset();
      cursor.reset(path);
    }
  }
  const std::uint64_t allocations = probe.stop();
  EXPECT_EQ(allocations, 0U) << probe.sites();
  EXPECT_GT(fired_events, 0U);
  EXPECT_TRUE(std::isfinite(sink));
}

}  // namespace
}  // namespace frc::trajectory
