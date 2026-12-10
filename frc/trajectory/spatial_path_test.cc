// SpatialPath geometry, arc-length reparameterization, FromTrajectory Choreo
// conversion, .path.json schema parsing and fail-closed rejection, alliance
// flip double-flip identity, monotone projection on self-intersecting paths,
// and SpatialEventCursor firing order.

#include "frc/trajectory/spatial_path.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/spatial_path_eval.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/test_fixtures.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory {
namespace {

using testing::FixturePath;

// Guards: spline smoothness, exact arc-length parameterization (unit tangent
// speed), explicit tangent_rad adherence, continuous heading unwrapping across
// +-pi, zone corridor/speed tightening, and 1D forward-backward speed hints
// stopping at stop=true waypoints and at the final waypoint.
// REQ-DEV-13
TEST(SpatialPathTest, SplineSmoothnessArcLengthAndSpeedHints) {
  const std::vector<SpatialWaypoint> waypoints{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 3.0,
       .corridor_m = 0.30,
       .tangent_rad = 0.0},
      {.x_m = 2.0,
       .y_m = 1.0,
       .yaw_rad = -3.0,
       .corridor_m = 0.30,
       .tangent_rad = 0.0},
      {.x_m = 4.0,
       .y_m = 1.0,
       .yaw_rad = -3.0,
       .corridor_m = 0.20,
       .stop = true},
  };
  const std::vector<SpatialZone> zones{
      {.s_start_m = 1.0,
       .s_end_m = 2.5,
       .max_linear_mps = 1.5,
       .max_linear_accel_mps2 = 2.0,
       .corridor_m = 0.10},
  };
  const SpatialSpeedLimits limits{
      .max_linear_mps = 4.0,
      .max_linear_accel_mps2 = 4.0,
      .max_centripetal_accel_mps2 = 4.0,
  };
  const SpatialPath path =
      SpatialPath::FromWaypoints(waypoints, zones, {}, {}, limits, 0.02);

  ASSERT_FALSE(path.empty());
  const double total_len = path.total_length_m();
  EXPECT_GT(total_len, 4.2);
  EXPECT_GT(path.estimated_duration_s(), 0.5);
  EXPECT_TRUE(std::isfinite(path.estimated_duration_s()));

  // Endpoints match waypoints and explicit start tangent.
  const SpatialSample start = path.sample(0.0);
  const SpatialSample end = path.sample(total_len);
  EXPECT_NEAR(start.x_m, 0.0, 1e-6);
  EXPECT_NEAR(start.y_m, 0.0, 1e-6);
  EXPECT_NEAR(start.tangent_rad, 0.0, 1e-3);
  EXPECT_NEAR(end.x_m, 4.0, 1e-6);
  EXPECT_NEAR(end.y_m, 1.0, 1e-6);
  EXPECT_DOUBLE_EQ(end.speed_hint_mps, 0.0);

  // Arc-length step spacing matches Euclidean distance along the curve and
  // unwrapped heading moves continuously across +pi without a 2*pi jump.
  double accum_chord = 0.0;
  SpatialSample prev = start;
  const int steps = 200;
  for (int i = 1; i <= steps; ++i) {
    const double s = total_len * static_cast<double>(i) / steps;
    const SpatialSample cur = path.sample(s);
    accum_chord += std::hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
    EXPECT_LT(std::abs(cur.heading_rad - prev.heading_rad), 0.15);
    EXPECT_TRUE(std::isfinite(cur.curvature_radpm));
    prev = cur;
  }
  EXPECT_NEAR(accum_chord, total_len, 0.01);

  // Heading at the end is unwrapped past +pi (3.0 -> +3.283..., not -3.0).
  EXPECT_GT(end.heading_rad, std::numbers::pi);
  EXPECT_NEAR(WrapAngle(end.heading_rad - (-3.0)), 0.0, 1e-6);

  // Zone tightens speed, accel, and corridor inside [1.0, 2.5].
  const SpatialSample in_zone = path.sample(1.75);
  EXPECT_LE(in_zone.corridor_m, 0.10 + 1e-9);
  EXPECT_LE(in_zone.max_linear_mps, 1.5 + 1e-9);
  EXPECT_LE(in_zone.max_linear_accel_mps2, 2.0 + 1e-9);
  EXPECT_LE(in_zone.speed_hint_mps, 1.5 + 1e-9);

  // Outside the zone, original corridor and speed limits hold.
  const SpatialSample before_zone = path.sample(0.2);
  EXPECT_GT(before_zone.corridor_m, 0.25);
  EXPECT_DOUBLE_EQ(before_zone.max_linear_mps, 4.0);

  // Sample clamping on out-of-range and NaN inputs.
  EXPECT_DOUBLE_EQ(path.sample(-1.0).s_m, 0.0);
  EXPECT_DOUBLE_EQ(path.sample(total_len + 10.0).s_m, total_len);
  EXPECT_DOUBLE_EQ(path.sample(std::numeric_limits<double>::quiet_NaN()).s_m,
                   0.0);
}

// Guards: FromTrajectory preserves Choreo path geometry, curvature, continuous
// heading, and maps timed EventMarkers to exact arc lengths s(t_marker).
// REQ-DEV-13, REQ-DEV-14
TEST(SpatialPathTest, ConvertsChoreoTrajectoryAndMarkersToArcLength) {
  // Half circle fixture: continuous heading past pi, constant radius curvature.
  {
    const LoadResult loaded =
        LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_CURVE"));
    ASSERT_TRUE(loaded) << loaded.error;
    const SpatialPath sp = SpatialPath::FromTrajectory(loaded.trajectory, 0.20);
    ASSERT_FALSE(sp.empty());
    EXPECT_NEAR(sp.initial_pose().translation().x(),
                loaded.trajectory.initial_pose().translation().x(), 1e-4);
    EXPECT_NEAR(sp.initial_pose().translation().y(),
                loaded.trajectory.initial_pose().translation().y(), 1e-4);
    EXPECT_NEAR(sp.final_pose().translation().x(),
                loaded.trajectory.final_pose().translation().x(), 1e-4);
    EXPECT_NEAR(sp.final_pose().translation().y(),
                loaded.trajectory.final_pose().translation().y(), 1e-4);
    EXPECT_GT(sp.total_length_m(), 1.0);
    // Midpoint curvature is non-zero and consistent across the arc.
    const double k_mid = sp.sample(0.5 * sp.total_length_m()).curvature_radpm;
    EXPECT_GT(std::abs(k_mid), 0.1);
  }

  // Splits + events fixture: timed markers map monotonically to arc lengths.
  {
    const LoadResult loaded =
        LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_SPLITS_EVENTS"));
    ASSERT_TRUE(loaded) << loaded.error;
    const SpatialPath sp = SpatialPath::FromTrajectory(loaded.trajectory, 0.25);
    ASSERT_EQ(sp.events().size(), loaded.trajectory.events().size());
    for (std::size_t i = 0; i < sp.events().size(); ++i) {
      const EventMarker& timed = loaded.trajectory.events()[i];
      const SpatialEventMarker& spatial = sp.events()[i];
      EXPECT_EQ(spatial.name, timed.name);
      EXPECT_GE(spatial.s_m, 0.0);
      EXPECT_LE(spatial.s_m, sp.total_length_m());
      // Pose at spatial.s_m matches pose at timed.t_s.
      const TrajectorySample ts = loaded.trajectory.sample(timed.t_s);
      const SpatialSample ss = sp.sample(spatial.s_m);
      EXPECT_NEAR(ss.x_m, ts.x_m, 0.02);
      EXPECT_NEAR(ss.y_m, ts.y_m, 0.02);
    }
  }
  // Consistent kMaxCoordinate_m guard shared with
  // SpatialPathSpecFromTrajectory.
  {
    const Trajectory oob(
        {{.t_s = 0.0, .x_m = 0.0, .y_m = 0.0},
         {.t_s = 1.0, .x_m = kMaxCoordinate_m + 1.0, .y_m = 0.0}});
    EXPECT_THROW((void)SpatialPath::FromTrajectory(oob, 0.25),
                 std::invalid_argument);
  }
}

// Guards: version-1 .path.json parses waypoints, zones (both m and frac),
// obstacles, and markers (at_s_m, at_frac, at_distance_before_end_m), and
// refuses bad versions, unknown keys, missing/duplicate position keys,
// out-of-range coordinates, non-finite values, and invalid JSON without
// throwing.
// REQ-DEV-13
TEST(SpatialPathTest, JsonLoaderValidAndFailClosedErrors) {
  constexpr std::string_view kValid = R"({
    "version": 1,
    "name": "straight_with_features",
    "waypoints": [
      {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "corridor_m": 0.30, "tangent_rad": 0.0},
      {"x_m": 4.0, "y_m": 0.0, "yaw_rad": 1.57079632679, "corridor_m": 0.20, "stop": true}
    ],
    "zones": [
      {"s_start_frac": 0.25, "s_end_m": 3.0, "max_linear_mps": 1.8, "corridor_m": 0.12}
    ],
    "obstacles": [
      {"x_m": 2.0, "y_m": 0.5, "radius_m": 0.35}
    ],
    "markers": [
      {"name": "start_intake", "at_s_m": 0.0},
      {"name": "midpoint", "at_frac": 0.5},
      {"name": "prep_score", "at_distance_before_end_m": 0.5}
    ]
  })";

  const SpatialPathLoadResult ok = ParseSpatialPath(kValid, "valid.path.json");
  ASSERT_TRUE(ok) << ok.error;
  EXPECT_NEAR(ok.path.total_length_m(), 4.0, 1e-4);
  ASSERT_EQ(ok.path.obstacles().size(), 1U);
  EXPECT_DOUBLE_EQ(ok.path.obstacles()[0].radius_m, 0.35);
  ASSERT_EQ(ok.path.events().size(), 3U);
  EXPECT_EQ(ok.path.events()[0].name, "start_intake");
  EXPECT_NEAR(ok.path.events()[0].s_m, 0.0, 1e-6);
  EXPECT_EQ(ok.path.events()[1].name, "midpoint");
  EXPECT_NEAR(ok.path.events()[1].s_m, 2.0, 1e-4);
  EXPECT_EQ(ok.path.events()[2].name, "prep_score");
  EXPECT_NEAR(ok.path.events()[2].s_m, 3.5, 1e-4);
  EXPECT_NEAR(ok.path.sample(2.0).max_linear_mps, 1.8, 1e-9);
  EXPECT_NEAR(ok.path.sample(2.0).corridor_m, 0.12, 1e-9);

  // Fail-closed error cases.
  const std::vector<std::pair<std::string_view, std::string_view>> bad_cases{
      {"bad json", "{not json"},
      {"missing version",
       R"({"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":1,"y_m":0,"yaw_rad":0}]})"},
      {"wrong version 2",
       R"({"version":2,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":1,"y_m":0,"yaw_rad":0}]})"},
      {"fractional version",
       R"({"version":1.5,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":1,"y_m":0,"yaw_rad":0}]})"},
      {"one waypoint",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0}]})"},
      {"coord out of range",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":150,"y_m":0,"yaw_rad":0}]})"},
      {"negative corridor",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"corridor_m":-0.1},{"x_m":1,"y_m":0,"yaw_rad":0}]})"},
      {"multiple marker position keys",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"markers":[{"name":"dup","at_s_m":0.5,"at_frac":0.5}]})"},
      {"no marker position key",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"markers":[{"name":"none"}]})"},
      {"duplicate zone start keys",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"zones":[{"s_start_m":0,"s_start_frac":0,"s_end_m":1}]})"},
      {"unknown waypoint key",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"bogus":1},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"non-positive obstacle radius",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"obstacles":[{"x_m":1,"y_m":0,"radius_m":0}]})"},
      {"duplicate top-level key",
       R"({"version":1,"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"duplicate nested waypoint key",
       R"({"version":1,"waypoints":[{"x_m":0,"x_m":1,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"corridor below minimum bound",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"corridor_m":1e-6},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"speed above maximum bound",
       R"({"version":1,"default_max_speed_mps":1e7,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"angle above maximum bound",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":1e7},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"radius below minimum bound",
       R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"obstacles":[{"x_m":1,"y_m":0,"radius_m":1e-6}]})"},
      {"sample_spacing_m below 5 mm floor",
       R"({"version":1,"sample_spacing_m":0.00002,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
      {"sample_spacing_m just below 5 mm floor",
       R"({"version":1,"sample_spacing_m":0.0049,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})"},
  };
  for (const auto& [label, doc] : bad_cases) {
    SCOPED_TRACE(label);
    const SpatialPathLoadResult bad = ParseSpatialPath(doc, "bad.path.json");
    EXPECT_FALSE(bad);
    EXPECT_TRUE(bad.path.empty());
    EXPECT_TRUE(bad.error.starts_with("bad.path.json: "));
    EXPECT_LE(bad.error.size(), std::string("bad.path.json: ").size() + 200U);
  }

  // Missing file fails cleanly without throwing.
  const SpatialPathLoadResult missing =
      LoadSpatialPathFile("/nonexistent/talos_spatial_path_missing.path.json");
  EXPECT_FALSE(missing);
  EXPECT_FALSE(missing.error.empty());

  // Enforce kMinSampleSpacing_m (0.005 m) in FromWaypoints, FromSpec, and
  // ParseSpatialPathSpec so project()'s 2 m window stays bounded <= 400
  // segments (RULES.md 3).
  const std::vector<SpatialWaypoint> two_wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  EXPECT_THROW(
      (void)SpatialPath::FromWaypoints(two_wps, {}, {}, {}, {}, 0.00002),
      std::invalid_argument);
  EXPECT_THROW(
      (void)SpatialPath::FromWaypoints(two_wps, {}, {}, {}, {}, 0.0049),
      std::invalid_argument);
  EXPECT_NO_THROW((void)SpatialPath::FromWaypoints(two_wps, {}, {}, {}, {},
                                                   kMinSampleSpacing_m));
  SpatialPathSpec fine_spec;
  fine_spec.sample_spacing_m = 0.00002;
  fine_spec.waypoints = {
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  EXPECT_THROW((void)SpatialPath::FromSpec(fine_spec), std::invalid_argument);
  fine_spec.sample_spacing_m = kMinSampleSpacing_m;
  EXPECT_NO_THROW((void)SpatialPath::FromSpec(fine_spec));
  EXPECT_TRUE(ParseSpatialPathSpec(
      R"({"version":1,"sample_spacing_m":0.005,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      "min_spacing.path.json"));
}

// Guards: AllianceFlip::kRotate preserves curvature and double-flips to the
// original pose/tangent/curvature/obstacles; AllianceFlip::kMirror negates
// curvature and dheading_ds and double-flips identically to the original.
// REQ-DEV-14
TEST(SpatialPathTest, AllianceFlipSymmetryAndDoubleFlipIdentity) {
  const std::vector<SpatialWaypoint> waypoints{
      {.x_m = 1.0, .y_m = 1.5, .yaw_rad = 0.25, .tangent_rad = 0.0},
      {.x_m = 3.0, .y_m = 2.5, .yaw_rad = 1.10},
      {.x_m = 4.5, .y_m = 1.2, .yaw_rad = -0.40},
  };
  const std::vector<SpatialObstacle> obstacles{
      {.x_m = 2.5, .y_m = 2.0, .radius_m = 0.35},
  };
  const std::vector<SpatialEventMarker> markers{
      {.name = "mid", .s_m = 1.5},
  };
  const SpatialPath orig =
      SpatialPath::FromWaypoints(waypoints, {}, obstacles, markers);
  const FieldDimensions field{.length_m = 16.0, .width_m = 8.0};

  for (const AllianceFlip flip :
       {AllianceFlip::kRotate, AllianceFlip::kMirror}) {
    const SpatialPath once = orig.flipped(flip, field);
    const SpatialPath twice = once.flipped(flip, field);

    EXPECT_DOUBLE_EQ(once.total_length_m(), orig.total_length_m());
    ASSERT_EQ(once.events().size(), 1U);
    EXPECT_DOUBLE_EQ(once.events()[0].s_m, 1.5);
    ASSERT_EQ(once.obstacles().size(), 1U);
    EXPECT_NEAR(once.obstacles()[0].x_m, field.length_m - 2.5, 1e-12);
    if (flip == AllianceFlip::kRotate) {
      EXPECT_NEAR(once.obstacles()[0].y_m, field.width_m - 2.0, 1e-12);
    } else {
      EXPECT_NEAR(once.obstacles()[0].y_m, 2.0, 1e-12);
    }

    const double s_mid = 0.45 * orig.total_length_m();
    const SpatialSample a = orig.sample(s_mid);
    const SpatialSample b = once.sample(s_mid);
    const SpatialSample c = twice.sample(s_mid);

    if (flip == AllianceFlip::kRotate) {
      EXPECT_NEAR(b.curvature_radpm, a.curvature_radpm, 1e-12);
      EXPECT_NEAR(b.dheading_ds, a.dheading_ds, 1e-12);
      EXPECT_NEAR(WrapAngle(b.tangent_rad - (a.tangent_rad + std::numbers::pi)),
                  0.0, 1e-12);
    } else {
      EXPECT_NEAR(b.curvature_radpm, -a.curvature_radpm, 1e-12);
      EXPECT_NEAR(b.dheading_ds, -a.dheading_ds, 1e-12);
      EXPECT_NEAR(WrapAngle(b.tangent_rad - (std::numbers::pi - a.tangent_rad)),
                  0.0, 1e-12);
    }

    // Double-flip identity.
    EXPECT_NEAR(c.x_m, a.x_m, 1e-11);
    EXPECT_NEAR(c.y_m, a.y_m, 1e-11);
    EXPECT_NEAR(WrapAngle(c.heading_rad - a.heading_rad), 0.0, 1e-11);
    EXPECT_NEAR(WrapAngle(c.tangent_rad - a.tangent_rad), 0.0, 1e-11);
    EXPECT_NEAR(c.curvature_radpm, a.curvature_radpm, 1e-11);
    EXPECT_NEAR(c.dheading_ds, a.dheading_ds, 1e-11);
    EXPECT_NEAR(twice.obstacles()[0].x_m, obstacles[0].x_m, 1e-11);
    EXPECT_NEAR(twice.obstacles()[0].y_m, obstacles[0].y_m, 1e-11);
  }
}

// Guards: monotone local project() with golden-section refinement stays on the
// active leg of self-intersecting out-and-back and figure-8 paths to < 0.5 mm
// and never jumps across legs.
// REQ-DEV-15
TEST(SpatialPathTest, MonotoneProjectionOnSelfIntersectingPaths) {
  // 1. Out-and-back: (0,0) -> (2,0, stop) -> (0,0, stop), total length 4.0 m.
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
    };
    const SpatialPath path = SpatialPath::FromWaypoints(wps);
    EXPECT_NEAR(path.total_length_m(), 4.0, 1e-5);

    // Outbound leg at x = 1.60 with hint = 1.55 must NOT jump to return leg
    // (s = 2.40 is also at (1.60, 0) and within forward_window = 1.5 m!).
    const double s_out = path.project(1.60, 0.05, 1.55);
    EXPECT_NEAR(s_out, 1.60, 5e-4);

    // Sub-millimeter accuracy at non-grid point x = 1.2345 m.
    const double s_fine = path.project(1.2345, 0.12, 1.20);
    EXPECT_NEAR(s_fine, 1.2345, 5e-4);

    // After reaching turnaround (hint = 2.00) and stepping onto return leg
    // x = 1.90 -> s = 2.10, NOT backward to 1.90.
    const double s_turn = path.project(1.90, 0.0, 2.00);
    EXPECT_NEAR(s_turn, 2.10, 5e-4);

    // Return leg at x = 1.00 with hint = 2.95 stays on return leg s = 3.00.
    const double s_ret = path.project(1.00, -0.03, 2.95);
    EXPECT_NEAR(s_ret, 3.00, 5e-4);
  }

  // 2. Figure-8 crossing itself at (2, 0).
  {
    const std::vector<SpatialWaypoint> wps{
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.0},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 0.785398},
        {.x_m = 4.0, .y_m = 1.5, .yaw_rad = 0.0, .tangent_rad = 0.0},
        {.x_m = 4.0, .y_m = -1.5, .yaw_rad = 0.0, .tangent_rad = 3.14159265},
        {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 2.356194},
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .tangent_rad = 3.14159265},
    };
    const SpatialPath fig8 = SpatialPath::FromWaypoints(wps);
    double s_hint = 0.0;
    const int kWalk = 250;
    for (int i = 0; i <= kWalk; ++i) {
      const double s_true = fig8.total_length_m() * i / kWalk;
      const SpatialSample pt = fig8.sample(s_true);
      const double s_proj = fig8.project(pt.x_m, pt.y_m, s_hint);
      EXPECT_NEAR(s_proj, s_true, 2e-3);
      s_hint = s_proj;
    }
  }
}

// Guards: SpatialEventCursor fires markers at s=0 on first tick, mid-path
// markers in s_m order without duplicates even if progress steps backward, and
// end marker at s=L.
// REQ-DEV-14
TEST(SpatialPathTest, EventCursorFiresStartMidAndEndExactlyOnce) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 3.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const std::vector<SpatialEventMarker> markers{
      {.name = "end", .s_m = 3.0},
      {.name = "start", .s_m = 0.0},
      {.name = "mid_b", .s_m = 1.5},
      {.name = "mid_a", .s_m = 1.5},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps, {}, {}, markers);

  SpatialEventCursor cursor(path);
  std::vector<std::string> fired;
  auto collect = [&](const SpatialEventMarker& m) { fired.push_back(m.name); };

  // s = 0.0 fires start marker immediately.
  cursor.advance(0.0, collect);
  ASSERT_EQ(fired.size(), 1U);
  EXPECT_EQ(fired[0], "start");

  // Repeated or backward progress never re-fires.
  cursor.advance(0.0, collect);
  cursor.advance(0.5, collect);
  cursor.advance(0.2, collect);
  EXPECT_EQ(fired.size(), 1U);

  // Advancing past 1.5 fires both mid markers in original tie order.
  cursor.advance(2.0, collect);
  ASSERT_EQ(fired.size(), 3U);
  EXPECT_EQ(fired[1], "mid_b");
  EXPECT_EQ(fired[2], "mid_a");

  // NaN does nothing; reaching s = L fires the end marker.
  cursor.advance(std::numeric_limits<double>::quiet_NaN(), collect);
  EXPECT_EQ(fired.size(), 3U);
  cursor.advance(path.total_length_m(), collect);
  ASSERT_EQ(fired.size(), 4U);
  EXPECT_EQ(fired[3], "end");

  // Reset replays from the start.
  fired.clear();
  cursor.reset(path);
  cursor.advance(path.total_length_m(), collect);
  EXPECT_EQ(fired.size(), 4U);
}

// Guards: canonical `.path.json` v1 serialization is byte-for-byte idempotent
// under Serialize(Parse(Serialize(s))) == Serialize(s), keeps 1-waypoint edits
// to a 1-line diff, and accepts Studio v1 schema aliases while rejecting
// duplicate conflicting aliases.
// REQ-DEV-13
TEST(SpatialPathTest, CanonicalJsonSerializationRoundTripsByteForByte) {
  SpatialPathSpec spec;
  spec.name = "canonical_auto_path";
  spec.sample_spacing_m = 0.025;
  spec.default_corridor_m = 0.22;
  spec.default_max_speed_mps = 3.8;
  spec.default_max_accel_mps2 = 4.5;
  spec.waypoints = {
      {.x_m = 1.25,
       .y_m = 2.5,
       .yaw_rad = 0.0,
       .corridor_m = 0.2,
       .tangent_rad = 0.0,
       .tangent_strength = 1.15,
       .stop = false,
       .provenance = WaypointProvenance{.source = "live_pose",
                                        .timestamp_iso = "2026-04-01T12:00:00Z",
                                        .pose_std_m = 0.015}},
      {.x_m = 3.5,
       .y_m = 3.125,
       .yaw_rad = 0.7854,
       .stop = true,
       .stop_dwell_s = 0.25},
      {.x_m = 5.0, .y_m = 2.0, .yaw_rad = -0.5, .tangent_rad = -0.35},
  };
  spec.zones = {
      {.name = "precision_zone",
       .s_start_m = 0.5,
       .s_end_m = 2.0,
       .max_linear_mps = 1.75,
       .max_linear_accel_mps2 = 2.5,
       .corridor_m = 0.12},
  };
  spec.obstacles = {
      {.x_m = 2.5, .y_m = 4.0, .radius_m = 0.45, .name = "pillar"},
  };
  spec.events = {
      {.name = "intake_down", .s_m = 0.4, .action = "start intake"},
      {.name = "prep_score", .s_m = 2.2, .action = "do aim"},
  };

  const std::string json1 = SerializeSpatialPathSpec(spec);
  const SpatialPathSpecLoadResult parsed =
      ParseSpatialPathSpec(json1, "canonical.path.json");
  ASSERT_TRUE(parsed) << parsed.error;
  const std::string json2 = SerializeSpatialPathSpec(parsed.spec);
  EXPECT_EQ(json1, json2);

  // Editing one waypoint changes exactly one line in the canonical output.
  SpatialPathSpec edited = parsed.spec;
  edited.waypoints[1].y_m += 0.25;
  const std::string json_edited = SerializeSpatialPathSpec(edited);
  auto split_lines = [](const std::string& s) {
    std::vector<std::string> lines;
    std::size_t start = 0;
    while (start < s.size()) {
      const std::size_t end = s.find('\n', start);
      if (end == std::string::npos) {
        lines.push_back(s.substr(start));
        break;
      }
      lines.push_back(s.substr(start, end - start));
      start = end + 1;
    }
    return lines;
  };
  const auto lines_a = split_lines(json1);
  const auto lines_b = split_lines(json_edited);
  ASSERT_EQ(lines_a.size(), lines_b.size());
  int diff_lines = 0;
  for (std::size_t i = 0; i < lines_a.size(); ++i) {
    if (lines_a[i] != lines_b[i]) ++diff_lines;
  }
  EXPECT_EQ(diff_lines, 1);

  // Studio-style alias keys parse cleanly into the same canonical structure.
  const std::string studio_json = R"({
    "version": 1,
    "name": "studio_alias",
    "waypoints": [
      {"x_m": 0.0, "y_m": 0.0, "heading_rad": 0.0},
      {"x_m": 3.0, "y_m": 0.0, "heading_rad": 1.0}
    ],
    "zones": [
      {"name": "slow", "s_start_m": 0.5, "s_end_m": 2.0,
       "max_speed_mps": 1.5, "max_accel_mps2": 2.0, "corridor_m": 0.15}
    ],
    "obstacles": [{"name": "post", "x_m": 1.5, "y_m": 1.0, "radius_m": 0.3}],
    "events": [{"name": "shoot", "s_m": 1.5, "action": "do fire"}]
  })";
  const SpatialPathSpecLoadResult studio_parsed =
      ParseSpatialPathSpec(studio_json, "studio.path.json");
  ASSERT_TRUE(studio_parsed) << studio_parsed.error;
  EXPECT_EQ(studio_parsed.spec.events.size(), 1U);
  EXPECT_EQ(studio_parsed.spec.events[0].action, "do fire");
  EXPECT_DOUBLE_EQ(*studio_parsed.spec.zones[0].max_linear_mps, 1.5);
  EXPECT_EQ(studio_parsed.spec.obstacles[0].name, "post");

  // Conflicting aliases on the same object are rejected.
  const std::string conflict_yaw = R"({
    "version": 1,
    "waypoints": [
      {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "heading_rad": 0.0},
      {"x_m": 2.0, "y_m": 0.0, "yaw_rad": 0.0}
    ]
  })";
  EXPECT_FALSE(ParseSpatialPathSpec(conflict_yaw, "conflict.path.json"));

  // Boundary values (tiny positive 1e-5, large 1e5, and fractional/end markers
  // on non-exact diagonal waypoint coordinates) survive Parse -> Serialize ->
  // Parse -> Serialize byte-for-byte with %.6f formatting.
  const std::string edge_json = R"({
    "version": 1,
    "name": "edge_roundtrip",
    "sample_spacing_m": 0.01,
    "default_corridor_m": 0.00001,
    "default_max_speed_mps": 100000,
    "default_max_accel_mps2": 0.0001,
    "waypoints": [
      {"x_m": 0, "y_m": 0, "yaw_rad": 0, "corridor_m": 0.00001},
      {"x_m": 1.1234567, "y_m": 1.1234567, "yaw_rad": 0.5}
    ],
    "zones": [
      {"s_start_frac": 0.0, "s_end_frac": 1.0, "corridor_m": 0.00001}
    ],
    "obstacles": [
      {"x_m": 0.5, "y_m": 0.5, "radius_m": 0.00001}
    ],
    "markers": [
      {"name": "end_frac", "at_frac": 1.0},
      {"name": "end_dist", "at_distance_before_end_m": 0.0}
    ]
  })";
  const SpatialPathSpecLoadResult edge1 =
      ParseSpatialPathSpec(edge_json, "edge.path.json");
  ASSERT_TRUE(edge1) << edge1.error;
  const std::string edge_ser1 = SerializeSpatialPathSpec(edge1.spec);
  const SpatialPathSpecLoadResult edge2 =
      ParseSpatialPathSpec(edge_ser1, "edge_ser1.path.json");
  ASSERT_TRUE(edge2) << edge2.error;
  EXPECT_EQ(edge_ser1, SerializeSpatialPathSpec(edge2.spec));
}

// Guards: EvaluateSpatialPath computes dynamic speed profile, asymmetric
// FL/FR vs RL/RR wheel grip under cg_height_m weight transfer, sagged bus
// voltage, obstacle clearances/collisions, and event marker field poses.
// REQ-DEV-15
TEST(SpatialPathTest, EvaluateSpatialPathComputesWheelGripVoltageAndClearance) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .tangent_rad = 0.0,
       .stop = true},
      {.x_m = 2.5, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 4.5, .y_m = 1.5, .yaw_rad = 0.5, .tangent_rad = 0.0},
  };
  const std::vector<SpatialObstacle> obstacles{
      {.x_m = 2.0, .y_m = 0.8, .radius_m = 0.30, .name = "clear_obs"},
      {.x_m = 1.0, .y_m = 0.05, .radius_m = 0.25, .name = "hit_obs"},
  };
  const std::vector<SpatialEventMarker> markers{
      {.name = "launch", .s_m = 0.0},
      {.name = "mid", .s_m = 2.0},
  };
  const SpatialPath path =
      SpatialPath::FromWaypoints(wps, {}, obstacles, markers,
                                 {.max_linear_mps = 5.0,
                                  .max_linear_accel_mps2 = 9.0,
                                  .max_centripetal_accel_mps2 = 9.0});

  SwerveDynamicModel model;
  model.mass_kg = 60.0;
  model.moment_of_inertia_kg_m2 = 6.0;
  model.traction_coefficient = 1.1;
  model.cg_height_m = 0.25;
  model.drive_motor = DriveMotorSpec::KrakenX60(6.75, 80.0, 40.0, 12.0, 0.0);
  model.battery = {12.6, 0.018, 4.0, 6.75, 0.0};
  model.Validate();

  const SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
  EXPECT_GT(eval.duration_s, 1.0);
  EXPECT_NEAR(eval.total_length_m, path.total_length_m(), 1e-9);
  ASSERT_EQ(eval.samples.size(), path.samples().size());
  EXPECT_DOUBLE_EQ(eval.samples.front().speed_mps, 0.0);
  EXPECT_DOUBLE_EQ(eval.samples.back().speed_mps, 0.0);
  EXPECT_GT(eval.max_actual_speed_mps, 2.5);
  EXPECT_GT(eval.max_wheel_grip, 0.5);
  // Exact dynamic feasibility search keeps every wheel within physical traction
  // even across curves and weight transfer.
  EXPECT_LE(eval.max_wheel_grip, 1.0 + 1e-3);

  // With traction_margin = 0.90, physical wheel_grip (||f_i|| / (mu * N_i))
  // stays within the 0.90 margin without double-dividing by traction_margin.
  SwerveDynamicModel margin_model = model;
  margin_model.traction_margin = 0.90;
  margin_model.Validate();
  const SpatialPathEvaluation margin_eval =
      EvaluateSpatialPath(path, margin_model);
  EXPECT_LE(margin_eval.max_wheel_grip, 0.90 + 1e-3);
  EXPECT_GT(margin_eval.max_wheel_grip, 0.70);

  // During initial forward acceleration (sample ~3), front wheels unload under
  // cg_height_m = 0.25 so front grip utilization strictly exceeds rear grip.
  ASSERT_GT(eval.samples.size(), 10U);
  const SpatialEvalSample& launch_sample = eval.samples[3];
  EXPECT_GT(launch_sample.wheel_grip[0], launch_sample.wheel_grip[2] * 1.3);
  EXPECT_GT(launch_sample.wheel_grip[1], launch_sample.wheel_grip[3] * 1.3);
  // Bus voltage sags below resting voltage during acceleration.
  double min_voltage = 16.0;
  for (const SpatialEvalSample& s : eval.samples) {
    min_voltage = std::min(min_voltage, s.voltage_v);
  }
  EXPECT_LT(min_voltage, model.resting_supply_voltage_v() - 0.3);

  // Obstacles: clear_obs does not collide, hit_obs collides with negative
  // clearance.
  ASSERT_EQ(eval.obstacles.size(), 2U);
  EXPECT_EQ(eval.obstacles[0].name, "clear_obs");
  EXPECT_FALSE(eval.obstacles[0].collided);
  EXPECT_GT(eval.obstacles[0].min_clearance_m, 0.2);
  EXPECT_EQ(eval.obstacles[1].name, "hit_obs");
  EXPECT_TRUE(eval.obstacles[1].collided);
  EXPECT_LT(eval.obstacles[1].min_clearance_m, 0.0);

  // Markers match path.sample(s_m) poses.
  ASSERT_EQ(eval.markers.size(), 2U);
  EXPECT_EQ(eval.markers[0].name, "launch");
  EXPECT_NEAR(eval.markers[0].x_m, 0.0, 1e-6);
  EXPECT_EQ(eval.markers[1].name, "mid");
  EXPECT_NEAR(eval.markers[1].x_m, path.sample(2.0).x_m, 1e-9);
  EXPECT_NEAR(eval.markers[1].y_m, path.sample(2.0).y_m, 1e-9);
}

// Guards: SpatialPath::id() is 0 for an empty path and strictly monotonically
// increasing across every non-empty construction (FromWaypoints, FromSpec,
// FromTrajectory, flipped), even for identical inputs.
// REQ-DEV-13, REQ-DEV-14
TEST(SpatialPathTest, MonotonicGenerationIdAcrossAllConstructors) {
  const SpatialPath empty;
  EXPECT_EQ(empty.id(), 0U);

  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath p1 = SpatialPath::FromWaypoints(wps);
  const SpatialPath p2 = SpatialPath::FromWaypoints(wps);
  EXPECT_GT(p1.id(), 0U);
  EXPECT_GT(p2.id(), p1.id());

  SpatialPathSpec spec;
  spec.waypoints = {
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath p3 = SpatialPath::FromSpec(spec);
  EXPECT_GT(p3.id(), p2.id());

  const LoadResult loaded =
      LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_CURVE"));
  ASSERT_TRUE(loaded) << loaded.error;
  const SpatialPath p4 = SpatialPath::FromTrajectory(loaded.trajectory, 0.25);
  EXPECT_GT(p4.id(), p3.id());

  const FieldDimensions field{.length_m = 16.0, .width_m = 8.0};
  const SpatialPath p5 = p4.flipped(AllianceFlip::kRotate, field);
  EXPECT_GT(p5.id(), p4.id());
  const SpatialPath empty_flipped = empty.flipped(AllianceFlip::kRotate, field);
  EXPECT_EQ(empty_flipped.id(), 0U);
}

// Guards: ParseSpatialPathSpec and ParseSpatialPath never crash, never throw
// uncaught exceptions, always bound error strings to <= 256 bytes, and never
// accept malformed schemas across 600+ seeded mutated, truncated, deeply
// nested, unicode/control-char, duplicate-key, extreme-number, and random
// JSON inputs.
// REQ-DEV-13
TEST(SpatialPathTest,
     JsonParserFuzzAndMalformedInputsNeverCrashOrAcceptBadSchema) {
  constexpr std::string_view kSource = "fuzz.path.json";
  constexpr std::size_t kMaxErrorBytes = 256U;
  const std::string valid_seed = R"({
    "version": 1,
    "name": "seed_path",
    "sample_spacing_m": 0.05,
    "default_corridor_m": 0.25,
    "default_max_speed_mps": 4.0,
    "default_max_accel_mps2": 4.0,
    "waypoints": [
      {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "corridor_m": 0.25, "tangent_rad": 0.0, "tangent_strength": 1.0, "provenance": {"source": "live", "timestamp_iso": "2026-04-01T00:00:00Z", "pose_std_m": 0.01}},
      {"x_m": 3.0, "y_m": 1.0, "yaw_rad": 0.5, "stop": true, "stop_dwell_s": 0.1}
    ],
    "zones": [
      {"name": "z1", "s_start_m": 0.5, "s_end_m": 2.0, "max_linear_mps": 2.0, "max_linear_accel_mps2": 2.5, "corridor_m": 0.15}
    ],
    "obstacles": [
      {"name": "o1", "x_m": 1.5, "y_m": 1.0, "radius_m": 0.3}
    ],
    "events": [
      {"name": "e1", "s_m": 1.0, "action": "do aim"}
    ]
  })";
  ASSERT_TRUE(ParseSpatialPathSpec(valid_seed, kSource));
  ASSERT_TRUE(ParseSpatialPath(valid_seed, kSource));

  std::size_t total_inputs = 0;
  auto check_input = [&](std::string_view doc, bool must_reject,
                         std::string_view label) {
    ++total_inputs;
    SpatialPathSpecLoadResult spec_res;
    SpatialPathLoadResult path_res;
    EXPECT_NO_THROW(spec_res = ParseSpatialPathSpec(doc, kSource)) << label;
    EXPECT_NO_THROW(path_res = ParseSpatialPath(doc, kSource)) << label;
    if (must_reject) {
      EXPECT_FALSE(spec_res) << label;
      EXPECT_FALSE(path_res) << label;
    }
    if (!spec_res) {
      EXPECT_TRUE(spec_res.error.starts_with("fuzz.path.json: ")) << label;
      EXPECT_LE(spec_res.error.size(), kMaxErrorBytes) << label;
    } else {
      // Any input accepted by ParseSpatialPathSpec must build a valid
      // SpatialPath and round-trip cleanly through canonical serialization.
      ASSERT_TRUE(path_res) << label << ": " << path_res.error;
      std::string ser;
      EXPECT_NO_THROW(ser = SerializeSpatialPathSpec(spec_res.spec)) << label;
      const SpatialPathSpecLoadResult reparsed =
          ParseSpatialPathSpec(ser, kSource);
      EXPECT_TRUE(reparsed) << label << ": " << reparsed.error;
    }
    if (!path_res) {
      EXPECT_TRUE(path_res.path.empty()) << label;
      EXPECT_TRUE(path_res.error.starts_with("fuzz.path.json: ")) << label;
      EXPECT_LE(path_res.error.size(), kMaxErrorBytes) << label;
    }
  };

  // 1. Deeply nested containers (objects and arrays beyond
  // kMaxJsonNestingDepth).
  for (const std::size_t depth : {32U, 64U, 65U, 128U, 512U, 2000U}) {
    std::string nested_arr(depth, '[');
    nested_arr.append("0");
    nested_arr.append(depth, ']');
    check_input(nested_arr, /*must_reject=*/true, "nested_array");

    std::string nested_obj;
    nested_obj.reserve(depth * 6U + 4U);
    for (std::size_t i = 0; i < depth; ++i) nested_obj += "{\"a\":";
    nested_obj += "1";
    nested_obj.append(depth, '}');
    check_input(nested_obj, /*must_reject=*/true, "nested_object");
  }

  // 2. Duplicate keys across all object levels (including Unicode-escaped
  // keys).
  const std::vector<std::string> duplicate_key_docs{
      R"({"version":1,"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"ver\u0073ion":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"x\u005fm":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"zones":[{"s_start_m":0,"s_start_m":0.1,"s_end_m":1}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"obstacles":[{"x_m":1,"y_m":0,"radius_m":0.3,"radius_m":0.4}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"a","name":"b","s_m":0.5}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"provenance":{"source":"a","source":"b","timestamp_iso":"","pose_std_m":0}},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
  };
  for (const std::string& doc : duplicate_key_docs) {
    check_input(doc, /*must_reject=*/true, "duplicate_key");
  }

  // 3. Extreme, non-standard, and out-of-range numeric tokens.
  const std::vector<std::string> extreme_nums{
      "1e308",
      "1e309",
      "-1e309",
      "1e-324",
      "99999999999999999999999999999",
      "18446744073709551615",
      "-9223372036854775808",
      "NaN",
      "Infinity",
      "-Infinity",
      "01",
      ".5",
      "1.",
      "1e+",
      "0x10",
      "9.99e-6",
      "1.000001e6",
      "-1e6",
      "1e7",
      "null",
      "true",
      "\"1\"",
      "[]",
      "{}",
  };
  for (const std::string& num : extreme_nums) {
    check_input(
        R"({"version":1,"default_max_speed_mps":)" + num +
            R"(,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
        /*must_reject=*/true, "extreme_speed_" + num);
    check_input(
        R"({"version":1,"waypoints":[{"x_m":)" + num +
            R"(,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
        // Note: 1e-324 and 9.99e-6 are valid coordinates near 0, so only
        // require rejection when not one of those two tiny finite coordinates.
        /*must_reject=*/(num != "1e-324" && num != "9.99e-6"),
        "extreme_coord_" + num);
    check_input(
        R"({"version":)" + num +
            R"(,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
        /*must_reject=*/true, "extreme_version_" + num);
  }

  // 4. Unicode, control characters, NUL bytes, lone surrogates, and long keys.
  const std::string long_key(500U, 'k');
  const std::string kTwoWpsTail =
      R"(,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}]})";
  const std::vector<std::string> unicode_and_schema_docs{
      std::string("\0", 1),
      std::string("{\"version\":1,\0\"waypoints\":[]}", 29),
      std::string("{\"version\":1,\"name\":\"\x01\x02\x1f\"") + kTwoWpsTail,
      std::string("{\"version\":1,\"name\":\"\\uD800\"") + kTwoWpsTail,
      std::string("{\"version\":1,\"name\":\"\xff\xfe\xfd\"") + kTwoWpsTail,
      "{\"version\":1,\"" + long_key + "\":1" + kTwoWpsTail,
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":0,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"markers":[],"events":[]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"zones":[{"s_start_m":1.0,"s_end_m":1.0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"zones":[{"s_start_m":0.5,"s_end_m":5.0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"","s_m":0.5}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"bad","s_m":5.0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"stop":"true"},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"provenance":{"source":"","timestamp_iso":"t","pose_std_m":0}},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"provenance":{"source":"s","timestamp_iso":123,"pose_std_m":0}},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"provenance":{"source":"s","timestamp_iso":"t","pose_std_m":-0.1}},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"([1, 2, 3])",
      R"("just a string")",
      R"(42)",
      R"(null)",
      "",
  };
  for (const std::string& doc : unicode_and_schema_docs) {
    check_input(doc, /*must_reject=*/true, "unicode_or_schema");
  }

  // 5. Truncations of valid_seed across every 10-byte stride.
  for (std::size_t len = 0; len < valid_seed.size(); len += 10U) {
    check_input(std::string_view(valid_seed).substr(0, len),
                /*must_reject=*/true, "truncate_" + std::to_string(len));
  }

  // 6. 300 deterministic seeded byte-level mutations of valid_seed.
  std::mt19937 rng(0x5A17F00DU);
  for (int i = 0; i < 300; ++i) {
    std::string mutated = valid_seed;
    const int ops = 1 + static_cast<int>(rng() % 5U);
    for (int op = 0; op < ops && !mutated.empty(); ++op) {
      const std::size_t pos = rng() % mutated.size();
      switch (rng() % 6U) {
        case 0:  // bit flip
        {
          const auto cur = static_cast<unsigned char>(mutated[pos]);
          const auto mask = static_cast<unsigned char>(1U << (rng() % 8U));
          mutated[pos] = static_cast<char>(cur ^ mask);
          break;
        }
        case 1:  // byte delete
          mutated.erase(pos, 1U);
          break;
        case 2:  // inject control / NUL / high UTF-8 / quote / brace
        {
          static constexpr std::array<char, 10> kSpecial = {
              '\0', '\x07', '\x1f', '"', '\\', '{', '}', '[', ']', '\xff'};
          mutated.insert(pos, 1U, kSpecial[rng() % kSpecial.size()]);
          break;
        }
        case 3:  // truncate
          mutated.resize(pos);
          break;
        case 4:  // duplicate slice
        {
          const std::size_t span =
              std::min<std::size_t>(1U + (rng() % 32U), mutated.size() - pos);
          mutated.insert(pos, mutated.substr(pos, span));
          break;
        }
        default:  // replace with random byte
          mutated[pos] = static_cast<char>(rng() & 0xFFU);
          break;
      }
    }
    check_input(mutated, /*must_reject=*/false, "mutated_" + std::to_string(i));
  }

  // 7. 200 deterministic seeded pure random binary / JSON-alphabet strings.
  static constexpr std::string_view kJsonAlphabet =
      "{}[]:,\"'0123456789.-+eEtruefalsn\\u\n\t \0\x01\xff";
  for (int i = 0; i < 200; ++i) {
    const std::size_t len = rng() % 300U;
    std::string garbage;
    garbage.reserve(len);
    for (std::size_t j = 0; j < len; ++j) {
      if (i % 2 == 0) {
        garbage.push_back(kJsonAlphabet[rng() % kJsonAlphabet.size()]);
      } else {
        garbage.push_back(static_cast<char>(rng() & 0xFFU));
      }
    }
    check_input(garbage, /*must_reject=*/true, "garbage_" + std::to_string(i));
  }

  EXPECT_GE(total_inputs, 600U);
}

// Guards: SpatialEventMarker::action (including empty vs routine identifier vs
// start/stop/do step) and SpatialWaypoint::stop_dwell_s / SpatialPath::stops()
// survive FromSpec, FromWaypoints, flipped, and SpatialEventCursor without
// silent loss, while invalid actions or stop_dwell_s without stop=true fail
// closed.
// REQ-DEV-13, REQ-DEV-14
TEST(SpatialPathTest, PreservesEventActionsAndStopDwellsAcrossFlipAndCursor) {
  constexpr std::string_view kDoc = R"({
    "version": 1,
    "name": "actions_and_dwells",
    "waypoints": [
      {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "stop": false, "stop_dwell_s": 0.0},
      {"x_m": 2.0, "y_m": 0.0, "yaw_rad": 0.5, "stop": true, "stop_dwell_s": 0.35},
      {"x_m": 4.0, "y_m": 0.0, "yaw_rad": 1.0, "stop": true, "stop_dwell_s": 0.20}
    ],
    "events": [
      {"name": "plain", "s_m": 0.0},
      {"name": "ident", "s_m": 0.5, "action": "intake_on"},
      {"name": "starter", "s_m": 1.0, "action": "start rollers"},
      {"name": "timed_do", "s_m": 2.0, "action": "do aim timeout 1.5"},
      {"name": "stop_id", "s_m": 3.0, "action": "stop SpinFlywheel"},
      {"name": "stop_src", "s_m": 4.0, "action": "stop arm:auto"}
    ]
  })";
  const SpatialPathSpecLoadResult spec_res =
      ParseSpatialPathSpec(kDoc, "actions.path.json");
  ASSERT_TRUE(spec_res) << spec_res.error;
  const SpatialPath path = SpatialPath::FromSpec(spec_res.spec);

  // Stop dwells are preserved in stops(), while stop_arc_lengths() stays
  // interior-only for MpccController.
  ASSERT_EQ(path.stop_arc_lengths().size(), 1U);
  EXPECT_NEAR(path.stop_arc_lengths()[0], 2.0, 1e-4);
  ASSERT_EQ(path.stops().size(), 2U);
  EXPECT_NEAR(path.stops()[0].s_m, 2.0, 1e-4);
  EXPECT_DOUBLE_EQ(path.stops()[0].dwell_s, 0.35);
  EXPECT_NEAR(path.stops()[1].s_m, 4.0, 1e-4);
  EXPECT_DOUBLE_EQ(path.stops()[1].dwell_s, 0.20);

  // Estimated duration includes stop dwells.
  SpatialPathSpec no_dwell_spec = spec_res.spec;
  no_dwell_spec.waypoints[1].stop_dwell_s = 0.0;
  no_dwell_spec.waypoints[2].stop_dwell_s = 0.0;
  const SpatialPath no_dwell_path = SpatialPath::FromSpec(no_dwell_spec);
  EXPECT_NEAR(
      path.estimated_duration_s() - no_dwell_path.estimated_duration_s(), 0.55,
      1e-9);

  // Actions preserved verbatim (including empty string on "plain").
  const std::vector<std::string> expected_actions{
      "",
      "intake_on",
      "start rollers",
      "do aim timeout 1.5",
      "stop SpinFlywheel",
      "stop arm:auto",
  };
  ASSERT_EQ(path.events().size(), expected_actions.size());
  for (std::size_t i = 0; i < expected_actions.size(); ++i) {
    EXPECT_EQ(path.events()[i].action, expected_actions[i]);
  }

  // SpatialEventCursor delivers actions without loss.
  SpatialEventCursor cursor(path);
  std::vector<std::string> cursor_actions;
  cursor.advance(path.total_length_m(), [&](const SpatialEventMarker& m) {
    cursor_actions.push_back(m.action);
  });
  EXPECT_EQ(cursor_actions, expected_actions);

  // Alliance flips preserve both actions and stop dwells.
  const FieldDimensions field{.length_m = 16.0, .width_m = 8.0};
  for (const AllianceFlip flip :
       {AllianceFlip::kRotate, AllianceFlip::kMirror}) {
    const SpatialPath flipped = path.flipped(flip, field);
    ASSERT_EQ(flipped.events().size(), expected_actions.size());
    for (std::size_t i = 0; i < expected_actions.size(); ++i) {
      EXPECT_EQ(flipped.events()[i].action, expected_actions[i]);
    }
    ASSERT_EQ(flipped.stops().size(), 2U);
    EXPECT_DOUBLE_EQ(flipped.stops()[0].dwell_s, 0.35);
    EXPECT_DOUBLE_EQ(flipped.stops()[1].dwell_s, 0.20);
  }

  // Fail closed on stop_dwell_s > 0 without stop=true and on invalid actions.
  const std::vector<std::string_view> bad_docs{
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"stop_dwell_s":0.2},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0,"stop":false,"stop_dwell_s":0.1},{"x_m":2,"y_m":0,"yaw_rad":0}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"e","s_m":0.5,"action":"mpcc other"}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"e","s_m":0.5,"action":"wait 0.5"}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"e","s_m":0.5,"action":"parallel do a & do b"}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"e","s_m":0.5,"action":"   "}]})",
      R"({"version":1,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":2,"y_m":0,"yaw_rad":0}],"events":[{"name":"e","s_m":0.5,"action":"-bad"}]})",
  };
  for (const std::string_view bad : bad_docs) {
    EXPECT_FALSE(ParseSpatialPathSpec(bad, "bad.path.json")) << bad;
  }

  // Direct C++ FromWaypoints validation matches JSON validation.
  const std::vector<SpatialWaypoint> dwell_without_stop{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .stop = false,
       .stop_dwell_s = 0.1},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  EXPECT_THROW((void)SpatialPath::FromWaypoints(dwell_without_stop),
               std::invalid_argument);
  const std::vector<SpatialWaypoint> neg_dwell{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .stop = true,
       .stop_dwell_s = -0.1},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  EXPECT_THROW((void)SpatialPath::FromWaypoints(neg_dwell),
               std::invalid_argument);
  const std::vector<SpatialWaypoint> good_wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const std::vector<SpatialEventMarker> bad_marker{
      {.name = "bad", .s_m = 1.0, .action = "mpcc other"},
  };
  EXPECT_THROW((void)SpatialPath::FromWaypoints(good_wps, {}, {}, bad_marker),
               std::invalid_argument);
}

// Guards: EvaluateSpatialPath populates monotonic t_s (including interior and
// final stop dwells so duration_s == samples.back().t_s), clamped tangential
// accel_mps2, omega_radps == dheading_ds * speed_mps, and marker t_s & action.
// REQ-DEV-15
TEST(SpatialPathTest, EvaluateSpatialPathTimeParameterizationDwellsAndMarkers) {
  const std::vector<SpatialWaypoint> wps_no_dwell{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .tangent_rad = 0.0,
       .stop = true},
      {.x_m = 2.0,
       .y_m = 0.5,
       .yaw_rad = 0.6,
       .stop = true,
       .stop_dwell_s = 0.0},
      {.x_m = 4.0,
       .y_m = 0.0,
       .yaw_rad = 1.2,
       .stop = true,
       .stop_dwell_s = 0.0},
  };
  std::vector<SpatialWaypoint> wps_with_dwell = wps_no_dwell;
  wps_with_dwell[1].stop_dwell_s = 0.40;
  wps_with_dwell[2].stop_dwell_s = 0.25;

  const std::vector<SpatialEventMarker> markers{
      {.name = "start_ev", .s_m = 0.0, .action = "intake_on"},
      {.name = "mid_ev", .s_m = 1.5, .action = "do aim timeout 1.0"},
      {.name = "end_ev", .s_m = 4.0, .action = ""},
  };
  const SpatialPath path_no_dwell =
      SpatialPath::FromWaypoints(wps_no_dwell, {}, {}, markers);
  const SpatialPath path_with_dwell =
      SpatialPath::FromWaypoints(wps_with_dwell, {}, {}, markers);

  SwerveDynamicModel model;
  model.mass_kg = 55.0;
  model.moment_of_inertia_kg_m2 = 5.5;
  model.traction_coefficient = 1.1;
  model.cg_height_m = 0.22;
  model.drive_motor = DriveMotorSpec::KrakenX60(6.75, 80.0, 40.0, 12.0, 0.0);
  model.battery = {12.6, 0.018, 4.0, 6.75, 0.0};
  model.Validate();

  const SpatialPathEvaluation eval_base =
      EvaluateSpatialPath(path_no_dwell, model);
  const SpatialPathEvaluation eval_dwell =
      EvaluateSpatialPath(path_with_dwell, model);

  ASSERT_FALSE(eval_dwell.samples.empty());
  EXPECT_DOUBLE_EQ(eval_dwell.samples.front().t_s, 0.0);
  EXPECT_DOUBLE_EQ(eval_dwell.duration_s, eval_dwell.samples.back().t_s);
  EXPECT_DOUBLE_EQ(eval_base.duration_s, eval_base.samples.back().t_s);
  EXPECT_NEAR(eval_dwell.duration_s - eval_base.duration_s, 0.65, 1e-9);

  // Monotonic timestamps, bounded accel_mps2, and exact omega_radps.
  const std::span<const SpatialSample> raw = path_with_dwell.samples();
  bool saw_pos_accel = false;
  bool saw_neg_accel = false;
  bool saw_nonzero_omega = false;
  for (std::size_t k = 0; k < eval_dwell.samples.size(); ++k) {
    const SpatialEvalSample& s = eval_dwell.samples[k];
    EXPECT_TRUE(std::isfinite(s.t_s));
    EXPECT_TRUE(std::isfinite(s.accel_mps2));
    EXPECT_TRUE(std::isfinite(s.omega_radps));
    if (k > 0) {
      EXPECT_GT(s.t_s, eval_dwell.samples[k - 1].t_s);
    }
    EXPECT_LE(std::abs(s.accel_mps2), raw[k].max_linear_accel_mps2 + 1e-9);
    EXPECT_NEAR(s.omega_radps, raw[k].dheading_ds * s.speed_mps, 1e-12);
    if (s.accel_mps2 > 0.5) saw_pos_accel = true;
    if (s.accel_mps2 < -0.5) saw_neg_accel = true;
    if (std::abs(s.omega_radps) > 0.1) saw_nonzero_omega = true;
  }
  EXPECT_TRUE(saw_pos_accel);
  EXPECT_TRUE(saw_neg_accel);
  EXPECT_TRUE(saw_nonzero_omega);

  // Interior and final stop samples include their configured dwell_s.
  const double step_m = path_with_dwell.total_length_m() /
                        static_cast<double>(eval_dwell.samples.size() - 1);
  const auto stop_idx = static_cast<std::size_t>(
      std::llround(path_with_dwell.stop_arc_lengths()[0] / step_m));
  ASSERT_GT(stop_idx, 0U);
  EXPECT_GE(
      eval_dwell.samples[stop_idx].t_s - eval_dwell.samples[stop_idx - 1].t_s,
      0.40);
  EXPECT_GE(eval_dwell.samples.back().t_s -
                eval_dwell.samples[eval_dwell.samples.size() - 2].t_s,
            0.25);

  // Markers carry trigger times t_s and actions verbatim.
  ASSERT_EQ(eval_dwell.markers.size(), 3U);
  EXPECT_DOUBLE_EQ(eval_dwell.markers[0].t_s, 0.0);
  EXPECT_EQ(eval_dwell.markers[0].action, "intake_on");
  EXPECT_GT(eval_dwell.markers[1].t_s, 0.0);
  EXPECT_LT(eval_dwell.markers[1].t_s, eval_dwell.duration_s);
  EXPECT_EQ(eval_dwell.markers[1].action, "do aim timeout 1.0");
  EXPECT_LE(eval_dwell.markers[1].t_s, eval_dwell.markers[2].t_s);
  EXPECT_LE(eval_dwell.markers[2].t_s, eval_dwell.duration_s);
  EXPECT_TRUE(eval_dwell.markers[2].action.empty());
}

// Guards: SpatialPathSpecFromTrajectory converts Choreo trajectories (curved,
// multi-split with events, v3 swerve, and non-identifier event names) into
// editable specs that round-trip through JSON, build valid SpatialPaths, keep
// splits as stop=true, map kinematics & events, and track original geometry.
// REQ-DEV-13, REQ-DEV-14
TEST(SpatialPathTest, ConvertsChoreoTrajectoriesToEditableSpatialPathSpec) {
  // 1. Half-circle curve (~6.28 m): editable waypoint count & tight tracking.
  {
    const LoadResult loaded =
        LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_CURVE"));
    ASSERT_TRUE(loaded) << loaded.error;
    const SpatialPathSpec spec = SpatialPathSpecFromTrajectory(
        loaded.trajectory, "curve_edit", 1.0, 0.25);
    EXPECT_EQ(spec.name, "curve_edit");
    EXPECT_DOUBLE_EQ(spec.default_corridor_m, 0.25);
    EXPECT_GE(spec.waypoints.size(), 4U);
    EXPECT_LE(spec.waypoints.size(), 16U);
    EXPECT_GT(spec.default_max_speed_mps, 3.0);
    EXPECT_GT(spec.default_max_accel_mps2, 5.0);
    for (const SpatialWaypointSpec& wp : spec.waypoints) {
      EXPECT_TRUE(wp.tangent_rad.has_value());
    }

    const SpatialPath path = SpatialPath::FromSpec(spec);
    ASSERT_FALSE(path.empty());
    const std::string json = SerializeSpatialPathSpec(spec);
    ASSERT_TRUE(ParseSpatialPathSpec(json, "curve_edit.path.json"));

    double s_hint = 0.0;
    const double total_t = loaded.trajectory.total_time_s();
    for (int i = 0; i <= 40; ++i) {
      const double t = total_t * static_cast<double>(i) / 40.0;
      const TrajectorySample ts = loaded.trajectory.sample(t);
      const double s_proj = path.project(ts.x_m, ts.y_m, s_hint, 0.5, 2.0);
      s_hint = s_proj;
      const SpatialSample ss = path.sample(s_proj);
      EXPECT_LT(std::hypot(ss.x_m - ts.x_m, ss.y_m - ts.y_m), 0.05);
      EXPECT_LT(std::abs(WrapAngle(ss.heading_rad - ts.heading_rad)), 0.15);
    }
  }

  // 2. Multi-split L-path with events: preserves split as stop=true, zero
  // corner overshoot, and maps EventMarkers with action = name.
  {
    const LoadResult loaded =
        LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_SPLITS_EVENTS"));
    ASSERT_TRUE(loaded) << loaded.error;
    const SpatialPathSpec spec = SpatialPathSpecFromTrajectory(
        loaded.trajectory, "splits_edit", 1.0, 0.20);
    EXPECT_GE(spec.waypoints.size(), 3U);
    EXPECT_LE(spec.waypoints.size(), 12U);

    const SpatialPath path = SpatialPath::FromSpec(spec);
    ASSERT_EQ(path.stop_arc_lengths().size(), 1U);
    const SpatialSample split_pt = path.sample(path.stop_arc_lengths()[0]);
    EXPECT_NEAR(split_pt.x_m, 4.0, 1e-3);
    EXPECT_NEAR(split_pt.y_m, 2.0, 1e-3);

    ASSERT_EQ(spec.events.size(), loaded.trajectory.events().size());
    for (std::size_t i = 0; i < spec.events.size(); ++i) {
      const EventMarker& ev = loaded.trajectory.events()[i];
      EXPECT_EQ(spec.events[i].name, ev.name);
      EXPECT_EQ(spec.events[i].action, ev.name);
      const TrajectorySample ts = loaded.trajectory.sample(ev.t_s);
      const SpatialSample ss = path.sample(spec.events[i].s_m);
      EXPECT_LT(std::hypot(ss.x_m - ts.x_m, ss.y_m - ts.y_m), 0.03);
    }

    double s_hint = 0.0;
    const double total_t = loaded.trajectory.total_time_s();
    for (int i = 0; i <= 40; ++i) {
      const double t = total_t * static_cast<double>(i) / 40.0;
      const TrajectorySample ts = loaded.trajectory.sample(t);
      const double s_proj = path.project(ts.x_m, ts.y_m, s_hint, 0.5, 2.0);
      s_hint = s_proj;
      const SpatialSample ss = path.sample(s_proj);
      EXPECT_LT(std::hypot(ss.x_m - ts.x_m, ss.y_m - ts.y_m), 0.02);
    }
    ASSERT_TRUE(ParseSpatialPathSpec(SerializeSpatialPathSpec(spec),
                                     "splits_edit.path.json"));
  }

  // 3. Choreo v3 swerve fixture (3 samples + 2 markers + ~pi heading turn).
  {
    const LoadResult loaded =
        LoadChoreoFile(FixturePath("TALOS_TRAJECTORY_CHOREO_V3_SWERVE"));
    ASSERT_TRUE(loaded) << loaded.error;
    const SpatialPathSpec spec =
        SpatialPathSpecFromTrajectory(loaded.trajectory, "v3_edit");
    const SpatialPath path = SpatialPath::FromSpec(spec);
    ASSERT_FALSE(path.empty());
    ASSERT_EQ(spec.events.size(), 2U);
    EXPECT_EQ(spec.events[0].action, "Marker");
    EXPECT_EQ(spec.events[1].action, "Marker");
    ASSERT_TRUE(ParseSpatialPathSpec(SerializeSpatialPathSpec(spec),
                                     "v3_edit.path.json"));
  }

  // 4. Synthetic Hermite trajectory with a non-identifier event name and >pi
  // heading rotation still round-trips through JSON and SpatialPath::FromSpec.
  {
    const Trajectory hermite_traj(
        {
            {.t_s = 0.0,
             .x_m = 0.0,
             .y_m = 0.0,
             .heading_rad = 0.0,
             .vx_mps = 1.5},
            {.t_s = 1.0,
             .x_m = 1.5,
             .y_m = 0.0,
             .heading_rad = 2.0,
             .vx_mps = 1.5},
            {.t_s = 2.0,
             .x_m = 3.0,
             .y_m = 0.0,
             .heading_rad = 4.0,
             .vx_mps = 1.5},
        },
        Interpolation::kHermite,
        {{.name = "Drop Piece", .t_s = 1.0},
         {.name = "intake_on", .t_s = 1.5}});
    const SpatialPathSpec spec =
        SpatialPathSpecFromTrajectory(hermite_traj, "hermite_edit", 1.0, 0.25);
    ASSERT_EQ(spec.events.size(), 2U);
    EXPECT_EQ(spec.events[0].name, "Drop Piece");
    EXPECT_TRUE(spec.events[0].action.empty());
    EXPECT_EQ(spec.events[1].action, "intake_on");
    const SpatialPath path = SpatialPath::FromSpec(spec);
    EXPECT_NEAR(path.sample(path.total_length_m()).heading_rad, 4.0, 0.05);
    ASSERT_TRUE(ParseSpatialPathSpec(SerializeSpatialPathSpec(spec),
                                     "hermite_edit.path.json"));
  }

  // 5. Invalid inputs throw std::invalid_argument.
  const Trajectory empty_traj;
  EXPECT_THROW((void)SpatialPathSpecFromTrajectory(empty_traj, "empty"),
               std::invalid_argument);
  const Trajectory zero_len({
      {.t_s = 0.0, .x_m = 1.0, .y_m = 1.0, .heading_rad = 0.0},
      {.t_s = 1.0, .x_m = 1.0, .y_m = 1.0, .heading_rad = 0.0},
  });
  EXPECT_THROW((void)SpatialPathSpecFromTrajectory(zero_len, "zero"),
               std::invalid_argument);
  const Trajectory short_line({
      {.t_s = 0.0, .x_m = 0.0, .y_m = 0.0, .heading_rad = 0.0, .vx_mps = 1.0},
      {.t_s = 1.0, .x_m = 1.0, .y_m = 0.0, .heading_rad = 0.0, .vx_mps = 1.0},
  });
  EXPECT_THROW((void)SpatialPathSpecFromTrajectory(short_line, "bad", 0.0),
               std::invalid_argument);
  EXPECT_THROW(
      (void)SpatialPathSpecFromTrajectory(
          short_line, "bad", 1.0, std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);
}

// Guards: EvaluateSpatialPath computes exact robot-frame swerve module
// steering angles & speeds for forward driving, pure left strafe, rotation
// while translating, and pre-aligned start-from-rest launch direction.
// REQ-DEV-15
TEST(SpatialPathTest, EvaluateSpatialPathComputesSwerveModuleAngles) {
  const SwerveDynamicModel model{};
  // 1. Pure left strafe from rest: robot heading stays 0 while moving along +Y.
  {
    const std::vector<SpatialWaypoint> wps = {
        {.x_m = 1.0, .y_m = 1.0, .yaw_rad = 0.0, .stop = true},
        {.x_m = 1.0, .y_m = 4.0, .yaw_rad = 0.0, .stop = true},
    };
    const SpatialPath path = SpatialPath::FromWaypoints(wps);
    const SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
    ASSERT_GT(eval.samples.size(), 10U);
    // Start sample (speed == 0) pre-aligns to +pi/2 instead of snapping to 0.
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_NEAR(eval.samples.front().module_angles_rad[i],
                  std::numbers::pi * 0.5, 1e-3);
      EXPECT_NEAR(eval.samples.front().module_speeds_mps[i], 0.0, 1e-6);
    }
    const SpatialEvalSample& mid = eval.samples[eval.samples.size() / 2];
    EXPECT_GT(mid.speed_mps, 1.0);
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_NEAR(mid.module_angles_rad[i], std::numbers::pi * 0.5, 1e-3);
      EXPECT_NEAR(mid.module_speeds_mps[i], mid.speed_mps, 1e-3);
    }
  }
  // 2. Combined translation + CCW rotation: left & right modules diverge by
  // exact inverse kinematics v_i = (vx_b - omega * y_i, vy_b + omega * x_i).
  {
    const std::vector<SpatialWaypoint> wps = {
        {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
        {.x_m = 4.0, .y_m = 0.0, .yaw_rad = std::numbers::pi * 0.5},
    };
    const SpatialPath path = SpatialPath::FromWaypoints(wps);
    const SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
    const SpatialEvalSample& mid = eval.samples[eval.samples.size() / 2];
    ASSERT_GT(mid.speed_mps, 0.5);
    ASSERT_GT(mid.omega_radps, 0.1);
    const double c = std::cos(mid.heading_rad);
    const double s = std::sin(mid.heading_rad);
    const double vx_b = c * mid.speed_mps;
    const double vy_b = -s * mid.speed_mps;
    for (std::size_t i = 0; i < 4; ++i) {
      const double vx_i = vx_b - mid.omega_radps * model.modules[i].y_m;
      const double vy_i = vy_b + mid.omega_radps * model.modules[i].x_m;
      EXPECT_NEAR(mid.module_angles_rad[i], std::atan2(vy_i, vx_i), 1e-3);
      EXPECT_NEAR(mid.module_speeds_mps[i], std::hypot(vx_i, vy_i), 1e-3);
    }
    // At heading = 45 deg, FR/RL (transverse diagonal) diverge in steering
    // angle while FL/RR (velocity diagonal) diverge in wheel speed.
    EXPECT_GT(std::abs(WrapAngle(mid.module_angles_rad[1] -
                                 mid.module_angles_rad[2])),
              0.05);
    EXPECT_GT(std::abs(mid.module_speeds_mps[0] - mid.module_speeds_mps[3]),
              0.05);
  }
}

// Guards: EvaluateSpatialPath enforces combined translate+rotate per-module
// wheel speed caps under both drive_motor.max_wheel_rps and electrical free
// speed ceilings.
// REQ-DEV-15
TEST(SpatialPathTest, EvaluateSpatialPathClampsCombinedTranslateRotateWheels) {
  const std::vector<SpatialWaypoint> wps = {
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0, .stop = true},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 2.5},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 5.0, .stop = true},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(
      wps, {}, {}, {}, {.max_linear_mps = 6.0, .max_linear_accel_mps2 = 8.0});

  auto check_cap = [&](double max_wheel_rps) {
    SwerveDynamicModel model{};
    model.drive_motor.max_wheel_rps = max_wheel_rps;
    model.Validate();
    const double v_cap = model.max_module_speed_mps(0);
    const SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
    ASSERT_GT(eval.samples.size(), 10U);
    double peak_mod = 0.0;
    double peak_omega = 0.0;
    for (const SpatialEvalSample& s : eval.samples) {
      peak_omega = std::max(peak_omega, std::abs(s.omega_radps));
      for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_LE(s.module_speeds_mps[i], v_cap + 1e-3);
        peak_mod = std::max(peak_mod, s.module_speeds_mps[i]);
      }
    }
    EXPECT_GT(peak_omega, 1.0);
    EXPECT_GT(peak_mod, 0.85 * v_cap);
    EXPECT_LT(eval.max_actual_speed_mps, 0.85 * v_cap);
    EXPECT_GT(eval.clamped_samples, 0U);
  };

  check_cap(10.0);  // Tighter mechanical/firmware max_wheel_rps cap.
  check_cap(0.0);   // Electrical 12 V free-speed cap.
}

}  // namespace
}  // namespace frc::trajectory
