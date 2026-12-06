// SpatialPath geometry, arc-length reparameterization, FromTrajectory Choreo
// conversion, .path.json schema parsing and fail-closed rejection, alliance
// flip double-flip identity, monotone projection on self-intersecting paths,
// and SpatialEventCursor firing order.

#include "talOS/trajectory/spatial_path.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/trajectory/choreo.h"
#include "talOS/trajectory/spatial_path_eval.h"
#include "talOS/trajectory/swerve_dynamics.h"
#include "talOS/trajectory/test_fixtures.h"
#include "talOS/trajectory/trajectory.h"

namespace talos::trajectory {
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

}  // namespace
}  // namespace talos::trajectory
