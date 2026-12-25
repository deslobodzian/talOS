#include "talOS/geometry/footprint_clearance.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/configuration/field_config.h"
#include "talOS/configuration/field_keepouts.h"

namespace talos::geometry {
namespace {

using talos::config::FieldConfig;
using talos::config::FieldKeepout;
using talos::config::FieldKeepoutKind;
using talos::config::FieldPoint2d;
using talos::config::ParseFieldKeepoutsString;

constexpr double kTightTolM = 1e-9;
constexpr double kFieldLengthM = 16.0;
constexpr double kFieldWidthM = 8.0;
constexpr RectangularFootprint kChassisFootprint{.length_m = 0.753,
                                                 .width_m = 0.905};

FieldKeepout MakeAxisAlignedBox(std::string name, double x_min_m,
                                double x_max_m, double y_min_m,
                                double y_max_m) {
  return FieldKeepout{
      .name = std::move(name),
      .kind = FieldKeepoutKind::kBox,
      .x_m = x_min_m + (x_max_m - x_min_m) / 2.0,
      .y_m = y_min_m + (y_max_m - y_min_m) / 2.0,
      .length_m = x_max_m - x_min_m,
      .width_m = y_max_m - y_min_m,
      .yaw_rad = 0.0,
  };
}

// REQ-DEV-57: Regression against AABB false-collision approximation. A rotated
// bumper passing near a corridor wall corner overlaps the wall in its
// axis-aligned bounding box, while the true oriented rectangle is strictly
// clear with exact analytic positive clearance.
TEST(FootprintClearanceTest,
     RotatedRectangleClearWhereAabbWouldFalselyCollide) {
  constexpr double kWallXMinM = 4.0287;
  constexpr double kWallXMaxM = 5.2225;
  constexpr double kWallYMinM = 1.2786;
  constexpr double kWallYMaxM = 3.0;

  FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  field.keepouts.push_back(MakeAxisAlignedBox(
      "corridor_wall", kWallXMinM, kWallXMaxM, kWallYMinM, kWallYMaxM));

  // Place robot diagonally southwest of the wall corner (4.0287, 1.2786) at
  // 45 degrees so the front face runs parallel to the corner diagonal while
  // staying well clear of the perimeter walls.
  constexpr double kOffsetM = 0.35;
  const FootprintPose2d pose{
      .x_m = kWallXMinM - kOffsetM,
      .y_m = kWallYMinM - kOffsetM,
      .yaw_rad = std::numbers::pi / 4.0,
  };

  // First prove the naive AABB of the rotated bumper DOES overlap the wall.
  const auto corners = ComputeFootprintCorners(pose, kChassisFootprint);
  double aabb_max_x = -std::numeric_limits<double>::infinity();
  double aabb_max_y = -std::numeric_limits<double>::infinity();
  for (const FieldPoint2d& p : corners) {
    aabb_max_x = std::max(aabb_max_x, p.x_m);
    aabb_max_y = std::max(aabb_max_y, p.y_m);
  }
  ASSERT_GT(aabb_max_x, kWallXMinM + 0.20);
  ASSERT_GT(aabb_max_y, kWallYMinM + 0.20);

  // Exact oriented-rectangle distance from the corner (kWallXMinM, kWallYMinM)
  // to the front face at +length_m/2 along unit vector (cos 45, sin 45):
  //   d = (kOffsetM + kOffsetM) / sqrt(2) - length_m / 2.
  const double expected_clearance_m =
      (2.0 * kOffsetM) / std::numbers::sqrt2 - kChassisFootprint.length_m / 2.0;
  ASSERT_GT(expected_clearance_m, 0.10);

  const FootprintClearanceResult res =
      ComputeFootprintClearance(pose, kChassisFootprint, field);
  EXPECT_FALSE(res.collided);
  EXPECT_FALSE(res.below_margin);
  EXPECT_EQ(res.structure_name, "corridor_wall");
  EXPECT_NEAR(res.min_clearance_m, expected_clearance_m, kTightTolM);
}

// REQ-DEV-57: Putting the bumper 40 cm into a corridor wall reports
// collided == true and exact penetration depth min_clearance_m == -0.40 m.
TEST(FootprintClearanceTest, FortyCentimeterWallPenetrationReportsExactDepth) {
  constexpr double kWallXMinM = 4.0287;
  constexpr double kWallXMaxM = 5.2225;
  constexpr double kWallYMinM = 1.2786;
  constexpr double kWallYMaxM = 3.0;
  constexpr double kPenetrationM = 0.40;

  FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  field.keepouts.push_back(MakeAxisAlignedBox(
      "corridor_wall", kWallXMinM, kWallXMaxM, kWallYMinM, kWallYMaxM));

  // Axis-aligned robot pushed 0.40 m across y = kWallYMinM into corridor_wall.
  const FootprintPose2d pose{
      .x_m = (kWallXMinM + kWallXMaxM) / 2.0,
      .y_m = kWallYMinM - kChassisFootprint.width_m / 2.0 + kPenetrationM,
      .yaw_rad = 0.0,
  };
  const FootprintClearanceResult res =
      ComputeFootprintClearance(pose, kChassisFootprint, field);
  EXPECT_TRUE(res.collided);
  EXPECT_TRUE(res.below_margin);
  EXPECT_EQ(res.structure_name, "corridor_wall");
  EXPECT_NEAR(res.min_clearance_m, -kPenetrationM, kTightTolM);
}

// REQ-DEV-57: Exact clearance of a 0.753 x 0.905 m bumper centered in a narrow
// corridor 1.2786 m wide along the south wall, X in [4.0287, 5.2225], at 0 deg
// (~0.1868 m), 90 deg (~0.2628 m), 45 deg (~0.0531 m), and worst-case diagonal
// (~0.0506 m).
TEST(FootprintClearanceTest,
     NarrowCorridorExactClearanceAtZeroNinetyFortyFiveAndWorstCase) {
  constexpr double kCorridorXMinM = 4.0287;
  constexpr double kCorridorXMaxM = 5.2225;
  constexpr double kCorridorWidthM = 1.2786;
  constexpr double kSouthWallYM = -kFieldWidthM / 2.0;
  constexpr double kWallTopYM = kSouthWallYM + 3.0;
  constexpr double kHalfCorridorM = kCorridorWidthM / 2.0;
  constexpr double kCenterXM = (kCorridorXMinM + kCorridorXMaxM) / 2.0;
  constexpr double kCenterYM = kSouthWallYM + kHalfCorridorM;
  constexpr double kHalfLM = kChassisFootprint.length_m / 2.0;
  constexpr double kHalfWM = kChassisFootprint.width_m / 2.0;

  FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  field.keepouts.push_back(
      MakeAxisAlignedBox("north_corridor_wall", kCorridorXMinM, kCorridorXMaxM,
                         kSouthWallYM + kCorridorWidthM, kWallTopYM));

  // 0 degrees: half-extent in Y is width_m / 2 = 0.4525 m -> 0.1868 m clear.
  {
    const auto res = ComputeFootprintClearance(
        FootprintPose2d{.x_m = kCenterXM, .y_m = kCenterYM, .yaw_rad = 0.0},
        kChassisFootprint, field);
    EXPECT_FALSE(res.collided);
    EXPECT_FALSE(res.below_margin);
    EXPECT_NEAR(res.min_clearance_m, kHalfCorridorM - kHalfWM, kTightTolM);
    EXPECT_NEAR(res.min_clearance_m, 0.1868, 1e-4);
  }

  // 90 degrees: half-extent in Y is length_m / 2 = 0.3765 m -> 0.2628 m clear.
  {
    const auto res = ComputeFootprintClearance(
        FootprintPose2d{.x_m = kCenterXM,
                        .y_m = kCenterYM,
                        .yaw_rad = std::numbers::pi / 2.0},
        kChassisFootprint, field);
    EXPECT_FALSE(res.collided);
    EXPECT_FALSE(res.below_margin);
    EXPECT_NEAR(res.min_clearance_m, kHalfCorridorM - kHalfLM, kTightTolM);
    EXPECT_NEAR(res.min_clearance_m, 0.2628, 1e-4);
  }

  // 45 degrees: half-extent in Y is (hl + hw) / sqrt(2) -> ~0.0531 m clear.
  {
    const double expected_45_m =
        kHalfCorridorM - (kHalfLM + kHalfWM) / std::numbers::sqrt2;
    const auto res = ComputeFootprintClearance(
        FootprintPose2d{.x_m = kCenterXM,
                        .y_m = kCenterYM,
                        .yaw_rad = std::numbers::pi / 4.0},
        kChassisFootprint, field);
    EXPECT_FALSE(res.collided);
    EXPECT_FALSE(res.below_margin);
    EXPECT_NEAR(res.min_clearance_m, expected_45_m, kTightTolM);
    EXPECT_NEAR(res.min_clearance_m, 0.0531, 1e-3);
  }

  // Worst-case angle atan2(length_m, width_m) (~39.76 deg): half-extent in Y
  // equals diagonal half-length hypot(hl, hw) -> ~0.0506 m (~5.1 cm).
  {
    const double worst_yaw_rad = std::atan2(kHalfLM, kHalfWM);
    const double expected_worst_m =
        kHalfCorridorM - std::hypot(kHalfLM, kHalfWM);
    const auto res = ComputeFootprintClearance(
        FootprintPose2d{
            .x_m = kCenterXM, .y_m = kCenterYM, .yaw_rad = worst_yaw_rad},
        kChassisFootprint, field, /*margin_m=*/0.06);
    EXPECT_FALSE(res.collided);
    EXPECT_TRUE(res.below_margin);
    EXPECT_NEAR(res.min_clearance_m, expected_worst_m, kTightTolM);
    EXPECT_NEAR(res.min_clearance_m, 0.051, 1e-3);
  }

  // Slight shift north moves worst structure to north_corridor_wall; slight
  // shift south moves worst structure to field_perimeter_y_min.
  constexpr double kShiftM = 0.02;
  const auto shifted_north = ComputeFootprintClearance(
      FootprintPose2d{
          .x_m = kCenterXM, .y_m = kCenterYM + kShiftM, .yaw_rad = 0.0},
      kChassisFootprint, field);
  EXPECT_EQ(shifted_north.structure_name, "north_corridor_wall");
  EXPECT_NEAR(shifted_north.min_clearance_m, kHalfCorridorM - kHalfWM - kShiftM,
              kTightTolM);

  const auto shifted_south = ComputeFootprintClearance(
      FootprintPose2d{
          .x_m = kCenterXM, .y_m = kCenterYM - kShiftM, .yaw_rad = 0.0},
      kChassisFootprint, field);
  EXPECT_EQ(shifted_south.structure_name, kFieldPerimeterYMinName);
  EXPECT_NEAR(shifted_south.min_clearance_m, kHalfCorridorM - kHalfWM - kShiftM,
              kTightTolM);
}

// REQ-DEV-57: Oriented keep-out box supports face-to-face separation,
// corner-to-corner Euclidean separation, exact zero-clearance contact, and
// exact negative penetration depth.
TEST(FootprintClearanceTest, OrientedBoxKeepoutExactDistancesAndContact) {
  FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  constexpr double kYawRad = std::numbers::pi / 4.0;
  field.keepouts.push_back(FieldKeepout{
      .name = "rotated_block",
      .kind = FieldKeepoutKind::kBox,
      .x_m = 0.0,
      .y_m = 0.0,
      .length_m = 2.0,
      .width_m = 1.0,
      .yaw_rad = kYawRad,
  });
  constexpr RectangularFootprint kUnitSquare{.length_m = 1.0, .width_m = 1.0};

  // Disjoint face-to-face along rotated box's +X axis (half-lengths 1.0 + 0.5).
  constexpr double kGapM = 0.25;
  const double c = std::cos(kYawRad);
  const double s = std::sin(kYawRad);
  const double center_dist_m = 1.0 + 0.5 + kGapM;
  const auto separated =
      ComputeFootprintClearance(FootprintPose2d{.x_m = center_dist_m * c,
                                                .y_m = center_dist_m * s,
                                                .yaw_rad = kYawRad},
                                kUnitSquare, field);
  EXPECT_FALSE(separated.collided);
  EXPECT_EQ(separated.structure_name, "rotated_block");
  EXPECT_NEAR(separated.min_clearance_m, kGapM, kTightTolM);

  // Exact boundary contact -> 0.0 m clearance, collided == false, below_margin
  // == true.
  const double touch_dist_m = 1.0 + 0.5;
  const auto touching = ComputeFootprintClearance(
      FootprintPose2d{
          .x_m = touch_dist_m * c, .y_m = touch_dist_m * s, .yaw_rad = kYawRad},
      kUnitSquare, field);
  EXPECT_FALSE(touching.collided);
  EXPECT_TRUE(touching.below_margin);
  EXPECT_EQ(touching.structure_name, "rotated_block");
  EXPECT_NEAR(touching.min_clearance_m, 0.0, kTightTolM);

  // Penetration by 0.15 m along rotated local +X axis -> -0.15 m.
  constexpr double kDepthM = 0.15;
  const auto penetrating = ComputeFootprintClearance(
      FootprintPose2d{.x_m = (touch_dist_m - kDepthM) * c,
                      .y_m = (touch_dist_m - kDepthM) * s,
                      .yaw_rad = kYawRad},
      kUnitSquare, field);
  EXPECT_TRUE(penetrating.collided);
  EXPECT_EQ(penetrating.structure_name, "rotated_block");
  EXPECT_NEAR(penetrating.min_clearance_m, -kDepthM, kTightTolM);

  // Corner-to-corner separation between two axis-aligned boxes tests true
  // Euclidean vertex-to-vertex distance (sqrt(2) * gap), not SAT axis gap.
  FieldConfig corner_field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  corner_field.keepouts.push_back(
      MakeAxisAlignedBox("corner_box", 4.0, 5.0, -1.0, 0.0));
  const auto diagonal = ComputeFootprintClearance(
      FootprintPose2d{
          .x_m = 5.0 + 0.5 + 0.3, .y_m = 0.0 + 0.5 + 0.4, .yaw_rad = 0.0},
      kUnitSquare, corner_field);
  EXPECT_FALSE(diagonal.collided);
  EXPECT_EQ(diagonal.structure_name, "corner_box");
  EXPECT_NEAR(diagonal.min_clearance_m, std::hypot(0.3, 0.4), kTightTolM);
}

// REQ-DEV-57: General simple polygons (both convex and concave L-shape, CCW or
// CW winding) compute exact clearance without convex-hull false collisions.
TEST(FootprintClearanceTest, ConcaveAndConvexPolygonsHandleBothWindings) {
  // L-shaped keep-out occupying [4, 6] x [-1, 0] union [4, 5] x [0, 1].
  // Concave pocket occupies [5, 6] x [0, 1] (inside convex hull, outside L!).
  const std::vector<FieldPoint2d> ccw_l = {
      {4.0, -1.0}, {6.0, -1.0}, {6.0, 0.0}, {5.0, 0.0}, {5.0, 1.0}, {4.0, 1.0},
  };
  std::vector<FieldPoint2d> cw_l = ccw_l;
  std::reverse(cw_l.begin(), cw_l.end());

  constexpr RectangularFootprint kSmallBumper{.length_m = 0.6, .width_m = 0.6};

  for (const auto& vertices : {ccw_l, cw_l}) {
    FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
    field.keepouts.push_back(FieldKeepout{
        .name = "l_barrier",
        .kind = FieldKeepoutKind::kPolygon,
        .vertices = vertices,
    });

    // Inside concave pocket at (5.5, 0.5): bumper spans [5.2, 5.8] x
    // [0.2, 0.8], exactly 0.20 m clear of both arms (convex hull would falsely
    // collide!).
    const auto pocket = ComputeFootprintClearance(
        FootprintPose2d{.x_m = 5.5, .y_m = 0.5, .yaw_rad = 0.0}, kSmallBumper,
        field);
    EXPECT_FALSE(pocket.collided);
    EXPECT_EQ(pocket.structure_name, "l_barrier");
    EXPECT_NEAR(pocket.min_clearance_m, 0.20, kTightTolM);

    // Clip 0.10 m into the vertical arm at x = 5.0 (bumper spans [4.9, 5.5] x
    // [0.2, 0.8]).
    const auto clip_arm = ComputeFootprintClearance(
        FootprintPose2d{.x_m = 5.2, .y_m = 0.5, .yaw_rad = 0.0}, kSmallBumper,
        field);
    EXPECT_TRUE(clip_arm.collided);
    EXPECT_EQ(clip_arm.structure_name, "l_barrier");
    EXPECT_NEAR(clip_arm.min_clearance_m, -0.10, kTightTolM);

    // Clip 0.08 m into the reflex inner corner (5, 0) (bumper spans
    // [4.92, 5.52] x [-0.08, 0.52]).
    const auto clip_reflex = ComputeFootprintClearance(
        FootprintPose2d{.x_m = 5.22, .y_m = 0.22, .yaw_rad = 0.0}, kSmallBumper,
        field);
    EXPECT_TRUE(clip_reflex.collided);
    EXPECT_EQ(clip_reflex.structure_name, "l_barrier");
    EXPECT_NEAR(clip_reflex.min_clearance_m, -0.08, kTightTolM);
  }
}

// REQ-DEV-57: Field perimeter wall checks report exact signed distance for all
// four walls, including rotated corners overhanging outside [-L/2, L/2] x
// [-W/2, W/2].
TEST(FootprintClearanceTest, FieldPerimeterWallClippingOnAllFourWalls) {
  const FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  constexpr RectangularFootprint kBox{.length_m = 1.0, .width_m = 0.6};
  constexpr double kHalfLengthM = kFieldLengthM / 2.0;
  constexpr double kHalfWidthM = kFieldWidthM / 2.0;

  // West wall (x = -L/2): rotated 45 deg so center is inside floor by 0.50 m
  // while the rotated corner extends (0.5 + 0.3) / sqrt(2) = 0.565685 m past
  // center -> clips outside the wall by ~0.065685 m.
  const double rotated_reach_m = (0.5 + 0.3) / std::numbers::sqrt2;
  const auto west = ComputeFootprintClearance(
      FootprintPose2d{.x_m = -kHalfLengthM + 0.50,
                      .y_m = 0.0,
                      .yaw_rad = std::numbers::pi / 4.0},
      kBox, field);
  EXPECT_TRUE(west.collided);
  EXPECT_EQ(west.structure_name, kFieldPerimeterXMinName);
  EXPECT_NEAR(west.min_clearance_m, 0.50 - rotated_reach_m, kTightTolM);

  // East wall (x = L/2): 0.03 m inside -> clear but below default 0.05 m
  // margin.
  const auto east = ComputeFootprintClearance(
      FootprintPose2d{.x_m = kHalfLengthM - 0.53, .y_m = 0.0, .yaw_rad = 0.0},
      kBox, field);
  EXPECT_FALSE(east.collided);
  EXPECT_TRUE(east.below_margin);
  EXPECT_EQ(east.structure_name, kFieldPerimeterXMaxName);
  EXPECT_NEAR(east.min_clearance_m, 0.03, kTightTolM);

  // South wall (y = -W/2): clipped by 0.12 m.
  const auto south = ComputeFootprintClearance(
      FootprintPose2d{.x_m = 0.0, .y_m = -kHalfWidthM + 0.18, .yaw_rad = 0.0},
      kBox, field);
  EXPECT_TRUE(south.collided);
  EXPECT_EQ(south.structure_name, kFieldPerimeterYMinName);
  EXPECT_NEAR(south.min_clearance_m, -0.12, kTightTolM);

  // North wall (y = W/2): clipped by 0.25 m.
  const auto north = ComputeFootprintClearance(
      FootprintPose2d{.x_m = 0.0, .y_m = kHalfWidthM - 0.05, .yaw_rad = 0.0},
      kBox, field);
  EXPECT_TRUE(north.collided);
  EXPECT_EQ(north.structure_name, kFieldPerimeterYMaxName);
  EXPECT_NEAR(north.min_clearance_m, -0.25, kTightTolM);
}

// REQ-DEV-57, REQ-DEV-51: Path/rollout evaluation aggregates per-sample
// clearances, worst sample/pose/structure, and contiguous low-clearance spans
// directly from TOML-parsed field keep-outs.
TEST(FootprintClearanceTest, EvaluateFootprintClearanceTracksWorstAndSpans) {
  FieldConfig field{.length_m = kFieldLengthM, .width_m = kFieldWidthM};
  field.keepouts = ParseFieldKeepoutsString(R"(
[[keepout]]
name = "north_block"
kind = "box"
x_min_m = -4.0
x_max_m = -2.8
y_min_m = -2.7
y_max_m = -1.0

[[keepout]]
name = "mid_pillar"
kind = "box"
x_m = 0.0
y_m = 0.0
length_m = 1.0
width_m = 1.0
)",
                                            "test_keepouts.toml");

  constexpr RectangularFootprint kBumper{.length_m = 0.8, .width_m = 0.8};
  constexpr double kMarginM = 0.10;
  const std::vector<FootprintPose2d> poses = {
      {.x_m = -6.0, .y_m = 0.0, .yaw_rad = 0.0},  // 0: well clear (> 1.5 m)
      {.x_m = -3.4,
       .y_m = -3.15,
       .yaw_rad = 0.0},  // 1: 0.05 m from north_block
      {.x_m = -3.4,
       .y_m = -3.12,
       .yaw_rad = 0.0},                            // 2: 0.02 m from north_block
      {.x_m = -1.5, .y_m = 0.0, .yaw_rad = 0.0},   // 3: 0.60 m from mid_pillar
      {.x_m = -0.85, .y_m = 0.0, .yaw_rad = 0.0},  // 4: -0.05 m into mid_pillar
      {.x_m = -0.70, .y_m = 0.0, .yaw_rad = 0.0},  // 5: -0.20 m into mid_pillar
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = 0.0},    // 6: well clear
  };

  const FootprintClearanceEvaluation eval =
      EvaluateFootprintClearance(poses, kBumper, field, kMarginM);
  ASSERT_EQ(eval.samples.size(), poses.size());
  EXPECT_TRUE(eval.collided);
  EXPECT_TRUE(eval.below_margin);
  EXPECT_EQ(eval.structure_name, "mid_pillar");
  EXPECT_EQ(eval.worst_sample_index, 5u);
  EXPECT_EQ(eval.worst_pose, poses[5]);
  EXPECT_NEAR(eval.min_clearance_m, -0.20, kTightTolM);

  // Every sample must match single-pose ComputeFootprintClearance identically.
  for (std::size_t i = 0; i < poses.size(); ++i) {
    const auto single =
        ComputeFootprintClearance(poses[i], kBumper, field, kMarginM);
    EXPECT_EQ(eval.samples[i].sample_index, i);
    EXPECT_EQ(eval.samples[i].pose, poses[i]);
    EXPECT_NEAR(eval.samples[i].clearance_m, single.min_clearance_m,
                kTightTolM);
    EXPECT_EQ(eval.samples[i].collided, single.collided);
    EXPECT_EQ(eval.samples[i].below_margin, single.below_margin);
    EXPECT_EQ(eval.samples[i].structure_name, single.structure_name);
  }

  // Expect two separate contiguous low-clearance spans: [1, 2] and [4, 5].
  ASSERT_EQ(eval.low_clearance_spans.size(), 2u);
  EXPECT_EQ(eval.low_clearance_spans[0].start_index, 1u);
  EXPECT_EQ(eval.low_clearance_spans[0].end_index, 2u);
  EXPECT_FALSE(eval.low_clearance_spans[0].collided);
  EXPECT_EQ(eval.low_clearance_spans[0].worst_sample_index, 2u);
  EXPECT_EQ(eval.low_clearance_spans[0].structure_name, "north_block");
  EXPECT_NEAR(eval.low_clearance_spans[0].min_clearance_m, 0.02, kTightTolM);

  EXPECT_EQ(eval.low_clearance_spans[1].start_index, 4u);
  EXPECT_EQ(eval.low_clearance_spans[1].end_index, 5u);
  EXPECT_TRUE(eval.low_clearance_spans[1].collided);
  EXPECT_EQ(eval.low_clearance_spans[1].worst_sample_index, 5u);
  EXPECT_EQ(eval.low_clearance_spans[1].structure_name, "mid_pillar");
  EXPECT_NEAR(eval.low_clearance_spans[1].min_clearance_m, -0.20, kTightTolM);

  // Clean path produces empty low_clearance_spans and collided == false.
  const std::array<FootprintPose2d, 2> clean_poses = {poses[0], poses[6]};
  const auto clean_eval =
      EvaluateFootprintClearance(clean_poses, kBumper, field, kMarginM);
  EXPECT_FALSE(clean_eval.collided);
  EXPECT_FALSE(clean_eval.below_margin);
  EXPECT_TRUE(clean_eval.low_clearance_spans.empty());
  EXPECT_GT(clean_eval.min_clearance_m, 1.0);
}

// REQ-DEV-57: Non-finite poses, invalid bumper or field dimensions, negative
// or non-finite margin, empty path spans, and malformed keep-out structs fail
// closed with std::invalid_argument.
TEST(FootprintClearanceTest, RejectsInvalidAndNonFiniteInputsFailClosed) {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  const FieldConfig valid_field{.length_m = kFieldLengthM,
                                .width_m = kFieldWidthM};
  const FootprintPose2d valid_pose{.x_m = 4.0, .y_m = 4.0, .yaw_rad = 0.0};

  // Non-finite poses.
  for (const FootprintPose2d& bad_pose : {
           FootprintPose2d{kNaN, 4.0, 0.0},
           FootprintPose2d{4.0, kInf, 0.0},
           FootprintPose2d{4.0, 4.0, -kInf},
       }) {
    EXPECT_THROW((void)ComputeFootprintCorners(bad_pose, kChassisFootprint),
                 std::invalid_argument);
    EXPECT_THROW((void)ComputeFootprintClearance(bad_pose, kChassisFootprint,
                                                 valid_field),
                 std::invalid_argument);
    const std::array<FootprintPose2d, 2> seq = {valid_pose, bad_pose};
    EXPECT_THROW(
        (void)EvaluateFootprintClearance(seq, kChassisFootprint, valid_field),
        std::invalid_argument);
  }

  // Invalid bumper dimensions.
  for (const RectangularFootprint& bad_bumper : {
           RectangularFootprint{0.0, 0.9},
           RectangularFootprint{-0.5, 0.9},
           RectangularFootprint{kNaN, 0.9},
           RectangularFootprint{0.8, 0.0},
           RectangularFootprint{0.8, kInf},
       }) {
    EXPECT_THROW(
        (void)ComputeFootprintClearance(valid_pose, bad_bumper, valid_field),
        std::invalid_argument);
  }

  // Invalid field dimensions.
  for (const FieldConfig& bad_field : {
           FieldConfig{0.0, kFieldWidthM},
           FieldConfig{-1.0, kFieldWidthM},
           FieldConfig{kNaN, kFieldWidthM},
           FieldConfig{kFieldLengthM, kInf},
       }) {
    EXPECT_THROW((void)ComputeFootprintClearance(valid_pose, kChassisFootprint,
                                                 bad_field),
                 std::invalid_argument);
  }

  // Invalid margin_m.
  for (const double bad_margin : {-0.01, kNaN, kInf}) {
    EXPECT_THROW((void)ComputeFootprintClearance(valid_pose, kChassisFootprint,
                                                 valid_field, bad_margin),
                 std::invalid_argument);
  }

  // Empty poses span.
  EXPECT_THROW(
      (void)EvaluateFootprintClearance(std::span<const FootprintPose2d>{},
                                       kChassisFootprint, valid_field),
      std::invalid_argument);

  // Hand-constructed invalid keep-outs (unnamed, degenerate polygon, bowtie).
  FieldConfig unnamed_field = valid_field;
  unnamed_field.keepouts.push_back(FieldKeepout{
      .name = "",
      .kind = FieldKeepoutKind::kBox,
      .x_m = 4.0,
      .y_m = 4.0,
      .length_m = 1.0,
      .width_m = 1.0,
  });
  EXPECT_THROW((void)ComputeFootprintClearance(valid_pose, kChassisFootprint,
                                               unnamed_field),
               std::invalid_argument);

  FieldConfig bowtie_field = valid_field;
  bowtie_field.keepouts.push_back(FieldKeepout{
      .name = "bowtie",
      .kind = FieldKeepoutKind::kPolygon,
      .vertices = {{0.0, 0.0}, {2.0, 2.0}, {2.0, 0.0}, {0.0, 2.0}},
  });
  EXPECT_THROW((void)ComputeFootprintClearance(valid_pose, kChassisFootprint,
                                               bowtie_field),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::geometry
