// Monotone cubic Hermite heading slopes (Fritsch-Carlson / PCHIP), asymmetric
// corridor walls, and field-anchored SpatialGate tests.

#include "frc/trajectory/spatial_gate.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "frc/trajectory/alliance_flip.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/mpcc_rollout.h"
#include "frc/trajectory/mpcc_test_support.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/process/test_support.h"

namespace frc::trajectory {
namespace {

using talos::testing::ThrowsContaining;

constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;
constexpr double kHalfDegRad = 0.5 * std::numbers::pi / 180.0;
constexpr double kTestFieldLengthM = 16.0;
constexpr double kTestFieldWidthM = 8.0;

// REQ-DEV-14
// Guards: Fritsch-Carlson / PCHIP monotone Hermite heading slopes eliminate
// heading overshoot when transitioning from a turn (-90 deg) into a
// constant-heading (0 deg) narrow passage segment (< 0.5 deg swing) and across
// heading reversals.
TEST(SpatialGateTest, MonotoneHeadingPreventsOvershootIntoConstantSegment) {
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 1.5, .y_m = 0.7, .yaw_rad = -kHalfPi, .tangent_rad = 0.0},
      {.x_m = 3.8, .y_m = 0.7, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 5.4, .y_m = 0.7, .yaw_rad = 0.0, .tangent_rad = 0.0},
      {.x_m = 7.5, .y_m = 2.5, .yaw_rad = 0.0},
  };
  const SpatialPath path = SpatialPath::FromWaypoints(wps);
  ASSERT_FALSE(path.empty());

  double max_passage_swing_rad = 0.0;
  double max_approach_heading_rad = -kPi;
  std::size_t passage_samples = 0;
  for (const SpatialSample& s : path.samples()) {
    if (s.x_m <= 5.4) {
      max_approach_heading_rad =
          std::max(max_approach_heading_rad, s.heading_rad);
    }
    if (s.x_m >= 3.8 && s.x_m <= 5.4) {
      ++passage_samples;
      max_passage_swing_rad =
          std::max(max_passage_swing_rad, std::abs(WrapAngle(s.heading_rad)));
    }
  }
  EXPECT_GT(passage_samples, 20U);
  EXPECT_LT(max_passage_swing_rad, kHalfDegRad);
  EXPECT_LE(max_approach_heading_rad, 1e-6);

  // Also verify opposite-sign reversal (0 -> +pi/2 -> 0) never overshoots +pi/2
  // or undershoots 0.
  const std::vector<SpatialWaypoint> rev_wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 2.0, .y_m = 0.0, .yaw_rad = kHalfPi},
      {.x_m = 4.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  const SpatialPath rev_path = SpatialPath::FromWaypoints(rev_wps);
  for (const SpatialSample& s : rev_path.samples()) {
    EXPECT_GE(s.heading_rad, -1e-9);
    EXPECT_LE(s.heading_rad, kHalfPi + 1e-9);
  }
}

// REQ-DEV-14
// Guards: a field-anchored SpatialGate stays locked onto its physical lane
// coordinates regardless of dragging an unrelated waypoint that shifts path
// arc-length by several meters.
TEST(SpatialGateTest, FieldAnchoredGateSurvivesUnrelatedWaypointDrag) {
  constexpr double kGateEntryXM = 4.0;
  constexpr double kGateExitXM = 5.2;
  constexpr double kGateYM = 0.7;
  constexpr double kLeftCorridorM = 0.22;
  constexpr double kRightCorridorM = 0.10;
  constexpr double kGateMaxSpeedMps = 1.4;
  constexpr double kHeadingTolRad = 0.08;

  const SpatialGate gate{
      .name = "south_passage",
      .entry_x_m = kGateEntryXM,
      .entry_y_m = kGateYM,
      .exit_x_m = kGateExitXM,
      .exit_y_m = kGateYM,
      .corridor_left_m = kLeftCorridorM,
      .corridor_right_m = kRightCorridorM,
      .allowed_headings_rad = {0.0, kPi},
      .heading_tolerance_rad = kHeadingTolRad,
      .max_linear_mps = kGateMaxSpeedMps,
      .pre_entry_align_m = 0.6,
  };

  const std::vector<SpatialWaypoint> base_wps{
      {.x_m = 2.0, .y_m = kGateYM, .yaw_rad = -kHalfPi, .corridor_m = 0.35},
      {.x_m = 3.5,
       .y_m = kGateYM,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
      {.x_m = 6.0,
       .y_m = kGateYM,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
  };
  std::vector<SpatialWaypoint> dragged_wps = base_wps;
  // Drag start waypoint by > 3 m so all arc-length coordinates shift heavily.
  dragged_wps[0].x_m = 0.5;
  dragged_wps[0].y_m = 3.8;

  const SpatialPath p_base =
      SpatialPath::FromWaypoints(base_wps, {}, {}, {}, {}, 0.02, {&gate, 1});
  const SpatialPath p_drag =
      SpatialPath::FromWaypoints(dragged_wps, {}, {}, {}, {}, 0.02, {&gate, 1});

  ASSERT_EQ(p_base.gate_traversals().size(), 1U);
  ASSERT_EQ(p_drag.gate_traversals().size(), 1U);
  const SpatialGateTraversal& tr_base = p_base.gate_traversals()[0];
  const SpatialGateTraversal& tr_drag = p_drag.gate_traversals()[0];

  // Arc-length entry shifted dramatically, yet physical field entry/exit stayed
  // pinned on the gate.
  EXPECT_GT(tr_drag.s_enter_m - tr_base.s_enter_m, 2.0);
  EXPECT_NEAR(p_drag.sample(tr_drag.s_enter_m).x_m, kGateEntryXM, 0.03);
  EXPECT_NEAR(p_drag.sample(tr_drag.s_exit_m).x_m, kGateExitXM, 0.03);

  std::size_t in_gate_count = 0;
  for (const SpatialSample& s : p_drag.samples()) {
    if (s.x_m >= kGateEntryXM + 0.03 && s.x_m <= kGateExitXM - 0.03) {
      ++in_gate_count;
      EXPECT_LE(s.max_linear_mps, kGateMaxSpeedMps + 1e-6);
      EXPECT_LE(s.corridor_left_m, kLeftCorridorM + 0.02);
      EXPECT_LE(s.corridor_right_m, kRightCorridorM + 0.02);
      EXPECT_LE(std::abs(WrapAngle(s.heading_rad)), kHeadingTolRad);
      EXPECT_GT(s.heading_weight_scale, 1.5);
    }
  }
  EXPECT_GT(in_gate_count, 30U);
}

// REQ-DEV-14
// Guards: multi-pass out-and-back through the same field-anchored gate detects
// both traversals, locks each pass to the nearest allowed heading, and reverses
// asymmetric left/right corridors on the return pass.
TEST(SpatialGateTest, MultiPassOutAndBackCatchesBothPassesAndReversesWalls) {
  constexpr double kGateEntryXM = 4.0;
  constexpr double kGateExitXM = 5.2;
  constexpr double kGateYM = 0.7;
  constexpr double kLeftM = 0.25;
  constexpr double kRightM = 0.09;
  constexpr double kMaxSpeedMps = 1.5;

  const SpatialGate gate{
      .name = "shared_lane",
      .entry_x_m = kGateEntryXM,
      .entry_y_m = kGateYM,
      .exit_x_m = kGateExitXM,
      .exit_y_m = kGateYM,
      .corridor_left_m = kLeftM,
      .corridor_right_m = kRightM,
      .allowed_headings_rad = {0.0, kPi},
      .heading_tolerance_rad = 0.08,
      .max_linear_mps = kMaxSpeedMps,
  };

  const std::vector<SpatialWaypoint> wps{
      {.x_m = 2.0, .y_m = kGateYM, .yaw_rad = 0.0, .corridor_m = 0.40},
      {.x_m = 6.5,
       .y_m = kGateYM,
       .yaw_rad = 0.0,
       .corridor_m = 0.40,
       .stop = true},
      {.x_m = 6.5,
       .y_m = 1.5,
       .yaw_rad = kPi,
       .corridor_m = 0.40,
       .stop = true},
      {.x_m = 6.2,
       .y_m = kGateYM,
       .yaw_rad = kPi,
       .corridor_m = 0.40,
       .tangent_rad = kPi},
      {.x_m = 2.0,
       .y_m = kGateYM,
       .yaw_rad = kPi,
       .corridor_m = 0.40,
       .tangent_rad = kPi},
  };

  const SpatialPath path =
      SpatialPath::FromWaypoints(wps, {}, {}, {}, {}, 0.02, {&gate, 1});
  ASSERT_EQ(path.gate_traversals().size(), 2U);

  const SpatialGateTraversal& pass1 = path.gate_traversals()[0];
  const SpatialGateTraversal& pass2 = path.gate_traversals()[1];
  EXPECT_TRUE(pass1.forward);
  EXPECT_FALSE(pass2.forward);
  EXPECT_LT(pass1.s_exit_m, pass2.s_enter_m);
  EXPECT_NEAR(WrapAngle(pass1.selected_heading_rad), 0.0, 1e-6);
  EXPECT_NEAR(std::abs(WrapAngle(pass2.selected_heading_rad)), kPi, 1e-6);

  const SpatialSample mid1 =
      path.sample(0.5 * (pass1.s_enter_m + pass1.s_exit_m));
  EXPECT_NEAR(mid1.corridor_left_m, kLeftM, 1e-2);
  EXPECT_NEAR(mid1.corridor_right_m, kRightM, 1e-2);
  EXPECT_LE(mid1.max_linear_mps, kMaxSpeedMps + 1e-6);

  const SpatialSample mid2 =
      path.sample(0.5 * (pass2.s_enter_m + pass2.s_exit_m));
  EXPECT_NEAR(mid2.corridor_left_m, kRightM, 1e-2);
  EXPECT_NEAR(mid2.corridor_right_m, kLeftM, 1e-2);
  EXPECT_LE(mid2.max_linear_mps, kMaxSpeedMps + 1e-6);
}

// REQ-DEV-14, REQ-DEV-15
// Guards: closed-loop MPCC with a field-anchored gate aligns heading before
// entry, holds heading within gate tolerance throughout the gate, and respects
// asymmetric left/right corridor walls.
TEST(SpatialGateTest, ClosedLoopMpccHoldsHeadingAndAsymmetricCorridorInGate) {
  constexpr double kGateEntryXM = 4.0;
  constexpr double kGateExitXM = 5.2;
  constexpr double kGateYM = 0.7;
  constexpr double kLeftM = 0.24;
  constexpr double kRightM = 0.09;
  constexpr double kHeadingTolRad = 0.08;

  const SpatialGate gate{
      .name = "narrow_lane",
      .entry_x_m = kGateEntryXM,
      .entry_y_m = kGateYM,
      .exit_x_m = kGateExitXM,
      .exit_y_m = kGateYM,
      .corridor_left_m = kLeftM,
      .corridor_right_m = kRightM,
      .allowed_headings_rad = {0.0, kPi},
      .heading_tolerance_rad = kHeadingTolRad,
      .max_linear_mps = 1.8,
      .pre_entry_align_m = 0.8,
  };

  // Start angled at -90 deg and curving in from +Y toward the gate centerline;
  // no waypoints inside the gate itself.
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 1.5,
       .y_m = 1.6,
       .yaw_rad = -kHalfPi,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
      {.x_m = 3.4,
       .y_m = kGateYM,
       .yaw_rad = -0.35,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
      {.x_m = 6.2,
       .y_m = kGateYM,
       .yaw_rad = 0.25,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
  };
  const SpatialPath path =
      SpatialPath::FromWaypoints(wps, {}, {}, {}, {}, 0.02, {&gate, 1});
  ASSERT_EQ(path.gate_traversals().size(), 1U);

  for (const bool use_dynamics : {false, true}) {
    MpccConfig cfg;
    cfg.max_linear_mps = 2.6;
    cfg.max_linear_accel_mps2 = 4.0;
    cfg.max_angular_radps = 4.0;
    cfg.max_angular_accel_radps2 = 8.0;
    cfg.position_tolerance_m = 0.08;
    cfg.yaw_tolerance_rad = 0.05;
    if (use_dynamics) {
      cfg.dynamics = MakeTestSwerveModel(1.1, 0.20, 0.018);
    }

    const MpccRolloutResult res = RolloutMpcc(path, cfg);
    EXPECT_TRUE(res.finished) << "use_dynamics=" << use_dynamics;
    EXPECT_FALSE(res.any_fallback) << "use_dynamics=" << use_dynamics;

    std::size_t in_gate_ticks = 0;
    double max_gate_heading_err_rad = 0.0;
    double worst_x_m = 0.0;
    double worst_h_rad = 0.0;
    double max_right_excursion_m = 0.0;
    for (const MpccRolloutSample& s : res.samples) {
      if (s.x_m >= kGateEntryXM && s.x_m <= kGateExitXM) {
        ++in_gate_ticks;
        const double herr = std::abs(WrapAngle(s.heading_rad));
        if (herr > max_gate_heading_err_rad) {
          max_gate_heading_err_rad = herr;
          worst_x_m = s.x_m;
          worst_h_rad = WrapAngle(s.heading_rad);
        }
        // Right of gate centerline (+X) is -Y.
        max_right_excursion_m =
            std::max(max_right_excursion_m, kGateYM - s.y_m);
      }
    }
    EXPECT_GT(in_gate_ticks, 10U);
    EXPECT_LE(max_gate_heading_err_rad, kHeadingTolRad)
        << "use_dynamics=" << use_dynamics << " worst_x_m=" << worst_x_m
        << " worst_h_rad=" << worst_h_rad;
    EXPECT_LE(max_right_excursion_m, kRightM)
        << "use_dynamics=" << use_dynamics;
  }
}

// REQ-DEV-15
// Guards: asymmetric corridor walls in MpccController tighten lateral motion on
// the narrow side while still permitting smooth motion on the wide side.
TEST(SpatialGateTest, AsymmetricCorridorEnforcesTightSideWithoutBlockingWide) {
  // Straight path along +X with a gentle curve inside the gate so MPCC tries
  // to cut toward the right (-Y) wall; compare tight right wall (0.04 m)
  // against wide right wall (0.35 m) while keeping the left wall wide (0.35 m)
  // on both.
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 0.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
      {.x_m = 2.0,
       .y_m = 0.0,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = 0.0},
      {.x_m = 4.0,
       .y_m = -0.25,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = -0.35},
      {.x_m = 5.8,
       .y_m = -1.6,
       .yaw_rad = 0.0,
       .corridor_m = 0.35,
       .tangent_rad = -kHalfPi},
  };
  // Gate centered along the curve apex [1.5, 4.1] so the entire curved section
  // lies cleanly inside the gate box.
  const SpatialGate tight_right{
      .name = "tight_right",
      .entry_x_m = 1.5,
      .entry_y_m = 0.0,
      .exit_x_m = 4.1,
      .exit_y_m = -0.25,
      .corridor_left_m = 0.35,
      .corridor_right_m = 0.04,
      .allowed_headings_rad = {0.0},
      .heading_tolerance_rad = 0.15,
  };
  const SpatialGate wide_right{
      .name = "wide_right",
      .entry_x_m = 1.5,
      .entry_y_m = 0.0,
      .exit_x_m = 4.1,
      .exit_y_m = -0.25,
      .corridor_left_m = 0.35,
      .corridor_right_m = 0.35,
      .allowed_headings_rad = {0.0},
      .heading_tolerance_rad = 0.15,
  };

  const SpatialPath p_tight =
      SpatialPath::FromWaypoints(wps, {}, {}, {}, {}, 0.02, {&tight_right, 1});
  const SpatialPath p_wide =
      SpatialPath::FromWaypoints(wps, {}, {}, {}, {}, 0.02, {&wide_right, 1});
  ASSERT_EQ(p_tight.gate_traversals().size(), 1U);
  ASSERT_EQ(p_wide.gate_traversals().size(), 1U);

  MpccConfig cfg;
  cfg.max_linear_mps = 3.5;
  cfg.max_linear_accel_mps2 = 5.5;
  cfg.position_tolerance_m = 0.08;
  cfg.yaw_tolerance_rad = 0.08;

  const MpccRolloutResult r_tight = RolloutMpcc(p_tight, cfg);
  const MpccRolloutResult r_wide = RolloutMpcc(p_wide, cfg);
  ASSERT_TRUE(r_tight.finished);
  ASSERT_TRUE(r_wide.finished);
  EXPECT_FALSE(r_tight.any_fallback);

  const double s_enter = p_tight.gate_traversals()[0].s_enter_m;
  const double s_exit = p_tight.gate_traversals()[0].s_exit_m;
  double max_right_tight_m = 0.0;
  double max_right_wide_m = 0.0;
  for (const MpccRolloutSample& s : r_tight.samples) {
    if (s.progress_s_m >= s_enter && s.progress_s_m <= s_exit) {
      max_right_tight_m = std::max(max_right_tight_m, -s.contour_error_m);
    }
  }
  for (const MpccRolloutSample& s : r_wide.samples) {
    if (s.progress_s_m >= s_enter && s.progress_s_m <= s_exit) {
      max_right_wide_m = std::max(max_right_wide_m, -s.contour_error_m);
    }
  }
  EXPECT_LT(max_right_tight_m, max_right_wide_m - 0.04)
      << "tight=" << max_right_tight_m << " wide=" << max_right_wide_m;
  EXPECT_LT(max_right_tight_m, 0.08);
}

// REQ-DEV-14
// Guards: SpatialPath::flipped() transforms gates, allowed headings, and
// asymmetric left/right corridors identically to building the flipped geometry
// directly (preserving left/right under kRotate and swapping under kMirror).
TEST(SpatialGateTest, RedFlipTransformsGatesAndCorridorsForRotateAndMirror) {
  const FieldDimensions field{kTestFieldLengthM, kTestFieldWidthM};
  const SpatialGate gate{
      .name = "asym_gate",
      .entry_x_m = 4.0,
      .entry_y_m = 0.8,
      .exit_x_m = 5.2,
      .exit_y_m = 0.8,
      .corridor_left_m = 0.26,
      .corridor_right_m = 0.09,
      .allowed_headings_rad = {-kHalfPi, 0.0},
      .heading_tolerance_rad = 0.07,
      .max_linear_mps = 1.6,
      .pre_entry_align_m = 0.5,
  };
  const std::vector<SpatialWaypoint> wps{
      {.x_m = 2.0, .y_m = 0.8, .yaw_rad = 0.0, .corridor_m = 0.35},
      {.x_m = 6.5, .y_m = 0.8, .yaw_rad = 0.0, .corridor_m = 0.35},
  };
  const SpatialPath blue =
      SpatialPath::FromWaypoints(wps, {}, {}, {}, {}, 0.02, {&gate, 1});

  for (const AllianceFlip flip :
       {AllianceFlip::kRotate, AllianceFlip::kMirror}) {
    const SpatialPath flipped = blue.flipped(flip, field);
    ASSERT_EQ(flipped.gates().size(), 1U);
    ASSERT_EQ(flipped.gate_traversals().size(), 1U);

    // Build reference path directly from manually flipped waypoints and gate.
    std::vector<SpatialWaypoint> ref_wps = wps;
    for (SpatialWaypoint& wp : ref_wps) {
      FlipPointUnchecked(wp.x_m, wp.y_m, flip);
      wp.yaw_rad = WrapAngle(FlipHeadingUnwrapped(wp.yaw_rad, flip));
    }
    SpatialGate ref_gate = gate;
    FlipPointUnchecked(ref_gate.entry_x_m, ref_gate.entry_y_m, flip);
    FlipPointUnchecked(ref_gate.exit_x_m, ref_gate.exit_y_m, flip);
    if (flip == AllianceFlip::kMirror) {
      std::swap(ref_gate.corridor_left_m, ref_gate.corridor_right_m);
    }
    for (double& h : ref_gate.allowed_headings_rad) {
      h = WrapAngle(FlipHeadingUnwrapped(h, flip));
    }
    const SpatialPath rebuilt = SpatialPath::FromWaypoints(
        ref_wps, {}, {}, {}, {}, 0.02, {&ref_gate, 1});

    const SpatialGate& fg = flipped.gates()[0];
    EXPECT_NEAR(fg.entry_x_m, ref_gate.entry_x_m, 1e-9);
    EXPECT_NEAR(fg.entry_y_m, ref_gate.entry_y_m, 1e-9);
    EXPECT_NEAR(fg.exit_x_m, ref_gate.exit_x_m, 1e-9);
    EXPECT_NEAR(fg.exit_y_m, ref_gate.exit_y_m, 1e-9);
    if (flip == AllianceFlip::kMirror) {
      EXPECT_DOUBLE_EQ(fg.corridor_left_m, gate.corridor_right_m);
      EXPECT_DOUBLE_EQ(fg.corridor_right_m, gate.corridor_left_m);
    } else {
      EXPECT_DOUBLE_EQ(fg.corridor_left_m, gate.corridor_left_m);
      EXPECT_DOUBLE_EQ(fg.corridor_right_m, gate.corridor_right_m);
    }

    ASSERT_EQ(flipped.samples().size(), rebuilt.samples().size());
    for (std::size_t i = 0; i < flipped.samples().size(); ++i) {
      const SpatialSample& a = flipped.samples()[i];
      const SpatialSample& b = rebuilt.samples()[i];
      EXPECT_NEAR(a.x_m, b.x_m, 1e-6);
      EXPECT_NEAR(a.y_m, b.y_m, 1e-6);
      EXPECT_NEAR(WrapAngle(a.heading_rad - b.heading_rad), 0.0, 1e-6);
      EXPECT_NEAR(a.corridor_left_m, b.corridor_left_m, 1e-6);
      EXPECT_NEAR(a.corridor_right_m, b.corridor_right_m, 1e-6);
      EXPECT_NEAR(a.heading_weight_scale, b.heading_weight_scale, 1e-6);
      EXPECT_NEAR(a.max_linear_mps, b.max_linear_mps, 1e-6);
    }
  }
}

// REQ-DEV-14, REQ-CONTRACT-29
// Guards: `.path.json` files without `"gates"` load identically and do not
// gain a `"gates"` field on canonical serialization; specs with `"gates"`
// round-trip losslessly; malformed gates fail closed.
TEST(SpatialGateTest, JsonBackwardCompatibilityAndGateRoundTrip) {
  const std::string gateless_json =
      "{\n"
      "  \"version\": 2,\n"
      "  \"name\": \"gateless\",\n"
      "  \"sample_spacing_m\": 0.05,\n"
      "  \"default_corridor_m\": 0.35,\n"
      "  \"default_max_speed_mps\": 4,\n"
      "  \"default_max_accel_mps2\": 3.5,\n"
      "  \"waypoints\": [\n"
      "    {\"x_m\": 1, \"y_m\": 1, \"yaw_rad\": 0},\n"
      "    {\"x_m\": 4, \"y_m\": 1, \"yaw_rad\": 0}\n"
      "  ],\n"
      "  \"zones\": [],\n"
      "  \"obstacles\": [],\n"
      "  \"events\": []\n"
      "}\n";
  const SpatialPathSpecLoadResult gateless_parsed =
      ParseSpatialPathSpec(gateless_json, "gateless.path.json");
  ASSERT_TRUE(gateless_parsed) << gateless_parsed.error;
  EXPECT_TRUE(gateless_parsed.spec.gates.empty());
  const std::string gateless_ser =
      SerializeSpatialPathSpec(gateless_parsed.spec);
  EXPECT_EQ(gateless_ser, gateless_json);

  // Add a gate and verify lossless canonical round-trip + CapSpatialPathSpec.
  SpatialPathSpec with_gate = gateless_parsed.spec;
  with_gate.gates.push_back(SpatialGateSpec{
      .name = "lane_a",
      .entry_x_m = 2.0,
      .entry_y_m = 1.0,
      .exit_x_m = 3.0,
      .exit_y_m = 1.0,
      .corridor_left_m = 0.22,
      .corridor_right_m = 0.11,
      .allowed_headings_rad = {-kHalfPi, kHalfPi},
      .heading_tolerance_rad = 0.075,
      .max_linear_mps = 3.2,
      .pre_entry_align_m = 0.65,
  });
  const std::string ser1 = SerializeSpatialPathSpec(with_gate);
  const SpatialPathSpecLoadResult parsed2 =
      ParseSpatialPathSpec(ser1, "with_gate.path.json");
  ASSERT_TRUE(parsed2) << parsed2.error;
  ASSERT_EQ(parsed2.spec.gates.size(), 1U);
  EXPECT_EQ(SerializeSpatialPathSpec(parsed2.spec), ser1);

  const SpatialPathSpec capped = CapSpatialPathSpec(parsed2.spec, 2.5, 3.0);
  ASSERT_TRUE(capped.gates[0].max_linear_mps.has_value());
  EXPECT_DOUBLE_EQ(*capped.gates[0].max_linear_mps, 2.5);

  // Malformed gates fail closed.
  EXPECT_FALSE(ParseSpatialPathSpec(
      R"({"version":2,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":3,"y_m":0,"yaw_rad":0}],
          "gates":[{"entry_x_m":1,"entry_y_m":0,"exit_x_m":2,"exit_y_m":0,
                    "corridor_left_m":0.2,"corridor_right_m":0.2,
                    "allowed_headings_rad":[]}]})",
      "empty_headings"));
  EXPECT_FALSE(ParseSpatialPathSpec(
      R"({"version":2,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":3,"y_m":0,"yaw_rad":0}],
          "gates":[{"entry_x_m":1,"entry_y_m":0,"exit_x_m":1,"exit_y_m":0,
                    "corridor_left_m":0.2,"corridor_right_m":0.2,
                    "allowed_headings_rad":[0]}]})",
      "coincident_endpoints"));
  EXPECT_FALSE(ParseSpatialPathSpec(
      R"({"version":2,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},{"x_m":3,"y_m":0,"yaw_rad":0}],
          "gates":[{"entry_x_m":1,"entry_y_m":0,"exit_x_m":2,"exit_y_m":0,
                    "corridor_left_m":0.2,"corridor_right_m":0.2,
                    "allowed_headings_rad":[0],"heading_tolerance_rad":4.0}]})",
      "bad_tol"));

  // Programmatic invalid gate throws std::invalid_argument.
  const std::vector<SpatialWaypoint> simple_wps{
      {.x_m = 0.0, .y_m = 0.0, .yaw_rad = 0.0},
      {.x_m = 3.0, .y_m = 0.0, .yaw_rad = 0.0},
  };
  SpatialGate bad_gate{
      .entry_x_m = 1.0,
      .entry_y_m = 0.0,
      .exit_x_m = 2.0,
      .exit_y_m = 0.0,
      .corridor_left_m = -0.1,
      .corridor_right_m = 0.2,
      .allowed_headings_rad = {0.0},
  };
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)SpatialPath::FromWaypoints(simple_wps, {}, {}, {}, {}, 0.02,
                                         {&bad_gate, 1});
      },
      "corridor_left_m"));
}

}  // namespace
}  // namespace frc::trajectory
