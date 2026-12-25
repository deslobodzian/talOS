#pragma once

// Exact signed-distance clearance between a rotated rectangular robot bumper
// footprint and a field's floor perimeter (`length_m x width_m`, centred on the
// origin) plus static keep-out structures (oriented/axis-aligned boxes and
// convex or general simple 2D polygons) (REQ-DEV-57).
//
// Pure, zero-external-dependency geometry (depends only on
// `//talOS/configuration:field_config` and the C++ standard library). Never
// approximates the rotated bumper with an axis-aligned bounding box.

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/field_config.h"

namespace talos::geometry {

// Default clearance warning threshold (5 cm) when callers do not supply a
// custom margin.
inline constexpr double kDefaultFootprintClearanceMarginM = 0.05;

// Authoritative structure names reported for the four field perimeter walls.
inline constexpr std::string_view kFieldPerimeterXMinName =
    "field_perimeter_x_min";
inline constexpr std::string_view kFieldPerimeterXMaxName =
    "field_perimeter_x_max";
inline constexpr std::string_view kFieldPerimeterYMinName =
    "field_perimeter_y_min";
inline constexpr std::string_view kFieldPerimeterYMaxName =
    "field_perimeter_y_max";

// 2D pose in the field frame (+X toward the Blue wall, +Y left, CCW+
// yaw_rad).
struct FootprintPose2d {
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};

  bool operator==(const FootprintPose2d&) const = default;
};

// Rectangular robot bumper dimensions in the robot body frame:
//   length_m along robot +X (front-to-back)
//   width_m  along robot +Y (side-to-side)
struct RectangularFootprint {
  double length_m{0.0};
  double width_m{0.0};

  bool operator==(const RectangularFootprint&) const = default;
};

// Exact clearance result for a single robot pose against the field perimeter
// walls and all keep-out regions in `FieldConfig`.
struct FootprintClearanceResult {
  // Minimum signed distance (metres) from the rotated bumper rectangle to any
  // field perimeter wall or keep-out structure. Positive when strictly clear,
  // zero when touching, negative when penetrating (magnitude = penetration
  // depth in metres).
  double min_clearance_m{0.0};
  // True iff `min_clearance_m < 0.0`.
  bool collided{false};
  // True iff `min_clearance_m < margin_m`.
  bool below_margin{false};
  // Name of the offending perimeter wall (`kFieldPerimeter*Name`) or keep-out
  // structure achieving `min_clearance_m`.
  std::string structure_name;
  // Pose evaluated.
  FootprintPose2d pose;
};

// Per-sample clearance record for path/rollout-wide evaluation.
struct FootprintClearanceSample {
  std::size_t sample_index{0};
  FootprintPose2d pose;
  double clearance_m{0.0};
  bool collided{false};
  bool below_margin{false};
  std::string structure_name;
};

// Contiguous inclusive sample range `[start_index, end_index]` along a path or
// rollout where clearance is below `margin_m` (including collisions).
struct FootprintClearanceSpan {
  std::size_t start_index{0};
  std::size_t end_index{0};
  double min_clearance_m{0.0};
  bool collided{false};
  std::size_t worst_sample_index{0};
  std::string structure_name;
};

// Aggregate clearance evaluation across a sequence of poses (ideal path or
// closed-loop rollout).
struct FootprintClearanceEvaluation {
  double min_clearance_m{0.0};
  bool collided{false};
  bool below_margin{false};
  std::string structure_name;
  std::size_t worst_sample_index{0};
  FootprintPose2d worst_pose;
  std::vector<FootprintClearanceSample> samples;
  std::vector<FootprintClearanceSpan> low_clearance_spans;
};

// Returns the 4 corners of the rotated rectangular bumper in CCW order:
//   [0] front-left (+length_m/2, +width_m/2)
//   [1] rear-left  (-length_m/2, +width_m/2)
//   [2] rear-right (-length_m/2, -width_m/2)
//   [3] front-right (+length_m/2, -width_m/2)
// Throws std::invalid_argument on non-finite pose or non-finite/non-positive
// footprint dimensions.
std::array<talos::config::FieldPoint2d, 4> ComputeFootprintCorners(
    const FootprintPose2d& pose, const RectangularFootprint& footprint);

// Computes exact signed distance from the rotated rectangular bumper at `pose`
// to the 4 field perimeter walls (`[0, field.length_m] x [0, field.width_m]`)
// and all keep-out regions in `field.keepouts`.
//
// Throws std::invalid_argument (fail closed) on non-finite pose, invalid
// footprint or field dimensions, invalid/degenerate keep-outs, or non-finite/
// negative `margin_m`.
FootprintClearanceResult ComputeFootprintClearance(
    const FootprintPose2d& pose, const RectangularFootprint& footprint,
    const talos::config::FieldConfig& field,
    double margin_m = kDefaultFootprintClearanceMarginM);

// Evaluates exact footprint clearance across every pose in `poses`.
//
// Pre-validates and prepares keep-out geometry once across the sequence,
// failing closed (throwing std::invalid_argument) on empty `poses`, any
// non-finite pose, or invalid footprint, field, keep-out, or `margin_m`.
FootprintClearanceEvaluation EvaluateFootprintClearance(
    std::span<const FootprintPose2d> poses,
    const RectangularFootprint& footprint,
    const talos::config::FieldConfig& field,
    double margin_m = kDefaultFootprintClearanceMarginM);

}  // namespace talos::geometry
