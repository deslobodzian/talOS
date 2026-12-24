#pragma once

// Field-anchored corridor and heading gates for `SpatialPath`.
// A `SpatialGate` is pinned to field coordinates rather than arc length `s_m`,
// so moving unrelated waypoints leaves the gate anchored to its physical
// passage and automatically updates every traversal interval when the path is
// built.

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace frc::trajectory {

// Default pre-entry alignment distance (m) over which heading blends cleanly
// into the gate's selected allowed heading and heading weight ramps up.
inline constexpr double kDefaultGatePreEntryAlignM = 0.6;

// Default allowed heading deviation (rad) inside a gate.
inline constexpr double kDefaultGateHeadingToleranceRad = 0.08;

// Field-anchored passage gate constraining lateral walls (potentially
// asymmetric left/right), robot heading, and optional linear speed whenever a
// spatial path traverses it in either direction.
struct SpatialGate {
  std::string name;
  double entry_x_m = 0.0;
  double entry_y_m = 0.0;
  double exit_x_m = 0.0;
  double exit_y_m = 0.0;
  // Lateral clearance from the entry->exit centerline along its +left normal
  // (`corridor_left_m`) and -left normal (`corridor_right_m`). Reversed
  // automatically for reverse (exit->entry) traversals and swapped under
  // `AllianceFlip::kMirror`.
  double corridor_left_m = 0.25;
  double corridor_right_m = 0.25;
  // Non-empty list of allowed field-frame robot headings in radians (mod 2*pi),
  // e.g. {0.0, pi} or {-pi/2, pi/2} for symmetric/bidirectional passage.
  std::vector<double> allowed_headings_rad;
  // Non-negative angular tolerance around each allowed heading (rad, [0, pi]).
  double heading_tolerance_rad = kDefaultGateHeadingToleranceRad;
  // Optional linear speed cap (m/s) enforced throughout the gate.
  std::optional<double> max_linear_mps;
  // Optional arc-length distance (m) before gate entry used to align heading
  // and ramp up heading weight (defaults to kDefaultGatePreEntryAlignM).
  std::optional<double> pre_entry_align_m;
};

// Canonical `.path.json` gate specification (identical fields to SpatialGate).
using SpatialGateSpec = SpatialGate;

// One resolved pass of a `SpatialPath` through a `SpatialGate`.
struct SpatialGateTraversal {
  std::size_t gate_index = 0;
  std::string name;
  double s_enter_m = 0.0;
  double s_exit_m = 0.0;
  // True when traversing entry->exit, false when traversing exit->entry.
  bool forward = true;
  // Continuous unwrapped heading (rad) selected from `allowed_headings_rad`.
  double selected_heading_rad = 0.0;
};

}  // namespace frc::trajectory
