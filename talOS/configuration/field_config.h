#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace talos::config {

// Minimum vertex count, edge length, and enclosed area for a valid 2D keep-out
// polygon.
inline constexpr std::size_t kMinFieldKeepoutPolygonVertices = 3;
inline constexpr double kMinFieldKeepoutEdgeLengthM = 1e-9;
inline constexpr double kMinFieldKeepoutPolygonAreaM2 = 1e-12;

// 2D point in the field frame (WPILib 2027: origin at the field
// centre, +X toward the Blue alliance wall, +Y left, metres).
struct FieldPoint2d {
  double x_m{0.0};
  double y_m{0.0};

  bool operator==(const FieldPoint2d&) const = default;
};

// Geometric primitive kind for a static field keep-out region.
enum class FieldKeepoutKind {
  kBox,      // Axis-aligned or oriented rectangle.
  kPolygon,  // Simple 2D polygon (convex or non-convex, >= 3 vertices).
};

// A static solid field structure in field-frame coordinates (x within
// +/- length_m / 2, y within +/- width_m / 2, CCW+ yaw_rad).
//
// Storing all field structures in the one field frame allows both
// Blue and Red paths (under either rotate or mirror alliance flips) to be
// checked against the same authoritative geometry without symmetry errors.
//
// For `kBox`:
//   `x_m`, `y_m` give the box center; `length_m` (> 0) and `width_m` (> 0)
//   give full extents along the box's local +X and +Y axes; `yaw_rad` is the
//   CCW rotation in radians (0.0 for axis-aligned boxes); `vertices` is empty.
// For `kPolygon`:
//   `vertices` holds >= 3 finite boundary vertices (CCW or CW, without
//   repeating the first vertex at the end).
struct FieldKeepout {
  std::string name;
  FieldKeepoutKind kind{FieldKeepoutKind::kBox};
  double x_m{0.0};
  double y_m{0.0};
  double length_m{0.0};
  double width_m{0.0};
  double yaw_rad{0.0};
  std::vector<FieldPoint2d> vertices;

  bool operator==(const FieldKeepout&) const = default;
};

// Optional `[field]`: the field's floor in the field frame, x from 0 to
// length_m and y from 0 to width_m (metres), plus optional static keep-out
// geometry loaded from `[field] keepouts = "<relative-path.toml>"`.
// A file that sets `[field]` sets `length_m` and `width_m` (each a finite
// number above 0), and optionally `keepouts`. Unset, talOS knows no field size.
struct FieldConfig {
  double length_m{0.0};
  double width_m{0.0};
  // Resolved keep-out TOML path when `[field] keepouts` is set; empty when
  // unset.
  std::string keepouts_path;
  // Parsed field-frame keep-out structures (empty when unset).
  std::vector<FieldKeepout> keepouts;

  bool operator==(const FieldConfig&) const = default;
};

// Validates a single `FieldKeepout` fail-closed. Throws std::invalid_argument
// naming `context` and the invalid property when the keep-out has an empty or
// NUL-containing name, unknown kind, non-finite values, non-positive box
// extents, fewer than 3 polygon vertices, zero-length edges, degenerate/zero
// area, 180-degree spike fold-backs, or self-intersecting boundaries.
void ValidateFieldKeepout(const FieldKeepout& keepout,
                          std::string_view context = "keepout");

// Validates `FieldConfig` dimensions (`length_m > 0`, `width_m > 0`, finite)
// and every entry in `field.keepouts` (including unique names). Throws
// std::invalid_argument on any invalid property.
void ValidateFieldConfig(const FieldConfig& field,
                         std::string_view context = "[field]");

}  // namespace talos::config
