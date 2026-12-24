#pragma once

// TOML parser for full-field Blue-origin keep-out geometry files referenced
// from `[field] keepouts = "<relative-path.toml>"` (REQ-DEV-51).

#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/field_config.h"

namespace talos::config {

// Parses a field keep-out TOML document string into full-field Blue-origin
// `FieldKeepout` regions. Every error names `source_label` and the offending
// key or entry.
//
// Supported TOML schema:
//
//   # Axis-aligned box (bounds form):
//   [[keepout]]
//   name = "structure_a"
//   kind = "box"
//   x_min_m = 4.0
//   x_max_m = 5.2
//   y_min_m = 1.3
//   y_max_m = 3.0
//
//   # Oriented or axis-aligned box (center/extent form; yaw_rad defaults 0.0):
//   [[keepout]]
//   name = "structure_b"
//   kind = "box"
//   x_m = 8.0
//   y_m = 4.0
//   length_m = 1.2
//   width_m = 0.8
//   yaw_rad = 0.5
//
//   # Convex or general simple 2D polygon (>= 3 finite vertices):
//   [[keepout]]
//   name = "structure_c"
//   kind = "polygon"
//   vertices = [[1.0, 1.0], [2.0, 1.0], [2.0, 2.0], [1.0, 2.0]]
//
// Fails closed (throws std::invalid_argument) on unknown keys, duplicate
// names, mixed box forms, non-finite values, non-positive extents, degenerate
// boxes or polygons (< 3 vertices, zero-length edges, collinear/zero area,
// 180-degree spikes, or self-intersecting boundaries).
std::vector<FieldKeepout> ParseFieldKeepoutsString(
    std::string_view toml_content,
    std::string_view source_label = "field_keepouts");

// Reads and parses a field keep-out TOML file on disk. Fails closed (throws
// std::invalid_argument naming `path`) if the file is missing, unreadable, a
// directory, or fails schema/geometry validation.
std::vector<FieldKeepout> ParseFieldKeepoutsFile(const std::string& path);

}  // namespace talos::config
