// Which frame an AprilTag layout file is written in.

#pragma once

#include <nlohmann/json.hpp>
#include <string>

namespace talos::simulation::mujoco {

// Whether a tag layout is in WPILib's frame of 2026 and before, its origin in
// the Blue wall's corner, rather than the MuJoCo world's, the field's centre.
// The rule is the vision library's (core/field_layout.cc), which must read a
// file alike: what "origin" says, else no negative coordinate and one past the
// half extent.
// Throws std::invalid_argument, starting with `where`, on an origin it cannot
// use.
bool UsesBlueWallOrigin(const nlohmann::json& root, const nlohmann::json& tags,
                        double length_m, double width_m,
                        const std::string& where);

}  // namespace talos::simulation::mujoco
