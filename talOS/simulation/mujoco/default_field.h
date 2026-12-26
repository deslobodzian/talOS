#pragma once

#include <functional>
#include <string>
#include <string_view>

namespace talos::simulation::mujoco {

// The field model a program bundles in its runfiles, looked up when called:
// MujocoGatewayExtension::Options::default_field. Empty, for the flat carpet,
// when `rlocation` is. `source_repository` is the program's
// BAZEL_CURRENT_REPOSITORY. The result throws std::invalid_argument when the
// file is missing.
std::function<std::string()> DefaultField(std::string_view argv0,
                                          std::string_view source_repository,
                                          std::string_view rlocation);

}  // namespace talos::simulation::mujoco
