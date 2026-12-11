#pragma once

// Bazel runfile lookup for tests: the path of a `data` dependency, or a
// failure that says which one is missing, instead of an empty string that
// surfaces later as a confusing exec or open error.

#include <string>
#include <string_view>

namespace talos::testing {

// The local path of `rlocation_path` (as `$(rlocationpath ...)` spells it,
// e.g. "_main/talOS/bridge/hardware_node"). Throws std::runtime_error when
// the runfiles cannot be found or the file is not among them.
std::string Runfile(std::string_view rlocation_path);

// Runfile() of the rlocation path held by environment variable `env_var`,
// the way a BUILD target passes one: env = {"VAR": "$(rlocationpath ...)"}.
// Throws std::runtime_error when the variable is unset or empty.
std::string RunfileFromEnv(const char* env_var);

}  // namespace talos::testing
