#pragma once

// Public entry point for MuJoCo simulation gateway binaries built with
// talos_mujoco_gateway (//talOS/build:mujoco.bzl). All MuJoCo and gateway
// internals live behind gateway_runner's implementation_deps so external
// callers see only game.h and this declaration.

#include <string_view>

#include "talOS/simulation/mujoco/game.h"

namespace talos::simulation::mujoco {

// Runs a MuJoCo gateway process and returns main()'s exit code.
// `target` is the Bazel label reported by --describe and the live registry;
// `source_repository` is the caller binary's BAZEL_CURRENT_REPOSITORY for
// resolving `default_field_rlocation` in runfiles (empty selects the flat
// carpet when `[simulation.mujoco] field_model` is unset); `make_rules` builds
// the gateway's GameRules (or returns nullptr for a world with no game rules).
int RunMujocoGateway(int argc, char** argv, std::string_view target,
                     std::string_view source_repository,
                     std::string_view default_field_rlocation,
                     GameRulesFactory make_rules);

}  // namespace talos::simulation::mujoco
