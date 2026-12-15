#pragma once

// Internal path-confinement and autonomous.toml trajectory-sync helpers shared
// across studio/auto/auto_api_io.cc and studio/auto/auto_path_api.cc.

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

struct PendingTomlSync {
  bool needed = false;
  std::filesystem::path abs_toml;
  TrajectoriesPatch patch;
  std::string patched_toml;
};

std::string PathStemWithoutSuffix(const std::filesystem::path& p);

std::optional<Response> EnsureSafeTrajectoriesParent(
    const WorkspaceState& state, const std::filesystem::path& abs_target,
    std::string_view display_rel);

std::vector<std::string> FindTrajectoryKeysPointingTo(
    const WorkspaceState& state, const std::filesystem::path& abs_target);

std::optional<Response> BuildPendingTomlPatch(const WorkspaceState& state,
                                              PendingTomlSync& sync);

std::optional<Response> WritePendingToml(WorkspaceState& state,
                                         const PendingTomlSync& sync);

void CommitPendingTomlState(WorkspaceState& state, const PendingTomlSync& sync);

}  // namespace studio::auto_builder::internal
