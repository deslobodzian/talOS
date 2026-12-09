#pragma once

// Offline read-only discovery of student-coded C++ `ActionRegistry::Register*`
// actions and `auto_actions.json` manifests for `//studio/auto:auto_api`.

#include <filesystem>
#include <string>
#include <vector>

#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming);

void DiscoverActionManifest(const std::filesystem::path& manifest_path,
                            std::vector<LoadedAction>& actions,
                            std::vector<std::string>& warnings);

void DiscoverCppActions(const std::filesystem::path& robot_dir,
                        std::vector<LoadedAction>& actions,
                        std::vector<std::string>& warnings);

}  // namespace studio::auto_builder::internal
