#pragma once

// Offline read-only discovery of student-coded C++ `ActionRegistry::Register*`
// actions and `auto_actions.json` manifests for `//studio/auto:auto_api`.

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming);

void DiscoverActionManifest(const std::filesystem::path& manifest_path,
                            std::vector<LoadedAction>& actions,
                            std::vector<std::string>& warnings);

// Scans C++ source text directly (exposed for unit testing and reuse).
void ScanCppSourceForActions(std::string_view src,
                             const std::string& rel_file_path,
                             std::vector<LoadedAction>& actions);

void DiscoverCppActions(const std::filesystem::path& robot_dir,
                        std::vector<LoadedAction>& actions,
                        std::vector<std::string>& warnings);

}  // namespace studio::auto_builder::internal
