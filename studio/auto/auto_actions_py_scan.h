#pragma once

// Offline read-only discovery of student-coded Python autonomous actions
// (`DynamicActionSpec`, `DynamicActions`, and `.register*` calls) for
// `//studio/auto:auto_api`.

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

// Scans Python source text directly for static action declarations, resolving
// simple file-local constant assignments and skipping comments/docstrings.
void ScanPythonSourceForActions(std::string_view src,
                                const std::string& rel_file_path,
                                std::vector<LoadedAction>& actions);

// Walks bounded Python source roots under `robot_dir` (including directories
// referenced by `robot.toml` `node` labels and `main_processor/`) and merges
// discovered Python actions without overwriting explicit TOML/manifest entries.
void DiscoverPythonActions(const std::filesystem::path& robot_dir,
                           const std::vector<std::string>& node_targets,
                           std::vector<LoadedAction>& actions,
                           std::vector<std::string>& warnings);

}  // namespace studio::auto_builder::internal
