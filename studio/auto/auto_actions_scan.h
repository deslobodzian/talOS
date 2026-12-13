#pragma once

// Offline read-only discovery of `auto_actions.json` v1 action manifests
// (emitted by `ActionRegistry::ExportManifestJson()`) for
// `//studio/auto:auto_api`.

#include <filesystem>
#include <string>
#include <vector>

#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

// Merges `incoming` into `actions` without overwriting explicit TOML/manifest
// metadata.
void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming);

// Reads an `auto_actions.json` v1 manifest from a regular (non-symlink) file
// up to 1 MiB, merging valid actions into `actions` and recording any
// malformed/unreadable manifest issues in `warnings`.
void DiscoverActionManifest(const std::filesystem::path& manifest_path,
                            std::vector<LoadedAction>& actions,
                            std::vector<std::string>& warnings);

}  // namespace studio::auto_builder::internal
