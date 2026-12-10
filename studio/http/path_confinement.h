#pragma once

// Canonical directory path confinement shared by studio/review and studio/auto
// (REQ-SAFE-35, REQ-OPS-42).
//
// Rejects paths escaping `root`, symlink leaves, and symlink directory
// components inside `root` while tolerating OS-level symlink ancestors above
// `root` (such as macOS /var -> /private/var). Uses component-wise
// lexically_relative checks rather than string prefix matching.

#include <filesystem>
#include <optional>

namespace studio::http {

struct PathConfinementOptions {
  // When true, both `root` and `candidate` must already exist and `candidate`
  // must be a regular non-symlink file (studio/review config/manifest reads).
  // When false, missing trailing components under `root` are allowed
  // (studio/auto save targets).
  bool require_existing_regular_file = false;
};

// Resolves `candidate` strictly inside `root` (not equal to `root` itself) and
// returns its canonical/weakly-canonical path on success, or std::nullopt on
// any traversal, symlink escape, intermediate symlink inside `root`, invalid
// path, or filesystem error.
std::optional<std::filesystem::path> ConfinePathUnderDir(
    const std::filesystem::path& root, const std::filesystem::path& candidate,
    PathConfinementOptions options = {});

}  // namespace studio::http
