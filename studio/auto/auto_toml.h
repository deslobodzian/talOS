#pragma once

// Internal TOML readers, comment-preserving autonomous.toml patcher, and LCS
// unified diff builder for `//studio/auto:auto_api`.

#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "toml.hpp"

namespace studio::auto_builder::internal {

struct LoadedRoutine {
  std::string name;
  std::vector<std::string> steps;
  bool has_start_pose = false;
  double start_x_m = 0.0;
  double start_y_m = 0.0;
  double start_yaw_rad = 0.0;
};

struct LoadedPose {
  std::string name;
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
};

enum class ActionKind {
  kToml,
  kCpp,
  kPython,
  kManifest,
};

std::string_view ActionKindToString(ActionKind kind) noexcept;
ActionKind ParseActionKind(std::string_view raw,
                           ActionKind fallback = ActionKind::kToml) noexcept;

struct LoadedAction {
  std::string name;
  ActionKind kind = ActionKind::kToml;
  std::string subsystem;
  std::string source;
  std::string summary;
  std::optional<double> default_timeout_s;
  std::vector<std::string> requirements;
  bool has_explicit_requirements = false;
  std::string file_path;  // repo-relative POSIX path when discovered in source
  int line = 0;           // 1-based line number when discovered in source
};

// Returns effective subsystem requirements matching ActionRegistry semantics:
// explicit `requirements` when set, otherwise `{subsystem}` if non-empty.
std::vector<std::string> EffectiveActionRequirements(
    const LoadedAction& action);

enum class RoutineTomlOp {
  kUpsert,
  kDelete,
};

struct RoutineTomlPatchResult {
  bool ok = false;
  int http_status = 200;
  std::string code;
  std::string error;
  std::string patched_toml;
};

struct TrajectoriesPatch {
  // Keys to remove from top-level `[trajectories]`.
  std::set<std::string> remove_keys;
  // Keys to update or insert as `key = "<value>"` (each key must satisfy
  // `frc::trajectory::IsValidRoutineSegment`).
  std::map<std::string, std::string> set_entries;
  // When true and `set_entries` is non-empty, create a top-level
  // `[trajectories]` table if absent.
  bool create_section_if_missing = false;
};

// Returns true iff `name` is a valid bare TOML key for a routine name:
// `[A-Za-z0-9_][A-Za-z0-9_-]*` (no dots `.`, spaces, or TOML metacharacters).
bool IsValidRoutineName(std::string_view name) noexcept;

// Returns true iff `toml_text` defines a top-level `[trajectories]` table.
bool HasTrajectoriesSection(std::string_view toml_text);

// Parses the top-level `[trajectories]` table (key -> raw path string).
std::map<std::string, std::string> ParseTrajectoriesTable(
    std::string_view toml_text);

// Comment-preservingly removes and/or updates/inserts entries in top-level
// `[trajectories]` of `original_toml` and validates that the output parses
// cleanly as TOML. Sets `*changed_out` (when non-null) to whether the output
// differs from `original_toml`.
RoutineTomlPatchResult PatchTrajectoriesToml(std::string_view original_toml,
                                             const TrajectoriesPatch& patch,
                                             bool* changed_out = nullptr);

// Extracts poses, actions, and routines from a resolved
// `[subsystems.autonomous]` (or standalone `[subsystem]`) TOML table.
void ParseAutonomousPoses(const toml::table& auto_tbl,
                          std::vector<LoadedPose>& out_poses);
void ParseAutonomousActions(const toml::table& auto_tbl,
                            std::vector<LoadedAction>& out_actions);
void ParseAutonomousRoutines(const toml::table& auto_tbl,
                             std::vector<LoadedRoutine>& out_routines);

// Re-parses routines directly from standalone `autonomous.toml` text.
bool ParseRoutinesFromAutonomousTomlText(
    std::string_view toml_text, std::vector<LoadedRoutine>& out_routines,
    std::string& out_error);

// Formats one `[subsystem.routine.<name>]` TOML table block.
std::string FormatRoutineTomlSnippet(const std::string& name,
                                     const std::vector<std::string>& steps,
                                     bool has_start_pose, double start_x_m,
                                     double start_y_m, double start_yaw_rad);

// Comment-preservingly updates `[subsystem] routines = [...]` and
// `[subsystem.routine.<name>]` for upsert, rename, or delete, and validates
// that the resulting document parses cleanly as TOML.
RoutineTomlPatchResult PatchAutonomousToml(std::string_view original_toml,
                                           const std::string& routine_name,
                                           const std::string& snippet,
                                           RoutineTomlOp op,
                                           std::string_view rename_from = "",
                                           bool ensure_routines_key = true);

// Computes a standard unified diff with `context_lines` lines of context.
std::string BuildUnifiedDiff(const std::string& file_path,
                             std::string_view before_text,
                             std::string_view after_text,
                             std::size_t context_lines = 3);

}  // namespace studio::auto_builder::internal
