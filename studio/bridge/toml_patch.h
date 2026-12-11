#pragma once

// Comment-preserving surgical TOML patching, target file resolution, SHA-256
// digest computation, path confinement, and atomic save-back for opt-in
// disabled-only Studio tuning (REQ-SAFE-35, REQ-SAFE-49).
//
// Zero RTMS, IPC, or network dependencies so every safety boundary (forbidden
// `commissioned`/`can_id` keys, symlink/path-escape refusal, SHA-256 conflict
// detection, and comment preservation) is unit-tested hermetically.

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/config.h"

namespace studio {

// Canonical snapshot of a motor's tunable closed-loop and MotionMagic fields.
struct MotorTuningSnapshot {
  std::array<talos::hardware::Gains, 3> slots{};
  double cruise_velocity_rps{0.0};
  double acceleration_rps2{0.0};
  double jerk_rps3{0.0};
  double motion_magic_expo_kv{talos::hardware::kDefaultMotionMagicExpoKv};
  double motion_magic_expo_ka{talos::hardware::kDefaultMotionMagicExpoKa};

  bool operator==(const MotorTuningSnapshot&) const = default;
};

// Resolved on-disk TOML target for a subsystem motor or parameter.
struct TomlTargetFile {
  std::string path;
  // True when `path` is a `[[subsystems]]` file with a `[subsystem]` header
  // (motors live at `[motors.<name>]`, params under `[subsystem]` / top-level).
  // False when `path` uses `[subsystems.<subsys>...]` tables.
  bool subsystem_file{false};
};

struct TomlPatchResult {
  bool ok{false};
  // Suggested HTTP status code on failure (400, 403, 404, 409, 500, 501).
  int status{200};
  std::string error;
  std::string error_code;
  std::string target_file;
  std::string patched_content;
  std::string toml_patch;
  std::string sha256;
  std::string expected_sha256;
};

// Returns true when `key` (or any dotted segment of `key`) names a forbidden
// safety/identity key (`commissioned`, `can_id`, or a framework/hardware-limit
// key) that Studio tuning must never patch on disk (REQ-SAFE-49).
bool IsForbiddenTuningParamKey(std::string_view key) noexcept;

// Computes a deterministic SHA-256 digest of a robot config and all of its
// resolved TOML files (single-file configs return the raw file SHA-256).
// Returns empty string if any file cannot be read.
std::string ComputeConfigSha256(const std::string& config_path);

// Lists every resolved TOML file backing `config_path` (unique, deterministic).
std::vector<std::string> ResolveConfigTomlFiles(const std::string& config_path);

// Resolves which TOML file defines `subsystem`'s motor `motor_name`.
std::optional<TomlTargetFile> LocateMotorTomlFile(
    const std::string& config_path, std::string_view subsystem,
    std::string_view motor_name);

// Resolves which TOML file defines `subsystem`'s scalar parameter `key`.
std::optional<TomlTargetFile> LocateParamTomlFile(
    const std::string& config_path, std::string_view subsystem,
    std::string_view key);

// Formats a finite double as a clean TOML float literal (never `-0.0`, always
// carrying a decimal point or exponent).
std::string FormatTomlFloat(double value);

// Generates a comment-preserving patched copy of `original_toml` and a clean
// copy-pasteable TOML snippet for one motor slot (0..2) plus MotionMagic
// changes compared against `saved`.
TomlPatchResult PatchMotorTomlText(
    std::string_view original_toml, bool subsystem_file,
    std::string_view subsystem, std::string_view motor_name, std::uint8_t slot,
    const MotorTuningSnapshot& desired, const MotorTuningSnapshot& saved);

// Generates a comment-preserving patched copy of `original_toml` and a clean
// copy-pasteable TOML snippet for a single numeric subsystem parameter.
TomlPatchResult PatchParamTomlText(std::string_view original_toml,
                                   bool subsystem_file,
                                   std::string_view subsystem,
                                   std::string_view key, double value);

// Builds a preview/copy patch for a motor (optional `slot`: when nullopt,
// formats every slot differing from `saved`, or slot 0 if none differ).
// Works even on read-only bundles without a write root.
TomlPatchResult BuildMotorPatchPreview(const std::string& config_path,
                                       std::string_view subsystem,
                                       std::string_view motor_name,
                                       std::optional<std::uint8_t> slot,
                                       const MotorTuningSnapshot& desired,
                                       const MotorTuningSnapshot& saved);

// Builds a preview/copy patch for a scalar subsystem parameter.
TomlPatchResult BuildParamPatchPreview(const std::string& config_path,
                                       std::string_view subsystem,
                                       std::string_view key, double value);

// Validates confinement under `write_root`, checks `expected_sha256` against
// live disk state, patches `target_file` while preserving comments, verifies
// `commissioned`/`can_id` immutability and full RobotConfig re-parse, and
// atomically writes temp+fsync+rename.
TomlPatchResult SaveMotorTomlPatch(
    const std::string& config_path, const std::filesystem::path& write_root,
    std::string_view subsystem, std::string_view motor_name, std::uint8_t slot,
    const MotorTuningSnapshot& desired, const MotorTuningSnapshot& saved,
    std::string_view expected_sha256);

TomlPatchResult SaveParamTomlPatch(const std::string& config_path,
                                   const std::filesystem::path& write_root,
                                   std::string_view subsystem,
                                   std::string_view key, double value,
                                   std::string_view expected_sha256);

}  // namespace studio
