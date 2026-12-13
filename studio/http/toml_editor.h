#pragma once

// Comment-preserving line-level TOML section/key editor and optimistic SHA-256
// regular-file verification shared by `studio/bridge` and `studio/auto`
// (REQ-SAFE-35, REQ-SAFE-49).
//
// Zero RTMS, IPC, or talOS dependencies so every TOML text edit and conflict
// guard is unit-tested hermetically under `//studio/http:http_test`.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace studio::http {

inline constexpr std::uintmax_t kDefaultMaxTomlBytes =
    std::uintmax_t{1024} * 1024;

// Returns the leading spaces and tabs of `line`.
std::string_view LeadingIndent(std::string_view line) noexcept;

// Escapes `text` for use inside a TOML basic string (`"..."`).
std::string EscapeTomlString(std::string_view text);

// Formats a finite double as a clean TOML float literal (never `-0.0`, always
// carrying a decimal point or exponent). Returns `"0.0"` for non-finite inputs.
std::string FormatTomlFloat(double value);

// Formats `segments` as a `[a.b.c]` TOML table header.
std::string FormatTomlTableHeader(std::span<const std::string> segments);

// Formats `segments` as a `a.b.c` dotted TOML key.
std::string JoinTomlDottedKey(std::span<const std::string> segments);

// Parses a TOML dotted key path (`a.b."c".'d'`) into unquoted segments.
std::optional<std::vector<std::string>> ParseTomlDottedPath(
    std::string_view text);

// Parses a standard `[a.b]` TOML table header (rejecting `[[...]]` arrays of
// tables and non-header lines) into unquoted key segments.
std::optional<std::vector<std::string>> ParseTomlTableHeader(
    std::string_view line);

struct TomlAssignment {
  std::vector<std::string> key_path;
  std::string_view lhs_raw;
  std::string_view rhs_raw;
};

// Parses a TOML `key = value` line (stripping any trailing unquoted `#`
// comment from `rhs_raw`), or returns `std::nullopt` if `line` is not a valid
// assignment.
std::optional<TomlAssignment> ParseTomlAssignment(std::string_view line);

// Extracts the single unquoted key name from a TOML assignment line when the
// key is a single segment (bare or quoted), or returns `std::nullopt`.
std::optional<std::string> ExtractTomlSingleKey(std::string_view line);

// Counts net `[` minus `]` outside quoted strings and `#` comments on one line,
// setting `saw_open` to true if any unquoted `[` is encountered.
int TomlBracketDelta(std::string_view line, bool& saw_open) noexcept;

// Returns the one-past-end line index for the TOML assignment starting at
// `lines[start_idx]`, spanning multi-line `[...]` arrays and `"""..."""` /
// `'''...'''` strings without crossing `end_limit`.
std::size_t AdvanceTomlValueEnd(std::span<const std::string> lines,
                                std::size_t start_idx,
                                std::size_t end_limit) noexcept;

// Bounds of a standard `[...]` section (or the implicit root table before the
// first table header) within a split-lines TOML document.
struct TomlSectionRange {
  bool found{false};
  std::size_t header_idx{0};
  std::size_t body_start{0};
  // Excludes trailing blank lines and `#` comments attached to the next table.
  std::size_t body_end{0};
  std::size_t next_section{0};
};

// Finds the first standard `[...]` table header whose parsed segments equal
// `header_segments`.
TomlSectionRange FindTomlSection(std::span<const std::string> lines,
                                 std::span<const std::string> header_segments);

// Finds the first standard `[...]` table header matching `header_text` (parsed
// as a standard table header when possible, otherwise compared against the
// comment-stripped line).
TomlSectionRange FindTomlSection(std::span<const std::string> lines,
                                 std::string_view header_text);

// Returns the implicit top-level root section before the first table header.
TomlSectionRange FindTomlRootSection(std::span<const std::string> lines);

// Finds the line index of the first assignment matching `key_path` within
// `section`, skipping multi-line value continuations.
std::optional<std::size_t> FindTomlKeyInSection(
    std::span<const std::string> lines, const TomlSectionRange& section,
    std::span<const std::string> key_path);
std::optional<std::size_t> FindTomlKeyInSection(
    std::span<const std::string> lines, const TomlSectionRange& section,
    std::string_view single_key);

// Replaces an existing assignment for `key_path` (including multi-line
// continuations) in `section`, or inserts a new line at `section.body_end` when
// `insert_if_missing` is true. Updates `section.body_end` and
// `section.next_section` to remain valid for subsequent edits.
bool UpsertTomlValueInSection(std::vector<std::string>& lines,
                              TomlSectionRange& section,
                              std::span<const std::string> key_path,
                              std::string_view formatted_value,
                              bool insert_if_missing,
                              bool preserve_inline_comment = true);
bool UpsertTomlValueInSection(std::vector<std::string>& lines,
                              TomlSectionRange& section,
                              std::string_view single_key,
                              std::string_view formatted_value,
                              bool insert_if_missing,
                              bool preserve_inline_comment = true);

// Replaces the body lines `[section.body_start, section.body_end)` with
// `new_body`.
void ReplaceTomlSectionBody(std::vector<std::string>& lines,
                            const TomlSectionRange& section,
                            std::span<const std::string> new_body);

// Erases `[section.header_idx, section.body_end)`, also removing a single
// immediately preceding blank separator when the erased block precedes another
// blank line or EOF.
void EraseTomlSection(std::vector<std::string>& lines,
                      const TomlSectionRange& section);

// Appends `section_lines` to the end of `lines`, stripping trailing empty lines
// and inserting one blank separator line when `lines` is non-empty.
void AppendTomlSection(std::vector<std::string>& lines,
                       std::span<const std::string> section_lines);

// Comment-preservingly updates/inserts `set_formatted_values` (pre-formatted
// TOML RHS literals) and removes `remove_keys` among single-segment keys in
// `section`, preserving comments, blank lines, and untouched keys (including
// multi-line values).
void PatchTomlSectionEntries(
    std::vector<std::string>& lines, const TomlSectionRange& section,
    const std::map<std::string, std::string>& set_formatted_values,
    const std::set<std::string>& remove_keys);

enum class OptimisticReadStatus {
  kOk,
  kMissingOk,
  kConflictMissing,
  kConflictChanged,
  kPermissionDenied,
  kNotRegularFile,
  kTooLarge,
  kIoError,
};

struct OptimisticReadOptions {
  std::uintmax_t max_bytes{kDefaultMaxTomlBytes};
  // When true, ENOENT succeeds with kMissingOk if `expected_sha256` is empty.
  bool allow_missing_when_expected_empty{false};
  // When true, an empty `expected_sha256` skips the hash comparison.
  bool skip_conflict_check_when_expected_empty{false};
  // Optional secondary accepted live digest (e.g., composite multi-file hash).
  std::string_view alternate_live_sha256{};
};

struct OptimisticReadResult {
  OptimisticReadStatus status{OptimisticReadStatus::kIoError};
  std::string body;
  std::string actual_sha256;
  std::string error;
};

// Inspects `path` with `lstat`, reads it with `ReadBoundedFile` (`O_NOFOLLOW`),
// computes its digest via `sha256_fn`, and verifies optimistic concurrency
// against `expected_sha256`.
OptimisticReadResult ReadRegularFileWithSha256Check(
    const std::filesystem::path& path, std::string_view expected_sha256,
    const std::function<std::string(std::string_view)>& sha256_fn,
    const OptimisticReadOptions& options = {});

}  // namespace studio::http
