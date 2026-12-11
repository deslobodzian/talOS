#pragma once

// Shared bounded source discovery, identifier/numeric parsing, delimited
// argument splitting, and action/requirement merge helpers for C++ and Python
// action scanners (`auto_actions_scan.cc` and `auto_actions_py_scan.cc`).

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {

inline constexpr int kDefaultActionScanMaxDepth = 4;
inline constexpr std::size_t kDefaultActionScanMaxFiles = 64;
inline constexpr std::size_t kDefaultActionScanMaxFileBytes = std::size_t{256}
                                                              << 10;

inline bool IsIdentStart(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

inline bool IsIdentChar(char c) noexcept {
  return IsIdentStart(c) || (c >= '0' && c <= '9');
}

inline bool IsBareIdent(std::string_view sv) noexcept {
  if (sv.empty() || !IsIdentStart(sv[0])) return false;
  for (const char c : sv) {
    if (!IsIdentChar(c)) return false;
  }
  return true;
}

// Trims leading whitespace/comments via `skip_leading(sv, pos, line)` and
// trailing ASCII whitespace (` `, `\t`, `\r`, `\n`).
template <typename SkipLeadingFn>
std::string_view TrimSourceEdges(std::string_view sv,
                                 SkipLeadingFn&& skip_leading) {
  std::size_t start = 0;
  int line = 1;
  skip_leading(sv, start, line);
  std::size_t end = sv.size();
  while (end > start && (sv[end - 1] == ' ' || sv[end - 1] == '\t' ||
                         sv[end - 1] == '\r' || sv[end - 1] == '\n')) {
    --end;
  }
  return sv.substr(start, end - start);
}

// Parses a non-negative finite decimal floating-point literal (no signs or
// negative values; optionally permits Python interior `_` separators or C++
// trailing `f`/`F` suffix).
std::optional<double> ParseNonNegativeDoubleLiteral(
    std::string_view text, bool allow_underscores = false,
    bool allow_float_suffix = false);

struct ScanSlice {
  std::string_view text;
  int line = 1;
};

// Splits a top-level delimited list (`(...)`, `{...}`, or `[...]`) starting at
// `src[pos] == open_ch` into comma-separated slices, bounded by
// `max_scan_bytes`. `skip_non_code(src, pos, line)` must return true and
// advance `pos` (updating `line`) whenever `src[pos]` begins a language comment
// or string literal.
template <typename SkipNonCodeFn>
bool SplitDelimitedSlices(std::string_view src, std::size_t& pos, int& line,
                          char open_ch, char close_ch,
                          std::size_t max_scan_bytes,
                          SkipNonCodeFn&& skip_non_code,
                          std::vector<ScanSlice>& out_items) {
  if (pos >= src.size() || src[pos] != open_ch) return false;
  ++pos;
  const std::size_t limit = std::min(src.size(), pos + max_scan_bytes);
  std::size_t item_start = pos;
  int item_line = line;
  int paren = (open_ch == '(') ? 1 : 0;
  int brace = (open_ch == '{') ? 1 : 0;
  int bracket = (open_ch == '[') ? 1 : 0;
  const int rp = paren;
  const int rb = brace;
  const int rk = bracket;

  while (pos < limit && (paren > 0 || brace > 0 || bracket > 0)) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
    } else if (skip_non_code(src, pos, line)) {
      continue;
    } else if (c == ',' && paren == rp && brace == rb && bracket == rk) {
      out_items.push_back(
          {src.substr(item_start, pos - item_start), item_line});
      item_start = ++pos;
      item_line = line;
    } else {
      if (c == '(') {
        ++paren;
      } else if (c == ')') {
        if (paren == 0) return false;
        --paren;
      } else if (c == '{') {
        ++brace;
      } else if (c == '}') {
        if (brace == 0) return false;
        --brace;
      } else if (c == '[') {
        ++bracket;
      } else if (c == ']') {
        if (bracket == 0) return false;
        --bracket;
      }
      if (paren == 0 && brace == 0 && bracket == 0) {
        if (c != close_ch) return false;
        out_items.push_back(
            {src.substr(item_start, pos - item_start), item_line});
      }
      ++pos;
    }
  }
  return paren == 0 && brace == 0 && bracket == 0;
}

// Appends `value` to `out` when non-empty and not already present.
void AppendUniqueNonEmpty(std::vector<std::string>& out, std::string value);

// Merges `incoming` into `actions` without overwriting explicit TOML/manifest
// metadata.
void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming);

// Moves every action in `file_actions` into `actions` via
// `MergeDiscoveredAction`.
void MergeDiscoveredActions(std::vector<LoadedAction>& actions,
                            std::vector<LoadedAction>& file_actions);

// Applies explicit `SetRequirements` / `set_requirements` to `target`,
// preferring an action discovered in the current file and otherwise filling
// requirements on an already-known action without explicit requirements.
void ApplyExplicitActionRequirements(std::string_view target,
                                     const std::vector<std::string>& reqs,
                                     std::vector<LoadedAction>& file_actions,
                                     std::vector<LoadedAction>& actions);

struct SourceScanConfig {
  std::string_view language_label;
  int max_depth = kDefaultActionScanMaxDepth;
  std::size_t max_files = kDefaultActionScanMaxFiles;
  std::size_t max_file_bytes = kDefaultActionScanMaxFileBytes;
  std::function<bool(const std::filesystem::path&)> accept_file;
  std::function<bool(std::string_view)> skip_dir;
  std::function<void(std::string_view, const std::string&,
                     std::vector<LoadedAction>&)>
      scan_source;
};

// Deterministically walks `scan_roots` under `robot_dir` without following
// symlinks (refused via `lstat`), reads regular files up to `max_file_bytes`,
// and runs `config.scan_source` on each file.
void DiscoverSourceActions(const std::filesystem::path& robot_dir,
                           std::span<const std::filesystem::path> scan_roots,
                           const SourceScanConfig& config,
                           std::vector<LoadedAction>& actions,
                           std::vector<std::string>& warnings);

}  // namespace studio::auto_builder::internal
