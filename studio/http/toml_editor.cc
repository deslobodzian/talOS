#include "studio/http/toml_editor.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/stat.h>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/http/bounded_file.h"
#include "studio/http/toml_text_util.h"

namespace studio::http {
namespace {

constexpr std::size_t kFloatBufBytes = 64;
constexpr std::size_t kTripleQuoteLen = 3;
constexpr std::size_t kMinTableHeaderLen = 3;
constexpr std::size_t kMinArrayTableHeaderLen = 4;
constexpr std::size_t kTomlEscapeReservePadBytes = 4;
constexpr unsigned char kMinPrintableAscii = 0x20U;
constexpr unsigned char kDelAscii = 0x7fU;
constexpr unsigned int kNibbleMask = 0xfU;
constexpr int kNibbleBits = 4;

bool IsPermissionErrno(int err) noexcept {
  return err == EACCES || err == EROFS || err == EPERM;
}

bool HasTripleQuoteClosing(std::string_view sv, std::size_t pos, char quote,
                           bool allow_escape) noexcept {
  bool esc = false;
  for (std::size_t i = pos; i < sv.size(); ++i) {
    if (allow_escape && esc) {
      esc = false;
      continue;
    }
    if (allow_escape && sv[i] == '\\') {
      esc = true;
      continue;
    }
    if (sv[i] == quote && i + 2 < sv.size() && sv[i + 1] == quote &&
        sv[i + 2] == quote) {
      return true;
    }
  }
  return false;
}

TomlSectionRange FinishSectionRange(std::span<const std::string> lines,
                                    std::size_t header_idx,
                                    std::size_t body_start) {
  TomlSectionRange range;
  range.found = true;
  range.header_idx = header_idx;
  range.body_start = body_start;
  range.next_section = lines.size();
  std::size_t min_body_end = body_start;
  for (std::size_t i = body_start; i < lines.size();) {
    if (IsTableHeaderLine(lines[i])) {
      range.next_section = i;
      break;
    }
    if (ParseTomlAssignment(lines[i])) {
      const std::size_t value_end = AdvanceTomlValueEnd(lines, i, lines.size());
      min_body_end = std::max(min_body_end, value_end);
      i = value_end;
      continue;
    }
    ++i;
  }
  // Keep trailing blank lines and comments attached to the following section,
  // but never trim back inside a multi-line value.
  range.body_end = range.next_section;
  while (range.body_end > min_body_end) {
    const std::string_view prev = TrimAsciiView(lines[range.body_end - 1]);
    if (prev.empty() || prev.front() == '#') {
      --range.body_end;
    } else {
      break;
    }
  }
  return range;
}

bool MatchesKeyPath(std::span<const std::string> actual,
                    std::span<const std::string> wanted) noexcept {
  if (actual.size() != wanted.size()) return false;
  for (std::size_t i = 0; i < actual.size(); ++i) {
    if (actual[i] != wanted[i]) return false;
  }
  return true;
}

}  // namespace

std::string_view LeadingIndent(std::string_view line) noexcept {
  std::size_t n = 0;
  while (n < line.size() && (line[n] == ' ' || line[n] == '\t')) ++n;
  return line.substr(0, n);
}

std::string EscapeTomlString(std::string_view text) {
  static constexpr char kHexDigits[] = "0123456789abcdef";
  std::string out;
  out.reserve(text.size() + kTomlEscapeReservePadBytes);
  for (const char c : text) {
    const auto uc = static_cast<unsigned char>(c);
    if (c == '\\') {
      out += "\\\\";
    } else if (c == '"') {
      out += "\\\"";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c == '\t') {
      out += "\\t";
    } else if (uc < kMinPrintableAscii || uc == kDelAscii) {
      out += "\\u00";
      out.push_back(kHexDigits[(uc >> kNibbleBits) & kNibbleMask]);
      out.push_back(kHexDigits[uc & kNibbleMask]);
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::string FormatTomlFloat(double value) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument("FormatTomlFloat: non-finite float");
  }
  if (value == 0.0) return "0.0";
  std::array<char, kFloatBufBytes> buf{};
  const auto [end, ec] = std::to_chars(buf.data(), buf.data() + buf.size(),
                                       value, std::chars_format::general);
  if (ec != std::errc{}) {
    throw std::runtime_error("FormatTomlFloat: failed to format float");
  }
  std::string out(buf.data(), static_cast<std::size_t>(end - buf.data()));
  if (out.find('.') == std::string::npos &&
      out.find('e') == std::string::npos &&
      out.find('E') == std::string::npos) {
    out += ".0";
  }
  return out;
}

std::string FormatTomlTableHeader(std::span<const std::string> segments) {
  std::string out = "[";
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (i > 0) out.push_back('.');
    out += segments[i];
  }
  out.push_back(']');
  return out;
}

std::string JoinTomlDottedKey(std::span<const std::string> segments) {
  std::string out;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (i > 0) out.push_back('.');
    out += segments[i];
  }
  return out;
}

std::optional<std::vector<std::string>> ParseTomlDottedPath(
    std::string_view text) {
  std::vector<std::string> parts;
  std::size_t pos = 0;
  while (pos < text.size()) {
    while (pos < text.size() && (text[pos] == ' ' || text[pos] == '\t')) ++pos;
    if (pos >= text.size()) return std::nullopt;
    std::string seg;
    if (text[pos] == '"') {
      ++pos;
      bool escaped = false;
      bool closed = false;
      while (pos < text.size()) {
        const char c = text[pos++];
        if (escaped) {
          seg.push_back(c);
          escaped = false;
        } else if (c == '\\') {
          escaped = true;
        } else if (c == '"') {
          closed = true;
          break;
        } else {
          seg.push_back(c);
        }
      }
      if (!closed) return std::nullopt;
    } else if (text[pos] == '\'') {
      ++pos;
      bool closed = false;
      while (pos < text.size()) {
        const char c = text[pos++];
        if (c == '\'') {
          closed = true;
          break;
        }
        seg.push_back(c);
      }
      if (!closed) return std::nullopt;
    } else {
      const std::size_t start = pos;
      while (pos < text.size() && text[pos] != '.' && text[pos] != ' ' &&
             text[pos] != '\t') {
        ++pos;
      }
      seg.assign(text.substr(start, pos - start));
      if (seg.empty()) return std::nullopt;
    }
    parts.push_back(std::move(seg));
    while (pos < text.size() && (text[pos] == ' ' || text[pos] == '\t')) ++pos;
    if (pos == text.size()) break;
    if (text[pos] != '.') return std::nullopt;
    ++pos;
  }
  if (parts.empty()) return std::nullopt;
  return parts;
}

std::optional<std::vector<std::string>> ParseTomlTableHeader(
    std::string_view line) {
  const std::string_view clean = StripTomlLineComment(line);
  if (clean.size() < kMinTableHeaderLen || clean.front() != '[' ||
      clean.back() != ']') {
    return std::nullopt;
  }
  if (clean.size() >= kMinArrayTableHeaderLen && clean[1] == '[' &&
      clean[clean.size() - 2] == ']') {
    return std::nullopt;
  }
  return ParseTomlDottedPath(clean.substr(1, clean.size() - 2));
}

std::optional<TomlAssignment> ParseTomlAssignment(std::string_view line) {
  const std::size_t eq = FindUnquotedChar(line, '=');
  if (eq == std::string_view::npos) return std::nullopt;
  const std::string_view lhs = TrimAsciiView(line.substr(0, eq));
  if (lhs.empty()) return std::nullopt;
  auto path = ParseTomlDottedPath(lhs);
  if (!path) return std::nullopt;
  const std::size_t hash_pos = FindUnquotedChar(line, '#');
  const std::string_view after_eq =
      hash_pos == std::string_view::npos || hash_pos < eq
          ? line.substr(eq + 1)
          : line.substr(eq + 1, hash_pos - eq - 1);
  return TomlAssignment{.key_path = std::move(*path),
                        .lhs_raw = lhs,
                        .rhs_raw = TrimAsciiView(after_eq)};
}

std::optional<std::string> ExtractTomlSingleKey(std::string_view line) {
  auto assigned = ParseTomlAssignment(line);
  if (!assigned || assigned->key_path.size() != 1) return std::nullopt;
  return std::move(assigned->key_path.front());
}

int TomlBracketDelta(std::string_view line, bool& saw_open) noexcept {
  bool in_double = false;
  bool in_single = false;
  bool escaped = false;
  int delta = 0;
  for (const char c : line) {
    if (in_double) {
      if (escaped) {
        escaped = false;
      } else if (c == '\\') {
        escaped = true;
      } else if (c == '"') {
        in_double = false;
      }
      continue;
    }
    if (in_single) {
      if (c == '\'') in_single = false;
      continue;
    }
    if (c == '"') {
      in_double = true;
    } else if (c == '\'') {
      in_single = true;
    } else if (c == '#') {
      break;
    } else if (c == '[') {
      saw_open = true;
      ++delta;
    } else if (c == ']') {
      --delta;
    }
  }
  return delta;
}

std::size_t AdvanceTomlValueEnd(std::span<const std::string> lines,
                                std::size_t start_idx,
                                std::size_t end_limit) noexcept {
  if (start_idx >= end_limit) return start_idx;
  const std::string_view first = lines[start_idx];
  const std::size_t eq_pos = FindUnquotedChar(first, '=');
  if (eq_pos == std::string_view::npos) return start_idx + 1;

  std::size_t rhs_pos = eq_pos + 1;
  while (rhs_pos < first.size() &&
         (first[rhs_pos] == ' ' || first[rhs_pos] == '\t')) {
    ++rhs_pos;
  }
  const std::string_view rhs = first.substr(rhs_pos);

  if (rhs.starts_with("\"\"\"") || rhs.starts_with("'''")) {
    const char quote = rhs[0];
    const bool allow_escape = (quote == '"');
    if (HasTripleQuoteClosing(rhs, kTripleQuoteLen, quote, allow_escape)) {
      return start_idx + 1;
    }
    std::size_t end_i = start_idx + 1;
    while (end_i < end_limit) {
      const bool closed =
          HasTripleQuoteClosing(lines[end_i], 0, quote, allow_escape);
      ++end_i;
      if (closed) break;
    }
    return end_i;
  }

  bool saw_open = false;
  int depth = TomlBracketDelta(rhs, saw_open);
  std::size_t end_i = start_idx + 1;
  while (end_i < end_limit && saw_open && depth > 0) {
    depth += TomlBracketDelta(lines[end_i], saw_open);
    ++end_i;
  }
  return end_i;
}

TomlSectionRange FindTomlSection(std::span<const std::string> lines,
                                 std::span<const std::string> header_segments) {
  for (std::size_t i = 0; i < lines.size();) {
    const auto parsed = ParseTomlTableHeader(lines[i]);
    if (parsed && MatchesKeyPath(*parsed, header_segments)) {
      return FinishSectionRange(lines, i, i + 1);
    }
    if (ParseTomlAssignment(lines[i])) {
      i = AdvanceTomlValueEnd(lines, i, lines.size());
      continue;
    }
    ++i;
  }
  return {};
}

TomlSectionRange FindTomlSection(std::span<const std::string> lines,
                                 std::string_view header_text) {
  if (const auto parsed = ParseTomlTableHeader(header_text)) {
    return FindTomlSection(lines, *parsed);
  }
  for (std::size_t i = 0; i < lines.size();) {
    if (StripTomlLineComment(lines[i]) == header_text) {
      return FinishSectionRange(lines, i, i + 1);
    }
    if (ParseTomlAssignment(lines[i])) {
      i = AdvanceTomlValueEnd(lines, i, lines.size());
      continue;
    }
    ++i;
  }
  return {};
}

TomlSectionRange FindTomlRootSection(std::span<const std::string> lines) {
  return FinishSectionRange(lines, 0, 0);
}

std::optional<std::size_t> FindTomlKeyInSection(
    std::span<const std::string> lines, const TomlSectionRange& section,
    std::span<const std::string> key_path) {
  if (!section.found) return std::nullopt;
  for (std::size_t i = section.body_start; i < section.next_section;) {
    const auto assigned = ParseTomlAssignment(lines[i]);
    if (!assigned) {
      ++i;
      continue;
    }
    if (MatchesKeyPath(assigned->key_path, key_path)) return i;
    i = AdvanceTomlValueEnd(lines, i, section.next_section);
  }
  return std::nullopt;
}

std::optional<std::size_t> FindTomlKeyInSection(
    std::span<const std::string> lines, const TomlSectionRange& section,
    std::string_view single_key) {
  const std::array<std::string, 1> path{std::string{single_key}};
  return FindTomlKeyInSection(lines, section, path);
}

bool UpsertTomlValueInSection(std::vector<std::string>& lines,
                              TomlSectionRange& section,
                              std::span<const std::string> key_path,
                              std::string_view formatted_value,
                              bool insert_if_missing,
                              bool preserve_inline_comment) {
  if (!section.found) return false;
  for (std::size_t i = section.body_start; i < section.next_section;) {
    const auto assigned = ParseTomlAssignment(lines[i]);
    if (!assigned) {
      ++i;
      continue;
    }
    const std::size_t end_i =
        AdvanceTomlValueEnd(lines, i, section.next_section);
    if (!MatchesKeyPath(assigned->key_path, key_path)) {
      i = end_i;
      continue;
    }
    const std::string indent{LeadingIndent(lines[i])};
    const std::string lhs{assigned->lhs_raw};
    const std::string comment = preserve_inline_comment
                                    ? ExtractInlineCommentSuffix(lines[i])
                                    : std::string{};
    lines[i] = indent + lhs + " = " + std::string{formatted_value} + comment;
    if (end_i > i + 1) {
      const std::size_t removed = end_i - (i + 1);
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(i + 1),
                  lines.begin() + static_cast<std::ptrdiff_t>(end_i));
      section.next_section -= removed;
      if (section.body_end >= end_i) {
        section.body_end -= removed;
      } else if (section.body_end > i + 1) {
        section.body_end = i + 1;
      }
    }
    return true;
  }
  if (!insert_if_missing) return false;
  lines.insert(
      lines.begin() + static_cast<std::ptrdiff_t>(section.body_end),
      JoinTomlDottedKey(key_path) + " = " + std::string{formatted_value});
  ++section.body_end;
  ++section.next_section;
  return true;
}

bool UpsertTomlValueInSection(std::vector<std::string>& lines,
                              TomlSectionRange& section,
                              std::string_view single_key,
                              std::string_view formatted_value,
                              bool insert_if_missing,
                              bool preserve_inline_comment) {
  const std::array<std::string, 1> path{std::string{single_key}};
  return UpsertTomlValueInSection(lines, section, path, formatted_value,
                                  insert_if_missing, preserve_inline_comment);
}

void ReplaceTomlSectionBody(std::vector<std::string>& lines,
                            const TomlSectionRange& section,
                            std::span<const std::string> new_body) {
  if (!section.found) return;
  lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(section.body_start),
              lines.begin() + static_cast<std::ptrdiff_t>(section.body_end));
  lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(section.body_start),
               new_body.begin(), new_body.end());
}

void EraseTomlSection(std::vector<std::string>& lines,
                      const TomlSectionRange& section) {
  if (!section.found) return;
  std::size_t erase_start = section.header_idx;
  // Remove a single blank separator immediately before the deleted block when
  // it precedes trailing blank lines or EOF.
  if (erase_start > 0 && TrimAsciiView(lines[erase_start - 1]).empty() &&
      (section.body_end == lines.size() ||
       TrimAsciiView(lines[section.body_end]).empty())) {
    --erase_start;
  }
  lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(erase_start),
              lines.begin() + static_cast<std::ptrdiff_t>(section.body_end));
}

void AppendTomlSection(std::vector<std::string>& lines,
                       std::span<const std::string> section_lines) {
  while (!lines.empty() && lines.back().empty()) lines.pop_back();
  if (!lines.empty()) lines.emplace_back();
  lines.insert(lines.end(), section_lines.begin(), section_lines.end());
}

void PatchTomlSectionEntries(
    std::vector<std::string>& lines, const TomlSectionRange& section,
    const std::map<std::string, std::string>& set_formatted_values,
    const std::set<std::string>& remove_keys) {
  if (!section.found) return;
  std::vector<std::string> next_body;
  std::set<std::string> updated_keys;
  for (std::size_t i = section.body_start; i < section.body_end;) {
    const auto key_opt = ExtractTomlSingleKey(lines[i]);
    if (!key_opt) {
      next_body.push_back(lines[i]);
      ++i;
      continue;
    }
    const std::size_t end_i = AdvanceTomlValueEnd(lines, i, section.body_end);
    if (const auto it = set_formatted_values.find(*key_opt);
        it != set_formatted_values.end()) {
      const std::string suffix = ExtractInlineCommentSuffix(lines[i]);
      next_body.push_back(it->first + " = " + it->second + suffix);
      updated_keys.insert(it->first);
    } else if (!remove_keys.contains(*key_opt)) {
      next_body.insert(next_body.end(),
                       lines.begin() + static_cast<std::ptrdiff_t>(i),
                       lines.begin() + static_cast<std::ptrdiff_t>(end_i));
    }
    i = end_i;
  }
  for (const auto& [k, v] : set_formatted_values) {
    if (!updated_keys.contains(k)) {
      next_body.push_back(k + " = " + v);
    }
  }
  ReplaceTomlSectionBody(lines, section, next_body);
}

OptimisticReadResult ReadRegularFileWithSha256Check(
    const std::filesystem::path& path, std::string_view expected_sha256,
    const std::function<std::string(std::string_view)>& sha256_fn,
    const OptimisticReadOptions& options) {
  OptimisticReadResult out;
#ifdef _WIN32
  const DWORD attrs = ::GetFileAttributesW(path.c_str());
  if (attrs == INVALID_FILE_ATTRIBUTES) {
    const DWORD err = ::GetLastError();
    if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) {
      if (expected_sha256.empty() &&
          options.allow_missing_when_expected_empty) {
        out.status = OptimisticReadStatus::kMissingOk;
        return out;
      }
      out.status = OptimisticReadStatus::kConflictMissing;
      out.error = "file was removed on disk since it was loaded";
      return out;
    }
    out.status = (err == ERROR_ACCESS_DENIED || err == ERROR_SHARING_VIOLATION)
                     ? OptimisticReadStatus::kPermissionDenied
                     : OptimisticReadStatus::kIoError;
    out.error = "cannot inspect file (Win32 error " + std::to_string(err) + ")";
    return out;
  }
  if ((attrs & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY |
                FILE_ATTRIBUTE_DEVICE)) != 0) {
    out.status = OptimisticReadStatus::kNotRegularFile;
    out.error = "path is not a regular file";
    return out;
  }
#else
  struct stat st {};
  if (::lstat(path.c_str(), &st) != 0) {
    const int err = errno;
    if (err == ENOENT) {
      if (expected_sha256.empty() &&
          options.allow_missing_when_expected_empty) {
        out.status = OptimisticReadStatus::kMissingOk;
        return out;
      }
      out.status = OptimisticReadStatus::kConflictMissing;
      out.error = "file was removed on disk since it was loaded";
      return out;
    }
    out.status = IsPermissionErrno(err)
                     ? OptimisticReadStatus::kPermissionDenied
                     : OptimisticReadStatus::kIoError;
    out.error = std::strerror(err);
    return out;
  }
  if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
    out.status = OptimisticReadStatus::kNotRegularFile;
    out.error = "path is not a regular file";
    return out;
  }
#endif

  BoundedFileResult read_res = ReadBoundedFile(
      path, options.max_bytes, {.follow_symlinks = false, .allow_empty = true});
  if (read_res.status == BoundedFileStatus::kTooLarge) {
    out.status = OptimisticReadStatus::kTooLarge;
    out.error = std::move(read_res.error);
    return out;
  }
  if (read_res.status != BoundedFileStatus::kOk) {
    out.status = OptimisticReadStatus::kIoError;
    out.error = std::move(read_res.error);
    return out;
  }

  out.body = std::move(read_res.body);
  out.actual_sha256 = sha256_fn(out.body);

  if (expected_sha256.empty() &&
      options.skip_conflict_check_when_expected_empty) {
    out.status = OptimisticReadStatus::kOk;
    return out;
  }

  const bool matches_file = (out.actual_sha256 == expected_sha256);
  const bool matches_alt = !options.alternate_live_sha256.empty() &&
                           (expected_sha256 == options.alternate_live_sha256);
  if (!matches_file && !matches_alt) {
    out.status = OptimisticReadStatus::kConflictChanged;
    out.error = "file changed on disk since it was loaded";
    return out;
  }

  out.status = OptimisticReadStatus::kOk;
  return out;
}

}  // namespace studio::http
