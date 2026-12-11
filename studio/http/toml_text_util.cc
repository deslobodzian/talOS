#include "studio/http/toml_text_util.h"

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace studio::http {

std::string AsciiLowerCopy(std::string_view text) {
  std::string out;
  out.reserve(text.size());
  for (const char c : text) {
    out.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a')
                                         : c);
  }
  return out;
}

std::string_view TrimAsciiView(std::string_view sv) noexcept {
  while (!sv.empty() &&
         (sv.front() == ' ' || sv.front() == '\t' || sv.front() == '\r')) {
    sv.remove_prefix(1);
  }
  while (!sv.empty() &&
         (sv.back() == ' ' || sv.back() == '\t' || sv.back() == '\r')) {
    sv.remove_suffix(1);
  }
  return sv;
}

std::size_t FindUnquotedChar(std::string_view line, char target) noexcept {
  bool in_double = false;
  bool in_single = false;
  bool escaped = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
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
    } else if (c == target) {
      return i;
    } else if (c == '#') {
      break;
    }
  }
  return std::string_view::npos;
}

std::string ExtractInlineCommentSuffix(std::string_view line) {
  const std::size_t hash_pos = FindUnquotedChar(line, '#');
  if (hash_pos == std::string_view::npos) return {};
  std::size_t ws_start = hash_pos;
  while (ws_start > 0 &&
         (line[ws_start - 1] == ' ' || line[ws_start - 1] == '\t')) {
    --ws_start;
  }
  return std::string{line.substr(ws_start)};
}

std::string_view StripTomlLineComment(std::string_view line) noexcept {
  const std::size_t hash_pos = FindUnquotedChar(line, '#');
  return TrimAsciiView(
      hash_pos == std::string_view::npos ? line : line.substr(0, hash_pos));
}

bool IsTableHeaderLine(std::string_view line) noexcept {
  const std::string_view clean = StripTomlLineComment(line);
  return clean.size() >= 2 && clean.front() == '[' && clean.back() == ']';
}

std::vector<std::string> SplitLines(std::string_view text,
                                    bool* had_trailing_newline) {
  if (had_trailing_newline != nullptr) {
    *had_trailing_newline = !text.empty() && text.back() == '\n';
  }
  std::vector<std::string> lines;
  std::size_t start = 0;
  while (start < text.size()) {
    const std::size_t nl = text.find('\n', start);
    const std::size_t end = (nl == std::string_view::npos) ? text.size() : nl;
    std::string_view line = text.substr(start, end - start);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    lines.emplace_back(line);
    start = (nl == std::string_view::npos) ? text.size() : (nl + 1);
  }
  return lines;
}

std::string JoinLines(std::span<const std::string> lines,
                      bool trailing_newline) {
  std::string out;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    out += lines[i];
    if (i + 1 < lines.size() || trailing_newline) out.push_back('\n');
  }
  return out;
}

}  // namespace studio::http
