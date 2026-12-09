#include "studio/auto/auto_actions_scan.h"

#include <sys/stat.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::IsValidRoutineIdentifier;
using nlohmann::json;

constexpr int kMaxCppScanDepth = 4;
constexpr std::size_t kMaxScannedCppFiles = 64;
constexpr std::size_t kMaxScannedCppFileBytes = std::size_t{256} << 10;
constexpr std::size_t kMaxCallScanBytes = 8192;
constexpr std::size_t kMaxActionManifestBytes = std::size_t{1} << 20;
constexpr int kActionManifestSchemaVersion = 1;
constexpr std::size_t kMinRegisterArgs = 3;
constexpr std::size_t kOneCallbackSubsysArg = 3;
constexpr std::size_t kOneCallbackTimeoutArg = 4;
constexpr std::size_t kThreeCallbackSubsysArg = 5;
constexpr std::size_t kThreeCallbackTimeoutArg = 6;
constexpr std::size_t kMaxThreeCallbackArgs = 7;

bool IsIdentStart(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

bool IsIdentChar(char c) noexcept {
  return IsIdentStart(c) || (c >= '0' && c <= '9');
}

void SkipCppWsAndComments(std::string_view src, std::size_t& pos, int& line) {
  while (pos < src.size()) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
    } else if (c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f') {
      ++pos;
    } else if (c == '/' && pos + 1 < src.size() && src[pos + 1] == '/') {
      pos += 2;
      while (pos < src.size() && src[pos] != '\n') ++pos;
    } else if (c == '/' && pos + 1 < src.size() && src[pos + 1] == '*') {
      pos += 2;
      while (pos + 1 < src.size() &&
             !(src[pos] == '*' && src[pos + 1] == '/')) {
        if (src[pos] == '\n') ++line;
        ++pos;
      }
      pos = (pos + 1 < src.size()) ? (pos + 2) : src.size();
    } else {
      break;
    }
  }
}

bool IsRawStringPrefix(std::string_view src, std::size_t pos) noexcept {
  if (pos + 1 >= src.size() || src[pos] != 'R' || src[pos + 1] != '"') {
    return false;
  }
  return pos == 0 || !IsIdentChar(src[pos - 1]);
}

void SkipRawStringLiteral(std::string_view src, std::size_t& pos, int& line) {
  pos += 2;
  const std::size_t delim_start = pos;
  while (pos < src.size() && src[pos] != '(' && src[pos] != '\n') ++pos;
  if (pos >= src.size() || src[pos] != '(') return;
  const std::string_view delim = src.substr(delim_start, pos - delim_start);
  ++pos;
  const std::string close = ")" + std::string(delim) + "\"";
  while (pos < src.size()) {
    if (src.substr(pos).starts_with(close)) {
      pos += close.size();
      return;
    }
    if (src[pos] == '\n') ++line;
    ++pos;
  }
}

void SkipQuotedLiteral(std::string_view src, std::size_t& pos, int& line,
                       char quote) {
  ++pos;
  while (pos < src.size()) {
    const char c = src[pos++];
    if (c == '\\' && pos < src.size()) {
      if (src[pos] == '\n') ++line;
      ++pos;
      continue;
    }
    if (c == '\n') ++line;
    if (c == quote) return;
  }
}

std::optional<std::string> ParseCppStringLiteralArg(std::string_view arg) {
  std::size_t pos = 0;
  int line = 1;
  bool saw_literal = false;
  std::string out;
  while (true) {
    SkipCppWsAndComments(arg, pos, line);
    if (pos >= arg.size()) break;
    if (arg[pos] != '"') return std::nullopt;
    saw_literal = true;
    ++pos;
    bool closed = false;
    while (pos < arg.size()) {
      const char c = arg[pos++];
      if (c == '"') {
        closed = true;
        break;
      }
      if (c == '\\') {
        if (pos >= arg.size()) return std::nullopt;
        const char esc = arg[pos++];
        switch (esc) {
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          default:
            out.push_back(esc);
            break;
        }
      } else {
        out.push_back(c);
      }
    }
    if (!closed) return std::nullopt;
  }
  return saw_literal ? std::optional<std::string>(std::move(out))
                     : std::nullopt;
}

std::optional<double> ParseCppNonNegativeDoubleArg(std::string_view arg) {
  std::size_t pos = 0;
  int line = 1;
  SkipCppWsAndComments(arg, pos, line);
  const std::size_t start = pos;
  while (pos < arg.size()) {
    const char c = arg[pos];
    if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' ||
        c == '+' || c == '-') {
      ++pos;
    } else {
      break;
    }
  }
  if (pos == start) return std::nullopt;
  const std::string num_str(arg.substr(start, pos - start));
  if (pos < arg.size() && (arg[pos] == 'f' || arg[pos] == 'F')) ++pos;
  SkipCppWsAndComments(arg, pos, line);
  if (pos != arg.size()) return std::nullopt;
  char* end = nullptr;
  errno = 0;
  const double v = std::strtod(num_str.c_str(), &end);
  if (errno == ERANGE || end != num_str.c_str() + num_str.size() ||
      !std::isfinite(v) || v < 0.0) {
    return std::nullopt;
  }
  return v;
}

bool SplitTopLevelCallArgs(std::string_view src, std::size_t& pos, int& line,
                           std::vector<std::string_view>& out_args) {
  if (pos >= src.size() || src[pos] != '(') return false;
  ++pos;
  const std::size_t scan_limit = std::min(src.size(), pos + kMaxCallScanBytes);
  std::size_t arg_start = pos;
  int paren_depth = 1;
  int brace_depth = 0;
  int bracket_depth = 0;

  while (pos < scan_limit && paren_depth > 0) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
    } else if (c == '/' && pos + 1 < scan_limit &&
               (src[pos + 1] == '/' || src[pos + 1] == '*')) {
      SkipCppWsAndComments(src, pos, line);
    } else if (IsRawStringPrefix(src, pos)) {
      SkipRawStringLiteral(src, pos, line);
    } else if (c == '"' || c == '\'') {
      SkipQuotedLiteral(src, pos, line, c);
    } else if (c == '(') {
      ++paren_depth;
      ++pos;
    } else if (c == ')') {
      --paren_depth;
      if (paren_depth == 0) {
        out_args.push_back(src.substr(arg_start, pos - arg_start));
      }
      ++pos;
    } else if (c == '{') {
      ++brace_depth;
      ++pos;
    } else if (c == '}') {
      if (brace_depth > 0) --brace_depth;
      ++pos;
    } else if (c == '[') {
      ++bracket_depth;
      ++pos;
    } else if (c == ']') {
      if (bracket_depth > 0) --bracket_depth;
      ++pos;
    } else if (c == ',' && paren_depth == 1 && brace_depth == 0 &&
               bracket_depth == 0) {
      out_args.push_back(src.substr(arg_start, pos - arg_start));
      ++pos;
      arg_start = pos;
    } else {
      ++pos;
    }
  }
  return paren_depth == 0;
}

void ScanCppSourceForActions(std::string_view src,
                             const std::string& rel_file_path,
                             std::vector<LoadedAction>& actions) {
  std::size_t pos = 0;
  int line = 1;
  while (pos < src.size()) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
      continue;
    }
    if (c == '/' && pos + 1 < src.size() &&
        (src[pos + 1] == '/' || src[pos + 1] == '*')) {
      SkipCppWsAndComments(src, pos, line);
      continue;
    }
    if (IsRawStringPrefix(src, pos)) {
      SkipRawStringLiteral(src, pos, line);
      continue;
    }
    if (c == '"' || c == '\'') {
      SkipQuotedLiteral(src, pos, line, c);
      continue;
    }

    const bool is_member_op =
        (c == '.') || (c == '-' && pos + 1 < src.size() && src[pos + 1] == '>');
    if (!is_member_op) {
      ++pos;
      continue;
    }
    pos += (c == '.') ? 1 : 2;
    SkipCppWsAndComments(src, pos, line);
    if (pos >= src.size() || !IsIdentStart(src[pos])) continue;

    const std::size_t id_start = pos;
    while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
    const std::string_view method = src.substr(id_start, pos - id_start);
    if (method != "Register" && method != "RegisterInstant" &&
        method != "RegisterFn") {
      continue;
    }
    const int call_line = line;
    SkipCppWsAndComments(src, pos, line);
    if (pos >= src.size() || src[pos] != '(') continue;

    std::size_t call_pos = pos;
    int call_scan_line = line;
    std::vector<std::string_view> args;
    if (!SplitTopLevelCallArgs(src, call_pos, call_scan_line, args)) continue;
    pos = call_pos;
    line = call_scan_line;
    if (args.size() < kMinRegisterArgs) continue;

    const auto name_opt = ParseCppStringLiteralArg(args[0]);
    const auto summary_opt = ParseCppStringLiteralArg(args[1]);
    if (!name_opt || !summary_opt || !IsValidRoutineIdentifier(*name_opt)) {
      continue;
    }

    LoadedAction act;
    act.name = *name_opt;
    act.kind = "cpp";
    act.source = "cpp";
    act.summary = *summary_opt;
    act.file_path = rel_file_path;
    act.line = call_line;

    if (args.size() == kOneCallbackSubsysArg + 1 ||
        args.size() == kOneCallbackTimeoutArg + 1) {
      if (const auto sub =
              ParseCppStringLiteralArg(args[kOneCallbackSubsysArg])) {
        act.subsystem = *sub;
      }
      if (args.size() == kOneCallbackTimeoutArg + 1) {
        act.default_timeout_s =
            ParseCppNonNegativeDoubleArg(args[kOneCallbackTimeoutArg]);
      }
    } else if (method == "RegisterFn" &&
               (args.size() == kThreeCallbackSubsysArg + 1 ||
                args.size() == kMaxThreeCallbackArgs)) {
      if (const auto sub =
              ParseCppStringLiteralArg(args[kThreeCallbackSubsysArg])) {
        act.subsystem = *sub;
      }
      if (args.size() == kMaxThreeCallbackArgs) {
        act.default_timeout_s =
            ParseCppNonNegativeDoubleArg(args[kThreeCallbackTimeoutArg]);
      }
    }
    MergeDiscoveredAction(actions, std::move(act));
  }
}

bool HasCppActionSourceExtension(const fs::path& p) {
  const std::string ext = p.extension().string();
  if (ext != ".h" && ext != ".hpp" && ext != ".cc" && ext != ".cpp") {
    return false;
  }
  return !p.stem().string().ends_with("_test");
}

void CollectCppFilesBounded(const fs::path& dir, int depth,
                            std::vector<fs::path>& out_files) {
  if (depth > kMaxCppScanDepth || out_files.size() >= kMaxScannedCppFiles) {
    return;
  }
  struct stat dir_st {};
  if (::lstat(dir.c_str(), &dir_st) != 0 || !S_ISDIR(dir_st.st_mode)) return;

  std::error_code ec;
  std::vector<fs::path> entries;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    entries.push_back(entry.path());
  }
  std::sort(entries.begin(), entries.end());
  for (const fs::path& p : entries) {
    if (out_files.size() >= kMaxScannedCppFiles) break;
    struct stat st {};
    if (::lstat(p.c_str(), &st) != 0 || S_ISLNK(st.st_mode)) continue;
    if (S_ISDIR(st.st_mode)) {
      CollectCppFilesBounded(p, depth + 1, out_files);
    } else if (S_ISREG(st.st_mode) && HasCppActionSourceExtension(p)) {
      out_files.push_back(p);
    }
  }
}

}  // namespace

void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming) {
  for (LoadedAction& existing : actions) {
    if (existing.name != incoming.name) continue;
    if (existing.summary.empty() || existing.summary == "TOML action") {
      if (!incoming.summary.empty()) existing.summary = incoming.summary;
    }
    if (existing.subsystem.empty() && !incoming.subsystem.empty()) {
      existing.subsystem = incoming.subsystem;
    }
    if (!existing.default_timeout_s.has_value() &&
        incoming.default_timeout_s.has_value()) {
      existing.default_timeout_s = incoming.default_timeout_s;
    }
    if (existing.file_path.empty() && !incoming.file_path.empty()) {
      existing.file_path = incoming.file_path;
      existing.line = incoming.line;
    }
    if (incoming.kind == "cpp" && existing.kind == "manifest") {
      existing.kind = "cpp";
    }
    return;
  }
  actions.push_back(std::move(incoming));
}

void DiscoverActionManifest(const fs::path& manifest_path,
                            std::vector<LoadedAction>& actions,
                            std::vector<std::string>& warnings) {
  struct stat st {};
  if (::lstat(manifest_path.c_str(), &st) != 0) {
    if (errno == ENOENT) return;
    warnings.push_back(manifest_path.filename().string() + ": " +
                       std::strerror(errno));
    return;
  }
  std::string read_err;
  const auto text =
      ReadRegularFileBounded(manifest_path, kMaxActionManifestBytes, read_err);
  if (!text) {
    warnings.push_back(manifest_path.filename().string() + ": " + read_err);
    return;
  }
  const json doc = json::parse(text->begin(), text->end(), nullptr,
                               /*allow_exceptions=*/false);
  if (doc.is_discarded() || !doc.is_object()) {
    warnings.push_back(manifest_path.filename().string() + ": invalid JSON");
    return;
  }
  if (const auto sv = doc.find("schema_version"); sv != doc.end()) {
    if (!sv->is_number_integer() ||
        sv->get<int>() != kActionManifestSchemaVersion) {
      warnings.push_back(manifest_path.filename().string() +
                         ": unsupported schema_version");
      return;
    }
  }
  const auto act_it = doc.find("actions");
  if (act_it == doc.end() || !act_it->is_array()) {
    warnings.push_back(manifest_path.filename().string() +
                       ": missing 'actions' array");
    return;
  }
  for (const json& item : *act_it) {
    if (!item.is_object()) continue;
    const auto name_it = item.find("name");
    if (name_it == item.end() || !name_it->is_string()) continue;
    const std::string name = name_it->get<std::string>();
    if (!IsValidRoutineIdentifier(name)) continue;

    LoadedAction act;
    act.name = name;
    act.summary = item.value("summary", std::string{});
    act.subsystem = item.value("subsystem", std::string{});
    act.source = item.value("source", std::string{"auto"});
    const std::string raw_kind = item.value("kind", std::string{});
    if (raw_kind == "cpp" || raw_kind == "toml" || raw_kind == "manifest") {
      act.kind = raw_kind;
    } else {
      act.kind = "manifest";
    }
    if (const auto t_it = item.find("default_timeout_s");
        t_it != item.end() && t_it->is_number()) {
      const double t = t_it->get<double>();
      if (std::isfinite(t) && t >= 0.0) act.default_timeout_s = t;
    }
    MergeDiscoveredAction(actions, std::move(act));
  }
}

void DiscoverCppActions(const fs::path& robot_dir,
                        std::vector<LoadedAction>& actions,
                        std::vector<std::string>& warnings) {
  const fs::path scan_roots[] = {
      robot_dir / "main_processor" / "autonomous",
      robot_dir / "autonomous",
  };
  std::set<fs::path> visited_roots;
  std::vector<fs::path> files;
  std::error_code ec;
  for (const fs::path& root : scan_roots) {
    struct stat st {};
    if (::lstat(root.c_str(), &st) != 0 || S_ISLNK(st.st_mode) ||
        !S_ISDIR(st.st_mode)) {
      continue;
    }
    const fs::path canon = fs::weakly_canonical(root, ec);
    if (ec || !visited_roots.insert(canon).second) continue;
    CollectCppFilesBounded(root, 0, files);
  }
  std::sort(files.begin(), files.end());
  for (const fs::path& file : files) {
    std::string read_err;
    const auto text =
        ReadRegularFileBounded(file, kMaxScannedCppFileBytes, read_err);
    if (!text) {
      warnings.push_back(file.lexically_relative(robot_dir).generic_string() +
                         ": skipped C++ action scan (" + read_err + ")");
      continue;
    }
    const std::string rel = file.lexically_relative(robot_dir).generic_string();
    ScanCppSourceForActions(*text, rel, actions);
  }
}

}  // namespace studio::auto_builder::internal
