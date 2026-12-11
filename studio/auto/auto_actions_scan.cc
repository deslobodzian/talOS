#include "studio/auto/auto_actions_scan.h"

#include <sys/stat.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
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
constexpr std::size_t kMaxConstDeclScanBytes = 512;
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

struct CppConstTable {
  std::map<std::string, std::string> strings;
  std::map<std::string, double> numbers;
};

std::string_view TrimCppArg(std::string_view sv) {
  std::size_t start = 0;
  int line = 1;
  SkipCppWsAndComments(sv, start, line);
  std::size_t end = sv.size();
  while (end > start && (sv[end - 1] == ' ' || sv[end - 1] == '\t' ||
                         sv[end - 1] == '\r' || sv[end - 1] == '\n')) {
    --end;
  }
  return sv.substr(start, end - start);
}

bool IsBareCppIdent(std::string_view sv) noexcept {
  if (sv.empty() || !IsIdentStart(sv[0])) return false;
  for (char c : sv) {
    if (!IsIdentChar(c)) return false;
  }
  return true;
}

// Strips optional `std::string_view{...}` / `std::string(...)` wrapper around a
// string argument.
std::string_view UnwrapCppStringWrapper(std::string_view expr) {
  static constexpr std::string_view kWrappers[] = {
      "std::string_view",
      "string_view",
      "std::string",
      "string",
  };
  for (std::string_view w : kWrappers) {
    if (!expr.starts_with(w)) continue;
    std::string_view rest = TrimCppArg(expr.substr(w.size()));
    if (rest.size() >= 2 && ((rest.front() == '(' && rest.back() == ')') ||
                             (rest.front() == '{' && rest.back() == '}'))) {
      return TrimCppArg(rest.substr(1, rest.size() - 2));
    }
  }
  return expr;
}

std::optional<std::string> ParseCppStringArg(std::string_view raw,
                                             const CppConstTable& consts) {
  const std::string_view arg = UnwrapCppStringWrapper(TrimCppArg(raw));
  if (arg.empty()) return std::nullopt;
  if (IsBareCppIdent(arg)) {
    const auto it = consts.strings.find(std::string(arg));
    return it != consts.strings.end() ? std::optional<std::string>(it->second)
                                      : std::nullopt;
  }

  std::size_t pos = 0;
  int line = 1;
  bool saw_literal = false;
  std::string out;
  while (true) {
    SkipCppWsAndComments(arg, pos, line);
    if (pos >= arg.size()) break;
    if (IsRawStringPrefix(arg, pos)) {
      saw_literal = true;
      pos += 2;
      const std::size_t delim_start = pos;
      while (pos < arg.size() && arg[pos] != '(' && arg[pos] != '\n') ++pos;
      if (pos >= arg.size() || arg[pos] != '(') return std::nullopt;
      const std::string close =
          ")" + std::string(arg.substr(delim_start, pos - delim_start)) + "\"";
      ++pos;
      const std::size_t close_pos = arg.find(close, pos);
      if (close_pos == std::string_view::npos) return std::nullopt;
      out.append(arg.substr(pos, close_pos - pos));
      pos = close_pos + close.size();
      continue;
    }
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

std::optional<double> ParseCppNonNegativeDoubleArg(
    std::string_view raw, const CppConstTable& consts) {
  const std::string_view arg = TrimCppArg(raw);
  if (arg.empty()) return std::nullopt;
  if (IsBareCppIdent(arg)) {
    const auto it = consts.numbers.find(std::string(arg));
    return (it != consts.numbers.end() && std::isfinite(it->second) &&
            it->second >= 0.0)
               ? std::optional<double>(it->second)
               : std::nullopt;
  }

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

bool SplitTopLevelCppDelimited(std::string_view src, std::size_t& pos,
                               int& line, char open_ch, char close_ch,
                               std::vector<std::string_view>& out_args) {
  if (pos >= src.size() || src[pos] != open_ch) return false;
  ++pos;
  const std::size_t scan_limit = std::min(src.size(), pos + kMaxCallScanBytes);
  std::size_t arg_start = pos;
  int paren_depth = (open_ch == '(') ? 1 : 0;
  int brace_depth = (open_ch == '{') ? 1 : 0;
  int bracket_depth = (open_ch == '[') ? 1 : 0;
  const int rp = paren_depth;
  const int rb = brace_depth;
  const int rk = bracket_depth;

  while (pos < scan_limit &&
         (paren_depth > 0 || brace_depth > 0 || bracket_depth > 0)) {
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
    } else if (c == ',' && paren_depth == rp && brace_depth == rb &&
               bracket_depth == rk) {
      out_args.push_back(src.substr(arg_start, pos - arg_start));
      ++pos;
      arg_start = pos;
    } else {
      if (c == '(')
        ++paren_depth;
      else if (c == ')' && paren_depth > 0)
        --paren_depth;
      else if (c == '{')
        ++brace_depth;
      else if (c == '}' && brace_depth > 0)
        --brace_depth;
      else if (c == '[')
        ++bracket_depth;
      else if (c == ']' && bracket_depth > 0)
        --bracket_depth;
      if (paren_depth == 0 && brace_depth == 0 && bracket_depth == 0) {
        if (c != close_ch) return false;
        out_args.push_back(src.substr(arg_start, pos - arg_start));
      }
      ++pos;
    }
  }
  return paren_depth == 0 && brace_depth == 0 && bracket_depth == 0;
}

bool SplitTopLevelCallArgs(std::string_view src, std::size_t& pos, int& line,
                           std::vector<std::string_view>& out_args) {
  return SplitTopLevelCppDelimited(src, pos, line, '(', ')', out_args);
}

// Parses a `constexpr` declaration tail starting immediately after `constexpr`
// (up to `;`), recording static string or non-negative numeric constants.
void TryRecordCppConstexprDecl(std::string_view src, std::size_t after_kw_pos,
                               CppConstTable& consts,
                               std::set<std::string>* seen = nullptr) {
  const std::size_t limit =
      std::min(src.size(), after_kw_pos + kMaxConstDeclScanBytes);
  std::size_t pos = after_kw_pos;
  int line = 1;
  int paren = 0;
  int brace = 0;
  int angle = 0;
  std::optional<std::size_t> eq_pos;
  std::optional<std::size_t> semi_pos;

  while (pos < limit) {
    const char c = src[pos];
    if (c == '/' && pos + 1 < limit &&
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
    if (c == '(')
      ++paren;
    else if (c == ')' && paren > 0)
      --paren;
    else if (c == '{')
      ++brace;
    else if (c == '}' && brace > 0)
      --brace;
    else if (c == '<' && paren == 0 && brace == 0 && !eq_pos)
      ++angle;
    else if (c == '>' && angle > 0 && paren == 0 && brace == 0 && !eq_pos) {
      --angle;
    } else if (c == '=' && paren == 0 && brace == 0 && angle == 0 && !eq_pos) {
      if (pos + 1 < limit && src[pos + 1] == '=') return;
      eq_pos = pos;
    } else if (c == ';' && paren == 0 && brace == 0) {
      semi_pos = pos;
      break;
    }
    ++pos;
  }
  if (!semi_pos) return;

  std::string name;
  std::string_view init_expr;
  if (eq_pos) {
    std::string_view lhs =
        TrimCppArg(src.substr(after_kw_pos, *eq_pos - after_kw_pos));
    // Strip trailing `[]` for `constexpr const char kName[] = "...";`.
    if (lhs.size() >= 2 && lhs.back() == ']') {
      const std::size_t lb = lhs.rfind('[');
      if (lb != std::string_view::npos) lhs = TrimCppArg(lhs.substr(0, lb));
    }
    std::size_t id_end = lhs.size();
    while (id_end > 0 && IsIdentChar(lhs[id_end - 1])) --id_end;
    const std::string_view ident = lhs.substr(id_end);
    if (!IsBareCppIdent(ident)) return;
    name = std::string(ident);
    init_expr = src.substr(*eq_pos + 1, *semi_pos - *eq_pos - 1);
  } else {
    // Direct initialization: `constexpr std::string_view kName{"foo"};` or
    // `constexpr double kTimeout(2.0);`.
    const std::string_view decl =
        TrimCppArg(src.substr(after_kw_pos, *semi_pos - after_kw_pos));
    if (decl.size() < 4) return;
    const char close_ch = decl.back();
    const char open_ch =
        (close_ch == '}') ? '{' : (close_ch == ')' ? '(' : '\0');
    if (open_ch == '\0') return;
    const std::size_t open_idx = decl.rfind(open_ch);
    if (open_idx == std::string_view::npos || open_idx == 0) return;
    const std::string_view before = TrimCppArg(decl.substr(0, open_idx));
    std::size_t id_end = before.size();
    while (id_end > 0 && IsIdentChar(before[id_end - 1])) --id_end;
    const std::string_view ident = before.substr(id_end);
    if (!IsBareCppIdent(ident)) return;
    name = std::string(ident);
    init_expr = decl.substr(open_idx + 1, decl.size() - open_idx - 2);
  }

  if (seen != nullptr && !seen->insert(name).second) {
    consts.strings.erase(name);
    consts.numbers.erase(name);
    return;
  }
  consts.strings.erase(name);
  consts.numbers.erase(name);
  if (const auto s = ParseCppStringArg(init_expr, consts)) {
    consts.strings[name] = *s;
  } else if (const auto n = ParseCppNonNegativeDoubleArg(init_expr, consts)) {
    consts.numbers[name] = *n;
  }
}

CppConstTable CollectCppConstexprs(std::string_view src) {
  CppConstTable consts;
  std::set<std::string> seen;
  std::size_t pos = 0;
  int line = 1;
  while (pos < src.size()) {
    const char c = src[pos];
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
    if (IsIdentStart(c)) {
      const std::size_t start = pos;
      while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
      if (src.substr(start, pos - start) == "constexpr") {
        TryRecordCppConstexprDecl(src, pos, consts, &seen);
      }
      continue;
    }
    if (c == '\n') ++line;
    ++pos;
  }
  return consts;
}

// Extracts `<var_name>` from `<type> <var_name> = <receiver>` immediately
// preceding `.Register*` or `.Find` on the current statement.
std::optional<std::string> ExtractAssignedVarBeforeMember(
    std::string_view src, std::size_t stmt_start, std::size_t op_pos) {
  if (op_pos <= stmt_start) return std::nullopt;
  const std::string_view prefix = src.substr(stmt_start, op_pos - stmt_start);
  std::optional<std::pair<std::size_t, int>> eq_info;
  int paren = 0;
  int brace = 0;
  int bracket = 0;
  int line = 1;
  for (std::size_t i = 0; i < prefix.size();) {
    const char c = prefix[i];
    if (c == '/' && i + 1 < prefix.size() &&
        (prefix[i + 1] == '/' || prefix[i + 1] == '*')) {
      SkipCppWsAndComments(prefix, i, line);
      continue;
    }
    if (IsRawStringPrefix(prefix, i)) {
      SkipRawStringLiteral(prefix, i, line);
      continue;
    }
    if (c == '"' || c == '\'') {
      SkipQuotedLiteral(prefix, i, line, c);
      continue;
    }
    if (c == '(')
      ++paren;
    else if (c == ')' && paren > 0)
      --paren;
    else if (c == '{')
      ++brace;
    else if (c == '}' && brace > 0)
      --brace;
    else if (c == '[')
      ++bracket;
    else if (c == ']' && bracket > 0)
      --bracket;
    else if (c == '=' && brace == 0 && bracket == 0) {
      const bool prev_op =
          (i > 0 && (prefix[i - 1] == '=' || prefix[i - 1] == '!' ||
                     prefix[i - 1] == '<' || prefix[i - 1] == '>'));
      const bool next_eq = (i + 1 < prefix.size() && prefix[i + 1] == '=');
      if (!prev_op && !next_eq) eq_info = {i, paren};
    }
    ++i;
  }
  if (!eq_info || eq_info->second != paren) return std::nullopt;
  const std::string_view lhs = TrimCppArg(prefix.substr(0, eq_info->first));
  std::size_t id_end = lhs.size();
  while (id_end > 0 && IsIdentChar(lhs[id_end - 1])) --id_end;
  const std::string_view ident = lhs.substr(id_end);
  return IsBareCppIdent(ident) ? std::optional<std::string>(std::string(ident))
                               : std::nullopt;
}

std::optional<std::vector<std::string>> ParseCppStringListArg(
    std::string_view raw, const CppConstTable& consts) {
  std::string_view arg = TrimCppArg(raw);
  const std::size_t brace_pos = arg.find('{');
  if (brace_pos == std::string_view::npos) return std::nullopt;
  // Allow optional `std::vector<std::string>{...}` prefix before `{`.
  arg = arg.substr(brace_pos);
  std::size_t pos = 0;
  int line = 1;
  std::vector<std::string_view> elems;
  if (!SplitTopLevelCppDelimited(arg, pos, line, '{', '}', elems)) {
    return std::nullopt;
  }
  SkipCppWsAndComments(arg, pos, line);
  if (pos != arg.size()) return std::nullopt;

  std::vector<std::string> out;
  for (std::string_view elem : elems) {
    if (TrimCppArg(elem).empty()) continue;
    const auto s = ParseCppStringArg(elem, consts);
    if (!s || s->empty()) return std::nullopt;
    if (std::find(out.begin(), out.end(), *s) == out.end()) out.push_back(*s);
  }
  return out;
}

std::optional<LoadedAction> BuildCppRegisteredAction(
    std::string_view method, const std::vector<std::string_view>& args,
    int call_line, const std::string& rel_file_path,
    const CppConstTable& consts) {
  if (args.size() < kMinRegisterArgs) return std::nullopt;
  const auto name_opt = ParseCppStringArg(args[0], consts);
  const auto summary_opt = ParseCppStringArg(args[1], consts);
  if (!name_opt || !summary_opt || !IsValidRoutineIdentifier(*name_opt)) {
    return std::nullopt;
  }

  LoadedAction act;
  act.name = *name_opt;
  act.kind = ActionKind::kCpp;
  act.source = "cpp";
  act.summary = *summary_opt;
  act.file_path = rel_file_path;
  act.line = call_line;

  if (args.size() == kOneCallbackSubsysArg + 1 ||
      args.size() == kOneCallbackTimeoutArg + 1) {
    if (const auto sub =
            ParseCppStringArg(args[kOneCallbackSubsysArg], consts)) {
      act.subsystem = *sub;
    }
    if (args.size() == kOneCallbackTimeoutArg + 1) {
      act.default_timeout_s =
          ParseCppNonNegativeDoubleArg(args[kOneCallbackTimeoutArg], consts);
    }
  } else if (method == "RegisterFn" &&
             (args.size() == kThreeCallbackSubsysArg + 1 ||
              args.size() == kMaxThreeCallbackArgs)) {
    if (const auto sub =
            ParseCppStringArg(args[kThreeCallbackSubsysArg], consts)) {
      act.subsystem = *sub;
    }
    if (args.size() == kMaxThreeCallbackArgs) {
      act.default_timeout_s =
          ParseCppNonNegativeDoubleArg(args[kThreeCallbackTimeoutArg], consts);
    }
  }
  return act;
}

std::optional<std::string> ResolveCppSetRequirementsTarget(
    std::string_view raw_arg, int call_line, const std::string& rel_file_path,
    const CppConstTable& consts,
    const std::map<std::string, std::string>& action_id_vars,
    std::vector<LoadedAction>& file_actions) {
  std::string_view arg = TrimCppArg(raw_arg);
  if (arg.empty()) return std::nullopt;
  if (const auto direct = ParseCppStringArg(arg, consts)) return direct;

  // Strip optional `*id` or `id.value()` around `std::optional<ActionId>`.
  std::string_view var = arg;
  if (!var.empty() && var.front() == '*') var = TrimCppArg(var.substr(1));
  if (var.ends_with(".value()")) {
    var = TrimCppArg(
        var.substr(0, var.size() - std::string_view(".value()").size()));
  }
  if (IsBareCppIdent(var)) {
    const auto it = action_id_vars.find(std::string(var));
    return it != action_id_vars.end() ? std::optional<std::string>(it->second)
                                      : std::nullopt;
  }

  // Handle inline `actions.Register*(...)` or `actions.Find(...)` inside
  // `SetRequirements(<expr>, {...})`.
  std::size_t pos = 0;
  int line = call_line;
  while (pos < arg.size()) {
    const char c = arg[pos];
    if (c == '/' && pos + 1 < arg.size() &&
        (arg[pos + 1] == '/' || arg[pos + 1] == '*')) {
      SkipCppWsAndComments(arg, pos, line);
      continue;
    }
    if (IsRawStringPrefix(arg, pos)) {
      SkipRawStringLiteral(arg, pos, line);
      continue;
    }
    if (c == '"' || c == '\'') {
      SkipQuotedLiteral(arg, pos, line, c);
      continue;
    }
    const bool is_member =
        (c == '.') || (c == '-' && pos + 1 < arg.size() && arg[pos + 1] == '>');
    if (!is_member) {
      ++pos;
      continue;
    }
    pos += (c == '.') ? 1 : 2;
    SkipCppWsAndComments(arg, pos, line);
    if (pos >= arg.size() || !IsIdentStart(arg[pos])) continue;
    const std::size_t id_start = pos;
    while (pos < arg.size() && IsIdentChar(arg[pos])) ++pos;
    const std::string_view method = arg.substr(id_start, pos - id_start);
    SkipCppWsAndComments(arg, pos, line);
    if (pos >= arg.size() || arg[pos] != '(') continue;
    std::vector<std::string_view> nested_args;
    if (!SplitTopLevelCallArgs(arg, pos, line, nested_args)) continue;
    if (method == "Find" && nested_args.size() == 1) {
      return ParseCppStringArg(nested_args[0], consts);
    }
    if (method == "Register" || method == "RegisterInstant" ||
        method == "RegisterFn") {
      if (auto act = BuildCppRegisteredAction(method, nested_args, call_line,
                                              rel_file_path, consts)) {
        std::string name = act->name;
        MergeDiscoveredAction(file_actions, std::move(*act));
        return name;
      }
    }
  }
  return std::nullopt;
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

void ScanCppSourceForActions(std::string_view src,
                             const std::string& rel_file_path,
                             std::vector<LoadedAction>& actions) {
  CppConstTable consts = CollectCppConstexprs(src);
  std::map<std::string, std::string> action_id_vars;
  std::vector<LoadedAction> file_actions;

  std::size_t pos = 0;
  std::size_t stmt_start = 0;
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
    if (c == ';' || c == '{' || c == '}') {
      ++pos;
      stmt_start = pos;
      continue;
    }

    const bool is_member_op =
        (c == '.') || (c == '-' && pos + 1 < src.size() && src[pos + 1] == '>');
    if (is_member_op) {
      const std::size_t op_pos = pos;
      pos += (c == '.') ? 1 : 2;
      SkipCppWsAndComments(src, pos, line);
      if (pos >= src.size() || !IsIdentStart(src[pos])) continue;

      const std::size_t id_start = pos;
      while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
      const std::string_view method = src.substr(id_start, pos - id_start);
      if (method != "Register" && method != "RegisterInstant" &&
          method != "RegisterFn" && method != "SetRequirements" &&
          method != "Find") {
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

      if (method == "Find") {
        if (args.size() == 1) {
          if (const auto target = ParseCppStringArg(args[0], consts)) {
            if (const auto var =
                    ExtractAssignedVarBeforeMember(src, stmt_start, op_pos)) {
              action_id_vars[*var] = *target;
            }
          }
        }
        continue;
      }

      if (method == "SetRequirements") {
        if (args.size() != 2) continue;
        const auto target = ResolveCppSetRequirementsTarget(
            args[0], call_line, rel_file_path, consts, action_id_vars,
            file_actions);
        const auto reqs = ParseCppStringListArg(args[1], consts);
        if (target && reqs) {
          bool updated = false;
          for (LoadedAction& act : file_actions) {
            if (act.name == *target) {
              act.requirements = *reqs;
              act.has_explicit_requirements = true;
              updated = true;
              break;
            }
          }
          if (!updated) {
            for (LoadedAction& act : actions) {
              if (act.name == *target && !act.has_explicit_requirements) {
                act.requirements = *reqs;
                act.has_explicit_requirements = true;
                break;
              }
            }
          }
        }
        continue;
      }

      if (auto act = BuildCppRegisteredAction(method, args, call_line,
                                              rel_file_path, consts)) {
        if (const auto var =
                ExtractAssignedVarBeforeMember(src, stmt_start, op_pos)) {
          action_id_vars[*var] = act->name;
        }
        MergeDiscoveredAction(file_actions, std::move(*act));
      }
      continue;
    }

    if (IsIdentStart(c)) {
      const std::size_t start = pos;
      while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
      if (src.substr(start, pos - start) == "constexpr") {
        TryRecordCppConstexprDecl(src, pos, consts);
      }
      continue;
    }
    ++pos;
  }

  for (LoadedAction& act : file_actions) {
    MergeDiscoveredAction(actions, std::move(act));
  }
}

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
    if (!existing.has_explicit_requirements && existing.requirements.empty() &&
        (incoming.has_explicit_requirements ||
         !incoming.requirements.empty())) {
      existing.requirements = incoming.requirements;
      existing.has_explicit_requirements = incoming.has_explicit_requirements;
    }
    if (existing.file_path.empty() && !incoming.file_path.empty()) {
      existing.file_path = incoming.file_path;
      existing.line = incoming.line;
    }
    if ((incoming.kind == ActionKind::kCpp ||
         incoming.kind == ActionKind::kPython) &&
        existing.kind == ActionKind::kManifest) {
      existing.kind = incoming.kind;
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
    act.kind = ParseActionKind(raw_kind, ActionKind::kManifest);
    if (const auto t_it = item.find("default_timeout_s");
        t_it != item.end() && t_it->is_number()) {
      const double t = t_it->get<double>();
      if (std::isfinite(t) && t >= 0.0) act.default_timeout_s = t;
    }
    if (const auto r_it = item.find("requirements");
        r_it != item.end() && r_it->is_array()) {
      act.has_explicit_requirements = true;
      for (const json& req : *r_it) {
        if (!req.is_string()) continue;
        const std::string s = req.get<std::string>();
        if (!s.empty() &&
            std::find(act.requirements.begin(), act.requirements.end(), s) ==
                act.requirements.end()) {
          act.requirements.push_back(s);
        }
      }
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
