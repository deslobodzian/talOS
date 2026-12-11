#include "studio/auto/auto_actions_py_scan.h"

#include <sys/stat.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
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
#include "studio/auto/auto_actions_scan.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::IsValidRoutineIdentifier;

constexpr int kMaxPyScanDepth = 4;
constexpr std::size_t kMaxScannedPyFiles = 64;
constexpr std::size_t kMaxScannedPyFileBytes = std::size_t{256} << 10;
constexpr std::size_t kMaxPyCallScanBytes = std::size_t{64} << 10;
constexpr std::size_t kTripleQuoteLen = 3;
constexpr std::size_t kMaxStringPrefixLen = 2;
constexpr std::size_t kSelfPrefixLen = 5;  // "self."

bool IsIdentStart(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

bool IsIdentChar(char c) noexcept {
  return IsIdentStart(c) || (c >= '0' && c <= '9');
}

bool IsPyKeyword(std::string_view word) noexcept {
  static constexpr std::string_view kKeywords[] = {
      "False",  "None",   "True",    "and",      "as",       "assert", "async",
      "await",  "break",  "class",   "continue", "def",      "del",    "elif",
      "else",   "except", "finally", "for",      "from",     "global", "if",
      "import", "in",     "is",      "lambda",   "nonlocal", "not",    "or",
      "pass",   "raise",  "return",  "try",      "while",    "with",   "yield"};
  return std::find(std::begin(kKeywords), std::end(kKeywords), word) !=
         std::end(kKeywords);
}

struct PyStringPrefix {
  bool valid = false;
  std::size_t prefix_len = 0;
  char quote = '\0';
  bool triple = false;
  bool is_raw = false;
  bool is_fstring = false;
  bool is_bytes = false;
};

PyStringPrefix MatchPyStringStart(std::string_view src,
                                  std::size_t pos) noexcept {
  if (pos >= src.size() || (pos > 0 && IsIdentChar(src[pos - 1]))) return {};
  std::size_t p = pos;
  bool r = false, u = false, b = false, f = false;
  while (p < src.size() && p - pos < kMaxStringPrefixLen) {
    const char lo =
        static_cast<char>(std::tolower(static_cast<unsigned char>(src[p])));
    bool* slot = (lo == 'r')   ? &r
                 : (lo == 'u') ? &u
                 : (lo == 'b') ? &b
                 : (lo == 'f') ? &f
                               : nullptr;
    if (slot == nullptr || *slot) break;
    *slot = true;
    ++p;
  }
  if (p >= src.size() || (src[p] != '"' && src[p] != '\'')) return {};
  const std::size_t pfx_len = p - pos;
  if ((u && pfx_len > 1) || (b && f)) return {};
  const char q = src[p];
  return {
      true,
      pfx_len,
      q,
      p + kTripleQuoteLen <= src.size() && src[p + 1] == q && src[p + 2] == q,
      r,
      f,
      b};
}

void SkipPyWsAndComments(std::string_view src, std::size_t& pos, int& line) {
  while (pos < src.size()) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
    } else if (std::string_view(" \t\r\v\f").find(c) !=
               std::string_view::npos) {
      ++pos;
    } else if (c == '#') {
      while (pos < src.size() && src[pos] != '\n') ++pos;
    } else if (c == '\\' && pos + 1 < src.size() && src[pos + 1] == '\n') {
      pos += 2;
      ++line;
    } else {
      break;
    }
  }
}

bool SkipPyCommentOrString(std::string_view src, std::size_t& pos, int& line) {
  if (pos >= src.size()) return false;
  if (src[pos] == '#') {
    while (pos < src.size() && src[pos] != '\n') ++pos;
    return true;
  }
  const PyStringPrefix pfx = MatchPyStringStart(src, pos);
  if (!pfx.valid) return false;
  const std::size_t qlen = pfx.triple ? kTripleQuoteLen : 1;
  pos += pfx.prefix_len + qlen;
  while (pos < src.size()) {
    const char c = src[pos];
    if (c == '\\' && pos + 1 < src.size()) {
      line += (src[pos + 1] == '\n');
      pos += 2;
    } else if (c == pfx.quote && (!pfx.triple || (pos + qlen <= src.size() &&
                                                  src[pos + 1] == pfx.quote &&
                                                  src[pos + 2] == pfx.quote))) {
      pos += qlen;
      return true;
    } else if (!pfx.triple && c == '\n') {
      return true;
    } else {
      line += (c == '\n');
      ++pos;
    }
  }
  return true;
}

struct PyConstTable {
  std::map<std::string, std::string> strings;
  std::map<std::string, double> numbers;
  std::map<std::string, std::vector<std::string>> string_lists;
  std::map<std::string, std::pair<std::string_view, int>> raw_sequences;
};

std::string_view TrimPyEdges(std::string_view sv) {
  std::size_t start = 0;
  int line = 1;
  SkipPyWsAndComments(sv, start, line);
  std::size_t end = sv.size();
  while (end > start && std::string_view(" \t\r\n").find(sv[end - 1]) !=
                            std::string_view::npos) {
    --end;
  }
  return sv.substr(start, end - start);
}

std::string_view StripPyOuterParens(std::string_view expr) {
  expr = TrimPyEdges(expr);
  while (expr.size() >= 2 && expr.front() == '(' && expr.back() == ')') {
    int p_depth = 0, b_depth = 0, line = 1;
    bool wraps = true, has_top_comma = false;
    for (std::size_t i = 0; i < expr.size();) {
      if (SkipPyCommentOrString(expr, i, line)) continue;
      const char c = expr[i];
      if (c == '(')
        ++p_depth;
      else if (c == '[' || c == '{')
        ++b_depth;
      else if ((c == ']' || c == '}') && b_depth > 0)
        --b_depth;
      else if (c == ',' && p_depth == 1 && b_depth == 0)
        has_top_comma = true;
      else if (c == ')' && --p_depth == 0 && i + 1 < expr.size()) {
        wraps = false;
        break;
      }
      ++i;
    }
    const std::string_view inner = TrimPyEdges(expr.substr(1, expr.size() - 2));
    // Preserve empty `()` and comma-separated tuples `(a,)` / `(a, b)`.
    if (!wraps || p_depth != 0 || has_top_comma || inner.empty()) break;
    expr = inner;
  }
  return expr;
}

bool IsSimpleConstRef(std::string_view sv) noexcept {
  if (sv.starts_with("self.")) sv.remove_prefix(kSelfPrefixLen);
  if (sv.empty() || !IsIdentStart(sv[0])) return false;
  for (char c : sv) {
    if (!IsIdentChar(c)) return false;
  }
  return !IsPyKeyword(sv);
}

std::optional<std::string> ParsePyStringExpr(std::string_view raw,
                                             const PyConstTable& consts) {
  const std::string_view expr = StripPyOuterParens(raw);
  if (expr.empty()) return std::nullopt;
  if (IsSimpleConstRef(expr)) {
    const auto it = consts.strings.find(std::string(expr));
    return it != consts.strings.end() ? std::optional<std::string>(it->second)
                                      : std::nullopt;
  }
  std::size_t pos = 0;
  int line = 1;
  bool saw_literal = false;
  std::string out;
  for (;;) {
    SkipPyWsAndComments(expr, pos, line);
    if (pos >= expr.size()) break;
    const PyStringPrefix sp = MatchPyStringStart(expr, pos);
    if (!sp.valid || sp.is_fstring || sp.is_bytes) return std::nullopt;
    saw_literal = true;
    const std::size_t qlen = sp.triple ? kTripleQuoteLen : 1;
    pos += sp.prefix_len + qlen;
    bool closed = false;
    while (pos < expr.size()) {
      const char c = expr[pos];
      if (c == sp.quote && (!sp.triple || (pos + qlen <= expr.size() &&
                                           expr[pos + 1] == sp.quote &&
                                           expr[pos + 2] == sp.quote))) {
        pos += qlen;
        closed = true;
        break;
      }
      if (!sp.triple && c == '\n') return std::nullopt;
      if (c == '\\') {
        if (pos + 1 >= expr.size()) return std::nullopt;
        const char e = expr[pos + 1];
        pos += 2;
        if (sp.is_raw) {
          out += {'\\', e};
        } else {
          if (e == 'n' || e == 'r' || e == 't') {
            out.push_back(e == 'n' ? '\n' : (e == 'r' ? '\r' : '\t'));
          } else if (e == '\\' || e == '\'' || e == '"') {
            out.push_back(e);
          } else if (e != '\n') {
            out += {'\\', e};
          }
        }
      } else {
        out.push_back(c);
        ++pos;
      }
    }
    if (!closed) return std::nullopt;
  }
  return saw_literal ? std::optional<std::string>(std::move(out))
                     : std::nullopt;
}

std::optional<double> ParsePyNonNegativeDouble(std::string_view raw,
                                               const PyConstTable& consts) {
  const std::string_view expr = StripPyOuterParens(raw);
  if (expr.empty()) return std::nullopt;
  if (IsSimpleConstRef(expr)) {
    const auto it = consts.numbers.find(std::string(expr));
    if (it != consts.numbers.end() && std::isfinite(it->second) &&
        it->second >= 0.0) {
      return it->second;
    }
    return std::nullopt;
  }
  std::string cleaned;
  cleaned.reserve(expr.size());
  for (std::size_t i = 0; i < expr.size(); ++i) {
    const char c = expr[i];
    if (c == '_' && i > 0 && i + 1 < expr.size()) continue;
    if ((c >= '0' && c <= '9') ||
        std::string_view(".eE+-").find(c) != std::string_view::npos) {
      cleaned.push_back(c);
    } else {
      return std::nullopt;
    }
  }
  if (cleaned.empty() || cleaned.front() == '-') return std::nullopt;
  char* end = nullptr;
  errno = 0;
  const double v = std::strtod(cleaned.c_str(), &end);
  return (errno != ERANGE && end == cleaned.c_str() + cleaned.size() &&
          std::isfinite(v) && v >= 0.0)
             ? std::optional<double>(v)
             : std::nullopt;
}

struct PyArgSlice {
  std::string_view text;
  int line = 1;
};

bool SplitPyDelimited(std::string_view src, std::size_t& pos, int& line,
                      char open_ch, char close_ch,
                      std::vector<PyArgSlice>& out_items) {
  if (pos >= src.size() || src[pos] != open_ch) return false;
  ++pos;
  const std::size_t limit = std::min(src.size(), pos + kMaxPyCallScanBytes);
  std::size_t item_start = pos;
  int item_line = line, depth = 1;
  while (pos < limit && depth > 0) {
    const char c = src[pos];
    if (c == '\n') {
      ++line;
      ++pos;
    } else if (SkipPyCommentOrString(src, pos, line)) {
      continue;
    } else if (c == ',' && depth == 1) {
      out_items.push_back(
          {src.substr(item_start, pos - item_start), item_line});
      item_start = ++pos;
      item_line = line;
    } else {
      if (c == '(' || c == '[' || c == '{')
        ++depth;
      else if (c == ')' || c == ']' || c == '}') {
        if (--depth == 0) {
          if (c != close_ch) return false;
          out_items.push_back(
              {src.substr(item_start, pos - item_start), item_line});
        }
      }
      ++pos;
    }
  }
  return depth == 0;
}

std::optional<std::vector<std::string>> ParsePyStringSequence(
    std::string_view raw, const PyConstTable& consts) {
  const std::string_view expr = StripPyOuterParens(raw);
  if (expr.empty()) return std::nullopt;
  if (IsSimpleConstRef(expr)) {
    const auto it = consts.string_lists.find(std::string(expr));
    return it != consts.string_lists.end()
               ? std::optional<std::vector<std::string>>(it->second)
               : std::nullopt;
  }
  const char open_ch = expr.front();
  const char close_ch = open_ch == '['   ? ']'
                        : open_ch == '(' ? ')'
                        : open_ch == '{' ? '}'
                                         : '\0';
  if (close_ch == '\0') return std::nullopt;
  std::size_t pos = 0;
  int line = 1;
  std::vector<PyArgSlice> items;
  if (!SplitPyDelimited(expr, pos, line, open_ch, close_ch, items)) {
    return std::nullopt;
  }
  SkipPyWsAndComments(expr, pos, line);
  if (pos != expr.size()) return std::nullopt;
  std::vector<std::string> out;
  for (const PyArgSlice& item : items) {
    if (TrimPyEdges(item.text).empty()) continue;
    const auto s = ParsePyStringExpr(item.text, consts);
    if (!s || s->empty()) return std::nullopt;
    if (std::find(out.begin(), out.end(), *s) == out.end()) out.push_back(*s);
  }
  return out;
}

std::pair<std::string_view, std::string_view> SplitPyKeywordArg(
    std::string_view raw) {
  std::size_t pos = 0;
  int line = 1;
  SkipPyWsAndComments(raw, pos, line);
  if (pos >= raw.size() || !IsIdentStart(raw[pos])) return {{}, raw};
  const std::size_t start = pos;
  while (pos < raw.size() && IsIdentChar(raw[pos])) ++pos;
  const std::string_view key = raw.substr(start, pos - start);
  if (IsPyKeyword(key)) return {{}, raw};
  SkipPyWsAndComments(raw, pos, line);
  if (pos >= raw.size() || raw[pos] != '=' ||
      (pos + 1 < raw.size() && raw[pos + 1] == '=')) {
    return {{}, raw};
  }
  return {key, raw.substr(pos + 1)};
}

std::optional<std::pair<std::string_view, std::string_view>> SplitPyDictEntry(
    std::string_view entry) {
  for (std::size_t i = 0, depth = 0; i < entry.size();) {
    int line = 1;
    if (SkipPyCommentOrString(entry, i, line)) continue;
    const char c = entry[i];
    if (c == '(' || c == '[' || c == '{')
      ++depth;
    else if ((c == ')' || c == ']' || c == '}') && depth > 0)
      --depth;
    else if (c == ':' && depth == 0) {
      return std::make_pair(entry.substr(0, i), entry.substr(i + 1));
    }
    ++i;
  }
  return std::nullopt;
}

std::string_view SlicePyLogicalRhs(std::string_view src, std::size_t pos) {
  const std::size_t start = pos;
  const std::size_t limit = std::min(src.size(), pos + kMaxPyCallScanBytes);
  for (int depth = 0, line = 1; pos < limit;) {
    const char c = src[pos];
    if (c == '#' && depth == 0) break;
    if (SkipPyCommentOrString(src, pos, line)) continue;
    if (c == '\\' && pos + 1 < limit && src[pos + 1] == '\n') {
      pos += 2;
      continue;
    }
    if (c == '(' || c == '[' || c == '{')
      ++depth;
    else if ((c == ')' || c == ']' || c == '}') && depth > 0)
      --depth;
    else if ((c == '\n' || c == ';') && depth == 0)
      break;
    ++pos;
  }
  return src.substr(start, pos - start);
}

struct PyAssignmentMatch {
  bool matched = false;
  std::string lhs;
  std::string_view rhs;
  int rhs_line = 1;
};

PyAssignmentMatch MatchPyAssignmentAtStmtStart(std::string_view src,
                                               std::size_t pos, int line) {
  auto skip_ws = [&]() {
    while (pos < src.size() &&
           (src[pos] == ' ' || src[pos] == '\t' || src[pos] == '\r')) {
      ++pos;
    }
  };
  skip_ws();
  if (pos >= src.size() || !IsIdentStart(src[pos])) return {};
  const std::size_t start = pos;
  while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
  std::string lhs(src.substr(start, pos - start));
  if (IsPyKeyword(lhs)) return {};
  if (lhs == "self" && pos < src.size() && src[pos] == '.') {
    ++pos;
    if (pos >= src.size() || !IsIdentStart(src[pos])) return {};
    const std::size_t attr = pos;
    while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
    lhs = "self." + std::string(src.substr(attr, pos - attr));
  }
  skip_ws();
  if (pos < src.size() && src[pos] == ':') {
    for (int d = 0; ++pos < src.size();) {
      const char c = src[pos];
      if (c == '\n' || c == '#' || c == ';') return {};
      if (c == '[' || c == '(')
        ++d;
      else if ((c == ']' || c == ')') && d > 0)
        --d;
      else if (c == '=' && d == 0)
        break;
    }
  }
  if (pos >= src.size() || src[pos] != '=' ||
      (pos + 1 < src.size() && src[pos + 1] == '=')) {
    return {};
  }
  ++pos;
  skip_ws();
  if (pos >= src.size()) return {};
  return {true, std::move(lhs), SlicePyLogicalRhs(src, pos), line};
}

void EraseConst(PyConstTable& consts, const std::string& lhs) {
  consts.strings.erase(lhs);
  consts.numbers.erase(lhs);
  consts.string_lists.erase(lhs);
  consts.raw_sequences.erase(lhs);
}

void ApplyConstAssignment(const std::string& lhs, std::string_view rhs,
                          int rhs_line, PyConstTable& consts) {
  EraseConst(consts, lhs);
  if (const auto s = ParsePyStringExpr(rhs, consts)) {
    consts.strings[lhs] = *s;
    return;
  }
  if (const auto n = ParsePyNonNegativeDouble(rhs, consts)) {
    consts.numbers[lhs] = *n;
    return;
  }
  if (const auto sl = ParsePyStringSequence(rhs, consts)) {
    consts.string_lists[lhs] = *sl;
  }
  const std::string_view trimmed = StripPyOuterParens(rhs);
  if (!trimmed.empty() && (trimmed.front() == '[' || trimmed.front() == '(')) {
    consts.raw_sequences[lhs] = {trimmed, rhs_line};
  }
}

PyConstTable CollectModuleLevelConsts(std::string_view src) {
  PyConstTable consts;
  std::set<std::string> seen;
  std::size_t pos = 0;
  int line = 1;
  int depth = 0;
  bool at_line_start = true;
  while (pos < src.size()) {
    const char c = src[pos];
    if (at_line_start) {
      at_line_start = false;
      if (depth == 0 && c != ' ' && c != '\t' && c != '\n' && c != '#') {
        if (const auto a = MatchPyAssignmentAtStmtStart(src, pos, line);
            a.matched) {
          if (!seen.insert(a.lhs).second) {
            EraseConst(consts, a.lhs);
          } else {
            ApplyConstAssignment(a.lhs, a.rhs, a.rhs_line, consts);
          }
        }
      }
    }
    if (c == '\n') {
      ++line;
      ++pos;
      at_line_start = true;
    } else if (!SkipPyCommentOrString(src, pos, line)) {
      if (c == '(' || c == '[' || c == '{')
        ++depth;
      else if ((c == ')' || c == ']' || c == '}') && depth > 0)
        --depth;
      ++pos;
    }
  }
  return consts;
}

struct ParsedPyActionFields {
  std::optional<std::string> name;
  std::string subsystem;
  std::string source;
  std::string summary;
  std::optional<double> timeout_s;
  std::optional<std::vector<std::string>> requirements;
};

void ApplyPyActionField(std::string_view key, std::string_view val,
                        const PyConstTable& consts,
                        ParsedPyActionFields& fields) {
  if (key == "name") {
    fields.name = ParsePyStringExpr(val, consts);
  } else if (key == "subsystem") {
    if (auto s = ParsePyStringExpr(val, consts))
      fields.subsystem = std::move(*s);
  } else if (key == "source") {
    if (auto s = ParsePyStringExpr(val, consts); s && !s->empty()) {
      fields.source = std::move(*s);
    }
  } else if (key == "summary") {
    if (auto s = ParsePyStringExpr(val, consts)) fields.summary = std::move(*s);
  } else if (key == "default_timeout_s" || key == "timeout_s" ||
             key == "timeout") {
    fields.timeout_s = ParsePyNonNegativeDouble(val, consts);
  } else if (key == "requirements") {
    fields.requirements = ParsePyStringSequence(val, consts);
  }
}

std::optional<LoadedAction> BuildPythonAction(ParsedPyActionFields fields,
                                              std::string_view default_source,
                                              std::string_view default_prefix,
                                              const std::string& rel_file_path,
                                              int call_line) {
  if (!fields.name || !IsValidRoutineIdentifier(*fields.name)) {
    return std::nullopt;
  }
  LoadedAction act;
  act.name = std::move(*fields.name);
  act.kind = ActionKind::kPython;
  act.subsystem = std::move(fields.subsystem);
  act.source = fields.source.empty() ? std::string(default_source)
                                     : std::move(fields.source);
  act.summary =
      !fields.summary.empty()
          ? std::move(fields.summary)
          : (act.subsystem.empty() ? std::string(default_prefix)
                                   : std::string(default_prefix) + " on " +
                                         act.subsystem + "/" + act.source);
  act.default_timeout_s = fields.timeout_s;
  if (fields.requirements) {
    act.requirements = std::move(*fields.requirements);
    act.has_explicit_requirements = true;
  }
  act.file_path = rel_file_path;
  act.line = call_line;
  return act;
}

std::optional<LoadedAction> ParseDynamicActionSpecCall(
    const std::vector<PyArgSlice>& args, int call_line,
    const std::string& rel_file_path, const PyConstTable& consts) {
  ParsedPyActionFields fields;
  std::size_t pos_idx = 0;
  for (const PyArgSlice& slice : args) {
    if (TrimPyEdges(slice.text).empty()) continue;
    const auto [kw, val] = SplitPyKeywordArg(slice.text);
    if (!kw.empty()) {
      ApplyPyActionField(kw, val, consts, fields);
    } else {
      if (pos_idx == 0)
        ApplyPyActionField("name", val, consts, fields);
      else if (pos_idx == 1)
        ApplyPyActionField("subsystem", val, consts, fields);
      else if (pos_idx == 3)
        ApplyPyActionField("source", val, consts, fields);
      ++pos_idx;
    }
  }
  return BuildPythonAction(std::move(fields), "auto", "Python DynamicAction",
                           rel_file_path, call_line);
}

void HandleDynamicActionsCall(const std::vector<PyArgSlice>& args,
                              const std::string& rel_file_path,
                              const PyConstTable& consts,
                              std::vector<LoadedAction>& file_actions) {
  std::optional<PyArgSlice> specs_slice;
  std::size_t pos_idx = 0;
  for (const PyArgSlice& slice : args) {
    const auto [kw, val] = SplitPyKeywordArg(slice.text);
    if (kw == "specs") {
      specs_slice = {val, slice.line};
    } else if (kw.empty() && pos_idx++ == 1) {
      specs_slice = slice;
    }
  }
  if (!specs_slice) return;
  std::string_view seq = StripPyOuterParens(specs_slice->text);
  int seq_line = specs_slice->line;
  if (IsSimpleConstRef(seq)) {
    const auto it = consts.raw_sequences.find(std::string(seq));
    if (it == consts.raw_sequences.end()) return;
    seq = it->second.first;
    seq_line = it->second.second;
  }
  if (seq.empty() || (seq.front() != '[' && seq.front() != '(')) return;
  std::size_t pos = 0;
  int line = seq_line;
  std::vector<PyArgSlice> elems;
  if (!SplitPyDelimited(seq, pos, line, seq.front(),
                        seq.front() == '[' ? ']' : ')', elems)) {
    return;
  }
  for (const PyArgSlice& elem : elems) {
    std::size_t dp = 0;
    int dl = elem.line;
    SkipPyWsAndComments(elem.text, dp, dl);
    if (dp >= elem.text.size() || elem.text[dp] != '{') continue;
    const int dict_line = dl;
    std::vector<PyArgSlice> entries;
    if (!SplitPyDelimited(elem.text, dp, dl, '{', '}', entries)) continue;
    ParsedPyActionFields fields;
    for (const PyArgSlice& item : entries) {
      if (const auto kv = SplitPyDictEntry(item.text)) {
        if (const auto key = ParsePyStringExpr(kv->first, consts)) {
          ApplyPyActionField(*key, kv->second, consts, fields);
        }
      }
    }
    if (auto act =
            BuildPythonAction(std::move(fields), "auto", "Python DynamicAction",
                              rel_file_path, dict_line)) {
      MergeDiscoveredAction(file_actions, std::move(*act));
    }
  }
}

std::optional<LoadedAction> ParsePyRegisterCall(
    std::string_view method, const std::vector<PyArgSlice>& args, int call_line,
    const std::string& rel_file_path, const PyConstTable& consts) {
  ParsedPyActionFields fields;
  std::vector<std::string_view> pos_args;
  bool has_kw_meta = false;
  bool has_kw_name = false;
  for (const PyArgSlice& slice : args) {
    if (TrimPyEdges(slice.text).empty()) continue;
    const auto [kw, val] = SplitPyKeywordArg(slice.text);
    if (!kw.empty()) {
      (kw == "name" ? has_kw_name : has_kw_meta) = true;
      ApplyPyActionField(kw, val, consts, fields);
    } else {
      pos_args.push_back(val);
    }
  }
  if (!has_kw_name && !pos_args.empty()) {
    ApplyPyActionField("name", pos_args[0], consts, fields);
  }
  if (!fields.name || !IsValidRoutineIdentifier(*fields.name) ||
      (pos_args.size() < 2 && !has_kw_meta)) {
    return std::nullopt;
  }
  if (!has_kw_name && pos_args.size() >= 2) {
    bool pos1_is_summary = false;
    if (fields.summary.empty()) {
      if (const auto s = ParsePyStringExpr(pos_args[1], consts);
          s && (pos_args.size() >= 3 || has_kw_meta)) {
        fields.summary = *s;
        pos1_is_summary = true;
      }
    }
    const std::size_t one_sub = pos1_is_summary ? 3 : 2;
    const std::size_t three_sub = pos1_is_summary ? 5 : 4;
    const std::size_t n = pos_args.size();
    const std::size_t sub_idx = (n == one_sub + 1 || n == one_sub + 2) ? one_sub
                                : (method == "register_fn" &&
                                   (n == three_sub + 1 || n == three_sub + 2))
                                    ? three_sub
                                    : 0;
    if (sub_idx > 0) {
      if (fields.subsystem.empty()) {
        ApplyPyActionField("subsystem", pos_args[sub_idx], consts, fields);
      }
      if (n == sub_idx + 2 && !fields.timeout_s) {
        ApplyPyActionField("timeout", pos_args[sub_idx + 1], consts, fields);
      }
    }
  }
  return BuildPythonAction(std::move(fields), "python", "Python action",
                           rel_file_path, call_line);
}

bool ShouldSkipPythonDirName(std::string_view name) noexcept {
  return name == "__pycache__" || name == ".git" || name == ".venv" ||
         name == ".pytest_cache" || name == ".mypy_cache" ||
         name == "node_modules" || name.starts_with("bazel-");
}

void CollectPythonFilesBounded(const fs::path& dir, int depth,
                               std::set<fs::path>& visited_dirs,
                               std::set<fs::path>& seen_files,
                               std::vector<fs::path>& out_files) {
  if (depth > kMaxPyScanDepth || out_files.size() >= kMaxScannedPyFiles) return;
  struct stat dir_st {};
  if (::lstat(dir.c_str(), &dir_st) != 0 || S_ISLNK(dir_st.st_mode) ||
      !S_ISDIR(dir_st.st_mode)) {
    return;
  }
  std::error_code ec;
  const fs::path canon_dir = fs::weakly_canonical(dir, ec);
  if (ec || !visited_dirs.insert(canon_dir).second) return;

  std::vector<fs::path> entries;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    entries.push_back(entry.path());
  }
  std::sort(entries.begin(), entries.end());
  for (const fs::path& p : entries) {
    if (out_files.size() >= kMaxScannedPyFiles) break;
    struct stat st {};
    if (::lstat(p.c_str(), &st) != 0 || S_ISLNK(st.st_mode)) continue;
    const std::string fname = p.filename().string();
    if (S_ISDIR(st.st_mode)) {
      if (!ShouldSkipPythonDirName(fname)) {
        CollectPythonFilesBounded(p, depth + 1, visited_dirs, seen_files,
                                  out_files);
      }
    } else if (S_ISREG(st.st_mode) && p.extension() == ".py" &&
               !fname.starts_with("test_") && !fname.ends_with("_test.py")) {
      const fs::path canon_file = fs::weakly_canonical(p, ec);
      if (!ec && seen_files.insert(canon_file).second) out_files.push_back(p);
    }
  }
}

std::optional<fs::path> ResolveNodeTargetDir(const fs::path& robot_dir,
                                             const fs::path& canon_robot_dir,
                                             std::string_view target) {
  if (target.empty() || target.front() == '@') return std::nullopt;
  std::string_view pkg = target;
  if (pkg.starts_with("//")) pkg.remove_prefix(2);
  if (const std::size_t colon = pkg.find(':');
      colon != std::string_view::npos) {
    pkg = pkg.substr(0, colon);
  }
  if (pkg.empty() || pkg.front() == '/') return std::nullopt;
  const fs::path rel{std::string(pkg)};
  for (const fs::path& part : rel) {
    if (part == "..") return std::nullopt;
  }
  auto check_dir = [&](const fs::path& cand) -> std::optional<fs::path> {
    struct stat st {};
    return (::lstat(cand.c_str(), &st) == 0 && !S_ISLNK(st.st_mode) &&
            S_ISDIR(st.st_mode) && PathStaysInsideDir(canon_robot_dir, cand))
               ? std::optional<fs::path>(cand)
               : std::nullopt;
  };
  if (auto direct = check_dir(robot_dir / rel)) return direct;
  const std::string root_posix = canon_robot_dir.generic_string();
  for (std::size_t slash = pkg.find('/'); slash != std::string_view::npos;
       slash = pkg.find('/', slash + 1)) {
    const std::string_view pfx = pkg.substr(0, slash);
    const std::string_view sfx = pkg.substr(slash + 1);
    if (!sfx.empty() &&
        (root_posix.ends_with("/" + std::string(pfx)) || root_posix == pfx)) {
      if (auto m = check_dir(robot_dir / fs::path(std::string(sfx)))) return m;
    }
  }
  return std::nullopt;
}

}  // namespace

void ScanPythonSourceForActions(std::string_view src,
                                const std::string& rel_file_path,
                                std::vector<LoadedAction>& actions) {
  PyConstTable consts = CollectModuleLevelConsts(src);
  std::map<std::string, std::string> action_id_vars;
  std::vector<LoadedAction> file_actions;
  std::size_t pos = 0;
  int line = 1;
  int depth = 0;
  bool at_stmt_start = true;
  std::string pending_assign_lhs;
  std::string prev_word;

  auto dispatch_call = [&](std::string_view callee, bool is_member,
                           int call_line) {
    std::size_t look = pos;
    int look_line = line;
    SkipPyWsAndComments(src, look, look_line);
    if (look >= src.size() || src[look] != '(') return;
    std::vector<PyArgSlice> args;
    std::size_t call_pos = look;
    int call_end_line = look_line;
    if (!SplitPyDelimited(src, call_pos, call_end_line, '(', ')', args)) return;

    if (callee == "DynamicActionSpec") {
      if (auto act = ParseDynamicActionSpecCall(args, call_line, rel_file_path,
                                                consts)) {
        MergeDiscoveredAction(file_actions, std::move(*act));
      }
      pos = call_pos;
      line = call_end_line;
    } else if (callee == "DynamicActions") {
      HandleDynamicActionsCall(args, rel_file_path, consts, file_actions);
    } else if (is_member && callee == "set_requirements" && args.size() == 2) {
      auto target = ParsePyStringExpr(args[0].text, consts);
      if (!target) {
        const auto it =
            action_id_vars.find(std::string(StripPyOuterParens(args[0].text)));
        if (it != action_id_vars.end()) target = it->second;
      }
      if (const auto reqs = ParsePyStringSequence(args[1].text, consts);
          target && reqs) {
        auto it = std::find_if(
            file_actions.begin(), file_actions.end(),
            [&](const LoadedAction& a) { return a.name == *target; });
        if (it != file_actions.end()) {
          it->requirements = *reqs;
          it->has_explicit_requirements = true;
        } else {
          for (LoadedAction& a : actions) {
            if (a.name == *target && !a.has_explicit_requirements) {
              a.requirements = *reqs;
              a.has_explicit_requirements = true;
              break;
            }
          }
        }
      }
      pos = call_pos;
      line = call_end_line;
    } else if (is_member &&
               (callee == "register" || callee == "register_instant" ||
                callee == "register_fn")) {
      if (auto act = ParsePyRegisterCall(callee, args, call_line, rel_file_path,
                                         consts)) {
        if (!pending_assign_lhs.empty()) {
          action_id_vars[pending_assign_lhs] = act->name;
          pending_assign_lhs.clear();
        }
        MergeDiscoveredAction(file_actions, std::move(*act));
      }
      pos = call_pos;
      line = call_end_line;
    }
  };

  while (pos < src.size()) {
    const char c = src[pos];
    if (at_stmt_start && depth == 0) {
      if (c == ' ' || c == '\t' || c == '\r') {
        ++pos;
        continue;
      }
      at_stmt_start = false;
      pending_assign_lhs.clear();
      if (c != '\n' && c != '#') {
        if (const auto a = MatchPyAssignmentAtStmtStart(src, pos, line);
            a.matched) {
          ApplyConstAssignment(a.lhs, a.rhs, a.rhs_line, consts);
          pending_assign_lhs = a.lhs;
        }
      }
    }
    if (c == '\n' || c == ';') {
      line += (c == '\n');
      ++pos;
      if (depth == 0) {
        at_stmt_start = true;
        pending_assign_lhs.clear();
        prev_word.clear();
      }
    } else if (SkipPyCommentOrString(src, pos, line)) {
      prev_word.clear();
    } else if (std::string_view("([{}])").find(c) != std::string_view::npos) {
      depth += (c == '(' || c == '[' || c == '{') ? 1 : (depth > 0 ? -1 : 0);
      ++pos;
      prev_word.clear();
    } else if (c == '.') {
      ++pos;
      SkipPyWsAndComments(src, pos, line);
      if (pos < src.size() && IsIdentStart(src[pos])) {
        const std::size_t start = pos;
        while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
        const std::string_view member = src.substr(start, pos - start);
        dispatch_call(member, /*is_member=*/true, line);
        prev_word = std::string(member);
      }
    } else if (IsIdentStart(c)) {
      const std::size_t start = pos;
      while (pos < src.size() && IsIdentChar(src[pos])) ++pos;
      const std::string_view word = src.substr(start, pos - start);
      if ((word == "DynamicActionSpec" || word == "DynamicActions") &&
          prev_word != "class" && prev_word != "def") {
        dispatch_call(word, /*is_member=*/false, line);
      }
      prev_word = std::string(word);
    } else {
      ++pos;
    }
  }
  for (LoadedAction& act : file_actions) {
    MergeDiscoveredAction(actions, std::move(act));
  }
}

void DiscoverPythonActions(const fs::path& robot_dir,
                           const std::vector<std::string>& node_targets,
                           std::vector<LoadedAction>& actions,
                           std::vector<std::string>& warnings) {
  std::error_code ec;
  const fs::path canon_robot_dir = fs::weakly_canonical(robot_dir, ec);
  if (ec) return;

  std::vector<fs::path> scan_roots = {
      robot_dir / "main_processor" / "autonomous",
      robot_dir / "autonomous",
  };
  for (const std::string& target : node_targets) {
    if (auto d = ResolveNodeTargetDir(robot_dir, canon_robot_dir, target)) {
      scan_roots.push_back(std::move(*d));
    }
  }
  scan_roots.push_back(robot_dir / "main_processor");

  std::set<fs::path> visited_dirs;
  std::set<fs::path> seen_files;
  std::vector<fs::path> files;
  for (const fs::path& root : scan_roots) {
    if (files.size() >= kMaxScannedPyFiles) break;
    CollectPythonFilesBounded(root, 0, visited_dirs, seen_files, files);
  }
  std::sort(files.begin(), files.end());
  for (const fs::path& file : files) {
    std::string read_err;
    const std::string rel = file.lexically_relative(robot_dir).generic_string();
    if (const auto text =
            ReadRegularFileBounded(file, kMaxScannedPyFileBytes, read_err)) {
      ScanPythonSourceForActions(*text, rel, actions);
    } else {
      warnings.push_back(rel + ": skipped Python action scan (" + read_err +
                         ")");
    }
  }
}

}  // namespace studio::auto_builder::internal
