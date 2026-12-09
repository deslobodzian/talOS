#include "studio/auto/auto_toml.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "studio/auto/auto_http_util.h"

namespace studio::auto_builder::internal {
namespace {

constexpr int kCoordPrecisionDigits = 3;
constexpr int kAnglePrecisionDigits = 4;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusConflict = 409;
constexpr int kHttpStatusInternalError = 500;

bool IsBareRoutineKeyStart(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '_';
}

// Extracts any trailing unquoted `# ...` comment (including preceding spaces
// or tabs) from `line`, or returns empty string if none.
std::string ExtractInlineCommentSuffix(std::string_view line) {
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
    } else if (c == '#') {
      std::size_t ws_start = i;
      while (ws_start > 0 &&
             (line[ws_start - 1] == ' ' || line[ws_start - 1] == '\t')) {
        --ws_start;
      }
      return std::string(line.substr(ws_start));
    }
  }
  return {};
}

// Extracts the key name from a single-line TOML `key = value` assignment, or
// std::nullopt if `line` is blank, a comment, or not a simple assignment.
std::optional<std::string> ExtractTomlKeyFromAssignmentLine(
    std::string_view line) {
  bool in_double = false;
  bool in_single = false;
  bool escaped = false;
  std::size_t eq_pos = std::string_view::npos;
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
    } else if (c == '#') {
      break;
    } else if (c == '=') {
      eq_pos = i;
      break;
    }
  }
  if (eq_pos == std::string_view::npos) return std::nullopt;
  std::string key = TrimCopy(line.substr(0, eq_pos));
  if (key.empty()) return std::nullopt;
  if (key.size() >= 2 && key.front() == '\'' && key.back() == '\'') {
    return key.substr(1, key.size() - 2);
  }
  if (key.size() >= 2 && key.front() == '"' && key.back() == '"') {
    std::string unescaped;
    unescaped.reserve(key.size() - 2);
    for (std::size_t i = 1; i + 1 < key.size(); ++i) {
      if (key[i] == '\\' && i + 2 < key.size()) {
        ++i;
      }
      unescaped.push_back(key[i]);
    }
    return unescaped;
  }
  return key;
}

// Strips an unquoted `# ...` inline comment from a TOML line and trims spaces.
std::string StripTomlLineComment(std::string_view line) {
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
    } else if (c == '#') {
      return TrimCopy(line.substr(0, i));
    }
  }
  return TrimCopy(line);
}

bool IsTableHeaderLine(std::string_view line) {
  const std::string clean = StripTomlLineComment(line);
  return clean.size() >= 2 && clean.front() == '[' && clean.back() == ']';
}

struct SectionRange {
  bool found = false;
  std::size_t start_idx = 0;
  std::size_t block_end = 0;  // excludes trailing comments/blank lines of next
  std::size_t next_section = 0;
};

SectionRange FindSectionRange(const std::vector<std::string>& lines,
                              std::string_view header) {
  SectionRange range;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (StripTomlLineComment(lines[i]) == header) {
      range.found = true;
      range.start_idx = i;
      break;
    }
  }
  if (!range.found) return range;

  range.next_section = lines.size();
  for (std::size_t i = range.start_idx + 1; i < lines.size(); ++i) {
    if (IsTableHeaderLine(lines[i])) {
      range.next_section = i;
      break;
    }
  }
  // Keep trailing blank lines and comments attached to the following section.
  range.block_end = range.next_section;
  while (range.block_end > range.start_idx + 1) {
    const std::string prev = TrimCopy(lines[range.block_end - 1]);
    if (prev.empty() || prev.front() == '#') {
      --range.block_end;
    } else {
      break;
    }
  }
  return range;
}

bool LineStartsRoutinesKey(std::string_view line) {
  const std::string trimmed = TrimCopy(line);
  constexpr std::string_view kKey = "routines";
  if (!trimmed.starts_with(kKey)) return false;
  std::size_t pos = kKey.size();
  while (pos < trimmed.size() &&
         (trimmed[pos] == ' ' || trimmed[pos] == '\t')) {
    ++pos;
  }
  return pos < trimmed.size() && trimmed[pos] == '=';
}

// Counts net `[` minus `]` outside quoted strings and `#` comments on one line.
int BracketDelta(std::string_view line, bool& saw_open) {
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

std::string FormatRoutinesAssignment(const std::vector<std::string>& names) {
  std::string out = "routines = [";
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i > 0) out += ", ";
    out += "\"" + EscapeTomlString(names[i]) + "\"";
  }
  out += "]";
  return out;
}

std::vector<std::string> ExtractExistingRoutineOrder(std::string_view toml_text,
                                                     bool& had_routines_key) {
  had_routines_key = false;
  std::vector<std::string> order;
  std::set<std::string> seen;
  try {
    const toml::table doc = toml::parse(toml_text);
    const auto* sub = doc["subsystem"].as_table();
    if (sub == nullptr) return order;
    if (const auto* arr = (*sub)["routines"].as_array()) {
      had_routines_key = true;
      for (const auto& elem : *arr) {
        if (auto s = elem.value<std::string>()) {
          if (seen.insert(*s).second) order.push_back(*s);
        }
      }
    }
    if (const auto* rout_tbl = (*sub)["routine"].as_table()) {
      for (const auto& [rname, _] : *rout_tbl) {
        const std::string s(rname.str());
        if (seen.insert(s).second) order.push_back(s);
      }
    }
  } catch (const std::exception&) {
    had_routines_key = false;
    order.clear();
  }
  return order;
}

void UpdateRoutinesListInLines(std::vector<std::string>& lines,
                               const std::vector<std::string>& updated_names,
                               bool had_routines_key,
                               bool ensure_routines_key) {
  const SectionRange sub_range = FindSectionRange(lines, "[subsystem]");
  if (!sub_range.found) return;

  for (std::size_t i = sub_range.start_idx + 1; i < sub_range.block_end; ++i) {
    if (!LineStartsRoutinesKey(lines[i])) continue;
    bool saw_open = false;
    int depth = BracketDelta(lines[i], saw_open);
    std::size_t end_i = i + 1;
    while (end_i < sub_range.block_end && (!saw_open || depth > 0)) {
      depth += BracketDelta(lines[end_i], saw_open);
      ++end_i;
    }
    lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(i),
                lines.begin() + static_cast<std::ptrdiff_t>(end_i));
    lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(i),
                 FormatRoutinesAssignment(updated_names));
    return;
  }

  if (!had_routines_key && ensure_routines_key) {
    lines.insert(
        lines.begin() + static_cast<std::ptrdiff_t>(sub_range.block_end),
        FormatRoutinesAssignment(updated_names));
  }
}

std::string JoinLinesWithTrailingNewline(
    const std::vector<std::string>& lines) {
  std::string out;
  for (const std::string& line : lines) {
    out += line;
    out.push_back('\n');
  }
  return out;
}

}  // namespace

bool IsValidRoutineName(std::string_view name) noexcept {
  if (name.empty() || !IsBareRoutineKeyStart(name.front())) {
    return false;
  }
  for (const char c : name) {
    if (!IsBareRoutineKeyStart(c) && c != '-') {
      return false;
    }
  }
  return true;
}

bool HasTrajectoriesSection(std::string_view toml_text) {
  try {
    const toml::table doc = toml::parse(toml_text);
    return doc["trajectories"].as_table() != nullptr;
  } catch (const std::exception&) {
    return false;
  }
}

std::map<std::string, std::string> ParseTrajectoriesTable(
    std::string_view toml_text) {
  std::map<std::string, std::string> entries;
  try {
    const toml::table doc = toml::parse(toml_text);
    const auto* traj_tbl = doc["trajectories"].as_table();
    if (traj_tbl == nullptr) return entries;
    for (const auto& [k, v] : *traj_tbl) {
      if (auto s = v.value<std::string>()) {
        entries.emplace(std::string(k.str()), *s);
      }
    }
  } catch (const std::exception&) {
    entries.clear();
  }
  return entries;
}

RoutineTomlPatchResult PatchTrajectoriesToml(std::string_view original_toml,
                                             const TrajectoriesPatch& patch,
                                             bool* changed_out) {
  if (changed_out != nullptr) *changed_out = false;
  for (const auto& [key, _] : patch.set_entries) {
    if (!frc::trajectory::IsValidRoutineSegment(key)) {
      return {false,
              kHttpStatusBadRequest,
              "invalid_trajectory",
              "invalid trajectory segment name \"" + key + "\"",
              {}};
    }
  }
  if (patch.remove_keys.empty() && patch.set_entries.empty()) {
    return {true, kHttpStatusOk, {}, {}, std::string(original_toml)};
  }

  std::vector<std::string> lines = SplitLines(original_toml);
  const SectionRange traj_range = FindSectionRange(lines, "[trajectories]");
  if (traj_range.found) {
    std::vector<std::string> next_body;
    std::set<std::string> updated_keys;
    for (std::size_t i = traj_range.start_idx + 1; i < traj_range.block_end;
         ++i) {
      if (const auto key_opt = ExtractTomlKeyFromAssignmentLine(lines[i])) {
        if (const auto it = patch.set_entries.find(*key_opt);
            it != patch.set_entries.end()) {
          const std::string suffix = ExtractInlineCommentSuffix(lines[i]);
          next_body.push_back(it->first + " = \"" +
                              EscapeTomlString(it->second) + "\"" + suffix);
          updated_keys.insert(it->first);
          continue;
        }
        if (patch.remove_keys.contains(*key_opt)) {
          continue;
        }
      }
      next_body.push_back(lines[i]);
    }
    for (const auto& [k, v] : patch.set_entries) {
      if (!updated_keys.contains(k)) {
        next_body.push_back(k + " = \"" + EscapeTomlString(v) + "\"");
      }
    }
    lines.erase(
        lines.begin() + static_cast<std::ptrdiff_t>(traj_range.start_idx + 1),
        lines.begin() + static_cast<std::ptrdiff_t>(traj_range.block_end));
    lines.insert(
        lines.begin() + static_cast<std::ptrdiff_t>(traj_range.start_idx + 1),
        next_body.begin(), next_body.end());
  } else if (patch.create_section_if_missing && !patch.set_entries.empty()) {
    std::vector<std::string> block;
    block.emplace_back();
    block.emplace_back("[trajectories]");
    for (const auto& [k, v] : patch.set_entries) {
      block.push_back(k + " = \"" + EscapeTomlString(v) + "\"");
    }
    const SectionRange sub_range = FindSectionRange(lines, "[subsystem]");
    if (sub_range.found) {
      if (sub_range.block_end < lines.size() &&
          !TrimCopy(lines[sub_range.block_end]).empty()) {
        block.emplace_back();
      }
      lines.insert(
          lines.begin() + static_cast<std::ptrdiff_t>(sub_range.block_end),
          block.begin(), block.end());
    } else {
      while (!lines.empty() && lines.back().empty()) lines.pop_back();
      if (lines.empty()) block.erase(block.begin());
      lines.insert(lines.end(), block.begin(), block.end());
    }
  } else {
    return {true, kHttpStatusOk, {}, {}, std::string(original_toml)};
  }

  const std::string patched = JoinLinesWithTrailingNewline(lines);
  try {
    (void)toml::parse(patched);
  } catch (const std::exception& e) {
    return {false,
            kHttpStatusInternalError,
            "toml_parse_error",
            std::string("patched autonomous.toml is invalid: ") + e.what(),
            {}};
  }
  if (changed_out != nullptr) *changed_out = (patched != original_toml);
  return {true, kHttpStatusOk, {}, {}, patched};
}

void ParseAutonomousPoses(const toml::table& auto_tbl,
                          std::vector<LoadedPose>& out_poses) {
  const auto* pose_tbl = auto_tbl["pose"].as_table();
  if (pose_tbl == nullptr) return;
  for (const auto& [pname, pval] : *pose_tbl) {
    const auto* pt = pval.as_table();
    if (pt == nullptr) continue;
    const double x_m = (*pt)["x_m"].value_or(0.0);
    const double y_m = (*pt)["y_m"].value_or(0.0);
    const double yaw_rad = (*pt)["yaw_rad"].value_or(0.0);
    if (!(std::isfinite(x_m) && std::isfinite(y_m) && std::isfinite(yaw_rad))) {
      continue;
    }
    out_poses.push_back({std::string(pname.str()), x_m, y_m, yaw_rad});
  }
}

void ParseAutonomousActions(const toml::table& auto_tbl,
                            std::vector<LoadedAction>& out_actions) {
  const auto* act_tbl = auto_tbl["action"].as_table();
  if (act_tbl == nullptr) return;
  for (const auto& [aname, aval] : *act_tbl) {
    const auto* at = aval.as_table();
    if (at == nullptr) continue;
    LoadedAction act;
    act.name = std::string(aname.str());
    act.subsystem = (*at)["subsystem"].value_or(std::string{});
    act.source = (*at)["source"].value_or(std::string{"auto"});
    const std::string raw_kind = (*at)["kind"].value_or(std::string{});
    act.kind = (raw_kind == "cpp" || raw_kind == "code") ? "cpp" : "toml";
    if (const auto summary = (*at)["summary"].value<std::string>();
        summary && !summary->empty()) {
      act.summary = *summary;
    } else if (!act.subsystem.empty()) {
      act.summary = act.subsystem + "/" + act.source;
    } else {
      act.summary = "TOML action";
    }
    if (const auto timeout = (*at)["default_timeout_s"].value<double>();
        timeout && std::isfinite(*timeout) && *timeout >= 0.0) {
      act.default_timeout_s = timeout;
    }
    out_actions.push_back(std::move(act));
  }
}

void ParseAutonomousRoutines(const toml::table& auto_tbl,
                             std::vector<LoadedRoutine>& out_routines) {
  const auto* rout_tbl = auto_tbl["routine"].as_table();
  if (rout_tbl == nullptr) return;
  std::vector<std::string> order;
  std::set<std::string> seen;
  if (const auto* list = auto_tbl["routines"].as_array()) {
    for (const auto& elem : *list) {
      if (auto s = elem.value<std::string>()) {
        if (seen.insert(*s).second) order.push_back(*s);
      }
    }
  }
  for (const auto& [rname, _] : *rout_tbl) {
    const std::string s(rname.str());
    if (seen.insert(s).second) order.push_back(s);
  }
  for (const std::string& rname : order) {
    const auto* rt = (*rout_tbl)[rname].as_table();
    if (rt == nullptr) continue;
    LoadedRoutine lr;
    lr.name = rname;
    if (const auto* steps = (*rt)["steps"].as_array()) {
      for (const auto& s : *steps) {
        if (auto sv = s.value<std::string>()) lr.steps.push_back(*sv);
      }
    }
    const auto sx = (*rt)["start_x_m"].value<double>();
    const auto sy = (*rt)["start_y_m"].value<double>();
    const auto syaw = (*rt)["start_yaw_rad"].value<double>();
    if (sx && sy && syaw && std::isfinite(*sx) && std::isfinite(*sy) &&
        std::isfinite(*syaw)) {
      lr.has_start_pose = true;
      lr.start_x_m = *sx;
      lr.start_y_m = *sy;
      lr.start_yaw_rad = *syaw;
    }
    out_routines.push_back(std::move(lr));
  }
}

bool ParseRoutinesFromAutonomousTomlText(
    std::string_view toml_text, std::vector<LoadedRoutine>& out_routines,
    std::string& out_error) {
  try {
    const toml::table doc = toml::parse(toml_text);
    out_routines.clear();
    if (const auto* sub = doc["subsystem"].as_table()) {
      ParseAutonomousRoutines(*sub, out_routines);
    }
    return true;
  } catch (const std::exception& e) {
    out_error = e.what();
    return false;
  }
}

std::string FormatRoutineTomlSnippet(const std::string& name,
                                     const std::vector<std::string>& steps,
                                     bool has_start_pose, double start_x_m,
                                     double start_y_m, double start_yaw_rad) {
  std::string out = "[subsystem.routine." + name + "]\n";
  if (has_start_pose) {
    out +=
        "start_x_m = " + FormatFixed(start_x_m, kCoordPrecisionDigits) + "\n";
    out +=
        "start_y_m = " + FormatFixed(start_y_m, kCoordPrecisionDigits) + "\n";
    out +=
        "start_yaw_rad = " + FormatFixed(start_yaw_rad, kAnglePrecisionDigits) +
        "\n";
  }
  out += "steps = [\n";
  for (const std::string& step : steps) {
    out += "  \"" + EscapeTomlString(step) + "\",\n";
  }
  out += "]\n";
  return out;
}

RoutineTomlPatchResult PatchAutonomousToml(std::string_view original_toml,
                                           const std::string& routine_name,
                                           const std::string& snippet,
                                           RoutineTomlOp op,
                                           std::string_view rename_from,
                                           bool ensure_routines_key) {
  if (!IsValidRoutineName(routine_name)) {
    return {false,
            kHttpStatusBadRequest,
            "invalid_routine",
            "invalid routine name \"" + routine_name + "\"",
            {}};
  }
  if (!rename_from.empty() && !IsValidRoutineName(rename_from)) {
    return {
        false,
        kHttpStatusBadRequest,
        "invalid_routine",
        "invalid rename_from identifier \"" + std::string(rename_from) + "\"",
        {}};
  }
  std::vector<std::string> lines = SplitLines(original_toml);
  const bool is_rename = (op == RoutineTomlOp::kUpsert &&
                          !rename_from.empty() && rename_from != routine_name);

  const std::string target_header = "[subsystem.routine." + routine_name + "]";
  const SectionRange existing_target = FindSectionRange(lines, target_header);
  if (is_rename && existing_target.found) {
    return {false,
            kHttpStatusConflict,
            "conflict",
            "routine \"" + routine_name + "\" already exists",
            {}};
  }

  bool had_routines_key = false;
  const std::vector<std::string> prev_order =
      ExtractExistingRoutineOrder(original_toml, had_routines_key);

  if (op == RoutineTomlOp::kDelete) {
    const bool in_list = std::find(prev_order.begin(), prev_order.end(),
                                   routine_name) != prev_order.end();
    if (!existing_target.found && !in_list) {
      return {false,
              kHttpStatusNotFound,
              "not_found",
              "routine \"" + routine_name + "\" not found",
              {}};
    }
  }

  // Compute updated `[subsystem] routines = [...]` ordering.
  std::vector<std::string> next_order;
  next_order.reserve(prev_order.size() + 1);
  bool placed = false;
  for (const std::string& existing : prev_order) {
    if (op == RoutineTomlOp::kDelete) {
      if (existing != routine_name) next_order.push_back(existing);
    } else if (is_rename) {
      if (existing == rename_from) {
        next_order.push_back(routine_name);
        placed = true;
      } else if (existing != routine_name) {
        next_order.push_back(existing);
      }
    } else {
      if (existing == routine_name) placed = true;
      next_order.push_back(existing);
    }
  }
  if (op == RoutineTomlOp::kUpsert && !placed) {
    next_order.push_back(routine_name);
  }

  const bool order_changed = (next_order != prev_order);
  if (order_changed || (!had_routines_key && ensure_routines_key)) {
    UpdateRoutinesListInLines(lines, next_order, had_routines_key,
                              ensure_routines_key);
  }

  // Patch `[subsystem.routine.<...>]` table comment-preservingly.
  const std::string search_header =
      is_rename ? ("[subsystem.routine." + std::string(rename_from) + "]")
                : target_header;
  const SectionRange range = FindSectionRange(lines, search_header);
  if (op == RoutineTomlOp::kDelete) {
    if (range.found) {
      std::size_t erase_start = range.start_idx;
      // Remove a single blank separator immediately before the deleted block
      // when it precedes trailing blank lines or EOF.
      if (erase_start > 0 && TrimCopy(lines[erase_start - 1]).empty() &&
          (range.block_end == lines.size() ||
           TrimCopy(lines[range.block_end]).empty())) {
        --erase_start;
      }
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(erase_start),
                  lines.begin() + static_cast<std::ptrdiff_t>(range.block_end));
    }
  } else {
    const std::vector<std::string> snip_lines = SplitLines(snippet);
    if (range.found) {
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(range.start_idx),
                  lines.begin() + static_cast<std::ptrdiff_t>(range.block_end));
      lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(range.start_idx),
                   snip_lines.begin(), snip_lines.end());
    } else {
      while (!lines.empty() && lines.back().empty()) lines.pop_back();
      if (!lines.empty()) lines.emplace_back();
      lines.insert(lines.end(), snip_lines.begin(), snip_lines.end());
    }
  }

  const std::string patched = JoinLinesWithTrailingNewline(lines);
  try {
    (void)toml::parse(patched);
  } catch (const std::exception& e) {
    return {false,
            kHttpStatusInternalError,
            "toml_parse_error",
            std::string("patched autonomous.toml is invalid: ") + e.what(),
            {}};
  }
  return {true, kHttpStatusOk, {}, {}, patched};
}

std::string BuildUnifiedDiff(const std::string& file_path,
                             std::string_view before_text,
                             std::string_view after_text,
                             std::size_t context_lines) {
  if (before_text == after_text) {
    return "--- a/" + file_path + "\n+++ b/" + file_path +
           "\n(no changes against disk)\n";
  }
  const std::vector<std::string> a = SplitLines(before_text);
  const std::vector<std::string> b = SplitLines(after_text);
  const std::size_t m = a.size();
  const std::size_t n = b.size();

  // Bounded LCS table (autonomous.toml files are small configs).
  std::vector<std::vector<int>> dp(m + 1, std::vector<int>(n + 1, 0));
  for (std::size_t i = m; i-- > 0;) {
    for (std::size_t j = n; j-- > 0;) {
      if (a[i] == b[j]) {
        dp[i][j] = dp[i + 1][j + 1] + 1;
      } else {
        dp[i][j] = std::max(dp[i + 1][j], dp[i][j + 1]);
      }
    }
  }

  struct Op {
    char kind;
    std::string line;
    std::size_t a_line;
    std::size_t b_line;
  };
  std::vector<Op> ops;
  std::size_t i = 0;
  std::size_t j = 0;
  while (i < m && j < n) {
    if (a[i] == b[j]) {
      ops.push_back({' ', a[i], i + 1, j + 1});
      ++i;
      ++j;
    } else if (dp[i + 1][j] >= dp[i][j + 1]) {
      ops.push_back({'-', a[i], i + 1, j + 1});
      ++i;
    } else {
      ops.push_back({'+', b[j], i + 1, j + 1});
      ++j;
    }
  }
  while (i < m) {
    ops.push_back({'-', a[i], i + 1, j + 1});
    ++i;
  }
  while (j < n) {
    ops.push_back({'+', b[j], i + 1, j + 1});
    ++j;
  }

  std::vector<std::size_t> changed;
  for (std::size_t idx = 0; idx < ops.size(); ++idx) {
    if (ops[idx].kind != ' ') changed.push_back(idx);
  }
  if (changed.empty()) {
    return "--- a/" + file_path + "\n+++ b/" + file_path +
           "\n(no changes against disk)\n";
  }

  std::vector<std::pair<std::size_t, std::size_t>> ranges;
  for (const std::size_t idx : changed) {
    const std::size_t start = idx > context_lines ? idx - context_lines : 0;
    const std::size_t end = std::min(ops.size() - 1, idx + context_lines);
    if (!ranges.empty() && start <= ranges.back().second + 1) {
      ranges.back().second = std::max(ranges.back().second, end);
    } else {
      ranges.emplace_back(start, end);
    }
  }

  std::string out = "--- a/" + file_path + "\n+++ b/" + file_path + "\n";
  for (const auto& [start, end] : ranges) {
    const std::size_t a_start = ops[start].a_line;
    const std::size_t b_start = ops[start].b_line;
    std::size_t a_count = 0;
    std::size_t b_count = 0;
    for (std::size_t k = start; k <= end; ++k) {
      if (ops[k].kind != '+') ++a_count;
      if (ops[k].kind != '-') ++b_count;
    }
    out += "@@ -" + std::to_string(a_start) + "," + std::to_string(a_count) +
           " +" + std::to_string(b_start) + "," + std::to_string(b_count) +
           " @@\n";
    for (std::size_t k = start; k <= end; ++k) {
      out.push_back(ops[k].kind);
      out += ops[k].line + "\n";
    }
  }
  return out;
}

}  // namespace studio::auto_builder::internal
