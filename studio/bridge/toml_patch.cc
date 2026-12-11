#include "studio/bridge/toml_patch.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"

namespace studio {
namespace {

constexpr std::size_t kSlotCount = 3;
constexpr int kHttpOk = 200;
constexpr int kHttpBadRequest = 400;
constexpr int kHttpForbidden = 403;
constexpr int kHttpNotFound = 404;

constexpr std::array<std::string_view, 21> kForbiddenParamSegments = {
    "commissioned",
    "can_id",
    "bus",
    "follow",
    "master_id",
    "oppose_master",
    "soft_limits",
    "reverse_limit_rot",
    "forward_limit_rot",
    "supply_limit_a",
    "stator_limit_a",
    "max_voltage",
    "max_velocity_rps",
    "max_torque_current_a",
    "foc",
    "period_us",
    "dio",
    "dio_a",
    "dio_b",
    "channel",
    "simulation_only",
};

std::string AsciiLowerCopy(std::string_view text) {
  std::string out;
  out.reserve(text.size());
  for (const char c : text) {
    out.push_back((c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a')
                                         : c);
  }
  return out;
}

std::string_view TrimView(std::string_view sv) {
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

std::string_view LeadingIndent(std::string_view line) {
  std::size_t n = 0;
  while (n < line.size() && (line[n] == ' ' || line[n] == '\t')) ++n;
  return line.substr(0, n);
}

std::size_t FindUnquotedChar(std::string_view line, char target) {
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
  std::size_t ws = hash_pos;
  while (ws > 0 && (line[ws - 1] == ' ' || line[ws - 1] == '\t')) --ws;
  return std::string{line.substr(ws)};
}

std::string_view StripCommentAndTrim(std::string_view line) {
  const std::size_t hash_pos = FindUnquotedChar(line, '#');
  return TrimView(
      hash_pos == std::string_view::npos ? line : line.substr(0, hash_pos));
}

std::optional<std::vector<std::string>> ParseDottedPath(std::string_view text) {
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

bool IsTableHeaderLine(std::string_view line) {
  const std::string_view clean = StripCommentAndTrim(line);
  return clean.size() >= 2 && clean.front() == '[' && clean.back() == ']';
}

std::optional<std::vector<std::string>> ParseStandardTableHeader(
    std::string_view line) {
  const std::string_view clean = StripCommentAndTrim(line);
  if (clean.size() < 3 || clean.front() != '[' || clean.back() != ']') {
    return std::nullopt;
  }
  if (clean.size() >= 4 && clean[1] == '[' && clean[clean.size() - 2] == ']') {
    return std::nullopt;
  }
  return ParseDottedPath(clean.substr(1, clean.size() - 2));
}

struct AssignmentLine {
  std::vector<std::string> key_path;
  std::string_view lhs_raw;
  std::string_view rhs_raw;
};

std::optional<AssignmentLine> ParseAssignmentLine(std::string_view line) {
  const std::size_t eq = FindUnquotedChar(line, '=');
  if (eq == std::string_view::npos) return std::nullopt;
  const std::string_view lhs = TrimView(line.substr(0, eq));
  if (lhs.empty()) return std::nullopt;
  auto path = ParseDottedPath(lhs);
  if (!path) return std::nullopt;
  const std::size_t hash_pos = FindUnquotedChar(line, '#');
  const std::string_view after_eq =
      hash_pos == std::string_view::npos || hash_pos < eq
          ? line.substr(eq + 1)
          : line.substr(eq + 1, hash_pos - eq - 1);
  return AssignmentLine{.key_path = std::move(*path),
                        .lhs_raw = lhs,
                        .rhs_raw = TrimView(after_eq)};
}

std::vector<std::string> SplitLines(std::string_view text,
                                    bool& had_trailing_newline) {
  had_trailing_newline = !text.empty() && text.back() == '\n';
  std::vector<std::string> lines;
  std::size_t start = 0;
  while (start < text.size()) {
    const std::size_t nl = text.find('\n', start);
    if (nl == std::string_view::npos) {
      std::string_view line = text.substr(start);
      if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
      lines.emplace_back(line);
      break;
    }
    std::string_view line = text.substr(start, nl - start);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    lines.emplace_back(line);
    start = nl + 1;
  }
  return lines;
}

std::string JoinLines(const std::vector<std::string>& lines,
                      bool trailing_newline) {
  std::string out;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    out += lines[i];
    if (i + 1 < lines.size() || trailing_newline) out.push_back('\n');
  }
  return out;
}

struct SectionRange {
  bool found{false};
  std::size_t body_start{0};
  std::size_t insert_idx{0};
  std::size_t next_section{0};
};

SectionRange FindSection(const std::vector<std::string>& lines,
                         const std::vector<std::string>& want_header) {
  SectionRange range;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    const auto parsed = ParseStandardTableHeader(lines[i]);
    if (parsed && *parsed == want_header) {
      range.found = true;
      range.body_start = i + 1;
      break;
    }
  }
  if (!range.found) return range;
  range.next_section = lines.size();
  for (std::size_t i = range.body_start; i < lines.size(); ++i) {
    if (IsTableHeaderLine(lines[i])) {
      range.next_section = i;
      break;
    }
  }
  range.insert_idx = range.next_section;
  while (range.insert_idx > range.body_start) {
    const std::string_view prev = TrimView(lines[range.insert_idx - 1]);
    if (prev.empty() || prev.front() == '#') {
      --range.insert_idx;
    } else {
      break;
    }
  }
  return range;
}

SectionRange RootSection(const std::vector<std::string>& lines) {
  SectionRange range;
  range.found = true;
  range.body_start = 0;
  range.next_section = lines.size();
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (IsTableHeaderLine(lines[i])) {
      range.next_section = i;
      break;
    }
  }
  range.insert_idx = range.next_section;
  while (range.insert_idx > 0) {
    const std::string_view prev = TrimView(lines[range.insert_idx - 1]);
    if (prev.empty() || prev.front() == '#') {
      --range.insert_idx;
    } else {
      break;
    }
  }
  return range;
}

std::string FormatHeader(const std::vector<std::string>& segments) {
  std::string out = "[";
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (i > 0) out.push_back('.');
    out += segments[i];
  }
  out.push_back(']');
  return out;
}

std::string_view TomlGravityTypeName(talos::hardware::GravityType kind) {
  return kind == talos::hardware::GravityType::kArmCosine ? "ArmCosine"
                                                          : "ElevatorStatic";
}

std::string FormatInlineSlotTable(const talos::hardware::Gains& gains,
                                  bool include_gravity_type) {
  std::string out = "{ p = " + FormatTomlFloat(gains.p) +
                    ", i = " + FormatTomlFloat(gains.i) +
                    ", d = " + FormatTomlFloat(gains.d) +
                    ", s = " + FormatTomlFloat(gains.s) +
                    ", v = " + FormatTomlFloat(gains.v) +
                    ", a = " + FormatTomlFloat(gains.a) +
                    ", g = " + FormatTomlFloat(gains.g);
  if (include_gravity_type ||
      gains.gravity_type == talos::hardware::GravityType::kArmCosine) {
    out += ", gravity_type = \"";
    out += TomlGravityTypeName(gains.gravity_type);
    out += "\"";
  }
  out += " }";
  return out;
}

bool UpsertScalarInSection(std::vector<std::string>& lines,
                           SectionRange& section,
                           const std::vector<std::string>& key_path,
                           std::string_view formatted_value,
                           bool insert_if_missing) {
  for (std::size_t i = section.body_start; i < section.next_section; ++i) {
    const auto assigned = ParseAssignmentLine(lines[i]);
    if (!assigned || assigned->key_path != key_path) continue;
    const std::string_view indent = LeadingIndent(lines[i]);
    const std::string comment = ExtractInlineCommentSuffix(lines[i]);
    lines[i] = std::string{indent} + std::string{assigned->lhs_raw} + " = " +
               std::string{formatted_value} + comment;
    return true;
  }
  if (!insert_if_missing) return false;
  std::string joined_key;
  for (std::size_t i = 0; i < key_path.size(); ++i) {
    if (i > 0) joined_key.push_back('.');
    joined_key += key_path[i];
  }
  lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(section.insert_idx),
               joined_key + " = " + std::string{formatted_value});
  ++section.insert_idx;
  ++section.next_section;
  return true;
}

}  // namespace

bool IsForbiddenTuningParamKey(std::string_view key) noexcept {
  if (key.empty()) return true;
  std::size_t pos = 0;
  bool first = true;
  while (pos <= key.size()) {
    const std::size_t dot = key.find('.', pos);
    const std::string_view seg = dot == std::string_view::npos
                                     ? key.substr(pos)
                                     : key.substr(pos, dot - pos);
    if (seg.empty()) return true;
    if (first && talos::config::IsFrameworkSubsystemKey(seg)) return true;
    const std::string lower = AsciiLowerCopy(seg);
    for (const std::string_view forbidden : kForbiddenParamSegments) {
      if (lower == forbidden) return true;
    }
    first = false;
    if (dot == std::string_view::npos) break;
    pos = dot + 1;
  }
  return false;
}

std::string FormatTomlFloat(double value) {
  if (!std::isfinite(value)) return "0.0";
  if (value == 0.0) return "0.0";
  std::array<char, 64> buf{};
  const auto [end, ec] = std::to_chars(buf.data(), buf.data() + buf.size(),
                                       value, std::chars_format::general);
  if (ec != std::errc{}) return "0.0";
  std::string out(buf.data(), static_cast<std::size_t>(end - buf.data()));
  if (out.find('.') == std::string::npos &&
      out.find('e') == std::string::npos &&
      out.find('E') == std::string::npos) {
    out += ".0";
  }
  return out;
}

TomlPatchResult PatchMotorTomlText(
    std::string_view original_toml, bool subsystem_file,
    std::string_view subsystem, std::string_view motor_name, std::uint8_t slot,
    const MotorTuningSnapshot& desired, const MotorTuningSnapshot& saved) {
  TomlPatchResult result;
  if (slot >= kSlotCount) {
    result.status = kHttpBadRequest;
    result.error = "slot must be 0, 1, or 2";
    return result;
  }
  std::vector<std::string> motor_header;
  if (subsystem_file) {
    motor_header = {"motors", std::string{motor_name}};
  } else {
    motor_header = {"subsystems", std::string{subsystem}, "motors",
                    std::string{motor_name}};
  }
  const std::string slot_key = "slot" + std::to_string(slot);
  std::vector<std::string> slot_header = motor_header;
  slot_header.push_back(slot_key);

  bool trailing_nl = true;
  std::vector<std::string> lines = SplitLines(original_toml, trailing_nl);

  SectionRange motor_sec = FindSection(lines, motor_header);
  if (!motor_sec.found) {
    result.status = kHttpNotFound;
    result.error = "motor section " + FormatHeader(motor_header) +
                   " not found in target TOML";
    return result;
  }

  const talos::hardware::Gains& gains = desired.slots[slot];
  std::string snippet = FormatHeader(motor_header) + "\n";

  // 1. Update MotionMagic fields in [motors.<name>] when modified.
  struct MotionField {
    std::string_view key;
    double desired_val;
    double saved_val;
  };
  const std::array<MotionField, 5> mm_fields{{
      {"cruise_velocity_rps", desired.cruise_velocity_rps,
       saved.cruise_velocity_rps},
      {"acceleration_rps2", desired.acceleration_rps2, saved.acceleration_rps2},
      {"jerk_rps3", desired.jerk_rps3, saved.jerk_rps3},
      {"motion_magic_expo_kv", desired.motion_magic_expo_kv,
       saved.motion_magic_expo_kv},
      {"motion_magic_expo_ka", desired.motion_magic_expo_ka,
       saved.motion_magic_expo_ka},
  }};
  for (const auto& f : mm_fields) {
    if (f.desired_val == f.saved_val) continue;
    const std::string formatted = FormatTomlFloat(f.desired_val);
    UpsertScalarInSection(lines, motor_sec, {std::string{f.key}}, formatted,
                          /*insert_if_missing=*/true);
    snippet += std::string{f.key} + " = " + formatted + "\n";
  }

  // 2. Patch slot<N>: dedicated subtable > inline table > insert inline table.
  SectionRange slot_sec = FindSection(lines, slot_header);
  if (slot_sec.found) {
    const talos::hardware::Gains& saved_gains = saved.slots[slot];
    struct GainField {
      std::string_view key;
      double desired_val;
      double saved_val;
    };
    const std::array<GainField, 7> gain_fields{{
        {"p", gains.p, saved_gains.p},
        {"i", gains.i, saved_gains.i},
        {"d", gains.d, saved_gains.d},
        {"s", gains.s, saved_gains.s},
        {"v", gains.v, saved_gains.v},
        {"a", gains.a, saved_gains.a},
        {"g", gains.g, saved_gains.g},
    }};
    for (const auto& f : gain_fields) {
      const bool insert = f.desired_val != 0.0 || f.desired_val != f.saved_val;
      UpsertScalarInSection(lines, slot_sec, {std::string{f.key}},
                            FormatTomlFloat(f.desired_val), insert);
    }
    const bool has_gravity_line = [&]() {
      for (std::size_t i = slot_sec.body_start; i < slot_sec.next_section;
           ++i) {
        const auto a = ParseAssignmentLine(lines[i]);
        if (a && a->key_path.size() == 1 && a->key_path[0] == "gravity_type") {
          return true;
        }
      }
      return false;
    }();
    if (has_gravity_line ||
        gains.gravity_type == talos::hardware::GravityType::kArmCosine) {
      UpsertScalarInSection(
          lines, slot_sec, {"gravity_type"},
          "\"" + std::string{TomlGravityTypeName(gains.gravity_type)} + "\"",
          /*insert_if_missing=*/true);
    }
    snippet += slot_key + " = " + FormatInlineSlotTable(gains, false) + "\n";
  } else {
    bool had_gravity = false;
    for (std::size_t i = motor_sec.body_start; i < motor_sec.next_section;
         ++i) {
      const auto a = ParseAssignmentLine(lines[i]);
      if (a && a->key_path.size() == 1 && a->key_path[0] == slot_key) {
        had_gravity = a->rhs_raw.find("gravity_type") != std::string_view::npos;
        break;
      }
    }
    const std::string inline_val = FormatInlineSlotTable(gains, had_gravity);
    UpsertScalarInSection(lines, motor_sec, {slot_key}, inline_val,
                          /*insert_if_missing=*/true);
    snippet += slot_key + " = " + inline_val + "\n";
  }

  result.ok = true;
  result.status = kHttpOk;
  result.patched_content = JoinLines(lines, trailing_nl);
  result.toml_patch = std::move(snippet);
  return result;
}

TomlPatchResult PatchParamTomlText(std::string_view original_toml,
                                   bool subsystem_file,
                                   std::string_view subsystem,
                                   std::string_view key, double value) {
  TomlPatchResult result;
  if (IsForbiddenTuningParamKey(key)) {
    result.status = kHttpForbidden;
    result.error = "refused to patch protected key '" + std::string{key} + "'";
    return result;
  }
  if (!std::isfinite(value)) {
    result.status = kHttpBadRequest;
    result.error = "parameter value must be finite";
    return result;
  }
  const auto key_parts = ParseDottedPath(key);
  if (!key_parts || key_parts->empty()) {
    result.status = kHttpBadRequest;
    result.error = "invalid parameter key";
    return result;
  }

  bool trailing_nl = true;
  std::vector<std::string> lines = SplitLines(original_toml, trailing_nl);
  const std::string formatted = FormatTomlFloat(value);
  const std::string leaf = key_parts->back();
  const std::vector<std::string> prefix(key_parts->begin(),
                                        key_parts->end() - 1);

  std::vector<std::string> target_header;
  bool updated = false;
  if (subsystem_file) {
    if (prefix.empty()) {
      SectionRange sub_sec = FindSection(lines, {"subsystem"});
      if (sub_sec.found &&
          UpsertScalarInSection(lines, sub_sec, {leaf}, formatted, false)) {
        target_header = {"subsystem"};
        updated = true;
      }
      if (!updated) {
        SectionRange root_sec = RootSection(lines);
        if (UpsertScalarInSection(lines, root_sec, {leaf}, formatted, false)) {
          updated = true;
        }
      }
    } else {
      SectionRange nested = FindSection(lines, prefix);
      if (nested.found &&
          UpsertScalarInSection(lines, nested, {leaf}, formatted, false)) {
        target_header = prefix;
        updated = true;
      }
      if (!updated) {
        std::vector<std::string> sub_nested = {"subsystem"};
        sub_nested.insert(sub_nested.end(), prefix.begin(), prefix.end());
        SectionRange sub_nested_sec = FindSection(lines, sub_nested);
        if (sub_nested_sec.found &&
            UpsertScalarInSection(lines, sub_nested_sec, {leaf}, formatted,
                                  false)) {
          target_header = sub_nested;
          updated = true;
        }
      }
      if (!updated) {
        SectionRange sub_sec = FindSection(lines, {"subsystem"});
        if (sub_sec.found && UpsertScalarInSection(lines, sub_sec, *key_parts,
                                                   formatted, false)) {
          target_header = {"subsystem"};
          updated = true;
        }
      }
    }
  } else {
    std::vector<std::string> base_header = {"subsystems",
                                            std::string{subsystem}};
    if (prefix.empty()) {
      SectionRange sub_sec = FindSection(lines, base_header);
      if (sub_sec.found &&
          UpsertScalarInSection(lines, sub_sec, {leaf}, formatted, false)) {
        target_header = base_header;
        updated = true;
      }
    } else {
      std::vector<std::string> full_header = base_header;
      full_header.insert(full_header.end(), prefix.begin(), prefix.end());
      SectionRange nested = FindSection(lines, full_header);
      if (nested.found &&
          UpsertScalarInSection(lines, nested, {leaf}, formatted, false)) {
        target_header = full_header;
        updated = true;
      }
      if (!updated) {
        SectionRange sub_sec = FindSection(lines, base_header);
        if (sub_sec.found && UpsertScalarInSection(lines, sub_sec, *key_parts,
                                                   formatted, false)) {
          target_header = base_header;
          updated = true;
        }
      }
    }
  }

  if (!updated) {
    result.status = kHttpNotFound;
    result.error = "parameter '" + std::string{key} + "' not found in TOML";
    return result;
  }

  std::string snippet;
  if (!target_header.empty()) {
    snippet += FormatHeader(target_header) + "\n";
  }
  const std::string snippet_key =
      (target_header.size() == 1 && target_header[0] == "subsystem" &&
       !prefix.empty())
          ? std::string{key}
          : leaf;
  snippet += snippet_key + " = " + formatted + "\n";

  result.ok = true;
  result.status = kHttpOk;
  result.patched_content = JoinLines(lines, trailing_nl);
  result.toml_patch = std::move(snippet);
  return result;
}

TomlPatchResult BuildMotorPatchPreview(const std::string& config_path,
                                       std::string_view subsystem,
                                       std::string_view motor_name,
                                       std::optional<std::uint8_t> slot,
                                       const MotorTuningSnapshot& desired,
                                       const MotorTuningSnapshot& saved) {
  TomlPatchResult out;
  const auto located = LocateMotorTomlFile(config_path, subsystem, motor_name);
  const bool subsystem_file = located ? located->subsystem_file : false;
  const std::string target_file = located ? located->path : config_path;

  std::vector<std::uint8_t> slots;
  if (slot.has_value()) {
    if (*slot >= kSlotCount) {
      out.status = kHttpBadRequest;
      out.error = "slot must be 0, 1, or 2";
      return out;
    }
    slots.push_back(*slot);
  } else {
    for (std::uint8_t s = 0; s < kSlotCount; ++s) {
      if (desired.slots[s] != saved.slots[s]) slots.push_back(s);
    }
    if (slots.empty()) slots.push_back(0);
  }

  const std::vector<std::string> motor_header =
      subsystem_file
          ? std::vector<std::string>{"motors", std::string{motor_name}}
          : std::vector<std::string>{"subsystems", std::string{subsystem},
                                     "motors", std::string{motor_name}};
  std::string snippet = FormatHeader(motor_header) + "\n";
  if (desired.cruise_velocity_rps != saved.cruise_velocity_rps) {
    snippet += "cruise_velocity_rps = " +
               FormatTomlFloat(desired.cruise_velocity_rps) + "\n";
  }
  if (desired.acceleration_rps2 != saved.acceleration_rps2) {
    snippet +=
        "acceleration_rps2 = " + FormatTomlFloat(desired.acceleration_rps2) +
        "\n";
  }
  if (desired.jerk_rps3 != saved.jerk_rps3) {
    snippet += "jerk_rps3 = " + FormatTomlFloat(desired.jerk_rps3) + "\n";
  }
  if (desired.motion_magic_expo_kv != saved.motion_magic_expo_kv) {
    snippet += "motion_magic_expo_kv = " +
               FormatTomlFloat(desired.motion_magic_expo_kv) + "\n";
  }
  if (desired.motion_magic_expo_ka != saved.motion_magic_expo_ka) {
    snippet += "motion_magic_expo_ka = " +
               FormatTomlFloat(desired.motion_magic_expo_ka) + "\n";
  }
  for (const std::uint8_t s : slots) {
    snippet += "slot" + std::to_string(s) + " = " +
               FormatInlineSlotTable(desired.slots[s], false) + "\n";
  }

  out.ok = true;
  out.status = kHttpOk;
  out.target_file = target_file;
  out.toml_patch = std::move(snippet);
  return out;
}

TomlPatchResult BuildParamPatchPreview(const std::string& config_path,
                                       std::string_view subsystem,
                                       std::string_view key, double value) {
  TomlPatchResult out;
  if (IsForbiddenTuningParamKey(key)) {
    out.status = kHttpForbidden;
    out.error = "refused to patch protected key '" + std::string{key} + "'";
    return out;
  }
  if (!std::isfinite(value)) {
    out.status = kHttpBadRequest;
    out.error = "parameter value must be finite";
    return out;
  }
  const auto located = LocateParamTomlFile(config_path, subsystem, key);
  const bool subsystem_file = located ? located->subsystem_file : false;
  const std::string target_file = located ? located->path : config_path;
  const auto parts = ParseDottedPath(key);
  if (!parts || parts->empty()) {
    out.status = kHttpBadRequest;
    out.error = "invalid parameter key";
    return out;
  }
  std::vector<std::string> header;
  if (subsystem_file) {
    if (parts->size() == 1) {
      header = {"subsystem"};
    } else {
      header.assign(parts->begin(), parts->end() - 1);
    }
  } else {
    header = {"subsystems", std::string{subsystem}};
    header.insert(header.end(), parts->begin(), parts->end() - 1);
  }
  out.ok = true;
  out.status = kHttpOk;
  out.target_file = target_file;
  out.toml_patch = FormatHeader(header) + "\n" + parts->back() + " = " +
                   FormatTomlFloat(value) + "\n";
  return out;
}

}  // namespace studio
