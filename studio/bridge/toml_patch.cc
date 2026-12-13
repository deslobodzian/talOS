#include "studio/bridge/toml_patch.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/http/toml_editor.h"
#include "studio/http/toml_text_util.h"
#include "talOS/configuration/config_parser.h"

namespace studio {
namespace {

using studio::http::FindTomlKeyInSection;
using studio::http::FindTomlRootSection;
using studio::http::FindTomlSection;
using studio::http::FormatTomlTableHeader;
using studio::http::ParseTomlAssignment;
using studio::http::ParseTomlDottedPath;
using studio::http::TomlSectionRange;
using studio::http::UpsertTomlValueInSection;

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
    const std::string lower = studio::http::AsciiLowerCopy(seg);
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
  return studio::http::FormatTomlFloat(value);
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
  std::vector<std::string> lines =
      studio::http::SplitLines(original_toml, &trailing_nl);

  TomlSectionRange motor_sec = FindTomlSection(lines, motor_header);
  if (!motor_sec.found) {
    result.status = kHttpNotFound;
    result.error = "motor section " + FormatTomlTableHeader(motor_header) +
                   " not found in target TOML";
    return result;
  }

  const talos::hardware::Gains& gains = desired.slots[slot];
  std::string snippet = FormatTomlTableHeader(motor_header) + "\n";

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
    UpsertTomlValueInSection(lines, motor_sec, f.key, formatted,
                             /*insert_if_missing=*/true);
    snippet += std::string{f.key} + " = " + formatted + "\n";
  }

  // 2. Patch slot<N>: dedicated subtable > inline table > insert inline table.
  TomlSectionRange slot_sec = FindTomlSection(lines, slot_header);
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
      UpsertTomlValueInSection(lines, slot_sec, f.key,
                               FormatTomlFloat(f.desired_val), insert);
    }
    const bool has_gravity_line =
        FindTomlKeyInSection(lines, slot_sec, "gravity_type").has_value();
    if (has_gravity_line ||
        gains.gravity_type == talos::hardware::GravityType::kArmCosine) {
      UpsertTomlValueInSection(
          lines, slot_sec, "gravity_type",
          "\"" + std::string{TomlGravityTypeName(gains.gravity_type)} + "\"",
          /*insert_if_missing=*/true);
    }
    snippet += slot_key + " = " + FormatInlineSlotTable(gains, false) + "\n";
  } else {
    bool had_gravity = false;
    if (const auto slot_line =
            FindTomlKeyInSection(lines, motor_sec, slot_key)) {
      if (const auto a = ParseTomlAssignment(lines[*slot_line])) {
        had_gravity = a->rhs_raw.find("gravity_type") != std::string_view::npos;
      }
    }
    const std::string inline_val = FormatInlineSlotTable(gains, had_gravity);
    UpsertTomlValueInSection(lines, motor_sec, slot_key, inline_val,
                             /*insert_if_missing=*/true);
    snippet += slot_key + " = " + inline_val + "\n";
  }

  result.ok = true;
  result.status = kHttpOk;
  result.patched_content = studio::http::JoinLines(lines, trailing_nl);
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
  const auto key_parts = ParseTomlDottedPath(key);
  if (!key_parts || key_parts->empty()) {
    result.status = kHttpBadRequest;
    result.error = "invalid parameter key";
    return result;
  }

  bool trailing_nl = true;
  std::vector<std::string> lines =
      studio::http::SplitLines(original_toml, &trailing_nl);
  const std::string formatted = FormatTomlFloat(value);
  const std::string leaf = key_parts->back();
  const std::vector<std::string> prefix(key_parts->begin(),
                                        key_parts->end() - 1);

  std::vector<std::string> target_header;
  bool updated = false;
  if (subsystem_file) {
    if (prefix.empty()) {
      TomlSectionRange sub_sec = FindTomlSection(lines, "[subsystem]");
      if (sub_sec.found &&
          UpsertTomlValueInSection(lines, sub_sec, leaf, formatted, false)) {
        target_header = {"subsystem"};
        updated = true;
      }
      if (!updated) {
        TomlSectionRange root_sec = FindTomlRootSection(lines);
        if (UpsertTomlValueInSection(lines, root_sec, leaf, formatted, false)) {
          updated = true;
        }
      }
    } else {
      TomlSectionRange nested = FindTomlSection(lines, prefix);
      if (nested.found &&
          UpsertTomlValueInSection(lines, nested, leaf, formatted, false)) {
        target_header = prefix;
        updated = true;
      }
      if (!updated) {
        std::vector<std::string> sub_nested = {"subsystem"};
        sub_nested.insert(sub_nested.end(), prefix.begin(), prefix.end());
        TomlSectionRange sub_nested_sec = FindTomlSection(lines, sub_nested);
        if (sub_nested_sec.found &&
            UpsertTomlValueInSection(lines, sub_nested_sec, leaf, formatted,
                                     false)) {
          target_header = sub_nested;
          updated = true;
        }
      }
      if (!updated) {
        TomlSectionRange sub_sec = FindTomlSection(lines, "[subsystem]");
        if (sub_sec.found &&
            UpsertTomlValueInSection(lines, sub_sec, *key_parts, formatted,
                                     false)) {
          target_header = {"subsystem"};
          updated = true;
        }
      }
    }
  } else {
    std::vector<std::string> base_header = {"subsystems",
                                            std::string{subsystem}};
    if (prefix.empty()) {
      TomlSectionRange sub_sec = FindTomlSection(lines, base_header);
      if (sub_sec.found &&
          UpsertTomlValueInSection(lines, sub_sec, leaf, formatted, false)) {
        target_header = base_header;
        updated = true;
      }
    } else {
      std::vector<std::string> full_header = base_header;
      full_header.insert(full_header.end(), prefix.begin(), prefix.end());
      TomlSectionRange nested = FindTomlSection(lines, full_header);
      if (nested.found &&
          UpsertTomlValueInSection(lines, nested, leaf, formatted, false)) {
        target_header = full_header;
        updated = true;
      }
      if (!updated) {
        TomlSectionRange sub_sec = FindTomlSection(lines, base_header);
        if (sub_sec.found &&
            UpsertTomlValueInSection(lines, sub_sec, *key_parts, formatted,
                                     false)) {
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
    snippet += FormatTomlTableHeader(target_header) + "\n";
  }
  const std::string snippet_key =
      (target_header.size() == 1 && target_header[0] == "subsystem" &&
       !prefix.empty())
          ? std::string{key}
          : leaf;
  snippet += snippet_key + " = " + formatted + "\n";

  result.ok = true;
  result.status = kHttpOk;
  result.patched_content = studio::http::JoinLines(lines, trailing_nl);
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
  std::string snippet = FormatTomlTableHeader(motor_header) + "\n";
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
  const auto parts = ParseTomlDottedPath(key);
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
  out.toml_patch = FormatTomlTableHeader(header) + "\n" + parts->back() +
                   " = " + FormatTomlFloat(value) + "\n";
  return out;
}

}  // namespace studio
