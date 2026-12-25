#include "frc/autonomous/params.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "frc/autonomous/field_mirror.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"

namespace frc::autonomous {
namespace {

bool ContainsDottedKey(const toml::table& table,
                       std::string_view dotted_key) noexcept {
  const toml::table* current = &table;
  while (!dotted_key.empty()) {
    const std::size_t dot = dotted_key.find('.');
    const std::string_view segment = dotted_key.substr(0, dot);
    if (segment.empty()) return false;
    const toml::node* child = current->get(segment);
    if (child == nullptr) return false;
    if (dot == std::string_view::npos) return true;
    current = child->as_table();
    if (current == nullptr) return false;
    dotted_key.remove_prefix(dot + 1);
  }
  return false;
}

std::string RoutineKey(std::string_view routine_name, std::string_view key) {
  return "routine." + std::string{routine_name} + "." + std::string{key};
}

}  // namespace

[[noreturn]] void BadParameter(const talos::Node& node, std::string_view key,
                               std::string_view problem) {
  const std::string name{node.name()};
  throw std::invalid_argument(name + ": parameter '" + std::string{key} + "' " +
                              std::string{problem} + " in [subsystems." + name +
                              "]");
}

double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    BadParameter(node, key, "must be finite");
  }
  return value;
}

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    BadParameter(node, key, "must be finite and positive");
  }
  return value;
}

double PositiveFieldDimension(const talos::Node& node, std::string_view key,
                              double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0 || !std::isfinite(2.0 * value)) {
    BadParameter(node, key, "must be finite and positive");
  }
  return value;
}

int PositiveIntParam(const talos::Node& node, std::string_view key,
                     int fallback) {
  const int value = node.param<int>(key, fallback);
  if (value <= 0) {
    BadParameter(node, key, "must be positive");
  }
  return value;
}

void CheckUsableBox(const talos::Node& node, std::string_view key, double value,
                    double span_m) {
  if (!FieldMirror::IsUsableCoordinate(value, span_m)) {
    const double limit_m = FieldMirror::kUsableHalfSpans * span_m;
    BadParameter(
        node, key,
        std::format("(= {:g}) must be within usable-pose box [{:g}, {:g}]",
                    value, -limit_m, limit_m));
  }
}

double RoutineParam(const talos::Node& node, std::string_view routine_name,
                    std::string_view key, double fallback, bool positive) {
  const double common = positive ? PositiveParam(node, key, fallback)
                                 : FiniteParam(node, key, fallback);
  const std::string routine_key = RoutineKey(routine_name, key);
  return positive ? PositiveParam(node, routine_key, common)
                  : FiniteParam(node, routine_key, common);
}

int RoutinePositiveIntParam(const talos::Node& node,
                            std::string_view routine_name, std::string_view key,
                            int fallback) {
  const int common = PositiveIntParam(node, key, fallback);
  const std::string routine_key = RoutineKey(routine_name, key);
  return PositiveIntParam(node, routine_key, common);
}

double RoutineUsableCoordinate(const talos::Node& node,
                               std::string_view routine_name,
                               std::string_view key, double fallback,
                               double span_m) {
  const double common = node.param<double>(key, fallback);
  CheckUsableBox(node, key, common, span_m);
  const std::string routine_key = RoutineKey(routine_name, key);
  const double value = node.param<double>(routine_key, common);
  CheckUsableBox(node, routine_key, value, span_m);
  return value;
}

bool HasSubsystemParam(const talos::config::RobotConfig& config,
                       std::string_view subsystem, std::string_view key) {
  const toml::table* sub =
      talos::config::GetSubsystemTable(config, std::string{subsystem});
  if (sub == nullptr) return false;
  return ContainsDottedKey(*sub, key);
}

bool HasRoutineParam(const talos::config::RobotConfig& config,
                     std::string_view subsystem, std::string_view routine_name,
                     std::string_view key) {
  const toml::table* sub =
      talos::config::GetSubsystemTable(config, std::string{subsystem});
  if (sub == nullptr) return false;
  const toml::table* routine_tbl = (*sub)["routine"].as_table();
  if (routine_tbl == nullptr) return false;
  const toml::table* rtable = (*routine_tbl)[routine_name].as_table();
  if (rtable == nullptr) return false;
  return ContainsDottedKey(*rtable, key);
}

std::optional<double> FindSubsystemMotorMaxVelocityRps(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view motor_name, std::string_view node_name) {
  const std::string sub_str{subsystem};
  const auto* devices = config.GetDevices(sub_str);
  if (talos::config::GetSubsystemTable(config, sub_str) == nullptr &&
      devices == nullptr) {
    return std::nullopt;
  }
  if (devices != nullptr) {
    for (const auto& motor : config.hardware.motors) {
      if (motor.name != motor_name) continue;
      if (std::ranges::find(devices->motors, motor.id) !=
          devices->motors.end()) {
        if (!std::isfinite(motor.max_velocity_rps) ||
            motor.max_velocity_rps <= 0.0) {
          throw std::invalid_argument(
              std::string{node_name} + ": [subsystems." + sub_str + ".motors." +
              std::string{motor_name} +
              "] max_velocity_rps must be finite and positive");
        }
        return motor.max_velocity_rps;
      }
    }
  }
  throw std::invalid_argument(std::string{node_name} + ": [subsystems." +
                              sub_str + "] is configured without motor '" +
                              std::string{motor_name} +
                              "' (required to bound motor velocity)");
}

double LoadBoundedRoutineVelocity(const talos::Node& node,
                                  std::string_view routine_name,
                                  std::string_view key, double fallback,
                                  std::optional<double> max_rps,
                                  bool explicit_common, bool explicit_routine,
                                  std::string_view limit_label,
                                  bool* out_clamped_default) {
  if (max_rps && (!std::isfinite(*max_rps) || *max_rps < 0.0)) {
    BadParameter(node, key, "motor limit must be finite and non-negative");
  }
  const double common_value = FiniteParam(node, key, fallback);
  if (max_rps && explicit_common && std::abs(common_value) > *max_rps) {
    BadParameter(node, key,
                 std::format("(= {:g}) exceeds {} ({:g})", common_value,
                             limit_label, *max_rps));
  }
  const std::string routine_key = RoutineKey(routine_name, key);
  const double raw_value = FiniteParam(node, routine_key, common_value);
  if (max_rps && explicit_routine && std::abs(raw_value) > *max_rps) {
    BadParameter(node, routine_key,
                 std::format("(= {:g}) exceeds {} ({:g})", raw_value,
                             limit_label, *max_rps));
  }
  const double clamped =
      max_rps ? std::clamp(raw_value, -*max_rps, *max_rps) : raw_value;
  if (out_clamped_default != nullptr) {
    *out_clamped_default = max_rps.has_value() && !explicit_common &&
                           !explicit_routine && std::abs(raw_value) > *max_rps;
  }
  return clamped;
}

double LoadBoundedRoutineVelocity(const talos::Node& node,
                                  const talos::config::RobotConfig& config,
                                  std::string_view routine_name,
                                  std::string_view key, double fallback,
                                  std::optional<double> max_rps,
                                  std::string_view limit_label,
                                  bool* out_clamped_default) {
  const bool explicit_common = HasSubsystemParam(config, node.name(), key);
  const bool explicit_routine =
      HasRoutineParam(config, node.name(), routine_name, key);
  return LoadBoundedRoutineVelocity(node, routine_name, key, fallback, max_rps,
                                    explicit_common, explicit_routine,
                                    limit_label, out_clamped_default);
}

}  // namespace frc::autonomous
