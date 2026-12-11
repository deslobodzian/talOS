#pragma once

// Package-private interfaces shared across the translation units of
// //talOS/configuration. Not part of the public API (config_parser.h).

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/config.h"

namespace talos::config::internal {

using DataFileCallback =
    std::function<void(const std::string&, const std::string&)>;

using DeviceConfig =
    std::variant<hardware::MotorConfig, hardware::SensorConfig,
                 hardware::DigitalInputConfig, hardware::DigitalOutputConfig,
                 hardware::AnalogInputConfig, hardware::EncoderConfig,
                 hardware::PwmConfig, hardware::LedConfig>;

struct RawDevice {
  std::string subsystem;
  std::string name;
  DeviceConfig config;
  std::string feedback_sensor;  // Motors with CANcoder feedback only.
  std::string follow_motor;
};

// Configured motors indexed by name -> master motor name (empty when the motor
// is not a follower). String views borrow from the sorted RawDevice vector.
using MotorMasters = std::unordered_map<std::string_view, std::string_view>;

// The files that set [simulation.mujoco], its robot model (robot_model with its
// robot_model_files), its field model (field_model with its
// field_model_files), and its vision layout ([simulation.mujoco.vision]), for
// the checks that run once the include is merged (empty: not set).
struct MujocoSources {
  std::string table;
  std::string robot_model;
  std::string field_model;
  std::string vision_table;
  std::string vision_field_layout;
};

// Reads an optional typed field; a present field of the wrong type (or an
// integer that does not fit T) is an error, never silently defaulted.
template <typename T>
T Read(const toml::table& tbl, std::string_view key, T def) {
  auto node = tbl[key];
  if (!node) return def;
  const std::string field = "field '" + std::string(key) + "'";
  if constexpr (std::is_same_v<T, bool>) {
    if (auto v = node.value_exact<bool>()) return *v;
    throw std::invalid_argument(field + " must be a boolean");
  } else if constexpr (std::is_integral_v<T>) {
    if (auto v = node.value_exact<int64_t>(); v && std::in_range<T>(*v)) {
      return static_cast<T>(*v);
    }
    throw std::invalid_argument(field + " must be an integer in range");
  } else if constexpr (std::is_floating_point_v<T>) {
    if (auto v = node.value<double>(); v && std::isfinite(*v)) {
      return static_cast<T>(*v);
    }
    throw std::invalid_argument(field + " must be a finite number");
  } else {
    if (auto v = node.value<std::string_view>()) return std::string(*v);
    throw std::invalid_argument(field + " must be a string");
  }
}

template <typename T>
T ReadRequired(const toml::table& tbl, const char* key,
               const std::string& device) {
  if (!tbl.contains(key)) {
    throw std::invalid_argument(std::string("missing '") + key + "' for " +
                                device);
  }
  return Read<T>(tbl, key, T{});
}

// Primitives, structural checks, and shared file validators
// (parse_primitives.cc).
void CheckAllowedKeys(const toml::table& tbl, std::string_view context,
                      std::initializer_list<std::string_view> allowed);
std::string ReadNonEmpty(const toml::table& tbl, const char* key,
                         std::string def, std::string_view table_name);
std::string ReadNonEmptyString(const toml::table& tbl, const char* key,
                               std::string_view context);
double ReadFinite(const toml::table& tbl, const char* key,
                  std::string_view context);
std::optional<double> ReadOptionalFinite(const toml::table& tbl,
                                         const char* key,
                                         std::string_view context);
double ReadPositive(const toml::table& tbl, const char* key,
                    std::string_view context,
                    std::optional<double> def = std::nullopt);
std::optional<double> ReadOptionalPositive(const toml::table& tbl,
                                           const char* key,
                                           std::string_view context);
double ReadNonNegative(const toml::table& tbl, const char* key, double def,
                       std::string_view context);
double ReadInRange(const toml::table& tbl, const char* key, double min_value,
                   double max_value, bool min_inclusive, bool max_inclusive,
                   double def, std::string_view context,
                   std::string_view range_desc);
std::int64_t ReadBoundedInt(const toml::table& tbl, const char* key,
                            std::int64_t min_value, std::int64_t max_value,
                            std::string_view field_label);
std::int64_t ReadPositiveInt(const toml::table& tbl, const char* key,
                             std::int64_t def, std::string_view table_name);
std::optional<std::uint64_t> ReadNonNegativeSeed(const toml::table& tbl,
                                                 std::string_view field_label);
const toml::table* OptionalTable(const toml::table& parent,
                                 std::string_view key, std::string_view label);
const toml::array* OptionalArray(const toml::table& parent,
                                 std::string_view key,
                                 std::string_view error_message);
void ClaimSimMotor(const MotorMasters& motor_masters,
                   std::unordered_set<std::string>& seen_motors,
                   const std::string& name, std::string_view role,
                   std::string_view kind, std::string_view entry_where);
std::string ResolveRelativePath(const std::filesystem::path& base,
                                std::string_view rel_path,
                                bool normalize = true);
bool IsIpv4Address(std::string_view address);
void CheckNoNulByte(std::string_view path, const std::string& context);
void RequireRegularFile(const std::string& context, const std::string& path);
void CheckSubsystemKeys(const toml::table& tbl, const std::string& where);
void CheckDocumentStructure(const toml::table& tbl,
                            const std::string& where = {});
std::vector<std::pair<std::string, std::string>> ReadTrajectories(
    const toml::table& holder, const std::string& where);
void RequireTrajectoryFile(const std::string& where, const std::string& name,
                           const std::string& path);
void RequireStudioDashboard(const std::string& where, const std::string& path);

// Hardware device parsing, cross-device resolution, and validation
// (parse_hardware.cc).
void CollectSubsystemDevices(const toml::table& sub_tbl,
                             const std::string& sub_name,
                             std::vector<RawDevice>& out);
MotorMasters ResolveHardwareDevices(std::vector<RawDevice>& raw_devices,
                                    const toml::table& subsystems_tbl);
void FinalizeHardwareConfig(const std::vector<RawDevice>& raw_devices,
                            bool validate_hardware, RobotConfig& result);

// [robot], [studio], and [subsystems] sections, targets, and teleop
// (parse_subsystems.cc).
void ParseRobotSection(const toml::table& root, RobotConfig& result);
void ParseStudioSection(const toml::table& root, RobotConfig& result);
void ParseSubsystemsSection(const toml::table& subsystems_tbl,
                            RobotConfig& result,
                            std::vector<RawDevice>& raw_devices);

// [field], [simulation.start_pose], and [simulation.mujoco]
// (parse_field_mujoco.cc).
bool CheckSimulationStartPose(const toml::table& document,
                              const std::string& where);
std::optional<FieldConfig> CheckField(const toml::table& document,
                                      const std::string& where);
void CheckStartPoseOnFloor(const toml::table& tbl, const std::string& where);
void RebaseSimulationMujoco(toml::table& document, const std::string& file,
                            MujocoSources& sources);
void RequireSimulationMujoco(const toml::table& tbl,
                             const MujocoSources& sources,
                             const DataFileCallback& data);
std::optional<SimulationStartPose> ParseSimulationStartPose(
    const toml::table& root);
std::optional<SimulationMujocoConfig> ParseSimulationMujoco(
    const toml::table& sim, bool paths_resolved);

// [simulation] physics configuration (parse_simulation.cc).
void ParseSimulationSection(const toml::table& root, bool paths_resolved,
                            const MotorMasters& motor_masters,
                            SimulationConfig& out);

}  // namespace talos::config::internal
