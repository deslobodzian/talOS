#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"
#include "talOS/configuration/xbox_symbols.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/introspection/names.h"

namespace talos::config::internal {

namespace {

constexpr int64_t kMaxUdpPort = 65535;
constexpr int64_t kMaxStudioClients = 64;
constexpr int64_t kFullCircleDeg = 360;
constexpr int64_t kCompassStepDeg = 45;
constexpr std::size_t kDoubleBufferBytes = 32;

uint16_t ReadPort(const toml::table& tbl, const char* key, uint16_t def,
                  std::string_view table_name) {
  if (!tbl.contains(key)) return def;
  const auto v = tbl[key].value_exact<int64_t>();
  if (!v || *v < 1 || *v > kMaxUdpPort) {
    throw std::invalid_argument(std::string(table_name) + " field '" + key +
                                "' must be a port in [1, 65535]");
  }
  return static_cast<uint16_t>(*v);
}

double ReadNumberField(const toml::table& tbl, const char* key,
                       const std::string& field_label) {
  const auto& node = tbl[key];
  if (!node.is_floating_point() && !node.is_integer()) {
    throw std::invalid_argument(field_label + " must be a number");
  }
  return node.is_floating_point()
             ? node.as_floating_point()->get()
             : static_cast<double>(node.as_integer()->get());
}

int ReadTeleopButton(const toml::table& tbl, const char* key,
                     const std::string& field_label) {
  if (const auto* text = tbl[key].as_string()) {
    if (const auto id = ParseXboxButtonName(text->get())) {
      return *id;
    }
    throw std::invalid_argument(
        field_label + ": unknown Xbox button '" + text->get() +
        "' (valid: " + std::string{kXboxButtonNamesList} + ")");
  }
  const auto max_btn = static_cast<int64_t>(driver_station::kMaxButtons);
  return static_cast<int>(ReadBoundedInt(tbl, key, 1, max_btn, field_label));
}

int ReadTeleopAxis(const toml::table& tbl, const char* key,
                   const std::string& field_label) {
  if (const auto* text = tbl[key].as_string()) {
    if (const auto index = ParseXboxAxisName(text->get())) {
      return *index;
    }
    throw std::invalid_argument(
        field_label + ": unknown Xbox axis '" + text->get() +
        "' (valid: " + std::string{kXboxAxisNamesList} + ")");
  }
  const auto max_axis = static_cast<int64_t>(driver_station::kMaxAxes - 1);
  return static_cast<int>(ReadBoundedInt(tbl, key, 0, max_axis, field_label));
}

// Applies a [targets] table over `policy`: each listed mode is replaced. Keys
// are the Driver Station modes; values are arrays of source names, which are
// topic segments (talOS/NAMING.md) because they end a lane's topic.
void ApplyTargetPolicy(const toml::table& tbl, TargetPolicy& policy,
                       const std::string& where) {
  for (auto&& [key, value] : tbl) {
    const std::string mode{key.str()};
    std::vector<std::string>* lanes = mode == "teleop" ? &policy.teleop
                                      : mode == "autonomous"
                                          ? &policy.autonomous
                                      : mode == "test" ? &policy.test
                                                       : nullptr;
    if (lanes == nullptr) {
      throw std::invalid_argument(where + ": unknown mode '" + mode +
                                  "' (modes are teleop, autonomous, test)");
    }
    const auto* sources = value.as_array();
    if (sources == nullptr) {
      throw std::invalid_argument(where + "." + mode +
                                  " must be an array of source names");
    }
    std::vector<std::string> parsed;
    for (auto&& item : *sources) {
      const auto source = item.value_exact<std::string>();
      if (!source) {
        throw std::invalid_argument(where + "." + mode +
                                    " must be an array of source names");
      }
      if (auto problem =
              introspect::naming::CheckSegmentName(*source, "target source")) {
        throw std::invalid_argument(where + "." + mode + ": " + *problem);
      }
      if (std::find(parsed.begin(), parsed.end(), *source) != parsed.end()) {
        throw std::invalid_argument(where + "." + mode + " lists '" + *source +
                                    "' twice");
      }
      parsed.push_back(*source);
    }
    *lanes = std::move(parsed);
  }
}

std::vector<std::pair<std::string, TeleopValue>> ParseTeleopAssignments(
    const toml::table& table, const std::string& where) {
  std::vector<std::pair<std::string, TeleopValue>> assignments;
  std::vector<std::string> keys;
  for (auto&& [key, value] : table) keys.emplace_back(key.str());
  std::sort(keys.begin(), keys.end());
  for (const auto& key : keys) {
    if (key.empty()) {
      throw std::invalid_argument(where + " contains an empty field name");
    }
    const auto& value = table[key];
    if (const auto* flag = value.as_boolean()) {
      assignments.emplace_back(key, flag->get());
    } else if (const auto* integer = value.as_integer()) {
      assignments.emplace_back(key, integer->get());
    } else if (const auto* real = value.as_floating_point()) {
      const double v = real->get();
      if (!std::isfinite(v)) {
        throw std::invalid_argument(where + "." + key + " must be finite");
      }
      assignments.emplace_back(key, v);
    } else if (const auto* text = value.as_string()) {
      assignments.emplace_back(key, text->get());
    } else {
      throw std::invalid_argument(where + "." + key + " must be a scalar");
    }
  }
  return assignments;
}

std::vector<TeleopBinding> ParseTeleop(const toml::table& sub_tbl,
                                       const std::string& sub_name) {
  std::vector<TeleopBinding> result;
  const std::string teleop_ctx = "[subsystems." + sub_name + ".teleop]";
  const auto* teleop_tbl = OptionalTable(sub_tbl, "teleop", teleop_ctx);
  if (teleop_tbl == nullptr) return result;
  CheckAllowedKeys(*teleop_tbl, teleop_ctx, {"bindings", "defaults"});
  const auto* bindings = OptionalArray(
      *teleop_tbl, "bindings",
      "[subsystems." + sub_name + ".teleop.bindings] must be an array");
  if (bindings == nullptr) return result;

  for (std::size_t i = 0; i < bindings->size(); ++i) {
    const std::string entry_where = "[subsystems." + sub_name +
                                    "] teleop.bindings[" + std::to_string(i) +
                                    "]";
    const auto* entry = (*bindings)[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(entry_where + " must be a table");
    }
    CheckAllowedKeys(
        *entry, entry_where,
        {"button", "axis", "port", "pov", "pov_index", "on_toggle",
         "while_held", "on_press", "field", "scale", "deadband_frac",
         "threshold", "radio_group", "modifier_button"});
    const bool has_button = entry->contains("button");
    const bool has_axis = entry->contains("axis");
    const bool has_pov = entry->contains("pov");
    if (static_cast<int>(has_button) + static_cast<int>(has_axis) +
            static_cast<int>(has_pov) !=
        1) {
      throw std::invalid_argument(
          entry_where +
          ": binding must specify exactly one of button/axis/pov");
    }
    TeleopBinding b;
    if (entry->contains("pov_index") && !has_pov) {
      throw std::invalid_argument(entry_where + ".pov_index requires 'pov'");
    }
    const bool has_threshold = entry->contains("threshold");
    if (has_threshold && !has_axis) {
      throw std::invalid_argument(entry_where + ".threshold requires 'axis'");
    }
    if (has_pov) {
      const auto angle = (*entry)["pov"].value_exact<int64_t>();
      if (!angle || *angle < 0 || *angle >= kFullCircleDeg ||
          *angle % kCompassStepDeg != 0) {
        throw std::invalid_argument(entry_where +
                                    ".pov must be a compass angle");
      }
      b.pov = static_cast<int>(*angle);
      if (entry->contains("pov_index")) {
        const auto index = (*entry)["pov_index"].value_exact<int64_t>();
        if (!index || *index < 0 ||
            *index >= static_cast<int64_t>(driver_station::kMaxPovs)) {
          throw std::invalid_argument(entry_where + ".pov_index out of range");
        }
        b.pov_index = static_cast<int>(*index);
      }
    }
    if (entry->contains("port")) {
      b.port = static_cast<int>(ReadBoundedInt(
          *entry, "port", 0,
          static_cast<int64_t>(driver_station::kMaxJoysticks - 1),
          entry_where + ".port"));
    }
    if (has_axis) {
      b.axis = ReadTeleopAxis(*entry, "axis", entry_where + ".axis");
      if (has_threshold) {
        const double t =
            ReadNumberField(*entry, "threshold", entry_where + ".threshold");
        // Negated range check refuses NaN and +/-Inf as well.
        if (!(t >= -1.0 && t <= 1.0) || t == 0.0) {
          throw std::invalid_argument(
              entry_where +
              ".threshold must be finite, non-zero, and in [-1.0, 1.0]");
        }
        b.threshold = t;
      }
    }
    const bool is_digital = has_button || has_pov || has_threshold;
    if (is_digital) {
      for (const char* forbidden : {"field", "scale", "deadband_frac"}) {
        if (entry->contains(forbidden)) {
          throw std::invalid_argument(
              entry_where +
              " button/trigger binding cannot have proportional axis keys");
        }
      }
      if (has_button) {
        b.button = ReadTeleopButton(*entry, "button", entry_where + ".button");
      }
      if (entry->contains("modifier_button")) {
        b.modifier_button = ReadTeleopButton(*entry, "modifier_button",
                                             entry_where + ".modifier_button");
      }
      const bool has_while_held = entry->contains("while_held");
      const bool has_on_toggle = entry->contains("on_toggle");
      const bool has_on_press = entry->contains("on_press");
      if (static_cast<int>(has_while_held) + static_cast<int>(has_on_toggle) +
              static_cast<int>(has_on_press) !=
          1) {
        throw std::invalid_argument(
            entry_where +
            " requires exactly one of while_held/on_toggle/on_press");
      }
      if (entry->contains("radio_group")) {
        if (!has_on_toggle) {
          throw std::invalid_argument(entry_where +
                                      ".radio_group requires 'on_toggle'");
        }
        const auto rg = (*entry)["radio_group"].value_exact<std::string>();
        if (!rg) {
          throw std::invalid_argument(entry_where +
                                      ".radio_group must be a string");
        }
        if (auto problem =
                introspect::naming::CheckSegmentName(*rg, "radio_group")) {
          throw std::invalid_argument(entry_where +
                                      ".radio_group: " + *problem);
        }
        b.radio_group = *rg;
      }
      const std::string action = has_on_toggle  ? "on_toggle"
                                 : has_on_press ? "on_press"
                                                : "while_held";
      auto& assignments = has_on_toggle  ? b.on_toggle
                          : has_on_press ? b.on_press
                                         : b.while_held;
      const auto* wh = (*entry)[action].as_table();
      if (wh == nullptr || wh->empty()) {
        throw std::invalid_argument(entry_where + "." + action +
                                    " must be a non-empty table");
      }
      assignments = ParseTeleopAssignments(*wh, entry_where + "." + action);
    } else {
      for (const char* forbidden : {"while_held", "on_toggle", "on_press",
                                    "radio_group", "modifier_button"}) {
        if (entry->contains(forbidden)) {
          throw std::invalid_argument(
              entry_where +
              " proportional axis binding cannot have digital action keys");
        }
      }
      if (!entry->contains("field")) {
        throw std::invalid_argument(entry_where +
                                    " axis binding missing 'field'");
      }
      const auto f = (*entry)["field"].value<std::string_view>();
      if (!f || f->empty()) {
        throw std::invalid_argument(entry_where +
                                    ".field must be a non-empty string");
      }
      b.field = std::string(*f);
      if (!entry->contains("scale")) {
        throw std::invalid_argument(entry_where +
                                    " axis binding missing 'scale'");
      }
      b.scale = ReadNumberField(*entry, "scale", entry_where + ".scale");
      if (!std::isfinite(b.scale)) {
        throw std::invalid_argument(entry_where + ".scale must be finite");
      }
      if (entry->contains("deadband_frac")) {
        const double d = ReadNumberField(*entry, "deadband_frac",
                                         entry_where + ".deadband_frac");
        // Negated, so NaN is refused too.
        if (!(d >= kTeleopMinDeadbandFrac && d < 1.0)) {
          // Shortest round-trip text, so a refused value never prints as an
          // accepted one (0.0499999999 is not "0.05").
          const auto text = [](double value) {
            std::array<char, kDoubleBufferBytes> buffer{};
            const auto conv = std::to_chars(
                buffer.data(), buffer.data() + buffer.size(), value);
            return std::string(buffer.data(), conv.ptr);
          };
          throw std::invalid_argument(
              entry_where + ".deadband_frac = " + text(d) + " must be in [" +
              text(kTeleopMinDeadbandFrac) +
              ", 1): the axis counts as neutral for arming only inside its "
              "deadband, which is at least " +
              text(kTeleopMinDeadbandFrac) + " of full stick");
        }
        b.deadband_frac = d;
      }
    }
    result.push_back(std::move(b));
  }
  return result;
}

}  // namespace

void ParseRobotSection(const toml::table& root, RobotConfig& result) {
  const auto* robot = OptionalTable(root, "robot", "[robot]");
  if (robot == nullptr) return;

  auto& hw = result.hardware;
  CheckAllowedKeys(
      *robot, "[robot]",
      {"name", "period_us", "command_timeout_us", "status_hz", "commissioned",
       "require_target_coverage", "simulation_only", "controller_address",
       "local_address", "controller_port", "local_port", "log_keep_sessions",
       "log_max_bytes", "max_restarts", "hardware_node", "sim_gateway",
       "targets"});
  for (const char* key : {"name", "hardware_node", "sim_gateway"}) {
    if (robot->contains(key)) {
      ReadNonEmpty(*robot, key, "", "[robot]");
    }
  }
  if (robot->contains("max_restarts")) {
    const auto max_restarts = (*robot)["max_restarts"].value_exact<int64_t>();
    if (!max_restarts || *max_restarts < 1 ||
        *max_restarts > std::numeric_limits<int>::max()) {
      throw std::invalid_argument(
          "[robot] max_restarts must be an integer >= 1 (only --max-restarts "
          "0 disables restarts)");
    }
  }
  hw.period_us = Read(*robot, "period_us", hw.period_us);
  if (hw.period_us == 0) {
    throw std::invalid_argument(
        "[robot] field 'period_us' must be a positive integer");
  }
  hw.command_timeout_us =
      Read(*robot, "command_timeout_us", hw.command_timeout_us);
  if (hw.command_timeout_us == 0) {
    throw std::invalid_argument(
        "[robot] field 'command_timeout_us' must be a positive integer");
  }
  hw.status_hz = ReadPositive(*robot, "status_hz", "[robot]", hw.status_hz);
  hw.commissioned = Read(*robot, "commissioned", hw.commissioned);
  // A commissioned robot drives hardware, so a mode its policy lists with
  // no producer would lose that mode on the field: it requires coverage,
  // and refuses a config that turns it off.
  if (hw.commissioned && robot->contains("require_target_coverage") &&
      !Read(*robot, "require_target_coverage", true)) {
    throw std::invalid_argument(
        "[robot] commissioned = true requires target coverage, but "
        "require_target_coverage = false; remove the key or set it to "
        "true, and give each subsystem's modes a producer or empty them "
        "in its [targets]");
  }
  result.require_target_coverage =
      Read(*robot, "require_target_coverage", hw.commissioned);
  result.simulation_only =
      Read(*robot, "simulation_only", result.simulation_only);
  result.controller_address = ReadNonEmpty(
      *robot, "controller_address", result.controller_address, "[robot]");
  if (!IsIpv4Address(result.controller_address)) {
    throw std::invalid_argument(
        "[robot] field 'controller_address' must be an IPv4 address such "
        "as \"10.56.87.2\", not '" +
        result.controller_address + "': the bridge resolves no hostname");
  }
  if (robot->contains("local_address")) {
    result.local_address = ReadNonEmpty(*robot, "local_address", "", "[robot]");
    if (!IsIpv4Address(result.local_address)) {
      throw std::invalid_argument(
          "[robot] field 'local_address' must be an IPv4 address such as "
          "\"10.56.87.5\", not '" +
          result.local_address + "'");
    }
  }
  result.controller_port =
      ReadPort(*robot, "controller_port", result.controller_port, "[robot]");
  result.local_port =
      ReadPort(*robot, "local_port", result.local_port, "[robot]");
  result.log_keep_sessions = ReadPositiveInt(
      *robot, "log_keep_sessions", result.log_keep_sessions, "[robot]");
  result.log_max_bytes =
      ReadPositiveInt(*robot, "log_max_bytes", result.log_max_bytes, "[robot]");
  if (const auto* targets =
          OptionalTable(*robot, "targets", "[robot.targets]")) {
    ApplyTargetPolicy(*targets, result.targets, "[robot.targets]");
  }
}

void ParseStudioSection(const toml::table& root, RobotConfig& result) {
  const auto* studio = OptionalTable(root, "studio", "[studio]");
  if (studio == nullptr) return;
  CheckAllowedKeys(
      *studio, "[studio]",
      {"bridge", "webroot", "http_port", "topic", "pose_topic", "max_clients",
       "dashboard", "field_glb", "robot_glb", "allow_disabled_writes"});
  auto& s = result.studio;
  s.bridge = ReadNonEmpty(*studio, "bridge", s.bridge, "[studio]");
  s.webroot = ReadNonEmpty(*studio, "webroot", s.webroot, "[studio]");
  s.http_port = ReadPort(*studio, "http_port", s.http_port, "[studio]");
  if (studio->contains("max_clients")) {
    s.max_clients = static_cast<uint16_t>(
        ReadBoundedInt(*studio, "max_clients", 1, kMaxStudioClients,
                       "[studio] field 'max_clients'"));
  }
  if (studio->contains("topic")) {
    s.topic = ReadNonEmpty(*studio, "topic", "", "[studio]");
  }
  if (studio->contains("pose_topic")) {
    s.pose_topic = ReadNonEmpty(*studio, "pose_topic", "", "[studio]");
  }
  if (studio->contains("dashboard")) {
    s.dashboard = ReadNonEmpty(*studio, "dashboard", "", "[studio]");
    RequireStudioDashboard("config", s.dashboard);
  }
  if (studio->contains("field_glb")) {
    s.field_glb = ReadNonEmpty(*studio, "field_glb", "", "[studio]");
    CheckNoNulByte(s.field_glb, "[studio] field 'field_glb'");
  }
  if (studio->contains("robot_glb")) {
    s.robot_glb = ReadNonEmpty(*studio, "robot_glb", "", "[studio]");
    CheckNoNulByte(s.robot_glb, "[studio] field 'robot_glb'");
  }
  if (studio->contains("allow_disabled_writes")) {
    const auto allow = (*studio)["allow_disabled_writes"].value_exact<bool>();
    if (!allow) {
      throw std::invalid_argument(
          "[studio] field 'allow_disabled_writes' must be a boolean");
    }
    s.allow_disabled_writes = *allow;
  }
}

void ParseSubsystemsSection(const toml::table& subsystems_tbl,
                            RobotConfig& result,
                            std::vector<RawDevice>& raw_devices) {
  for (auto&& [sub_key, sub_val] : subsystems_tbl) {
    const std::string sub_name(sub_key.str());
    const std::string sub_where = "[subsystems." + sub_name + "]";
    const auto* sub_tbl = sub_val.as_table();
    if (!sub_tbl) {
      throw std::invalid_argument(sub_where + " must be a table");
    }
    result.subsystems[sub_name].subsystem = sub_name;
    CheckSubsystemKeys(*sub_tbl, sub_where);
    // The launcher starts a subsystem's `node`; a malformed one must not
    // silently leave the subsystem without a process.
    if (sub_tbl->contains("node")) {
      ReadNonEmpty(*sub_tbl, "node", "", sub_where);
    }
    if (sub_tbl->contains("period_us")) {
      ReadPositiveInt(*sub_tbl, "period_us", 0, sub_where);
    }
    // Fail closed: unknown nodes are required for safe robot operation.
    Read<bool>(*sub_tbl, "critical", true);
    TargetPolicy& policy = result.subsystem_targets[sub_name] = result.targets;
    if (const auto* targets = OptionalTable(
            *sub_tbl, "targets", "[subsystems." + sub_name + ".targets]")) {
      ApplyTargetPolicy(*targets, policy,
                        "[subsystems." + sub_name + ".targets]");
    }
    for (auto& [name, path] : ReadTrajectories(*sub_tbl, sub_where)) {
      RequireTrajectoryFile(sub_where, name, path);
      result.trajectories[sub_name].insert_or_assign(name, std::move(path));
    }
    auto bindings = ParseTeleop(*sub_tbl, sub_name);
    if (!bindings.empty()) {
      result.teleop[sub_name] = std::move(bindings);
    }
    if (const auto* teleop = (*sub_tbl)["teleop"].as_table()) {
      const std::string defaults_where = sub_where + " teleop.defaults";
      if (const auto* defaults =
              OptionalTable(*teleop, "defaults", defaults_where)) {
        result.teleop_defaults[sub_name] =
            ParseTeleopAssignments(*defaults, defaults_where);
      }
    }
    CollectSubsystemDevices(*sub_tbl, sub_name, raw_devices);
  }
}

}  // namespace talos::config::internal
