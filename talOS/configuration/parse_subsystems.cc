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
#include "talOS/driver_station/driver_station.h"
#include "talOS/introspection/names.h"

namespace talos::config::internal {

namespace {

int64_t ReadPositive(const toml::table& tbl, const char* key, int64_t def,
                     const char* table_name) {
  if (!tbl.contains(key)) return def;
  const auto v = tbl[key].value_exact<int64_t>();
  if (!v || *v < 1) {
    throw std::invalid_argument(std::string(table_name) + " field '" + key +
                                "' must be a positive integer");
  }
  return *v;
}

uint16_t ReadPort(const toml::table& tbl, const char* key, uint16_t def,
                  const char* table_name) {
  if (!tbl.contains(key)) return def;
  auto v = tbl[key].value_exact<int64_t>();
  if (!v || *v < 1 || *v > 65535) {
    throw std::invalid_argument(std::string(table_name) + " field '" + key +
                                "' must be a port in [1, 65535]");
  }
  return static_cast<uint16_t>(*v);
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
  if (!sub_tbl.contains("teleop")) return result;
  const auto& teleop_node = sub_tbl["teleop"];
  const auto* teleop_tbl = teleop_node.as_table();
  if (teleop_tbl == nullptr) {
    throw std::invalid_argument("[subsystems." + sub_name +
                                ".teleop] must be a table");
  }
  for (auto&& [k, v] : *teleop_tbl) {
    if (k.str() != "bindings" && k.str() != "defaults") {
      throw std::invalid_argument("[subsystems." + sub_name +
                                  ".teleop] unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
  if (!teleop_tbl->contains("bindings")) return result;
  const auto* bindings = (*teleop_tbl)["bindings"].as_array();
  if (bindings == nullptr) {
    throw std::invalid_argument("[subsystems." + sub_name +
                                ".teleop.bindings] must be an array");
  }
  for (std::size_t i = 0; i < bindings->size(); ++i) {
    const std::string entry_where = "[subsystems." + sub_name +
                                    "] teleop.bindings[" + std::to_string(i) +
                                    "]";
    const auto* entry = (*bindings)[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(entry_where + " must be a table");
    }
    static constexpr std::array<std::string_view, 14> kBindingKeys = {
        "button",        "axis",
        "port",          "pov",
        "pov_index",     "on_toggle",
        "while_held",    "on_press",
        "field",         "scale",
        "deadband_frac", "threshold",
        "radio_group",   "modifier_button",
    };
    for (auto&& [k, v] : *entry) {
      const std::string_view ks = k.str();
      if (std::ranges::find(kBindingKeys, ks) == kBindingKeys.end()) {
        throw std::invalid_argument(entry_where + " unknown key '" +
                                    std::string(ks) + "'");
      }
    }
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
      const auto angle = (*entry)["pov"].value<int64_t>();
      if (!(*entry)["pov"].is_integer() || !angle || *angle < 0 ||
          *angle >= 360 || *angle % 45 != 0) {
        throw std::invalid_argument(entry_where +
                                    ".pov must be a compass angle");
      }
      b.pov = static_cast<int>(*angle);
      if (entry->contains("pov_index")) {
        const auto index = (*entry)["pov_index"].value<int64_t>();
        if (!(*entry)["pov_index"].is_integer() || !index || *index < 0 ||
            *index >= static_cast<int64_t>(driver_station::kMaxPovs)) {
          throw std::invalid_argument(entry_where + ".pov_index out of range");
        }
        b.pov_index = static_cast<int>(*index);
      }
    }
    if (entry->contains("port")) {
      const auto& p_node = (*entry)["port"];
      if (!p_node.is_integer()) {
        throw std::invalid_argument(
            entry_where + ".port must be an integer in [0, " +
            std::to_string(driver_station::kMaxJoysticks - 1) + "]");
      }
      const auto p = p_node.value<int64_t>();
      if (!p || *p < 0 ||
          *p >= static_cast<int64_t>(driver_station::kMaxJoysticks)) {
        throw std::invalid_argument(
            entry_where + ".port must be an integer in [0, " +
            std::to_string(driver_station::kMaxJoysticks - 1) + "]");
      }
      b.port = static_cast<int>(*p);
    }
    if (has_axis) {
      const auto& a_node = (*entry)["axis"];
      if (!a_node.is_integer()) {
        throw std::invalid_argument(
            entry_where + ".axis must be an integer in [0, " +
            std::to_string(driver_station::kMaxAxes - 1) + "]");
      }
      const auto a = a_node.value<int64_t>();
      if (!a || *a < 0 ||
          *a >= static_cast<int64_t>(driver_station::kMaxAxes)) {
        throw std::invalid_argument(
            entry_where + ".axis must be an integer in [0, " +
            std::to_string(driver_station::kMaxAxes - 1) + "]");
      }
      b.axis = static_cast<int>(*a);
      if (has_threshold) {
        const auto& th = (*entry)["threshold"];
        if (!th.is_floating_point() && !th.is_integer()) {
          throw std::invalid_argument(entry_where +
                                      ".threshold must be a number");
        }
        const double t = th.is_floating_point()
                             ? th.as_floating_point()->get()
                             : static_cast<double>(th.as_integer()->get());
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
        const auto& b_node = (*entry)["button"];
        if (!b_node.is_integer()) {
          throw std::invalid_argument(
              entry_where + ".button must be an integer in [1, " +
              std::to_string(driver_station::kMaxButtons) + "]");
        }
        const auto btn = b_node.value<int64_t>();
        if (!btn || *btn < 1 ||
            *btn > static_cast<int64_t>(driver_station::kMaxButtons)) {
          throw std::invalid_argument(
              entry_where + ".button must be an integer in [1, " +
              std::to_string(driver_station::kMaxButtons) + "]");
        }
        b.button = static_cast<int>(*btn);
      }
      if (entry->contains("modifier_button")) {
        const auto& m_node = (*entry)["modifier_button"];
        if (!m_node.is_integer()) {
          throw std::invalid_argument(
              entry_where + ".modifier_button must be an integer in [1, " +
              std::to_string(driver_station::kMaxButtons) + "]");
        }
        const auto mod = m_node.value<int64_t>();
        if (!mod || *mod < 1 ||
            *mod > static_cast<int64_t>(driver_station::kMaxButtons)) {
          throw std::invalid_argument(
              entry_where + ".modifier_button must be an integer in [1, " +
              std::to_string(driver_station::kMaxButtons) + "]");
        }
        b.modifier_button = static_cast<int>(*mod);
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
      const auto& sc = (*entry)["scale"];
      if (!sc.is_floating_point() && !sc.is_integer()) {
        throw std::invalid_argument(entry_where + ".scale must be a number");
      }
      b.scale = sc.is_floating_point()
                    ? sc.as_floating_point()->get()
                    : static_cast<double>(sc.as_integer()->get());
      if (!std::isfinite(b.scale)) {
        throw std::invalid_argument(entry_where + ".scale must be finite");
      }
      if (entry->contains("deadband_frac")) {
        const auto& df = (*entry)["deadband_frac"];
        if (!df.is_floating_point() && !df.is_integer()) {
          throw std::invalid_argument(entry_where +
                                      ".deadband_frac must be a number");
        }
        const double d = df.as_floating_point()
                             ? df.as_floating_point()->get()
                             : static_cast<double>(df.as_integer()->get());
        // Negated, so NaN is refused too.
        if (!(d >= kTeleopMinDeadbandFrac && d < 1.0)) {
          // Shortest round-trip text, so a refused value never prints as an
          // accepted one (0.0499999999 is not "0.05").
          const auto text = [](double value) {
            std::array<char, 32> buffer{};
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
  if (root.contains("robot") && !root["robot"].is_table()) {
    throw std::invalid_argument("[robot] must be a table");
  }
  const auto* robot = root["robot"].as_table();
  if (robot == nullptr) return;

  auto& hw = result.hardware;
  static constexpr std::array<std::string_view, 17> kRobotKeys = {
      "name",
      "period_us",
      "command_timeout_us",
      "status_hz",
      "commissioned",
      "require_target_coverage",
      "simulation_only",
      "controller_address",
      "local_address",
      "controller_port",
      "local_port",
      "log_keep_sessions",
      "log_max_bytes",
      "max_restarts",
      "hardware_node",
      "sim_gateway",
      "targets",
  };
  for (auto&& [k, v] : *robot) {
    if (std::ranges::find(kRobotKeys, k.str()) == kRobotKeys.end()) {
      throw std::invalid_argument("[robot] unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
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
  hw.status_hz = Read(*robot, "status_hz", hw.status_hz);
  if (!(hw.status_hz > 0.0)) {
    throw std::invalid_argument(
        "[robot] field 'status_hz' must be finite and positive");
  }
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
  result.log_keep_sessions = ReadPositive(*robot, "log_keep_sessions",
                                          result.log_keep_sessions, "[robot]");
  result.log_max_bytes =
      ReadPositive(*robot, "log_max_bytes", result.log_max_bytes, "[robot]");
  if (robot->contains("targets")) {
    const auto* targets = (*robot)["targets"].as_table();
    if (targets == nullptr) {
      throw std::invalid_argument("[robot.targets] must be a table");
    }
    ApplyTargetPolicy(*targets, result.targets, "[robot.targets]");
  }
}

void ParseStudioSection(const toml::table& root, RobotConfig& result) {
  if (!root.contains("studio")) return;
  const auto* studio = root["studio"].as_table();
  if (!studio) {
    throw std::invalid_argument("[studio] must be a table");
  }
  for (auto&& [k, v] : *studio) {
    if (k.str() != "bridge" && k.str() != "webroot" && k.str() != "http_port" &&
        k.str() != "topic" && k.str() != "pose_topic" &&
        k.str() != "max_clients" && k.str() != "dashboard" &&
        k.str() != "field_glb" && k.str() != "allow_disabled_writes") {
      throw std::invalid_argument("[studio] unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
  auto& s = result.studio;
  s.bridge = ReadNonEmpty(*studio, "bridge", s.bridge, "[studio]");
  s.webroot = ReadNonEmpty(*studio, "webroot", s.webroot, "[studio]");
  s.http_port = ReadPort(*studio, "http_port", s.http_port, "[studio]");
  if (studio->contains("max_clients")) {
    const auto clients = (*studio)["max_clients"].value_exact<int64_t>();
    if (!clients || *clients < 1 || *clients > 64) {
      throw std::invalid_argument(
          "[studio] field 'max_clients' must be an integer in [1, 64]");
    }
    s.max_clients = static_cast<uint16_t>(*clients);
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
    const auto* sub_tbl = sub_val.as_table();
    if (!sub_tbl) {
      throw std::invalid_argument("[subsystems." + sub_name +
                                  "] must be a table");
    }
    result.subsystems[sub_name].subsystem = sub_name;
    CheckSubsystemKeys(*sub_tbl, "[subsystems." + sub_name + "]");
    // The launcher starts a subsystem's `node`; a malformed one must not
    // silently leave the subsystem without a process.
    if (sub_tbl->contains("node")) {
      ReadNonEmpty(*sub_tbl, "node", "",
                   ("[subsystems." + sub_name + "]").c_str());
    }
    if (sub_tbl->contains("period_us")) {
      ReadPositive(*sub_tbl, "period_us", 0,
                   ("[subsystems." + sub_name + "]").c_str());
    }
    // Fail closed: unknown nodes are required for safe robot operation.
    Read<bool>(*sub_tbl, "critical", true);
    TargetPolicy& policy = result.subsystem_targets[sub_name] = result.targets;
    if (sub_tbl->contains("targets")) {
      const auto* targets = (*sub_tbl)["targets"].as_table();
      const std::string where = "[subsystems." + sub_name + ".targets]";
      if (targets == nullptr) {
        throw std::invalid_argument(where + " must be a table");
      }
      ApplyTargetPolicy(*targets, policy, where);
    }
    {
      const std::string where = "[subsystems." + sub_name + "]";
      for (auto& [name, path] : ReadTrajectories(*sub_tbl, where)) {
        RequireTrajectoryFile(where, name, path);
        result.trajectories[sub_name].insert_or_assign(name, std::move(path));
      }
    }
    auto bindings = ParseTeleop(*sub_tbl, sub_name);
    if (!bindings.empty()) {
      result.teleop[sub_name] = std::move(bindings);
    }
    if (const auto* teleop = (*sub_tbl)["teleop"].as_table();
        teleop != nullptr && teleop->contains("defaults")) {
      const auto* defaults = (*teleop)["defaults"].as_table();
      const std::string where = "[subsystems." + sub_name + "] teleop.defaults";
      if (defaults == nullptr) {
        throw std::invalid_argument(where + " must be a table");
      }
      result.teleop_defaults[sub_name] =
          ParseTeleopAssignments(*defaults, where);
    }
    CollectSubsystemDevices(*sub_tbl, sub_name, raw_devices);
  }
}

}  // namespace talos::config::internal
