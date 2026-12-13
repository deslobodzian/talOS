#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_set>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"
#include "talOS/introspection/names.h"

namespace talos::config {

namespace {

std::string PrefixWhere(const std::string& where, const std::string& message) {
  return where.empty() ? message : where + ": " + message;
}

void CheckTopLevelKeys(const toml::table& tbl, const std::string& where = {}) {
  for (auto&& [k, v] : tbl) {
    const std::string_view key = k.str();
    if (key == "include") {
      const auto inc = v.value_exact<std::string>();
      if (!inc || inc->empty()) {
        throw std::invalid_argument(PrefixWhere(
            where, "top-level field 'include' must be a non-empty string"));
      }
      internal::CheckNoNulByte(*inc,
                               PrefixWhere(where, "top-level field 'include'"));
    } else if (key == "robot" || key == "studio" || key == "simulation" ||
               key == "field") {
      if (!v.is_table()) {
        throw std::invalid_argument(
            PrefixWhere(where, "[" + std::string(key) + "] must be a table"));
      }
    } else if (key == "subsystems") {
      if (!v.is_table() && !v.is_array()) {
        throw std::invalid_argument(
            PrefixWhere(where, "'subsystems' must be a table or array"));
      }
    } else {
      throw std::invalid_argument(PrefixWhere(
          where, "unknown top-level key '" + std::string(key) + "'"));
    }
  }
}

}  // namespace

namespace internal {

void TableReader::Finish() const {
  for (auto&& [key, value] : tbl_) {
    if (std::ranges::find(visited_, &value) != visited_.end()) continue;
    if (!device_kind_.empty()) {
      std::string message = "unknown " + std::string(device_kind_) + " key '" +
                            std::string(key.str()) + "' for " +
                            std::string(context_);
      if (key.source().path) {
        message += " in " + *key.source().path;
      }
      throw std::invalid_argument(message);
    }
    throw std::invalid_argument(std::string(context_) + " unknown key '" +
                                std::string(key.str()) + "'");
  }
}

std::string ReadNonEmpty(const toml::table& tbl, const char* key,
                         std::string def, std::string_view table_name) {
  std::string v = Read<std::string>(tbl, key, std::move(def));
  if (v.empty()) {
    throw std::invalid_argument(std::string(table_name) + " field '" + key +
                                "' must be a non-empty string");
  }
  return v;
}

std::string ReadNonEmptyString(const toml::table& tbl, const char* key,
                               std::string_view context) {
  std::string v = ReadRequired<std::string>(tbl, key, std::string(context));
  if (v.empty()) {
    throw std::invalid_argument(std::string(context) + " field '" + key +
                                "' must be a non-empty string");
  }
  return v;
}

double ReadFinite(const toml::table& tbl, const char* key,
                  std::string_view context) {
  const double v = ReadRequired<double>(tbl, key, std::string(context));
  if (!std::isfinite(v)) {
    throw std::invalid_argument(std::string(context) + " field '" + key +
                                "' must be finite");
  }
  return v;
}

std::optional<double> ReadOptionalFinite(const toml::table& tbl,
                                         const char* key,
                                         std::string_view context) {
  return tbl.contains(key) ? std::optional{ReadFinite(tbl, key, context)}
                           : std::nullopt;
}

double ReadPositive(const toml::table& tbl, const char* key,
                    std::string_view context, std::optional<double> def) {
  const double v = def ? Read<double>(tbl, key, *def)
                       : ReadRequired<double>(tbl, key, std::string(context));
  if (!std::isfinite(v) || !(v > 0.0)) {
    throw std::invalid_argument(std::string(context) + " field '" + key +
                                "' must be finite and positive");
  }
  return v;
}

std::optional<double> ReadOptionalPositive(const toml::table& tbl,
                                           const char* key,
                                           std::string_view context) {
  if (!tbl.contains(key)) return std::nullopt;
  return ReadPositive(tbl, key, context, 0.0);
}

double ReadNonNegative(const toml::table& tbl, const char* key, double def,
                       std::string_view context) {
  const double v = Read<double>(tbl, key, def);
  if (!std::isfinite(v) || v < 0.0) {
    throw std::invalid_argument(std::string(context) + " field '" + key +
                                "' must be finite and non-negative");
  }
  return v;
}

double ReadInRange(const toml::table& tbl, const char* key, double min_value,
                   double max_value, bool min_inclusive, bool max_inclusive,
                   double def, std::string_view context,
                   std::string_view range_desc) {
  const double v = Read<double>(tbl, key, def);
  const bool above_min = min_inclusive ? (v >= min_value) : (v > min_value);
  const bool below_max = max_inclusive ? (v <= max_value) : (v < max_value);
  if (!std::isfinite(v) || !above_min || !below_max) {
    throw std::invalid_argument(std::string(context) + " field '" + key +
                                "' must be finite and in " +
                                std::string(range_desc));
  }
  return v;
}

std::int64_t ReadBoundedInt(const toml::table& tbl, const char* key,
                            std::int64_t min_value, std::int64_t max_value,
                            std::string_view field_label) {
  const auto v = tbl[key].value_exact<std::int64_t>();
  if (!v || *v < min_value || *v > max_value) {
    throw std::invalid_argument(
        std::string(field_label) + " must be an integer in [" +
        std::to_string(min_value) + ", " + std::to_string(max_value) + "]");
  }
  return *v;
}

std::int64_t ReadPositiveInt(const toml::table& tbl, const char* key,
                             std::int64_t def, std::string_view table_name) {
  if (!tbl.contains(key)) return def;
  const auto v = tbl[key].value_exact<std::int64_t>();
  if (!v || *v < 1) {
    throw std::invalid_argument(std::string(table_name) + " field '" + key +
                                "' must be a positive integer");
  }
  return *v;
}

std::optional<std::uint64_t> ReadNonNegativeSeed(const toml::table& tbl,
                                                 std::string_view field_label) {
  const auto* seed = tbl.get("seed");
  if (seed == nullptr) return std::nullopt;
  const auto value = seed->value_exact<std::int64_t>();
  if (!value || *value < 0) {
    throw std::invalid_argument(
        std::string(field_label) +
        " must be an integer from 0 to 9223372036854775807");
  }
  return static_cast<std::uint64_t>(*value);
}

const toml::table* OptionalTable(const toml::table& parent,
                                 std::string_view key, std::string_view label) {
  if (!parent.contains(key)) return nullptr;
  const auto* tbl = parent[key].as_table();
  if (tbl == nullptr) {
    throw std::invalid_argument(std::string(label) + " must be a table");
  }
  return tbl;
}

const toml::array* OptionalArray(const toml::table& parent,
                                 std::string_view key,
                                 std::string_view error_message) {
  if (!parent.contains(key)) return nullptr;
  const auto* arr = parent[key].as_array();
  if (arr == nullptr) {
    throw std::invalid_argument(std::string(error_message));
  }
  return arr;
}

void ClaimSimMotor(const MotorMasters& motor_masters,
                   std::unordered_set<std::string>& seen_motors,
                   const std::string& name, std::string_view role,
                   std::string_view kind, std::string_view entry_where) {
  const auto motor_it = motor_masters.find(name);
  if (motor_it == motor_masters.end()) {
    throw std::invalid_argument(std::string(entry_where) + ": " +
                                std::string(role) + " '" + name +
                                "' names no configured motor");
  }
  if (!motor_it->second.empty()) {
    const std::string role_label =
        role == "motor" ? "motor" : std::string(role) + " motor";
    throw std::invalid_argument(
        std::string(entry_where) + ": " + role_label + " '" + name +
        "' follows '" + std::string(motor_it->second) + "'; configure the " +
        std::string(kind) + " on its master instead");
  }
  if (!seen_motors.insert(name).second) {
    if (kind == "swerve module") {
      throw std::invalid_argument(std::string(entry_where) + ": motor '" +
                                  name +
                                  "' is already used by another swerve module");
    }
    throw std::invalid_argument(std::string(entry_where) + ": duplicate " +
                                std::string(kind) + " for motor '" + name +
                                "'");
  }
}

std::string ResolveRelativePath(const std::filesystem::path& base,
                                std::string_view rel_path, bool normalize) {
  const std::filesystem::path rel{std::string(rel_path)};
  std::filesystem::path resolved =
      (rel.is_absolute() || base.empty()) ? rel : base / rel;
  if (normalize) resolved = resolved.lexically_normal();
  return resolved.string();
}

// Strict dotted-quad IPv4 literal (four decimal octets in [0, 255] with no
// leading zeros, whitespace, signs, IPv6 syntax, or trailing bytes).
bool IsIpv4Address(std::string_view address) {
  if (address.empty()) return false;
  std::size_t pos = 0;
  for (int octet = 0; octet < 4; ++octet) {
    if (octet > 0) {
      if (pos >= address.size() || address[pos] != '.') return false;
      ++pos;
    }
    const std::size_t start = pos;
    int value = 0;
    while (pos < address.size() && address[pos] >= '0' && address[pos] <= '9') {
      value = value * 10 + (address[pos] - '0');
      if (value > 255) return false;
      ++pos;
    }
    const std::size_t digits = pos - start;
    if (digits == 0 || (digits > 1 && address[start] == '0')) return false;
  }
  return pos == address.size();
}

void CheckNoNulByte(std::string_view path, const std::string& context) {
  if (path.find('\0') != std::string_view::npos) {
    throw std::invalid_argument(context + ": invalid path containing NUL byte");
  }
}

// Checks that `path` has no embedded NUL byte and names an existing regular
// file (avoiding std::filesystem::filesystem_error on ELOOP/ENAMETOOLONG).
void RequireRegularFile(const std::string& context, const std::string& path) {
  if (path.find('\0') != std::string::npos) {
    throw std::invalid_argument(context + ": invalid path containing NUL byte");
  }
  std::error_code ec;
  if (!std::filesystem::is_regular_file(path, ec)) {
    std::string message = context + ": no such file '" + path + "'";
    if (ec) {
      message += " (" + ec.message() + ")";
    }
    throw std::invalid_argument(message);
  }
}

// A subsystem table also carries its node's own parameters (Node::param), so
// a key the framework does not know cannot be refused here (the launcher
// refuses one no node's --describe reports reading). A framework section
// spelled in the singular can: `[subsystems.arm.target]` would otherwise
// leave arm on the default target policy, and `[subsystems.arm.motor.x]`
// would leave the motor unconfigured, both silently, and so would a `remap`
// that is not a table, which the node reads only as one, and a [simulation]
// section, which only the robot config's top level sets and no simulator
// reads from a subsystem. `where` names the table or the file holding it.
void CheckSubsystemKeys(const toml::table& tbl, const std::string& where) {
  for (auto&& [k, v] : tbl) {
    if (std::ranges::find(detail::kRobotConfigSections, k.str()) !=
        std::end(detail::kRobotConfigSections)) {
      throw std::invalid_argument(
          where + ": [" + std::string(k.str()) +
          "] belongs at the top level of the robot config, not in a "
          "subsystem");
    }
    if (k.str() == "remap" && !v.is_table()) {
      throw std::invalid_argument(where +
                                  ": 'remap' must be a table of "
                                  "\"<topic>\" = \"<topic>\"");
    }
    for (const auto& [wrong, right] : detail::kSections) {
      if (k.str() == wrong) {
        throw std::invalid_argument(where + ": unknown key '" +
                                    std::string(wrong) + "'; did you mean '" +
                                    std::string(right) + "'?");
      }
    }
  }
}

// Checks singular structural section types on an individual config document
// before include merging so an overlay cannot silently overwrite a malformed
// scalar in an included base file.
void CheckDocumentStructure(const toml::table& tbl, const std::string& where) {
  CheckTopLevelKeys(tbl, where);
  if (const auto* robot = tbl["robot"].as_table()) {
    (void)OptionalTable(*robot, "targets",
                        PrefixWhere(where, "[robot.targets]"));
  }
  if (const auto* sim = tbl["simulation"].as_table()) {
    for (const char* table_key :
         {"battery", "noise", "chassis", "start_pose", "mujoco"}) {
      (void)OptionalTable(
          *sim, table_key,
          PrefixWhere(where, std::string("[simulation.") + table_key + "]"));
    }
    if (const auto* mujoco = (*sim)["mujoco"].as_table()) {
      (void)OptionalTable(*mujoco, "vision",
                          PrefixWhere(where, "[simulation.mujoco.vision]"));
    }
    for (const char* array_key :
         {"swerve_modules", "hard_stops", "mechanisms"}) {
      (void)OptionalArray(
          *sim, array_key,
          PrefixWhere(where, std::string("[simulation] field '") + array_key +
                                 "' must be an array of tables"));
    }
  }
  if (const auto* subs = tbl["subsystems"].as_table()) {
    for (auto&& [sub_key, sub_val] : *subs) {
      const std::string sub_name(sub_key.str());
      const std::string sub_where =
          where.empty() ? "[subsystems." + sub_name + "]"
                        : where + " [subsystems." + sub_name + "]";
      const auto* sub_tbl = sub_val.as_table();
      if (sub_tbl == nullptr) {
        throw std::invalid_argument(sub_where + " must be a table");
      }
      CheckSubsystemKeys(*sub_tbl, sub_where);
      for (const char* section :
           {"targets", "teleop", "motors", "sensors", "encoders",
            "digital_inputs", "digital_outputs", "analog_inputs", "pwm_outputs",
            "leds"}) {
        (void)OptionalTable(*sub_tbl, section,
                            sub_where + ": '" + section + "'");
      }
    }
  }
}

// The entries of `holder`'s [trajectories] table as (name, path), refusing a
// non-table section, a name that is not a topic segment (talOS/NAMING.md) and
// a value that is not a non-empty string. `where` names the file or table.
std::vector<std::pair<std::string, std::string>> ReadTrajectories(
    const toml::table& holder, const std::string& where) {
  std::vector<std::pair<std::string, std::string>> out;
  if (!holder.contains("trajectories")) return out;
  const auto* section = holder["trajectories"].as_table();
  if (section == nullptr) {
    throw std::invalid_argument(
        where + ": 'trajectories' must be a table of name = \"path\"");
  }
  for (auto&& [key, value] : *section) {
    const std::string name(key.str());
    const std::string field = where + ": trajectories." + name;
    if (auto problem =
            introspect::naming::CheckSegmentName(name, "trajectory name")) {
      throw std::invalid_argument(field + ": " + *problem);
    }
    const auto path = value.value_exact<std::string>();
    if (!path || path->empty()) {
      throw std::invalid_argument(field + " must be a non-empty string path");
    }
    CheckNoNulByte(*path, field);
    out.emplace_back(name, *path);
  }
  return out;
}

// A [trajectories] file must exist; the error names where it was set, the
// key and the path as resolved.
void RequireTrajectoryFile(const std::string& where, const std::string& name,
                           const std::string& path) {
  RequireRegularFile(where + ": trajectories." + name, path);
}

// The dashboard layout file must exist; the error names where it was set,
// the key and the path as resolved.
void RequireStudioDashboard(const std::string& where, const std::string& path) {
  RequireRegularFile(where + ": [studio] dashboard", path);
}

}  // namespace internal

std::filesystem::path RobotConfig::TrajectoryPath(std::string_view subsystem,
                                                  std::string_view name) const {
  const auto sub = trajectories.find(subsystem);
  if (sub != trajectories.end()) {
    if (const auto it = sub->second.find(name); it != sub->second.end()) {
      std::error_code ec;
      const auto abs = std::filesystem::absolute(it->second, ec);
      if (ec) {
        throw std::invalid_argument("[subsystems." + std::string(subsystem) +
                                    "] trajectories." + std::string(name) +
                                    ": invalid path '" + it->second + "' (" +
                                    ec.message() + ")");
      }
      return abs.lexically_normal();
    }
  }
  std::string declared;
  if (sub != trajectories.end()) {
    for (const auto& [known, path] : sub->second) {
      declared += (declared.empty() ? "" : ", ") + known;
    }
  }
  throw std::invalid_argument(
      "[subsystems." + std::string(subsystem) + "] declares no 'trajectories." +
      std::string(name) +
      "' (declared: " + (declared.empty() ? "none" : declared) + ")");
}

namespace detail {

toml::table ParseTomlFile(const std::string& path) {
  if (path.find('\0') != std::string::npos) {
    throw std::invalid_argument("cannot open file: invalid path with NUL byte");
  }
  std::error_code ec;
  if (std::filesystem::is_directory(path, ec)) {
    throw std::invalid_argument("cannot open file: " + path +
                                " (is a directory)");
  }
  std::ifstream f(path);
  if (!f.is_open()) {
    throw std::invalid_argument("cannot open file: " + path);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  try {
    return toml::parse(ss.str(), path);
  } catch (const toml::parse_error& err) {
    throw std::invalid_argument("TOML parse error in " + path + ": " +
                                err.what());
  }
}

void IgnoreDataFile(const std::string& /*path*/, const std::string& /*label*/) {
}

}  // namespace detail

uint16_t ParsePortFlag(std::string_view flag, std::string_view value,
                       bool allow_zero) {
  constexpr int kMaxUdpPort = 65535;
  const int min_port = allow_zero ? 0 : 1;
  int port = 0;
  const auto* end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, port);
  if (value.empty() || value.front() == '-' || ec != std::errc{} ||
      ptr != end || port < min_port || port > kMaxUdpPort) {
    throw std::invalid_argument(std::string(flag) + " must be a port in [" +
                                std::to_string(min_port) + ", 65535], not '" +
                                std::string(value) + "'");
  }
  return static_cast<uint16_t>(port);
}

int ParseIntFlag(std::string_view flag, std::string_view value, int min_value) {
  int parsed = 0;
  const char* const end = value.data() + value.size();
  const bool negative_forbidden =
      min_value >= 0 && !value.empty() && value.front() == '-';
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || negative_forbidden || ec != std::errc{} || ptr != end ||
      parsed < min_value) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

uint64_t ParseUint64Flag(std::string_view flag, std::string_view value) {
  uint64_t parsed = 0;
  const char* const end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || ec != std::errc{} || ptr != end) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

std::string ResolveControllerAddress(const RobotConfig& config,
                                     const std::string& cli_override) {
  if (cli_override.empty()) return config.controller_address;
  if (!internal::IsIpv4Address(cli_override)) {
    throw std::invalid_argument("--remote must be an IPv4 address, not '" +
                                cli_override + "'");
  }
  return cli_override;
}

std::string ResolveLocalAddress(const RobotConfig& config,
                                std::string_view cli_override) {
  if (!cli_override.empty()) {
    if (!internal::IsIpv4Address(cli_override)) {
      throw std::invalid_argument(
          "--local-address must be an IPv4 address, not '" +
          std::string(cli_override) + "'");
    }
    return std::string(cli_override);
  }
  if (config.local_address.empty()) return {};
  if (!internal::IsIpv4Address(config.local_address)) {
    throw std::invalid_argument(
        "[robot] field 'local_address' must be an IPv4 address, not '" +
        config.local_address + "'");
  }
  return config.local_address;
}

uint16_t ResolveControllerPort(const RobotConfig& config,
                               uint16_t cli_override) {
  if (cli_override != 0) return cli_override;
  return config.controller_port;
}

uint16_t ResolveLocalPort(const RobotConfig& config, uint16_t cli_override) {
  if (cli_override != 0) return cli_override;
  return config.local_port;
}

std::string ResolveNodeTopic(const RobotConfig& config, std::string_view node,
                             std::string_view topic) {
  const toml::table* remap =
      config.GetSubsystemTable(std::string{node}, "remap");
  const auto lookup = [&](std::string_view key) -> std::optional<std::string> {
    if (remap == nullptr) return std::nullopt;
    const auto entry = (*remap)[key];
    if (!entry) return std::nullopt;
    if (auto value = entry.value_exact<std::string>()) return value;
    throw std::invalid_argument(std::string{node} + ": remap entry for '" +
                                std::string{topic} + "' must be a string");
  };
  const auto under_node = [&](std::string resolved) {
    if (!resolved.empty() && resolved.front() != '/') {
      resolved = "/" + std::string{node} + "/" + resolved;
    }
    return resolved;
  };
  if (auto direct = lookup(topic)) return under_node(*std::move(direct));
  std::string resolved = under_node(std::string{topic});
  if (resolved == topic) return resolved;  // absolute (or empty) as opened
  if (auto remapped = lookup(resolved)) return under_node(*std::move(remapped));
  return resolved;
}

}  // namespace talos::config
