#pragma once

// Builds SwerveGeometry from [subsystems.<name>.geometry] in the robot
// configuration. Modules name their devices, and every name is checked
// against this subsystem's devices here, so a typo or a crossed encoder fails
// at startup rather than as one module chasing another's azimuth.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "frc/kinematics/swerve.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace drivetrain {
namespace detail {

inline std::string RequiredString(const toml::table& table, const char* key,
                                  const std::string& where) {
  if (auto value = table[key].value<std::string_view>())
    return std::string{*value};
  throw std::invalid_argument(where + ": missing string field '" +
                              std::string(key) + "'");
}

inline double RequiredPositive(const toml::table& table, const char* key,
                               const std::string& where) {
  auto value = table[key].value<double>();
  if (!value || !std::isfinite(*value) || *value <= 0)
    throw std::invalid_argument(where + ": '" + std::string(key) +
                                "' must be a positive, finite number");
  return *value;
}

inline double RequiredFinite(const toml::table& table, const char* key,
                             const std::string& where) {
  auto value = table[key].value<double>();
  if (!value || !std::isfinite(*value))
    throw std::invalid_argument(where + ": '" + std::string(key) +
                                "' must be a finite number");
  return *value;
}

// `subsystem`'s device `name` from `all` (motors or sensors), restricted to
// the ids the subsystem owns. nullptr when it has none by that name.
template <class Devices>
const typename Devices::value_type* Owned(
    const Devices& all, const std::vector<std::uint16_t>& owned,
    std::string_view name) {
  for (const auto& device : all)
    if (device.name == name &&
        std::find(owned.begin(), owned.end(), device.id) != owned.end())
      return &device;
  return nullptr;
}

// A drive-steer couple ratio (CTRE's CoupleRatio): drive-rotor rotations per
// module rotation with the wheel held, signed. Published coaxial modules are
// about 3 to 4; one beyond kMaxCoupleRatio is a typo (in wheel rotations it
// would be several per module rotation).
inline constexpr double kMaxCoupleRatio = 10.0;

inline double CoupleRatio(const toml::table& table, double fallback,
                          const std::string& where) {
  if (!table["couple_ratio"]) return fallback;
  auto value = table["couple_ratio"].value<double>();
  if (!value || !std::isfinite(*value) || std::abs(*value) > kMaxCoupleRatio)
    throw std::invalid_argument(
        where +
        ": 'couple_ratio' must be a finite number of drive-rotor rotations "
        "per module rotation within +-10 (published modules are about 3 to "
        "4)");
  return *value;
}

}  // namespace detail

// `subsystem`'s motor `name`; throws when it owns none by that name.
inline const talos::hardware::MotorConfig& SubsystemMotor(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view name) {
  const talos::hardware::Devices* owned =
      config.GetDevices(std::string{subsystem});
  const auto* motor =
      owned ? detail::Owned(config.hardware.motors, owned->motors, name)
            : nullptr;
  if (motor == nullptr)
    throw std::invalid_argument(std::string{subsystem} + ": no motor named '" +
                                std::string{name} + "'");
  return *motor;
}

// `subsystem`'s CANcoder `name`; throws when it owns none by that name.
inline const talos::hardware::SensorConfig& SubsystemCANcoder(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    std::string_view name) {
  const talos::hardware::Devices* owned =
      config.GetDevices(std::string{subsystem});
  const auto* sensor =
      owned ? detail::Owned(config.hardware.sensors, owned->sensors, name)
            : nullptr;
  if (sensor == nullptr ||
      sensor->kind != talos::hardware::SensorKind::kCANcoder)
    throw std::invalid_argument(std::string{subsystem} +
                                ": no CANcoder named '" + std::string{name} +
                                "'");
  return *sensor;
}

inline SwerveGeometry BuildSwerveGeometry(
    const talos::config::RobotConfig& config, std::string_view subsystem,
    const toml::table& geometry) {
  const double default_radius_m =
      detail::RequiredPositive(geometry, "wheel_radius_m", "swerve geometry");
  const double default_couple_ratio =
      detail::CoupleRatio(geometry, 0.0, "swerve geometry");
  const auto* modules = geometry["modules"].as_array();
  if (!modules)
    throw std::invalid_argument("swerve geometry: missing 'modules' array");
  if (modules->size() != kModuleCount)
    throw std::invalid_argument(
        "swerve geometry: expected " + std::to_string(kModuleCount) +
        " modules, found " + std::to_string(modules->size()));

  SwerveGeometry out{};
  std::set<std::uint16_t> claimed;  // logical ids are unique robot-wide
  auto claim = [&](std::uint16_t id, const std::string& what) {
    if (!claimed.insert(id).second)
      throw std::invalid_argument(what + " is already used by another module");
  };
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const auto* entry = modules->get(i)->as_table();
    if (!entry)
      throw std::invalid_argument("swerve geometry: module " +
                                  std::to_string(i) + " is not a table");
    SwerveModule& module = out.modules[i];
    module.name = detail::RequiredString(*entry, "name",
                                         "swerve module " + std::to_string(i));
    const std::string where = "swerve module '" + module.name + "'";
    module.x_m = detail::RequiredFinite(*entry, "x_m", where);
    module.y_m = detail::RequiredFinite(*entry, "y_m", where);
    // Per-module override exists so one odd wheel does not force the whole
    // drivetrain onto a fictional average radius.
    module.wheel_radius_m =
        (*entry)["wheel_radius_m"]
            ? detail::RequiredPositive(*entry, "wheel_radius_m", where)
            : default_radius_m;
    module.drive = detail::RequiredString(*entry, "drive", where);
    module.steer = detail::RequiredString(*entry, "steer", where);
    const std::string encoder =
        detail::RequiredString(*entry, "encoder", where);
    module.encoder = encoder;

    const auto& drive = SubsystemMotor(config, subsystem, module.drive);
    const auto& steer = SubsystemMotor(config, subsystem, module.steer);
    const auto& cancoder = SubsystemCANcoder(config, subsystem, encoder);
    claim(drive.id, where + ": motor '" + module.drive + "'");
    claim(steer.id, where + ": motor '" + module.steer + "'");
    claim(cancoder.id, where + ": encoder '" + encoder + "'");
    module.max_drive_rps = drive.max_velocity_rps;
    // Like the wheel radius, one value for the drivetrain with a per-module
    // override. The drive's position and velocity are in mechanism (wheel)
    // rotations, which a Rotor-feedback TalonFX gets by dividing rotor
    // rotations by sensor_to_mechanism_ratio alone.
    const double couple_ratio =
        detail::CoupleRatio(*entry, default_couple_ratio, where);
    if (couple_ratio != 0.0 &&
        drive.feedback != talos::hardware::Feedback::kRotor)
      throw std::invalid_argument(
          where + ": 'couple_ratio' needs drive motor '" + module.drive +
          "' to have feedback = \"Rotor\"");
    module.drive_per_steer_rot = couple_ratio / drive.sensor_to_mechanism_ratio;
    if (!steer.continuous_wrap)
      throw std::invalid_argument(where +
                                  ": steer motor needs continuous_wrap = true");
    // The steer motor closes its position loop on the module's own encoder,
    // so its position is the absolute azimuth. Rotor feedback would make
    // every steer angle relative to wherever the rotor booted.
    if (!talos::hardware::UsesCANcoder(steer.feedback))
      throw std::invalid_argument(
          where + ": steer motor '" + module.steer +
          "' needs CANcoder feedback (RemoteCANcoder, FusedCANcoder, or "
          "SyncCANcoder) with feedback_sensor = \"" +
          encoder + "\"");
    if (steer.feedback_sensor_id != cancoder.id)
      throw std::invalid_argument(
          where + ": steer motor '" + module.steer +
          "' feedback sensor is not this module's encoder '" + encoder + "'");
    // That azimuth survives a reset; without saying so, the devices layer
    // would hold every steer position neutral until a rezero, which the
    // drivetrain never does. It survives only at one encoder rotation per
    // module rotation: a reset encoder rereads its angle within one
    // rotation, which at any other ratio is a different module angle (at 2,
    // a reset at 0.7 rereads -0.3, the module half a turn off).
    if (!steer.absolute_position_frame.value)
      throw std::invalid_argument(where + ": steer motor '" + module.steer +
                                  "' needs position_frame = \"absolute\"");
    if (steer.sensor_to_mechanism_ratio != 1.0)
      throw std::invalid_argument(
          where + ": steer motor '" + module.steer +
          "' needs sensor_to_mechanism_ratio = 1 (one encoder rotation per "
          "module rotation)");
  }
  return out;
}

inline SwerveGeometry BuildSwerveGeometry(
    const talos::config::RobotConfig& config, std::string_view subsystem) {
  const std::string name{subsystem};
  const toml::table* geometry =
      talos::config::GetSubsystemTable(config, name, "geometry");
  if (!geometry)
    throw std::invalid_argument("configuration is missing [subsystems." + name +
                                ".geometry]");
  return BuildSwerveGeometry(config, subsystem, *geometry);
}

// Declares to `node`'s --describe every [geometry] key BuildSwerveGeometry
// reads, by reading it with Node::param (the launcher refuses a subsystem
// key no node reads). Called only after BuildSwerveGeometry accepted the
// table, so every present key already has the type read here, and the one
// parser stays BuildSwerveGeometry's. A key it reads but this does not
// declare fails the launch, not silently.
inline void DeclareSwerveGeometry(const talos::Node& node) {
  node.param<double>("geometry.wheel_radius_m");
  node.param<double>("geometry.couple_ratio", 0.0);
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const std::string entry = "geometry.modules[" + std::to_string(i) + "].";
    for (const char* key : {"name", "drive", "steer", "encoder"})
      node.param<std::string>(entry + key);
    for (const char* key : {"x_m", "y_m"}) node.param<double>(entry + key);
    node.param<double>(entry + "wheel_radius_m", 0.0);
    node.param<double>(entry + "couple_ratio", 0.0);
  }
}

// The geometry of the subsystem `node` runs as, from its config, with its
// keys declared (DeclareSwerveGeometry).
inline SwerveGeometry LoadSwerveGeometry(talos::Node& node) {
  SwerveGeometry geometry = BuildSwerveGeometry(
      node.extension<talos::HardwareLink>().config(), node.name());
  DeclareSwerveGeometry(node);
  return geometry;
}

}  // namespace drivetrain
