#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"

namespace talos::config::internal {

namespace {

SimulationBatteryConfig ParseSimulationBattery(const toml::table& tbl) {
  for (auto&& [k, v] : tbl) {
    const std::string_view ks = k.str();
    if (ks != "nominal_voltage_v" && ks != "internal_resistance_ohm" &&
        ks != "base_current_a" && ks != "brownout_voltage_v" &&
        ks != "brownout_disables_outputs" &&
        ks != "brownout_recovery_voltage_v") {
      throw std::invalid_argument("[simulation.battery] unknown key '" +
                                  std::string(ks) + "'");
    }
  }
  SimulationBatteryConfig battery;
  battery.nominal_voltage_v =
      Read<double>(tbl, "nominal_voltage_v", battery.nominal_voltage_v);
  if (!std::isfinite(battery.nominal_voltage_v) ||
      !(battery.nominal_voltage_v > 0.0 && battery.nominal_voltage_v <= 16.0)) {
    throw std::invalid_argument(
        "[simulation.battery] field 'nominal_voltage_v' must be finite and in "
        "(0, 16]");
  }
  battery.internal_resistance_ohm = Read<double>(
      tbl, "internal_resistance_ohm", battery.internal_resistance_ohm);
  if (!std::isfinite(battery.internal_resistance_ohm) ||
      battery.internal_resistance_ohm < 0.0) {
    throw std::invalid_argument(
        "[simulation.battery] field 'internal_resistance_ohm' must be finite "
        "and non-negative");
  }
  battery.base_current_a =
      Read<double>(tbl, "base_current_a", battery.base_current_a);
  if (!std::isfinite(battery.base_current_a) || battery.base_current_a < 0.0) {
    throw std::invalid_argument(
        "[simulation.battery] field 'base_current_a' must be finite and "
        "non-negative");
  }
  battery.brownout_voltage_v =
      Read<double>(tbl, "brownout_voltage_v", battery.brownout_voltage_v);
  if (!std::isfinite(battery.brownout_voltage_v) ||
      battery.brownout_voltage_v < 0.0 ||
      !(battery.brownout_voltage_v < battery.nominal_voltage_v)) {
    throw std::invalid_argument(
        "[simulation.battery] field 'brownout_voltage_v' must be finite and in "
        "[0, nominal_voltage_v)");
  }
  battery.brownout_disables_outputs = Read<bool>(
      tbl, "brownout_disables_outputs", battery.brownout_disables_outputs);
  battery.brownout_recovery_voltage_v =
      tbl.contains("brownout_recovery_voltage_v")
          ? Read<double>(tbl, "brownout_recovery_voltage_v", 0.0)
          : battery.brownout_voltage_v + 0.75;
  if (!std::isfinite(battery.brownout_recovery_voltage_v) ||
      !(battery.brownout_recovery_voltage_v > battery.brownout_voltage_v)) {
    throw std::invalid_argument(
        "[simulation.battery] field 'brownout_recovery_voltage_v' must be "
        "finite and greater than brownout_voltage_v");
  }
  return battery;
}

SimulationNoiseConfig ParseSimulationNoise(const toml::table& tbl) {
  for (auto&& [k, v] : tbl) {
    const std::string_view ks = k.str();
    if (ks != "seed" && ks != "can_status_jitter_us" &&
        ks != "gyro_rate_noise_radps" &&
        ks != "gyro_bias_walk_radps_per_sqrt_s" &&
        ks != "encoder_position_noise_rot" &&
        ks != "encoder_velocity_noise_rps") {
      throw std::invalid_argument("[simulation.noise] unknown key '" +
                                  std::string(ks) + "'");
    }
  }
  SimulationNoiseConfig noise;
  if (const auto* seed = tbl.get("seed")) {
    const auto value = seed->value_exact<std::int64_t>();
    if (!value || *value < 0) {
      throw std::invalid_argument(
          "[simulation.noise] field 'seed' must be an integer from 0 to "
          "9223372036854775807");
    }
    noise.seed = static_cast<std::uint64_t>(*value);
  }
  if (const auto* jitter = tbl.get("can_status_jitter_us")) {
    const auto value = jitter->value_exact<std::int64_t>();
    if (!value || *value < 0 ||
        *value > static_cast<std::int64_t>(
                     std::numeric_limits<std::uint32_t>::max())) {
      throw std::invalid_argument(
          "[simulation.noise] field 'can_status_jitter_us' must be an integer "
          "in [0, 4294967295]");
    }
    noise.can_status_jitter_us = static_cast<std::uint32_t>(*value);
  }
  const auto read_nonneg = [&](const char* key) {
    const double v = Read<double>(tbl, key, 0.0);
    if (!std::isfinite(v) || v < 0.0) {
      throw std::invalid_argument(std::string("[simulation.noise] field '") +
                                  key + "' must be finite and non-negative");
    }
    return v;
  };
  noise.gyro_rate_noise_radps = read_nonneg("gyro_rate_noise_radps");
  noise.gyro_bias_walk_radps_per_sqrt_s =
      read_nonneg("gyro_bias_walk_radps_per_sqrt_s");
  noise.encoder_position_noise_rot = read_nonneg("encoder_position_noise_rot");
  noise.encoder_velocity_noise_rps = read_nonneg("encoder_velocity_noise_rps");
  return noise;
}

SimulationChassisConfig ParseSimulationChassis(const toml::table& tbl) {
  for (auto&& [k, v] : tbl) {
    const std::string_view ks = k.str();
    if (ks != "mass_kg" && ks != "moment_of_inertia_kg_m2" &&
        ks != "traction_coefficient" && ks != "cg_height_m") {
      throw std::invalid_argument("[simulation.chassis] unknown key '" +
                                  std::string(ks) + "'");
    }
  }
  SimulationChassisConfig chassis;
  chassis.mass_kg =
      ReadRequired<double>(tbl, "mass_kg", "[simulation.chassis]");
  if (!std::isfinite(chassis.mass_kg) || !(chassis.mass_kg > 0.0)) {
    throw std::invalid_argument(
        "[simulation.chassis] field 'mass_kg' must be finite and positive");
  }
  if (tbl.contains("moment_of_inertia_kg_m2")) {
    const double moi = Read<double>(tbl, "moment_of_inertia_kg_m2", 0.0);
    if (!std::isfinite(moi) || !(moi > 0.0)) {
      throw std::invalid_argument(
          "[simulation.chassis] field 'moment_of_inertia_kg_m2' must be finite "
          "and positive");
    }
    chassis.moment_of_inertia_kg_m2 = moi;
  }
  if (tbl.contains("traction_coefficient")) {
    const double mu = Read<double>(tbl, "traction_coefficient", 0.0);
    if (!std::isfinite(mu) || !(mu > 0.0)) {
      throw std::invalid_argument(
          "[simulation.chassis] field 'traction_coefficient' must be finite "
          "and positive");
    }
    chassis.traction_coefficient = mu;
  }
  if (tbl.contains("cg_height_m")) {
    const double cg = Read<double>(tbl, "cg_height_m", 0.0);
    if (!std::isfinite(cg) || cg < 0.0) {
      throw std::invalid_argument(
          "[simulation.chassis] field 'cg_height_m' must be finite and "
          "non-negative");
    }
    chassis.cg_height_m = cg;
  }
  return chassis;
}

std::vector<SimulationSwerveModule> ParseSimulationSwerveModules(
    const toml::array& modules, const MotorMasters& motor_masters) {
  std::vector<SimulationSwerveModule> out;
  std::unordered_set<std::string> seen_motors;
  out.reserve(modules.size());
  for (std::size_t i = 0; i < modules.size(); ++i) {
    const std::string entry_where =
        "[simulation] swerve_modules[" + std::to_string(i) + "]";
    const auto* entry = modules[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(entry_where + " must be a table");
    }
    for (auto&& [k, v] : *entry) {
      const std::string_view ks = k.str();
      if (ks != "drive" && ks != "steer" && ks != "x_m" && ks != "y_m") {
        throw std::invalid_argument(entry_where + " unknown key '" +
                                    std::string(ks) + "'");
      }
    }
    SimulationSwerveModule mod;
    mod.drive = ReadRequired<std::string>(*entry, "drive", entry_where);
    if (mod.drive.empty()) {
      throw std::invalid_argument(entry_where +
                                  " field 'drive' must be a non-empty string");
    }
    mod.steer = ReadRequired<std::string>(*entry, "steer", entry_where);
    if (mod.steer.empty()) {
      throw std::invalid_argument(entry_where +
                                  " field 'steer' must be a non-empty string");
    }
    mod.x_m = ReadRequired<double>(*entry, "x_m", entry_where);
    if (!std::isfinite(mod.x_m)) {
      throw std::invalid_argument(entry_where + " field 'x_m' must be finite");
    }
    mod.y_m = ReadRequired<double>(*entry, "y_m", entry_where);
    if (!std::isfinite(mod.y_m)) {
      throw std::invalid_argument(entry_where + " field 'y_m' must be finite");
    }
    if (mod.x_m == 0.0 && mod.y_m == 0.0) {
      throw std::invalid_argument(entry_where +
                                  ": module position (0, 0) must be nonzero");
    }
    if (mod.drive == mod.steer) {
      throw std::invalid_argument(
          entry_where + ": drive and steer cannot be the same motor '" +
          mod.drive + "'");
    }
    auto check_motor = [&](const char* role, const std::string& name) {
      const auto motor_it = motor_masters.find(name);
      if (motor_it == motor_masters.end()) {
        throw std::invalid_argument(entry_where + ": " + role + " '" + name +
                                    "' names no configured motor");
      }
      if (!motor_it->second.empty()) {
        throw std::invalid_argument(
            entry_where + ": " + role + " motor '" + name + "' follows '" +
            std::string(motor_it->second) +
            "'; configure the swerve module on its master instead");
      }
      if (!seen_motors.insert(name).second) {
        throw std::invalid_argument(
            entry_where + ": motor '" + name +
            "' is already used by another swerve module");
      }
    };
    check_motor("drive", mod.drive);
    check_motor("steer", mod.steer);
    out.push_back(std::move(mod));
  }
  return out;
}

std::vector<SimulationHardStop> ParseSimulationHardStops(
    const toml::array& stops, const MotorMasters& motor_masters) {
  std::vector<SimulationHardStop> out;
  std::unordered_set<std::string> seen_motors;
  out.reserve(stops.size());
  for (std::size_t i = 0; i < stops.size(); ++i) {
    const std::string entry_where =
        "[simulation] hard_stops[" + std::to_string(i) + "]";
    const auto* entry = stops[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(entry_where + " must be a table");
    }
    for (auto&& [k, v] : *entry) {
      const std::string_view ks = k.str();
      if (ks != "motor" && ks != "min_rot" && ks != "max_rot") {
        throw std::invalid_argument(entry_where + " unknown key '" +
                                    std::string(ks) + "'");
      }
    }
    SimulationHardStop stop;
    stop.motor = ReadRequired<std::string>(*entry, "motor", entry_where);
    if (stop.motor.empty()) {
      throw std::invalid_argument(entry_where +
                                  " field 'motor' must be a non-empty string");
    }
    if (entry->contains("min_rot")) {
      const double v = Read<double>(*entry, "min_rot", 0.0);
      if (!std::isfinite(v)) {
        throw std::invalid_argument(entry_where +
                                    " field 'min_rot' must be finite");
      }
      stop.min_rot = v;
    }
    if (entry->contains("max_rot")) {
      const double v = Read<double>(*entry, "max_rot", 0.0);
      if (!std::isfinite(v)) {
        throw std::invalid_argument(entry_where +
                                    " field 'max_rot' must be finite");
      }
      stop.max_rot = v;
    }
    if (!stop.min_rot && !stop.max_rot) {
      throw std::invalid_argument(
          entry_where +
          ": must specify at least one of 'min_rot' or 'max_rot'");
    }
    if (stop.min_rot && stop.max_rot && !(*stop.min_rot < *stop.max_rot)) {
      throw std::invalid_argument(entry_where +
                                  ": 'min_rot' must be less than 'max_rot'");
    }
    const auto motor_it = motor_masters.find(stop.motor);
    if (motor_it == motor_masters.end()) {
      throw std::invalid_argument(entry_where + ": motor '" + stop.motor +
                                  "' names no configured motor");
    }
    if (!motor_it->second.empty()) {
      throw std::invalid_argument(
          entry_where + ": motor '" + stop.motor + "' follows '" +
          std::string(motor_it->second) +
          "'; configure the hard stop on its master instead");
    }
    if (!seen_motors.insert(stop.motor).second) {
      throw std::invalid_argument(
          entry_where + ": duplicate hard stop for motor '" + stop.motor + "'");
    }
    out.push_back(std::move(stop));
  }
  return out;
}

std::vector<SimulationMechanismConfig> ParseSimulationMechanisms(
    const toml::array& mechanisms, const MotorMasters& motor_masters) {
  std::vector<SimulationMechanismConfig> out;
  std::unordered_set<std::string> seen_motors;
  out.reserve(mechanisms.size());
  for (std::size_t i = 0; i < mechanisms.size(); ++i) {
    const std::string entry_where =
        "[simulation] mechanisms[" + std::to_string(i) + "]";
    const auto* entry = mechanisms[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(entry_where + " must be a table");
    }
    for (auto&& [k, v] : *entry) {
      const std::string_view ks = k.str();
      if (ks != "motor" && ks != "inertia_kg_m2" && ks != "load" &&
          ks != "viscous_damping_nm_per_radps" && ks != "static_friction_nm") {
        throw std::invalid_argument(entry_where + " unknown key '" +
                                    std::string(ks) + "'");
      }
    }
    SimulationMechanismConfig mech;
    mech.motor = ReadRequired<std::string>(*entry, "motor", entry_where);
    if (mech.motor.empty()) {
      throw std::invalid_argument(entry_where +
                                  " field 'motor' must be a non-empty string");
    }
    mech.inertia_kg_m2 =
        ReadRequired<double>(*entry, "inertia_kg_m2", entry_where);
    if (!std::isfinite(mech.inertia_kg_m2) || !(mech.inertia_kg_m2 > 0.0)) {
      throw std::invalid_argument(
          entry_where + " field 'inertia_kg_m2' must be finite and positive");
    }
    if (entry->contains("load")) {
      const auto load = Read<std::string>(*entry, "load", "");
      if (load == "roller") {
        mech.load = SimulationLoadKind::kRoller;
      } else if (load == "flywheel") {
        mech.load = SimulationLoadKind::kFlywheel;
      } else {
        throw std::invalid_argument(
            entry_where +
            " field 'load' must be \"roller\" or \"flywheel\", not \"" + load +
            "\"");
      }
    }
    if (entry->contains("viscous_damping_nm_per_radps")) {
      const double damping =
          Read<double>(*entry, "viscous_damping_nm_per_radps", 0.0);
      if (!std::isfinite(damping) || damping < 0.0) {
        throw std::invalid_argument(
            entry_where +
            " field 'viscous_damping_nm_per_radps' must be finite and "
            "non-negative");
      }
      mech.viscous_damping_nm_per_radps = damping;
    }
    if (entry->contains("static_friction_nm")) {
      const double friction = Read<double>(*entry, "static_friction_nm", 0.0);
      if (!std::isfinite(friction) || friction < 0.0) {
        throw std::invalid_argument(
            entry_where +
            " field 'static_friction_nm' must be finite and non-negative");
      }
      mech.static_friction_nm = friction;
    }
    const auto motor_it = motor_masters.find(mech.motor);
    if (motor_it == motor_masters.end()) {
      throw std::invalid_argument(entry_where + ": motor '" + mech.motor +
                                  "' names no configured motor");
    }
    if (!motor_it->second.empty()) {
      throw std::invalid_argument(
          entry_where + ": motor '" + mech.motor + "' follows '" +
          std::string(motor_it->second) +
          "'; configure the mechanism on its master instead");
    }
    if (!seen_motors.insert(mech.motor).second) {
      throw std::invalid_argument(
          entry_where + ": duplicate mechanism for motor '" + mech.motor + "'");
    }
    out.push_back(std::move(mech));
  }
  return out;
}

}  // namespace

void ParseSimulationSection(const toml::table& root, bool paths_resolved,
                            const MotorMasters& motor_masters,
                            SimulationConfig& out) {
  if (!root.contains("simulation")) return;
  const auto* sim = root["simulation"].as_table();
  if (sim == nullptr) {
    throw std::invalid_argument("[simulation] must be a table");
  }
  for (auto&& [k, v] : *sim) {
    if (k.str() != "wheel_radius_m" && k.str() != "swerve_modules" &&
        k.str() != "hard_stops" && k.str() != "battery" && k.str() != "noise" &&
        k.str() != "chassis" && k.str() != "mechanisms" &&
        k.str() != "start_pose" && k.str() != "mujoco") {
      throw std::invalid_argument("[simulation] unknown key '" +
                                  std::string(k.str()) + "'");
    }
  }
  if (sim->contains("wheel_radius_m")) {
    const double radius = Read<double>(*sim, "wheel_radius_m", 0.0);
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::invalid_argument(
          "[simulation] field 'wheel_radius_m' must be finite and positive");
    }
    out.wheel_radius_m = radius;
  }
  if (sim->contains("swerve_modules")) {
    const auto* modules = (*sim)["swerve_modules"].as_array();
    if (modules == nullptr) {
      throw std::invalid_argument(
          "[simulation] field 'swerve_modules' must be an array of tables");
    }
    out.swerve_modules = ParseSimulationSwerveModules(*modules, motor_masters);
  }
  if (sim->contains("hard_stops")) {
    const auto* stops = (*sim)["hard_stops"].as_array();
    if (stops == nullptr) {
      throw std::invalid_argument(
          "[simulation] field 'hard_stops' must be an array of tables");
    }
    out.hard_stops = ParseSimulationHardStops(*stops, motor_masters);
  }
  if (sim->contains("battery")) {
    const auto* battery = (*sim)["battery"].as_table();
    if (battery == nullptr) {
      throw std::invalid_argument("[simulation.battery] must be a table");
    }
    out.battery = ParseSimulationBattery(*battery);
  }
  if (sim->contains("noise")) {
    const auto* noise = (*sim)["noise"].as_table();
    if (noise == nullptr) {
      throw std::invalid_argument("[simulation.noise] must be a table");
    }
    out.noise = ParseSimulationNoise(*noise);
  }
  if (sim->contains("chassis")) {
    const auto* chassis = (*sim)["chassis"].as_table();
    if (chassis == nullptr) {
      throw std::invalid_argument("[simulation.chassis] must be a table");
    }
    out.chassis = ParseSimulationChassis(*chassis);
  }
  if (sim->contains("mechanisms")) {
    const auto* mechanisms = (*sim)["mechanisms"].as_array();
    if (mechanisms == nullptr) {
      throw std::invalid_argument(
          "[simulation] field 'mechanisms' must be an array of tables");
    }
    out.mechanisms = ParseSimulationMechanisms(*mechanisms, motor_masters);
  }
  // ResolveRobotConfig has checked a file's pose, naming the file; a
  // parsed table's is checked here.
  out.start_pose = ParseSimulationStartPose(root);
  out.mujoco = ParseSimulationMujoco(*sim, paths_resolved);
}

}  // namespace talos::config::internal
