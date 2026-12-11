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

constexpr double kMaxBatteryVoltageV = 16.0;
constexpr double kDefaultBrownoutRecoveryMarginV = 0.75;

SimulationBatteryConfig ParseSimulationBattery(const toml::table& tbl) {
  constexpr std::string_view kCtx = "[simulation.battery]";
  CheckAllowedKeys(
      tbl, kCtx,
      {"nominal_voltage_v", "internal_resistance_ohm", "base_current_a",
       "brownout_voltage_v", "brownout_disables_outputs",
       "brownout_recovery_voltage_v"});
  SimulationBatteryConfig battery;
  battery.nominal_voltage_v =
      ReadInRange(tbl, "nominal_voltage_v", 0.0, kMaxBatteryVoltageV, false,
                  true, battery.nominal_voltage_v, kCtx, "(0, 16]");
  battery.internal_resistance_ohm = ReadNonNegative(
      tbl, "internal_resistance_ohm", battery.internal_resistance_ohm, kCtx);
  battery.base_current_a =
      ReadNonNegative(tbl, "base_current_a", battery.base_current_a, kCtx);
  battery.brownout_voltage_v = ReadInRange(
      tbl, "brownout_voltage_v", 0.0, battery.nominal_voltage_v, true, false,
      battery.brownout_voltage_v, kCtx, "[0, nominal_voltage_v)");
  battery.brownout_disables_outputs = Read<bool>(
      tbl, "brownout_disables_outputs", battery.brownout_disables_outputs);
  battery.brownout_recovery_voltage_v =
      tbl.contains("brownout_recovery_voltage_v")
          ? Read<double>(tbl, "brownout_recovery_voltage_v", 0.0)
          : battery.brownout_voltage_v + kDefaultBrownoutRecoveryMarginV;
  if (!std::isfinite(battery.brownout_recovery_voltage_v) ||
      !(battery.brownout_recovery_voltage_v > battery.brownout_voltage_v)) {
    throw std::invalid_argument(
        "[simulation.battery] field 'brownout_recovery_voltage_v' must be "
        "finite and greater than brownout_voltage_v");
  }
  return battery;
}

SimulationNoiseConfig ParseSimulationNoise(const toml::table& tbl) {
  constexpr std::string_view kCtx = "[simulation.noise]";
  CheckAllowedKeys(
      tbl, kCtx,
      {"seed", "can_status_jitter_us", "gyro_rate_noise_radps",
       "gyro_bias_walk_radps_per_sqrt_s", "encoder_position_noise_rot",
       "encoder_velocity_noise_rps"});
  SimulationNoiseConfig noise;
  if (const auto seed =
          ReadNonNegativeSeed(tbl, "[simulation.noise] field 'seed'")) {
    noise.seed = *seed;
  }
  if (tbl.contains("can_status_jitter_us")) {
    noise.can_status_jitter_us = static_cast<std::uint32_t>(ReadBoundedInt(
        tbl, "can_status_jitter_us", 0,
        static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()),
        "[simulation.noise] field 'can_status_jitter_us'"));
  }
  noise.gyro_rate_noise_radps =
      ReadNonNegative(tbl, "gyro_rate_noise_radps", 0.0, kCtx);
  noise.gyro_bias_walk_radps_per_sqrt_s =
      ReadNonNegative(tbl, "gyro_bias_walk_radps_per_sqrt_s", 0.0, kCtx);
  noise.encoder_position_noise_rot =
      ReadNonNegative(tbl, "encoder_position_noise_rot", 0.0, kCtx);
  noise.encoder_velocity_noise_rps =
      ReadNonNegative(tbl, "encoder_velocity_noise_rps", 0.0, kCtx);
  return noise;
}

SimulationChassisConfig ParseSimulationChassis(const toml::table& tbl) {
  constexpr std::string_view kCtx = "[simulation.chassis]";
  CheckAllowedKeys(tbl, kCtx,
                   {"mass_kg", "moment_of_inertia_kg_m2",
                    "traction_coefficient", "cg_height_m"});
  return SimulationChassisConfig{
      .mass_kg = ReadPositive(tbl, "mass_kg", kCtx),
      .moment_of_inertia_kg_m2 =
          ReadOptionalPositive(tbl, "moment_of_inertia_kg_m2", kCtx),
      .traction_coefficient =
          ReadOptionalPositive(tbl, "traction_coefficient", kCtx),
      .cg_height_m = ReadNonNegative(tbl, "cg_height_m", 0.0, kCtx),
  };
}

std::vector<SimulationSwerveModule> ParseSimulationSwerveModules(
    const toml::array& modules, const MotorMasters& motor_masters) {
  std::vector<SimulationSwerveModule> out;
  std::unordered_set<std::string> seen_motors;
  out.reserve(modules.size());
  for (std::size_t i = 0; i < modules.size(); ++i) {
    const std::string where =
        "[simulation] swerve_modules[" + std::to_string(i) + "]";
    const auto* entry = modules[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(where + " must be a table");
    }
    CheckAllowedKeys(*entry, where, {"drive", "steer", "x_m", "y_m"});
    SimulationSwerveModule mod{
        .drive = ReadNonEmptyString(*entry, "drive", where),
        .steer = ReadNonEmptyString(*entry, "steer", where),
        .x_m = ReadFinite(*entry, "x_m", where),
        .y_m = ReadFinite(*entry, "y_m", where),
    };
    if (mod.x_m == 0.0 && mod.y_m == 0.0) {
      throw std::invalid_argument(where +
                                  ": module position (0, 0) must be nonzero");
    }
    if (mod.drive == mod.steer) {
      throw std::invalid_argument(
          where + ": drive and steer cannot be the same motor '" + mod.drive +
          "'");
    }
    ClaimSimMotor(motor_masters, seen_motors, mod.drive, "drive",
                  "swerve module", where);
    ClaimSimMotor(motor_masters, seen_motors, mod.steer, "steer",
                  "swerve module", where);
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
    const std::string where =
        "[simulation] hard_stops[" + std::to_string(i) + "]";
    const auto* entry = stops[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(where + " must be a table");
    }
    CheckAllowedKeys(*entry, where, {"motor", "min_rot", "max_rot"});
    SimulationHardStop stop{
        .motor = ReadNonEmptyString(*entry, "motor", where),
        .min_rot = ReadOptionalFinite(*entry, "min_rot", where),
        .max_rot = ReadOptionalFinite(*entry, "max_rot", where),
    };
    if (!stop.min_rot && !stop.max_rot) {
      throw std::invalid_argument(
          where + ": must specify at least one of 'min_rot' or 'max_rot'");
    }
    if (stop.min_rot && stop.max_rot && !(*stop.min_rot < *stop.max_rot)) {
      throw std::invalid_argument(where +
                                  ": 'min_rot' must be less than 'max_rot'");
    }
    ClaimSimMotor(motor_masters, seen_motors, stop.motor, "motor", "hard stop",
                  where);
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
    const std::string where =
        "[simulation] mechanisms[" + std::to_string(i) + "]";
    const auto* entry = mechanisms[i].as_table();
    if (entry == nullptr) {
      throw std::invalid_argument(where + " must be a table");
    }
    CheckAllowedKeys(*entry, where,
                     {"motor", "inertia_kg_m2", "load",
                      "viscous_damping_nm_per_radps", "static_friction_nm"});
    SimulationMechanismConfig mech{
        .motor = ReadNonEmptyString(*entry, "motor", where),
        .inertia_kg_m2 = ReadPositive(*entry, "inertia_kg_m2", where),
    };
    if (entry->contains("load")) {
      const auto load = Read<std::string>(*entry, "load", "");
      if (load == "roller") {
        mech.load = SimulationLoadKind::kRoller;
      } else if (load == "flywheel") {
        mech.load = SimulationLoadKind::kFlywheel;
      } else {
        throw std::invalid_argument(
            where + " field 'load' must be \"roller\" or \"flywheel\", not \"" +
            load + "\"");
      }
    }
    mech.viscous_damping_nm_per_radps =
        ReadNonNegative(*entry, "viscous_damping_nm_per_radps", 0.0, where);
    mech.static_friction_nm =
        ReadNonNegative(*entry, "static_friction_nm", 0.0, where);
    ClaimSimMotor(motor_masters, seen_motors, mech.motor, "motor", "mechanism",
                  where);
    out.push_back(std::move(mech));
  }
  return out;
}

}  // namespace

void ParseSimulationSection(const toml::table& root, bool paths_resolved,
                            const MotorMasters& motor_masters,
                            SimulationConfig& out) {
  const auto* sim = OptionalTable(root, "simulation", "[simulation]");
  if (sim == nullptr) return;
  CheckAllowedKeys(*sim, "[simulation]",
                   {"wheel_radius_m", "swerve_modules", "hard_stops", "battery",
                    "noise", "chassis", "mechanisms", "start_pose", "mujoco"});
  if (const auto radius =
          ReadOptionalPositive(*sim, "wheel_radius_m", "[simulation]")) {
    out.wheel_radius_m = *radius;
  }
  if (const auto* modules = OptionalArray(
          *sim, "swerve_modules",
          "[simulation] field 'swerve_modules' must be an array of tables")) {
    out.swerve_modules = ParseSimulationSwerveModules(*modules, motor_masters);
  }
  if (const auto* stops = OptionalArray(
          *sim, "hard_stops",
          "[simulation] field 'hard_stops' must be an array of tables")) {
    out.hard_stops = ParseSimulationHardStops(*stops, motor_masters);
  }
  if (const auto* battery =
          OptionalTable(*sim, "battery", "[simulation.battery]")) {
    out.battery = ParseSimulationBattery(*battery);
  }
  if (const auto* noise = OptionalTable(*sim, "noise", "[simulation.noise]")) {
    out.noise = ParseSimulationNoise(*noise);
  }
  if (const auto* chassis =
          OptionalTable(*sim, "chassis", "[simulation.chassis]")) {
    out.chassis = ParseSimulationChassis(*chassis);
  }
  if (const auto* mechanisms = OptionalArray(
          *sim, "mechanisms",
          "[simulation] field 'mechanisms' must be an array of tables")) {
    out.mechanisms = ParseSimulationMechanisms(*mechanisms, motor_masters);
  }
  out.start_pose = ParseSimulationStartPose(root);
  out.mujoco = ParseSimulationMujoco(*sim, paths_resolved);
}

}  // namespace talos::config::internal
