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
  TableReader r(tbl, "[simulation.battery]");
  SimulationBatteryConfig battery;
  battery.nominal_voltage_v =
      r.InRange("nominal_voltage_v", 0.0, kMaxBatteryVoltageV, false, true,
                battery.nominal_voltage_v, "(0, 16]");
  battery.internal_resistance_ohm =
      r.NonNegative("internal_resistance_ohm", battery.internal_resistance_ohm);
  battery.base_current_a =
      r.NonNegative("base_current_a", battery.base_current_a);
  battery.brownout_voltage_v =
      r.InRange("brownout_voltage_v", 0.0, battery.nominal_voltage_v, true,
                false, battery.brownout_voltage_v, "[0, nominal_voltage_v)");
  battery.brownout_disables_outputs = r.Opt<bool>(
      "brownout_disables_outputs", battery.brownout_disables_outputs);
  battery.brownout_recovery_voltage_v =
      r.Has("brownout_recovery_voltage_v")
          ? r.Opt<double>("brownout_recovery_voltage_v", 0.0)
          : battery.brownout_voltage_v + kDefaultBrownoutRecoveryMarginV;
  if (!std::isfinite(battery.brownout_recovery_voltage_v) ||
      !(battery.brownout_recovery_voltage_v > battery.brownout_voltage_v)) {
    throw std::invalid_argument(
        "[simulation.battery] field 'brownout_recovery_voltage_v' must be "
        "finite and greater than brownout_voltage_v");
  }
  r.Finish();
  return battery;
}

SimulationNoiseConfig ParseSimulationNoise(const toml::table& tbl) {
  TableReader r(tbl, "[simulation.noise]");
  SimulationNoiseConfig noise;
  if (const auto seed = r.OptSeed("[simulation.noise] field 'seed'")) {
    noise.seed = *seed;
  }
  if (r.Has("can_status_jitter_us")) {
    noise.can_status_jitter_us = static_cast<std::uint32_t>(r.BoundedInt(
        "can_status_jitter_us", 0,
        static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()),
        "[simulation.noise] field 'can_status_jitter_us'"));
  }
  noise.gyro_rate_noise_radps = r.NonNegative("gyro_rate_noise_radps", 0.0);
  noise.gyro_bias_walk_radps_per_sqrt_s =
      r.NonNegative("gyro_bias_walk_radps_per_sqrt_s", 0.0);
  noise.encoder_position_noise_rot =
      r.NonNegative("encoder_position_noise_rot", 0.0);
  noise.encoder_velocity_noise_rps =
      r.NonNegative("encoder_velocity_noise_rps", 0.0);
  r.Finish();
  return noise;
}

SimulationChassisConfig ParseSimulationChassis(const toml::table& tbl) {
  TableReader r(tbl, "[simulation.chassis]");
  SimulationChassisConfig chassis{
      .mass_kg = r.Positive("mass_kg"),
      .moment_of_inertia_kg_m2 = r.OptPositive("moment_of_inertia_kg_m2"),
      .traction_coefficient = r.OptPositive("traction_coefficient"),
      .cg_height_m = r.NonNegative("cg_height_m", 0.0),
      .length_m = r.OptPositive("length_m"),
      .width_m = r.OptPositive("width_m"),
  };
  r.Finish();
  return chassis;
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
    TableReader r(*entry, where);
    SimulationSwerveModule mod{
        .drive = r.ReqNonEmpty("drive"),
        .steer = r.ReqNonEmpty("steer"),
        .x_m = r.ReqFinite("x_m"),
        .y_m = r.ReqFinite("y_m"),
    };
    r.Finish();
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
    TableReader r(*entry, where);
    SimulationHardStop stop{
        .motor = r.ReqNonEmpty("motor"),
        .min_rot = r.OptFinite("min_rot"),
        .max_rot = r.OptFinite("max_rot"),
    };
    r.Finish();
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
    TableReader r(*entry, where);
    SimulationMechanismConfig mech{
        .motor = r.ReqNonEmpty("motor"),
        .inertia_kg_m2 = r.Positive("inertia_kg_m2"),
    };
    if (r.Has("load")) {
      const auto load = r.Opt<std::string>("load", "");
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
        r.NonNegative("viscous_damping_nm_per_radps", 0.0);
    mech.static_friction_nm = r.NonNegative("static_friction_nm", 0.0);
    r.Finish();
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
  TableReader r(*sim, "[simulation]");
  if (const auto radius = r.OptPositive("wheel_radius_m")) {
    out.wheel_radius_m = *radius;
  }
  if (const auto* modules = r.OptArray(
          "swerve_modules",
          "[simulation] field 'swerve_modules' must be an array of tables")) {
    out.swerve_modules = ParseSimulationSwerveModules(*modules, motor_masters);
  }
  if (const auto* stops = r.OptArray(
          "hard_stops",
          "[simulation] field 'hard_stops' must be an array of tables")) {
    out.hard_stops = ParseSimulationHardStops(*stops, motor_masters);
  }
  if (const auto* battery = r.OptTable("battery", "[simulation.battery]")) {
    out.battery = ParseSimulationBattery(*battery);
  }
  if (const auto* noise = r.OptTable("noise", "[simulation.noise]")) {
    out.noise = ParseSimulationNoise(*noise);
  }
  if (const auto* chassis = r.OptTable("chassis", "[simulation.chassis]")) {
    out.chassis = ParseSimulationChassis(*chassis);
  }
  if (const auto* mechanisms = r.OptArray(
          "mechanisms",
          "[simulation] field 'mechanisms' must be an array of tables")) {
    out.mechanisms = ParseSimulationMechanisms(*mechanisms, motor_masters);
  }
  r.MarkVisited("start_pose");
  r.MarkVisited("mujoco");
  r.Finish();
  out.start_pose = ParseSimulationStartPose(root);
  out.mujoco = ParseSimulationMujoco(*sim, paths_resolved);
}

}  // namespace talos::config::internal
