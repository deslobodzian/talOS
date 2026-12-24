#include "frc/autonomous/swerve_dynamics_config.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/swerve_dynamics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/config.h"

namespace frc::autonomous {
namespace {

struct ParsedModuleSpec {
  double x_m = 0.0;
  double y_m = 0.0;
  std::optional<double> wheel_radius_m;
  std::string drive_motor;
};

const talos::hardware::MotorConfig* FindSubsystemMotor(
    const talos::config::RobotConfig& config,
    const talos::hardware::Devices& devices, std::string_view name) noexcept {
  for (const auto& motor : config.hardware.motors) {
    if (motor.name != name) continue;
    if (std::ranges::find(devices.motors, motor.id) != devices.motors.end()) {
      return &motor;
    }
  }
  return nullptr;
}

frc::trajectory::DriveMotorSpec MakeDriveMotorSpec(
    talos::hardware::MotorType type, bool foc) {
  const auto from_dc = [](talos::dynamics::DcMotorSpec dc) {
    frc::trajectory::DriveMotorSpec spec{};
    spec.free_speed_rps_at_12v = dc.free_speed_rps_at_12v;
    spec.stall_current_a_at_12v = dc.stall_current_a_at_12v;
    spec.free_current_a_at_12v = dc.free_current_a_at_12v;
    spec.stall_torque_nm_at_12v = dc.stall_torque_nm_at_12v;
    return spec;
  };
  switch (type) {
    case talos::hardware::MotorType::kKrakenX60:
      return foc ? frc::trajectory::DriveMotorSpec::KrakenX60Foc()
                 : frc::trajectory::DriveMotorSpec::KrakenX60();
    case talos::hardware::MotorType::kKrakenX44:
      return foc ? frc::trajectory::DriveMotorSpec::KrakenX44Foc()
                 : frc::trajectory::DriveMotorSpec::KrakenX44();
    case talos::hardware::MotorType::kFalcon500:
      return frc::trajectory::DriveMotorSpec::Falcon500();
    case talos::hardware::MotorType::kMinion:
      return from_dc(talos::dynamics::DcMotorSpec::Minion());
    case talos::hardware::MotorType::kNeo:
      return from_dc(talos::dynamics::DcMotorSpec::Neo());
    case talos::hardware::MotorType::kNeo550:
      return from_dc(talos::dynamics::DcMotorSpec::Neo550());
    case talos::hardware::MotorType::kVortex:
      return from_dc(talos::dynamics::DcMotorSpec::NeoVortex());
  }
  throw std::invalid_argument(
      "LoadSwerveDynamicsFromConfig: unknown drivetrain motor_type");
}

}  // namespace

std::optional<frc::trajectory::SwerveDynamicModel> LoadSwerveDynamicsFromConfig(
    const talos::config::RobotConfig& config) {
  using frc::trajectory::SwerveDynamicModel;

  if (!config.simulation.chassis.has_value()) {
    return std::nullopt;
  }
  const toml::table* dt_tbl =
      talos::config::GetSubsystemTable(config, "drivetrain");
  const talos::hardware::Devices* dt_devices = config.GetDevices("drivetrain");
  if (dt_tbl == nullptr || dt_devices == nullptr ||
      dt_devices->motors.empty()) {
    return std::nullopt;
  }

  double wheel_radius_m = config.simulation.wheel_radius_m;
  std::vector<ParsedModuleSpec> modules;
  if (const toml::table* geom_tbl = (*dt_tbl)["geometry"].as_table()) {
    if (const toml::node* wr = (*geom_tbl)["wheel_radius_m"].node()) {
      const auto val = wr->value<double>();
      if (!val.has_value() || !std::isfinite(*val) || *val <= 0.0) {
        throw std::invalid_argument(
            "LoadSwerveDynamicsFromConfig: [subsystems.drivetrain.geometry] "
            "wheel_radius_m must be finite and positive");
      }
      wheel_radius_m = *val;
    }
    if (const toml::array* arr = (*geom_tbl)["modules"].as_array()) {
      modules.reserve(arr->size());
      for (std::size_t i = 0; i < arr->size(); ++i) {
        const toml::table* mt = (*arr)[i].as_table();
        if (mt == nullptr) {
          throw std::invalid_argument(
              "LoadSwerveDynamicsFromConfig: [subsystems.drivetrain.geometry] "
              "modules[" +
              std::to_string(i) + "] must be a table");
        }
        const auto x = (*mt)["x_m"].value<double>();
        const auto y = (*mt)["y_m"].value<double>();
        if (!x.has_value() || !y.has_value() || !std::isfinite(*x) ||
            !std::isfinite(*y)) {
          throw std::invalid_argument(
              "LoadSwerveDynamicsFromConfig: [subsystems.drivetrain.geometry] "
              "modules[" +
              std::to_string(i) + "] must define finite x_m and y_m");
        }
        ParsedModuleSpec mod{.x_m = *x, .y_m = *y};
        if (const toml::node* mwr = (*mt)["wheel_radius_m"].node()) {
          const auto val = mwr->value<double>();
          if (!val.has_value() || !std::isfinite(*val) || *val <= 0.0) {
            throw std::invalid_argument(
                "LoadSwerveDynamicsFromConfig: [subsystems.drivetrain.geometry]"
                " modules[" +
                std::to_string(i) +
                "].wheel_radius_m must be finite and positive");
          }
          mod.wheel_radius_m = val;
        }
        if (const auto drv = (*mt)["drive"].value<std::string>()) {
          mod.drive_motor = *drv;
        }
        modules.push_back(std::move(mod));
      }
    }
  }
  if (modules.empty() && !config.simulation.swerve_modules.empty()) {
    modules.reserve(config.simulation.swerve_modules.size());
    for (const auto& sm : config.simulation.swerve_modules) {
      modules.push_back(ParsedModuleSpec{
          .x_m = sm.x_m,
          .y_m = sm.y_m,
          .drive_motor = sm.drive,
      });
    }
  }

  constexpr std::size_t kMinSwerveModules = 3;
  if (modules.size() < kMinSwerveModules ||
      modules.size() > SwerveDynamicModel::kMaxModules) {
    return std::nullopt;
  }
  if (!std::isfinite(wheel_radius_m) || wheel_radius_m <= 0.0) {
    return std::nullopt;
  }

  std::vector<const talos::hardware::MotorConfig*> drive_motors;
  bool any_named_drive = false;
  for (const ParsedModuleSpec& mod : modules) {
    if (mod.drive_motor.empty()) continue;
    any_named_drive = true;
    const auto* motor =
        FindSubsystemMotor(config, *dt_devices, mod.drive_motor);
    if (motor == nullptr) {
      throw std::invalid_argument(
          "LoadSwerveDynamicsFromConfig: drivetrain module references unknown "
          "drive motor '" +
          mod.drive_motor + "'");
    }
    drive_motors.push_back(motor);
  }
  if (!any_named_drive) {
    for (const auto& motor : config.hardware.motors) {
      if (std::ranges::find(dt_devices->motors, motor.id) ==
          dt_devices->motors.end()) {
        continue;
      }
      if (motor.name.view().find("drive") != std::string_view::npos) {
        drive_motors.push_back(&motor);
      }
    }
  }
  if (drive_motors.empty()) {
    return std::nullopt;
  }

  SwerveDynamicModel model{};
  const auto& chassis = *config.simulation.chassis;
  model.mass_kg = chassis.mass_kg;
  if (chassis.moment_of_inertia_kg_m2.has_value()) {
    model.moment_of_inertia_kg_m2 = *chassis.moment_of_inertia_kg_m2;
  }
  if (chassis.traction_coefficient.has_value()) {
    model.traction_coefficient = *chassis.traction_coefficient;
  }
  model.cg_height_m = chassis.cg_height_m;

  if (const toml::node* steer_node = (*dt_tbl)["max_steer_radps"].node()) {
    const auto val = steer_node->value<double>();
    if (!val.has_value() || !std::isfinite(*val) || *val <= 0.0) {
      throw std::invalid_argument(
          "LoadSwerveDynamicsFromConfig: [subsystems.drivetrain] "
          "max_steer_radps must be finite and positive");
    }
    model.max_steer_radps = *val;
  }

  model.module_count = modules.size();
  for (std::size_t i = 0; i < modules.size(); ++i) {
    model.modules[i] = {modules[i].x_m, modules[i].y_m,
                        modules[i].wheel_radius_m.value_or(wheel_radius_m)};
  }

  const talos::hardware::MotorConfig* primary = drive_motors.front();
  model.drive_motor =
      MakeDriveMotorSpec(primary->motor_type.value, primary->foc);
  // Phoenix 6 ignores RotorToSensorRatio when FeedbackSensorSource is
  // RotorSensor (kRotor), matching PhoenixBackendSim::ConfigureSimulation.
  model.drive_motor.gear_ratio =
      talos::hardware::UsesCANcoder(primary->feedback)
          ? primary->rotor_to_sensor_ratio * primary->sensor_to_mechanism_ratio
          : primary->sensor_to_mechanism_ratio;
  model.drive_motor.stator_limit_a = primary->stator_limit_a;
  model.drive_motor.supply_limit_a = primary->supply_limit_a;
  model.drive_motor.max_voltage_v = primary->max_voltage;

  double min_max_wheel_rps = 0.0;
  for (const auto* motor : drive_motors) {
    if (std::isfinite(motor->max_velocity_rps) &&
        motor->max_velocity_rps > 0.0) {
      min_max_wheel_rps =
          min_max_wheel_rps > 0.0
              ? std::min(min_max_wheel_rps, motor->max_velocity_rps)
              : motor->max_velocity_rps;
    }
  }
  if (min_max_wheel_rps > 0.0) {
    model.drive_motor.max_wheel_rps = min_max_wheel_rps;
  }

  if (const auto& battery = config.simulation.battery) {
    model.battery.nominal_voltage_v = battery->nominal_voltage_v;
    model.battery.internal_resistance_ohm = battery->internal_resistance_ohm;
    model.battery.base_current_a = battery->base_current_a;
    model.battery.brownout_voltage_v = battery->brownout_voltage_v;
  }

  model.Validate();
  return model;
}

}  // namespace frc::autonomous
