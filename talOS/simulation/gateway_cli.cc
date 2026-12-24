#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "geometry/geometry_descriptor.h"
#include "geometry/geometry_generated.h"
#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/schedule.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/simulation/gateway_internal.h"
#include "talOS/simulation/schedules.h"

namespace {

namespace ds = talos::driver_station;

constexpr const char* kUsage =
    "usage: sim_gateway --config PATH [--physics "
    "[--start-pose X_M,Y_M,YAW_RAD] [--wheel-radius-error FRAC] "
    "[--wheel-slip-gain G] [--gyro-drift-radps R] "
    "[--friction-scale S] [--mass-scale S] [--cg-offset-m DX,DY,DZ] "
    "[--wheel-radius-scale S] [--battery-voltage-offset-v V] "
    "[--battery-resistance-scale S]] [--sim-scene-out PATH] [--duration-s N] "
    "[--mode-schedule mode:seconds,...] [--alliance blue|red] "
    "[--joystick-schedule 'time:axes=...;buttons=MASK;pov=DEG|...'] "
    "[--fault-schedule 'start:end:kind:target[:volts]|...'] "
    "[--push-schedule 'start:end:fx_n:fy_n:torque_nm|...'] "
    "[--schedule-start-file PATH] [--gamepad none|auto|PATH] "
    "[--sim-ds-port PORT] [--sim-ds-port-file PATH] [--port N] "
    "[--remote-port N] [--session-id N]";

constexpr double kMaxWheelRadiusErrorFrac = 0.5;
constexpr double kMaxBatteryVoltageV = 16.0;
constexpr std::size_t kNumberBufferBytes = 32;

// Shared-memory slot contracts (geometry.OdometrySample, sim.ChassisPose).
static_assert(sizeof(::geometry::OdometrySample) == 56);
static_assert(sizeof(::sim::ChassisPose) == 104);

// Each value parser takes the flag it parses for, so a refusal names it.
double FiniteNumber(std::string_view flag, std::string_view text) {
  const std::optional<double> value = ds::ParseFiniteDecimal(text);
  if (!value) {
    throw std::invalid_argument(
        std::string{flag} +
        " must be a finite decimal number: " + std::string{text});
  }
  return *value;
}

talos::config::SimulationStartPose StartPose(const std::string& text) {
  constexpr std::string_view kFlag = "--start-pose";
  const auto first = text.find(',');
  const auto second =
      first == std::string::npos ? first : text.find(',', first + 1);
  if (first == std::string::npos || second == std::string::npos ||
      text.find(',', second + 1) != std::string::npos) {
    throw std::invalid_argument("--start-pose needs X_M,Y_M,YAW_RAD");
  }
  return {
      .x_m = FiniteNumber(kFlag, text.substr(0, first)),
      .y_m = FiniteNumber(kFlag, text.substr(first + 1, second - first - 1)),
      .yaw_rad = FiniteNumber(kFlag, text.substr(second + 1))};
}

double PositiveScale(std::string_view flag, const std::string& text) {
  const double value = FiniteNumber(flag, text);
  if (!(value > 0.0)) {
    throw std::invalid_argument(std::string{flag} +
                                " must be finite and positive: " + text);
  }
  return value;
}

std::array<double, 3> CgOffset(const std::string& text) {
  constexpr std::string_view kFlag = "--cg-offset-m";
  const auto first = text.find(',');
  const auto second =
      first == std::string::npos ? first : text.find(',', first + 1);
  if (first == std::string::npos || second == std::string::npos ||
      text.find(',', second + 1) != std::string::npos) {
    throw std::invalid_argument("--cg-offset-m needs DX,DY,DZ");
  }
  return {FiniteNumber(kFlag, text.substr(0, first)),
          FiniteNumber(kFlag, text.substr(first + 1, second - first - 1)),
          FiniteNumber(kFlag, text.substr(second + 1))};
}

std::string Shortest(double value) {
  std::array<char, kNumberBufferBytes> text{};
  const auto result =
      std::to_chars(text.data(), text.data() + text.size(), value);
  return {text.data(), result.ptr};
}

double DurationSeconds(const std::string& text) {
  const double value = FiniteNumber("--duration-s", text);
  if (value < 0.0 || std::signbit(value)) {
    throw std::invalid_argument("--duration-s must be finite and nonnegative");
  }
  return value;
}

}  // namespace

namespace talos::simulation::internal {

GatewayArgs ParseGatewayArgs(int argc, char** argv,
                             const GatewayProgramInfo& program,
                             const GatewayExtension* extension) {
  GatewayArgs args;
  bool saw_sim = false;
  bool physics_options = false;
  // An extension configures the physics backend, so it implies --physics.
  args.physics = program.physics_only || extension != nullptr;
  if (argc < 0 || (argc > 1 && argv == nullptr)) {
    throw std::invalid_argument(kUsage);
  }
  const auto require_value = [&](int& index, const char* flag) {
    if (index + 1 >= argc || argv[index + 1] == nullptr) {
      throw std::invalid_argument(std::string{flag} + " needs a value\n" +
                                  kUsage);
    }
    const std::string value{argv[++index]};
    if (value.empty()) {
      throw std::invalid_argument(std::string{flag} + " must not be empty");
    }
    return value;
  };
  // The schedule parsers are shared with tests and harnesses and do not know
  // the flag; a refusal names it here.
  const auto parse_schedule = [&](int& index, const char* flag,
                                  const auto& parse) {
    const std::string value = require_value(index, flag);
    try {
      return parse(value);
    } catch (const std::invalid_argument& e) {
      throw std::invalid_argument(std::string{flag} + ": " + e.what());
    }
  };
  for (int i = 1; i < argc; ++i) {
    if (argv[i] == nullptr) {
      throw std::invalid_argument(kUsage);
    }
    const std::string arg{argv[i]};
    if (arg == "--describe") {
      args.describe = true;
      continue;
    }
    if (arg == "--sim") {
      saw_sim = true;
      continue;
    }
    if (arg == "--physics") {
      args.physics = true;
    } else if (arg == "--start-pose") {
      physics_options = true;
      args.start_pose_flag = StartPose(require_value(i, "--start-pose"));
    } else if (arg == "--wheel-radius-error") {
      physics_options = true;
      args.options.wheel_radius_error_frac = FiniteNumber(
          "--wheel-radius-error", require_value(i, "--wheel-radius-error"));
      if (args.options.wheel_radius_error_frac <= -kMaxWheelRadiusErrorFrac ||
          args.options.wheel_radius_error_frac >= kMaxWheelRadiusErrorFrac) {
        throw std::invalid_argument(
            "--wheel-radius-error must be > -0.5 and < 0.5");
      }
    } else if (arg == "--wheel-slip-gain") {
      physics_options = true;
      args.options.wheel_slip_gain = FiniteNumber(
          "--wheel-slip-gain", require_value(i, "--wheel-slip-gain"));
      if (args.options.wheel_slip_gain < 0.0) {
        throw std::invalid_argument("--wheel-slip-gain must be nonnegative");
      }
    } else if (arg == "--gyro-drift-radps") {
      physics_options = true;
      args.options.gyro_drift_radps = FiniteNumber(
          "--gyro-drift-radps", require_value(i, "--gyro-drift-radps"));
    } else if (arg == "--friction-scale") {
      physics_options = true;
      args.perturbations.friction_scale = PositiveScale(
          "--friction-scale", require_value(i, "--friction-scale"));
    } else if (arg == "--mass-scale") {
      physics_options = true;
      args.perturbations.mass_scale =
          PositiveScale("--mass-scale", require_value(i, "--mass-scale"));
    } else if (arg == "--cg-offset-m") {
      physics_options = true;
      const auto cg = CgOffset(require_value(i, "--cg-offset-m"));
      args.perturbations.cg_offset_x_m = cg[0];
      args.perturbations.cg_offset_y_m = cg[1];
      args.perturbations.cg_offset_z_m = cg[2];
    } else if (arg == "--wheel-radius-scale") {
      physics_options = true;
      args.perturbations.wheel_radius_scale = PositiveScale(
          "--wheel-radius-scale", require_value(i, "--wheel-radius-scale"));
    } else if (arg == "--battery-voltage-offset-v") {
      physics_options = true;
      args.perturbations.battery_voltage_offset_v =
          FiniteNumber("--battery-voltage-offset-v",
                       require_value(i, "--battery-voltage-offset-v"));
    } else if (arg == "--battery-resistance-scale") {
      physics_options = true;
      args.perturbations.battery_resistance_scale =
          PositiveScale("--battery-resistance-scale",
                        require_value(i, "--battery-resistance-scale"));
    } else if (arg == "--sim-scene-out") {
      args.sim_scene_out = require_value(i, "--sim-scene-out");
    } else if (arg == "--gamepad") {
      args.gamepad = ParseGamepadSpec(require_value(i, "--gamepad"));
    } else if (arg == "--sim-ds-port") {
      args.sim_ds_port = talos::config::ParsePortFlag(
          "--sim-ds-port", require_value(i, "--sim-ds-port"),
          /*allow_zero=*/true);
    } else if (arg == "--sim-ds-port-file") {
      const std::string path = require_value(i, "--sim-ds-port-file");
      if (path.find('\0') != std::string::npos) {
        throw std::invalid_argument(
            "--sim-ds-port-file must not contain NUL bytes");
      }
      args.sim_ds_port_file = path;
    } else if (arg == "--session-id") {
      args.session_id = talos::config::ParseUint64Flag(
          "--session-id", require_value(i, "--session-id"));
    } else if (arg == "--schedule-start-file") {
      args.schedule_start_file = require_value(i, "--schedule-start-file");
    } else if (arg == "--port") {
      args.port_flag =
          talos::config::ParsePortFlag("--port", require_value(i, "--port"));
    } else if (arg == "--remote-port") {
      args.remote_port_flag = talos::config::ParsePortFlag(
          "--remote-port", require_value(i, "--remote-port"));
    } else if (arg == "--duration-s") {
      args.duration_s = DurationSeconds(require_value(i, "--duration-s"));
    } else if (arg == "--mode-schedule") {
      args.phases = parse_schedule(i, "--mode-schedule", ds::ParseModeSchedule);
    } else if (arg == "--joystick-schedule") {
      args.joysticks =
          parse_schedule(i, "--joystick-schedule", ds::ParseJoystickSchedule);
    } else if (arg == "--fault-schedule") {
      physics_options = true;
      args.faults = parse_schedule(i, "--fault-schedule", ParseFaults);
    } else if (arg == "--push-schedule") {
      physics_options = true;
      args.pushes = parse_schedule(i, "--push-schedule", ParsePushes);
    } else if (arg == "--alliance") {
      const std::string value = require_value(i, "--alliance");
      if (value == "blue") {
        args.alliance = ds::Alliance::kBlue;
      } else if (value == "red") {
        args.alliance = ds::Alliance::kRed;
      } else {
        throw std::invalid_argument("--alliance must be blue or red: " + value);
      }
    } else if (arg == "--config") {
      require_value(i, "--config");
      args.config_path = argv[i];
    } else {
      throw std::invalid_argument("unknown argument " + arg + "\n" + kUsage);
    }
  }
  if (saw_sim && !args.describe) {
    throw std::invalid_argument(kUsage);
  }
  if (physics_options && !args.physics) {
    throw std::invalid_argument(
        std::string{"physics options require --physics\n"} + kUsage);
  }
  if (!args.pushes.empty() &&
      (extension == nullptr || !extension->SupportsPush())) {
    throw std::invalid_argument(
        "--push-schedule needs a rigid-body gateway (MuJoCo)");
  }
  if (args.port_flag != 0 && args.remote_port_flag != 0 &&
      args.port_flag == args.remote_port_flag) {
    throw std::invalid_argument(
        "simulator --port and --remote-port must differ");
  }
  if (args.sim_ds_port && *args.sim_ds_port != 0 &&
      (*args.sim_ds_port == args.port_flag ||
       *args.sim_ds_port == args.remote_port_flag)) {
    throw std::invalid_argument(
        "simulator --sim-ds-port must differ from --port and --remote-port");
  }
  if (extension == nullptr && !args.describe) {
    if (args.perturbations.cg_offset_x_m != 0.0 ||
        args.perturbations.cg_offset_y_m != 0.0) {
      throw std::invalid_argument(
          "--cg-offset-m: X/Y CG offsets are not modeled by analytic "
          "--physics (only Z offset on [simulation.chassis] is supported)");
    }
    if (args.config_path != nullptr &&
        (args.perturbations.mass_scale != 1.0 ||
         args.perturbations.friction_scale != 1.0 ||
         args.perturbations.cg_offset_z_m != 0.0)) {
      const auto robot_config =
          talos::config::ParseRobotConfig(args.config_path);
      if (args.perturbations.mass_scale != 1.0 &&
          !robot_config.simulation.chassis &&
          robot_config.simulation.mechanisms.empty()) {
        throw std::invalid_argument(
            "--mass-scale requires [simulation.chassis] or "
            "[[simulation.mechanisms]] under analytic --physics");
      }
      if (args.perturbations.friction_scale != 1.0) {
        const bool has_chassis_traction =
            robot_config.simulation.chassis &&
            robot_config.simulation.chassis->traction_coefficient.value_or(
                0.0) > 0.0;
        const bool has_mech_friction = std::any_of(
            robot_config.simulation.mechanisms.begin(),
            robot_config.simulation.mechanisms.end(), [](const auto& m) {
              return m.static_friction_nm > 0.0 ||
                     m.viscous_damping_nm_per_radps > 0.0;
            });
        if (!has_chassis_traction && !has_mech_friction) {
          throw std::invalid_argument(
              "--friction-scale requires positive "
              "[simulation.chassis].traction_coefficient or mechanism "
              "friction/damping under analytic --physics");
        }
      }
      if (args.perturbations.cg_offset_z_m != 0.0) {
        if (!robot_config.simulation.chassis) {
          throw std::invalid_argument(
              "--cg-offset-m Z offset requires [simulation.chassis] under "
              "analytic --physics");
        }
        if (robot_config.simulation.chassis->cg_height_m +
                args.perturbations.cg_offset_z_m <
            0.0) {
          throw std::invalid_argument(
              "--cg-offset-m: resulting chassis cg_height_m must be "
              "nonnegative");
        }
      }
    }
  }
  return args;
}

event::Manifest BuildGatewayManifest(bool physics,
                                     const event::Manifest& extension_topics) {
  event::Manifest manifest;
  if (physics) {
    manifest.push_back({
        .id = 0,
        .kind = event::SourceKind::SENDER,
        .name = ::sim::topics::kState,
        .message_bytes = sizeof(::geometry::OdometrySample),
        .alignment = alignof(::geometry::OdometrySample),
        .schema = schema::Of<::geometry::OdometrySample>(),
    });
    manifest.push_back({
        .id = 1,
        .kind = event::SourceKind::SENDER,
        .name = ::sim::topics::kChassis,
        .message_bytes = sizeof(::sim::ChassisPose),
        .alignment = alignof(::sim::ChassisPose),
        .schema = schema::Of<::sim::ChassisPose>(),
    });
  }
  if (manifest.size() + extension_topics.size() >
      introspect::kMaxSourcesPerNode) {
    throw std::invalid_argument(
        "sim_gateway: " +
        std::to_string(manifest.size() + extension_topics.size()) +
        " topics, more than the " +
        std::to_string(introspect::kMaxSourcesPerNode) +
        " a registry row holds");
  }
  for (const auto& topic : extension_topics) {
    if (topic.name.empty()) {
      throw std::invalid_argument(
          "sim_gateway: extension topic name must not be empty");
    }
    if (topic.name.size() > event::MAX_SOURCE_NAME) {
      throw std::invalid_argument("sim_gateway: extension topic " + topic.name +
                                  " exceeds maximum name length " +
                                  std::to_string(event::MAX_SOURCE_NAME));
    }
    if (topic.kind != event::SourceKind::SENDER) {
      throw std::invalid_argument("sim_gateway: extension topic " + topic.name +
                                  " must have kind SENDER");
    }
    for (const auto& earlier : manifest) {
      if (earlier.name == topic.name) {
        throw std::invalid_argument("sim_gateway: topic " + topic.name +
                                    " is declared twice");
      }
    }
    manifest.push_back(topic);
    manifest.back().id = static_cast<uint16_t>(manifest.size() - 1);
  }
  return manifest;
}

std::vector<uint32_t> ValidateExtensionSlots(const GatewayExtension* extension,
                                             const event::Manifest& topics) {
  if (extension == nullptr) return {};
  std::vector<uint32_t> slots;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    const uint32_t ring = extension->TopicSlots(i);
    if (ring != 0 &&
        (ring < 2 || ring > MAX_SLOTS || !std::has_single_bit(ring))) {
      throw std::invalid_argument(
          "sim_gateway: topic " + topics[i].name + " declares a ring of " +
          std::to_string(ring) + " slots; RTMS needs a power of two in [2, " +
          std::to_string(MAX_SLOTS) + "]");
    }
    slots.push_back(ring == 0 ? static_cast<uint32_t>(MAX_SLOTS) : ring);
  }
  return slots;
}

int DescribeGateway(std::string_view target, const event::Manifest& manifest,
                    const std::vector<uint32_t>& extension_slots) {
  introspect::Description description = introspect::DescribeManifest(
      kNodeName, std::string{target}, manifest, MAX_SLOTS);
  const std::size_t first = description.sources.size() - extension_slots.size();
  for (std::size_t i = 0; i < extension_slots.size(); ++i) {
    description.sources[first + i].slots = extension_slots[i];
  }
  std::cout << introspect::DescribeToJson(description) << std::flush;
  return std::cout ? 0 : 1;
}

void ConfigurePhysicsBackend(
    const config::RobotConfig& robot_config, const hardware::Config& hw_config,
    const hardware::sim::PlantPerturbations& perturbations,
    hardware::sim::PhysicsSimBackend& physics_backend) {
  std::vector<hardware::sim::HomeSwitch> home_switches;
  home_switches.reserve(hw_config.digital_inputs.size());
  for (const auto& input : hw_config.digital_inputs) {
    const auto& sim = input.sim_home_switch;
    if (sim.motor.empty()) continue;
    home_switches.push_back({.input = input.name.str(),
                             .motor = sim.motor,
                             .closed_at_rot = sim.closed_at_rot,
                             .closed_above = sim.closed_above,
                             .closed_reads = sim.closed_reads});
  }
  std::vector<hardware::sim::SwerveModuleSpec> swerve_modules;
  swerve_modules.reserve(robot_config.simulation.swerve_modules.size());
  for (const auto& m : robot_config.simulation.swerve_modules) {
    swerve_modules.push_back(
        {.drive = m.drive, .steer = m.steer, .x_m = m.x_m, .y_m = m.y_m});
  }
  std::vector<hardware::sim::HardStop> hard_stops;
  hard_stops.reserve(robot_config.simulation.hard_stops.size());
  for (const auto& stop : robot_config.simulation.hard_stops) {
    hard_stops.push_back({.motor = stop.motor,
                          .min_rot = stop.min_rot,
                          .max_rot = stop.max_rot});
  }
  std::optional<hardware::sim::BatteryModel> battery_model;
  if (robot_config.simulation.battery) {
    const auto& b = *robot_config.simulation.battery;
    battery_model = hardware::sim::BatteryModel{
        .nominal_voltage_v = b.nominal_voltage_v,
        .internal_resistance_ohm = b.internal_resistance_ohm,
        .base_current_a = b.base_current_a,
        .brownout_voltage_v = b.brownout_voltage_v,
        .brownout_disables_outputs = b.brownout_disables_outputs,
        .brownout_recovery_voltage_v = b.brownout_recovery_voltage_v,
    };
  }
  if (perturbations.battery_voltage_offset_v != 0.0 ||
      perturbations.battery_resistance_scale != 1.0) {
    if (!battery_model) {
      battery_model.emplace();
    }
    battery_model->nominal_voltage_v =
        std::clamp(battery_model->nominal_voltage_v +
                       perturbations.battery_voltage_offset_v,
                   0.0, kMaxBatteryVoltageV);
    battery_model->internal_resistance_ohm *=
        perturbations.battery_resistance_scale;
  }
  std::optional<hardware::sim::NoiseModel> noise_model;
  if (robot_config.simulation.noise) {
    const auto& n = *robot_config.simulation.noise;
    noise_model = hardware::sim::NoiseModel{
        .seed = n.seed,
        .can_status_jitter_us = n.can_status_jitter_us,
        .gyro_rate_noise_radps = n.gyro_rate_noise_radps,
        .gyro_bias_walk_radps_per_sqrt_s = n.gyro_bias_walk_radps_per_sqrt_s,
        .encoder_position_noise_rot = n.encoder_position_noise_rot,
        .encoder_velocity_noise_rps = n.encoder_velocity_noise_rps,
    };
  }
  std::optional<hardware::sim::ChassisDynamics> chassis_dynamics;
  if (robot_config.simulation.chassis) {
    const auto& c = *robot_config.simulation.chassis;
    const double raw_moi = c.moment_of_inertia_kg_m2.value_or(0.0);
    const double raw_traction = c.traction_coefficient.value_or(0.0);
    const double scaled_cg_z = c.cg_height_m + perturbations.cg_offset_z_m;
    if (!std::isfinite(scaled_cg_z) || scaled_cg_z < 0.0) {
      throw std::invalid_argument(
          "--cg-offset-m: resulting chassis cg_height_m must be nonnegative");
    }
    chassis_dynamics = hardware::sim::ChassisDynamics{
        .mass_kg = c.mass_kg * perturbations.mass_scale,
        .moment_of_inertia_kg_m2 =
            raw_moi > 0.0 ? raw_moi * perturbations.mass_scale : 0.0,
        .traction_coefficient =
            raw_traction > 0.0 ? raw_traction * perturbations.friction_scale
                               : 0.0,
        .cg_height_m = scaled_cg_z,
    };
  }
  std::vector<hardware::sim::MechanismSpec> mechanisms;
  mechanisms.reserve(robot_config.simulation.mechanisms.size());
  for (const auto& mech : robot_config.simulation.mechanisms) {
    mechanisms.push_back({
        .motor = mech.motor,
        .inertia_kg_m2 = mech.inertia_kg_m2 * perturbations.mass_scale,
        .load = mech.load == config::SimulationLoadKind::kFlywheel
                    ? hardware::sim::LoadKind::kFlywheel
                    : hardware::sim::LoadKind::kRoller,
        .viscous_damping_nm_per_radps =
            mech.viscous_damping_nm_per_radps * perturbations.friction_scale,
        .static_friction_nm =
            mech.static_friction_nm * perturbations.friction_scale,
    });
  }

  physics_backend.SetLocalMotorTypes(hw_config);
  physics_backend.SetHomeSwitches(std::move(home_switches));
  physics_backend.SetHardStops(std::move(hard_stops));
  if (!swerve_modules.empty()) {
    physics_backend.SetSwerveModules(std::move(swerve_modules));
  }
  if (battery_model) {
    physics_backend.SetBatteryModel(*battery_model);
  }
  if (noise_model) {
    physics_backend.SetNoiseModel(*noise_model);
  }
  if (chassis_dynamics) {
    physics_backend.SetChassisDynamics(*chassis_dynamics);
  }
  if (!mechanisms.empty()) {
    physics_backend.SetMechanisms(std::move(mechanisms));
  }
}

void PrintBackendBanner(bool physics, std::string_view backend_name,
                        const hardware::sim::PhysicsOptions& options,
                        std::string_view start_pose_source, bool sleeping) {
  if (physics) {
    // Shortest round-trip text, so the line repeats the pose exactly.
    const std::string pose = Shortest(options.start_x_m) + "," +
                             Shortest(options.start_y_m) + "," +
                             Shortest(options.start_yaw_rad);
    std::fprintf(stderr, "sim_gateway: backend=%.*s start_pose=%s (%.*s)%s\n",
                 static_cast<int>(backend_name.size()), backend_name.data(),
                 pose.c_str(), static_cast<int>(start_pose_source.size()),
                 start_pose_source.data(), sleeping ? " sleeping=on" : "");
  } else {
    std::fprintf(stderr, "sim_gateway: backend=%.*s\n",
                 static_cast<int>(backend_name.size()), backend_name.data());
  }
}

}  // namespace talos::simulation::internal
