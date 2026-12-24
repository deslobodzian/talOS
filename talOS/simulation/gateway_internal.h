#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/schedule.h"
#include "talOS/events/manifest.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/gamepad.h"
#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/schedules.h"

namespace talos::simulation::internal {

inline constexpr const char* kNodeName = "sim_gateway";

// Parsed command-line options for RunSimGateway.
struct GatewayArgs {
  bool describe{false};
  bool physics{false};
  double duration_s{0.0};
  std::vector<driver_station::SchedulePhase> phases;
  std::vector<driver_station::JoystickEvent> joysticks;
  std::vector<FaultEvent> faults;
  std::vector<PushEvent> pushes;
  driver_station::Alliance alliance{driver_station::Alliance::kBlue};
  uint64_t session_id{0};
  // Where a harness writes the node-clock time the schedules count from;
  // unset, they count from the loop's start.
  std::optional<std::string> schedule_start_file;
  hardware::sim::PhysicsOptions options;
  hardware::sim::PlantPerturbations perturbations;
  std::optional<std::string> sim_scene_out;
  GamepadConfig gamepad;
  std::optional<uint16_t> sim_ds_port;
  std::optional<std::string> sim_ds_port_file;
  // --start-pose's pose; unset, the config's or the default applies.
  std::optional<config::SimulationStartPose> start_pose_flag;
  const char* config_path{nullptr};
  // 0 until a flag sets one; unset, the config's port applies.
  uint16_t port_flag{0};
  uint16_t remote_port_flag{0};
};

// Parses and validates CLI flags for RunSimGateway. Throws
// std::invalid_argument on bad syntax, out-of-range values, or inconsistent
// flag combinations.
GatewayArgs ParseGatewayArgs(int argc, char** argv,
                             const GatewayProgramInfo& program,
                             const GatewayExtension* extension);

// Builds the gateway's topic manifest: /sim/state and /sim/state/chassis under
// --physics, followed by the extension's validated SENDER topics.
event::Manifest BuildGatewayManifest(bool physics,
                                     const event::Manifest& extension_topics);

// Validates and resolves each extension topic's ring slot count
// (GatewayExtension::TopicSlots), mapping 0 to MAX_SLOTS.
std::vector<uint32_t> ValidateExtensionSlots(const GatewayExtension* extension,
                                             const event::Manifest& topics);

// Writes the --describe JSON description for `manifest` and `extension_slots`
// to stdout; returns 0 on success or 1 on stream error.
int DescribeGateway(std::string_view target, const event::Manifest& manifest,
                    const std::vector<uint32_t>& extension_slots);

// Transfers [simulation] sub-models (motor types, home switches, hard stops,
// swerve geometry, battery + perturbations, noise, chassis dynamics, and
// mechanism inertia) from `robot_config` / `hw_config` onto `physics_backend`
// before Reconfigure.
void ConfigurePhysicsBackend(
    const config::RobotConfig& robot_config, const hardware::Config& hw_config,
    const hardware::sim::PlantPerturbations& perturbations,
    hardware::sim::PhysicsSimBackend& physics_backend);

// Prints the startup backend and start-pose diagnostic line to stderr.
void PrintBackendBanner(bool physics, std::string_view backend_name,
                        const hardware::sim::PhysicsOptions& options,
                        std::string_view start_pose_source, bool sleeping);

}  // namespace talos::simulation::internal
