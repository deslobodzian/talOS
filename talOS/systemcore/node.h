#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "bridge/bridge_status_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/introspection/describe.h"
#include "talOS/systemcore/hal_interface.h"

namespace talos::systemcore {

// Roster name matches hardware_node so launcher supervision, two-phase
// quiesce, and graph lint treat systemcore_node identically to the UDP bridge.
inline constexpr const char* kNodeName = "hardware_node";
inline constexpr const char* kNodeTarget = "//talOS/systemcore:hardware_node";

struct ProbeMotorOverride {
  uint8_t can_id{0};
  std::string can_bus;
};

struct SystemCoreNodeOptions {
  uint64_t session_id{0};
  bool simulation{false};
  std::string log_path;
  uint64_t log_max_bytes{0};
  std::chrono::nanoseconds log_window{0};
  // Optional standalone 1-Kraken read-only probe override (forces
  // commissioned = false) for bench testing without editing robot.toml.
  std::optional<ProbeMotorOverride> probe_motor;
  // Prints concise periodic DS + joystick + motor/sensor telemetry to stdout.
  bool print_status{false};
};

// Native SystemCore hardware node running `talos::hardware::Gateway` in-process
// alongside WPILib 2027 HAL (MrcLib) and Phoenix 6:
//   - Connects directly to WPILib HAL (MrcLib) so the Driver Station shows
//     "Robot Code" and selectable op modes, and publishes
//     /hw/state/driver_station.
//   - Enforces per-subsystem device ownership, identity, replay protection, and
//     owner timeouts (`hardware::MergeOwner`) on /hw/request/<subsystem>.
//   - Runs `talos::hardware::Gateway` safety gates (commissioning, DS + kernel
//     `/dev/mrccan/enabledro` enable, command timeouts, demand clamping, fault
//     isolation, and device reset restoration) over the SystemCore Phoenix 6
//     backend, publishing /hw/state, /hw/command, and /hw/status.
class SystemCoreNode {
 public:
  SystemCoreNode(config::RobotConfig robot_config,
                 std::unique_ptr<SystemCoreHal> hal,
                 SystemCoreNodeOptions options = {});
  ~SystemCoreNode();

  SystemCoreNode(const SystemCoreNode&) = delete;
  SystemCoreNode& operator=(const SystemCoreNode&) = delete;

  // Answers `--describe` without opening IPC, HAL, or CAN resources.
  introspect::Description Describe();

  // Initializes HAL, configures devices via Gateway, and opens IPC, event log,
  // and node registry.
  bool Open();

  // Executes one deterministic poll/merge/gateway/publish step at `now_us`.
  void Tick(uint64_t now_us);

  // Runs the realtime loop at LoopTier::kBridge until stopped or `duration_s`
  // elapses (0 runs until SIGINT/SIGTERM).
  int Run(int duration_s = 0);

  // Disables Gateway, neutralizes motors, shuts down HAL, and marks the
  // registry slot quiesced.
  void Close();

  uint64_t states_published() const;
  uint64_t commands_accepted() const;
  uint64_t ds_packets_published() const;
  uint64_t identity_rejected() const;
  uint64_t ownership_rejected() const;
  const hardware::State& last_state() const;
  const driver_station::DriverStationData& last_ds() const;
  bridge::BridgeStatus Status(uint64_t now_us) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

int RunSystemCoreNodeMain(int argc, char** argv);

}  // namespace talos::systemcore
