#pragma once

// Launch options, bundle manifest loading, and config-to-roster resolution.

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/session.h"
#include "talOS/launcher/session_file_worker.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/launcher/supervision_policy.h"
#include "talOS/process/durable_sync.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::launcher {

namespace naming = introspect::naming;

struct NodeSpec {
  std::string name;
  std::string target;  // e.g. "//bench/main_processor/swerve_module:node"
  std::string binary_path;
  // Forwarded unchanged to both --describe and runtime.
  std::vector<std::string> extra_args;
  bool critical{true};
  bool owns_actuators{false};
  // Set only for launcher-added studio_bridge / sim_gateway members so a
  // robot subsystem sharing either name stays an ordinary node.
  bool studio_bridge{false};
  bool sim_gateway{false};
};

// Grace wait for Studio bridge's probe after other members finish (REQ-OPS-30).
inline constexpr std::chrono::milliseconds kStudioProbeGrace{1000};

struct LauncherOptions {
  std::string config_path;
  std::string output_dir;
  uint64_t session_id{0};
  bool simulation{false};
  int duration_s{0};
  bool start_sim_gateway{false};
  std::vector<std::string> sim_gateway_args;
  bool start_studio_bridge{false};
  // Keep Studio bridge serving refusal status on phase-1 refusal until stop.
  bool serve_refusal{false};

  // Controller addressing overrides; empty/zero falls back to [robot].
  std::string remote;
  std::string local_address;
  uint16_t remote_port{0};
  uint16_t local_port{0};

  // Studio HTTP port override; unset uses [studio] http_port, 0 is ephemeral.
  std::optional<uint16_t> studio_http_port;

  // Restart budget per node in restart_window_ms; unset uses [robot].
  std::optional<int> max_restarts;
  int restart_window_ms{60000};
  int heartbeat_periods{10};
  int heartbeat_startup_grace_ms{5000};

  // Internal test/supervision seams (production uses the defaults below).
  std::chrono::milliseconds construction_timeout{
      introspect::kConstructionTimeout};
  std::map<std::string, int> spawn_failures;
  std::map<std::string, int> probe_spawn_failures;
  SupervisionClock supervision_clock{
      [] { return std::chrono::steady_clock::now(); }};
  SyncFunction sync_file{process::DurableSync};
  std::function<std::optional<uint64_t>(const std::filesystem::path&)>
      available_bytes{AvailableBytes};
  std::function<std::optional<SessionLock>(std::string& error, bool* no_room)>
      acquire_session_lock{SessionLock::Acquire};
  FlockFunction lock_session_directory{DefaultFlock};
  std::function<void(const std::filesystem::path&, std::error_code&)>
      create_session_directory{
          [](const std::filesystem::path& path, std::error_code& error) {
            std::filesystem::create_directories(path, error);
          }};
  std::function<std::uintmax_t(const std::filesystem::path&, std::error_code&)>
      remove_all{[](const std::filesystem::path& path, std::error_code& error) {
        return std::filesystem::remove_all(path, error);
      }};
  std::function<void()> session_segments_created;
  std::function<void(const std::string& member)> member_spawned;
  SessionFileWorker::Runner session_file_job{
      [](SessionFileJob, const std::function<void()>& run) { run(); }};
  std::function<void(SessionFileWorker&)> start_session_file_thread{
      [](SessionFileWorker& worker) { worker.Start(); }};

  // Allow launching with graph lint errors (refused unless `simulation`).
  bool allow_graph_errors{false};
  bool describe_only{false};
  bool check_session_lock{false};
  bool describe_as_launch{false};

  // Input replay: run only `only` fed from `replay_inputs` (REQ-OPS-14).
  std::string replay_inputs;
  std::string only;
  bool allow_capped_replay{false};

  int describe_timeout_ms{15000};
  std::chrono::milliseconds studio_probe_grace{kStudioProbeGrace};

  // Bundle metadata populated by LoadBundle from bundle_manifest.toml.
  std::string bundle_dir;
  std::string bundle_config_sha256;
  std::string bundle_git_revision;
  bool bundle_git_dirty{false};
  std::string bundle_talos_git_revision;
  bool bundle_talos_git_dirty{false};
  bool bundle_has_studio{false};
  std::string bundle_studio_webroot;

  // Target or node name -> binary path (from bundle manifest or tests).
  std::map<std::string, std::string> binary_overrides;
  // Main-repo apparent -> canonical repo map; loaded from runfiles when unset.
  std::optional<std::map<std::string, std::string>> repo_mapping;
};

// ---------------------------------------------------------------------------
// Repository mapping & bundles
// ---------------------------------------------------------------------------

using RepoMapping = std::map<std::string, std::string>;

// Parses Bazel's 3-column CSV `_repo_mapping` for main-repo entries.
RepoMapping ParseRepoMapping(std::string_view content);
// Loads `_repo_mapping` from argv0 runfiles, RUNFILES_DIR, or exe directory.
RepoMapping LoadRepoMapping(std::string_view argv0 = {});

inline constexpr std::string_view kBundleManifest = "bundle_manifest.toml";

// Loads `bundle_manifest.toml` from `options.bundle_dir` or working directory
// into `options`, returning false with `error` on an invalid/missing bundle.
bool LoadBundle(LauncherOptions& options, std::string& error);

// ---------------------------------------------------------------------------
// Roster
// ---------------------------------------------------------------------------

inline constexpr std::string_view kHardwareNodeName =
    naming::kHardwareBridgeNode;
inline constexpr std::string_view kSimGatewayName = "sim_gateway";
inline constexpr std::string_view kStudioBridgeName = "studio_bridge";
// Session file carrying the node-clock start timestamp for sim_gateway
// schedules.
inline constexpr std::string_view kSimScheduleStartFile = "sim_schedule_start";
// Static 3D scene exported by MuJoCo sim_gateway for studio_bridge
// (REQ-DEV-56).
inline constexpr std::string_view kSimSceneFile = "sim_scene.json";
// Loopback UDP port file written by sim_gateway for studio_bridge (REQ-DEV-05,
// REQ-SAFE-35).
inline constexpr std::string_view kSimDsPortFile = "sim_ds_port";

// Normalizes apparent/canonical Bazel labels (`@repo//...`, `@@canon//...`) so
// config targets match baked TALOS_NODE_TARGET and bundle manifest keys.
std::string NormalizeTargetKey(std::string_view target);
std::string NormalizeTargetKey(std::string_view target,
                               const RepoMapping& repo_mapping);

// Resolves a target or path to an executable (overrides win, else bazel-bin).
std::string ResolveBinary(
    const std::string& target_or_path,
    const std::map<std::string, std::string>& overrides = {});
std::string ResolveBinary(const std::string& target_or_path,
                          const std::map<std::string, std::string>& overrides,
                          const RepoMapping& repo_mapping);

// Builds a NodeSpec via ResolveBinary with name-keyed override fallback.
NodeSpec MakeNodeSpec(std::string_view name, const std::string& target,
                      const LauncherOptions& options,
                      bool studio_bridge = false);

// Effective controller CLI args forwarded to hardware_node's probe and runtime.
std::vector<std::string> ControllerArgs(const config::RobotConfig& config,
                                        const LauncherOptions& options);

// Effective sim_gateway port and passthrough args aligned with hardware_node
// (REQ-DEV-31).
std::vector<std::string> SimulatorArgs(const config::RobotConfig& config,
                                       const LauncherOptions& options);

bool IsSimulatorPortArg(std::string_view arg);
bool HasSimulatorScheduleStartArg(const std::vector<std::string>& args);
bool HasSimulatorSimSceneOutArg(const std::vector<std::string>& args);
bool HasSimulatorSimDsArg(const std::vector<std::string>& args);

// Builds the launch roster: hardware bridge, subsystems, optional sim_gateway
// and studio_bridge.
std::vector<NodeSpec> DiscoverNodes(const config::RobotConfig& robot_config,
                                    const LauncherOptions& options);

// True when launched from a bundle built without Studio.
bool BundleWithoutStudio(const LauncherOptions& options);

// Effective endpoint/webroot settings (CLI overrides win over config/bundle).
std::string EffectiveRemoteAddress(const config::RobotConfig& config,
                                   const LauncherOptions& options);
std::string EffectiveLocalAddress(const config::RobotConfig& config,
                                  const LauncherOptions& options);
uint16_t EffectiveRemotePort(const config::RobotConfig& config,
                             const LauncherOptions& options);
uint16_t EffectiveLocalPort(const config::RobotConfig& config,
                            const LauncherOptions& options);
uint16_t EffectiveStudioHttpPort(const config::RobotConfig& config,
                                 const LauncherOptions& options);
std::string EffectiveStudioWebroot(const config::RobotConfig& config,
                                   const LauncherOptions& options);

}  // namespace talos::launcher
