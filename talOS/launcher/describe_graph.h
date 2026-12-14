#pragma once

// Phase one of a launch: `--describe` probing, declared-graph assembly and
// linting (graph topology, parameters, remaps, Python actuator periods,
// critical nodes, telemetry), session topic segments, and graph.json export.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/roster.h"
#include "talOS/rtms/rtms.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::launcher {

// Result of probing one roster binary with `--describe`.
struct NodeDescription {
  std::string roster_name;  // `[subsystems.<name>]` key from config.
  std::string target;
  std::string binary_path;
  bool answered{false};
  bool missing{false};  // No file at binary_path; aggregated into one finding.
  std::string error;    // Failure detail when !answered.
  introspect::Description declared;
};

// Backoff bounds for transient fork/spawn failures during `--describe` probes.
inline constexpr std::chrono::milliseconds kProbeSpawnRetryFirst{5};
inline constexpr std::chrono::milliseconds kProbeSpawnRetryMax{200};

// Runs `args` (`--describe`) and parses stdout into `out` within `timeout`,
// retrying transient spawn failures with bounded backoff. If `stop_fd` != -1
// becomes readable, kills the probe's process group immediately and fails.
// `injected_spawn_failures` is a test seam simulating initial EAGAIN forks.
bool ProbeDescribe(const std::vector<std::string>& args,
                   std::chrono::milliseconds timeout,
                   introspect::Description& out, std::string& error,
                   int injected_spawn_failures = 0, int stop_fd = -1);

naming::TargetSources TargetSourcesOf(const config::RobotConfig& robot_config);
naming::TargetModeSources TargetModeSourcesOf(
    const config::RobotConfig& robot_config);

// Each subsystem's target lane topics resolved through
// `[subsystems.<name>.remap]`.
naming::TargetLanes TargetLanesOf(const config::RobotConfig& robot_config);

// CAN bus names in `/hw/status` `can_buses` slot order (hardware::CanBuses).
std::vector<std::string> CanBusNamesOf(const config::RobotConfig& robot_config);

// METHODOLOGY §6: warns on numeric subsystem parameter keys lacking unit
// suffixes.
std::vector<naming::Diagnostic> LintParameterUnits(
    const config::RobotConfig& robot_config);

// Reports subsystem parameter keys that are neither framework keys nor read by
// any node's `--describe` params (skips subsystems whose own node did not
// answer or omitted `params`, warning on the latter).
std::vector<naming::Diagnostic> LintParameterKeys(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described,
    const std::string& config_path = {});

// Warns on `[subsystems.<name>.remap]` entries whose target topic does not
// match any endpoint reported by that node's `--describe`.
std::vector<naming::Diagnostic> LintRemapEntries(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described);

// Minimum period_us for a Python node owning actuators (docs/METHODOLOGY.md
// §10).
inline constexpr std::int64_t kMinPythonActuatorPeriodUs = 20000;

// Errors on Python (`abi_update`) subsystems owning actuators with period_us
// below kMinPythonActuatorPeriodUs.
std::vector<naming::Diagnostic> LintPythonActuatorPeriods(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described);

// REQ-SAFE-28: errors on non-critical members that own actuators or publish a
// target lane (`naming::IsTargetLane`).
std::vector<naming::Diagnostic> LintCriticalNodes(
    const std::vector<NodeSpec>& specs,
    const std::vector<NodeDescription>& described);

// REQ-OPS-34, REQ-OPS-35, REQ-OPS-38, REQ-OPS-39, REQ-CONTRACT-33: validates
// telemetry `[[subsystem.labels]]` entries and `[studio] dashboard` layouts as
// phase-1 ERROR diagnostics even when `telemetry` is non-critical.
std::vector<naming::Diagnostic> LintTelemetryConfig(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described);

// Path of `declared_graph.json` handed to graph-reading nodes via `--graph`.
std::string DeclaredGraphPath(const LauncherOptions& options);

// Runs two-pass parallel `--describe` probing (writing DeclaredGraphPath for
// `reads_graph` nodes on pass 2; throwing if it cannot be written) and lints
// the declared graph. Studio's bridge is bounded by
// `options.studio_probe_grace` and never blocks the roster (REQ-OPS-30). If
// `stop_fd` becomes readable, probes are killed immediately and the returned
// diagnostics are incomplete.
std::vector<naming::Diagnostic> DescribeGraph(
    const std::vector<NodeSpec>& specs, const LauncherOptions& options,
    std::vector<NodeDescription>& out,
    const naming::TargetSources& target_sources = {},
    const naming::TargetModeSources& target_mode_sources = {},
    bool require_target_coverage = false,
    const naming::TargetLanes& target_lanes = {}, int stop_fd = -1);

// Single aggregated diagnostic for missing roster binaries (error if any is
// critical or owns actuators, else warning), or nullopt when `missing` is
// empty.
std::optional<naming::Diagnostic> MissingBinariesFinding(
    const std::vector<NodeSpec>& missing, const std::string& bundle_dir);

// Warning diagnostic when Studio's bridge is missing or fails to probe
// (REQ-OPS-30: its failure never blocks launch).
naming::Diagnostic StudioBridgeFinding(const NodeSpec& spec, bool missing,
                                       const std::string& error,
                                       const std::string& bundle_dir);

// Diff between declared and live endpoints via naming::LiveEndpointMismatch;
// empty when matching. When `!live_complete`, reports only live-only endpoints.
std::string EndpointMismatch(const std::vector<naming::SourceShape>& declared,
                             const std::vector<naming::SourceShape>& live,
                             bool live_complete = true);

// Distinct non-timer topics in a declared graph.
std::size_t CountDeclaredTopics(const std::vector<NodeDescription>& described);

// Creates session-owned RTMS segments for every declared topic before spawning
// nodes (unlinked when the returned queues are destroyed). Throws naming the
// topic on failure.
std::vector<RTMSQueue> CreateSessionSegments(
    const std::vector<NodeDescription>& described);

// Serializes the declared graph and diagnostics to `graph.json` (uint64 values
// as decimal strings; optional `can_buses` in `/hw/status` slot order).
std::string GraphToJson(uint64_t session_id, const std::string& config_path,
                        const std::vector<NodeDescription>& described,
                        const std::vector<naming::Diagnostic>& diagnostics,
                        const std::string& config_sha256 = "",
                        const std::vector<std::string>& can_buses = {});

}  // namespace talos::launcher
