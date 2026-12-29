#pragma once

// Studio bridge helpers: config/CLI argument assembly, `listening <port>`
// parsing and startup URL announcement, unanswered-probe removal, and settling
// observer teardown. Lifecycle supervision runs through the unified
// Launcher::Supervise / NodeLaunch pipeline via MemberTraits.

#ifndef _WIN32
#include <sys/types.h>
#endif

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/launcher/child_output.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/roster.h"
#include "talOS/launcher/session.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::launcher {

// A Studio bridge run counts as settled/up once it has survived this interval;
// until then, it does not hold the session open and is SIGKILLed on exit.
inline constexpr std::chrono::seconds kStudioBridgeSettleInterval{1};

// Matches studio_bridge's <= 1 s wake cadence (250 ms graph refresh and 1 s
// attached segment check, even with zero clients and zero telemetry).
inline constexpr std::chrono::seconds kStudioBridgePeriod{1};

// Prefix written on stdout by studio_bridge once its HTTP listener binds.
inline constexpr std::string_view kStudioListeningPrefix = "listening ";

// Positional index of the HTTP port argument in BuildStudioBridgeArgs().
inline constexpr std::size_t kStudioPortArgIndex = 2;

// Removes Studio's bridge from `specs` and `described` (index for index)
// when its --describe probe did not answer, missing binary included:
// DescribeGraph warned (StudioBridgeFinding) and the session runs without
// Studio, as REQ-OPS-30 asks of an observer. Returns why it removed one,
// kept in the session manifest as `studio_bridge_left_out`, or nullopt.
std::optional<std::string> DropUnansweredStudioBridge(
    std::vector<NodeSpec>& specs, std::vector<NodeDescription>& described);

// The topic the bridge watches, from its --describe watcher or `[studio]
// topic`.
std::string StudioBridgeWatchTopic(const NodeDescription& bridge,
                                   const config::RobotConfig& robot_config);

// Builds studio_bridge's positional + flag argv for one session launch,
// including simulation flags, GLB asset paths, and `--allow-disabled-writes` /
// `--config-write-root` symlink-checked resolution (REQ-SAFE-35, REQ-SAFE-49).
std::vector<std::string> BuildStudioBridgeArgs(
    const NodeSpec& spec, const NodeDescription& described,
    const config::RobotConfig& robot_config, const LauncherOptions& options,
    const std::string& graph_path);

// Parses `listening <port>` from studio_bridge stdout; nullopt on non-match or
// out-of-range TCP port.
std::optional<uint16_t> ParseStudioListeningPort(std::string_view line);

// Logs the one-time `Started studio_bridge (pid ...) on http://localhost:...`
// announcement when `http_port` is nonzero and not yet announced.
void AnnounceStudioBridgeStarted(pid_t pid, uint16_t http_port,
                                 bool& announced);

// Checks `output` for a `listening <port>` line from `proc.pid`; when found,
// updates `http_port`, `args[kStudioPortArgIndex]`, and `proc.http_port`, and
// announces the URL if the run has already settled. Returns whether `proc`
// changed.
bool ObserveStudioListeningPort(ChildOutput& output,
                                const std::string& log_path,
                                NodeProcessInfo& proc,
                                std::vector<std::string>& args,
                                uint16_t& http_port, bool& port_observed,
                                bool settled, bool& port_announced);

// SIGKILLs and synchronously reaps a still-settling observer process when the
// rest of the session has ended, preserving its normal exit_code if it exited
// before SIGKILL arrived (REQ-OPS-08, REQ-OPS-30).
void FinishSettlingProcess(NodeProcessInfo& proc);

}  // namespace talos::launcher
