#include "talOS/launcher/studio_bridge.h"

#ifdef _WIN32
#include <io.h>
#else
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/spawn.h"

namespace talos::launcher {
namespace {

constexpr int kMaxTcpPort = 65535;
constexpr const char* kSimWorkspaceDirEnv = "TALOS_SIM_WORKSPACE_DIR";
constexpr const char* kBazelWorkspaceDirEnv = "BUILD_WORKSPACE_DIRECTORY";

bool HasBundleManifestNear(const std::filesystem::path& dir) {
  std::error_code ec;
  if (std::filesystem::exists(dir / kBundleManifest, ec) && !ec) return true;
  ec.clear();
  return std::filesystem::exists(dir.parent_path() / kBundleManifest, ec) &&
         !ec;
}

bool IsStrictlyInsideDir(const std::filesystem::path& root,
                         const std::filesystem::path& candidate) {
  const std::filesystem::path rel = candidate.lexically_relative(root);
  if (rel.empty() || rel == "." || rel.is_absolute()) return false;
  const auto first = rel.begin();
  return first != rel.end() && *first != "..";
}

struct StudioConfigWriteTarget {
  std::string config_path;
  std::string write_root;
};

bool IsWritablePath(const std::filesystem::path& path) {
#ifdef _WIN32
  return ::_waccess(path.c_str(), 2) == 0;
#else
  return ::access(path.c_str(), W_OK) == 0;
#endif
}

// Resolves a writable --config-write-root (and canonical --config when local
// `bazel run //:sim` passes a Bazel runfiles symlink into the developer's
// checkout). Non-sim and bundle launches never follow symlinks (REQ-SAFE-49).
std::optional<StudioConfigWriteTarget> ResolveStudioConfigWriteTarget(
    const LauncherOptions& options) {
  namespace fs = std::filesystem;
  if (!options.bundle_dir.empty() || options.config_path.empty()) {
    return std::nullopt;
  }
  const fs::path config_path{options.config_path};
  const fs::path parent =
      config_path.has_parent_path() ? config_path.parent_path() : fs::path{"."};
  std::error_code ec;
  const fs::path abs_parent = fs::absolute(parent, ec).lexically_normal();
  if (ec) return std::nullopt;

  if (options.simulation) {
    const char* ws_env = std::getenv(kSimWorkspaceDirEnv);
    if (ws_env == nullptr || *ws_env == '\0') {
      ws_env = std::getenv(kBazelWorkspaceDirEnv);
    }
    if (ws_env != nullptr && *ws_env != '\0') {
      std::error_code ws_ec;
      const fs::path canonical_ws = fs::canonical(fs::path{ws_env}, ws_ec);
      const fs::path canonical_cfg = fs::canonical(config_path, ws_ec);
      if (!ws_ec && fs::is_directory(canonical_ws, ws_ec) && !ws_ec &&
          fs::is_regular_file(canonical_cfg, ws_ec) && !ws_ec &&
          IsStrictlyInsideDir(canonical_ws, canonical_cfg)) {
        const fs::path canonical_parent = canonical_cfg.parent_path();
        if (!HasBundleManifestNear(canonical_parent) &&
            IsWritablePath(canonical_cfg) &&
            IsWritablePath(canonical_parent)) {
          return StudioConfigWriteTarget{canonical_cfg.string(),
                                         canonical_parent.string()};
        }
      }
      std::error_code sym_ec;
      if (fs::is_symlink(config_path, sym_ec) || sym_ec) return std::nullopt;
    }
  }

  if (HasBundleManifestNear(abs_parent)) return std::nullopt;
  if (fs::is_regular_file(config_path, ec) && !ec &&
      !fs::is_symlink(config_path, ec) && !ec && IsWritablePath(config_path) &&
      IsWritablePath(abs_parent)) {
    return StudioConfigWriteTarget{options.config_path, abs_parent.string()};
  }
  return std::nullopt;
}

}  // namespace

std::optional<std::string> DropUnansweredStudioBridge(
    std::vector<NodeSpec>& specs, std::vector<NodeDescription>& described) {
  for (std::size_t i = 0; i < specs.size() && i < described.size(); ++i) {
    if (!specs[i].studio_bridge || described[i].answered) continue;
    std::string reason = described[i].missing ? described[i].error
                                              : "did not answer --describe (" +
                                                    described[i].error + ")";
    specs.erase(specs.begin() + static_cast<std::ptrdiff_t>(i));
    described.erase(described.begin() + static_cast<std::ptrdiff_t>(i));
    return reason;
  }
  return std::nullopt;
}

std::string StudioBridgeWatchTopic(const NodeDescription& bridge,
                                   const config::RobotConfig& robot_config) {
  std::string topic = robot_config.studio.topic;
  if (!bridge.answered) return topic;
  for (const auto& source : bridge.declared.sources) {
    if (source.kind == event::SourceKind::WATCHER && !source.name.empty()) {
      topic = source.name;
    }
  }
  return topic;
}

std::vector<std::string> BuildStudioBridgeArgs(
    const NodeSpec& spec, const NodeDescription& described,
    const config::RobotConfig& robot_config, const LauncherOptions& options,
    const std::string& graph_path) {
  const uint16_t http_port = EffectiveStudioHttpPort(robot_config, options);
  std::vector<std::string> args{spec.binary_path,
                                StudioBridgeWatchTopic(described, robot_config),
                                std::to_string(http_port),
                                EffectiveStudioWebroot(robot_config, options),
                                "--session-id",
                                std::to_string(options.session_id),
                                "--config",
                                options.config_path,
                                "--declared",
                                graph_path,
                                "--manifest",
                                options.output_dir + "/manifest.json"};
  if (options.simulation) {
    args.push_back("--sim");
    if (!options.output_dir.empty()) {
      args.push_back("--sim-scene");
      args.push_back(options.output_dir + "/" + std::string{kSimSceneFile});
      if (options.start_sim_gateway) {
        args.push_back("--sim-ds-port-file");
        args.push_back(options.output_dir + "/" + std::string{kSimDsPortFile});
      }
    }
  }
  if (!robot_config.studio.field_glb.empty()) {
    args.push_back("--field-glb");
    args.push_back(robot_config.studio.field_glb);
  }
  if (!robot_config.studio.robot_glb.empty()) {
    args.push_back("--robot-glb");
    args.push_back(robot_config.studio.robot_glb);
  }
  if (robot_config.studio.allow_disabled_writes) {
    args.push_back("--allow-disabled-writes");
    if (const auto target = ResolveStudioConfigWriteTarget(options)) {
      if (target->config_path != options.config_path) {
        for (std::size_t i = 0; i + 1 < args.size(); ++i) {
          if (args[i] == "--config") {
            args[i + 1] = target->config_path;
            break;
          }
        }
      }
      args.push_back("--config-write-root");
      args.push_back(target->write_root);
    }
  }
  return args;
}

std::optional<uint16_t> ParseStudioListeningPort(std::string_view line) {
  if (!line.starts_with(kStudioListeningPrefix)) return std::nullopt;
  const std::string_view value = line.substr(kStudioListeningPrefix.size());
  int port = 0;
  const auto* end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, port);
  if (value.empty() || ec != std::errc{} || ptr != end || port < 1 ||
      port > kMaxTcpPort) {
    return std::nullopt;
  }
  return static_cast<uint16_t>(port);
}

void AnnounceStudioBridgeStarted(pid_t pid, uint16_t http_port,
                                 bool& announced) {
  if (http_port == 0 || announced) return;
  announced = true;
  ConsoleLine(std::cout) << "[launcher] Started studio_bridge (pid " << pid
                         << ") on http://localhost:" << http_port << "\n";
}

bool ObserveStudioListeningPort(ChildOutput& output,
                                const std::string& log_path,
                                NodeProcessInfo& proc,
                                std::vector<std::string>& args,
                                uint16_t& http_port, bool& port_observed,
                                bool settled, bool& port_announced) {
  if (port_observed) return false;
  const auto line = output.MatchedLine(log_path, proc.pid);
  if (!line) return false;
  port_observed = true;
  const auto port = ParseStudioListeningPort(*line);
  if (!port) return false;
  http_port = *port;
  if (args.size() > kStudioPortArgIndex) {
    args[kStudioPortArgIndex] = std::to_string(*port);
  }
  bool changed = false;
  if (proc.http_port != port) {
    proc.http_port = port;
    changed = true;
  }
  if (settled) {
    AnnounceStudioBridgeStarted(proc.pid, http_port, port_announced);
  }
  return changed;
}

void FinishSettlingProcess(NodeProcessInfo& proc) {
  if (proc.pid <= 0 || proc.exited) return;
  SignalProcessGroup(proc.pid, SIGKILL);
  int status = 0;
  pid_t reaped = -1;
  do {
    reaped = WaitProcess(proc.pid, &status, /*no_hang=*/false);
  } while (reaped < 0 && errno == EINTR);
  FinishProcessGroup(proc.pid);
  proc.exited = true;
  if (reaped == proc.pid) {
    proc.exit_code =
        ProcessExitedNormally(status) ? ProcessExitCode(status) : -1;
    proc.exit_signal = ProcessSignaled(status) ? ProcessTermSignal(status) : 0;
  } else {
    proc.exit_code = -1;
    proc.exit_signal = 0;
  }
  proc.EndRun(kRunStop);
}

}  // namespace talos::launcher
