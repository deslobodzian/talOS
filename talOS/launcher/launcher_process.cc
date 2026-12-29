// Process launch, restart scheduling, stop-signal management, restart log
// trimming, and single-node recorded-input replay for Launcher.

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_internal.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/process/process.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

constexpr int64_t kDefaultPeriodUs = 5000;

// From here on SIGINT, SIGTERM and SIGHUP stop the session in order;
// SIGHUP only when it was not ignored at the launcher's start (`nohup`),
// and then it stays ignored. The handler, which may run on any thread,
// requests the stop with process::RequestStop (process::stop_requested,
// and process::StopFd() readable, which a running --describe probe waits
// on) and then wakes the supervision loop (SupervisionWakeup::Wake). Both
// are async-signal-safe. Clears a stop an earlier session of this process
// took. StopSignals::Install calls it before a roster-starting launch
// creates anything.
#ifdef _WIN32
BOOL WINAPI OnWinConsoleCtrl(DWORD /*ctrl_type*/) {
  process::RequestStop(SIGINT);
  SupervisionWakeup::Wake();
  return TRUE;
}
#endif

void InstallSignals() {
  // The stop pipe exists before a stop can arrive, and a stop an earlier
  // session of this process took is cleared, its byte read out.
  process::StopFd();
  process::stop_requested.store(false);
  process::ConsumeStopWake();
#ifdef _WIN32
  process::InstallStopHandlers();
  ::SetConsoleCtrlHandler(&OnWinConsoleCtrl, TRUE);
#else
  struct sigaction stop {};
  // The flag and the stop pipe first (process::RequestStop): the wake
  // written next makes the sleeping supervision loop run a pass, which reads
  // the flag (SupervisionWakeup); a probe waits on the pipe (ProbeDescribe).
  stop.sa_handler = [](int received) {
    process::RequestStop(received);
    SupervisionWakeup::Wake();
  };
  sigemptyset(&stop.sa_mask);
  stop.sa_flags = SA_RESTART;
  ::sigaction(SIGINT, &stop, nullptr);
  ::sigaction(SIGTERM, &stop, nullptr);
  // A hangup is a stop too, unless the launcher started with it ignored
  // (`nohup`): Run changes no disposition but SIGPIPE's before this.
  struct sigaction hangup {};
  if (::sigaction(SIGHUP, nullptr, &hangup) == 0 &&
      hangup.sa_handler != SIG_IGN)
    ::sigaction(SIGHUP, &stop, nullptr);
#endif
}

bool IsExecutableBinary(const std::string& binary) {
  if (binary.empty()) return false;
#ifdef _WIN32
  std::error_code ec;
  return std::filesystem::is_regular_file(std::filesystem::path{binary}, ec) &&
         !ec;
#else
  return ::access(binary.c_str(), X_OK) == 0;
#endif
}

}  // namespace

namespace internal {

void StopSignals::Install() {
  if (installed_) return;
#ifndef _WIN32
  for (std::size_t i = 0; i < kSignals.size(); ++i)
    ::sigaction(kSignals[i], nullptr, &saved_[i]);
#endif
  installed_ = true;
  InstallSignals();
}

StopSignals::~StopSignals() {
  if (!installed_) return;
#ifdef _WIN32
  ::SetConsoleCtrlHandler(&OnWinConsoleCtrl, FALSE);
#else
  for (std::size_t i = 0; i < kSignals.size(); ++i)
    ::sigaction(kSignals[i], &saved_[i], nullptr);
#endif
}

// A run of this member was spawned at `spawned`, or, for every first run,
// supervision starts then: starts its liveness (grace, construction deadline,
// progress) and clears what the launcher noted of the run before. The one
// place a run's liveness begins, so a path that starts a run without it also
// keeps the last run's kill reason.
void NodeLaunch::NewRun(SupervisionTime spawned) {
  liveness.Begin(spawned);
  kill_reason = {};
  heartbeat_killed = false;
  endpoints_checked = false;
  realtime_seen.reset();
  loop_started = false;
  protocol_checked = false;
  run_recorder_failed = false;
  studio_port_observed = false;
  studio_port_announced = false;
}

// Each logging member's share of the session's log budget, in proportion to
// the bytes its log is expected to store per second, and at least what
// rotates (log_budget.h), and the window of record time every member's log
// keeps; its restarts draw on what its earlier runs left (Launcher::Restart).
LogSplit LogBudgets(const std::vector<NodeProcessInfo>& procs,
                    const std::vector<NodeDescription>& described,
                    const config::RobotConfig& robot_config,
                    uint64_t session_log_budget) {
  const TopicLoads loads = DeclaredTopicLoads(described, robot_config);
  std::vector<bool> logs(procs.size());
  std::vector<double> rates(procs.size(), -1);
  std::vector<uint64_t> floors(procs.size(), 0);
  for (std::size_t i = 0; i < procs.size(); ++i) {
    logs[i] = !procs[i].log_path.empty();
    if (!described[i].answered) continue;
    rates[i] = ExpectedLogRate(described[i].declared,
                               MemberPeriodUs(robot_config, procs[i].name),
                               procs[i].name == kHardwareNodeName, loads);
    floors[i] = SmallestRotatingShare(described[i].declared);
  }
  return SplitLogBudget(session_log_budget, logs, rates, floors);
}

}  // namespace internal

bool CappedLogStopped(const std::string& log_path) {
  // The kept segments and, unless it is mid-rotation, `log_path` itself.
  return event::log::LogSegmentFiles(log_path).size() < 2;
}

bool TrimRunLogs(const std::vector<std::string>& run_logs, uint64_t share,
                 uint64_t cap) {
  struct File {
    std::string path;
    std::string run;  // The run's log path, for its cap marker.
    uint64_t bytes;
  };
  std::vector<File> files;
  uint64_t used = 0;
  for (const auto& run : run_logs) {
    for (auto& file : event::log::LogSegmentFiles(run)) {
      std::error_code error;
      const auto bytes = std::filesystem::file_size(file, error);
      if (error) continue;
      used += bytes;
      files.push_back({std::move(file), run, bytes});
    }
  }
  const uint64_t room = share > cap ? share - cap : 0;
  bool capped = false;
  const std::string* marked_run = nullptr;
  // The last file is the newest of the run that just ended: kept.
  for (std::size_t i = 0; i + 1 < files.size() && used > room; ++i) {
    if (marked_run == nullptr || *marked_run != files[i].run) {
      // Before the deletion, so a crash after it leaves the run marked. A
      // marker the disk has no room for (ENOSPC, EDQUOT) does not keep the
      // file: the run is reported capped (`log_capped`) all the same.
      const std::ofstream marker{event::log::CappedMarkerPath(files[i].run)};
      marked_run = &files[i].run;
    }
    std::error_code error;
    if (!std::filesystem::remove(files[i].path, error) || error) continue;
    used -= files[i].bytes;
    capped = true;
  }
  return capped;
}

// Fills `launch` for a member's first run: its supervision settings and
// the command line it is spawned with, its event log capped at
// `log_budget` and cut into segments of `log_window` / n of record time
// (zero: bytes only; LogSplit), then the spec's extra_args, which carry
// the hardware bridge's controller addresses (ControllerArgs).
void Launcher::PrepareLaunch(
    const NodeSpec& spec, const NodeDescription& described,
    const NodeProcessInfo& proc, const config::RobotConfig& robot_config,
    uint64_t log_budget, std::chrono::microseconds log_window,
    const std::string& graph_path, internal::NodeLaunch& launch) const {
  if (spec.studio_bridge) {
    launch.traits = {.observer = true,
                     .affects_exit_status = false,
                     .echo_output = false,
                     .restart_on_clean_exit = true,
                     .settle_interval = kStudioBridgeSettleInterval,
                     .studio_bridge = true};
    launch.restart = RestartSchedule{/*critical=*/false};
    launch.compare_endpoints = false;
    launch.holds_stop = false;
    launch.settled = false;
    launch.came_up = false;
    launch.studio_http_port = EffectiveStudioHttpPort(robot_config, options_);
    launch.limits = {
        HeartbeatTimeout(std::chrono::microseconds{kStudioBridgePeriod}.count(),
                         options_.heartbeat_periods),
        std::chrono::milliseconds{options_.heartbeat_startup_grace_ms},
        options_.construction_timeout};
    launch.args = BuildStudioBridgeArgs(spec, described, robot_config, options_,
                                        graph_path);
    return;
  }
  launch.restart = RestartSchedule{spec.critical};
  launch.compare_endpoints = described.answered;
  launch.declared = described.declared.sources;
  launch.holds_stop = described.answered && described.declared.holds_stop;
  const int64_t period_us =
      talos::config::TomlData(
          robot_config)["subsystems"][proc.name]["period_us"]
          .value_or(talos::config::TomlData(robot_config)["robot"]["period_us"]
                        .value_or(kDefaultPeriodUs));
  launch.limits = {
      HeartbeatTimeout(period_us, options_.heartbeat_periods),
      std::chrono::milliseconds{options_.heartbeat_startup_grace_ms},
      options_.construction_timeout};
  auto& args = launch.args;
  args.push_back(spec.binary_path);
  if (spec.sim_gateway) {
    // The gateway stamps the config's config_id; unconfigured it stamps
    // 0, which every mechanism rejects.
    args.insert(args.end(), {"--config", options_.config_path, "--session-id",
                             std::to_string(options_.session_id)});
    if (!HasSimulatorScheduleStartArg(options_.sim_gateway_args)) {
      args.insert(args.end(), {"--schedule-start-file",
                               options_.output_dir + "/" +
                                   std::string{kSimScheduleStartFile}});
    }
    if (!options_.output_dir.empty() &&
        !HasSimulatorSimSceneOutArg(options_.sim_gateway_args)) {
      args.insert(args.end(),
                  {"--sim-scene-out",
                   options_.output_dir + "/" + std::string{kSimSceneFile}});
    }
    if (!options_.output_dir.empty() &&
        !HasSimulatorSimDsArg(options_.sim_gateway_args)) {
      args.insert(args.end(),
                  {"--sim-ds-port-file",
                   options_.output_dir + "/" + std::string{kSimDsPortFile}});
    }
  } else {
    args.insert(args.end(),
                {"--session-id", std::to_string(options_.session_id), "--log"});
    launch.log_arg = args.size();
    launch.log_budget = log_budget;
    args.insert(args.end(),
                {proc.log_path, "--log-max-bytes", std::to_string(log_budget)});
    // The same window for every run, a restart's included (Restart rewrites
    // only the path and the cap); absent, the log ends segments on bytes.
    if (log_window.count() > 0) {
      args.insert(args.end(),
                  {"--log-window-us", std::to_string(log_window.count())});
    }
    args.insert(args.end(), {"--config", options_.config_path});
    if (options_.simulation) args.push_back("--sim");
    // Started with the graph it was described with (DescribeGraph).
    if (described.answered && described.declared.reads_graph) {
      args.insert(args.end(), {"--graph", DeclaredGraphPath(options_)});
    }
    // REQ-SAFE-42: when the probe declared a hardware_request endpoint without
    // untargeted_outputs, pass --targeted-outputs so neither the first run nor
    // any restart (which reuses launch.args) can hide AllowUntargetedOutputs
    // behind !Node::describing(). Only real talos::Run / talos.run actuator
    // nodes declare kSourceFlagHardwareRequest; hardware_node, sim_gateway,
    // studio_bridge and non-actuator nodes never do.
    if (described.answered && !options_.allow_graph_errors) {
      const bool targeted_actuator = std::any_of(
          described.declared.sources.begin(), described.declared.sources.end(),
          [](const naming::SourceShape& source) {
            return naming::IsSender(source.kind) &&
                   (source.flags & naming::kSourceFlagHardwareRequest) != 0 &&
                   (source.flags & naming::kSourceFlagUntargetedOutputs) == 0;
          });
      if (targeted_actuator) args.push_back("--targeted-outputs");
    }
  }
  // The hardware bridge's controller addresses are among them
  // (ControllerArgs), as they were in its probe.
  args.insert(args.end(), spec.extra_args.begin(), spec.extra_args.end());
  // No --duration-s: the session's deadline is the launcher's alone
  // (Supervise), so nothing but its stop ends a member that runs well. A
  // member's own duration would count from its own start on its own clock
  // (on macOS one that counts host sleep), and could run out first: a bridge
  // that heard no State then exits 1, a crash. A member whose launcher dies
  // is killed by its guardian (spawn.h).
}

void Launcher::SpawnRoster(const std::vector<NodeSpec>& node_specs,
                           const std::vector<NodeDescription>& described,
                           const config::RobotConfig& robot_config,
                           const LogSplit& log_split,
                           const std::string& graph_path,
                           SessionManifest& manifest,
                           std::vector<NodeProcessInfo>& procs,
                           std::vector<internal::NodeLaunch>& launches) {
  const auto stop_skips_start = [&] {
    if (!process::stop_requested.load()) return false;
    manifest.stopped_before_start = true;
    session_manifest_.stopped_before_start = true;
    return true;
  };
  for (std::size_t i = 0; i < procs.size(); ++i) {
    if (stop_skips_start()) break;
    auto& proc = procs[i];
    auto& launch = launches[i];
    PrepareLaunch(node_specs[i], described[i], proc, robot_config,
                  log_split.shares[i], log_split.window, graph_path, launch);

    if (launch.traits.studio_bridge) {
      const std::string& binary = launch.args.front();
      if (!IsExecutableBinary(binary)) {
        ConsoleLine(std::cerr) << "[launcher] studio_bridge not executable at '"
                               << (binary.empty() ? proc.target : binary)
                               << "'; session runs without Studio\n";
        proc.RecordSpawnFailure();
        proc.failed = true;
        continue;
      }
      ConsoleLine(std::cout) << "[launcher] Starting studio_bridge (target "
                             << proc.target << ")...\n";
    }

    std::string spawn_error;
    launch.spawned_monotonic_ns = introspect::monotonic_now_ns();
    const pid_t pid = SpawnNode(proc, launch, spawn_error);
    const SupervisionTime now = options_.supervision_clock();
    if (pid < 0) {
      SpawnFailed(proc, launch, now, spawn_error);
      continue;
    }
    proc.pid = pid;
    proc.BeginRun(pid);
    launch.last_spawn = now;
    launch.settled = launch.traits.settle_interval <= std::chrono::seconds{0};
    launch.came_up = launch.settled;
    if (!launch.traits.observer) {
      PersistManifest(procs);
      ConsoleLine(std::cout) << "[launcher] Started " << proc.name << " (pid "
                             << pid << ", target " << proc.target << ")\n";
      if (options_.member_spawned) options_.member_spawned(proc.name);
    }
  }
}

// SpawnProcess for one run of a roster member: -1 with `error` naming the
// failed step when it fails, or while the spawn_failures seam names the
// member.
pid_t Launcher::SpawnNode(const NodeProcessInfo& proc,
                          const internal::NodeLaunch& launch,
                          std::string& error) {
  const auto injected = options_.spawn_failures.find(proc.name);
  if (injected != options_.spawn_failures.end() && injected->second > 0) {
    --injected->second;
    error = std::string{"fork: "} + std::strerror(EAGAIN);
    return -1;
  }
  // Run starts the drain before the first spawn; without one there is
  // nowhere to send the member's output.
  if (!output_) {
    error = "no output drain";
    return -1;
  }
  return SpawnDrained(launch.args, error, *output_,
                      NodeOutputPath(options_.output_dir, proc.name), proc.name,
                      launch.traits.echo_output, launch.holds_stop,
                      launch.traits.studio_bridge
                          ? std::string{kStudioListeningPrefix}
                          : std::string{});
}

// Schedules `proc`'s next start (RestartSchedule::Schedule) and shows it
// in the manifest. Only for a restart ShouldRestartNode allows. Returns
// the delay.
std::chrono::milliseconds Launcher::ScheduleRestart(
    NodeProcessInfo& proc, internal::NodeLaunch& launch, SupervisionTime now) {
  const auto delay = launch.restart.Schedule(now, restart_limits_);
  ShowRestart(proc, launch.restart);
  return delay;
}

// Bounded restart policy for an observer member (e.g. Studio bridge): restarts
// on the non-critical schedule up to restart_limits_.max_restarts within the
// rolling window, and gives up (`proc.failed = true`, no quarantine retry)
// once the budget is exhausted or restarts are disabled (REQ-OPS-30).
void Launcher::HandleObserverFailure(NodeProcessInfo& proc,
                                     internal::NodeLaunch& launch,
                                     std::string_view what,
                                     SupervisionTime now) {
  const std::string log_path = NodeOutputPath(options_.output_dir, proc.name);
  if (!ShouldRestartNode(/*clean_exit=*/false, launch.restart.critical(),
                         restart_limits_.max_restarts, /*stopping=*/false)) {
    ConsoleLine(std::cerr)
        << "[launcher] " << what
        << "; restarts are disabled (--max-restarts 0): " << proc.name
        << " will not be restarted again; session runs without Studio (see "
        << log_path << ")\n";
    proc.failed = true;
    return;
  }
  launch.restart.RunEnded(/*clean=*/false);
  const auto delay = launch.restart.Schedule(now, restart_limits_);
  if (launch.restart.quarantined()) {
    // Where a node would wait out the window, an observer is left.
    launch.restart.Cancel();
    ShowRestart(proc, launch.restart);
    ConsoleLine(std::cerr)
        << "[launcher] " << what << "; " << restart_limits_.max_restarts
        << " restarts within " << restart_limits_.window.count()
        << " ms: " << proc.name
        << " will not be restarted again; session runs without Studio (see "
        << log_path << ")\n";
    proc.failed = true;
    return;
  }
  ShowRestart(proc, launch.restart);
  ConsoleLine(std::cout) << "[launcher] " << what << "; restart "
                         << proc.restart_count + 1 << " in " << delay.count()
                         << " ms\n";
}

// A run that cannot be spawned is rescheduled like a crash (Restarts in
// supervision_policy.h); with restarts disabled it stays down, as a
// crashed one does. `error` names the failed step and its errno
// (SpawnProcess).
void Launcher::SpawnFailed(NodeProcessInfo& proc, internal::NodeLaunch& launch,
                           SupervisionTime now, const std::string& error) {
  proc.pid = -1;
  proc.exited = true;
  proc.exit_code = -1;
  proc.exit_signal = 0;
  proc.RecordSpawnFailure();
  if (launch.traits.observer) {
    HandleObserverFailure(
        proc, launch, "cannot spawn " + proc.name + " (" + error + ")", now);
    return;
  }
  proc.failed = true;
  ConsoleLine line{std::cerr};
  line << "[launcher] cannot spawn " << proc.name << " (" << error << "); ";
  // Never `stopping` here: Supervise cancels a pending restart once the
  // session stops.
  if (!ShouldRestartNode(/*clean_exit=*/false, launch.restart.critical(),
                         restart_limits_.max_restarts, /*stopping=*/false)) {
    line << "restarts are disabled\n";
    return;
  }
  const auto delay = ScheduleRestart(proc, launch, now);
  line << (proc.quarantined ? "quarantined; retry" : "retry") << " in "
       << delay.count() << " ms\n";
}

// Starts `proc`, roster member `member`'s, pending run: restart
// `restart_count + 1` into a fresh event log capped at RestartLogCap or,
// when no run has spawned yet, the first. A restart posts its earlier
// runs' trim (TrimRunLogs) and spawns without waiting for it. The attempt
// counts against the rolling budget whether or not it spawns.
void Launcher::Restart(std::size_t member, NodeProcessInfo& proc,
                       internal::NodeLaunch& launch, SupervisionTime now,
                       internal::BridgeStatusObserver* status_observer) {
  if (launch.restart.quarantined())
    ConsoleLine(std::cout) << "[launcher] " << proc.name
                           << " retrying after quarantine\n";
  // The attempt counts against the rolling budget whether or not it spawns.
  launch.restart.Started(now);
  ShowRestart(proc, launch.restart);
  if (launch.traits.observer) {
    // For an observer, every retry counts in restart_count whether or not
    // spawn succeeds so logs and manifest counts agree.
    ++proc.restart_count;
    std::string error;
    launch.spawned_monotonic_ns = introspect::monotonic_now_ns();
    const pid_t pid = SpawnNode(proc, launch, error);
    if (pid < 0) {
      SpawnFailed(proc, launch, now, error);
      return;
    }
    const SupervisionTime spawned = options_.supervision_clock();
    proc.pid = pid;
    proc.exited = false;
    proc.exit_code = -1;
    proc.exit_signal = 0;
    proc.BeginRun(pid);
    launch.last_spawn = spawned;
    launch.settled = launch.traits.settle_interval <= std::chrono::seconds{0};
    launch.NewRun(spawned);
    return;
  }
  // Only a previously spawned run increments the restart number.
  const bool had_spawned =
      proc.pid > 0 || proc.restart_count > 0 ||
      std::any_of(proc.runs.begin(), proc.runs.end(),
                  [](const NodeRun& run) { return run.pid > 0; });
  const int restart = had_spawned ? proc.restart_count + 1 : 0;
  if (launch.log_arg != 0) {
    launch.args[launch.log_arg] =
        NodeLogPath(options_.output_dir, proc.name, restart);
    // A first run, whose first spawn failed, keeps PrepareLaunch's cap, the
    // whole share. A restart's earlier runs' room is made on the session file
    // thread; a later restart's trim, of every earlier run, replaces one not
    // yet begun.
    if (restart > 0) {
      const uint64_t cap = RestartLogCap(launch.log_budget);
      launch.args[launch.log_arg + 2] = std::to_string(cap);
      PostSessionFile(SessionFileJob::kRestartTrim, member,
                      [runs = proc.log_paths, share = launch.log_budget, cap] {
                        SessionFileResult result;
                        result.log_capped = TrimRunLogs(runs, share, cap);
                        return result;
                      });
    }
  }
  if (proc.name == kHardwareNodeName && status_observer != nullptr) {
    // Discard any unread status written by the prior bridge run before the new
    // run starts so the next read observes only the new run's status.
    status_observer->Drain();
  }
  std::string error;
  launch.spawned_monotonic_ns = introspect::monotonic_now_ns();
  const pid_t pid = SpawnNode(proc, launch, error);
  if (pid < 0) {
    SpawnFailed(proc, launch, now, error);
    return;
  }
  if (launch.log_arg != 0 && restart > 0)
    proc.log_paths.push_back(launch.args[launch.log_arg]);
  proc.restart_count = restart;
  proc.pid = pid;
  proc.exited = false;
  proc.exit_code = -1;
  proc.exit_signal = 0;
  proc.BeginRun(pid);
  launch.NewRun(options_.supervision_clock());
  // In the first start's form, so every run's pid is in the launcher's
  // output, not only in the manifest. A first run whose first spawn failed
  // starts here too, as a start.
  ConsoleLine line{std::cout};
  line << "[launcher] " << (restart > 0 ? "Restarted " : "Started ")
       << proc.name << " (pid " << pid << ", target " << proc.target;
  if (restart > 0) line << ", restart " << restart;
  line << ")\n";
}

// --replay-inputs: runs the one roster member --only names on the topics
// the session in options_.replay_inputs logged, by starting its binary with
// --replay-inputs (talOS/node/node.cc, which Python nodes share through
// the C ABI). Nothing else starts: no other node, no segment, no hardware.
// Its log is <output_dir>/<name>.tlog. Returns its exit code.
int Launcher::RunOnRecordedInputs(const std::vector<NodeSpec>& specs) {
  std::error_code ec;
  if (!std::filesystem::is_directory(options_.replay_inputs, ec)) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs
                           << " is not a session directory\n";
    return 1;
  }
  // The new log must not land among the logs being read.
  std::error_code canon_ec;
  const auto replay_canon =
      std::filesystem::canonical(options_.replay_inputs, canon_ec);
  if (canon_ec) {
    ConsoleLine(std::cerr) << "launcher: cannot resolve --replay-inputs "
                           << options_.replay_inputs << ": "
                           << canon_ec.message() << "\n";
    return 1;
  }
  const auto output_canon =
      std::filesystem::weakly_canonical(options_.output_dir, canon_ec);
  if (canon_ec) {
    ConsoleLine(std::cerr) << "launcher: cannot resolve --output-dir "
                           << options_.output_dir << ": " << canon_ec.message()
                           << "\n";
    return 1;
  }
  const auto relative = output_canon.lexically_relative(replay_canon);
  if (!relative.empty() && *relative.begin() != "..") {
    ConsoleLine(std::cerr)
        << "launcher: --output-dir must not be the replayed session's "
           "directory\n";
    return 1;
  }
  const auto spec =
      std::find_if(specs.begin(), specs.end(),
                   [&](const NodeSpec& s) { return s.name == options_.only; });
  if (spec == specs.end()) {
    ConsoleLine(std::cerr) << "launcher: --only " << options_.only
                           << " names no roster member of "
                           << options_.config_path << "\n";
    return 1;
  }
  if (spec->name == kHardwareNodeName || spec->sim_gateway ||
      spec->studio_bridge) {
    ConsoleLine(std::cerr) << "launcher: " << spec->name
                           << " is not a talos node and has no input replay\n";
    return 1;
  }

  // A replay of another hardware protocol's session would hand the node's
  // devices layer States in another layout, decoded with this build's (one
  // that kept every length decodes, wrongly), and could not match the
  // recording it is compared with. The version is the one the session's
  // bridge recorded, else its manifest's. A session that records none is
  // replayed: its States that this build's codec rejects are no State to
  // the node (hardware_record.h, "Which logs a build can read").
  const RecordedProtocol recorded =
      RecordedProtocolVersion({options_.replay_inputs});
  if (const std::string line = recorded.Disagreement(); !line.empty()) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs << ": " << line << "\n";
  }
  if (recorded.refused()) {
    ConsoleLine(std::cerr) << "launcher: --replay-inputs "
                           << options_.replay_inputs << " was "
                           << recorded.Refusal() << ": not replayed\n";
    return 1;
  }

  const std::string log_path = NodeLogPath(options_.output_dir, spec->name, 0);
  // The node runs as it ran in the session: --sim changes what it accepts
  // (the devices layer treats the config as commissioned, which is part of
  // the config id every recorded State carries). The session's manifest
  // says; without one, this launch's --sim does.
  const bool simulation =
      SessionSimulation(options_.replay_inputs).value_or(options_.simulation);
  ConsoleLine(std::cout) << "[launcher] Replaying session "
                         << options_.replay_inputs << " into " << spec->name
                         << " (" << spec->target << ")"
                         << (simulation ? " under --sim" : "") << "; log "
                         << log_path << "\n";
  std::vector<std::string> args{spec->binary_path,
                                "--replay-inputs",
                                options_.replay_inputs,
                                "--session-id",
                                std::to_string(options_.session_id),
                                "--log",
                                log_path,
                                "--config",
                                options_.config_path};
  if (simulation) args.push_back("--sim");
  if (options_.allow_capped_replay) args.push_back("--allow-capped-replay");
  std::string error;
  const pid_t pid = SpawnProcess(std::move(args), error);
  if (pid < 0) {
    ConsoleLine(std::cerr) << "[launcher] cannot spawn " << spec->name << " ("
                           << error << ")\n";
    return 1;
  }
  int status = 0;
  while (WaitProcess(pid, &status, /*no_hang=*/false) < 0) {
    if (errno != EINTR) return 1;
  }
  FinishProcessGroup(pid);
  const bool clean =
      ProcessExitedNormally(status) && ProcessExitCode(status) == 0;
  ConsoleLine(std::cout) << "[launcher] " << spec->name << " finished ("
                         << ExitReason(status) << ")\n";
  return clean ? 0
               : (ProcessExitedNormally(status) ? ProcessExitCode(status) : 1);
}

}  // namespace talos::launcher
