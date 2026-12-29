#include "talOS/launcher/launcher.h"

#ifndef _WIN32
#include <unistd.h>
#endif

#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/introspection/hardware_lint.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/launcher_internal.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/launcher/sleep_guard.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/process.h"
#include "talOS/rtms/rtms.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

constexpr int kMaxRefusalErrorsShown = 5;

// Phase one's report, warnings included.
void PrintDeclaredGraph(const std::vector<NodeDescription>& described,
                        const std::vector<naming::Diagnostic>& diagnostics,
                        std::size_t declared_topics,
                        const std::string& graph_path) {
  std::size_t answered = 0;
  for (const auto& node : described) answered += node.answered ? 1 : 0;

  ConsoleLine(std::cout)
      << "\n================ Declared Graph ==================\n";
  ConsoleLine(std::cout) << "Nodes described: " << answered << "/"
                         << described.size() << ", topics: " << declared_topics
                         << "\n";
  for (const auto& node : described) {
    ConsoleLine line{std::cout};
    line << "  " << (node.answered ? "\u2022" : "?") << " " << node.roster_name;
    if (node.answered) {
      line << " (" << node.declared.sources.size() << " sources)\n";
    } else {
      line << (node.missing ? " (not built)\n" : " (not described)\n");
    }
  }
  for (const auto& diagnostic : diagnostics) {
    auto& out =
        diagnostic.severity == naming::Severity::ERROR ? std::cerr : std::cout;
    ConsoleLine(out) << "  " << diagnostic.ToString() << "\n";
  }
  ConsoleLine(std::cout) << "Graph written to: " << graph_path << "\n";
  ConsoleLine(std::cout)
      << "==================================================\n";
}

// What a launch that started the roster in a shared-memory namespace
// (TALOS_SHM_NAMESPACE, Bazel's TEST_TMPDIR) leaves of its own besides its
// topic segments, removed when RunSession returns: the registry segment and
// its writer lock file, once no row of the registry is held by a running
// process of another session, and the session lock file. A namespace is
// rarely used twice, so each would otherwise stay until reboot: the segment
// in shared memory, the lock files in introspect::LockDirectory() (but for
// Bazel's TEST_TMPDIR, removed with the test). Not done outside a
// namespace: there the ordinary names are one set per host, which a node or
// tool run without a launcher may share. Skipped while an exception unwinds,
// when members may still run.
class NamespaceNames {
 public:
  NamespaceNames(const std::shared_ptr<const SessionLock>& session_lock,
                 uint64_t session_id)
      : session_lock_{session_lock}, session_id_{session_id} {}
  NamespaceNames(const NamespaceNames&) = delete;
  NamespaceNames& operator=(const NamespaceNames&) = delete;

  // The registry is removed only once the launch has prepared it.
  void RegistryPrepared() { registry_prepared_ = true; }

  ~NamespaceNames() {
    if (std::uncaught_exceptions() > 0 || !session_lock_) return;
    const std::string registry = ShmObjectName(introspect::kRegistryPath);
    if (!registry.starts_with("/~")) return;
    if (registry_prepared_)
      static_cast<void>(introspect::RemoveRegistryUnlessHeld(session_id_));
    // Still held, so no other launch's: removed before the lock is released
    // (SessionLock's destructor, after this one). Not when the path names
    // another file (Refresh false): that may be another launch's.
    if (session_lock_->Refresh()) {
      std::error_code ec;
      std::filesystem::remove(session_lock_->path(), ec);
    }
  }

 private:
  const std::shared_ptr<const SessionLock>& session_lock_;
  uint64_t session_id_;
  bool registry_prepared_{false};
};

}  // namespace

std::string RegistryCapacityError(const introspect::RegistryReader& reader,
                                  std::size_t registering) {
  const auto held = reader.held_rows();
  if (held.size() + registering <= introspect::kMaxNodes) return {};
  std::string holders;
  for (const auto& row : held) {
    if (!holders.empty()) holders += ", ";
    holders += (row.name.empty() ? std::string{"?"} : row.name) + " (pid " +
               std::to_string(row.pid) + ")";
  }
  return "the node registry has " + std::to_string(held.size()) + " of " +
         std::to_string(introspect::kMaxNodes) +
         " rows held by live processes (" + holders + "), and this roster's " +
         std::to_string(registering) +
         " nodes need a row each; a node without one would be killed as "
         "unregistered. Stop those processes first";
}

bool ResolveMaxRestarts(const config::RobotConfig& robot_config,
                        const LauncherOptions& options, int& out,
                        std::string& error) {
  if (options.max_restarts) {
    if (*options.max_restarts < 0) {
      error = "--max-restarts must be >= 0";
      return false;
    }
    out = *options.max_restarts;
    return true;
  }
  const auto node =
      talos::config::TomlData(robot_config)["robot"]["max_restarts"];
  if (!node) {
    out = kDefaultMaxRestarts;
    return true;
  }
  const auto* value = node.as_integer();
  if (value == nullptr || value->get() < 1 ||
      value->get() > std::numeric_limits<int>::max()) {
    error =
        "[robot] max_restarts must be an integer >= 1 (only --max-restarts 0 "
        "disables restarts)";
    return false;
  }
  out = static_cast<int>(value->get());
  return true;
}

Launcher::Launcher(LauncherOptions options) : options_{std::move(options)} {
  if (options_.session_id == 0) options_.session_id = GenerateSessionId();
#ifdef _WIN32
  const std::filesystem::path default_root =
      std::filesystem::temp_directory_path() / "talos_logs";
#else
  const std::filesystem::path default_root{"/tmp/talos_logs"};
#endif
  const std::filesystem::path root =
      options_.output_dir.empty() ? default_root
                                  : std::filesystem::path{options_.output_dir};
  log_root_ = root.string();
  options_.output_dir = (root / std::to_string(options_.session_id)).string();
}

int Launcher::Run() {
  // Declared first, so destroyed last: when RunSession returns, a roster
  // launch's stop handlers give way to the dispositions the launcher's
  // caller set only after it has returned, which is after Supervise has
  // reaped every member's run and killed its group (or no member was
  // spawned, and DescribeGraph reaped every probe), and after RunSession's
  // locals have unlinked the session's topic segments and released the
  // session lock (but for a lock refresh the session's end left in its call
  // on the session file thread, which holds it until that call returns);
  // and after the output drains have stopped and the session
  // directory's lock is released, below. Until then a stop is the
  // launcher's orderly one: none is lost, and none takes a default action
  // (ending the launcher) while a member, a probe or a segment of the
  // session exists. Afterwards there is nothing left for it to stop. An
  // exception that escapes RunSession once members are spawned puts the
  // dispositions back while those members still run: main.cc then returns
  // 1, and each member's guardian kills its group as the launcher exits.
  internal::StopSignals stop_signals;
  // A session must not end because whoever reads the launcher's stdout or
  // stderr went away (a `tee` or a log pipe closing): its writes then fail
  // with EPIPE, which LauncherOutput survives (REQ-OPS-33). Children start
  // with the default again (SpawnProcess). Unlike the stop signals it is
  // never put back: LauncherOutput::Stop may leave a writer thread blocked
  // in a write to a stdout or stderr nobody reads (it detaches it after its
  // grace), and that write failing with EPIPE after Run returns must not
  // end the process.
#ifdef SIGPIPE
  std::signal(SIGPIPE, SIG_IGN);
#endif
  // From here no launcher thread writes to descriptors 1 and 2 itself.
  try {
    launcher_output_.emplace();
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what()
                           << "; nothing was started\n";
    return 1;
  }
  const int status = RunSession(stop_signals);
  // Every member has been reaped, so its pipe has ended; then the
  // launcher's own lines get the descriptors' linger.
  if (output_) output_->Stop();
  output_.reset();
  launcher_output_.reset();
  session_directory_.reset();
  return status;
}

int Launcher::RunSession(internal::StopSignals& stop_signals) {
  session_lock_ = nullptr;
  if (options_.check_session_lock) {
    std::string error;
    const auto lock = options_.acquire_session_lock(error, nullptr);
    if (!lock) {
      ConsoleLine(std::cerr) << "launcher: " << error << "\n";
      return 1;
    }
    return 0;
  }
  if (options_.describe_timeout_ms <= 0) {
    constexpr std::string_view kMessage = "--describe-timeout-ms must be > 0";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (options_.duration_s < 0) {
    constexpr std::string_view kMessage = "--duration-s must be >= 0";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // The flag overrides every graph refusal, the safety ones included
  // (REQ-SAFE-27/28) and the live-endpoint refusal, so it never reaches a
  // real controller: --sim requires the loopback remote (below). Refused
  // before the config is read, so nothing is probed, written or spawned.
  if (options_.allow_graph_errors && !options_.simulation) {
    constexpr std::string_view kMessage =
        "--allow-graph-errors is accepted only with --sim; nothing was "
        "described or started";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // Alone it would start the roster, which whoever passed it meant to check.
  if (options_.describe_as_launch && !options_.describe_only) {
    constexpr std::string_view kMessage =
        "--describe-as-launch requires --describe-only; nothing was described "
        "or started";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (!options_.sim_gateway_args.empty() && !options_.start_sim_gateway) {
    constexpr std::string_view kMessage =
        "--sim-gateway-arg requires --start-sim-gateway";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  if (options_.allow_capped_replay && options_.replay_inputs.empty()) {
    constexpr std::string_view kMessage =
        "--allow-capped-replay requires --replay-inputs SESSION_DIR";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // The launcher gives the simulator the bridge's ports (SimulatorArgs); a
  // port written by hand as well could only disagree with the bridge's.
  for (const std::string& arg : options_.sim_gateway_args) {
    if (IsSimulatorPortArg(arg)) {
      const std::string message =
          "--sim-gateway-arg " + arg +
          " is refused: the launcher passes the simulator --port "
          "and --remote-port from [robot] controller_port and "
          "local_port, or from its --remote-port and --local-port; "
          "set those instead";
      ConsoleLine(std::cerr) << "launcher: " << message << "\n";
      return RefuseLaunch(message, nullptr, stop_signals);
    }
  }
  std::string bundle_error;
  if (!LoadBundle(options_, bundle_error)) {
    ConsoleLine(std::cerr) << "launcher: " << bundle_error << "\n";
    return RefuseLaunch(bundle_error, nullptr, stop_signals);
  }
  if (options_.config_path.empty()) {
    constexpr std::string_view kMessage =
        "--config PATH or --bundle PATH is required";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, nullptr, stop_signals);
  }
  // Recorded absolute (manifest.json, graph.json, every member's --config):
  // a relative path names nothing once the launcher's working directory is
  // forgotten.
  const bool config_was_relative =
      std::filesystem::path{options_.config_path}.is_relative();
  {
    std::error_code cwd_error;
    const auto absolute =
        std::filesystem::absolute(options_.config_path, cwd_error);
    if (!cwd_error) options_.config_path = absolute.lexically_normal().string();
  }
  if (options_.replay_inputs.empty() != options_.only.empty()) {
    ConsoleLine(std::cerr)
        << "launcher: --replay-inputs SESSION_DIR and --only NODE go "
           "together\n";
    return 1;
  }
  // A run that starts the roster owns the namespace's topics and registry
  // for its lifetime. --describe-only probes, and --replay-inputs runs one
  // node on recorded topics, without shared memory (RunOnRecordedInputs).
  const bool starts_roster =
      !options_.describe_only && options_.replay_inputs.empty();
  // Before the first thing such a launch creates that outlives it (the
  // session lock, its session directory, the probes, the topic segments,
  // the manifest): from here a stop request is an orderly stop at whatever
  // step it finds the launch (stopped_before_start below).
  if (starts_roster) stop_signals.Install();
  // The launch stops before its roster starts: only what a launch that
  // recorded nothing holds exists yet (README "Session segments and logs"),
  // and the stop's exit status is 0, as for any requested stop.
  const auto stopped_before_start =
      [&] {
        if (!starts_roster || !process::stop_requested.load()) return false;
        ConsoleLine(std::cout)
            << "[launcher] stop requested before the session started; "
               "nothing was started\n";
        return true;
      };
  session_lock_ = nullptr;
  // Shared with a lock refresh the session file thread may still be in.
  std::shared_ptr<const SessionLock> session_lock;
  // Destroyed before the lock, after the topic segments (declared later).
  NamespaceNames namespace_names{session_lock, options_.session_id};
  // The launcher's own reference goes with RunSession's locals, so the lock
  // is released when they are (Run's stop dispositions come back after).
  struct DropSessionLock {
    std::shared_ptr<const SessionLock>& held;
    explicit DropSessionLock(std::shared_ptr<const SessionLock>& lock)
        : held{lock} {}
    DropSessionLock(const DropSessionLock&) = delete;
    DropSessionLock& operator=(const DropSessionLock&) = delete;
    ~DropSessionLock() { held = nullptr; }
  } drop_session_lock{session_lock_};
  // The lock file is absent and the log root's full filesystem has no room
  // to create it (SessionLock::Acquire, LockSharesLogFilesystem): retention,
  // which may free that room, runs without the lock (Pruning::kUnlocked),
  // and the lock is taken after it.
  bool lock_needs_room = false;
  std::string lock_error;
  // False when the launch is refused: the lock is neither held nor waiting
  // for room retention can free.
  const auto take_lock = [&] {
    bool no_room = false;
    if (auto taken = options_.acquire_session_lock(lock_error, &no_room)) {
      session_lock = std::make_shared<const SessionLock>(std::move(*taken));
    } else {
      session_lock = nullptr;
    }
    session_lock_ = session_lock;
    lock_needs_room = !session_lock && no_room && LockSharesLogFilesystem();
    return session_lock != nullptr || lock_needs_room;
  };
  if (starts_roster) {
    if (!take_lock()) {
      ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
      return RefuseLaunch(lock_error, nullptr, stop_signals);
    }
    if (lock_needs_room) {
      ConsoleLine(std::cerr)
          << "[launcher] " << lock_error
          << "; retention runs first, then the lock is taken\n";
    }
  }
  // Nothing is written to the log root until retention has run: on a full
  // log disk it is what makes room for the new session's directory.

  config::RobotConfig robot_config;
  try {
    robot_config = config::ParseRobotConfig(options_.config_path);
  } catch (const std::exception& e) {
    const std::string message =
        "failed to load config from " + options_.config_path + ": " + e.what();
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    if (config_was_relative) {
      std::error_code cwd_ec;
      const auto cwd = std::filesystem::current_path(cwd_ec);
      if (!cwd_ec) {
        ConsoleLine(std::cerr)
            << "launcher: working directory is " << cwd
            << "; run from the repository root or pass an absolute "
               "--config path\n";
      }
    }
    return RefuseLaunch(message, nullptr, stop_signals);
  }
  // A simulation config (its gains, bindings and travel) never drives real
  // hardware. --describe-only and --replay-inputs touch none, but
  // --describe-as-launch asks --describe-only for the launch's verdict.
  // Of the launch's other refusals before its probes, this is the only one
  // that needs no lock, shared memory, socket or process: the session lock
  // (held by the session a check runs beside) and the registry's
  // preparation and capacity stay the launch's alone.
  if (robot_config.simulation_only && !options_.simulation &&
      (starts_roster || options_.describe_as_launch)) {
    const std::string message =
        options_.config_path + " sets [robot] simulation_only = true; " +
        (options_.describe_as_launch
             ? "a launch of it without --sim is refused, so it cannot be "
               "installed as the robot's; nothing was started"
             : "run it with --sim (or --describe-only); nothing was started");
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string effective_remote;
  try {
    effective_remote = EffectiveRemoteAddress(robot_config, options_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  if (options_.simulation && effective_remote != "127.0.0.1") {
    const std::string message =
        "--sim requires remote 127.0.0.1; effective remote " + effective_remote;
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string effective_local_address;
  try {
    effective_local_address = EffectiveLocalAddress(robot_config, options_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  if (options_.simulation && !effective_local_address.empty() &&
      effective_local_address != "127.0.0.1") {
    const std::string message =
        "--sim requires local_address unset or 127.0.0.1; effective local "
        "address " +
        effective_local_address;
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  std::string restart_error;
  int max_restarts = kDefaultMaxRestarts;
  if (!ResolveMaxRestarts(robot_config, options_, max_restarts,
                          restart_error)) {
    ConsoleLine(std::cerr) << "launcher: " << restart_error << "\n";
    return RefuseLaunch(restart_error, &robot_config, stop_signals);
  }
  if (options_.restart_window_ms <= 0 || options_.heartbeat_periods <= 0 ||
      options_.heartbeat_startup_grace_ms < 0) {
    constexpr std::string_view kMessage =
        "restart window and heartbeat periods must be positive; startup grace "
        "must be nonnegative";
    std::cerr << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, &robot_config, stop_signals);
  }
  restart_limits_ = {max_restarts,
                     std::chrono::milliseconds{options_.restart_window_ms}};

  auto node_specs = DiscoverNodes(robot_config, options_);
  // Kept in the session manifest (REQ-OPS-30).
  std::string studio_bridge_left_out;
  if (options_.start_studio_bridge && BundleWithoutStudio(options_)) {
    studio_bridge_left_out =
        "this bundle carries no Studio (its talos_bundle sets no "
        "studio_bridge and studio_webroot)";
    ConsoleLine(std::cerr) << "[launcher] " << studio_bridge_left_out
                           << "; session runs without Studio\n";
  }
  if (node_specs.empty()) {
    constexpr std::string_view kMessage = "no nodes declared in config";
    ConsoleLine(std::cerr) << "launcher: " << kMessage << "\n";
    return RefuseLaunch(kMessage, &robot_config, stop_signals);
  }
  // A member's name is its file names (<name>.log, <name>.tlog) and its
  // registry row. A subsystem keyed by the name of a member the launcher
  // adds (the hardware bridge always, the sim gateway and the Studio bridge
  // when this roster has them) is refused, naming the key, whether or not
  // the table has a `node`: with one, either member would take the other's
  // files and the launcher's own would be taken for the robot's node, or the
  // reverse; without one, its keys and devices would be judged against the
  // launcher's member, which reads no subsystem table of its own.
  if (const toml::table* subsystems =
          talos::config::TomlData(robot_config)["subsystems"].as_table()) {
    for (const NodeSpec& spec : node_specs) {
      const bool added = spec.studio_bridge || spec.sim_gateway ||
                         spec.name == kHardwareNodeName;
      if (!added || !subsystems->contains(spec.name)) continue;
      const std::string message =
          "[subsystems." + spec.name + "] has the name of the launcher's own " +
          (spec.studio_bridge
               ? "Studio bridge, which --start-studio-bridge adds"
               : "roster member of that name") +
          "; rename the subsystem";
      ConsoleLine(std::cerr) << "launcher: " << message << "\n";
      return RefuseLaunch(message, &robot_config, stop_signals);
    }
  }
  // A member's name is its file names (<name>.log, <name>.tlog). One that
  // breaks the node-name rule is a graph error the lint reports, but
  // --allow-graph-errors overrides the lint, and such a name can take a file
  // that is not its own: `talos` writes the launcher's talos.log, and so does
  // `Talos` on a case-insensitive file system (macOS's default APFS). This
  // refusal is unconditional.
  for (const NodeSpec& spec : node_specs) {
    const auto problem = naming::CheckNodeName(spec.name);
    if (!problem) continue;
    const std::string message =
        "roster member '" + spec.name + "': " + *problem +
        "; refused even with --allow-graph-errors, since the name is its "
        "output and event log file names (the launcher's own is " +
        std::string{kLauncherOutputFile} + ")";
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  // Checked again right before retention lists the log root: another
  // launch may have taken the lock meanwhile.
  if (lock_needs_room && !take_lock()) {
    ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
    return RefuseLaunch(lock_error, &robot_config, stop_signals);
  }
  const internal::Pruning pruning = session_lock ? internal::Pruning::kLocked
                                    : lock_needs_room
                                        ? internal::Pruning::kUnlocked
                                        : internal::Pruning::kNone;
  std::string retention_record;
  const uint64_t session_log_budget = ApplyRetention(
      robot_config, node_specs.size(), pruning, retention_record);
  if (lock_needs_room && (!take_lock() || !session_lock)) {
    ConsoleLine(std::cerr) << "launcher: " << lock_error << "\n";
    internal::ReportUnwrittenRetention(retention_record);
    return RefuseLaunch(lock_error, &robot_config, stop_signals);
  }
  if (!CreateSessionDirectory(robot_config, node_specs.size(),
                              pruning != internal::Pruning::kNone,
                              retention_record)) {
    return RefuseLaunch(
        "cannot create or lock session directory " + options_.output_dir,
        &robot_config, stop_signals);
  }
  launcher_output_->Record(options_.output_dir + "/" +
                           std::string{kLauncherOutputFile});
  if (!options_.replay_inputs.empty()) {
    return RunOnRecordedInputs(node_specs);
  }
  // Before any probe, so an unusable registry refuses the launch at once
  // rather than after the roster is described.
#ifdef _WIN32
  // Declared after `namespace_names` so the mapping closes before
  // `~NamespaceNames()` attempts cleanup, while keeping a pagefile-backed
  // Win32 registry section alive across the session.
  std::optional<introspect::RegistryMapping> win_registry_pin;
#endif
  if (starts_roster) {
    namespace_names.RegistryPrepared();
    try {
      introspect::PrepareRegistry();
#ifdef _WIN32
      win_registry_pin.emplace(introspect::kRegistryPath, /*read_only=*/false);
#endif
    } catch (const std::exception& e) {
      ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
      return RefuseLaunch(e.what(), &robot_config, stop_signals);
    }
  }

  // Phase one: describe and lint before anything starts.
  std::vector<NodeDescription> described;
  std::vector<naming::Diagnostic> diagnostics;
  try {
    diagnostics = DescribeGraph(
        node_specs, options_, described, TargetSourcesOf(robot_config),
        TargetModeSourcesOf(robot_config), robot_config.require_target_coverage,
        TargetLanesOf(robot_config), starts_roster ? process::StopFd() : -1);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  // A stop kills the probes it finds running (ProbeDescribe), so their
  // descriptions are not the roster's: nothing is linted or recorded.
  if (stopped_before_start()) return 0;
  for (auto& finding : LintParameterUnits(robot_config)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding :
       LintParameterKeys(robot_config, described, options_.config_path)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintRemapEntries(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintPythonActuatorPeriods(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : LintTelemetryConfig(robot_config, described)) {
    diagnostics.push_back(std::move(finding));
  }
  for (auto& finding : naming::CheckHardwareConfig(
           robot_config.hardware, robot_config.systemcore_can_s2_fd)) {
    diagnostics.push_back(std::move(finding));
  }
  if (effective_local_address.empty() && !options_.simulation &&
      effective_remote != "127.0.0.1") {
    diagnostics.push_back(
        {naming::Severity::WARNING, std::string{kHardwareNodeName},
         "[robot] local_address is unset; hardware_node binds 0.0.0.0 and may "
         "pick another interface on route changes (set [robot] local_address "
         "or --local-address)"});
  }
  const std::size_t declared_topics = CountDeclaredTopics(described);

  const std::string graph_path = options_.output_dir + "/graph.json";
  std::string graph_error;
  if (!WriteFileAtomically(
          graph_path,
          GraphToJson(options_.session_id, options_.config_path, described,
                      diagnostics, options_.bundle_config_sha256,
                      CanBusNamesOf(robot_config)),
          options_.sync_file, graph_error)) {
    const std::string message = "cannot write " + graph_path + " (" +
                                graph_error + "); nothing was started";
    ConsoleLine(std::cerr) << "launcher: " << message << "\n";
    return RefuseLaunch(message, &robot_config, stop_signals);
  }
  PrintDeclaredGraph(described, diagnostics, declared_topics, graph_path);
  // Its warning is in the graph above; an observer's absence stops nothing.
  if (auto reason = DropUnansweredStudioBridge(node_specs, described)) {
    studio_bridge_left_out = std::move(*reason);
  }

  // Checked after dropping an unanswered Studio bridge so an absent observer
  // never causes an off-by-one capacity refusal.
  if (starts_roster) {
    try {
      // Every remaining member registers a row, including the sim gateway and
      // Studio's bridge when present.
      const std::string full = RegistryCapacityError(
          introspect::RegistryReader{}, node_specs.size());
      if (!full.empty()) {
        ConsoleLine(std::cerr) << "launcher: " << full << "\n";
        return RefuseLaunch(full, &robot_config, stop_signals);
      }
    } catch (const std::exception& e) {
      ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
      return RefuseLaunch(e.what(), &robot_config, stop_signals);
    }
  }

  if (naming::HasError(diagnostics) && !options_.allow_graph_errors) {
    ConsoleLine(std::cerr)
        << "launcher: the declared graph has errors; refusing to "
           "start. Fix the errors above, or, in simulation, pass "
           "--allow-graph-errors with --sim to launch anyway.\n";
    std::string details;
    int error_count = 0;
    for (const auto& diagnostic : diagnostics) {
      if (diagnostic.severity != naming::Severity::ERROR) continue;
      if (error_count < kMaxRefusalErrorsShown) {
        if (!details.empty()) details += "; ";
        details += diagnostic.ToString();
      }
      ++error_count;
    }
    if (details.empty()) {
      details = "the declared graph has errors";
    } else if (error_count > kMaxRefusalErrorsShown) {
      details += " (+" + std::to_string(error_count - kMaxRefusalErrorsShown) +
                 " more)";
    }
    return RefuseLaunch(details, &robot_config, stop_signals);
  }
  if (options_.describe_only) {
    ConsoleLine(std::cout) << "[launcher] describe-only: nothing was started\n";
    return 0;
  }
  if (stopped_before_start()) return 0;

  // Phase two. The session's topics exist before any node does, and until
  // the session ends.
  std::vector<RTMSQueue> segments;
  try {
    segments = CreateSessionSegments(described);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what() << "\n";
    return RefuseLaunch(e.what(), &robot_config, stop_signals);
  }
  ConsoleLine(std::cout) << "[launcher] Created " << segments.size()
                         << " session-owned topic segments\n";
  // Declared after `segments` so the observer reader detaches before the
  // session unlinks `/hw/status`.
  std::unique_ptr<internal::BridgeStatusObserver> status_observer =
      internal::BridgeStatusObserver::Open(described);
  if (options_.session_segments_created) options_.session_segments_created();

  SessionManifest manifest;
  manifest.session_id = options_.session_id;
  manifest.config_path = options_.config_path;
  manifest.config_sha256 = options_.bundle_config_sha256;
  manifest.git_revision = options_.bundle_git_revision;
  manifest.git_dirty = options_.bundle_git_dirty;
  manifest.talos_git_revision = options_.bundle_talos_git_revision;
  manifest.talos_git_dirty = options_.bundle_talos_git_dirty;
  manifest.output_dir = options_.output_dir;
  // Recorded since the session directory's creation (above).
  manifest.launcher_log =
      options_.output_dir + "/" + std::string{kLauncherOutputFile};
  manifest.simulation = options_.simulation;
  // What session_report judges the /hw/state cadence and gaps against.
  manifest.period_us = robot_config.hardware.period_us;
  manifest.command_timeout_us = robot_config.hardware.command_timeout_us;
  // Studio draws the field's outline from it (REQ-DEV-51).
  if (robot_config.field) {
    manifest.field =
        SessionManifest::Field{.length_m = robot_config.field->length_m,
                               .width_m = robot_config.field->width_m};
  }
  manifest.declared_topics = declared_topics;
  manifest.studio_bridge_left_out = studio_bridge_left_out;
  manifest.start_wall_ns = WallClockNanos();
  session_manifest_ = manifest;
  PersistManifest({});

  // Every member's stdout and stderr, drained into its <name>.log.
  try {
    output_.emplace(&*launcher_output_);
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr) << "launcher: " << e.what()
                           << "; nothing was started\n";
    return 1;
  }

  std::vector<NodeProcessInfo> procs;
  procs.reserve(node_specs.size());
  std::optional<std::size_t> sim_gateway_index;
  for (std::size_t i = 0; i < node_specs.size(); ++i) {
    const auto& spec = node_specs[i];
    NodeProcessInfo& proc = procs.emplace_back();
    proc.name = spec.name;
    proc.target = spec.target;
    proc.critical = !spec.studio_bridge && spec.critical;
    proc.studio_bridge = spec.studio_bridge;
    proc.binary_path = spec.binary_path;
    proc.binary_sha256 = FileSha256(spec.binary_path);
    // The sim gateway and Studio bridge write no .tlog event log.
    if (!spec.sim_gateway && !spec.studio_bridge) {
      proc.log_path = NodeLogPath(options_.output_dir, spec.name, 0);
    } else if (spec.sim_gateway &&
               !HasSimulatorScheduleStartArg(options_.sim_gateway_args)) {
      sim_gateway_index = i;
    }
    proc.described = described[i].answered;
    if (!proc.log_path.empty()) proc.log_paths.push_back(proc.log_path);
  }
  const LogSplit log_split =
      internal::LogBudgets(procs, described, robot_config, session_log_budget);
  ConsoleLine(std::cout) << "[launcher] Event-log window "
                         << (log_split.window.count() > 0
                                 ? std::to_string(log_split.window.count()) +
                                       " us"
                                 : std::string{"none (segments end on bytes)"})
                         << "\n";
  // Synced before any node starts; once the session file thread starts below,
  // every supervision manifest version is synced off this thread via
  // SessionFileJob::kManifestWrite (PersistManifest).
  PersistManifest(procs, /*durable=*/true);

  // Hold a macOS IOKit PreventSystemSleep assertion for the running session's
  // lifetime (no-op on Linux) as defense-in-depth independent of `pmset sleep
  // 0` against idle or DarkWake maintenance sleep (TODO.md DEPLOY-1).
  std::string sleep_guard_error;
  const SleepGuard sleep_guard = SleepGuard::Acquire(
      "talOS session " + std::to_string(options_.session_id),
      &sleep_guard_error);
  if (!sleep_guard_error.empty()) {
    ConsoleLine(std::cerr)
        << "[launcher] warning: could not acquire macOS PreventSystemSleep "
           "assertion ("
        << sleep_guard_error << "); continuing without sleep guard\n";
  }

  // The deadline starts with the session, so a bridge that never comes up
  // cannot push the session's end out.
  const auto deadline = [&] {
    if (options_.duration_s <= 0) return SupervisionTime::max();
    const auto start = options_.supervision_clock();
    const auto offset = std::chrono::duration_cast<SupervisionTime::duration>(
        std::chrono::seconds{static_cast<int64_t>(options_.duration_s)});
    if (start > SupervisionTime::max() - offset) return SupervisionTime::max();
    return start + offset;
  }();

  const uint16_t remote_port = EffectiveRemotePort(robot_config, options_);
  const uint16_t local_port = EffectiveLocalPort(robot_config, options_);
  ConsoleLine(std::cout) << "[launcher] Starting session "
                         << options_.session_id << " with " << procs.size()
                         << " nodes...\n";
  if (effective_local_address.empty()) {
    ConsoleLine(std::cout) << "[launcher] Controller " << effective_remote
                           << ":" << remote_port << " (local port "
                           << local_port << ")\n";
  } else {
    ConsoleLine(std::cout) << "[launcher] Controller " << effective_remote
                           << ":" << remote_port << " (local "
                           << effective_local_address << ":" << local_port
                           << ")\n";
  }

  // From the segments on, a stop ends the session through supervision and
  // the final manifest, as any stop does: a member it finds not yet started
  // is never started, and has no run.
  std::vector<internal::NodeLaunch> launches(procs.size());
  // Supervision's file work (TrimRunLogs, a capped log's line, the schedule
  // start file, the lock refresh, and manifest.json writes) runs on this
  // thread, never on its own. Started before any member: a host that refuses a
  // thread (EAGAIN) then refuses the launch with nothing running, rather than
  // ending RunSession by an exception with every member up, which no two-phase
  // stop would end.
  session_files_ = std::make_unique<SessionFileWorker>(
      procs.size(), options_.session_file_job,
      [] { SupervisionWakeup::Wake(); });
  // On exception unwind before FinalizeSession resets session_files_, drain
  // within kSessionFileDrain and flush any pending notices/warnings while
  // launcher_output_ and session_directory_ are still live.
  struct DrainSessionFiles {
    explicit DrainSessionFiles(std::unique_ptr<SessionFileWorker>& worker_ref)
        : worker{worker_ref} {}
    ~DrainSessionFiles() {
      if (!worker) return;
      worker->Stop([] {});
      for (const SessionFileResult& result : worker->Take()) {
        if (!result.notice.empty()) ConsoleLine(std::cout) << result.notice;
        if (!result.warning.empty()) ConsoleLine(std::cerr) << result.warning;
      }
      worker.reset();
    }
    DrainSessionFiles(const DrainSessionFiles&) = delete;
    DrainSessionFiles& operator=(const DrainSessionFiles&) = delete;
    std::unique_ptr<SessionFileWorker>& worker;
  } drain_session_files{session_files_};
  bool file_thread_refused = false;
  try {
    options_.start_session_file_thread(*session_files_);
  } catch (const std::system_error& e) {
    file_thread_refused = true;
    ConsoleLine(std::cerr) << "[launcher] cannot start the session file "
                              "thread ("
                           << e.what() << "); nothing was started\n";
  }
  if (!file_thread_refused) {
    SpawnRoster(node_specs, described, robot_config, log_split, graph_path,
                manifest, procs, launches);
  }
  PersistManifest(procs);

  // Nothing runs when the file thread was refused: nothing to supervise.
  if (!file_thread_refused) {
    Supervise(manifest, procs, launches, sim_gateway_index,
              status_observer.get(), deadline);
  }
  return FinalizeSession(manifest, procs, launches, file_thread_refused);
}

}  // namespace talos::launcher
