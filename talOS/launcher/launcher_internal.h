#pragma once

// Package-private interfaces shared across the translation units of
// //talOS/launcher:launcher_lib. Not part of the public API (launcher.h).

#ifndef _WIN32
#include <sys/types.h>
#endif

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/launcher/session.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/supervision_policy.h"
#include "talOS/process/realtime_outcome.h"
#include "talOS/rtms/rtms.h"

namespace talos::launcher::internal {

// A roster-starting launch's stop handlers for the length of one Run:
// Install saves the dispositions of SIGINT, SIGTERM and SIGHUP it finds,
// then installs the handlers; the destructor puts the saved dispositions
// back. Run owns one, so they are put back on every return path, in the
// order Run states.
class StopSignals {
 public:
  StopSignals() = default;
  ~StopSignals();
  StopSignals(const StopSignals&) = delete;
  StopSignals& operator=(const StopSignals&) = delete;
  StopSignals(StopSignals&&) = delete;
  StopSignals& operator=(StopSignals&&) = delete;

  // Installs SIGINT, SIGTERM and (unless ignored at start, e.g. `nohup`)
  // SIGHUP handlers that call process::RequestStop and wake Supervise.
  void Install();

 private:
#ifndef _WIN32
  static constexpr std::array kSignals{SIGINT, SIGTERM, SIGHUP};
  std::array<struct sigaction, kSignals.size()> saved_{};
#endif
  bool installed_{false};
};

// Whether retention may remove anything (Launcher::ApplyRetention).
enum class Pruning {
  kNone,      // --describe-only, --replay-inputs.
  kLocked,    // Holds the session lock.
  kUnlocked,  // The lock file is absent and has no room to be created.
};

// One supervision pass's read of a run's registry row: what RunLiveness
// judges, the row's `flags`, and whatever else the caller read (`extra`).
template <typename Extra>
struct RunRow {
  RowObservation observation;
  uint32_t flags{0};
  Extra extra;
};

// Reads the row of the run `pid` started in `session_id` at `spawned_ns`
// (host monotonic): an ACTIVE row with that pid and session and a heartbeat
// at or after the spawn. An earlier run's row whose pid this run reuses,
// left active by its kill until the next claim frees it, beats before it.
// Loads from the mapped segment only: no lock, no disk.
template <typename Read>
auto ReadRunRow(const introspect::RegistryMapping* registry, pid_t pid,
                uint64_t session_id, int64_t spawned_ns, Read&& read)
    -> std::optional<RunRow<
        std::invoke_result_t<Read&, const introspect::NodeRecord&, uint32_t>>> {
  constexpr auto kActive = static_cast<uint64_t>(introspect::SlotState::ACTIVE);
  if (registry == nullptr) return std::nullopt;
  for (const auto& record : registry->header()->nodes) {
    const auto generation = record.generation.load(std::memory_order_acquire);
    if (record.state.load(std::memory_order_acquire) != kActive) continue;
    if (record.pid != static_cast<uint64_t>(pid) ||
        record.session_id != session_id) {
      continue;
    }
    const auto beat =
        record.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
    if (beat < spawned_ns) continue;
    const auto dispatch = record.dispatch_count.load(std::memory_order_relaxed);
    const auto flags = record.flags.load(std::memory_order_acquire);
    auto extra = read(record, flags);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (record.generation.load(std::memory_order_relaxed) != generation ||
        record.state.load(std::memory_order_relaxed) != kActive) {
      continue;
    }
    return RunRow<decltype(extra)>{
        .observation = {.found = true,
                        .constructing =
                            (flags & introspect::kFlagConstructing) != 0,
                        .heartbeat = beat,
                        .dispatch = dispatch},
        .flags = flags,
        .extra = std::move(extra)};
  }
  return std::nullopt;
}

// Declarative supervision traits differentiating ordinary roster nodes from
// observer members (such as Studio's bridge) within the single NodeLaunch
// pipeline.
struct MemberTraits {
  // Observer member: excluded from peer continuity (RosterContinues) and
  // sim_gateway schedule readiness, records realtime outcome silently without
  // warnings, skips endpoint/delivery/recording checks, gives up rather than
  // quarantining on restart exhaustion, and is marked failed if no run settled
  // when the session ends without a stop request (REQ-OPS-30).
  bool observer{false};
  // Whether this member's final nonzero exit code sets Launcher::Run's status.
  bool affects_exit_status{true};
  // Whether child stdout/stderr are echoed to the launcher console.
  bool echo_output{true};
  // Whether a clean exit (status 0) while the session runs restarts on the
  // non-critical schedule (true for a server such as studio_bridge).
  bool restart_on_clean_exit{false};
  // Duration a run must survive before counting as up/settled and holding the
  // session open (0 for normal nodes; kStudioBridgeSettleInterval for Studio).
  std::chrono::seconds settle_interval{0};
  // Launcher-added Studio bridge: positional Studio args, `listening <port>`
  // capture into proc.http_port & args[kStudioPortArgIndex], no .tlog.
  bool studio_bridge{false};
};

// How one roster member is spawned, and its pending restart.
struct NodeLaunch {
  MemberTraits traits;
  std::vector<std::string> args;
  std::size_t log_arg{0};  // Index of the --log value in args; 0 for none.
  // Bytes all of this member's runs may log together (its share of the
  // session budget); a restart gets half of it (RestartLogCap).
  uint64_t log_budget{0};
  // Its restarts across runs: backoff, rolling budget, quarantine.
  RestartSchedule restart;
  // The current run's progress (its row's dispatch count, or, while it
  // constructs, its heartbeat). Begun only by NewRun.
  RunLiveness liveness;
  LivenessLimits limits{};
  bool heartbeat_killed{false};
  // Event log flags of its registry rows already reported on stderr
  // (NoteRecording, once per member and kind).
  uint32_t recording_reported{0};
  // Whether this run already recorded kFlagRecorderFailed into
  // proc.recorder_failed_logs (cleared by NewRun so a later run's failure is
  // still recorded per run even after recording_reported suppressed stderr).
  bool run_recorder_failed{false};
  // This run's realtime outcome last seen in its row (NoteRealtime), so
  // late refused bits (e.g. kStepRingLock) added after an initial full or
  // partial grant are still warned about and merged into the manifest.
  std::optional<process::RealtimeOutcome> realtime_seen;
  // This run's loop has started: its registry row was seen active without
  // kFlagConstructing and with either a realtime outcome or a dispatch.
  // Cleared by NewRun.
  bool loop_started{false};
  // For the hardware bridge: whether this run's `/hw/status`
  // `protocol_version_id` was already observed and checked against
  // `protocol::kProtocolVersion`. Reset by NewRun so a restarted bridge is
  // checked again.
  bool protocol_checked{false};
  // The member answered --describe: its runs' live endpoints are compared
  // with `declared` (CheckEndpoints), once per run, after the run's row
  // has published them; `endpoints_checked` says this run's was.
  bool compare_endpoints{false};
  bool endpoints_checked{false};
  // Its probe said holds_stop: every run is spawned with the stop signals
  // held until it handles a stop (SpawnProcess's hold_stop).
  bool holds_stop{false};
  std::vector<naming::SourceShape> declared;
  // A non-critical member killed for a mismatch: never restarted.
  bool endpoints_stopped{false};
  // Why the launcher ended the current run (kRunStalled, kRunStop, ...);
  // empty while it has not tried. Its run is recorded with this reason.
  std::string_view kill_reason;
  // introspect::monotonic_now_ns() just before the current run's spawn:
  // every row the run claims has a heartbeat at or after it
  // (FinalDeliveryCounts).
  int64_t spawned_monotonic_ns{0};
  // Settle tracking for members with traits.settle_interval > 0.
  SupervisionTime last_spawn{};
  bool settled{true};
  bool came_up{true};
  // Studio bridge listening-port capture and URL announcement state.
  uint16_t studio_http_port{0};
  bool studio_port_observed{false};
  bool studio_port_announced{false};

  // True while a run with a nonzero settle_interval is live but not yet up.
  bool IsSettling(const NodeProcessInfo& proc) const {
    return traits.settle_interval > std::chrono::seconds{0} && proc.pid > 0 &&
           !proc.exited && !settled;
  }

  // Starts liveness tracking and clears per-run notes for a newly spawned run
  // (or at supervision start for every first run).
  void NewRun(SupervisionTime spawned);
};

// Observer reader on the bridge's declared `/hw/status` topic, opened after
// session segments are created and destroyed before they are unlinked so
// Supervise checks `protocol_version_id` once per bridge run
// (launcher_monitor.cc).
struct BridgeStatusObserver {
  struct Sample {
    bool received{false};
    std::optional<std::uint16_t> version;
  };

  RTMSQueue queue;
  std::size_t reader_id{0};
  ProtocolVersionField version_field;
  std::vector<std::byte> scratch;

  BridgeStatusObserver(RTMSQueue q, std::size_t id, ProtocolVersionField field,
                       std::size_t bytes);
  ~BridgeStatusObserver();
  BridgeStatusObserver(const BridgeStatusObserver&) = delete;
  BridgeStatusObserver& operator=(const BridgeStatusObserver&) = delete;

  void Drain();
  Sample ReadLatest();

  static std::unique_ptr<BridgeStatusObserver> Open(
      const std::vector<NodeDescription>& described);
};

struct LockRefreshState {
  bool lock_lost_reported{false};
  bool directory_lock_retaken_reported{false};
  bool directory_lock_lost_reported{false};
};

// What one refresh of the session's locks found: each transition, once
// (LockRefreshState), and the lines that say so, for whoever records it.
struct LockRefresh {
  bool session_lock_lost{false};
  bool directory_lock_retaken{false};
  bool directory_lock_lost{false};
  std::string lines;
};

// Refreshes the held session lock and session directory lock (either may be
// null). Supervise runs it on the session file thread; RefuseLaunch runs it
// on its own (launcher_shutdown.cc).
LockRefresh RefreshSessionLocks(const SessionLock* session_lock,
                                SessionDirectoryLock* session_directory,
                                const FlockFunction& lock_session_directory,
                                LockRefreshState& state);

// Each logging member's share of the session's log budget and shared record
// time window (launcher_process.cc).
LogSplit LogBudgets(const std::vector<NodeProcessInfo>& procs,
                    const std::vector<NodeDescription>& described,
                    const config::RobotConfig& robot_config,
                    uint64_t session_log_budget);

// Puts on stderr a retention record no session directory holds
// (launcher_retention.cc).
void ReportUnwrittenRetention(const std::string& record);

// What a reaped run's registry row says it lost as the run ended, and its
// flags (launcher_monitor.cc).
std::optional<DeliveryCounts> FinalDeliveryCounts(
    const introspect::RegistryMapping& registry, pid_t pid, uint64_t session_id,
    int64_t spawned_ns, uint32_t& flags);

// The one line each gapped run's log gets (launcher_shutdown.cc).
void PrintLogGap(const std::string& member, const std::string& log);

}  // namespace talos::launcher::internal
