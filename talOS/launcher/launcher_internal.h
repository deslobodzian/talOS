#pragma once

// Package-private interfaces shared across the translation units of
// //talOS/launcher:launcher_lib. Not part of the public API (launcher.h).

#include <sys/types.h>

#include <array>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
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
  static constexpr std::array kSignals{SIGINT, SIGTERM, SIGHUP};
  bool installed_{false};
  std::array<struct sigaction, kSignals.size()> saved_{};
};

// Whether retention may remove anything (Launcher::ApplyRetention).
enum class Pruning {
  kNone,      // --describe-only, --replay-inputs.
  kLocked,    // Holds the session lock.
  kUnlocked,  // The lock file is absent and has no room to be created.
};

// How one roster member is spawned, and its pending restart.
struct NodeLaunch {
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
