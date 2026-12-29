#pragma once

// The supervisor: Launcher runs one session of a robot config's roster
// (describe and lint, session directory and retention, spawn, supervision,
// restarts, manifest). The libraries it is built on have narrower headers:
// roster.h, describe_graph.h, spawn.h, child_output.h, session.h,
// supervision_policy.h (the restart and kill decisions), studio_bridge.h;
// log_merge.h is log_dump's.

#ifndef _WIN32
#include <sys/types.h>
#endif

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/child_output.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/file_digest.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/roster.h"
#include "talOS/launcher/service_notifier.h"
#include "talOS/launcher/session.h"
#include "talOS/launcher/session_file_worker.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/launcher/spawn.h"
#include "talOS/launcher/studio_bridge.h"
#include "talOS/launcher/supervision_policy.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::launcher {

struct LogSplit;

namespace internal {
struct BridgeStatusObserver;
struct NodeLaunch;
enum class Pruning;
class StopSignals;
}  // namespace internal

// Empty when `registering` more nodes can each claim a registry row now, else
// why not. Rows held by live processes outside this session (a viewer's test
// node, another namespace user's tools) are not swept, and a node that cannot
// claim a row runs unregistered until supervision kills it as missing, so a
// roster that does not fit is refused before anything starts.
std::string RegistryCapacityError(const introspect::RegistryReader& reader,
                                  std::size_t registering);

// `--max-restarts` wins, then `[robot] max_restarts`, then the default.
// Only the flag may be 0, which disables every restart, critical members'
// included: a robot config that did so would leave the robot without its
// drivetrain after one crash, so the key must be at least 1.
bool ResolveMaxRestarts(const config::RobotConfig& robot_config,
                        const LauncherOptions& options, int& out,
                        std::string& error);

// Why a run ended, for its NodeRun, from the reason the launcher ended it
// (`kill_reason`, empty when it did not try), whether the session is
// stopping, and its waitpid status. A kill of the launcher's own (stalled,
// endpoint_mismatch, ...) names the run whatever the status says. A stop
// does only for the endings a stop asks for -- exit 0, SIGINT, SIGTERM, or
// stop_timeout's SIGKILL -- so a node that crashes while stopping (a
// nonzero exit, SIGABRT) is a crash.
std::string_view RunEndReason(std::string_view kill_reason, bool stopping,
                              int status);

// Whether the event log at `log_path`, once its writer reports it capped
// (introspect::kFlagLogCapped), has stopped recording rather than deleted its
// oldest segment and recorded on. Only a log whose byte share holds two
// segments rotates (event::log::LogWriterOptions::max_bytes), and it has
// renamed at least one segment beside `log_path` before it deletes one, and
// keeps one beside it from then on; a log that cannot rotate never leaves
// one. Reads the log's directory.
bool CappedLogStopped(const std::string& log_path);

// The byte cap of a member's restarted run: half of the member's share
// `share` of the session budget, whatever its earlier runs used, so a restart
// knows it without reading the disk (only the runs' files say what they
// wrote) and a run restarted after one that used the whole share still
// records the match's tail. A run restarted after a short one gets less than
// the share left (README "Session segments and logs"). Never 0, which the
// writer reads as unbounded.
inline constexpr uint64_t RestartLogCap(uint64_t share) {
  return share / 2 > 0 ? share / 2 : 1;
}

// Makes room for a restarted run capped at `cap` within `share`: deletes the
// oldest files (whole segments, oldest run first) of `run_logs`, the member's
// earlier runs, until they total at most `share - cap`, never the newest file
// of the last run. Each run it shortens gets its `<log>.capped` marker
// (event::log::CappedMarkerPath) before its first file is deleted, so a crash
// between the two leaves the run marked; a marker the full disk has no room
// for does not keep the file. Returns whether it deleted a file, which the
// launcher records as the member's `log_capped`, marker or not. Reads and
// writes the session directory, so the session file thread runs it
// (SessionFileJob::kRestartTrim).
bool TrimRunLogs(const std::vector<std::string>& run_logs, uint64_t share,
                 uint64_t cap);

// The signal a stopping session sends every running member's group, once.
inline constexpr int kStopSignal = SIGINT;

// How long a stopping session gives `hardware_node` after its kStopSignal to
// quiesce (exit or set introspect::kFlagQuiesced) before SIGKILLing it and
// waiting for reap before signaling the remaining members (two-phase shutdown,
// REQ-OPS-06). A quiesced bridge still flushing its `.tlog` shares
// kStopTimeout with the remaining members.
inline constexpr std::chrono::milliseconds kBridgeStopTimeout{500};

// How long a stopping session gives the remaining members (and a quiesced
// `hardware_node` still flushing its log) after phase 2 begins before it kills
// each running member's group (SIGKILL; run reason stop_timeout).
inline constexpr std::chrono::seconds kStopTimeout{2};

// How often Supervise polls `/hw/status` while waiting for the current bridge
// run's first status message to check `protocol_version_id`. Stops once that
// run's version has been checked.
inline constexpr std::chrono::milliseconds kBridgeProtocolPoll{20};

// How often Supervise checks whether `sim_gateway` and every other running or
// restarting non-quarantined member except `studio_bridge` (observers
// included) have started their loops while waiting to write
// kSimScheduleStartFile. Stops once written or once sim_gateway exits with no
// pending restart.
inline constexpr std::chrono::milliseconds kSimScheduleStartPoll{20};

// How often Supervise polls `hardware_node`'s registry row for kFlagQuiesced
// during phase 1 of shutdown, bounded by kBridgeStopTimeout (SIGCHLD still
// wakes immediately if the bridge exits).
inline constexpr std::chrono::milliseconds kBridgeQuiescePoll{5};

// Two-phase shutdown state inside Launcher::Supervise (REQ-OPS-06).
enum class SupervisionStopPhase { kNone, kBridge, kAllSignaled };

// The timed deadlines a single pass of Launcher::Supervise considers when
// choosing how long to sleep before its next pass (REQ-OPS-45).
struct SupervisionWakeInputs {
  SupervisionTime now{};
  std::optional<std::chrono::microseconds> watchdog;
  std::optional<SupervisionTime> next_lock_refresh;
  SupervisionStopPhase stop_phase{SupervisionStopPhase::kNone};
  bool bridge_killed{false};
  SupervisionTime bridge_stop_deadline{SupervisionTime::max()};
  SupervisionTime shutdown_deadline{SupervisionTime::max()};
  SupervisionTime session_deadline{SupervisionTime::max()};
  bool sim_schedule_polling{false};
  bool bridge_protocol_polling{false};
  std::span<const SupervisionTime> member_next_looks;
  std::span<const SupervisionTime> pending_restarts;
  std::optional<SupervisionTime> settle_deadline;
};

// Earliest time the supervision loop must wake without an external event
// (child exit or stop signal), or SupervisionTime::max() when nothing is due.
SupervisionTime NextSupervisionWake(const SupervisionWakeInputs& inputs);

// Refusal record written atomically under the log root on a phase-1 refusal
// (not --describe-only or --replay-inputs), served on /drive when
// --serve-refusal and --start-studio-bridge are set.
inline constexpr std::string_view kLastRefusalFile = "last_refusal.json";

// Whether a run ended by the stop signal the launcher sent it: the session's
// stop signaled it (`kill_reason` kRunStop, or kRunStopTimeout when the
// SIGKILL found it already ended) before the launcher reaped it, and
// kStopSignal ended it (waitpid `status`). A member not yet handling a stop
// (between its exec and its stop handlers) ends so, unless its probe said
// holds_stop: its runs start with the stop held (SpawnProcess). Such a run
// is the session's own stop: it does not make the session's exit status
// nonzero, and its manifest run says so (NodeRun::stopped_by_session, which
// the exit status reads). A signal from elsewhere does not count, nor does
// the stop timeout's SIGKILL.
bool EndedByOwnStopSignal(std::string_view kill_reason, int status);

// ---------------------------------------------------------------------------
// Launcher
// ---------------------------------------------------------------------------

class Launcher {
 public:
  explicit Launcher(LauncherOptions options);

  // Lints the declared graph, then runs the roster until every node exits,
  // the duration passes or a signal arrives, and writes manifest.json.
  // Returns 0, or the last nonzero exit code of a member other than the
  // Studio bridge (an observer, whose ending the manifest records but the
  // status never reflects). With --replay-inputs
  // it runs only the --only node, on recorded topics (RunOnRecordedInputs).
  // Sets the process's SIGPIPE disposition to ignored, for good. While it
  // runs, std::cout, std::cerr and std::clog write into a LauncherOutput
  // (child_output.h), never into descriptors 1 and 2 directly, and from the
  // session directory's creation also into its talos.log; it returns once
  // they have taken what was written, or at most kLauncherOutputLinger plus
  // kLauncherOutputWriterGrace after the session ended, whatever they do
  // (LauncherOutput::Stop).
  int Run();

 private:
  // Session lifecycle orchestration (launcher.cc).
  int RunSession(internal::StopSignals& stop_signals);

  // Refusal serving, manifest persistence, and session shutdown/reporting
  // (launcher_shutdown.cc).
  int RefuseLaunch(std::string_view reason,
                   const config::RobotConfig* robot_config,
                   internal::StopSignals& stop_signals);
  void PersistManifest(const std::vector<NodeProcessInfo>& procs,
                       bool durable = false);
  int FinalizeSession(SessionManifest& manifest,
                      std::vector<NodeProcessInfo>& procs,
                      const std::vector<internal::NodeLaunch>& launches,
                      bool file_thread_refused);

  // Log retention and session directory locking (launcher_retention.cc).
  uint64_t ApplyRetention(const config::RobotConfig& config, std::size_t roster,
                          internal::Pruning pruning, std::string& record);
  bool CreateSessionDirectory(const config::RobotConfig& config,
                              std::size_t roster, bool pruned,
                              const std::string& record);
  bool LockSharesLogFilesystem() const;

  // Roster launch prep, process spawn/restart, and recorded-input replay
  // (launcher_process.cc).
  void PrepareLaunch(const NodeSpec& spec, const NodeDescription& described,
                     const NodeProcessInfo& proc,
                     const config::RobotConfig& robot_config,
                     uint64_t log_budget, std::chrono::microseconds log_window,
                     const std::string& graph_path,
                     internal::NodeLaunch& launch) const;
  void SpawnRoster(const std::vector<NodeSpec>& node_specs,
                   const std::vector<NodeDescription>& described,
                   const config::RobotConfig& robot_config,
                   const LogSplit& log_split, const std::string& graph_path,
                   SessionManifest& manifest,
                   std::vector<NodeProcessInfo>& procs,
                   std::vector<internal::NodeLaunch>& launches);
  pid_t SpawnNode(const NodeProcessInfo& proc,
                  const internal::NodeLaunch& launch, std::string& error);
  std::chrono::milliseconds ScheduleRestart(NodeProcessInfo& proc,
                                            internal::NodeLaunch& launch,
                                            SupervisionTime now);
  void HandleObserverFailure(NodeProcessInfo& proc,
                             internal::NodeLaunch& launch,
                             std::string_view what, SupervisionTime now);
  void SpawnFailed(NodeProcessInfo& proc, internal::NodeLaunch& launch,
                   SupervisionTime now, const std::string& error);
  void Restart(std::size_t member, NodeProcessInfo& proc,
               internal::NodeLaunch& launch, SupervisionTime now,
               internal::BridgeStatusObserver* status_observer);
  int RunOnRecordedInputs(const std::vector<NodeSpec>& specs);

  // Per-run health, protocol, recording, and endpoint monitoring
  // (launcher_monitor.cc).
  void CheckBridgeProtocol(
      const NodeProcessInfo& proc, internal::NodeLaunch& launch,
      internal::BridgeStatusObserver* status_observer) const;
  bool NoteRealtime(NodeProcessInfo& proc, internal::NodeLaunch& launch,
                    uint32_t flags) const;
  bool NoteRecording(std::size_t member, NodeProcessInfo& proc,
                     internal::NodeLaunch& launch, uint32_t flags);
  bool CheckEndpoints(NodeProcessInfo& proc, internal::NodeLaunch& launch,
                      const std::vector<naming::SourceShape>& live,
                      bool complete);
  bool WatchRun(std::size_t member, NodeProcessInfo& proc,
                internal::NodeLaunch& launch,
                const introspect::RegistryMapping* registry,
                internal::BridgeStatusObserver* status_observer);

  // Supervision loop and session file worker plumbing (launcher_supervise.cc).
  void PostSessionFile(SessionFileJob kind, std::size_t member,
                       SessionFileWorker::Job job);
  bool ApplySessionFiles(SessionManifest& manifest,
                         std::vector<NodeProcessInfo>& procs);
  void Supervise(SessionManifest& manifest, std::vector<NodeProcessInfo>& procs,
                 std::vector<internal::NodeLaunch>& launches,
                 std::optional<std::size_t> sim_gateway_index,
                 internal::BridgeStatusObserver* status_observer,
                 std::chrono::steady_clock::time_point deadline);

  LauncherOptions options_;
  // Log root directory (--output-dir before /<session_id> is appended).
  std::string log_root_;
  SessionManifest session_manifest_;
  // Set by Run from --max-restarts or the config, and the window.
  RestartLimits restart_limits_{};
  // Held by Run for the session, refreshed by Supervise through the session
  // file thread (which shares it, so a refresh still in its call when the
  // session ends finds it alive); null without one.
  std::shared_ptr<const SessionLock> session_lock_;
  // The new session directory's lock (CreateSessionDirectory), held until
  // Run returns, so no launch's retention, in any shared-memory namespace,
  // removes the directory while this launch writes it; refreshed by
  // Supervise with the session lock, and shared with the session file thread
  // as it is. Declared before the output and manifest writers so exception
  // unwinding destroys them while the directory stays locked.
  std::shared_ptr<SessionDirectoryLock> session_directory_;
  // The launcher's stdout and stderr while Run runs; empty otherwise.
  std::optional<LauncherOutput> launcher_output_;
  // Drains every member's output for the session (Run), echoing through
  // launcher_output_; empty before it.
  std::optional<ChildOutput> output_;
  // Tracks whether the last manifest write failed so PersistManifest logs
  // failure and recovery once; shared with SessionFileWorker's kManifestWrite
  // jobs so a job detached on shutdown timeout never races with teardown.
  std::shared_ptr<std::atomic<bool>> manifest_failing_{
      std::make_shared<std::atomic<bool>>(false)};
  // The session's file jobs, off the supervision thread (PostSessionFile):
  // trims, capped-log lines, schedule start, lock refresh, and manifest writes,
  // drained at the session's end (kSessionFileDrain). Declared after
  // session_directory_ and launcher_output_ so exception unwind drains it
  // before either is destroyed. Its jobs share what they touch, so one left in
  // its call outlives it.
  std::unique_ptr<SessionFileWorker> session_files_;
  // A critical member's first run's live endpoints differed from its probe
  // and --allow-graph-errors was not given (CheckEndpoints): Supervise stops
  // the session and Run returns 1.
  bool endpoints_refused_{false};
};

}  // namespace talos::launcher
