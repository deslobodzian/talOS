#pragma once

// A session's records: its id, manifest.json and the per-member run history
// it holds, the atomic writes that keep them, and the event-log budget.

#include <sys/types.h>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/process/realtime_outcome.h"
#include "talOS/protocol/types.h"

namespace talos::launcher {

uint64_t GenerateSessionId();

std::string Quoted(std::string_view value);

// Syncs an open file or directory to disk, as process::DurableSync does
// (production; the seam is LauncherOptions::sync_file). 0, or -1 with errno
// set.
using SyncFunction = std::function<int(int fd)>;

// Replaces `path` with `contents` so that a reader sees the old file or the
// new one, never part of one: written to `<path>.tmp`, flushed, and renamed
// over `path`. Given a `sync`, it also syncs the temporary file before the
// rename and the directory after it, so that a power loss leaves the new file
// too; with an empty one, the new file reaches the disk whenever the OS writes
// it back. A failure before the rename leaves `path` as it was and removes the
// temporary file so it holds no disk; `error` names the failed step and its
// errno.
bool WriteFileAtomically(const std::string& path, std::string_view contents,
                         const SyncFunction& sync, std::string& error);

// Keeps one session file (manifest.json) current and durable without making
// its caller wait for the disk. While started, Post() hands over the newest
// contents and returns; a worker thread writes each with WriteFileAtomically
// and `sync`, so every version it writes survives a power loss, and skips a
// version a newer one replaced while it was busy. Writes and syncs on a disk
// under load take hundreds of milliseconds each, which the supervision loop,
// restarting crashed nodes and feeding the service watchdog, cannot spend.
//
// Write() writes on the calling thread instead, for the versions before the
// worker starts and after it stops. A failed write is reported once on
// stderr, and so is the recovery; the last complete file stays in place and
// the next version retries.
class ManifestWriter {
 public:
  ManifestWriter(std::string path, SyncFunction sync)
      : path_{std::move(path)}, sync_{std::move(sync)} {}
  ~ManifestWriter() { Stop(); }
  ManifestWriter(const ManifestWriter&) = delete;
  ManifestWriter& operator=(const ManifestWriter&) = delete;

  bool running() const { return worker_.joinable(); }

  // Only while the worker is not running.
  void Write(const std::string& contents, bool durable) {
    Persist(contents, durable ? sync_ : SyncFunction{});
  }

  // The worker starts with every signal blocked, so the launcher's stop
  // signals are always handled by the supervision thread.
  void Start();

  // Never waits for the disk: the worker holds the mutex only to take the
  // pending version, never across a write.
  void Post(std::string contents);

  // Writes the pending version, if any, then stops the worker. Waits for the
  // disk.
  void Stop();

 private:
  void Run();
  void Persist(const std::string& contents, const SyncFunction& sync);

  const std::string path_;
  const SyncFunction sync_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::optional<std::string> pending_;  // Under mutex_.
  bool stopping_{false};                // Under mutex_.
  bool failing_{false};  // The worker's, or the caller's while it is stopped.
  std::thread worker_;
};

// Why a run of a roster member ended (NodeRun::reason), as the supervisor
// saw it. The first five are the launcher's own kills.
inline constexpr std::string_view kRunStalled = "stalled";
inline constexpr std::string_view kRunHeartbeatMissing = "heartbeat_missing";
inline constexpr std::string_view kRunConstructionDeadline =
    "construction_deadline";
inline constexpr std::string_view kRunEndpointMismatch = "endpoint_mismatch";
inline constexpr std::string_view kRunStopTimeout = "stop_timeout";
inline constexpr std::string_view kRunStop = "stop";  // The session stopped.
inline constexpr std::string_view kRunExit = "exit";  // Exited 0 on its own.
// Exited nonzero, or a signal the launcher did not send ended it.
inline constexpr std::string_view kRunCrash = "crash";
inline constexpr std::string_view kRunSpawnFailed = "spawn_failed";
inline constexpr std::string_view kRunRunning = "running";

// A member's run history keeps its first run and its newest ones, at most
// this many in all; older ones are counted in runs_dropped.
inline constexpr std::size_t kMaxRecordedRuns = 32;

// What a run's registry row says its node lost of what it should have
// delivered or been woken for (introspect::DeliveryLoss), as the launcher
// last read it: each count cumulative over the run and normally 0
// (introspection README "Wake loss").
struct DeliveryCounts {
  uint64_t wake_failures{0};
  uint64_t stalled_arms{0};
  uint64_t wake_fallbacks{0};
  // The bridge's: per subsystem, the requests its reads of
  // `/hw/request/<subsystem>` passed over. Only nonzero counts are kept.
  std::vector<std::pair<std::string, uint64_t>> requests_skipped;

  uint64_t requests_skipped_total() const;
};

// One run of a roster member: one spawn attempt, and how it ended.
struct NodeRun {
  pid_t pid{-1};  // -1 for a spawn that failed.
  int64_t start_wall_ns{0};
  int64_t end_wall_ns{0};  // 0 while it runs.
  int exit_code{-1};       // -1 while it runs, and after a signal ended it.
  int exit_signal{0};
  std::string_view reason{kRunRunning};
  // The stop signal the launcher itself sent ended the run (a member not yet
  // handling a stop; EndedByOwnStopSignal): the one run ending, besides a
  // clean exit, that leaves the session's exit status 0. False for every
  // other run, one that handled the stop and exited 0 included.
  bool stopped_by_session{false};
  // The last counts its registry row showed; empty while the launcher has
  // seen no row of it (a spawn that failed, a run that never registered,
  // Studio's bridge).
  std::optional<DeliveryCounts> delivery;
};

int64_t WallClockNanos();

struct NodeProcessInfo {
  std::string name;
  std::string target;
  // Whether the launcher supervises this member as critical (false for
  // non-critical subsystems and for the launcher-added Studio bridge).
  bool critical{true};
  // Whether this member is the launcher-added Studio bridge (true only for
  // NodeSpec::studio_bridge, never for a robot subsystem named studio_bridge).
  bool studio_bridge{false};
  std::string binary_path;
  // SHA-256 of binary_path when the session started (FileSha256); empty when
  // it could not be read.
  std::string binary_sha256;
  std::string log_path;  // First run's event log; empty for none.
  // Every event log the node wrote, first run first: log_path, then
  // `<name>.restart<k>.tlog` for restart k. Empty when log_path is.
  std::vector<std::string> log_paths;
  int restart_count{0};
  pid_t pid{-1};
  int exit_code{-1};   // -1 while it runs, and after a signal ended it.
  int exit_signal{0};  // The signal that ended the last run, else 0.
  bool exited{false};
  bool quarantined{false};
  int64_t retry_at_monotonic_ns{0};  // Zero when no restart is pending.
  // `recorder_failed`: a run could not be spawned, or a run's event log
  // failed -- seen live in the node's registry row
  // (introspect::kFlagRecorderFailed), or unreadable, truncated or damaged
  // (event::log::LogDamage) at shutdown -- or has a gap (log_gap). For the
  // Studio bridge, which keeps no event log: it was left, out of restarts or
  // never up (StudioBridge).
  bool failed{false};
  // A run's event log reached its share of the session log budget and lost
  // records: its oldest segments were deleted to keep the newest, or, with a
  // share too small to rotate, it stopped early (`<log>.capped`, or live,
  // introspect::kFlagLogCapped). The recording is incomplete, not corrupt.
  bool log_capped{false};
  // A run's event log has a gap: its writer dropped records and capture went
  // on (live, introspect::kFlagLogGap; at shutdown, a GAP record in any of
  // its files). Set with `failed` by RecordLogGap.
  bool log_gap{false};
  uint64_t record_count{0};
  // Whether this binary answered --describe: a session whose graph was never
  // checked otherwise reads exactly like one whose graph passed.
  bool described{false};
  // A run's live endpoints, once its registry row published them, differed
  // from what its --describe probe declared (EndpointMismatch): that run ran
  // under a graph the lint never checked. Never cleared by a later run.
  bool endpoint_mismatch{false};
  // The worst realtime outcome any run's registry row reported
  // (introspect::RealtimeOf; process::RealtimeGrant order); empty until one
  // did.
  std::optional<process::RealtimeOutcome> realtime;
  // The HTTP port the Studio bridge bound (from its `listening <port>` line);
  // empty for other members and until the bridge reports it.
  std::optional<uint16_t> http_port;

  // Keeps `outcome` when its grant is worse than the one recorded, or merges
  // newly refused step bits at the same grant (e.g. a late ring mlock refusal
  // after an initial partial grant); returns whether `realtime` changed.
  bool RecordRealtime(const process::RealtimeOutcome& outcome);

  // Marks the run whose event log is `log` gapped: log_gap and failed (a
  // gapped log is incomplete evidence). Returns whether `log` was not named
  // before, so each gapped run's log gets its one line.
  bool RecordLogGap(const std::string& log);
  // The logs RecordLogGap has named, serialized as `gap_logs`.
  std::vector<std::string> gap_logs;

  // Marks the run whose event log is `log` as having failed recording
  // (live kFlagRecorderFailed, or damaged/unreadable at shutdown; not
  // SpawnFailed which has no log). Sets `failed` and adds non-empty `log`
  // once. Returns whether `failed` or `recorder_failed_logs` changed.
  bool RecordRecorderFailure(const std::string& log);
  // The logs RecordRecorderFailure has named, serialized as
  // `recorder_failed_logs`.
  std::vector<std::string> recorder_failed_logs;

  // Every run, first first, capped at kMaxRecordedRuns: the first run and
  // the newest; `runs_dropped` counts the ones between that were dropped.
  std::vector<NodeRun> runs;
  uint64_t runs_dropped{0};

  // Every run's DeliveryCounts summed, dropped runs included; empty while
  // no run's row was seen.
  std::optional<DeliveryCounts> delivery;

  // Records what the newest run's registry row now shows it lost. Returns
  // whether a count of that run became nonzero: the one change worth a
  // manifest version of its own, since a count only grows within a run and
  // is normally 0. A later increase waits for the next version.
  bool RecordDeliveryLoss(const DeliveryCounts& seen);

  // Records the start of a run (`pid` -1 for a spawn that failed).
  void BeginRun(pid_t run_pid);

  // Ends the newest run with this process's exit_code and exit_signal.
  void EndRun(std::string_view reason, bool stopped_by_session = false);

  // Records a run that could not be spawned: it has no exit of its own.
  void RecordSpawnFailure();
};

// The launcher's warning line for a run whose loop reported `outcome`, or ""
// when it needs none. A bridge or control loop needs one without its full
// grant: the policy or a memory step refused, or, off --sim, never requested.
std::string RealtimeWarning(std::string_view name, pid_t pid,
                            const process::RealtimeOutcome& outcome,
                            bool simulation);

struct SessionManifest {
  uint64_t session_id{0};
  std::string config_path;
  // sha256 over every staged file as config-relative path + bytes, from the
  // bundle manifest. Empty for non-bundle launches.
  std::string config_sha256;
  // The source revision a --stamp build of the bundle recorded
  // (bundle_manifest.toml git_revision), and whether its tree had
  // uncommitted changes. Empty and false otherwise.
  std::string git_revision;
  bool git_dirty{false};
  // The talOS checkout revision a --stamp build in a separate robot repository
  // recorded (bundle_manifest.toml talos_git_revision), and whether its tree
  // had uncommitted changes. Empty and false otherwise; omitted from
  // manifest.json when empty.
  std::string talos_git_revision;
  bool talos_git_dirty{false};
  std::string output_dir;
  // The launcher's own output log, talos.log (README "Node output"); empty
  // for none.
  std::string launcher_log;
  bool simulation{false};
  // The hardware protocol this (the launcher's) build's codecs read and
  // write (protocol::kProtocolVersion): what a later build reads the
  // session's hardware packets under when its bridge recorded no version of
  // its own on /hw/status (hardware_record.h RecordedProtocolVersion). Not
  // written when empty, as a manifest from before the field reads.
  std::optional<uint16_t> hardware_protocol_version{protocol::kProtocolVersion};
  // The config's [robot] period_us, the gateway's tick, against which
  // session_report judges the /hw/state cadence. Not written when empty, as
  // a manifest from before the field reads.
  std::optional<uint32_t> period_us;
  // The config's [robot] command_timeout_us, the enabled /hw/state interval
  // session_report counts as a gap. Not written when empty, as a manifest
  // from before the field reads.
  std::optional<uint32_t> command_timeout_us;
  // The config's [field] (REQ-DEV-51): the field's floor, metres, from which
  // Studio draws the field's outline. Not written when the config sets no
  // [field], and absent in a manifest from before the field, both of which
  // Studio reads as no field.
  struct Field {
    double length_m{0.0};
    double width_m{0.0};
  };
  std::optional<Field> field;
  int64_t start_wall_ns{0};
  int64_t end_wall_ns{0};
  // This is the session end's last version, written once the log summary
  // has read every log: retention without the session lock removes a
  // session only then (session_retention.h SessionFacts::finished).
  bool final_version{false};
  // A stop request arrived before every member was started: the members
  // with no run were never started.
  bool stopped_before_start{false};
  // The namespace session lock file (`SessionLock`) was removed while this
  // session held it, so a second launcher in this namespace would no longer be
  // refused.
  bool session_lock_lost{false};
  // The session directory's `session.lock` was removed while this session held
  // it and could not be locked again (retention holds it or moved the
  // directory away).
  bool directory_lock_lost{false};
  // The session directory's `session.lock` was removed while this session held
  // it and locked again on a new file.
  bool directory_lock_retaken{false};
  // Why the Studio bridge --start-studio-bridge asked for is not in `nodes`
  // (not built, not in the bundle, or its --describe probe not answered);
  // empty, and not written, when it is there or was not asked for.
  std::string studio_bridge_left_out;
  std::size_t declared_topics{0};
  std::vector<NodeProcessInfo> nodes;

  std::string ToJson() const;
};

// A node's event log for run `restart` (0 for the first run): `<name>.tlog`,
// then `<name>.restart<k>.tlog`, so a restart never truncates an earlier run.
std::string NodeLogPath(const std::string& output_dir, std::string_view name,
                        int restart);

}  // namespace talos::launcher
