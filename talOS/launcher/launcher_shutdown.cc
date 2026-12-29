// Session refusal serving, lock maintenance, manifest persistence,
// post-supervision shutdown finalization, event-log summary, and console
// reporting for Launcher.

#ifndef _WIN32
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_internal.h"
#include "talOS/launcher/service_notifier.h"
#include "talOS/process/process.h"

namespace talos::launcher {
namespace {

// Writes manifest.json atomically and tracks failure/recovery transitions so
// repeated failures log once and recovery logs once. Safe from any thread via
// `failing`.
std::string WriteManifestFile(const std::string& path,
                              std::string_view contents,
                              const SyncFunction& sync,
                              std::atomic<bool>& failing) {
  std::string error;
  if (!WriteFileAtomically(path, contents, sync, error)) {
    if (!failing.exchange(true)) {
      return "[launcher] cannot persist " + path + " (" + error +
             "); supervision continues and retries at the next change\n";
    }
    return {};
  }
  if (failing.exchange(false)) {
    return "[launcher] " + path + " persisted again\n";
  }
  return {};
}

void PrintManifest(const SessionManifest& manifest) {
  std::size_t described = 0;
  std::string roster;
  for (const auto& n : manifest.nodes) {
    if (!n.described) continue;
    ++described;
    if (!roster.empty()) roster += ", ";
    roster += n.name;
  }

  ConsoleLine(std::cout)
      << "\n================ Session Manifest ================\n";
  ConsoleLine(std::cout) << "Session ID: " << manifest.session_id << "\n";
  ConsoleLine(std::cout) << "Output Dir: " << manifest.output_dir << "\n";
  ConsoleLine(std::cout) << "Declared: " << described << "/"
                         << manifest.nodes.size()
                         << " nodes answered --describe, "
                         << manifest.declared_topics << " topics\n";
  ConsoleLine(std::cout) << "Declared nodes: "
                         << (roster.empty() ? "none" : roster) << "\n";
  ConsoleLine(std::cout) << "Nodes (" << manifest.nodes.size() << "):\n";
  for (const auto& n : manifest.nodes) {
    ConsoleLine(std::cout) << "  \u2022 " << n.name << " (pid=" << n.pid
                           << ", exit=" << n.exit_code
                           << (n.exit_signal != 0
                                   ? " (signal " + SignalText(n.exit_signal) +
                                         ")"
                                   : std::string{})
                           << ", records=" << n.record_count
                           << ", restarts=" << n.restart_count
                           << ", failed=" << (n.failed ? "yes" : "no")
                           << ", log=" << n.log_path << ")\n";
  }
  ConsoleLine(std::cout) << "Manifest written to: " << manifest.output_dir
                         << "/manifest.json\n";
  ConsoleLine(std::cout)
      << "==================================================\n";
}

// Feeds the service watchdog from the thread doing the session's end, after
// supervision: the log summary reads every record of every run's log and can
// outlast WATCHDOG_USEC. Beat() is called between bounded units of that work
// (each log file, every kRecordsPerBeat records, each of the manifest's two
// writes), never from a timer, so a summary that hangs inside one unit still
// starves the watchdog, as a hung supervision pass does (REQ-OPS-07).
class SessionEndWatchdog {
 public:
  static constexpr std::size_t kRecordsPerBeat = 4096;

  explicit SessionEndWatchdog(const SupervisionClock& clock)
      : clock_{clock}, interval_{notifier_.watchdog_interval()} {}

  // Sends WATCHDOG=1 when half of WATCHDOG_USEC has passed since the last.
  void Beat() {
    if (!interval_) return;
    const SupervisionTime now = clock_();
    if (now < next_) return;
    Send(now);
  }

  // Sends WATCHDOG=1 now, whenever the last went out: after a unit of work
  // that may have used most of an interval (the file thread's drain), so the
  // next unit starts with a whole WATCHDOG_USEC.
  void BeatNow() {
    if (interval_) Send(clock_());
  }

 private:
  const SupervisionClock& clock_;
  ServiceNotifier notifier_;
  std::optional<std::chrono::microseconds> interval_;
  SupervisionTime next_{SupervisionTime::min()};

  void Send(SupervisionTime now) {
    if (!interval_) return;
    notifier_.Send("WATCHDOG=1");
    next_ = ServiceNotifier::NextDeadline(now, *interval_);
  }
};

// Marks each member whose run's log a byte cap shortened (`<log>.capped`,
// CappedMarkerPath) though no live row showed it. One stat per log: done
// before the end time is made durable, so the version written before the
// log summary already names every capped log.
void MarkCappedLogs(std::vector<NodeProcessInfo>& procs) {
  for (auto& proc : procs) {
    for (const auto& path : proc.log_paths) {
      std::error_code ec;
      if (std::filesystem::exists(event::log::CappedMarkerPath(path), ec))
        proc.log_capped = true;
    }
  }
}

// Totals every run's event log into `procs` once the session has ended --
// record counts, gapped and damaged logs -- and returns the session's
// exit status before the endpoint refusal: 0, or the last nonzero exit code of
// a member whose exit counts (`exit_not_counted`, one per member, false: not
// the Studio bridge, and its last run did not end by the stop signal the
// launcher sent it, NodeRun::stopped_by_session). Of a member whose restart's
// trim may still be deleting its earlier runs' files (`trim_left`), only the
// last run's log is read: a file deleted under the summary would read as
// damage.
int SummarizeLogs(std::vector<NodeProcessInfo>& procs,
                  const std::vector<bool>& exit_not_counted,
                  const std::vector<bool>& trim_left,
                  SessionEndWatchdog& watchdog) {
  std::size_t walked = 0;
  // Only counts: the summary is VisitLog's, as SummarizeLog's is.
  const event::log::LogVisitor visitor{
      .manifest = {}, .record = [&](const event::log::LogReader::Record&) {
        if (++walked % SessionEndWatchdog::kRecordsPerBeat == 0)
          watchdog.Beat();
        return true;
      }};
  int exit_status = 0;
  for (std::size_t i = 0; i < procs.size(); ++i) {
    auto& proc = procs[i];
    // Every run's log: a restarted node's records are the sum of its runs.
    for (const auto& path : proc.log_paths) {
      if (trim_left[i] && path != proc.log_paths.back()) continue;
      bool gapped = false;
      // The segments a capped log kept, then the newest (LogSegmentFiles).
      for (const auto& file : event::log::LogSegmentFiles(path)) {
        watchdog.Beat();
        // Streamed: shutdown memory does not grow with the logs' size.
        try {
          const auto summary = event::log::VisitLog(file, visitor);
          proc.record_count += summary.record_count;
          if (!summary.damage.clean()) proc.RecordRecorderFailure(path);
          if (summary.gaps > 0) gapped = true;
        } catch (const event::log::IncompleteLogHeader& e) {
          // Cut while it was being created: no records to count.
          ConsoleLine(std::cerr)
              << "[launcher] skipping " << file << ": " << e.what() << "\n";
        } catch (...) {
          proc.RecordRecorderFailure(path);
        }
      }
      // A gap the live row did not show (a reporter that never sampled it)
      // is named here, once per run's log.
      if (gapped && proc.RecordLogGap(path))
        internal::PrintLogGap(proc.name, path);
    }
    if (proc.exit_code != 0 && !exit_not_counted[i])
      exit_status = proc.exit_code;
  }
  return exit_status;
}

}  // namespace

namespace internal {

// The one line each gapped run's log gets (NodeProcessInfo::RecordLogGap).
// It says no more than that records were lost: a stall that lasts until the
// stop leaves nothing recorded after the gap, and a run killed during one
// leaves no GAP record.
void PrintLogGap(const std::string& member, const std::string& log) {
  ConsoleLine(std::cerr) << "[launcher] " << member << " event log " << log
                         << " lost records (a gap)\n";
}

// Refreshes the held session lock and session directory lock (either may be
// null). The supervision loop runs it on the session file thread, and
// records what it returns in the manifest; RefuseLaunch runs it on its own.
LockRefresh RefreshSessionLocks(const SessionLock* session_lock,
                                SessionDirectoryLock* session_directory,
                                const FlockFunction& lock_session_directory,
                                LockRefreshState& state) {
  LockRefresh found;
  if (session_lock != nullptr && !session_lock->Refresh() &&
      !state.lock_lost_reported) {
    state.lock_lost_reported = true;
    found.session_lock_lost = true;
    found.lines += "[launcher] the session lock " + session_lock->path() +
                   " was removed; a second launcher in this namespace "
                   "would no longer be refused\n";
  }
  using Refreshed = SessionDirectoryLock::Refreshed;
  // An unheld session.lock is retried only here, at supervision/refusal start
  // and then hourly: between two tries a retention whose probe locks again may
  // remove this session, and on a network log root this flock can block the
  // session file thread (RefuseLaunch's loop and its watchdog ping, there)
  // without end (README "Session segments and logs").
  const Refreshed directory =
      session_directory != nullptr
          ? session_directory->Refresh(lock_session_directory)
          : Refreshed::kHeld;
  if (session_directory != nullptr && directory == Refreshed::kTaken) {
    // Once: a lock taken stays held.
    found.lines += "[launcher] locked " + session_directory->path() +
                   ", which could not be locked when the session started; "
                   "retention passes over this session from now on\n";
  } else if (session_directory != nullptr && directory == Refreshed::kRetaken &&
             !state.directory_lock_retaken_reported) {
    state.directory_lock_retaken_reported = true;
    found.directory_lock_retaken = true;
    found.lines += "[launcher] " + session_directory->path() +
                   " was removed while this session held it; locked it "
                   "again on a new file, so retention passes over this "
                   "session again\n";
  } else if (session_directory != nullptr && directory == Refreshed::kLost &&
             !state.directory_lock_lost_reported) {
    state.directory_lock_lost_reported = true;
    found.directory_lock_lost = true;
    found.lines += "[launcher] " + session_directory->path() +
                   " was removed and cannot be locked again (retention "
                   "holds it, or the session directory was moved away); "
                   "retention may remove this running session\n";
  }
  return found;
}

}  // namespace internal

// Replaces manifest.json with the session's state and `procs`. Before the
// session file thread starts, and at the session's end, it is written here and
// in place when this returns; only a `durable` one is synced (the roster before
// the first node starts, and the session end's two versions: its end time
// before the log summary, then the final manifest). While the session file
// thread is running, non-durable callers post SessionFileJob::kManifestWrite so
// every version is synced off the supervision loop and coalesced latest-wins
// without delaying restarts or WATCHDOG=1, and shutdown drain is bounded by
// kSessionFileDrain (REQ-OPS-07, REQ-OPS-08). A reader (Studio, a test) then
// sees a version shortly after, not before, what it records.
//
// Never throws: a full disk (ENOSPC) or an unwritable session directory
// must not end supervision of a running robot. The last complete manifest
// stays in place (WriteFileAtomically) and the next lifecycle change
// retries. The first failure is logged once, and so is the recovery.
void Launcher::PersistManifest(const std::vector<NodeProcessInfo>& procs,
                               bool durable) {
  session_manifest_.nodes = procs;
  std::string path = options_.output_dir + "/manifest.json";
  std::string json = session_manifest_.ToJson();
  if (session_files_ && session_files_->running() && !durable) {
    PostSessionFile(SessionFileJob::kManifestWrite, 0,
                    [path = std::move(path), json = std::move(json),
                     sync = options_.sync_file, failing = manifest_failing_] {
                      SessionFileResult result;
                      result.warning =
                          WriteManifestFile(path, json, sync, *failing);
                      return result;
                    });
    return;
  }
  // A durable version is the last word on every version posted before it.
  if (session_files_ && session_files_->running()) {
    session_files_->Stop([] {});
  }
  const std::string warning = WriteManifestFile(
      path, json, durable ? options_.sync_file : SyncFunction{},
      *manifest_failing_);
  if (!warning.empty()) ConsoleLine(std::cerr) << warning;
}

// Records a phase-1 refusal atomically to `<log_root_>/last_refusal.json`
// (when not --describe-only and not --replay-inputs). When
// `options_.serve_refusal && options_.start_studio_bridge` (and the bundle
// carries Studio), runs the Studio bridge in refusal mode until a stop
// signal, `--duration-s` (if > 0), or the bridge's own exit (e.g.
// EADDRINUSE when another session holds the port), stops it cleanly, and
// still returns 1.
int Launcher::RefuseLaunch(std::string_view reason,
                           const config::RobotConfig* robot_config,
                           internal::StopSignals& stop_signals) {
  // Without owning `session_lock_`, another session may already be live
  // (possibly with --no-studio or a custom HTTP port) or already serving a
  // real refusal: never overwrite <log_root>/last_refusal.json or bind the
  // Studio HTTP port unless this launcher holds the session lock.
  if (options_.describe_only || !options_.replay_inputs.empty() ||
      session_lock_ == nullptr) {
    return 1;
  }

  const std::string refusal_path =
      (std::filesystem::path{log_root_} / kLastRefusalFile).string();
  std::string json = "{\n  \"refused\": true,\n  \"reason\": ";
  json += Quoted(reason);
  json += ",\n  \"config_path\": ";
  json += Quoted(options_.config_path);
  json += ",\n  \"wall_ns\": ";
  json += std::to_string(WallClockNanos());
  json += "\n}\n";

  std::error_code dir_error;
  std::filesystem::create_directories(log_root_, dir_error);
  std::string write_error;
  const bool refusal_written =
      !dir_error &&
      WriteFileAtomically(refusal_path, json, options_.sync_file, write_error);
  if (!refusal_written) {
    ConsoleLine(std::cerr) << "[launcher] cannot write " << refusal_path << " ("
                           << (dir_error ? dir_error.message() : write_error)
                           << ")\n";
  }

  if (!options_.serve_refusal || !options_.start_studio_bridge ||
      BundleWithoutStudio(options_)) {
    return 1;
  }

  const std::string target = robot_config != nullptr
                                 ? robot_config->studio.bridge
                                 : std::string{"//studio/bridge:studio_bridge"};
  const NodeSpec spec =
      MakeNodeSpec(kStudioBridgeName, target, options_, /*studio_bridge=*/true);
  bool bridge_executable = false;
  if (!spec.binary_path.empty()) {
#ifdef _WIN32
    std::error_code bin_ec;
    bridge_executable = std::filesystem::is_regular_file(
                            std::filesystem::path{spec.binary_path}, bin_ec) &&
                        !bin_ec;
#else
    bridge_executable = ::access(spec.binary_path.c_str(), X_OK) == 0;
#endif
  }
  if (!bridge_executable) {
    ConsoleLine(std::cerr)
        << "[launcher] cannot serve refusal: studio_bridge not executable at '"
        << (spec.binary_path.empty() ? target : spec.binary_path) << "'\n";
    return 1;
  }

  const decltype(config::RobotConfig::studio) defaults{};
  const uint16_t http_port = options_.studio_http_port.value_or(
      robot_config != nullptr ? robot_config->studio.http_port
                              : defaults.http_port);
  const std::string webroot =
      robot_config != nullptr ? EffectiveStudioWebroot(*robot_config, options_)
                              : (options_.bundle_has_studio &&
                                         !options_.bundle_studio_webroot.empty()
                                     ? options_.bundle_studio_webroot
                                     : defaults.webroot);
  const std::string topic =
      robot_config != nullptr ? robot_config->studio.topic : defaults.topic;

  std::vector<std::string> args{spec.binary_path,          topic,
                                std::to_string(http_port), webroot,
                                "--refusal-file",          refusal_path};
  if (!refusal_written) {
    args.emplace_back("--refusal-reason");
    args.emplace_back(reason);
  }

  stop_signals.Install();
  if (process::stop_requested.load()) return 1;

  std::optional<ChildOutput> refusal_output;
  try {
    refusal_output.emplace();
  } catch (const std::exception& e) {
    ConsoleLine(std::cerr)
        << "[launcher] cannot start refusal studio_bridge output drain ("
        << e.what() << ")\n";
    return 1;
  }

  SupervisionWakeup wakeup;
  int stdout_fd = -1;
  std::string spawn_error;
  const pid_t pid = SpawnProcess(std::move(args), spawn_error,
                                 SpawnOutput::kStdoutPipe, &stdout_fd);
  if (pid < 0) {
    ConsoleLine(std::cerr) << "[launcher] cannot spawn refusal studio_bridge ("
                           << spawn_error << ")\n";
    return 1;
  }
#ifdef _WIN32
  const std::string null_sink = "NUL";
#else
  const std::string null_sink = "/dev/null";
#endif
  if (stdout_fd >= 0) {
    refusal_output->Add(stdout_fd, null_sink, kStudioBridgeName, pid,
                        /*echo=*/false, std::string{kStudioListeningPrefix});
  }

  ServiceNotifier notifier;
  const auto watchdog = notifier.watchdog_interval();
  const auto start_time = options_.supervision_clock();
  SupervisionTime next_watchdog = SupervisionTime::max();
  SupervisionTime next_lock_refresh = SupervisionTime::min();
  const bool refreshes_locks =
      session_lock_ != nullptr || session_directory_ != nullptr;
  internal::LockRefreshState lock_refresh_state;
  const auto deadline_after = [](SupervisionTime start, int duration_s) {
    if (duration_s <= 0) return SupervisionTime::max();
    const auto offset = std::chrono::duration_cast<SupervisionTime::duration>(
        std::chrono::seconds{static_cast<int64_t>(duration_s)});
    if (start > SupervisionTime::max() - offset) return SupervisionTime::max();
    return start + offset;
  };
  const SupervisionTime deadline =
      deadline_after(start_time, options_.duration_s);

  bool stop_sent = false;
  bool ready_sent = false;
  SupervisionTime shutdown_deadline = SupervisionTime::max();
  bool port_announced = false;

  const auto check_port = [&] {
    if (port_announced) return;
    const auto matched = refusal_output->MatchedLine(null_sink, pid);
    if (!matched) return;
    if (const auto bound = ParseStudioListeningPort(*matched)) {
      port_announced = true;
      ConsoleLine(std::cout) << "[launcher] Launch refused; serving refusal on "
                                "http://localhost:"
                             << *bound << "/drive\n";
    }
  };

  for (;;) {
    check_port();
    int status = 0;
    pid_t reaped = 0;
    do {
      reaped = WaitProcess(pid, &status, /*no_hang=*/true);
    } while (reaped < 0 && errno == EINTR);
    if (reaped == pid) {
      FinishProcessGroup(pid);
      refusal_output->Stop();
      check_port();
      if (!stop_sent) {
        ConsoleLine(std::cerr) << "[launcher] refusal studio_bridge exited ("
                               << ExitReason(status) << ")\n";
      }
      break;
    }
    if (reaped < 0) {
      ConsoleLine(std::cerr)
          << "[launcher] waitpid on refusal studio_bridge (pid " << pid
          << ") failed (" << std::strerror(errno) << ")\n";
      FinishProcessGroup(pid);
      refusal_output->Stop();
      break;
    }
    const SupervisionTime now = options_.supervision_clock();
    if (refreshes_locks && now >= next_lock_refresh) {
      next_lock_refresh = now + kLockFileRefresh;
      const internal::LockRefresh refresh = internal::RefreshSessionLocks(
          session_lock_.get(), session_directory_.get(),
          options_.lock_session_directory, lock_refresh_state);
      if (!refresh.lines.empty()) ConsoleLine(std::cerr) << refresh.lines;
    }
    // Notify systemd READY=1 only once the bridge is alive and has announced
    // its listening port, so an immediate EADDRINUSE exit never falsely
    // reports READY=1 before returning 1.
    if (port_announced && !ready_sent) {
      notifier.Send("READY=1");
      ready_sent = true;
      if (watchdog) {
        next_watchdog = ServiceNotifier::NextDeadline(now, *watchdog);
      }
    }
    if (ready_sent && watchdog && now >= next_watchdog) {
      notifier.Send("WATCHDOG=1");
      next_watchdog = ServiceNotifier::NextDeadline(now, *watchdog);
    }
    if (!stop_sent && (process::stop_requested.load() || now >= deadline)) {
      stop_sent = true;
      shutdown_deadline = now + kStopTimeout;
      SignalProcessGroup(pid, kStopSignal);
    }
    if (stop_sent && now >= shutdown_deadline) {
      SignalProcessGroup(pid, SIGKILL);
    }
    auto wake = SupervisionTime::max();
    const auto due = [&wake](SupervisionTime at) { wake = std::min(wake, at); };
    if (ready_sent && watchdog) due(next_watchdog);
    if (refreshes_locks) due(next_lock_refresh);
    if (stop_sent) {
      if (now < shutdown_deadline) due(shutdown_deadline);
    } else {
      due(deadline);
    }
    wakeup.Wait(wake == SupervisionTime::max()
                    ? std::chrono::nanoseconds::max()
                    : wake - options_.supervision_clock());
  }
  return 1;
}

int Launcher::FinalizeSession(SessionManifest& manifest,
                              std::vector<NodeProcessInfo>& procs,
                              const std::vector<internal::NodeLaunch>& launches,
                              bool file_thread_refused) {
  // Supervision returns once every run is reaped, after the two-phase stop
  // (bridge, then the rest): nothing below delays an actuator's stop.
  manifest.end_wall_ns = WallClockNanos();
  session_manifest_.end_wall_ns = manifest.end_wall_ns;
  // Supervision's beats end with it; the session's end beats on until its
  // final manifest is durable.
  SessionEndWatchdog watchdog{options_.supervision_clock};
  watchdog.Beat();
  // The file jobs supervision posted finish before the capped logs are
  // looked at, for kSessionFileDrain at most: a disk that stopped answering
  // leaves a job in its call, and the thread with it, rather than holding
  // the end. Its results are dropped then.
  if (!session_files_->Stop([&watchdog] { watchdog.Beat(); })) {
    ConsoleLine(std::cerr)
        << "[launcher] warning: " << session_files_->left()
        << " session file job(s) (a restart's log trim, a capped log's "
           "line, the schedule start file, the lock refresh or a manifest "
           "write) did not finish within "
        << kSessionFileDrain.count()
        << " ms of the session's end; not waiting for them\n";
  }
  // The drain may have taken its whole bound since the last beat.
  watchdog.BeatNow();
  ApplySessionFiles(manifest, procs);
  // A trim left in its call may still delete the member's earlier runs'
  // files, and make their markers after MarkCappedLogs looked: the member is
  // capped, and the summary reads only its last run.
  std::vector<bool> trim_left(procs.size(), false);
  if (const auto in_call = session_files_->left_in_call();
      in_call && in_call->kind == SessionFileJob::kRestartTrim &&
      in_call->member < procs.size()) {
    NodeProcessInfo& proc = procs[in_call->member];
    trim_left[in_call->member] = true;
    proc.log_capped = true;
    ConsoleLine(std::cerr)
        << "[launcher] " << proc.name
        << ": a restart's log trim was still running when the session ended; "
           "its log is recorded as capped and its earlier runs' records are "
           "not counted\n";
  }
  session_files_.reset();
  // The end is durable before the log summary, which reads every run's log
  // and can take long: a power loss during it keeps a manifest that records
  // the end, every capped log, and record_count 0 (the summary's totals are
  // the final version, below).
  MarkCappedLogs(procs);
  PersistManifest(procs, /*durable=*/true);
  watchdog.Beat();
  // Every run has been reaped and its group killed, so the pipes end.
  if (output_) {
    output_->Stop();
    watchdog.Beat();
    for (const auto& proc : procs) {
      const std::string path = NodeOutputPath(options_.output_dir, proc.name);
      if (const uint64_t dropped = output_->Dropped(path); dropped != 0)
        ConsoleLine(std::cerr)
            << "[launcher] " << proc.name << ": " << dropped
            << " bytes of output dropped (marked in " << path << ")\n";
    }
  }

  // Whose last exit leaves the status alone: a run the stop's own signal
  // ended (its manifest run's stopped_by_session, so the two never
  // disagree), the Studio bridge however it ended (an observer, REQ-OPS-30:
  // killed while still settling, crashed, left, or stopped), which the
  // manifest records all the same, and a member the stop left unstarted (no
  // run).
  std::vector<bool> exit_not_counted;
  exit_not_counted.reserve(procs.size());
  for (std::size_t i = 0; i < procs.size(); ++i) {
    const auto& runs = procs[i].runs;
    exit_not_counted.push_back(runs.empty() || runs.back().stopped_by_session ||
                               !launches[i].traits.affects_exit_status);
  }
  int exit_status = SummarizeLogs(procs, exit_not_counted, trim_left, watchdog);
  if (endpoints_refused_ || file_thread_refused) exit_status = 1;
  manifest.nodes = std::move(procs);
  // Retention without the session lock removes a session only from here on.
  manifest.final_version = true;

  session_manifest_ = manifest;
  watchdog.Beat();
  PersistManifest(manifest.nodes, /*durable=*/true);
  watchdog.Beat();
  PrintManifest(manifest);
  return exit_status;
}

}  // namespace talos::launcher
