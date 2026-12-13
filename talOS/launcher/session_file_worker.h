#pragma once

// The session files the supervision loop decides on but never writes itself:
// a restart's log trim, a capped log's line, the simulator's schedule start
// file, the hourly lock refresh and manifest.json persistence (REQ-OPS-07,
// REQ-OPS-08). Each is a job on one thread the loop never waits for, so a disk
// that stops answering delays no restart, stall kill, stop or WATCHDOG=1.

#include <chrono>
#include <cstddef>
#include <functional>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace talos::launcher {

// What a session file job does, and with its member index the pending job it
// replaces (SessionFileWorker::Post).
enum class SessionFileJob {
  kRestartTrim,    // A restart's trim of its member's earlier runs' logs.
  kCappedLine,     // The line for a member's log that reached its share.
  kScheduleStart,  // sim_gateway's schedule start file.
  kLockRefresh,    // The hourly refresh of the session's locks.
  kManifestWrite,  // Durable atomic write of the latest manifest.json.
};

// What a job found, for the supervision loop to record in the manifest and
// print: it does neither on the job's thread.
struct SessionFileResult {
  SessionFileJob kind{SessionFileJob::kRestartTrim};
  std::size_t member{0};
  // kRestartTrim: it deleted a file of an earlier run (that run is capped).
  bool log_capped{false};
  // kLockRefresh: what Supervise records in the manifest (SessionManifest).
  bool session_lock_lost{false};
  bool directory_lock_retaken{false};
  bool directory_lock_lost{false};
  // Whole lines for the launcher's stdout and stderr.
  std::string notice;
  std::string warning;

  // Nothing to record or print: not handed back.
  bool empty() const {
    return !log_capped && !session_lock_lost && !directory_lock_retaken &&
           !directory_lock_lost && notice.empty() && warning.empty();
  }
};

// How long the session's end gives the file thread to finish its jobs
// (SessionFileWorker::Stop) before it leaves them: under half the deployed
// unit's WatchdogSec=3, so the end's next WATCHDOG=1 still lands in time when
// a job does not return.
inline constexpr std::chrono::milliseconds kSessionFileDrain{1000};

// One thread that runs session file jobs for the supervision loop. Post()
// never waits for the thread or the disk: it holds the queue's mutex for a
// constant number of steps (a slot's flag, a move, a ring index), allocates
// nothing under it, and replaces the job still pending for the same kind and
// member, so at most 2 * members + 3 jobs are ever pending and none is
// dropped while the thread runs (a later trim of a member covers every run
// an earlier one would have, and a later manifest supersedes an earlier one).
// A job's result comes back through Take(), and `wake`
// (SupervisionWakeup::Wake in the launcher) tells the loop to look.
//
// A job owns everything it touches (by value, or through a shared_ptr), and
// returns its lines instead of printing them, so one the session's end left
// behind (Stop) never reaches freed memory or a stream given back.
class SessionFileWorker {
 public:
  using Job = std::function<SessionFileResult()>;
  // Runs each job on the worker's thread: `run` is the job. Production runs
  // it at once (LauncherOptions::session_file_job).
  using Runner =
      std::function<void(SessionFileJob, const std::function<void()>& run)>;

  // For a roster of `members`; Post() takes member indices below it.
  SessionFileWorker(std::size_t members, Runner runner,
                    std::function<void()> wake);
  // Stop([]{}, kSessionFileDrain) if it was not stopped.
  ~SessionFileWorker();
  SessionFileWorker(const SessionFileWorker&) = delete;
  SessionFileWorker& operator=(const SessionFileWorker&) = delete;

  // Starts the thread, with every signal blocked (the launcher's stop
  // signals are handled by the supervision thread) and below every node
  // loop (process::ConfigureBackgroundThread). Jobs posted before it wait.
  // Throws std::system_error when the host refuses a thread (EAGAIN), with
  // the caller's signal mask as it was.
  void Start();

  bool running() const { return thread_.joinable(); }

  // Queues `job` and returns: never waits for the thread or the disk. A job
  // still pending for the same `kind` and `member` (one each for
  // kScheduleStart, kLockRefresh and kManifestWrite, whatever `member`) is
  // replaced and keeps its place in the queue. After Stop, nothing posted
  // runs. Throws std::out_of_range for a trim or line of a member outside the
  // roster.
  void Post(SessionFileJob kind, std::size_t member, Job job);

  // The results the thread reported since the last call, oldest first.
  // Never waits for the disk: the thread holds the mutex only for constant
  // steps between jobs, never in one.
  std::list<SessionFileResult> Take();

  // Runs every job still pending on the thread and joins it, calling
  // `between` (the session end's watchdog beat) first and once for each job
  // the thread takes. Returns false when `bound` passes first: the jobs not
  // yet taken are never run, the one in its call is left to return or to
  // end with the process, and the thread is detached, holding what it
  // touches (no join without a deadline). A worker never started runs
  // nothing: true only when nothing was posted. Later calls return the
  // first's answer.
  bool Stop(const std::function<void()>& between,
            std::chrono::steady_clock::duration bound = kSessionFileDrain);

  // Jobs the last Stop left: pending, or in their call, when its bound
  // passed.
  std::size_t left() const { return left_; }

  // The job the last Stop left in its call, if any: it may still be running
  // (and touching the session directory) while its caller goes on.
  struct InCall {
    SessionFileJob kind;
    std::size_t member;
  };
  std::optional<InCall> left_in_call() const { return left_in_call_; }

 private:
  struct State;
  static void Run(const std::shared_ptr<State>& state);

  std::shared_ptr<State> state_;
  std::thread thread_;
  bool stopped_{false};
  std::size_t left_{0};
  std::optional<InCall> left_in_call_;
};

}  // namespace talos::launcher
