#pragma once

// Supervision decisions as functions of time: a member's restart backoff,
// rolling budget and quarantine (RestartSchedule), and the stall,
// missing-row and construction kills of one run (RunLiveness). Nothing here
// reads a real clock: each call takes the `now` its supervision pass sampled
// from the supervision clock (SupervisionClock), or, for a run's liveness
// (RunLiveness::Watch), that clock itself.
//
// Restarts
//
// A roster member that crashes -- exits nonzero or by a signal -- while the
// session is not stopping is respawned after a backoff of 50 ms, doubling
// within a rolling restart window, capped at 1 s.
// A critical member's first crash in that window restarts it at once: the
// robot cannot run without it, and a crash loop still backs off from its
// second restart on.
// max_restarts limits starts within that window, not the session lifetime.
// A critical member that exits cleanly (status 0) while the session is not
// stopping did not finish anything -- its peers still run -- so it restarts,
// always after the backoff; a non-critical clean exit is a node that finished.
// A run that cannot be spawned at all (fork or pipe failing, as under EAGAIN
// or EMFILE) is rescheduled like a crash, against the same budget, so a
// transient shortage never leaves a member down for the rest of a session
// the launcher -- and so its service -- outlives.
// When a clean exit's restart falls due and every other live member's latest
// run also exited 0, the whole roster has completed and the restart is
// dropped (see RosterContinues); the backoff gives such a roster's other
// members the time to exit. The backoff is scheduled inside the
// supervision loop, so a restarting node never delays another node or the
// session deadline. Every run writes its own event log.
// The Studio bridge, an observer, runs this non-critical schedule after any
// ending, exit 0 included, and is left for the rest of the session where a
// node would be quarantined (StudioBridge).

#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <string_view>

namespace talos::launcher {

struct NodeProcessInfo;  // session.h

using SupervisionTime = std::chrono::steady_clock::time_point;
// The supervisor's one clock (LauncherOptions::supervision_clock):
// steady_clock in production, whose epoch introspect::monotonic_now_ns()
// shares; a scripted one in tests.
using SupervisionClock = std::function<SupervisionTime()>;

inline constexpr int kDefaultMaxRestarts = 5;
inline constexpr std::chrono::milliseconds kRestartInitialBackoff{50};
inline constexpr std::chrono::milliseconds kRestartMaxBackoff{1000};
inline constexpr std::chrono::milliseconds kMinHeartbeatTimeout{500};

// The wait before restart `restart` (1 for the first in the rolling window)
// of a `critical` member or not, after a `clean_exit` or a crash.
std::chrono::milliseconds RestartBackoff(int restart, bool clean_exit,
                                         bool critical);

// Requested stop, the session deadline and launcher shutdown (`stopping`)
// never restart; zero disables all retries. Crashes remain retryable after a
// budget quarantine. A clean exit restarts only a critical member.
bool ShouldRestartNode(bool clean_exit, bool critical, int max_restarts,
                       bool stopping);

// max(kMinHeartbeatTimeout, period_us x heartbeat_periods).
std::chrono::nanoseconds HeartbeatTimeout(int64_t period_us,
                                          int heartbeat_periods);

struct RestartLimits {
  int max_restarts;                  // 0 disables every restart
  std::chrono::milliseconds window;  // the rolling restart window
};

// One roster member's restarts across its runs.
class RestartSchedule {
 public:
  explicit RestartSchedule(bool critical = true) : critical_{critical} {}
  bool critical() const { return critical_; }
  // Its latest run ended, exiting 0 or not (RosterContinues reads it).
  void RunEnded(bool clean) { last_exit_clean_ = clean; }
  bool last_exit_clean() const { return last_exit_clean_; }
  // Only for a restart ShouldRestartNode allows (a crash, a critical clean
  // exit, or a start that could not be spawned): forgets starts that have
  // left the window ending at `now`, then schedules the next start
  // RestartBackoff(starts left + 1, last_exit_clean(), critical()) after
  // `now` or, for a non-critical member whose window already holds
  // max_restarts starts, after the oldest of them plus the window
  // (quarantined). Returns the delay from `now`.
  std::chrono::milliseconds Schedule(SupervisionTime now,
                                     const RestartLimits& limits);
  bool pending() const { return pending_; }
  bool quarantined() const { return quarantined_; }
  // True for a critical member whose rapid restarts within the rolling window
  // reached limits.max_restarts: the member stays restartable (!quarantined())
  // on capped backoff, while crash_loop() surfaces the condition for warnings
  // and manifest/diagnostics. Cleared once starts age out of the window or on
  // Cancel().
  bool crash_loop() const { return crash_loop_; }
  int recent_restarts() const { return static_cast<int>(starts_.size()); }
  SupervisionTime due_at() const { return at_; }
  bool Due(SupervisionTime now) const { return pending_ && now >= at_; }
  // The pending start is attempted at `now`: it counts against the window
  // whether or not it spawns; clears last_exit_clean, pending and quarantined.
  void Started(SupervisionTime now);
  // A stopping session, or a roster that has completed, drops it.
  void Cancel();

 private:
  bool critical_;
  bool last_exit_clean_{false};
  bool pending_{false};
  bool quarantined_{false};
  bool crash_loop_{false};
  SupervisionTime at_{};
  std::deque<SupervisionTime> starts_;
};

// The manifest's view of `restart` in `proc`: `quarantined`, and
// `retry_at_monotonic_ns` (0 with no pending start). Written after every
// change to it.
void ShowRestart(NodeProcessInfo& proc, const RestartSchedule& restart);

// What one pass read from a run's registry row (WatchRun).
struct RowObservation {
  bool found{false};         // an ACTIVE row of this session with the run's pid
  bool constructing{false};  // introspect::kFlagConstructing
  int64_t heartbeat{0};      // heartbeat_monotonic_ns; compared for change only
  uint64_t dispatch{0};      // dispatch_count
};

struct LivenessLimits {
  std::chrono::nanoseconds heartbeat_timeout;  // HeartbeatTimeout()
  std::chrono::milliseconds startup_grace;     // --heartbeat-startup-grace-ms
  // From RunLiveness::Begin: a restart's spawn, or for a first run the
  // start of supervision (Launcher::Supervise).
  std::chrono::milliseconds construction_timeout;
};

// What one pass's look at a run (RunLiveness::Watch) decided.
struct LivenessCheck {
  std::string_view kill;      // as RunLiveness::Judge returns it
  SupervisionTime judged_at;  // the time the decision was taken at
};

// How many times per heartbeat timeout the launcher looks at a run's row
// at least (RunLiveness::NextLook).
inline constexpr int kLivenessLooksPerTimeout = 4;

// The longest gap between two looks at a run with these limits: its
// heartbeat timeout / kLivenessLooksPerTimeout (125 ms at the 500 ms floor).
std::chrono::nanoseconds LivenessLookInterval(const LivenessLimits& limits);

// One run's progress, judged at each supervision pass that looks at it.
//
// A run is killed for a stall only when the launcher itself saw its progress
// unchanged over at least the heartbeat timeout: progress is stamped with
// the time the clock reads after the read that saw it move, and judged at
// the time read before the read that sees it unchanged. The launcher's own
// stall at any point of a pass therefore lengthens no run's measured stall;
// it can only delay a kill.
//
// The launcher looks at a run when NextLook says, not on a fixed poll. A
// look one LivenessLookInterval after the last follows a stall's onset by at
// most that interval, so a run whose progress stops at S is killed by
// S + heartbeat timeout + one look interval (plus the launcher's own lateness
// waking); every deadline a look decides on (the stall, the startup grace,
// the construction deadline) is itself a look time, so none waits for the
// next interval.
class RunLiveness {
 public:
  // A run spawned at `spawned`: its grace and construction deadline start.
  void Begin(SupervisionTime spawned);
  // One supervision pass's look at the run: reads `clock`, then the run's
  // row (`read_row`), then `clock` again. The row's progress is recorded at
  // the second time, and the run is judged (Judge) at the first.
  LivenessCheck Watch(const SupervisionClock& clock,
                      const std::function<RowObservation()>& read_row,
                      const LivenessLimits& limits);
  // For a row read at `now`: records its progress at `now` (a running
  // row's dispatch count; a constructing row's heartbeat too) and returns
  // why the run must be killed: kRunConstructionDeadline, kRunStalled or
  // kRunHeartbeatMissing (session.h), or empty.
  std::string_view Judge(const RowObservation& row, SupervisionTime now,
                         const LivenessLimits& limits);
  // When the next look (Watch) is due, given the last: the earliest of one
  // LivenessLookInterval after the last look was judged, the stall deadline
  // (the startup grace's end or one heartbeat timeout after the progress
  // last seen, whichever is later), and, unless the last look found the row
  // done constructing, the construction deadline. A deadline the last look
  // was already judged at or after does not count: it was decided there.
  // Holds liveness/stall deadlines at `now` when the launcher cannot attach to
  // the node registry: prevents missing-registry passes from killing healthy
  // runs as heartbeat_missing and gives runs a full heartbeat_timeout window
  // once the registry attaches, while keeping NextLook() on its normal cadence.
  void DeferLiveness(SupervisionTime now);
  SupervisionTime NextLook(const LivenessLimits& limits) const;
  SupervisionTime progress_changed_at() const { return progress_changed_at_; }
  SupervisionTime heartbeat_changed_at() const { return heartbeat_changed_at_; }

 private:
  // Records `row`'s progress as seen at `read_at`.
  void Record(const RowObservation& row, SupervisionTime read_at);
  // Why the run must be killed at `now`, given what Record kept.
  std::string_view Verdict(const RowObservation& row, SupervisionTime now,
                           const LivenessLimits& limits) const;
  // Notes the look judged at `judged_at` that saw `row`, for NextLook.
  void Looked(const RowObservation& row, SupervisionTime judged_at);

  SupervisionTime started_at_{};
  SupervisionTime progress_changed_at_{};
  SupervisionTime heartbeat_changed_at_{};
  SupervisionTime looked_at_{};
  // The last look found a row that had finished constructing: no
  // construction deadline is left to look at.
  bool constructed_{false};
  int64_t last_heartbeat_{0};
  uint64_t last_dispatch_{0};
};

}  // namespace talos::launcher
