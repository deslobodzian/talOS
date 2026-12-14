#include "talOS/launcher/supervision_policy.h"

#include <algorithm>
#include <chrono>
#include <cstdint>

#include "talOS/launcher/session.h"

namespace talos::launcher {
namespace {

// Upper bound on HeartbeatTimeout so period_us * heartbeat_periods, us->ns
// conversion, and steady_clock::now() + timeout never overflow signed int64_t.
constexpr std::chrono::nanoseconds kMaxHeartbeatTimeout =
    std::chrono::hours{24 * 365};

SupervisionTime AddClamped(SupervisionTime base,
                           std::chrono::nanoseconds delta) {
  if (delta > std::chrono::nanoseconds::zero()) {
    return base > SupervisionTime::max() - delta ? SupervisionTime::max()
                                                 : base + delta;
  }
  if (delta < std::chrono::nanoseconds::zero()) {
    return base < SupervisionTime::min() - delta ? SupervisionTime::min()
                                                 : base + delta;
  }
  return base;
}

}  // namespace

std::chrono::milliseconds RestartBackoff(int restart, bool clean_exit,
                                         bool critical) {
  if (restart == 1 && critical && !clean_exit) {
    return std::chrono::milliseconds{0};
  }
  std::chrono::milliseconds backoff = kRestartInitialBackoff;
  for (int i = 1; i < restart && backoff < kRestartMaxBackoff; ++i) {
    backoff *= 2;
  }
  return std::min(backoff, kRestartMaxBackoff);
}

bool ShouldRestartNode(bool clean_exit, bool critical, int max_restarts,
                       bool stopping) {
  if (stopping || max_restarts <= 0) return false;
  return !clean_exit || critical;
}

std::chrono::nanoseconds HeartbeatTimeout(int64_t period_us,
                                          int heartbeat_periods) {
  constexpr int64_t kMinUs =
      std::chrono::microseconds{kMinHeartbeatTimeout}.count();
  constexpr int64_t kMaxUs =
      std::chrono::duration_cast<std::chrono::microseconds>(
          kMaxHeartbeatTimeout)
          .count();
  if (period_us <= 0 || heartbeat_periods <= 0) return kMinHeartbeatTimeout;
  const auto periods = static_cast<int64_t>(heartbeat_periods);
  if (period_us > kMaxUs / periods) return kMaxHeartbeatTimeout;
  return std::chrono::microseconds{std::max(kMinUs, period_us * periods)};
}

std::chrono::milliseconds RestartSchedule::Schedule(
    SupervisionTime now, const RestartLimits& limits) {
  while (!starts_.empty() && now - starts_.front() >= limits.window) {
    starts_.pop_front();
  }
  const int recent = static_cast<int>(starts_.size());
  const bool budget_exhausted =
      limits.max_restarts > 0 && recent >= limits.max_restarts;
  quarantined_ = !critical_ && budget_exhausted;
  crash_loop_ = critical_ && budget_exhausted;
  pending_ = true;
  const SupervisionTime base =
      quarantined_ ? AddClamped(starts_.front(), limits.window) : now;
  at_ =
      AddClamped(base, RestartBackoff(recent + 1, last_exit_clean_, critical_));
  return std::chrono::duration_cast<std::chrono::milliseconds>(at_ - now);
}

void RestartSchedule::Started(SupervisionTime now) {
  starts_.push_back(now);
  last_exit_clean_ = false;
  pending_ = false;
  quarantined_ = false;
}

void RestartSchedule::Cancel() {
  pending_ = false;
  quarantined_ = false;
  crash_loop_ = false;
}

void ShowRestart(NodeProcessInfo& proc, const RestartSchedule& restart) {
  proc.quarantined = restart.quarantined();
  // steady_clock's epoch, which introspect::monotonic_now_ns() shares.
  proc.retry_at_monotonic_ns =
      restart.pending() ? std::chrono::duration_cast<std::chrono::nanoseconds>(
                              restart.due_at().time_since_epoch())
                              .count()
                        : 0;
}

std::chrono::nanoseconds LivenessLookInterval(const LivenessLimits& limits) {
  return std::max(std::chrono::nanoseconds{1},
                  limits.heartbeat_timeout / kLivenessLooksPerTimeout);
}

void RunLiveness::Begin(SupervisionTime spawned) {
  started_at_ = spawned;
  progress_changed_at_ = spawned;
  heartbeat_changed_at_ = spawned;
  looked_at_ = spawned;
  constructed_ = false;
  last_heartbeat_ = 0;
  last_dispatch_ = 0;
}

void RunLiveness::DeferLiveness(SupervisionTime now) {
  progress_changed_at_ = std::max(progress_changed_at_, now);
  heartbeat_changed_at_ = std::max(heartbeat_changed_at_, now);
  looked_at_ = std::max(looked_at_, now);
}

SupervisionTime RunLiveness::NextLook(const LivenessLimits& limits) const {
  SupervisionTime next = AddClamped(looked_at_, LivenessLookInterval(limits));
  const auto consider = [&](SupervisionTime deadline) {
    if (deadline > looked_at_) next = std::min(next, deadline);
  };
  consider(
      std::max(AddClamped(started_at_, limits.startup_grace),
               AddClamped(progress_changed_at_, limits.heartbeat_timeout)));
  if (!constructed_) {
    consider(AddClamped(started_at_, limits.construction_timeout));
  }
  return next;
}

void RunLiveness::Looked(const RowObservation& row, SupervisionTime judged_at) {
  looked_at_ = judged_at;
  if (row.found && !row.constructing) constructed_ = true;
}

LivenessCheck RunLiveness::Watch(
    const SupervisionClock& clock,
    const std::function<RowObservation()>& read_row,
    const LivenessLimits& limits) {
  // A row that shows progress shows it no later than `after`, and one that
  // shows none showed none since at least `before`: a launcher stalled
  // before or after the read can only shorten the stall it measures.
  const SupervisionTime before = clock();
  const RowObservation row = read_row();
  const SupervisionTime after = clock();
  Record(row, after);
  Looked(row, before);
  return {Verdict(row, before, limits), before};
}

std::string_view RunLiveness::Judge(const RowObservation& row,
                                    SupervisionTime now,
                                    const LivenessLimits& limits) {
  Record(row, now);
  Looked(row, now);
  return Verdict(row, now, limits);
}

void RunLiveness::Record(const RowObservation& row, SupervisionTime read_at) {
  if (!row.found) return;
  // Progress is the loop's dispatch count, which an event-loop node's loop
  // thread stores itself (introspect::Reporter), so a starved reporting
  // thread cannot make a running loop look stalled. Its heartbeat, which
  // that thread writes, counts only while it constructs and has no loop
  // yet.
  const bool beat_moved = row.heartbeat != last_heartbeat_;
  const bool dispatch_moved = row.dispatch != last_dispatch_;
  if (beat_moved) {
    heartbeat_changed_at_ = read_at;
    last_heartbeat_ = row.heartbeat;
  }
  if (dispatch_moved) last_dispatch_ = row.dispatch;
  if (dispatch_moved || (row.constructing && beat_moved))
    progress_changed_at_ = read_at;
}

std::string_view RunLiveness::Verdict(const RowObservation& row,
                                      SupervisionTime now,
                                      const LivenessLimits& limits) const {
  const bool grace_over = now - started_at_ >= limits.startup_grace;
  // Registration is part of startup, not an opt-in to supervision:
  // until a row arrives, the spawn time is the last progress time.
  const bool construction_expired =
      row.constructing && now - started_at_ >= limits.construction_timeout;
  if (construction_expired) return kRunConstructionDeadline;
  if (grace_over && now - progress_changed_at_ >= limits.heartbeat_timeout)
    return row.found ? kRunStalled : kRunHeartbeatMissing;
  return {};
}

}  // namespace talos::launcher
