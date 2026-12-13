#include "talOS/launcher/session_file_worker.h"

#include <condition_variable>
#include <cstdint>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "talOS/process/process.h"
#include "talOS/process/signals_blocked.h"

namespace talos::launcher {

namespace {
// Session-wide coalescing slots beyond the per-member slots: kScheduleStart,
// kLockRefresh, and kManifestWrite.
constexpr std::size_t kSingletonSlots = 3;
}  // namespace

struct SessionFileWorker::State {
  // One slot per (kind, member): trims, then capped lines, then the
  // schedule start, the lock refresh, and the manifest write.
  struct Slot {
    Job job;
    SessionFileJob kind{SessionFileJob::kRestartTrim};
    std::size_t member{0};
    bool pending{false};
  };

  State(std::size_t member_count, Runner job_runner,
        std::function<void()> wake_loop)
      : members{member_count},
        runner{std::move(job_runner)},
        wake{std::move(wake_loop)},
        slots(2 * member_count + kSingletonSlots),
        ring(slots.size()) {}

  std::size_t SlotOf(SessionFileJob kind, std::size_t member) const {
    switch (kind) {
      case SessionFileJob::kRestartTrim:
      case SessionFileJob::kCappedLine:
        if (member >= members)
          throw std::out_of_range{"session file job for member " +
                                  std::to_string(member) + " of " +
                                  std::to_string(members)};
        return (kind == SessionFileJob::kRestartTrim ? 0 : members) + member;
      case SessionFileJob::kScheduleStart:
        return 2 * members;
      case SessionFileJob::kLockRefresh:
        return 2 * members + 1;
      case SessionFileJob::kManifestWrite:
        return 2 * members + 2;
    }
    throw std::out_of_range{"unknown session file job"};
  }

  const std::size_t members;
  const Runner runner;
  const std::function<void()> wake;

  std::mutex mutex;
  std::condition_variable work;      // The thread waits for a job or a stop.
  std::condition_variable progress;  // Stop waits for a job taken or the end.
  // Under mutex. A slot is in the ring once while it is pending, so the ring
  // never holds more than the slots.
  std::vector<Slot> slots;
  std::vector<std::size_t> ring;
  std::size_t head{0};
  std::size_t count{0};
  std::list<SessionFileResult> results;
  uint64_t taken{0};    // Jobs the thread has taken, ever.
  bool in_call{false};  // The thread is in a job: this one.
  SessionFileJob in_call_kind{SessionFileJob::kRestartTrim};
  std::size_t in_call_member{0};
  bool stopping{false};   // Run what is pending, then end.
  bool abandoned{false};  // Stop gave up: take nothing more, report nothing.
  bool ended{false};      // The thread's loop returned.
};

SessionFileWorker::SessionFileWorker(std::size_t members, Runner runner,
                                     std::function<void()> wake)
    : state_{std::make_shared<State>(members, std::move(runner),
                                     std::move(wake))} {}

SessionFileWorker::~SessionFileWorker() {
  Stop([] {});
}

void SessionFileWorker::Start() {
  if (thread_.joinable() || stopped_) return;
  const process::SignalsBlocked blocked;
  thread_ = std::thread{[state = state_] { Run(state); }};
}

void SessionFileWorker::Post(SessionFileJob kind, std::size_t member, Job job) {
  State& state = *state_;
  const std::size_t index = state.SlotOf(kind, member);
  {
    const std::lock_guard lock{state.mutex};
    if (state.abandoned || state.ended) return;  // `job` is freed below.
    State::Slot& slot = state.slots[index];
    // Swapped, so a replaced job is freed after the lock is released.
    std::swap(slot.job, job);
    if (!slot.pending) {
      slot.kind = kind;
      slot.member = member;
      slot.pending = true;
      state.ring[(state.head + state.count) % state.ring.size()] = index;
      ++state.count;
    }
  }
  state.work.notify_one();
}

std::list<SessionFileResult> SessionFileWorker::Take() {
  std::list<SessionFileResult> taken;
  const std::lock_guard lock{state_->mutex};
  taken.splice(taken.end(), state_->results);
  return taken;
}

bool SessionFileWorker::Stop(const std::function<void()>& between,
                             std::chrono::steady_clock::duration bound) {
  if (stopped_) return left_ == 0;
  stopped_ = true;
  State& state = *state_;
  if (!thread_.joinable()) {
    // Never started: nothing ran, and nothing will.
    const std::lock_guard lock{state.mutex};
    state.abandoned = true;
    left_ = state.count;
    return left_ == 0;
  }
  const auto deadline = std::chrono::steady_clock::now() + bound;
  std::unique_lock lock{state.mutex};
  state.stopping = true;
  // Jobs taken from here on get a beat each; the one in its call gets this.
  uint64_t seen = state.taken;
  lock.unlock();
  state.work.notify_one();
  between();
  lock.lock();
  for (;;) {
    // A beat for each job the thread took since the last look.
    while (seen < state.taken) {
      ++seen;
      lock.unlock();
      between();
      lock.lock();
    }
    if (state.ended) break;
    if (std::chrono::steady_clock::now() >= deadline) {
      state.abandoned = true;
      left_ = state.count + (state.in_call ? 1 : 0);
      if (state.in_call) {
        left_in_call_ = InCall{state.in_call_kind, state.in_call_member};
      }
      break;
    }
    state.progress.wait_until(
        lock, deadline, [&] { return state.ended || state.taken != seen; });
  }
  const bool drained = state.ended;
  lock.unlock();
  // An abandoned thread waiting for work ends now.
  state.work.notify_one();
  if (drained) {
    thread_.join();
  } else {
    // It holds `state_`, and every job what it touches.
    thread_.detach();
  }
  return drained;
}

void SessionFileWorker::Run(const std::shared_ptr<State>& shared) {
  // Below every node loop: its jobs are bookkeeping, never on a deadline.
  process::ConfigureBackgroundThread();
  State& state = *shared;
  std::unique_lock lock{state.mutex};
  for (;;) {
    state.work.wait(lock, [&] {
      return state.count > 0 || state.stopping || state.abandoned;
    });
    if (state.abandoned || state.count == 0) break;
    const std::size_t index = state.ring[state.head];
    state.head = (state.head + 1) % state.ring.size();
    --state.count;
    State::Slot& slot = state.slots[index];
    Job job = std::move(slot.job);
    slot.job = nullptr;
    slot.pending = false;
    const SessionFileJob kind = slot.kind;
    const std::size_t member = slot.member;
    ++state.taken;
    state.in_call = true;
    state.in_call_kind = kind;
    state.in_call_member = member;
    state.progress.notify_all();
    lock.unlock();

    std::list<SessionFileResult> result(1);
    try {
      state.runner(kind, [&] { result.front() = job(); });
    } catch (const std::exception& e) {
      result.front() = {};
      result.front().warning =
          std::string{"[launcher] a session file job failed: "} + e.what() +
          "\n";
    } catch (...) {
      result.front() = {};
      result.front().warning = "[launcher] a session file job failed\n";
    }
    result.front().kind = kind;
    result.front().member = member;
    if (result.front().empty()) result.clear();
    job = nullptr;

    lock.lock();
    state.in_call = false;
    if (!state.abandoned && !result.empty()) {
      state.results.splice(state.results.end(), result);
      // Under the lock, so nothing is woken once Stop has given up; the
      // launcher's wake is one nonblocking write.
      if (state.wake) state.wake();
    }
    state.progress.notify_all();
  }
  state.ended = true;
  state.progress.notify_all();
}

}  // namespace talos::launcher
