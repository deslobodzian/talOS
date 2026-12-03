#include "LoopWatchdog.h"

#include <frc/Threads.h>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include <cstdio>
#include <future>
#include <memory>
#include <utility>

#include "RioLog.h"

namespace talos::rio {
namespace {

// The SCHED_FIFO priority the kernel holds for the calling thread, 0 for
// any other policy (or off Linux).
int KernelFifoPriority() {
#ifdef __linux__
  sched_param param{};
  if ((sched_getscheduler(0) & ~SCHED_RESET_ON_FORK) == SCHED_FIFO &&
      sched_getparam(0, &param) == 0) {
    return param.sched_priority;
  }
#endif
  return 0;
}

}  // namespace

LoopWatchdog::~LoopWatchdog() { Stop(); }

void LoopWatchdog::Beat(uint64_t now_us, uint64_t deadline_us) {
  beat_us_.store(now_us, std::memory_order_relaxed);
  deadline_us_.store(deadline_us, std::memory_order_release);
}

void LoopWatchdog::Poll(uint64_t now_us) {
  const uint64_t deadline = deadline_us_.load(std::memory_order_acquire);
  // Disarmed, or the loop still has time to neutralize the command itself.
  if (deadline == 0 || now_us < deadline) return;
  // Every poll until a beat moves the deadline: the loop may have re-applied
  // outputs since the last poll without beating (a tick on a stale clock
  // reading that stalled again), and a dropped send is retried.
  const bool neutral = outputs_.Neutralize();
  if (deadline == reported_deadline_us_) return;
  reported_deadline_us_ = deadline;
  const uint64_t stall = stalls_.fetch_add(1, std::memory_order_relaxed) + 1;
  // Possibly a newer beat's time than the deadline's; the text only.
  const uint64_t beat_us = beat_us_.load(std::memory_order_relaxed);
  char time[kConsoleTimeSize];
  FormatConsoleTime(now_us, time);
  char text[256];
  std::snprintf(
      text, sizeof(text),
      "%sRoboRIO loop stalled past an expired command: no tick for %llu ms, "
      "%llu ms past its deadline; watchdog %s every output each poll until "
      "it ticks (stall %llu)",
      time,
      static_cast<unsigned long long>(
          now_us > beat_us ? (now_us - beat_us) / 1000 : 0),
      static_cast<unsigned long long>((now_us - deadline) / 1000),
      neutral ? "neutralized" : "could not reach (retrying)",
      static_cast<unsigned long long>(stall));
  Queue(text);
}

void LoopWatchdog::Queue(const char* text) {
  const uint64_t head = report_head_.load(std::memory_order_relaxed);
  if (head - report_tail_.load(std::memory_order_acquire) >= kReportSlots) {
    dropped_reports_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  auto& slot = reports_[head % kReportSlots];
  // Truncating, like the poll's own formatting on this thread.
  std::snprintf(slot.data(), slot.size(), "%s", text);
  report_head_.store(head + 1, std::memory_order_release);
}

void LoopWatchdog::DeliverReports() {
  uint64_t tail = report_tail_.load(std::memory_order_relaxed);
  const uint64_t head = report_head_.load(std::memory_order_acquire);
  for (; tail != head; ++tail) {
    outputs_.Report(reports_[tail % kReportSlots].data());
    // Frees the slot for the watchdog thread only after the report.
    report_tail_.store(tail + 1, std::memory_order_release);
  }
}

void LoopWatchdog::Start(std::function<uint64_t()> clock,
                         int realtime_priority) {
  if (thread_.joinable() || reporter_.joinable()) return;
  stop_.store(false, std::memory_order_relaxed);
  stop_reporter_.store(false, std::memory_order_relaxed);
  // From this thread, so it takes the caller's scheduling, not the
  // watchdog's realtime priority.
  reporter_ = std::thread([this] { RunReporter(); });
  held_priority_.store(0, std::memory_order_relaxed);
  // Owned here and outliving the wait; the thread only sets it.
  auto requested = std::make_shared<std::promise<void>>();
  std::future<void> done = requested->get_future();
  try {
    thread_ =
        std::thread([this, clock = std::move(clock), realtime_priority,
                     requested] { Run(clock, realtime_priority, *requested); });
  } catch (...) {
    Stop();
    throw;
  }
  done.wait_for(kStartHandshakeTimeout);
}

void LoopWatchdog::Stop() {
  if (thread_.joinable()) {
    stop_.store(true, std::memory_order_relaxed);
    thread_.join();
  }
  // After the watchdog thread, so its last report is delivered.
  if (reporter_.joinable()) {
    stop_reporter_.store(true, std::memory_order_relaxed);
    reporter_.join();
  }
}

void LoopWatchdog::RunReporter() {
#ifdef __linux__
  pthread_setname_np(pthread_self(), "talos_wd_report");
#endif
  while (!stop_reporter_.load(std::memory_order_relaxed)) {
    DeliverReports();
    std::this_thread::sleep_for(kReportPeriod);
  }
  DeliverReports();
}

void LoopWatchdog::Run(const std::function<uint64_t()>& clock,
                       int realtime_priority, std::promise<void>& requested) {
#ifdef __linux__
  // So a thread listing (ps -L) on the RoboRIO can tell it from the loop.
  pthread_setname_np(pthread_self(), "talos_watchdog");
#endif
  if (realtime_priority > 0 &&
      !(request_priority_
            ? request_priority_(realtime_priority)
            : frc::SetCurrentThreadPriority(true, realtime_priority))) {
    char time[kConsoleTimeSize];
    FormatConsoleTime(clock(), time);
    char text[160];
    std::snprintf(text, sizeof(text),
                  "%sRoboRIO loop watchdog: realtime priority %d refused; it "
                  "runs at default scheduling, and so does the loop",
                  time, realtime_priority);
    Queue(text);
  }
  // What the kernel holds for this thread, not what was asked (nor glibc's
  // cached copy): the loop raises itself only below this.
  held_priority_.store(
      read_held_priority_ ? read_held_priority_() : KernelFifoPriority(),
      std::memory_order_release);
  requested.set_value();
  while (!stop_.load(std::memory_order_relaxed)) {
    Poll(clock());
    std::this_thread::sleep_for(kPollPeriod);
  }
}

}  // namespace talos::rio
