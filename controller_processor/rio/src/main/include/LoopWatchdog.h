#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <string_view>
#include <thread>

// Real-time backstop for the RoboRIO loop thread (see README.md).
//
// Runs at SCHED_FIFO strictly above the loop (`LoopMayRunRealtime`). Each tick
// calls Beat(now_us, deadline_us) with the active command's neutral deadline
// (expiry + 2 periods; 0 when disarmed). Once past deadline, neutralizes every
// output on every poll until a new beat advances it, and queues NetComm stall
// reports into a lock-free SPSC ring drained by a default-scheduled reporter.
namespace talos::rio {

// Whether the loop thread may take SCHED_FIFO `loop_priority` beside a
// watchdog thread holding SCHED_FIFO `watchdog_priority`
// (LoopWatchdog::held_priority(), 0 for none): only strictly below it, so the
// watchdog still preempts a loop that stops sleeping. Otherwise the loop keeps
// the default scheduling (Robot.cpp, ScheduleLoopThread).
constexpr bool LoopMayRunRealtime(int watchdog_priority, int loop_priority) {
  return loop_priority < watchdog_priority;
}

// What the watchdog acts on: the RoboRIO's outputs, a recorder in tests.
class WatchdogOutputs {
 public:
  virtual ~WatchdogOutputs() = default;
  // Every motor NeutralOut, every DIO output false, every PWM output
  // disabled; idempotent. False when an output could not be reached (the
  // devices are being rebuilt by a configure, or a send failed); the
  // watchdog retries on its next poll.
  virtual bool Neutralize() = 0;
  // Once per deadline passed, after the first Neutralize attempt. `text`
  // starts with the acting poll's ConsoleTime (RioLog.h). Called on the
  // watchdog's reporter thread, never the watchdog's own, so it may block.
  virtual void Report(std::string_view text) = 0;
};

class LoopWatchdog {
 public:
  // How often the thread checks the beat: a passed deadline is acted on
  // within this of passing.
  static constexpr std::chrono::microseconds kPollPeriod{5000};
  // How often the reporter thread delivers queued reports, and how many it
  // holds: one more is dropped and counted (dropped_reports()).
  static constexpr std::chrono::milliseconds kReportPeriod{20};
  static constexpr std::size_t kReportSlots = 4;
  static constexpr std::size_t kReportSize = 256;

  explicit LoopWatchdog(WatchdogOutputs& outputs) : outputs_{outputs} {}
  ~LoopWatchdog();
  LoopWatchdog(const LoopWatchdog&) = delete;
  LoopWatchdog& operator=(const LoopWatchdog&) = delete;

  // Loop thread (lock-free): records beat time and neutral deadline (0
  // disarms).
  void Beat(uint64_t now_us, uint64_t deadline_us);
  // Watchdog thread every kPollPeriod (callable directly in unit tests).
  void Poll(uint64_t now_us);
  // Reporter thread every kReportPeriod (callable directly in unit tests).
  void DeliverReports();

  // Starts reporter (caller scheduling) and watchdog thread
  // (`realtime_priority` 1-99 requests SCHED_FIFO; 0 keeps default), waiting up
  // to kStartHandshakeTimeout so held_priority() reflects kernel grant. Stop()
  // flushes queued reports and joins both threads.
  void Start(std::function<uint64_t()> clock, int realtime_priority);
  void Stop();

  // Kernel-verified SCHED_FIFO priority (0 if ungranted/non-Linux).
  int held_priority() const {
    return held_priority_.load(std::memory_order_acquire);
  }

  // How long Start waits for the thread's priority request.
  static constexpr std::chrono::milliseconds kStartHandshakeTimeout{1000};

  // Deadlines passed (stalls) since construction.
  uint64_t stall_count() const {
    return stalls_.load(std::memory_order_relaxed);
  }
  // Reports dropped because kReportSlots were still undelivered: stalls
  // with no Driver Station error. The loop prints each rise (LoopConsole.h).
  uint64_t dropped_reports() const {
    return dropped_reports_.load(std::memory_order_relaxed);
  }

 private:
  friend class LoopWatchdogPriority;

  void Run(const std::function<uint64_t()>& clock, int realtime_priority,
           std::promise<void>& requested);
  void RunReporter();
  // The watchdog thread (the only producer): copies `text` into the ring,
  // or drops it when the ring is full. Atomics and a bounded copy only.
  void Queue(const char* text);

  WatchdogOutputs& outputs_;
  // The latest beat's deadline, 0 while disarmed: one word, so the watchdog
  // never pairs one beat's time with another's arming.
  std::atomic<uint64_t> deadline_us_{0};
  // The latest beat's time, for the report only.
  std::atomic<uint64_t> beat_us_{0};

  // Poll-side state: the deadline last reported.
  uint64_t reported_deadline_us_{0};
  std::atomic<uint64_t> stalls_{0};

  std::atomic<int> held_priority_{0};
  // Test hooks (phoenixTest) overriding SCHED_FIFO request and kernel priority
  // read-back; empty uses frc::SetCurrentThreadPriority and sched_getparam.
  std::function<bool(int priority)> request_priority_;
  std::function<int()> read_held_priority_;
  std::atomic<bool> stop_{false};
  std::thread thread_;

  // Single-producer (the watchdog thread), single-consumer (the reporter)
  // ring: a slot below head and at or above tail holds a queued report.
  std::array<std::array<char, kReportSize>, kReportSlots> reports_{};
  std::atomic<uint64_t> report_head_{0};
  std::atomic<uint64_t> report_tail_{0};
  std::atomic<uint64_t> dropped_reports_{0};
  std::atomic<bool> stop_reporter_{false};
  std::thread reporter_;
};

}  // namespace talos::rio
