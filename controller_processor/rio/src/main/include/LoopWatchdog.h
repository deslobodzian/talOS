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

// A backstop for the RoboRIO loop (Robot.cpp), the one thread that enforces
// the command timeout and output neutral (Gateway::Tick). If that loop stops
// ticking (starved of the CPU, or blocked) right after it applied a command,
// nothing else would stop the outputs: TalonFX controls are one-shot and
// their device-side expiry is unmeasured, and DIO and PWM outputs hold their
// last value. So each tick ends with a beat carrying the deadline by which
// the loop's next tick would have neutralized the command in force (its
// expiry plus two loop periods: one for the tick that sees it and one for
// that tick's own work before its beat; WatchdogDeadlineUs in
// RobotSafety.h), and a thread of its own, at a realtime priority above the
// loop, neutralizes every output on every poll once that deadline has
// passed, until a beat moves it.
//
// It does not fight a running loop: a loop on time beats a later deadline
// before each one passes. Neutralizing on every poll, not once per stall,
// also covers a loop that resumes on a stale clock reading, re-applies a
// command and stalls again before its next beat.
//
// Its reports (a Driver Station error: a NetComm round trip that can block for
// milliseconds) never run on its thread: it copies each into a fixed ring and
// a reporter thread of its own, at the default scheduling, delivers them, as
// RioLog's logger thread does for the loop. The watchdog thread touches no
// lock and makes no call for a report, so its next poll never waits on one.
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

  // The loop thread, every tick, after the gateway ran: `now_us` is the
  // tick's time and `deadline_us` the time by which the loop would have
  // neutralized the command still in force, or 0 when none is (this tick
  // neutralized every output itself), which disarms the watchdog until a
  // beat arms it. Both on one clock. Never blocks.
  void Beat(uint64_t now_us, uint64_t deadline_us);

  // The watchdog thread, every kPollPeriod; tests call it directly on a
  // watchdog that was not started. `now_us` is on the clock Beat uses.
  void Poll(uint64_t now_us);

  // The reporter thread, every kReportPeriod: hands each queued report to
  // WatchdogOutputs::Report, oldest first. Tests call it directly on a
  // watchdog that was not started.
  void DeliverReports();

  // Starts the reporter thread, at the caller's scheduling, then the
  // watchdog thread, which reads `clock` (microseconds, the clock the
  // loop beats with). `realtime_priority` 1-99 asks for SCHED_FIFO at that
  // priority (frc::SetCurrentThreadPriority); 0 keeps the default
  // scheduling. A refused request is reported once and the thread runs on.
  // Returns once the thread has made that request (or after
  // kStartHandshakeTimeout), so held_priority() is then the outcome.
  // Stop() (also the destructor) joins both, after the reporter delivered
  // what was queued.
  void Start(std::function<uint64_t()> clock, int realtime_priority);
  void Stop();

  // The SCHED_FIFO priority the watchdog thread holds, read back from the
  // kernel after its request; 0 when it holds none (refused, not asked,
  // not started, or not on Linux). The loop raises itself only below it.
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
  // The watchdog thread's realtime request for itself (true when granted)
  // and its read-back of the SCHED_FIFO priority the kernel then holds for
  // it (0 for none), both made once by Run before it lets Start return. Empty:
  // frc::SetCurrentThreadPriority(true, priority), and the kernel's
  // sched_getscheduler and sched_getparam (0 off Linux). phoenixTest sets
  // them: on the desktop the simulated HAL never asks the kernel, so neither
  // a refusal nor a grant can happen there.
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
