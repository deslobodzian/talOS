// The RoboRIO loop watchdog's decision: once the deadline the loop last beat
// passes with a command in force, every poll neutralizes the outputs until a
// beat moves it, the stall is reported once, and a loop that keeps beating is
// never touched.
#include "LoopWatchdog.h"

#ifdef __linux__
#include <dirent.h>
#include <sched.h>
#include <sys/types.h>
#endif

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "RioLog.h"

namespace {

using talos::rio::LoopWatchdog;

// Outputs are live after the loop applies a command and neutral after the
// watchdog's Neutralize.
class RecordingOutputs final : public talos::rio::WatchdogOutputs {
 public:
  bool Neutralize() override {
    ++neutralize_calls;
    live = false;
    return true;
  }
  void Report(std::string_view text) override { reports.emplace_back(text); }

  bool live{false};
  int neutralize_calls{0};
  std::vector<std::string> reports;
};

// The poll period talOS/hardware/README.md "RoboRIO" states ("checks every
// 5 ms"): the watchdog acts within it of a deadline passing, the margin
// the program is held to by REQ-SAFE-25.
static_assert(LoopWatchdog::kPollPeriod == std::chrono::milliseconds{5});

// A deadline after a 100 ms command expiry. Robot.cpp beats the expiry plus
// two loop periods (WatchdogDeadlineUs, RobotSafety.h); these tests need only
// some deadline past the expiry.
constexpr uint64_t kDeadlineAfterUs = 105'000;
constexpr uint64_t kPeriodUs = 5'000;

// A loop that beats every period with a command in force is never touched,
// however long it runs; a missing beat is acted on only once its deadline
// has passed.
// REQ-SAFE-25, REQ-OPS-24
TEST(LoopWatchdog, ActsOnlyOnceTheLastArmedDeadlinePasses) {
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  uint64_t now_us = 1'000'000;
  for (int tick = 0; tick < 100; ++tick, now_us += kPeriodUs) {
    watchdog.Beat(now_us, now_us + kDeadlineAfterUs);
    watchdog.Poll(now_us + kPeriodUs - 1);
  }
  EXPECT_EQ(outputs.neutralize_calls, 0);

  const uint64_t deadline_us = now_us - kPeriodUs + kDeadlineAfterUs;
  watchdog.Poll(deadline_us - 1);
  EXPECT_EQ(outputs.neutralize_calls, 0);
  watchdog.Poll(deadline_us);
  EXPECT_EQ(outputs.neutralize_calls, 1);
  EXPECT_EQ(watchdog.stall_count(), 1u);
  watchdog.DeliverReports();
  ASSERT_EQ(outputs.reports.size(), 1u);
  // Stamped with the acting poll's time on the console's clock, so the
  // Driver Station message and its console copy line up with the program's
  // time-stamped console lines (the loop's late ticks among them).
  EXPECT_EQ(outputs.reports[0].rfind(talos::rio::ConsoleTime(deadline_us), 0),
            0u)
      << outputs.reports[0];
}

// A tick that ends with no command in force neutralized the outputs itself:
// however long the loop then stays silent, the watchdog does nothing.
// REQ-SAFE-25
TEST(LoopWatchdog, ADisarmingBeatLeavesALongSilenceAlone) {
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  watchdog.Beat(1'000'000, 1'000'000 + kDeadlineAfterUs);
  watchdog.Beat(1'005'000, 0);
  watchdog.Poll(10'000'000);
  EXPECT_EQ(outputs.neutralize_calls, 0);
  EXPECT_EQ(watchdog.stall_count(), 0u);
}

// The loop resumes on a clock reading taken before its stall, re-applies the
// command it accepted then, and stalls again before its next beat: the
// re-applied outputs are neutralized on the next poll, and every poll after,
// with the stall reported once.
// REQ-SAFE-25
TEST(LoopWatchdog, OutputsReappliedWithoutABeatAreNeutralizedAgain) {
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  const uint64_t deadline_us = 1'000'000 + kDeadlineAfterUs;
  watchdog.Beat(1'000'000, deadline_us);
  outputs.live = true;
  watchdog.Poll(deadline_us);
  EXPECT_FALSE(outputs.live);

  outputs.live = true;  // the resumed tick's Apply, then a second stall
  watchdog.Poll(deadline_us + kPeriodUs);
  EXPECT_FALSE(outputs.live);
  for (uint64_t now_us = deadline_us + 2 * kPeriodUs;
       now_us < deadline_us + 1'000'000; now_us += kPeriodUs)
    watchdog.Poll(now_us);
  EXPECT_EQ(outputs.neutralize_calls, 200);
  watchdog.DeliverReports();
  EXPECT_EQ(outputs.reports.size(), 1u);
  EXPECT_EQ(watchdog.stall_count(), 1u);
}

// A beat from the resumed loop moves the deadline: no action while it keeps
// beating, and a second stall is acted on and reported again.
// REQ-SAFE-25
TEST(LoopWatchdog, AResumedLoopReArmsIt) {
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  watchdog.Beat(1'000'000, 1'000'000 + kDeadlineAfterUs);
  watchdog.Poll(2'000'000);
  ASSERT_EQ(outputs.neutralize_calls, 1);

  uint64_t now_us = 2'000'000;
  for (int tick = 0; tick < 40; ++tick, now_us += kPeriodUs) {
    watchdog.Beat(now_us, now_us + kDeadlineAfterUs);
    watchdog.Poll(now_us + 1);
  }
  EXPECT_EQ(outputs.neutralize_calls, 1);

  watchdog.Poll(now_us - kPeriodUs + kDeadlineAfterUs);
  EXPECT_EQ(outputs.neutralize_calls, 2);
  EXPECT_EQ(watchdog.stall_count(), 2u);
  watchdog.DeliverReports();
  EXPECT_EQ(outputs.reports.size(), 2u);
}

// Outputs whose Report blocks, as HAL_SendError does on a NetComm round trip
// (13.5 ms on the bench with no Driver Station), until the test releases it.
class BlockingReportOutputs final : public talos::rio::WatchdogOutputs {
 public:
  bool Neutralize() override {
    std::lock_guard lock{mutex_};
    ++neutralize_calls_;
    changed_.notify_all();
    return true;
  }
  void Report(std::string_view) override {
    std::unique_lock lock{mutex_};
    if (++reports_started_ == 1) calls_before_report_ = neutralize_calls_;
    changed_.notify_all();
    // The deadline only bounds a hang.
    changed_.wait_for(lock, std::chrono::seconds{10},
                      [&] { return released_; });
  }
  // Waits until `n` Neutralize calls made after the first Report started
  // blocking (polls before the reporter's first delivery do not count);
  // false if they do not come within 5 s (the bound of a hang, not a
  // timing).
  bool NeutralizedWhileReportBlocked(int n) {
    std::unique_lock lock{mutex_};
    return changed_.wait_for(lock, std::chrono::seconds{5}, [&] {
      return reports_started_ > 0 &&
             neutralize_calls_ - calls_before_report_ >= n;
    });
  }
  void Release() {
    std::lock_guard lock{mutex_};
    released_ = true;
    changed_.notify_all();
  }
  int neutralize_calls() {
    std::lock_guard lock{mutex_};
    return neutralize_calls_;
  }

 private:
  std::mutex mutex_;
  std::condition_variable changed_;
  int neutralize_calls_{0};
  int reports_started_{0};
  int calls_before_report_{0};
  bool released_{false};
};

// The stall's Driver Station report is a NetComm call that can block for
// milliseconds; made on the watchdog's thread it would hold the next polls'
// neutrals behind it. So the polls go on, neutralizing each time, while the
// report is still blocked: three neutrals after it started blocking, since
// the polls before the reporter's first delivery would pass even with polls
// that wait on a delivery in progress.
// REQ-SAFE-25
TEST(LoopWatchdog, PollsKeepNeutralizingWhileTheReportBlocks) {
  BlockingReportOutputs outputs;
  LoopWatchdog watchdog{outputs};
  // Armed with a deadline the watchdog's clock is already past: every poll
  // acts.
  watchdog.Beat(1'000'000, 1'000'000);
  watchdog.Start([] { return uint64_t{2'000'000}; }, 0);
  const bool kept_polling = outputs.NeutralizedWhileReportBlocked(3);
  const int calls = outputs.neutralize_calls();
  outputs.Release();
  watchdog.Stop();
  EXPECT_TRUE(kept_polling)
      << "the polls stopped behind the blocked report after " << calls
      << " neutral(s)";
}

#ifdef __linux__
// The SCHED_FIFO priority the kernel holds for this process's thread named
// `name` (0 for any other policy), -1 when no thread has that name.
int KernelFifoPriority(const std::string& name) {
  DIR* tasks = opendir("/proc/self/task");
  if (tasks == nullptr) return -1;
  int found = -1;
  while (const dirent* entry = readdir(tasks)) {
    if (entry->d_name[0] == '.') continue;
    std::ifstream comm(std::string("/proc/self/task/") + entry->d_name +
                       "/comm");
    std::string comm_name;
    if (!std::getline(comm, comm_name) || comm_name != name) continue;
    const auto tid = static_cast<pid_t>(std::stol(entry->d_name));
    sched_param param{};
    const int policy = sched_getscheduler(tid);
    found = policy == SCHED_FIFO && sched_getparam(tid, &param) == 0
                ? param.sched_priority
                : 0;
    break;
  }
  closedir(tasks);
  return found;
}

// Robot.cpp raises the loop to SCHED_FIFO only below the priority the
// watchdog holds, so what Start reports must be what the kernel gave the
// watchdog thread, not what it asked for: a refused request (no
// CAP_SYS_NICE, an RLIMIT_RTPRIO below it; on the desktop the simulated HAL
// does not ask the kernel at all) must read 0, or a loop could outrank its
// watchdog.
// REQ-SAFE-25
TEST(LoopWatchdog, StartReportsThePriorityTheKernelGaveTheThread) {
  constexpr int kAsked = 30;
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  watchdog.Start([] { return uint64_t{0}; }, kAsked);
  const int kernel = KernelFifoPriority("talos_watchdog");
  ASSERT_GE(kernel, 0) << "no talos_watchdog thread after Start";
  EXPECT_EQ(watchdog.held_priority(), kernel)
      << "asked SCHED_FIFO " << kAsked << "; the kernel holds " << kernel;
  watchdog.Stop();
}
#endif

// The loop takes its SCHED_FIFO priority only strictly below the one the
// watchdog thread holds: at the watchdog's priority or above it, or beside a
// watchdog that holds none (0, refused), a loop that stopped sleeping would
// keep the watchdog meant to neutralize it from running.
// REQ-SAFE-25
TEST(LoopWatchdog, TheLoopRunsRealtimeOnlyBelowTheWatchdog) {
  constexpr int kLoop = 10;
  struct Case {
    int watchdog;
    bool realtime;
  };
  for (const auto& c :
       {Case{0, false}, Case{kLoop - 1, false}, Case{kLoop, false},
        Case{kLoop + 1, true}, Case{30, true}}) {
    SCOPED_TRACE(testing::Message()
                 << "watchdog " << c.watchdog << ", loop " << kLoop);
    EXPECT_EQ(talos::rio::LoopMayRunRealtime(c.watchdog, kLoop), c.realtime);
  }
}

}  // namespace

namespace talos::rio {

// Stands in for the watchdog thread's realtime request and its read-back of
// what the kernel then holds, which on the desktop never reach the kernel.
class LoopWatchdogPriority : public ::testing::Test {
 protected:
  // `request` answers the thread's request for SCHED_FIFO at a priority (true
  // when granted); `held` is the SCHED_FIFO priority the kernel then holds
  // for it (0 for none).
  static void SetPriorityCalls(LoopWatchdog& watchdog,
                               std::function<bool(int)> request,
                               std::function<int()> held) {
    watchdog.request_priority_ = std::move(request);
    watchdog.read_held_priority_ = std::move(held);
  }
};

}  // namespace talos::rio

namespace {

using talos::rio::LoopWatchdogPriority;

// Robot.cpp's loop priority (kLoopPriority), which only the RoboRIO build
// defines, and the watchdog's (kWatchdogPriority).
constexpr int kLoopPriority = 10;
constexpr int kWatchdogPriority = 30;

// The kernel refuses the watchdog thread its realtime priority (no
// CAP_SYS_NICE, an RLIMIT_RTPRIO below it): the refusal is reported once,
// stamped with the clock's time and naming the priority asked, and Start
// returns with the watchdog holding no SCHED_FIFO priority, not the one it
// asked for, which is what Robot.cpp hands LoopMayRunRealtime
// (ScheduleLoopThread(watchdog_->held_priority())): the loop stays at the
// default scheduling, where a loop that stopped sleeping cannot starve the
// watchdog meant to neutralize it.
// REQ-SAFE-25, REQ-OPS-24
TEST_F(LoopWatchdogPriority, ARefusedPriorityIsReportedAndKeepsTheLoopDefault) {
  constexpr uint64_t kNowUs = 7'000'000;
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  std::vector<int> asked;  // the watchdog thread's, read after Stop joins it
  SetPriorityCalls(
      watchdog,
      [&asked](int priority) {
        asked.push_back(priority);
        return false;
      },
      [] { return 0; });
  watchdog.Start([] { return kNowUs; }, kWatchdogPriority);
  const int held = watchdog.held_priority();
  watchdog.Stop();  // delivers the queued report

  EXPECT_EQ(asked, std::vector<int>{kWatchdogPriority});
  EXPECT_EQ(held, 0) << "asked SCHED_FIFO " << kWatchdogPriority
                     << ", refused; the kernel holds none";
  EXPECT_FALSE(talos::rio::LoopMayRunRealtime(held, kLoopPriority))
      << "watchdog holds " << held << ", loop " << kLoopPriority;
  ASSERT_EQ(outputs.reports.size(), 1u);
  const std::string& report = outputs.reports[0];
  EXPECT_EQ(report.rfind(talos::rio::ConsoleTime(kNowUs), 0), 0u) << report;
  EXPECT_NE(report.find("refused"), std::string::npos) << report;
  EXPECT_NE(report.find(std::to_string(kWatchdogPriority)), std::string::npos)
      << report;
}

// The kernel grants the watchdog thread its SCHED_FIFO priority: Start
// returns only once that request is made and its outcome read back, so the
// held_priority() Robot.cpp reads right after Start (ScheduleLoopThread) is
// the granted priority, and the loop runs realtime below it (where it does
// relative to that priority is TheLoopRunsRealtimeOnlyBelowTheWatchdog's);
// nothing is reported.
// REQ-SAFE-25
TEST_F(LoopWatchdogPriority, AGrantedPriorityIsHeldWhenStartReturns) {
  RecordingOutputs outputs;
  LoopWatchdog watchdog{outputs};
  std::atomic<int> requests{0};
  SetPriorityCalls(
      watchdog,
      [&requests](int) {
        requests.fetch_add(1);
        return true;
      },
      [] { return kWatchdogPriority; });
  watchdog.Start([] { return uint64_t{0}; }, kWatchdogPriority);
  const int held = watchdog.held_priority();
  const int requests_at_return = requests.load();
  watchdog.Stop();

  EXPECT_EQ(requests_at_return, 1) << "Start returned before the request";
  EXPECT_EQ(held, kWatchdogPriority) << "held_priority() when Start returned";
  EXPECT_TRUE(talos::rio::LoopMayRunRealtime(held, kLoopPriority))
      << "watchdog holds " << held << ", loop " << kLoopPriority;
  EXPECT_TRUE(outputs.reports.empty()) << outputs.reports[0];
}

}  // namespace
