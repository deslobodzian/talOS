// The event log's cases that need the real clock: the background writer on
// the steady clock and its semaphore's timed wait (the default
// LogWriterOptions::clock), and an idle writer's context switches over a real
// window: the integration lane (docs/TESTING.md §2). The cases that run the
// writer on a clock the test drives are log_writer_clock_test.cc; the rest of
// the log's tests are log_test.cc.

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <fstream>
#include <set>
#include <string>
#include <string_view>
#include <thread>

#include "gtest/gtest.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"

namespace talos::event::log {
namespace {

using log_test::CloseLogDescriptor;
using log_test::TempPath;

// A periodic sync interval short enough that a test waiting for one finishes
// in milliseconds, and still long against one write and fsync.
constexpr auto kShortSyncInterval = std::chrono::milliseconds{10};

// Polls `done` until it holds. The deadline only bounds a hang
// (docs/TESTING.md §6.3); no test asserts how long a wait took.
template <typename Done>
bool Eventually(Done done) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds{10};
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  return true;
}

// The periodic sync on the writer's default clock: the steady clock and its
// semaphore's timed wait, the one case that runs them to a deadline. An idle
// writer whose descriptor was closed finds out at its next periodic sync,
// with no flush.
TEST(LogDurability, IdleBackgroundWriterFsyncsWithoutExplicitFlush) {
  const auto path = TempPath("periodic_sync_closed");
  {
    LogWriter::Options options{4096, 2, /*background=*/true};
    options.sync_interval = kShortSyncInterval;
    LogWriter writer{path, "periodic_sync", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    ASSERT_TRUE(CloseLogDescriptor(path));
    EXPECT_TRUE(Eventually([&] { return writer.failed(); }));
  }
  ::unlink(path.c_str());
}

#if defined(__linux__)
using log_test::NewThread;
using log_test::ThreadIds;

// How many times thread `id` has blocked and been woken.
long VoluntarySwitches(pid_t id) {
  std::ifstream status{"/proc/self/task/" + std::to_string(id) + "/status"};
  std::string line;
  constexpr std::string_view kKey = "voluntary_ctxt_switches:";
  while (std::getline(status, line)) {
    if (line.starts_with(kKey)) return std::stol(line.substr(kKey.size()));
  }
  return -1;
}

// An idle writer sleeps until a hand-off or its periodic sync instead of
// waking every millisecond.
TEST(LogBackgroundWriter, IdleWriterDoesNotPoll) {
  const auto path = TempPath("idle_wakeups");
  {
    const std::set<pid_t> before = ThreadIds();
    LogWriter writer{path, "idle", LogWriter::Options{}};
    writer.start({}, {});
    // Returns once the writer thread has created the file and synced it;
    // all it can do next is go idle.
    writer.flush();
    const pid_t id = NewThread(before);
    ASSERT_NE(id, 0);
    const long start = VoluntarySwitches(id);
    // The window is the subject: how often an idle writer wakes in 500 ms.
    std::this_thread::sleep_for(std::chrono::milliseconds{500});
    const long wakeups = VoluntarySwitches(id) - start;
    ASSERT_GE(start, 0);
    // About 1, for the periodic sync; polling every 1 ms gave about 500.
    EXPECT_LT(wakeups, 50);
  }
  ::unlink(path.c_str());
}
#endif

}  // namespace
}  // namespace talos::event::log
