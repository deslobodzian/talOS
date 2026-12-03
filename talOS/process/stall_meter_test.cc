// StallMeter against a real stall of the whole process: integration tier
// (a child process and signals), apart from host_qualification_test's unit
// cases so they stay in the fast lane (docs/TESTING.md §2, §9).

#include <gtest/gtest.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <thread>

#include "talOS/process/host_qualification.h"

namespace talos::process {
namespace {

// REQ-RT-07, REQ-OPS-31: the perf and timed integration tests these serve
// call a host qualified only if StallMeter reports a stall that happened.
//
// A child process stops this whole process with SIGSTOP and resumes it with
// SIGCONT kStall later, twice, and Stop() must report at least half of
// kStall. StallMeter's thread times back-to-back 1 ms sleeps and keeps the
// worst overrun, so a stop that lands while a sample is timed (anywhere from
// one sample's `before` read to its end read) adds its whole length to that
// sample. Only the few instructions between one sample's end read and the
// next's `before` read are unmeasured, so both stops are missed only if both
// land there. Waiting for the first sample before forking keeps the first
// stop from landing before the thread has started.
//
// The floor is half of kStall: far above both what a meter that measured
// nothing reports (0) and an unstopped host's sleep overrun, while leaving
// 100 ms for SIGSTOP to reach the meter thread after kill() returns. There
// is no upper bound on purpose: a loaded host only lengthens the stop (the
// child may be late to send SIGCONT), and an upper bound would make the test
// a flake.
TEST(StallMeterTest, ReportsAWholeProcessStop) {
  constexpr auto kStall = std::chrono::milliseconds{200};
  StallMeter meter;
  while (meter.samples() == 0) std::this_thread::yield();

  const pid_t parent = ::getpid();
  const pid_t child = ::fork();
  ASSERT_GE(child, 0) << "fork: " << std::strerror(errno);
  if (child == 0) {
    // Async-signal-safe calls only: the parent has other threads (the
    // meter's, at least), so the child's heap and locks may be mid-update.
    const timespec stall{.tv_sec = 0, .tv_nsec = kStall.count() * 1'000'000};
    const timespec gap{.tv_sec = 0, .tv_nsec = 10'000'000};
    for (int i = 0; i < 2; ++i) {
      if (::kill(parent, SIGSTOP) != 0) ::_exit(1);
      ::nanosleep(&stall, nullptr);
      if (::kill(parent, SIGCONT) != 0) ::_exit(2);
      ::nanosleep(&gap, nullptr);
    }
    ::_exit(0);
  }

  int status = 0;
  pid_t waited = 0;
  do {
    waited = ::waitpid(child, &status, 0);
  } while (waited < 0 && errno == EINTR);
  ASSERT_EQ(waited, child) << "waitpid: " << std::strerror(errno);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << "the stopping child failed, wait status " << status;

  const std::uint64_t worst_us = meter.Stop();
  constexpr std::uint64_t kFloorUs =
      std::chrono::microseconds{kStall}.count() / 2;
  EXPECT_GE(worst_us, kFloorUs)
      << "two " << kStall.count() << " ms stops of the whole process were "
      << "measured as a worst overrun of " << worst_us << " us (floor "
      << kFloorUs << " us, half the stop)";
}

}  // namespace
}  // namespace talos::process
