// Unit tests for sim_gateway's NextTickDeadline pacing semantics: exact
// periodic phase when on time, zero-burst spacing after host pauses, and
// immediate resume without forced idle sleep or latch-up after slow-tick
// overruns.
#include "talOS/simulation/gateway_main.h"

#include <gtest/gtest.h>

#include <chrono>

#include "talOS/events/time.h"

namespace talos::simulation {
namespace {

using event::Duration;
using event::MonotonicTime;

constexpr Duration kTickPeriod = std::chrono::milliseconds{5};

MonotonicTime Ms(int64_t ms) {
  return MonotonicTime::from_nanos(ms * 1'000'000);
}

MonotonicTime Us(int64_t us) { return MonotonicTime::from_nanos(us * 1'000); }

// REQ-RT-06: On-time ticks advance by exact period to preserve periodic phase,
// even when wake jitter starts a tick slightly past its nominal deadline.
TEST(NextTickDeadlineTest, OnTimeTicksPreservePeriodicPhase) {
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(10), Us(10'500), kTickPeriod), Ms(15));
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(11), Ms(12), kTickPeriod), Ms(15));
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(10), Us(14'999), kTickPeriod), Ms(15));
}

// REQ-RT-07: After a host pause (e.g. SIGSTOP/SIGCONT or OS suspend), a late
// tick whose own work is fast schedules a full period after tick_start instead
// of firing a zero-sleep UDP catch-up burst.
TEST(NextTickDeadlineTest, HostPauseWithFastWorkPreventsCatchUpBurst) {
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(200), Us(200'500), kTickPeriod),
            Ms(205));
  // Boundary: tick finishes right on deadline + period after a brief delay.
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(12), Ms(15), kTickPeriod), Ms(17));
}

// REQ-RT-06, REQ-RT-07: When a tick's own work exceeds period, the next tick is
// already overdue by >= period relative to tick_start and resumes immediately
// at `end` without forcing an extra idle `period` sleep.
TEST(NextTickDeadlineTest, SlowTickOverrunResumesImmediatelyWithoutIdleSleep) {
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(10), Ms(15), kTickPeriod), Ms(15));
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(10), Ms(16), kTickPeriod), Ms(16));
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(10), Ms(24), kTickPeriod), Ms(24));
}

// REQ-RT-06, REQ-RT-07: A tick that wakes late and does partial work spaces
// the next tick at tick_start + period (preserving >= period spacing without
// adding an unnecessary full idle period after `end`).
TEST(NextTickDeadlineTest, LateStartPartialWorkSpacesByRemainingPeriod) {
  EXPECT_EQ(NextTickDeadline(Ms(10), Ms(13), Ms(16), kTickPeriod), Ms(18));
}

// REQ-RT-06, REQ-RT-07: A transient 6 ms overrun followed by normal 2.6 ms
// ticks recovers cleanly to 5 ms pacing on the very next tick instead of
// latching into a forced-sleep / 2x-substep overrun spiral.
TEST(NextTickDeadlineTest, RecoversImmediatelyAfterTransientOverrunSpike) {
  MonotonicTime deadline = Ms(10);
  // Tick 1: starts at 10 ms, takes 6 ms -> ends at 16 ms -> next deadline 16 ms
  // (0 ms forced sleep; inter-tick delta is 6 ms, not 11 ms).
  const MonotonicTime tick1_start = deadline;
  const MonotonicTime tick1_end = tick1_start + std::chrono::milliseconds{6};
  deadline = NextTickDeadline(deadline, tick1_start, tick1_end, kTickPeriod);
  EXPECT_EQ(deadline, Ms(16));

  // Tick 2: starts at 16 ms, takes 2.6 ms -> ends at 18.6 ms -> resumes exact
  // 5 ms pacing at 21 ms.
  const MonotonicTime tick2_start = deadline;
  const MonotonicTime tick2_end =
      tick2_start + std::chrono::microseconds{2'600};
  deadline = NextTickDeadline(deadline, tick2_start, tick2_end, kTickPeriod);
  EXPECT_EQ(deadline, Ms(21));

  // Tick 3: starts at 21 ms, takes 2.6 ms -> ends at 23.6 ms -> 26 ms.
  const MonotonicTime tick3_start = deadline;
  const MonotonicTime tick3_end =
      tick3_start + std::chrono::microseconds{2'600};
  deadline = NextTickDeadline(deadline, tick3_start, tick3_end, kTickPeriod);
  EXPECT_EQ(deadline, Ms(26));
}

}  // namespace
}  // namespace talos::simulation
