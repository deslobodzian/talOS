// The reporter's cases that wait on its thread in real time, kept out of
// registry_test's fast lane (docs/TESTING.md §2 "one target, one lane"): the
// construction heartbeat, the refresh cadence, stop(), what a sample copies
// into the row and the thread's priority are the reporting thread's own, on
// the host's clock, under a running RealtimeEventLoop.

#include <gtest/gtest.h>
#include <sys/resource.h>
#include <unistd.h>

#if defined(__linux__)
#include <dirent.h>
#include <sched.h>
#include <sys/syscall.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iterator>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/events/log/log_writer.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/introspection/registry_test_support.h"
#include "talOS/introspection/reporter.h"
#include "talOS/process/process.h"

namespace talos::introspect {
namespace {

using namespace std::chrono_literals;

using registry_test::kCountSchema;
using registry_test::Registry;

// The nice value this test process started at, read before any test runs.
// Started at kBackgroundNice or above (`nice -n 10`), every thread is
// background from its creation, so a thread lowering itself is not seen.
const int kStartNice = []() noexcept {
  errno = 0;
  const int nice = ::getpriority(PRIO_PROCESS, 0);
  return errno == 0 ? nice : 0;
}();

TEST_F(Registry, ReporterPublishesARunningLoopWithoutTouchingItsManifest) {
  const std::string topic = "/probe/state/p" + std::to_string(::getpid());
  const std::string feed = "/probe/telemetry/p" + std::to_string(::getpid());
  const std::string watched = "/probe/status/p" + std::to_string(::getpid());
  event::RealtimeEventLoop<> loop;

  struct Handler {
    std::uint64_t fired{0};
    std::function<void()> after_tick;
    void OnTick(const event::Context&) {
      ++fired;
      if (after_tick) after_tick();
    }
  } handler;

  auto timer =
      event::make_timer<&Handler::OnTick>(loop, "introspect_tick", &handler);
  const std::uint16_t sender = loop.register_sender(
      topic, /*message_bytes=*/8, /*alignment=*/8, kCountSchema);
  // No callback, so latest-only: its dropped count includes skips by design.
  const std::uint16_t latest =
      loop.register_watcher(watched, /*message_bytes=*/8, /*alignment=*/8,
                            kCountSchema, event::Thunk{});
  const std::size_t sources_before = loop.manifest().size();
  // What the node's Target last selected: index 1, "auto".
  std::atomic<std::int32_t> selected{1};

  Reporter reporter{
      {.name = "probe",
       .target = "//talOS/introspection:registry_real_clock_test",
       .session_id = 42,
       .simulation = true,
       // A topic the node owns outside the loop, carrying its
       // attribute inline.
       .extra = {{.kind = event::SourceKind::SENDER,
                  .name = feed,
                  .message_bytes = 64,
                  .flags = naming::kSourceFlagOptional}},
       // The loop's own sender, keyed by name because the loop
       // has no idea that this one's consumer is off-box.
       .endpoints = {{topic, naming::kSourceFlagExternal}},
       .selections = {{.sources = {"teleop", "auto"},
                       .selected = [&selected] { return selected.load(); }}},
       .period = 20ms,
       .registry_path = path_}};
  {
    RegistryReader reader{path_};
    const auto nodes = reader.nodes();
    ASSERT_EQ(nodes.size(), 1u);
    EXPECT_TRUE(nodes.front().flags & kFlagConstructing);
    EXPECT_FALSE(nodes.front().alive);
    EXPECT_EQ(nodes.front().pid, static_cast<std::uint64_t>(::getpid()));
    EXPECT_EQ(nodes.front().session_id, 42u);
    EXPECT_TRUE(nodes.front().sources.empty());
    const auto first_beat = nodes.front().heartbeat_monotonic_ns;
    // The construction heartbeat beats every 10 ms on the reporter's own
    // thread and signals nothing, so the row is polled; the deadline only
    // bounds a hang (docs/TESTING.md §6.3).
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (reader.nodes().front().heartbeat_monotonic_ns == first_beat &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(2ms);
    }
    EXPECT_GT(reader.nodes().front().heartbeat_monotonic_ns, first_beat);
  }
  reporter.start(loop);

  // Read the registry while the loop still runs: once it stops, the reporter
  // releases the row, and a loaded host may get there before the test reads.
  std::optional<std::vector<NodeSnapshot>> live;
  handler.after_tick = [&] {
    if (live || handler.fired < 20 || !reporter.published()) return;
    auto reader = RegistryReader::open(path_);
    if (!reader) return;
    auto nodes = reader->nodes();
    if (nodes.size() == 1 && nodes.front().dispatch_count > 0 &&
        nodes.front().sources.size() == 4 &&
        nodes.front().sources[0].events > 0) {
      live = std::move(nodes);
      loop.exit();
    }
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(5s);  // Bound only; exits as soon as a sample is visible.

  // Introspection must not appear in the manifest: it would change every
  // source id and make existing logs unreplayable.
  EXPECT_EQ(loop.manifest().size(), sources_before);
  ASSERT_TRUE(reporter.published()) << reporter.error();
  EXPECT_GT(handler.fired, 0u);
  ASSERT_TRUE(live) << "no registry sample while the loop ran";
  const auto& nodes = *live;
  ASSERT_EQ(nodes.size(), 1u);
  const NodeSnapshot& node = nodes.front();

  EXPECT_EQ(node.name, "probe");
  EXPECT_EQ(node.session_id, 42u);
  EXPECT_TRUE(node.flags & kFlagSimulation);
  EXPECT_TRUE(node.alive);
  EXPECT_GT(node.dispatch_count, 0u);

  ASSERT_EQ(node.sources.size(), 4u);
  EXPECT_EQ(node.sources[0].kind, event::SourceKind::TIMER);
  EXPECT_EQ(node.sources[0].name, "introspect_tick");
  EXPECT_GT(node.sources[0].events, 0u);
  // A timer has no far end, so it carries no attributes.
  EXPECT_EQ(node.sources[0].flags, 0u);

  EXPECT_EQ(node.sources[1].kind, event::SourceKind::SENDER);
  EXPECT_EQ(node.sources[1].name, topic);
  EXPECT_EQ(node.sources[1].id, sender);
  // Nothing was published on it, so it must read as idle rather than as
  // traffic that never happened -- and it must read as deliberately
  // unsubscribed rather than as a topic whose subscriber is missing.
  EXPECT_EQ(node.sources[1].events, 0u);
  EXPECT_TRUE(node.sources[1].external());
  EXPECT_FALSE(node.sources[1].optional());
  EXPECT_FALSE(node.sources[1].latest_only());

  // Only the loop knows which watchers skip to the newest message; the
  // reporter publishes it so a viewer does not call those skips loss.
  EXPECT_EQ(node.sources[2].id, latest);
  EXPECT_EQ(node.sources[2].flags, naming::kSourceFlagLatestOnly);

  EXPECT_EQ(node.sources[3].name, feed);
  EXPECT_TRUE(node.sources[3].optional());
  EXPECT_FALSE(node.sources[3].external());

  ASSERT_EQ(node.selections.size(), 1u);
  EXPECT_EQ(node.selections[0].sources,
            (std::vector<std::string>{"teleop", "auto"}));
  EXPECT_EQ(node.selections[0].selected_source(), "auto");
}

// While its loop runs, a node's reporting thread wakes once per refresh and
// for nothing else: no wake polls for the loop's end (a 10 ms poll would be
// 100 wakeups/s in every process, which a host running many nodes pays for).
// At a 50 ms refresh the thread wakes at most once per period over the
// window, plus one at each end. Each refresh still moves the heartbeat, which
// keeps the row alive (kLivenessTimeout). The loop runs until the heartbeat
// has moved twice and half a second has passed since the row was published.
// REQ-RT-21
TEST_F(Registry, ARunningReporterWakesOnlyToRefresh) {
  constexpr auto kPeriod = 50ms;
  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "tick", &handler);
  Reporter reporter{
      {.name = "quiet", .period = kPeriod, .registry_path = path_}};
  reporter.start(loop);
  RegistryReader reader{path_};
  const auto heartbeat = [&] {
    const auto nodes = reader.nodes();
    return nodes.size() == 1 ? nodes.front().heartbeat_monotonic_ns : 0;
  };
  std::optional<std::chrono::steady_clock::time_point> since;
  std::uint64_t wakeups_before = 0;
  std::uint64_t wakeups = 0;
  std::int64_t last_beat = 0;
  int beats = 0;
  std::chrono::steady_clock::duration window{};
  handler.on_tick = [&] {
    if (!reporter.published()) return;
    const auto now = std::chrono::steady_clock::now();
    if (!since) {
      since = now;
      wakeups_before = reporter.wakeups();
      last_beat = heartbeat();
      return;
    }
    if (const std::int64_t beat = heartbeat(); beat != last_beat) {
      last_beat = beat;
      ++beats;
    }
    if (beats < 2 || now - *since < 500ms) return;
    wakeups = reporter.wakeups() - wakeups_before;
    window = now - *since;
    loop.exit();
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 5ms);
  loop.run_for(10s);  // Bound only; exits after two refreshes.

  ASSERT_GE(beats, 2) << "the heartbeat stopped moving while the loop ran";
  // One wake per period, and one more at each end of the window.
  const auto allowed = static_cast<std::uint64_t>(window / kPeriod) + 2;
  EXPECT_LE(wakeups, allowed)
      << "over "
      << std::chrono::duration_cast<std::chrono::milliseconds>(window).count()
      << " ms at a " << kPeriod.count() << " ms refresh";
}

// talos::Run stops its reporter as soon as the loop returns; the stop must
// not wait out the refresh in progress, here 30 s long.
TEST_F(Registry, StoppingAReporterEndsItsRefreshWaitAtOnce) {
  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "tick", &handler);
  Reporter reporter{{.name = "patient", .period = 30s, .registry_path = path_}};
  reporter.start(loop);
  handler.on_tick = [&] {
    if (reporter.published()) loop.exit();
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 1ms);
  loop.run_for(10s);  // Bound only; exits once the row is published.
  ASSERT_TRUE(reporter.published()) << reporter.error();

  const auto before = std::chrono::steady_clock::now();
  reporter.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - before, 10s)
      << "stop() waited for the 30 s refresh";
}

// The launcher's stall check reads the row's dispatch count as the loop's
// progress. The loop thread stores it at every dispatch, so a reporting thread
// that cannot run -- starved below the realtime loops of a loaded host; here
// blocked in a selection callback mid-sample -- leaves it current. Before, the
// reporting thread copied it every 10 ms, and a starved one froze the row of
// a loop that kept time until the launcher killed the node as stalled.
// REQ-RT-18
TEST_F(Registry, LoopStoresItsProgressWhileTheReporterIsBlocked) {
  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "progress", &handler);
  std::atomic<bool> hold{true};
  std::atomic<bool> held{false};
  Reporter reporter{{.name = "starved",
                     .selections = {{.sources = {"teleop"},
                                     .selected =
                                         [&] {
                                           held = true;
                                           hold.wait(true);
                                           return 0;
                                         }}},
                     .registry_path = path_}};
  reporter.start(loop);
  RegistryReader reader{path_};
  const auto row = [&] {
    const auto nodes = reader.nodes();
    return nodes.size() == 1 ? nodes.front().dispatch_count : 0;
  };
  std::optional<std::uint64_t> at_hold;
  int ticks_held = 0;
  std::uint64_t after = 0;
  std::uint64_t loop_count = 0;
  handler.on_tick = [&] {
    if (!held) return;
    if (!at_hold) {
      at_hold = row();
      return;
    }
    // 100 ticks of 2 ms: longer than a 300 ms pause plus the old cadence
    // needed to reach the launcher's 500 ms floor, at a fraction of the cost.
    if (++ticks_held < 100) return;
    after = row();
    loop_count = loop.dispatch_count();
    hold = false;
    hold.notify_all();
    loop.exit();
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(5s);  // Bound only; exits once the reporter has been held.
  hold = false;
  hold.notify_all();

  ASSERT_TRUE(held) << reporter.error();
  ASSERT_TRUE(at_hold) << "the loop never ticked with the reporter held";
  EXPECT_GE(after, *at_hold + 100);
  EXPECT_EQ(after, loop_count);
}

// The Reporter copies a gap in the loop's own event log into the row, which
// is all the launcher has of a run killed during one: a running loop whose
// LogWriter dropped one record too large for its buffers shows kFlagLogGap.
// REQ-OPS-52
TEST_F(Registry, TheReporterCopiesTheLoopsLogGapIntoTheRow) {
  const std::string log = ::testing::TempDir() + "/registry_gap_" +
                          std::to_string(::getpid()) + ".tlog";
  event::RealtimeEventLoop<event::log::LogWriter> loop{
      event::log::LogWriter{log, "gapped", 512}};
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "gap_tick", &handler);
  Reporter reporter{{.name = "gapped", .period = 5ms, .registry_path = path_}};
  reporter.start(loop);
  RegistryReader reader{path_};
  const std::vector<std::byte> oversized(1024, std::byte{1});
  bool dropped = false;
  bool flagged = false;
  handler.on_tick = [&] {
    if (!dropped) {
      event::Context context{};
      context.kind = event::EventKind::TIMER;
      loop.recorder().dispatch(context, oversized);
      dropped = true;
      return;
    }
    const auto nodes = reader.nodes();
    if (nodes.size() == 1 && nodes.front().log_gap()) {
      flagged = true;
      loop.exit();
    }
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(10s);  // Bound only; exits once the row shows the gap.
  ASSERT_EQ(loop.recorder().gaps(), 1u);
  EXPECT_TRUE(flagged) << "the row never showed the loop's log gap";
  ::unlink(log.c_str());
}

// REQ-CONTRACT-09: Reporter's ExtraSource flags must attach only to the extra
// source's own manifest entry and not smear onto a loop source sharing the same
// topic name.
TEST_F(Registry, ReporterExtraSourceFlagsDoNotSmearOntoLoopSources) {
  const std::string topic = "/shared/state";
  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "tick", &handler);
  (void)loop.register_watcher(topic, sizeof(std::uint64_t),
                              alignof(std::uint64_t), kCountSchema, {});

  Reporter reporter{{.name = "mixed",
                     .extra = {{.kind = event::SourceKind::SENDER,
                                .name = topic,
                                .message_bytes = sizeof(std::uint64_t),
                                .alignment = alignof(std::uint64_t),
                                .flags = naming::kSourceFlagExternal |
                                         naming::kSourceFlagOptional}},
                     .period = 20ms,
                     .registry_path = path_}};
  reporter.start(loop);
  std::optional<std::vector<NodeSnapshot>> live;
  handler.on_tick = [&] {
    if (!reporter.published()) return;
    auto reader = RegistryReader::open(path_);
    if (!reader) return;
    auto nodes = reader->nodes();
    if (nodes.size() == 1 && nodes.front().sources.size() == 3) {
      live = std::move(nodes);
      loop.exit();
    }
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(5s);

  ASSERT_TRUE(live.has_value());
  const auto& sources = live->front().sources;
  ASSERT_EQ(sources.size(), 3u);
  // Loop watcher on `topic` must NOT inherit the ExtraSource's flags.
  EXPECT_EQ(sources[1].kind, event::SourceKind::WATCHER);
  EXPECT_EQ(sources[1].name, topic);
  EXPECT_FALSE(sources[1].external());
  EXPECT_FALSE(sources[1].optional());
  // ExtraSource on `topic` keeps its own flags.
  EXPECT_EQ(sources[2].kind, event::SourceKind::SENDER);
  EXPECT_EQ(sources[2].name, topic);
  EXPECT_TRUE(sources[2].external());
  EXPECT_TRUE(sources[2].optional());
}

// REQ-RT-10: Reporter's helper thread configures itself via
// ConfigureBackgroundThread() (SCHED_OTHER + nice >= kBackgroundNice on Linux,
// QOS_CLASS_UTILITY on macOS) so it runs below every node loop thread,
// verifiable without realtime privilege.
TEST_F(Registry, ReporterThreadRunsAsBackground) {
  // Verify on a fresh std::thread (not the gtest main thread, which macOS CI
  // launchd runners spawn at QOS_CLASS_UTILITY) that new threads do not
  // inherit background priority by default.
  bool plain_thread_background = true;
  std::thread baseline{
      [&] { plain_thread_background = process::ThreadIsBackground(); }};
  baseline.join();
  if (plain_thread_background && kStartNice >= process::kBackgroundNice) {
    GTEST_SKIP() << "the process started at nice " << kStartNice
                 << ", already background: the helper lowering itself "
                    "cannot be seen";
  }
  ASSERT_FALSE(plain_thread_background)
      << "fresh std::thread already runs at background priority";
  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "bg_tick", &handler);
  std::atomic<bool> observed{false};
  std::atomic<bool> selection_background{false};
  std::atomic<bool> extra_background{false};
  Reporter reporter{
      {.name = "bg_probe",
       .extra = {{.kind = event::SourceKind::SENDER,
                  .name = "/bg/telemetry/p" + std::to_string(::getpid()),
                  .message_bytes = 8,
                  .events =
                      [&] {
                        extra_background.store(process::ThreadIsBackground(),
                                               std::memory_order_relaxed);
                        return std::uint64_t{1};
                      }}},
       .selections = {{.sources = {"teleop"},
                       .selected =
                           [&] {
                             selection_background.store(
                                 process::ThreadIsBackground(),
                                 std::memory_order_relaxed);
                             observed.store(true, std::memory_order_release);
                             return 0;
                           }}},
       .period = 5ms,
       .registry_path = path_}};
  reporter.start(loop);
  handler.on_tick = [&] {
    if (observed.load(std::memory_order_acquire)) loop.exit();
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(5s);  // Bound only; exits as soon as a sample is observed.

  ASSERT_TRUE(observed.load(std::memory_order_acquire)) << reporter.error();
  EXPECT_TRUE(extra_background.load(std::memory_order_relaxed));
  EXPECT_TRUE(selection_background.load(std::memory_order_relaxed));
}

#if defined(__linux__)
// The calling process's thread ids, from /proc/self/task.
std::vector<pid_t> TaskIds() {
  std::vector<pid_t> ids;
  DIR* dir = ::opendir("/proc/self/task");
  if (dir == nullptr) return ids;
  while (const dirent* entry = ::readdir(dir)) {
    if (entry->d_name[0] != '.')
      ids.push_back(
          static_cast<pid_t>(std::strtol(entry->d_name, nullptr, 10)));
  }
  ::closedir(dir);
  std::sort(ids.begin(), ids.end());
  return ids;
}

// process::ThreadIsBackground for the thread `tid` of this process, read from
// another thread: Linux keeps the policy and the nice value per thread.
bool TaskIsBackground(pid_t tid) {
  const int raw = ::sched_getscheduler(tid);
  if (raw < 0) return false;
  const int policy = raw & ~SCHED_RESET_ON_FORK;
  if (policy == SCHED_FIFO || policy == SCHED_RR) return false;
  errno = 0;
  const int nice = ::getpriority(PRIO_PROCESS, static_cast<id_t>(tid));
  return errno == 0 && nice >= process::kBackgroundNice;
}

// REQ-RT-10: the heartbeat thread a Reporter starts while its node constructs
// runs below every loop thread too. A node constructs on the thread that
// becomes its loop thread, which may already run SCHED_FIFO, and a thread
// inherits its creator's policy, so the heartbeat thread lowers itself before
// its first heartbeat. That thread runs no callback, so the test finds it by
// its thread id and reads its policy from outside once a heartbeat of its own
// reached the row.
TEST_F(Registry, ReporterConstructionHeartbeatRunsAsBackground) {
  // The outside reading agrees with ThreadIsBackground on a fresh thread,
  // which is not background until it lowers itself, so the check can fail.
  bool plain = true;
  bool plain_seen = true;
  bool lowered = false;
  bool lowered_seen = false;
  std::thread baseline{[&] {
    const auto self = static_cast<pid_t>(::syscall(SYS_gettid));
    plain = process::ThreadIsBackground();
    plain_seen = TaskIsBackground(self);
    process::ConfigureBackgroundThread();
    lowered = process::ThreadIsBackground();
    lowered_seen = TaskIsBackground(self);
  }};
  baseline.join();
  if (plain && kStartNice >= process::kBackgroundNice) {
    GTEST_SKIP() << "the process started at nice " << kStartNice
                 << ", already background: the heartbeat thread lowering "
                    "itself cannot be seen";
  }
  ASSERT_FALSE(plain)
      << "fresh std::thread already runs at background priority";
  ASSERT_FALSE(plain_seen);
  ASSERT_TRUE(lowered);
  ASSERT_TRUE(lowered_seen);

  event::RealtimeEventLoop<> loop;
  struct Handler {
    std::function<void()> on_tick;
    void OnTick(const event::Context&) { on_tick(); }
  } handler;
  auto timer = event::make_timer<&Handler::OnTick>(loop, "beat_tick", &handler);
  const std::vector<pid_t> before = TaskIds();
  // Constructed and never started: only the construction thread runs.
  Reporter reporter{{.name = "beat_probe", .registry_path = path_}};
  std::vector<pid_t> started;
  std::ranges::set_difference(TaskIds(), before, std::back_inserter(started));
  ASSERT_EQ(started.size(), 1u) << "expected one construction thread";

  RegistryReader reader{path_};
  const auto beat = [&] {
    const auto nodes = reader.nodes();
    return nodes.size() == 1 ? nodes.front().heartbeat_monotonic_ns : 0;
  };
  const std::int64_t first = beat();
  // Only the construction thread beats here, and every beat follows its first
  // statement, so a moved heartbeat means that statement has run.
  bool moved = false;
  handler.on_tick = [&] {
    if (beat() != first) {
      moved = true;
      loop.exit();
    }
  };
  timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
  loop.run_for(5s);  // Bound only; exits at the first heartbeat seen.

  ASSERT_TRUE(moved) << "the construction heartbeat never moved: "
                     << reporter.error();
  EXPECT_TRUE(TaskIsBackground(started.front()));
}
#endif

// REQ-RT-06, REQ-OPS-17: Reporter copies SourceCounters::last_exec_ns,
// max_exec_ns, and timer_overrun_count from a running loop into the registry.
TEST_F(Registry, ReporterPublishesExecNsAndTimerOverruns) {
  static thread_local event::MonotonicTime fake_now{};
  fake_now = event::MonotonicTime::from_nanos(1'000'000'000);

  event::RealtimeEventLoop<>::Options options;
  options.delivery = event::Delivery::BEFORE_TIMERS;
  options.now = [] { return fake_now; };
  event::RealtimeEventLoop<> loop{options};

  Reporter reporter{
      {.name = "exec_reporter", .period = 5ms, .registry_path = path_}};

  constexpr event::Duration kPeriod = 5ms;
  constexpr event::Duration kOverrunWork = 22ms;
  constexpr event::Duration kFastWork = 400us;
  int firings = 0;
  auto on_tick = [&](const event::Context&) {
    ++firings;
    if (firings == 1) {
      fake_now += kOverrunWork;  // 17 ms past next 5 ms deadline -> 3 overruns
      return;
    }
    // Wait for Reporter::run() to observe loop.running() and publish the
    // manifest before exiting, so its final sample captures both firings.
    while (!reporter.published()) {
      std::this_thread::yield();
    }
    fake_now += kFastWork;
    loop.exit();
  };
  const std::uint16_t id =
      loop.register_timer("exec_tick", event::make_thunk(&on_tick));
  const event::MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(id, origin, kPeriod);

  reporter.start(loop);
  loop.run_until(origin + 1s);
  reporter.stop();

  ASSERT_TRUE(reporter.published()) << reporter.error();
  const RegistryReader reader{path_};
  const auto nodes = reader.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  ASSERT_EQ(nodes.front().sources.size(), 1u);
  const SourceSnapshot& source = nodes.front().sources[0];
  EXPECT_EQ(source.events, 2u);
  EXPECT_EQ(source.last_exec_ns, kFastWork.count());
  EXPECT_EQ(source.max_exec_ns, kOverrunWork.count());
  EXPECT_EQ(source.timer_overrun_count, 3u);
}

}  // namespace
}  // namespace talos::introspect
