// The reporter's cases that wait on its thread in real time, kept out of
// registry_test's fast lane (docs/TESTING.md §2 "one target, one lane"): the
// construction heartbeat, the refresh cadence and stop() are the reporting
// thread's own, on the host's clock, under a running RealtimeEventLoop.

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/events/realtime_event_loop.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/introspection/registry_test_support.h"
#include "talOS/introspection/reporter.h"

namespace talos::introspect {
namespace {

using namespace std::chrono_literals;

using registry_test::kCountSchema;
using registry_test::Registry;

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

}  // namespace
}  // namespace talos::introspect
