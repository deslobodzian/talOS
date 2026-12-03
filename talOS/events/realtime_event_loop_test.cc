#include "talOS/events/realtime_event_loop.h"

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/ipc/publisher.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using testing::TestRobot;
using testing::Topics;

// macOS caps shared-memory object names at 31 characters, so these stay short.
// The pid keeps concurrent test runs from colliding on the same objects.
Topics realtime_topics() {
  const std::string pid = std::to_string(::getpid());
  return Topics{"/ts_" + pid, "/tp_" + pid, "/tc_" + pid};
}

std::string temp_path(std::string_view name) {
  return ::testing::TempDir() + "/talos_rt_" + std::string{name} + "_" +
         std::to_string(::getpid()) + ".tlog";
}

using RecordingLoop = RealtimeEventLoop<log::LogWriter>;

// How long a wait for an event, or a run that ends on one, may take before the
// test fails: it only bounds a hang (docs/TESTING.md §6.3), and is far below
// the 30 s backstop of on_publish(), so no delivery can wait for that.
constexpr auto kHangBound = 10s;

std::uint16_t register_sensor_watcher(RealtimeEventLoop<>& loop,
                                      const std::string& topic,
                                      Thunk callback = Thunk{}) {
  return loop.register_watcher(topic, sizeof(EventsTest::SensorMessage),
                               alignof(EventsTest::SensorMessage),
                               talos::schema::Of<EventsTest::SensorMessage>(),
                               callback);
}

// A loop that sleeps until a publication on a prompt watcher wakes it. The
// backstop is far beyond every test's bound, so a delivery that waited for
// it fails the test instead of passing late.
RealtimeEventLoop<>::Options on_publish() {
  RealtimeEventLoop<>::Options options;
  options.delivery = Delivery::ON_PUBLISH;
  options.wake_backstop = 30s;
  return options;
}

// The writer end of a sensor topic, for tests that publish from outside the
// loop. It claims the topic when constructed, so the wake a writer taking
// over a topic sends its readers happens then, not at a publication a test
// times.
class SensorWriter {
 public:
  explicit SensorWriter(const std::string& topic)
      : queue_{topic,
               sizeof(EventsTest::SensorMessage),
               alignof(EventsTest::SensorMessage),
               talos::schema::Of<EventsTest::SensorMessage>(),
               MAX_SLOTS,
               RTMSOptions{.publisher = true}} {}
  bool publish(int value) {
    const EventsTest::SensorMessage message{value, 0.0F, 0.0F};
    return queue_.write(std::span<const std::byte>{
               reinterpret_cast<const std::byte*>(&message),
               sizeof(message)}) == WriteResult::SUCCESS;
  }

 private:
  RTMSQueue queue_;
};

// Spins (yielding) until `ready`, for at most kHangBound; false on giving up,
// so a loop that never gets there fails its test instead of hanging it.
template <typename Ready>
bool await(Ready ready) {
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  while (!ready()) {
    if (std::chrono::steady_clock::now() > give_up) return false;
    std::this_thread::yield();
  }
  return true;
}

// A periodic timer fires on its period's grid from its first deadline: each
// firing carries the deadline it serves and how many periods it covers, so
// the next one's deadline is exactly that many periods later, however late a
// loaded host ran it.
// REQ-RT-03
TEST(RealtimeEventLoop, PeriodicTimerRunsAtRate) {
  constexpr Duration kPeriod = 1ms;
  constexpr std::size_t kFirings = 50;
  RealtimeEventLoop<> loop;
  std::vector<Context> ticks;
  auto handler = [&](const Context& context) {
    ticks.push_back(context);
    if (ticks.size() == kFirings) loop.exit();
  };

  const std::uint16_t id = loop.register_timer("tick", make_thunk(&handler));
  Timer<RealtimeEventLoop<>> timer{&loop, id};
  const MonotonicTime first = Poller::now() + kPeriod;
  timer.setup_periodic(first, kPeriod);

  loop.run_for(kHangBound);  // Bound only; exits after kFirings.

  ASSERT_EQ(ticks.size(), kFirings);
  EXPECT_GE(ticks[0].event_time, first);  // counted from the run's start
  std::uint64_t missed = 0;
  for (std::size_t i = 0; i < ticks.size(); ++i) {
    SCOPED_TRACE("firing " + std::to_string(i));
    ASSERT_GE(ticks[i].sequence, 1u);
    EXPECT_GE(ticks[i].now, ticks[i].event_time);
    missed += ticks[i].sequence - 1;
    if (i + 1 < ticks.size()) {
      EXPECT_EQ(ticks[i + 1].event_time,
                ticks[i].event_time +
                    kPeriod * static_cast<std::int64_t>(ticks[i].sequence));
    }
  }
  EXPECT_EQ(loop.source_counters()[id].dropped.load(), missed);
}

// REQ-RT-03
TEST(RealtimeEventLoop, ResamplesClockAfterEachDueTimerCallback) {
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);
  MonotonicTime first_context_now{};
  MonotonicTime first_loop_now_before{};
  MonotonicTime first_loop_now_after{};
  MonotonicTime first_finished{};
  MonotonicTime second_observed{};
  MonotonicTime second_loop_now{};
  auto first = [&](const Context& context) {
    first_context_now = context.now;
    first_loop_now_before = loop.monotonic_now();
    std::this_thread::sleep_for(10ms);
    first_finished = Poller::now();
    first_loop_now_after = loop.monotonic_now();
  };
  auto second = [&](const Context& context) {
    second_observed = context.now;
    second_loop_now = loop.monotonic_now();
    loop.exit();
  };
  const auto first_id = loop.register_timer("first", make_thunk(&first));
  const auto second_id = loop.register_timer("second", make_thunk(&second));
  const auto deadline = loop.monotonic_now();
  loop.arm_timer(first_id, deadline, {});
  loop.arm_timer(second_id, deadline, {});
  loop.run_for(kHangBound);  // Bound only; the second timer exits.
  EXPECT_EQ(first_loop_now_before, first_context_now);
  EXPECT_GT(first_finished, first_context_now);
  EXPECT_EQ(first_loop_now_after, first_context_now)
      << "monotonic_now() moved while a callback ran";
  EXPECT_GT(first_finished, deadline);
  EXPECT_GE(second_observed, first_finished);
  EXPECT_EQ(second_loop_now, second_observed);
}

// Each message dispatch in a single drain freezes monotonic_now() for its own
// callback and resamples context.now before the next message runs.
// REQ-RT-03
TEST(RealtimeEventLoop, ResamplesClockBetweenMessagesInOneDrain) {
  const std::string topic = "/tmsgclk_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);

  MonotonicTime first_now{};
  MonotonicTime first_loop_before{};
  MonotonicTime first_wall_after{};
  MonotonicTime first_loop_after{};
  MonotonicTime second_now{};
  MonotonicTime second_loop_now{};
  int count = 0;
  auto on_message = [&](const Context& context) {
    if (count++ == 0) {
      first_now = context.now;
      first_loop_before = loop.monotonic_now();
      const MonotonicTime until = Poller::now() + 2ms;
      while (Poller::now() < until) {
      }
      first_wall_after = Poller::now();
      first_loop_after = loop.monotonic_now();
      return;
    }
    second_now = context.now;
    second_loop_now = loop.monotonic_now();
    loop.exit();
  };
  register_sensor_watcher(loop, topic, make_thunk(&on_message));
  const auto timer = loop.register_timer("tick", Thunk{});
  loop.arm_timer(timer, loop.monotonic_now(), Duration::zero());

  SensorWriter writer{topic};
  ASSERT_TRUE(writer.publish(1));
  ASSERT_TRUE(writer.publish(2));

  loop.run_for(kHangBound);  // Bound only; second message exits.

  ASSERT_EQ(count, 2);
  EXPECT_EQ(loop.activity().drains, 1u);
  EXPECT_EQ(first_loop_before, first_now);
  EXPECT_GT(first_wall_after, first_now);
  EXPECT_EQ(first_loop_after, first_now)
      << "monotonic_now() moved while a message callback ran";
  EXPECT_GE(second_now, first_wall_after);
  EXPECT_EQ(second_loop_now, second_now);
}

// A timer following a slow pre-timer message callback must sample a fresh
// context.now after the message callback finished, never reusing the timestamp
// taken before drain_messages() ran.
// REQ-RT-03
TEST(RealtimeEventLoop, ResamplesClockBetweenPreTimerMessageAndTimer) {
  const std::string topic = "/tmtclk_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);

  MonotonicTime message_now{};
  MonotonicTime message_finished{};
  MonotonicTime timer_now{};
  MonotonicTime timer_loop_now{};
  int messages = 0;
  int timers = 0;

  auto on_message = [&](const Context& context) {
    ++messages;
    message_now = context.now;
    const MonotonicTime until = Poller::now() + 2ms;
    while (Poller::now() < until) {
    }
    message_finished = Poller::now();
  };
  auto on_timer = [&](const Context& context) {
    ++timers;
    timer_now = context.now;
    timer_loop_now = loop.monotonic_now();
    loop.exit();
  };

  register_sensor_watcher(loop, topic, make_thunk(&on_message));
  const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
  loop.arm_timer(timer_id, loop.monotonic_now(), Duration::zero());

  SensorWriter writer{topic};
  ASSERT_TRUE(writer.publish(1));

  loop.run_for(kHangBound);  // Bound only; on_timer exits.

  ASSERT_EQ(messages, 1);
  ASSERT_EQ(timers, 1);
  EXPECT_GT(message_finished, message_now);
  EXPECT_GE(timer_now, message_finished)
      << "timer reused stale pre-drain timestamp instead of resampling";
  EXPECT_EQ(timer_loop_now, timer_now);
}

// A node builds its loop, then spends a while in setup (config, imports,
// devices) before run(). Its schedule counts from the run's start, so the
// worst lateness the loop reports is the run's own, not that setup.
TEST(RealtimeEventLoop, SetupBeforeTheRunIsNotReportedAsLateness) {
  RealtimeEventLoop<> loop;
  std::vector<Context> ticks;
  auto handler = [&](const Context& context) {
    ticks.push_back(context);
    if (ticks.size() == 3) loop.exit();
  };
  const auto id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, loop.monotonic_now() + 5ms, 5ms);
  std::this_thread::sleep_for(100ms);
  const MonotonicTime run_start = Poller::now();
  loop.run_for(kHangBound);  // Bound only; exits after three ticks.
  const Duration ran = Poller::now() - run_start;
  ASSERT_EQ(ticks.size(), 3u);
  EXPECT_GE(ticks.front().event_time, run_start + 5ms);
  EXPECT_LT(loop.source_counters()[id].max_latency_ns.load(), ran.count());
}

// A tick that overruns its period coalesces the periods it missed into one
// late dispatch; the timer's live `dropped` counts them, so the registry
// shows an overrunning control loop while its dispatch count still moves.
// REQ-RT-03
TEST(RealtimeEventLoop, OverrunPeriodsCountAsTheTimersDrops) {
  constexpr Duration kPeriod = 5ms;
  RealtimeEventLoop<> loop;
  std::vector<Context> ticks;
  auto handler = [&](const Context& context) {
    ticks.push_back(context);
    if (ticks.size() == 1) std::this_thread::sleep_for(22ms);
    if (ticks.size() == 3) loop.exit();
  };
  const auto id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, loop.monotonic_now() + kPeriod, kPeriod);
  loop.run_for(kHangBound);  // Bound only; exits after three ticks.
  ASSERT_EQ(ticks.size(), 3u);
  std::uint64_t missed = 0;
  for (const Context& tick : ticks) missed += tick.sequence - 1;
  EXPECT_GE(missed, 3u);  // 22 ms of a 5 ms period, at least
  EXPECT_EQ(loop.source_counters()[id].dropped.load(), missed);
  // Coalesced onto the original 5 ms phase grid rather than bursting or
  // drifting.
  EXPECT_EQ(ticks[1].event_time,
            ticks[0].event_time +
                kPeriod * static_cast<std::int64_t>(ticks[0].sequence));
  EXPECT_EQ(ticks[2].event_time,
            ticks[1].event_time +
                kPeriod * static_cast<std::int64_t>(ticks[1].sequence));
  EXPECT_EQ(
      (ticks[2].event_time - ticks[0].event_time).count() % kPeriod.count(), 0);
}

// REQ-RT-02
TEST(RealtimeEventLoop, LatestBacklogDispatchesNewestWithPublicationAge) {
  const std::string topic = "/latest_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);
  std::vector<Context> observed;
  auto on_message = [&](const Context& context) {
    observed.push_back(context);
  };
  const auto watcher =
      loop.register_watcher(topic, sizeof(EventsTest::SensorMessage),
                            alignof(EventsTest::SensorMessage),
                            talos::schema::Of<EventsTest::SensorMessage>(),
                            make_thunk(&on_message), true);
  RTMSQueue publisher{topic, sizeof(EventsTest::SensorMessage),
                      alignof(EventsTest::SensorMessage),
                      talos::schema::Of<EventsTest::SensorMessage>()};
  const auto published = Poller::now() - 100ms;
  for (int i = 0; i < 130; ++i) {
    const EventsTest::SensorMessage message{i, 0.0F, 0.0F};
    ASSERT_EQ(
        publisher.write(
            std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&message), sizeof(message)},
            published.nanos()),
        WriteResult::SUCCESS);
  }
  auto stop = [&](const Context&) { loop.exit(); };
  const auto timer = loop.register_timer("stop", make_thunk(&stop));
  loop.arm_timer(timer, loop.monotonic_now(), {});
  loop.run_for(kHangBound);  // Bound only; the stop timer exits.
  ASSERT_EQ(observed.size(), 1u);
  EXPECT_EQ(observed.front().sequence, 129u);
  EXPECT_EQ(observed.front().dropped, 129u);
  EXPECT_EQ(observed.front().publish_time, published);
  EXPECT_GE(observed.front().now - observed.front().publish_time, 100ms);
  EXPECT_EQ(loop.source_counters()[watcher].dropped.load(), 129u);
}

// REQ-SAFE-08: both sequence and latest-only watchers on RealtimeEventLoop
// populate Context::publish_time from each RTMS slot's publish_time_ns rather
// than drain time (Context::now) or tick deadline (Context::event_time), under
// both BEFORE_TIMERS and ON_PUBLISH delivery.
TEST(RealtimeEventLoop,
     SequenceAndLatestWatchersPreserveSlotPublishTimeOverDrainTime) {
  const std::string pid = std::to_string(::getpid());
  int index = 0;
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    const std::string suffix = std::to_string(index++);
    const std::string latest_topic = "/ts08l_" + pid + "_" + suffix;
    const std::string seq_topic = "/ts08s_" + pid + "_" + suffix;

    RealtimeEventLoop<> loop{on_publish()};
    loop.set_delivery(delivery);

    std::vector<Context> latest_contexts;
    std::vector<std::int32_t> latest_values;
    auto on_latest = [&](const Context& context,
                         std::span<const std::byte> bytes) {
      ASSERT_EQ(bytes.size(), sizeof(EventsTest::SensorMessage));
      EventsTest::SensorMessage msg{};
      std::memcpy(&msg, bytes.data(), sizeof(msg));
      latest_contexts.push_back(context);
      latest_values.push_back(msg.sensor_id());
    };
    loop.register_watcher(latest_topic, sizeof(EventsTest::SensorMessage),
                          alignof(EventsTest::SensorMessage),
                          talos::schema::Of<EventsTest::SensorMessage>(),
                          make_thunk(&on_latest), /*latest_only=*/true);

    std::vector<Context> seq_contexts;
    std::vector<std::int32_t> seq_values;
    auto on_seq = [&](const Context& context,
                      std::span<const std::byte> bytes) {
      ASSERT_EQ(bytes.size(), sizeof(EventsTest::SensorMessage));
      EventsTest::SensorMessage msg{};
      std::memcpy(&msg, bytes.data(), sizeof(msg));
      seq_contexts.push_back(context);
      seq_values.push_back(msg.sensor_id());
      if (delivery == Delivery::ON_PUBLISH && seq_contexts.size() == 2u) {
        loop.exit();
      }
    };
    const auto seq_id =
        register_sensor_watcher(loop, seq_topic, make_thunk(&on_seq));
    auto stop = [&](const Context&) { loop.exit(); };
    if (delivery == Delivery::ON_PUBLISH) {
      loop.set_prompt(seq_id);
    } else {
      const auto timer = loop.register_timer("stop", make_thunk(&stop));
      loop.arm_timer(timer, loop.monotonic_now(), Duration::zero());
    }

    RTMSQueue latest_pub{latest_topic,
                         sizeof(EventsTest::SensorMessage),
                         alignof(EventsTest::SensorMessage),
                         talos::schema::Of<EventsTest::SensorMessage>(),
                         MAX_SLOTS,
                         RTMSOptions{.publisher = true}};
    RTMSQueue seq_pub{seq_topic,
                      sizeof(EventsTest::SensorMessage),
                      alignof(EventsTest::SensorMessage),
                      talos::schema::Of<EventsTest::SensorMessage>(),
                      MAX_SLOTS,
                      RTMSOptions{.publisher = true}};

    const MonotonicTime t0 = Poller::now();
    const MonotonicTime older_pub = t0 - 500ms;
    const MonotonicTime newer_pub = t0 - 200ms;
    const auto write_at = [](RTMSQueue& queue, std::int32_t id,
                             MonotonicTime at) {
      const EventsTest::SensorMessage msg{id, 0.0F, 0.0F};
      return queue.write(
          std::as_bytes(std::span<const EventsTest::SensorMessage, 1>{&msg, 1}),
          at.nanos());
    };
    ASSERT_EQ(write_at(latest_pub, 1, older_pub), WriteResult::SUCCESS);
    ASSERT_EQ(write_at(latest_pub, 2, newer_pub), WriteResult::SUCCESS);
    ASSERT_EQ(write_at(seq_pub, 10, older_pub), WriteResult::SUCCESS);
    ASSERT_EQ(write_at(seq_pub, 11, newer_pub), WriteResult::SUCCESS);

    loop.run_for(kHangBound);  // Bound only; exits once drained.

    ASSERT_EQ(latest_contexts.size(), 1u);
    EXPECT_EQ(latest_values[0], 2);
    EXPECT_EQ(latest_contexts[0].publish_time, newer_pub);
    EXPECT_GE(latest_contexts[0].now - latest_contexts[0].publish_time, 200ms);
    if (delivery == Delivery::BEFORE_TIMERS) {
      EXPECT_GT(latest_contexts[0].event_time, latest_contexts[0].publish_time);
    }

    ASSERT_EQ(seq_contexts.size(), 2u);
    EXPECT_EQ(seq_values, (std::vector<std::int32_t>{10, 11}));
    EXPECT_EQ(seq_contexts[0].publish_time, older_pub);
    EXPECT_EQ(seq_contexts[1].publish_time, newer_pub);
    EXPECT_GE(seq_contexts[0].now - seq_contexts[0].publish_time, 500ms);
    EXPECT_GE(seq_contexts[1].now - seq_contexts[1].publish_time, 200ms);
    if (delivery == Delivery::BEFORE_TIMERS) {
      EXPECT_GT(seq_contexts[0].event_time, seq_contexts[0].publish_time);
      EXPECT_GT(seq_contexts[1].event_time, seq_contexts[1].publish_time);
    }
  }
}

// A publisher overwrites the oldest slot when a sequence watcher stalls past
// the ring's capacity, so every publish succeeds and the lapped watcher
// receives the retained tail in strict sequence order with the exact loss
// reported in both Context::dropped and SourceCounters::dropped.
// REQ-RT-12
TEST(RealtimeEventLoop,
     SequenceWatcherReportsExactLossWhenLappedByRingOverflow) {
  constexpr std::size_t kSlots = 16;
  constexpr std::uint64_t kExtra = 10;
  constexpr std::uint64_t kPublished = kSlots + kExtra;
  // Under OVERWRITE_OLDEST, the ring retains the newest `kSlots - 1` messages
  // because slot `writer_position & (kSlots - 1)` is reserved for the writer's
  // next overwrite.
  constexpr std::uint64_t kRetained = kSlots - 1;
  constexpr std::uint64_t kExpectedDropped = kPublished - kRetained;

  const std::string topic = "/seqlap_" + std::to_string(::getpid());

  RealtimeEventLoop<>::Options options;
  options.slots = kSlots;
  options.delivery = Delivery::BEFORE_TIMERS;

  RealtimeEventLoop<> watcher_loop{options};
  struct Delivered {
    Context context;
    std::int32_t sensor_id;
  };
  std::vector<Delivered> delivered;
  auto on_message = [&](const Context& context,
                        std::span<const std::byte> bytes) {
    ASSERT_EQ(bytes.size(), sizeof(EventsTest::SensorMessage));
    EventsTest::SensorMessage message{};
    std::memcpy(&message, bytes.data(), sizeof(message));
    delivered.push_back({context, message.sensor_id()});
  };
  const auto watcher = watcher_loop.register_watcher(
      topic, sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_message),
      /*latest_only=*/false);
  auto stop_watcher = [&](const Context&) { watcher_loop.exit(); };
  const auto stop_watcher_timer =
      watcher_loop.register_timer("stop", make_thunk(&stop_watcher));
  watcher_loop.arm_timer(stop_watcher_timer, watcher_loop.monotonic_now(), {});

  // Publish more messages than the ring holds through RealtimeEventLoop's
  // OVERWRITE_OLDEST sender while watcher_loop is stalled (not yet running).
  RealtimeEventLoop<> publisher_loop{options};
  const auto sender = publisher_loop.register_sender(
      topic, sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>());
  auto publish_all = [&](const Context&) {
    for (std::uint64_t i = 0; i < kPublished; ++i) {
      const EventsTest::SensorMessage message{static_cast<std::int32_t>(i),
                                              0.0F, 0.0F};
      EXPECT_TRUE(publisher_loop.send_message(
          sender, std::as_bytes(std::span<const EventsTest::SensorMessage, 1>{
                      &message, 1})))
          << "publish " << i << " was refused";
    }
    publisher_loop.exit();
  };
  const auto publish_timer =
      publisher_loop.register_timer("publish", make_thunk(&publish_all));
  publisher_loop.arm_timer(publish_timer, publisher_loop.monotonic_now(), {});
  publisher_loop.run_for(kHangBound);  // Bound only; publish_all exits.
  ASSERT_EQ(publisher_loop.source_counters()[sender].events.load(), kPublished);
  ASSERT_EQ(publisher_loop.source_counters()[sender].dropped.load(), 0u);

  // Now drain the stalled watcher.
  watcher_loop.run_for(kHangBound);  // Bound only; stop_watcher exits.

  ASSERT_EQ(delivered.size(), static_cast<std::size_t>(kRetained));
  for (std::size_t i = 0; i < delivered.size(); ++i) {
    SCOPED_TRACE(i);
    const std::uint64_t expected_sequence = kExpectedDropped + i;
    EXPECT_EQ(delivered[i].context.sequence, expected_sequence);
    EXPECT_EQ(delivered[i].sensor_id,
              static_cast<std::int32_t>(expected_sequence));
    EXPECT_EQ(delivered[i].context.dropped, i == 0 ? kExpectedDropped : 0u);
  }
  EXPECT_EQ(watcher_loop.source_counters()[watcher].events.load(), kRetained);
  EXPECT_EQ(watcher_loop.source_counters()[watcher].dropped.load(),
            kExpectedDropped);
  EXPECT_EQ(watcher_loop.source_counters()[watcher].sequence.load(),
            kPublished - 1);
}

// Under POLL the loop sleeps between poll ticks; under ON_PUBLISH it sleeps
// with its prompt watcher armed, on a topic nobody publishes.
TEST(RealtimeEventLoop, ExitFromAnotherThreadReturnsPromptly) {
  for (const auto delivery : {Delivery::POLL, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    RealtimeEventLoop<> loop{on_publish()};
    loop.set_delivery(delivery);
    loop.set_prompt(register_sensor_watcher(
        loop, "/texit_" + std::to_string(::getpid()) + "_" +
                  std::to_string(static_cast<int>(delivery))));

    std::atomic<bool> started{false};
    auto handler = [&started](const Context&) { started.store(true); };

    const std::uint16_t id = loop.register_timer("tick", make_thunk(&handler));
    Timer<RealtimeEventLoop<>> timer{&loop, id};
    timer.setup_periodic(Poller::now() + 1ms, 50ms);

    std::thread stopper{[&loop, &started] {
      while (!started.load()) {
        std::this_thread::yield();
      }
      loop.exit();
    }};

    const MonotonicTime start = Poller::now();
    loop.run_for(10s);
    const Duration elapsed = Poller::now() - start;

    stopper.join();

    EXPECT_LT(elapsed, Duration{std::chrono::seconds{5}});
  }
}

// What talOS/node stops a node with, so that no thread has to poll for a
// stop: a watched fd turning readable ends the loop's wait, and its handler
// runs on the loop thread, whether the byte was there before the run or
// arrives while the loop runs, under each delivery an idle node can run
// with. The loop has no timer and a 30 s backstop, so nothing but the fd
// ends its one wait before the run's 20 s end; and the fd is no publication,
// so nothing drains.
// REQ-OPS-06
// REQ-RT-21
TEST(RealtimeEventLoop, AWatchedFdEndsTheWaitOnTheLoopThread) {
  int index = 0;
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    for (const bool before_run : {true, false}) {
      SCOPED_TRACE(
          ::testing::Message()
          << "delivery " << static_cast<int>(delivery)
          << (before_run ? ", byte before the run" : ", byte while it runs"));
      int fds[2];
      ASSERT_EQ(::pipe(fds), 0);
      RealtimeEventLoop<> loop{on_publish()};
      loop.set_delivery(delivery);
      if (delivery == Delivery::ON_PUBLISH) {
        loop.set_prompt(
            register_sensor_watcher(loop, "/tfd_" + std::to_string(::getpid()) +
                                              "_" + std::to_string(index++)));
      }
      int calls = 0;
      std::thread::id ran_on;
      loop.watch_fd(fds[0], [&] {
        ++calls;
        ran_on = std::this_thread::get_id();
        loop.exit();
      });
      const char byte = 1;
      if (before_run) {
        ASSERT_EQ(::write(fds[1], &byte, 1), 1);
      }
      std::thread writer{[&] {
        if (before_run) return;
        if (await([&] { return loop.running(); })) {
          EXPECT_EQ(::write(fds[1], &byte, 1), 1);
        }
      }};

      const MonotonicTime start = Poller::now();
      loop.run_for(20s);  // Bound only; the handler exits.
      const Duration elapsed = Poller::now() - start;
      writer.join();
      ::close(fds[0]);
      ::close(fds[1]);

      EXPECT_EQ(calls, 1);
      EXPECT_EQ(ran_on, std::this_thread::get_id());
      EXPECT_LT(elapsed, Duration{10s}) << "the wait ended at the run's end";
      EXPECT_EQ(loop.activity().wakeups, 1u);
      EXPECT_EQ(loop.activity().drains, 0u);
    }
  }
}

// A loop behind its timers never waits, so a stop it learned of only in a
// wait would never land: a node whose update() overran its period would run
// on until the launcher's SIGKILL. With a stop flag the run ends after the
// dispatch during which the stop came (here the handler requests it, as a
// signal landing mid-handler does), for a 1 ms timer whose handler takes
// 2 ms, and for a burst of callback messages delivered by woken drains back
// to back. Each handler exits at its 100th call, so a loop that ignored the
// flag fails instead of hanging.
// REQ-OPS-06
TEST(RealtimeEventLoop, AStopFlagEndsTheRunAfterTheCurrentDispatch) {
  constexpr int kStopAt = 3;
  constexpr int kGiveUpAt = 100;
  {
    SCOPED_TRACE("overrunning timer");
    std::atomic<bool> stop{false};
    RealtimeEventLoop<>::Options options;
    options.stop = &stop;
    RealtimeEventLoop<> loop{options};
    loop.set_delivery(Delivery::BEFORE_TIMERS);
    int calls = 0;
    auto handler = [&](const Context&) {
      const MonotonicTime until = Poller::now() + 2ms;
      while (Poller::now() < until) {
      }
      if (++calls == kStopAt) stop.store(true);
      if (calls == kGiveUpAt) loop.exit();
    };
    const std::uint16_t id = loop.register_timer("tick", make_thunk(&handler));
    Timer<RealtimeEventLoop<>> timer{&loop, id};
    timer.setup_periodic(Poller::now(), 1ms);
    loop.run_for(20s);  // Bound only.
    EXPECT_EQ(calls, kStopAt);
    // At most the wait for the first deadline: never one once behind.
    EXPECT_LE(loop.activity().wakeups, 1u);
  }
  {
    SCOPED_TRACE("message burst");
    constexpr int kBurst = 200;  // over max_messages_per_tick, under the ring
    const std::string topic = "/tstop_" + std::to_string(::getpid());
    std::atomic<bool> stop{false};
    RealtimeEventLoop<>::Options options = on_publish();
    options.stop = &stop;
    RealtimeEventLoop<> loop{options};
    int calls = 0;
    auto on_message = [&](const Context&) {
      if (++calls == kStopAt) stop.store(true);
      if (calls == kGiveUpAt) loop.exit();
    };
    loop.set_prompt(
        register_sensor_watcher(loop, topic, make_thunk(&on_message)));
    SensorWriter writer{topic};
    for (int i = 0; i < kBurst; ++i) ASSERT_TRUE(writer.publish(i));
    loop.run_for(20s);  // Bound only.
    EXPECT_EQ(calls, kStopAt);
  }
}

// REQ-RT-04
TEST(RealtimeEventLoop, RejectsTimerChangesFromAnotherThread) {
  RealtimeEventLoop<> loop;
  std::atomic<bool> started{false};
  auto handler = [&](const Context&) { started.store(true); };
  const auto id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, loop.monotonic_now() + 1ms, 1ms);
  std::thread other{[&] {
    EXPECT_TRUE(await([&] { return started.load(); }))
        << "the timer never fired";
    EXPECT_THROW(loop.arm_timer(id, Poller::now(), 1ms), std::logic_error);
    EXPECT_THROW(loop.disarm_timer(id), std::logic_error);
    loop.exit();
  }};
  loop.run_for(kHangBound);  // Bound only; the other thread exits.
  other.join();
}

// A watcher of a topic whose 32 reader slots are held fails registration
// with an error naming the topic and the limit, and registers once one is
// released.
// REQ-CONTRACT-36
TEST(RealtimeEventLoop, ReaderExhaustionFailsRegistrationAndAllowsRetry) {
  // Written out, not MAX_READERS, so that a smaller table fails here.
  constexpr std::size_t kRequiredReaders = 32;
  const std::string topic = "/full_" + std::to_string(::getpid());
  RTMSQueue keeper{topic, sizeof(EventsTest::SensorMessage),
                   alignof(EventsTest::SensorMessage),
                   talos::schema::Of<EventsTest::SensorMessage>(), MAX_SLOTS};
  std::vector<std::size_t> readers;
  for (std::size_t i = 0; i < kRequiredReaders; ++i) {
    auto reader = keeper.register_reader();
    ASSERT_TRUE(reader) << "slot " << i;
    readers.push_back(reader.value_or(std::size_t{0}));
  }
  {
    RealtimeEventLoop<> loop;
    try {
      register_sensor_watcher(loop, topic);
      ADD_FAILURE() << "a 33rd reader registered";
    } catch (const RegistrationError& error) {
      std::string message = error.what();
      const auto at = message.find(topic);
      ASSERT_NE(at, std::string::npos) << message;
      message.erase(at, topic.size());
      EXPECT_NE(message.find(std::to_string(kRequiredReaders)),
                std::string::npos)
          << message;
    }
    EXPECT_TRUE(loop.manifest().empty());
    keeper.release_reader(readers.back());
    readers.pop_back();
    EXPECT_EQ(register_sensor_watcher(loop, topic), 0);
  }
  const auto recycled = keeper.register_reader();
  ASSERT_TRUE(recycled);
  keeper.release_reader(recycled.value_or(std::size_t{0}));
  for (auto reader : readers) keeper.release_reader(reader);
}

// Another process can free a watcher's reader slot, having judged this one
// dead. The subscription must claim a slot again rather than go quiet, and
// count the failed read and what was published while it had no slot.
TEST(RealtimeEventLoop, AWatcherWhoseSlotIsFreedClaimsOneAgain) {
  const std::string topic = "/freed_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);
  std::vector<Context> delivered;
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
  };
  const auto watcher = loop.register_watcher(
      topic, sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_message));
  RTMSQueue publisher{topic, sizeof(EventsTest::SensorMessage),
                      alignof(EventsTest::SensorMessage),
                      talos::schema::Of<EventsTest::SensorMessage>()};
  SharedMemoryPtr mapping{topic, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  const auto publish = [&publisher](int value) {
    const EventsTest::SensorMessage message{value, 0.0F, 0.0F};
    return publisher.write(std::span<const std::byte>{
               reinterpret_cast<const std::byte*>(&message),
               sizeof(message)}) == WriteResult::SUCCESS;
  };
  ASSERT_TRUE(publish(0));
  // Each timer runs after the drain that precedes it.
  auto free_slot = [&](const Context&) {
    for (auto& reader : header->readers) reader.state.store(0);
    EXPECT_TRUE(publish(1));
    EXPECT_TRUE(publish(2));
  };
  auto publish_more = [&](const Context&) { EXPECT_TRUE(publish(3)); };
  auto stop = [&](const Context&) { loop.exit(); };
  const auto first = loop.register_timer("free", make_thunk(&free_slot));
  const auto second = loop.register_timer("more", make_thunk(&publish_more));
  const auto third = loop.register_timer("stop", make_thunk(&stop));
  const auto origin = loop.monotonic_now();
  loop.arm_timer(first, origin, {});
  loop.arm_timer(second, origin + 1ms, {});
  loop.arm_timer(third, origin + 2ms, {});
  loop.run_for(kHangBound);  // Bound only; the stop timer exits.
  ASSERT_EQ(delivered.size(), 2u);
  EXPECT_EQ(delivered[0].sequence, 0u);
  EXPECT_EQ(delivered[0].dropped, 0u);
  EXPECT_EQ(delivered[1].sequence, 3u);
  EXPECT_EQ(delivered[1].dropped, 2u);  // 1 and 2, published without a slot
  // That failed read, plus the two messages it never saw.
  EXPECT_EQ(loop.source_counters()[watcher].dropped.load(), 3u);
}

std::vector<char> read_file(const std::string& path) {
  std::ifstream file{path, std::ios::binary};
  return std::vector<char>{std::istreambuf_iterator<char>{file},
                           std::istreambuf_iterator<char>{}};
}

// The point of the whole design: the realtime run is full of jitter, dropped
// messages and scheduling noise, and replaying its log still reproduces every
// output exactly, whichever way the run delivered its messages. Recording the
// replay gives the same log again, byte for byte: a drain is recorded only as
// the messages it dispatched, whether a poll tick, a timer or a publication
// woke the loop, so replay needs nothing more.
void ExpectRealtimeRunReplays(Delivery delivery) {
  const Topics topics = realtime_topics();
  const std::string path = temp_path("run");
  const std::string replayed_path = temp_path("rerun");

  std::vector<float> recorded;
  std::uint64_t sensor_count = 0;
  std::uint64_t dropped = 0;

  {
    RecordingLoop loop{log::LogWriter{path, "realtime_robot"}};
    loop.set_delivery(delivery);
    TestRobot<RecordingLoop> robot{loop, topics, 3.0F};
    // Both watchers, so that under ON_PUBLISH each publication wakes the
    // loop; the other policies ignore it.
    for (const Registration& source : loop.manifest()) {
      if (source.kind == SourceKind::WATCHER) loop.set_prompt(source.id);
    }

    // Derived from the loop's clock, not the OS clock, which is what lets the
    // replay below set up identically without being handed this number.
    robot.control_timer().setup_periodic(loop.monotonic_now() + 1ms, 2ms);

    std::atomic<bool> stop{false};

    // Publish at a deliberately uneven rate so the loop sees bursts, gaps and
    // varying latency. None of that may leak into the replayed result.
    std::thread publisher{[&topics, &stop] {
      ipc::Publisher<EventsTest::SensorMessage> sensor{topics.sensor};
      ipc::Publisher<EventsTest::SetpointMessage> setpoint{topics.setpoint};

      std::mt19937 generator{1234};
      std::uniform_int_distribution<int> jitter{0, 900};

      for (int i = 0; !stop.load(); ++i) {
        sensor.write(
            EventsTest::SensorMessage{i, static_cast<float>(i % 50) * 0.1F,
                                      static_cast<float>(i % 7) * 0.01F});

        if (i % 5 == 0) {
          setpoint.write(
              EventsTest::SetpointMessage{i, static_cast<float>(i % 20)});
        }

        std::this_thread::sleep_for(
            std::chrono::microseconds{jitter(generator)});
      }
    }};

    loop.run_for(400ms);
    stop.store(true);
    publisher.join();

    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();

    recorded = robot.efforts();
    sensor_count = robot.sensor_count();
    dropped = robot.dropped_sensors();
  }

  ASSERT_FALSE(recorded.empty());
  EXPECT_GT(sensor_count, 0u);

  {
    log::LogReader reader{path};
    using Replay = ReplayEventLoop<log::LogWriter>;
    Replay replay{reader, log::LogWriter{replayed_path, "realtime_robot"}};
    TestRobot<Replay> replayed_robot{replay, topics, 3.0F};

    // The identical setup line, with no knowledge of the recording run: the
    // replay loop's clock already reads the recorded origin.
    replayed_robot.control_timer().setup_periodic(replay.monotonic_now() + 1ms,
                                                  2ms);

    replay.run();

    EXPECT_FALSE(replay.diverged());
    EXPECT_TRUE(replay.reached_exit());
    EXPECT_EQ(replayed_robot.efforts(), recorded);
    EXPECT_EQ(replayed_robot.sensor_count(), sensor_count);

    // Drop counts are an input the handlers can act on, so they replay too.
    EXPECT_EQ(replayed_robot.dropped_sensors(), dropped);
    ASSERT_FALSE(replay.recorder().failed()) << replay.recorder().error();
  }

  std::vector<char> original = read_file(path);
  std::vector<char> replayed = read_file(replayed_path);
  ASSERT_FALSE(original.empty());
  ASSERT_EQ(original.size(), replayed.size());
  // Wall time is informational, and the replay ran later.
  const std::size_t wall = offsetof(log::FileHeader, start_wall_ns);
  for (std::size_t i = 0; i < sizeof(log::FileHeader::start_wall_ns); ++i) {
    original[wall + i] = 0;
    replayed[wall + i] = 0;
  }
  EXPECT_EQ(original, replayed);

  std::remove(path.c_str());
  std::remove(replayed_path.c_str());
}

// REQ-RT-02
TEST(RealtimeEventLoop, RealtimeRunReplaysForEveryDeliveryPolicy) {
  for (const auto delivery :
       {Delivery::POLL, Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    ExpectRealtimeRunReplays(delivery);
  }
}

// Watches a sequence topic, then on its timer tick publishes a summary of the
// messages drained before the tick and exits.
template <typename Loop>
struct BacklogProgram {
  Loop& loop;
  std::uint16_t sender{0};
  int received{0};
  std::int32_t last_value{0};
  int observed_count{0};
  std::int32_t observed_value{0};

  BacklogProgram(Loop& event_loop, std::string_view in_topic,
                 std::string_view out_topic)
      : loop{event_loop} {
    watch<EventsTest::SensorMessage, &BacklogProgram::on_sensor>(loop, in_topic,
                                                                 this);
    sender =
        loop.register_sender(out_topic, sizeof(EventsTest::CommandMessage),
                             alignof(EventsTest::CommandMessage),
                             talos::schema::Of<EventsTest::CommandMessage>());
    const auto timer =
        loop.register_timer("tick", make_thunk<&BacklogProgram::on_tick>(this));
    loop.arm_timer(timer, loop.monotonic_now(), Duration::zero());
  }

  void on_sensor(const Context&, const EventsTest::SensorMessage& message) {
    last_value = message.sensor_id();
    ++received;
  }

  void on_tick(const Context&) {
    observed_count = received;
    observed_value = last_value;
    const EventsTest::CommandMessage command{
        observed_value, static_cast<float>(observed_count), 1};
    loop.send_message(sender,
                      std::as_bytes(std::span{&command, std::size_t{1}}));
    loop.exit();
  }
};

// A .tlog recorded by RealtimeEventLoop when > 64 queued sequence messages are
// drained across multiple passes before a single timer tick replays cleanly
// through ReplayEventLoop and re-records byte-identically.
// REQ-OPS-13
// REQ-SAFE-01
// REQ-RT-04
TEST(RealtimeEventLoop,
     MultiPassPreTimerBacklogRecordedOnRealtimeLoopReplaysCleanly) {
  constexpr int kQueued = 80;  // over default max_messages_per_tick (64)
  const std::string pid = std::to_string(::getpid());
  const std::string in_topic = "/rpb_" + pid;
  const std::string out_topic = "/rpo_" + pid;
  const std::string original_path = temp_path("rt_backlog_a");
  const std::string replayed_path = temp_path("rt_backlog_b");

  {
    using RecordingLoop = RealtimeEventLoop<log::LogWriter>;
    RecordingLoop::Options options;
    options.delivery = Delivery::BEFORE_TIMERS;
    RecordingLoop loop{log::LogWriter{original_path, "backlog"}, options};
    BacklogProgram program{loop, in_topic, out_topic};

    RTMSQueue publisher{in_topic,
                        sizeof(EventsTest::SensorMessage),
                        alignof(EventsTest::SensorMessage),
                        talos::schema::Of<EventsTest::SensorMessage>(),
                        MAX_SLOTS,
                        RTMSOptions{.publisher = true}};
    for (int i = 1; i <= kQueued; ++i) {
      const EventsTest::SensorMessage message{i, 0.0F, 0.0F};
      ASSERT_EQ(
          publisher
              .write(std::as_bytes(
                  std::span<const EventsTest::SensorMessage, 1>{&message, 1}))
              .result,
          WriteResult::SUCCESS);
    }

    loop.run_for(kHangBound);  // Bound only; on_tick exits.
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    EXPECT_EQ(loop.activity().drains, 2u);  // 64 + 16 before the single tick
    EXPECT_EQ(program.observed_count, kQueued);
    EXPECT_EQ(program.observed_value, kQueued);
  }

  // Verify the recorded log captured all 80 MESSAGE dispatches ahead of the
  // single TIMER dispatch.
  {
    log::LogReader recorded{original_path};
    log::LogReader::Record record;
    int messages_before_timer = 0;
    int timer_count = 0;
    while (recorded.next(record)) {
      const auto kind = static_cast<EventKind>(record.header.kind);
      if (kind == EventKind::MESSAGE && timer_count == 0) {
        ++messages_before_timer;
      } else if (kind == EventKind::TIMER) {
        ++timer_count;
      }
    }
    EXPECT_EQ(messages_before_timer, kQueued);
    EXPECT_EQ(timer_count, 1);
  }

  {
    log::LogReader reader{original_path};
    ReplayEventLoop<log::LogWriter> replay{
        reader, log::LogWriter{replayed_path, "backlog"}};
    BacklogProgram program{replay, in_topic, out_topic};
    replay.run();
    EXPECT_FALSE(replay.diverged());
    EXPECT_TRUE(replay.reached_exit());
    EXPECT_EQ(program.observed_count, kQueued);
    EXPECT_EQ(program.observed_value, kQueued);
    ASSERT_FALSE(replay.recorder().failed()) << replay.recorder().error();
  }

  std::vector<char> original = read_file(original_path);
  std::vector<char> replayed = read_file(replayed_path);
  ASSERT_FALSE(original.empty());
  ASSERT_EQ(original.size(), replayed.size());
  // Wall time is informational, and the replay ran later.
  const std::size_t wall = offsetof(log::FileHeader, start_wall_ns);
  for (std::size_t i = 0; i < sizeof(log::FileHeader::start_wall_ns); ++i) {
    original[wall + i] = 0;
    replayed[wall + i] = 0;
  }
  EXPECT_EQ(original, replayed);

  std::remove(original_path.c_str());
  std::remove(replayed_path.c_str());
}

struct Wakeups {
  std::uint64_t fired{0};
  RealtimeEventLoop<>::Activity activity{};
};

constexpr std::uint64_t kPeriodicFirings = 20;

// A 100 Hz program with one watched topic, prompt, that nobody publishes on,
// run until its timer has fired kPeriodicFirings times. Ending on the count,
// not the clock, keeps a descheduled host from changing what it measures.
Wakeups RunPeriodicProgram(Delivery delivery, const std::string& topic) {
  RealtimeEventLoop<> loop;
  loop.set_delivery(delivery);
  loop.set_prompt(register_sensor_watcher(loop, topic));
  Wakeups result;
  auto handler = [&](const Context&) {
    if (++result.fired == kPeriodicFirings) loop.exit();
  };
  const std::uint16_t id = loop.register_timer("tick", make_thunk(&handler));
  Timer<RealtimeEventLoop<>> timer{&loop, id};
  timer.setup_periodic(loop.monotonic_now() + 10ms, 10ms);
  loop.run_for(30s);  // Bound only; the timer exits.
  result.activity = loop.activity();
  return result;
}

// What the delivery policy is for: a periodic program sleeps
// between its ticks instead of waking every millisecond to drain, both when
// it only reads its topics at its tick and when it sleeps armed for a
// publication that does not come; its timer still fires on time.
// REQ-RT-02
TEST(RealtimeEventLoop, OnlyPollWakesBetweenTimersForAQuietTopic) {
  const std::string pid = std::to_string(::getpid());
  const Wakeups poll = RunPeriodicProgram(Delivery::POLL, "/twp_" + pid);
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    const Wakeups quiet = RunPeriodicProgram(
        delivery,
        "/tw" + std::to_string(static_cast<int>(delivery)) + "_" + pid);
    std::printf(
        "100 Hz program, 20 ticks: POLL %llu wakeups, %llu drains; "
        "delivery %d %llu wakeups, %llu drains, %llu timer firings\n",
        static_cast<unsigned long long>(poll.activity.wakeups),
        static_cast<unsigned long long>(poll.activity.drains),
        static_cast<int>(delivery),
        static_cast<unsigned long long>(quiet.activity.wakeups),
        static_cast<unsigned long long>(quiet.activity.drains),
        static_cast<unsigned long long>(quiet.fired));

    // The timer fires while the loop sleeps armed; each firing is one drain
    // and about one wait, however late the host ran it.
    EXPECT_EQ(quiet.fired, kPeriodicFirings);
    EXPECT_EQ(quiet.activity.drains, quiet.fired);  // one per timer dispatch
    EXPECT_LE(quiet.activity.wakeups, 2 * quiet.fired + 2);
  }
  // POLL also wakes for ticks between the timers (about ten per firing).
  EXPECT_EQ(poll.fired, kPeriodicFirings);
  EXPECT_GT(poll.activity.drains, poll.fired);
  EXPECT_GT(poll.activity.wakeups, poll.fired);
}

// With nothing but a prompt watcher and nobody publishing, the
// loop sleeps for the whole run: a 1 ms poll would wake about 200 times.
// REQ-RT-19
// REQ-RT-21
TEST(RealtimeEventLoop, OnPublishSleepsWhileNothingIsPublished) {
  RealtimeEventLoop<> loop{on_publish()};
  loop.set_prompt(
      register_sensor_watcher(loop, "/tidle_" + std::to_string(::getpid())));
  loop.run_for(200ms);
  EXPECT_LE(loop.activity().wakeups, 2u);
  EXPECT_LE(loop.activity().drains, 1u);
}

// A loop with no timer is woken by each publication on its prompt
// watcher, and delivers every message in order without a drop: one at a time
// while it sleeps, then a burst past the per-drain cap. The 30 s backstop,
// beyond kHangBound, means no delivery may wait for anything but the
// publication.
// REQ-RT-19
TEST(RealtimeEventLoop, OnPublishDeliversEveryPublicationInOrder) {
  constexpr int kOneByOne = 20;
  constexpr int kBurst = 200;  // over max_messages_per_tick, under the ring
  const std::string topic = "/tord_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop{on_publish()};
  std::vector<Context> delivered;
  std::atomic<int> count{0};
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
    if (count.fetch_add(1) + 1 == kOneByOne + kBurst) loop.exit();
  };
  loop.set_prompt(
      register_sensor_watcher(loop, topic, make_thunk(&on_message)));
  SensorWriter writer{topic};

  std::thread publisher{[&] {
    for (int i = 0; i < kOneByOne; ++i) {
      // Each after the previous one arrived, so the loop is asleep for it.
      if (!await([&] { return count.load() == i; })) return;
      EXPECT_TRUE(writer.publish(i));
    }
    if (!await([&] { return count.load() == kOneByOne; })) return;
    for (int i = kOneByOne; i < kOneByOne + kBurst; ++i) {
      EXPECT_TRUE(writer.publish(i));
    }
  }};
  loop.run_for(kHangBound);  // Bound only; the last delivery exits.
  publisher.join();

  ASSERT_EQ(delivered.size(), static_cast<std::size_t>(kOneByOne + kBurst));
  for (std::size_t i = 0; i < delivered.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(delivered[i].sequence, i);
    EXPECT_EQ(delivered[i].dropped, 0u);
    // Woken for a prompt watcher: latency() runs from the publication.
    EXPECT_EQ(delivered[i].event_time, delivered[i].publish_time);
    EXPECT_GE(delivered[i].now, delivered[i].event_time);
  }
  // Every failed arm here was a real backlog, which the drain delivered.
  EXPECT_EQ(loop.activity().stalled_arms, 0u);
}

// A publication on a watcher that is not prompt does not wake the
// loop, and still reaches the next timer: it is drained right before it.
// REQ-RT-01
TEST(RealtimeEventLoop, OnPublishDrainsAQuietWatcherOnlyBeforeTimers) {
  const std::string pid = std::to_string(::getpid());
  const std::string latched = "/tlat_" + pid;
  RealtimeEventLoop<> loop{on_publish()};
  loop.set_prompt(register_sensor_watcher(loop, "/tprm_" + pid));
  std::vector<Context> delivered;
  auto on_latched = [&](const Context& context) {
    delivered.push_back(context);
  };
  register_sensor_watcher(loop, latched, make_thunk(&on_latched));
  SensorWriter writer{latched};
  auto publish = [&](const Context&) { EXPECT_TRUE(writer.publish(1)); };
  MonotonicTime read_at{};
  auto read = [&](const Context& context) {
    read_at = context.event_time;
    loop.exit();
  };
  const auto first = loop.register_timer("publish", make_thunk(&publish));
  const auto second = loop.register_timer("read", make_thunk(&read));
  loop.arm_timer(first, loop.monotonic_now() + 10ms, {});
  loop.arm_timer(second, loop.monotonic_now() + 60ms, {});
  loop.run_for(kHangBound);  // Bound only; the second timer exits.

  ASSERT_EQ(delivered.size(), 1u);
  EXPECT_EQ(delivered[0].event_time, read_at);  // the second timer's drain
  EXPECT_EQ(loop.activity().drains, 2u);        // one per timer, no more
}

// In a drain the loop was woken for, a prompt watcher's message counts its
// latency from publication; a watcher that is not prompt waited for the
// drain by design and is stamped with the drain.
// REQ-RT-19
TEST(RealtimeEventLoop, AWakeStampsOnlyPromptMessagesWithTheirPublication) {
  const std::string pid = std::to_string(::getpid());
  const std::string prompt = "/tlp_" + pid;
  const std::string quiet = "/tlq_" + pid;
  RealtimeEventLoop<> loop{on_publish()};
  std::optional<Context> woke;
  std::optional<Context> waited;
  auto on_prompt = [&](const Context& context) { woke = context; };
  auto on_quiet = [&](const Context& context) {
    waited = context;
    loop.exit();
  };
  loop.set_prompt(
      register_sensor_watcher(loop, prompt, make_thunk(&on_prompt)));
  register_sensor_watcher(loop, quiet, make_thunk(&on_quiet));
  SensorWriter prompt_writer{prompt};
  SensorWriter quiet_writer{quiet};
  ASSERT_TRUE(quiet_writer.publish(1));  // waits: nothing wakes the loop

  std::thread publisher{[&] { EXPECT_TRUE(prompt_writer.publish(2)); }};
  loop.run_for(kHangBound);  // Bound only; the quiet watcher's handler exits.
  publisher.join();

  ASSERT_TRUE(woke.has_value());
  ASSERT_TRUE(waited.has_value());
  EXPECT_EQ(woke->event_time, woke->publish_time);
  EXPECT_LT(waited->publish_time, woke->publish_time);
  EXPECT_GE(waited->event_time, woke->publish_time);  // the drain's time
  EXPECT_GE(waited->now, waited->event_time);
  EXPECT_EQ(loop.activity().drains, 1u);
}

// A drain that stops at the per-drain cap on a sequence watcher that is not
// prompt (a node's Wake::kAtDrain callback) is followed at once by another,
// without waiting for a wake or a timer: 100 waiting messages arrive 64 in the
// first drain and 36 in the next, in order, with no return from the poller in
// between, under both BEFORE_TIMERS and ON_PUBLISH. Left for the next timer or
// wake instead, a topic faster than 64 per drain would fall further behind at
// every drain until the ring overwrote it.
// REQ-RT-02
TEST(RealtimeEventLoop, ADrainCappedOnAQuietWatcherDrainsAgainAtOnce) {
  constexpr int kWaiting = 100;  // over max_messages_per_tick, under the ring
  const std::string pid = std::to_string(::getpid());
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    const std::string suffix = std::to_string(static_cast<int>(delivery));
    const std::string prompt = "/tcp_" + pid + "_" + suffix;
    const std::string quiet = "/tcq_" + pid + "_" + suffix;
    RealtimeEventLoop<> loop{on_publish()};
    loop.set_delivery(delivery);
    struct Heard {
      std::int32_t value;
      std::uint64_t drains;
      std::uint64_t wakeups;
    };
    std::vector<Heard> heard;
    auto on_quiet = [&](const Context&, std::span<const std::byte> bytes) {
      const auto* message =
          reinterpret_cast<const EventsTest::SensorMessage*>(bytes.data());
      heard.push_back({message->sensor_id(), loop.activity().drains,
                       loop.activity().wakeups});
      if (heard.size() == static_cast<std::size_t>(kWaiting)) loop.exit();
    };
    register_sensor_watcher(loop, quiet, make_thunk(&on_quiet));
    SensorWriter quiet_writer{quiet};
    for (int i = 0; i < kWaiting; ++i) ASSERT_TRUE(quiet_writer.publish(i));

    std::optional<SensorWriter> prompt_writer;
    if (delivery == Delivery::ON_PUBLISH) {
      loop.set_prompt(register_sensor_watcher(loop, prompt));
      prompt_writer.emplace(prompt);
      ASSERT_TRUE(prompt_writer->publish(0));  // its failed arm drains the loop
    } else {
      auto stop = [&](const Context&) { loop.exit(); };
      const auto timer = loop.register_timer("tick", make_thunk(&stop));
      loop.arm_timer(timer, loop.monotonic_now(), Duration::zero());
    }

    loop.run_for(kHangBound);  // Bound only; the quiet handler exits.

    ASSERT_EQ(heard.size(), static_cast<std::size_t>(kWaiting))
        << "the rest waited for a wake or a timer";
    for (std::size_t i = 0; i < heard.size(); ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(heard[i].value, static_cast<std::int32_t>(i));
      EXPECT_EQ(heard[i].drains, i < 64 ? 1u : 2u);
      EXPECT_EQ(heard[i].wakeups, 0u);
    }
  }
}

// Default wake_backstop is 1 s, and while waiting on a quiet prompt watcher
// without timers, backstop drains happen at most once per wake_backstop across
// multiple consecutive intervals.
// REQ-RT-02
TEST(RealtimeEventLoop,
     BackstopDefaultsToOneSecondAndRatesMultiIntervalDrains) {
  EXPECT_EQ(RealtimeEventLoop<>::Options{}.wake_backstop, 1s);

  constexpr std::size_t kIntervals = 4;
  constexpr Duration kBackstop = 30ms;
  const std::string pid = std::to_string(::getpid());
  const std::string quiet = "/tbrq_" + pid;
  RealtimeEventLoop<>::Options options = on_publish();
  options.wake_backstop = kBackstop;
  RealtimeEventLoop<> loop{options};
  loop.set_prompt(register_sensor_watcher(loop, "/tbrp_" + pid));

  std::optional<SensorWriter> writer;
  std::vector<Context> delivered;
  auto on_quiet = [&](const Context& context) {
    delivered.push_back(context);
    if (delivered.size() < kIntervals) {
      // Quiet topic does not wake the loop; latest_only breaks the drain loop
      // immediately so the new message waits for the next backstop interval.
      EXPECT_TRUE(writer->publish(static_cast<int>(delivered.size())));
    } else {
      loop.exit();
    }
  };
  loop.register_watcher(quiet, sizeof(EventsTest::SensorMessage),
                        alignof(EventsTest::SensorMessage),
                        talos::schema::Of<EventsTest::SensorMessage>(),
                        make_thunk(&on_quiet), /*latest_only=*/true);
  writer.emplace(quiet);
  ASSERT_TRUE(writer->publish(0));

  const MonotonicTime start = Poller::now();
  loop.run_for(kHangBound);  // Bound only; on_quiet exits at kIntervals.
  const Duration elapsed = Poller::now() - start;

  ASSERT_EQ(delivered.size(), kIntervals);
  EXPECT_EQ(loop.activity().drains, kIntervals);
  EXPECT_EQ(loop.activity().wakeups, kIntervals);
  EXPECT_GE(delivered[0].event_time - start, kBackstop);
  for (std::size_t i = 0; i < kIntervals; ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(delivered[i].dropped, 0u);
    EXPECT_GE(delivered[i].now, delivered[i].event_time);
    if (i > 0) {
      EXPECT_GE(delivered[i].event_time - delivered[i - 1].now, kBackstop);
    }
  }
  EXPECT_GE(elapsed, kBackstop * static_cast<std::int64_t>(kIntervals));
}

// A message no notification announces (a publisher that died between
// publishing and notifying; here, a watcher that is not prompt) is drained
// once the backstop elapses, and only then: one wait, one drain, at the
// backstop's deadline.
// REQ-RT-19
TEST(RealtimeEventLoop, TheBackstopDrainsWhatNoNotificationAnnounced) {
  const std::string pid = std::to_string(::getpid());
  const std::string unannounced = "/tbs_" + pid;
  RealtimeEventLoop<>::Options options = on_publish();
  options.wake_backstop = 50ms;
  RealtimeEventLoop<> loop{options};
  loop.set_prompt(register_sensor_watcher(loop, "/tbp_" + pid));
  std::vector<Context> delivered;
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
    loop.exit();
  };
  register_sensor_watcher(loop, unannounced, make_thunk(&on_message));
  SensorWriter writer{unannounced};
  ASSERT_TRUE(writer.publish(1));

  const MonotonicTime start = Poller::now();
  loop.run_for(kHangBound);  // Bound only; the handler exits.

  ASSERT_EQ(delivered.size(), 1u);
  EXPECT_GE(delivered[0].event_time, start + options.wake_backstop);
  EXPECT_GE(delivered[0].now, delivered[0].event_time);
  EXPECT_EQ(loop.activity().drains, 1u);
  EXPECT_EQ(loop.activity().wakeups, 1u);
}

// The stall guard's seam: arms the watcher as RTMS does, then reports unread
// data that read_next() never returns, as a transport whose reads keep
// tearing would.
bool ArmButReportUnread(RTMSQueue& queue, std::size_t reader_id) {
  (void)queue.arm_wake(reader_id);
  return false;
}

// A failed arm drains instead of sleeping; when the drains it causes find
// nothing, the loop must stop spinning on them: after kMaxStalledArms (3)
// empty drains it sleeps, and says so once in stalled_arms.
// REQ-RT-19
TEST(RealtimeEventLoop, AnArmThatKeepsFailingWithNothingToReadStopsSpinning) {
  RealtimeEventLoop<>::Options options = on_publish();
  options.arm_wake = &ArmButReportUnread;
  RealtimeEventLoop<> loop{options};
  loop.set_prompt(
      register_sensor_watcher(loop, "/tstl_" + std::to_string(::getpid())));
  loop.run_for(100ms);
  EXPECT_EQ(loop.activity().stalled_arms, 1u);
  EXPECT_EQ(loop.activity().drains, 3u);
  EXPECT_LE(loop.activity().wakeups, 2u);
}

WakeReceiver NoDescriptorsLeft() {
  throw std::system_error(EMFILE, std::generic_category(),
                          "talos wake receiver: socket");
}

// A node that cannot build its wake receiver (out of descriptors) still
// runs: under POLL for that run, said once on stderr, and counted.
// REQ-RT-19
TEST(RealtimeEventLoop, WithoutAWakeReceiverTheLoopFallsBackToPolling) {
  const std::string topic = "/tfb_" + std::to_string(::getpid());
  RealtimeEventLoop<>::Options options = on_publish();
  options.make_wake_receiver = &NoDescriptorsLeft;
  RealtimeEventLoop<> loop{options};
  std::vector<Context> delivered;
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
    loop.exit();
  };
  loop.set_prompt(
      register_sensor_watcher(loop, topic, make_thunk(&on_message)));
  SensorWriter writer{topic};
  ASSERT_TRUE(writer.publish(1));

  ::testing::internal::CaptureStderr();
  loop.run_for(kHangBound);  // Bound only; the handler exits.
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();

  ASSERT_EQ(delivered.size(), 1u);  // by a poll tick: nothing else drains
  EXPECT_EQ(loop.delivery(), Delivery::POLL);
  EXPECT_EQ(loop.activity().wake_fallbacks, 1u);
  EXPECT_NE(stderr_text.find("cannot be woken on publish"), std::string::npos)
      << stderr_text;
  EXPECT_NE(stderr_text.find(std::strerror(EMFILE)), std::string::npos)
      << stderr_text;
}

// Another process can free a prompt watcher's reader slot. The slot it
// claims again must wake the loop too, or every later message would wait
// for the backstop. The publisher starts once the new slot names the loop's
// receiver, then goes one message at a time, each while the loop sleeps.
// REQ-RT-19
TEST(RealtimeEventLoop, APromptWatcherWhoseSlotIsFreedIsWokenOnItsNewSlot) {
  constexpr int kAfter = 10;
  const std::string topic = "/trej_" + std::to_string(::getpid());
  RealtimeEventLoop<> loop{on_publish()};
  std::optional<SensorWriter> writer;  // opened once the watcher has the topic
  RTMSHeader* header = nullptr;
  std::vector<Context> delivered;
  std::atomic<int> count{0};
  std::atomic<bool> freed{false};
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
    if (delivered.size() == 1) {
      for (auto& reader : header->readers) reader.state.store(0);
      EXPECT_TRUE(writer->publish(1));  // while it holds no slot
      freed.store(true);
    }
    if (count.fetch_add(1) + 1 == 1 + kAfter) loop.exit();
  };
  loop.set_prompt(
      register_sensor_watcher(loop, topic, make_thunk(&on_message)));
  writer.emplace(topic);
  SharedMemoryPtr mapping{topic, sizeof(RTMSHeader)};
  header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  ASSERT_TRUE(writer->publish(0));

  const auto rearmed = [header] {
    for (const auto& reader : header->readers) {
      if ((reader.state.load() & 3) ==
              static_cast<std::uint64_t>(ReaderState::ACTIVE) &&
          reader.wake_id.load() != 0) {
        return true;
      }
    }
    return false;
  };
  std::thread publisher{[&] {
    if (!await([&] { return freed.load() && rearmed(); })) return;
    for (int i = 0; i < kAfter; ++i) {
      if (!await([&] { return count.load() == 1 + i; })) return;
      EXPECT_TRUE(writer->publish(2 + i));
    }
  }};
  loop.run_for(kHangBound);  // Bound only; the last delivery exits.
  publisher.join();

  ASSERT_EQ(delivered.size(), static_cast<std::size_t>(1 + kAfter));
  EXPECT_EQ(delivered[1].sequence, 2u);
  EXPECT_EQ(delivered[1].dropped, 1u);  // published while it had no slot
  for (std::size_t i = 2; i < delivered.size(); ++i) {
    EXPECT_EQ(delivered[i].sequence, i + 1);
    EXPECT_EQ(delivered[i].dropped, 0u);
  }
}

// Under POLL a poll tick due at a timer's deadline loses the tie to the timer
// (ties break on id), yet the timer must not run without a drain. The control
// timer here is due on the first poll tick, after a setpoint publication; it
// must see that setpoint.
// REQ-RT-01
TEST(RealtimeEventLoop, PollDeliveryDrainsBeforeATimerDueWithTheTick) {
  RealtimeEventLoop<> loop;
  ASSERT_EQ(loop.delivery(), Delivery::POLL);
  const Topics topics = realtime_topics();
  TestRobot<RealtimeEventLoop<>> robot{loop, topics, 1.0F};
  auto stop = [&loop](const Context&) { loop.exit(); };
  const auto stop_id = loop.register_timer("stop", make_thunk(&stop));
  // The run moves the schedule's origin to its start and arms the poll tick a
  // tick_period later, so origin + 1 ms is that tick's deadline. The stop
  // timer's higher id runs it after the control timer at the same instant.
  robot.control_timer().setup_periodic(loop.start_time() + 1ms, 10ms);
  loop.arm_timer(stop_id, loop.start_time() + 1ms, Duration::zero());
  ipc::Publisher<EventsTest::SetpointMessage> setpoint{topics.setpoint};
  setpoint.write(EventsTest::SetpointMessage{1, 5.0F});
  loop.run_for(kHangBound);  // Bound only; the stop timer exits.
  ASSERT_EQ(robot.control_count(), 1u);
  // 5 less the dispatch latency in seconds; 0 less it without the drain.
  EXPECT_GT(robot.efforts().front(), 4.0F);
}

// Re-entering run / run_for / run_until from inside a dispatch throws
// std::logic_error and leaves the outer run's in_run_ flag intact so a timer
// change from another thread is still rejected.
// REQ-RT-04
TEST(RealtimeEventLoop, ReentrantRunThrowsAndKeepsOuterRunActive) {
  RealtimeEventLoop<> loop;
  int calls = 0;
  bool other_thread_rejected = false;
  std::uint16_t timer_id = 0;
  auto handler = [&](const Context&) {
    ++calls;
    EXPECT_THROW(loop.run(), std::logic_error);
    EXPECT_THROW(loop.run_for(1ms), std::logic_error);
    EXPECT_THROW(loop.run_until(Poller::now() + 1ms), std::logic_error);
    EXPECT_EQ(calls, 1) << "re-entrant run dispatched a nested callback";

    std::thread other{[&] {
      try {
        loop.arm_timer(timer_id, Poller::now() + 1ms, 1ms);
      } catch (const std::logic_error&) {
        other_thread_rejected = true;
      }
    }};
    other.join();
    loop.exit();
  };

  timer_id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(timer_id, loop.monotonic_now() + 1ms, Duration::zero());
  loop.run_for(kHangBound);  // Bound only; the handler exits.
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(other_thread_rejected)
      << "rejected re-entrant run cleared outer in_run_";
}

TEST(RealtimeEventLoop, DeliveryIsFixedOnceTheRunStarts) {
  RealtimeEventLoop<> loop;
  auto handler = [&loop](const Context&) {
    EXPECT_THROW(loop.set_delivery(Delivery::POLL), std::logic_error);
    loop.exit();
  };
  const std::uint16_t id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, loop.monotonic_now() + 1ms, Duration::zero());
  loop.set_delivery(Delivery::BEFORE_TIMERS);
  loop.run_for(kHangBound);  // Bound only; the handler exits.
  EXPECT_EQ(loop.delivery(), Delivery::BEFORE_TIMERS);
}

// A sequence watcher (such as HardwareLink on /hw/state) with more than
// max_messages_per_tick (64) messages queued before a timer fires must be
// drained completely before the timer callback runs, so update() + Flush()
// never actuate on stale state from message #64 when newer frames are already
// in shared memory.
// REQ-SAFE-01
// REQ-RT-01
// REQ-RT-04
TEST(RealtimeEventLoop, TimerDrainsFullSequenceBacklogBeforeDispatching) {
  constexpr int kQueued = 80;  // over max_messages_per_tick (64), under ring
  const std::string pid = std::to_string(::getpid());
  int index = 0;
  for (const auto delivery :
       {Delivery::POLL, Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    const std::string topic = "/tbkl_" + pid + "_" + std::to_string(index++);
    RealtimeEventLoop<> loop{on_publish()};
    loop.set_delivery(delivery);
    if (delivery == Delivery::ON_PUBLISH) {
      loop.set_prompt(register_sensor_watcher(
          loop, "/tbkp_" + pid + "_" + std::to_string(index)));
    }
    int received = 0;
    std::int32_t last_value = 0;
    auto on_message = [&](const Context&, std::span<const std::byte> bytes) {
      ASSERT_EQ(bytes.size(), sizeof(EventsTest::SensorMessage));
      EventsTest::SensorMessage message{};
      std::memcpy(&message, bytes.data(), sizeof(message));
      last_value = message.sensor_id();
      ++received;
    };
    register_sensor_watcher(loop, topic, make_thunk(&on_message));

    int observed_count = 0;
    std::int32_t observed_value = 0;
    auto on_timer = [&](const Context&) {
      observed_count = received;
      observed_value = last_value;
      loop.exit();
    };
    const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, loop.monotonic_now(), Duration::zero());

    SensorWriter writer{topic};
    for (int i = 1; i <= kQueued; ++i) {
      ASSERT_TRUE(writer.publish(i));
    }

    loop.run_for(kHangBound);  // Bound only; on_timer exits.
    EXPECT_EQ(observed_count, kQueued);
    EXPECT_EQ(observed_value, kQueued);
  }
}

// Pre-timer backlog draining must stay bounded so a continuously flooded
// sequence topic cannot spin forever and starve timers (RULES.md 3).
// REQ-RT-02
// REQ-RT-04
TEST(RealtimeEventLoop, PreTimerBacklogDrainIsBoundedUnderFlood) {
  constexpr std::size_t kSlots = 128;
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMaxPasses = (kSlots - 1) / kCap + 2;
  constexpr std::size_t kExpectedMaxDrained = kMaxPasses * kCap;
  constexpr std::size_t kSafetyCap = kSlots * 4;

  const std::string topic = "/tfl_" + std::to_string(::getpid());
  RealtimeEventLoop<>::Options options;
  options.slots = kSlots;
  options.max_messages_per_tick = kCap;
  options.delivery = Delivery::BEFORE_TIMERS;

  RealtimeEventLoop<> loop{options};
  std::optional<RTMSQueue> publisher;
  std::size_t delivered = 0;
  auto on_message = [&](const Context&) {
    ++delivered;
    if (delivered < kSafetyCap) {
      const EventsTest::SensorMessage next{static_cast<std::int32_t>(delivered),
                                           0.0F, 0.0F};
      ASSERT_EQ(publisher->write(std::as_bytes(
                    std::span<const EventsTest::SensorMessage, 1>{&next, 1})),
                WriteResult::SUCCESS);
    }
  };
  register_sensor_watcher(loop, topic, make_thunk(&on_message));

  bool timer_fired = false;
  std::size_t delivered_before_timer = 0;
  auto on_timer = [&](const Context&) {
    timer_fired = true;
    delivered_before_timer = delivered;
    loop.exit();
  };
  const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
  loop.arm_timer(timer_id, loop.monotonic_now(), Duration::zero());

  publisher.emplace(topic, sizeof(EventsTest::SensorMessage),
                    alignof(EventsTest::SensorMessage),
                    talos::schema::Of<EventsTest::SensorMessage>(), kSlots,
                    RTMSOptions{.publisher = true});
  const EventsTest::SensorMessage seed{0, 0.0F, 0.0F};
  ASSERT_EQ(publisher->write(std::as_bytes(
                std::span<const EventsTest::SensorMessage, 1>{&seed, 1})),
            WriteResult::SUCCESS);

  loop.run_for(kHangBound);  // Bound only; on_timer exits.
  EXPECT_TRUE(timer_fired);
  EXPECT_EQ(loop.activity().drains, kMaxPasses);
  EXPECT_EQ(delivered_before_timer, kExpectedMaxDrained);
  EXPECT_EQ(delivered, kExpectedMaxDrained);
}

// Under a flooded ring, the pre-timer drain stops at its exact pass bound,
// runs the due timer without starving it, and then immediately continues
// draining the remaining backlog without sleeping for a wake.
// REQ-RT-02
TEST(RealtimeEventLoop, DueTimerRunsBetweenCappedBacklogBatchesUnderFlood) {
  constexpr std::size_t kSlots = 128;
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMaxPasses = (kSlots - 1) / kCap + 2;
  constexpr std::size_t kExpectedBeforeTimer = kMaxPasses * kCap;
  constexpr std::size_t kExtraAfterTimer = 5;
  constexpr std::size_t kTotalMessages =
      kExpectedBeforeTimer + kExtraAfterTimer;

  const std::string pid = std::to_string(::getpid());
  struct Case {
    const char* name;
    Delivery delivery;
    bool prompt_flood;
  };
  const Case cases[] = {
      {"before_timers", Delivery::BEFORE_TIMERS, false},
      {"on_publish_quiet", Delivery::ON_PUBLISH, false},
      {"on_publish_prompt", Delivery::ON_PUBLISH, true},
  };
  int index = 0;
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    const std::string topic = "/tfb_" + pid + "_" + std::to_string(index++);
    RealtimeEventLoop<>::Options options = on_publish();
    options.slots = kSlots;
    options.max_messages_per_tick = kCap;
    options.delivery = c.delivery;

    RealtimeEventLoop<> loop{options};
    std::optional<RTMSQueue> publisher;
    bool timer_fired = false;
    std::size_t delivered = 0;
    std::size_t delivered_at_timer = 0;
    std::uint64_t drains_at_timer = 0;
    auto on_message = [&](const Context&) {
      ++delivered;
      if (delivered < kTotalMessages) {
        const EventsTest::SensorMessage next{
            static_cast<std::int32_t>(delivered), 0.0F, 0.0F};
        ASSERT_EQ(publisher->write(std::as_bytes(
                      std::span<const EventsTest::SensorMessage, 1>{&next, 1})),
                  WriteResult::SUCCESS);
      }
      if (timer_fired && delivered == kTotalMessages) {
        loop.exit();
      }
    };
    const auto flood_id =
        register_sensor_watcher(loop, topic, make_thunk(&on_message));
    if (c.delivery == Delivery::ON_PUBLISH) {
      if (c.prompt_flood) {
        loop.set_prompt(flood_id);
      } else {
        loop.set_prompt(register_sensor_watcher(
            loop, "/tfbp_" + pid + "_" + std::to_string(index)));
      }
    }

    auto on_timer = [&](const Context&) {
      timer_fired = true;
      delivered_at_timer = delivered;
      drains_at_timer = loop.activity().drains;
    };
    const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, loop.monotonic_now(), Duration::zero());

    publisher.emplace(topic, sizeof(EventsTest::SensorMessage),
                      alignof(EventsTest::SensorMessage),
                      talos::schema::Of<EventsTest::SensorMessage>(), kSlots,
                      RTMSOptions{.publisher = true});
    const EventsTest::SensorMessage seed{0, 0.0F, 0.0F};
    ASSERT_EQ(publisher->write(std::as_bytes(
                  std::span<const EventsTest::SensorMessage, 1>{&seed, 1})),
              WriteResult::SUCCESS);

    loop.run_for(kHangBound);  // Bound only; last post-timer message exits.
    EXPECT_TRUE(timer_fired);
    EXPECT_EQ(drains_at_timer, kMaxPasses);
    EXPECT_EQ(delivered_at_timer, kExpectedBeforeTimer);
    EXPECT_EQ(delivered, kTotalMessages);
    EXPECT_EQ(loop.activity().drains, kMaxPasses + 1);
    EXPECT_EQ(loop.activity().wakeups, 0u);
  }
}

// Loop-level deterministic dispatch ordering on the realtime loop: expired
// timers run in (deadline, id) order regardless of arming order, and each
// drain dispatches multiple watched topics in registration order regardless of
// publication order.
// REQ-RT-04
TEST(RealtimeEventLoop,
     DispatchesTimersInDeadlineIdOrderAndWatchersInRegistrationOrder) {
  const std::string pid = std::to_string(::getpid());
  const std::string topic_a = "/tord0_" + pid;
  const std::string topic_b = "/tord1_" + pid;
  const std::string topic_c = "/tord2_" + pid;

  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);

  std::vector<std::string> order;
  auto on_w0 = [&](const Context&) { order.emplace_back("w0"); };
  auto on_w1 = [&](const Context&) { order.emplace_back("w1"); };
  auto on_w2 = [&](const Context&) { order.emplace_back("w2"); };
  register_sensor_watcher(loop, topic_a, make_thunk(&on_w0));
  register_sensor_watcher(loop, topic_b, make_thunk(&on_w1));
  register_sensor_watcher(loop, topic_c, make_thunk(&on_w2));

  SensorWriter writer_a{topic_a};
  SensorWriter writer_b{topic_b};
  SensorWriter writer_c{topic_c};

  auto on_low = [&](const Context&) {
    order.emplace_back("t_low");
    EXPECT_TRUE(writer_c.publish(2));
    EXPECT_TRUE(writer_b.publish(1));
  };
  auto on_high = [&](const Context&) {
    order.emplace_back("t_high");
    loop.exit();
  };
  auto on_early = [&](const Context&) {
    order.emplace_back("t_early");
    EXPECT_TRUE(writer_c.publish(2));
    EXPECT_TRUE(writer_a.publish(0));
  };

  const auto low_id = loop.register_timer("low", make_thunk(&on_low));
  const auto high_id = loop.register_timer("high", make_thunk(&on_high));
  const auto early_id = loop.register_timer("early", make_thunk(&on_early));
  ASSERT_LT(low_id, high_id);
  ASSERT_LT(high_id, early_id);

  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(high_id, origin + 2ms, Duration::zero());
  loop.arm_timer(low_id, origin + 2ms, Duration::zero());
  loop.arm_timer(early_id, origin + 1ms, Duration::zero());

  // Publish in reverse registration order before the first timer.
  ASSERT_TRUE(writer_c.publish(2));
  ASSERT_TRUE(writer_b.publish(1));
  ASSERT_TRUE(writer_a.publish(0));

  loop.run_for(kHangBound);  // Bound only; t_high exits.

  const std::vector<std::string> expected{
      "w0", "w1", "w2", "t_early", "w0", "w2", "t_low", "w1", "w2", "t_high"};
  EXPECT_EQ(order, expected);
}

// An overrunning callback that pushes the loop's clock past run_until(end)
// must not cause timers with deadline > end to be dispatched before run_until
// exits. Uses Options::now so end is fixed before the run starts and no OS
// preemption can skip `first`.
TEST(RealtimeEventLoop, RunUntilDoesNotDispatchTimersPastEndAfterOverrun) {
  static thread_local MonotonicTime fake_now{};
  fake_now = MonotonicTime::from_nanos(1'000'000'000);

  RealtimeEventLoop<>::Options options;
  options.delivery = Delivery::BEFORE_TIMERS;
  options.now = [] { return fake_now; };
  RealtimeEventLoop<> loop{options};

  bool first_fired = false;
  bool past_end_fired = false;
  auto on_first = [&](const Context&) {
    first_fired = true;
    fake_now += 15ms;
  };
  auto on_past_end = [&](const Context&) { past_end_fired = true; };

  const auto first_id = loop.register_timer("first", make_thunk(&on_first));
  const auto past_end_id =
      loop.register_timer("past_end", make_thunk(&on_past_end));
  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(first_id, origin, Duration::zero());
  loop.arm_timer(past_end_id, origin + 10ms, Duration::zero());

  loop.run_until(origin + 5ms);
  EXPECT_TRUE(first_fired);
  EXPECT_FALSE(past_end_fired)
      << "timer with deadline > end fired after overrunning callback";
}

// Under Delivery::BEFORE_TIMERS (the delivery mode of callback-free control
// nodes), the loop drains both callback-free and latest-only watchers right
// before its timer fires, so the timer sees the newest published inputs on
// its single drain without polling.
// REQ-RT-01
TEST(RealtimeEventLoop,
     BeforeTimersDrainsCallbackFreeAndLatestWatchersBeforeTimer) {
  const std::string pid = std::to_string(::getpid());
  const std::string bare_topic = "/tbtb_" + pid;
  const std::string latched_topic = "/tbtl_" + pid;

  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);

  // Callback-free watcher (implicit latest_only = true).
  const auto bare_id = register_sensor_watcher(loop, bare_topic);

  std::optional<std::int32_t> latched_value;
  auto on_latched = [&](const Context&, std::span<const std::byte> bytes) {
    ASSERT_EQ(bytes.size(), sizeof(EventsTest::SensorMessage));
    EventsTest::SensorMessage msg{};
    std::memcpy(&msg, bytes.data(), sizeof(msg));
    latched_value = msg.sensor_id();
  };
  const auto latched_id = loop.register_watcher(
      latched_topic, sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_latched),
      /*latest_only=*/true);

  std::uint64_t bare_events_at_timer = 0;
  std::uint64_t bare_seq_at_timer = 0;
  std::uint64_t bare_dropped_at_timer = 0;
  std::optional<std::int32_t> latched_at_timer;
  auto on_timer = [&](const Context&) {
    bare_events_at_timer = loop.source_counters()[bare_id].events.load();
    bare_seq_at_timer = loop.source_counters()[bare_id].sequence.load();
    bare_dropped_at_timer = loop.source_counters()[bare_id].dropped.load();
    latched_at_timer = latched_value;
    loop.exit();
  };
  const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
  loop.arm_timer(timer_id, loop.monotonic_now() + 2ms, Duration::zero());

  SensorWriter bare_writer{bare_topic};
  SensorWriter latched_writer{latched_topic};
  ASSERT_TRUE(bare_writer.publish(10));
  ASSERT_TRUE(bare_writer.publish(11));
  ASSERT_TRUE(latched_writer.publish(20));
  ASSERT_TRUE(latched_writer.publish(21));

  loop.run_for(kHangBound);  // Bound only; on_timer exits.

  EXPECT_EQ(loop.activity().drains, 1u);
  EXPECT_EQ(bare_events_at_timer, 1u);
  EXPECT_EQ(bare_seq_at_timer, 1u);
  EXPECT_EQ(bare_dropped_at_timer, 1u);
  ASSERT_TRUE(latched_at_timer.has_value());
  EXPECT_EQ(*latched_at_timer, 21);
  EXPECT_EQ(loop.source_counters()[latched_id].dropped.load(), 1u);
}

// Under Delivery::ON_PUBLISH, a new writer taking over a prompt topic wakes a
// sleeping loop to drain even before publishing any message, without waiting
// for the wake backstop.
// REQ-RT-02
TEST(RealtimeEventLoop, OnPublishWakesWhenAWriterTakesOverAPromptTopic) {
  const std::string pid = std::to_string(::getpid());
  const std::string prompt_topic = "/twkp_" + pid;
  const std::string quiet_topic = "/twkq_" + pid;

  RealtimeEventLoop<> loop{on_publish()};
  loop.set_prompt(register_sensor_watcher(loop, prompt_topic));

  bool woken_by_takeover = false;
  auto on_quiet = [&](const Context&) {
    woken_by_takeover = true;
    loop.exit();
  };
  register_sensor_watcher(loop, quiet_topic, make_thunk(&on_quiet));

  // First writer claims and releases the prompt topic cleanly, publishing
  // nothing. A waiting message on the quiet topic observes the takeover drain.
  { SensorWriter initial_writer{prompt_topic}; }
  SensorWriter quiet_writer{quiet_topic};
  ASSERT_TRUE(quiet_writer.publish(1));

  SharedMemoryPtr mapping{prompt_topic, sizeof(RTMSHeader)};
  const auto* header = static_cast<const RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  std::thread taker{[&] {
    if (!await([&] {
          return header->writer.waiters.load(std::memory_order_acquire) != 0;
        })) {
      return;
    }
    // Constructing a publisher claims the writer slot and calls
    // wake_all_readers() without writing any message.
    SensorWriter takeover{prompt_topic};
    (void)takeover;
  }};

  const MonotonicTime start = Poller::now();
  loop.run_for(kHangBound);  // Bound only; on_quiet exits on takeover drain.
  const Duration elapsed = Poller::now() - start;
  taker.join();

  EXPECT_TRUE(woken_by_takeover)
      << "writer takeover did not wake the sleeping ON_PUBLISH loop";
  EXPECT_EQ(loop.activity().drains, 1u);
  EXPECT_EQ(loop.activity().wakeups, 1u);
  EXPECT_LT(elapsed, Duration{5s});
}

// A timer that becomes due during consecutive post-timer or post-wake backlog
// drains runs between capped drains instead of being starved by an unbounded
// backlog loop, across BEFORE_TIMERS at-drain, ON_PUBLISH at-drain, and
// ON_PUBLISH waking delivery, and all remaining backlog drains finish without
// sleeping for a far-future timer.
// REQ-RT-02
TEST(RealtimeEventLoop, DueTimerRunsBetweenConsecutivePostTimerBacklogDrains) {
  constexpr std::size_t kSlots = 64;
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMaxPasses = (kSlots - 1) / kCap + 2;  // 5 passes
  constexpr std::size_t kPostTimerMessages = 2 * kCap;         // 32 msgs

  struct Case {
    const char* name;
    Delivery delivery;
    bool prompt_data;
    std::size_t arm_on_msg;
    std::size_t expected_drains_at_timer;
  };
  const Case cases[] = {
      {"before_timers", Delivery::BEFORE_TIMERS, false, kMaxPasses * kCap + 1,
       2 * kMaxPasses + 1},
      {"on_publish_at_drain", Delivery::ON_PUBLISH, false, kCap + 1,
       kMaxPasses + 2},
      {"on_publish_waking", Delivery::ON_PUBLISH, true, 1, kMaxPasses + 1},
  };

  const std::string pid = std::to_string(::getpid());
  int index = 0;
  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    const std::string suffix = std::to_string(index++);
    const std::string data_topic = "/tbtbq_" + pid + "_" + suffix;
    const std::string wake_topic = "/tbtbw_" + pid + "_" + suffix;
    const std::size_t expected_at_timer = c.expected_drains_at_timer * kCap;
    const std::size_t expected_total = expected_at_timer + kPostTimerMessages;
    const std::size_t safety_cap = expected_total + 64;

    RealtimeEventLoop<>::Options options = on_publish();
    options.slots = kSlots;
    options.max_messages_per_tick = kCap;
    options.delivery = c.delivery;

    RealtimeEventLoop<> loop{options};
    std::optional<RTMSQueue> data_pub;
    std::uint16_t mid_timer_id = 0;

    bool mid_timer_fired = false;
    bool far_timer_fired = false;
    std::size_t delivered = 0;
    std::size_t delivered_at_timer = 0;
    std::uint64_t drains_at_timer = 0;

    auto on_data = [&](const Context& context) {
      ++delivered;
      if (delivered == c.arm_on_msg) {
        loop.arm_timer(mid_timer_id, context.now, Duration::zero());
      }
      if (!mid_timer_fired && delivered < safety_cap) {
        const EventsTest::SensorMessage next{
            static_cast<std::int32_t>(delivered), 0.0F, 0.0F};
        ASSERT_EQ(data_pub->write(std::as_bytes(
                      std::span<const EventsTest::SensorMessage, 1>{&next, 1})),
                  WriteResult::SUCCESS);
      }
      if (mid_timer_fired && delivered == expected_total) {
        loop.exit();
      }
    };
    auto on_mid_timer = [&](const Context&) {
      mid_timer_fired = true;
      delivered_at_timer = delivered;
      drains_at_timer = loop.activity().drains;
      if (delivered > expected_at_timer) {
        loop.exit();
      }
    };
    auto on_far_timer = [&](const Context&) {
      far_timer_fired = true;
      loop.exit();
    };

    const auto data_id =
        register_sensor_watcher(loop, data_topic, make_thunk(&on_data));
    if (c.delivery == Delivery::ON_PUBLISH) {
      if (c.prompt_data) {
        loop.set_prompt(data_id);
      } else {
        loop.set_prompt(register_sensor_watcher(loop, wake_topic));
      }
    }
    if (c.delivery == Delivery::BEFORE_TIMERS) {
      const auto start_id = loop.register_timer("start", Thunk{});
      loop.arm_timer(start_id, loop.monotonic_now(), Duration::zero());
    }
    mid_timer_id =
        loop.register_timer("due_mid_backlog", make_thunk(&on_mid_timer));
    const auto far_id =
        loop.register_timer("far_guard", make_thunk(&on_far_timer));
    loop.arm_timer(far_id, loop.monotonic_now() + 10s, Duration::zero());

    data_pub.emplace(data_topic, sizeof(EventsTest::SensorMessage),
                     alignof(EventsTest::SensorMessage),
                     talos::schema::Of<EventsTest::SensorMessage>(), kSlots,
                     RTMSOptions{.publisher = true});
    for (std::size_t i = 0; i < kPostTimerMessages; ++i) {
      const EventsTest::SensorMessage seed{static_cast<std::int32_t>(i), 0.0F,
                                           0.0F};
      ASSERT_EQ(data_pub->write(std::as_bytes(
                    std::span<const EventsTest::SensorMessage, 1>{&seed, 1})),
                WriteResult::SUCCESS);
    }
    std::optional<RTMSQueue> wake_pub;
    if (c.delivery == Delivery::ON_PUBLISH && !c.prompt_data) {
      wake_pub.emplace(wake_topic, sizeof(EventsTest::SensorMessage),
                       alignof(EventsTest::SensorMessage),
                       talos::schema::Of<EventsTest::SensorMessage>(), kSlots,
                       RTMSOptions{.publisher = true});
      const EventsTest::SensorMessage trigger{0, 0.0F, 0.0F};
      ASSERT_EQ(
          wake_pub->write(std::as_bytes(
              std::span<const EventsTest::SensorMessage, 1>{&trigger, 1})),
          WriteResult::SUCCESS);
    }

    loop.run_for(kHangBound);  // Bound only; exits at expected_total.

    EXPECT_TRUE(mid_timer_fired);
    EXPECT_FALSE(far_timer_fired);
    EXPECT_EQ(delivered_at_timer, expected_at_timer)
        << "due timer was starved across consecutive backlog drains";
    EXPECT_EQ(drains_at_timer, c.expected_drains_at_timer);
    EXPECT_EQ(delivered, expected_total);
    EXPECT_EQ(loop.activity().drains, c.expected_drains_at_timer + 2);
    EXPECT_EQ(loop.activity().wakeups, 0u);
  }
}

// wake_backstop applies only while waiting on a prompt watcher under
// ON_PUBLISH: BEFORE_TIMERS and ON_PUBLISH with only quiet watchers sleep
// straight to their next timer without backstop wakeups or drains.
// REQ-RT-02
TEST(RealtimeEventLoop, BackstopDoesNotWakeBeforeTimersOrQuietOnlyOnPublish) {
  const std::string pid = std::to_string(::getpid());
  int index = 0;
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    RealtimeEventLoop<>::Options options;
    options.delivery = delivery;
    options.wake_backstop = 20ms;
    RealtimeEventLoop<> loop{options};
    register_sensor_watcher(loop,
                            "/tnbs_" + pid + "_" + std::to_string(index++));

    bool fired = false;
    auto on_timer = [&](const Context&) {
      fired = true;
      loop.exit();
    };
    const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, loop.monotonic_now() + 100ms, Duration::zero());

    loop.run_for(kHangBound);  // Bound only; timer exits at 100 ms.

    EXPECT_TRUE(fired);
    EXPECT_EQ(loop.activity().drains, 1u);
    EXPECT_LE(loop.activity().wakeups, 2u);
  }
}

// Under ON_PUBLISH, when a quiet sequence watcher's cap triggers an immediate
// backlog drain alongside a concurrent prompt watcher's remaining backlog, the
// prompt watcher keeps publish-time event_time (preserving latency()) while the
// quiet watcher keeps drain time.
// REQ-RT-19
// REQ-RT-02
TEST(RealtimeEventLoop,
     QuietBacklogPreservesPublishEventTimeForConcurrentPromptBacklog) {
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMessages = 2 * kCap;
  const std::string pid = std::to_string(::getpid());
  const std::string quiet_topic = "/tbwq_" + pid;
  const std::string prompt_topic = "/tbwp_" + pid;

  RealtimeEventLoop<>::Options options = on_publish();
  options.max_messages_per_tick = kCap;
  RealtimeEventLoop<> loop{options};

  std::vector<Context> quiet;
  std::vector<Context> prompt;
  auto maybe_exit = [&] {
    if (quiet.size() == kMessages && prompt.size() == kMessages) {
      loop.exit();
    }
  };
  auto on_quiet = [&](const Context& context) {
    quiet.push_back(context);
    maybe_exit();
  };
  auto on_prompt = [&](const Context& context) {
    prompt.push_back(context);
    maybe_exit();
  };

  register_sensor_watcher(loop, quiet_topic, make_thunk(&on_quiet));
  const auto prompt_id =
      register_sensor_watcher(loop, prompt_topic, make_thunk(&on_prompt));
  loop.set_prompt(prompt_id);

  RTMSQueue quiet_pub{quiet_topic,
                      sizeof(EventsTest::SensorMessage),
                      alignof(EventsTest::SensorMessage),
                      talos::schema::Of<EventsTest::SensorMessage>(),
                      MAX_SLOTS,
                      RTMSOptions{.publisher = true}};
  RTMSQueue prompt_pub{prompt_topic,
                       sizeof(EventsTest::SensorMessage),
                       alignof(EventsTest::SensorMessage),
                       talos::schema::Of<EventsTest::SensorMessage>(),
                       MAX_SLOTS,
                       RTMSOptions{.publisher = true}};

  const MonotonicTime t0 = Poller::now();
  const MonotonicTime published = t0 - 50ms;
  for (std::size_t i = 0; i < kMessages; ++i) {
    const EventsTest::SensorMessage msg{static_cast<std::int32_t>(i), 0.0F,
                                        0.0F};
    const auto bytes =
        std::as_bytes(std::span<const EventsTest::SensorMessage, 1>{&msg, 1});
    ASSERT_EQ(quiet_pub.write(bytes, published.nanos()), WriteResult::SUCCESS);
    ASSERT_EQ(prompt_pub.write(bytes, published.nanos()), WriteResult::SUCCESS);
  }

  loop.run_for(kHangBound);  // Bound only; exits once all 32 of each drain.

  ASSERT_EQ(quiet.size(), kMessages);
  ASSERT_EQ(prompt.size(), kMessages);
  EXPECT_EQ(loop.activity().drains, 2u);
  EXPECT_EQ(loop.activity().wakeups, 0u);
  for (std::size_t i = 0; i < kMessages; ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(prompt[i].publish_time, published);
    EXPECT_EQ(prompt[i].event_time, published);
    EXPECT_GE(prompt[i].latency(), 50ms);
    EXPECT_EQ(quiet[i].publish_time, published);
    EXPECT_GE(quiet[i].event_time, t0);
    EXPECT_GE(quiet[i].now, quiet[i].event_time);
  }
  EXPECT_GE(loop.source_counters()[prompt_id].max_latency_ns.load(),
            Duration{50ms}.count());
}

// Calling run/run_for/run_until from a second thread while the loop is blocked
// in wait_until() (not inside any callback) must be rejected by RunScope
// without disturbing the running loop's in_run_ guard.
// REQ-RT-04
TEST(RealtimeEventLoop, ConcurrentRunFromAnotherThreadThrowsWhileBlocked) {
  RealtimeEventLoop<> loop;
  loop.set_delivery(Delivery::BEFORE_TIMERS);
  const auto timer_id = loop.register_timer("idle", Thunk{});

  std::thread runner{[&] { loop.run_for(kHangBound); }};
  ASSERT_TRUE(await([&] { return loop.running(); }))
      << "loop never entered run";

  EXPECT_THROW(loop.run(), std::logic_error);
  EXPECT_THROW(loop.run_for(1ms), std::logic_error);
  EXPECT_THROW(loop.run_until(Poller::now() + 1ms), std::logic_error);
  // Rejected concurrent run must leave in_run_ active so cross-thread timer
  // mutations are still refused.
  EXPECT_THROW(loop.arm_timer(timer_id, Poller::now() + 1ms, 1ms),
               std::logic_error);
  EXPECT_THROW(loop.disarm_timer(timer_id), std::logic_error);

  loop.exit();
  runner.join();
}

}  // namespace
}  // namespace talos::event
