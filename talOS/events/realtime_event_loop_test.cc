#include "talOS/events/realtime_event_loop.h"

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/realtime_event_loop_test_support.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/ipc/publisher.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using realtime_test::await;
using realtime_test::kHangBound;
using realtime_test::on_publish;
using realtime_test::realtime_topics;
using realtime_test::register_sensor_watcher;
using realtime_test::SensorWriter;
using testing::TestRobot;
using testing::Topics;

std::string temp_path(std::string_view name) {
  return ::testing::TempDir() + "/talos_rt_" + std::string{name} + "_" +
         std::to_string(::getpid()) + ".tlog";
}

using RecordingLoop = RealtimeEventLoop<log::LogWriter>;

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

  // Both logs must decode to bit-identical record streams and manifests
  // (compressed v9 block boundaries may differ between a wall-clock realtime
  // run flushing every 10 ms and a fast synchronous replay).
  {
    log::LogReader orig_reader{path};
    log::LogReader repl_reader{replayed_path};
    EXPECT_EQ(orig_reader.start_time(), repl_reader.start_time());
    const auto orig_entries = orig_reader.manifest_entries();
    const auto repl_entries = repl_reader.manifest_entries();
    ASSERT_EQ(orig_entries.size(), repl_entries.size());
    for (std::size_t i = 0; i < orig_entries.size(); ++i) {
      EXPECT_EQ(std::memcmp(&orig_entries[i], &repl_entries[i],
                            sizeof(log::ManifestEntry)),
                0);
    }
    log::LogReader::Record orig_rec;
    log::LogReader::Record repl_rec;
    std::size_t count = 0;
    while (orig_reader.next(orig_rec)) {
      ASSERT_TRUE(repl_reader.next(repl_rec)) << "at record " << count;
      EXPECT_EQ(std::memcmp(&orig_rec.header, &repl_rec.header,
                            sizeof(log::RecordHeader)),
                0)
          << "at record " << count;
      EXPECT_EQ(orig_rec.payload.size(), repl_rec.payload.size())
          << "at record " << count;
      if (!orig_rec.payload.empty() &&
          orig_rec.payload.size() == repl_rec.payload.size()) {
        EXPECT_EQ(std::memcmp(orig_rec.payload.data(), repl_rec.payload.data(),
                              orig_rec.payload.size()),
                  0)
            << "at record " << count;
      }
      ++count;
    }
    EXPECT_FALSE(repl_reader.next(repl_rec));
    EXPECT_GT(count, 0u);
    EXPECT_TRUE(orig_reader.damage().clean());
    EXPECT_TRUE(repl_reader.damage().clean());
  }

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

// REQ-RT-06, REQ-RT-03: SourceCounters are 128 B cache-line aligned, record
// handler execution duration (last_exec_ns / max_exec_ns) using the loop clock,
// and count timer overruns in timer_overrun_count separately from RTMS drops.
TEST(RealtimeEventLoop,
     SourceCountersAlignedAndTrackHandlerExecNsAndTimerOverruns) {
  static_assert(alignof(SourceCounters) == kSourceCountersAlignBytes);
  static_assert(sizeof(SourceCounters) == kSourceCountersAlignBytes);

  static thread_local MonotonicTime fake_now{};
  fake_now = MonotonicTime::from_nanos(1'000'000'000);

  RealtimeEventLoop<>::Options options;
  options.delivery = Delivery::BEFORE_TIMERS;
  options.now = [] { return fake_now; };
  RealtimeEventLoop<> loop{options};

  constexpr Duration kPeriod = 5ms;
  constexpr Duration kOverrunWork = 22ms;
  constexpr Duration kFastWork = 400us;
  constexpr Duration kProbeWork = 1200us;
  std::size_t firings = 0;
  std::uint64_t expected_overruns = 0;
  auto on_probe = [&](const Context&) { fake_now += kProbeWork; };
  auto on_timer = [&](const Context& context) {
    if (context.sequence > 1) {
      expected_overruns += context.sequence - 1;
    }
    ++firings;
    if (firings == 1) {
      fake_now += kOverrunWork;
      return;
    }
    fake_now += kFastWork;
    loop.exit();
  };

  const std::string topic = "/ev_exec_overrun";
  ::shm_unlink(ShmObjectName(topic).c_str());
  const std::uint16_t probe_id =
      loop.register_timer("probe", make_thunk(&on_probe));
  const std::uint16_t timer_id =
      loop.register_timer("ctrl", make_thunk(&on_timer));
  const std::uint16_t watcher_id = register_sensor_watcher(loop, topic);
  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(probe_id, origin, Duration::zero());
  loop.arm_timer(timer_id, origin + 1ms, kPeriod);

  loop.run_until(origin + 1s);

  ASSERT_EQ(firings, 2u);
  const SourceCounters* counters = loop.source_counters();
  ASSERT_NE(counters, nullptr);
  EXPECT_EQ(reinterpret_cast<std::uintptr_t>(&counters[timer_id]) -
                reinterpret_cast<std::uintptr_t>(&counters[probe_id]),
            kSourceCountersAlignBytes);
  EXPECT_EQ(reinterpret_cast<std::uintptr_t>(&counters[watcher_id]) -
                reinterpret_cast<std::uintptr_t>(&counters[timer_id]),
            kSourceCountersAlignBytes);
  EXPECT_EQ(counters[probe_id].last_exec_ns.load(), kProbeWork.count());
  EXPECT_EQ(counters[probe_id].max_exec_ns.load(), kProbeWork.count());
  EXPECT_EQ(counters[probe_id].timer_overrun_count.load(), 0u);
  EXPECT_EQ(counters[timer_id].last_exec_ns.load(), kFastWork.count());
  EXPECT_EQ(counters[timer_id].max_exec_ns.load(), kOverrunWork.count());
  EXPECT_EQ(expected_overruns, 3u);
  EXPECT_EQ(counters[timer_id].timer_overrun_count.load(), expected_overruns);
  EXPECT_EQ(counters[timer_id].dropped.load(), expected_overruns);
  EXPECT_EQ(counters[watcher_id].timer_overrun_count.load(), 0u);
}

// REQ-RT-12: ReadResult::TORN counts actual overwritten frames
// (head - reader.sequence) instead of 1 and advances the reader cursor cleanly
// so subsequent reads do not double-count those skipped frames.
TEST(RealtimeEventLoop,
     TornReadCountsActualOverwrittenFramesAndAdvancesCursor) {
  constexpr std::size_t kTornSlots = 2;
  constexpr std::size_t kPayloadWords = 4096;
  constexpr std::uint64_t kWarmupFrames = 100;
  constexpr int kMaxTornTicks = 2000;
  struct LargePayload {
    std::array<std::uint64_t, kPayloadWords> words{};
  };
  const talos::schema::Identity kLargeSchema{"test.TornLargePayload",
                                             0x544F524E0001ULL};
  const std::string topic = "/ev_torn_drop";
  ::shm_unlink(ShmObjectName(topic).c_str());

  static thread_local MonotonicTime fake_now{};
  fake_now = MonotonicTime::from_nanos(1'000'000'000);

  RealtimeEventLoop<>::Options options;
  options.slots = kTornSlots;
  options.delivery = Delivery::BEFORE_TIMERS;
  options.now = [] { return fake_now; };
  RealtimeEventLoop<> loop{options};

  std::vector<Context> delivered;
  std::uint64_t delivered_dropped_sum = 0;
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
    delivered_dropped_sum += context.dropped;
  };
  const std::uint16_t watcher_id =
      loop.register_watcher(topic, sizeof(LargePayload), alignof(LargePayload),
                            kLargeSchema, make_thunk(&on_message));

  RTMSQueue publisher{
      topic,
      sizeof(LargePayload),
      alignof(LargePayload),
      kLargeSchema,
      kTornSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  SharedMemoryPtr mapping{topic, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  std::atomic<bool> stop_spin{false};
  std::thread spinner;
  bool spinning = false;
  bool clean_published = false;
  int ticks = 0;
  std::uint64_t torn_drops = 0;
  std::uint64_t clean_sequence = 0;

  auto on_tick = [&](const Context&) {
    ++ticks;
    fake_now += 1ms;
    if (!spinning && !clean_published) {
      spinning = true;
      spinner = std::thread{[header, &stop_spin] {
        while (!stop_spin.load(std::memory_order_relaxed)) {
          header->writer.sequence.fetch_add(kTornSlots,
                                            std::memory_order_release);
        }
      }};
      ASSERT_TRUE(await([header] {
        return header->writer.sequence.load(std::memory_order_acquire) >=
               kWarmupFrames;
      }));
      return;
    }
    if (spinning) {
      const std::uint64_t total_dropped =
          loop.source_counters()[watcher_id].dropped.load();
      if (total_dropped > delivered_dropped_sum) {
        torn_drops = total_dropped - delivered_dropped_sum;
        stop_spin.store(true, std::memory_order_relaxed);
        spinner.join();
        spinning = false;

        LargePayload clean{};
        clean.words[0] = 0xCAFEBABEULL;
        const WriteStatus status =
            publisher.write(std::as_bytes(std::span{&clean, 1}));
        ASSERT_EQ(status.result, WriteResult::SUCCESS);
        clean_sequence = status.sequence;
        clean_published = true;
      } else if (ticks >= kMaxTornTicks) {
        stop_spin.store(true, std::memory_order_relaxed);
        spinner.join();
        spinning = false;
        loop.exit();
      } else {
        std::this_thread::yield();
      }
      return;
    }
    loop.exit();
  };

  const std::uint16_t tick_id =
      loop.register_timer("tick", make_thunk(&on_tick));
  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(tick_id, origin, 1ms);
  loop.run_until(origin + 1s);
  if (spinner.joinable()) {
    stop_spin.store(true, std::memory_order_relaxed);
    spinner.join();
  }

  ASSERT_TRUE(clean_published) << "ReadResult::TORN never triggered";
  EXPECT_GT(torn_drops, 1u)
      << "TORN should count actual overwritten frames, not hardcoded 1";
  ASSERT_FALSE(delivered.empty());
  EXPECT_EQ(delivered.back().sequence, clean_sequence);
  // Every sequence in [0, clean_sequence] is accounted for exactly once:
  // no under-counting on TORN and no double-counting on the next OK read.
  EXPECT_EQ(
      loop.source_counters()[watcher_id].dropped.load() + delivered.size(),
      clean_sequence + 1);
}

// REQ-RT-12, REQ-OPS-17: when rejoin() cannot claim a reader slot because all
// MAX_READERS slots are occupied, the loop increments rejoin_failures and logs
// a rate-limited stderr warning rather than silently skipping forever, then
// recovers once a slot frees.
TEST(RealtimeEventLoop,
     RejoinFailureIncrementsCounterLogsRateLimitedWarningAndRecovers) {
  const std::string topic = "/ev_rejoin_full";
  ::shm_unlink(ShmObjectName(topic).c_str());

  static thread_local MonotonicTime fake_now{};
  fake_now = MonotonicTime::from_nanos(1'000'000'000);

  RealtimeEventLoop<>::Options options;
  options.delivery = Delivery::BEFORE_TIMERS;
  options.now = [] { return fake_now; };
  RealtimeEventLoop<> loop{options};

  std::vector<Context> delivered;
  auto on_message = [&](const Context& context) {
    delivered.push_back(context);
  };
  const std::uint16_t watcher_id =
      register_sensor_watcher(loop, topic, make_thunk(&on_message));

  RTMSQueue keeper{
      topic,
      sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(),
      MAX_SLOTS,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  SharedMemoryPtr mapping{topic, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  const auto publish = [&keeper](int value) {
    const EventsTest::SensorMessage message{value, 0.0F, 0.0F};
    return keeper.write(std::as_bytes(std::span{&message, 1})) ==
           WriteResult::SUCCESS;
  };
  ASSERT_TRUE(publish(0));

  std::vector<std::size_t> held_slots;
  std::size_t displaced_slot = MAX_READERS;
  int step = 0;
  std::uint64_t failures_while_full = 0;
  std::string captured_stderr;

  auto on_tick = [&](const Context&) {
    ++step;
    fake_now += 1ms;
    if (step == 1) {
      ::testing::internal::CaptureStderr();
      // Mark the watcher's slot CLAIMING by this live process so holds_reader()
      // reports INACTIVE (ACTIVE != CLAIMING) while reclaim_dead_readers()
      // leaves it occupied, then fill every remaining slot via keeper.
      for (std::size_t i = 0; i < MAX_READERS; ++i) {
        const std::uint64_t word =
            header->readers[i].state.load(std::memory_order_acquire);
        if (word != 0) {
          displaced_slot = i;
          const std::uint64_t claiming =
              (word & ~std::uint64_t{3}) |
              static_cast<std::uint64_t>(ReaderState::CLAIMING);
          header->readers[i].state.store(claiming, std::memory_order_release);
        }
      }
      ASSERT_LT(displaced_slot, MAX_READERS);
      for (std::size_t i = 1; i < MAX_READERS; ++i) {
        const auto slot = keeper.register_reader();
        ASSERT_TRUE(slot.has_value());
        held_slots.push_back(*slot);
      }
      ASSERT_TRUE(publish(1));
      ASSERT_TRUE(publish(2));
      return;
    }
    if (step == 4) {
      failures_while_full =
          loop.source_counters()[watcher_id].rejoin_failures.load();
      captured_stderr = ::testing::internal::GetCapturedStderr();
      keeper.release_reader(held_slots.back());
      held_slots.pop_back();
      return;
    }
    if (step == 5) {
      ASSERT_TRUE(publish(3));
      return;
    }
    if (step >= 6) {
      loop.exit();
    }
  };

  const std::uint16_t tick_id =
      loop.register_timer("tick", make_thunk(&on_tick));
  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(tick_id, origin, 1ms);
  loop.run_until(origin + 1s);

  if (displaced_slot < MAX_READERS) {
    header->readers[displaced_slot].state.store(0, std::memory_order_release);
  }
  for (const std::size_t slot : held_slots) {
    keeper.release_reader(slot);
  }

  EXPECT_GE(failures_while_full, 3u);
  const std::size_t first_warn = captured_stderr.find(topic);
  EXPECT_NE(first_warn, std::string::npos) << captured_stderr;
  // Rate-limited: only the first failure logs within the first few attempts.
  if (first_warn != std::string::npos) {
    EXPECT_EQ(captured_stderr.find(topic, first_warn + topic.size()),
              std::string::npos)
        << "rejoin warning was not rate-limited:\n"
        << captured_stderr;
  }
  ASSERT_EQ(delivered.size(), 2u);
  EXPECT_EQ(delivered[0].sequence, 0u);
  EXPECT_EQ(delivered[1].sequence, 3u);
  EXPECT_EQ(delivered[1].dropped, 2u);
}

}  // namespace
}  // namespace talos::event
