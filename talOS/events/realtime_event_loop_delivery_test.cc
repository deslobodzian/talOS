#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/realtime_event_loop_test_support.h"
#include "talOS/events/test_robot.h"
#include "talOS/ipc/publisher.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"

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

}  // namespace
}  // namespace talos::event
