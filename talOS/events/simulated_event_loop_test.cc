#include "talOS/events/simulated_event_loop.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/test_robot.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using testing::TestRobot;
using testing::Topics;

Topics simulated_topics() {
  return Topics{"/sim/sensor", "/sim/setpoint", "/sim/command"};
}

TEST(SimulatedEventLoop, RegistrationAfterRunIsRejected) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  TestRobot<SimulatedEventLoop<>> robot{loop, simulated_topics(), 1.0F};

  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);
  loop.run_for(5ms);

  EXPECT_THROW(loop.register_timer("late", Thunk{}), RegistrationError);
}

// The simulated loop is quiescent between run_for calls, so the harness may
// re-arm a timer there in the same way it injects a message: it is the outside
// world acting, not the program, and only the resulting firings are recorded.
TEST(SimulatedEventLoop, StepsAllowTimerChangesBetweenRuns) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  TestRobot<SimulatedEventLoop<>> robot{loop, simulated_topics(), 1.0F};

  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);
  loop.run_for(5ms);
  EXPECT_EQ(robot.control_count(), 5u);

  // Slow the timer down from outside, then step again.
  robot.control_timer().setup_periodic(loop.monotonic_now() + 2ms, 2ms);
  loop.run_for(10ms);
  EXPECT_EQ(robot.control_count(), 10u);

  robot.control_timer().disable();
  loop.run_for(10ms);
  EXPECT_EQ(robot.control_count(), 10u);
}

// A timer change from another thread has no reproducible position in the log
// and races the scheduler, so it is refused rather than silently accepted.
// REQ-RT-04
TEST(SimulatedEventLoop, TimerChangeFromAHandlerlessThreadDuringRunIsRejected) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};

  std::optional<std::logic_error> caught_arm;
  std::optional<std::logic_error> caught_disarm;
  std::uint16_t id = 0;
  auto handler = [&](const Context&) {
    std::thread other{[&] {
      try {
        loop.arm_timer(id, loop.monotonic_now() + 1ms, 1ms);
      } catch (const std::logic_error& error) {
        caught_arm.emplace(error);
      }
      try {
        loop.disarm_timer(id);
      } catch (const std::logic_error& error) {
        caught_disarm.emplace(error);
      }
    }};
    other.join();
    loop.exit();
  };

  id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, MonotonicTime::from_nanos(1'000'000), 1ms);
  loop.run_for(5ms);

  EXPECT_TRUE(caught_arm.has_value()) << "arm_timer did not throw logic_error";
  EXPECT_TRUE(caught_disarm.has_value())
      << "disarm_timer did not throw logic_error";
}

// REQ-RT-02
TEST(SimulatedEventLoop, LatestSkipsBacklogButCallbacksKeepCappedSequence) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  std::vector<Context> latest;
  std::vector<std::int64_t> ordered;
  auto on_latest = [&](const Context& context) { latest.push_back(context); };
  auto on_message = [&](const Context&, std::span<const std::byte> bytes) {
    const auto* message =
        reinterpret_cast<const EventsTest::SensorMessage*>(bytes.data());
    ordered.push_back(message->sensor_id());
  };
  const auto schema = talos::schema::Of<EventsTest::SensorMessage>();
  const auto latest_id = loop.register_watcher(
      "/backlog", sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage), schema, make_thunk(&on_latest), true);
  loop.register_watcher("/backlog", sizeof(EventsTest::SensorMessage),
                        alignof(EventsTest::SensorMessage), schema,
                        make_thunk(&on_message));
  loop.run_for(10ms);
  for (int i = 0; i < 130; ++i) {
    loop.inject("/backlog", EventsTest::SensorMessage{i, 0.0F, 0.0F});
  }

  loop.run_for(1ms);
  ASSERT_EQ(latest.size(), 1u);
  EXPECT_EQ(latest.front().sequence, 129u);
  EXPECT_EQ(latest.front().dropped, 129u);
  EXPECT_EQ(latest.front().now - latest.front().publish_time, 1ms);
  EXPECT_EQ(loop.source_counters()[latest_id].dropped.load(), 129u);
  ASSERT_EQ(ordered.size(), 64u);
  loop.run_for(1ms);
  EXPECT_EQ(ordered.size(), 128u);
  loop.run_for(1ms);
  ASSERT_EQ(ordered.size(), 130u);
  EXPECT_EQ(latest.size(), 1u);
  for (int i = 0; i < 130; ++i) EXPECT_EQ(ordered[i], i);
}

// Loops sharing an environment may be stepped to different times. A drain
// delivers only what was published by the loop's own now: a latest-only
// watcher takes the newest visible message (the skipped ones count as
// dropped), an ordered one stops at the first message from its future.
TEST(SimulatedEventLoop, DrainNeverDeliversAPublicationFromTheFuture) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> ahead{environment};
  SimulatedEventLoop<> behind{environment};
  std::vector<Context> latest;
  std::vector<Context> ordered;
  auto on_latest = [&](const Context& context) { latest.push_back(context); };
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    ordered.push_back(context);
  };
  const auto schema = talos::schema::Of<EventsTest::SensorMessage>();
  const auto latest_id = behind.register_watcher(
      "/future", sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage), schema, make_thunk(&on_latest), true);
  behind.register_watcher("/future", sizeof(EventsTest::SensorMessage),
                          alignof(EventsTest::SensorMessage), schema,
                          make_thunk(&on_message));

  const MonotonicTime origin{};
  ahead.run_until(origin + 1ms);
  ahead.inject("/future", EventsTest::SensorMessage{0, 0.0F, 0.0F});
  ahead.inject("/future", EventsTest::SensorMessage{1, 0.0F, 0.0F});
  ahead.run_until(origin + 3ms);
  ahead.inject("/future", EventsTest::SensorMessage{2, 0.0F, 0.0F});

  behind.run_until(origin + 2ms);
  ASSERT_EQ(latest.size(), 1u);
  EXPECT_EQ(latest[0].sequence, 1u);
  EXPECT_EQ(latest[0].dropped, 1u);
  EXPECT_EQ(latest[0].now, origin + 1ms);
  ASSERT_EQ(ordered.size(), 2u);
  EXPECT_EQ(ordered[1].sequence, 1u);
  for (const Context& context : ordered) {
    EXPECT_LE(context.publish_time, context.now);
  }

  behind.run_until(origin + 3ms);
  ASSERT_EQ(latest.size(), 2u);
  EXPECT_EQ(latest[1].sequence, 2u);
  EXPECT_EQ(latest[1].dropped, 0u);
  EXPECT_EQ(latest[1].now, latest[1].publish_time);
  ASSERT_EQ(ordered.size(), 3u);
  EXPECT_EQ(ordered[2].sequence, 2u);
  EXPECT_EQ(ordered[2].dropped, 0u);
  EXPECT_EQ(behind.source_counters()[latest_id].dropped.load(), 1u);
}

TEST(SimulatedEventLoop, OverflowMatchesRtmsRetainedWindowAndDropCounts) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  std::vector<Context> received;
  std::vector<std::int64_t> values;
  auto on_message = [&](const Context& context,
                        std::span<const std::byte> bytes) {
    received.push_back(context);
    values.push_back(
        reinterpret_cast<const EventsTest::SensorMessage*>(bytes.data())
            ->sensor_id());
  };
  const auto id = loop.register_watcher(
      "/overflow", sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_message));
  constexpr std::size_t count = MAX_SLOTS + 100;
  for (std::size_t i = 0; i < count; ++i) {
    loop.inject("/overflow",
                EventsTest::SensorMessage{static_cast<std::int32_t>(i), 0, 0});
  }
  loop.run_for(1ms);
  ASSERT_EQ(received.size(), 64u);
  EXPECT_EQ(received.front().sequence, 101u);
  EXPECT_EQ(received.front().dropped, 101u);
  EXPECT_EQ(loop.source_counters()[id].dropped.load(), 101u);
  loop.run_for(20ms);
  ASSERT_EQ(values.size(), MAX_SLOTS - 1);
  for (std::size_t i = 0; i < values.size(); ++i) {
    EXPECT_EQ(values[i], static_cast<std::int64_t>(i + 101));
    EXPECT_EQ(received[i].publish_time, MonotonicTime{});
    if (i != 0) {
      EXPECT_EQ(received[i].dropped, 0u);
    }
  }
  auto& channel =
      environment.channel("/overflow", sizeof(EventsTest::SensorMessage));
  EXPECT_THROW(channel.publish_time(100), std::out_of_range);
}

// Input replay's channel hook (detail::InputReplayAccess::skip_to): the
// next publication takes the sequence given, and every one before it is
// unreadable, as lapped messages are, so a sequence watcher behind them and
// a latest-value watcher each take that publication next and count what
// lies between as dropped, as RTMS counts a lapped reader's. Going back is
// refused; the next sequence itself changes nothing.
// REQ-OPS-14
TEST(SimulatedEventLoop, SkippingATopicsSequenceDropsWhatLiesBetween) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  std::vector<Context> ordered;
  std::vector<Context> latest;
  auto on_ordered = [&](const Context& context, std::span<const std::byte>) {
    ordered.push_back(context);
  };
  auto on_latest = [&](const Context& context) { latest.push_back(context); };
  const auto schema = talos::schema::Of<EventsTest::SensorMessage>();
  const auto ordered_id = loop.register_watcher(
      "/skip", sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage), schema, make_thunk(&on_ordered));
  loop.register_watcher("/skip", sizeof(EventsTest::SensorMessage),
                        alignof(EventsTest::SensorMessage), schema,
                        make_thunk(&on_latest), /*latest_only=*/true);
  SimulatedChannel& channel =
      environment.channel("/skip", sizeof(EventsTest::SensorMessage));
  loop.run_for(1ms);
  for (int i = 0; i < 3; ++i) {
    loop.inject("/skip", EventsTest::SensorMessage{i, 0.0F, 0.0F});
  }
  loop.run_for(1ms);
  ASSERT_EQ(ordered.size(), 3U);
  ASSERT_EQ(latest.size(), 1U);

  // Sequence 3 is published but not yet read when the topic skips to 10.
  loop.inject("/skip", EventsTest::SensorMessage{3, 0.0F, 0.0F});
  detail::InputReplayAccess::skip_to(channel, 10);
  EXPECT_EQ(channel.next_sequence(), 10U);
  EXPECT_EQ(channel.oldest_sequence(), 10U);
  EXPECT_THROW(channel.publish_time(3), std::out_of_range);
  EXPECT_EQ(loop.inject("/skip", EventsTest::SensorMessage{10, 0.0F, 0.0F}),
            10U);
  loop.run_for(1ms);
  ASSERT_EQ(ordered.size(), 4U);
  EXPECT_EQ(ordered.back().sequence, 10U);
  EXPECT_EQ(ordered.back().dropped, 7U);
  EXPECT_EQ(loop.source_counters()[ordered_id].dropped.load(), 7U);
  ASSERT_EQ(latest.size(), 2U);
  EXPECT_EQ(latest.back().sequence, 10U);
  EXPECT_EQ(latest.back().dropped, 7U);

  EXPECT_THROW(detail::InputReplayAccess::skip_to(channel, 5),
               std::invalid_argument);
  detail::InputReplayAccess::skip_to(channel, 11);
  EXPECT_EQ(channel.oldest_sequence(), 10U);
  EXPECT_EQ(loop.inject("/skip", EventsTest::SensorMessage{11, 0.0F, 0.0F}),
            11U);
  loop.run_for(1ms);
  ASSERT_EQ(ordered.size(), 5U);
  EXPECT_EQ(ordered.back().dropped, 0U);
}

// Input replay's loop hooks (detail::InputReplayAccess::next_sequence and
// set_next_sequence): a watcher moved on takes its next message counting
// the ones from where it was put as dropped (sequence less that place), as
// a reader that attached there does; put past the topic's next publication
// it reads from there. Moving it back, or naming a source that is not a
// watcher, is refused.
// REQ-OPS-14
TEST(SimulatedEventLoop, AWatcherPutOnCountsDropsFromWhereItWasPut) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  std::vector<Context> latest;
  auto on_latest = [&](const Context& context) { latest.push_back(context); };
  const auto timer = loop.register_timer("tick", Thunk{});
  const auto id = loop.register_watcher(
      "/cursor", sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_latest),
      /*latest_only=*/true);
  loop.run_for(1ms);
  EXPECT_EQ(detail::InputReplayAccess::next_sequence(loop, id), 0U);
  for (int i = 0; i < 6; ++i) {
    loop.inject("/cursor", EventsTest::SensorMessage{i, 0.0F, 0.0F});
  }
  detail::InputReplayAccess::set_next_sequence(loop, id, 3);
  loop.run_for(1ms);
  ASSERT_EQ(latest.size(), 1U);
  EXPECT_EQ(latest.back().sequence, 5U);
  EXPECT_EQ(latest.back().dropped, 2U);
  EXPECT_EQ(detail::InputReplayAccess::next_sequence(loop, id), 6U);

  EXPECT_THROW(detail::InputReplayAccess::set_next_sequence(loop, id, 5),
               std::invalid_argument);
  EXPECT_THROW(detail::InputReplayAccess::set_next_sequence(loop, timer, 9),
               std::invalid_argument);
  EXPECT_THROW(detail::InputReplayAccess::next_sequence(loop, timer),
               std::invalid_argument);

  detail::InputReplayAccess::set_next_sequence(loop, id, 9);
  for (int i = 6; i < 11; ++i) {
    loop.inject("/cursor", EventsTest::SensorMessage{i, 0.0F, 0.0F});
  }
  loop.run_for(1ms);
  ASSERT_EQ(latest.size(), 2U);
  EXPECT_EQ(latest.back().sequence, 10U);
  EXPECT_EQ(latest.back().dropped, 1U);
}

// Input replay's timer hook (detail::InputReplayAccess::run_timers_found_at):
// a timer found due 2.5 periods after its deadline fires once, at now,
// stamped with its deadline, counting 3 periods (its sequence, 2 of them
// dropped), and next fires 3 periods on, on its phase; a timer due after now
// does not run, though it was due by then; found at now, the timer counts
// what the clock gives. Finding timers due before now is refused.
// REQ-OPS-14
TEST(SimulatedEventLoop, ATimerFoundDueLateCountsWhatItMissedOnItsPhase) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment,
      SimulatedEventLoop<>::Options{.delivery = Delivery::BEFORE_TIMERS}};
  std::vector<Context> fired;
  auto on_tick = [&](const Context& context) { fired.push_back(context); };
  const auto tick = loop.register_timer("tick", make_thunk(&on_tick));
  const auto slow = loop.register_timer("slow", make_thunk(&on_tick));
  const MonotonicTime origin = loop.monotonic_now();
  loop.arm_timer(tick, origin + 1ms, 1ms);
  loop.arm_timer(slow, origin + 1500us, 10ms);
  loop.run_until(origin + 1ms - Duration{1});
  loop.advance_until(origin + 1ms);

  EXPECT_THROW(detail::InputReplayAccess::run_timers_found_at(
                   loop, tick, origin + 1ms - Duration{1}),
               std::invalid_argument);
  EXPECT_TRUE(detail::InputReplayAccess::run_timers_found_at(loop, tick,
                                                             origin + 3500us));
  ASSERT_EQ(fired.size(), 1U);
  EXPECT_EQ(fired[0].source_id, tick);
  EXPECT_EQ(fired[0].event_time, origin + 1ms);
  EXPECT_EQ(fired[0].now, origin + 1ms);
  EXPECT_EQ(fired[0].sequence, 3U);
  EXPECT_EQ(loop.source_counters()[tick].dropped.load(), 2U);
  EXPECT_FALSE(detail::InputReplayAccess::run_timers_found_at(loop, slow,
                                                              origin + 3500us));
  EXPECT_EQ(fired.size(), 1U);
  EXPECT_EQ(loop.next_deadline(), origin + 1500us);

  loop.run_until(origin + 4ms);
  ASSERT_EQ(fired.size(), 3U);
  EXPECT_EQ(fired[1].source_id, slow);
  EXPECT_EQ(fired[2].source_id, tick);
  EXPECT_EQ(fired[2].event_time, origin + 4ms);
  EXPECT_EQ(fired[2].sequence, 1U);

  loop.advance_until(origin + 6500us);
  EXPECT_TRUE(detail::InputReplayAccess::run_timers_found_at(loop, tick,
                                                             origin + 6500us));
  ASSERT_EQ(fired.size(), 4U);
  EXPECT_EQ(fired[3].event_time, origin + 5ms);
  EXPECT_EQ(fired[3].sequence, 2U);
  EXPECT_EQ(loop.next_deadline(), origin + 7ms);
}

// REQ-RT-03
TEST(SimulatedEventLoop, PausedClockCoalescesMissedTimersOnOriginalPhase) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  std::vector<Context> ticks;
  auto on_tick = [&](const Context& context) { ticks.push_back(context); };
  const auto id = loop.register_timer("tick", make_thunk(&on_tick));
  loop.arm_timer(id, MonotonicTime{} + 5ms, 5ms);
  loop.run_for(5ms);
  loop.advance_until(MonotonicTime{} + 28ms);
  loop.run_for(0ms);
  ASSERT_EQ(ticks.size(), 2u);
  EXPECT_EQ(ticks.back().now, MonotonicTime{} + 28ms);
  EXPECT_EQ(ticks.back().event_time, MonotonicTime{} + 10ms);
  EXPECT_EQ(ticks.back().sequence, 4u);
  EXPECT_EQ(loop.source_counters()[id].dropped.load(), 3u);
  loop.run_for(2ms);
  ASSERT_EQ(ticks.size(), 3u);
  EXPECT_EQ(ticks.back().now, MonotonicTime{} + 30ms);
  EXPECT_EQ(ticks.back().event_time, MonotonicTime{} + 30ms);
  EXPECT_EQ(ticks.back().sequence, 1u);
  EXPECT_EQ(loop.source_counters()[id].dropped.load(), 3u);
}

// Under every delivery a message injected before a timer's deadline reaches
// the handler that timer runs, even when a poll tick is due at the same
// instant (the tick loses the tie to the timer). BEFORE_TIMERS drains only
// there; POLL also drains on every 1 ms tick. ON_PUBLISH with no prompt
// watcher (TestRobot marks none) has nothing to wake it and drains as
// BEFORE_TIMERS does, as the realtime loop would.
// REQ-RT-01
TEST(SimulatedEventLoop, EveryDeliveryDrainsRightBeforeEachTimer) {
  for (const auto delivery :
       {Delivery::BEFORE_TIMERS, Delivery::POLL, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    SimulationEnvironment environment;
    SimulatedEventLoop<> loop{environment};
    loop.set_delivery(delivery);
    TestRobot<SimulatedEventLoop<>> robot{loop, simulated_topics(), 1.0F};
    robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                         10ms);
    loop.inject(simulated_topics().setpoint,
                EventsTest::SetpointMessage{1, 5.0F});
    loop.run_for(10ms);
    loop.inject(simulated_topics().setpoint,
                EventsTest::SetpointMessage{2, 7.0F});
    loop.run_for(15ms);
    ASSERT_EQ(robot.control_count(), 3u);
    EXPECT_EQ(loop.drains(), delivery == Delivery::POLL ? 25u + 3u : 3u);
    EXPECT_FLOAT_EQ(robot.efforts()[0], 5.0F);
    EXPECT_FLOAT_EQ(robot.efforts()[1], 7.0F);
  }
}

// --- Delivery::ON_PUBLISH ---------------------------------------------------

using Sensor = EventsTest::SensorMessage;

std::uint16_t WatchSensor(SimulatedEventLoop<>& loop, std::string_view topic,
                          Thunk callback, bool latest_only = false) {
  return loop.register_watcher(topic, sizeof(Sensor), alignof(Sensor),
                               talos::schema::Of<Sensor>(), callback,
                               latest_only);
}

std::uint16_t SendSensor(SimulatedEventLoop<>& loop, std::string_view topic) {
  return loop.register_sender(topic, sizeof(Sensor), alignof(Sensor),
                              talos::schema::Of<Sensor>());
}

void Send(SimulatedEventLoop<>& loop, std::uint16_t sender, int id) {
  const Sensor message{id, 0.0F, 0.0F};
  loop.send_message(sender, std::as_bytes(std::span{&message, 1}));
}

// What one handler saw, and on which topic.
struct Heard {
  std::string topic;
  Context context;
};

// The realtime loop is woken by a prompt publication; the simulated one
// treats it as an event at its publication time. Its handler runs at that
// instant with nothing to wait for (latency 0), not on a 1 ms poll tick, and
// a loop nobody publishes to drains nothing.
// REQ-RT-19
TEST(SimulatedEventLoop, OnPublishRunsAPromptHandlerAtThePublicationInstant) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Context> heard;
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back(context);
  };
  loop.set_prompt(WatchSensor(loop, "/prompt", make_thunk(&on_message)));

  const MonotonicTime published = MonotonicTime{} + 2500us;
  loop.run_until(published);
  EXPECT_EQ(loop.drains(), 0u) << "drained with nothing published";
  loop.inject("/prompt", Sensor{1, 0.0F, 0.0F});
  EXPECT_EQ(loop.next_deadline(), published);
  loop.run_until(published + 50ms);

  ASSERT_EQ(heard.size(), 1u);
  EXPECT_EQ(heard[0].now, published);
  EXPECT_EQ(heard[0].event_time, published);
  EXPECT_EQ(heard[0].latency(), 0ns);
  EXPECT_EQ(heard[0].now - heard[0].publish_time, 0ns);
  EXPECT_EQ(loop.drains(), 1u);
  EXPECT_EQ(loop.next_deadline(), MonotonicTime::max());
}

// A watcher that is not prompt does not wake the loop: its message waits for
// the next timer's drain, stamped with that timer's deadline, or for a
// drain a prompt publication causes, where it keeps the drain's time.
// REQ-RT-02
TEST(SimulatedEventLoop,
     OnPublishDrainsAQuietWatcherOnlyBeforeATimerOrWithAWake) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Context> quiet;
  std::vector<Context> prompt;
  auto on_quiet = [&](const Context& context) { quiet.push_back(context); };
  auto on_prompt = [&](const Context& context, std::span<const std::byte>) {
    prompt.push_back(context);
  };
  WatchSensor(loop, "/quiet", make_thunk(&on_quiet), true);
  loop.set_prompt(WatchSensor(loop, "/wake", make_thunk(&on_prompt)));
  auto on_tick = [](const Context&) {};
  const auto tick = loop.register_timer("tick", make_thunk(&on_tick));
  const MonotonicTime origin{};
  loop.arm_timer(tick, origin + 10ms, 10ms);

  loop.run_until(origin + 2ms);
  loop.inject("/quiet", Sensor{1, 0.0F, 0.0F});
  loop.run_until(origin + 9ms);
  EXPECT_TRUE(quiet.empty()) << "a quiet publication woke the loop";
  loop.run_until(origin + 10ms);
  ASSERT_EQ(quiet.size(), 1u);
  EXPECT_EQ(quiet[0].now, origin + 10ms);
  EXPECT_EQ(quiet[0].event_time, origin + 10ms);

  loop.inject("/quiet", Sensor{2, 0.0F, 0.0F});
  loop.run_until(origin + 13ms);
  EXPECT_EQ(quiet.size(), 1u);
  loop.inject("/wake", Sensor{3, 0.0F, 0.0F});
  loop.run_until(origin + 15ms);
  ASSERT_EQ(prompt.size(), 1u);
  EXPECT_EQ(prompt[0].event_time, origin + 13ms);
  ASSERT_EQ(quiet.size(), 2u);
  EXPECT_EQ(quiet[1].now, origin + 13ms);
  EXPECT_EQ(quiet[1].event_time, origin + 13ms);
  EXPECT_EQ(quiet[1].publish_time, origin + 10ms);
  EXPECT_EQ(loop.drains(), 2u);
}

// Loops sharing an environment are stepped one after another. A loop already
// run to an instant is due there again when another publishes to its prompt
// watcher at that instant, and its handler runs at the publication's time,
// not at the reader's next event (talos::testing::Sim runs it again).
// REQ-RT-05
TEST(SimulatedEventLoop,
     APromptPublicationAtAnInstantTheReaderHasRunIsDueThere) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> reader{environment};
  SimulatedEventLoop<> writer{environment};
  reader.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Context> heard;
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back(context);
  };
  reader.set_prompt(WatchSensor(reader, "/handoff", make_thunk(&on_message)));
  const std::uint16_t sender = SendSensor(writer, "/handoff");
  auto on_tick = [&](const Context&) { Send(writer, sender, 1); };
  const auto tick = writer.register_timer("tick", make_thunk(&on_tick));
  const MonotonicTime at = MonotonicTime{} + 5ms;
  writer.arm_timer(tick, at, {});

  reader.run_until(at);  // the reader runs first: nothing yet
  writer.run_until(at);
  EXPECT_TRUE(heard.empty());
  EXPECT_EQ(reader.next_deadline(), at);
  reader.run_until(at);
  ASSERT_EQ(heard.size(), 1u);
  EXPECT_EQ(heard[0].now, at);
  EXPECT_EQ(heard[0].publish_time, at);
  EXPECT_EQ(heard[0].latency(), 0ns);
}

// A prompt publication made at a reader's timer deadline is delivered by the
// drain before that timer, so the timer's handler sees it, in one drain: the
// realtime loop runs its due timers before it waits for a wake.
// REQ-RT-19
TEST(SimulatedEventLoop,
     APublicationAtATimersDeadlineIsDeliveredByThatTimersDrain) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> reader{environment};
  SimulatedEventLoop<> writer{environment};
  reader.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Context> heard;
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back(context);
  };
  reader.set_prompt(WatchSensor(reader, "/handoff", make_thunk(&on_message)));
  std::size_t heard_by_tick = 0;
  auto on_reader_tick = [&](const Context&) { heard_by_tick = heard.size(); };
  const MonotonicTime at = MonotonicTime{} + 5ms;
  reader.arm_timer(reader.register_timer("tick", make_thunk(&on_reader_tick)),
                   at, {});
  const std::uint16_t sender = SendSensor(writer, "/handoff");
  auto on_writer_tick = [&](const Context&) { Send(writer, sender, 1); };
  writer.arm_timer(writer.register_timer("tick", make_thunk(&on_writer_tick)),
                   at, {});

  writer.run_until(at);
  reader.run_until(at);
  ASSERT_EQ(heard.size(), 1u);
  EXPECT_EQ(heard[0].event_time, at);
  EXPECT_EQ(heard_by_tick, 1u) << "the timer ran before its drain delivered";
  EXPECT_EQ(reader.drains(), 1u);
}

// A prompt handler that publishes on another prompt watcher of its loop
// hands over at the same instant, whatever the registration order: the
// first drain cannot see a publication its own later watcher makes, so the
// loop drains again at once.
// REQ-RT-19
TEST(SimulatedEventLoop, PromptHandlersChainAtOneInstant) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Heard> heard;
  auto on_second = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back({"second", context});
  };
  loop.set_prompt(WatchSensor(loop, "/second", make_thunk(&on_second)));
  const std::uint16_t sender = SendSensor(loop, "/second");
  auto on_first = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back({"first", context});
    Send(loop, sender, 2);
  };
  loop.set_prompt(WatchSensor(loop, "/first", make_thunk(&on_first)));

  const MonotonicTime at = MonotonicTime{} + 3ms;
  loop.run_until(at);
  loop.inject("/first", Sensor{1, 0.0F, 0.0F});
  loop.run_until(at + 10ms);
  ASSERT_EQ(heard.size(), 2u);
  EXPECT_EQ(heard[0].topic, "first");
  EXPECT_EQ(heard[1].topic, "second");
  for (const Heard& h : heard) {
    SCOPED_TRACE(h.topic);
    EXPECT_EQ(h.context.now, at);
    EXPECT_EQ(h.context.event_time, at);
  }
  EXPECT_EQ(loop.drains(), 2u);
}

// The per-drain cap holds under ON_PUBLISH, but a prompt watcher it leaves
// with unread messages is due again at once: a backlog past the cap is
// delivered in order at its publication instant, none lost.
// REQ-RT-02
TEST(SimulatedEventLoop, PromptBacklogPastTheCapDrainsAtItsInstant) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::ON_PUBLISH);
  std::vector<Context> heard;
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    heard.push_back(context);
  };
  loop.set_prompt(WatchSensor(loop, "/backlog", make_thunk(&on_message)));
  const MonotonicTime at = MonotonicTime{} + 1ms;
  loop.run_until(at);
  for (int i = 0; i < 130; ++i) loop.inject("/backlog", Sensor{i, 0.0F, 0.0F});
  loop.run_until(at + 5ms);
  ASSERT_EQ(heard.size(), 130u);
  for (std::size_t i = 0; i < heard.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(heard[i].sequence, i);
    EXPECT_EQ(heard[i].dropped, 0u);
    EXPECT_EQ(heard[i].now, at);
  }
  EXPECT_EQ(loop.drains(), 3u);  // 64 + 64 + 2
}

// A prompt handler that answers every message on its own prompt topic never
// lets time advance. The loop gives up after its bound, naming the topic,
// instead of hanging the test.
TEST(SimulatedEventLoop, AZeroTimePublishCycleThrowsNamingItsTopic) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::ON_PUBLISH);
  const std::uint16_t sender = SendSensor(loop, "/echo");
  auto on_message = [&](const Context&, std::span<const std::byte>) {
    Send(loop, sender, 0);
  };
  loop.set_prompt(WatchSensor(loop, "/echo", make_thunk(&on_message)));
  loop.run_until(MonotonicTime{});
  loop.inject("/echo", Sensor{0, 0.0F, 0.0F});
  try {
    loop.run_until(MonotonicTime{} + 1ms);
    FAIL() << "a zero-time cycle returned";
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string{error.what()}.find("/echo"), std::string::npos)
        << error.what();
  }
  EXPECT_EQ(loop.drains(), SimulatedEventLoop<>::kMaxWokenDrainsPerInstant);
}

TEST(SimulatedEventLoop, DeliveryIsFixedOnceTheRunStarts) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.run_for(1ms);
  EXPECT_THROW(loop.set_delivery(Delivery::BEFORE_TIMERS), std::logic_error);
}

// Re-entering run_until / run_for from inside a dispatch is refused rather than
// dispatching nested callbacks or clearing the outer run's in_run_ flag.
// REQ-RT-04
TEST(SimulatedEventLoop, ReentrantRunUntilThrowsAndKeepsOuterRunActive) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};

  int calls = 0;
  bool other_thread_rejected = false;
  std::uint16_t timer_id = 0;
  auto handler = [&](const Context& context) {
    ++calls;
    if (calls != 1) return;
    EXPECT_THROW(loop.run_for(2ms), std::logic_error);
    EXPECT_THROW(loop.run_until(context.now + 2ms), std::logic_error);
    EXPECT_EQ(calls, 1) << "re-entrant run dispatched a nested callback";
    EXPECT_EQ(loop.monotonic_now(), context.now);

    std::thread other{[&] {
      try {
        loop.arm_timer(timer_id, context.now + 1ms, 1ms);
      } catch (const std::logic_error&) {
        other_thread_rejected = true;
      }
    }};
    other.join();
  };

  timer_id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(timer_id, MonotonicTime::from_nanos(1'000'000), 1ms);

  loop.run_for(3ms);
  EXPECT_TRUE(other_thread_rejected)
      << "rejected re-entrant run cleared outer in_run_";
  EXPECT_EQ(calls, 3);

  // Outer RunScope cleared in_run_ on normal exit, so the next step runs.
  loop.run_for(2ms);
  EXPECT_EQ(calls, 5);
}

TEST(SimulatedEventLoop, ExitStopsTheLoop) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};

  int calls = 0;
  auto handler = [&loop, &calls](const Context&) {
    ++calls;
    if (calls == 3) {
      loop.exit();
    }
  };

  const std::uint16_t id = loop.register_timer("stopper", make_thunk(&handler));
  Timer<SimulatedEventLoop<>>{&loop, id}.setup_periodic(
      MonotonicTime::from_nanos(1'000'000), 1ms);

  loop.run_for(100ms);
  EXPECT_EQ(calls, 3);
}

// A sequence watcher (such as HardwareLink on /hw/state) with more than
// max_messages_per_tick (64) messages queued before a timer fires must be
// drained completely before the timer callback runs, matching
// RealtimeEventLoop.
// REQ-SAFE-01
// REQ-RT-01
// REQ-RT-04
TEST(SimulatedEventLoop, TimerDrainsFullSequenceBacklogBeforeDispatching) {
  constexpr int kQueued = 80;  // over max_messages_per_tick (64), under ring
  for (const auto delivery :
       {Delivery::POLL, Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));
    SimulationEnvironment environment;
    SimulatedEventLoop<> loop{environment};
    loop.set_delivery(delivery);
    if (delivery == Delivery::ON_PUBLISH) {
      loop.set_prompt(WatchSensor(loop, "/wake", Thunk{}));
    }

    int received = 0;
    std::int32_t last_value = 0;
    auto on_message = [&](const Context&, std::span<const std::byte> bytes) {
      ASSERT_EQ(bytes.size(), sizeof(Sensor));
      Sensor message{};
      std::memcpy(&message, bytes.data(), sizeof(message));
      last_value = message.sensor_id();
      ++received;
    };
    WatchSensor(loop, "/backlog", make_thunk(&on_message));

    int observed_count = 0;
    std::int32_t observed_value = 0;
    auto on_timer = [&](const Context&) {
      observed_count = received;
      observed_value = last_value;
      loop.exit();
    };
    const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, MonotonicTime{} + 1ms, Duration::zero());

    for (int i = 1; i <= kQueued; ++i) {
      loop.inject("/backlog", Sensor{i, 0.0F, 0.0F});
    }

    loop.run_for(5ms);
    EXPECT_EQ(observed_count, kQueued);
    EXPECT_EQ(observed_value, kQueued);
  }
}

// Pre-timer backlog draining stays bounded under continuous self-flooding so
// the timer still fires after (MAX_SLOTS - 1) / max_messages_per_tick + 2
// passes, matching RealtimeEventLoop (REQ-RT-02).
// REQ-RT-02
// REQ-RT-04
TEST(SimulatedEventLoop, PreTimerBacklogDrainIsBoundedUnderFlood) {
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMaxPasses = (MAX_SLOTS - 1) / kCap + 2;
  constexpr std::size_t kExpectedMaxDrained = kMaxPasses * kCap;
  constexpr std::size_t kSafetyCap = MAX_SLOTS * 4;

  SimulationEnvironment environment;
  SimulatedEventLoop<>::Options options;
  options.max_messages_per_tick = kCap;
  options.delivery = Delivery::BEFORE_TIMERS;

  SimulatedEventLoop<> loop{environment, options};
  const std::uint16_t sender = SendSensor(loop, "/flood");
  std::size_t delivered = 0;
  auto on_message = [&](const Context&, std::span<const std::byte>) {
    ++delivered;
    if (delivered < kSafetyCap) {
      Send(loop, sender, static_cast<int>(delivered));
    }
  };
  WatchSensor(loop, "/flood", make_thunk(&on_message));

  bool timer_fired = false;
  std::size_t delivered_before_timer = 0;
  auto on_timer = [&](const Context&) {
    timer_fired = true;
    delivered_before_timer = delivered;
    loop.exit();
  };
  const auto timer_id = loop.register_timer("tick", make_thunk(&on_timer));
  loop.arm_timer(timer_id, MonotonicTime{} + 1ms, Duration::zero());

  loop.inject("/flood", Sensor{0, 0.0F, 0.0F});
  loop.run_for(5ms);

  EXPECT_TRUE(timer_fired);
  EXPECT_EQ(loop.drains(), kMaxPasses);
  EXPECT_EQ(delivered_before_timer, kExpectedMaxDrained);
  EXPECT_EQ(delivered, kExpectedMaxDrained);
}

// Loop-level deterministic dispatch ordering: expired timers run in
// (deadline, id) order regardless of arming order, and each drain dispatches
// multiple watched topics in registration order regardless of publication
// order.
// REQ-RT-04
TEST(SimulatedEventLoop,
     DispatchesTimersInDeadlineIdOrderAndWatchersInRegistrationOrder) {
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment};
  loop.set_delivery(Delivery::BEFORE_TIMERS);

  std::vector<std::string> order;
  auto on_w0 = [&](const Context&, std::span<const std::byte>) {
    order.emplace_back("w0");
  };
  auto on_w1 = [&](const Context&, std::span<const std::byte>) {
    order.emplace_back("w1");
  };
  auto on_w2 = [&](const Context&, std::span<const std::byte>) {
    order.emplace_back("w2");
  };
  WatchSensor(loop, "/ord_a", make_thunk(&on_w0));
  WatchSensor(loop, "/ord_b", make_thunk(&on_w1));
  WatchSensor(loop, "/ord_c", make_thunk(&on_w2));

  const std::uint16_t send_w0 = SendSensor(loop, "/ord_a");
  const std::uint16_t send_w1 = SendSensor(loop, "/ord_b");
  const std::uint16_t send_w2 = SendSensor(loop, "/ord_c");

  auto on_low = [&](const Context&) {
    order.emplace_back("t_low");
    Send(loop, send_w2, 2);
    Send(loop, send_w1, 1);
  };
  auto on_high = [&](const Context&) {
    order.emplace_back("t_high");
    loop.exit();
  };
  auto on_early = [&](const Context&) {
    order.emplace_back("t_early");
    Send(loop, send_w2, 2);
    Send(loop, send_w0, 0);
  };

  // Register t_low < t_high < t_early by id, then arm in reverse order.
  const auto low_id = loop.register_timer("low", make_thunk(&on_low));
  const auto high_id = loop.register_timer("high", make_thunk(&on_high));
  const auto early_id = loop.register_timer("early", make_thunk(&on_early));
  ASSERT_LT(low_id, high_id);
  ASSERT_LT(high_id, early_id);

  const MonotonicTime origin{};
  loop.arm_timer(high_id, origin + 2ms, Duration::zero());
  loop.arm_timer(low_id, origin + 2ms, Duration::zero());
  loop.arm_timer(early_id, origin + 1ms, Duration::zero());

  // Publish in reverse registration order before the first timer.
  loop.inject("/ord_c", Sensor{2, 0.0F, 0.0F});
  loop.inject("/ord_b", Sensor{1, 0.0F, 0.0F});
  loop.inject("/ord_a", Sensor{0, 0.0F, 0.0F});

  loop.run_for(5ms);

  const std::vector<std::string> expected{
      "w0", "w1", "w2", "t_early", "w0", "w2", "t_low", "w1", "w2", "t_high"};
  EXPECT_EQ(order, expected);
}

// run_until(MonotonicTime::max()) must terminate cleanly when no events are
// pending and after draining finite scheduled events, while still dispatching
// genuine one-shot timers and prompt publications at MonotonicTime::max().
// REQ-RT-01
// REQ-OPS-14
TEST(SimulatedEventLoop,
     RunUntilMaxTerminatesWhenIdleAndDispatchesEventsAtMax) {
  for (const auto delivery : {Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    SCOPED_TRACE(static_cast<int>(delivery));

    // Nothing scheduled: returns cleanly without spinning or draining.
    {
      SimulationEnvironment environment;
      SimulatedEventLoop<> loop{environment};
      loop.set_delivery(delivery);
      if (delivery == Delivery::ON_PUBLISH) {
        loop.set_prompt(WatchSensor(loop, "/idle_prompt", Thunk{}));
      }
      loop.run_until(MonotonicTime::max());
      EXPECT_EQ(loop.monotonic_now(), MonotonicTime::max());
      EXPECT_EQ(loop.drains(), 0u);
      EXPECT_TRUE(loop.due_prompt_topics(MonotonicTime::max()).empty());
      loop.run_until(MonotonicTime::max());
      EXPECT_EQ(loop.drains(), 0u);
    }

    // Finite scheduled events drain, then run_until(max()) returns cleanly.
    {
      SimulationEnvironment environment;
      SimulatedEventLoop<> loop{environment};
      loop.set_delivery(delivery);
      std::vector<MonotonicTime> prompt_times;
      auto on_prompt = [&](const Context& context, std::span<const std::byte>) {
        prompt_times.push_back(context.now);
      };
      if (delivery == Delivery::ON_PUBLISH) {
        loop.set_prompt(WatchSensor(loop, "/prompt", make_thunk(&on_prompt)));
      }
      std::vector<MonotonicTime> timer_times;
      auto on_timer = [&](const Context& context) {
        timer_times.push_back(context.now);
      };
      const auto timer_id = loop.register_timer("once", make_thunk(&on_timer));
      const MonotonicTime origin{};
      loop.arm_timer(timer_id, origin + 5ms, Duration::zero());

      if (delivery == Delivery::ON_PUBLISH) {
        loop.advance_until(origin + 3ms);
        loop.inject("/prompt", Sensor{1, 0.0F, 0.0F});
      }

      loop.run_until(MonotonicTime::max());
      ASSERT_EQ(timer_times.size(), 1u);
      EXPECT_EQ(timer_times[0], origin + 5ms);
      if (delivery == Delivery::ON_PUBLISH) {
        ASSERT_EQ(prompt_times.size(), 1u);
        EXPECT_EQ(prompt_times[0], origin + 3ms);
      }
      EXPECT_EQ(loop.monotonic_now(), MonotonicTime::max());
    }

    // A one-shot timer scheduled at MonotonicTime::max() fires once and then
    // the loop exits cleanly.
    {
      SimulationEnvironment environment;
      SimulatedEventLoop<> loop{environment};
      loop.set_delivery(delivery);
      std::vector<Context> firings;
      auto on_timer = [&](const Context& context) {
        firings.push_back(context);
      };
      const auto timer_id =
          loop.register_timer("at_max", make_thunk(&on_timer));
      loop.arm_timer(timer_id, MonotonicTime::max(), Duration::zero());

      loop.run_until(MonotonicTime::max());
      ASSERT_EQ(firings.size(), 1u);
      EXPECT_EQ(firings[0].event_time, MonotonicTime::max());
      EXPECT_EQ(firings[0].now, MonotonicTime::max());
      EXPECT_EQ(loop.monotonic_now(), MonotonicTime::max());
    }
  }

  // Under ON_PUBLISH with no timers armed, a prompt publication stamped at
  // MonotonicTime::max() is delivered (and due_prompt_topics names only it, not
  // an idle sibling prompt watcher), then run_until(max()) returns cleanly.
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<> loop{environment};
    loop.set_delivery(Delivery::ON_PUBLISH);
    std::vector<Context> heard;
    auto on_prompt = [&](const Context& context, std::span<const std::byte>) {
      heard.push_back(context);
    };
    loop.set_prompt(WatchSensor(loop, "/active_max", make_thunk(&on_prompt)));
    loop.set_prompt(WatchSensor(loop, "/quiet_max", Thunk{}));

    loop.advance_until(MonotonicTime::max());
    loop.run_until(MonotonicTime::max());
    EXPECT_TRUE(heard.empty());

    loop.inject("/active_max", Sensor{42, 0.0F, 0.0F});
    EXPECT_EQ(loop.due_prompt_topics(MonotonicTime::max()),
              std::vector<std::string>{"/active_max"});

    loop.run_until(MonotonicTime::max());
    ASSERT_EQ(heard.size(), 1u);
    EXPECT_EQ(heard[0].now, MonotonicTime::max());
    EXPECT_EQ(heard[0].publish_time, MonotonicTime::max());
    EXPECT_EQ(heard[0].event_time, MonotonicTime::max());
    EXPECT_TRUE(loop.due_prompt_topics(MonotonicTime::max()).empty());
  }

  // A quiet sequence watcher that overflows max_messages_per_tick during a
  // prompt wake at MonotonicTime::max() sets backlog_ with no timers armed;
  // run_until(max()) drains the full backlog and then exits cleanly.
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<>::Options options;
    options.delivery = Delivery::ON_PUBLISH;
    options.max_messages_per_tick = 16;
    SimulatedEventLoop<> loop{environment, options};
    std::size_t quiet_count = 0;
    auto on_quiet = [&](const Context&, std::span<const std::byte>) {
      ++quiet_count;
    };
    WatchSensor(loop, "/quiet_backlog", make_thunk(&on_quiet));
    loop.set_prompt(WatchSensor(loop, "/wake_backlog", Thunk{}));

    loop.advance_until(MonotonicTime::max());
    loop.run_until(MonotonicTime::max());
    for (int i = 0; i < 40; ++i) {
      loop.inject("/quiet_backlog", Sensor{i, 0.0F, 0.0F});
    }
    loop.inject("/wake_backlog", Sensor{0, 0.0F, 0.0F});

    loop.run_until(MonotonicTime::max());
    EXPECT_EQ(quiet_count, 40u);
    EXPECT_EQ(loop.drains(), 3u);
  }

  // A periodic timer armed within one period of MonotonicTime::max() must fire
  // once and terminate cleanly rather than overflowing signed int64_t and
  // spinning forever.
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<> loop{environment};
    loop.set_delivery(Delivery::BEFORE_TIMERS);
    std::vector<Context> firings;
    auto on_timer = [&](const Context& context) {
      firings.push_back(context);
      if (firings.size() > 5u) {
        ADD_FAILURE() << "periodic timer near max() wrapped and spun";
        loop.exit();
      }
    };
    const auto timer_id =
        loop.register_timer("near_max", make_thunk(&on_timer));
    const MonotonicTime deadline = MonotonicTime::max() - 5ms;
    loop.arm_timer(timer_id, deadline, 10ms);

    loop.run_until(MonotonicTime::max());
    ASSERT_EQ(firings.size(), 1u);
    EXPECT_EQ(firings[0].event_time, deadline);
    EXPECT_EQ(firings[0].now, deadline);
    EXPECT_EQ(firings[0].sequence, 1u);
    EXPECT_EQ(loop.monotonic_now(), MonotonicTime::max());
  }
}

// A timer that becomes due during consecutive post-timer or post-wake backlog
// drains runs between capped drains instead of being starved, across
// BEFORE_TIMERS at-drain, ON_PUBLISH at-drain, and ON_PUBLISH waking delivery,
// and all remaining backlog drains finish at the same instant without waiting
// for a far-future timer.
// REQ-RT-02
TEST(SimulatedEventLoop, DueTimerRunsBetweenConsecutivePostTimerBacklogDrains) {
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMaxPasses = (MAX_SLOTS - 1) / kCap + 2;  // 65 passes
  constexpr std::size_t kPostTimerMessages = 2 * kCap;            // 32 msgs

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

  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    const std::size_t expected_at_timer = c.expected_drains_at_timer * kCap;
    const std::size_t expected_total = expected_at_timer + kPostTimerMessages;
    const std::size_t safety_cap = expected_total + 64;

    SimulationEnvironment environment;
    SimulatedEventLoop<>::Options options;
    options.delivery = c.delivery;
    options.max_messages_per_tick = kCap;
    SimulatedEventLoop<> loop{environment, options};

    const std::uint16_t data_sender = SendSensor(loop, "/backlog_data");
    std::uint16_t mid_timer_id = 0;

    bool mid_timer_fired = false;
    bool far_timer_fired = false;
    std::size_t delivered = 0;
    std::size_t delivered_at_timer = 0;
    std::uint64_t drains_at_timer = 0;
    MonotonicTime mid_timer_time{};
    MonotonicTime last_delivery_time{};

    auto on_data = [&](const Context& context, std::span<const std::byte>) {
      ++delivered;
      last_delivery_time = context.now;
      if (delivered == c.arm_on_msg) {
        loop.arm_timer(mid_timer_id, context.now, Duration::zero());
      }
      if (!mid_timer_fired && delivered < safety_cap) {
        Send(loop, data_sender, static_cast<int>(delivered));
      }
      if (mid_timer_fired && delivered == expected_total) {
        loop.exit();
      }
    };
    auto on_mid_timer = [&](const Context& context) {
      mid_timer_fired = true;
      mid_timer_time = context.now;
      delivered_at_timer = delivered;
      drains_at_timer = loop.drains();
      if (delivered > expected_at_timer) {
        loop.exit();
      }
    };
    auto on_far_timer = [&](const Context&) {
      far_timer_fired = true;
      loop.exit();
    };

    const auto data_id =
        WatchSensor(loop, "/backlog_data", make_thunk(&on_data));
    if (c.delivery == Delivery::ON_PUBLISH) {
      if (c.prompt_data) {
        loop.set_prompt(data_id);
      } else {
        loop.set_prompt(WatchSensor(loop, "/backlog_wake", Thunk{}));
      }
    }

    const MonotonicTime origin{};
    if (c.delivery == Delivery::BEFORE_TIMERS) {
      const auto start_id = loop.register_timer("start", Thunk{});
      loop.arm_timer(start_id, origin, Duration::zero());
    }
    mid_timer_id =
        loop.register_timer("due_mid_backlog", make_thunk(&on_mid_timer));
    const auto far_id =
        loop.register_timer("far_guard", make_thunk(&on_far_timer));
    loop.arm_timer(far_id, origin + 10s, Duration::zero());

    for (std::size_t i = 0; i < kPostTimerMessages; ++i) {
      loop.inject("/backlog_data",
                  Sensor{static_cast<std::int32_t>(i), 0.0F, 0.0F});
    }
    if (c.delivery == Delivery::ON_PUBLISH && !c.prompt_data) {
      loop.inject("/backlog_wake", Sensor{0, 0.0F, 0.0F});
    }

    loop.run_until(origin + 10s);

    EXPECT_TRUE(mid_timer_fired);
    EXPECT_FALSE(far_timer_fired);
    EXPECT_EQ(delivered_at_timer, expected_at_timer)
        << "due timer was starved across consecutive backlog drains";
    EXPECT_EQ(drains_at_timer, c.expected_drains_at_timer);
    EXPECT_EQ(delivered, expected_total);
    EXPECT_EQ(loop.drains(), c.expected_drains_at_timer + 2);
    EXPECT_EQ(mid_timer_time, origin);
    EXPECT_EQ(last_delivery_time, origin);
  }
}

// Under ON_PUBLISH, when a quiet sequence watcher's cap triggers an immediate
// backlog drain alongside a concurrent prompt watcher's remaining backlog, the
// prompt watcher keeps publish-time event_time (preserving latency()) while the
// quiet watcher keeps drain time.
// REQ-RT-19
// REQ-RT-02
TEST(SimulatedEventLoop,
     QuietBacklogPreservesPublishEventTimeForConcurrentPromptBacklog) {
  constexpr std::size_t kCap = 16;
  constexpr std::size_t kMessages = 2 * kCap;

  SimulationEnvironment environment;
  SimulatedEventLoop<>::Options options;
  options.delivery = Delivery::ON_PUBLISH;
  options.max_messages_per_tick = kCap;
  SimulatedEventLoop<> loop{environment, options};

  std::vector<Context> quiet;
  std::vector<Context> prompt;
  auto on_quiet = [&](const Context& context, std::span<const std::byte>) {
    quiet.push_back(context);
  };
  auto on_prompt = [&](const Context& context, std::span<const std::byte>) {
    prompt.push_back(context);
  };

  const auto quiet_id = WatchSensor(loop, "/quiet", make_thunk(&on_quiet));
  const auto prompt_id = WatchSensor(loop, "/prompt", make_thunk(&on_prompt));
  loop.set_prompt(prompt_id);

  const MonotonicTime origin{};
  const MonotonicTime t0 = origin + 1ms;
  const MonotonicTime t1 = origin + 10ms;

  loop.advance_until(t0);
  for (std::size_t i = 0; i < kMessages; ++i) {
    loop.inject("/quiet", Sensor{static_cast<std::int32_t>(i), 0.0F, 0.0F});
    loop.inject("/prompt", Sensor{static_cast<std::int32_t>(i), 0.0F, 0.0F});
  }

  // Wake at t1 > t0 so publish-to-dispatch latency is nonzero.
  loop.advance_until(t1);
  loop.run_until(t1);

  ASSERT_EQ(quiet.size(), kMessages);
  ASSERT_EQ(prompt.size(), kMessages);
  EXPECT_EQ(loop.drains(), 3u);  // 16 + 16 + confirming empty drain
  for (std::size_t i = 0; i < kMessages; ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(prompt[i].publish_time, t0);
    EXPECT_EQ(prompt[i].event_time, t0);
    EXPECT_EQ(prompt[i].now, t1);
    EXPECT_EQ(prompt[i].latency(), t1 - t0);
    EXPECT_EQ(quiet[i].publish_time, t0);
    EXPECT_EQ(quiet[i].event_time, t1);
    EXPECT_EQ(quiet[i].now, t1);
    EXPECT_EQ(quiet[i].latency(), 0ns);
  }
  EXPECT_EQ(loop.source_counters()[prompt_id].max_latency_ns.load(),
            (t1 - t0).count());
  EXPECT_EQ(loop.source_counters()[quiet_id].max_latency_ns.load(), 0);
}

// REQ-CONTRACT-03, REQ-RT-06: SimulatedEventLoop::send_at preserves
// caller-supplied publish_time.
TEST(SimulatedEventLoop, SendAtPreservesCustomPublishTime) {
  SimulationEnvironment environment;
  SimulatedEventLoop<>::Options options;
  options.delivery = Delivery::ON_PUBLISH;
  SimulatedEventLoop<> loop{environment, options};

  const std::uint16_t sender_id = SendSensor(loop, "/send_at/topic");
  std::vector<Context> received;
  auto on_message = [&](const Context& context, std::span<const std::byte>) {
    received.push_back(context);
  };
  const std::uint16_t watcher_id =
      WatchSensor(loop, "/send_at/topic", make_thunk(&on_message));
  loop.set_prompt(watcher_id);

  const MonotonicTime origin{};
  const MonotonicTime custom_publish = origin + 3ms;
  auto on_timer = [&](const Context&) {
    const Sensor msg{42, 1.0F, 2.0F};
    EXPECT_TRUE(loop.send_at(sender_id,
                             std::as_bytes(std::span{&msg, std::size_t{1}}),
                             custom_publish));
  };
  const std::uint16_t timer_id =
      loop.register_timer("send_at_timer", make_thunk(&on_timer));
  loop.arm_timer(timer_id, origin + 10ms, Duration::zero());

  loop.run_until(origin + 20ms);

  ASSERT_EQ(received.size(), 1u);
  EXPECT_EQ(received[0].publish_time, custom_publish);
  EXPECT_EQ(received[0].now, origin + 10ms);
  EXPECT_EQ(loop.source_counters()[sender_id].events.load(), 1u);
  EXPECT_EQ(loop.source_counters()[sender_id].last_now_ns.load(),
            (origin + 10ms).nanos());
}

}  // namespace
}  // namespace talos::event
