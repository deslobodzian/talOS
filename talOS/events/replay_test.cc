#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using testing::TestRobot;
using testing::Topics;

Topics test_topics() {
  return Topics{"/replay/sensor", "/replay/setpoint", "/replay/command"};
}

std::string temp_path(std::string_view name) {
  return ::testing::TempDir() + "/talos_" + std::string{name} + "_" +
         std::to_string(::getpid()) + ".tlog";
}

std::vector<char> read_file(const std::string& path) {
  std::ifstream file{path, std::ios::binary};
  return std::vector<char>{std::istreambuf_iterator<char>{file},
                           std::istreambuf_iterator<char>{}};
}

// Byte offset of FileHeader::start_wall_ns. It is the one field that legally
// differs between a recording and a replay of it: wall time is informational,
// and the replay happens later than the run it reproduces.
const std::size_t WALL_CLOCK_OFFSET = offsetof(log::FileHeader, start_wall_ns);
constexpr std::size_t WALL_CLOCK_BYTES = 8;

// Drives a robot through a fixed script of inputs. Everything the handlers see
// is injected here, so the run is reproducible by construction.
std::vector<float> record_run(const std::string& path, float gain,
                              Delivery delivery = Delivery::POLL,
                              const log::LogWriterOptions& options = {}) {
  SimulationEnvironment environment;
  SimulatedEventLoop<log::LogWriter> loop{
      environment, log::LogWriter{path, "test_robot", options}};
  loop.set_delivery(delivery);

  TestRobot<SimulatedEventLoop<log::LogWriter>> robot{loop, test_topics(),
                                                      gain};
  // Under ON_PUBLISH the sensor wakes the loop, so each reading is delivered
  // by a drain of its own at its publication instant, ahead of the control
  // timer, and recorded with its publication time as its event time.
  if (delivery == Delivery::ON_PUBLISH) {
    for (const Registration& source : loop.manifest()) {
      if (source.name == test_topics().sensor) loop.set_prompt(source.id);
    }
  }

  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);

  for (int i = 0; i < 30; ++i) {
    loop.inject(test_topics().sensor,
                EventsTest::SensorMessage{i, static_cast<float>(i) * 0.25F,
                                          static_cast<float>(i) * 0.05F});

    if (i % 3 == 0) {
      loop.inject(test_topics().setpoint,
                  EventsTest::SetpointMessage{i, static_cast<float>(i)});
    }

    loop.run_for(1ms);
  }

  loop.finish();
  EXPECT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  return robot.efforts();
}

struct MessageTimes {
  std::vector<Context> contexts;

  void receive(const Context& context, const EventsTest::SensorMessage&) {
    contexts.push_back(context);
  }
};

TEST(Replay, PreservesPublishTimeAndDispatchAge) {
  const auto path = temp_path("dispatch_age");
  constexpr auto origin = MonotonicTime::from_nanos(7'000'000'000);
  MessageTimes recorded;
  {
    SimulationEnvironment environment;
    using Loop = SimulatedEventLoop<log::LogWriter>;
    Loop loop{environment, log::LogWriter{path, "dispatch_age"},
              Loop::Options{.tick_period = 10ms, .start = origin}};
    watch<EventsTest::SensorMessage, &MessageTimes::receive>(
        loop, test_topics().sensor, &recorded);
    loop.run_for(2ms);
    loop.inject(test_topics().sensor, EventsTest::SensorMessage{1, 2.0F, 3.0F});
    loop.run_until(origin + 10ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  }
  ASSERT_EQ(recorded.contexts.size(), 1u);
  EXPECT_EQ(recorded.contexts[0].publish_time, origin + 2ms);
  EXPECT_EQ(recorded.contexts[0].now - recorded.contexts[0].publish_time, 8ms);

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};
  MessageTimes replayed;
  watch<EventsTest::SensorMessage, &MessageTimes::receive>(
      loop, test_topics().sensor, &replayed);
  loop.run();
  EXPECT_FALSE(loop.diverged());
  EXPECT_TRUE(loop.reached_exit());
  ASSERT_EQ(replayed.contexts.size(), 1u);
  EXPECT_EQ(replayed.contexts[0].event_time, recorded.contexts[0].event_time);
  EXPECT_EQ(replayed.contexts[0].now, recorded.contexts[0].now);
  EXPECT_EQ(replayed.contexts[0].publish_time,
            recorded.contexts[0].publish_time);
  EXPECT_EQ(replayed.contexts[0].now - replayed.contexts[0].publish_time, 8ms);
  std::remove(path.c_str());
}

// Registers a latest-value watcher of the sensor topic. The thunk keeps a
// pointer to the callable, which must outlive the run.
template <typename Loop, typename Callback>
void watch_latest(Loop& loop, Callback& callback) {
  loop.register_watcher(test_topics().sensor, sizeof(EventsTest::SensorMessage),
                        alignof(EventsTest::SensorMessage),
                        talos::schema::Of<EventsTest::SensorMessage>(),
                        make_thunk(&callback), true);
}

// A latest-value watcher's skipped-message count is an input its handler can
// act on (a filter that resyncs after lost readings), so a replay hands it the
// count the live run saw, drain by drain.
// REQ-OPS-13
TEST(Replay, HandsALatestValueWatcherTheRecordedDroppedCount) {
  const auto path = temp_path("dropped");
  std::vector<Context> recorded;
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{environment,
                                            log::LogWriter{path, "dropped"}};
    auto on_latest = [&](const Context& context) {
      recorded.push_back(context);
    };
    watch_latest(loop, on_latest);
    loop.run_for(1ms);
    // Three bursts the watcher drains once each: it sees the newest message
    // of each and skips the rest.
    int id = 0;
    for (const int burst : {5, 1, 3}) {
      for (int i = 0; i < burst; ++i) {
        loop.inject(test_topics().sensor,
                    EventsTest::SensorMessage{id++, 0.0F, 0.0F});
      }
      loop.run_for(1ms);
    }
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  }
  ASSERT_EQ(recorded.size(), 3u);
  EXPECT_EQ(recorded[0].dropped, 4u);
  EXPECT_EQ(recorded[1].dropped, 0u);
  EXPECT_EQ(recorded[2].dropped, 2u);

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};
  std::vector<Context> replayed;
  auto on_latest = [&](const Context& context) { replayed.push_back(context); };
  watch_latest(loop, on_latest);
  loop.run();
  EXPECT_FALSE(loop.diverged());
  EXPECT_TRUE(loop.reached_exit());
  ASSERT_EQ(replayed.size(), recorded.size());
  for (std::size_t i = 0; i < recorded.size(); ++i) {
    SCOPED_TRACE("drain " + std::to_string(i));
    EXPECT_EQ(replayed[i].dropped, recorded[i].dropped);
    EXPECT_EQ(replayed[i].sequence, recorded[i].sequence);
    EXPECT_EQ(replayed[i].now, recorded[i].now);
  }
  std::remove(path.c_str());
}

// The core guarantee: replaying a log and recording that replay produces the
// same log again, byte for byte. If any input were left out of the log, or any
// handler read something the loop did not record, this test would fail. The
// delivery policy only moves where the drains fall in the recorded run, so it
// must not matter.
void ExpectReRecordingIsByteIdentical(Delivery delivery) {
  const std::string original_path = temp_path("identical_a");
  const std::string replayed_path = temp_path("identical_b");

  record_run(original_path, 1.75F, delivery);

  {
    log::LogReader reader{original_path};
    ReplayEventLoop<log::LogWriter> loop{
        reader, log::LogWriter{replayed_path, "test_robot"}};

    TestRobot<ReplayEventLoop<log::LogWriter>> robot{loop, test_topics(),
                                                     1.75F};
    robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                         1ms);
    loop.run();
    ASSERT_FALSE(loop.diverged());
  }

  std::vector<char> original = read_file(original_path);
  std::vector<char> replayed = read_file(replayed_path);

  ASSERT_FALSE(original.empty());
  ASSERT_EQ(original.size(), replayed.size());

  // Wall clock is expected to differ; blank it in both before comparing.
  for (std::size_t i = 0; i < WALL_CLOCK_BYTES; ++i) {
    original[WALL_CLOCK_OFFSET + i] = 0;
    replayed[WALL_CLOCK_OFFSET + i] = 0;
  }

  EXPECT_EQ(original, replayed);

  std::remove(original_path.c_str());
  std::remove(replayed_path.c_str());
}

TEST(Replay, ReRecordingIsByteIdenticalForEveryDeliveryPolicy) {
  for (const auto delivery :
       {Delivery::POLL, Delivery::BEFORE_TIMERS, Delivery::ON_PUBLISH}) {
    ExpectReRecordingIsByteIdentical(delivery);
  }
}

// REQ-OPS-13
TEST(Replay, DetectsChangedBehaviour) {
  const std::string path = temp_path("divergence");
  record_run(path, 2.5F);

  // Locate the second control timer dispatch: the first runs with zero error
  // (position == target == 0), and the second acts on the first non-zero error.
  std::uint64_t expected_dispatch = 0;
  {
    log::LogReader inspect{path};
    log::LogReader::Record record;
    int control_ticks = 0;
    while (inspect.next(record)) {
      if (static_cast<EventKind>(record.header.kind) == EventKind::TIMER &&
          ++control_ticks == 2) {
        expected_dispatch = record.header.dispatch_index;
        break;
      }
    }
  }
  ASSERT_GT(expected_dispatch, 0u);

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};

  // Same program, different gain: the first control cycle that acts on a
  // non-zero error must produce different bytes, naming dispatch and topic.
  TestRobot<ReplayEventLoop<>> robot{loop, test_topics(), 9.0F};
  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);

  try {
    loop.run();
    ADD_FAILURE() << "replay accepted divergent control output";
  } catch (const ReplayDivergence& e) {
    EXPECT_EQ(e.divergence().dispatch_index, expected_dispatch);
    const std::string what = e.what();
    EXPECT_NE(what.find("dispatch " + std::to_string(expected_dispatch)),
              std::string::npos)
        << what;
    EXPECT_NE(what.find(test_topics().command), std::string::npos) << what;
  }

  std::remove(path.c_str());
}

// The dispatch of every SEND in `path`, with its payload.
std::vector<std::pair<std::uint64_t, std::vector<std::byte>>> sends_of(
    const std::string& path) {
  std::vector<std::pair<std::uint64_t, std::vector<std::byte>>> sends;
  log::LogReader reader{path};
  log::LogReader::Record record;
  while (reader.next(record)) {
    if (static_cast<EventKind>(record.header.kind) == EventKind::SEND) {
      sends.emplace_back(
          record.header.dispatch_index,
          std::vector<std::byte>{record.payload.begin(), record.payload.end()});
    }
  }
  return sends;
}

// REQ-OPS-13
TEST(Replay, CollectsEveryDivergenceWhenAsked) {
  const std::string path = temp_path("collect");
  const std::string changed_path = temp_path("collect_changed");
  record_run(path, 2.5F);
  // What the changed program sends live, on the same inputs: every dispatch
  // whose send differs from the recording's is one divergence.
  record_run(changed_path, 9.0F);
  const auto recorded = sends_of(path);
  const auto changed = sends_of(changed_path);
  ASSERT_EQ(recorded.size(), changed.size());
  std::vector<std::uint64_t> expected;
  for (std::size_t i = 0; i < recorded.size(); ++i) {
    ASSERT_EQ(recorded[i].first, changed[i].first);
    if (recorded[i].second != changed[i].second) {
      expected.push_back(recorded[i].first);
    }
  }
  ASSERT_GT(expected.size(), 2u);

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader, ReplayEventLoop<>::Options{false}};
  TestRobot<ReplayEventLoop<>> robot{loop, test_topics(), 9.0F};
  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);

  loop.run();

  EXPECT_TRUE(loop.diverged());
  EXPECT_TRUE(loop.reached_exit());
  std::vector<std::uint64_t> reported;
  for (const Divergence& divergence : loop.divergences()) {
    reported.push_back(divergence.dispatch_index);
  }
  EXPECT_EQ(reported, expected);

  std::remove(path.c_str());
  std::remove(changed_path.c_str());
}

// REQ-OPS-13
TEST(Replay, RejectsALogFromADifferentProgram) {
  const std::string path = temp_path("manifest");
  record_run(path, 2.5F);

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};
  TestRobot<ReplayEventLoop<>> robot{loop, test_topics(), 2.5F};
  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);

  // One extra source: the log can no longer describe this program.
  loop.register_timer("extra", Thunk{});

  // Refused before the first dispatch, naming the log.
  try {
    loop.run();
    ADD_FAILURE() << "replay ran a program its log does not describe";
  } catch (const ReplayError& e) {
    EXPECT_NE(std::string{e.what()}.find(path), std::string::npos) << e.what();
  }
  EXPECT_EQ(robot.efforts().size(), 0u);

  std::remove(path.c_str());
}

template <typename Loop>
struct TimerProgram {
  Loop& loop;
  Duration period{2ms};
  bool disable{true};
  bool stop{true};
  std::uint16_t id;
  int calls{0};

  explicit TimerProgram(Loop& event_loop) : loop{event_loop} {
    id = loop.register_timer("control", make_thunk<&TimerProgram::tick>(this));
    loop.arm_timer(id, MonotonicTime::from_nanos(1'000'000), {});
  }
  void tick(const Context& context) {
    ++calls;
    loop.arm_timer(id, context.now + period, period);
    if (disable) loop.disarm_timer(id);
    if (stop) loop.exit();
  }
};

void record_timer_program(const std::string& path) {
  SimulationEnvironment environment;
  SimulatedEventLoop<log::LogWriter> loop{environment,
                                          log::LogWriter{path, "timers"}};
  TimerProgram program{loop};
  loop.run_for(3ms);
  loop.finish();
  ASSERT_FALSE(loop.recorder().failed());
}

// A timer program that re-arms, disarms and exits from its handler replays
// without divergence, reaches the recorded exit and re-records identically.
TEST(Replay, TimerOperationsAndHandlerExitReRecordIdentically) {
  const auto original_path = temp_path("timer_identical_a");
  const auto replayed_path = temp_path("timer_identical_b");
  record_timer_program(original_path);
  {
    log::LogReader reader{original_path};
    ReplayEventLoop<log::LogWriter> loop{
        reader, log::LogWriter{replayed_path, "timers"}};
    TimerProgram program{loop};
    loop.run();
    ASSERT_FALSE(loop.diverged());
    EXPECT_TRUE(loop.reached_exit());
    EXPECT_EQ(program.calls, 1);
  }
  auto original = read_file(original_path);
  auto replayed = read_file(replayed_path);
  ASSERT_EQ(original.size(), replayed.size());
  ASSERT_GT(original.size(), WALL_CLOCK_OFFSET + WALL_CLOCK_BYTES);
  for (std::size_t i = 0; i < WALL_CLOCK_BYTES; ++i) {
    original[WALL_CLOCK_OFFSET + i] = 0;
    replayed[WALL_CLOCK_OFFSET + i] = 0;
  }
  EXPECT_EQ(original, replayed);
  std::remove(original_path.c_str());
  std::remove(replayed_path.c_str());
}

// Replays the recorded timer program with `change` applied to the replaying
// copy; returns the divergence replay reported, if any.
template <typename Change>
std::optional<Divergence> replay_changed_timer_program(const char* name,
                                                       Change change) {
  const auto path = temp_path(name);
  record_timer_program(path);
  std::optional<Divergence> diverged;
  {
    log::LogReader reader{path};
    ReplayEventLoop<> loop{reader};
    TimerProgram program{loop};
    change(program);
    try {
      loop.run();
    } catch (const ReplayDivergence& divergence) {
      diverged = divergence.divergence();
    }
  }
  std::remove(path.c_str());
  return diverged;
}

// The handler re-arms its timer with a different period than it recorded.
// REQ-OPS-13
TEST(Replay, DetectsAChangedTimerPeriod) {
  const auto divergence = replay_changed_timer_program(
      "timer_period", [](auto& program) { program.period = 3ms; });
  ASSERT_TRUE(divergence.has_value());
  EXPECT_EQ(divergence->dispatch_index, 1u);
}

// The handler no longer disarms its timer.
// REQ-OPS-13
TEST(Replay, DetectsASkippedDisarm) {
  const auto divergence = replay_changed_timer_program(
      "timer_disarm", [](auto& program) { program.disable = false; });
  ASSERT_TRUE(divergence.has_value());
  EXPECT_EQ(divergence->dispatch_index, 1u);
}

// The handler no longer exits the loop.
// REQ-OPS-13
TEST(Replay, DetectsAMissingExit) {
  const auto divergence = replay_changed_timer_program(
      "timer_exit", [](auto& program) { program.stop = false; });
  ASSERT_TRUE(divergence.has_value());
  EXPECT_EQ(divergence->dispatch_index, 1u);
}

// REQ-OPS-13
TEST(Replay, RejectsChangedOrMissingInitialSchedule) {
  const auto path = temp_path("initial_schedule");
  record_timer_program(path);
  for (int change = 0; change < 3; ++change) {
    SCOPED_TRACE(change);
    log::LogReader reader{path};
    ReplayEventLoop<> loop{reader};
    TimerProgram program{loop};
    if (change == 0) {
      loop.arm_timer(program.id, MonotonicTime::from_nanos(1'000'000), 2ms);
    }
    if (change == 1) {
      loop.arm_timer(program.id, MonotonicTime::from_nanos(2'000'000), {});
    }
    if (change == 2) loop.disarm_timer(program.id);
    try {
      loop.run();
      ADD_FAILURE() << "replay accepted mismatched initial schedule";
    } catch (const ReplayError& e) {
      EXPECT_NE(std::string{e.what()}.find(path), std::string::npos)
          << e.what();
    }
  }
  std::remove(path.c_str());
}

// A stepped recording, where the harness re-arms a timer between steps the way
// the outside world would. The replayed program does none of that: the firings
// the change produced are in the log, which is all replay needs.
TEST(Replay, ReplaysARunWhoseScheduleWasChangedBetweenSteps) {
  const auto path = temp_path("stepped_schedule");
  std::vector<float> recorded;

  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{environment,
                                            log::LogWriter{path, "test_robot"}};
    TestRobot<SimulatedEventLoop<log::LogWriter>> robot{loop, test_topics(),
                                                        2.0F};
    robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                         1ms);

    for (int i = 0; i < 10; ++i) {
      loop.inject(test_topics().sensor,
                  EventsTest::SensorMessage{i, static_cast<float>(i) * 0.25F,
                                            static_cast<float>(i) * 0.05F});
      loop.run_for(1ms);

      // Halfway through, the harness slows the control timer down.
      if (i == 4) {
        robot.control_timer().setup_periodic(loop.monotonic_now() + 2ms, 2ms);
      }
    }

    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    recorded = robot.efforts();
  }

  ASSERT_FALSE(recorded.empty());

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};
  TestRobot<ReplayEventLoop<>> robot{loop, test_topics(), 2.0F};
  robot.control_timer().setup_periodic(loop.monotonic_now() + 1ms, 1ms);

  loop.run();

  EXPECT_FALSE(loop.diverged());
  EXPECT_TRUE(loop.reached_exit());
  EXPECT_EQ(robot.efforts(), recorded);
  std::remove(path.c_str());
}

TEST(Replay, EarlyExitStopsDispatchEvenWhenCollectingDivergences) {
  const auto path = temp_path("early_exit");
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{environment,
                                            log::LogWriter{path, "exit"}};
    const auto id = loop.register_timer("tick", {});
    loop.arm_timer(id, MonotonicTime::from_nanos(1'000'000), 1ms);
    loop.run_for(3ms);
    loop.finish();
  }
  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader, ReplayEventLoop<>::Options{false}};
  int calls = 0;
  auto handler = [&](const Context&) {
    ++calls;
    loop.exit();
  };
  const auto id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(id, MonotonicTime::from_nanos(1'000'000), 1ms);
  loop.run();
  EXPECT_TRUE(loop.diverged());
  EXPECT_FALSE(loop.reached_exit());
  EXPECT_EQ(calls, 1);
  std::remove(path.c_str());
}

// Reads one of two watchers from a timer, the way a node's update() reads its
// target, and records which value it used.
template <typename Loop>
struct ReadProgram {
  struct Read {
    Context tick;
    Context used;
  };

  Loop& loop;
  bool read_setpoint{false};
  std::uint16_t sensor;
  std::uint16_t setpoint;
  std::uint16_t timer;
  std::optional<Context> last_sensor;
  std::optional<Context> last_setpoint;
  std::vector<Read> reads;

  explicit ReadProgram(Loop& event_loop) : loop{event_loop} {
    sensor = watch<EventsTest::SensorMessage, &ReadProgram::on_sensor>(
        loop, test_topics().sensor, this);
    setpoint = watch<EventsTest::SetpointMessage, &ReadProgram::on_setpoint>(
        loop, test_topics().setpoint, this);
    timer =
        loop.register_timer("control", make_thunk<&ReadProgram::tick>(this));
    loop.arm_timer(timer, MonotonicTime::from_nanos(2'000'000), 1ms);
  }
  void on_sensor(const Context& context, const EventsTest::SensorMessage&) {
    last_sensor = context;
  }
  void on_setpoint(const Context& context, const EventsTest::SetpointMessage&) {
    last_setpoint = context;
  }
  void tick(const Context& context) {
    const std::optional<Context>& used =
        read_setpoint ? last_setpoint : last_sensor;
    if (!used) return;
    loop.record_read(read_setpoint ? setpoint : sensor, context.now,
                     used->publish_time, used->sequence);
    reads.push_back(Read{context, *used});
  }
};

std::vector<ReadProgram<SimulatedEventLoop<log::LogWriter>>::Read>
record_read_program(const std::string& path) {
  SimulationEnvironment environment;
  SimulatedEventLoop<log::LogWriter> loop{environment,
                                          log::LogWriter{path, "reads"}};
  ReadProgram program{loop};
  // Published after the origin, so a read's publish time differs from its
  // timer dispatch's.
  loop.run_for(1ms);
  loop.inject(test_topics().sensor, EventsTest::SensorMessage{1, 2.0F, 3.0F});
  loop.inject(test_topics().setpoint, EventsTest::SetpointMessage{1, 4.0F});
  loop.run_for(3ms);
  loop.finish();
  EXPECT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  return program.reads;
}

// A READ record carries the reading dispatch and the value it used, so a
// session report can measure the value's age at that dispatch from the log.
TEST(Replay, ReadRecordRoundTripsWithItsFields) {
  const auto path = temp_path("read_fields");
  const auto reads = record_read_program(path);
  ASSERT_GE(reads.size(), 2u);

  log::LogReader reader{path};
  log::LogReader::Record record;
  std::size_t index = 0;
  while (reader.next(record)) {
    if (static_cast<EventKind>(record.header.kind) != EventKind::READ) continue;
    ASSERT_LT(index, reads.size());
    const auto& [tick, used] = reads[index++];
    EXPECT_EQ(record.header.source_id, 0u);  // the sensor watcher
    EXPECT_EQ(record.header.dispatch_index, tick.dispatch_index);
    EXPECT_EQ(record.header.event_time_ns, tick.event_time.nanos());
    EXPECT_EQ(record.header.now_ns, tick.now.nanos());
    EXPECT_EQ(record.header.publish_time_ns, used.publish_time.nanos());
    EXPECT_NE(used.publish_time, tick.publish_time);
    EXPECT_EQ(record.header.sequence, used.sequence);
    EXPECT_EQ(record.header.aux, 0u);
    EXPECT_EQ(record.header.payload_bytes, 0u);
  }
  EXPECT_EQ(index, reads.size());
  std::remove(path.c_str());
}

// Exact replay holds a program to the reads it recorded: the unchanged program
// replays cleanly, and one that reads another source diverges.
TEST(Replay, DetectsAReadOfADifferentSource) {
  const auto path = temp_path("read_source");
  ASSERT_FALSE(record_read_program(path).empty());
  for (const bool read_setpoint : {false, true}) {
    log::LogReader reader{path};
    ReplayEventLoop<> loop{reader};
    ReadProgram program{loop};
    program.read_setpoint = read_setpoint;
    if (read_setpoint) {
      EXPECT_THROW(loop.run(), ReplayDivergence);
    } else {
      loop.run();
      EXPECT_FALSE(loop.diverged());
      EXPECT_TRUE(loop.reached_exit());
    }
  }
  std::remove(path.c_str());
}

struct LogRecords {
  std::vector<log::RecordHeader> headers;
  std::vector<std::vector<std::byte>> payloads;
  std::vector<std::uint64_t> offsets;
};

LogRecords read_records(const std::string& path) {
  log::LogReader reader{path};
  LogRecords records;
  log::LogReader::Record record;
  while (reader.next(record)) {
    records.headers.push_back(record.header);
    records.payloads.emplace_back(record.payload.begin(), record.payload.end());
    records.offsets.push_back(record.offset);
  }
  return records;
}

void write_truncated_at_record(const std::string& src, const std::string& dst,
                               const LogRecords& original,
                               std::size_t cut_index) {
  const std::vector<char> bytes = read_file(src);
  log::FileHeader fh{};
  ASSERT_GE(bytes.size(), sizeof(fh));
  std::memcpy(&fh, bytes.data(), sizeof(fh));
  const std::size_t prefix_bytes =
      std::size_t{fh.header_bytes} +
      std::size_t{fh.manifest_count} * sizeof(log::ManifestEntry) +
      static_cast<std::size_t>(fh.schema_bytes);
  std::ofstream out{dst, std::ios::binary | std::ios::trunc};
  out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
  log::BlockEncoder encoder;
  std::vector<std::byte> block;
  if (cut_index > 0) {
    std::vector<log::PackedRecordRef> refs;
    refs.reserve(cut_index);
    for (std::size_t i = 0; i < cut_index; ++i) {
      refs.push_back({original.headers[i],
                      std::span<const std::byte>{original.payloads[i]}.first(
                          original.headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    out.write(reinterpret_cast<const char*>(block.data()),
              static_cast<std::streamsize>(block.size()));
  }
  const log::PackedRecordRef tail_ref{
      original.headers[cut_index],
      std::span<const std::byte>{original.payloads[cut_index]}.first(
          original.headers[cut_index].stored_bytes)};
  ASSERT_TRUE(encoder.Encode(
      std::span<const log::PackedRecordRef>{&tail_ref, 1}, block));
  out.write(reinterpret_cast<const char*>(block.data()), 10);
}

// A log with a GAP record replays every dispatch before the gap's first
// dropped dispatch and stops there: no divergence, no clean exit, the gap
// named, the controller's efforts the recorded run's up to there, and a
// re-recording of the replay is the log's bytes before that dispatch, then
// the replay's own EXIT. Rows: the gap starts a dispatch; it splits one, whose
// recorded part is not replayed as if whole; it lasts to the stop (closed by
// it, the EXIT after it).
// REQ-OPS-13
TEST(Replay, StopsBeforeTheDispatchAGapStartsIn) {
  const std::string original_path = temp_path("gap_original");
  const std::vector<float> recorded = record_run(original_path, 1.75F);
  const LogRecords original = read_records(original_path);
  const std::size_t n = original.headers.size();

  std::uint16_t control = 0;
  {
    log::LogReader reader{original_path};
    for (const Registration& source : reader.manifest()) {
      if (source.name == "control") control = source.id;
    }
  }
  const auto is = [&](std::size_t i, EventKind kind) {
    return original.headers[i].kind == static_cast<std::uint16_t>(kind);
  };
  // A control dispatch past the middle, its send, and the record three
  // dispatches later, where capture resumes.
  std::size_t timer = n / 2;
  while (timer < n && !(is(timer, EventKind::TIMER) &&
                        original.headers[timer].source_id == control)) {
    ++timer;
  }
  ASSERT_LT(timer + 1, n);
  ASSERT_TRUE(is(timer + 1, EventKind::SEND));
  ASSERT_EQ(original.headers[timer + 1].dispatch_index,
            original.headers[timer].dispatch_index);
  std::size_t resume = timer + 1;
  for (int dispatches = 0; resume < n; ++resume) {
    if (original.headers[resume].dispatch_index !=
            original.headers[resume - 1].dispatch_index &&
        ++dispatches == 3) {
      break;
    }
  }
  ASSERT_LT(resume, n - 1);
  const std::uint64_t dispatch = original.headers[timer].dispatch_index;
  std::size_t controls_before = 0;
  for (std::size_t i = 0; i < timer; ++i) {
    if (is(i, EventKind::TIMER) && original.headers[i].source_id == control) {
      ++controls_before;
    }
  }
  ASSERT_GT(controls_before, 0u);

  struct Row {
    const char* name;
    std::size_t first;
    std::size_t end;
    std::uint16_t flags;
  };
  const Row rows[] = {
      {"starts_a_dispatch", timer, resume, 0},
      {"splits_a_dispatch", timer + 1, resume, log::GAP_SPLITS_DISPATCH},
      {"lasts_to_the_stop", timer, n, log::GAP_CLOSED_AT_FLUSH},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    const std::string gapped_path =
        temp_path(std::string{"gapped_"} + row.name);
    const std::string replayed_path =
        temp_path(std::string{"gap_replayed_"} + row.name);
    const log::LogGap gap =
        log::CopyWithGap(original_path, gapped_path, row.first, row.end);
    ASSERT_EQ(gap.detail.flags, row.flags);
    ASSERT_EQ(gap.first_dispatch_index, dispatch);

    std::vector<float> efforts;
    {
      log::LogReader reader{gapped_path};
      ReplayEventLoop<log::LogWriter> loop{
          reader, log::LogWriter{replayed_path, "test_robot"}};
      TestRobot<ReplayEventLoop<log::LogWriter>> robot{loop, test_topics(),
                                                       1.75F};
      robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                           1ms);
      loop.run();
      EXPECT_FALSE(loop.diverged());
      EXPECT_FALSE(loop.reached_exit());
      ASSERT_TRUE(loop.stopped_at_gap().has_value());
      const log::LogGap& stopped = loop.stopped_at_gap().value();
      EXPECT_EQ(stopped.first_dispatch_index, gap.first_dispatch_index);
      EXPECT_EQ(stopped.start_ns, gap.start_ns);
      EXPECT_EQ(stopped.resumed_ns, gap.resumed_ns);
      EXPECT_EQ(stopped.detail.records, gap.detail.records);
      EXPECT_EQ(stopped.detail.last_dispatch_index,
                gap.detail.last_dispatch_index);
      EXPECT_EQ(stopped.detail.flags, row.flags);
      efforts = robot.efforts();
    }
    EXPECT_EQ(efforts, std::vector<float>(
                           recorded.begin(),
                           recorded.begin() +
                               static_cast<std::ptrdiff_t>(controls_before)));

    // The records before the dispatch the gap starts in, then one EXIT.
    const LogRecords rerecorded = read_records(replayed_path);
    ASSERT_EQ(rerecorded.headers.size(), timer + 1);
    for (std::size_t i = 0; i < timer; ++i) {
      EXPECT_EQ(std::memcmp(&rerecorded.headers[i], &original.headers[i],
                            sizeof(log::RecordHeader)),
                0)
          << "record " << i;
      EXPECT_EQ(rerecorded.payloads[i], original.payloads[i]) << "record " << i;
    }
    EXPECT_EQ(rerecorded.headers.back().kind,
              static_cast<std::uint16_t>(EventKind::EXIT));
    EXPECT_EQ(rerecorded.headers.back().dispatch_index, dispatch);

    std::remove(gapped_path.c_str());
    std::remove(replayed_path.c_str());
  }
  std::remove(original_path.c_str());
}

// A log that ends without its EXIT (a power loss cut it inside a record, or
// its writer was killed) may end inside its last dispatch, as a gap may split
// one: every dispatch before that one replays and matches the recorded run,
// that dispatch's recorded part does not replay, and the replay names it,
// with no divergence for the sends the cut lost.
// REQ-OPS-13
TEST(Replay, ALogCutInsideItsLastDispatchReplaysTheDispatchesBeforeIt) {
  const std::string path = temp_path("truncated");
  const std::string cut_path = temp_path("truncated_cut");
  const std::vector<float> recorded = record_run(path, 2.5F);
  const LogRecords original = read_records(path);
  const auto is = [&](std::size_t i, EventKind kind) {
    return original.headers[i].kind == static_cast<std::uint16_t>(kind);
  };

  // The last control send: the cut falls inside it, after its dispatch's
  // TIMER record.
  std::size_t send = original.headers.size() - 1;
  while (send > 0 && !is(send, EventKind::SEND)) --send;
  ASSERT_GT(send, 0u);
  ASSERT_TRUE(is(send - 1, EventKind::TIMER));
  const std::uint64_t dispatch = original.headers[send].dispatch_index;
  ASSERT_EQ(original.headers[send - 1].dispatch_index, dispatch);
  std::size_t controls_before = 0;
  for (std::size_t i = 0; i + 1 < send; ++i) {
    if (is(i, EventKind::TIMER)) ++controls_before;
  }
  ASSERT_GT(controls_before, 0u);
  write_truncated_at_record(path, cut_path, original, send);

  log::LogReader reader{cut_path};
  ReplayEventLoop<> loop{reader};
  TestRobot<ReplayEventLoop<>> robot{loop, test_topics(), 2.5F};
  robot.control_timer().setup_periodic(MonotonicTime::from_nanos(1'000'000),
                                       1ms);
  loop.run();

  EXPECT_TRUE(reader.truncated());
  EXPECT_FALSE(loop.diverged());
  EXPECT_FALSE(loop.reached_exit());
  EXPECT_FALSE(loop.stopped_at_gap().has_value());
  ASSERT_TRUE(loop.ended_in_dispatch().has_value());
  EXPECT_EQ(loop.ended_in_dispatch().value(), dispatch);
  EXPECT_EQ(robot.efforts(),
            std::vector<float>(recorded.begin(),
                               recorded.begin() + static_cast<std::ptrdiff_t>(
                                                      controls_before)));

  std::remove(path.c_str());
  std::remove(cut_path.c_str());
}

// A later segment of a rotated log starts mid-run: replayed as a run, it
// would hand the program inputs out of their context. Exact replay refuses it
// before anything runs, naming the log and the dispatch it starts at.
// REQ-OPS-13
TEST(Replay, RefusesALogThatDoesNotStartAtItsFirstDispatch) {
  const std::string path = temp_path("rotated");
  // Room for a few dozen records in each of eight segments.
  const std::uint64_t prefix = [&] {
    const std::string whole = temp_path("rotated_whole");
    record_run(whole, 2.5F);
    const std::uint64_t first =
        log::BlockFileOffsetOf(read_records(whole).offsets.front());
    std::remove(whole.c_str());
    return first;
  }();
  record_run(path, 2.5F, Delivery::POLL,
             log::LogWriterOptions{
                 .chunk_bytes = 256,
                 .background = false,
                 .max_bytes = 8 * (prefix + sizeof(log::BlockHeader) + 256)});
  const std::vector<std::string> segments = log::LogSegmentFiles(path);
  ASSERT_GE(segments.size(), 2u);
  ASSERT_EQ(segments.back(), path);

  std::uint64_t first_dispatch = 0;
  for (const log::RecordHeader& header : read_records(path).headers) {
    if (header.dispatch_index != 0) {
      first_dispatch = header.dispatch_index;
      break;
    }
  }
  ASSERT_GT(first_dispatch, 1u);

  log::LogReader reader{path};
  try {
    ReplayEventLoop<> loop{reader};
    ADD_FAILURE() << "replay accepted a log starting at dispatch "
                  << first_dispatch;
  } catch (const ReplayError& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find(path), std::string::npos) << what;
    EXPECT_NE(what.find("dispatch " + std::to_string(first_dispatch)),
              std::string::npos)
        << what;
  }

  for (const std::string& segment : segments) std::remove(segment.c_str());
  std::remove(log::CappedMarkerPath(path).c_str());
}

// Sends three commands from its constructor, outside any dispatch, as a
// node announcing its initial state does, then ticks.
template <typename Loop>
struct StartupSender {
  Sender<Loop, EventsTest::CommandMessage> command;
  Timer<Loop> tick;
  int ticks{0};

  explicit StartupSender(Loop& loop)
      : command{make_sender<EventsTest::CommandMessage>(loop,
                                                        "/replay/startup")},
        tick{make_timer<&StartupSender::on_tick>(loop, "tick", this)} {
    for (int i = 0; i < 3; ++i) {
      command.send(EventsTest::CommandMessage{i, static_cast<float>(i), 1});
    }
    tick.setup_periodic(MonotonicTime::from_nanos(1'000'000), 1ms);
  }
  void on_tick(const Context&) { ++ticks; }
};

// A gap that starts outside any dispatch (a constructor's sends dropped) is a
// gap like any: the replayed constructor's sends past it are not divergences,
// no dispatch replays, and the stop names the gap.
// REQ-OPS-13
TEST(Replay, AGapOutsideAnyDispatchStopsBeforeTheFirstDispatch) {
  const std::string original_path = temp_path("startup_original");
  const std::string gapped_path = temp_path("startup_gapped");
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{
        environment, log::LogWriter{original_path, "startup"}};
    StartupSender program{loop};
    loop.run_for(3ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    ASSERT_GT(program.ticks, 0);
  }
  const LogRecords original = read_records(original_path);
  ASSERT_GE(original.headers.size(), 4u);
  for (std::size_t i = 0; i < 3; ++i) {
    ASSERT_EQ(original.headers[i].kind,
              static_cast<std::uint16_t>(EventKind::SEND));
    ASSERT_EQ(original.headers[i].dispatch_index, 0u);
  }
  // The second send dropped; capture resumes at the third.
  const log::LogGap gap = log::CopyWithGap(original_path, gapped_path, 1, 2);
  ASSERT_EQ(gap.first_dispatch_index, 0u);

  log::LogReader reader{gapped_path};
  ReplayEventLoop<> loop{reader};
  std::optional<StartupSender<ReplayEventLoop<>>> program;
  EXPECT_NO_THROW(program.emplace(loop));
  ASSERT_TRUE(program.has_value());
  EXPECT_NO_THROW(loop.run());
  EXPECT_FALSE(loop.diverged());
  EXPECT_FALSE(loop.reached_exit());
  ASSERT_TRUE(loop.stopped_at_gap().has_value());
  EXPECT_EQ(loop.stopped_at_gap().value().start_ns, gap.start_ns);
  EXPECT_EQ(program->ticks, 0);
  std::remove(original_path.c_str());
  std::remove(gapped_path.c_str());
}

// A log cut while its program was constructed (inside a send from its
// constructor, so with no record at all or some of those sends) ends before
// the first dispatch, as a gap there does: the replayed constructor's sends
// past the cut are not divergences, no dispatch replays, and the replay
// names the cut.
// REQ-OPS-13
TEST(Replay, ALogCutDuringConstructionEndsBeforeTheFirstDispatch) {
  const std::string original_path = temp_path("startup_cut_original");
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{
        environment, log::LogWriter{original_path, "startup"}};
    StartupSender program{loop};
    loop.run_for(3ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  }
  const LogRecords original = read_records(original_path);
  ASSERT_GE(original.headers.size(), 4u);
  ASSERT_EQ(original.headers[1].dispatch_index, 0u);
  const std::vector<char> bytes = read_file(original_path);
  // Cut inside the first send, then inside the second.
  for (const std::size_t send : {std::size_t{0}, std::size_t{1}}) {
    SCOPED_TRACE(send == 0 ? "no record" : "one of three sends");
    const std::string cut_path = temp_path("startup_cut");
    write_truncated_at_record(original_path, cut_path, original, send);
    log::LogReader reader{cut_path};
    ReplayEventLoop<> loop{reader};
    std::optional<StartupSender<ReplayEventLoop<>>> program;
    EXPECT_NO_THROW(program.emplace(loop));
    ASSERT_TRUE(program.has_value());
    EXPECT_NO_THROW(loop.run());
    EXPECT_FALSE(loop.diverged());
    EXPECT_FALSE(loop.reached_exit());
    ASSERT_TRUE(loop.ended_in_dispatch().has_value());
    EXPECT_EQ(loop.ended_in_dispatch().value(), 0u);
    EXPECT_EQ(program->ticks, 0);
    std::remove(cut_path.c_str());
  }
  std::remove(original_path.c_str());
}

// Records lost between intact ones would replay a run the program never
// made, so exact replay refuses the log (input replay stops at them or
// refuses them).
// REQ-OPS-13
TEST(Replay, RefusesALogMissingADamagedRecord) {
  const std::string path = temp_path("damaged");
  record_run(path, 2.5F);

  const LogRecords original = read_records(path);
  ASSERT_GT(original.headers.size(), 4u);
  const std::size_t target = original.headers.size() / 2;
  const std::vector<char> bytes = read_file(path);
  log::FileHeader fh{};
  ASSERT_GE(bytes.size(), sizeof(fh));
  std::memcpy(&fh, bytes.data(), sizeof(fh));
  const std::size_t prefix_bytes =
      std::size_t{fh.header_bytes} +
      std::size_t{fh.manifest_count} * sizeof(log::ManifestEntry) +
      static_cast<std::size_t>(fh.schema_bytes);
  ASSERT_LE(prefix_bytes, bytes.size());

  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
  log::BlockEncoder encoder;
  std::vector<std::byte> block;
  const auto emit_range = [&](std::size_t first, std::size_t last,
                              bool corrupt) {
    if (first >= last) return;
    std::vector<log::PackedRecordRef> refs;
    refs.reserve(last - first);
    for (std::size_t i = first; i < last; ++i) {
      refs.push_back({original.headers[i],
                      std::span<const std::byte>{original.payloads[i]}.first(
                          original.headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    if (corrupt && block.size() > sizeof(log::BlockHeader)) {
      block[sizeof(log::BlockHeader)] ^= std::byte{1};
    }
    out.write(reinterpret_cast<const char*>(block.data()),
              static_cast<std::streamsize>(block.size()));
  };
  emit_range(0, target, false);
  emit_range(target, target + 1, true);
  emit_range(target + 1, original.headers.size(), false);
  out.close();

  log::LogReader reader{path};
  try {
    ReplayEventLoop<> loop{reader};
    ADD_FAILURE() << "replay accepted a log missing damaged records";
  } catch (const ReplayError& e) {
    EXPECT_NE(std::string{e.what()}.find(path), std::string::npos) << e.what();
  }
  EXPECT_EQ(reader.damage().spans, 1u);

  std::remove(path.c_str());
}

// Mostly trailing zeros, like a hardware packet: the log stores only the
// leading bytes of each one. A framework-style byte layout, so it carries a
// hand-made identity rather than a generated descriptor.
struct Padded {
  std::array<std::byte, 256> bytes{};
};

const talos::schema::Identity kPaddedSchema{"replay_test.Padded", 0x9add};

// Echoes every message it receives, with `mark` in the last byte.
template <typename Loop>
struct PaddedEcho {
  Loop& loop;
  std::byte mark{0};
  std::uint16_t sender{0};
  std::vector<std::vector<std::byte>> received;

  explicit PaddedEcho(Loop& event_loop) : loop{event_loop} {
    loop.register_watcher("/replay/padded_in", sizeof(Padded), alignof(Padded),
                          kPaddedSchema, make_thunk<&PaddedEcho::echo>(this));
    sender = loop.register_sender("/replay/padded_out", sizeof(Padded),
                                  alignof(Padded), kPaddedSchema);
  }

  void echo(const Context&, std::span<const std::byte> payload) {
    received.emplace_back(payload.begin(), payload.end());
    // A Padded, whatever the payload's size: a fixed-size copy has a last
    // byte to mark, where a copy of an empty payload would not.
    Padded out{};
    std::copy_n(payload.begin(), std::min(payload.size(), out.bytes.size()),
                out.bytes.begin());
    out.bytes.back() = mark;
    loop.send_message(sender, std::as_bytes(std::span{&out, std::size_t{1}}));
  }
};

// Replay restores the padding the log left out: handlers see the full
// recorded bytes, sends are checked against all of them, and the replay
// re-records the identical log.
TEST(Replay, RestoresTrailingZerosTheLogDoesNotStore) {
  const auto original_path = temp_path("padded_a");
  const auto replayed_path = temp_path("padded_b");

  std::vector<std::vector<std::byte>> recorded;
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{
        environment, log::LogWriter{original_path, "padded"}};
    PaddedEcho echo{loop};
    for (int i = 0; i < 4; ++i) {
      Padded message{};
      message.bytes[0] = static_cast<std::byte>(i);  // a leading zero at i == 0
      message.bytes[2] = std::byte{9};
      if (i == 3) message.bytes[200] = std::byte{7};
      loop.inject("/replay/padded_in", message);
      loop.run_for(1ms);
    }
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    recorded = echo.received;
  }
  ASSERT_EQ(recorded.size(), 4u);

  {
    log::LogReader reader{original_path};
    log::LogReader::Record record;
    std::size_t trimmed = 0;
    while (reader.next(record)) {
      if (record.header.stored_bytes < record.header.payload_bytes) ++trimmed;
    }
    EXPECT_EQ(trimmed, 8u) << "every message and echo should drop padding";
  }

  {
    log::LogReader reader{original_path};
    ReplayEventLoop<log::LogWriter> loop{
        reader, log::LogWriter{replayed_path, "padded"}};
    PaddedEcho echo{loop};
    loop.run();
    EXPECT_FALSE(loop.diverged());
    EXPECT_EQ(echo.received, recorded);
  }

  auto original = read_file(original_path);
  auto replayed = read_file(replayed_path);
  ASSERT_EQ(original.size(), replayed.size());
  for (std::size_t i = 0; i < WALL_CLOCK_BYTES; ++i) {
    original[WALL_CLOCK_OFFSET + i] = 0;
    replayed[WALL_CLOCK_OFFSET + i] = 0;
  }
  EXPECT_EQ(original, replayed);

  // A byte the log left out is still compared: writing into the padding is a
  // different send.
  log::LogReader reader{original_path};
  ReplayEventLoop<> loop{reader};
  PaddedEcho echo{loop};
  echo.mark = std::byte{1};
  EXPECT_THROW(loop.run(), ReplayDivergence);

  std::remove(original_path.c_str());
  std::remove(replayed_path.c_str());
}

// ReplayEventLoop enforces the same single-threaded RunScope invariants as the
// live and simulated loops: re-entrant run() from inside a callback throws
// without disturbing now_ or in_run_, and cross-thread arm_timer/disarm_timer
// calls during run() throw std::logic_error.
// REQ-RT-04
TEST(Replay, ReentrantRunAndCrossThreadTimerChangesAreRejected) {
  const std::string path = temp_path("rt04_replay");
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{environment,
                                            log::LogWriter{path, "rt04"}};
    const auto id = loop.register_timer("tick", Thunk{});
    loop.arm_timer(id, MonotonicTime::from_nanos(1'000'000), 1ms);
    loop.run_for(2ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  }

  log::LogReader reader{path};
  ReplayEventLoop<> loop{reader};

  int calls = 0;
  bool arm_rejected = false;
  bool disarm_rejected = false;
  std::uint16_t timer_id = 0;
  auto handler = [&](const Context& context) {
    ++calls;
    if (calls != 1) return;
    EXPECT_THROW(loop.run(), std::logic_error);
    EXPECT_EQ(calls, 1) << "re-entrant run dispatched a nested callback";
    EXPECT_EQ(loop.now_impl(), context.now)
        << "rejected re-entrant run overwrote now_";

    std::thread other{[&] {
      try {
        loop.arm_timer(timer_id, context.now + 1ms, 1ms);
      } catch (const std::logic_error&) {
        arm_rejected = true;
      }
      try {
        loop.disarm_timer(timer_id);
      } catch (const std::logic_error&) {
        disarm_rejected = true;
      }
    }};
    other.join();
  };

  timer_id = loop.register_timer("tick", make_thunk(&handler));
  loop.arm_timer(timer_id, MonotonicTime::from_nanos(1'000'000), 1ms);

  loop.run();
  EXPECT_FALSE(loop.diverged());
  EXPECT_TRUE(loop.reached_exit());
  EXPECT_EQ(calls, 2);
  EXPECT_TRUE(arm_rejected) << "cross-thread arm_timer was not rejected";
  EXPECT_TRUE(disarm_rejected) << "cross-thread disarm_timer was not rejected";

  std::remove(path.c_str());
}

// REQ-CONTRACT-03, REQ-RT-06: send_at inside dispatch records and replays
// caller-supplied publish_time deterministically.
TEST(Replay, SendAtInsideDispatchReplaysDeterministically) {
  const std::string path = temp_path("send_at_sim");
  const MonotonicTime custom_publish = MonotonicTime::from_nanos(3'000'000);
  {
    SimulationEnvironment environment;
    SimulatedEventLoop<log::LogWriter> loop{
        environment, log::LogWriter{path, "send_at_sim"}};
    loop.set_delivery(Delivery::ON_PUBLISH);

    const std::uint16_t sender_id = loop.register_sender(
        "/replay/send_at", sizeof(EventsTest::SensorMessage),
        alignof(EventsTest::SensorMessage),
        talos::schema::Of<EventsTest::SensorMessage>());
    std::vector<MonotonicTime> seen_publish_times;
    auto on_msg = [&](const Context& context, std::span<const std::byte>) {
      seen_publish_times.push_back(context.publish_time);
    };
    const std::uint16_t watcher_id = loop.register_watcher(
        "/replay/send_at", sizeof(EventsTest::SensorMessage),
        alignof(EventsTest::SensorMessage),
        talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_msg));
    loop.set_prompt(watcher_id);

    auto on_timer = [&](const Context&) {
      const EventsTest::SensorMessage msg{7, 1.0F, 2.0F};
      EXPECT_TRUE(loop.send_at(sender_id,
                               std::as_bytes(std::span{&msg, std::size_t{1}}),
                               custom_publish));
    };
    const std::uint16_t timer_id =
        loop.register_timer("send_at_tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, MonotonicTime::from_nanos(10'000'000),
                   Duration::zero());
    loop.run_for(15ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    ASSERT_EQ(seen_publish_times.size(), 1u);
    EXPECT_EQ(seen_publish_times[0], custom_publish);
  }

  log::LogReader reader{path};
  ReplayEventLoop<> replay{reader};
  replay.register_sender("/replay/send_at", sizeof(EventsTest::SensorMessage),
                         alignof(EventsTest::SensorMessage),
                         talos::schema::Of<EventsTest::SensorMessage>());
  std::vector<MonotonicTime> replayed_publish_times;
  auto on_msg = [&](const Context& context, std::span<const std::byte>) {
    replayed_publish_times.push_back(context.publish_time);
  };
  replay.register_watcher("/replay/send_at", sizeof(EventsTest::SensorMessage),
                          alignof(EventsTest::SensorMessage),
                          talos::schema::Of<EventsTest::SensorMessage>(),
                          make_thunk(&on_msg));
  auto on_timer = [&](const Context&) {
    const EventsTest::SensorMessage msg{7, 1.0F, 2.0F};
    EXPECT_TRUE(replay.send_at(
        0, std::as_bytes(std::span{&msg, std::size_t{1}}), custom_publish));
  };
  replay.register_timer("send_at_tick", make_thunk(&on_timer));
  replay.arm_timer(2, MonotonicTime::from_nanos(10'000'000), Duration::zero());
  replay.run();
  EXPECT_FALSE(replay.diverged());
  EXPECT_TRUE(replay.reached_exit());
  ASSERT_EQ(replayed_publish_times.size(), 1u);
  EXPECT_EQ(replayed_publish_times[0], custom_publish);

  std::remove(path.c_str());
}

// REQ-RT-06: watch_fd send_at outside dispatch updates counters without
// emitting corrupt EventKind::SEND records into replay logs.
TEST(Replay, WatchFdSendAtSkipsSendRecordAndReplaysCleanly) {
  static std::int64_t g_fake_now_ns = 1'000'000;
  g_fake_now_ns = 1'000'000;
  const std::string topic = "/replay_watch_fd_send_at";
  const std::string path = temp_path("watch_fd_send_at");
  ::shm_unlink(topic.c_str());

  int fds[2]{-1, -1};
  ASSERT_EQ(::pipe(fds), 0);
  const char wake_byte = 1;
  ASSERT_EQ(::write(fds[1], &wake_byte, 1), 1);

  constexpr std::int64_t kCustomPublishNs = 420'000;
  {
    RealtimeEventLoop<log::LogWriter>::Options options;
    options.delivery = Delivery::BEFORE_TIMERS;
    options.now = [] { return MonotonicTime::from_nanos(g_fake_now_ns); };
    RealtimeEventLoop<log::LogWriter> loop{
        log::LogWriter{path, "watch_fd_send_at"}, options};

    const std::uint16_t sender_id =
        loop.register_sender(topic, sizeof(EventsTest::SensorMessage),
                             alignof(EventsTest::SensorMessage),
                             talos::schema::Of<EventsTest::SensorMessage>());
    std::vector<MonotonicTime> received_publish_times;
    auto on_msg = [&](const Context& context, std::span<const std::byte>) {
      received_publish_times.push_back(context.publish_time);
    };
    const std::uint16_t watcher_id = loop.register_watcher(
        topic, sizeof(EventsTest::SensorMessage),
        alignof(EventsTest::SensorMessage),
        talos::schema::Of<EventsTest::SensorMessage>(), make_thunk(&on_msg));
    auto on_timer = [&](const Context&) {
      g_fake_now_ns = 3'000'000;
      loop.exit();
    };
    const std::uint16_t timer_id =
        loop.register_timer("tick", make_thunk(&on_timer));
    loop.arm_timer(timer_id, MonotonicTime::from_nanos(2'000'000),
                   Duration::zero());

    loop.watch_fd(fds[0], [&] {
      char buf = 0;
      if (::read(fds[0], &buf, 1) == 1) {
        const EventsTest::SensorMessage msg{99, 3.0F, 4.0F};
        EXPECT_TRUE(loop.send_at(sender_id,
                                 std::as_bytes(std::span{&msg, std::size_t{1}}),
                                 MonotonicTime::from_nanos(kCustomPublishNs)));
        g_fake_now_ns = 2'000'000;
      }
    });

    loop.run_until(MonotonicTime::from_nanos(5'000'000));

    EXPECT_EQ(loop.source_counters()[sender_id].events.load(), 1u);
    EXPECT_EQ(loop.source_counters()[sender_id].sequence.load(), 0u);
    EXPECT_EQ(loop.source_counters()[sender_id].last_now_ns.load(), 1'000'000);
    ASSERT_EQ(received_publish_times.size(), 1u);
    EXPECT_EQ(received_publish_times[0].nanos(), kCustomPublishNs);
    (void)watcher_id;
  }

  ::close(fds[0]);
  ::close(fds[1]);
  ::shm_unlink(topic.c_str());

  // Log must contain zero SEND records and zero dispatch_index == 0 records.
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    std::size_t message_records = 0;
    while (reader.next(record)) {
      EXPECT_NE(static_cast<EventKind>(record.header.kind), EventKind::SEND);
      EXPECT_GT(record.header.dispatch_index, 0u);
      if (static_cast<EventKind>(record.header.kind) == EventKind::MESSAGE) {
        ++message_records;
        EXPECT_EQ(record.header.publish_time_ns, kCustomPublishNs);
      }
    }
    EXPECT_EQ(message_records, 1u);
  }

  // Downstream message replays cleanly with ReplayEventLoop.
  {
    log::LogReader reader{path};
    ReplayEventLoop<> replay{reader};
    replay.register_sender(topic, sizeof(EventsTest::SensorMessage),
                           alignof(EventsTest::SensorMessage),
                           talos::schema::Of<EventsTest::SensorMessage>());
    std::vector<MonotonicTime> replayed_publish_times;
    auto on_msg = [&](const Context& context, std::span<const std::byte>) {
      replayed_publish_times.push_back(context.publish_time);
    };
    replay.register_watcher(topic, sizeof(EventsTest::SensorMessage),
                            alignof(EventsTest::SensorMessage),
                            talos::schema::Of<EventsTest::SensorMessage>(),
                            make_thunk(&on_msg));
    auto on_replay_timer = [&](const Context&) { replay.exit(); };
    replay.register_timer("tick", make_thunk(&on_replay_timer));
    replay.arm_timer(2, MonotonicTime::from_nanos(2'000'000), Duration::zero());
    replay.run();
    EXPECT_FALSE(replay.diverged());
    EXPECT_TRUE(replay.reached_exit());
    ASSERT_EQ(replayed_publish_times.size(), 1u);
    EXPECT_EQ(replayed_publish_times[0].nanos(), kCustomPublishNs);
  }

  std::remove(path.c_str());
}

}  // namespace
}  // namespace talos::event
