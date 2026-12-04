// Input replay (input_replay.h): a program that was not in a recorded
// session, driven from the topics the session logged, computes what it would
// have computed had it been there -- and computes it the same way every time.

#include "talOS/events/input_replay.h"

#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <ostream>
#include <random>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/session_manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using testing::TestRobot;
using testing::Topics;
using Loop = SimulatedEventLoop<log::LogWriter>;

// Not zero, so a replay that starts its clock anywhere but the recorded
// origin shows.
constexpr MonotonicTime kOrigin = MonotonicTime::from_nanos(7'000'000'000);
constexpr int kSessionMs = 60;
constexpr float kGain = 2.5F;

const Topics kTopics{"/input/sensor", "/input/setpoint", "/consumer/command"};

std::string TempDir(const std::string& name) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} /
      ("talos_input_replay_" + name + "_" + std::to_string(::getpid()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir.string();
}

// Options for a log this process writes and reads back: one chunk, which
// start() grows to fit the largest record, written synchronously, with no
// power-loss sync (LogDurability's cases in log_test.cc prove that sync).
log::LogWriterOptions ReadBackLogOptions() {
  return {.chunk_bytes = 4096,
          .chunk_count = 1,
          .background = false,
          .sink_ops = {.durable_sync = [](int) { return 0; }}};
}

// The session's writer of /input/sensor: one reading every 2 ms.
class Producer {
 public:
  explicit Producer(Loop& loop)
      : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)},
        tick_{make_timer<&Producer::on_tick>(loop, "tick", this)} {
    tick_.setup_periodic(loop.monotonic_now() + 2ms, 2ms);
  }

 private:
  void on_tick(const Context&) {
    ++count_;
    sensor_.send(EventsTest::SensorMessage{count_,
                                           0.25F * static_cast<float>(count_),
                                           0.05F * static_cast<float>(count_)});
  }

  Sender<Loop, EventsTest::SensorMessage> sensor_;
  Timer<Loop> tick_;
  int count_{0};
};

// Reads both inputs and nothing else. It is the only log of
// /input/setpoint, whose writer (the harness) keeps none.
class Observer {
 public:
  explicit Observer(Loop& loop) {
    watch<EventsTest::SensorMessage, &Observer::on_sensor>(loop, kTopics.sensor,
                                                           this);
    watch<EventsTest::SetpointMessage, &Observer::on_setpoint>(
        loop, kTopics.setpoint, this);
  }

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {}
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&) {}
};

struct Sent {
  std::int64_t now_ns;
  std::vector<std::byte> payload;
  bool operator==(const Sent&) const = default;
};

// Every message `log_path`'s program sent, with when.
std::vector<Sent> Sends(const std::string& log_path) {
  log::LogReader reader{log_path};
  std::vector<Sent> sent;
  log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind == static_cast<std::uint16_t>(EventKind::SEND)) {
      sent.push_back({record.header.now_ns,
                      {record.payload.begin(), record.payload.end()}});
    }
  }
  return sent;
}

// Records a session of a producer and an observer into `session_dir`, with
// the consumer running live beside them into `live_log` (outside the
// session). Returns the live consumer's efforts.
std::vector<float> RecordSession(const std::string& session_dir,
                                 const std::string& live_log) {
  SimulationEnvironment environment;
  const Loop::Options options{.start = kOrigin};
  Loop producer_loop{environment,
                     log::LogWriter{session_dir + "/producer.tlog", "producer",
                                    ReadBackLogOptions()},
                     options};
  Loop observer_loop{environment,
                     log::LogWriter{session_dir + "/observer.tlog", "observer",
                                    ReadBackLogOptions()},
                     options};
  Loop consumer_loop{environment,
                     log::LogWriter{live_log, "consumer", ReadBackLogOptions()},
                     options};
  Producer producer{producer_loop};
  Observer observer{observer_loop};
  TestRobot<Loop> consumer{consumer_loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);

  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    if (ms % 10 == 5) {
      // Publish between drains: ordering within one exact tick is not part of
      // input replay, which feeds each publication before that tick's drain.
      producer_loop.run_until(now - 500us);
      producer_loop.inject(
          kTopics.setpoint,
          EventsTest::SetpointMessage{ms, 0.1F * static_cast<float>(ms)});
    }
    producer_loop.run_until(now);
    observer_loop.run_until(now);
    consumer_loop.run_until(now);
  }
  producer_loop.finish();
  observer_loop.finish();
  consumer_loop.finish();
  return consumer.efforts();
}

struct Replayed {
  std::vector<float> efforts;
  InputReplayReport report;
};

// The consumer, which the session never ran, fed from it.
Replayed ReplayConsumer(const RecordedSession& session,
                        const std::string& log_path) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{log_path, "consumer", ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
  InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  return {consumer.efforts(), std::move(report)};
}

TEST(InputReplay, ANewConsumerComputesWhatItWouldHaveLiveAndDeterministically) {
  const std::string dir = TempDir("session");
  const std::string out = TempDir("out");
  const std::vector<float> live = RecordSession(dir, out + "/live.tlog");

  const RecordedSession session{dir};
  EXPECT_EQ(session.log_paths().size(), 2u);
  EXPECT_EQ(session.start(), kOrigin);
  EXPECT_EQ(session.end(), kOrigin + std::chrono::milliseconds{kSessionMs});
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  const RecordedTopic* setpoint = session.find(kTopics.setpoint);
  ASSERT_NE(sensor, nullptr);
  ASSERT_NE(setpoint, nullptr);
  // Sent by the producer and received by the observer: kept once.
  EXPECT_EQ(sensor->recorded_by, "producer");
  EXPECT_EQ(sensor->message_count, static_cast<std::size_t>(kSessionMs / 2));
  // Only a reader logged it.
  EXPECT_EQ(setpoint->recorded_by, "observer");
  EXPECT_EQ(setpoint->message_count, 6u);
  EXPECT_EQ(session.find(kTopics.command), nullptr);

  const Replayed first = ReplayConsumer(session, out + "/first.tlog");
  const Replayed second = ReplayConsumer(session, out + "/second.tlog");

  ASSERT_EQ(first.report.fed.size(), 2u);
  EXPECT_EQ(first.report.fed[0].topic, kTopics.sensor);
  EXPECT_EQ(first.report.fed[0].messages, sensor->message_count);
  EXPECT_EQ(first.report.fed[1].topic, kTopics.setpoint);
  EXPECT_EQ(first.report.fed[1].messages, setpoint->message_count);
  EXPECT_TRUE(first.report.unrecorded.empty());

  // The inputs reached it: the error moves as readings and setpoints arrive.
  ASSERT_EQ(first.efforts.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_NE(first.efforts.front(), first.efforts.back());
  // Delivered when a live reader would have had them.
  EXPECT_EQ(first.efforts, live);
  EXPECT_EQ(Sends(out + "/first.tlog"), Sends(out + "/live.tlog"));
  // And the same every time.
  EXPECT_EQ(second.efforts, first.efforts);
  const std::vector<Sent> sends = Sends(out + "/first.tlog");
  EXPECT_EQ(sends.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_EQ(Sends(out + "/second.tlog"), sends);

  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

struct MessageTimes {
  std::vector<Context> contexts;

  void receive(const Context& context, const EventsTest::SensorMessage&) {
    contexts.push_back(context);
  }
};

TEST(InputReplay, ReaderOnlyLogFeedsAtPublicationRatherThanDelayedReceipt) {
  const std::string dir = TempDir("delayed_reader");
  {
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{dir + "/reader.tlog", "reader", ReadBackLogOptions()},
        Loop::Options{.tick_period = 10ms, .start = kOrigin}};
    MessageTimes observed;
    watch<EventsTest::SensorMessage, &MessageTimes::receive>(
        loop, kTopics.sensor, &observed);
    loop.run_for(2ms);
    loop.inject(kTopics.sensor, EventsTest::SensorMessage{1, 2.0F, 3.0F});
    loop.run_until(kOrigin + 10ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    ASSERT_EQ(observed.contexts.size(), 1u);
    EXPECT_EQ(observed.contexts[0].now, kOrigin + 10ms);
    EXPECT_EQ(observed.contexts[0].publish_time, kOrigin + 2ms);
  }
  const RecordedSession session{dir};
  ASSERT_EQ(session.messages().size(), 1u);
  EXPECT_EQ(session.messages()[0].time, kOrigin + 2ms);

  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment, SimulatedEventLoop<>::Options{.start = session.start()}};
  MessageTimes replayed;
  watch<EventsTest::SensorMessage, &MessageTimes::receive>(loop, kTopics.sensor,
                                                           &replayed);
  const auto report = ReplayInputs(loop, environment, session);
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(report.fed[0].messages, 1u);
  ASSERT_EQ(replayed.contexts.size(), 1u);
  EXPECT_EQ(replayed.contexts[0].now, kOrigin + 2ms);
  EXPECT_EQ(replayed.contexts[0].publish_time, kOrigin + 2ms);
  std::filesystem::remove_all(dir);
}

// Sends one reading from its constructor, before its loop's first dispatch.
class InitialSender {
 public:
  InitialSender(Loop& loop, int value)
      : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)} {
    sensor_.send(EventsTest::SensorMessage{value, 1.0F, 1.0F});
  }

 private:
  Sender<Loop, EventsTest::SensorMessage> sensor_;
};

// A send made before the first dispatch (a constructor's initial state) is
// published at its loop's origin, which is what its readers saw; a node the
// session did not run is fed it then, so a restarted writer's initial
// message arrives at the restart, not at the session's start.
// REQ-OPS-14
TEST(InputReplay, FeedsAConstructorSendAtItsRunsOrigin) {
  const std::string dir = TempDir("constructor_send");
  const MonotonicTime restart = kOrigin + 50ms;
  {
    // One environment: the restarted writer continues the topic's sequence,
    // as it does on a session's shared memory.
    SimulationEnvironment environment;
    for (const auto& [name, start, value] :
         {std::tuple{"/writer.tlog", kOrigin, 1},
          std::tuple{"/writer_restarted.tlog", restart, 2}}) {
      Loop loop{environment,
                log::LogWriter{dir + name, "writer", ReadBackLogOptions()},
                Loop::Options{.start = start}};
      const InitialSender sender{loop, value};
      loop.run_until(start + 10ms);
      loop.finish();
      ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    }
  }
  const RecordedSession session{dir};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment, SimulatedEventLoop<>::Options{.start = session.start()}};
  MessageTimes replayed;
  watch<EventsTest::SensorMessage, &MessageTimes::receive>(loop, kTopics.sensor,
                                                           &replayed);
  ReplayInputs(loop, environment, session);
  ASSERT_EQ(replayed.contexts.size(), 2u);
  EXPECT_EQ(replayed.contexts[0].publish_time, kOrigin);
  EXPECT_EQ(replayed.contexts[1].publish_time, restart);
  EXPECT_EQ(replayed.contexts[1].now, restart);
  std::filesystem::remove_all(dir);
}

// Reads /input/sensor as a type of the same size that is not the one the
// session recorded.
class Misreader {
 public:
  explicit Misreader(Loop& loop) {
    watch<EventsTest::OtherSensorMessage, &Misreader::on_sensor>(
        loop, kTopics.sensor, this);
  }

 private:
  void on_sensor(const Context&, const EventsTest::OtherSensorMessage&) {}
};

// REQ-OPS-14
TEST(InputReplay, RefusesATopicRecordedWithAnotherSchemaBeforeDispatch) {
  static_assert(sizeof(EventsTest::OtherSensorMessage) ==
                sizeof(EventsTest::SensorMessage));
  const std::string dir = TempDir("mismatch");
  RecordSession(dir, TempDir("mismatch_live") + "/live.tlog");
  const RecordedSession session{dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{TempDir("mismatch_out") + "/misreader.tlog",
                           "misreader", ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Misreader misreader{loop};
  try {
    ReplayInputs(loop, environment, session);
    ADD_FAILURE() << "accepted topic recorded with another schema";
  } catch (const ReplayError& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find(talos::schema::Of<EventsTest::SensorMessage>().name),
              std::string::npos)
        << what;
    EXPECT_NE(
        what.find(talos::schema::Of<EventsTest::OtherSensorMessage>().name),
        std::string::npos)
        << what;
  }
  // Refused before anything ran.
  EXPECT_EQ(loop.dispatch_count(), 0u);
  std::filesystem::remove_all(dir);
}

// Reads the recorded sensor and a topic the session never had.
class Wanderer {
 public:
  explicit Wanderer(Loop& loop) {
    watch<EventsTest::SensorMessage, &Wanderer::on_sensor>(loop, kTopics.sensor,
                                                           this);
    watch<EventsTest::SensorMessage, &Wanderer::on_sensor>(
        loop, "/elsewhere/sensor", this);
  }
  int readings{0};

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
};

TEST(InputReplay, ReportsTopicsTheSessionNeverRecorded) {
  const std::string dir = TempDir("unrecorded");
  RecordSession(dir, TempDir("unrecorded_live") + "/live.tlog");
  const RecordedSession session{dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{TempDir("unrecorded_out") + "/wanderer.tlog",
                           "wanderer", ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Wanderer wanderer{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  ASSERT_EQ(report.unrecorded.size(), 1u);
  EXPECT_EQ(report.unrecorded[0], "/elsewhere/sensor");
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(wanderer.readings, kSessionMs / 2);
  std::filesystem::remove_all(dir);
}

// Replaces `path`'s records from the first dispatch that starts at or after
// `at` through the next two with the GAP record the writer would write for
// them (log/gap_testing.h).
log::LogGap MarkGap(const std::string& path, MonotonicTime at) {
  std::vector<log::RecordHeader> headers;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) headers.push_back(record.header);
  }
  const auto starts = [&](std::size_t i) {
    const auto kind = static_cast<EventKind>(headers[i].kind);
    return (kind == EventKind::TIMER || kind == EventKind::MESSAGE) &&
           (i == 0 ||
            headers[i].dispatch_index != headers[i - 1].dispatch_index);
  };
  std::size_t first = 0;
  while (first < headers.size() &&
         !(starts(first) && headers[first].now_ns >= at.nanos())) {
    ++first;
  }
  std::size_t end = first + 1;
  for (int dispatches = 0; end < headers.size(); ++end) {
    if (starts(end) && ++dispatches == 3) break;
  }
  if (end >= headers.size()) {
    throw std::invalid_argument("MarkGap: " + path + " ends before the gap");
  }
  const std::string copy = path + ".gap";
  const log::LogGap gap = log::CopyWithGap(path, copy, first, end);
  std::filesystem::rename(copy, path);
  return gap;
}

// The consumer's control ticks (one per millisecond from the origin) before
// `at`.
std::size_t TicksBefore(MonotonicTime at) {
  std::size_t ticks = 0;
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    if (kOrigin + std::chrono::milliseconds{ms} < at) ++ticks;
  }
  return ticks;
}

// How long the consumer's construction took live in RecordLateConsumer: its
// run, and so its control timer's schedule, begins this long after its
// origin.
constexpr Duration kLateRun = 5ms;

// Records the producer and the consumer into `session_dir`, the consumer's
// run starting kLateRun after its origin, as a slow constructor makes it.
void RecordLateConsumer(const std::string& session_dir) {
  SimulationEnvironment environment;
  Loop producer_loop{environment,
                     log::LogWriter{session_dir + "/producer.tlog", "producer",
                                    ReadBackLogOptions()},
                     Loop::Options{.start = kOrigin}};
  Loop consumer_loop{
      environment,
      log::LogWriter{session_dir + "/consumer.tlog", "consumer",
                     ReadBackLogOptions()},
      Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
  Producer producer{producer_loop};
  TestRobot<Loop> consumer{consumer_loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    producer_loop.run_until(now);
    consumer_loop.run_until(now);
  }
  producer_loop.finish();
  consumer_loop.finish();
}

// Reads the session's setpoints and nothing else.
class SetpointWatcher {
 public:
  explicit SetpointWatcher(Loop& loop) {
    watch<EventsTest::SetpointMessage, &SetpointWatcher::on_setpoint>(
        loop, kTopics.setpoint, this);
  }

 private:
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&) {}
};

// A run fed from a log with a GAP record ends before the gap's start, the
// earliest time it names, and reports the topic, the log and that time: what
// came before is fed as without the gap. Which logs count: for a program the
// session did not run, every log that recorded a topic it watches (the
// observer, the only log of /input/setpoint; the producer, the writer of
// /input/sensor); for one it ran, its own logs for a topic it watched live, so
// the producer's earlier gap does not stop the observer. A gap in a log that
// recorded nothing it watches does not stop it; of two gaps, in two logs or
// in one, the earlier. A program whose own log has a gap before its first
// timer firing still replays on its recorded timeline.
// REQ-OPS-14
TEST(InputReplay, EndsBeforeTheFirstGapOfALogItIsFedFrom) {
  {
    SCOPED_TRACE("another process's log");
    const std::string dir = TempDir("gap_observer");
    const std::string out = TempDir("gap_observer_out");
    const std::vector<float> live = RecordSession(dir, out + "/live.tlog");
    const log::LogGap gap = MarkGap(dir + "/observer.tlog", kOrigin + 20ms);
    const MonotonicTime at = MonotonicTime::from_nanos(gap.start_ns);
    const RecordedSession session{dir};
    const Replayed replayed = ReplayConsumer(session, out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    const InputReplayReport::Gap& stopped =
        replayed.report.stopped_at_gap.value();
    EXPECT_EQ(stopped.log, dir + "/observer.tlog");
    EXPECT_EQ(stopped.at.nanos(), gap.start_ns);
    // producer.tlog holds /input/sensor in full (intact and exited), so only
    // /input/setpoint (recorded solely by observer.tlog) stops at the gap.
    EXPECT_EQ(stopped.topic, kTopics.setpoint);
    const std::size_t ticks = TicksBefore(at);
    ASSERT_GT(ticks, 0u);
    ASSERT_LT(ticks, live.size());
    EXPECT_EQ(
        replayed.efforts,
        std::vector<float>(live.begin(),
                           live.begin() + static_cast<std::ptrdiff_t>(ticks)));
    const std::vector<Sent> live_sends = Sends(out + "/live.tlog");
    EXPECT_EQ(Sends(out + "/replayed.tlog"),
              std::vector<Sent>(
                  live_sends.begin(),
                  live_sends.begin() + static_cast<std::ptrdiff_t>(ticks)));
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("a log that feeds it nothing");
    const std::string dir = TempDir("gap_unfed");
    const std::string out = TempDir("gap_unfed_out");
    RecordSession(dir, out + "/live.tlog");
    MarkGap(dir + "/producer.tlog", kOrigin + 20ms);
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/setpoints.tlog", "setpoints",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    SetpointWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("its own log");
    const std::string dir = TempDir("gap_own");
    const std::string out = TempDir("gap_own_out");
    RecordSession(dir, out + "/live.tlog");
    MarkGap(dir + "/producer.tlog", kOrigin + 10ms);
    const log::LogGap gap = MarkGap(dir + "/observer.tlog", kOrigin + 30ms);
    // What it received live, at drains before the gap's start.
    std::size_t received = 0;
    {
      log::LogReader reader{dir + "/observer.tlog"};
      log::LogReader::Record record;
      while (reader.next(record)) {
        if (record.header.kind ==
                static_cast<std::uint16_t>(EventKind::MESSAGE) &&
            record.header.event_time_ns < gap.start_ns) {
          ++received;
        }
      }
    }
    ASSERT_GT(received, 0u);
    const RecordedSession session{dir, "observer"};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/observer.tlog", "observer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.loop_start(),
                            .run_start = session.run_start()}};
    Observer observer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap.value().log, dir + "/observer.tlog");
    EXPECT_EQ(report.stopped_at_gap.value().at.nanos(), gap.start_ns);
    ASSERT_EQ(report.fed.size(), 2u);
    EXPECT_EQ(report.fed[0].messages + report.fed[1].messages, received);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("two gaps");
    const std::string dir = TempDir("gap_two");
    const std::string out = TempDir("gap_two_out");
    RecordSession(dir, out + "/live.tlog");
    // The later gap is in the log read first.
    MarkGap(dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(dir + "/producer.tlog", kOrigin + 14ms);
    const RecordedSession session{dir};
    const Replayed replayed = ReplayConsumer(session, out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap.value().log,
              dir + "/producer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap.value().topic, kTopics.sensor);
    EXPECT_EQ(replayed.report.stopped_at_gap.value().at.nanos(), gap.start_ns);
    EXPECT_EQ(replayed.efforts.size(),
              TicksBefore(MonotonicTime::from_nanos(gap.start_ns)));
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("two gaps in one log");
    const std::string dir = TempDir("gap_two_one_log");
    const std::string out = TempDir("gap_two_one_log_out");
    RecordSession(dir, out + "/live.tlog");
    MarkGap(dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(dir + "/observer.tlog", kOrigin + 14ms);
    const RecordedSession session{dir};
    const Replayed replayed = ReplayConsumer(session, out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap.value().log,
              dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap.value().at.nanos(), gap.start_ns);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // Its timers fire where they fired live, even with no firing to read
    // before the gap: the stop comes before its first firing, as live.
    SCOPED_TRACE("its own log, a gap before its first timer firing");
    const std::string dir = TempDir("gap_own_first");
    const std::string out = TempDir("gap_own_first_out");
    RecordLateConsumer(dir);
    const log::LogGap gap = MarkGap(dir + "/consumer.tlog", kOrigin);
    const RecordedSession session{dir, "consumer"};
    EXPECT_EQ((session.run_start() - kOrigin).count(),
              std::chrono::nanoseconds{kLateRun}.count());
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.loop_start(),
                            .run_start = session.run_start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap.value().at.nanos(), gap.start_ns);
    ASSERT_LT(gap.start_ns, (kOrigin + kLateRun + 1ms).nanos());
    EXPECT_TRUE(consumer.efforts().empty())
        << consumer.efforts().size() << " control firings before the stop";
    EXPECT_TRUE(Sends(out + "/consumer.tlog").empty());
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A program with a timer every millisecond and no input.
class Ticker {
 public:
  explicit Ticker(Loop& loop)
      : tick_{make_timer<&Ticker::on_tick>(loop, "tick", this)} {
    tick_.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
  }

 private:
  void on_tick(const Context&) {}

  Timer<Loop> tick_;
};

// A gap in a log a run is fed from that starts after the replayed program's
// recorded exit (loop_end()) is never reached: the run neither stops at it
// nor runs past its exit. Here the consumer ran live as a ticker that read
// nothing and exited at kExit; the producer ran on and has a gap after that.
// Replayed, the consumer reads the producer's sensor, every reading before
// kExit, and ticks to kExit.
// REQ-OPS-14
TEST(InputReplay, AGapAfterTheReplayedRunsExitDoesNotStopIt) {
  constexpr MonotonicTime kExit = kOrigin + 30ms;
  const std::string dir = TempDir("gap_after_exit");
  const std::string out = TempDir("gap_after_exit_out");
  {
    SimulationEnvironment environment;
    Loop producer_loop{environment,
                       log::LogWriter{dir + "/producer.tlog", "producer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Loop consumer_loop{environment,
                       log::LogWriter{dir + "/consumer.tlog", "consumer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Producer producer{producer_loop};
    Ticker ticker{consumer_loop};
    consumer_loop.run_until(kExit);
    consumer_loop.finish();
    producer_loop.run_until(kOrigin + std::chrono::milliseconds{kSessionMs});
    producer_loop.finish();
  }
  const log::LogGap gap = MarkGap(dir + "/producer.tlog", kOrigin + 40ms);
  ASSERT_GT(gap.start_ns, kExit.nanos());
  const RecordedSession session{dir, "consumer"};
  ASSERT_EQ(session.loop_end(), kExit);
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  ASSERT_NE(sensor, nullptr);
  ASSERT_TRUE(sensor->first_gap.has_value());
  EXPECT_EQ(sensor->first_gap->nanos(), gap.start_ns);

  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/consumer.tlog", "consumer", ReadBackLogOptions()},
      Loop::Options{.start = session.loop_start(),
                    .run_start = session.run_start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(report.fed[0].topic, kTopics.sensor);
  // The readings every 2 ms up to the exit, the one at it included.
  EXPECT_EQ(report.fed[0].messages, 15u);
  EXPECT_EQ(consumer.efforts().size(), TicksBefore(kExit + 1ns));
  EXPECT_EQ(loop.monotonic_now(), kExit);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// Flips one bit of the header of the record at `offset`, so a reader skips
// it as damage and resumes at the next.
void DamageRecord(const std::string& path, std::uint64_t offset) {
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const auto at = static_cast<std::streamoff>(
      offset + offsetof(log::RecordHeader, dispatch_index));
  char byte = 0;
  file.seekg(at);
  file.read(&byte, 1);
  byte = static_cast<char>(byte ^ 1);
  file.seekp(at);
  file.write(&byte, 1);
}

std::vector<std::uint64_t> RecordOffsets(const std::string& path) {
  log::LogReader reader{path};
  std::vector<std::uint64_t> offsets;
  log::LogReader::Record record;
  while (reader.next(record)) offsets.push_back(record.offset);
  return offsets;
}

void CreateEmptyFile(const std::string& path) {
  const std::ofstream file{path};
  ASSERT_TRUE(file.good()) << path;
}

// Splits the log at `path` as a byte cap rotates one, once per entry of
// `cuts` (ascending): its records before the first at or after cuts[0] (its
// now_ns) go to `<stem>.segment0.tlog`, those from there to before cuts[1] to
// `<stem>.segment1.tlog`, and so on; the rest stay at `path`, each behind the
// log's header, manifest and schema block.
void RotateAt(const std::string& path, const std::vector<MonotonicTime>& cuts) {
  std::vector<std::uint64_t> ends;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (ends.size() < cuts.size() && reader.next(record)) {
      while (ends.size() < cuts.size() &&
             record.header.now_ns >= cuts[ends.size()].nanos()) {
        ends.push_back(record.offset);
      }
    }
  }
  ASSERT_EQ(ends.size(), cuts.size()) << path << " ends before a cut";
  const std::uint64_t prefix = RecordOffsets(path).front();
  std::vector<char> bytes;
  {
    std::ifstream in{path, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in},
                 std::istreambuf_iterator<char>{});
  }
  const auto write = [&](const std::string& to, std::uint64_t from,
                         std::uint64_t end) {
    std::ofstream out{to, std::ios::binary | std::ios::trunc};
    out.write(bytes.data(), static_cast<std::streamsize>(prefix));
    out.write(bytes.data() + from, static_cast<std::streamsize>(end - from));
  };
  std::uint64_t from = prefix;
  for (std::size_t k = 0; k < ends.size(); ++k) {
    ASSERT_GT(ends[k], from) << "segment " << k << " would be empty";
    write(log::LogSegmentPath(path, k), from, ends[k]);
    from = ends[k];
  }
  ASSERT_LT(from, bytes.size());
  write(path, from, bytes.size());
}

// Counts the readings it receives.
class SensorWatcher {
 public:
  explicit SensorWatcher(Loop& loop) {
    watch<EventsTest::SensorMessage, &SensorWatcher::on_sensor>(
        loop, kTopics.sensor, this);
  }
  int readings{0};

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
};

// Registers what WriterLog's log records: a sender of /input/sensor (id 0)
// and a timer (id 1).
struct SensorWriter {
  explicit SensorWriter(Loop& loop) {
    make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor);
    loop.register_timer("tick", Thunk{});
  }
};

// The manifest `Program`'s registrations make, without running it (its
// loop's log, at `unused`, stays background so it is never created without
// `start()`).
template <typename Program>
Manifest ManifestOf(const std::string& unused) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{
                unused, "manifest",
                log::LogWriterOptions{.chunk_bytes = 4096, .chunk_count = 1}}};
  Program program{loop};
  return loop.manifest();
}

const MonotonicTime kDrain = kOrigin + 10ms;

// A reader's log, as a realtime loop writes one: one drain at kDrain hands
// its watcher four readings published 1 to 4 ms after the origin, the
// topic's sequences 0 to 3 (a topic's first message is sequence 0), each
// dispatch sampling its own now 5 us after the last, so every dispatch's now
// is after its event time. Returns each record's offset.
std::vector<std::uint64_t> ReaderLog(const std::string& dir) {
  const std::string path = dir + "/reader.tlog";
  log::LogWriter writer{path, "reader", ReadBackLogOptions()};
  writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
  for (int i = 1; i <= 4; ++i) {
    const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
    writer.dispatch(
        Context{.kind = EventKind::MESSAGE,
                .source_id = 0,
                .dispatch_index = static_cast<std::uint64_t>(i),
                .event_time = kDrain,
                .now = kDrain + std::chrono::microseconds{5 * i},
                .publish_time = kOrigin + std::chrono::milliseconds{i},
                .sequence = static_cast<std::uint64_t>(i - 1)},
        std::as_bytes(std::span{&reading, 1}));
  }
  writer.finish(Context{.kind = EventKind::EXIT,
                        .dispatch_index = 5,
                        .event_time = kDrain + 25us,
                        .now = kDrain + 25us});
  writer.flush();
  return RecordOffsets(path);
}

// A writer's log: a tick 1 to 4 ms after the origin, each sending a reading,
// the sequences ReaderLog's receipts carry. Returns each record's offset
// (tick, send, ..., EXIT).
std::vector<std::uint64_t> WriterLog(const std::string& dir) {
  const std::string path = dir + "/writer.tlog";
  log::LogWriter writer{path, "writer", ReadBackLogOptions()};
  writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
  for (int i = 1; i <= 4; ++i) {
    const Context tick{.kind = EventKind::TIMER,
                       .source_id = 1,
                       .dispatch_index = static_cast<std::uint64_t>(i),
                       .event_time = kOrigin + std::chrono::milliseconds{i},
                       .now = kOrigin + std::chrono::milliseconds{i},
                       .sequence = 1};
    writer.dispatch(tick, {});
    const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
    writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0,
                static_cast<std::uint64_t>(i - 1));
  }
  writer.finish(Context{.kind = EventKind::EXIT,
                        .dispatch_index = 5,
                        .event_time = kOrigin + 5ms,
                        .now = kOrigin + 5ms});
  writer.flush();
  return RecordOffsets(path);
}

// A damaged stretch (records lost between intact ones, which no GAP record
// marks) ends a run fed from its log as a gap does, at the earliest time a
// record lost there could be fed at, or refuses the log where nothing bounds
// that. Rows: a reader's receipts, fed at their publication times, are
// bounded by the last intact receipt's, not by when its dispatch ran (a
// drain's dispatches run after the drain's time), and by nothing when the
// lost one was its first; a writer's sends, fed at their records' now, by
// the last intact record's; the replayed program's own receipts, fed at
// their drain's time, which need not follow the log's order, by nothing.
// Nothing bounding them, the log is refused, naming it and the byte offset.
// REQ-OPS-14
TEST(InputReplay, StopsAtOrRefusesDamageByWhenItsLostRecordsWereFed) {
  {
    SCOPED_TRACE("a reader's receipts");
    const std::string dir = TempDir("damage_reader");
    const std::string out = TempDir("damage_reader_out");
    const std::vector<std::uint64_t> offsets = ReaderLog(dir);
    DamageRecord(dir + "/reader.tlog", offsets[2]);  // the third reading
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
        Loop::Options{.start = session.start()}};
    SensorWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap->log, dir + "/reader.tlog");
    // The second reading's publication: the third's is no earlier.
    EXPECT_EQ(report.stopped_at_gap->at, kOrigin + 2ms);
    ASSERT_TRUE(report.stopped_at_gap->damage_offset.has_value());
    EXPECT_EQ(report.stopped_at_gap->damage_offset.value(), offsets[2]);
    // The first only: neither the second, at the stop, nor the fourth,
    // past the lost third.
    EXPECT_EQ(watcher.readings, 1);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // Its first receipt lost: a first receipt can carry any earlier
    // publication time, so nothing bounds it.
    SCOPED_TRACE("a reader's receipts, its first one lost");
    const std::string dir = TempDir("damage_first");
    const std::string out = TempDir("damage_first_out");
    const std::vector<std::uint64_t> offsets = ReaderLog(dir);
    DamageRecord(dir + "/reader.tlog", offsets[0]);
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
        Loop::Options{.start = session.start()}};
    SensorWatcher watcher{loop};
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed a reader's receipts after its lost first one";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(dir + "/reader.tlog"), std::string::npos) << what;
      EXPECT_NE(what.find("byte " + std::to_string(offsets[0])),
                std::string::npos)
          << what;
    }
    EXPECT_EQ(watcher.readings, 0);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("a writer's sends");
    const std::string dir = TempDir("damage_writer");
    const std::string out = TempDir("damage_writer_out");
    const std::vector<std::uint64_t> offsets = WriterLog(dir);
    DamageRecord(dir + "/writer.tlog", offsets[5]);  // the third send
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
        Loop::Options{.start = session.start()}};
    SensorWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    // The third tick's now: the third send's publication is no earlier.
    EXPECT_EQ(report.stopped_at_gap->at, kOrigin + 3ms);
    ASSERT_TRUE(report.stopped_at_gap->damage_offset.has_value());
    EXPECT_EQ(report.stopped_at_gap->damage_offset.value(), offsets[5]);
    EXPECT_EQ(watcher.readings, 2);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // The bound carries across the segments of one log: damage right after
    // a later segment's header is bounded by the previous segment's last
    // intact record, as it would be in one file.
    SCOPED_TRACE("a writer's sends, at a later segment's head");
    const std::string dir = TempDir("damage_segment");
    const std::string out = TempDir("damage_segment_out");
    WriterLog(dir);
    const std::string path = dir + "/writer.tlog";
    RotateAt(path, {kOrigin + 3ms});  // the third tick starts a segment
    const std::vector<std::uint64_t> offsets = RecordOffsets(path);
    const std::uint64_t head = offsets[0];
    // Damage both the tick and its send so a send is actually lost in the
    // stretch starting at `head` (damaging only the tick leaves all sends
    // contiguous in sequence order, which is no loss: see
    // WritersDamageCoveredByReadersReplaysInFull).
    DamageRecord(path, offsets[0]);
    DamageRecord(path, offsets[1]);
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
        Loop::Options{.start = session.start()}};
    SensorWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap->log, path);
    // The second send's now, the previous segment's last record.
    EXPECT_EQ(report.stopped_at_gap->at, kOrigin + 2ms);
    ASSERT_TRUE(report.stopped_at_gap->damage_offset.has_value());
    EXPECT_EQ(report.stopped_at_gap->damage_offset.value(), head);
    EXPECT_EQ(watcher.readings, 1);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("its own receipts");
    const std::string dir = TempDir("damage_own");
    const std::string out = TempDir("damage_own_out");
    const std::vector<std::uint64_t> offsets = ReaderLog(dir);
    DamageRecord(dir + "/reader.tlog", offsets[2]);
    const RecordedSession session{dir, "reader"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/reader.tlog", "reader", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    SensorWatcher watcher{loop};
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed its own receipts across damage";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(dir + "/reader.tlog"), std::string::npos) << what;
      EXPECT_NE(what.find("byte " + std::to_string(offsets[2])),
                std::string::npos)
          << what;
    }
    EXPECT_EQ(watcher.readings, 0);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

struct WatcherRun {
  InputReplayReport report;
  int readings{0};
};

// A watcher of the sensor, which the session never ran, fed from `session`.
WatcherRun ReplayWatcher(const RecordedSession& session,
                         const std::string& out) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
      Loop::Options{.start = session.start()}};
  SensorWatcher watcher{loop};
  InputReplayReport report = ReplayInputs(loop, environment, session);
  return {std::move(report), watcher.readings};
}

// A reader's damaged stretch lost receipts whose sequences lie between its
// intact receipts around it (a watcher receives in sequence order; from the
// topic's first, 0, when none precedes it). Where the session's other logs
// (the writer's sends) hold every one of those, the stretch lost nothing the
// feed lacks, and a node that did not watch the topic live is fed it in
// full; where they miss one, even with no loss of their own to show (a
// damaged tail), or no intact receipt follows the stretch to cap its range,
// the reader's damage still stops the run, naming its log and that
// stretch's offset.
// REQ-OPS-14
TEST(InputReplay, AReadersDamageDoesNotStopATopicTheOtherLogsHoldInFull) {
  {
    SCOPED_TRACE("the writer holds every send");
    const std::string dir = TempDir("held_reader");
    const std::string out = TempDir("held_reader_out");
    WriterLog(dir);
    DamageRecord(dir + "/reader.tlog", ReaderLog(dir)[2]);  // the third
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    ASSERT_EQ(run.report.fed.size(), 1u);
    EXPECT_EQ(run.report.fed[0].recorded_by, "writer");
    EXPECT_EQ(run.report.fed[0].messages, 4u);
    EXPECT_EQ(run.readings, 4);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("the writer holds every send, the reader's first lost");
    const std::string dir = TempDir("held_first");
    const std::string out = TempDir("held_first_out");
    WriterLog(dir);
    DamageRecord(dir + "/reader.tlog", ReaderLog(dir)[0]);
    const RecordedSession session{dir};
    try {
      const WatcherRun run = ReplayWatcher(session, out);
      EXPECT_FALSE(run.report.stopped_at_gap.has_value());
      EXPECT_EQ(run.readings, 4);
    } catch (const ReplayError& e) {
      ADD_FAILURE() << e.what();
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("the writer lost the same send");
    const std::string dir = TempDir("held_both");
    const std::string out = TempDir("held_both_out");
    DamageRecord(dir + "/writer.tlog", WriterLog(dir)[5]);  // the third send
    const std::uint64_t damaged = ReaderLog(dir)[2];
    DamageRecord(dir + "/reader.tlog", damaged);
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    // The reader's bound, the second reading's publication, comes before
    // the writer's, the third tick's now.
    EXPECT_EQ(run.report.stopped_at_gap->log, dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // Cut at its third send: a log that only ends early shows no loss of
    // its own, but does not hold the send the reader's stretch lost.
    SCOPED_TRACE("the writer's log ends before the stretch");
    const std::string dir = TempDir("held_short");
    const std::string out = TempDir("held_short_out");
    std::filesystem::resize_file(dir + "/writer.tlog", WriterLog(dir)[5]);
    const std::uint64_t damaged = ReaderLog(dir)[2];
    DamageRecord(dir + "/reader.tlog", damaged);
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // Its last receipt lost, only its EXIT after: nothing in the reader's log
    // caps the sequences the stretch lost. When the writer's log lacks EXIT
    // (incomplete writer), the topic cannot be proven complete and still stops;
    // when the writer's log is intact and exited, the complete writer proves
    // the topic whole and replays all 4 readings.
    SCOPED_TRACE("no receipt follows the reader's stretch, incomplete writer");
    const std::string dir = TempDir("held_last_incomplete_writer");
    const std::string out = TempDir("held_last_incomplete_writer_out");
    const std::vector<std::uint64_t> writer_offsets = WriterLog(dir);
    // Drop the writer's EXIT so the writer does not prove completeness.
    std::filesystem::resize_file(dir + "/writer.tlog", writer_offsets.back());
    const std::uint64_t damaged = ReaderLog(dir)[3];
    DamageRecord(dir + "/reader.tlog", damaged);
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, dir + "/reader.tlog");
    // The third reading's publication.
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 3ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 2);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("no receipt follows the reader's stretch, complete writer");
    const std::string dir = TempDir("held_last_complete_writer");
    const std::string out = TempDir("held_last_complete_writer_out");
    WriterLog(dir);
    const std::uint64_t damaged = ReaderLog(dir)[3];
    DamageRecord(dir + "/reader.tlog", damaged);
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // The first stretch (the first receipt) is held; the second (the
    // third) is not, the writer's log ending before it: the stop names the
    // second's offset.
    SCOPED_TRACE("a held stretch, then one not held");
    const std::string dir = TempDir("held_second");
    const std::string out = TempDir("held_second_out");
    std::filesystem::resize_file(dir + "/writer.tlog", WriterLog(dir)[5]);
    const std::vector<std::uint64_t> offsets = ReaderLog(dir);
    DamageRecord(dir + "/reader.tlog", offsets[0]);
    DamageRecord(dir + "/reader.tlog", offsets[2]);
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, offsets[2]);
    EXPECT_EQ(run.readings, 1);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// Writes the session manifest the launcher would, naming each member's log
// by the path it had when recorded (elsewhere: matched by file name), with
// `observer` (JSON members) for the observer.
void WriteManifest(const std::string& dir, const std::string& observer) {
  const std::uint64_t id = log::LogReader{dir + "/observer.tlog"}.session_id();
  std::ofstream{dir + "/manifest.json"}
      << "{\n  \"session_id\": " << id << ",\n  \"nodes\": [\n"
      << "    {\"name\": \"producer\", \"log_paths\": "
         "[\"/robot/logs/7/producer.tlog\"], \"log_gap\": false, "
         "\"log_capped\": false},\n"
      << "    {\"name\": \"observer\", \"log_paths\": "
         "[\"/robot/logs/7/observer.tlog\"], "
      << observer << "}\n  ]\n}\n";
}

// A log the byte cap cost records (its `<log>.capped` marker, beside the log
// a segment belongs to, or the session manifest's log_capped for its member)
// may have lost a GAP record with them, and a run's log without its EXIT
// record, of a member the manifest marks log_gap, may have lost one to its
// process's end: input replay refuses, before anything runs, to feed a
// watched topic from either, naming the log and the sign it found. A
// log_gap member's log with its EXIT holds a GAP record for every gap, so it
// is fed up to its first, its segments a byte cap rotated out included (the
// run's EXIT is in its newest file). A capped log that feeds the program
// nothing does not stop it.
// REQ-OPS-14
TEST(InputReplay, RefusesToFeedFromACappedLogOrALogGapRunCutShort) {
  struct Row {
    const char* name;
    const char* refused;  // the log named, in the session directory
    const char* sign;
  };
  const Row rows[] = {
      {"capped", "observer.tlog", "observer.tlog.capped"},
      {"a capped log's segment", "observer.segment2.tlog",
       "observer.tlog.capped"},
      {"log_capped", "observer.tlog", "log_capped"},
      {"log_gap, without its EXIT", "observer.tlog", "log_gap"},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    const std::string dir = TempDir("refused");
    const std::string out = TempDir("refused_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string sign{row.sign};
    if (sign == "log_capped") {
      WriteManifest(dir, "\"log_gap\": false, \"log_capped\": true");
    } else if (sign == "log_gap") {
      WriteManifest(dir, "\"log_gap\": true, \"log_capped\": false");
      // Its last record is its EXIT.
      std::filesystem::resize_file(
          dir + "/observer.tlog", RecordOffsets(dir + "/observer.tlog").back());
    } else {
      if (std::string{row.refused} != "observer.tlog") {
        std::filesystem::rename(dir + "/observer.tlog",
                                dir + "/" + row.refused);
      }
      CreateEmptyFile(dir + "/" + sign);
    }
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed from " << row.refused;
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(dir + "/" + row.refused), std::string::npos) << what;
      EXPECT_NE(what.find(sign), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  for (const bool rotated : {false, true}) {
    // Rotated: its run's EXIT is in its newest file, not in the segment.
    SCOPED_TRACE(rotated ? "log_gap, rotated, with its GAP record and its EXIT"
                         : "log_gap, with its GAP record and its EXIT");
    const std::string dir = TempDir("log_gap_exit");
    const std::string out = TempDir("log_gap_exit_out");
    RecordSession(dir, out + "/live.tlog");
    const log::LogGap gap = MarkGap(dir + "/observer.tlog", kOrigin + 20ms);
    if (rotated) RotateAt(dir + "/observer.tlog", {kOrigin + 10ms});
    WriteManifest(dir, "\"log_gap\": true, \"log_capped\": false");
    const RecordedSession session{dir};
    const Replayed replayed = ReplayConsumer(session, out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_FALSE(replayed.report.stopped_at_gap->damage_offset.has_value());
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("a capped log that feeds it nothing");
    const std::string dir = TempDir("capped_unfed");
    const std::string out = TempDir("capped_unfed_out");
    RecordSession(dir, out + "/live.tlog");
    CreateEmptyFile(dir + "/producer.tlog.capped");
    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/setpoints.tlog", "setpoints",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    SetpointWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A byte cap that rotated a log ten times or more leaves segment files
// whose names sort as text out of segment order (segment10 before segment2).
// The replayed program's run start still comes from its oldest segment, so a
// late-starting run's timers fire at the deadlines they fired at live, and it
// is fed every receipt of every segment at the drain that delivered it.
// REQ-OPS-14
TEST(InputReplay, ARunWhoseLogRotatedPastTenSegmentsKeepsItsTimeline) {
  const std::string dir = TempDir("rotated_eleven");
  const std::string out = TempDir("rotated_eleven_out");
  RecordLateConsumer(dir);
  const std::string path = dir + "/consumer.tlog";
  std::size_t receipts = 0;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind ==
          static_cast<std::uint16_t>(EventKind::MESSAGE)) {
        ++receipts;
      }
    }
  }
  const std::vector<Sent> live = Sends(path);
  std::vector<MonotonicTime> cuts;
  cuts.reserve(11);
  for (int k = 0; k < 11; ++k) {
    cuts.push_back(kOrigin + 10ms + std::chrono::milliseconds{4 * k});
  }
  RotateAt(path, cuts);
  ASSERT_TRUE(std::filesystem::exists(log::LogSegmentPath(path, 10)));

  const RecordedSession session{dir, "consumer"};
  EXPECT_EQ((session.run_start() - kOrigin).count(),
            std::chrono::nanoseconds{kLateRun}.count());
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/consumer.tlog", "consumer", ReadBackLogOptions()},
      Loop::Options{.start = session.loop_start(),
                    .run_start = session.run_start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  std::size_t fed = 0;
  for (const InputReplayReport::Fed& topic : report.fed) fed += topic.messages;
  EXPECT_EQ(fed, receipts);
  EXPECT_EQ(Sends(out + "/consumer.tlog"), live);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// The deadline of every timer firing the log at `path` recorded.
std::vector<std::int64_t> TimerFirings(const std::string& path) {
  log::LogReader reader{path};
  std::vector<std::int64_t> firings;
  log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind == static_cast<std::uint16_t>(EventKind::TIMER)) {
      firings.push_back(record.header.event_time_ns);
    }
  }
  return firings;
}

// Records a Ticker, its run starting kLateRun after its origin, into
// `<dir>/ticker.tlog` up to kSessionMs after the origin.
void RecordLateTicker(const std::string& dir) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{dir + "/ticker.tlog", "ticker", ReadBackLogOptions()},
      Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
  const Ticker ticker{loop};
  loop.run_until(kOrigin + std::chrono::milliseconds{kSessionMs});
  loop.finish();
}

// A replayed program's run start is its first timer firing less that
// timer's offset, read from its first run's log. A byte cap that deleted
// that log's first segment (its `<log>.capped` marker says so) took that
// firing with it: the oldest kept segment's first firing is whole periods
// later. A program that watches no topic its log recorded, so that no fed
// topic refuses the log, would replay every timer that many periods late;
// input replay refuses, before anything runs, to read the run start from
// such a log, naming the file it would read it from and the sign. A capped
// log that kept its first segment (capture stopped at the cap) still gives
// the run start: its timers fire at their live deadlines.
// REQ-OPS-14
TEST(InputReplay, RefusesARunStartFromALogWhoseFirstSegmentIsGone) {
  {
    SCOPED_TRACE("its first segment deleted by the byte cap");
    const std::string dir = TempDir("head_gone");
    const std::string out = TempDir("head_gone_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const RecordedSession session{dir, "ticker"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    try {
      ReplayInputs(loop, environment, session);
      const std::vector<std::int64_t> replayed =
          TimerFirings(out + "/ticker.tlog");
      ADD_FAILURE() << "replayed from " << log::LogSegmentPath(path, 1)
                    << ": first firing "
                    << (replayed.empty() ? -1
                                         : replayed.front() - kOrigin.nanos())
                    << " ns after the origin, live "
                    << live.front() - kOrigin.nanos() << " ns";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(log::LogSegmentPath(path, 1)), std::string::npos)
          << what;
      EXPECT_NE(what.find(log::CappedMarkerPath(path)), std::string::npos)
          << what;
      EXPECT_EQ(loop.dispatch_count(), 0u);
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("capture stopped at the cap, its first segment kept");
    const std::string dir = TempDir("head_kept");
    const std::string out = TempDir("head_kept_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    const std::size_t live = TimerFirings(path).size();
    std::filesystem::resize_file(path, RecordOffsets(path)[20]);
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept = TimerFirings(path);
    ASSERT_LT(kept.size(), live);
    const RecordedSession session{dir, "ticker"};
    EXPECT_EQ(session.run_start(), kOrigin + kLateRun);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(out + "/ticker.tlog"), kept);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// RecordedSession takes one log as well as a session directory. A log the
// byte cap rotated is all its kept files (log::LogSegmentFiles), whichever
// of them is named, as a directory reads them: its run start comes from
// its first segment's first firing, not the newest file's, so its timers
// replay at their live deadlines.
// REQ-OPS-14
TEST(InputReplay, OneFileOfARotatedLogReadsTheWholeLog) {
  const std::string dir = TempDir("one_file");
  const std::string out = TempDir("one_file_out");
  RecordLateTicker(dir);
  const std::string path = dir + "/ticker.tlog";
  const std::vector<std::int64_t> live = TimerFirings(path);
  RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
  for (const std::string& named : {path, log::LogSegmentPath(path, 1)}) {
    SCOPED_TRACE(named);
    const RecordedSession session{named, "ticker"};
    EXPECT_EQ(session.log_paths(), log::LogSegmentFiles(path));
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(out + "/ticker.tlog"), live);
  }
  EXPECT_EQ(
      RecordedSession(dir + "//ticker.segment1.tlog", "ticker").log_paths(),
      log::LogSegmentFiles(path));
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// The deadline of every timer firing in every kept file of the log at
// `path`, oldest segment first.
std::vector<std::int64_t> LogTimerFirings(const std::string& path) {
  std::vector<std::int64_t> firings;
  for (const std::string& file : log::LogSegmentFiles(path)) {
    const std::vector<std::int64_t> more = TimerFirings(file);
    firings.insert(firings.end(), more.begin(), more.end());
  }
  return firings;
}

// Reads the sensor as each reading is published (a prompt watcher, run
// with Delivery::ON_PUBLISH as a node that watches a topic is), and ticks
// every millisecond from 20 ms into its run; given `rearm`, its first
// reading re-arms the tick to `rearm` after it.
class SlowTicker {
 public:
  explicit SlowTicker(Loop& loop, std::optional<Duration> rearm = {})
      : tick_{make_timer<&SlowTicker::on_tick>(loop, "tick", this)},
        rearm_{rearm} {
    loop.set_prompt(watch<EventsTest::SensorMessage, &SlowTicker::on_sensor>(
        loop, kTopics.sensor, this));
    tick_.setup_periodic(loop.monotonic_now() + 20ms, 1ms);
  }

 private:
  void on_tick(const Context&) {}
  void on_sensor(const Context& context, const EventsTest::SensorMessage&) {
    if (rearm_) tick_.setup_periodic(context.now + *rearm_, 1ms);
    rearm_.reset();
  }

  Timer<Loop> tick_;
  std::optional<Duration> rearm_;
};

// Records the producer to kSessionMs and a SlowTicker (`slow`), its run
// starting `late` after the origin, to `exit`, into `dir`.
void RecordSlowTicker(const std::string& dir, MonotonicTime exit,
                      std::optional<Duration> rearm = {},
                      Duration late = kLateRun) {
  SimulationEnvironment environment;
  Loop producer_loop{
      environment,
      log::LogWriter{dir + "/producer.tlog", "producer", ReadBackLogOptions()},
      Loop::Options{.start = kOrigin}};
  Loop slow_loop{
      environment,
      log::LogWriter{dir + "/slow.tlog", "slow", ReadBackLogOptions()},
      Loop::Options{.delivery = Delivery::ON_PUBLISH,
                    .start = kOrigin,
                    .run_start = kOrigin + late}};
  const Producer producer{producer_loop};
  SlowTicker slow{slow_loop, rearm};
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    producer_loop.run_until(now);
    if (now <= exit) slow_loop.run_until(now);
  }
  producer_loop.finish();
  slow_loop.finish();
}

// Replays `slow` from the session in `dir` into `out`/slow.tlog: what
// ReplayInputs throws, or none.
std::optional<std::string> ReplaySlowTicker(
    const std::string& dir, const std::string& out,
    std::optional<Duration> rearm = {}) {
  const RecordedSession session{dir, "slow"};
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{out + "/slow.tlog", "slow", ReadBackLogOptions()},
            Loop::Options{.delivery = Delivery::ON_PUBLISH,
                          .start = session.loop_start(),
                          .run_start = session.run_start()}};
  SlowTicker slow{loop, rearm};
  try {
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
  } catch (const ReplayError& e) {
    EXPECT_EQ(loop.dispatch_count(), 0u);
    return e.what();
  }
  return std::nullopt;
}

// Each receipt every kept file of the log at `path` holds: when its drain
// ran (now_ns), its event time, publication time and sequence; oldest
// segment first.
using Receipt =
    std::tuple<std::int64_t, std::int64_t, std::int64_t, std::uint64_t>;
std::vector<Receipt> Receipts(const std::string& path) {
  std::vector<Receipt> receipts;
  for (const std::string& file : log::LogSegmentFiles(path)) {
    log::LogReader reader{file};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind ==
          static_cast<std::uint16_t>(EventKind::MESSAGE)) {
        receipts.emplace_back(record.header.now_ns, record.header.event_time_ns,
                              record.header.publish_time_ns,
                              record.header.sequence);
      }
    }
  }
  return receipts;
}

// Zero-fills the file header of the log file at `path`, as a crash while
// it was being created leaves one: a reader skips the file.
void ZeroFileHeader(const std::string& path) {
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const std::array<char, sizeof(log::FileHeader::magic)> zeros{};
  file.write(zeros.data(), zeros.size());
}

// A replayed program's run start is read from its first timer firing, in
// whichever segment of its first run's log holds it: a byte cap that
// rotated the log before that firing (the program drained inputs first)
// leaves its first segment with none, and the run start is not the
// origin, but the first firing's deadline less its offset, so its timers
// replay at their live deadlines. A timer the run re-armed before its
// first firing gives no run start, in a later segment too (each repeats
// the log's manifest). Only a log read from its first segment on, each
// segment continuing the one before it, proves which firing is first: one
// whose first segment, or a segment before the first firing read, could
// not be read is refused, naming the file. A run that fired no timer that
// gives its run start (it exited before its first deadline, or re-armed
// its timer first) starts at its first dispatch, which live made inside its
// run: it is fed what it received, at the same drains, and fires none up to
// that run's last record, where the origin would fire one its construction
// time early (a program that ran once ends there, unless its loop was late
// when it stopped; a restarted program replays as one run). Its log is
// refused when it holds no record of its run, or when a loss in it may
// hold the firings.
// REQ-OPS-14
TEST(InputReplay, ARunStartIsReadFromTheFirstSegmentWithAFiring) {
  {
    SCOPED_TRACE("its first firing in its second segment");
    const std::string dir = TempDir("late_firing");
    const std::string out = TempDir("late_firing_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms, kOrigin + 40ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_EQ(LogTimerFirings(path), live);
    EXPECT_EQ(ReplaySlowTicker(dir, out), std::nullopt);
    EXPECT_EQ(TimerFirings(out + "/slow.tlog"), live);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("re-armed in its first segment, fired in its second");
    const std::string dir = TempDir("rearmed_firing");
    const std::string out = TempDir("rearmed_firing_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs},
                     30ms);
    const std::string path = dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    EXPECT_EQ(ReplaySlowTicker(dir, out, 30ms), std::nullopt);
    EXPECT_EQ(TimerFirings(out + "/slow.tlog"), live);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("its first segment's header incomplete");
    const std::string dir = TempDir("head_unread");
    const std::string out = TempDir("head_unread_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 30ms, kOrigin + 45ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    const std::optional<std::string> refused = ReplaySlowTicker(dir, out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 0)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("the segment holding its first firing unread");
    const std::string dir = TempDir("first_firing_unread");
    const std::string out = TempDir("first_firing_unread_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms, kOrigin + 45ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    ZeroFileHeader(log::LogSegmentPath(path, 1));
    const std::optional<std::string> refused = ReplaySlowTicker(dir, out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 2)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("exited before its first deadline");
    const std::string dir = TempDir("no_firing");
    const std::string out = TempDir("no_firing_out");
    RecordSlowTicker(dir, kOrigin + 21ms);
    const std::string path = dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    EXPECT_EQ(ReplaySlowTicker(dir, out), std::nullopt);
    EXPECT_EQ(TimerFirings(out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(out + "/slow.tlog"), Receipts(path));
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("no record of its run");
    const std::string dir = TempDir("no_record");
    const std::string out = TempDir("no_record_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = dir + "/slow.tlog";
    std::filesystem::resize_file(path, RecordOffsets(path).front());
    const std::optional<std::string> refused = ReplaySlowTicker(dir, out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("every firing in a gap");
    const std::string dir = TempDir("firings_lost");
    const std::string out = TempDir("firings_lost_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    ASSERT_FALSE(TimerFirings(path).empty());
    log::CopyWithGap(path, path + ".gap", 0, RecordOffsets(path).size());
    std::filesystem::rename(path + ".gap", path);
    ASSERT_TRUE(TimerFirings(path).empty());
    const RecordedSession session{dir, "ticker"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "replayed " << TimerFirings(out + "/ticker.tlog").size()
                    << " firings from a log whose gap holds every one";
    } catch (const ReplayError& e) {
      EXPECT_NE(std::string{e.what()}.find(path), std::string::npos)
          << e.what();
      EXPECT_EQ(loop.dispatch_count(), 0u);
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// Closes this process's descriptor of the file at `path`, as a disk that
// refuses every later write leaves its writer.
bool CloseLogDescriptor(const std::string& path) {
  struct stat target {};
  if (::stat(path.c_str(), &target) != 0) return false;
  const auto limit = ::sysconf(_SC_OPEN_MAX);
  for (int fd = 0; fd < limit; ++fd) {
    struct stat candidate {};
    if (::fstat(fd, &candidate) == 0 && candidate.st_dev == target.st_dev &&
        candidate.st_ino == target.st_ino) {
      return ::close(fd) == 0;
    }
  }
  return false;
}

// A recorder whose disk fails ends capture for good with no GAP record, so
// its log holds neither the records after the failure nor its EXIT, and the
// launcher marks its member recorder_failed without log_gap. Input replay
// refuses, before anything runs, to feed a watched topic from such a log,
// naming it and the sign, as it does a log_gap member's run cut short.
// REQ-OPS-14
TEST(InputReplay, RefusesALogWhoseRecorderFailedBeforeItsExit) {
  const std::string dir = TempDir("recorder_failed");
  const std::string out = TempDir("recorder_failed_out");
  const std::string path = dir + "/reader.tlog";
  {
    // Exercises the writer's own disk-failure path; keep default sync.
    log::LogWriter writer{path, "reader",
                          log::LogWriterOptions{.background = false}};
    writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 4; ++i) {
      if (i == 3) {
        writer.flush();
        ASSERT_TRUE(CloseLogDescriptor(path));
      }
      const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
      writer.dispatch(
          Context{.kind = EventKind::MESSAGE,
                  .source_id = 0,
                  .dispatch_index = static_cast<std::uint64_t>(i),
                  .event_time = kOrigin + std::chrono::milliseconds{i},
                  .now = kOrigin + std::chrono::milliseconds{i},
                  .publish_time = kOrigin + std::chrono::milliseconds{i},
                  .sequence = static_cast<std::uint64_t>(i)},
          std::as_bytes(std::span{&reading, 1}));
    }
    writer.finish(Context{.kind = EventKind::EXIT,
                          .dispatch_index = 5,
                          .event_time = kOrigin + 5ms,
                          .now = kOrigin + 5ms});
    writer.flush();
    ASSERT_TRUE(writer.failed());
    EXPECT_EQ(writer.gaps(), 0u);
  }
  // What the failed recorder left: the two readings before the failure.
  std::size_t receipts = 0;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) {
      const auto kind = static_cast<EventKind>(record.header.kind);
      EXPECT_FALSE(log::GapOf(record.header, record.payload).has_value());
      EXPECT_NE(kind, EventKind::EXIT);
      if (kind == EventKind::MESSAGE) ++receipts;
    }
  }
  EXPECT_EQ(receipts, 2u);
  std::ofstream{dir + "/manifest.json"}
      << "{\"session_id\": " << log::LogReader{path}.session_id()
      << ", \"nodes\": [{\"name\": \"reader\", \"log_paths\": "
         "[\"/robot/logs/7/reader.tlog\"], \"recorder_failed\": true, "
         "\"log_gap\": false, \"log_capped\": false}]}\n";

  const RecordedSession session{dir};
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
      Loop::Options{.start = session.start()}};
  SensorWatcher watcher{loop};
  try {
    ReplayInputs(loop, environment, session);
    ADD_FAILURE() << "fed from a log whose recorder failed before its EXIT";
  } catch (const ReplayError& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find(path), std::string::npos) << what;
    EXPECT_NE(what.find("recorder_failed"), std::string::npos) << what;
  }
  EXPECT_EQ(watcher.readings, 0);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// A timer armed at offset 0 (immediately due at run_start).
class ImmediateTicker {
 public:
  explicit ImmediateTicker(Loop& loop, bool watch_sensor = false)
      : tick_{make_timer<&ImmediateTicker::on_tick>(loop, "tick", this)} {
    if (watch_sensor) {
      loop.set_prompt(
          watch<EventsTest::SensorMessage, &ImmediateTicker::on_sensor>(
              loop, kTopics.sensor, this));
    }
    tick_.setup_periodic(loop.monotonic_now(), 1ms);
  }

  int ticks{0};
  int readings{0};

 private:
  void on_tick(const Context&) { ++ticks; }
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }

  Timer<Loop> tick_;
};

// A live loop that was late when it stopped can record its EXIT after a due
// timer deadline it never fired, and an offset-0 timer whose run's only
// dispatch record is its EXIT sits right at run_start == loop_end: replay must
// not fabricate a timer firing in either case.
// REQ-OPS-14
TEST(InputReplay, LateExitAndOffsetZeroExitOnlyDoNotFabricateTimerFirings) {
  {
    SCOPED_TRACE("late EXIT after a timer that fired");
    const std::string dir = TempDir("late_exit_fired");
    const std::string out = TempDir("late_exit_fired_out");
    const std::string path = dir + "/ticker.tlog";
    {
      log::LogWriter writer{path, "ticker", ReadBackLogOptions()};
      writer.start(ManifestOf<Ticker>(dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 10; ++i) {
        const MonotonicTime deadline =
            kOrigin + kLateRun + std::chrono::milliseconds{i};
        writer.dispatch(Context{.kind = EventKind::TIMER,
                                .source_id = 0,
                                .dispatch_index = static_cast<std::uint64_t>(i),
                                .event_time = deadline,
                                .now = deadline,
                                .sequence = 1},
                        {});
      }
      // Next deadline is kLateRun + 11ms, never fired; EXIT recorded late at
      // kLateRun + 11.5ms.
      const MonotonicTime late_exit = kOrigin + kLateRun + 11ms + 500us;
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 11,
                            .event_time = late_exit,
                            .now = late_exit});
      writer.flush();
    }
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_EQ(live.size(), 10u);
    const RecordedSession session{dir, "ticker"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(out + "/ticker.tlog"), live);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("late EXIT after no timer fired, with a message dispatch");
    const std::string dir = TempDir("late_exit_unfired");
    const std::string out = TempDir("late_exit_unfired_out");
    const std::string path = dir + "/slow.tlog";
    {
      log::LogWriter writer{path, "slow", ReadBackLogOptions()};
      writer.start(ManifestOf<SlowTicker>(dir + "/unused.tlog"), kOrigin);
      const EventsTest::SensorMessage reading{1, 1.0F, 1.0F};
      writer.dispatch(Context{.kind = EventKind::MESSAGE,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = kOrigin + 10ms,
                              .now = kOrigin + 10ms,
                              .publish_time = kOrigin + 10ms,
                              .sequence = 0},
                      std::as_bytes(std::span{&reading, 1}));
      // Timer offset is 20ms: replay run_start is 10ms (first dispatch), so
      // replay deadline is 30ms; EXIT recorded late at 31ms without firing it.
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 2,
                            .event_time = kOrigin + 31ms,
                            .now = kOrigin + 31ms});
      writer.flush();
    }
    EXPECT_EQ(ReplaySlowTicker(dir, out), std::nullopt);
    EXPECT_EQ(TimerFirings(out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(out + "/slow.tlog"), Receipts(path));
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("offset-0 timer whose only dispatch record is its EXIT");
    const std::string dir = TempDir("offset_zero_exit_only");
    const std::string out = TempDir("offset_zero_exit_only_out");
    // Also put a producer log with messages before EXIT to ensure pre-run
    // messages on a newly-watched prompt topic cannot trigger the offset-0
    // timer either.
    WriterLog(dir);
    const std::string path = dir + "/immediate.tlog";
    {
      log::LogWriter writer{path, "immediate", ReadBackLogOptions()};
      writer.start(ManifestOf<ImmediateTicker>(dir + "/unused.tlog"), kOrigin);
      const MonotonicTime exit_at = kOrigin + kLateRun;
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 1,
                            .event_time = exit_at,
                            .now = exit_at});
      writer.flush();
    }
    for (const bool watch_sensor : {false, true}) {
      SCOPED_TRACE(watch_sensor ? "watching another log's topic"
                                : "no watched topics");
      const RecordedSession session{dir, "immediate"};
      SimulationEnvironment environment;
      Loop loop{environment,
                log::LogWriter{out + "/immediate.tlog", "immediate",
                               ReadBackLogOptions()},
                Loop::Options{.delivery = Delivery::ON_PUBLISH,
                              .start = session.loop_start(),
                              .run_start = session.run_start()}};
      const ImmediateTicker ticker{loop, watch_sensor};
      const InputReplayReport report = ReplayInputs(loop, environment, session);
      EXPECT_FALSE(report.stopped_at_gap.has_value());
      EXPECT_EQ(ticker.ticks, 0);
      EXPECT_EQ(ticker.readings, 0);
      // Only the terminal EXIT record advances dispatch_count.
      EXPECT_EQ(loop.dispatch_count(), 1u);
      EXPECT_EQ(TimerFirings(out + "/immediate.tlog"),
                std::vector<std::int64_t>{});
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A segment skipped as an incomplete header in the middle of a log lost its
// records: input replay refuses any topic fed from that log (naming the log
// and the unread segment), rather than silently dropping those records with
// only a warning. A log that feeds the program nothing does not stop it.
// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsAcrossAnIncompleteHeaderMiddleSegment) {
  {
    SCOPED_TRACE("incomplete middle segment in a log feeding a watched topic");
    const std::string dir = TempDir("mid_incomplete");
    const std::string out = TempDir("mid_incomplete_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string path = dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string mid = log::LogSegmentPath(path, 1);
    ZeroFileHeader(mid);

    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed from " << path << " across incomplete " << mid;
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(path), std::string::npos) << what;
      EXPECT_NE(what.find(mid), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("incomplete middle segment in a log that feeds nothing");
    const std::string dir = TempDir("mid_incomplete_unfed");
    const std::string out = TempDir("mid_incomplete_unfed_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string path = dir + "/producer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 1));

    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/setpoints.tlog", "setpoints",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    SetpointWatcher watcher{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A log whose first segment is gone with no .capped marker and no manifest
// mark (e.g. a copied session missing segment0) is refused for any topic fed
// from it, naming the log, whether multiple segments remain or only the
// active unnumbered file remains (whose first dispatch index is > 1).
// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsFromALogMissingItsFirstSegmentWithoutMarks) {
  {
    SCOPED_TRACE("segment0 deleted, segment1 and active file remain");
    const std::string dir = TempDir("head_gone_unmarked");
    const std::string out = TempDir("head_gone_unmarked_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string path = dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string head = log::LogSegmentPath(path, 0);
    std::filesystem::remove(head);

    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed from " << path << " with " << head << " missing";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(log::LogSegmentPath(path, 1)), std::string::npos)
          << what;
      EXPECT_NE(what.find(head), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("segment0 deleted, only active unnumbered file remains");
    const std::string dir = TempDir("head_gone_only_active");
    const std::string out = TempDir("head_gone_only_active_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string path = dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));

    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed from " << path << " starting past dispatch 1";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(path), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("segment0 deleted, only active file remains, run_start check");
    const std::string dir = TempDir("head_gone_only_active_run_start");
    const std::string out = TempDir("head_gone_only_active_run_start_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));

    const RecordedSession session{dir, "ticker"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "took run_start from " << path
                    << " after segment0 was deleted";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(path), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A segment deleted right before the log's unnumbered active file (segment0
// present, segment1 deleted, active .tlog present) cannot be seen from file
// names alone, but leaves a dispatch_index jump (event-loop logs) or an
// accepted-SEND transport sequence jump (bridge-style dispatch_index == 0
// logs): input replay detects the discontinuity and refuses both topic feeds
// and run start, naming the log.
// REQ-OPS-14
TEST(InputReplay, RefusesALogMissingTheSegmentBeforeItsUnnumberedFile) {
  {
    SCOPED_TRACE("event-loop log feeding a watched topic");
    const std::string dir = TempDir("missing_before_active_feed");
    const std::string out = TempDir("missing_before_active_feed_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string path = dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));

    const RecordedSession session{dir};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    try {
      ReplayInputs(loop, environment, session);
      ADD_FAILURE() << "fed from " << path << " with segment1 deleted";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(path), std::string::npos) << what;
    }
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("event-loop log run_start across missing segment1");
    const std::string dir = TempDir("missing_before_active_run_start");
    const std::string out = TempDir("missing_before_active_run_start_out");
    RecordSlowTicker(dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    std::filesystem::remove(log::LogSegmentPath(path, 1));

    const std::optional<std::string> refused = ReplaySlowTicker(dir, out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("dispatch_index == 0 bridge-style log (sequence jump)");
    const std::string dir = TempDir("missing_before_active_bridge");
    const std::string out = TempDir("missing_before_active_bridge_out");
    const std::string path = dir + "/bridge.tlog";
    {
      log::LogWriter writer{path, "hardware_node", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 12; ++i) {
        const MonotonicTime at = kOrigin + std::chrono::milliseconds{i};
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(Context{.event_time = at, .now = at}, 0,
                    std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      writer.finish(Context{.kind = EventKind::EXIT,
                            .event_time = kOrigin + 13ms,
                            .now = kOrigin + 13ms});
      writer.flush();
    }
    RotateAt(path, {kOrigin + 5ms, kOrigin + 9ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));

    const RecordedSession session{dir};
    try {
      ReplayWatcher(session, out);
      ADD_FAILURE() << "fed from " << path << " with segment1 deleted";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(path), std::string::npos) << what;
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A program with a periodic timer that disarms itself on its first firing,
// and optionally watches /input/sensor during replay.
class DisarmingTicker {
 public:
  explicit DisarmingTicker(Loop& loop, bool watch_sensor = false)
      : tick_{make_timer<&DisarmingTicker::on_tick>(loop, "tick", this)} {
    if (watch_sensor) {
      watch<EventsTest::SensorMessage, &DisarmingTicker::on_sensor>(
          loop, kTopics.sensor, this);
    }
    tick_.setup_periodic(loop.monotonic_now() + 5ms, 5ms);
  }

  int ticks{0};
  int readings{0};

 private:
  void on_tick(const Context&) {
    ++ticks;
    tick_.disable();
  }
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }

  Timer<Loop> tick_;
};

// A program whose initial one-shot timer arms a second, initially disarmed
// one-shot timer 5 ms later.
class ArmingTicker {
 public:
  explicit ArmingTicker(Loop& loop)
      : first_{make_timer<&ArmingTicker::on_first>(loop, "first", this)},
        second_{make_timer<&ArmingTicker::on_second>(loop, "second", this)} {
    first_.setup(loop.monotonic_now() + 5ms);
  }

  int first_ticks{0};
  int second_ticks{0};

 private:
  void on_first(const Context& context) {
    ++first_ticks;
    second_.setup(context.now + 5ms);
  }
  void on_second(const Context&) { ++second_ticks; }

  Timer<Loop> first_;
  Timer<Loop> second_;
};

// An own-log GAP record before EXIT drops records (which may include TIMER
// firings or DISARM_TIMER operations), invalidating tracked timer state so a
// stale pre-gap deadline never clamps loop_end() and drops firings that ran
// live.
// REQ-OPS-14
TEST(InputReplay, OwnLogGapBeforeExitDoesNotClampAwayRealFirings) {
  const std::string dir = TempDir("own_gap_before_exit");
  const std::string out = TempDir("own_gap_before_exit_out");
  const std::string path = dir + "/ticker.tlog";
  const MonotonicTime exit_at = kOrigin + kLateRun + 10ms;
  {
    SimulationEnvironment environment;
    Loop loop{environment, log::LogWriter{path, "ticker", ReadBackLogOptions()},
              Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
    const Ticker ticker{loop};
    loop.run_until(exit_at);
    loop.finish();
  }
  const std::vector<std::int64_t> live = TimerFirings(path);
  ASSERT_EQ(live.size(), 10u);
  // Replace firings 6..10 with a GAP closed at flush, leaving EXIT held at
  // exit_at after the GAP.
  const std::string gapped = path + ".gap";
  log::CopyWithGap(path, gapped, 5, RecordOffsets(path).size());
  std::filesystem::rename(gapped, path);
  ASSERT_EQ(TimerFirings(path).size(), 5u);

  const RecordedSession session{dir, "ticker"};
  EXPECT_EQ(session.loop_end(), exit_at);
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
      Loop::Options{.start = session.loop_start(),
                    .run_start = session.run_start()}};
  const Ticker ticker{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  EXPECT_EQ(TimerFirings(out + "/ticker.tlog"), live);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// Late-EXIT clamping tracks ARM_TIMER and DISARM_TIMER: disarming a periodic
// timer prevents its old next deadline from clamping away later time/inputs,
// and arming a previously disarmed one-shot timer clamps a late EXIT before
// that new deadline so no firing is fabricated. Crafted extreme offsets and
// deadlines saturate without signed-overflow UB.
// REQ-OPS-14
TEST(InputReplay, ArmAndDisarmTimerTrackingBeforeLateExit) {
  {
    SCOPED_TRACE("DISARM_TIMER clears the timer so later inputs are not cut");
    const std::string dir = TempDir("disarm_before_exit");
    const std::string out = TempDir("disarm_before_exit_out");
    const MonotonicTime exit_at = kOrigin + 20ms;
    {
      SimulationEnvironment environment;
      Loop producer_loop{environment,
                         log::LogWriter{dir + "/producer.tlog", "producer",
                                        ReadBackLogOptions()},
                         Loop::Options{.start = kOrigin}};
      Loop ticker_loop{
          environment,
          log::LogWriter{dir + "/ticker.tlog", "ticker", ReadBackLogOptions()},
          Loop::Options{.start = kOrigin}};
      const Producer producer{producer_loop};
      DisarmingTicker ticker{ticker_loop};
      for (int ms = 1; ms <= 20; ++ms) {
        const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
        producer_loop.run_until(now);
        ticker_loop.run_until(now);
      }
      producer_loop.finish();
      ticker_loop.finish();
      ASSERT_EQ(ticker.ticks, 1);
    }
    const RecordedSession session{dir, "ticker"};
    // Without DISARM_TIMER tracking, loop_end would be clamped to 10ms - 1ns.
    EXPECT_EQ(session.loop_end(), exit_at);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    DisarmingTicker ticker{loop, /*watch_sensor=*/true};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(ticker.ticks, 1);
    // Producer sends every 2 ms from 2 ms to 20 ms -> 10 readings.
    EXPECT_EQ(ticker.readings, 10);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("ARM_TIMER clamps a late EXIT before the armed one-shot");
    const std::string dir = TempDir("arm_before_late_exit");
    const std::string out = TempDir("arm_before_late_exit_out");
    const std::string path = dir + "/armer.tlog";
    {
      log::LogWriter writer{path, "armer", ReadBackLogOptions()};
      writer.start(ManifestOf<ArmingTicker>(dir + "/unused.tlog"), kOrigin);
      const MonotonicTime first_at = kOrigin + 5ms;
      const MonotonicTime second_at = kOrigin + 10ms;
      const Context first_tick{.kind = EventKind::TIMER,
                               .source_id = 0,
                               .dispatch_index = 1,
                               .event_time = first_at,
                               .now = first_at,
                               .sequence = 1};
      writer.dispatch(first_tick, {});
      // Handler armed timer 1 as a one-shot for second_at (period = 0).
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = second_at,
                              .now = first_at,
                              .sequence = 0},
                      {});
      // Late EXIT after second_at without timer 1 ever firing.
      const MonotonicTime late_exit = kOrigin + 12ms;
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 2,
                            .event_time = late_exit,
                            .now = late_exit});
      writer.flush();
    }
    const RecordedSession session{dir, "armer"};
    // Without ARM_TIMER tracking, loop_end would remain 12ms and timer 1 would
    // fabricate a firing at 10ms.
    EXPECT_EQ(session.loop_end(), kOrigin + 10ms - 1ns);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{out + "/armer.tlog", "armer", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    ArmingTicker armer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(armer.first_ticks, 1);
    EXPECT_EQ(armer.second_ticks, 0);
    EXPECT_EQ(TimerFirings(out + "/armer.tlog"),
              (std::vector<std::int64_t>{(kOrigin + 5ms).nanos()}));
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("extreme crafted offset and deadline saturate cleanly");
    const std::string dir = TempDir("extreme_timer_bounds");
    const std::string path = dir + "/crafted.tlog";
    {
      Manifest manifest;
      manifest.push_back(
          Registration{.id = 0,
                       .kind = SourceKind::TIMER,
                       .name = "huge_offset",
                       .period_ns = 0,
                       .offset_ns = std::numeric_limits<std::int64_t>::max(),
                       .armed = true});
      manifest.push_back(Registration{.id = 1,
                                      .kind = SourceKind::TIMER,
                                      .name = "min_deadline",
                                      .period_ns = 0,
                                      .offset_ns = 0,
                                      .armed = false});
      log::LogWriter writer{path, "crafted", ReadBackLogOptions()};
      writer.start(manifest, kOrigin);
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = MonotonicTime::from_nanos(
                                  std::numeric_limits<std::int64_t>::min()),
                              .now = kOrigin + 1ms,
                              .sequence = 0},
                      {});
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 2,
                            .event_time = kOrigin + 2ms,
                            .now = kOrigin + 2ms});
      writer.flush();
    }
    const RecordedSession session{dir, "crafted"};
    EXPECT_EQ(
        session.loop_end(),
        MonotonicTime::from_nanos(std::numeric_limits<std::int64_t>::min()));
    std::filesystem::remove_all(dir);
  }
}

// With InputReplayOptions::allow_capped, a byte-capped session (`<log>.capped`
// or manifest `log_capped`) replays deterministically from the start of the
// kept window and warns on stderr naming the capped log(s) and pre-window
// loss; default behavior (allow_capped = false) remains refusal.
// REQ-OPS-14
TEST(InputReplay, AllowCappedReplaysFromKeptWindowAndWarns) {
  {
    SCOPED_TRACE("rotated capped feed log (.capped marker)");
    const std::string dir = TempDir("allow_capped_feed");
    const std::string out = TempDir("allow_capped_feed_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string observer = dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));

    // Default refuses.
    {
      const RecordedSession session{dir};
      SimulationEnvironment env;
      Loop loop{env,
                log::LogWriter{out + "/refused.tlog", "consumer",
                               ReadBackLogOptions()},
                Loop::Options{.start = session.start()}};
      TestRobot<Loop> consumer{loop, kTopics, kGain};
      consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
      EXPECT_THROW(ReplayInputs(loop, env, session), ReplayError);
      EXPECT_EQ(loop.dispatch_count(), 0u);
    }

    // allow_capped replays deterministically and warns.
    const InputReplayOptions opts{.allow_capped = true};
    const RecordedSession session{dir, {}, opts};
    auto run_once = [&](const std::string& log_path, std::string& stderr_out) {
      SimulationEnvironment env;
      Loop loop{env, log::LogWriter{log_path, "consumer", ReadBackLogOptions()},
                Loop::Options{.start = session.loop_start(),
                              .run_start = session.run_start()}};
      TestRobot<Loop> consumer{loop, kTopics, kGain};
      consumer.control_timer().setup_periodic(session.loop_start() + 1ms, 1ms);
      ::testing::internal::CaptureStderr();
      const InputReplayReport report = ReplayInputs(loop, env, session, opts);
      stderr_out = ::testing::internal::GetCapturedStderr();
      return std::pair{consumer.efforts(), report};
    };
    std::string err1;
    std::string err2;
    const auto [efforts1, report1] = run_once(out + "/first.tlog", err1);
    const auto [efforts2, report2] = run_once(out + "/second.tlog", err2);
    EXPECT_FALSE(report1.stopped_at_gap.has_value());
    EXPECT_EQ(report1.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err1.find(observer), std::string::npos) << err1;
    EXPECT_NE(err1.find("kept window"), std::string::npos) << err1;
    EXPECT_EQ(efforts1, efforts2);
    EXPECT_EQ(Sends(out + "/first.tlog"), Sends(out + "/second.tlog"));
    // Observer kept setpoints from 20..60 ms (25, 35, 45, 55 -> 4 of 6).
    ASSERT_EQ(report1.fed.size(), 2u);
    EXPECT_EQ(report1.fed[1].topic, kTopics.setpoint);
    EXPECT_EQ(report1.fed[1].messages, 4u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("manifest log_capped without .capped file");
    const std::string dir = TempDir("allow_capped_manifest");
    const std::string out = TempDir("allow_capped_manifest_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string observer = dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    WriteManifest(dir, "\"log_gap\": false, \"log_capped\": true");

    const RecordedSession session{dir};
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    ::testing::internal::CaptureStderr();
    const InputReplayReport report = ReplayInputs(
        loop, env, session, InputReplayOptions{.allow_capped = true});
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err.find(observer), std::string::npos) << err;
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("timed node whose segment0 was rotated out by byte cap");
    const std::string dir = TempDir("allow_capped_timed");
    const std::string out = TempDir("allow_capped_timed_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
    ASSERT_FALSE(kept_firings.empty());

    const InputReplayOptions opts{.allow_capped = true};
    const RecordedSession session{dir, "ticker", opts};
    SimulationEnvironment env;
    Loop loop{
        env,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    ::testing::internal::CaptureStderr();
    const InputReplayReport report = ReplayInputs(loop, env, session, opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{path});
    EXPECT_NE(err.find(path), std::string::npos) << err;
    EXPECT_NE(err.find("kept window"), std::string::npos) << err;
    EXPECT_EQ(TimerFirings(out + "/ticker.tlog"), kept_firings);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE(
        "timed node with no firing in kept window starts at earliest dispatch");
    const std::string dir = TempDir("allow_capped_dispatch_only");
    const std::string out = TempDir("allow_capped_dispatch_only_out");
    RecordSlowTicker(dir, kOrigin + 21ms);
    const std::string path = dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<Receipt> kept_receipts = Receipts(path);
    ASSERT_FALSE(kept_receipts.empty());

    const InputReplayOptions opts{.allow_capped = true};
    const RecordedSession session{dir, "slow", opts};
    EXPECT_EQ(session.run_start(), kOrigin + 10ms);
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/slow.tlog", "slow", ReadBackLogOptions()},
              Loop::Options{.delivery = Delivery::ON_PUBLISH,
                            .start = session.loop_start(),
                            .run_start = session.run_start()}};
    SlowTicker slow{loop};
    ::testing::internal::CaptureStderr();
    const InputReplayReport report = ReplayInputs(loop, env, session, opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{path});
    EXPECT_NE(err.find(path), std::string::npos) << err;
    EXPECT_EQ(TimerFirings(out + "/slow.tlog"), std::vector<std::int64_t>{});
    // The replayed SimulationEnvironment numbers messages from 0, while the
    // kept window's timestamps (now, event_time, publish_time) match live.
    const std::vector<Receipt> replayed = Receipts(out + "/slow.tlog");
    ASSERT_EQ(replayed.size(), kept_receipts.size());
    for (std::size_t i = 0; i < kept_receipts.size(); ++i) {
      EXPECT_EQ(std::get<0>(replayed[i]), std::get<0>(kept_receipts[i]));
      EXPECT_EQ(std::get<1>(replayed[i]), std::get<1>(kept_receipts[i]));
      EXPECT_EQ(std::get<2>(replayed[i]), std::get<2>(kept_receipts[i]));
    }
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// Even with allow_capped = true, uncapped log_gap, recorder_failed, incomplete
// headers, unmarked missing segment0, and unbounded damage are still refused,
// and GAP records in the kept window still stop the replay.
// REQ-OPS-14
TEST(InputReplay, AllowCappedStillRefusesUncappedGapsDamageAndBrokenSegments) {
  const InputReplayOptions allow{.allow_capped = true};
  {
    SCOPED_TRACE("capped AND log_gap without EXIT");
    const std::string dir = TempDir("allow_capped_log_gap");
    const std::string out = TempDir("allow_capped_log_gap_out");
    RecordSession(dir, out + "/live.tlog");
    CreateEmptyFile(dir + "/observer.tlog.capped");
    WriteManifest(dir, "\"log_gap\": true, \"log_capped\": true");
    std::filesystem::resize_file(dir + "/observer.tlog",
                                 RecordOffsets(dir + "/observer.tlog").back());
    const RecordedSession session{dir, {}, allow};
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    EXPECT_THROW(ReplayInputs(loop, env, session, allow), ReplayError);
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("capped AND recorder_failed without EXIT");
    const std::string dir = TempDir("allow_capped_rec_failed");
    const std::string out = TempDir("allow_capped_rec_failed_out");
    RecordSession(dir, out + "/live.tlog");
    CreateEmptyFile(dir + "/observer.tlog.capped");
    WriteManifest(
        dir,
        "\"log_gap\": false, \"log_capped\": true, \"recorder_failed\": true");
    std::filesystem::resize_file(dir + "/observer.tlog",
                                 RecordOffsets(dir + "/observer.tlog").back());
    const RecordedSession session{dir, {}, allow};
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    EXPECT_THROW(ReplayInputs(loop, env, session, allow), ReplayError);
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("capped with incomplete header on segment0");
    const std::string dir = TempDir("allow_capped_incomplete_head");
    const std::string out = TempDir("allow_capped_incomplete_head_out");
    RecordLateTicker(dir);
    const std::string path = dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const RecordedSession session{dir, "ticker", allow};
    SimulationEnvironment env;
    Loop loop{
        env,
        log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    const Ticker ticker{loop};
    EXPECT_THROW(ReplayInputs(loop, env, session, allow), ReplayError);
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("capped with unbounded damage");
    const std::string dir = TempDir("allow_capped_damage");
    const std::string out = TempDir("allow_capped_damage_out");
    const std::vector<std::uint64_t> offsets = ReaderLog(dir);
    DamageRecord(dir + "/reader.tlog", offsets[0]);
    CreateEmptyFile(dir + "/reader.tlog.capped");
    const RecordedSession session{dir, {}, allow};
    SimulationEnvironment env;
    Loop loop{
        env,
        log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
        Loop::Options{.start = session.start()}};
    SensorWatcher watcher{loop};
    EXPECT_THROW(ReplayInputs(loop, env, session, allow), ReplayError);
    EXPECT_EQ(watcher.readings, 0);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("missing segment0 without .capped or manifest log_capped");
    const std::string dir = TempDir("allow_capped_unmarked_missing");
    const std::string out = TempDir("allow_capped_unmarked_missing_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string observer = dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    const RecordedSession session{dir, {}, allow};
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    EXPECT_THROW(ReplayInputs(loop, env, session, allow), ReplayError);
    EXPECT_EQ(loop.dispatch_count(), 0u);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE(
        "capped log with a GAP record in the kept window still stops at gap");
    const std::string dir = TempDir("allow_capped_gap_in_window");
    const std::string out = TempDir("allow_capped_gap_in_window_out");
    RecordSession(dir, out + "/live.tlog");
    const std::string observer = dir + "/observer.tlog";
    const log::LogGap gap = MarkGap(observer, kOrigin + 45ms);
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));
    const RecordedSession session{dir, {}, allow};
    SimulationEnvironment env;
    Loop loop{env,
              log::LogWriter{out + "/consumer.tlog", "consumer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.start()}};
    TestRobot<Loop> consumer{loop, kTopics, kGain};
    consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
    const InputReplayReport report = ReplayInputs(loop, env, session, allow);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap->log, observer);
    EXPECT_EQ(report.stopped_at_gap->at.nanos(), gap.start_ns);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// session_manifest::Parse reads optional per-run gap_logs and
// recorder_failed_logs arrays, leaving them absent in legacy manifests and on
// malformed non-string arrays.
// REQ-OPS-14
TEST(InputReplay, SessionManifestParsesPerRunLogArrays) {
  const std::string json = R"({
    "session_id": 42,
    "nodes": [
      {
        "name": "modern",
        "log_paths": ["/s/modern.tlog", "/s/modern.restart1.tlog"],
        "log_gap": true,
        "gap_logs": ["/s/modern.tlog"],
        "recorder_failed": true,
        "recorder_failed_logs": ["/s/modern.restart1.tlog"],
        "log_capped": false
      },
      {
        "name": "empty_arrays",
        "log_paths": ["/s/empty.tlog"],
        "log_gap": false,
        "gap_logs": [],
        "recorder_failed": true,
        "recorder_failed_logs": [],
        "log_capped": false
      },
      {
        "name": "legacy",
        "log_paths": ["/s/legacy.tlog"],
        "log_gap": true,
        "recorder_failed": true,
        "log_capped": false
      },
      {
        "name": "malformed",
        "log_paths": ["/s/malformed.tlog"],
        "log_gap": true,
        "gap_logs": [123],
        "recorder_failed": true,
        "recorder_failed_logs": "not_an_array",
        "log_capped": false
      }
    ]
  })";
  const session_manifest::Fields fields = session_manifest::Parse(json);
  ASSERT_EQ(fields.session_id, 42u);
  ASSERT_EQ(fields.nodes.size(), 4u);

  ASSERT_TRUE(fields.nodes[0].gap_logs.has_value());
  EXPECT_EQ(*fields.nodes[0].gap_logs,
            std::vector<std::string>{"/s/modern.tlog"});
  ASSERT_TRUE(fields.nodes[0].recorder_failed_logs.has_value());
  EXPECT_EQ(*fields.nodes[0].recorder_failed_logs,
            std::vector<std::string>{"/s/modern.restart1.tlog"});

  ASSERT_TRUE(fields.nodes[1].gap_logs.has_value());
  EXPECT_TRUE(fields.nodes[1].gap_logs->empty());
  ASSERT_TRUE(fields.nodes[1].recorder_failed_logs.has_value());
  EXPECT_TRUE(fields.nodes[1].recorder_failed_logs->empty());

  EXPECT_FALSE(fields.nodes[2].gap_logs.has_value());
  EXPECT_FALSE(fields.nodes[2].recorder_failed_logs.has_value());

  EXPECT_FALSE(fields.nodes[3].gap_logs.has_value());
  EXPECT_FALSE(fields.nodes[3].recorder_failed_logs.has_value());
}

// A writer's damaged stretch is no loss when an intact accepted
// send follows it (ignoring refused sends with aux != 0) and readers' logs
// hold every sequence in [from, to).
// REQ-OPS-14
TEST(InputReplay, WritersDamageCoveredByReadersReplaysInFull) {
  {
    SCOPED_TRACE("middle send damaged in writer, held by reader");
    const std::string dir = TempDir("writer_dmg_mid");
    const std::string out = TempDir("writer_dmg_mid_out");
    const std::vector<std::uint64_t> offsets = WriterLog(dir);
    ReaderLog(dir);
    DamageRecord(dir + "/writer.tlog", offsets[5]);  // 3rd send (seq 2)
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE("first send damaged in writer (from=0), held by reader");
    const std::string dir = TempDir("writer_dmg_first");
    const std::string out = TempDir("writer_dmg_first_out");
    const std::vector<std::uint64_t> offsets = WriterLog(dir);
    ReaderLog(dir);
    DamageRecord(dir + "/writer.tlog", offsets[1]);  // 1st send (seq 0)
    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    // A refused send (aux != 0, sequence = 0) right after damage must not
    // close the writer's stretch prematurely: when the reader lacks seq 2, the
    // stretch still stops; when the reader holds seq 2, the next accepted send
    // (seq 3) closes [2, 3) and replay completes.
    SCOPED_TRACE("refused send (aux != 0) after damage does not close stretch");
    for (const bool reader_has_all : {false, true}) {
      SCOPED_TRACE(reader_has_all ? "reader holds seq 2"
                                  : "reader lacks seq 2");
      const std::string dir = TempDir("writer_dmg_refused");
      const std::string out = TempDir("writer_dmg_refused_out");
      const std::string wpath = dir + "/writer.tlog";
      std::uint64_t third_send_offset = 0;
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
        for (int i = 1; i <= 4; ++i) {
          const Context tick{
              .kind = EventKind::TIMER,
              .source_id = 1,
              .dispatch_index = static_cast<std::uint64_t>(i),
              .event_time = kOrigin + std::chrono::milliseconds{i},
              .now = kOrigin + std::chrono::milliseconds{i},
              .sequence = 1};
          writer.dispatch(tick, {});
          const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
          if (i == 4) {
            // Refused send (aux = 1, sequence = 0) before accepted seq 3.
            writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                        /*status=*/1, /*sequence=*/0);
          }
          writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                      /*status=*/0, static_cast<std::uint64_t>(i - 1));
        }
        writer.finish(Context{.kind = EventKind::EXIT,
                              .dispatch_index = 5,
                              .event_time = kOrigin + 5ms,
                              .now = kOrigin + 5ms});
        writer.flush();
      }
      third_send_offset =
          RecordOffsets(wpath)[5];  // tick1,s0,tick2,s1,tick3,s2
      DamageRecord(wpath, third_send_offset);
      if (reader_has_all) {
        ReaderLog(dir);
      }
      const RecordedSession session{dir};
      const WatcherRun run = ReplayWatcher(session, out);
      if (reader_has_all) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, wpath);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, third_send_offset);
        EXPECT_EQ(run.readings, 2);
      }
      std::filesystem::remove_all(dir);
      std::filesystem::remove_all(out);
    }
  }
}

// An open damaged stretch in a reader or writer log carries across
// contiguous segment boundaries and closes on the next intact receipt/send in
// a later segment; a missing middle segment refuses rather than closing it.
// REQ-OPS-14
TEST(InputReplay, DamagedStretchClosesAcrossContiguousSegmentBoundary) {
  {
    // Writer lacks EXIT (so case (c) does not apply): recovery depends solely
    // on closing reader.segment0.tlog's open stretch on the receipt in
    // reader.tlog.
    SCOPED_TRACE("reader stretch at segment0 tail closed in active segment");
    for (const bool writer_holds_seq1 : {true, false}) {
      SCOPED_TRACE(writer_holds_seq1 ? "writer holds seq 1"
                                     : "writer lacks seq 1");
      const std::string dir = TempDir("seg_cross_reader");
      const std::string out = TempDir("seg_cross_reader_out");
      const std::vector<std::uint64_t> woff = WriterLog(dir);
      // Drop EXIT (and seq 1..3 when !writer_holds_seq1).
      std::filesystem::resize_file(dir + "/writer.tlog",
                                   writer_holds_seq1 ? woff.back() : woff[2]);
      ReaderLog(dir);
      const std::string rpath = dir + "/reader.tlog";
      // Split between receipt 2 (seq 1, now=kDrain+10us) and receipt 3 (seq 2,
      // now=kDrain+15us) after adding a trailing non-receipt record (or split
      // so seq 1 is damaged with an intact record after it? Wait: LogReader
      // only counts a stretch when an intact record follows it in that file!).
      // Put receipts 0, 1, 2 in segment0 and receipt 3 in active; write an
      // extra TIMER/EXIT? Instead, have reader watch two sources or put a
      // second intact record after the damaged receipt in segment0!
      std::filesystem::remove(rpath);
      {
        log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
        // SensorWatcher + timer so segment0 has an intact TIMER after the
        // damaged receipt (making it a damaged stretch, not a tail) while the
        // next intact receipt of /input/sensor is in the active segment.
        SimulationEnvironment env;
        Loop tmpl{env, log::LogWriter{dir + "/unused.tlog", "tmpl",
                                      log::LogWriterOptions{.chunk_bytes = 4096,
                                                            .chunk_count = 1}}};
        SensorWatcher w{tmpl};
        tmpl.register_timer("tick", Thunk{});
        writer.start(tmpl.manifest(), kOrigin);
        for (int i = 1; i <= 2; ++i) {
          const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
          writer.dispatch(
              Context{.kind = EventKind::MESSAGE,
                      .source_id = 0,
                      .dispatch_index = static_cast<std::uint64_t>(i),
                      .event_time = kDrain,
                      .now = kDrain + std::chrono::microseconds{5 * i},
                      .publish_time = kOrigin + std::chrono::milliseconds{i},
                      .sequence = static_cast<std::uint64_t>(i - 1)},
              std::as_bytes(std::span{&reading, 1}));
        }
        // Intact timer at end of segment0 after damaged receipt seq 1.
        writer.dispatch(Context{.kind = EventKind::TIMER,
                                .source_id = 1,
                                .dispatch_index = 3,
                                .event_time = kDrain + 12us,
                                .now = kDrain + 12us,
                                .sequence = 1},
                        {});
        for (int i = 3; i <= 4; ++i) {
          const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
          writer.dispatch(
              Context{.kind = EventKind::MESSAGE,
                      .source_id = 0,
                      .dispatch_index = static_cast<std::uint64_t>(i + 1),
                      .event_time = kDrain,
                      .now = kDrain + std::chrono::microseconds{5 * i},
                      .publish_time = kOrigin + std::chrono::milliseconds{i},
                      .sequence = static_cast<std::uint64_t>(i - 1)},
              std::as_bytes(std::span{&reading, 1}));
        }
        writer.finish(Context{.kind = EventKind::EXIT,
                              .dispatch_index = 6,
                              .event_time = kDrain + 25us,
                              .now = kDrain + 25us});
        writer.flush();
      }
      RotateAt(rpath, {kDrain + 15us});
      const std::string seg0 = log::LogSegmentPath(rpath, 0);
      const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
      ASSERT_EQ(seg0_offsets.size(), 3u);   // msg0, msg1, timer
      DamageRecord(seg0, seg0_offsets[1]);  // damage msg1 (seq 1) in segment0

      const RecordedSession session{dir};
      const WatcherRun run = ReplayWatcher(session, out);
      if (writer_holds_seq1) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, seg0);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, seg0_offsets[1]);
      }
      std::filesystem::remove_all(dir);
      std::filesystem::remove_all(out);
    }
  }
  {
    SCOPED_TRACE("writer stretch at segment0 tail closed in active segment");
    const std::string dir = TempDir("seg_cross_writer");
    const std::string out = TempDir("seg_cross_writer_out");
    ReaderLog(dir);
    // Drop reader EXIT so writer recovery is exercised directly.
    std::filesystem::resize_file(dir + "/reader.tlog",
                                 RecordOffsets(dir + "/reader.tlog").back());
    const std::string wpath = dir + "/writer.tlog";
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 2; ++i) {
        const Context tick{.kind = EventKind::TIMER,
                           .source_id = 1,
                           .dispatch_index = static_cast<std::uint64_t>(i),
                           .event_time = kOrigin + std::chrono::milliseconds{i},
                           .now = kOrigin + std::chrono::milliseconds{i},
                           .sequence = 1};
        writer.dispatch(tick, {});
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      // Extra intact timer at end of segment0 so damaged send seq 1 is a
      // stretch (not a tail), with next accepted send (seq 2) in active file.
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 1,
                              .dispatch_index = 3,
                              .event_time = kOrigin + 2500us,
                              .now = kOrigin + 2500us,
                              .sequence = 1},
                      {});
      for (int i = 3; i <= 4; ++i) {
        const Context tick{.kind = EventKind::TIMER,
                           .source_id = 1,
                           .dispatch_index = static_cast<std::uint64_t>(i + 1),
                           .event_time = kOrigin + std::chrono::milliseconds{i},
                           .now = kOrigin + std::chrono::milliseconds{i},
                           .sequence = 1};
        writer.dispatch(tick, {});
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 6,
                            .event_time = kOrigin + 5ms,
                            .now = kOrigin + 5ms});
      writer.flush();
    }
    RotateAt(wpath, {kOrigin + 3ms});
    const std::string seg0 = log::LogSegmentPath(wpath, 0);
    const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
    ASSERT_EQ(seg0_offsets.size(), 5u);   // t1, s0, t2, s1, t_extra
    DamageRecord(seg0, seg0_offsets[3]);  // damage send seq 1 in segment0

    const RecordedSession session{dir};
    const WatcherRun run = ReplayWatcher(session, out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
  {
    SCOPED_TRACE(
        "missing middle segment refuses and does not close carried stretch");
    const std::string dir = TempDir("seg_cross_broken");
    const std::string out = TempDir("seg_cross_broken_out");
    const std::vector<std::uint64_t> woff = WriterLog(dir);
    std::filesystem::resize_file(dir + "/writer.tlog", woff.back());
    const std::string rpath = dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      SimulationEnvironment env;
      Loop tmpl{env, log::LogWriter{dir + "/unused.tlog", "tmpl",
                                    log::LogWriterOptions{.chunk_bytes = 4096,
                                                          .chunk_count = 1}}};
      SensorWatcher w{tmpl};
      tmpl.register_timer("tick", Thunk{});
      writer.start(tmpl.manifest(), kOrigin);
      for (int i = 1; i <= 4; ++i) {
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.dispatch(
            Context{.kind = EventKind::MESSAGE,
                    .source_id = 0,
                    .dispatch_index = static_cast<std::uint64_t>(2 * i - 1),
                    .event_time = kDrain,
                    .now = kDrain + std::chrono::microseconds{10 * i},
                    .publish_time = kOrigin + std::chrono::milliseconds{i},
                    .sequence = static_cast<std::uint64_t>(i - 1)},
            std::as_bytes(std::span{&reading, 1}));
        writer.dispatch(
            Context{
                .kind = EventKind::TIMER,
                .source_id = 1,
                .dispatch_index = static_cast<std::uint64_t>(2 * i),
                .event_time = kDrain + std::chrono::microseconds{10 * i + 2},
                .now = kDrain + std::chrono::microseconds{10 * i + 2},
                .sequence = 1},
            {});
      }
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 9,
                            .event_time = kDrain + 50us,
                            .now = kDrain + 50us});
      writer.flush();
    }
    RotateAt(rpath, {kDrain + 20us, kDrain + 30us});
    const std::string seg0 = log::LogSegmentPath(rpath, 0);
    const std::string seg1 = log::LogSegmentPath(rpath, 1);
    DamageRecord(seg0, RecordOffsets(seg0)[0]);  // damage msg0 in segment0
    std::filesystem::remove(seg1);               // missing middle segment1

    const RecordedSession session{dir};
    EXPECT_THROW(ReplayWatcher(session, out), ReplayError);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// A complete, exited writer log holding [0, max_seq] rescues a
// capped, manifest-marked, or gapped reader log for non-replayed topics, while
// an incomplete writer (missing EXIT, truncated, gapped, capped, or missing a
// sequence) or a topic watched live by the replayed program still
// refuses/stops. REQ-OPS-14
TEST(InputReplay, CompleteWriterRescuesCappedMarkedOrGappedReader) {
  enum class ReaderFault {
    kCappedMarker,
    kManifestCapped,
    kManifestLogGapNoExit,
    kManifestRecorderFailedNoExit,
    kGapRecord,
  };
  for (const ReaderFault fault :
       {ReaderFault::kCappedMarker, ReaderFault::kManifestCapped,
        ReaderFault::kManifestLogGapNoExit,
        ReaderFault::kManifestRecorderFailedNoExit, ReaderFault::kGapRecord}) {
    const std::string dir = TempDir("writer_rescues_reader");
    const std::string out = TempDir("writer_rescues_reader_out");
    WriterLog(dir);
    ReaderLog(dir);
    const std::string rpath = dir + "/reader.tlog";
    const std::uint64_t id = log::LogReader{rpath}.session_id();
    switch (fault) {
      case ReaderFault::kCappedMarker:
        CreateEmptyFile(log::CappedMarkerPath(rpath));
        break;
      case ReaderFault::kManifestCapped:
        std::ofstream{dir + "/manifest.json"}
            << "{\"session_id\": " << id
            << ", \"nodes\": [{\"name\": \"reader\", \"log_paths\": "
               "[\"/s/reader.tlog\"], \"log_capped\": true, "
               "\"log_gap\": false, \"recorder_failed\": false}]}\n";
        break;
      case ReaderFault::kManifestLogGapNoExit:
        std::filesystem::resize_file(rpath, RecordOffsets(rpath).back());
        std::ofstream{dir + "/manifest.json"}
            << "{\"session_id\": " << id
            << ", \"nodes\": [{\"name\": \"reader\", \"log_paths\": "
               "[\"/s/reader.tlog\"], \"log_capped\": false, "
               "\"log_gap\": true, \"gap_logs\": [\"/s/reader.tlog\"], "
               "\"recorder_failed\": true, \"recorder_failed_logs\": []}]}\n";
        break;
      case ReaderFault::kManifestRecorderFailedNoExit:
        std::filesystem::resize_file(rpath, RecordOffsets(rpath).back());
        std::ofstream{dir + "/manifest.json"}
            << "{\"session_id\": " << id
            << ", \"nodes\": [{\"name\": \"reader\", \"log_paths\": "
               "[\"/s/reader.tlog\"], \"log_capped\": false, "
               "\"log_gap\": false, \"gap_logs\": [], "
               "\"recorder_failed\": true, "
               "\"recorder_failed_logs\": [\"/s/reader.tlog\"]}]}\n";
        break;
      case ReaderFault::kGapRecord:
        MarkGap(rpath, kDrain + 5us);
        break;
    }

    // Non-replayed consumer: writer holds /input/sensor in full -> succeeds!
    {
      const RecordedSession session{dir};
      const WatcherRun run = ReplayWatcher(session, out);
      EXPECT_FALSE(run.report.stopped_at_gap.has_value());
      EXPECT_TRUE(run.report.capped_logs.empty());
      EXPECT_EQ(run.readings, 4);
    }

    // Replayed program watching the topic live ("reader"): reader's own
    // cap/mark/gap still applies (never rescued by writer).
    {
      const RecordedSession session{dir, "reader"};
      SimulationEnvironment env;
      Loop loop{
          env,
          log::LogWriter{out + "/reader.tlog", "reader", ReadBackLogOptions()},
          Loop::Options{.start = session.loop_start(),
                        .run_start = session.run_start()}};
      SensorWatcher watcher{loop};
      if (fault == ReaderFault::kGapRecord) {
        const InputReplayReport report = ReplayInputs(loop, env, session);
        EXPECT_TRUE(report.stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayInputs(loop, env, session), ReplayError);
      }
    }

    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }

  // Incomplete writer still refuses capped reader.
  enum class WriterDefect {
    kNoExit,
    kTruncated,
    kGapped,
    kCapped,
    kMissingSeq0
  };
  for (const WriterDefect defect :
       {WriterDefect::kNoExit, WriterDefect::kTruncated, WriterDefect::kGapped,
        WriterDefect::kCapped, WriterDefect::kMissingSeq0}) {
    const std::string dir = TempDir("incomplete_writer_refuses");
    const std::string out = TempDir("incomplete_writer_refuses_out");
    const std::string wpath = dir + "/writer.tlog";
    if (defect == WriterDefect::kMissingSeq0) {
      // Writer starts at sequence 1 (missing sequence 0), reader also starts
      // at sequence 1 -> held(topic, 0, max_seq + 1) is false.
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
        const Context tick{.kind = EventKind::TIMER,
                           .source_id = 1,
                           .dispatch_index = 1,
                           .event_time = kOrigin + 2ms,
                           .now = kOrigin + 2ms,
                           .sequence = 1};
        writer.dispatch(tick, {});
        const EventsTest::SensorMessage reading{2, 1.0F, 1.0F};
        writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0, 1);
        writer.finish(Context{.kind = EventKind::EXIT,
                              .dispatch_index = 2,
                              .event_time = kOrigin + 3ms,
                              .now = kOrigin + 3ms});
        writer.flush();
      }
      {
        log::LogWriter writer{dir + "/reader.tlog", "reader",
                              ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
        const EventsTest::SensorMessage reading{2, 1.0F, 1.0F};
        writer.dispatch(Context{.kind = EventKind::MESSAGE,
                                .source_id = 0,
                                .dispatch_index = 1,
                                .event_time = kDrain,
                                .now = kDrain + 5us,
                                .publish_time = kOrigin + 2ms,
                                .sequence = 1},
                        std::as_bytes(std::span{&reading, 1}));
        writer.finish(Context{.kind = EventKind::EXIT,
                              .dispatch_index = 2,
                              .event_time = kDrain + 10us,
                              .now = kDrain + 10us});
        writer.flush();
      }
    } else {
      const std::vector<std::uint64_t> woff = WriterLog(dir);
      ReaderLog(dir);
      if (defect == WriterDefect::kNoExit) {
        std::filesystem::resize_file(wpath, woff.back());
      } else if (defect == WriterDefect::kTruncated) {
        std::ofstream append{wpath, std::ios::binary | std::ios::app};
        const char garbage[16] = {1, 2, 3, 4};
        append.write(garbage, sizeof(garbage));
      } else if (defect == WriterDefect::kGapped) {
        MarkGap(wpath, kOrigin + 1ms);
      } else if (defect == WriterDefect::kCapped) {
        CreateEmptyFile(log::CappedMarkerPath(wpath));
      }
    }
    CreateEmptyFile(log::CappedMarkerPath(dir + "/reader.tlog"));
    const RecordedSession session{dir};
    EXPECT_THROW(ReplayWatcher(session, out), ReplayError);
    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// Merging by (topic, sequence) fails closed with ReplayError naming
// the topic and sequence when two records share (topic, sequence) with
// differing payload or publish_time_ns, or when a single log observes a
// non-monotonic sequence (e.g. a segment re-created outside a launcher session
// restarting at 0).
// REQ-OPS-14
TEST(InputReplay, FailClosedOnConflictingOrNonMonotonicSequences) {
  {
    SCOPED_TRACE("conflicting payload across logs on same (topic, sequence)");
    const std::string dir = TempDir("conflict_payload");
    WriterLog(dir);
    const std::string rpath = dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
      const EventsTest::SensorMessage different{999, 9.0F, 9.0F};
      writer.dispatch(Context{.kind = EventKind::MESSAGE,
                              .source_id = 0,
                              .dispatch_index = 1,
                              .event_time = kDrain,
                              .now = kDrain + 5us,
                              .publish_time = kOrigin + 1ms,
                              .sequence = 0},
                      std::as_bytes(std::span{&different, 1}));
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 2,
                            .event_time = kDrain + 10us,
                            .now = kDrain + 10us});
      writer.flush();
    }
    try {
      const RecordedSession session{dir};
      ADD_FAILURE() << "accepted conflicting payloads for sequence 0";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(kTopics.sensor), std::string::npos) << what;
      EXPECT_NE(what.find("sequence 0"), std::string::npos) << what;
    }
    // Also fails when replaying "reader" (own_log vs writer cross-check).
    try {
      const RecordedSession session{dir, "reader"};
      ADD_FAILURE() << "accepted conflicting own_log vs writer sequence 0";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(kTopics.sensor), std::string::npos) << what;
      EXPECT_NE(what.find("sequence 0"), std::string::npos) << what;
    }
    std::filesystem::remove_all(dir);
  }
  {
    SCOPED_TRACE(
        "conflicting publish_time_ns across logs on same (topic, sequence)");
    const std::string dir = TempDir("conflict_time");
    WriterLog(dir);
    const std::string rpath = dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
      const EventsTest::SensorMessage same{1, 1.0F, 1.0F};
      writer.dispatch(
          Context{.kind = EventKind::MESSAGE,
                  .source_id = 0,
                  .dispatch_index = 1,
                  .event_time = kDrain,
                  .now = kDrain + 5us,
                  .publish_time = kOrigin + 9ms,  // differs from 1ms
                  .sequence = 0},
          std::as_bytes(std::span{&same, 1}));
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 2,
                            .event_time = kDrain + 10us,
                            .now = kDrain + 10us});
      writer.flush();
    }
    try {
      const RecordedSession session{dir};
      ADD_FAILURE() << "accepted conflicting publish_time_ns for sequence 0";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(kTopics.sensor), std::string::npos) << what;
      EXPECT_NE(what.find("sequence 0"), std::string::npos) << what;
    }
    std::filesystem::remove_all(dir);
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single sender log (restarted at 0)");
    const std::string dir = TempDir("nonmono_sender");
    const std::string wpath = dir + "/writer.tlog";
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        const Context tick{
            .kind = EventKind::TIMER,
            .source_id = 1,
            .dispatch_index = static_cast<std::uint64_t>(i + 1),
            .event_time = kOrigin + std::chrono::milliseconds{i + 1},
            .now = kOrigin + std::chrono::milliseconds{i + 1},
            .sequence = 1};
        writer.dispatch(tick, {});
        const EventsTest::SensorMessage reading{i + 1, 1.0F, 1.0F};
        writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0, seqs[i]);
      }
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 4,
                            .event_time = kOrigin + 5ms,
                            .now = kOrigin + 5ms});
      writer.flush();
    }
    try {
      const RecordedSession session{dir};
      ADD_FAILURE() << "accepted non-monotonic sender sequence 0 after 1";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(kTopics.sensor), std::string::npos) << what;
      EXPECT_NE(what.find("sequence 0"), std::string::npos) << what;
    }
    std::filesystem::remove_all(dir);
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single reader log across segment boundary");
    const std::string dir = TempDir("nonmono_reader_seg");
    const std::string rpath = dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        const EventsTest::SensorMessage reading{i + 1, 1.0F, 1.0F};
        writer.dispatch(
            Context{.kind = EventKind::MESSAGE,
                    .source_id = 0,
                    .dispatch_index = static_cast<std::uint64_t>(i + 1),
                    .event_time = kDrain,
                    .now = kDrain + std::chrono::microseconds{5 * (i + 1)},
                    .publish_time = kOrigin + std::chrono::milliseconds{i + 1},
                    .sequence = seqs[i]},
            std::as_bytes(std::span{&reading, 1}));
      }
      writer.finish(Context{.kind = EventKind::EXIT,
                            .dispatch_index = 4,
                            .event_time = kDrain + 25us,
                            .now = kDrain + 25us});
      writer.flush();
    }
    RotateAt(rpath, {kDrain + 15us});
    try {
      const RecordedSession session{dir};
      ADD_FAILURE() << "accepted non-monotonic reader sequence across segment";
    } catch (const ReplayError& e) {
      const std::string what = e.what();
      EXPECT_NE(what.find(kTopics.sensor), std::string::npos) << what;
      EXPECT_NE(what.find("sequence 0"), std::string::npos) << what;
    }
    std::filesystem::remove_all(dir);
  }
}

// Wave 9 B1 regression test: under allow_capped with segment 0 rotated out,
// late-EXIT clamping still suppresses a fabricated firing for timers observed
// in the kept window, while an unobserved timer (e.g. disarmed in rotated-out
// segment 0) does not clamp loop_end() early.
// REQ-OPS-14
TEST(InputReplay, AllowCappedClampsLateExitWhenSegmentZeroRotatedOut) {
  struct TwoTimers {
    explicit TwoTimers(Loop& loop)
        : fast{make_timer<&TwoTimers::on_fast>(loop, "fast", this)},
          disarmed_early{
              make_timer<&TwoTimers::on_early>(loop, "early", this)} {
      fast.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
      // Offset 6.5 ms: if unobserved disarmed_early participated in clamping,
      // run_start (4 ms) + 6.5 ms = 10.5 ms would clamp earlier than fast's
      // unfired 11 ms deadline.
      disarmed_early.setup_periodic(loop.monotonic_now() + 6500us, 6500us);
    }
    void on_fast(const Context&) {}
    void on_early(const Context&) {}
    Timer<Loop> fast;
    Timer<Loop> disarmed_early;
  };
  const std::string dir = TempDir("allow_capped_late_exit");
  const std::string out = TempDir("allow_capped_late_exit_out");
  const std::string path = dir + "/two_timers.tlog";
  {
    log::LogWriter writer{path, "two_timers", ReadBackLogOptions()};
    writer.start(ManifestOf<TwoTimers>(dir + "/unused.tlog"), kOrigin);
    // In segment 0: timer 1 ("early") fires once and disarms itself; timer 0
    // ("fast") fires at 1..10 ms.
    std::uint64_t dispatch = 0;
    const MonotonicTime first = kOrigin + kLateRun + 1ms;
    writer.dispatch(Context{.kind = EventKind::TIMER,
                            .source_id = 0,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1},
                    {});
    const Context early_ctx{.kind = EventKind::TIMER,
                            .source_id = 1,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1};
    writer.dispatch(early_ctx, {});
    writer.dispatch(Context{.kind = EventKind::DISARM_TIMER,
                            .source_id = 1,
                            .dispatch_index = dispatch,
                            .event_time = first,
                            .now = first},
                    {});
    for (int i = 2; i <= 10; ++i) {
      const MonotonicTime deadline =
          kOrigin + kLateRun + std::chrono::milliseconds{i};
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 0,
                              .dispatch_index = ++dispatch,
                              .event_time = deadline,
                              .now = deadline,
                              .sequence = 1},
                      {});
    }
    // Late EXIT at 11.5 ms, after fast's unfired 11 ms deadline.
    const MonotonicTime late_exit = kOrigin + kLateRun + 11ms + 500us;
    writer.finish(Context{.kind = EventKind::EXIT,
                          .dispatch_index = ++dispatch,
                          .event_time = late_exit,
                          .now = late_exit});
    writer.flush();
  }
  RotateAt(path, {kOrigin + kLateRun + 5ms});
  std::filesystem::remove(log::LogSegmentPath(path, 0));
  CreateEmptyFile(log::CappedMarkerPath(path));

  const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
  ASSERT_EQ(kept_firings.size(), 6u);  // 5..10 ms of fast only
  const InputReplayOptions opts{.allow_capped = true};
  const RecordedSession session{dir, "two_timers", opts};
  // Clamped to 1 ns before fast's unfired 11 ms deadline (not clamped early at
  // 10.5 ms by unobserved disarmed_early, and not left unclamped at 11.5 ms).
  EXPECT_EQ(session.loop_end(), kOrigin + kLateRun + 11ms - Duration{1});

  SimulationEnvironment env;
  Loop loop{env,
            log::LogWriter{out + "/two_timers.tlog", "two_timers",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TwoTimers prog{loop};
  ::testing::internal::CaptureStderr();
  const InputReplayReport report = ReplayInputs(loop, env, session, opts);
  static_cast<void>(::testing::internal::GetCapturedStderr());
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  // Replayed fast fires at 5..10 ms (no fabricated 11 ms firing).
  std::vector<std::int64_t> fast_firings;
  {
    log::LogReader reader{out + "/two_timers.tlog"};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind == static_cast<std::uint16_t>(EventKind::TIMER) &&
          record.header.source_id == 0) {
        fast_firings.push_back(record.header.event_time_ns);
      }
    }
  }
  EXPECT_EQ(fast_firings, kept_firings);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// An unconsumed IncompleteLogHeader file or a manifest-listed
// missing/unexited/capped/failed writer run must prevent writer_complete from
// falsely rescuing a capped or gapped reader. REQ-OPS-14
TEST(InputReplay, MissingOrIncompleteRestartedWriterDoesNotRescueReader) {
  {
    SCOPED_TRACE(
        "unconsumed IncompleteLogHeader prevents writer rescue (capped & "
        "gapped)");
    for (const bool gapped_reader : {false, true}) {
      SCOPED_TRACE(gapped_reader ? "gapped reader" : "capped reader");
      const std::string dir = TempDir("incomplete_restart_no_rescue");
      const std::string out = TempDir("incomplete_restart_no_rescue_out");
      WriterLog(dir);
      ReaderLog(dir);
      if (gapped_reader) {
        MarkGap(dir + "/reader.tlog", kDrain + 5us);
      } else {
        CreateEmptyFile(log::CappedMarkerPath(dir + "/reader.tlog"));
      }
      // Truncated-header restarted writer log: skipped on IncompleteLogHeader
      // with no later readable segment to consume it.
      CreateEmptyFile(dir + "/writer.restart1.tlog");

      ::testing::internal::CaptureStderr();
      const RecordedSession session{dir};
      static_cast<void>(::testing::internal::GetCapturedStderr());
      if (gapped_reader) {
        const WatcherRun run = ReplayWatcher(session, out);
        EXPECT_TRUE(run.report.stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayWatcher(session, out), ReplayError);
      }
      std::filesystem::remove_all(dir);
      std::filesystem::remove_all(out);
    }
  }
  {
    SCOPED_TRACE(
        "manifest listing missing restarted writer log, log_capped, or "
        "recorder_failed/log_gap on missing log prevents writer rescue");
    enum class WriterManifestFault {
      kMissingRestartLog,
      kWriterLogCapped,
      kWriterRecorderFailedMissing,
      kWriterLogGapMissing,
    };
    for (const WriterManifestFault fault :
         {WriterManifestFault::kMissingRestartLog,
          WriterManifestFault::kWriterLogCapped,
          WriterManifestFault::kWriterRecorderFailedMissing,
          WriterManifestFault::kWriterLogGapMissing}) {
      const std::string dir = TempDir("manifest_writer_no_rescue");
      const std::string out = TempDir("manifest_writer_no_rescue_out");
      WriterLog(dir);
      ReaderLog(dir);
      const std::uint64_t id =
          log::LogReader{dir + "/writer.tlog"}.session_id();
      CreateEmptyFile(log::CappedMarkerPath(dir + "/reader.tlog"));
      std::ofstream manifest{dir + "/manifest.json"};
      switch (fault) {
        case WriterManifestFault::kMissingRestartLog:
          manifest << "{\"session_id\": " << id
                   << ", \"nodes\": [{\"name\": \"writer\", \"log_paths\": "
                      "[\"/s/writer.tlog\", \"/s/writer.restart1.tlog\"], "
                      "\"log_capped\": false, \"log_gap\": false, "
                      "\"gap_logs\": [], \"recorder_failed\": false, "
                      "\"recorder_failed_logs\": []}]}\n";
          break;
        case WriterManifestFault::kWriterLogCapped:
          manifest << "{\"session_id\": " << id
                   << ", \"nodes\": [{\"name\": \"writer\", \"log_paths\": "
                      "[\"/s/writer.tlog\"], \"log_capped\": true, "
                      "\"log_gap\": false, \"gap_logs\": [], "
                      "\"recorder_failed\": false, "
                      "\"recorder_failed_logs\": []}]}\n";
          break;
        case WriterManifestFault::kWriterRecorderFailedMissing:
          manifest << "{\"session_id\": " << id
                   << ", \"nodes\": [{\"name\": \"writer\", \"log_paths\": "
                      "[\"/s/writer.tlog\"], \"log_capped\": false, "
                      "\"log_gap\": false, \"gap_logs\": [], "
                      "\"recorder_failed\": true, \"recorder_failed_logs\": "
                      "[\"/s/writer.restart1.tlog\"]}]}\n";
          break;
        case WriterManifestFault::kWriterLogGapMissing:
          manifest << "{\"session_id\": " << id
                   << ", \"nodes\": [{\"name\": \"writer\", \"log_paths\": "
                      "[\"/s/writer.tlog\"], \"log_capped\": false, "
                      "\"log_gap\": true, \"gap_logs\": "
                      "[\"/s/writer.restart1.tlog\"], \"recorder_failed\": "
                      "false, \"recorder_failed_logs\": []}]}\n";
          break;
      }
      manifest.close();

      const RecordedSession session{dir};
      EXPECT_THROW(ReplayWatcher(session, out), ReplayError);
      std::filesystem::remove_all(dir);
      std::filesystem::remove_all(out);
    }
  }
}

// An inconsistent manifest with log_gap: true and gap_logs: [] still
// fails closed as a member-wide log_gap mark on an unexited log. REQ-OPS-14
TEST(InputReplay, InconsistentLogGapTrueWithEmptyGapLogsFailsClosed) {
  const std::string dir = TempDir("inconsistent_empty_gap_logs");
  const std::string out = TempDir("inconsistent_empty_gap_logs_out");
  const std::vector<std::uint64_t> woff = WriterLog(dir);
  const std::string wpath = dir + "/writer.tlog";
  const std::uint64_t id = log::LogReader{wpath}.session_id();
  // Drop EXIT so manifest log_gap refuses the log.
  std::filesystem::resize_file(wpath, woff.back());
  std::ofstream{dir + "/manifest.json"}
      << "{\"session_id\": " << id
      << ", \"nodes\": [{\"name\": \"writer\", \"log_paths\": "
         "[\"/s/writer.tlog\"], \"log_capped\": false, \"log_gap\": true, "
         "\"gap_logs\": [], \"recorder_failed\": false, "
         "\"recorder_failed_logs\": []}]}\n";

  const RecordedSession session{dir};
  try {
    ReplayWatcher(session, out);
    ADD_FAILURE() << "accepted unexited log with log_gap:true and gap_logs:[]";
  } catch (const ReplayError& e) {
    EXPECT_NE(std::string{e.what()}.find("log_gap"), std::string::npos)
        << e.what();
  }
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// A MESSAGE/SEND record with a mismatched payload size must not
// close an open damaged stretch. REQ-OPS-14
TEST(InputReplay, WrongPayloadSizeRecordDoesNotCloseOpenStretch) {
  const std::string dir = TempDir("wrong_payload_stretch");
  const std::string out = TempDir("wrong_payload_stretch_out");
  const std::vector<std::uint64_t> woff = WriterLog(dir);
  // Drop writer EXIT so reader's damaged stretch is judged directly (not
  // bypassed by writer_complete).
  std::filesystem::resize_file(dir + "/writer.tlog", woff.back());
  const std::string rpath = dir + "/reader.tlog";
  {
    log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
    writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 2; ++i) {
      const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
      writer.dispatch(
          Context{.kind = EventKind::MESSAGE,
                  .source_id = 0,
                  .dispatch_index = static_cast<std::uint64_t>(i),
                  .event_time = kDrain,
                  .now = kDrain + std::chrono::microseconds{5 * i},
                  .publish_time = kOrigin + std::chrono::milliseconds{i},
                  .sequence = static_cast<std::uint64_t>(i - 1)},
          std::as_bytes(std::span{&reading, 1}));
    }
    // Receipt for sequence 2 with a 1-byte payload (wrong size for
    // SensorMessage): must be ignored and must NOT close the damaged stretch
    // on sequence 1.
    const std::byte bogus{0x42};
    writer.dispatch(Context{.kind = EventKind::MESSAGE,
                            .source_id = 0,
                            .dispatch_index = 3,
                            .event_time = kDrain,
                            .now = kDrain + 15us,
                            .publish_time = kOrigin + 3ms,
                            .sequence = 2},
                    std::span{&bogus, 1});
    writer.finish(Context{.kind = EventKind::EXIT,
                          .dispatch_index = 4,
                          .event_time = kDrain + 20us,
                          .now = kDrain + 20us});
    writer.flush();
  }
  const std::vector<std::uint64_t> roff = RecordOffsets(rpath);
  ASSERT_EQ(roff.size(), 4u);  // seq 0, seq 1, bogus seq 2, EXIT
  DamageRecord(rpath, roff[1]);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{dir};
  static_cast<void>(::testing::internal::GetCapturedStderr());
  const WatcherRun run = ReplayWatcher(session, out);
  ASSERT_TRUE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.report.stopped_at_gap->damage_offset, roff[1]);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// Tail-only damage (a truncated final record, as from a power loss) prints a
// stderr warning naming the log and the tail byte count, and replays the intact
// prefix without stopping at a gap.
// REQ-OPS-12
// REQ-OPS-14
TEST(InputReplay, TailOnlyDamageWarnsOnStderrNamingLogAndTailBytes) {
  constexpr std::uint64_t kTailBytes = 10;
  const std::string dir = TempDir("tail_only_damage");
  const std::string out = TempDir("tail_only_damage_out");
  const std::vector<std::uint64_t> offsets = WriterLog(dir);
  // offsets[0..7] are 4 (TIMER, SEND) pairs; offsets[8] is EXIT. Cut 10 bytes
  // into the 4th SEND so 3 readings stay intact and 10 damaged bytes remain.
  ASSERT_EQ(offsets.size(), 9u);
  const std::string wpath = dir + "/writer.tlog";
  std::filesystem::resize_file(wpath, offsets[7] + kTailBytes);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{dir};
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();

  EXPECT_NE(stderr_text.find("warning:"), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(wpath), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(std::to_string(kTailBytes) + " bytes"),
            std::string::npos)
      << stderr_text;

  const WatcherRun run = ReplayWatcher(session, out);
  EXPECT_FALSE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.readings, 3);
  std::filesystem::remove_all(dir);
  std::filesystem::remove_all(out);
}

// Extreme GAP timestamps: a GAP starting at INT64_MIN must saturate end to
// MonotonicTime::min() without signed int64 underflow (feeding zero messages),
// and a GAP starting at INT64_MAX must still be recorded as first_gap rather
// than silently dropped by value_or(MonotonicTime::max()).
// REQ-OPS-14
TEST(InputReplay, ExtremeGapTimestampsStopAtInt64MinAndDetectInt64Max) {
  const auto append_gap = [](const std::string& path, std::int64_t start_ns,
                             std::int64_t now_ns) {
    log::RecordHeader header{};
    header.kind = static_cast<std::uint16_t>(EventKind::GAP);
    header.source_id = log::GAP_SOURCE_ID;
    header.dispatch_index = 1;
    header.event_time_ns = start_ns;
    header.now_ns = now_ns;
    log::GapRecord detail{};
    detail.cause = static_cast<std::uint16_t>(log::GapCause::POOL_FULL);
    detail.first_lost_ns = start_ns;
    detail.last_lost_ns = start_ns;
    detail.last_dispatch_index = 1;
    detail.records = 1;
    detail.bytes = sizeof(log::RecordHeader);
    const auto stored = log::SealRecord(
        header,
        std::span<const std::byte>{reinterpret_cast<const std::byte*>(&detail),
                                   sizeof(detail)});
    std::ofstream out{path, std::ios::binary | std::ios::app};
    ASSERT_TRUE(out.is_open());
    out.write(reinterpret_cast<const char*>(&header), sizeof(header));
    out.write(reinterpret_cast<const char*>(stored.data()),
              static_cast<std::streamsize>(stored.size()));
    ASSERT_TRUE(out.good());
  };

  {
    SCOPED_TRACE("GAP timestamp at INT64_MIN");
    const std::string dir = TempDir("gap_int64_min");
    const std::string out = TempDir("gap_int64_min_out");
    WriterLog(dir);
    const std::string wpath = dir + "/writer.tlog";
    append_gap(wpath, std::numeric_limits<std::int64_t>::min(),
               (kOrigin + 6ms).nanos());

    const RecordedSession session{dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    ASSERT_TRUE(sensor->first_gap.has_value());
    EXPECT_EQ(*sensor->first_gap, MonotonicTime::min());

    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::min());
    EXPECT_EQ(run.readings, 0);

    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }

  {
    SCOPED_TRACE("GAP timestamp at INT64_MAX");
    const std::string dir = TempDir("gap_int64_max");
    const std::string out = TempDir("gap_int64_max_out");
    const std::string wpath = dir + "/writer.tlog";
    const MonotonicTime near_max = MonotonicTime::max() - 10ms;
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), near_max);
      for (int i = 1; i <= 2; ++i) {
        const Context tick{
            .kind = EventKind::TIMER,
            .source_id = 1,
            .dispatch_index = static_cast<std::uint64_t>(i),
            .event_time = near_max + std::chrono::milliseconds{i},
            .now = near_max + std::chrono::milliseconds{i},
            .sequence = 1};
        writer.dispatch(tick, {});
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      writer.flush();
    }
    append_gap(wpath, std::numeric_limits<std::int64_t>::max(),
               std::numeric_limits<std::int64_t>::max());

    const RecordedSession session{dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    ASSERT_TRUE(sensor->first_gap.has_value());
    EXPECT_EQ(*sensor->first_gap, MonotonicTime::max());

    const WatcherRun run = ReplayWatcher(session, out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::max());
    EXPECT_EQ(run.readings, 2);

    std::filesystem::remove_all(dir);
    std::filesystem::remove_all(out);
  }
}

// --- realtime-shaped recordings of the replayed program's own run ---------

// Probe's topics: a latest-value watcher that is not prompt, a prompt
// sequence watcher, and a sequence watcher that is not prompt (a node's
// Subscription, callback, and Wake::kAtDrain callback).
constexpr std::string_view kProbeLatest = "/probe/latest";
constexpr std::string_view kProbePrompt = "/probe/prompt";
constexpr std::string_view kProbeQuiet = "/probe/quiet";
constexpr Duration kProbePeriod = 1ms;

// One dispatch as Probe saw it: its source (0 the tick, then its watchers
// in registration order), what it delivered (a message's sensor_id, a
// firing's deadline) and every watcher's value as the handler saw it.
struct ProbeSeen {
  std::uint16_t source{0};
  std::int64_t value{0};
  std::array<int, 3> values{};
  bool operator==(const ProbeSeen&) const = default;
};

std::ostream& operator<<(std::ostream& out, const ProbeSeen& seen) {
  return out << "{source " << seen.source << ", value " << seen.value
             << ", sees " << seen.values[0] << "/" << seen.values[1] << "/"
             << seen.values[2] << "}";
}

template <typename L>
class Probe {
 public:
  explicit Probe(L& loop)
      : tick_{make_timer<&Probe::on_tick>(loop, "tick", this)} {
    loop.register_watcher(
        kProbeLatest, sizeof(EventsTest::SensorMessage),
        alignof(EventsTest::SensorMessage),
        schema::Of<EventsTest::SensorMessage>(),
        make_message_thunk<EventsTest::SensorMessage, &Probe::on_message>(this),
        /*latest_only=*/true);
    prompt_ = watch<EventsTest::SensorMessage, &Probe::on_message>(
        loop, kProbePrompt, this);
    watch<EventsTest::SensorMessage, &Probe::on_message>(loop, kProbeQuiet,
                                                         this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }

  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<ProbeSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({context.source_id, context.event_time.nanos(), values_});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - 1U) = message.sensor_id();
    seen.push_back({context.source_id, message.sensor_id(), values_});
  }

  Timer<L> tick_;
  std::uint16_t prompt_{0};
  std::array<int, 3> values_{};
};

// One dispatch of Probe's live run: source 0 is a tick firing.
struct LiveDispatch {
  std::uint16_t source{0};
  MonotonicTime event_time;
  MonotonicTime now;
  MonotonicTime published;  // a message's
  std::uint64_t sequence{0};
  int value{0};
  // A firing's send on the program's sender (WriteLiveLog), when not 0.
  int sent{0};
  // A message's Context::dropped: what its watcher skipped before it.
  std::uint64_t dropped{0};
};

// Writes `run` as Probe's live log in `dir`, as RealtimeEventLoop's
// LogWriter does, then its EXIT 1 us after the last dispatch. A firing's
// `sequence` is its cycles (0 is 1). `file` and `origin` name another run's
// log (a restart's, `probe.restart1.tlog`) and its origin.
void WriteProbeLog(const std::string& dir, const std::vector<LiveDispatch>& run,
                   const std::string& file = "probe.tlog",
                   MonotonicTime origin = kOrigin) {
  log::LogWriter writer{dir + "/" + file, "probe", ReadBackLogOptions()};
  writer.start(ManifestOf<Probe<Loop>>(dir + "/unused.tlog"), origin);
  std::uint64_t index = 0;
  for (const LiveDispatch& live : run) {
    const bool firing = live.source == 0;
    const EventsTest::SensorMessage message{live.value, 0.0F, 0.0F};
    writer.dispatch(
        Context{.kind = firing ? EventKind::TIMER : EventKind::MESSAGE,
                .source_id = live.source,
                .dispatch_index = ++index,
                .event_time = live.event_time,
                .now = live.now,
                .publish_time = firing ? MonotonicTime{} : live.published,
                .sequence = firing ? std::max<std::uint64_t>(live.sequence, 1)
                                   : live.sequence},
        firing ? std::span<const std::byte>{}
               : std::as_bytes(std::span{&message, 1}));
  }
  const MonotonicTime exit = run.back().now + 1us;
  writer.finish(Context{.kind = EventKind::EXIT,
                        .dispatch_index = ++index,
                        .event_time = exit,
                        .now = exit});
  writer.flush();
}

// What Probe saw live: its log replayed exactly (ReplayEventLoop), which
// dispatches the recorded order.
std::vector<ProbeSeen> ProbeLive(const std::string& dir) {
  log::LogReader reader{dir + "/probe.tlog"};
  ReplayEventLoop<> replay{reader};
  Probe<ReplayEventLoop<>> probe{replay};
  replay.run();
  EXPECT_TRUE(replay.reached_exit());
  return probe.seen;
}

// What Probe sees fed its own receipts by input replay, under
// Delivery::ON_PUBLISH as it ran live.
std::vector<ProbeSeen> ProbeReplayed(const std::string& dir) {
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .delivery = Delivery::ON_PUBLISH,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  Probe<SimulatedEventLoop<>> probe{loop};
  for (const std::uint16_t id : probe.prompts()) loop.set_prompt(id);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  return probe.seen;
}

// A program the session ran is fed its own receipts at the drains that
// delivered them live, in the recorded dispatch order, so each handler sees
// the values it saw live. The realtime loop stamps a woken drain with when
// it saw the wake, but a prompt message in it with its publication time,
// and a wake that finds a prompt topic readable drains before an expired
// timer. Rows: a latest value drained by a prompt topic's wake reaches the
// prompt callback after it; a prompt message published after a deadline and
// drained before that timer reaches the timer, before a later message of
// its topic. Generated runs:
// InputReplay.GeneratedRunsOfEveryDrainShapeReplayAsRecorded.
// REQ-OPS-14
TEST(InputReplay, AProgramsOwnRunReplaysInItsRecordedDispatchOrder) {
  const std::string dir = TempDir("own_order");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const std::vector<Row> rows = {
      {"a wake drains a latest value before the prompt callback",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2600us), at(2600us), at(2300us), 0, 1},
        {2, at(2500us), at(2602us), at(2500us), 0, 2}}},
      {"a prompt message published after a deadline wakes before the timer",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {0, at(3ms), at(3005us)},
        {2, at(4020us), at(4050us), at(4020us), 0, 1},
        {2, at(4ms), at(4070us), at(4060us), 1, 2},
        {0, at(4ms), at(4080us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteProbeLog(dir, row.run);
    const std::vector<ProbeSeen> live = ProbeLive(dir);
    ASSERT_EQ(live.size(), row.run.size());
    EXPECT_EQ(ProbeReplayed(dir), live);
  }
  std::filesystem::remove_all(dir);
}

// --- the replayed program's own drains, by shape ---------------------------

// A program that watches one topic twice: a latest-value watcher (source 1)
// and a prompt sequence callback (source 2), as a node that reads
// /hw/state/driver_station through Target plumbing and has a Driver Station
// listener.
template <typename L>
class TwiceWatcher {
 public:
  explicit TwiceWatcher(L& loop)
      : tick_{make_timer<&TwiceWatcher::on_tick>(loop, "tick", this)} {
    loop.register_watcher(kProbeLatest, sizeof(EventsTest::SensorMessage),
                          alignof(EventsTest::SensorMessage),
                          schema::Of<EventsTest::SensorMessage>(),
                          make_message_thunk<EventsTest::SensorMessage,
                                             &TwiceWatcher::on_message>(this),
                          /*latest_only=*/true);
    prompt_ = watch<EventsTest::SensorMessage, &TwiceWatcher::on_message>(
        loop, kProbeLatest, this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }

  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<ProbeSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({context.source_id, context.event_time.nanos(), values_});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - 1U) = message.sensor_id();
    seen.push_back({context.source_id, message.sensor_id(), values_});
  }

  Timer<L> tick_;
  std::uint16_t prompt_{0};
  std::array<int, 3> values_{};
};

// Writes `run` as program P's live log in `dir`, as WriteProbeLog does; a
// dispatch with no publication time is a firing, and a firing's `sent` its
// send on P's sender, numbered from 0 along the log.
template <template <typename> class P>
void WriteLiveLog(const std::string& dir, const std::vector<LiveDispatch>& run,
                  const std::string& file = "probe.tlog",
                  MonotonicTime origin = kOrigin) {
  log::LogWriter writer{dir + "/" + file, "probe", ReadBackLogOptions()};
  const Manifest manifest = ManifestOf<P<Loop>>(dir + "/unused.tlog");
  const auto sender = std::find_if(
      manifest.begin(), manifest.end(), [](const Registration& registration) {
        return registration.kind == SourceKind::SENDER;
      });
  writer.start(manifest, origin);
  std::uint64_t index = 0;
  std::uint64_t sends = 0;
  for (const LiveDispatch& live : run) {
    const bool firing = live.published == MonotonicTime{};
    const EventsTest::SensorMessage message{live.value, 0.0F, 0.0F};
    const Context context{
        .kind = firing ? EventKind::TIMER : EventKind::MESSAGE,
        .source_id = live.source,
        .dispatch_index = ++index,
        .event_time = live.event_time,
        .now = live.now,
        .publish_time = firing ? MonotonicTime{} : live.published,
        .sequence =
            firing ? std::max<std::uint64_t>(live.sequence, 1) : live.sequence,
        .dropped = firing ? 0 : live.dropped};
    writer.dispatch(context, firing ? std::span<const std::byte>{}
                                    : std::as_bytes(std::span{&message, 1}));
    if (live.sent != 0 && sender != manifest.end()) {
      const EventsTest::SensorMessage sent{live.sent, 0.0F, 0.0F};
      writer.send(context, sender->id, std::as_bytes(std::span{&sent, 1}),
                  /*status=*/0, sends++);
    }
  }
  const MonotonicTime exit = run.back().now + 1us;
  writer.finish(Context{.kind = EventKind::EXIT,
                        .dispatch_index = ++index,
                        .event_time = exit,
                        .now = exit});
  writer.flush();
}

// What program P saw live (its log `file` in `dir` replayed exactly), and
// what it sees fed its own receipts (every log in `dir`) by input replay
// under `delivery`, on a loop that drains at most `cap` messages of a
// topic at once, its report in `report` when given.
template <template <typename> class P>
auto LiveOf(const std::string& dir, const std::string& file = "probe.tlog") {
  log::LogReader reader{dir + "/" + file};
  ReplayEventLoop<> replay{reader};
  P<ReplayEventLoop<>> program{replay};
  replay.run();
  EXPECT_FALSE(replay.diverged());
  EXPECT_TRUE(replay.reached_exit());
  return program.seen;
}

template <template <typename> class P>
auto ReplayedOf(const std::string& dir, std::size_t cap = 64,
                Delivery delivery = Delivery::ON_PUBLISH,
                InputReplayReport* report = nullptr) {
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .max_messages_per_tick = cap,
                                             .delivery = delivery,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  P<SimulatedEventLoop<>> program{loop};
  for (const std::uint16_t id : program.prompts()) loop.set_prompt(id);
  const InputReplayReport replayed = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(replayed.stopped_at_gap.has_value());
  if (report != nullptr) *report = replayed;
  return program.seen;
}

// One timer pass drains two messages of a topic watched twice: the
// latest-value watcher takes only the second, the callback both, its first
// seeing the latest watcher's value 2. Replay dispatches the same: the
// latest watcher never sees the message it skipped live.
// REQ-OPS-14
TEST(InputReplay, ALatestWatcherOfATopicWatchedTwiceSeesOnlyWhatItTookLive) {
  const std::string dir = TempDir("watched_twice");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<TwiceWatcher>(dir, {{0, at(1ms), at(1005us)},
                                   {1, at(2ms), at(2001us), at(1600us), 1, 2},
                                   {2, at(2ms), at(2002us), at(1500us), 0, 1},
                                   {2, at(2ms), at(2003us), at(1600us), 1, 2},
                                   {0, at(2ms), at(2004us)}});
  const std::vector<ProbeSeen> live = LiveOf<TwiceWatcher>(dir);
  ASSERT_EQ(live.size(), 5U);
  EXPECT_EQ(ReplayedOf<TwiceWatcher>(dir), live);
  std::filesystem::remove_all(dir);
}

// A program whose latest-value watcher comes after its sequence watchers: a
// tick (source 0), a prompt sequence watcher (1), a quiet sequence watcher
// (2) and a latest-value watcher (3). It records each dispatch's source and
// what it delivered (a message's sensor_id; 0 for a firing).
template <typename L>
class Flooded {
 public:
  explicit Flooded(L& loop)
      : tick_{make_timer<&Flooded::on_tick>(loop, "tick", this)} {
    prompt_ = watch<EventsTest::SensorMessage, &Flooded::on_message>(
        loop, kProbePrompt, this);
    watch<EventsTest::SensorMessage, &Flooded::on_message>(loop, kProbeQuiet,
                                                           this);
    loop.register_watcher(
        kProbeLatest, sizeof(EventsTest::SensorMessage),
        alignof(EventsTest::SensorMessage),
        schema::Of<EventsTest::SensorMessage>(),
        make_message_thunk<EventsTest::SensorMessage, &Flooded::on_message>(
            this),
        /*latest_only=*/true);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }

  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<std::pair<std::uint16_t, int>> seen;

 private:
  void on_tick(const Context& context) {
    seen.emplace_back(context.source_id, 0);
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.source_id, message.sensor_id());
  }

  Timer<L> tick_;
  std::uint16_t prompt_{0};
};

// A live drain holding more than the replay loop takes at once still
// reaches the program whole, in its recorded order, before the next drain.
// Rows: a woken drain of a prompt message and five quiet ones, replayed on
// a loop taking two of a topic per drain, before a second prompt message's
// wake; a timer pass whose first drain stopped at the live cap of 64 and
// whose second found a newer latest value, so one recorded drain holds two
// of a latest-value topic; and a timer pass whose first drain took a prompt
// message and stopped at the live cap of 64 quiet ones published before it,
// its second taking the 65th: one recorded drain of 65, on the same cap.
// REQ-OPS-14
TEST(InputReplay, ADrainTheReplayLoopCannotTakeWholeReplaysInOrder) {
  const std::string dir = TempDir("split_drain");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::size_t cap;
    std::vector<LiveDispatch> run;
  };
  std::vector<LiveDispatch> capped = {
      {0, at(1ms), at(1005us)}, {1, at(1500us), at(1500us), at(1500us), 0, 1}};
  for (int i = 0; i < 5; ++i) {
    capped.push_back({2, at(1500us), at(1501us + i * 1us), at(1400us),
                      static_cast<std::uint64_t>(i), 10 + i});
  }
  capped.push_back({1, at(1600us), at(1600us), at(1600us), 1, 2});
  capped.push_back({0, at(2ms), at(2005us)});
  std::vector<LiveDispatch> latest = {{0, at(1ms), at(1005us)}};
  for (int i = 0; i < 64; ++i) {
    latest.push_back({2, at(2ms), at(2001us), at(1500us),
                      static_cast<std::uint64_t>(i), 100 + i});
  }
  latest.push_back({3, at(2ms), at(2002us), at(1600us), 0, 1});
  latest.push_back({3, at(2ms), at(2003us), at(2002us), 1, 2});
  latest.push_back({0, at(2ms), at(2004us)});
  std::vector<LiveDispatch> flooded = {
      {0, at(1ms), at(1005us)}, {1, at(2ms), at(2001us), at(1900us), 0, 1}};
  for (int i = 0; i < 65; ++i) {
    flooded.push_back({2, at(2ms), at(2002us), at(1800us),
                       static_cast<std::uint64_t>(i), 100 + i});
  }
  flooded.push_back({0, at(2ms), at(2003us)});
  const std::vector<Row> rows = {
      {"a replay loop with a smaller cap than the live loop's", 2, capped},
      {"two receipts of a latest-value topic in one recorded drain", 64,
       latest},
      {"a timer pass's catch-up drain, on the live cap", 64, flooded},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<Flooded>(dir, row.run);
    const auto live = LiveOf<Flooded>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    EXPECT_EQ(ReplayedOf<Flooded>(dir, row.cap), live);
  }
  std::filesystem::remove_all(dir);
}

// The watchers of a generated program, in registration order: what each
// reads (latest value, prompt callback, quiet callback) and which of four
// topics, the last of which the program sends itself.
enum class Reads : std::uint8_t { kLatest, kPrompt, kQuiet };
struct Watching {
  Reads reads;
  std::size_t topic;
};
using Layout = std::array<Watching, 3>;
constexpr std::size_t kEchoTopic = 3;
constexpr std::array<Layout, 6> kLayouts = {{
    // A node's Subscription, callback and Wake::kAtDrain callback.
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 1}, {Reads::kQuiet, 2}}},
    // The latest value last: a timer pass's second drain can take a newer
    // one after nothing else, one recorded drain then holding two of it.
    {{{Reads::kPrompt, 0}, {Reads::kQuiet, 1}, {Reads::kLatest, 2}}},
    // One topic watched twice, its latest value first.
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 0}, {Reads::kQuiet, 1}}},
    // The same after a quiet topic, whose cap can end a timer pass's drain.
    {{{Reads::kQuiet, 1}, {Reads::kLatest, 0}, {Reads::kPrompt, 0}}},
    // A topic the program sends at every firing of its first timer and
    // watches, between two recorded ones.
    {{{Reads::kPrompt, 0}, {Reads::kQuiet, kEchoTopic}, {Reads::kLatest, 1}}},
    // One topic watched twice before a second prompt callback on another topic.
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 0}, {Reads::kPrompt, 1}}},
}};
constexpr std::array<std::string_view, 4> kShapedTopics = {
    "/shaped/first", "/shaped/second", "/shaped/third", "/shaped/echo"};
// What a generated program sends at the n-th firing of its first timer
// (from 1), on the topic it sends: above every recorded topic's value.
constexpr int kEchoed = 1000;
// Two timers, sources 0 and 1, due together every 2 ms.
constexpr std::array<Duration, 2> kShapedPeriods = {1ms, 2ms};
constexpr std::uint16_t kShapedTimers = 2;

// One dispatch as a generated program saw it: what ProbeSeen holds, its
// event_time (a firing's deadline; a message's drain), a firing's
// Context::sequence, the periods it counted (0 for a message), and a
// message's Context::sequence and dropped (0 for a firing).
struct ShapedSeen {
  ProbeSeen seen;
  std::int64_t event_ns{0};
  std::uint64_t cycles{0};
  std::uint64_t sequence{0};
  std::uint64_t dropped{0};
  bool operator==(const ShapedSeen&) const = default;
};

std::ostream& operator<<(std::ostream& out, const ShapedSeen& seen) {
  return out << seen.seen << " at " << seen.event_ns << " cycles "
             << seen.cycles << " sequence " << seen.sequence << " dropped "
             << seen.dropped;
}

template <typename L, std::size_t kLayout>
class Shaped {
 public:
  explicit Shaped(L& loop)
      : ticks_{make_timer<&Shaped::on_tick>(loop, "tick", this),
               make_timer<&Shaped::on_tick>(loop, "slow_tick", this)} {
    for (const Watching& watching : kLayouts.at(kLayout)) {
      const std::string_view topic = kShapedTopics.at(watching.topic);
      if (watching.reads == Reads::kLatest) {
        loop.register_watcher(
            topic, sizeof(EventsTest::SensorMessage),
            alignof(EventsTest::SensorMessage),
            schema::Of<EventsTest::SensorMessage>(),
            make_message_thunk<EventsTest::SensorMessage, &Shaped::on_message>(
                this),
            /*latest_only=*/true);
        continue;
      }
      const std::uint16_t id =
          watch<EventsTest::SensorMessage, &Shaped::on_message>(loop, topic,
                                                                this);
      if (watching.reads == Reads::kPrompt) prompts_.push_back(id);
    }
    for (const Watching& watching : kLayouts.at(kLayout)) {
      if (watching.topic == kEchoTopic) {
        echo_ = make_sender<EventsTest::SensorMessage>(
            loop, kShapedTopics.at(kEchoTopic));
      }
    }
    for (std::size_t timer = 0; timer < ticks_.size(); ++timer) {
      ticks_.at(timer).setup_periodic(
          loop.monotonic_now() + kShapedPeriods.at(timer),
          kShapedPeriods.at(timer));
    }
  }

  const std::vector<std::uint16_t>& prompts() const { return prompts_; }
  std::vector<ShapedSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({{context.source_id, context.event_time.nanos(), values_},
                    context.event_time.nanos(),
                    context.sequence});
    if (context.source_id == 0 && echo_.valid()) {
      echo_.send(EventsTest::SensorMessage{kEchoed + ++echoes_, 0.0F, 0.0F});
    }
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - kShapedTimers) = message.sensor_id();
    seen.push_back({{context.source_id, message.sensor_id(), values_},
                    context.event_time.nanos(),
                    0,
                    context.sequence,
                    context.dropped});
  }

  std::array<Timer<L>, 2> ticks_;
  Sender<L, EventsTest::SensorMessage> echo_;
  int echoes_{0};
  std::vector<std::uint16_t> prompts_;
  std::array<int, 3> values_{};
};

template <typename L>
using ShapedProbe = Shaped<L, 0>;
template <typename L>
using LatestLast = Shaped<L, 1>;
template <typename L>
using WatchedTwice = Shaped<L, 2>;
template <typename L>
using QuietFirst = Shaped<L, 3>;
template <typename L>
using Echoing = Shaped<L, 4>;
template <typename L>
using TwoPrompts = Shaped<L, 5>;

// How a generated program's live run goes besides its layout and cap.
struct Generation {
  Delivery delivery{Delivery::ON_PUBLISH};
  // The program restarts: a second run, its origin kRestartAfter after the
  // first's, reads each topic from the writer's next publication, the
  // writer having published on through the restart.
  bool restart{false};
  // One wait in eight oversleeps by 1 to 2.5 ms, so a firing can be a
  // period or more late: it coalesces the deadlines it missed (its cycles
  // above 1), as the realtime loop's scheduler does.
  bool late{false};
};

// One run's log: its origin, its dispatches and which of them are masked.
struct ShapedLog {
  MonotonicTime origin;
  std::vector<LiveDispatch> run;
  std::vector<bool> masked;
};

constexpr Duration kShapedSpan = 20ms;
constexpr Duration kRestartAfter = 30ms;

// A generated program's live run as RealtimeEventLoop makes one under
// ON_PUBLISH (or POLL), from `seed`, draining at most `cap` messages of a
// watcher at once: each topic's messages published at random times over
// 20 ms (50 ms with a restart), half of them in bursts 1 to 10 us apart,
// and readable up to 30 us later; a timer pass runs the due timers in
// (deadline, id) order, each after drains stamped with its deadline,
// repeated while one stops at the cap (up to (1023 / cap) + 2); a wait
// wakes for the next prompt message or deadline, up to 300 us late, and a
// readable prompt topic wins over an expired deadline; one wait in four is
// cut short by the backstop's woken drain, which finds no prompt message; a
// woken drain stamps a prompt message with its publication time and the
// others with the wake, and one that stops at the cap is followed at once
// by another, after any due timers. Under POLL nothing wakes the loop but
// its deadlines and its poll tick's (every 333 us, off the timers' grid),
// whose drain stamps every message with that deadline and is not repeated
// at the cap; an overdue poll tick coalesces. Each dispatch takes 1 to
// 4 us, and a drain reads what became readable while it ran, but both
// watchers of a topic watched twice read what was readable at its first
// read (one that became readable between them is not replayable: the
// replayed loop's watchers share one channel). The topic the program sends
// carries, from each firing of its first timer, kEchoed plus that firing's
// count, readable at once. `masked` marks the dispatches of a woken drain
// that ran past the next deadline or read a message published after it
// began: replay runs that drain at another instant (the deadline, or the
// latest publication), so their event_time is not compared. Each run lasts
// kShapedSpan.
// Reduces raw std::mt19937 output directly (its 32-bit sequence is standardized
// by C++, unlike std::uniform_int_distribution, which differs between libc++
// and libstdc++), so Linux and macOS draw the exact same sequence per seed.
std::int64_t UniformInt(std::mt19937& random, std::int64_t low,
                        std::int64_t high) {
  if (low > high) {
    throw std::logic_error("UniformInt: low > high");
  }
  const std::uint64_t diff =
      static_cast<std::uint64_t>(high) - static_cast<std::uint64_t>(low);
  constexpr std::uint64_t kRange = std::uint64_t{1} << 32;
  if (diff >= kRange) {
    throw std::logic_error("UniformInt: span exceeds 32 bits");
  }
  const std::uint64_t span_size = diff + 1u;
  const std::uint64_t limit = kRange - (kRange % span_size);
  std::uint64_t draw = 0;
  do {
    draw = random();
  } while (draw >= limit);
  return low + static_cast<std::int64_t>(draw % span_size);
}

std::vector<ShapedLog> GenerateShapedRun(const Layout& layout, std::size_t cap,
                                         std::uint32_t seed,
                                         const Generation& generation = {}) {
  const bool polled = generation.delivery == Delivery::POLL;
  constexpr Duration kPollPeriod = 333us;
  std::mt19937 random{seed};
  const auto uniform = [&](std::int64_t low, std::int64_t high) {
    return UniformInt(random, low, high);
  };
  const Duration span =
      generation.restart ? kRestartAfter + kShapedSpan : kShapedSpan;
  struct Pending {
    MonotonicTime published;
    MonotonicTime readable;
    std::uint64_t sequence{0};
    int value{0};
  };
  std::array<std::vector<Pending>, kShapedTopics.size()> topics;
  int value = 0;
  for (std::size_t index = 0; index < kEchoTopic; ++index) {
    std::vector<Pending>& topic = topics.at(index);
    std::vector<std::int64_t> times;
    const auto count = uniform(5, 40);
    for (std::int64_t k = 0; k < count; ++k) {
      std::int64_t time = uniform(100'000, span.count());
      times.push_back(time);
      if (uniform(0, 1) == 0) {
        for (auto burst = uniform(1, 4); burst > 0; --burst) {
          time += uniform(1'000, 10'000);
          times.push_back(time);
        }
      }
    }
    std::sort(times.begin(), times.end());
    MonotonicTime readable = kOrigin;
    for (const std::int64_t time : times) {
      const MonotonicTime published = kOrigin + Duration{time};
      readable = std::max(readable, published + Duration{uniform(0, 30'000)});
      topic.push_back({published, readable, topic.size(), ++value});
    }
  }
  const bool echoes = std::any_of(
      layout.begin(), layout.end(),
      [](const Watching& watching) { return watching.topic == kEchoTopic; });
  std::vector<ShapedLog> logs;
  const auto generate = [&](MonotonicTime origin) {
    ShapedLog& shaped = logs.emplace_back(ShapedLog{.origin = origin});
    std::vector<LiveDispatch>& run = shaped.run;
    // Per watcher: a run reads its topic from the writer's next publication.
    std::array<std::size_t, 3> next{};
    for (std::size_t w = 0; w < layout.size(); ++w) {
      const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
      next.at(w) = static_cast<std::size_t>(
          std::partition_point(topic.begin(), topic.end(),
                               [&](const Pending& message) {
                                 return message.published <= origin;
                               }) -
          topic.begin());
    }
    int echoed = 0;
    MonotonicTime now = origin;
    const auto dispatch = [&](LiveDispatch live) {
      run.push_back(live);
      shaped.masked.push_back(false);
      now = now + Duration{uniform(1'000, 4'000)};
    };
    std::array<MonotonicTime, 2> deadlines = {origin + kShapedPeriods[0],
                                              origin + kShapedPeriods[1]};
    // Returns whether a sequence watcher stopped at the cap.
    const auto drain = [&](MonotonicTime tick, bool woken) {
      const std::size_t start = run.size();
      bool capped = false;
      std::array<std::optional<MonotonicTime>, kShapedTopics.size()> horizons;
      for (std::size_t w = 0; w < layout.size(); ++w) {
        const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
        const MonotonicTime horizon =
            horizons.at(layout.at(w).topic).value_or(now);
        horizons.at(layout.at(w).topic) = horizon;
        std::size_t& unread = next.at(w);
        const auto source = static_cast<std::uint16_t>(w + kShapedTimers);
        if (layout.at(w).reads == Reads::kLatest) {
          std::size_t newest = unread;
          while (newest < topic.size() && topic[newest].readable <= horizon) {
            ++newest;
          }
          if (newest == unread) continue;
          const std::uint64_t skipped = newest - 1 - unread;
          unread = newest;
          const Pending& message = topic[newest - 1];
          dispatch({source, tick, now, message.published, message.sequence,
                    message.value, 0, skipped});
          continue;
        }
        const bool prompt = layout.at(w).reads == Reads::kPrompt;
        std::size_t taken = 0;
        while (taken < cap && unread < topic.size() &&
               topic[unread].readable <= horizon) {
          const Pending& message = topic[unread++];
          ++taken;
          dispatch({source,
                    woken && prompt ? std::min(message.published, now) : tick,
                    now, message.published, message.sequence, message.value});
        }
        capped = capped || taken == cap;
      }
      if (woken) {
        bool elsewhere = tick > std::min(deadlines[0], deadlines[1]);
        for (std::size_t k = start; k < run.size(); ++k) {
          elsewhere = elsewhere || run[k].published > tick;
        }
        for (std::size_t k = start; k < run.size(); ++k) {
          shaped.masked[k] = elsewhere;
        }
      }
      return capped;
    };
    const std::size_t max_passes = 1023 / cap + 2;
    const auto prompt_readable = [&]() -> std::optional<MonotonicTime> {
      std::optional<MonotonicTime> earliest;
      for (std::size_t w = 0; w < layout.size(); ++w) {
        const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
        if (layout.at(w).reads != Reads::kPrompt ||
            next.at(w) >= topic.size()) {
          continue;
        }
        const MonotonicTime readable = topic[next.at(w)].readable;
        if (!earliest || readable < *earliest) earliest = readable;
      }
      return earliest;
    };
    std::optional<bool> backlog;  // a capped woken drain's: drain again
    MonotonicTime poll = origin + kPollPeriod;
    while (true) {
      while (true) {
        const std::size_t timer = deadlines[1] < deadlines[0] ? 1 : 0;
        if (polled && poll < deadlines.at(timer) && poll <= now) {
          drain(poll, false);
          while (poll <= now) poll = poll + kPollPeriod;
          continue;
        }
        if (deadlines.at(timer) > now) break;
        const Duration period = kShapedPeriods.at(timer);
        const Duration late = now - deadlines.at(timer);
        if (!generation.late && late >= period) {
          throw std::logic_error("generated run overslept a period");
        }
        const auto cycles = static_cast<std::uint64_t>(late / period) + 1;
        for (std::size_t pass = 0; pass < max_passes; ++pass) {
          if (!drain(deadlines.at(timer), false)) break;
        }
        LiveDispatch firing{.source = static_cast<std::uint16_t>(timer),
                            .event_time = deadlines.at(timer),
                            .now = now,
                            .sequence = cycles};
        if (timer == 0 && echoes) {
          std::vector<Pending>& echo = topics.at(kEchoTopic);
          firing.sent = kEchoed + ++echoed;
          echo.push_back({now, now, echo.size(), firing.sent});
        }
        dispatch(firing);
        deadlines.at(timer) =
            deadlines.at(timer) + period * static_cast<std::int64_t>(cycles);
      }
      if (now >= origin + kShapedSpan) break;
      if (backlog) {
        backlog = drain(now, *backlog) ? backlog : std::nullopt;
        continue;
      }
      if (polled) {
        now = std::max(now, std::min({deadlines[0], deadlines[1], poll}) +
                                Duration{uniform(0, 300'000)});
        continue;
      }
      const std::optional<MonotonicTime> readable = prompt_readable();
      if (!readable || *readable > now) {
        const MonotonicTime deadline = std::min(deadlines[0], deadlines[1]);
        const MonotonicTime wake =
            readable ? std::min(deadline, *readable) : deadline;
        if (wake - now > 2us && uniform(0, 3) == 0) {
          now = now + Duration{uniform(1'000, (wake - now).count() - 1'000)};
          if (drain(now, true)) backlog = true;
          continue;
        }
        now = std::max(now, wake + Duration{uniform(0, 300'000)});
        if (generation.late && uniform(0, 7) == 0) {
          now = now + Duration{uniform(1'000'000, 2'500'000)};
        }
      }
      if (const auto ready = prompt_readable(); ready && *ready <= now) {
        if (drain(now, true)) backlog = true;
      }
    }
  };
  generate(kOrigin);
  if (generation.restart) generate(kOrigin + kRestartAfter);
  return logs;
}

void Mask(const std::vector<bool>& masked, std::vector<ShapedSeen>& live,
          std::vector<ShapedSeen>& replayed) {
  for (std::size_t k = 0; k < masked.size(); ++k) {
    if (masked[k] && k < live.size() && k < replayed.size()) {
      live[k].event_ns = 0;
      replayed[k].event_ns = 0;
    }
  }
}

// A firing: its timer and deadline.
using Firing = std::pair<std::uint16_t, std::int64_t>;

// The firings the replayed loop makes that `logs` did not record: for a
// restarted program, which replays as one run on its first run's grid
// (with no end clamped before an unfired deadline), every deadline after a
// run's last firing of a timer, up to the next run's first or, after the
// last run, to its exit. A late firing's next deadline is the one its
// cycles put it on.
std::multiset<Firing> UnrecordedFirings(const std::vector<ShapedLog>& logs) {
  std::multiset<Firing> unrecorded;
  for (std::uint16_t timer = 0; timer < kShapedTimers; ++timer) {
    const Duration period = kShapedPeriods.at(timer);
    std::optional<MonotonicTime> next;  // after the previous run's last
    for (const ShapedLog& log : logs) {
      bool first = true;
      for (const LiveDispatch& dispatch : log.run) {
        if (dispatch.published != MonotonicTime{} || dispatch.source != timer) {
          continue;
        }
        for (; first && next && *next < dispatch.event_time;
             next = *next + period) {
          unrecorded.emplace(timer, next->nanos());
        }
        first = false;
        const auto cycles = std::max<std::uint64_t>(dispatch.sequence, 1);
        next = dispatch.event_time + period * static_cast<std::int64_t>(cycles);
      }
    }
    const MonotonicTime exit = logs.back().run.back().now + 1us;
    for (; logs.size() > 1 && next && *next <= exit; next = *next + period) {
      unrecorded.emplace(timer, next->nanos());
    }
  }
  return unrecorded;
}

// Replays 100 generated runs of layout `layout` as `generation` says, every
// other one on a loop that takes `small_cap` messages of a watcher per
// drain, the rest 64. Each log is what its run saw (a restarted program
// starts again with no values); the replayed program runs once, so it also
// sees exactly the firings no log recorded (UnrecordedFirings), which are
// set apart before the rest is compared, and after a restart a watcher's
// value it has not been fed in the later run is not compared.
template <template <typename> class P>
void ExpectShapedRunsReplayAsRecorded(std::size_t layout, std::size_t small_cap,
                                      const Generation& generation = {}) {
  const std::string dir = TempDir("shaped");
  for (std::uint32_t seed = 1; seed <= 100; ++seed) {
    const std::size_t cap = seed % 2 == 0 ? 64 : small_cap;
    SCOPED_TRACE("seed " + std::to_string(seed) + ", cap " +
                 std::to_string(cap));
    const std::vector<ShapedLog> logs =
        GenerateShapedRun(kLayouts.at(layout), cap, seed, generation);
    std::vector<ShapedSeen> live;
    std::vector<bool> masked;
    std::set<Firing> recorded;
    std::size_t first_run = 0;
    for (std::size_t k = 0; k < logs.size(); ++k) {
      const std::string file =
          k == 0 ? "probe.tlog" : "probe.restart" + std::to_string(k) + ".tlog";
      WriteLiveLog<P>(dir, logs[k].run, file, logs[k].origin);
      const std::vector<ShapedSeen> seen = LiveOf<P>(dir, file);
      ASSERT_EQ(seen.size(), logs[k].run.size());
      live.insert(live.end(), seen.begin(), seen.end());
      masked.insert(masked.end(), logs[k].masked.begin(), logs[k].masked.end());
      for (const LiveDispatch& dispatch : logs[k].run) {
        if (dispatch.published == MonotonicTime{}) {
          recorded.emplace(dispatch.source, dispatch.event_time.nanos());
        }
      }
      if (k == 0) first_run = seen.size();
    }
    std::vector<ShapedSeen> replayed =
        ReplayedOf<P>(dir, cap, generation.delivery);
    std::multiset<Firing> unrecorded;
    std::erase_if(replayed, [&](const ShapedSeen& seen) {
      const Firing firing{seen.seen.source, seen.event_ns};
      if (seen.seen.source >= kShapedTimers || recorded.contains(firing)) {
        return false;
      }
      unrecorded.insert(firing);
      return true;
    });
    EXPECT_EQ(unrecorded, UnrecordedFirings(logs));
    std::array<bool, 3> fed{};
    for (std::size_t k = first_run; logs.size() > 1 && k < replayed.size();
         ++k) {
      ProbeSeen& seen = replayed[k].seen;
      if (seen.source >= kShapedTimers) {
        fed.at(seen.source - kShapedTimers) = true;
      }
      for (std::size_t w = 0; w < fed.size(); ++w) {
        if (!fed.at(w)) seen.values.at(w) = 0;
      }
    }
    Mask(masked, live, replayed);
    const auto differs = std::mismatch(live.begin(), live.end(),
                                       replayed.begin(), replayed.end());
    const auto first = std::distance(live.begin(), differs.first);
    std::ostringstream around;
    for (auto k = std::max<std::ptrdiff_t>(first - 6, 0); k < first + 6; ++k) {
      const auto at = static_cast<std::size_t>(k);
      around << "\n  " << k << " live ";
      if (at < live.size()) around << live[at];
      around << " | replayed ";
      if (at < replayed.size()) around << replayed[at];
    }
    ASSERT_EQ(replayed, live)
        << "first difference at dispatch " << first << ":" << around.str();
    // The next seed creates its logs rather than truncating these.
    std::filesystem::remove(dir + "/probe.tlog");
    std::filesystem::remove(dir + "/probe.restart1.tlog");
  }
  std::filesystem::remove_all(dir);
}

// Generated realtime-shaped runs replay as recorded: every dispatch in its
// recorded order, every watcher's value as its handler saw it, each
// firing's cycles, each receipt's sequence and dropped count, and each
// dispatch's event_time but where replay runs a drain before the deadline
// it ran after live. The runs hold drains that stop at the cap, a
// latest-value topic twice in one recorded drain, a topic watched twice
// (at caps 2, 3 and 64: its sequence watcher stops at the cap in drains in
// which its latest-value watcher takes a later message, and takes the rest
// in the drains the live loop made at once after), two timers due at one
// instant and backstop drains, and, under POLL, poll ticks' drains; a topic
// the program sends and watches, which replay does not feed but the
// program's own sends reach in the recorded drains; a restarted program,
// which replays as one run on its first run's timeline; and firings a
// period or more late, each made once, as recorded, with the deadlines it
// coalesced made by none.
// REQ-OPS-14
TEST(InputReplay, GeneratedRunsOfEveryDrainShapeReplayAsRecorded) {
  {
    SCOPED_TRACE("latest, prompt, quiet");
    ExpectShapedRunsReplayAsRecorded<ShapedProbe>(0, 2);
  }
  {
    SCOPED_TRACE("prompt, quiet, latest");
    ExpectShapedRunsReplayAsRecorded<LatestLast>(1, 2);
  }
  {
    SCOPED_TRACE("a topic watched twice, cap 2");
    ExpectShapedRunsReplayAsRecorded<WatchedTwice>(2, 2);
  }
  {
    SCOPED_TRACE("a topic watched twice, cap 3");
    ExpectShapedRunsReplayAsRecorded<WatchedTwice>(2, 3);
  }
  {
    SCOPED_TRACE("a topic watched twice after a quiet topic, cap 2");
    ExpectShapedRunsReplayAsRecorded<QuietFirst>(3, 2);
  }
  {
    SCOPED_TRACE("latest, sequence, quiet, under POLL");
    ExpectShapedRunsReplayAsRecorded<ShapedProbe>(0, 2,
                                                  {.delivery = Delivery::POLL});
  }
  {
    SCOPED_TRACE("sequence, quiet, latest, under POLL");
    ExpectShapedRunsReplayAsRecorded<LatestLast>(1, 2,
                                                 {.delivery = Delivery::POLL});
  }
  {
    SCOPED_TRACE("a topic the program sends and watches");
    ExpectShapedRunsReplayAsRecorded<Echoing>(4, 2);
  }
  {
    SCOPED_TRACE("a restarted program");
    ExpectShapedRunsReplayAsRecorded<ShapedProbe>(0, 2, {.restart = true});
  }
  {
    SCOPED_TRACE("a restarted program, under POLL");
    ExpectShapedRunsReplayAsRecorded<LatestLast>(
        1, 2, {.delivery = Delivery::POLL, .restart = true});
  }
  {
    SCOPED_TRACE("late firings");
    ExpectShapedRunsReplayAsRecorded<ShapedProbe>(0, 2, {.late = true});
  }
  {
    SCOPED_TRACE("a topic watched twice, restarted, with late firings");
    ExpectShapedRunsReplayAsRecorded<WatchedTwice>(
        2, 3, {.restart = true, .late = true});
  }
  {
    SCOPED_TRACE("a topic watched twice before a second prompt watcher, cap 2");
    ExpectShapedRunsReplayAsRecorded<TwoPrompts>(5, 2);
  }
}

// REQ-OPS-14: UniformInt produces the exact same sequence across libstdc++
// and libc++ for fixed seeds, keeping generated shaped runs host-independent.
TEST(InputReplay, PortableUniformDrawsMatchFixedSeeds) {
  auto draw_six = [](std::uint32_t seed) {
    std::mt19937 rng{seed};
    std::array<std::int64_t, 6> out{};
    for (std::int64_t& value : out) {
      value = UniformInt(rng, 5, 40);
    }
    return out;
  };
  EXPECT_EQ(draw_six(1), (std::array<std::int64_t, 6>{18, 28, 5, 37, 12, 6}));
  EXPECT_EQ(draw_six(33), (std::array<std::int64_t, 6>{5, 12, 37, 15, 11, 22}));
}

// A timer pass whose first drain stops at the cap on a quiet topic (cap 2)
// and whose second finds a newer message of a topic watched twice, by a
// latest-value watcher and then a callback: the latest-value watcher took
// one message in each drain, and the callback each after it. The second
// watcher's receipts mark where the first drain ended, so replay does not
// merge the two and the latest-value watcher sees both values.
// REQ-OPS-14
TEST(InputReplay, ATopicWatchedTwiceKeepsTheDrainsOfOneTimerPassApart) {
  const std::string dir = TempDir("watched_twice_passes");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  const std::vector<LiveDispatch> run = {
      {0, at(1ms), at(1005us)},
      {2, at(2ms), at(2001us), at(1500us), 0, 10},
      {2, at(2ms), at(2002us), at(1510us), 1, 11},
      {3, at(2ms), at(2003us), at(1600us), 0, 1},
      {4, at(2ms), at(2004us), at(1600us), 0, 1},
      {3, at(2ms), at(2005us), at(2004us), 1, 2},
      {4, at(2ms), at(2006us), at(2004us), 1, 2},
      {0, at(2ms), at(2007us)},
      {1, at(2ms), at(2008us)}};
  WriteLiveLog<QuietFirst>(dir, run);
  const std::vector<ShapedSeen> live = LiveOf<QuietFirst>(dir);
  ASSERT_EQ(live.size(), run.size());
  EXPECT_EQ(ReplayedOf<QuietFirst>(dir, 2), live);
  std::filesystem::remove_all(dir);
}

// A topic watched twice, by a latest-value watcher (source 2) and a prompt
// callback (3), on a cap of 2: in one drain the latest-value watcher takes
// the fifth message, skipping four, before the callback takes the first
// two; the callback takes the rest two at a time in the drains after. Rows:
// a wake, followed at once by a drain in which the latest-value watcher
// takes a sixth message published meanwhile, and the callback stops at the
// cap again, the drain after it taking the rest; a wake whose next drain,
// begun at 1404 us, takes the callback's third and fourth and then a quiet
// topic's message (source 4), stamped with that drain's time, before the
// drain after it takes the callback's fifth (the callback's receipts carry
// their publication times, so only when each was dispatched tells which
// drain took it); and one timer pass of three drains. Replayed, each
// watcher sees the values, sequences and dropped counts it saw live, in the
// live order of the handlers.
// REQ-OPS-14
TEST(InputReplay, EachWatcherOfATopicWatchedTwiceTakesWhatItTookLive) {
  const std::string dir = TempDir("watched_twice_capped");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const std::vector<Row> rows = {
      {"a wake and the drains it made at once",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {2, at(1405us), at(1405us), at(1403us), 5, 6},
        {3, at(1200us), at(1406us), at(1200us), 2, 3},
        {3, at(1300us), at(1407us), at(1300us), 3, 4},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {3, at(1403us), at(1411us), at(1403us), 5, 6},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"a wake whose next drain also takes a quiet topic's message",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1404us), at(1407us), at(1390us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"a timer pass",
       {{0, at(1ms), at(1005us)},
        {2, at(2ms), at(2001us), at(1340us), 4, 5, 0, 4},
        {3, at(2ms), at(2002us), at(1100us), 0, 1},
        {3, at(2ms), at(2003us), at(1150us), 1, 2},
        {3, at(2ms), at(2004us), at(1200us), 2, 3},
        {3, at(2ms), at(2005us), at(1300us), 3, 4},
        {3, at(2ms), at(2006us), at(1340us), 4, 5},
        {0, at(2ms), at(2008us)},
        {1, at(2ms), at(2009us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<WatchedTwice>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<WatchedTwice>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    ASSERT_EQ(live.at(1).seen.value, 5);
    ASSERT_EQ(live.at(1).dropped, 4U);
    EXPECT_EQ(ReplayedOf<WatchedTwice>(dir, 2), live);
  }
  // A second prompt watcher (source 4) taking a message published after the
  // first drain's time (before or during the follow-up capped drain) must still
  // run before source 3's fifth message in the third drain.
  const std::vector<Row> two_prompt_rows = {
      {"a wake whose next drain takes a second prompt message published before "
       "that drain began",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1404us), at(1407us), at(1404us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"a wake whose next drain takes a second prompt message published during "
       "that drain after its first dispatch",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1406us), at(1407us), at(1406us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
  };
  for (const Row& row : two_prompt_rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<TwoPrompts>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<TwoPrompts>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    ASSERT_EQ(live.at(1).dropped, 4U);
    EXPECT_EQ(ReplayedOf<TwoPrompts>(dir, 2), live);
  }
  {
    // A multi-node session also carries logs of topics the replayed program
    // does not watch (drain == 0, unsubscribed). Messages logged there between
    // (or at) the folded drains' instants must neither abort folding nor wake
    // the capped backlog early.
    SCOPED_TRACE("multi-node session with unsubscribed topic between drains");
    WriteLiveLog<TwoPrompts>(dir, two_prompt_rows.front().run);
    {
      log::LogWriter other{dir + "/other.tlog", "other", ReadBackLogOptions()};
      other.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
      const std::array<Duration, 2> times = {1402us, 1404us};
      for (std::size_t idx = 0; idx < times.size(); ++idx) {
        const Context tick{.kind = EventKind::TIMER,
                           .source_id = 1,
                           .dispatch_index = idx + 1,
                           .event_time = at(times[idx]),
                           .now = at(times[idx]),
                           .sequence = 1};
        other.dispatch(tick, {});
        const EventsTest::SensorMessage reading{static_cast<int>(idx) + 1, 1.0F,
                                                1.0F};
        other.send(tick, 0, std::as_bytes(std::span{&reading, 1}), 0, idx);
      }
      other.finish(Context{.kind = EventKind::EXIT,
                           .dispatch_index = 3,
                           .event_time = at(2010us),
                           .now = at(2010us)});
      other.flush();
    }
    const std::vector<ShapedSeen> live = LiveOf<TwoPrompts>(dir);
    ASSERT_EQ(live.size(), two_prompt_rows.front().run.size());
    EXPECT_EQ(ReplayedOf<TwoPrompts>(dir, 2), live);
  }
  std::filesystem::remove_all(dir);
}

// A recorded firing the replayed program's timer is not due for (the
// program now arms it on another phase) cannot be made where it was
// recorded; the report counts it, and only it, and names it.
// REQ-OPS-14
TEST(InputReplay, CountsTheRecordedFiringsItCouldNotMake) {
  const std::string dir = TempDir("unmade_firing");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteProbeLog(dir, {{0, at(1ms), at(1005us)},
                      {0, at(2ms), at(2005us)},
                      {0, at(2500us), at(2505us)},
                      {2, at(2600us), at(2600us), at(2600us), 0, 1}});
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .delivery = Delivery::ON_PUBLISH,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  Probe<SimulatedEventLoop<>> probe{loop};
  for (const std::uint16_t id : probe.prompts()) loop.set_prompt(id);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_EQ(report.unmade_firings, 1U);
  ASSERT_TRUE(report.first_unmade_firing.has_value());
  EXPECT_EQ(report.first_unmade_firing->timer, 0U);
  EXPECT_EQ(report.first_unmade_firing->deadline, at(2500us));
  std::filesystem::remove_all(dir);
}

// A live drain whose every message goes out with an earlier one (a timer
// pass's second drain, in which a topic watched twice reaches its callback
// with the message its latest-value watcher took in the first) does not
// hold back the firings recorded after it: each is still made, or counted
// when it cannot be, here an off-phase firing at 2.5 ms after the last
// drain. Such a drain feeds nothing: it runs in its place, its callback
// taking what went out before. Skipped, the firings after it would be left
// to the loop's clock, which makes the same dispatches but cannot tell a
// firing it did not make.
// REQ-OPS-14
TEST(InputReplay, AFiringAfterADrainThatFeedsNothingIsStillJudged) {
  const std::string dir = TempDir("empty_drain");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<WatchedTwice>(dir, {{0, at(1ms), at(1005us)},
                                   {2, at(2ms), at(2001us), at(1700us), 2, 3},
                                   {3, at(2ms), at(2002us), at(1500us), 0, 1},
                                   {3, at(2ms), at(2003us), at(1600us), 1, 2},
                                   {4, at(2ms), at(2004us), at(1550us), 0, 10},
                                   {3, at(2ms), at(2005us), at(1700us), 2, 3},
                                   {0, at(2ms), at(2006us)},
                                   {1, at(2ms), at(2007us)},
                                   {0, at(2500us), at(2505us)}});
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .max_messages_per_tick = 2,
                                             .delivery = Delivery::ON_PUBLISH,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  WatchedTwice<SimulatedEventLoop<>> program{loop};
  for (const std::uint16_t id : program.prompts()) loop.set_prompt(id);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_EQ(report.unmade_firings, 1U);
  ASSERT_TRUE(report.first_unmade_firing.has_value());
  EXPECT_EQ(report.first_unmade_firing->deadline, at(2500us));
  std::filesystem::remove_all(dir);
}

// A firing the live loop made a period or more late coalesced the
// deadlines it missed: it ran once, counting them in its cycles, and its
// timer's next deadline stayed on its phase that many periods on. Replay
// makes it once, at its deadline, with its cycles, and the timer's
// following firings where they were recorded, so the program sees exactly
// what it saw live (each firing's deadline and cycles included) and every
// recorded firing is made. A 1 ms tick (source 0) and a 2 ms one (1), both
// first due at 1 ms and 2 ms. Rows: the tick late by over a period while
// the 2 ms timer due with it is not; the tick late by over two periods; a
// stall of a second, which makes both late (1001 and 500 cycles); and the
// tick's timer pass draining messages published during the stall, then the
// 2 ms timer's pass draining one more, before a woken drain of a prompt
// message published between the coalesced deadlines: every drain replays
// in its recorded place relative to the one firing.
// REQ-OPS-14
TEST(InputReplay, ALateFiringReplaysOnceWithItsCyclesOnItsPhase) {
  const std::string dir = TempDir("late_firing");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const MonotonicTime none{};
  const std::vector<Row> rows = {
      {"cycles 2, the other timer on time",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(3200us), none, 2},
        {1, at(2ms), at(3205us)},
        {0, at(4ms), at(4005us)},
        {1, at(4ms), at(4010us)},
        {0, at(5ms), at(5005us)}}},
      {"cycles 3",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {0, at(3ms), at(5200us), none, 3},
        {1, at(4ms), at(5205us)},
        {0, at(6ms), at(6005us)},
        {1, at(6ms), at(6010us)},
        {0, at(7ms), at(7005us)}}},
      {"a stall of a second",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {0, at(3ms), at(1003200us), none, 1001},
        {1, at(4ms), at(1003205us), none, 500},
        {0, at(1004ms), at(1004005us)},
        {1, at(1004ms), at(1004010us)},
        {0, at(1005ms), at(1005005us)}}},
      {"drains between the coalesced deadlines",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {2, at(3ms), at(5201us), at(4200us), 0, 2},
        {4, at(3ms), at(5202us), at(3500us), 0, 1},
        {0, at(3ms), at(5203us), none, 3},
        {4, at(4ms), at(5204us), at(4800us), 1, 3},
        {1, at(4ms), at(5205us)},
        {3, at(4500us), at(5300us), at(4500us), 0, 4},
        {0, at(6ms), at(6005us)},
        {1, at(6ms), at(6010us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<ShapedProbe>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<ShapedProbe>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    InputReplayReport report;
    EXPECT_EQ(ReplayedOf<ShapedProbe>(dir, 64, Delivery::ON_PUBLISH, &report),
              live);
    EXPECT_EQ(report.unmade_firings, 0U);
  }
  std::filesystem::remove_all(dir);
}

// A restarted program replays as one run on its first run's phase, so the
// deadlines between its runs fire on replay (3 ms and 4 ms, here, before
// the second run's first firing at 5 ms); a late firing in its later run
// (the 1 ms tick due at 6 ms, run at 8.2 ms: 3 cycles; the 2 ms one due
// with it: 2) is made once, with its cycles, and its timers' following
// firings where that run recorded them.
// REQ-OPS-14
TEST(InputReplay, ALateFiringInARestartedRunReplaysOnceOnItsPhase) {
  const std::string dir = TempDir("late_restart");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  const MonotonicTime none{};
  WriteLiveLog<ShapedProbe>(dir, {{0, at(1ms), at(1005us)},
                                  {0, at(2ms), at(2005us)},
                                  {1, at(2ms), at(2010us)}});
  WriteLiveLog<ShapedProbe>(dir,
                            {{0, at(5ms), at(5005us)},
                             {0, at(6ms), at(8200us), none, 3},
                             {1, at(6ms), at(8205us), none, 2},
                             {0, at(9ms), at(9005us)},
                             {0, at(10ms), at(10005us)},
                             {1, at(10ms), at(10010us)}},
                            "probe.restart1.tlog", at(4ms));
  std::vector<ShapedSeen> expected = LiveOf<ShapedProbe>(dir);
  ASSERT_EQ(expected.size(), 3U);
  const auto on_time = [](std::uint16_t timer, MonotonicTime deadline) {
    return ShapedSeen{{timer, deadline.nanos(), {}}, deadline.nanos(), 1};
  };
  expected.push_back(on_time(0, at(3ms)));
  expected.push_back(on_time(0, at(4ms)));
  expected.push_back(on_time(1, at(4ms)));
  const std::vector<ShapedSeen> restarted =
      LiveOf<ShapedProbe>(dir, "probe.restart1.tlog");
  ASSERT_EQ(restarted.size(), 6U);
  expected.insert(expected.end(), restarted.begin(), restarted.end());

  InputReplayReport report;
  EXPECT_EQ(ReplayedOf<ShapedProbe>(dir, 64, Delivery::ON_PUBLISH, &report),
            expected);
  EXPECT_EQ(report.unmade_firings, 0U);
  std::filesystem::remove_all(dir);
}

// A program that sends a topic and watches it: a 1 ms tick (source 0) that
// sends 100 plus its count on /probe/echo (source 1), a quiet callback on
// that topic (2) and one on /probe/quiet (3). It records each dispatch's
// source, what it delivered (a message's sensor_id, a firing's count) and
// its event_time.
template <typename L>
class Echo {
 public:
  explicit Echo(L& loop)
      : tick_{make_timer<&Echo::on_tick>(loop, "tick", this)},
        echo_{make_sender<EventsTest::SensorMessage>(loop, kProbeEcho)} {
    watch<EventsTest::SensorMessage, &Echo::on_message>(loop, kProbeEcho, this);
    watch<EventsTest::SensorMessage, &Echo::on_message>(loop, kProbeQuiet,
                                                        this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }

  std::vector<std::tuple<std::uint16_t, int, std::int64_t>> seen;

 private:
  static constexpr std::string_view kProbeEcho = "/probe/echo";

  void on_tick(const Context& context) {
    ++ticks_;
    seen.emplace_back(context.source_id, ticks_, context.event_time.nanos());
    echo_.send(EventsTest::SensorMessage{100 + ticks_, 0.0F, 0.0F});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.source_id, message.sensor_id(),
                      context.event_time.nanos());
  }

  Timer<L> tick_;
  Sender<L, EventsTest::SensorMessage> echo_;
  int ticks_{0};
};

// A topic the program both sends and watches is its own output, not fed
// from the log: its watcher sees what the replayed program sends (here 101,
// where the log recorded 555, as an earlier version of it sent), in the
// first drain after the send, in registration order with the recorded
// inputs of that drain; recorded inputs arrive as recorded.
// REQ-OPS-14
TEST(InputReplay, ATopicTheProgramSendsAndWatchesCarriesWhatItSendsNow) {
  const std::string dir = TempDir("echo");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<Echo>(dir, {{0, at(1ms), at(1005us)},
                           {2, at(2ms), at(2001us), at(1005us), 0, 555},
                           {3, at(2ms), at(2002us), at(1500us), 0, 7},
                           {0, at(2ms), at(2003us)}});
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .delivery = Delivery::ON_PUBLISH,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  Echo<SimulatedEventLoop<>> program{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_EQ(report.fed.size(), 1U);  // /probe/quiet alone
  const std::vector<std::tuple<std::uint16_t, int, std::int64_t>> expected = {
      {0, 1, at(1ms).nanos()},
      {2, 101, at(2ms).nanos()},
      {3, 7, at(2ms).nanos()},
      {0, 2, at(2ms).nanos()}};
  EXPECT_EQ(program.seen, expected);
  std::filesystem::remove_all(dir);
}

// A restarted program's runs each read a topic from the writer's next
// publication, so within a launcher session (which keeps a topic's segment,
// and so its sequence, for the whole session) a later run receives only
// later sequences than an earlier run. A later run's receipt with a lower
// sequence than an earlier run received means the topic's sequence
// restarted between them (a segment re-created outside a launcher session):
// replay cannot place the message by sequence, which would feed it in the
// earlier run, before the message it took there, and refuses the session,
// naming the later run's log, the topic and the sequence.
// REQ-OPS-14
TEST(InputReplay, ASequenceThatRestartedBetweenRunsIsRefused) {
  const std::string dir = TempDir("sequence_across_runs");
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteProbeLog(dir, {{0, at(1ms), at(1005us)},
                      {3, at(2ms), at(2001us), at(1500us), 5, 50},
                      {0, at(2ms), at(2002us)}});
  WriteProbeLog(dir,
                {{0, at(11ms), at(11005us)},
                 {3, at(12ms), at(12001us), at(11500us), 2, 20},
                 {0, at(12ms), at(12002us)}},
                "probe.restart1.tlog", at(10ms));
  try {
    const RecordedSession session{dir, "probe"};
    SimulationEnvironment environment;
    SimulatedEventLoop<> loop{
        environment,
        SimulatedEventLoop<>::Options{.delivery = Delivery::ON_PUBLISH,
                                      .start = session.loop_start(),
                                      .run_start = session.run_start()}};
    Probe<SimulatedEventLoop<>> probe{loop};
    for (const std::uint16_t id : probe.prompts()) loop.set_prompt(id);
    ReplayInputs(loop, environment, session);
    std::ostringstream seen;
    for (const ProbeSeen& dispatch : probe.seen) seen << dispatch << " ";
    ADD_FAILURE() << "replayed: " << seen.str();
  } catch (const ReplayError& e) {
    const std::string what = e.what();
    EXPECT_NE(what.find(dir + "/probe.restart1.tlog"), std::string::npos)
        << what;
    EXPECT_NE(what.find(kProbeQuiet), std::string::npos) << what;
    EXPECT_NE(what.find("sequence 2"), std::string::npos) << what;
  }
  std::filesystem::remove_all(dir);
}

// A node's Subscription: a latest-value watcher of the sensor, drained
// before a 5 ms tick, noting what each receipt's context says: its
// transport sequence, the messages it skipped (dropped) and the reading.
template <typename L>
class LatestReader {
 public:
  explicit LatestReader(L& loop)
      : tick_{make_timer<&LatestReader::on_tick>(loop, "tick", this)} {
    loop.register_watcher(kTopics.sensor, sizeof(EventsTest::SensorMessage),
                          alignof(EventsTest::SensorMessage),
                          schema::Of<EventsTest::SensorMessage>(),
                          make_message_thunk<EventsTest::SensorMessage,
                                             &LatestReader::on_message>(this),
                          /*latest_only=*/true);
    tick_.setup_periodic(loop.monotonic_now() + 5ms, 5ms);
  }

  std::vector<std::tuple<std::uint64_t, std::uint64_t, int>> seen;

 private:
  void on_tick(const Context&) {}
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.sequence, context.dropped, message.sensor_id());
  }

  Timer<L> tick_;
};

// A latest-value watcher takes the newest message at each drain and counts
// the ones it skipped as dropped; its receipts carry the writer's transport
// sequences. Recorded live (a reader that attached after the writer's
// third reading, draining a 2 ms writer every 5 ms, so that it skips one or
// two readings at every drain, its first included, then restarted after
// the writer published on for 7 ms) and replayed, the program the session
// ran sees the same sequence, dropped count and reading at every receipt,
// in its restarted run too.
// REQ-OPS-14
TEST(InputReplay, ALatestValueWatcherIsFedTheDropsAndSequencesItSawLive) {
  const std::string dir = TempDir("latest_drops");
  constexpr MonotonicTime kAttach = kOrigin + 7ms;
  constexpr MonotonicTime kStop = kOrigin + 30ms;
  constexpr MonotonicTime kRestart = kOrigin + 37ms;
  std::vector<std::tuple<std::uint64_t, std::uint64_t, int>> live;
  {
    SimulationEnvironment environment;
    Loop producer_loop{environment,
                       log::LogWriter{dir + "/producer.tlog", "producer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Producer producer{producer_loop};
    producer_loop.run_until(kAttach);
    std::optional<Loop> reader_loop;
    std::optional<LatestReader<Loop>> reader;
    const auto start = [&](const std::string& file, MonotonicTime origin) {
      reader_loop.emplace(
          environment,
          log::LogWriter{dir + "/" + file, "reader", ReadBackLogOptions()},
          Loop::Options{.delivery = Delivery::BEFORE_TIMERS, .start = origin});
      reader.emplace(*reader_loop);
    };
    start("reader.tlog", kAttach);
    for (int ms = 8; ms <= kSessionMs; ++ms) {
      const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
      if (now == kRestart) start("reader.restart1.tlog", kRestart);
      producer_loop.run_until(now);
      if (reader_loop) reader_loop->run_until(now);
      if (now == kStop) {
        reader_loop->finish();
        live.insert(live.end(), reader->seen.begin(), reader->seen.end());
        reader.reset();
        reader_loop.reset();
      }
    }
    producer_loop.finish();
    reader_loop->finish();
    live.insert(live.end(), reader->seen.begin(), reader->seen.end());
  }
  // Readings 1 to 3 (sequences 0 to 2) were published before it attached;
  // its first drain, at 12 ms, takes the sixth and skips the two before.
  // Restarted at 37 ms, after the eighteenth, it takes the twenty-first at
  // 42 ms and skips the two before.
  using Receipt = std::tuple<std::uint64_t, std::uint64_t, int>;
  ASSERT_EQ(live.size(), 8U);
  EXPECT_EQ(live.front(), Receipt(5, 2, 6));
  EXPECT_EQ(live.at(4), Receipt(20, 2, 21));

  const RecordedSession session{dir, "reader"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment,
      SimulatedEventLoop<>::Options{.delivery = Delivery::BEFORE_TIMERS,
                                    .start = session.loop_start(),
                                    .run_start = session.run_start()}};
  LatestReader<SimulatedEventLoop<>> reader{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  EXPECT_EQ(reader.seen, live);
  std::filesystem::remove_all(dir);
}

}  // namespace
}  // namespace talos::event
