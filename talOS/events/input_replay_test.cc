// Input replay (input_replay.h): a program that was not in a recorded
// session, driven from the topics the session logged, computes what it would
// have computed had it been there -- and computes it the same way every time.

#include "talOS/events/input_replay.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay_test_support.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/session_manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using input_replay_test::FinishLog;
using input_replay_test::kDrain;
using input_replay_test::kLateRun;
using input_replay_test::kOrigin;
using input_replay_test::kSessionMs;
using input_replay_test::kTopics;
using input_replay_test::Loop;
using input_replay_test::ManifestOf;
using input_replay_test::Producer;
using input_replay_test::ReadBackLogOptions;
using input_replay_test::Receipts;
using input_replay_test::RecordOffsets;
using input_replay_test::RecordSession;
using input_replay_test::ReplayConsumer;
using input_replay_test::Replayed;
using input_replay_test::ReplaySlowTicker;
using input_replay_test::ReplayTicker;
using input_replay_test::RotateAt;
using input_replay_test::Sends;
using input_replay_test::SensorWatcher;
using input_replay_test::SensorWriter;
using input_replay_test::Sent;
using input_replay_test::SessionDirs;
using input_replay_test::SlowTicker;
using input_replay_test::Ticker;
using input_replay_test::TimerFirings;
using input_replay_test::WriterLog;
using input_replay_test::WriteSensorReceipt;
using input_replay_test::WriteTickAndSend;
using ::talos::testing::ThrowsContaining;

TEST(InputReplay, ANewConsumerComputesWhatItWouldHaveLiveAndDeterministically) {
  SessionDirs s;
  const std::vector<float> live = RecordSession(s.dir, s.out + "/live.tlog");

  const RecordedSession session{s.dir};
  EXPECT_EQ(session.log_paths().size(), 2u);
  EXPECT_EQ(session.start(), kOrigin);
  EXPECT_EQ(session.end(), kOrigin + std::chrono::milliseconds{kSessionMs});
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  const RecordedTopic* setpoint = session.find(kTopics.setpoint);
  ASSERT_NE(sensor, nullptr);
  ASSERT_NE(setpoint, nullptr);
  EXPECT_EQ(sensor->recorded_by, "producer");
  EXPECT_EQ(sensor->message_count, static_cast<std::size_t>(kSessionMs / 2));
  EXPECT_EQ(setpoint->recorded_by, "observer");
  EXPECT_EQ(setpoint->message_count, 6u);
  EXPECT_EQ(session.find(kTopics.command), nullptr);

  const Replayed first = ReplayConsumer(session, s.out + "/first.tlog");
  const Replayed second = ReplayConsumer(session, s.out + "/second.tlog");

  ASSERT_EQ(first.report.fed.size(), 2u);
  EXPECT_EQ(first.report.fed[0].topic, kTopics.sensor);
  EXPECT_EQ(first.report.fed[0].messages, sensor->message_count);
  EXPECT_EQ(first.report.fed[1].topic, kTopics.setpoint);
  EXPECT_EQ(first.report.fed[1].messages, setpoint->message_count);
  EXPECT_TRUE(first.report.unrecorded.empty());

  ASSERT_EQ(first.efforts.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_NE(first.efforts.front(), first.efforts.back());
  EXPECT_EQ(first.efforts, live);
  EXPECT_EQ(Sends(s.out + "/first.tlog"), Sends(s.out + "/live.tlog"));
  EXPECT_EQ(second.efforts, first.efforts);
  const std::vector<Sent> sends = Sends(s.out + "/first.tlog");
  EXPECT_EQ(sends.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_EQ(Sends(s.out + "/second.tlog"), sends);
}

struct MessageTimes {
  std::vector<Context> contexts;
  void receive(const Context& context, const EventsTest::SensorMessage&) {
    contexts.push_back(context);
  }
};

TEST(InputReplay, ReaderOnlyLogFeedsAtPublicationRatherThanDelayedReceipt) {
  SessionDirs s;
  {
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.dir + "/reader.tlog", "reader", ReadBackLogOptions()},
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
  const RecordedSession session{s.dir};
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
}

class InitialSender {
 public:
  InitialSender(Loop& loop, int value)
      : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)} {
    sensor_.send(EventsTest::SensorMessage{value, 1.0F, 1.0F});
  }

 private:
  Sender<Loop, EventsTest::SensorMessage> sensor_;
};

// REQ-OPS-14
TEST(InputReplay, FeedsAConstructorSendAtItsRunsOrigin) {
  SessionDirs s;
  const MonotonicTime restart = kOrigin + 50ms;
  {
    SimulationEnvironment environment;
    for (const auto& [name, start, value] :
         {std::tuple{"/writer.tlog", kOrigin, 1},
          std::tuple{"/writer_restarted.tlog", restart, 2}}) {
      Loop loop{environment,
                log::LogWriter{s.dir + name, "writer", ReadBackLogOptions()},
                Loop::Options{.start = start}};
      const InitialSender sender{loop, value};
      loop.run_until(start + 10ms);
      loop.finish();
      ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    }
  }
  const RecordedSession session{s.dir};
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
}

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
  SessionDirs s;
  RecordSession(s.dir, s.out + "/live.tlog");
  const RecordedSession session{s.dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/misreader.tlog", "misreader",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Misreader misreader{loop};
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayInputs(loop, environment, session); },
      {talos::schema::Of<EventsTest::SensorMessage>().name,
       talos::schema::Of<EventsTest::OtherSensorMessage>().name}));
  EXPECT_EQ(loop.dispatch_count(), 0u);
}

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
  SessionDirs s;
  RecordSession(s.dir, s.out + "/live.tlog");
  const RecordedSession session{s.dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/wanderer.tlog", "wanderer",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Wanderer wanderer{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  ASSERT_EQ(report.unrecorded.size(), 1u);
  EXPECT_EQ(report.unrecorded[0], "/elsewhere/sensor");
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(wanderer.readings, kSessionMs / 2);
}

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

// REQ-OPS-14
TEST(InputReplay, LateExitAndOffsetZeroExitOnlyDoNotFabricateTimerFirings) {
  {
    SCOPED_TRACE("late EXIT after a timer that fired");
    SessionDirs s;
    const std::string path = s.dir + "/ticker.tlog";
    {
      log::LogWriter writer{path, "ticker", ReadBackLogOptions()};
      writer.start(ManifestOf<Ticker>(s.dir + "/unused.tlog"), kOrigin);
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
      FinishLog(writer, 11, kOrigin + kLateRun + 11ms + 500us);
    }
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_EQ(live.size(), 10u);
    const InputReplayReport report =
        ReplayTicker(RecordedSession{s.dir, "ticker"}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
  }
  {
    SCOPED_TRACE("late EXIT after no timer fired, with a message dispatch");
    SessionDirs s;
    const std::string path = s.dir + "/slow.tlog";
    {
      log::LogWriter writer{path, "slow", ReadBackLogOptions()};
      writer.start(ManifestOf<SlowTicker>(s.dir + "/unused.tlog"), kOrigin);
      WriteSensorReceipt(writer, 1, kOrigin + 10ms, kOrigin + 10ms, 0, 1,
                         kOrigin + 10ms, /*source_id=*/1);
      FinishLog(writer, 2, kOrigin + 31ms);
    }
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(s.out + "/slow.tlog"), Receipts(path));
  }
  {
    SCOPED_TRACE("offset-0 timer whose only dispatch record is its EXIT");
    SessionDirs s;
    WriterLog(s.dir);
    const std::string path = s.dir + "/immediate.tlog";
    {
      log::LogWriter writer{path, "immediate", ReadBackLogOptions()};
      writer.start(ManifestOf<ImmediateTicker>(s.dir + "/unused.tlog"),
                   kOrigin);
      FinishLog(writer, 1, kOrigin + kLateRun);
    }
    for (const bool watch_sensor : {false, true}) {
      SCOPED_TRACE(watch_sensor ? "watching another log's topic"
                                : "no watched topics");
      const RecordedSession session{s.dir, "immediate"};
      SimulationEnvironment environment;
      Loop loop{environment,
                log::LogWriter{s.out + "/immediate.tlog", "immediate",
                               ReadBackLogOptions()},
                Loop::Options{.delivery = Delivery::ON_PUBLISH,
                              .start = session.loop_start(),
                              .run_start = session.run_start()}};
      const ImmediateTicker ticker{loop, watch_sensor};
      const InputReplayReport report = ReplayInputs(loop, environment, session);
      EXPECT_FALSE(report.stopped_at_gap.has_value());
      EXPECT_EQ(ticker.ticks, 0);
      EXPECT_EQ(ticker.readings, 0);
      EXPECT_EQ(loop.dispatch_count(), 1u);
      EXPECT_EQ(TimerFirings(s.out + "/immediate.tlog"),
                std::vector<std::int64_t>{});
    }
  }
}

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

// REQ-OPS-14
TEST(InputReplay, OwnLogGapBeforeExitDoesNotClampAwayRealFirings) {
  SessionDirs s;
  const std::string path = s.dir + "/ticker.tlog";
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
  const std::string gapped = path + ".gap";
  log::CopyWithGap(path, gapped, 5, RecordOffsets(path).size());
  std::filesystem::rename(gapped, path);
  ASSERT_EQ(TimerFirings(path).size(), 5u);

  const RecordedSession session{s.dir, "ticker"};
  EXPECT_EQ(session.loop_end(), exit_at);
  const InputReplayReport report = ReplayTicker(session, s.out);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
}

// REQ-OPS-14
TEST(InputReplay, ArmAndDisarmTimerTrackingBeforeLateExit) {
  {
    SCOPED_TRACE("DISARM_TIMER clears the timer so later inputs are not cut");
    SessionDirs s;
    const MonotonicTime exit_at = kOrigin + 20ms;
    {
      SimulationEnvironment environment;
      Loop producer_loop{environment,
                         log::LogWriter{s.dir + "/producer.tlog", "producer",
                                        ReadBackLogOptions()},
                         Loop::Options{.start = kOrigin}};
      Loop ticker_loop{environment,
                       log::LogWriter{s.dir + "/ticker.tlog", "ticker",
                                      ReadBackLogOptions()},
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
    const RecordedSession session{s.dir, "ticker"};
    EXPECT_EQ(session.loop_end(), exit_at);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    DisarmingTicker ticker{loop, /*watch_sensor=*/true};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(ticker.ticks, 1);
    EXPECT_EQ(ticker.readings, 10);
  }
  {
    SCOPED_TRACE("ARM_TIMER clamps a late EXIT before the armed one-shot");
    SessionDirs s;
    const std::string path = s.dir + "/armer.tlog";
    {
      log::LogWriter writer{path, "armer", ReadBackLogOptions()};
      writer.start(ManifestOf<ArmingTicker>(s.dir + "/unused.tlog"), kOrigin);
      const MonotonicTime first_at = kOrigin + 5ms;
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 0,
                              .dispatch_index = 1,
                              .event_time = first_at,
                              .now = first_at,
                              .sequence = 1},
                      {});
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = kOrigin + 10ms,
                              .now = first_at,
                              .sequence = 0},
                      {});
      FinishLog(writer, 2, kOrigin + 12ms);
    }
    const RecordedSession session{s.dir, "armer"};
    EXPECT_EQ(session.loop_end(), kOrigin + 10ms - 1ns);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/armer.tlog", "armer", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    ArmingTicker armer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(armer.first_ticks, 1);
    EXPECT_EQ(armer.second_ticks, 0);
    EXPECT_EQ(TimerFirings(s.out + "/armer.tlog"),
              (std::vector<std::int64_t>{(kOrigin + 5ms).nanos()}));
  }
  {
    SCOPED_TRACE("extreme crafted offset and deadline saturate cleanly");
    SessionDirs s;
    const std::string path = s.dir + "/crafted.tlog";
    {
      Manifest manifest{
          Registration{.id = 0,
                       .kind = SourceKind::TIMER,
                       .name = "huge_offset",
                       .period_ns = 0,
                       .offset_ns = std::numeric_limits<std::int64_t>::max(),
                       .armed = true},
          Registration{.id = 1,
                       .kind = SourceKind::TIMER,
                       .name = "min_deadline",
                       .period_ns = 0,
                       .offset_ns = 0,
                       .armed = false}};
      log::LogWriter writer{path, "crafted", ReadBackLogOptions()};
      writer.start(manifest, kOrigin);
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = MonotonicTime::min(),
                              .now = kOrigin + 1ms,
                              .sequence = 0},
                      {});
      FinishLog(writer, 2, kOrigin + 2ms);
    }
    const RecordedSession session{s.dir, "crafted"};
    EXPECT_EQ(session.loop_end(), MonotonicTime::min());
  }
}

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

// REQ-OPS-14
TEST(InputReplay, FailClosedOnConflictingOrNonMonotonicSequences) {
  {
    SCOPED_TRACE("conflicting payload across logs on same (topic, sequence)");
    SessionDirs s;
    WriterLog(s.dir);
    {
      log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      const EventsTest::SensorMessage different{999, 9.0F, 9.0F};
      writer.dispatch(Context{.kind = EventKind::MESSAGE,
                              .source_id = 0,
                              .dispatch_index = 1,
                              .event_time = kDrain,
                              .now = kDrain + 5us,
                              .publish_time = kOrigin + 1ms,
                              .sequence = 0},
                      std::as_bytes(std::span{&different, 1}));
      FinishLog(writer, 2, kDrain + 10us);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir, "reader"}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "conflicting publish_time_ns across logs on same (topic, sequence)");
    SessionDirs s;
    WriterLog(s.dir);
    {
      log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      WriteSensorReceipt(writer, 1, kDrain + 5us, kOrigin + 9ms, 0, 1);
      FinishLog(writer, 2, kDrain + 10us);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single sender log (restarted at 0)");
    SessionDirs s;
    {
      log::LogWriter writer{s.dir + "/writer.tlog", "writer",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i) + 1,
                         kOrigin + std::chrono::milliseconds{i + 1}, seqs[i],
                         i + 1);
      }
      FinishLog(writer, 4, kOrigin + 5ms);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single reader log across segment boundary");
    SessionDirs s;
    const std::string rpath = s.dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        WriteSensorReceipt(writer, static_cast<std::uint64_t>(i) + 1,
                           kDrain + std::chrono::microseconds{5 * (i + 1)},
                           kOrigin + std::chrono::milliseconds{i + 1}, seqs[i],
                           i + 1);
      }
      FinishLog(writer, 4, kDrain + 25us);
    }
    RotateAt(rpath, {kDrain + 15us});
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
}

}  // namespace
}  // namespace talos::event
