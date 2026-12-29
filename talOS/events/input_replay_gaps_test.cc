// Input replay (input_replay.h): GAP records, mid-log and tail damage,
// recorder failures, cross-log recovery, and extreme gap timestamps.

#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/input_replay_test_support.h"
#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/events/time.h"
#include "talOS/process/test_support.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using input_replay_test::CreateEmptyFile;
using input_replay_test::DamageRecord;
using input_replay_test::DamageRecordsByIndex;
using input_replay_test::ExpectWatcherRefused;
using input_replay_test::FinishLog;
using input_replay_test::kDrain;
using input_replay_test::kGain;
using input_replay_test::kLateRun;
using input_replay_test::kOrigin;
using input_replay_test::kSessionMs;
using input_replay_test::kTopics;
using input_replay_test::Loop;
using input_replay_test::ManifestOf;
using input_replay_test::MarkGap;
using input_replay_test::Observer;
using input_replay_test::Producer;
using input_replay_test::ReadBackLogOptions;
using input_replay_test::ReaderLog;
using input_replay_test::RecordLateConsumer;
using input_replay_test::RecordOffsets;
using input_replay_test::RecordSession;
using input_replay_test::ReplayConsumer;
using input_replay_test::Replayed;
using input_replay_test::ReplaySetpointWatcher;
using input_replay_test::ReplayWatcher;
using input_replay_test::RotateAt;
using input_replay_test::Sends;
using input_replay_test::SensorWatcher;
using input_replay_test::SensorWatcherWithTimer;
using input_replay_test::SensorWriter;
using input_replay_test::Sent;
using input_replay_test::SessionDirs;
using input_replay_test::Ticker;
using input_replay_test::TicksBefore;
using input_replay_test::TruncateToRecords;
using input_replay_test::WatcherRun;
using input_replay_test::WriterLog;
using input_replay_test::WriteSensorReceipt;
using input_replay_test::WriteSingleNodeManifest;
using input_replay_test::WriteTickAndSend;
using ::talos::testing::ThrowsContaining;
using testing::TestRobot;

// REQ-OPS-14
TEST(InputReplay, EndsBeforeTheFirstGapOfALogItIsFedFrom) {
  {
    SCOPED_TRACE("another process's log");
    SessionDirs s;
    const std::vector<float> live = RecordSession(s.dir, s.out + "/live.tlog");
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 20ms);
    const MonotonicTime at = MonotonicTime::from_nanos(gap.start_ns);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_EQ(replayed.report.stopped_at_gap->topic, kTopics.setpoint);
    const std::size_t ticks = TicksBefore(at);
    ASSERT_GT(ticks, 0u);
    ASSERT_LT(ticks, live.size());
    EXPECT_EQ(
        replayed.efforts,
        std::vector<float>(live.begin(),
                           live.begin() + static_cast<std::ptrdiff_t>(ticks)));
    const std::vector<Sent> live_sends = Sends(s.out + "/live.tlog");
    EXPECT_EQ(Sends(s.out + "/replayed.tlog"),
              std::vector<Sent>(
                  live_sends.begin(),
                  live_sends.begin() + static_cast<std::ptrdiff_t>(ticks)));
  }
  {
    SCOPED_TRACE("a log that feeds it nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/producer.tlog", kOrigin + 20ms);
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
  {
    SCOPED_TRACE("its own log");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/producer.tlog", kOrigin + 10ms);
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    std::size_t received = 0;
    {
      log::LogReader reader{s.dir + "/observer.tlog"};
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
    const RecordedSession session{s.dir, "observer"};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{s.out + "/observer.tlog", "observer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.loop_start(),
                            .run_start = session.run_start()}};
    Observer observer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(report.stopped_at_gap->at.nanos(), gap.start_ns);
    ASSERT_EQ(report.fed.size(), 2u);
    EXPECT_EQ(report.fed[0].messages + report.fed[1].messages, received);
  }
  {
    SCOPED_TRACE("two gaps");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(s.dir + "/producer.tlog", kOrigin + 14ms);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/producer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->topic, kTopics.sensor);
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_EQ(replayed.efforts.size(),
              TicksBefore(MonotonicTime::from_nanos(gap.start_ns)));
  }
  {
    SCOPED_TRACE("two gaps in one log");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 14ms);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
  }
  {
    SCOPED_TRACE("its own log, a gap before its first timer firing");
    SessionDirs s;
    RecordLateConsumer(s.dir);
    const log::LogGap gap = MarkGap(s.dir + "/consumer.tlog", kOrigin);
    const RecordedSession session{s.dir, "consumer"};
    EXPECT_EQ((session.run_start() - kOrigin).count(),
              std::chrono::nanoseconds{kLateRun}.count());
    const Replayed replayed = ReplayConsumer(session, s.out + "/consumer.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    ASSERT_LT(gap.start_ns, (kOrigin + kLateRun + 1ms).nanos());
    EXPECT_TRUE(replayed.efforts.empty())
        << replayed.efforts.size() << " control firings before the stop";
    EXPECT_TRUE(Sends(s.out + "/consumer.tlog").empty());
  }
}

// REQ-OPS-14
TEST(InputReplay, AGapAfterTheReplayedRunsExitDoesNotStopIt) {
  constexpr MonotonicTime kExit = kOrigin + 30ms;
  SessionDirs s;
  {
    SimulationEnvironment environment;
    Loop producer_loop{environment,
                       log::LogWriter{s.dir + "/producer.tlog", "producer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Loop consumer_loop{environment,
                       log::LogWriter{s.dir + "/consumer.tlog", "consumer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Producer producer{producer_loop};
    Ticker ticker{consumer_loop};
    consumer_loop.run_until(kExit);
    consumer_loop.finish();
    producer_loop.run_until(kOrigin + std::chrono::milliseconds{kSessionMs});
    producer_loop.finish();
  }
  const log::LogGap gap = MarkGap(s.dir + "/producer.tlog", kOrigin + 40ms);
  ASSERT_GT(gap.start_ns, kExit.nanos());
  const RecordedSession session{s.dir, "consumer"};
  ASSERT_EQ(session.loop_end(), kExit);
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  ASSERT_NE(sensor, nullptr);
  ASSERT_TRUE(sensor->first_gap.has_value());
  EXPECT_EQ(sensor->first_gap->nanos(), gap.start_ns);

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/consumer.tlog", "consumer",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(report.fed[0].topic, kTopics.sensor);
  EXPECT_EQ(report.fed[0].messages, 15u);
  EXPECT_EQ(consumer.efforts().size(), TicksBefore(kExit + 1ns));
  EXPECT_EQ(loop.monotonic_now(), kExit);
}

// REQ-OPS-14
TEST(InputReplay, StopsAtOrRefusesDamageByWhenItsLostRecordsWereFed) {
  {
    SCOPED_TRACE("a reader's receipts");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", offsets[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("a reader's receipts, its first one lost");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", offsets[0]);
    ExpectWatcherRefused(
        RecordedSession{s.dir}, s.out,
        {s.dir + "/reader.tlog", "byte " + std::to_string(damaged)});
  }
  {
    SCOPED_TRACE("a writer's sends");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/writer.tlog", offsets[5]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 3ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 2);
  }
  {
    SCOPED_TRACE("a writer's sends, at a later segment's head");
    SessionDirs s;
    WriterLog(s.dir);
    const std::string path = s.dir + "/writer.tlog";
    RotateAt(path, {kOrigin + 3ms});
    const std::vector<std::uint64_t> damaged =
        DamageRecordsByIndex(path, {0, 1});
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, path);
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged[0]);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("its own receipts");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", offsets[2]);
    const RecordedSession session{s.dir, "reader"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/reader.tlog", "reader", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    SensorWatcher watcher{loop};
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { ReplayInputs(loop, environment, session); },
        {s.dir + "/reader.tlog", "byte " + std::to_string(damaged)}));
    EXPECT_EQ(watcher.readings, 0);
  }
}

// REQ-OPS-14
TEST(InputReplay, AReadersDamageDoesNotStopATopicTheOtherLogsHoldInFull) {
  {
    SCOPED_TRACE("the writer holds every send");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    ASSERT_EQ(run.report.fed.size(), 1u);
    EXPECT_EQ(run.report.fed[0].recorded_by, "writer");
    EXPECT_EQ(run.report.fed[0].messages, 4u);
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("the writer holds every send, the reader's first lost");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[0]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("the writer lost the same send");
    SessionDirs s;
    DamageRecord(s.dir + "/writer.tlog", WriterLog(s.dir)[5]);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("the writer's log ends before the stretch");
    SessionDirs s;
    WriterLog(s.dir);
    TruncateToRecords(s.dir + "/writer.tlog", 5);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("no receipt follows the reader's stretch, incomplete writer");
    SessionDirs s;
    const std::size_t wcount = WriterLog(s.dir).size();
    TruncateToRecords(s.dir + "/writer.tlog", wcount - 1);
    const std::uint64_t damaged =
        DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[3]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 3ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 2);
  }
  {
    SCOPED_TRACE("no receipt follows the reader's stretch, complete writer");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[3]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("a held stretch, then one not held");
    SessionDirs s;
    WriterLog(s.dir);
    TruncateToRecords(s.dir + "/writer.tlog", 5);
    ReaderLog(s.dir);
    const std::vector<std::uint64_t> damaged =
        DamageRecordsByIndex(s.dir + "/reader.tlog", {0, 2});
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged[1]);
    EXPECT_EQ(run.readings, 1);
  }
}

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

// REQ-OPS-14
TEST(InputReplay, RefusesALogWhoseRecorderFailedBeforeItsExit) {
  SessionDirs s;
  const std::string path = s.dir + "/reader.tlog";
  {
    log::LogWriter writer{path, "reader",
                          log::LogWriterOptions{.background = false}};
    writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 4; ++i) {
      if (i == 3) {
        writer.flush();
        ASSERT_TRUE(CloseLogDescriptor(path));
      }
      const MonotonicTime t = kOrigin + std::chrono::milliseconds{i};
      WriteSensorReceipt(writer, static_cast<std::uint64_t>(i), t, t,
                         static_cast<std::uint64_t>(i), i, t);
    }
    FinishLog(writer, 5, kOrigin + 5ms);
    ASSERT_TRUE(writer.failed());
    EXPECT_EQ(writer.gaps(), 0u);
  }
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
  WriteSingleNodeManifest(
      s.dir, path,
      "{\"name\": \"reader\", \"log_paths\": [\"/robot/logs/7/reader.tlog\"], "
      "\"recorder_failed\": true, \"log_gap\": false, \"log_capped\": false}");
  ExpectWatcherRefused(RecordedSession{s.dir}, s.out,
                       {path, "recorder_failed"});
}

// REQ-OPS-14
TEST(InputReplay, WritersDamageCoveredByReadersReplaysInFull) {
  for (const auto& [label, idx] :
       {std::pair{"middle send damaged in writer, held by reader", 5u},
        std::pair{"first send damaged in writer (from=0), held by reader",
                  1u}}) {
    SCOPED_TRACE(label);
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
    ReaderLog(s.dir);
    DamageRecord(s.dir + "/writer.tlog", offsets[idx]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("refused send (aux != 0) after damage does not close stretch");
    for (const bool reader_has_all : {false, true}) {
      SCOPED_TRACE(reader_has_all ? "reader holds seq 2"
                                  : "reader lacks seq 2");
      SessionDirs s;
      const std::string wpath = s.dir + "/writer.tlog";
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
        for (int i = 1; i <= 4; ++i) {
          const MonotonicTime at = kOrigin + std::chrono::milliseconds{i};
          const Context tick{.kind = EventKind::TIMER,
                             .source_id = 1,
                             .dispatch_index = static_cast<std::uint64_t>(i),
                             .event_time = at,
                             .now = at,
                             .sequence = 1};
          writer.dispatch(tick, {});
          const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
          if (i == 4) {
            writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                        /*status=*/1, /*sequence=*/0);
          }
          writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                      /*status=*/0, static_cast<std::uint64_t>(i - 1));
        }
        FinishLog(writer, 5, kOrigin + 5ms);
      }
      const std::uint64_t third_send_offset =
          DamageRecord(wpath, RecordOffsets(wpath)[5]);
      if (reader_has_all) ReaderLog(s.dir);
      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      if (reader_has_all) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, wpath);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, third_send_offset);
        EXPECT_EQ(run.readings, 2);
      }
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, DamagedStretchClosesAcrossContiguousSegmentBoundary) {
  {
    SCOPED_TRACE("reader stretch at segment0 tail closed in active segment");
    for (const bool writer_holds_seq1 : {true, false}) {
      SCOPED_TRACE(writer_holds_seq1 ? "writer holds seq 1"
                                     : "writer lacks seq 1");
      SessionDirs s;
      const std::vector<std::uint64_t> woff = WriterLog(s.dir);
      TruncateToRecords(s.dir + "/writer.tlog",
                        writer_holds_seq1 ? woff.size() - 1 : 2);
      const std::string rpath = s.dir + "/reader.tlog";
      {
        log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWatcherWithTimer>(s.dir + "/unused.tlog"),
                     kOrigin);
        for (int i = 1; i <= 2; ++i) {
          WriteSensorReceipt(writer, static_cast<std::uint64_t>(i),
                             kDrain + std::chrono::microseconds{5 * i},
                             kOrigin + std::chrono::milliseconds{i},
                             static_cast<std::uint64_t>(i - 1), i);
        }
        writer.dispatch(Context{.kind = EventKind::TIMER,
                                .source_id = 1,
                                .dispatch_index = 3,
                                .event_time = kDrain + 12us,
                                .now = kDrain + 12us,
                                .sequence = 1},
                        {});
        for (int i = 3; i <= 4; ++i) {
          WriteSensorReceipt(writer, static_cast<std::uint64_t>(i) + 1,
                             kDrain + std::chrono::microseconds{5 * i},
                             kOrigin + std::chrono::milliseconds{i},
                             static_cast<std::uint64_t>(i - 1), i);
        }
        FinishLog(writer, 6, kDrain + 25us);
      }
      RotateAt(rpath, {kDrain + 15us});
      const std::string seg0 = log::LogSegmentPath(rpath, 0);
      const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
      ASSERT_EQ(seg0_offsets.size(), 3u);
      const std::uint64_t seg0_damaged = DamageRecord(seg0, seg0_offsets[1]);

      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      if (writer_holds_seq1) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, seg0);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, seg0_damaged);
      }
    }
  }
  {
    SCOPED_TRACE("writer stretch at segment0 tail closed in active segment");
    SessionDirs s;
    TruncateToRecords(s.dir + "/reader.tlog", ReaderLog(s.dir).size() - 1);
    const std::string wpath = s.dir + "/writer.tlog";
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 2; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i),
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 1,
                              .dispatch_index = 3,
                              .event_time = kOrigin + 2500us,
                              .now = kOrigin + 2500us,
                              .sequence = 1},
                      {});
      for (int i = 3; i <= 4; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i) + 1,
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      FinishLog(writer, 6, kOrigin + 5ms);
    }
    RotateAt(wpath, {kOrigin + 3ms});
    const std::string seg0 = log::LogSegmentPath(wpath, 0);
    const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
    ASSERT_EQ(seg0_offsets.size(), 5u);
    DamageRecord(seg0, seg0_offsets[3]);

    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE(
        "missing middle segment refuses and does not close carried stretch");
    SessionDirs s;
    TruncateToRecords(s.dir + "/writer.tlog", WriterLog(s.dir).size() - 1);
    const std::string rpath = s.dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcherWithTimer>(s.dir + "/unused.tlog"),
                   kOrigin);
      for (int i = 1; i <= 4; ++i) {
        WriteSensorReceipt(writer, static_cast<std::uint64_t>(2 * i - 1),
                           kDrain + std::chrono::microseconds{10 * i},
                           kOrigin + std::chrono::milliseconds{i},
                           static_cast<std::uint64_t>(i - 1), i);
        const MonotonicTime t = kDrain + std::chrono::microseconds{10 * i + 2};
        writer.dispatch(
            Context{.kind = EventKind::TIMER,
                    .source_id = 1,
                    .dispatch_index = static_cast<std::uint64_t>(2 * i),
                    .event_time = t,
                    .now = t,
                    .sequence = 1},
            {});
      }
      FinishLog(writer, 9, kDrain + 50us);
    }
    RotateAt(rpath, {kDrain + 20us, kDrain + 30us});
    const std::string seg0 = log::LogSegmentPath(rpath, 0);
    DamageRecord(seg0, RecordOffsets(seg0)[0]);
    std::filesystem::remove(log::LogSegmentPath(rpath, 1));
    EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
  }
}

// REQ-OPS-14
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
    SessionDirs s;
    WriterLog(s.dir);
    ReaderLog(s.dir);
    const std::string rpath = s.dir + "/reader.tlog";
    switch (fault) {
      case ReaderFault::kCappedMarker:
        CreateEmptyFile(log::CappedMarkerPath(rpath));
        break;
      case ReaderFault::kManifestCapped:
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": true, \"log_gap\": false, "
            "\"recorder_failed\": false}");
        break;
      case ReaderFault::kManifestLogGapNoExit:
        TruncateToRecords(rpath, RecordOffsets(rpath).size() - 1);
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": false, \"log_gap\": true, "
            "\"gap_logs\": [\"/s/reader.tlog\"], \"recorder_failed\": true, "
            "\"recorder_failed_logs\": []}");
        break;
      case ReaderFault::kManifestRecorderFailedNoExit:
        TruncateToRecords(rpath, RecordOffsets(rpath).size() - 1);
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
            "\"recorder_failed\": true, "
            "\"recorder_failed_logs\": [\"/s/reader.tlog\"]}");
        break;
      case ReaderFault::kGapRecord:
        MarkGap(rpath, kDrain + 5us);
        break;
    }

    {
      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      EXPECT_FALSE(run.report.stopped_at_gap.has_value());
      EXPECT_TRUE(run.report.capped_logs.empty());
      EXPECT_EQ(run.readings, 4);
    }
    {
      const RecordedSession session{s.dir, "reader"};
      SimulationEnvironment env;
      Loop loop{env,
                log::LogWriter{s.out + "/reader.tlog", "reader",
                               ReadBackLogOptions()},
                Loop::Options{.start = session.loop_start(),
                              .run_start = session.run_start()}};
      SensorWatcher watcher{loop};
      if (fault == ReaderFault::kGapRecord) {
        EXPECT_TRUE(
            ReplayInputs(loop, env, session).stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayInputs(loop, env, session), ReplayError);
      }
    }
  }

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
    SessionDirs s;
    const std::string wpath = s.dir + "/writer.tlog";
    if (defect == WriterDefect::kMissingSeq0) {
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
        WriteTickAndSend(writer, 1, kOrigin + 2ms, 1, 2);
        FinishLog(writer, 2, kOrigin + 3ms);
      }
      {
        log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                              ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"),
                     kOrigin);
        WriteSensorReceipt(writer, 1, kDrain + 5us, kOrigin + 2ms, 1, 2);
        FinishLog(writer, 2, kDrain + 10us);
      }
    } else {
      const std::vector<std::uint64_t> woff = WriterLog(s.dir);
      ReaderLog(s.dir);
      if (defect == WriterDefect::kNoExit) {
        TruncateToRecords(wpath, woff.size() - 1);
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
    CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
    EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
  }
}

// REQ-OPS-14
TEST(InputReplay, MissingOrIncompleteRestartedWriterDoesNotRescueReader) {
  {
    SCOPED_TRACE("unconsumed IncompleteLogHeader prevents writer rescue");
    for (const bool gapped_reader : {false, true}) {
      SCOPED_TRACE(gapped_reader ? "gapped reader" : "capped reader");
      SessionDirs s;
      WriterLog(s.dir);
      ReaderLog(s.dir);
      if (gapped_reader) {
        MarkGap(s.dir + "/reader.tlog", kDrain + 5us);
      } else {
        CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
      }
      CreateEmptyFile(s.dir + "/writer.restart1.tlog");
      ::testing::internal::CaptureStderr();
      const RecordedSession session{s.dir};
      static_cast<void>(::testing::internal::GetCapturedStderr());
      if (gapped_reader) {
        EXPECT_TRUE(
            ReplayWatcher(session, s.out).report.stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayWatcher(session, s.out), ReplayError);
      }
    }
  }
  {
    SCOPED_TRACE("manifest writer defect prevents rescue");
    const char* const node_jsons[] = {
        "{\"name\": \"writer\", \"log_paths\": "
        "[\"/s/writer.tlog\", \"/s/writer.restart1.tlog\"], "
        "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": true, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": true, "
        "\"recorder_failed_logs\": [\"/s/writer.restart1.tlog\"]}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": false, \"log_gap\": true, "
        "\"gap_logs\": [\"/s/writer.restart1.tlog\"], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
    };
    for (const char* node_json : node_jsons) {
      SCOPED_TRACE(node_json);
      SessionDirs s;
      WriterLog(s.dir);
      ReaderLog(s.dir);
      CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
      WriteSingleNodeManifest(s.dir, s.dir + "/writer.tlog", node_json);
      EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, InconsistentLogGapTrueWithEmptyGapLogsFailsClosed) {
  SessionDirs s;
  const std::string wpath = s.dir + "/writer.tlog";
  TruncateToRecords(wpath, WriterLog(s.dir).size() - 1);
  WriteSingleNodeManifest(
      s.dir, wpath,
      "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
      "\"log_capped\": false, \"log_gap\": true, \"gap_logs\": [], "
      "\"recorder_failed\": false, \"recorder_failed_logs\": []}");
  ExpectWatcherRefused(RecordedSession{s.dir}, s.out, {"log_gap"});
}

// REQ-OPS-14
TEST(InputReplay, WrongPayloadSizeRecordDoesNotCloseOpenStretch) {
  SessionDirs s;
  TruncateToRecords(s.dir + "/writer.tlog", WriterLog(s.dir).size() - 1);
  const std::string rpath = s.dir + "/reader.tlog";
  {
    log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
    writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 2; ++i) {
      WriteSensorReceipt(writer, static_cast<std::uint64_t>(i),
                         kDrain + std::chrono::microseconds{5 * i},
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
    }
    const std::byte bogus{0x42};
    writer.dispatch(Context{.kind = EventKind::MESSAGE,
                            .source_id = 0,
                            .dispatch_index = 3,
                            .event_time = kDrain,
                            .now = kDrain + 15us,
                            .publish_time = kOrigin + 3ms,
                            .sequence = 2},
                    std::span{&bogus, 1});
    FinishLog(writer, 4, kDrain + 20us);
  }
  const std::vector<std::uint64_t> roff = RecordOffsets(rpath);
  ASSERT_EQ(roff.size(), 4u);
  const std::uint64_t damaged = DamageRecord(rpath, roff[1]);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{s.dir};
  static_cast<void>(::testing::internal::GetCapturedStderr());
  const WatcherRun run = ReplayWatcher(session, s.out);
  ASSERT_TRUE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
}

// REQ-OPS-12
// REQ-OPS-14
TEST(InputReplay, TailOnlyDamageWarnsOnStderrNamingLogAndTailBytes) {
  constexpr std::uint64_t kTailBytes = 10;
  SessionDirs s;
  const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
  ASSERT_EQ(offsets.size(), 9u);
  const std::string wpath = s.dir + "/writer.tlog";
  TruncateToRecords(wpath, 7, kTailBytes);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{s.dir};
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(stderr_text.find("warning:"), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(wpath), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(std::to_string(kTailBytes) + " bytes"),
            std::string::npos)
      << stderr_text;

  const WatcherRun run = ReplayWatcher(session, s.out);
  EXPECT_FALSE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.readings, 3);
}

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
    log::BlockEncoder encoder;
    std::vector<std::byte> block;
    const log::PackedRecordRef ref{header, stored};
    ASSERT_TRUE(
        encoder.Encode(std::span<const log::PackedRecordRef>{&ref, 1}, block));
    std::ofstream out{path, std::ios::binary | std::ios::app};
    ASSERT_TRUE(out.is_open());
    out.write(reinterpret_cast<const char*>(block.data()),
              static_cast<std::streamsize>(block.size()));
    ASSERT_TRUE(out.good());
  };

  {
    SCOPED_TRACE("GAP timestamp at INT64_MIN");
    SessionDirs s;
    WriterLog(s.dir);
    append_gap(s.dir + "/writer.tlog", std::numeric_limits<std::int64_t>::min(),
               (kOrigin + 6ms).nanos());
    const RecordedSession session{s.dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    EXPECT_EQ(sensor->first_gap, MonotonicTime::min());
    const WatcherRun run = ReplayWatcher(session, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::min());
    EXPECT_EQ(run.readings, 0);
  }
  {
    SCOPED_TRACE("GAP timestamp at INT64_MAX");
    SessionDirs s;
    const std::string wpath = s.dir + "/writer.tlog";
    const MonotonicTime near_max = MonotonicTime::max() - 10ms;
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), near_max);
      for (int i = 1; i <= 2; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i),
                         near_max + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      writer.flush();
    }
    append_gap(wpath, std::numeric_limits<std::int64_t>::max(),
               std::numeric_limits<std::int64_t>::max());
    const RecordedSession session{s.dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    EXPECT_EQ(sensor->first_gap, MonotonicTime::max());
    const WatcherRun run = ReplayWatcher(session, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::max());
    EXPECT_EQ(run.readings, 2);
  }
}

}  // namespace
}  // namespace talos::event
