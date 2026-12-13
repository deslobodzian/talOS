// Input replay (input_replay.h): rotated multi-segment logs, run-start
// discovery across segments, missing/incomplete segments, and allow_capped
// kept-window replay.

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/input_replay_test_support.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using input_replay_test::CreateEmptyFile;
using input_replay_test::DamageRecord;
using input_replay_test::ExpectConsumerRefused;
using input_replay_test::ExpectTickerRefused;
using input_replay_test::ExpectWatcherRefused;
using input_replay_test::FinishLog;
using input_replay_test::kLateRun;
using input_replay_test::kOrigin;
using input_replay_test::kSessionMs;
using input_replay_test::kTopics;
using input_replay_test::LogTimerFirings;
using input_replay_test::Loop;
using input_replay_test::ManifestOf;
using input_replay_test::MarkGap;
using input_replay_test::ReadBackLogOptions;
using input_replay_test::ReaderLog;
using input_replay_test::Receipt;
using input_replay_test::Receipts;
using input_replay_test::RecordLateConsumer;
using input_replay_test::RecordLateTicker;
using input_replay_test::RecordOffsets;
using input_replay_test::RecordSession;
using input_replay_test::RecordSlowTicker;
using input_replay_test::ReplayConsumer;
using input_replay_test::Replayed;
using input_replay_test::ReplaySetpointWatcher;
using input_replay_test::ReplaySlowTicker;
using input_replay_test::ReplayTicker;
using input_replay_test::RotateAt;
using input_replay_test::Sends;
using input_replay_test::SensorWriter;
using input_replay_test::Sent;
using input_replay_test::SessionDirs;
using input_replay_test::SlowTicker;
using input_replay_test::TimerFirings;
using input_replay_test::WriteManifest;
using input_replay_test::ZeroFileHeader;

// REQ-OPS-14
TEST(InputReplay, RefusesToFeedFromACappedLogOrALogGapRunCutShort) {
  struct Row {
    const char* name;
    const char* refused;
    const char* sign;
  };
  for (const Row& row :
       {Row{"capped", "observer.tlog", "observer.tlog.capped"},
        Row{"a capped log's segment", "observer.segment2.tlog",
            "observer.tlog.capped"},
        Row{"log_capped", "observer.tlog", "log_capped"},
        Row{"log_gap, without its EXIT", "observer.tlog", "log_gap"}}) {
    SCOPED_TRACE(row.name);
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string sign{row.sign};
    if (sign == "log_capped") {
      WriteManifest(s.dir, "\"log_gap\": false, \"log_capped\": true");
    } else if (sign == "log_gap") {
      WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": false");
      std::filesystem::resize_file(
          s.dir + "/observer.tlog",
          RecordOffsets(s.dir + "/observer.tlog").back());
    } else {
      if (std::string_view{row.refused} != "observer.tlog") {
        std::filesystem::rename(s.dir + "/observer.tlog",
                                s.dir + "/" + row.refused);
      }
      CreateEmptyFile(s.dir + "/" + sign);
    }
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out,
                          {s.dir + "/" + row.refused, sign});
  }
  for (const bool rotated : {false, true}) {
    SCOPED_TRACE(rotated ? "log_gap, rotated, with its GAP record and its EXIT"
                         : "log_gap, with its GAP record and its EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 20ms);
    if (rotated) RotateAt(s.dir + "/observer.tlog", {kOrigin + 10ms});
    WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": false");
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_FALSE(replayed.report.stopped_at_gap->damage_offset.has_value());
  }
  {
    SCOPED_TRACE("a capped log that feeds it nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/producer.tlog.capped");
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
}

// REQ-OPS-14
TEST(InputReplay, ARunWhoseLogRotatedPastTenSegmentsKeepsItsTimeline) {
  SessionDirs s;
  RecordLateConsumer(s.dir);
  const std::string path = s.dir + "/consumer.tlog";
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

  const RecordedSession session{s.dir, "consumer"};
  EXPECT_EQ((session.run_start() - kOrigin).count(),
            std::chrono::nanoseconds{kLateRun}.count());
  const Replayed replayed = ReplayConsumer(session, s.out + "/consumer.tlog");
  EXPECT_FALSE(replayed.report.stopped_at_gap.has_value());
  std::size_t fed = 0;
  for (const InputReplayReport::Fed& topic : replayed.report.fed) {
    fed += topic.messages;
  }
  EXPECT_EQ(fed, receipts);
  EXPECT_EQ(Sends(s.out + "/consumer.tlog"), live);
}

// REQ-OPS-14
TEST(InputReplay, RefusesARunStartFromALogWhoseFirstSegmentIsGone) {
  {
    SCOPED_TRACE("its first segment deleted by the byte cap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    ASSERT_FALSE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    ExpectTickerRefused(
        RecordedSession{s.dir, "ticker"}, s.out,
        {log::LogSegmentPath(path, 1), log::CappedMarkerPath(path)});
  }
  {
    SCOPED_TRACE("capture stopped at the cap, its first segment kept");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    const std::size_t live = TimerFirings(path).size();
    std::filesystem::resize_file(path, RecordOffsets(path)[20]);
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept = TimerFirings(path);
    ASSERT_LT(kept.size(), live);
    const RecordedSession session{s.dir, "ticker"};
    EXPECT_EQ(session.run_start(), kOrigin + kLateRun);
    const InputReplayReport report = ReplayTicker(session, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), kept);
  }
}

// REQ-OPS-14
TEST(InputReplay, OneFileOfARotatedLogReadsTheWholeLog) {
  SessionDirs s;
  RecordLateTicker(s.dir);
  const std::string path = s.dir + "/ticker.tlog";
  const std::vector<std::int64_t> live = TimerFirings(path);
  RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
  for (const std::string& named : {path, log::LogSegmentPath(path, 1)}) {
    SCOPED_TRACE(named);
    const RecordedSession session{named, "ticker"};
    EXPECT_EQ(session.log_paths(), log::LogSegmentFiles(path));
    const InputReplayReport report = ReplayTicker(session, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
  }
  EXPECT_EQ(
      RecordedSession(s.dir + "//ticker.segment1.tlog", "ticker").log_paths(),
      log::LogSegmentFiles(path));
}

// REQ-OPS-14
TEST(InputReplay, ARunStartIsReadFromTheFirstSegmentWithAFiring) {
  {
    SCOPED_TRACE("its first firing in its second segment");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms, kOrigin + 40ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_EQ(LogTimerFirings(path), live);
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), live);
  }
  {
    SCOPED_TRACE("re-armed in its first segment, fired in its second");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs},
                     30ms);
    const std::string path = s.dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out, 30ms), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), live);
  }
  {
    SCOPED_TRACE("its first segment's header incomplete");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 30ms, kOrigin + 45ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 0)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("the segment holding its first firing unread");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms, kOrigin + 45ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    ZeroFileHeader(log::LogSegmentPath(path, 1));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 2)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("exited before its first deadline");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + 21ms);
    const std::string path = s.dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(s.out + "/slow.tlog"), Receipts(path));
  }
  {
    SCOPED_TRACE("no record of its run");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    std::filesystem::resize_file(path, RecordOffsets(path).front());
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("every firing in a gap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    ASSERT_FALSE(TimerFirings(path).empty());
    log::CopyWithGap(path, path + ".gap", 0, RecordOffsets(path).size());
    std::filesystem::rename(path + ".gap", path);
    ASSERT_TRUE(TimerFirings(path).empty());
    ExpectTickerRefused(RecordedSession{s.dir, "ticker"}, s.out, {path});
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsAcrossAnIncompleteHeaderMiddleSegment) {
  {
    SCOPED_TRACE("incomplete middle segment in a log feeding a watched topic");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string mid = log::LogSegmentPath(path, 1);
    ZeroFileHeader(mid);
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path, mid});
  }
  {
    SCOPED_TRACE("incomplete middle segment in a log that feeds nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/producer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 1));
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsFromALogMissingItsFirstSegmentWithoutMarks) {
  {
    SCOPED_TRACE("segment0 deleted, segment1 and active file remain");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string head = log::LogSegmentPath(path, 0);
    std::filesystem::remove(head);
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out,
                          {log::LogSegmentPath(path, 1), head});
  }
  {
    SCOPED_TRACE("segment0 deleted, only active unnumbered file remains");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path});
  }
  {
    SCOPED_TRACE("segment0 deleted, only active file remains, run_start check");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    ExpectTickerRefused(RecordedSession{s.dir, "ticker"}, s.out, {path});
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesALogMissingTheSegmentBeforeItsUnnumberedFile) {
  {
    SCOPED_TRACE("event-loop log feeding a watched topic");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path});
  }
  {
    SCOPED_TRACE("event-loop log run_start across missing segment1");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("dispatch_index == 0 bridge-style log (sequence jump)");
    SessionDirs s;
    const std::string path = s.dir + "/bridge.tlog";
    {
      log::LogWriter writer{path, "hardware_node", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 12; ++i) {
        const MonotonicTime at = kOrigin + std::chrono::milliseconds{i};
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(Context{.event_time = at, .now = at}, 0,
                    std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      FinishLog(writer, 0, kOrigin + 13ms);
    }
    RotateAt(path, {kOrigin + 5ms, kOrigin + 9ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    ExpectWatcherRefused(RecordedSession{s.dir}, s.out, {path});
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedReplaysFromKeptWindowAndWarns) {
  const InputReplayOptions opts{.allow_capped = true};
  {
    SCOPED_TRACE("rotated capped feed log (.capped marker)");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {});

    const RecordedSession session{s.dir, {}, opts};
    const auto run_once = [&](const std::string& log_path,
                              std::string& stderr_out) {
      ::testing::internal::CaptureStderr();
      Replayed res = ReplayConsumer(session, log_path, opts);
      stderr_out = ::testing::internal::GetCapturedStderr();
      return res;
    };
    std::string err1;
    std::string err2;
    const Replayed first = run_once(s.out + "/first.tlog", err1);
    const Replayed second = run_once(s.out + "/second.tlog", err2);
    EXPECT_FALSE(first.report.stopped_at_gap.has_value());
    EXPECT_EQ(first.report.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err1.find(observer), std::string::npos) << err1;
    EXPECT_NE(err1.find("kept window"), std::string::npos) << err1;
    EXPECT_EQ(first.efforts, second.efforts);
    EXPECT_EQ(Sends(s.out + "/first.tlog"), Sends(s.out + "/second.tlog"));
    ASSERT_EQ(first.report.fed.size(), 2u);
    EXPECT_EQ(first.report.fed[1].topic, kTopics.setpoint);
    EXPECT_EQ(first.report.fed[1].messages, 4u);
  }
  {
    SCOPED_TRACE("manifest log_capped without .capped file");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    WriteManifest(s.dir, "\"log_gap\": false, \"log_capped\": true");

    ::testing::internal::CaptureStderr();
    const Replayed res =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/consumer.tlog", opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(res.report.stopped_at_gap.has_value());
    EXPECT_EQ(res.report.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err.find(observer), std::string::npos) << err;
  }
  {
    SCOPED_TRACE("timed node whose segment0 was rotated out by byte cap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
    ASSERT_FALSE(kept_firings.empty());

    ::testing::internal::CaptureStderr();
    const InputReplayReport report =
        ReplayTicker(RecordedSession{s.dir, "ticker", opts}, s.out, opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{path});
    EXPECT_NE(err.find(path), std::string::npos) << err;
    EXPECT_NE(err.find("kept window"), std::string::npos) << err;
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), kept_firings);
  }
  {
    SCOPED_TRACE(
        "timed node with no firing in kept window starts at earliest dispatch");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + 21ms);
    const std::string path = s.dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<Receipt> kept_receipts = Receipts(path);
    ASSERT_FALSE(kept_receipts.empty());

    const RecordedSession session{s.dir, "slow", opts};
    EXPECT_EQ(session.run_start(), kOrigin + 10ms);
    SimulationEnvironment env;
    Loop loop{
        env, log::LogWriter{s.out + "/slow.tlog", "slow", ReadBackLogOptions()},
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
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    const std::vector<Receipt> replayed = Receipts(s.out + "/slow.tlog");
    ASSERT_EQ(replayed.size(), kept_receipts.size());
    for (std::size_t i = 0; i < kept_receipts.size(); ++i) {
      EXPECT_EQ(std::get<0>(replayed[i]), std::get<0>(kept_receipts[i]));
      EXPECT_EQ(std::get<1>(replayed[i]), std::get<1>(kept_receipts[i]));
      EXPECT_EQ(std::get<2>(replayed[i]), std::get<2>(kept_receipts[i]));
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedStillRefusesUncappedGapsDamageAndBrokenSegments) {
  const InputReplayOptions allow{.allow_capped = true};
  {
    SCOPED_TRACE("capped AND log_gap without EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/observer.tlog.capped");
    WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": true");
    std::filesystem::resize_file(
        s.dir + "/observer.tlog",
        RecordOffsets(s.dir + "/observer.tlog").back());
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("capped AND recorder_failed without EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/observer.tlog.capped");
    WriteManifest(
        s.dir,
        "\"log_gap\": false, \"log_capped\": true, \"recorder_failed\": true");
    std::filesystem::resize_file(
        s.dir + "/observer.tlog",
        RecordOffsets(s.dir + "/observer.tlog").back());
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("capped with incomplete header on segment0");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    ExpectTickerRefused(RecordedSession{s.dir, "ticker", allow}, s.out, {},
                        allow);
  }
  {
    SCOPED_TRACE("capped with unbounded damage");
    SessionDirs s;
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[0]);
    CreateEmptyFile(s.dir + "/reader.tlog.capped");
    ExpectWatcherRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("missing segment0 without .capped or manifest log_capped");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE(
        "capped log with a GAP record in the kept window still stops at gap");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    const log::LogGap gap = MarkGap(observer, kOrigin + 45ms);
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));
    const Replayed res = ReplayConsumer(RecordedSession{s.dir, {}, allow},
                                        s.out + "/consumer.tlog", allow);
    ASSERT_TRUE(res.report.stopped_at_gap.has_value());
    EXPECT_EQ(res.report.stopped_at_gap->log, observer);
    EXPECT_EQ(res.report.stopped_at_gap->at.nanos(), gap.start_ns);
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedClampsLateExitWhenSegmentZeroRotatedOut) {
  struct TwoTimers {
    explicit TwoTimers(Loop& loop)
        : fast{make_timer<&TwoTimers::on_fast>(loop, "fast", this)},
          disarmed_early{
              make_timer<&TwoTimers::on_early>(loop, "early", this)} {
      fast.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
      disarmed_early.setup_periodic(loop.monotonic_now() + 6500us, 6500us);
    }
    void on_fast(const Context&) {}
    void on_early(const Context&) {}
    Timer<Loop> fast;
    Timer<Loop> disarmed_early;
  };
  SessionDirs s;
  const std::string path = s.dir + "/two_timers.tlog";
  {
    log::LogWriter writer{path, "two_timers", ReadBackLogOptions()};
    writer.start(ManifestOf<TwoTimers>(s.dir + "/unused.tlog"), kOrigin);
    std::uint64_t dispatch = 0;
    const MonotonicTime first = kOrigin + kLateRun + 1ms;
    writer.dispatch(Context{.kind = EventKind::TIMER,
                            .source_id = 0,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1},
                    {});
    writer.dispatch(Context{.kind = EventKind::TIMER,
                            .source_id = 1,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1},
                    {});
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
    FinishLog(writer, ++dispatch, kOrigin + kLateRun + 11ms + 500us);
  }
  RotateAt(path, {kOrigin + kLateRun + 5ms});
  std::filesystem::remove(log::LogSegmentPath(path, 0));
  CreateEmptyFile(log::CappedMarkerPath(path));

  const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
  ASSERT_EQ(kept_firings.size(), 6u);
  const InputReplayOptions opts{.allow_capped = true};
  const RecordedSession session{s.dir, "two_timers", opts};
  EXPECT_EQ(session.loop_end(), kOrigin + kLateRun + 11ms - Duration{1});

  SimulationEnvironment env;
  Loop loop{env,
            log::LogWriter{s.out + "/two_timers.tlog", "two_timers",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TwoTimers prog{loop};
  ::testing::internal::CaptureStderr();
  const InputReplayReport report = ReplayInputs(loop, env, session, opts);
  static_cast<void>(::testing::internal::GetCapturedStderr());
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  std::vector<std::int64_t> fast_firings;
  {
    log::LogReader reader{s.out + "/two_timers.tlog"};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind == static_cast<std::uint16_t>(EventKind::TIMER) &&
          record.header.source_id == 0) {
        fast_firings.push_back(record.header.event_time_ns);
      }
    }
  }
  EXPECT_EQ(fast_firings, kept_firings);
}

}  // namespace
}  // namespace talos::event
