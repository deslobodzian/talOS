#include "talOS/events/log/log_writer.h"

#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <future>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_file_sink.h"
#include "talOS/events/log/log_fixture_test_support.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/time.h"
#include "talOS/process/process.h"

namespace talos::event::log {
namespace {

using log_test::DispatchSimple;
using log_test::ExpectAllRecordsMatch;
using log_test::ExpectedRecord;
using log_test::ExpectRecordEquals;
using log_test::FileBytes;
using log_test::FileSize;
using log_test::FixtureRecordOffset;
using log_test::FlipByte;
using log_test::GatedDispatch;
using log_test::GatedExit;
using log_test::GatedOptions;
using log_test::GatedSend;
using log_test::GatedTimer;
using log_test::LogTest;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::OpenAtExit;
using log_test::ReadAll;
using log_test::ReadBack;
using log_test::StoredSize;
using log_test::WriteFixture;
using log_test::WriteFixtureWithOptions;
using log_test::WriteGate;
using log_test::WriteUncompressedFixture;
#if defined(__linux__)
using log_test::NewThread;
using log_test::ThreadIds;
#endif

constexpr std::size_t kGatedPerChunk = 4096 / (sizeof(RecordHeader) + 64);

using LogGapTest = LogTest;
using LogBackgroundWriter = LogTest;

std::vector<char> RecordBytes(const std::string& path) {
  std::vector<char> bytes = FileBytes(path);
  bytes.erase(bytes.begin(),
              bytes.begin() + static_cast<std::ptrdiff_t>(
                                  std::min(bytes.size(), sizeof(FileHeader))));
  return bytes;
}

std::size_t FixtureIndex(const std::vector<ExpectedRecord>& expected,
                         std::uint64_t dispatch, EventKind kind) {
  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (expected[i].dispatch_index == dispatch &&
        expected[i].kind == static_cast<std::uint16_t>(kind)) {
      return i;
    }
  }
  ADD_FAILURE() << "no " << to_string(kind) << " in dispatch " << dispatch;
  return 0;
}

std::uint64_t FixtureBytes(const std::vector<ExpectedRecord>& expected,
                           std::size_t first, std::size_t end) {
  std::uint64_t bytes = 0;
  for (std::size_t i = first; i < end; ++i) {
    bytes += sizeof(RecordHeader) + expected[i].payload.size();
  }
  return bytes;
}

void WriteGatedReference(const std::string& path, std::uint64_t last) {
  LogWriter writer{path, "gated", LogWriter::Options{4096, 1, false}};
  writer.start({}, {});
  for (std::uint64_t d = 1; d <= last; ++d) GatedDispatch(writer, d);
  GatedExit(writer, last + 1);
  writer.flush();
}

void ExpectReadBackEquals(const ReadBack& actual, const ReadBack& expected) {
  EXPECT_EQ(actual.gaps, expected.gaps);
  EXPECT_TRUE(actual.damage.clean());
  EXPECT_TRUE(expected.damage.clean());
  ASSERT_EQ(actual.records.size(), expected.records.size());
  for (std::size_t i = 0; i < expected.records.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(std::memcmp(&actual.records[i].header,
                          &expected.records[i].header, sizeof(RecordHeader)),
              0);
    EXPECT_EQ(actual.records[i].payload, expected.records[i].payload);
  }
}

// REQ-CONTRACT-20
TEST_F(LogGapTest, ReadersReturnAGapAndCountIt) {
  const std::string path = Path("gap_source");
  const std::string gapped = Path("gapped");
  // Verify GAP round-trip and CopyWithGap on compressed v9 first.
  const std::vector<ExpectedRecord> v9_expected = WriteFixture(path);
  const std::size_t v9_first = FixtureIndex(v9_expected, 12, EventKind::SEND);
  const std::size_t v9_end = FixtureIndex(v9_expected, 20, EventKind::TIMER);
  ASSERT_EQ(v9_end - v9_first, 9u);
  const LogGap v9_made = CopyWithGap(path, gapped, v9_first, v9_end);
  {
    const ReadBack back = ReadAll(gapped, false);
    ASSERT_EQ(back.records.size(),
              v9_expected.size() - (v9_end - v9_first) + 1);
    EXPECT_EQ(back.gaps, 1u);
    EXPECT_TRUE(back.damage.clean());
    const auto decoded =
        GapOf(back.records[v9_first].header, back.records[v9_first].payload);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(
        0, std::memcmp(&decoded->detail, &v9_made.detail, sizeof(GapRecord)));
  }

  // Exercise exact raw-byte offset damage/truncation on uncompressed v8.
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  const std::size_t first = FixtureIndex(expected, 12, EventKind::SEND);
  const std::size_t end = FixtureIndex(expected, 20, EventKind::TIMER);
  ASSERT_EQ(end - first, 9u);
  const LogGap made = CopyWithGap(path, gapped, first, end);
  const std::size_t gap_offset = FixtureRecordOffset(expected, first);

  {
    const ReadBack back = ReadAll(gapped, false);
    ASSERT_EQ(back.records.size(), expected.size() - (end - first) + 1);
    for (std::size_t i = 0; i < first; ++i) {
      ExpectRecordEquals(expected[i], back.records[i].view());
    }
    const ReadBack::Read& gap = back.records[first];
    EXPECT_EQ(gap.header.kind, static_cast<std::uint16_t>(EventKind::GAP));
    EXPECT_EQ(gap.header.source_id, GAP_SOURCE_ID);
    EXPECT_EQ(gap.header.dispatch_index, 12u);
    EXPECT_EQ(gap.header.event_time_ns, 12'000);
    EXPECT_EQ(gap.header.now_ns, 20'000);
    EXPECT_EQ(gap.header.publish_time_ns, 0);
    EXPECT_EQ(gap.header.sequence, 0u);
    EXPECT_EQ(gap.header.aux, 0u);
    ASSERT_EQ(gap.payload.size(), sizeof(GapRecord));
    const std::optional<LogGap> decoded = GapOf(gap.header, gap.payload);
    ASSERT_TRUE(decoded.has_value());
    ASSERT_TRUE(decoded->detailed);
    EXPECT_EQ(decoded->first_dispatch_index, 12u);
    EXPECT_EQ(decoded->start_ns, 12'000);
    EXPECT_EQ(decoded->resumed_ns, 20'000);
    const GapRecord& detail = decoded->detail;
    EXPECT_EQ(detail.cause, static_cast<std::uint16_t>(GapCause::POOL_FULL));
    EXPECT_EQ(detail.flags, GAP_SPLITS_DISPATCH);
    EXPECT_EQ(detail.reserved, 0u);
    EXPECT_EQ(detail.first_lost_ns, 12'020);
    EXPECT_EQ(detail.last_lost_ns, 19'040);
    EXPECT_EQ(detail.last_dispatch_index, 19u);
    EXPECT_EQ(detail.records, 9u);
    EXPECT_EQ(detail.bytes, FixtureBytes(expected, first, end));
    EXPECT_EQ(detail.dispatches, 7u);
    EXPECT_EQ(detail.sends, 2u);
    EXPECT_EQ(0, std::memcmp(&detail, &made.detail, sizeof(GapRecord)));
    const std::optional<LogGap> from_stored = GapOf(
        gap.header,
        std::span<const std::byte>{gap.payload}.first(gap.header.stored_bytes));
    ASSERT_TRUE(from_stored.has_value());
    EXPECT_EQ(0, std::memcmp(&from_stored->detail, &detail, sizeof(detail)));
    for (std::size_t i = end; i < expected.size(); ++i) {
      ExpectRecordEquals(expected[i], back.records[i - end + first + 1].view());
    }
    EXPECT_EQ(back.gaps, 1u);
    EXPECT_TRUE(back.damage.clean());
    EXPECT_FALSE(
        GapOf(back.records[0].header, back.records[0].payload).has_value());
  }
  const std::string sentence = DescribeGap(made);
  EXPECT_NE(sentence.find("9 records"), std::string::npos) << sentence;
  EXPECT_NE(sentence.find("12 to 19"), std::string::npos) << sentence;

  const LogSummary summary = SummarizeLog(gapped);
  EXPECT_EQ(summary.gaps, 1u);
  EXPECT_EQ(summary.record_count, expected.size() - (end - first) + 1);
  {
    LogReader reader{gapped};
    LogReader::Record record;
    while (reader.next(record)) {
    }
    reader.rewind();
    EXPECT_EQ(reader.gaps(), 0u);
  }

  const std::size_t gap_bytes =
      sizeof(RecordHeader) +
      ReadAll(gapped, false).records[first].header.stored_bytes;
  FlipByte(gapped, gap_offset + sizeof(RecordHeader));
  {
    const ReadBack back = ReadAll(gapped, false);
    EXPECT_EQ(back.gaps, 0u);
    EXPECT_EQ(back.records.size(), expected.size() - (end - first));
    EXPECT_EQ(back.damage.spans, 1u);
    EXPECT_EQ(back.damage.first_offset, gap_offset);
    EXPECT_EQ(back.damage.skipped_bytes, gap_bytes);
    ASSERT_GT(back.records.size(), first);
    ExpectRecordEquals(expected[end], back.records[first].view());
  }

  CopyWithGap(path, gapped, first, end);
  ASSERT_NE(StoredSize(expected[first - 1].payload), 0u);
  FlipByte(gapped,
           FixtureRecordOffset(expected, first - 1) + sizeof(RecordHeader));
  {
    const ReadBack back = ReadAll(gapped, false);
    EXPECT_EQ(back.gaps, 1u);
    EXPECT_EQ(back.damage.spans, 1u);
    ASSERT_GT(back.records.size(), first - 1);
    EXPECT_EQ(back.records[first - 1].header.kind,
              static_cast<std::uint16_t>(EventKind::GAP));
  }

  for (const std::size_t cut : {gap_offset + 20, gap_offset + gap_bytes + 20}) {
    SCOPED_TRACE(cut);
    CopyWithGap(path, gapped, first, end);
    ASSERT_EQ(0, ::truncate(gapped.c_str(), static_cast<off_t>(cut)));
    const bool kept = cut > gap_offset + gap_bytes;
    const ReadBack back = ReadAll(gapped, false);
    EXPECT_EQ(back.records.size(), first + (kept ? 1 : 0));
    EXPECT_EQ(back.gaps, kept ? 1u : 0u);
    EXPECT_EQ(back.damage.tail_bytes, 20u);
  }
}

TEST_F(LogGapTest, CopyWithGapClosesAtTheStopAndKeepsTheExit) {
  const std::string path = Path("gap_end_source");
  const std::string gapped = Path("gap_end");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
  const std::size_t first = FixtureIndex(expected, 40, EventKind::TIMER);
  CopyWithGap(path, gapped, first, expected.size());

  const ReadBack back = ReadAll(gapped, false);
  ASSERT_EQ(back.records.size(), first + 2);
  const ReadBack::Read& gap = back.records[first];
  ASSERT_EQ(gap.header.kind, static_cast<std::uint16_t>(EventKind::GAP));
  EXPECT_EQ(gap.header.now_ns, expected.back().now_ns);
  const std::optional<LogGap> decoded = GapOf(gap.header, gap.payload);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->detail.flags, GAP_CLOSED_AT_FLUSH);
  EXPECT_EQ(decoded->detail.records, expected.size() - 1 - first);
  EXPECT_EQ(decoded->detail.last_dispatch_index, 49u);
  ExpectRecordEquals(expected.back(), back.records.back().view());

  const std::size_t send = FixtureIndex(expected, 12, EventKind::SEND);
  EXPECT_THROW(CopyWithGap(path, gapped, send - 1, send),
               std::invalid_argument);
  EXPECT_THROW(CopyWithGap(path, gapped, first, first), std::invalid_argument);
}

TEST_F(LogBackgroundWriter, RoundTripsThroughTheWriterThread) {
  const std::string path = Path("background_round_trip");
  const std::vector<ExpectedRecord> expected = WriteFixtureWithOptions(
      path, LogWriter::Options{256, 64, /*background=*/true});
  LogReader reader{path};
  ExpectAllRecordsMatch(reader, expected);
  EXPECT_FALSE(reader.truncated());
  EXPECT_EQ(reader.record_count(), expected.size());
}

// REQ-RT-11
TEST_F(LogBackgroundWriter, FullPoolOpensAGapAndHalfAFreePoolResumesIt) {
  const std::string path = Path("full_pool_gap");
  const std::string whole = Path("full_pool_whole");
  const std::string copied = Path("full_pool_copied");
  const std::string copy = Path("full_pool_copy");
  WriteGate gate;
  std::uint64_t second_gap = 0;
  {
    LogWriter writer{path, "gated", GatedOptions(gate)};
    const OpenAtExit open_at_exit{gate};
    writer.start({}, {});
    GatedDispatch(writer, 1);
    writer.flush();
    const std::uint64_t base = gate.entries();
    gate.close();
    for (std::uint64_t d = 2; d <= 65; ++d) GatedDispatch(writer, d);
    EXPECT_FALSE(writer.losing());
    EXPECT_EQ(writer.gaps(), 0u);
    for (std::uint64_t d = 66; d <= 565; ++d) GatedDispatch(writer, d);
    EXPECT_TRUE(writer.losing());
    EXPECT_EQ(writer.gaps(), 1u);
    EXPECT_EQ(writer.lost_records(), 2u * 500);

    ASSERT_TRUE(gate.await_entries(base + 1));
    gate.permit();
    ASSERT_TRUE(gate.await_entries(base + 2));
    GatedTimer(writer, 566);
    EXPECT_TRUE(writer.losing()) << "resumed with one chunk free";
    gate.permit();
    ASSERT_TRUE(gate.await_entries(base + 3));
    GatedSend(writer, 566);
    EXPECT_TRUE(writer.losing()) << "resumed inside a dropped dispatch";
    GatedTimer(writer, 567);
    EXPECT_FALSE(writer.losing());
    EXPECT_EQ(writer.gaps(), 1u);
    EXPECT_EQ(writer.lost_records(), 2u * 501);

    std::size_t taken = 1;
    std::uint64_t d = 567;
    bool sent = false;
    for (std::size_t k = 0; !writer.losing() && k < 1000; ++k) {
      if (sent) {
        GatedTimer(writer, ++d);
      } else {
        GatedSend(writer, d);
      }
      sent = !sent;
      if (!writer.losing()) ++taken;
    }
    EXPECT_EQ(taken, 2 * kGatedPerChunk - 1);
    ASSERT_TRUE(sent) << "the second gap did not open at a SEND";
    second_gap = d;
    EXPECT_EQ(writer.gaps(), 2u);

    gate.open();
    ASSERT_TRUE(gate.await_entries(base + 6));
    GatedDispatch(writer, second_gap + 1);
    EXPECT_FALSE(writer.losing());
    GatedExit(writer, second_gap + 2);
    writer.flush();
    EXPECT_EQ(writer.gaps(), 2u);
    EXPECT_EQ(writer.lost_records(), 2u * 501 + 1);
    EXPECT_FALSE(writer.failed()) << writer.error();
  }

  const ReadBack back = ReadAll(path, false);
  EXPECT_EQ(back.gaps, 2u);
  EXPECT_TRUE(back.damage.clean());
  const std::size_t first = std::size_t{2} * 65;
  ASSERT_GT(back.records.size(), first);
  const std::optional<LogGap> gap =
      GapOf(back.records[first].header, back.records[first].payload);
  ASSERT_TRUE(gap.has_value());
  EXPECT_EQ(gap->first_dispatch_index, 66u);
  EXPECT_EQ(gap->start_ns, 66'000);
  EXPECT_EQ(gap->resumed_ns, 567'010);
  EXPECT_EQ(gap->detail.cause, static_cast<std::uint16_t>(GapCause::POOL_FULL));
  EXPECT_EQ(gap->detail.flags, 0u);
  EXPECT_EQ(gap->detail.first_lost_ns, 66'010);
  EXPECT_EQ(gap->detail.last_lost_ns, 566'010);
  EXPECT_EQ(gap->detail.last_dispatch_index, 566u);
  EXPECT_EQ(gap->detail.records, 1002u);
  EXPECT_EQ(gap->detail.bytes, 1002u * (sizeof(RecordHeader) + 64));
  EXPECT_EQ(gap->detail.dispatches, 501u);
  EXPECT_EQ(gap->detail.sends, 501u);

  WriteGatedReference(whole, second_gap + 1);
  const std::size_t split_send = 2 * (second_gap - 1) + 1;
  const LogGap second = CopyWithGap(whole, copied, split_send, split_send + 1);
  EXPECT_EQ(second.detail.flags, GAP_SPLITS_DISPATCH);
  CopyWithGap(copied, copy, first, std::size_t{2} * 566);
  ExpectReadBackEquals(ReadAll(path, false), ReadAll(copy, false));
}

// REQ-RT-11
TEST_F(LogBackgroundWriter, AnOddPoolResumesWithHalfOfItRoundedUpFree) {
  const std::string path = Path("odd_pool");
  WriteGate gate;
  LogWriter writer{path, "gated", GatedOptions(gate, 3)};
  const OpenAtExit open_at_exit{gate};
  writer.start({}, {});
  GatedDispatch(writer, 1);
  writer.flush();
  const std::uint64_t base = gate.entries();
  gate.close();
  for (std::uint64_t d = 2; d <= 50; ++d) GatedDispatch(writer, d);
  ASSERT_TRUE(writer.losing());
  ASSERT_TRUE(gate.await_entries(base + 1));
  gate.permit();
  ASSERT_TRUE(gate.await_entries(base + 2));
  GatedDispatch(writer, 51);
  EXPECT_TRUE(writer.losing()) << "resumed with one chunk of three free";
  gate.permit();
  ASSERT_TRUE(gate.await_entries(base + 3));
  GatedDispatch(writer, 52);
  EXPECT_FALSE(writer.losing());
  EXPECT_EQ(writer.gaps(), 1u);
}

// REQ-OPS-44
TEST_F(LogBackgroundWriter, FlushOrDestructionClosesAnOpenGapAndKeepsTheExit) {
  for (const bool with_exit : {true, false}) {
    for (const bool flush : {true, false}) {
      const std::string tag = std::string{flush ? "flush" : "destruction"} +
                              (with_exit ? "_with_exit" : "_without_exit");
      SCOPED_TRACE(tag);
      const std::string path = Path("closed_gap_" + tag);
      const std::string whole = Path("closed_gap_whole_" + tag);
      const std::string copy = Path("closed_gap_copy_" + tag);
      WriteGate gate;
      {
        LogWriter writer{path, "gated", GatedOptions(gate)};
        const OpenAtExit open_at_exit{gate};
        writer.start({}, {});
        GatedDispatch(writer, 1);
        writer.flush();
        gate.close();
        for (std::uint64_t d = 2; d <= 70; ++d) GatedDispatch(writer, d);
        if (with_exit) GatedExit(writer, 71);
        EXPECT_TRUE(writer.losing());
        gate.open();
        if (flush) {
          writer.flush();
          EXPECT_FALSE(writer.losing());
          const auto size = FileSize(path);
          writer.flush();
          EXPECT_EQ(FileSize(path), size);
        }
      }
      const ReadBack back = ReadAll(path, false);
      ASSERT_EQ(back.records.size(), 2u * 65 + (with_exit ? 2u : 1u));
      EXPECT_EQ(back.gaps, 1u);
      EXPECT_TRUE(back.damage.clean());
      const ReadBack::Read& read = back.records[std::size_t{2} * 65];
      const std::optional<LogGap> gap = GapOf(read.header, read.payload);
      ASSERT_TRUE(gap.has_value());
      EXPECT_EQ(gap->detail.flags, GAP_CLOSED_AT_FLUSH);
      EXPECT_EQ(gap->detail.records, 2u * 5);
      if (with_exit) {
        EXPECT_EQ(gap->resumed_ns, 71'010);
        EXPECT_EQ(back.records.back().header.kind,
                  static_cast<std::uint16_t>(EventKind::EXIT));
        WriteGatedReference(whole, 70);
        CopyWithGap(whole, copy, std::size_t{2} * 65, std::size_t{2} * 70 + 1);
        ExpectReadBackEquals(ReadAll(path, false), ReadAll(copy, false));
      } else {
        EXPECT_EQ(gap->resumed_ns, 70'010);
        EXPECT_EQ(gap->resumed_ns, gap->detail.last_lost_ns);
        EXPECT_EQ(back.records.back().header.kind,
                  static_cast<std::uint16_t>(EventKind::GAP));
      }
    }
  }
}

// REQ-RT-11 REQ-OPS-13 REQ-OPS-14
TEST_F(LogBackgroundWriter,
       SingleChunkPoolKeepsHeldExitAcrossStopSegmentRotation) {
  for (const bool call_flush : {true, false}) {
    SCOPED_TRACE(call_flush ? "flush" : "destruction");
    const std::string path = Path(call_flush ? "single_chunk_rot_exit_flush"
                                             : "single_chunk_rot_exit");
    const std::uint64_t cap = 2 * (sizeof(FileHeader) + 160);
    {
      LogWriter::Options options{512, /*chunk_count=*/1, /*background=*/true,
                                 cap};
      // Uncompressed mode exercises producer-side byte-cap segment rotation
      // between the closing GAP and held EXIT on a 1-chunk pool.
      options.compress = false;
      options.write_interval = std::chrono::hours{24 * 365 * 100};
      options.sync_interval = std::chrono::hours{1};
      LogWriter writer{path, "single_chunk_rot_exit", options};
      writer.start({}, {});

      Context drop_ctx{};
      drop_ctx.kind = EventKind::TIMER;
      drop_ctx.dispatch_index = 1;
      drop_ctx.event_time = MonotonicTime::from_nanos(1000);
      drop_ctx.now = MonotonicTime::from_nanos(1010);
      writer.dispatch(drop_ctx, MakePayload(1024, 1));
      ASSERT_TRUE(writer.losing());
      ASSERT_EQ(writer.gaps(), 1u);

      Context exit_ctx{};
      exit_ctx.kind = EventKind::EXIT;
      exit_ctx.dispatch_index = 2;
      exit_ctx.event_time = MonotonicTime::from_nanos(2000);
      exit_ctx.now = MonotonicTime::from_nanos(2010);
      writer.finish(exit_ctx);
      EXPECT_TRUE(writer.losing());

      if (call_flush) {
        writer.flush();
        EXPECT_FALSE(writer.losing());
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
    }

    const std::vector<std::string> segments = LogSegmentFiles(path);
    ASSERT_EQ(segments.size(), 2u);
    std::vector<ReadBack::Read> all_records;
    for (const std::string& file : segments) {
      const ReadBack back = ReadAll(file, false);
      EXPECT_TRUE(back.damage.clean()) << file;
      all_records.insert(all_records.end(), back.records.begin(),
                         back.records.end());
    }
    ASSERT_EQ(all_records.size(), 2u);
    const std::optional<LogGap> gap =
        GapOf(all_records[0].header, all_records[0].payload);
    ASSERT_TRUE(gap.has_value());
    EXPECT_EQ(gap->detail.cause,
              static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE));
    EXPECT_EQ(gap->detail.flags, GAP_CLOSED_AT_FLUSH);
    EXPECT_EQ(gap->detail.records, 1u);
    EXPECT_EQ(gap->resumed_ns, 2010);
    EXPECT_EQ(all_records[1].header.kind,
              static_cast<std::uint16_t>(EventKind::EXIT));
    EXPECT_EQ(all_records[1].header.dispatch_index, 2u);
    EXPECT_EQ(all_records[1].header.now_ns, 2010);
  }
}

// REQ-RT-11 REQ-OPS-44
TEST_F(LogBackgroundWriter, ProducerNeverWaitsForTheLogFile) {
  const std::string path = Path("unopened_fifo");
  ASSERT_EQ(::mkfifo(path.c_str(), 0600), 0);
  std::optional<LogWriter> writer;
  std::promise<void> recorded;
  std::thread producer{[&] {
    writer.emplace(path, "unopened", LogWriter::Options{4096, 2, true}, 9);
    writer->start(MakeManifest(), MonotonicTime::from_nanos(42));
    for (std::uint64_t i = 1; i <= 3; ++i) {
      DispatchSimple(*writer, i, 16, static_cast<int>(i));
    }
    recorded.set_value();
  }};
  const bool waited =
      recorded.get_future().wait_for(std::chrono::seconds{10}) !=
      std::future_status::ready;

  std::vector<std::byte> bytes;
  int consumer_open_errno = 0;
  int consumer_read_errno = 0;
  std::atomic<bool> stop_consumer{false};
  std::atomic<bool> consumer_done{false};
  std::thread consumer{[&] {
    struct DoneGuard {
      std::atomic<bool>& done;
      ~DoneGuard() { done.store(true, std::memory_order_release); }
    } done_guard{consumer_done};
    if (stop_consumer.load(std::memory_order_acquire)) return;
    int fd = -1;
    do {
      fd = ::open(path.c_str(), O_RDONLY);
    } while (fd < 0 && errno == EINTR);
    if (fd < 0) {
      consumer_open_errno = errno;
      return;
    }
    std::byte buffer[4096];
    for (;;) {
      const auto n = ::read(fd, buffer, sizeof(buffer));
      if (n < 0) {
        if (errno == EINTR) continue;
        consumer_read_errno = errno;
        break;
      }
      if (n == 0) break;
      bytes.insert(bytes.end(), buffer, buffer + n);
    }
    ::close(fd);
  }};
  producer.join();
  EXPECT_FALSE(waited) << "the producer blocked until the log file opened";
  writer->flush();
  const std::string writer_error = writer->error();
  writer.reset();
  stop_consumer.store(true, std::memory_order_release);
  while (!consumer_done.load(std::memory_order_acquire)) {
    const int wake_fd = ::open(path.c_str(), O_WRONLY | O_NONBLOCK);
    if (wake_fd >= 0) ::close(wake_fd);
    std::this_thread::yield();
  }
  consumer.join();
  EXPECT_EQ(consumer_open_errno, 0)
      << std::strerror(consumer_open_errno) << "; writer: " << writer_error;
  EXPECT_EQ(consumer_read_errno, 0)
      << std::strerror(consumer_read_errno) << "; writer: " << writer_error;
  ASSERT_FALSE(bytes.empty()) << "no bytes read; writer: " << writer_error;

  const std::string copy = Path("unopened_copy");
  {
    std::ofstream out{copy, std::ios::binary};
    out.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
  }
  LogReader reader{copy};
  EXPECT_EQ(reader.session_id(), 9u);
  EXPECT_EQ(reader.start_time().nanos(), 42);
  EXPECT_EQ(reader.manifest().size(), MakeManifest().size());
  LogReader::Record record{};
  for (std::uint64_t i = 1; i <= 3; ++i) {
    ASSERT_TRUE(reader.next(record));
    EXPECT_EQ(record.header.dispatch_index, i);
  }
  EXPECT_FALSE(reader.next(record));
  EXPECT_FALSE(reader.truncated());
}

// REQ-RT-11 REQ-OPS-44
TEST_F(LogBackgroundWriter, OpenRetriesEintr) {
  const std::string path = Path("open_retries_eintr");
  std::atomic<int> open_calls{0};
  {
    LogWriter::Options options{4096, 2, /*background=*/true};
    options.sink_ops.open = [&](const char* p, int flags, mode_t mode) {
      if (open_calls.fetch_add(1, std::memory_order_relaxed) == 0) {
        errno = EINTR;
        return -1;
      }
      return (flags & O_CREAT) != 0 ? ::open(p, flags, mode) : ::open(p, flags);
    };
    LogWriter writer{path, "open_eintr", std::move(options), 11};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(77));
    DispatchSimple(writer, 1, 16, 1);
    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
  }
  EXPECT_EQ(open_calls.load(), 2);
  LogReader reader{path};
  EXPECT_EQ(reader.session_id(), 11u);
  LogReader::Record record{};
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.header.dispatch_index, 1u);
  EXPECT_FALSE(reader.next(record));
}

struct Step {
  EventKind kind;
  std::uint64_t dispatch;
  std::size_t bytes;
};

void RecordStep(LogWriter& writer, const Step& step, std::size_t k) {
  const auto at = static_cast<std::int64_t>(step.dispatch) * 1000;
  Context context{};
  context.kind = step.kind;
  context.source_id = 1;
  context.dispatch_index = step.dispatch;
  context.event_time = MonotonicTime::from_nanos(at);
  context.now =
      MonotonicTime::from_nanos(at + 10 * static_cast<std::int64_t>(k));
  if (step.kind == EventKind::MESSAGE) {
    context.publish_time = MonotonicTime::from_nanos(at - 500);
  }
  context.sequence = k;
  const std::vector<std::byte> payload =
      MakePayload(step.bytes, static_cast<int>(k) + 1);
  switch (step.kind) {
    case EventKind::SEND:
      writer.send(context, 2, payload, 0, k);
      break;
    case EventKind::EXIT:
      writer.finish(context);
      break;
    default:
      writer.dispatch(context, payload);
      break;
  }
}

// REQ-RT-11
TEST_F(LogGapTest, OversizedRecordOpensAGapTheNextDispatchCloses) {
  constexpr std::size_t kBuffer = 512;
  constexpr std::size_t kOversized = 1024;
  struct Row {
    const char* name;
    std::vector<Step> steps;
    std::size_t first;
    std::size_t end;
    std::uint16_t flags;
    std::uint64_t dispatches;
    std::uint64_t sends;
    std::int64_t start_ns;
  };
  const Row rows[] = {
      {"starts_a_dispatch",
       {{EventKind::TIMER, 1, 20},
        {EventKind::SEND, 1, 20},
        {EventKind::MESSAGE, 2, kOversized},
        {EventKind::SEND, 2, 20},
        {EventKind::MESSAGE, 3, 20},
        {EventKind::SEND, 3, 20},
        {EventKind::EXIT, 4, 0}},
       2,
       4,
       0,
       1,
       1,
       1500},
      {"splits_a_dispatch",
       {{EventKind::TIMER, 1, 20},
        {EventKind::SEND, 1, 20},
        {EventKind::MESSAGE, 2, 20},
        {EventKind::SEND, 2, kOversized},
        {EventKind::SEND, 2, 20},
        {EventKind::TIMER, 3, 20},
        {EventKind::EXIT, 4, 0}},
       3,
       5,
       GAP_SPLITS_DISPATCH,
       0,
       2,
       2000},
      {"no_dispatch",
       {{EventKind::SEND, 0, 20},
        {EventKind::SEND, 0, kOversized},
        {EventKind::SEND, 0, 20},
        {EventKind::SEND, 0, 20}},
       1,
       2,
       0,
       0,
       1,
       0},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    const std::string path = Path(std::string{"oversized_"} + row.name);
    const std::string whole = Path(std::string{"whole_"} + row.name);
    const std::string copy = Path(std::string{"copy_"} + row.name);
    {
      LogWriter writer{path, "oversized", kBuffer};
      writer.start({}, {});
      for (std::size_t k = 0; k < row.steps.size(); ++k) {
        RecordStep(writer, row.steps[k], k);
        EXPECT_EQ(writer.losing(), k >= row.first && k < row.end)
            << "after step " << k;
        EXPECT_EQ(writer.incomplete(), k >= row.first) << "after step " << k;
      }
      writer.flush();
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_EQ(writer.lost_records(), row.end - row.first);
      EXPECT_FALSE(writer.failed()) << writer.error();
      EXPECT_FALSE(writer.capture_stopped());
    }

    const ReadBack back = ReadAll(path, false);
    ASSERT_EQ(back.records.size(),
              row.steps.size() - (row.end - row.first) + 1);
    EXPECT_EQ(back.gaps, 1u);
    for (std::size_t i = 0; i < back.records.size(); ++i) {
      if (i == row.first) continue;
      const std::size_t step = i < row.first ? i : i - 1 + row.end - row.first;
      EXPECT_EQ(back.records[i].header.kind,
                static_cast<std::uint16_t>(row.steps[step].kind))
          << "record " << i;
      EXPECT_EQ(back.records[i].header.dispatch_index, row.steps[step].dispatch)
          << "record " << i;
    }
    const ReadBack::Read& read = back.records[row.first];
    const std::optional<LogGap> gap = GapOf(read.header, read.payload);
    ASSERT_TRUE(gap.has_value());
    ASSERT_TRUE(gap->detailed);
    const auto now_of = [&](std::size_t k) {
      return static_cast<std::int64_t>(row.steps[k].dispatch) * 1000 +
             10 * static_cast<std::int64_t>(k);
    };
    EXPECT_EQ(gap->first_dispatch_index, row.steps[row.first].dispatch);
    EXPECT_EQ(gap->start_ns, row.start_ns);
    EXPECT_EQ(gap->resumed_ns, now_of(row.end));
    const GapRecord& detail = gap->detail;
    EXPECT_EQ(detail.cause,
              static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE));
    EXPECT_EQ(detail.flags, row.flags);
    EXPECT_EQ(detail.first_lost_ns, now_of(row.first));
    EXPECT_EQ(detail.last_lost_ns, now_of(row.end - 1));
    EXPECT_EQ(detail.last_dispatch_index, row.steps[row.end - 1].dispatch);
    EXPECT_EQ(detail.records, row.end - row.first);
    std::uint64_t bytes = 0;
    for (std::size_t k = row.first; k < row.end; ++k) {
      bytes += sizeof(RecordHeader) + row.steps[k].bytes;
    }
    EXPECT_EQ(detail.bytes, bytes);
    EXPECT_EQ(detail.dispatches, row.dispatches);
    EXPECT_EQ(detail.sends, row.sends);

    {
      LogWriter writer{whole, "oversized", 4 * kOversized};
      writer.start({}, {});
      for (std::size_t k = 0; k < row.steps.size(); ++k) {
        RecordStep(writer, row.steps[k], k);
      }
      writer.flush();
      ASSERT_EQ(writer.gaps(), 0u);
    }
    const LogGap made = CopyWithGap(whole, copy, row.first, row.end);
    ReadBack copy_back = ReadAll(copy, false);
    ASSERT_LT(row.first, copy_back.records.size());
    GapRecord patched_detail = made.detail;
    patched_detail.cause =
        static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE);
    const auto patched_stored =
        SealRecord(copy_back.records[row.first].header,
                   std::span<const std::byte>{
                       reinterpret_cast<const std::byte*>(&patched_detail),
                       sizeof(patched_detail)});
    copy_back.records[row.first].payload.assign(sizeof(GapRecord),
                                                std::byte{0});
    std::memcpy(copy_back.records[row.first].payload.data(),
                patched_stored.data(), patched_stored.size());
    ExpectReadBackEquals(ReadAll(path, false), copy_back);
  }
}

// REQ-OPS-52
TEST_F(LogGapTest, OpeningAGapSetsTheGapFlagAtOnceOnlyInItsOwnRow) {
  constexpr std::uint32_t kOther = 1u << 3;
  constexpr std::uint32_t kGap = 1u << 14;
  constexpr std::uint64_t kClaimed = 5;
  struct Row {
    const char* name;
    std::uint64_t generation_at_gap;
    std::uint32_t flags_after;
  };
  for (const Row& row : {Row{"its own row", kClaimed, kOther | kGap},
                         Row{"claimed again", kClaimed + 1, kOther}}) {
    SCOPED_TRACE(row.name);
    std::atomic<std::uint32_t> flags{kOther};
    std::atomic<std::uint64_t> generation{kClaimed};
    LogWriter::Options options;
    options.chunk_bytes = 512;
    options.chunk_count = 1;
    options.background = false;
    options.gap_flags = {.flags = &flags,
                         .bit = kGap,
                         .owner = &generation,
                         .expected = kClaimed};
    LogWriter writer{Path("gap_flag"), "gap_flag", options};
    writer.start({}, {});
    RecordStep(writer, {EventKind::TIMER, 1, 20}, 0);
    RecordStep(writer, {EventKind::SEND, 1, 20}, 1);
    EXPECT_EQ(flags.load(), kOther) << "set before any record was dropped";
    generation.store(row.generation_at_gap);
    RecordStep(writer, {EventKind::SEND, 1, 1024}, 2);
    ASSERT_TRUE(writer.losing());
    EXPECT_EQ(flags.load(), row.flags_after);
    writer.flush();
  }
}

TEST_F(LogBackgroundWriter, RepeatedFlushReusesChunksInOrder) {
  const std::string path = Path("reuse_chunks");
  {
    LogWriter writer{path, "reuse", LogWriter::Options{256, 4, true}};
    writer.start({}, {});
    for (std::uint64_t batch = 0; batch < 20; ++batch) {
      for (std::uint64_t i = 0; i < 8; ++i) {
        DispatchSimple(writer, batch * 8 + i + 1, 16, static_cast<int>(i));
      }
      writer.flush();
      ASSERT_FALSE(writer.failed()) << writer.error();
    }
  }
  LogReader reader{path};
  LogReader::Record record{};
  for (std::uint64_t i = 1; i <= 160; ++i) {
    ASSERT_TRUE(reader.next(record));
    EXPECT_EQ(record.header.dispatch_index, i);
    EXPECT_EQ(record.payload.size(), 16);
  }
  EXPECT_FALSE(reader.next(record));
}

// REQ-OPS-44
TEST_F(LogBackgroundWriter, StopAfterTheWritersHandOffCheckKeepsTheLastChunk) {
  const std::string path = Path("stop_after_check");
  constexpr std::uint64_t kRecords = 5;
  const std::vector<std::byte> payload(16, std::byte{0x5a});
  std::atomic<bool> holding{false};
  {
    LogWriter::Options options{4096, 3, /*background=*/true};
    options.write_interval = std::chrono::hours{24 * 365 * 100};
    options.sync_interval = std::chrono::hours{1};
    options.before_stop_check = [&](const std::atomic<bool>& stopping) {
      holding.store(true);
      while (!stopping.load()) std::this_thread::yield();
    };
    LogWriter writer{path, "stop_after_check", options};
    writer.start({}, {});
    while (!holding.load()) std::this_thread::yield();
    for (std::uint64_t i = 1; i <= kRecords; ++i) {
      Context context{};
      context.dispatch_index = i;
      writer.dispatch(context, payload);
    }
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  LogReader reader{path};
  LogReader::Record record{};
  std::uint64_t read = 0;
  while (reader.next(record)) ASSERT_EQ(record.header.dispatch_index, ++read);
  EXPECT_EQ(read, kRecords);
}

// REQ-RT-10
TEST_F(LogBackgroundWriter, WriterThreadRunsAsBackground) {
  const std::string path = Path("writer_background");
  std::atomic<bool> observed{false};
  std::atomic<bool> is_background{false};
  {
    LogWriter::Options options{};
    options.before_write = [&] {
      is_background.store(process::ThreadIsBackground(),
                          std::memory_order_relaxed);
      observed.store(true, std::memory_order_release);
    };
    LogWriter writer{path, "background_check", options};
    writer.start({}, {});
    DispatchSimple(writer, 1, 16, 1);
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  EXPECT_TRUE(observed.load(std::memory_order_acquire));
  EXPECT_TRUE(is_background.load(std::memory_order_relaxed));
}

#if defined(__linux__)
TEST_F(LogBackgroundWriter, WriterLeavesTheRealtimePolicyOfItsCreator) {
  const std::string path = Path("writer_policy");
  bool realtime = false;
  int writer_policy = -1;
  std::thread creator{[&] {
    sched_param fifo{};
    fifo.sched_priority = ::sched_get_priority_min(SCHED_FIFO);
    realtime =
        ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &fifo) == 0;
    if (!realtime) return;
    const std::set<pid_t> before = ThreadIds();
    LogWriter writer{path, "policy", LogWriter::Options{}};
    writer.start({}, {});
    DispatchSimple(writer, 1, 16, 1);
    writer.flush();
    const pid_t id = NewThread(before);
    if (id != 0) writer_policy = ::sched_getscheduler(id);
  }};
  creator.join();
  if (!realtime) GTEST_SKIP() << "SCHED_FIFO refused; cannot test inheritance";
  EXPECT_EQ(writer_policy, SCHED_OTHER);
}
#endif

// REQ-RT-11, REQ-CONTRACT-20: DEFAULT_CHUNK_COUNT is 8 (2 MiB pool), and
// deferred background CRC-32 sealing (PrepareRecord + SealChunkRecords)
// produces bit-identical on-disk bytes to synchronous SealRecord across
// word-boundary trailing-zero payloads and pre-start records.
TEST_F(LogBackgroundWriter, DeferredSealingMatchesSyncAndDefaultPoolIsEight) {
  EXPECT_EQ(DEFAULT_CHUNK_COUNT, 8u);

  // Verify word-wide TrimmedPayloadBytes + PrepareRecord + SealChunkRecords
  // matches SealRecord across 0..64 B payloads with varied trailing zeros.
  for (const std::size_t len :
       {std::size_t{0}, std::size_t{1}, std::size_t{7}, std::size_t{8},
        std::size_t{9}, std::size_t{15}, std::size_t{16}, std::size_t{17},
        std::size_t{64}}) {
    for (const std::size_t non_zero :
         {std::size_t{0}, std::size_t{1}, len / 2, len}) {
      if (non_zero > len) continue;
      std::vector<std::byte> payload(len, std::byte{0});
      for (std::size_t i = 0; i < non_zero; ++i) {
        payload[i] = static_cast<std::byte>((i % 251) + 1);
      }
      RecordHeader direct_hdr{};
      direct_hdr.kind = static_cast<std::uint16_t>(EventKind::MESSAGE);
      direct_hdr.dispatch_index = len * 100 + non_zero;
      const auto direct_stored = SealRecord(direct_hdr, payload);

      RecordHeader deferred_hdr{};
      deferred_hdr.kind = static_cast<std::uint16_t>(EventKind::MESSAGE);
      deferred_hdr.dispatch_index = len * 100 + non_zero;
      const auto deferred_stored = PrepareRecord(deferred_hdr, payload);
      ASSERT_EQ(deferred_stored.size(), direct_stored.size());
      EXPECT_EQ(deferred_hdr.crc32, 0u);

      std::vector<std::byte> chunk(sizeof(RecordHeader) +
                                   deferred_stored.size());
      std::memcpy(chunk.data(), &deferred_hdr, sizeof(RecordHeader));
      if (!deferred_stored.empty()) {
        std::memcpy(chunk.data() + sizeof(RecordHeader), deferred_stored.data(),
                    deferred_stored.size());
      }
      SealChunkRecords(chunk);
      RecordHeader sealed_hdr{};
      std::memcpy(&sealed_hdr, chunk.data(), sizeof(RecordHeader));
      EXPECT_EQ(sealed_hdr.magic, direct_hdr.magic);
      EXPECT_EQ(sealed_hdr.payload_bytes, direct_hdr.payload_bytes);
      EXPECT_EQ(sealed_hdr.stored_bytes, direct_hdr.stored_bytes);
      EXPECT_EQ(sealed_hdr.crc32, direct_hdr.crc32);
    }
  }

  // Background and synchronous writers produce bit-identical record bytes,
  // including pre-start records and trailing-zero-trimmed payloads.
  const std::string sync_path = Path("deferred_seal_sync");
  const std::string bg_path = Path("deferred_seal_bg");
  const auto write_run = [](const std::string& path, bool background) {
    LogWriter writer{path, "seal_parity",
                     LogWriter::Options{512, 64, background}};
    // Pre-start record exercises pre_start_sync sealing in sync mode.
    Context pre{};
    pre.kind = EventKind::SEND;
    pre.dispatch_index = 0;
    pre.now = MonotonicTime::from_nanos(50);
    std::vector<std::byte> pre_payload(48, std::byte{0});
    pre_payload[0] = std::byte{0x42};
    pre_payload[11] = std::byte{0x7E};
    writer.send(pre, 1, pre_payload, 0, 1);

    writer.start({}, MonotonicTime::from_nanos(100));
    for (std::uint64_t i = 1; i <= 20; ++i) {
      Context ctx{};
      ctx.kind = EventKind::MESSAGE;
      ctx.source_id = 1;
      ctx.dispatch_index = i;
      ctx.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(i) * 1000);
      ctx.now =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(i) * 1000 + 5);
      std::vector<std::byte> payload(64, std::byte{0});
      if (i % 3 != 0) {
        payload[0] = static_cast<std::byte>(i);
        payload[i % 32] = static_cast<std::byte>(i + 1);
      }
      writer.dispatch(ctx, payload);
    }
    Context exit_ctx{};
    exit_ctx.kind = EventKind::EXIT;
    exit_ctx.dispatch_index = 21;
    exit_ctx.now = MonotonicTime::from_nanos(25'000);
    writer.finish(exit_ctx);
    writer.flush();
    EXPECT_EQ(writer.gaps(), 0u);
    EXPECT_FALSE(writer.failed()) << writer.error();
  };
  write_run(sync_path, false);
  write_run(bg_path, true);
  EXPECT_EQ(RecordBytes(bg_path), RecordBytes(sync_path));
  const ReadBack back = ReadAll(bg_path, false);
  EXPECT_TRUE(back.damage.clean());
  EXPECT_EQ(back.records.size(), 22u);
}

}  // namespace
}  // namespace talos::event::log
