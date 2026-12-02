// The event log's cases that wait on the background writer's own clock
// (write_interval, sync_interval) or on a write completing, which no test
// hook reports: the integration lane (docs/TESTING.md §2). The rest of the
// log's tests are log_test.cc.

#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <future>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"

namespace talos::event::log {
namespace {

using log_test::CloseLogDescriptor;
using log_test::GatedDispatch;
using log_test::GatedExit;
using log_test::GatedOptions;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::OpenAtExit;
using log_test::ReadAll;
using log_test::ReadBack;
using log_test::RecordsOffset;
using log_test::TempPath;
using log_test::WriteGate;

// A periodic sync interval short enough that a test waiting for one finishes
// in milliseconds, and still long against one write and fsync.
constexpr auto kShortSyncInterval = std::chrono::milliseconds{10};

LogWriter::Options ShortSyncOptions() {
  LogWriter::Options options{4096, 2, /*background=*/true};
  options.sync_interval = kShortSyncInterval;
  return options;
}

// Polls `done` until it holds. The deadline only bounds a hang
// (docs/TESTING.md §6.3); no test asserts how long a wait took.
template <typename Done>
bool Eventually(Done done) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds{10};
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  return true;
}

TEST(LogBackgroundWriter, IdlePartialChunkReachesFileAndIsNotDuplicated) {
  const auto path = TempPath("periodic_partial");
  {
    LogWriter writer{path, "periodic", ShortSyncOptions()};
    writer.start({}, {});
    for (std::uint64_t i = 1; i <= 2; ++i) {
      Context context{};
      context.dispatch_index = i;
      writer.dispatch(context, MakePayload(16, static_cast<int>(i)));
      // No further producer activity and no flush: the worker must write the
      // committed prefix of a chunk that is nowhere near full.
      struct stat status {};
      const auto expected = static_cast<off_t>(sizeof(FileHeader) +
                                               i * (sizeof(RecordHeader) + 16));
      // The writer thread creates the file, so it may not exist yet.
      EXPECT_TRUE(Eventually([&] {
        return ::stat(path.c_str(), &status) == 0 && status.st_size >= expected;
      }));
      // Every periodic pass since has written nothing again.
      ASSERT_EQ(status.st_size, expected);
      ASSERT_FALSE(writer.failed()) << writer.error();
    }
    // Destruction must write the remaining suffix, not repeat either prefix.
    Context context{};
    context.dispatch_index = 3;
    writer.dispatch(context, MakePayload(16, 3));
  }
  LogReader reader{path};
  LogReader::Record record{};
  for (std::uint64_t i = 1; i <= 3; ++i) {
    ASSERT_TRUE(reader.next(record));
    EXPECT_EQ(record.header.dispatch_index, i);
    const auto expected = MakePayload(16, static_cast<int>(i));
    EXPECT_TRUE(std::equal(record.payload.begin(), record.payload.end(),
                           expected.begin(), expected.end()));
  }
  EXPECT_FALSE(reader.next(record));
  EXPECT_FALSE(reader.truncated());
  ::unlink(path.c_str());
}

TEST(LogDurability, IdleBackgroundWriterFsyncsWithoutExplicitFlush) {
  const auto path = TempPath("periodic_sync_closed");
  {
    LogWriter writer{path, "periodic_sync", ShortSyncOptions()};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    ASSERT_TRUE(CloseLogDescriptor(path));
    EXPECT_TRUE(Eventually([&] { return writer.failed(); }));
  }
  ::unlink(path.c_str());
}

// A 2-chunk pool must never emit consecutive GAP records with zero non-GAP
// records between them: start() sizes chunks to fit GAP + the largest manifest
// record, and append() refuses to emit a GAP unless both GAP and the resuming
// record can be taken without exhausting the pool between them (whether due to
// chunk space or a segment rotation boundary).
// REQ-RT-11
TEST(LogBackgroundWriter,
     TwoChunkPoolNeverEmitsConsecutiveGapsWithZeroDataRecords) {
  const auto assert_no_consecutive_gaps = [](const std::string& log_path) {
    bool prev_gap = false;
    std::size_t gap_count = 0;
    for (const std::string& file : LogSegmentFiles(log_path)) {
      LogReader reader{file};
      LogReader::Record record{};
      while (reader.next(record)) {
        const bool is_gap =
            record.header.kind == static_cast<std::uint16_t>(EventKind::GAP);
        EXPECT_FALSE(prev_gap && is_gap)
            << "consecutive GAP records with zero data records between them in "
            << file;
        if (is_gap) ++gap_count;
        prev_gap = is_gap;
      }
    }
    return gap_count;
  };

  {
    SCOPED_TRACE("manifested message with tight chunk_bytes and chunk_count=2");
    const std::string path = TempPath("two_chunk_manifest_gap");
    WriteGate gate;
    constexpr std::size_t kPayload = 200;
    Manifest manifest = MakeManifest();
    manifest[0].message_bytes = kPayload;
    {
      LogWriter::Options options{256, 2, /*background=*/true};
      options.write_interval = std::chrono::hours{24 * 365 * 100};
      options.sync_interval = std::chrono::hours{1};
      options.before_write = gate.hook();
      LogWriter writer{path, "two_chunk_manifest", options};
      const OpenAtExit open_at_exit{gate};
      writer.start(manifest, {});
      Context context{};
      context.dispatch_index = 1;
      writer.dispatch(context, MakePayload(kPayload, 1));
      writer.flush();
      const std::uint64_t base = gate.entries();
      gate.close();

      // Fill both chunks and open a gap while the writer is blocked.
      std::uint64_t d = 2;
      while (!writer.losing() && d < 200) {
        context.dispatch_index = d;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
        ++d;
      }
      ASSERT_TRUE(writer.losing());
      ASSERT_EQ(writer.gaps(), 1u);
      ASSERT_TRUE(gate.await_entries(base + 1));

      // Free exactly 1 of 2 chunks (room_to_resume() is true for pool size 2).
      gate.permit();
      ASSERT_TRUE(gate.await_entries(base + 2));

      // Dispatching a manifested 200-byte record must fit with GAP in that 1
      // chunk, resuming cleanly without opening a second gap.
      context.dispatch_index = d;
      context.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
      context.now = context.event_time;
      writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
      EXPECT_FALSE(writer.losing());
      EXPECT_EQ(writer.gaps(), 1u);

      gate.open();
      writer.flush();
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_EQ(assert_no_consecutive_gaps(path), 1u);
    ::unlink(path.c_str());
  }

  {
    SCOPED_TRACE(
        "unmanifested record larger than chunk_bytes - GAP_RECORD_BYTES");
    const std::string path = TempPath("two_chunk_unmanifest_gap");
    WriteGate gate;
    // Empty manifest -> start() sizes chunks to max(256, 256) = 256.
    // A 160-byte payload gives record_total = 224 <= 256, but
    // GAP(128) + 224 = 352 > 256 so GAP and R cannot share a chunk.
    constexpr std::size_t kPayload = 160;
    {
      LogWriter::Options options{256, 2, /*background=*/true};
      options.write_interval = std::chrono::hours{24 * 365 * 100};
      options.sync_interval = std::chrono::hours{1};
      options.before_write = gate.hook();
      LogWriter writer{path, "two_chunk_unmanifest", options};
      const OpenAtExit open_at_exit{gate};
      writer.start({}, {});
      Context context{};
      context.dispatch_index = 1;
      writer.dispatch(context, MakePayload(kPayload, 1));
      writer.flush();
      const std::uint64_t base = gate.entries();
      gate.close();

      std::uint64_t d = 2;
      while (!writer.losing() && d < 200) {
        context.dispatch_index = d;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
        ++d;
      }
      ASSERT_TRUE(writer.losing());
      ASSERT_EQ(writer.gaps(), 1u);
      ASSERT_TRUE(gate.await_entries(base + 1));

      // Free 1 of 2 chunks: GAP + R cannot share one chunk and only 1 chunk is
      // free, so append() must keep the gap open rather than emitting a
      // GAP-only chunk and immediately reopening gap #2.
      gate.permit();
      ASSERT_TRUE(gate.await_entries(base + 2));
      context.dispatch_index = d++;
      context.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
      context.now = context.event_time;
      writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
      EXPECT_TRUE(writer.losing());
      EXPECT_EQ(writer.gaps(), 1u);

      // Once both chunks are free, GAP takes chunk 0 and R takes chunk 1.
      gate.open();
      ASSERT_TRUE(Eventually([&] {
        context.dispatch_index = d++;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
        return !writer.losing();
      }));
      EXPECT_EQ(writer.gaps(), 1u);
      writer.flush();
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_EQ(assert_no_consecutive_gaps(path), 1u);
    ::unlink(path.c_str());
  }

  {
    SCOPED_TRACE("segment rotation between GAP and resuming record");
    const std::string path = TempPath("two_chunk_segment_gap");
    const std::string marker = CappedMarkerPath(path);
    for (const auto& f : LogSegmentFiles(path)) ::unlink(f.c_str());
    ::unlink(marker.c_str());
    WriteGate gate;
    constexpr std::size_t kPayload = 128;
    constexpr std::size_t kRecord = sizeof(RecordHeader) + kPayload;  // 192
    // Two segments, each holding prefix + 192 bytes: GAP (<=128) fits in a
    // fresh segment, but GAP + R (128 + 192 = 320 > 192) forces rotation!
    const std::uint64_t cap = 2 * (RecordsOffset() + kRecord);
    {
      LogWriter::Options options{4096, 2, /*background=*/true, cap};
      options.write_interval = std::chrono::hours{24 * 365 * 100};
      options.sync_interval = std::chrono::hours{1};
      options.before_write = gate.hook();
      LogWriter writer{path, "two_chunk_seg", options};
      const OpenAtExit open_at_exit{gate};
      writer.start(MakeManifest(), {});
      Context context{};
      context.dispatch_index = 1;
      writer.dispatch(context, MakePayload(kPayload, 1));
      writer.flush();
      const std::uint64_t base = gate.entries();
      gate.close();

      // Each 192-byte record rotates the segment and submits a chunk.
      // 2nd record fills chunk 0, 3rd rotates & fills chunk 1, 4th rotates &
      // hits kPoolFull -> opens gap #1.
      std::uint64_t d = 2;
      while (!writer.losing() && d < 50) {
        context.dispatch_index = d;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
        ++d;
      }
      ASSERT_TRUE(writer.losing());
      ASSERT_EQ(writer.gaps(), 1u);
      ASSERT_TRUE(gate.await_entries(base + 1));

      // Free 1 of 2 chunks: GAP fits in the fresh segment, then R would force
      // rotation to a second chunk that isn't free. Must NOT emit a GAP-only
      // chunk and open gap #2.
      gate.permit();
      ASSERT_TRUE(gate.await_entries(base + 2));
      context.dispatch_index = d++;
      context.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
      context.now = context.event_time;
      writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
      EXPECT_TRUE(writer.losing());
      EXPECT_EQ(writer.gaps(), 1u);

      gate.open();
      ASSERT_TRUE(Eventually([&] {
        context.dispatch_index = d++;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(kPayload, static_cast<int>(d)));
        return !writer.losing();
      }));
      EXPECT_EQ(writer.gaps(), 1u);
      writer.flush();
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_LE(assert_no_consecutive_gaps(path), 1u);
    for (const auto& f : LogSegmentFiles(path)) ::unlink(f.c_str());
    ::unlink(marker.c_str());
  }
}

// A background writer with a single chunk (chunk_count == 1) must not wedge
// permanently in losing() == true after an oversized record leaves earlier
// accepted bytes in the active chunk: when GAP + resuming record exceed the
// remaining space of that active chunk (even though GAP alone would fit),
// append() hands over the active chunk so subsequent records can resume.
// REQ-RT-11
TEST(LogBackgroundWriter, SingleChunkPoolRecoversAfterOversizedRecord) {
  const std::string path = TempPath("single_chunk_oversized_recovery");
  constexpr std::size_t kNormalPayload = 200;
  constexpr std::size_t kOversizedPayload = 1024;
  std::uint64_t resumed_dispatch = 0;
  {
    LogWriter::Options options{512, /*chunk_count=*/1, /*background=*/true};
    options.write_interval = std::chrono::hours{24 * 365 * 100};
    options.sync_interval = std::chrono::hours{1};
    LogWriter writer{path, "single_chunk_oversized", options};
    writer.start({}, {});

    const auto make_context = [](std::uint64_t dispatch) {
      Context context{};
      context.kind = EventKind::TIMER;
      context.dispatch_index = dispatch;
      context.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(dispatch) * 1000);
      context.now = MonotonicTime::from_nanos(context.event_time.nanos() + 10);
      return context;
    };

    // Dispatch 1: 264 B fits in the 512 B active chunk (active->used = 264).
    writer.dispatch(make_context(1), MakePayload(kNormalPayload, 1));
    ASSERT_FALSE(writer.losing());
    ASSERT_EQ(writer.gaps(), 0u);

    // Dispatch 2: 1088 B > 512 B opens a gap while leaving active->used = 264.
    writer.dispatch(make_context(2), MakePayload(kOversizedPayload, 2));
    ASSERT_TRUE(writer.losing());
    ASSERT_EQ(writer.gaps(), 1u);

    // Subsequent 200 B records (264 B) fit with GAP (<= 128 B) in an empty
    // 512 B chunk (<= 392 B) once the earlier 264 B active chunk is handed over
    // and written.
    std::uint64_t d = 3;
    ASSERT_TRUE(Eventually([&] {
      const std::uint64_t current = d++;
      writer.dispatch(make_context(current),
                      MakePayload(kNormalPayload, static_cast<int>(current)));
      if (!writer.losing()) {
        resumed_dispatch = current;
        return true;
      }
      return false;
    })) << "single-chunk writer stayed wedged in losing() after oversized "
           "record";
    EXPECT_EQ(writer.gaps(), 1u);

    // After flushing the recovery chunk (GAP + 264 B > half of the 512 B sole
    // chunk), capture continues accepting 200 B records cleanly.
    writer.flush();
    writer.dispatch(
        make_context(resumed_dispatch + 1),
        MakePayload(kNormalPayload, static_cast<int>(resumed_dispatch + 1)));
    writer.flush();
    EXPECT_FALSE(writer.losing());
    EXPECT_EQ(writer.gaps(), 1u);
    EXPECT_FALSE(writer.failed()) << writer.error();
  }

  const ReadBack back = ReadAll(path, false);
  EXPECT_EQ(back.gaps, 1u);
  EXPECT_TRUE(back.damage.clean());
  ASSERT_EQ(back.records.size(), 4u);
  EXPECT_EQ(back.records[0].header.dispatch_index, 1u);
  EXPECT_EQ(back.records[0].payload, MakePayload(kNormalPayload, 1));
  const std::optional<LogGap> gap =
      GapOf(back.records[1].header, back.records[1].payload);
  ASSERT_TRUE(gap.has_value());
  EXPECT_EQ(gap->first_dispatch_index, 2u);
  EXPECT_EQ(gap->detail.cause,
            static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE));
  EXPECT_EQ(gap->detail.flags, 0u);
  EXPECT_EQ(back.records[2].header.dispatch_index, resumed_dispatch);
  EXPECT_EQ(back.records[2].payload,
            MakePayload(kNormalPayload, static_cast<int>(resumed_dispatch)));
  EXPECT_EQ(back.records[3].header.dispatch_index, resumed_dispatch + 1);
  EXPECT_EQ(
      back.records[3].payload,
      MakePayload(kNormalPayload, static_cast<int>(resumed_dispatch + 1)));
  ::unlink(path.c_str());
}

// A log file the writer cannot create does not stop the node: the
// constructor returns, records are dropped rather than waited on, the
// failure names the path, and the writer, with no file to sync, still stops
// once its periodic sync is due (a writer spinning on it never returns from
// the destructor).
// REQ-RT-11 REQ-OPS-44
TEST(LogBackgroundWriter, UncreatableLogFailsWithoutThrowing) {
  const std::string path = ::testing::TempDir() + "/talos_log_test_missing_" +
                           std::to_string(::getpid()) + "/node.tlog";
  std::optional<LogWriter> writer;
  const auto created = std::chrono::steady_clock::now();
  ASSERT_NO_THROW(writer.emplace(path, "missing", ShortSyncOptions()));
  writer->start(MakeManifest(), {});
  Context context{};
  context.dispatch_index = 1;
  writer->dispatch(context, MakePayload(16, 1));
  writer->flush();
  EXPECT_TRUE(writer->failed());
  EXPECT_NE(writer->error().find(path), std::string::npos) << writer->error();
  // Not a delay to let something happen: the case needs a sync to be due when
  // the writer stops, and one is due an interval after construction.
  ASSERT_TRUE(Eventually([&] {
    return std::chrono::steady_clock::now() - created > kShortSyncInterval;
  }));
  writer->flush();
  writer.reset();
}

// write_interval bounds how long a partly filled chunk waits, never a full
// one: a chunk handed over while the writer sleeps until its next timed
// write must wake it. It used to wait out the interval, so a producer that
// filled the pool within one write_interval (a replay at full speed: 1554
// of 5998 States logged on macOS) stopped capture with the pool exhausted.
// Here write_interval is a century, longer than any host has been up (the
// steady clock counts from boot, and a writer that took "never wrote" for
// "wrote at boot" passed this on a workstation and failed on a freshly
// booted CI machine), and the writer has a record waiting for it; every
// chunk handed over must still reach the file, one at a time,
// for more than three times the pool's chunks. The pool holds three: the
// file shows chunk k written before the writer returns it to the pool, so
// with two the producer's next hand-over could find the pool full; with
// three it needs only chunk k - 1, which the writer returned before it
// wrote chunk k.
// REQ-RT-11
TEST(LogBackgroundWriter, FullChunkWakesAWriterWaitingToWrite) {
  const auto path = TempPath("full_chunk_wakes");
  constexpr std::size_t kChunkBytes = 4096;
  constexpr std::size_t kRecordBytes = sizeof(RecordHeader) + 64;
  constexpr std::size_t kPerChunk = kChunkBytes / kRecordBytes;
  constexpr std::size_t kChunks = 10;
  const std::vector<std::byte> payload(64, std::byte{0x5a});
  const auto file_size = [&] {
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0
               ? static_cast<std::size_t>(status.st_size)
               : std::size_t{0};
  };
  std::size_t records = 0;
  {
    LogWriter::Options options{kChunkBytes, 3, /*background=*/true};
    options.write_interval = std::chrono::hours{24 * 365 * 100};
    options.sync_interval = std::chrono::hours{1};
    LogWriter writer{path, "full_chunk", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    const std::size_t base = file_size();
    const auto log_one = [&] {
      Context context{};
      context.dispatch_index = ++records;
      writer.dispatch(context, payload);
    };
    // Found idle and never written before: written at once. The next
    // record waits out the interval.
    log_one();
    ASSERT_TRUE(Eventually([&] { return file_size() >= base + kRecordBytes; }));
    log_one();
    for (std::size_t chunk = 1; chunk <= kChunks; ++chunk) {
      // Fill the active chunk; the record that does not fit hands it over.
      while (records < chunk * kPerChunk + 1) log_one();
      ASSERT_TRUE(Eventually([&] {
        return file_size() >= base + chunk * kPerChunk * kRecordBytes;
      })) << "chunk "
          << chunk << " of " << kChunks
          << " handed over and not written in 10 s (pool of 3)";
      ASSERT_FALSE(writer.failed()) << writer.error();
    }
  }
  LogReader reader{path};
  LogReader::Record record{};
  std::size_t read = 0;
  while (reader.next(record)) {
    ASSERT_EQ(record.header.dispatch_index, ++read);
  }
  EXPECT_EQ(read, records);
  ::unlink(path.c_str());
}

// A node whose records come less often than write_interval (here 50 ms
// apart) finds the writer idle each time: the record's post wakes it
// and it writes at once, one wakeup per record. A burst first (records 2 ms
// apart, as one tick's several records can be) ends the way a stream does:
// a write a timed wait held back, then one empty timed wake. That wake used
// to leave the writer marked as streaming, so every sparse record after it
// cost a second, empty, timed wakeup. Counted with wakeups(), which a write
// blocked on the disk cannot inflate.
// REQ-RT-21
TEST(LogBackgroundWriter, SparseRecordsWakeTheWriterOncePerRecord) {
  const auto path = TempPath("sparse_wakeups");
  {
    LogWriter::Options options{};
    options.sync_interval = std::chrono::hours{1};
    LogWriter writer{path, "sparse", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    std::uint64_t index = 0;
    const auto log_one = [&] {
      Context context{};
      context.dispatch_index = ++index;
      writer.dispatch(context, MakePayload(16, static_cast<int>(index)));
    };
    for (int i = 0; i < 25; ++i) {
      log_one();
      std::this_thread::sleep_for(std::chrono::milliseconds{2});
    }
    // The burst's last write and its empty timed wake are over by now.
    std::this_thread::sleep_for(std::chrono::milliseconds{30});
    constexpr std::uint64_t kRecords = 10;
    const std::uint64_t start = writer.wakeups();
    for (std::uint64_t i = 0; i < kRecords; ++i) {
      log_one();
      // At least 50 ms apart however loaded the host. Only a writer
      // delayed past 40 ms could find the next record inside its
      // write_interval and add a timed wake.
      std::this_thread::sleep_for(std::chrono::milliseconds{50});
    }
    const std::uint64_t wakeups = writer.wakeups() - start;
    // One per record, plus two for a late burst wake or a delayed writer;
    // the empty timed wake made it 2 per record.
    EXPECT_LE(wakeups, kRecords + 2)
        << kRecords << " records 50 ms apart after a burst, write_interval"
        << " 10 ms";
  }
  ::unlink(path.c_str());
}

// A disk failure while multiple chunks are submitted behind a blocked write
// still advances completed for every queued chunk, so neither flush() nor
// destruction deadlocks in wait_written() and failed() is reported.
// REQ-OPS-44
TEST(LogBackgroundWriter,
     FlushAndDestructionReturnPromptlyWhenFdFailsWithChunksQueued) {
  for (const bool call_flush : {true, false}) {
    SCOPED_TRACE(call_flush ? "flush" : "destruction");
    const std::string path =
        TempPath(call_flush ? "fd_fail_flush" : "fd_fail_dtor");
    WriteGate gate;
    std::optional<LogWriter> writer;
    writer.emplace(path, "gated", GatedOptions(gate));
    const OpenAtExit open_at_exit{gate};
    writer->start({}, {});
    GatedDispatch(*writer, 1);
    writer->flush();
    const std::uint64_t base = gate.entries();

    gate.close();
    // Submit all four chunks and open a gap with a held EXIT behind the gate.
    for (std::uint64_t d = 2; d <= 70; ++d) GatedDispatch(*writer, d);
    GatedExit(*writer, 71);
    ASSERT_TRUE(writer->losing());
    ASSERT_TRUE(gate.await_entries(base + 1));

    // Invalidate the writer's fd while chunk 0 is paused in before_write() and
    // chunks 1..3 are queued behind it; no new descriptors are opened until
    // writer is destroyed.
    ASSERT_TRUE(CloseLogDescriptor(path));
    gate.open();

    std::promise<bool> flushed;
    std::promise<void> destroyed;
    auto flushed_future = flushed.get_future();
    auto destroyed_future = destroyed.get_future();
    std::thread stopper{[&] {
      bool is_failed = false;
      if (call_flush) {
        writer->flush();
        is_failed = writer->failed();
      } else {
        is_failed = Eventually([&] { return writer->failed(); });
      }
      flushed.set_value(is_failed);
      writer.reset();
      destroyed.set_value();
    }};
    const bool flush_returned =
        flushed_future.wait_for(std::chrono::seconds{10}) ==
        std::future_status::ready;
    const bool dtor_returned =
        flush_returned && destroyed_future.wait_for(std::chrono::seconds{10}) ==
                              std::future_status::ready;
    if (dtor_returned) {
      stopper.join();
    } else {
      stopper.detach();
    }
    EXPECT_TRUE(flush_returned) << "flush() blocked after fd failure";
    EXPECT_TRUE(dtor_returned) << "~LogWriter() blocked after fd failure";
    if (flush_returned) {
      EXPECT_TRUE(flushed_future.get());
    }
    ::unlink(path.c_str());
  }
}

// While small records stream into an active chunk faster than write_interval
// (10 ms), the writer coalesces them and wakes at most once per 10 ms write
// interval rather than once per record.
// REQ-RT-21
TEST(LogBackgroundWriter, StreamingSmallRecordsWakeAtMostOncePerWriteInterval) {
  const auto path = TempPath("stream_wakeups");
  std::uint64_t index = 0;
  {
    LogWriter::Options options{};
    ASSERT_EQ(options.write_interval, std::chrono::milliseconds{10});
    options.sync_interval = std::chrono::hours{1};
    std::atomic<std::uint64_t> writes{0};
    options.before_write = [&] {
      writes.fetch_add(1, std::memory_order_relaxed);
    };
    LogWriter writer{path, "stream", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    const auto log_one = [&] {
      Context context{};
      context.dispatch_index = ++index;
      writer.dispatch(context, MakePayload(16, static_cast<int>(index)));
    };

    // Prime last_write with one record that wakes the idle writer.
    log_one();
    ASSERT_TRUE(Eventually([&] { return writes.load() >= 1; }));

    const std::uint64_t base_writes = writes.load();
    const std::uint64_t base_wakeups = writer.wakeups();
    constexpr std::uint64_t kIntervals = 10;
    constexpr std::uint64_t kRecordsPerPoll = 10;
    std::uint64_t streamed = 0;
    ASSERT_TRUE(Eventually([&] {
      for (std::uint64_t i = 0; i < kRecordsPerPoll; ++i) {
        log_one();
        ++streamed;
      }
      return writes.load() >= base_writes + kIntervals;
    }));
    const std::uint64_t stream_writes = writes.load() - base_writes;
    const std::uint64_t stream_wakeups = writer.wakeups() - base_wakeups;

    EXPECT_GE(stream_writes, kIntervals);
    // At least one 10 ms interval held back multiple polls before writing.
    EXPECT_GT(streamed, kIntervals * kRecordsPerPoll);
    // One wakeup per 10 ms write interval (plus up to 2 for idle->streaming
    // entry or a delayed poll), never once per record.
    EXPECT_LE(stream_wakeups, stream_writes + 2)
        << "streamed=" << streamed << " writes=" << stream_writes;
    EXPECT_LT(stream_wakeups, streamed / 4)
        << "streamed=" << streamed << " writes=" << stream_writes;
    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
  }
  LogReader reader{path};
  LogReader::Record record{};
  std::uint64_t read = 0;
  while (reader.next(record)) {
    ASSERT_EQ(record.header.dispatch_index, ++read);
  }
  EXPECT_EQ(read, index);
  ::unlink(path.c_str());
}

// While small records stream into an active chunk without filling it and with
// sync_interval an hour away, the background writer schedules each timed wait
// within the default 10 ms write_interval and flushes the committed prefix
// (REQ-OPS-31). Uses the before_timed_wait seam rather than a wall-clock
// latency assertion, so a busy host cannot fail it.
// REQ-OPS-31
TEST(LogBackgroundWriter, StreamingWriteIntervalFlushesWithinBound) {
  const auto path = TempPath("stream_write_interval");
  std::uint64_t index = 0;
  constexpr std::size_t kStreamingBatches = 5;
  {
    LogWriter::Options options{};
    ASSERT_EQ(options.write_interval, std::chrono::milliseconds{10});
    // 1 MiB chunk so streaming records never fill a chunk and trigger an early
    // hand-off write; sync_interval is an hour away so only write_interval
    // drives writes.
    options.chunk_bytes = 1u << 20;
    options.sync_interval = std::chrono::hours{1};

    std::mutex wait_mutex;
    std::vector<std::chrono::nanoseconds> timed_waits;
    std::atomic<bool> saw_timed_wait{false};
    options.before_timed_wait = [&](std::chrono::nanoseconds wait_duration) {
      {
        std::lock_guard lock{wait_mutex};
        timed_waits.push_back(wait_duration);
      }
      saw_timed_wait.store(true, std::memory_order_release);
    };
    std::atomic<std::size_t> write_count{0};
    std::atomic<std::size_t> timed_writes{0};
    options.before_write = [&] {
      write_count.fetch_add(1, std::memory_order_release);
      if (saw_timed_wait.exchange(false, std::memory_order_acq_rel)) {
        timed_writes.fetch_add(1, std::memory_order_release);
      }
    };

    LogWriter writer{path, "stream_latency", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.

    const std::vector<std::byte> payload = MakePayload(16, 7);
    const auto log_one = [&] {
      Context context{};
      context.dispatch_index = ++index;
      writer.dispatch(context, payload);
    };

    // Prime last_write with one record that wakes the idle writer.
    log_one();
    ASSERT_TRUE(Eventually(
        [&] { return write_count.load(std::memory_order_acquire) >= 1; }));

    // Stream records faster than write_interval until kStreamingBatches
    // timed write_interval waits have each been followed by a write.
    ASSERT_TRUE(Eventually([&] {
      log_one();
      return timed_writes.load(std::memory_order_acquire) >= kStreamingBatches;
    }));

    {
      std::lock_guard lock{wait_mutex};
      ASSERT_GE(timed_waits.size(), kStreamingBatches)
          << "expected streaming writes to schedule timed write_interval waits";
      for (const auto wait_duration : timed_waits) {
        EXPECT_GT(wait_duration, std::chrono::nanoseconds{0});
        EXPECT_LE(wait_duration, options.write_interval)
            << "timed wait exceeded write_interval: "
            << std::chrono::duration_cast<std::chrono::microseconds>(
                   wait_duration)
                   .count()
            << " us";
      }
    }

    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
  }
  LogReader reader{path};
  LogReader::Record record{};
  std::uint64_t read = 0;
  while (reader.next(record)) {
    ASSERT_EQ(record.header.dispatch_index, ++read);
  }
  EXPECT_EQ(read, index);
  EXPECT_TRUE(reader.damage().clean());
  ::unlink(path.c_str());
}

// A writer whose disk refused a write while a chunk held unwritten records
// accepts nothing more, so it must not keep waking to retry: it used to
// wake every write_interval for ever.
// REQ-RT-21
TEST(LogBackgroundWriter, FailedWriterGoesQuiet) {
  const auto path = TempPath("failed_wakeups");
  {
    LogWriter::Options options{};
    options.sync_interval = std::chrono::hours{1};
    LogWriter writer{path, "failed", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.
    ASSERT_TRUE(CloseLogDescriptor(path));
    Context context{};
    context.dispatch_index = 1;
    writer.dispatch(context, MakePayload(16, 1));
    ASSERT_TRUE(Eventually([&] { return writer.failed(); }));
    const std::uint64_t start = writer.wakeups();
    std::this_thread::sleep_for(std::chrono::milliseconds{200});
    // None is due for an hour; retrying every write_interval gave about 20.
    EXPECT_LE(writer.wakeups() - start, 1u) << "over 200 ms after the failure";
  }
  ::unlink(path.c_str());
}

// Once a write_interval (10 ms) passes after a streaming burst with no further
// records, a healthy idle writer stops waking until its periodic sync (here an
// hour away): 0 wakeups over ~20 write intervals.
// REQ-RT-21
TEST(LogBackgroundWriter, HealthyIdleWriterProducesZeroWakeupsAfterBurst) {
  const auto path = TempPath("healthy_idle_wakeups");
  {
    LogWriter::Options options{};
    ASSERT_EQ(options.write_interval, std::chrono::milliseconds{10});
    options.sync_interval = std::chrono::hours{1};
    std::atomic<std::uint64_t> writes{0};
    std::atomic<std::uint64_t> stop_checks{0};
    options.before_write = [&] {
      writes.fetch_add(1, std::memory_order_relaxed);
    };
    options.before_stop_check = [&](const std::atomic<bool>&) {
      stop_checks.fetch_add(1, std::memory_order_relaxed);
    };
    LogWriter writer{path, "healthy_idle", options};
    writer.start({}, {});
    writer.flush();  // The writer thread creates the file.

    std::uint64_t index = 0;
    const std::vector<std::byte> payload(16, std::byte{0x5a});
    const auto log_one = [&] {
      Context context{};
      context.dispatch_index = ++index;
      writer.dispatch(context, payload);
    };

    // Prime last_write, then stream enough records to enter streaming mode.
    log_one();
    ASSERT_TRUE(Eventually([&] { return writes.load() >= 1; }));
    const std::uint64_t base_writes = writes.load();
    ASSERT_TRUE(Eventually([&] {
      for (int i = 0; i < 10; ++i) log_one();
      return writes.load() >= base_writes + 3;
    }));

    // Wait for every burst record to reach the file.
    const auto expected_bytes = static_cast<off_t>(
        sizeof(FileHeader) + index * (sizeof(RecordHeader) + 16));
    ASSERT_TRUE(Eventually([&] {
      struct stat status {};
      return ::stat(path.c_str(), &status) == 0 &&
             status.st_size >= expected_bytes;
    }));

    // Wait past the post-burst write_interval and its single empty timed wake
    // (on macOS QOS_CLASS_BACKGROUND, a 10 ms timed wait can coalesce >30 ms):
    // stop_checks goes quiet once the writer enters idle sleep (capped at 400
    // polls so a polling bug still reaches the assertion below quickly).
    std::uint64_t last_checks = stop_checks.load(std::memory_order_relaxed);
    int quiet_polls = 0;
    int settle_polls = 0;
    ASSERT_TRUE(Eventually([&] {
      const std::uint64_t current = stop_checks.load(std::memory_order_relaxed);
      if (current == last_checks) {
        ++quiet_polls;
      } else {
        last_checks = current;
        quiet_polls = 0;
      }
      return quiet_polls >= 150 || ++settle_polls >= 400;
    }));

    // Observe ~20 write intervals (~200 ms) of idle time: 0 wakeups allowed.
    const std::uint64_t idle_start = writer.wakeups();
    int idle_polls = 0;
    ASSERT_TRUE(Eventually([&] { return ++idle_polls >= 200; }));
    EXPECT_EQ(writer.wakeups() - idle_start, 0u)
        << "healthy idle writer woke after post-burst write_interval";
    EXPECT_FALSE(writer.failed()) << writer.error();
  }
  ::unlink(path.c_str());
}

// Once the log file is open (fd >= 0), a stalled disk write in before_write
// past two write intervals (> 20 ms) never blocks the producer's dispatch()
// calls, even after the chunk pool fills and opens a gap.
// REQ-OPS-31
TEST(LogBackgroundWriter, DispatchNeverBlocksWhenWriteStallsPastWriteInterval) {
  const auto path = TempPath("dispatch_nonblocking_write_stall");
  WriteGate gate;
  {
    LogWriter::Options options{4096, 4, /*background=*/true};
    ASSERT_EQ(options.write_interval, std::chrono::milliseconds{10});
    options.sync_interval = std::chrono::hours{1};
    options.before_write = gate.hook();
    LogWriter writer{path, "stall_nonblocking", options};
    const OpenAtExit open_at_exit{gate};
    writer.start({}, {});
    writer.flush();  // Writer thread opened the file (fd >= 0).
    struct stat status {};
    ASSERT_EQ(::stat(path.c_str(), &status), 0);

    const std::uint64_t base = gate.entries();
    gate.close();
    GatedDispatch(writer, 1);
    ASSERT_TRUE(gate.await_entries(base + 1));

    // Dispatch across > 20 ms (30 x 1 ms polls via Eventually) while the writer
    // stays blocked in before_write, overflowing the pool to open a gap too.
    std::promise<void> done;
    auto future = done.get_future();
    std::thread producer{[&] {
      std::uint64_t d = 2;
      int polls = 0;
      EXPECT_TRUE(Eventually([&] {
        for (int i = 0; i < 5; ++i) GatedDispatch(writer, d++);
        return ++polls >= 30;
      }));
      done.set_value();
    }};

    const bool finished =
        future.wait_for(std::chrono::seconds{10}) == std::future_status::ready;
    EXPECT_TRUE(finished) << "dispatch() blocked while before_write was held";
    EXPECT_EQ(gate.entries(), base + 1)
        << "writer left before_write while gate was closed";
    EXPECT_TRUE(writer.losing());
    EXPECT_EQ(writer.gaps(), 1u);
    EXPECT_FALSE(writer.failed()) << writer.error();

    gate.open();
    if (finished) {
      producer.join();
    } else {
      producer.detach();
    }
    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
  }
  const ReadBack back = ReadAll(path, false);
  EXPECT_EQ(back.gaps, 1u);
  EXPECT_TRUE(back.damage.clean());
  ::unlink(path.c_str());
}

#if defined(__linux__)
using log_test::NewThread;
using log_test::ThreadIds;

// How many times thread `id` has blocked and been woken.
long VoluntarySwitches(pid_t id) {
  std::ifstream status{"/proc/self/task/" + std::to_string(id) + "/status"};
  std::string line;
  constexpr std::string_view kKey = "voluntary_ctxt_switches:";
  while (std::getline(status, line)) {
    if (line.starts_with(kKey)) return std::stol(line.substr(kKey.size()));
  }
  return -1;
}

// An idle writer sleeps until a hand-off or its periodic sync instead of
// waking every millisecond.
TEST(LogBackgroundWriter, IdleWriterDoesNotPoll) {
  const auto path = TempPath("idle_wakeups");
  {
    const std::set<pid_t> before = ThreadIds();
    LogWriter writer{path, "idle", LogWriter::Options{}};
    writer.start({}, {});
    // Returns once the writer thread has created the file and synced it;
    // all it can do next is go idle.
    writer.flush();
    const pid_t id = NewThread(before);
    ASSERT_NE(id, 0);
    const long start = VoluntarySwitches(id);
    // The window is the subject: how often an idle writer wakes in 500 ms.
    std::this_thread::sleep_for(std::chrono::milliseconds{500});
    const long wakeups = VoluntarySwitches(id) - start;
    ASSERT_GE(start, 0);
    // About 1, for the periodic sync; polling every 1 ms gave about 500.
    EXPECT_LT(wakeups, 50);
  }
  ::unlink(path.c_str());
}
#endif

}  // namespace
}  // namespace talos::event::log
