#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// Must follow <windows.h>.
#include <psapi.h>
#else
#include <fcntl.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_file_sink.h"
#include "talOS/events/log/log_fixture_test_support.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/time.h"
#include "talOS/process/test_support.h"

namespace talos::event::log {

namespace detail {
extern void (*on_before_pread_for_testing)(std::string_view path);
}  // namespace detail

namespace {

using log_test::DispatchSimple;
using log_test::ExpectAllRecordsMatch;
using log_test::ExpectedRecord;
using log_test::ExpectRecordEquals;
using log_test::FileBytes;
using log_test::FileSize;
using log_test::FixtureRecordOffset;
using log_test::FlipByte;
using log_test::kFixtureSession;
using log_test::LogTest;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::ReadBack;
using log_test::RecordsOffset;
using log_test::StoredSize;
using log_test::WriteFixture;
using log_test::WriteUncompressedFixture;
using ::talos::testing::ThrowsContaining;

using LogWriterTest = LogTest;
using LogRoundTrip = LogTest;
using LogPadding = LogTest;
using LogCorruption = LogTest;
using LogTruncation = LogTest;
using LogFormatErrors = LogTest;
using WindowedLogReaderLimits = LogTest;
using LogSummaryTest = LogTest;
using LogResume = LogTest;

void SpliceForeignRecord(const std::string& path, const std::string& source,
                         std::size_t at, std::size_t foreign_offset,
                         std::size_t foreign_bytes, std::size_t garbage_bytes) {
  const std::vector<char> log = FileBytes(path);
  const std::vector<char> foreign = FileBytes(source);
  const std::vector<char> garbage(garbage_bytes, '\xff');
  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  out.write(log.data(), static_cast<std::streamsize>(at));
  out.write(garbage.data(), static_cast<std::streamsize>(garbage.size()));
  out.write(foreign.data() + foreign_offset,
            static_cast<std::streamsize>(foreign_bytes));
  out.write(log.data() + at, static_cast<std::streamsize>(log.size() - at));
}

void SetVersion(const std::string& path, std::uint32_t version) {
  std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
  ASSERT_TRUE(file.is_open());
  file.seekp(static_cast<std::streamoff>(offsetof(FileHeader, version)));
  file.write(reinterpret_cast<const char*>(&version), sizeof(version));
}

// EXIT describes loop completion, not process teardown.
TEST_F(LogWriterTest, ExitIsReadableBeforeWriterDestruction) {
  const std::string path = Path("live_exit");
  LogWriter writer{path, "live_exit"};
  writer.start(MakeManifest(), MonotonicTime::from_nanos(0));
  writer.finish(Context{});
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();

  LogReader reader{path};
  LogReader::Record record;
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.header.kind, static_cast<std::uint16_t>(EventKind::EXIT));
  EXPECT_FALSE(reader.next(record));
  writer.flush();
  EXPECT_FALSE(writer.failed()) << writer.error();
}

TEST_F(LogRoundTrip, AllFieldsAndManifestMatch) {
  const std::string path = Path("roundtrip");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);

  LogReader reader{path};
  const Manifest manifest = MakeManifest();
  ASSERT_EQ(reader.manifest().size(), manifest.size());
  for (std::size_t i = 0; i < manifest.size(); ++i) {
    EXPECT_EQ(reader.manifest()[i], manifest[i]);
    EXPECT_EQ(reader.manifest()[i].schema.bfbs, manifest[i].schema.bfbs);
  }
  EXPECT_EQ(reader.process_name(), "talos_log_test");
  EXPECT_EQ(reader.start_time(), MonotonicTime::from_nanos(42));
  EXPECT_GT(reader.start_wall_ns(), 0);

  ExpectAllRecordsMatch(reader, expected);
  EXPECT_EQ(reader.record_count(), expected.size());
  EXPECT_FALSE(reader.truncated());
  EXPECT_EQ(reader.format_version(), FORMAT_VERSION);
  EXPECT_EQ(reader.session_id(), kFixtureSession);
}

TEST_F(LogRoundTrip, ManifestPreallocatesLargeMessages) {
  const std::string path = Path("smallbuffer");
  LogWriter writer{path, "small_buffer_writer", 512};
  Manifest manifest = MakeManifest();
  manifest[0].message_bytes = 1000;
  writer.start(manifest, MonotonicTime::from_nanos(7));

  std::vector<ExpectedRecord> expected;
  for (int i = 0; i < 10; ++i) {
    Context context{};
    context.kind = EventKind::TIMER;
    context.dispatch_index = static_cast<std::uint64_t>(i);
    context.event_time =
        MonotonicTime::from_nanos(static_cast<std::int64_t>(i) * 100);
    context.now = MonotonicTime::from_nanos(i * 100 + 5);
    context.sequence = static_cast<std::uint64_t>(i);
    const std::vector<std::byte> payload = MakePayload(i == 3 ? 1000 : 20, i);
    writer.dispatch(context, payload);
    expected.push_back({static_cast<std::uint16_t>(context.kind), 0,
                        context.dispatch_index, context.event_time.nanos(),
                        context.now.nanos(), context.sequence, 0, payload});
  }
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();

  LogReader reader{path};
  ExpectAllRecordsMatch(reader, expected);
  EXPECT_FALSE(reader.truncated());
}

TEST_F(LogPadding, TrailingZerosAreNotStoredButReadBack) {
  const std::string path = Path("padding");
  constexpr std::size_t kBytes = 128;
  std::vector<std::byte> sparse(kBytes);
  sparse[0] = std::byte{1};
  sparse[2] = std::byte{3};
  const std::vector<std::byte> empty(kBytes);
  const std::vector<std::byte> dense = MakePayload(kBytes, 1);
  ASSERT_NE(dense.back(), std::byte{0});
  const std::vector<std::vector<std::byte>> payloads{sparse, empty, dense};

  {
    LogWriter::Options options{LogWriter::kDefaultBufferBytes, 1,
                               /*background=*/false};
    options.compress = false;
    LogWriter writer{path, "padding", options};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(1));
    for (std::size_t i = 0; i < payloads.size(); ++i) {
      Context context{};
      context.kind = EventKind::MESSAGE;
      context.source_id = 1;
      context.dispatch_index = i + 1;
      writer.dispatch(context, payloads[i]);
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }

  EXPECT_EQ(FileSize(path),
            RecordsOffset() + 3 * sizeof(RecordHeader) + 3 + 0 + kBytes);

  LogReader reader{path};
  LogReader::Record record;
  const std::uint32_t stored[] = {3, 0, kBytes};
  for (std::size_t i = 0; i < payloads.size(); ++i) {
    ASSERT_TRUE(reader.next(record)) << "record " << i;
    EXPECT_EQ(record.header.payload_bytes, kBytes);
    EXPECT_EQ(record.header.stored_bytes, stored[i]);
    ASSERT_EQ(record.payload.size(), kBytes);
    EXPECT_TRUE(std::ranges::equal(record.payload, payloads[i]))
        << "record " << i;
  }
  EXPECT_FALSE(reader.next(record));
  EXPECT_FALSE(reader.truncated());

  // Compressed v9 also trims trailing zeros and restores full payload bytes.
  const std::string compressed_path = Path("padding_v9");
  {
    LogWriter writer{compressed_path, "padding",
                     LogWriter::kDefaultBufferBytes};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(1));
    for (std::size_t i = 0; i < payloads.size(); ++i) {
      Context context{};
      context.kind = EventKind::MESSAGE;
      context.source_id = 1;
      context.dispatch_index = i + 1;
      writer.dispatch(context, payloads[i]);
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  EXPECT_LT(FileSize(compressed_path), FileSize(path));
  LogReader v9_reader{compressed_path};
  for (std::size_t i = 0; i < payloads.size(); ++i) {
    ASSERT_TRUE(v9_reader.next(record)) << "v9 record " << i;
    EXPECT_EQ(record.header.payload_bytes, kBytes);
    EXPECT_EQ(record.header.stored_bytes, stored[i]);
    ASSERT_EQ(record.payload.size(), kBytes);
    EXPECT_TRUE(std::ranges::equal(record.payload, payloads[i]))
        << "v9 record " << i;
  }
  EXPECT_FALSE(v9_reader.next(record));
  EXPECT_FALSE(v9_reader.truncated());
}

TEST_F(LogPadding, StoredBytesBeyondThePayloadIsNotARecord) {
  const std::string path = Path("overstored");
  {
    LogWriter::Options options{LogWriter::kDefaultBufferBytes, 1,
                               /*background=*/false};
    options.compress = false;
    LogWriter writer{path, "overstored", options};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(1));
    DispatchSimple(writer, 1, 8, 1, /*source_id=*/1, EventKind::MESSAGE);
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }

  const std::size_t offset = RecordsOffset();
  std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
  ASSERT_TRUE(file.is_open());
  RecordHeader header{};
  std::vector<std::byte> stored(8);
  file.seekg(static_cast<std::streamoff>(offset));
  file.read(reinterpret_cast<char*>(&header), sizeof(header));
  file.read(reinterpret_cast<char*>(stored.data()),
            static_cast<std::streamsize>(stored.size()));
  ASSERT_EQ(header.stored_bytes, 8u);

  header.payload_bytes = 4;
  header.crc32 = 0;
  header.crc32 =
      crc32(stored,
            crc32(std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&header), sizeof(header)}));
  file.seekp(static_cast<std::streamoff>(offset));
  file.write(reinterpret_cast<const char*>(&header), sizeof(header));
  file.close();

  LogReader reader{path};
  LogReader::Record record;
  EXPECT_FALSE(reader.next(record));
  EXPECT_EQ(reader.damage().tail_bytes, sizeof(RecordHeader) + 8);
}

// REQ-CONTRACT-20: a damaged record is skipped and its bytes counted
TEST_F(LogCorruption, DamagedRecordIsSkippedAndCounted) {
  const std::string path = Path("payload_corrupt");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  std::size_t target = expected.size() / 2;
  while (StoredSize(expected[target].payload) == 0) ++target;
  const std::size_t offset = FixtureRecordOffset(expected, target);
  FlipByte(path, offset + sizeof(RecordHeader));

  LogReader reader{path};
  LogReader::Record record;
  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (i == target) continue;
    SCOPED_TRACE(i);
    ASSERT_TRUE(reader.next(record));
    ExpectRecordEquals(expected[i], record);
  }
  EXPECT_FALSE(reader.next(record));
  EXPECT_FALSE(reader.truncated());
  EXPECT_EQ(reader.damage().spans, 1u);
  EXPECT_EQ(reader.damage().first_offset, offset);
  EXPECT_EQ(reader.damage().skipped_bytes,
            sizeof(RecordHeader) + StoredSize(expected[target].payload));
}

TEST_F(LogCorruption, DamagedTailEndsTheLogAfterEveryIntactRecord) {
  const std::string path = Path("damaged_tail");
  for (const bool zeros : {true, false}) {
    SCOPED_TRACE(zeros);
    const std::vector<ExpectedRecord> expected = WriteFixture(path);
    const std::size_t intact = FileSize(path);
    std::vector<std::byte> tail = MakePayload(4096, 7);
    if (zeros) std::fill(tail.begin(), tail.end(), std::byte{0});
    {
      std::ofstream out{path, std::ios::binary | std::ios::app};
      out.write(reinterpret_cast<const char*>(tail.data()),
                static_cast<std::streamsize>(tail.size()));
    }

    LogReader reader{path};
    ExpectAllRecordsMatch(reader, expected);
    EXPECT_TRUE(reader.truncated());
    EXPECT_EQ(reader.damage().spans, 0u);
    EXPECT_EQ(reader.damage().tail_offset, intact);
    EXPECT_EQ(reader.damage().tail_bytes, tail.size());
  }
}

TEST_F(LogCorruption, FalseMagicInsideAPayloadIsNotARecord) {
  const std::string path = Path("false_magic");
  RecordHeader fake{};
  fake.magic = RECORD_MAGIC;
  fake.kind = static_cast<std::uint16_t>(EventKind::MESSAGE);
  fake.source_id = 1;
  fake.dispatch_index = 99;
  fake.payload_bytes = 8;
  fake.stored_bytes = 8;
  fake.crc32 = 0x12345678;
  std::vector<std::byte> carrier = MakePayload(128, 3);
  std::memcpy(carrier.data() + 16, &fake, sizeof(fake));
  {
    LogWriter::Options options{LogWriter::kDefaultBufferBytes, 1,
                               /*background=*/false};
    options.compress = false;
    LogWriter writer{path, "false_magic", options};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(1));
    for (std::uint64_t i = 1; i <= 3; ++i) {
      Context context{};
      context.kind = EventKind::MESSAGE;
      context.source_id = 1;
      context.dispatch_index = i;
      writer.dispatch(context, i == 2 ? carrier : MakePayload(128, 1));
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  const std::size_t carrier_offset =
      RecordsOffset() + sizeof(RecordHeader) + StoredSize(MakePayload(128, 1));
  FlipByte(path, carrier_offset + offsetof(RecordHeader, dispatch_index));

  LogReader reader{path};
  LogReader::Record record;
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.header.dispatch_index, 1u);
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.header.dispatch_index, 3u);
  EXPECT_FALSE(reader.next(record));
  EXPECT_EQ(reader.damage().spans, 1u);
  EXPECT_EQ(reader.damage().skipped_bytes,
            sizeof(RecordHeader) + StoredSize(carrier));
  EXPECT_FALSE(reader.truncated());
}

// REQ-CONTRACT-20
TEST_F(LogTruncation, IncompleteTrailingRecordIsNotAnError) {
  const std::string path = Path("truncated");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  const std::size_t full_size = FileSize(path);
  const std::size_t last = FixtureRecordOffset(expected, expected.size() - 1);
  constexpr std::size_t kCut = 20;
  ASSERT_GT(full_size - last, kCut);
  std::filesystem::resize_file(path, full_size - kCut);

  LogReader reader{path};
  std::vector<ExpectedRecord> prefix(expected.begin(), expected.end() - 1);
  ExpectAllRecordsMatch(reader, prefix);
  EXPECT_TRUE(reader.truncated());
  EXPECT_EQ(reader.damage().spans, 0u);
  EXPECT_EQ(reader.damage().tail_offset, last);
  EXPECT_EQ(reader.damage().tail_bytes, full_size - kCut - last);
}

// REQ-CONTRACT-20
TEST_F(LogCorruption, DamagedHeaderOrManifestThrowsOnOpen) {
  const std::string path = Path("header_corrupt");
  const std::size_t offsets[] = {
      0, sizeof(FileHeader) + 10,
      sizeof(FileHeader) + 3 * sizeof(ManifestEntry) + 2};
  for (const std::size_t offset : offsets) {
    SCOPED_TRACE(offset);
    WriteFixture(path);
    FlipByte(path, offset);
    EXPECT_THROW(LogReader{path}, std::runtime_error);
  }
}

// REQ-CONTRACT-20
TEST_F(LogFormatErrors, ReadsVersionsSevenAndEightAndRejectsOthers) {
  const std::string path = Path("versions");
  for (const std::uint32_t version : {7u, 8u}) {
    SCOPED_TRACE(version);
    const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
    SetVersion(path, version);
    LogReader reader{path};
    EXPECT_EQ(reader.format_version(), version);
    ExpectAllRecordsMatch(reader, expected);
    EXPECT_TRUE(reader.damage().clean());
  }
  {
    SCOPED_TRACE(9u);
    const std::vector<ExpectedRecord> expected = WriteFixture(path);
    LogReader reader{path};
    EXPECT_EQ(reader.format_version(), 9u);
    ExpectAllRecordsMatch(reader, expected);
    EXPECT_TRUE(reader.damage().clean());
  }
  for (const std::uint32_t version : {4u, 6u, 10u}) {
    SCOPED_TRACE(version);
    WriteUncompressedFixture(path);
    SetVersion(path, version);
    if (version == 4) {
      constexpr std::uintmax_t kLegacyV4HeaderBytes = 112;
      std::filesystem::resize_file(path, kLegacyV4HeaderBytes);
    }
    EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
        [&] { LogReader reader{path}; },
        {"version " + std::to_string(version), "7 to 9"}));
  }
}

// REQ-OPS-15
TEST_F(WindowedLogReaderLimits, MoreReadersThanTheDescriptorLimit) {
#if defined(_WIN32)
  GTEST_SKIP() << "RLIMIT_NOFILE descriptor limit test is POSIX-only";
#else
  const std::string source = Path("fd_limit_source");
  const std::vector<ExpectedRecord> expected = WriteFixture(source);
  constexpr std::size_t kSpare = 4;
  constexpr std::size_t kLogs = 4 * kSpare;
  std::vector<std::string> paths;
  for (std::size_t i = 0; i < kLogs; ++i) {
    paths.push_back(Path("fd_limit_" + std::to_string(i)));
    std::filesystem::copy_file(
        source, paths.back(),
        std::filesystem::copy_options::overwrite_existing);
  }
  std::size_t open_now = 0;
  for (const auto& entry : std::filesystem::directory_iterator{"/dev/fd"}) {
    (void)entry;
    ++open_now;
  }
  rlimit saved{};
  ASSERT_EQ(0, ::getrlimit(RLIMIT_NOFILE, &saved));
  rlimit lowered = saved;
  lowered.rlim_cur =
      static_cast<rlim_t>(open_now) + static_cast<rlim_t>(kSpare);
  ASSERT_EQ(0, ::setrlimit(RLIMIT_NOFILE, &lowered));
  std::vector<std::vector<ReadBack::Read>> got(kLogs);
  std::string error;
  try {
    std::vector<WindowedLogReader> readers;
    readers.reserve(kLogs);
    for (const std::string& path : paths) readers.emplace_back(path);
    LogReader::Record record;
    for (bool more = true; more;) {
      more = false;
      for (std::size_t i = 0; i < kLogs; ++i) {
        if (!readers[i].next(record)) continue;
        more = true;
        got[i].push_back(
            {record.header, {record.payload.begin(), record.payload.end()}});
      }
    }
  } catch (const std::exception& e) {
    error = e.what();
  }
  ASSERT_EQ(0, ::setrlimit(RLIMIT_NOFILE, &saved));
  EXPECT_EQ(error, "");
  for (std::size_t i = 0; i < kLogs; ++i) {
    SCOPED_TRACE(i);
    ASSERT_EQ(got[i].size(), expected.size());
    for (std::size_t r = 0; r < expected.size(); ++r) {
      ExpectRecordEquals(expected[r], got[i][r].view());
    }
  }
#endif
}

namespace {

struct PreadBlockState {
  std::mutex mutex;
  std::condition_variable cv;
  std::string target_prefix;
  std::size_t entered{0};
  bool release{false};
};

PreadBlockState* g_pread_block_state = nullptr;

struct ScopedPreadBlockHook {
  explicit ScopedPreadBlockHook(PreadBlockState* state) {
    g_pread_block_state = state;
    detail::on_before_pread_for_testing = [](std::string_view path) {
      PreadBlockState* s = g_pread_block_state;
      if (s == nullptr || !path.starts_with(s->target_prefix)) return;
      std::unique_lock lock{s->mutex};
      ++s->entered;
      s->cv.notify_all();
      s->cv.wait(lock, [&] { return s->release; });
    };
  }
  ~ScopedPreadBlockHook() {
    if (g_pread_block_state != nullptr) {
      {
        const std::lock_guard lock{g_pread_block_state->mutex};
        g_pread_block_state->release = true;
      }
      g_pread_block_state->cv.notify_all();
    }
    detail::on_before_pread_for_testing = nullptr;
    g_pread_block_state = nullptr;
  }
};

}  // namespace

// REQ-RT-26: FileSource::view_at_least() releases DescriptorCache::mutex_
// before ::pread() and pins its descriptor against LRU eviction, so a slow
// ::pread() on source A never stalls DescriptorCache operations on source B
// and never lets LRU eviction close A's descriptor mid-read.
TEST_F(WindowedLogReaderLimits,
       SlowPreadDoesNotStallOtherSourcesOrEvictPinnedFd) {
  const std::string source_a = Path("pread_slow_a");
  const std::vector<ExpectedRecord> expected = WriteFixture(source_a);
  constexpr std::size_t kOtherLogs = 70;  // > DescriptorCache::kHeld (64)
  std::vector<std::string> others;
  others.reserve(kOtherLogs);
  for (std::size_t i = 0; i < kOtherLogs; ++i) {
    others.push_back(Path("pread_fast_" + std::to_string(i)));
    std::filesystem::copy_file(
        source_a, others.back(),
        std::filesystem::copy_options::overwrite_existing);
  }

  WindowedLogReader reader_a{source_a};
  PreadBlockState state;
  state.target_prefix = source_a;
  ScopedPreadBlockHook hook{&state};

  std::vector<ReadBack::Read> got_a;
  std::string error_a;
  std::jthread thread_a{[&] {
    try {
      LogReader::Record record;
      while (reader_a.next(record)) {
        got_a.push_back(
            {record.header, {record.payload.begin(), record.payload.end()}});
      }
    } catch (const std::exception& e) {
      error_a = e.what();
    }
  }};

  {
    std::unique_lock lock{state.mutex};
    state.cv.wait(lock, [&] { return state.entered >= 1; });
  }

  // While reader_a is blocked mid-::pread(), open and read > kHeld other logs,
  // exercising DescriptorCache::open(), hold(), and evict_oldest().
  for (const std::string& path : others) {
    WindowedLogReader reader_b{path};
    ExpectAllRecordsMatch(reader_b, expected);
  }

  {
    const std::lock_guard lock{state.mutex};
    state.release = true;
  }
  state.cv.notify_all();
  thread_a.join();

  EXPECT_EQ(error_a, "");
  ASSERT_EQ(got_a.size(), expected.size());
  for (std::size_t r = 0; r < expected.size(); ++r) {
    ExpectRecordEquals(expected[r], got_a[r].view());
  }
}

// REQ-RT-26: when all held DescriptorCache descriptors are pinned and no fd
// remains (EMFILE), DescriptorCache::evict_oldest() returns false and
// DescriptorCache::open() fails cleanly with EMFILE instead of looping forever.
TEST_F(WindowedLogReaderLimits,
       PinnedEntriesUnderDescriptorExhaustionFailCleanlyWithoutHanging) {
#if defined(_WIN32)
  GTEST_SKIP() << "RLIMIT_NOFILE descriptor exhaustion test is POSIX-only";
#else
  const std::string base = Path("pinned_exhaust_");
  const std::string extra = Path("extra_unpinned");
  const std::vector<ExpectedRecord> expected = WriteFixture(extra);
  constexpr std::size_t kPinned = 4;
  std::vector<std::string> paths;
  paths.reserve(kPinned);
  for (std::size_t i = 0; i < kPinned; ++i) {
    paths.push_back(base + std::to_string(i));
    std::filesystem::copy_file(
        extra, paths.back(), std::filesystem::copy_options::overwrite_existing);
  }

  std::vector<WindowedLogReader> readers;
  readers.reserve(kPinned);
  for (const std::string& path : paths) {
    readers.emplace_back(path);
  }

  const int lowest_free = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(lowest_free, 0);
  ASSERT_EQ(0, ::close(lowest_free));
  rlimit saved{};
  ASSERT_EQ(0, ::getrlimit(RLIMIT_NOFILE, &saved));
  rlimit lowered = saved;
  lowered.rlim_cur = static_cast<rlim_t>(lowest_free);
  ASSERT_EQ(0, ::setrlimit(RLIMIT_NOFILE, &lowered));

  PreadBlockState state;
  state.target_prefix = base;
  ScopedPreadBlockHook hook{&state};

  std::vector<std::vector<ReadBack::Read>> got(kPinned);
  std::vector<std::string> errors(kPinned);
  std::vector<std::jthread> workers;
  workers.reserve(kPinned);
  for (std::size_t i = 0; i < kPinned; ++i) {
    workers.emplace_back([&, i] {
      try {
        LogReader::Record record;
        while (readers[i].next(record)) {
          got[i].push_back(
              {record.header, {record.payload.begin(), record.payload.end()}});
        }
      } catch (const std::exception& e) {
        errors[i] = e.what();
      }
    });
  }

  {
    std::unique_lock lock{state.mutex};
    state.cv.wait(lock, [&] { return state.entered >= kPinned; });
  }

  // Read only once descriptors are free again: UBSan opens a pipe to check the
  // exception's type, and reports a valid object as invalid when it cannot.
  std::exception_ptr open_error;
  try {
    WindowedLogReader fail_reader{extra};
  } catch (...) {
    open_error = std::current_exception();
  }

  ASSERT_EQ(0, ::setrlimit(RLIMIT_NOFILE, &saved));
  int open_errno = 0;
  try {
    if (open_error) std::rethrow_exception(open_error);
    ADD_FAILURE() << "expected EMFILE failure when all descriptors are pinned";
  } catch (const std::system_error& e) {
    open_errno = e.code().value();
  }
  {
    const std::lock_guard lock{state.mutex};
    state.release = true;
  }
  state.cv.notify_all();
  workers.clear();

  EXPECT_EQ(open_errno, EMFILE);
  for (std::size_t i = 0; i < kPinned; ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(errors[i], "");
    ASSERT_EQ(got[i].size(), expected.size());
    for (std::size_t r = 0; r < expected.size(); ++r) {
      ExpectRecordEquals(expected[r], got[i][r].view());
    }
  }
#endif
}

// REQ-OPS-41
TEST_F(WindowedLogReaderLimits, StartWallNsMatchesLogReader) {
  const std::string path = Path("start_wall_ns");
  WriteFixture(path);
  constexpr std::int64_t kPinnedWallNs = 1'767'225'600'123'456'789LL;
  {
    std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
    ASSERT_TRUE(file.is_open());
    file.seekp(offsetof(FileHeader, start_wall_ns));
    file.write(reinterpret_cast<const char*>(&kPinnedWallNs),
               sizeof kPinnedWallNs);
    ASSERT_TRUE(file);
  }
  const LogReader reader{path};
  EXPECT_EQ(reader.start_wall_ns(), kPinnedWallNs);
  EXPECT_GT(reader.start_time().nanos(), 0);
}

TEST_F(LogCorruption, ScanSkipsAnIntactRecordFromAnotherLog) {
  const std::string path = Path("foreign_record");
  const std::string other = Path("foreign_record_source");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  WriteUncompressedFixture(other);

  const std::size_t target = expected.size() / 2;
  ASSERT_GT(expected[target].dispatch_index, 1u);
  const std::size_t foreign_offset = FixtureRecordOffset(expected, 1);
  const std::size_t foreign_bytes =
      sizeof(RecordHeader) + StoredSize(expected[1].payload);
  const std::size_t at = FixtureRecordOffset(expected, target);
  constexpr std::size_t kGarbageBytes = 16;
  SpliceForeignRecord(path, other, at, foreign_offset, foreign_bytes,
                      kGarbageBytes);

  LogReader reader{path};
  ExpectAllRecordsMatch(reader, expected);
  EXPECT_EQ(reader.damage().spans, 1u);
  EXPECT_EQ(reader.damage().first_offset, at);
  EXPECT_EQ(reader.damage().skipped_bytes, kGarbageBytes + foreign_bytes);
}

// REQ-OPS-12
TEST_F(LogCorruption, ScanSkipsAnotherLogsRecordInADispatchZeroLog) {
  struct Row {
    const char* name;
    std::uint64_t foreign_dispatch;
    std::int64_t foreign_first_ns;
  };
  const auto write = [](const std::string& file, std::uint64_t dispatch,
                        std::int64_t first_ns) {
    LogWriter::Options options;
    options.background = false;
    options.compress = false;
    LogWriter writer{file, "hardware_node", options};
    writer.start({}, MonotonicTime::from_nanos(first_ns));
    for (std::uint64_t k = 0; k < 6; ++k) {
      const MonotonicTime at = MonotonicTime::from_nanos(
          first_ns + 1000 * static_cast<std::int64_t>(k));
      writer.send({.dispatch_index = dispatch, .event_time = at, .now = at}, 0,
                  MakePayload(16, static_cast<int>(k) + 1), 0, k);
    }
    writer.flush();
  };
  const auto offsets = [](const std::string& file) {
    LogReader reader{file};
    LogReader::Record record;
    std::vector<std::size_t> found;
    while (reader.next(record)) found.push_back(record.offset);
    return found;
  };
  for (const Row& row : {Row{"an earlier bridge log", 0, 1'000'000},
                         Row{"a later event loop's log", 5, 9'000'000}}) {
    SCOPED_TRACE(row.name);
    const std::string path = Path("foreign_bridge_record");
    const std::string other = Path("foreign_bridge_record_source");
    write(other, row.foreign_dispatch, row.foreign_first_ns);
    write(path, 0, 2'000'000);
    const std::vector<std::size_t> own = offsets(path);
    const std::vector<std::size_t> foreign = offsets(other);
    ASSERT_EQ(own.size(), 6u);
    ASSERT_EQ(foreign.size(), 6u);
    const std::size_t at = own[3];
    const std::size_t foreign_bytes = FileSize(other) - foreign.back();
    constexpr std::size_t kGarbageBytes = 16;
    SpliceForeignRecord(path, other, at, foreign.back(), foreign_bytes,
                        kGarbageBytes);

    LogReader reader{path};
    LogReader::Record record;
    for (std::int64_t k = 0; k < 6; ++k) {
      SCOPED_TRACE(k);
      ASSERT_TRUE(reader.next(record));
      EXPECT_EQ(record.header.dispatch_index, 0u);
      EXPECT_EQ(record.header.now_ns, 2'000'000 + 1000 * k);
    }
    EXPECT_FALSE(reader.next(record));
    EXPECT_EQ(reader.damage().spans, 1u);
    EXPECT_EQ(reader.damage().first_offset, at);
    EXPECT_EQ(reader.damage().skipped_bytes, kGarbageBytes + foreign_bytes);
  }
}

void AppendRecord(const std::string& path, RecordHeader header,
                  std::span<const std::byte> stored) {
  header.magic = RECORD_MAGIC;
  header.stored_bytes = static_cast<std::uint32_t>(stored.size());
  header.crc32 = 0;
  header.crc32 =
      crc32(stored,
            crc32(std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&header), sizeof(header)}));
  std::ofstream out{path, std::ios::binary | std::ios::app};
  out.write(reinterpret_cast<const char*>(&header), sizeof(header));
  out.write(reinterpret_cast<const char*>(stored.data()),
            static_cast<std::streamsize>(stored.size()));
}

// REQ-OPS-41
TEST_F(LogCorruption, RecordClaimingGigabytesIsDamage) {
  const std::string path = Path("huge_claim");
  for (const std::uint16_t source_id : {1, 0, 7}) {
    SCOPED_TRACE(source_id);
    const std::vector<ExpectedRecord> expected = WriteFixture(path);
    const std::size_t intact = FileSize(path);
    RecordHeader huge{};
    huge.kind = static_cast<std::uint16_t>(EventKind::MESSAGE);
    huge.source_id = source_id;
    huge.dispatch_index = 51;
    huge.now_ns = 60'000;
    huge.payload_bytes = 0xFFFF'FFFFu;
    AppendRecord(path, huge, {});

    LogReader reader{path};
    LogReader::Record record;
    std::size_t count = 0;
    while (reader.next(record)) ++count;
    EXPECT_EQ(count, expected.size());
    EXPECT_EQ(reader.damage().tail_offset, intact);
    EXPECT_EQ(reader.damage().tail_bytes, sizeof(RecordHeader));

    const LogSummary summary = SummarizeLog(path);
    EXPECT_EQ(summary.record_count, expected.size());
    EXPECT_EQ(summary.damage.tail_bytes, sizeof(RecordHeader));
  }
}

// REQ-OPS-41
TEST_F(LogCorruption, RecordLargerThanItsSourceIsDamage) {
  const std::string path = Path("oversized_for_source");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  const std::size_t bad_offset = FileSize(path);
  RecordHeader header{};
  header.kind = static_cast<std::uint16_t>(EventKind::SEND);
  header.source_id = 2;
  header.dispatch_index = 51;
  header.now_ns = 60'000;
  header.payload_bytes = 33;
  const std::vector<std::byte> oversized = MakePayload(33, 5);
  AppendRecord(path, header, oversized);
  header.dispatch_index = 52;
  header.payload_bytes = 32;
  AppendRecord(path, header, MakePayload(32, 6));

  std::vector<std::uint64_t> dispatches;
  LogReader reader{path};
  LogReader::Record record;
  while (reader.next(record))
    dispatches.push_back(record.header.dispatch_index);
  const LogDamage damage = reader.damage();
  ASSERT_EQ(dispatches.size(), expected.size() + 1);
  EXPECT_EQ(dispatches.back(), 52u);
  EXPECT_EQ(damage.spans, 1u);
  EXPECT_EQ(damage.first_offset, bad_offset);
  EXPECT_EQ(damage.skipped_bytes, sizeof(RecordHeader) + oversized.size());
}

TEST_F(LogSummaryTest, MatchesTheReaderAndRejectsTheSameCorruption) {
  const std::string path = Path("summary");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  LogSummary summary = SummarizeLog(path);
  EXPECT_EQ(summary.record_count, expected.size());
  EXPECT_FALSE(summary.truncated);

  constexpr std::size_t kTailCutBytes = 20;
  std::filesystem::resize_file(path, FileSize(path) - kTailCutBytes);
  summary = SummarizeLog(path);
  LogReader reader{path};
  LogReader::Record record;
  while (reader.next(record)) {
  }
  EXPECT_EQ(summary.record_count, reader.record_count());
  EXPECT_TRUE(summary.truncated);
  EXPECT_TRUE(reader.truncated());

  WriteUncompressedFixture(path);
  FlipByte(path, sizeof(FileHeader) + 10);
  EXPECT_THROW(SummarizeLog(path), std::runtime_error);

  WriteUncompressedFixture(path);
  FlipByte(path, FixtureRecordOffset(expected, expected.size() / 2) + 8);
  {
    const std::vector<char> zeros(1000);
    std::ofstream out{path, std::ios::binary | std::ios::app};
    out.write(zeros.data(), static_cast<std::streamsize>(zeros.size()));
  }
  summary = SummarizeLog(path);
  LogReader damaged{path};
  while (damaged.next(record)) {
  }
  EXPECT_EQ(summary.record_count, expected.size() - 1);
  EXPECT_EQ(summary.record_count, damaged.record_count());
  EXPECT_TRUE(summary.truncated);
  EXPECT_EQ(summary.damage.spans, 1u);
  EXPECT_EQ(summary.damage.first_offset, damaged.damage().first_offset);
  EXPECT_EQ(summary.damage.skipped_bytes, damaged.damage().skipped_bytes);
  EXPECT_EQ(summary.damage.tail_bytes, 1000u);

  WriteUncompressedFixture(path);
  FlipByte(path, 0);
  EXPECT_THROW(SummarizeLog(path), std::runtime_error);
}

TEST_F(LogSummaryTest, VisitorSeesWhatTheReaderReturns) {
  const std::string path = Path("visit");
  const std::vector<ExpectedRecord> expected = WriteUncompressedFixture(path);
  FlipByte(path, FixtureRecordOffset(expected, expected.size() / 2) + 8);

  std::vector<std::pair<RecordHeader, std::vector<std::byte>>> visited;
  std::size_t entries = 0;
  LogSummary summary =
      VisitLog(path, {.manifest =
                          [&](std::span<const ManifestEntry> manifest) {
                            entries = manifest.size();
                            return true;
                          },
                      .record =
                          [&](const LogReader::Record& record) {
                            visited.emplace_back(
                                record.header,
                                std::vector<std::byte>(record.payload.begin(),
                                                       record.payload.end()));
                            return true;
                          }});
  LogReader reader{path};
  EXPECT_EQ(entries, reader.manifest().size());
  LogReader::Record record;
  std::size_t i = 0;
  while (reader.next(record)) {
    SCOPED_TRACE(i);
    ASSERT_LT(i, visited.size());
    EXPECT_EQ(
        std::memcmp(&visited[i].first, &record.header, sizeof(RecordHeader)),
        0);
    EXPECT_TRUE(std::ranges::equal(visited[i].second, record.payload));
    ++i;
  }
  EXPECT_EQ(i, visited.size());
  EXPECT_EQ(summary.damage.spans, 1u);

  summary = VisitLog(path, {.manifest = [](auto) { return false; },
                            .record = [](const auto&) { return true; }});
  EXPECT_EQ(summary.record_count, 0u);
  summary = VisitLog(
      path, {.record = [](const LogReader::Record&) { return false; }});
  EXPECT_EQ(summary.record_count, 1u);
}

// REQ-OPS-07: the session end's summary walks each log only to its size at
// open, so a log still growing cannot keep the walk going.
TEST_F(LogSummaryTest, VisitorSeesOnlyTheRecordsPresentAtOpen) {
  const std::string path = Path("visit_growing");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
  std::vector<char> records(FileSize(path) - RecordsOffset());
  {
    std::ifstream in{path, std::ios::binary};
    in.seekg(static_cast<std::streamoff>(RecordsOffset()));
    in.read(records.data(), static_cast<std::streamsize>(records.size()));
    ASSERT_TRUE(in);
  }

  const std::size_t cap = 2 * expected.size();
  std::size_t visited = 0;
  std::size_t appended = 0;
  const LogSummary summary = VisitLog(
      path, {.record = [&](const LogReader::Record& record) {
        if (visited < expected.size()) {
          EXPECT_EQ(record.header.dispatch_index,
                    expected[visited].dispatch_index);
        }
        std::ofstream out{path, std::ios::binary | std::ios::app};
        out.write(records.data(), static_cast<std::streamsize>(records.size()));
        out.flush();
        appended += out ? 1 : 0;
        return ++visited < cap;
      }});
  EXPECT_EQ(visited, expected.size());
  EXPECT_EQ(summary.record_count, expected.size());
  EXPECT_FALSE(summary.truncated);
  EXPECT_EQ(summary.damage.spans, 0u);

  ASSERT_EQ(appended, visited);
  const LogSummary grown = SummarizeLog(path);
  EXPECT_EQ(grown.record_count, expected.size() * (1 + appended));
  EXPECT_FALSE(grown.truncated);
  EXPECT_EQ(grown.damage.spans, 0u);
}

struct Walk {
  struct Visited {
    std::uint64_t offset{0};
    RecordHeader header{};
    std::vector<std::byte> payload;
  };
  std::vector<Visited> records;
  std::size_t manifest_entries{0};
  LogSummary summary;
};

Walk WalkLog(const std::string& path, std::uint64_t start_offset) {
  Walk walk;
  walk.summary =
      VisitLog(path,
               {.manifest =
                    [&](std::span<const ManifestEntry> entries) {
                      walk.manifest_entries = entries.size();
                      return true;
                    },
                .record =
                    [&](const LogReader::Record& record) {
                      walk.records.push_back(
                          {record.offset, record.header,
                           std::vector<std::byte>(record.payload.begin(),
                                                  record.payload.end())});
                      return true;
                    }},
               {.start_offset = start_offset});
  return walk;
}

// REQ-OPS-41: resuming at any returned record offset reproduces the exact
// records, payloads, and damage from that point on across rotated segments.
TEST_F(LogResume, EveryReturnedOffsetResumesWhereAFullReadWas) {
  for (const bool compress : {false, true}) {
    SCOPED_TRACE(compress ? "v9_compressed" : "v8_uncompressed");
    const std::string path = Path(compress ? "resume_v9" : "resume_v8");
    const std::uint64_t cap =
        kLogSegments * (RecordsOffset() + 10 * (sizeof(RecordHeader) + 16));
    {
      LogWriter::Options options{256, 64, /*background=*/false, cap};
      options.compress = compress;
      if (compress) options.block_target_bytes = 256;
      LogWriter writer{path, "resume", options};
      writer.start(MakeManifest(), {});
      const std::uint64_t count = compress ? 400u : 50u;
      for (std::uint64_t i = 1; i <= count; ++i) {
        Context context{};
        context.kind = EventKind::MESSAGE;
        context.source_id = 1;
        context.dispatch_index = i;
        context.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(i));
        context.now = context.event_time;
        writer.dispatch(context, MakePayload(16, static_cast<int>(i)));
      }
      writer.flush();
      ASSERT_FALSE(writer.failed()) << writer.error();
    }
    const std::vector<std::string> files = LogSegmentFiles(path);
    ASSERT_GE(files.size(), 4u);

    const std::string& damaged_file = files[files.size() / 2];
    const Walk before_damage = WalkLog(damaged_file, 0);
    ASSERT_GE(before_damage.records.size(), 3u);
    const std::uint64_t damaged_offset =
        before_damage.records[before_damage.records.size() / 2].offset;
    if (compress) {
      FlipByte(damaged_file,
               BlockFileOffsetOf(damaged_offset) + sizeof(BlockHeader));
    } else {
      FlipByte(damaged_file, damaged_offset + sizeof(RecordHeader));
    }

    for (const std::string& file : files) {
      SCOPED_TRACE(file);
      const Walk full = WalkLog(file, 0);
      ASSERT_FALSE(full.records.empty());
      ASSERT_EQ(full.summary.damage.spans, file == damaged_file ? 1u : 0u);
      for (std::size_t i = 0; i < full.records.size(); ++i) {
        const std::uint64_t offset = full.records[i].offset;
        SCOPED_TRACE("resumed at record " + std::to_string(i) + ", offset " +
                     std::to_string(offset));
        const Walk resumed = WalkLog(file, offset);
        EXPECT_EQ(resumed.manifest_entries, MakeManifest().size());
        ASSERT_EQ(resumed.records.size(), full.records.size() - i);
        for (std::size_t k = 0; k < resumed.records.size(); ++k) {
          const Walk::Visited& expected = full.records[i + k];
          const Walk::Visited& actual = resumed.records[k];
          EXPECT_EQ(actual.offset, expected.offset) << "record " << i + k;
          EXPECT_EQ(std::memcmp(&actual.header, &expected.header,
                                sizeof(RecordHeader)),
                    0)
              << "record " << i + k;
          EXPECT_EQ(actual.payload, expected.payload) << "record " << i + k;
        }
        const bool skips_damage =
            file == damaged_file && offset < damaged_offset;
        EXPECT_EQ(resumed.summary.damage.spans, skips_damage ? 1u : 0u);
        EXPECT_EQ(resumed.summary.damage.skipped_bytes,
                  skips_damage ? full.summary.damage.skipped_bytes : 0u);
        EXPECT_EQ(resumed.summary.record_count, resumed.records.size());
      }
    }
  }
}

TEST_F(LogResume, OffsetThatIsNotARecordIsRefused) {
  const std::string path = Path("resume_refused");
  RecordHeader embedded{};
  embedded.magic = RECORD_MAGIC;
  embedded.crc32 = crc32(std::span<const std::byte>{
      reinterpret_cast<const std::byte*>(&embedded), sizeof(embedded)});
  Manifest manifest = MakeManifest();
  manifest[1].schema.bfbs.assign(reinterpret_cast<const char*>(&embedded),
                                 sizeof(embedded));
  const std::uint64_t embedded_offset =
      sizeof(FileHeader) + manifest.size() * sizeof(ManifestEntry) +
      manifest[0].schema.name.size() + manifest[0].schema.bfbs.size() +
      manifest[1].schema.name.size();
  {
    LogWriter::Options options{LogWriter::kDefaultBufferBytes, 1,
                               /*background=*/false};
    options.compress = false;
    LogWriter writer{path, "resume_refused", options};
    writer.start(manifest, {});
    for (std::uint64_t i = 1; i <= 3; ++i) {
      DispatchSimple(writer, i, 16, static_cast<int>(i), /*source_id=*/1,
                     EventKind::MESSAGE);
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  std::vector<std::uint64_t> offsets;
  for (const auto& visited : WalkLog(path, 0).records) {
    offsets.push_back(visited.offset);
  }
  ASSERT_EQ(offsets.size(), 3u);
  FlipByte(path, offsets[2] + sizeof(RecordHeader));

  const struct {
    const char* what;
    std::uint64_t offset;
  } cases[] = {
      {"an intact record in the schema block", embedded_offset},
      {"one byte into a record", offsets[0] + 1},
      {"a damaged record", offsets[2]},
      {"the end of the file", FileSize(path)},
  };
  for (const auto& bad : cases) {
    SCOPED_TRACE(bad.what);
    WindowedLogReader reader{path};
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { reader.seek(bad.offset); }, {path}));
  }
  WindowedLogReader reader{path};
  reader.seek(offsets[1]);
  LogReader::Record record;
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.header.dispatch_index, 2u);

  // Compressed v9: refuse raw byte offsets, out-of-range in-block record
  // indices, mid-block file offsets, damaged blocks, and EOF.
  const std::string v9_path = Path("resume_refused_v9");
  {
    LogWriter writer{v9_path, "resume_refused_v9",
                     LogWriter::kDefaultBufferBytes};
    writer.start(manifest, {});
    for (std::uint64_t i = 1; i <= 3; ++i) {
      DispatchSimple(writer, i, 16, static_cast<int>(i), /*source_id=*/1,
                     EventKind::MESSAGE);
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  std::vector<std::uint64_t> v9_offsets;
  for (const auto& visited : WalkLog(v9_path, 0).records) {
    v9_offsets.push_back(visited.offset);
  }
  ASSERT_EQ(v9_offsets.size(), 3u);
  const std::uint64_t block0 = BlockFileOffsetOf(v9_offsets[0]);
  const std::uint64_t v9_bad[] = {
      0,
      embedded_offset,
      EncodeBlockRecordOffset(embedded_offset, 0),
      EncodeBlockRecordOffset(block0 + 1, 0),
      EncodeBlockRecordOffset(block0, 3),
      EncodeBlockRecordOffset(FileSize(v9_path), 0),
  };
  for (const std::uint64_t bad : v9_bad) {
    SCOPED_TRACE(bad);
    WindowedLogReader v9_reader{v9_path};
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { v9_reader.seek(bad); }, {v9_path}));
  }
  WindowedLogReader v9_reader{v9_path};
  v9_reader.seek(v9_offsets[1]);
  ASSERT_TRUE(v9_reader.next(record));
  EXPECT_EQ(record.header.dispatch_index, 2u);
}

long PeakRssKiB() {
  constexpr std::size_t kBytesPerKiB = 1024;
#if defined(_WIN32)
  PROCESS_MEMORY_COUNTERS pmc{};
  if (::K32GetProcessMemoryInfo(::GetCurrentProcess(), &pmc, sizeof(pmc)) ==
      0) {
    return 0;
  }
  return static_cast<long>(pmc.PeakWorkingSetSize / kBytesPerKiB);
#else
  rusage usage{};
  ::getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
  return usage.ru_maxrss / static_cast<long>(kBytesPerKiB);
#else
  return usage.ru_maxrss;
#endif
#endif
}

TEST_F(LogSummaryTest, PeakMemoryDoesNotScaleWithTheLog) {
  const std::string path = Path("summary_large");
  constexpr std::size_t kRecords = std::size_t{64} * 1024;
  constexpr std::size_t kPayload = 1040;
  {
    Manifest manifest = MakeManifest();
    manifest[1].message_bytes = kPayload;
    LogWriter writer{path, "large",
                     LogWriter::Options{1u << 20, 1, /*background=*/false}};
    writer.start(manifest, {});
    // High-entropy payloads keep the compressed v9 file > 64 MiB on disk so
    // the RSS check exercises streaming across ~1,000 blocks.
    std::vector<std::byte> payload(kPayload);
    std::uint64_t rng = 0xD1B54A32D192ED03ULL;
    Context context{};
    context.source_id = 1;
    for (std::size_t i = 0; i < kRecords; ++i) {
      for (std::size_t off = 0; off < kPayload; off += sizeof(rng)) {
        rng ^= rng << 13U;
        rng ^= rng >> 7U;
        rng ^= rng << 17U;
        std::memcpy(payload.data() + off, &rng, sizeof(rng));
      }
      context.dispatch_index = i;
      writer.dispatch(context, payload);
    }
    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
  }
  ASSERT_GT(FileSize(path), 64u << 20);
  const long before = PeakRssKiB();
  const LogSummary summary = SummarizeLog(path);
  const long grown = PeakRssKiB() - before;
  EXPECT_EQ(summary.record_count, kRecords);
  EXPECT_FALSE(summary.truncated);
  EXPECT_LT(grown, 8 * 1024) << "peak RSS grew by " << grown << " KiB";
}

}  // namespace
}  // namespace talos::event::log
