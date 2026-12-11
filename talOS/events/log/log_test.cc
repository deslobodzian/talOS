#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <ostream>
#include <ranges>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_file_sink.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/process/durable_sync.h"
#include "talOS/process/process.h"
#include "talOS/process/test_support.h"

namespace talos::event::log {
namespace {

using log_test::CloseLogDescriptor;
using log_test::GatedDispatch;
using log_test::GatedExit;
using log_test::GatedOptions;
using log_test::GatedSend;
using log_test::GatedTimer;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::OpenAtExit;
using log_test::ReadAll;
using log_test::ReadBack;
using log_test::RecordsOffset;
using log_test::WriteGate;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::ThrowsContaining;
#if defined(__linux__)
using log_test::NewThread;
using log_test::ThreadIds;
#endif

constexpr std::uint64_t kFixtureSession = 0x123456789ABCDEF0ULL;
constexpr std::int64_t kSecondNs = 1'000'000'000;
constexpr std::size_t kGatedPerChunk = 4096 / (sizeof(RecordHeader) + 64);

// Base fixture owning a self-cleaning ScopedTempDir for every log test.
class LogTest : public ::testing::Test {
 protected:
  std::string Path(std::string_view name) const {
    return dir_.file(std::string{name} + ".tlog").string();
  }
  ScopedTempDir dir_;
};

using LogWriterTest = LogTest;
using LogRoundTrip = LogTest;
using LogPadding = LogTest;
using LogCorruption = LogTest;
using LogTruncation = LogTest;
using LogFormatErrors = LogTest;
using WindowedLogReaderLimits = LogTest;
using LogGapTest = LogTest;
using LogBackgroundWriter = LogTest;
using LogDurability = LogTest;
using LogSummaryTest = LogTest;
using LogResume = LogTest;
using LogCapture = LogTest;

// What the writer stores of a payload: everything up to its last non-zero byte.
std::size_t StoredSize(const std::vector<std::byte>& payload) {
  std::size_t size = payload.size();
  while (size > 0 && payload[size - 1] == std::byte{0}) --size;
  return size;
}

struct ExpectedRecord {
  std::uint16_t kind{};
  std::uint16_t source_id{};
  std::uint64_t dispatch_index{};
  std::int64_t event_time_ns{};
  std::int64_t now_ns{};
  std::uint64_t sequence{};
  std::uint32_t aux{};
  std::vector<std::byte> payload;
  std::int64_t publish_time_ns{};
};

void ExpectRecordEquals(const ExpectedRecord& expected,
                        const LogReader::Record& actual) {
  EXPECT_EQ(actual.header.kind, expected.kind);
  EXPECT_EQ(actual.header.source_id, expected.source_id);
  EXPECT_EQ(actual.header.dispatch_index, expected.dispatch_index);
  EXPECT_EQ(actual.header.event_time_ns, expected.event_time_ns);
  EXPECT_EQ(actual.header.now_ns, expected.now_ns);
  EXPECT_EQ(actual.header.publish_time_ns, expected.publish_time_ns);
  EXPECT_EQ(actual.header.sequence, expected.sequence);
  EXPECT_EQ(actual.header.aux, expected.aux);
  ASSERT_EQ(actual.payload.size(), expected.payload.size());
  if (!expected.payload.empty()) {
    EXPECT_EQ(0, std::memcmp(actual.payload.data(), expected.payload.data(),
                             expected.payload.size()));
  }
}

void ExpectAllRecordsMatch(LogReader& reader,
                           const std::vector<ExpectedRecord>& expected) {
  LogReader::Record record;
  for (std::size_t i = 0; i < expected.size(); ++i) {
    SCOPED_TRACE(i);
    ASSERT_TRUE(reader.next(record));
    ExpectRecordEquals(expected[i], record);
  }
  EXPECT_FALSE(reader.next(record));
}

void DispatchSimple(LogWriter& writer, std::uint64_t dispatch_index,
                    std::size_t payload_bytes, int seed,
                    std::uint16_t source_id = 0,
                    EventKind kind = EventKind::TIMER) {
  Context context{};
  context.kind = kind;
  context.source_id = source_id;
  context.dispatch_index = dispatch_index;
  writer.dispatch(context, MakePayload(payload_bytes, seed));
}

std::vector<ExpectedRecord> WriteFixtureWithOptions(
    const std::string& path, LogWriter::Options options) {
  LogWriter writer{path, "talos_log_test", std::move(options), kFixtureSession};
  writer.start(MakeManifest(), MonotonicTime::from_nanos(42));
  std::vector<ExpectedRecord> expected;

  for (int i = 0; i < 50; ++i) {
    const auto source_id = static_cast<std::uint16_t>(i % 3);
    const std::vector<std::byte> payload =
        MakePayload(static_cast<std::size_t>((i * 7) % 37), i);
    Context context;
    context.kind = (i % 2 == 0) ? EventKind::TIMER : EventKind::MESSAGE;
    context.source_id = source_id;
    context.dispatch_index = static_cast<std::uint64_t>(i);
    context.event_time =
        MonotonicTime::from_nanos(static_cast<std::int64_t>(i) * 1000);
    context.now = MonotonicTime::from_nanos(i * 1000 + (i % 5) * 10);
    context.publish_time = context.kind == EventKind::MESSAGE
                               ? MonotonicTime::from_nanos(i * 1000 - 500)
                               : MonotonicTime{};
    context.sequence = static_cast<std::uint64_t>(i);
    context.dropped = static_cast<std::uint64_t>(i % 3);
    writer.dispatch(context, payload);
    expected.push_back({static_cast<std::uint16_t>(context.kind), source_id,
                        context.dispatch_index, context.event_time.nanos(),
                        context.now.nanos(), context.sequence,
                        static_cast<std::uint32_t>(context.dropped), payload,
                        context.publish_time.nanos()});

    if (i % 5 == 2) {
      const std::vector<std::byte> send_payload =
          MakePayload(static_cast<std::size_t>((i * 11) % 41), i + 2);
      const auto status = static_cast<std::uint32_t>(i);
      writer.send(context, source_id, send_payload, status,
                  /*sequence=*/3000 + i);
      expected.push_back({static_cast<std::uint16_t>(EventKind::SEND),
                          source_id, context.dispatch_index,
                          context.event_time.nanos(), context.now.nanos(),
                          static_cast<std::uint64_t>(3000 + i), status,
                          send_payload, context.now.nanos()});
    }
  }

  Context exit_context{};
  exit_context.kind = EventKind::EXIT;
  exit_context.dispatch_index = 50;
  exit_context.event_time = MonotonicTime::from_nanos(50'000);
  exit_context.now = MonotonicTime::from_nanos(50'010);
  exit_context.sequence = 50;
  writer.finish(exit_context);
  expected.push_back({static_cast<std::uint16_t>(EventKind::EXIT),
                      0,
                      50,
                      50'000,
                      50'010,
                      50,
                      0,
                      {}});
  writer.flush();
  EXPECT_FALSE(writer.failed()) << writer.error();
  return expected;
}

std::vector<ExpectedRecord> WriteFixture(
    const std::string& path,
    std::size_t buffer_bytes = LogWriter::kDefaultBufferBytes) {
  return WriteFixtureWithOptions(
      path, LogWriter::Options{buffer_bytes, 1, /*background=*/false});
}

void FlipByte(const std::string& path, std::size_t offset) {
  std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
  ASSERT_TRUE(file.is_open());
  file.seekg(static_cast<std::streamoff>(offset));
  char byte = 0;
  file.read(&byte, 1);
  byte = static_cast<char>(~byte);
  file.seekp(static_cast<std::streamoff>(offset));
  file.write(&byte, 1);
}

std::size_t FileSize(const std::string& path) {
  return static_cast<std::size_t>(std::filesystem::file_size(path));
}

std::vector<char> FileBytes(const std::string& path) {
  std::ifstream in{path, std::ios::binary};
  return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

std::vector<char> RecordBytes(const std::string& path) {
  std::vector<char> bytes = FileBytes(path);
  bytes.erase(bytes.begin(),
              bytes.begin() + static_cast<std::ptrdiff_t>(
                                  std::min(bytes.size(), sizeof(FileHeader))));
  return bytes;
}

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

std::size_t FixtureRecordOffset(const std::vector<ExpectedRecord>& expected,
                                std::size_t index) {
  std::size_t offset = RecordsOffset();
  for (std::size_t i = 0; i < index; ++i) {
    offset += sizeof(RecordHeader) + StoredSize(expected[i].payload);
  }
  return offset;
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

void SetVersion(const std::string& path, std::uint32_t version) {
  std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
  ASSERT_TRUE(file.is_open());
  file.seekp(static_cast<std::streamoff>(offsetof(FileHeader, version)));
  file.write(reinterpret_cast<const char*>(&version), sizeof(version));
}

void WriteGatedReference(const std::string& path, std::uint64_t last) {
  LogWriter writer{path, "gated", LogWriter::Options{4096, 1, false}};
  writer.start({}, {});
  for (std::uint64_t d = 1; d <= last; ++d) GatedDispatch(writer, d);
  GatedExit(writer, last + 1);
  writer.flush();
}

// Tracks fd -> path across LogFileSinkOps open/close/rename so durability
// tests can inspect or fault operations by target path.
struct TrackedSinkOps {
  std::mutex mutex;
  std::map<int, std::string> fd_paths;
  LogFileSinkOps ops;

  TrackedSinkOps() {
    ops.open = [this](const char* target, int flags, mode_t mode) {
      const int fd = (flags & O_CREAT) != 0 ? ::open(target, flags, mode)
                                            : ::open(target, flags);
      if (fd >= 0) {
        std::lock_guard lock{mutex};
        fd_paths[fd] = target;
      }
      return fd;
    };
    ops.close = [this](int fd) {
      {
        std::lock_guard lock{mutex};
        fd_paths.erase(fd);
      }
      return ::close(fd);
    };
    ops.rename = [this](const char* from, const char* to) {
      {
        std::lock_guard lock{mutex};
        for (auto& [open_fd, mapped] : fd_paths) {
          if (mapped == from) mapped = to;
        }
      }
      return ::rename(from, to);
    };
  }

  std::string PathOf(int fd) {
    std::lock_guard lock{mutex};
    const auto it = fd_paths.find(fd);
    return it != fd_paths.end() ? it->second : "<unknown>";
  }
};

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
  EXPECT_EQ(reader.format_version(), 8u);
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
    LogWriter writer{path, "padding", LogWriter::kDefaultBufferBytes};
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
}

TEST_F(LogPadding, StoredBytesBeyondThePayloadIsNotARecord) {
  const std::string path = Path("overstored");
  {
    LogWriter writer{path, "overstored", LogWriter::kDefaultBufferBytes};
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
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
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
    LogWriter writer{path, "false_magic", LogWriter::kDefaultBufferBytes};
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
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
  const std::size_t full_size = FileSize(path);
  const std::size_t last = FixtureRecordOffset(expected, expected.size() - 1);
  constexpr std::size_t kCut = 20;
  ASSERT_GT(full_size - last, kCut);
  ASSERT_EQ(0, ::truncate(path.c_str(), static_cast<off_t>(full_size - kCut)));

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
    const std::vector<ExpectedRecord> expected = WriteFixture(path);
    SetVersion(path, version);
    LogReader reader{path};
    EXPECT_EQ(reader.format_version(), version);
    ExpectAllRecordsMatch(reader, expected);
    EXPECT_TRUE(reader.damage().clean());
  }
  for (const std::uint32_t version : {4u, 6u, 9u}) {
    SCOPED_TRACE(version);
    WriteFixture(path);
    SetVersion(path, version);
    if (version == 4) {
      ASSERT_EQ(0, ::truncate(path.c_str(), 112));
    }
    EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
        [&] { LogReader reader{path}; },
        {"version " + std::to_string(version), "7 to 8"}));
  }
}

// REQ-OPS-15
TEST_F(WindowedLogReaderLimits, MoreReadersThanTheDescriptorLimit) {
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

// REQ-CONTRACT-20
TEST_F(LogGapTest, ReadersReturnAGapAndCountIt) {
  const std::string path = Path("gap_source");
  const std::string gapped = Path("gapped");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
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

// REQ-RT-11 REQ-OPS-44
TEST_F(LogDurability, FlushReportsFsyncFailure) {
  const std::string path = Path("flush_sync_closed");
  for (const bool background : {false, true}) {
    LogWriter writer{path, "sync_failure",
                     LogWriter::Options{4096, 2, background}};
    writer.start({}, {});
    writer.flush();
    ASSERT_TRUE(CloseLogDescriptor(path));
    EXPECT_FALSE(writer.failed());
    writer.flush();
    EXPECT_TRUE(writer.failed());
    EXPECT_TRUE(writer.incomplete());
    writer.flush();
    EXPECT_TRUE(writer.failed());
  }
}

// REQ-OPS-12: flush() durable-syncs once; destroying with no further writes
// skips redundant DurableSync, while post-flush writes or a failed flush still
// durable-sync on destruction.
TEST_F(LogDurability, DestructionSkipsRedundantDurableSyncAfterFlush) {
  const std::string path = Path("skip_redundant_durable_sync");
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background ? "background" : "synchronous");
    const auto make_opts = [&](std::atomic<int>& syncs, bool fail_first) {
      LogWriter::Options options{4096, 2, background};
      options.sync_interval = std::chrono::hours{1};
      options.sink_ops.durable_sync = [&, fail_first](int fd) {
        if (syncs.fetch_add(1) == 0 && fail_first) {
          errno = EIO;
          return -1;
        }
        return process::DurableSync(fd);
      };
      return options;
    };

    // Case 1: write, flush(), destroy with no further writes -> 1 durable sync.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "no_double_sync", make_opts(syncs, false)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        Context exit_ctx{};
        exit_ctx.kind = EventKind::EXIT;
        exit_ctx.dispatch_index = 2;
        writer.finish(exit_ctx);
        writer.flush();
        ASSERT_FALSE(writer.failed()) << writer.error();
        EXPECT_EQ(syncs.load(), 1);
      }
      EXPECT_EQ(syncs.load(), 1)
          << "destructor ran a redundant DurableSync after flush()";
    }
    // Case 2: write after flush() -> destructor durable-syncs the new bytes.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "dirty_after_flush", make_opts(syncs, false)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        writer.flush();
        ASSERT_EQ(syncs.load(), 1);
        DispatchSimple(writer, 2, 16, 2);
      }
      EXPECT_EQ(syncs.load(), 2)
          << "destructor skipped DurableSync after post-flush writes";
    }
    // Case 3: failed durable_sync during flush() leaves needs_durable_sync set.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "failed_flush_sync", make_opts(syncs, true)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        writer.flush();
        EXPECT_TRUE(writer.failed());
        ASSERT_EQ(syncs.load(), 1);
      }
      EXPECT_EQ(syncs.load(), 2)
          << "failed durable sync must not clear needs_durable_sync";
    }
  }
}

// REQ-OPS-12: when flush() coincides with a due periodic sync, the background
// writer skips periodic sync(false) so flush() does not stack fsyncs.
TEST_F(LogDurability, FlushSkipsCoincidingPeriodicSync) {
  const std::string path = Path("flush_skips_periodic_sync");
  std::mutex gate_mutex;
  std::condition_variable gate_cv;
  bool open_released = false;
  bool write_released = false;
  std::atomic<bool> open_entered{false};
  std::atomic<int> write_entries{0};
  std::atomic<int> periodic_syncs{0};
  std::atomic<int> durable_syncs{0};
  int periodic_at_durable = -1;
  std::uint64_t wakeups_at_durable = 999;
  const LogWriter* writer_ptr = nullptr;

  {
    LogWriter::Options options{4096, 2, /*background=*/true};
    options.write_interval = std::chrono::hours{1};
    options.sync_interval = std::chrono::nanoseconds{0};
    options.sink_ops.open = [&](const char* target, int flags, mode_t mode) {
      {
        std::unique_lock lock{gate_mutex};
        open_entered.store(true);
        gate_cv.notify_all();
        gate_cv.wait(lock, [&] { return open_released; });
      }
      return (flags & O_CREAT) != 0 ? ::open(target, flags, mode)
                                    : ::open(target, flags);
    };
    options.sink_ops.periodic_sync = [&](int) {
      periodic_syncs.fetch_add(1);
      return 0;
    };
    options.sink_ops.durable_sync = [&](int fd) {
      durable_syncs.fetch_add(1);
      if (periodic_at_durable < 0) {
        periodic_at_durable = periodic_syncs.load();
        wakeups_at_durable = writer_ptr->wakeups();
      }
      return process::DurableSync(fd);
    };
    options.before_write = [&] {
      std::unique_lock lock{gate_mutex};
      write_entries.fetch_add(1);
      gate_cv.notify_all();
      gate_cv.wait(lock, [&] { return write_released; });
    };
    options.before_flush_wait = [&] {
      {
        std::lock_guard lock{gate_mutex};
        write_released = true;
      }
      gate_cv.notify_all();
    };

    LogWriter writer{path, "flush_periodic", std::move(options)};
    writer_ptr = &writer;
    struct ReleaseGates {
      std::mutex& mutex;
      std::condition_variable& cv;
      bool& open_flag;
      bool& write_flag;
      ~ReleaseGates() {
        {
          std::lock_guard lock{mutex};
          open_flag = true;
          write_flag = true;
        }
        cv.notify_all();
      }
    } release_gates{gate_mutex, gate_cv, open_released, write_released};
    const auto entered = [&](const auto& done) {
      std::unique_lock lock{gate_mutex};
      return gate_cv.wait_for(lock, std::chrono::seconds{10}, done);
    };
    writer.start({}, {});
    ASSERT_TRUE(entered([&] { return open_entered.load(); }));
    DispatchSimple(writer, 1, 16, 1);
    {
      std::lock_guard lock{gate_mutex};
      open_released = true;
    }
    gate_cv.notify_all();
    ASSERT_TRUE(entered([&] { return write_entries.load() == 1; }));
    ASSERT_EQ(periodic_syncs.load(), 0);

    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
    EXPECT_EQ(periodic_at_durable, 0)
        << "writer ran periodic sync right before flush()'s DurableSync";
    EXPECT_EQ(wakeups_at_durable, 0u)
        << "writer polled wake while parked in flush_cv during drain()";
    EXPECT_EQ(durable_syncs.load(), 1);
  }
  EXPECT_EQ(durable_syncs.load(), 1);
}

// REQ-OPS-12: when a non-rotating byte cap trips after flush() cleared
// needs_durable_sync_, destruction still creates and durable-syncs `.capped`
// without re-syncing the log; an unopened sink never creates `.capped`.
TEST_F(LogDurability, DestructionMarksCappedWhenByteCapTripsAfterFlush) {
  {
    const std::string unopened = Path("unopened_sink");
    LogFileSink sink{unopened};
    sink.sync(/*durable=*/true, /*capture_stopped=*/true);
    EXPECT_FALSE(std::filesystem::exists(CappedMarkerPath(unopened)));
  }

  for (const bool background : {false, true}) {
    SCOPED_TRACE(background ? "background" : "synchronous");
    const std::string path = Path(background ? "byte_cap_bg" : "byte_cap_sync");
    const std::string marker = CappedMarkerPath(path);
    TrackedSinkOps tracked;
    std::atomic<int> log_durable_syncs{0};
    std::atomic<int> marker_durable_syncs{0};

    LogWriter::Options options{4096, 2, background};
    options.sync_interval = std::chrono::hours{1};
    options.max_bytes = sizeof(FileHeader) + sizeof(RecordHeader) + 16;
    options.sink_ops = tracked.ops;
    options.sink_ops.durable_sync = [&](int fd) {
      const std::string target = tracked.PathOf(fd);
      if (target == path) log_durable_syncs.fetch_add(1);
      if (target == marker) marker_durable_syncs.fetch_add(1);
      return process::DurableSync(fd);
    };

    {
      LogWriter writer{path, "cap_after_flush", std::move(options)};
      writer.start({}, {});
      DispatchSimple(writer, 1, 16, 1);
      writer.flush();
      ASSERT_FALSE(writer.failed()) << writer.error();
      ASSERT_FALSE(writer.capture_stopped());
      ASSERT_FALSE(std::filesystem::exists(marker));
      ASSERT_EQ(log_durable_syncs.load(), 1);
      ASSERT_EQ(marker_durable_syncs.load(), 0);

      DispatchSimple(writer, 2, 16, 2);
      ASSERT_TRUE(writer.capture_stopped());
      ASSERT_TRUE(writer.capped());
    }
    EXPECT_TRUE(std::filesystem::exists(marker));
    EXPECT_EQ(log_durable_syncs.load(), 1);
    EXPECT_EQ(marker_durable_syncs.load(), 1);
  }
}

struct SinkEvent {
  std::string op;
  std::string detail;
  std::optional<off_t> size;
  bool operator==(const SinkEvent& o) const {
    return op == o.op && detail == o.detail &&
           (!size.has_value() || !o.size.has_value() || *size == *o.size);
  }
};

std::ostream& operator<<(std::ostream& os, const SinkEvent& e) {
  os << e.op << "(" << e.detail;
  if (e.size) os << ", size=" << *e.size;
  return os << ")";
}

// REQ-OPS-12
TEST_F(LogDurability, RotateToDurableSyncsSegmentsMarkerAndDirectoryInOrder) {
  const std::string dir = dir_.file("rotate_ops12").string();
  ASSERT_TRUE(std::filesystem::create_directories(dir));
  const std::string path = dir + "/node.tlog";
  const std::string staged = path + ".next";
  const std::string marker = CappedMarkerPath(path);

  TrackedSinkOps tracked;
  std::vector<SinkEvent> events;
  const auto base_rename = tracked.ops.rename;
  tracked.ops.durable_sync = [&](int fd) {
    struct stat st {};
    const off_t size = ::fstat(fd, &st) == 0 ? st.st_size : -1;
    events.push_back({"durable_sync", tracked.PathOf(fd), size});
    return process::DurableSync(fd);
  };
  tracked.ops.rename = [&](const char* from, const char* to) {
    events.push_back({"rename", std::string{from} + "->" + to, 0});
    return base_rename(from, to);
  };
  tracked.ops.unlink = [&](const char* target) {
    events.push_back({"unlink", target, 0});
    return ::unlink(target);
  };

  const std::vector<std::byte> prefix = MakePayload(128, 1);
  const std::vector<std::byte> body0 = MakePayload(32, 2);
  const std::vector<std::byte> body1 = MakePayload(48, 3);
  const auto prefix_sz = static_cast<off_t>(prefix.size());

  LogFileSink sink{path, tracked.ops};
  sink.open_sync();
  sink.configure_segments(prefix, /*segment_count=*/2);
  sink.write_prefix_sync();
  ASSERT_EQ(sink.write_bytes(body0.data(), body0.size()), body0.size());

  // Segment 0 -> 1: under segment_count (2), no unlink yet.
  events.clear();
  sink.rotate_to(1);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_FALSE(sink.head_dropped());
  EXPECT_EQ(sink.file_segment(), 1u);
  EXPECT_EQ(
      events,
      (std::vector<SinkEvent>{
          {"durable_sync", path, prefix_sz + static_cast<off_t>(body0.size())},
          {"durable_sync", staged, prefix_sz},
          {"rename", path + "->" + LogSegmentPath(path, 0), 0},
          {"rename", staged + "->" + path, 0},
          {"durable_sync", dir, std::nullopt},
      }));

  // Segment 1 -> 2: reaches segment_count (2), `.capped` and dir sync first.
  ASSERT_EQ(sink.write_bytes(body1.data(), body1.size()), body1.size());
  events.clear();
  sink.rotate_to(2);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_TRUE(sink.head_dropped());
  EXPECT_EQ(sink.file_segment(), 2u);
  EXPECT_EQ(
      events,
      (std::vector<SinkEvent>{
          {"durable_sync", path, prefix_sz + static_cast<off_t>(body1.size())},
          {"durable_sync", staged, prefix_sz},
          {"durable_sync", marker, 0},
          {"durable_sync", dir, std::nullopt},
          {"rename", path + "->" + LogSegmentPath(path, 1), 0},
          {"rename", staged + "->" + path, 0},
          {"unlink", LogSegmentPath(path, 0), 0},
          {"durable_sync", dir, std::nullopt},
      }));

  // Segment 2 -> 3: `.capped` already durable; unlinks segment 1.
  events.clear();
  sink.rotate_to(3);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_EQ(sink.file_segment(), 3u);
  EXPECT_EQ(events, (std::vector<SinkEvent>{
                        {"durable_sync", path, std::nullopt},
                        {"durable_sync", staged, prefix_sz},
                        {"rename", path + "->" + LogSegmentPath(path, 2), 0},
                        {"rename", staged + "->" + path, 0},
                        {"unlink", LogSegmentPath(path, 1), 0},
                        {"durable_sync", dir, std::nullopt},
                    }));
}

// REQ-OPS-09
// REQ-OPS-14
TEST_F(LogDurability,
       RotateToAbortsWithoutUnlinkingOrLeakingStagedWhenMarkerOrDirSyncFails) {
  enum class Failure {
    kMarkerOpen,
    kMarkerSync,
    kDirSyncAfterMarker,
    kRenameActive,
  };
  for (const Failure failure :
       {Failure::kMarkerOpen, Failure::kMarkerSync,
        Failure::kDirSyncAfterMarker, Failure::kRenameActive}) {
    SCOPED_TRACE(static_cast<int>(failure));
    const std::string dir =
        dir_.file("rotate_fail_" + std::to_string(static_cast<int>(failure)))
            .string();
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const std::string path = dir + "/node.tlog";
    const std::string staged = path + ".next";
    const std::string marker = CappedMarkerPath(path);
    const std::string seg0 = LogSegmentPath(path, 0);

    TrackedSinkOps tracked;
    const auto base_open = tracked.ops.open;
    const auto base_rename = tracked.ops.rename;
    bool arm_failure = false;
    int rename_calls = 0;
    int seg0_unlinks = 0;

    tracked.ops.open = [&](const char* target, int flags, mode_t mode) {
      if (arm_failure && failure == Failure::kMarkerOpen &&
          std::string_view{target} == marker) {
        errno = ENOSPC;
        return -1;
      }
      return base_open(target, flags, mode);
    };
    tracked.ops.durable_sync = [&](int fd) {
      const std::string target = tracked.PathOf(fd);
      if (arm_failure &&
          ((failure == Failure::kMarkerSync && target == marker) ||
           (failure == Failure::kDirSyncAfterMarker && target == dir))) {
        errno = EIO;
        return -1;
      }
      return process::DurableSync(fd);
    };
    tracked.ops.rename = [&](const char* from, const char* to) {
      if (arm_failure) {
        ++rename_calls;
        if (failure == Failure::kRenameActive &&
            std::string_view{from} == path) {
          errno = EIO;
          return -1;
        }
      }
      return base_rename(from, to);
    };
    tracked.ops.unlink = [&](const char* target) {
      if (arm_failure && std::string_view{target} == seg0) ++seg0_unlinks;
      return ::unlink(target);
    };

    const std::vector<std::byte> prefix = MakePayload(128, 1);
    const std::vector<std::byte> body0 = MakePayload(32, 2);
    const std::vector<std::byte> body1 = MakePayload(48, 3);
    LogFileSink sink{path, tracked.ops};
    sink.open_sync();
    sink.configure_segments(prefix, /*segment_count=*/2);
    sink.write_prefix_sync();
    ASSERT_EQ(sink.write_bytes(body0.data(), body0.size()), body0.size());
    sink.rotate_to(1);
    ASSERT_FALSE(sink.failed()) << sink.error();
    ASSERT_TRUE(std::filesystem::exists(seg0));
    ASSERT_EQ(sink.write_bytes(body1.data(), body1.size()), body1.size());

    arm_failure = true;
    sink.rotate_to(2);
    EXPECT_TRUE(sink.failed());
    EXPECT_EQ(sink.file_segment(), 1u);
    EXPECT_EQ(seg0_unlinks, 0);
    EXPECT_TRUE(std::filesystem::exists(seg0));
    EXPECT_FALSE(std::filesystem::exists(staged))
        << "staged .next file leaked after rotation failure";
    if (failure != Failure::kRenameActive) {
      EXPECT_FALSE(sink.head_dropped());
      EXPECT_EQ(rename_calls, 0);
    } else {
      EXPECT_TRUE(sink.head_dropped());
    }
  }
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
  EXPECT_EQ(RecordBytes(path), RecordBytes(copy));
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
        EXPECT_EQ(RecordBytes(path), RecordBytes(copy));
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

void RewriteGapCause(const std::string& path, std::uint64_t offset,
                     const LogGap& gap, GapCause cause) {
  RecordHeader header{};
  header.kind = static_cast<std::uint16_t>(EventKind::GAP);
  header.source_id = GAP_SOURCE_ID;
  header.dispatch_index = gap.first_dispatch_index;
  header.event_time_ns = gap.start_ns;
  header.now_ns = gap.resumed_ns;
  GapRecord detail = gap.detail;
  detail.cause = static_cast<std::uint16_t>(cause);
  const std::span<const std::byte> stored = SealRecord(
      header, std::span<const std::byte>{
                  reinterpret_cast<const std::byte*>(&detail), sizeof(detail)});
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  file.seekp(static_cast<std::streamoff>(offset));
  file.write(reinterpret_cast<const char*>(&header), sizeof(header));
  file.write(reinterpret_cast<const char*>(stored.data()),
             static_cast<std::streamsize>(stored.size()));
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
    std::uint64_t offset = 0;
    {
      LogReader reader{whole};
      LogReader::Record record;
      for (std::size_t i = 0; i <= row.first; ++i) {
        ASSERT_TRUE(reader.next(record));
      }
      offset = record.offset;
    }
    const LogGap made = CopyWithGap(whole, copy, row.first, row.end);
    RewriteGapCause(copy, offset, made, GapCause::RECORD_TOO_LARGE);
    EXPECT_EQ(RecordBytes(path), RecordBytes(copy));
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

TEST_F(LogCorruption, ScanSkipsAnIntactRecordFromAnotherLog) {
  const std::string path = Path("foreign_record");
  const std::string other = Path("foreign_record_source");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
  WriteFixture(other);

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
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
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
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
  LogSummary summary = SummarizeLog(path);
  EXPECT_EQ(summary.record_count, expected.size());
  EXPECT_FALSE(summary.truncated);

  ASSERT_EQ(0,
            ::truncate(path.c_str(), static_cast<off_t>(FileSize(path) - 20)));
  summary = SummarizeLog(path);
  LogReader reader{path};
  LogReader::Record record;
  while (reader.next(record)) {
  }
  EXPECT_EQ(summary.record_count, reader.record_count());
  EXPECT_TRUE(summary.truncated);
  EXPECT_TRUE(reader.truncated());

  WriteFixture(path);
  FlipByte(path, sizeof(FileHeader) + 10);
  EXPECT_THROW(SummarizeLog(path), std::runtime_error);

  WriteFixture(path);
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

  WriteFixture(path);
  FlipByte(path, 0);
  EXPECT_THROW(SummarizeLog(path), std::runtime_error);
}

TEST_F(LogSummaryTest, VisitorSeesWhatTheReaderReturns) {
  const std::string path = Path("visit");
  const std::vector<ExpectedRecord> expected = WriteFixture(path);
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
  const std::string path = Path("resume");
  const std::uint64_t cap =
      kLogSegments * (RecordsOffset() + 10 * (sizeof(RecordHeader) + 16));
  {
    LogWriter writer{path, "resume",
                     LogWriter::Options{256, 64, /*background=*/false, cap}};
    writer.start(MakeManifest(), {});
    for (std::uint64_t i = 1; i <= 50; ++i) {
      Context context{};
      context.kind = EventKind::MESSAGE;
      context.source_id = 1;
      context.dispatch_index = i;
      context.event_time =
          MonotonicTime::from_nanos(static_cast<std::int64_t>(i));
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
  FlipByte(damaged_file, damaged_offset + sizeof(RecordHeader));

  for (const std::string& file : files) {
    SCOPED_TRACE(file);
    const Walk full = WalkLog(file, 0);
    ASSERT_FALSE(full.records.empty());
    ASSERT_EQ(full.summary.damage.spans, file == damaged_file ? 1u : 0u);
    for (std::size_t i = 0; i < full.records.size(); ++i) {
      const std::uint64_t offset = full.records[i].offset;
      SCOPED_TRACE("resumed at record " + std::to_string(i) + ", byte " +
                   std::to_string(offset));
      const Walk resumed = WalkLog(file, offset);
      EXPECT_EQ(resumed.manifest_entries, MakeManifest().size());
      ASSERT_EQ(resumed.records.size(), full.records.size() - i);
      for (std::size_t k = 0; k < resumed.records.size(); ++k) {
        const Walk::Visited& expected = full.records[i + k];
        const Walk::Visited& actual = resumed.records[k];
        EXPECT_EQ(actual.offset, expected.offset) << "record " << i + k;
        EXPECT_EQ(
            std::memcmp(&actual.header, &expected.header, sizeof(RecordHeader)),
            0)
            << "record " << i + k;
        EXPECT_EQ(actual.payload, expected.payload) << "record " << i + k;
      }
      const bool skips_damage = file == damaged_file && offset < damaged_offset;
      EXPECT_EQ(resumed.summary.damage.spans, skips_damage ? 1u : 0u);
      EXPECT_EQ(resumed.summary.damage.skipped_bytes,
                skips_damage ? full.summary.damage.skipped_bytes : 0u);
      EXPECT_EQ(resumed.summary.record_count, resumed.records.size());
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
    LogWriter writer{path, "resume_refused", LogWriter::kDefaultBufferBytes};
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
}

long PeakRssKiB() {
  rusage usage{};
  ::getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
  return usage.ru_maxrss / 1024;
#else
  return usage.ru_maxrss;
#endif
}

TEST_F(LogSummaryTest, PeakMemoryDoesNotScaleWithTheLog) {
  const std::string path = Path("summary_large");
  constexpr std::size_t kRecords = std::size_t{64} * 1024;
  constexpr std::size_t kPayload = 1000;
  {
    Manifest manifest = MakeManifest();
    manifest[1].message_bytes = kPayload;
    LogWriter writer{path, "large",
                     LogWriter::Options{1u << 20, 1, /*background=*/false}};
    writer.start(manifest, {});
    const std::vector<std::byte> payload = MakePayload(kPayload, 1);
    Context context{};
    context.source_id = 1;
    for (std::size_t i = 0; i < kRecords; ++i) {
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

// REQ-OPS-09
TEST_F(LogCapture, ByteCapKeepsTheNewestRecords) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "tail_bg" : "tail_sync");
    const std::uint64_t cap =
        4 * (RecordsOffset() + sizeof(RecordHeader) + 128);
    constexpr std::uint64_t kRecords = 40;
    {
      LogWriter writer{path, "tail",
                       LogWriter::Options{256, 64, background, cap}};
      writer.start(MakeManifest(), {});
      for (std::uint64_t i = 1; i <= kRecords; ++i) {
        DispatchSimple(writer, i, 16, static_cast<int>(i));
      }
      writer.flush();
      EXPECT_TRUE(writer.capped());
      EXPECT_FALSE(writer.capture_stopped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    const std::vector<std::string> files = LogSegmentFiles(path);
    ASSERT_EQ(files.size(), 4u);
    EXPECT_EQ(files.back(), path);
    std::uint64_t total = 0;
    std::vector<std::uint64_t> kept;
    for (const auto& file : files) {
      total += FileSize(file);
      LogReader reader{file};
      LogReader::Record record;
      while (reader.next(record)) kept.push_back(record.header.dispatch_index);
      EXPECT_FALSE(reader.truncated()) << file;
    }
    EXPECT_LE(total, cap);
    ASSERT_GE(kept.size(), 6u);
    for (std::size_t i = 0; i < kept.size(); ++i) {
      EXPECT_EQ(kept[i], kRecords - kept.size() + 1 + i);
    }
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
  }
}

TEST_F(LogCapture, ByteCapStopsCaptureAndLeavesAValidMarkedLog) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "capped_bg" : "capped_sync");
    constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
    const std::uint64_t cap = RecordsOffset() + 3 * kRecord + kRecord / 2;
    {
      LogWriter writer{path, "capped",
                       LogWriter::Options{256, 4, background, cap}};
      writer.start(MakeManifest(), {});
      for (std::uint64_t i = 1; i <= 10; ++i) {
        DispatchSimple(writer, i, 16, static_cast<int>(i));
      }
      EXPECT_TRUE(writer.capped());
      EXPECT_TRUE(writer.capture_stopped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_LE(FileSize(path), cap);
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    LogReader reader{path};
    LogReader::Record record;
    while (reader.next(record)) {
    }
    EXPECT_EQ(reader.record_count(), 3u);
    EXPECT_FALSE(reader.truncated());
    EXPECT_EQ(SummarizeLog(path).record_count, 3u);
  }
}

// REQ-RT-11
TEST_F(LogCapture, AGapWhoseResumeCrossesTheCapStopsCapture) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "gap_cap_bg" : "gap_cap_sync");
    constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
    const std::uint64_t cap = RecordsOffset() + kRecord + sizeof(RecordHeader);
    {
      LogWriter writer{path, "gap_cap",
                       LogWriter::Options{256, 4, background, cap}};
      writer.start(MakeManifest(), {});
      DispatchSimple(writer, 1, 16, 1);
      DispatchSimple(writer, 2, 1024, 2);
      ASSERT_TRUE(writer.losing());
      ASSERT_FALSE(writer.capture_stopped());
      DispatchSimple(writer, 3, 16, 3);
      EXPECT_FALSE(writer.losing());
      EXPECT_TRUE(writer.capture_stopped());
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_TRUE(writer.incomplete());
      EXPECT_FALSE(writer.failed()) << writer.error();
      writer.flush();
    }
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    const ReadBack back = ReadAll(path, false);
    ASSERT_EQ(back.records.size(), 1u);
    EXPECT_EQ(back.records[0].header.dispatch_index, 1u);
    EXPECT_EQ(back.gaps, 0u);
  }
}

TEST_F(LogCapture, BudgetTooSmallForHeaderDoesNotGrowOrStopTheNode) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path =
        Path(background ? "no_header_bg" : "no_header_sync");
    {
      LogWriter writer{path, "tiny", LogWriter::Options{256, 1, background, 1}};
      writer.start(MakeManifest(), {});
      writer.dispatch({}, MakePayload(16, 1));
      writer.flush();
      EXPECT_TRUE(writer.capped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    EXPECT_EQ(FileSize(CappedMarkerPath(path)), 0u);
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSendsUnderTinyCapDoNotFailWriter) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  const std::uint64_t tiny_cap = RecordsOffset() - 1;
  ASSERT_GT(tiny_cap, 2 * kRecord);

  for (const bool background : {false, true}) {
    for (const std::size_t chunk_bytes :
         {std::size_t{256}, std::size_t{kRecord}}) {
      SCOPED_TRACE(::testing::Message() << "background=" << background
                                        << " chunk_bytes=" << chunk_bytes);
      const std::string path =
          Path(std::string{"prestart_tiny_"} + (background ? "bg_" : "sync_") +
               std::to_string(chunk_bytes));
      const std::string marker = CappedMarkerPath(path);
      {
        LogWriter writer{
            path, "prestart_tiny",
            LogWriter::Options{chunk_bytes, 4, background, tiny_cap}};
        writer.send({}, 2, MakePayload(16, 1), 0, 1);
        writer.send({}, 2, MakePayload(16, 2), 0, 2);
        writer.start(MakeManifest(), {});
        writer.send({}, 2, MakePayload(16, 3), 0, 3);
        writer.flush();
        EXPECT_TRUE(writer.capped());
        EXPECT_TRUE(writer.capture_stopped());
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      EXPECT_FALSE(std::filesystem::exists(path));
      EXPECT_TRUE(std::filesystem::exists(marker));
      EXPECT_EQ(FileSize(marker), 0u);
    }
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSynchronousSendsWaitForFileHeader) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  struct Case {
    const char* name;
    std::size_t chunk_bytes;
    std::chrono::nanoseconds sync_interval;
  };
  for (const Case& c : {Case{"chunk_full", kRecord, std::chrono::seconds{1}},
                        Case{"sync_due", 4096, std::chrono::nanoseconds{0}}}) {
    SCOPED_TRACE(c.name);
    const std::string path = Path(std::string{"prestart_sync_"} + c.name);
    {
      LogWriter::Options options{c.chunk_bytes, 1, /*background=*/false};
      options.sync_interval = c.sync_interval;
      LogWriter writer{path, "prestart_sync", options};
      for (int i = 1; i <= 3; ++i)
        writer.send({}, 2, MakePayload(16, i), 0,
                    static_cast<std::uint64_t>(i));
      writer.start(MakeManifest(), {});
      for (int i = 4; i <= 5; ++i)
        writer.send({}, 2, MakePayload(16, i), 0,
                    static_cast<std::uint64_t>(i));
      writer.flush();
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    const ReadBack back = ReadAll(path, false);
    EXPECT_TRUE(back.damage.clean());
    ASSERT_EQ(back.records.size(), 5u);
    for (std::size_t i = 0; i < 5u; ++i) {
      EXPECT_EQ(back.records[i].header.kind,
                static_cast<std::uint16_t>(EventKind::SEND));
      EXPECT_EQ(back.records[i].header.sequence, i + 1);
      EXPECT_EQ(back.records[i].payload,
                MakePayload(16, static_cast<int>(i + 1)));
    }
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSendsCountTowardByteCapAndSegmentBudget) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  for (const bool background : {false, true}) {
    const std::string mode = background ? "bg" : "sync";
    SCOPED_TRACE(mode);

    // Non-rotating cases: (1) 2 pre-start + 5 post-start under 3-record cap,
    // (2) 4 pre-start + 0 post-start under 2-record cap.
    struct NonRotCase {
      const char* tag;
      int pre;
      int post;
      std::size_t keep;
    };
    for (const NonRotCase& c :
         {NonRotCase{"nonrot", 2, 5, 3}, NonRotCase{"over", 4, 0, 2}}) {
      const std::string path =
          Path(std::string{"prestart_"} + c.tag + "_" + mode);
      const std::uint64_t cap = RecordsOffset() + c.keep * kRecord;
      {
        LogWriter writer{path, c.tag,
                         LogWriter::Options{256, 4, background, cap}};
        for (int i = 1; i <= c.pre; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.start(MakeManifest(), {});
        for (int i = c.pre + 1; i <= c.pre + c.post; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.flush();
        EXPECT_TRUE(writer.capped());
        EXPECT_TRUE(writer.capture_stopped());
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      EXPECT_LE(FileSize(path), cap);
      EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
      const ReadBack back = ReadAll(path, false);
      EXPECT_TRUE(back.damage.clean());
      ASSERT_EQ(back.records.size(), c.keep);
      for (std::size_t i = 0; i < c.keep; ++i) {
        EXPECT_EQ(back.records[i].header.sequence, i + 1);
      }
    }

    // Rotating cap: 4 segments; pre-start records count toward segment 0.
    {
      const std::string path = Path("prestart_rot_" + mode);
      const std::uint64_t segment_cap =
          RecordsOffset() + sizeof(RecordHeader) + 128;
      const std::uint64_t cap = 4 * segment_cap;
      {
        LogWriter writer{path, "cap_rot",
                         LogWriter::Options{256, 16, background, cap}};
        writer.send({}, 2, MakePayload(16, 1), 0, 1);
        writer.send({}, 2, MakePayload(16, 2), 0, 2);
        writer.start(MakeManifest(), {});
        for (int i = 3; i <= 6; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.flush();
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      const std::vector<std::string> files = LogSegmentFiles(path);
      ASSERT_GE(files.size(), 2u);
      std::uint64_t total = 0;
      for (const auto& file : files) {
        const std::uint64_t sz = FileSize(file);
        EXPECT_LE(sz, segment_cap) << file;
        total += sz;
        LogReader reader{file};
        LogReader::Record record;
        while (reader.next(record)) {
        }
        EXPECT_FALSE(reader.truncated()) << file;
      }
      EXPECT_LE(total, cap);
    }
  }
}

std::vector<std::string> WriteTimedLog(const std::string& path,
                                       const LogWriter::Options& options,
                                       const std::vector<std::int64_t>& times) {
  for (const auto& file : LogSegmentFiles(path)) ::unlink(file.c_str());
  ::unlink(CappedMarkerPath(path).c_str());
  {
    LogWriter writer{path, "timed", options};
    writer.start(MakeManifest(), {});
    for (std::size_t i = 0; i < times.size(); ++i) {
      Context context{};
      context.dispatch_index = i + 1;
      context.now = MonotonicTime::from_nanos(times[i]);
      writer.dispatch(context, MakePayload(16, static_cast<int>(i + 1)));
    }
    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
    EXPECT_FALSE(writer.capture_stopped());
  }
  return LogSegmentFiles(path);
}

double KeptSpanSeconds(const std::vector<std::string>& files) {
  std::int64_t first = 0;
  std::int64_t last = 0;
  bool any = false;
  for (const auto& file : files) {
    LogReader reader{file};
    LogReader::Record record;
    while (reader.next(record)) {
      if (!any) first = record.header.now_ns;
      last = record.header.now_ns;
      any = true;
    }
    EXPECT_FALSE(reader.truncated()) << file;
  }
  return static_cast<double>(last - first) / 1e9;
}

std::vector<std::int64_t> EveryPeriod(std::int64_t period_ns,
                                      std::int64_t until_ns) {
  std::vector<std::int64_t> times;
  for (std::int64_t t = 0; t < until_ns; t += period_ns) times.push_back(t);
  return times;
}

// REQ-OPS-32. With a window W, a capped log keeps between 7/8 of W and W of
// its newest record time whatever its rate, while its bytes fit.
TEST_F(LogCapture, WindowEndsSegmentsOnRecordTime) {
  constexpr std::int64_t kRecord = sizeof(RecordHeader) + 16;
  const auto slow = EveryPeriod(kSecondNs / 10, 10 * kSecondNs + kSecondNs / 2);
  const auto fast =
      EveryPeriod(kSecondNs / 1000, 10 * kSecondNs + kSecondNs / 2);
  const std::uint64_t cap =
      8 * (RecordsOffset() + static_cast<std::uint64_t>(1250 * kRecord));
  LogWriter::Options options{64u << 10, 1, /*background=*/false, cap};
  options.window = std::chrono::seconds{8};
  const std::string path = Path("window");
  for (const auto* times : {&slow, &fast}) {
    const auto files = WriteTimedLog(path, options, *times);
    EXPECT_EQ(files.size(), kLogSegments);
    const double span = KeptSpanSeconds(files);
    EXPECT_GE(span, 7.0) << times->size() << " records";
    EXPECT_LE(span, 8.0) << times->size() << " records";
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
  }

  LogWriter::Options small = options;
  small.max_bytes = cap / 2;
  std::uint64_t total = 0;
  const auto bound = WriteTimedLog(path, small, fast);
  for (const auto& file : bound) total += FileSize(file);
  EXPECT_LE(total, small.max_bytes);
  EXPECT_LT(KeptSpanSeconds(bound), 5.0);

  LogWriter::Options bytes_only = options;
  bytes_only.window = {};
  LogWriter::Options uncapped = options;
  uncapped.max_bytes = 0;
  for (const auto& unrotated : {bytes_only, uncapped}) {
    const auto files = WriteTimedLog(path, unrotated, slow);
    EXPECT_EQ(files.size(), 1u);
    EXPECT_GT(KeptSpanSeconds(files), 10.0);
  }
}

TEST_F(LogCapture, WindowIgnoresAClockThatDoesNotAdvance) {
  const std::string path = Path("window_clock");
  LogWriter::Options options{256, 1, /*background=*/false,
                             8 * (RecordsOffset() + 16384)};
  options.window = std::chrono::seconds{8};
  std::vector<std::int64_t> times(100, 5 * kSecondNs);
  times.insert(times.end(), {4 * kSecondNs, 0, 5 * kSecondNs + kSecondNs / 2,
                             35 * kSecondNs, 35 * kSecondNs});
  const auto files = WriteTimedLog(path, options, times);
  ASSERT_EQ(files.size(), 2u);
  LogReader reader{files.back()};
  LogReader::Record record;
  std::vector<std::int64_t> newest;
  while (reader.next(record)) newest.push_back(record.header.now_ns);
  EXPECT_EQ(newest,
            (std::vector<std::int64_t>{35 * kSecondNs, 35 * kSecondNs}));
}

// REQ-OPS-32. No window ends a segment sooner than sync_interval of record time
// after its first record.
TEST_F(LogCapture, WindowNeverEndsASegmentSoonerThanTheSyncInterval) {
  constexpr std::int64_t kRecord = sizeof(RecordHeader) + 16;
  const std::string path = Path("window_floor");
  LogWriter::Options options{
      64u << 10, 1, /*background=*/false,
      8 * (RecordsOffset() + static_cast<std::uint64_t>(2000 * kRecord))};
  options.window = std::chrono::nanoseconds{1};
  options.sync_interval = std::chrono::milliseconds{500};
  const auto files = WriteTimedLog(
      path, options,
      EveryPeriod(kSecondNs / 1000, 10 * kSecondNs + kSecondNs / 2));
  ASSERT_EQ(files.size(), kLogSegments);
  std::vector<std::int64_t> starts;
  for (const auto& file : files) {
    LogReader reader{file};
    LogReader::Record record;
    ASSERT_TRUE(reader.next(record)) << file;
    starts.push_back(record.header.now_ns);
  }
  for (std::size_t i = 1; i < starts.size(); ++i) {
    EXPECT_EQ(starts[i] - starts[i - 1], kSecondNs / 2) << files[i];
  }
}

TEST_F(LogCapture, UncappedWriterLeavesNoMarker) {
  const std::string path = Path("uncapped");
  WriteFixture(path);
  EXPECT_FALSE(std::filesystem::exists(CappedMarkerPath(path)));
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

// REQ-OPS-14, REQ-OPS-15: FindLogFiles and LogSegmentFiles must not throw
// std::filesystem::filesystem_error on unreadable directories, symlink loops,
// or concurrent directory mutations.
TEST_F(LogCapture, FindLogFilesAndLogSegmentFilesHandleDirectoryErrors) {
  namespace fs = std::filesystem;
  const fs::path root = dir_.path();
  std::error_code ec;

  const fs::path valid_dir = root / "valid";
  const fs::path base_log = dir_.write("valid/alpha.tlog", "");
  const fs::path seg0 = dir_.write("valid/alpha.segment0.tlog", "");
  const fs::path seg2 = dir_.write("valid/alpha.segment2.tlog", "");
  const fs::path other_log = dir_.write("valid/beta.tlog", "");
  dir_.write("valid/notes.txt", "");
  EXPECT_EQ(FindLogFiles(valid_dir.string()),
            (std::vector<std::string>{seg0.string(), seg2.string(),
                                      base_log.string(), other_log.string()}));
  EXPECT_EQ(LogSegmentFiles(base_log.string()),
            (std::vector<std::string>{seg0.string(), seg2.string(),
                                      base_log.string()}));

  const fs::path missing = root / "does_not_exist";
  EXPECT_NO_THROW(EXPECT_EQ(FindLogFiles(missing.string()),
                            (std::vector<std::string>{missing.string()})));
  EXPECT_NO_THROW(
      EXPECT_TRUE(LogSegmentFiles((missing / "alpha.tlog").string()).empty()));

  const fs::path loop_a = root / "loop_a";
  const fs::path loop_b = root / "loop_b";
  fs::create_symlink(loop_b, loop_a, ec);
  fs::create_symlink(loop_a, loop_b, ec);
  ASSERT_FALSE(ec) << ec.message();
  EXPECT_NO_THROW(EXPECT_EQ(FindLogFiles(loop_a.string()),
                            (std::vector<std::string>{loop_a.string()})));
  EXPECT_NO_THROW(
      EXPECT_TRUE(LogSegmentFiles((loop_a / "alpha.tlog").string()).empty()));

  if (::geteuid() != 0) {
    const fs::path unreadable = root / "unreadable";
    dir_.write("unreadable/alpha.tlog", "");
    ASSERT_EQ(::chmod(unreadable.c_str(), 0), 0);
    EXPECT_NO_THROW(EXPECT_TRUE(FindLogFiles(unreadable.string()).empty()));
    EXPECT_NO_THROW(EXPECT_TRUE(
        LogSegmentFiles((unreadable / "alpha.tlog").string()).empty()));
    ::chmod(unreadable.c_str(), 0700);
  }

  const fs::path churn_dir = root / "churn";
  ASSERT_TRUE(fs::create_directories(churn_dir, ec));
  std::atomic<bool> stop{false};
  std::thread mutator{[&] {
    for (int i = 0; !stop.load(std::memory_order_relaxed); ++i) {
      const fs::path p =
          churn_dir / ("alpha.segment" + std::to_string(i % 16) + ".tlog");
      if ((i / 16) % 2 == 0) {
        std::ofstream file{p};
        (void)file.good();
      } else {
        std::error_code rm_ec;
        fs::remove(p, rm_ec);
      }
    }
  }};
  for (int i = 0; i < 50; ++i) {
    EXPECT_NO_THROW((void)FindLogFiles(churn_dir.string()));
    EXPECT_NO_THROW((void)LogSegmentFiles((churn_dir / "alpha.tlog").string()));
  }
  stop.store(true, std::memory_order_relaxed);
  mutator.join();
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

}  // namespace
}  // namespace talos::event::log
