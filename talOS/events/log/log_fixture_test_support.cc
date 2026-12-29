#include "talOS/events/log/log_fixture_test_support.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/time.h"

namespace talos::event::log::log_test {

std::size_t StoredSize(const std::vector<std::byte>& payload) {
  std::size_t size = payload.size();
  while (size > 0 && payload[size - 1] == std::byte{0}) --size;
  return size;
}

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
                    std::uint16_t source_id, EventKind kind) {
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

std::vector<ExpectedRecord> WriteFixture(const std::string& path,
                                         std::size_t buffer_bytes) {
  return WriteFixtureWithOptions(
      path, LogWriter::Options{buffer_bytes, 1, /*background=*/false});
}

std::vector<ExpectedRecord> WriteUncompressedFixture(const std::string& path,
                                                     std::size_t buffer_bytes) {
  LogWriter::Options options{buffer_bytes, 1, /*background=*/false};
  options.compress = false;
  return WriteFixtureWithOptions(path, std::move(options));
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

std::size_t FixtureRecordOffset(const std::vector<ExpectedRecord>& expected,
                                std::size_t index) {
  std::size_t offset = RecordsOffset();
  for (std::size_t i = 0; i < index; ++i) {
    offset += sizeof(RecordHeader) + StoredSize(expected[i].payload);
  }
  return offset;
}

}  // namespace talos::event::log::log_test
