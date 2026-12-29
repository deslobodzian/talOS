#pragma once

// Shared fixture base class, record expectations, and log fixture writers for
// the split event log test targets (log_test, log_writer_test,
// log_capture_test).

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/context.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/process/test_support.h"

namespace talos::event::log::log_test {

inline constexpr std::uint64_t kFixtureSession = 0x123456789ABCDEF0ULL;

// Base fixture owning a self-cleaning ScopedTempDir for every log test.
class LogTest : public ::testing::Test {
 protected:
  std::string Path(std::string_view name) const {
    return dir_.file(std::string{name} + ".tlog").string();
  }
  ::talos::testing::ScopedTempDir dir_;
};

// What the writer stores of a payload: everything up to its last non-zero byte.
std::size_t StoredSize(const std::vector<std::byte>& payload);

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
                        const LogReader::Record& actual);

void ExpectAllRecordsMatch(LogReader& reader,
                           const std::vector<ExpectedRecord>& expected);

void DispatchSimple(LogWriter& writer, std::uint64_t dispatch_index,
                    std::size_t payload_bytes, int seed,
                    std::uint16_t source_id = 0,
                    EventKind kind = EventKind::TIMER);

std::vector<ExpectedRecord> WriteFixtureWithOptions(const std::string& path,
                                                    LogWriter::Options options);

std::vector<ExpectedRecord> WriteFixture(
    const std::string& path,
    std::size_t buffer_bytes = LogWriter::kDefaultBufferBytes);

// Uncompressed v8 fixture for legacy raw-record format and byte-offset tests.
std::vector<ExpectedRecord> WriteUncompressedFixture(
    const std::string& path,
    std::size_t buffer_bytes = LogWriter::kDefaultBufferBytes);

void FlipByte(const std::string& path, std::size_t offset);

std::size_t FileSize(const std::string& path);

std::vector<char> FileBytes(const std::string& path);

std::size_t FixtureRecordOffset(const std::vector<ExpectedRecord>& expected,
                                std::size_t index);

}  // namespace talos::event::log::log_test
