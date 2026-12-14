#include <fcntl.h>
#include <flatbuffers/flatbuffers.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "rtms.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/rtms_test_support.h"
#include "talOS/rtms/test_message_generated.h"
#include "talOS/rtms/wake.h"
#include "talOS/schema/schema_hash.h"

namespace {

using talos::rtms_test::BytesOf;
using talos::rtms_test::kSchema;
using talos::rtms_test::make_test_path;
using talos::rtms_test::sequence_options;

RTMSOptions latest_options() {
  return RTMSOptions{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::LATEST,
  };
}

// Never blocks the writer; read_next() reports laps via MessageInfo::dropped
// instead of the reader silently missing them.
RTMSOptions overwrite_sequence_options() {
  return RTMSOptions{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
  };
}

}  // namespace
TEST(LayoutValidation, RejectsInvalidOptionsBeforeMapping) {
  const auto path = make_test_path("invalid");
  EXPECT_THROW((RTMSQueue{path, 0, 8, kSchema, 2}), std::invalid_argument);
  for (std::size_t alignment : {0u, 3u}) {
    EXPECT_THROW((RTMSQueue{path, 8, alignment, kSchema, 2}),
                 std::invalid_argument);
  }
  for (std::size_t slots : {0u, 1u, 3u, 2048u}) {
    EXPECT_THROW((RTMSQueue{path, 8, 8, kSchema, slots}),
                 std::invalid_argument);
  }
}

// REQ-CONTRACT-21: overflowing message_size, alignment, or stride * slots
// calculations must fail before mapping or unlinking any existing segment.
TEST(LayoutValidation, RejectsOverflowingGeometryBeforeMapping) {
  constexpr std::size_t kMaxSize = std::numeric_limits<std::size_t>::max();
  const std::string path = make_test_path("overflow");
  ::shm_unlink(ShmObjectName(path).c_str());

  // Values that wrap publish_time_offset_, slot_stride, or stride_ * slots_
  // around 2^64 back into small byte counts.
  for (const auto& [message_size, alignment, slots] :
       std::array<std::tuple<std::size_t, std::size_t, std::size_t>, 4>{{
           {kMaxSize - 5, 8, 2},
           {kMaxSize - 10, 8, 2},
           {std::size_t{1} << 62, 8, 4},
           {8, std::size_t{1} << 63, 2},
       }}) {
    EXPECT_THROW((RTMSQueue{path, message_size, alignment, kSchema, slots}),
                 std::overflow_error);
    const int fd = ::shm_open(ShmObjectName(path).c_str(), O_RDONLY, 0);
    EXPECT_EQ(fd, -1) << "overflowing geometry created a segment";
    if (fd != -1) {
      ::close(fd);
      ::shm_unlink(ShmObjectName(path).c_str());
    }
  }

  // A session_owner with overflowing geometry must not unlink an existing
  // segment before rejecting the invalid layout.
  RTMSQueue live{path, 8, 8, kSchema, 2, {.session_owner = true}};
  EXPECT_THROW(
      (RTMSQueue{
          path, std::size_t{1} << 62, 8, kSchema, 4, {.session_owner = true}}),
      std::overflow_error);
  const int fd = ::shm_open(ShmObjectName(path).c_str(), O_RDONLY, 0);
  EXPECT_NE(fd, -1) << "failed session_owner unlinked the existing segment";
  if (fd != -1) ::close(fd);
}

// REQ-CONTRACT-21: an attach rejects a segment whose offset or stride is wrong
TEST(LayoutValidation, RejectsCorruptOffsetAndStride) {
  const auto path = make_test_path("layout");
  RTMSQueue owner{path, 8, 8, kSchema, 2, {.session_owner = true}};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  const auto offset = header->data_offset;
  header->data_offset += 8;
  EXPECT_THROW((RTMSQueue{path, 8, 8, kSchema, 2}), std::runtime_error);
  header->data_offset = offset;
  const auto stride = header->slot_stride;
  header->slot_stride += 8;
  EXPECT_THROW((RTMSQueue{path, 8, 8, kSchema, 2}), std::runtime_error);
  header->slot_stride = stride;
}

TEST(LayoutValidation, SlotsIncludeAlignedPublicationTime) {
  struct Layout {
    std::size_t message_size;
    std::size_t alignment;
    std::size_t time_offset;
    std::size_t stride;
  };
  for (const Layout layout : {Layout{1, 1, 8, 16}, Layout{8, 4, 8, 16},
                              Layout{16, 8, 16, 24}, Layout{16, 16, 16, 32}}) {
    const auto path =
        make_test_path("stamp_layout_" + std::to_string(layout.message_size) +
                       "_" + std::to_string(layout.alignment));
    RTMSQueue queue{path, layout.message_size, layout.alignment, kSchema, 2};
    SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
    const auto* header = static_cast<const RTMSHeader*>(mapping.ptr());
    EXPECT_EQ(header->version, kRtmsVersion);
    EXPECT_EQ(header->slot_stride, layout.stride);
    EXPECT_EQ(header->data_offset % rtms_slot_alignment(layout.alignment), 0u);
    EXPECT_EQ(rtms_publish_time_offset(layout.message_size),
              layout.time_offset);
    EXPECT_EQ(header->total_bytes, header->data_offset + 2 * layout.stride);
  }
}

namespace {

// Version 8 used 64 B cache lines before v10 moved to 128 B isolation.
constexpr std::size_t kVersion8CacheLineBytes = 64;

// The header of an RTMS segment of version 8, the format before the reader
// table grew from eight slots to 32: the same fields as RTMSHeader up to the
// writer line, then eight 64 B reader lines, data from byte 832.
struct Version8Header {
  std::uint64_t magic;
  std::uint64_t version;
  std::uint64_t segment_id;
  std::uint64_t total_bytes;
  std::uint64_t slots;
  std::uint64_t message_bytes;
  std::uint64_t message_alignment;
  std::uint64_t data_offset;
  std::uint64_t slot_stride;
  std::uint64_t schema_hash;
  char schema_name[talos::schema::kMaxSchemaName + 1];
  std::uint64_t lifetime;
  alignas(kVersion8CacheLineBytes) std::array<std::uint64_t, 8> writer;
  alignas(kVersion8CacheLineBytes)
      std::array<std::array<std::uint64_t, 8>, 8> readers;
};
static_assert(sizeof(Version8Header) == 832);

// Leaves at `path` what a version-8 build that crashed while holding the
// topic would: a complete version-8 segment of `bytes` bytes (its own size,
// or padded to look like this build's), one counted holder, one reader
// claim. Returns its bytes as written.
std::vector<std::byte> LeaveVersion8Segment(const std::string& path,
                                            std::size_t slots,
                                            std::size_t bytes) {
  const std::size_t stride = rtms_slot_stride(sizeof(Message::TestMessage),
                                              alignof(Message::TestMessage));
  Version8Header header{};
  header.magic = kRtmsMagic;
  header.version = 8;
  header.segment_id = 0x8888;
  header.data_offset = sizeof(Version8Header);
  header.total_bytes = header.data_offset + stride * slots;
  header.slots = slots;
  header.message_bytes = sizeof(Message::TestMessage);
  header.message_alignment = alignof(Message::TestMessage);
  header.slot_stride = stride;
  header.schema_hash = kSchema.hash;
  std::memcpy(header.schema_name, kSchema.name.data(), kSchema.name.size());
  header.lifetime = 1;
  header.writer[0] = 5;                                       // sequence
  header.readers[0][1] = (talos::OwnProcessWord() << 2) | 2;  // ACTIVE

  std::vector<std::byte> image(
      std::max(bytes, static_cast<std::size_t>(header.total_bytes)));
  std::memcpy(image.data(), &header, sizeof(header));
  ::shm_unlink(ShmObjectName(path).c_str());
  // Written through a mapping: macOS shared memory has no read or write.
  const int fd =
      ::shm_open(ShmObjectName(path).c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  EXPECT_GE(fd, 0) << std::strerror(errno);
  if (fd < 0) return {};
  void* mapped = MAP_FAILED;
  if (::ftruncate(fd, static_cast<off_t>(image.size())) == 0) {
    mapped = ::mmap(nullptr, image.size(), PROT_READ | PROT_WRITE, MAP_SHARED,
                    fd, 0);
  }
  ::close(fd);
  EXPECT_NE(mapped, MAP_FAILED) << std::strerror(errno);
  if (mapped == MAP_FAILED) return {};
  std::memcpy(mapped, image.data(), image.size());
  ::munmap(mapped, image.size());
  return image;
}

// The first `size` bytes of the segment at `path`, or nothing when it is
// gone or smaller (macOS may report a size rounded up to its page).
std::vector<std::byte> SegmentBytes(const std::string& path, std::size_t size) {
  const int fd = ::shm_open(ShmObjectName(path).c_str(), O_RDONLY, 0);
  if (fd < 0) return {};
  struct stat info {};
  std::vector<std::byte> bytes;
  if (::fstat(fd, &info) == 0 &&
      static_cast<std::size_t>(info.st_size) >= size) {
    void* mapped = ::mmap(nullptr, size, PROT_READ, MAP_SHARED, fd, 0);
    if (mapped != MAP_FAILED) {
      const auto* begin = static_cast<const std::byte*>(mapped);
      bytes.assign(begin, begin + size);
      ::munmap(mapped, size);
    }
  }
  ::close(fd);
  return bytes;
}

}  // namespace

// REQ-CONTRACT-21: a segment a build before the 32-slot reader table left in
// shared memory (version 8) is never read through this build's layout, where
// its data would sit inside the reader table: an attach, reader or writer,
// is refused and leaves its bytes as they were, at its own size or at this
// build's, and a session owner replaces it with a segment of this version.
TEST(LayoutValidation, AVersion8SegmentIsRefusedUntilASessionReplacesIt) {
  constexpr std::size_t kSlots = 16;
  const std::string path = make_test_path("version_8");
  constexpr std::size_t kAlignment = alignof(Message::TestMessage);
  const std::size_t current_bytes =
      align_up(sizeof(RTMSHeader), rtms_slot_alignment(kAlignment)) +
      rtms_slot_stride(sizeof(Message::TestMessage), kAlignment) * kSlots;
  for (const std::size_t bytes : {std::size_t{0}, current_bytes}) {
    SCOPED_TRACE(bytes == 0 ? "at its own size" : "at this build's size");
    const std::vector<std::byte> left =
        LeaveVersion8Segment(path, kSlots, bytes);
    ASSERT_FALSE(left.empty());
    for (const RTMSOptions options :
         {overwrite_sequence_options(), RTMSOptions{.publisher = true}}) {
      SCOPED_TRACE(options.publisher ? "writer" : "reader");
      EXPECT_THROW(
          (RTMSQueue{path, sizeof(Message::TestMessage),
                     alignof(Message::TestMessage), kSchema, kSlots, options}),
          std::runtime_error);
      EXPECT_EQ(SegmentBytes(path, left.size()), left)
          << "the refused attach wrote to it";
    }
  }

  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    kSlots,
                    {.session_owner = true}};
  RTMSQueue reader{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   kSlots,
                   overwrite_sequence_options()};
  EXPECT_EQ(reader.writer_sequence(), 0u) << "the version-8 sequence was kept";
  EXPECT_TRUE(reader.register_reader().has_value());
}

// REQ-CONTRACT-36: an old version-8 segment smaller than v9's 2368 B
// RTMSHeader must still report the version-mismatch diagnostic and shm_unlink
// remedy rather than failing an opaque size check before reading version.
TEST(LayoutValidation, SmallVersion8SegmentReportsVersionMismatchWithRemedy) {
  constexpr std::size_t kSlots = 16;
  const std::string path = make_test_path("v8_small");
  // Both a header-only v8 segment (832 B) and a complete small-ring v8 segment
  // are smaller than v9's sizeof(RTMSHeader) (2368 B).
  static_assert(sizeof(Version8Header) < sizeof(RTMSHeader));
  const std::vector<std::byte> left = LeaveVersion8Segment(path, kSlots, 0);
  ASSERT_FALSE(left.empty());
  ASSERT_LT(left.size(), sizeof(RTMSHeader));

  for (const RTMSOptions options :
       {overwrite_sequence_options(), RTMSOptions{.publisher = true}}) {
    SCOPED_TRACE(options.publisher ? "writer" : "reader");
    try {
      RTMSQueue queue{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      kSlots,
                      options};
      FAIL() << "expected version-mismatch runtime_error";
    } catch (const std::runtime_error& err) {
      const std::string message = err.what();
      EXPECT_NE(message.find(path), std::string::npos) << message;
      EXPECT_NE(message.find("version 8"), std::string::npos) << message;
      EXPECT_NE(message.find("expected " + std::to_string(kRtmsVersion)),
                std::string::npos)
          << message;
      EXPECT_NE(message.find("shm_unlink " + ShmObjectName(path)),
                std::string::npos)
          << message;
    }
    EXPECT_EQ(SegmentBytes(path, left.size()), left)
        << "the refused attach wrote to it";
  }

  // Also check a segment truncated to just Version8Header (no ring slots).
  const std::string trunc_path = make_test_path("v8_hdr");
  ::shm_unlink(ShmObjectName(trunc_path).c_str());
  const int fd = ::shm_open(ShmObjectName(trunc_path).c_str(),
                            O_CREAT | O_EXCL | O_RDWR, 0666);
  ASSERT_GE(fd, 0) << std::strerror(errno);
  ASSERT_EQ(::ftruncate(fd, static_cast<off_t>(sizeof(Version8Header))), 0);
  void* mapped = ::mmap(nullptr, sizeof(Version8Header), PROT_READ | PROT_WRITE,
                        MAP_SHARED, fd, 0);
  ::close(fd);
  ASSERT_NE(mapped, MAP_FAILED);
  Version8Header header{};
  header.magic = kRtmsMagic;
  header.version = 8;
  std::memcpy(mapped, &header, sizeof(header));
  ::munmap(mapped, sizeof(Version8Header));

  try {
    RTMSQueue queue{trunc_path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    kSlots,
                    overwrite_sequence_options()};
    FAIL() << "expected version-mismatch runtime_error";
  } catch (const std::runtime_error& err) {
    const std::string message = err.what();
    EXPECT_NE(message.find(trunc_path), std::string::npos) << message;
    EXPECT_NE(message.find("version 8"), std::string::npos) << message;
    EXPECT_NE(message.find("shm_unlink " + ShmObjectName(trunc_path)),
              std::string::npos)
        << message;
  }
  ::shm_unlink(ShmObjectName(trunc_path).c_str());
  ::shm_unlink(ShmObjectName(path).c_str());
}

TEST(ReaderOwnership, ReleaseRejectsInvalidFreeAndForeignReaders) {
  const auto path = make_test_path("release");
  RTMSQueue queue{path, 8, 8, kSchema, 2};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  queue.release_reader(MAX_READERS);
  queue.release_reader(static_cast<std::size_t>(-1));
  queue.release_reader(0);
  EXPECT_EQ(header->readers[0].state.load(), 0u);
  const auto foreign = (static_cast<uint64_t>(::getpid() + 1) << 2) |
                       static_cast<uint64_t>(ReaderState::ACTIVE);
  header->readers[0].state.store(foreign);
  queue.release_reader(0);
  EXPECT_EQ(header->readers[0].state.load(), foreign);
  header->readers[0].state.store(0);
  const auto reader = queue.register_reader();
  ASSERT_TRUE(reader);
  queue.release_reader(*reader);
  EXPECT_EQ(header->readers[*reader].state.load(), 0u);
}

// Another process can free a live reader's slot, having judged its process
// dead, and claim it for itself: the slot then reads ACTIVE with that
// process's word. The queue that registered it must find the slot lost
// rather than share the new claimant's cursor.
TEST(ReaderOwnership, ASlotAnotherProcessFreedAndClaimedIsInactive) {
  const auto path = make_test_path("reclaimed");
  RTMSQueue queue{path,
                  sizeof(Message::TestMessage),
                  alignof(Message::TestMessage),
                  kSchema,
                  8,
                  overwrite_sequence_options()};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  const auto reader = queue.register_reader();
  ASSERT_TRUE(reader);
  const std::size_t id = reader.value_or(std::size_t{0});
  ASSERT_EQ(queue.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
  ASSERT_EQ(queue.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
  header->readers[id].state.store(
      (static_cast<std::uint64_t>(::getpid() + 1) << 2) |
      static_cast<std::uint64_t>(ReaderState::ACTIVE));

  Message::TestMessage received{};
  MessageInfo info{};
  EXPECT_EQ(queue.read_next(id, std::as_writable_bytes(std::span{&received, 1}),
                            info),
            ReadResult::INACTIVE);
  // The read did not move the slot's cursor, which is now the claimant's.
  EXPECT_EQ(header->readers[id].sequence.load(), 0u);
}

TEST(WriterOwnership, RefusesSecondLiveWriterAndReleasesOnClose) {
  const auto path = make_test_path("writer");
  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    64,
                    {.session_owner = true}};
  {
    RTMSQueue writer{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     64,
                     {.publisher = true}};
    EXPECT_THROW((RTMSQueue{path,
                            sizeof(Message::TestMessage),
                            alignof(Message::TestMessage),
                            kSchema,
                            64,
                            {.publisher = true}}),
                 std::runtime_error);
  }
  EXPECT_NO_THROW((RTMSQueue{path,
                             sizeof(Message::TestMessage),
                             alignof(Message::TestMessage),
                             kSchema,
                             64,
                             {.publisher = true}}));
}

TEST(PublishTime, ExplicitTimestampsSurviveSequenceAndLatestReads) {
  for (const ReadMode mode : {ReadMode::SEQUENCE, ReadMode::LATEST}) {
    auto options = sequence_options();
    options.read_mode = mode;
    const auto path = make_test_path(
        mode == ReadMode::SEQUENCE ? "stamp_seq" : "stamp_latest");
    RTMSQueue queue{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    4,
                    options};
    const auto reader = queue.register_reader();
    ASSERT_TRUE(reader.has_value());
    // Non-monotonic, negative, and zero values must be preserved verbatim.
    constexpr std::array<std::int64_t, 4> times{0, 9'876'543'210'123,
                                                -5'000'000'000, 42};
    for (int batch = 0; batch < 3; ++batch) {
      for (int i = 0; i < 4; ++i) {
        const Message::TestMessage message{batch * 4 + i,
                                           static_cast<float>(i)};
        ASSERT_EQ(queue.write(BytesOf(message), times[i]),
                  WriteResult::SUCCESS);
      }
      const int first = mode == ReadMode::LATEST ? 3 : 0;
      for (int i = first; i < 4; ++i) {
        Message::TestMessage received{};
        MessageInfo info{};
        ASSERT_EQ(
            queue.read_next(
                *reader, std::as_writable_bytes(std::span{&received, 1}), info),
            ReadResult::OK);
        EXPECT_EQ(received.id(), batch * 4 + i);
        EXPECT_EQ(received.value(), static_cast<float>(i));
        EXPECT_EQ(info.sequence, static_cast<std::uint64_t>(batch * 4 + i));
        EXPECT_EQ(info.dropped, mode == ReadMode::LATEST ? 3u : 0u);
        EXPECT_EQ(info.publish_time_ns, times[i]);
      }
    }
    queue.release_reader(*reader);
  }
}

TEST(PublishTime, ConvenienceWriteSamplesHostMonotonicClock) {
  RTMSQueue queue{make_test_path("stamp_host"), sizeof(Message::TestMessage),
                  alignof(Message::TestMessage), kSchema, 2};
  const auto reader = queue.register_reader();
  ASSERT_TRUE(reader.has_value());
  const auto now_ns = [] {
    struct timespec now {};
#if defined(__APPLE__)
    ::clock_gettime(CLOCK_MONOTONIC_RAW, &now);
#else
    ::clock_gettime(CLOCK_MONOTONIC, &now);
#endif
    return static_cast<std::int64_t>(now.tv_sec) * 1'000'000'000LL +
           now.tv_nsec;
  };
  const auto before = now_ns();
  ASSERT_EQ(queue.write(BytesOf(Message::TestMessage{7, 7.0F})),
            WriteResult::SUCCESS);
  const auto after = now_ns();
  Message::TestMessage received{};
  MessageInfo info{};
  ASSERT_EQ(queue.read_next(
                *reader, std::as_writable_bytes(std::span{&received, 1}), info),
            ReadResult::OK);
  EXPECT_GE(info.publish_time_ns, before);
  EXPECT_LE(info.publish_time_ns, after);
  queue.release_reader(*reader);
}

TEST(SingleProcess, ShortWritesZeroPadPreviouslyUsedSlots) {
  constexpr std::size_t slots = 4;
  std::array<std::byte, 16> full;
  full.fill(std::byte{0xa5});
  RTMSQueue queue{make_test_path("short_pad"), full.size(), 8, kSchema, slots,
                  overwrite_sequence_options()};
  for (std::size_t i = 0; i < slots; ++i) {
    ASSERT_EQ(queue.write(full), WriteResult::SUCCESS);
  }
  const auto reader = queue.register_reader();
  ASSERT_TRUE(reader.has_value());
  for (const std::size_t size : {std::size_t{3}, std::size_t{0}}) {
    for (std::size_t i = 0; i < slots; ++i) {
      ASSERT_EQ(queue.write(std::span<const std::byte>{full}.first(size)),
                WriteResult::SUCCESS);
      std::array<std::byte, 16> received;
      received.fill(std::byte{0xff});
      MessageInfo info;
      ASSERT_EQ(queue.read_next(*reader, received, info), ReadResult::OK);
      for (std::size_t k = 0; k < received.size(); ++k) {
        EXPECT_EQ(received[k], k < size ? std::byte{0xa5} : std::byte{0});
      }
    }
  }
  queue.release_reader(*reader);
}

// A reader that assumes DROP_NEWEST, attached to a writer that overwrites, is
// lapped like any other reader: it skips to the oldest intact sequence and
// reports the rest as dropped, rather than failing every read from then on.
TEST(SingleProcess, AReaderAssumingDropNewestResyncsPastAnOverwritingLap) {
  const auto path = make_test_path("policy_mismatch");
  constexpr std::size_t slots = 4;
  RTMSQueue writer{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   slots,
                   overwrite_sequence_options()};
  RTMSQueue subscriber{path,
                       sizeof(Message::TestMessage),
                       alignof(Message::TestMessage),
                       kSchema,
                       slots,
                       sequence_options()};
  const auto reader = subscriber.register_reader();
  ASSERT_TRUE(reader.has_value());
  for (std::size_t i = 0; i <= slots; ++i) {
    ASSERT_EQ(writer.write(BytesOf(Message::TestMessage{static_cast<int>(i),
                                                        static_cast<float>(i)}),
                           1'000 + i),
              WriteResult::SUCCESS);
  }
  Message::TestMessage received{};
  const auto destination = std::as_writable_bytes(std::span{&received, 1});
  MessageInfo info{};
  // Published position 5 may be writing sequence 5 into the slot of 1, so 2
  // is the oldest sequence still intact.
  ASSERT_EQ(subscriber.read_next(*reader, destination, info), ReadResult::OK);
  EXPECT_EQ(info.sequence, 2u);
  EXPECT_EQ(info.dropped, 2u);
  EXPECT_EQ(info.publish_time_ns, 1'002);
  EXPECT_EQ(received.id(), 2);
  ASSERT_EQ(subscriber.read_next(*reader, destination, info), ReadResult::OK);
  EXPECT_EQ(info.sequence, 3u);
  EXPECT_EQ(info.dropped, 0u);
  subscriber.release_reader(*reader);
}

TEST(SingleProcess, InProgressOverwriteRejectsMixedSlot) {
  for (const std::size_t slots : {2u, 4u}) {
    const auto path = make_test_path("inprog_" + std::to_string(slots));
    std::array<std::byte, 16> original;
    original.fill(std::byte{0xa5});
    std::array<std::byte, 16> newer;
    newer.fill(std::byte{0x5a});
    RTMSQueue writer{path,    original.size(), 8,
                     kSchema, slots,           overwrite_sequence_options()};
    // A reader assuming DROP_NEWEST may take the slot `slots` behind the
    // writer only on a completed reliable publication, which this is not.
    RTMSQueue subscriber{path,    original.size(), 8,
                         kSchema, slots,           sequence_options()};
    RTMSQueue recovering{
        path, original.size(), 8, kSchema, slots, overwrite_sequence_options()};
    RTMSQueue latest{path,    original.size(), 8,
                     kSchema, slots,           latest_options()};
    const auto reader = subscriber.register_reader();
    const auto recovering_reader = recovering.register_reader();
    const auto latest_reader = latest.register_reader();
    ASSERT_TRUE(reader.has_value());
    ASSERT_TRUE(recovering_reader.has_value());
    ASSERT_TRUE(latest_reader.has_value());
    ASSERT_EQ(writer.write(original, 100), WriteResult::SUCCESS);
    for (std::size_t i = 1; i < slots; ++i) {
      ASSERT_EQ(writer.write(newer, 100 + i), WriteResult::SUCCESS);
    }

    SharedMemoryPtr header_mapping{path, sizeof(RTMSHeader)};
    auto* header = static_cast<RTMSHeader*>(header_mapping.ptr());
    ASSERT_NE(header, nullptr);
    SharedMemoryPtr mapping{
        path, header->data_offset + header->slots * header->slot_stride};
    auto* first_slot =
        static_cast<std::byte*>(mapping.ptr()) + header->data_offset;
    // Simulate a writer stopped halfway through sequence `slots`: sequence 0
    // now contains mixed bytes, but the published position is still `slots`.
    std::memcpy(first_slot, newer.data(), newer.size() / 2);
    const std::int64_t in_progress_time = 999'999;
    std::memcpy(first_slot + rtms_publish_time_offset(original.size()),
                &in_progress_time, sizeof(in_progress_time));
    ASSERT_EQ(writer.writer_sequence(), slots);
    EXPECT_EQ(first_slot[0], newer[0]);
    EXPECT_EQ(first_slot[original.size() - 1], original.back());

    std::array<std::byte, 16> received{};
    MessageInfo info{.publish_time_ns = 123};
    ASSERT_EQ(subscriber.read_next(*reader, received, info), ReadResult::OK);
    EXPECT_EQ(info.sequence, 1u);
    EXPECT_EQ(info.dropped, 1u);
    EXPECT_EQ(info.publish_time_ns, 101);
    EXPECT_EQ(received, newer);

    ASSERT_EQ(recovering.read_next(*recovering_reader, received, info),
              ReadResult::OK);
    EXPECT_EQ(info.sequence, 1u);
    EXPECT_EQ(info.dropped, 1u);
    EXPECT_EQ(info.publish_time_ns, 101);
    EXPECT_EQ(received, newer);
    ASSERT_EQ(latest.read_next(*latest_reader, received, info), ReadResult::OK);
    EXPECT_EQ(info.sequence, slots - 1);
    EXPECT_EQ(info.dropped, slots - 1);
    EXPECT_EQ(info.publish_time_ns, 100 + slots - 1);
    EXPECT_EQ(received, newer);
    subscriber.release_reader(*reader);
    recovering.release_reader(*recovering_reader);
    latest.release_reader(*latest_reader);
  }
}

TEST(SingleProcess, OverwriteRevokesReliableFullRingGuarantee) {
  const auto path = make_test_path("reliable_swap");
  RTMSQueue subscriber{path, 8, 8, kSchema, 2, sequence_options()};
  const auto reader = subscriber.register_reader();
  ASSERT_TRUE(reader.has_value());
  std::array<std::byte, 8> message{};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);
  {
    RTMSQueue reliable{path, message.size(), 8, kSchema, 2, sequence_options()};
    ASSERT_EQ(reliable.write(message), WriteResult::SUCCESS);
    ASSERT_EQ(reliable.write(message), WriteResult::SUCCESS);
    EXPECT_EQ(header->writer.reliable_sequence.load(), 2u);
    MessageInfo info;
    std::array<std::byte, 8> received{};
    ASSERT_EQ(subscriber.read_next(*reader, received, info), ReadResult::OK);
    EXPECT_EQ(info.sequence, 0u);
  }
  {
    RTMSQueue overwriting{
        path, message.size(), 8, kSchema, 2, overwrite_sequence_options()};
    ASSERT_EQ(overwriting.write(message), WriteResult::SUCCESS);
    EXPECT_EQ(header->writer.reliable_sequence.load(), 0u);
    MessageInfo info;
    std::array<std::byte, 8> received{};
    // The revoked marker no longer vouches for the slot the writer may be
    // reusing, so the reader skips it.
    ASSERT_EQ(subscriber.read_next(*reader, received, info), ReadResult::OK);
    EXPECT_EQ(info.sequence, 2u);
    EXPECT_EQ(info.dropped, 1u);
  }
  subscriber.release_reader(*reader);
}

TEST(SingleProcess, ReadNextEmptyInvalidAndInactiveCases) {
  const std::string path = make_test_path("rn_invalid");

  RTMSQueue queue{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      8,
      overwrite_sequence_options(),
  };

  const auto reader_id = queue.register_reader();
  ASSERT_TRUE(reader_id.has_value());
  const std::size_t id = reader_id.value_or(std::size_t{0});

  std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
  MessageInfo info{};

  // Nothing published yet: EMPTY, not OK.
  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::EMPTY);

  const Message::TestMessage message{7, 7.0F};
  const auto rtms_message = BytesOf(message);
  ASSERT_EQ(queue.write(rtms_message).result, WriteResult::SUCCESS);

  ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::OK);

  // Caught up again: EMPTY, and the same message must not repeat.
  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::EMPTY);

  // Out-of-range reader ids are INVALID, not INACTIVE.
  EXPECT_EQ(queue.read_next(MAX_READERS, std::span<std::byte>(buffer), info),
            ReadResult::INVALID);
  EXPECT_EQ(
      queue.read_next(MAX_READERS + 100, std::span<std::byte>(buffer), info),
      ReadResult::INVALID);

  // A destination smaller than the message is INVALID.
  ASSERT_EQ(queue.write(rtms_message).result, WriteResult::SUCCESS);
  std::array<std::byte, sizeof(Message::TestMessage) - 1> small_buffer{};
  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(small_buffer), info),
            ReadResult::INVALID);

  // A released reader is INACTIVE.
  queue.release_reader(id);
  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::INACTIVE);
}

// REQ-CONTRACT-36: out-of-range reader_sequence() queries and operations on a
// moved-from RTMSQueue must fail safely without out-of-bounds or null
// dereferences.
TEST(SingleProcess, ReaderSequenceAndMovedFromQueueGuardInvalidAccess) {
  const std::string path = make_test_path("rn_bounds");
  RTMSQueue queue{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      8,
      overwrite_sequence_options(),
  };

  const auto reader_id = queue.register_reader();
  ASSERT_TRUE(reader_id.has_value());
  const std::size_t id = *reader_id;

  const Message::TestMessage message{3, 3.0F};
  ASSERT_EQ(queue.write(BytesOf(message)).result, WriteResult::SUCCESS);
  std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
  MessageInfo info{};
  ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::OK);
  EXPECT_EQ(queue.reader_sequence(id), 1u);
  EXPECT_EQ(queue.reader_sequence(MAX_READERS), 0u);
  EXPECT_EQ(queue.reader_sequence(MAX_READERS + 100), 0u);

  const auto check_moved_from = [&](RTMSQueue& moved_from) {
    // NOLINTBEGIN(clang-analyzer-cplusplus.Move)
    EXPECT_EQ(moved_from.reader_sequence(id), 0u);
    EXPECT_EQ(moved_from.read_next(id, std::span<std::byte>(buffer), info),
              ReadResult::INVALID);
    EXPECT_EQ(moved_from.write(BytesOf(message)).result, WriteResult::FAILURE);
    // NOLINTEND(clang-analyzer-cplusplus.Move)
  };
  RTMSQueue* moved_from_ptr = &queue;
  RTMSQueue moved = std::move(queue);
  check_moved_from(*moved_from_ptr);

  ASSERT_EQ(moved.write(BytesOf(Message::TestMessage{4, 4.0F})).result,
            WriteResult::SUCCESS);
  EXPECT_EQ(moved.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::OK);
  EXPECT_EQ(moved.reader_sequence(id), 2u);
  moved.release_reader(id);
}

TEST(SingleProcess, ReadNextLapsUsingDocumentedFormula) {
  const std::string path = make_test_path("rn_lap");

  constexpr std::uint64_t slots = 8;
  constexpr std::uint64_t writes = slots * 5 + 3;

  RTMSQueue queue{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      slots,
      overwrite_sequence_options(),
  };

  // Register before publishing so the reader's cursor starts at 0 and the
  // entire run below laps it.
  const auto reader_id = queue.register_reader();
  ASSERT_TRUE(reader_id.has_value());
  const std::size_t id = reader_id.value_or(std::size_t{0});

  for (std::uint64_t i = 0; i < writes; ++i) {
    const Message::TestMessage message{
        static_cast<int>(i),
        static_cast<float>(i),
    };

    const auto rtms_message = BytesOf(message);

    ASSERT_EQ(queue.write(rtms_message).result, WriteResult::SUCCESS);
  }

  ASSERT_EQ(queue.writer_sequence(), writes);

  // Documented rule: on a lap the reader jumps to
  // writer_position - slots + 1, the oldest slot the writer is not
  // currently about to reuse. Derive the expectation from that rule
  // instead of hardcoding it.
  const std::uint64_t expected_first = queue.writer_sequence() - slots + 1;

  std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
  MessageInfo info{};

  ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::OK);
  EXPECT_EQ(info.sequence, expected_first);
  EXPECT_EQ(info.dropped, expected_first);

  Message::TestMessage received{};
  std::memcpy(&received, buffer.data(), sizeof(received));
  EXPECT_EQ(received.id(), static_cast<int>(expected_first));

  std::uint64_t last_sequence = info.sequence;

  for (std::uint64_t expected = expected_first + 1; expected < writes;
       ++expected) {
    ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
              ReadResult::OK);

    // Strictly increasing: the reader must never re-observe a sequence.
    EXPECT_GT(info.sequence, last_sequence);
    EXPECT_EQ(info.sequence, expected);
    EXPECT_EQ(info.dropped, 0u);

    last_sequence = info.sequence;
  }

  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::EMPTY);

  queue.release_reader(id);
}

TEST(SingleProcess, ReadNextLatestReportsDroppedThenEmpty) {
  const std::string path = make_test_path("rn_latest");

  constexpr int writes = 5;

  RTMSQueue queue{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      64,
      latest_options(),
  };

  const auto reader_id = queue.register_reader();
  ASSERT_TRUE(reader_id.has_value());
  const std::size_t id = reader_id.value_or(std::size_t{0});

  for (int i = 0; i < writes; ++i) {
    const Message::TestMessage message{i, static_cast<float>(i)};

    const auto rtms_message = BytesOf(message);

    ASSERT_EQ(queue.write(rtms_message).result, WriteResult::SUCCESS);
  }

  std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
  MessageInfo info{};

  ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::OK);

  EXPECT_EQ(info.sequence, static_cast<std::uint64_t>(writes - 1));
  EXPECT_EQ(info.dropped, static_cast<std::uint64_t>(writes - 1));

  Message::TestMessage received{};
  std::memcpy(&received, buffer.data(), sizeof(received));
  EXPECT_EQ(received.id(), writes - 1);

  // No intervening write: a second read must be EMPTY, not a repeat of
  // the latest message.
  EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
            ReadResult::EMPTY);

  queue.release_reader(id);
}

// REQ-SAFE-31: a reader starts at the writer's next publication, in both read
// modes a node's subscriptions use: what the ring still holds from before it
// registered is never handed to it, so a restarted node cannot act on a
// target, Driver Station packet or hardware state its previous run was sent.
TEST(LateJoin, AReaderReceivesNothingPublishedBeforeItRegistered) {
  for (const ReadMode mode : {ReadMode::LATEST, ReadMode::SEQUENCE}) {
    const bool latest = mode == ReadMode::LATEST;
    SCOPED_TRACE(latest ? "ReadMode::LATEST" : "ReadMode::SEQUENCE");
    RTMSQueue queue{
        make_test_path(latest ? "late_latest" : "late_sequence"),
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        8,
        RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                    .read_mode = mode},
    };
    for (int i = 0; i < 3; ++i) {
      const Message::TestMessage before{i, static_cast<float>(i)};
      ASSERT_EQ(queue.write(BytesOf(before)).result, WriteResult::SUCCESS);
    }

    const auto reader_id = queue.register_reader();
    ASSERT_TRUE(reader_id.has_value());
    const std::size_t id = reader_id.value_or(std::size_t{0});
    std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
    MessageInfo info{};
    EXPECT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
              ReadResult::EMPTY)
        << "handed message " << info.sequence << " of the 3 published before";

    const Message::TestMessage after{3, 3.0F};
    ASSERT_EQ(queue.write(BytesOf(after)).result, WriteResult::SUCCESS);
    ASSERT_EQ(queue.read_next(id, std::span<std::byte>(buffer), info),
              ReadResult::OK);
    Message::TestMessage received{};
    std::memcpy(&received, buffer.data(), sizeof(received));
    EXPECT_EQ(received.id(), 3);
    EXPECT_EQ(info.sequence, 3U);
    EXPECT_EQ(info.dropped, 0U);
    queue.release_reader(id);
  }
}

TEST(SingleProcess, DropNewestBufferFullThenRecovers) {
  const std::string path = make_test_path("dn_recover");

  constexpr std::uint64_t slots = 8;

  RTMSQueue queue{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      slots,
      sequence_options(),
  };

  const auto reader_id = queue.register_reader();
  ASSERT_TRUE(reader_id.has_value());
  const std::size_t id = reader_id.value_or(std::size_t{0});

  // Fill every slot without reading; the reader is fully stalled.
  for (std::uint64_t i = 0; i < slots; ++i) {
    const Message::TestMessage message{
        static_cast<int>(i),
        static_cast<float>(i),
    };

    const auto rtms_message = BytesOf(message);

    ASSERT_EQ(queue.write(rtms_message).result, WriteResult::SUCCESS);
  }

  const Message::TestMessage overflow_message{999, 999.0F};
  const auto overflow_rtms_message = BytesOf(overflow_message);

  EXPECT_EQ(queue.write(overflow_rtms_message).result,
            WriteResult::BUFFER_FULL);

  // Drain the stalled reader completely. Every message must come back, in
  // order, with nothing dropped: a full buffer under this policy means the
  // writer stopped, not that anything was lost.
  std::array<std::byte, sizeof(Message::TestMessage)> buffer{};
  MessageInfo info{};
  std::uint64_t drained = 0;

  while (queue.read_next(id, std::span<std::byte>(buffer), info) ==
         ReadResult::OK) {
    EXPECT_EQ(info.sequence, drained);
    EXPECT_EQ(info.dropped, 0u);

    Message::TestMessage received{};
    std::memcpy(&received, buffer.data(), sizeof(received));
    EXPECT_EQ(received.id(), static_cast<int>(drained));

    ++drained;
    ASSERT_LE(drained, slots);  // safety net against an infinite loop
  }

  EXPECT_EQ(drained, slots);

  // Writes must succeed again now that the slowest reader has caught up.
  const Message::TestMessage recovered_message{42, 42.0F};
  const auto recovered_rtms_message = BytesOf(recovered_message);

  const WriteStatus recovered_status = queue.write(recovered_rtms_message);

  EXPECT_EQ(recovered_status.result, WriteResult::SUCCESS);
  EXPECT_EQ(recovered_status.sequence, slots);

  queue.release_reader(id);
}

TEST(RTMSQueue, RejectsTopicNamesLongerThan30CharsAfterLeadingSlash) {
  // 31 characters after leading slash
  const std::string too_long = "/1234567890123456789012345678901";
  EXPECT_THROW(RTMSQueue(too_long, sizeof(Message::TestMessage),
                         alignof(Message::TestMessage), kSchema),
               std::invalid_argument);

  // Exactly 30 characters after leading slash should not throw invalid_argument
  const std::string exactly_30 =
      make_test_path("123456789012345678901234567890");
  const std::string capped_30 = exactly_30.substr(0, 31);  // '/' + 30 chars
  EXPECT_NO_THROW({
    RTMSQueue q(capped_30, sizeof(Message::TestMessage),
                alignof(Message::TestMessage), kSchema);
  });
}

namespace {

RTMSOptions publisher_options() {
  RTMSOptions options = sequence_options();
  options.publisher = true;
  return options;
}

bool SegmentExists(const std::string& path) {
  const int fd = shm_open(ShmObjectName(path).c_str(), O_RDONLY, 0);
  if (fd == -1) return false;
  close(fd);
  return true;
}

}  // namespace

// --- schema identity
// ----------------------------------------------------------

namespace {

std::vector<std::uint8_t> VariantBfbs(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  std::ifstream in(runfiles->Rlocation(location), std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// schema_variant.Reading as one of //talOS/schema:variants compiled it.
talos::schema::Identity Reading(const char* env) {
  const std::vector<std::uint8_t> bfbs = VariantBfbs(env);
  const auto hash = talos::schema::struct_hash(bfbs.data(), bfbs.size(),
                                               "schema_variant.Reading");
  if (!hash) throw std::runtime_error("no schema_variant.Reading");
  return {"schema_variant.Reading", *hash,
          std::string{bfbs.begin(), bfbs.end()}};
}

}  // namespace

// The D2 gate: a field whose type changed while its size did not (level_m
// float -> int, both 4 bytes) must not attach, however equal the layouts are.
// REQ-CONTRACT-07, REQ-CONTRACT-21
TEST(RTMSSchema, AChangedFieldTypeOfTheSameSizeIsRejectedAtAttach) {
  const talos::schema::Identity before = Reading("TALOS_VARIANT_FLOAT_LEVEL");
  const talos::schema::Identity after = Reading("TALOS_VARIANT_INT_LEVEL");
  ASSERT_NE(before.hash, after.hash);
  const std::string path = make_test_path("schema_changed");
  shm_unlink(ShmObjectName(path).c_str());

  constexpr std::size_t kBytes = 8;  // float or int, then two bytes, padded
  RTMSQueue publisher{path, kBytes, 4, before, 16, publisher_options()};
  try {
    RTMSQueue mismatched{path, kBytes, 4, after, 16, sequence_options()};
    FAIL() << "expected schema hash mismatch";
  } catch (const std::runtime_error& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find(talos::schema::Describe(before)), std::string::npos)
        << what;
    EXPECT_NE(what.find(talos::schema::Describe(after)), std::string::npos)
        << what;
  }
  // The same schema attaches.
  RTMSQueue same{path, kBytes, 4, before, 16, sequence_options()};
  EXPECT_EQ(same.schema_hash(), before.hash);
  EXPECT_EQ(same.schema_name(), "schema_variant.Reading");
}

// REQ-CONTRACT-07, REQ-CONTRACT-21
TEST(RTMSSchema, ANameMismatchIsRejectedEvenWithTheSameHash) {
  const std::string path = make_test_path("schema_name");
  shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      16,
                      publisher_options()};
  const talos::schema::Identity renamed{"Message.Renamed", kSchema.hash};
  try {
    RTMSQueue mismatched{path,
                         sizeof(Message::TestMessage),
                         alignof(Message::TestMessage),
                         renamed,
                         16,
                         sequence_options()};
    FAIL() << "expected schema name mismatch";
  } catch (const std::runtime_error& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find(kSchema.name), std::string::npos) << what;
    EXPECT_NE(what.find(renamed.name), std::string::npos) << what;
  }
}

// --- segment lifetime
// -----------------------------------------------------------

namespace {

Message::TestMessage ReadOne(RTMSQueue& queue, std::size_t reader) {
  Message::TestMessage received{};
  MessageInfo info{};
  EXPECT_EQ(
      queue.read_next(
          reader, {reinterpret_cast<std::byte*>(&received), sizeof(received)},
          info),
      ReadResult::OK);
  return received;
}

}  // namespace

// HotPath C8: a publisher that exits cleanly must not take its topic with it.
TEST(RTMSLifetime, APublishersCleanExitDoesNotSeverItsSubscriber) {
  const std::string path = make_test_path("clean_exit");
  shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue subscriber{path,
                       sizeof(Message::TestMessage),
                       alignof(Message::TestMessage),
                       kSchema,
                       16,
                       overwrite_sequence_options()};
  const auto reader = subscriber.register_reader();
  if (!reader.has_value()) {
    FAIL() << "Expected registered reader";
  }
  const auto& reader_id = reader.value();
  {
    RTMSQueue publisher{path,
                        sizeof(Message::TestMessage),
                        alignof(Message::TestMessage),
                        kSchema,
                        16,
                        publisher_options()};
    ASSERT_EQ(publisher.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
  }
  EXPECT_TRUE(SegmentExists(path));
  EXPECT_EQ(ReadOne(subscriber, reader_id).id(), 1);
  // A restarted publisher reaches the same subscriber, continuing the
  // sequence where the first one stopped.
  RTMSQueue restarted{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      16,
                      publisher_options()};
  ASSERT_EQ(restarted.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(ReadOne(subscriber, reader_id).id(), 2);
  subscriber.release_reader(reader_id);
}

TEST(RTMSLifetime, TheLastQueueToCloseAStandaloneSegmentUnlinksIt) {
  const std::string path = make_test_path("last_close");
  shm_unlink(ShmObjectName(path).c_str());
  {
    RTMSQueue first{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    16,
                    publisher_options()};
    {
      RTMSQueue second{path,
                       sizeof(Message::TestMessage),
                       alignof(Message::TestMessage),
                       kSchema,
                       16,
                       sequence_options()};
    }
    EXPECT_TRUE(SegmentExists(path));
  }
  EXPECT_FALSE(SegmentExists(path));
}

TEST(RTMSLifetime, ASessionOwnedSegmentOutlivesEveryNodeUntilTheSessionEnds) {
  const std::string path = make_test_path("session");
  shm_unlink(ShmObjectName(path).c_str());
  // A leftover of the wrong shape is replaced, not attached to.
  {
    RTMSQueue leftover{path, 32, 8, {"Message.Old", 1}, 4, publisher_options()};
    RTMSOptions session = overwrite_sequence_options();
    session.session_owner = true;
    RTMSQueue owner{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    16,
                    session};
    EXPECT_TRUE(owner.session_owned());
    {
      RTMSQueue node{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     16,
                     publisher_options()};
      EXPECT_TRUE(node.session_owned());
      ASSERT_EQ(node.write(BytesOf({5, 5.0F})), WriteResult::SUCCESS);
    }
    // Every node closed; the session still holds the topic and its data.
    EXPECT_TRUE(SegmentExists(path));
    RTMSQueue again{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    16,
                    sequence_options()};
    EXPECT_EQ(again.writer_sequence(), 1u);
  }
  EXPECT_FALSE(SegmentExists(path));
}

// REQ-CONTRACT-21 / REQ-OPS-03: when ClaimWriter() fails during open() on a
// standalone segment, a non-last opener drops its count leaving the segment
// alive, while a last-holder opener runs the CAS close/unlink protocol so the
// shared-memory segment is not leaked.
TEST(RTMSLifetime, ClaimWriterFailureAsLastHolderUnlinksStandaloneSegment) {
  const std::string path = make_test_path("claim_fail");
  shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue owner{path,
                  sizeof(Message::TestMessage),
                  alignof(Message::TestMessage),
                  kSchema,
                  16,
                  publisher_options()};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_EQ(header->lifetime.load(std::memory_order_acquire), 1u);

  // While another holder remains, a failed ClaimWriter keeps the segment alive
  // and restores the holder count.
  EXPECT_THROW((RTMSQueue{path, sizeof(Message::TestMessage),
                          alignof(Message::TestMessage), kSchema, 16,
                          publisher_options()}),
               std::runtime_error);
  EXPECT_TRUE(SegmentExists(path));
  EXPECT_EQ(header->lifetime.load(std::memory_order_acquire), 1u);

  // Simulate the concurrent close of the previous holder before the failing
  // opener's catch block runs (count drops to 0 before the opener releases its
  // increment, while owner_pid is still live so ClaimWriter throws).
  header->lifetime.store(0, std::memory_order_release);
  EXPECT_THROW((RTMSQueue{path, sizeof(Message::TestMessage),
                          alignof(Message::TestMessage), kSchema, 16,
                          publisher_options()}),
               std::runtime_error);
  EXPECT_FALSE(SegmentExists(path));
  EXPECT_NE(header->lifetime.load(std::memory_order_acquire) & kLifetimeClosing,
            0u);
}

// --- wake channel
// ---------------------------------------------------------------

namespace {

// Bounds a hang only (docs/TESTING.md §6.3); never the assertion.
constexpr int kWakeHangBoundMs = 10'000;

// poll(2) on the receiver's fd: 1 when readable, 0 when not within `ms`, -1
// on an error or an fd that turned ready without being readable.
int WakeReadable(const talos::WakeReceiver& receiver, int ms) {
  pollfd entry{.fd = receiver.fd(), .events = POLLIN, .revents = 0};
  const int ready = ::poll(&entry, 1, ms);
  if (ready != 1) return ready;
  return (entry.revents & POLLIN) != 0 ? 1 : -1;
}

RTMSQueue WakeQueue(const std::string& path, RTMSOptions options) {
  return RTMSQueue{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   16,
                   options};
}

std::size_t RegisterReader(RTMSQueue& queue) {
  const auto reader = queue.register_reader();
  EXPECT_TRUE(reader.has_value()) << "no free reader slot";
  return reader.value_or(0);
}

}  // namespace

// An idle process must cost nothing: a publication no reader is asleep on
// makes no system call, even when readers have registered receivers.
// REQ-RT-19
TEST(RTMSWake, APublicationNoReaderIsAsleepOnSendsNothing) {
  const std::string path = make_test_path("wake_idle");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue subscriber = WakeQueue(path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  talos::WakeReceiver receiver;
  subscriber.set_reader_wake(reader, receiver.id());

  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(writer.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS);
  }
  EXPECT_EQ(writer.wakes_sent(), 0u);
  EXPECT_EQ(WakeReadable(receiver, 0), 0);
}

// arm_wake() is the reader's last check before it sleeps: it must say
// "read instead" whenever read_next() would not return EMPTY.
// REQ-RT-19
TEST(RTMSWake, ArmReportsWhetherTheReaderIsCaughtUp) {
  const std::string path = make_test_path("wake_arm");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue subscriber = WakeQueue(path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  talos::WakeReceiver receiver;
  subscriber.set_reader_wake(reader, receiver.id());

  EXPECT_TRUE(subscriber.arm_wake(reader)) << "nothing published yet";
  ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
  EXPECT_FALSE(subscriber.arm_wake(reader)) << "one message unread";
  EXPECT_EQ(ReadOne(subscriber, reader).id(), 1);
  EXPECT_TRUE(subscriber.arm_wake(reader)) << "the message was read";

  subscriber.release_reader(reader);
  EXPECT_FALSE(subscriber.arm_wake(reader))
      << "a released slot must be read (INACTIVE), not slept on";
}

// Updating a slot's wake receiver while its waiters bit is already set clears
// the stale arm bit so the next arm_wake() executes its seq_cst fetch_or after
// publishing the new wake_id, preventing a weak-memory-order lost wake.
// REQ-RT-19
TEST(RTMSWake, UpdatingWakeReceiverOnArmedSlotReSyncsArm) {
  const std::string path = make_test_path("wake_swap");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue subscriber = WakeQueue(path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  const auto* header = static_cast<const RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  talos::WakeReceiver first;
  talos::WakeReceiver second;
  subscriber.set_reader_wake(reader, first.id());
  ASSERT_TRUE(subscriber.arm_wake(reader));
  ASSERT_NE(header->waiters.mask.load(std::memory_order_acquire) &
                (std::uint64_t{1} << reader),
            0u);

  subscriber.set_reader_wake(reader, second.id());
  EXPECT_EQ(header->waiters.mask.load(std::memory_order_acquire) &
                (std::uint64_t{1} << reader),
            0u)
      << "stale arm bit remained set after switching wake receiver";

  ASSERT_TRUE(subscriber.arm_wake(reader));
  ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(WakeReadable(second, kWakeHangBoundMs), 1);
  EXPECT_EQ(WakeReadable(first, 0), 0);
  second.drain();
}

// Each armed reader is woken by the next publication, and only once per arm
// however many follow: the writer takes the arms with one exchange.
// REQ-RT-19
TEST(RTMSWake, EachArmedReaderIsWokenOncePerArm) {
  const std::string path = make_test_path("wake_once");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue first_queue = WakeQueue(path, sequence_options());
  RTMSQueue second_queue = WakeQueue(path, sequence_options());
  const std::size_t first = RegisterReader(first_queue);
  const std::size_t second = RegisterReader(second_queue);
  talos::WakeReceiver first_receiver;
  talos::WakeReceiver second_receiver;
  first_queue.set_reader_wake(first, first_receiver.id());
  second_queue.set_reader_wake(second, second_receiver.id());
  ASSERT_TRUE(first_queue.arm_wake(first));
  ASSERT_TRUE(second_queue.arm_wake(second));

  constexpr int kPublications = 5;
  for (int i = 0; i < kPublications; ++i) {
    ASSERT_EQ(writer.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS);
  }
  EXPECT_EQ(writer.wakes_sent(), 2u) << kPublications << " publications";
  EXPECT_EQ(WakeReadable(first_receiver, kWakeHangBoundMs), 1);
  EXPECT_EQ(WakeReadable(second_receiver, kWakeHangBoundMs), 1);
  first_receiver.drain();
  second_receiver.drain();

  // Only the first reader catches up and sleeps again.
  for (int i = 0; i < kPublications; ++i) {
    EXPECT_EQ(ReadOne(first_queue, first).id(), i);
  }
  ASSERT_TRUE(first_queue.arm_wake(first));
  ASSERT_EQ(writer.write(BytesOf({kPublications, 0.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), 3u);
  EXPECT_EQ(WakeReadable(first_receiver, kWakeHangBoundMs), 1);
  EXPECT_EQ(WakeReadable(second_receiver, 0), 0)
      << "the second reader did not arm again";
}

// A writer that died after taking the waiters word but before notifying
// leaves a reader asleep with a message to read. Whichever writer claims the
// topic next -- a publisher opening it, or a queue's first write -- wakes
// every reader with a receiver.
// REQ-RT-19
TEST(RTMSWake, AWriterTakingOverATopicWakesItsReaders) {
  for (const bool lazy : {false, true}) {
    SCOPED_TRACE(lazy ? "claimed by a first write" : "claimed on open");
    const std::string path =
        make_test_path(lazy ? "wake_takeover_lazy" : "wake_takeover");
    RTMSQueue subscriber = WakeQueue(path, sequence_options());
    const std::size_t reader = RegisterReader(subscriber);
    talos::WakeReceiver receiver;
    subscriber.set_reader_wake(reader, receiver.id());
    ASSERT_TRUE(subscriber.arm_wake(reader));

    // The dead writer: this pid at another start time, its exchange done.
    SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
    auto* header = static_cast<RTMSHeader*>(mapping.ptr());
    ASSERT_NE(header, nullptr);
    header->writer.owner_pid.store(talos::OwnProcessWord() ^
                                   (1ULL << kProcessPidBits));
    header->waiters.mask.exchange(0);

    RTMSQueue writer = WakeQueue(
        path, lazy ? overwrite_sequence_options() : publisher_options());
    if (lazy) {
      ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
    }
    EXPECT_EQ(writer.wakes_sent(), 1u);
    EXPECT_EQ(WakeReadable(receiver, 0), 1);
  }
}
