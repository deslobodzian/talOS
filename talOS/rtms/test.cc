#include <fcntl.h>
#include <flatbuffers/flatbuffers.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <future>
#include <iterator>
#include <latch>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

#include "rtms.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/test_message_generated.h"
#include "talOS/rtms/wake.h"
#include "talOS/schema/schema_hash.h"

namespace {

using namespace std::chrono_literals;

constexpr auto kTestTimeout = 5s;

// The schema identity every queue of these tests uses.
const talos::schema::Identity kSchema{"Message.TestMessage", 0x5157};

std::string make_test_path(std::string_view test_name) {
  return "/rtms_" + std::string{test_name} + "_" + std::to_string(::getpid());
}

RTMSOptions sequence_options() {
  return RTMSOptions{
      .overflow_policy = OverflowPolicy::DROP_NEWEST,
      .read_mode = ReadMode::SEQUENCE,
  };
}

std::span<const std::byte> BytesOf(const Message::TestMessage& message) {
  return std::as_bytes(std::span<const Message::TestMessage, 1>{&message, 1});
}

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
    EXPECT_EQ(header->version, 9u);
    EXPECT_EQ(header->slot_stride, layout.stride);
    EXPECT_EQ(header->data_offset % rtms_slot_alignment(layout.alignment), 0u);
    EXPECT_EQ(rtms_publish_time_offset(layout.message_size),
              layout.time_offset);
    EXPECT_EQ(header->total_bytes, header->data_offset + 2 * layout.stride);
  }
}

namespace {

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
  alignas(CACHE_LINE) std::array<std::uint64_t, 8> writer;
  alignas(CACHE_LINE) std::array<std::array<std::uint64_t, 8>, 8> readers;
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

// REQ-CONTRACT-36, REQ-SAFE-31
TEST(WriterOwnership, ReclaimsCrashedWriterWithoutLosingReaders) {
  const auto path = make_test_path("crash_writer");
  // A sequence reader: one that keeps every message, as a node's callback
  // subscription does.
  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    64,
                    {.read_mode = ReadMode::SEQUENCE, .session_owner = true}};
  const auto reader = session.register_reader();
  if (!reader.has_value()) {
    FAIL() << "Expected a registered reader";
  }
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    RTMSQueue writer{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     64,
                     {.publisher = true}};
    writer.write(BytesOf(Message::TestMessage{1, 1.0F}));
    ::_exit(0);  // Skip destruction, like a crash.
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);
  ASSERT_EQ(session.writer_sequence(), 1u);
  RTMSQueue restarted{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      64,
                      {.publisher = true}};
  const auto late = session.register_reader();
  ASSERT_TRUE(late.has_value());
  EXPECT_EQ(restarted.write(BytesOf(Message::TestMessage{2, 2.0F})),
            WriteResult::SUCCESS);
  EXPECT_EQ(session.writer_sequence(), 2u);
  // The kept reader reads what the crashed writer published, then what the
  // restarted one did, losing nothing; one registered after the crash
  // reads only what was published after it registered.
  Message::TestMessage received{};
  MessageInfo info{};
  const auto read = [&](std::size_t id) {
    return session.read_next(
        id, std::as_writable_bytes(std::span{&received, 1}), info);
  };
  for (const std::int32_t id : {1, 2}) {
    SCOPED_TRACE(id);
    ASSERT_EQ(read(*reader), ReadResult::OK);
    EXPECT_EQ(received.id(), id);
    EXPECT_EQ(info.dropped, 0u);
  }
  EXPECT_EQ(read(*reader), ReadResult::EMPTY);
  ASSERT_EQ(read(*late), ReadResult::OK);
  EXPECT_EQ(received.id(), 2);
  EXPECT_EQ(read(*late), ReadResult::EMPTY);
  session.release_reader(*late);
  session.release_reader(*reader);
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

namespace {

void WriteThread(const std::string& path, int iterations,
                 const std::shared_future<void>& start_signal,
                 std::atomic<bool>& failed, std::atomic<bool>& writer_done) {
  try {
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        64,
        sequence_options(),
    };

    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;

    for (int sequence = 0; sequence < iterations && !failed.load();
         ++sequence) {
      const Message::TestMessage message{
          sequence,
          static_cast<float>(sequence),
      };

      const auto rtms_message = BytesOf(message);

      for (;;) {
        const WriteResult result = queue.write(rtms_message).result;

        if (result == WriteResult::SUCCESS) {
          break;
        }

        // In reliable sequence mode, retry until readers make room.
        if (result != WriteResult::BUFFER_FULL) {
          failed.store(true);
          writer_done.store(true);
          return;
        }

        if (std::chrono::steady_clock::now() >= deadline) {
          failed.store(true);
          writer_done.store(true);
          return;
        }

        std::this_thread::yield();
      }
    }
  } catch (...) {
    failed.store(true);
  }

  writer_done.store(true);
}

void ReadThread(const std::string& path, int iterations,
                std::latch& readers_ready,
                const std::shared_future<void>& start_signal,
                std::atomic<bool>& failed,
                const std::atomic<bool>& writer_done) {
  std::optional<std::size_t> reader_id;

  try {
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        64,
        sequence_options(),
    };

    reader_id = queue.register_reader();

    if (!reader_id.has_value()) {
      failed.store(true);
      readers_ready.count_down();
      return;
    }

    // The writer cannot begin until every reader has a cursor.
    readers_ready.count_down();
    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;

    int received_count = 0;

    while (received_count < iterations && !failed.load()) {
      Message::TestMessage received{};

      MessageInfo info{};
      const bool did_read =
          queue.read_next(*reader_id,
                          std::as_writable_bytes(std::span{&received, 1}),
                          info) == ReadResult::OK;

      if (did_read) {
        const int expected_sequence = received_count;

        if (received.id() != expected_sequence ||
            received.value() != static_cast<float>(expected_sequence)) {
          failed.store(true);
          break;
        }

        ++received_count;
        continue;
      }

      if (std::chrono::steady_clock::now() >= deadline) {
        failed.store(true);
        break;
      }

      // An unsuccessful read only means this reader is currently caught
      // up. The writer may publish another message afterward.
      if (writer_done.load() && received_count < iterations) {
        // Give the final writer release-store one more opportunity
        // to become visible before declaring failure.
        std::this_thread::yield();

        if (queue.read_next(*reader_id,
                            std::as_writable_bytes(std::span{&received, 1}),
                            info) != ReadResult::OK) {
          failed.store(true);
          break;
        }

        const int expected_sequence = received_count;

        if (received.id() != expected_sequence ||
            received.value() != static_cast<float>(expected_sequence)) {
          failed.store(true);
          break;
        }

        ++received_count;
        continue;
      }

      std::this_thread::yield();
    }

    if (received_count != iterations) {
      failed.store(true);
    }

    queue.release_reader(*reader_id);
  } catch (...) {
    // Ensure the main thread does not wait forever if construction or
    // reader registration throws before the latch is decremented.
    failed.store(true);

    if (!reader_id.has_value()) {
      readers_ready.count_down();
    }
  }
}

}  // namespace

TEST(MultiReader, EveryReaderReceivesEveryMessage) {
  const std::string path = make_test_path("multi_reader");

  constexpr int iterations = 640;
  constexpr int num_readers = 4;

  // Create the shared-memory object before launching attaching threads.
  // The owner remains alive for the entire test.
  //
  RTMSQueue owner{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      64,
      sequence_options(),
  };

  std::latch readers_ready{num_readers};

  std::promise<void> start_promise;
  std::shared_future<void> start_signal = start_promise.get_future().share();

  std::atomic<bool> failed{false};
  std::atomic<bool> writer_done{false};

  std::thread writer{
      WriteThread,           path, iterations, start_signal, std::ref(failed),
      std::ref(writer_done),
  };

  std::array<std::thread, num_readers> readers;

  for (auto& reader : readers) {
    reader = std::thread{
        ReadThread,
        path,
        iterations,
        std::ref(readers_ready),
        start_signal,
        std::ref(failed),
        std::cref(writer_done),
    };
  }

  // All reader slots must be ACTIVE before publication starts.
  readers_ready.wait();
  start_promise.set_value();

  writer.join();

  for (auto& reader : readers) {
    reader.join();
  }

  EXPECT_FALSE(failed.load());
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

// Runs `body` in a child process that then dies by SIGKILL, with whatever it
// opened still held: the way a crashed node leaves shared memory.
template <class Body>
void RunInChildThenKill(Body body) {
  int ready[2];
  ASSERT_EQ(pipe(ready), 0);
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    close(ready[0]);
    body();
    const char done = 1;
    (void)!write(ready[1], &done, 1);
    for (;;) pause();
  }
  close(ready[1]);
  char done = 0;
  ASSERT_EQ(read(ready[0], &done, 1), 1)
      << "the child failed before signalling";
  close(ready[0]);
  ASSERT_EQ(kill(child, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
}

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

// The last holder of a standalone segment can be killed between marking it
// closing and unlinking it. The next queue to open the name then unlinks it
// itself and starts a fresh segment, rather than every open failing.
TEST(RTMSLifetime, ASegmentLeftClosingByAKilledHolderIsReclaimed) {
  const std::string path = make_test_path("left_closing");
  shm_unlink(ShmObjectName(path).c_str());
  RunInChildThenKill([&path] {
    // Leaked on purpose: the child dies inside its last close.
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                16,
                                publisher_options()};
    if (queue->write(BytesOf({1, 1.0F})) != WriteResult::SUCCESS) _exit(1);
    SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
    static_cast<RTMSHeader*>(mapping.ptr())
        ->lifetime.store(kLifetimeClosing, std::memory_order_release);
  });
  RTMSQueue reopened{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     16,
                     sequence_options()};
  // A fresh segment, not the abandoned one holding the child's message.
  EXPECT_EQ(reopened.writer_sequence(), 0u);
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

// --- dead readers
// ---------------------------------------------------------------

// A subscriber killed while holding its reader slot would hold a reliable
// (drop-newest) writer back forever.
TEST(RTMSDeadReader, AKilledReaderNoLongerHoldsADropNewestWriterBack) {
  const std::string path = make_test_path("dead_reader");
  shm_unlink(ShmObjectName(path).c_str());
  constexpr std::size_t kSlots = 4;
  RTMSQueue publisher{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      kSlots,
                      publisher_options()};
  RunInChildThenKill([&path] {
    // Leaked on purpose: the child dies holding the slot.
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                kSlots,
                                sequence_options()};
    if (!queue->register_reader()) _exit(1);
  });
  // With the dead reader at sequence 0 the writer may fill the ring and no
  // further; its slot is then freed and writing continues.
  for (int i = 0; i < 3 * static_cast<int>(kSlots); ++i) {
    EXPECT_EQ(publisher.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS) << i;
  }
}

// A table filled by a reader that was killed (every one of the MAX_READERS
// slots) does not lock the topic: the next claim frees the dead slots.
// REQ-CONTRACT-36
TEST(RTMSDeadReader, SlotsOfKilledReadersAreReclaimedWhenNoneAreFree) {
  const std::string path = make_test_path("dead_slots");
  shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      16,
                      publisher_options()};
  RunInChildThenKill([&path] {
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                16,
                                overwrite_sequence_options()};
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      if (!queue->register_reader()) _exit(1);
    }
  });
  const auto reader = publisher.register_reader();
  if (!reader.has_value()) {
    FAIL() << "Expected registered reader";
  }
  const auto& reader_id = reader.value();
  ASSERT_EQ(publisher.write(BytesOf({9, 9.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(ReadOne(publisher, reader_id).id(), 9);
  // A live reader is never reclaimed.
  EXPECT_EQ(publisher.reclaim_dead_readers(), 0u);
  publisher.release_reader(reader_id);
}

// --- process identity
// -----------------------------------------------------------

// A pid alone does not identify a process. A node killed mid-session can have
// its pid reused by the time it restarts (macOS wraps at 99,999), and a child
// that exited stays a zombie until it is reaped; neither may keep the topic's
// writer claim or a reader slot.
// REQ-CONTRACT-21
TEST(RTMSProcessIdentity, NeitherAReusedPidNorAZombieKeepsAClaim) {
  const std::string path = make_test_path("identity");
  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    16,
                    {.session_owner = true}};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  std::uint64_t live = 0;
  {
    RTMSQueue writer{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     16,
                     publisher_options()};
    live = header->writer.owner_pid.load();
  }
  ASSERT_EQ(live & ((1ULL << kProcessPidBits) - 1),
            static_cast<std::uint64_t>(::getpid()));
  ASSERT_NE((live >> kProcessPidBits) & kProcessStartMask, 0u)
      << "no process start time recorded";
  // A writer that died, whose pid this process has since been given: the same
  // pid, started at another time.
  header->writer.owner_pid.store(live ^ (1ULL << kProcessPidBits));
  EXPECT_NO_THROW((RTMSQueue{path, sizeof(Message::TestMessage),
                             alignof(Message::TestMessage), kSchema, 16,
                             publisher_options()}));

  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    try {
      RTMSQueue reader{path,
                       sizeof(Message::TestMessage),
                       alignof(Message::TestMessage),
                       kSchema,
                       16,
                       sequence_options()};
      // Skips destruction, so the slot is never released.
      ::_exit(reader.register_reader().has_value() ? 0 : 1);
    } catch (...) {
      ::_exit(2);
    }
  }
  // Exited but not reaped: a zombie still holding its reader slot.
  siginfo_t exited{};
  ASSERT_EQ(
      ::waitid(P_PID, static_cast<id_t>(child), &exited, WEXITED | WNOWAIT), 0);
  EXPECT_EQ(session.reclaim_dead_readers(), 1u);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

// --- wake channel
// ---------------------------------------------------------------

namespace {

// Bounds a hang only (docs/TESTING.md §6.3); never the assertion.
constexpr int kWakeHangBoundMs = 10'000;
// The lost-wake race: how long the writer busy-waits for the reader before
// yielding (so one core still makes progress), and the spread of the
// reader's delay between a read and its next attempt.
constexpr std::uint32_t kSpinsBeforeYield = 1U << 16;
constexpr std::uint32_t kMaxJitterSpins = 1024;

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
  ASSERT_NE(header->writer.waiters.load(std::memory_order_acquire) &
                (std::uint64_t{1} << reader),
            0u);

  subscriber.set_reader_wake(reader, second.id());
  EXPECT_EQ(header->writer.waiters.load(std::memory_order_acquire) &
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

// A hint lost for a reason other than a gone receiver -- here no descriptor
// is left for the sender's socket -- is counted (and logged once), so a
// reader left to its backstop is visible; a receiver that is gone is not a
// failure. The descriptor limit is lowered in a child, which owns the
// whole scenario.
// REQ-RT-19
TEST(RTMSWake, ANotificationLostForAnotherReasonThanAGoneReceiverIsCounted) {
  const std::string path = make_test_path("wake_fail");
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    int code = 1;
    try {
      RTMSQueue writer = WakeQueue(path, publisher_options());
      RTMSQueue subscriber = WakeQueue(path, sequence_options());
      const auto reader = subscriber.register_reader();
      talos::WakeReceiver receiver;
      // The lowest free descriptor: with the limit there, none can open.
      const int lowest = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
      rlimit limit{};
      if (reader && lowest >= 0 && ::close(lowest) == 0 &&
          ::getrlimit(RLIMIT_NOFILE, &limit) == 0) {
        subscriber.set_reader_wake(*reader, receiver.id());
        limit.rlim_cur = static_cast<rlim_t>(lowest);
        code = 2;
        if (subscriber.arm_wake(*reader) &&
            ::setrlimit(RLIMIT_NOFILE, &limit) == 0 &&
            writer.write(BytesOf({1, 1.0F})) == WriteResult::SUCCESS) {
          const bool counted =
              writer.wakes_sent() == 1 && writer.wake_failures() == 1;
          code = counted ? 0 : 3;
        }
      }
    } catch (...) {
      code = 4;
    }
    ::_exit(code);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0)
      << "1: setup, 2: limit or write, 3: failure not counted, 4: threw";

  const std::string gone_path = make_test_path("wake_gone");
  RTMSQueue writer = WakeQueue(gone_path, publisher_options());
  RTMSQueue subscriber = WakeQueue(gone_path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  {
    talos::WakeReceiver receiver;
    subscriber.set_reader_wake(reader, receiver.id());
    ASSERT_TRUE(subscriber.arm_wake(reader));
  }
  ASSERT_EQ(writer.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), 1u);
  EXPECT_EQ(writer.wake_failures(), 0u) << "a gone receiver is not a failure";
}

// A slot's receiver belongs to its holder: once the slot is released, or
// freed because its holder died, no publication notifies that receiver.
// REQ-RT-19
TEST(RTMSWake, AFreedSlotIsNotWoken) {
  const std::string path = make_test_path("wake_freed");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  talos::WakeReceiver receiver;
  {
    SCOPED_TRACE("released");
    RTMSQueue subscriber = WakeQueue(path, sequence_options());
    const std::size_t reader = RegisterReader(subscriber);
    subscriber.set_reader_wake(reader, receiver.id());
    ASSERT_TRUE(subscriber.arm_wake(reader));
    subscriber.release_reader(reader);
    ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
    EXPECT_EQ(writer.wakes_sent(), 0u);
    EXPECT_EQ(WakeReadable(receiver, 0), 0);
  }
  {
    SCOPED_TRACE("reclaimed from a killed reader");
    const std::uint64_t receiver_id = receiver.id();
    RunInChildThenKill([&path, receiver_id] {
      // Leaked on purpose: the child dies armed, holding the slot.
      auto* subscriber = new RTMSQueue{WakeQueue(path, sequence_options())};
      const auto reader = subscriber->register_reader();
      if (!reader) ::_exit(1);
      subscriber->set_reader_wake(*reader, receiver_id);
      if (!subscriber->arm_wake(*reader)) ::_exit(1);
    });
    ASSERT_EQ(writer.reclaim_dead_readers(), 1u);
    ASSERT_EQ(writer.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
    EXPECT_EQ(writer.wakes_sent(), 0u);
    EXPECT_EQ(WakeReadable(receiver, 0), 0);
  }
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
    header->writer.waiters.exchange(0);

    RTMSQueue writer = WakeQueue(
        path, lazy ? overwrite_sequence_options() : publisher_options());
    if (lazy) {
      ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
    }
    EXPECT_EQ(writer.wakes_sent(), 1u);
    EXPECT_EQ(WakeReadable(receiver, 0), 1);
  }
}

// The lost-wake property: a reader that reads only after poll(2) reports its
// receiver readable sees every publication of a concurrent writer, never
// sleeping past one. Each round the writer publishes as soon as the reader
// has read the previous message, and the reader waits a seeded random spin
// before reading again, so the publication lands before, during and after
// its arm. Without the sequentially consistent store-then-load on both sides
// a round ends with the reader asleep beside an unread message until the
// hang bound: with the writer's sequence store made release and its waiters
// load relaxed, an x86-64 run oversleeps within the first few thousand
// rounds.
// REQ-RT-19
TEST(RTMSWake, AReaderThatSleepsBetweenReadsMissesNoPublication) {
  const std::string path = make_test_path("wake_race");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue subscriber = WakeQueue(path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  talos::WakeReceiver receiver;
  subscriber.set_reader_wake(reader, receiver.id());

  constexpr int kRounds = 20'000;
  // TALOS_WAKE_SEED replays a failing run's seed.
  const char* seed_text = std::getenv("TALOS_WAKE_SEED");
  const std::uint32_t seed =
      seed_text != nullptr
          ? static_cast<std::uint32_t>(std::strtoul(seed_text, nullptr, 10))
          : std::random_device{}();
  SCOPED_TRACE("TALOS_WAKE_SEED=" + std::to_string(seed));
  std::atomic<int> consumed{0};
  std::atomic<bool> stop{false};
  std::atomic<int> write_failures{0};
  std::thread publisher{[&] {
    for (int i = 0; i < kRounds; ++i) {
      // Publish only once the previous message is read, so the publication
      // meets the reader going to sleep rather than reading. Spin first:
      // a yield would let the reader fall asleep every round.
      for (std::uint32_t spins = 0;
           consumed.load(std::memory_order_acquire) < i; ++spins) {
        if (stop.load(std::memory_order_acquire)) return;
        if (spins >= kSpinsBeforeYield) std::this_thread::yield();
      }
      if (writer.write(BytesOf({i, 0.0F})) != WriteResult::SUCCESS) {
        write_failures.fetch_add(1);
      }
    }
  }};

  std::minstd_rand jitter{seed};
  int expected = 0;
  int sleeps = 0;
  bool overslept = false;
  ReadResult last = ReadResult::OK;
  while (expected < kRounds) {
    Message::TestMessage received{};
    MessageInfo info{};
    last = subscriber.read_next(
        reader, std::as_writable_bytes(std::span{&received, 1}), info);
    if (last == ReadResult::OK) {
      if (received.id() != expected) break;
      consumed.store(++expected, std::memory_order_release);
      // An atomic load per spin, which the compiler cannot elide.
      for (std::uint32_t spin = jitter() % kMaxJitterSpins; spin > 0; --spin) {
        (void)stop.load(std::memory_order_relaxed);
      }
      continue;
    }
    if (last != ReadResult::EMPTY) break;
    if (!subscriber.arm_wake(reader)) continue;
    ++sleeps;
    if (WakeReadable(receiver, kWakeHangBoundMs) != 1) {
      overslept = true;
      break;
    }
    receiver.drain();
  }
  stop.store(true, std::memory_order_release);
  publisher.join();

  EXPECT_FALSE(overslept) << "asleep past publication " << expected << " of "
                          << kRounds << " for " << kWakeHangBoundMs << " ms";
  EXPECT_EQ(expected, kRounds)
      << "stopped on read result " << static_cast<int>(last);
  EXPECT_EQ(write_failures.load(), 0);
  // Otherwise the race was never run.
  EXPECT_GT(sleeps, 0);
}

// --- reader table
// ---------------------------------------------------------------

namespace {

// The reader count REQ-CONTRACT-36 states, written out rather than taken
// from MAX_READERS so that a smaller table fails here.
constexpr std::size_t kRequiredReaders = 32;

// One reader process of the full-table test: claims a slot, arms it on its
// own receiver, reports that on `armed_fd`, waits for the parent to close
// `go_fd` (every reader armed), sleeps until a publication wakes it, then
// reads `burst` messages in order with none dropped, sleeping again whenever
// it catches up. Returns 0, or the step that failed.
//
// The hang bound starts at the go, not at the arm: the first publication
// follows the last of 32 forks, which under a sanitizer on a slow host
// (about 375 ms each) can come after an early reader's bound would have run
// out. Waiting for the go first loses no wake: the receiver's fd is a
// datagram socket, readable while a notification is queued (wake.h, fd()),
// so a notification that arrived before the wait still shows.
int ReadBurstOnceWoken(const std::string& path, std::size_t slots, int burst,
                       int armed_fd, int go_fd) {
  try {
    RTMSQueue queue{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    slots,
                    overwrite_sequence_options()};
    const auto reader = queue.register_reader();
    if (!reader) return 1;
    talos::WakeReceiver receiver;
    queue.set_reader_wake(*reader, receiver.id());
    if (!queue.arm_wake(*reader)) return 2;
    const char armed = 1;
    if (::write(armed_fd, &armed, 1) != 1) return 3;
    // End of file once the parent closes its end; a byte is never written.
    char go = 0;
    ssize_t got = 0;
    do {
      got = ::read(go_fd, &go, 1);
    } while (got < 0 && errno == EINTR);
    if (got != 0) return 9;
    if (WakeReadable(receiver, kWakeHangBoundMs) != 1) return 4;
    receiver.drain();
    for (int expected = 0; expected < burst;) {
      Message::TestMessage received{};
      MessageInfo info{};
      const ReadResult result = queue.read_next(
          *reader, std::as_writable_bytes(std::span{&received, 1}), info);
      if (result == ReadResult::OK) {
        if (received.id() != expected || info.dropped != 0) return 5;
        ++expected;
      } else if (result != ReadResult::EMPTY) {
        return 6;
      } else if (queue.arm_wake(*reader)) {
        if (WakeReadable(receiver, kWakeHangBoundMs) != 1) return 7;
        receiver.drain();
      }
    }
    return 0;
  } catch (...) {
    return 8;
  }
}

}  // namespace

// A topic read by 32 processes, as the Driver Station topic of a robot with
// six mechanisms is: every reader holds a slot at once, the first
// publication wakes all 32 armed on it (one still on its way to poll()
// finds the wake pending), each reads every message of the burst, and a
// 33rd claim finds no slot.
// REQ-CONTRACT-36
TEST(RTMSReaderTable, ThirtyTwoReaderProcessesAreEachWokenAndReadEverything) {
  constexpr std::size_t kSlots = 64;
  constexpr int kBurst = 48;  // fewer than kSlots: no reader can be lapped
  const std::string path = make_test_path("full_table");
  RTMSQueue writer{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   kSlots,
                   publisher_options()};

  int armed[2];
  ASSERT_EQ(::pipe(armed), 0);
  // Closed once every reader has armed (or the count fell short), so each
  // reader's wake bound starts with the publication, not with its own fork.
  int go[2];
  ASSERT_EQ(::pipe(go), 0);
  std::vector<pid_t> children;
  for (std::size_t i = 0; i < kRequiredReaders; ++i) {
    const pid_t child = ::fork();
    if (child == 0) {
      ::close(armed[0]);
      ::close(go[1]);
      ::_exit(ReadBurstOnceWoken(path, kSlots, kBurst, armed[1], go[0]));
    }
    if (child < 0) break;
    children.push_back(child);
  }
  const int fork_error = errno;
  ::close(armed[1]);
  ::close(go[0]);
  if (children.size() != kRequiredReaders) ::close(go[1]);
  ASSERT_EQ(children.size(), kRequiredReaders) << std::strerror(fork_error);

  // Each byte is one reader holding its slot, armed. A reader that failed
  // first closes its end without writing, so the count falls short instead
  // of hanging.
  std::size_t armed_readers = 0;
  pollfd entry{.fd = armed[0], .events = POLLIN, .revents = 0};
  while (armed_readers < kRequiredReaders &&
         ::poll(&entry, 1, kWakeHangBoundMs) == 1) {
    std::array<char, kRequiredReaders> bytes{};
    const ssize_t got = ::read(armed[0], bytes.data(), bytes.size());
    if (got <= 0) break;
    armed_readers += static_cast<std::size_t>(got);
  }
  ::close(armed[0]);
  ::close(go[1]);
  EXPECT_EQ(armed_readers, kRequiredReaders);
  EXPECT_FALSE(writer.register_reader().has_value())
      << "a 33rd reader claimed a slot";

  ASSERT_EQ(writer.write(BytesOf({0, 0.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), kRequiredReaders)
      << "the first publication must wake every armed reader once";
  for (int i = 1; i < kBurst; ++i) {
    ASSERT_EQ(writer.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS);
  }

  for (std::size_t i = 0; i < children.size(); ++i) {
    int status = 0;
    ASSERT_EQ(::waitpid(children[i], &status, 0), children[i]);
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "reader " << i << " exited with " << WEXITSTATUS(status)
        << " (1: no slot, 2: arm, 3: report, 4: never woken, 5: wrong or "
           "dropped message, 6: read failed, 7: not woken again, 8: threw, "
           "9: go pipe)";
  }
}
