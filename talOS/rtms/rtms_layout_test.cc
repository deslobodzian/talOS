// Unit tests for RTMS 128 B cache-line isolation, bit-skipping reader wake
// notification, and clean reader cursor advancement after torn reads.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"
#include "talOS/schema/identity.h"

namespace {

constexpr std::size_t kExpectedCacheLineBytes = 128;
constexpr std::size_t kExpectedWriterOffsetBytes = 256;
constexpr std::size_t kExpectedWaitersOffsetBytes = 384;
constexpr std::size_t kExpectedReadersOffsetBytes = 512;
constexpr std::size_t kExpectedHeaderBytes = 4608;
constexpr std::size_t kTestSlots = 8;
constexpr int kWakePollTimeoutMs = 200;

struct LayoutPayload {
  std::uint64_t value{0};
};

const talos::schema::Identity kLayoutSchema{"test.RtmsLayoutPayload",
                                            0x4C41594F55540001ULL};

int WakeReadable(const talos::WakeReceiver& receiver, int timeout_ms) {
  pollfd fd{};
  fd.fd = receiver.fd();
  fd.events = POLLIN;
  return ::poll(&fd, 1, timeout_ms);
}

// REQ-RT-12, REQ-RT-19: Writer, Waiters, and each Reader occupy distinct
// 128 B cache lines so reader arm_wake() fetch_or and cross-reader cursor
// updates never invalidate the producer's sequence cache line.
TEST(RtmsLayoutTest, CacheLineIsolationBetweenWriterWaitersAndReaders) {
  static_assert(CACHE_LINE == kExpectedCacheLineBytes);
  static_assert(sizeof(Writer) == CACHE_LINE);
  static_assert(alignof(Writer) == CACHE_LINE);
  static_assert(sizeof(Waiters) == CACHE_LINE);
  static_assert(alignof(Waiters) == CACHE_LINE);
  static_assert(sizeof(Reader) == CACHE_LINE);
  static_assert(alignof(Reader) == CACHE_LINE);
  static_assert(offsetof(RTMSHeader, writer) == kExpectedWriterOffsetBytes);
  static_assert(offsetof(RTMSHeader, waiters) == kExpectedWaitersOffsetBytes);
  static_assert(offsetof(RTMSHeader, readers) == kExpectedReadersOffsetBytes);
  static_assert(sizeof(RTMSHeader) == kExpectedHeaderBytes);

  RTMSHeader header{};
  const auto addr = [](const void* ptr) {
    return reinterpret_cast<std::uintptr_t>(ptr);
  };
  const std::uintptr_t writer_line = addr(&header.writer) / CACHE_LINE;
  const std::uintptr_t waiters_line = addr(&header.waiters) / CACHE_LINE;
  EXPECT_NE(writer_line, waiters_line);
  EXPECT_EQ(addr(&header.waiters) - addr(&header.writer), CACHE_LINE);
  EXPECT_EQ(addr(&header.readers[0]) - addr(&header.waiters), CACHE_LINE);
  for (std::size_t i = 0; i < MAX_READERS; ++i) {
    const std::uintptr_t reader_line = addr(&header.readers[i]) / CACHE_LINE;
    EXPECT_NE(reader_line, writer_line);
    EXPECT_NE(reader_line, waiters_line);
    if (i > 0) {
      EXPECT_EQ(addr(&header.readers[i]) - addr(&header.readers[i - 1]),
                CACHE_LINE);
    }
  }
}

// REQ-RT-19: bit-skipping notify_readers wakes sparse armed slots including
// slot 0 and slot MAX_READERS - 1, ignores unarmed slots, and never steps past
// MAX_READERS when wake_all_readers runs on publisher takeover.
TEST(RtmsLayoutTest, BitSkippingNotifyWakesSparseAndLastReaderSlots) {
  const std::string path = "/rtms_layout_wake";
  ::shm_unlink(ShmObjectName(path).c_str());

  RTMSQueue subscriber{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE},
  };

  std::vector<std::size_t> slots;
  slots.reserve(MAX_READERS);
  for (std::size_t i = 0; i < MAX_READERS; ++i) {
    const auto id = subscriber.register_reader();
    ASSERT_TRUE(id.has_value()) << "slot " << i;
    slots.push_back(*id);
  }

  constexpr std::size_t kMidSlot = MAX_READERS / 2;
  constexpr std::size_t kLastSlot = MAX_READERS - 1;
  talos::WakeReceiver first_rx;
  talos::WakeReceiver mid_rx;
  talos::WakeReceiver last_rx;
  talos::WakeReceiver idle_rx;

  subscriber.set_reader_wake(slots[0], first_rx.id());
  subscriber.set_reader_wake(slots[kMidSlot], mid_rx.id());
  subscriber.set_reader_wake(slots[kLastSlot], last_rx.id());
  subscriber.set_reader_wake(slots[1], idle_rx.id());

  // Publisher open calls wake_all_readers() across the full MAX_READERS mask.
  RTMSQueue writer{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  EXPECT_EQ(writer.wakes_sent(), 4u);
  EXPECT_EQ(WakeReadable(first_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(mid_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(last_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(idle_rx, kWakePollTimeoutMs), 1);
  first_rx.drain();
  mid_rx.drain();
  last_rx.drain();
  idle_rx.drain();

  // Arm only sparse slots (0, mid, last); slot 1 stays unarmed.
  ASSERT_TRUE(subscriber.arm_wake(slots[0]));
  ASSERT_TRUE(subscriber.arm_wake(slots[kMidSlot]));
  ASSERT_TRUE(subscriber.arm_wake(slots[kLastSlot]));

  const LayoutPayload payload{.value = 42};
  ASSERT_EQ(writer.write(std::as_bytes(std::span{&payload, 1})),
            WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), 7u);
  EXPECT_EQ(WakeReadable(first_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(mid_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(last_rx, kWakePollTimeoutMs), 1);
  EXPECT_EQ(WakeReadable(idle_rx, 0), 0);

  for (const std::size_t id : slots) {
    subscriber.release_reader(id);
  }
}

// REQ-RT-12: advance_reader_to_head computes exact skipped frames
// (head - reader.sequence), advances the cursor cleanly, and prevents double
// counting on subsequent reads.
TEST(RtmsLayoutTest, AdvanceReaderToHeadCountsExactSkippedFrames) {
  const std::string path = "/rtms_layout_advance";
  ::shm_unlink(ShmObjectName(path).c_str());

  RTMSQueue writer{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  RTMSQueue subscriber{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE},
  };
  const auto reader = subscriber.register_reader();
  ASSERT_TRUE(reader.has_value());

  constexpr std::uint64_t kOverwrittenFrames = 50;
  for (std::uint64_t i = 0; i < kOverwrittenFrames; ++i) {
    const LayoutPayload payload{.value = i};
    ASSERT_EQ(writer.write(std::as_bytes(std::span{&payload, 1})),
              WriteResult::SUCCESS);
  }

  EXPECT_EQ(subscriber.advance_reader_to_head(*reader), kOverwrittenFrames);
  EXPECT_EQ(subscriber.reader_sequence(*reader), kOverwrittenFrames);
  EXPECT_EQ(subscriber.advance_reader_to_head(*reader), 0u);

  const LayoutPayload next_payload{.value = kOverwrittenFrames};
  ASSERT_EQ(writer.write(std::as_bytes(std::span{&next_payload, 1})),
            WriteResult::SUCCESS);
  LayoutPayload read_back{};
  MessageInfo info{};
  ASSERT_EQ(
      subscriber.read_next(
          *reader, std::as_writable_bytes(std::span{&read_back, 1}), info),
      ReadResult::OK);
  EXPECT_EQ(read_back.value, kOverwrittenFrames);
  EXPECT_EQ(info.sequence, kOverwrittenFrames);
  EXPECT_EQ(info.dropped, 0u);

  subscriber.release_reader(*reader);
  EXPECT_EQ(subscriber.advance_reader_to_head(*reader), 0u);
  EXPECT_EQ(subscriber.advance_reader_to_head(MAX_READERS), 0u);
}

// REQ-RT-20: RTMSQueue publisher opens one shared WakeSender fd at
// construction, keeps the same fd across multi-reader churn and gone
// receivers, and emits zero stderr bytes or fd allocations during write().
TEST(RtmsLayoutTest,
     SharedWakeSenderHandlesMultiReaderChurnWithZeroStderrOrFd) {
  const std::string path = "/rtms_layout_churn";
  ::shm_unlink(ShmObjectName(path).c_str());

  RTMSQueue writer{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  const int shared_fd = writer.wake_sender_fd();
  ASSERT_GE(shared_fd, 0);

  RTMSQueue subscriber{
      path,
      sizeof(LayoutPayload),
      alignof(LayoutPayload),
      kLayoutSchema,
      kTestSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE},
  };

  int stderr_pipe[2];
  ASSERT_EQ(::pipe(stderr_pipe), 0);
  const int saved_stderr = ::dup(STDERR_FILENO);
  ASSERT_GE(saved_stderr, 0);
  ASSERT_EQ(::dup2(stderr_pipe[1], STDERR_FILENO), STDERR_FILENO);
  ::close(stderr_pipe[1]);
  ASSERT_EQ(::fcntl(stderr_pipe[0], F_SETFL, O_NONBLOCK), 0);

  const int expected_next_fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(expected_next_fd, 0);
  ASSERT_EQ(::close(expected_next_fd), 0);

  constexpr int kRounds = 6;
  for (int round = 0; round < kRounds; ++round) {
    std::vector<std::size_t> slots;
    std::vector<talos::WakeReceiver> receivers(MAX_READERS);
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      const auto slot = subscriber.register_reader();
      ASSERT_TRUE(slot.has_value()) << "round " << round << " slot " << i;
      slots.push_back(*slot);
      subscriber.set_reader_wake(*slot, receivers[i].id());
      ASSERT_TRUE(subscriber.arm_wake(*slot));
    }
    // Destroy half the receivers before the first write() to exercise
    // RECEIVER_GONE on write(), then replace them and notify again.
    for (std::size_t i = 0; i < MAX_READERS; i += 2) {
      receivers[i] = talos::WakeReceiver{};
    }
    const LayoutPayload payload{.value = static_cast<std::uint64_t>(round)};
    ASSERT_EQ(writer.write(std::as_bytes(std::span{&payload, 1})),
              WriteResult::SUCCESS);
    EXPECT_EQ(writer.wake_sender_fd(), shared_fd);
    for (std::size_t i = 1; i < MAX_READERS; i += 2) {
      EXPECT_EQ(WakeReadable(receivers[i], kWakePollTimeoutMs), 1);
      receivers[i].drain();
    }
    for (std::size_t i = 0; i < MAX_READERS; i += 2) {
      subscriber.advance_reader_to_head(slots[i]);
      subscriber.set_reader_wake(slots[i], receivers[i].id());
      ASSERT_TRUE(subscriber.arm_wake(slots[i]));
    }
    ASSERT_EQ(writer.write(std::as_bytes(std::span{&payload, 1})),
              WriteResult::SUCCESS);
    EXPECT_EQ(writer.wake_sender_fd(), shared_fd);
    for (std::size_t i = 0; i < MAX_READERS; i += 2) {
      EXPECT_EQ(WakeReadable(receivers[i], kWakePollTimeoutMs), 1);
      receivers[i].drain();
    }
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      subscriber.release_reader(slots[i]);
    }
  }

  const int probe_fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(probe_fd, 0);
  ASSERT_EQ(::close(probe_fd), 0);
  EXPECT_EQ(probe_fd, expected_next_fd);
  EXPECT_EQ(writer.wake_failures(), 0u);

  std::fflush(stderr);
  ASSERT_EQ(::dup2(saved_stderr, STDERR_FILENO), STDERR_FILENO);
  ::close(saved_stderr);
  char buf[64];
  EXPECT_EQ(::read(stderr_pipe[0], buf, sizeof(buf)), 0);
  ::close(stderr_pipe[0]);
}

}  // namespace
