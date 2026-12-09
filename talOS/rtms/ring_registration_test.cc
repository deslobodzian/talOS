// Deterministic reader-registration boundary tests: a reader registered while
// a DROP_NEWEST writer publishes, its two steps run one at a time.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <format>
#include <initializer_list>
#include <latch>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

#include "talOS/memory/lock_file.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/ring_test_payload.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos::rtms_test {

// Runs register_reader()'s two steps apart, and stands in for a writer
// part-way through write(), with the same stores write() makes.
class RegistrationPeer {
 public:
  static std::optional<std::uint64_t> Claim(RTMSQueue& queue,
                                            std::size_t reader_id) {
    return queue.claim_reader_slot(reader_id);
  }

  static bool Activate(RTMSQueue& queue, std::size_t reader_id,
                       std::uint64_t current) {
    return queue.activate_reader_slot(reader_id, current);
  }

  // write()'s slot stores for publication `sequence`: payload words, then
  // the publication time, all 8-byte relaxed atomic words; nothing published.
  static void StoreSlot(RTMSQueue& queue, std::uint64_t sequence,
                        std::span<const std::uint64_t> words,
                        std::int64_t publish_time_ns) {
    std::byte* slot = queue.slot_address(sequence);
    for (std::size_t off = 0; off < queue.publish_time_offset_;
         off += sizeof(std::uint64_t)) {
      const std::size_t index = off / sizeof(std::uint64_t);
      std::atomic_ref<std::uint64_t>(
          *reinterpret_cast<std::uint64_t*>(slot + off))
          .store(index < words.size() ? words[index] : 0,
                 std::memory_order_relaxed);
    }
    std::atomic_ref<std::int64_t>(
        *reinterpret_cast<std::int64_t*>(slot + queue.publish_time_offset_))
        .store(publish_time_ns, std::memory_order_relaxed);
  }

  // write()'s DROP_NEWEST publication of `sequence` after StoreSlot(). No
  // reader armed a wake, so there is nobody to notify.
  static void Publish(RTMSQueue& queue, std::uint64_t sequence) {
    queue.header_->writer.reliable_sequence.store(sequence + 1,
                                                  std::memory_order_release);
    queue.header_->writer.sequence.store(sequence + 1,
                                         std::memory_order_seq_cst);
  }

  static const RTMSHeader* Header(const RTMSQueue& queue) {
    return queue.header_;
  }

  static void SetOnReclaimWait(void (*callback)(std::uint64_t, int)) {
    RTMSQueue::on_reclaim_wait_ = callback;
  }
  static void SetOnUnlinkVerified(void (*callback)(std::uint64_t)) {
    RTMSQueue::on_unlink_verified_ = callback;
  }

  static void SetOnSessionClaimed(void (*callback)(std::uint64_t)) {
    RTMSQueue::on_session_claimed_ = callback;
  }

  static void SetOnSegmentCreated(void (*callback)()) {
    RTMSQueue::on_segment_created_ = callback;
  }

  static void SetOnNameLockWait(void (*callback)()) {
    RTMSQueue::on_name_lock_wait_ = callback;
  }

  static void SetOnOutrightUnlink(void (*callback)(const char*)) {
    RTMSQueue::on_outright_unlink_ = callback;
  }

  static int NameLockWaitAttempts() {
    return RTMSQueue::name_lock_wait_attempts_;
  }

  static void SetNameLockWaitAttempts(int attempts) {
    RTMSQueue::name_lock_wait_attempts_ = attempts;
  }

  static int ClaimantWaitAttempts() {
    return RTMSQueue::claimant_wait_attempts_;
  }

  static void SetClaimantWaitAttempts(int attempts) {
    RTMSQueue::claimant_wait_attempts_ = attempts;
  }
};

}  // namespace talos::rtms_test

namespace {

using talos::rtms_test::FillRingPayload;
using talos::rtms_test::FirstForeignWord;
using talos::rtms_test::RegistrationPeer;
using talos::rtms_test::RingPublishTime;

constexpr std::size_t kDropNewestWords = 16;
using DropNewestPayload = std::array<std::uint64_t, kDropNewestWords>;
const talos::schema::Identity kDropNewestSchema{"test.RingDropNewest",
                                                0x44524f50};

RTMSQueue MakeDropNewestQueue(const std::string& name, std::size_t slots) {
  return RTMSQueue{
      name + "_" + std::to_string(::getpid()),
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      slots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
}

void WriteSequences(RTMSQueue& queue, std::uint64_t first,
                    std::uint64_t count) {
  DropNewestPayload message{};
  for (std::uint64_t sequence = first; sequence < first + count; ++sequence) {
    FillRingPayload(message, sequence);
    ASSERT_EQ(
        queue
            .write(std::as_bytes(std::span{message}), RingPublishTime(sequence))
            .result,
        WriteResult::SUCCESS)
        << "sequence " << sequence;
  }
}

std::string Describe(ReadResult read, const MessageInfo& info,
                     const DropNewestPayload& copy, std::uint64_t sequence) {
  return std::format(
      "result {}, sequence {}, dropped {}, publish time {}, words that are "
      "sequence {}'s before the first that is not: {} of {}",
      static_cast<int>(read), info.sequence, info.dropped, info.publish_time_ns,
      sequence, FirstForeignWord(copy, sequence), kDropNewestWords);
}

// REQ-CONTRACT-36: a DROP_NEWEST writer that saw no active reader may publish
// a full ring while a reader registers, and be admitted for the next write
// into the slot the reader's starting cursor names. The reader then starts at
// the writer, never reading that slot's next publication under the old
// sequence.
TEST(RingRegistration, ReaderRegisteredAcrossAFullRingStartsAtTheWriter) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kReader = 0;
  RTMSQueue queue = MakeDropNewestQueue("/ring_join_full", kSlots);
  constexpr std::uint64_t kStart = 2;  // the cursor the claim takes
  ASSERT_NO_FATAL_FAILURE(WriteSequences(queue, 0, kStart));

  const std::optional<std::uint64_t> current =
      RegistrationPeer::Claim(queue, kReader);
  ASSERT_EQ(current, std::optional<std::uint64_t>{kStart});
  ASSERT_NO_FATAL_FAILURE(WriteSequences(queue, kStart, kSlots));
  constexpr std::uint64_t kNext = kStart + kSlots;  // in kStart's slot
  ASSERT_EQ(queue.writer_sequence(), kNext);
  // The writer's own admission check, before the reader is active: the
  // write of kNext is admitted.
  ASSERT_LE((queue.writer_sequence() + 1) - queue.minimum_read_position(),
            kSlots);
  ASSERT_TRUE(RegistrationPeer::Activate(queue, kReader, current.value()));

  // That admitted writer, part-way through: kNext's words are in the slot,
  // not yet published.
  DropNewestPayload message{};
  FillRingPayload(message, kNext);
  RegistrationPeer::StoreSlot(queue, kNext, message, RingPublishTime(kNext));

  DropNewestPayload copy{};
  MessageInfo info{};
  ReadResult read =
      queue.read_next(kReader, std::as_writable_bytes(std::span{copy}), info);
  ASSERT_EQ(read, ReadResult::EMPTY) << Describe(read, info, copy, kNext);

  RegistrationPeer::Publish(queue, kNext);
  read =
      queue.read_next(kReader, std::as_writable_bytes(std::span{copy}), info);
  EXPECT_EQ(read, ReadResult::OK);
  EXPECT_EQ(info.sequence, kNext);
  EXPECT_EQ(info.dropped, 0U);
  EXPECT_EQ(info.publish_time_ns, RingPublishTime(kNext));
  EXPECT_EQ(FirstForeignWord(copy, kNext), kDropNewestWords)
      << Describe(read, info, copy, kNext);
}

// REQ-CONTRACT-36: a DROP_NEWEST writer refuses to pass its slowest reader,
// whatever that reader's own policy. A reader opened OVERWRITE_OLDEST (as
// every event-loop subscription and Studio's bridge are) exactly a ring
// behind has its oldest unread message held for it, intact: it reads that
// message, none dropped, rather than skip it.
TEST(RingRegistration,
     OverwriteOldestReaderAFullRingBehindReadsTheHeldMessage) {
  constexpr std::size_t kSlots = 4;
  const std::string path = "/ring_policy_mix_" + std::to_string(::getpid());
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue writer{path,
                   sizeof(DropNewestPayload),
                   alignof(DropNewestPayload),
                   kDropNewestSchema,
                   kSlots,
                   RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                               .read_mode = ReadMode::SEQUENCE,
                               .publisher = true}};
  RTMSQueue reader{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                  .read_mode = ReadMode::SEQUENCE}};
  const std::optional<std::size_t> id = reader.register_reader();
  ASSERT_TRUE(id.has_value());
  ASSERT_NO_FATAL_FAILURE(WriteSequences(writer, 0, kSlots));
  DropNewestPayload refused{};
  FillRingPayload(refused, kSlots);
  ASSERT_EQ(
      writer.write(std::as_bytes(std::span{refused}), RingPublishTime(kSlots))
          .result,
      WriteResult::BUFFER_FULL)
      << "the writer passed its slowest reader";

  DropNewestPayload copy{};
  MessageInfo info{};
  ASSERT_EQ(
      reader.read_next(*id, std::as_writable_bytes(std::span{copy}), info),
      ReadResult::OK);
  EXPECT_EQ(info.sequence, 0U) << "the held oldest message was skipped";
  EXPECT_EQ(info.dropped, 0U);
  EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);
}

// REQ-CONTRACT-36: a reader registered while fewer than a ring of messages
// were published starts where its claim found the writer and receives each
// of them, none dropped.
TEST(RingRegistration, ReaderRegisteredAcrossLessThanARingReadsEveryMessage) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kReader = 0;
  RTMSQueue queue = MakeDropNewestQueue("/ring_join_partial", kSlots);
  constexpr std::uint64_t kStart = 2;
  ASSERT_NO_FATAL_FAILURE(WriteSequences(queue, 0, kStart));

  const std::optional<std::uint64_t> current =
      RegistrationPeer::Claim(queue, kReader);
  ASSERT_EQ(current, std::optional<std::uint64_t>{kStart});
  ASSERT_NO_FATAL_FAILURE(WriteSequences(queue, kStart, kSlots - 1));
  ASSERT_TRUE(RegistrationPeer::Activate(queue, kReader, current.value()));

  DropNewestPayload copy{};
  for (std::uint64_t sequence = kStart; sequence < kStart + kSlots - 1;
       ++sequence) {
    MessageInfo info{};
    const ReadResult read =
        queue.read_next(kReader, std::as_writable_bytes(std::span{copy}), info);
    ASSERT_TRUE(read == ReadResult::OK && info.sequence == sequence &&
                info.dropped == 0 &&
                info.publish_time_ns == RingPublishTime(sequence) &&
                FirstForeignWord(copy, sequence) == kDropNewestWords)
        << "expected sequence " << sequence << ": "
        << Describe(read, info, copy, sequence);
  }
  MessageInfo info{};
  EXPECT_EQ(
      queue.read_next(kReader, std::as_writable_bytes(std::span{copy}), info),
      ReadResult::EMPTY);
}

// The longest topic name RTMSQueue accepts, in bytes after the leading slash
// (ValidatePath in rtms.cc, the macOS shared-memory name limit; NAMING.md).
constexpr std::size_t kMaxTopicBytes = 30;
// The longest pid (Linux pid_max is at most 4194304) and counter suffixes
// MakeUniquePath appends.
constexpr std::size_t kMaxPidDigits = 7;
constexpr int kMaxUniqueCounter = 999;
constexpr std::size_t kMaxCounterDigits = 3;

// `prefix` plus "_<pid>_<counter>", unique within this binary's run. Refuses
// a prefix whose name could exceed kMaxTopicBytes with any pid (a sandbox's
// pid namespace gives two-digit pids, a host up to seven), and more names
// than the counter's digits allow, so a name too long anywhere fails here.
std::string MakeUniquePath(const char* prefix) {
  static std::atomic<int> counter{0};
  const std::string_view name = std::string_view{prefix}.substr(1);
  if (name.size() + 1 + kMaxPidDigits + 1 + kMaxCounterDigits >
      kMaxTopicBytes) {
    throw std::logic_error(std::string{"MakeUniquePath: prefix "} + prefix +
                           " is too long for a topic with a " +
                           std::to_string(kMaxPidDigits) + "-digit pid");
  }
  const int unique = counter.fetch_add(1, std::memory_order_relaxed);
  if (unique > kMaxUniqueCounter) {
    throw std::logic_error("MakeUniquePath: more than " +
                           std::to_string(kMaxUniqueCounter + 1) + " names");
  }
  return std::string{prefix} + "_" + std::to_string(::getpid()) + "_" +
         std::to_string(unique);
}

RTMSQueue OpenSubscriber(const std::string& path, std::size_t slots) {
  return RTMSQueue{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      slots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = false},
  };
}

// Creates a standalone segment left in `lifetime_word` with no live writer or
// reader claims, and returns a mapping of its header plus its segment_id.
std::pair<SharedMemoryPtr, std::uint64_t> MakeAbandonedClosingSegment(
    const std::string& path, std::size_t slots, std::uint64_t lifetime_word) {
  ::shm_unlink(ShmObjectName(path).c_str());
  std::optional<RTMSQueue> creator;
  creator.emplace(OpenSubscriber(path, slots));
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  const std::uint64_t segment_id = header->segment_id;
  // Hold an extra synthetic count so destroying `creator` leaves the segment
  // on disk without unlinking it.
  header->lifetime.store(2, std::memory_order_release);
  creator.reset();
  header->lifetime.store(lifetime_word, std::memory_order_release);
  return {std::move(mapping), segment_id};
}

// REQ-CONTRACT-36: an RTMS topic admits 32 simultaneous readers (the cap
// written literally, not MAX_READERS, so a smaller table fails here), refuses a
// 33rd registration with std::nullopt, and admits a new reader once a slot is
// released.
TEST(RingRegistration,
     AdmitsThirtyTwoSimultaneousReadersAndRefusesThirtyThird) {
  constexpr std::size_t kRequiredReaders = 32;
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_cap_32");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };

  std::vector<RTMSQueue> readers;
  readers.reserve(kRequiredReaders);
  std::array<bool, kRequiredReaders> seen{};
  std::size_t first_slot = kRequiredReaders;
  for (std::size_t i = 0; i < kRequiredReaders; ++i) {
    readers.push_back(OpenSubscriber(path, kSlots));
    const std::optional<std::size_t> slot = readers.back().register_reader();
    ASSERT_TRUE(slot.has_value()) << "reader " << i << " was refused";
    ASSERT_LT(*slot, kRequiredReaders);
    EXPECT_FALSE(seen[*slot]) << "duplicate reader slot " << *slot;
    seen[*slot] = true;
    if (i == 0) first_slot = *slot;
  }

  RTMSQueue extra = OpenSubscriber(path, kSlots);
  EXPECT_FALSE(extra.register_reader().has_value())
      << "a 33rd reader claimed a slot";

  readers.front().release_reader(first_slot);
  const std::optional<std::size_t> reclaimed = extra.register_reader();
  ASSERT_TRUE(reclaimed.has_value()) << "released slot was not reusable";
  EXPECT_EQ(*reclaimed, first_slot);
}

// Destroying an RTMSQueue without calling release_reader() frees its reader
// slots, wake receivers, and wake arms so repeated open/register/destroy cycles
// never exhaust MAX_READERS.
TEST(RingRegistration, DestroyedQueueReleasesReaderSlotsAndWakeArms) {
  static_assert(std::is_nothrow_destructible_v<RTMSQueue>);
  static_assert(std::is_nothrow_move_assignable_v<RTMSQueue>);
  static_assert(noexcept(std::declval<RTMSQueue&>().release_reader(0)));

  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_close_slots");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  const RTMSHeader* header = RegistrationPeer::Header(publisher);

  for (std::size_t i = 0; i < MAX_READERS + 4; ++i) {
    std::size_t slot_id = MAX_READERS;
    {
      RTMSQueue subscriber = OpenSubscriber(path, kSlots);
      const std::optional<std::size_t> reader = subscriber.register_reader();
      ASSERT_TRUE(reader.has_value()) << "exhausted MAX_READERS at cycle " << i;
      slot_id = *reader;
      const std::uint64_t wake_id = 0x1000U + i;
      subscriber.set_reader_wake(slot_id, wake_id);
      ASSERT_TRUE(subscriber.arm_wake(slot_id));
      ASSERT_NE(header->readers[slot_id].state.load(std::memory_order_acquire),
                0U);
      ASSERT_EQ(
          header->readers[slot_id].wake_id.load(std::memory_order_acquire),
          wake_id);
      ASSERT_NE(header->writer.waiters.load(std::memory_order_acquire) &
                    (std::uint64_t{1} << slot_id),
                0U);
    }
    EXPECT_EQ(header->readers[slot_id].state.load(std::memory_order_acquire),
              0U)
        << "leaked reader slot at cycle " << i;
    EXPECT_EQ(header->readers[slot_id].wake_id.load(std::memory_order_acquire),
              0U)
        << "leaked wake_id at cycle " << i;
    EXPECT_EQ(header->writer.waiters.load(std::memory_order_acquire) &
                  (std::uint64_t{1} << slot_id),
              0U)
        << "leaked wake arm at cycle " << i;
  }
}

// Destroying an unread subscriber without calling
// release_reader() unblocks a DROP_NEWEST publisher rather than permanently
// stalling it on BUFFER_FULL.
TEST(RingRegistration, DestroyedReaderDoesNotStallDropNewestWriter) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_close_stall");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };

  {
    RTMSQueue subscriber = OpenSubscriber(path, kSlots);
    ASSERT_TRUE(subscriber.register_reader().has_value());
    ASSERT_NO_FATAL_FAILURE(WriteSequences(publisher, 0, kSlots));
    DropNewestPayload message{};
    FillRingPayload(message, kSlots);
    ASSERT_EQ(
        publisher
            .write(std::as_bytes(std::span{message}), RingPublishTime(kSlots))
            .result,
        WriteResult::BUFFER_FULL);
  }

  DropNewestPayload message{};
  FillRingPayload(message, kSlots);
  EXPECT_EQ(
      publisher
          .write(std::as_bytes(std::span{message}), RingPublishTime(kSlots))
          .result,
      WriteResult::SUCCESS);
}

// Move-assigning over an RTMSQueue releases the
// overwritten queue's reader slots and wake arms while keeping the moved-from
// queue's slot active.
TEST(RingRegistration, MoveAssignmentReleasesOverwrittenQueueReaderSlots) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_move_assign");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
  const RTMSHeader* header = RegistrationPeer::Header(publisher);

  std::size_t id_a = MAX_READERS;
  std::size_t id_b = MAX_READERS;
  {
    RTMSQueue sub_a = OpenSubscriber(path, kSlots);
    RTMSQueue sub_b = OpenSubscriber(path, kSlots);
    const auto reg_a = sub_a.register_reader();
    const auto reg_b = sub_b.register_reader();
    ASSERT_TRUE(reg_a.has_value());
    ASSERT_TRUE(reg_b.has_value());
    id_a = *reg_a;
    id_b = *reg_b;
    ASSERT_NE(id_a, id_b);
    sub_a.set_reader_wake(id_a, 0x2222U);
    ASSERT_TRUE(sub_a.arm_wake(id_a));

    sub_a = std::move(sub_b);

    EXPECT_EQ(header->readers[id_a].state.load(std::memory_order_acquire), 0U);
    EXPECT_EQ(header->readers[id_a].wake_id.load(std::memory_order_acquire),
              0U);
    EXPECT_EQ(header->writer.waiters.load(std::memory_order_acquire) &
                  (std::uint64_t{1} << id_a),
              0U);
    EXPECT_NE(header->readers[id_b].state.load(std::memory_order_acquire), 0U);

    ASSERT_NO_FATAL_FAILURE(WriteSequences(publisher, 0, 1));
    DropNewestPayload copy{};
    MessageInfo info{};
    EXPECT_EQ(
        sub_a.read_next(id_b, std::as_writable_bytes(std::span{copy}), info),
        ReadResult::OK);
    EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);
  }
  EXPECT_EQ(header->readers[id_b].state.load(std::memory_order_acquire), 0U);
}

// A forked child destroying an inherited RTMSQueue must not release its
// parent's reader slot or wake arm.
TEST(RingRegistration, ForkedChildDestructionPreservesParentReaderSlot) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_fork_close");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue owner{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true,
                  .session_owner = true},
  };
  const RTMSHeader* header = RegistrationPeer::Header(owner);

  std::optional<RTMSQueue> subscriber;
  subscriber.emplace(OpenSubscriber(path, kSlots));
  const auto reg = subscriber->register_reader();
  ASSERT_TRUE(reg.has_value());
  const std::size_t slot_id = *reg;
  constexpr std::uint64_t kWakeId = 0xBEEFU;
  subscriber->set_reader_wake(slot_id, kWakeId);
  ASSERT_TRUE(subscriber->arm_wake(slot_id));

  const pid_t child = ::fork();
  ASSERT_NE(child, -1);
  if (child == 0) {
    subscriber.reset();
    ::_exit(0);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);

  EXPECT_NE(header->readers[slot_id].state.load(std::memory_order_acquire), 0U);
  EXPECT_EQ(header->readers[slot_id].wake_id.load(std::memory_order_acquire),
            kWakeId);
  EXPECT_NE(header->writer.waiters.load(std::memory_order_acquire) &
                (std::uint64_t{1} << slot_id),
            0U);

  ASSERT_NO_FATAL_FAILURE(WriteSequences(owner, 0, 1));
  DropNewestPayload copy{};
  MessageInfo info{};
  EXPECT_EQ(subscriber->read_next(
                slot_id, std::as_writable_bytes(std::span{copy}), info),
            ReadResult::OK);
  EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);

  subscriber.reset();
  EXPECT_EQ(header->readers[slot_id].state.load(std::memory_order_acquire), 0U);
  EXPECT_EQ(header->readers[slot_id].wake_id.load(std::memory_order_acquire),
            0U);
  EXPECT_EQ(header->writer.waiters.load(std::memory_order_acquire) &
                (std::uint64_t{1} << slot_id),
            0U);
}

// REQ-OPS-03, REQ-CONTRACT-21: a forked child destroying inherited standalone
// or session_owner RTMSQueues must not decrement the parent's lifetime count,
// mark the segment closing, or unlink the parent's live shared-memory segment.
TEST(RingRegistration, ForkedChildDestructionPreservesParentSegmentLifetime) {
  constexpr std::size_t kSlots = 4;
  const std::string standalone_path = MakeUniquePath("/ring_fork_alone");
  const std::string session_path = MakeUniquePath("/ring_fork_session");
  ::shm_unlink(ShmObjectName(standalone_path).c_str());
  ::shm_unlink(ShmObjectName(session_path).c_str());

  std::optional<RTMSQueue> standalone;
  standalone.emplace(RTMSQueue{
      standalone_path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  });
  std::optional<RTMSQueue> session;
  session.emplace(RTMSQueue{
      session_path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true,
                  .session_owner = true},
  });

  const RTMSHeader* standalone_hdr = RegistrationPeer::Header(*standalone);
  const std::uint64_t standalone_id = standalone_hdr->segment_id;
  const std::uint64_t session_id =
      RegistrationPeer::Header(*session)->segment_id;
  ASSERT_EQ(standalone_hdr->lifetime.load(std::memory_order_acquire), 1U);

  const pid_t child = ::fork();
  ASSERT_NE(child, -1);
  if (child == 0) {
    standalone.reset();
    session.reset();
    ::_exit(0);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);

  EXPECT_EQ(standalone_hdr->lifetime.load(std::memory_order_acquire), 1U)
      << "forked child corrupted parent's standalone lifetime count";
  {
    RTMSQueue peer = OpenSubscriber(standalone_path, kSlots);
    EXPECT_EQ(RegistrationPeer::Header(peer)->segment_id, standalone_id)
        << "forked child unlinked parent's standalone segment";
  }
  {
    RTMSQueue peer = OpenSubscriber(session_path, kSlots);
    EXPECT_EQ(RegistrationPeer::Header(peer)->segment_id, session_id)
        << "forked child unlinked parent's session_owner segment";
  }
}

// REQ-CONTRACT-36: when all MAX_READERS slots hold dead processes and multiple
// live subscribers call register_reader() concurrently, a subscriber that loses
// the reclaim_dead_readers() race (freeing 0 slots itself because a peer just
// freed them) must still rescan and claim a free slot instead of returning
// nullopt.
TEST(RingRegistration,
     ConcurrentRegisterReclaimingFullDeadTableSucceedsForAll) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kThreads = 16;
  const std::string path = MakeUniquePath("/ring_dead_race");
  ::shm_unlink(ShmObjectName(path).c_str());

  // Obtain a guaranteed-dead pid.
  const pid_t dead_child = ::fork();
  ASSERT_NE(dead_child, -1);
  if (dead_child == 0) ::_exit(0);
  int status = 0;
  ASSERT_EQ(::waitpid(dead_child, &status, 0), dead_child);
  const std::uint64_t dead_state =
      (static_cast<std::uint64_t>(dead_child) << 2) |
      static_cast<std::uint64_t>(ReaderState::ACTIVE);

  RTMSQueue owner{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      kSlots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true,
                  .session_owner = true},
  };
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  std::vector<RTMSQueue> subscribers;
  subscribers.reserve(kThreads);
  for (std::size_t i = 0; i < kThreads; ++i) {
    subscribers.push_back(OpenSubscriber(path, kSlots));
  }

  for (int round = 0; round < 10; ++round) {
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      header->readers[i].state.store(dead_state, std::memory_order_release);
    }

    std::latch ready{static_cast<std::ptrdiff_t>(kThreads)};
    std::array<std::optional<std::size_t>, kThreads> slots_claimed{};
    std::vector<std::thread> threads;
    threads.reserve(kThreads);
    for (std::size_t t = 0; t < kThreads; ++t) {
      threads.emplace_back([&, t] {
        ready.arrive_and_wait();
        slots_claimed[t] = subscribers[t].register_reader();
      });
    }
    for (auto& thread : threads) thread.join();

    std::array<bool, MAX_READERS> seen{};
    for (std::size_t t = 0; t < kThreads; ++t) {
      ASSERT_TRUE(slots_claimed[t].has_value())
          << "round " << round << " thread " << t
          << " spuriously failed to register while slots were free";
      const std::size_t id = *slots_claimed[t];
      ASSERT_LT(id, MAX_READERS);
      EXPECT_FALSE(seen[id]) << "duplicate slot " << id;
      seen[id] = true;
      subscribers[t].release_reader(id);
    }
  }
}

// REQ-OPS-03: concurrent openers racing to reclaim a kLifetimeClosing segment
// must elect a single claimant and converge on one fresh segment without
// split-brain unlinking.
TEST(RingRegistration, ConcurrentOpenersReclaimingClosingSegmentShareOne) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kOpeners = 8;
  for (int round = 0; round < 3; ++round) {
    const std::string path = MakeUniquePath("/ring_reclaim_race");
    auto [old_mapping, old_segment_id] =
        MakeAbandonedClosingSegment(path, kSlots, kLifetimeClosing);

    std::latch ready{static_cast<std::ptrdiff_t>(kOpeners)};
    std::vector<std::optional<RTMSQueue>> queues(kOpeners);
    std::vector<std::string> errors(kOpeners);
    std::vector<std::thread> threads;
    threads.reserve(kOpeners);
    for (std::size_t i = 0; i < kOpeners; ++i) {
      threads.emplace_back([&, i] {
        ready.arrive_and_wait();
        try {
          queues[i].emplace(OpenSubscriber(path, kSlots));
        } catch (const std::exception& e) {
          errors[i] = e.what();
        }
      });
    }
    for (auto& thread : threads) thread.join();

    for (std::size_t i = 0; i < kOpeners; ++i) {
      ASSERT_TRUE(errors[i].empty())
          << "round " << round << " opener " << i << ": " << errors[i];
      ASSERT_TRUE(queues[i].has_value());
    }

    const auto* old_header = static_cast<const RTMSHeader*>(old_mapping.ptr());
    EXPECT_EQ(old_header->lifetime.load(std::memory_order_acquire),
              kLifetimeClosing | talos::OwnProcessWord())
        << "round " << round << ": the old segment's claimant";

    const RTMSHeader* shared_header = RegistrationPeer::Header(*queues[0]);
    ASSERT_NE(shared_header->segment_id, old_segment_id);
    for (std::size_t i = 1; i < kOpeners; ++i) {
      EXPECT_EQ(RegistrationPeer::Header(*queues[i])->segment_id,
                shared_header->segment_id)
          << "round " << round << " split-brain on opener " << i;
    }
    EXPECT_EQ(shared_header->lifetime.load(std::memory_order_acquire) &
                  kLifetimeCountMask,
              kOpeners)
        << "round " << round;

    std::vector<std::size_t> reader_ids(kOpeners);
    for (std::size_t i = 1; i < kOpeners; ++i) {
      const auto reg = queues[i]->register_reader();
      ASSERT_TRUE(reg.has_value());
      reader_ids[i] = *reg;
    }
    ASSERT_NO_FATAL_FAILURE(WriteSequences(*queues[0], 0, 1));
    for (std::size_t i = 1; i < kOpeners; ++i) {
      DropNewestPayload copy{};
      MessageInfo info{};
      EXPECT_EQ(
          queues[i]->read_next(reader_ids[i],
                               std::as_writable_bytes(std::span{copy}), info),
          ReadResult::OK)
          << "round " << round << " opener " << i << " missed publication";
      EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);
    }
  }
}

RTMSQueue OpenPublisher(const std::string& path, std::size_t slots) {
  return RTMSQueue{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      slots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true},
  };
}

// Every queue in `queues` is attached to one segment other than
// `old_segment_id`, which counts exactly them, and each reads the publication
// of a publisher opened on `path` afterwards (on whatever segment the name
// then holds).
void ExpectOneSegmentDelivering(const std::string& path, std::size_t slots,
                                const std::vector<RTMSQueue*>& queues,
                                std::uint64_t old_segment_id) {
  ASSERT_FALSE(queues.empty());
  const RTMSHeader* shared_header = RegistrationPeer::Header(*queues[0]);
  EXPECT_NE(shared_header->segment_id, old_segment_id);
  for (std::size_t i = 1; i < queues.size(); ++i) {
    EXPECT_EQ(RegistrationPeer::Header(*queues[i])->segment_id,
              shared_header->segment_id)
        << "queue " << i << " is on another segment";
  }
  EXPECT_EQ(shared_header->lifetime.load(std::memory_order_acquire) &
                kLifetimeCountMask,
            queues.size());

  std::vector<std::size_t> reader_ids(queues.size());
  for (std::size_t i = 0; i < queues.size(); ++i) {
    const auto reg = queues[i]->register_reader();
    ASSERT_TRUE(reg.has_value()) << "queue " << i;
    reader_ids[i] = *reg;
  }
  RTMSQueue publisher = OpenPublisher(path, slots);
  ASSERT_NO_FATAL_FAILURE(WriteSequences(publisher, 0, 1));
  for (std::size_t i = 0; i < queues.size(); ++i) {
    DropNewestPayload copy{};
    MessageInfo info{};
    EXPECT_EQ(queues[i]->read_next(
                  reader_ids[i], std::as_writable_bytes(std::span{copy}), info),
              ReadResult::OK)
        << "queue " << i << " missed the publication";
    EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords) << "queue " << i;
  }
}

// More waits for a live claimant than the 200 after which an opener once
// took over from it: a claimant held this long is held past that wait.
constexpr int kWaitsPastSupersede = 250;

// Holds the first unlink of a closing segment (the claimant's, between its
// check of the name and its shm_unlink) until either every other opener's
// open has returned, or an opener has waited kWaitsPastSupersede times for
// the held claimant. Later unlinks pass.
struct UnlinkHold {
  std::mutex mutex;
  std::condition_variable changed;
  std::atomic<bool> taken{false};
  bool entered{false};
  bool released{false};
  std::size_t returned{0};
  int max_wait{0};
};
UnlinkHold* g_hold = nullptr;

void HoldFirstUnlink(std::uint64_t /*segment_id*/) {
  if (g_hold->taken.exchange(true)) return;
  std::unique_lock lock{g_hold->mutex};
  g_hold->entered = true;
  g_hold->changed.notify_all();
  g_hold->changed.wait(lock, [] { return g_hold->released; });
}

void ReleaseAfterLongWait(std::uint64_t /*segment_id*/, int wait_count) {
  const std::lock_guard lock{g_hold->mutex};
  g_hold->max_wait = std::max(g_hold->max_wait, wait_count);
  if (wait_count > kWaitsPastSupersede) {
    g_hold->released = true;
    g_hold->changed.notify_all();
  }
}

// An opener's open() returned; once `others` have, the hold is released.
void OpenerReturned(std::size_t others) {
  const std::lock_guard lock{g_hold->mutex};
  if (++g_hold->returned >= others) {
    g_hold->released = true;
    g_hold->changed.notify_all();
  }
}

struct HoldGuard {
  explicit HoldGuard(UnlinkHold& hold) {
    g_hold = &hold;
    RegistrationPeer::SetOnUnlinkVerified(HoldFirstUnlink);
    RegistrationPeer::SetOnReclaimWait(ReleaseAfterLongWait);
  }
  ~HoldGuard() { Clear(); }
  HoldGuard(const HoldGuard&) = delete;
  HoldGuard& operator=(const HoldGuard&) = delete;
  static void Clear() {
    RegistrationPeer::SetOnUnlinkVerified(nullptr);
    RegistrationPeer::SetOnReclaimWait(nullptr);
    g_hold = nullptr;
  }
};

// The waits for a live claimant one open() makes before it gives up, lowered
// from the production bound (about a second) so a test reaches it at once.
constexpr int kHeldWaitAttempts = 3;

// Sets how many times an open() waits for live claimants, restoring the
// production bound on destruction.
struct WaitAttemptsGuard {
  explicit WaitAttemptsGuard(int attempts)
      : saved{RegistrationPeer::ClaimantWaitAttempts()} {
    RegistrationPeer::SetClaimantWaitAttempts(attempts);
  }
  ~WaitAttemptsGuard() { RegistrationPeer::SetClaimantWaitAttempts(saved); }
  WaitAttemptsGuard(const WaitAttemptsGuard&) = delete;
  WaitAttemptsGuard& operator=(const WaitAttemptsGuard&) = delete;
  int saved;
};

// REQ-OPS-03: eight openers find an abandoned closing segment with no
// claimant; one claims it and is descheduled between checking that the name
// still holds it and unlinking it (held in the hook). The others wait for
// that live claimant however long it takes and never unlink in its place, so
// its unlink cannot remove a segment one of them created meanwhile: all eight
// end on one fresh segment. Seen in the Cloud Build stress lane (run
// 45133738392): seven openers on one segment, one alone on another.
TEST(RingRegistration, LiveReclaimerHeldPastTheWaitIsNotSuperseded) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kOpeners = 8;
  const std::string path = MakeUniquePath("/ring_reclaim_held");
  auto [old_mapping, old_segment_id] =
      MakeAbandonedClosingSegment(path, kSlots, kLifetimeClosing);

  UnlinkHold hold;
  HoldGuard guard{hold};
  const WaitAttemptsGuard unbounded{std::numeric_limits<int>::max()};
  std::latch ready{static_cast<std::ptrdiff_t>(kOpeners)};
  std::vector<std::optional<RTMSQueue>> queues(kOpeners);
  std::vector<std::string> errors(kOpeners);
  std::vector<std::thread> threads;
  threads.reserve(kOpeners);
  for (std::size_t i = 0; i < kOpeners; ++i) {
    threads.emplace_back([&, i] {
      ready.arrive_and_wait();
      try {
        queues[i].emplace(OpenSubscriber(path, kSlots));
      } catch (const std::exception& e) {
        errors[i] = e.what();
      }
      OpenerReturned(kOpeners - 1);
    });
  }
  for (auto& thread : threads) thread.join();
  const int max_wait = hold.max_wait;
  HoldGuard::Clear();

  ASSERT_TRUE(hold.taken.load()) << "no opener unlinked the closing segment";
  std::vector<RTMSQueue*> opened;
  for (std::size_t i = 0; i < kOpeners; ++i) {
    ASSERT_TRUE(errors[i].empty()) << "opener " << i << ": " << errors[i];
    ASSERT_TRUE(queues[i].has_value());
    opened.push_back(&*queues[i]);
  }
  SCOPED_TRACE(std::format("most waits by one opener for the held claimant: {}",
                           max_wait));
  ASSERT_NO_FATAL_FAILURE(
      ExpectOneSegmentDelivering(path, kSlots, opened, old_segment_id));
}

// REQ-OPS-03: the only queue of a segment closes, marks it closing and is
// descheduled between checking that the name still holds it and unlinking it
// (held in the hook). Four openers that arrive meanwhile wait for that live
// closer and never unlink in its place, so its unlink cannot remove the
// segment one of them created: they and a subscriber that opens after
// everything has finished share one segment.
TEST(RingRegistration, LiveCloserHeldBeforeUnlinkIsNotSuperseded) {
  constexpr std::size_t kSlots = 4;
  constexpr std::size_t kOpeners = 4;
  const std::string path = MakeUniquePath("/ring_closer_held");
  ::shm_unlink(ShmObjectName(path).c_str());

  UnlinkHold hold;
  HoldGuard guard{hold};
  const WaitAttemptsGuard unbounded{std::numeric_limits<int>::max()};
  std::optional<RTMSQueue> only;
  only.emplace(OpenSubscriber(path, kSlots));
  const std::uint64_t old_segment_id =
      RegistrationPeer::Header(*only)->segment_id;
  std::thread closer{[&] { only.reset(); }};
  {
    std::unique_lock lock{hold.mutex};
    hold.changed.wait(lock, [&] { return hold.entered; });
  }

  std::vector<std::optional<RTMSQueue>> queues(kOpeners);
  std::vector<std::string> errors(kOpeners);
  std::vector<std::thread> threads;
  threads.reserve(kOpeners);
  for (std::size_t i = 0; i < kOpeners; ++i) {
    threads.emplace_back([&, i] {
      try {
        queues[i].emplace(OpenSubscriber(path, kSlots));
      } catch (const std::exception& e) {
        errors[i] = e.what();
      }
      OpenerReturned(kOpeners);
    });
  }
  for (auto& thread : threads) thread.join();
  closer.join();
  const int max_wait = hold.max_wait;
  HoldGuard::Clear();

  RTMSQueue late = OpenSubscriber(path, kSlots);
  std::vector<RTMSQueue*> opened;
  for (std::size_t i = 0; i < kOpeners; ++i) {
    ASSERT_TRUE(errors[i].empty()) << "opener " << i << ": " << errors[i];
    ASSERT_TRUE(queues[i].has_value());
    opened.push_back(&*queues[i]);
  }
  opened.push_back(&late);
  SCOPED_TRACE(std::format(
      "queue {} opened last; most waits by one opener for the held closer: {}",
      kOpeners, max_wait));
  ASSERT_NO_FATAL_FAILURE(
      ExpectOneSegmentDelivering(path, kSlots, opened, old_segment_id));
}

// Forks a child that runs `in_child` and sends back what it returns (a
// trivially copyable report), then exits; waits for the child and stores the
// report in `report`.
template <typename Report, typename F>
void RunChild(F&& in_child, Report& report) {
  static_assert(std::is_trivially_copyable_v<Report>);
  std::array<int, 2> pipe_fds{};
  ASSERT_EQ(::pipe(pipe_fds.data()), 0);
  const pid_t child = ::fork();
  ASSERT_NE(child, -1);
  if (child == 0) {
    ::close(pipe_fds[0]);
    const Report sent = in_child();
    const bool ok = ::write(pipe_fds[1], &sent, sizeof(sent)) ==
                    static_cast<ssize_t>(sizeof(sent));
    ::_exit(ok ? 0 : 1);
  }
  ::close(pipe_fds[1]);
  report = Report{};
  const ssize_t got = ::read(pipe_fds[0], &report, sizeof(report));
  ::close(pipe_fds[0]);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  ASSERT_EQ(got, static_cast<ssize_t>(sizeof(report)));
}

// REQ-OPS-03: an opener that finds a closing segment whose claimant died
// before unlinking it (a child process that recorded itself and exited)
// claims the segment in its place without waiting, unlinks it, and reopens
// the name on a fresh segment.
TEST(RingRegistration, OpenerClaimsAClosingSegmentFromADeadClaimant) {
  constexpr std::size_t kSlots = 4;
  std::uint64_t dead_word = 0;
  ASSERT_NO_FATAL_FAILURE(
      RunChild([] { return talos::OwnProcessWord(); }, dead_word));

  const std::string path = MakeUniquePath("/ring_reclaim_dead");
  auto [old_mapping, old_segment_id] =
      MakeAbandonedClosingSegment(path, kSlots, kLifetimeClosing | dead_word);

  struct HookGuard {
    ~HookGuard() { RegistrationPeer::SetOnReclaimWait(nullptr); }
  } guard;
  static int dead_waits = 0;
  dead_waits = 0;
  RegistrationPeer::SetOnReclaimWait(
      [](std::uint64_t /*segment_id*/, int /*wait_count*/) { ++dead_waits; });

  RTMSQueue reopened = OpenSubscriber(path, kSlots);
  RegistrationPeer::SetOnReclaimWait(nullptr);

  EXPECT_EQ(dead_waits, 0) << "a dead claimant must not be waited for";
  const auto* old_header = static_cast<const RTMSHeader*>(old_mapping.ptr());
  EXPECT_EQ(old_header->lifetime.load(std::memory_order_acquire),
            kLifetimeClosing | talos::OwnProcessWord())
      << "the opener claims the segment in the dead claimant's place";
  EXPECT_NE(RegistrationPeer::Header(reopened)->segment_id, old_segment_id);
  EXPECT_EQ(RegistrationPeer::Header(reopened)->lifetime.load(
                std::memory_order_acquire) &
                kLifetimeCountMask,
            1U);
  EXPECT_EQ(reopened.writer_sequence(), 0U);
}

// What the child of ClaimantWhoseUnlinkFailedGivesTheClaimUp saw.
struct GiveUpReport {
  int failed_step{0};  // 0 when every step ran
  std::array<char, 200> error{};
  std::uint64_t old_segment_id{0};
  std::uint64_t lifetime_after_close{0};
  std::uint64_t reopened_segment_id{0};
  std::uint64_t reopened_count{0};
};

// REQ-OPS-03: the last queue of a segment closes, marking it closing and
// claiming it, but cannot check the name before unlinking (its process is
// out of file descriptors, so shm_open fails with EMFILE). It gives the claim
// up, leaving the segment closing with no claimant, so the next open of the
// name, once descriptors are available again, claims and unlinks it at once
// rather than wait for the still-live process and fail. Runs in a child, whose
// descriptor limit it lowers. (An open under the lowered limit fails in
// SharedMemoryPtr's own shm_open before it reaches the closing segment, so
// this does not reach an opener's own failed unlink.)
TEST(RingRegistration, ClaimantWhoseUnlinkFailedGivesTheClaimUp) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_unlink_failed");
  ::shm_unlink(ShmObjectName(path).c_str());

  GiveUpReport report{};
  ASSERT_NO_FATAL_FAILURE(RunChild(
      [&path] {
        GiveUpReport seen{};
        int step = 1;
        try {
          // Computed now: the process word is read from /proc, which needs a
          // descriptor.
          (void)talos::OwnProcessWord();
          std::optional<RTMSQueue> queue;
          queue.emplace(OpenSubscriber(path, kSlots));
          seen.old_segment_id = RegistrationPeer::Header(*queue)->segment_id;
          SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
          const auto* header = static_cast<const RTMSHeader*>(mapping.ptr());

          step = 2;  // every descriptor below the limit in use
          rlimit original{};
          if (::getrlimit(RLIMIT_NOFILE, &original) != 0) {
            throw std::runtime_error("getrlimit failed");
          }
          const int lowest_free = ::open("/dev/null", O_RDONLY);
          if (lowest_free < 0) throw std::runtime_error("open failed");
          ::close(lowest_free);
          rlimit lowered = original;
          lowered.rlim_cur = static_cast<rlim_t>(lowest_free);
          if (::setrlimit(RLIMIT_NOFILE, &lowered) != 0) {
            throw std::runtime_error("setrlimit failed");
          }
          const int refused = ::open("/dev/null", O_RDONLY);
          if (refused != -1 || errno != EMFILE) {
            throw std::runtime_error("the lowered limit did not refuse");
          }

          step = 3;  // the close whose unlink cannot check the name
          queue.reset();
          seen.lifetime_after_close =
              header->lifetime.load(std::memory_order_acquire);

          step = 4;  // the name reopened with descriptors available
          if (::setrlimit(RLIMIT_NOFILE, &original) != 0) {
            throw std::runtime_error("restoring the limit failed");
          }
          RTMSQueue reopened = OpenSubscriber(path, kSlots);
          seen.reopened_segment_id =
              RegistrationPeer::Header(reopened)->segment_id;
          seen.reopened_count =
              RegistrationPeer::Header(reopened)->lifetime.load(
                  std::memory_order_acquire) &
              kLifetimeCountMask;
        } catch (const std::exception& e) {
          seen.failed_step = step;
          std::strncpy(seen.error.data(), e.what(), seen.error.size() - 1);
        }
        return seen;
      },
      report));

  ASSERT_EQ(report.failed_step, 0)
      << "the child failed at step " << report.failed_step << ": "
      << report.error.data();
  EXPECT_EQ(report.lifetime_after_close, kLifetimeClosing)
      << "the close whose unlink failed must give its claim up";
  EXPECT_NE(report.reopened_segment_id, report.old_segment_id);
  EXPECT_EQ(report.reopened_count, 1U);
}

RTMSQueue OpenSessionPublisher(const std::string& path, std::size_t slots) {
  return RTMSQueue{
      path,
      sizeof(DropNewestPayload),
      alignof(DropNewestPayload),
      kDropNewestSchema,
      slots,
      RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                  .read_mode = ReadMode::SEQUENCE,
                  .publisher = true,
                  .session_owner = true},
  };
}

// The name holds `session`'s segment: a queue opening it now attaches to that
// segment, session-owned, and reads what `session` then publishes.
void ExpectNameHoldsSessionSegment(const std::string& path, std::size_t slots,
                                   RTMSQueue& session) {
  const std::uint64_t session_id =
      RegistrationPeer::Header(session)->segment_id;
  RTMSQueue late = OpenSubscriber(path, slots);
  const RTMSHeader* late_header = RegistrationPeer::Header(late);
  EXPECT_EQ(late_header->segment_id, session_id)
      << "a queue opened after the session is on another segment";
  EXPECT_NE(late_header->lifetime.load(std::memory_order_acquire) &
                kLifetimeSessionOwned,
            0U)
      << "the name holds a standalone segment";
  const std::optional<std::size_t> reader = late.register_reader();
  ASSERT_TRUE(reader.has_value());
  ASSERT_NO_FATAL_FAILURE(WriteSequences(session, 0, 1));
  DropNewestPayload copy{};
  MessageInfo info{};
  EXPECT_EQ(
      late.read_next(*reader, std::as_writable_bytes(std::span{copy}), info),
      ReadResult::OK)
      << "the session's publication did not reach a queue opened after it";
  EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);
}

// The session owner's waits for the held claimant before it is released:
// past the first, so a session owner that superseded a live claimant after
// one wait would do so while the claimant is still held.
constexpr int kSessionWaitsBeforeRelease = 2;

void ReleaseAfterSessionWaits(std::uint64_t /*segment_id*/, int wait_count) {
  const std::lock_guard lock{g_hold->mutex};
  g_hold->max_wait = std::max(g_hold->max_wait, wait_count);
  if (wait_count >= kSessionWaitsBeforeRelease) {
    g_hold->released = true;
    g_hold->changed.notify_all();
  }
}

// REQ-OPS-03: the only queue of a standalone segment closes, claims it and is
// descheduled between checking that the name still holds it and unlinking it
// (held in the hook) when a launcher session opens the name. The session
// owner waits for that live claimant rather than replace the segment under
// it, so the claimant's unlink cannot remove the session's segment: a queue
// opened afterwards is on the session's segment and receives its
// publication. The claimant is released once the session owner has waited
// for it kSessionWaitsBeforeRelease times, or once its open returned; the
// wait is unbounded here, so only an event ends it.
TEST(RingRegistration, SessionOwnerWaitsForALiveClaimantHeldBeforeItsUnlink) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_held");
  ::shm_unlink(ShmObjectName(path).c_str());

  UnlinkHold hold;
  HoldGuard guard{hold};
  const WaitAttemptsGuard unbounded{std::numeric_limits<int>::max()};
  RegistrationPeer::SetOnReclaimWait(ReleaseAfterSessionWaits);
  std::optional<RTMSQueue> only;
  only.emplace(OpenSubscriber(path, kSlots));
  std::thread closer{[&] { only.reset(); }};
  {
    std::unique_lock lock{hold.mutex};
    hold.changed.wait(lock, [&] { return hold.entered; });
  }

  std::optional<RTMSQueue> session;
  std::string error;
  try {
    session.emplace(OpenSessionPublisher(path, kSlots));
  } catch (const std::exception& e) {
    error = e.what();
  }
  OpenerReturned(1);
  closer.join();
  const int max_wait = hold.max_wait;
  HoldGuard::Clear();

  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  SCOPED_TRACE(
      std::format("session owner's waits for the held claimant: {}", max_wait));
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// What the holder process of ClaimedSegmentHolderClosesWithoutUnlinking sends
// its parent: that it attached, that its close is about to unlink (held
// there until the parent releases it), or that its close returned.
struct HolderMessage {
  enum Kind : int { kAttached = 1, kUnlinking = 2, kClosed = 3 };
  int kind{0};
  int failed{0};  // 1 when an exception ended the holder early
  std::uint64_t segment_id{0};
  std::uint64_t lifetime_after_close{0};
  std::array<char, 160> error{};
};

// What the parent sends the holder process, one byte each.
constexpr char kHolderClose = 'c';
constexpr char kHolderRelease = 'r';
constexpr char kHolderFinish = 'f';

// The two pipes between the parent and the holder process.
struct HolderLink {
  int to_holder{-1};    // the parent writes
  int from_holder{-1};  // the parent reads
  int holder_reads{-1};
  int holder_writes{-1};
  bool in_holder{false};  // set in the holder process after fork
  bool session_claimed{false};
  // A read from the holder failed (it died or closed its end): the parent
  // writes nothing more, so a dead holder cannot raise SIGPIPE in it.
  bool broken{false};
  HolderMessage first_after_close{};
};
HolderLink* g_link = nullptr;

bool WriteFull(int fd, const void* data, std::size_t size) {
  const auto* bytes = static_cast<const char*>(data);
  while (size > 0) {
    const ssize_t wrote = ::write(fd, bytes, size);
    if (wrote < 0 && errno == EINTR) continue;
    if (wrote <= 0) return false;
    bytes += wrote;
    size -= static_cast<std::size_t>(wrote);
  }
  return true;
}

bool ReadFull(int fd, void* data, std::size_t size) {
  auto* bytes = static_cast<char*>(data);
  while (size > 0) {
    const ssize_t got = ::read(fd, bytes, size);
    if (got < 0 && errno == EINTR) continue;
    if (got <= 0) return false;
    bytes += got;
    size -= static_cast<std::size_t>(got);
  }
  return true;
}

// The parent's side of the link: one command byte to the holder, one
// message from it. Both fail, without touching the pipe, once the link broke.
bool SendToHolder(char command) {
  if (g_link->broken) return false;
  if (!WriteFull(g_link->to_holder, &command, 1)) g_link->broken = true;
  return !g_link->broken;
}

bool ReceiveFromHolder(HolderMessage& message) {
  if (g_link->broken) return false;
  if (!ReadFull(g_link->from_holder, &message, sizeof(message))) {
    g_link->broken = true;
  }
  return !g_link->broken;
}

// The parent tells the holder process to close and reads what its close did
// first: returned (kClosed), or reached its unlink (kUnlinking, held there).
HolderMessage CloseHolder() {
  HolderMessage message{};
  if (!SendToHolder(kHolderClose) || !ReceiveFromHolder(message)) {
    message.failed = 1;
  }
  return message;
}

// Closes `fd` if it is open and marks it closed.
void CloseFd(int& fd) {
  if (fd >= 0) ::close(fd);
  fd = -1;
}

// on_session_claimed_, in the parent: the holder closes between the session
// owner's claim and its unlink.
void CloseHolderAtClaim(std::uint64_t /*segment_id*/) {
  if (g_link->in_holder || g_link->session_claimed) return;
  g_link->session_claimed = true;
  g_link->first_after_close = CloseHolder();
}

// on_unlink_verified_: in the holder process, holds the holder's own unlink,
// should its close make one, until the parent releases it; passes the
// parent's.
void HoldHolderUnlink(std::uint64_t /*segment_id*/) {
  if (!g_link->in_holder) return;
  HolderMessage message{};
  message.kind = HolderMessage::kUnlinking;
  char release = 0;
  if (!WriteFull(g_link->holder_writes, &message, sizeof(message)) ||
      !ReadFull(g_link->holder_reads, &release, 1)) {
    ::_exit(2);
  }
}

// The holder process: attaches to `path` (creating it, count 1), reports,
// closes when told, and reports the old segment's lifetime word as it saw it
// after its close.
[[noreturn]] void RunHolder(const std::string& path, std::size_t slots) {
  g_link->in_holder = true;
  ::close(g_link->to_holder);
  ::close(g_link->from_holder);
  HolderMessage message{};
  try {
    std::optional<RTMSQueue> holder;
    holder.emplace(OpenSubscriber(path, slots));
    SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
    const auto* header = static_cast<const RTMSHeader*>(mapping.ptr());
    message.kind = HolderMessage::kAttached;
    message.segment_id = header->segment_id;
    char command = 0;
    if (!WriteFull(g_link->holder_writes, &message, sizeof(message)) ||
        !ReadFull(g_link->holder_reads, &command, 1) ||
        command != kHolderClose) {
      ::_exit(2);
    }
    holder.reset();
    message.kind = HolderMessage::kClosed;
    message.lifetime_after_close =
        header->lifetime.load(std::memory_order_acquire);
  } catch (const std::exception& e) {
    message.kind = HolderMessage::kClosed;
    message.failed = 1;
    std::strncpy(message.error.data(), e.what(), message.error.size() - 1);
  }
  char finish = 0;
  const bool ok = WriteFull(g_link->holder_writes, &message, sizeof(message)) &&
                  ReadFull(g_link->holder_reads, &finish, 1) &&
                  finish == kHolderFinish;
  ::_exit(ok ? 0 : 1);
}

// REQ-OPS-03: a launcher session opens a name whose standalone segment is
// still attached by a queue of another process (a node: count 1). The
// session owner takes the segment's unlink from it (marks it closing with
// itself as claimant), and that queue, closing between the claim and the
// session owner's unlink (in the hook), recognises the other process's claim:
// it leaves the claim as it is and unlinks nothing, even with its unlink
// held until the session's segment exists. The name ends on the session's
// segment, and the old segment's word, as the holder saw it after its close,
// names the session owner's process.
TEST(RingRegistration, ClaimedSegmentHolderClosesWithoutUnlinking) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_count");
  ::shm_unlink(ShmObjectName(path).c_str());

  std::array<int, 2> to_holder{-1, -1};
  std::array<int, 2> from_holder{-1, -1};
  struct PipeGuard {
    PipeGuard(std::array<int, 2>& first_in, std::array<int, 2>& second_in)
        : first{first_in}, second{second_in} {}
    std::array<int, 2>& first;
    std::array<int, 2>& second;
    PipeGuard(const PipeGuard&) = delete;
    PipeGuard& operator=(const PipeGuard&) = delete;
    ~PipeGuard() {
      for (int& fd : first) CloseFd(fd);
      for (int& fd : second) CloseFd(fd);
    }
  } pipes{to_holder, from_holder};
  ASSERT_EQ(::pipe(to_holder.data()), 0);
  ASSERT_EQ(::pipe(from_holder.data()), 0);
  HolderLink link{.to_holder = to_holder[1],
                  .from_holder = from_holder[0],
                  .holder_reads = to_holder[0],
                  .holder_writes = from_holder[1]};
  g_link = &link;
  struct LinkGuard {
    ~LinkGuard() {
      RegistrationPeer::SetOnSessionClaimed(nullptr);
      RegistrationPeer::SetOnUnlinkVerified(nullptr);
      g_link = nullptr;
    }
  } link_guard;
  RegistrationPeer::SetOnSessionClaimed(CloseHolderAtClaim);
  RegistrationPeer::SetOnUnlinkVerified(HoldHolderUnlink);
  const pid_t child = ::fork();
  ASSERT_NE(child, -1);
  if (child == 0) RunHolder(path, kSlots);
  CloseFd(to_holder[0]);
  CloseFd(from_holder[1]);

  HolderMessage attached{};
  const bool heard = ReceiveFromHolder(attached);
  std::optional<RTMSQueue> session;
  std::string error;
  if (heard && attached.kind == HolderMessage::kAttached) {
    try {
      session.emplace(OpenSessionPublisher(path, kSlots));
    } catch (const std::exception& e) {
      error = e.what();
    }
  }
  RegistrationPeer::SetOnSessionClaimed(nullptr);
  RegistrationPeer::SetOnUnlinkVerified(nullptr);
  HolderMessage closed{};
  bool held_unlink = false;
  bool finished = false;
  if (heard && attached.kind == HolderMessage::kAttached) {
    // A session owner that never claimed still lets the holder close.
    closed = link.session_claimed ? link.first_after_close : CloseHolder();
    held_unlink = closed.kind == HolderMessage::kUnlinking;
    if (held_unlink &&
        (!SendToHolder(kHolderRelease) || !ReceiveFromHolder(closed))) {
      closed.failed = 1;
    }
    finished = SendToHolder(kHolderFinish);
  }
  CloseFd(to_holder[1]);
  CloseFd(from_holder[0]);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);

  ASSERT_TRUE(heard && attached.kind == HolderMessage::kAttached &&
              attached.failed == 0)
      << "the holder did not attach: " << attached.error.data();
  ASSERT_TRUE(finished && WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << "the holder process did not finish";
  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  EXPECT_TRUE(link.session_claimed)
      << "the session owner never claimed the segment";
  EXPECT_FALSE(held_unlink) << "the holder's close unlinked the name";
  EXPECT_EQ(closed.failed, 0) << closed.error.data();
  EXPECT_EQ(closed.lifetime_after_close,
            kLifetimeClosing | talos::OwnProcessWord())
      << "the holder's close changed the session owner's claim";
  EXPECT_NE(RegistrationPeer::Header(*session)->segment_id,
            attached.segment_id);
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// REQ-OPS-03: a closing segment whose claimant died before unlinking it
// neither delays nor refuses a launch: the session owner does not wait for
// the dead claimant, its open succeeds, and the name holds its segment. With
// the claimant wait bound lowered, a session owner that waited for a dead
// claimant would fail here at once rather than after a second.
TEST(RingRegistration, SessionOwnerClaimsAClosingSegmentFromADeadClaimant) {
  constexpr std::size_t kSlots = 4;
  std::uint64_t dead_word = 0;
  ASSERT_NO_FATAL_FAILURE(
      RunChild([] { return talos::OwnProcessWord(); }, dead_word));

  const std::string path = MakeUniquePath("/ring_session_dead");
  auto [old_mapping, old_segment_id] =
      MakeAbandonedClosingSegment(path, kSlots, kLifetimeClosing | dead_word);

  const WaitAttemptsGuard bounded{kHeldWaitAttempts};
  struct HookGuard {
    ~HookGuard() { RegistrationPeer::SetOnReclaimWait(nullptr); }
  } guard;
  static int dead_waits = 0;
  dead_waits = 0;
  RegistrationPeer::SetOnReclaimWait(
      [](std::uint64_t /*segment_id*/, int /*wait_count*/) { ++dead_waits; });

  std::optional<RTMSQueue> session;
  std::string error;
  try {
    session.emplace(OpenSessionPublisher(path, kSlots));
  } catch (const std::runtime_error& e) {
    error = e.what();
  }
  RegistrationPeer::SetOnReclaimWait(nullptr);

  EXPECT_EQ(dead_waits, 0) << "a dead claimant must not be waited for";
  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  EXPECT_NE(RegistrationPeer::Header(*session)->segment_id, old_segment_id);
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// What a test's on_session_claimed_ recreates the name from: the claimed
// segment's header, the path, and the recreated segment's id (0 until then).
const RTMSHeader* g_recreated_from = nullptr;
const std::string* g_recreated_path = nullptr;
std::uint64_t g_recreated_id = 0;

// on_session_claimed_: the first time, the segment the session owner has just
// claimed leaves the name (its claimant's unlink) and a process that takes no
// creation lock (another build) creates another there, a standalone segment
// of the same layout with one queue attached, before the session owner's
// unlink. Its mapping is left in place, as that process's would be.
void RecreateAtClaim(std::uint64_t /*segment_id*/) {
  if (g_recreated_id != 0) return;
  const std::string name = ShmObjectName(*g_recreated_path);
  ::shm_unlink(name.c_str());
  const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  if (fd == -1) return;
  const auto bytes = static_cast<std::size_t>(g_recreated_from->total_bytes);
  void* mapped = MAP_FAILED;
  if (::ftruncate(fd, static_cast<off_t>(bytes)) == 0) {
    mapped = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  }
  ::close(fd);
  if (mapped == MAP_FAILED) return;
  auto* header = static_cast<RTMSHeader*>(mapped);
  header->version = g_recreated_from->version;
  header->segment_id = g_recreated_from->segment_id ^ 0x5a5a5a5aULL;
  header->total_bytes = g_recreated_from->total_bytes;
  header->slots = g_recreated_from->slots;
  header->message_bytes = g_recreated_from->message_bytes;
  header->message_alignment = g_recreated_from->message_alignment;
  header->data_offset = g_recreated_from->data_offset;
  header->slot_stride = g_recreated_from->slot_stride;
  header->schema_hash = g_recreated_from->schema_hash;
  std::memcpy(header->schema_name, g_recreated_from->schema_name,
              sizeof(header->schema_name));
  header->lifetime.store(1, std::memory_order_relaxed);
  header->magic.store(kRtmsMagic, std::memory_order_release);
  g_recreated_id = header->segment_id;
}

// REQ-OPS-03: a launcher session claims a closing segment whose claimant died,
// but meanwhile the name came to hold another segment (the dead claimant had
// unlinked the claimed one, and a process that takes no creation lock created
// a new one), so the session owner's unlink of the claimed segment unlinks
// nothing. It looks at the name again and replaces the new segment too: its
// open succeeds and the name holds the session's segment. (A creator that
// takes the lock cannot create there while the session holds it.)
TEST(RingRegistration, SessionOwnerReplacesASegmentCreatedDuringItsClaim) {
  constexpr std::size_t kSlots = 4;
  std::uint64_t dead_word = 0;
  ASSERT_NO_FATAL_FAILURE(
      RunChild([] { return talos::OwnProcessWord(); }, dead_word));

  const std::string path = MakeUniquePath("/ring_recreated");
  auto [old_mapping, old_segment_id] =
      MakeAbandonedClosingSegment(path, kSlots, kLifetimeClosing | dead_word);

  g_recreated_from = static_cast<const RTMSHeader*>(old_mapping.ptr());
  g_recreated_path = &path;
  g_recreated_id = 0;
  struct HookGuard {
    ~HookGuard() {
      RegistrationPeer::SetOnSessionClaimed(nullptr);
      g_recreated_from = nullptr;
      g_recreated_path = nullptr;
    }
  } guard;
  RegistrationPeer::SetOnSessionClaimed(RecreateAtClaim);

  std::optional<RTMSQueue> session;
  std::string error;
  try {
    session.emplace(OpenSessionPublisher(path, kSlots));
  } catch (const std::runtime_error& e) {
    error = e.what();
  }
  RegistrationPeer::SetOnSessionClaimed(nullptr);

  ASSERT_NE(g_recreated_id, 0U) << "the name was never recreated";
  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  EXPECT_NE(RegistrationPeer::Header(*session)->segment_id, old_segment_id);
  EXPECT_NE(g_recreated_id, RegistrationPeer::Header(*session)->segment_id);
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// The segment the name holds now, read without attaching to it.
struct NamedSegment {
  std::uint64_t segment_id{0};
  std::uint64_t lifetime{0};
};

std::optional<NamedSegment> SegmentAtName(const std::string& path) {
  const int fd = ::shm_open(ShmObjectName(path).c_str(), O_RDONLY, 0);
  if (fd == -1) return std::nullopt;
  void* mapped =
      ::mmap(nullptr, sizeof(RTMSHeader), PROT_READ, MAP_SHARED, fd, 0);
  ::close(fd);
  if (mapped == MAP_FAILED) return std::nullopt;
  const auto* header = static_cast<const RTMSHeader*>(mapped);
  const NamedSegment seen{header->segment_id,
                          header->lifetime.load(std::memory_order_acquire)};
  ::munmap(mapped, sizeof(RTMSHeader));
  return seen;
}

// What an open made while a live claimant was held before its unlink.
struct HeldClaimantOutcome {
  std::string error;  // what the open threw; empty when it returned
  std::optional<RTMSQueue> opened;
  std::uint64_t claimant_segment_id{0};
  // What the name held once the open had returned or thrown, while the
  // claimant was still held.
  std::optional<NamedSegment> named;
  int waits{0};  // the most waits for the held claimant on_reclaim_wait_ saw
};

// Releases a held claimant and joins its thread however the scope ends.
struct ReleaseAndJoin {
  ReleaseAndJoin(UnlinkHold& hold_in, std::thread& closer_in)
      : hold{hold_in}, closer{closer_in} {}
  ReleaseAndJoin(const ReleaseAndJoin&) = delete;
  ReleaseAndJoin& operator=(const ReleaseAndJoin&) = delete;
  ~ReleaseAndJoin() {
    {
      const std::lock_guard lock{hold.mutex};
      hold.released = true;
      hold.changed.notify_all();
    }
    if (closer.joinable()) closer.join();
  }
  UnlinkHold& hold;
  std::thread& closer;
};

// The only queue of a standalone segment on `path` closes and is held between
// its check of the name and its unlink while `open` runs, with the claimant
// wait bound at kHeldWaitAttempts; the close then finishes.
template <typename Open>
HeldClaimantOutcome OpenPastAHeldClaimant(const std::string& path,
                                          std::size_t slots, Open open) {
  ::shm_unlink(ShmObjectName(path).c_str());
  HeldClaimantOutcome outcome;
  UnlinkHold hold;
  HoldGuard guard{hold};
  const WaitAttemptsGuard attempts{kHeldWaitAttempts};
  std::optional<RTMSQueue> only;
  only.emplace(OpenSubscriber(path, slots));
  outcome.claimant_segment_id = RegistrationPeer::Header(*only)->segment_id;
  std::thread closer{[&] { only.reset(); }};
  const ReleaseAndJoin finish{hold, closer};
  {
    std::unique_lock lock{hold.mutex};
    hold.changed.wait(lock, [&] { return hold.entered; });
  }
  try {
    outcome.opened.emplace(open());
  } catch (const std::runtime_error& e) {
    outcome.error = e.what();
  }
  outcome.named = SegmentAtName(path);
  const std::lock_guard lock{hold.mutex};
  outcome.waits = hold.max_wait;
  return outcome;
}

// REQ-OPS-03: a launcher session opens a name whose standalone segment's live
// claimant is held before its unlink for longer than the session owner waits.
// The session owner refuses, naming the topic and the claimant's pid, and
// neither claims nor unlinks the segment: the name still holds it, closing
// with the same claimant.
TEST(RingRegistration, SessionOwnerRefusesALiveClaimantThatOutlastsTheWait) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_bound");
  const HeldClaimantOutcome outcome = OpenPastAHeldClaimant(
      path, kSlots, [&] { return OpenSessionPublisher(path, kSlots); });

  SCOPED_TRACE(std::format("session owner's waits for the held claimant: {}",
                           outcome.waits));
  EXPECT_FALSE(outcome.error.empty()) << "the session owner's open returned";
  EXPECT_NE(outcome.error.find(path), std::string::npos) << outcome.error;
  EXPECT_NE(outcome.error.find("pid " + std::to_string(::getpid())),
            std::string::npos)
      << outcome.error;
  ASSERT_TRUE(outcome.named.has_value()) << "the name was unlinked";
  EXPECT_EQ(outcome.named->segment_id, outcome.claimant_segment_id)
      << "the name holds another segment";
  EXPECT_EQ(outcome.named->lifetime, kLifetimeClosing | talos::OwnProcessWord())
      << "the session owner changed the claim";
}

// REQ-OPS-03: a queue opens a name whose standalone segment's live claimant
// is held before its unlink for longer than an opener waits. The open gives
// up with the "stayed closing" error naming the topic, and neither claims nor
// unlinks the segment: the name still holds it, closing with the same
// claimant.
TEST(RingRegistration, OpenerRefusesALiveClaimantThatOutlastsTheWait) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_opener_bound");
  const HeldClaimantOutcome outcome = OpenPastAHeldClaimant(
      path, kSlots, [&] { return OpenSubscriber(path, kSlots); });

  SCOPED_TRACE(
      std::format("opener's waits for the held claimant: {}", outcome.waits));
  EXPECT_FALSE(outcome.error.empty()) << "the open returned";
  EXPECT_NE(outcome.error.find(path), std::string::npos) << outcome.error;
  ASSERT_TRUE(outcome.named.has_value()) << "the name was unlinked";
  EXPECT_EQ(outcome.named->segment_id, outcome.claimant_segment_id)
      << "the name holds another segment";
  EXPECT_EQ(outcome.named->lifetime, kLifetimeClosing | talos::OwnProcessWord())
      << "the opener changed the claim";
}

std::atomic<int> g_sigusr1_count{0};
static_assert(std::atomic<int>::is_always_lock_free);

void CountSigUsr1(int /*signum*/) {
  g_sigusr1_count.fetch_add(1, std::memory_order_relaxed);
}

// REQ-OPS-03: interrupting signals (EINTR) delivered while a session owner
// inspects and waits on a live claimant must not cause HeaderView to fail and
// blindly unlink the segment, nor collapse the retry wait.
TEST(RingRegistration, SessionOwnerWaitsForLiveClaimantUnderSignalDelivery) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_sig");

  struct SigUsr1Guard {
    SigUsr1Guard() {
      struct sigaction action {};
      action.sa_handler = CountSigUsr1;
      sigemptyset(&action.sa_mask);
      // Explicitly omit SA_RESTART so syscalls and nanosleep observe EINTR.
      action.sa_flags = 0;
      installed = ::sigaction(SIGUSR1, &action, &previous) == 0;
    }
    ~SigUsr1Guard() {
      if (installed) ::sigaction(SIGUSR1, &previous, nullptr);
    }
    SigUsr1Guard(const SigUsr1Guard&) = delete;
    SigUsr1Guard& operator=(const SigUsr1Guard&) = delete;
    struct sigaction previous {};
    bool installed{false};
  } sig_guard;
  ASSERT_TRUE(sig_guard.installed);
  g_sigusr1_count.store(0, std::memory_order_release);

  const HeldClaimantOutcome outcome = OpenPastAHeldClaimant(path, kSlots, [&] {
    const pthread_t target = ::pthread_self();
    std::atomic<bool> stop{false};
    std::thread signaler{[&] {
      while (!stop.load(std::memory_order_acquire)) {
        ::pthread_kill(target, SIGUSR1);
        std::this_thread::yield();
      }
    }};
    struct StopAndJoin {
      StopAndJoin(std::atomic<bool>& stop_in, std::thread& thread_in)
          : stop{stop_in}, thread{thread_in} {}
      std::atomic<bool>& stop;
      std::thread& thread;
      StopAndJoin(const StopAndJoin&) = delete;
      StopAndJoin& operator=(const StopAndJoin&) = delete;
      ~StopAndJoin() {
        stop.store(true, std::memory_order_release);
        if (thread.joinable()) thread.join();
      }
    } join_guard{stop, signaler};
    // Ensure the signaler thread is scheduled and actively delivering SIGUSR1
    // before entering OpenSessionPublisher so a fast claimant wait never races
    // ahead of thread startup.
    while (g_sigusr1_count.load(std::memory_order_acquire) == 0) {
      std::this_thread::yield();
    }
    return OpenSessionPublisher(path, kSlots);
  });

  EXPECT_GT(g_sigusr1_count.load(std::memory_order_acquire), 0)
      << "no SIGUSR1 was delivered during the claimant wait";
  EXPECT_FALSE(outcome.error.empty()) << "the session owner's open returned";
  EXPECT_NE(outcome.error.find(path), std::string::npos) << outcome.error;
  EXPECT_NE(outcome.error.find("pid " + std::to_string(::getpid())),
            std::string::npos)
      << outcome.error;
  ASSERT_TRUE(outcome.named.has_value())
      << "EINTR caused session owner to unlink the live claimant's segment";
  EXPECT_EQ(outcome.named->segment_id, outcome.claimant_segment_id)
      << "the name holds another segment";
  EXPECT_EQ(outcome.named->lifetime, kLifetimeClosing | talos::OwnProcessWord())
      << "the session owner changed the claim";
  EXPECT_EQ(outcome.waits, kHeldWaitAttempts);
}

// Holds the first open() that creates a segment in on_segment_created_
// (after its create, before it initializes the header) until released, then
// lets it throw there (`fail`: a creator that fails after creating the name)
// or go on; records whether any open waited for a name's creation lock.
// With `hand_off`, the first such wait releases the creation and returns
// only once the creator's open has ended (`creator_done`), so the waiter's
// next attempt finds the lock free however long the creator took: the order
// is forced, never raced against the wait's bound.
struct CreationHold {
  std::mutex mutex;
  std::condition_variable changed;
  std::atomic<bool> taken{false};
  bool entered{false};
  bool released{false};
  bool lock_waited{false};
  bool fail{false};
  bool hand_off{false};
  bool creator_done{false};
};
CreationHold* g_creation = nullptr;

constexpr std::string_view kInjectedCreatorFailure =
    "injected: the creator failed after creating the name";

void HoldFirstCreation() {
  if (g_creation->taken.exchange(true)) return;
  std::unique_lock lock{g_creation->mutex};
  g_creation->entered = true;
  g_creation->changed.notify_all();
  g_creation->changed.wait(lock, [] { return g_creation->released; });
  if (g_creation->fail) {
    throw std::runtime_error(std::string{kInjectedCreatorFailure});
  }
}

void NoteNameLockWait() {
  std::unique_lock lock{g_creation->mutex};
  g_creation->lock_waited = true;
  if (g_creation->hand_off) g_creation->released = true;
  g_creation->changed.notify_all();
  if (g_creation->hand_off) {
    g_creation->changed.wait(lock, [] { return g_creation->creator_done; });
  }
}

struct CreationHoldGuard {
  explicit CreationHoldGuard(CreationHold& hold) {
    g_creation = &hold;
    RegistrationPeer::SetOnSegmentCreated(HoldFirstCreation);
    RegistrationPeer::SetOnNameLockWait(NoteNameLockWait);
  }
  ~CreationHoldGuard() { Clear(); }
  CreationHoldGuard(const CreationHoldGuard&) = delete;
  CreationHoldGuard& operator=(const CreationHoldGuard&) = delete;
  static void Clear() {
    RegistrationPeer::SetOnSegmentCreated(nullptr);
    RegistrationPeer::SetOnNameLockWait(nullptr);
    g_creation = nullptr;
  }
};

// Releases a held creation and joins its thread however the scope ends.
struct ReleaseCreationAndJoin {
  ReleaseCreationAndJoin(CreationHold& hold_in, std::thread& creator_in)
      : hold{hold_in}, creator{creator_in} {}
  ReleaseCreationAndJoin(const ReleaseCreationAndJoin&) = delete;
  ReleaseCreationAndJoin& operator=(const ReleaseCreationAndJoin&) = delete;
  ~ReleaseCreationAndJoin() {
    {
      const std::lock_guard lock{hold.mutex};
      hold.released = true;
      hold.changed.notify_all();
    }
    if (creator.joinable()) creator.join();
  }
  CreationHold& hold;
  std::thread& creator;
};

// REQ-OPS-03: a standalone queue creates a name and fails before it
// publishes the segment (held, then thrown from on_segment_created_) while a
// launcher session opens the name. Its unlink of the object it created must
// not remove the session's segment: the creator holds the name's creation
// lock from its create to its unlink, so the session creates only after it.
// The creator fails once the session owner has returned or has waited for
// that lock (whose wait then lasts until the creator's open has ended), and
// a queue opened afterwards is on the session's segment.
TEST(RingRegistration, FailedCreatorLeavesTheSessionsSegment) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_failed_create");
  ::shm_unlink(ShmObjectName(path).c_str());

  CreationHold hold;
  hold.fail = true;
  hold.hand_off = true;
  CreationHoldGuard guard{hold};
  std::string creator_error;
  std::thread creator{[&] {
    try {
      (void)OpenSubscriber(path, kSlots);
    } catch (const std::exception& e) {
      creator_error = e.what();
    }
    const std::lock_guard lock{hold.mutex};
    hold.creator_done = true;
    hold.changed.notify_all();
  }};
  std::optional<RTMSQueue> session;
  std::string error;
  {
    const ReleaseCreationAndJoin finish{hold, creator};
    {
      std::unique_lock lock{hold.mutex};
      hold.changed.wait(lock, [&] { return hold.entered; });
    }
    bool session_returned = false;
    std::thread owner{[&] {
      try {
        session.emplace(OpenSessionPublisher(path, kSlots));
      } catch (const std::exception& e) {
        error = e.what();
      }
      const std::lock_guard lock{hold.mutex};
      session_returned = true;
      hold.changed.notify_all();
    }};
    {
      std::unique_lock lock{hold.mutex};
      hold.changed.wait(lock,
                        [&] { return hold.lock_waited || session_returned; });
      hold.released = true;
      hold.changed.notify_all();
    }
    owner.join();
  }
  CreationHoldGuard::Clear();

  EXPECT_NE(creator_error.find(kInjectedCreatorFailure), std::string::npos)
      << "the creator did not fail as injected: " << creator_error;
  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// Unlinks a shared-memory name when a test scope ends, however it ends.
struct UnlinkNameAtExit {
  std::string name;
  ~UnlinkNameAtExit() { ::shm_unlink(name.c_str()); }
};

// What on_outright_unlink_ saw: how many outright unlinks open() made, and
// how many of them while the name's creation lock was held.
std::atomic<int> g_outright_unlinks{0};
std::atomic<int> g_outright_unlinks_under_lock{0};

void NoteOutrightUnlink(const char* name) {
  g_outright_unlinks.fetch_add(1);
  const int fd =
      talos::memory::OpenLockFile(talos::memory::LockFilePath(name), O_RDONLY);
  if (fd < 0) return;
  // An open file description of its own: refused while any holder, this
  // process's included, has the lock.
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0 && errno == EWOULDBLOCK) {
    g_outright_unlinks_under_lock.fetch_add(1);
  }
  ::close(fd);
}

void ThrowAtCreation() {
  throw std::runtime_error(std::string{kInjectedCreatorFailure});
}

// The name on_reclaim_wait_ swaps (once): the live claimant's unlink of the
// segment the session waits for, then an object of no format a creator left
// there, before the session's next look.
const std::string* g_swapped_path = nullptr;

void SwapForUnsizedAtWait(std::uint64_t /*segment_id*/, int /*wait_count*/) {
  if (g_swapped_path == nullptr) return;
  const std::string name = ShmObjectName(*std::exchange(g_swapped_path, {}));
  ::shm_unlink(name.c_str());
  const int unsized = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  if (unsized != -1) ::close(unsized);
}

// REQ-OPS-03: every unlink open() makes without checking which segment the
// name holds is made while the name's creation lock is held, so no creator
// or session owner of this build acts on the name between it and the look
// that justified it: a creator that fails after its create (its own
// object), and a session owner replacing an object of no build's format or
// a previous session's segment.
TEST(RingRegistration, OutrightUnlinksHoldTheNameLock) {
  constexpr std::size_t kSlots = 4;
  struct HookGuard {
    HookGuard() {
      g_outright_unlinks = 0;
      g_outright_unlinks_under_lock = 0;
      RegistrationPeer::SetOnOutrightUnlink(NoteOutrightUnlink);
    }
    ~HookGuard() {
      RegistrationPeer::SetOnOutrightUnlink(nullptr);
      RegistrationPeer::SetOnSegmentCreated(nullptr);
    }
    HookGuard(const HookGuard&) = delete;
    HookGuard& operator=(const HookGuard&) = delete;
  } guard;

  {
    SCOPED_TRACE("a creator that fails after its create");
    const std::string path = MakeUniquePath("/ring_out_fail");
    const std::string name = ShmObjectName(path);
    ::shm_unlink(name.c_str());
    RegistrationPeer::SetOnSegmentCreated(ThrowAtCreation);
    EXPECT_THROW((void)OpenSubscriber(path, kSlots), std::runtime_error);
    RegistrationPeer::SetOnSegmentCreated(nullptr);
    EXPECT_EQ(g_outright_unlinks.load(), 1)
        << "the failed creator's unlink bypassed UnlinkOutright";
    EXPECT_EQ(g_outright_unlinks_under_lock.load(), g_outright_unlinks.load())
        << "the failed creator unlinked its object after releasing the lock";
    const int left = ::shm_open(name.c_str(), O_RDONLY, 0);
    EXPECT_EQ(left, -1) << "the failed creator left its object";
    if (left != -1) ::close(left);
    ::shm_unlink(name.c_str());
  }
  {
    SCOPED_TRACE("a session replacing an object of no build's format");
    g_outright_unlinks = 0;
    g_outright_unlinks_under_lock = 0;
    const std::string path = MakeUniquePath("/ring_out_size");
    const std::string name = ShmObjectName(path);
    const UnlinkNameAtExit unlink_at_exit{name};
    ::shm_unlink(name.c_str());
    const int unsized =
        ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
    ASSERT_NE(unsized, -1) << std::strerror(errno);
    ::close(unsized);
    RTMSQueue session = OpenSessionPublisher(path, kSlots);
    EXPECT_EQ(g_outright_unlinks.load(), 1)
        << "the session's unlink bypassed UnlinkOutright";
    EXPECT_EQ(g_outright_unlinks_under_lock.load(), g_outright_unlinks.load())
        << "the session unlinked the object without the lock";
  }
  {
    SCOPED_TRACE("a session replacing a previous session's segment");
    const std::string path = MakeUniquePath("/ring_out_prev");
    ::shm_unlink(ShmObjectName(path).c_str());
    RTMSQueue previous = OpenSessionPublisher(path, kSlots);
    g_outright_unlinks = 0;
    g_outright_unlinks_under_lock = 0;
    RTMSQueue session = OpenSessionPublisher(path, kSlots);
    EXPECT_EQ(g_outright_unlinks.load(), 1)
        << "the session's unlink bypassed UnlinkOutright";
    EXPECT_EQ(g_outright_unlinks_under_lock.load(), g_outright_unlinks.load())
        << "the session unlinked the previous segment without the lock";
  }
  {
    SCOPED_TRACE("a session that waited for a live claimant");
    const std::string path = MakeUniquePath("/ring_out_wait");
    const UnlinkNameAtExit unlink_at_exit{ShmObjectName(path)};
    auto [claimed_mapping, claimed_segment_id] = MakeAbandonedClosingSegment(
        path, kSlots, kLifetimeClosing | talos::OwnProcessWord());
    g_swapped_path = &path;
    struct WaitHookGuard {
      WaitHookGuard() {
        RegistrationPeer::SetOnReclaimWait(SwapForUnsizedAtWait);
      }
      ~WaitHookGuard() {
        RegistrationPeer::SetOnReclaimWait(nullptr);
        g_swapped_path = nullptr;
      }
      WaitHookGuard(const WaitHookGuard&) = delete;
      WaitHookGuard& operator=(const WaitHookGuard&) = delete;
    } wait_guard;
    g_outright_unlinks = 0;
    g_outright_unlinks_under_lock = 0;
    RTMSQueue session = OpenSessionPublisher(path, kSlots);
    EXPECT_EQ(g_swapped_path, nullptr) << "the session never waited";
    EXPECT_NE(RegistrationPeer::Header(session)->segment_id,
              claimed_segment_id);
    EXPECT_EQ(g_outright_unlinks.load(), 1)
        << "the session's unlink after its wait bypassed UnlinkOutright";
    EXPECT_EQ(g_outright_unlinks_under_lock.load(), g_outright_unlinks.load())
        << "the session unlinked the object it found after its wait without "
           "the lock";
  }
}

// The race SessionOwnerUnlinksOnlyTheObjectItLookedAt forces from the session
// owner's on_outright_unlink_: a standalone queue opened, then closed, on the
// name, held once its close is about to unlink or once its open waits for the
// name's creation lock.
struct ViewedRace {
  const std::string* path{nullptr};
  std::mutex mutex;
  std::condition_variable changed;
  std::atomic<bool> taken{false};
  bool held{false};
  bool released{false};
  std::thread closer;
  std::uint64_t closer_segment_id{0};
  std::string closer_error;
};
ViewedRace* g_race = nullptr;

void NoteCloserHeld() {
  const std::lock_guard lock{g_race->mutex};
  g_race->held = true;
  g_race->changed.notify_all();
}

// The closer waits for the test, once held.
void HoldCloser() {
  std::unique_lock lock{g_race->mutex};
  g_race->held = true;
  g_race->changed.notify_all();
  g_race->changed.wait(lock, [] { return g_race->released; });
}

// on_unlink_verified_: the closer's unlink of its own segment, checked and
// not yet made, waits for the test.
void HoldCloserUnlink(std::uint64_t /*segment_id*/) { HoldCloser(); }

// on_name_lock_wait_: the closer's open, waiting for the lock the session
// holds, waits for the test (until the session owner has returned) before it
// tries again, so it never runs out its ~1 s bound however long the session
// takes.
void HoldCloserAtLock() { HoldCloser(); }

// on_outright_unlink_ (the session owner's thread, first call): the object the
// session looked at leaves the name (its failed creator's unlink), and a
// standalone queue opens the name and closes it, before the session's own
// unlink; returns once that queue is held.
void RaceAtSessionView(const char* /*name*/) {
  if (g_race->taken.exchange(true)) return;
  ::shm_unlink(ShmObjectName(*g_race->path).c_str());
  g_race->closer = std::thread{[] {
    try {
      std::optional<RTMSQueue> queue;
      queue.emplace(OpenSubscriber(*g_race->path, 4));
      g_race->closer_segment_id = RegistrationPeer::Header(*queue)->segment_id;
      queue.reset();
    } catch (const std::exception& e) {
      g_race->closer_error = e.what();
    }
    NoteCloserHeld();
  }};
  std::unique_lock lock{g_race->mutex};
  g_race->changed.wait(lock, [] { return g_race->held; });
}

// REQ-OPS-03: a launcher session opens a name holding an object a creator
// killed before sizing it. Between the session's look at that object and its
// outright unlink of it, the object leaves the name and a standalone queue
// opens the name and closes it. The session must unlink only the object it
// looked at, never the queue's segment, whose closer would then unlink the
// session's: it holds the name's creation lock from its look to its create,
// so the queue cannot create there meanwhile and attaches to the session's
// segment instead. The queue is held at its unlink (or at the lock) until the
// session owner has returned.
TEST(RingRegistration, SessionOwnerUnlinksOnlyTheObjectItLookedAt) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_view");
  const std::string name = ShmObjectName(path);
  ::shm_unlink(name.c_str());
  const int killed_creator =
      ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  ASSERT_NE(killed_creator, -1) << std::strerror(errno);
  ::close(killed_creator);

  ViewedRace race;
  race.path = &path;
  g_race = &race;
  struct HookGuard {
    ~HookGuard() {
      RegistrationPeer::SetOnOutrightUnlink(nullptr);
      RegistrationPeer::SetOnUnlinkVerified(nullptr);
      RegistrationPeer::SetOnNameLockWait(nullptr);
      {
        const std::lock_guard lock{g_race->mutex};
        g_race->released = true;
        g_race->changed.notify_all();
      }
      if (g_race->closer.joinable()) g_race->closer.join();
      g_race = nullptr;
    }
  };
  std::optional<RTMSQueue> session;
  std::string error;
  {
    const HookGuard guard;
    RegistrationPeer::SetOnOutrightUnlink(RaceAtSessionView);
    RegistrationPeer::SetOnUnlinkVerified(HoldCloserUnlink);
    RegistrationPeer::SetOnNameLockWait(HoldCloserAtLock);
    try {
      session.emplace(OpenSessionPublisher(path, kSlots));
    } catch (const std::exception& e) {
      error = e.what();
    }
    RegistrationPeer::SetOnOutrightUnlink(nullptr);
  }

  ASSERT_TRUE(race.taken.load()) << "the session never looked at the object";
  ASSERT_TRUE(error.empty()) << "the session owner's open: " << error;
  ASSERT_TRUE(session.has_value());
  ASSERT_TRUE(race.closer_error.empty()) << race.closer_error;
  EXPECT_EQ(race.closer_segment_id,
            RegistrationPeer::Header(*session)->segment_id)
      << "the standalone queue created a segment while the session replaced "
         "the name";
  ASSERT_NO_FATAL_FAILURE(
      ExpectNameHoldsSessionSegment(path, kSlots, *session));
}

// Expects a launch refusal to name each of `facts`, whatever its sentence.
void ExpectRefusalNames(const std::string& error,
                        std::initializer_list<std::string> facts) {
  for (const std::string& fact : facts) {
    EXPECT_NE(error.find(fact), std::string::npos)
        << "the refusal does not name \"" << fact << "\": " << error;
  }
}

// REQ-OPS-03: a launcher session finds the name holding an object it cannot
// open (mode 0: shm_open refuses it, EACCES). It refuses the launch naming
// the topic, rather than unlink an object it never looked at, and the name
// still holds that object.
TEST(RingRegistration, SessionOwnerRefusesANameItCannotOpen) {
  if (::geteuid() == 0) GTEST_SKIP() << "root opens a mode-0 object";
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_mode");
  const std::string name = ShmObjectName(path);
  ::shm_unlink(name.c_str());
  const int unreadable = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0);
  ASSERT_NE(unreadable, -1) << std::strerror(errno);
  ::close(unreadable);

  std::string error;
  try {
    RTMSQueue session = OpenSessionPublisher(path, kSlots);
  } catch (const std::runtime_error& e) {
    error = e.what();
  }

  const int reopened = ::shm_open(name.c_str(), O_RDONLY, 0);
  const int reopen_error = errno;
  if (reopened != -1) ::close(reopened);
  ::shm_unlink(name.c_str());
  EXPECT_FALSE(error.empty()) << "the session owner's open returned";
  // The launch refusal carries what an operator acts on: the topic, the
  // object and why it could not be looked at, and the remedy.
  ExpectRefusalNames(error, {path, name, std::strerror(EACCES), "shm_unlink"});
  EXPECT_EQ(reopened, -1);
  EXPECT_EQ(reopen_error, EACCES)
      << "the name no longer holds the object: " << std::strerror(reopen_error);
}

// Sets how many times a session owner waits for a held creation lock,
// restoring the production bound on destruction.
struct NameLockAttemptsGuard {
  explicit NameLockAttemptsGuard(int attempts)
      : saved{RegistrationPeer::NameLockWaitAttempts()} {
    RegistrationPeer::SetNameLockWaitAttempts(attempts);
  }
  ~NameLockAttemptsGuard() { RegistrationPeer::SetNameLockWaitAttempts(saved); }
  NameLockAttemptsGuard(const NameLockAttemptsGuard&) = delete;
  NameLockAttemptsGuard& operator=(const NameLockAttemptsGuard&) = delete;
  int saved;
};

// REQ-OPS-03: a launcher session opens a name whose standalone creator holds
// the name's creation lock longer than the session waits (a creator stopped
// between its create and its publication). The session refuses, naming the
// topic and the lock file, and leaves the creator's object: once released,
// the creator publishes it and the name holds it.
TEST(RingRegistration, SessionOwnerRefusesANameLockHeldPastTheWait) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_session_lock");
  ::shm_unlink(ShmObjectName(path).c_str());

  CreationHold hold;
  CreationHoldGuard guard{hold};
  const NameLockAttemptsGuard attempts{kHeldWaitAttempts};
  std::optional<RTMSQueue> creator_queue;
  std::string creator_error;
  std::thread creator{[&] {
    try {
      creator_queue.emplace(OpenSubscriber(path, kSlots));
    } catch (const std::exception& e) {
      creator_error = e.what();
    }
  }};
  std::string error;
  {
    const ReleaseCreationAndJoin finish{hold, creator};
    {
      std::unique_lock lock{hold.mutex};
      hold.changed.wait(lock, [&] { return hold.entered; });
    }
    try {
      RTMSQueue session = OpenSessionPublisher(path, kSlots);
    } catch (const std::runtime_error& e) {
      error = e.what();
    }
  }
  CreationHoldGuard::Clear();

  EXPECT_FALSE(error.empty()) << "the session owner's open returned";
  // The launch refusal carries what an operator acts on: the topic, the
  // object, the lock file whose holder to find, and the remedy.
  ExpectRefusalNames(
      error, {path, ShmObjectName(path),
              talos::memory::LockFilePath(ShmObjectName(path)), "stop it"});
  ASSERT_TRUE(creator_error.empty()) << creator_error;
  ASSERT_TRUE(creator_queue.has_value());
  const std::optional<NamedSegment> named = SegmentAtName(path);
  ASSERT_TRUE(named.has_value()) << "the creator's object was unlinked";
  EXPECT_EQ(named->segment_id,
            RegistrationPeer::Header(*creator_queue)->segment_id)
      << "the name holds another segment";
}

// What a forked child saw using its parent's queues.
struct ForkedUseReport {
  int write_result{-1};
  int read_result{-1};
  std::uint64_t writer_sequence_after{0};
  bool registered{true};
  bool armed{true};
};

// REQ-CONTRACT-36 (the topic's 32 readers, each reading every message): a
// forked child inherits its parent's queue objects, with the parent's writer
// claim and reader slot, without having opened them (a Python multiprocessing
// worker started by fork). It can claim no reader slot through the copy (one
// it could never read or release, lost to the 32), its read reports the slot
// as not held and its wake and release calls leave the parent's slot alone,
// so the parent's reader is not moved past messages it has not read. Its
// write is refused and publishes nothing, so the ring never has two writers
// (no requirement row states that half yet). The parent's own write and read
// still work.
TEST(RingRegistration, ForkedChildCannotUseItsParentsClaims) {
  constexpr std::size_t kSlots = 4;
  const std::string path = MakeUniquePath("/ring_fork_use");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue writer = OpenPublisher(path, kSlots);
  RTMSQueue reader = OpenSubscriber(path, kSlots);
  const std::optional<std::size_t> id = reader.register_reader();
  ASSERT_TRUE(id.has_value());
  ASSERT_NO_FATAL_FAILURE(WriteSequences(writer, 0, 1));
  constexpr std::uint64_t kWakeId = 0xBEEFU;
  reader.set_reader_wake(*id, kWakeId);
  const RTMSHeader* header = RegistrationPeer::Header(reader);

  ForkedUseReport report{};
  ASSERT_NO_FATAL_FAILURE(RunChild(
      [&] {
        ForkedUseReport seen{};
        DropNewestPayload message{};
        FillRingPayload(message, 1);
        seen.write_result = static_cast<int>(
            writer.write(std::as_bytes(std::span{message}), RingPublishTime(1))
                .result);
        DropNewestPayload copy{};
        MessageInfo info{};
        seen.read_result = static_cast<int>(reader.read_next(
            *id, std::as_writable_bytes(std::span{copy}), info));
        seen.writer_sequence_after = writer.writer_sequence();
        seen.registered = reader.register_reader().has_value();
        reader.set_reader_wake(*id, 0xDEADU);
        seen.armed = reader.arm_wake(*id);
        reader.release_reader(*id);
        return seen;
      },
      report));

  EXPECT_EQ(report.write_result, static_cast<int>(WriteResult::FAILURE))
      << "the child wrote through its parent's writer claim";
  EXPECT_EQ(report.writer_sequence_after, 1U);
  EXPECT_EQ(report.read_result, static_cast<int>(ReadResult::INACTIVE))
      << "the child read through its parent's reader slot";
  EXPECT_EQ(writer.writer_sequence(), 1U);
  EXPECT_FALSE(report.registered)
      << "the child claimed a reader slot through its parent's queue";
  EXPECT_FALSE(report.armed) << "the child armed its parent's reader's wake";
  EXPECT_EQ(header->readers[*id].wake_id.load(std::memory_order_acquire),
            kWakeId)
      << "the child replaced its parent's reader's wake";

  DropNewestPayload copy{};
  MessageInfo info{};
  ASSERT_EQ(
      reader.read_next(*id, std::as_writable_bytes(std::span{copy}), info),
      ReadResult::OK);
  EXPECT_EQ(info.sequence, 0U) << "the child moved the parent's cursor";
  ASSERT_NO_FATAL_FAILURE(WriteSequences(writer, 1, 1));
}

}  // namespace
