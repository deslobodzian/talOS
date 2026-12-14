// Deterministic reader-registration boundary tests: a reader registered while
// a DROP_NEWEST writer publishes, its two steps run one at a time, plus reader
// slot lifecycle and fork-safety cases.

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <latch>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/ring_registration_test_support.h"
#include "talOS/rtms/ring_test_payload.h"
#include "talOS/rtms/rtms.h"

namespace {

using talos::rtms_test::Describe;
using talos::rtms_test::DropNewestPayload;
using talos::rtms_test::FillRingPayload;
using talos::rtms_test::FirstForeignWord;
using talos::rtms_test::kDropNewestSchema;
using talos::rtms_test::kDropNewestWords;
using talos::rtms_test::MakeDropNewestQueue;
using talos::rtms_test::MakeUniquePath;
using talos::rtms_test::OpenPublisher;
using talos::rtms_test::OpenSubscriber;
using talos::rtms_test::RegistrationPeer;
using talos::rtms_test::RingPublishTime;
using talos::rtms_test::RunChild;
using talos::rtms_test::WriteSequences;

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
