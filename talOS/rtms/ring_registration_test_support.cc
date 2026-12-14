#include "talOS/rtms/ring_registration_test_support.h"

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <format>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/ring_test_payload.h"
#include "talOS/rtms/rtms.h"

namespace talos::rtms_test {
namespace {

// The longest topic name RTMSQueue accepts, in bytes after the leading slash
// (ValidatePath in rtms.cc, the macOS shared-memory name limit; NAMING.md).
constexpr std::size_t kMaxTopicBytes = 30;
// The longest pid (Linux pid_max is at most 4194304) and counter suffixes
// MakeUniquePath appends.
constexpr std::size_t kMaxPidDigits = 7;
constexpr int kMaxUniqueCounter = 999;
constexpr std::size_t kMaxCounterDigits = 3;

UnlinkHold* g_hold = nullptr;

}  // namespace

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
    if (!reg.has_value()) {
      ADD_FAILURE() << "queue " << i << " failed to register reader";
      return;
    }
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
  if (!reader.has_value()) {
    ADD_FAILURE() << "late subscriber failed to register reader";
    return;
  }
  ASSERT_NO_FATAL_FAILURE(WriteSequences(session, 0, 1));
  DropNewestPayload copy{};
  MessageInfo info{};
  EXPECT_EQ(
      late.read_next(*reader, std::as_writable_bytes(std::span{copy}), info),
      ReadResult::OK)
      << "the session's publication did not reach a queue opened after it";
  EXPECT_EQ(FirstForeignWord(copy, 0), kDropNewestWords);
}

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

void ReleaseAfterSessionWaits(std::uint64_t /*segment_id*/, int wait_count) {
  const std::lock_guard lock{g_hold->mutex};
  g_hold->max_wait = std::max(g_hold->max_wait, wait_count);
  if (wait_count >= kSessionWaitsBeforeRelease) {
    g_hold->released = true;
    g_hold->changed.notify_all();
  }
}

void OpenerReturned(std::size_t others) {
  const std::lock_guard lock{g_hold->mutex};
  if (++g_hold->returned >= others) {
    g_hold->released = true;
    g_hold->changed.notify_all();
  }
}

HoldGuard::HoldGuard(UnlinkHold& hold) {
  g_hold = &hold;
  RegistrationPeer::SetOnUnlinkVerified(HoldFirstUnlink);
  RegistrationPeer::SetOnReclaimWait(ReleaseAfterLongWait);
}

HoldGuard::~HoldGuard() { Clear(); }

void HoldGuard::Clear() {
  RegistrationPeer::SetOnUnlinkVerified(nullptr);
  RegistrationPeer::SetOnReclaimWait(nullptr);
  g_hold = nullptr;
}

}  // namespace talos::rtms_test
