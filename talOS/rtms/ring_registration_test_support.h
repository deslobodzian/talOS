#pragma once

// Shared test peer, queue factories, claimant-hold hooks, and child-process
// helpers for the ring_registration test targets (ring_registration_test,
// ring_registration_reclaim_test, and ring_registration_session_test).

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/memory/shared_memory_ptr.h"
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

inline constexpr std::size_t kDropNewestWords = 16;
using DropNewestPayload = std::array<std::uint64_t, kDropNewestWords>;
inline const talos::schema::Identity kDropNewestSchema{"test.RingDropNewest",
                                                       0x44524f50};

// More waits for a live claimant than the 200 after which an opener once
// took over from it: a claimant held this long is held past that wait.
inline constexpr int kWaitsPastSupersede = 250;

// The waits for a live claimant one open() makes before it gives up, lowered
// from the production bound (about a second) so a test reaches it at once.
inline constexpr int kHeldWaitAttempts = 3;

// The session owner's waits for the held claimant before it is released:
// past the first, so a session owner that superseded a live claimant after
// one wait would do so while the claimant is still held.
inline constexpr int kSessionWaitsBeforeRelease = 2;

RTMSQueue MakeDropNewestQueue(const std::string& name, std::size_t slots);

void WriteSequences(RTMSQueue& queue, std::uint64_t first, std::uint64_t count);

std::string Describe(ReadResult read, const MessageInfo& info,
                     const DropNewestPayload& copy, std::uint64_t sequence);

std::string MakeUniquePath(const char* prefix);

RTMSQueue OpenSubscriber(const std::string& path, std::size_t slots);

RTMSQueue OpenPublisher(const std::string& path, std::size_t slots);

RTMSQueue OpenSessionPublisher(const std::string& path, std::size_t slots);

// Creates a standalone segment left in `lifetime_word` with no live writer or
// reader claims, and returns a mapping of its header plus its segment_id.
std::pair<SharedMemoryPtr, std::uint64_t> MakeAbandonedClosingSegment(
    const std::string& path, std::size_t slots, std::uint64_t lifetime_word);

// Every queue in `queues` is attached to one segment other than
// `old_segment_id`, which counts exactly them, and each reads the publication
// of a publisher opened on `path` afterwards (on whatever segment the name
// then holds).
void ExpectOneSegmentDelivering(const std::string& path, std::size_t slots,
                                const std::vector<RTMSQueue*>& queues,
                                std::uint64_t old_segment_id);

// The name holds `session`'s segment: a queue opening it now attaches to that
// segment, session-owned, and reads what `session` then publishes.
void ExpectNameHoldsSessionSegment(const std::string& path, std::size_t slots,
                                   RTMSQueue& session);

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

void HoldFirstUnlink(std::uint64_t segment_id);
void ReleaseAfterLongWait(std::uint64_t segment_id, int wait_count);
void ReleaseAfterSessionWaits(std::uint64_t segment_id, int wait_count);
// An opener's open() returned; once `others` have, the hold is released.
void OpenerReturned(std::size_t others);

struct HoldGuard {
  explicit HoldGuard(UnlinkHold& hold);
  ~HoldGuard();
  HoldGuard(const HoldGuard&) = delete;
  HoldGuard& operator=(const HoldGuard&) = delete;
  static void Clear();
};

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

}  // namespace talos::rtms_test
