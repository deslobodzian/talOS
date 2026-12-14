// Deterministic closing-segment reclamation and claimant-handoff tests:
// concurrent reclaimers, held live claimants/closers, dead claimants, failed
// unlinks, and session-owner takeover of standalone segments.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <format>
#include <latch>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/ring_registration_test_support.h"
#include "talOS/rtms/ring_test_payload.h"
#include "talOS/rtms/rtms.h"

namespace {

using talos::rtms_test::DropNewestPayload;
using talos::rtms_test::ExpectNameHoldsSessionSegment;
using talos::rtms_test::ExpectOneSegmentDelivering;
using talos::rtms_test::FirstForeignWord;
using talos::rtms_test::HoldGuard;
using talos::rtms_test::kDropNewestWords;
using talos::rtms_test::kHeldWaitAttempts;
using talos::rtms_test::MakeAbandonedClosingSegment;
using talos::rtms_test::MakeUniquePath;
using talos::rtms_test::OpenerReturned;
using talos::rtms_test::OpenSessionPublisher;
using talos::rtms_test::OpenSubscriber;
using talos::rtms_test::RegistrationPeer;
using talos::rtms_test::ReleaseAfterSessionWaits;
using talos::rtms_test::RunChild;
using talos::rtms_test::UnlinkHold;
using talos::rtms_test::WaitAttemptsGuard;
using talos::rtms_test::WriteSequences;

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

}  // namespace
