// Deterministic session-owner wait-bound, EINTR signal-delivery, creation-lock,
// and outright-unlink safety tests.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <pthread.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <format>
#include <initializer_list>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "talOS/memory/lock_file.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/ring_registration_test_support.h"
#include "talOS/rtms/rtms.h"

namespace {

using talos::rtms_test::ExpectNameHoldsSessionSegment;
using talos::rtms_test::HoldGuard;
using talos::rtms_test::kHeldWaitAttempts;
using talos::rtms_test::MakeAbandonedClosingSegment;
using talos::rtms_test::MakeUniquePath;
using talos::rtms_test::OpenSessionPublisher;
using talos::rtms_test::OpenSubscriber;
using talos::rtms_test::RegistrationPeer;
using talos::rtms_test::UnlinkHold;
using talos::rtms_test::WaitAttemptsGuard;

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

}  // namespace
