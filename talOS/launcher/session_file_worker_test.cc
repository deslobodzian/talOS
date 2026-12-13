#include "talOS/launcher/session_file_worker.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;

// Only bounds a hang: every wait below is for an event (docs/TESTING.md §6.3).
constexpr auto kHang = 20s;

// A door a job waits at until the test opens it.
struct Door {
  std::mutex mutex;
  std::condition_variable changed;
  bool reached{false};
  bool open{false};

  void WaitHere() {
    std::unique_lock lock{mutex};
    reached = true;
    changed.notify_all();
    changed.wait(lock, [this] { return open; });
  }
  [[nodiscard]] bool WaitReached() {
    std::unique_lock lock{mutex};
    return changed.wait_for(lock, kHang, [this] { return reached; });
  }
  void Open() {
    const std::lock_guard lock{mutex};
    open = true;
    changed.notify_all();
  }
};

SessionFileWorker::Job Named(std::string name) {
  return [name = std::move(name)] {
    SessionFileResult result;
    result.notice = name;
    return result;
  };
}

void RunAtOnce(SessionFileJob /*kind*/, const std::function<void()>& run) {
  run();
}

// The supervision loop posts while the thread is inside a job that does not
// return (a disk that stopped answering): every Post returns at once, a
// member's later trim replaces its pending one, so a thousand trims of one
// member leave one, and each other kind and member keeps its own job in the
// order first posted. Stop then runs every pending job, beating once before
// it waits and once for each job the thread takes. Fails on a Post that waits
// for the thread, a queue that grows per post, a job run twice or out of
// order, or a Stop that drops one or skips its beat.
// REQ-OPS-07
TEST(SessionFileWorkerTest, PostNeverWaitsAndCoalescesPerMember) {
  auto door = std::make_shared<Door>();
  std::atomic<int> wakes{0};
  SessionFileWorker worker{2, RunAtOnce, [&wakes] { ++wakes; }};
  worker.Post(SessionFileJob::kLockRefresh, 0, [door] {
    door->WaitHere();
    SessionFileResult result;
    result.notice = "lock";
    return result;
  });
  worker.Start();
  ASSERT_TRUE(door->WaitReached()) << "the thread never took its first job";

  auto posted = std::async(std::launch::async, [&worker] {
    for (int i = 0; i < 1000; ++i) {
      worker.Post(SessionFileJob::kRestartTrim, 0,
                  Named("trim0-" + std::to_string(i)));
    }
    worker.Post(SessionFileJob::kRestartTrim, 1, Named("trim1"));
    worker.Post(SessionFileJob::kCappedLine, 0, Named("capped0"));
    worker.Post(SessionFileJob::kScheduleStart, 0, Named("schedule"));
    worker.Post(SessionFileJob::kLockRefresh, 1, Named("lock again"));
  });
  const bool returned = posted.wait_for(kHang) == std::future_status::ready;
  EXPECT_TRUE(returned) << "Post waited for the thread's job";

  int beats = 0;
  // The first beat comes before Stop waits; the door opens then, so every
  // job but the first is taken during the drain.
  const bool drained = worker.Stop([&] {
    if (++beats == 1) door->Open();
  });
  if (!returned) door->Open();
  EXPECT_TRUE(drained);
  EXPECT_EQ(worker.left(), 0u);
  std::vector<std::string> ran;
  for (const SessionFileResult& result : worker.Take())
    ran.push_back(result.notice);
  EXPECT_EQ(ran,
            (std::vector<std::string>{"lock", "trim0-999", "trim1", "capped0",
                                      "schedule", "lock again"}));
  EXPECT_EQ(beats, 6) << "one beat before the drain and one per job taken";
  EXPECT_EQ(wakes.load(), 6) << "one wake per result";
}

// The session's end gives the thread `bound` and no more: a job that does not
// return leaves Stop false at the bound, with that job and the pending one
// counted, the one in its call named (the launcher treats a trim left so as
// still deleting), and the thread detached rather than joined. When the job
// returns at last, the thread runs nothing more: the pending job never runs,
// and the thread ends, freeing its state (which the runner's sentinel shows).
// REQ-OPS-07
TEST(SessionFileWorkerTest, StopGivesUpOnAJobThatDoesNotReturn) {
  auto door = std::make_shared<Door>();
  auto pending_ran = std::make_shared<std::atomic<bool>>(false);
  std::promise<void> freed;
  auto ended = freed.get_future();
  // Destroyed with the thread's state, once nothing holds it.
  struct Sentinel {
    explicit Sentinel(std::promise<void> promise)
        : on_free{std::move(promise)} {}
    ~Sentinel() { on_free.set_value(); }
    Sentinel(const Sentinel&) = delete;
    Sentinel& operator=(const Sentinel&) = delete;
    std::promise<void> on_free;
  };
  auto sentinel = std::make_shared<Sentinel>(std::move(freed));
  {
    SessionFileWorker worker{
        1,
        [sentinel = std::move(sentinel)](
            SessionFileJob, const std::function<void()>& run) { run(); },
        [] {}};
    worker.Post(SessionFileJob::kLockRefresh, 0, [door] {
      door->WaitHere();
      return SessionFileResult{};
    });
    worker.Post(SessionFileJob::kRestartTrim, 0, [pending_ran] {
      *pending_ran = true;
      return SessionFileResult{};
    });
    worker.Start();
    ASSERT_TRUE(door->WaitReached()) << "the thread never took its first job";
    EXPECT_FALSE(worker.Stop([] {}, 0ms));
    EXPECT_EQ(worker.left(), 2u);
    const auto in_call = worker.left_in_call();
    EXPECT_TRUE(in_call.has_value()) << "the job left in its call is unnamed";
    if (in_call) EXPECT_EQ(in_call->kind, SessionFileJob::kLockRefresh);
  }
  door->Open();
  ASSERT_EQ(ended.wait_for(kHang), std::future_status::ready)
      << "the detached thread did not end once its job returned";
  EXPECT_FALSE(pending_ran->load()) << "a job left by Stop ran afterwards";
}

// Manifest writes coalesce latest-wins in the kManifestWrite slot without
// blocking Post, and a stalled manifest write during Stop respects the bounded
// drain timeout instead of hanging indefinitely (closing the unbounded join
// watchdog-SIGABRT path).
// REQ-OPS-07, REQ-OPS-08
TEST(SessionFileWorkerTest, ManifestWriteCoalescesAndBoundedStopOnStall) {
  // Part 1: latest-wins coalescing for kManifestWrite and running() lifecycle.
  {
    auto door = std::make_shared<Door>();
    SessionFileWorker worker{1, RunAtOnce, [] {}};
    EXPECT_FALSE(worker.running());
    worker.Post(SessionFileJob::kLockRefresh, 0, [door] {
      door->WaitHere();
      return SessionFileResult{};
    });
    worker.Start();
    EXPECT_TRUE(worker.running());
    ASSERT_TRUE(door->WaitReached()) << "the thread never took its first job";

    constexpr int kManifestVersions = 1000;
    for (int i = 0; i < kManifestVersions; ++i) {
      worker.Post(SessionFileJob::kManifestWrite, 0,
                  Named("manifest-" + std::to_string(i)));
    }
    door->Open();
    EXPECT_TRUE(worker.Stop([] {}));
    EXPECT_FALSE(worker.running());
    EXPECT_EQ(worker.left(), 0u);
    std::vector<std::string> ran;
    for (const SessionFileResult& result : worker.Take()) {
      ran.push_back(result.notice);
    }
    EXPECT_EQ(ran, (std::vector<std::string>{"manifest-999"}));
  }

  // Part 2: a stalled manifest write during Stop returns false at `bound`,
  // names kManifestWrite as left_in_call, and detaches instead of hanging.
  auto stall_door = std::make_shared<Door>();
  auto superseded_ran = std::make_shared<std::atomic<bool>>(false);
  std::promise<void> freed;
  auto ended = freed.get_future();
  struct Sentinel {
    explicit Sentinel(std::promise<void> promise)
        : on_free{std::move(promise)} {}
    ~Sentinel() { on_free.set_value(); }
    Sentinel(const Sentinel&) = delete;
    Sentinel& operator=(const Sentinel&) = delete;
    std::promise<void> on_free;
  };
  auto sentinel = std::make_shared<Sentinel>(std::move(freed));
  {
    SessionFileWorker worker{
        1,
        [sentinel = std::move(sentinel)](
            SessionFileJob, const std::function<void()>& run) { run(); },
        [] {}};
    worker.Post(SessionFileJob::kManifestWrite, 0, [stall_door] {
      stall_door->WaitHere();
      return SessionFileResult{};
    });
    worker.Start();
    ASSERT_TRUE(stall_door->WaitReached())
        << "the thread never entered the stalled manifest write";
    worker.Post(SessionFileJob::kManifestWrite, 0, [superseded_ran] {
      *superseded_ran = true;
      return SessionFileResult{};
    });
    EXPECT_FALSE(worker.Stop([] {}, 0ms));
    EXPECT_FALSE(worker.running());
    EXPECT_EQ(worker.left(), 2u);
    const auto in_call = worker.left_in_call();
    ASSERT_TRUE(in_call.has_value());
    EXPECT_EQ(in_call->kind, SessionFileJob::kManifestWrite);
  }
  stall_door->Open();
  ASSERT_EQ(ended.wait_for(kHang), std::future_status::ready)
      << "the detached worker did not exit after the stalled manifest "
         "unblocked";
  EXPECT_FALSE(superseded_ran->load())
      << "a pending manifest write ran after Stop gave up";
}

}  // namespace
}  // namespace talos::launcher
