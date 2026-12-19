// The registry's cases with child processes, kept out of registry_test's fast
// lane (one target, one lane): a claimant killed or
// stopped mid-claim, claims racing across processes, a claimant in another
// pid namespace, a dead claimant's row, a wake a child's writer could not
// send, and a FIFO opened under an alarm.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#if defined(__linux__)
#include <sched.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "talOS/events/realtime_event_loop.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/introspection/registry_test_support.h"
#include "talOS/introspection/reporter.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"

namespace talos::introspect {
namespace {

using namespace std::chrono_literals;

using registry_test::kCountSchema;
using registry_test::Registry;
using registry_test::sample_manifest;

// Always reap children, including on an assertion failure while one is stopped.
class Children {
 public:
  ~Children() {
    for (const pid_t pid : pids_) ::kill(pid, SIGKILL);
    for (const pid_t pid : pids_) Wait(pid, nullptr, 0);
  }

  void add(pid_t pid) { pids_.push_back(pid); }

  static pid_t Wait(pid_t pid, int* status, int options) {
    pid_t result;
    do {
      result = ::waitpid(pid, status, options);
    } while (result < 0 && errno == EINTR);
    return result;
  }

  int reap(pid_t pid) {
    int status = -1;
    if (Wait(pid, &status, 0) == pid) {
      pids_.erase(std::find(pids_.begin(), pids_.end(), pid));
    }
    return status;
  }

 private:
  std::vector<pid_t> pids_;
};

class Pipe {
 public:
  Pipe() {
    if (::pipe(fds_) < 0) throw std::runtime_error("pipe failed");
  }
  ~Pipe() {
    ::close(fds_[0]);
    ::close(fds_[1]);
  }
  int reader() const { return fds_[0]; }
  int writer() const { return fds_[1]; }

 private:
  int fds_[2];
};

bool read_all(int fd, void* destination, std::size_t size) {
  auto* bytes = static_cast<char*>(destination);
  while (size != 0) {
    const ssize_t count = ::read(fd, bytes, size);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) return false;
    bytes += count;
    size -= static_cast<std::size_t>(count);
  }
  return true;
}

bool write_all(int fd, const void* source, std::size_t size) {
  const auto* bytes = static_cast<const char*>(source);
  while (size != 0) {
    const ssize_t count = ::write(fd, bytes, size);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) return false;
    bytes += count;
    size -= static_cast<std::size_t>(count);
  }
  return true;
}

// REQ-OPS-17
TEST_F(Registry, KilledInitializerIsRecoveredByTheNextWriter) {
  Children children;
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    const RegistryTestHooks hooks{.initializing = [](RegistryHeader* header) {
      // Leave partial metadata and slot residue, not just an empty header.
      header->node_capacity = 999;
      header->nodes[0].state.store(
          static_cast<std::uint64_t>(SlotState::CLAIMING));
      ::raise(SIGSTOP);
    }};
    try {
      RegistryMapping mapping{path_, false, &hooks};
      ::_exit(1);  // The parent must kill us before initialization commits.
    } catch (...) {
      ::_exit(2);
    }
  }
  children.add(pid);
  int status = 0;
  ASSERT_EQ(Children::Wait(pid, &status, WUNTRACED), pid);
  ASSERT_TRUE(WIFSTOPPED(status));
  ASSERT_EQ(WSTOPSIG(status), SIGSTOP);
  ASSERT_EQ(::kill(pid, SIGKILL), 0);
  status = children.reap(pid);
  ASSERT_TRUE(WIFSIGNALED(status));
  ASSERT_EQ(WTERMSIG(status), SIGKILL);

  // A read-only observer cannot publish initialization on a writer's behalf.
  EXPECT_THROW((RegistryMapping{path_, true}), std::runtime_error);
  NodeRegistration registration{{.name = "recovered"}, path_};
  RegistryMapping mapping{path_};
  EXPECT_EQ(mapping.header()->node_capacity, kMaxNodes);
  EXPECT_EQ(mapping.header()->magic.load(), kMagic);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().name, "recovered");
  EXPECT_TRUE(nodes.front().alive);
}

// REQ-OPS-17
TEST_F(Registry, KilledClaimantDoesNotConsumeAnyOfThe32Slots) {
  RegistryMapping mapping{path_};
  Children children;
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    const RegistryTestHooks hooks{
        .claiming = [](NodeRecord*) { ::raise(SIGSTOP); }};
    try {
      NodeRegistration registration{{.name = "killed"}, path_, &hooks};
      ::_exit(1);
    } catch (...) {
      ::_exit(2);
    }
  }
  children.add(pid);
  int status = 0;
  ASSERT_EQ(Children::Wait(pid, &status, WUNTRACED), pid);
  ASSERT_TRUE(WIFSTOPPED(status));
  ASSERT_EQ(WSTOPSIG(status), SIGSTOP);
  EXPECT_EQ(mapping.header()->nodes[0].state.load(),
            static_cast<std::uint64_t>(SlotState::CLAIMING));
  // The kill is before even the claimant pid/heartbeat is recorded.
  EXPECT_EQ(mapping.header()->nodes[0].pid, 0u);
  ASSERT_EQ(::kill(pid, SIGKILL), 0);
  status = children.reap(pid);
  ASSERT_TRUE(WIFSIGNALED(status));
  ASSERT_EQ(WTERMSIG(status), SIGKILL);

  std::vector<std::unique_ptr<NodeRegistration>> registrations;
  for (std::size_t i = 0; i < kMaxNodes; ++i) {
    registrations.push_back(std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "node" + std::to_string(i)}, path_));
    EXPECT_EQ(registrations.back()->slot(), i);
  }
  EXPECT_THROW(NodeRegistration({.name = "overflow"}, path_),
               std::runtime_error);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  EXPECT_EQ(reader->nodes().size(), kMaxNodes);
}

// REQ-OPS-17
TEST_F(Registry, ConcurrentProcessesNeverReceiveTheSameSlot) {
  constexpr std::size_t kProcesses = 8;
  constexpr std::size_t kClaimsPerProcess = kMaxNodes / kProcesses;
  Pipe start;
  Pipe results;
  Pipe finish;
  Children children;
  std::array<pid_t, kProcesses> pids{};
  for (std::size_t process = 0; process < kProcesses; ++process) {
    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      char token;
      if (!read_all(start.reader(), &token, 1)) ::_exit(2);
      std::array<std::size_t, kClaimsPerProcess> slots;
      slots.fill(kMaxNodes);  // Report failure instead of blocking the parent.
      std::vector<std::unique_ptr<NodeRegistration>> registrations;
      try {
        for (std::size_t i = 0; i < kClaimsPerProcess; ++i) {
          registrations.push_back(std::make_unique<NodeRegistration>(
              NodeRegistration::Identity{.name = "node" +
                                                 std::to_string(process) + "_" +
                                                 std::to_string(i)},
              path_));
          slots[i] = registrations.back()->slot();
        }
      } catch (...) {
        slots.fill(
            kMaxNodes);  // Explicitly report a failed claim to the parent.
      }
      // One pipe-atomic report; registrations stay alive until all reports
      // have been checked, so releasing a slot cannot hide double assignment.
      if (!write_all(results.writer(), slots.data(), sizeof(slots))) ::_exit(3);
      if (!read_all(finish.reader(), &token, 1)) ::_exit(4);
      registrations.clear();
      ::_exit(0);
    }
    children.add(pid);
    pids[process] = pid;
  }
  const std::array<char, kProcesses> tokens{};
  ASSERT_TRUE(write_all(start.writer(), tokens.data(), tokens.size()));
  std::array<bool, kMaxNodes> seen{};
  for (std::size_t process = 0; process < kProcesses; ++process) {
    std::array<std::size_t, kClaimsPerProcess> slots{};
    ASSERT_TRUE(read_all(results.reader(), slots.data(), sizeof(slots)));
    for (const std::size_t slot : slots) {
      ASSERT_LT(slot, kMaxNodes);
      EXPECT_FALSE(seen[slot]) << "slot " << slot << " assigned twice";
      seen[slot] = true;
    }
  }
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  EXPECT_EQ(reader->nodes().size(), kMaxNodes);
  EXPECT_THROW(NodeRegistration({.name = "overflow"}, path_),
               std::runtime_error);
  ASSERT_TRUE(write_all(finish.writer(), tokens.data(), tokens.size()));
  for (const pid_t pid : pids) {
    const int status = children.reap(pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
  }
  EXPECT_TRUE(reader->nodes().empty());
}

// A killed node's row is freed by the next claim, not once its heartbeat is
// kLivenessTimeout old: a crash-looping roster leaves one row per run, and
// those rows must not fill the registry for the restarts that follow. Until
// then the row reads not alive at once, though its heartbeat is fresh: Studio
// must not show a crashed node still driven by its last source.
// REQ-OPS-17
TEST_F(Registry, ADeadClaimantsRowIsFreedByTheNextClaim) {
  Pipe ready;
  Children children;
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    try {
      NodeRegistration registration{{.name = "killed"}, path_};
      const char token = 1;
      if (!write_all(ready.writer(), &token, 1)) ::_exit(2);
      for (;;) ::pause();
    } catch (...) {
      ::_exit(1);
    }
  }
  children.add(pid);
  char token = 0;
  ASSERT_TRUE(read_all(ready.reader(), &token, 1));
  ASSERT_EQ(::kill(pid, SIGKILL), 0);
  children.reap(pid);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  ASSERT_EQ(reader->nodes().size(), 1u);
  EXPECT_FALSE(reader->nodes().front().alive)
      << "its process is gone, though its heartbeat is fresh";

  std::vector<std::unique_ptr<NodeRegistration>> registrations;
  registrations.push_back(std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "node0"}, path_));
  {
    const auto after_first = reader->nodes();
    ASSERT_EQ(after_first.size(), 1u);
    EXPECT_EQ(after_first.front().name, "node0");
    EXPECT_TRUE(after_first.front().alive);
  }
  for (std::size_t i = 1; i < kMaxNodes; ++i) {
    registrations.push_back(std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "node" + std::to_string(i)}, path_));
  }
  const auto nodes = reader->nodes();
  EXPECT_EQ(nodes.size(), kMaxNodes);
  EXPECT_TRUE(std::none_of(nodes.begin(), nodes.end(),
                           [](const auto& n) { return n.name == "killed"; }));
}

// A node in another pid namespace that shares /dev/shm (a container run with
// --ipc=host) has a pid that names another process, or none, in this one. Its
// row must survive this namespace's sweep while its heartbeat is fresh, or a
// live node loses its row to every claim on the host. The node runs as pid 1
// of a new pid namespace with its own /proc, as in a container; where this
// process may not create one, the test is skipped.
// REQ-OPS-17
TEST_F(Registry, AClaimantInAnotherPidNamespaceKeepsItsRow) {
#if !defined(__linux__)
  GTEST_SKIP() << "pid namespaces are Linux-only";
#else
  Pipe forked;
  Pipe ready;
  Children children;
  const pid_t outer = ::fork();
  ASSERT_GE(outer, 0);
  if (outer == 0) {
    // Unprivileged where user namespaces allow it, else as root.
    if (::unshare(CLONE_NEWUSER | CLONE_NEWPID | CLONE_NEWNS) != 0 &&
        ::unshare(CLONE_NEWPID | CLONE_NEWNS) != 0) {
      const std::int32_t error = -errno;
      ::_exit(write_all(forked.writer(), &error, sizeof(error)) ? 0 : 2);
    }
    const pid_t node = ::fork();
    if (node == 0) {
      ::prctl(PR_SET_PDEATHSIG, SIGKILL);
      // Best effort: without its own /proc the node cannot check pids, but
      // its row is still recorded from the new namespace.
      if (::mount(nullptr, "/", nullptr, MS_REC | MS_PRIVATE, nullptr) == 0) {
        ::mount("proc", "/proc", "proc", MS_NOSUID | MS_NODEV | MS_NOEXEC,
                nullptr);
      }
      char token = 0;
      try {
        NodeRegistration registration{{.name = "contained"}, path_};
        token = 1;
        if (!write_all(ready.writer(), &token, 1)) ::_exit(2);
        for (;;) ::pause();
      } catch (...) {
        write_all(ready.writer(), &token, 1);
        ::_exit(1);
      }
    }
    const std::int32_t sent = node;
    if (node < 0 || !write_all(forked.writer(), &sent, sizeof(sent))) {
      ::_exit(2);
    }
    int status = 0;
    while (::waitpid(node, &status, 0) < 0 && errno == EINTR) {
    }
    ::_exit(0);
  }
  children.add(outer);
  std::int32_t node = 0;
  ASSERT_TRUE(read_all(forked.reader(), &node, sizeof(node)));
  if (node < 0) {
    children.reap(outer);
    GTEST_SKIP() << "cannot create a pid namespace: errno " << -node;
  }
  char token = 0;
  const bool registered = read_all(ready.reader(), &token, 1) && token == 1;
  if (!registered) ::kill(node, SIGKILL);
  ASSERT_TRUE(registered) << "the contained node did not register";

  // This claim sweeps the registry from this namespace.
  NodeRegistration host{{.name = "host"}, path_};
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ::kill(node, SIGKILL);
  EXPECT_EQ(nodes.size(), 2u);
  EXPECT_TRUE(std::any_of(nodes.begin(), nodes.end(), [](const auto& n) {
    return n.name == "contained" && n.alive;
  })) << "the live contained node's row was swept";
#endif
}

// A notification its writer could not send -- here no descriptor is left for
// the sender's socket -- leaves the reader asleep until its backstop, and the
// row is the only place outside the process that can say why: the reporter
// copies the loop's count there, where the launcher and Studio read it. The
// descriptor limit is lowered in a child, which owns the whole scenario: a
// loop sending on a topic whose reader, in the same child, is armed on a
// receiver.
// REQ-RT-19, REQ-OPS-18
TEST_F(Registry, AWakeItsWriterCouldNotSendIsCountedInTheRow) {
  const std::string topic = "/waker/state/p" + std::to_string(::getpid());
  Children children;
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    int code = 1;
    try {
      event::RealtimeEventLoop<> loop;
      struct Handler {
        std::function<void()> on_tick;
        void OnTick(const event::Context&) { on_tick(); }
      } handler;
      auto timer = event::make_timer<&Handler::OnTick>(loop, "tick", &handler);
      rlimit limit{};
      if (::getrlimit(RLIMIT_NOFILE, &limit) != 0) {
        ::_exit(2);
      }
      // Lower RLIMIT_NOFILE right before WakeSender::open() inside
      // register_sender() so the publisher constructor's OpenSocket() hits
      // EMFILE while SHM setup succeeds, then restore immediately.
      detail::before_wake_open_for_testing = [] {
        const int lowest = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
        rlimit current{};
        if (lowest >= 0 && ::close(lowest) == 0 &&
            ::getrlimit(RLIMIT_NOFILE, &current) == 0) {
          const rlimit lowered{.rlim_cur = static_cast<rlim_t>(lowest),
                               .rlim_max = current.rlim_max};
          (void)::setrlimit(RLIMIT_NOFILE, &lowered);
        }
      };
      const std::uint16_t sender = loop.register_sender(
          topic, sizeof(std::uint64_t), alignof(std::uint64_t), kCountSchema);
      detail::before_wake_open_for_testing = nullptr;
      if (::setrlimit(RLIMIT_NOFILE, &limit) != 0) {
        ::_exit(2);
      }
      RTMSQueue subscriber{topic,
                           sizeof(std::uint64_t),
                           alignof(std::uint64_t),
                           kCountSchema,
                           MAX_SLOTS,
                           {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                            .read_mode = ReadMode::SEQUENCE}};
      const auto reader = subscriber.register_reader();
      WakeReceiver receiver;
      Reporter reporter{
          {.name = "waker", .period = 10ms, .registry_path = path_}};
      RegistryReader rows{path_};
      reporter.start(loop);
      bool sent = false;
      code = 2;
      handler.on_tick = [&] {
        if (!sent) {
          if (!reader) {
            loop.exit();
            return;
          }
          subscriber.set_reader_wake(*reader, receiver.id());
          const std::uint64_t value = 1;
          sent = subscriber.arm_wake(*reader) &&
                 loop.send_message(sender, std::as_bytes(std::span{&value, 1}));
          if (!sent) loop.exit();
          code = 3;
          return;
        }
        const auto nodes = rows.nodes();
        if (nodes.size() == 1 && nodes.front().delivery_loss().any()) {
          const DeliveryLoss loss = nodes.front().delivery_loss();
          code = loss.wake_failures == 1 && loss.stalled_arms == 0 &&
                         loss.wake_fallbacks == 0 && loss.requests_skipped == 0
                     ? 0
                     : 5;
          loop.exit();
        }
      };
      timer.setup_periodic(event::Poller::now() + 1ms, 2ms);
      loop.run_for(5s);  // Bound only; exits once the row shows the count.
    } catch (...) {
      code = 4;
    }
    ::_exit(code);
  }
  children.add(pid);
  const int status = children.reap(pid);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0)
      << "2: setup, 3: the row never showed the failed wake, 4: threw, "
         "5: the row counted something else";
}

// REQ-OPS-17: OpenLockFile must open with O_NONBLOCK and reject non-regular
// files (FIFOs, directories, symlinks) so a sticky-directory pre-existing file
// cannot wedge or hijack lock acquisition.
TEST_F(Registry, OpenLockFileRejectsFifoDirectoryAndSymlinkWithoutBlocking) {
  const char* test_tmpdir = std::getenv("TEST_TMPDIR");
  ASSERT_NE(test_tmpdir, nullptr);
  const std::string base =
      std::string{test_tmpdir} + "/lock_check_" + std::to_string(::getpid());

  const std::string fifo_path = base + ".fifo";
  ::unlink(fifo_path.c_str());
  ASSERT_EQ(::mkfifo(fifo_path.c_str(), 0666), 0);
  {
    // Fork with a short alarm so a regression removing O_NONBLOCK fails fast
    // instead of wedging the test process on open(O_RDONLY) of a FIFO.
    Children children;
    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      ::alarm(2);
      errno = 0;
      const int fifo_fd = OpenLockFile(fifo_path, O_RDONLY);
      const int fifo_err = errno;
      if (fifo_fd >= 0) ::close(fifo_fd);
      ::_exit((fifo_fd < 0 && fifo_err == EINVAL) ? 0 : 1);
    }
    children.add(pid);
    const int status = children.reap(pid);
    ::unlink(fifo_path.c_str());
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "OpenLockFile on FIFO failed or blocked (status=" << status << ")";
  }

  const std::string dir_path = base + ".dir";
  ::rmdir(dir_path.c_str());
  ASSERT_EQ(::mkdir(dir_path.c_str(), 0755), 0);
  errno = 0;
  const int dir_fd = OpenLockFile(dir_path, O_RDONLY);
  const int dir_err = errno;
  if (dir_fd >= 0) ::close(dir_fd);
  ::rmdir(dir_path.c_str());
  EXPECT_LT(dir_fd, 0);
  EXPECT_EQ(dir_err, EISDIR);

  const std::string real_path = base + ".real";
  const std::string link_path = base + ".link";
  ::unlink(link_path.c_str());
  ::unlink(real_path.c_str());
  const int created = OpenLockFile(real_path, O_RDONLY);
  ASSERT_GE(created, 0);
  ::close(created);
  ASSERT_EQ(::symlink(real_path.c_str(), link_path.c_str()), 0);
  errno = 0;
  const int link_fd = OpenLockFile(link_path, O_RDONLY);
  if (link_fd >= 0) ::close(link_fd);
  ::unlink(link_path.c_str());
  ::unlink(real_path.c_str());
  EXPECT_LT(link_fd, 0);
}

// REQ-OPS-17, REQ-RT-18: sweep_stale() evaluates liveness under RegistryLock
// while keeping state ACTIVE (never flickering ACTIVE -> CLAIMING -> ACTIVE
// or hiding a live row from concurrent readers) and stores FREE directly when
// a slot's owner is confirmed gone.
TEST_F(Registry, SweepStaleKeepsLiveRowsVisibleAndNeverEntersClaiming) {
  // Part 1: A live row heartbeating near the kLivenessTimeout boundary stays
  // ACTIVE and visible to a concurrent RegistryReader across repeated sweeps.
  {
    NodeRegistration live{{.name = "live"}, path_};
    live.publish(sample_manifest());
    const std::size_t live_slot = live.slot();
    RegistryMapping mapping{path_};
    NodeRecord& live_record = mapping.header()->nodes[live_slot];
    RegistryReader reader{path_};

    std::atomic<bool> done{false};
    std::atomic<std::uint64_t> reader_passes{0};
    std::atomic<std::uint64_t> saw_claiming{0};
    std::atomic<std::uint64_t> non_active_states{0};
    std::atomic<std::uint64_t> missing_live_reads{0};

    std::jthread observer{[&](const std::stop_token& stop) {
      while (!done.load(std::memory_order_acquire) && !stop.stop_requested()) {
        const std::uint64_t state =
            live_record.state.load(std::memory_order_acquire);
        if (state == static_cast<std::uint64_t>(SlotState::CLAIMING)) {
          saw_claiming.fetch_add(1, std::memory_order_relaxed);
        }
        if (state != static_cast<std::uint64_t>(SlotState::ACTIVE)) {
          non_active_states.fetch_add(1, std::memory_order_relaxed);
        }
        const auto nodes = reader.nodes();
        const bool found = std::any_of(
            nodes.begin(), nodes.end(),
            [](const NodeSnapshot& n) { return n.name == "live" && n.alive; });
        if (!found) {
          missing_live_reads.fetch_add(1, std::memory_order_relaxed);
        }
        reader_passes.fetch_add(1, std::memory_order_release);
      }
    }};

    while (reader_passes.load(std::memory_order_acquire) == 0u) {
      std::this_thread::yield();
    }

    const std::int64_t half_timeout_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
            .count() /
        2;
    // Keep sweepers alive until the observer joins so no slot is recycled
    // under the concurrent reader.
    std::vector<std::unique_ptr<NodeRegistration>> sweepers;
    constexpr std::size_t kSweeps = 16;
    sweepers.reserve(kSweeps);
    for (std::size_t i = 0; i < kSweeps; ++i) {
      if ((i & 1u) == 0u) {
        live_record.heartbeat_monotonic_ns.store(
            monotonic_now_ns() - half_timeout_ns, std::memory_order_relaxed);
      } else {
        live.heartbeat();
      }
      sweepers.push_back(std::make_unique<NodeRegistration>(
          NodeRegistration::Identity{.name = "sweeper_" + std::to_string(i)},
          path_));
    }

    done.store(true, std::memory_order_release);
    observer.join();

    EXPECT_GT(reader_passes.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(saw_claiming.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(non_active_states.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(missing_live_reads.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(live_record.state.load(std::memory_order_acquire),
              static_cast<std::uint64_t>(SlotState::ACTIVE));
  }

  // Part 2: Sweeping a confirmed-dead row transitions ACTIVE -> FREE directly
  // without passing through CLAIMING.
  RegistryMapping::unlink(path_);
  auto holder = std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "holder"}, path_);
  ASSERT_EQ(holder->slot(), 0u);

  Pipe ready;
  Children children;
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    try {
      // ::_exit skips destructors, leaving the slot ACTIVE with a fresh
      // heartbeat and a dead pid.
      NodeRegistration doomed{{.name = "doomed"}, path_};
      const char token = doomed.slot() == 1u ? 1 : 2;
      if (!write_all(ready.writer(), &token, 1)) ::_exit(2);
      ::_exit(0);
    } catch (...) {
      ::_exit(1);
    }
  }
  children.add(pid);
  char token = 0;
  ASSERT_TRUE(read_all(ready.reader(), &token, 1));
  ASSERT_EQ(token, 1);
  const int status = children.reap(pid);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);

  // Free slot 0 with an old heartbeat so the sweeper claims slot 0 and never
  // reclaims slot 1 after sweep_stale() frees slot 1.
  holder.reset();
  RegistryMapping mapping{path_};
  mapping.header()->nodes[0].heartbeat_monotonic_ns.store(
      0, std::memory_order_relaxed);
  const NodeRecord& doomed_record = mapping.header()->nodes[1];
  ASSERT_EQ(doomed_record.state.load(std::memory_order_acquire),
            static_cast<std::uint64_t>(SlotState::ACTIVE));

  std::atomic<bool> observer_ready{false};
  std::atomic<bool> swept{false};
  std::atomic<std::uint64_t> saw_claiming{0};
  std::jthread state_observer{[&](const std::stop_token& stop) {
    observer_ready.store(true, std::memory_order_release);
    observer_ready.notify_all();
    while (!swept.load(std::memory_order_acquire) && !stop.stop_requested()) {
      if (doomed_record.state.load(std::memory_order_acquire) ==
          static_cast<std::uint64_t>(SlotState::CLAIMING)) {
        saw_claiming.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }};

  observer_ready.wait(false);
  NodeRegistration sweeper{{.name = "sweeper"}, path_};
  swept.store(true, std::memory_order_release);
  state_observer.join();

  EXPECT_EQ(sweeper.slot(), 0u);
  EXPECT_EQ(doomed_record.state.load(std::memory_order_acquire),
            static_cast<std::uint64_t>(SlotState::FREE));
  EXPECT_EQ(saw_claiming.load(std::memory_order_relaxed), 0u);
}

}  // namespace
}  // namespace talos::introspect
