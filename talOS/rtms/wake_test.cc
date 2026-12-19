#include "talOS/rtms/wake.h"

#include <dirent.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

// Bounds a hang only; never the assertion.
constexpr int kHangBoundMs = 10'000;

// poll(2) on the receiver's fd: 1 when readable, 0 when not within `ms`, -1
// on an error or an fd that turned ready without being readable.
int Readable(const talos::WakeReceiver& receiver, int ms) {
  pollfd entry{.fd = receiver.fd(), .events = POLLIN, .revents = 0};
  const int ready = ::poll(&entry, 1, ms);
  if (ready != 1) return ready;
  return (entry.revents & POLLIN) != 0 ? 1 : -1;
}

// A reader sleeps on the fd, so the fd must turn readable on a notification
// and only then, and drain() must leave it ready to sleep on again.
// REQ-RT-19
TEST(Wake, TheFdIsReadableOnlyBetweenANotificationAndADrain) {
  talos::WakeReceiver receiver;
  ASSERT_NE(receiver.id(), 0u);
  EXPECT_EQ(Readable(receiver, 0), 0) << "readable before any notification";

  talos::WakeSender sender;
  ASSERT_TRUE(sender.notify(receiver.id()));
  EXPECT_EQ(Readable(receiver, kHangBoundMs), 1);
  EXPECT_EQ(Readable(receiver, 0), 1) << "polling consumed the notification";

  receiver.drain();
  EXPECT_EQ(Readable(receiver, 0), 0) << "drain left a notification";
}

// A publisher notifies on its control loop: once a reader has a wake pending,
// further notifications must neither block nor report the receiver gone.
// REQ-RT-19
TEST(Wake, NotificationsToAFullReceiverNeitherBlockNorFail) {
  talos::WakeReceiver receiver;
  talos::WakeSender sender;
  // Far more than any kernel queues for one datagram socket.
  constexpr int kNotifications = 10'000;
  for (int i = 0; i < kNotifications; ++i) {
    ASSERT_TRUE(sender.notify(receiver.id())) << "notification " << i;
  }
  EXPECT_EQ(Readable(receiver, 0), 1);
  receiver.drain();
  EXPECT_EQ(Readable(receiver, 0), 0) << "drain left a notification";
}

// A reader that exits leaves its id in shared memory: notifying it must
// report it gone, through a cached endpoint or a fresh one, and must not
// spoil the sender for the slot's next reader.
// REQ-RT-19
TEST(Wake, ANotificationToADestroyedReceiverReportsItGone) {
  talos::WakeSender cached;
  std::uint64_t gone = 0;
  {
    talos::WakeReceiver receiver;
    gone = receiver.id();
    ASSERT_TRUE(cached.notify(gone));
  }
  EXPECT_FALSE(cached.notify(gone)) << "through the cached endpoint";
  talos::WakeSender fresh;
  EXPECT_FALSE(fresh.notify(gone)) << "through a new endpoint";

  talos::WakeReceiver next;
  EXPECT_NE(next.id(), gone);
  EXPECT_TRUE(cached.notify(next.id()));
  EXPECT_EQ(Readable(next, kHangBoundMs), 1);
}

// Publisher and reader are different processes; the receiver's id is all
// the publisher knows of it.
// REQ-RT-19
TEST(Wake, AnotherProcessWakesAReceiverByItsId) {
  int id_pipe[2];
  ASSERT_EQ(::pipe(id_pipe), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(id_pipe[0]);
    int code = 2;
    try {  // Destroyed before _exit, which would leave macOS's socket file.
      talos::WakeReceiver receiver;
      const std::uint64_t id = receiver.id();
      if (::write(id_pipe[1], &id, sizeof(id)) == sizeof(id)) {
        code = Readable(receiver, kHangBoundMs) == 1 ? 0 : 1;
      }
    } catch (...) {
      code = 3;
    }
    ::_exit(code);
  }
  ::close(id_pipe[1]);
  std::uint64_t id = 0;
  ASSERT_EQ(::read(id_pipe[0], &id, sizeof(id)),
            static_cast<ssize_t>(sizeof(id)));
  ::close(id_pipe[0]);

  talos::WakeSender sender;
  EXPECT_TRUE(sender.notify(id));
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0) << "the child was not woken";
}

// Binds an AF_UNIX datagram socket at `path`, as a macOS receiver binds
// /tmp/talos-wake-<id>; -1 on failure.
int BindAt(const std::string& path) {
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (path.size() >= sizeof(address.sun_path)) return -1;
  std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
  const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
  if (fd < 0) return -1;
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&address),
             sizeof(address)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

bool Exists(const std::string& path) {
  struct stat status {};
  return ::lstat(path.c_str(), &status) == 0;
}

// The inode change time of `path`, the clock the reclaim's age guard reads;
// -1 when it does not exist.
std::int64_t ChangedAt(const std::string& path) {
  struct stat status {};
  if (::lstat(path.c_str(), &status) != 0) return -1;
  return static_cast<std::int64_t>(status.st_ctime);
}

// A private directory, short enough for sun_path on every OS, holding the
// socket file of a receiver-named socket whose process was SIGKILLed: it
// refuses every connect. Removed with its contents on destruction.
struct DeadReceiverFile {
  std::string directory = "/tmp/talos-wake-test-XXXXXX";
  std::string dead;
  bool made = false;

  DeadReceiverFile() {
    if (::mkdtemp(directory.data()) == nullptr) return;
    dead = directory + "/talos-wake-00000000000000d1";
    int ready[2];
    if (::pipe(ready) != 0) return;
    const pid_t child = ::fork();
    if (child == 0) {
      ::close(ready[0]);
      const char bound = BindAt(dead) >= 0 ? 1 : 0;
      (void)::write(ready[1], &bound, 1);
      ::pause();
      ::_exit(0);
    }
    ::close(ready[1]);
    char bound = 0;
    const bool read = ::read(ready[0], &bound, 1) == 1;
    ::close(ready[0]);
    if (child > 0) {
      ::kill(child, SIGKILL);
      int status = 0;
      ::waitpid(child, &status, 0);
    }
    made = read && bound == 1 && Exists(dead);
  }
  ~DeadReceiverFile() {
    if (DIR* entries = ::opendir(directory.c_str())) {
      while (const dirent* entry = ::readdir(entries)) {
        ::unlink((directory + "/" + entry->d_name).c_str());
      }
      ::closedir(entries);
    }
    ::rmdir(directory.c_str());
  }
  DeadReceiverFile(const DeadReceiverFile&) = delete;
  DeadReceiverFile& operator=(const DeadReceiverFile&) = delete;
};

// A process killed with SIGKILL never runs its receiver's destructor, so on
// macOS its socket file stays; a restarted node would add one per crash.
// Once the file is older than the age guard, the reclaim removes it, and
// keeps a live receiver's.
// REQ-RT-19
TEST(Wake, AnOldDeadReceiversSocketFileIsReclaimedAndALiveOnesKept) {
  const DeadReceiverFile files;
  ASSERT_TRUE(files.made) << "could not leave a dead socket at " << files.dead;
  const std::string live = files.directory + "/talos-wake-00000000000000a1";
  const int holder = BindAt(live);
  ASSERT_GE(holder, 0) << live;

  // Both files as old as the guard asks, on the clock it reads.
  const std::int64_t now = std::max(ChangedAt(files.dead), ChangedAt(live)) +
                           talos::kWakeFileReclaimAgeS;
  EXPECT_EQ(talos::ReclaimDeadWakeFiles(files.directory.c_str(), now), 1u);
  EXPECT_FALSE(Exists(files.dead))
      << files.dead << " outlived its killed receiver";
  EXPECT_TRUE(Exists(live)) << live << " was removed while bound";
  ::close(holder);
}

// On macOS bind() creates the socket file before it attaches the socket, and
// a connect in between is refused: a refused connect does not prove a young
// file dead. The reclaim leaves any file younger than the guard, so it
// cannot take a receiver's file in the middle of its bind.
// REQ-RT-19
TEST(Wake, ASocketFileYoungerThanTheGuardIsKeptThoughItRefuses) {
  const DeadReceiverFile files;
  ASSERT_TRUE(files.made) << "could not leave a dead socket at " << files.dead;
  const std::int64_t created = ChangedAt(files.dead);
  EXPECT_EQ(
      talos::ReclaimDeadWakeFiles(files.directory.c_str(),
                                  created + talos::kWakeFileReclaimAgeS - 1),
      0u);
  EXPECT_TRUE(Exists(files.dead))
      << files.dead << " removed " << talos::kWakeFileReclaimAgeS - 1
      << " s after its creation, inside the " << talos::kWakeFileReclaimAgeS
      << " s guard";
}

int g_removed_after_bind = 0;

// Should a file still vanish while its receiver binds (a reclaim that
// passed the age guard against a receiver stalled in bind), the receiver
// notices and binds afresh, so senders always reach it. The seam removes
// the file between the bind and the receiver's check of it. On Linux
// receivers bind no file and the seam never runs; the reachability
// assertions hold there too, and the seam's call count is checked on macOS
// only.
// REQ-RT-19
TEST(Wake, AReceiverWhoseFileVanishesAfterBindEndsUpReachable) {
  g_removed_after_bind = 0;
  talos::detail::after_wake_bind_for_testing = [](const char* path) {
    if (g_removed_after_bind++ == 0) ::unlink(path);
  };
  talos::WakeReceiver receiver;
  talos::detail::after_wake_bind_for_testing = nullptr;
#if !defined(__linux__)
  EXPECT_GE(g_removed_after_bind, 1) << "the seam never ran";
#endif
  talos::WakeSender sender;
  EXPECT_TRUE(sender.notify(receiver.id())) << "the receiver has no address";
  EXPECT_EQ(Readable(receiver, kHangBoundMs), 1);
}

// End to end on the address receivers really use: after a receiver's process
// is killed, its file is left at /tmp/talos-wake-<id> (on Linux there never
// was one), and the reclaim, run past the age guard, removes it. The reclaim
// runs on a private directory the file is moved into, not on /tmp: its "now"
// is the file's change time plus the guard, a clock step that would judge
// every /tmp file as old as that, such as a parallel run's killed receiver
// file before that run looks for it, or a live receiver mid-bind.
// REQ-RT-19
TEST(Wake, AReceiverKilledWithSigkillLeavesNoFileOnceReclaimed) {
  int id_pipe[2];
  ASSERT_EQ(::pipe(id_pipe), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(id_pipe[0]);
    try {
      talos::WakeReceiver receiver;
      const std::uint64_t id = receiver.id();
      (void)::write(id_pipe[1], &id, sizeof(id));
      ::pause();
    } catch (...) {
      // No receiver: write no id, so the parent's read returns short and its
      // ASSERT_EQ on it fails. A forked child must not unwind into gtest.
      ::_exit(4);
    }
    ::_exit(3);
  }
  ::close(id_pipe[1]);
  std::uint64_t id = 0;
  const ssize_t got = ::read(id_pipe[0], &id, sizeof(id));
  ::close(id_pipe[0]);
  ::kill(child, SIGKILL);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_EQ(got, static_cast<ssize_t>(sizeof(id)));

  char name[64];
  std::snprintf(name, sizeof(name), "/tmp/talos-wake-%016llx",
                static_cast<unsigned long long>(id));
#if defined(__linux__)
  EXPECT_FALSE(Exists(name)) << name << " made on Linux";
#else
  ASSERT_TRUE(Exists(name)) << name << " was never made";
  std::string directory = "/tmp/talos-wake-test-XXXXXX";
  ASSERT_NE(::mkdtemp(directory.data()), nullptr);
  const std::string moved = directory + std::strrchr(name, '/');
  ASSERT_EQ(::rename(name, moved.c_str()), 0) << name << " -> " << moved;
  const std::int64_t created = ChangedAt(moved);
  EXPECT_EQ(talos::ReclaimDeadWakeFiles(directory.c_str(),
                                        created + talos::kWakeFileReclaimAgeS),
            1u);
  EXPECT_FALSE(Exists(moved)) << name << " outlived its killed receiver";
  ::unlink(moved.c_str());
  ::rmdir(directory.c_str());
#endif
}

// REQ-RT-20: one shared unconnected datagram WakeSender handles multi-reader
// churn and gone receivers across many rounds without closing, reconnecting, or
// allocating descriptors, and emits nothing to stderr.
TEST(Wake, SharedUnconnectedSenderDeliversAcrossReaderChurnWithoutReopeningFd) {
  int stderr_pipe[2];
  ASSERT_EQ(::pipe(stderr_pipe), 0);
  const int saved_stderr = ::dup(STDERR_FILENO);
  ASSERT_GE(saved_stderr, 0);
  ASSERT_EQ(::dup2(stderr_pipe[1], STDERR_FILENO), STDERR_FILENO);
  ::close(stderr_pipe[1]);
  ASSERT_EQ(::fcntl(stderr_pipe[0], F_SETFL, O_NONBLOCK), 0);

  talos::WakeSender sender;
  EXPECT_FALSE(sender.is_open());
  ASSERT_TRUE(sender.open());
  ASSERT_TRUE(sender.is_open());
  const int shared_fd = sender.fd();
  ASSERT_GE(shared_fd, 0);

  const int expected_next_fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(expected_next_fd, 0);
  ASSERT_EQ(::close(expected_next_fd), 0);

  constexpr std::size_t kReaders = 8;
  constexpr int kRounds = 12;
  for (int round = 0; round < kRounds; ++round) {
    std::vector<talos::WakeReceiver> receivers(kReaders);
    std::vector<std::uint64_t> gone_ids;
    for (std::size_t i = 0; i < kReaders; ++i) {
      const talos::WakeStatus status =
          sender.send(talos::WakeSender::target_for(receivers[i].id()));
      ASSERT_EQ(status.outcome, talos::WakeOutcome::DELIVERED);
      EXPECT_EQ(Readable(receivers[i], kHangBoundMs), 1);
      receivers[i].drain();
    }
    // Destroy half the receivers to simulate rapid reader churn.
    for (std::size_t i = 0; i < kReaders; i += 2) {
      gone_ids.push_back(receivers[i].id());
    }
    for (std::size_t i = 0; i < kReaders; i += 2) {
      receivers[i] = talos::WakeReceiver{};
    }
    for (const std::uint64_t gone : gone_ids) {
      EXPECT_EQ(sender.send(gone).outcome, talos::WakeOutcome::RECEIVER_GONE);
    }
    for (std::size_t i = 0; i < kReaders; ++i) {
      EXPECT_TRUE(sender.notify(receivers[i].id()));
      EXPECT_EQ(Readable(receivers[i], kHangBoundMs), 1);
      receivers[i].drain();
    }
    EXPECT_EQ(sender.fd(), shared_fd);
  }

  const int probe_fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(probe_fd, 0);
  ASSERT_EQ(::close(probe_fd), 0);
  EXPECT_EQ(probe_fd, expected_next_fd);

  std::fflush(stderr);
  ASSERT_EQ(::dup2(saved_stderr, STDERR_FILENO), STDERR_FILENO);
  ::close(saved_stderr);
  char buf[64];
  EXPECT_EQ(::read(stderr_pipe[0], buf, sizeof(buf)), 0);
  ::close(stderr_pipe[0]);
}

// REQ-RT-20: if WakeSender::open() fails (e.g. EMFILE), it degrades
// gracefully, counts subsequent send() calls as FAILED with the latched errno
// without retrying socket()/connect()/close() on the hot path, and writes
// nothing to stderr.
TEST(Wake, OpenFailureDegradesGracefullyWithoutRetryingSocketAllocation) {
  talos::WakeReceiver receiver;
  const int lowest_free = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
  ASSERT_GE(lowest_free, 0);
  ASSERT_EQ(::close(lowest_free), 0);
  rlimit saved{};
  ASSERT_EQ(::getrlimit(RLIMIT_NOFILE, &saved), 0);
  rlimit lowered = saved;
  lowered.rlim_cur = static_cast<rlim_t>(lowest_free);
  ASSERT_EQ(::setrlimit(RLIMIT_NOFILE, &lowered), 0);

  talos::WakeSender sender;
  const bool opened = sender.open();
  ASSERT_EQ(::setrlimit(RLIMIT_NOFILE, &saved), 0);
  EXPECT_FALSE(opened);
  EXPECT_FALSE(sender.is_open());
  EXPECT_EQ(sender.fd(), -1);
  EXPECT_EQ(sender.open_error(), EMFILE);

  // Even after descriptors are available again, send() does not allocate a
  // socket on the RT path once open() failed.
  const talos::WakeStatus status = sender.send(receiver.id());
  EXPECT_EQ(status.outcome, talos::WakeOutcome::FAILED);
  EXPECT_EQ(status.error, EMFILE);
  EXPECT_EQ(sender.fd(), -1);
  EXPECT_EQ(Readable(receiver, 0), 0);
}

}  // namespace
