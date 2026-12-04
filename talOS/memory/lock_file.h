#pragma once

// Lock files beside a shared-memory namespace: each shared-memory name's
// creation lock (ShmNameLock below; talOS/rtms/README.md "Segment lifetime"),
// the registry's writer lock (talOS/introspection/registry.h) and the
// launcher's one-session-per-namespace lock. Each is named after the
// ShmObjectName of what it guards, so TALOS_SHM_NAMESPACE and Bazel's
// TEST_TMPDIR isolate a lock exactly as they isolate its segment. Here, below
// every layer that takes one, so the shared-memory mapping can take one;
// talOS/introspection/lock_file.h re-exports the helpers as talos::introspect.

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace talos::memory {

// Every lock file's mode, whatever the creator's umask: any user that may
// create a topic, register a node or run a launcher can open it. A lock file
// holds no data.
inline constexpr mode_t kLockFileMode = 0666;

// Where lock files live. Under Bazel's TEST_TMPDIR namespace (no
// TALOS_SHM_NAMESPACE, the same precedence as ShmObjectName), the test's own
// temporary directory: it is the namespace, every process in it inherits it,
// and Bazel removes it with the test, so a test run's lock files do not
// accumulate until reboot. Otherwise, on Linux, /dev/shm, beside the segments
// themselves: every process that shares the segments shares the directory (a
// service with systemd's PrivateTmp= has a /tmp of its own, not a /dev/shm),
// and the tmpfs is emptied at boot with them. macOS keeps shared memory in the
// kernel, so there it is /tmp, which launchd daemons and logged-in users share
// and which is emptied at boot; its tmp_cleaner deletes files whose atime,
// mtime and ctime are all older than 3 days, so a lock held longer is touched
// by its holder (TouchLockFile) and every acquisition checks it locked the
// file the path still names (LockFileIsCurrent). /dev/shm and /tmp are sticky
// and world-writable; OpenLockFile is why that is safe.
inline const std::string& LockDirectory() {
  static const std::string directory = [] {
    if (std::getenv("TALOS_SHM_NAMESPACE") == nullptr) {
      if (const char* test = std::getenv("TEST_TMPDIR");
          test != nullptr && *test != '\0') {
        return std::string{test};
      }
    }
#if defined(__linux__)
    struct stat status {};
    if (::stat("/dev/shm", &status) == 0 && S_ISDIR(status.st_mode)) {
      return std::string{"/dev/shm"};
    }
#endif
    return std::string{"/tmp"};
  }();
  return directory;
}

// The lock file of the shared-memory object `mapped` (a ShmObjectName
// result): talos-<mapped name>.lock. No segment name contains '-', so a lock
// file never takes a segment's name in /dev/shm.
inline std::string LockFilePath(std::string_view mapped) {
  while (mapped.starts_with('/')) mapped.remove_prefix(1);
  return LockDirectory() + "/talos-" + std::string{mapped} + ".lock";
}

// Opens a lock file for `access` (O_RDONLY or O_RDWR), creating it when
// absent; -1 with errno set on failure. Linux's fs.protected_regular (on by
// default in most distributions) refuses O_CREAT on an existing file that
// another user owns in a sticky directory, even to root, so an existing file
// is opened without O_CREAT, and a create that loses a race to another
// process opens the winner's file. A file this call creates is given
// kLockFileMode whatever the umask, so every lock file talOS makes is 0666 and
// another user's process can still open it (O_RDWR, for the launcher's fcntl
// lock) and touch it. A file it finds keeps its mode, whoever owns it: one
// another program made, or a hard link planted at the predictable path to a
// file of this user's (whose other name may since have been replaced by
// rename, leaving the link its only one), is not this call's to widen.
inline int OpenLockFile(const std::string& path, int access) {
  for (int attempt = 0; attempt < 100; ++attempt) {
    bool created = false;
    int fd = ::open(path.c_str(), access | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0 && errno == ENOENT) {
      fd = ::open(
          path.c_str(),
          access | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK,
          kLockFileMode);
      // Created by someone else in between, or removed again: open it anew.
      if (fd < 0 && errno == EEXIST) continue;
      created = fd >= 0;
    }
    if (fd < 0) return -1;
    struct stat status {};
    if (::fstat(fd, &status) < 0) {
      const int error = errno;
      ::close(fd);
      errno = error;
      return -1;
    }
    if (!S_ISREG(status.st_mode)) {
      const bool is_dir = S_ISDIR(status.st_mode);
      ::close(fd);
      errno = is_dir ? EISDIR : EINVAL;
      return -1;
    }
    if (created && (status.st_mode & 07777) != kLockFileMode) {
      // Best effort: a mode this cannot fix is reported by whoever it stops.
      (void)::fchmod(fd, kLockFileMode);
    }
    return fd;
  }
  errno = EEXIST;
  return -1;
}

// True while `path` names the file open on `fd`. A lock taken on a file that
// was unlinked meanwhile (by a namespaced launcher session at its end, a /tmp
// cleaner, or by hand) excludes nobody who opens the path anew, so an
// acquirer that finds this false closes the descriptor and acquires again.
inline bool LockFileIsCurrent(int fd, const std::string& path) {
  struct stat held {};
  struct stat named {};
  return ::fstat(fd, &held) == 0 && ::lstat(path.c_str(), &named) == 0 &&
         held.st_dev == named.st_dev && held.st_ino == named.st_ino;
}

// Marks a lock file just used, so a cleaner of unused /tmp files (macOS's
// tmp_cleaner: atime, mtime and ctime all older than 3 days) passes it over
// while it is held. Needs the file's owner or write access, which kLockFileMode
// gives.
inline bool TouchLockFile(int fd) { return ::futimens(fd, nullptr) == 0; }

// "owner uid U, mode 0MMM" of a file, for a diagnostic.
inline std::string DescribeOwner(const struct stat& status) {
  char mode[8];
  std::snprintf(mode, sizeof(mode), "%04o",
                static_cast<unsigned>(status.st_mode & 07777));
  return "owner uid " + std::to_string(status.st_uid) + ", mode " + mode;
}

// How many times ShmNameLock::Acquire retries a name lock another holder has,
// 250 us apart, before it gives up: about a second, a bound for a creator
// stopped (SIGSTOP, a debugger) while it holds the lock.
inline constexpr int kNameLockWaitAttempts = 4000;

// The creation lock of one shared-memory name: flock(2) on
// talos::memory::LockFilePath(mapped), through an open file description of
// its own, so it excludes other threads of this process as well as other
// processes. Close-on-exec; the kernel releases it on close or on the
// holder's death, SIGKILL included, so it never outlives its holder.
// Acquisition locks the file the path names when it returns (one unlinked
// meanwhile, by a /tmp cleaner or a namespaced creator's RemoveFile, is
// locked again by its new name: LockFileIsCurrent) and touches it
// (TouchLockFile). Who takes it and what it guarantees: talOS/rtms/README.md
// "Segment lifetime".
class ShmNameLock {
 public:
  // Waits at most `attempts` retries 250 us apart, calling `on_wait` (tests)
  // before each; throws std::runtime_error naming the lock file when it
  // cannot open it or the lock stays held.
  static ShmNameLock Acquire(const std::string& mapped,
                             int attempts = kNameLockWaitAttempts,
                             void (*on_wait)() = nullptr) {
    const std::string path = talos::memory::LockFilePath(mapped);
    int waits = 0;
    for (;;) {
      const int fd = talos::memory::OpenLockFile(path, O_RDONLY);
      if (fd < 0) {
        throw std::runtime_error("cannot open " + path +
                                 ", the creation lock of shared memory " +
                                 mapped + ": " + std::strerror(errno));
      }
      for (;;) {
        if (::flock(fd, LOCK_EX | LOCK_NB) == 0) break;
        const int error = errno;
        if (error == EINTR) continue;
        if (error == EWOULDBLOCK && waits < attempts) {
          ++waits;
          if (on_wait != nullptr) on_wait();
          SleepRetry();
          continue;
        }
        ::close(fd);
        if (error == EWOULDBLOCK) {
          throw std::runtime_error(
              "the creation lock " + path + " of shared memory " + mapped +
              " is still held after " + std::to_string(waits) +
              " waits of 250 us: a process creating that name is stopped or "
              "stuck (stop it, then retry)");
        }
        throw std::runtime_error("cannot lock " + path +
                                 ", the creation lock of shared memory " +
                                 mapped + ": " + std::strerror(error));
      }
      if (talos::memory::LockFileIsCurrent(fd, path)) {
        (void)talos::memory::TouchLockFile(fd);
        return ShmNameLock{fd, path};
      }
      ::close(fd);
    }
  }

  // Unlinks the lock file while holding it, for a name in a shared-memory
  // namespace (a "/~" ShmObjectName, rarely used again) once nothing is left
  // to guard. A waiter that then wins the unlinked file finds it no longer
  // current and locks the file the path names anew.
  void RemoveFile() noexcept {
    if (fd_ >= 0 && talos::memory::LockFileIsCurrent(fd_, path_)) {
      (void)::unlink(path_.c_str());
    }
  }

  ShmNameLock(ShmNameLock&& other) noexcept
      : fd_{std::exchange(other.fd_, -1)}, path_{std::move(other.path_)} {}
  ShmNameLock& operator=(ShmNameLock&& other) noexcept {
    if (this != &other) {
      release();
      fd_ = std::exchange(other.fd_, -1);
      path_ = std::move(other.path_);
    }
    return *this;
  }
  ShmNameLock(const ShmNameLock&) = delete;
  ShmNameLock& operator=(const ShmNameLock&) = delete;
  ~ShmNameLock() { release(); }

  // The lock file, for a diagnostic.
  const std::string& path() const { return path_; }

 private:
  ShmNameLock(int fd, std::string path) : fd_{fd}, path_{std::move(path)} {}

  void release() noexcept {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

  // One retry interval, 250 us, against an absolute monotonic deadline, so a
  // signal (EINTR) neither shortens nor restarts it.
  static void SleepRetry() noexcept {
    constexpr long kNsPerSecond = 1'000'000'000L;
    const auto now_ns = [] {
      timespec now{};
      ::clock_gettime(CLOCK_MONOTONIC, &now);
      return static_cast<long long>(now.tv_sec) * kNsPerSecond + now.tv_nsec;
    };
    const long long deadline = now_ns() + 250'000;
    for (;;) {
      const long long remaining = deadline - now_ns();
      if (remaining <= 0) return;
      timespec request{static_cast<time_t>(remaining / kNsPerSecond),
                       static_cast<long>(remaining % kNsPerSecond)};
      if (::nanosleep(&request, nullptr) == 0 || errno != EINTR) return;
    }
  }

  int fd_{-1};
  std::string path_;
};

}  // namespace talos::memory
