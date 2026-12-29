#pragma once

// Lock files beside a shared-memory namespace: each shared-memory name's
// creation lock (ShmNameLock below; talOS/rtms/README.md "Segment lifetime"),
// the registry's writer lock (talOS/introspection/registry.h) and the
// launcher's one-session-per-namespace lock. Each is named after the
// ShmObjectName of what it guards, so TALOS_SHM_NAMESPACE and Bazel's
// TEST_TMPDIR isolate a lock exactly as they isolate its segment. Here, below
// every layer that takes one, so the shared-memory mapping can take one;
// talOS/introspection/lock_file.h re-exports the helpers as talos::introspect.

#include <sys/stat.h>

#include <string>
#include <string_view>
#include <utility>

namespace talos::memory {

#if defined(_WIN32)
inline constexpr int kLockFileMode = 0666;
#else
// Every lock file's mode, whatever the creator's umask: any user that may
// create a topic, register a node or run a launcher can open it. A lock file
// holds no data.
inline constexpr mode_t kLockFileMode = 0666;
#endif

// Where lock files live (TEST_TMPDIR when TALOS_SHM_NAMESPACE is unset, else
// /dev/shm on Linux, /tmp on macOS, or GetTempPathA on Windows).
const std::string& LockDirectory();

// The lock file of the shared-memory object `mapped` (a ShmObjectName
// result): talos-<mapped name>.lock.
std::string LockFilePath(std::string_view mapped);

// Exclusive advisory lock on an open lock-file descriptor. Returns 0 on
// success, or -1 with errno set (EWOULDBLOCK when contended and non_blocking).
int LockFileExclusive(int fd, bool non_blocking) noexcept;

// Opens a lock file for `access` (O_RDONLY or O_RDWR), creating it when
// absent; -1 with errno set on failure.
int OpenLockFile(const std::string& path, int access);

// True while `path` names the file open on `fd`.
bool LockFileIsCurrent(int fd, const std::string& path);

// Marks a lock file just used so cleaners (e.g. macOS tmp_cleaner) pass over
// it while held.
bool TouchLockFile(int fd);

// "owner uid U, mode 0MMM" of a file, for a diagnostic.
#if defined(_WIN32)
std::string DescribeOwner(const struct _stat& status);
#else
std::string DescribeOwner(const struct stat& status);
#endif

// How many times ShmNameLock::Acquire retries a name lock another holder has,
// 250 us apart, before it gives up: about a second, a bound for a creator
// stopped (SIGSTOP, a debugger) while it holds the lock.
inline constexpr int kNameLockWaitAttempts = 4000;

// The creation lock of one shared-memory name on
// talos::memory::LockFilePath(mapped), through an open file description of
// its own, so it excludes other threads of this process as well as other
// processes. Close-on-exec; released by the kernel on close or process exit.
class ShmNameLock {
 public:
  // Waits at most `attempts` retries 250 us apart, calling `on_wait` (tests)
  // before each; throws std::runtime_error naming the lock file when it
  // cannot open it or the lock stays held.
  static ShmNameLock Acquire(const std::string& mapped,
                             int attempts = kNameLockWaitAttempts,
                             void (*on_wait)() = nullptr);

  // Unlinks the lock file while holding it, for a name in a shared-memory
  // namespace (a "/~" ShmObjectName, rarely used again) once nothing is left
  // to guard.
  void RemoveFile() noexcept;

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

  static void CloseFd(int fd) noexcept;
  static void SleepRetry() noexcept;

  void release() noexcept {
    if (fd_ >= 0) CloseFd(fd_);
    fd_ = -1;
  }

  int fd_{-1};
  std::string path_;
};

}  // namespace talos::memory
