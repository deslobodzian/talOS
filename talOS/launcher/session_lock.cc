#include "talOS/launcher/session_lock.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>
#include <utility>

#include "talOS/introspection/lock_file.h"
#include "talOS/memory/shared_memory_ptr.h"

namespace talos::launcher {
namespace {

constexpr int kSessionLockAttempts = 10;
constexpr int kEintrRetryAttempts = 100;
constexpr int kDirectoryCreateAttempts = 100;
constexpr int kTakeCurrentAttempts = 10;
constexpr std::chrono::milliseconds kRetryDelayMs{1};

struct flock WholeFileLock(int type) {
  struct flock lock {};
  lock.l_type = static_cast<decltype(lock.l_type)>(type);
  lock.l_whence = SEEK_SET;
  lock.l_start = 0;
  lock.l_len = 0;  // To the end of the file, however long it grows.
  return lock;
}

}  // namespace

std::optional<SessionLock> SessionLock::Acquire(std::string& error,
                                                bool* no_room) {
  const std::string path =
      introspect::LockFilePath(ShmObjectName(kSessionLockName));
  if (no_room != nullptr) *no_room = false;
  // A lock taken on a file unlinked meanwhile (a /tmp cleaner, by hand)
  // excludes nobody who opens the path anew: take it again on the file the
  // path names.
  for (int attempt = 0; attempt < kSessionLockAttempts; ++attempt) {
    auto lock = AcquireOnce(path, error, no_room);
    if (!lock || introspect::LockFileIsCurrent(lock->fd_, path)) return lock;
  }
  error = "cannot lock the session lock " + path +
          ": it was removed every time it was locked";
  return std::nullopt;
}

bool SessionLock::Refresh() const {
  introspect::TouchLockFile(fd_);
  return introspect::LockFileIsCurrent(fd_, path_);
}

SessionLock::~SessionLock() {
  if (fd_ >= 0) ::close(fd_);
}

SessionLock::SessionLock(SessionLock&& other) noexcept
    : fd_{std::exchange(other.fd_, -1)}, path_{std::move(other.path_)} {}

SessionLock& SessionLock::operator=(SessionLock&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) ::close(fd_);
    fd_ = std::exchange(other.fd_, -1);
    path_ = std::move(other.path_);
  }
  return *this;
}

SessionLock::SessionLock(int fd, std::string path)
    : fd_{fd}, path_{std::move(path)} {}

std::optional<SessionLock> SessionLock::AcquireOnce(const std::string& path,
                                                    std::string& error,
                                                    bool* no_room) {
  const int fd = introspect::OpenLockFile(path, O_RDWR);
  if (fd < 0) {
    const int open_error = errno;
    // OpenLockFile opens an existing file without O_CREAT, so only its
    // create of an absent one runs out of room.
    if (no_room != nullptr) {
      *no_room = open_error == ENOSPC || open_error == EDQUOT;
    }
    struct stat status {};
    error = "cannot open the session lock " + path + ": " +
            std::strerror(open_error);
    if (::stat(path.c_str(), &status) == 0) {
      error += " (" + introspect::DescribeOwner(status) +
               "); remove it as its owner or root";
    }
    return std::nullopt;
  }
  // A holder that exits between the refused set and the query leaves no
  // lock to report, so the set is tried again.
  for (int attempt = 0; attempt < kSessionLockAttempts; ++attempt) {
    struct flock whole = WholeFileLock(F_WRLCK);
    if (::fcntl(fd, F_SETLK, &whole) == 0) return SessionLock{fd, path};
    if (errno == EINTR) continue;
    if (errno != EACCES && errno != EAGAIN) {
      error =
          "cannot lock the session lock " + path + ": " + std::strerror(errno);
      ::close(fd);
      return std::nullopt;
    }
    struct flock holder = WholeFileLock(F_WRLCK);
    if (::fcntl(fd, F_GETLK, &holder) == 0 && holder.l_type != F_UNLCK) {
      error = "another launcher (pid " + std::to_string(holder.l_pid) +
              ") is running a session in this shared-memory namespace (" +
              path +
              "); starting a second would remove its topics. Stop it first "
              "(the boot service: systemctl stop talos on Linux, launchctl "
              "bootout system/org.talos.robot on macOS)";
      ::close(fd);
      return std::nullopt;
    }
  }
  error = "cannot lock the session lock " + path;
  ::close(fd);
  return std::nullopt;
}

bool FlockUnsupported(int code) {
  return code == ENOTSUP || code == EOPNOTSUPP || code == EINVAL ||
         code == ENOSYS;
}

int FlockRetryEintr(const FlockFunction& lock, int fd, int operation,
                    int& code) {
  int result = -1;
  code = 0;
  for (int attempt = 0; attempt < kEintrRetryAttempts; ++attempt) {
    errno = 0;
    result = lock(fd, operation);
    code = errno;
    if (result == 0 || code != EINTR) break;
  }
  return result;
}

LogRootLocks ProbeLogRootLocks(const std::filesystem::path& root,
                               const FlockFunction& lock) {
  const int fd =
      introspect::OpenLockFile((root / kLockProbeFile).string(), O_RDONLY);
  if (fd < 0) return LogRootLocks::kSupported;
  int code = 0;
  const bool refused = FlockRetryEintr(lock, fd, LOCK_SH | LOCK_NB, code) != 0;
  ::close(fd);
  if (!refused) return LogRootLocks::kSupported;
  if (code == ENOLCK) return LogRootLocks::kUnavailable;
  if (FlockUnsupported(code)) return LogRootLocks::kUnsupported;
  return LogRootLocks::kSupported;
}

bool LogRootTakesNoLocks(const std::filesystem::path& root,
                         const FlockFunction& lock) {
  return ProbeLogRootLocks(root, lock) == LogRootLocks::kUnsupported;
}

std::optional<SessionDirectoryLock> SessionDirectoryLock::Create(
    const std::filesystem::path& dir, const CreateDirectory& create,
    std::error_code& error, const FlockFunction& lock) {
  const std::string path = (dir / kSessionDirectoryLockFile).string();
  for (int attempt = 0; attempt < kDirectoryCreateAttempts; ++attempt) {
    error.clear();
    create(dir, error);
    if (error) return std::nullopt;
    const int fd = introspect::OpenLockFile(path, O_RDWR);
    if (fd < 0) {
      error = {errno, std::generic_category()};
      // Moved away by retention since it was created: create it again.
      if (errno == ENOENT) continue;
      return std::nullopt;
    }
    int code = 0;
    if (FlockRetryEintr(lock, fd, LOCK_EX | LOCK_NB, code) == 0) {
      if (introspect::LockFileIsCurrent(fd, path)) {
        return SessionDirectoryLock{fd, path};
      }
      ::close(fd);
      error = std::make_error_code(std::errc::device_or_resource_busy);
      continue;
    }
    ::close(fd);
    if (FlockUnsupported(code)) {
      error = {code, std::generic_category()};
      if (LogRootTakesNoLocks(dir.parent_path(), lock)) {
        return SessionDirectoryLock{-1, path};
      }
      std::this_thread::sleep_for(kRetryDelayMs);
      continue;
    }
    if (code == ENOLCK) {
      error = {code, std::generic_category()};
      if (ProbeLogRootLocks(dir.parent_path(), lock) ==
          LogRootLocks::kUnavailable) {
        return SessionDirectoryLock{-1, path};
      }
      std::this_thread::sleep_for(kRetryDelayMs);
      continue;
    }
    if (code != EWOULDBLOCK && code != EINTR) {
      error = {code, std::generic_category()};
      return std::nullopt;
    }
    // Retention holds it for the instant it takes to move `dir` away.
    error = std::make_error_code(std::errc::device_or_resource_busy);
    std::this_thread::sleep_for(kRetryDelayMs);
  }
  if (!error) {
    error = std::make_error_code(std::errc::device_or_resource_busy);
  }
  return std::nullopt;
}

bool SessionDirectoryLock::Held(const std::filesystem::path& dir,
                                bool root_takes_no_locks,
                                const FlockFunction& lock) {
  int fd = -1;
  for (int attempt = 0; attempt < kEintrRetryAttempts; ++attempt) {
    fd = ::open((dir / kSessionDirectoryLockFile).c_str(),
                O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd >= 0 || errno != EINTR) break;
  }
  if (fd < 0) return errno != ENOENT && errno != ENOTDIR;
  int code = 0;
  const int result = FlockRetryEintr(lock, fd, LOCK_SH | LOCK_NB, code);
  ::close(fd);
  if (result == 0) return false;
  if (FlockUnsupported(code) && root_takes_no_locks) return false;
  return true;
}

std::optional<SessionDirectoryLock> SessionDirectoryLock::TakeIdle(
    const std::filesystem::path& dir, bool root_takes_no_locks, bool& held,
    std::error_code& error, const FlockFunction& lock) {
  held = false;
  const std::string path = (dir / kSessionDirectoryLockFile).string();
  const int fd = introspect::OpenLockFile(path, O_RDWR);
  if (fd < 0) {
    error = {errno, std::generic_category()};
    return std::nullopt;
  }
  int code = 0;
  if (FlockRetryEintr(lock, fd, LOCK_EX | LOCK_NB, code) != 0) {
    ::close(fd);
    if (FlockUnsupported(code) && root_takes_no_locks) {
      return SessionDirectoryLock{-1, path};
    }
    held = code == EWOULDBLOCK;
    if (!held) error = {code, std::generic_category()};
    return std::nullopt;
  }
  if (!introspect::LockFileIsCurrent(fd, path)) {
    ::close(fd);
    struct stat named {};
    held = ::lstat(path.c_str(), &named) == 0;
    if (!held) {
      error = std::make_error_code(std::errc::no_such_file_or_directory);
    }
    return std::nullopt;
  }
  return SessionDirectoryLock{fd, path};
}

SessionDirectoryLock::Refreshed SessionDirectoryLock::Refresh(
    const FlockFunction& lock) {
  TouchQuietFiles();
  if (fd_ < 0) {
    const int fd = TakeCurrent(lock);
    if (fd < 0) return Refreshed::kNone;
    fd_ = fd;
    introspect::TouchLockFile(fd_);
    return Refreshed::kTaken;
  }
  introspect::TouchLockFile(fd_);
  if (introspect::LockFileIsCurrent(fd_, path_)) return Refreshed::kHeld;
  const int fd = TakeCurrent(lock);
  if (fd < 0) return Refreshed::kLost;
  // The old lock is on a file nobody can open by its path any more.
  ::close(std::exchange(fd_, fd));
  return Refreshed::kRetaken;
}

SessionDirectoryLock::~SessionDirectoryLock() {
  if (fd_ >= 0) ::close(fd_);
}

SessionDirectoryLock::SessionDirectoryLock(
    SessionDirectoryLock&& other) noexcept
    : fd_{std::exchange(other.fd_, -1)}, path_{std::move(other.path_)} {}

SessionDirectoryLock& SessionDirectoryLock::operator=(
    SessionDirectoryLock&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) ::close(fd_);
    fd_ = std::exchange(other.fd_, -1);
    path_ = std::move(other.path_);
  }
  return *this;
}

SessionDirectoryLock::SessionDirectoryLock(int fd, std::string path)
    : fd_{fd}, path_{std::move(path)} {}

void SessionDirectoryLock::TouchQuietFiles() const {
  const std::filesystem::path dir = std::filesystem::path{path_}.parent_path();
  for (const std::string_view name : kSessionQuietFiles) {
    ::utimensat(AT_FDCWD, (dir / name).c_str(), nullptr, AT_SYMLINK_NOFOLLOW);
  }
}

// The file path_ names, opened (created when absent, never its directory)
// and exclusively locked; -1 when it cannot be. Retries briefly on
// EWOULDBLOCK or a replaced inode so a concurrent SessionDirectoryLock::Held
// shared-lock probe landing between open and flock does not look like a lost
// lock, for about 10 ms at most when every call answers (a running
// session's refresh is on its session file thread; a refused launch's, on
// its loop).
int SessionDirectoryLock::TakeCurrent(const FlockFunction& lock) const {
  for (int attempt = 0; attempt < kTakeCurrentAttempts; ++attempt) {
    const int fd = introspect::OpenLockFile(path_, O_RDWR);
    if (fd < 0) return -1;
    int code = 0;
    if (FlockRetryEintr(lock, fd, LOCK_EX | LOCK_NB, code) == 0) {
      if (introspect::LockFileIsCurrent(fd, path_)) return fd;
      ::close(fd);
      continue;
    }
    ::close(fd);
    if (code != EWOULDBLOCK) return -1;
    if (attempt + 1 < kTakeCurrentAttempts) {
      std::this_thread::sleep_for(kRetryDelayMs);
    }
  }
  return -1;
}

}  // namespace talos::launcher
