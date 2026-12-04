#pragma once

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>

#include "talOS/events/session_manifest.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/memory/shared_memory_ptr.h"

namespace talos::launcher {

// The logical name the session lock is keyed by. Never a segment: the lock is
// a regular file named after its ShmObjectName (introspect::LockFilePath).
inline constexpr std::string_view kSessionLockName = "/talos_session";

// How often a running launcher refreshes the lock files it holds
// (SessionLock::Refresh, SessionDirectoryLock::Refresh): far inside macOS
// clean-tmps' 3 unused days and systemd-tmpfiles' 10 for /tmp.
inline constexpr std::chrono::hours kLockFileRefresh{1};

// One launcher session per shared-memory namespace. A session owner replaces
// every declared topic's segment at startup and unlinks them at its end
// (RTMSOptions::session_owner), so a second launcher in the same namespace --
// a hand-run run.sh beside the boot service -- would unlink a running
// session's topics; that session's later restarts would attach to segments
// its other nodes no longer share. So a launch that starts nodes holds this
// for its lifetime, and a second one is refused, naming the holder.
//
// The namespace is ShmObjectName's (TALOS_SHM_NAMESPACE, else Bazel's
// TEST_TMPDIR, else the ordinary names), so concurrent test runs and sessions
// in their own namespaces do not exclude one another.
//
// A POSIX record lock (fcntl F_SETLK), not flock: F_GETLK reports the
// holder's pid, and a forked child -- a node, its guardian -- never inherits
// it, so a launcher's orphaned nodes cannot keep it held. The kernel releases
// it when the launcher exits or is killed. Record locks belong to the
// process, so the launcher opens this file nowhere else.
class SessionLock {
 public:
  // Takes the lock, or returns nullopt with `error` saying who holds it.
  // Locking an existing lock file allocates nothing on disk; creating one
  // does. When `no_room` is given, it is set to whether the failure was that
  // the path named no file and its filesystem had no room to create one
  // (ENOSPC, EDQUOT): macOS keeps the file in /tmp, emptied at boot, on the
  // same container as a log root, so a full log disk can refuse the first
  // launch after a reboot. No launcher holds the lock a new one would take
  // then.
  static std::optional<SessionLock> Acquire(std::string& error,
                                            bool* no_room = nullptr) {
    const std::string path =
        introspect::LockFilePath(ShmObjectName(kSessionLockName));
    if (no_room != nullptr) *no_room = false;
    // A lock taken on a file unlinked meanwhile (a /tmp cleaner, by hand)
    // excludes nobody who opens the path anew: take it again on the file the
    // path names.
    for (int attempt = 0; attempt < 10; ++attempt) {
      auto lock = AcquireOnce(path, error, no_room);
      if (!lock || introspect::LockFileIsCurrent(lock->fd_, path)) return lock;
    }
    error = "cannot lock the session lock " + path +
            ": it was removed every time it was locked";
    return std::nullopt;
  }

  // Keeps the held lock file from looking unused (introspect::TouchLockFile),
  // so a cleaner of old /tmp files does not delete it under a long session.
  // False when the path no longer names the locked file: a second launcher
  // could then start in this namespace. Call it at least daily.
  bool Refresh() const {
    introspect::TouchLockFile(fd_);
    return introspect::LockFileIsCurrent(fd_, path_);
  }

  ~SessionLock() {
    if (fd_ >= 0) ::close(fd_);
  }

  SessionLock(const SessionLock&) = delete;
  SessionLock& operator=(const SessionLock&) = delete;
  SessionLock(SessionLock&& other) noexcept
      : fd_{std::exchange(other.fd_, -1)}, path_{std::move(other.path_)} {}
  SessionLock& operator=(SessionLock&& other) noexcept {
    if (this != &other) {
      if (fd_ >= 0) ::close(fd_);
      fd_ = std::exchange(other.fd_, -1);
      path_ = std::move(other.path_);
    }
    return *this;
  }

  const std::string& path() const { return path_; }

 private:
  SessionLock(int fd, std::string path) : fd_{fd}, path_{std::move(path)} {}

  static std::optional<SessionLock> AcquireOnce(const std::string& path,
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
    for (int attempt = 0; attempt < 10; ++attempt) {
      struct flock whole = Whole(F_WRLCK);
      if (::fcntl(fd, F_SETLK, &whole) == 0) return SessionLock{fd, path};
      if (errno == EINTR) continue;
      if (errno != EACCES && errno != EAGAIN) {
        error = "cannot lock the session lock " + path + ": " +
                std::strerror(errno);
        ::close(fd);
        return std::nullopt;
      }
      struct flock holder = Whole(F_WRLCK);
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

  static struct flock Whole(int type) {
    struct flock lock {};
    lock.l_type = static_cast<decltype(lock.l_type)>(type);
    lock.l_whence = SEEK_SET;
    lock.l_start = 0;
    lock.l_len = 0;  // To the end of the file, however long it grows.
    return lock;
  }

  int fd_{-1};
  std::string path_;
};

// The file in a session directory whose lock the launch writing that
// directory holds while it runs (SessionDirectoryLock).
inline constexpr std::string_view kSessionDirectoryLockFile = "session.lock";

// The files a launch writes once in its session directory and may not write
// again for days, which SessionDirectoryLock::Refresh touches. graph.json
// (launcher.cc) and the declared graph (DeclaredGraphPath) have no constant
// of their own; launcher_test holds both names to what a launch writes.
inline constexpr std::string_view kSessionQuietFiles[] = {
    event::session_manifest::kFileName, "graph.json", "declared_graph.json",
    kRetentionRecordFile};

// flock(2), or what a test puts in its place
// (LauncherOptions::lock_session_directory).
using FlockFunction = std::function<int(int fd, int operation)>;

// Whether a flock(2) failure with `code` says the filesystem itself takes no
// advisory locks: filesystems without flock such as macOS's msdos and exFAT
// (ENOTSUP, EOPNOTSUPP), and other refusals of the call itself (EINVAL,
// ENOSYS). Excludes ENOLCK, which signals an unavailable lock service (e.g. a
// network lock daemon that is down or out of locks on a filesystem where
// another namespace may hold a running session's lock). Whether a log root
// takes no locks or has an unavailable lock service is decided by
// ProbeLogRootLocks.
inline bool FlockUnsupported(int code) {
  return code == ENOTSUP || code == EOPNOTSUPP || code == EINVAL ||
         code == ENOSYS;
}

// Calls `lock(fd, operation)`, retrying EINTR up to 100 times and reporting
// the final errno in `code` (0 on success).
inline int FlockRetryEintr(const FlockFunction& lock, int fd, int operation,
                           int& code) {
  int result = -1;
  code = 0;
  for (int attempt = 0; attempt < 100; ++attempt) {
    errno = 0;
    result = lock(fd, operation);
    code = errno;
    if (result == 0 || code != EINTR) break;
  }
  return result;
}

// The file in a log root that ProbeLogRootLocks locks. Not a directory, so
// retention never takes it for a session.
inline constexpr std::string_view kLockProbeFile = ".talos-lock-probe";

// What probing the log root's kLockProbeFile reported about advisory locks.
enum class LogRootLocks {
  kSupported,    // The probe locked (or could not be opened: fail closed).
  kUnsupported,  // FlockUnsupported (EOPNOTSUPP, ENOTSUP, EINVAL, ENOSYS).
  kUnavailable,  // ENOLCK: lock service unavailable (e.g. lock daemon down).
};

// Probes the filesystem holding the log root `root` by taking a shared,
// nonblocking flock on its kLockProbeFile (created when absent). Retention and
// the session directory's creation each decide once, by this probe, and act
// unlocked only on its word: a flock elsewhere failing on a root whose probe
// locked is a refusal of that call, which proves no launch's lock absent.
// Returns kSupported when the probe file cannot be opened: what cannot be
// probed is not taken for a root without locks. Returns kUnavailable on ENOLCK
// so retention refuses to delete any session rather than treating the root as
// lockless (REQ-OPS-11).
inline LogRootLocks ProbeLogRootLocks(const std::filesystem::path& root,
                                      const FlockFunction& lock = ::flock) {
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

// Whether the filesystem holding the log root `root` takes no advisory locks
// (ProbeLogRootLocks == kUnsupported; never true for ENOLCK).
inline bool LogRootTakesNoLocks(const std::filesystem::path& root,
                                const FlockFunction& lock = ::flock) {
  return ProbeLogRootLocks(root, lock) == LogRootLocks::kUnsupported;
}

// Whether a session directory's launch is still running, read from the
// directory itself. SessionLock is per shared-memory namespace, and launches
// in different namespaces (a simulation beside a deployed or bench session,
// two developers' simulations) may write one log root, so holding it says
// nothing about another namespace's sessions there. Every launch holds an
// exclusive flock(2) on its session directory's kSessionDirectoryLockFile
// from before the directory holds anything until the launch ends, and
// retention (launcher_retention.cc) removes a directory only while it holds
// that lock itself.
//
// flock, not a record lock: it belongs to the open file description, so a
// probe from another descriptor conflicts with it even in the holder's own
// process, and closing some other descriptor of the file does not drop it.
// Every exclusive lock is taken on a descriptor open for reading and
// writing (nothing is written): NFSv4 is reported to refuse an exclusive
// flock on a read-only one with EBADF (not reproduced: no NFS on the test
// hosts). The shared locks (Held, LogRootTakesNoLocks) need only reading.
// The file's mode, kLockFileMode, lets any user open it so.
//
// The descriptor is close-on-exec (introspect::OpenLockFile) and a node's
// guardian closes every descriptor, so only the launcher holds it: the
// kernel releases it when the launcher exits or is killed, and nothing the
// launcher started (whose guardian SIGKILLs its process group when the
// launcher dies) or a helper such a process daemonized keeps a dead session
// from being removed.
class SessionDirectoryLock {
 public:
  // Creates a directory and its parents, setting the error when it cannot
  // (LauncherOptions::create_session_directory).
  using CreateDirectory =
      std::function<void(const std::filesystem::path&, std::error_code&)>;

  // Creates `dir` with `create` (nothing when it exists) and takes its lock
  // with `lock`, or returns nullopt with `error` set: create's error, the
  // lock file's open error, or std::errc::device_or_resource_busy when
  // another launch (one given the same --session-id) holds it. When flock
  // fails as FlockUnsupported and the log root's probe
  // (LogRootTakesNoLocks on `dir`'s parent) says it takes no advisory locks,
  // it returns one that holds none (held() false) with `error` set to
  // flock's error: the directory is then protected only from launches in its
  // own shared-memory namespace, as before launches locked it, and a launch
  // runs rather than being refused for its log root. When the probe locked,
  // that failure is one call's, and it tries again, returning nullopt with
  // that error once its attempts are spent. Retention removing `dir`
  // meanwhile holds the lock and moves `dir` away before removing it, so an
  // attempt that finds the lock held, or that locked a file the path no
  // longer names, creates `dir` again and retries: when this returns the
  // lock, `dir` is the directory the launch writes, and no retention can
  // remove it while the lock is held.
  static std::optional<SessionDirectoryLock> Create(
      const std::filesystem::path& dir, const CreateDirectory& create,
      std::error_code& error, const FlockFunction& lock = ::flock) {
    const std::string path = (dir / kSessionDirectoryLockFile).string();
    constexpr int kAttempts = 100;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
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
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
        continue;
      }
      if (code == ENOLCK) {
        error = {code, std::generic_category()};
        if (ProbeLogRootLocks(dir.parent_path(), lock) ==
            LogRootLocks::kUnavailable) {
          return SessionDirectoryLock{-1, path};
        }
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
        continue;
      }
      if (code != EWOULDBLOCK && code != EINTR) {
        error = {code, std::generic_category()};
        return std::nullopt;
      }
      // Retention holds it for the instant it takes to move `dir` away.
      error = std::make_error_code(std::errc::device_or_resource_busy);
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    if (!error) {
      error = std::make_error_code(std::errc::device_or_resource_busy);
    }
    return std::nullopt;
  }

  // Whether a launch (or a retention removing it) holds `dir`'s lock now.
  // False only when `dir` holds no lock file (ENOENT or ENOTDIR — a launch
  // holds one from before its directory holds anything), when flock succeeds,
  // or on a root without advisory locks (`root_takes_no_locks`,
  // LogRootTakesNoLocks) when flock fails as FlockUnsupported. Any other open
  // failure (EACCES, EMFILE, ELOOP, ...) or flock refusal (after retrying
  // EINTR) cannot prove the lock absent, and fails closed (counts as held).
  // ENOLCK always counts as held. Creates nothing.
  static bool Held(const std::filesystem::path& dir, bool root_takes_no_locks,
                   const FlockFunction& lock = ::flock) {
    int fd = -1;
    for (int attempt = 0; attempt < 100; ++attempt) {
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

  // Takes `dir`'s lock to remove `dir`, creating the lock file when it is
  // absent (a session recorded before launches held one). Returns nullopt
  // with `held` set when a launch, or another retention, holds it or `dir`
  // has become another directory meanwhile; with `error` set when the lock
  // file cannot be opened or `dir` is gone. On a root without advisory
  // locks (`root_takes_no_locks`, LogRootTakesNoLocks), a flock failing as
  // FlockUnsupported returns one that holds none, as no launch there can
  // hold one either; on any other root that failure is one call's, which
  // proves no launch's lock absent: nullopt with `error` set to it.
  static std::optional<SessionDirectoryLock> TakeIdle(
      const std::filesystem::path& dir, bool root_takes_no_locks, bool& held,
      std::error_code& error, const FlockFunction& lock = ::flock) {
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
      if (FlockUnsupported(code) && root_takes_no_locks)
        return SessionDirectoryLock{-1, path};
      held = code == EWOULDBLOCK;
      if (!held) error = {code, std::generic_category()};
      return std::nullopt;
    }
    if (!introspect::LockFileIsCurrent(fd, path)) {
      ::close(fd);
      struct stat named {};
      held = ::lstat(path.c_str(), &named) == 0;
      if (!held)
        error = std::make_error_code(std::errc::no_such_file_or_directory);
      return std::nullopt;
    }
    return SessionDirectoryLock{fd, path};
  }

  // What Refresh found.
  enum class Refreshed {
    kHeld,     // The path names the locked file.
    kRetaken,  // It did not; the file it names now is locked instead.
    kLost,     // It did not, and the file it names cannot be locked now.
    kNone,     // No lock is held (a filesystem without advisory locks).
    kTaken,    // None was held; the file the path names is locked now.
  };

  // Keeps the held lock file from looking unused, so a cleaner of old /tmp
  // files (the default log root is /tmp/talos_logs) does not delete it under
  // a long session: retention would then find no lock file, create one, take
  // it and remove the running session. The touch is one futimens(2) on the
  // open descriptor (introspect::TouchLockFile), an update of the inode's
  // times that writes and syncs nothing itself; the check is an fstat and an
  // lstat of the path. Call it at least daily (kLockFileRefresh).
  //
  // When the path no longer names the locked file (removed by hand, or by a
  // cleaner before a refresh), a retention could take the directory from the
  // removal on, and nothing can close that window after the fact. Locking
  // the file the path names now, as Create does (creating it, never the
  // directory), adds none: a retention and this both flock that one inode, so
  // either this takes it first (kRetaken: every later retention finds it
  // held) or a retention holds it and is moving the directory away, or has
  // (kLost). A later refresh tries again.
  //
  // One that holds no lock (Create found its flock and the root's probe both
  // failing as FlockUnsupported) tries the same lock at every refresh: the
  // failure may have been one lock-daemon hiccup on a root whose locks work,
  // and unlocked, a retention whose probe locks once the daemon answers
  // again would take and remove the running session. kTaken once it locks;
  // kNone while it cannot (a root that takes no locks).
  //
  // It also touches the files a launch writes once and may not write again
  // for days (TouchQuietFiles), with the same cleaner in mind: a quiet
  // session's manifest, its graphs and its retention record. One that is absent
  // stays absent: the touch is a utimensat(2) of the path, never a create.
  Refreshed Refresh(const FlockFunction& lock = ::flock) {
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

  const std::string& path() const { return path_; }

  // False for one Create or TakeIdle returned on a filesystem without
  // advisory locks.
  bool held() const { return fd_ >= 0; }

  ~SessionDirectoryLock() {
    if (fd_ >= 0) ::close(fd_);
  }

  SessionDirectoryLock(const SessionDirectoryLock&) = delete;
  SessionDirectoryLock& operator=(const SessionDirectoryLock&) = delete;
  SessionDirectoryLock(SessionDirectoryLock&& other) noexcept
      : fd_{std::exchange(other.fd_, -1)}, path_{std::move(other.path_)} {}
  SessionDirectoryLock& operator=(SessionDirectoryLock&& other) noexcept {
    if (this != &other) {
      if (fd_ >= 0) ::close(fd_);
      fd_ = std::exchange(other.fd_, -1);
      path_ = std::move(other.path_);
    }
    return *this;
  }

 private:
  SessionDirectoryLock(int fd, std::string path)
      : fd_{fd}, path_{std::move(path)} {}

  void TouchQuietFiles() const {
    const std::filesystem::path dir =
        std::filesystem::path{path_}.parent_path();
    for (const std::string_view name : kSessionQuietFiles)
      ::utimensat(AT_FDCWD, (dir / name).c_str(), nullptr, AT_SYMLINK_NOFOLLOW);
  }

  // The file path_ names, opened (created when absent, never its directory)
  // and exclusively locked; -1 when it cannot be. Retries briefly on
  // EWOULDBLOCK or a replaced inode so a concurrent SessionDirectoryLock::Held
  // shared-lock probe landing between open and flock does not look like a lost
  // lock, for about 10 ms at most when every call answers (a running
  // session's refresh is on its session file thread; a refused launch's, on
  // its loop).
  int TakeCurrent(const FlockFunction& lock) const {
    constexpr int kAttempts = 10;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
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
      if (attempt + 1 < kAttempts) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
      }
    }
    return -1;
  }

  int fd_{-1};
  std::string path_;
};

}  // namespace talos::launcher
