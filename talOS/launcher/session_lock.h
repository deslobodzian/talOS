#pragma once

#ifndef _WIN32
#include <sys/file.h>
#endif

#include <chrono>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

#include "talOS/events/session_manifest.h"
#include "talOS/launcher/session_retention.h"

namespace talos::launcher {

#ifdef _WIN32
inline constexpr int LOCK_SH = 1;
inline constexpr int LOCK_EX = 2;
inline constexpr int LOCK_NB = 4;
inline constexpr int LOCK_UN = 8;

int DefaultFlock(int fd, int operation);
#else
inline int DefaultFlock(int fd, int operation) {
  return ::flock(fd, operation);
}
#endif

// Logical name keying the per-namespace session lock file
// (introspect::LockFilePath).
inline constexpr std::string_view kSessionLockName = "/talos_session";

// Refresh interval keeping lock files fresh under /tmp cleaners (macOS 3d,
// systemd-tmpfiles 10d).
inline constexpr std::chrono::hours kLockFileRefresh{1};

// Exclusive per-shared-memory-namespace launcher lock preventing two launches
// from unlinking each other's session-owned RTMS segments. Uses a POSIX record
// lock (fcntl F_SETLK) so F_GETLK reports the holder pid and forked children
// never inherit it; the launcher must not open this file elsewhere (closing
// any fd in the process drops record locks).
class SessionLock {
 public:
  // Acquires the namespace lock, or returns nullopt with `error` naming the
  // holder. Sets `*no_room` (if non-null) on ENOSPC/EDQUOT creating the file.
  static std::optional<SessionLock> Acquire(std::string& error,
                                            bool* no_room = nullptr);

  // Touches the lock file mtime (introspect::TouchLockFile); returns false if
  // the path no longer names the locked inode. Call at least daily.
  bool Refresh() const;

  ~SessionLock();
  SessionLock(const SessionLock&) = delete;
  SessionLock& operator=(const SessionLock&) = delete;
  SessionLock(SessionLock&& other) noexcept;
  SessionLock& operator=(SessionLock&& other) noexcept;

  const std::string& path() const { return path_; }

 private:
  SessionLock(int fd, std::string path);

  static std::optional<SessionLock> AcquireOnce(const std::string& path,
                                                std::string& error,
                                                bool* no_room);

  int fd_{-1};
  std::string path_;
};

// Per-session directory lock file held while a launch or retention owns it.
inline constexpr std::string_view kSessionDirectoryLockFile = "session.lock";

// Write-once session files touched by SessionDirectoryLock::Refresh to protect
// them from /tmp age cleaners.
inline constexpr std::string_view kSessionQuietFiles[] = {
    event::session_manifest::kFileName, "graph.json", "declared_graph.json",
    kRetentionRecordFile};

using FlockFunction = std::function<int(int fd, int operation)>;

// True for flock(2) errnos meaning the filesystem has no advisory locks
// (ENOTSUP, EOPNOTSUPP, EINVAL, ENOSYS); excludes ENOLCK (service unavailable).
bool FlockUnsupported(int code);

// Calls `lock(fd, operation)`, retrying EINTR up to 100 times; stores errno in
// `code` (0 on success).
int FlockRetryEintr(const FlockFunction& lock, int fd, int operation,
                    int& code);

inline constexpr std::string_view kLockProbeFile = ".talos-lock-probe";

enum class LogRootLocks {
  kSupported,    // Probe locked (or could not open: fail closed).
  kUnsupported,  // FlockUnsupported (filesystem has no advisory locks).
  kUnavailable,  // ENOLCK: lock service unavailable (refuse deletion).
};

// Probes advisory-lock support on `root` via kLockProbeFile; fails closed
// (kSupported on open failure, kUnavailable on ENOLCK, REQ-OPS-11).
LogRootLocks ProbeLogRootLocks(const std::filesystem::path& root,
                               const FlockFunction& lock = DefaultFlock);

// True iff ProbeLogRootLocks(root) == kUnsupported (never true for ENOLCK).
bool LogRootTakesNoLocks(const std::filesystem::path& root,
                         const FlockFunction& lock = DefaultFlock);

// Exclusive per-session-directory advisory flock(2) coordinating launches in
// distinct shared-memory namespaces and retention sweeps sharing a log root.
// Opened O_RDWR|O_CLOEXEC (NFSv4 requires writable fd for LOCK_EX; CLOEXEC
// ensures child nodes never inherit it).
class SessionDirectoryLock {
 public:
  using CreateDirectory =
      std::function<void(const std::filesystem::path&, std::error_code&)>;

  // Creates `dir` and acquires its exclusive flock, retrying races with
  // retention. Returns an unlocked instance (held() == false) with `error` set
  // only when the log root probe confirms no advisory locks; fails closed on
  // all other errors.
  static std::optional<SessionDirectoryLock> Create(
      const std::filesystem::path& dir, const CreateDirectory& create,
      std::error_code& error, const FlockFunction& lock = DefaultFlock);

  // True if `dir`'s lock is held or cannot be proven absent (fails closed on
  // EACCES/EMFILE/ENOLCK/etc.). Creates nothing.
  static bool Held(const std::filesystem::path& dir, bool root_takes_no_locks,
                   const FlockFunction& lock = DefaultFlock);

  // Acquires `dir`'s lock for retention removal, setting `held` if busy/raced
  // or `error` on I/O failure; returns an unlocked handle only when
  // `root_takes_no_locks` and flock reports FlockUnsupported.
  static std::optional<SessionDirectoryLock> TakeIdle(
      const std::filesystem::path& dir, bool root_takes_no_locks, bool& held,
      std::error_code& error, const FlockFunction& lock = DefaultFlock);

  enum class Refreshed {
    kHeld,     // Path still names the locked inode.
    kRetaken,  // Path was replaced; new inode locked.
    kLost,     // Path was replaced and cannot be locked.
    kNone,     // No lock held (lockless filesystem).
    kTaken,    // Previously unlocked; path is now locked.
  };

  // Touches the lock file and kSessionQuietFiles (without creating absent
  // files), retrying lock acquisition if the path was replaced.
  Refreshed Refresh(const FlockFunction& lock = DefaultFlock);

  const std::string& path() const { return path_; }
  bool held() const { return fd_ >= 0; }

  ~SessionDirectoryLock();
  SessionDirectoryLock(const SessionDirectoryLock&) = delete;
  SessionDirectoryLock& operator=(const SessionDirectoryLock&) = delete;
  SessionDirectoryLock(SessionDirectoryLock&& other) noexcept;
  SessionDirectoryLock& operator=(SessionDirectoryLock&& other) noexcept;

 private:
  SessionDirectoryLock(int fd, std::string path);

  void TouchQuietFiles() const;
  int TakeCurrent(const FlockFunction& lock) const;

  int fd_{-1};
  std::string path_;
};

}  // namespace talos::launcher
