#pragma once

#include <sys/file.h>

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
                                            bool* no_room = nullptr);

  // Keeps the held lock file from looking unused (introspect::TouchLockFile),
  // so a cleaner of old /tmp files does not delete it under a long session.
  // False when the path no longer names the locked file: a second launcher
  // could then start in this namespace. Call it at least daily.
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
bool FlockUnsupported(int code);

// Calls `lock(fd, operation)`, retrying EINTR up to 100 times and reporting
// the final errno in `code` (0 on success).
int FlockRetryEintr(const FlockFunction& lock, int fd, int operation,
                    int& code);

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
LogRootLocks ProbeLogRootLocks(const std::filesystem::path& root,
                               const FlockFunction& lock = ::flock);

// Whether the filesystem holding the log root `root` takes no advisory locks
// (ProbeLogRootLocks == kUnsupported; never true for ENOLCK).
bool LogRootTakesNoLocks(const std::filesystem::path& root,
                         const FlockFunction& lock = ::flock);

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
      std::error_code& error, const FlockFunction& lock = ::flock);

  // Whether a launch (or a retention removing it) holds `dir`'s lock now.
  // False only when `dir` holds no lock file (ENOENT or ENOTDIR — a launch
  // holds one from before its directory holds anything), when flock succeeds,
  // or on a root without advisory locks (`root_takes_no_locks`,
  // LogRootTakesNoLocks) when flock fails as FlockUnsupported. Any other open
  // failure (EACCES, EMFILE, ELOOP, ...) or flock refusal (after retrying
  // EINTR) cannot prove the lock absent, and fails closed (counts as held).
  // ENOLCK always counts as held. Creates nothing.
  static bool Held(const std::filesystem::path& dir, bool root_takes_no_locks,
                   const FlockFunction& lock = ::flock);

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
      std::error_code& error, const FlockFunction& lock = ::flock);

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
  // a long session. Also touches kSessionQuietFiles via utimensat(2) without
  // creating absent files. Retries locking a replaced or unlocked path; see
  // Refreshed for each outcome. Call at least daily (kLockFileRefresh).
  Refreshed Refresh(const FlockFunction& lock = ::flock);

  const std::string& path() const { return path_; }

  // False for one Create or TakeIdle returned on a filesystem without
  // advisory locks.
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
