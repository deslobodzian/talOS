#include "talOS/events/log/log_file_sink.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstring>
#include <system_error>
#include <utility>

#include "talOS/events/log/format.h"
#include "talOS/process/durable_sync.h"

namespace talos::event::log {

namespace {
#if defined(_WIN32)
constexpr int kWriteCreateFlags =
    _O_WRONLY | _O_CREAT | _O_TRUNC | _O_BINARY | _O_NOINHERIT;
constexpr int kWriteAppendFlags =
    _O_WRONLY | _O_APPEND | _O_BINARY | _O_NOINHERIT;
constexpr FileMode kDefaultFileMode = _S_IREAD | _S_IWRITE;
#else
constexpr int kWriteCreateFlags = O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC;
constexpr FileMode kDefaultFileMode = 0644;
#endif
}  // namespace

LogFileSink::LogFileSink(std::string path, LogFileSinkOps ops)
    : path_{std::move(path)}, ops_{std::move(ops)}, last_sync_{sys_now()} {}

LogFileSink::~LogFileSink() { close(); }

void LogFileSink::configure_segments(std::vector<std::byte> prefix,
                                     std::uint64_t segment_count) noexcept {
  prefix_ = std::move(prefix);
  segment_count_ = segment_count;
}

int LogFileSink::sys_open(const char* path, int flags,
                          FileMode mode) const noexcept {
  int fd = -1;
  do {
    errno = 0;
    if (ops_.open) {
      fd = ops_.open(path, flags, mode);
#if defined(_WIN32)
    } else if ((flags & _O_CREAT) != 0) {
      fd = ::_open(path, flags, mode);
    } else {
      fd = ::_open(path, flags);
    }
#else
    } else if ((flags & O_CREAT) != 0) {
      fd = ::open(path, flags, mode);
    } else {
      fd = ::open(path, flags);
    }
#endif
  } while (fd < 0 && errno == EINTR);
  return fd;
}

int LogFileSink::sys_close(int fd) const noexcept {
  if (ops_.close) return ops_.close(fd);
#if defined(_WIN32)
  return ::_close(fd);
#else
  return ::close(fd);
#endif
}

SignedSize LogFileSink::sys_write(int fd, const void* data,
                                  std::size_t size) const noexcept {
  if (ops_.write) return ops_.write(fd, data, size);
#if defined(_WIN32)
  const unsigned int chunk =
      static_cast<unsigned int>(std::min<std::size_t>(size, INT_MAX));
  return static_cast<SignedSize>(::_write(fd, data, chunk));
#else
  return ::write(fd, data, size);
#endif
}

int LogFileSink::sys_durable_sync(int fd) const noexcept {
  if (ops_.durable_sync) return ops_.durable_sync(fd);
  return process::DurableSync(fd);
}

int LogFileSink::sys_periodic_sync(int fd) const noexcept {
  if (ops_.periodic_sync) return ops_.periodic_sync(fd);
#if defined(_WIN32)
  return ::_commit(fd);
#else
  int result = 0;
  do {
    result = ::fsync(fd);
  } while (result < 0 && errno == EINTR);
  return result;
#endif
}

int LogFileSink::sys_rename(const char* from, const char* to) const noexcept {
  if (ops_.rename) return ops_.rename(from, to);
#if defined(_WIN32)
  if (::MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING) != 0) return 0;
  const DWORD err = ::GetLastError();
  errno = (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) ? ENOENT
          : (err == ERROR_ACCESS_DENIED)                               ? EACCES
                                                                       : EIO;
  return -1;
#else
  return ::rename(from, to);
#endif
}

int LogFileSink::sys_unlink(const char* path) const noexcept {
  if (ops_.unlink) return ops_.unlink(path);
#if defined(_WIN32)
  return ::_unlink(path);
#else
  return ::unlink(path);
#endif
}

std::chrono::steady_clock::time_point LogFileSink::sys_now() const noexcept {
  if (ops_.now) return ops_.now();
  return std::chrono::steady_clock::now();
}

void LogFileSink::set_error(std::string message) noexcept {
  std::lock_guard lock{error_mutex_};
  failed_.store(true);
  if (error_.empty()) {
    error_ = std::move(message);
  }
}

std::string LogFileSink::error() const {
  std::lock_guard lock{error_mutex_};
  return error_;
}

void LogFileSink::write_all_to(int target_fd, const void* data,
                               std::size_t size) {
  const auto* bytes = reinterpret_cast<const char*>(data);
  std::size_t written = 0;
  while (written < size) {
    const SignedSize n = sys_write(target_fd, bytes + written, size - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      throw std::system_error(errno, std::generic_category(),
                              "LogWriter: write failed");
    }
    if (n == 0) {
      throw std::system_error(EIO, std::generic_category(),
                              "LogWriter: write made no progress");
    }
    written += static_cast<std::size_t>(n);
  }
}

void LogFileSink::open_sync() {
  fd_ = sys_open(path_.c_str(), kWriteCreateFlags, kDefaultFileMode);
  if (fd_ < 0) {
    throw std::system_error(errno, std::generic_category(),
                            "LogWriter: open failed for " + path_);
  }
  needs_durable_sync_ = true;
}

void LogFileSink::write_prefix_sync() {
  write_all_to(fd_, prefix_.data(), prefix_.size());
  segment_bytes_written_.store(prefix_.size(), std::memory_order_release);
  needs_durable_sync_ = true;
}

void LogFileSink::abort_for_tiny_cap_sync() noexcept {
  close();
  if (sys_unlink(path_.c_str()) != 0 && errno != ENOENT) {
    set_error("LogWriter: cannot unlink " + path_ + ": " +
              std::strerror(errno));
  }
  mark_capped();
}

void LogFileSink::open_file() noexcept {
  if (prefix_.empty()) {
    mark_capped();
    return;
  }
  fd_ = sys_open(path_.c_str(), kWriteCreateFlags, kDefaultFileMode);
  if (fd_ < 0) {
    // Sticky: append() accepts nothing more, and write_chunk() drops what
    // was already handed over, so drain() and destruction still return.
    set_error("LogWriter: open failed for " + path_ + ": " +
              std::strerror(errno));
    return;
  }
  needs_durable_sync_ = true;
  try {
    write_all_to(fd_, prefix_.data(), prefix_.size());
    segment_bytes_written_.store(prefix_.size(), std::memory_order_release);
  } catch (const std::system_error& e) {
    set_error(e.what());
  }
}

std::size_t LogFileSink::write_bytes(const void* data,
                                     std::size_t size) noexcept {
  if (fd_ < 0 || failed_.load()) return 0;
  const auto* bytes = reinterpret_cast<const std::byte*>(data);
  std::size_t total = 0;
  while (total < size) {
    const SignedSize n = sys_write(fd_, bytes + total, size - total);
    if (n < 0) {
      if (errno == EINTR) continue;
      set_error(std::string{"LogWriter: flush failed: "} +
                std::strerror(errno));
      if (total > 0) needs_durable_sync_ = true;
      return total;
    }
    if (n == 0) {
      set_error("LogWriter: flush failed: write made no progress");
      if (total > 0) needs_durable_sync_ = true;
      return total;
    }
    total += static_cast<std::size_t>(n);
  }
  if (total > 0) {
    segment_bytes_written_.fetch_add(total, std::memory_order_release);
    needs_durable_sync_ = true;
  }
  return total;
}

// Syncs the directory holding `path_`, so renames, creations and unlinks in
// it survive a power loss. 0, or -1 with errno set.
int LogFileSink::sync_directory() const noexcept {
#if defined(_WIN32)
  if (!ops_.open) return 0;
  const auto slash = path_.find_last_of("/\\");
  const std::string directory = slash == std::string::npos
                                    ? "."
                                    : path_.substr(0, slash == 0 ? 1 : slash);
  const int dir_fd = sys_open(directory.c_str(), _O_RDONLY | _O_NOINHERIT, 0);
  if (dir_fd < 0) return -1;
  const int result = sys_durable_sync(dir_fd);
  const int code = errno;
  sys_close(dir_fd);
  errno = code;
  return result;
#else
  const auto slash = path_.rfind('/');
  const std::string directory = slash == std::string::npos
                                    ? "."
                                    : path_.substr(0, slash == 0 ? 1 : slash);
  const int dir_fd = sys_open(directory.c_str(), O_RDONLY | O_CLOEXEC, 0);
  if (dir_fd < 0) return -1;
  const int result = sys_durable_sync(dir_fd);
  const int code = errno;
  sys_close(dir_fd);
  errno = code;
  return result;
#endif
}

// A rename and a fresh file rather than a rewrite: every segment stays an
// append-only log that a power loss can only shorten. The order makes every
// cut leave whole segments: the finished one is synced durably; the next one's
// prefix is written and synced under a name no reader takes for a log
// (`.next`) before it is renamed into place; the cap marker is durable before
// the oldest segment goes; the directory is synced last.
void LogFileSink::rotate_to(std::uint64_t next) noexcept {
  sync(/*durable=*/true);
  close();
  if (failed_.load()) return;
  const auto fail = [this](std::string_view step, const std::string& what) {
    set_error("LogWriter: cannot " + std::string{step} + " " + what + ": " +
              std::strerror(errno));
  };

  const std::string staged = path_ + ".next";
  int next_fd = sys_open(staged.c_str(), kWriteCreateFlags, kDefaultFileMode);
  if (next_fd < 0) return fail("open", staged);
  try {
    write_all_to(next_fd, prefix_.data(), prefix_.size());
  } catch (const std::system_error& e) {
    set_error(e.what());
  }
  const auto cleanup_staged = [&] {
    if (next_fd >= 0) {
      sys_close(next_fd);
      next_fd = -1;
    }
    if (sys_unlink(staged.c_str()) != 0 && errno != ENOENT) {
      fail("unlink", staged);
    }
  };
  if (failed_.load() || sys_durable_sync(next_fd) != 0) {
    if (!failed_.load()) fail("sync", staged);
    cleanup_staged();
    return;
  }
#if defined(_WIN32)
  // Windows CRT _open() does not grant FILE_SHARE_DELETE, so MoveFileExA
  // fails with ERROR_SHARING_VIOLATION while `next_fd` holds `staged` open.
  // Close the synced staging descriptor before renaming and reopen `path_`
  // for append once in place.
  if (sys_close(next_fd) != 0) {
    next_fd = -1;
    fail("close", staged);
    cleanup_staged();
    return;
  }
  next_fd = -1;
#endif

  // At most segment_count_ segments, the new one included: those the last
  // rotation kept that now fall out are deleted, after the marker that says
  // the log lost its head is on disk.
  const bool drop = next >= segment_count_;
  if (drop && !capped_marked_) {
    mark_capped();
    if (failed_.load() || !capped_marked_ || sync_directory() != 0) {
      if (!failed_.load()) fail("sync the directory of", path_);
      cleanup_staged();
      return;
    }
    head_dropped_.store(true);
  }
  if (sys_rename(path_.c_str(), LogSegmentPath(path_, file_segment_).c_str()) !=
      0) {
    fail("rename", path_);
    cleanup_staged();
    return;
  }
  if (sys_rename(staged.c_str(), path_.c_str()) != 0) {
    fail("rename", staged);
    cleanup_staged();
    return;
  }
#if defined(_WIN32)
  next_fd = sys_open(path_.c_str(), kWriteAppendFlags, kDefaultFileMode);
  if (next_fd < 0) return fail("open", path_);
#endif
  fd_ = next_fd;
  file_segment_ = next;
  segment_bytes_written_.store(prefix_.size(), std::memory_order_release);
  needs_durable_sync_ = true;
  if (drop) {
    const std::uint64_t drop_end = next - segment_count_;
    std::uint64_t next_dropped = dropped_through_;
    for (std::uint64_t old = dropped_through_; old <= drop_end; ++old) {
      const std::string expired = LogSegmentPath(path_, old);
      if (sys_unlink(expired.c_str()) != 0 && errno != ENOENT) {
        fail("unlink", expired);
        break;
      }
      next_dropped = old + 1;
    }
    dropped_through_ = next_dropped;
  }
  if (sync_directory() != 0) fail("sync the directory of", path_);
}

void LogFileSink::sync(bool durable, bool capture_stopped) noexcept {
  if (fd_ < 0) {
    // No file (never created, or lost by a failed rotation): nothing to sync,
    // but the periodic sync is still done, or the writer thread would find
    // it due on every pass, spin, and never see `stopping`.
    last_sync_ = sys_now();
    return;
  }
  const int result = durable ? sys_durable_sync(fd_) : sys_periodic_sync(fd_);
  if (result < 0) {
    set_error(std::string{"LogWriter: fsync failed: "} + std::strerror(errno));
  }
  last_sync_ = sys_now();
  const bool need_cap = head_dropped_.load() || capture_stopped;
  if (need_cap) {
    mark_capped();
  }
  if (durable && result == 0 && (!need_cap || capped_marked_)) {
    needs_durable_sync_ = false;
  }
}

void LogFileSink::mark_capped() noexcept {
  if (capped_marked_) return;
  const std::string marker = CappedMarkerPath(path_);
  const int marker_fd =
      sys_open(marker.c_str(), kWriteCreateFlags, kDefaultFileMode);
  if (marker_fd < 0) {
    needs_durable_sync_ = true;
    set_error(std::string{"LogWriter: cannot create "} + marker + ": " +
              std::strerror(errno));
    return;
  }
  const int synced = sys_durable_sync(marker_fd);
  if (synced != 0) {
    needs_durable_sync_ = true;
    set_error(std::string{"LogWriter: cannot sync "} + marker + ": " +
              std::strerror(errno));
  }
  sys_close(marker_fd);
  if (synced == 0) {
    capped_marked_ = true;
  }
}

void LogFileSink::close() noexcept {
  if (fd_ >= 0) {
    sys_close(fd_);
    fd_ = -1;
  }
}

}  // namespace talos::event::log
