#include "studio/http/atomic_write.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <string_view>

#ifndef _WIN32
#include "studio/http/scoped_fd.h"
#endif

namespace studio::http {
namespace {

#ifdef _WIN32

struct ScopedWinHandle {
  HANDLE handle{INVALID_HANDLE_VALUE};
  explicit ScopedWinHandle(HANDLE h = INVALID_HANDLE_VALUE) noexcept
      : handle(h) {}
  ~ScopedWinHandle() { reset(); }
  ScopedWinHandle(const ScopedWinHandle&) = delete;
  ScopedWinHandle& operator=(const ScopedWinHandle&) = delete;
  bool valid() const noexcept {
    return handle != INVALID_HANDLE_VALUE && handle != nullptr;
  }
  void reset(HANDLE next = INVALID_HANDLE_VALUE) noexcept {
    if (valid()) ::CloseHandle(handle);
    handle = next;
  }
};

int Win32ErrorToErrno(DWORD err) noexcept {
  switch (err) {
    case ERROR_FILE_NOT_FOUND:
    case ERROR_PATH_NOT_FOUND:
      return ENOENT;
    case ERROR_ACCESS_DENIED:
    case ERROR_SHARING_VIOLATION:
    case ERROR_LOCK_VIOLATION:
      return EACCES;
    case ERROR_FILE_EXISTS:
    case ERROR_ALREADY_EXISTS:
      return EEXIST;
    case ERROR_DISK_FULL:
    case ERROR_HANDLE_DISK_FULL:
      return ENOSPC;
    case ERROR_INVALID_NAME:
    case ERROR_INVALID_PARAMETER:
      return EINVAL;
    case ERROR_DIRECTORY:
      return ENOTDIR;
    default:
      return EIO;
  }
}

#else

constexpr mode_t kPermissionBitsMask = 0777;

bool WriteAll(int fd, std::string_view bytes, int& err_out) {
  std::size_t written = 0;
  while (written < bytes.size()) {
    const ssize_t n =
        ::write(fd, bytes.data() + written, bytes.size() - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      err_out = errno;
      return false;
    }
    written += static_cast<std::size_t>(n);
  }
  return true;
}

#endif

}  // namespace

AtomicWriteOutcome AtomicWriteRegularFile(const std::filesystem::path& target,
                                          std::string_view content,
                                          const AtomicWriteOptions& options) {
  if (target.empty() ||
      target.native().find(static_cast<std::filesystem::path::value_type>(
          '\0')) != std::filesystem::path::string_type::npos) {
    return {.ok = false, .err_no = EINVAL, .error = "invalid target path"};
  }

#ifdef _WIN32
  if (options.require_existing_regular_file) {
    const DWORD attrs = ::GetFileAttributesW(target.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES) {
      return {.ok = false,
              .err_no = Win32ErrorToErrno(::GetLastError()),
              .error = "target is not a regular file"};
    }
    if ((attrs & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT |
                  FILE_ATTRIBUTE_DEVICE)) != 0) {
      return {
          .ok = false, .err_no = 0, .error = "target is not a regular file"};
    }
  }

  const std::filesystem::path parent = target.parent_path();
  static std::atomic<std::uint64_t> counter{0};
  const std::uint64_t seq = counter.fetch_add(1, std::memory_order_relaxed);
  const std::filesystem::path tmp =
      parent / (std::string{options.temp_prefix} + "_" +
                std::to_string(::GetCurrentProcessId()) + "_" +
                std::to_string(seq) + ".tmp");

  ScopedWinHandle file{::CreateFileW(
      tmp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
      FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr)};
  if (!file.valid()) {
    const int err = Win32ErrorToErrno(::GetLastError());
    return {
        .ok = false,
        .err_no = err,
        .error = std::string{"cannot create temp file: "} + std::strerror(err)};
  }

  std::size_t written_total = 0;
  while (written_total < content.size()) {
    const std::size_t remaining = content.size() - written_total;
    const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(
        remaining, std::numeric_limits<DWORD>::max()));
    DWORD wrote = 0;
    if (!::WriteFile(file.handle, content.data() + written_total, chunk, &wrote,
                     nullptr) ||
        wrote == 0) {
      const int err = Win32ErrorToErrno(::GetLastError());
      file.reset();
      ::DeleteFileW(tmp.c_str());
      return {.ok = false,
              .err_no = err,
              .error = std::string{"write failed: "} + std::strerror(err)};
    }
    written_total += static_cast<std::size_t>(wrote);
  }

  if (!::FlushFileBuffers(file.handle)) {
    const int err = Win32ErrorToErrno(::GetLastError());
    if (options.fail_on_fsync_error) {
      file.reset();
      ::DeleteFileW(tmp.c_str());
      return {.ok = false,
              .err_no = err,
              .error = std::string{"fsync failed: "} + std::strerror(err)};
    }
  }
  file.reset();

  if (options.refuse_overwrite) {
    if (!::MoveFileExW(tmp.c_str(), target.c_str(), 0)) {
      const int err = Win32ErrorToErrno(::GetLastError());
      ::DeleteFileW(tmp.c_str());
      return {
          .ok = false,
          .err_no = err,
          .error = std::string{"cannot publish file: "} + std::strerror(err)};
    }
  } else if (!::MoveFileExW(tmp.c_str(), target.c_str(),
                            MOVEFILE_REPLACE_EXISTING)) {
    const int err = Win32ErrorToErrno(::GetLastError());
    ::DeleteFileW(tmp.c_str());
    return {
        .ok = false,
        .err_no = err,
        .error = std::string{"atomic rename failed: "} + std::strerror(err)};
  }

  return {.ok = true};
#else
  mode_t mode = options.default_mode;
  if (options.require_existing_regular_file || options.preserve_existing_mode) {
    struct stat st {};
    if (::lstat(target.c_str(), &st) != 0) {
      if (options.require_existing_regular_file) {
        return {.ok = false,
                .err_no = errno,
                .error = "target is not a regular file"};
      }
    } else if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
      if (options.require_existing_regular_file) {
        return {
            .ok = false, .err_no = 0, .error = "target is not a regular file"};
      }
    } else if (options.preserve_existing_mode) {
      mode = static_cast<mode_t>(st.st_mode & kPermissionBitsMask);
    }
  }

  const std::filesystem::path parent = target.parent_path();
  static std::atomic<std::uint64_t> counter{0};
  const std::uint64_t seq = counter.fetch_add(1, std::memory_order_relaxed);
  const std::filesystem::path tmp =
      parent /
      (std::string{options.temp_prefix} + "_" + std::to_string(::getpid()) +
       "_" + std::to_string(seq) + ".tmp");

  int raw_fd = -1;
  do {
    raw_fd = ::open(tmp.c_str(),
                    O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, mode);
  } while (raw_fd < 0 && errno == EINTR);
  if (raw_fd < 0) {
    const int err = errno;
    return {
        .ok = false,
        .err_no = err,
        .error = std::string{"cannot create temp file: "} + std::strerror(err)};
  }

  ScopedFd fd{raw_fd};
  int write_err = 0;
  if (!WriteAll(fd.get(), content, write_err)) {
    fd.reset();
    ::unlink(tmp.c_str());
    return {.ok = false,
            .err_no = write_err,
            .error = std::string{"write failed: "} + std::strerror(write_err)};
  }

  while (::fsync(fd.get()) != 0) {
    if (errno == EINTR) continue;
    const int err = errno;
    if (options.fail_on_fsync_error) {
      fd.reset();
      ::unlink(tmp.c_str());
      return {.ok = false,
              .err_no = err,
              .error = std::string{"fsync failed: "} + std::strerror(err)};
    }
    break;
  }
  fd.reset();

  if (options.refuse_overwrite) {
    if (::link(tmp.c_str(), target.c_str()) != 0) {
      const int err = errno;
      ::unlink(tmp.c_str());
      return {
          .ok = false,
          .err_no = err,
          .error = std::string{"cannot publish file: "} + std::strerror(err)};
    }
    (void)::unlink(tmp.c_str());
  } else if (::rename(tmp.c_str(), target.c_str()) != 0) {
    const int err = errno;
    ::unlink(tmp.c_str());
    return {
        .ok = false,
        .err_no = err,
        .error = std::string{"atomic rename failed: "} + std::strerror(err)};
  }

  if (options.fsync_parent_dir && !parent.empty()) {
    const ScopedFd dir_fd{
        ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC)};
    if (dir_fd.valid()) {
      while (::fsync(dir_fd.get()) != 0 && errno == EINTR) {
      }
    }
  }
  return {.ok = true};
#endif
}

}  // namespace studio::http
