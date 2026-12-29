#include "talOS/memory/lock_file.h"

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
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace talos::memory {

const std::string& LockDirectory() {
  static const std::string directory = [] {
    if (std::getenv("TALOS_SHM_NAMESPACE") == nullptr) {
      if (const char* test = std::getenv("TEST_TMPDIR");
          test != nullptr && *test != '\0') {
        std::string dir{test};
#if defined(_WIN32)
        while (dir.size() > 1 && (dir.back() == '\\' || dir.back() == '/')) {
          dir.pop_back();
        }
#endif
        return dir;
      }
    }
#if defined(_WIN32)
    char buf[MAX_PATH + 1]{};
    const DWORD len = ::GetTempPathA(MAX_PATH, buf);
    if (len > 0 && len < MAX_PATH) {
      std::string dir{buf, len};
      while (dir.size() > 1 && (dir.back() == '\\' || dir.back() == '/')) {
        dir.pop_back();
      }
      return dir;
    }
    if (const char* tmp = std::getenv("TEMP"); tmp != nullptr && *tmp != '\0') {
      return std::string{tmp};
    }
    return std::string{"."};
#elif defined(__linux__)
    struct stat status {};
    if (::stat("/dev/shm", &status) == 0 && S_ISDIR(status.st_mode)) {
      return std::string{"/dev/shm"};
    }
    return std::string{"/tmp"};
#else
    return std::string{"/tmp"};
#endif
  }();
  return directory;
}

std::string LockFilePath(std::string_view mapped) {
  while (mapped.starts_with('/')) mapped.remove_prefix(1);
#if defined(_WIN32)
  return LockDirectory() + "\\talos-" + std::string{mapped} + ".lock";
#else
  return LockDirectory() + "/talos-" + std::string{mapped} + ".lock";
#endif
}

int LockFileExclusive(int fd, bool non_blocking) noexcept {
#if defined(_WIN32)
  const auto handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
  if (handle == INVALID_HANDLE_VALUE) {
    errno = EBADF;
    return -1;
  }
  OVERLAPPED ov{};
  const DWORD flags =
      LOCKFILE_EXCLUSIVE_LOCK |
      (non_blocking ? LOCKFILE_FAIL_IMMEDIATELY : static_cast<DWORD>(0));
  if (::LockFileEx(handle, flags, 0, 1, 0, &ov) != 0) {
    return 0;
  }
  const DWORD err = ::GetLastError();
  errno = (err == ERROR_LOCK_VIOLATION || err == ERROR_IO_PENDING) ? EWOULDBLOCK
                                                                   : EACCES;
  return -1;
#else
  return ::flock(fd, non_blocking ? (LOCK_EX | LOCK_NB) : LOCK_EX);
#endif
}

#if defined(_WIN32)

int OpenLockFile(const std::string& path, int access) {
  const bool want_write = (access & (_O_WRONLY | _O_RDWR)) != 0;
  const DWORD desired_access =
      GENERIC_READ | (want_write ? GENERIC_WRITE : static_cast<DWORD>(0));
  const DWORD share_mode =
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
  HANDLE handle = ::CreateFileA(
      path.c_str(), desired_access, share_mode, nullptr, OPEN_ALWAYS,
      FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (handle == INVALID_HANDLE_VALUE) {
    const DWORD err = ::GetLastError();
    errno = (err == ERROR_ACCESS_DENIED) ? EACCES
            : (err == ERROR_PATH_NOT_FOUND || err == ERROR_FILE_NOT_FOUND)
                ? ENOENT
                : EIO;
    return -1;
  }
  BY_HANDLE_FILE_INFORMATION info{};
  if (::GetFileInformationByHandle(handle, &info) == 0) {
    ::CloseHandle(handle);
    errno = EIO;
    return -1;
  }
  if ((info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0) {
    ::CloseHandle(handle);
    errno = EISDIR;
    return -1;
  }
  if ((info.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
    ::CloseHandle(handle);
    errno = ELOOP;
    return -1;
  }
  const int crt_flags = _O_BINARY | (want_write ? _O_RDWR : _O_RDONLY);
  const int fd =
      ::_open_osfhandle(reinterpret_cast<std::intptr_t>(handle), crt_flags);
  if (fd < 0) {
    ::CloseHandle(handle);
    return -1;
  }
  return fd;
}

bool LockFileIsCurrent(int fd, const std::string& path) {
  const auto held_handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
  if (held_handle == INVALID_HANDLE_VALUE) return false;
  BY_HANDLE_FILE_INFORMATION held{};
  if (::GetFileInformationByHandle(held_handle, &held) == 0) return false;
  HANDLE named_handle = ::CreateFileA(
      path.c_str(), 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
      nullptr, OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (named_handle == INVALID_HANDLE_VALUE) return false;
  BY_HANDLE_FILE_INFORMATION named{};
  const BOOL ok = ::GetFileInformationByHandle(named_handle, &named);
  ::CloseHandle(named_handle);
  return ok != 0 && held.dwVolumeSerialNumber == named.dwVolumeSerialNumber &&
         held.nFileIndexHigh == named.nFileIndexHigh &&
         held.nFileIndexLow == named.nFileIndexLow;
}

bool TouchLockFile(int fd) {
  const auto handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
  if (handle == INVALID_HANDLE_VALUE) return false;
  FILETIME now{};
  ::GetSystemTimeAsFileTime(&now);
  if (::SetFileTime(handle, nullptr, &now, &now) != 0) return true;
  return ::GetLastError() == ERROR_ACCESS_DENIED;
}

std::string DescribeOwner(const struct _stat& status) {
  return "mode " + std::to_string(static_cast<unsigned>(status.st_mode));
}

#else

int OpenLockFile(const std::string& path, int access) {
  for (int attempt = 0; attempt < 100; ++attempt) {
    bool created = false;
    int fd = ::open(path.c_str(), access | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0 && errno == ENOENT) {
      fd = ::open(
          path.c_str(),
          access | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK,
          kLockFileMode);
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
      (void)::fchmod(fd, kLockFileMode);
    }
    return fd;
  }
  errno = EEXIST;
  return -1;
}

bool LockFileIsCurrent(int fd, const std::string& path) {
  struct stat held {};
  struct stat named {};
  return ::fstat(fd, &held) == 0 && ::lstat(path.c_str(), &named) == 0 &&
         held.st_dev == named.st_dev && held.st_ino == named.st_ino;
}

bool TouchLockFile(int fd) { return ::futimens(fd, nullptr) == 0; }

std::string DescribeOwner(const struct stat& status) {
  char mode[8];
  std::snprintf(mode, sizeof(mode), "%04o",
                static_cast<unsigned>(status.st_mode & 07777));
  return "owner uid " + std::to_string(status.st_uid) + ", mode " + mode;
}

#endif

ShmNameLock ShmNameLock::Acquire(const std::string& mapped, int attempts,
                                 void (*on_wait)()) {
  const std::string path = talos::memory::LockFilePath(mapped);
  int waits = 0;
  for (;;) {
#if defined(_WIN32)
    const int fd = talos::memory::OpenLockFile(path, _O_RDONLY);
#else
    const int fd = talos::memory::OpenLockFile(path, O_RDONLY);
#endif
    if (fd < 0) {
      throw std::runtime_error("cannot open " + path +
                               ", the creation lock of shared memory " +
                               mapped + ": " + std::strerror(errno));
    }
    for (;;) {
      if (talos::memory::LockFileExclusive(fd, /*non_blocking=*/true) == 0) {
        break;
      }
      const int error = errno;
      if (error == EINTR) continue;
      if (error == EWOULDBLOCK && waits < attempts) {
        ++waits;
        if (on_wait != nullptr) on_wait();
        SleepRetry();
        continue;
      }
      CloseFd(fd);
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
    CloseFd(fd);
  }
}

void ShmNameLock::RemoveFile() noexcept {
  if (fd_ >= 0 && talos::memory::LockFileIsCurrent(fd_, path_)) {
#if defined(_WIN32)
    (void)::_unlink(path_.c_str());
#else
    (void)::unlink(path_.c_str());
#endif
  }
}

void ShmNameLock::CloseFd(int fd) noexcept {
#if defined(_WIN32)
  ::_close(fd);
#else
  ::close(fd);
#endif
}

void ShmNameLock::SleepRetry() noexcept {
#if defined(_WIN32)
  constexpr std::int64_t kRetryUs = 250;
  std::this_thread::sleep_for(std::chrono::microseconds{kRetryUs});
#else
  constexpr long kNsPerSecond = 1'000'000'000L;
  constexpr long long kRetryNs = 250'000;
  const auto now_ns = [] {
    timespec now{};
    ::clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<long long>(now.tv_sec) * kNsPerSecond + now.tv_nsec;
  };
  const long long deadline = now_ns() + kRetryNs;
  for (;;) {
    const long long remaining = deadline - now_ns();
    if (remaining <= 0) return;
    timespec request{static_cast<time_t>(remaining / kNsPerSecond),
                     static_cast<long>(remaining % kNsPerSecond)};
    if (::nanosleep(&request, nullptr) == 0 || errno != EINTR) return;
  }
#endif
}

}  // namespace talos::memory
