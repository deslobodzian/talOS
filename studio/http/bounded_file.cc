#include "studio/http/bounded_file.h"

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
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstring>
#include <utility>

#ifndef _WIN32
#include "studio/http/scoped_fd.h"
#endif

namespace studio::http {
namespace {

constexpr std::size_t kReadChunkBytes = 8192;
constexpr std::size_t kMaxInitialReserveBytes = std::size_t{4} << 20;

#ifdef _WIN32
struct ScopedWinHandle {
  HANDLE handle{INVALID_HANDLE_VALUE};
  explicit ScopedWinHandle(HANDLE h = INVALID_HANDLE_VALUE) noexcept
      : handle(h) {}
  ~ScopedWinHandle() {
    if (valid()) ::CloseHandle(handle);
  }
  ScopedWinHandle(const ScopedWinHandle&) = delete;
  ScopedWinHandle& operator=(const ScopedWinHandle&) = delete;
  bool valid() const noexcept {
    return handle != INVALID_HANDLE_VALUE && handle != nullptr;
  }
};
#endif

}  // namespace

BoundedFileResult ReadBoundedFile(const std::filesystem::path& path,
                                  std::uintmax_t max_bytes,
                                  BoundedFileOptions options) {
  if (path.empty() ||
      path.native().find(static_cast<std::filesystem::path::value_type>(
          '\0')) != std::filesystem::path::string_type::npos) {
    return {.status = BoundedFileStatus::kNotFound, .error = "invalid path"};
  }

#ifdef _WIN32
  DWORD flags = FILE_ATTRIBUTE_NORMAL;
  if (!options.follow_symlinks) {
    flags |= FILE_FLAG_OPEN_REPARSE_POINT;
  }
  const ScopedWinHandle opened{
      ::CreateFileW(path.c_str(), GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                    nullptr, OPEN_EXISTING, flags, nullptr)};
  if (!opened.valid()) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "cannot open file"};
  }
  if (::GetFileType(opened.handle) != FILE_TYPE_DISK) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "not a regular file"};
  }
  BY_HANDLE_FILE_INFORMATION info{};
  if (!::GetFileInformationByHandle(opened.handle, &info)) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "cannot inspect file"};
  }
  if ((info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "not a regular file"};
  }
  if (!options.follow_symlinks &&
      (info.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
    return {.status = BoundedFileStatus::kNotFound, .error = "symlink refused"};
  }
  const auto stat_size =
      (static_cast<std::uintmax_t>(info.nFileSizeHigh) << 32) |
      static_cast<std::uintmax_t>(info.nFileSizeLow);
  if (!options.allow_empty && stat_size == 0) {
    return {.status = BoundedFileStatus::kNotFound, .error = "empty file"};
  }
  if (stat_size > max_bytes) {
    return {.status = BoundedFileStatus::kTooLarge,
            .error = "file exceeds maximum allowed size"};
  }

  std::string body;
  const std::size_t reserve_bytes = static_cast<std::size_t>(
      std::min<std::uintmax_t>(stat_size, kMaxInitialReserveBytes));
  body.reserve(reserve_bytes);

  std::array<char, kReadChunkBytes> chunk{};
  for (;;) {
    DWORD got = 0;
    if (!::ReadFile(opened.handle, chunk.data(),
                    static_cast<DWORD>(chunk.size()), &got, nullptr)) {
      return {.status = BoundedFileStatus::kNotFound, .error = "read failed"};
    }
    if (got == 0) break;
    const auto got_size = static_cast<std::size_t>(got);
    if (static_cast<std::uintmax_t>(got_size) > max_bytes - body.size()) {
      return {.status = BoundedFileStatus::kTooLarge,
              .error = "file exceeds maximum allowed size"};
    }
    body.append(chunk.data(), got_size);
  }

  if (!options.allow_empty && body.empty()) {
    return {.status = BoundedFileStatus::kNotFound, .error = "empty file"};
  }
  return {.status = BoundedFileStatus::kOk, .body = std::move(body)};
#else
  int open_flags = O_RDONLY | O_NONBLOCK | O_CLOEXEC;
  if (!options.follow_symlinks) {
    open_flags |= O_NOFOLLOW;
  }

  int raw_fd = -1;
  do {
    raw_fd = ::open(path.c_str(), open_flags);
  } while (raw_fd < 0 && errno == EINTR);
  const ScopedFd opened{raw_fd};
  if (!opened.valid()) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = std::strerror(errno)};
  }

  struct stat sb {};
  if (::fstat(opened.get(), &sb) != 0) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = std::strerror(errno)};
  }
  if (!S_ISREG(sb.st_mode)) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "not a regular file"};
  }
  if (sb.st_size < 0) {
    return {.status = BoundedFileStatus::kNotFound,
            .error = "negative file size"};
  }
  if (!options.allow_empty && sb.st_size == 0) {
    return {.status = BoundedFileStatus::kNotFound, .error = "empty file"};
  }
  const auto stat_size = static_cast<std::uintmax_t>(sb.st_size);
  if (stat_size > max_bytes) {
    return {.status = BoundedFileStatus::kTooLarge,
            .error = "file exceeds maximum allowed size"};
  }

  std::string body;
  const std::size_t reserve_bytes = static_cast<std::size_t>(
      std::min<std::uintmax_t>(stat_size, kMaxInitialReserveBytes));
  body.reserve(reserve_bytes);

  std::array<char, kReadChunkBytes> chunk{};
  for (;;) {
    const ssize_t got = ::read(opened.get(), chunk.data(), chunk.size());
    if (got == 0) break;
    if (got < 0) {
      if (errno == EINTR) continue;
      return {.status = BoundedFileStatus::kNotFound,
              .error = std::strerror(errno)};
    }
    const auto got_size = static_cast<std::size_t>(got);
    if (static_cast<std::uintmax_t>(got_size) > max_bytes - body.size()) {
      return {.status = BoundedFileStatus::kTooLarge,
              .error = "file exceeds maximum allowed size"};
    }
    body.append(chunk.data(), got_size);
  }

  if (!options.allow_empty && body.empty()) {
    return {.status = BoundedFileStatus::kNotFound, .error = "empty file"};
  }
  return {.status = BoundedFileStatus::kOk, .body = std::move(body)};
#endif
}

}  // namespace studio::http
