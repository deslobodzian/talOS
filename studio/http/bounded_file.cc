#include "studio/http/bounded_file.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstring>
#include <utility>

#include "studio/http/scoped_fd.h"

namespace studio::http {
namespace {

constexpr std::size_t kReadChunkBytes = 8192;
constexpr std::size_t kMaxInitialReserveBytes = std::size_t{4} << 20;

}  // namespace

BoundedFileResult ReadBoundedFile(const std::filesystem::path& path,
                                  std::uintmax_t max_bytes,
                                  BoundedFileOptions options) {
  if (path.empty() || path.native().find('\0') != std::string::npos) {
    return {.status = BoundedFileStatus::kNotFound, .error = "invalid path"};
  }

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
}

}  // namespace studio::http
