#include "studio/http/atomic_write.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>
#include <string_view>

#include "studio/http/scoped_fd.h"

namespace studio::http {
namespace {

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

}  // namespace

AtomicWriteOutcome AtomicWriteRegularFile(const std::filesystem::path& target,
                                          std::string_view content,
                                          const AtomicWriteOptions& options) {
  if (target.empty() || target.native().find('\0') != std::string::npos) {
    return {.ok = false, .err_no = EINVAL, .error = "invalid target path"};
  }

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
}

}  // namespace studio::http
