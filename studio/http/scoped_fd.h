#pragma once

// Move-only RAII wrapper for a POSIX file descriptor (zero talOS dependencies,
// REQ-SAFE-35).

#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace studio::http {

class ScopedFd {
 public:
  explicit ScopedFd(int descriptor = -1) noexcept : fd_(descriptor) {}
  ~ScopedFd() { reset(); }

  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;

  ScopedFd(ScopedFd&& other) noexcept : fd_(other.release()) {}
  ScopedFd& operator=(ScopedFd&& other) noexcept {
    if (this != &other) reset(other.release());
    return *this;
  }

  int get() const noexcept { return fd_; }
  bool valid() const noexcept { return fd_ >= 0; }

  void reset(int next = -1) noexcept {
    if (fd_ >= 0) {
#ifdef _WIN32
      ::_close(fd_);
#else
      ::close(fd_);
#endif
    }
    fd_ = next;
  }

  int release() noexcept {
    const int out = fd_;
    fd_ = -1;
    return out;
  }

 private:
  int fd_{-1};
};

}  // namespace studio::http
