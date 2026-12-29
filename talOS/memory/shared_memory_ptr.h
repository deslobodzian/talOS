#pragma once

#if !defined(_WIN32)
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/memory/lock_file.h"
#include "talOS/memory/residency.h"
#include "talOS/memory/shm_name.h"

#if defined(_WIN32)
namespace talos::memory {
// Maps a ShmObjectName() result to a Windows kernel pagefile-backed section
// name in the current session namespace.
inline std::string Win32ShmObjectName(std::string_view mapped) {
  while (mapped.starts_with('/')) mapped.remove_prefix(1);
  return "Local\\talos_shm_" + std::string{mapped};
}
}  // namespace talos::memory
#endif

enum class SharedMemoryMode { CREATE, ATTACH };

// A mapping of one named segment: attached when the name exists, created
// otherwise (mode() says which). Every create runs under ShmNameLock until
// finish_creation() or abandon_creation().
class SharedMemoryPtr {
 public:
  SharedMemoryPtr() = default;

  SharedMemoryPtr(std::string_view name, std::size_t size,
                  void (*on_lock_wait)() = nullptr)
      : shm_name_(ShmObjectName(name)), size_(size) {
    if (map_ptr(nullptr, on_lock_wait) < 0) {
      throw std::runtime_error("Failed to attach ptr!");
    }
  }

  SharedMemoryPtr(std::string_view name, std::size_t size,
                  const talos::memory::ShmNameLock& held)
      : shm_name_(ShmObjectName(name)), size_(size) {
    if (map_ptr(&held, nullptr) < 0) {
      throw std::runtime_error("Failed to attach ptr!");
    }
  }

  ~SharedMemoryPtr() {
    finish_creation();
    reset();
  }

  SharedMemoryPtr(const SharedMemoryPtr&) = delete;
  SharedMemoryPtr& operator=(const SharedMemoryPtr&) = delete;

  SharedMemoryPtr(SharedMemoryPtr&& other) noexcept
      : shm_name_(std::move(other.shm_name_)),
        size_(std::exchange(other.size_, 0)),
        mode_(std::exchange(other.mode_, SharedMemoryMode::ATTACH)),
        ptr_(std::exchange(other.ptr_, nullptr)),
#if defined(_WIN32)
        mapping_handle_(std::exchange(other.mapping_handle_, nullptr)),
#endif
        creating_(std::exchange(other.creating_, false)),
        creation_lock_(std::exchange(other.creation_lock_, std::nullopt)) {
  }

  SharedMemoryPtr& operator=(SharedMemoryPtr&& other) noexcept {
    if (this != &other) {
      finish_creation();
      reset();
      shm_name_ = std::move(other.shm_name_);
      size_ = std::exchange(other.size_, 0);
      mode_ = std::exchange(other.mode_, SharedMemoryMode::ATTACH);
      ptr_ = std::exchange(other.ptr_, nullptr);
#if defined(_WIN32)
      mapping_handle_ = std::exchange(other.mapping_handle_, nullptr);
#endif
      creating_ = std::exchange(other.creating_, false);
      creation_lock_ = std::exchange(other.creation_lock_, std::nullopt);
    }
    return *this;
  }

  const std::string& name() const { return shm_name_; }
  void* ptr() { return ptr_; }
  const void* ptr() const { return ptr_; }
  SharedMemoryMode mode() const { return mode_; }

  void finish_creation() noexcept {
    creating_ = false;
    release_creation_lock();
  }

  void abandon_creation(
      void (*unlink)(const char*) noexcept = nullptr) noexcept {
    if (!creating_) return;
    creating_ = false;
    reset();
    unlink_created(unlink);
  }

 private:
  static constexpr int kAttachAttempts = 200;
  static constexpr long kAttachRetryNs = 250L * 1000L;

  void release_creation_lock() noexcept {
    if (!creation_lock_) return;
    if (shm_name_.starts_with("/~")) creation_lock_->RemoveFile();
    creation_lock_.reset();
  }

  void unlink_created(void (*unlink)(const char*) noexcept = nullptr) noexcept {
    if (unlink != nullptr) {
      unlink(shm_name_.c_str());
    } else {
#if !defined(_WIN32)
      shm_unlink(shm_name_.c_str());
#endif
    }
    release_creation_lock();
  }

#if defined(_WIN32)
  int map_ptr(const talos::memory::ShmNameLock* held, void (*on_lock_wait)());
  void reset() noexcept;
#else
  static void sleep_attach_retry() noexcept {
    timespec req{0, kAttachRetryNs};
    timespec rem{};
    while (::nanosleep(&req, &rem) == -1 && errno == EINTR) {
      req = rem;
    }
  }

  static off_t to_off_t(std::size_t size) {
    if (size == 0) {
      throw std::invalid_argument("shared-memory size must be greater than 0");
    }
    constexpr auto max_off_t =
        static_cast<std::size_t>(std::numeric_limits<off_t>::max());
    if (size > max_off_t) {
      throw std::overflow_error("shared-memory size exceeds off_t range");
    }
    return static_cast<off_t>(size);
  }

  int attach_or_create(void (*on_lock_wait)()) {
    for (int attempt = 0; attempt < kAttachAttempts; ++attempt) {
      mode_ = SharedMemoryMode::ATTACH;
      int shm_fd = -1;
      do {
        shm_fd = shm_open(shm_name_.c_str(), O_RDWR, 0666);
      } while (shm_fd == -1 && errno == EINTR);
      if (shm_fd != -1 || errno != ENOENT) return shm_fd;
      mode_ = SharedMemoryMode::CREATE;
      creation_lock_.emplace(talos::memory::ShmNameLock::Acquire(
          shm_name_, talos::memory::kNameLockWaitAttempts, on_lock_wait));
      do {
        shm_fd = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR | O_EXCL, 0666);
      } while (shm_fd == -1 && errno == EINTR);
      if (shm_fd != -1 || errno != EEXIST) return shm_fd;
      release_creation_lock();
    }
    mode_ = SharedMemoryMode::ATTACH;
    errno = EAGAIN;
    return -1;
  }

  int create_or_attach() {
    for (int attempt = 0; attempt < kAttachAttempts; ++attempt) {
      mode_ = SharedMemoryMode::CREATE;
      int shm_fd = -1;
      do {
        shm_fd = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR | O_EXCL, 0666);
      } while (shm_fd == -1 && errno == EINTR);
      if (shm_fd != -1 || errno != EEXIST) return shm_fd;
      mode_ = SharedMemoryMode::ATTACH;
      do {
        shm_fd = shm_open(shm_name_.c_str(), O_RDWR, 0666);
      } while (shm_fd == -1 && errno == EINTR);
      if (shm_fd != -1 || errno != ENOENT) return shm_fd;
    }
    errno = EAGAIN;
    return -1;
  }

  int map_ptr(const talos::memory::ShmNameLock* held, void (*on_lock_wait)()) {
    const off_t file_size = to_off_t(size_);
    int shm_fd = -1;
    int attempts_remaining = kAttachAttempts;

    for (;;) {
      shm_fd =
          held != nullptr ? create_or_attach() : attach_or_create(on_lock_wait);
      if (mode_ == SharedMemoryMode::CREATE) {
        if (shm_fd == -1) {
          const int err = errno;
          std::fprintf(stderr, "shm_open failed on create for %s: %s\n",
                       shm_name_.c_str(), std::strerror(err));
          release_creation_lock();
          return -1;
        }
        while (ftruncate(shm_fd, file_size) == -1) {
          if (errno == EINTR) continue;
          const int err = errno;
          std::fprintf(stderr, "ftruncate: fd=%d size=%zu errno=%d (%s)\n",
                       shm_fd, size_, err, std::strerror(err));
          close(shm_fd);
          unlink_created();
          return -1;
        }
        break;
      }

      if (mode_ != SharedMemoryMode::ATTACH) return -1;
      if (shm_fd == -1) {
        const int err = errno;
        std::fprintf(stderr, "shm_open failed on attach for %s: %s\n",
                     shm_name_.c_str(), std::strerror(err));
        return -1;
      }

      struct stat st {};
      bool sized = false;
      bool reopen = false;
      while (attempts_remaining > 0) {
        --attempts_remaining;
        int fstat_rc = -1;
        do {
          fstat_rc = fstat(shm_fd, &st);
        } while (fstat_rc < 0 && errno == EINTR);
        if (fstat_rc < 0) {
          std::perror("fstat failed");
          close(shm_fd);
          return -1;
        }
        if (st.st_size >= 0 && static_cast<std::size_t>(st.st_size) >= size_) {
          sized = true;
          break;
        }
#if defined(__linux__)
        if (st.st_size == 0 && st.st_nlink == 0) {
          reopen = true;
          break;
        }
        if (attempts_remaining > 0) sleep_attach_retry();
#else
        if (attempts_remaining > 0) {
          sleep_attach_retry();
          if (st.st_size == 0) {
            reopen = true;
            break;
          }
        }
#endif
      }

      if (sized) break;
      if (reopen && attempts_remaining > 0) {
        close(shm_fd);
        continue;
      }

      std::fprintf(stderr,
                   "shared memory %s is %lld bytes, need %zu; it was "
                   "created by a process built against a different "
                   "message layout\n",
                   shm_name_.c_str(), static_cast<long long>(st.st_size),
                   size_);
      close(shm_fd);
      return -1;
    }

    const bool created = mode_ == SharedMemoryMode::CREATE;
    void* shm_addr =
        mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm_addr == MAP_FAILED) {
      std::perror("mmap failed");
      close(shm_fd);
      if (created) unlink_created();
      return -1;
    }
    if (close(shm_fd) == -1) {
      std::perror("failed to close shm_fd");
      munmap(shm_addr, size_);
      if (created) unlink_created();
      return -1;
    }
    try {
      talos::memory::TrackMapping(shm_addr, size_);
    } catch (...) {
      munmap(shm_addr, size_);
      if (created) unlink_created();
      throw;
    }
    ptr_ = shm_addr;
    creating_ = created;
    return 0;
  }

  void reset() noexcept {
    if (ptr_ != nullptr) {
      talos::memory::UntrackMapping(ptr_);
      if (munmap(ptr_, size_) == -1) {
        std::perror("munmap failed");
      }
      ptr_ = nullptr;
    }
  }
#endif

  std::string shm_name_{"error"};
  std::size_t size_{0};
  SharedMemoryMode mode_{SharedMemoryMode::CREATE};
  void* ptr_ = nullptr;
#if defined(_WIN32)
  void* mapping_handle_ = nullptr;
#endif
  bool creating_{false};
  std::optional<talos::memory::ShmNameLock> creation_lock_;
};
