#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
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

// The name a topic gets in the operating system's shared-memory namespace.
//
// POSIX defines the portable form of an shm name as an initial slash followed
// by characters "none of which are slashes", and glibc enforces exactly that:
// shm_open returns EINVAL on an interior slash. macOS keeps shm names in a flat
// kernel namespace and accepts them, so a slashed topic works there and fails
// in CI. Every talOS topic has two or three segments (talOS/NAMING.md), so the
// mapping is not an edge case -- it is on the path of every topic in the robot.
//
// The separator is '.' rather than '_' because the mapping has to be
// injective. Topic segments may contain underscores -- `driver_station`,
// `operator_interface` -- so mapping the slash to '_' makes
// `/hw/state/driver_station` and `/hw/state_driver/station` the same segment
// name, which silently joins two unrelated streams. That is a worse failure
// than either topic refusing to open. The grammar allows no '.' inside a
// segment, so '.' cannot collide, and it costs nothing: '.' is an ordinary
// character in /dev/shm, and the mapping preserves length so the 30-character
// cap keeps meaning the same thing on both sides.
//
// Public because anything that opens a segment directly -- RTMS's unlink of a
// closing segment, a test, a tool listing /dev/shm -- needs this name and not
// the topic.
inline std::string ShmObjectName(std::string_view topic, std::string_view ns) {
  if (topic.starts_with("/~")) return std::string{topic};
  std::string_view stripped = topic;
  while (stripped.starts_with('/')) {
    stripped.remove_prefix(1);
  }
  std::string result;
  result.reserve(stripped.size() + 1);
  result.push_back('/');
  for (const char c : stripped) {
    result.push_back(c == '/' ? '.' : c);
  }
  if (!ns.empty()) {
    std::uint64_t hash = 14695981039346656037ULL;
    const auto append = [&hash](std::string_view bytes) {
      for (const unsigned char byte : bytes) {
        hash ^= byte;
        hash *= 1099511628211ULL;
      }
    };
    append(ns);
    append(std::string_view{"\0", 1});
    append(result);
    constexpr char hex[] = "0123456789abcdef";
    result.assign("/~");
    for (int shift = 60; shift >= 0; shift -= 4) {
      result.push_back(hex[(hash >> shift) & 0xf]);
    }
  }
  return result;
}

// Cache once: children inherit the same test/session namespace, while normal
// production processes retain the readable, unnamespaced POSIX names.
inline std::string ShmObjectName(std::string_view topic) {
  static const std::string ns = [] {
    if (const char* value = std::getenv("TALOS_SHM_NAMESPACE")) {
      return std::string{value};
    }
    if (const char* value = std::getenv("TEST_TMPDIR")) {
      return std::string{value};
    }
    return std::string{};
  }();
  return ShmObjectName(topic, ns);
}

enum class SharedMemoryMode { CREATE, ATTACH };

// A mapping of one named segment: attached when the name exists, created
// otherwise (mode() says which).
//
// Every create runs under the name's creation lock (ShmNameLock,
// talOS/memory/lock_file.h): a mapping that finds the name absent takes the
// lock, creates the object exclusively, and keeps the lock until its caller
// has published the contents (finish_creation()) or given them up
// (abandon_creation(), which unlinks the object before it releases the lock);
// a create that fails here unlinks its object before it releases the lock
// too. Any process that creates the name, or unlinks an object that has
// published nothing, holds that lock (RTMSQueue's session owner holds it from
// its look at the name to its own create), so a creator's unlink removes only
// the object it created. An attach takes no lock. Beyond a failed or
// abandoned creation a mapping never unlinks the name: who removes a published
// segment is a lifetime policy of its contents (RTMSQueue's session and
// attach-count rules in talOS/rtms/rtms.h), not of one mapping. A mapping
// destroyed still holding the lock releases it as finish_creation() does.
class SharedMemoryPtr {
 public:
  SharedMemoryPtr() = default;  // maps nothing; ptr() is null

  // Attaches when `name` exists; when absent, takes its name lock and
  // creates it (mode() CREATE), keeping the lock until finish_creation() or
  // abandon_creation(). A failed create unlinks the name before the lock is
  // released. `on_lock_wait` (tests) runs before each wait for a lock another
  // holder has; a lock held past kNameLockWaitAttempts throws.
  SharedMemoryPtr(std::string_view name, std::size_t size,
                  void (*on_lock_wait)() = nullptr)
      : shm_name_(ShmObjectName(name)), size_(size) {
    if (map_ptr(nullptr, on_lock_wait) < 0) {
      throw std::runtime_error("Failed to attach ptr!");
    }
  }

  // Creates `name` under `held`, a lock on it the caller holds (a session
  // owner); mode() ATTACH only if a process that takes no lock created it.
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
        creating_(std::exchange(other.creating_, false)),
        creation_lock_(std::exchange(other.creation_lock_, std::nullopt)) {}

  SharedMemoryPtr& operator=(SharedMemoryPtr&& other) noexcept {
    if (this != &other) {
      finish_creation();
      reset();
      shm_name_ = std::move(other.shm_name_);
      size_ = std::exchange(other.size_, 0);
      mode_ = std::exchange(other.mode_, SharedMemoryMode::ATTACH);
      ptr_ = std::exchange(other.ptr_, nullptr);
      creating_ = std::exchange(other.creating_, false);
      creation_lock_ = std::exchange(other.creation_lock_, std::nullopt);
    }
    return *this;
  }

  // The segment's name in the shared-memory namespace (ShmObjectName).
  const std::string& name() const { return shm_name_; }

  void* ptr() { return ptr_; }

  const void* ptr() const { return ptr_; }

  SharedMemoryMode mode() const { return mode_; }

  // CREATE: the contents are published; releases the creation lock this
  // mapping took (removing its file first in a shared-memory namespace, a
  // "/~" name, so a namespace leaves none behind). No-op otherwise.
  void finish_creation() noexcept {
    creating_ = false;
    release_creation_lock();
  }

  // CREATE, before finish_creation(): unmaps, unlinks the object under the
  // creation lock, then releases the lock this mapping took (as
  // finish_creation() does). No-op otherwise. `unlink`, when given, makes
  // the unlink instead of shm_unlink (RTMSQueue routes every outright unlink
  // of its open() through one function).
  void abandon_creation(
      void (*unlink)(const char*) noexcept = nullptr) noexcept {
    if (!creating_) return;
    creating_ = false;
    reset();
    unlink_created(unlink);
  }

 private:
  // Bounded so a real mismatch is still reported promptly: 200 x 250us.
  static constexpr int kAttachAttempts = 200;
  static constexpr long kAttachRetryNs = 250L * 1000L;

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

  void release_creation_lock() noexcept {
    if (!creation_lock_) return;
    if (shm_name_.starts_with("/~")) creation_lock_->RemoveFile();
    creation_lock_.reset();
  }

  // A create that failed or was abandoned: unlinks the object this mapping
  // created, still under the creation lock (this mapping's, or the one the
  // caller holds), then releases this mapping's lock.
  void unlink_created(void (*unlink)(const char*) noexcept = nullptr) noexcept {
    if (unlink != nullptr) {
      unlink(shm_name_.c_str());
    } else {
      shm_unlink(shm_name_.c_str());
    }
    release_creation_lock();
  }

  // Opens the name, attaching when it exists; when absent, takes the name's
  // creation lock (creation_lock_) and creates it exclusively. A name the
  // create finds (EEXIST), made meanwhile by another creator, can be gone by
  // the next attach (ENOENT), unlinked by its last holder or its failed
  // creator, and is then free to create, so the two are retried; the lock is
  // released between them. mode_ says which succeeded; -1 with errno set when
  // neither does. Throws when the lock stays held (ShmNameLock::Acquire).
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

  // The same under a lock the caller holds, create first: an object the
  // create finds was made by a process that takes no lock, and is attached
  // (mode_ ATTACH) for the caller to refuse.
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

  // `held`: the name's lock, held by the caller; null to take it here when
  // the mapping creates.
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

      if (mode_ != SharedMemoryMode::ATTACH) {
        return -1;
      }
      if (shm_fd == -1) {
        const int err = errno;
        std::fprintf(stderr, "shm_open failed on attach for %s: %s\n",
                     shm_name_.c_str(), std::strerror(err));
        return -1;
      }

      // Mapping more than the creator allocated faults on access,
      // so refuse instead of handing back a landmine.
      //
      // shm_open publishes the name before the creator can call
      // ftruncate, so a peer starting at the same moment can arrive
      // between the two and measure a segment that is still empty.
      // That window is microseconds wide; a genuinely wrong segment
      // stays wrong, so waiting briefly separates the two without
      // masking either. If the creator fails ftruncate and unlinks
      // the 0-byte segment, drop the dead inode and re-open so we
      // can create a fresh segment or attach to a replacement creator.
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
        if (attempts_remaining > 0) {
          sleep_attach_retry();
        }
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

      if (sized) {
        break;
      }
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

    // The Linux Programming Interface — Michael Kerrisk
    // Says we can close mmap after mapping.
    if (close(shm_fd) == -1) {
      std::perror("failed to close shm_fd");
      munmap(shm_addr, size_);
      if (created) unlink_created();
      return -1;
    }

    // Registered so a realtime loop keeps it resident (residency.h): made
    // resident here when the process already asked, or when it asks later.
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
  std::string shm_name_{"error"};
  std::size_t size_{0};
  SharedMemoryMode mode_{SharedMemoryMode::CREATE};
  void* ptr_ = nullptr;
  // CREATE, until finish_creation() or abandon_creation().
  bool creating_{false};
  // The name's creation lock, when this mapping took it to create.
  std::optional<talos::memory::ShmNameLock> creation_lock_;
};
