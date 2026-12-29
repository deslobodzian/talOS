#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <sys/types.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <pthread.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#endif

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "talOS/memory/lock_file.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/rtms_internal.h"

namespace talos::rtms_detail {
namespace {

// Counts the forks this process descends through: a pthread_atfork child
// handler bumps it, so a queue that records it at open() tells a forked
// child's copy of itself with one relaxed load, where getpid() would be a
// system call on every write. Registered at the first open(), before any
// queue can be copied by a fork.
std::atomic<std::uint64_t> fork_generation{0};
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
              "bumped in a forked child, where only lock-free operations are "
              "safe");

#if !defined(_WIN32)
void BumpForkGeneration() {
  fork_generation.fetch_add(1, std::memory_order_relaxed);
}
#endif

}  // namespace

std::uint64_t OwnPid() {
#if defined(_WIN32)
  return static_cast<std::uint64_t>(::GetCurrentProcessId());
#else
  return static_cast<std::uint64_t>(::getpid());
#endif
}

std::uint64_t ForkGeneration() {
  return fork_generation.load(std::memory_order_relaxed);
}

std::uint64_t RegisterForkGeneration() {
#if defined(_WIN32)
  return ForkGeneration();
#else
  static const bool registered =
      ::pthread_atfork(nullptr, nullptr, &BumpForkGeneration) == 0;
  if (!registered) {
    throw std::runtime_error(
        "RTMS: cannot register the fork handler that keeps a forked child "
        "off its parent's queues");
  }
  return ForkGeneration();
#endif
}

std::uint64_t OwnProcess() { return talos::OwnProcessWord(); }

bool ProcessAlive(std::uint64_t word) { return talos::ProcessWordAlive(word); }

std::uint64_t ReaderWord(ReaderState state) {
  return (OwnProcess() << kReaderStateBits) | static_cast<std::uint64_t>(state);
}

void ClaimWriter(RTMSHeader& header, const std::string& path) {
  std::uint64_t owner = header.writer.owner_pid.load(std::memory_order_acquire);
  for (;;) {
    if (owner != 0 && ProcessAlive(owner)) {
      throw std::runtime_error(
          "RTMS topic " + path + " already has writer pid " +
          std::to_string(owner & kProcessPidMask) + "; refusing writer pid " +
          std::to_string(OwnPid()));
    }
    if (header.writer.owner_pid.compare_exchange_weak(
            owner, OwnProcess(), std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      return;
    }
  }
}

}  // namespace talos::rtms_detail

namespace {

using talos::memory::kNameLockWaitAttempts;
using talos::memory::ShmNameLock;
using talos::rtms_detail::ClaimWriter;
using talos::rtms_detail::ForkGeneration;
using talos::rtms_detail::kNanosPerSecond;
using talos::rtms_detail::kReaderStateBits;
using talos::rtms_detail::OwnPid;
using talos::rtms_detail::OwnProcess;
using talos::rtms_detail::ProcessAlive;
using talos::rtms_detail::RegisterForkGeneration;

#if !defined(_WIN32)
constexpr mode_t kShmOpenMode = 0666;
#endif
constexpr std::size_t kMaxTopicNameBytes = 30;
constexpr unsigned kSegmentIdHighShift = 32;
constexpr unsigned kSegmentIdPidShift = 16;

// Bounded like SharedMemoryPtr's size wait: a creator initializes a header
// within microseconds, so 50 ms separates "still being created" from "never
// will be" without masking either.
constexpr int kInitAttempts = 200;
constexpr long kInitRetryNs = 250L * 1000L;

// How many times in all, kInitRetryNs apart (at least 1 s), one open() waits
// for live claimants of closing segments to unlink them before giving up
// (RTMSQueue::claimant_wait_attempts_, which tests lower).
// Not a death test -- among processes of one build a live claimant is never
// superseded however long it is descheduled -- only a bound on the wait for
// one that never proceeds (stopped).
constexpr int kClaimantWaitAttempts = 4000;

// How many times a session owner claims and unlinks a standalone segment, or
// loses the race to claim one, before it stops replacing the name and lets
// its create report the name as taken. A pass that waits for a live claimant
// does not count. Without a sleep between passes: only a name recreated as
// fast as it is replaced reaches it.
constexpr int kSessionReplacePasses = 200;

// How an operator clears a segment that a killed standalone process left in
// an older format: no attach replaces it.
std::string Remedy(const std::string& path) {
  return " (stop the processes using it, then shm_unlink " +
         ShmObjectName(path) + ", start a launcher session, or reboot)";
}

std::runtime_error VersionMismatchError(const std::string& path,
                                        std::uint64_t version) {
  return std::runtime_error("RTMS shared-memory version mismatch on " + path +
                            ": segment version " + std::to_string(version) +
                            ", expected " + std::to_string(kRtmsVersion) +
                            Remedy(path));
}

// Minimum prefix needed to identify a talOS RTMS segment and its format
// version, even when an older format had a smaller RTMSHeader.
struct HeaderPrefix {
  std::atomic<std::uint64_t> magic{0};
  std::uint64_t version{0};
};
static_assert(offsetof(RTMSHeader, magic) == offsetof(HeaderPrefix, magic));
static_assert(offsetof(RTMSHeader, version) == offsetof(HeaderPrefix, version));
static_assert(sizeof(HeaderPrefix) ==
              offsetof(RTMSHeader, version) + sizeof(RTMSHeader::version));

// Checks an existing segment's magic/version prefix before SharedMemoryPtr
// refuses a smaller older-version segment by size. Does not wait on a
// segment still being created: if it is absent, too small for the prefix, or
// has not published magic yet, open() proceeds to SharedMemoryPtr.
void ThrowIfVersionMismatch(const std::string& path) {
  std::optional<std::uint64_t> version;
#if defined(_WIN32)
  const std::string win_name =
      talos::memory::Win32ShmObjectName(ShmObjectName(path));
  if (HANDLE handle = ::OpenFileMappingA(FILE_MAP_READ, FALSE, win_name.c_str());
      handle != nullptr) {
    if (void* mapped =
            ::MapViewOfFile(handle, FILE_MAP_READ, 0, 0, sizeof(HeaderPrefix));
        mapped != nullptr) {
      const auto* prefix = static_cast<const HeaderPrefix*>(mapped);
      if (prefix->magic.load(std::memory_order_acquire) == kRtmsMagic) {
        version = prefix->version;
      }
      ::UnmapViewOfFile(mapped);
    }
    ::CloseHandle(handle);
  }
#else
  int fd = -1;
  do {
    fd = ::shm_open(ShmObjectName(path).c_str(), O_RDONLY, kShmOpenMode);
  } while (fd == -1 && errno == EINTR);
  if (fd == -1) return;
  struct stat info {};
  int fstat_rc = -1;
  do {
    fstat_rc = ::fstat(fd, &info);
  } while (fstat_rc < 0 && errno == EINTR);
  if (fstat_rc == 0 && info.st_size >= 0 &&
      static_cast<std::uint64_t>(info.st_size) >= sizeof(HeaderPrefix)) {
    void* mapped =
        ::mmap(nullptr, sizeof(HeaderPrefix), PROT_READ, MAP_SHARED, fd, 0);
    if (mapped != MAP_FAILED) {
      const auto* prefix = static_cast<const HeaderPrefix*>(mapped);
      if (prefix->magic.load(std::memory_order_acquire) == kRtmsMagic) {
        version = prefix->version;
      }
      ::munmap(mapped, sizeof(HeaderPrefix));
    }
  }
  ::close(fd);
#endif
  if (const std::uint64_t found = version.value_or(kRtmsVersion);
      found != kRtmsVersion) {
    throw VersionMismatchError(path, found);
  }
}

// Sleeps one retry interval against an absolute monotonic deadline so signal
// delivery (EINTR) neither collapses the wait nor livelocks relative restarts.
void SleepInitRetry() noexcept {
#if defined(_WIN32)
  std::this_thread::sleep_for(std::chrono::nanoseconds{kInitRetryNs});
#else
  const auto now_ns = [] {
    timespec now{};
    ::clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<std::int64_t>(now.tv_sec) * kNanosPerSecond +
           now.tv_nsec;
  };
  const std::int64_t deadline = now_ns() + kInitRetryNs;
  for (;;) {
    const std::int64_t remaining = deadline - now_ns();
    if (remaining <= 0) return;
    timespec req{static_cast<time_t>(remaining / kNanosPerSecond),
                 static_cast<long>(remaining % kNanosPerSecond)};
    if (::nanosleep(&req, nullptr) == 0 || errno != EINTR) return;
  }
#endif
}

std::string ValidatePath(std::string_view path) {
  std::string_view name = path;
  if (name.starts_with('/')) {
    name.remove_prefix(1);
  }
  if (name.size() > kMaxTopicNameBytes) {
    throw std::invalid_argument(
        "Topic name '" + std::string(path) + "' exceeds limit of " +
        std::to_string(kMaxTopicNameBytes) + " characters after leading slash");
  }
  // Keep the logical topic for diagnostics; every OS boundary applies the
  // shared naming policy (including the process/test namespace).
  return std::string{path};
}

std::string SchemaOf(const RTMSHeader& header) {
  const std::size_t length =
      ::strnlen(header.schema_name, sizeof(header.schema_name));
  return talos::schema::Describe(std::string_view{header.schema_name, length},
                                 header.schema_hash);
}

bool WaitInitialized(const RTMSHeader& header) {
  for (int attempt = 0; attempt < kInitAttempts; ++attempt) {
    if (header.magic.load(std::memory_order_acquire) == kRtmsMagic) return true;
    SleepInitRetry();
  }
  return false;
}

// A mapping of the header of an existing segment (read-only unless opened
// with Access::kWrite), or nothing when the name is absent or too small to
// hold a header within the wait, or when it could not be checked (failed()).
class HeaderView {
 public:
  enum class Access { kRead, kWrite };

  explicit HeaderView(const std::string& path, Access access = Access::kRead) {
    const bool write = access == Access::kWrite;
#if defined(_WIN32)
    const std::string win_name =
        talos::memory::Win32ShmObjectName(ShmObjectName(path));
    const DWORD map_access = write ? FILE_MAP_ALL_ACCESS : FILE_MAP_READ;
    HANDLE handle = ::OpenFileMappingA(map_access, FALSE, win_name.c_str());
    if (handle == nullptr) {
      const DWORD err = ::GetLastError();
      failed_ = err != ERROR_FILE_NOT_FOUND;
      error_ = err == ERROR_ACCESS_DENIED ? EACCES : EIO;
      return;
    }
    present_ = true;
    void* mapped = ::MapViewOfFile(handle, map_access, 0, 0, sizeof(RTMSHeader));
    ::CloseHandle(handle);
    if (mapped != nullptr) {
      header_ = static_cast<RTMSHeader*>(mapped);
      writable_ = write;
    }
#else
    int fd = -1;
    do {
      fd = ::shm_open(ShmObjectName(path).c_str(), write ? O_RDWR : O_RDONLY,
                      kShmOpenMode);
    } while (fd == -1 && errno == EINTR);
    if (fd == -1) {
      failed_ = errno != ENOENT;
      error_ = errno;
      return;
    }
    present_ = true;
    struct stat info {};
    bool sized = false;
    for (int attempt = 0; attempt < kInitAttempts; ++attempt) {
      int fstat_rc = -1;
      do {
        fstat_rc = ::fstat(fd, &info);
      } while (fstat_rc < 0 && errno == EINTR);
      if (fstat_rc < 0) {
        failed_ = true;
        error_ = errno;
        break;
      }
      if (info.st_size >= 0 &&
          static_cast<std::uint64_t>(info.st_size) >= sizeof(RTMSHeader)) {
        sized = true;
        break;
      }
      SleepInitRetry();
    }
    if (sized) {
      void* mapped =
          ::mmap(nullptr, sizeof(RTMSHeader),
                 write ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
      if (mapped != MAP_FAILED) {
        header_ = static_cast<RTMSHeader*>(mapped);
        writable_ = write;
      } else {
        failed_ = true;
        error_ = errno;
      }
    }
    ::close(fd);
#endif
  }
  ~HeaderView() {
    if (header_ != nullptr) {
#if defined(_WIN32)
      ::UnmapViewOfFile(header_);
#else
      ::munmap(header_, sizeof(RTMSHeader));
#endif
    }
  }
  HeaderView(const HeaderView&) = delete;
  HeaderView& operator=(const HeaderView&) = delete;

  // Null when the segment is too small to be an RTMS segment, absent, or
  // could not be checked.
  const RTMSHeader* header() const { return header_; }
  // header(), writable; null unless opened with Access::kWrite.
  RTMSHeader* writable_header() const { return writable_ ? header_ : nullptr; }
  // Whether the name held a segment when it was opened.
  bool present() const { return present_; }
  // Whether the name could not be checked: shm_open failed other than for
  // an absent name, or fstat or mmap failed.
  bool failed() const { return failed_; }
  // The errno of that failure.
  int error() const { return error_; }

 private:
  RTMSHeader* header_{nullptr};
  bool writable_{false};
  bool present_{false};
  bool failed_{false};
  int error_{0};
};

// Why a session owner cannot replace `path`: the claimant `claimant` (a
// process word) counts as still unlinking the segment `name` holds. A
// claimant this process cannot check counts as running whether or not it
// does (process_liveness.h), and its pid may name another process here, so
// the remedy names its pid only when ProcessAlive() looked that pid up.
std::runtime_error SessionClaimantError(const std::string& path,
                                        const std::string& name,
                                        std::uint64_t claimant) {
  const std::string pid = std::to_string(claimant & kProcessPidMask);
  if (talos::ProcessWordCheckable(claimant)) {
    return std::runtime_error("RTMS: a session cannot replace " + path +
                              ": its claimant, pid " + pid +
                              ", is still unlinking it (stop pid " + pid +
                              " or wait for it to exit, then start the "
                              "session again)");
  }
  return std::runtime_error(
      "RTMS: a session cannot replace " + path + ": its claimant, pid " + pid +
      ", which this process cannot check (another pid namespace, or /proc is "
      "not this one's), counts as still unlinking it (once that process is "
      "gone, shm_unlink " +
      name + ", then start the session again)");
}

// Unlinks `path` only while it still names the segment `segment_id`: a
// session may have replaced it since this process mapped it, and that newer
// segment is not ours to remove. Returns whether the name no longer holds
// `segment_id`: true when the name is absent, holds another segment or one
// still being created, or the unlink succeeded; false when the name could
// not be checked or shm_unlink failed.
//
// Run by a closing segment's claimant (kLifetimeClaimantMask) and by a
// session owner's close(). Among processes of one build only the claimant
// unlinks a closing segment, and a session owner's open() replaces a
// standalone segment only as its claimant (RTMSQueue::replace_for_session),
// so none of them can replace the name between the check and the unlink.
// Nor can the other unlinks talOS makes (RTMSQueue::UnlinkOutright): a failed
// creator's of the object it created, and a session owner's of an object that
// published no header of this build or of a previous session's segment: each
// holds the name's creation lock (ShmNameLock), and none removes a published
// standalone segment. An shm_unlink from outside talOS in that interval is
// not excluded.
// `on_verified` is RTMSQueue::on_unlink_verified_.
bool UnlinkIfSame(const std::string& path, std::uint64_t segment_id,
                  void (*on_verified)(std::uint64_t)) {
  {
    const HeaderView view{path};
    if (view.failed()) return false;
    const bool same =
        view.header() != nullptr &&
        view.header()->magic.load(std::memory_order_acquire) == kRtmsMagic &&
        view.header()->segment_id == segment_id;
    if (!same) return true;
  }
  if (on_verified != nullptr) on_verified(segment_id);
#if defined(_WIN32)
  // Pagefile-backed Windows sections disappear automatically once the last
  // mapping handle closes; there is no separate unlink syscall.
  return true;
#else
  return ::shm_unlink(ShmObjectName(path).c_str()) == 0 || errno == ENOENT;
#endif
}

// Run by a claimant whose UnlinkIfSame() returned false, while it still maps
// the segment: gives up this process's claim, leaving the segment closing
// with no claimant, so a later opener claims and unlinks it rather than wait
// for this process to exit.
void GiveUpClaim(RTMSHeader& header) noexcept {
  std::uint64_t claimed = kLifetimeClosing | OwnProcess();
  header.lifetime.compare_exchange_strong(claimed, kLifetimeClosing,
                                          std::memory_order_acq_rel,
                                          std::memory_order_acquire);
}

std::uint64_t NewSegmentId() {
  std::random_device random;
  return (static_cast<std::uint64_t>(random()) << kSegmentIdHighShift) ^
         random() ^ (OwnPid() << kSegmentIdPidShift);
}

bool HeldByLiveProcess(const RTMSHeader& header) {
  if (ProcessAlive(header.writer.owner_pid.load(std::memory_order_acquire))) {
    return true;
  }
  for (const Reader& reader : header.readers) {
    const std::uint64_t word = reader.state.load(std::memory_order_acquire);
    if (word != 0 && ProcessAlive(word >> kReaderStateBits)) return true;
  }
  return false;
}

// Releases one counted attachment to a standalone segment using the CAS
// close protocol. Returns true when this caller dropped the count to zero,
// marking the segment closing with this process as its claimant in the same
// step, so it must unlink the segment (and, if that fails, give up the claim
// while it still maps it). Called once per counted attachment, by the process
// that took the count (owner_process_). A closing word here was claimed from
// the count by a session owner replacing the name
// (RTMSQueue::replace_for_session), which unlinks the segment: the release
// leaves it as it is and returns false.
bool ReleaseCountedLifetime(RTMSHeader& header) noexcept {
  std::uint64_t word = header.lifetime.load(std::memory_order_acquire);
  for (;;) {
    if ((word & kLifetimeClosing) != 0) return false;
    const std::uint64_t count = word & kLifetimeCountMask;
    const std::uint64_t next =
        count <= 1 ? (kLifetimeClosing | OwnProcess()) : word - 1;
    if (header.lifetime.compare_exchange_weak(
            word, next, std::memory_order_acq_rel, std::memory_order_acquire)) {
      return count <= 1;
    }
  }
}

}  // namespace

void (*RTMSQueue::on_reclaim_wait_)(std::uint64_t, int) = nullptr;
void (*RTMSQueue::on_unlink_verified_)(std::uint64_t) = nullptr;
void (*RTMSQueue::on_session_claimed_)(std::uint64_t) = nullptr;
void (*RTMSQueue::on_segment_created_)() = nullptr;
void (*RTMSQueue::on_name_lock_wait_)() = nullptr;
void (*RTMSQueue::on_outright_unlink_)(const char*) = nullptr;

void RTMSQueue::UnlinkOutright(const char* name) noexcept {
  if (on_outright_unlink_ != nullptr) on_outright_unlink_(name);
#if !defined(_WIN32)
  (void)::shm_unlink(name);
#endif
}
int RTMSQueue::name_lock_wait_attempts_ = kNameLockWaitAttempts;
int RTMSQueue::claimant_wait_attempts_ = kClaimantWaitAttempts;

RTMSQueue::RTMSQueue(std::string_view path, std::size_t message_size,
                     std::size_t message_alignment,
                     const talos::schema::Identity& schema, std::size_t slots,
                     RTMSOptions options)
    : path_{ValidatePath(path)},
      slots_{slots},
      message_size_{message_size},
      message_alignment_{message_alignment},
      options_{options} {
  if (message_size == 0 || !is_pow_2(message_alignment)) {
    throw std::invalid_argument("message size and alignment must be valid");
  }
  if (slots < 2 || slots > MAX_SLOTS || !is_pow_2(slots)) {
    throw std::invalid_argument(
        "slots must be a power of two in [2, MAX_SLOTS]");
  }

  if (schema.name.empty() ||
      schema.name.size() > talos::schema::kMaxSchemaName) {
    throw std::invalid_argument(
        "RTMS topic " + std::string{path} + " needs a schema name of 1 to " +
        std::to_string(talos::schema::kMaxSchemaName) + " characters");
  }

  constexpr std::size_t kMaxSize = std::numeric_limits<std::size_t>::max();
  constexpr auto kMaxOff =
      static_cast<std::size_t>(std::numeric_limits<off_t>::max());
  const std::size_t slot_align = rtms_slot_alignment(message_alignment);
  if (sizeof(RTMSHeader) > kMaxSize - (slot_align - 1) ||
      message_size > kMaxSize - (alignof(std::int64_t) - 1)) {
    throw std::overflow_error("RTMS segment size exceeds address space");
  }
  data_offset_ = align_up(sizeof(RTMSHeader), slot_align);
  publish_time_offset_ = rtms_publish_time_offset(message_size);
  if (publish_time_offset_ > kMaxSize - sizeof(std::int64_t)) {
    throw std::overflow_error("RTMS segment size exceeds address space");
  }
  const std::size_t unaligned_stride =
      publish_time_offset_ + sizeof(std::int64_t);
  if (unaligned_stride > kMaxSize - (slot_align - 1)) {
    throw std::overflow_error("RTMS segment size exceeds address space");
  }
  stride_ = align_up(unaligned_stride, slot_align);
  if (stride_ > (kMaxSize - data_offset_) / slots_) {
    throw std::overflow_error("RTMS segment size exceeds address space");
  }
  total_bytes_ = data_offset_ + stride_ * slots_;
  if (total_bytes_ > kMaxOff) {
    throw std::overflow_error("RTMS segment size exceeds off_t range");
  }

  open(schema);
}

void RTMSQueue::open(const talos::schema::Identity& schema) {
  const auto layout_matches = [this](const RTMSHeader& header) {
    return header.version == kRtmsVersion && header.slots == slots_ &&
           header.message_bytes == message_size_ &&
           header.message_alignment == message_alignment_ &&
           header.data_offset == data_offset_ &&
           header.slot_stride == stride_ && header.total_bytes == total_bytes_;
  };
  const auto schema_matches = [&schema](const RTMSHeader& header) {
    return header.schema_hash == schema.hash &&
           std::string_view{
               header.schema_name,
               ::strnlen(header.schema_name, sizeof(header.schema_name))} ==
               schema.name;
  };

  // A session owner holds the name's creation lock from its first look at
  // the name to its segment's publication: no creator acts on the name
  // meanwhile, so it unlinks outright only the object it looked at, and a
  // creator's unlink cannot remove its segment. In a shared-memory namespace
  // it removes the lock file before releasing it, however open() ends.
  struct SessionLock {
    std::optional<ShmNameLock> lock;
    bool namespaced{false};
    ~SessionLock() {
      if (lock && namespaced) lock->RemoveFile();
    }
  } session_lock;
  fork_generation_ = RegisterForkGeneration();
  if (options_.session_owner) {
    const std::string name = ShmObjectName(path_);
    session_lock.namespaced = name.starts_with("/~");
    try {
      session_lock.lock.emplace(ShmNameLock::Acquire(
          name, name_lock_wait_attempts_, on_name_lock_wait_));
    } catch (const std::runtime_error& e) {
      throw std::runtime_error("RTMS: a session cannot create " + path_ + ": " +
                               e.what());
    }
    replace_for_session(*session_lock.lock);
  }

  // How often this open() has waited for a live claimant, whatever segment,
  // and the closing segment it last claimed and tried to unlink.
  int claimant_waits = 0;
  std::optional<std::uint64_t> unlinked_segment_id;
  for (;;) {
    if (!options_.session_owner) {
      ThrowIfVersionMismatch(path_);
    }
    SharedMemoryPtr ptr;
    try {
      ptr = session_lock.lock
                ? SharedMemoryPtr{path_, total_bytes_, *session_lock.lock}
                : SharedMemoryPtr{path_, total_bytes_, on_name_lock_wait_};
    } catch (const std::runtime_error& e) {
      if (!options_.session_owner) {
        ThrowIfVersionMismatch(path_);
      }
      throw std::runtime_error("RTMS: cannot open " + path_ + ": " + e.what());
    }
    auto* header = static_cast<RTMSHeader*>(ptr.ptr());

    if (ptr.mode() == SharedMemoryMode::CREATE) {
      // ptr holds the name's creation lock until the magic is published
      // (finish_creation) or the object unlinked (abandon_creation), so no
      // other creator or session owner acts on the name meanwhile.
      std::uint64_t segment_id = 0;
      try {
        if (on_segment_created_ != nullptr) on_segment_created_();
        segment_id = NewSegmentId();
      } catch (...) {
        ptr.abandon_creation(&RTMSQueue::UnlinkOutright);
        throw;
      }
      // Placement-construct the header in the freshly mapped shared memory.
      header = std::construct_at(header);
      header->version = kRtmsVersion;
      header->segment_id = segment_id;
      header->total_bytes = total_bytes_;
      header->slots = slots_;
      header->message_bytes = message_size_;
      header->message_alignment = message_alignment_;
      header->data_offset = data_offset_;
      header->slot_stride = stride_;
      header->schema_hash = schema.hash;
      std::memcpy(header->schema_name, schema.name.data(), schema.name.size());
      header->lifetime.store(options_.session_owner ? kLifetimeSessionOwned : 1,
                             std::memory_order_relaxed);
      counted_ = !options_.session_owner;
      const std::uint64_t self = OwnProcess();
      header->writer.sequence.store(0, std::memory_order_relaxed);
      header->writer.owner_pid.store(options_.publisher ? self : 0,
                                     std::memory_order_relaxed);
      header->writer.reliable_sequence.store(0, std::memory_order_relaxed);
      header->waiters.mask.store(0, std::memory_order_relaxed);
      for (auto& reader : header->readers) {
        reader.sequence.store(0, std::memory_order_relaxed);
        reader.state.store(0, std::memory_order_relaxed);
        reader.wake_id.store(0, std::memory_order_relaxed);
      }
      // Last, so an attacher that sees the magic sees everything above.
      header->magic.store(kRtmsMagic, std::memory_order_release);
      ptr.finish_creation();
      owner_process_ = self;
      ptr_ = std::move(ptr);
      header_ = header;
      if (options_.publisher) (void)wake_sender_.open();
      return;
    }

    if (options_.session_owner) {
      throw std::runtime_error("RTMS: another process created " + path_ +
                               " while the session was creating it");
    }
    if (!WaitInitialized(*header)) {
      throw std::runtime_error(
          "RTMS shared memory " + path_ +
          " is not a talOS segment of this build's format (or its creator "
          "died initializing it); stop the processes using it, or remove it "
          "with shm_unlink, and restart");
    }
    if (header->version != kRtmsVersion) {
      throw VersionMismatchError(path_, header->version);
    }
    if (!layout_matches(*header)) {
      throw std::runtime_error(
          "RTMS shared-memory layout mismatch on " + path_ +
          ": this process was built against a different message layout than "
          "the segment's creator (" +
          std::to_string(header->message_bytes) + " bytes, " +
          std::to_string(header->slots) + " slots, here " +
          std::to_string(message_size_) + " bytes, " + std::to_string(slots_) +
          " slots)" + Remedy(path_));
    }
    if (!schema_matches(*header)) {
      throw std::runtime_error("RTMS schema mismatch on " + path_ +
                               ": the segment carries " + SchemaOf(*header) +
                               ", this process uses " +
                               talos::schema::Describe(schema) + Remedy(path_));
    }

    bool closing = false;
    std::uint64_t word = header->lifetime.load(std::memory_order_acquire);
    for (;;) {
      if ((word & kLifetimeSessionOwned) != 0) {
        counted_ = false;
        break;
      }
      if ((word & kLifetimeClosing) != 0) {
        closing = true;
        break;
      }
      if (header->lifetime.compare_exchange_weak(word, word + 1,
                                                 std::memory_order_acq_rel,
                                                 std::memory_order_acquire)) {
        counted_ = true;
        break;
      }
    }
    if (closing) {
      const std::uint64_t segment_id = header->segment_id;
      // This opener tried to unlink it, yet the name still holds it: give up.
      if (unlinked_segment_id == segment_id) break;
      // Its claimant, the last holder or an opener that took it over, is the
      // one process that unlinks it; the next shm_open creates a fresh
      // segment once the name is gone. Among processes of one build a live
      // claimant is waited for however long it is descheduled, never
      // superseded: an unlink in its place could race its own and remove a
      // segment created meanwhile.
      const std::uint64_t claimant = word & kLifetimeClaimantMask;
      if (claimant != 0 && ProcessAlive(claimant)) {
        if (claimant_waits >= claimant_wait_attempts_) break;
        ++claimant_waits;
        if (on_reclaim_wait_ != nullptr) {
          on_reclaim_wait_(segment_id, claimant_waits);
        }
        SleepInitRetry();
        continue;
      }
      // A claimant killed before unlinking it never will, and one whose
      // unlink failed gave its claim up. The count reached zero, so no queue
      // is attached (unless a session owner claimed it from its holders and
      // was killed before unlinking it, or gave its claim up when its unlink
      // failed): unless a live process still holds its writer claim or a
      // reader slot, this opener claims it from the dead claimant (or from
      // none) and unlinks it, under UnlinkIfSame()'s condition only this
      // segment and not a newer one under the name. An opener that loses the
      // claim retries and finds the winner, alive, unlinking it.
      if (HeldByLiveProcess(*header)) break;
      if (header->lifetime.compare_exchange_strong(
              word, kLifetimeClosing | OwnProcess(), std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        std::fprintf(stderr,
                     "rtms: reclaiming shared memory %s, whose claimant "
                     "died or gave up before unlinking it\n",
                     path_.c_str());
        if (!UnlinkIfSame(path_, segment_id, on_unlink_verified_)) {
          GiveUpClaim(*header);
        }
        unlinked_segment_id = segment_id;
      }
      continue;
    }
    if (options_.publisher) {
      try {
        ClaimWriter(*header, path_);
      } catch (...) {
        if (counted_) {
          const std::uint64_t segment_id = header->segment_id;
          counted_ = false;
          if (ReleaseCountedLifetime(*header) &&
              !UnlinkIfSame(path_, segment_id, on_unlink_verified_)) {
            GiveUpClaim(*header);
          }
        }
        throw;
      }
    }
    owner_process_ = OwnProcess();
    ptr_ = std::move(ptr);
    header_ = header;
    if (options_.publisher) {
      (void)wake_sender_.open();
      wake_all_readers();
    }
    return;
  }
  throw std::runtime_error(
      "RTMS: " + path_ +
      " stayed closing; its claimant never unlinked it, or a live process "
      "still holds it" +
      Remedy(path_));
}

void RTMSQueue::replace_for_session(ShmNameLock& lock) {
  const std::string name = ShmObjectName(path_);
  // How often this open() has waited for a live claimant, whatever segment,
  // and how many other passes it has made (kSessionReplacePasses).
  int claimant_waits = 0;
  int replace_passes = 0;
  for (;;) {
    const HeaderView view{path_, HeaderView::Access::kWrite};
    // An object the session cannot look at is not the session's to unlink:
    // it may be another process's published segment.
    if (view.failed()) {
      throw std::runtime_error(
          "RTMS: a session cannot replace " + path_ +
          ": it cannot open or map " + name + " (" +
          std::strerror(view.error()) +
          "); remove it with shm_unlink as its owner, then start the session "
          "again");
    }
    if (!view.present()) return;  // nothing to replace
    RTMSHeader* header = view.writable_header();
    // Not a segment whose lifetime word this build can read (too small,
    // never published its magic, or of another version), or a previous
    // session's: no standalone claimant of this build unlinks it, so the
    // session does. Under the name's creation lock no creator of this build
    // acts on the name, so the object it unlinks is the one it looked at.
    if (header == nullptr || !WaitInitialized(*header) ||
        header->version != kRtmsVersion) {
      UnlinkOutright(name.c_str());
      return;
    }
    std::uint64_t word = header->lifetime.load(std::memory_order_acquire);
    if ((word & kLifetimeSessionOwned) != 0) {
      UnlinkOutright(name.c_str());
      return;
    }
    // A standalone segment. Its live claimant is the one process that
    // unlinks it, and is waited for as an opener waits for it, never
    // superseded: its unlink could follow this session's segment's creation.
    const std::uint64_t segment_id = header->segment_id;
    const std::uint64_t claimant = word & kLifetimeClaimantMask;
    if ((word & kLifetimeClosing) != 0 && claimant != 0 &&
        ProcessAlive(claimant)) {
      if (claimant_waits >= claimant_wait_attempts_) {
        throw SessionClaimantError(path_, name, claimant);
      }
      ++claimant_waits;
      if (on_reclaim_wait_ != nullptr) {
        on_reclaim_wait_(segment_id, claimant_waits);
      }
      // Claimants take no lock; creators of the name may proceed meanwhile
      // and are looked at, under the lock retaken, on the next pass.
      { const ShmNameLock released = std::move(lock); }
      SleepInitRetry();
      try {
        lock = ShmNameLock::Acquire(name, name_lock_wait_attempts_,
                                    on_name_lock_wait_);
      } catch (const std::runtime_error& e) {
        throw std::runtime_error("RTMS: a session cannot create " + path_ +
                                 ": " + e.what());
      }
      continue;
    }
    // Attached queues (a count), or a claimant that died or gave its claim
    // up: this session owner becomes the claimant, so no holder that closes
    // afterwards unlinks the name (ReleaseCountedLifetime), and unlinks it.
    // Holders keep their mapping of the unlinked segment until they close.
    if (++replace_passes > kSessionReplacePasses) return;
    if (!header->lifetime.compare_exchange_strong(
            word, kLifetimeClosing | OwnProcess(), std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      continue;
    }
    if (on_session_claimed_ != nullptr) on_session_claimed_(segment_id);
    // On failure the name may still hold it, and open() then fails as it
    // does on a name taken while the session creates it.
    if (!UnlinkIfSame(path_, segment_id, on_unlink_verified_)) {
      GiveUpClaim(*header);
      return;
    }
    // The name no longer holds the claimed segment, but may hold one created
    // since (its claimant unlinked it before this claim, and an opener
    // created another): look again until the name is free.
  }
}

void RTMSQueue::close() noexcept {
  if (header_ == nullptr) return;
  // A forked child inherits its parent's RTMSQueue objects without having
  // opened its own attachment: it must not release the parent's reader slots,
  // writer claim, counted lifetime, or session-owned segment.
  const bool owns_attachment = owner_process_ == OwnProcess();
  std::uint64_t segment_id = 0;
  bool unlink = false;
  if (owns_attachment) {
    for (std::size_t id = 0; id < MAX_READERS; ++id) {
      if (registered_[id] != 0) release_reader(id);
    }
    if (options_.publisher) {
      std::uint64_t expected = owner_process_;
      header_->writer.owner_pid.compare_exchange_strong(
          expected, 0, std::memory_order_acq_rel);
    }
    segment_id = header_->segment_id;
    unlink = options_.session_owner;
    if (counted_) {
      unlink = ReleaseCountedLifetime(*header_);
    }
  }
  // Unlinked while still mapped, so a claim whose unlink failed can be given
  // up (a session-owned segment has no claim to give up).
  if (unlink && !UnlinkIfSame(path_, segment_id, on_unlink_verified_)) {
    GiveUpClaim(*header_);
  }
  registered_.fill(0);
  wake_sender_.reset();
  wake_targets_.fill({});
  header_ = nullptr;
  counted_ = false;
  owner_process_ = 0;
  ptr_ = SharedMemoryPtr{};
}

RTMSQueue::RTMSQueue(RTMSQueue&& other) noexcept
    : path_{std::move(other.path_)},
      slots_{other.slots_},
      message_size_{other.message_size_},
      message_alignment_{other.message_alignment_},
      data_offset_{other.data_offset_},
      publish_time_offset_{other.publish_time_offset_},
      stride_{other.stride_},
      total_bytes_{other.total_bytes_},
      options_{other.options_},
      header_{std::exchange(other.header_, nullptr)},
      ptr_{std::move(other.ptr_)},
      counted_{std::exchange(other.counted_, false)},
      owner_process_{std::exchange(other.owner_process_, 0)},
      fork_generation_{other.fork_generation_},
      registered_{std::exchange(other.registered_, {})},
      wake_sender_{std::move(other.wake_sender_)},
      wake_targets_{std::exchange(other.wake_targets_, {})},
      wakes_sent_{std::exchange(other.wakes_sent_, 0)},
      wake_failures_{
          other.wake_failures_.exchange(0, std::memory_order_relaxed)} {}

RTMSQueue& RTMSQueue::operator=(RTMSQueue&& other) noexcept {
  if (this != &other) {
    close();
    path_ = std::move(other.path_);
    slots_ = other.slots_;
    message_size_ = other.message_size_;
    message_alignment_ = other.message_alignment_;
    data_offset_ = other.data_offset_;
    publish_time_offset_ = other.publish_time_offset_;
    stride_ = other.stride_;
    total_bytes_ = other.total_bytes_;
    options_ = other.options_;
    header_ = std::exchange(other.header_, nullptr);
    ptr_ = std::move(other.ptr_);
    counted_ = std::exchange(other.counted_, false);
    owner_process_ = std::exchange(other.owner_process_, 0);
    fork_generation_ = other.fork_generation_;
    registered_ = std::exchange(other.registered_, {});
    wake_sender_ = std::move(other.wake_sender_);
    wake_targets_ = std::exchange(other.wake_targets_, {});
    wakes_sent_ = std::exchange(other.wakes_sent_, 0);
    wake_failures_.store(
        other.wake_failures_.exchange(0, std::memory_order_relaxed),
        std::memory_order_relaxed);
  }
  return *this;
}

RTMSQueue::~RTMSQueue() { close(); }

bool RTMSQueue::opened_here() const {
  return fork_generation_ == ForkGeneration();
}

std::string_view RTMSQueue::schema_name() const {
  return std::string_view{
      header_->schema_name,
      ::strnlen(header_->schema_name, sizeof(header_->schema_name))};
}
