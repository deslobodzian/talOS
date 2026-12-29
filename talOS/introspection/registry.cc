#include "talOS/introspection/registry.h"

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
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>

#include "talOS/events/manifest.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/names.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/realtime_outcome.h"
#include "talOS/rtms/process_liveness.h"

namespace talos::introspect {

namespace {

// kLivenessTimeout in the registry's heartbeat unit (monotonic_now_ns).
constexpr std::int64_t kLivenessTimeoutNs =
    std::chrono::nanoseconds{kLivenessTimeout}.count();
constexpr std::uint32_t kLockRetryPollUs = 1000;
#if !defined(_WIN32)
constexpr mode_t kPermissionBitsMask = 07777;
#endif
constexpr std::uint64_t kInitializing = 1;
constexpr std::size_t kNodeRecordSizeBytes = 12672;
constexpr std::size_t kRegistryHeaderSizeBytes = 405568;
constexpr std::uint32_t kRealtimeTierMask = 0x3u;
constexpr std::uint32_t kRealtimeRequestedShift = 2;
constexpr std::uint32_t kRealtimeRequestedBit = 1u << kRealtimeRequestedShift;
constexpr std::uint32_t kRealtimeRefusedShift = 3;
constexpr std::uint32_t kRealtimeRefusedBits = 5;

static_assert((kFlagOutputsHeld & kFlagRealtimeMask) == 0);
static_assert((kFlagLogGap & (kFlagRealtimeMask | kFlagOutputsHeld)) == 0);
static_assert((kFlagQuiesced &
               (kFlagRealtimeMask | kFlagOutputsHeld | kFlagLogGap)) == 0);
static_assert(process::kAllSteps < (1u << kRealtimeRefusedBits),
              "refused steps must fit in kFlagRealtimeMask");
static_assert(static_cast<std::uint32_t>(process::LoopTier::kBridge) + 1u <=
                  kRealtimeTierMask,
              "tier + 1 must fit in two bits");
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
              "the registry is read across processes without a lock");
static_assert(std::atomic<std::int64_t>::is_always_lock_free);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(std::atomic<std::int32_t>::is_always_lock_free);
static_assert(std::is_standard_layout_v<RegistryHeader>);
static_assert(std::is_standard_layout_v<SourceRecord>);
static_assert(offsetof(SourceRecord, flags) ==
              offsetof(SourceRecord, alignment) + sizeof(std::uint32_t));
static_assert(sizeof(std::atomic<std::uint32_t>) == sizeof(std::uint32_t));
static_assert(offsetof(NodeRecord, sample_seq) ==
              offsetof(NodeRecord, declared_source_count) +
                  sizeof(std::uint32_t));
static_assert(offsetof(NodeRecord, start_wall_ns) ==
              offsetof(NodeRecord, sample_seq) + sizeof(std::uint32_t));
// Segment sizes are ABI-pinned; changing either bumps kRegistryVersion.
static_assert(sizeof(std::atomic<std::uint64_t>) == sizeof(std::uint64_t));
static_assert(alignof(std::atomic<std::uint64_t>) == alignof(std::uint64_t));
static_assert(std::is_standard_layout_v<NodeRecord>);
static_assert(alignof(NodeRecord) == kNodeRecordAlignBytes);
static_assert(sizeof(NodeRecord) == kNodeRecordSizeBytes);
static_assert(sizeof(RegistryHeader) == kRegistryHeaderSizeBytes);

void ValidateInitialized(const RegistryHeader* header,
                         const std::string& path) {
  if (header->magic.load(std::memory_order_acquire) != kMagic) {
    throw std::runtime_error("registry " + path +
                             " has not been initialized by a writer");
  }
  if (header->version != kRegistryVersion ||
      header->node_record_bytes != sizeof(NodeRecord) ||
      header->source_record_bytes != sizeof(SourceRecord)) {
    throw std::runtime_error(
        "registry " + path +
        " was created by a process with a different record layout");
  }
}

void InitializeRegistry(RegistryHeader* header, const std::string& path,
                        const RegistryTestHooks* test_hooks) {
  if (header->magic.load(std::memory_order_acquire) != kMagic) {
    // No committed registry exists, and the file lock excludes any live
    // initializer. Reset all residue, even if its owner died mid-reset.
    ::new (header) RegistryHeader{};
    header->magic.store(kInitializing, std::memory_order_relaxed);
    header->version = kRegistryVersion;
    if (test_hooks != nullptr && test_hooks->initializing != nullptr) {
      test_hooks->initializing(header);
    }
    header->node_capacity = static_cast<std::uint32_t>(kMaxNodes);
    header->source_capacity = static_cast<std::uint32_t>(kMaxSourcesPerNode);
    header->node_record_bytes = sizeof(NodeRecord);
    header->source_record_bytes = sizeof(SourceRecord);
    header->magic.store(kMagic, std::memory_order_release);
  }
  ValidateInitialized(header, path);
}

#if defined(_WIN32)
// File-backed registry segment beside the lock file in LockDirectory(), so
// PrepareRegistry()'s initialized header persists across process boundaries
// until RemoveRegistryUnlessHeld() / RegistryMapping::unlink() removes it.
std::string RegistryBackingPath(std::string_view mapped) {
  while (mapped.starts_with('/')) mapped.remove_prefix(1);
  return LockDirectory() + "\\talos-shm-" + std::string{mapped} + ".shm";
}
#else
void ShareRegistrySegment(int fd, const struct stat& status) {
  if (status.st_uid == ::geteuid() &&
      (status.st_mode & kPermissionBitsMask) != kRegistryMode) {
    static_cast<void>(::fchmod(fd, kRegistryMode));
  }
}
#endif

// Layout version history (kRegistryVersion):
// - v1 -> v2: NodeRecord added SelectionRecord array (changed sizeof).
// - v2 -> v3: heartbeat switched from wall clock to host monotonic clock.
// - v3 -> v4: NodeRecord added pid_start for immediate dead-claimant sweep.
// - v4 -> v5: pid narrowed to kProcessPidBits with pid namespace in pid_start.
// - v5 -> v6: added wake_failures/stalled_arms/wake_fallbacks in former tail
//   padding (older writers did not zero tail padding on claim).
// - v6 -> v7: SourceRecord added last_exec_ns, max_exec_ns,
// timer_overrun_count.
// - Reused zero-initialized reserved words / previously-clear flag bits did
//   not bump the version: SourceRecord::flags (former reserved), sample_seq
//   (former reserved), kFlagRecorderFailed/kFlagLogCapped/kFlagLogGap,
//   kFlagRealtimeMask, kFlagOutputsHeld, kFlagQuiesced, and new SourceFlagBits.

// Frees every slot whose owner is gone (dead/reused pid or stale heartbeat) or
// abandoned mid-claim while RegistryLock is held.
void SweepStaleSlots(RegistryHeader* header) {
  const std::int64_t now = monotonic_now_ns();
  for (std::size_t i = 0; i < kMaxNodes; ++i) {
    NodeRecord& record = header->nodes[i];
    const std::uint64_t state = record.state.load(std::memory_order_acquire);
    // A live claimant holds RegistryLock until its state commit. Under that
    // lock any remaining CLAIMING row is abandoned, even if death preceded its
    // first pid or heartbeat store. Reclaim immediately.
    if (state == static_cast<std::uint64_t>(SlotState::CLAIMING)) {
      record.state.store(static_cast<std::uint64_t>(SlotState::FREE),
                         std::memory_order_release);
      continue;
    }
    if (state != static_cast<std::uint64_t>(SlotState::ACTIVE)) {
      continue;
    }
    // Evaluate liveness while state remains ACTIVE (never flipping through
    // CLAIMING) and store FREE directly only when confirmed gone.
    const std::uint64_t claimant =
        (record.pid_start.load(std::memory_order_relaxed) << kProcessPidBits) |
        record.pid.load(std::memory_order_relaxed);
    const auto& beat = record.heartbeat_monotonic_ns;
    if (now - beat.load(std::memory_order_relaxed) < kLivenessTimeoutNs &&
        talos::ProcessWordAlive(claimant)) {
      continue;
    }
    record.state.store(static_cast<std::uint64_t>(SlotState::FREE),
                       std::memory_order_release);
  }
}

// The FREE slot with the oldest heartbeat, taken (CLAIMING); null when none is
// free.
NodeRecord* ClaimOldestFreeSlot(RegistryHeader* header) {
  for (std::size_t attempt = 0; attempt < kMaxNodes; ++attempt) {
    NodeRecord* oldest = nullptr;
    std::int64_t oldest_beat = 0;
    for (std::size_t i = 0; i < kMaxNodes; ++i) {
      NodeRecord& record = header->nodes[i];
      if (record.state.load(std::memory_order_acquire) !=
          static_cast<std::uint64_t>(SlotState::FREE)) {
        continue;
      }
      const std::int64_t beat =
          record.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
      if (oldest == nullptr || beat < oldest_beat) {
        oldest = &record;
        oldest_beat = beat;
      }
    }
    if (oldest == nullptr) return nullptr;
    std::uint64_t expected = static_cast<std::uint64_t>(SlotState::FREE);
    if (oldest->state.compare_exchange_strong(
            expected, static_cast<std::uint64_t>(SlotState::CLAIMING),
            std::memory_order_acq_rel)) {
      return oldest;
    }
  }
  return nullptr;
}

NodeRecord* ClaimSlotWhere(RegistryHeader* header, SlotState from,
                           bool require_stale) {
  const std::int64_t now = monotonic_now_ns();
  for (std::size_t i = 0; i < kMaxNodes; ++i) {
    NodeRecord& record = header->nodes[i];
    if (require_stale) {
      const std::int64_t beat =
          record.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
      if (now - beat < kLivenessTimeoutNs) continue;
    }
    std::uint64_t expected = static_cast<std::uint64_t>(from);
    if (record.state.compare_exchange_strong(
            expected, static_cast<std::uint64_t>(SlotState::CLAIMING),
            std::memory_order_acq_rel)) {
      return &record;
    }
  }
  return nullptr;
}

// Takes a stale FREE slot, else the oldest FREE slot (preserving recently
// released rows so the launcher can read their final counters after reap),
// else a stale ACTIVE slot that went quiet after SweepStaleSlots.
NodeRecord* ClaimSlot(RegistryHeader* header,
                      const NodeRegistration::Identity& identity,
                      const RegistryTestHooks* test_hooks) {
  SweepStaleSlots(header);
  NodeRecord* record = ClaimSlotWhere(header, SlotState::FREE, true);
  if (record == nullptr) record = ClaimOldestFreeSlot(header);
  if (record == nullptr) {
    record = ClaimSlotWhere(header, SlotState::ACTIVE, true);
  }
  if (record == nullptr) return nullptr;

  // Bump generation immediately after CLAIMING so concurrent owns_slot() /
  // CopyStable() observers see the ownership transition before any metadata or
  // pid writes land.
  record->generation.fetch_add(1, std::memory_order_acq_rel);

  if (test_hooks != nullptr && test_hooks->claiming != nullptr) {
    test_hooks->claiming(record);
  }

  const std::uint64_t process = talos::OwnProcessWord();
  record->pid.store(process & kProcessPidMask, std::memory_order_relaxed);
  record->pid_start.store(process >> kProcessPidBits,
                          std::memory_order_relaxed);
  record->session_id = identity.session_id;
  record->start_wall_ns = wall_now_ns();
  copy_name(record->name, kMaxNameBytes, identity.name);
  copy_name(record->target, kMaxTargetBytes, identity.target);
  record->flags.store(identity.flags, std::memory_order_relaxed);
  record->source_count.store(0, std::memory_order_relaxed);
  record->declared_source_count.store(0, std::memory_order_relaxed);
  record->selection_count.store(0, std::memory_order_relaxed);
  record->declared_selection_count.store(0, std::memory_order_relaxed);
  record->dispatch_count.store(0, std::memory_order_relaxed);
  record->wake_failures.store(0, std::memory_order_relaxed);
  record->stalled_arms.store(0, std::memory_order_relaxed);
  record->wake_fallbacks.store(0, std::memory_order_relaxed);
  // A recycled slot may hold an odd sequence from a writer that died
  // mid-sample; a fresh claim is quiescent by definition.
  record->sample_seq.store(0, std::memory_order_relaxed);
  record->heartbeat_monotonic_ns.store(monotonic_now_ns(),
                                       std::memory_order_relaxed);

  record->state.store(static_cast<std::uint64_t>(SlotState::ACTIVE),
                      std::memory_order_release);
  return record;
}

}  // namespace

std::uint32_t RealtimeFlags(const process::RealtimeOutcome& outcome) {
  const std::uint32_t tier = static_cast<std::uint32_t>(outcome.tier) + 1u;
  const std::uint32_t requested = outcome.requested ? 1u : 0u;
  const auto refused =
      static_cast<std::uint32_t>(outcome.refused & process::kAllSteps);
  return (tier | (requested << kRealtimeRequestedShift) |
          (refused << kRealtimeRefusedShift))
         << kFlagRealtimeShift;
}

std::optional<process::RealtimeOutcome> RealtimeOf(std::uint32_t flags) {
  const std::uint32_t bits = (flags & kFlagRealtimeMask) >> kFlagRealtimeShift;
  if ((bits & kRealtimeTierMask) == 0) return std::nullopt;
  return process::RealtimeOutcome{
      .tier = static_cast<process::LoopTier>((bits & kRealtimeTierMask) - 1u),
      .requested = (bits & kRealtimeRequestedBit) != 0,
      .refused = static_cast<std::uint8_t>(bits >> kRealtimeRefusedShift)};
}

std::int64_t wall_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

std::int64_t monotonic_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void copy_name(char* destination, std::size_t capacity,
               std::string_view value) {
  const std::size_t n =
      value.size() < capacity - 1 ? value.size() : capacity - 1;
  std::memcpy(destination, value.data(), n);
  std::memset(destination + n, 0, capacity - n);
}

std::string read_name(const char* value, std::size_t capacity) {
  const std::size_t n = ::strnlen(value, capacity);
  return std::string{value, n};
}

RegistryLock::RegistryLock(const std::string& mapped_path)
    : RegistryLock(mapped_path, std::nullopt) {}

RegistryLock::RegistryLock(const std::string& mapped_path,
                           std::optional<std::chrono::milliseconds> wait,
                           const RegistryTestHooks* test_hooks) {
  // Namespace selection is entirely ShmObjectName's job: the lock file is
  // named after its mapped result.
  const std::string file_path = LockFilePath(mapped_path);
  const auto waited = wait.value_or(std::chrono::milliseconds::zero());
  const auto deadline = std::chrono::steady_clock::now() + waited;
  const bool non_blocking = wait.has_value();
  // A lock on a file unlinked meanwhile (a /tmp cleaner) excludes nobody who
  // opens the path anew, so verify LockFileIsCurrent after acquiring the lock.
  for (;;) {
    // Locking does not require write access, so open read-only: any process
    // that may read it can lock it, whichever user created it.
#if defined(_WIN32)
    fd_ = OpenLockFile(file_path, _O_RDONLY);
#else
    fd_ = OpenLockFile(file_path, O_RDONLY);
#endif
    if (fd_ < 0) {
      throw std::runtime_error("registry lock open failed for " + file_path +
                               ": " + std::strerror(errno));
    }
    if (test_hooks != nullptr && test_hooks->lock_file_opened != nullptr) {
      test_hooks->lock_file_opened();
      test_hooks = nullptr;
    }
    while (LockFileExclusive(fd_, non_blocking) < 0) {
      const int error = errno;
      if (error == EINTR) continue;
      if (error == EWOULDBLOCK && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(
            std::chrono::microseconds{kLockRetryPollUs});
        continue;
      }
#if defined(_WIN32)
      ::_close(fd_);
#else
      ::close(fd_);
#endif
      fd_ = -1;
      if (error == EWOULDBLOCK) {
        throw std::runtime_error("registry lock " + file_path +
                                 " has been held for " +
                                 std::to_string(waited.count()) +
                                 " ms by another process, likely one "
                                 "stopped while it registered a node");
      }
      throw std::runtime_error("registry lock failed for " + file_path + ": " +
                               std::strerror(error));
    }
    if (LockFileIsCurrent(fd_, file_path)) return;
#if defined(_WIN32)
    ::_close(fd_);
#else
    ::close(fd_);
#endif
    fd_ = -1;
  }
}

RegistryLock::~RegistryLock() {
  if (fd_ >= 0) {
#if defined(_WIN32)
    ::_close(fd_);
#else
    ::close(fd_);
#endif
  }
}

RegistryMapping::RegistryMapping(std::string_view path, bool read_only,
                                 const RegistryTestHooks* test_hooks)
    : path_{ShmObjectName(path)} {
  // Only writers take RegistryLock; readers validate kMagic (release-stored
  // last) so a stalled writer can never block the launcher or viewers.
  std::optional<RegistryLock> lock;
  if (!read_only) lock.emplace(path_);
  map(read_only, test_hooks);
}

RegistryMapping::RegistryMapping(std::string_view path,
                                 const RegistryLock& held,
                                 const RegistryTestHooks* test_hooks)
    : path_{ShmObjectName(path)} {
  static_cast<void>(held);
  map(false, test_hooks);
}

RegistryMapping::~RegistryMapping() {
  if (header_ != nullptr) {
#if defined(_WIN32)
    ::UnmapViewOfFile(header_);
#else
    ::munmap(header_, sizeof(RegistryHeader));
#endif
  }
}

RegistryMapping::RegistryMapping(RegistryMapping&& other) noexcept
    : path_{std::move(other.path_)},
      header_{std::exchange(other.header_, nullptr)} {}

RegistryMapping& RegistryMapping::operator=(RegistryMapping&& other) noexcept {
  if (this != &other) {
    if (header_ != nullptr) {
#if defined(_WIN32)
      ::UnmapViewOfFile(header_);
#else
      ::munmap(header_, sizeof(RegistryHeader));
#endif
    }
    path_ = std::move(other.path_);
    header_ = std::exchange(other.header_, nullptr);
  }
  return *this;
}

void RegistryMapping::unlink(std::string_view path) {
#if defined(_WIN32)
  ::_unlink(RegistryBackingPath(ShmObjectName(path)).c_str());
#else
  ::shm_unlink(ShmObjectName(path).c_str());
#endif
}

void RegistryMapping::map(bool read_only, const RegistryTestHooks* test_hooks) {
  const std::size_t size = sizeof(RegistryHeader);
#if defined(_WIN32)
  const std::string backing_path = RegistryBackingPath(path_);
  const DWORD access =
      read_only ? GENERIC_READ : (GENERIC_READ | GENERIC_WRITE);
  const DWORD share = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;
  const DWORD disposition = read_only ? OPEN_EXISTING : OPEN_ALWAYS;
  HANDLE file = ::CreateFileA(backing_path.c_str(), access, share, nullptr,
                              disposition, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    throw std::runtime_error("registry open failed for " + path_);
  }
  LARGE_INTEGER file_size{};
  if (::GetFileSizeEx(file, &file_size) == 0) {
    ::CloseHandle(file);
    throw std::runtime_error("registry size check failed for " + path_);
  }
  if (!read_only && static_cast<std::uint64_t>(file_size.QuadPart) < size) {
    LARGE_INTEGER target{};
    target.QuadPart = static_cast<LONGLONG>(size);
    if (::SetFilePointerEx(file, target, nullptr, FILE_BEGIN) == 0 ||
        ::SetEndOfFile(file) == 0) {
      ::CloseHandle(file);
      throw std::runtime_error("registry resize failed for " + path_);
    }
  } else if (read_only &&
             static_cast<std::uint64_t>(file_size.QuadPart) < size) {
    ::CloseHandle(file);
    throw std::runtime_error("registry segment " + path_ + " is too small");
  }
  HANDLE mapping = ::CreateFileMappingA(
      file, nullptr, read_only ? PAGE_READONLY : PAGE_READWRITE, 0, 0, nullptr);
  ::CloseHandle(file);
  if (mapping == nullptr) {
    throw std::runtime_error("registry CreateFileMappingA failed for " + path_);
  }
  void* address = ::MapViewOfFile(
      mapping, read_only ? FILE_MAP_READ : FILE_MAP_ALL_ACCESS, 0, 0, size);
  ::CloseHandle(mapping);
  if (address == nullptr) {
    throw std::runtime_error("registry MapViewOfFile failed for " + path_);
  }
  header_ = static_cast<RegistryHeader*>(address);
  try {
    if (read_only) {
      ValidateInitialized(header_, path_);
    } else {
      InitializeRegistry(header_, path_, test_hooks);
    }
  } catch (...) {
    ::UnmapViewOfFile(header_);
    header_ = nullptr;
    throw;
  }
#else
  const int flags = read_only ? O_RDONLY : (O_CREAT | O_RDWR);

  const int fd = ::shm_open(path_.c_str(), flags, kRegistryMode);
  if (fd < 0) {
    throw std::runtime_error("registry shm_open failed for " + path_ + ": " +
                             std::strerror(errno));
  }

  struct stat status {};
  if (::fstat(fd, &status) < 0) {
    ::close(fd);
    throw std::runtime_error("registry fstat failed for " + path_);
  }
  if (!read_only) ShareRegistrySegment(fd, status);

  if (!read_only && static_cast<std::size_t>(status.st_size) < size &&
      ::ftruncate(fd, static_cast<off_t>(size)) < 0) {
    ::close(fd);
    throw std::runtime_error("registry ftruncate failed for " + path_);
  }

  if (read_only && static_cast<std::size_t>(status.st_size) < size) {
    ::close(fd);
    throw std::runtime_error("registry segment " + path_ + " is too small");
  }

  void* address =
      ::mmap(nullptr, size, read_only ? PROT_READ : (PROT_READ | PROT_WRITE),
             MAP_SHARED, fd, 0);
  ::close(fd);
  if (address == MAP_FAILED) {
    throw std::runtime_error("registry mmap failed for " + path_);
  }

  header_ = static_cast<RegistryHeader*>(address);

  try {
    if (read_only) {
      ValidateInitialized(header_, path_);
    } else {
      InitializeRegistry(header_, path_, test_hooks);
    }
  } catch (...) {
    ::munmap(header_, size);
    header_ = nullptr;
    throw;
  }
#endif
}

void PrepareRegistry(std::string_view path,
                     std::chrono::milliseconds lock_wait) {
  const std::string mapped = ShmObjectName(path);
  const std::string lock_path = LockFilePath(mapped);
#if defined(_WIN32)
  const int lock_fd = OpenLockFile(lock_path, _O_RDONLY);
  if (lock_fd < 0) {
    throw std::runtime_error("the node registry's lock file " + lock_path +
                             " cannot be opened: " + std::strerror(errno));
  }
  ::_close(lock_fd);
  try {
    const RegistryMapping ready{path, /*read_only=*/true};
    return;
  } catch (const std::runtime_error&) {  // NOLINT(bugprone-empty-catch)
  }
  const RegistryLock held{mapped, lock_wait};
  const RegistryMapping initialized{path, held};
#else
  const auto refuse = [&mapped](std::string_view what, const std::string& name,
                                int error, const std::string& owner) {
    std::string message = "the node registry's " + std::string{what} + " " +
                          name + " cannot be opened by uid " +
                          std::to_string(::geteuid()) + ": " +
                          std::strerror(error);
    if (!owner.empty()) message += " (" + owner + ")";
    message +=
        "; its nodes could not register and would be killed. Remove it as its "
        "owner or root";
    if (what == "segment") {
#if defined(__linux__)
      message += " (rm /dev/shm" + mapped + ")";
#else
      message += " (shm_unlink " + mapped + ", or reboot)";
#endif
    }
    return std::runtime_error(message);
  };

  // Every writer locks this file first, so one the nodes cannot open is a
  // registry they cannot write.
  const int lock_fd = OpenLockFile(lock_path, O_RDONLY);
  if (lock_fd < 0) {
    const int error = errno;
    std::string owner;
    struct stat status {};
    if (::stat(lock_path.c_str(), &status) == 0) owner = DescribeOwner(status);
    throw refuse("lock file", lock_path, error, owner);
  }
  ::close(lock_fd);

  std::optional<RegistryLock> lock;
  int fd = ::shm_open(mapped.c_str(), O_RDWR, 0);
  if (fd < 0 && errno == ENOENT) {
    lock.emplace(mapped, lock_wait);
    fd = ::shm_open(mapped.c_str(), O_RDWR | O_CREAT, kRegistryMode);
  }
  if (fd < 0) {
    const int error = errno;
    std::string owner;
    const int peek = ::shm_open(mapped.c_str(), O_RDONLY, 0);
    if (peek >= 0) {
      struct stat status {};
      if (::fstat(peek, &status) == 0) owner = DescribeOwner(status);
      ::close(peek);
    }
    throw refuse("segment", mapped, error, owner);
  }
  struct stat status {};
  if (::fstat(fd, &status) == 0) ShareRegistrySegment(fd, status);
  ::close(fd);

  // A committed segment of this layout is ready; reading it takes no lock.
  try {
    const RegistryMapping ready{path, /*read_only=*/true};
    return;
  } catch (const std::runtime_error&) {  // NOLINT(bugprone-empty-catch)
    // Too small, uncommitted or another layout: a writer settles which.
  }
  const RegistryLock& held = lock ? *lock : lock.emplace(mapped, lock_wait);
  const RegistryMapping initialized{path, held};
#endif
}

bool RemoveRegistryUnlessHeld(std::uint64_t session_id, std::string_view path) {
  const std::string mapped = ShmObjectName(path);
  try {
    // Not waited for: a holder now is no member of the session (every one is
    // reaped), and the registry stays for it.
    const RegistryLock lock{mapped, std::chrono::milliseconds{0}};
    {
      const RegistryMapping registry{path, /*read_only=*/true};
      for (const auto& row : registry.header()->nodes) {
        if (row.state.load(std::memory_order_acquire) !=
                static_cast<std::uint64_t>(SlotState::FREE) &&
            row.session_id != session_id &&
            talos::ProcessWordAlive(
                (row.pid_start.load(std::memory_order_relaxed)
                 << kProcessPidBits) |
                row.pid.load(std::memory_order_relaxed))) {
          return false;
        }
      }
    }
    RegistryMapping::unlink(path);
    // Under the lock: a writer waiting on this file finds it no longer current
    // once it locks it, and takes the one the path names anew (RegistryLock).
#if defined(_WIN32)
    ::_unlink(LockFilePath(mapped).c_str());
#else
    ::unlink(LockFilePath(mapped).c_str());
#endif
    return true;
  } catch (const std::runtime_error&) {
    return false;
  }
}

NodeRegistration::NodeRegistration(Identity identity, std::string_view path,
                                   const RegistryTestHooks* test_hooks)
    // The temporary lock lives until the delegated constructor returns.
    : NodeRegistration(std::move(identity), path, test_hooks,
                       RegistryLock{ShmObjectName(path)}) {}

NodeRegistration::NodeRegistration(Identity identity, std::string_view path,
                                   const RegistryTestHooks* test_hooks,
                                   const RegistryLock& held)
    : mapping_{path, held, test_hooks}, identity_{std::move(identity)} {
  if (test_hooks != nullptr && test_hooks->mapped != nullptr) {
    test_hooks->mapped(mapping_.header());
  }
  record_ = ClaimSlot(mapping_.header(), identity_, test_hooks);
  if (record_ == nullptr) {
    throw std::runtime_error("registry is full: " + std::to_string(kMaxNodes) +
                             " nodes are already registered");
  }
  generation_ = record_->generation.load(std::memory_order_acquire);
  pid_ = record_->pid.load(std::memory_order_relaxed);
  if (test_hooks != nullptr) releasing_hook_ = test_hooks->releasing;
}

NodeRegistration::~NodeRegistration() { release(); }

void NodeRegistration::publish(const event::Manifest& manifest) {
  write_sources(manifest, {});
}

void NodeRegistration::begin_sample() {
  if (!owns_slot()) return;
  record_->sample_seq.fetch_add(1, std::memory_order_relaxed);
  // Release fence: pairs with copy_stable()'s post-copy acquire fence so
  // counter stores below cannot become visible ahead of turning sample_seq odd
  // on weakly ordered architectures such as ARM64.
  std::atomic_thread_fence(std::memory_order_release);
}

void NodeRegistration::end_sample() {
  if (!owns_slot()) return;
  // Release: every counter store above must be visible to a reader that
  // observes the closing even sequence.
  record_->sample_seq.fetch_add(1, std::memory_order_release);
}

void NodeRegistration::heartbeat() {
  if (!owns_slot()) return;
  record_->heartbeat_monotonic_ns.store(monotonic_now_ns(),
                                        std::memory_order_relaxed);
}

void NodeRegistration::set_dispatch_count(std::uint64_t count) {
  if (!owns_slot()) return;
  record_->dispatch_count.store(count, std::memory_order_relaxed);
}

void NodeRegistration::set_source(std::uint32_t index, std::uint64_t events,
                                  std::uint64_t dropped, std::uint64_t sequence,
                                  std::int64_t last_monotonic_ns,
                                  std::int64_t last_latency_ns,
                                  std::int64_t max_latency_ns,
                                  std::int64_t last_exec_ns,
                                  std::int64_t max_exec_ns,
                                  std::uint64_t timer_overrun_count) {
  if (!owns_slot()) return;
  if (index >= record_->source_count.load(std::memory_order_relaxed)) return;
  SourceRecord& source = record_->sources[index];
  source.events.store(events, std::memory_order_relaxed);
  source.dropped.store(dropped, std::memory_order_relaxed);
  source.sequence.store(sequence, std::memory_order_relaxed);
  source.last_monotonic_ns.store(last_monotonic_ns, std::memory_order_relaxed);
  source.last_latency_ns.store(last_latency_ns, std::memory_order_relaxed);
  source.max_latency_ns.store(max_latency_ns, std::memory_order_relaxed);
  source.last_exec_ns.store(last_exec_ns, std::memory_order_relaxed);
  source.max_exec_ns.store(max_exec_ns, std::memory_order_relaxed);
  source.timer_overrun_count.store(timer_overrun_count,
                                   std::memory_order_relaxed);
}

std::int64_t NodeRegistration::source_max_latency_ns(
    std::uint32_t index) const {
  if (!owns_slot()) return 0;
  if (index >= record_->source_count.load(std::memory_order_relaxed)) return 0;
  return record_->sources[index].max_latency_ns.load(std::memory_order_relaxed);
}

void NodeRegistration::set_selected(std::uint32_t index,
                                    std::int32_t selected) {
  if (!owns_slot()) return;
  if (index >= record_->selection_count.load(std::memory_order_relaxed)) {
    return;
  }
  record_->selections[index].selected.store(selected,
                                            std::memory_order_relaxed);
}

void NodeRegistration::set_wake_loss(std::uint64_t wake_failures,
                                     std::uint64_t stalled_arms,
                                     std::uint64_t wake_fallbacks) {
  if (!owns_slot()) return;
  record_->wake_failures.store(wake_failures, std::memory_order_relaxed);
  record_->stalled_arms.store(stalled_arms, std::memory_order_relaxed);
  record_->wake_fallbacks.store(wake_fallbacks, std::memory_order_relaxed);
}

void NodeRegistration::set_recording(bool failed, bool capped, bool gap) {
  if (!owns_slot()) return;
  const std::uint32_t flags = (failed ? kFlagRecorderFailed : 0u) |
                              (capped ? kFlagLogCapped : 0u) |
                              (gap ? kFlagLogGap : 0u);
  if (flags != 0) record_->flags.fetch_or(flags, std::memory_order_relaxed);
}

void NodeRegistration::set_outputs_held(bool held) {
  if (!owns_slot()) return;
  const bool was =
      (record_->flags.load(std::memory_order_relaxed) & kFlagOutputsHeld) != 0;
  if (was == held) return;
  if (held) {
    record_->flags.fetch_or(kFlagOutputsHeld, std::memory_order_relaxed);
  } else {
    record_->flags.fetch_and(~kFlagOutputsHeld, std::memory_order_relaxed);
  }
}

void NodeRegistration::set_realtime(const process::RealtimeOutcome& outcome) {
  if (!owns_slot()) return;
  record_->flags.fetch_or(RealtimeFlags(outcome), std::memory_order_release);
}

void NodeRegistration::note_realtime_refused(std::uint8_t steps) {
  if (!owns_slot()) return;
  const std::uint32_t masked =
      static_cast<std::uint32_t>(steps & process::kAllSteps);
  if (masked == 0) return;
  const std::uint32_t current = record_->flags.load(std::memory_order_acquire);
  const std::uint32_t rt_bits =
      (current & kFlagRealtimeMask) >> kFlagRealtimeShift;
  if ((rt_bits & kRealtimeTierMask) == 0 ||
      (rt_bits & kRealtimeRequestedBit) == 0) {
    return;
  }
  const std::uint32_t add = masked
                            << (kFlagRealtimeShift + kRealtimeRefusedShift);
  if ((current & add) == add) return;
  record_->flags.fetch_or(add, std::memory_order_release);
}

void NodeRegistration::activate() {
  if (owns_slot()) {
    record_->flags.fetch_and(~kFlagConstructing, std::memory_order_release);
  }
}

void NodeRegistration::mark_quiesced() {
  if (owns_slot()) {
    record_->flags.fetch_or(kFlagQuiesced, std::memory_order_release);
  }
}

NodeRegistration::FlagsWord NodeRegistration::flags_word() noexcept {
  if (!owns_slot()) return {};
  return {&record_->flags, &record_->generation, generation_};
}

std::size_t NodeRegistration::slot() const {
  return static_cast<std::size_t>(record_ - mapping_.header()->nodes);
}

bool NodeRegistration::owns_slot() const noexcept {
  return record_ != nullptr &&
         record_->state.load(std::memory_order_acquire) ==
             static_cast<std::uint64_t>(SlotState::ACTIVE) &&
         record_->generation.load(std::memory_order_acquire) == generation_ &&
         record_->pid.load(std::memory_order_relaxed) == pid_;
}

void NodeRegistration::write_sources(
    const event::Manifest& manifest,
    std::span<const std::uint32_t> resolved_flags) {
  if (!owns_slot()) return;
  check_names(manifest);

  const auto total = static_cast<std::uint32_t>(manifest.size());
  const std::uint32_t stored =
      total > kMaxSourcesPerNode
          ? static_cast<std::uint32_t>(kMaxSourcesPerNode)
          : total;

  for (std::uint32_t i = 0; i < stored; ++i) {
    const event::Registration& registration = manifest[i];
    SourceRecord& source = record_->sources[i];
    source.id = registration.id;
    source.kind = static_cast<std::uint16_t>(registration.kind);
    source.message_bytes = registration.message_bytes;
    source.alignment = registration.alignment;
    source.flags = i < resolved_flags.size() ? resolved_flags[i] : 0u;
    source.period_ns = registration.period_ns;
    copy_name(source.name, kMaxNameBytes, registration.name);
    source.events.store(0, std::memory_order_relaxed);
    source.dropped.store(0, std::memory_order_relaxed);
    source.sequence.store(0, std::memory_order_relaxed);
    source.last_monotonic_ns.store(0, std::memory_order_relaxed);
    source.last_latency_ns.store(0, std::memory_order_relaxed);
    source.max_latency_ns.store(0, std::memory_order_relaxed);
    source.last_exec_ns.store(0, std::memory_order_relaxed);
    source.max_exec_ns.store(0, std::memory_order_relaxed);
    source.timer_overrun_count.store(0, std::memory_order_relaxed);
  }

  record_->declared_source_count.store(total, std::memory_order_relaxed);
  // Release: the source records above must be visible to any reader that sees
  // this count.
  record_->source_count.store(stored, std::memory_order_release);
  heartbeat();
}

void NodeRegistration::finish_selection(SelectionRecord& record,
                                        std::uint32_t declared) {
  record.declared_source_count = declared;
  record.source_count = declared < kMaxSelectionSources
                            ? declared
                            : static_cast<std::uint32_t>(kMaxSelectionSources);
  record.selected.store(-1, std::memory_order_relaxed);
}

void NodeRegistration::commit_selections(std::uint32_t total) {
  record_->declared_selection_count.store(total, std::memory_order_relaxed);
  // Release: the records above must be visible to any reader that sees this
  // count.
  record_->selection_count.store(
      total < kMaxSelectionsPerNode
          ? total
          : static_cast<std::uint32_t>(kMaxSelectionsPerNode),
      std::memory_order_release);
}

// Warns once to stderr on malformed node/topic names without throwing, so a
// manually started node outside the launcher still surfaces typos.
void NodeRegistration::check_names(const event::Manifest& manifest) {
  if (std::exchange(names_checked_, true)) return;
  const char* who = identity_.name.c_str();
  if (const auto problem = naming::CheckNodeName(identity_.name)) {
    std::fprintf(stderr, "%s: naming: %s\n", who, problem->c_str());
  }
  for (const event::Registration& registration : manifest) {
    // A timer's name is a label, not an address.
    if (!naming::IsSender(registration.kind) &&
        !naming::IsReader(registration.kind)) {
      continue;
    }
    if (const auto problem = naming::CheckTopicName(registration.name)) {
      std::fprintf(stderr, "%s: naming: %s\n", who, problem->c_str());
    }
  }
}

void NodeRegistration::release() {
  if (record_ == nullptr) return;
  // Only free what is still ours, under RegistryLock so a concurrent claim
  // cannot sweep and reclaim a stale slot between owns_slot() and the FREE
  // store. Never throw from destruction; keep the last sample intact until a
  // later claim reuses the slot so the launcher can read final counts on reap.
  try {
    const RegistryLock lock{mapping_.path()};
    if (owns_slot()) {
      if (releasing_hook_ != nullptr) releasing_hook_(record_);
      record_->state.store(static_cast<std::uint64_t>(SlotState::FREE),
                           std::memory_order_release);
    }
  } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
  }
  record_ = nullptr;
}

}  // namespace talos::introspect
