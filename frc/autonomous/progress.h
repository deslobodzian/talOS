#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

namespace frc::autonomous {

// Default POSIX shared-memory object holding autonomous progress. Named by the
// same rule as talOS's topic shared-memory segments (TALOS_SHM_NAMESPACE or
// TEST_TMPDIR isolates it), while staying outside launcher-managed topic
// unlinking so it survives node and launcher restarts until host reboot.
inline constexpr std::string_view kProgressObject = "/autonomous/progress";
inline constexpr std::uint32_t kProgressMagic = 0x6f747561u;  // "auto"
inline constexpr std::uint32_t kProgressVersion = 1u;
inline constexpr std::uint64_t kFnv1a64OffsetBasis = 14695981039346656037ULL;
inline constexpr std::size_t kProgressSlotCount = 2;
inline constexpr std::size_t kProgressSlotHeaderBytes = 24;
inline constexpr std::size_t kEventNameBytes = 32;
inline constexpr std::size_t kRoutineProgressReservedBytes = 5;
inline constexpr std::size_t kRoutineProgressBytes = 80;
inline constexpr std::size_t kMinShmPageAlignBytes = 4096;

// Computes FNV-1a 64-bit hash over `data`, continuing from `seed`.
std::uint64_t Fnv1a64(std::span<const std::byte> data,
                      std::uint64_t seed = kFnv1a64OffsetBasis) noexcept;

// Maps a logical object path (e.g. "/autonomous/progress") into a portable
// POSIX shm_open name, isolated under `ns` when non-empty. Matches talOS's
// ShmObjectName contract without depending on private memory internals.
std::string ProgressShmName(std::string_view object, std::string_view ns);

// Overload using the process's cached TALOS_SHM_NAMESPACE or TEST_TMPDIR.
std::string ProgressShmName(std::string_view object);

// Identifies this OS boot of the host; 0 never names a boot.
std::uint64_t BootId();

// Unlinks the POSIX shared-memory object for `object_name` in the active
// namespace. Returns true if unlinked, false otherwise.
bool UnlinkProgressShm(std::string_view object_name);

// Default year-agnostic progress record for an armed autonomous routine.
// Timestamps are on the node monotonic clock, bound to the current host boot
// by ProgressStore's slot header. Robots may substitute any trivially copyable,
// padding-free payload struct `T` with ProgressStore<T>.
struct RoutineProgress {
  std::uint64_t signature = 0;       // routine list hash
  std::int64_t armed_at_ns = 0;      // monotonic time when routine armed
  std::int64_t step_started_ns = 0;  // monotonic time when current step began
  std::int64_t step_elapsed_ns = 0;  // cumulative elapsed time in current step
  std::uint32_t action_index = 0;    // step index within the routine
  std::uint16_t match_number = 0;
  std::uint8_t routine_index = 0;
  std::uint8_t match_type = 0;
  std::uint8_t replay_number = 0;
  std::uint8_t armed = 0;    // 0: no routine armed
  std::uint8_t aborted = 0;  // non-zero: deadline/safety aborted at action
  std::array<std::uint8_t, kRoutineProgressReservedBytes> reserved = {};
  std::array<char, kEventNameBytes> event_name = {};

  bool operator==(const RoutineProgress&) const = default;
};
static_assert(sizeof(RoutineProgress) == kRoutineProgressBytes &&
                  std::is_trivially_copyable_v<RoutineProgress> &&
                  std::has_unique_object_representations_v<RoutineProgress>,
              "RoutineProgress is hashed bytewise and must have no padding");

enum class ProgressLoadStatus { kNone, kValid, kStaleBoot, kCorrupt };

struct ProgressSlotHeader {
  std::uint32_t magic;
  std::uint32_t version;
  std::uint64_t boot_id;
  std::uint64_t sequence;
};
static_assert(sizeof(ProgressSlotHeader) == kProgressSlotHeaderBytes &&
              std::is_trivially_copyable_v<ProgressSlotHeader> &&
              std::has_unique_object_representations_v<ProgressSlotHeader>);

template <typename T>
  requires(std::is_trivially_copyable_v<T> &&
           std::has_unique_object_representations_v<T>)
struct ProgressSlot {
  ProgressSlotHeader header;
  T payload;
  std::uint64_t checksum;
};

template <typename T>
  requires(std::is_trivially_copyable_v<T> &&
           std::has_unique_object_representations_v<T>)
struct ProgressFile {
  std::array<ProgressSlot<T>, kProgressSlotCount> slots;
};

namespace detail {

struct MappedProgressShm {
  void* memory = nullptr;
  std::size_t size_bytes = 0;
  bool size_damaged = false;
};

MappedProgressShm OpenProgressShm(std::string_view object_name,
                                  std::size_t size_bytes);
void CloseProgressShm(void* memory, std::size_t size_bytes) noexcept;
bool IsAllZero(std::span<const std::byte> data) noexcept;

}  // namespace detail

// Double-buffered, crash-resilient shared-memory store for autonomous progress.
//
// Mapped once at construction when `session` is present (disabled in replay /
// sessionless runs). Two slots are written alternately with a rising sequence
// number and an FNV-1a-64 checksum so a process killed mid-write leaves the
// previous slot whole. Records from another OS boot (`boot_id` mismatch) are
// ignored. Save() and Load() perform zero heap allocation and zero syscalls.
template <typename T = RoutineProgress>
  requires(std::is_trivially_copyable_v<T> &&
           std::has_unique_object_representations_v<T>)
class ProgressStore {
 public:
  using Slot = ProgressSlot<T>;
  using File = ProgressFile<T>;
  using LoadStatus = ProgressLoadStatus;

  static_assert(std::is_trivially_copyable_v<Slot>);
  static_assert(alignof(File) <= kMinShmPageAlignBytes,
                "ProgressFile alignment must not exceed OS page alignment");

  // Opens and maps `object_name` when `session` is present. Passing `boot_id`
  // of 0 queries the host OS BootId(); tests may supply a non-zero boot ID to
  // exercise cross-boot rejection hermetically.
  explicit ProgressStore(const std::optional<std::filesystem::path>& session,
                         std::string_view object_name = kProgressObject,
                         std::uint64_t boot_id = 0) {
    if (!session) return;
    boot_id_ = boot_id != 0 ? boot_id : BootId();
    const detail::MappedProgressShm mapped =
        detail::OpenProgressShm(object_name, sizeof(File));
    file_ = static_cast<File*>(mapped.memory);
    size_damaged_ = mapped.size_damaged;
    (void)Load();
  }

  ~ProgressStore() {
    if (file_ != nullptr) {
      detail::CloseProgressShm(file_, sizeof(File));
    }
  }

  ProgressStore(const ProgressStore&) = delete;
  ProgressStore& operator=(const ProgressStore&) = delete;
  ProgressStore(ProgressStore&&) = delete;
  ProgressStore& operator=(ProgressStore&&) = delete;

  bool enabled() const noexcept { return file_ != nullptr; }
  LoadStatus status() const noexcept { return status_; }
  std::uint64_t boot_id() const noexcept { return boot_id_; }
  std::uint64_t sequence() const noexcept { return sequence_; }

  // Reads local copies of both slots and returns the newest valid payload from
  // this boot, or std::nullopt when disabled, empty, from another boot, or
  // corrupt. Zero heap allocation.
  std::optional<T> Load() noexcept {
    if (file_ == nullptr) {
      status_ = LoadStatus::kNone;
      has_last_ = false;
      return std::nullopt;
    }
    bool damaged = size_damaged_;
    std::optional<Slot> newest;
    for (const Slot& stored : file_->slots) {
      Slot slot{};
      std::memcpy(&slot, &stored, sizeof(Slot));
      const auto slot_bytes = std::as_bytes(std::span<const Slot, 1>{&slot, 1});
      if (detail::IsAllZero(slot_bytes)) continue;
      if (slot.header.magic != kProgressMagic ||
          slot.header.version != kProgressVersion ||
          slot.checksum != ComputeChecksum(slot)) {
        damaged = true;
        continue;
      }
      if (!newest || slot.header.sequence > newest->header.sequence) {
        newest = slot;
      }
    }
    if (!newest) {
      status_ = damaged ? LoadStatus::kCorrupt : LoadStatus::kNone;
      has_last_ = false;
      return std::nullopt;
    }
    size_damaged_ = false;
    if (newest->header.sequence > sequence_) {
      sequence_ = newest->header.sequence;
    }
    if (newest->header.boot_id != boot_id_) {
      status_ = LoadStatus::kStaleBoot;
      has_last_ = false;
      return std::nullopt;
    }
    status_ = LoadStatus::kValid;
    last_ = newest->payload;
    has_last_ = true;
    return newest->payload;
  }

  // Writes `payload` to the alternating slot if enabled and changed since the
  // last saved or loaded payload. Zero heap allocation.
  void Save(const T& payload) noexcept {
    if (file_ == nullptr) return;
    if (has_last_ && std::memcmp(&payload, &last_, sizeof(T)) == 0) return;
    ++sequence_;
    Slot& target = file_->slots[sequence_ % kProgressSlotCount];
    Slot next{
        .header =
            ProgressSlotHeader{
                .magic = kProgressMagic,
                .version = kProgressVersion,
                .boot_id = boot_id_,
                .sequence = sequence_,
            },
        .payload = payload,
        .checksum = 0,
    };
    next.checksum = ComputeChecksum(next);
    // Stage through a zeroed byte buffer so any alignment padding inside Slot
    // is deterministically zeroed in shared memory.
    const auto* base = reinterpret_cast<const std::byte*>(&next);
    const auto header_off = static_cast<std::size_t>(
        reinterpret_cast<const std::byte*>(&next.header) - base);
    const auto payload_off = static_cast<std::size_t>(
        reinterpret_cast<const std::byte*>(&next.payload) - base);
    const auto checksum_off = static_cast<std::size_t>(
        reinterpret_cast<const std::byte*>(&next.checksum) - base);
    std::array<std::byte, sizeof(Slot)> raw{};
    std::memcpy(raw.data() + header_off, &next.header, sizeof(next.header));
    std::memcpy(raw.data() + payload_off, &next.payload, sizeof(next.payload));
    std::memcpy(raw.data() + checksum_off, &next.checksum,
                sizeof(next.checksum));
    std::memcpy(static_cast<void*>(&target), raw.data(), sizeof(Slot));
    last_ = payload;
    has_last_ = true;
    size_damaged_ = false;
    status_ = LoadStatus::kValid;
  }

  static std::uint64_t ComputeChecksum(const Slot& slot) noexcept {
    const std::uint64_t header_hash = Fnv1a64(
        std::as_bytes(std::span<const ProgressSlotHeader, 1>{&slot.header, 1}));
    return Fnv1a64(std::as_bytes(std::span<const T, 1>{&slot.payload, 1}),
                   header_hash);
  }

 private:
  File* file_ = nullptr;
  std::uint64_t boot_id_ = 0;
  std::uint64_t sequence_ = 0;
  LoadStatus status_ = LoadStatus::kNone;
  T last_{};
  bool has_last_ = false;
  bool size_damaged_ = false;
};

}  // namespace frc::autonomous
