#pragma once

// Shared-memory ring-buffer layout, constants, slot geometry helpers, and
// public option/result types for Real Time Messaging System (RTMS).
// Included by talOS/rtms/rtms.h so every existing includer sees all symbols.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "talOS/schema/identity.h"

// 128 B eliminates false sharing on Apple Silicon (128 B cache lines) and x86
// spatial-prefetcher adjacent-line bouncing.
inline constexpr std::size_t CACHE_LINE = 128;
inline constexpr std::size_t MAX_SLOTS = 1u << 10;  // 1024 slots maximum
inline constexpr std::size_t MASK = MAX_SLOTS - 1;  // Mask for fixed size
// Reader slots per topic, observers included; the graph lint refuses a
// topic with more declared readers. At most 64: Waiters::mask holds one
// bit per slot.
inline constexpr std::size_t MAX_READERS = 32;

inline constexpr std::size_t align_up(std::size_t value,
                                      std::size_t alignment) {
  return (value + alignment - 1) & ~(alignment - 1);
}

// Each slot keeps the payload first, then an aligned int64 publication time.
inline constexpr std::size_t rtms_slot_alignment(std::size_t alignment) {
  return alignment < alignof(std::int64_t) ? alignof(std::int64_t) : alignment;
}

inline constexpr std::size_t rtms_publish_time_offset(
    std::size_t message_size) {
  return align_up(message_size, alignof(std::int64_t));
}

inline constexpr std::size_t rtms_slot_stride(std::size_t message_size,
                                              std::size_t alignment) {
  return align_up(rtms_publish_time_offset(message_size) + sizeof(std::int64_t),
                  rtms_slot_alignment(alignment));
}

static_assert(sizeof(std::int64_t) == 8);
static_assert(std::atomic_ref<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic_ref<std::uint64_t>::required_alignment <=
              alignof(std::int64_t));
static_assert(std::atomic_ref<std::int64_t>::is_always_lock_free);
static_assert(std::atomic_ref<std::int64_t>::required_alignment <=
              alignof(std::int64_t));
static_assert(rtms_slot_stride(1, 1) == 16);
static_assert(rtms_slot_stride(8, 4) == 16);
static_assert(rtms_slot_stride(16, 8) == 24);
static_assert(rtms_slot_stride(16, 16) == 32);

inline constexpr bool is_pow_2(std::size_t n) {
  return (n > 0) && (n & (n - 1)) == 0;
}

// A reader slot's state word holds the state in its low two bits and the
// process word (process_liveness.h) of the process that claimed it above them,
// so a slot whose process died -- killed mid-read, or exited without
// releasing -- can be recognised and freed (see
// RTMSQueue::reclaim_dead_readers). FREE is the word 0.
enum class ReaderState : std::uint64_t { FREE, CLAIMING, ACTIVE };

enum class WriteResult {
  SUCCESS,
  FAILURE,
  BUFFER_FULL,
  ERROR_SIZE_MISSMATCH,
};

// Result of a write plus the sequence the message was published under.
// `sequence` is only meaningful when `result == WriteResult::SUCCESS`.
// Explicitly converts to WriteResult and compares against it directly.
struct WriteStatus {
  WriteResult result{WriteResult::FAILURE};
  std::uint64_t sequence{0};

  explicit constexpr operator WriteResult() const noexcept { return result; }

  friend constexpr bool operator==(const WriteStatus& status,
                                   WriteResult result) noexcept {
    return status.result == result;
  }
};

enum class ReadResult {
  OK,
  EMPTY,     // Caught up with the writer, nothing new.
  INACTIVE,  // This queue does not hold the reader slot: never registered,
             // released, or freed as dead (and maybe claimed by another
             // process) since; stays so until register_reader() returns it.
  INVALID,   // Reader id out of range or destination too small.
  TORN,      // Writer lapped us mid-copy too many times to recover.
};

// Metadata that accompanies a message handed to a reader.
// `dropped` counts messages the reader skipped past without observing, either
// because the writer lapped it -- the writer overwrote them, whatever this
// reader's own policy assumed -- or because ReadMode::LATEST intentionally
// jumps to the newest message.
struct MessageInfo {
  std::uint64_t sequence{0};
  std::uint64_t dropped{0};
  // Producer's monotonic clock, captured when this message was published.
  std::int64_t publish_time_ns{0};
};

// For when a reader becomes too slow and our buffer is full.
enum class OverflowPolicy {
  DROP_NEWEST,
  OVERWRITE_OLDEST,
};

enum class ReadMode {
  LATEST,
  SEQUENCE,
};

struct RTMSOptions {
  OverflowPolicy overflow_policy{OverflowPolicy::OVERWRITE_OLDEST};
  ReadMode read_mode{ReadMode::LATEST};

  // This end writes the topic: it claims the segment's writer on open, and a
  // second live writer is refused. Like any attach, it fails on a segment of
  // another version, layout or schema rather than replace it.
  bool publisher{false};

  // This queue creates the segment for a session and is the only one that
  // removes it (the launcher; see RTMSQueue "Segment lifetime"). It replaces
  // the segment the name held, as that segment's claimant when it is a
  // standalone one, holding the name's creation lock from its first look at
  // the name to its segment's publication, and its destructor unlinks the
  // segment.
  bool session_owner{false};
};

// The segment format, checked before any other header field is trusted.
inline constexpr std::uint64_t kRtmsMagic =
    0x32534D54534F4C41ULL;  // "ALOSTMS2"
inline constexpr std::uint64_t kRtmsVersion = 10;

// RTMSHeader::lifetime, one of:
//   - kLifetimeSessionOwned: a launcher session owns the segment;
//   - kLifetimeClosing, with the process word (process_liveness.h) of its
//     claimant in kLifetimeClaimantMask (0 for none): the claimant is the one
//     process that unlinks the segment. The last queue to close claims it in
//     the step that marks it closing, and gives the claim up (no claimant) if
//     its unlink fails; an opener claims it only from no claimant or a dead
//     one, so among processes of one build a live claimant is never
//     superseded. A session owner replacing the name claims it the same way,
//     and also from a count: queues still attached then keep their mapping,
//     and their close leaves the word as it is;
//   - otherwise the count of queues attached (kLifetimeCountMask).
// Processes sharing a standalone segment must be the same build:
// kRtmsVersion does not distinguish encodings of this word.
inline constexpr std::uint64_t kLifetimeSessionOwned = 1ULL << 63;
inline constexpr std::uint64_t kLifetimeClosing = 1ULL << 62;
inline constexpr std::uint64_t kLifetimeClaimantMask = (1ULL << 62) - 1;
inline constexpr std::uint64_t kLifetimeCountMask = (1ULL << 32) - 1;

struct alignas(CACHE_LINE) Writer {
  std::atomic<std::uint64_t> sequence{};
  // Exclusive publisher, 0 when unclaimed; dead owners may be replaced.
  // Despite its name, a process word (process_liveness.h), not a bare pid.
  std::atomic<std::uint64_t> owner_pid{};
  // Exact completed DROP_NEWEST publication, or 0 when overwriting may have
  // touched its oldest slot. Allows reliable readers to use the full ring.
  std::atomic<std::uint64_t> reliable_sequence{};
};

static_assert(sizeof(Writer) == CACHE_LINE);

// Isolated on its own cache line from Writer so reader arm_wake() fetch_or
// never invalidates the producer's sequence/reliable_sequence cache line.
struct alignas(CACHE_LINE) Waiters {
  // Bit i set: reader slot i is asleep until the next publication and wants
  // a wake (RTMSQueue::arm_wake). The writer takes the whole word with one
  // exchange after publishing and notifies each set slot's wake_id.
  std::atomic<std::uint64_t> mask{};
};

static_assert(sizeof(Waiters) == CACHE_LINE);

struct alignas(CACHE_LINE) Reader {
  std::atomic<std::uint64_t> sequence{};
  std::atomic<std::uint64_t> state{};  // (process word << 2) | ReaderState
  // The talos::WakeReceiver id the slot's holder sleeps on, 0 for none.
  std::atomic<std::uint64_t> wake_id{};
};

static_assert(sizeof(Reader) == CACHE_LINE);

struct RTMSHeader {
  // kRtmsMagic, stored last (release) by the creator: an attacher trusts no
  // other field until it reads this.
  std::atomic<std::uint64_t> magic{0};
  std::uint64_t version{0};
  // Random at creation: tells this segment from a later one under the name.
  std::uint64_t segment_id{0};

  std::uint64_t total_bytes{0};

  std::uint64_t slots{0};          // power of 2 for efficiency
  std::uint64_t message_bytes{0};  // fixed message size for this buffer
  std::uint64_t message_alignment{0};

  std::uint64_t data_offset{0};  // offset from header
  std::uint64_t slot_stride{0};

  // The creator's schema identity (talOS/schema/identity.h). Every attach
  // compares its own against it, so two same-size types cannot share a topic.
  std::uint64_t schema_hash{0};
  char schema_name[talos::schema::kMaxSchemaName + 1]{};

  std::atomic<std::uint64_t> lifetime{0};

  Writer writer;
  Waiters waiters;
  Reader readers[MAX_READERS];
};

static_assert(std::is_standard_layout_v<RTMSHeader>);
static_assert(offsetof(RTMSHeader, writer) == 2 * CACHE_LINE);
static_assert(offsetof(RTMSHeader, waiters) == 3 * CACHE_LINE);
static_assert(offsetof(RTMSHeader, readers) == 4 * CACHE_LINE);
// docs/DATA_FLOW.md "Main-processor shared-memory slots" states this size.
static_assert(sizeof(RTMSHeader) == 4608);
static_assert(MAX_READERS <= 64, "Waiters::mask has one bit per slot");
