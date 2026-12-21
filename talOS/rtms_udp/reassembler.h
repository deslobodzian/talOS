#pragma once

// Fixed-capacity, zero-allocation chunk reassembler for RTMS-over-UDP
// (REQ-RT-06). Holds 16 aligned 4096 B reassembly slots and a bounded per-topic
// completed-sequence deduplication ring.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "talOS/rtms_udp/wire.h"

namespace talos::rtms_udp {

inline constexpr std::size_t kReassemblySlotCount = 16;
inline constexpr std::size_t kDedupHistoryPerTopic = 64;
inline constexpr std::size_t kDefaultMaxTopics = 64;
inline constexpr std::uint64_t kDefaultReassemblyTimeoutUs = 50'000;
inline constexpr std::size_t kPayloadAlignmentBytes = 16;

struct ReassembleResult {
  enum class Status : std::uint8_t {
    kPending,
    kComplete,
    kDuplicateDropped,
    kInvalidChunk,
  };

  Status status{Status::kInvalidChunk};
  // Mutable, 16-byte aligned view into the reassembled message; valid until
  // the next Reassembler call.
  std::span<std::byte> payload;
  std::uint64_t publish_time_us{0};
  std::uint32_t msg_seq{0};
  // Incomplete older slots evicted during this call (drop-old or slot LRU).
  std::uint32_t dropped_incomplete_count{0};
};

class Reassembler {
 public:
  explicit Reassembler(
      std::size_t max_topics = kDefaultMaxTopics,
      std::uint64_t slot_timeout_us = kDefaultReassemblyTimeoutUs);

  // Clears all active incomplete slots and deduplication history without
  // allocating or freeing memory.
  void ResetAll() noexcept;

  // Processes one validated or unvalidated kData chunk. Performs zero heap
  // allocations.
  ReassembleResult AcceptChunk(const WireHeader& header,
                               std::span<const std::uint8_t> chunk_payload,
                               std::uint64_t now_us) noexcept;

  // Expires active incomplete slots older than `slot_timeout_us_`. Returns the
  // number of expired slots. Performs zero heap allocations.
  std::size_t ExpireStale(std::uint64_t now_us) noexcept;

  std::size_t active_slot_count() const noexcept;

 private:
  struct Slot {
    bool active{false};
    std::uint32_t boot_id{0};
    std::uint64_t topic_hash{0};
    std::uint64_t schema_hash{0};
    std::uint32_t msg_seq{0};
    std::uint8_t chunk_count{0};
    std::uint8_t received_mask{0};
    std::uint16_t total_bytes{0};
    std::uint64_t publish_time_us{0};
    std::uint64_t first_seen_us{0};
    std::uint64_t lru_seq{0};
    alignas(kPayloadAlignmentBytes)
        std::array<std::byte, kMaxMessageBytes> buffer{};
  };

  struct DedupTopicEntry {
    bool active{false};
    std::uint32_t boot_id{0};
    std::uint64_t topic_hash{0};
    std::uint64_t last_used_seq{0};
    std::size_t next_ring_index{0};
    std::array<std::uint32_t, kDedupHistoryPerTopic> completed_seqs{};
  };

  bool IsDuplicate(std::uint32_t boot_id, std::uint64_t topic_hash,
                   std::uint32_t msg_seq) noexcept;
  void RecordCompleted(std::uint32_t boot_id, std::uint64_t topic_hash,
                       std::uint32_t msg_seq) noexcept;
  DedupTopicEntry* FindOrEvictDedupEntry(std::uint32_t boot_id,
                                         std::uint64_t topic_hash) noexcept;

  std::uint64_t slot_timeout_us_{kDefaultReassemblyTimeoutUs};
  std::uint64_t slot_lru_counter_{0};
  std::uint64_t dedup_lru_counter_{0};
  std::array<Slot, kReassemblySlotCount> slots_{};
  alignas(kPayloadAlignmentBytes)
      std::array<std::byte, kMaxMessageBytes> last_complete_{};
  std::vector<DedupTopicEntry> dedup_topics_;
};

}  // namespace talos::rtms_udp
