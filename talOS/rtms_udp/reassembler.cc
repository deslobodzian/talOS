#include "talOS/rtms_udp/reassembler.h"

#include <algorithm>
#include <cstring>

namespace talos::rtms_udp {

Reassembler::Reassembler(std::size_t max_topics, std::uint64_t slot_timeout_us)
    : slot_timeout_us_{slot_timeout_us}, dedup_topics_(max_topics) {}

void Reassembler::ResetAll() noexcept {
  for (Slot& slot : slots_) {
    slot.active = false;
    slot.boot_id = 0;
    slot.topic_hash = 0;
    slot.schema_hash = 0;
    slot.msg_seq = 0;
    slot.chunk_count = 0;
    slot.received_mask = 0;
    slot.total_bytes = 0;
    slot.publish_time_us = 0;
    slot.first_seen_us = 0;
    slot.lru_seq = 0;
  }
  for (DedupTopicEntry& entry : dedup_topics_) {
    entry.active = false;
    entry.boot_id = 0;
    entry.topic_hash = 0;
    entry.last_used_seq = 0;
    entry.next_ring_index = 0;
    entry.completed_seqs.fill(0);
  }
  slot_lru_counter_ = 0;
  dedup_lru_counter_ = 0;
}

bool Reassembler::IsDuplicate(std::uint32_t boot_id, std::uint64_t topic_hash,
                              std::uint32_t msg_seq) noexcept {
  for (DedupTopicEntry& entry : dedup_topics_) {
    if (entry.active && entry.boot_id == boot_id &&
        entry.topic_hash == topic_hash) {
      for (const std::uint32_t seq : entry.completed_seqs) {
        if (seq == msg_seq) {
          entry.last_used_seq = ++dedup_lru_counter_;
          return true;
        }
      }
      return false;
    }
  }
  return false;
}

Reassembler::DedupTopicEntry* Reassembler::FindOrEvictDedupEntry(
    std::uint32_t boot_id, std::uint64_t topic_hash) noexcept {
  if (dedup_topics_.empty()) {
    return nullptr;
  }
  DedupTopicEntry* free_entry = nullptr;
  DedupTopicEntry* lru_entry = &dedup_topics_[0];
  for (DedupTopicEntry& entry : dedup_topics_) {
    if (entry.active && entry.boot_id == boot_id &&
        entry.topic_hash == topic_hash) {
      return &entry;
    }
    if (!entry.active && free_entry == nullptr) {
      free_entry = &entry;
    }
    if (entry.active && entry.last_used_seq < lru_entry->last_used_seq) {
      lru_entry = &entry;
    }
  }
  DedupTopicEntry* target = free_entry != nullptr ? free_entry : lru_entry;
  target->active = true;
  target->boot_id = boot_id;
  target->topic_hash = topic_hash;
  target->next_ring_index = 0;
  target->completed_seqs.fill(0);
  return target;
}

void Reassembler::RecordCompleted(std::uint32_t boot_id,
                                  std::uint64_t topic_hash,
                                  std::uint32_t msg_seq) noexcept {
  DedupTopicEntry* entry = FindOrEvictDedupEntry(boot_id, topic_hash);
  if (entry == nullptr) {
    return;
  }
  entry->last_used_seq = ++dedup_lru_counter_;
  entry->completed_seqs[entry->next_ring_index] = msg_seq;
  entry->next_ring_index = (entry->next_ring_index + 1) % kDedupHistoryPerTopic;
}

ReassembleResult Reassembler::AcceptChunk(
    const WireHeader& header, std::span<const std::uint8_t> chunk_payload,
    std::uint64_t now_us) noexcept {
  ReassembleResult result;
  if (header.frame_type != FrameType::kData || !ValidateHeader(header)) {
    return result;
  }
  const std::size_t expected_bytes = ExpectedChunkPayloadBytes(
      header.total_bytes, header.chunk_index, header.chunk_count);
  if (expected_bytes == 0 || chunk_payload.size() != expected_bytes) {
    return result;
  }

  if (IsDuplicate(header.boot_id, header.topic_hash, header.msg_seq)) {
    result.status = ReassembleResult::Status::kDuplicateDropped;
    result.msg_seq = header.msg_seq;
    result.publish_time_us = header.publish_time_us;
    return result;
  }

  // Drop-old policy: any older incomplete sequence for the same
  // (boot_id, topic_hash) is evicted when a newer msg_seq arrives.
  std::uint32_t dropped = 0;
  Slot* matching_slot = nullptr;
  Slot* free_slot = nullptr;
  Slot* lru_slot = &slots_[0];

  for (Slot& slot : slots_) {
    if (!slot.active) {
      if (free_slot == nullptr) {
        free_slot = &slot;
      }
      continue;
    }
    if (slot.boot_id == header.boot_id &&
        slot.topic_hash == header.topic_hash) {
      if (static_cast<std::int32_t>(header.msg_seq - slot.msg_seq) > 0) {
        slot.active = false;
        ++dropped;
        if (free_slot == nullptr) {
          free_slot = &slot;
        }
        continue;
      }
      if (slot.msg_seq == header.msg_seq) {
        matching_slot = &slot;
      }
    }
    if (slot.lru_seq < lru_slot->lru_seq) {
      lru_slot = &slot;
    }
  }

  result.dropped_incomplete_count = dropped;

  // Single-chunk fast path.
  if (header.chunk_count == 1) {
    if (matching_slot != nullptr) {
      // A multi-chunk slot with the same msg_seq disagrees on chunk_count.
      result.status = ReassembleResult::Status::kInvalidChunk;
      return result;
    }
    std::memcpy(last_complete_.data(), chunk_payload.data(),
                chunk_payload.size());
    RecordCompleted(header.boot_id, header.topic_hash, header.msg_seq);
    result.status = ReassembleResult::Status::kComplete;
    result.payload = std::span<std::byte>{
        last_complete_.data(), static_cast<std::size_t>(header.total_bytes)};
    result.publish_time_us = header.publish_time_us;
    result.msg_seq = header.msg_seq;
    return result;
  }

  const auto chunk_bit = static_cast<std::uint8_t>(1u << header.chunk_index);
  if (matching_slot != nullptr) {
    if (matching_slot->chunk_count != header.chunk_count ||
        matching_slot->total_bytes != header.total_bytes ||
        matching_slot->schema_hash != header.schema_hash ||
        matching_slot->publish_time_us != header.publish_time_us) {
      result.status = ReassembleResult::Status::kInvalidChunk;
      return result;
    }
    if ((matching_slot->received_mask & chunk_bit) != 0) {
      // Idempotent duplicate chunk for an active incomplete message.
      matching_slot->lru_seq = ++slot_lru_counter_;
      result.status = ReassembleResult::Status::kPending;
      result.msg_seq = header.msg_seq;
      result.publish_time_us = header.publish_time_us;
      return result;
    }
  } else {
    Slot* target = free_slot;
    if (target == nullptr) {
      target = lru_slot;
      ++result.dropped_incomplete_count;
    }
    target->active = true;
    target->boot_id = header.boot_id;
    target->topic_hash = header.topic_hash;
    target->schema_hash = header.schema_hash;
    target->msg_seq = header.msg_seq;
    target->chunk_count = header.chunk_count;
    target->received_mask = 0;
    target->total_bytes = header.total_bytes;
    target->publish_time_us = header.publish_time_us;
    target->first_seen_us = now_us;
    matching_slot = target;
  }

  const std::size_t dst_offset =
      static_cast<std::size_t>(header.chunk_index) * kMaxPayloadBytes;
  std::memcpy(matching_slot->buffer.data() + dst_offset, chunk_payload.data(),
              chunk_payload.size());
  matching_slot->received_mask |= chunk_bit;
  matching_slot->lru_seq = ++slot_lru_counter_;

  const auto complete_mask =
      static_cast<std::uint8_t>((1u << matching_slot->chunk_count) - 1u);
  if (matching_slot->received_mask == complete_mask) {
    const std::size_t total_bytes = matching_slot->total_bytes;
    std::memcpy(last_complete_.data(), matching_slot->buffer.data(),
                total_bytes);
    matching_slot->active = false;
    RecordCompleted(header.boot_id, header.topic_hash, header.msg_seq);
    result.status = ReassembleResult::Status::kComplete;
    result.payload = std::span<std::byte>{last_complete_.data(), total_bytes};
    result.publish_time_us = header.publish_time_us;
    result.msg_seq = header.msg_seq;
    return result;
  }

  result.status = ReassembleResult::Status::kPending;
  result.msg_seq = header.msg_seq;
  result.publish_time_us = header.publish_time_us;
  return result;
}

std::size_t Reassembler::ExpireStale(std::uint64_t now_us) noexcept {
  std::size_t expired = 0;
  for (Slot& slot : slots_) {
    if (!slot.active) {
      continue;
    }
    if (now_us >= slot.first_seen_us &&
        (now_us - slot.first_seen_us) > slot_timeout_us_) {
      slot.active = false;
      ++expired;
    }
  }
  return expired;
}

std::size_t Reassembler::active_slot_count() const noexcept {
  std::size_t count = 0;
  for (const Slot& slot : slots_) {
    if (slot.active) {
      ++count;
    }
  }
  return count;
}

}  // namespace talos::rtms_udp
