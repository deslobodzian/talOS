// Unit tests for talOS/rtms_udp fixed-slot chunk reassembler (REQ-RT-06).

#include "talOS/rtms_udp/reassembler.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <vector>

#include "talOS/node/allocation_probe.h"
#include "talOS/rtms_udp/wire.h"

namespace talos::rtms_udp {
namespace {

WireHeader MakeDataHeader(std::uint32_t boot_id, std::uint64_t topic_hash,
                          std::uint32_t msg_seq, std::size_t total_bytes,
                          std::uint8_t chunk_index,
                          std::uint64_t publish_time_us = 1000) {
  return WireHeader{
      .frame_type = FrameType::kData,
      .flags = kWireFlagNone,
      .boot_id = boot_id,
      .topic_hash = topic_hash,
      .schema_hash = 0x1111222233334444ULL,
      .msg_seq = msg_seq,
      .chunk_index = chunk_index,
      .chunk_count = static_cast<std::uint8_t>(ExpectedChunkCount(total_bytes)),
      .total_bytes = static_cast<std::uint16_t>(total_bytes),
      .publish_time_us = publish_time_us,
  };
}

std::vector<std::uint8_t> MakePattern(std::size_t size, std::uint8_t seed) {
  std::vector<std::uint8_t> data(size);
  for (std::size_t i = 0; i < size; ++i) {
    data[i] = static_cast<std::uint8_t>((i * 29u + seed) & 0xFFu);
  }
  return data;
}

std::span<const std::uint8_t> ChunkSlice(const std::vector<std::uint8_t>& msg,
                                         std::uint8_t chunk_index) {
  const std::size_t offset =
      static_cast<std::size_t>(chunk_index) * kMaxPayloadBytes;
  const std::size_t len = std::min(kMaxPayloadBytes, msg.size() - offset);
  return std::span<const std::uint8_t>{msg.data() + offset, len};
}

void ExpectPayloadEquals(std::span<const std::byte> actual,
                         const std::vector<std::uint8_t>& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  EXPECT_EQ(
      reinterpret_cast<std::uintptr_t>(actual.data()) % kPayloadAlignmentBytes,
      0u);
  for (std::size_t i = 0; i < expected.size(); ++i) {
    ASSERT_EQ(std::to_integer<std::uint8_t>(actual[i]), expected[i])
        << "mismatch at byte " << i;
  }
}

// REQ-RT-06: Single-chunk messages complete immediately with aligned output.
TEST(RtmsUdpReassemblerTest, SingleChunkFastPathAndAlignment) {
  auto reassembler = std::make_unique<Reassembler>();
  const std::uint64_t topic = Fnv1a64TopicHash("/vision/state");

  for (const std::size_t msg_bytes : {64u, 72u, 112u, 1424u}) {
    const auto msg =
        MakePattern(msg_bytes, static_cast<std::uint8_t>(msg_bytes));
    const auto hdr =
        MakeDataHeader(1, topic, static_cast<std::uint32_t>(msg_bytes),
                       msg_bytes, 0, 5000 + msg_bytes);
    const ReassembleResult res =
        reassembler->AcceptChunk(hdr, ChunkSlice(msg, 0), 10'000);
    EXPECT_EQ(res.status, ReassembleResult::Status::kComplete);
    EXPECT_EQ(res.publish_time_us, 5000u + msg_bytes);
    EXPECT_EQ(res.msg_seq, msg_bytes);
    EXPECT_EQ(res.dropped_incomplete_count, 0u);
    ExpectPayloadEquals(res.payload, msg);
  }
  EXPECT_EQ(reassembler->active_slot_count(), 0u);
}

// REQ-RT-06: Multi-chunk reassembly for ObjectDetectionFrame (1432 B),
// WorldState (2072 B), and max 4096 B, including out-of-order chunks.
TEST(RtmsUdpReassemblerTest, MultiChunkAndOutOfOrderReassembly) {
  auto reassembler = std::make_unique<Reassembler>();
  const std::uint64_t topic_det = Fnv1a64TopicHash("/vision/event/detections");
  const std::uint64_t topic_world = Fnv1a64TopicHash("/world/state");

  // 1432 B = 2 chunks (1424 + 8)
  {
    const auto msg = MakePattern(1432, 3);
    const auto h1 = MakeDataHeader(10, topic_det, 1, 1432, 1, 2000);
    const auto h0 = MakeDataHeader(10, topic_det, 1, 1432, 0, 2000);
    auto r1 = reassembler->AcceptChunk(h1, ChunkSlice(msg, 1), 100);
    EXPECT_EQ(r1.status, ReassembleResult::Status::kPending);
    EXPECT_EQ(reassembler->active_slot_count(), 1u);

    auto r0 = reassembler->AcceptChunk(h0, ChunkSlice(msg, 0), 105);
    EXPECT_EQ(r0.status, ReassembleResult::Status::kComplete);
    EXPECT_EQ(reassembler->active_slot_count(), 0u);
    ExpectPayloadEquals(r0.payload, msg);
  }

  // 2072 B = 2 chunks (1424 + 648)
  {
    const auto msg = MakePattern(2072, 7);
    auto r0 = reassembler->AcceptChunk(
        MakeDataHeader(10, topic_world, 1, 2072, 0, 3000), ChunkSlice(msg, 0),
        200);
    EXPECT_EQ(r0.status, ReassembleResult::Status::kPending);
    auto r1 = reassembler->AcceptChunk(
        MakeDataHeader(10, topic_world, 1, 2072, 1, 3000), ChunkSlice(msg, 1),
        210);
    EXPECT_EQ(r1.status, ReassembleResult::Status::kComplete);
    ExpectPayloadEquals(r1.payload, msg);
  }

  // 4096 B = 3 chunks (1424 + 1424 + 1248) in order {2, 0, 1}
  {
    const auto msg = MakePattern(kMaxMessageBytes, 19);
    const std::uint8_t order[] = {2, 0, 1};
    for (std::size_t i = 0; i < 2; ++i) {
      auto r = reassembler->AcceptChunk(
          MakeDataHeader(10, topic_world, 2, kMaxMessageBytes, order[i], 4000),
          ChunkSlice(msg, order[i]), 300 + i);
      EXPECT_EQ(r.status, ReassembleResult::Status::kPending);
    }
    auto r_done = reassembler->AcceptChunk(
        MakeDataHeader(10, topic_world, 2, kMaxMessageBytes, order[2], 4000),
        ChunkSlice(msg, order[2]), 302);
    EXPECT_EQ(r_done.status, ReassembleResult::Status::kComplete);
    ExpectPayloadEquals(r_done.payload, msg);
  }
}

// Idempotent duplicate chunks inside an active incomplete slot return kPending
// without corrupting state; conflicting metadata returns kInvalidChunk.
TEST(RtmsUdpReassemblerTest, ActiveSlotDuplicateChunkAndMetadataMismatch) {
  auto reassembler = std::make_unique<Reassembler>();
  const std::uint64_t topic = Fnv1a64TopicHash("/world/state");
  const auto msg = MakePattern(2072, 5);

  const auto h0 = MakeDataHeader(1, topic, 1, 2072, 0, 1000);
  EXPECT_EQ(reassembler->AcceptChunk(h0, ChunkSlice(msg, 0), 100).status,
            ReassembleResult::Status::kPending);
  // Duplicate chunk 0 in active slot -> idempotent kPending.
  EXPECT_EQ(reassembler->AcceptChunk(h0, ChunkSlice(msg, 0), 101).status,
            ReassembleResult::Status::kPending);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);

  // Conflicting publish_time_us or schema_hash on chunk 1 -> kInvalidChunk.
  auto bad_time = MakeDataHeader(1, topic, 1, 2072, 1, 9999);
  EXPECT_EQ(reassembler->AcceptChunk(bad_time, ChunkSlice(msg, 1), 102).status,
            ReassembleResult::Status::kInvalidChunk);
  auto bad_schema = MakeDataHeader(1, topic, 1, 2072, 1, 1000);
  bad_schema.schema_hash += 1;
  EXPECT_EQ(
      reassembler->AcceptChunk(bad_schema, ChunkSlice(msg, 1), 103).status,
      ReassembleResult::Status::kInvalidChunk);

  // Valid chunk 1 still completes the message.
  const auto h1 = MakeDataHeader(1, topic, 1, 2072, 1, 1000);
  const auto res = reassembler->AcceptChunk(h1, ChunkSlice(msg, 1), 104);
  EXPECT_EQ(res.status, ReassembleResult::Status::kComplete);
  ExpectPayloadEquals(res.payload, msg);
}

// Completed duplicates are dropped within the 64-entry ring; newer msg_seq
// drops older incomplete slots for the same (boot_id, topic_hash).
TEST(RtmsUdpReassemblerTest, DropOldSequenceAndCompletedDedup) {
  auto reassembler = std::make_unique<Reassembler>();
  const std::uint64_t topic = Fnv1a64TopicHash("/world/state");
  const auto msg = MakePattern(2072, 11);

  // Start incomplete msg_seq = 1.
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(1, topic, 1, 2072, 0),
                              ChunkSlice(msg, 0), 100)
                .status,
            ReassembleResult::Status::kPending);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);

  // Newer msg_seq = 2 arrives -> evicts incomplete msg_seq = 1.
  const auto r_newer = reassembler->AcceptChunk(
      MakeDataHeader(1, topic, 2, 2072, 0), ChunkSlice(msg, 0), 110);
  EXPECT_EQ(r_newer.status, ReassembleResult::Status::kPending);
  EXPECT_EQ(r_newer.dropped_incomplete_count, 1u);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);

  // Complete msg_seq = 2.
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(1, topic, 2, 2072, 1),
                              ChunkSlice(msg, 1), 115)
                .status,
            ReassembleResult::Status::kComplete);

  // Replay msg_seq = 2 -> kDuplicateDropped.
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(1, topic, 2, 2072, 0),
                              ChunkSlice(msg, 0), 120)
                .status,
            ReassembleResult::Status::kDuplicateDropped);

  // Different boot_id with msg_seq = 2 succeeds without false dedup.
  const auto single = MakePattern(64, 2);
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(2, topic, 2, 64, 0),
                              ChunkSlice(single, 0), 130)
                .status,
            ReassembleResult::Status::kComplete);

  // ResetAll clears history for boot_id = 1 too.
  reassembler->ResetAll();
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(1, topic, 2, 64, 0),
                              ChunkSlice(single, 0), 140)
                .status,
            ReassembleResult::Status::kComplete);

  // Sequence wraparound: incomplete UINT32_MAX is evicted when msg_seq = 1
  // arrives (REQ-RT-06).
  reassembler->ResetAll();
  EXPECT_EQ(
      reassembler
          ->AcceptChunk(
              MakeDataHeader(
                  1, topic, std::numeric_limits<std::uint32_t>::max(), 2072, 0),
              ChunkSlice(msg, 0), 150)
          .status,
      ReassembleResult::Status::kPending);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);

  const auto r_wrap = reassembler->AcceptChunk(
      MakeDataHeader(1, topic, 1, 2072, 0), ChunkSlice(msg, 0), 160);
  EXPECT_EQ(r_wrap.status, ReassembleResult::Status::kPending);
  EXPECT_EQ(r_wrap.dropped_incomplete_count, 1u);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);

  const auto r_wrap_done = reassembler->AcceptChunk(
      MakeDataHeader(1, topic, 1, 2072, 1), ChunkSlice(msg, 1), 165);
  EXPECT_EQ(r_wrap_done.status, ReassembleResult::Status::kComplete);
  EXPECT_EQ(r_wrap_done.msg_seq, 1u);
  ExpectPayloadEquals(r_wrap_done.payload, msg);
}

TEST(RtmsUdpReassemblerTest, ExpireStaleSlotPoolAndDedupTopicLruEviction) {
  auto reassembler = std::make_unique<Reassembler>(/*max_topics=*/4,
                                                   /*slot_timeout_us=*/50'000);
  const auto msg = MakePattern(2072, 13);

  // Stale slot expiration boundary: > 50'000 us.
  EXPECT_EQ(reassembler
                ->AcceptChunk(MakeDataHeader(1, 100, 1, 2072, 0),
                              ChunkSlice(msg, 0), 1000)
                .status,
            ReassembleResult::Status::kPending);
  EXPECT_EQ(reassembler->ExpireStale(51'000), 0u);
  EXPECT_EQ(reassembler->active_slot_count(), 1u);
  EXPECT_EQ(reassembler->ExpireStale(51'001), 1u);
  EXPECT_EQ(reassembler->active_slot_count(), 0u);

  // Saturate all 16 active slots and verify 17th evicts LRU slot.
  for (std::uint64_t t = 1; t <= kReassemblySlotCount; ++t) {
    const auto res = reassembler->AcceptChunk(
        MakeDataHeader(1, 1000 + t, 1, 2072, 0), ChunkSlice(msg, 0), 1000 + t);
    EXPECT_EQ(res.status, ReassembleResult::Status::kPending);
    EXPECT_EQ(res.dropped_incomplete_count, 0u);
  }
  EXPECT_EQ(reassembler->active_slot_count(), kReassemblySlotCount);
  const auto evict_res = reassembler->AcceptChunk(
      MakeDataHeader(1, 9999, 1, 2072, 0), ChunkSlice(msg, 0), 2000);
  EXPECT_EQ(evict_res.status, ReassembleResult::Status::kPending);
  EXPECT_EQ(evict_res.dropped_incomplete_count, 1u);
  EXPECT_EQ(reassembler->active_slot_count(), kReassemblySlotCount);

  // Submit > max_topics (4) distinct completed topics -> LRU dedup eviction.
  reassembler->ResetAll();
  const auto small = MakePattern(64, 1);
  for (std::uint64_t t = 1; t <= 8; ++t) {
    EXPECT_EQ(reassembler
                  ->AcceptChunk(MakeDataHeader(1, 500 + t, 1, 64, 0),
                                ChunkSlice(small, 0), 3000 + t)
                  .status,
              ReassembleResult::Status::kComplete);
  }
  // Most recent 4 topics (505..508) are still deduplicated.
  for (std::uint64_t t = 5; t <= 8; ++t) {
    EXPECT_EQ(reassembler
                  ->AcceptChunk(MakeDataHeader(1, 500 + t, 1, 64, 0),
                                ChunkSlice(small, 0), 4000)
                  .status,
              ReassembleResult::Status::kDuplicateDropped);
  }
}

// REQ-RT-06: Zero heap allocations during AcceptChunk, ExpireStale, ResetAll.
TEST(RtmsUdpReassemblerTest, ZeroHotPathHeapAllocations) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }

  auto reassembler =
      std::make_unique<Reassembler>(16, kDefaultReassemblyTimeoutUs);
  const auto big = MakePattern(kMaxMessageBytes, 21);
  const auto small = MakePattern(64, 22);

  talos::testing::AllocationProbe probe;
  probe.start();

  // Multi-chunk, single-chunk, duplicate, drop-old, >16 slot eviction, >16
  // dedup topic LRU eviction, ExpireStale, and ResetAll.
  for (std::uint32_t seq = 1; seq <= 20; ++seq) {
    const std::uint64_t topic = 100 + seq;
    // Start incomplete chunk then drop-old with next seq.
    (void)reassembler->AcceptChunk(
        MakeDataHeader(1, topic, seq, kMaxMessageBytes, 0), ChunkSlice(big, 0),
        10'000 + seq);
    for (std::uint8_t c = 0; c < ExpectedChunkCount(kMaxMessageBytes); ++c) {
      (void)reassembler->AcceptChunk(
          MakeDataHeader(1, topic, seq + 100, kMaxMessageBytes, c),
          ChunkSlice(big, c), 11'000 + seq);
    }
    (void)reassembler->AcceptChunk(MakeDataHeader(1, topic + 500, 1, 64, 0),
                                   ChunkSlice(small, 0), 12'000 + seq);
  }
  (void)reassembler->ExpireStale(100'000);
  reassembler->ResetAll();

  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

}  // namespace
}  // namespace talos::rtms_udp
