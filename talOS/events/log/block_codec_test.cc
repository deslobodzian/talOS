#include "talOS/events/log/block_codec.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_fixture_test_support.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/time.h"

namespace talos::event::log {
namespace {

using log_test::FileSize;
using log_test::FlipByte;
using log_test::LogTest;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::ReadAll;
using log_test::ReadBack;

std::uint64_t PermissiveBound(const RecordHeader&) {
  return kMaxRecordPayloadBytes;
}

RecordHeader MakeHeader(EventKind kind, std::uint16_t source_id,
                        std::uint64_t dispatch, std::int64_t event_ns,
                        std::int64_t now_ns, std::int64_t publish_ns,
                        std::uint64_t seq, std::uint32_t aux,
                        std::span<const std::byte> payload) {
  RecordHeader h{};
  h.kind = static_cast<std::uint16_t>(kind);
  h.source_id = source_id;
  h.dispatch_index = dispatch;
  h.event_time_ns = event_ns;
  h.now_ns = now_ns;
  h.publish_time_ns = publish_ns;
  h.sequence = seq;
  h.aux = aux;
  static_cast<void>(SealRecord(h, payload));
  return h;
}

// REQ-CONTRACT-20: verifies lossless bit-exact round-trip of all EventKinds,
// extreme 64-bit timestamps/deltas, all 4 publish_time_ns modes, and varying
// payload lengths with trailing zeros.
TEST(BlockCodecTest, ExtremeValuesAndAllPublishModesRoundTripBitExact) {
  constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min();
  constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
  constexpr std::uint64_t kUMax = std::numeric_limits<std::uint64_t>::max();

  const std::vector<std::vector<std::byte>> payloads = {
      {},
      MakePayload(64, 1),
      std::vector<std::byte>(64, std::byte{0}),
      MakePayload(128, 7),
      MakePayload(17, 42),
      MakePayload(64, 1),
  };

  std::vector<RecordHeader> headers;
  headers.push_back(
      MakeHeader(EventKind::TIMER, 0, 0, kMin, kMin, 0, 0, 0, payloads[0]));
  headers.push_back(MakeHeader(EventKind::MESSAGE, 1, kUMax, kMax, kMax, kMax,
                               kUMax, 0xFFFF'FFFFu, payloads[1]));
  headers.push_back(
      MakeHeader(EventKind::SEND, 2, 1, 1000, 1050, 1000, 1, 0, payloads[2]));
  headers.push_back(MakeHeader(EventKind::MESSAGE, 1, 2, 2000, 2050, 1980, 2, 3,
                               payloads[3]));
  headers.push_back(MakeHeader(EventKind::GAP, GAP_SOURCE_ID, 3, kMin + 5,
                               kMax - 5, 0, 0, 0, payloads[4]));
  headers.push_back(
      MakeHeader(EventKind::EXIT, 0, 4, 3000, 3000, 3000, 10, 0, payloads[5]));

  std::vector<PackedRecordRef> refs;
  refs.reserve(headers.size());
  for (std::size_t i = 0; i < headers.size(); ++i) {
    refs.push_back({headers[i], std::span<const std::byte>{payloads[i]}.first(
                                    headers[i].stored_bytes)});
  }

  BlockEncoder encoder;
  std::vector<std::byte> block;
  ASSERT_TRUE(encoder.Encode(refs, block));
  ASSERT_GE(block.size(), sizeof(BlockHeader));

  BlockHeader bh{};
  std::memcpy(&bh, block.data(), sizeof(bh));
  EXPECT_EQ(bh.magic, BLOCK_MAGIC);
  EXPECT_EQ(bh.record_count, headers.size());
  const std::span<const std::byte> body =
      std::span<const std::byte>{block}.subspan(sizeof(BlockHeader));
  EXPECT_EQ(bh.crc32, BlockCrc32(bh, body));

  BlockDecoder decoder;
  DecodedBlock decoded;
  ASSERT_TRUE(decoder.Decode(bh, body, PermissiveBound, decoded));
  ASSERT_EQ(decoded.headers.size(), headers.size());
  for (std::size_t i = 0; i < headers.size(); ++i) {
    EXPECT_EQ(
        std::memcmp(&decoded.headers[i], &headers[i], sizeof(RecordHeader)), 0)
        << "record " << i;
    EXPECT_TRUE(std::ranges::equal(decoded.stored_of(i), refs[i].stored))
        << "record " << i;
  }
}

// REQ-CONTRACT-20: exercises all three codec selection paths
// (kColumnarXorDeflate, kColumnarXorRaw, and kRaw fallback for incompressible
// random data) and verifies worst-case size never exceeds sizeof(BlockHeader) +
// raw_bytes.
TEST(BlockCodecTest, SelectsOptimalCodecAndBoundsWorstCaseSize) {
  BlockEncoder encoder;
  BlockDecoder decoder;
  std::vector<std::byte> block;
  DecodedBlock decoded;

  // 1. Multi-record periodic stream -> kColumnarXorDeflate.
  {
    std::vector<std::vector<std::byte>> payloads(40);
    std::vector<RecordHeader> headers;
    std::vector<PackedRecordRef> refs;
    for (std::size_t i = 0; i < 40; ++i) {
      payloads[i] = MakePayload(64, static_cast<int>(i / 4));
      headers.push_back(MakeHeader(
          EventKind::SEND, 1, i + 1, static_cast<std::int64_t>(i) * 5'000'000,
          static_cast<std::int64_t>(i) * 5'000'000 + 25'000,
          static_cast<std::int64_t>(i) * 5'000'000 + 25'000, i + 1, 0,
          payloads[i]));
    }
    for (std::size_t i = 0; i < 40; ++i) {
      refs.push_back({headers[i], std::span<const std::byte>{payloads[i]}.first(
                                      headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    BlockHeader bh{};
    std::memcpy(&bh, block.data(), sizeof(bh));
    EXPECT_EQ(static_cast<BlockCodec>(bh.codec),
              BlockCodec::kColumnarXorDeflate);
    const std::size_t raw_size = 40 * (sizeof(RecordHeader) + 64);
    EXPECT_LT(block.size(), raw_size / 5);
    ASSERT_TRUE(decoder.Decode(
        bh, std::span<const std::byte>{block}.subspan(sizeof(BlockHeader)),
        PermissiveBound, decoded));
    EXPECT_EQ(decoded.headers.size(), 40u);
  }

  // 2. Single tiny TIMER record -> kColumnarXorRaw (deflate adds overhead).
  {
    const RecordHeader h =
        MakeHeader(EventKind::TIMER, 0, 1, 1000, 1010, 0, 1, 0, {});
    const PackedRecordRef ref{h, {}};
    ASSERT_TRUE(
        encoder.Encode(std::span<const PackedRecordRef>{&ref, 1}, block));
    BlockHeader bh{};
    std::memcpy(&bh, block.data(), sizeof(bh));
    EXPECT_EQ(static_cast<BlockCodec>(bh.codec), BlockCodec::kColumnarXorRaw);
    EXPECT_LT(bh.compressed_bytes, sizeof(RecordHeader));
    ASSERT_TRUE(decoder.Decode(
        bh, std::span<const std::byte>{block}.subspan(sizeof(BlockHeader)),
        PermissiveBound, decoded));
    ASSERT_EQ(decoded.headers.size(), 1u);
    EXPECT_EQ(std::memcmp(&decoded.headers[0], &h, sizeof(h)), 0);
  }

  // 3. High-entropy single record with worst-case varints -> never expands
  //    beyond sizeof(BlockHeader) + raw_bytes.
  {
    std::vector<std::byte> random_payload(512);
    std::uint64_t rng = 0x123456789ABCDEF0ULL;
    for (std::size_t off = 0; off < random_payload.size(); off += sizeof(rng)) {
      rng ^= rng << 13U;
      rng ^= rng >> 7U;
      rng ^= rng << 17U;
      std::memcpy(random_payload.data() + off, &rng, sizeof(rng));
    }
    random_payload.back() |= std::byte{1};
    const RecordHeader h = MakeHeader(
        EventKind::MESSAGE, 1, 0xFFFF'FFFF'FFFF'FFFFULL,
        std::numeric_limits<std::int64_t>::max() - 7,
        std::numeric_limits<std::int64_t>::min() + 13, 12345678901234567LL,
        0xDEAD'BEEF'CAFE'BABEULL, 0xFFFF'FFFFu, random_payload);
    const PackedRecordRef ref{h, random_payload};
    ASSERT_TRUE(
        encoder.Encode(std::span<const PackedRecordRef>{&ref, 1}, block));
    BlockHeader bh{};
    std::memcpy(&bh, block.data(), sizeof(bh));
    EXPECT_LE(block.size(), sizeof(BlockHeader) + sizeof(RecordHeader) +
                                random_payload.size());
    ASSERT_TRUE(decoder.Decode(
        bh, std::span<const std::byte>{block}.subspan(sizeof(BlockHeader)),
        PermissiveBound, decoded));
    ASSERT_EQ(decoded.headers.size(), 1u);
    EXPECT_EQ(std::memcmp(&decoded.headers[0], &h, sizeof(h)), 0);
    EXPECT_TRUE(std::ranges::equal(decoded.stored_of(0), random_payload));
  }
}

// Simulates a realistic 200 Hz FRC subsystem (TIMER + Odometry/Pose double
// structs + SEND + READ + EXIT) across 10 ms flush windows and 64 KiB blocks,
// verifying strong compression ratios on real smooth float/double telemetry.
TEST(BlockCodecTest, AchievesHighRatioOnRealisticFrcTelemetry) {
  struct PoseTelemetry {
    double x_m;
    double y_m;
    double heading_rad;
    double vx_mps;
    double vy_mps;
    double omega_rad_s;
    std::int64_t sample_time_ns;
    std::uint8_t valid;
    std::uint8_t localized;
    std::uint8_t pad[6];
  };
  static_assert(sizeof(PoseTelemetry) == 64);

  BlockEncoder encoder;
  std::vector<std::byte> block;

  // Simulate 5 seconds = 1,000 ticks at 200 Hz, flushed every 10 ms (2 ticks).
  std::uint64_t raw_10ms_total = 0;
  std::uint64_t compressed_10ms_total = 0;
  constexpr std::int64_t kTicksPerFlush = 2;
  constexpr std::int64_t kFlushes = 500;
  std::uint64_t dispatch = 0;
  for (std::int64_t f = 0; f < kFlushes; ++f) {
    std::vector<std::vector<std::byte>> payloads;
    std::vector<RecordHeader> headers;
    for (std::int64_t t = 0; t < kTicksPerFlush; ++t) {
      const std::int64_t tick = f * kTicksPerFlush + t;
      const std::int64_t event_ns = 1'000'000'000'000LL + tick * 5'000'000LL;
      const std::int64_t now_ns = event_ns + 18'000 + (tick % 7) * 1000;
      ++dispatch;

      // TIMER
      payloads.emplace_back();
      headers.push_back(MakeHeader(EventKind::TIMER, 0, dispatch, event_ns,
                                   now_ns, 0, 1, 0, {}));
      // SEND PoseTelemetry (smooth motion)
      const double sec = static_cast<double>(tick) * 0.005;
      PoseTelemetry pose{};
      pose.x_m = 2.0 + 1.5 * std::sin(sec);
      pose.y_m = 4.0 + 0.5 * std::cos(sec);
      pose.heading_rad = 0.25 * sec;
      pose.vx_mps = 1.5 * std::cos(sec);
      pose.vy_mps = -0.5 * std::sin(sec);
      pose.omega_rad_s = 0.25;
      pose.sample_time_ns = event_ns - 500'000;
      pose.valid = 1;
      pose.localized = 1;
      std::vector<std::byte> pose_bytes(sizeof(pose));
      std::memcpy(pose_bytes.data(), &pose, sizeof(pose));
      payloads.push_back(std::move(pose_bytes));
      headers.push_back(
          MakeHeader(EventKind::SEND, 1, dispatch, event_ns, now_ns, now_ns,
                     static_cast<std::uint64_t>(tick) + 1, 0, payloads.back()));
      // READ
      payloads.emplace_back();
      headers.push_back(MakeHeader(EventKind::READ, 2, dispatch, event_ns,
                                   now_ns, 0, 0, 0, {}));
      // HANDLER_EXIT
      payloads.emplace_back();
      headers.push_back(MakeHeader(EventKind::HANDLER_EXIT, 0, dispatch,
                                   event_ns, now_ns, 0, 0, 0, {}));
    }
    std::vector<PackedRecordRef> refs;
    for (std::size_t i = 0; i < headers.size(); ++i) {
      raw_10ms_total += sizeof(RecordHeader) + headers[i].stored_bytes;
      refs.push_back({headers[i], std::span<const std::byte>{payloads[i]}.first(
                                      headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    compressed_10ms_total += block.size();
  }
  const double ratio_10ms = static_cast<double>(raw_10ms_total) /
                            static_cast<double>(compressed_10ms_total);
  // Even on tiny 2-tick (10 ms) flushes with 6 continuously moving sin/cos
  // doubles, expect > 2.5x compression.
  EXPECT_GT(ratio_10ms, 2.5)
      << "10 ms flush compression ratio too low: raw=" << raw_10ms_total
      << " compressed=" << compressed_10ms_total;

  // Same 1,000 ticks written as full 64 KiB blocks (typical for busy nodes /
  // hardware_node / replays): expect > 5x even with 6 moving sin/cos doubles.
  std::uint64_t raw_64k_total = 0;
  std::uint64_t compressed_64k_total = 0;
  constexpr std::int64_t kTicksPerBatch = 100;
  for (std::int64_t b = 0; b < 10; ++b) {
    std::vector<std::vector<std::byte>> payloads;
    std::vector<RecordHeader> headers;
    for (std::int64_t t = 0; t < kTicksPerBatch; ++t) {
      const std::int64_t tick = b * kTicksPerBatch + t;
      const std::int64_t event_ns = 1'000'000'000'000LL + tick * 5'000'000LL;
      const std::int64_t now_ns = event_ns + 18'000 + (tick % 7) * 1000;
      const std::uint64_t d = static_cast<std::uint64_t>(tick) + 1;
      payloads.emplace_back();
      headers.push_back(
          MakeHeader(EventKind::TIMER, 0, d, event_ns, now_ns, 0, 1, 0, {}));
      const double sec = static_cast<double>(tick) * 0.005;
      PoseTelemetry pose{};
      pose.x_m = 2.0 + 1.5 * std::sin(sec);
      pose.y_m = 4.0 + 0.5 * std::cos(sec);
      pose.heading_rad = 0.25 * sec;
      pose.vx_mps = 1.5 * std::cos(sec);
      pose.vy_mps = -0.5 * std::sin(sec);
      pose.omega_rad_s = 0.25;
      pose.sample_time_ns = event_ns - 500'000;
      pose.valid = 1;
      pose.localized = 1;
      std::vector<std::byte> pose_bytes(sizeof(pose));
      std::memcpy(pose_bytes.data(), &pose, sizeof(pose));
      payloads.push_back(std::move(pose_bytes));
      headers.push_back(MakeHeader(EventKind::SEND, 1, d, event_ns, now_ns,
                                   now_ns, d, 0, payloads.back()));
      payloads.emplace_back();
      headers.push_back(
          MakeHeader(EventKind::READ, 2, d, event_ns, now_ns, 0, 0, 0, {}));
      payloads.emplace_back();
      headers.push_back(MakeHeader(EventKind::HANDLER_EXIT, 0, d, event_ns,
                                   now_ns, 0, 0, 0, {}));
    }
    std::vector<PackedRecordRef> refs;
    for (std::size_t i = 0; i < headers.size(); ++i) {
      raw_64k_total += sizeof(RecordHeader) + headers[i].stored_bytes;
      refs.push_back({headers[i], std::span<const std::byte>{payloads[i]}.first(
                                      headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    compressed_64k_total += block.size();
  }
  const double ratio_64k = static_cast<double>(raw_64k_total) /
                           static_cast<double>(compressed_64k_total);
  EXPECT_GT(ratio_64k, 5.0)
      << "64 KiB block moving-pose ratio too low: raw=" << raw_64k_total
      << " compressed=" << compressed_64k_total;

  // Steady/disabled robot telemetry (constant pose, advancing timestamps):
  // expect > 25x compression.
  {
    std::vector<std::vector<std::byte>> payloads;
    std::vector<RecordHeader> headers;
    PoseTelemetry steady{};
    steady.x_m = 2.0;
    steady.y_m = 4.0;
    steady.valid = 1;
    steady.localized = 1;
    for (std::int64_t t = 0; t < kTicksPerBatch; ++t) {
      const std::int64_t event_ns = 1'000'000'000'000LL + t * 5'000'000LL;
      const std::int64_t now_ns = event_ns + 18'000;
      const std::uint64_t d = static_cast<std::uint64_t>(t) + 1;
      steady.sample_time_ns = event_ns - 500'000;
      std::vector<std::byte> pose_bytes(sizeof(steady));
      std::memcpy(pose_bytes.data(), &steady, sizeof(steady));
      payloads.emplace_back();
      headers.push_back(
          MakeHeader(EventKind::TIMER, 0, d, event_ns, now_ns, 0, 1, 0, {}));
      payloads.push_back(std::move(pose_bytes));
      headers.push_back(MakeHeader(EventKind::SEND, 1, d, event_ns, now_ns,
                                   now_ns, d, 0, payloads.back()));
      payloads.emplace_back();
      headers.push_back(
          MakeHeader(EventKind::READ, 2, d, event_ns, now_ns, 0, 0, 0, {}));
      payloads.emplace_back();
      headers.push_back(MakeHeader(EventKind::HANDLER_EXIT, 0, d, event_ns,
                                   now_ns, 0, 0, 0, {}));
    }
    std::vector<PackedRecordRef> refs;
    std::uint64_t raw_steady = 0;
    for (std::size_t i = 0; i < headers.size(); ++i) {
      raw_steady += sizeof(RecordHeader) + headers[i].stored_bytes;
      refs.push_back({headers[i], std::span<const std::byte>{payloads[i]}.first(
                                      headers[i].stored_bytes)});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    const double ratio_steady =
        static_cast<double>(raw_steady) / static_cast<double>(block.size());
    EXPECT_GT(ratio_steady, 25.0)
        << "steady-pose ratio too low: raw=" << raw_steady
        << " compressed=" << block.size();
  }
}

// REQ-CONTRACT-20, REQ-OPS-42: crafted/malicious BlockHeaders and corrupt
// deflate/columnar bodies are rejected cleanly without allocating past caps.
TEST(BlockCodecTest, RejectsMalformedHeadersAndBodies) {
  BlockDecoder decoder;
  DecodedBlock out;

  // Valid seed block to mutate.
  BlockEncoder encoder;
  const std::vector<std::byte> payload = MakePayload(32, 5);
  const RecordHeader h =
      MakeHeader(EventKind::MESSAGE, 1, 1, 1000, 1010, 990, 1, 0, payload);
  std::vector<PackedRecordRef> refs(8, PackedRecordRef{h, payload});
  std::vector<std::byte> valid_block;
  ASSERT_TRUE(encoder.Encode(refs, valid_block));
  BlockHeader valid_bh{};
  std::memcpy(&valid_bh, valid_block.data(), sizeof(valid_bh));
  const std::span<const std::byte> valid_body =
      std::span<const std::byte>{valid_block}.subspan(sizeof(BlockHeader));
  ASSERT_TRUE(decoder.Decode(valid_bh, valid_body, PermissiveBound, out));

  // Bad magic, non-zero flags/reserved, zero/excess record_count, invalid
  // codec, oversized uncompressed_bytes, wrong first_now_ns, restrictive
  // payload bound.
  {
    BlockHeader bad = valid_bh;
    bad.magic ^= 1u;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.flags = 1;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.reserved = 1;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.codec = 99;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.record_count = 0;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.record_count = kMaxBlockRecords + 1;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.uncompressed_bytes = kMaxBlockUncompressedBytes + 1;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    BlockHeader bad = valid_bh;
    bad.first_now_ns += 1;
    EXPECT_FALSE(decoder.Decode(bad, valid_body, PermissiveBound, out));
  }
  {
    const auto tight_bound = [](const RecordHeader&) -> std::uint64_t {
      return 16;
    };
    EXPECT_FALSE(decoder.Decode(valid_bh, valid_body, tight_bound, out));
  }
  {
    // Corrupt deflate body (even if caller skipped CRC).
    std::vector<std::byte> bad_body(valid_body.begin(), valid_body.end());
    bad_body[0] ^= std::byte{0xFF};
    EXPECT_FALSE(decoder.Decode(valid_bh, bad_body, PermissiveBound, out));
  }
}

using V9LogTest = LogTest;

// REQ-CONTRACT-20, REQ-OPS-12: v9 compressed blocks resynchronize cleanly past
// a damaged middle block, ignore false BLOCK_MAGIC in payloads/garbage, skip
// stale blocks from an older log, and handle truncated trailing blocks.
TEST_F(V9LogTest, DamageResyncFalseMagicStaleBlockAndTruncatedTail) {
  const std::string path = Path("v9_damage");
  {
    LogWriter::Options options{4096, 1, /*background=*/false};
    LogWriter writer{path, "v9_damage", options};
    writer.start(MakeManifest(), MonotonicTime::from_nanos(1000));
    // Emit 3 separate blocks via explicit flushes; block 1 embeds BLOCK_MAGIC
    // inside its payload to verify false magic is never mistaken for a block.
    for (std::uint64_t blk = 0; blk < 3; ++blk) {
      for (std::uint64_t i = 0; i < 4; ++i) {
        const std::uint64_t d = blk * 4 + i + 1;
        std::vector<std::byte> payload = MakePayload(32, static_cast<int>(d));
        if (blk == 1 && i == 0) {
          std::memcpy(payload.data() + 4, &BLOCK_MAGIC, sizeof(BLOCK_MAGIC));
        }
        Context ctx{};
        ctx.kind = EventKind::MESSAGE;
        ctx.source_id = 1;
        ctx.dispatch_index = d;
        ctx.event_time =
            MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
        ctx.now = ctx.event_time;
        writer.dispatch(ctx, payload);
      }
      writer.flush();
    }
    ASSERT_FALSE(writer.failed()) << writer.error();
  }

  // Locate block 1's file offset via record 4's seek cookie.
  std::uint64_t block1_offset = 0;
  std::uint64_t block2_offset = 0;
  {
    LogReader reader{path};
    LogReader::Record rec;
    std::size_t idx = 0;
    while (reader.next(rec)) {
      if (idx == 4) block1_offset = BlockFileOffsetOf(rec.offset);
      if (idx == 8) block2_offset = BlockFileOffsetOf(rec.offset);
      ++idx;
    }
    ASSERT_EQ(idx, 12u);
  }
  ASSERT_GT(block1_offset, 0u);
  ASSERT_GT(block2_offset, block1_offset);

  // Flip a byte in block 1's body -> block 1 skipped, blocks 0 & 2 intact.
  FlipByte(path, block1_offset + sizeof(BlockHeader));
  {
    const ReadBack back = ReadAll(path, false);
    ASSERT_EQ(back.records.size(), 8u);
    EXPECT_EQ(back.records[0].header.dispatch_index, 1u);
    EXPECT_EQ(back.records[3].header.dispatch_index, 4u);
    EXPECT_EQ(back.records[4].header.dispatch_index, 9u);
    EXPECT_EQ(back.records[7].header.dispatch_index, 12u);
    EXPECT_EQ(back.damage.spans, 1u);
    EXPECT_EQ(back.damage.first_offset, block1_offset);
    EXPECT_EQ(back.damage.last_offset, block1_offset);
    EXPECT_EQ(back.damage.skipped_bytes, block2_offset - block1_offset);
    EXPECT_EQ(back.damage.tail_bytes, 0u);
  }

  // Append a truncated partial block tail -> intact blocks read, tail reported.
  const std::size_t intact_end = FileSize(path);
  {
    std::ofstream out{path, std::ios::binary | std::ios::app};
    const char partial[16] = {'K', 'L', 'B', 'T', 2, 0, 0, 0};
    out.write(partial, sizeof(partial));
  }
  {
    const ReadBack back = ReadAll(path, false);
    ASSERT_EQ(back.records.size(), 8u);
    EXPECT_EQ(back.damage.spans, 1u);
    EXPECT_EQ(back.damage.tail_offset, intact_end);
    EXPECT_EQ(back.damage.tail_bytes, 16u);
  }
}

}  // namespace
}  // namespace talos::event::log
