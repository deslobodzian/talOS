// Unit tests for talOS/rtms_udp little-endian wire codec (REQ-CONTRACT-03).

#include "talOS/rtms_udp/wire.h"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "rtms_udp/rtms_udp_message_generated.h"
#include "talOS/schema/identity.h"

namespace talos::rtms_udp {
namespace {

static_assert(sizeof(::rtms_udp::RtmsUdpStatus) == 168);
static_assert(alignof(::rtms_udp::RtmsUdpStatus) == 8);

// REQ-CONTRACT-03: Topic hash matches talos::schema::fnv1a64.
TEST(RtmsUdpWireTest, TopicHashMatchesSchemaFnv1a64) {
  EXPECT_EQ(Fnv1a64TopicHash("/ego_pose3d/state"),
            schema::fnv1a64("/ego_pose3d/state"));
  EXPECT_EQ(Fnv1a64TopicHash("/world/state"), schema::fnv1a64("/world/state"));
  EXPECT_NE(Fnv1a64TopicHash("/vision/state"),
            Fnv1a64TopicHash("/drivetrain/state"));
}

// REQ-CONTRACT-03: Exact 48-byte little-endian header encoding and round-trip.
TEST(RtmsUdpWireTest, HeaderExactLittleEndianLayoutAndRoundTrip) {
  const WireHeader hdr{
      .frame_type = FrameType::kData,
      .flags = kWireFlagClockSynced,
      .boot_id = 0x12345678u,
      .topic_hash = 0x0102030405060708ULL,
      .schema_hash = 0x1122334455667788ULL,
      .msg_seq = 0x89ABCDEFu,
      .chunk_index = 1,
      .chunk_count = 2,
      .total_bytes = 2072,
      .publish_time_us = 0xFEDCBA9876543210ULL,
  };
  std::array<std::uint8_t, kHeaderBytes> encoded{};
  ASSERT_TRUE(EncodeHeader(hdr, encoded));

  // Magic "TALOSNET"
  EXPECT_EQ(encoded[0], 'T');
  EXPECT_EQ(encoded[1], 'A');
  EXPECT_EQ(encoded[2], 'L');
  EXPECT_EQ(encoded[3], 'O');
  EXPECT_EQ(encoded[4], 'S');
  EXPECT_EQ(encoded[5], 'N');
  EXPECT_EQ(encoded[6], 'E');
  EXPECT_EQ(encoded[7], 'T');
  // Version = 1 (LE)
  EXPECT_EQ(encoded[8], 0x01);
  EXPECT_EQ(encoded[9], 0x00);
  // FrameType = 1 (kData), flags = 0x01
  EXPECT_EQ(encoded[10], 0x01);
  EXPECT_EQ(encoded[11], 0x01);
  // boot_id = 0x12345678 (LE)
  EXPECT_EQ(encoded[12], 0x78);
  EXPECT_EQ(encoded[13], 0x56);
  EXPECT_EQ(encoded[14], 0x34);
  EXPECT_EQ(encoded[15], 0x12);
  // topic_hash = 0x0102030405060708 (LE)
  EXPECT_EQ(encoded[16], 0x08);
  EXPECT_EQ(encoded[23], 0x01);
  // schema_hash = 0x1122334455667788 (LE)
  EXPECT_EQ(encoded[24], 0x88);
  EXPECT_EQ(encoded[31], 0x11);
  // msg_seq = 0x89ABCDEF (LE)
  EXPECT_EQ(encoded[32], 0xEF);
  EXPECT_EQ(encoded[35], 0x89);
  // chunk_index = 1, chunk_count = 2
  EXPECT_EQ(encoded[36], 1);
  EXPECT_EQ(encoded[37], 2);
  // total_bytes = 2072 = 0x0818 (LE)
  EXPECT_EQ(encoded[38], 0x18);
  EXPECT_EQ(encoded[39], 0x08);
  // publish_time_us = 0xFEDCBA9876543210 (LE)
  EXPECT_EQ(encoded[40], 0x10);
  EXPECT_EQ(encoded[47], 0xFE);

  const auto decoded = DecodeHeader(encoded);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->frame_type, hdr.frame_type);
  EXPECT_EQ(decoded->flags, hdr.flags);
  EXPECT_EQ(decoded->boot_id, hdr.boot_id);
  EXPECT_EQ(decoded->topic_hash, hdr.topic_hash);
  EXPECT_EQ(decoded->schema_hash, hdr.schema_hash);
  EXPECT_EQ(decoded->msg_seq, hdr.msg_seq);
  EXPECT_EQ(decoded->chunk_index, hdr.chunk_index);
  EXPECT_EQ(decoded->chunk_count, hdr.chunk_count);
  EXPECT_EQ(decoded->total_bytes, hdr.total_bytes);
  EXPECT_EQ(decoded->publish_time_us, hdr.publish_time_us);
}

// REQ-CONTRACT-03: ClockPing and ClockPong payload encoding and bounds.
TEST(RtmsUdpWireTest, ClockPingAndPongRoundTripAndValidation) {
  std::array<std::uint8_t, kMaxDatagramBytes> buf{};
  std::array<std::uint8_t, kClockExchangePayloadBytes> ping_payload_bytes{};
  const ClockExchangePayload ping_payload{
      .t1_us = 0x0102030405060708ULL, .t2_us = 0, .t3_us = 0};
  ASSERT_TRUE(EncodeClockExchange(FrameType::kClockPing, ping_payload,
                                  ping_payload_bytes));
  EXPECT_EQ(ping_payload_bytes[0], 0x08);
  EXPECT_EQ(ping_payload_bytes[7], 0x01);

  const WireHeader ping_hdr{
      .frame_type = FrameType::kClockPing,
      .flags = kWireFlagNone,
      .boot_id = 42,
      .topic_hash = 0,
      .schema_hash = 0,
      .msg_seq = 7,
      .chunk_index = 0,
      .chunk_count = 1,
      .total_bytes = kClockExchangePayloadBytes,
      .publish_time_us = 0,
  };
  std::size_t written = 0;
  ASSERT_TRUE(EncodeDatagram(ping_hdr, ping_payload_bytes, buf, &written));
  EXPECT_EQ(written, kHeaderBytes + kClockExchangePayloadBytes);

  const auto decoded_ping =
      DecodeDatagram(std::span<const std::uint8_t>{buf.data(), written});
  ASSERT_TRUE(decoded_ping.has_value());
  EXPECT_EQ(decoded_ping->header.frame_type, FrameType::kClockPing);
  const auto ping_out =
      DecodeClockExchange(FrameType::kClockPing, decoded_ping->payload);
  ASSERT_TRUE(ping_out.has_value());
  EXPECT_EQ(ping_out->t1_us, ping_payload.t1_us);
  EXPECT_EQ(ping_out->t2_us, 0u);
  EXPECT_EQ(ping_out->t3_us, 0u);

  // ClockPong
  std::array<std::uint8_t, kClockExchangePayloadBytes> pong_payload_bytes{};
  const ClockExchangePayload pong_payload{
      .t1_us = 1000, .t2_us = 2000, .t3_us = 2050};
  ASSERT_TRUE(EncodeClockExchange(FrameType::kClockPong, pong_payload,
                                  pong_payload_bytes));
  const WireHeader pong_hdr{
      .frame_type = FrameType::kClockPong,
      .flags = kWireFlagClockSynced,
      .boot_id = 99,
      .topic_hash = 0,
      .schema_hash = 0,
      .msg_seq = 7,
      .chunk_index = 0,
      .chunk_count = 1,
      .total_bytes = kClockExchangePayloadBytes,
      .publish_time_us = 0,
  };
  ASSERT_TRUE(EncodeDatagram(pong_hdr, pong_payload_bytes, buf, &written));
  const auto decoded_pong =
      DecodeDatagram(std::span<const std::uint8_t>{buf.data(), written});
  ASSERT_TRUE(decoded_pong.has_value());
  const auto pong_out =
      DecodeClockExchange(FrameType::kClockPong, decoded_pong->payload);
  ASSERT_TRUE(pong_out.has_value());
  EXPECT_EQ(pong_out->t1_us, 1000u);
  EXPECT_EQ(pong_out->t2_us, 2000u);
  EXPECT_EQ(pong_out->t3_us, 2050u);
}

// REQ-CONTRACT-03: Single-chunk and multi-chunk kData datagram sizes.
TEST(RtmsUdpWireTest, DataDatagramChunkSizingAndRoundTrip) {
  for (const std::size_t total_bytes :
       {std::size_t{1}, std::size_t{64}, std::size_t{72}, std::size_t{112},
        std::size_t{1424}, std::size_t{1425}, std::size_t{1432},
        std::size_t{2072}, std::size_t{4096}}) {
    const std::size_t chunks = ExpectedChunkCount(total_bytes);
    ASSERT_GE(chunks, 1u);
    ASSERT_LE(chunks, kMaxChunks);
    std::vector<std::uint8_t> message(total_bytes);
    for (std::size_t i = 0; i < total_bytes; ++i) {
      message[i] = static_cast<std::uint8_t>((i * 37u + 11u) & 0xFFu);
    }

    for (std::size_t c = 0; c < chunks; ++c) {
      const std::size_t offset = c * kMaxPayloadBytes;
      const std::size_t chunk_len =
          ExpectedChunkPayloadBytes(total_bytes, static_cast<std::uint8_t>(c),
                                    static_cast<std::uint8_t>(chunks));
      ASSERT_GT(chunk_len, 0u);
      ASSERT_LE(kHeaderBytes + chunk_len, kMaxDatagramBytes);

      const WireHeader hdr{
          .frame_type = FrameType::kData,
          .flags = kWireFlagNone,
          .boot_id = 123,
          .topic_hash = Fnv1a64TopicHash("/world/state"),
          .schema_hash = 0xCAFEBABE12345678ULL,
          .msg_seq = 55,
          .chunk_index = static_cast<std::uint8_t>(c),
          .chunk_count = static_cast<std::uint8_t>(chunks),
          .total_bytes = static_cast<std::uint16_t>(total_bytes),
          .publish_time_us = 987654321ULL,
      };
      std::array<std::uint8_t, kMaxDatagramBytes> dgram{};
      std::size_t written = 0;
      ASSERT_TRUE(EncodeDatagram(
          hdr,
          std::span<const std::uint8_t>{message.data() + offset, chunk_len},
          dgram, &written));
      EXPECT_EQ(written, kHeaderBytes + chunk_len);
      const auto decoded =
          DecodeDatagram(std::span<const std::uint8_t>{dgram.data(), written});
      ASSERT_TRUE(decoded.has_value());
      EXPECT_EQ(decoded->payload.size(), chunk_len);
      EXPECT_TRUE(
          std::equal(decoded->payload.begin(), decoded->payload.end(),
                     message.begin() + static_cast<std::ptrdiff_t>(offset)));
    }
  }
}

// REQ-CONTRACT-03: Strict bounds, magic, version, flags, and payload checks.
TEST(RtmsUdpWireTest, RejectsInvalidAndCorruptedFrames) {
  const WireHeader valid_data{
      .frame_type = FrameType::kData,
      .flags = kWireFlagNone,
      .boot_id = 1,
      .topic_hash = 10,
      .schema_hash = 20,
      .msg_seq = 1,
      .chunk_index = 0,
      .chunk_count = 1,
      .total_bytes = 64,
      .publish_time_us = 100,
  };
  std::array<std::uint8_t, kMaxDatagramBytes> dgram{};
  std::array<std::uint8_t, 64> payload{};
  std::size_t written = 0;
  ASSERT_TRUE(EncodeDatagram(valid_data, payload, dgram, &written));

  // Truncated and oversized.
  EXPECT_FALSE(DecodeHeader(std::span<const std::uint8_t>{dgram.data(), 47}));
  std::array<std::uint8_t, kMaxDatagramBytes + 1> too_big{};
  EXPECT_FALSE(DecodeDatagram(too_big));

  // Bad magic.
  {
    auto bad = dgram;
    bad[0] = 'X';
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
  }
  // Bad version.
  {
    auto bad = dgram;
    bad[8] = 2;
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
  }
  // Bad frame_type.
  {
    auto bad = dgram;
    bad[10] = 4;
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
  }
  // Undefined flag bits.
  {
    auto bad = dgram;
    bad[11] = 0x02;
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
  }
  // boot_id == 0 or msg_seq == 0.
  {
    auto bad = dgram;
    bad[12] = 0;
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
    bad = dgram;
    bad[32] = 0;
    EXPECT_FALSE(
        DecodeDatagram(std::span<const std::uint8_t>{bad.data(), written}));
  }
  // Payload length mismatch vs total_bytes.
  EXPECT_FALSE(
      DecodeDatagram(std::span<const std::uint8_t>{dgram.data(), written - 1}));
  EXPECT_FALSE(
      DecodeDatagram(std::span<const std::uint8_t>{dgram.data(), written + 1}));

  // kData invalid fields in header.
  {
    auto h = valid_data;
    h.topic_hash = 0;
    EXPECT_FALSE(ValidateHeader(h));
    h = valid_data;
    h.schema_hash = 0;
    EXPECT_FALSE(ValidateHeader(h));
    h = valid_data;
    h.total_bytes = 0;
    EXPECT_FALSE(ValidateHeader(h));
    h = valid_data;
    h.total_bytes = kMaxMessageBytes + 1;
    h.chunk_count = kMaxChunks;
    EXPECT_FALSE(ValidateHeader(h));
    h = valid_data;
    h.chunk_count = 2;  // wrong for 64 B
    EXPECT_FALSE(ValidateHeader(h));
    h = valid_data;
    h.chunk_index = 1;
    EXPECT_FALSE(ValidateHeader(h));
  }

  // Ping/Pong invalid payloads and headers.
  {
    EXPECT_FALSE(EncodeClockExchange(
        FrameType::kClockPing, {.t1_us = 0, .t2_us = 0, .t3_us = 0}, dgram));
    EXPECT_FALSE(EncodeClockExchange(
        FrameType::kClockPing, {.t1_us = 10, .t2_us = 1, .t3_us = 0}, dgram));
    EXPECT_FALSE(EncodeClockExchange(
        FrameType::kClockPong, {.t1_us = 10, .t2_us = 0, .t3_us = 0}, dgram));
    EXPECT_FALSE(EncodeClockExchange(
        FrameType::kClockPong, {.t1_us = 10, .t2_us = 50, .t3_us = 49}, dgram));
    EXPECT_FALSE(EncodeClockExchange(
        FrameType::kData, {.t1_us = 10, .t2_us = 0, .t3_us = 0}, dgram));

    WireHeader bad_ping{
        .frame_type = FrameType::kClockPing,
        .flags = kWireFlagNone,
        .boot_id = 1,
        .topic_hash = 1,  // forbidden on Ping
        .schema_hash = 0,
        .msg_seq = 1,
        .chunk_index = 0,
        .chunk_count = 1,
        .total_bytes = kClockExchangePayloadBytes,
        .publish_time_us = 0,
    };
    EXPECT_FALSE(ValidateHeader(bad_ping));
    bad_ping.topic_hash = 0;
    bad_ping.publish_time_us = 1;
    EXPECT_FALSE(ValidateHeader(bad_ping));
    bad_ping.publish_time_us = 0;
    bad_ping.total_bytes = 25;
    EXPECT_FALSE(ValidateHeader(bad_ping));

    // Corrupt Pong payload inside DecodeDatagram.
    const WireHeader valid_pong{
        .frame_type = FrameType::kClockPong,
        .flags = kWireFlagNone,
        .boot_id = 1,
        .topic_hash = 0,
        .schema_hash = 0,
        .msg_seq = 1,
        .chunk_index = 0,
        .chunk_count = 1,
        .total_bytes = kClockExchangePayloadBytes,
        .publish_time_us = 0,
    };
    std::array<std::uint8_t, kHeaderBytes + kClockExchangePayloadBytes>
        bad_pong_dgram{};
    ASSERT_TRUE(EncodeHeader(valid_pong, bad_pong_dgram));
    // All-zero ClockExchangePayload has t1_us == 0, t2_us == 0 -> rejected.
    EXPECT_FALSE(DecodeDatagram(bad_pong_dgram));
  }
}

}  // namespace
}  // namespace talos::rtms_udp
