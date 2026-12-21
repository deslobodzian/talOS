#include "talOS/rtms_udp/wire.h"

#include <cstring>

#include "talOS/driver_station/little_endian.h"

namespace talos::rtms_udp {
namespace {

constexpr int kU8Bytes = sizeof(std::uint8_t);
constexpr int kU16Bytes = sizeof(std::uint16_t);
constexpr int kU32Bytes = sizeof(std::uint32_t);
constexpr int kU64Bytes = sizeof(std::uint64_t);

bool ValidFrameTypeRaw(std::uint8_t raw) noexcept {
  return raw == static_cast<std::uint8_t>(FrameType::kData) ||
         raw == static_cast<std::uint8_t>(FrameType::kClockPing) ||
         raw == static_cast<std::uint8_t>(FrameType::kClockPong);
}

bool ValidClockExchangePayload(FrameType frame_type,
                               const ClockExchangePayload& payload) noexcept {
  if (payload.t1_us == 0) {
    return false;
  }
  if (frame_type == FrameType::kClockPing) {
    return payload.t2_us == 0 && payload.t3_us == 0;
  }
  if (frame_type == FrameType::kClockPong) {
    return payload.t2_us != 0 && payload.t3_us >= payload.t2_us;
  }
  return false;
}

}  // namespace

bool ValidateHeader(const WireHeader& header) noexcept {
  if (!ValidFrameTypeRaw(static_cast<std::uint8_t>(header.frame_type))) {
    return false;
  }
  if ((header.flags & ~kWireFlagClockSynced) != 0) {
    return false;
  }
  if (header.boot_id == 0 || header.msg_seq == 0) {
    return false;
  }
  if (header.chunk_count == 0 || header.chunk_count > kMaxChunks ||
      header.chunk_index >= header.chunk_count) {
    return false;
  }
  if (header.frame_type == FrameType::kClockPing ||
      header.frame_type == FrameType::kClockPong) {
    return header.topic_hash == 0 && header.schema_hash == 0 &&
           header.publish_time_us == 0 && header.chunk_count == 1 &&
           header.chunk_index == 0 &&
           header.total_bytes == kClockExchangePayloadBytes;
  }
  // FrameType::kData
  if (header.topic_hash == 0 || header.schema_hash == 0) {
    return false;
  }
  const std::size_t expected_chunks = ExpectedChunkCount(header.total_bytes);
  return expected_chunks != 0 && header.chunk_count == expected_chunks;
}

bool EncodeHeader(const WireHeader& header,
                  std::span<std::uint8_t> out) noexcept {
  if (out.size() < kHeaderBytes || !ValidateHeader(header)) {
    return false;
  }
  driver_station::LittleEndianWriter writer{out.first(kHeaderBytes)};
  for (const char c : kMagicBytes) {
    writer.Int(static_cast<std::uint8_t>(c), kU8Bytes);
  }
  writer.Int(kProtocolVersion, kU16Bytes);
  writer.Int(static_cast<std::uint8_t>(header.frame_type), kU8Bytes);
  writer.Int(header.flags, kU8Bytes);
  writer.Int(header.boot_id, kU32Bytes);
  writer.Int(header.topic_hash, kU64Bytes);
  writer.Int(header.schema_hash, kU64Bytes);
  writer.Int(header.msg_seq, kU32Bytes);
  writer.Int(header.chunk_index, kU8Bytes);
  writer.Int(header.chunk_count, kU8Bytes);
  writer.Int(header.total_bytes, kU16Bytes);
  writer.Int(header.publish_time_us, kU64Bytes);
  return writer.ok && writer.pos == kHeaderBytes;
}

std::optional<WireHeader> DecodeHeader(
    std::span<const std::uint8_t> bytes) noexcept {
  if (bytes.size() < kHeaderBytes || bytes.size() > kMaxDatagramBytes) {
    return std::nullopt;
  }
  driver_station::LittleEndianReader reader{bytes.first(kHeaderBytes)};
  for (const char expected : kMagicBytes) {
    const std::uint64_t ch = reader.Int(kU8Bytes);
    if (!reader.ok || ch != static_cast<std::uint8_t>(expected)) {
      return std::nullopt;
    }
  }
  const std::uint64_t version = reader.Int(kU16Bytes);
  if (!reader.ok || version != kProtocolVersion) {
    return std::nullopt;
  }
  const auto frame_type_raw = static_cast<std::uint8_t>(reader.Int(kU8Bytes));
  if (!reader.ok || !ValidFrameTypeRaw(frame_type_raw)) {
    return std::nullopt;
  }
  WireHeader header;
  header.frame_type = static_cast<FrameType>(frame_type_raw);
  header.flags = static_cast<std::uint8_t>(reader.Int(kU8Bytes));
  header.boot_id = static_cast<std::uint32_t>(reader.Int(kU32Bytes));
  header.topic_hash = reader.Int(kU64Bytes);
  header.schema_hash = reader.Int(kU64Bytes);
  header.msg_seq = static_cast<std::uint32_t>(reader.Int(kU32Bytes));
  header.chunk_index = static_cast<std::uint8_t>(reader.Int(kU8Bytes));
  header.chunk_count = static_cast<std::uint8_t>(reader.Int(kU8Bytes));
  header.total_bytes = static_cast<std::uint16_t>(reader.Int(kU16Bytes));
  header.publish_time_us = reader.Int(kU64Bytes);
  if (!reader.Done() || !ValidateHeader(header)) {
    return std::nullopt;
  }
  return header;
}

bool EncodeClockExchange(FrameType frame_type,
                         const ClockExchangePayload& payload,
                         std::span<std::uint8_t> out) noexcept {
  if (out.size() < kClockExchangePayloadBytes ||
      !ValidClockExchangePayload(frame_type, payload)) {
    return false;
  }
  driver_station::LittleEndianWriter writer{
      out.first(kClockExchangePayloadBytes)};
  writer.Int(payload.t1_us, kU64Bytes);
  writer.Int(payload.t2_us, kU64Bytes);
  writer.Int(payload.t3_us, kU64Bytes);
  return writer.ok && writer.pos == kClockExchangePayloadBytes;
}

std::optional<ClockExchangePayload> DecodeClockExchange(
    FrameType frame_type, std::span<const std::uint8_t> bytes) noexcept {
  if (bytes.size() != kClockExchangePayloadBytes) {
    return std::nullopt;
  }
  driver_station::LittleEndianReader reader{bytes};
  ClockExchangePayload payload;
  payload.t1_us = reader.Int(kU64Bytes);
  payload.t2_us = reader.Int(kU64Bytes);
  payload.t3_us = reader.Int(kU64Bytes);
  if (!reader.Done() || !ValidClockExchangePayload(frame_type, payload)) {
    return std::nullopt;
  }
  return payload;
}

bool EncodeDatagram(const WireHeader& header,
                    std::span<const std::uint8_t> payload,
                    std::span<std::uint8_t> out,
                    std::size_t* written_bytes) noexcept {
  if (!ValidateHeader(header)) {
    return false;
  }
  const std::size_t expected_payload_bytes =
      header.frame_type == FrameType::kData
          ? ExpectedChunkPayloadBytes(header.total_bytes, header.chunk_index,
                                      header.chunk_count)
          : kClockExchangePayloadBytes;
  if (expected_payload_bytes == 0 || payload.size() != expected_payload_bytes) {
    return false;
  }
  const std::size_t total_datagram_bytes = kHeaderBytes + payload.size();
  if (total_datagram_bytes > kMaxDatagramBytes ||
      out.size() < total_datagram_bytes) {
    return false;
  }
  if (!EncodeHeader(header, out.first(kHeaderBytes))) {
    return false;
  }
  if (!payload.empty()) {
    std::memcpy(out.data() + kHeaderBytes, payload.data(), payload.size());
  }
  if (written_bytes != nullptr) {
    *written_bytes = total_datagram_bytes;
  }
  return true;
}

std::optional<DecodedDatagram> DecodeDatagram(
    std::span<const std::uint8_t> datagram) noexcept {
  const std::optional<WireHeader> header = DecodeHeader(datagram);
  if (!header.has_value()) {
    return std::nullopt;
  }
  const std::span<const std::uint8_t> payload = datagram.subspan(kHeaderBytes);
  if (header->frame_type == FrameType::kClockPing ||
      header->frame_type == FrameType::kClockPong) {
    if (!DecodeClockExchange(header->frame_type, payload).has_value()) {
      return std::nullopt;
    }
    return DecodedDatagram{*header, payload};
  }
  const std::size_t expected_payload_bytes = ExpectedChunkPayloadBytes(
      header->total_bytes, header->chunk_index, header->chunk_count);
  if (expected_payload_bytes == 0 || payload.size() != expected_payload_bytes) {
    return std::nullopt;
  }
  return DecodedDatagram{*header, payload};
}

}  // namespace talos::rtms_udp
