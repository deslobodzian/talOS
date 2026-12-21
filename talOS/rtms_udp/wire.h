#pragma once

// Little-endian wire codec for the non-safety-critical RTMS-over-UDP bridge
// (REQ-CONTRACT-03). All multi-byte fields are encoded and decoded byte-by-byte
// via LittleEndianWriter / LittleEndianReader over uint8_t spans.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace talos::rtms_udp {

inline constexpr std::array<char, 8> kMagicBytes = {
    'T', 'A', 'L', 'O', 'S', 'N', 'E', 'T',
};
inline constexpr std::uint16_t kProtocolVersion = 1;
inline constexpr std::size_t kHeaderBytes = 48;
// Single IPv4 Ethernet MTU datagram bound: 1500 - 20 (IPv4) - 8 (UDP) = 1472 B.
inline constexpr std::size_t kMaxDatagramBytes = 1472;
inline constexpr std::size_t kMaxPayloadBytes =
    kMaxDatagramBytes - kHeaderBytes;
inline constexpr std::size_t kMaxMessageBytes = 4096;
inline constexpr std::size_t kMaxChunks = 4;
inline constexpr std::size_t kClockExchangePayloadBytes = 24;

static_assert(kMagicBytes.size() == 8);
static_assert(kHeaderBytes == 48);
static_assert(kMaxDatagramBytes == 1472);
static_assert(kMaxPayloadBytes == 1424);
static_assert(kMaxMessageBytes == 4096);
static_assert(kMaxChunks * kMaxPayloadBytes >= kMaxMessageBytes);
static_assert(kClockExchangePayloadBytes == 24);
static_assert(kHeaderBytes + kClockExchangePayloadBytes <= kMaxDatagramBytes);

// Wire header field offsets (48-byte packed little-endian layout).
inline constexpr std::size_t kHeaderMagicOffsetBytes = 0;
inline constexpr std::size_t kHeaderVersionOffsetBytes = 8;
inline constexpr std::size_t kHeaderFrameTypeOffsetBytes = 10;
inline constexpr std::size_t kHeaderFlagsOffsetBytes = 11;
inline constexpr std::size_t kHeaderBootIdOffsetBytes = 12;
inline constexpr std::size_t kHeaderTopicHashOffsetBytes = 16;
inline constexpr std::size_t kHeaderSchemaHashOffsetBytes = 24;
inline constexpr std::size_t kHeaderMsgSeqOffsetBytes = 32;
inline constexpr std::size_t kHeaderChunkIndexOffsetBytes = 36;
inline constexpr std::size_t kHeaderChunkCountOffsetBytes = 37;
inline constexpr std::size_t kHeaderTotalBytesOffsetBytes = 38;
inline constexpr std::size_t kHeaderPublishTimeUsOffsetBytes = 40;

static_assert(kHeaderPublishTimeUsOffsetBytes + sizeof(std::uint64_t) ==
              kHeaderBytes);

enum class FrameType : std::uint8_t {
  kData = 1,
  kClockPing = 2,
  kClockPong = 3,
};

enum WireFlag : std::uint8_t {
  kWireFlagNone = 0,
  kWireFlagClockSynced = 1u << 0,
};

struct WireHeader {
  FrameType frame_type{FrameType::kData};
  std::uint8_t flags{kWireFlagNone};
  std::uint32_t boot_id{0};
  std::uint64_t topic_hash{0};
  std::uint64_t schema_hash{0};
  std::uint32_t msg_seq{0};
  std::uint8_t chunk_index{0};
  std::uint8_t chunk_count{1};
  std::uint16_t total_bytes{0};
  std::uint64_t publish_time_us{0};
};

struct ClockExchangePayload {
  std::uint64_t t1_us{0};
  std::uint64_t t2_us{0};
  std::uint64_t t3_us{0};
};

struct DecodedDatagram {
  WireHeader header;
  std::span<const std::uint8_t> payload;
};

// FNV-1a 64-bit hash over canonical topic name (matches
// talos::schema::fnv1a64).
constexpr std::uint64_t Fnv1a64TopicHash(std::string_view topic) noexcept {
  constexpr std::uint64_t kFnvOffsetBasis = 0xcbf29ce484222645ULL;
  constexpr std::uint64_t kFnvPrime = 0x100000001b3ULL;
  std::uint64_t hash = kFnvOffsetBasis;
  for (const char c : topic) {
    hash ^= static_cast<std::uint8_t>(c);
    hash *= kFnvPrime;
  }
  return hash;
}

// Returns number of chunks required for a kData message of `total_bytes`,
// or 0 if `total_bytes` is 0 or exceeds `kMaxMessageBytes`.
constexpr std::size_t ExpectedChunkCount(std::size_t total_bytes) noexcept {
  if (total_bytes == 0 || total_bytes > kMaxMessageBytes) {
    return 0;
  }
  return (total_bytes + kMaxPayloadBytes - 1) / kMaxPayloadBytes;
}

// Returns expected payload size in bytes for chunk `chunk_index` of
// `chunk_count` in a `total_bytes` kData message, or 0 if parameters are
// invalid.
constexpr std::size_t ExpectedChunkPayloadBytes(
    std::size_t total_bytes, std::uint8_t chunk_index,
    std::uint8_t chunk_count) noexcept {
  if (chunk_count == 0 || chunk_count > kMaxChunks ||
      chunk_index >= chunk_count ||
      ExpectedChunkCount(total_bytes) != chunk_count) {
    return 0;
  }
  if (chunk_index + 1 < chunk_count) {
    return kMaxPayloadBytes;
  }
  return total_bytes - static_cast<std::size_t>(chunk_index) * kMaxPayloadBytes;
}

// Validates all frame-type and structural header invariants.
bool ValidateHeader(const WireHeader& header) noexcept;

// Encodes `header` into the first `kHeaderBytes` bytes of `out`.
// Returns false if `header` is invalid or `out.size() < kHeaderBytes`.
bool EncodeHeader(const WireHeader& header,
                  std::span<std::uint8_t> out) noexcept;

// Decodes and validates a 48-byte header from `bytes`.
// Rejects slices shorter than `kHeaderBytes` or longer than
// `kMaxDatagramBytes`.
std::optional<WireHeader> DecodeHeader(
    std::span<const std::uint8_t> bytes) noexcept;

// Encodes `payload` (24 bytes for ClockPing/ClockPong; chunk bytes for kData).
bool EncodeClockExchange(FrameType frame_type,
                         const ClockExchangePayload& payload,
                         std::span<std::uint8_t> out) noexcept;

std::optional<ClockExchangePayload> DecodeClockExchange(
    FrameType frame_type, std::span<const std::uint8_t> bytes) noexcept;

// Encodes a complete datagram (`header` followed by `payload`) into `out`.
// `payload` and `out` must not overlap. Sets `*written_bytes` if non-null.
bool EncodeDatagram(const WireHeader& header,
                    std::span<const std::uint8_t> payload,
                    std::span<std::uint8_t> out,
                    std::size_t* written_bytes = nullptr) noexcept;

// Validates and decodes an incoming UDP datagram. For ClockPing/ClockPong,
// also validates ClockExchangePayload invariants.
std::optional<DecodedDatagram> DecodeDatagram(
    std::span<const std::uint8_t> datagram) noexcept;

}  // namespace talos::rtms_udp
