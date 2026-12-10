#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "../driver_station/little_endian.h"
#include "../protocol/frame.h"
#include "config.h"

namespace talos::hardware {

class Gateway;

uint32_t ComputeCrc32(std::span<const uint8_t> bytes);

namespace detail {
struct ByteWriter {
  std::vector<uint8_t>& buf;
  void Int(uint64_t value, int bytes) {
    for (int i = 0; i < bytes; ++i) {
      buf.push_back(static_cast<uint8_t>(value & 0xFF));
      value >>= 8;
    }
  }
  void Real(double x) { Int(std::bit_cast<uint64_t>(x), 8); }
  void Text(std::string_view s) {
    Int(s.size(), 2);
    for (char c : s) buf.push_back(static_cast<uint8_t>(c));
  }
};

struct SpanByteWriter : driver_station::LittleEndianWriter {
  void Real(double x) noexcept { Int(std::bit_cast<uint64_t>(x), 8); }
  void Text(std::string_view s) noexcept {
    Int(s.size(), 2);
    if (!ok || s.size() > data.size() - pos) {
      ok = false;
      return;
    }
    if (!s.empty()) std::memcpy(data.data() + pos, s.data(), s.size());
    pos += s.size();
  }
};

struct ByteReader : driver_station::LittleEndianReader {
  // Signed 32-bit fields (CAN ids, DIO/PWM channels) travel as their
  // two's-complement bits; the conversion back is modular (C++20).
  int32_t Int32() noexcept {
    return static_cast<int32_t>(static_cast<uint32_t>(Int(4)));
  }
  double Real() noexcept {
    const double x = std::bit_cast<double>(Int(8));
    ok &= std::isfinite(x);
    return x;
  }
  ConfigString Text() noexcept {
    const auto len = Int(2);
    if (!ok || len > kMaxConfigNameLength || len > data.size() - pos) {
      ok = false;
      return {};
    }
    ConfigString s(std::string_view(
        reinterpret_cast<const char*>(data.data() + pos), len));
    pos += len;
    return s;
  }
};

inline void PutLittleEndian(uint8_t* out, uint64_t value, int bytes) {
  for (int i = 0; i < bytes; ++i) {
    out[i] = static_cast<uint8_t>(value & 0xFF);
    value >>= 8;
  }
}

inline uint64_t GetLittleEndian(const uint8_t* in, int bytes) {
  uint64_t value{};
  for (int i = 0; i < bytes; ++i) value |= uint64_t{in[i]} << (i * 8);
  return value;
}
}  // namespace detail

std::size_t SerializeConfigInto(const Config& c,
                                std::span<uint8_t> out) noexcept;
std::vector<uint8_t> SerializeConfig(const Config& c);

// Six legacy bool flags (commissioned, motor inverted/brake/continuous_wrap/
// soft_limits, sensor inverted) intentionally decode leniently as (byte == 1)
// (bytes other than 1 read false) rather than rejecting > 1 like newer flags
// (oppose_master, foc), preserving protocol::kProtocolVersion compatibility
// (docs/DATA_FLOW.md).
bool DeserializeConfig(std::span<const uint8_t> bytes, Config& out) noexcept;

#pragma pack(push, 1)
struct ConfigChunkHeader {
  uint64_t config_id{};
  uint32_t total_crc32{};
  uint32_t total_bytes{};
  uint16_t chunk_index{};
  uint16_t chunk_count{};
  uint32_t chunk_bytes{};
};

enum class ConfigAckStatus : uint8_t {
  kOk = 0,
  kInvalidCrc = 1,
  kMalformed = 2,
  kCeilingExceeded = 3,
  kBackendFailed = 4,
};

struct ConfigAckPayload {
  uint64_t config_id{};
  ConfigAckStatus status{ConfigAckStatus::kOk};
  char reason[64]{};
};
#pragma pack(pop)

static_assert(sizeof(ConfigChunkHeader) == 24, "Update docs/DATA_FLOW.md");
static_assert(sizeof(ConfigAckPayload) == 73, "Update docs/DATA_FLOW.md");

// The packed structs fix the sizes; their bytes travel field by field,
// little-endian, like every other talOS wire payload, never as the host's
// object representation.
void EncodeConfigChunkHeader(const ConfigChunkHeader& header, uint8_t* out);
ConfigChunkHeader DecodeConfigChunkHeader(const uint8_t* in);

// Validate() limits device names and CAN bus names to 63 bytes. Text fields
// also carry a two-byte length; the remaining sizes mirror SerializeConfig.
inline constexpr std::size_t kMaxConfigTextBytes = 2 + 63;
inline constexpr std::size_t kMaxSerializedConfigSize =
    17 + 8 * 2 + kMaxMotors * (304 + 2 * kMaxConfigTextBytes) +
    kMaxSensors * (88 + 2 * kMaxConfigTextBytes) +
    (kMaxDigitalInputs + kMaxDigitalOutputs + kMaxAnalogInputs +
     kMaxPwmOutputs) *
        (6 + kMaxConfigTextBytes) +
    kMaxEncoders * (27 + kMaxConfigTextBytes) +
    kMaxLeds * (17 + 2 * kMaxConfigTextBytes);
static_assert(
    kMaxSerializedConfigSize == 13411,
    "Serialized config maximum changed; update tools/data_flow_sizes_test.cc");
inline constexpr std::size_t kMaxConfigChunkData =
    protocol::kMaxPayloadSize - sizeof(ConfigChunkHeader);
// A custom payload budget may leave only one data byte per chunk.
inline constexpr std::size_t kMaxConfigChunkCount = kMaxSerializedConfigSize;
static_assert(kMaxConfigChunkCount <= std::numeric_limits<uint16_t>::max());

inline std::vector<std::vector<uint8_t>> CreateConfigChunks(
    const Config& config, std::size_t max_payload = protocol::kMaxPayloadSize) {
  if (max_payload <= sizeof(ConfigChunkHeader) ||
      max_payload > protocol::kMaxPayloadSize) {
    throw std::invalid_argument("invalid config chunk max_payload");
  }
  const uint64_t config_id = ConfigurationId(config);
  const auto serialized = SerializeConfig(config);
  if (serialized.empty() || serialized.size() > kMaxSerializedConfigSize) {
    throw std::invalid_argument("serialized config exceeds wire limit");
  }
  const uint32_t total_crc32 = ComputeCrc32(serialized);
  const uint32_t total_bytes = static_cast<uint32_t>(serialized.size());

  const std::size_t max_chunk_data = max_payload - sizeof(ConfigChunkHeader);
  const uint16_t chunk_count =
      static_cast<uint16_t>(1 + (serialized.size() - 1) / max_chunk_data);

  std::vector<std::vector<uint8_t>> chunks;
  chunks.reserve(chunk_count);

  for (uint16_t idx = 0; idx < chunk_count; ++idx) {
    const std::size_t offset = std::size_t{idx} * max_chunk_data;
    const std::size_t chunk_size =
        std::min(max_chunk_data, serialized.size() - offset);

    std::vector<uint8_t> chunk(sizeof(ConfigChunkHeader) + chunk_size);
    ConfigChunkHeader hdr;
    hdr.config_id = config_id;
    hdr.total_crc32 = total_crc32;
    hdr.total_bytes = total_bytes;
    hdr.chunk_index = idx;
    hdr.chunk_count = chunk_count;
    hdr.chunk_bytes = static_cast<uint32_t>(chunk_size);

    EncodeConfigChunkHeader(hdr, chunk.data());
    std::memcpy(chunk.data() + sizeof(hdr), serialized.data() + offset,
                chunk_size);
    chunks.push_back(std::move(chunk));
  }
  return chunks;
}

class ConfigAssembler {
 public:
  enum class Status {
    kIncomplete,
    kComplete,
    kInvalidChunk,
    kCrcMismatch,
    kMalformedConfig,
    kCeilingExceeded,
  };

  Status AddChunk(std::span<const uint8_t> payload,
                  std::span<char> error_reason) noexcept {
    ConfigChunkHeader hdr{};
    std::size_t offset = 0;
    if (!BeginChunk(payload, error_reason, hdr, offset)) {
      return Status::kInvalidChunk;
    }
    if (!received_chunks_.test(hdr.chunk_index)) {
      std::memcpy(assembled_buffer_.data() + offset,
                  payload.data() + sizeof(ConfigChunkHeader), hdr.chunk_bytes);
      received_chunks_.set(hdr.chunk_index);
      ++received_count_;
    }
    return FinalizeIfComplete(error_reason);
  }

  Status AddChunk(std::span<const uint8_t> payload,
                  std::string& error_reason) noexcept;

  const Config& config() const { return config_; }
  // The header config_id of the most recently processed chunk (0 before any
  // chunk, after Reset(), or after a chunk shorter than ConfigChunkHeader).
  // Preserved across completion and refusal resets so Endpoint::Tick stamps
  // the rejected transfer's config_id onto refusal ACKs (REQ-CONTRACT-04).
  uint64_t config_id() const { return last_config_id_; }

  void Reset() noexcept;

 private:
  bool BeginChunk(std::span<const uint8_t> payload,
                  std::span<char> error_reason, ConfigChunkHeader& hdr_out,
                  std::size_t& offset_out) noexcept;
  Status FinalizeIfComplete(std::span<char> error_reason) noexcept;
  void ResetAssembly() noexcept;

  uint64_t active_config_id_{0};
  uint64_t last_config_id_{0};
  uint32_t total_crc32_{0};
  uint32_t total_bytes_{0};
  uint16_t chunk_count_{0};
  uint16_t received_count_{0};
  std::size_t chunk_stride_{0};
  std::bitset<kMaxConfigChunkCount> received_chunks_{};
  std::array<uint8_t, kMaxSerializedConfigSize> assembled_buffer_{};
  Config config_{};
};

// The RoboRIO's saved configuration file (ConfigStore in the RoboRIO
// program), little-endian:
//
//   offset 0      8 B  magic "TALOSCFG" (ASCII, in this order)
//   offset 8      2 B  u16 protocol::kProtocolVersion of the program that
//                      wrote it
//   offset 10     n B  SerializeConfig bytes
//   offset 10+n   4 B  CRC32 (ComputeCrc32) of bytes [0, 10+n)
//
// The tag is the protocol version because every config codec change bumps it
// (wire_golden_test pins the config bytes to it), so there is no second
// number to remember. A file of any other version is refused by the tag
// however its body reads, and so is a file written before the tag (the
// config bytes and their CRC32, through protocol 11): it begins with
// period_us, which validation has always held at or below 20000, so its
// bytes 2 and 3 are zero where the magic's are not. A refused file is not
// migrated: the RoboRIO boots unconfigured and waits for the bridge's push.
inline constexpr std::array<uint8_t, 8> kPersistedConfigMagic{
    'T', 'A', 'L', 'O', 'S', 'C', 'F', 'G'};
inline constexpr std::size_t kPersistedConfigHeaderBytes =
    kPersistedConfigMagic.size() + 2;
inline constexpr std::size_t kMaxPersistedConfigSize =
    kPersistedConfigHeaderBytes + kMaxSerializedConfigSize + 4;

inline std::size_t PersistedConfigInto(const Config& config,
                                       std::span<uint8_t> out) noexcept {
  if (out.size() < kPersistedConfigHeaderBytes + 4) return 0;
  std::memcpy(out.data(), kPersistedConfigMagic.data(),
              kPersistedConfigMagic.size());
  detail::PutLittleEndian(out.data() + kPersistedConfigMagic.size(),
                          protocol::kProtocolVersion, 2);
  const std::size_t body_budget = out.size() - kPersistedConfigHeaderBytes - 4;
  const std::size_t body_size = SerializeConfigInto(
      config, out.subspan(kPersistedConfigHeaderBytes, body_budget));
  if (body_size == 0) return 0;
  const std::size_t covered = kPersistedConfigHeaderBytes + body_size;
  detail::PutLittleEndian(out.data() + covered,
                          ComputeCrc32(out.first(covered)), 4);
  return covered + 4;
}

std::vector<uint8_t> PersistedConfig(const Config& config);

// True only for a file PersistedConfig of this protocol version wrote, whose
// CRC holds and whose configuration decodes, keeps the ceilings and
// validates; `config` is left unchanged otherwise.
bool LoadPersistedConfig(std::span<const uint8_t> bytes, Config& config);

inline std::size_t EncodeConfigAck(const ConfigAckPayload& ack,
                                   std::span<uint8_t> out) {
  if (out.size() < sizeof(ConfigAckPayload)) return 0;
  detail::PutLittleEndian(out.data(), ack.config_id, 8);
  out[8] = static_cast<uint8_t>(ack.status);
  std::memcpy(out.data() + 9, ack.reason, sizeof(ack.reason));
  return sizeof(ConfigAckPayload);
}

// Intentionally lenient: accepts any uint8_t status byte without rejecting
// unknown enum values, preserving protocol::kProtocolVersion compatibility
// (docs/DATA_FLOW.md).
inline bool DecodeConfigAck(std::span<const uint8_t> in,
                            ConfigAckPayload& out) {
  if (in.size() != sizeof(ConfigAckPayload)) return false;
  out.config_id = detail::GetLittleEndian(in.data(), 8);
  out.status = static_cast<ConfigAckStatus>(in[8]);
  std::memcpy(out.reason, in.data() + 9, sizeof(out.reason));
  return true;
}

namespace detail {
ConfigAckPayload BuildCompletedConfigAck(
    const Gateway& gateway, uint64_t config_id, bool ok,
    std::optional<uint64_t> enabled_refusals_before,
    const char* fallback_reason);
ConfigAckPayload BuildRejectedConfigAck(uint64_t config_id,
                                        ConfigAssembler::Status status,
                                        const char* reason);
}  // namespace detail

}  // namespace talos::hardware
