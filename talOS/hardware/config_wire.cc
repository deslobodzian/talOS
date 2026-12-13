#include "config_wire.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace talos::hardware {
namespace {

template <typename WriterType>
void WriteConfig(WriterType& w, const Config& c) {
  detail::ConfigWriteVisitor<WriterType, Config> visitor{w, c};
  detail::VisitConfig(visitor);
}

void WriteReason(std::span<char> reason, const char* msg) noexcept {
  if (!reason.empty()) {
    std::snprintf(reason.data(), reason.size(), "%s", msg);
  }
}

}  // namespace

uint32_t ComputeCrc32(std::span<const uint8_t> bytes) {
  static const auto table = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k) {
        c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
      }
      t[i] = c;
    }
    return t;
  }();

  uint32_t crc = 0xFFFFFFFFu;
  for (uint8_t b : bytes) {
    crc = table[(crc ^ b) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

std::size_t SerializeConfigInto(const Config& c,
                                std::span<uint8_t> out) noexcept {
  detail::SpanByteWriter w{{out}};
  WriteConfig(w, c);
  return w.ok ? w.pos : 0;
}

std::vector<uint8_t> SerializeConfig(const Config& c) {
  std::vector<uint8_t> buf;
  detail::ByteWriter w{buf};
  WriteConfig(w, c);
  return buf;
}

bool DeserializeConfig(std::span<const uint8_t> bytes, Config& out) noexcept {
  Config c{};
  detail::ByteReader r{{bytes}};
  detail::ConfigReadVisitor<detail::ByteReader, Config> visitor{r, c};
  detail::VisitConfig(visitor);
  if (!r.Done()) return false;
  out = c;
  return true;
}

void EncodeConfigChunkHeader(const ConfigChunkHeader& header, uint8_t* out) {
  if (out == nullptr) return;
  detail::PutLittleEndian(out + 0, header.config_id, 8);
  detail::PutLittleEndian(out + 8, header.total_crc32, 4);
  detail::PutLittleEndian(out + 12, header.total_bytes, 4);
  detail::PutLittleEndian(out + 16, header.chunk_index, 2);
  detail::PutLittleEndian(out + 18, header.chunk_count, 2);
  detail::PutLittleEndian(out + 20, header.chunk_bytes, 4);
}

ConfigChunkHeader DecodeConfigChunkHeader(const uint8_t* in) {
  ConfigChunkHeader header;
  if (in == nullptr) return header;
  header.config_id = detail::GetLittleEndian(in + 0, 8);
  header.total_crc32 =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 8, 4));
  header.total_bytes =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 12, 4));
  header.chunk_index =
      static_cast<uint16_t>(detail::GetLittleEndian(in + 16, 2));
  header.chunk_count =
      static_cast<uint16_t>(detail::GetLittleEndian(in + 18, 2));
  header.chunk_bytes =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 20, 4));
  return header;
}

bool ConfigAssembler::BeginChunk(std::span<const uint8_t> payload,
                                 std::span<char> error_reason,
                                 ConfigChunkHeader& hdr_out,
                                 std::size_t& offset_out) noexcept {
  if (!error_reason.empty()) error_reason[0] = '\0';
  if (payload.size() < sizeof(ConfigChunkHeader)) {
    last_config_id_ = 0;
    WriteReason(error_reason, "chunk payload smaller than header");
    return false;
  }

  const ConfigChunkHeader hdr = DecodeConfigChunkHeader(payload.data());
  last_config_id_ = hdr.config_id;

  if (hdr.chunk_bytes == 0 || hdr.chunk_bytes > kMaxConfigChunkData ||
      payload.size() != sizeof(ConfigChunkHeader) + hdr.chunk_bytes) {
    WriteReason(error_reason, "chunk byte count mismatch");
    return false;
  }

  if (hdr.total_bytes == 0 || hdr.total_bytes > kMaxSerializedConfigSize ||
      hdr.chunk_count == 0 || hdr.chunk_count > kMaxConfigChunkCount ||
      hdr.chunk_count > hdr.total_bytes || hdr.chunk_index >= hdr.chunk_count) {
    WriteReason(error_reason, "invalid chunk index or count");
    return false;
  }

  // Every non-final chunk has the same stride. Infer it from a final chunk
  // too, so out-of-order delivery gets the same bounds checks.
  const bool final_chunk = hdr.chunk_index == hdr.chunk_count - 1;
  std::size_t stride = hdr.chunk_bytes;
  if (final_chunk && hdr.chunk_count > 1) {
    if (hdr.chunk_bytes >= hdr.total_bytes ||
        (hdr.total_bytes - hdr.chunk_bytes) % (hdr.chunk_count - 1) != 0) {
      WriteReason(error_reason, "invalid final chunk size");
      return false;
    }
    stride = (hdr.total_bytes - hdr.chunk_bytes) / (hdr.chunk_count - 1);
  }
  const std::size_t offset = std::size_t{hdr.chunk_index} * stride;
  if (stride == 0 || stride > kMaxConfigChunkData ||
      hdr.chunk_count != (hdr.total_bytes + stride - 1) / stride ||
      offset >= hdr.total_bytes ||
      hdr.chunk_bytes !=
          std::min(stride, std::size_t{hdr.total_bytes} - offset)) {
    WriteReason(error_reason, "chunk data exceeds transfer bounds");
    return false;
  }

  if (chunk_count_ == 0 || active_config_id_ != hdr.config_id) {
    active_config_id_ = hdr.config_id;
    total_crc32_ = hdr.total_crc32;
    total_bytes_ = hdr.total_bytes;
    chunk_count_ = hdr.chunk_count;
    chunk_stride_ = stride;
    received_chunks_.reset();
    std::fill_n(assembled_buffer_.data(), total_bytes_, uint8_t{0});
    received_count_ = 0;
  } else if (hdr.total_bytes != total_bytes_ ||
             hdr.total_crc32 != total_crc32_ ||
             hdr.chunk_count != chunk_count_ || stride != chunk_stride_) {
    WriteReason(error_reason, "inconsistent chunk metadata");
    ResetAssembly();
    return false;
  }

  hdr_out = hdr;
  offset_out = offset;
  return true;
}

ConfigAssembler::Status ConfigAssembler::FinalizeIfComplete(
    std::span<char> error_reason) noexcept {
  if (received_count_ < chunk_count_) {
    return Status::kIncomplete;
  }

  const std::span<const uint8_t> assembled{assembled_buffer_.data(),
                                           total_bytes_};
  const uint32_t actual_crc = ComputeCrc32(assembled);
  if (actual_crc != total_crc32_) {
    if (!error_reason.empty()) {
      std::snprintf(error_reason.data(), error_reason.size(),
                    "assembled CRC mismatch (expected %u, got %u)",
                    total_crc32_, actual_crc);
    }
    ResetAssembly();
    return Status::kCrcMismatch;
  }

  Config parsed;
  if (!DeserializeConfig(assembled, parsed)) {
    WriteReason(error_reason, "failed to deserialize config bytes");
    ResetAssembly();
    return Status::kMalformedConfig;
  }

  const uint64_t actual_id = TryConfigurationId(parsed);
  if (actual_id == 0 || actual_id != active_config_id_) {
    WriteReason(error_reason, actual_id == 0 ? "config failed validation"
                                             : "config id mismatch");
    ResetAssembly();
    return Status::kMalformedConfig;
  }

  if (!CheckCeilingsInto(parsed, error_reason)) {
    ResetAssembly();
    return Status::kCeilingExceeded;
  }

  config_ = parsed;
  ResetAssembly();
  return Status::kComplete;
}

ConfigAssembler::Status ConfigAssembler::AddChunk(
    std::span<const uint8_t> payload, std::string& error_reason) noexcept try {
  std::array<char, 160> buf{};
  const Status status = AddChunk(payload, std::span<char>{buf});
  if (buf[0] != '\0') error_reason = buf.data();
  return status;
} catch (...) {
  // Allocation failures in error reporting must not escape the gateway's
  // safety loop.
  Reset();
  error_reason.clear();
  return Status::kInvalidChunk;
}

void ConfigAssembler::Reset() noexcept {
  ResetAssembly();
  last_config_id_ = 0;
}

void ConfigAssembler::ResetAssembly() noexcept {
  active_config_id_ = 0;
  total_crc32_ = 0;
  total_bytes_ = 0;
  chunk_count_ = 0;
  received_count_ = 0;
  chunk_stride_ = 0;
  received_chunks_.reset();
}

std::vector<uint8_t> PersistedConfig(const Config& config) {
  const auto body = SerializeConfig(config);
  std::vector<uint8_t> bytes;
  bytes.reserve(kPersistedConfigHeaderBytes + body.size() + 4);
  bytes.assign(kPersistedConfigMagic.begin(), kPersistedConfigMagic.end());
  detail::ByteWriter writer{bytes};
  writer.Int(protocol::kProtocolVersion, 2);
  bytes.insert(bytes.end(), body.begin(), body.end());
  writer.Int(ComputeCrc32(bytes), 4);
  return bytes;
}

bool LoadPersistedConfig(std::span<const uint8_t> bytes, Config& config) {
  if (bytes.size() < kPersistedConfigHeaderBytes + 4 ||
      bytes.size() > kMaxPersistedConfigSize) {
    return false;
  }
  if (!std::equal(kPersistedConfigMagic.begin(), kPersistedConfigMagic.end(),
                  bytes.begin())) {
    return false;
  }
  detail::ByteReader version{{bytes.subspan(kPersistedConfigMagic.size(), 2)}};
  if (version.Int(2) != protocol::kProtocolVersion) return false;
  const auto covered = bytes.first(bytes.size() - 4);
  detail::ByteReader trailer{{bytes.last(4)}};
  if (ComputeCrc32(covered) != trailer.Int(4)) return false;
  Config parsed;
  if (!DeserializeConfig(covered.subspan(kPersistedConfigHeaderBytes),
                         parsed) ||
      !CheckCeilingsInto(parsed, {}) || !IsValid(parsed)) {
    return false;
  }
  config = std::move(parsed);
  return true;
}

}  // namespace talos::hardware
