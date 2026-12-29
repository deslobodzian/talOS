#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "talOS/events/log/format.h"

namespace talos::event::log {

// View of one record to encode or produced by decoding a v9 block.
struct PackedRecordRef {
  RecordHeader header{};
  // Trimmed stored payload bytes (length == header.stored_bytes).
  std::span<const std::byte> stored;
};

// Reusable v9 block encoder (owned by LogWriter's background writer thread).
//
// Two-stage compression pipeline:
//   1. Domain preconditioning: splits RecordHeaders into homogeneous columns
//      with delta + zigzag-varint encoding (dropping magic and per-record
//      CRC-32, which BlockHeader::magic and BlockHeader::crc32 replace) and
//      XORs each payload against the previous payload of the same
//      (kind, source_id) stream within the block.
//   2. Raw RFC 1951 deflate via miniz, automatically falling back to
//      kColumnarXorRaw or kRaw if deflate or preconditioning would not shrink
//      the block.
//
// Scratch buffers and the miniz compressor state are reused across calls so
// steady-state 10 ms flushes perform zero heap allocations.
class BlockEncoder {
 public:
  // Deflate effort level (1..10). Level 3 uses 6 hash probes: fast on ARM64
  // and nearly indistinguishable in ratio from level 6 on preconditioned data.
  static constexpr int kDefaultDeflateLevel = 3;

  explicit BlockEncoder(int deflate_level = kDefaultDeflateLevel);
  ~BlockEncoder();
  BlockEncoder(BlockEncoder&&) noexcept;
  BlockEncoder& operator=(BlockEncoder&&) noexcept;
  BlockEncoder(const BlockEncoder&) = delete;
  BlockEncoder& operator=(const BlockEncoder&) = delete;

  // Encodes a contiguous sequence of prepared/sealed packed records
  // (`[RecordHeader][stored_bytes]...`, at least 1 record and at most
  // kMaxBlockRecords) into a complete on-disk block ([BlockHeader][body]).
  // Appends the encoded block to `out` (after clearing `out`).
  // Returns false only if `packed_records` is malformed or empty.
  bool EncodePacked(std::span<const std::byte> packed_records,
                    std::vector<std::byte>& out);

  // Encodes explicit record views (at least 1, at most kMaxBlockRecords) into
  // a complete on-disk block ([BlockHeader][body]), replacing `out`.
  bool Encode(std::span<const PackedRecordRef> records,
              std::vector<std::byte>& out);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Decoded records produced by BlockDecoder::Decode.
struct DecodedBlock {
  std::vector<RecordHeader> headers;
  // Concatenated reconstructed stored payload bytes for all records in order.
  std::vector<std::byte> stored_bytes;
  // Start offset into `stored_bytes` for each record (size == headers.size()).
  std::vector<std::size_t> stored_offsets;

  void clear() noexcept {
    headers.clear();
    stored_bytes.clear();
    stored_offsets.clear();
  }

  std::span<const std::byte> stored_of(std::size_t index) const noexcept {
    return std::span<const std::byte>{stored_bytes}.subspan(
        stored_offsets[index], headers[index].stored_bytes);
  }
};

// Reusable v9 block decoder (owned by WindowedLogReader).
//
// Validates BlockHeader bounds, inflates raw RFC 1951 deflate (when
// kColumnarXorDeflate), reverses the columnar delta headers and per-source
// XOR payload deltas, verifies every record's payload_bytes against
// `max_payload_for(header)`, and recomputes header.magic + header.crc32 so
// decoded RecordHeaders are bit-identical to v8.
class BlockDecoder {
 public:
  BlockDecoder();
  ~BlockDecoder();
  BlockDecoder(BlockDecoder&&) noexcept;
  BlockDecoder& operator=(BlockDecoder&&) noexcept;
  BlockDecoder(const BlockDecoder&) = delete;
  BlockDecoder& operator=(const BlockDecoder&) = delete;

  // Decodes `body` (length == header.compressed_bytes, CRC already verified by
  // caller or verified here if desired) into `out`.
  // `max_payload_bytes` returns the maximum allowed payload_bytes for a
  // decoded record header (from PayloadBounds). Returns false on any format
  // error, decompression error, truncation, trailing bytes, or bound violation.
  template <typename BoundsFn>
  bool Decode(const BlockHeader& header, std::span<const std::byte> body,
              const BoundsFn& max_payload_bytes, DecodedBlock& out) {
    const auto wrapper =
        [&max_payload_bytes](const RecordHeader& rec) -> std::uint64_t {
      return max_payload_bytes(rec);
    };
    return DecodeImpl(header, body, &CallBounds<decltype(wrapper)>, &wrapper,
                      out);
  }

 private:
  using BoundsCallback = std::uint64_t (*)(const void*, const RecordHeader&);

  template <typename Fn>
  static std::uint64_t CallBounds(const void* fn, const RecordHeader& header) {
    return (*static_cast<const Fn*>(fn))(header);
  }

  bool DecodeImpl(const BlockHeader& header, std::span<const std::byte> body,
                  BoundsCallback max_payload_fn, const void* max_payload_ctx,
                  DecodedBlock& out);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Splits a packed record buffer into record boundary byte offsets (end offsets
// or start offsets). Helper used by LogWriter when splitting large chunks or
// fitting a non-rotating byte cap.
bool ScanPackedRecords(std::span<const std::byte> packed,
                       std::vector<PackedRecordRef>& out);

}  // namespace talos::event::log
