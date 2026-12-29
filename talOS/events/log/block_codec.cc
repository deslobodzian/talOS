#include "talOS/events/log/block_codec.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#define MINIZ_NO_ZLIB_COMPATIBLE_NAMES
#include "miniz.h"
#include "talOS/events/log/format.h"

namespace talos::event::log {
namespace {

// Raw RFC 1951 deflate (negative window bits omit the 2-byte zlib header and
// 4-byte Adler-32 trailer because BlockHeader::crc32 already covers the block).
constexpr int kRawDeflateWindowBits = -15;
constexpr int kMinDeflateLevel = 1;
constexpr int kMaxDeflateLevel = 10;
constexpr std::size_t kMaxVarintBytes = 10;
constexpr std::uint8_t kVarintPayloadMask = 0x7FU;
constexpr std::uint8_t kVarintContinueBit = 0x80U;
constexpr unsigned kVarintShiftStep = 7U;
constexpr std::uint8_t kVarintTenthByteMax = 0x01U;
constexpr unsigned kStreamKindShift = 16U;
constexpr unsigned kSignBitShift = 63U;
constexpr std::uint32_t kKnuthHashMultiplier = 2654435761U;
constexpr std::size_t kEstimatedHeaderBytesPerRecord = 16;

// 2-bit publish_time_ns encoding mode per record (4 records per byte).
constexpr std::uint8_t kPubModeZero = 0U;
constexpr std::uint8_t kPubModeNow = 1U;
constexpr std::uint8_t kPubModeEvent = 2U;
constexpr std::uint8_t kPubModeDeltaFromNow = 3U;
constexpr std::uint8_t kPubModeMask = 0x03U;
constexpr std::size_t kPubModesPerByte = 4U;
constexpr std::size_t kPubModeIndexMask = kPubModesPerByte - 1U;
constexpr unsigned kPubModeByteShift = 2U;
constexpr unsigned kPubModeBitWidth = 2U;

constexpr std::uint32_t StreamKey(std::uint16_t kind,
                                  std::uint16_t source_id) noexcept {
  return (static_cast<std::uint32_t>(kind) << kStreamKindShift) |
         static_cast<std::uint32_t>(source_id);
}

// Unsigned zigzag bijection between int64_t and uint64_t (no signed overflow).
constexpr std::uint64_t ZigZagEncode(std::int64_t value) noexcept {
  const auto u = static_cast<std::uint64_t>(value);
  return (u << 1U) ^ (std::uint64_t{0} - (u >> kSignBitShift));
}

constexpr std::int64_t ZigZagDecode(std::uint64_t value) noexcept {
  return static_cast<std::int64_t>((value >> 1U) ^
                                   (std::uint64_t{0} - (value & 1U)));
}

void WriteUVarint(std::vector<std::byte>& out, std::uint64_t value) {
  while (value >= kVarintContinueBit) {
    out.push_back(static_cast<std::byte>((value & kVarintPayloadMask) |
                                         kVarintContinueBit));
    value >>= kVarintShiftStep;
  }
  out.push_back(static_cast<std::byte>(value));
}

void WriteSVarint(std::vector<std::byte>& out, std::int64_t value) {
  WriteUVarint(out, ZigZagEncode(value));
}

bool ReadUVarint(std::span<const std::byte> in, std::size_t& pos,
                 std::uint64_t& value) noexcept {
  value = 0;
  unsigned shift = 0;
  for (std::size_t i = 0; i < kMaxVarintBytes; ++i) {
    if (pos >= in.size()) return false;
    const auto byte = static_cast<std::uint8_t>(in[pos++]);
    if (i == kMaxVarintBytes - 1 && byte > kVarintTenthByteMax) return false;
    value |= static_cast<std::uint64_t>(byte & kVarintPayloadMask) << shift;
    if ((byte & kVarintContinueBit) == 0) return true;
    shift += kVarintShiftStep;
  }
  return false;
}

bool ReadSVarint(std::span<const std::byte> in, std::size_t& pos,
                 std::int64_t& value) noexcept {
  std::uint64_t raw = 0;
  if (!ReadUVarint(in, pos, raw)) return false;
  value = ZigZagDecode(raw);
  return true;
}

// Generation-stamped open-addressed table mapping StreamKey -> T.
// Clearing increments `generation_` in O(1) without touching or reallocating
// table memory, keeping steady-state per-block encode/decode allocation-free.
template <typename T>
class StreamTable {
 public:
  static constexpr std::size_t kInitialCapacity = 64;

  StreamTable() : slots_(kInitialCapacity) {}

  void Clear() noexcept {
    if (++generation_ == 0) {
      for (Slot& slot : slots_) slot.generation = 0;
      generation_ = 1;
    }
    size_ = 0;
  }

  T& GetOrInsert(std::uint32_t key) {
    if ((size_ + 1) * 2 > slots_.size()) {
      Grow();
    }
    const std::size_t mask = slots_.size() - 1;
    std::size_t idx = Hash(key) & mask;
    while (slots_[idx].generation == generation_) {
      if (slots_[idx].key == key) return slots_[idx].value;
      idx = (idx + 1) & mask;
    }
    slots_[idx].generation = generation_;
    slots_[idx].key = key;
    slots_[idx].value = T{};
    ++size_;
    return slots_[idx].value;
  }

 private:
  struct Slot {
    std::uint64_t generation{0};
    std::uint32_t key{0};
    T value{};
  };

  static constexpr std::size_t Hash(std::uint32_t key) noexcept {
    // Knuth multiplicative hash for 32-bit keys (intentional 32-bit wrap).
    const std::uint32_t mixed = key * kKnuthHashMultiplier;
    return static_cast<std::size_t>(mixed);
  }

  void Grow() {
    std::vector<Slot> next(slots_.size() * 2);
    const std::size_t mask = next.size() - 1;
    for (const Slot& slot : slots_) {
      if (slot.generation != generation_) continue;
      std::size_t idx = Hash(slot.key) & mask;
      while (next[idx].generation == generation_) {
        idx = (idx + 1) & mask;
      }
      next[idx] = slot;
    }
    slots_ = std::move(next);
  }

  std::vector<Slot> slots_;
  std::uint64_t generation_{1};
  std::size_t size_{0};
};

// Word-wide XOR: out[j] = src[j] ^ (j < prev.size() ? prev[j] : 0).
void XorDeltaCopy(std::byte* out, std::span<const std::byte> src,
                  std::span<const std::byte> prev) noexcept {
  const std::size_t common = std::min(src.size(), prev.size());
  std::size_t i = 0;
  for (; i + sizeof(std::uint64_t) <= common; i += sizeof(std::uint64_t)) {
    std::uint64_t a = 0;
    std::uint64_t b = 0;
    std::memcpy(&a, src.data() + i, sizeof(a));
    std::memcpy(&b, prev.data() + i, sizeof(b));
    const std::uint64_t x = a ^ b;
    std::memcpy(out + i, &x, sizeof(x));
  }
  for (; i < common; ++i) {
    out[i] = src[i] ^ prev[i];
  }
  if (src.size() > common) {
    std::memcpy(out + common, src.data() + common, src.size() - common);
  }
}

struct TdeflDeleter {
  void operator()(tdefl_compressor* comp) const noexcept {
    if (comp != nullptr) tdefl_compressor_free(comp);
  }
};

struct TinflDeleter {
  void operator()(tinfl_decompressor* decomp) const noexcept {
    if (decomp != nullptr) tinfl_decompressor_free(decomp);
  }
};

void WriteBlockHeader(std::vector<std::byte>& out, BlockCodec codec,
                      std::uint32_t record_count,
                      std::uint32_t uncompressed_bytes,
                      std::span<const std::byte> body,
                      std::int64_t first_now_ns) {
  BlockHeader header{};
  header.magic = BLOCK_MAGIC;
  header.codec = static_cast<std::uint8_t>(codec);
  header.flags = 0;
  header.reserved = 0;
  header.record_count = record_count;
  header.uncompressed_bytes = uncompressed_bytes;
  header.compressed_bytes = static_cast<std::uint32_t>(body.size());
  header.first_now_ns = first_now_ns;
  header.crc32 = BlockCrc32(header, body);

  out.resize(sizeof(header) + body.size());
  std::memcpy(out.data(), &header, sizeof(header));
  if (!body.empty()) {
    std::memcpy(out.data() + sizeof(header), body.data(), body.size());
  }
}

}  // namespace

bool ScanPackedRecords(std::span<const std::byte> packed,
                       std::vector<PackedRecordRef>& out) {
  out.clear();
  std::size_t offset = 0;
  while (offset < packed.size()) {
    if (packed.size() - offset < sizeof(RecordHeader)) return false;
    PackedRecordRef ref{};
    std::memcpy(&ref.header, packed.data() + offset, sizeof(RecordHeader));
    if (ref.header.magic != RECORD_MAGIC ||
        ref.header.stored_bytes > ref.header.payload_bytes) {
      return false;
    }
    const std::size_t body_offset = offset + sizeof(RecordHeader);
    if (packed.size() - body_offset < ref.header.stored_bytes) return false;
    ref.stored = packed.subspan(body_offset, ref.header.stored_bytes);
    out.push_back(ref);
    offset = body_offset + ref.header.stored_bytes;
  }
  return !out.empty();
}

struct BlockEncoder::Impl {
  explicit Impl(int level)
      : deflate_flags{tdefl_create_comp_flags_from_zip_params(
            std::clamp(level, kMinDeflateLevel, kMaxDeflateLevel),
            kRawDeflateWindowBits, MZ_DEFAULT_STRATEGY)},
        compressor{tdefl_compressor_alloc()} {}

  mz_uint deflate_flags;
  std::unique_ptr<tdefl_compressor, TdeflDeleter> compressor;
  std::vector<PackedRecordRef> parsed;
  std::vector<std::byte> precond;
  std::vector<std::byte> deflated;
  std::vector<std::byte> raw;
  StreamTable<std::uint64_t> last_seq;
  StreamTable<std::int64_t> last_payload_bytes;
  StreamTable<std::int64_t> last_stored_bytes;
  StreamTable<std::span<const std::byte>> last_payload;
};

BlockEncoder::BlockEncoder(int deflate_level)
    : impl_{std::make_unique<Impl>(deflate_level)} {}

BlockEncoder::~BlockEncoder() = default;
BlockEncoder::BlockEncoder(BlockEncoder&&) noexcept = default;
BlockEncoder& BlockEncoder::operator=(BlockEncoder&&) noexcept = default;

bool BlockEncoder::EncodePacked(std::span<const std::byte> packed_records,
                                std::vector<std::byte>& out) {
  if (!ScanPackedRecords(packed_records, impl_->parsed)) return false;
  return Encode(impl_->parsed, out);
}

bool BlockEncoder::Encode(std::span<const PackedRecordRef> records,
                          std::vector<std::byte>& out) {
  if (records.empty() || records.size() > kMaxBlockRecords) return false;
  Impl& state = *impl_;

  std::uint64_t raw_bytes = 0;
  std::uint64_t total_stored_bytes = 0;
  for (const PackedRecordRef& ref : records) {
    if (ref.stored.size() != ref.header.stored_bytes ||
        ref.header.stored_bytes > ref.header.payload_bytes) {
      return false;
    }
    raw_bytes += sizeof(RecordHeader) + ref.header.stored_bytes;
    total_stored_bytes += ref.header.stored_bytes;
  }
  if (raw_bytes > kMaxBlockUncompressedBytes) return false;

  // Stage 1: Domain preconditioning (columnar delta-varint headers +
  // per-stream XOR payload deltas).
  std::vector<std::byte>& precond = state.precond;
  precond.clear();
  const std::size_t n = records.size();
  // Conservative reserve avoids mid-block reallocations on steady streams.
  precond.reserve(n * kEstimatedHeaderBytesPerRecord +
                  static_cast<std::size_t>(total_stored_bytes));

  // Column 1: kind
  for (const PackedRecordRef& ref : records) {
    WriteUVarint(precond, ref.header.kind);
  }
  // Column 2: source_id
  for (const PackedRecordRef& ref : records) {
    WriteUVarint(precond, ref.header.source_id);
  }
  // Column 3: dispatch_index (1st-order delta)
  std::uint64_t prev_dispatch = 0;
  for (const PackedRecordRef& ref : records) {
    const auto delta =
        static_cast<std::int64_t>(ref.header.dispatch_index - prev_dispatch);
    WriteSVarint(precond, delta);
    prev_dispatch = ref.header.dispatch_index;
  }
  // Column 4: event_time_ns (1st-order delta)
  std::uint64_t prev_event = 0;
  for (const PackedRecordRef& ref : records) {
    const auto curr = static_cast<std::uint64_t>(ref.header.event_time_ns);
    WriteSVarint(precond, static_cast<std::int64_t>(curr - prev_event));
    prev_event = curr;
  }
  // Column 5: now_ns relative to event_time_ns (1st-order delta of offset)
  std::uint64_t prev_now_rel = 0;
  for (const PackedRecordRef& ref : records) {
    const std::uint64_t rel =
        static_cast<std::uint64_t>(ref.header.now_ns) -
        static_cast<std::uint64_t>(ref.header.event_time_ns);
    WriteSVarint(precond, static_cast<std::int64_t>(rel - prev_now_rel));
    prev_now_rel = rel;
  }
  // Column 6: publish_time_ns (2-bit mode per record + explicit residuals)
  const std::size_t pub_mode_bytes = (n + kPubModeIndexMask) / kPubModesPerByte;
  const std::size_t pub_mode_start = precond.size();
  precond.resize(pub_mode_start + pub_mode_bytes, std::byte{0});
  for (std::size_t i = 0; i < n; ++i) {
    const RecordHeader& h = records[i].header;
    std::uint8_t mode = kPubModeDeltaFromNow;
    if (h.publish_time_ns == 0) {
      mode = kPubModeZero;
    } else if (h.publish_time_ns == h.now_ns) {
      mode = kPubModeNow;
    } else if (h.publish_time_ns == h.event_time_ns) {
      mode = kPubModeEvent;
    }
    const auto shifted = static_cast<std::uint8_t>(
        mode << ((i & kPubModeIndexMask) * kPubModeBitWidth));
    precond[pub_mode_start + (i >> kPubModeByteShift)] |=
        static_cast<std::byte>(shifted);
  }
  for (std::size_t i = 0; i < n; ++i) {
    const RecordHeader& h = records[i].header;
    if (h.publish_time_ns == 0 || h.publish_time_ns == h.now_ns ||
        h.publish_time_ns == h.event_time_ns) {
      continue;
    }
    const std::uint64_t delta = static_cast<std::uint64_t>(h.publish_time_ns) -
                                static_cast<std::uint64_t>(h.now_ns);
    WriteSVarint(precond, static_cast<std::int64_t>(delta));
  }
  // Column 7: sequence (per-(kind, source_id) delta)
  state.last_seq.Clear();
  for (const PackedRecordRef& ref : records) {
    std::uint64_t& prev = state.last_seq.GetOrInsert(
        StreamKey(ref.header.kind, ref.header.source_id));
    WriteSVarint(precond,
                 static_cast<std::int64_t>(ref.header.sequence - prev));
    prev = ref.header.sequence;
  }
  // Column 8: aux
  for (const PackedRecordRef& ref : records) {
    WriteUVarint(precond, ref.header.aux);
  }
  // Column 9: payload_bytes (per-(kind, source_id) delta)
  state.last_payload_bytes.Clear();
  for (const PackedRecordRef& ref : records) {
    std::int64_t& prev = state.last_payload_bytes.GetOrInsert(
        StreamKey(ref.header.kind, ref.header.source_id));
    const auto curr = static_cast<std::int64_t>(ref.header.payload_bytes);
    WriteSVarint(precond, curr - prev);
    prev = curr;
  }
  // Column 10: stored_bytes (per-(kind, source_id) delta)
  state.last_stored_bytes.Clear();
  for (const PackedRecordRef& ref : records) {
    std::int64_t& prev = state.last_stored_bytes.GetOrInsert(
        StreamKey(ref.header.kind, ref.header.source_id));
    const auto curr = static_cast<std::int64_t>(ref.header.stored_bytes);
    WriteSVarint(precond, curr - prev);
    prev = curr;
  }
  // Section 2: Per-(kind, source_id) XOR-delta payloads.
  const std::size_t payload_start = precond.size();
  precond.resize(payload_start + static_cast<std::size_t>(total_stored_bytes));
  state.last_payload.Clear();
  std::size_t payload_cursor = payload_start;
  for (const PackedRecordRef& ref : records) {
    if (ref.stored.empty()) continue;
    std::span<const std::byte>& prev = state.last_payload.GetOrInsert(
        StreamKey(ref.header.kind, ref.header.source_id));
    XorDeltaCopy(precond.data() + payload_cursor, ref.stored, prev);
    prev = ref.stored;
    payload_cursor += ref.stored.size();
  }

  const bool precond_within_cap = precond.size() <= kMaxBlockUncompressedBytes;

  // Stage 2: Raw RFC 1951 deflate into a bounded output buffer of size
  // min(precond.size(), raw_bytes) - 1 so deflate stops early and falls back
  // whenever it would not strictly improve on the smaller uncompressed option.
  bool deflate_ok = false;
  std::size_t deflated_size = 0;
  const std::size_t best_uncompressed =
      precond_within_cap
          ? std::min<std::size_t>(precond.size(),
                                  static_cast<std::size_t>(raw_bytes))
          : static_cast<std::size_t>(raw_bytes);
  if (precond_within_cap && state.compressor != nullptr &&
      best_uncompressed > 1) {
    const std::size_t max_deflated = best_uncompressed - 1;
    state.deflated.resize(max_deflated);
    if (tdefl_init(state.compressor.get(), nullptr, nullptr,
                   static_cast<int>(state.deflate_flags)) ==
        TDEFL_STATUS_OKAY) {
      std::size_t in_pos = 0;
      std::size_t out_pos = 0;
      tdefl_status status = TDEFL_STATUS_OKAY;
      while (status == TDEFL_STATUS_OKAY) {
        std::size_t in_step = precond.size() - in_pos;
        std::size_t out_step = max_deflated - out_pos;
        if (out_step == 0) break;
        status = tdefl_compress(state.compressor.get(), precond.data() + in_pos,
                                &in_step, state.deflated.data() + out_pos,
                                &out_step, TDEFL_FINISH);
        in_pos += in_step;
        out_pos += out_step;
        if (in_step == 0 && out_step == 0) break;
      }
      if (status == TDEFL_STATUS_DONE && in_pos == precond.size() &&
          out_pos > 0 && out_pos < best_uncompressed) {
        deflate_ok = true;
        deflated_size = out_pos;
      }
    }
  }

  const auto record_count = static_cast<std::uint32_t>(n);
  const std::int64_t first_now_ns = records.front().header.now_ns;

  if (deflate_ok) {
    WriteBlockHeader(
        out, BlockCodec::kColumnarXorDeflate, record_count,
        static_cast<std::uint32_t>(precond.size()),
        std::span<const std::byte>{state.deflated}.first(deflated_size),
        first_now_ns);
    return true;
  }

  if (precond_within_cap && precond.size() < raw_bytes) {
    WriteBlockHeader(out, BlockCodec::kColumnarXorRaw, record_count,
                     static_cast<std::uint32_t>(precond.size()), precond,
                     first_now_ns);
    return true;
  }

  // Fallback: kRaw preserves worst-case size <= sizeof(BlockHeader) +
  // raw_bytes.
  state.raw.resize(static_cast<std::size_t>(raw_bytes));
  std::size_t cursor = 0;
  for (const PackedRecordRef& ref : records) {
    RecordHeader h = ref.header;
    h.magic = RECORD_MAGIC;
    h.crc32 = 0;
    h.crc32 = RecordCrc32(h, ref.stored);
    std::memcpy(state.raw.data() + cursor, &h, sizeof(h));
    cursor += sizeof(h);
    if (!ref.stored.empty()) {
      std::memcpy(state.raw.data() + cursor, ref.stored.data(),
                  ref.stored.size());
      cursor += ref.stored.size();
    }
  }
  WriteBlockHeader(out, BlockCodec::kRaw, record_count,
                   static_cast<std::uint32_t>(raw_bytes), state.raw,
                   first_now_ns);
  return true;
}

struct BlockDecoder::Impl {
  Impl() : decompressor{tinfl_decompressor_alloc()} {}

  std::unique_ptr<tinfl_decompressor, TinflDeleter> decompressor;
  std::vector<std::byte> inflated;
  StreamTable<std::uint64_t> last_seq;
  StreamTable<std::int64_t> last_payload_bytes;
  StreamTable<std::int64_t> last_stored_bytes;
  // Stores index of the previous record in `out` for each (kind, source_id).
  StreamTable<std::size_t> last_record_index;
  StreamTable<bool> has_prev_payload;
};

BlockDecoder::BlockDecoder() : impl_{std::make_unique<Impl>()} {}
BlockDecoder::~BlockDecoder() = default;
BlockDecoder::BlockDecoder(BlockDecoder&&) noexcept = default;
BlockDecoder& BlockDecoder::operator=(BlockDecoder&&) noexcept = default;

bool BlockDecoder::DecodeImpl(const BlockHeader& header,
                              std::span<const std::byte> body,
                              BoundsCallback max_payload_fn,
                              const void* max_payload_ctx, DecodedBlock& out) {
  out.clear();
  if (header.magic != BLOCK_MAGIC || header.flags != 0 ||
      header.reserved != 0 || header.record_count == 0 ||
      header.record_count > kMaxBlockRecords ||
      header.uncompressed_bytes == 0 ||
      header.uncompressed_bytes > kMaxBlockUncompressedBytes ||
      body.size() != header.compressed_bytes) {
    return false;
  }

  Impl& state = *impl_;
  const auto codec = static_cast<BlockCodec>(header.codec);

  if (codec == BlockCodec::kRaw) {
    if (header.compressed_bytes != header.uncompressed_bytes) return false;
    const std::size_t n = header.record_count;
    out.headers.reserve(n);
    out.stored_offsets.reserve(n);
    out.stored_bytes.reserve(body.size());
    std::size_t pos = 0;
    for (std::size_t i = 0; i < n; ++i) {
      if (body.size() - pos < sizeof(RecordHeader)) return false;
      RecordHeader rh{};
      std::memcpy(&rh, body.data() + pos, sizeof(rh));
      pos += sizeof(rh);
      if (rh.magic != RECORD_MAGIC || rh.stored_bytes > rh.payload_bytes ||
          rh.payload_bytes > max_payload_fn(max_payload_ctx, rh) ||
          body.size() - pos < rh.stored_bytes) {
        return false;
      }
      const std::span<const std::byte> stored =
          body.subspan(pos, rh.stored_bytes);
      RecordHeader check = rh;
      check.crc32 = 0;
      if (RecordCrc32(check, stored) != rh.crc32) return false;
      out.headers.push_back(rh);
      out.stored_offsets.push_back(out.stored_bytes.size());
      out.stored_bytes.insert(out.stored_bytes.end(), stored.begin(),
                              stored.end());
      pos += rh.stored_bytes;
    }
    if (pos != body.size()) return false;
    return out.headers.front().now_ns == header.first_now_ns;
  }

  std::span<const std::byte> precond;
  if (codec == BlockCodec::kColumnarXorRaw) {
    if (header.compressed_bytes != header.uncompressed_bytes) return false;
    precond = body;
  } else if (codec == BlockCodec::kColumnarXorDeflate) {
    if (state.decompressor == nullptr) return false;
    tinfl_init(state.decompressor.get());
    state.inflated.resize(header.uncompressed_bytes);
    std::size_t in_bytes = body.size();
    std::size_t out_bytes = state.inflated.size();
    const tinfl_status status = tinfl_decompress(
        state.decompressor.get(),
        reinterpret_cast<const mz_uint8*>(body.data()), &in_bytes,
        reinterpret_cast<mz_uint8*>(state.inflated.data()),
        reinterpret_cast<mz_uint8*>(state.inflated.data()), &out_bytes,
        TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    if (status != TINFL_STATUS_DONE || in_bytes != body.size() ||
        out_bytes != header.uncompressed_bytes) {
      return false;
    }
    precond = state.inflated;
  } else {
    return false;
  }

  const std::size_t n = header.record_count;
  out.headers.assign(n, RecordHeader{});
  out.stored_offsets.assign(n, 0);
  std::size_t pos = 0;

  // Column 1: kind
  for (std::size_t i = 0; i < n; ++i) {
    std::uint64_t v = 0;
    if (!ReadUVarint(precond, pos, v) ||
        v > std::numeric_limits<std::uint16_t>::max()) {
      return false;
    }
    out.headers[i].magic = RECORD_MAGIC;
    out.headers[i].kind = static_cast<std::uint16_t>(v);
  }
  // Column 2: source_id
  for (std::size_t i = 0; i < n; ++i) {
    std::uint64_t v = 0;
    if (!ReadUVarint(precond, pos, v) ||
        v > std::numeric_limits<std::uint16_t>::max()) {
      return false;
    }
    out.headers[i].source_id = static_cast<std::uint16_t>(v);
  }
  // Column 3: dispatch_index
  std::uint64_t prev_dispatch = 0;
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    prev_dispatch += static_cast<std::uint64_t>(delta);
    out.headers[i].dispatch_index = prev_dispatch;
  }
  // Column 4: event_time_ns
  std::uint64_t prev_event = 0;
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    prev_event += static_cast<std::uint64_t>(delta);
    out.headers[i].event_time_ns = static_cast<std::int64_t>(prev_event);
  }
  // Column 5: now_ns relative to event_time_ns
  std::uint64_t prev_now_rel = 0;
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    prev_now_rel += static_cast<std::uint64_t>(delta);
    const std::uint64_t now_u =
        static_cast<std::uint64_t>(out.headers[i].event_time_ns) + prev_now_rel;
    out.headers[i].now_ns = static_cast<std::int64_t>(now_u);
  }
  if (out.headers.front().now_ns != header.first_now_ns) return false;

  // Column 6: publish_time_ns
  const std::size_t pub_mode_bytes = (n + kPubModeIndexMask) / kPubModesPerByte;
  if (precond.size() - pos < pub_mode_bytes) return false;
  const std::size_t pub_mode_start = pos;
  pos += pub_mode_bytes;
  for (std::size_t i = 0; i < n; ++i) {
    const auto packed_byte = static_cast<std::uint8_t>(
        precond[pub_mode_start + (i >> kPubModeByteShift)]);
    const auto mode = static_cast<std::uint8_t>(
        (packed_byte >> ((i & kPubModeIndexMask) * kPubModeBitWidth)) &
        kPubModeMask);
    RecordHeader& h = out.headers[i];
    if (mode == kPubModeZero) {
      h.publish_time_ns = 0;
    } else if (mode == kPubModeNow) {
      h.publish_time_ns = h.now_ns;
    } else if (mode == kPubModeEvent) {
      h.publish_time_ns = h.event_time_ns;
    } else {
      std::int64_t delta = 0;
      if (!ReadSVarint(precond, pos, delta)) return false;
      h.publish_time_ns =
          static_cast<std::int64_t>(static_cast<std::uint64_t>(h.now_ns) +
                                    static_cast<std::uint64_t>(delta));
    }
  }
  // Column 7: sequence
  state.last_seq.Clear();
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    std::uint64_t& prev = state.last_seq.GetOrInsert(
        StreamKey(out.headers[i].kind, out.headers[i].source_id));
    prev += static_cast<std::uint64_t>(delta);
    out.headers[i].sequence = prev;
  }
  // Column 8: aux
  for (std::size_t i = 0; i < n; ++i) {
    std::uint64_t v = 0;
    if (!ReadUVarint(precond, pos, v) ||
        v > std::numeric_limits<std::uint32_t>::max()) {
      return false;
    }
    out.headers[i].aux = static_cast<std::uint32_t>(v);
  }
  // Column 9: payload_bytes
  state.last_payload_bytes.Clear();
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    std::int64_t& prev = state.last_payload_bytes.GetOrInsert(
        StreamKey(out.headers[i].kind, out.headers[i].source_id));
    const std::int64_t curr = static_cast<std::int64_t>(
        static_cast<std::uint64_t>(prev) + static_cast<std::uint64_t>(delta));
    if (curr < 0 || curr > std::numeric_limits<std::uint32_t>::max()) {
      return false;
    }
    prev = curr;
    out.headers[i].payload_bytes = static_cast<std::uint32_t>(curr);
  }
  // Column 10: stored_bytes + bounds check
  state.last_stored_bytes.Clear();
  std::uint64_t total_stored = 0;
  for (std::size_t i = 0; i < n; ++i) {
    std::int64_t delta = 0;
    if (!ReadSVarint(precond, pos, delta)) return false;
    std::int64_t& prev = state.last_stored_bytes.GetOrInsert(
        StreamKey(out.headers[i].kind, out.headers[i].source_id));
    const std::int64_t curr = static_cast<std::int64_t>(
        static_cast<std::uint64_t>(prev) + static_cast<std::uint64_t>(delta));
    if (curr < 0 || curr > std::numeric_limits<std::uint32_t>::max()) {
      return false;
    }
    prev = curr;
    RecordHeader& h = out.headers[i];
    h.stored_bytes = static_cast<std::uint32_t>(curr);
    if (h.stored_bytes > h.payload_bytes ||
        h.payload_bytes > max_payload_fn(max_payload_ctx, h)) {
      return false;
    }
    out.stored_offsets[i] = static_cast<std::size_t>(total_stored);
    total_stored += h.stored_bytes;
  }

  // Exact byte-count check for Section 2 prevents both truncation and trailing
  // garbage inside the preconditioned stream.
  if (precond.size() - pos != total_stored) return false;

  // Section 2: Reverse per-(kind, source_id) XOR deltas and populate
  // RecordHeader::crc32 so headers match v8 bit-for-bit.
  out.stored_bytes.resize(static_cast<std::size_t>(total_stored));
  state.last_record_index.Clear();
  state.has_prev_payload.Clear();
  for (std::size_t i = 0; i < n; ++i) {
    RecordHeader& h = out.headers[i];
    const std::span<const std::byte> encoded =
        precond.subspan(pos, h.stored_bytes);
    pos += h.stored_bytes;
    std::byte* dst = out.stored_bytes.data() + out.stored_offsets[i];
    if (h.stored_bytes > 0) {
      const std::uint32_t key = StreamKey(h.kind, h.source_id);
      bool& seen = state.has_prev_payload.GetOrInsert(key);
      std::size_t& prev_idx = state.last_record_index.GetOrInsert(key);
      std::span<const std::byte> prev{};
      if (seen) {
        prev = std::span<const std::byte>{out.stored_bytes}.subspan(
            out.stored_offsets[prev_idx], out.headers[prev_idx].stored_bytes);
      }
      XorDeltaCopy(dst, encoded, prev);
      seen = true;
      prev_idx = i;
    }
    h.crc32 = 0;
    h.crc32 = RecordCrc32(h, std::span<const std::byte>{dst, h.stored_bytes});
  }
  return true;
}

}  // namespace talos::event::log
