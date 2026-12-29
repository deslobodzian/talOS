#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>

#include "talOS/events/manifest.h"

// On-disk layout of a talOS dispatch log.
//
//   [FileHeader][ManifestEntry * manifest_count][schema block][Record ...]
//
// The schema block carries each manifest entry's topic schema
// (talOS/schema/identity.h), in manifest order: its schema_name_bytes of
// name, then its schema_bfbs_bytes of reflection.Schema bytes (none for a
// timer, a byte topic or the hardware packet). So a log decodes to named
// fields without the build that wrote it, and replay compares schema
// identities, not just sizes.
//
// A Record is a RecordHeader followed by stored_bytes of message bytes.
// A payload is stored without its trailing zero bytes, which for fixed-size
// messages is mostly padding; readers zero-fill it back to payload_bytes, so
// what they hand out is byte-identical to what was recorded.
// Everything but the schema block is fixed-size and little-endian, so the
// records can be walked without a parser, and a truncated tail costs at most
// one record. A damaged record costs only itself: LogReader scans past it to
// the next RECORD_MAGIC whose header and checksum validate.
//
// A version-9 log stores records in self-contained compressed blocks
// ([BlockHeader][block body] ...) so every flush remains crash-safe,
// damaged disk blocks can be skipped by resynchronizing on BLOCK_MAGIC, and
// readers can seek directly to any block without scanning from the start.
// Version-7 and version-8 logs store raw [RecordHeader][stored_bytes] streams
// directly after the schema block; LogReader reads all versions from
// OLDEST_READABLE_VERSION to FORMAT_VERSION.
//
// A GAP record (EventKind::GAP) stands where the writer dropped records it
// could not take: a RecordHeader whose source_id is GAP_SOURCE_ID, whose
// dispatch_index is the first dropped record's, event_time_ns the earliest
// time a dropped record names and now_ns the time capture resumed, followed
// by a GapRecord.
//
// The format is versioned and never rewritten in place. Readers must reject a
// version they do not know rather than guessing: a build reads versions
// OLDEST_READABLE_VERSION to FORMAT_VERSION. A record kind an older reader
// would misread needs a new version.
namespace talos::event::log {

inline constexpr char FILE_MAGIC[8] = {'T', 'A', 'L', 'O', 'S', 'L', 'O', 'G'};
// 9: self-contained compressed record blocks (BlockHeader + columnar delta
//    headers + per-source payload XOR + raw RFC 1951 deflate).
// 8: GAP records (EventKind::GAP) mark records the writer dropped and capture
//    resumed after.
// 7: READ records note which watcher value a dispatch used.
// 6: RecordHeader::publish_time_ns preserves producer time separately from
//    receipt/dispatch time. Version 5 introduced message schemas.
inline constexpr std::uint32_t FORMAT_VERSION = 9;
inline constexpr std::uint32_t UNCOMPRESSED_FORMAT_VERSION = 8;
// A version-7 log is a version-8 log without a GAP record.
inline constexpr std::uint32_t OLDEST_READABLE_VERSION = 7;
inline constexpr std::uint16_t GAP_SOURCE_ID = 0xFFFF;
enum class GapCause : std::uint16_t { POOL_FULL = 1, RECORD_TOO_LARGE = 2 };
inline constexpr std::uint16_t GAP_SPLITS_DISPATCH = 1u << 0;
inline constexpr std::uint16_t GAP_CLOSED_AT_FLUSH = 1u << 1;

// Marks the start of every raw record (versions 7-8) so a damaged log can be
// resynchronised (LogReader); the record's checksum tells a real record from
// these bytes inside a payload.
inline constexpr std::uint32_t RECORD_MAGIC = 0x54524543;  // "TREC"

// Marks the start of every compressed block (version 9) so a damaged log can
// resynchronise to the next intact block.
inline constexpr std::uint32_t BLOCK_MAGIC = 0x54424C4B;  // "TBLK"

// Block encoding modes stored in BlockHeader::codec.
enum class BlockCodec : std::uint8_t {
  // Raw packed v8 records (RecordHeader + stored_bytes); fallback when
  // compression would not shrink a block, bounding worst-case size.
  kRaw = 0,
  // Columnar delta-varint headers + per-source XOR payload deltas without
  // deflate (used when a tiny flush does not benefit from deflate).
  kColumnarXorRaw = 1,
  // Columnar delta-varint headers + per-source XOR payload deltas compressed
  // with raw RFC 1951 deflate (miniz / Python zlib wbits=-15).
  kColumnarXorDeflate = 2,
};

// Version-9 Record::offset packs (block_file_offset << kBlockOffsetShift) |
// record_index_in_block so offsets stay strictly monotonic, non-zero, and
// support O(1) random-access seek() into files up to 256 TiB.
inline constexpr unsigned kBlockOffsetShift = 16U;
inline constexpr std::uint64_t kBlockRecordIndexMask =
    (std::uint64_t{1} << kBlockOffsetShift) - 1U;
inline constexpr std::uint32_t kMaxBlockRecords = 65535U;
// Bounds per-block memory allocation on crafted or damaged files (REQ-OPS-42).
inline constexpr std::uint32_t kMaxBlockUncompressedBytes = std::uint32_t{16}
                                                            << 20;
// Target raw input bytes per compressed block written by LogWriter so
// WindowedLogReader peak memory stays small and studio_review seeks stay fast.
inline constexpr std::size_t kDefaultBlockTargetBytes = std::size_t{64} << 10;

#pragma pack(push, 1)

struct FileHeader {
  char magic[8];
  std::uint32_t version;
  std::uint32_t header_bytes;  // sizeof(FileHeader), for forward compat
  std::uint64_t session_id;
  std::int64_t start_monotonic_ns;  // the loop's origin, recording timeline
  std::int64_t start_wall_ns;       // informational only, ignored by replay
  std::uint32_t manifest_count;
  std::uint32_t crc32;  // over the manifest block, then the schema block
  char process_name[64];
  std::uint64_t schema_bytes;  // size of the schema block
};

struct ManifestEntry {
  std::uint16_t id;
  std::uint16_t kind;  // SourceKind
  std::uint32_t message_bytes;
  std::uint32_t alignment;
  std::uint32_t armed;
  std::int64_t period_ns;
  std::int64_t offset_ns;
  char name[64];
  std::uint64_t schema_hash;
  std::uint32_t schema_name_bytes;
  std::uint32_t schema_bfbs_bytes;
};

struct RecordHeader {
  std::uint32_t magic;  // RECORD_MAGIC
  std::uint16_t kind;   // EventKind
  std::uint16_t source_id;
  std::uint64_t dispatch_index;
  std::int64_t event_time_ns;
  std::int64_t now_ns;
  std::int64_t publish_time_ns;  // producer time for MESSAGE and SEND
  std::uint64_t sequence;
  std::uint32_t aux;            // dropped count, WriteResult
  std::uint32_t payload_bytes;  // message size as recorded
  std::uint32_t crc32;          // header with crc32 zeroed, then stored bytes
  std::uint32_t stored_bytes;   // payload_bytes minus its trailing zero bytes
};

struct GapRecord {             // a GAP record's payload; 64 B, packed
  std::uint16_t cause;         // GapCause, the first record's
  std::uint16_t flags;         // GAP_SPLITS_DISPATCH | GAP_CLOSED_AT_FLUSH
  std::uint32_t reserved;      // zero
  std::int64_t first_lost_ns;  // now_ns of the first record dropped
  std::int64_t last_lost_ns;   // the latest now_ns a dropped record had
  std::uint64_t last_dispatch_index;  // the last dropped record's
  std::uint64_t records;     // records dropped (a held EXIT is not one)
  std::uint64_t bytes;       // their header and payload bytes, untrimmed
  std::uint64_t dispatches;  // of them, TIMER and MESSAGE records
  std::uint64_t sends;       // of them, SEND records (accepted or not)
};

struct BlockHeader {       // version-9 compressed block header; 32 B, packed
  std::uint32_t magic;     // BLOCK_MAGIC
  std::uint8_t codec;      // BlockCodec
  std::uint8_t flags;      // zero
  std::uint16_t reserved;  // zero
  std::uint32_t record_count;  // records in block (>= 1, <= kMaxBlockRecords)
  std::uint32_t uncompressed_bytes;  // pre-deflate body size in bytes
  std::uint32_t compressed_bytes;    // on-disk body size after this header
  std::uint32_t crc32;               // header with crc32 zeroed, then body
  std::int64_t first_now_ns;         // now_ns of record 0
};

#pragma pack(pop)

static_assert(sizeof(FileHeader) == 120);
static_assert(sizeof(ManifestEntry) == 112);
static_assert(sizeof(RecordHeader) == 64);
static_assert(sizeof(GapRecord) == 64);
static_assert(sizeof(BlockHeader) == 32);
// Every chunk and every segment holds one GAP record.
inline constexpr std::size_t GAP_RECORD_BYTES =
    sizeof(RecordHeader) + sizeof(GapRecord);
// Smallest compressed block holding one GAP record (worst case:
// BlockCodec::kRaw).
inline constexpr std::size_t GAP_BLOCK_BYTES =
    sizeof(BlockHeader) + GAP_RECORD_BYTES;

// CRC-32 (IEEE 802.3, reflected) computed with a small runtime table. Logs are
// written on the loop thread, so this stays branch-light and allocation free.
inline std::uint32_t crc32(std::span<const std::byte> bytes,
                           std::uint32_t seed = 0) {
  static const auto table = [] {
    std::array<std::uint32_t, 256> t{};
    for (std::uint32_t i = 0; i < 256; ++i) {
      std::uint32_t c = i;
      for (int k = 0; k < 8; ++k) {
        c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
      }
      t[i] = c;
    }
    return t;
  }();

  std::uint32_t crc = ~seed;
  for (std::byte b : bytes) {
    crc = table[(crc ^ static_cast<std::uint8_t>(b)) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

// Returns payload length minus its trailing zero bytes using word-wide scans.
inline std::size_t TrimmedPayloadBytes(
    std::span<const std::byte> payload) noexcept {
  std::size_t stored = payload.size();
  while (stored >= sizeof(std::uint64_t)) {
    std::uint64_t word = 0;
    std::memcpy(&word, payload.data() + stored - sizeof(std::uint64_t),
                sizeof(word));
    if (word != 0) break;
    stored -= sizeof(std::uint64_t);
  }
  while (stored > 0 && payload[stored - 1] == std::byte{0}) --stored;
  return stored;
}

// Sets header.magic, payload_bytes, stored_bytes (payload less its trailing
// zero bytes) and clears crc32 without computing the checksum yet; returns the
// stored bytes. Used on the realtime producer path so CRC-32 runs on the
// background writer thread right before writing to disk.
inline std::span<const std::byte> PrepareRecord(
    RecordHeader& header, std::span<const std::byte> payload) noexcept {
  const std::size_t stored = TrimmedPayloadBytes(payload);
  header.magic = RECORD_MAGIC;
  header.payload_bytes = static_cast<std::uint32_t>(payload.size());
  header.stored_bytes = static_cast<std::uint32_t>(stored);
  header.crc32 = 0;
  return payload.first(stored);
}

// Computes the record CRC-32 over `header` (whose crc32 field must be 0)
// followed by its stored payload bytes.
inline std::uint32_t RecordCrc32(const RecordHeader& header,
                                 std::span<const std::byte> stored) noexcept {
  return crc32(stored, crc32(std::span<const std::byte>{
                           reinterpret_cast<const std::byte*>(&header),
                           sizeof(header)}));
}

// Sets header.magic, payload_bytes, stored_bytes (payload less its trailing
// zero bytes) and crc32 (header with crc32 zeroed, then the stored bytes);
// returns the stored bytes. The one record encoder.
inline std::span<const std::byte> SealRecord(
    RecordHeader& header, std::span<const std::byte> payload) noexcept {
  payload = PrepareRecord(header, payload);
  header.crc32 = RecordCrc32(header, payload);
  return payload;
}

// Computes and writes header.crc32 in place for every prepared (crc32 == 0)
// packed record in `bytes`. Runs on the writer thread (or synchronous flush)
// right before writing to the sink, preserving bit-identical on-disk bytes.
inline void SealChunkRecords(std::span<std::byte> bytes) noexcept {
  std::size_t offset = 0;
  while (offset + sizeof(RecordHeader) <= bytes.size()) {
    RecordHeader header{};
    std::memcpy(&header, bytes.data() + offset, sizeof(header));
    const std::size_t total = sizeof(RecordHeader) + header.stored_bytes;
    if (offset + total > bytes.size()) break;
    if (header.crc32 == 0) {
      const std::span<const std::byte> stored{
          bytes.data() + offset + sizeof(RecordHeader), header.stored_bytes};
      header.crc32 = RecordCrc32(header, stored);
      std::memcpy(bytes.data() + offset + offsetof(RecordHeader, crc32),
                  &header.crc32, sizeof(header.crc32));
    }
    offset += total;
  }
}

// Computes the block CRC-32 over `header` (with crc32 zeroed) followed by its
// on-disk `body` bytes.
inline std::uint32_t BlockCrc32(BlockHeader header,
                                std::span<const std::byte> body) noexcept {
  header.crc32 = 0;
  return crc32(
      body, crc32(std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&header), sizeof(header)}));
}

// Packs a version-9 block file offset and in-block record index into the
// opaque Record::offset seek cookie.
inline constexpr std::uint64_t EncodeBlockRecordOffset(
    std::uint64_t block_file_offset, std::uint32_t record_index) noexcept {
  return (block_file_offset << kBlockOffsetShift) |
         (static_cast<std::uint64_t>(record_index) & kBlockRecordIndexMask);
}

inline constexpr std::uint64_t BlockFileOffsetOf(
    std::uint64_t record_offset) noexcept {
  return record_offset >> kBlockOffsetShift;
}

inline constexpr std::uint32_t BlockRecordIndexOf(
    std::uint64_t record_offset) noexcept {
  return static_cast<std::uint32_t>(record_offset & kBlockRecordIndexMask);
}

// Copies a name into a fixed field, truncating at MAX_SOURCE_NAME and always
// leaving it null terminated.
inline void write_name(char (&field)[64], std::string_view name) {
  const std::size_t length = std::min(name.size(), MAX_SOURCE_NAME);
  std::memset(field, 0, sizeof(field));
  std::memcpy(field, name.data(), length);
}

// Where segment `segment` (0 first) of the byte-capped log at `log_path` is
// kept once a newer one has started (LogWriterOptions::max_bytes):
// `<stem>.segment<k>.tlog` beside it, so a session directory's `*.tlog`
// (FindLogFiles) includes it. Each segment is a complete log.
inline std::string LogSegmentPath(std::string_view log_path,
                                  std::uint64_t segment) {
  constexpr std::string_view kExtension = ".tlog";
  std::string_view stem = log_path;
  if (stem.ends_with(kExtension)) stem.remove_suffix(kExtension.size());
  return std::string{stem} + ".segment" + std::to_string(segment) +
         std::string{kExtension};
}

inline std::string read_name(const char (&field)[64]) {
  const std::size_t length = ::strnlen(field, sizeof(field));
  return std::string{field, length};
}

}  // namespace talos::event::log
