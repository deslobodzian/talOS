#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/manifest.h"
#include "talOS/events/time.h"

namespace talos::event::log {

// Thrown (by LogReader and SummarizeLog) for a file that ends, or reads back
// zero-filled, before its header, manifest and schema block are complete: a
// log cut by a power loss while it was being created. It holds no records,
// so a reader of a whole session skips it with a warning rather than failing.
class IncompleteLogHeader : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// What a reader skipped because it was not an intact record (format.h): a
// power loss can leave a garbage or zero-filled tail, and a damaged disk
// block can break a record anywhere. Offsets are byte offsets in the file.
struct LogDamage {
  // Damaged stretches skipped because an intact record follows them. Each
  // one lost at least one record; how many is unknowable.
  std::size_t spans{0};
  std::uint64_t skipped_bytes{0};  // in those stretches
  std::uint64_t first_offset{0};   // where the first one starts
  std::uint64_t last_offset{0};    // where the most recent one starts
  // Bytes after the last intact record that hold no intact record: a record
  // cut mid-write, or a garbage or zero-filled tail.
  std::uint64_t tail_bytes{0};
  std::uint64_t tail_offset{0};  // where they start

  bool clean() const noexcept { return spans == 0 && tail_bytes == 0; }
};

// Bounds on record payloads and file headers/manifests/schemas (REQ-OPS-42):
// refuses crafted or damaged lengths before allocating.
inline constexpr std::uint64_t kMaxRecordPayloadBytes = std::uint64_t{1} << 20;
inline constexpr std::uint32_t kMaxFileHeaderBytes = std::uint32_t{64} << 10;
inline constexpr std::uint32_t kMaxManifestEntries = std::uint32_t{65536};
inline constexpr std::uint64_t kMaxSchemaBlockBytes = std::uint64_t{16} << 20;

namespace detail {
// Per-source maximum payload size (declared message size for topic payloads,
// else max(64 KiB, largest manifest message), capped at
// kMaxRecordPayloadBytes).
class PayloadBounds {
 public:
  void add(const ManifestEntry& entry);
  std::uint64_t operator()(const RecordHeader& header) const noexcept;

 private:
  static constexpr std::uint64_t kMinOtherBytes = std::uint64_t{64} << 10;
  struct Topic {
    EventKind carries;  // the record kind that carries its message
    std::uint64_t bytes;
  };
  std::vector<std::optional<Topic>> topic_;  // by source id
  std::uint64_t other_{kMinOtherBytes};
};
}  // namespace detail

// Whether `header` is a SEND its transport accepted (aux == SendStatus::OK).
inline bool IsAcceptedSend(const RecordHeader& header) noexcept {
  return header.kind == static_cast<std::uint16_t>(EventKind::SEND) &&
         header.aux == 0;
}

// One line naming what `damage` skipped, offsets included; empty if clean.
std::string DescribeDamage(const LogDamage& damage);

// What a GAP record (format.h) says its writer dropped: the records lie in
// [start_ns, resumed_ns] and from dispatch first_dispatch_index on.
struct LogGap {
  std::uint64_t first_dispatch_index{0};  // header.dispatch_index
  std::int64_t start_ns{0};               // header.event_time_ns
  std::int64_t resumed_ns{0};             // header.now_ns
  GapRecord detail{};                     // zero unless detailed
  bool detailed{false};                   // payload_bytes == sizeof(GapRecord)
};
std::optional<LogGap> GapOf(const RecordHeader& header,
                            std::span<const std::byte> payload) noexcept;
std::string DescribeGap(const LogGap& gap);

// Streaming reader for a dispatch log written by LogWriter.
//
// Holds only the header, manifest, schema block, a 64 KiB window and the
// current record's payload, however long the log. Process-wide readers share
// an LRU cache of at most 64 open file descriptors (evicting sooner on EMFILE/
// ENFILE), reopening on demand and failing if the underlying file was replaced.
//
// Records are resynchronised past damage by scanning for the next RECORD_MAGIC
// whose header, bounds, and CRC validate and whose dispatch index/time can
// follow the previous accepted record; skipped stretches and trailing garbage
// are reported in damage(). GAP records are returned and counted in gaps().
class WindowedLogReader {
 public:
  struct Record {
    RecordHeader header{};
    // The full header.payload_bytes, zero-filled past what the file stores.
    // Owned by the reader: valid until the next call to next(), seek() or
    // rewind().
    std::span<const std::byte> payload;
    // Where the record's header starts in its file (accepted by seek()).
    std::uint64_t offset{0};
  };

  // Reads and validates the header, manifest and schema block. Throws
  // IncompleteLogHeader on a truncated/zero-filled prefix, or
  // std::runtime_error on bad magic, unsupported version, size cap violation,
  // or checksum mismatch.
  explicit WindowedLogReader(std::string_view path);
  ~WindowedLogReader();
  WindowedLogReader(WindowedLogReader&&) noexcept;
  WindowedLogReader& operator=(WindowedLogReader&&) noexcept;
  WindowedLogReader(const WindowedLogReader&) = delete;
  WindowedLogReader& operator=(const WindowedLogReader&) = delete;

  const Manifest& manifest() const noexcept;
  // The manifest block's entries as stored, in order.
  std::span<const ManifestEntry> manifest_entries() const noexcept;
  MonotonicTime start_time() const noexcept;
  std::int64_t start_wall_ns() const noexcept;
  std::uint32_t format_version() const noexcept;
  const std::string& process_name() const noexcept;
  // The path it was opened with, as given.
  const std::string& path() const noexcept;
  std::uint64_t session_id() const noexcept;

  // Advances to the next intact record, skipping damage. Returns false once no
  // intact record is left. The payload span is valid until the next call.
  bool next(Record& out);

  // Resets iteration to the first record, clearing damage(), record_count(),
  // and gaps().
  void rewind() noexcept;

  // Resumes at `offset`, a Record::offset previously returned for this file,
  // resetting damage(), record_count(), and gaps() from there. Throws
  // std::invalid_argument if `offset` is inside the header/manifest/schema
  // block or does not start an intact record.
  void seek(std::uint64_t offset);

  const LogDamage& damage() const noexcept;
  bool truncated() const noexcept { return damage().tail_bytes != 0; }
  std::size_t record_count() const noexcept;
  // GAP records next() returned since construction, rewind(), or seek().
  std::size_t gaps() const noexcept;

 private:
  struct State;
  std::unique_ptr<State> state_;
};

// Every reader streams through the 64 KiB window.
using LogReader = WindowedLogReader;

// Summary of a log walked to its end through a WindowedLogReader.
struct LogSummary {
  std::size_t record_count{0};
  std::size_t gaps{0};
  bool truncated{false};
  LogDamage damage;
};
LogSummary SummarizeLog(std::string_view path);

// Callbacks for VisitLog over a WindowedLogReader.
struct LogVisitor {
  // The manifest's entries, before any record; false skips the records.
  std::function<bool(std::span<const ManifestEntry>)> manifest;
  // One record, its payload zero-filled to payload_bytes; valid only during
  // the call. False stops the walk.
  std::function<bool(const LogReader::Record&)> record;
};
struct VisitOptions {
  // 0 for the first record, else a Record::offset passed to seek().
  std::uint64_t start_offset{0};
};
LogSummary VisitLog(std::string_view path, const LogVisitor& visitor,
                    const VisitOptions& options = {});

// Every `*.tlog` in `path_or_dir` sorted by path, or `{path_or_dir}` if not a
// directory.
std::vector<std::string> FindLogFiles(const std::string& path_or_dir);

// Existing segment files of `log_path` in chronological order (rotated
// segments, then `log_path` itself).
std::vector<std::string> LogSegmentFiles(const std::string& log_path);

}  // namespace talos::event::log
