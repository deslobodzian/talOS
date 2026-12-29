#include "talOS/events/log/gap_testing.h"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/format.h"

namespace talos::event::log {

namespace {

bool Is(const RecordHeader& header, EventKind kind) {
  return header.kind == static_cast<std::uint16_t>(kind);
}

std::vector<char> ReadBytes(const std::string& path) {
  std::ifstream in{path, std::ios::binary};
  if (!in) throw std::runtime_error("CopyWithGap: cannot open " + path);
  return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

}  // namespace

LogGap CopyWithGap(const std::string& from, const std::string& to,
                   std::size_t first, std::size_t end) {
  const std::vector<char> bytes = ReadBytes(from);
  struct Kept {
    RecordHeader header;
    std::vector<std::byte> stored;
    std::uint64_t offset;
  };
  std::vector<Kept> records;
  std::uint32_t format_version = 0;
  std::uint64_t tail_offset = 0;
  bool truncated = false;
  {
    LogReader reader{from};
    format_version = reader.format_version();
    LogReader::Record record;
    while (reader.next(record)) {
      std::vector<std::byte> stored_copy(
          record.payload.begin(),
          record.payload.begin() +
              static_cast<std::ptrdiff_t>(record.header.stored_bytes));
      records.push_back({record.header, std::move(stored_copy), record.offset});
    }
    truncated = reader.truncated();
    tail_offset = reader.damage().tail_offset;
  }
  const std::size_t n = records.size();
  const std::string range =
      "records [" + std::to_string(first) + ", " + std::to_string(end) + ")";
  if (first >= end || end > n) {
    throw std::invalid_argument("CopyWithGap: " + range + " of a log of " +
                                std::to_string(n) + " records");
  }
  // An EXIT that finds no room is held, never dropped, and written after the
  // GAP when the writer is flushed.
  const bool held_exit = end == n && Is(records[n - 1].header, EventKind::EXIT);
  const std::size_t dropped_end = held_exit ? n - 1 : end;
  if (first >= dropped_end) {
    throw std::invalid_argument("CopyWithGap: " + range +
                                " holds only the EXIT, which is never dropped");
  }
  for (std::size_t i = first; i < dropped_end; ++i) {
    if (Is(records[i].header, EventKind::EXIT)) {
      throw std::invalid_argument("CopyWithGap: record " + std::to_string(i) +
                                  " is an EXIT that is not the last record");
    }
  }
  // Capture resumes only at a record of no dispatch or of another dispatch
  // than the last dropped one.
  if (end < n && records[end].header.dispatch_index != 0 &&
      records[end].header.dispatch_index ==
          records[end - 1].header.dispatch_index) {
    throw std::invalid_argument(
        "CopyWithGap: record " + std::to_string(end) + " does not start a " +
        "dispatch (dispatch " +
        std::to_string(records[end].header.dispatch_index) +
        " has a dropped record)");
  }

  GapRecord detail{};
  detail.cause = static_cast<std::uint16_t>(GapCause::POOL_FULL);
  detail.first_lost_ns = records[first].header.now_ns;
  detail.last_lost_ns = std::numeric_limits<std::int64_t>::min();
  std::int64_t start = std::numeric_limits<std::int64_t>::max();
  for (std::size_t i = first; i < dropped_end; ++i) {
    const RecordHeader& h = records[i].header;
    ++detail.records;
    detail.bytes += sizeof(RecordHeader) + h.payload_bytes;
    const bool opens = Is(h, EventKind::TIMER) || Is(h, EventKind::MESSAGE);
    const bool send = Is(h, EventKind::SEND);
    if (opens) ++detail.dispatches;
    if (send) ++detail.sends;
    if (opens || send) start = std::min(start, h.event_time_ns);
    if (Is(h, EventKind::MESSAGE) || send) {
      start = std::min(start, h.publish_time_ns);
    }
    detail.last_lost_ns = std::max(detail.last_lost_ns, h.now_ns);
    detail.last_dispatch_index = h.dispatch_index;
  }
  if (start == std::numeric_limits<std::int64_t>::max()) {
    start = detail.first_lost_ns;
  }
  const std::uint64_t first_dispatch = records[first].header.dispatch_index;
  if (first_dispatch != 0 && first > 0 &&
      records[first - 1].header.dispatch_index == first_dispatch) {
    detail.flags |= GAP_SPLITS_DISPATCH;
  }
  if (end == n) detail.flags |= GAP_CLOSED_AT_FLUSH;

  RecordHeader header{};
  header.kind = static_cast<std::uint16_t>(EventKind::GAP);
  header.source_id = GAP_SOURCE_ID;
  header.dispatch_index = first_dispatch;
  header.event_time_ns = start;
  if (end < n) {
    header.now_ns = records[end].header.now_ns;
  } else if (held_exit) {
    header.now_ns = records[n - 1].header.now_ns;
  } else {
    header.now_ns = detail.last_lost_ns;
  }
  const std::span<const std::byte> stored = SealRecord(
      header, std::span<const std::byte>{
                  reinterpret_cast<const std::byte*>(&detail), sizeof(detail)});

  if (format_version >= FORMAT_VERSION) {
    FileHeader file_header{};
    if (bytes.size() < sizeof(FileHeader)) {
      throw std::runtime_error("CopyWithGap: truncated header in " + from);
    }
    std::memcpy(&file_header, bytes.data(), sizeof(file_header));
    const std::size_t prefix_bytes =
        std::size_t{file_header.header_bytes} +
        std::size_t{file_header.manifest_count} * sizeof(ManifestEntry) +
        static_cast<std::size_t>(file_header.schema_bytes);
    if (prefix_bytes > bytes.size()) {
      throw std::runtime_error("CopyWithGap: truncated prefix in " + from);
    }

    std::vector<PackedRecordRef> out_records;
    out_records.reserve(n - (dropped_end - first) + 1);
    for (std::size_t i = 0; i < first; ++i) {
      out_records.push_back({records[i].header, records[i].stored});
    }
    out_records.push_back({header, stored});
    const std::size_t resume_index = end < n ? end : (held_exit ? n - 1 : n);
    for (std::size_t i = resume_index; i < n; ++i) {
      out_records.push_back({records[i].header, records[i].stored});
    }

    std::ofstream out{to, std::ios::binary | std::ios::trunc};
    out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
    BlockEncoder encoder;
    std::vector<std::byte> encoded_block;
    std::size_t idx = 0;
    while (idx < out_records.size()) {
      std::size_t batch_end = idx;
      std::size_t raw_bytes = 0;
      while (batch_end < out_records.size() &&
             batch_end - idx < kMaxBlockRecords) {
        const std::size_t rec_bytes =
            sizeof(RecordHeader) + out_records[batch_end].header.stored_bytes;
        if (batch_end > idx && raw_bytes + rec_bytes > kDefaultBlockTargetBytes)
          break;
        raw_bytes += rec_bytes;
        ++batch_end;
      }
      if (!encoder.Encode(
              std::span<const PackedRecordRef>{out_records.data() + idx,
                                               batch_end - idx},
              encoded_block)) {
        throw std::runtime_error("CopyWithGap: block encode failed for " + to);
      }
      out.write(reinterpret_cast<const char*>(encoded_block.data()),
                static_cast<std::streamsize>(encoded_block.size()));
      idx = batch_end;
    }
    if (truncated && tail_offset < bytes.size()) {
      out.write(bytes.data() + tail_offset,
                static_cast<std::streamsize>(bytes.size() - tail_offset));
    }
    out.close();
    if (!out) throw std::runtime_error("CopyWithGap: cannot write " + to);
  } else {
    // Where the copy resumes: record `end`, the held EXIT, or what follows the
    // last record (a damaged tail).
    std::uint64_t resume_at = 0;
    if (end < n) {
      resume_at = records[end].offset;
    } else if (held_exit) {
      resume_at = records[n - 1].offset;
    } else {
      resume_at = records[n - 1].offset + sizeof(RecordHeader) +
                  records[n - 1].header.stored_bytes;
    }

    std::ofstream out{to, std::ios::binary | std::ios::trunc};
    out.write(bytes.data(),
              static_cast<std::streamsize>(records[first].offset));
    out.write(reinterpret_cast<const char*>(&header), sizeof(header));
    out.write(reinterpret_cast<const char*>(stored.data()),
              static_cast<std::streamsize>(stored.size()));
    out.write(bytes.data() + resume_at,
              static_cast<std::streamsize>(bytes.size() - resume_at));
    out.close();
    if (!out) throw std::runtime_error("CopyWithGap: cannot write " + to);
  }

  return LogGap{.first_dispatch_index = first_dispatch,
                .start_ns = start,
                .resumed_ns = header.now_ns,
                .detail = detail,
                .detailed = true};
}

}  // namespace talos::event::log
