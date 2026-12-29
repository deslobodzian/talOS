#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"

namespace talos::event::log {
namespace {

bool IsGap(const RecordHeader& header) noexcept {
  return header.kind == static_cast<std::uint16_t>(EventKind::GAP);
}

}  // namespace

void detail::PayloadBounds::add(const ManifestEntry& entry) {
  const std::uint64_t bytes =
      std::min<std::uint64_t>(entry.message_bytes, kMaxRecordPayloadBytes);
  other_ = std::max(other_, bytes);
  const auto kind = static_cast<SourceKind>(entry.kind);
  EventKind carries{};
  if (kind == SourceKind::WATCHER || kind == SourceKind::FETCHER) {
    carries = EventKind::MESSAGE;
  } else if (kind == SourceKind::SENDER) {
    carries = EventKind::SEND;
  } else {
    return;
  }
  if (topic_.size() <= entry.id) topic_.resize(std::size_t{entry.id} + 1);
  topic_[entry.id] = Topic{carries, bytes};
}

std::uint64_t detail::PayloadBounds::operator()(
    const RecordHeader& header) const noexcept {
  if (header.source_id < topic_.size()) {
    const std::optional<Topic>& topic = topic_[header.source_id];
    if (topic && header.kind == static_cast<std::uint16_t>(topic->carries)) {
      return topic->bytes;
    }
  }
  return other_;
}

LogSummary SummarizeLog(std::string_view path) { return VisitLog(path, {}); }

LogSummary VisitLog(std::string_view path, const LogVisitor& visitor,
                    const VisitOptions& options) {
  WindowedLogReader reader{path};
  if (options.start_offset != 0) reader.seek(options.start_offset);
  LogSummary summary;
  if (visitor.manifest && !visitor.manifest(reader.manifest_entries())) {
    return summary;
  }
  LogReader::Record record;
  while (reader.next(record)) {
    if (visitor.record && !visitor.record(record)) break;
  }
  summary.record_count = reader.record_count();
  summary.gaps = reader.gaps();
  summary.damage = reader.damage();
  summary.truncated = reader.truncated();
  return summary;
}

std::string DescribeDamage(const LogDamage& damage) {
  std::string text;
  if (damage.spans != 0) {
    text = std::to_string(damage.spans) + " damaged span(s) skipped (" +
           std::to_string(damage.skipped_bytes) + " bytes, first at byte " +
           std::to_string(damage.first_offset) + ")";
  }
  if (damage.tail_bytes != 0) {
    if (!text.empty()) text += "; ";
    text += "no intact record in the last " +
            std::to_string(damage.tail_bytes) + " bytes (from byte " +
            std::to_string(damage.tail_offset) + ")";
  }
  return text;
}

std::optional<LogGap> GapOf(const RecordHeader& header,
                            std::span<const std::byte> payload) noexcept {
  if (!IsGap(header)) return std::nullopt;
  LogGap gap;
  gap.first_dispatch_index = header.dispatch_index;
  gap.start_ns = header.event_time_ns;
  gap.resumed_ns = header.now_ns;
  // The stored bytes are the payload less its trailing zeros: restored by
  // the zero-initialised detail.
  if (header.payload_bytes == sizeof(GapRecord) &&
      payload.size() <= sizeof(GapRecord)) {
    if (!payload.empty()) {
      std::memcpy(&gap.detail, payload.data(), payload.size());
    }
    gap.detailed = true;
  }
  return gap;
}

std::string DescribeGap(const LogGap& gap) {
  constexpr double kNsPerSecond = 1e9;
  char seconds[32];
  std::snprintf(seconds, sizeof(seconds), "%.3f",
                (static_cast<double>(gap.resumed_ns) -
                 static_cast<double>(gap.start_ns)) /
                    kNsPerSecond);
  if (!gap.detailed) {
    return std::string{"capture lost records over "} + seconds +
           " s from dispatch " + std::to_string(gap.first_dispatch_index);
  }
  const GapRecord& d = gap.detail;
  std::string text =
      "capture lost " + std::to_string(d.records) + " records (" +
      std::to_string(d.dispatches) + " dispatches, " + std::to_string(d.sends) +
      " sends, " + std::to_string(d.bytes) + " bytes) over " + seconds +
      " s, dispatches " + std::to_string(gap.first_dispatch_index) + " to " +
      std::to_string(d.last_dispatch_index) + ": ";
  if (d.cause == static_cast<std::uint16_t>(GapCause::POOL_FULL)) {
    text += "buffer pool full";
  } else if (d.cause ==
             static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE)) {
    text += "record larger than the buffers";
  } else {
    text += "cause " + std::to_string(d.cause);
  }
  if ((d.flags & GAP_SPLITS_DISPATCH) != 0) {
    text += "; dispatch " + std::to_string(gap.first_dispatch_index) +
            " was partly recorded";
  }
  if ((d.flags & GAP_CLOSED_AT_FLUSH) != 0) text += "; closed by the stop";
  return text;
}

std::vector<std::string> FindLogFiles(const std::string& path_or_dir) {
  std::error_code ec;
  if (!std::filesystem::is_directory(path_or_dir, ec) || ec) {
    return {path_or_dir};
  }
  std::vector<std::string> result;
  ec.clear();
  for (auto it = std::filesystem::directory_iterator(path_or_dir, ec);
       !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    const std::filesystem::path& path = it->path();
    if (path.extension() == ".tlog") {
      result.push_back(path.string());
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

std::vector<std::string> LogSegmentFiles(const std::string& log_path) {
  // A segment's name is LogSegmentPath(log_path, k): split it around k.
  const std::string probe = LogSegmentPath(log_path, 0);
  const std::filesystem::path probe_path{probe};
  const std::string probe_name = probe_path.filename().string();
  constexpr std::size_t kProbeSuffixBytes = 6;  // "0.tlog"
  const std::string head =
      probe_name.substr(0, probe_name.size() - kProbeSuffixBytes);
  const std::string tail = ".tlog";
  std::filesystem::path directory = probe_path.parent_path();
  if (directory.empty()) directory = ".";

  std::vector<std::pair<std::uint64_t, std::string>> segments;
  std::error_code ec;
  for (auto it = std::filesystem::directory_iterator(directory, ec);
       !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    const std::filesystem::path& entry_path = it->path();
    const std::string name = entry_path.filename().string();
    if (name.size() <= head.size() + tail.size() || !name.starts_with(head) ||
        !name.ends_with(tail))
      continue;
    const std::string_view digits{name.data() + head.size(),
                                  name.size() - head.size() - tail.size()};
    std::uint64_t k = 0;
    const auto [end, error] =
        std::from_chars(digits.data(), digits.data() + digits.size(), k);
    if (error != std::errc{} || end != digits.data() + digits.size()) continue;
    segments.emplace_back(k, entry_path.string());
  }
  std::sort(segments.begin(), segments.end());
  std::vector<std::string> result;
  result.reserve(segments.size() + 1);
  for (auto& [k, path] : segments) result.push_back(std::move(path));
  std::error_code exists_ec;
  if (std::filesystem::exists(log_path, exists_ec) && !exists_ec) {
    result.push_back(log_path);
  }
  return result;
}

}  // namespace talos::event::log
