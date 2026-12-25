#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "studio/review/hardware_channels.h"
#include "studio/review/session.h"
#include "studio/review/session_internal.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/telemetry/channels.h"

namespace studio::review {
namespace {

namespace tlog = talos::event::log;
using talos::telemetry::Channel;
using talos::telemetry::ChannelKind;

// The sources of the requested topics, per file: (source id, topic index).
using FileSources =
    std::map<std::size_t, std::vector<std::pair<std::uint16_t, std::uint32_t>>>;

void Count(const tlog::LogReader::Record& record, ReadStats* stats) {
  if (stats == nullptr) return;
  ++stats->records;
  stats->bytes += sizeof(tlog::RecordHeader) + record.header.stored_bytes;
}

FileSources SourcesByFile(const std::vector<Topic>& topics,
                          const std::vector<std::uint32_t>& wanted) {
  FileSources by_file;
  for (const std::uint32_t t : wanted) {
    for (const Topic::Source& source : topics[t].sources) {
      by_file[source.file].emplace_back(source.source_id, t);
    }
  }
  return by_file;
}

}  // namespace

double ValueOf(ChannelKind kind, std::uint64_t raw) {
  switch (kind) {
    case Talos::Telemetry::ChannelKind_Bool:
      return raw != 0 ? 1.0 : 0.0;
    case Talos::Telemetry::ChannelKind_Int:
      return static_cast<double>(static_cast<std::int64_t>(raw));
    case Talos::Telemetry::ChannelKind_UInt:
      return static_cast<double>(raw);
    default:
      return talos::telemetry::DoubleFromRaw(raw);
  }
}

bool Session::Decode(const Topic& topic, std::span<const std::byte> payload,
                     std::vector<std::uint64_t>& raw,
                     std::vector<std::uint8_t>& present) const {
  const std::size_t count = topic.channels.size();
  raw.assign(count, 0);
  present.assign(count, 0);
  switch (topic.decoder) {
    case Decoder::kStruct: {
      bool any = false;
      for (std::size_t i = 0; i < count; ++i) {
        present[i] =
            talos::telemetry::ReadChannel(topic.channels[i], payload, raw[i])
                ? 1
                : 0;
        any = any || present[i] != 0;
      }
      return any;
    }
    case Decoder::kDriverStation: {
      std::array<std::uint64_t, talos::telemetry::kDriverStationChannelCount>
          values{};
      std::array<std::uint8_t, talos::telemetry::kDriverStationChannelCount>
          ds_present{};
      if (!talos::telemetry::ReadDriverStation(payload, values, &ds_present)) {
        return false;
      }
      for (std::size_t i = 0; i < count && i < values.size(); ++i) {
        raw[i] = values[i];
        present[i] = ds_present[i];
      }
      return true;
    }
    case Decoder::kHardware: {
      const auto& index =
          hardware_index_[static_cast<std::size_t>(&topic - topics_.data())];
      std::vector<HardwareSample> samples;
      FlattenHardware(topic.name, topic.hardware, payload, samples);
      for (const HardwareSample& sample : samples) {
        const auto it = index.find(sample.name);
        if (it == index.end()) continue;
        const Channel& channel = topic.channels[it->second];
        // A null is a number with no finite reading: no reading at all.
        if (sample.null || sample.kind != channel.kind) continue;
        raw[it->second] = sample.raw;
        present[it->second] = 1;
      }
      return !samples.empty();
    }
  }
  return false;
}

std::vector<Series> Session::ReadSeries(std::span<const ChannelRef> channels,
                                        std::int64_t start_ns,
                                        std::int64_t end_ns,
                                        std::uint32_t points,
                                        ReadStats* stats) const {
  if (end_ns <= start_ns || points == 0) {
    throw std::invalid_argument(
        "a series needs end_ns > start_ns and points > 0");
  }
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  std::vector<Series> out(channels.size());
  std::vector<std::vector<std::int64_t>> last_ns(channels.size());
  // Per topic: which outputs want which of its channels.
  std::map<std::uint32_t, std::vector<std::pair<std::size_t, std::uint32_t>>>
      wants;
  for (std::size_t i = 0; i < channels.size(); ++i) {
    Series& series = out[i];
    series.t_ns.assign(points, kNaN);
    series.min.assign(points, std::numeric_limits<double>::infinity());
    series.max.assign(points, -std::numeric_limits<double>::infinity());
    series.last.assign(points, kNaN);
    series.count.assign(points, 0);
    last_ns[i].assign(points, std::numeric_limits<std::int64_t>::min());
    wants[channels[i].topic].emplace_back(i, channels[i].channel);
  }
  std::vector<std::uint32_t> wanted_topics;
  wanted_topics.reserve(wants.size());
  for (const auto& [topic, unused] : wants) wanted_topics.push_back(topic);

  const std::int64_t start_second = detail::FloorSecond(start_ns);
  const std::int64_t end_second = detail::FloorSecond(end_ns);
  const auto span_ns = static_cast<__int128>(end_ns) - start_ns;
  std::vector<std::uint64_t> raw;
  std::vector<std::uint8_t> present;
  for (const auto& [file_index, sources] :
       SourcesByFile(topics_, wanted_topics)) {
    const LogFile& file = files_[file_index];
    const auto& checkpoints = file.checkpoints;
    const std::int64_t first_second = start_second - file.max_lag_s;
    const std::int64_t last_second = end_second + file.max_lead_s;
    const auto first = std::lower_bound(
        checkpoints.begin(), checkpoints.end(), first_second,
        [](const Checkpoint& c, std::int64_t s) { return c.second < s; });
    const auto end_it = std::upper_bound(
        first, checkpoints.end(), last_second,
        [](std::int64_t s, const Checkpoint& c) { return s < c.second; });
    std::uint64_t low_mask = 0;
    bool fallback_overflow = false;
    std::vector<std::pair<std::size_t, std::uint64_t>> overflow_checks;
    for (const auto& [id, topic] : sources) {
      if (id < detail::kInlineSourceBits) {
        low_mask |= (std::uint64_t{1} << id);
      } else if (const auto bit = file.OverflowBit(id)) {
        overflow_checks.emplace_back(
            *bit / detail::kOverflowWordBits,
            std::uint64_t{1} << (*bit % detail::kOverflowWordBits));
      } else if (file.overflow_capped) {
        fallback_overflow = true;
      }
    }
    const auto cp_holds = [&](std::size_t cp_idx) {
      const std::uint64_t mask = checkpoints[cp_idx].sources;
      if ((mask & low_mask) != 0) return true;
      if ((mask & detail::kOverflowFallbackBit) == 0) return false;
      if (fallback_overflow) return true;
      if (overflow_checks.empty()) return false;
      if (file.overflow_words_per_cp == 0) return true;
      const std::size_t base = cp_idx * file.overflow_words_per_cp;
      if (base >= file.overflow_bits.size()) return true;
      for (const auto& [word_off, bit_mask] : overflow_checks) {
        const std::size_t idx = base + word_off;
        if (idx >= file.overflow_bits.size() ||
            (file.overflow_bits[idx] & bit_mask) != 0) {
          return true;
        }
      }
      return false;
    };
    const auto first_idx =
        static_cast<std::size_t>(first - checkpoints.begin());
    const auto end_idx = static_cast<std::size_t>(end_it - checkpoints.begin());
    std::optional<std::size_t> first_match;
    std::size_t last_match = 0;
    for (std::size_t cp = first_idx; cp < end_idx; ++cp) {
      if (!cp_holds(cp)) continue;
      if (!first_match) first_match = cp;
      last_match = cp;
    }
    if (!first_match) continue;
    const std::uint64_t stop_offset =
        last_match + 1 < checkpoints.size()
            ? checkpoints[last_match + 1].offset
            : std::numeric_limits<std::uint64_t>::max();
    if (stats != nullptr) ++stats->seeks;
    tlog::LogVisitor visitor;
    visitor.manifest = [](std::span<const tlog::ManifestEntry>) {
      return true;
    };
    visitor.record = [&](const tlog::LogReader::Record& record) {
      if (record.offset >= stop_offset) return false;
      const auto& header = record.header;
      Count(record, stats);
      const auto source = std::find_if(
          sources.begin(), sources.end(),
          [&](const auto& s) { return s.first == header.source_id; });
      if (source == sources.end()) return true;
      const Topic& topic = topics_[source->second];
      if (header.kind != static_cast<std::uint16_t>(topic.kind) ||
          !detail::IsValueRecord(header)) {
        return true;
      }
      const std::int64_t publish_ns = header.publish_time_ns;
      if (publish_ns < start_ns || publish_ns >= end_ns) return true;
      if (!Decode(topic, record.payload, raw, present)) return true;
      const auto bucket = static_cast<std::size_t>(
          (static_cast<__int128>(publish_ns) - start_ns) * points / span_ns);
      for (const auto& [output, channel] : wants.at(source->second)) {
        if (present[channel] == 0) continue;
        const double value =
            ValueOf(topic.channels[channel].kind, raw[channel]);
        Series& series = out[output];
        series.min[bucket] = std::fmin(series.min[bucket], value);
        series.max[bucket] = std::fmax(series.max[bucket], value);
        ++series.count[bucket];
        if (publish_ns >= last_ns[output][bucket]) {
          last_ns[output][bucket] = publish_ns;
          series.last[bucket] = value;
          series.t_ns[bucket] = static_cast<double>(publish_ns);
        }
      }
      return true;
    };
    tlog::VisitLog(file.path, visitor,
                   tlog::VisitOptions{checkpoints[*first_match].offset});
  }
  for (Series& series : out) {
    for (std::size_t b = 0; b < points; ++b) {
      // Empty, or every sample NaN (fmin and fmax skip one, so min stays
      // +Inf above max's -Inf): no extremes. The count stays.
      if (series.count[b] == 0 || series.min[b] > series.max[b]) {
        series.min[b] = series.max[b] = kNaN;
      }
    }
  }
  return out;
}

std::vector<Sample> Session::Snapshot(std::int64_t t_ns, ReadStats* stats,
                                      std::size_t max_channels) const {
  if (max_channels == 0 || topics_.empty()) return {};
  struct Latest {
    std::int64_t publish_ns{std::numeric_limits<std::int64_t>::min()};
    std::size_t file_index{0};
    std::vector<std::uint64_t> raw;
    std::vector<std::uint8_t> present;
  };
  std::vector<Latest> latest(topics_.size());
  std::vector<std::uint8_t> topic_has_value(topics_.size(), 0);
  std::size_t topic_cutoff = topics_.size();
  std::size_t filled_channels = 0;

  std::vector<std::uint32_t> all(topics_.size());
  for (std::uint32_t t = 0; t < all.size(); ++t) all[t] = t;
  const std::int64_t target_second = detail::FloorSecond(t_ns);
  std::vector<std::uint64_t> raw;
  std::vector<std::uint8_t> present;

  // Order files by their smallest topic index so earlier topics in output
  // order fill max_channels first, letting later files be skipped completely.
  const FileSources by_file = SourcesByFile(topics_, all);
  std::vector<std::pair<std::size_t, std::uint32_t>> file_order;
  file_order.reserve(by_file.size());
  for (const auto& [file_index, sources] : by_file) {
    std::uint32_t min_topic = std::numeric_limits<std::uint32_t>::max();
    for (const auto& [id, topic] : sources) {
      min_topic = std::min(min_topic, topic);
    }
    file_order.emplace_back(file_index, min_topic);
  }
  std::sort(file_order.begin(), file_order.end(),
            [](const auto& a, const auto& b) {
              if (a.second != b.second) return a.second < b.second;
              return a.first < b.first;
            });

  for (const auto& [file_index, min_topic] : file_order) {
    if (min_topic >= topic_cutoff) continue;
    const auto& sources = by_file.at(file_index);
    const LogFile& file = files_[file_index];
    const auto& checkpoints = file.checkpoints;
    const std::int64_t last_second = target_second + file.max_lead_s;
    struct Item {
      std::uint16_t id;
      std::uint32_t topic;
      std::optional<std::size_t> overflow_bit;
      std::ptrdiff_t candidate;
      std::ptrdiff_t found_checkpoint{-1};
      Latest found;
    };
    // The latest second at or before `from` holding `item`'s source, or -1.
    const auto previous = [&](const Item& item, std::ptrdiff_t from) {
      for (std::ptrdiff_t c = from; c >= 0; --c) {
        const auto cp_idx = static_cast<std::size_t>(c);
        if (checkpoints[cp_idx].second <= last_second &&
            file.HasSource(cp_idx, item.id, item.overflow_bit)) {
          return c;
        }
      }
      return std::ptrdiff_t{-1};
    };
    std::vector<Item> items;
    items.reserve(sources.size());
    for (const auto& [id, topic] : sources) {
      if (topic >= topic_cutoff) continue;
      Item item{id, topic, file.OverflowBit(id), -1, -1, {}};
      item.candidate =
          previous(item, static_cast<std::ptrdiff_t>(checkpoints.size()) - 1);
      if (item.candidate >= 0) items.push_back(std::move(item));
    }
    const auto mark_topic_found = [&](std::uint32_t t) {
      if (t >= topic_cutoff || topic_has_value[t] != 0) return;
      topic_has_value[t] = 1;
      filled_channels += topics_[t].channels.size();
      if (filled_channels < max_channels) return;
      std::size_t sum = 0;
      std::size_t new_cutoff = topic_cutoff;
      for (std::size_t j = 0; j < topic_cutoff; ++j) {
        if (topic_has_value[j] == 0) continue;
        sum += topics_[j].channels.size();
        if (sum >= max_channels) {
          new_cutoff = j + 1;
          break;
        }
      }
      if (new_cutoff < topic_cutoff) {
        for (std::size_t j = new_cutoff; j < topic_cutoff; ++j) {
          if (topic_has_value[j] != 0) {
            filled_channels -= topics_[j].channels.size();
          }
          latest[j].raw.clear();
          latest[j].raw.shrink_to_fit();
          latest[j].present.clear();
          latest[j].present.shrink_to_fit();
        }
        topic_cutoff = new_cutoff;
        for (Item& item : items) {
          if (item.topic >= topic_cutoff) {
            item.candidate = -1;
            item.found.raw.clear();
            item.found.raw.shrink_to_fit();
            item.found.present.clear();
            item.found.present.shrink_to_fit();
          }
        }
      }
    };
    // Seconds latest first, each read once, for every item whose candidate
    // it is; an item keeps checking earlier checkpoints until none can hold a
    // newer publication (accounting for publish/receipt skew).
    while (true) {
      std::ptrdiff_t second = -1;
      for (const Item& item : items) second = std::max(second, item.candidate);
      if (second < 0) break;
      const auto at = static_cast<std::size_t>(second);
      const std::uint64_t stop =
          at + 1 < checkpoints.size()
              ? checkpoints[at + 1].offset
              : std::numeric_limits<std::uint64_t>::max();
      if (stats != nullptr) ++stats->seeks;
      tlog::LogVisitor visitor;
      visitor.manifest = [](std::span<const tlog::ManifestEntry>) {
        return true;
      };
      visitor.record = [&](const tlog::LogReader::Record& record) {
        if (record.offset >= stop) return false;
        Count(record, stats);
        const auto& header = record.header;
        for (Item& item : items) {
          if (item.candidate != second || item.id != header.source_id ||
              item.topic >= topic_cutoff) {
            continue;
          }
          const Topic& topic = topics_[item.topic];
          if (header.kind != static_cast<std::uint16_t>(topic.kind) ||
              !detail::IsValueRecord(header) || header.publish_time_ns > t_ns ||
              header.publish_time_ns < item.found.publish_ns ||
              (header.publish_time_ns == item.found.publish_ns &&
               item.found_checkpoint > second)) {
            continue;
          }
          if (!Decode(topic, record.payload, raw, present)) continue;
          item.found.publish_ns = header.publish_time_ns;
          item.found.raw = raw;
          item.found.present = present;
          item.found_checkpoint = second;
          mark_topic_found(item.topic);
        }
        return true;
      };
      tlog::VisitLog(file.path, visitor,
                     tlog::VisitOptions{checkpoints[at].offset});
      for (Item& item : items) {
        if (item.candidate != second) continue;
        if (item.topic >= topic_cutoff) {
          item.candidate = -1;
          continue;
        }
        if (item.found.raw.empty()) {
          item.candidate = previous(item, second - 1);
        } else {
          const std::int64_t min_second =
              detail::FloorSecond(item.found.publish_ns) - file.max_lag_s;
          const std::ptrdiff_t prev = previous(item, second - 1);
          item.candidate =
              (prev >= 0 &&
               checkpoints[static_cast<std::size_t>(prev)].second >= min_second)
                  ? prev
                  : -1;
        }
      }
    }
    for (Item& item : items) {
      if (item.topic >= topic_cutoff || item.found.raw.empty()) continue;
      Latest& cur = latest[item.topic];
      if (cur.raw.empty() || item.found.publish_ns > cur.publish_ns ||
          (item.found.publish_ns == cur.publish_ns &&
           file_index >= cur.file_index)) {
        item.found.file_index = file_index;
        cur = std::move(item.found);
      }
    }
  }
  std::vector<Sample> samples;
  samples.reserve(std::min(filled_channels, max_channels));
  for (std::uint32_t t = 0; t < topic_cutoff; ++t) {
    const Latest& value = latest[t];
    for (std::uint32_t c = 0; c < value.raw.size(); ++c) {
      if (samples.size() >= max_channels) return samples;
      samples.push_back(
          {{t, c}, value.raw[c], value.publish_ns, value.present[c] != 0});
    }
  }
  return samples;
}

}  // namespace studio::review
