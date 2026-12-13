#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/log_inputs.h"
#include "talOS/launcher/log_merge.h"
#include "talOS/schema/decode.h"

namespace {

using talos::event::EventKind;

double ToMillis(std::int64_t start_ns, std::int64_t ns) {
  if (ns >= start_ns) {
    return static_cast<double>(static_cast<std::uint64_t>(ns) -
                               static_cast<std::uint64_t>(start_ns)) /
           1e6;
  }
  return -static_cast<double>(static_cast<std::uint64_t>(start_ns) -
                              static_cast<std::uint64_t>(ns)) /
         1e6;
}

const char* EventKindName(std::uint16_t kind) {
  return talos::event::to_string(static_cast<EventKind>(kind));
}

struct Options {
  std::vector<std::string> nodes;
  std::vector<std::string> topics;
  std::vector<std::string> paths;
  std::string config;
  std::string format{"text"};
  double since_ms{-std::numeric_limits<double>::infinity()};
  double until_ms{std::numeric_limits<double>::infinity()};
};

void AddPatterns(std::vector<std::string>& patterns, const std::string& value) {
  std::size_t start = 0;
  do {
    const auto end = value.find(',', start);
    patterns.push_back(value.substr(start, end - start));
    if (end == std::string::npos) break;
    start = end + 1;
  } while (true);
}

bool ParseOptions(int argc, char** argv, Options& options, std::string& error) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--") {
      while (++i < argc) options.paths.emplace_back(argv[i]);
      break;
    }
    if (!arg.starts_with("--")) {
      options.paths.push_back(arg);
      continue;
    }
    if (arg != "--node" && arg != "--topic" && arg != "--since-ms" &&
        arg != "--until-ms" && arg != "--format" && arg != "--config") {
      error = "unknown flag: " + arg;
      return false;
    }
    if (++i == argc) {
      error = "missing value for " + arg;
      return false;
    }
    const std::string value = argv[i];
    if (arg == "--node") {
      AddPatterns(options.nodes, value);
    } else if (arg == "--topic") {
      AddPatterns(options.topics, value);
    } else if (arg == "--config") {
      options.config = value;
    } else if (arg == "--format") {
      if (value != "text" && value != "jsonl" && value != "structured-jsonl" &&
          value != "csv" && value != "summary") {
        error = "invalid --format: " + value;
        return false;
      }
      options.format = value;
    } else {
      char* end = nullptr;
      const double ms = std::strtod(value.c_str(), &end);
      if (end == value.c_str() || *end != '\0' || !std::isfinite(ms)) {
        error = "invalid finite number for ";
        error.append(arg).append(": ").append(value);
        return false;
      }
      (arg == "--since-ms" ? options.since_ms : options.until_ms) = ms;
    }
  }
  if (options.paths.empty()) {
    error = "a log file or directory is required";
    return false;
  }
  return true;
}

// The gap a GAP record (talOS/events/log/format.h) marks; nullopt for any
// other record.
std::optional<talos::event::log::LogGap> RecordGap(
    const talos::launcher::MergedRecord& r) {
  return talos::event::log::GapOf(r.header, r.payload);
}

// A GAP record concerns every topic of its log, so no --topic pattern hides
// it, and the window selects it by its whole span, [start, resumed].
bool Matches(const Options& options, const talos::launcher::MergedRecord& r,
             std::int64_t base_ns) {
  if (!options.nodes.empty() &&
      std::find(options.nodes.begin(), options.nodes.end(), r.process_name()) ==
          options.nodes.end()) {
    return false;
  }
  if (const auto gap = RecordGap(r); gap.has_value()) {
    const std::int64_t low = std::min(gap->start_ns, gap->resumed_ns);
    const std::int64_t high = std::max(gap->start_ns, gap->resumed_ns);
    return ToMillis(base_ns, high) >= options.since_ms &&
           ToMillis(base_ns, low) <= options.until_ms;
  }
  if (!options.topics.empty() &&
      !std::any_of(options.topics.begin(), options.topics.end(),
                   [&](const std::string& pattern) {
                     return pattern.ends_with('*')
                                ? r.source_name().starts_with(
                                      std::string_view{pattern}.substr(
                                          0, pattern.size() - 1))
                                : r.source_name() == pattern;
                   })) {
    return false;
  }
  const double ms = ToMillis(base_ns, r.header.event_time_ns);
  return ms >= options.since_ms && ms <= options.until_ms;
}

std::string CsvString(std::string_view value) {
  if (value.find_first_of(",\"\r\n") == std::string_view::npos) {
    return std::string{value};
  }
  std::string result{"\""};
  for (const char c : value) {
    if (c == '"') result += '"';
    result += c;
  }
  result += '"';
  return result;
}

void ExportPayloadHex(std::span<const std::byte> payload) {
  constexpr char hex[] = "0123456789abcdef";
  std::cout << '"';
  for (const auto byte : payload) {
    const auto value = std::to_integer<unsigned char>(byte);
    std::cout << hex[value >> 4] << hex[value & 15];
  }
  std::cout << '"';
}

// The hardware packet topic a record carries (hardware_record.h); kNone for
// any other record and for one without a payload.
talos::launcher::HardwareRecord HardwareKind(
    const talos::launcher::MergedRecord& r) {
  if (r.source == nullptr || r.payload.empty()) {
    return talos::launcher::HardwareRecord::kNone;
  }
  return talos::launcher::HardwareRecordOf(r.source_name(),
                                           r.source->schema.name);
}

// How the hardware packets are decoded: with this build's codecs only when
// the session was recorded under this build's protocol
// (HardwareProtocolCheck), and their devices named from `names` (may be
// null).
struct HardwareDecoding {
  bool decode{true};
  const talos::launcher::DeviceNames* names{nullptr};
};

// The hardware packet topics' decoded JSON object (hardware_record.h), or
// empty for any other record and while `hardware.decode` is false.
std::string HardwareJson(const talos::launcher::MergedRecord& r,
                         const HardwareDecoding& hardware) {
  const auto kind = HardwareKind(r);
  if (!hardware.decode || kind == talos::launcher::HardwareRecord::kNone) {
    return "";
  }
  return talos::launcher::HardwareRecordJson(kind, r.payload, hardware.names);
}

// Defined below; walks bool alert fields directly from the message schema.
std::string AlertsJson(std::string_view topic,
                       const talos::schema::Identity* schema,
                       std::span<const std::byte> payload);

const char* GapCauseName(std::uint16_t cause) {
  using talos::event::log::GapCause;
  if (cause == static_cast<std::uint16_t>(GapCause::POOL_FULL)) {
    return "pool_full";
  }
  if (cause == static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE)) {
    return "record_too_large";
  }
  return "unknown";
}

// Emits exact integer-valued doubles as integers so JSON matches %.17g output
// (e.g. 15 rather than 15.0).
nlohmann::ordered_json JsonNumber(double value) {
  constexpr double kMaxExactInt = 9007199254740992.0;  // 2^53
  if (!std::isfinite(value)) return nullptr;
  if (std::trunc(value) == value && std::abs(value) <= kMaxExactInt) {
    return static_cast<std::int64_t>(value);
  }
  return value;
}

// A GAP record's `gap` member (README.md, "Filtering and exporting logs"):
// its span and what its writer dropped, times on the session baseline. A
// record without the detail payload has null loss times and zero counts.
std::string GapJson(const talos::event::log::LogGap& gap,
                    std::int64_t base_ns) {
  const auto& d = gap.detail;
  const auto ms = [base_ns](std::int64_t ns) {
    return JsonNumber(ToMillis(base_ns, ns));
  };
  const nlohmann::ordered_json j = {
      {"start_ms", ms(gap.start_ns)},
      {"end_ms", ms(gap.resumed_ns)},
      {"first_lost_ms", gap.detailed ? ms(d.first_lost_ns) : nullptr},
      {"last_lost_ms", gap.detailed ? ms(d.last_lost_ns) : nullptr},
      {"first_dispatch_index", gap.first_dispatch_index},
      {"last_dispatch_index", d.last_dispatch_index},
      {"records", d.records},
      {"bytes", d.bytes},
      {"dispatches", d.dispatches},
      {"sends", d.sends},
      {"cause", GapCauseName(d.cause)},
      {"splits_dispatch",
       (d.flags & talos::event::log::GAP_SPLITS_DISPATCH) != 0},
      {"closed_at_flush",
       (d.flags & talos::event::log::GAP_CLOSED_AT_FLUSH) != 0},
  };
  return j.dump();
}

enum class ExportMode : std::uint8_t { kCsv, kJsonl, kStructuredJsonl };

void ExportRecord(const talos::launcher::MergedRecord& r, std::int64_t base_ns,
                  ExportMode mode, const HardwareDecoding& decoding) {
  const bool json = mode != ExportMode::kCsv;
  const std::string schema = r.source == nullptr ? "" : r.source->schema.name;
  const std::string hardware = HardwareJson(r, decoding);
  const auto gap = RecordGap(r);
  std::string decoded;
  if (mode != ExportMode::kStructuredJsonl) {
    if (!schema.empty() && !r.payload.empty()) {
      decoded = talos::schema::DecodeToText(r.source->schema, r.payload);
    } else if (gap.has_value()) {
      decoded = talos::event::log::DescribeGap(*gap);
    }
  }
  const auto quote = json ? talos::introspect::QuoteJsonString : CsvString;
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  if (json) {
    std::cout << "{\"process\":" << quote(r.process_name())
              << ",\"dispatch_index\":" << r.header.dispatch_index
              << ",\"kind\":" << quote(EventKindName(r.header.kind))
              << ",\"source_id\":" << r.header.source_id
              << ",\"topic\":" << quote(r.source_name())
              << ",\"event_ms\":" << ToMillis(base_ns, r.header.event_time_ns)
              << ",\"now_ms\":" << ToMillis(base_ns, r.header.now_ns)
              << ",\"publish_ms\":"
              << ToMillis(base_ns, r.header.publish_time_ns)
              << ",\"sequence\":" << r.header.sequence
              << ",\"aux\":" << r.header.aux
              << ",\"payload_bytes\":" << r.header.payload_bytes
              << ",\"schema\":" << quote(schema) << ",\"payload_hex\":";
    ExportPayloadHex(r.payload);
    if (mode == ExportMode::kStructuredJsonl) {
      if (!schema.empty() && !r.payload.empty()) {
        const nlohmann::ordered_json decoded_json =
            talos::schema::DecodeToJson(r.source->schema, r.payload);
        std::cout << ",\"decoded\":"
                  << decoded_json.dump(
                         -1, ' ', false,
                         nlohmann::json::error_handler_t::replace);
      } else {
        std::cout << ",\"decoded\":null";
      }
    } else {
      std::cout << ",\"decoded\":" << quote(decoded);
    }
    if (const auto alerts = AlertsJson(
            r.source_name(), r.source != nullptr ? &r.source->schema : nullptr,
            r.payload);
        !alerts.empty()) {
      std::cout << ",\"alerts\":" << alerts;
    }
    if (!hardware.empty()) std::cout << ",\"hardware\":" << hardware;
    if (gap.has_value()) std::cout << ",\"gap\":" << GapJson(*gap, base_ns);
    if (decoding.decode &&
        r.source_name() == talos::hardware::kDriverStationTopic &&
        r.payload.size() == sizeof(talos::hardware::Packet)) {
      talos::hardware::Packet packet{};
      std::memcpy(&packet, r.payload.data(), sizeof(packet));
      talos::driver_station::DriverStationData ds;
      if (talos::driver_station::Decode(packet.bytes(), ds)) {
        std::cout << ",\"ds_enabled\":"
                  << ((ds.fms.flags & talos::driver_station::kEnabled) != 0
                          ? "true"
                          : "false");
      }
    }
    std::cout << "}\n";
  } else {
    std::cout << quote(r.process_name()) << ',' << r.header.dispatch_index
              << ',' << quote(EventKindName(r.header.kind)) << ','
              << r.header.source_id << ',' << quote(r.source_name()) << ','
              << ToMillis(base_ns, r.header.event_time_ns) << ','
              << ToMillis(base_ns, r.header.now_ns) << ','
              << ToMillis(base_ns, r.header.publish_time_ns) << ','
              << r.header.sequence << ',' << r.header.aux << ','
              << r.header.payload_bytes << ',' << quote(schema) << ','
              << quote(decoded) << ',' << quote(hardware) << "\r\n";
  }
}

const char* AlertLevelName(talos::introspect::naming::AlertLevel level) {
  using talos::introspect::naming::AlertLevel;
  switch (level) {
    case AlertLevel::kError:
      return "error";
    case AlertLevel::kWarning:
      return "warning";
    case AlertLevel::kInfo:
      return "info";
    case AlertLevel::kNone:
      break;
  }
  return "none";
}

// The alerts of a record of a `status` topic (NAMING.md): each bool field,
// nested ones included, whose own name ParseAlertField reads, as a JSON array
// of {name: its field path, level, active}; empty for any other record, or a
// status message with no alert field.
std::string AlertsJson(std::string_view topic,
                       const talos::schema::Identity* schema,
                       std::span<const std::byte> payload) {
  if (schema == nullptr || payload.empty() ||
      talos::introspect::naming::Role(topic) != "status") {
    return "";
  }
  nlohmann::ordered_json alerts = nlohmann::ordered_json::array();
  talos::schema::WalkFields(
      *schema, payload,
      [&alerts](const std::string& path, talos::schema::FieldKind kind,
                std::string_view token) {
        if (kind != talos::schema::FieldKind::kBool) return;
        std::string_view field{path};
        if (const auto dot = field.rfind('.'); dot != std::string_view::npos) {
          field.remove_prefix(dot + 1);
        }
        const auto alert = talos::introspect::naming::ParseAlertField(field);
        if (!alert) return;
        alerts.push_back({
            {"name", path},
            {"level", AlertLevelName(alert->level)},
            {"active", token == "true"},
        });
      });
  return alerts.empty() ? ""
                        : alerts.dump(-1, ' ', false,
                                      nlohmann::json::error_handler_t::replace);
}

// --format summary: one topic's records folded in as they stream past, so a
// session of any length takes memory in proportion to its topics and their
// fields, not its records.
class TopicSummary {
 public:
  void Add(const talos::launcher::MergedRecord& r, std::int64_t base_ns,
           const HardwareDecoding& decoding) {
    ++records_[{r.process_name(), EventKindName(r.header.kind)}];
    // A timer's record has no publication; its event time stands in.
    const std::int64_t published = r.header.publish_time_ns != 0
                                       ? r.header.publish_time_ns
                                       : r.header.event_time_ns;
    first_ms_ = std::min(first_ms_, ToMillis(base_ns, published));
    last_ms_ = std::max(last_ms_, ToMillis(base_ns, published));
    if (r.source == nullptr || r.payload.empty()) return;
    if (!r.source->schema.name.empty()) schema_ = r.source->schema.name;
    if (const auto hardware = HardwareJson(r, decoding); !hardware.empty()) {
      // Decoded, a hardware packet is read by name: its hex is no `latest`.
      hardware_ = hardware;
      latest_.clear();
      return;
    }
    if (r.source->schema.name.empty()) return;
    latest_ = talos::schema::DecodeToText(r.source->schema, r.payload);
    talos::schema::WalkFields(
        r.source->schema, r.payload,
        [this](const std::string& path, talos::schema::FieldKind kind,
               std::string_view token) { Widen(path, kind, token); });
  }

  void Print(const std::string& topic) const {
    std::printf("topic %s%s%s\n", topic.c_str(), schema_.empty() ? "" : " ",
                schema_.c_str());
    for (const auto& [key, count] : records_) {
      std::printf("  records %s %s %zu\n", key.first.c_str(),
                  key.second.c_str(), count);
    }
    std::printf("  first_ms %.3f\n  last_ms %.3f\n", first_ms_, last_ms_);
    if (!latest_.empty()) std::printf("  latest %s\n", latest_.c_str());
    if (!hardware_.empty()) std::printf("  hardware %s\n", hardware_.c_str());
    for (const auto& range : ranges_) {
      std::printf("  range %s %s %s\n", range.path.c_str(),
                  range.min_text.c_str(), range.max_text.c_str());
    }
    for (const auto& values : values_) {
      std::printf("  values %s", values.path.c_str());
      for (const auto& value : values.seen) std::printf(" %s", value.c_str());
      std::printf("\n");
    }
  }

 private:
  struct Range {
    std::string path;
    double min;
    double max;
    std::string min_text;  // As decoded, so no digit is lost in a double.
    std::string max_text;
  };

  // The names a field took, each once, in the order first seen; at most
  // its enum's count of names.
  struct Values {
    std::string path;
    std::vector<std::string> seen;
  };

  void Widen(const std::string& path, talos::schema::FieldKind kind,
             std::string_view token) {
    if (kind == talos::schema::FieldKind::kEnum) {
      See(path, std::string{token});
      return;
    }
    double value = 0;
    if (kind == talos::schema::FieldKind::kBool) {
      value = token == "true" ? 1 : 0;
    } else {
      const std::string text{token};
      char* end = nullptr;
      value = std::strtod(text.c_str(), &end);
      if (text.empty() || end != text.c_str() + text.size() ||
          std::isnan(value)) {
        return;
      }
    }
    const auto [at, added] = range_index_.try_emplace(path, ranges_.size());
    if (added) {
      ranges_.push_back(
          {path, value, value, std::string{token}, std::string{token}});
      return;
    }
    Range& range = ranges_[at->second];
    if (value < range.min) {
      range.min = value;
      range.min_text = token;
    }
    if (value > range.max) {
      range.max = value;
      range.max_text = token;
    }
  }

  // Adds `name` to the values of the field at `path`, once.
  void See(const std::string& path, const std::string& name) {
    const auto [at, added] = values_index_.try_emplace(path, values_.size());
    if (added) values_.push_back({path, {}});
    auto& seen = values_[at->second].seen;
    if (std::find(seen.begin(), seen.end(), name) == seen.end()) {
      seen.push_back(name);
    }
  }

  std::map<std::pair<std::string, std::string>, std::size_t> records_;
  double first_ms_{std::numeric_limits<double>::infinity()};
  double last_ms_{-std::numeric_limits<double>::infinity()};
  std::string schema_;
  std::string latest_;
  std::string hardware_;
  std::vector<Range> ranges_;  // In the order their fields first appeared.
  std::map<std::string, std::size_t> range_index_;
  std::vector<Values> values_;  // In the order their fields first appeared.
  std::map<std::string, std::size_t> values_index_;
};

// --format summary: one process's GAP records folded into totals, so a
// session with any number of gaps costs a fixed size per process (and so per
// log), never one entry per gap; JSONL and the text dump list each gap.
class GapSummary {
 public:
  void Add(const talos::event::log::LogGap& gap, std::int64_t base_ns) {
    ++count_;
    records_ += gap.detail.records;
    dispatches_ += gap.detail.dispatches;
    sends_ += gap.detail.sends;
    first_ms_ = std::min(
        first_ms_, ToMillis(base_ns, std::min(gap.start_ns, gap.resumed_ns)));
    last_ms_ = std::max(
        last_ms_, ToMillis(base_ns, std::max(gap.start_ns, gap.resumed_ns)));
  }

  void Print(const std::string& process) const {
    std::printf(
        "gaps %s\n  count %llu\n  records %llu\n  dispatches %llu\n"
        "  sends %llu\n  first_ms %.3f\n  last_ms %.3f\n",
        process.c_str(), static_cast<unsigned long long>(count_),
        static_cast<unsigned long long>(records_),
        static_cast<unsigned long long>(dispatches_),
        static_cast<unsigned long long>(sends_), first_ms_, last_ms_);
  }

 private:
  std::uint64_t count_{0};
  std::uint64_t records_{0};
  std::uint64_t dispatches_{0};
  std::uint64_t sends_{0};
  double first_ms_{std::numeric_limits<double>::infinity()};
  double last_ms_{-std::numeric_limits<double>::infinity()};
};

// Device names for the hardware packets: from --config, else from the config
// a session directory's manifest names, when that file can still be read
// (hardware_record.h). Without one, devices are identified by logical id only.
std::optional<talos::launcher::DeviceNames> LoadDeviceNames(
    const Options& options) {
  const std::string path =
      talos::launcher::SessionConfigPath(options.config, options.paths);
  if (path.empty()) return std::nullopt;
  std::string error;
  auto names = talos::launcher::LoadDeviceNames(path, error);
  if (!names) {
    std::fprintf(stderr,
                 "log_dump: hardware devices by id only, config %s: %s\n",
                 path.c_str(), error.c_str());
  }
  return names;
}

}  // namespace

int RunLogDump(int argc, char** argv) {
  Options options;
  std::string error;
  if (!ParseOptions(argc, argv, options, error)) {
    std::fprintf(stderr,
                 "log_dump: %s\nusage: %s [--node name[,name...]] "
                 "[--topic pattern[,pattern...]] [--since-ms ms] "
                 "[--until-ms ms] "
                 "[--format text|jsonl|structured-jsonl|csv|summary] "
                 "[--config robot.toml] "
                 "<log-file-or-dir> [more-log-files...]\n",
                 error.c_str(), argv[0]);
    return 1;
  }

  const std::vector<std::string> log_files =
      talos::launcher::LogInputFiles(options.paths);
  if (log_files.empty()) {
    std::fprintf(stderr, "log_dump: no .tlog files found\n");
    return 1;
  }

  const auto device_names = LoadDeviceNames(options);
  HardwareDecoding decoding{.names = device_names ? &*device_names : nullptr};

  // The session is streamed twice, a fixed window per log, never held: once
  // for the baseline every time is relative to (the earliest event time of
  // any record, not necessarily the first merged), the record count and
  // whether its hardware packets are of this build's protocol (by the
  // versions its bridge and manifest record, then by the codecs), warning
  // about damage and another protocol then, before any output; once to
  // print.
  using talos::launcher::MergedRecord;
  std::int64_t base_ns = 0;
  std::size_t total_count = 0;
  auto recorded = talos::launcher::RecordedProtocolVersion(options.paths);
  const std::string disagreement = recorded.Disagreement();
  if (!disagreement.empty()) {
    std::fprintf(stderr, "log_dump: %s\n", disagreement.c_str());
  }
  talos::launcher::HardwareProtocolCheck protocol{std::move(recorded)};
  std::vector<std::string> log_damage;
  if (!talos::launcher::MergeLogs(
          log_files,
          [&](const MergedRecord& r) {
            if (total_count++ == 0 || r.header.event_time_ns < base_ns) {
              base_ns = r.header.event_time_ns;
            }
            if (const auto kind = HardwareKind(r);
                kind != talos::launcher::HardwareRecord::kNone) {
              protocol.Add(
                  kind, r.source_name(),
                  r.header.kind != static_cast<std::uint16_t>(EventKind::SEND),
                  r.payload);
            }
            return true;
          },
          error, talos::launcher::MergeWarnings::kPrint, &log_damage)) {
    std::fprintf(stderr, "log_dump error: %s\n", error.c_str());
    return 1;
  }
  const std::string protocol_warning =
      protocol.foreign() ? protocol.Warning() : std::string{};
  if (protocol.foreign()) {
    std::fprintf(stderr, "log_dump: %s\n", protocol_warning.c_str());
    decoding.decode = false;
  }
  const auto print = [&](const std::function<void(const MergedRecord&)>& each) {
    if (!talos::launcher::MergeLogs(
            log_files,
            [&](const MergedRecord& r) {
              if (Matches(options, r, base_ns)) each(r);
              return true;
            },
            error, talos::launcher::MergeWarnings::kQuiet)) {
      std::fprintf(stderr, "log_dump error: %s\n", error.c_str());
      return false;
    }
    return true;
  };

  if (options.format == "summary") {
    std::map<std::string, TopicSummary, std::less<>> topics;
    std::map<std::string, GapSummary, std::less<>> gaps;  // by process
    const bool read = print([&](const MergedRecord& r) {
      if (r.header.kind == static_cast<std::uint16_t>(EventKind::EXIT)) return;
      if (const auto gap = RecordGap(r); gap.has_value()) {
        auto at = gaps.find(r.process_name());
        if (at == gaps.end()) {
          at = gaps.emplace(r.process_name(), GapSummary{}).first;
        }
        at->second.Add(*gap, base_ns);
        return;
      }
      auto at = topics.find(r.source_name());
      if (at == topics.end()) {
        at = topics.emplace(std::string{r.source_name()}, TopicSummary{}).first;
      }
      at->second.Add(r, base_ns, decoding);
    });
    if (!read) return 1;
    const char* separator = "";
    for (const auto& [topic, summary] : topics) {
      std::printf("%s", separator);
      separator = "\n";
      summary.Print(topic);
    }
    for (const auto& [process, summary] : gaps) {
      std::printf("%s", separator);
      separator = "\n";
      summary.Print(process);
    }
    return 0;
  }

  if (options.format != "text") {
    const ExportMode mode = options.format == "structured-jsonl"
                                ? ExportMode::kStructuredJsonl
                            : options.format == "jsonl" ? ExportMode::kJsonl
                                                        : ExportMode::kCsv;
    if (mode == ExportMode::kCsv) {
      std::cout
          << "process,dispatch_index,kind,source_id,topic,event_ms,now_ms,"
             "publish_ms,sequence,aux,payload_bytes,schema,decoded,"
             "hardware\r\n";
    }
    if (!print([&](const MergedRecord& r) {
          ExportRecord(r, base_ns, mode, decoding);
        })) {
      return 1;
    }
    if (mode == ExportMode::kStructuredJsonl) {
      nlohmann::ordered_json meta = {
          {"log_damage", log_damage},
          {"hardware_not_decoded", nullptr},
          {"hardware_protocol_disagreements", nlohmann::ordered_json::array()},
      };
      if (!protocol_warning.empty()) {
        constexpr std::string_view kWarnPrefix = "warning: ";
        std::string_view detail{protocol_warning};
        if (detail.starts_with(kWarnPrefix)) {
          detail.remove_prefix(kWarnPrefix.size());
        }
        meta["hardware_not_decoded"] = std::string{detail};
      }
      if (!disagreement.empty()) {
        meta["hardware_protocol_disagreements"].push_back(disagreement);
      }
      const nlohmann::ordered_json meta_line = {{"meta", std::move(meta)}};
      std::cout << meta_line.dump(-1, ' ', false,
                                  nlohmann::json::error_handler_t::replace)
                << "\n";
    }
    return 0;
  }

  std::printf("merged log dump: %zu files, %zu total records\n",
              log_files.size(), total_count);
  for (std::size_t i = 0; i < log_files.size(); ++i) {
    std::printf("  [%zu] %s\n", i, log_files[i].c_str());
  }
  // A file named alone has its own baseline; its session directory gives
  // the session's.
  std::printf(
      "times: ms after event time %lld ns, the earliest record of these "
      "logs\n",
      static_cast<long long>(base_ns));
  std::printf("\nrecords (monotonic time ordered):\n");

  std::map<std::string, std::size_t> counts_by_process;
  std::map<std::uint16_t, std::size_t> counts_by_kind;
  std::size_t matched_count = 0;

  const bool printed = print([&](const MergedRecord& r) {
    ++matched_count;
    ++counts_by_process[r.process_name()];
    ++counts_by_kind[r.header.kind];

    const auto gap = RecordGap(r);
    const bool has_source =
        !gap.has_value() &&
        r.header.kind != static_cast<std::uint16_t>(EventKind::EXIT);

    const std::string source_id =
        has_source ? std::to_string(r.header.source_id) : std::string{"-"};
    const std::string source_name =
        has_source ? std::string{r.source_name()} : std::string{"-"};

    std::printf(
        "  [%-12s] #%-6llu %-8s src=%-3s (%-16s) event=%9.3fms now=%9.3fms "
        "publish=%9.3fms seq=%-6llu aux=%-6u payload=%uB\n",
        r.process_name().c_str(),
        static_cast<unsigned long long>(r.header.dispatch_index),
        EventKindName(r.header.kind), source_id.c_str(), source_name.c_str(),
        ToMillis(base_ns, r.header.event_time_ns),
        ToMillis(base_ns, r.header.now_ns),
        ToMillis(base_ns, r.header.publish_time_ns),
        static_cast<unsigned long long>(r.header.sequence), r.header.aux,
        r.header.payload_bytes);
    // The topic's schema travels in the log (talOS/events/log/format.h), so
    // every payload decodes without the build that recorded it.
    if (r.source != nullptr && !r.source->schema.name.empty() &&
        !r.payload.empty()) {
      std::printf(
          "      %s %s\n", r.source->schema.name.c_str(),
          talos::schema::DecodeToText(r.source->schema, r.payload).c_str());
    }
    if (const auto hardware = HardwareJson(r, decoding); !hardware.empty()) {
      std::printf("      hardware %s\n", hardware.c_str());
    }
    if (gap.has_value()) {
      std::printf("      gap: %s\n",
                  talos::event::log::DescribeGap(*gap).c_str());
    }
  });
  if (!printed) return 1;

  std::printf("\nsummary: %zu records across %zu processes\n", matched_count,
              counts_by_process.size());
  for (const auto& [proc, count] : counts_by_process) {
    std::printf("  process '%s': %zu records\n", proc.c_str(), count);
  }
  for (const auto& [kind, count] : counts_by_kind) {
    std::printf("  kind '%s': %zu records\n", EventKindName(kind), count);
  }

  return 0;
}

int main(int argc, char** argv) {
  try {
    return RunLogDump(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "log_dump error: %s\n", e.what());
    return 1;
  }
}
