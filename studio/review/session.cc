#include "studio/review/session.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "studio/review/hardware_channels.h"
#include "studio/review/session_internal.h"
#include "talOS/events/log/format.h"
#include "talOS/launcher/log_merge.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/unit_suffix.h"

namespace studio::review {
namespace {

namespace fs = std::filesystem;
namespace tlog = talos::event::log;
using talos::event::EventKind;
using talos::launcher::HardwareRecord;
using talos::telemetry::Channel;
using talos::telemetry::ChannelKind;

constexpr std::uint32_t kHardwareDeviceTagShift = 16;

enum class HardwareDeviceTag : std::uint8_t {
  kMotor = 0,
  kSensor = 1,
  kDigitalInput = 2,
  kDigitalOutput = 3,
  kAnalogInput = 4,
  kEncoder = 5,
  kPwmOutput = 6,
  kLed = 7,
};

constexpr std::uint32_t HardwareDeviceKey(HardwareDeviceTag tag,
                                          std::uint16_t id) noexcept {
  return (static_cast<std::uint32_t>(tag) << kHardwareDeviceTagShift) | id;
}

template <typename Array>
bool AnyUnseenDevice(const std::unordered_set<std::uint32_t>& seen,
                     HardwareDeviceTag tag, const Array& items,
                     std::size_t count) {
  const std::size_t n = std::min(count, items.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (!seen.contains(HardwareDeviceKey(tag, items[i].id))) return true;
  }
  return false;
}

template <typename Array>
void RecordDevices(std::unordered_set<std::uint32_t>& seen,
                   HardwareDeviceTag tag, const Array& items,
                   std::size_t count) {
  const std::size_t n = std::min(count, items.size());
  for (std::size_t i = 0; i < n; ++i) {
    seen.insert(HardwareDeviceKey(tag, items[i].id));
  }
}

bool HasUnseenHardwareDevice(HardwareRecord kind,
                             const talos::launcher::HardwarePacket& packet,
                             const std::unordered_set<std::uint32_t>& seen) {
  if (kind == HardwareRecord::kState) {
    const auto& s = packet.state;
    return AnyUnseenDevice(seen, HardwareDeviceTag::kMotor, s.motors,
                           s.motor_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kSensor, s.sensors,
                           s.sensor_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kDigitalInput,
                           s.digital_inputs, s.digital_input_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kDigitalOutput,
                           s.digital_outputs, s.digital_output_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kAnalogInput,
                           s.analog_inputs, s.analog_input_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kEncoder, s.encoders,
                           s.encoder_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kPwmOutput, s.pwm_outputs,
                           s.pwm_output_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kLed, s.leds, s.led_count);
  }
  if (kind == HardwareRecord::kCommand) {
    const auto& c = packet.command;
    return AnyUnseenDevice(seen, HardwareDeviceTag::kMotor, c.motors,
                           c.count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kDigitalOutput,
                           c.digital_outputs, c.digital_output_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kPwmOutput, c.pwm_outputs,
                           c.pwm_output_count) ||
           AnyUnseenDevice(seen, HardwareDeviceTag::kLed, c.leds, c.led_count);
  }
  return false;
}

void RecordHardwareDevices(HardwareRecord kind,
                           const talos::launcher::HardwarePacket& packet,
                           std::unordered_set<std::uint32_t>& seen) {
  if (kind == HardwareRecord::kState) {
    const auto& s = packet.state;
    RecordDevices(seen, HardwareDeviceTag::kMotor, s.motors, s.motor_count);
    RecordDevices(seen, HardwareDeviceTag::kSensor, s.sensors, s.sensor_count);
    RecordDevices(seen, HardwareDeviceTag::kDigitalInput, s.digital_inputs,
                  s.digital_input_count);
    RecordDevices(seen, HardwareDeviceTag::kDigitalOutput, s.digital_outputs,
                  s.digital_output_count);
    RecordDevices(seen, HardwareDeviceTag::kAnalogInput, s.analog_inputs,
                  s.analog_input_count);
    RecordDevices(seen, HardwareDeviceTag::kEncoder, s.encoders,
                  s.encoder_count);
    RecordDevices(seen, HardwareDeviceTag::kPwmOutput, s.pwm_outputs,
                  s.pwm_output_count);
    RecordDevices(seen, HardwareDeviceTag::kLed, s.leds, s.led_count);
  } else if (kind == HardwareRecord::kCommand) {
    const auto& c = packet.command;
    RecordDevices(seen, HardwareDeviceTag::kMotor, c.motors, c.count);
    RecordDevices(seen, HardwareDeviceTag::kDigitalOutput, c.digital_outputs,
                  c.digital_output_count);
    RecordDevices(seen, HardwareDeviceTag::kPwmOutput, c.pwm_outputs,
                  c.pwm_output_count);
    RecordDevices(seen, HardwareDeviceTag::kLed, c.leds, c.led_count);
  }
}

std::size_t SessionChannelBytes(const Channel& channel) {
  std::size_t bytes = channel.name.size() + channel.unit.size();
  for (const std::string& label : channel.labels) {
    bytes += label.size();
  }
  return bytes;
}

std::size_t HardwareChannelBytes(std::string_view name, ChannelKind kind) {
  std::size_t bytes = name.size();
  if (kind != Talos::Telemetry::ChannelKind_Bool) {
    const std::size_t slash = name.rfind('/');
    const std::string_view leaf =
        slash == std::string_view::npos ? name : name.substr(slash + 1);
    bytes += talos::schema::unit_for_field(leaf).size();
  }
  return bytes;
}

// A topic as the index pass learns it.
struct TopicBuild {
  std::string name;
  Decoder decoder{Decoder::kStruct};
  HardwareRecord hardware{HardwareRecord::kNone};
  std::uint64_t schema_hash{0};
  std::vector<Channel> channels;  // struct topics
  // Indices into `channels` whose alert level is not None.
  std::vector<std::uint32_t> alert_channels;
  detail::CanonicalStream alert_stream_canon;
  detail::AlertStream alert_stream;
  detail::CanonicalStream mode_stream_canon;
  detail::ModeStream mode_stream;
  // Hardware topics: every channel name seen on the canonical stream, with its
  // kind.
  detail::CanonicalStream hardware_stream;
  std::map<std::string, ChannelKind> hardware_channels;
  std::size_t hardware_channel_bytes{0};
  bool hardware_initialized{false};
  std::unordered_set<std::uint32_t> seen_hardware_devices;
  std::unordered_set<std::string> pending_null_channels;
};

// A log file as the index pass learns it: per source id, its topic (-1 for
// none, kUnresolved before its first value record) and which value record
// kinds it holds.
constexpr std::int32_t kUnresolved = -2;
struct FileBuild {
  std::vector<std::int32_t> topic;
  std::vector<std::uint8_t> kinds;  // bit 0 SEND, bit 1 MESSAGE
  // Transient map from source_id (>= 63) to dense bit index in
  // LogFile::overflow_source_ids.
  std::unordered_map<std::uint16_t, std::size_t> overflow_bit;
};

constexpr std::size_t kMaxOverflowWordsPerFile =
    kMaxOverflowBytesPerFile / sizeof(std::uint64_t);

void RecordOverflowSource(LogFile& log_file, FileBuild& build,
                          std::size_t cp_idx, std::uint16_t source_id,
                          std::size_t& session_overflow_bytes) {
  const auto it = build.overflow_bit.find(source_id);
  std::size_t bit_idx = 0;
  if (it == build.overflow_bit.end()) {
    if (log_file.overflow_source_ids.size() >= kMaxOverflowSources) {
      log_file.overflow_capped = true;
      return;
    }
    const std::size_t next_bit = log_file.overflow_source_ids.size();
    const std::size_t needed_words =
        (next_bit + detail::kOverflowWordBits) / detail::kOverflowWordBits;
    if (needed_words > log_file.overflow_words_per_cp) {
      const std::size_t old_words = log_file.overflow_words_per_cp;
      const std::size_t new_words =
          std::min(kMaxOverflowWordsPerCheckpoint,
                   std::max(needed_words,
                            old_words == 0 ? std::size_t{1} : old_words * 2));
      const std::size_t old_cps =
          old_words == 0 ? 0 : log_file.overflow_bits.size() / old_words;
      const std::size_t target_cps = std::max(old_cps, cp_idx + 1);
      if (target_cps > kMaxOverflowWordsPerFile / new_words) {
        log_file.overflow_capped = true;
        return;
      }
      const std::size_t target_words = target_cps * new_words;
      const std::size_t old_bytes =
          log_file.overflow_bits.size() * sizeof(std::uint64_t);
      const std::size_t new_bytes = target_words * sizeof(std::uint64_t);
      if (new_bytes > old_bytes &&
          new_bytes - old_bytes >
              kMaxSessionOverflowBytes - session_overflow_bytes) {
        throw std::runtime_error("session exceeds overflow bitmap cap (" +
                                 std::to_string(kMaxSessionOverflowBytes) +
                                 " bytes)");
      }
      std::vector<std::uint64_t> grown(target_words, 0);
      for (std::size_t c = 0; c < old_cps; ++c) {
        for (std::size_t w = 0; w < old_words; ++w) {
          grown[c * new_words + w] = log_file.overflow_bits[c * old_words + w];
        }
      }
      log_file.overflow_bits = std::move(grown);
      log_file.overflow_words_per_cp = new_words;
      if (new_bytes > old_bytes) {
        session_overflow_bytes += new_bytes - old_bytes;
      }
    } else if (cp_idx + 1 >
               kMaxOverflowWordsPerFile / log_file.overflow_words_per_cp) {
      log_file.overflow_capped = true;
      return;
    }
    build.overflow_bit.emplace(source_id, next_bit);
    log_file.overflow_source_ids.push_back(source_id);
    bit_idx = next_bit;
  } else {
    bit_idx = it->second;
    if (cp_idx + 1 >
        kMaxOverflowWordsPerFile / log_file.overflow_words_per_cp) {
      log_file.overflow_capped = true;
      return;
    }
  }
  const std::size_t required_size =
      (cp_idx + 1) * log_file.overflow_words_per_cp;
  if (log_file.overflow_bits.size() < required_size) {
    const std::size_t delta_bytes =
        (required_size - log_file.overflow_bits.size()) * sizeof(std::uint64_t);
    if (delta_bytes > kMaxSessionOverflowBytes - session_overflow_bytes) {
      throw std::runtime_error("session exceeds overflow bitmap cap (" +
                               std::to_string(kMaxSessionOverflowBytes) +
                               " bytes)");
    }
    if (log_file.overflow_bits.capacity() < required_size) {
      const std::size_t doubled = log_file.overflow_bits.capacity() * 2;
      log_file.overflow_bits.reserve(
          std::min(kMaxOverflowWordsPerFile, std::max(required_size, doubled)));
    }
    log_file.overflow_bits.resize(required_size, 0);
    session_overflow_bytes += delta_bytes;
  }
  log_file.overflow_bits[cp_idx * log_file.overflow_words_per_cp +
                         (bit_idx / detail::kOverflowWordBits)] |=
      (std::uint64_t{1} << (bit_idx % detail::kOverflowWordBits));
}

void CompactLogFiles(std::vector<LogFile>& files) {
  for (LogFile& log_file : files) {
    const std::size_t used_words = (log_file.overflow_source_ids.size() +
                                    (detail::kOverflowWordBits - 1)) /
                                   detail::kOverflowWordBits;
    if (used_words > 0 && used_words < log_file.overflow_words_per_cp) {
      const std::size_t old_words = log_file.overflow_words_per_cp;
      const std::size_t cps = log_file.overflow_bits.size() / old_words;
      std::vector<std::uint64_t> compact(cps * used_words, 0);
      for (std::size_t c = 0; c < cps; ++c) {
        for (std::size_t w = 0; w < used_words; ++w) {
          compact[c * used_words + w] =
              log_file.overflow_bits[c * old_words + w];
        }
      }
      log_file.overflow_bits = std::move(compact);
      log_file.overflow_words_per_cp = used_words;
    }
    // The checkpoints grew by doubling while the file was indexed; keep
    // only one per log-file second (REQ-OPS-42).
    log_file.checkpoints.shrink_to_fit();
    log_file.overflow_bits.shrink_to_fit();
    log_file.overflow_source_ids.shrink_to_fit();
  }
}

class Indexer {
 public:
  std::vector<TopicBuild> topics;
  std::size_t total_channels{0};
  std::size_t total_channel_bytes{0};

  // The topic `source` carries, created on first sight; -1 for one that
  // holds no channel review reads, or whose schema disagrees with the one
  // the topic was first seen with. Throws std::runtime_error when adding
  // the topic would exceed kMaxSessionChannels or kMaxSessionChannelBytes
  // across the session.
  std::int32_t Resolve(const talos::event::Registration& source,
                       const std::string& path) {
    const auto& schema = source.schema;
    if (schema.name.empty() || schema.name == talos::schema::kBytesName) {
      return -1;
    }
    const auto found = by_name_.find(source.name);
    if (found != by_name_.end()) {
      if (found->second >= 0 &&
          topics[static_cast<std::size_t>(found->second)].schema_hash !=
              schema.hash) {
        std::cerr << "studio_review: " << path << " records " << source.name
                  << " as " << schema.name
                  << ", another log as another type; its records are "
                     "skipped\n";
        return -1;
      }
      return found->second;
    }
    TopicBuild topic;
    topic.name = source.name;
    topic.schema_hash = schema.hash;
    topic.hardware =
        talos::launcher::HardwareRecordOf(source.name, schema.name);
    std::int32_t index = -1;
    bool resolved = false;
    try {
      if (topic.hardware == HardwareRecord::kDriverStation) {
        topic.decoder = Decoder::kDriverStation;
        topic.channels = talos::telemetry::DriverStationChannels();
      } else if (topic.hardware != HardwareRecord::kNone) {
        topic.decoder = Decoder::kHardware;
      } else if (schema.name == talos::schema::kPacketName ||
                 schema.bfbs.empty()) {
        topic.decoder = Decoder::kStruct;  // nothing to decode
      } else if (const auto inner = talos::schema::EnvelopeInner(schema.name);
                 !inner.empty()) {
        topic.channels =
            talos::telemetry::EnvelopeChannels(source.name, inner, schema.bfbs);
      } else {
        topic.channels = talos::telemetry::FlattenTopic(
            source.name, schema.name, schema.bfbs);
      }
      resolved = topic.decoder == Decoder::kHardware || !topic.channels.empty();
    } catch (const std::exception& e) {
      std::cerr << "studio_review: " << source.name << " in " << path
                << " is not reviewed: " << e.what() << '\n';
    }
    if (resolved) {
      if (topics.size() >= kMaxSessionChannels ||
          topic.channels.size() > kMaxSessionChannels - total_channels) {
        throw std::runtime_error("session exceeds channel cap (" +
                                 std::to_string(kMaxSessionChannels) +
                                 ") at topic " + source.name);
      }
      std::size_t topic_bytes = 0;
      for (const Channel& ch : topic.channels) {
        const std::size_t ch_bytes = SessionChannelBytes(ch);
        if (ch_bytes >
            kMaxSessionChannelBytes - total_channel_bytes - topic_bytes) {
          throw std::runtime_error("session exceeds channel byte cap (" +
                                   std::to_string(kMaxSessionChannelBytes) +
                                   ") at topic " + source.name);
        }
        topic_bytes += ch_bytes;
      }
      total_channels += topic.channels.size();
      total_channel_bytes += topic_bytes;
      for (std::uint32_t c = 0; c < topic.channels.size(); ++c) {
        if (topic.channels[c].alert != Talos::Telemetry::AlertLevel_None) {
          topic.alert_channels.push_back(c);
        }
      }
      index = static_cast<std::int32_t>(topics.size());
      topics.push_back(std::move(topic));
    }
    by_name_.emplace(source.name, index);
    return index;
  }

 private:
  std::unordered_map<std::string, std::int32_t> by_name_;
};

// A hardware topic's channels are what its canonical stream's packets hold:
// re-flattened only on first packet, while any previously-null channel is still
// pending, or when an unseen device id appears.
void IngestHardwareRecord(TopicBuild& topic, Indexer& indexer,
                          const std::vector<LogFile>& files, std::size_t file,
                          bool is_send, std::span<const std::byte> payload,
                          const talos::launcher::HardwarePacket* decoded_hw,
                          std::vector<HardwareSample>& samples) {
  const detail::StreamAction action = detail::SelectCanonicalStream(
      topic.hardware_stream, files, file, is_send);
  if (action == detail::StreamAction::kSkip) return;
  if (action == detail::StreamAction::kReset) {
    indexer.total_channels -= topic.hardware_channels.size();
    indexer.total_channel_bytes -= topic.hardware_channel_bytes;
    topic.hardware_channels.clear();
    topic.hardware_channel_bytes = 0;
    topic.seen_hardware_devices.clear();
    topic.pending_null_channels.clear();
    topic.hardware_initialized = false;
  }
  const bool needs_flatten =
      !topic.hardware_initialized || !topic.pending_null_channels.empty() ||
      decoded_hw == nullptr ||
      HasUnseenHardwareDevice(topic.hardware, *decoded_hw,
                              topic.seen_hardware_devices);
  if (!needs_flatten) return;
  if (decoded_hw != nullptr) {
    FlattenHardwarePacket(topic.name, topic.hardware, *decoded_hw, samples);
  } else {
    FlattenHardware(topic.name, topic.hardware, payload, samples);
  }
  if (samples.empty()) return;
  topic.hardware_initialized = true;
  if (decoded_hw != nullptr) {
    RecordHardwareDevices(topic.hardware, *decoded_hw,
                          topic.seen_hardware_devices);
  }
  for (const HardwareSample& sample : samples) {
    if (sample.null) {
      if (!topic.hardware_channels.contains(sample.name) &&
          topic.pending_null_channels.size() <
              talos::telemetry::kMaxTopicChannels) {
        topic.pending_null_channels.insert(sample.name);
      }
      continue;
    }
    topic.pending_null_channels.erase(sample.name);
    if (topic.hardware_channels.contains(sample.name)) continue;
    const std::size_t ch_bytes = HardwareChannelBytes(sample.name, sample.kind);
    if (topic.hardware_channels.size() >= talos::telemetry::kMaxTopicChannels) {
      throw std::runtime_error(
          "topic " + topic.name + " exceeds channel cap (" +
          std::to_string(talos::telemetry::kMaxTopicChannels) + ")");
    }
    if (indexer.total_channels >= kMaxSessionChannels) {
      throw std::runtime_error("session exceeds channel cap (" +
                               std::to_string(kMaxSessionChannels) +
                               ") at topic " + topic.name);
    }
    if (ch_bytes > kMaxSessionChannelBytes - indexer.total_channel_bytes) {
      throw std::runtime_error("session exceeds channel byte cap (" +
                               std::to_string(kMaxSessionChannelBytes) +
                               ") at topic " + topic.name);
    }
    topic.hardware_channels.emplace(sample.name, sample.kind);
    topic.hardware_channel_bytes += ch_bytes;
    ++indexer.total_channels;
    indexer.total_channel_bytes += ch_bytes;
  }
}

// Finalizes topics from the index pass, selecting each topic's canonical
// process (sender if any, else lexicographically first reader path) and sorting
// topics by name. Returns the parallel mapping from sorted topic index to
// `indexer.topics` index.
std::vector<std::size_t> BuildSortedTopics(
    Indexer& indexer, const std::vector<FileBuild>& builds,
    const std::vector<LogFile>& files, bool foreign_protocol,
    std::vector<Topic>& out_topics,
    std::vector<std::unordered_map<std::string, std::uint32_t>>&
        out_hardware_index,
    std::unordered_map<std::string, ChannelRef>& out_by_name) {
  std::vector<std::size_t> topic_build_index;
  for (std::size_t t = 0; t < indexer.topics.size(); ++t) {
    TopicBuild& build = indexer.topics[t];
    std::optional<std::size_t> sender;
    std::optional<std::size_t> receiver;
    for (std::size_t f = 0; f < builds.size(); ++f) {
      const FileBuild& file_build = builds[f];
      for (std::size_t id = 0; id < file_build.topic.size(); ++id) {
        if (file_build.topic[id] != static_cast<std::int32_t>(t)) continue;
        if ((file_build.kinds[id] & detail::kSendKindBit) != 0 && !sender) {
          sender = f;
        }
        // The reader whose log path sorts first, as RecordedSession orders
        // logs: not the first in merge order, which depends on record times.
        if ((file_build.kinds[id] & detail::kMessageKindBit) != 0 &&
            (!receiver || files[f].path < files[*receiver].path)) {
          receiver = f;
        }
      }
    }
    if (!sender && !receiver) continue;
    if (foreign_protocol && build.hardware != HardwareRecord::kNone) {
      continue;
    }
    Topic topic;
    topic.name = build.name;
    topic.decoder = build.decoder;
    topic.hardware = build.hardware;
    topic.kind = sender ? EventKind::SEND : EventKind::MESSAGE;
    topic.process = files[sender ? *sender : *receiver].process;
    const std::uint8_t want_kind =
        sender ? detail::kSendKindBit : detail::kMessageKindBit;
    for (std::size_t f = 0; f < builds.size(); ++f) {
      if (files[f].process != topic.process) continue;
      const FileBuild& file_build = builds[f];
      for (std::size_t id = 0; id < file_build.topic.size(); ++id) {
        if (file_build.topic[id] == static_cast<std::int32_t>(t) &&
            (file_build.kinds[id] & want_kind) != 0) {
          topic.sources.push_back({f, static_cast<std::uint16_t>(id)});
        }
      }
    }
    std::unordered_map<std::string, std::uint32_t> hardware_index;
    if (build.decoder == Decoder::kHardware) {
      for (const auto& [name, kind] : build.hardware_channels) {
        Channel channel;
        channel.name = name;
        const std::string_view leaf =
            std::string_view{name}.substr(name.rfind('/') + 1);
        if (kind != Talos::Telemetry::ChannelKind_Bool) {
          channel.unit = std::string{talos::schema::unit_for_field(leaf)};
        }
        channel.kind = kind;
        hardware_index.emplace(
            name, static_cast<std::uint32_t>(topic.channels.size()));
        topic.channels.push_back(std::move(channel));
      }
    } else {
      topic.channels = std::move(build.channels);
    }
    // A hardware topic none of whose packets decoded has nothing to serve.
    if (topic.channels.empty()) continue;
    out_topics.push_back(std::move(topic));
    out_hardware_index.push_back(std::move(hardware_index));
    topic_build_index.push_back(t);
  }
  // Topics by name, so channels.json lists them in a stable order.
  std::vector<std::size_t> order(out_topics.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return out_topics[a].name < out_topics[b].name;
  });
  std::vector<Topic> topics;
  std::vector<std::unordered_map<std::string, std::uint32_t>> hardware_index;
  std::vector<std::size_t> sorted_build_index;
  topics.reserve(order.size());
  hardware_index.reserve(order.size());
  sorted_build_index.reserve(order.size());
  for (const std::size_t i : order) {
    topics.push_back(std::move(out_topics[i]));
    hardware_index.push_back(std::move(out_hardware_index[i]));
    sorted_build_index.push_back(topic_build_index[i]);
  }
  out_topics = std::move(topics);
  out_hardware_index = std::move(hardware_index);
  for (std::uint32_t t = 0; t < out_topics.size(); ++t) {
    const auto& channels = out_topics[t].channels;
    for (std::uint32_t c = 0; c < channels.size(); ++c) {
      out_by_name.emplace(channels[c].name, ChannelRef{t, c});
    }
  }
  return sorted_build_index;
}

}  // namespace

std::optional<std::size_t> LogFile::OverflowBit(std::uint16_t source_id) const {
  if (source_id < detail::kInlineSourceBits || overflow_source_ids.empty()) {
    return std::nullopt;
  }
  const auto it = std::find(overflow_source_ids.begin(),
                            overflow_source_ids.end(), source_id);
  if (it == overflow_source_ids.end()) return std::nullopt;
  return static_cast<std::size_t>(it - overflow_source_ids.begin());
}

bool LogFile::HasSource(std::size_t cp_idx, std::uint16_t source_id,
                        std::optional<std::size_t> overflow_bit) const {
  const std::uint64_t mask = checkpoints[cp_idx].sources;
  if (source_id < detail::kInlineSourceBits) {
    return (mask & (std::uint64_t{1} << source_id)) != 0;
  }
  if ((mask & detail::kOverflowFallbackBit) == 0) return false;
  if (!overflow_bit) return overflow_capped;
  if (overflow_words_per_cp == 0) return true;
  const std::size_t word_idx = cp_idx * overflow_words_per_cp +
                               (*overflow_bit / detail::kOverflowWordBits);
  if (word_idx >= overflow_bits.size()) return true;
  return (overflow_bits[word_idx] &
          (std::uint64_t{1} << (*overflow_bit % detail::kOverflowWordBits))) !=
         0;
}

std::unique_ptr<Session> Session::Open(const fs::path& dir) {
  const std::vector<std::string> paths = detail::SessionLogFiles(dir);
  if (paths.empty()) {
    throw std::runtime_error("no .tlog files in " + dir.string());
  }
  const detail::SessionManifestMetadata manifest =
      detail::LoadSessionManifest(dir);
  talos::launcher::HardwareProtocolCheck protocol =
      detail::BuildHardwareProtocolCheck(dir, paths,
                                         manifest.hardware_protocol_version);

  std::unique_ptr<Session> session{new Session};
  Indexer indexer;
  std::vector<FileBuild> builds;
  std::unordered_map<const talos::launcher::MergedLog*, std::size_t> file_of;
  const talos::launcher::MergedLog* last_log = nullptr;
  std::size_t file = 0;
  std::size_t session_overflow_bytes = 0;
  bool any = false;
  std::vector<HardwareSample> samples;

  const auto visit = [&](const talos::launcher::MergedRecord& r) {
    const auto* merged = r.log.get();
    if (merged != last_log) {
      const auto [it, inserted] =
          file_of.emplace(merged, session->files_.size());
      if (inserted) {
        session->files_.push_back({merged->path, merged->process_name, {}});
        builds.emplace_back();
      }
      last_log = merged;
      file = it->second;
    }
    LogFile& log_file = session->files_[file];
    if (const auto gap = tlog::GapOf(r.header, r.payload)) {
      // No checkpoint and no value: only its span, in the bounds too.
      session->gaps_.push_back(
          {gap->start_ns, gap->resumed_ns, gap->detail.records,
           gap->detail.dispatches, gap->detail.sends,
           static_cast<std::uint32_t>(file),
           (gap->detail.flags & tlog::GAP_CLOSED_AT_FLUSH) != 0});
      const std::int64_t low = std::min(gap->start_ns, gap->resumed_ns);
      const std::int64_t high = std::max(gap->start_ns, gap->resumed_ns);
      if (!any || low < session->start_ns_) session->start_ns_ = low;
      if (!any || high > session->end_ns_) session->end_ns_ = high;
      any = true;
      return true;
    }
    const std::int64_t event_ns = r.header.event_time_ns;
    const std::int64_t second = detail::FloorSecond(event_ns);
    if (log_file.checkpoints.empty() ||
        second > log_file.checkpoints.back().second) {
      log_file.checkpoints.push_back({second, r.offset, 0});
    }
    if (!any || event_ns < session->start_ns_) session->start_ns_ = event_ns;
    if (!any || event_ns > session->end_ns_) session->end_ns_ = event_ns;
    any = true;
    if (r.header.kind == static_cast<std::uint16_t>(EventKind::EXIT)) {
      return true;
    }
    if (!detail::IsValueRecord(r.header)) return true;
    const std::size_t cp_idx = log_file.checkpoints.size() - 1;
    const std::int64_t cp_second = log_file.checkpoints[cp_idx].second;
    const std::int64_t publish_second =
        detail::FloorSecond(r.header.publish_time_ns);
    if (cp_second > publish_second) {
      log_file.max_lead_s =
          std::max(log_file.max_lead_s, cp_second - publish_second);
    } else if (publish_second > cp_second) {
      log_file.max_lag_s =
          std::max(log_file.max_lag_s, publish_second - cp_second);
    }
    if (r.source == nullptr || r.payload.empty()) return true;
    FileBuild& build = builds[file];
    const std::uint16_t id = r.header.source_id;
    if (id >= build.topic.size()) {
      build.topic.resize(id + 1u, kUnresolved);
      build.kinds.resize(id + 1u, 0);
    }
    if (build.topic[id] == kUnresolved) {
      build.topic[id] = indexer.Resolve(*r.source, merged->path);
    }
    const talos::launcher::HardwarePacket* decoded_hw = nullptr;
    if (const auto kind = talos::launcher::HardwareRecordOf(
            r.source->name, r.source->schema.name);
        kind != HardwareRecord::kNone) {
      decoded_hw = protocol.Add(
          kind, r.source->name,
          r.header.kind != static_cast<std::uint16_t>(EventKind::SEND),
          r.payload);
    }
    if (build.topic[id] < 0) return true;
    log_file.checkpoints[cp_idx].sources |= detail::SourceBit(id);
    if (id >= detail::kInlineSourceBits) {
      RecordOverflowSource(log_file, build, cp_idx, id, session_overflow_bytes);
    }
    const bool is_send =
        r.header.kind == static_cast<std::uint16_t>(EventKind::SEND);
    build.kinds[id] |= is_send ? detail::kSendKindBit : detail::kMessageKindBit;
    const auto topic_idx = static_cast<std::size_t>(build.topic[id]);
    TopicBuild& topic = indexer.topics[topic_idx];
    // Never decode foreign-protocol hardware or Driver Station packets
    // (REQ-OPS-51).
    if (topic.decoder == Decoder::kHardware) {
      if (!protocol.foreign()) {
        IngestHardwareRecord(topic, indexer, session->files_, file, is_send,
                             r.payload, decoded_hw, samples);
      }
    } else if (topic.decoder == Decoder::kDriverStation) {
      if (!protocol.foreign()) {
        detail::IngestModeRecord(topic.mode_stream_canon, topic.mode_stream,
                                 session->files_, file, is_send,
                                 r.header.publish_time_ns, r.payload);
      }
    } else if (topic.decoder == Decoder::kStruct &&
               !topic.alert_channels.empty()) {
      detail::IngestAlertRecord(topic.alert_stream_canon, topic.alert_stream,
                                session->files_, file, is_send,
                                r.header.publish_time_ns, topic.channels,
                                topic.alert_channels, r.payload);
    }
    return true;
  };
  std::string error;
  if (!talos::launcher::MergeLogs(paths, visit, error)) {
    throw std::runtime_error(error);
  }
  if (!any) throw std::runtime_error("no records in " + dir.string());
  CompactLogFiles(session->files_);
  std::stable_sort(session->gaps_.begin(), session->gaps_.end(),
                   [&files = session->files_](const Gap& a, const Gap& b) {
                     if (a.start_ns != b.start_ns) {
                       return a.start_ns < b.start_ns;
                     }
                     return files[a.file].process < files[b.file].process;
                   });
  session->gaps_.shrink_to_fit();
  if (protocol.foreign()) {
    constexpr std::string_view kWarning = "warning: ";
    session->hardware_not_decoded_ = protocol.Warning().substr(kWarning.size());
    std::cerr << "studio_review: " << dir.string() << ": "
              << session->hardware_not_decoded_ << '\n';
  }

  const std::vector<std::size_t> sorted_build_index = BuildSortedTopics(
      indexer, builds, session->files_, protocol.foreign(), session->topics_,
      session->hardware_index_, session->by_name_);

  // Finalize timeline modes and alerts from each topic's canonical stream.
  std::vector<AlertInterval> combined_alerts;
  for (std::uint32_t t = 0; t < session->topics_.size(); ++t) {
    const Topic& topic = session->topics_[t];
    const bool is_send = topic.kind == EventKind::SEND;
    const std::size_t build_idx = sorted_build_index[t];
    TopicBuild& build = indexer.topics[build_idx];
    if (!protocol.foreign() && topic.decoder == Decoder::kDriverStation) {
      if (build.mode_stream_canon.file.has_value() &&
          build.mode_stream_canon.is_send == is_send &&
          session->files_[*build.mode_stream_canon.file].process ==
              topic.process) {
        detail::FinalizeModes(build.mode_stream, session->end_ns_,
                              session->modes_, session->modes_dropped_);
      }
    } else if (topic.decoder == Decoder::kStruct) {
      if (build.alert_stream_canon.file.has_value() &&
          build.alert_stream_canon.is_send == is_send &&
          session->files_[*build.alert_stream_canon.file].process ==
              topic.process) {
        detail::AppendTopicAlerts(build.alert_stream, build.alert_channels, t,
                                  session->end_ns_, session->topics_,
                                  combined_alerts, session->alerts_dropped_);
      }
    }
  }
  detail::SortAlerts(session->topics_, combined_alerts);
  session->alerts_ = std::move(combined_alerts);
  session->alerts_.shrink_to_fit();

  session->origin_wall_ns_ = detail::ComputeOriginWallNs(session->files_);
  detail::ApplySessionManifest(dir, manifest, session->origin_wall_ns_,
                               session->runs_, session->runs_dropped_,
                               session->pose_topic_);
  return session;
}

std::optional<ChannelRef> Session::Find(std::string_view name) const {
  const auto it = by_name_.find(std::string{name});
  if (it == by_name_.end()) return std::nullopt;
  return it->second;
}

std::size_t Session::log_seconds() const {
  std::size_t seconds = 0;
  for (const LogFile& file : files_) seconds += file.checkpoints.size();
  return seconds;
}

std::size_t Session::index_bytes() const {
  // Capacity, not size: the heap the index holds, which is what REQ-OPS-42
  // bounds.
  std::size_t bytes = gaps_.capacity() * sizeof(Gap);
  for (const LogFile& file : files_) {
    bytes += file.checkpoints.capacity() * sizeof(Checkpoint) +
             file.overflow_bits.capacity() * sizeof(std::uint64_t) +
             file.overflow_source_ids.capacity() * sizeof(std::uint16_t);
  }
  return bytes;
}

}  // namespace studio::review
