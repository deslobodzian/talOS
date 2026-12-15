#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/manifest.h"
#include "talOS/events/session_manifest.h"
#include "talOS/hardware/config.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/hardware_record_internal.h"
#include "talOS/protocol/types.h"
#include "talOS/schema/field_path.h"

namespace talos::launcher {
namespace {

// What the log tools read of `<session>/manifest.json` (session.cc
// SessionManifest::ToJson, read by event::session_manifest::Parse); nothing
// when it is missing or not JSON.
event::session_manifest::Fields ManifestFields(
    const std::filesystem::path& session) {
  const std::optional<std::string> text =
      event::session_manifest::ReadText(session);
  if (!text) return {};
  try {
    return event::session_manifest::Parse(*text);
  } catch (const event::session_manifest::ManifestError&) {
    return {};
  }
}

// A manifest's hardware_protocol_version: nullopt when it has none, or a
// value that is not a version (an integer from 1 to 65535).
std::optional<std::uint16_t> ManifestProtocolVersion(
    const event::session_manifest::Fields& manifest) {
  const auto& value = manifest.hardware_protocol_version;
  if (!value || *value < 1 || *value > 0xFFFF) return std::nullopt;
  return static_cast<std::uint16_t>(*value);
}

// How far into a log FirstBridgeStatusVersion looks, in record event time
// from its first record. The bridge logs a /hw/status SEND on its first pass
// and every 20 ms after (HardwareNode::kStatusPeriodUs), so each of its log
// segments holds one within its first 20 ms unless the bridge stalled; a
// bridge from before it logged its statuses holds none, and costs this much
// of each segment, not the whole log.
constexpr std::int64_t kBridgeStatusSearchNs = 1'000'000'000;

constexpr std::string_view kProtocolVersionField = "protocol_version_id";

bool IsIntegerScalar(reflection::BaseType type) {
  using reflection::BaseType;
  switch (type) {
    case BaseType::Byte:
    case BaseType::UByte:
    case BaseType::Short:
    case BaseType::UShort:
    case BaseType::Int:
    case BaseType::UInt:
    case BaseType::Long:
    case BaseType::ULong:
      return true;
    default:
      return false;
  }
}

// The protocol_version_id of the first /hw/status SEND in the log at `path`,
// when its manifest registers /hw/status as a sender whose verified .bfbs
// schema carries an integer scalar `protocol_version_id` field (and, with
// `session`, its header has that session id) and the SEND is within
// kBridgeStatusSearchNs of the log's first record; nullopt otherwise, and
// for a log that will not open. Reads records only of a log that registers
// such a sender, and only to that record or that bound.
std::optional<std::uint16_t> FirstBridgeStatusVersion(
    const std::string& path, std::optional<std::uint64_t> session) {
  try {
    event::log::WindowedLogReader reader{path};
    if (session && reader.session_id() != *session) return std::nullopt;
    std::optional<std::uint16_t> id;
    std::optional<ProtocolVersionField> version_field;
    for (const auto& source : reader.manifest()) {
      if (source.kind == event::SourceKind::SENDER &&
          source.name == ::bridge::topics::kStatus) {
        version_field = ResolveProtocolVersionField(
            source.schema.bfbs, source.schema.name, source.message_bytes);
        if (version_field) id = source.id;
        break;
      }
    }
    if (!id || !version_field) return std::nullopt;
    event::log::LogReader::Record record;
    std::optional<std::int64_t> first_ns;
    while (reader.next(record)) {
      if (!first_ns) first_ns = record.header.event_time_ns;
      if (record.header.event_time_ns > *first_ns &&
          static_cast<std::uint64_t>(record.header.event_time_ns) -
                  static_cast<std::uint64_t>(*first_ns) >
              static_cast<std::uint64_t>(kBridgeStatusSearchNs)) {
        return std::nullopt;
      }
      if (record.header.source_id != *id ||
          record.header.kind !=
              static_cast<std::uint16_t>(event::EventKind::SEND)) {
        continue;
      }
      return ReadProtocolVersion(*version_field, record.payload);
    }
  } catch (const std::exception&) {
    // An unreadable bridge log records no version: the manifest's is used.
    return std::nullopt;
  }
  return std::nullopt;
}

}  // namespace

std::optional<std::uint64_t> LogSessionId(const std::filesystem::path& path) {
  std::ifstream stream{path, std::ios::binary};
  event::log::FileHeader header{};
  if (!stream.read(reinterpret_cast<char*>(&header), sizeof header) ||
      std::memcmp(header.magic, event::log::FILE_MAGIC, sizeof header.magic) !=
          0) {
    return std::nullopt;
  }
  return header.session_id;
}

std::optional<ProtocolVersionField> ResolveProtocolVersionField(
    std::string_view bfbs, std::string_view schema_name,
    std::size_t message_bytes) {
  if (bfbs.empty() || schema_name.empty()) return std::nullopt;
  const reflection::Schema* schema = schema::VerifySchema(bfbs);
  if (schema == nullptr || schema->objects() == nullptr) return std::nullopt;
  const reflection::Object* root = nullptr;
  for (const auto* object : *schema->objects()) {
    if (object != nullptr && object->name() != nullptr &&
        object->name()->string_view() == schema_name) {
      root = object;
      break;
    }
  }
  if (root == nullptr || !root->is_struct() || root->bytesize() <= 0) {
    return std::nullopt;
  }
  const auto struct_bytes = static_cast<std::size_t>(root->bytesize());
  if (message_bytes != 0 && message_bytes != struct_bytes) return std::nullopt;
  const std::size_t expected_bytes =
      message_bytes != 0 ? message_bytes : struct_bytes;
  schema::ResolvedField resolved;
  try {
    resolved = schema::ResolveField(*schema, *root, kProtocolVersionField,
                                    ::bridge::topics::kStatus);
  } catch (const std::invalid_argument&) {
    return std::nullopt;
  }
  if (!IsIntegerScalar(resolved.base_type) || resolved.size == 0) {
    return std::nullopt;
  }
  if (resolved.offset > expected_bytes ||
      resolved.size > expected_bytes - resolved.offset) {
    return std::nullopt;
  }
  return ProtocolVersionField{
      .offset = resolved.offset,
      .size = resolved.size,
      .message_bytes = expected_bytes,
      .base_type = static_cast<std::uint8_t>(resolved.base_type)};
}

std::optional<std::uint16_t> ReadProtocolVersion(
    const ProtocolVersionField& field, std::span<const std::byte> payload) {
  const auto base_type = static_cast<reflection::BaseType>(field.base_type);
  if (!IsIntegerScalar(base_type) || field.size == 0 ||
      field.size != schema::ScalarSize(base_type) ||
      payload.size() != field.message_bytes || field.offset > payload.size() ||
      field.size > payload.size() - field.offset) {
    return std::nullopt;
  }
  const std::int64_t raw =
      schema::ReadInt64(base_type, payload.data() + field.offset);
  if (base_type == reflection::BaseType::ULong &&
      static_cast<std::uint64_t>(raw) > 0xFFFFu) {
    return std::nullopt;
  }
  if (raw < 1 || raw > 0xFFFF) return std::nullopt;
  return static_cast<std::uint16_t>(raw);
}

std::string SessionConfigPath(const std::string& config,
                              const std::vector<std::string>& inputs) {
  std::string path = config;
  if (path.empty()) {
    for (const auto& input : inputs) {
      std::error_code ec;
      if (!std::filesystem::is_directory(input, ec)) continue;
      path = ManifestFields(input).config_path.value_or("");
      if (!path.empty()) break;
    }
    if (path.empty()) return path;
  }
  const char* base = std::getenv("BUILD_WORKING_DIRECTORY");
  if (std::filesystem::path{path}.is_absolute() || base == nullptr ||
      *base == '\0') {
    return path;
  }
  return (std::filesystem::path{base} / path).string();
}

std::optional<DeviceNames> LoadDeviceNames(const std::string& path,
                                           std::string& error) {
  try {
    return DeviceNames::FromConfig(config::ParseRobotConfig(path).hardware);
  } catch (const std::exception& e) {
    error = e.what();
    return std::nullopt;
  }
}

DeviceNames DeviceNames::FromConfig(const hardware::Config& config) {
  DeviceNames names;
  hardware::Config commissioned = config;
  commissioned.commissioned = true;
  names.config_id = hardware::ConfigurationId(config);
  names.commissioned_config_id = hardware::ConfigurationId(commissioned);
  const auto add = [](auto& map, const auto& devices) {
    for (const auto& device : devices) map[device.id] = device.name;
  };
  add(names.motors, config.motors);
  add(names.sensors, config.sensors);
  add(names.digital_inputs, config.digital_inputs);
  add(names.digital_outputs, config.digital_outputs);
  add(names.analog_inputs, config.analog_inputs);
  add(names.encoders, config.encoders);
  add(names.pwm_outputs, config.pwm_outputs);
  add(names.leds, config.leds);
  const hardware::CanBusList buses = hardware::CanBuses(config);
  for (std::size_t i = 0; i < buses.count; ++i) {
    names.can_buses.emplace_back(buses.names[i]);
  }
  return names;
}

std::optional<std::uint16_t> RecordedProtocol::version() const {
  if (bridge.size() == 1) return bridge.front();
  if (bridge.empty()) return manifest;
  return std::nullopt;
}

bool RecordedProtocol::refused() const {
  const auto recorded = version();
  return bridge.size() > 1 ||
         (recorded && *recorded != protocol::kProtocolVersion);
}

std::string RecordedProtocol::Refusal() const {
  if (!refused()) return "";
  const std::string build = std::to_string(protocol::kProtocolVersion);
  if (bridge.size() > 1) {
    std::string versions;
    for (std::size_t i = 0; i < bridge.size(); ++i) {
      if (i != 0) versions += i + 1 == bridge.size() ? " and " : ", ";
      versions += std::to_string(bridge[i]);
    }
    return "recorded under hardware protocols " + versions +
           " by bridge runs of different builds (/hw/status "
           "protocol_version_id); this build's is " +
           build;
  }
  // refused() with at most one bridge version: version() holds the one that
  // differs from this build's.
  return "recorded under hardware protocol " +
         std::to_string(version().value_or(0)) + "; this build's is " + build +
         (bridge.empty() ? " (manifest.json hardware_protocol_version)"
                         : " (/hw/status protocol_version_id, the bridge's)");
}

std::string RecordedProtocol::Disagreement() const {
  if (bridge.size() != 1 || !manifest || *manifest == bridge.front()) {
    return "";
  }
  return "warning: the session's bridge recorded hardware protocol " +
         std::to_string(bridge.front()) +
         " (/hw/status protocol_version_id), its launcher " +
         std::to_string(*manifest) +
         " (manifest.json hardware_protocol_version): read under the "
         "bridge's";
}

RecordedProtocol RecordedProtocolVersion(
    const std::vector<std::string>& inputs) {
  for (const auto& input : inputs) {
    try {
      RecordedProtocol found;
      std::vector<std::string> logs;
      std::optional<std::uint64_t> session;
      std::error_code ec;
      if (std::filesystem::is_directory(input, ec)) {
        found.manifest = ManifestProtocolVersion(ManifestFields(input));
        logs = event::log::FindLogFiles(input);
      } else {
        // A log named alone: with its session when the manifest beside it is
        // that log's session's, else alone.
        const std::filesystem::path file{input};
        const std::filesystem::path dir = file.has_parent_path()
                                              ? file.parent_path()
                                              : std::filesystem::path{"."};
        const event::session_manifest::Fields manifest = ManifestFields(dir);
        session = LogSessionId(file);
        if (manifest.session_id && manifest.session_id == session) {
          found.manifest = ManifestProtocolVersion(manifest);
          logs = event::log::FindLogFiles(dir.string());
        } else {
          logs = {input};
          session.reset();
        }
      }
      for (const auto& log : logs) {
        const auto version = FirstBridgeStatusVersion(log, session);
        if (version && std::find(found.bridge.begin(), found.bridge.end(),
                                 *version) == found.bridge.end()) {
          found.bridge.push_back(*version);
        }
      }
      if (found.manifest || !found.bridge.empty()) return found;
    } catch (const std::exception&) {
      continue;
    }
  }
  return {};
}

HardwareProtocolCheck::HardwareProtocolCheck(RecordedProtocol recorded)
    : recorded_{std::move(recorded)} {}

const HardwarePacket* HardwareProtocolCheck::Add(
    HardwareRecord kind, std::string_view topic, bool reader_copy,
    std::span<const std::byte> payload) {
  if (recorded_.refused()) return nullptr;
  if (!reader_copy) {
    if (!sent_.contains(topic)) sent_.emplace(topic);
  } else if (sent_.contains(topic)) {
    return nullptr;
  }
  ++packets_;
  std::string why = detail::DecodeHardwareRecord(kind, payload, scratch_);
  if (why.empty()) return &scratch_;
  if (rejected_++ == 0) {
    first_topic_ = topic;
    first_why_ = std::move(why);
  }
  return nullptr;
}

std::string HardwareProtocolCheck::Warning() const {
  if (!foreign()) return "";
  const std::string build = std::to_string(protocol::kProtocolVersion);
  const std::string prefix = "warning: hardware packets not decoded: ";
  if (recorded_.refused()) return prefix + recorded_.Refusal();
  const std::string rejected =
      "this build's codecs reject " + std::to_string(rejected_) + " of the " +
      std::to_string(packets_) + " tried, the first on " + first_topic_ + ": " +
      first_why_;
  if (recorded_.version()) {
    const bool bridge = !recorded_.bridge.empty();
    return prefix + "recorded under this build's hardware protocol " + build +
           (bridge ? " (the bridge's), yet " : " (the launcher's), yet ") +
           rejected + "; the session's " +
           (bridge ? "nodes" : "bridge or nodes") + " may be of another build";
  }
  return prefix +
         "recorded under a hardware protocol other than this build's "
         "protocol " +
         build + " (the session records no protocol version); " + rejected;
}

}  // namespace talos::launcher
