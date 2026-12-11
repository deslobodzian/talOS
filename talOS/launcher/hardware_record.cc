#include "talOS/launcher/hardware_record.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <system_error>
#include <utility>

#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/manifest.h"
#include "talOS/events/session_manifest.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/protocol/types.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

namespace ds = driver_station;
using OrderedJson = nlohmann::ordered_json;

constexpr std::size_t kNumberBufferBytes = 32;
constexpr std::size_t kRevisionHexBufferBytes = 17;

OrderedJson JsonDouble(double value) {
  return std::isfinite(value) ? OrderedJson(value) : OrderedJson(nullptr);
}

OrderedJson JsonFloat(float value) {
  if (!std::isfinite(value)) return OrderedJson(nullptr);
  std::array<char, kNumberBufferBytes> buf{};
  std::snprintf(buf.data(), buf.size(), "%.9g", static_cast<double>(value));
  return OrderedJson(std::strtod(buf.data(), nullptr));
}

// Compact JSON dump preserving key order, escaping invalid UTF-8 bytes as
// \u00XX via AppendJsonString (Driver Station names can be truncated mid-UTF-8)
// and formatting doubles with %.17g so integer-valued numbers omit trailing .0.
void DumpCompactJson(const OrderedJson& value, std::string& out) {
  if (value.is_string()) {
    introspect::AppendJsonString(out, value.get_ref<const std::string&>());
    return;
  }
  if (value.is_number_float()) {
    std::array<char, kNumberBufferBytes> buf{};
    std::snprintf(buf.data(), buf.size(), "%.17g", value.get<double>());
    out += buf.data();
    return;
  }
  if (!value.is_structured()) {
    out += value.dump();
    return;
  }
  const bool is_obj = value.is_object();
  out += is_obj ? '{' : '[';
  bool first = true;
  for (const auto& it : value.items()) {
    if (!first) out += ',';
    first = false;
    if (is_obj) {
      introspect::AppendJsonString(out, it.key());
      out += ':';
    }
    DumpCompactJson(it.value(), out);
  }
  out += is_obj ? '}' : ']';
}

OrderedJson SampleWith(const std::map<std::uint16_t, std::string>* names,
                       std::uint16_t id, const OrderedJson& fields) {
  OrderedJson obj = {{"id", id}};
  if (names != nullptr) {
    if (const auto it = names->find(id); it != names->end()) {
      obj["name"] = it->second;
    }
  }
  obj.update(fields);
  return obj;
}

template <typename Array, typename Item>
OrderedJson Samples(const Array& samples, std::size_t count, Item item) {
  OrderedJson arr = OrderedJson::array();
  for (std::size_t i = 0; i < count && i < samples.size(); ++i) {
    arr.push_back(item(samples[i]));
  }
  return arr;
}

// The names log_dump gives the State's, Command's and Driver Station
// packet's enumerations.
const char* CanBusReadStateName(hardware::CanBusReadState state) {
  switch (state) {
    case hardware::CanBusReadState::kNone:
      return "none";
    case hardware::CanBusReadState::kOk:
      return "ok";
    case hardware::CanBusReadState::kPending:
      return "pending";
    case hardware::CanBusReadState::kFailed:
      return "failed";
    case hardware::CanBusReadState::kStale:
      return "stale";
    case hardware::CanBusReadState::kSimulated:
      return "simulated";
  }
  return "unknown";
}

}  // namespace

const char* HardwareModeName(hardware::Mode mode) {
  switch (mode) {
    case hardware::Mode::kNeutral:
      return "neutral";
    case hardware::Mode::kDutyCycle:
      return "duty_cycle";
    case hardware::Mode::kVoltage:
      return "voltage";
    case hardware::Mode::kVelocity:
      return "velocity";
    case hardware::Mode::kPosition:
      return "position";
    case hardware::Mode::kMotionMagic:
      return "motion_magic";
    case hardware::Mode::kTorqueCurrent:
      return "torque_current";
    case hardware::Mode::kVelocityTorqueCurrent:
      return "velocity_torque_current";
    case hardware::Mode::kPositionTorqueCurrent:
      return "position_torque_current";
    case hardware::Mode::kMotionMagicTorqueCurrent:
      return "motion_magic_torque_current";
    case hardware::Mode::kMotionMagicExpo:
      return "motion_magic_expo";
    case hardware::Mode::kMotionMagicExpoTorqueCurrent:
      return "motion_magic_expo_torque_current";
  }
  return "unknown";
}

const char* PwmModeName(hardware::PwmMode mode) {
  switch (mode) {
    case hardware::PwmMode::kOff:
      return "off";
    case hardware::PwmMode::kPulse:
      return "pulse";
  }
  return "unknown";
}

const char* LedModeName(hardware::LedMode mode) {
  switch (mode) {
    case hardware::LedMode::kOff:
      return "off";
    case hardware::LedMode::kSolid:
      return "solid";
    case hardware::LedMode::kStrobe:
      return "strobe";
    case hardware::LedMode::kRainbow:
      return "rainbow";
    case hardware::LedMode::kSingleFade:
      return "single_fade";
    case hardware::LedMode::kLarson:
      return "larson";
    case hardware::LedMode::kColorFlow:
      return "color_flow";
  }
  return "unknown";
}

namespace {

// The mode the Driver Station selected (its flags), whether or not the robot
// is enabled in it: "teleop", "autonomous", "test" or "none".
const char* DriverStationModeName(std::uint32_t flags) {
  if ((flags & ds::kTest) != 0) return "test";
  if ((flags & ds::kAutonomous) != 0) return "autonomous";
  if ((flags & ds::kTeleop) != 0) return "teleop";
  return "none";
}

const char* AllianceName(ds::Alliance alliance) {
  switch (alliance) {
    case ds::Alliance::kRed:
      return "red";
    case ds::Alliance::kBlue:
      return "blue";
    case ds::Alliance::kUnknown:
      break;
  }
  return "unknown";
}

const char* MatchTypeName(ds::MatchType type) {
  switch (type) {
    case ds::MatchType::kPractice:
      return "practice";
    case ds::MatchType::kQualification:
      return "qualification";
    case ds::MatchType::kElimination:
      return "elimination";
    case ds::MatchType::kNone:
      break;
  }
  return "none";
}

void StateJson(OrderedJson& j, const hardware::State& s, const DeviceNames* n) {
  // 64-bit ids as decimal strings: a JSON number is a double.
  j["config_id"] = std::to_string(s.config_id);
  j["boot_id"] = std::to_string(s.boot_id);
  j["gateway_program"] = hardware::GatewayProgramName(s.build.program);
  if (s.build.revision == 0) {
    j["gateway_build_id"] = nullptr;
  } else {
    std::array<char, kRevisionHexBufferBytes> revision{};
    std::snprintf(revision.data(), revision.size(), "%016llx",
                  static_cast<unsigned long long>(s.build.revision));
    j["gateway_build_id"] = revision.data();
  }
  j["gateway_build_dirty"] = s.build.dirty;
  j["epoch"] = s.epoch;
  j["sample_time_us"] = s.sample_time_us;
  j["sequence"] = s.sequence;
  j["last_command_sequence"] = s.last_command_sequence;
  j["configured"] = (s.flags & hardware::kConfigured) != 0;
  j["enabled"] = (s.flags & hardware::kEnabled) != 0;
  j["command_active"] = (s.flags & hardware::kCommandActive) != 0;
  j["hardware_fault"] = (s.flags & hardware::kHardwareFault) != 0;
  j["motors"] = Samples(s.motors, s.motor_count, [&](const auto& m) {
    return SampleWith(
        n ? &n->motors : nullptr, m.id,
        {
            {"valid", m.valid},
            {"position_rot", JsonDouble(m.position_rot)},
            {"velocity_rps", JsonDouble(m.velocity_rps)},
            {"voltage", JsonDouble(m.voltage)},
            {"stator_current_a", JsonDouble(m.stator_current_a)},
            {"supply_current_a", JsonDouble(m.supply_current_a)},
            {"temperature_c", JsonDouble(m.temperature_c)},
            {"position_age_us", m.position_age_us},
            {"velocity_age_us", m.velocity_age_us},
            {"fault_flags", m.fault_flags},
            {"faulted", hardware::MotorFaulted(m.fault_flags)},
            {"forward_limit",
             (m.fault_flags & hardware::kMotorForwardHardLimitFlag) != 0},
            {"reverse_limit",
             (m.fault_flags & hardware::kMotorReverseHardLimitFlag) != 0},
        });
  });
  j["sensors"] = Samples(s.sensors, s.sensor_count, [&](const auto& x) {
    return SampleWith(n ? &n->sensors : nullptr, x.id,
                      {
                          {"valid", x.valid},
                          {"position_rot", JsonDouble(x.position_rot)},
                          {"velocity_rps", JsonDouble(x.velocity_rps)},
                          {"pitch_rot", JsonDouble(x.pitch_rot)},
                          {"roll_rot", JsonDouble(x.roll_rot)},
                          {"detected", x.detected},
                          {"position_age_us", x.position_age_us},
                          {"velocity_age_us", x.velocity_age_us},
                      });
  });
  const auto digital_sample = [&](const auto* names, const auto& x) {
    return SampleWith(names, x.id, {{"valid", x.valid}, {"value", x.value}});
  };
  j["digital_inputs"] =
      Samples(s.digital_inputs, s.digital_input_count, [&](const auto& x) {
        return digital_sample(n ? &n->digital_inputs : nullptr, x);
      });
  j["digital_outputs"] =
      Samples(s.digital_outputs, s.digital_output_count, [&](const auto& x) {
        return digital_sample(n ? &n->digital_outputs : nullptr, x);
      });
  j["analog_inputs"] =
      Samples(s.analog_inputs, s.analog_input_count, [&](const auto& x) {
        return SampleWith(n ? &n->analog_inputs : nullptr, x.id,
                          {{"valid", x.valid},
                           {"voltage", JsonDouble(x.voltage)},
                           {"age_us", x.age_us}});
      });
  j["encoders"] = Samples(s.encoders, s.encoder_count, [&](const auto& x) {
    return SampleWith(n ? &n->encoders : nullptr, x.id,
                      {{"valid", x.valid},
                       {"position_rot", JsonDouble(x.position_rot)},
                       {"velocity_rps", JsonDouble(x.velocity_rps)},
                       {"age_us", x.age_us}});
  });
  j["pwm_outputs"] =
      Samples(s.pwm_outputs, s.pwm_output_count, [&](const auto& x) {
        return SampleWith(
            n ? &n->pwm_outputs : nullptr, x.id,
            {{"valid", x.valid}, {"output", JsonDouble(x.output)}});
      });
  j["leds"] = Samples(s.leds, s.led_count, [&](const auto& x) {
    return SampleWith(n ? &n->leds : nullptr, x.id, {{"valid", x.valid}});
  });
  const hardware::CanBusSample& bus = s.health.can_bus;
  OrderedJson can_bus = {{"index", s.health.can_bus_index}};
  if (n != nullptr && s.health.can_bus_index < n->can_buses.size()) {
    can_bus["name"] = n->can_buses[s.health.can_bus_index];
  }
  can_bus["read_state"] = CanBusReadStateName(bus.read_state);
  can_bus["utilization_frac"] = JsonFloat(bus.utilization_frac);
  can_bus["bus_off_count"] = bus.bus_off_count;
  can_bus["transmit_buffer_full_count"] = bus.transmit_buffer_full_count;
  can_bus["receive_error_count"] = bus.receive_error_count;
  can_bus["transmit_error_count"] = bus.transmit_error_count;
  can_bus["read_failure_count"] = bus.read_failure_count;
  j["health"] = {
      {"valid", s.health.valid},
      {"battery_v", JsonDouble(s.health.battery_v)},
      {"brownout", s.health.brownout},
      {"can_bus_count", s.health.can_bus_count},
      {"can_bus", std::move(can_bus)},
  };
  j["counters"] = {
      {"rejected_command_count", s.counters.rejected_command_count},
      {"neutralized_motor_count", s.counters.neutralized_motor_count},
      {"apply_failure_count", s.counters.apply_failure_count},
      {"device_reset_count", s.counters.device_reset_count},
  };
}

void CommandJson(OrderedJson& j, const hardware::Command& c,
                 const DeviceNames* n) {
  j["config_id"] = std::to_string(c.config_id);
  j["boot_id"] = std::to_string(c.boot_id);
  j["epoch"] = c.epoch;
  j["observed_time_us"] = c.observed_time_us;
  j["motors"] = Samples(c.motors, c.count, [&](const auto& m) {
    return SampleWith(n ? &n->motors : nullptr, m.id,
                      {{"mode", HardwareModeName(m.mode)},
                       {"slot", m.slot},
                       {"demand", JsonDouble(m.demand)},
                       {"feedforward_v", JsonDouble(m.feedforward_v)}});
  });
  j["digital_outputs"] =
      Samples(c.digital_outputs, c.digital_output_count, [&](const auto& x) {
        return SampleWith(n ? &n->digital_outputs : nullptr, x.id,
                          {{"value", x.value}});
      });
  j["pwm_outputs"] =
      Samples(c.pwm_outputs, c.pwm_output_count, [&](const auto& x) {
        return SampleWith(
            n ? &n->pwm_outputs : nullptr, x.id,
            {{"mode", PwmModeName(x.mode)}, {"output", JsonDouble(x.output)}});
      });
  j["leds"] = Samples(c.leds, c.led_count, [&](const auto& x) {
    return SampleWith(n ? &n->leds : nullptr, x.id,
                      {{"mode", LedModeName(x.mode)},
                       {"r", x.r},
                       {"g", x.g},
                       {"b", x.b},
                       {"w", x.w},
                       {"start_index", x.start_index},
                       {"count", x.count},
                       {"rate_hz", JsonFloat(x.rate_hz)},
                       {"brightness", x.brightness}});
  });
}

std::string Bounded(const char* text, std::size_t capacity) {
  return {text, strnlen(text, capacity)};
}

void DriverStationJson(OrderedJson& j, const ds::DriverStationData& d) {
  const std::uint32_t flags = d.fms.flags;
  j["sample_time_us"] = d.sample_time_us;
  j["mode_since_us"] = d.mode_since_us;
  j["boot_id"] = std::to_string(d.boot_id);
  j["flags"] = flags;
  j["mode"] = DriverStationModeName(flags);
  j["ds_attached"] = (flags & ds::kDsAttached) != 0;
  j["fms_attached"] = (flags & ds::kFmsAttached) != 0;
  j["enabled"] = (flags & ds::kEnabled) != 0;
  j["estop"] = (flags & ds::kEStop) != 0;
  j["alliance"] = AllianceName(d.fms.alliance);
  j["station"] = d.fms.station;
  j["match_type"] = MatchTypeName(d.fms.match_type);
  j["match_number"] = d.fms.match_number;
  j["replay_number"] = d.fms.replay_number;
  j["match_time_s"] = JsonFloat(d.fms.match_time_s);
  j["game_specific_message"] =
      Bounded(d.fms.game_specific_message, sizeof d.fms.game_specific_message);
  j["event_name"] = Bounded(d.fms.event_name, sizeof d.fms.event_name);
  OrderedJson sticks = OrderedJson::array();
  for (std::size_t port = 0; port < d.joysticks.size(); ++port) {
    const ds::JoystickData& stick = d.joysticks[port];
    if (!stick.connected) continue;
    OrderedJson axes = OrderedJson::array();
    for (std::size_t i = 0; i < stick.axis_count && i < stick.axes.size();
         ++i) {
      axes.push_back(JsonFloat(stick.axes[i]));
    }
    OrderedJson povs = OrderedJson::array();
    for (std::size_t i = 0; i < stick.pov_count && i < stick.povs.size(); ++i) {
      povs.push_back(stick.povs[i]);
    }
    sticks.push_back({
        {"port", static_cast<std::int64_t>(port)},
        {"name", Bounded(stick.name, sizeof stick.name)},
        {"axes", std::move(axes)},
        // Bit i is button i + 1, as the Driver Station numbers them.
        {"buttons", stick.buttons},
        {"button_count", stick.button_count},
        {"povs", std::move(povs)},
    });
  }
  j["joysticks"] = std::move(sticks);
}

const char* TypeName(HardwareRecord kind) {
  switch (kind) {
    case HardwareRecord::kState:
      return "state";
    case HardwareRecord::kCommand:
      return "command";
    case HardwareRecord::kDriverStation:
      return "driver_station";
    case HardwareRecord::kNone:
      break;
  }
  return "none";
}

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

HardwareRecord HardwareRecordOf(std::string_view topic,
                                std::string_view schema_name) {
  if (schema_name != schema::kPacketName) return HardwareRecord::kNone;
  if (topic == hardware::kStateTopic) return HardwareRecord::kState;
  if (topic == hardware::kDriverStationTopic) {
    return HardwareRecord::kDriverStation;
  }
  if (topic == hardware::kCommandTopic ||
      topic.starts_with(hardware::kRequestTopicPrefix)) {
    return HardwareRecord::kCommand;
  }
  return HardwareRecord::kNone;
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

namespace {

// Decodes one recorded Packet payload (sizeof(hardware::Packet) bytes) into
// `out`. Empty on success, else why it does not decode: a payload of the
// wrong size, a Packet size past its buffer, or bytes the codec rejects.
// Reads only inside `payload`; never throws.
std::string DecodeHardwareRecord(HardwareRecord kind,
                                 std::span<const std::byte> payload,
                                 HardwarePacket& out) {
  if (payload.size() != sizeof(hardware::Packet)) {
    return "payload is " + std::to_string(payload.size()) + " bytes, not a " +
           std::to_string(sizeof(hardware::Packet)) + "-byte hardware Packet";
  }
  hardware::Packet packet{};
  std::memcpy(&packet, payload.data(), sizeof packet);
  if (packet.size > packet.data.size()) {
    return "Packet size " + std::to_string(packet.size) + " exceeds its " +
           std::to_string(packet.data.size()) + "-byte buffer";
  }
  const auto bytes = packet.bytes();
  const auto rejected = [&](const char* what) {
    return std::string{"the "} + what + " codec rejected " +
           std::to_string(bytes.size()) + " bytes";
  };
  try {
    switch (kind) {
      case HardwareRecord::kState:
        out.state = {};
        if (!hardware::Decode(bytes, out.state)) return rejected("State");
        return "";
      case HardwareRecord::kCommand:
        out.command = {};
        if (!hardware::Decode(bytes, out.command)) return rejected("Command");
        return "";
      case HardwareRecord::kDriverStation:
        out.driver_station = {};
        if (!ds::Decode(bytes, out.driver_station)) {
          return rejected("Driver Station");
        }
        return "";
      case HardwareRecord::kNone:
        break;
    }
    return "not a hardware packet topic";
  } catch (const std::exception& e) {
    return e.what();
  }
}

}  // namespace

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
  std::string why = DecodeHardwareRecord(kind, payload, scratch_);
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

std::string HardwareRecordJson(HardwareRecord kind,
                               std::span<const std::byte> payload,
                               const DeviceNames* names) {
  OrderedJson doc = {{"type", TypeName(kind)}};
  const auto finish = [](const OrderedJson& j) {
    std::string out;
    DumpCompactJson(j, out);
    return out;
  };
  HardwarePacket packet;
  const std::string error = DecodeHardwareRecord(kind, payload, packet);
  if (!error.empty()) {
    doc["error"] = error;
    return finish(doc);
  }
  try {
    switch (kind) {
      case HardwareRecord::kState:
        StateJson(
            doc, packet.state,
            names && names->Matches(packet.state.config_id) ? names : nullptr);
        break;
      case HardwareRecord::kCommand:
        CommandJson(doc, packet.command,
                    names && names->Matches(packet.command.config_id)
                        ? names
                        : nullptr);
        break;
      case HardwareRecord::kDriverStation:
        DriverStationJson(doc, packet.driver_station);
        break;
      case HardwareRecord::kNone:
        break;
    }
  } catch (const std::exception& e) {
    doc = {{"type", TypeName(kind)}, {"error", e.what()}};
  }
  return finish(doc);
}

}  // namespace talos::launcher
