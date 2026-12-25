#pragma once

// The telemetry channel model: which channels a topic's message holds, what
// they are called, and how each one's value is read from the message's
// bytes. The telemetry node builds its dictionary from it, and a reader of
// recorded messages names what it decodes with it, so a channel has one name
// live and recorded.
//
//   name     `<topic without its leading slash>/<field path>`: nested structs
//            as path segments, array elements as `<field>/<index>`
//            ("demo/status/inners/1/offset_m")
//   kind     from the field's type (KindOf)
//   unit     from the field name's suffix (talOS/schema/unit_suffix.h);
//            none for a bool or an enum
//   labels   an enum's value names, indexed by value (EnumLabels)
//   alert    a bool field of a `status` topic naming an alert
//            (`alert_<level>_<name>`, naming::ParseAlertField) carries its
//            level; None otherwise
//   value    the raw 64-bit sample a telemetry page carries (ReadChannel)
//
// Flattening allocates and throws (construction time); ReadChannel and
// ReadDriverStation neither allocate nor throw (per tick).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/schema/field_path.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "talOS/telemetry/wire.h"

namespace talos::telemetry {

// One scalar of a topic's message, as the dictionary names it.
struct Channel {
  std::string name;
  std::string unit;
  std::vector<std::string> labels;  // non-empty: enum channel
  ChannelKind kind{Talos::Telemetry::ChannelKind_Double};
  // A bool field (not an array element) named as an alert: its level.
  AlertLevel alert{Talos::Telemetry::AlertLevel_None};
  // Where the scalar is in the message and its reflected type. None for a
  // channel ReadChannel does not read (DriverStationChannels).
  std::size_t offset{0};
  reflection::BaseType base{reflection::BaseType::None};
};

// The channel kind a reflected scalar travels as: integers keep their
// width's exact value, floats become doubles.
inline ChannelKind KindOf(reflection::BaseType base) {
  using reflection::BaseType;
  switch (base) {
    case BaseType::Bool:
      return Talos::Telemetry::ChannelKind_Bool;
    case BaseType::Byte:
    case BaseType::Short:
    case BaseType::Int:
    case BaseType::Long:
      return Talos::Telemetry::ChannelKind_Int;
    case BaseType::UByte:
    case BaseType::UType:
    case BaseType::UShort:
    case BaseType::UInt:
    case BaseType::ULong:
      return Talos::Telemetry::ChannelKind_UInt;
    default:
      return Talos::Telemetry::ChannelKind_Double;
  }
}

// The raw sample of the reflected scalar at `data`, or false for a type
// telemetry does not carry. A NaN or infinite float travels as itself: a
// reading, not an absence.
inline bool ReadScalarRaw(reflection::BaseType base, const std::byte* data,
                          std::uint64_t& raw) {
  if (schema::ScalarSize(base) == 0) return false;
  switch (KindOf(base)) {
    case Talos::Telemetry::ChannelKind_Bool:
      raw = schema::ReadBool(base, data) ? 1 : 0;
      return true;
    case Talos::Telemetry::ChannelKind_Int:
    case Talos::Telemetry::ChannelKind_UInt:
      raw = static_cast<std::uint64_t>(schema::ReadInt64(base, data));
      return true;
    default:
      raw = RawFromDouble(schema::ReadDouble(base, data));
      return true;
  }
}

// `channel`'s raw sample in `message`, a whole message of its topic. False
// when the channel has no scalar to read or its scalar ends past `message`.
inline bool ReadChannel(const Channel& channel,
                        std::span<const std::byte> message,
                        std::uint64_t& raw) {
  const std::size_t size = schema::ScalarSize(channel.base);
  if (size == 0 || channel.offset > message.size() ||
      message.size() - channel.offset < size) {
    return false;
  }
  return ReadScalarRaw(channel.base, message.data() + channel.offset, raw);
}

// The value names of enum `enum_index` of `schema`, indexed by value. Empty
// for an enum whose largest value is negative or not below kMaxEnumLabels
// (wide bit flags, sparse codes), and for an index that names no enum.
std::vector<std::string> EnumLabels(const reflection::Schema& schema,
                                    std::int32_t enum_index);

// Bounds on one topic's flattening, so a damaged or crafted schema (a
// recorded log's) is refused rather than read out of bounds or expanded
// without end. Real messages are far inside them: the deepest nests one
// struct in another (drivetrain.DrivetrainState's modules), the largest
// (bridge.BridgeStatus) has 88 channels, and a topic cannot have more
// channels than a whole dictionary holds (kMaxChannels).
inline constexpr std::size_t kMaxNestingDepth = 16;
inline constexpr std::size_t kMaxTopicChannels = telemetry_wire::kMaxChannels;
// Struct instances visited, arrays of structs counted per element: bounds a
// walk of structs that hold no scalar.
inline constexpr std::size_t kMaxTopicStructs = 4096;
// Scalar fields and scalar-array elements visited per topic, excluded or
// truncated channels included: bounds a crafted schema with huge scalar arrays.
inline constexpr std::size_t kMaxTopicElements = 16384;
// Cumulative channel metadata bytes retained per topic (ChannelMetadataBytes
// across kept channels) and ceiling on any path prefix constructed while
// flattening: bounds heap against adversarial or deeply nested schemas with
// huge field or enum names (REQ-OPS-42).
inline constexpr std::size_t kMaxTopicMetadataBytes = std::size_t{2} << 20;

// The metadata bytes accounted for one flattened Channel: the Channel struct's
// fixed fields/headers, its name and unit strings, and its enum labels (vector
// entries plus label text). Used by FlattenOptions::max_metadata_bytes.
inline std::size_t ChannelMetadataBytes(const Channel& channel) {
  std::size_t total = sizeof(Channel) + channel.name.size() +
                      channel.unit.size() +
                      channel.labels.size() * sizeof(std::string);
  for (const std::string& label : channel.labels) {
    total += label.size();
  }
  return total;
}

// What a caller keeps of a topic. The review server takes the defaults: a
// recorded schema past the cap is refused. Live telemetry keeps only the
// channels its config does not exclude, and truncates rather than throws,
// so its own dictionary cap (node.h) names the topic to exclude.
struct FlattenOptions {
  // When set, a channel it returns false for (by name) is neither returned
  // nor counted against max_channels.
  std::function<bool(std::string_view)> keep;
  std::size_t max_channels{kMaxTopicChannels};
  // Past max_channels kept channels: return the first max_channels and go on
  // counting (FlattenTopic's `kept`) instead of throwing.
  bool truncate{false};
  // Cumulative metadata byte budget across flattened channels (REQ-OPS-42),
  // and upper bound on any path prefix built while walking the schema. Always
  // throws std::invalid_argument when exceeded, even when `truncate` is true.
  std::size_t max_metadata_bytes{kMaxTopicMetadataBytes};
};

// The wire level of `field`'s alert (naming::ParseAlertField), None when it
// does not name one.
AlertLevel AlertLevelOf(std::string_view field);

// Every scalar of struct `schema_name` in `bfbs` (a reflection.Schema) that
// `options` keeps, in field id order with nested structs and arrays
// expanded in place, named under `topic`; a bool field's alert level from
// AlertLevelOf when `topic`'s role is `status`, None on any other role.
// Throws std::invalid_argument naming the topic when `topic` is empty or
// malformed, `bfbs` does not verify or lacks the struct, or when a field has
// an empty or malformed name, names an object the schema does not hold, a
// struct contains itself, an array has zero length, structs nest deeper than
// kMaxNestingDepth, the walk passes kMaxTopicStructs struct instances,
// kMaxTopicElements scalar elements, or options.max_metadata_bytes metadata
// bytes, or (unless options.truncate) the kept channels pass
// options.max_channels. `kept`, when given, is set to how many channels
// `options` kept, those past a truncating flattening's cap included.
std::vector<Channel> FlattenTopic(std::string_view topic,
                                  std::string_view schema_name,
                                  std::string_view bfbs,
                                  const FlattenOptions& options = {},
                                  std::size_t* kept = nullptr);

// The channels of a target lane's envelope (talos.TargetEnvelope<inner>,
// talOS/schema/identity.h) on `topic`, named as log_dump decodes it: the
// header's `mode_since_us` and `active`, then struct `inner` of `bfbs` under
// `message/`, each read at its offset in the whole envelope. Throws as
// FlattenTopic does for `inner`.
std::vector<Channel> EnvelopeChannels(std::string_view topic,
                                      std::string_view inner,
                                      std::string_view bfbs);

// The Driver Station topic's channels, decoded from its packet rather than
// read from a struct: the 12 FMS/mode fields (connected, enabled, autonomous,
// teleop, test, estop, fms_attached, alliance [unknown, red, blue],
// match_time_s, match_number, match_type [none, practice, qualification,
// elimination], station) followed by each joystick port 0..kMaxJoysticks-1
// (joysticks/<port>/connected, buttons bitmask, axes/0..kMaxAxes-1, and
// povs/0..kMaxPovs-1), all under "hw/state/driver_station/".
inline constexpr std::size_t kDriverStationFmsChannelCount = 12;
inline constexpr std::size_t kDriverStationJoystickConnectedOffset = 0;
inline constexpr std::size_t kDriverStationJoystickButtonsOffset = 1;
inline constexpr std::size_t kDriverStationJoystickAxesOffset = 2;
inline constexpr std::size_t kDriverStationJoystickPovsOffset =
    kDriverStationJoystickAxesOffset + driver_station::kMaxAxes;
inline constexpr std::size_t kDriverStationJoystickChannelCount =
    kDriverStationJoystickPovsOffset + driver_station::kMaxPovs;
inline constexpr std::size_t kDriverStationChannelCount =
    kDriverStationFmsChannelCount +
    driver_station::kMaxJoysticks * kDriverStationJoystickChannelCount;
std::vector<Channel> DriverStationChannels();

// The raw sample of each DriverStationChannels() channel, in that order, from
// `packet`, the bytes of one /hw/state/driver_station message (a
// hardware::Packet). When `present` is non-null, entry `i` is set to 1 iff
// channel `i` carries a reading in `packet` (FMS fields and each joystick's
// `connected` flag are always present; a joystick's `buttons`,
// `axes/<a<count>`, and `povs/<p<count>` are present only while that port is
// connected and within its reported counts). False when the packet is too short
// or does not decode.
bool ReadDriverStation(
    std::span<const std::byte> packet,
    std::array<std::uint64_t, kDriverStationChannelCount>& raw,
    std::array<std::uint8_t, kDriverStationChannelCount>* present = nullptr);

}  // namespace talos::telemetry
