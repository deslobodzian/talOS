#pragma once

// Decodes hardware packet topics (/hw/state, /hw/command, /hw/request/<node>,
// /hw/state/driver_station) with this build's wire codecs into compact JSON
// objects for log_dump and Studio review, gated by HardwareProtocolCheck so a
// session from another wire protocol version is never mis-decoded.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"

namespace talos::launcher {

enum class HardwareRecord : std::uint8_t {
  kNone,
  kState,
  kCommand,
  kDriverStation
};

// JSON enum names for motor, PWM, and LED modes ("unknown" outside enum).
const char* HardwareModeName(hardware::Mode mode);
const char* PwmModeName(hardware::PwmMode mode);
const char* LedModeName(hardware::LedMode mode);

// Which packet a recorded topic carries; kNone unless `schema_name` is
// talos::schema::kPacketName.
HardwareRecord HardwareRecordOf(std::string_view topic,
                                std::string_view schema_name);

// Reads the session_id from a `.tlog` FileHeader; nullopt when unreadable or
// lacking FILE_MAGIC.
std::optional<std::uint64_t> LogSessionId(const std::filesystem::path& path);

// Logical device id -> config name per device kind, matched against both the
// as-written and in-memory-commissioned config_ids so an edited config never
// mislabels a device.
struct DeviceNames {
  std::uint64_t config_id{};
  std::uint64_t commissioned_config_id{};
  std::map<std::uint16_t, std::string> motors, sensors, digital_inputs,
      digital_outputs, analog_inputs, encoders, pwm_outputs, leds;
  // State CAN bus slots in slot order (hardware::CanBuses).
  std::vector<std::string> can_buses;

  static DeviceNames FromConfig(const hardware::Config& config);
  bool Matches(std::uint64_t id) const {
    return id != 0 && (id == config_id || id == commissioned_config_id);
  }
};

// Resolves `config` (or the first directory input's manifest config_path) for
// device names, anchoring relative paths to BUILD_WORKING_DIRECTORY when set.
std::string SessionConfigPath(const std::string& config,
                              const std::vector<std::string>& inputs);

// DeviceNames from the robot config at `path`; nullopt with `error` on failure.
std::optional<DeviceNames> LoadDeviceNames(const std::string& path,
                                           std::string& error);

// Decoded wire payload for one HardwareRecord kind.
struct HardwarePacket {
  hardware::State state;
  hardware::Command command;
  driver_station::DriverStationData driver_station;
};

// Hardware protocol versions recorded in a session's manifest.json and its
// bridge's `/hw/status` `protocol_version_id` field.
struct RecordedProtocol {
  std::optional<std::uint16_t> manifest;
  std::vector<std::uint16_t> bridge;  // distinct bridge versions in path order

  // Effective session protocol version: single bridge version, else manifest.
  std::optional<std::uint16_t> version() const;
  // True when multiple bridge versions exist or version() != kProtocolVersion.
  bool refused() const;
  // Human-readable refusal reason when refused(), else empty.
  std::string Refusal() const;
  // Warning line when manifest and single bridge version differ, else empty.
  std::string Disagreement() const;
};

// Reads recorded protocol versions from the first input that reports any,
// inspecting at most the first second of logs that declare `/hw/status`.
// Never throws.
RecordedProtocol RecordedProtocolVersion(
    const std::vector<std::string>& inputs);

// Pre-pass gate deciding whether a session's hardware packets match this
// build's codecs (refusing on version mismatch or any codec rejection).
class HardwareProtocolCheck {
 public:
  explicit HardwareProtocolCheck(RecordedProtocol recorded = {});

  // Tries one recorded hardware packet payload (`reader_copy` skips redundant
  // subscriber copies of topics already seen via SEND). Returns the decoded
  // packet valid until the next Add(), or nullptr if skipped/refused/rejected.
  const HardwarePacket* Add(HardwareRecord kind, std::string_view topic,
                            bool reader_copy,
                            std::span<const std::byte> payload);

  bool foreign() const { return recorded_.refused() || rejected_ != 0; }

  // Single warning line explaining why hardware packets are not decoded when
  // foreign(), else empty.
  std::string Warning() const;

 private:
  RecordedProtocol recorded_;
  std::uint64_t packets_{0};
  std::uint64_t rejected_{0};
  std::string first_topic_;
  std::string first_why_;
  std::set<std::string, std::less<>> sent_;
  HardwarePacket scratch_;
};

// Location and scalar type of `protocol_version_id` resolved by field name
// from a `/hw/status` `.bfbs` schema.
struct ProtocolVersionField {
  std::size_t offset{0};
  std::size_t size{0};
  std::size_t message_bytes{0};
  std::uint8_t base_type{0};
};

// Resolves `protocol_version_id` in `schema_name` of `bfbs`, verifying integer
// scalar type and bounds; returns nullopt on any schema/bounds mismatch.
std::optional<ProtocolVersionField> ResolveProtocolVersionField(
    std::string_view bfbs, std::string_view schema_name,
    std::size_t message_bytes);

// Reads `protocol_version_id` from one `/hw/status` payload, verifying exact
// payload size, bounds, and `[1, 0xFFFF]`.
std::optional<std::uint16_t> ReadProtocolVersion(
    const ProtocolVersionField& field, std::span<const std::byte> payload);

// Compact JSON object for one recorded hardware::Packet payload (`names` may
// be null). Never throws; invalid payloads yield an "error" member.
std::string HardwareRecordJson(HardwareRecord kind,
                               std::span<const std::byte> payload,
                               const DeviceNames* names);

}  // namespace talos::launcher
