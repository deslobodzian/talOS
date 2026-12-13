// Parity tests ensuring direct struct flattening in `hardware_channels.cc`
// matches `talos::launcher::HardwareRecordJson` channel-for-channel across
// State, Command, and DriverStationData packets (REQ-OPS-41, REQ-SAFE-35).

#include "studio/review/hardware_channels.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "nlohmann/json.hpp"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/telemetry/frames.h"

namespace studio::review {
namespace {

namespace ds = talos::driver_station;
namespace hw = talos::hardware;
using nlohmann::json;
using talos::launcher::HardwareRecord;

std::string ElementKey(const json& element, std::size_t index) {
  for (const char* key : {"id", "port"}) {
    const auto it = element.find(key);
    if (it != element.end() && it->is_number_integer()) {
      return std::to_string(it->get<std::int64_t>());
    }
  }
  return std::to_string(index);
}

bool IsElementOf(std::string_view prefix, std::string_view array) {
  const auto slash = prefix.rfind('/');
  if (slash == std::string_view::npos) return false;
  const std::string_view parent = prefix.substr(0, slash);
  return parent.size() > array.size() && parent.ends_with(array) &&
         parent[parent.size() - array.size() - 1] == '/';
}

template <typename Mode>
std::optional<int> ModeNamed(std::string_view name, Mode last,
                             const char* (*name_of)(Mode)) {
  for (int v = 0; v <= static_cast<int>(last); ++v) {
    if (name == name_of(static_cast<Mode>(v))) return v;
  }
  return std::nullopt;
}

void WalkReferenceJson(const json& value, const std::string& name,
                       std::map<std::string, HardwareSample>& out) {
  switch (value.type()) {
    case json::value_t::boolean:
      out[name] = {name, Talos::Telemetry::ChannelKind_Bool,
                   value.get<bool>() ? 1u : 0u, false};
      return;
    case json::value_t::number_integer:
    case json::value_t::number_unsigned:
    case json::value_t::number_float:
      out[name] = {name, Talos::Telemetry::ChannelKind_Double,
                   talos::telemetry::RawFromDouble(value.get<double>()), false};
      return;
    case json::value_t::null:
      out[name] = {name, Talos::Telemetry::ChannelKind_Double,
                   talos::telemetry::RawFromDouble(
                       std::numeric_limits<double>::quiet_NaN()),
                   true};
      return;
    case json::value_t::object:
      for (const auto& [k, m] : value.items()) {
        if (k == "id" || k == "port") continue;
        if (k == "mode" && m.is_string()) {
          std::optional<int> mode;
          const std::string s = m.get<std::string>();
          if (IsElementOf(name, "motors")) {
            mode =
                ModeNamed(s, hw::kLastMode, &talos::launcher::HardwareModeName);
          } else if (IsElementOf(name, "pwm_outputs")) {
            mode =
                ModeNamed(s, hw::kLastPwmMode, &talos::launcher::PwmModeName);
          } else if (IsElementOf(name, "leds")) {
            mode =
                ModeNamed(s, hw::kLastLedMode, &talos::launcher::LedModeName);
          }
          if (mode) {
            const std::string full = name + "/mode";
            out[full] = {full, Talos::Telemetry::ChannelKind_Double,
                         talos::telemetry::RawFromDouble(*mode), false};
            continue;
          }
        }
        WalkReferenceJson(m, name + "/" + k, out);
      }
      return;
    case json::value_t::array:
      for (std::size_t i = 0; i < value.size(); ++i) {
        const json& el = value[i];
        WalkReferenceJson(
            el,
            name + "/" +
                (el.is_object() ? ElementKey(el, i) : std::to_string(i)),
            out);
      }
      return;
    default:
      return;
  }
}

std::map<std::string, HardwareSample> ReferenceFlattenFromJson(
    std::string_view topic, HardwareRecord kind,
    std::span<const std::byte> payload) {
  std::map<std::string, HardwareSample> out;
  const json decoded = json::parse(
      talos::launcher::HardwareRecordJson(kind, payload, nullptr), nullptr,
      /*allow_exceptions=*/false);
  if (!decoded.is_object() || decoded.contains("error")) return out;
  std::string prefix{topic};
  if (prefix.starts_with('/')) prefix.erase(0, 1);
  for (const auto& [k, m] : decoded.items()) {
    if (k == "type" || k == "gateway_build_id") continue;
    WalkReferenceJson(m, prefix + "/" + k, out);
  }
  return out;
}

void ExpectMatchesReference(std::string_view topic, HardwareRecord kind,
                            std::span<const std::byte> payload) {
  std::vector<HardwareSample> actual_vec;
  FlattenHardware(topic, kind, payload, actual_vec);
  std::map<std::string, HardwareSample> actual;
  for (const HardwareSample& s : actual_vec) {
    EXPECT_TRUE(actual.emplace(s.name, s).second) << "duplicate " << s.name;
  }
  const std::map<std::string, HardwareSample> expected =
      ReferenceFlattenFromJson(topic, kind, payload);
  ASSERT_EQ(actual.size(), expected.size());
  for (const auto& [name, exp] : expected) {
    SCOPED_TRACE(name);
    const auto it = actual.find(name);
    ASSERT_NE(it, actual.end());
    EXPECT_EQ(it->second.kind, exp.kind);
    EXPECT_EQ(it->second.null, exp.null);
    if (!exp.null) {
      if (exp.kind == Talos::Telemetry::ChannelKind_Double) {
        EXPECT_DOUBLE_EQ(talos::telemetry::DoubleFromRaw(it->second.raw),
                         talos::telemetry::DoubleFromRaw(exp.raw));
      } else {
        EXPECT_EQ(it->second.raw, exp.raw);
      }
    }
  }
}

// REQ-OPS-41, REQ-SAFE-35
TEST(HardwareChannelsParityTest, DirectFlattenMatchesHardwareRecordJson) {
  // 1. Populated hardware::State covering every device family, health, and
  //    counters.
  {
    hw::State s{};
    s.config_id = 12345;
    s.boot_id = 67890;
    s.epoch = 3;
    s.sample_time_us = 42000;
    s.sequence = 99;
    s.last_command_sequence = 98;
    s.build = {.revision = 0x123456789abcdef0ULL,
               .program = hw::GatewayProgram::kSimGateway,
               .dirty = true};
    s.flags = hw::kConfigured | hw::kEnabled | hw::kCommandActive;
    s.motor_count = 1;
    s.motors[0] = {.id = 11,
                   .valid = true,
                   .position_rot = 1.25,
                   .velocity_rps = -3.5,
                   .voltage = 6.2,
                   .stator_current_a = 14.5,
                   .position_age_us = 120,
                   .velocity_age_us = 140,
                   .fault_flags = hw::kMotorForwardHardLimitFlag | 0x1u,
                   .temperature_c = 38.5,
                   .supply_current_a = 9.2};
    s.sensor_count = 1;
    s.sensors[0] = {.id = 21,
                    .valid = true,
                    .position_rot = 0.5,
                    .velocity_rps = 0.1,
                    .position_age_us = 80,
                    .velocity_age_us = 90,
                    .pitch_rot = 0.02,
                    .roll_rot = -0.01,
                    .detected = true};
    s.digital_input_count = 1;
    s.digital_inputs[0] = {.id = 31, .valid = true, .value = true};
    s.digital_output_count = 1;
    s.digital_outputs[0] = {.id = 32, .valid = true, .value = false};
    s.analog_input_count = 1;
    s.analog_inputs[0] = {
        .id = 41, .valid = true, .voltage = 2.75, .age_us = 50};
    s.encoder_count = 1;
    s.encoders[0] = {.id = 51,
                     .valid = true,
                     .position_rot = 4.5,
                     .velocity_rps = 1.2,
                     .age_us = 60};
    s.pwm_output_count = 1;
    s.pwm_outputs[0] = {.id = 61, .valid = true, .output = -0.25};
    s.led_count = 1;
    s.leds[0] = {.id = 71, .valid = true};
    s.health = {.valid = true,
                .battery_v = 12.45,
                .brownout = false,
                .can_bus_count = 2,
                .can_bus_index = 1,
                .can_bus = {.read_state = hw::CanBusReadState::kOk,
                            .utilization_frac = 0.35f,
                            .bus_off_count = 1,
                            .transmit_buffer_full_count = 2,
                            .receive_error_count = 3,
                            .transmit_error_count = 4,
                            .read_failure_count = 5}};
    s.counters = {.rejected_command_count = 6,
                  .neutralized_motor_count = 7,
                  .apply_failure_count = 8,
                  .device_reset_count = 9};

    hw::Packet pkt{};
    pkt.size = static_cast<std::uint32_t>(hw::Encode(s, pkt.data));
    ASSERT_GT(pkt.size, 0u);
    ExpectMatchesReference("/hw/state", HardwareRecord::kState,
                           std::as_bytes(std::span{&pkt, 1}));
  }

  // 2. Populated hardware::Command covering motors, DO, PWM, and LEDs.
  {
    hw::Command c{};
    c.epoch = 4;
    c.observed_time_us = 88000;
    c.count = 2;
    c.motors[0] = {1, hw::Mode::kVoltage, 0, 4.5, 0.25};
    c.motors[1] = {2, hw::Mode::kMotionMagicExpoTorqueCurrent, 2, 12.0, -0.5};
    c.digital_output_count = 1;
    c.digital_outputs[0] = {10, true};
    c.pwm_output_count = 2;
    c.pwm_outputs[0] = {20, hw::PwmMode::kOff, 0.0};
    c.pwm_outputs[1] = {21, hw::PwmMode::kPulse, 0.5};
    c.led_count = 1;
    c.leds[0] = {.id = 30,
                 .mode = hw::LedMode::kRainbow,
                 .r = 10,
                 .g = 20,
                 .b = 30,
                 .w = 40,
                 .start_index = 8,
                 .count = 24,
                 .rate_hz = 2.5f,
                 .brightness = 200};

    hw::Packet pkt{};
    pkt.size = static_cast<std::uint32_t>(hw::Encode(c, pkt.data));
    ASSERT_GT(pkt.size, 0u);
    ExpectMatchesReference("/hw/command", HardwareRecord::kCommand,
                           std::as_bytes(std::span{&pkt, 1}));
  }

  // 3. Populated DriverStationData with a connected joystick.
  {
    ds::DriverStationData d{};
    d.sample_time_us = 100000;
    d.mode_since_us = 50000;
    d.fms.flags =
        ds::kDsAttached | ds::kFmsAttached | ds::kEnabled | ds::kTeleop;
    d.fms.alliance = ds::Alliance::kBlue;
    d.fms.station = 2;
    d.fms.match_type = ds::MatchType::kQualification;
    d.fms.match_number = 17;
    d.fms.replay_number = 1;
    d.fms.match_time_s = 135.2f;
    d.joysticks[1].connected = true;
    d.joysticks[1].axis_count = 2;
    d.joysticks[1].axes[0] = 0.1f;
    d.joysticks[1].axes[1] = -0.75f;
    d.joysticks[1].button_count = 4;
    d.joysticks[1].buttons = 0x5u;
    d.joysticks[1].pov_count = 1;
    d.joysticks[1].povs[0] = 90;

    hw::Packet pkt{};
    pkt.size = static_cast<std::uint32_t>(ds::Encode(d, pkt.data));
    ASSERT_GT(pkt.size, 0u);
    ExpectMatchesReference("/hw/state/driver_station",
                           HardwareRecord::kDriverStation,
                           std::as_bytes(std::span{&pkt, 1}));
  }

  // 4. Non-finite double in direct FlattenHardwarePacket sets null=true, and
  //    malformed payloads produce empty output.
  {
    talos::launcher::HardwarePacket packet;
    packet.state.health.battery_v = std::numeric_limits<double>::quiet_NaN();
    std::vector<HardwareSample> samples;
    FlattenHardwarePacket("/hw/state", HardwareRecord::kState, packet, samples);
    bool found_nan = false;
    for (const HardwareSample& s : samples) {
      if (s.name == "hw/state/health/battery_v") {
        found_nan = true;
        EXPECT_TRUE(s.null);
        EXPECT_TRUE(std::isnan(talos::telemetry::DoubleFromRaw(s.raw)));
      }
    }
    EXPECT_TRUE(found_nan);

    std::array<std::byte, 4> bad{};
    FlattenHardware("/hw/state", HardwareRecord::kState, bad, samples);
    EXPECT_TRUE(samples.empty());
  }
}

}  // namespace
}  // namespace studio::review
