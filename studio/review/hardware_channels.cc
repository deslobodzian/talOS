#include "studio/review/hardware_channels.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"

namespace studio::review {
namespace {

namespace ds = talos::driver_station;
namespace hw = talos::hardware;
using talos::launcher::HardwarePacket;
using talos::launcher::HardwareRecord;

constexpr std::size_t kFloatBufBytes = 32;

std::string TopicPrefix(std::string_view topic) {
  if (topic.starts_with('/')) topic.remove_prefix(1);
  return std::string{topic};
}

void PushBool(std::vector<HardwareSample>& out, std::string name, bool value) {
  out.push_back({std::move(name), Talos::Telemetry::ChannelKind_Bool,
                 value ? 1u : 0u, false});
}

template <typename Integer>
void PushNumber(std::vector<HardwareSample>& out, std::string name,
                Integer value) {
  out.push_back({std::move(name), Talos::Telemetry::ChannelKind_Double,
                 talos::telemetry::RawFromDouble(static_cast<double>(value)),
                 false});
}

void PushDouble(std::vector<HardwareSample>& out, std::string name,
                double value) {
  if (!std::isfinite(value)) {
    out.push_back({std::move(name), Talos::Telemetry::ChannelKind_Double,
                   talos::telemetry::RawFromDouble(
                       std::numeric_limits<double>::quiet_NaN()),
                   true});
    return;
  }
  out.push_back({std::move(name), Talos::Telemetry::ChannelKind_Double,
                 talos::telemetry::RawFromDouble(value), false});
}

// Matches `talOS/launcher/hardware_record.cc` `JsonFloat` (`%.9g` decimal
// round-trip) so 32-bit float channels match `log_dump --format jsonl`
// bit-for-bit.
void PushFloat(std::vector<HardwareSample>& out, std::string name,
               float value) {
  if (!std::isfinite(value)) {
    PushDouble(out, std::move(name), std::numeric_limits<double>::quiet_NaN());
    return;
  }
  std::array<char, kFloatBufBytes> buf{};
  std::snprintf(buf.data(), buf.size(), "%.9g", static_cast<double>(value));
  PushDouble(out, std::move(name), std::strtod(buf.data(), nullptr));
}

template <typename Mode>
void PushModeIfValid(std::vector<HardwareSample>& out, std::string name,
                     Mode mode, Mode last) {
  const int raw = static_cast<int>(mode);
  if (raw >= 0 && raw <= static_cast<int>(last)) {
    PushNumber(out, std::move(name), raw);
  }
}

void FlattenState(const std::string& prefix, const hw::State& s,
                  std::vector<HardwareSample>& out) {
  PushBool(out, prefix + "/gateway_build_dirty", s.build.dirty);
  PushNumber(out, prefix + "/epoch", s.epoch);
  PushNumber(out, prefix + "/sample_time_us", s.sample_time_us);
  PushNumber(out, prefix + "/sequence", s.sequence);
  PushNumber(out, prefix + "/last_command_sequence", s.last_command_sequence);
  PushBool(out, prefix + "/configured", (s.flags & hw::kConfigured) != 0);
  PushBool(out, prefix + "/enabled", (s.flags & hw::kEnabled) != 0);
  PushBool(out, prefix + "/command_active",
           (s.flags & hw::kCommandActive) != 0);
  PushBool(out, prefix + "/hardware_fault",
           (s.flags & hw::kHardwareFault) != 0);

  const std::size_t motor_n =
      std::min<std::size_t>(s.motor_count, s.motors.size());
  for (std::size_t i = 0; i < motor_n; ++i) {
    const hw::MotorSample& m = s.motors[i];
    const std::string base = prefix + "/motors/" + std::to_string(m.id);
    PushBool(out, base + "/valid", m.valid);
    PushDouble(out, base + "/position_rot", m.position_rot);
    PushDouble(out, base + "/velocity_rps", m.velocity_rps);
    PushDouble(out, base + "/voltage", m.voltage);
    PushDouble(out, base + "/stator_current_a", m.stator_current_a);
    PushDouble(out, base + "/supply_current_a", m.supply_current_a);
    PushDouble(out, base + "/temperature_c", m.temperature_c);
    PushNumber(out, base + "/position_age_us", m.position_age_us);
    PushNumber(out, base + "/velocity_age_us", m.velocity_age_us);
    PushNumber(out, base + "/fault_flags", m.fault_flags);
    PushBool(out, base + "/faulted", hw::MotorFaulted(m.fault_flags));
    PushBool(out, base + "/forward_limit",
             (m.fault_flags & hw::kMotorForwardHardLimitFlag) != 0);
    PushBool(out, base + "/reverse_limit",
             (m.fault_flags & hw::kMotorReverseHardLimitFlag) != 0);
  }

  const std::size_t sensor_n =
      std::min<std::size_t>(s.sensor_count, s.sensors.size());
  for (std::size_t i = 0; i < sensor_n; ++i) {
    const hw::SensorSample& x = s.sensors[i];
    const std::string base = prefix + "/sensors/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushDouble(out, base + "/position_rot", x.position_rot);
    PushDouble(out, base + "/velocity_rps", x.velocity_rps);
    PushDouble(out, base + "/pitch_rot", x.pitch_rot);
    PushDouble(out, base + "/roll_rot", x.roll_rot);
    PushBool(out, base + "/detected", x.detected);
    PushNumber(out, base + "/position_age_us", x.position_age_us);
    PushNumber(out, base + "/velocity_age_us", x.velocity_age_us);
  }

  const std::size_t di_n =
      std::min<std::size_t>(s.digital_input_count, s.digital_inputs.size());
  for (std::size_t i = 0; i < di_n; ++i) {
    const hw::DigitalInputSample& x = s.digital_inputs[i];
    const std::string base = prefix + "/digital_inputs/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushBool(out, base + "/value", x.value);
  }

  const std::size_t do_n =
      std::min<std::size_t>(s.digital_output_count, s.digital_outputs.size());
  for (std::size_t i = 0; i < do_n; ++i) {
    const hw::DigitalOutputSample& x = s.digital_outputs[i];
    const std::string base =
        prefix + "/digital_outputs/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushBool(out, base + "/value", x.value);
  }

  const std::size_t ai_n =
      std::min<std::size_t>(s.analog_input_count, s.analog_inputs.size());
  for (std::size_t i = 0; i < ai_n; ++i) {
    const hw::AnalogInputSample& x = s.analog_inputs[i];
    const std::string base = prefix + "/analog_inputs/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushDouble(out, base + "/voltage", x.voltage);
    PushNumber(out, base + "/age_us", x.age_us);
  }

  const std::size_t enc_n =
      std::min<std::size_t>(s.encoder_count, s.encoders.size());
  for (std::size_t i = 0; i < enc_n; ++i) {
    const hw::EncoderSample& x = s.encoders[i];
    const std::string base = prefix + "/encoders/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushDouble(out, base + "/position_rot", x.position_rot);
    PushDouble(out, base + "/velocity_rps", x.velocity_rps);
    PushNumber(out, base + "/age_us", x.age_us);
  }

  const std::size_t pwm_n =
      std::min<std::size_t>(s.pwm_output_count, s.pwm_outputs.size());
  for (std::size_t i = 0; i < pwm_n; ++i) {
    const hw::PwmSample& x = s.pwm_outputs[i];
    const std::string base = prefix + "/pwm_outputs/" + std::to_string(x.id);
    PushBool(out, base + "/valid", x.valid);
    PushDouble(out, base + "/output", x.output);
  }

  const std::size_t led_n = std::min<std::size_t>(s.led_count, s.leds.size());
  for (std::size_t i = 0; i < led_n; ++i) {
    const hw::LedSample& x = s.leds[i];
    PushBool(out, prefix + "/leds/" + std::to_string(x.id) + "/valid", x.valid);
  }

  const hw::CanBusSample& bus = s.health.can_bus;
  const std::string health = prefix + "/health";
  PushBool(out, health + "/valid", s.health.valid);
  PushDouble(out, health + "/battery_v", s.health.battery_v);
  PushBool(out, health + "/brownout", s.health.brownout);
  PushNumber(out, health + "/can_bus_count", s.health.can_bus_count);
  const std::string can_bus = health + "/can_bus";
  PushNumber(out, can_bus + "/index", s.health.can_bus_index);
  PushFloat(out, can_bus + "/utilization_frac", bus.utilization_frac);
  PushNumber(out, can_bus + "/bus_off_count", bus.bus_off_count);
  PushNumber(out, can_bus + "/transmit_buffer_full_count",
             bus.transmit_buffer_full_count);
  PushNumber(out, can_bus + "/receive_error_count", bus.receive_error_count);
  PushNumber(out, can_bus + "/transmit_error_count", bus.transmit_error_count);
  PushNumber(out, can_bus + "/read_failure_count", bus.read_failure_count);

  const std::string counters = prefix + "/counters";
  PushNumber(out, counters + "/rejected_command_count",
             s.counters.rejected_command_count);
  PushNumber(out, counters + "/neutralized_motor_count",
             s.counters.neutralized_motor_count);
  PushNumber(out, counters + "/apply_failure_count",
             s.counters.apply_failure_count);
  PushNumber(out, counters + "/device_reset_count",
             s.counters.device_reset_count);
}

void FlattenCommand(const std::string& prefix, const hw::Command& c,
                    std::vector<HardwareSample>& out) {
  PushNumber(out, prefix + "/epoch", c.epoch);
  PushNumber(out, prefix + "/observed_time_us", c.observed_time_us);

  const std::size_t motor_n = std::min<std::size_t>(c.count, c.motors.size());
  for (std::size_t i = 0; i < motor_n; ++i) {
    const hw::MotorRequest& m = c.motors[i];
    const std::string base = prefix + "/motors/" + std::to_string(m.id);
    PushModeIfValid(out, base + "/mode", m.mode, hw::kLastMode);
    PushNumber(out, base + "/slot", m.slot);
    PushDouble(out, base + "/demand", m.demand);
    PushDouble(out, base + "/feedforward_v", m.feedforward_v);
  }

  const std::size_t do_n =
      std::min<std::size_t>(c.digital_output_count, c.digital_outputs.size());
  for (std::size_t i = 0; i < do_n; ++i) {
    const hw::DigitalOutputRequest& x = c.digital_outputs[i];
    PushBool(out,
             prefix + "/digital_outputs/" + std::to_string(x.id) + "/value",
             x.value);
  }

  const std::size_t pwm_n =
      std::min<std::size_t>(c.pwm_output_count, c.pwm_outputs.size());
  for (std::size_t i = 0; i < pwm_n; ++i) {
    const hw::PwmRequest& x = c.pwm_outputs[i];
    const std::string base = prefix + "/pwm_outputs/" + std::to_string(x.id);
    PushModeIfValid(out, base + "/mode", x.mode, hw::kLastPwmMode);
    PushDouble(out, base + "/output", x.output);
  }

  const std::size_t led_n = std::min<std::size_t>(c.led_count, c.leds.size());
  for (std::size_t i = 0; i < led_n; ++i) {
    const hw::LedRequest& x = c.leds[i];
    const std::string base = prefix + "/leds/" + std::to_string(x.id);
    PushModeIfValid(out, base + "/mode", x.mode, hw::kLastLedMode);
    PushNumber(out, base + "/r", x.r);
    PushNumber(out, base + "/g", x.g);
    PushNumber(out, base + "/b", x.b);
    PushNumber(out, base + "/w", x.w);
    PushNumber(out, base + "/start_index", x.start_index);
    PushNumber(out, base + "/count", x.count);
    PushFloat(out, base + "/rate_hz", x.rate_hz);
    PushNumber(out, base + "/brightness", x.brightness);
  }
}

void FlattenDriverStation(const std::string& prefix,
                          const ds::DriverStationData& d,
                          std::vector<HardwareSample>& out) {
  const std::uint32_t flags = d.fms.flags;
  PushNumber(out, prefix + "/sample_time_us", d.sample_time_us);
  PushNumber(out, prefix + "/mode_since_us", d.mode_since_us);
  PushNumber(out, prefix + "/flags", flags);
  PushBool(out, prefix + "/ds_attached", (flags & ds::kDsAttached) != 0);
  PushBool(out, prefix + "/fms_attached", (flags & ds::kFmsAttached) != 0);
  PushBool(out, prefix + "/enabled", (flags & ds::kEnabled) != 0);
  PushBool(out, prefix + "/estop", (flags & ds::kEStop) != 0);
  PushNumber(out, prefix + "/station", d.fms.station);
  PushNumber(out, prefix + "/match_number", d.fms.match_number);
  PushNumber(out, prefix + "/replay_number", d.fms.replay_number);
  PushFloat(out, prefix + "/match_time_s", d.fms.match_time_s);

  for (std::size_t port = 0; port < d.joysticks.size(); ++port) {
    const ds::JoystickData& stick = d.joysticks[port];
    if (!stick.connected) continue;
    const std::string base = prefix + "/joysticks/" + std::to_string(port);
    const std::size_t axis_n =
        std::min<std::size_t>(stick.axis_count, stick.axes.size());
    for (std::size_t i = 0; i < axis_n; ++i) {
      PushFloat(out, base + "/axes/" + std::to_string(i), stick.axes[i]);
    }
    PushNumber(out, base + "/buttons", stick.buttons);
    PushNumber(out, base + "/button_count", stick.button_count);
    const std::size_t pov_n =
        std::min<std::size_t>(stick.pov_count, stick.povs.size());
    for (std::size_t i = 0; i < pov_n; ++i) {
      PushNumber(out, base + "/povs/" + std::to_string(i), stick.povs[i]);
    }
  }
}

bool DecodePacketPayload(HardwareRecord kind,
                         std::span<const std::byte> payload,
                         HardwarePacket& out) {
  if (payload.size() != sizeof(hw::Packet)) return false;
  hw::Packet packet{};
  std::memcpy(&packet, payload.data(), sizeof packet);
  if (packet.size > packet.data.size()) return false;
  const auto bytes = packet.bytes();
  try {
    switch (kind) {
      case HardwareRecord::kState:
        out.state = {};
        return hw::Decode(bytes, out.state);
      case HardwareRecord::kCommand:
        out.command = {};
        return hw::Decode(bytes, out.command);
      case HardwareRecord::kDriverStation:
        out.driver_station = {};
        return ds::Decode(bytes, out.driver_station);
      case HardwareRecord::kNone:
        return false;
    }
  } catch (const std::exception&) {
    return false;
  }
  return false;
}

}  // namespace

void FlattenHardwarePacket(std::string_view topic, HardwareRecord kind,
                           const HardwarePacket& packet,
                           std::vector<HardwareSample>& out) {
  out.clear();
  const std::string prefix = TopicPrefix(topic);
  switch (kind) {
    case HardwareRecord::kState:
      FlattenState(prefix, packet.state, out);
      return;
    case HardwareRecord::kCommand:
      FlattenCommand(prefix, packet.command, out);
      return;
    case HardwareRecord::kDriverStation:
      FlattenDriverStation(prefix, packet.driver_station, out);
      return;
    case HardwareRecord::kNone:
      return;
  }
}

void FlattenHardware(std::string_view topic, HardwareRecord kind,
                     std::span<const std::byte> payload,
                     std::vector<HardwareSample>& out) {
  out.clear();
  HardwarePacket packet;
  if (!DecodePacketPayload(kind, payload, packet)) return;
  FlattenHardwarePacket(topic, kind, packet, out);
}

}  // namespace studio::review
