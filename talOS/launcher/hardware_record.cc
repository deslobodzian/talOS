#include "talOS/launcher/hardware_record.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <map>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/launcher/hardware_record_internal.h"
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

namespace detail {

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

}  // namespace detail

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
  const std::string error = detail::DecodeHardwareRecord(kind, payload, packet);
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
