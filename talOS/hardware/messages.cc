#include "messages.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <span>

#include "../driver_station/little_endian.h"
#include "../protocol/frame.h"
#include "gateway.h"

namespace talos::hardware {
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
namespace {
// Signal ages encode as 24-bit unsigned microseconds (0..16.77 s, >33x
// kMaxCommandTimeoutUs); 0xFFFFFF represents UINT32_MAX (unknown age).
constexpr uint32_t kWireUnknownAgeUs = 0xFFFFFFu;
constexpr uint32_t kWireMaxFiniteAgeUs = 0xFFFFFEu;

struct Writer : driver_station::LittleEndianWriter {
  void Real(double x) { Int(std::bit_cast<uint64_t>(x), 8); }
  void Float(float x) { Int(std::bit_cast<uint32_t>(x), 4); }
  void RealFloat(double x) { Float(static_cast<float>(x)); }
  void AgeUs(uint32_t age_us) {
    const uint32_t wire = age_us == std::numeric_limits<uint32_t>::max()
                              ? kWireUnknownAgeUs
                              : std::min(age_us, kWireMaxFiniteAgeUs);
    Int(wire, 3);
  }
  void Tenths(double x) {
    if (!std::isfinite(x)) {
      ok = false;
      return;
    }
    const auto value =
        static_cast<int16_t>(std::round(std::clamp(x, -3276.8, 3276.7) * 10.0));
    Int(static_cast<uint16_t>(value), 2);
  }
  void Millivolts(double x) {
    if (!std::isfinite(x)) {
      ok = false;
      return;
    }
    const auto value = static_cast<int16_t>(
        std::round(std::clamp(x, -32.768, 32.767) * 1000.0));
    Int(static_cast<uint16_t>(value), 2);
  }
};
struct Reader : driver_station::LittleEndianReader {
  double Real() {
    const double x = std::bit_cast<double>(Int(8));
    ok &= std::isfinite(x);
    return x;
  }
  uint32_t AgeUs() {
    const auto wire = static_cast<uint32_t>(Int(3));
    return wire == kWireUnknownAgeUs ? std::numeric_limits<uint32_t>::max()
                                     : wire;
  }
  double Tenths() {
    return std::bit_cast<int16_t>(static_cast<uint16_t>(Int(2))) / 10.0;
  }
  double Millivolts() {
    return std::bit_cast<int16_t>(static_cast<uint16_t>(Int(2))) / 1000.0;
  }
};
// A State's digital input or output sample (DigitalInputSample and
// DigitalOutputSample have the same fields): its id, then one flags byte
// (bit 0 = valid, bit 1 = value; bits 2..7 must be 0).
template <typename Sample>
void WriteDigitalSample(Writer& w, const Sample& d) {
  w.Int(d.id, 2);
  w.Int((d.valid ? 1u : 0u) | (d.value ? 2u : 0u), 1);
}
// False, with the payload refused, on any reserved flag bit set (> 3).
template <typename Sample>
bool ReadDigitalSample(Reader& r, Sample& d) {
  d.id = r.Int(2);
  const auto flags = r.Int(1);
  if (flags > 3) return false;
  d.valid = (flags & 1u) != 0;
  d.value = (flags & 2u) != 0;
  return true;
}
// A PWM request off or a pulse, and off in its one encoding: mode 0 and
// output +0.0 (all eight bytes zero), so off and a pulse of 0 never read as
// each other. Decode admits only this; Encode writes off this way itself.
bool PwmRequestCanonical(const PwmRequest& p) {
  return p.mode <= kLastPwmMode &&
         (p.mode != PwmMode::kOff || std::bit_cast<uint64_t>(p.output) == 0);
}
bool LedRequestCanonical(const LedRequest& l) {
  if (l.mode > kLastLedMode) return false;
  if (l.mode == LedMode::kOff) {
    return l.r == 0 && l.g == 0 && l.b == 0 && l.w == 0 && l.start_index == 0 &&
           l.count == 0 && std::bit_cast<uint32_t>(l.rate_hz) == 0 &&
           l.brightness == 0;
  }
  if (l.mode == LedMode::kSolid) {
    return std::bit_cast<uint32_t>(l.rate_hz) == 0;
  }
  return std::isfinite(l.rate_hz) && l.rate_hz >= 0.0f;
}
}  // namespace
std::size_t Encode(const Command& c, std::span<uint8_t> data) {
  if (c.count > kMaxMotors || c.digital_output_count > kMaxDigitalOutputs ||
      c.pwm_output_count > kMaxPwmOutputs || c.led_count > kMaxLeds) {
    return 0;
  }
  for (std::size_t i = 0; i < c.count; ++i) {
    const auto& m = c.motors[i];
    if (m.mode > kLastMode || m.slot > 2 || !std::isfinite(m.demand) ||
        !std::isfinite(m.feedforward_v)) {
      return 0;
    }
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    const auto& p = c.pwm_outputs[i];
    if (p.mode > kLastPwmMode ||
        (p.mode != PwmMode::kOff && !std::isfinite(p.output))) {
      return 0;
    }
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    const auto& l = c.leds[i];
    if (l.mode > kLastLedMode ||
        (l.mode != LedMode::kOff && l.mode != LedMode::kSolid &&
         (!std::isfinite(l.rate_hz) || l.rate_hz < 0.0f))) {
      return 0;
    }
  }
  Writer w{{data}};
  w.Int(c.config_id, 8);
  w.Int(c.boot_id, 8);
  w.Int(c.epoch, 8);
  w.Int(c.observed_time_us, 8);
  w.Int(c.count, 2);
  w.Int(c.digital_output_count, 2);
  w.Int(c.pwm_output_count, 2);
  w.Int(c.led_count, 2);
  for (std::size_t i = 0; i < c.count; ++i) {
    const auto& m = c.motors[i];
    w.Int(m.id, 2);
    w.Int(static_cast<uint8_t>(m.mode), 1);
    w.Int(m.slot, 1);
    w.Real(m.demand);
    w.Real(m.feedforward_v);
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    const auto& d = c.digital_outputs[i];
    w.Int(d.id, 2);
    w.Int(d.value ? 1 : 0, 1);
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    const auto& p = c.pwm_outputs[i];
    w.Int(p.id, 2);
    w.Int(static_cast<uint8_t>(p.mode), 1);
    if (p.mode == PwmMode::kOff) {
      w.Int(0, 8);
    } else {
      w.Real(p.output);
    }
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    const auto& l = c.leds[i];
    w.Int(l.id, 2);
    w.Int(static_cast<uint8_t>(l.mode), 1);
    if (l.mode == LedMode::kOff) {
      w.Int(0, 8);
      w.Int(0, 5);
    } else {
      w.Int(l.r, 1);
      w.Int(l.g, 1);
      w.Int(l.b, 1);
      w.Int(l.w, 1);
      w.Int(l.start_index, 2);
      w.Int(l.count, 2);
      if (l.mode == LedMode::kSolid) {
        w.Int(0, 4);
      } else {
        w.Float(l.rate_hz == 0.0f ? 0.0f : l.rate_hz);
      }
      w.Int(l.brightness, 1);
    }
  }
  return w.ok ? w.pos : 0;
}
bool Decode(std::span<const uint8_t> data, Command& out) {
  Command c{};
  Reader r{{data}};
  c.config_id = r.Int(8);
  c.boot_id = r.Int(8);
  c.epoch = r.Int(8);
  c.observed_time_us = r.Int(8);
  c.count = r.Int(2);
  c.digital_output_count = r.Int(2);
  c.pwm_output_count = r.Int(2);
  c.led_count = r.Int(2);
  if (c.count > kMaxMotors || c.digital_output_count > kMaxDigitalOutputs ||
      c.pwm_output_count > kMaxPwmOutputs || c.led_count > kMaxLeds) {
    return false;
  }
  for (std::size_t i = 0; i < c.count; ++i) {
    auto& m = c.motors[i];
    m.id = r.Int(2);
    m.mode = static_cast<Mode>(r.Int(1));
    m.slot = r.Int(1);
    m.demand = r.Real();
    m.feedforward_v = r.Real();
    if (m.mode > kLastMode || m.slot > 2) return false;
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    auto& d = c.digital_outputs[i];
    d.id = r.Int(2);
    auto val = r.Int(1);
    if (val > 1) return false;
    d.value = (val == 1);
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    auto& p = c.pwm_outputs[i];
    p.id = r.Int(2);
    p.mode = static_cast<PwmMode>(r.Int(1));
    p.output = r.Real();
    if (!PwmRequestCanonical(p)) return false;
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    auto& l = c.leds[i];
    l.id = r.Int(2);
    l.mode = static_cast<LedMode>(r.Int(1));
    l.r = static_cast<uint8_t>(r.Int(1));
    l.g = static_cast<uint8_t>(r.Int(1));
    l.b = static_cast<uint8_t>(r.Int(1));
    l.w = static_cast<uint8_t>(r.Int(1));
    l.start_index = static_cast<uint16_t>(r.Int(2));
    l.count = static_cast<uint16_t>(r.Int(2));
    l.rate_hz = r.Float();
    l.brightness = static_cast<uint8_t>(r.Int(1));
    if (!LedRequestCanonical(l)) return false;
  }
  if (!r.Done()) return false;
  out = c;
  return true;
}
namespace detail {
std::size_t EncodeUnsanitizedState(const State& s, std::span<uint8_t> data) {
  if (s.motor_count > kMaxMotors || s.sensor_count > kMaxSensors ||
      s.digital_input_count > kMaxDigitalInputs ||
      s.digital_output_count > kMaxDigitalOutputs ||
      s.analog_input_count > kMaxAnalogInputs ||
      s.encoder_count > kMaxEncoders || s.pwm_output_count > kMaxPwmOutputs ||
      s.led_count > kMaxLeds || s.build.program > kLastGatewayProgram ||
      s.health.can_bus_count > kMaxCanBuses ||
      s.health.can_bus_index >=
          std::max<std::size_t>(s.health.can_bus_count, 1) ||
      s.health.can_bus.read_state > kLastCanBusReadState) {
    return 0;
  }
  Writer w{{data}};
  w.Int(s.config_id, 8);
  w.Int(s.boot_id, 8);
  w.Int(s.epoch, 8);
  w.Int(s.sample_time_us, 8);
  w.Int(s.last_command_sequence, 8);
  w.Int(s.clock_probe_time_us, 8);
  w.Int(s.sequence, 8);
  w.Int(s.build.revision, 8);
  w.Int(static_cast<uint8_t>(s.build.program), 1);
  w.Int(s.build.dirty ? 1 : 0, 1);
  w.Int(s.flags, 4);
  w.Int(s.motor_count, 1);
  w.Int(s.sensor_count, 1);
  w.Int(s.digital_input_count, 1);
  w.Int(s.digital_output_count, 1);
  w.Int(s.analog_input_count, 1);
  w.Int(s.encoder_count, 1);
  w.Int(s.pwm_output_count, 1);
  w.Int(s.led_count, 1);
  for (std::size_t i = 0; i < s.motor_count; ++i) {
    const auto& m = s.motors[i];
    w.Int(m.id, 2);
    w.Int(m.valid ? 1 : 0, 1);
    w.Real(m.position_rot);
    w.Real(m.velocity_rps);
    w.Millivolts(m.voltage);
    w.Tenths(m.stator_current_a);
    w.AgeUs(m.position_age_us);
    w.AgeUs(m.velocity_age_us);
    w.Int(m.fault_flags, 4);
    w.Tenths(m.temperature_c);
    w.Tenths(m.supply_current_a);
  }
  for (std::size_t i = 0; i < s.sensor_count; ++i) {
    const auto& x = s.sensors[i];
    w.Int(x.id, 2);
    w.Int((x.valid ? 1u : 0u) | (x.detected ? 2u : 0u), 1);
    w.Real(x.position_rot);
    w.RealFloat(x.velocity_rps);
    w.RealFloat(x.pitch_rot);
    w.RealFloat(x.roll_rot);
    w.AgeUs(x.position_age_us);
    w.AgeUs(x.velocity_age_us);
  }
  for (std::size_t i = 0; i < s.digital_input_count; ++i) {
    WriteDigitalSample(w, s.digital_inputs[i]);
  }
  for (std::size_t i = 0; i < s.digital_output_count; ++i) {
    WriteDigitalSample(w, s.digital_outputs[i]);
  }
  for (std::size_t i = 0; i < s.analog_input_count; ++i) {
    const auto& a = s.analog_inputs[i];
    w.Int(a.id, 2);
    w.Int(a.valid ? 1 : 0, 1);
    w.Real(a.voltage);
    w.AgeUs(a.age_us);
  }
  for (std::size_t i = 0; i < s.encoder_count; ++i) {
    const auto& e = s.encoders[i];
    w.Int(e.id, 2);
    w.Int(e.valid ? 1 : 0, 1);
    w.Real(e.position_rot);
    w.Real(e.velocity_rps);
    w.AgeUs(e.age_us);
  }
  for (std::size_t i = 0; i < s.pwm_output_count; ++i) {
    const auto& p = s.pwm_outputs[i];
    w.Int(p.id, 2);
    w.Int(p.valid ? 1 : 0, 1);
    w.RealFloat(p.output);
  }
  for (std::size_t i = 0; i < s.led_count; ++i) {
    const auto& l = s.leds[i];
    w.Int(l.id, 2);
    w.Int(l.valid ? 1 : 0, 1);
  }
  w.Int(s.health.valid ? 1 : 0, 1);
  w.Real(s.health.battery_v);
  w.Int(s.health.brownout ? 1 : 0, 1);
  w.Int(s.health.can_bus_count, 1);
  w.Int(s.health.can_bus_index, 1);
  const CanBusSample& bus = s.health.can_bus;
  w.Int(static_cast<uint8_t>(bus.read_state), 1);
  w.Float(bus.utilization_frac);
  w.Int(bus.bus_off_count, 4);
  w.Int(bus.transmit_buffer_full_count, 4);
  w.Int(bus.receive_error_count, 1);
  w.Int(bus.transmit_error_count, 1);
  w.Int(bus.read_failure_count, 4);
  w.Int(s.counters.rejected_command_count, 4);
  w.Int(s.counters.neutralized_motor_count, 4);
  w.Int(s.counters.apply_failure_count, 4);
  w.Int(s.counters.device_reset_count, 4);
  return w.ok ? w.pos : 0;
}
}  // namespace detail
std::size_t Encode(const State& s, std::span<uint8_t> data) {
  State sanitized = s;
  ReplaceNonFinite(sanitized);
  return detail::EncodeUnsanitizedState(sanitized, data);
}
bool Decode(std::span<const uint8_t> data, State& out) {
  State s{};
  Reader r{{data}};
  s.config_id = r.Int(8);
  s.boot_id = r.Int(8);
  s.epoch = r.Int(8);
  s.sample_time_us = r.Int(8);
  s.last_command_sequence = r.Int(8);
  s.clock_probe_time_us = r.Int(8);
  s.sequence = r.Int(8);
  s.build.revision = r.Int(8);
  const auto program = r.Int(1);
  const auto dirty = r.Int(1);
  if (program > static_cast<uint8_t>(kLastGatewayProgram) || dirty > 1) {
    return false;
  }
  s.build.program = static_cast<GatewayProgram>(program);
  s.build.dirty = dirty == 1;
  s.flags = r.Int(4);
  s.motor_count = r.Int(1);
  s.sensor_count = r.Int(1);
  s.digital_input_count = r.Int(1);
  s.digital_output_count = r.Int(1);
  s.analog_input_count = r.Int(1);
  s.encoder_count = r.Int(1);
  s.pwm_output_count = r.Int(1);
  s.led_count = r.Int(1);
  if (s.motor_count > kMaxMotors || s.sensor_count > kMaxSensors ||
      s.digital_input_count > kMaxDigitalInputs ||
      s.digital_output_count > kMaxDigitalOutputs ||
      s.analog_input_count > kMaxAnalogInputs ||
      s.encoder_count > kMaxEncoders || s.pwm_output_count > kMaxPwmOutputs ||
      s.led_count > kMaxLeds) {
    return false;
  }
  for (std::size_t i = 0; i < s.motor_count; ++i) {
    auto& m = s.motors[i];
    m.id = r.Int(2);
    auto valid = r.Int(1);
    if (valid > 1) return false;
    m.valid = (valid == 1);
    m.position_rot = r.Real();
    m.velocity_rps = r.Real();
    m.voltage = r.Millivolts();
    m.stator_current_a = r.Tenths();
    m.position_age_us = r.AgeUs();
    m.velocity_age_us = r.AgeUs();
    m.fault_flags = r.Int(4);
    m.temperature_c = r.Tenths();
    m.supply_current_a = r.Tenths();
  }
  for (std::size_t i = 0; i < s.sensor_count; ++i) {
    auto& x = s.sensors[i];
    x.id = r.Int(2);
    auto flags = r.Int(1);
    if (flags > 3) return false;
    x.valid = (flags & 1u) != 0;
    x.detected = (flags & 2u) != 0;
    x.position_rot = r.Real();
    x.velocity_rps = r.Float();
    x.pitch_rot = r.Float();
    x.roll_rot = r.Float();
    x.position_age_us = r.AgeUs();
    x.velocity_age_us = r.AgeUs();
  }
  for (std::size_t i = 0; i < s.digital_input_count; ++i) {
    if (!ReadDigitalSample(r, s.digital_inputs[i])) return false;
  }
  for (std::size_t i = 0; i < s.digital_output_count; ++i) {
    if (!ReadDigitalSample(r, s.digital_outputs[i])) return false;
  }
  for (std::size_t i = 0; i < s.analog_input_count; ++i) {
    auto& a = s.analog_inputs[i];
    a.id = r.Int(2);
    auto valid = r.Int(1);
    if (valid > 1) return false;
    a.valid = (valid == 1);
    a.voltage = r.Real();
    a.age_us = r.AgeUs();
  }
  for (std::size_t i = 0; i < s.encoder_count; ++i) {
    auto& e = s.encoders[i];
    e.id = r.Int(2);
    auto valid = r.Int(1);
    if (valid > 1) return false;
    e.valid = (valid == 1);
    e.position_rot = r.Real();
    e.velocity_rps = r.Real();
    e.age_us = r.AgeUs();
  }
  for (std::size_t i = 0; i < s.pwm_output_count; ++i) {
    auto& p = s.pwm_outputs[i];
    p.id = r.Int(2);
    auto valid = r.Int(1);
    if (valid > 1) return false;
    p.valid = (valid == 1);
    p.output = r.Float();
  }
  for (std::size_t i = 0; i < s.led_count; ++i) {
    auto& l = s.leds[i];
    l.id = r.Int(2);
    auto valid = r.Int(1);
    if (valid > 1) return false;
    l.valid = (valid == 1);
  }
  const auto health_valid = r.Int(1);
  s.health.battery_v = r.Real();
  const auto brownout = r.Int(1);
  const auto bus_count = r.Int(1);
  const auto bus_index = r.Int(1);
  const auto read_state = r.Int(1);
  CanBusSample& bus = s.health.can_bus;
  bus.utilization_frac = r.Float();
  bus.bus_off_count = r.Int(4);
  bus.transmit_buffer_full_count = r.Int(4);
  bus.receive_error_count = r.Int(1);
  bus.transmit_error_count = r.Int(1);
  bus.read_failure_count = r.Int(4);
  if (health_valid > 1 || brownout > 1 || bus_count > kMaxCanBuses ||
      bus_index >= std::max<uint64_t>(bus_count, 1) ||
      read_state > static_cast<uint8_t>(kLastCanBusReadState)) {
    return false;
  }
  s.health.valid = health_valid == 1;
  s.health.brownout = brownout == 1;
  s.health.can_bus_count = static_cast<uint8_t>(bus_count);
  s.health.can_bus_index = static_cast<uint8_t>(bus_index);
  bus.read_state = static_cast<CanBusReadState>(read_state);
  s.counters.rejected_command_count = r.Int(4);
  s.counters.neutralized_motor_count = r.Int(4);
  s.counters.apply_failure_count = r.Int(4);
  s.counters.device_reset_count = r.Int(4);
  if (!r.Done()) return false;
  out = s;
  return true;
}
// The device caps in config.h are only legal while the widest encoding of each
// message still fits one frame payload. Raising a cap without headroom here
// fails the build rather than truncating a State on the wire at runtime.
static_assert(kMaxCommandSize <= protocol::kMaxPayloadSize);
static_assert(kMaxStateSize <= protocol::kMaxPayloadSize);
}  // namespace talos::hardware
