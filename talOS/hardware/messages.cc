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

template <bool CheckFinite>
struct Writer : driver_station::LittleEndianWriter {
  void Real(double x) {
    if constexpr (CheckFinite) {
      if (!std::isfinite(x)) {
        ok = false;
        return;
      }
    }
    Int(std::bit_cast<uint64_t>(x), 8);
  }
  void Float(float x) {
    if constexpr (CheckFinite) {
      if (!std::isfinite(x)) {
        ok = false;
        return;
      }
    }
    Int(std::bit_cast<uint32_t>(x), 4);
  }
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

template <typename WriterT>
struct EncodeVisitor {
  WriterT& w;
  bool Ok() const noexcept { return w.ok; }
  void U8(uint8_t v) { w.Int(v, 1); }
  void U8Max(uint8_t v, uint8_t /*max_val*/) { w.Int(v, 1); }
  void U8Count(uint16_t v, std::size_t /*max_val*/) { w.Int(v, 1); }
  void U16(uint16_t v) { w.Int(v, 2); }
  void U16Count(uint16_t v, std::size_t /*max_val*/) { w.Int(v, 2); }
  void U32(uint32_t v) { w.Int(v, 4); }
  void U64(uint64_t v) { w.Int(v, 8); }
  void Bool(bool v) { w.Int(v ? 1 : 0, 1); }
  void Flags2(bool bit0, bool bit1) {
    w.Int((bit0 ? 1u : 0u) | (bit1 ? 2u : 0u), 1);
  }
  template <typename E>
  void Enum(E v, E /*max_val*/) {
    w.Int(static_cast<uint8_t>(v), 1);
  }
  void Real(double v) { w.Real(v); }
  void Float(float v) { w.Float(v); }
  void RealFloat(double v) { w.RealFloat(v); }
  void Millivolts(double v) { w.Millivolts(v); }
  void Tenths(double v) { w.Tenths(v); }
  void AgeUs(uint32_t v) { w.AgeUs(v); }
  void Pwm(const PwmRequest& p) {
    w.Int(p.id, 2);
    w.Int(static_cast<uint8_t>(p.mode), 1);
    if (p.mode == PwmMode::kOff) {
      w.Int(0, 8);
    } else {
      w.Real(p.output);
    }
  }
  void Led(const LedRequest& l) {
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
};

struct DecodeVisitor {
  Reader& r;
  bool Ok() const noexcept { return r.ok; }
  void U8(uint8_t& v) { v = static_cast<uint8_t>(r.Int(1)); }
  void U8Max(uint8_t& v, uint8_t max_val) {
    const auto raw = r.Int(1);
    if (raw > max_val) {
      r.ok = false;
      return;
    }
    v = static_cast<uint8_t>(raw);
  }
  void U8Count(uint16_t& v, std::size_t max_val) {
    const auto raw = r.Int(1);
    if (raw > max_val) {
      r.ok = false;
      return;
    }
    v = static_cast<uint16_t>(raw);
  }
  void U16(uint16_t& v) { v = static_cast<uint16_t>(r.Int(2)); }
  void U16Count(uint16_t& v, std::size_t max_val) {
    const auto raw = r.Int(2);
    if (raw > max_val) {
      r.ok = false;
      return;
    }
    v = static_cast<uint16_t>(raw);
  }
  void U32(uint32_t& v) { v = static_cast<uint32_t>(r.Int(4)); }
  void U64(uint64_t& v) { v = r.Int(8); }
  void Bool(bool& v) {
    const auto raw = r.Int(1);
    if (raw > 1) {
      r.ok = false;
      return;
    }
    v = (raw == 1);
  }
  void Flags2(bool& bit0, bool& bit1) {
    const auto flags = r.Int(1);
    if (flags > 3) {
      r.ok = false;
      return;
    }
    bit0 = (flags & 1u) != 0;
    bit1 = (flags & 2u) != 0;
  }
  template <typename E>
  void Enum(E& v, E max_val) {
    const auto raw = r.Int(1);
    if (raw > static_cast<uint8_t>(max_val)) {
      r.ok = false;
      return;
    }
    v = static_cast<E>(raw);
  }
  void Real(double& v) { v = r.Real(); }
  void Float(float& v) { v = r.Float(); }
  void RealFloat(double& v) { v = r.Float(); }
  void Millivolts(double& v) { v = r.Millivolts(); }
  void Tenths(double& v) { v = r.Tenths(); }
  void AgeUs(uint32_t& v) { v = r.AgeUs(); }
  void Pwm(PwmRequest& p) {
    p.id = static_cast<uint16_t>(r.Int(2));
    p.mode = static_cast<PwmMode>(r.Int(1));
    p.output = r.Real();
    if (!PwmRequestCanonical(p)) r.ok = false;
  }
  void Led(LedRequest& l) {
    l.id = static_cast<uint16_t>(r.Int(2));
    l.mode = static_cast<LedMode>(r.Int(1));
    l.r = static_cast<uint8_t>(r.Int(1));
    l.g = static_cast<uint8_t>(r.Int(1));
    l.b = static_cast<uint8_t>(r.Int(1));
    l.w = static_cast<uint8_t>(r.Int(1));
    l.start_index = static_cast<uint16_t>(r.Int(2));
    l.count = static_cast<uint16_t>(r.Int(2));
    l.rate_hz = r.Float();
    l.brightness = static_cast<uint8_t>(r.Int(1));
    if (!LedRequestCanonical(l)) r.ok = false;
  }
};

template <typename Visitor, typename CommandRef>
void VisitCommand(Visitor& v, CommandRef& c) {
  v.U64(c.config_id);
  v.U64(c.boot_id);
  v.U64(c.epoch);
  v.U64(c.observed_time_us);
  v.U16Count(c.count, kMaxMotors);
  v.U16Count(c.digital_output_count, kMaxDigitalOutputs);
  v.U16Count(c.pwm_output_count, kMaxPwmOutputs);
  v.U16Count(c.led_count, kMaxLeds);
  if (!v.Ok()) return;
  for (std::size_t i = 0; i < c.count; ++i) {
    auto& m = c.motors[i];
    v.U16(m.id);
    v.Enum(m.mode, kLastMode);
    v.U8Max(m.slot, 2);
    v.Real(m.demand);
    v.Real(m.feedforward_v);
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    auto& d = c.digital_outputs[i];
    v.U16(d.id);
    v.Bool(d.value);
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    v.Pwm(c.pwm_outputs[i]);
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    v.Led(c.leds[i]);
  }
}

template <typename Visitor, typename StateRef>
void VisitState(Visitor& v, StateRef& s) {
  v.U64(s.config_id);
  v.U64(s.boot_id);
  v.U64(s.epoch);
  v.U64(s.sample_time_us);
  v.U64(s.last_command_sequence);
  v.U64(s.clock_probe_time_us);
  v.U64(s.sequence);
  v.U64(s.build.revision);
  v.Enum(s.build.program, kLastGatewayProgram);
  v.Bool(s.build.dirty);
  v.U32(s.flags);
  v.U8Count(s.motor_count, kMaxMotors);
  v.U8Count(s.sensor_count, kMaxSensors);
  v.U8Count(s.digital_input_count, kMaxDigitalInputs);
  v.U8Count(s.digital_output_count, kMaxDigitalOutputs);
  v.U8Count(s.analog_input_count, kMaxAnalogInputs);
  v.U8Count(s.encoder_count, kMaxEncoders);
  v.U8Count(s.pwm_output_count, kMaxPwmOutputs);
  v.U8Count(s.led_count, kMaxLeds);
  if (!v.Ok()) return;
  for (std::size_t i = 0; i < s.motor_count; ++i) {
    auto& m = s.motors[i];
    v.U16(m.id);
    v.Bool(m.valid);
    v.Real(m.position_rot);
    v.Real(m.velocity_rps);
    v.Millivolts(m.voltage);
    v.Tenths(m.stator_current_a);
    v.AgeUs(m.position_age_us);
    v.AgeUs(m.velocity_age_us);
    v.U32(m.fault_flags);
    v.Tenths(m.temperature_c);
    v.Tenths(m.supply_current_a);
  }
  for (std::size_t i = 0; i < s.sensor_count; ++i) {
    auto& x = s.sensors[i];
    v.U16(x.id);
    v.Flags2(x.valid, x.detected);
    v.Real(x.position_rot);
    v.RealFloat(x.velocity_rps);
    v.RealFloat(x.pitch_rot);
    v.RealFloat(x.roll_rot);
    v.AgeUs(x.position_age_us);
    v.AgeUs(x.velocity_age_us);
  }
  for (std::size_t i = 0; i < s.digital_input_count; ++i) {
    auto& d = s.digital_inputs[i];
    v.U16(d.id);
    v.Flags2(d.valid, d.value);
  }
  for (std::size_t i = 0; i < s.digital_output_count; ++i) {
    auto& d = s.digital_outputs[i];
    v.U16(d.id);
    v.Flags2(d.valid, d.value);
  }
  for (std::size_t i = 0; i < s.analog_input_count; ++i) {
    auto& a = s.analog_inputs[i];
    v.U16(a.id);
    v.Bool(a.valid);
    v.Real(a.voltage);
    v.AgeUs(a.age_us);
  }
  for (std::size_t i = 0; i < s.encoder_count; ++i) {
    auto& e = s.encoders[i];
    v.U16(e.id);
    v.Bool(e.valid);
    v.Real(e.position_rot);
    v.Real(e.velocity_rps);
    v.AgeUs(e.age_us);
  }
  for (std::size_t i = 0; i < s.pwm_output_count; ++i) {
    auto& p = s.pwm_outputs[i];
    v.U16(p.id);
    v.Bool(p.valid);
    v.RealFloat(p.output);
  }
  for (std::size_t i = 0; i < s.led_count; ++i) {
    auto& l = s.leds[i];
    v.U16(l.id);
    v.Bool(l.valid);
  }
  v.Bool(s.health.valid);
  v.Real(s.health.battery_v);
  v.Bool(s.health.brownout);
  v.U8Max(s.health.can_bus_count, static_cast<uint8_t>(kMaxCanBuses));
  const uint8_t max_bus_index =
      s.health.can_bus_count > 0
          ? static_cast<uint8_t>(s.health.can_bus_count - 1)
          : uint8_t{0};
  v.U8Max(s.health.can_bus_index, max_bus_index);
  auto& bus = s.health.can_bus;
  v.Enum(bus.read_state, kLastCanBusReadState);
  v.Float(bus.utilization_frac);
  v.U32(bus.bus_off_count);
  v.U32(bus.transmit_buffer_full_count);
  v.U8(bus.receive_error_count);
  v.U8(bus.transmit_error_count);
  v.U32(bus.read_failure_count);
  v.U32(s.counters.rejected_command_count);
  v.U32(s.counters.neutralized_motor_count);
  v.U32(s.counters.apply_failure_count);
  v.U32(s.counters.device_reset_count);
}
template <bool CheckFinite>
std::size_t EncodeStateWith(const State& s, std::span<uint8_t> data) {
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
  Writer<CheckFinite> w{{data}};
  EncodeVisitor<Writer<CheckFinite>> visitor{w};
  VisitState(visitor, s);
  return w.ok ? w.pos : 0;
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
  Writer<false> w{{data}};
  EncodeVisitor<Writer<false>> visitor{w};
  VisitCommand(visitor, c);
  return w.ok ? w.pos : 0;
}
bool Decode(std::span<const uint8_t> data, Command& out) {
  Command c{};
  Reader r{{data}};
  DecodeVisitor visitor{r};
  VisitCommand(visitor, c);
  if (!r.Done()) return false;
  out = c;
  return true;
}
namespace detail {
std::size_t EncodeUnsanitizedState(const State& s, std::span<uint8_t> data) {
  return EncodeStateWith<false>(s, data);
}
}  // namespace detail
std::size_t EncodeSanitized(const State& s, std::span<uint8_t> data) {
  return EncodeStateWith<true>(s, data);
}
std::size_t Encode(const State& s, std::span<uint8_t> data) {
  State sanitized = s;
  ReplaceNonFinite(sanitized);
  return EncodeSanitized(sanitized, data);
}
bool Decode(std::span<const uint8_t> data, State& out) {
  State s{};
  Reader r{{data}};
  DecodeVisitor visitor{r};
  VisitState(visitor, s);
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
