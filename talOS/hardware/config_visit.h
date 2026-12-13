#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "config.h"

namespace talos::hardware::detail {

// Validate() limits device names and CAN bus names to kMaxConfigNameLength
// bytes. Text fields also carry a two-byte length prefix.
inline constexpr std::size_t kConfigTextLengthBytes = 2;
inline constexpr std::size_t kMaxConfigTextBytes =
    kConfigTextLengthBytes + kMaxConfigNameLength;

// Single-source wire field schema for hardware::Config.
//
// Operates on member pointers so that:
//  - ConfigMaxSizeVisitor computes kMaxSerializedConfigSize at compile time in
//    C++20 without constructing a Config (FixedString and std::string fields
//    are not constexpr in C++20);
//  - ConfigWriteVisitor streams wire bytes into ByteWriter, SpanByteWriter, or
//    HashSink (ConfigurationId), making wire-vs-hash drift impossible;
//  - ConfigReadVisitor decodes and validates the exact same field sequence.
//
// Six legacy bool flags (commissioned, motor inverted/brake/continuous_wrap/
// soft_limits, sensor inverted) use LenientBool to preserve
// protocol::kProtocolVersion compatibility (docs/DATA_FLOW.md).

template <typename Visitor>
constexpr void VisitGainsFields(Visitor& v) {
  v.Real(&Gains::p);
  v.Real(&Gains::i);
  v.Real(&Gains::d);
  v.Real(&Gains::s);
  v.Real(&Gains::v);
  v.Real(&Gains::a);
  v.Real(&Gains::g);
  v.Enum(&Gains::gravity_type, GravityType::kElevatorStatic,
         GravityType::kArmCosine);
}

template <typename Visitor>
constexpr void VisitMotorFields(Visitor& v) {
  v.Uint16(&MotorConfig::id);
  v.Text(&MotorConfig::name);
  v.Int32(&MotorConfig::can_id);
  v.Text(&MotorConfig::bus);
  v.LenientBool(&MotorConfig::inverted);
  v.LenientBool(&MotorConfig::brake);
  v.Uint16(&MotorConfig::master_id);
  v.Bool(&MotorConfig::oppose_master);
  v.Real(&MotorConfig::supply_limit_a);
  v.Real(&MotorConfig::stator_limit_a);
  v.Real(&MotorConfig::max_voltage);
  v.Enum(&MotorConfig::feedback, Feedback::kRotor, Feedback::kSyncCANcoder);
  v.Uint16(&MotorConfig::feedback_sensor_id);
  v.Real(&MotorConfig::rotor_to_sensor_ratio);
  v.Real(&MotorConfig::sensor_to_mechanism_ratio);
  v.LenientBool(&MotorConfig::continuous_wrap);
  v.LenientBool(&MotorConfig::soft_limits);
  v.Real(&MotorConfig::reverse_limit_rot);
  v.Real(&MotorConfig::forward_limit_rot);
  v.Enum(&MotorConfig::forward_limit_switch, LimitSwitch::kNormallyOpen,
         LimitSwitch::kDisabled);
  v.Enum(&MotorConfig::reverse_limit_switch, LimitSwitch::kNormallyOpen,
         LimitSwitch::kDisabled);
  v.Real(&MotorConfig::max_velocity_rps);
  v.Real(&MotorConfig::cruise_velocity_rps);
  v.Real(&MotorConfig::acceleration_rps2);
  v.Real(&MotorConfig::jerk_rps3);
  v.Real(&MotorConfig::motion_magic_expo_kv);
  v.Real(&MotorConfig::motion_magic_expo_ka);
  v.FixedArray(&MotorConfig::slots, [](auto& sub) { VisitGainsFields(sub); });
  v.Enum(&MotorConfig::controller, ControllerKind::kTalonFX,
         ControllerKind::kTalonFXS);
  v.Enum(&MotorConfig::motor_arrangement, MotorArrangement::kNone,
         MotorArrangement::kVortexJst);
  v.Bool(&MotorConfig::foc);
  v.Real(&MotorConfig::max_torque_current_a);
}

template <typename Visitor>
constexpr void VisitSensorFields(Visitor& v) {
  v.Uint16(&SensorConfig::id);
  v.Text(&SensorConfig::name);
  v.Enum(&SensorConfig::kind, SensorKind::kCANcoder, SensorKind::kCANrange);
  v.Int32(&SensorConfig::can_id);
  v.Text(&SensorConfig::bus);
  v.LenientBool(&SensorConfig::inverted);
  v.Real(&SensorConfig::offset_rot);
  v.Real(&SensorConfig::mount_pitch_rot);
  v.Real(&SensorConfig::mount_roll_rot);
  v.Real(&SensorConfig::proximity_threshold_m);
  v.Real(&SensorConfig::proximity_hysteresis_m);
  v.Real(&SensorConfig::min_signal_strength);
  v.Real(&SensorConfig::fov_center_x_deg);
  v.Real(&SensorConfig::fov_center_y_deg);
  v.Real(&SensorConfig::fov_range_x_deg);
  v.Real(&SensorConfig::fov_range_y_deg);
}

template <typename Visitor>
constexpr void VisitDigitalInputFields(Visitor& v) {
  v.Uint16(&DigitalInputConfig::id);
  v.Text(&DigitalInputConfig::name);
  v.Int32(&DigitalInputConfig::dio);
}

template <typename Visitor>
constexpr void VisitDigitalOutputFields(Visitor& v) {
  v.Uint16(&DigitalOutputConfig::id);
  v.Text(&DigitalOutputConfig::name);
  v.Int32(&DigitalOutputConfig::dio);
}

template <typename Visitor>
constexpr void VisitAnalogInputFields(Visitor& v) {
  v.Uint16(&AnalogInputConfig::id);
  v.Text(&AnalogInputConfig::name);
  v.Int32(&AnalogInputConfig::channel);
}

template <typename Visitor>
constexpr void VisitEncoderFields(Visitor& v) {
  v.Uint16(&EncoderConfig::id);
  v.Text(&EncoderConfig::name);
  v.Enum(&EncoderConfig::kind, EncoderKind::kQuadrature,
         EncoderKind::kDutyCycle);
  v.Int32(&EncoderConfig::dio_a);
  v.Int32(&EncoderConfig::dio_b);
  v.Real(&EncoderConfig::counts_per_rev);
  v.Real(&EncoderConfig::offset_rot);
}

template <typename Visitor>
constexpr void VisitPwmFields(Visitor& v) {
  v.Uint16(&PwmConfig::id);
  v.Text(&PwmConfig::name);
  v.Int32(&PwmConfig::channel);
}

template <typename Visitor>
constexpr void VisitLedFields(Visitor& v) {
  v.Uint16(&LedConfig::id);
  v.Text(&LedConfig::name);
  v.Int32(&LedConfig::can_id);
  v.Text(&LedConfig::bus);
  v.Enum(&LedConfig::strip_type, LedStripType::kGrb, LedStripType::kBrgw);
  v.Real(&LedConfig::brightness);
  v.Uint16(&LedConfig::led_count);
}

template <typename Visitor>
constexpr void VisitConfig(Visitor& v) {
  v.Uint32(&Config::period_us);
  v.Uint32(&Config::command_timeout_us);
  v.Real(&Config::status_hz);
  v.LenientBool(&Config::commissioned);
  v.List(&Config::motors, kMaxMotors, [](auto& sub) { VisitMotorFields(sub); });
  v.List(&Config::sensors, kMaxSensors,
         [](auto& sub) { VisitSensorFields(sub); });
  v.List(&Config::digital_inputs, kMaxDigitalInputs,
         [](auto& sub) { VisitDigitalInputFields(sub); });
  v.List(&Config::digital_outputs, kMaxDigitalOutputs,
         [](auto& sub) { VisitDigitalOutputFields(sub); });
  v.List(&Config::analog_inputs, kMaxAnalogInputs,
         [](auto& sub) { VisitAnalogInputFields(sub); });
  v.List(&Config::encoders, kMaxEncoders,
         [](auto& sub) { VisitEncoderFields(sub); });
  v.List(&Config::pwm_outputs, kMaxPwmOutputs,
         [](auto& sub) { VisitPwmFields(sub); });
  v.List(&Config::leds, kMaxLeds, [](auto& sub) { VisitLedFields(sub); });
}

struct ConfigMaxSizeVisitor {
  std::size_t bytes{0};

  template <typename T>
  constexpr void Uint16(uint16_t T::*) noexcept {
    bytes += sizeof(uint16_t);
  }
  template <typename T>
  constexpr void Uint32(uint32_t T::*) noexcept {
    bytes += sizeof(uint32_t);
  }
  template <typename T>
  constexpr void Int32(int T::*) noexcept {
    bytes += sizeof(int32_t);
  }
  template <typename T>
  constexpr void Real(double T::*) noexcept {
    bytes += sizeof(double);
  }
  template <typename T>
  constexpr void Bool(bool T::*) noexcept {
    bytes += 1;
  }
  template <typename T>
  constexpr void LenientBool(bool T::*) noexcept {
    bytes += 1;
  }
  template <typename T, typename E>
  constexpr void Enum(E T::*, E, E) noexcept {
    bytes += 1;
  }
  template <typename T>
  constexpr void Text(ConfigString T::*) noexcept {
    bytes += kMaxConfigTextBytes;
  }
  template <typename T, typename Elem, std::size_t N, typename Fn>
  constexpr void FixedArray(std::array<Elem, N> T::*, Fn&& fn) noexcept {
    ConfigMaxSizeVisitor sub{};
    fn(sub);
    bytes += N * sub.bytes;
  }
  template <typename T, typename Elem, std::size_t Cap, typename Fn>
  constexpr void List(FixedVector<Elem, Cap> T::*, std::size_t max_count,
                      Fn&& fn) noexcept {
    ConfigMaxSizeVisitor sub{};
    fn(sub);
    bytes += sizeof(uint16_t) + max_count * sub.bytes;
  }
};

constexpr std::size_t ComputeMaxSerializedConfigSize() noexcept {
  ConfigMaxSizeVisitor sizer{};
  VisitConfig(sizer);
  return sizer.bytes;
}

template <typename Sink, typename T>
struct ConfigWriteVisitor {
  Sink& sink;
  const T& obj;

  void Uint16(uint16_t T::*m) { sink.Int(obj.*m, 2); }
  void Uint32(uint32_t T::*m) { sink.Int(obj.*m, 4); }
  void Int32(int T::*m) { sink.Int(static_cast<uint32_t>(obj.*m), 4); }
  void Real(double T::*m) { sink.Real(obj.*m); }
  void Bool(bool T::*m) { sink.Int((obj.*m) ? 1 : 0, 1); }
  void LenientBool(bool T::*m) { sink.Int((obj.*m) ? 1 : 0, 1); }
  template <typename E>
  void Enum(E T::*m, E, E) {
    sink.Int(static_cast<uint8_t>(obj.*m), 1);
  }
  void Text(ConfigString T::*m) { sink.Text(obj.*m); }
  template <typename Elem, std::size_t N, typename Fn>
  void FixedArray(std::array<Elem, N> T::*m, Fn&& fn) {
    for (const auto& elem : obj.*m) {
      ConfigWriteVisitor<Sink, Elem> sub{sink, elem};
      fn(sub);
    }
  }
  template <typename Elem, std::size_t Cap, typename Fn>
  void List(FixedVector<Elem, Cap> T::*m, std::size_t /*max_count*/, Fn&& fn) {
    sink.Int((obj.*m).size(), 2);
    for (const auto& elem : obj.*m) {
      ConfigWriteVisitor<Sink, Elem> sub{sink, elem};
      fn(sub);
    }
  }
};

template <typename Reader, typename T>
struct ConfigReadVisitor {
  Reader& reader;
  T& obj;

  void Uint16(uint16_t T::*m) noexcept {
    obj.*m = static_cast<uint16_t>(reader.Int(2));
  }
  void Uint32(uint32_t T::*m) noexcept {
    obj.*m = static_cast<uint32_t>(reader.Int(4));
  }
  void Int32(int T::*m) noexcept { obj.*m = reader.Int32(); }
  void Real(double T::*m) noexcept { obj.*m = reader.Real(); }
  void LenientBool(bool T::*m) noexcept { obj.*m = (reader.Int(1) == 1); }
  void Bool(bool T::*m) noexcept {
    const auto raw = reader.Int(1);
    if (raw > 1) {
      reader.ok = false;
      return;
    }
    obj.*m = (raw != 0);
  }
  template <typename E>
  void Enum(E T::*m, E min_val, E max_val) noexcept {
    const auto raw = reader.Int(1);
    if (raw < static_cast<uint8_t>(min_val) ||
        raw > static_cast<uint8_t>(max_val)) {
      reader.ok = false;
      return;
    }
    obj.*m = static_cast<E>(raw);
  }
  void Text(ConfigString T::*m) noexcept { obj.*m = reader.Text(); }
  template <typename Elem, std::size_t N, typename Fn>
  void FixedArray(std::array<Elem, N> T::*m, Fn&& fn) noexcept {
    for (auto& elem : obj.*m) {
      if (!reader.ok) return;
      ConfigReadVisitor<Reader, Elem> sub{reader, elem};
      fn(sub);
    }
  }
  template <typename Elem, std::size_t Cap, typename Fn>
  void List(FixedVector<Elem, Cap> T::*m, std::size_t max_count,
            Fn&& fn) noexcept {
    if (!reader.ok) return;
    const auto count = reader.Int(2);
    if (!reader.ok || count > max_count || count > Cap) {
      reader.ok = false;
      return;
    }
    (obj.*m).resize(count);
    for (std::size_t i = 0; i < count; ++i) {
      if (!reader.ok) return;
      ConfigReadVisitor<Reader, Elem> sub{reader, (obj.*m)[i]};
      fn(sub);
    }
  }
};

}  // namespace talos::hardware::detail
