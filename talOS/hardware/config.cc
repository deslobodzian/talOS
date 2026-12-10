#include "config.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "../driver_station/driver_station.h"

namespace talos::hardware {
namespace {
constexpr std::size_t kMaxTotalDevices =
    kMaxMotors + kMaxSensors + kMaxDigitalInputs + kMaxDigitalOutputs +
    kMaxAnalogInputs + kMaxEncoders + kMaxPwmOutputs + kMaxLeds;
constexpr double kCanRangeMaxThresholdM = 4.0;
constexpr double kCanRangeMaxHysteresisM = 1.0;
constexpr double kCanRangeMaxFovCenterDeg = 11.8;
constexpr double kCanRangeMinFovRangeDeg = 6.75;
constexpr double kCanRangeMaxFovRangeDeg = 27.0;
constexpr uint16_t kMaxCandleExternalLeds = 512;

bool EqualIgnoringAsciiCase(std::string_view a, std::string_view b) noexcept {
  const auto lower = [](char ch) {
    return ch >= 'A' && ch <= 'Z' ? static_cast<char>(ch - 'A' + 'a') : ch;
  };
  return a.size() == b.size() &&
         std::equal(a.begin(), a.end(), b.begin(),
                    [&](char x, char y) { return lower(x) == lower(y); });
}

bool Positive(double x) noexcept { return std::isfinite(x) && x > 0; }

// `x` as the shorter of %.15g and %.17g that reads back as `x`, so a value
// just past a bound is not printed as the bound.
using NumberText = std::array<char, 32>;
NumberText FormatNumberInto(double x) noexcept {
  NumberText text{};
  std::snprintf(text.data(), text.size(), "%.15g", x);
  if (std::strtod(text.data(), nullptr) != x) {
    std::snprintf(text.data(), text.size(), "%.17g", x);
  }
  return text;
}

std::string FormatNumber(double x) { return FormatNumberInto(x).data(); }

// A refused key: "<what> <key> = <value> <rule>", <what> naming the device
// ("motor 'lift'") or the table ("[robot]").
[[noreturn]] void ThrowKey(std::string_view what, std::string_view key,
                           double value, std::string_view rule) {
  throw std::invalid_argument(std::string{what} + " " + std::string{key} +
                              " = " + FormatNumber(value) + " " +
                              std::string{rule});
}

// The device holding a RoboRIO pin, as a refusal names it: {"digital input",
// "home"}. An empty name is a free pin.
using PinOwner = std::pair<std::string_view, std::string_view>;

// A second claim of a pin: "<kind> '<name>' <key> = <channel> uses
// <pin_kind> <pin>, which <owner kind> '<owner name>' also uses".
[[noreturn]] void ThrowPinClaimedTwice(std::string_view kind,
                                       std::string_view name,
                                       std::string_view key, int channel,
                                       std::string_view pin_kind, int pin,
                                       const PinOwner& owner) {
  std::string why =
      std::string{kind} + " '" + std::string{name} + "' " + std::string{key} +
      " = " + std::to_string(channel) + " uses " + std::string{pin_kind} + " " +
      std::to_string(pin) + ", which " + std::string{owner.first} + " '" +
      std::string{owner.second} + "' also uses";
  if (kind == "PWM output" && owner.first != "PWM output") {
    why += "; the RoboRIO opens a pin as PWM or as DIO, not both";
  }
  throw std::invalid_argument(why);
}

struct Hash {
  uint64_t value{14695981039346656037ull};
  void Add(uint64_t x) noexcept {
    for (int i = 0; i < 8; ++i) {
      value = (value ^ (x & 255)) * 1099511628211ull;
      x >>= 8;
    }
  }
  void Number(double x) noexcept { Add(std::bit_cast<uint64_t>(x)); }
  void Text(std::string_view s) noexcept {
    Add(s.size());
    for (unsigned char c : s) Add(c);
  }
};

bool CanBusesImpl(const Config& c, CanBusList& out, bool throw_on_error) {
  // Each distinct bus with the first device naming it; "rio" is always
  // there. Names compare byte for byte, as the wire carries them, but two
  // that differ only by case, or "*" beside another CANivore's name, are
  // refused: Phoenix may resolve both to one CANivore, whose load and health
  // would then be split over two slots.
  constexpr std::size_t kCanDeviceCapacity =
      decltype(Config::motors)::kCapacity +
      decltype(Config::sensors)::kCapacity + decltype(Config::leds)::kCapacity;
  std::array<std::pair<std::string_view, std::string_view>,
             kCanDeviceCapacity + 1>
      buses{};
  std::size_t bus_count = 1;
  buses[0] = {"rio", "the RoboRIO itself"};
  const auto add = [&](std::string_view bus, std::string_view device) -> bool {
    for (std::size_t i = 0; i < bus_count; ++i) {
      const auto& [name, first_device] = buses[i];
      if (name == bus) return true;
      if (EqualIgnoringAsciiCase(name, bus)) {
        if (throw_on_error) {
          throw std::invalid_argument(
              "CAN buses \"" + std::string{name} + "\" (" +
              std::string{first_device} + ") and \"" + std::string{bus} +
              "\" (" + std::string{device} +
              ") differ only by case; spell one bus one way");
        }
        return false;
      }
      // "*" is any CANivore to Phoenix, so beside a CANivore's own name it
      // may be one bus spelled twice. ("RIO" was refused against "rio".)
      if ((name == "*" || bus == "*") && name != "rio" && bus != "rio") {
        if (throw_on_error) {
          throw std::invalid_argument(
              "CAN buses \"" + std::string{name} + "\" (" +
              std::string{first_device} + ") and \"" + std::string{bus} +
              "\" (" + std::string{device} +
              ") may be one CANivore: \"*\" is any CANivore; name each "
              "CANivore one way");
        }
        return false;
      }
    }
    if (bus_count >= buses.size()) return false;
    buses[bus_count++] = {bus, device};
    return true;
  };
  for (const auto& m : c.motors) {
    if (!add(m.bus, m.name)) return false;
  }
  for (const auto& s : c.sensors) {
    if (!add(s.bus, s.name)) return false;
  }
  for (const auto& l : c.leds) {
    if (!add(l.bus, l.name)) return false;
  }
  std::array<std::string_view, kCanDeviceCapacity> others{};
  const std::size_t other_count = bus_count - 1;
  for (std::size_t i = 0; i < other_count; ++i) {
    others[i] = buses[i + 1].first;
  }
  // std::string_view compares as unsigned bytes (char_traits<char>).
  std::sort(others.begin(), others.begin() + other_count);
  if (other_count > kMaxCanBuses - 1) {
    if (throw_on_error) {
      std::string names;
      for (std::size_t i = 0; i < other_count; ++i) {
        if (!names.empty()) names += ", ";
        names += others[i];
      }
      throw std::invalid_argument(
          "the config names " + std::to_string(other_count) +
          " CAN buses besides rio (" + names + "); at most " +
          std::to_string(kMaxCanBuses - 1) + " fit /hw/status");
    }
    return false;
  }
  out.names = {};
  out.names[0] = "rio";
  out.count = 1;
  for (std::size_t i = 0; i < other_count; ++i) {
    out.names[out.count++] = others[i];
  }
  return true;
}

bool ValidateImpl(const Config& c, bool throw_on_error) {
  const auto fail = [throw_on_error](const char* message) -> bool {
    if (throw_on_error) throw std::invalid_argument(message);
    return false;
  };
  // A refused key of device `name` of `kind` ("motor"), or of [robot] when
  // `kind` is empty.
  const auto refuse_key = [throw_on_error](std::string_view kind,
                                           std::string_view name,
                                           std::string_view key, double value,
                                           std::string_view rule) -> bool {
    if (throw_on_error) {
      ThrowKey(kind.empty()
                   ? std::string{"[robot]"}
                   : std::string{kind} + " '" + std::string{name} + "'",
               key, value, rule);
    }
    return false;
  };
  const auto count_fits = [throw_on_error](std::size_t count, std::size_t cap,
                                           std::string_view kind) -> bool {
    if (count <= cap) return true;
    if (throw_on_error) {
      throw std::invalid_argument(DeviceCountReason(count, kind, cap));
    }
    return false;
  };
  // No device at all is a robot brought up before its first mechanism.
  if (!(count_fits(c.motors.size(), kMaxMotors, "motors") &&
        count_fits(c.sensors.size(), kMaxSensors, "sensors") &&
        count_fits(c.digital_inputs.size(), kMaxDigitalInputs,
                   "digital inputs") &&
        count_fits(c.digital_outputs.size(), kMaxDigitalOutputs,
                   "digital outputs") &&
        count_fits(c.analog_inputs.size(), kMaxAnalogInputs, "analog inputs") &&
        count_fits(c.encoders.size(), kMaxEncoders, "encoders") &&
        count_fits(c.pwm_outputs.size(), kMaxPwmOutputs, "PWM outputs") &&
        count_fits(c.leds.size(), kMaxLeds, "LEDs"))) {
    return false;
  }
  // The RoboRIO loop's period, which its watchdog deadline follows.
  if (!(c.period_us >= 1000 && c.period_us <= 20000)) {
    if (throw_on_error) {
      ThrowKey("[robot]", "period_us", c.period_us, "is outside [1000, 20000]");
    }
    return false;
  }
  // Every node's Driver Station view expires at command_timeout_us. The
  // gateway sends a Driver Station packet on its first tick at least
  // kSamplePeriodUs after the previous one, so packets can be
  // kSamplePeriodUs + period_us apart; two such gaps leave a whole gap of
  // margin, where a shorter timeout can drop the mode between packets and
  // every Target with it. That also covers two gateway periods.
  const uint64_t min_timeout_us =
      2 * (driver_station::kSamplePeriodUs + c.period_us);
  if (c.command_timeout_us < min_timeout_us ||
      c.command_timeout_us > kMaxCommandTimeoutUs) {
    if (throw_on_error) {
      throw std::invalid_argument(
          "command_timeout_us " + std::to_string(c.command_timeout_us) +
          " is outside [" + std::to_string(min_timeout_us) + ", " +
          std::to_string(kMaxCommandTimeoutUs) +
          "]: it must span two Driver Station packet gaps of up to " +
          std::to_string(driver_station::kSamplePeriodUs) +
          " us + period_us each");
    }
    return false;
  }
  // Phoenix updates a status signal at most 1000 times a second.
  if (!(Positive(c.status_hz) && c.status_hz <= 1000)) {
    return refuse_key("", "", "status_hz", c.status_hz, "is outside (0, 1000]");
  }
  CanBusList buses{};
  if (!CanBusesImpl(c, buses, throw_on_error)) return false;
  // The gateway counts motion feedback command_timeout_us old as invalid
  // (FeedbackFresh, gate.h). Four status periods inside it, the factor an
  // actuator owner's period has too, keep a slow rate from reading as a
  // dropout at every frame.
  if (c.status_hz * static_cast<double>(c.command_timeout_us) < 4'000'000) {
    if (throw_on_error) {
      throw std::invalid_argument(
          "status_hz " + std::to_string(c.status_hz) +
          " gives fewer than four status periods per command_timeout_us " +
          std::to_string(c.command_timeout_us) +
          ": it must be at least 4000000 / command_timeout_us");
    }
    return false;
  }

  std::array<uint16_t, kMaxTotalDevices> ids{};
  std::size_t id_count = 0;
  std::array<std::string_view, kMaxTotalDevices> names{};
  std::size_t name_count = 0;
  std::array<std::pair<std::string_view, int>,
             kMaxMotors + kMaxSensors + kMaxLeds>
      addresses{};
  std::size_t address_count = 0;
  std::array<PinOwner, kMaxDioChannel + 1> dio_owners{};
  std::array<PinOwner, 8> analog_owners{};
  std::array<PinOwner, 20> pwm_owners{};
  struct CancoderOwner {
    uint16_t root_master_id{};
    std::string_view motor_name;
  };
  std::array<CancoderOwner, kMaxSensors> cancoder_owners{};

  const auto insert_id = [&](uint16_t id) {
    for (std::size_t i = 0; i < id_count; ++i) {
      if (ids[i] == id) return false;
    }
    ids[id_count++] = id;
    return true;
  };
  const auto insert_name = [&](std::string_view name) {
    for (std::size_t i = 0; i < name_count; ++i) {
      if (names[i] == name) return false;
    }
    names[name_count++] = name;
    return true;
  };
  const auto insert_address = [&](std::string_view bus, int can) {
    for (std::size_t i = 0; i < address_count; ++i) {
      if (addresses[i].first == bus && addresses[i].second == can) return false;
    }
    addresses[address_count++] = {bus, can};
    return true;
  };
  // `kind` `name`'s `key` = `channel` takes `owners[pin]`, the holder of
  // `pin_kind` `pin` ("DIO 18"), unless a device already holds it. One
  // function for every table, not a generic lambda: GCC 16 folds the
  // instantiations and reports one table's subscript against another's.
  const auto claim_pin = [&](std::span<PinOwner> owners,
                             std::string_view pin_kind, int pin,
                             std::string_view kind, std::string_view name,
                             std::string_view key, int channel) -> bool {
    // Every caller refused an out-of-range channel above, naming its key;
    // this keeps the index inside the table should one stop doing so.
    if (pin < 0 || static_cast<std::size_t>(pin) >= owners.size()) {
      return fail("RoboRIO pin outside its owner table");
    }
    PinOwner& owner = owners[static_cast<std::size_t>(pin)];
    if (owner.second.empty()) {
      owner = {kind, name};
      return true;
    }
    if (throw_on_error) {
      ThrowPinClaimedTwice(kind, name, key, channel, pin_kind, pin, owner);
    }
    return false;
  };
  // A key of a device that claims a RoboRIO digital channel: a digital input
  // or output, either quadrature channel, a duty-cycle encoder.
  const auto claim_dio = [&](std::string_view kind, std::string_view name,
                             std::string_view key, int dio) -> bool {
    if (!(dio >= 0 && dio <= kMaxDioChannel)) {
      return refuse_key(kind, name, key, dio, "is outside [0, 30]");
    }
    return claim_pin(dio_owners, "DIO", dio, kind, name, key, dio);
  };

  auto check_base = [&](uint16_t id, const ConfigString& name) -> bool {
    if (id == 0 || !insert_id(id)) {
      return fail("duplicate or zero logical device ID");
    }
    if (name.empty() || name.overflowed() ||
        name.size() > kMaxConfigNameLength || !insert_name(name.view())) {
      return fail("invalid or duplicate device name");
    }
    return true;
  };

  auto device = [&](std::string_view kind, uint16_t id,
                    const ConfigString& name, const ConfigString& bus,
                    int can) -> bool {
    if (!check_base(id, name)) return false;
    if (bus.empty() || bus.overflowed() || bus.size() > kMaxConfigNameLength) {
      return fail("invalid CAN bus name");
    }
    // Phoenix 6 addresses a device by an id in 0..62 (63 is broadcast).
    if (can < 0 || can > 62) {
      return refuse_key(kind, name.view(), "can_id", can, "is outside [0, 62]");
    }
    if (!insert_address(bus.view(), can)) {
      return fail("duplicate CAN address on a bus");
    }
    return true;
  };

  for (const auto& s : c.sensors) {
    if (!device("sensor", s.id, s.name, s.bus, s.can_id)) return false;
    if (!(s.kind == SensorKind::kCANcoder || s.kind == SensorKind::kPigeon2 ||
          s.kind == SensorKind::kCANrange)) {
      return fail("unknown sensor kind");
    }
    if (!(std::isfinite(s.offset_rot) && s.offset_rot >= -0.5 &&
          s.offset_rot < 0.5)) {
      return refuse_key("sensor", s.name.view(), "offset_rot", s.offset_rot,
                        "is outside [-0.5, 0.5)");
    }
    if (!(std::isfinite(s.mount_pitch_rot) && s.mount_pitch_rot >= -0.5 &&
          s.mount_pitch_rot < 0.5)) {
      return refuse_key("sensor", s.name.view(), "mount_pitch_rot",
                        s.mount_pitch_rot, "is outside [-0.5, 0.5)");
    }
    if (!(std::isfinite(s.mount_roll_rot) && s.mount_roll_rot >= -0.5 &&
          s.mount_roll_rot < 0.5)) {
      return refuse_key("sensor", s.name.view(), "mount_roll_rot",
                        s.mount_roll_rot, "is outside [-0.5, 0.5)");
    }
    if (!(Positive(s.proximity_threshold_m) &&
          s.proximity_threshold_m <= kCanRangeMaxThresholdM)) {
      return refuse_key("sensor", s.name.view(), "proximity_threshold_m",
                        s.proximity_threshold_m, "is outside (0, 4]");
    }
    if (!(std::isfinite(s.proximity_hysteresis_m) &&
          s.proximity_hysteresis_m >= 0.0 &&
          s.proximity_hysteresis_m <= kCanRangeMaxHysteresisM &&
          s.proximity_hysteresis_m < s.proximity_threshold_m)) {
      return refuse_key("sensor", s.name.view(), "proximity_hysteresis_m",
                        s.proximity_hysteresis_m,
                        "must be in [0, 1] and below proximity_threshold_m");
    }
    if (!(std::isfinite(s.min_signal_strength) &&
          s.min_signal_strength >= 0.0)) {
      return refuse_key("sensor", s.name.view(), "min_signal_strength",
                        s.min_signal_strength, "must be finite and >= 0");
    }
    if (!(std::isfinite(s.fov_center_x_deg) &&
          std::abs(s.fov_center_x_deg) <= kCanRangeMaxFovCenterDeg)) {
      return refuse_key("sensor", s.name.view(), "fov_center_x_deg",
                        s.fov_center_x_deg, "is outside [-11.8, 11.8]");
    }
    if (!(std::isfinite(s.fov_center_y_deg) &&
          std::abs(s.fov_center_y_deg) <= kCanRangeMaxFovCenterDeg)) {
      return refuse_key("sensor", s.name.view(), "fov_center_y_deg",
                        s.fov_center_y_deg, "is outside [-11.8, 11.8]");
    }
    if (!(std::isfinite(s.fov_range_x_deg) &&
          s.fov_range_x_deg >= kCanRangeMinFovRangeDeg &&
          s.fov_range_x_deg <= kCanRangeMaxFovRangeDeg)) {
      return refuse_key("sensor", s.name.view(), "fov_range_x_deg",
                        s.fov_range_x_deg, "is outside [6.75, 27]");
    }
    if (!(std::isfinite(s.fov_range_y_deg) &&
          s.fov_range_y_deg >= kCanRangeMinFovRangeDeg &&
          s.fov_range_y_deg <= kCanRangeMaxFovRangeDeg)) {
      return refuse_key("sensor", s.name.view(), "fov_range_y_deg",
                        s.fov_range_y_deg, "is outside [6.75, 27]");
    }
  }
  for (const auto& l : c.leds) {
    if (!device("LED", l.id, l.name, l.bus, l.can_id)) return false;
    if (l.strip_type > LedStripType::kBrgw) return fail("unknown strip type");
    if (!(std::isfinite(l.brightness) && l.brightness >= 0.0 &&
          l.brightness <= 1.0)) {
      return refuse_key("LED", l.name.view(), "brightness", l.brightness,
                        "is outside [0, 1]");
    }
    if (l.led_count > kMaxCandleExternalLeds) {
      return refuse_key("LED", l.name.view(), "led_count", l.led_count,
                        "is outside [0, 512]");
    }
  }
  for (const auto& m : c.motors) {
    if (!device("motor", m.id, m.name, m.bus, m.can_id)) return false;
    if (m.master_id != 0) {
      if (m.master_id == m.id) return fail("motor cannot follow itself");
      const MotorConfig* master = nullptr;
      for (const auto& candidate : c.motors) {
        if (candidate.id == m.master_id) master = &candidate;
      }
      if (!(master && master->bus == m.bus)) {
        return fail("follower master must exist on the same CAN bus");
      }
      if (master->master_id != 0) {
        return fail("follower chains are not supported");
      }
    }
    if (!(m.controller == ControllerKind::kTalonFX ||
          m.controller == ControllerKind::kTalonFXS)) {
      return fail("unknown controller kind");
    }
    if (m.motor_arrangement > MotorArrangement::kVortexJst) {
      return fail("unknown motor arrangement");
    }
    if (m.controller == ControllerKind::kTalonFX &&
        m.motor_arrangement != MotorArrangement::kNone) {
      return fail("TalonFX cannot set motor_arrangement");
    }
    if (m.controller == ControllerKind::kTalonFXS) {
      if (m.motor_arrangement == MotorArrangement::kNone) {
        return fail("TalonFXS requires motor_arrangement");
      }
      if (m.foc) return fail("TalonFXS does not support foc");
      if (m.max_torque_current_a > 0) {
        return fail("TalonFXS does not support max_torque_current_a");
      }
      if (m.motor_arrangement == MotorArrangement::kBrushedDc &&
          FeedbackNeedsPro(m.feedback)) {
        return fail("brushed TalonFXS cannot use FusedCANcoder/SyncCANcoder");
      }
    }
    if (!(m.master_id == 0 || !m.foc)) return fail("a follower cannot set foc");
    const auto refuse = [&](std::string_view key, double value,
                            std::string_view rule) -> bool {
      return refuse_key("motor", m.name.view(), key, value, rule);
    };
    constexpr std::string_view kAboveZero = "must be a finite number above 0";
    if (!Positive(m.supply_limit_a)) {
      return refuse("supply_limit_a", m.supply_limit_a, kAboveZero);
    }
    if (!Positive(m.stator_limit_a)) {
      return refuse("stator_limit_a", m.stator_limit_a, kAboveZero);
    }
    if (!Positive(m.max_voltage)) {
      return refuse("max_voltage", m.max_voltage, kAboveZero);
    }
    if (!(m.max_voltage <= 12)) {
      return refuse("max_voltage", m.max_voltage, "must be at most 12");
    }
    // TorqueCurrentFOC is a Phoenix Pro request, so the limit needs foc; the
    // TalonFX applies stator_limit_a in torque mode too. The mode drives a
    // single motor: a Follower copies its master's torque current but not
    // its MaxAbsDutyCycle, so max_voltage would not hold a pair. The limit
    // is therefore refused on a follower and on a motor that has one.
    const auto fail_torque = [&](std::string_view why) -> bool {
      if (throw_on_error) {
        throw std::invalid_argument("max_torque_current_a for motor '" +
                                    m.name + "' " + std::string{why});
      }
      return false;
    };
    if (!(std::isfinite(m.max_torque_current_a) &&
          m.max_torque_current_a >= 0)) {
      return fail_torque("must be a finite number of amperes, 0 or more");
    }
    if (m.max_torque_current_a > 0) {
      for (const auto& other : c.motors) {
        if (m.master_id != 0 && other.id == m.master_id) {
          if (throw_on_error) {
            throw std::invalid_argument(
                "max_torque_current_a for motor '" + m.name +
                "' is set on a follower of motor '" + other.name +
                "'; torque-current mode drives a single motor");
          }
          return false;
        }
        if (other.master_id == m.id) {
          if (throw_on_error) {
            throw std::invalid_argument(
                "max_torque_current_a for motor '" + m.name +
                "' is set on a motor that motor '" + other.name +
                "' follows; a follower copies its master's torque current but "
                "not its duty cap, so torque-current mode drives a single "
                "motor");
          }
          return false;
        }
      }
      if (!m.foc) return fail_torque("needs foc = true (TorqueCurrentFOC)");
      if (!(m.max_torque_current_a <= m.stator_limit_a)) {
        return fail_torque("exceeds stator_limit_a");
      }
    }
    if (!Positive(m.rotor_to_sensor_ratio)) {
      return refuse("rotor_to_sensor_ratio", m.rotor_to_sensor_ratio,
                    kAboveZero);
    }
    if (!Positive(m.sensor_to_mechanism_ratio)) {
      return refuse("sensor_to_mechanism_ratio", m.sensor_to_mechanism_ratio,
                    kAboveZero);
    }
    if (!Positive(m.max_velocity_rps)) {
      return refuse("max_velocity_rps", m.max_velocity_rps, kAboveZero);
    }
    if (!Positive(m.cruise_velocity_rps)) {
      return refuse("cruise_velocity_rps", m.cruise_velocity_rps, kAboveZero);
    }
    // Only velocity demands are clamped to max_velocity_rps: a Motion Magic
    // move runs at the cruise velocity, which therefore stays within it.
    if (!(m.cruise_velocity_rps <= m.max_velocity_rps)) {
      return refuse("cruise_velocity_rps", m.cruise_velocity_rps,
                    "must be at most max_velocity_rps");
    }
    if (!Positive(m.acceleration_rps2)) {
      return refuse("acceleration_rps2", m.acceleration_rps2, kAboveZero);
    }
    // 0 leaves Motion Magic's jerk unlimited.
    if (!(std::isfinite(m.jerk_rps3) && m.jerk_rps3 >= 0)) {
      return refuse("jerk_rps3", m.jerk_rps3,
                    "must be a finite number, 0 or more");
    }
    if (!Positive(m.motion_magic_expo_kv)) {
      return refuse("motion_magic_expo_kv", m.motion_magic_expo_kv, kAboveZero);
    }
    if (!Positive(m.motion_magic_expo_ka)) {
      return refuse("motion_magic_expo_ka", m.motion_magic_expo_ka, kAboveZero);
    }
    if (!(std::isfinite(m.reverse_limit_rot) &&
          std::isfinite(m.forward_limit_rot) &&
          m.reverse_limit_rot < m.forward_limit_rot)) {
      return fail("invalid soft limits");
    }
    if (!(m.forward_limit_switch <= LimitSwitch::kDisabled &&
          m.reverse_limit_switch <= LimitSwitch::kDisabled)) {
      return fail("unknown limit switch type");
    }
    for (std::size_t slot = 0; slot < m.slots.size(); ++slot) {
      const auto& g = m.slots[slot];
      for (const auto& [key, x] :
           {std::pair{'p', g.p}, std::pair{'i', g.i}, std::pair{'d', g.d},
            std::pair{'v', g.v}, std::pair{'a', g.a}}) {
        if (std::isfinite(x) && x >= 0) continue;
        if (throw_on_error) {
          std::ostringstream why;
          why << "invalid gain for motor '" << m.name.str() << "': slot" << slot
              << '.' << key << " = " << x
              << " must be a finite number, 0 or more";
          throw std::invalid_argument(why.str());
        }
        return false;
      }
      // Phoenix 6 accepts negative static (kS) and gravity (kG) feedforward
      // gains (e.g., an over-sprung arm), requiring only finiteness.
      for (const auto& [key, x] : {std::pair{'s', g.s}, std::pair{'g', g.g}}) {
        if (std::isfinite(x)) continue;
        if (throw_on_error) {
          std::ostringstream why;
          why << "invalid gain for motor '" << m.name.str() << "': slot" << slot
              << '.' << key << " = " << x << " must be a finite number";
          throw std::invalid_argument(why.str());
        }
        return false;
      }
      if (!(g.gravity_type <= GravityType::kArmCosine)) {
        return fail("unknown gravity type");
      }
    }
    if (!(m.feedback == Feedback::kRotor || UsesCANcoder(m.feedback))) {
      return fail("unknown feedback source");
    }
    if (UsesCANcoder(m.feedback)) {
      std::size_t sensor_index = c.sensors.size();
      for (std::size_t si = 0; si < c.sensors.size(); ++si) {
        const auto& s = c.sensors[si];
        if (s.id == m.feedback_sensor_id && s.kind == SensorKind::kCANcoder &&
            s.bus == m.bus) {
          sensor_index = si;
          break;
        }
      }
      if (sensor_index == c.sensors.size()) {
        return fail("remote CANcoder must exist on the motor's CAN bus");
      }
      const uint16_t root_master_id = m.master_id != 0 ? m.master_id : m.id;
      auto& owner = cancoder_owners[sensor_index];
      if (owner.root_master_id == 0) {
        owner = {root_master_id, m.name.view()};
      } else if (owner.root_master_id != root_master_id) {
        if (throw_on_error) {
          throw std::invalid_argument(
              "remote CANcoder '" + c.sensors[sensor_index].name +
              "' cannot be read by independent motors '" +
              std::string{owner.motor_name} + "' and '" + m.name +
              "'; only a master and its followers may share a CANcoder");
        }
        return false;
      }
    } else {
      if (m.feedback_sensor_id != 0) {
        return fail("rotor feedback cannot reference a remote sensor");
      }
    }
  }
  for (const auto& di : c.digital_inputs) {
    if (!check_base(di.id, di.name)) return false;
    if (!claim_dio("digital input", di.name.view(), "dio", di.dio)) {
      return false;
    }
  }
  for (const auto& do_dev : c.digital_outputs) {
    if (!check_base(do_dev.id, do_dev.name)) return false;
    if (!claim_dio("digital output", do_dev.name.view(), "dio", do_dev.dio)) {
      return false;
    }
  }
  for (const auto& ai : c.analog_inputs) {
    if (!check_base(ai.id, ai.name)) return false;
    // The RoboRIO's 4 onboard and 4 MXP analog inputs.
    if (!(ai.channel >= 0 && ai.channel <= 7)) {
      return refuse_key("analog input", ai.name.view(), "channel", ai.channel,
                        "is outside [0, 7]");
    }
    if (!claim_pin(analog_owners, "AI", ai.channel, "analog input",
                   ai.name.view(), "channel", ai.channel)) {
      return false;
    }
  }
  for (const auto& enc : c.encoders) {
    if (!check_base(enc.id, enc.name)) return false;
    // A duty-cycle encoder's one channel is its `dio` key.
    const bool quadrature = enc.kind == EncoderKind::kQuadrature;
    if (!claim_dio("encoder", enc.name.view(), quadrature ? "dio_a" : "dio",
                   enc.dio_a)) {
      return false;
    }
    if (quadrature) {
      if (enc.dio_a == enc.dio_b) {
        return fail("quadrature encoder dio_a and dio_b must differ");
      }
      if (!claim_dio("encoder", enc.name.view(), "dio_b", enc.dio_b)) {
        return false;
      }
      if (!Positive(enc.counts_per_rev)) {
        return refuse_key("encoder", enc.name.view(), "counts_per_rev",
                          enc.counts_per_rev,
                          "must be a finite number above 0");
      }
      if (!std::isfinite(enc.offset_rot)) return fail("invalid encoder offset");
    } else {
      if (enc.kind != EncoderKind::kDutyCycle) {
        return fail("unknown encoder kind");
      }
      if (!std::isfinite(enc.counts_per_rev)) {
        return fail("invalid counts_per_rev");
      }
      if (!(std::isfinite(enc.offset_rot) && enc.offset_rot >= -0.5 &&
            enc.offset_rot < 0.5)) {
        return refuse_key("encoder", enc.name.view(), "offset_rot",
                          enc.offset_rot, "is outside [-0.5, 0.5)");
      }
    }
  }
  for (const auto& pwm : c.pwm_outputs) {
    if (!check_base(pwm.id, pwm.name)) return false;
    // The RoboRIO's 10 onboard and 10 MXP PWM outputs.
    if (!(pwm.channel >= 0 && pwm.channel <= 19)) {
      return refuse_key("PWM output", pwm.name.view(), "channel", pwm.channel,
                        "is outside [0, 19]");
    }
    if (!claim_pin(pwm_owners, "PWM", pwm.channel, "PWM output",
                   pwm.name.view(), "channel", pwm.channel)) {
      return false;
    }
    // An MXP channel's pin is also a DIO, which no DIO device may hold (every
    // DIO device claimed its pin above).
    const int shared_dio = MxpPwmSharedDio(pwm.channel);
    if (shared_dio >= 0 &&
        !claim_pin(dio_owners, "MXP pin DIO", shared_dio, "PWM output",
                   pwm.name.view(), "channel", pwm.channel)) {
      return false;
    }
  }
  return true;
}

uint64_t HashConfig(const Config& c) noexcept {
  Hash h;
  h.Add(1);
  h.Add(c.period_us);
  h.Add(c.command_timeout_us);
  h.Number(c.status_hz);
  h.Add(c.commissioned);
  h.Add(c.motors.size());
  h.Add(c.sensors.size());
  h.Add(c.digital_inputs.size());
  h.Add(c.digital_outputs.size());
  h.Add(c.analog_inputs.size());
  h.Add(c.encoders.size());
  h.Add(c.pwm_outputs.size());
  h.Add(c.leds.size());
  for (const auto& m : c.motors) {
    h.Add(m.id);
    h.Text(m.name);
    h.Add(static_cast<uint8_t>(m.controller));
    h.Add(static_cast<uint8_t>(m.motor_arrangement));
    h.Add(m.can_id);
    h.Text(m.bus);
    h.Add(m.inverted);
    h.Add(m.brake);
    h.Add(m.master_id);
    h.Add(m.oppose_master);
    h.Number(m.supply_limit_a);
    h.Number(m.stator_limit_a);
    h.Number(m.max_voltage);
    h.Add(static_cast<uint8_t>(m.feedback));
    h.Add(m.feedback_sensor_id);
    h.Number(m.rotor_to_sensor_ratio);
    h.Number(m.sensor_to_mechanism_ratio);
    h.Add(m.continuous_wrap);
    h.Add(m.soft_limits);
    h.Number(m.reverse_limit_rot);
    h.Number(m.forward_limit_rot);
    h.Add(static_cast<uint8_t>(m.forward_limit_switch));
    h.Add(static_cast<uint8_t>(m.reverse_limit_switch));
    h.Number(m.max_velocity_rps);
    h.Number(m.cruise_velocity_rps);
    h.Number(m.acceleration_rps2);
    h.Number(m.jerk_rps3);
    h.Number(m.motion_magic_expo_kv);
    h.Number(m.motion_magic_expo_ka);
    for (const auto& g : m.slots) {
      for (double x : {g.p, g.i, g.d, g.s, g.v, g.a, g.g}) h.Number(x);
      h.Add(static_cast<uint8_t>(g.gravity_type));
    }
    h.Add(m.foc);
    h.Number(m.max_torque_current_a);
  }
  for (const auto& s : c.sensors) {
    h.Add(s.id);
    h.Text(s.name);
    h.Add(static_cast<uint8_t>(s.kind));
    h.Add(s.can_id);
    h.Text(s.bus);
    h.Add(s.inverted);
    h.Number(s.offset_rot);
    h.Number(s.mount_pitch_rot);
    h.Number(s.mount_roll_rot);
    h.Number(s.proximity_threshold_m);
    h.Number(s.proximity_hysteresis_m);
    h.Number(s.min_signal_strength);
    h.Number(s.fov_center_x_deg);
    h.Number(s.fov_center_y_deg);
    h.Number(s.fov_range_x_deg);
    h.Number(s.fov_range_y_deg);
  }
  for (const auto& di : c.digital_inputs) {
    h.Add(di.id);
    h.Text(di.name);
    h.Add(di.dio);
  }
  for (const auto& do_dev : c.digital_outputs) {
    h.Add(do_dev.id);
    h.Text(do_dev.name);
    h.Add(do_dev.dio);
  }
  for (const auto& ai : c.analog_inputs) {
    h.Add(ai.id);
    h.Text(ai.name);
    h.Add(ai.channel);
  }
  for (const auto& enc : c.encoders) {
    h.Add(enc.id);
    h.Text(enc.name);
    h.Add(static_cast<uint8_t>(enc.kind));
    h.Add(enc.dio_a);
    h.Add(enc.dio_b);
    h.Number(enc.counts_per_rev);
    h.Number(enc.offset_rot);
  }
  for (const auto& pwm : c.pwm_outputs) {
    h.Add(pwm.id);
    h.Text(pwm.name);
    h.Add(pwm.channel);
  }
  for (const auto& l : c.leds) {
    h.Add(l.id);
    h.Text(l.name);
    h.Add(l.can_id);
    h.Text(l.bus);
    h.Add(static_cast<uint8_t>(l.strip_type));
    h.Number(l.brightness);
    h.Add(l.led_count);
  }
  return h.value;
}
}  // namespace

void Validate(const Config& c) { (void)ValidateImpl(c, true); }

bool IsValid(const Config& c) noexcept { return ValidateImpl(c, false); }

std::string DeviceCountReason(std::size_t count, std::string_view kind,
                              std::size_t cap) {
  return "invalid hardware device count: " + std::to_string(count) + " " +
         std::string{kind} + "; the gateway carries at most " +
         std::to_string(cap);
}

CanBusList CanBuses(const Config& c) {
  CanBusList list{};
  (void)CanBusesImpl(c, list, true);
  return list;
}

uint64_t ConfigurationId(const Config& c) {
  Validate(c);
  return HashConfig(c);
}

uint64_t TryConfigurationId(const Config& c) noexcept {
  return IsValid(c) ? HashConfig(c) : 0;
}

bool CheckCeilingsInto(const Config& config, std::span<char> reason) noexcept {
  struct Limit {
    const char* key;
    double value;
    double ceiling;
  };
  for (const auto& m : config.motors) {
    for (const Limit& limit :
         {Limit{"supply_limit_a", m.supply_limit_a, kCeilingMaxSupplyCurrentA},
          Limit{"stator_limit_a", m.stator_limit_a, kCeilingMaxStatorCurrentA},
          Limit{"max_voltage", m.max_voltage, kCeilingMaxVoltageV},
          Limit{"max_velocity_rps", m.max_velocity_rps,
                kCeilingMaxVelocityRps}}) {
      if (std::isfinite(limit.value) && limit.value <= limit.ceiling) continue;
      if (!reason.empty()) {
        const auto value = FormatNumberInto(limit.value);
        const auto name = m.name.view();
        if (std::isfinite(limit.value)) {
          std::snprintf(reason.data(), reason.size(),
                        "motor '%.*s' %s = %s is above the gateway's ceiling "
                        "of %g",
                        static_cast<int>(name.size()), name.data(), limit.key,
                        value.data(), limit.ceiling);
        } else {
          std::snprintf(reason.data(), reason.size(),
                        "motor '%.*s' %s = %s is not finite",
                        static_cast<int>(name.size()), name.data(), limit.key,
                        value.data());
        }
      }
      return false;
    }
  }
  if (!reason.empty()) reason[0] = '\0';
  return true;
}

CeilingCheckResult CheckCeilings(const Config& config) {
  std::array<char, 256> reason{};
  if (CheckCeilingsInto(config, reason)) return {};
  return {false, reason.data()};
}
}  // namespace talos::hardware
