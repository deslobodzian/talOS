#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_parser_internal.h"
#include "talOS/hardware/config.h"

namespace talos::config::internal {

namespace {

bool IsCANcoder(const RawDevice& d) {
  const auto* s = std::get_if<hardware::SensorConfig>(&d.config);
  return s != nullptr && s->kind == hardware::SensorKind::kCANcoder;
}

// Refuses more than `cap` of `devices` of kind T, naming `kind` ("digital
// inputs"), the count and the cap.
template <typename T>
void CheckDeviceCount(const std::vector<RawDevice>& devices, std::size_t cap,
                      std::string_view kind) {
  const auto count = static_cast<std::size_t>(std::ranges::count_if(
      devices,
      [](const RawDevice& d) { return std::holds_alternative<T>(d.config); }));
  if (count > cap) {
    throw std::invalid_argument(hardware::DeviceCountReason(count, kind, cap));
  }
}

template <typename E>
E ParseNamedEnum(std::string_view value,
                 std::initializer_list<std::pair<std::string_view, E>> entries,
                 std::string_view label, std::string_view suffix = {}) {
  std::string allowed;
  std::size_t idx = 0;
  for (const auto& [name, enumerator] : entries) {
    if (value == name) return enumerator;
    if (idx != 0) allowed += (idx + 1 == entries.size()) ? " or " : ", ";
    allowed.append("\"").append(name).append("\"");
    ++idx;
  }
  throw std::invalid_argument(std::string(label) + " must be " + allowed +
                              ", not \"" + std::string(value) + "\"" +
                              std::string(suffix));
}

// A switch on the TalonFX's own limit input; absent keeps Phoenix's default,
// an enabled normally open switch.
hardware::LimitSwitch ReadLimitSwitch(TableReader& r, const char* key,
                                      const std::string& name) {
  return ParseNamedEnum<hardware::LimitSwitch>(
      r.Opt<std::string>(key, "NormallyOpen"),
      {{"NormallyOpen", hardware::LimitSwitch::kNormallyOpen},
       {"NormallyClosed", hardware::LimitSwitch::kNormallyClosed},
       {"Disabled", hardware::LimitSwitch::kDisabled}},
      std::string(key) + " for " + name);
}

hardware::MotorArrangement ReadMotorArrangement(TableReader& r,
                                                const std::string& name) {
  return ParseNamedEnum<hardware::MotorArrangement>(
      r.Req<std::string>("motor_arrangement"),
      {{"minion_jst", hardware::MotorArrangement::kMinionJst},
       {"brushed_dc", hardware::MotorArrangement::kBrushedDc},
       {"neo_jst", hardware::MotorArrangement::kNeoJst},
       {"neo550_jst", hardware::MotorArrangement::kNeo550Jst},
       {"vortex_jst", hardware::MotorArrangement::kVortexJst}},
      "motor_arrangement for " + name);
}

hardware::MotorType DefaultMotorTypeFor(
    hardware::ControllerKind controller,
    hardware::MotorArrangement arrangement) {
  if (controller == hardware::ControllerKind::kTalonFXS) {
    switch (arrangement) {
      case hardware::MotorArrangement::kMinionJst:
      case hardware::MotorArrangement::kBrushedDc:
        return hardware::MotorType::kMinion;
      case hardware::MotorArrangement::kNeoJst:
        return hardware::MotorType::kNeo;
      case hardware::MotorArrangement::kNeo550Jst:
        return hardware::MotorType::kNeo550;
      case hardware::MotorArrangement::kVortexJst:
        return hardware::MotorType::kVortex;
      case hardware::MotorArrangement::kNone:
        break;
    }
  }
  return hardware::MotorType::kKrakenX60;
}

// The motor the Talon drives (MotorConfig::motor_type); absent defaults to
// Kraken X60 for TalonFX or matches motor_arrangement for TalonFXS.
hardware::MotorType ReadMotorType(TableReader& r, const std::string& name,
                                  hardware::ControllerKind controller,
                                  hardware::MotorArrangement arrangement) {
  if (!r.Has("motor_type")) {
    return DefaultMotorTypeFor(controller, arrangement);
  }
  std::string suffix;
  // The key keeps its source through table copies; a value node does not.
  for (auto&& [key, node] : r.table()) {
    if (key.str() == "motor_type" && key.source().path) {
      suffix += " in " + *key.source().path;
    }
  }
  return ParseNamedEnum<hardware::MotorType>(
      r.Opt<std::string>("motor_type", ""),
      {{"kraken_x60", hardware::MotorType::kKrakenX60},
       {"kraken_x44", hardware::MotorType::kKrakenX44},
       {"falcon_500", hardware::MotorType::kFalcon500},
       {"minion", hardware::MotorType::kMinion},
       {"neo", hardware::MotorType::kNeo},
       {"neo550", hardware::MotorType::kNeo550},
       {"vortex", hardware::MotorType::kVortex}},
      "motor_type for " + name, suffix);
}

hardware::LedStripType ReadLedStripType(TableReader& r,
                                        const std::string& name) {
  return ParseNamedEnum<hardware::LedStripType>(
      r.Opt<std::string>("strip_type", "GRB"),
      {{"GRB", hardware::LedStripType::kGrb},
       {"RGB", hardware::LedStripType::kRgb},
       {"BRG", hardware::LedStripType::kBrg},
       {"GRBW", hardware::LedStripType::kGrbw},
       {"RGBW", hardware::LedStripType::kRgbw},
       {"BRGW", hardware::LedStripType::kBrgw}},
      "strip_type for " + name);
}

RawDevice ParseMotor(const toml::table& t, const std::string& name) {
  auto r = TableReader::ForDevice(t, "motor", name);
  hardware::MotorConfig m;
  const std::string type = r.Opt<std::string>("type", "TalonFX");
  if (type == "TalonFX") {
    m.controller = hardware::ControllerKind::kTalonFX;
    if (r.Has("motor_arrangement")) {
      throw std::invalid_argument(
          "motor_arrangement applies to TalonFXS, not TalonFX for " + name);
    }
  } else if (type == "TalonFXS") {
    m.controller = hardware::ControllerKind::kTalonFXS;
    m.motor_arrangement = ReadMotorArrangement(r, name);
  } else {
    throw std::invalid_argument("unknown motor type for " + name);
  }
  m.bus = r.Opt("bus", m.bus.str());
  m.can_id = r.Req<int>("can_id");
  m.inverted = r.Opt("inverted", m.inverted);
  m.brake = r.Opt("brake", m.brake);
  m.supply_limit_a = r.Opt("supply_limit_a", m.supply_limit_a);
  m.stator_limit_a = r.Opt("stator_limit_a", m.stator_limit_a);
  m.max_voltage = r.Opt("max_voltage", m.max_voltage);
  m.rotor_to_sensor_ratio =
      r.Opt("rotor_to_sensor_ratio", m.rotor_to_sensor_ratio);
  m.sensor_to_mechanism_ratio =
      r.Opt("sensor_to_mechanism_ratio", m.sensor_to_mechanism_ratio);
  m.continuous_wrap = r.Opt("continuous_wrap", m.continuous_wrap);
  m.soft_limits = r.Opt("soft_limits", m.soft_limits);
  m.reverse_limit_rot = r.Opt("reverse_limit_rot", m.reverse_limit_rot);
  m.forward_limit_rot = r.Opt("forward_limit_rot", m.forward_limit_rot);
  if (!(m.reverse_limit_rot < m.forward_limit_rot)) {
    throw std::invalid_argument(
        "reverse_limit_rot must be less than forward_limit_rot for " + name);
  }
  if (m.soft_limits && m.continuous_wrap) {
    throw std::invalid_argument(
        "soft_limits = true and continuous_wrap = true for " + name +
        " contradict each other: continuous wrap has no travel endpoints");
  }
  m.forward_limit_switch = ReadLimitSwitch(r, "forward_limit_switch", name);
  m.reverse_limit_switch = ReadLimitSwitch(r, "reverse_limit_switch", name);
  m.max_velocity_rps = r.Opt("max_velocity_rps", m.max_velocity_rps);
  m.cruise_velocity_rps =
      r.Opt("cruise_velocity_rps", std::min(20.0, m.max_velocity_rps));
  m.acceleration_rps2 = r.Opt("acceleration_rps2", m.acceleration_rps2);
  m.jerk_rps3 = r.Opt("jerk_rps3", m.jerk_rps3);
  m.motion_magic_expo_kv =
      r.Opt("motion_magic_expo_kv", m.motion_magic_expo_kv);
  m.motion_magic_expo_ka =
      r.Opt("motion_magic_expo_ka", m.motion_magic_expo_ka);
  m.motor_type.value =
      ReadMotorType(r, name, m.controller, m.motor_arrangement);
  for (int s = 0; s < 3; ++s) {
    const auto slot_name = "slot" + std::to_string(s);
    const auto* slot_node = r.Get(slot_name);
    if (slot_node == nullptr) continue;
    const auto* slot = slot_node->as_table();
    if (slot == nullptr) {
      throw std::invalid_argument(slot_name + " must be a table for " + name);
    }
    auto sr = TableReader::ForDevice(*slot, "motor slot", name);
    auto& g = m.slots[s];
    g.p = sr.Opt("p", g.p);
    g.i = sr.Opt("i", g.i);
    g.d = sr.Opt("d", g.d);
    g.s = sr.Opt("s", g.s);
    g.v = sr.Opt("v", g.v);
    g.a = sr.Opt("a", g.a);
    g.g = sr.Opt("g", g.g);
    const auto gravity = sr.Opt<std::string>("gravity_type", "Elevator");
    if (gravity == "Elevator" || gravity == "ElevatorStatic") {
      g.gravity_type = hardware::GravityType::kElevatorStatic;
    } else if (gravity == "Arm" || gravity == "ArmCosine") {
      g.gravity_type = hardware::GravityType::kArmCosine;
    } else {
      throw std::invalid_argument("unknown gravity_type for motor " + name +
                                  " " + slot_name);
    }
    sr.Finish();
  }

  // The sensor is resolved to a logical id after numbering, so Validate
  // never sees the name; the parser checks the pairing.
  RawDevice raw{.name = name};
  if (r.Has("follow")) {
    raw.follow_motor = r.OptNonEmpty("follow", "", "motor");
  }
  m.oppose_master = r.Opt("oppose_master", false);
  if (r.Has("oppose_master") && raw.follow_motor.empty()) {
    throw std::invalid_argument("oppose_master requires follow for " + name);
  }
  // A follower copies its master's output, FOC commutation included
  // (MotorConfig::foc).
  m.foc = r.Opt("foc", m.foc);
  if (m.foc && !raw.follow_motor.empty()) {
    throw std::invalid_argument("foc for " + name +
                                ": a follower follows its master's output; "
                                "set foc on " +
                                raw.follow_motor);
  }
  // Its range, foc and follower rules are hardware::Validate's.
  m.max_torque_current_a =
      r.Opt("max_torque_current_a", m.max_torque_current_a);
  const std::string feedback = r.Opt<std::string>("feedback", "Rotor");
  if (r.Has("feedback_sensor")) {
    raw.feedback_sensor = r.OptNonEmpty("feedback_sensor", "", "motor");
  }
  if (feedback == "RemoteCANcoder" || feedback == "FusedCANcoder" ||
      feedback == "SyncCANcoder") {
    m.feedback =
        feedback == "RemoteCANcoder"  ? hardware::Feedback::kRemoteCANcoder
        : feedback == "FusedCANcoder" ? hardware::Feedback::kFusedCANcoder
                                      : hardware::Feedback::kSyncCANcoder;
    if (raw.feedback_sensor.empty()) {
      throw std::invalid_argument(
          "remote feedback requires feedback_sensor for " + name);
    }
  } else if (feedback == "Rotor") {
    if (!raw.feedback_sensor.empty()) {
      throw std::invalid_argument(
          "rotor feedback cannot reference a remote sensor: " + name);
    }
  } else {
    throw std::invalid_argument("unknown feedback source: " + feedback);
  }
  // A Talon reset restarts its rotor position, so only a CANcoder's frame can
  // be absolute (see MotorConfig::absolute_position_frame).
  m.absolute_position_frame.value = ParseNamedEnum<bool>(
      r.Opt<std::string>("position_frame", "rezero"),
      {{"rezero", false}, {"absolute", true}}, "position_frame for " + name);
  if (m.absolute_position_frame.value && !hardware::UsesCANcoder(m.feedback)) {
    throw std::invalid_argument(
        "position_frame = \"absolute\" requires CANcoder feedback "
        "(\"RemoteCANcoder\", \"FusedCANcoder\", or \"SyncCANcoder\") for " +
        name + ": a Talon reset restarts its rotor position");
  }
  // The TalonFX enforces its soft limits on its own position, in every
  // control mode, from thresholds applied once at configuration. A reset
  // restarts a rezero frame wherever the mechanism is, so those thresholds
  // would then sit elsewhere in the travel (limits [0, 50] after a reset at
  // 30 allow 30 more past the top), and no rezero can move them.
  if (m.soft_limits && !m.absolute_position_frame.value) {
    throw std::invalid_argument(
        "soft_limits = true for " + name +
        " is refused in a \"rezero\" position frame: a device reset restarts "
        "it, moving the soft limits along the travel. Set soft_limits = "
        "false, or use a remote CANcoder's absolute position frame "
        "(feedback = \"RemoteCANcoder\", position_frame = \"absolute\")");
  }
  // An absolute frame survives a CANcoder reset or boot only where the
  // CANcoder rereads the same angle: its absolute window, [-0.5, 0.5)
  // CANcoder rotations (the discontinuity the RoboRIO program configures).
  // Limits reaching past it would, after a reset outside the window, sit
  // whole CANcoder rotations away from where the mechanism is.
  if (m.soft_limits && m.absolute_position_frame.value) {
    const double ratio = m.sensor_to_mechanism_ratio;
    const double reverse = m.reverse_limit_rot * ratio;
    const double forward = m.forward_limit_rot * ratio;
    if (!(std::isfinite(ratio) && ratio > 0 && reverse >= -0.5 &&
          forward < 0.5)) {
      std::ostringstream why;
      why << "soft_limits = true for " << name
          << " in an absolute position frame needs reverse_limit_rot and "
             "forward_limit_rot times sensor_to_mechanism_ratio inside the "
             "CANcoder's absolute window [-0.5, 0.5) rotations, which a "
             "CANcoder reset rereads: reverse_limit_rot = "
          << m.reverse_limit_rot
          << " and forward_limit_rot = " << m.forward_limit_rot
          << " at sensor_to_mechanism_ratio = " << ratio
          << " span CANcoder rotations [" << reverse << ", " << forward
          << "]; ";
      if (!(std::isfinite(ratio) && ratio > 0)) {
        why << "sensor_to_mechanism_ratio must be positive";
      } else if (!(reverse >= -0.5)) {
        why << "reverse_limit_rot must be at least " << -0.5 / ratio;
      } else {
        why << "forward_limit_rot must be below " << 0.5 / ratio;
      }
      throw std::invalid_argument(why.str());
    }
  }
  r.Finish();
  raw.config = m;
  return raw;
}

// A digital input, with its simulated home switch (DigitalInputConfig::
// sim_home_switch) or its MuJoCo model sensor (sim_sensor), which exclude
// each other: sim_closed_at_rot and sim_closed_above need sim_motor, which
// needs a finite sim_closed_at_rot; sim_closed_reads needs either. Whether
// sim_motor names a motor of the same subsystem is checked once every device
// is parsed; whether sim_sensor names a sensor of the model is not checked
// here, since config load does not open the model.
RawDevice ParseDigitalInput(const toml::table& t, const std::string& name) {
  auto r = TableReader::ForDevice(t, "digital input", name);
  hardware::DigitalInputConfig input{.dio = r.Req<int>("dio")};
  auto& sim = input.sim_home_switch;
  if (r.Has("sim_sensor")) {
    if (r.Has("sim_motor")) {
      throw std::invalid_argument(
          "sim_sensor and sim_motor for digital input " + name +
          " exclude each other");
    }
    for (const char* key : {"sim_closed_at_rot", "sim_closed_above"}) {
      if (r.Has(key)) {
        throw std::invalid_argument(std::string(key) + " for digital input " +
                                    name +
                                    " applies to sim_motor, not sim_sensor");
      }
    }
    input.sim_sensor.sensor = r.OptNonEmpty("sim_sensor", "", "digital input");
    input.sim_sensor.closed_reads =
        r.Opt("sim_closed_reads", input.sim_sensor.closed_reads);
  } else if (!r.Has("sim_motor")) {
    for (const char* key : {"sim_closed_at_rot", "sim_closed_above"}) {
      if (r.Has(key)) {
        throw std::invalid_argument(std::string(key) + " for digital input " +
                                    name + " needs sim_motor");
      }
    }
    if (r.Has("sim_closed_reads")) {
      throw std::invalid_argument("sim_closed_reads for digital input " + name +
                                  " needs sim_motor or sim_sensor");
    }
  } else {
    sim.motor = r.OptNonEmpty("sim_motor", "", "digital input");
    sim.closed_at_rot = r.Req<double>("sim_closed_at_rot");
    if (!std::isfinite(sim.closed_at_rot)) {
      throw std::invalid_argument("sim_closed_at_rot for digital input " +
                                  name + " must be finite");
    }
    sim.closed_above = r.Opt("sim_closed_above", sim.closed_above);
    sim.closed_reads = r.Opt("sim_closed_reads", sim.closed_reads);
  }
  r.Finish();
  return RawDevice{.config = input};
}

RawDevice ParseSensor(const toml::table& t, const std::string& name) {
  auto r = TableReader::ForDevice(t, "sensor", name);
  hardware::SensorConfig s;
  const std::string type = r.Opt<std::string>("type", "CANcoder");
  if (type == "CANcoder") {
    s.kind = hardware::SensorKind::kCANcoder;
    s.inverted = r.Opt("inverted", s.inverted);
    s.offset_rot = r.Opt("offset_rot", s.offset_rot);
  } else if (type == "Pigeon2") {
    s.kind = hardware::SensorKind::kPigeon2;
    s.inverted = r.Opt("inverted", s.inverted);
    s.offset_rot = r.Opt("offset_rot", s.offset_rot);
    s.mount_pitch_rot = r.Opt("mount_pitch_rot", s.mount_pitch_rot);
    s.mount_roll_rot = r.Opt("mount_roll_rot", s.mount_roll_rot);
  } else if (type == "CANrange") {
    s.kind = hardware::SensorKind::kCANrange;
    s.proximity_threshold_m =
        r.Opt("proximity_threshold_m", s.proximity_threshold_m);
    s.proximity_hysteresis_m =
        r.Opt("proximity_hysteresis_m", s.proximity_hysteresis_m);
    s.min_signal_strength = r.Opt("min_signal_strength", s.min_signal_strength);
    s.fov_center_x_deg = r.Opt("fov_center_x_deg", s.fov_center_x_deg);
    s.fov_center_y_deg = r.Opt("fov_center_y_deg", s.fov_center_y_deg);
    s.fov_range_x_deg = r.Opt("fov_range_x_deg", s.fov_range_x_deg);
    s.fov_range_y_deg = r.Opt("fov_range_y_deg", s.fov_range_y_deg);
    // Whether the model has this rangefinder is not checked here, since config
    // load does not open the model (as ParseDigitalInput).
    if (r.Has("sim_sensor")) {
      s.sim_sensor.sensor = r.OptNonEmpty("sim_sensor", "", "sensor");
    }
  } else {
    throw std::invalid_argument("unknown sensor type '" + type + "' for " +
                                name);
  }
  s.bus = r.Opt("bus", s.bus.str());
  s.can_id = r.Req<int>("can_id");
  r.Finish();
  return {.name = name, .config = s};
}

RawDevice ParseLed(const toml::table& t, const std::string& name) {
  auto r = TableReader::ForDevice(t, "LED", name);
  const std::string type = r.Opt<std::string>("type", "CANdle");
  if (type != "CANdle") {
    throw std::invalid_argument("unknown LED type '" + type + "' for " + name);
  }
  hardware::LedConfig l;
  l.bus = r.Opt("bus", l.bus.str());
  l.can_id = r.Req<int>("can_id");
  l.strip_type = ReadLedStripType(r, name);
  l.brightness = r.Opt("brightness", l.brightness);
  l.led_count = r.Opt("led_count", l.led_count);
  r.Finish();
  return {.name = name, .config = l};
}

RawDevice ParseEncoder(const toml::table& t, const std::string& name) {
  auto r = TableReader::ForDevice(t, "encoder", name);
  hardware::EncoderConfig e;
  const std::string type = r.Opt<std::string>("type", "QuadratureEncoder");
  if (type == "QuadratureEncoder") {
    e.kind = hardware::EncoderKind::kQuadrature;
    e.dio_a = r.Req<int>("dio_a");
    e.dio_b = r.Req<int>("dio_b");
    e.counts_per_rev = r.Opt("counts_per_rev", e.counts_per_rev);
  } else if (type == "DutyCycleEncoder") {
    e.kind = hardware::EncoderKind::kDutyCycle;
    e.dio_a = r.Req<int>("dio");
    e.offset_rot = r.Opt("offset_rot", e.offset_rot);
  } else {
    throw std::invalid_argument("unknown encoder type '" + type + "' for " +
                                name);
  }
  r.Finish();
  return {.name = name, .config = e};
}

}  // namespace

void CollectSubsystemDevices(const toml::table& sub_tbl,
                             const std::string& sub_name,
                             std::vector<RawDevice>& out) {
  auto each = [&](const char* section, auto parse) {
    const auto* devices = sub_tbl[section].as_table();
    if (!devices) {
      if (sub_tbl.contains(section)) {
        throw std::invalid_argument(std::string(section) + " must be a table");
      }
      return;
    }
    for (auto&& [dev_key, dev_val] : *devices) {
      const std::string name(dev_key.str());
      const auto* dev_tbl = dev_val.as_table();
      if (!dev_tbl) {
        throw std::invalid_argument(std::string(section) + " entry '" + name +
                                    "' must be a table");
      }
      try {
        RawDevice raw = parse(*dev_tbl, name);
        raw.subsystem = sub_name;
        raw.name = name;
        out.push_back(std::move(raw));
      } catch (const std::invalid_argument& error) {
        throw std::invalid_argument("[subsystems." + sub_name + "]." + section +
                                    "." + name + ": " + error.what());
      }
    }
  };
  each("motors", ParseMotor);
  each("sensors", ParseSensor);
  each("encoders", ParseEncoder);
  each("digital_inputs", ParseDigitalInput);
  each("digital_outputs", [](const toml::table& t, const std::string& n) {
    auto r = TableReader::ForDevice(t, "digital output", n);
    hardware::DigitalOutputConfig out{.dio = r.Req<int>("dio")};
    r.Finish();
    return RawDevice{.config = out};
  });
  each("analog_inputs", [](const toml::table& t, const std::string& n) {
    auto r = TableReader::ForDevice(t, "analog input", n);
    hardware::AnalogInputConfig out{.channel = r.Req<int>("channel")};
    r.Finish();
    return RawDevice{.config = out};
  });
  each("pwm_outputs", [](const toml::table& t, const std::string& n) {
    auto r = TableReader::ForDevice(t, "PWM output", n);
    hardware::PwmConfig out{.channel = r.Req<int>("channel")};
    r.Finish();
    return RawDevice{.config = out};
  });
  each("leds", ParseLed);
}

MotorMasters ResolveHardwareDevices(std::vector<RawDevice>& raw_devices,
                                    const toml::table& subsystems_tbl) {
  // Deterministic logical ids: sort by (subsystem, device), number from 1.
  if (raw_devices.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::invalid_argument("invalid hardware device count");
  }
  std::sort(raw_devices.begin(), raw_devices.end(),
            [](const RawDevice& a, const RawDevice& b) {
              if (a.subsystem != b.subsystem) return a.subsystem < b.subsystem;
              return a.name < b.name;
            });
  uint16_t next_id = 1;
  std::unordered_map<std::string_view, const RawDevice*> by_name;
  MotorMasters motor_masters;
  by_name.reserve(raw_devices.size());
  for (auto& dev : raw_devices) {
    std::visit(
        [&](auto& c) {
          c.id = next_id++;
          c.name = dev.name;
        },
        dev.config);
    if (auto [it, inserted] = by_name.try_emplace(dev.name, &dev); !inserted) {
      const RawDevice* first = it->second;
      if (first->subsystem == dev.subsystem) {
        throw std::invalid_argument("duplicate device name '" + dev.name +
                                    "' in subsystem '" + dev.subsystem + "'");
      }
      throw std::invalid_argument("duplicate device name '" + dev.name +
                                  "' in subsystems '" + first->subsystem +
                                  "' and '" + dev.subsystem + "'");
    }
    if (std::holds_alternative<hardware::MotorConfig>(dev.config)) {
      motor_masters.try_emplace(dev.name, dev.follow_motor);
    }
  }

  auto find = [&](const std::string& name) -> const RawDevice* {
    const auto it = by_name.find(name);
    return it == by_name.end() ? nullptr : it->second;
  };
  auto require_same_subsystem = [](const RawDevice& target,
                                   const std::string& subsystem,
                                   const std::string& claimant) {
    if (target.subsystem != subsystem) {
      throw std::invalid_argument("cross-subsystem device claim: '" + claimant +
                                  "' in subsystem '" + subsystem +
                                  "' references '" + target.name +
                                  "' in subsystem '" + target.subsystem + "'");
    }
  };

  // Remote feedback: name -> logical id. Validate checks kind and bus.
  for (auto& dev : raw_devices) {
    auto* motor = std::get_if<hardware::MotorConfig>(&dev.config);
    if (!motor || dev.feedback_sensor.empty()) continue;
    const auto* sensor = find(dev.feedback_sensor);
    if (!sensor) {
      throw std::invalid_argument("remote feedback sensor not found: " +
                                  dev.feedback_sensor);
    }
    require_same_subsystem(*sensor, dev.subsystem, dev.name);
    if (!IsCANcoder(*sensor)) {
      throw std::invalid_argument("feedback_sensor '" + dev.feedback_sensor +
                                  "' for motor '" + dev.name +
                                  "' must be a CANcoder");
    }
    motor->feedback_sensor_id =
        std::visit([](const auto& c) { return c.id; }, sensor->config);
  }
  for (auto& dev : raw_devices) {
    auto* motor = std::get_if<hardware::MotorConfig>(&dev.config);
    if (!motor || dev.follow_motor.empty()) continue;
    const auto* master = find(dev.follow_motor);
    if (!master ||
        !std::holds_alternative<hardware::MotorConfig>(master->config)) {
      throw std::invalid_argument("follow motor not found: " +
                                  dev.follow_motor);
    }
    require_same_subsystem(*master, dev.subsystem, dev.name);
    motor->master_id = std::get<hardware::MotorConfig>(master->config).id;
  }

  // A simulated home switch's motor is a motor of the input's subsystem.
  for (const auto& dev : raw_devices) {
    const auto* input = std::get_if<hardware::DigitalInputConfig>(&dev.config);
    if (input == nullptr || input->sim_home_switch.motor.empty()) continue;
    const std::string& motor = input->sim_home_switch.motor;
    const auto* found = find(motor);
    if (found == nullptr || found->subsystem != dev.subsystem ||
        !std::holds_alternative<hardware::MotorConfig>(found->config)) {
      throw std::invalid_argument(
          "[subsystems." + dev.subsystem + "].digital_inputs." + dev.name +
          ": sim_motor '" + motor + "' names no motor of subsystem '" +
          dev.subsystem + "'");
    }
  }

  // Swerve geometry module references must name this subsystem's devices.
  for (auto&& [sub_key, sub_val] : subsystems_tbl) {
    const std::string sub_name(sub_key.str());
    const auto* sub_tbl = sub_val.as_table();
    const auto* modules =
        sub_tbl ? (*sub_tbl)["geometry"]["modules"].as_array() : nullptr;
    if (!modules) continue;
    for (auto&& mod_node : *modules) {
      const auto* mod = mod_node.as_table();
      if (!mod) continue;
      auto check_ref = [&](const char* field,
                           bool (*is_kind)(const RawDevice&)) {
        auto ref = (*mod)[field].value<std::string_view>();
        if (!ref) return;
        const auto* found = find(std::string(*ref));
        if (!found) {
          throw std::invalid_argument(
              "geometry module references unknown device: " +
              std::string(*ref));
        }
        require_same_subsystem(*found, sub_name, "geometry");
        if (!is_kind(*found)) {
          throw std::invalid_argument("device '" + found->name +
                                      "' has unexpected type in geometry");
        }
      };
      auto is_motor = [](const RawDevice& d) {
        return std::holds_alternative<hardware::MotorConfig>(d.config);
      };
      check_ref("drive", is_motor);
      check_ref("steer", is_motor);
      check_ref("encoder", IsCANcoder);
    }
  }

  return motor_masters;
}

void FinalizeHardwareConfig(const std::vector<RawDevice>& raw_devices,
                            bool validate_hardware, RobotConfig& result) {
  auto& hw = result.hardware;
  // The device lists below hold no more than each kind's cap and would
  // refuse one more without naming it, so each kind's count is refused here
  // first, naming the kind and the cap. Motors are Validate's: their list
  // holds twice the cap, so an unvalidated inventory can carry more.
  CheckDeviceCount<hardware::SensorConfig>(raw_devices, hardware::kMaxSensors,
                                           "sensors");
  CheckDeviceCount<hardware::DigitalInputConfig>(
      raw_devices, hardware::kMaxDigitalInputs, "digital inputs");
  CheckDeviceCount<hardware::DigitalOutputConfig>(
      raw_devices, hardware::kMaxDigitalOutputs, "digital outputs");
  CheckDeviceCount<hardware::AnalogInputConfig>(
      raw_devices, hardware::kMaxAnalogInputs, "analog inputs");
  CheckDeviceCount<hardware::EncoderConfig>(raw_devices, hardware::kMaxEncoders,
                                            "encoders");
  CheckDeviceCount<hardware::PwmConfig>(raw_devices, hardware::kMaxPwmOutputs,
                                        "PWM outputs");
  CheckDeviceCount<hardware::LedConfig>(raw_devices, hardware::kMaxLeds,
                                        "LEDs");
  for (const auto& dev : raw_devices) {
    auto& owned = result.subsystems[dev.subsystem];
    std::visit(
        [&](const auto& c) {
          using T = std::decay_t<decltype(c)>;
          auto add = [&](auto& all, auto& ids) {
            all.push_back(c);
            ids.push_back(c.id);
          };
          if constexpr (std::is_same_v<T, hardware::MotorConfig>) {
            add(hw.motors, owned.motors);
          } else if constexpr (std::is_same_v<T, hardware::SensorConfig>) {
            add(hw.sensors, owned.sensors);
          } else if constexpr (std::is_same_v<T,
                                              hardware::DigitalInputConfig>) {
            add(hw.digital_inputs, owned.digital_inputs);
          } else if constexpr (std::is_same_v<T,
                                              hardware::DigitalOutputConfig>) {
            add(hw.digital_outputs, owned.digital_outputs);
          } else if constexpr (std::is_same_v<T, hardware::AnalogInputConfig>) {
            add(hw.analog_inputs, owned.analog_inputs);
          } else if constexpr (std::is_same_v<T, hardware::EncoderConfig>) {
            add(hw.encoders, owned.encoders);
          } else if constexpr (std::is_same_v<T, hardware::PwmConfig>) {
            add(hw.pwm_outputs, owned.pwm_outputs);
          } else {
            add(hw.leds, owned.leds);
          }
        },
        dev.config);
  }

  if (validate_hardware) {
    hardware::Validate(hw);
    // Every gateway refuses a configuration past its ceilings when it
    // arrives, and then nothing configures: refused here instead, by the
    // same check, naming the motor, the key and the ceiling.
    if (const auto ceilings = hardware::CheckCeilings(hw); !ceilings.ok) {
      throw std::invalid_argument(ceilings.reason);
    }
    // The bridge holds an actuator owner's last request for
    // max(2 x period_us, command_timeout_us / 2), and the merged command
    // carries the oldest observation it holds, which the gateway refuses once
    // that is command_timeout_us old. At period_us <= command_timeout_us / 4
    // the owner timeout is half the timeout, so a silent owner leaves the
    // merge while its last observation can still be younger than the
    // gateway's limit; a slower owner would hold it longer and expire every
    // owner's command with its own.
    for (const auto& [name, owned] : result.subsystems) {
      if (!owned.owns_actuators()) continue;
      const auto* sub_tbl = GetSubsystemTable(result, name);
      if (sub_tbl == nullptr) {
        throw std::logic_error(
            "[subsystems." + name +
            "] owns actuators but has no subsystem table in toml_data");
      }
      const auto period_us = Read(*sub_tbl, "period_us", int64_t{hw.period_us});
      if (period_us > int64_t{hw.command_timeout_us / 4}) {
        throw std::invalid_argument(
            "[subsystems." + name + "] owns actuators, so its period_us (" +
            std::to_string(period_us) +
            ") must be at most a quarter of [robot] command_timeout_us (" +
            std::to_string(hw.command_timeout_us) + ")");
      }
    }
  }
}

}  // namespace talos::config::internal
