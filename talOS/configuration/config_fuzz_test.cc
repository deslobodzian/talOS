#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/protocol/fuzz_corpus.h"

namespace {

namespace hw = talos::hardware;

// How many accepted configs gave each property something to check; a
// property that held vacuously is not counted.
struct OracleCounts {
  int inputs = 0;
  int accepted = 0;
  int motors = 0;         // accepted with a motor: limits, round trip
  int near_ceiling = 0;   // a motor limit within 10% of its ceiling
  int at_edge = 0;        // a key exactly at its last accepted value
  int owner_periods = 0;  // an actuator owner sets its own period_us
  int commissioned = 0;   // commissioned, so coverage is required
  int soft_limits = 0;    // an absolute-frame motor with soft limits
  int other_devices = 0;  // a CAN sensor, analog input, encoder or PWM
};
OracleCounts g_counts;

bool Finite(double x) { return std::isfinite(x); }

// What config load promises of every config it accepts (the property the
// generated-config test below checks for REQ-CONTRACT-17),
// each property written from the documented rule (talOS/hardware/README.md
// "Configuration", ARCHITECTURE.md "The tick") rather than by calling the
// validator, so a rule deleted from the parser or from hardware::Validate
// fails here; and the gateway's own checks, so config load never accepts a
// configuration the gateway would refuse.
void CheckAcceptedConfig(const talos::config::RobotConfig& parsed) {
  const hw::Config& c = parsed.hardware;
  ++g_counts.accepted;
  bool at_edge = false;
  bool near_ceiling = false;

  // The gateway's configuration checks (gateway.cc Reconfigure).
  EXPECT_TRUE(hw::IsValid(c));
  const auto ceilings = hw::CheckCeilings(c);
  EXPECT_TRUE(ceilings.ok) << ceilings.reason;

  // [robot]: the gateway period, the timeout spanning two Driver Station
  // packet gaps, the status rate and four status periods per timeout.
  EXPECT_TRUE(c.period_us >= 1000 && c.period_us <= 20000) << c.period_us;
  EXPECT_GE(c.command_timeout_us, 2 * (20000 + c.period_us));
  EXPECT_LE(c.command_timeout_us, 500000u);
  EXPECT_TRUE(Finite(c.status_hz) && c.status_hz > 0 && c.status_hz <= 1000)
      << c.status_hz;
  EXPECT_GE(c.status_hz * c.command_timeout_us, 4e6);
  at_edge |= c.period_us == 1000 || c.period_us == 20000 ||
             c.command_timeout_us == 2 * (20000 + c.period_us) ||
             c.status_hz == 1000;

  // An actuator owner's period is at most a quarter of the timeout.
  for (const auto& [name, devices] : parsed.subsystems) {
    if (!devices.owns_actuators()) continue;
    const auto* table = talos::config::GetSubsystemTable(parsed, name);
    ASSERT_NE(table, nullptr) << name;
    const auto own = (*table)["period_us"].value<int64_t>();
    const int64_t period = own.value_or(c.period_us);
    EXPECT_LE(period, int64_t{c.command_timeout_us / 4}) << name;
    if (own) {
      ++g_counts.owner_periods;
      at_edge |= period == int64_t{c.command_timeout_us / 4};
    }
  }

  // [simulation] is the robot config's alone: no subsystem's table, where
  // it would be a node parameter no simulator reads, carries it.
  for (const auto& [name, devices] : parsed.subsystems) {
    const auto* table = talos::config::GetSubsystemTable(parsed, name);
    EXPECT_FALSE(table != nullptr && table->contains("simulation")) << name;
  }

  // A commissioned robot requires target coverage.
  if (c.commissioned) {
    ++g_counts.commissioned;
    EXPECT_TRUE(parsed.require_target_coverage);
  }

  EXPECT_LE(c.motors.size(), hw::kMaxMotors);
  at_edge |= c.motors.size() == hw::kMaxMotors;
  const auto can_id = [&](int id) {
    EXPECT_TRUE(id >= 0 && id <= 62) << id;
    at_edge |= id == 0 || id == 62;
  };
  const auto offset = [&](double rot) {
    EXPECT_TRUE(Finite(rot) && rot >= -0.5 && rot < 0.5) << rot;
    at_edge |= rot == -0.5 || rot == std::nextafter(0.5, 0.0);
  };
  for (const auto& m : c.motors) {
    SCOPED_TRACE("motor " + m.name.str());
    can_id(m.can_id);
    for (const double x :
         {m.supply_limit_a, m.stator_limit_a, m.max_voltage,
          m.rotor_to_sensor_ratio, m.sensor_to_mechanism_ratio,
          m.max_velocity_rps, m.cruise_velocity_rps, m.acceleration_rps2}) {
      EXPECT_TRUE(Finite(x) && x > 0) << x;
    }
    EXPECT_LE(m.max_voltage, 12.0);
    EXPECT_LE(m.cruise_velocity_rps, m.max_velocity_rps);
    EXPECT_TRUE(Finite(m.jerk_rps3) && m.jerk_rps3 >= 0) << m.jerk_rps3;
    EXPECT_TRUE(Finite(m.reverse_limit_rot) && Finite(m.forward_limit_rot) &&
                Finite(m.max_torque_current_a));
    for (const auto& g : m.slots) {
      for (const double x : {g.p, g.i, g.d, g.s, g.v, g.a, g.g}) {
        EXPECT_TRUE(Finite(x)) << x;
      }
    }
    at_edge |= m.max_voltage == 12 ||
               m.cruise_velocity_rps == m.max_velocity_rps ||
               m.supply_limit_a == hw::kCeilingMaxSupplyCurrentA ||
               m.stator_limit_a == hw::kCeilingMaxStatorCurrentA ||
               m.max_velocity_rps == hw::kCeilingMaxVelocityRps;
    near_ceiling |= m.supply_limit_a >= 0.9 * hw::kCeilingMaxSupplyCurrentA ||
                    m.stator_limit_a >= 0.9 * hw::kCeilingMaxStatorCurrentA ||
                    m.max_velocity_rps >= 0.9 * hw::kCeilingMaxVelocityRps;
    // Soft limits only in an absolute frame, inside the CANcoder's window.
    if (m.soft_limits) {
      ++g_counts.soft_limits;
      EXPECT_TRUE(m.absolute_position_frame.value);
      EXPECT_EQ(m.feedback, hw::Feedback::kRemoteCANcoder);
      EXPECT_FALSE(m.continuous_wrap);
      EXPECT_LT(m.reverse_limit_rot, m.forward_limit_rot);
      EXPECT_GE(m.reverse_limit_rot * m.sensor_to_mechanism_ratio, -0.5);
      EXPECT_LT(m.forward_limit_rot * m.sensor_to_mechanism_ratio, 0.5);
    }
  }
  for (const auto& s : c.sensors) {
    can_id(s.can_id);
    offset(s.offset_rot);
  }
  for (const auto& ai : c.analog_inputs) {
    EXPECT_TRUE(ai.channel >= 0 && ai.channel <= 7) << ai.channel;
    at_edge |= ai.channel == 7;
  }
  // RoboRIO pins: digital channels 0..30, each claimed once, where MXP PWM
  // channel 10 + i also claims DIO kMxpPin[i] (the HAL's
  // remapMXPPWMChannel).
  constexpr std::array<int, 10> kMxpPin = {10, 11, 12, 13, 18,
                                           19, 20, 21, 22, 23};
  std::array<int, 31> dio_claims{};
  const auto dio = [&](int channel) {
    EXPECT_TRUE(channel >= 0 && channel <= 30) << channel;
    at_edge |= channel == 30;
    if (channel >= 0 && channel <= 30) ++dio_claims[channel];
  };
  for (const auto& di : c.digital_inputs) dio(di.dio);
  for (const auto& d : c.digital_outputs) dio(d.dio);
  for (const auto& e : c.encoders) {
    dio(e.dio_a);
    if (e.kind == hw::EncoderKind::kQuadrature) dio(e.dio_b);
  }
  for (const auto& pwm : c.pwm_outputs) {
    EXPECT_TRUE(pwm.channel >= 0 && pwm.channel <= 19) << pwm.channel;
    at_edge |= pwm.channel == 19;
    if (pwm.channel >= 10 && pwm.channel <= 19) {
      dio(kMxpPin[pwm.channel - 10]);
    }
  }
  for (std::size_t pin = 0; pin < dio_claims.size(); ++pin) {
    EXPECT_LE(dio_claims[pin], 1) << "DIO " << pin;
  }
  for (const auto& e : c.encoders) {
    if (e.kind == hw::EncoderKind::kDutyCycle) {
      offset(e.offset_rot);
    } else {
      EXPECT_TRUE(Finite(e.counts_per_rev) && e.counts_per_rev > 0)
          << e.counts_per_rev;
    }
  }
  g_counts.other_devices += !c.sensors.empty() || !c.analog_inputs.empty() ||
                            !c.encoders.empty() || !c.pwm_outputs.empty();

  // The configuration crosses the wire to the gateway unchanged: encode and
  // decode are an inverse pair over every accepted configuration.
  hw::Config decoded;
  EXPECT_TRUE(hw::DeserializeConfig(hw::SerializeConfig(c), decoded));
  EXPECT_TRUE(decoded == c);

  g_counts.motors += !c.motors.empty();
  g_counts.at_edge += at_edge;
  g_counts.near_ceiling += near_ceiling;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, std::size_t size) {
  // Empty vectors may have a null data pointer; string_view requires a range.
  const std::string_view input(size ? reinterpret_cast<const char*>(data) : "",
                               size);
  ++g_counts.inputs;
  talos::config::RobotConfig parsed;
  try {
    parsed = talos::config::ParseRobotConfigString(input);
  } catch (const std::invalid_argument&) {
    // Syntax and semantic rejection is the parser's documented contract.
    return 0;
  }
  CheckAcceptedConfig(parsed);
  std::ostringstream encoded;
  encoded << toml::toml_formatter{talos::config::TomlData(parsed)};
  const auto again = talos::config::ParseRobotConfigString(encoded.str());
  std::ostringstream canonical;
  canonical << toml::toml_formatter{talos::config::TomlData(again)};
  EXPECT_EQ(canonical.str(), encoded.str());
  return 0;
}

#ifndef TALOS_LIBFUZZER
namespace {

constexpr const char* kRichConfigSeed = R"([robot]
name = "bench"
period_us = 5000
command_timeout_us = 100000
status_hz = 200.0
commissioned = false
require_target_coverage = true
controller_address = "127.0.0.1"
local_address = "10.0.0.2"
controller_port = 5802
local_port = 5803
log_keep_sessions = 10
log_max_bytes = 1048576

[robot.targets]
teleop = ["teleop"]
autonomous = ["auto"]

[studio]
http_port = 5800
max_clients = 4
topic = "/talos/telemetry"

[simulation]
wheel_radius_m = 0.0508

[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.02
base_current_a = 1.5
brownout_voltage_v = 6.75

[simulation.chassis]
mass_kg = 54.0
moment_of_inertia_kg_m2 = 6.0
traction_coefficient = 1.1
cg_height_m = 0.25

[[simulation.swerve_modules]]
drive = "fl_drive"
steer = "fl_steer"
x_m = 0.3
y_m = 0.3

[[simulation.hard_stops]]
motor = "arm_motor"
min_rot = -0.5
max_rot = 2.5

[[simulation.mechanisms]]
motor = "arm_motor"
inertia_kg_m2 = 0.08
load = "flywheel"
viscous_damping_nm_per_radps = 0.01
static_friction_nm = 0.05

[subsystems.drive]
node = "//bench/main_processor/swerve_module:node"
critical = true

[subsystems.drive.motors.fl_drive]
type = "TalonFX"
can_id = 1
foc = true
max_torque_current_a = 40.0
supply_limit_a = 80.0
stator_limit_a = 160.0
max_voltage = 12.0
max_velocity_rps = 130.0
cruise_velocity_rps = 130.0
acceleration_rps2 = 200.0
jerk_rps3 = 0.0
slot0 = { p = 1.0, gravity_type = "Elevator" }

[subsystems.drive.motors.fl_steer]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "fl_enc"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.5
forward_limit_rot = 0.25

[subsystems.drive.sensors.fl_enc]
type = "CANcoder"
can_id = 3
offset_rot = 0.125

[subsystems.drive.geometry]
modules = [{ drive = "fl_drive", steer = "fl_steer", encoder = "fl_enc" }]

[subsystems.arm.motors.arm_motor]
can_id = 4

[subsystems.arm.motors.arm_follower]
can_id = 5
follow = "arm_motor"
oppose_master = true

[subsystems.arm.digital_inputs.home]
dio = 0
sim_motor = "arm_motor"
sim_closed_at_rot = 0.0

[subsystems.arm.digital_inputs.beam]
dio = 1
sim_sensor = "beam"
sim_closed_reads = true

[subsystems.arm.encoders.quad]
type = "QuadratureEncoder"
dio_a = 2
dio_b = 3

[subsystems.arm.teleop]
defaults = { velocity_rps = 0.0, enabled = false }

[[subsystems.arm.teleop.bindings]]
button = 1
while_held = { velocity_rps = 5.0 }

[[subsystems.arm.teleop.bindings]]
axis = 1
field = "velocity_rps"
scale = 10.0
deadband_frac = 0.05
)";

constexpr std::string_view kHostileValues[] = {
    "nan",
    "inf",
    "-inf",
    "1e308",
    "-1e308",
    "1e-320",
    "1e400",
    "9223372036854775807",
    "-9223372036854775808",
    "9223372036854775808",
    "-9223372036854775809",
    "0",
    "-1",
    "-0.0",
    "5e-324",
    "-5e-324",
    "0.5",
    "12.000000000000002",
    "60.000000000000007",
    "100.00000000000001",
    "1000.0000000000001",
    "63",
    "20001",
    "65536",
    "\"\"",
    "\"../escape\"",
    "\"a\\u0000b\"",
    "1979-05-27T:32:00Z",
    "[]",
    "{}",
};

constexpr std::string_view kHostileKeys[] = {
    "robot",
    "studio",
    "simulation",
    "subsystems",
    "include",
    "motors",
    "sensors",
    "can_id",
    "period_us",
    "command_timeout_us",
    "controller_address",
    "dashboard",
    "deadband_frac",
    "max_torque_current_a",
    "supply_limit_a",
    "stator_limit_a",
    "max_voltage",
    "max_velocity_rps",
    "cruise_velocity_rps",
    "acceleration_rps2",
    "jerk_rps3",
    "status_hz",
    "offset_rot",
    "counts_per_rev",
    "channel",
    "soft_limits",
    "follow",
    "battery",
    "chassis",
    "mechanisms",
    "nominal_voltage_v",
    "brownout_voltage_v",
    "mass_kg",
    "inertia_kg_m2",
    "load",
};

std::string MutateStructureAware(std::string input, std::mt19937_64& rng) {
  const int ops = 1 + static_cast<int>(rng() % 4);
  for (int op = 0; op < ops; ++op) {
    switch (rng() % 6) {
      case 0: {
        std::vector<std::size_t> eqs;
        for (std::size_t i = 0; i < input.size(); ++i) {
          if (input[i] == '=') eqs.push_back(i);
        }
        if (!eqs.empty()) {
          const std::size_t pos = eqs[rng() % eqs.size()] + 1;
          std::size_t end = input.find_first_of("\n,}", pos);
          if (end == std::string::npos) end = input.size();
          const auto val = kHostileValues[rng() % std::size(kHostileValues)];
          input.replace(pos, end - pos, " " + std::string(val));
        }
        break;
      }
      case 1: {
        if (!input.empty()) {
          const std::size_t p = rng() % input.size();
          const std::size_t prev = input.rfind('\n', p);
          const std::size_t start = (prev == std::string::npos) ? 0 : prev + 1;
          std::size_t end = input.find('\n', p);
          if (end == std::string::npos) end = input.size();
          input.insert(end, "\n" + input.substr(start, end - start));
        }
        break;
      }
      case 2: {
        static constexpr std::string_view kBadBytes[] = {
            std::string_view("\0", 1),
            "\x01",
            "\x7f",
            "\x80",
            "\xc0\xaf",
            "\xed\xa0\x80",
            "\xff\xfe",
        };
        const std::size_t pos = input.empty() ? 0 : rng() % (input.size() + 1);
        input.insert(pos, kBadBytes[rng() % std::size(kBadBytes)]);
        break;
      }
      case 3: {
        if (!input.empty()) {
          const std::size_t pos = rng() % input.size();
          if (rng() % 2 == 0) {
            input[pos] = static_cast<char>(
                static_cast<unsigned char>(input[pos]) ^ (1u << (rng() % 8)));
          } else {
            const std::size_t len =
                1 + (rng() % std::min<std::size_t>(16, input.size() - pos));
            input.erase(pos, len);
          }
        }
        break;
      }
      case 4: {
        const std::size_t pos = input.empty() ? 0 : rng() % (input.size() + 1);
        std::size_t nl = input.find('\n', pos);
        if (nl == std::string::npos) nl = input.size();
        const auto k = kHostileKeys[rng() % std::size(kHostileKeys)];
        const auto v = kHostileValues[rng() % std::size(kHostileValues)];
        input.insert(nl, "\n" + std::string(k) + " = " + std::string(v) + "\n");
        break;
      }
      default: {
        if (input.size() > 1) input.resize(rng() % input.size());
        break;
      }
    }
  }
  return input;
}

void RunOne(std::string_view text) {
  LLVMFuzzerTestOneInput(reinterpret_cast<const uint8_t*>(text.data()),
                         text.size());
}

// A whole config built key by key: each bounded key mostly at a value on the
// accepted side of its bound (often exactly at it), sometimes one just past
// it, so about one config in five loads (each refused key refuses its
// config) and every property has accepted configs at its edges to check.
// A value next to a bound at 0 is the smallest normal double: a subnormal's
// parse is the host C++ library's (libc++'s stream refuses one, libstdc++'s
// accepts it), so no value the generator expects accepted may be one.
//
// One seed must give the same configs on every compiler, so a case seen on
// one host reproduces on another: every engine draw (Below, Chance, Pick,
// Value, CanId) is its own full expression, a ternary's condition or branch,
// or an element of a braced list. Never two draws in the operands of one `+`
// or the arguments of one call: their order is unspecified, and GCC and Clang
// pick different ones.
constexpr std::string_view kSmallestPositive = "2.2250738585072014e-308";
constexpr std::string_view kSmallestNegative = "-2.2250738585072014e-308";

class ConfigGenerator {
 public:
  explicit ConfigGenerator(uint64_t seed) : rng_(seed) {}

  std::string Next() {
    next_can_ = 1;
    std::string text = Robot();
    const int subsystems = 1 + Below(3);
    for (int s = 0; s < subsystems; ++s) text += Subsystem(s);
    return text;
  }

 private:
  int Below(std::size_t n) { return static_cast<int>(rng_() % n); }
  bool Chance(int percent) { return Below(100) < percent; }
  std::string Pick(std::initializer_list<std::string_view> values) {
    return std::string{*(values.begin() + Below(values.size()))};
  }
  // `good` nine times in ten, else `bad`.
  std::string Value(std::initializer_list<std::string_view> good,
                    std::initializer_list<std::string_view> bad) {
    return Chance(10) ? Pick(bad) : Pick(good);
  }
  static std::string Line(std::string_view key, const std::string& value) {
    return std::string{key} + " = " + value + "\n";
  }
  std::string CanId() {
    return Chance(4) ? Pick({"0", "62", "63", "-1"})
                     : std::to_string(next_can_++);
  }

  std::string Robot() {
    period_us_ = Chance(10)
                     ? (Chance(50) ? 999 : 20001)
                     : std::stoi(Pick({"1000", "5000", "10000", "20000"}));
    const int min_timeout = 2 * (20000 + period_us_);
    timeout_us_ = Chance(10) ? (Chance(50) ? min_timeout - 1 : 500001)
                             : std::stoi(Pick({std::to_string(min_timeout),
                                               "100000", "200000", "500000"}));
    std::string text = "[robot]\n" +
                       Line("period_us", std::to_string(period_us_)) +
                       Line("command_timeout_us", std::to_string(timeout_us_));
    if (Chance(50)) {
      text += Line("status_hz", Value({"40", "200", "1000"},
                                      {"0", "1000.0000000000001", "39"}));
    }
    if (Chance(25)) {
      text += Line("commissioned", "true");
      if (Chance(20)) text += Line("require_target_coverage", "false");
    }
    if (Chance(10)) text += "[simulation]\n" + Line("wheel_radius_m", "0.05");
    return text;
  }

  std::string Subsystem(int s) {
    const std::string prefix = "[subsystems.s" + std::to_string(s);
    std::string text;
    if (Chance(40)) {
      const int quarter = timeout_us_ / 4;
      text += prefix + "]\n" +
              Line("period_us", Chance(15)
                                    ? std::to_string(quarter + 1)
                                    : Pick({std::to_string(quarter), "5000"}));
    }
    if (Chance(3)) {
      // The robot config's section in a subsystem's table.
      text += prefix + ".simulation]\n" + Line("wheel_radius_m", "0.05");
    }
    if (s == 0 && Chance(5)) {
      // The motor cap and one past it, each motor with nothing else to
      // refuse.
      const int motors =
          static_cast<int>(talos::hardware::kMaxMotors) + Below(2);
      for (int m = 0; m < motors; ++m) {
        text += prefix + ".motors.many" + std::to_string(m) + "]\n" +
                Line("can_id", std::to_string(next_can_++));
      }
      return text;
    }
    const int motors = Below(3);
    for (int m = 0; m < motors; ++m) {
      text += Motor(prefix, "m" + std::to_string(s) + "_" + std::to_string(m));
    }
    if (s == 0 && Chance(40)) text += OtherDevices(prefix);
    return text;
  }

  std::string Motor(const std::string& prefix, const std::string& name) {
    std::string text =
        prefix + ".motors." + name + "]\n" + Line("can_id", CanId());
    const auto maybe = [&](std::string_view key,
                           std::initializer_list<std::string_view> good,
                           std::initializer_list<std::string_view> bad) {
      if (Chance(40)) text += Line(key, Value(good, bad));
    };
    maybe("supply_limit_a", {kSmallestPositive, "40", "80"},
          {"0", "80.00000000000001", "120"});
    maybe("stator_limit_a", {kSmallestPositive, "80", "160"},
          {"0", "160.00000000000003", "180"});
    maybe("max_voltage", {kSmallestPositive, "4", "12"},
          {"0", "12.000000000000002"});
    maybe("acceleration_rps2", {kSmallestPositive, "40"}, {"0"});
    maybe("jerk_rps3", {"0", "100"}, {kSmallestNegative});
    maybe("rotor_to_sensor_ratio", {"1", kSmallestPositive, "2"}, {"0"});
    maybe("sensor_to_mechanism_ratio", {"1", "0.5", "2"}, {"0"});
    if (Chance(30)) {
      const std::string p = Value({"0", "1.5"}, {"nan", "-1"});
      const std::string g = Value({"0", "0.25"}, {"inf"});
      text += Line("slot0", "{ p = " + p + ", g = " + g + " }");
    }
    if (Chance(50)) {
      // Cruise at, below or just past the motor's own velocity limit.
      const bool fast = Chance(50);
      const std::string max = fast ? "130" : "10";
      const std::string past =
          fast ? "130.00000000000003" : "10.000000000000002";
      text += Line("max_velocity_rps", Chance(10) ? past : max);
      text += Line("cruise_velocity_rps",
                   Value({kSmallestPositive, "5", max}, {"0", past}));
    }
    if (Chance(25)) {
      // An absolute frame from a remote CANcoder, with soft limits; now and
      // then the rezero frame, where a device reset would move them.
      const std::string sensor = name + "_encoder";
      text += Line("feedback", "\"RemoteCANcoder\"") +
              Line("feedback_sensor", "\"" + sensor + "\"") +
              Line("soft_limits", "true");
      if (!Chance(10)) text += Line("position_frame", "\"absolute\"");
      const bool bad = Chance(15);
      const std::string limits =
          bad ? Pick({"-0.50000000000000011,0.25", "-0.25,0.5", "0.3,0.2"})
              : Pick({"-0.5,0.25", "-0.25,0.49999999999999994", "0,0.1"});
      const auto comma = limits.find(',');
      text += Line("reverse_limit_rot", limits.substr(0, comma)) +
              Line("forward_limit_rot", limits.substr(comma + 1)) + prefix +
              ".sensors." + sensor + "]\n" + Line("can_id", CanId());
    }
    return text;
  }

  std::string OtherDevices(const std::string& prefix) {
    std::string text = prefix + ".sensors.gyro]\ntype = \"Pigeon2\"\n";
    text += Line("can_id", CanId());
    text += Line("offset_rot", Value({"-0.5", "0.49999999999999994", "0"},
                                     {"0.5", "-0.50000000000000011"}));
    text += prefix + ".analog_inputs.pot]\n";
    text += Line("channel", Value({"0", "7"}, {"8", "-1"}));
    text += prefix + ".pwm_outputs.light]\n";
    // MXP PWM 14 and 19 share DIO 18 and 23, which nothing else claims;
    // PWM 10 shares DIO 10, the quadrature encoder's dio_a.
    text += Line("channel", Value({"0", "14", "19"}, {"20", "-1", "10"}));
    text += prefix + ".encoders.absolute]\ntype = \"DutyCycleEncoder\"\n";
    text += Line("dio", Value({"9", "30"}, {"31"}));
    text += Line("offset_rot", Value({"-0.5", "0.49999999999999994", "0"},
                                     {"0.5", "-0.50000000000000011"}));
    text += prefix + ".encoders.quadrature]\ndio_a = 10\ndio_b = 11\n";
    text += Line("counts_per_rev", Value({"2048", kSmallestPositive}, {"0"}));
    return text;
  }

  std::mt19937_64 rng_;
  int next_can_ = 1;
  int period_us_ = 5000;
  int timeout_us_ = 100000;
};

}  // namespace

// REQ-CONTRACT-17: whole configs generated key by key with every bounded
// key near its bound reach the property oracle (CheckAcceptedConfig) on
// both sides of each bound. The floors keep the generator from degenerating
// into configs config load refuses, which would make every property pass
// vacuously.
TEST(ConfigFuzzTest, GeneratedConfigsKeepEveryPropertyConfigLoadPromises) {
  g_counts = {};
  ConfigGenerator generator(0x7a105c0f16b0d5ULL);
  constexpr int kCases = 4000;
  // FNV-1a 64 over every generated text in order: two hosts that print the
  // same value fuzzed the same corpus.
  uint64_t corpus_hash = 0xcbf29ce484222325ULL;
  for (int i = 0; i < kCases; ++i) {
    const std::string text = generator.Next();
    for (const unsigned char c : text) {
      corpus_hash = (corpus_hash ^ c) * 0x100000001b3ULL;
    }
    RunOne(text);
  }
  std::printf(
      "config_fuzz_test: %d of %d generated configs accepted (corpus hash "
      "%016llx); with a motor %d, a limit near its ceiling %d, a key at its "
      "edge %d, an owner period %d, commissioned %d, soft limits %d, other "
      "devices %d\n",
      g_counts.accepted, g_counts.inputs,
      static_cast<unsigned long long>(corpus_hash), g_counts.motors,
      g_counts.near_ceiling, g_counts.at_edge, g_counts.owner_periods,
      g_counts.commissioned, g_counts.soft_limits, g_counts.other_devices);
  EXPECT_GE(g_counts.accepted, kCases / 10);
  EXPECT_LE(g_counts.accepted, kCases * 4 / 5);
  for (const int exercised :
       {g_counts.motors, g_counts.near_ceiling, g_counts.at_edge,
        g_counts.owner_periods, g_counts.commissioned, g_counts.soft_limits,
        g_counts.other_devices}) {
    EXPECT_GE(exercised, 100);
  }
}

TEST(ConfigFuzzTest, BoundedMutations) {
  std::vector<std::vector<uint8_t>> seeds;
  // Every seed is a complete, accepted config, so mutations reach semantic
  // validation and not only the TOML syntax layer.
  for (const auto* text :
       {"[robot]\nperiod_us = 10000\n"
        "[subsystems.drive.motors.left]\ntype = 'TalonFX'\ncan_id = 1\n",
        "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
        "[subsystems.arm.motors.joint]\ncan_id = 2\nmax_velocity_rps = 10.0\n"
        "[subsystems.arm.sensors.encoder]\ncan_id = 3\n",
        "[robot.targets]\nteleop = ['teleop']\nautonomous = ['auto']\n"
        "[subsystems.drive.motors.left]\ncan_id = 1\n"}) {
    // Seeds come from TOML's encoder, not hand-crafted wire fragments.
    const auto table = toml::parse(text);
    std::ostringstream encoded;
    encoded << toml::toml_formatter{table};
    EXPECT_NO_THROW(talos::config::ParseRobotConfigString(encoded.str()))
        << encoded.str();
    const auto bytes = encoded.str();
    seeds.emplace_back(bytes.begin(), bytes.end());
  }
  talos::protocol::testing::RunCorpus(seeds, LLVMFuzzerTestOneInput);
}

TEST(ConfigFuzzTest, SeededStructureAwareMutationsAndEdgeCases) {
  ASSERT_NO_THROW(talos::config::ParseRobotConfigString(kRichConfigSeed));

  std::mt19937_64 rng(0x5eedcafe1234abcdULL);
  for (int i = 0; i < 1500; ++i) {
    RunOne(MutateStructureAware(kRichConfigSeed, rng));
  }

  // Hostile numeric, UTF-8, NUL, and duplicate-key cases.
  for (const std::string_view value : kHostileValues) {
    RunOne(std::string("[robot]\nperiod_us = ") + std::string(value) +
           "\n[subsystems.a.motors.m]\ncan_id = " + std::string(value) +
           "\n[subsystems.a.teleop]\ndefaults = { v = " + std::string(value) +
           " }\n");
  }
  for (const std::string_view bad : {
           std::string_view("a = \"x\0y\"\n", 9),
           std::string_view(
               "[subsystems.a]\nk = \"\x80\xc0\xaf\xed\xa0\x80\"\n"),
           std::string_view("[robot]\nperiod_us = 5000\nperiod_us = 5000\n"),
       }) {
    RunOne(bad);
  }

  // Deep nesting across arrays, inline tables, headers, and dotted keys
  // (including combined header + dotted key depth that previously broke
  // round-trip formatting or overflowed the stack).
  RunOne("a = " + std::string(300, '[') + "1" + std::string(300, ']') + "\n");
  {
    std::string inline_tbl = "a = ";
    for (int i = 0; i < 300; ++i) inline_tbl += "{k=";
    inline_tbl += "1" + std::string(300, '}');
    RunOne(inline_tbl);
  }
  {
    std::string deep_header = "[subsystems";
    for (int i = 0; i < 5000; ++i) deep_header += ".p";
    deep_header += "]\nk = 1\n";
    RunOne(deep_header);
  }
  {
    std::string split_depth = "[subsystems";
    for (int i = 0; i < 240; ++i) split_depth += ".a";
    split_depth += "]\n";
    for (int i = 0; i < 25; ++i) split_depth += "b.";
    split_depth += "k = 1\n";
    RunOne(split_depth);
  }
  {
    std::string deep_inline = "[subsystems";
    for (int i = 0; i < 254; ++i) deep_inline += ".a";
    deep_inline += "]\nx.y = { z = 1 }\n";
    RunOne(deep_inline);
  }

  // Huge strings and oversized device counts stay bounded and throw only
  // std::invalid_argument.
  RunOne("[subsystems.a]\nnode = \"" + std::string(65536, 'x') +
         "\"\n[subsystems.a.motors.m]\ncan_id = 1\n");
  {
    std::string many_motors;
    for (int i = 0; i < 200; ++i) {
      many_motors += "[subsystems.a.motors.m" + std::to_string(i) +
                     "]\ncan_id = " + std::to_string(i % 63) +
                     "\nfollow = \"m199\"\n";
    }
    RunOne(many_motors);
  }
}

TEST(ConfigFuzzTest, MalformedAndSymlinkPathsThrowInvalidArgument) {
  namespace fs = std::filesystem;
  const fs::path root = fs::path(::testing::TempDir()) / "config_fuzz_paths";
  std::error_code ec;
  fs::remove_all(root, ec);
  fs::create_directories(root / "subsystems", ec);
  {
    std::ofstream(root / "subsystems" / "drive.toml")
        << "[subsystem]\nname = \"drive\"\n[motors.m]\ncan_id = 1\n";
  }
  fs::create_symlink(root / "subsystems" / "loop_b.toml",
                     root / "subsystems" / "loop_a.toml", ec);
  fs::create_symlink(root / "subsystems" / "loop_a.toml",
                     root / "subsystems" / "loop_b.toml", ec);

  const fs::path robot = root / "robot.toml";
  for (const std::string& content : {
           std::string("[subsystems.drive.trajectories]\nt = "
                       "\"subsystems/loop_a.toml\"\n"
                       "[subsystems.drive.motors.m]\ncan_id = 1\n"),
           std::string("[studio]\ndashboard = \"subsystems/loop_a.toml\"\n"
                       "[subsystems.drive.motors.m]\ncan_id = 1\n"),
           std::string("[subsystems.drive.trajectories]\nt = \"") +
               std::string(5000, 'a') +
               "\"\n[subsystems.drive.motors.m]\ncan_id = 1\n",
           std::string("[studio]\ndashboard = \"") + std::string(5000, 'a') +
               "\"\n[subsystems.drive.motors.m]\ncan_id = 1\n",
           std::string("include = \"subsystems\"\n"
                       "[subsystems.drive.motors.m]\ncan_id = 1\n"),
           std::string("include = \"../outside.toml\"\n"),
       }) {
    {
      std::ofstream out(robot, std::ios::binary | std::ios::trunc);
      out.write(content.data(), static_cast<std::streamsize>(content.size()));
    }
    EXPECT_THROW(talos::config::ParseRobotConfig(robot.string()),
                 std::invalid_argument)
        << content;
  }

  // Embedded NUL byte and path traversal in paths must be rejected as
  // std::invalid_argument.
  EXPECT_THROW(talos::config::ParseRobotConfigString(
                   "[studio]\ndashboard = \"a\\u0000b\"\n"
                   "[subsystems.drive.motors.m]\ncan_id = 1\n"),
               std::invalid_argument);
  EXPECT_THROW(talos::config::ParseRobotConfigString(
                   "[subsystems.drive.trajectories]\nt = \"a\\u0000b\"\n"
                   "[subsystems.drive.motors.m]\ncan_id = 1\n"),
               std::invalid_argument);
  EXPECT_THROW(talos::config::ParseRobotConfigString(
                   "[simulation.mujoco]\nrobot_model = \"../outside.xml\"\n"
                   "[subsystems.drive.motors.m]\ncan_id = 1\n"),
               std::invalid_argument);
  EXPECT_THROW(talos::config::ParseRobotConfigString(
                   "[simulation.mujoco]\nrobot_model = \"a\\u0000b.xml\"\n"
                   "[subsystems.drive.motors.m]\ncan_id = 1\n"),
               std::invalid_argument);

  fs::remove_all(root, ec);
}

// toml++ 3.4.0 asserted (UB under NDEBUG) when a table header began with a
// character that cannot start a key, or when a date-time separator was not
// followed by an hour digit; third_party/tomlplusplus_parser_ub.patch makes
// these ordinary parse errors.
TEST(ConfigFuzzTest, ParserUbGuardsRejectMalformedInputsSafely) {
  for (const std::string_view text :
       {std::string_view{"[#motors]\n"}, std::string_view{"[=drive]\n"},
        std::string_view{"[,]\n"}, std::string_view{"[[#x]]\n"},
        std::string_view{"[\0]\n", 4}, std::string_view{"[\xc3\xa9]\n"},
        std::string_view{"d = 1979-05-27T:32:00Z\n"},
        std::string_view{"d = 1979-05-27  00:00\n"},
        std::string_view{"d = 1979-05-27t+00:00\n"}}) {
    EXPECT_THROW(talos::config::ParseRobotConfigString(text),
                 std::invalid_argument)
        << text;
  }
}

// toml++ 3.4.0's whitespace classifier reached TOML_UNREACHABLE for U+00A1..
// U+049A and other unfiltered buckets, so these comments (a competition robot's
// vision.toml has the first two) were UB on every parse. UBSan
// (--config=asan) fails this test without third_party/tomlplusplus_parser_
// ub.patch.
TEST(ConfigFuzzTest, NonAsciiCommentsParse) {
  EXPECT_NO_THROW(talos::config::ParseRobotConfigString(
      "# \xc2\xb1"
      "1 deg \xe2\x89\x88 0.0175 rad, 5 \xc2\xb5s, \xe3\x80\x81\n"
      "[subsystems.drive.motors.left] # \xc2\xb0\n"
      "can_id = 1\n"));
}
#endif
