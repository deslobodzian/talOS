// The State, Command and config encodings, pinned to the protocol version
// they are spoken under (tools/data_flow_sizes_test.cc, REQ-DEV-35).
// Recorded sessions keep these bytes and are decoded by later builds' codecs
// only under the version their manifest records (REQ-OPS-51), so an encoding
// change that keeps every length, made without bumping kProtocolVersion,
// would decode every earlier session wrongly with no warning; and the two
// ends of the link refuse each other only by version. This test fails on any
// change to the bytes of a fully populated packet or configuration: bump
// kProtocolVersion with the change and regenerate the constants it prints.
// Every value is exactly representable (dyadic fractions, tenths that the
// signed-tenths fields hold exactly), so the bytes are the same on every
// host.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/tuning.h"
#include "talOS/protocol/types.h"

namespace talos::hardware {
namespace {

// The encodings this file pins and the protocol version they belong to.
constexpr std::uint16_t kGoldenVersion = 16;
constexpr std::size_t kStateBytes = 1427;
constexpr std::uint64_t kStateHash = 0x2c1becc42372bd69;
constexpr std::size_t kCommandBytes = 528;
constexpr std::uint64_t kCommandHash = 0xedfd982fc7a386ee;
constexpr std::size_t kConfigBytes = 13411;
constexpr std::uint64_t kConfigHash = 0x563ea6fb7871367d;
constexpr std::size_t kConfigAckBytes = 73;
constexpr std::uint64_t kConfigAckHash = 0x5bb2a6a1ba54817a;
constexpr std::size_t kTuningRequestBytes = 120;
constexpr std::uint64_t kTuningRequestHash = 0x95259ed57b1d7626;
constexpr std::size_t kTuningAckBytes = 121;
constexpr std::uint64_t kTuningAckHash = 0x45f3594ee597e5b8;
constexpr std::size_t kGatewayHealthBytes = 60;
constexpr std::uint64_t kGatewayHealthHash = 0x5d312749b32b3dd4;

std::uint64_t Fnv1a64(std::span<const std::uint8_t> bytes) {
  std::uint64_t hash = 0xcbf29ce484222325ull;
  for (const std::uint8_t byte : bytes) {
    hash ^= byte;
    hash *= 0x100000001b3ull;
  }
  return hash;
}

std::string Hex(std::uint64_t value) {
  char text[32];
  std::snprintf(text, sizeof text, "0x%016llx",
                static_cast<unsigned long long>(value));
  return text;
}

// Every device slot filled, every field a value of its own.
State FullState() {
  State s;
  s.config_id = 0x0102030405060708ull;
  s.boot_id = 0x1112131415161718ull;
  s.epoch = 0x2122232425262728ull;
  s.sample_time_us = 0x3132333435363738ull;
  s.last_command_sequence = 0x4142434445464748ull;
  s.clock_probe_time_us = 0x5152535455565758ull;
  s.sequence = 0x6162636465666768ull;
  s.build = {0x7172737475767778ull, GatewayProgram::kRoboRio, true};
  s.flags = kConfigured | kEnabled | kCommandActive;
  s.motor_count = kMaxMotors;
  s.sensor_count = kMaxSensors;
  s.digital_input_count = kMaxDigitalInputs;
  s.digital_output_count = kMaxDigitalOutputs;
  s.analog_input_count = kMaxAnalogInputs;
  s.encoder_count = kMaxEncoders;
  s.pwm_output_count = kMaxPwmOutputs;
  s.led_count = kMaxLeds;
  for (std::size_t i = 0; i < kMaxMotors; ++i) {
    const double k = static_cast<double>(i);
    auto& m = s.motors[i];
    m.id = static_cast<std::uint16_t>(0x100 + i);
    m.valid = i % 2 == 0;
    m.position_rot = 1.25 + k;
    m.velocity_rps = -2.5 - k;
    m.voltage = 0.75 + k;
    m.stator_current_a = 10.5 + k;
    m.position_age_us = static_cast<std::uint32_t>(1000 + i);
    m.velocity_age_us = static_cast<std::uint32_t>(2000 + i);
    m.fault_flags = static_cast<std::uint32_t>(0x00010001u << (i % 16));
    m.temperature_c = 30.5 + k;
    m.supply_current_a = -1.5 - k;
  }
  for (std::size_t i = 0; i < kMaxSensors; ++i) {
    const double k = static_cast<double>(i);
    auto& m = s.sensors[i];
    m.id = static_cast<std::uint16_t>(0x200 + i);
    m.valid = i % 2 == 1;
    m.position_rot = 0.125 + k;
    m.velocity_rps = -0.25 - k;
    m.pitch_rot = 0.0625 + k / 8;
    m.roll_rot = -0.0625 - k / 8;
    m.detected = i % 3 == 0;
    m.position_age_us = static_cast<std::uint32_t>(3000 + i);
    m.velocity_age_us = static_cast<std::uint32_t>(4000 + i);
  }
  for (std::size_t i = 0; i < kMaxDigitalInputs; ++i) {
    s.digital_inputs[i] = {static_cast<std::uint16_t>(0x300 + i), true,
                           i % 2 == 0};
  }
  for (std::size_t i = 0; i < kMaxDigitalOutputs; ++i) {
    s.digital_outputs[i] = {static_cast<std::uint16_t>(0x400 + i), i % 2 == 0,
                            true};
  }
  for (std::size_t i = 0; i < kMaxAnalogInputs; ++i) {
    s.analog_inputs[i] = {static_cast<std::uint16_t>(0x500 + i), true,
                          2.5 + static_cast<double>(i),
                          static_cast<std::uint32_t>(5000 + i)};
  }
  for (std::size_t i = 0; i < kMaxEncoders; ++i) {
    s.encoders[i] = {static_cast<std::uint16_t>(0x600 + i), true,
                     3.5 + static_cast<double>(i),
                     -4.5 - static_cast<double>(i),
                     static_cast<std::uint32_t>(6000 + i)};
  }
  for (std::size_t i = 0; i < kMaxPwmOutputs; ++i) {
    s.pwm_outputs[i] = {static_cast<std::uint16_t>(0x700 + i), true,
                        -0.5 + static_cast<double>(i) / 4};
  }
  for (std::size_t i = 0; i < kMaxLeds; ++i) {
    s.leds[i] = {static_cast<std::uint16_t>(0x780 + i), i % 2 == 0};
  }
  s.health.valid = true;
  s.health.battery_v = 12.25;
  s.health.brownout = true;
  s.health.can_bus_count = 3;
  s.health.can_bus_index = 2;
  s.health.can_bus = {CanBusReadState::kStale,
                      0.375f,
                      0x11121314,
                      0x21222324,
                      200,
                      100,
                      0x31323334};
  s.counters = {0x41424344, 0x51525354, 0x61626364, 0x71727374};
  return s;
}

Command FullCommand() {
  Command c;
  c.config_id = 0x8182838485868788ull;
  c.boot_id = 0x9192939495969798ull;
  c.epoch = 0xA1A2A3A4A5A6A7A8ull;
  c.observed_time_us = 0xB1B2B3B4B5B6B7B8ull;
  c.count = kMaxMotors;
  c.digital_output_count = kMaxDigitalOutputs;
  c.pwm_output_count = kMaxPwmOutputs;
  c.led_count = kMaxLeds;
  for (std::size_t i = 0; i < kMaxMotors; ++i) {
    c.motors[i] = {
        static_cast<std::uint16_t>(0x800 + i),
        static_cast<Mode>(i % (static_cast<std::size_t>(kLastMode) + 1)),
        static_cast<std::uint8_t>(i % 3), 0.5 + static_cast<double>(i),
        -0.25 - static_cast<double>(i)};
  }
  for (std::size_t i = 0; i < kMaxDigitalOutputs; ++i) {
    c.digital_outputs[i] = {static_cast<std::uint16_t>(0x900 + i), i % 2 == 1};
  }
  // Pulses and outputs that send none, alternately.
  for (std::size_t i = 0; i < kMaxPwmOutputs; ++i) {
    const auto id = static_cast<std::uint16_t>(0xA00 + i);
    c.pwm_outputs[i] =
        i % 2 == 0
            ? PwmRequest{id, PwmMode::kPulse, 0.75 - static_cast<double>(i) / 2}
            : PwmRequest{.id = id};
  }
  for (std::size_t i = 0; i < kMaxLeds; ++i) {
    const auto id = static_cast<std::uint16_t>(0xB00 + i);
    c.leds[i] =
        i % 2 == 0
            ? LedRequest{id, LedMode::kStrobe, 255, 128, 64, 32, 0, 16, 4.0f,
                         200}
            : LedRequest{.id = id};
  }
  return c;
}

// Every device slot filled, every name and bus at its 63-byte limit, every
// field a value of its own: the largest configuration the wire carries.
Config FullConfig() {
  Config c;
  c.period_us = 0x01020304;
  c.command_timeout_us = 0x11121314;
  c.status_hz = 187.5;
  c.commissioned = true;
  std::uint16_t next_id = 1;
  const auto name = [&next_id](char fill) {
    const auto suffix = std::to_string(next_id);
    return std::string(63 - suffix.size(), fill) + suffix;
  };
  for (std::size_t i = 0; i < kMaxMotors; ++i) {
    const double k = static_cast<double>(i);
    MotorConfig m;
    m.name = name('m');
    m.id = next_id++;
    m.can_id = static_cast<int>(i);
    m.bus = std::string(63, static_cast<char>('a' + i % 4));
    m.inverted = i % 2 == 0;
    m.brake = i % 3 == 0;
    m.master_id = i % 2 == 1 ? static_cast<std::uint16_t>(i) : 0;
    m.oppose_master = i % 4 == 1;
    m.supply_limit_a = 20.5 + k;
    m.stator_limit_a = 40.25 + k;
    m.max_voltage = 6.125 + k / 4;
    m.feedback = static_cast<Feedback>(i % 4);
    m.feedback_sensor_id = static_cast<std::uint16_t>(0x200 + i);
    m.rotor_to_sensor_ratio = 1.5 + k;
    m.sensor_to_mechanism_ratio = 2.75 + k;
    m.continuous_wrap = i % 2 == 1;
    m.soft_limits = i % 3 == 2;
    m.reverse_limit_rot = -3.5 - k;
    m.forward_limit_rot = 4.5 + k;
    m.forward_limit_switch = static_cast<LimitSwitch>(i % 3);
    m.reverse_limit_switch = static_cast<LimitSwitch>((i + 1) % 3);
    m.max_velocity_rps = 50.5 + k;
    m.cruise_velocity_rps = 25.25 + k;
    m.acceleration_rps2 = 60.75 + k;
    m.jerk_rps3 = 100.0 + k;
    m.motion_magic_expo_kv = 0.125 + k / 32;
    m.motion_magic_expo_ka = 0.25 + k / 32;
    for (std::size_t s = 0; s < m.slots.size(); ++s) {
      const double j = k + static_cast<double>(s) / 8;
      m.slots[s] = {
          0.5 + j,  0.25 + j, 0.125 + j, 0.0625 + j,
          0.75 + j, 1.5 + j,  2.25 + j,  static_cast<GravityType>((i + s) % 2)};
    }
    m.controller =
        i % 5 == 0 ? ControllerKind::kTalonFXS : ControllerKind::kTalonFX;
    m.motor_arrangement = m.controller == ControllerKind::kTalonFXS
                              ? MotorArrangement::kMinionJst
                              : MotorArrangement::kNone;
    m.foc = m.controller == ControllerKind::kTalonFX && i % 2 == 0;
    m.max_torque_current_a = m.foc ? 20.125 + k : 0;
    c.motors.push_back(m);
  }
  for (std::size_t i = 0; i < kMaxSensors; ++i) {
    SensorConfig s;
    s.name = name('s');
    s.id = next_id++;
    s.kind = i % 3 == 0   ? SensorKind::kCANcoder
             : i % 3 == 1 ? SensorKind::kPigeon2
                          : SensorKind::kCANrange;
    s.can_id = static_cast<int>(20 + i);
    s.bus = std::string(63, static_cast<char>('e' + i % 4));
    s.inverted = i % 2 == 1;
    s.offset_rot = -0.5 + static_cast<double>(i) / 16;
    s.mount_pitch_rot = -0.25 + static_cast<double>(i) / 32;
    s.mount_roll_rot = 0.125 - static_cast<double>(i) / 32;
    s.proximity_threshold_m = 0.5 + static_cast<double>(i) / 8;
    s.proximity_hysteresis_m = 0.0625;
    s.min_signal_strength = 2048.0 + static_cast<double>(i) * 16;
    s.fov_center_x_deg = -4.0 + static_cast<double>(i) / 2;
    s.fov_center_y_deg = 4.0 - static_cast<double>(i) / 2;
    s.fov_range_x_deg = 16.0;
    s.fov_range_y_deg = 20.0;
    c.sensors.push_back(s);
  }
  for (std::size_t i = 0; i < kMaxDigitalInputs; ++i) {
    c.digital_inputs.push_back({next_id, name('i'), static_cast<int>(i)});
    ++next_id;
  }
  for (std::size_t i = 0; i < kMaxDigitalOutputs; ++i) {
    c.digital_outputs.push_back({next_id, name('o'), static_cast<int>(10 + i)});
    ++next_id;
  }
  for (std::size_t i = 0; i < kMaxAnalogInputs; ++i) {
    c.analog_inputs.push_back({next_id, name('a'), static_cast<int>(i)});
    ++next_id;
  }
  for (std::size_t i = 0; i < kMaxEncoders; ++i) {
    EncoderConfig e;
    e.name = name('e');
    e.id = next_id++;
    e.kind = i % 2 == 0 ? EncoderKind::kQuadrature : EncoderKind::kDutyCycle;
    e.dio_a = static_cast<int>(14 + 2 * i);
    e.dio_b = i % 2 == 0 ? static_cast<int>(15 + 2 * i) : -1;
    e.counts_per_rev = 2048 + static_cast<double>(i);
    e.offset_rot = 0.125 * static_cast<double>(i);
    c.encoders.push_back(e);
  }
  for (std::size_t i = 0; i < kMaxPwmOutputs; ++i) {
    c.pwm_outputs.push_back({next_id, name('p'), static_cast<int>(i)});
    ++next_id;
  }
  for (std::size_t i = 0; i < kMaxLeds; ++i) {
    LedConfig l;
    l.name = name('l');
    l.id = next_id++;
    l.can_id = static_cast<int>(40 + i);
    l.bus = std::string(63, static_cast<char>('i' + i));
    l.strip_type = static_cast<LedStripType>(i % 6);
    l.brightness = 0.5 + static_cast<double>(i) / 4;
    l.led_count = static_cast<std::uint16_t>(30 + i * 10);
    c.leds.push_back(l);
  }
  return c;
}

// Guards: the State and Command bytes of protocol kGoldenVersion. A failure
// here is a wire change: bump kProtocolVersion (talOS/protocol/types.h) and
// regenerate the constants above from the values this prints.
// REQ-OPS-51, REQ-SAFE-43
TEST(WireGolden, StateAndCommandBytesBelongToTheirProtocolVersion) {
  ASSERT_EQ(protocol::kProtocolVersion, kGoldenVersion)
      << "kProtocolVersion changed: regenerate this file's constants for "
         "protocol "
      << protocol::kProtocolVersion;
  std::array<std::uint8_t, kMaxStateSize> state{};
  const std::size_t state_size = Encode(FullState(), state);
  const std::uint64_t state_hash = Fnv1a64(std::span{state}.first(state_size));
  EXPECT_TRUE(state_size == kStateBytes && state_hash == kStateHash)
      << "the State encoding changed: bump kProtocolVersion and regenerate "
         "this constant (now "
      << state_size << " bytes, hash " << Hex(state_hash) << ")";
  std::array<std::uint8_t, kMaxCommandSize> command{};
  const std::size_t command_size = Encode(FullCommand(), command);
  const std::uint64_t command_hash =
      Fnv1a64(std::span{command}.first(command_size));
  EXPECT_TRUE(command_size == kCommandBytes && command_hash == kCommandHash)
      << "the Command encoding changed: bump kProtocolVersion and regenerate "
         "this constant (now "
      << command_size << " bytes, hash " << Hex(command_hash) << ")";
}

// Guards: the config bytes of protocol kGoldenVersion, which the bridge
// pushes and the RoboRIO saves. A failure here is a wire change: bump
// kProtocolVersion (talOS/protocol/types.h) and regenerate the constants above.
// REQ-OPS-51, REQ-CONTRACT-39, REQ-SAFE-43
TEST(WireGolden, ConfigBytesBelongToTheirProtocolVersion) {
  ASSERT_EQ(protocol::kProtocolVersion, kGoldenVersion);
  const std::vector<std::uint8_t> config = SerializeConfig(FullConfig());
  const std::uint64_t config_hash = Fnv1a64(config);
  EXPECT_TRUE(config.size() == kConfigBytes && config_hash == kConfigHash)
      << "the config encoding changed: bump kProtocolVersion and regenerate "
         "this constant (now "
      << config.size() << " bytes, hash " << Hex(config_hash) << ")";
}

// Guards: the ConfigAck bytes of protocol kGoldenVersion. A failure here is a
// wire change: bump kProtocolVersion (talOS/protocol/types.h) and regenerate
// the constants above. REQ-OPS-51, REQ-CONTRACT-02
TEST(WireGolden, ConfigAckBytesBelongToTheirProtocolVersion) {
  ASSERT_EQ(protocol::kProtocolVersion, kGoldenVersion);
  ConfigAckPayload ack{};
  ack.config_id = 0x0102030405060708ull;
  ack.status = ConfigAckStatus::kCeilingExceeded;
  for (std::size_t i = 0; i < sizeof(ack.reason); ++i) {
    ack.reason[i] = static_cast<char>('A' + (i % 26));
  }
  std::array<std::uint8_t, sizeof(ConfigAckPayload)> bytes{};
  const std::size_t size = EncodeConfigAck(ack, bytes);
  const std::uint64_t hash = Fnv1a64(std::span{bytes}.first(size));
  EXPECT_TRUE(size == kConfigAckBytes && hash == kConfigAckHash)
      << "the ConfigAck encoding changed: bump kProtocolVersion and regenerate "
         "this constant (now "
      << size << " bytes, hash " << Hex(hash) << ")";
}

// Guards: the MotorTuningRequest and MotorTuningAck bytes of protocol
// kGoldenVersion (FrameType::kHardwareTuning / kHardwareTuningAck).
// REQ-OPS-51, REQ-SAFE-49
TEST(WireGolden, TuningBytesBelongToTheirProtocolVersion) {
  ASSERT_EQ(protocol::kProtocolVersion, kGoldenVersion);
  MotorTuningRequest req{};
  req.config_id = 0x0102030405060708ull;
  req.boot_id = 0x1112131415161718ull;
  req.sequence = 42;
  req.motor_id = 7;
  req.slot = 1;
  req.gains = {12.5,   0.25,    0.5,  0.125,
               0.0625, 0.03125, 0.75, GravityType::kArmCosine};
  req.cruise_velocity_rps = 40.0;
  req.acceleration_rps2 = 80.0;
  req.jerk_rps3 = 200.0;
  req.motion_magic_expo_kv = 0.125;
  req.motion_magic_expo_ka = 0.0625;
  std::array<std::uint8_t, kMotorTuningRequestSize> req_bytes{};
  const std::size_t req_size = Encode(req, req_bytes);
  const std::uint64_t req_hash = Fnv1a64(std::span{req_bytes}.first(req_size));
  EXPECT_TRUE(req_size == kTuningRequestBytes && req_hash == kTuningRequestHash)
      << "the MotorTuningRequest encoding changed: bump kProtocolVersion and "
         "regenerate this constant (now "
      << req_size << " bytes, hash " << Hex(req_hash) << ")";

  MotorTuningAck ack{};
  ack.config_id = req.config_id;
  ack.boot_id = req.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  ack.status = TuningAckStatus::kOk;
  ack.gains = req.gains;
  ack.cruise_velocity_rps = req.cruise_velocity_rps;
  ack.acceleration_rps2 = req.acceleration_rps2;
  ack.jerk_rps3 = req.jerk_rps3;
  ack.motion_magic_expo_kv = req.motion_magic_expo_kv;
  ack.motion_magic_expo_ka = req.motion_magic_expo_ka;
  std::array<std::uint8_t, kMotorTuningAckSize> ack_bytes{};
  const std::size_t ack_size = Encode(ack, ack_bytes);
  const std::uint64_t ack_hash = Fnv1a64(std::span{ack_bytes}.first(ack_size));
  EXPECT_TRUE(ack_size == kTuningAckBytes && ack_hash == kTuningAckHash)
      << "the MotorTuningAck encoding changed: bump kProtocolVersion and "
         "regenerate this constant (now "
      << ack_size << " bytes, hash " << Hex(ack_hash) << ")";
}

// Guards: the GatewayHealth bytes of protocol kGoldenVersion
// (FrameType::kGatewayHealth).
// REQ-OPS-51
TEST(WireGolden, GatewayHealthBytesBelongToTheirProtocolVersion) {
  ASSERT_EQ(protocol::kProtocolVersion, kGoldenVersion);
  GatewayHealth health{};
  health.boot_id = 0x1112131415161718ull;
  health.config_id = 0x0102030405060708ull;
  health.sample_time_us = 0x2122232425262728ull;
  health.loop_overrun_count = 0x31323334u;
  health.max_tick_us = 0x41424344u;
  health.watchdog_stall_count = 0x51525354u;
  health.neutral_send_failure_count = 0x61626364u;
  health.restore_attempt_count = 0x71727374u;
  health.sensor_fault_mask = 0x81828384u;
  health.encoder_fault_mask = 0x91929394u;
  health.motor_unlicensed_mask = 0xa1a2a3a4u;
  health.flags = kGatewayHealthDiagnosticZeroed;
  std::array<std::uint8_t, kGatewayHealthSize> bytes{};
  const std::size_t size = Encode(health, bytes);
  const std::uint64_t hash = Fnv1a64(std::span{bytes}.first(size));
  EXPECT_TRUE(size == kGatewayHealthBytes && hash == kGatewayHealthHash)
      << "the GatewayHealth encoding changed: bump kProtocolVersion and "
         "regenerate this constant (now "
      << size << " bytes, hash " << Hex(hash) << ")";
  GatewayHealth decoded{};
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_EQ(decoded, health);
}

}  // namespace
}  // namespace talos::hardware
