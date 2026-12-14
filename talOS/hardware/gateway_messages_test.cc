#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "endpoint.h"
#include "gateway.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "talOS/protocol/frame.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)

// REQ-CONTRACT-02: fully capped State and Command encode at exact maxima
TEST(Messages, FullyCappedEncodingsHaveExactSizes) {
  State state;
  state.motor_count = kMaxMotors;
  state.sensor_count = kMaxSensors;
  state.digital_input_count = kMaxDigitalInputs;
  state.digital_output_count = kMaxDigitalOutputs;
  state.analog_input_count = kMaxAnalogInputs;
  state.encoder_count = kMaxEncoders;
  state.pwm_output_count = kMaxPwmOutputs;
  state.led_count = kMaxLeds;
  std::array<uint8_t, kMaxStateSize> state_bytes{};
  ASSERT_EQ(Encode(state, state_bytes), 1427u);
  State decoded_state;
  ASSERT_TRUE(Decode(state_bytes, decoded_state));
  EXPECT_EQ(decoded_state, state);
  EXPECT_EQ(Encode(state, std::span{state_bytes}.first(state_bytes.size() - 1)),
            0u);

  Command command;
  command.count = kMaxMotors;
  command.digital_output_count = kMaxDigitalOutputs;
  command.pwm_output_count = kMaxPwmOutputs;
  command.led_count = kMaxLeds;
  std::array<uint8_t, kMaxCommandSize> command_bytes{};
  ASSERT_EQ(Encode(command, command_bytes), 528u);
  Command decoded_command;
  ASSERT_TRUE(Decode(command_bytes, decoded_command));
  EXPECT_EQ(decoded_command, command);
  EXPECT_EQ(
      Encode(command, std::span{command_bytes}.first(command_bytes.size() - 1)),
      0u);
}

// The build identity sits after the seven u64 words of the State prefix. A
// program value this build does not know, or a dirty byte other than 0 or 1,
// is a malformed State, not a guess; and an unknown program never encodes.
// REQ-CONTRACT-30: unknown program or dirty byte other than 0/1 is rejected
TEST(Messages, GatewayBuildRejectsUnknownProgramsAndNonBooleanDirty) {
  State state;
  state.build = {0xfedcba9876543210ull, GatewayProgram::kSimGateway, false};
  std::array<uint8_t, kMaxStateSize> bytes{};
  const auto size = Encode(state, bytes);
  ASSERT_NE(size, 0u);
  const auto encoded = std::span{bytes}.first(size);
  EXPECT_EQ(bytes[56], 0x10);  // revision, little-endian
  EXPECT_EQ(bytes[63], 0xfe);
  EXPECT_EQ(bytes[64], static_cast<uint8_t>(GatewayProgram::kSimGateway));
  State decoded;
  bytes[64] = static_cast<uint8_t>(static_cast<int>(kLastGatewayProgram) + 1);
  EXPECT_FALSE(Decode(encoded, decoded));
  bytes[64] = static_cast<uint8_t>(GatewayProgram::kRoboRio);
  bytes[65] = 2;
  EXPECT_FALSE(Decode(encoded, decoded));

  state.build.program = static_cast<GatewayProgram>(
      static_cast<uint8_t>(kLastGatewayProgram) + 1);
  EXPECT_EQ(Encode(state, bytes), 0u);
}

// Each State carries one CAN bus's health. Every field crosses the wire
// exactly; a bus count above kMaxCanBuses, an index the count has no slot
// for, a read state this build does not know or a utilization that is no
// number is a malformed State, and none of them encodes.
// REQ-OPS-20, REQ-CONTRACT-30
TEST(Messages, CanBusSlotRoundTripsAndRejectsWhatItCannotPlace) {
  State state;
  state.health = {.valid = true,
                  .battery_v = 12.5,
                  .can_bus_count = 3,
                  .can_bus_index = 2,
                  .can_bus = {CanBusReadState::kFailed, 0.375F, 70000, 9, 255,
                              128, 0x01020304}};
  std::array<uint8_t, kMaxStateSize> bytes{};
  const auto size = Encode(state, bytes);
  ASSERT_NE(size, 0u);
  State decoded;
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_EQ(decoded.health, state.health);

  // A State with no device: the health sample follows the 78-byte prefix.
  constexpr std::size_t kCount = 78 + 10;
  constexpr std::size_t kIndex = kCount + 1;
  constexpr std::size_t kReadState = kCount + 2;
  constexpr std::size_t kUtilization = kCount + 3;
  struct Corruption {
    const char* what;
    std::size_t offset;
    std::vector<uint8_t> value;
  };
  const Corruption corruptions[] = {
      {"count above kMaxCanBuses", kCount, {5}},
      {"index at the count", kIndex, {3}},
      {"index past a zero count's one slot", kCount, {0}},
      {"read state above kSimulated", kReadState, {6}},
      {"NaN utilization", kUtilization, {0x00, 0x00, 0xc0, 0x7f}},
      {"infinite utilization", kUtilization, {0x00, 0x00, 0x80, 0x7f}},
  };
  for (const auto& corruption : corruptions) {
    SCOPED_TRACE(corruption.what);
    auto copy = bytes;
    std::copy(corruption.value.begin(), corruption.value.end(),
              copy.begin() + static_cast<std::ptrdiff_t>(corruption.offset));
    EXPECT_FALSE(Decode(std::span{copy}.first(size), decoded));
  }

  // No bus at all (a State before any configuration): count 0, index 0.
  EXPECT_TRUE(Decode(std::span{bytes}.first(Encode(State{}, bytes)), decoded));

  for (const HealthSample& unplaceable :
       {HealthSample{.can_bus_count = 5},
        HealthSample{.can_bus_count = 3, .can_bus_index = 3},
        HealthSample{.can_bus_index = 1},
        HealthSample{
            .can_bus_count = 1,
            .can_bus = {.read_state = static_cast<CanBusReadState>(6)}}}) {
    state.health = unplaceable;
    EXPECT_EQ(Encode(state, bytes), 0u)
        << "count " << int{unplaceable.can_bus_count} << " index "
        << int{unplaceable.can_bus_index};
  }
}

TEST(Messages, MotorDiagnosticsUseSaturatingSignedTenths) {
  State state;
  state.motor_count = 1;
  auto& motor = state.motors[0];
  motor.valid = true;
  motor.temperature_c = 42.34;
  motor.supply_current_a = -12.36;
  motor.stator_current_a = 81.25;
  std::array<uint8_t, kMaxStateSize> bytes{};
  State decoded;
  auto size = Encode(state, bytes);
  ASSERT_NE(size, 0u);
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_DOUBLE_EQ(decoded.motors[0].temperature_c, 42.3);
  EXPECT_DOUBLE_EQ(decoded.motors[0].supply_current_a, -12.4);
  EXPECT_DOUBLE_EQ(decoded.motors[0].stator_current_a, 81.3);

  motor.temperature_c = -1e100;
  motor.supply_current_a = 1e100;
  motor.stator_current_a = 3276.7;
  size = Encode(state, bytes);
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_DOUBLE_EQ(decoded.motors[0].temperature_c, -3276.8);
  EXPECT_DOUBLE_EQ(decoded.motors[0].supply_current_a, 3276.7);
  EXPECT_DOUBLE_EQ(decoded.motors[0].stator_current_a, 3276.7);

  // The raw codec rejects non-finite signed-tenths fields; public Encode
  // sanitizes them through ReplaceNonFinite (tested below).
  for (double invalid : {std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    motor.temperature_c = invalid;
    EXPECT_EQ(detail::EncodeUnsanitizedState(state, bytes), 0u);
    motor.temperature_c = 25;
    motor.supply_current_a = invalid;
    EXPECT_EQ(detail::EncodeUnsanitizedState(state, bytes), 0u);
    motor.supply_current_a = 0;
    motor.stator_current_a = invalid;
    EXPECT_EQ(detail::EncodeUnsanitizedState(state, bytes), 0u);
    motor.stator_current_a = 0;
  }
}

// A Command the main processor and the RoboRIO agree on byte for byte,
// whatever either host's byte order: every integer and IEEE 754 double
// little-endian, no padding. Each device count differs from the others, so
// two counts written in each other's places fail.
// REQ-CONTRACT-03
TEST(Messages, CommandIsLittleEndianOnTheWire) {
  Command command;
  command.config_id = 0x0102030405060708ull;
  command.boot_id = 0x1112131415161718ull;
  command.epoch = 0x2122232425262728ull;
  command.observed_time_us = 0x3132333435363738ull;
  command.count = 1;
  command.motors[0] = {0x0102, Mode::kVoltage, 1, 1.0, -2.0};
  command.digital_output_count = 2;
  command.digital_outputs[0] = {0x0304, true};
  command.digital_outputs[1] = {0x0305, false};
  command.pwm_output_count = 3;
  command.pwm_outputs[0] = {0x0506, PwmMode::kPulse, 0.5};
  command.pwm_outputs[1] = {0x0507, PwmMode::kOff, 0.0};
  command.pwm_outputs[2] = {0x0508, PwmMode::kPulse, -1.0};
  const std::vector<uint8_t> expected{
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,   // config_id
      0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11,   // boot_id
      0x28, 0x27, 0x26, 0x25, 0x24, 0x23, 0x22, 0x21,   // epoch
      0x38, 0x37, 0x36, 0x35, 0x34, 0x33, 0x32, 0x31,   // observed_time_us
      1,    0,    2,    0,    3,    0,    0,    0,      // counts
      0x02, 0x01, 2,    1,                              // motor id, mode, slot
      0,    0,    0,    0,    0,    0,    0xF0, 0x3F,   // demand 1.0
      0,    0,    0,    0,    0,    0,    0,    0xC0,   // feedforward_v -2.0
      0x04, 0x03, 1,    0x05, 0x03, 0,                  // digital outputs
      0x06, 0x05, 1,                                    // pwm id, pulse
      0,    0,    0,    0,    0,    0,    0xE0, 0x3F,   // output 0.5
      0x07, 0x05, 0,                                    // pwm id, off
      0,    0,    0,    0,    0,    0,    0,    0,      // output +0.0
      0x08, 0x05, 1,                                    // pwm id, pulse
      0,    0,    0,    0,    0,    0,    0xF0, 0xBF};  // output -1.0
  std::array<uint8_t, kMaxCommandSize> bytes{};
  const auto size = Encode(command, bytes);
  ASSERT_EQ(size, expected.size());
  EXPECT_TRUE(std::equal(expected.begin(), expected.end(), bytes.begin()));
  Command decoded;
  ASSERT_TRUE(Decode(expected, decoded));
  EXPECT_EQ(decoded, command);
}

// A PWM request is off (no pulse) or a pulse, and off has one byte string:
// mode 0 and output +0.0. A pulse of 0 (the 1.5 ms centre, which centres a
// servo) and off both round-trip as sent, never one for the other. A mode
// above kLastPwmMode neither encodes nor decodes, and an off request whose
// output bytes are not all zero (-0.0 included) does not decode: a peer
// reading such bytes cannot know which of the two was meant.
// REQ-SAFE-03, REQ-CONTRACT-03
TEST(Messages, PwmRequestIsOffOrAPulseAndOffHasOneEncoding) {
  Command command;
  command.pwm_output_count = 2;
  command.pwm_outputs[0] = {0x0506, PwmMode::kOff, 0.0};
  command.pwm_outputs[1] = {0x0708, PwmMode::kPulse, 0.0};
  std::array<uint8_t, kMaxCommandSize> bytes{};
  const auto size = Encode(command, bytes);
  ASSERT_EQ(size, kCommandBaseSize + 2 * kPwmRequestSize);
  Command decoded;
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_EQ(decoded.pwm_outputs[0], command.pwm_outputs[0]);
  EXPECT_EQ(decoded.pwm_outputs[1], command.pwm_outputs[1]);

  // Byte offsets of the first request's mode and output.
  const std::size_t mode_at = kCommandBaseSize + 2;
  const std::size_t output_at = mode_at + 1;
  const struct {
    const char* label;
    std::size_t byte;
    uint8_t value;
  } rows[] = {
      {"mode 2", mode_at, 2},
      {"mode 255", mode_at, 255},
      {"off with a nonzero output", output_at + 7, 0x3F},
      {"off with output -0.0", output_at + 7, 0x80},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.label);
    if (row.byte == mode_at) {
      Command bad = command;
      bad.pwm_outputs[0].mode = static_cast<PwmMode>(row.value);
      std::array<uint8_t, kMaxCommandSize> refused{};
      EXPECT_EQ(Encode(bad, refused), 0u);
    }
    auto corrupted = bytes;
    corrupted[row.byte] = row.value;
    EXPECT_FALSE(Decode(std::span{corrupted}.first(size), decoded));
  }
}

// An off PWM request encodes as off, in off's one byte string, whatever its
// `output` field holds (-0.0, which compares equal to +0.0, a stale pulse
// value, NaN), and the rest of the Command goes with it: a Command whose
// encode failed would be skipped whole, dropping every motor demand in it.
// REQ-SAFE-03
TEST(Messages, AnOffPwmRequestEncodesAsOffWhateverItsOutput) {
  Command command;
  command.count = 1;
  command.motors[0] = {0x0102, Mode::kVoltage, 0, 3.0, 0.0};
  command.pwm_output_count = 1;
  command.pwm_outputs[0] = {0x0506, PwmMode::kOff, 0.0};
  std::array<uint8_t, kMaxCommandSize> canonical{};
  const auto size = Encode(command, canonical);
  ASSERT_EQ(size, kCommandBaseSize + kMotorRequestSize + kPwmRequestSize);
  for (const double output :
       {-0.0, 0.5, std::numeric_limits<double>::quiet_NaN()}) {
    SCOPED_TRACE(output);
    Command sent = command;
    sent.pwm_outputs[0].output = output;
    std::array<uint8_t, kMaxCommandSize> bytes{};
    ASSERT_EQ(Encode(sent, bytes), size);
    EXPECT_EQ(bytes, canonical);
    Command decoded;
    ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
    EXPECT_EQ(decoded.motors[0], command.motors[0]);
    EXPECT_EQ(decoded.pwm_outputs[0].mode, PwmMode::kOff);
    EXPECT_EQ(std::bit_cast<uint64_t>(decoded.pwm_outputs[0].output), 0u);
  }
}

// Motor mode runs to kLastMode (11) and no further.
// REQ-SAFE-43, REQ-CONTRACT-03
TEST(Messages, MotorModeRunsToTorqueCurrentAndNoFurther) {
  Command command;
  command.count = 1;
  command.motors[0] = {0x0102, kLastMode, 0, -2.5, 0.0};
  std::array<uint8_t, kMaxCommandSize> bytes{};
  const auto size = Encode(command, bytes);
  ASSERT_EQ(size, kCommandBaseSize + kMotorRequestSize);
  const std::size_t mode_at = kCommandBaseSize + 2;
  ASSERT_EQ(bytes[mode_at], static_cast<uint8_t>(kLastMode));
  Command decoded;
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_EQ(decoded, command);
  bytes[mode_at] = static_cast<uint8_t>(kLastMode) + 1;
  EXPECT_FALSE(Decode(std::span{bytes}.first(size), decoded));
}

// The State the RoboRIO sends, byte for byte: integers, doubles, the float
// CAN utilization and the signed-tenths diagnostics all little-endian. One
// device of every kind leads its section, with the rest of its count zero
// samples; each device count differs from the others, so two counts or two
// sections written in each other's places fail.
// REQ-CONTRACT-03
TEST(Messages, StateIsLittleEndianOnTheWire) {
  State state;
  state.config_id = 0x0102030405060708ull;
  state.boot_id = 0x1112131415161718ull;
  state.epoch = 0x2122232425262728ull;
  state.sample_time_us = 0x3132333435363738ull;
  state.last_command_sequence = 0x4142434445464748ull;
  state.clock_probe_time_us = 0x5152535455565758ull;
  state.sequence = 0x6162636465666768ull;
  state.build = {0x7172737475767778ull, GatewayProgram::kRoboRio, true};
  state.flags = 0x0A0B0C0D;
  state.motor_count = 5;
  state.sensor_count = 6;
  state.digital_input_count = 7;
  state.digital_output_count = 4;
  state.analog_input_count = 2;
  state.encoder_count = 1;
  state.pwm_output_count = 3;
  auto& motor = state.motors[0];
  motor.id = 0x0708;
  motor.valid = true;
  motor.position_rot = 1.0;
  motor.velocity_rps = -2.0;
  motor.voltage = 0.5;
  motor.stator_current_a = 12.3;
  motor.position_age_us = 0x010203;
  motor.velocity_age_us = 0x050607;
  motor.fault_flags = 0x090A0B0C;
  motor.temperature_c = -4.5;
  motor.supply_current_a = 0.1;
  state.sensors[0] = {0x0910, true, 0.25, -0.5, 0x111213, 0x151617};
  state.digital_inputs[0] = {0x0A0B, true, true};
  state.digital_outputs[0] = {0x0C0D, true, false};
  state.analog_inputs[0] = {0x0E0F, true, 2.5, 0x212223};
  state.encoders[0] = {0x1011, true, -2.0, 4.0, 0x252627};
  state.pwm_outputs[0] = {0x1213, true, -0.25};
  state.health.valid = true;
  state.health.battery_v = 12.5;
  state.health.can_bus_count = 2;
  state.health.can_bus_index = 1;
  state.health.can_bus = {
      CanBusReadState::kOk, 0.25f, 0x11121314, 0x21222324, 5, 6, 0x31323334};
  state.counters = {0x41424344, 0x51525354, 0x61626364, 0x71727374};
  std::vector<uint8_t> expected{
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,  // config_id
      0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11,  // boot_id
      0x28, 0x27, 0x26, 0x25, 0x24, 0x23, 0x22, 0x21,  // epoch
      0x38, 0x37, 0x36, 0x35, 0x34, 0x33, 0x32, 0x31,  // sample_time_us
      0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41,  // last_command_sequence
      0x58, 0x57, 0x56, 0x55, 0x54, 0x53, 0x52, 0x51,  // clock_probe_time_us
      0x68, 0x67, 0x66, 0x65, 0x64, 0x63, 0x62, 0x61,  // sequence
      0x78, 0x77, 0x76, 0x75, 0x74, 0x73, 0x72, 0x71,  // build.revision
      1,    1,                                         // program, dirty
      0x0D, 0x0C, 0x0B, 0x0A,                          // flags
      5,    6,    7,    4,    2,    1,    3,    0};    // 8 device counts
  const auto section = [&expected](std::initializer_list<uint8_t> first,
                                   std::size_t more) {
    expected.insert(expected.end(), first);
    expected.insert(expected.end(), more * first.size(), uint8_t{0});
  };
  section({0x08, 0x07, 1,                                   // motor id, valid
           0,    0,    0,    0,    0,    0,    0xF0, 0x3F,  // position 1.0
           0,    0,    0,    0,    0,    0,    0,    0xC0,  // velocity -2.0
           0xF4, 0x01,                                      // voltage 500 mV
           123,  0,                                         // stator 12.3 A
           0x03, 0x02, 0x01, 0x07, 0x06, 0x05,              // 24-bit ages
           0x0C, 0x0B, 0x0A, 0x09,                          // fault_flags
           0xD3, 0xFF, 1,    0},                            // -4.5 C, 0.1 A
          4);
  section({0x10, 0x09, 1,                                  // sensor id, flags
           0,    0,    0,    0,    0,    0,   0xD0, 0x3F,  // position 0.25
           0,    0,    0,    0xBF,                         // velocity -0.5f
           0,    0,    0,    0,    0,    0,   0,    0,     // pitch, roll 0f
           0x13, 0x12, 0x11, 0x17, 0x16, 0x15},            // 24-bit ages
          5);
  section({0x0B, 0x0A, 3}, 6);            // digital input id, flags (valid|val)
  section({0x0D, 0x0C, 1}, 3);            // digital output id, flags (valid)
  section({0x0F, 0x0E, 1,                 // analog id, valid
           0, 0, 0, 0, 0, 0, 0x04, 0x40,  // voltage 2.5
           0x23, 0x22, 0x21},             // 24-bit age
          1);
  section({0x11, 0x10, 1,                         // encoder id, valid
           0,    0,    0,   0, 0, 0, 0,    0xC0,  // position -2.0
           0,    0,    0,   0, 0, 0, 0x10, 0x40,  // velocity 4.0
           0x27, 0x26, 0x25},                     // 24-bit age
          0);
  section({0x13, 0x12, 1,      // PWM id, valid
           0, 0, 0x80, 0xBE},  // output -0.25f
          2);
  expected.insert(
      expected.end(),
      {1,                                               // health valid
       0,    0,    0,    0,    0,    0,    0x29, 0x40,  // battery_v 12.5
       0,    2,    1,    1,                             // brownout..read_state
       0,    0,    0x80, 0x3E,                          // utilization 0.25f
       0x14, 0x13, 0x12, 0x11, 0x24, 0x23, 0x22, 0x21,  // bus-off, buffer-full
       5,    6,    0x34, 0x33, 0x32, 0x31,              // rx, tx, failures
       0x44, 0x43, 0x42, 0x41, 0x54, 0x53, 0x52, 0x51,  // counters
       0x64, 0x63, 0x62, 0x61, 0x74, 0x73, 0x72, 0x71});
  std::array<uint8_t, kMaxStateSize> bytes{};
  const auto size = Encode(state, bytes);
  ASSERT_EQ(size, expected.size());
  EXPECT_TRUE(std::equal(expected.begin(), expected.end(), bytes.begin()));
  State decoded;
  ASSERT_TRUE(Decode(expected, decoded));
  EXPECT_EQ(decoded, state);
}

// FakeBackend's samples with `overwrite` applied after each Read: a backend
// that copied a device's raw, non-finite value into the State.
class NonFiniteBackend : public FakeBackend {
 public:
  bool Read(State& s) override {
    const bool ok = FakeBackend::Read(s);
    if (overwrite) overwrite(s);
    return ok;
  }
  std::function<void(State&)> overwrite;
};

// Whether every floating field the State's encoding carries is finite.
bool AllFinite(const State& s) {
  const auto finite = [](std::initializer_list<double> values) {
    return std::all_of(values.begin(), values.end(),
                       [](double x) { return std::isfinite(x); });
  };
  for (std::size_t i = 0; i < s.motor_count; ++i) {
    const auto& m = s.motors[i];
    if (!finite({m.position_rot, m.velocity_rps, m.voltage, m.stator_current_a,
                 m.temperature_c, m.supply_current_a})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < s.sensor_count; ++i) {
    if (!finite({s.sensors[i].position_rot, s.sensors[i].velocity_rps})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < s.analog_input_count; ++i) {
    if (!finite({s.analog_inputs[i].voltage})) return false;
  }
  for (std::size_t i = 0; i < s.encoder_count; ++i) {
    if (!finite({s.encoders[i].position_rot, s.encoders[i].velocity_rps})) {
      return false;
    }
  }
  for (std::size_t i = 0; i < s.pwm_output_count; ++i) {
    if (!finite({s.pwm_outputs[i].output})) return false;
  }
  return finite({s.health.battery_v, s.health.can_bus.utilization_frac});
}

// Decode refuses a whole State for one non-finite value, and Encode one for
// a non-finite current or temperature, so one device's NaN reaching the
// gateway would read at the bridge as total feedback loss. The gateway judges
// a non-finite reading for every backend: a motor's or CAN sensor's
// non-finite position or velocity invalidates only that sample, so only that
// motor, or the motor using that CANcoder as remote feedback, goes neutral
// while the others drive; any other non-finite reading is 0, its sample (or
// the health sample) invalid where it has a validity, and a CAN bus slot with
// one a failed read. Every motor and CAN sensor non-finite is total loss, as
// any other invalid feedback is.
// REQ-SAFE-22, REQ-CONTRACT-32, REQ-CONTRACT-43
TEST(Gateway, ANonFiniteReadingInvalidatesOnlyItsSampleAndTheStateDecodes) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  auto config = SwerveConfig(true);
  config.analog_inputs = {{22, "pressure", 2}};
  config.encoders = {{23, "wheel", EncoderKind::kQuadrature, 2, 3, 2048, 0}};
  config.pwm_outputs = {{25, "servo", 5}};
  // Three rotor-feedback drive motors on none of which another motor
  // depends, and a steer motor whose remote feedback is CANcoder 5.
  const std::size_t bad = FindMotor(config, 1);
  const std::size_t effort = FindMotor(config, 4);
  const std::size_t good = FindMotor(config, 8);
  const std::size_t steer = FindMotor(config, 6);
  ASSERT_EQ(config.motors[steer].feedback, Feedback::kRemoteCANcoder);
  std::size_t cancoder = 0;
  while (config.sensors[cancoder].id != config.motors[steer].feedback_sensor_id)
    ++cancoder;
  // kPosition and kVelocity: a motor's, a CAN sensor's and an encoder's
  // position, then their velocity. kRioReadings: the values PhoenixBackend
  // copies from the HAL unchecked (battery, analog input, PWM output) and the
  // CAN bus slot. kEffort: a motor's values with no validity on the wire.
  enum Row { kPosition, kVelocity, kRioReadings, kEffort, kEveryMotion };
  for (const Row row :
       {kPosition, kVelocity, kRioReadings, kEffort, kEveryMotion}) {
    SCOPED_TRACE(row == kPosition      ? "positions"
                 : row == kVelocity    ? "velocities"
                 : row == kRioReadings ? "battery, analog, PWM, CAN bus"
                 : row == kEffort      ? "motor voltage, currents, temperature"
                                       : "every motor and CAN sensor");
    NonFiniteBackend backend;
    backend.positions = {{config.motors[bad].id, 0.75},
                         {config.motors[effort].id, 2.5},
                         {config.motors[good].id, 1.25}};
    backend.measurement = row == kEveryMotion ? kNaN : 0.5;
    backend.overwrite = [&](State& s) {
      if (row == kPosition) {
        s.motors[bad].position_rot = kNaN;
        s.sensors[cancoder].position_rot = -kInf;
        s.encoders[0] = {23, true, kNaN, 0.5, 0};
      }
      if (row == kVelocity) {
        s.motors[bad].velocity_rps = kInf;
        s.sensors[cancoder].velocity_rps = kNaN;
        s.encoders[0] = {23, true, 0.5, kInf, 0};
      }
      if (row == kEffort) {
        s.motors[effort].voltage = kNaN;
        s.motors[effort].stator_current_a = kInf;
        s.motors[effort].supply_current_a = -kInf;
        s.motors[effort].temperature_c = kNaN;
      }
      if (row != kRioReadings) return;
      s.health.battery_v = kNaN;
      s.analog_inputs[0] = {22, true, kNaN, 0};
      s.pwm_outputs[0] = {25, true, kNaN};
      s.health.can_bus = {
          .read_state = CanBusReadState::kOk,
          .utilization_frac = std::numeric_limits<float>::quiet_NaN(),
          .bus_off_count = 3};
    };
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    const State published = g.snapshot();
    EXPECT_TRUE(AllFinite(published));
    std::array<uint8_t, kMaxStateSize> bytes{};
    const std::size_t size = Encode(published, bytes);
    State s{};
    const bool decoded = Decode(std::span{bytes}.first(size), s);
    EXPECT_GT(size, 0u);
    EXPECT_TRUE(decoded);
    if (size == 0 || !decoded) continue;
    if (row == kEveryMotion) {
      for (std::size_t i = 0; i < s.motor_count; ++i) {
        EXPECT_FALSE(s.motors[i].valid) << config.motors[i].name;
      }
      EXPECT_TRUE(s.flags & kHardwareFault);
      EXPECT_FALSE(g.Accept(Request(g), 1, 1000));
      EXPECT_EQ(backend.applied, 0);
      continue;
    }
    const bool motion = row == kPosition || row == kVelocity;
    EXPECT_EQ(s.motors[bad].valid, !motion);
    EXPECT_EQ(s.motors[bad].position_rot, motion ? 0 : 0.75);
    EXPECT_EQ(s.motors[bad].velocity_rps, motion ? 0 : 0.5);
    // An invalidated sample carries zero in every measured field.
    EXPECT_EQ(s.motors[bad].voltage, motion ? 0 : 0.5);
    EXPECT_EQ(s.motors[bad].stator_current_a, motion ? 0 : 0.5);
    EXPECT_EQ(s.motors[bad].supply_current_a, motion ? 0 : 0.5);
    EXPECT_EQ(s.sensors[cancoder].valid, !motion);
    EXPECT_EQ(s.sensors[cancoder].position_rot, motion ? 0 : 0.5);
    EXPECT_EQ(s.sensors[cancoder].velocity_rps, motion ? 0 : 0.5);
    if (motion) {  // FakeBackend leaves the encoder unread otherwise.
      EXPECT_FALSE(s.encoders[0].valid);
      EXPECT_EQ(s.encoders[0].position_rot, 0);
      EXPECT_EQ(s.encoders[0].velocity_rps, 0);
    }
    EXPECT_TRUE(s.motors[good].valid);
    EXPECT_EQ(s.motors[good].position_rot, 1.25);
    EXPECT_EQ(s.motors[good].velocity_rps, 0.5);
    EXPECT_EQ(s.motors[good].voltage, 0.5);
    // Non-finite effort and temperature leave the motion feedback valid.
    EXPECT_TRUE(s.motors[effort].valid);
    EXPECT_EQ(s.motors[effort].position_rot, 2.5);
    EXPECT_EQ(s.motors[effort].velocity_rps, 0.5);
    if (row == kEffort) {
      EXPECT_EQ(s.motors[effort].voltage, 0);
      EXPECT_EQ(s.motors[effort].stator_current_a, 0);
      EXPECT_EQ(s.motors[effort].supply_current_a, 0);
      EXPECT_EQ(s.motors[effort].temperature_c, 0);
    }
    if (row == kRioReadings) {
      EXPECT_FALSE(s.health.valid);
      EXPECT_EQ(s.health.battery_v, 0);
      EXPECT_FALSE(s.analog_inputs[0].valid);
      EXPECT_EQ(s.analog_inputs[0].voltage, 0);
      EXPECT_FALSE(s.pwm_outputs[0].valid);
      EXPECT_EQ(s.pwm_outputs[0].output, 0);
      EXPECT_EQ(s.health.can_bus.read_state, CanBusReadState::kFailed);
      EXPECT_EQ(s.health.can_bus.utilization_frac, 0);
      EXPECT_EQ(s.health.can_bus.bus_off_count, 3u);
    }
    EXPECT_FALSE(s.flags & kHardwareFault);
    auto command = Request(g);
    command.pwm_output_count = 1;
    command.pwm_outputs[0] = {.id = 25};
    ASSERT_TRUE(g.Accept(command, 1, 1000));
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      EXPECT_EQ(
          backend.last_requests[i].mode,
          motion && (i == bad || i == steer) ? Mode::kNeutral : Mode::kVelocity)
          << config.motors[i].name;
    }
  }
}

// Public Encode(const State&, ...) is the single encoding boundary for every
// State producer: it leaves finite wire bytes bit-for-bit identical to
// detail::EncodeUnsanitizedState, never mutates the caller's State, replaces
// every non-finite field per ReplaceNonFinite so Decode always succeeds where
// raw encoding would either return 0 or emit undecodable bytes, and still
// returns 0 cleanly on structural errors (including out-of-range device counts
// without OOB access).
// REQ-SAFE-22, REQ-CONTRACT-32, REQ-CONTRACT-43
TEST(Messages, EncodeStateSanitizesEveryNonFiniteFieldAndPreservesFiniteBytes) {
  State base;
  base.config_id = 0x1122334455667788ull;
  base.boot_id = 42;
  base.epoch = 3;
  base.sample_time_us = 123456;
  base.motor_count = 2;
  base.motors[0] = {1, true, 1.5, -2.5, 6.0, 12.5, 100, 200, 7, 35.5, 4.5};
  base.motors[1] = {2, true, 3.0, 4.0, 5.0, 8.0, 50, 60, 0, 28.0, 3.0};
  base.sensor_count = 2;
  base.sensors[0] = {10, true, 0.25, -0.75, 150, 250};
  base.sensors[1] = {11, true, -0.125, 1.25, 10, 20};
  base.analog_input_count = 1;
  base.analog_inputs[0] = {20, true, 3.3, 300};
  base.encoder_count = 1;
  base.encoders[0] = {30, true, 2.25, -1.5, 400};
  base.pwm_output_count = 1;
  base.pwm_outputs[0] = {40, true, 0.5};
  base.health = {.valid = true,
                 .battery_v = 12.4,
                 .brownout = true,
                 .can_bus_count = 1,
                 .can_bus_index = 0,
                 .can_bus = {CanBusReadState::kOk, 0.25F, 5, 6, 7, 8, 9}};

  std::array<uint8_t, kMaxStateSize> raw_bytes{};
  std::array<uint8_t, kMaxStateSize> sanitized_bytes{};
  const std::size_t raw_size = detail::EncodeUnsanitizedState(base, raw_bytes);
  const std::size_t sanitized_size = Encode(base, sanitized_bytes);
  ASSERT_GT(raw_size, 0u);
  EXPECT_EQ(sanitized_size, raw_size);
  EXPECT_EQ(sanitized_bytes, raw_bytes);

  const double kNonFinite[] = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };

  struct Case {
    const char* name;
    void (*inject)(State&, double);
    void (*verify)(const State&);
  };
  const Case cases[] = {
      {"motor.position_rot",
       [](State& s, double v) { s.motors[0].position_rot = v; },
       [](const State& d) {
         EXPECT_FALSE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].position_rot, 0.0);
         EXPECT_EQ(d.motors[0].velocity_rps, 0.0);
         EXPECT_EQ(d.motors[0].voltage, 0.0);
         EXPECT_EQ(d.motors[0].stator_current_a, 0.0);
         EXPECT_EQ(d.motors[0].supply_current_a, 0.0);
         EXPECT_DOUBLE_EQ(d.motors[0].temperature_c, 35.5);
         EXPECT_EQ(d.motors[0].fault_flags, 7u);
         EXPECT_TRUE(d.motors[1].valid);
         EXPECT_DOUBLE_EQ(d.motors[1].position_rot, 3.0);
       }},
      {"motor.velocity_rps",
       [](State& s, double v) { s.motors[0].velocity_rps = v; },
       [](const State& d) {
         EXPECT_FALSE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].position_rot, 0.0);
         EXPECT_EQ(d.motors[0].velocity_rps, 0.0);
         EXPECT_EQ(d.motors[0].voltage, 0.0);
         EXPECT_TRUE(d.motors[1].valid);
       }},
      {"motor.voltage", [](State& s, double v) { s.motors[0].voltage = v; },
       [](const State& d) {
         EXPECT_TRUE(d.motors[0].valid);
         EXPECT_DOUBLE_EQ(d.motors[0].position_rot, 1.5);
         EXPECT_DOUBLE_EQ(d.motors[0].velocity_rps, -2.5);
         EXPECT_EQ(d.motors[0].voltage, 0.0);
         EXPECT_DOUBLE_EQ(d.motors[0].stator_current_a, 12.5);
       }},
      {"motor.stator_current_a",
       [](State& s, double v) { s.motors[0].stator_current_a = v; },
       [](const State& d) {
         EXPECT_TRUE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].stator_current_a, 0.0);
         EXPECT_DOUBLE_EQ(d.motors[0].supply_current_a, 4.5);
       }},
      {"motor.supply_current_a",
       [](State& s, double v) { s.motors[0].supply_current_a = v; },
       [](const State& d) {
         EXPECT_TRUE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].supply_current_a, 0.0);
         EXPECT_DOUBLE_EQ(d.motors[0].stator_current_a, 12.5);
       }},
      {"motor.temperature_c",
       [](State& s, double v) { s.motors[0].temperature_c = v; },
       [](const State& d) {
         EXPECT_TRUE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].temperature_c, 0.0);
         EXPECT_DOUBLE_EQ(d.motors[0].position_rot, 1.5);
       }},
      {"motor.position_rot+temperature_c",
       [](State& s, double v) {
         s.motors[0].position_rot = v;
         s.motors[0].temperature_c = v;
       },
       [](const State& d) {
         EXPECT_FALSE(d.motors[0].valid);
         EXPECT_EQ(d.motors[0].position_rot, 0.0);
         EXPECT_EQ(d.motors[0].temperature_c, 0.0);
       }},
      {"sensor.position_rot",
       [](State& s, double v) { s.sensors[0].position_rot = v; },
       [](const State& d) {
         EXPECT_FALSE(d.sensors[0].valid);
         EXPECT_EQ(d.sensors[0].position_rot, 0.0);
         EXPECT_EQ(d.sensors[0].velocity_rps, 0.0);
         EXPECT_EQ(d.sensors[0].position_age_us, 150u);
         EXPECT_TRUE(d.sensors[1].valid);
       }},
      {"sensor.velocity_rps",
       [](State& s, double v) { s.sensors[0].velocity_rps = v; },
       [](const State& d) {
         EXPECT_FALSE(d.sensors[0].valid);
         EXPECT_EQ(d.sensors[0].position_rot, 0.0);
         EXPECT_EQ(d.sensors[0].velocity_rps, 0.0);
         EXPECT_TRUE(d.sensors[1].valid);
       }},
      {"analog_input.voltage",
       [](State& s, double v) { s.analog_inputs[0].voltage = v; },
       [](const State& d) {
         EXPECT_EQ(d.analog_inputs[0].id, 20u);
         EXPECT_FALSE(d.analog_inputs[0].valid);
         EXPECT_EQ(d.analog_inputs[0].voltage, 0.0);
         EXPECT_EQ(d.analog_inputs[0].age_us, 300u);
       }},
      {"encoder.position_rot",
       [](State& s, double v) { s.encoders[0].position_rot = v; },
       [](const State& d) {
         EXPECT_EQ(d.encoders[0].id, 30u);
         EXPECT_FALSE(d.encoders[0].valid);
         EXPECT_EQ(d.encoders[0].position_rot, 0.0);
         EXPECT_EQ(d.encoders[0].velocity_rps, 0.0);
         EXPECT_EQ(d.encoders[0].age_us, 400u);
       }},
      {"encoder.velocity_rps",
       [](State& s, double v) { s.encoders[0].velocity_rps = v; },
       [](const State& d) {
         EXPECT_EQ(d.encoders[0].id, 30u);
         EXPECT_FALSE(d.encoders[0].valid);
         EXPECT_EQ(d.encoders[0].position_rot, 0.0);
         EXPECT_EQ(d.encoders[0].velocity_rps, 0.0);
         EXPECT_EQ(d.encoders[0].age_us, 400u);
       }},
      {"pwm_output.output",
       [](State& s, double v) { s.pwm_outputs[0].output = v; },
       [](const State& d) {
         EXPECT_EQ(d.pwm_outputs[0].id, 40u);
         EXPECT_FALSE(d.pwm_outputs[0].valid);
         EXPECT_EQ(d.pwm_outputs[0].output, 0.0);
       }},
      {"health.battery_v", [](State& s, double v) { s.health.battery_v = v; },
       [](const State& d) {
         EXPECT_FALSE(d.health.valid);
         EXPECT_EQ(d.health.battery_v, 0.0);
         EXPECT_TRUE(d.health.brownout);
         EXPECT_EQ(d.health.can_bus.read_state, CanBusReadState::kOk);
       }},
      {"health.can_bus.utilization_frac (kOk)",
       [](State& s, double v) {
         s.health.can_bus.read_state = CanBusReadState::kOk;
         s.health.can_bus.utilization_frac = static_cast<float>(v);
       },
       [](const State& d) {
         EXPECT_EQ(d.health.can_bus.utilization_frac, 0.0F);
         EXPECT_EQ(d.health.can_bus.read_state, CanBusReadState::kFailed);
         EXPECT_EQ(d.health.can_bus.bus_off_count, 5u);
       }},
      {"health.can_bus.utilization_frac (kPending)",
       [](State& s, double v) {
         s.health.can_bus.read_state = CanBusReadState::kPending;
         s.health.can_bus.utilization_frac = static_cast<float>(v);
       },
       [](const State& d) {
         EXPECT_EQ(d.health.can_bus.utilization_frac, 0.0F);
         EXPECT_EQ(d.health.can_bus.read_state, CanBusReadState::kFailed);
       }},
      {"health.can_bus.utilization_frac (kStale preserved)",
       [](State& s, double v) {
         s.health.can_bus.read_state = CanBusReadState::kStale;
         s.health.can_bus.utilization_frac = static_cast<float>(v);
       },
       [](const State& d) {
         EXPECT_EQ(d.health.can_bus.utilization_frac, 0.0F);
         EXPECT_EQ(d.health.can_bus.read_state, CanBusReadState::kStale);
       }},
  };

  for (const auto& c : cases) {
    for (const double bad_value : kNonFinite) {
      SCOPED_TRACE(c.name);
      State dirty = base;
      c.inject(dirty, bad_value);

      // Raw encoding either refuses the State (tenths) or emits bytes Decode
      // rejects: skipping sanitization cannot pass silently.
      std::array<uint8_t, kMaxStateSize> raw{};
      const std::size_t raw_written =
          detail::EncodeUnsanitizedState(dirty, raw);
      State raw_decoded{};
      EXPECT_FALSE(raw_written > 0 &&
                   Decode(std::span{raw}.first(raw_written), raw_decoded));

      std::array<uint8_t, kMaxStateSize> clean{};
      const std::size_t clean_written = Encode(dirty, clean);
      ASSERT_EQ(clean_written, raw_size);
      // Caller's State still holds its injected non-finite field.
      EXPECT_FALSE(AllFinite(dirty));

      State decoded{};
      ASSERT_TRUE(Decode(std::span{clean}.first(clean_written), decoded));
      EXPECT_TRUE(AllFinite(decoded));
      c.verify(decoded);
    }
  }

  // Structural errors still return 0 cleanly without out-of-bounds access.
  using Mutator = void (*)(State&);
  const Mutator mutators[] = {
      [](State& s) { s.motor_count = kMaxMotors + 1; },
      [](State& s) { s.sensor_count = kMaxSensors + 1; },
      [](State& s) { s.digital_input_count = kMaxDigitalInputs + 1; },
      [](State& s) { s.digital_output_count = kMaxDigitalOutputs + 1; },
      [](State& s) { s.analog_input_count = kMaxAnalogInputs + 1; },
      [](State& s) { s.encoder_count = kMaxEncoders + 1; },
      [](State& s) { s.pwm_output_count = kMaxPwmOutputs + 1; },
      [](State& s) {
        s.build.program = static_cast<GatewayProgram>(
            static_cast<uint8_t>(kLastGatewayProgram) + 1);
      },
      [](State& s) { s.health.can_bus_count = kMaxCanBuses + 1; },
      [](State& s) { s.health.can_bus_index = 1; },
      [](State& s) {
        s.health.can_bus.read_state = static_cast<CanBusReadState>(
            static_cast<uint8_t>(kLastCanBusReadState) + 1);
      },
  };
  for (const Mutator mutate : mutators) {
    State bad = base;
    mutate(bad);
    EXPECT_EQ(Encode(bad, sanitized_bytes), 0u);
  }
  EXPECT_EQ(Encode(base, std::span{sanitized_bytes}.first(raw_size - 1)), 0u);
}

// Endpoint::Tick encodes through Encode (which applies ReplaceNonFinite), and
// Gateway::snapshot() also enforces ReplaceNonFinite even while unconfigured:
// non-finite HAL-like readings (battery voltage, analog input, PWM output,
// motor effort, CAN bus utilization) never cause Endpoint::Tick to fail with
// kInvalidArgument and always yield a decodable State with expected validity
// cleared and 0 substituted.
// REQ-SAFE-22, REQ-CONTRACT-32
TEST(Gateway, EndpointEncodesNonFiniteHalReadingsAsValidDecodableState) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  auto config = SwerveConfig(true);
  config.analog_inputs = {{22, "pressure", 2}};
  config.pwm_outputs = {{25, "servo", 5}};
  NonFiniteBackend backend;
  backend.measurement = 0.5;
  backend.overwrite = [&](State& s) {
    s.health.valid = true;
    s.health.battery_v = kNaN;
    s.health.can_bus = {
        .read_state = CanBusReadState::kOk,
        .utilization_frac = std::numeric_limits<float>::quiet_NaN(),
        .bus_off_count = 2};
    s.analog_inputs[0] = {22, true, kInf, 77};
    s.pwm_outputs[0] = {25, true, -kInf};
    s.motors[0].stator_current_a = kNaN;
    s.motors[0].temperature_c = kInf;
  };
  Gateway gateway{config, backend, 7};
  Endpoint endpoint{gateway};
  endpoint.SetSendEnabled(false);

  EXPECT_EQ(endpoint.Tick(1000, true), protocol::UdpStatus::kOk);
  const State snap = gateway.snapshot();
  EXPECT_TRUE(AllFinite(snap));
  std::array<uint8_t, kMaxStateSize> bytes{};
  const std::size_t size = Encode(snap, bytes);
  ASSERT_GT(size, 0u);
  State decoded{};
  ASSERT_TRUE(Decode(std::span{bytes}.first(size), decoded));
  EXPECT_FALSE(decoded.health.valid);
  EXPECT_EQ(decoded.health.battery_v, 0.0);
  EXPECT_EQ(decoded.health.can_bus.read_state, CanBusReadState::kFailed);
  EXPECT_EQ(decoded.health.can_bus.utilization_frac, 0.0F);
  EXPECT_EQ(decoded.health.can_bus.bus_off_count, 2u);
  EXPECT_FALSE(decoded.analog_inputs[0].valid);
  EXPECT_EQ(decoded.analog_inputs[0].voltage, 0.0);
  EXPECT_EQ(decoded.analog_inputs[0].age_us, 77u);
  EXPECT_FALSE(decoded.pwm_outputs[0].valid);
  EXPECT_EQ(decoded.pwm_outputs[0].output, 0.0);
  EXPECT_TRUE(decoded.motors[0].valid);
  EXPECT_EQ(decoded.motors[0].stator_current_a, 0.0);
  EXPECT_EQ(decoded.motors[0].temperature_c, 0.0);
}

// REQ-CONTRACT-02
TEST(Wire, ExplicitEncodingRoundTripsAndRejectsMalformedFrames) {
  FakeBackend backend;
  Gateway g{SwerveConfig(true), backend, 1};
  g.Tick(1000, true);
  auto c = Request(g);
  c.digital_output_count = 1;
  c.digital_outputs[0] = {4, true};
  c.pwm_output_count = 1;
  c.pwm_outputs[0] = {7, PwmMode::kPulse, 0.85};
  std::array<uint8_t, protocol::kMaxPayloadSize> bytes{};
  const auto size = Encode(c, bytes);
  Command decoded;
  ASSERT_TRUE(Decode(std::span<const uint8_t>{bytes.data(), size}, decoded));
  EXPECT_EQ(decoded, c);
  for (std::size_t i = 0; i < size; ++i) {
    EXPECT_FALSE(Decode(std::span<const uint8_t>{bytes.data(), i}, decoded));
  }
  EXPECT_FALSE(
      Decode(std::span<const uint8_t>{bytes.data(), size + 1}, decoded));
  // Every device count in Command's header (starting at byte 32) accepts cap
  // and rejects cap + 1 even when the wire buffer holds cap + 1 valid records
  // (so rejection proves the cap check itself, not truncated EOF).
  struct CountSpec {
    const char* name;
    std::size_t offset;
    std::size_t cap;
    std::size_t record_size;
  };
  const std::array<CountSpec, 4> command_counts{{
      {"motor_count", 32, kMaxMotors, kMotorRequestSize},
      {"digital_output_count", 34, kMaxDigitalOutputs,
       kDigitalOutputRequestSize},
      {"pwm_output_count", 36, kMaxPwmOutputs, kPwmRequestSize},
      {"led_count", 38, kMaxLeds, kLedRequestSize},
  }};
  for (const auto& spec : command_counts) {
    SCOPED_TRACE(spec.name);
    std::vector<uint8_t> at_cap(kCommandBaseSize + spec.cap * spec.record_size,
                                0);
    at_cap[spec.offset] = static_cast<uint8_t>(spec.cap & 0xFFu);
    at_cap[spec.offset + 1] = static_cast<uint8_t>(spec.cap >> 8);
    ASSERT_TRUE(Decode(at_cap, decoded));

    const auto over = spec.cap + 1;
    std::vector<uint8_t> over_cap(kCommandBaseSize + over * spec.record_size,
                                  0);
    over_cap[spec.offset] = static_cast<uint8_t>(over & 0xFFu);
    over_cap[spec.offset + 1] = static_cast<uint8_t>(over >> 8);
    EXPECT_FALSE(Decode(over_cap, decoded));
  }

  // Full State with every device kind
  State state = g.snapshot();
  state.motor_count = kMaxMotors;
  state.sensor_count = kMaxSensors;
  state.digital_input_count = kMaxDigitalInputs;
  state.digital_output_count = kMaxDigitalOutputs;
  state.analog_input_count = kMaxAnalogInputs;
  state.encoder_count = kMaxEncoders;
  state.pwm_output_count = kMaxPwmOutputs;
  state.led_count = kMaxLeds;
  state.health = {true, 9.2, true,
                  4,    3,   {CanBusReadState::kStale, 0.73F, 1, 2, 3, 4, 5}};
  state.counters = {1, 2, 3, 4};
  state.sequence = 0x0102030405060708;
  state.build = {0x0123456789abcdefull, GatewayProgram::kRoboRio, true};

  for (std::size_t i = 0; i < kMaxMotors; ++i) {
    const auto x = static_cast<double>(i);
    state.motors[i] = {
        static_cast<uint16_t>(i + 1),   true, 1.0 + x,    2.0 + x, 11.5, 25.0,
        123 + static_cast<uint32_t>(i), 456,  0x80000001u};
  }
  for (std::size_t i = 0; i < kMaxSensors; ++i) {
    state.sensors[i] = {static_cast<uint16_t>(50 + i),
                        true,
                        0.25 * static_cast<double>(i),
                        1.5,
                        789,
                        1011};
  }
  for (std::size_t i = 0; i < kMaxDigitalInputs; ++i) {
    state.digital_inputs[i] = {static_cast<uint16_t>(100 + i), true,
                               (i % 2) == 0};
  }
  for (std::size_t i = 0; i < kMaxDigitalOutputs; ++i) {
    state.digital_outputs[i] = {static_cast<uint16_t>(150 + i), true,
                                (i % 2) == 1};
  }
  for (std::size_t i = 0; i < kMaxAnalogInputs; ++i) {
    state.analog_inputs[i] = {static_cast<uint16_t>(200 + i), true,
                              3.3 * static_cast<double>(i), 50};
  }
  for (std::size_t i = 0; i < kMaxEncoders; ++i) {
    state.encoders[i] = {static_cast<uint16_t>(250 + i), true,
                         10.0 * static_cast<double>(i), 5.0, 60};
  }
  for (std::size_t i = 0; i < kMaxPwmOutputs; ++i) {
    state.pwm_outputs[i] = {static_cast<uint16_t>(300 + i), true, 0.75};
  }
  for (std::size_t i = 0; i < kMaxLeds; ++i) {
    state.leds[i] = {static_cast<uint16_t>(350 + i), true};
  }

  const auto state_size = Encode(state, bytes);
  constexpr std::size_t kWidestState =
      70 + 8 + 47 + kMaxMotors * 37 + kMaxSensors * 29 + kMaxDigitalInputs * 3 +
      kMaxDigitalOutputs * 3 + kMaxAnalogInputs * 14 + kMaxEncoders * 22 +
      kMaxPwmOutputs * 7 + kMaxLeds * 3;
  ASSERT_EQ(state_size, kWidestState);
  ASSERT_LE(state_size, protocol::kMaxPayloadSize);
  State copy;
  ASSERT_TRUE(Decode(std::span<const uint8_t>{bytes.data(), state_size}, copy));
  EXPECT_EQ(copy, state);

  for (std::size_t i = 0; i < state_size; ++i) {
    EXPECT_FALSE(Decode(std::span<const uint8_t>{bytes.data(), i}, copy));
  }
  EXPECT_FALSE(
      Decode(std::span<const uint8_t>{bytes.data(), state_size + 1}, copy));

  const std::array<CountSpec, 8> state_counts{{
      {"motor_count", 70, kMaxMotors, kMotorSampleSize},
      {"sensor_count", 71, kMaxSensors, kSensorSampleSize},
      {"digital_input_count", 72, kMaxDigitalInputs, kDigitalInputSampleSize},
      {"digital_output_count", 73, kMaxDigitalOutputs,
       kDigitalOutputSampleSize},
      {"analog_input_count", 74, kMaxAnalogInputs, kAnalogInputSampleSize},
      {"encoder_count", 75, kMaxEncoders, kEncoderSampleSize},
      {"pwm_output_count", 76, kMaxPwmOutputs, kPwmSampleSize},
      {"led_count", 77, kMaxLeds, kLedSampleSize},
  }};
  for (const auto& spec : state_counts) {
    SCOPED_TRACE(spec.name);
    std::vector<uint8_t> at_cap(kStateBaseSize + spec.cap * spec.record_size,
                                0);
    at_cap[spec.offset] = static_cast<uint8_t>(spec.cap);
    ASSERT_TRUE(Decode(at_cap, copy));

    const auto over = spec.cap + 1;
    std::vector<uint8_t> over_cap(kStateBaseSize + over * spec.record_size, 0);
    over_cap[spec.offset] = static_cast<uint8_t>(over);
    EXPECT_FALSE(Decode(over_cap, copy));
  }

  // ConfigAck rejects truncated and trailing-byte payloads.
  ConfigAckPayload ack{};
  ack.config_id = 0x0102030405060708ull;
  ack.status = ConfigAckStatus::kOk;
  std::array<uint8_t, sizeof(ConfigAckPayload) + 1> ack_bytes{};
  ASSERT_EQ(EncodeConfigAck(ack, ack_bytes), sizeof(ConfigAckPayload));
  ConfigAckPayload decoded_ack{};
  ASSERT_TRUE(DecodeConfigAck(
      std::span<const uint8_t>{ack_bytes.data(), sizeof(ConfigAckPayload)},
      decoded_ack));
  EXPECT_EQ(decoded_ack.config_id, ack.config_id);
  EXPECT_EQ(decoded_ack.status, ack.status);
  EXPECT_FALSE(DecodeConfigAck(
      std::span<const uint8_t>{ack_bytes.data(), sizeof(ConfigAckPayload) - 1},
      decoded_ack));
  EXPECT_FALSE(DecodeConfigAck(
      std::span<const uint8_t>{ack_bytes.data(), sizeof(ConfigAckPayload) + 1},
      decoded_ack));

  // ConfigAssembler rejects both truncated and trailing-byte chunks.
  const auto chunks = CreateConfigChunks(SwerveConfig(false), 200);
  ASSERT_FALSE(chunks.empty());
  const auto& chunk = chunks.front();
  ConfigAssembler assembler;
  std::string error;
  EXPECT_EQ(
      assembler.AddChunk(
          std::span<const uint8_t>{chunk.data(), chunk.size() - 1}, error),
      ConfigAssembler::Status::kInvalidChunk);
  std::vector<uint8_t> oversized = chunk;
  oversized.push_back(0);
  EXPECT_EQ(assembler.AddChunk(oversized, error),
            ConfigAssembler::Status::kInvalidChunk);
}

// REQ-CONTRACT-02, REQ-CONTRACT-32, REQ-SAFE-22: EncodeSanitized emits
// bit-identical bytes to Encode for every finite State without copying or
// mutating it, and fails closed (returns 0) on non-finite floats or structural
// errors.
TEST(Messages, EncodeSanitizedMatchesEncodeAndRejectsNonFinite) {
  FakeBackend backend;
  Gateway g{SwerveConfig(true), backend, 99};
  g.Tick(2000, true);
  State state = g.snapshot();
  state.clock_probe_time_us = 1500;
  state.analog_input_count = 1;
  state.analog_inputs[0] = {20, true, 3.25, 42};
  state.encoder_count = 1;
  state.encoders[0] = {30, true, -1.5, 2.25, 17};
  state.pwm_output_count = 1;
  state.pwm_outputs[0] = {40, true, -0.5};
  state.health = {true, 12.6, false,
                  1,    0,    {CanBusReadState::kOk, 0.42f, 1, 2, 3, 4, 5}};

  std::array<uint8_t, kMaxStateSize> full_bytes{};
  std::array<uint8_t, kMaxStateSize> fast_bytes{};
  const std::size_t full_size = Encode(state, full_bytes);
  const std::size_t fast_size = EncodeSanitized(state, fast_bytes);
  ASSERT_GT(full_size, 0u);
  EXPECT_EQ(fast_size, full_size);
  EXPECT_EQ(fast_bytes, full_bytes);
  EXPECT_EQ(EncodeSanitized(state, std::span{fast_bytes}.first(fast_size - 1)),
            0u);

  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  const double kFloatOverflow = 1e40;
  using Mutator = void (*)(State&, double);
  const std::array<std::pair<const char*, Mutator>, 6> cases{{
      {"motor.position_rot",
       [](State& s, double v) { s.motors[0].position_rot = v; }},
      {"motor.temperature_c",
       [](State& s, double v) { s.motors[0].temperature_c = v; }},
      {"sensor.velocity_rps",
       [](State& s, double v) { s.sensors[0].velocity_rps = v; }},
      {"pwm_outputs[0].output",
       [](State& s, double v) { s.pwm_outputs[0].output = v; }},
      {"health.battery_v", [](State& s, double v) { s.health.battery_v = v; }},
      {"health.can_bus.utilization_frac",
       [](State& s, double v) {
         s.health.can_bus.utilization_frac = static_cast<float>(v);
       }},
  }};
  for (const auto& [name, mutate] : cases) {
    for (const double bad : {kNaN, kInf, -kInf}) {
      SCOPED_TRACE(name);
      State dirty = state;
      mutate(dirty, bad);
      EXPECT_EQ(EncodeSanitized(dirty, fast_bytes), 0u);
    }
  }
  State f32_overflow = state;
  f32_overflow.sensors[0].velocity_rps = kFloatOverflow;
  EXPECT_EQ(EncodeSanitized(f32_overflow, fast_bytes), 0u);
}

// REQ-OPS-51, REQ-SAFE-07: GatewayHealth encodes deterministically in
// little-endian (kGatewayHealthSize == 60 B) and fails closed on truncated,
// oversized, too-small-buffer, or unknown-flag payloads without mutating `out`.
TEST(Messages, GatewayHealthRoundTripsAndFailsClosedOnInvalidWire) {
  GatewayHealth h{};
  h.boot_id = 0x1112131415161718ull;
  h.config_id = 0x0102030405060708ull;
  h.sample_time_us = 0x2122232425262728ull;
  h.loop_overrun_count = 3;
  h.max_tick_us = 6'400;
  h.watchdog_stall_count = 1;
  h.neutral_send_failure_count = 7;
  h.restore_attempt_count = 2;
  h.sensor_fault_mask = 0x00000005u;
  h.encoder_fault_mask = 0x00000002u;
  h.motor_unlicensed_mask = 0x00000010u;
  h.flags = kGatewayHealthDiagnosticZeroed;

  std::array<uint8_t, kGatewayHealthSize> wire{};
  ASSERT_EQ(Encode(h, wire), kGatewayHealthSize);
  // First 8 bytes are boot_id in little-endian.
  EXPECT_EQ(wire[0], 0x18u);
  EXPECT_EQ(wire[7], 0x11u);
  // Last 4 bytes are flags in little-endian.
  EXPECT_EQ(wire[56], 0x01u);
  EXPECT_EQ(wire[57], 0x00u);
  EXPECT_EQ(wire[58], 0x00u);
  EXPECT_EQ(wire[59], 0x00u);

  GatewayHealth decoded{};
  ASSERT_TRUE(Decode(wire, decoded));
  EXPECT_EQ(decoded, h);

  // Buffer too small to encode.
  EXPECT_EQ(Encode(h, std::span{wire}.first(kGatewayHealthSize - 1)), 0u);

  // Unknown flag bit rejected on both Encode and Decode.
  GatewayHealth unknown_flags = h;
  unknown_flags.flags = uint32_t{1} << 1;
  EXPECT_EQ(Encode(unknown_flags, wire), 0u);

  GatewayHealth sentinel = h;
  EXPECT_FALSE(Decode(std::span{wire}.first(kGatewayHealthSize - 1), sentinel));
  EXPECT_EQ(sentinel, h);

  std::array<uint8_t, kGatewayHealthSize + 1> oversized{};
  std::copy(wire.begin(), wire.end(), oversized.begin());
  EXPECT_FALSE(Decode(oversized, sentinel));
  EXPECT_EQ(sentinel, h);

  auto bad_flags = wire;
  bad_flags[56] |= 0x02u;
  EXPECT_FALSE(Decode(bad_flags, sentinel));
  EXPECT_EQ(sentinel, h);
}

// REQ-OPS-20, REQ-SAFE-07: Gateway::BuildGatewayHealth populates loop stats,
// backend health counters/masks, and gateway-side invalid sensor/encoder bits
// when configured, while zeroing device masks and config_id before configure.
TEST(Messages, GatewayBuildGatewayHealthFoldsBackendLoopAndDeviceMasks) {
  FakeBackend backend;
  backend.health.neutral_send_failure_count = 4;
  backend.health.sensor_fault_mask = uint32_t{1} << 3;
  backend.health.encoder_fault_mask = uint32_t{1} << 1;
  backend.health.motor_unlicensed_mask = uint32_t{1} << 2;
  backend.health.diagnostic_zeroed = true;

  const GatewayLoopHealth loop{
      .loop_overrun_count = 5,
      .max_tick_us = 7'250,
      .watchdog_stall_count = 1,
  };

  // Unconfigured gateway keeps boot/loop/neutral counters but zeroes
  // config_id and device-indexed masks.
  Gateway unconfigured{backend, 777};
  unconfigured.Tick(10'000, false);
  const GatewayHealth unconf_health =
      unconfigured.BuildGatewayHealth(10'000, loop);
  EXPECT_EQ(unconf_health.boot_id, 777u);
  EXPECT_EQ(unconf_health.config_id, 0u);
  EXPECT_EQ(unconf_health.sample_time_us, 10'000u);
  EXPECT_EQ(unconf_health.loop_overrun_count, 5u);
  EXPECT_EQ(unconf_health.max_tick_us, 7'250u);
  EXPECT_EQ(unconf_health.watchdog_stall_count, 1u);
  EXPECT_EQ(unconf_health.neutral_send_failure_count, 4u);
  EXPECT_EQ(unconf_health.sensor_fault_mask, 0u);
  EXPECT_EQ(unconf_health.encoder_fault_mask, 0u);
  EXPECT_EQ(unconf_health.motor_unlicensed_mask, 0u);
  EXPECT_EQ(unconf_health.flags, 0u);

  // Configured gateway folds invalid sensor slot 0 with backend's bit 3.
  const Config cfg = SwerveConfig(true);
  ASSERT_FALSE(cfg.sensors.empty());
  backend.invalid_sensor = cfg.sensors[0].id;
  Gateway configured{cfg, backend, 888};
  configured.Tick(20'000, false);
  const GatewayHealth conf_health = configured.BuildGatewayHealth(20'000, loop);
  EXPECT_EQ(conf_health.boot_id, 888u);
  EXPECT_EQ(conf_health.config_id, ConfigurationId(cfg));
  EXPECT_EQ(conf_health.sample_time_us, 20'000u);
  EXPECT_EQ(conf_health.loop_overrun_count, 5u);
  EXPECT_EQ(conf_health.max_tick_us, 7'250u);
  EXPECT_EQ(conf_health.watchdog_stall_count, 1u);
  EXPECT_EQ(conf_health.neutral_send_failure_count, 4u);
  EXPECT_EQ(conf_health.restore_attempt_count,
            configured.restore_attempt_count());
  EXPECT_EQ(conf_health.sensor_fault_mask,
            (uint32_t{1} << 0) | (uint32_t{1} << 3));
  EXPECT_EQ(conf_health.encoder_fault_mask, uint32_t{1} << 1);
  EXPECT_EQ(conf_health.motor_unlicensed_mask, uint32_t{1} << 2);
  EXPECT_EQ(conf_health.flags, kGatewayHealthDiagnosticZeroed);
}

}  // namespace
}  // namespace talos::hardware
