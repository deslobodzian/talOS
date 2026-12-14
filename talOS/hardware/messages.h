#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "config.h"
#include "gateway_health.h"

namespace talos::hardware {
enum class Mode : uint8_t {
  kNeutral = 0,
  kDutyCycle = 1,
  kVoltage = 2,
  kVelocity = 3,
  kPosition = 4,
  kMotionMagic = 5,
  kTorqueCurrent = 6,  // open-loop stator A (TorqueCurrentFOC)
  kVelocityTorqueCurrent = 7,
  kPositionTorqueCurrent = 8,
  kMotionMagicTorqueCurrent = 9,
  kMotionMagicExpo = 10,
  kMotionMagicExpoTorqueCurrent = 11,
};
// Decode rejects a mode above it; adding one bumps protocol::kProtocolVersion.
inline constexpr Mode kLastMode = Mode::kMotionMagicExpoTorqueCurrent;

inline constexpr bool IsTorqueCurrentMode(Mode m) noexcept {
  return m == Mode::kTorqueCurrent || m == Mode::kVelocityTorqueCurrent ||
         m == Mode::kPositionTorqueCurrent ||
         m == Mode::kMotionMagicTorqueCurrent ||
         m == Mode::kMotionMagicExpoTorqueCurrent;
}
inline constexpr bool IsPositionMode(Mode m) noexcept {
  return m == Mode::kPosition || m == Mode::kMotionMagic ||
         m == Mode::kPositionTorqueCurrent ||
         m == Mode::kMotionMagicTorqueCurrent || m == Mode::kMotionMagicExpo ||
         m == Mode::kMotionMagicExpoTorqueCurrent;
}
inline constexpr bool IsVelocityMode(Mode m) noexcept {
  return m == Mode::kVelocity || m == Mode::kVelocityTorqueCurrent;
}
inline constexpr bool IsClosedLoopMode(Mode m) noexcept {
  return IsVelocityMode(m) || IsPositionMode(m);
}
inline constexpr bool IsProfiledMode(Mode m) noexcept {
  return m == Mode::kMotionMagic || m == Mode::kMotionMagicTorqueCurrent ||
         m == Mode::kMotionMagicExpo ||
         m == Mode::kMotionMagicExpoTorqueCurrent;
}
inline constexpr bool IsExpoMode(Mode m) noexcept {
  return m == Mode::kMotionMagicExpo ||
         m == Mode::kMotionMagicExpoTorqueCurrent;
}
enum StateFlags : uint32_t {
  kConfigured = 1,  // a config applied and commissioned
  kEnabled = 2,
  kCommandActive = 4,
  kHardwareFault = 8
};
struct MotorRequest {
  uint16_t id{};
  Mode mode{Mode::kNeutral};
  uint8_t slot{};
  // Duty ratio, volts, mechanism rot/s, rot, or stator amperes.
  double demand{};
  // Volts in voltage closed-loop modes; stator amperes in torque-current
  // closed-loop modes; 0 otherwise.
  double feedforward_v{};
  bool operator==(const MotorRequest&) const = default;
};
struct DigitalOutputRequest {
  uint16_t id{};
  bool value{false};
  bool operator==(const DigitalOutputRequest&) const = default;
};
// What a PWM output's request asks of it. Wire values, never renumbered:
// decode rejects a value above kLastPwmMode. kOff is the zero byte, so a
// value-initialized request sends no pulse.
enum class PwmMode : uint8_t {
  kOff = 0,    // no pulse (frc::PWM::SetDisabled): the output's neutral
  kPulse = 1,  // the pulse frc::PWM::SetSpeed(output) gives; 0 is the centre
};
inline constexpr PwmMode kLastPwmMode = PwmMode::kPulse;
struct PwmRequest {
  uint16_t id{};
  PwmMode mode{PwmMode::kOff};
  // [-1, 1] under kPulse. Under kOff, Encode sends +0.0 and Decode yields +0.0.
  double output{};
  bool operator==(const PwmRequest&) const = default;
};
// CANdle LED request mode. Wire values, never renumbered.
enum class LedMode : uint8_t {
  kOff = 0,
  kSolid = 1,
  kStrobe = 2,
  kRainbow = 3,
  kSingleFade = 4,
  kLarson = 5,
  kColorFlow = 6,
};
inline constexpr LedMode kLastLedMode = LedMode::kColorFlow;
struct LedRequest {
  uint16_t id{};
  LedMode mode{LedMode::kOff};
  uint8_t r{}, g{}, b{}, w{};
  uint16_t start_index{};  // 0..7 onboard, 8+ external strip
  uint16_t count{};        // 0 targets full strip (8 + config.led_count)
  float rate_hz{};         // > 0 for animated modes; +0.0f for kOff/kSolid
  uint8_t brightness{};    // [0..255]; 0 for kOff
  bool operator==(const LedRequest&) const = default;
};
struct Command {
  uint64_t config_id{}, boot_id{}, epoch{}, observed_time_us{};
  uint16_t count{};
  uint16_t digital_output_count{};
  uint16_t pwm_output_count{};
  uint16_t led_count{};
  std::array<MotorRequest, kMaxMotors> motors{};
  std::array<DigitalOutputRequest, kMaxDigitalOutputs> digital_outputs{};
  std::array<PwmRequest, kMaxPwmOutputs> pwm_outputs{};
  std::array<LedRequest, kMaxLeds> leds{};
  bool operator==(const Command&) const = default;
};
struct MotorSample {
  uint16_t id{};
  bool valid{};
  double position_rot{}, velocity_rps{}, voltage{}, stator_current_a{};
  uint32_t position_age_us{}, velocity_age_us{};
  uint32_t fault_flags{};
  double temperature_c{}, supply_current_a{};
  bool operator==(const MotorSample&) const = default;
};
// `fault_flags` is the Phoenix 6 TalonFX FaultField. Bits 14-17 (forward and
// reverse soft limit, forward and reverse hard limit) say a limit is asserted:
// a homed mechanism resting on its limit switch, or a motor held at a soft
// limit, is operating normally, so these bits are not a fault.
inline constexpr uint32_t kMotorLimitAssertedFlags = uint32_t{0xF} << 14;
// ForwardHardLimit and ReverseHardLimit: an enabled switch on the TalonFX's
// own forward or reverse limit input is asserted, and the TalonFX holds output
// toward it neutral (Motor::forward_limit, reverse_limit).
inline constexpr uint32_t kMotorForwardHardLimitFlag = uint32_t{1} << 16;
inline constexpr uint32_t kMotorReverseHardLimitFlag = uint32_t{1} << 17;
// Bits 8-9 (SupplyCurrLimit, StatorCurrLimit) say the TalonFX's configured
// supply or stator current limiter is holding current at its limit, as it does
// for a few milliseconds on any hard acceleration from rest: the limiter
// working as configured, not a failure.
inline constexpr uint32_t kMotorCurrentLimitFlags = uint32_t{0x3} << 8;
// The FaultField bits that report a limit or limiter acting as configured and
// so are not a motor fault: the asserted soft and hard limits and the active
// current limits. They stay in `fault_flags` for display; MotorFaulted, and so
// `/hw/status` `motor_fault_mask`, the hardware log's `faulted` and the
// RoboRIO's faulted-motor console line, ignore them. Every other bit,
// including StaticBrakeDisabled (bit 6, a protective release the
// configuration did not ask for), is a fault.
inline constexpr uint32_t kMotorNotFaultFlags =
    kMotorLimitAssertedFlags | kMotorCurrentLimitFlags;
// Whether the controller reports a fault other than a limit or limiter acting
// as configured (kMotorNotFaultFlags).
inline constexpr bool MotorFaulted(uint32_t fault_flags) {
  return (fault_flags & ~kMotorNotFaultFlags) != 0;
}
struct SensorSample {
  uint16_t id{};
  bool valid{};
  // CANcoder position (rot), Pigeon2 yaw (rot, CCW+), or CANrange distance (m).
  double position_rot{};
  // CANcoder vel (rps), Pigeon2 yaw rate (rps, CCW+), or CANrange strength.
  double velocity_rps{};
  uint32_t position_age_us{}, velocity_age_us{};
  // Pigeon2 pitch (rot), or CANrange distance std dev (m).
  double pitch_rot{};
  // Pigeon2 roll (rot); 0 for CANcoder / CANrange.
  double roll_rot{};
  // CANrange proximity detection; false for CANcoder / Pigeon2.
  bool detected{};
  bool operator==(const SensorSample&) const = default;
};
struct DigitalInputSample {
  uint16_t id{};
  bool valid{};
  bool value{};
  bool operator==(const DigitalInputSample&) const = default;
};
struct DigitalOutputSample {
  uint16_t id{};
  bool valid{};
  bool value{};
  bool operator==(const DigitalOutputSample&) const = default;
};
struct AnalogInputSample {
  uint16_t id{};
  bool valid{};
  double voltage{};
  uint32_t age_us{};
  bool operator==(const AnalogInputSample&) const = default;
};
struct EncoderSample {
  uint16_t id{};
  bool valid{};
  double position_rot{};
  double velocity_rps{};
  uint32_t age_us{};
  bool operator==(const EncoderSample&) const = default;
};
struct PwmSample {
  uint16_t id{};
  bool valid{};
  double output{};
  bool operator==(const PwmSample&) const = default;
};
struct LedSample {
  uint16_t id{};
  bool valid{};
  bool operator==(const LedSample&) const = default;
};
// How a CAN bus's last status read stands (CanBusSample::read_state). Wire
// values, never renumbered: decode rejects a value above kSimulated.
enum class CanBusReadState : uint8_t {
  kNone,       // not reported in this State (another bus's turn, or unread)
  kOk,         // the last read succeeded and is current
  kPending,    // not read yet, within the stale bound of the first tick
  kFailed,     // the last read failed
  kStale,      // no read within the stale bound
  kSimulated,  // a simulated gateway: no bus to read, every figure 0
};
inline constexpr CanBusReadState kLastCanBusReadState =
    CanBusReadState::kSimulated;
// One CAN bus's health, as the gateway last read it. In any state but kOk the
// figures are the last good read's (0 before one).
struct CanBusSample {
  CanBusReadState read_state{};
  float utilization_frac{};
  uint32_t bus_off_count{}, transmit_buffer_full_count{};
  uint8_t receive_error_count{}, transmit_error_count{};  // saturate at 255
  uint32_t read_failure_count{};  // since this configuration was applied
  bool operator==(const CanBusSample&) const = default;
};
// Power, and one CAN bus's health per State: can_bus is slot can_bus_index
// of the can_bus_count slots CanBuses(config) lists, in turn (the gateway
// takes index = sequence % count), so a reader assembles the table from
// consecutive States (bridge::CanBusTable).
struct HealthSample {
  bool valid{};
  double battery_v{};
  bool brownout{};
  uint8_t can_bus_count{}, can_bus_index{};
  CanBusSample can_bus{};
  bool operator==(const HealthSample&) const = default;
};
struct GatewayCounters {
  uint32_t rejected_command_count{};
  uint32_t neutralized_motor_count{};
  uint32_t apply_failure_count{};
  uint32_t device_reset_count{};
  bool operator==(const GatewayCounters&) const = default;
};
// The program running the gateway. Wire values, never renumbered. Decode
// rejects a value above kLastGatewayProgram, so adding one is an incompatible
// State change: bump protocol::kProtocolVersion with it.
enum class GatewayProgram : uint8_t {
  kUnknown = 0,            // a gateway that does not say (tests, SimHardware)
  kRoboRio = 1,            // the RoboRIO program on a RoboRIO
  kRoboRioSimulation = 2,  // the RoboRIO program under WPILib simulation
  kSimGateway = 3,         // //talOS/simulation:sim_gateway
};
inline constexpr GatewayProgram kLastGatewayProgram =
    GatewayProgram::kSimGateway;
// Its name in logs and records: unknown, roborio, roborio_simulation,
// sim_gateway.
inline constexpr const char* GatewayProgramName(GatewayProgram program) {
  switch (program) {
    case GatewayProgram::kUnknown:
      break;
    case GatewayProgram::kRoboRio:
      return "roborio";
    case GatewayProgram::kRoboRioSimulation:
      return "roborio_simulation";
    case GatewayProgram::kSimGateway:
      return "sim_gateway";
  }
  return "unknown";
}
// Which build of which program sends the State, so a session record shows
// the build that drove the hardware (Gateway::SetBuild).
struct GatewayBuild {
  // The first 16 hex digits of the git commit the program was built from,
  // read as one hex number (print it with %016llx); 0 when unknown: built
  // outside a git checkout, or a program that does not embed its revision
  // (sim_gateway, whose checkout is the main processor's).
  uint64_t revision{};
  GatewayProgram program{GatewayProgram::kUnknown};
  // Built with uncommitted changes, untracked files included.
  bool dirty{};
  bool operator==(const GatewayBuild&) const = default;
};
struct State {
  uint64_t config_id{}, boot_id{}, epoch{}, sample_time_us{},
      last_command_sequence{};
  uint64_t clock_probe_time_us{};
  // Gateway::Tick count within this boot, incremented at the top of every
  // tick, so a consumer can tell consecutive States from a gap (a lost
  // datagram, a tick with no socket, a reconfigure's extra tick).
  uint64_t sequence{};
  GatewayBuild build{};
  uint32_t flags{};
  uint16_t motor_count{}, sensor_count{};
  uint16_t digital_input_count{}, digital_output_count{};
  uint16_t analog_input_count{}, encoder_count{}, pwm_output_count{};
  uint16_t led_count{};
  std::array<MotorSample, kMaxMotors> motors{};
  std::array<SensorSample, kMaxSensors> sensors{};
  std::array<DigitalInputSample, kMaxDigitalInputs> digital_inputs{};
  std::array<DigitalOutputSample, kMaxDigitalOutputs> digital_outputs{};
  std::array<AnalogInputSample, kMaxAnalogInputs> analog_inputs{};
  std::array<EncoderSample, kMaxEncoders> encoders{};
  std::array<PwmSample, kMaxPwmOutputs> pwm_outputs{};
  std::array<LedSample, kMaxLeds> leds{};
  HealthSample health{};
  GatewayCounters counters{};
  bool operator==(const State&) const = default;
};

// Canonical encoded bytes, independent of native struct padding.
inline constexpr std::size_t kCommandBaseSize = 4 * 8 + 4 * 2;
inline constexpr std::size_t kMotorRequestSize = 2 + 1 + 1 + 2 * 8;
inline constexpr std::size_t kDigitalOutputRequestSize = 2 + 1;
inline constexpr std::size_t kPwmRequestSize = 2 + 1 + 8;
inline constexpr std::size_t kLedRequestSize = 2 + 1 + 4 + 2 + 2 + 4 + 1;
inline constexpr std::size_t kMaxCommandSize =
    kCommandBaseSize + kMaxMotors * kMotorRequestSize +
    kMaxDigitalOutputs * kDigitalOutputRequestSize +
    kMaxPwmOutputs * kPwmRequestSize + kMaxLeds * kLedRequestSize;

// Read state u8, utilization f32, bus-off u32, buffer-full u32, receive and
// transmit error counters u8, failed reads u32.
inline constexpr std::size_t kCanBusSampleSize = 1 + 4 + 4 + 4 + 1 + 1 + 4;
// Valid u8, battery f64, brownout u8, bus count u8, bus index u8, the bus.
inline constexpr std::size_t kHealthSampleSize =
    1 + 8 + 1 + 1 + 1 + kCanBusSampleSize;
inline constexpr std::size_t kGatewayCountersSize = std::size_t{4} * 4;
// Revision u64, program u8, dirty u8.
inline constexpr std::size_t kGatewayBuildSize = 8 + 1 + 1;
inline constexpr std::size_t kStateBaseSize =
    std::size_t{7} * 8 + kGatewayBuildSize + 4 + std::size_t{8} * 1 +
    kHealthSampleSize + kGatewayCountersSize;
// Voltage uses signed millivolts (int16); currents/temp use tenths (int16);
// position and velocity use f64; ages use 24-bit unsigned microseconds
// (0..16,777,214 us, 0xFFFFFF = UINT32_MAX unknown).
inline constexpr std::size_t kMotorSampleSize =
    2 + 1 + 8 + 8 + 2 + 3 * 2 + 2 * 3 + 4;
// id u16, flags u8 (bit0 valid, bit1 detected), pos/dist f64, vel/strength f32,
// pitch/std_dev f32, roll f32, pos_age u24, vel_age u24.
inline constexpr std::size_t kSensorSampleSize = 2 + 1 + 8 + 3 * 4 + 2 * 3;
// id u16, flags u8 (bit0 valid, bit1 value).
inline constexpr std::size_t kDigitalInputSampleSize = 2 + 1;
inline constexpr std::size_t kDigitalOutputSampleSize = 2 + 1;
inline constexpr std::size_t kAnalogInputSampleSize = 2 + 1 + 8 + 3;
inline constexpr std::size_t kEncoderSampleSize = 2 + 1 + 8 + 8 + 3;
inline constexpr std::size_t kPwmSampleSize = 2 + 1 + 4;
inline constexpr std::size_t kLedSampleSize = 2 + 1;
inline constexpr std::size_t kMaxStateSize =
    kStateBaseSize + kMaxMotors * kMotorSampleSize +
    kMaxSensors * kSensorSampleSize +
    kMaxDigitalInputs * kDigitalInputSampleSize +
    kMaxDigitalOutputs * kDigitalOutputSampleSize +
    kMaxAnalogInputs * kAnalogInputSampleSize +
    kMaxEncoders * kEncoderSampleSize + kMaxPwmOutputs * kPwmSampleSize +
    kMaxLeds * kLedSampleSize;

static_assert(kMaxCommandSize == 528, "Update tools/data_flow_sizes_test.cc");
static_assert(kStateBaseSize - kHealthSampleSize - kGatewayCountersSize == 78,
              "Update tools/data_flow_sizes_test.cc");
static_assert(kHealthSampleSize == 31, "Update tools/data_flow_sizes_test.cc");
static_assert(kMaxStateSize == 1427, "Update tools/data_flow_sizes_test.cc");

// Explicit little-endian codecs: no padding, native bool layout, or alignment
// assumptions cross the RoboRIO/companion boundary.
std::size_t Encode(const Command&, std::span<uint8_t>);
// Applies ReplaceNonFinite (gateway.h) to a copy of the State before encoding
// so no non-finite value can reach the wire. Returns 0 only for structural
// errors (out-of-range counts/enums or too-small buffer).
std::size_t Encode(const State&, std::span<uint8_t>);
// Encodes an already-sanitized State (e.g. Gateway::snapshot()) without
// copying or re-running ReplaceNonFinite; returns 0 if any float is non-finite.
std::size_t EncodeSanitized(const State&, std::span<uint8_t>);
bool Decode(std::span<const uint8_t>, Command&);
bool Decode(std::span<const uint8_t>, State&);

namespace detail {
// Codec-test-only raw State encoder: writes floating fields as given
// (non-finite doubles or floats produce bytes Decode refuses, and non-finite
// tenths fields return 0). Never call from a State producer; use
// hardware::Encode(const State&, std::span<uint8_t>) instead.
std::size_t EncodeUnsanitizedState(const State&, std::span<uint8_t>);
}  // namespace detail
}  // namespace talos::hardware
