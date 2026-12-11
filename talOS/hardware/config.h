#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "fixed_containers.h"

namespace talos::hardware {

inline constexpr std::size_t kMaxMotors = 20;
inline constexpr std::size_t kMaxSensors = 12;
inline constexpr std::size_t kMaxDigitalInputs = 8;
inline constexpr std::size_t kMaxDigitalOutputs = 4;
inline constexpr std::size_t kMaxAnalogInputs = 4;
inline constexpr std::size_t kMaxEncoders = 4;
inline constexpr std::size_t kMaxPwmOutputs = 4;
inline constexpr std::size_t kMaxLeds = 2;
inline constexpr std::size_t kMaxConfigNameLength = 63;
// The longest Config::command_timeout_us config load accepts (Validate).
inline constexpr uint32_t kMaxCommandTimeoutUs = 500'000;

using ConfigString = FixedString<kMaxConfigNameLength>;

enum class ControllerKind : uint8_t { kTalonFX = 0, kTalonFXS = 1 };
enum class MotorArrangement : uint8_t {
  kNone = 0,
  kMinionJst = 1,
  kBrushedDc = 2,
  kNeoJst = 3,
  kNeo550Jst = 4,
  kVortexJst = 5,
};
enum class SensorKind : uint8_t {
  kCANcoder = 1,
  kPigeon2 = 2,
  kCANrange = 3,
};
enum class Feedback : uint8_t {
  kRotor = 0,
  kRemoteCANcoder = 1,
  kFusedCANcoder = 2,
  kSyncCANcoder = 3,
};
inline constexpr bool UsesCANcoder(Feedback feedback) noexcept {
  return feedback == Feedback::kRemoteCANcoder ||
         feedback == Feedback::kFusedCANcoder ||
         feedback == Feedback::kSyncCANcoder;
}
inline constexpr bool FeedbackNeedsPro(Feedback feedback) noexcept {
  return feedback == Feedback::kFusedCANcoder ||
         feedback == Feedback::kSyncCANcoder;
}
enum class GravityType : uint8_t { kElevatorStatic = 0, kArmCosine = 1 };
enum class LedStripType : uint8_t {
  kGrb = 0,
  kRgb = 1,
  kBrg = 2,
  kGrbw = 3,
  kRgbw = 4,
  kBrgw = 5,
};
// Hardware limit switch wired to the Talon's forward or reverse limit input.
// kNormallyOpen (enabled) matches Phoenix's default.
enum class LimitSwitch : uint8_t {
  kNormallyOpen = 0,
  kNormallyClosed = 1,
  kDisabled = 2
};

struct Gains {
  double p{}, i{}, d{}, s{}, v{}, a{}, g{};
  GravityType gravity_type{GravityType::kElevatorStatic};
  bool operator==(const Gains&) const = default;
};

// A motor setting only the main processor reads. It is not on the config
// wire, so it compares equal whatever its value: Decode(Encode(c)) == c still
// holds, and the gateway's same-config shortcut (Reconfigure) is unaffected.
struct LocalMotorSetting {
  bool value{false};
  bool operator==(const LocalMotorSetting&) const { return true; }
};

// The motor a Talon drives (physics simulator winding model only).
enum class MotorType : uint8_t {
  kKrakenX60 = 0,
  kKrakenX44,
  kFalcon500,
  kMinion,
  kNeo,
  kNeo550,
  kVortex,
};

// A motor type the RoboRIO never reads: like LocalMotorSetting, not on the
// config wire and equal whatever its value.
struct LocalMotorType {
  MotorType value{MotorType::kKrakenX60};
  bool operator==(const LocalMotorType&) const { return true; }
};

inline constexpr double kDefaultMotionMagicExpoKv = 0.12;
inline constexpr double kDefaultMotionMagicExpoKa = 0.1;

struct MotorConfig {
  uint16_t id{};  // Logical ID, independent of CAN address and array index.
  ConfigString name;
  int can_id{};
  ConfigString bus{"rio"};
  bool inverted{false};
  bool brake{true};
  double supply_limit_a{40};
  double stator_limit_a{80};
  double max_voltage{12};
  Feedback feedback{Feedback::kRotor};
  uint16_t feedback_sensor_id{};
  double rotor_to_sensor_ratio{1};
  double sensor_to_mechanism_ratio{1};
  bool continuous_wrap{false};
  bool soft_limits{false};
  double reverse_limit_rot{-1}, forward_limit_rot{1};
  LimitSwitch forward_limit_switch{LimitSwitch::kNormallyOpen};
  LimitSwitch reverse_limit_switch{LimitSwitch::kNormallyOpen};
  double max_velocity_rps{100};
  double cruise_velocity_rps{20}, acceleration_rps2{40}, jerk_rps3{0};
  // Motion Magic Expo profile constants (Phoenix 6 defaults: 0.12 V/rps,
  // 0.1 V/rps^2). On the config wire and in ConfigurationId.
  double motion_magic_expo_kv{kDefaultMotionMagicExpoKv};
  double motion_magic_expo_ka{kDefaultMotionMagicExpoKa};
  std::array<Gains, 3> slots{};
  uint16_t master_id{0};  // Zero denotes an independent motor.
  bool oppose_master{false};
  ControllerKind controller{ControllerKind::kTalonFX};
  // External motor wiring for TalonFXS; kNone on TalonFX.
  MotorArrangement motor_arrangement{MotorArrangement::kNone};
  // FOC commutation (Phoenix Pro, TalonFX only; refused on followers/TalonFXS).
  bool foc{false};
  // Max stator current for TorqueCurrentFOC modes (A); 0 refuses torque modes.
  // Requires TalonFX + foc, <= stator_limit_a, single motor only.
  double max_torque_current_a{0};
  // Main-processor only: "absolute" (true, CANcoder feedback only) vs "rezero".
  LocalMotorSetting absolute_position_frame{};
  // Main-processor only: physics simulator winding model.
  LocalMotorType motor_type{};
  bool operator==(const MotorConfig&) const = default;
};

struct SensorConfig {
  uint16_t id{};
  ConfigString name;
  SensorKind kind{SensorKind::kCANcoder};
  int can_id{};
  ConfigString bus{"rio"};
  bool inverted{false};
  // CANcoder magnet offset, or Pigeon2 mount yaw added before inversion.
  double offset_rot{0};  // rotations, [-0.5, 0.5)
  // Pigeon2 mount pitch and roll offsets, rotations in [-0.5, 0.5).
  double mount_pitch_rot{0};
  double mount_roll_rot{0};
  // CANrange proximity and FoV parameters (Phoenix 6 defaults).
  double proximity_threshold_m{0.4};
  double proximity_hysteresis_m{0.01};
  double min_signal_strength{2500.0};
  double fov_center_x_deg{0.0};
  double fov_center_y_deg{0.0};
  double fov_range_x_deg{27.0};
  double fov_range_y_deg{27.0};
  bool operator==(const SensorConfig&) const = default;
};

// A simulated home switch on a digital input: the physics simulator reads it
// closed while `motor`'s reported position (mechanism rotations, hardware
// frame) is at or below `closed_at_rot` (at or above when `closed_above`),
// and reads `closed_reads` while closed. Like LocalMotorType, not on the
// config wire and equal whatever its value.
struct LocalHomeSwitch {
  std::string motor;  // Empty: no simulated switch.
  double closed_at_rot{};
  bool closed_above{false};
  bool closed_reads{false};
  bool operator==(const LocalHomeSwitch&) const { return true; }
};

// A digital input bound to a sensor of the MuJoCo model
// (`[simulation.mujoco]`): it reads `closed_reads` while that sensor detects.
// Like LocalHomeSwitch, not on the config wire and equal whatever its value.
struct LocalWorldSensor {
  std::string sensor;  // Empty: not bound to the model.
  bool closed_reads{false};
  bool operator==(const LocalWorldSensor&) const { return true; }
};

struct DigitalInputConfig {
  uint16_t id{};
  ConfigString name;
  int dio{};
  // [digital_inputs.*] sim_motor, sim_closed_at_rot, sim_closed_above and
  // sim_closed_reads. Not sent to the controller and not part of
  // ConfigurationId; sim_gateway --physics hands them to the physics backend
  // from its own parse of the robot config
  // (sim::PhysicsSimBackend::SetHomeSwitches).
  LocalHomeSwitch sim_home_switch{};
  // [digital_inputs.*] sim_sensor and, with it, sim_closed_reads; exclusive
  // with sim_motor. Off the wire and out of ConfigurationId like
  // sim_home_switch; a simulator reads it from its own parse of the robot
  // config.
  LocalWorldSensor sim_sensor{};
  bool operator==(const DigitalInputConfig&) const = default;
};

struct DigitalOutputConfig {
  uint16_t id{};
  ConfigString name;
  int dio{};
  bool operator==(const DigitalOutputConfig&) const = default;
};

struct AnalogInputConfig {
  uint16_t id{};
  ConfigString name;
  int channel{};
  bool operator==(const AnalogInputConfig&) const = default;
};

enum class EncoderKind : uint8_t { kQuadrature = 1, kDutyCycle = 2 };

struct EncoderConfig {
  uint16_t id{};
  ConfigString name;
  EncoderKind kind{EncoderKind::kQuadrature};
  int dio_a{};
  int dio_b{-1};
  double counts_per_rev{2048};
  double offset_rot{0};
  bool operator==(const EncoderConfig&) const = default;
};

struct PwmConfig {
  uint16_t id{};
  ConfigString name;
  int channel{};
  bool operator==(const PwmConfig&) const = default;
};

struct LedConfig {
  uint16_t id{};
  ConfigString name;
  int can_id{};
  ConfigString bus{"rio"};
  LedStripType strip_type{LedStripType::kGrb};
  double brightness{1.0};  // [0.0, 1.0]
  uint16_t led_count{0};   // external strip LEDs beyond the 8 onboard LEDs
  bool operator==(const LedConfig&) const = default;
};

// The RoboRIO's channels (WPILib 2026 athena HAL, PortsInternal.h), which
// Validate holds every configuration to: digital channels 0-30 (0-9 the DIO
// header, 10-25 the MXP, 26-30 the SPI header), PWM channels 0-19 (0-9 the
// PWM header, 10-19 the MXP) and analog inputs 0-7 (0-3 onboard, 4-7 the
// MXP). A digital input or output, either channel of a quadrature encoder and
// a duty-cycle encoder each claim their DIO pin; analog inputs share nothing.
inline constexpr int kMaxDioChannel = 30;
// The DIO channel whose MXP pin PWM channel `pwm` drives, or -1 for a PWM
// header channel (0-9). The HAL allocates PWM and DIO from one table
// (remapMXPPWMChannel), so a PWM output and a DIO device on one pin cannot
// both open.
constexpr int MxpPwmSharedDio(int pwm) noexcept {
  return pwm < 10 ? -1 : pwm < 14 ? pwm : pwm + 4;
}
static_assert(MxpPwmSharedDio(0) == -1 && MxpPwmSharedDio(9) == -1);
static_assert(MxpPwmSharedDio(10) == 10 && MxpPwmSharedDio(11) == 11 &&
              MxpPwmSharedDio(12) == 12 && MxpPwmSharedDio(13) == 13 &&
              MxpPwmSharedDio(14) == 18 && MxpPwmSharedDio(15) == 19 &&
              MxpPwmSharedDio(16) == 20 && MxpPwmSharedDio(17) == 21 &&
              MxpPwmSharedDio(18) == 22 && MxpPwmSharedDio(19) == 23);

struct Devices {
  std::string subsystem;
  std::vector<uint16_t> motors;
  std::vector<uint16_t> sensors;
  std::vector<uint16_t> digital_inputs;
  std::vector<uint16_t> digital_outputs;
  std::vector<uint16_t> analog_inputs;
  std::vector<uint16_t> encoders;
  std::vector<uint16_t> pwm_outputs;
  std::vector<uint16_t> leds;
  // Whether this subsystem drives an output (motor, digital output, PWM output,
  // or CANdle LED): the bridge merges and times out its requests, config bounds
  // its period_us, and the launcher treats it as an actuator owner.
  bool owns_actuators() const {
    return !motors.empty() || !digital_outputs.empty() ||
           !pwm_outputs.empty() || !leds.empty();
  }
  bool operator==(const Devices&) const = default;
};

struct Config {
  // Capacity exceeds kMaxMotors so callers that inspect unvalidated configs
  // (e.g. CAN bus load estimation tests) can hold > kMaxMotors entries before
  // Validate() / DeserializeConfig() enforces the kMaxMotors wire limit.
  FixedVector<MotorConfig, kMaxMotors * 2> motors;
  FixedVector<SensorConfig, kMaxSensors> sensors;
  FixedVector<DigitalInputConfig, kMaxDigitalInputs> digital_inputs;
  FixedVector<DigitalOutputConfig, kMaxDigitalOutputs> digital_outputs;
  FixedVector<AnalogInputConfig, kMaxAnalogInputs> analog_inputs;
  FixedVector<EncoderConfig, kMaxEncoders> encoders;
  FixedVector<PwmConfig, kMaxPwmOutputs> pwm_outputs;
  FixedVector<LedConfig, kMaxLeds> leds;
  uint32_t period_us{
      5000};  // 200 Hz setpoints/telemetry, PID stays on TalonFX.
  uint32_t command_timeout_us{100000};
  double status_hz{200};
  bool commissioned{false};
  bool operator==(const Config&) const = default;
};

// Throws before any device is opened. Unknown references and duplicate names,
// logical IDs, or CAN addresses on a bus are rejected, and so is a config
// naming more than kMaxCanBuses - 1 CAN buses besides "rio" or two that
// differ only by case (CanBuses), a channel outside the RoboRIO's range or a
// RoboRIO pin claimed twice (an MXP PWM channel claims MxpPwmSharedDio's
// pin), naming both devices and the pin. Allocates nothing on a valid config.
void Validate(const Config& config);
// Non-throwing, allocation-free form of Validate() for the RoboRIO loop.
bool IsValid(const Config& config) noexcept;
// The refusal of `count` devices of `kind` (plural, as "digital inputs")
// past the gateway's `cap` (kMaxMotors, ...): "invalid hardware device
// count: 9 digital inputs; the gateway carries at most 8". Validate and
// config load both refuse with it.
std::string DeviceCountReason(std::size_t count, std::string_view kind,
                              std::size_t cap);
uint64_t ConfigurationId(const Config& config);
// Non-throwing, allocation-free form of ConfigurationId(): returns 0 when
// IsValid(config) is false.
uint64_t TryConfigurationId(const Config& config) noexcept;

// The largest motor limits a gateway configures. A configuration with a
// motor past one, or with one not finite, is refused by the gateway when it
// arrives (or is restored) and by config load, which runs the same check.
inline constexpr double kCeilingMaxSupplyCurrentA = 80.0;
inline constexpr double kCeilingMaxStatorCurrentA = 160.0;
inline constexpr double kCeilingMaxVoltageV = 12.0;
inline constexpr double kCeilingMaxVelocityRps = 130.0;

struct CeilingCheckResult {
  bool ok{true};
  std::string reason;
};
// Whether every motor keeps the ceilings. A nonempty `reason` gets the first
// one that does not, naming the motor, the key, its value and the ceiling
// (truncated to fit, NUL-terminated), or "" when all do. Allocation-free,
// for the RoboRIO loop.
bool CheckCeilingsInto(const Config& config, std::span<char> reason) noexcept;
// CheckCeilingsInto with the whole reason.
CeilingCheckResult CheckCeilings(const Config& config);

// The CAN buses whose health State carries (HealthSample::can_bus) and
// /hw/status reports, one slot each.
// Slot 0 is "rio" always; then each other distinct bus a motor or sensor
// names, in byte order. config_id covers bus names, so slot i is the same
// bus on both ends; changing this order needs a protocol bump.
inline constexpr std::size_t kMaxCanBuses = 4;
struct CanBusList {
  std::array<std::string_view, kMaxCanBuses> names{};
  std::size_t count{};
};
// The names view `config`'s own strings ("rio" excepted), so they live as
// long as `config` does not change. Throws std::invalid_argument naming the
// buses when there are more than kMaxCanBuses - 1 besides "rio", or two names
// (with "rio") that differ only by ASCII case, naming a device on each.
CanBusList CanBuses(const Config& config);

// How long the bridge's request merge (merge.h) keeps a silent actuator
// owner's last request, after which its outputs are neutral:
// max(2 x period_us, command_timeout_us / 2), never more than
// command_timeout_us. Upper side: a silent owner must leave the merge before
// its last observation reaches the gateway's limit, which holds while that
// observation was younger than command_timeout_us minus this timeout when it
// was admitted. The configuration refuses an actuator owner whose period
// exceeds a quarter of the timeout, so every validated owner's timeout is
// exactly half of it; an owner whose last observation was already older stops
// every output, the cost of tolerating request gaps up to half the timeout.
// Lower side: one late or missed tick must not brake the subsystem, so never
// less than two of its periods; with the clamp, that bound only matters for
// an unvalidated config.
constexpr std::uint64_t OwnerTimeoutUs(std::uint64_t period_us,
                                       std::uint64_t command_timeout_us) {
  return std::min(std::max(2 * period_us, command_timeout_us / 2),
                  command_timeout_us);
}
}  // namespace talos::hardware
