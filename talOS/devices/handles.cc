#include "talOS/devices/handles.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeinfo>

#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/devices_internal.h"
#include "talOS/hardware/feedback.h"
#include "talOS/node/access.h"

namespace talos {
namespace {

using detail::FindSample;
using detail::HardwareAccess;
using hardware::Mode;
using Kind = detail::DeviceKind;

constexpr std::uint32_t kOnboardLedCount = 8;
constexpr float kMaxLedRateHz = 1000.0f;

constexpr bool SameLedMode(LedMode public_mode, hardware::LedMode wire_mode) {
  return static_cast<std::uint8_t>(public_mode) ==
         static_cast<std::uint8_t>(wire_mode);
}
static_assert(SameLedMode(LedMode::kOff, hardware::LedMode::kOff) &&
              SameLedMode(LedMode::kSolid, hardware::LedMode::kSolid) &&
              SameLedMode(LedMode::kStrobe, hardware::LedMode::kStrobe) &&
              SameLedMode(LedMode::kRainbow, hardware::LedMode::kRainbow) &&
              SameLedMode(LedMode::kSingleFade,
                          hardware::LedMode::kSingleFade) &&
              SameLedMode(LedMode::kLarson, hardware::LedMode::kLarson) &&
              SameLedMode(LedMode::kColorFlow, hardware::LedMode::kColorFlow));
static_assert(hardware::kLastLedMode == hardware::LedMode::kColorFlow,
              "Update talos::LedMode to match talos::hardware::LedMode");

// A motor or CAN-sensor sample as a node reads it. An invalid one, whether
// the gateway invalidated it or the link is stale (no State younger than
// command_timeout_us, which a node cannot tell apart through connected()),
// carries the gateway's zeros (hardware::MarkInvalid: rate and effort fields
// zero, temperature and fault bits as last reported) with the last valid
// position in place of its zero. Every position reads through the rezero
// offset.
template <class Impl, class Device, class Sample>
void InvalidateUnlessFresh(const Impl& impl, const Device& device,
                           Sample& sample) {
  if (!sample.valid || !impl.Fresh()) {
    hardware::MarkInvalid(sample);
    sample.position_rot = device.held_position;
  }
  sample.position_rot -= device.position_offset;
}

template <class Sample>
std::optional<Duration> SignalAge(const Sample& sample, bool velocity) {
  const auto age = velocity ? sample.velocity_age_us : sample.position_age_us;
  if (!sample.valid || age == UINT32_MAX) return std::nullopt;
  return std::chrono::microseconds{age};
}

template <class Sample>
std::optional<Time> AcquisitionTime(const HardwareLink& link,
                                    const Sample& sample, bool velocity) {
  const auto age = SignalAge(sample, velocity);
  if (!age) return std::nullopt;
  const auto time = link.sample_time();
  if (!time) return std::nullopt;
  if (time->nanos() < std::numeric_limits<std::int64_t>::min() + age->count()) {
    return std::nullopt;
  }
  return *time - *age;
}

HardwareLink* LinkOf(Node& node) {
  detail::NodeAccess::require_loop_thread(node, "device handle");
  if (detail::NodeAccess::find_extension(node, typeid(HardwareLink)) ==
      nullptr) {
    detail::RequireConstruction(node, "device handle");
  }
  return &node.extension<HardwareLink>();
}

HardwareLink& RequireLink(HardwareLink* link, const char* what) {
  if (link == nullptr) {
    throw std::logic_error(std::string{what} +
                           " handle is not bound to a Node");
  }
  return *link;
}

}  // namespace

void HardwareAccess::motor_set(HardwareLink& link, std::size_t index,
                               hardware::Mode mode, double demand,
                               double ff_volts, int slot) {
  HardwareLink::Impl::Device& device =
      link.impl_->Output(index, Kind::kMotor, "Motor command");
  if (static_cast<std::uint8_t>(mode) >
      static_cast<std::uint8_t>(hardware::kLastMode)) {
    throw std::invalid_argument(std::string{link.impl_->node.name()} +
                                ": unknown motor mode " +
                                std::to_string(static_cast<int>(mode)));
  }
  if (slot < 0 || slot > 2) {
    throw std::invalid_argument(std::string{link.impl_->node.name()} +
                                ": motor slot " + std::to_string(slot) +
                                " is not 0, 1 or 2");
  }
  if (ff_volts != 0 && !hardware::IsClosedLoopMode(mode)) {
    // Only closed-loop modes carry a feedforward; the gateway neutralizes any
    // other request with one (Gateway::Accept), which testing::SimHardware
    // would apply as sent. A raw caller (the C ABI) fails here, and this call
    // sets nothing: a motor not otherwise set in the tick is sent neutral.
    throw std::invalid_argument(std::string{link.impl_->node.name()} +
                                ": motor '" + device.name +
                                "' takes no feedforward in this mode; "
                                "ff_volts must be 0");
  }
  const auto& config = *device.motor_config;
  if (hardware::IsTorqueCurrentMode(mode) &&
      (config.controller != hardware::ControllerKind::kTalonFX || !config.foc ||
       !(config.max_torque_current_a > 0))) {
    // TorqueCurrentFOC is a TalonFX Phoenix Pro request bounded only by the
    // motor's own limit: a motor without TalonFX + foc + max_torque_current_a
    // could only be neutralized by the gateway, so a node asking for it fails
    // in its first update(), in Sim too, naming what to set.
    const char* requirement =
        config.controller != hardware::ControllerKind::kTalonFX
            ? "type = \"TalonFX\", foc = true and max_torque_current_a > 0"
        : config.foc ? "max_torque_current_a > 0"
                     : "foc = true and max_torque_current_a > 0";
    throw std::invalid_argument(std::string{link.impl_->node.name()} +
                                ": Motor::set_torque_current on motor '" +
                                device.name + "' needs [motors." + device.name +
                                "] " + requirement);
  }
  if (hardware::IsPositionMode(mode)) {
    // A position needs a frame that no reset has restarted since it was
    // taken: a rezero that still holds, or a CANcoder's absolute frame
    // ([motors.*] position_frame = "absolute"). The rotor position a TalonFX
    // powers on or resets with is no frame: neutral until the node rezeroes.
    // Other modes, velocity and open-loop torque current included, need none.
    if (!device.zeroed && !config.absolute_position_frame.value) {
      device.motor = {.id = device.id};
      link.impl_->Commanded(device);
      return;
    }
    demand += device.position_offset;
  }
  const double requested_demand = demand;
  const double requested_ff = ff_volts;
  // A non-finite demand is no demand: neutral, rather than handing the
  // gateway a NaN. A neutral request always carries zero demand, zero
  // feedforward and slot 0 so it matches Motor::stop() and the gateway's
  // neutral representation.
  if (!std::isfinite(demand) || !std::isfinite(ff_volts) ||
      mode == hardware::Mode::kNeutral) {
    mode = hardware::Mode::kNeutral;
    demand = 0;
    ff_volts = 0;
    slot = 0;
  }
  if (mode != hardware::Mode::kNeutral) {
    switch (mode) {
      case hardware::Mode::kDutyCycle:
        demand = std::clamp(demand, -1.0, 1.0);
        break;
      case hardware::Mode::kVoltage:
        demand = std::clamp(demand, -config.max_voltage, config.max_voltage);
        break;
      case hardware::Mode::kVelocity:
      case hardware::Mode::kVelocityTorqueCurrent:
        demand = std::clamp(demand, -config.max_velocity_rps,
                            config.max_velocity_rps);
        break;
      case hardware::Mode::kPosition:
      case hardware::Mode::kMotionMagic:
      case hardware::Mode::kPositionTorqueCurrent:
      case hardware::Mode::kMotionMagicTorqueCurrent:
      case hardware::Mode::kMotionMagicExpo:
      case hardware::Mode::kMotionMagicExpoTorqueCurrent:
        if (config.soft_limits) {
          demand = std::clamp(demand, config.reverse_limit_rot,
                              config.forward_limit_rot);
        }
        break;
      case hardware::Mode::kTorqueCurrent:  // 0 A drives: not neutral
        demand = std::clamp(demand, -config.max_torque_current_a,
                            config.max_torque_current_a);
        break;
      case hardware::Mode::kNeutral:
        break;
    }
    const double ff_limit = hardware::IsTorqueCurrentMode(mode)
                                ? config.max_torque_current_a
                                : config.max_voltage;
    ff_volts = std::clamp(ff_volts, -ff_limit, ff_limit);
  }
  if (demand != requested_demand || ff_volts != requested_ff) {
    ++device.clamped_count;
  }
  device.motor = {.id = device.id,
                  .mode = mode,
                  .slot = static_cast<std::uint8_t>(slot),
                  .demand = demand,
                  .feedforward_v = ff_volts};
  link.impl_->Commanded(device);
}

std::uint64_t HardwareAccess::motor_clamped_count(const HardwareLink& link,
                                                  std::size_t index) {
  return link.impl_->At(index, Kind::kMotor).clamped_count;
}

std::uint8_t HardwareAccess::motor_hardware_index(const HardwareLink& link,
                                                  std::size_t index) {
  return link.impl_->At(index, Kind::kMotor).hardware_index;
}

void HardwareAccess::motor_rezero(HardwareLink& link, std::size_t index,
                                  double position_rot) {
  detail::NodeAccess::require_loop_thread(link.impl_->node, "Motor::rezero");
  auto& device = link.impl_->At(index, Kind::kMotor);
  const auto& impl = *link.impl_;
  const auto sample = FindSample(impl.state.motors, impl.state.motor_count,
                                 device.id, device.sample_index);
  const double offset = sample.position_rot - position_rot;
  // What a rezero pairs the position with (a switch, a stop, a constant, a
  // CANcoder its caller checked) is as of the State, so the position must
  // be too (RezeroAgeBound); an unknown age, or a disconnected sample, never
  // is.
  const std::optional<Duration> age = motor_age(link, index, false);
  const bool recent = age && *age <= RezeroAgeBound(impl.config.hardware);
  if (recent && std::isfinite(sample.position_rot) &&
      std::isfinite(position_rot) && std::isfinite(offset)) {
    device.position_offset = offset;
    device.zeroed = true;
  }
}

bool HardwareAccess::motor_zeroed(const HardwareLink& link, std::size_t index) {
  return link.impl_->At(index, Kind::kMotor).zeroed;
}

void HardwareAccess::gyro_rezero(HardwareLink& link, std::size_t index,
                                 double yaw_rot) {
  detail::NodeAccess::require_loop_thread(link.impl_->node, "Gyro::rezero");
  auto& device = link.impl_->At(index, Kind::kGyro);
  const auto& impl = *link.impl_;
  const auto sample = FindSample(impl.state.sensors, impl.state.sensor_count,
                                 device.id, device.sample_index);
  const double offset = sample.position_rot - yaw_rot;
  if (impl.Fresh() && sample.valid && std::isfinite(sample.position_rot) &&
      std::isfinite(yaw_rot) && std::isfinite(offset)) {
    device.position_offset = offset;
    device.zeroed = true;
  }
}

bool HardwareAccess::gyro_zeroed(const HardwareLink& link, std::size_t index) {
  return link.impl_->At(index, Kind::kGyro).zeroed;
}

hardware::MotorSample HardwareAccess::motor_sample(const HardwareLink& link,
                                                   std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.At(index, Kind::kMotor);
  auto sample = FindSample(impl.state.motors, impl.state.motor_count, device.id,
                           device.sample_index);
  InvalidateUnlessFresh(impl, device, sample);
  return sample;
}

bool HardwareAccess::motor_hard_limit(const hardware::MotorSample& sample,
                                      bool forward) {
  const std::uint32_t flag = forward ? hardware::kMotorForwardHardLimitFlag
                                     : hardware::kMotorReverseHardLimitFlag;
  return sample.valid && (sample.fault_flags & flag) != 0;
}

bool HardwareAccess::motor_hard_limit(const HardwareLink& link,
                                      std::size_t index, bool forward) {
  return motor_hard_limit(motor_sample(link, index), forward);
}

hardware::SensorSample HardwareAccess::sensor_sample(const HardwareLink& link,
                                                     std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.SensorAt(index);
  auto sample = FindSample(impl.state.sensors, impl.state.sensor_count,
                           device.id, device.sample_index);
  InvalidateUnlessFresh(impl, device, sample);
  return sample;
}

std::optional<Time> HardwareAccess::motor_time(const HardwareLink& link,
                                               std::size_t index,
                                               bool velocity) {
  return AcquisitionTime(link, motor_sample(link, index), velocity);
}

std::optional<Time> HardwareAccess::sensor_time(const HardwareLink& link,
                                                std::size_t index,
                                                bool velocity) {
  return AcquisitionTime(link, sensor_sample(link, index), velocity);
}

std::optional<Duration> HardwareAccess::motor_age(const HardwareLink& link,
                                                  std::size_t index,
                                                  bool velocity) {
  return SignalAge(motor_sample(link, index), velocity);
}

std::optional<Duration> HardwareAccess::sensor_age(const HardwareLink& link,
                                                   std::size_t index,
                                                   bool velocity) {
  return SignalAge(sensor_sample(link, index), velocity);
}

hardware::DigitalInputSample HardwareAccess::digital_input_sample(
    const HardwareLink& link, std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.At(index, Kind::kDigitalInput);
  auto sample =
      FindSample(impl.state.digital_inputs, impl.state.digital_input_count,
                 device.id, device.sample_index);
  if (!impl.Fresh()) sample.valid = false;
  return sample;
}

hardware::AnalogInputSample HardwareAccess::analog_input_sample(
    const HardwareLink& link, std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.At(index, Kind::kAnalogInput);
  auto sample =
      FindSample(impl.state.analog_inputs, impl.state.analog_input_count,
                 device.id, device.sample_index);
  if (!impl.Fresh()) sample.valid = false;
  return sample;
}

hardware::EncoderSample HardwareAccess::encoder_sample(const HardwareLink& link,
                                                       std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.At(index, Kind::kEncoder);
  auto sample = FindSample(impl.state.encoders, impl.state.encoder_count,
                           device.id, device.sample_index);
  // As a motor's or CAN sensor's (InvalidateUnlessFresh): invalid, or on a
  // stale link, the rate reads zero and the position its last valid value.
  if (!sample.valid || !impl.Fresh()) {
    sample.valid = false;
    sample.position_rot = device.held_position;
    sample.velocity_rps = 0;
  }
  return sample;
}

void HardwareAccess::digital_output_set(HardwareLink& link, std::size_t index,
                                        bool value) {
  auto& device =
      link.impl_->Output(index, Kind::kDigitalOutput, "DigitalOutput::set");
  device.digital = value;
  link.impl_->Commanded(device);
}

void HardwareAccess::pwm_set(HardwareLink& link, std::size_t index,
                             double output) {
  auto& device = link.impl_->Output(index, Kind::kPwm, "PwmOutput::set");
  device.pwm =
      std::isfinite(output)
          ? hardware::PwmRequest{.id = device.id,
                                 .mode = hardware::PwmMode::kPulse,
                                 .output = std::clamp(output, -1.0, 1.0)}
          : hardware::PwmRequest{.id = device.id};
  link.impl_->Commanded(device);
}

void HardwareAccess::pwm_stop(HardwareLink& link, std::size_t index) {
  auto& device = link.impl_->Output(index, Kind::kPwm, "PwmOutput::stop");
  device.pwm = hardware::PwmRequest{.id = device.id};
  link.impl_->Commanded(device);
}

hardware::LedSample HardwareAccess::led_sample(const HardwareLink& link,
                                               std::size_t index) {
  const auto& impl = *link.impl_;
  const auto& device = impl.At(index, Kind::kCANdle);
  auto sample = FindSample(impl.state.leds, impl.state.led_count, device.id,
                           device.sample_index);
  if (!impl.Fresh()) sample.valid = false;
  return sample;
}

void HardwareAccess::led_set(HardwareLink& link, std::size_t index,
                             const hardware::LedRequest& request) {
  auto& device = link.impl_->Output(index, Kind::kCANdle, "CANdle command");
  if (static_cast<std::uint8_t>(request.mode) >
      static_cast<std::uint8_t>(hardware::kLastLedMode)) {
    throw std::invalid_argument(std::string{link.impl_->node.name()} +
                                ": unknown LED mode " +
                                std::to_string(static_cast<int>(request.mode)));
  }
  if (request.mode == hardware::LedMode::kOff) {
    device.led = hardware::LedRequest{.id = device.id};
    link.impl_->Commanded(device);
    return;
  }
  const std::uint32_t total_leds =
      kOnboardLedCount +
      (device.led_config != nullptr ? device.led_config->led_count : 0u);
  const bool animated = request.mode != hardware::LedMode::kSolid;
  const bool out_of_bounds =
      request.start_index >= total_leds ||
      (request.count != 0 &&
       static_cast<std::uint32_t>(request.start_index) + request.count >
           total_leds);
  const bool bad_rate =
      animated && (!std::isfinite(request.rate_hz) || request.rate_hz <= 0.0f ||
                   request.rate_hz > kMaxLedRateHz);
  if (out_of_bounds || bad_rate) {
    device.led = hardware::LedRequest{.id = device.id};
  } else {
    device.led = hardware::LedRequest{
        .id = device.id,
        .mode = request.mode,
        .r = request.r,
        .g = request.g,
        .b = request.b,
        .w = request.w,
        .start_index = request.start_index,
        .count = request.count,
        .rate_hz = animated ? request.rate_hz : 0.0f,
        .brightness = request.brightness,
    };
  }
  link.impl_->Commanded(device);
}

void HardwareAccess::led_off(HardwareLink& link, std::size_t index) {
  auto& device = link.impl_->Output(index, Kind::kCANdle, "CANdle::set_off");
  device.led = hardware::LedRequest{.id = device.id};
  link.impl_->Commanded(device);
}

// --- handles -----------------------------------------------------------------

Motor::Motor(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kMotor, name)} {}
void Motor::set_duty_cycle(double fraction) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kDutyCycle, fraction, 0, 0);
}
void Motor::set_voltage(double volts) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_, Mode::kVoltage,
                            volts, 0, 0);
}
void Motor::set_velocity(double rps, double ff_volts, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kVelocity, rps, ff_volts, slot);
}
void Motor::set_position(double rot, double ff_volts, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kPosition, rot, ff_volts, slot);
}
void Motor::set_motion_magic(double rot, double ff_volts, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kMotionMagic, rot, ff_volts, slot);
}
void Motor::set_velocity_torque_current(double rps, double ff_amps, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kVelocityTorqueCurrent, rps, ff_amps, slot);
}
void Motor::set_position_torque_current(double rot, double ff_amps, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kPositionTorqueCurrent, rot, ff_amps, slot);
}
void Motor::set_motion_magic_torque_current(double rot, double ff_amps,
                                            int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kMotionMagicTorqueCurrent, rot, ff_amps,
                            slot);
}
void Motor::set_motion_magic_expo(double rot, double ff_volts, int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kMotionMagicExpo, rot, ff_volts, slot);
}
void Motor::set_motion_magic_expo_torque_current(double rot, double ff_amps,
                                                 int slot) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kMotionMagicExpoTorqueCurrent, rot, ff_amps,
                            slot);
}
void Motor::set_torque_current(double amperes) {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_,
                            Mode::kTorqueCurrent, amperes, 0, 0);
}
void Motor::stop() {
  HardwareAccess::motor_set(RequireLink(link_, "Motor"), index_, Mode::kNeutral,
                            0, 0, 0);
}
std::uint64_t Motor::clamped_count() const {
  return HardwareAccess::motor_clamped_count(RequireLink(link_, "Motor"),
                                             index_);
}
std::uint8_t Motor::hardware_index() const {
  return HardwareAccess::motor_hardware_index(RequireLink(link_, "Motor"),
                                              index_);
}
void Motor::rezero(double position_rot) {
  HardwareAccess::motor_rezero(RequireLink(link_, "Motor"), index_,
                               position_rot);
}
bool Motor::zeroed() const {
  return HardwareAccess::motor_zeroed(RequireLink(link_, "Motor"), index_);
}
double Motor::position() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .position_rot;
}
double Motor::velocity() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .velocity_rps;
}
double Motor::voltage() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .voltage;
}
double Motor::current() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .stator_current_a;
}
double Motor::temperature_c() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .temperature_c;
}
double Motor::supply_current_a() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .supply_current_a;
}
bool Motor::connected() const {
  return HardwareAccess::motor_sample(RequireLink(link_, "Motor"), index_)
      .valid;
}
bool Motor::forward_limit() const {
  return HardwareAccess::motor_hard_limit(RequireLink(link_, "Motor"), index_,
                                          true);
}
bool Motor::reverse_limit() const {
  return HardwareAccess::motor_hard_limit(RequireLink(link_, "Motor"), index_,
                                          false);
}
std::optional<Time> Motor::position_time() const {
  return HardwareAccess::motor_time(RequireLink(link_, "Motor"), index_, false);
}
std::optional<Time> Motor::velocity_time() const {
  return HardwareAccess::motor_time(RequireLink(link_, "Motor"), index_, true);
}
std::optional<Duration> Motor::position_age() const {
  return HardwareAccess::motor_age(RequireLink(link_, "Motor"), index_, false);
}
std::optional<Duration> Motor::velocity_age() const {
  return HardwareAccess::motor_age(RequireLink(link_, "Motor"), index_, true);
}

CANcoder::CANcoder(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kCANcoder, name)} {}
double CANcoder::position() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANcoder"), index_)
      .position_rot;
}
double CANcoder::velocity() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANcoder"), index_)
      .velocity_rps;
}
bool CANcoder::connected() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANcoder"), index_)
      .valid;
}
std::optional<Time> CANcoder::position_time() const {
  return HardwareAccess::sensor_time(RequireLink(link_, "CANcoder"), index_,
                                     false);
}
std::optional<Time> CANcoder::velocity_time() const {
  return HardwareAccess::sensor_time(RequireLink(link_, "CANcoder"), index_,
                                     true);
}
std::optional<Duration> CANcoder::position_age() const {
  return HardwareAccess::sensor_age(RequireLink(link_, "CANcoder"), index_,
                                    false);
}
std::optional<Duration> CANcoder::velocity_age() const {
  return HardwareAccess::sensor_age(RequireLink(link_, "CANcoder"), index_,
                                    true);
}

Gyro::Gyro(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kGyro, name)} {}
void Gyro::rezero(double yaw_rot) {
  HardwareAccess::gyro_rezero(RequireLink(link_, "Gyro"), index_, yaw_rot);
}
bool Gyro::zeroed() const {
  return HardwareAccess::gyro_zeroed(RequireLink(link_, "Gyro"), index_);
}
double Gyro::yaw() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "Gyro"), index_)
      .position_rot;
}
double Gyro::yaw_rate() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "Gyro"), index_)
      .velocity_rps;
}
double Gyro::pitch() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "Gyro"), index_)
      .pitch_rot;
}
double Gyro::roll() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "Gyro"), index_)
      .roll_rot;
}
bool Gyro::connected() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "Gyro"), index_)
      .valid;
}
std::optional<Time> Gyro::yaw_time() const {
  return HardwareAccess::sensor_time(RequireLink(link_, "Gyro"), index_, false);
}
std::optional<Time> Gyro::yaw_rate_time() const {
  return HardwareAccess::sensor_time(RequireLink(link_, "Gyro"), index_, true);
}

DigitalInput::DigitalInput(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kDigitalInput, name)} {}
bool DigitalInput::get() const {
  return HardwareAccess::digital_input_sample(
             RequireLink(link_, "DigitalInput"), index_)
      .value;
}
bool DigitalInput::connected() const {
  return HardwareAccess::digital_input_sample(
             RequireLink(link_, "DigitalInput"), index_)
      .valid;
}

DigitalOutput::DigitalOutput(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kDigitalOutput, name)} {}
void DigitalOutput::set(bool value) {
  HardwareAccess::digital_output_set(RequireLink(link_, "DigitalOutput"),
                                     index_, value);
}

AnalogInput::AnalogInput(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kAnalogInput, name)} {}
double AnalogInput::voltage() const {
  return HardwareAccess::analog_input_sample(RequireLink(link_, "AnalogInput"),
                                             index_)
      .voltage;
}
bool AnalogInput::connected() const {
  return HardwareAccess::analog_input_sample(RequireLink(link_, "AnalogInput"),
                                             index_)
      .valid;
}

Encoder::Encoder(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kEncoder, name)} {}
double Encoder::position() const {
  return HardwareAccess::encoder_sample(RequireLink(link_, "Encoder"), index_)
      .position_rot;
}
double Encoder::velocity() const {
  return HardwareAccess::encoder_sample(RequireLink(link_, "Encoder"), index_)
      .velocity_rps;
}
bool Encoder::connected() const {
  return HardwareAccess::encoder_sample(RequireLink(link_, "Encoder"), index_)
      .valid;
}

PwmOutput::PwmOutput(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kPwm, name)} {}
void PwmOutput::set(double output) {
  HardwareAccess::pwm_set(RequireLink(link_, "PwmOutput"), index_, output);
}
void PwmOutput::stop() {
  HardwareAccess::pwm_stop(RequireLink(link_, "PwmOutput"), index_);
}

CANrange::CANrange(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kCANrange, name)} {}
bool CANrange::valid() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANrange"), index_)
      .valid;
}
double CANrange::distance_m() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANrange"), index_)
      .position_rot;
}
bool CANrange::detected() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANrange"), index_)
      .detected;
}
double CANrange::signal_strength() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANrange"), index_)
      .velocity_rps;
}
double CANrange::distance_std_dev_m() const {
  return HardwareAccess::sensor_sample(RequireLink(link_, "CANrange"), index_)
      .pitch_rot;
}

CANdle::CANdle(Node& node, std::string_view name)
    : link_{LinkOf(node)},
      index_{HardwareAccess::add_device(*link_, Kind::kCANdle, name)} {}
bool CANdle::valid() const {
  return HardwareAccess::led_sample(RequireLink(link_, "CANdle"), index_).valid;
}
void CANdle::set_off() {
  HardwareAccess::led_off(RequireLink(link_, "CANdle"), index_);
}
void CANdle::set_solid(std::uint8_t r, std::uint8_t g, std::uint8_t b,
                       std::uint8_t w, std::uint16_t start_index,
                       std::uint16_t count, std::uint8_t brightness) {
  HardwareAccess::led_set(RequireLink(link_, "CANdle"), index_,
                          hardware::LedRequest{
                              .mode = hardware::LedMode::kSolid,
                              .r = r,
                              .g = g,
                              .b = b,
                              .w = w,
                              .start_index = start_index,
                              .count = count,
                              .rate_hz = 0.0f,
                              .brightness = brightness,
                          });
}
void CANdle::set_animation(LedMode mode, std::uint8_t r, std::uint8_t g,
                           std::uint8_t b, std::uint8_t w, float rate_hz,
                           std::uint16_t start_index, std::uint16_t count,
                           std::uint8_t brightness) {
  HardwareAccess::led_set(RequireLink(link_, "CANdle"), index_,
                          hardware::LedRequest{
                              .mode = static_cast<hardware::LedMode>(mode),
                              .r = r,
                              .g = g,
                              .b = b,
                              .w = w,
                              .start_index = start_index,
                              .count = count,
                              .rate_hz = rate_hz,
                              .brightness = brightness,
                          });
}

}  // namespace talos
