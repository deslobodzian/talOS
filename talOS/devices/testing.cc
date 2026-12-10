#include "talOS/devices/testing.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing_internal.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/packet.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/introspection/names.h"

namespace talos::testing {
namespace {

using detail::SimAccess;
using hardware::Packet;
using Kind = detail::DeviceKind;

}  // namespace

std::uint16_t SimHardware::Impl::Id(std::string_view node, Kind kind,
                                    std::string_view device) const {
  return detail::HardwareAccess::device_id(config, node, kind, device);
}

// Every device of `node` named `device`, whatever its kind, keyed by
// table; throws std::invalid_argument when there is none.
std::vector<std::pair<Kind, std::uint16_t>> SimHardware::Impl::Keys(
    std::string_view node, std::string_view device) const {
  std::vector<std::pair<Kind, std::uint16_t>> keys;
  for (const Kind kind :
       {Kind::kMotor, Kind::kCANcoder, Kind::kGyro, Kind::kDigitalInput,
        Kind::kDigitalOutput, Kind::kAnalogInput, Kind::kEncoder, Kind::kPwm,
        Kind::kCANrange, Kind::kCANdle}) {
    try {
      keys.emplace_back(TableOf(kind), Id(node, kind, device));
    } catch (const std::invalid_argument&) {
      continue;  // not a device of this kind
    }
  }
  if (keys.empty()) {
    throw std::invalid_argument(std::string{node} + ": no device named '" +
                                std::string{device} + "' in subsystem '" +
                                std::string{node} + "'");
  }
  return keys;
}

// A script of a remote CANcoder or of the motor that turns it: the next
// ideal tick anchors the pair where it then is.
void SimHardware::Impl::Reanchor(Kind kind, std::uint16_t id) {
  for (auto& link : remote_cancoders) {
    if (kind == Kind::kMotor ? link.turning_id == id : link.sensor_id == id) {
      link.anchor_pending = true;
    }
  }
}

SimHardware::SimHardware(Sim& sim) : impl_{std::make_shared<Impl>(sim)} {
  Impl& impl = *impl_;
  impl.config = config::ParseRobotConfig(SimAccess::config_path(sim));
  impl.config.hardware.commissioned = true;
  impl.config_id = hardware::ConfigurationId(impl.config.hardware);
  impl.can_bus_count =
      static_cast<std::uint8_t>(hardware::CanBuses(impl.config.hardware).count);
  impl.can_buses = hardware::CanBusTable{impl.config_id};
  impl.period = std::chrono::microseconds{impl.config.hardware.period_us};
  // Every CAN sensor and motor where SimBackend starts it
  // (hardware::SimSensorStartRot, SimMotorStartRot), a CANcoder's reading
  // wrapped as set_cancoder() wraps it.
  for (const auto& sensor : impl.config.hardware.sensors) {
    const double start = hardware::SimSensorStartRot(sensor);
    auto& axis = impl.sensors[sensor.id];
    axis.position = sensor.kind == hardware::SensorKind::kCANcoder
                        ? hardware::CANcoderAbsoluteRot(start)
                        : start;
    if (sensor.kind == hardware::SensorKind::kPigeon2) {
      axis.pitch_rot = sensor.mount_pitch_rot;
      axis.roll_rot = sensor.mount_roll_rot;
    }
  }
  for (const auto& led : impl.config.hardware.leds) {
    impl.led_requests[led.id] = hardware::LedRequest{.id = led.id};
    impl.applied_leds[led.id] = hardware::LedRequest{.id = led.id};
  }
  for (const auto& motor : impl.config.hardware.motors) {
    impl.motors[motor.id].position =
        hardware::SimMotorStartRot(impl.config.hardware, motor);
  }
  // Each remote CANcoder's link (Impl::RemoteCANcoder), and its map entries
  // held from the start, so an ideal tick allocates nothing.
  const auto& motors = impl.config.hardware.motors;
  const auto& sensors = impl.config.hardware.sensors;
  // The CANcoder a motor reads as its feedback sensor, or none.
  const auto cancoder_of =
      [&](const hardware::MotorConfig& motor) -> const hardware::SensorConfig* {
    if (!hardware::UsesCANcoder(motor.feedback)) return nullptr;
    for (const auto& sensor : sensors) {
      if (sensor.id == motor.feedback_sensor_id) {
        return sensor.kind == hardware::SensorKind::kCANcoder ? &sensor
                                                              : nullptr;
      }
    }
    return nullptr;
  };
  for (const auto& sensor : sensors) {
    if (sensor.kind != hardware::SensorKind::kCANcoder) continue;
    const auto driver_index = hardware::CANcoderDriver(motors, sensor.id);
    if (!driver_index) continue;
    const hardware::MotorConfig& driver = motors[*driver_index];
    const hardware::MotorConfig* turning = &driver;
    for (const auto& motor : motors) {
      if (driver.master_id != 0 && motor.id == driver.master_id) {
        turning = &motor;
      }
    }
    Impl::RemoteCANcoder link{.sensor_id = sensor.id,
                              .turning_id = turning->id,
                              .ratio = hardware::SensorToMechanism(driver)};
    if (turning != &driver) {
      const auto* turning_cancoder = cancoder_of(*turning);
      const bool turning_inverted = turning_cancoder != nullptr
                                        ? turning_cancoder->inverted
                                        : turning->inverted;
      link.sign =
          (turning_inverted ? -1.0 : 1.0) * (sensor.inverted ? -1.0 : 1.0);
    }
    for (const auto& motor : motors) {
      if (cancoder_of(motor) != &sensor) continue;
      if (&motor == &driver && turning == &driver) continue;  // its own axis
      link.readers.push_back(
          {.id = motor.id, .ratio = hardware::SensorToMechanism(motor)});
      impl.motors.try_emplace(motor.id);
    }
    impl.sensors.try_emplace(sensor.id);
    impl.motors.try_emplace(turning->id);
    impl.remote_cancoders.push_back(std::move(link));
  }
  for (const auto& [name, devices] : impl.config.subsystems) {
    if (!devices.owns_actuators()) continue;
    std::uint32_t period_us = impl.config.hardware.period_us;
    if (const auto* table = impl.config.GetSubsystemTable(name)) {
      period_us =
          static_cast<std::uint32_t>((*table)["period_us"].value_or(period_us));
    }
    Impl::RequestTracker tracker{.topic = hardware::RequestTopic(name)};
    tracker.owner.timeout_us = hardware::OwnerTimeoutUs(
        period_us, impl.config.hardware.command_timeout_us);
    impl.requests.emplace(name, std::move(tracker));
    impl.Neutralize(devices);
  }
  SimAccess::every(sim, impl.period, [weak = std::weak_ptr<Impl>{impl_}] {
    const auto impl = weak.lock();
    if (!impl) return false;
    impl->Publish();
    return true;
  });
}

SimHardware::~SimHardware() = default;

void SimHardware::enable(bool on) { impl_->enabled = on; }
void SimHardware::ideal_motors(bool on) { impl_->ideal = on; }

void SimHardware::set_motor(std::string_view node, std::string_view device,
                            double position, double velocity,
                            std::uint32_t position_age_us,
                            std::uint32_t velocity_age_us, double temperature_c,
                            double supply_current_a, double stator_current_a) {
  const std::uint16_t id = impl_->Id(node, Kind::kMotor, device);
  impl_->motors[id] = {{position, velocity, position_age_us, velocity_age_us},
                       temperature_c,
                       supply_current_a,
                       stator_current_a};
  impl_->Reanchor(Kind::kMotor, id);
}

void SimHardware::set_limit_switches(std::string_view node,
                                     std::string_view device, bool forward,
                                     bool reverse) {
  impl_->motor_limit_flags[impl_->Id(node, Kind::kMotor, device)] =
      (forward ? hardware::kMotorForwardHardLimitFlag : 0u) |
      (reverse ? hardware::kMotorReverseHardLimitFlag : 0u);
}

void SimHardware::set_digital_input(std::string_view node,
                                    std::string_view device, bool value) {
  impl_->digital_inputs[impl_->Id(node, Kind::kDigitalInput, device)] = value;
}

void SimHardware::set_analog_input(std::string_view node,
                                   std::string_view device, double volts) {
  impl_->analog_inputs[impl_->Id(node, Kind::kAnalogInput, device)] = volts;
}

void SimHardware::set_encoder(std::string_view node, std::string_view device,
                              double position, double velocity) {
  impl_->encoders[impl_->Id(node, Kind::kEncoder, device)] = {position,
                                                              velocity};
}

void SimHardware::set_cancoder(std::string_view node, std::string_view device,
                               double position, double velocity,
                               std::uint32_t position_age_us,
                               std::uint32_t velocity_age_us) {
  const std::uint16_t id = impl_->Id(node, Kind::kCANcoder, device);
  auto& axis = impl_->sensors[id];
  axis.position = hardware::CANcoderAbsoluteRot(position);
  axis.velocity = velocity;
  axis.position_age_us = position_age_us;
  axis.velocity_age_us = velocity_age_us;
  impl_->Reanchor(Kind::kCANcoder, id);
}

void SimHardware::set_gyro(std::string_view node, std::string_view device,
                           double yaw, double yaw_rate,
                           std::uint32_t yaw_age_us,
                           std::uint32_t yaw_rate_age_us) {
  auto& axis = impl_->sensors[impl_->Id(node, Kind::kGyro, device)];
  axis.position = yaw;
  axis.velocity = yaw_rate;
  axis.position_age_us = yaw_age_us;
  axis.velocity_age_us = yaw_rate_age_us;
}

void SimHardware::set_gyro_attitude(std::string_view node,
                                    std::string_view device, double pitch_rot,
                                    double roll_rot) {
  auto& axis = impl_->sensors[impl_->Id(node, Kind::kGyro, device)];
  axis.pitch_rot = pitch_rot;
  axis.roll_rot = roll_rot;
}

void SimHardware::set_canrange(std::string_view node, std::string_view device,
                               double distance_m, bool detected,
                               double signal_strength, double std_dev_m) {
  auto& axis = impl_->sensors[impl_->Id(node, Kind::kCANrange, device)];
  axis.position = distance_m;
  axis.velocity = signal_strength;
  axis.pitch_rot = std_dev_m;
  axis.roll_rot = 0.0;
  axis.detected = detected;
}

void SimHardware::set_gateway_clock(Duration gateway_offset, Duration latency) {
  if (latency < Duration::zero()) {
    throw std::invalid_argument("SimHardware: negative sample latency");
  }
  const std::int64_t now_ns = impl_->sim.now().nanos();
  const std::int64_t offset_ns = gateway_offset.count();
  const std::int64_t latency_ns = latency.count();
  if ((offset_ns > 0 &&
       now_ns > std::numeric_limits<std::int64_t>::max() - offset_ns) ||
      (offset_ns < 0 &&
       now_ns < std::numeric_limits<std::int64_t>::min() - offset_ns)) {
    throw std::invalid_argument("SimHardware: gateway clock offset overflows");
  }
  const std::int64_t clock_ns = now_ns + offset_ns;
  if (clock_ns < latency_ns) {
    throw std::invalid_argument(
        "SimHardware: the gateway clock would read before 0");
  }
  impl_->gateway_offset = gateway_offset;
  impl_->latency = latency;
}

void SimHardware::set_connected(std::string_view node, std::string_view device,
                                bool connected) {
  for (const auto& key : impl_->Keys(node, device)) {
    if (connected) {
      impl_->disconnected.erase(key);
    } else {
      impl_->disconnected.insert(key);
    }
  }
}

void SimHardware::reset_device(std::string_view node, std::string_view device) {
  bool found = false;
  for (const auto& key : impl_->Keys(node, device)) {
    if (key.first != Kind::kMotor && key.first != Kind::kCANcoder &&
        key.first != Kind::kCANdle) {
      continue;
    }
    impl_->resetting[key] = Impl::kRestoreStates;
    ++impl_->device_reset_count;
    found = true;
  }
  if (!found) {
    throw std::invalid_argument(
        std::string{node} + ": '" + std::string{device} +
        "' is not a motor, CANcoder, gyro, CANrange or CANdle");
  }
}

void SimHardware::lose_states(int count) {
  if (count < 0) throw std::invalid_argument("SimHardware: negative count");
  if (count > std::numeric_limits<int>::max() - impl_->lost_states) {
    throw std::invalid_argument("SimHardware: lost_states count overflows");
  }
  impl_->lost_states += count;
}

void SimHardware::reboot() {
  // The bridge drops every merged request on a new boot, and the rebooted
  // gateway starts neutral at epoch 1.
  impl_->Invalidate();
  impl_->epoch = 1;
  impl_->ticked_enabled.reset();
  impl_->healthy = false;
  impl_->latest_sample_us = 0;
  ++impl_->boot_id;
  impl_->device_reset_count = 0;
  impl_->sequence = 0;
  impl_->resetting.clear();
  impl_->unable.clear();
  impl_->motor_drives_from.clear();
  // The rebooted RoboRIO has received no frame yet: no temperature signal,
  // no fault field, no ages.
  impl_->temperature_read_us.clear();
  impl_->last_frames.clear();
  impl_->ds_mode = driver_station::ModeTracker{};
}

void SimHardware::set_driver_station(
    const driver_station::DriverStationData& data) {
  impl_->ds_packet = data;
}

void SimHardware::stop_driver_station() { impl_->ds_packet.reset(); }

hardware::MotorRequest SimHardware::motor_request(
    std::string_view node, std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kMotor, device);
  impl_->Collect();
  return Impl::ValueOr(impl_->motor_requests, id,
                       hardware::MotorRequest{.id = id});
}

bool SimHardware::digital_output(std::string_view node,
                                 std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kDigitalOutput, device);
  impl_->Collect();
  return Impl::ValueOr(impl_->digital_outputs, id, false);
}

std::optional<double> SimHardware::pwm(std::string_view node,
                                       std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kPwm, device);
  impl_->Collect();
  const auto found = impl_->pwm_outputs.find(id);
  if (found == impl_->pwm_outputs.end()) return std::nullopt;
  return found->second;
}

hardware::LedRequest SimHardware::led(std::string_view node,
                                      std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kCANdle, device);
  impl_->Collect();
  return Impl::ValueOr(impl_->led_requests, id, hardware::LedRequest{.id = id});
}

hardware::MotorRequest SimHardware::applied_motor(
    std::string_view node, std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kMotor, device);
  impl_->Collect();
  return impl_->applied_motors.at(id);
}

bool SimHardware::applied_digital_output(std::string_view node,
                                         std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kDigitalOutput, device);
  impl_->Collect();
  return impl_->applied_digital_outputs.at(id);
}

std::optional<double> SimHardware::applied_pwm(std::string_view node,
                                               std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kPwm, device);
  impl_->Collect();
  const auto found = impl_->applied_pwm_outputs.find(id);
  if (found == impl_->applied_pwm_outputs.end()) return std::nullopt;
  return found->second;
}

hardware::LedRequest SimHardware::applied_led(std::string_view node,
                                              std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kCANdle, device);
  impl_->Collect();
  return impl_->applied_leds.at(id);
}

driver_station::DriverStationData DsPacket(std::uint32_t flags) {
  driver_station::DriverStationData data{};
  data.fms.flags = flags | driver_station::kDsAttached;
  return data;
}

std::uint64_t DriverStationGeneration(const Sim& sim) {
  const std::uint64_t count = SimAccess::message_count(
      sim, hardware::kDriverStationTopic, sizeof(Packet));
  if (count == 0) return 0;
  Packet packet{};
  SimAccess::read_raw(sim, hardware::kDriverStationTopic, sizeof packet,
                      count - 1, &packet);
  driver_station::DriverStationData data{};
  if (!driver_station::Decode(packet.bytes(), data)) return 0;
  return detail::DsModeOf(data.fms.flags) != detail::DsMode::kNone
             ? data.mode_since_us
             : 0;
}

void PublishTargetRaw(Sim& sim, std::string_view subsystem,
                      std::string_view source, const void* message,
                      std::size_t bytes, std::size_t alignment,
                      std::uint64_t mode_since_us) {
  std::vector<std::byte> envelope(
      detail::TargetEnvelopeBytes(bytes, alignment));
  detail::EncodeTargetEnvelope(mode_since_us, message != nullptr, message,
                               bytes, alignment, envelope);
  SimAccess::publish_raw(sim,
                         introspect::naming::TargetLaneTopic(subsystem, source),
                         envelope.data(), envelope.size());
}

bool LatestTargetRaw(const Sim& sim, std::string_view subsystem,
                     std::string_view source, void* out, std::size_t bytes,
                     std::size_t alignment,
                     detail::TargetEnvelopeHeader& header) {
  const std::string topic =
      introspect::naming::TargetLaneTopic(subsystem, source);
  std::vector<std::byte> envelope(
      detail::TargetEnvelopeBytes(bytes, alignment));
  const std::uint64_t count =
      SimAccess::message_count(sim, topic, envelope.size());
  if (count == 0) return false;
  SimAccess::read_raw(sim, topic, envelope.size(), count - 1, envelope.data());
  header = detail::DecodeTargetEnvelopeHeader(envelope.data());
  std::memcpy(out, envelope.data() + detail::kTargetEnvelopeHeaderBytes, bytes);
  return true;
}

}  // namespace talos::testing
