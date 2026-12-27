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
#include "talOS/hardware/config.h"
#include "talOS/hardware/packet.h"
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
      keys.emplace_back(DeviceTableOf(kind), Id(node, kind, device));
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

TestBackend& SimHardware::Impl::Scripted() {
  if (physics != nullptr) {
    throw std::logic_error(
        "SimHardware: feedback and applied outputs belong to the physics "
        "backend it was given");
  }
  return backend;
}

void SimHardware::Impl::Start(const std::shared_ptr<Impl>& self) {
  config = SimAccess::config(sim);
  config.hardware.commissioned = true;
  config_id = hardware::ConfigurationId(config.hardware);
  can_buses = hardware::CanBusTable{config_id};
  period = std::chrono::microseconds{config.hardware.period_us};
  hardware::Backend& devices =
      physics != nullptr ? *physics : static_cast<hardware::Backend&>(backend);
  gateway.emplace(config.hardware, devices, boot_id);
  if (physics != nullptr && !gateway->configured()) {
    const auto& error = gateway->config_error();
    throw std::invalid_argument(
        "SimHardware: the backend refused the robot config" +
        (error ? ": " + hardware::FormatConfigError(*error) : std::string{}));
  }
  merger.Initialize(config, config_id);
  SimAccess::every(sim, period, [weak = std::weak_ptr<Impl>{self}] {
    const auto impl = weak.lock();
    if (!impl) return false;
    impl->Publish();
    return true;
  });
}

SimHardware::SimHardware(Sim& sim) : impl_{std::make_shared<Impl>(sim)} {
  impl_->Start(impl_);
}

SimHardware::SimHardware(Sim& sim, hardware::Backend& backend,
                         std::function<void(driver_station::DriverStationData&)>
                             stamp_driver_station)
    : impl_{std::make_shared<Impl>(sim)} {
  impl_->physics = &backend;
  impl_->stamp_driver_station = std::move(stamp_driver_station);
  impl_->Start(impl_);
}

SimHardware::~SimHardware() = default;

void SimHardware::enable(bool on) { impl_->enabled = on; }
void SimHardware::ideal_motors(bool on) { impl_->Scripted().SetIdeal(on); }

void SimHardware::set_motor(std::string_view node, std::string_view device,
                            double position, double velocity,
                            std::uint32_t position_age_us,
                            std::uint32_t velocity_age_us, double temperature_c,
                            double supply_current_a, double stator_current_a) {
  impl_->Scripted().SetMotor(impl_->Id(node, Kind::kMotor, device), position,
                             velocity, position_age_us, velocity_age_us,
                             temperature_c, supply_current_a, stator_current_a);
}

void SimHardware::set_limit_switches(std::string_view node,
                                     std::string_view device, bool forward,
                                     bool reverse) {
  const std::uint32_t flags =
      (forward ? hardware::kMotorForwardHardLimitFlag : 0u) |
      (reverse ? hardware::kMotorReverseHardLimitFlag : 0u);
  impl_->Scripted().SetLimitSwitches(impl_->Id(node, Kind::kMotor, device),
                                     flags);
}

void SimHardware::set_digital_input(std::string_view node,
                                    std::string_view device, bool value) {
  impl_->Scripted().SetDigitalInput(
      impl_->Id(node, Kind::kDigitalInput, device), value);
}

void SimHardware::set_analog_input(std::string_view node,
                                   std::string_view device, double volts) {
  impl_->Scripted().SetAnalogInput(impl_->Id(node, Kind::kAnalogInput, device),
                                   volts);
}

void SimHardware::set_encoder(std::string_view node, std::string_view device,
                              double position, double velocity) {
  impl_->Scripted().SetEncoder(impl_->Id(node, Kind::kEncoder, device),
                               position, velocity);
}

void SimHardware::set_cancoder(std::string_view node, std::string_view device,
                               double position, double velocity,
                               std::uint32_t position_age_us,
                               std::uint32_t velocity_age_us) {
  impl_->Scripted().SetCancoder(impl_->Id(node, Kind::kCANcoder, device),
                                position, velocity, position_age_us,
                                velocity_age_us);
}

void SimHardware::set_gyro(std::string_view node, std::string_view device,
                           double yaw, double yaw_rate,
                           std::uint32_t yaw_age_us,
                           std::uint32_t yaw_rate_age_us) {
  impl_->Scripted().SetGyro(impl_->Id(node, Kind::kGyro, device), yaw, yaw_rate,
                            yaw_age_us, yaw_rate_age_us);
}

void SimHardware::set_gyro_attitude(std::string_view node,
                                    std::string_view device, double pitch_rot,
                                    double roll_rot) {
  impl_->Scripted().SetGyroAttitude(impl_->Id(node, Kind::kGyro, device),
                                    pitch_rot, roll_rot);
}

void SimHardware::set_canrange(std::string_view node, std::string_view device,
                               double distance_m, bool detected,
                               double signal_strength, double std_dev_m) {
  impl_->Scripted().SetCanrange(impl_->Id(node, Kind::kCANrange, device),
                                distance_m, detected, signal_strength,
                                std_dev_m);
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
  for (const auto& [table_kind, id] : impl_->Keys(node, device)) {
    impl_->Scripted().SetConnected(table_kind, id, connected);
  }
}

void SimHardware::reset_device(std::string_view node, std::string_view device) {
  bool found = false;
  for (const auto& [table_kind, id] : impl_->Keys(node, device)) {
    if (table_kind != Kind::kMotor && table_kind != Kind::kCANcoder &&
        table_kind != Kind::kCANdle) {
      continue;
    }
    impl_->Scripted().SimulateDeviceReset(id);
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
  // gateway starts neutral at epoch 1 with a fresh boot_id while preserving
  // scripted/ideal feedback (testing.h).
  impl_->Scripted().OnReboot();
  ++impl_->boot_id;
  impl_->gateway.emplace(impl_->config.hardware, impl_->backend,
                         impl_->boot_id);
  impl_->merger.Reset();
  impl_->command_sequence = 0;
  impl_->epoch_bias = 0;
  impl_->first_tick_done = false;
  impl_->last_ticked_enabled = false;
  impl_->last_gateway_epoch = 1;
  impl_->gateway_healthy = false;
  impl_->latest_sample_us = 0;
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
  return impl_->RawMotor(node, id);
}

bool SimHardware::digital_output(std::string_view node,
                                 std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kDigitalOutput, device);
  return impl_->RawDigitalOutput(node, id);
}

std::optional<double> SimHardware::pwm(std::string_view node,
                                       std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kPwm, device);
  return impl_->RawPwm(node, id);
}

hardware::LedRequest SimHardware::led(std::string_view node,
                                      std::string_view device) const {
  const std::uint16_t id = impl_->Id(node, Kind::kCANdle, device);
  return impl_->RawLed(node, id);
}

hardware::MotorRequest SimHardware::applied_motor(
    std::string_view node, std::string_view device) const {
  TestBackend& scripted = impl_->Scripted();
  const std::uint16_t id = impl_->Id(node, Kind::kMotor, device);
  impl_->Collect();
  if (!impl_->enabled) return hardware::MotorRequest{.id = id};
  return scripted.AppliedMotor(id);
}

bool SimHardware::applied_digital_output(std::string_view node,
                                         std::string_view device) const {
  TestBackend& scripted = impl_->Scripted();
  const std::uint16_t id = impl_->Id(node, Kind::kDigitalOutput, device);
  impl_->Collect();
  if (!impl_->enabled) return false;
  return scripted.AppliedDigitalOutput(id);
}

std::optional<double> SimHardware::applied_pwm(std::string_view node,
                                               std::string_view device) const {
  TestBackend& scripted = impl_->Scripted();
  const std::uint16_t id = impl_->Id(node, Kind::kPwm, device);
  impl_->Collect();
  if (!impl_->enabled) return std::nullopt;
  return scripted.AppliedPwm(id);
}

hardware::LedRequest SimHardware::applied_led(std::string_view node,
                                              std::string_view device) const {
  TestBackend& scripted = impl_->Scripted();
  const std::uint16_t id = impl_->Id(node, Kind::kCANdle, device);
  impl_->Collect();
  if (!impl_->enabled) return hardware::LedRequest{.id = id};
  return scripted.AppliedLed(id);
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
