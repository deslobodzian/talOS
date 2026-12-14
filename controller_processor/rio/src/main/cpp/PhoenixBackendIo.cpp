#include <frc/RobotController.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/Follower.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/PositionTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <limits>
#include <string_view>

#include "PhoenixBackend.h"
#include "PhoenixBackendInternal.h"
#include "hardware/feedback.h"
#include "hardware/gate.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr double kUsPerS = 1e6;
constexpr double kLateStatusPeriods = 4.0;
constexpr double kMinValidBatteryV = 1.0;
// 200 Hz RoboRIO loop period (5 ms/tick): debounce 5 consecutive invalid/low
// battery reads (25 ms) before invalidating health and zeroing last_battery_v_.
constexpr uint32_t kBatteryPollPeriodMs = 5;
constexpr uint32_t kBatteryInvalidDebounceMs = 25;
constexpr uint32_t kBatteryInvalidDebounceTicks =
    kBatteryInvalidDebounceMs / kBatteryPollPeriodMs;
constexpr double kDegreesPerRot = 360.0;
constexpr units::millisecond_t kTempMaxAge = 500_ms;
constexpr double kSimAmbientTempC = 25.0;
constexpr uint8_t kMaxClosedLoopSlot = 2;
constexpr std::size_t kHealthMaskBits = 32;
#ifndef __FRC_ROBORIO__
constexpr double kSimDefaultDtS = 0.005;
constexpr double kSimMaxDtS = 0.05;
#endif

using talos::rio::phoenix_internal::kCanRangeSignalMaxHz;
using talos::rio::phoenix_internal::kNsPerUs;
using talos::rio::phoenix_internal::NowNs;
using talos::rio::phoenix_internal::PhaseTimer;

// Diagnostics only (effort, fault field, temperature). Motion feedback is not
// held to an age here: Read reports its ages and the gateway judges them
// (Backend::Read, FeedbackFresh).
bool Fresh(const ph::BaseStatusSignal& signal, units::second_t max_age) {
  return signal.GetStatus().IsOK() &&
         signal.GetTimestamp().GetLatency() < max_age;
}

// Defense-in-depth at the backend boundary: a driving motor request must carry
// finite demand/feedforward, a valid closed-loop gain slot (0..2), never drive
// FOC or torque-current modes on TalonFXS, and satisfy TorqueCurrentAllowed
// for every torque-current mode. Any disallowed request neutralizes that motor
// (and its followers) instead of reaching Phoenix SetControl.
bool MotorRequestAllowed(const hw::MotorConfig& config,
                         const hw::MotorRequest& r) {
  if (r.mode == hw::Mode::kNeutral) return true;
  if (!std::isfinite(r.demand) || !std::isfinite(r.feedforward_v)) {
    return false;
  }
  if (config.controller == hw::ControllerKind::kTalonFXS && config.foc) {
    return false;
  }
  switch (r.mode) {
    case hw::Mode::kDutyCycle:
    case hw::Mode::kVoltage:
      return true;
    case hw::Mode::kVelocity:
    case hw::Mode::kPosition:
    case hw::Mode::kMotionMagic:
    case hw::Mode::kMotionMagicExpo:
      return r.slot <= kMaxClosedLoopSlot;
    case hw::Mode::kTorqueCurrent:
      return hw::TorqueCurrentAllowed(config, r);
    case hw::Mode::kVelocityTorqueCurrent:
    case hw::Mode::kPositionTorqueCurrent:
    case hw::Mode::kMotionMagicTorqueCurrent:
    case hw::Mode::kMotionMagicExpoTorqueCurrent:
      return r.slot <= kMaxClosedLoopSlot &&
             hw::TorqueCurrentAllowed(config, r);
    default:
      return false;
  }
}

uint32_t Age(const ph::BaseStatusSignal& signal) {
  const double age = signal.GetTimestamp().GetLatency().value() * kUsPerS;
  if (!std::isfinite(age) || age >= std::numeric_limits<uint32_t>::max())
    return std::numeric_limits<uint32_t>::max();
  return static_cast<uint32_t>(std::max(0.0, std::ceil(age)));
}

// Apply's follower check, between the gateway's judgements: the master's or
// the follower's own (or remote) feedback, by the gateway's rule.
template <typename Position, typename Velocity>
bool ValidMotionFeedback(const Position& position, const Velocity& velocity,
                         uint64_t command_timeout_us) {
  return position.GetStatus().IsOK() && velocity.GetStatus().IsOK() &&
         hw::FeedbackFresh(Age(position), command_timeout_us) &&
         hw::FeedbackFresh(Age(velocity), command_timeout_us) &&
         std::isfinite(position.GetValue().value()) &&
         std::isfinite(velocity.GetValue().value());
}

// Maximum absolute duty cycle corresponding to max_voltage at battery_v:
// applied to DutyCycleOut (which ignores PeakForwardVoltage/PeakReverseVoltage)
// and TorqueCurrentFOC's MaxAbsDutyCycle, so neither mode applies more than
// max_voltage. 0 (no output) while no valid battery reading has been taken.
double VoltageDutyCap(double max_voltage, double battery_v) {
  if (!std::isfinite(battery_v) || battery_v <= kMinValidBatteryV) return 0.0;
  return std::clamp(max_voltage / battery_v, 0.0, 1.0);
}

// Posts a feedback validity change: the loop thread only copies it.
void LogFeedbackChange(talos::rio::RioLog& log, talos::rio::LogKind kind,
                       std::size_t index, std::string_view name, uint16_t id,
                       std::string_view bus, int can_id, bool valid,
                       const ph::BaseStatusSignal& p,
                       const ph::BaseStatusSignal& v) {
  talos::rio::LogEvent event;
  event.kind = kind;
  event.index = static_cast<uint16_t>(index);
  event.id = id;
  event.can_id = can_id;
  event.flag = valid;
  event.status = p.GetStatus().GetName();
  event.status2 = v.GetStatus().GetName();
  event.age_us = Age(p);
  event.age2_us = Age(v);
  event.SetName(name);
  event.SetBus(bus);
  log.Post(event);
}

// Posts LATE when the older of a device's position and velocity samples
// reaches `late_us` (four status periods), and ON TIME, with the oldest age of
// that spell, once both are younger again: a CAN silence shorter than the
// gateway's bound changes no validity, so this line is what shows it.
// Loop thread: a copy into the queue, never a write.
void NoteLateness(talos::rio::RioLog& log, talos::rio::LogKind kind,
                  std::size_t index, std::string_view name, uint16_t id,
                  std::string_view bus, int can_id, uint32_t late_us,
                  const ph::BaseStatusSignal& p, const ph::BaseStatusSignal& v,
                  bool& late, uint32_t& peak_age_us) {
  const uint32_t age_us = std::max(Age(p), Age(v));
  const bool now_late = age_us >= late_us;
  if (now_late) peak_age_us = std::max(peak_age_us, age_us);
  if (now_late == late) return;
  talos::rio::LogEvent event;
  event.kind = kind;
  event.index = static_cast<uint16_t>(index);
  event.id = id;
  event.can_id = can_id;
  event.flag = now_late;
  event.value = peak_age_us;
  event.previous = late_us;
  event.status = p.GetStatus().GetName();
  event.status2 = v.GetStatus().GetName();
  event.age_us = Age(p);
  event.age2_us = Age(v);
  event.SetName(name);
  event.SetBus(bus);
  log.Post(event);
  late = now_late;
  if (!now_late) peak_age_us = 0;
}

}  // namespace

bool PhoenixBackend::Read(hw::State& s) {
  using talos::rio::TickPhase;
  const uint64_t read_start_ns = NowNs();
  // Every CAN bus as the sampler thread last published it (no vendor call
  // here); State carries the slot the gateway asked for.
  can_health_.Poll(read_start_ns / kNsPerUs,
                   [this](const talos::rio::CanBusHealth::Change& change) {
                     talos::rio::LogCanBusStatus(*log_,
                                                 can_health_.bus(change.bus),
                                                 can_health_.StaleUs(), change);
                   });
  const double battery_v = frc::RobotController::GetBatteryVoltage().value();
  // Debounce invalid/low battery reads for kBatteryInvalidDebounceTicks
  // (25 ms at 200 Hz) so a brief ADC glitch keeps last_battery_v_, while a
  // sustained loss invalidates s.health.valid and zeros last_battery_v_ so
  // VoltageDutyCap fails closed instead of freezing on a stale voltage.
  if (std::isfinite(battery_v) && battery_v > kMinValidBatteryV) {
    invalid_battery_ticks_ = 0;
    last_battery_v_ = battery_v;
    s.health.valid = true;
    s.health.battery_v = battery_v;
  } else {
    if (invalid_battery_ticks_ < kBatteryInvalidDebounceTicks) {
      ++invalid_battery_ticks_;
    }
    if (invalid_battery_ticks_ >= kBatteryInvalidDebounceTicks ||
        !(last_battery_v_ > kMinValidBatteryV)) {
      last_battery_v_ = 0.0;
      s.health.valid = false;
      s.health.battery_v = std::isfinite(battery_v) ? battery_v : 0.0;
    } else {
      s.health.valid = true;
      s.health.battery_v = last_battery_v_;
    }
  }
  s.health.brownout = frc::RobotController::IsBrownedOut();
  s.health.can_bus = can_health_.Slot(s.health.can_bus_index);
  uint64_t refresh_start_ns = NowNs();
  log_->AddPhase(TickPhase::kHealth, refresh_start_ns - read_start_ns);
#ifndef __FRC_ROBORIO__
  if (is_simulation_) {
    const auto now = std::chrono::steady_clock::now();
    double dt =
        last_sim_time_
            ? std::chrono::duration<double>(now - *last_sim_time_).count()
            : kSimDefaultDtS;
    if (dt <= 0.0 || dt > kSimMaxDtS) dt = kSimDefaultDtS;
    last_sim_time_ = now;
    UpdateSimulation(dt);
    const uint64_t simulated_ns = NowNs();
    log_->AddPhase(TickPhase::kOther, simulated_ns - refresh_start_ns);
    refresh_start_ns = simulated_ns;
  }
#endif
  // One RefreshAll per CAN network: Phoenix refreshes nothing for a call
  // whose signals span two (GroupSignalsByNetwork).
  for (std::size_t g = 0; g < refresh_group_count_; ++g) {
    const RefreshGroup& group = refresh_groups_[g];
    ph::BaseStatusSignal::RefreshAll(
        false, std::span<ph::BaseStatusSignal* const>{
                   refresh_signals_.data() + group.begin, group.count});
  }
  const uint64_t devices_start_ns = NowNs();
  log_->AddPhase(TickPhase::kRefresh, devices_start_ns - refresh_start_ns);
  bool healthy = motors_.empty() && sensors_.empty();
  // Four status periods: the LATE line's threshold (NoteLateness).
  const auto late_us = static_cast<uint32_t>(
      std::ceil((kLateStatusPeriods * kUsPerS) / config_.status_hz));
  const units::second_t diagnostic_max_age = units::microsecond_t{
      static_cast<double>(hw::DiagnosticMaxAgeUs(config_.status_hz))};
  bool diagnostic_zeroed = false;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    auto& motor = *MotorTalon(i);
    auto& out = s.motors[i];
    auto& p = motor.GetPosition(false);
    auto& v = motor.GetVelocity(false);
    auto& volts = motor.GetMotorVoltage(false);
    auto& amps = motor.GetStatorCurrent(false);
    auto& temperature = motor.GetDeviceTemp(false);
    auto& supply = motor.GetSupplyCurrent(false);
    out.position_rot = p.GetValue().value();
    out.velocity_rps = v.GetValue().value();
    out.position_age_us = Age(p);
    out.velocity_age_us = Age(v);
    // FaultField is its own signal (requested at min(status_hz, 50) Hz),
    // separate from the motion feedback that sets `valid`. A stale FaultField
    // reports no asserted limit and no active current limiter
    // (kMotorNotFaultFlags), so neither a limit getter nor a display shows an
    // old state, but keeps its last fault bits: losing the signal must not
    // un-fault a faulted motor.
    auto& faults = motor.GetFaultField(false);
    out.fault_flags = faults.GetValue();
    if (!Fresh(faults, diagnostic_max_age))
      out.fault_flags &= ~hw::kMotorNotFaultFlags;
    // Stale current/voltage is telemetry-only degradation. The
    // effort fields zero but the sample stays valid and the backend stays
    // healthy; lost motion feedback isolates only the affected motor.
    const bool effort_ok = Fresh(volts, diagnostic_max_age) &&
                           Fresh(amps, diagnostic_max_age) &&
                           std::isfinite(volts.GetValue().value()) &&
                           std::isfinite(amps.GetValue().value());
    out.voltage = effort_ok ? volts.GetValue().value() : 0.0;
    // Phoenix opposition changes the follower's effective rotor polarity.
    // Expose the configured mechanism frame, not that dynamically flipped
    // controller frame, just as the platform simulation backends do.
    const auto& motor_config = config_.motors[i];
    if (motor_config.master_id != 0 && motor_config.oppose_master) {
      out.voltage = -out.voltage;
      if (motor_config.feedback == hw::Feedback::kRotor) {
        out.position_rot = -out.position_rot;
        out.velocity_rps = -out.velocity_rps;
      }
    }
    out.stator_current_a = effort_ok ? amps.GetValue().value() : 0.0;
    // Temperature can legitimately be 250 ms old at its requested 4 Hz.
    // Neither health signal participates in motion-feedback validity.
    const bool temp_ok =
        is_simulation_ || (Fresh(temperature, kTempMaxAge) &&
                           std::isfinite(temperature.GetValue().value()));
    out.temperature_c = is_simulation_
                            ? kSimAmbientTempC
                            : (temp_ok ? temperature.GetValue().value() : 0.0);
    const bool supply_ok = Fresh(supply, diagnostic_max_age) &&
                           std::isfinite(supply.GetValue().value());
    out.supply_current_a = supply_ok ? supply.GetValue().value() : 0.0;
    if (out.fault_flags != last_fault_flags_[i]) {
      // Current-limit bits toggle at the fault-field rate under hard
      // acceleration: post only, and let the logger coalesce them.
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kMotorFault;
      event.index = static_cast<uint16_t>(i);
      event.id = motor_config.id;
      event.can_id = motor_config.can_id;
      event.value = out.fault_flags;
      event.previous = last_fault_flags_[i];
      event.a = out.position_rot;
      event.b = out.velocity_rps;
      event.c = out.voltage;
      event.d = out.stator_current_a;
      event.limit1 = motor_config.supply_limit_a;
      event.limit2 = motor_config.stator_limit_a;
      event.SetName(motor_config.name);
      event.SetBus(motor_config.bus);
      log_->Post(event);
      last_fault_flags_[i] = out.fault_flags;
    }
    // Status, value and isolation only: the gateway judges the ages.
    out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                std::isfinite(out.position_rot) &&
                std::isfinite(out.velocity_rps) &&
                !IsMotorBlocked(motor_config.id);
    if (out.valid && (!effort_ok || !temp_ok || !supply_ok)) {
      diagnostic_zeroed = true;
    }
    if (out.valid != last_motor_valid_[i]) {
      LogFeedbackChange(*log_, talos::rio::LogKind::kMotorFeedback, i,
                        motor_config.name, motor_config.id, motor_config.bus,
                        motor_config.can_id, out.valid, p, v);
      last_motor_valid_[i] = out.valid;
    }
    NoteLateness(*log_, talos::rio::LogKind::kMotorFeedbackLate, i,
                 motor_config.name, motor_config.id, motor_config.bus,
                 motor_config.can_id, late_us, p, v, motor_late_[i],
                 motor_peak_age_us_[i]);
    healthy |= out.valid;
    // An invalid sample carries zero in every measured field
    // (talOS/hardware/README.md, fault scope).
    if (!out.valid) {
      out.position_rot = 0;
      out.velocity_rps = 0;
      out.voltage = 0;
      out.stator_current_a = 0;
      out.supply_current_a = 0;
    }
  }
  uint32_t sensor_fault_mask = 0;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    auto& device = sensors_[i];
    auto& out = s.sensors[i];
    const auto& sensor = config_.sensors[i];
    const ph::BaseStatusSignal* position_signal = nullptr;
    const ph::BaseStatusSignal* velocity_signal = nullptr;
    if (device.encoder) {
      auto& p = device.encoder->GetAbsolutePosition(false);
      auto& v = device.encoder->GetVelocity(false);
      position_signal = &p;
      velocity_signal = &v;
      out.position_rot = p.GetValue().value();
      out.velocity_rps = v.GetValue().value();
      out.pitch_rot = 0.0;
      out.roll_rot = 0.0;
      out.detected = false;
      out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps);
      out.position_age_us = Age(p);
      out.velocity_age_us = Age(v);
    } else if (device.imu) {
      auto& p = device.imu->GetYaw(false);
      auto& v = device.imu->GetAngularVelocityZWorld(false);
      auto& pitch = device.imu->GetPitch(false);
      auto& roll = device.imu->GetRoll(false);
      position_signal = &p;
      velocity_signal = &v;
      const double sign = sensor.inverted ? -1.0 : 1.0;
      out.position_rot = sign * p.GetValue().value() / kDegreesPerRot;
      out.velocity_rps = sign * v.GetValue().value() / kDegreesPerRot;
      out.pitch_rot = pitch.GetValue().value() / kDegreesPerRot;
      out.roll_rot = roll.GetValue().value() / kDegreesPerRot;
      out.detected = false;
      out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                  pitch.GetStatus().IsOK() && roll.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps) &&
                  std::isfinite(out.pitch_rot) && std::isfinite(out.roll_rot);
      out.position_age_us = std::max({Age(p), Age(pitch), Age(roll)});
      out.velocity_age_us = Age(v);
    } else {
      auto& dist = device.range->GetDistance(false);
      auto& detected = device.range->GetIsDetected(false);
      auto& strength = device.range->GetSignalStrength(false);
      auto& std_dev = device.range->GetDistanceStdDev(false);
      position_signal = &dist;
      velocity_signal = &strength;
      out.position_rot = dist.GetValue().value();
      out.velocity_rps = strength.GetValue().value();
      out.pitch_rot = std_dev.GetValue().value();
      out.roll_rot = 0.0;
      out.detected = detected.GetValue();
      out.valid = dist.GetStatus().IsOK() && detected.GetStatus().IsOK() &&
                  strength.GetStatus().IsOK() && std_dev.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps) &&
                  std::isfinite(out.pitch_rot);
      out.position_age_us = std::max({Age(dist), Age(detected), Age(std_dev)});
      out.velocity_age_us = Age(strength);
    }
    const double sensor_hz =
        sensor.kind == hw::SensorKind::kCANrange
            ? std::min(config_.status_hz, kCanRangeSignalMaxHz)
            : config_.status_hz;
    const auto sensor_late_us = static_cast<uint32_t>(
        std::ceil((kLateStatusPeriods * kUsPerS) / sensor_hz));
    if (out.valid != last_sensor_valid_[i]) {
      LogFeedbackChange(*log_, talos::rio::LogKind::kSensorFeedback, i,
                        sensor.name, sensor.id, sensor.bus, sensor.can_id,
                        out.valid, *position_signal, *velocity_signal);
      last_sensor_valid_[i] = out.valid;
    }
    NoteLateness(*log_, talos::rio::LogKind::kSensorFeedbackLate, i,
                 sensor.name, sensor.id, sensor.bus, sensor.can_id,
                 sensor_late_us, *position_signal, *velocity_signal,
                 sensor_late_[i], sensor_peak_age_us_[i]);
    healthy |= out.valid;
    if (!out.valid || IsUnavailable(sensor.id)) {
      if (i < kHealthMaskBits) sensor_fault_mask |= uint32_t{1} << i;
    }
    if (!out.valid) hw::MarkInvalid(out);
  }
  const uint64_t devices_end_ns = NowNs();
  log_->AddPhase(TickPhase::kDevices, devices_end_ns - devices_start_ns);
  log_->SetTickDevices(motors_.size(), sensors_.size());
  for (std::size_t i = 0; i < digital_inputs_.size(); ++i) {
    auto& out = s.digital_inputs[i];
    out.value = digital_inputs_[i]->Get();
    out.valid = true;
  }
  for (std::size_t i = 0; i < digital_outputs_.size(); ++i) {
    auto& out = s.digital_outputs[i];
    out.value = digital_outputs_[i]->Get();
    out.valid = true;
  }
  for (std::size_t i = 0; i < analog_inputs_.size(); ++i) {
    auto& out = s.analog_inputs[i];
    out.voltage = analog_inputs_[i]->GetVoltage();
    out.valid = true;
    out.age_us = 0;
  }
  uint32_t encoder_fault_mask = 0;
  for (std::size_t i = 0; i < rio_encoders_.size(); ++i) {
    auto& out = s.encoders[i];
    auto& dev = rio_encoders_[i];
    if (dev.duty_cycle) {
      const bool connected = dev.duty_cycle->IsConnected();
      const double pos = dev.duty_cycle->Get() - dev.config.offset_rot;
      double vel = 0.0;
      if (connected && std::isfinite(pos)) {
        const auto now = std::chrono::steady_clock::now();
        if (dev.last_time && now > *dev.last_time) {
          const double dt =
              std::chrono::duration<double>(now - *dev.last_time).count();
          const double delta_rot =
              std::remainder(pos - dev.last_position_rot, 1.0);
          if (dt > 0.0) vel = delta_rot / dt;
        }
        dev.last_position_rot = pos;
        dev.last_time = now;
      } else {
        dev.last_time.reset();
        dev.last_position_rot = 0.0;
      }
      out.position_rot = pos;
      out.velocity_rps = vel;
      out.valid = connected && std::isfinite(pos) && std::isfinite(vel);
      out.age_us = 0;
    } else {
      const double pos = dev.quadrature->GetDistance() - dev.config.offset_rot;
      const double vel = dev.quadrature->GetRate();
      out.position_rot = pos;
      out.velocity_rps = vel;
      out.valid = std::isfinite(pos) && std::isfinite(vel);
      out.age_us = 0;
    }
    // RIO encoders are auxiliary feedback (TalonFX loops use
    // rotor/RemoteCANcoder), so an invalid encoder marks only its own sample:
    // mechanism scope, never a whole-robot stop.
    if (!out.valid) {
      if (i < kHealthMaskBits) encoder_fault_mask |= uint32_t{1} << i;
      out.position_rot = 0;
      out.velocity_rps = 0;
    }
  }
  for (std::size_t i = 0; i < pwm_outputs_.size(); ++i) {
    auto& out = s.pwm_outputs[i];
    out.output = pwm_outputs_[i]->GetSpeed();
    out.valid = true;
  }
  for (std::size_t i = 0; i < leds_.size() && i < config_.leds.size(); ++i) {
    auto& out = s.leds[i];
    out.id = config_.leds[i].id;
    out.valid = !IsUnavailable(config_.leds[i].id);
  }
  uint32_t motor_fault_mask = 0;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    if (hw::MotorFaulted(s.motors[i].fault_flags))
      motor_fault_mask |= uint32_t{1} << i;
  }
  if (motor_fault_mask != last_motor_fault_mask_) {
    talos::rio::LogEvent event;
    event.kind = talos::rio::LogKind::kMotorFaultMask;
    event.value = motor_fault_mask;
    event.previous = last_motor_fault_mask_;
    log_->Post(event);
    last_motor_fault_mask_ = motor_fault_mask;
  }
  if (s.health.brownout != last_brownout_) {
    talos::rio::LogEvent event;
    event.kind = talos::rio::LogKind::kBrownout;
    event.flag = s.health.brownout;
    event.a = s.health.battery_v;
    log_->Post(event);
    last_brownout_ = s.health.brownout;
  }
  last_sensor_fault_mask_ = sensor_fault_mask;
  last_encoder_fault_mask_ = encoder_fault_mask;
  last_diagnostic_zeroed_ = diagnostic_zeroed;
  log_->AddPhase(TickPhase::kOther, NowNs() - devices_end_ns);
  return healthy;
}

hw::BackendHealth PhoenixBackend::Health() const {
  hw::BackendHealth health{};
  constexpr uint64_t kMaxU32 = std::numeric_limits<uint32_t>::max();
  health.neutral_send_failure_count =
      static_cast<uint32_t>(std::min(neutral_send_failure_count_, kMaxU32));
  health.sensor_fault_mask = last_sensor_fault_mask_;
  health.encoder_fault_mask = last_encoder_fault_mask_;
  uint32_t unlicensed_mask = 0;
  for (std::size_t i = 0; i < config_.motors.size() && i < kHealthMaskBits;
       ++i) {
    if (IsUnlicensed(config_.motors[i].id)) {
      unlicensed_mask |= uint32_t{1} << i;
    }
  }
  health.motor_unlicensed_mask = unlicensed_mask;
  health.diagnostic_zeroed = last_diagnostic_zeroed_;
  return health;
}

bool PhoenixBackend::Apply(std::span<const hw::MotorRequest> commands) {
  const PhaseTimer timer{*log_, talos::rio::TickPhase::kControl};
  apply_failed_.clear();
  if (commands.size() != motors_.size()) return false;
  // A failed send is local to its motor: try neutral on that motor only, keep
  // applying the rest, and report it so Gateway quarantines its chain. Log
  // only ok<->failing transitions; an isolated motor is retried per command.
  const auto note_send = [&](std::size_t i,
                             const ctre::phoenix::StatusCode& status) {
    const bool failed = !status.IsOK();
    const auto& config = config_.motors[i];
    if (failed != apply_failing_[i]) {
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kApplyControl;
      event.index = static_cast<uint16_t>(i);
      event.can_id = config.can_id;
      event.flag = failed;
      event.status = status.GetName();
      event.SetName(config.name);
      log_->Post(event);
    }
    apply_failing_[i] = failed;
    if (!failed) return;
    MotorTalon(i)->SetControl(
        ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
    sim_neutral_[i] = true;
    apply_failed_.push_back(config.id);
  };
  const auto device_blocked = [this](uint16_t id) {
    return IsMotorBlocked(id) || ContainsId(apply_failed_, id);
  };
  const auto remote_sensor_valid = [&](const hw::MotorConfig& cfg,
                                       uint64_t bound) {
    if (!hw::UsesCANcoder(cfg.feedback)) return true;
    for (std::size_t j = 0; j < config_.sensors.size(); ++j) {
      if (config_.sensors[j].id == cfg.feedback_sensor_id &&
          sensors_[j].encoder) {
        return ValidMotionFeedback(
            sensors_[j].encoder->GetAbsolutePosition(false),
            sensors_[j].encoder->GetVelocity(false), bound);
      }
    }
    return false;
  };
  for (std::size_t i = 0; i < commands.size(); ++i) {
    const auto& r = commands[i];
    auto& m = *MotorTalon(i);
    ctre::phoenix::StatusCode result;
    const auto& config = config_.motors[i];
    if (IsMotorBlocked(config.id)) {
      // A missing device cannot acknowledge NeutralOut. Keep trying neutral,
      // but do not turn its transport failure into a whole-robot Apply failure.
      // A Pro-unlicensed motor (or its follower) is held the same way.
      m.SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
      sim_neutral_[i] = true;
      continue;
    }
    if (config.master_id != 0) {
      const auto master =
          std::find_if(config_.motors.begin(), config_.motors.end(),
                       [&](const auto& candidate) {
                         return candidate.id == config.master_id;
                       });
      if (master == config_.motors.end()) return false;
      const auto master_index =
          static_cast<std::size_t>(master - config_.motors.begin());
      auto& master_talon = *MotorTalon(master_index);
      auto& position = master_talon.GetPosition(false);
      auto& velocity = master_talon.GetVelocity(false);
      const uint64_t bound = config_.command_timeout_us;
      const bool feedback_valid =
          ValidMotionFeedback(m.GetPosition(false), m.GetVelocity(false),
                              bound) &&
          remote_sensor_valid(config, bound) &&
          remote_sensor_valid(*master, bound);
      const bool master_allowed =
          !device_blocked(master->id) &&
          commands[master_index].mode != hw::Mode::kNeutral &&
          MotorRequestAllowed(*master, commands[master_index]);
      const bool neutral = r.mode == hw::Mode::kNeutral || !master_allowed ||
                           !ValidMotionFeedback(position, velocity, bound) ||
                           !feedback_valid;
      sim_neutral_[i] = neutral;
      if (neutral) {
        result =
            m.SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
      } else {
        result = m.SetControl(
            ph::controls::Follower{master->can_id, config.oppose_master}
                .WithUpdateFreqHz(0_Hz));
      }
      note_send(i, result);
      continue;
    }
    if (r.mode != hw::Mode::kNeutral && r.mode <= hw::kLastMode &&
        !MotorRequestAllowed(config, r)) {
      sim_neutral_[i] = true;
      result = m.SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
      note_send(i, result);
      continue;
    }
    const bool enable_foc =
        config.controller == hw::ControllerKind::kTalonFX && config.foc;
    const auto send_torque = [&](auto&& request) {
      if (!motors_[i] || !hw::TorqueCurrentAllowed(config, r)) {
        sim_neutral_[i] = true;
        return m.SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
      }
      return motors_[i]->SetControl(request);
    };
    sim_neutral_[i] = r.mode == hw::Mode::kNeutral;
    switch (r.mode) {
      case hw::Mode::kNeutral:
        result =
            m.SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kDutyCycle: {
        // PeakForwardVoltage/PeakReverseVoltage apply only to Phoenix's
        // voltage-based controls, so clamp DutyCycleOut to +-max_voltage /
        // battery_v (matching TorqueCurrentFOC and PhysicsSimBackend).
        const double duty_cap =
            VoltageDutyCap(config.max_voltage, last_battery_v_);
        const double duty = std::clamp(r.demand, -duty_cap, duty_cap);
        result = m.SetControl(ph::controls::DutyCycleOut{duty}
                                  .WithEnableFOC(enable_foc)
                                  .WithUpdateFreqHz(0_Hz));
        break;
      }
      case hw::Mode::kVoltage:
        result = m.SetControl(ph::controls::VoltageOut{units::volt_t{r.demand}}
                                  .WithEnableFOC(enable_foc)
                                  .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kVelocity:
        result = m.SetControl(
            ph::controls::VelocityVoltage{units::turns_per_second_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kPosition:
        result =
            m.SetControl(ph::controls::PositionVoltage{units::turn_t{r.demand}}
                             .WithSlot(r.slot)
                             .WithFeedForward(units::volt_t{r.feedforward_v})
                             .WithEnableFOC(enable_foc)
                             .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kMotionMagic:
        result = m.SetControl(
            ph::controls::MotionMagicVoltage{units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kMotionMagicExpo:
        result = m.SetControl(
            ph::controls::MotionMagicExpoVoltage{units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kTorqueCurrent:
        // Stator amperes, within the peak Configure set. The other fields
        // keep Phoenix's defaults: Deadband 0 A, OverrideCoastDurNeutral
        // false, limit switches and soft limits honoured, no timesync. A
        // 0 A demand is sent as TorqueCurrentFOC, not NeutralOut; what the
        // motor does at exactly 0 A is unmeasured (talOS/hardware/README.md,
        // "Supported Hardware Requests"). A request the gateway would have
        // neutralized is this motor's neutral here too.
        result = send_torque(
            ph::controls::TorqueCurrentFOC{units::ampere_t{r.demand}}
                .WithMaxAbsDutyCycle(
                    VoltageDutyCap(config.max_voltage, last_battery_v_))
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kVelocityTorqueCurrent:
        result =
            send_torque(ph::controls::VelocityTorqueCurrentFOC{
                units::turns_per_second_t{r.demand}}
                            .WithSlot(r.slot)
                            .WithFeedForward(units::ampere_t{r.feedforward_v})
                            .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kPositionTorqueCurrent:
        result = send_torque(
            ph::controls::PositionTorqueCurrentFOC{units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kMotionMagicTorqueCurrent:
        result = send_torque(
            ph::controls::MotionMagicTorqueCurrentFOC{units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(0_Hz));
        break;
      case hw::Mode::kMotionMagicExpoTorqueCurrent:
        result =
            send_torque(ph::controls::MotionMagicExpoTorqueCurrentFOC{
                units::turn_t{r.demand}}
                            .WithSlot(r.slot)
                            .WithFeedForward(units::ampere_t{r.feedforward_v})
                            .WithUpdateFreqHz(0_Hz));
        break;
      default:
        return false;
    }
    note_send(i, result);
  }
  return true;
}

bool PhoenixBackend::ApplyOutputs(
    std::span<const hw::DigitalOutputRequest> digital_outputs,
    std::span<const hw::PwmRequest> pwm_outputs,
    std::span<const hw::LedRequest> leds) {
  const PhaseTimer timer{*log_, talos::rio::TickPhase::kOther};
  if (digital_outputs.size() != digital_outputs_.size() ||
      pwm_outputs.size() != pwm_outputs_.size() ||
      leds.size() != leds_.size()) {
    return false;
  }
  for (std::size_t i = 0; i < digital_outputs_.size(); ++i) {
    digital_outputs_[i]->Set(digital_outputs[i].value);
  }
  // Off is the output's neutral, no pulse; SetSpeed(0) would be the 1.5 ms
  // centre pulse, which drives a servo to its centre. The gateway has refused
  // any other mode.
  for (std::size_t i = 0; i < pwm_outputs_.size(); ++i) {
    const auto& request = pwm_outputs[i];
    if (request.mode == hw::PwmMode::kPulse && std::isfinite(request.output) &&
        request.output >= -1.0 && request.output <= 1.0) {
      pwm_outputs_[i]->SetSpeed(request.output);
    } else {
      pwm_outputs_[i]->SetDisabled();
    }
  }
  for (std::size_t i = 0; i < leds_.size(); ++i) {
    ApplyLedRequest(i, leds[i]);
  }
  return true;
}

void PhoenixBackend::Neutral() {
  // Gateway refreshes neutral every tick without an active command, so a
  // failed send here is retried on the next tick. Count every failure and log
  // only each motor's ok<->failing transition to avoid a 200 Hz log flood.
  const uint64_t control_start_ns = NowNs();
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    const auto status = MotorTalon(i)->SetControl(
        ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz));
    const bool failed = !status.IsOK();
    if (failed) ++neutral_send_failure_count_;
    if (failed != neutral_send_failing_[i] && i < config_.motors.size()) {
      const auto& motor = config_.motors[i];
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kNeutralSend;
      event.index = static_cast<uint16_t>(i);
      event.can_id = motor.can_id;
      event.flag = failed;
      event.status = status.GetName();
      event.SetName(motor.name);
      log_->Post(event);
    }
    neutral_send_failing_[i] = failed;
  }
  const uint64_t control_end_ns = NowNs();
  log_->AddPhase(talos::rio::TickPhase::kControl,
                 control_end_ns > control_start_ns
                     ? control_end_ns - control_start_ns
                     : 0);
  for (auto& pwm : pwm_outputs_) pwm->SetDisabled();
  // Support matrix: DIO outputs de-energize on every safe-state transition.
  for (auto& dio : digital_outputs_) dio->Set(false);
  NeutralLeds();
  // Sim: neutral keeps rotor momentum; UpdateSimulation decays it per brake.
  if (is_simulation_) sim_neutral_.fill(true);
  const uint64_t other_end_ns = NowNs();
  log_->AddPhase(
      talos::rio::TickPhase::kOther,
      other_end_ns > control_end_ns ? other_end_ns - control_end_ns : 0);
}

bool PhoenixBackend::WatchdogNeutral() {
  const std::unique_lock devices_lock{devices_mutex_, std::try_to_lock};
  if (!devices_lock.owns_lock()) return false;
  // Phoenix 6 serializes SetControl per device (ParentDevice's control lock)
  // and the HAL DIO and PWM writes are safe from any thread, so this may run
  // beside the loop thread's own sends; the last one sent wins. PWM, DIO and
  // LEDs first: a motor whose control lock the stalled loop holds would hold
  // them back too.
  for (auto& pwm : pwm_outputs_) pwm->SetDisabled();
  for (auto& dio : digital_outputs_) dio->Set(false);
  WatchdogNeutralLeds();
  bool sent = true;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    sent &= MotorTalon(i)
                ->SetControl(ph::controls::NeutralOut{}.WithUpdateFreqHz(0_Hz))
                .IsOK();
  }
  return sent;
}
