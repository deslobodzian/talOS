#include "talOS/systemcore/phoenix_backend.h"

#include <wpi/hal/HAL.h>
#include <wpi/hal/Power.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctre/phoenix6/CANBus.hpp>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/EmptyAnimation.hpp>
#include <ctre/phoenix6/controls/Follower.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/PositionTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <limits>
#include <string>
#include <string_view>

#include "talOS/hardware/feedback.h"
#include "talOS/hardware/gate.h"
#include "talOS/systemcore/ds_adapter.h"
#include "talOS/systemcore/phoenix_config.h"

namespace talos::systemcore {
namespace {

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;

constexpr double kUsPerS = 1'000'000.0;
constexpr double kDiagnosticSignalMaxHz = 50.0;
constexpr double kTempSignalMaxHz = 4.0;
constexpr double kFollowerSignalMinHz = 20.0;
constexpr double kCanRangeSignalMaxHz = 100.0;
constexpr uint32_t kBatteryInvalidDebounceTicks = 5;
constexpr double kTempMaxAgeS = 0.5;
constexpr double kProLicenceWaitTimeoutS = 0.5;
constexpr std::size_t kHealthMaskBits = 32;

uint32_t AgeUs(const ph::BaseStatusSignal& signal) noexcept {
  const double age = signal.GetTimestamp().GetLatency().value() * kUsPerS;
  if (!std::isfinite(age) ||
      age >= static_cast<double>(std::numeric_limits<uint32_t>::max())) {
    return std::numeric_limits<uint32_t>::max();
  }
  return static_cast<uint32_t>(std::max(0.0, std::ceil(age)));
}

bool Fresh(const ph::BaseStatusSignal& signal, double max_age_s) noexcept {
  return signal.GetStatus().IsOK() &&
         signal.GetTimestamp().GetLatency().value() < max_age_s;
}

template <typename Position, typename Velocity>
bool ValidMotionFeedback(const Position& position, const Velocity& velocity,
                         uint64_t command_timeout_us) noexcept {
  return position.GetStatus().IsOK() && velocity.GetStatus().IsOK() &&
         hw::FeedbackFresh(AgeUs(position), command_timeout_us) &&
         hw::FeedbackFresh(AgeUs(velocity), command_timeout_us) &&
         std::isfinite(position.GetValue().value()) &&
         std::isfinite(velocity.GetValue().value());
}

template <typename Container>
bool ContainsId(const Container& ids, uint16_t id) noexcept {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

template <typename T, std::size_t N, typename Pred>
void EraseIfFixed(hw::FixedVector<T, N>& vec, Pred&& pred) {
  hw::FixedVector<T, N> kept;
  for (const T& v : vec) {
    if (!pred(v)) kept.push_back(v);
  }
  vec = kept;
}

}  // namespace

RealSystemCoreBackend::~RealSystemCoreBackend() { ShutdownDevices(); }

void RealSystemCoreBackend::ShutdownDevices() {
  Neutral();
  if (restore_.valid()) restore_.wait();
  const std::lock_guard config_lock{config_mutex_};
  restore_operations_.clear();
  refresh_signals_.clear();
  refresh_group_count_ = 0;
  signals_.clear();
  signal_ids_.clear();
  motors_.clear();
  fxs_motors_.clear();
  sensors_.clear();
  leds_.clear();
}

bool RealSystemCoreBackend::Configure(const hw::Config& c) {
  hw::Validate(c);
  if (restore_.valid()) restore_.wait();
  const std::lock_guard config_lock{config_mutex_};

  restore_operations_.clear();
  unavailable_.clear();
  restoring_ids_.clear();
  restore_launch_failed_ = false;
  foc_unlicensed_.clear();
  licence_refused_.fill(false);
  licence_read_.fill(false);
  signal_ids_.clear();
  last_error_.reset();
  last_sensor_fault_mask_ = 0;
  last_diagnostic_zeroed_ = false;
  apply_failed_.clear();
  apply_failed_.reserve(c.motors.size());
  invalid_battery_ticks_ = 0;
  last_battery_v_ = 0.0;
  neutral_send_failure_count_ = 0;

  config_ = c;
  refresh_signals_.clear();
  refresh_group_count_ = 0;
  signals_.clear();
  motors_.clear();
  fxs_motors_.clear();
  sensors_.clear();
  leds_.clear();

  const auto note_failure = [this](uint16_t id, std::string_view name,
                                   std::string_view bus, int can_id,
                                   const char* operation,
                                   const ctre::phoenix::StatusCode& code) {
    if (code.IsOK()) return true;
    if (id != 0 && !ContainsId(unavailable_, id) &&
        unavailable_.size() < unavailable_.capacity()) {
      unavailable_.push_back(id);
    }
    if (!last_error_.has_value()) {
      hw::ConfigError err;
      err.device_name = name;
      err.bus = bus;
      err.can_id = can_id;
      err.operation = operation;
      err.vendor_status = static_cast<int>(code);
      err.message = code.GetName();
      last_error_ = err;
      std::fprintf(stderr, "systemcore_node: [phoenix] %s\n",
                   hw::FormatConfigError(err).c_str());
    }
    return false;
  };

  const auto apply_and_record = [&](uint16_t id, std::string_view name,
                                    std::string_view bus, int can_id,
                                    const char* operation, auto op) {
    note_failure(id, name, bus, can_id, operation, op());
    restore_operations_.push_back({id, [this, op = std::move(op)] {
                                     const std::lock_guard lock{config_mutex_};
                                     return op().IsOK();
                                   }});
  };

  const auto apply_config = [&](const auto& desc, auto* dev, const auto& cfg,
                                const char* operation) {
    apply_and_record(desc.id, desc.name, desc.bus, desc.can_id, operation,
                     [dev, cfg] {
                       return phoenix_detail::Retry(
                           [&] { return dev->GetConfigurator().Apply(cfg); });
                     });
  };

  const auto optimize_bus = [&](const auto& desc,
                                ph::hardware::ParentDevice* dev) {
    apply_and_record(desc.id, desc.name, desc.bus, desc.can_id,
                     "optimize_bus_utilization", [dev] {
                       return phoenix_detail::Retry(
                           [&] { return dev->OptimizeBusUtilization(); });
                     });
  };

  for (const auto& s : c.sensors) {
    const ph::CANBus bus{ResolveSystemCoreCanBusName(s.bus.str())};
    SensorDevice dev;
    if (s.kind == hw::SensorKind::kCANcoder) {
      dev.encoder = std::make_unique<ph::hardware::CANcoder>(s.can_id, bus);
      apply_config(s, dev.encoder.get(), phoenix_detail::BuildCanCoderConfig(s),
                   "apply_cancoder_config");
      signals_.push_back(&dev.encoder->GetAbsolutePosition(false));
      signals_.push_back(&dev.encoder->GetVelocity(false));
    } else if (s.kind == hw::SensorKind::kPigeon2) {
      dev.imu = std::make_unique<ph::hardware::Pigeon2>(s.can_id, bus);
      apply_config(s, dev.imu.get(), phoenix_detail::BuildPigeon2Config(s),
                   "apply_pigeon2_config");
      signals_.push_back(&dev.imu->GetYaw(false));
      signals_.push_back(&dev.imu->GetAngularVelocityZWorld(false));
      signals_.push_back(&dev.imu->GetPitch(false));
      signals_.push_back(&dev.imu->GetRoll(false));
    } else {
      dev.range = std::make_unique<ph::hardware::CANrange>(s.can_id, bus);
      apply_config(s, dev.range.get(), phoenix_detail::BuildCanRangeConfig(s),
                   "apply_canrange_config");
      signals_.push_back(&dev.range->GetDistance(false));
      signals_.push_back(&dev.range->GetIsDetected(false));
      signals_.push_back(&dev.range->GetSignalStrength(false));
      signals_.push_back(&dev.range->GetDistanceStdDev(false));
    }
    signal_ids_.resize(signals_.size(), s.id);
    sensors_.push_back(std::move(dev));
  }

  for (std::size_t i = 0; i < c.motors.size(); ++i) {
    const auto& m = c.motors[i];
    const ph::CANBus bus{ResolveSystemCoreCanBusName(m.bus.str())};
    ph::hardware::traits::CommonTalon* talon = nullptr;
    if (m.controller == hw::ControllerKind::kTalonFXS) {
      auto motor = std::make_unique<ph::hardware::TalonFXS>(m.can_id, bus);
      apply_config(m, motor.get(), phoenix_detail::BuildTalonFxsConfig(c, m),
                   "apply_talonfxs_config");
      static_cast<void>(motor->SetControl(neutral_out_));
      talon = motor.get();
      motors_.push_back(nullptr);
      fxs_motors_.push_back(std::move(motor));
    } else {
      auto motor = std::make_unique<ph::hardware::TalonFX>(m.can_id, bus);
      apply_config(m, motor.get(), phoenix_detail::BuildTalonFxConfig(c, m),
                   "apply_talonfx_config");
      static_cast<void>(motor->SetControl(neutral_out_));
      talon = motor.get();
      motors_.push_back(std::move(motor));
      fxs_motors_.push_back(nullptr);
    }
    signals_.push_back(&talon->GetPosition(false));
    signals_.push_back(&talon->GetVelocity(false));
    signals_.push_back(&talon->GetMotorVoltage(false));
    signals_.push_back(&talon->GetStatorCurrent(false));
    signals_.push_back(&talon->GetFaultField(false));
    signals_.push_back(&talon->GetDeviceTemp(false));
    signals_.push_back(&talon->GetSupplyCurrent(false));
    if (std::any_of(c.motors.begin(), c.motors.end(),
                    [&m](const auto& o) { return o.master_id == m.id; })) {
      signals_.push_back(&talon->GetDutyCycle(false));
    }
    signal_ids_.resize(signals_.size(), m.id);
  }

  for (const auto& l : c.leds) {
    const ph::CANBus bus{ResolveSystemCoreCanBusName(l.bus.str())};
    auto led = std::make_unique<ph::hardware::CANdle>(l.can_id, bus);
    apply_config(l, led.get(), phoenix_detail::BuildCandleConfig(l),
                 "apply_candle_config");
    leds_.push_back(std::move(led));
  }

  const auto check_licence = [&](std::size_t i) {
    const auto& m = c.motors[i];
    const bool needs_pro = m.foc || hw::FeedbackNeedsPro(m.feedback);
    const bool master_foc =
        m.master_id != 0 &&
        std::any_of(c.motors.begin(), c.motors.end(), [&](const auto& other) {
          return other.id == m.master_id && other.foc;
        });
    if (!needs_pro && !master_foc) return;
    restore_operations_.push_back({m.id, [this, i] {
                                     const std::lock_guard lock{config_mutex_};
                                     return RestoreProLicence(i);
                                   }});
    if (licence_refused_[i]) return;
    ctre::phoenix::StatusCode status;
    const auto licensed = ReadProLicence(i, status);
    if (!licensed) {
      note_failure(m.id, m.name, m.bus, m.can_id, "check_pro_license", status);
    } else if (!*licensed) {
      RefuseProLicence(i, true);
    }
  };
  for (std::size_t i = 0; i < c.motors.size(); ++i) {
    if (c.motors[i].master_id == 0) check_licence(i);
  }
  for (std::size_t i = 0; i < c.motors.size(); ++i) {
    if (c.motors[i].master_id != 0) check_licence(i);
  }

  GroupSignalsByNetwork(c);

  for (std::size_t i = 0; i < signals_.size(); ++i) {
    auto* signal = signals_[i];
    const uint16_t id = signal_ids_[i];
    double hz = c.status_hz;
    std::string name;
    std::string bus;
    int can_id = -1;
    for (std::size_t mi = 0; mi < c.motors.size(); ++mi) {
      const auto& m = c.motors[mi];
      if (m.id != id) continue;
      name = m.name.str();
      bus = m.bus.str();
      can_id = m.can_id;
      auto& motor = *MotorTalon(mi);
      if (signal == &motor.GetMotorVoltage(false) ||
          signal == &motor.GetDutyCycle(false) ||
          signal == &motor.GetStatorCurrent(false) ||
          signal == &motor.GetSupplyCurrent(false) ||
          signal == &motor.GetFaultField(false)) {
        hz = std::min(hz, kDiagnosticSignalMaxHz);
      }
      if (signal == &motor.GetDeviceTemp(false)) {
        hz = std::min(hz, kTempSignalMaxHz);
      }
      const bool is_master = std::any_of(
          c.motors.begin(), c.motors.end(),
          [&m](const auto& other) { return other.master_id == m.id; });
      if (is_master && (signal == &motor.GetMotorVoltage(false) ||
                        signal == &motor.GetDutyCycle(false))) {
        hz = std::max(hz, kFollowerSignalMinHz);
      }
    }
    for (const auto& s : c.sensors) {
      if (s.id != id) continue;
      name = s.name.str();
      bus = s.bus.str();
      can_id = s.can_id;
      if (s.kind == hw::SensorKind::kCANrange) {
        hz = std::min(hz, kCanRangeSignalMaxHz);
      }
    }
    apply_and_record(
        id, name, bus, can_id, "set_signal_frequency", [signal, hz] {
          return phoenix_detail::Retry([&] {
            return signal->SetUpdateFrequency(wpi::units::hertz_t{hz});
          });
        });
  }

  for (std::size_t i = 0; i < motors_.size(); ++i) {
    optimize_bus(c.motors[i], MotorDevice(i));
  }
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    optimize_bus(c.sensors[i], sensors_[i].device());
  }
  for (std::size_t i = 0; i < leds_.size(); ++i) {
    optimize_bus(c.leds[i], leds_[i].get());
  }

  SyncUnlicensedAndPruneUnavailable();
  return true;
}

std::vector<uint16_t> RealSystemCoreBackend::UnavailableDevices() const {
  return {unavailable_.begin(), unavailable_.end()};
}

std::optional<hw::ConfigError> RealSystemCoreBackend::last_config_error()
    const {
  return last_error_;
}

bool RealSystemCoreBackend::Read(hw::State& s) {
  int32_t vin_status = 0;
  const double battery_v = HAL_GetVinVoltage(&vin_status);
  if (vin_status == 0 && std::isfinite(battery_v) &&
      battery_v > phoenix_detail::kMinValidBatteryV) {
    invalid_battery_ticks_ = 0;
    last_battery_v_ = battery_v;
    s.health.valid = true;
    s.health.battery_v = battery_v;
  } else {
    if (invalid_battery_ticks_ < kBatteryInvalidDebounceTicks) {
      ++invalid_battery_ticks_;
    }
    if (invalid_battery_ticks_ >= kBatteryInvalidDebounceTicks ||
        !(last_battery_v_ > phoenix_detail::kMinValidBatteryV)) {
      last_battery_v_ = 0.0;
      s.health.valid = false;
      s.health.battery_v =
          (vin_status == 0 && std::isfinite(battery_v)) ? battery_v : 0.0;
    } else {
      s.health.valid = true;
      s.health.battery_v = last_battery_v_;
    }
  }
  int32_t brownout_status = 0;
  const HAL_Bool browned = HAL_GetBrownedOut(&brownout_status);
  s.health.brownout = (brownout_status == 0 && browned != 0);

  for (std::size_t g = 0; g < refresh_group_count_; ++g) {
    const RefreshGroup& group = refresh_groups_[g];
    static_cast<void>(ph::BaseStatusSignal::RefreshAll(
        /*reportError=*/false,
        std::span<ph::BaseStatusSignal* const>{
            refresh_signals_.data() + group.begin, group.count}));
  }

  bool healthy = motors_.empty() && sensors_.empty();
  const double diagnostic_max_age_s =
      static_cast<double>(hw::DiagnosticMaxAgeUs(config_.status_hz)) / kUsPerS;
  bool diagnostic_zeroed = false;

  for (std::size_t i = 0; i < motors_.size(); ++i) {
    auto& motor = *MotorTalon(i);
    auto& out = s.motors[i];
    auto& p = motor.GetPosition(false);
    auto& v = motor.GetVelocity(false);
    auto& volts = motor.GetMotorVoltage(false);
    auto& amps = motor.GetStatorCurrent(false);
    auto& temp = motor.GetDeviceTemp(false);
    auto& supply = motor.GetSupplyCurrent(false);
    auto& faults = motor.GetFaultField(false);

    out.position_rot = p.GetValue().value();
    out.velocity_rps = v.GetValue().value();
    out.position_age_us = AgeUs(p);
    out.velocity_age_us = AgeUs(v);
    out.fault_flags = static_cast<uint32_t>(faults.GetValue());
    if (!Fresh(faults, diagnostic_max_age_s)) {
      out.fault_flags &= ~hw::kMotorNotFaultFlags;
    }

    const bool effort_ok = Fresh(volts, diagnostic_max_age_s) &&
                           Fresh(amps, diagnostic_max_age_s) &&
                           std::isfinite(volts.GetValue().value()) &&
                           std::isfinite(amps.GetValue().value());
    out.voltage = effort_ok ? volts.GetValue().value() : 0.0;
    const auto& motor_cfg = config_.motors[i];
    if (motor_cfg.master_id != 0 && motor_cfg.oppose_master) {
      out.voltage = -out.voltage;
      if (motor_cfg.feedback == hw::Feedback::kRotor) {
        out.position_rot = -out.position_rot;
        out.velocity_rps = -out.velocity_rps;
      }
    }
    out.stator_current_a = effort_ok ? amps.GetValue().value() : 0.0;

    const bool temp_ok =
        Fresh(temp, kTempMaxAgeS) && std::isfinite(temp.GetValue().value());
    out.temperature_c = temp_ok ? temp.GetValue().value() : 0.0;

    const bool supply_ok = Fresh(supply, diagnostic_max_age_s) &&
                           std::isfinite(supply.GetValue().value());
    out.supply_current_a = supply_ok ? supply.GetValue().value() : 0.0;

    out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                std::isfinite(out.position_rot) &&
                std::isfinite(out.velocity_rps) &&
                !IsMotorBlocked(motor_cfg.id);
    if (out.valid && (!effort_ok || !temp_ok || !supply_ok)) {
      diagnostic_zeroed = true;
    }
    healthy |= out.valid;
    if (!out.valid) {
      out.position_rot = 0.0;
      out.velocity_rps = 0.0;
      out.voltage = 0.0;
      out.stator_current_a = 0.0;
      out.supply_current_a = 0.0;
    }
  }

  uint32_t sensor_fault_mask = 0;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    auto& dev = sensors_[i];
    auto& out = s.sensors[i];
    const auto& sensor = config_.sensors[i];
    if (dev.encoder) {
      auto& p = dev.encoder->GetAbsolutePosition(false);
      auto& v = dev.encoder->GetVelocity(false);
      out.position_rot = p.GetValue().value();
      out.velocity_rps = v.GetValue().value();
      out.pitch_rot = 0.0;
      out.roll_rot = 0.0;
      out.detected = false;
      out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps);
      out.position_age_us = AgeUs(p);
      out.velocity_age_us = AgeUs(v);
    } else if (dev.imu) {
      auto& p = dev.imu->GetYaw(false);
      auto& v = dev.imu->GetAngularVelocityZWorld(false);
      auto& pitch = dev.imu->GetPitch(false);
      auto& roll = dev.imu->GetRoll(false);
      const double sign = sensor.inverted ? -1.0 : 1.0;
      out.position_rot =
          sign * p.GetValue().value() / phoenix_detail::kDegreesPerRot;
      out.velocity_rps =
          sign * v.GetValue().value() / phoenix_detail::kDegreesPerRot;
      out.pitch_rot = pitch.GetValue().value() / phoenix_detail::kDegreesPerRot;
      out.roll_rot = roll.GetValue().value() / phoenix_detail::kDegreesPerRot;
      out.detected = false;
      out.valid = p.GetStatus().IsOK() && v.GetStatus().IsOK() &&
                  pitch.GetStatus().IsOK() && roll.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps) &&
                  std::isfinite(out.pitch_rot) && std::isfinite(out.roll_rot);
      out.position_age_us = std::max({AgeUs(p), AgeUs(pitch), AgeUs(roll)});
      out.velocity_age_us = AgeUs(v);
    } else {
      auto& dist = dev.range->GetDistance(false);
      auto& det = dev.range->GetIsDetected(false);
      auto& str = dev.range->GetSignalStrength(false);
      auto& sd = dev.range->GetDistanceStdDev(false);
      out.position_rot = dist.GetValue().value();
      out.velocity_rps = str.GetValue().value();
      out.pitch_rot = sd.GetValue().value();
      out.roll_rot = 0.0;
      out.detected = det.GetValue();
      out.valid = dist.GetStatus().IsOK() && det.GetStatus().IsOK() &&
                  str.GetStatus().IsOK() && sd.GetStatus().IsOK() &&
                  std::isfinite(out.position_rot) &&
                  std::isfinite(out.velocity_rps) &&
                  std::isfinite(out.pitch_rot);
      out.position_age_us = std::max({AgeUs(dist), AgeUs(det), AgeUs(sd)});
      out.velocity_age_us = AgeUs(str);
    }
    healthy |= out.valid;
    if (!out.valid || ContainsId(unavailable_, sensor.id)) {
      if (i < kHealthMaskBits) sensor_fault_mask |= uint32_t{1} << i;
    }
    if (!out.valid) hw::MarkInvalid(out);
  }

  for (std::size_t i = 0; i < leds_.size() && i < config_.leds.size(); ++i) {
    s.leds[i].id = config_.leds[i].id;
    s.leds[i].valid = !ContainsId(unavailable_, config_.leds[i].id);
  }

  last_sensor_fault_mask_ = sensor_fault_mask;
  last_diagnostic_zeroed_ = diagnostic_zeroed;
  return healthy;
}

bool RealSystemCoreBackend::Apply(std::span<const hw::MotorRequest> commands) {
  apply_failed_.clear();
  if (commands.size() != motors_.size()) return false;

  const auto note_send = [&](std::size_t i,
                             const ctre::phoenix::StatusCode& status) {
    if (status.IsOK()) return;
    static_cast<void>(MotorTalon(i)->SetControl(neutral_out_));
    apply_failed_.push_back(config_.motors[i].id);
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
    const auto& cfg = config_.motors[i];
    ctre::phoenix::StatusCode result;

    if (IsMotorBlocked(cfg.id)) {
      static_cast<void>(m.SetControl(neutral_out_));
      continue;
    }
    if (cfg.master_id != 0) {
      const auto master = std::find_if(
          config_.motors.begin(), config_.motors.end(),
          [&](const auto& cand) { return cand.id == cfg.master_id; });
      if (master == config_.motors.end()) return false;
      const auto master_idx =
          static_cast<std::size_t>(master - config_.motors.begin());
      auto& master_talon = *MotorTalon(master_idx);
      const uint64_t bound = config_.command_timeout_us;
      const bool fb_ok = ValidMotionFeedback(m.GetPosition(false),
                                             m.GetVelocity(false), bound) &&
                         remote_sensor_valid(cfg, bound) &&
                         remote_sensor_valid(*master, bound);
      const bool master_ok =
          !device_blocked(master->id) &&
          commands[master_idx].mode != hw::Mode::kNeutral &&
          phoenix_detail::MotorRequestAllowed(*master, commands[master_idx]);
      const bool neutral =
          r.mode == hw::Mode::kNeutral || !master_ok || !fb_ok ||
          !ValidMotionFeedback(master_talon.GetPosition(false),
                               master_talon.GetVelocity(false), bound);
      if (neutral) {
        result = m.SetControl(neutral_out_);
      } else {
        const auto alignment = cfg.oppose_master
                                   ? ph::signals::MotorAlignmentValue::Opposed
                                   : ph::signals::MotorAlignmentValue::Aligned;
        result = m.SetControl(
            ph::controls::Follower{master->can_id, alignment}.WithUpdateFreqHz(
                wpi::units::hertz_t{0}));
      }
      note_send(i, result);
      continue;
    }

    if (r.mode != hw::Mode::kNeutral && r.mode <= hw::kLastMode &&
        !phoenix_detail::MotorRequestAllowed(cfg, r)) {
      result = m.SetControl(neutral_out_);
      note_send(i, result);
      continue;
    }

    const bool enable_foc =
        cfg.controller == hw::ControllerKind::kTalonFX && cfg.foc;
    const auto send_torque = [&](auto&& req) {
      if (!motors_[i] || !hw::TorqueCurrentAllowed(cfg, r)) {
        return m.SetControl(neutral_out_);
      }
      return motors_[i]->SetControl(req);
    };

    switch (r.mode) {
      case hw::Mode::kNeutral:
        result = m.SetControl(neutral_out_);
        break;
      case hw::Mode::kDutyCycle: {
        const double cap =
            phoenix_detail::VoltageDutyCap(cfg.max_voltage, last_battery_v_);
        const double duty = std::clamp(r.demand, -cap, cap);
        result = m.SetControl(ph::controls::DutyCycleOut{duty}
                                  .WithEnableFOC(enable_foc)
                                  .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      }
      case hw::Mode::kVoltage:
        result =
            m.SetControl(ph::controls::VoltageOut{wpi::units::volt_t{r.demand}}
                             .WithEnableFOC(enable_foc)
                             .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kVelocity:
        result = m.SetControl(
            ph::controls::VelocityVoltage{
                wpi::units::turns_per_second_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kPosition:
        result = m.SetControl(
            ph::controls::PositionVoltage{wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kMotionMagic:
        result = m.SetControl(
            ph::controls::MotionMagicVoltage{wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kMotionMagicExpo:
        result = m.SetControl(
            ph::controls::MotionMagicExpoVoltage{wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                .WithEnableFOC(enable_foc)
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kTorqueCurrent:
        result = send_torque(
            ph::controls::TorqueCurrentFOC{wpi::units::ampere_t{r.demand}}
                .WithMaxAbsDutyCycle(phoenix_detail::VoltageDutyCap(
                    cfg.max_voltage, last_battery_v_))
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kVelocityTorqueCurrent:
        result = send_torque(
            ph::controls::VelocityTorqueCurrentFOC{
                wpi::units::turns_per_second_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kPositionTorqueCurrent:
        result = send_torque(
            ph::controls::PositionTorqueCurrentFOC{wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kMotionMagicTorqueCurrent:
        result = send_torque(
            ph::controls::MotionMagicTorqueCurrentFOC{
                wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      case hw::Mode::kMotionMagicExpoTorqueCurrent:
        result = send_torque(
            ph::controls::MotionMagicExpoTorqueCurrentFOC{
                wpi::units::turn_t{r.demand}}
                .WithSlot(r.slot)
                .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
                .WithUpdateFreqHz(wpi::units::hertz_t{0}));
        break;
      default:
        return false;
    }
    note_send(i, result);
  }
  return true;
}

std::span<const uint16_t> RealSystemCoreBackend::ApplyFailedDevices() const {
  return apply_failed_;
}

void RealSystemCoreBackend::Neutral() {
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    auto* talon = MotorTalon(i);
    if (talon == nullptr) continue;
    if (!talon->SetControl(neutral_out_).IsOK()) {
      ++neutral_send_failure_count_;
    }
  }
  for (auto& led : leds_) {
    if (led) {
      static_cast<void>(led->SetControl(ph::controls::EmptyAnimation{0}));
    }
  }
}

bool RealSystemCoreBackend::PollDeviceResets(std::vector<uint16_t>& reset_ids) {
  reset_ids.clear();
  for (std::size_t i = 0; i < motors_.size() && i < config_.motors.size();
       ++i) {
    if (auto* dev = MotorDevice(i); dev != nullptr && dev->HasResetOccurred()) {
      reset_ids.push_back(config_.motors[i].id);
    }
  }
  for (std::size_t i = 0; i < sensors_.size() && i < config_.sensors.size();
       ++i) {
    if (auto* dev = sensors_[i].device();
        dev != nullptr && dev->HasResetOccurred()) {
      reset_ids.push_back(config_.sensors[i].id);
    }
  }
  for (std::size_t i = 0; i < leds_.size() && i < config_.leds.size(); ++i) {
    if (leds_[i] && leds_[i]->HasResetOccurred()) {
      reset_ids.push_back(config_.leds[i].id);
    }
  }
  return !reset_ids.empty();
}

void RealSystemCoreBackend::BeginRestoreAfterReset(
    std::span<const uint16_t> ids) {
  restore_launch_failed_ = false;
  restoring_ids_.clear();
  for (const uint16_t id : ids) {
    if (!ContainsId(restoring_ids_, id) &&
        restoring_ids_.size() < restoring_ids_.capacity()) {
      restoring_ids_.push_back(id);
    }
  }
  for (std::size_t pass = 0; pass < config_.motors.size(); ++pass) {
    for (const auto& motor : config_.motors) {
      if (!ContainsId(restoring_ids_, motor.id) &&
          ((motor.master_id != 0 &&
            ContainsId(restoring_ids_, motor.master_id)) ||
           (hw::UsesCANcoder(motor.feedback) &&
            ContainsId(restoring_ids_, motor.feedback_sensor_id))) &&
          restoring_ids_.size() < restoring_ids_.capacity()) {
        restoring_ids_.push_back(motor.id);
      }
    }
  }
  for (const uint16_t id : restoring_ids_) {
    if (!ContainsId(unavailable_, id) &&
        unavailable_.size() < unavailable_.capacity()) {
      unavailable_.push_back(id);
    }
  }
  const auto worker_ids = restoring_ids_;
  try {
    restore_ = std::async(
        std::launch::async,
        [this, ids = worker_ids]() -> std::optional<std::vector<uint16_t>> {
          try {
            std::vector<uint16_t> failures;
            for (const auto& op : restore_operations_) {
              if (!ContainsId(ids, op.id)) continue;
              if (!op.apply() && !ContainsId(failures, op.id)) {
                failures.push_back(op.id);
              }
            }
            return failures;
          } catch (...) {
            return std::nullopt;
          }
        });
  } catch (...) {
    restore_ = {};
    restore_launch_failed_ = true;
  }
}

RealSystemCoreBackend::RestoreStatus RealSystemCoreBackend::PollRestore() {
  if (restore_launch_failed_) {
    restore_launch_failed_ = false;
    return RestoreStatus::kFailed;
  }
  if (!restore_.valid()) return RestoreStatus::kDone;
  if (restore_.wait_for(std::chrono::seconds{0}) != std::future_status::ready) {
    return RestoreStatus::kPending;
  }
  std::optional<std::vector<uint16_t>> failures;
  try {
    failures = restore_.get();
  } catch (...) {
    restore_ = {};
    SyncUnlicensedAndPruneUnavailable();
    return RestoreStatus::kFailed;
  }
  SyncUnlicensedAndPruneUnavailable();
  if (!failures.has_value()) return RestoreStatus::kFailed;
  EraseIfFixed(unavailable_, [this, &failures](uint16_t id) {
    return ContainsId(restoring_ids_, id) && !ContainsId(*failures, id);
  });
  return RestoreStatus::kDone;
}

hw::BackendHealth RealSystemCoreBackend::Health() const {
  hw::BackendHealth health{};
  constexpr uint64_t kMaxU32 = std::numeric_limits<uint32_t>::max();
  health.neutral_send_failure_count =
      static_cast<uint32_t>(std::min(neutral_send_failure_count_, kMaxU32));
  health.sensor_fault_mask = last_sensor_fault_mask_;
  uint32_t unlicensed_mask = 0;
  for (std::size_t i = 0; i < config_.motors.size() && i < kHealthMaskBits;
       ++i) {
    if (ContainsId(foc_unlicensed_, config_.motors[i].id)) {
      unlicensed_mask |= uint32_t{1} << i;
    }
  }
  health.motor_unlicensed_mask = unlicensed_mask;
  health.diagnostic_zeroed = last_diagnostic_zeroed_;
  return health;
}

ph::hardware::traits::CommonTalon* RealSystemCoreBackend::MotorTalon(
    std::size_t i) const noexcept {
  if (motors_[i]) return motors_[i].get();
  return fxs_motors_[i].get();
}

ph::hardware::ParentDevice* RealSystemCoreBackend::MotorDevice(
    std::size_t i) const noexcept {
  if (motors_[i]) return motors_[i].get();
  return fxs_motors_[i].get();
}

bool RealSystemCoreBackend::IsMotorBlocked(uint16_t id) const noexcept {
  return ContainsId(unavailable_, id) || ContainsId(foc_unlicensed_, id);
}

std::optional<bool> RealSystemCoreBackend::ReadProLicence(
    std::size_t index, ctre::phoenix::StatusCode& status) {
  status = ctre::phoenix::StatusCode::OK;
  auto& signal = MotorTalon(index)->GetIsProLicensed(false);
  status = signal.WaitForUpdate(wpi::units::second_t{kProLicenceWaitTimeoutS})
               .GetStatus();
  std::optional<bool> licensed;
  if (status.IsOK()) licensed = signal.GetValue();
  licence_read_[index] = licensed.has_value();
  return licensed;
}

void RealSystemCoreBackend::RefuseProLicence(std::size_t index,
                                             bool record_error) {
  const auto& master = config_.motors[index];
  const auto refuse = [&](std::size_t i, std::string msg) {
    licence_refused_[i] = true;
    const auto& m = config_.motors[i];
    hw::ConfigError err;
    err.device_name = m.name;
    err.bus = m.bus;
    err.can_id = m.can_id;
    err.operation = "check_pro_license";
    err.message = std::move(msg);
    std::fprintf(stderr, "systemcore_node: [phoenix] %s\n",
                 hw::FormatConfigError(err).c_str());
    if (record_error && !last_error_) last_error_ = std::move(err);
  };
  const std::string reason =
      !master.foc && hw::FeedbackNeedsPro(master.feedback)
          ? (master.feedback == hw::Feedback::kFusedCANcoder
                 ? "fused CANcoder needs Pro licence"
                 : "sync CANcoder needs Pro licence")
          : "foc needs a Phoenix Pro licence";
  refuse(index, reason);
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].master_id == master.id && !licence_refused_[i]) {
      refuse(i, "master " + master.name.str() + " unlicensed");
    }
  }
}

bool RealSystemCoreBackend::RestoreProLicence(std::size_t index) {
  if (licence_refused_[index] || licence_read_[index]) return true;
  ctre::phoenix::StatusCode status;
  const auto licensed = ReadProLicence(index, status);
  if (!licensed) return false;
  if (!*licensed) RefuseProLicence(index, false);
  return true;
}

void RealSystemCoreBackend::SyncUnlicensedAndPruneUnavailable() {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const uint16_t id = config_.motors[i].id;
    if (licence_refused_[i] && !ContainsId(foc_unlicensed_, id) &&
        foc_unlicensed_.size() < foc_unlicensed_.capacity()) {
      foc_unlicensed_.push_back(id);
    }
  }
  EraseIfFixed(unavailable_,
               [this](uint16_t id) { return ContainsId(foc_unlicensed_, id); });
}

void RealSystemCoreBackend::GroupSignalsByNetwork(const hw::Config& c) {
  const auto resolved_bus_of = [&c](uint16_t id) -> std::string {
    for (const auto& m : c.motors) {
      if (m.id == id) return ResolveSystemCoreCanBusName(m.bus.str());
    }
    for (const auto& s : c.sensors) {
      if (s.id == id) return ResolveSystemCoreCanBusName(s.bus.str());
    }
    for (const auto& l : c.leds) {
      if (l.id == id) return ResolveSystemCoreCanBusName(l.bus.str());
    }
    return {};
  };
  refresh_signals_.clear();
  refresh_signals_.reserve(signals_.size());
  refresh_group_count_ = 0;
  std::vector<std::string> unique_buses;
  for (const uint16_t id : signal_ids_) {
    const std::string bus = resolved_bus_of(id);
    if (!bus.empty() && std::find(unique_buses.begin(), unique_buses.end(),
                                  bus) == unique_buses.end()) {
      unique_buses.push_back(bus);
    }
  }
  for (const auto& bus : unique_buses) {
    if (refresh_group_count_ >= refresh_groups_.size()) break;
    const std::size_t begin = refresh_signals_.size();
    for (std::size_t i = 0; i < signals_.size(); ++i) {
      if (resolved_bus_of(signal_ids_[i]) == bus) {
        refresh_signals_.push_back(signals_[i]);
      }
    }
    if (refresh_signals_.size() > begin) {
      refresh_groups_[refresh_group_count_++] = {
          begin, refresh_signals_.size() - begin};
    }
  }
}

}  // namespace talos::systemcore
