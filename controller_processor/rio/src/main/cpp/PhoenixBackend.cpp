#include "PhoenixBackend.h"

#include <hal/CAN.h>

#include <algorithm>
#include <ctre/phoenix6/CANBus.hpp>
#include <exception>
#include <string>
#include <string_view>

#include "PhoenixBackendInternal.h"

#ifndef __FRC_ROBORIO__
#include <frc/simulation/RoboRioSim.h>
#include <units/voltage.h>

#include "hardware/sim_backend.h"
#endif

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr int kConfigRetryAttempts = 5;
constexpr double kDegreesPerRot = 360.0;
constexpr double kDiagnosticSignalMaxHz = 50.0;
constexpr double kTempSignalMaxHz = 4.0;
// The slowest a master's output status signal may run under a Phoenix
// Follower ("no slower than 20 Hz", controls/Follower.hpp).
constexpr double kFollowerSignalMinHz = 20.0;

using talos::rio::kCanBusReaderMessage;
using talos::rio::kConfigureFailedMessage;
using talos::rio::phoenix_internal::kCanRangeSignalMaxHz;
using talos::rio::phoenix_internal::kNsPerUs;
using talos::rio::phoenix_internal::NowNs;

template <typename Slot>
void SetGains(Slot& slot, const hw::Gains& gains) {
  slot.kP = gains.p;
  slot.kI = gains.i;
  slot.kD = gains.d;
  slot.kS = gains.s;
  slot.kV = gains.v;
  slot.kA = gains.a;
  slot.kG = gains.g;
  slot.GravityType = gains.gravity_type == hw::GravityType::kArmCosine
                         ? ph::signals::GravityTypeValue::Arm_Cosine
                         : ph::signals::GravityTypeValue::Elevator_Static;
}

// A config apply or a signal-rate change can miss its reply window while a
// device is still booting, or in simulation while a re-created sim device comes
// up. CTRE's guidance is to retry; five tries bound each call to about half a
// second.
template <typename Call>
ctre::phoenix::StatusCode Retry(Call call) {
  ctre::phoenix::StatusCode status = call();
  for (int attempt = 1; attempt < kConfigRetryAttempts && !status.IsOK();
       ++attempt) {
    status = call();
  }
  return status;
}

int FindSensorCanId(const hw::Config& c, uint16_t sensor_id) {
  for (const auto& s : c.sensors) {
    if (s.id == sensor_id) return s.can_id;
  }
  return 0;
}

template <typename Cfg>
void ConfigureCommonTalonSettings(Cfg& cfg, const hw::MotorConfig& m) {
  cfg.MotorOutput.Inverted =
      m.inverted ? ph::signals::InvertedValue::Clockwise_Positive
                 : ph::signals::InvertedValue::CounterClockwise_Positive;
  cfg.MotorOutput.NeutralMode = m.brake ? ph::signals::NeutralModeValue::Brake
                                        : ph::signals::NeutralModeValue::Coast;
  cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
  cfg.CurrentLimits.SupplyCurrentLimit = units::ampere_t{m.supply_limit_a};
  cfg.CurrentLimits.StatorCurrentLimitEnable = true;
  cfg.CurrentLimits.StatorCurrentLimit = units::ampere_t{m.stator_limit_a};
  // The gateway applies the config on every session start; no beep for it.
  // The boot beep stays: it is how a power cycle is heard.
  cfg.Audio.BeepOnConfig = false;
  cfg.Voltage.PeakForwardVoltage = units::volt_t{m.max_voltage};
  cfg.Voltage.PeakReverseVoltage = units::volt_t{-m.max_voltage};
  cfg.ClosedLoopGeneral.ContinuousWrap = m.continuous_wrap;
  cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = m.soft_limits;
  cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = m.soft_limits;
  cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
      units::turn_t{m.forward_limit_rot};
  cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
      units::turn_t{m.reverse_limit_rot};
  // Switches on the Talon's own limit pins; the defaults (enabled,
  // normally open) are Phoenix's, so an unconfigured motor is unchanged.
  auto& limits = cfg.HardwareLimitSwitch;
  limits.ForwardLimitSource =
      ph::signals::ForwardLimitSourceValue::LimitSwitchPin;
  limits.ForwardLimitEnable =
      m.forward_limit_switch != hw::LimitSwitch::kDisabled;
  limits.ForwardLimitType =
      m.forward_limit_switch == hw::LimitSwitch::kNormallyClosed
          ? ph::signals::ForwardLimitTypeValue::NormallyClosed
          : ph::signals::ForwardLimitTypeValue::NormallyOpen;
  limits.ReverseLimitSource =
      ph::signals::ReverseLimitSourceValue::LimitSwitchPin;
  limits.ReverseLimitEnable =
      m.reverse_limit_switch != hw::LimitSwitch::kDisabled;
  limits.ReverseLimitType =
      m.reverse_limit_switch == hw::LimitSwitch::kNormallyClosed
          ? ph::signals::ReverseLimitTypeValue::NormallyClosed
          : ph::signals::ReverseLimitTypeValue::NormallyOpen;
  cfg.MotionMagic.MotionMagicCruiseVelocity =
      units::turns_per_second_t{m.cruise_velocity_rps};
  cfg.MotionMagic.MotionMagicAcceleration =
      units::turns_per_second_squared_t{m.acceleration_rps2};
  cfg.MotionMagic.MotionMagicJerk =
      decltype(cfg.MotionMagic.MotionMagicJerk){m.jerk_rps3};
  cfg.MotionMagic.MotionMagicExpo_kV =
      decltype(cfg.MotionMagic.MotionMagicExpo_kV){m.motion_magic_expo_kv};
  cfg.MotionMagic.MotionMagicExpo_kA =
      decltype(cfg.MotionMagic.MotionMagicExpo_kA){m.motion_magic_expo_ka};
  SetGains(cfg.Slot0, m.slots[0]);
  SetGains(cfg.Slot1, m.slots[1]);
  SetGains(cfg.Slot2, m.slots[2]);
}

ph::configs::TalonFXConfiguration BuildTalonConfig(const hw::Config& c,
                                                   const hw::MotorConfig& m) {
  ph::configs::TalonFXConfiguration cfg;
  ConfigureCommonTalonSettings(cfg, m);
  // TorqueCurrentFOC's peak, both ways: max_torque_current_a, 0 A on a
  // motor without the mode, so a torque request produces nothing there.
  // Validate refuses the key on a follower and on a motor with one, so no
  // Follower copies a torque output. The stator limit above applies in
  // addition, the supply limit in every mode; TorqueNeutralDeadband keeps
  // Phoenix's 0 A.
  cfg.TorqueCurrent.PeakForwardTorqueCurrent =
      units::ampere_t{m.max_torque_current_a};
  cfg.TorqueCurrent.PeakReverseTorqueCurrent =
      units::ampere_t{-m.max_torque_current_a};
  cfg.Feedback.RotorToSensorRatio = m.rotor_to_sensor_ratio;
  cfg.Feedback.SensorToMechanismRatio = m.sensor_to_mechanism_ratio;
  switch (m.feedback) {
    case hw::Feedback::kRotor:
      cfg.Feedback.FeedbackSensorSource =
          ph::signals::FeedbackSensorSourceValue::RotorSensor;
      break;
    case hw::Feedback::kRemoteCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          ph::signals::FeedbackSensorSourceValue::RemoteCANcoder;
      break;
    case hw::Feedback::kFusedCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          ph::signals::FeedbackSensorSourceValue::FusedCANcoder;
      break;
    case hw::Feedback::kSyncCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          ph::signals::FeedbackSensorSourceValue::SyncCANcoder;
      break;
  }
  if (hw::UsesCANcoder(m.feedback)) {
    cfg.Feedback.FeedbackRemoteSensorID =
        FindSensorCanId(c, m.feedback_sensor_id);
  }
  return cfg;
}

ph::configs::TalonFXSConfiguration BuildTalonFxsConfig(
    const hw::Config& c, const hw::MotorConfig& m) {
  ph::configs::TalonFXSConfiguration cfg;
  ConfigureCommonTalonSettings(cfg, m);
  switch (m.motor_arrangement) {
    case hw::MotorArrangement::kMinionJst:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::Minion_JST;
      break;
    case hw::MotorArrangement::kBrushedDc:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::Brushed_DC;
      break;
    case hw::MotorArrangement::kNeoJst:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::NEO_JST;
      break;
    case hw::MotorArrangement::kNeo550Jst:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::NEO550_JST;
      break;
    case hw::MotorArrangement::kVortexJst:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::VORTEX_JST;
      break;
    case hw::MotorArrangement::kNone:
    default:
      cfg.Commutation.MotorArrangement =
          ph::signals::MotorArrangementValue::Disabled;
      break;
  }
  cfg.ExternalFeedback.RotorToSensorRatio = m.rotor_to_sensor_ratio;
  cfg.ExternalFeedback.SensorToMechanismRatio = m.sensor_to_mechanism_ratio;
  switch (m.feedback) {
    case hw::Feedback::kRotor:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          ph::signals::ExternalFeedbackSensorSourceValue::Commutation;
      break;
    case hw::Feedback::kRemoteCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          ph::signals::ExternalFeedbackSensorSourceValue::RemoteCANcoder;
      break;
    case hw::Feedback::kFusedCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          ph::signals::ExternalFeedbackSensorSourceValue::FusedCANcoder;
      break;
    case hw::Feedback::kSyncCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          ph::signals::ExternalFeedbackSensorSourceValue::SyncCANcoder;
      break;
  }
  if (hw::UsesCANcoder(m.feedback)) {
    cfg.ExternalFeedback.FeedbackRemoteSensorID =
        FindSensorCanId(c, m.feedback_sensor_id);
  }
  return cfg;
}

ph::configs::CANdleConfiguration BuildCandleConfig(const hw::LedConfig& l) {
  ph::configs::CANdleConfiguration cfg;
  switch (l.strip_type) {
    case hw::LedStripType::kGrb:
      cfg.LED.StripType = ph::signals::StripTypeValue::GRB;
      break;
    case hw::LedStripType::kRgb:
      cfg.LED.StripType = ph::signals::StripTypeValue::RGB;
      break;
    case hw::LedStripType::kBrg:
      cfg.LED.StripType = ph::signals::StripTypeValue::BRG;
      break;
    case hw::LedStripType::kGrbw:
      cfg.LED.StripType = ph::signals::StripTypeValue::GRBW;
      break;
    case hw::LedStripType::kRgbw:
      cfg.LED.StripType = ph::signals::StripTypeValue::RGBW;
      break;
    case hw::LedStripType::kBrgw:
      cfg.LED.StripType = ph::signals::StripTypeValue::BRGW;
      break;
  }
  cfg.LED.BrightnessScalar = l.brightness;
  cfg.LED.LossOfSignalBehavior =
      ph::signals::LossOfSignalBehaviorValue::DisableLEDs;
  return cfg;
}

// One CAN bus's status, utilization from 0 to 1 (the unit of State's
// CanBusSample::utilization_frac) and its controller's counters: the
// RoboRIO's own bus through HAL_CAN_GetCANStatus (a NetComm library call;
// frc::RobotController::GetCANStatus would throw on a failed one), a
// CANivore through Phoenix 6, which blocks up to 1 ms (CANBus.hpp; about
// 1 ms on the bench). Only CanBusSampler's thread calls it.
talos::rio::CanBusHealth::Sample ReadCanBus(std::string_view bus) {
  if (bus == "rio") {
    float utilization = 0;
    uint32_t bus_off = 0;
    uint32_t tx_full = 0;
    uint32_t receive_errors = 0;
    uint32_t transmit_errors = 0;
    int32_t status = 0;
    HAL_CAN_GetCANStatus(&utilization, &bus_off, &tx_full, &receive_errors,
                         &transmit_errors, &status);
    return talos::rio::CanBusHealth::FromHal(
        utilization, bus_off, tx_full, receive_errors, transmit_errors, status);
  }
  const auto status = ph::CANBus{bus}.GetStatus();
  return {status.Status.IsOK(),
          status.BusUtilization,
          status.BusOffCount,
          status.TxFullCount,
          status.REC,
          status.TEC,
          status.Status.GetName()};
}

uint64_t SteadyUs() { return NowNs() / kNsPerUs; }

// Records an exception from Configure() or its future as a failed configure
// without letting a secondary exception escape onto the SCHED_FIFO loop thread.
void RecordConfigureException(std::optional<hw::ConfigError>& last_error,
                              talos::rio::RioLog& log,
                              const char* detail) noexcept {
  try {
    hw::ConfigError err;
    err.device_name = "phoenix";
    err.operation = "configure";
    err.message = (detail != nullptr && detail[0] != '\0')
                      ? detail
                      : "unexpected exception";
    last_error = err;
    talos::rio::LogEvent event;
    event.index = kConfigureFailedMessage;
    event.SetText("[phoenix] " + hw::FormatConfigError(err));
    log.Post(event);
  } catch (...) {  // NOLINT(bugprone-empty-catch)
    // Never let a secondary exception (e.g. bad_alloc) escape.
  }
}

}  // namespace

PhoenixBackend::PhoenixBackend(bool is_simulation, talos::rio::RioLog* log)
    : owned_log_{log ? nullptr : std::make_unique<talos::rio::RioLog>()},
      log_{log ? log : owned_log_.get()},
      // The sampler reports an abandoned reader from the configure worker or
      // this backend's destructor; log_ outlives it.
      can_sampler_{can_health_, ReadCanBus, SteadyUs,
                   [this](std::string_view line) {
                     talos::rio::LogEvent event;
                     event.index = kCanBusReaderMessage;
                     event.SetText(line);
                     log_->Post(event);
                   }},
      is_simulation_{is_simulation} {
  unavailable_.reserve(hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds);
  restoring_ids_.reserve(hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds);
  if (owned_log_) owned_log_->Start();
#ifndef __FRC_ROBORIO__
  // WPILib's simulated battery defaults to 12 V, below a pre-match battery
  // check; rest at the charged supply sim_gateway reports instead.
  if (is_simulation_) {
    frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{hw::kSimRestingSupplyV});
  }
#endif
}

std::optional<hw::ConfigError> PhoenixBackend::last_config_error() const {
  return last_error_;
}

void PhoenixBackend::BeginConfigure(const hw::Config& config) {
  try {
    configure_ = std::async(std::launch::async, [this, config] {
      try {
        return Configure(config);
      } catch (const std::exception& e) {
        RecordConfigureException(last_error_, *log_, e.what());
        return false;
      } catch (...) {
        RecordConfigureException(last_error_, *log_, "unknown exception");
        return false;
      }
    });
  } catch (const std::exception& e) {
    configure_ = {};
    RecordConfigureException(last_error_, *log_, e.what());
  } catch (...) {
    configure_ = {};
    RecordConfigureException(last_error_, *log_, "unknown exception");
  }
}

PhoenixBackend::ConfigureStatus PhoenixBackend::PollConfigure() {
  if (!configure_.valid()) return ConfigureStatus::kFailed;
  if (configure_.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
    return ConfigureStatus::kPending;
  try {
    return configure_.get() ? ConfigureStatus::kDone : ConfigureStatus::kFailed;
  } catch (const std::exception& e) {
    RecordConfigureException(last_error_, *log_, e.what());
    return ConfigureStatus::kFailed;
  } catch (...) {
    RecordConfigureException(last_error_, *log_, "unknown exception");
    return ConfigureStatus::kFailed;
  }
}

bool PhoenixBackend::Configure(const hw::Config& c) {
  hw::Validate(c);
  // Before the device lock, so WatchdogNeutral never waits on it: stops the
  // CAN bus reader (at most CanBusSampler::kStopBound, abandoning one stuck
  // in a vendor call) and starts one for a configuration with a device, none
  // under simulation.
  can_sampler_.Reconfigure(c, is_simulation_);
  const std::lock_guard devices_lock{devices_mutex_};
  restore_operations_.clear();
  unavailable_.clear();
  unavailable_.reserve(hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds);
  restoring_ids_.clear();
  restoring_ids_.reserve(hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds);
  restore_launch_failed_ = false;
  foc_unlicensed_.clear();
  signal_ids_.clear();
  last_error_.reset();
  last_fault_flags_.fill(0);
  last_motor_valid_.fill(true);
  last_sensor_valid_.fill(true);
  motor_late_.fill(false);
  motor_peak_age_us_.fill(0);
  sensor_late_.fill(false);
  sensor_peak_age_us_.fill(0);
  last_motor_fault_mask_ = 0;
  neutral_send_failing_.fill(false);
  apply_failing_.fill(false);
  apply_failed_.clear();
  apply_failed_.reserve(c.motors.size());
  last_brownout_ = false;
  // The first failed device apply wins the precise error: device
  // name, bus, CAN ID, operation, and the raw vendor status value.
  const auto note_failure = [this](std::string_view name, std::string_view bus,
                                   int can_id, const std::string& operation,
                                   const ctre::phoenix::StatusCode& code) {
    if (code.IsOK()) return true;
    uint16_t id = 0;
    for (const auto& m : config_.motors)
      if (m.name == name) id = m.id;
    for (const auto& s : config_.sensors)
      if (s.name == name) id = s.id;
    for (const auto& l : config_.leds)
      if (l.name == name) id = l.id;
    if (id != 0 && std::find(unavailable_.begin(), unavailable_.end(), id) ==
                       unavailable_.end())
      unavailable_.push_back(id);
    if (last_error_.has_value()) return false;
    hw::ConfigError err;
    err.device_name = name;
    err.bus = bus;
    err.can_id = can_id;
    err.operation = operation;
    err.vendor_status = static_cast<int>(code);
    err.message = code.GetName();
    last_error_ = err;
    return false;
  };
  config_ = c;
  refresh_signals_.clear();
  refresh_group_count_ = 0;
  signals_.clear();
  motors_.clear();
  fxs_motors_.clear();
  sensors_.clear();
  leds_.clear();
  applied_leds_.fill(std::nullopt);
  digital_inputs_.clear();
  digital_outputs_.clear();
  analog_inputs_.clear();
  rio_encoders_.clear();
  pwm_outputs_.clear();

  sim_neutral_.fill(true);

  for (const auto& d : c.digital_inputs) {
    digital_inputs_.push_back(std::make_unique<frc::DigitalInput>(d.dio));
  }
  for (const auto& d : c.digital_outputs) {
    digital_outputs_.push_back(std::make_unique<frc::DigitalOutput>(d.dio));
  }
  for (const auto& a : c.analog_inputs) {
    analog_inputs_.push_back(std::make_unique<frc::AnalogInput>(a.channel));
  }
  for (const auto& e : c.encoders) {
    RioEncoder dev;
    dev.config = e;
    if (e.kind == hw::EncoderKind::kDutyCycle) {
      // Single-channel ctor reports fullRange 1, so Get() is raw rotations.
      dev.duty_cycle = std::make_unique<frc::DutyCycleEncoder>(e.dio_a);
    } else {
      dev.quadrature = std::make_unique<frc::Encoder>(e.dio_a, e.dio_b);
      // Default k4X decoding counts every edge, and counts_per_rev is edges
      // per rev, so this reports rotations (Validate guarantees cpr > 0).
      dev.quadrature->SetDistancePerPulse(1.0 / e.counts_per_rev);
    }
    rio_encoders_.push_back(std::move(dev));
  }
  for (const auto& p : c.pwm_outputs) {
    pwm_outputs_.push_back(std::make_unique<frc::PWM>(p.channel));
  }

  bool ok = true;
  for (const auto& s : c.sensors) {
    Sensor device;
    if (s.kind == hw::SensorKind::kCANcoder) {
      device.encoder =
          std::make_unique<ph::hardware::CANcoder>(s.can_id, ph::CANBus{s.bus});
      ph::configs::CANcoderConfiguration cfg;
      cfg.MagnetSensor.MagnetOffset = units::turn_t{s.offset_rot};
      cfg.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5_tr;
      cfg.MagnetSensor.SensorDirection =
          s.inverted
              ? ph::signals::SensorDirectionValue::Clockwise_Positive
              : ph::signals::SensorDirectionValue::CounterClockwise_Positive;
      ok &= note_failure(
          s.name, s.bus, s.can_id, "apply_cancoder_config",
          Retry([&] { return device.encoder->GetConfigurator().Apply(cfg); }));
      restore_operations_.push_back(
          {s.id, [ptr = device.encoder.get(), cfg] {
             return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
                 .IsOK();
           }});
      signals_.push_back(&device.encoder->GetAbsolutePosition(false));
      signals_.push_back(&device.encoder->GetVelocity(false));
    } else if (s.kind == hw::SensorKind::kPigeon2) {
      device.imu =
          std::make_unique<ph::hardware::Pigeon2>(s.can_id, ph::CANBus{s.bus});
      ph::configs::Pigeon2Configuration cfg;
      cfg.MountPose.MountPoseYaw =
          units::degree_t{s.offset_rot * kDegreesPerRot};
      cfg.MountPose.MountPosePitch =
          units::degree_t{s.mount_pitch_rot * kDegreesPerRot};
      cfg.MountPose.MountPoseRoll =
          units::degree_t{s.mount_roll_rot * kDegreesPerRot};
      ok &= note_failure(
          s.name, s.bus, s.can_id, "apply_pigeon2_config",
          Retry([&] { return device.imu->GetConfigurator().Apply(cfg); }));
      restore_operations_.push_back(
          {s.id, [ptr = device.imu.get(), cfg] {
             return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
                 .IsOK();
           }});
      signals_.push_back(&device.imu->GetYaw(false));
      signals_.push_back(&device.imu->GetAngularVelocityZWorld(false));
      signals_.push_back(&device.imu->GetPitch(false));
      signals_.push_back(&device.imu->GetRoll(false));
    } else {
      device.range =
          std::make_unique<ph::hardware::CANrange>(s.can_id, ph::CANBus{s.bus});
      ph::configs::CANrangeConfiguration cfg;
      cfg.ProximityParams.ProximityThreshold =
          units::meter_t{s.proximity_threshold_m};
      cfg.ProximityParams.ProximityHysteresis =
          units::meter_t{s.proximity_hysteresis_m};
      cfg.ProximityParams.MinSignalStrengthForValidMeasurement =
          s.min_signal_strength;
      cfg.FovParams.FOVCenterX = units::degree_t{s.fov_center_x_deg};
      cfg.FovParams.FOVCenterY = units::degree_t{s.fov_center_y_deg};
      cfg.FovParams.FOVRangeX = units::degree_t{s.fov_range_x_deg};
      cfg.FovParams.FOVRangeY = units::degree_t{s.fov_range_y_deg};
      // Leave ToFParams at Phoenix's default (ShortRange100Hz) so high robot
      // status_hz never trips ToFParams::UpdateFrequency's [5..50 Hz] bound.
      ok &= note_failure(
          s.name, s.bus, s.can_id, "apply_canrange_config",
          Retry([&] { return device.range->GetConfigurator().Apply(cfg); }));
      restore_operations_.push_back(
          {s.id, [ptr = device.range.get(), cfg] {
             return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
                 .IsOK();
           }});
      signals_.push_back(&device.range->GetDistance(false));
      signals_.push_back(&device.range->GetIsDetected(false));
      signals_.push_back(&device.range->GetSignalStrength(false));
      signals_.push_back(&device.range->GetDistanceStdDev(false));
    }
    signal_ids_.resize(signals_.size(), s.id);
    sensors_.push_back(std::move(device));
  }
  for (const auto& m : c.motors) {
    ph::hardware::traits::CommonTalon* talon = nullptr;
    if (m.controller == hw::ControllerKind::kTalonFXS) {
      auto motor =
          std::make_unique<ph::hardware::TalonFXS>(m.can_id, ph::CANBus{m.bus});
      const ph::configs::TalonFXSConfiguration cfg = BuildTalonFxsConfig(c, m);
      ok &= note_failure(
          m.name, m.bus, m.can_id, "apply_talonfxs_config",
          Retry([&] { return motor->GetConfigurator().Apply(cfg); }));
      restore_operations_.push_back(
          {m.id, [ptr = motor.get(), cfg] {
             return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
                 .IsOK();
           }});
      talon = motor.get();
      motors_.push_back(nullptr);
      fxs_motors_.push_back(std::move(motor));
    } else {
      auto motor =
          std::make_unique<ph::hardware::TalonFX>(m.can_id, ph::CANBus{m.bus});
      const ph::configs::TalonFXConfiguration cfg = BuildTalonConfig(c, m);
      ok &= note_failure(
          m.name, m.bus, m.can_id, "apply_talonfx_config",
          Retry([&] { return motor->GetConfigurator().Apply(cfg); }));
      restore_operations_.push_back(
          {m.id, [ptr = motor.get(), cfg] {
             return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
                 .IsOK();
           }});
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
    // A follower copies its master's output signal (MotorVoltage above for
    // voltage-based requests, DutyCycle for duty-cycle ones), which the rate
    // loop below keeps at kFollowerSignalMinHz or more for a master.
    if (std::any_of(c.motors.begin(), c.motors.end(), [&m](const auto& other) {
          return other.master_id == m.id;
        }))
      signals_.push_back(&talon->GetDutyCycle(false));
    signal_ids_.resize(signals_.size(), m.id);
  }
  for (const auto& l : c.leds) {
    auto led =
        std::make_unique<ph::hardware::CANdle>(l.can_id, ph::CANBus{l.bus});
    const ph::configs::CANdleConfiguration cfg = BuildCandleConfig(l);
    ok &=
        note_failure(l.name, l.bus, l.can_id, "apply_candle_config",
                     Retry([&] { return led->GetConfigurator().Apply(cfg); }));
    restore_operations_.push_back(
        {l.id, [ptr = led.get(), cfg] {
           return Retry([&] { return ptr->GetConfigurator().Apply(cfg); })
               .IsOK();
         }});
    leds_.push_back(std::move(led));
  }
  // FOC and Fused/SyncCANcoder need a Phoenix Pro licence, and so does a
  // follower of a foc master, which copies its master's output. Read after
  // each device's configuration. A motor read unlicensed is a failed device
  // until the next Configure, with its followers: never sent a request, never
  // reported valid, and not retried, since a licence does not arrive by
  // retrying. A read that got no answer (the device absent, or its frame late)
  // is an unavailable device, and its restore reads the licence again.
  licence_refused_.fill(false);
  licence_read_.fill(false);
  foc_unlicensed_.reserve(hw::kMaxMotors);
  bool first_error_posted = false;
  const auto check_licence = [&](std::size_t i) {
    const auto& m = c.motors[i];
    const bool needs_pro = m.foc || hw::FeedbackNeedsPro(m.feedback);
    const bool master_foc =
        m.master_id != 0 &&
        std::any_of(c.motors.begin(), c.motors.end(), [&](const auto& other) {
          return other.id == m.master_id && other.foc;
        });
    if (!needs_pro && !master_foc) return;
    restore_operations_.push_back(
        {m.id, [this, i] { return RestoreProLicence(i); }});
    if (licence_refused_[i]) return;  // Its master's refusal took it.
    ctre::phoenix::StatusCode status;
    const auto licensed = ReadProLicence(i, status);
    if (!licensed) {
      ok &= note_failure(m.name, m.bus, m.can_id, "check_pro_license", status);
    } else if (!*licensed) {
      ok = false;
      const bool had_error = last_error_.has_value();
      RefuseProLicence(i, true);
      first_error_posted |= !had_error && last_error_.has_value();
    }
  };
  // Pass 1: check masters before followers so a follower preceding its
  // unlicensed foc master in config.motors is never read itself
  // (REQ-CONTRACT-39) and its restore op runs after its master's.
  for (std::size_t i = 0; i < c.motors.size(); ++i) {
    if (c.motors[i].master_id == 0) check_licence(i);
  }
  // Pass 2: check followers of foc masters not already refused with their
  // master.
  for (std::size_t i = 0; i < c.motors.size(); ++i) {
    if (c.motors[i].master_id != 0) check_licence(i);
  }
  GroupSignalsByNetwork(c);

#ifndef __FRC_ROBORIO__
  if (is_simulation_) {
    ConfigureSimulation(c);
  }
#endif

  for (std::size_t i = 0; i < signals_.size(); ++i) {
    auto* signal = signals_[i];
    const uint16_t id = signal_ids_[i];
    double hz = c.status_hz;
    std::string name, bus;
    int can_id = -1;
    for (const auto& m : c.motors) {
      if (m.id != id) continue;
      name = m.name;
      bus = m.bus;
      can_id = m.can_id;
      // Diagnostics request lower rates, but Phoenix applies the highest
      // requested rate to every signal sharing a status frame. In SDK 26.3,
      // StatorCurrent, SupplyCurrent and DeviceTemp are SupplyAndTemp SPNs,
      // and a master's DutyCycle shares the MotorOutput frame with
      // MotorVoltage (PRO_MotorOutput_*, 100 Hz by default on CAN 2.0 where
      // position and velocity are 50 Hz), so it takes MotorVoltage's cap.
      auto& motor = *MotorTalon(static_cast<std::size_t>(&m - c.motors.data()));
      if (signal == &motor.GetMotorVoltage(false) ||
          signal == &motor.GetDutyCycle(false) ||
          signal == &motor.GetStatorCurrent(false) ||
          signal == &motor.GetSupplyCurrent(false) ||
          signal == &motor.GetFaultField(false))
        hz = std::min(hz, kDiagnosticSignalMaxHz);
      if (signal == &motor.GetDeviceTemp(false))
        hz = std::min(hz, kTempSignalMaxHz);
      // Phoenix's Follower (controls/Follower.hpp) updates the follower's
      // output at the rate of its master's output signal, which must be no
      // slower than 20 Hz; a status_hz as slow as config load allows (8 Hz
      // at the 500 ms timeout) or OptimizeBusUtilization's 4 Hz would not
      // be. TorqueCurrent is not needed: no motor with a follower runs
      // torque-current requests (config load).
      const bool master = std::any_of(
          c.motors.begin(), c.motors.end(),
          [&m](const auto& other) { return other.master_id == m.id; });
      if (master && (signal == &motor.GetMotorVoltage(false) ||
                     signal == &motor.GetDutyCycle(false)))
        hz = std::max(hz, kFollowerSignalMinHz);
    }
    for (const auto& s : c.sensors) {
      if (s.id != id) continue;
      name = s.name;
      bus = s.bus;
      can_id = s.can_id;
      if (s.kind == hw::SensorKind::kCANrange) {
        hz = std::min(hz, kCanRangeSignalMaxHz);
      }
    }
    const auto operation = [signal, hz] {
      return Retry(
          [&] { return signal->SetUpdateFrequency(units::hertz_t{hz}); });
    };
    ok &= note_failure(name, bus, can_id, "set_signal_frequency", operation());
    restore_operations_.push_back(
        {id, [operation] { return operation().IsOK(); }});
  }
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    const auto& m = c.motors[i];
    const auto operation = [ptr = MotorDevice(i)] {
      return Retry([&] { return ptr->OptimizeBusUtilization(); });
    };
    ok &= note_failure(m.name, m.bus, m.can_id, "optimize_bus_utilization",
                       operation());
    restore_operations_.push_back(
        {m.id, [operation] { return operation().IsOK(); }});
  }
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const auto& s = c.sensors[i];
    const auto operation = [ptr = sensors_[i].device()] {
      return Retry([&] { return ptr->OptimizeBusUtilization(); });
    };
    ok &= note_failure(s.name, s.bus, s.can_id, "optimize_bus_utilization",
                       operation());
    restore_operations_.push_back(
        {s.id, [operation] { return operation().IsOK(); }});
  }
  for (std::size_t i = 0; i < leds_.size(); ++i) {
    const auto& l = c.leds[i];
    const auto operation = [ptr = leds_[i].get()] {
      return Retry([&] { return ptr->OptimizeBusUtilization(); });
    };
    ok &= note_failure(l.name, l.bus, l.can_id, "optimize_bus_utilization",
                       operation());
    restore_operations_.push_back(
        {l.id, [operation] { return operation().IsOK(); }});
  }
  // A licence refusal is permanent until the next Configure: populate
  // foc_unlicensed_ and erase every refused motor (and follower) from
  // unavailable_ so no failed config or signal-rate apply leaves it churning
  // the restore loop.
  SyncUnlicensedAndPruneUnavailable();
  // A licence refusal posted its own line already.
  if (!ok && last_error_ && !first_error_posted) {
    const auto& error = *last_error_;
    // Configure runs on the configure worker; it still posts, so its line
    // stays ordered with the loop thread's.
    talos::rio::LogEvent event;
    event.index = kConfigureFailedMessage;
    event.SetText("[phoenix] " + hw::FormatConfigError(error));
    log_->Post(event);
  }
  // Structural validity succeeded; unavailable devices are isolated and
  // retried.
  return true;
}

void PhoenixBackend::GroupSignalsByNetwork(const hw::Config& c) {
  // Phoenix 6's BaseStatusSignal::RefreshAll (StatusSignal.hpp) "\return
  // InvalidNetwork if signals are on different CAN bus networks", and then
  // refreshes none of them. Each bus a device names is its own network, so
  // the signals are reordered bus by bus (hw::CanBuses order) and Read
  // refreshes each bus's span with one call. Allocates here, never in Read.
  const auto bus_of = [&c](uint16_t id) -> std::string_view {
    for (const auto& m : c.motors)
      if (m.id == id) return m.bus;
    for (const auto& s : c.sensors)
      if (s.id == id) return s.bus;
    for (const auto& l : c.leds)
      if (l.id == id) return l.bus;
    return {};
  };
  refresh_signals_.clear();
  refresh_signals_.reserve(signals_.size());
  refresh_group_count_ = 0;
  const hw::CanBusList buses = hw::CanBuses(c);
  for (std::size_t b = 0; b < buses.count; ++b) {
    const std::size_t begin = refresh_signals_.size();
    for (std::size_t i = 0; i < signals_.size(); ++i)
      if (bus_of(signal_ids_[i]) == buses.names[b])
        refresh_signals_.push_back(signals_[i]);
    if (refresh_signals_.size() > begin)
      refresh_groups_[refresh_group_count_++] = {
          begin, refresh_signals_.size() - begin};
  }
}
