#pragma once

// Phoenix 6 configuration builders and defense-in-depth request checks for
// SystemCore (`--config=systemcore`), matching the RoboRIO gateway's
// PhoenixBackend / PhoenixBackendIo / VoltageDutyCap contracts.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/CANdle.hpp>
#include <ctre/phoenix6/CANrange.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <thread>

#include "talOS/hardware/config.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/messages.h"
#include "talOS/systemcore/voltage_duty_cap.h"

namespace talos::systemcore::phoenix_detail {

inline constexpr double kDegreesPerRot = 360.0;
inline constexpr double kSignedDiscontinuityPoint = 0.5;
inline constexpr double kMinValidBatteryV =
    talos::systemcore::kMinValidBatteryV;
inline constexpr uint8_t kMaxClosedLoopSlot = 2;
inline constexpr int kConfigRetryAttempts = 5;
// Right after SetSystemcoreCANSpeed switches can_s2 to CAN FD on cold boot,
// CTRE's CAN FD transceiver/daemon (`TxFailed`) can take several seconds to
// start transmitting frames, and Phoenix's Season Pass team-number heartbeat
// (`UsingProFeatureOnUnlicensedDevice`) can take ~0.3-1.5 s to unlock Pro
// features. Retry with bounded backoff on both transient boot states.
inline constexpr int kProLicenseRetryAttempts = 15;
inline constexpr int kProLicenseRetryDelayMs = 100;
inline constexpr int kTxFailedRetryAttempts = 80;
inline constexpr int kTxFailedRetryDelayMs = 150;

template <typename Call>
inline ctre::phoenix::StatusCode Retry(Call&& call) {
  const auto budget_for = [](ctre::phoenix::StatusCode s) -> std::pair<int, int> {
    if (s == ctre::phoenix::StatusCode::TxFailed) {
      return {kTxFailedRetryAttempts, kTxFailedRetryDelayMs};
    }
    if (s == ctre::phoenix::StatusCode::UsingProFeatureOnUnlicensedDevice) {
      return {kProLicenseRetryAttempts, kProLicenseRetryDelayMs};
    }
    return {kConfigRetryAttempts, 0};
  };
  ctre::phoenix::StatusCode status = call();
  auto [max_attempts, delay_ms] = budget_for(status);
  for (int attempt = 1; attempt < max_attempts && !status.IsOK(); ++attempt) {
    const auto [next_max, next_delay] = budget_for(status);
    if (next_max > max_attempts) max_attempts = next_max;
    delay_ms = next_delay;
    if (delay_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds{delay_ms});
    }
    status = call();
  }
  return status;
}

// Fail-closed duty-cycle ceiling corresponding to `max_voltage` at `battery_v`
// (REQ-SAFE-07, REQ-SAFE-09, REQ-OPS-51).
inline double VoltageDutyCap(double max_voltage, double battery_v) noexcept {
  return talos::systemcore::VoltageDutyCap(max_voltage, battery_v);
}

// Defense-in-depth at the backend boundary: any disallowed non-neutral motor
// request neutralizes that motor instead of reaching Phoenix SetControl.
inline bool MotorRequestAllowed(const hardware::MotorConfig& config,
                                const hardware::MotorRequest& r) noexcept {
  if (r.mode == hardware::Mode::kNeutral) return true;
  if (!std::isfinite(r.demand) || !std::isfinite(r.feedforward_v)) {
    return false;
  }
  if (config.controller == hardware::ControllerKind::kTalonFXS && config.foc) {
    return false;
  }
  switch (r.mode) {
    case hardware::Mode::kDutyCycle:
    case hardware::Mode::kVoltage:
      return true;
    case hardware::Mode::kVelocity:
    case hardware::Mode::kPosition:
    case hardware::Mode::kMotionMagic:
    case hardware::Mode::kMotionMagicExpo:
      return r.slot <= kMaxClosedLoopSlot;
    case hardware::Mode::kTorqueCurrent:
      return hardware::TorqueCurrentAllowed(config, r);
    case hardware::Mode::kVelocityTorqueCurrent:
    case hardware::Mode::kPositionTorqueCurrent:
    case hardware::Mode::kMotionMagicTorqueCurrent:
    case hardware::Mode::kMotionMagicExpoTorqueCurrent:
      return r.slot <= kMaxClosedLoopSlot &&
             hardware::TorqueCurrentAllowed(config, r);
    default:
      return false;
  }
}

inline int FindSensorCanId(const hardware::Config& c,
                           uint16_t sensor_id) noexcept {
  for (const auto& s : c.sensors) {
    if (s.id == sensor_id) return s.can_id;
  }
  return 0;
}

template <typename Slot>
inline void SetGains(Slot& slot, const hardware::Gains& gains) {
  slot.kP = gains.p;
  slot.kI = gains.i;
  slot.kD = gains.d;
  slot.kS = gains.s;
  slot.kV = gains.v;
  slot.kA = gains.a;
  slot.kG = gains.g;
  slot.GravityType =
      gains.gravity_type == hardware::GravityType::kArmCosine
          ? ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine
          : ctre::phoenix6::signals::GravityTypeValue::Elevator_Static;
}

template <typename MotionMagicCfg>
inline void FillMotionMagic(MotionMagicCfg& mm, double cruise_velocity_rps,
                            double acceleration_rps2, double jerk_rps3,
                            double expo_kv, double expo_ka) {
  mm.MotionMagicCruiseVelocity =
      wpi::units::turns_per_second_t{cruise_velocity_rps};
  mm.MotionMagicAcceleration =
      wpi::units::turns_per_second_squared_t{acceleration_rps2};
  mm.MotionMagicJerk = wpi::units::turns_per_second_cubed_t{jerk_rps3};
  mm.MotionMagicExpo_kV = decltype(mm.MotionMagicExpo_kV){expo_kv};
  mm.MotionMagicExpo_kA = decltype(mm.MotionMagicExpo_kA){expo_ka};
}

template <typename Cfg>
inline void ConfigureCommonTalonSettings(Cfg& cfg,
                                         const hardware::MotorConfig& m) {
  namespace sig = ctre::phoenix6::signals;
  cfg.MotorOutput.Inverted =
      m.inverted ? sig::InvertedValue::Clockwise_Positive
                 : sig::InvertedValue::CounterClockwise_Positive;
  cfg.MotorOutput.NeutralMode =
      m.brake ? sig::NeutralModeValue::Brake : sig::NeutralModeValue::Coast;
  cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
  cfg.CurrentLimits.SupplyCurrentLimit = wpi::units::ampere_t{m.supply_limit_a};
  cfg.CurrentLimits.StatorCurrentLimitEnable = true;
  cfg.CurrentLimits.StatorCurrentLimit = wpi::units::ampere_t{m.stator_limit_a};
  cfg.Audio.BeepOnConfig = false;
  cfg.Voltage.PeakForwardVoltage = wpi::units::volt_t{m.max_voltage};
  cfg.Voltage.PeakReverseVoltage = wpi::units::volt_t{-m.max_voltage};
  cfg.ClosedLoopGeneral.ContinuousWrap = m.continuous_wrap;
  cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = m.soft_limits;
  cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = m.soft_limits;
  cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
      wpi::units::turn_t{m.forward_limit_rot};
  cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
      wpi::units::turn_t{m.reverse_limit_rot};

  auto& limits = cfg.HardwareLimitSwitch;
  limits.ForwardLimitSource = sig::ForwardLimitSourceValue::LimitSwitchPin;
  limits.ForwardLimitEnable =
      m.forward_limit_switch != hardware::LimitSwitch::kDisabled;
  limits.ForwardLimitType =
      m.forward_limit_switch == hardware::LimitSwitch::kNormallyClosed
          ? sig::ForwardLimitTypeValue::NormallyClosed
          : sig::ForwardLimitTypeValue::NormallyOpen;
  limits.ReverseLimitSource = sig::ReverseLimitSourceValue::LimitSwitchPin;
  limits.ReverseLimitEnable =
      m.reverse_limit_switch != hardware::LimitSwitch::kDisabled;
  limits.ReverseLimitType =
      m.reverse_limit_switch == hardware::LimitSwitch::kNormallyClosed
          ? sig::ReverseLimitTypeValue::NormallyClosed
          : sig::ReverseLimitTypeValue::NormallyOpen;

  FillMotionMagic(cfg.MotionMagic, m.cruise_velocity_rps, m.acceleration_rps2,
                  m.jerk_rps3, m.motion_magic_expo_kv, m.motion_magic_expo_ka);
  SetGains(cfg.Slot0, m.slots[0]);
  SetGains(cfg.Slot1, m.slots[1]);
  SetGains(cfg.Slot2, m.slots[2]);
}

inline ctre::phoenix6::configs::TalonFXConfiguration BuildTalonFxConfig(
    const hardware::Config& c, const hardware::MotorConfig& m) {
  namespace sig = ctre::phoenix6::signals;
  ctre::phoenix6::configs::TalonFXConfiguration cfg;
  ConfigureCommonTalonSettings(cfg, m);
  cfg.TorqueCurrent.PeakForwardTorqueCurrent =
      wpi::units::ampere_t{m.max_torque_current_a};
  cfg.TorqueCurrent.PeakReverseTorqueCurrent =
      wpi::units::ampere_t{-m.max_torque_current_a};
  cfg.Feedback.RotorToSensorRatio = m.rotor_to_sensor_ratio;
  cfg.Feedback.SensorToMechanismRatio = m.sensor_to_mechanism_ratio;
  switch (m.feedback) {
    case hardware::Feedback::kRotor:
      cfg.Feedback.FeedbackSensorSource =
          sig::FeedbackSensorSourceValue::RotorSensor;
      break;
    case hardware::Feedback::kRemoteCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          sig::FeedbackSensorSourceValue::RemoteCANcoder;
      break;
    case hardware::Feedback::kFusedCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          sig::FeedbackSensorSourceValue::FusedCANcoder;
      break;
    case hardware::Feedback::kSyncCANcoder:
      cfg.Feedback.FeedbackSensorSource =
          sig::FeedbackSensorSourceValue::SyncCANcoder;
      break;
  }
  if (hardware::UsesCANcoder(m.feedback)) {
    cfg.Feedback.FeedbackRemoteSensorID =
        FindSensorCanId(c, m.feedback_sensor_id);
  }
  return cfg;
}

inline ctre::phoenix6::configs::TalonFXSConfiguration BuildTalonFxsConfig(
    const hardware::Config& c, const hardware::MotorConfig& m) {
  namespace sig = ctre::phoenix6::signals;
  ctre::phoenix6::configs::TalonFXSConfiguration cfg;
  ConfigureCommonTalonSettings(cfg, m);
  switch (m.motor_arrangement) {
    case hardware::MotorArrangement::kMinionJst:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::Minion_JST;
      break;
    case hardware::MotorArrangement::kBrushedDc:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::Brushed_DC;
      break;
    case hardware::MotorArrangement::kNeoJst:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::NEO_JST;
      break;
    case hardware::MotorArrangement::kNeo550Jst:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::NEO550_JST;
      break;
    case hardware::MotorArrangement::kVortexJst:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::VORTEX_JST;
      break;
    case hardware::MotorArrangement::kNone:
    default:
      cfg.Commutation.MotorArrangement = sig::MotorArrangementValue::Disabled;
      break;
  }
  cfg.ExternalFeedback.RotorToSensorRatio = m.rotor_to_sensor_ratio;
  cfg.ExternalFeedback.SensorToMechanismRatio = m.sensor_to_mechanism_ratio;
  switch (m.feedback) {
    case hardware::Feedback::kRotor:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          sig::ExternalFeedbackSensorSourceValue::Commutation;
      break;
    case hardware::Feedback::kRemoteCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          sig::ExternalFeedbackSensorSourceValue::RemoteCANcoder;
      break;
    case hardware::Feedback::kFusedCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          sig::ExternalFeedbackSensorSourceValue::FusedCANcoder;
      break;
    case hardware::Feedback::kSyncCANcoder:
      cfg.ExternalFeedback.ExternalFeedbackSensorSource =
          sig::ExternalFeedbackSensorSourceValue::SyncCANcoder;
      break;
  }
  if (hardware::UsesCANcoder(m.feedback)) {
    cfg.ExternalFeedback.FeedbackRemoteSensorID =
        FindSensorCanId(c, m.feedback_sensor_id);
  }
  return cfg;
}

inline ctre::phoenix6::configs::CANcoderConfiguration BuildCanCoderConfig(
    const hardware::SensorConfig& s) {
  namespace sig = ctre::phoenix6::signals;
  ctre::phoenix6::configs::CANcoderConfiguration cfg;
  cfg.MagnetSensor.MagnetOffset = wpi::units::turn_t{s.offset_rot};
  cfg.MagnetSensor.AbsoluteSensorDiscontinuityPoint =
      wpi::units::scalar_t{kSignedDiscontinuityPoint};
  cfg.MagnetSensor.SensorDirection =
      s.inverted ? sig::SensorDirectionValue::Clockwise_Positive
                 : sig::SensorDirectionValue::CounterClockwise_Positive;
  return cfg;
}

inline ctre::phoenix6::configs::Pigeon2Configuration BuildPigeon2Config(
    const hardware::SensorConfig& s) {
  ctre::phoenix6::configs::Pigeon2Configuration cfg;
  cfg.MountPose.MountPoseYaw =
      wpi::units::degree_t{s.offset_rot * kDegreesPerRot};
  cfg.MountPose.MountPosePitch =
      wpi::units::degree_t{s.mount_pitch_rot * kDegreesPerRot};
  cfg.MountPose.MountPoseRoll =
      wpi::units::degree_t{s.mount_roll_rot * kDegreesPerRot};
  return cfg;
}

inline ctre::phoenix6::configs::CANrangeConfiguration BuildCanRangeConfig(
    const hardware::SensorConfig& s) {
  ctre::phoenix6::configs::CANrangeConfiguration cfg;
  cfg.ProximityParams.ProximityThreshold =
      wpi::units::meter_t{s.proximity_threshold_m};
  cfg.ProximityParams.ProximityHysteresis =
      wpi::units::meter_t{s.proximity_hysteresis_m};
  cfg.ProximityParams.MinSignalStrengthForValidMeasurement =
      s.min_signal_strength;
  cfg.FovParams.FOVCenterX = wpi::units::degree_t{s.fov_center_x_deg};
  cfg.FovParams.FOVCenterY = wpi::units::degree_t{s.fov_center_y_deg};
  cfg.FovParams.FOVRangeX = wpi::units::degree_t{s.fov_range_x_deg};
  cfg.FovParams.FOVRangeY = wpi::units::degree_t{s.fov_range_y_deg};
  return cfg;
}

inline ctre::phoenix6::configs::CANdleConfiguration BuildCandleConfig(
    const hardware::LedConfig& l) {
  namespace sig = ctre::phoenix6::signals;
  ctre::phoenix6::configs::CANdleConfiguration cfg;
  switch (l.strip_type) {
    case hardware::LedStripType::kGrb:
      cfg.LED.StripType = sig::StripTypeValue::GRB;
      break;
    case hardware::LedStripType::kRgb:
      cfg.LED.StripType = sig::StripTypeValue::RGB;
      break;
    case hardware::LedStripType::kBrg:
      cfg.LED.StripType = sig::StripTypeValue::BRG;
      break;
    case hardware::LedStripType::kGrbw:
      cfg.LED.StripType = sig::StripTypeValue::GRBW;
      break;
    case hardware::LedStripType::kRgbw:
      cfg.LED.StripType = sig::StripTypeValue::RGBW;
      break;
    case hardware::LedStripType::kBrgw:
      cfg.LED.StripType = sig::StripTypeValue::BRGW;
      break;
  }
  cfg.LED.BrightnessScalar = l.brightness;
  cfg.LED.LossOfSignalBehavior = sig::LossOfSignalBehaviorValue::DisableLEDs;
  return cfg;
}

}  // namespace talos::systemcore::phoenix_detail
