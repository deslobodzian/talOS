#include "sim_physics.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "feedback.h"

namespace talos::hardware::sim {
namespace {

constexpr double kMaxManualStepS = 10.0;
constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
// Upper bound before scaling to microseconds so std::llround stays in range;
// time beyond plant_time_.max_steps is dropped anyway.
constexpr double kMaxPlantStepS = 1e6;
constexpr double kMicrosecondsPerSecond = 1e6;
constexpr double kDefaultSwerveOffsetM = 0.30;
constexpr std::string_view kDriveSuffix = "_drive";
constexpr std::string_view kSteerSuffix = "_steer";

}  // namespace

PhysicsSimBackend::PhysicsSimBackend(PhysicsOptions options)
    : options_{options} {
  if (!std::isfinite(options_.start_x_m)) options_.start_x_m = 0.0;
  if (!std::isfinite(options_.start_y_m)) options_.start_y_m = 0.0;
  if (!std::isfinite(options_.start_yaw_rad)) options_.start_yaw_rad = 0.0;
  if (!std::isfinite(options_.wheel_radius_m) ||
      options_.wheel_radius_m <= 0.0) {
    options_.wheel_radius_m = PhysicsOptions::kDefaultWheelRadiusM;
  }
  if (!std::isfinite(options_.wheel_radius_error_frac)) {
    options_.wheel_radius_error_frac = 0.0;
  }
  if (!std::isfinite(options_.wheel_slip_gain) ||
      options_.wheel_slip_gain < 0.0) {
    options_.wheel_slip_gain = 0.0;
  }
  if (!std::isfinite(options_.gyro_drift_radps)) {
    options_.gyro_drift_radps = 0.0;
  }
  motor_to_sensor_.fill(-1);
  sensor_driver_.fill(-1);
}

bool PhysicsSimBackend::ApplyMotorTuning(const MotorTuningRequest& request,
                                         MotorTuningAck& out_ack) {
  return ApplyTuningToConfig(config_, request, out_ack);
}

void PhysicsSimBackend::SetLocalMotorTypes(const Config& local) {
  local_motor_types_.clear();
  for (const auto& m : local.motors) {
    local_motor_types_[m.name.str()] = m.motor_type.value;
  }
}

void PhysicsSimBackend::SetHomeSwitches(std::vector<HomeSwitch> switches) {
  home_switches_ = std::move(switches);
  BindHomeSwitches();
}

void PhysicsSimBackend::SetSwerveModules(
    std::vector<SwerveModuleSpec> modules) {
  configured_modules_ = std::move(modules);
  ConfigureSwerve();
}

void PhysicsSimBackend::SetHardStops(std::vector<HardStop> stops) {
  hard_stops_ = std::move(stops);
  BindHardStops();
}

void PhysicsSimBackend::SetBatteryModel(const BatteryModel& model) {
  battery_model_.nominal_voltage_v =
      std::isfinite(model.nominal_voltage_v)
          ? std::clamp(model.nominal_voltage_v, 0.0,
                       BatteryModel::kMaxSupplyVoltageV)
          : kSimRestingSupplyV;
  battery_model_.internal_resistance_ohm =
      std::isfinite(model.internal_resistance_ohm) &&
              model.internal_resistance_ohm > 0.0
          ? model.internal_resistance_ohm
          : 0.0;
  battery_model_.base_current_a =
      std::isfinite(model.base_current_a) && model.base_current_a > 0.0
          ? model.base_current_a
          : 0.0;
  battery_model_.brownout_voltage_v =
      std::isfinite(model.brownout_voltage_v) && model.brownout_voltage_v >= 0.0
          ? model.brownout_voltage_v
          : 0.0;
  battery_model_.brownout_disables_outputs = model.brownout_disables_outputs;
  battery_model_.brownout_recovery_voltage_v =
      std::isfinite(model.brownout_recovery_voltage_v) &&
              model.brownout_recovery_voltage_v >
                  battery_model_.brownout_voltage_v
          ? model.brownout_recovery_voltage_v
          : battery_model_.brownout_voltage_v +
                BatteryModel::kDefaultBrownoutRecoveryMarginV;
  if (!battery_model_.brownout_disables_outputs) {
    brownout_latched_ = false;
    brownout_neutral_tick_ = false;
  }
  if (!supply_voltage_override_) {
    ApplyRestingBattery();
  } else {
    UpdateBrownout();
  }
}

void PhysicsSimBackend::ClearSupplyVoltageOverride() {
  supply_voltage_override_.reset();
  brownout_neutral_tick_ = false;
  ApplyRestingBattery();
}

void PhysicsSimBackend::SetNoiseModel(const NoiseModel& model) {
  const auto nonneg = [](double v) {
    return std::isfinite(v) && v > 0.0 ? v : 0.0;
  };
  noise_model_.seed = model.seed;
  noise_model_.can_status_jitter_us = model.can_status_jitter_us;
  noise_model_.gyro_rate_noise_radps = nonneg(model.gyro_rate_noise_radps);
  noise_model_.gyro_bias_walk_radps_per_sqrt_s =
      nonneg(model.gyro_bias_walk_radps_per_sqrt_s);
  noise_model_.encoder_position_noise_rot =
      nonneg(model.encoder_position_noise_rot);
  noise_model_.encoder_velocity_noise_rps =
      nonneg(model.encoder_velocity_noise_rps);
  ResetNoiseState();
}

bool PhysicsSimBackend::GetDigitalOutput(uint16_t id) const {
  if (OutputsNeutralizedByBrownout()) return false;
  return SimBackendBase::GetDigitalOutput(id);
}

PwmRequest PhysicsSimBackend::GetPwm(uint16_t id) const {
  if (OutputsNeutralizedByBrownout()) return PwmRequest{.id = id};
  return SimBackendBase::GetPwm(id);
}

LedRequest PhysicsSimBackend::GetLed(uint16_t id) const {
  if (OutputsNeutralizedByBrownout()) return LedRequest{.id = id};
  return SimBackendBase::GetLed(id);
}

void PhysicsSimBackend::SetChassisDynamics(const ChassisDynamics& dynamics) {
  chassis_dynamics_.mass_kg =
      std::isfinite(dynamics.mass_kg) && dynamics.mass_kg > 0.0
          ? dynamics.mass_kg
          : 0.0;
  chassis_dynamics_.moment_of_inertia_kg_m2 =
      std::isfinite(dynamics.moment_of_inertia_kg_m2) &&
              dynamics.moment_of_inertia_kg_m2 > 0.0
          ? dynamics.moment_of_inertia_kg_m2
          : 0.0;
  chassis_dynamics_.traction_coefficient =
      std::isfinite(dynamics.traction_coefficient) &&
              dynamics.traction_coefficient > 0.0
          ? dynamics.traction_coefficient
          : 0.0;
  chassis_dynamics_.cg_height_m =
      std::isfinite(dynamics.cg_height_m) && dynamics.cg_height_m > 0.0
          ? dynamics.cg_height_m
          : 0.0;
}

void PhysicsSimBackend::SetMechanisms(std::vector<MechanismSpec> specs) {
  mechanisms_ = std::move(specs);
  BindMechanisms();
}

bool PhysicsSimBackend::Configure(const Config& config) {
  config_error_.reset();
  if (config.motors.size() > kMaxMotors) {
    config_error_ = ConfigError{
        .device_name = "config",
        .operation = "configure",
        .message = "motor count " + std::to_string(config.motors.size()) +
                   " exceeds kMaxMotors (" + std::to_string(kMaxMotors) + ")"};
    return false;
  }
  config_ = config;
  can_bus_count_ = CanBuses(config_).count;
  for (auto& m : config_.motors) {
    if (const auto it = local_motor_types_.find(m.name.str());
        it != local_motor_types_.end()) {
      m.motor_type.value = it->second;
    }
  }
  BindHomeSwitches();
  BindHardStops();
  BindMechanisms();
  axes_.fill(AxisState{});
  frame_origin_rot_.fill(0.0);
  profiles_.fill(Profile{});
  restart_reads_ = 0;
  gyro_override_ = false;
  gyro_attitude_override_ = false;
  modules_.clear();
  commands_.fill(MotorRequest{});
  applied_volts_.fill(0.0);
  torque_demand_a_.fill(0.0);
  powered_.fill(false);
  drives_.fill(PlantDrive{});
  plant_amperes_.fill(0.0);
  frozen_.fill(false);
  held_.fill(MotorSample{});
  held_at_us_.fill(0);
  held_sensor_.fill(SensorSample{});
  motor_connected_.fill(true);
  sensor_connected_.fill(true);
  sensor_read_at_us_.fill(0);
  led_connected_.fill(true);
  motor_to_sensor_.fill(-1);
  forward_pressed_.fill(false);
  reverse_pressed_.fill(false);
  // The plant's clock runs on through a configuration, as its world does.
  if (plant_ == nullptr) previous_time_.reset();
  owned_.fill(false);
  bound_world_inputs_.clear();
  bound_world_ranges_.clear();
  digital_inputs_.clear();
  digital_outputs_.clear();
  analog_inputs_.clear();
  encoders_.clear();
  canranges_.clear();
  pwm_outputs_.clear();
  leds_.clear();
  pending_resets_.clear();
  restoring_.fill(false);
  supply_voltage_override_.reset();
  explicit_brownout_ = false;
  brownout_latched_ = false;
  brownout_neutral_tick_ = false;
  ApplyRestingBattery();
  yaw_rot_ = 0.0;
  yaw_rate_rps_ = 0.0;
  pitch_rot_ = 0.0;
  roll_rot_ = 0.0;
  truth_ = {.x_m = options_.start_x_m,
            .y_m = options_.start_y_m,
            .yaw_rad = options_.start_yaw_rad};
  chassis_vx_body_mps_ = 0.0;
  chassis_vy_body_mps_ = 0.0;
  chassis_omega_radps_ = 0.0;
  chassis_ax_body_mps2_ = 0.0;
  chassis_ay_body_mps2_ = 0.0;
  gyro_zero_yaw_rad_ = truth_.yaw_rad;
  elapsed_s_ = 0.0;
  ResetNoiseState();
  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    const auto& m = config.motors[i];
    held_[i].id = m.id;
    held_[i].valid = true;
    if (UsesCANcoder(m.feedback)) {
      for (std::size_t s = 0; s < config.sensors.size(); ++s) {
        if (config.sensors[s].id == m.feedback_sensor_id &&
            config.sensors[s].kind == SensorKind::kCANcoder) {
          motor_to_sensor_[i] = static_cast<int>(s);
          break;
        }
      }
    }
  }
  sensor_driver_.fill(-1);
  for (std::size_t s = 0; s < config.sensors.size() && s < kMaxSensors; ++s) {
    if (config.sensors[s].kind != SensorKind::kCANcoder) continue;
    if (const auto driver =
            CANcoderDriver(config.motors, config.sensors[s].id)) {
      sensor_driver_[s] = static_cast<int>(*driver);
    }
  }
  ConfigureSwerve();
  if (plant_ != nullptr) return BindPlant();
  return true;
}

bool PhysicsSimBackend::Apply(std::span<const MotorRequest> commands) {
  if (commands.size() > kMaxMotors) return false;
  commands_.fill(MotorRequest{});
  std::copy(commands.begin(), commands.end(), commands_.begin());
  return true;
}

void PhysicsSimBackend::Neutral() {
  commands_ = {};
  profiles_.fill(Profile{});
  applied_volts_.fill(0.0);
  torque_demand_a_.fill(0.0);
  powered_.fill(false);
  digital_outputs_.clear();
  pwm_outputs_.clear();
  leds_.clear();
  brownout_neutral_tick_ = false;
  if (!supply_voltage_override_) {
    ApplyRestingBattery();
  }
}

void PhysicsSimBackend::Step(double dt_s) {
  if (plant_ == nullptr) {
    if (!std::isfinite(dt_s) || dt_s < 0.0) return;
    StepModels(std::min(dt_s, kMaxManualStepS));
  } else {
    AdvancePlantTime(
        std::isfinite(dt_s) && dt_s > 0.0
            ? static_cast<uint64_t>(std::llround(
                  std::min(dt_s, kMaxPlantStepS) * kMicrosecondsPerSecond))
            : 0);
  }
}

void PhysicsSimBackend::SetDigitalInput(uint16_t id, bool value) {
  digital_inputs_[id] = value;
}

void PhysicsSimBackend::SetForwardLimitPressed(uint16_t motor_id,
                                               bool pressed) {
  if (const int i = MotorIndex(motor_id); i >= 0) forward_pressed_[i] = pressed;
}

void PhysicsSimBackend::SetReverseLimitPressed(uint16_t motor_id,
                                               bool pressed) {
  if (const int i = MotorIndex(motor_id); i >= 0) reverse_pressed_[i] = pressed;
}

void PhysicsSimBackend::SetAnalogInput(uint16_t id, double voltage) {
  analog_inputs_[id] = voltage;
}

void PhysicsSimBackend::SetEncoder(uint16_t id, double position_rot,
                                   double velocity_rps) {
  encoders_[id] = {position_rot, velocity_rps};
}

void PhysicsSimBackend::SimulateDeviceReset(uint16_t id) {
  SimBackendBase::SimulateDeviceReset(id);
  // A TalonFX that resets restarts its rotor position at 0 wherever the
  // mechanism is; a remote CANcoder reseeds from the CANcoder instead.
  if (const int i = MotorIndex(id); i >= 0 && motor_to_sensor_[i] < 0) {
    frame_origin_rot_[i] = MechPosition(static_cast<std::size_t>(i));
  }
}

void PhysicsSimBackend::BeginRestoreAfterReset(std::span<const uint16_t> ids) {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (RestoredWith(config_.motors, i, ids)) restoring_[i] = true;
  }
  for (auto id : ids) {
    const int i = MotorIndex(id);
    if (i >= 0) {
      profiles_[i] = Profile{};
      commands_[i] = MotorRequest{};
      applied_volts_[i] = 0.0;
      powered_[i] = false;
      frozen_[i] = false;
      motor_connected_[i] = true;
      held_[i] = MotorSample{};
      held_[i].id = id;
      held_[i].valid = true;
    }
    for (std::size_t j = 0; j < config_.sensors.size(); ++j) {
      if (config_.sensors[j].id == id) sensor_connected_[j] = true;
    }
    for (std::size_t j = 0; j < config_.leds.size(); ++j) {
      if (config_.leds[j].id == id) led_connected_[j] = true;
    }
  }
}

void PhysicsSimBackend::FreezeFeedback(uint16_t motor_id) {
  if (const int i = MotorIndex(motor_id); i >= 0) frozen_[i] = true;
}

void PhysicsSimBackend::UnfreezeFeedback(uint16_t motor_id) {
  if (const int i = MotorIndex(motor_id); i >= 0) frozen_[i] = false;
}

void PhysicsSimBackend::SetMotorConnected(uint16_t motor_id, bool connected) {
  if (const int i = MotorIndex(motor_id); i >= 0)
    motor_connected_[i] = connected;
}

void PhysicsSimBackend::SetSensorConnected(uint16_t sensor_id, bool connected) {
  for (std::size_t i = 0; i < config_.sensors.size(); ++i) {
    if (config_.sensors[i].id == sensor_id) sensor_connected_[i] = connected;
  }
}

void PhysicsSimBackend::SetLedConnected(uint16_t led_id, bool connected) {
  for (std::size_t i = 0; i < config_.leds.size(); ++i) {
    if (config_.leds[i].id == led_id) led_connected_[i] = connected;
  }
}

void PhysicsSimBackend::SetCanRange(uint16_t sensor_id, double distance_m,
                                    bool detected, double signal_strength,
                                    double std_dev_m) {
  canranges_[sensor_id] = {distance_m, detected, signal_strength, std_dev_m};
}

void PhysicsSimBackend::SetSupplyVoltage(double volts) {
  const double clamped =
      std::isfinite(volts)
          ? std::clamp(volts, 0.0, BatteryModel::kMaxSupplyVoltageV)
          : 0.0;
  supply_voltage_override_ = clamped;
  supply_v_ = clamped;
  brownout_neutral_tick_ = false;
  UpdateBrownout();
}

void PhysicsSimBackend::SetPowerHealth(double battery_v, bool brownout) {
  explicit_brownout_ = brownout;
  SetSupplyVoltage(battery_v);
}

void PhysicsSimBackend::RestartController() {
  axes_.fill(AxisState{});
  frame_origin_rot_.fill(0.0);
  profiles_.fill(Profile{});
  restart_reads_ = 0;
  gyro_override_ = false;
  gyro_attitude_override_ = false;
  commands_.fill(MotorRequest{});
  applied_volts_.fill(0.0);
  torque_demand_a_.fill(0.0);
  powered_.fill(false);
  drives_.fill(PlantDrive{});
  plant_amperes_.fill(0.0);
  frozen_.fill(false);
  restoring_.fill(false);
  motor_connected_.fill(true);
  sensor_connected_.fill(true);
  led_connected_.fill(true);
  explicit_brownout_ = false;
  brownout_latched_ = false;
  brownout_neutral_tick_ = false;
  if (supply_voltage_override_) {
    UpdateBrownout();
  } else {
    ApplyRestingBattery();
  }
  yaw_rot_ = 0.0;
  yaw_rate_rps_ = 0.0;
  pitch_rot_ = 0.0;
  roll_rot_ = 0.0;
  gyro_zero_yaw_rad_ = truth_.yaw_rad;
  elapsed_s_ = 0.0;
  ResetNoiseState();
  truth_.vx_mps = truth_.vy_mps = truth_.vz_mps = 0.0;
  truth_.omega_radps = truth_.wx_radps = truth_.wy_radps = truth_.wz_radps =
      0.0;
  chassis_vx_body_mps_ = 0.0;
  chassis_vy_body_mps_ = 0.0;
  chassis_omega_radps_ = 0.0;
  chassis_ax_body_mps2_ = 0.0;
  chassis_ay_body_mps2_ = 0.0;
  for (auto& module : modules_) module.previous_surface_speed_mps = 0.0;
  if (plant_bound_) {
    SyncFromPlant();
    gyro_zero_yaw_rad_ = truth_.yaw_rad;
  }
}

bool PhysicsSimBackend::TeleportChassis(double x_m, double y_m,
                                        double yaw_rad) {
  return MoveChassis(x_m, y_m, yaw_rad, /*restart_match=*/false);
}

bool PhysicsSimBackend::RestartMatch(double x_m, double y_m, double yaw_rad) {
  return MoveChassis(x_m, y_m, yaw_rad, /*restart_match=*/true);
}

bool PhysicsSimBackend::MoveChassis(double x_m, double y_m, double yaw_rad,
                                    bool restart_match) {
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad)) {
    return false;
  }
  const double prev_yaw_rad = truth_.yaw_rad;
  // Neutralize active motor/output demands before moving or resetting the plant
  // so a same-tick Disable + Reset never steps MuJoCo under prior drive.
  Neutral();
  chassis_vx_body_mps_ = 0.0;
  chassis_vy_body_mps_ = 0.0;
  chassis_omega_radps_ = 0.0;
  chassis_ax_body_mps2_ = 0.0;
  chassis_ay_body_mps2_ = 0.0;
  for (auto& module : modules_) {
    module.previous_surface_speed_mps = 0.0;
    axes_[module.drive].rotor_velocity_rps = 0.0;
    axes_[module.steer].rotor_velocity_rps = 0.0;
  }
  if (restart_match) {
    // Clear stale CAN-jitter caches, reset-shifted rotor origins, frozen
    // feedback, and unbound analytic mechanism axes so pre-reset samples cannot
    // survive past the restart-read window and trigger spurious resets.
    frame_origin_rot_.fill(0.0);
    frozen_.fill(false);
    drives_.fill(PlantDrive{});
    plant_amperes_.fill(0.0);
    held_.fill(MotorSample{});
    held_at_us_.fill(0);
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      held_[i].id = config_.motors[i].id;
      held_[i].valid = true;
      const bool in_module = std::any_of(
          modules_.begin(), modules_.end(),
          [i](const Module& m) { return m.drive == i || m.steer == i; });
      if (!owned_[i] && !in_module) {
        axes_[i] = AxisState{};
      }
    }
    held_sensor_.fill(SensorSample{});
    sensor_read_at_us_.fill(0);
    motor_can_schedule_.fill(CanFrameSchedule{});
    sensor_can_schedule_.fill(CanFrameSchedule{});
    for (BoundWorldRange& w : bound_world_ranges_) w.detected = false;
  }
  if (plant_ != nullptr && plant_bound_ && !plant_failed_ &&
      plant_->chassis().has_value()) {
    const bool moved = restart_match
                           ? plant_->RestartMatch(x_m, y_m, yaw_rad)
                           : plant_->TeleportChassis(x_m, y_m, yaw_rad);
    if (!moved) {
      if (const std::string_view err = plant_->failure(); !err.empty()) {
        plant_failed_ = true;
        plant_bound_ = false;
        plant_failure_ = std::string(err);
      }
      return false;
    }
    SyncFromPlant();
  } else {
    truth_.x_m = x_m;
    truth_.y_m = y_m;
    truth_.yaw_rad = yaw_rad;
    truth_.vx_mps = 0.0;
    truth_.vy_mps = 0.0;
    truth_.vz_mps = 0.0;
    truth_.omega_radps = 0.0;
    truth_.wx_radps = 0.0;
    truth_.wy_radps = 0.0;
    truth_.wz_radps = 0.0;
    truth_.z_m = 0.0;
    truth_.roll_rad = 0.0;
    truth_.pitch_rad = 0.0;
  }
  // The mechanisms jump back in the frames their encoders already have.
  constexpr int kReadsUntilPhysical = 2;
  if (restart_match) restart_reads_ = kReadsUntilPhysical;
  // Keep reported Pigeon2 yaw continuous across instantaneous sim staging so a
  // concurrent PoseSeed locks onto the exact target heading regardless of the
  // 5 ms tick alignment, while zeroing angular velocity and refreshing tilt.
  gyro_zero_yaw_rad_ += truth_.yaw_rad - prev_yaw_rad;
  if (!gyro_override_) {
    yaw_rate_rps_ = 0.0;
  }
  if (!gyro_attitude_override_) {
    pitch_rot_ = truth_.pitch_rad / kTwoPiRad;
    roll_rot_ = truth_.roll_rad / kTwoPiRad;
  }
  return true;
}

void PhysicsSimBackend::SetChassisYawRate(double yaw_rate_rps) {
  gyro_override_ = true;
  yaw_rate_rps_ = yaw_rate_rps;
}

void PhysicsSimBackend::SetGyro(double yaw_rot, double yaw_rate_rps) {
  SetChassisYawRate(yaw_rate_rps);
  yaw_rot_ = yaw_rot;
}

void PhysicsSimBackend::SetGyroAttitude(double pitch_rot, double roll_rot) {
  gyro_attitude_override_ = true;
  pitch_rot_ = pitch_rot;
  roll_rot_ = roll_rot;
}

void PhysicsSimBackend::SetSwerveModuleGeometry(uint16_t drive_id,
                                                uint16_t steer_id, double x_m,
                                                double y_m) {
  const int drive = MotorIndex(drive_id);
  const int steer = MotorIndex(steer_id);
  if (drive < 0 || steer < 0 || drive == steer || !std::isfinite(x_m) ||
      !std::isfinite(y_m) || (x_m == 0.0 && y_m == 0.0)) {
    return;
  }
  for (auto& module : modules_) {
    if (module.drive == static_cast<std::size_t>(drive)) {
      module = {static_cast<std::size_t>(drive),
                static_cast<std::size_t>(steer), x_m, y_m};
      return;
    }
  }
  modules_.push_back({static_cast<std::size_t>(drive),
                      static_cast<std::size_t>(steer), x_m, y_m});
}

double PhysicsSimBackend::applied_voltage(std::size_t motor_index) const {
  return motor_index < applied_volts_.size() ? applied_volts_[motor_index]
                                             : 0.0;
}

void PhysicsSimBackend::ConfigureSwerve() {
  modules_.clear();
  if (!configured_modules_.empty()) {
    for (const auto& spec : configured_modules_) {
      if (!std::isfinite(spec.x_m) || !std::isfinite(spec.y_m) ||
          (spec.x_m == 0.0 && spec.y_m == 0.0)) {
        continue;
      }
      std::optional<std::size_t> drive;
      std::optional<std::size_t> steer;
      for (std::size_t i = 0; i < config_.motors.size(); ++i) {
        if (config_.motors[i].name == spec.drive) drive = i;
        if (config_.motors[i].name == spec.steer) steer = i;
      }
      if (!drive || !steer) continue;
      const std::size_t drive_idx = *drive;
      const std::size_t steer_idx = *steer;
      if (drive_idx == steer_idx) continue;
      bool duplicate = false;
      for (const auto& existing : modules_) {
        if (existing.drive == drive_idx || existing.steer == steer_idx ||
            existing.drive == steer_idx || existing.steer == drive_idx) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        modules_.push_back({drive_idx, steer_idx, spec.x_m, spec.y_m});
      }
    }
    return;
  }
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& name = config_.motors[i].name;
    if (!name.ends_with(kDriveSuffix)) continue;
    const auto prefix = name.substr(0, name.size() - kDriveSuffix.size());
    for (std::size_t j = 0; j < config_.motors.size(); ++j) {
      if (config_.motors[j].name != prefix + std::string(kSteerSuffix)) {
        continue;
      }
      // Conventional module names locate the wheel in the robot frame:
      // +x forward, +y left. Unknown locations cannot determine rotation.
      const double x = prefix.find("front") != std::string::npos
                           ? kDefaultSwerveOffsetM
                       : prefix.find("back") != std::string::npos ||
                               prefix.find("rear") != std::string::npos
                           ? -kDefaultSwerveOffsetM
                           : 0.0;
      const double y =
          prefix.find("left") != std::string::npos    ? kDefaultSwerveOffsetM
          : prefix.find("right") != std::string::npos ? -kDefaultSwerveOffsetM
                                                      : 0.0;
      if (x != 0.0 || y != 0.0) modules_.push_back({i, j, x, y});
    }
  }
}

void PhysicsSimBackend::BindHomeSwitches() {
  bound_home_switches_.clear();
  bound_home_switches_.reserve(home_switches_.size());
  for (const HomeSwitch& s : home_switches_) {
    std::optional<std::size_t> input;
    std::optional<std::size_t> motor;
    for (std::size_t i = 0; i < config_.digital_inputs.size(); ++i) {
      if (config_.digital_inputs[i].name == s.input) input = i;
    }
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (config_.motors[i].name == s.motor) motor = i;
    }
    if (input && motor) {
      bound_home_switches_.push_back(
          {*input, *motor, s.closed_at_rot, s.closed_above, s.closed_reads});
    }
  }
}

void PhysicsSimBackend::BindHardStops() {
  bound_hard_stops_.fill(BoundHardStop{});
  for (const HardStop& s : hard_stops_) {
    if (!s.min_rot && !s.max_rot) continue;
    if (s.min_rot && !std::isfinite(*s.min_rot)) continue;
    if (s.max_rot && !std::isfinite(*s.max_rot)) continue;
    if (s.min_rot && s.max_rot && !(*s.min_rot < *s.max_rot)) continue;
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (config_.motors[i].name == s.motor) {
        if (config_.motors[i].master_id == 0) {
          bound_hard_stops_[i] = {s.min_rot, s.max_rot};
        }
        break;
      }
    }
  }
}

void PhysicsSimBackend::BindMechanisms() {
  bound_mechanisms_.fill(BoundMechanism{});
  for (const MechanismSpec& spec : mechanisms_) {
    if (spec.motor.empty() || !std::isfinite(spec.inertia_kg_m2) ||
        spec.inertia_kg_m2 <= 0.0) {
      continue;
    }
    const double viscous = std::isfinite(spec.viscous_damping_nm_per_radps) &&
                                   spec.viscous_damping_nm_per_radps > 0.0
                               ? spec.viscous_damping_nm_per_radps
                               : 0.0;
    const double static_fric =
        std::isfinite(spec.static_friction_nm) && spec.static_friction_nm > 0.0
            ? spec.static_friction_nm
            : 0.0;
    for (std::size_t i = 0; i < config_.motors.size(); ++i) {
      if (config_.motors[i].name == spec.motor) {
        if (config_.motors[i].master_id == 0) {
          bound_mechanisms_[i] = {true, spec.inertia_kg_m2, spec.load, viscous,
                                  static_fric};
        }
        break;
      }
    }
  }
}

int PhysicsSimBackend::MotorIndex(uint16_t id) const {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].id == id) return static_cast<int>(i);
  }
  return -1;
}

int PhysicsSimBackend::MotorIndexByName(std::string_view name) const {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

// Resolves motor i to its root master along any follower chain, returning
// the root index and cumulative oppose_master sign (+1 aligned, -1 opposed).
// Returns {i, +1.0} for an independent motor or on a missing master / cycle.
std::pair<std::size_t, double> PhysicsSimBackend::ResolveRootMaster(
    std::size_t i) const {
  std::size_t cur = i;
  double oppose_sign = 1.0;
  for (std::size_t hop = 0; hop < config_.motors.size(); ++hop) {
    const auto& m = config_.motors[cur];
    if (m.master_id == 0) return {cur, oppose_sign};
    const int master = MotorIndex(m.master_id);
    if (master < 0) return {i, 1.0};
    if (m.oppose_master) oppose_sign = -oppose_sign;
    cur = static_cast<std::size_t>(master);
  }
  return {i, 1.0};
}

double PhysicsSimBackend::RotorToSensorOf(const MotorConfig& m) {
  const double ratio = m.rotor_to_sensor_ratio;
  return std::isfinite(ratio) && ratio > 0.0 ? ratio : 1.0;
}

double PhysicsSimBackend::SensorToMechanismOf(const MotorConfig& m) {
  const double ratio = m.sensor_to_mechanism_ratio;
  return std::isfinite(ratio) && ratio > 0.0 ? ratio : 1.0;
}

double PhysicsSimBackend::GearOf(const MotorConfig& m) {
  const double gear = RotorToSensorOf(m) * SensorToMechanismOf(m);
  return std::isfinite(gear) && gear > 0.0 ? gear : 1.0;
}

double PhysicsSimBackend::RotorToSensor(std::size_t i) const {
  return RotorToSensorOf(config_.motors[i]);
}

double PhysicsSimBackend::SensorToMechanism(std::size_t i) const {
  return SensorToMechanismOf(config_.motors[i]);
}

double PhysicsSimBackend::Gear(std::size_t i) const {
  return GearOf(config_.motors[i]);
}

}  // namespace talos::hardware::sim
