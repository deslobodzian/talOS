#include "frc/drivetrain/swerve_drivetrain.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

#include "bridge/topics.h"

namespace drivetrain {

namespace {

void AddTime(MeasurementWindow& window, std::optional<talos::Time> time) {
  window.Add(time ? std::optional<std::int64_t>{time->nanos()} : std::nullopt);
}

}  // namespace

double SwerveDrivetrain::AccelLimit(const talos::Node& node, const char* key) {
  const double value = node.param<double>(key, 0.0);
  if (!std::isfinite(value) || value < 0.0) {
    const std::string name{node.name()};
    throw std::invalid_argument(name + ": parameter '" + key +
                                "' must be finite and >= 0 (0 is no "
                                "limit) in [subsystems." +
                                name + "]");
  }
  return value;
}

SwerveDrivetrain::SwerveDrivetrain(talos::Node& node,
                                   const SwerveDrivetrainOptions& options)
    : node_{node},
      link_{node.extension<talos::HardwareLink>()},
      geometry_{LoadSwerveGeometry(node)},
      kinematics_{geometry_},
      gyro_{node, options.gyro_name},
      // WPILib/ideal sims report a permanently zero Pigeon yaw, so --sim
      // defaults to module-integrated heading. robot_physics_sim.toml sets
      // this false to use the physics gateway's modeled Pigeon (and drift).
      integrate_heading_{
          node.param<bool>("integrate_heading", node.simulation())},
      slew_{AccelLimit(node, "max_linear_accel_mps2"),
            AccelLimit(node, "max_angular_accel_radps2")},
      status_{node.subscribe<bridge::BridgeStatus>(bridge::topics::kStatus)} {
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    drive_[i] = talos::Motor{node, geometry_.modules[i].drive};
    steer_[i] = talos::Motor{node, geometry_.modules[i].steer};
    encoder_[i] = talos::CANcoder{node, geometry_.modules[i].encoder};
    drive_anchor_[i].max_rate =
        kDriveAnchorRateFactor * geometry_.modules[i].max_drive_rps;
  }
}

const DrivetrainState& SwerveDrivetrain::Sample() {
  // If the previous tick did not run Drive(), never resume a stale ramp.
  if (!drove_this_tick_) slew_.Reset();
  drove_this_tick_ = false;

  // Acquisition times, not packet assembly time, describe the measurements.
  // Timing validity never changes the existing connectivity/target drive gate.
  const auto now = node_.now();
  MeasurementWindow module_times{now.nanos()};
  if (status_.fresh()) {
    reset_count_ = status_.value().gateway_device_reset_count();
  }

  live_mask_ = 0;
  measured_ = {};
  steer_rps_ = {};
  period_s_ = std::chrono::duration<double>{node_.period()}.count();

  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double coupling = geometry_.modules[i].drive_per_steer_rot;
    if (coupling != 0.0 && steer_[i].connected()) {
      steer_turns_[i].Observe(steer_[i].position());
    }
    const bool drive_valid = drive_[i].connected();
    // The count published is the wheel's own: the steering's part of the drive
    // count is removed before the anchor. A coupled module's count moves only
    // on ticks where both drive and steer report, so a silence longer than the
    // bridge bound drops both parts together.
    if (drive_valid && (coupling == 0.0 || steer_[i].connected())) {
      // Without an acquisition time (before the clock mapping converges), gaps
      // count in tick time.
      const auto time = drive_[i].position_time();
      drive_position_[i] = drive_anchor_[i].Publish(
          WheelFromDrive(drive_[i].position(), steer_turns_[i].turns, coupling),
          drive_position_[i], time ? time->nanos() : now.nanos(), reset_count_,
          period_s_);
    }
    if (!drive_valid || !steer_[i].connected() || !encoder_[i].connected()) {
      continue;
    }
    live_mask_ |= 1U << i;
    steer_rps_[i] = coupling != 0.0 ? steer_[i].velocity() : 0.0;
    measured_[i] = {
        WheelFromDrive(drive_[i].velocity(), steer_rps_[i], coupling),
        steer_[i].position()};
    AddTime(module_times, drive_[i].position_time());
    AddTime(module_times, drive_[i].velocity_time());
    AddTime(module_times, steer_[i].position_time());
    // A coupled wheel speed is also a steer speed.
    if (coupling != 0.0) AddTime(module_times, steer_[i].velocity_time());
    modules_[i] = geometry::SwerveModulePosition{
        WheelTravel(drive_position_[i], geometry_.modules[i].wheel_radius_m),
        ToRadians(measured_[i].steer_rot)};
  }

  const bool connected = live_mask_ == kAllModulesMask;
  can_drive_ = kinematics_.UsableSubset(live_mask_);
  modules_valid_ = connected && module_times.Valid();

  ChassisSpeeds speeds{};
  if (can_drive_) speeds = kinematics_.ToChassisSpeeds(measured_, live_mask_);

  // yaw_rad_ keeps the last valid heading while the source is missing.
  yaw_valid_ = false;
  if (integrate_heading_) {
    if (modules_valid_) {
      const auto sample_ns = static_cast<std::uint64_t>(module_times.oldest_ns);
      if (sample_ns > last_integrated_sample_ns_) {
        const double elapsed_s =
            last_integrated_sample_ns_ == 0
                ? period_s_
                : std::min(static_cast<double>(sample_ns -
                                               last_integrated_sample_ns_) *
                               kSecondsPerNs,
                           period_s_ * kMaxIntegratedStepPeriods);
        yaw_rad_ += speeds.omega_radps * elapsed_s;
        last_integrated_sample_ns_ = sample_ns;
      }
      yaw_valid_ = true;
    } else {
      last_integrated_sample_ns_ = 0;
      // Preserve the ideal-sim heading accumulated during clock convergence,
      // but never integrate measurements rejected for their signal ages.
      if (connected && !link_.sample_time()) {
        yaw_rad_ += speeds.omega_radps * period_s_;
      }
    }
  } else {
    MeasurementWindow yaw_times{now.nanos()};
    AddTime(yaw_times, gyro_.yaw_time());
    bool valid = yaw_times.Valid();
    // One timestamp serves both products. Prefer the module solution when
    // independently usable yaw is too far from any module acquisition.
    if (valid && modules_valid_) {
      valid = std::max(module_times.newest_ns, yaw_times.newest_ns) -
                  std::min(module_times.oldest_ns, yaw_times.oldest_ns) <=
              kDefaultMaxMeasurementSkewNs;
    }
    if (valid) {
      yaw_rad_ =
          yaw_anchor_.Publish(ToRadians(gyro_.yaw()), yaw_rad_,
                              yaw_times.oldest_ns, reset_count_, period_s_);
      yaw_valid_ = true;
      if (!modules_valid_ || yaw_times.oldest_ns < module_times.oldest_ns) {
        module_times.oldest_ns = yaw_times.oldest_ns;
      }
    }
  }

  heading_change_rad_ =
      yaw_valid_ && previous_yaw_valid_ ? yaw_rad_ - previous_yaw_rad_ : 0.0;
  previous_yaw_valid_ = yaw_valid_;
  previous_yaw_rad_ = yaw_rad_;

  const auto sample_ns =
      modules_valid_ || yaw_valid_
          ? static_cast<std::uint64_t>(module_times.oldest_ns)
          : 0;
  state_ = DrivetrainState{sample_ns,          talos::robot_enabled(node_),
                           modules_valid_,     yaw_valid_,
                           speeds.vx_mps,      speeds.vy_mps,
                           speeds.omega_radps, yaw_rad_,
                           modules_[0],        modules_[1],
                           modules_[2],        modules_[3]};
  return state_;
}

world::ChassisAttitude SwerveDrivetrain::SampleAttitude() const noexcept {
  const std::int64_t raw_ns = gyro_.yaw_time().value_or(node_.now()).nanos();
  const std::uint64_t sample_ns =
      raw_ns > 0 ? static_cast<std::uint64_t>(raw_ns) : 0;
  if (!gyro_.connected()) {
    return world::ChassisAttitude{sample_ns, 0.0, 0.0, false};
  }
  const double roll_rad = ToRadians(gyro_.roll());
  const double pitch_rad = ToRadians(gyro_.pitch());
  if (!std::isfinite(roll_rad) || !std::isfinite(pitch_rad)) {
    return world::ChassisAttitude{sample_ns, 0.0, 0.0, false};
  }
  return world::ChassisAttitude{sample_ns, roll_rad, pitch_rad, true};
}

void SwerveDrivetrain::Drive(const ChassisTarget& target) {
  Drive(ChassisSpeeds{target.vx_mps(), target.vy_mps(), target.omega_radps()});
}

void SwerveDrivetrain::Drive(const ChassisSpeeds& target) {
  if (!can_drive_ || !std::isfinite(target.vx_mps) ||
      !std::isfinite(target.vy_mps) || !std::isfinite(target.omega_radps)) {
    Stop();
    return;
  }
  const std::optional<ChassisSpeeds> next =
      slew_.Preview(target, heading_change_rad_, period_s_);
  if (!next) {
    Stop();
    return;
  }
  const std::optional<std::array<ModuleState, kModuleCount>> setpoints =
      kinematics_.ToModuleStates(*next, measured_, period_s_, live_mask_);
  if (!setpoints) {
    Stop();
    return;
  }
  slew_.Commit(*next);
  drove_this_tick_ = true;
  const auto& states = *setpoints;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    if ((live_mask_ & (1U << i)) == 0) continue;
    // The steering's part, at the measured steer speed: a wheel held at zero
    // ground speed while its module steers still turns its drive.
    drive_[i].set_velocity(
        DriveFromWheel(states[i].drive_rps, steer_rps_[i],
                       geometry_.modules[i].drive_per_steer_rot));
    steer_[i].set_position(states[i].steer_rot);
  }
}

void SwerveDrivetrain::LockX() {
  Stop();
  if (!can_drive_) return;
  std::array<ModuleState, kModuleCount> lock_states{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    if ((live_mask_ & (1U << i)) == 0) continue;
    if (!std::isfinite(measured_[i].steer_rot)) return;
    const auto& module = geometry_.modules[i];
    const double radial_rad = std::atan2(module.y_m, module.x_m);
    const auto setpoint = OptimizeSwerveModule(
        0.0, radial_rad, ToRadians(measured_[i].steer_rot));
    lock_states[i] = {
        0.0, measured_[i].steer_rot + ToRotations(setpoint.steer_delta_rad)};
  }
  SetModuleStates(lock_states);
}

void SwerveDrivetrain::SetModuleStates(
    const std::array<ModuleState, kModuleCount>& states) {
  Stop();
  if (live_mask_ == 0) return;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    if ((live_mask_ & (1U << i)) == 0) continue;
    if (!std::isfinite(states[i].drive_rps) ||
        !std::isfinite(states[i].steer_rot)) {
      return;
    }
  }
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    if ((live_mask_ & (1U << i)) == 0) continue;
    drive_[i].set_velocity(
        DriveFromWheel(states[i].drive_rps, steer_rps_[i],
                       geometry_.modules[i].drive_per_steer_rot));
    steer_[i].set_position(states[i].steer_rot);
  }
}

void SwerveDrivetrain::Stop() {
  slew_.Reset();
  drove_this_tick_ = false;
}

}  // namespace drivetrain
