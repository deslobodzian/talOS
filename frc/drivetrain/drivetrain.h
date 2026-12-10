#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/kinematics/geometry.h"
#include "frc/kinematics/swerve.h"
#include "geometry/geometry_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/geometry/so2.h"
#include "talOS/node/node.h"

namespace drivetrain {

// Shared-memory slot contracts for /drivetrain/state and the chassis target
// lanes. These structs cross every chassis topic on the robot, so a layout
// change is a new contract (whole-bundle rollback), never a silent edit.
static_assert(sizeof(ChassisTarget) == 24, "ChassisTarget wire layout changed");
static_assert(sizeof(DrivetrainState) == 112,
              "DrivetrainState wire layout changed");

// Swerve drive: turns the selected chassis target lane into a drive velocity
// and a steer position per module, and reports, every tick, the chassis
// motion and module positions the modules measure together with the robot
// heading, each with a validity flag.
class Drivetrain {
 public:
  explicit Drivetrain(talos::Node& node)
      : node_{node},
        link_{node.extension<talos::HardwareLink>()},
        geometry_{LoadSwerveGeometry(node)},
        kinematics_{geometry_},
        gyro_{node, "drivetrain_imu"},
        // WPILib/ideal sims report a permanently zero Pigeon yaw, so --sim
        // defaults to module-integrated heading. robot_physics_sim.toml sets
        // this false to use the physics gateway's modeled Pigeon (and drift).
        integrate_heading_{
            node.param<bool>("integrate_heading", node.simulation())},
        max_linear_accel_mps2_{AccelLimit(node, "max_linear_accel_mps2")},
        max_angular_accel_radps2_{AccelLimit(node, "max_angular_accel_radps2")},
        status_{node.subscribe<bridge::BridgeStatus>(bridge::topics::kStatus)},
        target_{node},
        state_{node.publish<DrivetrainState>(topics::kState)} {
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      drive_[i] = talos::Motor{node, geometry_.modules[i].drive};
      steer_[i] = talos::Motor{node, geometry_.modules[i].steer};
      encoder_[i] = talos::CANcoder{node, geometry_.modules[i].encoder};
      // A wheel step faster than four times its drive limit is a restarted
      // count, never travel.
      drive_anchor_[i].max_rate = 4.0 * geometry_.modules[i].max_drive_rps;
    }
  }

  void update() {
    // Acquisition times, not packet assembly time, describe the measurements.
    // Timing validity never changes the existing connectivity/target drive
    // gate.
    const auto now = node_.now();
    MeasurementTimes module_times{now};
    if (status_.fresh())
      reset_count_ = status_.value().gateway_device_reset_count();
    unsigned live_mask = 0;
    std::array<ModuleState, kModuleCount> measured{};
    const double period_s =
        std::chrono::duration<double>{node_.period()}.count();
    std::array<double, kModuleCount> steer_rps{};
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      const double coupling = geometry_.modules[i].drive_per_steer_rot;
      if (coupling != 0.0 && steer_[i].connected())
        steer_turns_[i].Observe(steer_[i].position());
      const bool drive_valid = drive_[i].connected();
      // The count published is the wheel's own: the steering's part of the
      // drive count is removed before the anchor. A coupled module's count
      // is therefore a step of both devices, judged only on a tick where
      // both report: while its steer is silent the count is held, so a
      // silence too long to bridge drops the drive's part and the
      // steering's together, whichever device returns first. A steer
      // silence over that bound drops the drive's travel made during it.
      if (drive_valid && (coupling == 0.0 || steer_[i].connected())) {
        // Without an acquisition time (before the clock mapping converges),
        // gaps count in tick time.
        const auto time = drive_[i].position_time();
        drive_position_[i] = drive_anchor_[i].Publish(
            WheelFromDrive(drive_[i].position(), steer_turns_[i].turns,
                           coupling),
            drive_position_[i], time ? time->nanos() : now.nanos(),
            reset_count_, period_s);
      }
      if (!drive_valid || !steer_[i].connected() || !encoder_[i].connected())
        continue;
      live_mask |= 1U << i;
      steer_rps[i] = coupling != 0.0 ? steer_[i].velocity() : 0.0;
      measured[i] = {
          WheelFromDrive(drive_[i].velocity(), steer_rps[i], coupling),
          steer_[i].position()};
      module_times.add(drive_[i].position_time());
      module_times.add(drive_[i].velocity_time());
      module_times.add(steer_[i].position_time());
      // A coupled wheel speed is also a steer speed.
      if (coupling != 0.0) module_times.add(steer_[i].velocity_time());
      modules_[i] = geometry::SwerveModulePosition{
          WheelTravel(drive_position_[i], geometry_.modules[i].wheel_radius_m),
          ToRadians(measured[i].steer_rot)};
    }
    const bool connected = live_mask == 15;
    const bool can_drive = kinematics_.UsableSubset(live_mask);
    const bool modules_valid = connected && module_times.valid();

    ChassisSpeeds speeds{};
    if (can_drive) speeds = kinematics_.ToChassisSpeeds(measured, live_mask);

    // yaw_rad_ keeps the last valid heading while the source is missing.
    bool yaw_valid = false;
    if (integrate_heading_) {
      if (modules_valid) {
        const double dt_s =
            std::chrono::duration<double>{node_.period()}.count();
        {
          const auto sample_ns =
              static_cast<std::uint64_t>(module_times.oldest_ns);
          if (sample_ns > last_integrated_sample_ns_) {
            const double elapsed_s =
                last_integrated_sample_ns_ == 0
                    ? dt_s
                    : std::min(static_cast<double>(sample_ns -
                                                   last_integrated_sample_ns_) *
                                   1e-9,
                               dt_s * 4.0);
            yaw_rad_ += speeds.omega_radps * elapsed_s;
            last_integrated_sample_ns_ = sample_ns;
          }
        }
        yaw_valid = true;
      } else {
        last_integrated_sample_ns_ = 0;
        // Preserve the ideal-sim heading accumulated during clock convergence,
        // but never integrate measurements rejected for their signal ages.
        if (connected && !link_.sample_time())
          yaw_rad_ += speeds.omega_radps * period_s;
      }
    } else {
      MeasurementTimes yaw_times{now};
      yaw_times.add(gyro_.yaw_time());
      bool valid = yaw_times.valid();
      // One timestamp serves both products. Prefer the module solution when
      // independently usable yaw is too far from any module acquisition.
      if (valid && modules_valid) {
        valid = std::max(module_times.newest_ns, yaw_times.newest_ns) -
                    std::min(module_times.oldest_ns, yaw_times.oldest_ns) <=
                kMaxMeasurementSkewNs;
      }
      if (valid) {
        yaw_rad_ =
            yaw_anchor_.Publish(ToRadians(gyro_.yaw()), yaw_rad_,
                                yaw_times.oldest_ns, reset_count_, period_s);
        yaw_valid = true;
        if (!modules_valid || yaw_times.oldest_ns < module_times.oldest_ns)
          module_times.oldest_ns = yaw_times.oldest_ns;
      }
    }

    const ChassisTarget* target = target_.get();
    const bool valid_target =
        can_drive && target != nullptr && std::isfinite(target->vx_mps()) &&
        std::isfinite(target->vy_mps()) && std::isfinite(target->omega_radps());
    if (!valid_target) commanded_speeds_ = {0.0, 0.0, 0.0};
    // The linear limit applies in the field frame: a constant field velocity
    // while rotating is a robot-frame vector turning at omega, which a
    // robot-frame limit would chase at v * omega and so collapse. The last
    // command is re-expressed in this tick's robot frame by the heading change
    // since the previous tick; limiting the difference there equals limiting
    // it in the field frame. Without a valid heading on both ticks the change
    // is taken as zero: the limit falls back to the robot frame (translation
    // lags while rotating) rather than trusting a held or jumping heading.
    const double heading_change_rad =
        yaw_valid && previous_yaw_valid_ ? yaw_rad_ - previous_yaw_rad_ : 0.0;
    previous_yaw_valid_ = yaw_valid;
    previous_yaw_rad_ = yaw_rad_;
    if (valid_target) {
      const double cos_change = std::cos(heading_change_rad);
      const double sin_change = std::sin(heading_change_rad);
      const double vx = commanded_speeds_.vx_mps;
      const double vy = commanded_speeds_.vy_mps;
      ChassisSpeeds next{cos_change * vx + sin_change * vy,
                         -sin_change * vx + cos_change * vy,
                         commanded_speeds_.omega_radps};
      double dx = target->vx_mps() - next.vx_mps;
      double dy = target->vy_mps() - next.vy_mps;
      bool slew_valid = std::isfinite(dx) && std::isfinite(dy);
      if (slew_valid && std::isfinite(max_linear_accel_mps2_) &&
          max_linear_accel_mps2_ > 0.0 && period_s > 0.0) {
        const double delta = std::hypot(dx, dy);
        const double limit = max_linear_accel_mps2_ * period_s;
        if (!std::isfinite(delta)) {
          slew_valid = false;
        } else if (delta > limit) {
          dx *= limit / delta;
          dy *= limit / delta;
        }
      }
      double domega = target->omega_radps() - next.omega_radps;
      slew_valid = slew_valid && std::isfinite(domega);
      if (slew_valid && std::isfinite(max_angular_accel_radps2_) &&
          max_angular_accel_radps2_ > 0.0 && period_s > 0.0) {
        const double limit = max_angular_accel_radps2_ * period_s;
        domega = std::clamp(domega, -limit, limit);
      }
      next.vx_mps += dx;
      next.vy_mps += dy;
      next.omega_radps += domega;
      const std::optional<std::array<ModuleState, kModuleCount>> setpoints =
          slew_valid && std::isfinite(next.vx_mps) &&
                  std::isfinite(next.vy_mps) && std::isfinite(next.omega_radps)
              ? kinematics_.ToModuleStates(next, measured, period_s, live_mask)
              : std::nullopt;
      if (setpoints) {
        commanded_speeds_ = next;
        const auto& states = *setpoints;
        for (std::size_t i = 0; i < kModuleCount; ++i) {
          if ((live_mask & (1U << i)) == 0) continue;
          // The steering's part, at the measured steer speed: a wheel held
          // at zero ground speed while its module steers still turns its
          // drive.
          drive_[i].set_velocity(
              DriveFromWheel(states[i].drive_rps, steer_rps[i],
                             geometry_.modules[i].drive_per_steer_rot));
          steer_[i].set_position(states[i].steer_rot);
        }
      } else {
        commanded_speeds_ = {0.0, 0.0, 0.0};
      }
    }  // anything not set goes out neutral

    const auto sample_ns =
        modules_valid || yaw_valid
            ? static_cast<std::uint64_t>(module_times.oldest_ns)
            : 0;
    state_.send(DrivetrainState{
        sample_ns, talos::robot_enabled(node_), modules_valid, yaw_valid,
        speeds.vx_mps, speeds.vy_mps, speeds.omega_radps, yaw_rad_, modules_[0],
        modules_[1], modules_[2], modules_[3]});
  }

 private:
  // An acceleration limit, finite and >= 0; 0 (the default) is no limit. A
  // negative or non-finite value fails construction naming the key, rather
  // than reading as no limit in update().
  static double AccelLimit(const talos::Node& node, const char* key) {
    const double value = node.param<double>(key, 0.0);
    if (!std::isfinite(value) || value < 0) {
      const std::string name{node.name()};
      throw std::invalid_argument(name + ": parameter '" + key +
                                  "' must be finite and >= 0 (0 is no "
                                  "limit) in [subsystems." +
                                  name + "]");
    }
    return value;
  }

  // Ten control ticks of age and four of skew (at the usual 5 ms period)
  // bound the error from publishing asynchronous values without extrapolation.
  static constexpr std::int64_t kMaxMeasurementAgeNs = 50'000'000;
  static constexpr std::int64_t kMaxMeasurementSkewNs = 20'000'000;
  // A faster yaw step is a restarted Pigeon count, never rotation.
  static constexpr double kMaxYawRateRadps = 25.0;
  // A step across a longer feedback gap re-anchors: the device may have
  // restarted its count meanwhile, and its reset can reach /hw/status after
  // its first new sample.
  static constexpr std::int64_t kMaxBridgedGapNs = 100'000'000;

  struct MeasurementTimes {
    explicit MeasurementTimes(talos::Time now)
        : now_ns{now.nanos()}, oldest_ns{now_ns} {}

    void add(std::optional<talos::Time> time) {
      if (!time || time->nanos() <= 0 || time->nanos() > now_ns ||
          now_ns - time->nanos() > kMaxMeasurementAgeNs) {
        known = false;
        return;
      }
      oldest_ns = std::min(oldest_ns, time->nanos());
      newest_ns = std::max(newest_ns, time->nanos());
    }

    bool valid() const {
      return known && newest_ns > 0 &&
             newest_ns - oldest_ns <= kMaxMeasurementSkewNs;
    }

    std::int64_t now_ns;
    std::int64_t oldest_ns;
    std::int64_t newest_ns{0};
    bool known{true};
  };

  // Publishes a device count as one continuous value. A sample's step from
  // the last published value is motion, across feedback gaps too, unless the
  // count may have restarted: a device reset reported since the previous
  // sample, more than kMaxBridgedGapNs of acquisition time since it, or a
  // step faster than max_rate per second over that time plus margin_s. Such
  // a sample re-anchors the count to the last published value instead.
  struct Anchor {
    double Publish(double raw, double last, std::int64_t sample_ns,
                   std::uint32_t reset_count, double margin_s) {
      double step = raw + offset - last;
      if (wrapped) step = talos::geometry::WrapAngle(step);
      const std::int64_t gap_ns = sample_ns - previous_ns;
      const double gap_s =
          static_cast<double>(std::max<std::int64_t>(gap_ns, 0)) * 1e-9;
      if (seen && (reset_count != resets || gap_ns > kMaxBridgedGapNs ||
                   std::abs(step) > max_rate * (gap_s + margin_s)))
        offset = last - raw;
      seen = true;
      previous_ns = sample_ns;
      resets = reset_count;
      return raw + offset;
    }

    double max_rate{0};   // count units per second
    bool wrapped{false};  // radians: steps are judged modulo a turn
    double offset{0};
    std::int64_t previous_ns{0};
    std::uint32_t resets{0};
    bool seen{false};
  };

  // A module's steering as one continuous count of rotations from its first
  // reading, for the coupling: each reading's step is taken the short way
  // round (modulo a rotation), so an azimuth that wraps is never a turn of
  // steering. A module cannot steer half a rotation between two readings.
  struct SteerTurns {
    void Observe(double rot) {
      if (!std::isfinite(rot)) return;
      if (seen) turns += std::remainder(rot - last, 1.0);
      last = rot;
      seen = true;
    }
    double turns{0};
    double last{0};
    bool seen{false};
  };

  talos::Node& node_;
  talos::HardwareLink& link_;
  SwerveGeometry geometry_;
  SwerveKinematics kinematics_;
  std::array<talos::Motor, kModuleCount> drive_;
  std::array<talos::Motor, kModuleCount> steer_;
  std::array<talos::CANcoder, kModuleCount> encoder_;
  std::array<double, kModuleCount> drive_position_{};
  std::array<Anchor, kModuleCount> drive_anchor_{};
  std::array<SteerTurns, kModuleCount> steer_turns_{};
  std::uint32_t reset_count_{0};
  Anchor yaw_anchor_{.max_rate = kMaxYawRateRadps, .wrapped = true};
  talos::Gyro gyro_;
  bool integrate_heading_;
  double max_linear_accel_mps2_;
  double max_angular_accel_radps2_;
  talos::Subscription<bridge::BridgeStatus> status_;
  // Robot-frame chassis command after the acceleration limits.
  ChassisSpeeds commanded_speeds_{0.0, 0.0, 0.0};
  double yaw_rad_ = 0;
  // Heading of the previous tick, for re-expressing commanded_speeds_.
  double previous_yaw_rad_ = 0;
  bool previous_yaw_valid_{false};
  std::uint64_t last_integrated_sample_ns_{0};
  std::array<geometry::SwerveModulePosition, kModuleCount> modules_{};
  talos::Target<ChassisTarget> target_;
  talos::Publisher<DrivetrainState> state_;
};

}  // namespace drivetrain
