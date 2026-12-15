#pragma once

// drivetrain::SwerveDrivetrain: reusable four-module swerve component built on
// talOS/devices and frc/kinematics (same composition pattern as
// talos::mechanisms::PositionMechanism — owns hardware and kinematics, never
// owns a talos::Target or publishes topics itself).
//
// Example robot node:
//
//   class Drivetrain {
//    public:
//     explicit Drivetrain(talos::Node& node)
//         : swerve_{node},
//           target_{node},
//           state_{node.publish<drivetrain::DrivetrainState>(
//               drivetrain::topics::kState)} {}
//
//     void update() {
//       const auto& state = swerve_.Sample();
//       if (const drivetrain::ChassisTarget* target = target_.get()) {
//         swerve_.Drive(*target);
//       } else {
//         swerve_.Stop();
//       }
//       state_.send(state);
//     }
//
//    private:
//     drivetrain::SwerveDrivetrain swerve_;
//     talos::Target<drivetrain::ChassisTarget> target_;
//     talos::Publisher<drivetrain::DrivetrainState> state_;
//   };
//
// Safety contract:
// - Call Sample() once at the start of every update() tick.
// - Command outputs via Drive(), LockX(), or SetModuleStates() only when your
//   node holds a live talos::Target (or authorized mode).
// - Any tick that does not command Drive() resets the field-frame slew ramp
//   automatically on the next Sample(), and any motor not commanded goes out
//   neutral via the devices layer.

#include <array>
#include <cstdint>
#include <string>

#include "bridge/bridge_status_generated.h"
#include "drivetrain/drive_message_generated.h"
#include "frc/drivetrain/field_frame_slew.h"
#include "frc/drivetrain/signal_anchor.h"
#include "frc/kinematics/geometry.h"
#include "frc/kinematics/swerve.h"
#include "geometry/geometry_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace drivetrain {

// Shared-memory slot contracts for /drivetrain/state and the chassis target
// lanes. These structs cross every chassis topic on the robot, so a layout
// change is a new contract (whole-bundle rollback), never a silent edit.
static_assert(sizeof(ChassisTarget) == 24, "ChassisTarget wire layout changed");
static_assert(sizeof(DrivetrainState) == 112,
              "DrivetrainState wire layout changed");

struct SwerveDrivetrainOptions {
  // Logical sensor name of the chassis gyro in the subsystem's [sensors.*].
  std::string gyro_name = "drivetrain_imu";
};

class SwerveDrivetrain {
 public:
  explicit SwerveDrivetrain(talos::Node& node,
                            const SwerveDrivetrainOptions& options = {});

  // Reads module devices and gyro, advances continuity anchors and coaxial
  // coupling, updates heading, and builds the DrivetrainState snapshot for
  // this tick. Call once at the start of update().
  const DrivetrainState& Sample();

  // Reads Pigeon2 roll/pitch attitude in radians without altering
  // DrivetrainState (112 B) or duplicating CAN device ownership. Returns
  // valid = false with 0.0 roll/pitch if the gyro is disconnected or any
  // component is non-finite.
  world::ChassisAttitude SampleAttitude() const noexcept;

  // Commands robot-relative chassis velocities through field-frame
  // acceleration slew limiting, SE(2) discretization, shortest-path steering
  // optimization, desaturation, and coaxial steer-coupling feedforward.
  // Fails closed (leaves motors neutral and resets slew) on non-finite input,
  // kinematics rejection, or fewer than two live modules.
  void Drive(const ChassisSpeeds& target);
  void Drive(const ChassisTarget& target);

  // Defense X-brake formation: points every live module radially along its
  // diagonal (atan2(y_m, x_m)) via shortest-path steering with zero wheel
  // ground speed (plus coaxial steer-coupling compensation), and resets slew.
  void LockX();

  // Direct per-module closed-loop setpoints (for SysId, wheel-radius
  // calibration, or custom control). Applies coaxial steer-coupling
  // feedforward on live modules and resets chassis slew. Fails closed (drives
  // nothing) if any live module's setpoint is non-finite.
  void SetModuleStates(const std::array<ModuleState, kModuleCount>& states);

  // Resets the chassis slew limiter; motors stay neutral for this tick.
  void Stop();

  const DrivetrainState& state() const { return state_; }
  const SwerveGeometry& geometry() const { return geometry_; }
  const SwerveKinematics& kinematics() const { return kinematics_; }
  const std::array<ModuleState, kModuleCount>& measured_modules() const {
    return measured_;
  }
  unsigned live_module_mask() const { return live_mask_; }
  bool can_drive() const { return can_drive_; }
  bool modules_valid() const { return modules_valid_; }
  bool yaw_valid() const { return yaw_valid_; }

 private:
  static double AccelLimit(const talos::Node& node, const char* key);

  // A faster yaw step is a restarted Pigeon count, never rotation.
  static constexpr double kMaxYawRateRadps = 25.0;
  // A wheel step faster than four times its drive limit is a restarted count.
  static constexpr double kDriveAnchorRateFactor = 4.0;
  // Cap integrated heading elapsed step at four control periods.
  static constexpr double kMaxIntegratedStepPeriods = 4.0;
  static constexpr unsigned kAllModulesMask = (1U << kModuleCount) - 1U;

  talos::Node& node_;
  talos::HardwareLink& link_;
  SwerveGeometry geometry_;
  SwerveKinematics kinematics_;
  std::array<talos::Motor, kModuleCount> drive_;
  std::array<talos::Motor, kModuleCount> steer_;
  std::array<talos::CANcoder, kModuleCount> encoder_;
  std::array<double, kModuleCount> drive_position_{};
  std::array<ContinuousAnchor, kModuleCount> drive_anchor_{};
  std::array<SteerTurnTracker, kModuleCount> steer_turns_{};
  std::uint32_t reset_count_{0};
  ContinuousAnchor yaw_anchor_{.max_rate = kMaxYawRateRadps, .wrapped = true};
  talos::Gyro gyro_;
  bool integrate_heading_{false};
  FieldFrameSlewLimiter slew_;
  talos::Subscription<bridge::BridgeStatus> status_;

  // Per-tick sampled state.
  double period_s_{0.0};
  unsigned live_mask_{0};
  bool can_drive_{false};
  bool modules_valid_{false};
  bool yaw_valid_{false};
  bool drove_this_tick_{false};
  double yaw_rad_{0.0};
  double previous_yaw_rad_{0.0};
  bool previous_yaw_valid_{false};
  double heading_change_rad_{0.0};
  std::uint64_t last_integrated_sample_ns_{0};
  std::array<ModuleState, kModuleCount> measured_{};
  std::array<double, kModuleCount> steer_rps_{};
  std::array<geometry::SwerveModulePosition, kModuleCount> modules_{};
  DrivetrainState state_{};
};

}  // namespace drivetrain
