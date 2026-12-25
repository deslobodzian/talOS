#pragma once

// driver::TeleopDrive: reusable teleop chassis drive component built on
// talOS/node, talOS/driver_station, StickShaper, FieldOrientedFrame, and
// HeadingHold. Owns heading tracking, arming, frame transitions, and
// falling-edge lane release tracking — never hardcodes joystick ports, axes,
// or buttons, and never owns talos::TargetLane or talos::DriverStation.
//
// Member order in a robot's Driver node:
//   driver::TeleopDrive drive_;
//   talos::TargetLane<drivetrain::ChassisTarget> chassis_;
//   talos::DriverStation ds_;
//
// Declaring drive_ before chassis_ and ds_ guarantees /drivetrain/state is
// opened before the Driver Station link so drains deliver heading updates
// before the DS packet callback runs.

#include <optional>

#include "drivetrain/drive_message_generated.h"
#include "frc/driver/field_oriented.h"
#include "frc/driver/heading_hold.h"
#include "frc/driver/stick_shaper.h"
#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"

namespace driver {

// Validates a 1-based Driver Station button ID param (integer <= kMaxButtons,
// with <= 0 disabling the binding, or case-insensitive symbolic Xbox button
// name). Throws std::invalid_argument naming the key.
int ValidateJoystickButtonParam(const talos::Node& node, const char* key,
                                int fallback = 1);

struct TeleopDriveOptions {
  double translation_exponent{1.0};
  double rotation_exponent{1.0};
  double turn_stopped_radps{kDefaultTurnStoppedRadps};
};

struct TeleopDriveInput {
  bool ds_enabled{false};
  bool ds_teleop{false};
  bool stick_connected{false};
  StickInput stick{};
  bool rezero_pressed{false};
  // Multiplier applied to translation/rotation speeds (e.g., 0.35 for slow
  // mode). Must be finite and >= 0; invalid values fail closed and release.
  double linear_scale{1.0};
  double angular_scale{1.0};
  // Optional per-packet override (e.g., hold bumper for robot-relative drive).
  std::optional<bool> field_oriented_override;
  // Optional per-packet angular velocity override (e.g., snap-to-angle or
  // vision aim-assist). Re-arms heading hold settling while active.
  std::optional<double> omega_override_radps;
  // True when driving from the Red Alliance station, false for Blue (also the
  // default for an unknown alliance). Applied only in field frame with a
  // field-aligned heading (heading_override_rad before any manual rezero, or
  // after SyncFieldFrame()): Red forward is field +X, and Blue forward/left is
  // rotated by +pi (-vx, -vy) so pushing away from the Blue wall drives toward
  // field -X. Ignored in gyro-relative and robot-relative modes.
  bool alliance_red{false};
  // Optional field-frame heading override in radians (e.g., from
  // /pose_estimator/state). Non-finite values fail closed and release.
  std::optional<double> heading_override_rad;
};

struct TeleopDriveCommand {
  enum class Action { kNone, kSend, kRelease };

  Action action{Action::kNone};
  drivetrain::ChassisTarget target{};

  void Apply(talos::TargetLane<drivetrain::ChassisTarget>& lane) const {
    if (action == Action::kSend) {
      lane.send(target);
    } else if (action == Action::kRelease) {
      lane.release();
    }
  }
};

class TeleopDrive {
 public:
  explicit TeleopDrive(talos::Node& node,
                       const TeleopDriveOptions& options = {});

  // Call from the robot node's update() tick. Releases the lane once if the
  // Driver Station link drops and guards against stale heading timeouts.
  TeleopDriveCommand OnTick(bool ds_connected);

  // Call from the robot node's Driver Station packet callback.
  TeleopDriveCommand Step(const TeleopDriveInput& input);

  // Disarms the operator and emits one falling-edge lane release if active.
  TeleopDriveCommand Stop();

  // Marks field-oriented driving as aligned to the field frame (clearing any
  // manual rezero) so alliance_red picks the driver's forward even when using
  // /drivetrain/state gyro heading.
  void SyncFieldFrame(double field_yaw_offset_rad = 0.0);

  // Exposes OperatorArming so the robot node can construct TargetLanes after
  // TeleopDrive (preserving drain ordering).
  talos::OperatorArming& arming() { return arming_; }
  const talos::OperatorArming& arming() const { return arming_; }

  bool armed() const { return arming_.armed(); }
  DriveFrame frame() const { return frame_.frame(); }
  bool fresh_heading() const;
  double yaw_rad() const {
    return have_heading_override_ ? heading_override_rad_ : yaw_rad_;
  }
  double max_linear_mps() const { return max_linear_mps_; }
  double max_angular_radps() const { return max_angular_radps_; }
  double deadband_frac() const { return shaper_.deadband_frac; }
  double translation_exponent() const { return shaper_.translation_exponent; }
  double rotation_exponent() const { return shaper_.rotation_exponent; }
  double turn_stopped_radps() const {
    return heading_hold_.turn_stopped_radps();
  }

 private:
  [[noreturn]] static void BadParameter(const talos::Node& node,
                                        const char* key, const char* problem);
  static double PositiveParam(const talos::Node& node, const char* key,
                              double fallback);
  static double ExponentParam(const talos::Node& node, const char* key,
                              double fallback);
  static double DeadbandParam(const talos::Node& node);
  static double HeadingHoldGainParam(const talos::Node& node);
  static talos::Duration HeadingTimeoutParam(const talos::Node& node);

  void OnState(const drivetrain::DrivetrainState& state);
  TeleopDriveCommand ResetUnarmed();

  talos::Node& node_;
  double max_linear_mps_{0.0};
  double max_angular_radps_{0.0};
  StickShaperConfig shaper_{};
  talos::Duration heading_timeout_{};
  FieldOrientedFrame frame_;
  HeadingHold heading_hold_;
  // Opened before arming_ (which opens the DS link), so every drain delivers
  // /drivetrain/state before the DS packet that triggers Step().
  talos::Subscription<drivetrain::DrivetrainState> state_;
  talos::OperatorArming arming_;

  double yaw_rad_{0.0};
  double measured_omega_radps_{0.0};
  talos::Time heading_at_{};
  bool have_heading_{false};
  double heading_override_rad_{0.0};
  talos::Time heading_override_at_{};
  bool have_heading_override_{false};
  bool using_heading_override_{false};
  bool rezero_was_pressed_{false};
  // True initially so the first unarmed/disabled transition emits one release.
  bool commanding_{true};
};

}  // namespace driver
