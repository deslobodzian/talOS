#pragma once

// Safe field-oriented drive frame state machine and 2D velocity rotation.
//
// Invariants:
// - Frame transitions between robot-relative and field-relative require neutral
//   translation: a held stick is never silently reinterpreted when gyro heading
//   drops out or recovers.
// - While waiting for neutral translation, translation is zeroed while rotation
//   remains available.
// - Driver-forward is gyro-relative at boot/re-zero (no alliance flip).

#include <cmath>
#include <utility>

namespace driver {

enum class DriveFrame { kWaitingForNeutral, kRobot, kField };

// Rotates a field/driver-frame velocity vector into the robot frame given the
// robot's heading yaw_rad (CCW+) relative to driver-forward.
inline std::pair<double, double> RotateFieldToRobot(double field_vx_mps,
                                                    double field_vy_mps,
                                                    double yaw_rad) {
  const double cos_yaw = std::cos(yaw_rad);
  const double sin_yaw = std::sin(yaw_rad);
  return {field_vx_mps * cos_yaw + field_vy_mps * sin_yaw,
          -field_vx_mps * sin_yaw + field_vy_mps * cos_yaw};
}

class FieldOrientedFrame {
 public:
  explicit FieldOrientedFrame(bool enabled = true)
      : enabled_{enabled},
        frame_{enabled ? DriveFrame::kWaitingForNeutral : DriveFrame::kRobot} {}

  void SetFrame(DriveFrame next) {
    frame_ = enabled_ ? next : DriveFrame::kRobot;
  }

  void Reset() {
    SetFrame(DriveFrame::kWaitingForNeutral);
    translation_neutral_ = false;
  }

  // Call when a fresh heading update arrives. Restores field frame immediately
  // if the operator is armed and translation is neutral.
  void OnFreshHeading(bool armed, bool fresh_heading) {
    if (armed && translation_neutral_ && fresh_heading) {
      SetFrame(DriveFrame::kField);
    }
  }

  // Call periodically to drop out of field frame if heading has gone stale.
  void CheckStaleHeading(bool fresh_heading) {
    if (enabled_ && !fresh_heading && frame_ == DriveFrame::kField) {
      SetFrame(DriveFrame::kWaitingForNeutral);
    }
  }

  // Call on unarmed ticks after OperatorArming::evaluate().
  void OnUnarmedStep(bool armed, bool fresh_heading, bool translation_neutral) {
    Reset();
    translation_neutral_ = translation_neutral;
    if (armed) {
      SetFrame(fresh_heading ? DriveFrame::kField : DriveFrame::kRobot);
    }
  }

  void Rezero(double yaw_rad) {
    if (std::isfinite(yaw_rad)) yaw_offset_rad_ = yaw_rad;
  }

  // Converts shaped translation (vx, vy) into robot-frame translation,
  // applying neutral-return safety and field-to-robot rotation.
  std::pair<double, double> Resolve(double vx_mps, double vy_mps,
                                    bool translation_neutral,
                                    bool fresh_heading, double yaw_rad,
                                    bool use_field_oriented) {
    translation_neutral_ = translation_neutral;
    if (!fresh_heading && frame_ == DriveFrame::kField) {
      SetFrame(DriveFrame::kWaitingForNeutral);
    }
    if (translation_neutral) {
      SetFrame(fresh_heading ? DriveFrame::kField : DriveFrame::kRobot);
    }
    if (!enabled_ || !use_field_oriented) {
      return {vx_mps, vy_mps};
    }
    if (frame_ == DriveFrame::kWaitingForNeutral) {
      return {0.0, 0.0};
    }
    if (frame_ == DriveFrame::kField) {
      return RotateFieldToRobot(vx_mps, vy_mps, yaw_rad - yaw_offset_rad_);
    }
    return {vx_mps, vy_mps};
  }

  bool enabled() const { return enabled_; }
  DriveFrame frame() const { return frame_; }
  double yaw_offset_rad() const { return yaw_offset_rad_; }
  bool translation_neutral() const { return translation_neutral_; }

 private:
  bool enabled_{true};
  DriveFrame frame_{DriveFrame::kWaitingForNeutral};
  double yaw_offset_rad_{0.0};
  bool translation_neutral_{false};
};

}  // namespace driver
