#pragma once

// Safe field-oriented drive frame state machine and 2D velocity rotation.
//
// Coordinate conventions:
// - Blue-origin field frame (WPILib/FRC standard): +X points away from the
//   Blue Alliance wall toward the Red Alliance wall; +Y points left when
//   standing behind the Blue Alliance wall facing the field; yaw = 0 faces +X
//   and increases CCW+.
// - Driver-relative stick velocities: +vx_mps is away from the driver's own
//   alliance wall; +vy_mps is to the driver's left.
// - By default (gyro-relative mode), boot/re-zero yaw is driver-forward on
//   either alliance (no alliance flip). When operating with a Blue-origin
//   field-aligned heading (SyncFieldFrame() or a pose-estimator heading
//   override before any manual Rezero()), flip_for_red = true rotates driver
//   (vx, vy) by +pi (-vx, -vy) so pushing forward always drives away from the
//   Red Alliance wall.
//
// Invariants:
// - Frame transitions between robot-relative and field-relative require neutral
//   translation: a held stick is never silently reinterpreted when gyro heading
//   drops out or recovers.
// - While waiting for neutral translation, translation is zeroed while rotation
//   remains available.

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

  // Latches the robot's current yaw as driver-forward (exits field-aligned
  // alliance-flip mode until SyncFieldFrame() is called again).
  void Rezero(double yaw_rad) {
    if (std::isfinite(yaw_rad)) {
      yaw_offset_rad_ = yaw_rad;
      rezeroed_ = true;
      field_aligned_ = false;
    }
  }

  // Aligns field-oriented driving to a Blue-origin field frame (clearing any
  // manual Rezero()). When using a field-aligned gyro whose zero is offset
  // from Blue +X by field_yaw_offset_rad, pass that offset; pass 0.0 when yaw
  // is already in Blue-origin field coordinates.
  void SyncFieldFrame(double field_yaw_offset_rad = 0.0) {
    if (std::isfinite(field_yaw_offset_rad)) {
      yaw_offset_rad_ = field_yaw_offset_rad;
      rezeroed_ = false;
      field_aligned_ = true;
    }
  }

  // Converts shaped translation (vx, vy) into robot-frame translation,
  // applying neutral-return safety, optional Red-alliance +pi flip (only in
  // kField), and field-to-robot rotation.
  std::pair<double, double> Resolve(double vx_mps, double vy_mps,
                                    bool translation_neutral,
                                    bool fresh_heading, double yaw_rad,
                                    bool use_field_oriented,
                                    bool flip_for_red = false) {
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
      if (!std::isfinite(yaw_rad)) return {0.0, 0.0};
      const double field_vx_mps = flip_for_red ? -vx_mps : vx_mps;
      const double field_vy_mps = flip_for_red ? -vy_mps : vy_mps;
      return RotateFieldToRobot(field_vx_mps, field_vy_mps,
                                yaw_rad - yaw_offset_rad_);
    }
    return {vx_mps, vy_mps};
  }

  bool enabled() const { return enabled_; }
  DriveFrame frame() const { return frame_; }
  double yaw_offset_rad() const { return yaw_offset_rad_; }
  bool translation_neutral() const { return translation_neutral_; }
  bool rezeroed() const { return rezeroed_; }
  bool field_aligned() const { return field_aligned_; }

 private:
  bool enabled_{true};
  DriveFrame frame_{DriveFrame::kWaitingForNeutral};
  double yaw_offset_rad_{0.0};
  bool translation_neutral_{false};
  bool rezeroed_{false};
  bool field_aligned_{false};
};

}  // namespace driver
