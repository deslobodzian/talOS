#pragma once

// Coast-settled heading hold for teleop holonomic driving.
//
// While the driver turns (and after a release, re-zero, or stale heading) the
// hold follows the current yaw until the drivetrain measures that rotation has
// stopped (< turn_stopped_radps): the drivetrain's slew-limited coast is where
// the driver turned to, not an error to snap back against. Once latched, the
// hold's own correction never moves its target.

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "talOS/geometry/so2.h"

namespace driver {

inline constexpr double kDefaultTurnStoppedRadps = 0.1;
inline constexpr double kDefaultSnapDeadbandRad = 0.02;

// Computes a clamped proportional angular velocity (rad/s) to snap from
// current_yaw_rad to target_yaw_rad along the shortest wrapped path. Returns
// 0.0 inside deadband_rad or if any input or gain is non-finite / out of
// bounds (kp < 0, max_omega_radps <= 0, deadband_rad < 0). Zero allocations.
inline double ComputeSnapOmegaRadps(double target_yaw_rad,
                                    double current_yaw_rad,
                                    double kp_radps_per_rad,
                                    double max_omega_radps,
                                    double deadband_rad = 0.0) noexcept {
  if (!std::isfinite(target_yaw_rad) || !std::isfinite(current_yaw_rad) ||
      !std::isfinite(kp_radps_per_rad) || kp_radps_per_rad < 0.0 ||
      !std::isfinite(max_omega_radps) || max_omega_radps <= 0.0 ||
      !std::isfinite(deadband_rad) || deadband_rad < 0.0) {
    return 0.0;
  }
  const double error_rad =
      talos::geometry::WrapAngle(target_yaw_rad - current_yaw_rad);
  if (std::abs(error_rad) <= deadband_rad) return 0.0;
  return std::clamp(kp_radps_per_rad * error_rad, -max_omega_radps,
                    max_omega_radps);
}

// Zero-allocation snap-to-angle controller wrapping ComputeSnapOmegaRadps for
// one-line TeleopDriveInput::omega_override_radps wiring.
class SnapToAngleController {
 public:
  SnapToAngleController(double kp_radps_per_rad, double max_omega_radps,
                        double deadband_rad = kDefaultSnapDeadbandRad)
      : kp_radps_per_rad_{kp_radps_per_rad},
        max_omega_radps_{max_omega_radps},
        deadband_rad_{deadband_rad} {
    if (!std::isfinite(kp_radps_per_rad_) || kp_radps_per_rad_ < 0.0) {
      throw std::invalid_argument(
          "SnapToAngleController kp must be finite and >= 0");
    }
    if (!std::isfinite(max_omega_radps_) || max_omega_radps_ <= 0.0) {
      throw std::invalid_argument(
          "SnapToAngleController max_omega_radps must be finite and > 0");
    }
    if (!std::isfinite(deadband_rad_) || deadband_rad_ < 0.0) {
      throw std::invalid_argument(
          "SnapToAngleController deadband_rad must be finite and >= 0");
    }
  }

  double Compute(double target_yaw_rad, double current_yaw_rad) const noexcept {
    return ComputeSnapOmegaRadps(target_yaw_rad, current_yaw_rad,
                                 kp_radps_per_rad_, max_omega_radps_,
                                 deadband_rad_);
  }

  bool AtTarget(double target_yaw_rad, double current_yaw_rad) const noexcept {
    if (!std::isfinite(target_yaw_rad) || !std::isfinite(current_yaw_rad)) {
      return false;
    }
    return std::abs(talos::geometry::WrapAngle(
               target_yaw_rad - current_yaw_rad)) <= deadband_rad_;
  }

  double kp() const noexcept { return kp_radps_per_rad_; }
  double max_omega_radps() const noexcept { return max_omega_radps_; }
  double deadband_rad() const noexcept { return deadband_rad_; }

 private:
  double kp_radps_per_rad_{0.0};
  double max_omega_radps_{0.0};
  double deadband_rad_{kDefaultSnapDeadbandRad};
};

class HeadingHold {
 public:
  explicit HeadingHold(double gain_radps = 0.0,
                       double turn_stopped_radps = kDefaultTurnStoppedRadps)
      : gain_radps_{gain_radps}, turn_stopped_radps_{turn_stopped_radps} {
    if (!std::isfinite(gain_radps_) || gain_radps_ < 0.0) {
      throw std::invalid_argument(
          "HeadingHold gain_radps must be finite and >= 0");
    }
    if (!std::isfinite(turn_stopped_radps_) || turn_stopped_radps_ < 0.0) {
      throw std::invalid_argument(
          "HeadingHold turn_stopped_radps must be finite and >= 0");
    }
  }

  // Returns either requested_omega_radps (while turning or settling) or the
  // clamped proportional correction holding the latched yaw.
  double Apply(double requested_omega_radps, bool heading_fresh, double yaw_rad,
               double measured_omega_radps, double max_angular_radps) {
    if (!heading_fresh || !std::isfinite(yaw_rad)) {
      holding_ = false;
      return requested_omega_radps;
    }
    if (requested_omega_radps != 0.0 || !holding_) settling_ = true;
    double out = requested_omega_radps;
    if (settling_) {
      hold_yaw_rad_ = yaw_rad;
      // A non-finite measurement reads as stopped (std::abs(NaN) >= k is
      // false).
      settling_ = requested_omega_radps != 0.0 ||
                  std::abs(measured_omega_radps) >= turn_stopped_radps_;
    } else {
      const double error = talos::geometry::WrapAngle(hold_yaw_rad_ - yaw_rad);
      out = std::clamp(gain_radps_ * error, -max_angular_radps,
                       max_angular_radps);
    }
    holding_ = true;
    return out;
  }

  // Re-arms settling so the hold tracks the next heading without snapping back.
  void Rezero() { settling_ = true; }

  // Drops any latched heading (call on disable / disarm).
  void Reset() {
    holding_ = false;
    settling_ = false;
  }

  bool holding() const { return holding_; }
  bool settling() const { return settling_; }
  double hold_yaw_rad() const { return hold_yaw_rad_; }
  double gain_radps() const { return gain_radps_; }
  double turn_stopped_radps() const { return turn_stopped_radps_; }

 private:
  double gain_radps_{0.0};
  double turn_stopped_radps_{kDefaultTurnStoppedRadps};
  double hold_yaw_rad_{0.0};
  bool holding_{false};
  bool settling_{false};
};

}  // namespace driver
