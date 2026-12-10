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

 private:
  double gain_radps_{0.0};
  double turn_stopped_radps_{kDefaultTurnStoppedRadps};
  double hold_yaw_rad_{0.0};
  bool holding_{false};
  bool settling_{false};
};

}  // namespace driver
