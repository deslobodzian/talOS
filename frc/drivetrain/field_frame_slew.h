#pragma once

// Field-frame chassis acceleration limiter for holonomic drivetrains.
//
// Limiting linear acceleration in the robot frame causes a constant field
// velocity to lag and collapse while rotating (a constant field vector turns
// at -omega in the robot frame). Rotating the previous robot-frame command by
// the heading change since the previous tick expresses it in the current robot
// frame, so clamping the difference limits acceleration in the field frame.
// Rotation is slew-limited independently.

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

#include "frc/kinematics/swerve.h"

namespace drivetrain {

class FieldFrameSlewLimiter {
 public:
  FieldFrameSlewLimiter(double max_linear_accel_mps2,
                        double max_angular_accel_radps2)
      : max_linear_accel_mps2_{ValidateLimit(max_linear_accel_mps2,
                                             "max_linear_accel_mps2")},
        max_angular_accel_radps2_{ValidateLimit(max_angular_accel_radps2,
                                                "max_angular_accel_radps2")} {}

  // Computes the next slew-limited robot-frame command without committing it,
  // so callers can validate kinematics before updating internal state.
  // Returns std::nullopt on non-finite target, heading change, or overflow.
  // Pass heading_change_rad = 0.0 when heading is unavailable to fall back to
  // robot-frame limiting rather than trusting a held or jumping heading.
  std::optional<ChassisSpeeds> Preview(const ChassisSpeeds& target,
                                       double heading_change_rad,
                                       double period_s) const {
    if (!std::isfinite(target.vx_mps) || !std::isfinite(target.vy_mps) ||
        !std::isfinite(target.omega_radps) ||
        !std::isfinite(heading_change_rad) || !std::isfinite(period_s)) {
      return std::nullopt;
    }
    const double cos_change = std::cos(heading_change_rad);
    const double sin_change = std::sin(heading_change_rad);
    const double vx = commanded_.vx_mps;
    const double vy = commanded_.vy_mps;
    ChassisSpeeds next{cos_change * vx + sin_change * vy,
                       -sin_change * vx + cos_change * vy,
                       commanded_.omega_radps};

    double dx = target.vx_mps - next.vx_mps;
    double dy = target.vy_mps - next.vy_mps;
    if (!std::isfinite(dx) || !std::isfinite(dy)) return std::nullopt;
    if (max_linear_accel_mps2_ > 0.0 && period_s > 0.0) {
      const double delta = std::hypot(dx, dy);
      const double limit = max_linear_accel_mps2_ * period_s;
      if (!std::isfinite(delta) || !std::isfinite(limit)) return std::nullopt;
      if (delta > limit) {
        dx *= limit / delta;
        dy *= limit / delta;
      }
    }

    double domega = target.omega_radps - next.omega_radps;
    if (!std::isfinite(domega)) return std::nullopt;
    if (max_angular_accel_radps2_ > 0.0 && period_s > 0.0) {
      const double limit = max_angular_accel_radps2_ * period_s;
      if (!std::isfinite(limit)) return std::nullopt;
      domega = std::clamp(domega, -limit, limit);
    }

    next.vx_mps += dx;
    next.vy_mps += dy;
    next.omega_radps += domega;
    if (!std::isfinite(next.vx_mps) || !std::isfinite(next.vy_mps) ||
        !std::isfinite(next.omega_radps)) {
      return std::nullopt;
    }
    return next;
  }

  // Computes and commits the next slew-limited command. Resets to zero and
  // returns std::nullopt on non-finite input or overflow.
  std::optional<ChassisSpeeds> Step(const ChassisSpeeds& target,
                                    double heading_change_rad,
                                    double period_s) {
    const auto next = Preview(target, heading_change_rad, period_s);
    if (!next) {
      Reset();
      return std::nullopt;
    }
    commanded_ = *next;
    return next;
  }

  void Commit(const ChassisSpeeds& speeds) { commanded_ = speeds; }
  void Reset() { commanded_ = {0.0, 0.0, 0.0}; }

  const ChassisSpeeds& commanded() const { return commanded_; }
  double max_linear_accel_mps2() const { return max_linear_accel_mps2_; }
  double max_angular_accel_radps2() const { return max_angular_accel_radps2_; }

 private:
  static double ValidateLimit(double value, const char* name) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument(std::string{name} +
                                  " must be finite and >= 0 (0 is no limit)");
    }
    return value;
  }

  double max_linear_accel_mps2_{0.0};
  double max_angular_accel_radps2_{0.0};
  ChassisSpeeds commanded_{0.0, 0.0, 0.0};
};

}  // namespace drivetrain
