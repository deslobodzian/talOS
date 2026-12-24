#pragma once

// Robot-relative swerve kinematics. Chassis units are meters and radians;
// module units are mechanism rotations and rotations per second.
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <string>

#include "frc/kinematics/swerve_module.h"
#include "talOS/geometry/se2.h"

namespace drivetrain {

inline constexpr std::size_t kModuleCount = 4;

// One module, as [subsystems.drivetrain.geometry] describes it (geometry.h).
struct SwerveModule {
  std::string name;   // "front_left"
  std::string drive;  // motor device names in this subsystem
  std::string steer;
  std::string encoder;
  double x_m{};  // from the robot centre: x forward, y left
  double y_m{};
  double wheel_radius_m{};
  double max_drive_rps{};  // the drive motor's max_velocity_rps
  // Drive rotations (mechanism units, the wheel's) that one module rotation
  // adds with the wheel held: the geometry's couple_ratio over the drive's
  // sensor_to_mechanism_ratio. 0 is no coupling.
  double drive_per_steer_rot{};
  bool operator==(const SwerveModule&) const = default;
};

struct SwerveGeometry {
  std::array<SwerveModule, kModuleCount> modules{};
  bool operator==(const SwerveGeometry&) const = default;
};

// Robot-relative chassis motion: x forward, y left, yaw CCW.
struct ChassisSpeeds {
  double vx_mps{};
  double vy_mps{};
  double omega_radps{};
};

// A module's wheel speed and azimuth.
struct ModuleState {
  double drive_rps{};
  double steer_rot{};
};

inline constexpr double kTwoPi = 2.0 * std::numbers::pi;
inline double ToRadians(double rot) { return rot * kTwoPi; }
inline double ToRotations(double rad) { return rad / kTwoPi; }
inline double WheelTravel(double rot, double wheel_radius_m) {
  return ToRadians(rot) * wheel_radius_m;
}
inline double WheelSpeed(double rps, double wheel_radius_m) {
  return ToRadians(rps) * wheel_radius_m;
}
inline double WheelRps(double speed_mps, double wheel_radius_m) {
  return speed_mps / (kTwoPi * wheel_radius_m);
}

// Drive-steer coupling, with its sign written once. Steering by `steer`
// (module rotations, or rotations per second) with the wheel held moves the
// drive by coupling x steer; that part is not the wheel rolling. Zero, both
// for no coupling (so the values below stay bit-identical) and for a
// non-finite steer reading (the term is dropped, never propagated).
inline double SteerInducedDrive(double steer, double drive_per_steer_rot) {
  if (drive_per_steer_rot == 0.0 || !std::isfinite(steer)) return 0.0;
  return drive_per_steer_rot * steer;
}
// The wheel's own rotation (or speed) from the drive's, `steer` steering.
inline double WheelFromDrive(double drive, double steer,
                             double drive_per_steer_rot) {
  const double induced = SteerInducedDrive(steer, drive_per_steer_rot);
  return induced == 0.0 ? drive : drive - induced;  // keeps a -0.0 drive
}
// The drive rotation (or speed) that gives the wheel `wheel`, `steer`
// steering.
inline double DriveFromWheel(double wheel, double steer,
                             double drive_per_steer_rot) {
  const double induced = SteerInducedDrive(steer, drive_per_steer_rot);
  return induced == 0.0 ? wheel : wheel + induced;  // keeps a -0.0 wheel
}

class SwerveKinematics {
 public:
  explicit SwerveKinematics(const SwerveGeometry& geometry)
      : geometry_(geometry) {
    for (std::size_t mask = 1; mask < normal_ldlt_.size(); ++mask) {
      Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
      for (std::size_t i = 0; i < kModuleCount; ++i) {
        if ((mask & (1U << i)) == 0) continue;
        const auto& module = geometry_.modules[i];
        const Eigen::Vector3d row_x(1.0, 0.0, -module.y_m);
        const Eigen::Vector3d row_y(0.0, 1.0, module.x_m);
        normal.noalias() += row_x * row_x.transpose();
        normal.noalias() += row_y * row_y.transpose();
      }
      normal_ldlt_[mask].compute(normal);
      const auto diagonal = normal_ldlt_[mask].vectorD();
      // Reject coincident/near-coincident layouts rather than amplify noise
      // or divide by a zero pivot. All storage and factorizations are fixed
      // size and prepared before update().
      usable_[mask] = std::popcount(static_cast<unsigned>(mask)) >= 2 &&
                      normal_ldlt_[mask].info() == Eigen::Success &&
                      diagonal.allFinite() &&
                      diagonal.minCoeff() > 1e-9 * diagonal.maxCoeff();
    }
  }

  bool UsableSubset(unsigned live_mask) const {
    return live_mask < usable_.size() && usable_[live_mask];
  }

  // A wheel asked for less than this fraction of its own top speed holds its
  // azimuth at zero wheel speed: heading-hold corrections would otherwise
  // re-steer every module toward a direction that carries no meaningful
  // motion. It is also a dead band every pose controller must get through:
  // autonomous feedback at its yaw and position tolerances must ask for more
  // than this.
  static constexpr double kHoldFraction = 0.0025;
  // Floor for a module without a finite drive limit.
  static constexpr double kMinHoldSpeedMps = 1e-6;

  // Wheel speed (m/s) below which `module` holds its azimuth.
  static double HoldSpeed(const SwerveModule& module) {
    const double max_mps =
        WheelSpeed(module.max_drive_rps, module.wheel_radius_m);
    if (!std::isfinite(max_mps)) return kMinHoldSpeedMps;
    return std::max(kMinHoldSpeedMps, kHoldFraction * std::abs(max_mps));
  }

  // Shortest-path steering, cosine compensation, and one common speed scale
  // respecting each module's individual drive limit. A wheel below its
  // HoldSpeed holds its angle at zero wheel speed (its drive demand still
  // takes the steer coupling's part, added by the node).
  std::optional<std::array<ModuleState, kModuleCount>> ToModuleStates(
      const ChassisSpeeds& speeds,
      const std::array<ModuleState, kModuleCount>& current, double dt_s = 0.0,
      unsigned live_mask = 15) {
    if (!UsableSubset(live_mask)) return std::nullopt;
    if (!std::isfinite(speeds.vx_mps) || !std::isfinite(speeds.vy_mps) ||
        !std::isfinite(speeds.omega_radps))
      return std::nullopt;
    double vx = speeds.vx_mps, vy = speeds.vy_mps;
    const double omega = speeds.omega_radps;
    if (dt_s > 0) {
      const auto discrete =
          talos::geometry::SE2<double>::Discretize(vx, vy, omega, dt_s);
      vx = discrete(1);
      vy = discrete(2);
    }
    std::array<ModuleState, kModuleCount> out{};
    double scale = 1.0;
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      if ((live_mask & (1U << i)) == 0) continue;
      const auto& module = geometry_.modules[i];
      if (!std::isfinite(current[i].steer_rot)) return std::nullopt;
      const double wheel_vx = vx - omega * module.y_m;
      const double wheel_vy = vy + omega * module.x_m;
      const double speed = std::hypot(wheel_vx, wheel_vy);
      out[i].steer_rot = current[i].steer_rot;
      if (speed < HoldSpeed(module)) continue;
      // An overflowed wheel speed has no setpoint (OptimizeSwerveModule
      // would give zero): refuse the whole command instead.
      if (!std::isfinite(speed)) return std::nullopt;
      const auto setpoint =
          OptimizeSwerveModule(speed, std::atan2(wheel_vy, wheel_vx),
                               ToRadians(current[i].steer_rot));
      out[i].drive_rps = WheelRps(setpoint.speed, module.wheel_radius_m);
      out[i].steer_rot += ToRotations(setpoint.steer_delta_rad);
      if (!std::isfinite(out[i].drive_rps) || !std::isfinite(out[i].steer_rot))
        return std::nullopt;
      if (std::abs(out[i].drive_rps) > module.max_drive_rps)
        scale =
            std::min(scale, module.max_drive_rps / std::abs(out[i].drive_rps));
    }
    for (auto& state : out) state.drive_rps *= scale;
    return out;
  }

  // Full least-squares solve, including non-centered module layouts.
  ChassisSpeeds ToChassisSpeeds(
      const std::array<ModuleState, kModuleCount>& measured,
      unsigned live_mask = 15) const {
    if (!UsableSubset(live_mask)) return {};
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      if ((live_mask & (1U << i)) == 0) continue;
      const auto& module = geometry_.modules[i];
      const double speed =
          WheelSpeed(measured[i].drive_rps, module.wheel_radius_m);
      const double angle = ToRadians(measured[i].steer_rot);
      const double vx = speed * std::cos(angle);
      const double vy = speed * std::sin(angle);
      const Eigen::Vector3d row_x(1.0, 0.0, -module.y_m);
      const Eigen::Vector3d row_y(0.0, 1.0, module.x_m);
      rhs.noalias() += row_x * vx + row_y * vy;
    }
    const Eigen::Vector3d result = normal_ldlt_[live_mask].solve(rhs);
    if (!result.allFinite()) return {};
    return {result.x(), result.y(), result.z()};
  }

 private:
  SwerveGeometry geometry_;
  std::array<Eigen::LDLT<Eigen::Matrix3d>, 16> normal_ldlt_{};
  std::array<bool, 16> usable_{};
};

}  // namespace drivetrain
