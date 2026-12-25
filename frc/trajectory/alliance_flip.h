#pragma once

// Canonical planar FRC alliance-flip symmetries shared by time trajectories,
// spatial paths, and autonomous FieldMirror.
//
// Field frame (WPILib 2027): origin at the field centre, +X toward the Blue
// alliance wall, +Y left when facing +X, CCW+ headings in radians. The floor is
// [-length_m / 2, length_m / 2] x [-width_m / 2, width_m / 2]. Both flips keep
// the origin fixed, so they need no field dimension; dimensions are still
// validated so that a missing [field] fails closed.

#include <cmath>
#include <numbers>
#include <optional>

#include "talOS/geometry/se2.h"
#include "talOS/geometry/so2.h"

namespace frc::trajectory {

// Field size. Paths are drawn for the blue alliance; the origin is the field
// centre.
struct FieldDimensions {
  double length_m = 0;  // along x
  double width_m = 0;   // along y
};

enum class AllianceFlip {
  // 180-degree rotation about the field centre (a rotationally symmetric
  // field): (x, y, heading) -> (-x, -y, heading + pi).
  kRotate,
  // Mirror across the centre line x = 0 (a mirror-symmetric field):
  // (x, y, heading) -> (-x, y, pi - heading).
  kMirror,
};

// Returns true iff `flip` is a valid AllianceFlip enumerator.
inline constexpr bool IsValidAllianceFlip(AllianceFlip flip) noexcept {
  return flip == AllianceFlip::kRotate || flip == AllianceFlip::kMirror;
}

// Returns true iff both field dimensions are finite and strictly positive.
inline constexpr bool IsValidFieldDimensions(
    const FieldDimensions& field) noexcept {
  return std::isfinite(field.length_m) && field.length_m > 0.0 &&
         std::isfinite(field.width_m) && field.width_m > 0.0;
}

// Flips planar point `(x_m, y_m)` in place under `flip`.
// Caller is responsible for validating `flip`.
inline constexpr void FlipPointUnchecked(double& x_m, double& y_m,
                                         AllianceFlip flip) noexcept {
  x_m = -x_m;
  if (flip == AllianceFlip::kRotate) {
    y_m = -y_m;
  }
}

// Flips a continuous (unwrapped) heading angle in radians under `flip`:
//   kRotate: heading + pi
//   kMirror: pi - heading
inline constexpr double FlipHeadingUnwrapped(double heading_rad,
                                             AllianceFlip flip) noexcept {
  return flip == AllianceFlip::kRotate ? (std::numbers::pi + heading_rad)
                                       : (std::numbers::pi - heading_rad);
}

// Fail-closed planar point flip: validates `flip`, `field`, inputs, and
// outputs for finiteness.
inline std::optional<talos::geometry::SE2<double>::Vector2> TryFlipPoint(
    double x_m, double y_m, AllianceFlip flip,
    const FieldDimensions& field) noexcept {
  if (!IsValidAllianceFlip(flip) || !IsValidFieldDimensions(field) ||
      !std::isfinite(x_m) || !std::isfinite(y_m)) {
    return std::nullopt;
  }
  double out_x_m = x_m;
  double out_y_m = y_m;
  FlipPointUnchecked(out_x_m, out_y_m, flip);
  if (!std::isfinite(out_x_m) || !std::isfinite(out_y_m)) {
    return std::nullopt;
  }
  return talos::geometry::SE2<double>::Vector2(out_x_m, out_y_m);
}

// Fail-closed planar pose flip: validates `flip`, `field`, inputs, and
// outputs, returning an SE2 pose with canonical heading wrapped to (-pi, pi].
inline std::optional<talos::geometry::SE2<double>> TryFlipPose(
    double x_m, double y_m, double yaw_rad, AllianceFlip flip,
    const FieldDimensions& field) noexcept {
  const auto point = TryFlipPoint(x_m, y_m, flip, field);
  if (!point || !std::isfinite(yaw_rad)) return std::nullopt;
  const auto yaw =
      talos::geometry::TryWrapAngle(FlipHeadingUnwrapped(yaw_rad, flip));
  if (!yaw) return std::nullopt;
  return talos::geometry::SE2<double>(*yaw, *point);
}

inline std::optional<talos::geometry::SE2<double>> TryFlipPose(
    const talos::geometry::SE2<double>& pose, AllianceFlip flip,
    const FieldDimensions& field) noexcept {
  return TryFlipPose(pose.translation().x(), pose.translation().y(),
                     pose.angle(), flip, field);
}

}  // namespace frc::trajectory
