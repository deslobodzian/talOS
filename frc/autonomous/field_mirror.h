#pragma once

#include <cmath>
#include <numbers>
#include <optional>

#include "talOS/configuration/field_config.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous {

// Year-agnostic FRC field symmetry transforms and pose coordinate guards.
//
// Field frame: origin at the blue-alliance corner, +X downfield [0, length_m],
// +Y left [0, width_m], CCW+ heading in radians. Every method validates
// std::isfinite on field dimensions, inputs, and outputs, failing closed with
// std::nullopt or false on non-finite or invalid inputs.
class FieldMirror {
 public:
  using Point2d = talos::geometry::SE2<double>::Vector2;
  using Pose2d = talos::geometry::SE2<double>;

  explicit constexpr FieldMirror(
      const talos::config::FieldConfig& field) noexcept
      : field_(field) {}

  // Returns true iff both field dimensions are finite and strictly positive.
  static constexpr bool ValidateField(
      const talos::config::FieldConfig& field) noexcept {
    return std::isfinite(field.length_m) && field.length_m > 0.0 &&
           std::isfinite(field.width_m) && field.width_m > 0.0;
  }

  // Returns true iff `span_m` is finite and positive, `2 * span_m` is finite,
  // and `value_m` is finite within [-span_m, 2 * span_m] (at most one field
  // span beyond either boundary).
  static constexpr bool IsUsableCoordinate(double value_m,
                                           double span_m) noexcept {
    const double upper_m = 2.0 * span_m;
    return std::isfinite(span_m) && span_m > 0.0 && std::isfinite(upper_m) &&
           std::isfinite(value_m) && value_m >= -span_m && value_m <= upper_m;
  }

  // Wraps a finite angle in radians into (-pi, pi].
  static std::optional<double> NormalizeAngle(double angle_rad) noexcept {
    if (!std::isfinite(angle_rad)) return std::nullopt;
    const double wrapped_rad = std::remainder(angle_rad, kTwoPiRad);
    if (!std::isfinite(wrapped_rad)) return std::nullopt;
    if (wrapped_rad <= -std::numbers::pi) return std::numbers::pi;
    return wrapped_rad == 0.0 ? 0.0 : wrapped_rad;
  }

  constexpr const talos::config::FieldConfig& field() const noexcept {
    return field_;
  }
  constexpr bool valid() const noexcept { return ValidateField(field_); }

  constexpr bool IsUsablePoint(double x_m, double y_m) const noexcept {
    return ValidateField(field_) && IsUsableCoordinate(x_m, field_.length_m) &&
           IsUsableCoordinate(y_m, field_.width_m);
  }

  bool IsUsablePose(const Pose2d& pose) const noexcept {
    return std::isfinite(pose.angle()) &&
           IsUsablePoint(pose.translation().x(), pose.translation().y());
  }

  // Rotational symmetry (180 degrees about field center):
  //   (x, y) -> (length_m - x, width_m - y).
  std::optional<Point2d> FlipPoint(double x_m, double y_m) const noexcept {
    if (!ValidateField(field_) || !std::isfinite(x_m) || !std::isfinite(y_m)) {
      return std::nullopt;
    }
    const double out_x_m = field_.length_m - x_m;
    const double out_y_m = field_.width_m - y_m;
    if (!std::isfinite(out_x_m) || !std::isfinite(out_y_m)) {
      return std::nullopt;
    }
    return Point2d(out_x_m, out_y_m);
  }

  std::optional<Point2d> FlipPoint(const Point2d& point_m) const noexcept {
    return FlipPoint(point_m.x(), point_m.y());
  }

  // Rotational symmetry for poses:
  //   (x, y, yaw) -> (length_m - x, width_m - y, remainder(yaw + pi, 2*pi)).
  std::optional<Pose2d> FlipPose(double x_m, double y_m,
                                 double yaw_rad) const noexcept {
    const auto point = FlipPoint(x_m, y_m);
    if (!point || !std::isfinite(yaw_rad)) return std::nullopt;
    const auto yaw = NormalizeAngle(yaw_rad + std::numbers::pi);
    if (!yaw) return std::nullopt;
    return Pose2d(*yaw, *point);
  }

  std::optional<Pose2d> FlipPose(const Pose2d& pose) const noexcept {
    return FlipPose(pose.translation().x(), pose.translation().y(),
                    pose.angle());
  }

  // Reflection symmetry across midline x = length_m / 2:
  //   (x, y) -> (length_m - x, y).
  std::optional<Point2d> MirrorPoint(double x_m, double y_m) const noexcept {
    if (!ValidateField(field_) || !std::isfinite(x_m) || !std::isfinite(y_m)) {
      return std::nullopt;
    }
    const double out_x_m = field_.length_m - x_m;
    if (!std::isfinite(out_x_m)) return std::nullopt;
    return Point2d(out_x_m, y_m);
  }

  std::optional<Point2d> MirrorPoint(const Point2d& point_m) const noexcept {
    return MirrorPoint(point_m.x(), point_m.y());
  }

  // Reflection symmetry for poses:
  //   (x, y, yaw) -> (length_m - x, y, remainder(pi - yaw, 2*pi)).
  std::optional<Pose2d> MirrorPose(double x_m, double y_m,
                                   double yaw_rad) const noexcept {
    const auto point = MirrorPoint(x_m, y_m);
    if (!point || !std::isfinite(yaw_rad)) return std::nullopt;
    const auto yaw = NormalizeAngle(std::numbers::pi - yaw_rad);
    if (!yaw) return std::nullopt;
    return Pose2d(*yaw, *point);
  }

  std::optional<Pose2d> MirrorPose(const Pose2d& pose) const noexcept {
    return MirrorPose(pose.translation().x(), pose.translation().y(),
                      pose.angle());
  }

 private:
  static constexpr double kTwoPiRad = 2.0 * std::numbers::pi;

  talos::config::FieldConfig field_;
};

}  // namespace frc::autonomous
