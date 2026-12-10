#pragma once

// Joystick shaping utilities for holonomic FRC drivetrains:
// - Circular (radial) translation deadband + unit-circle clamping so diagonal
//   deflections preserve direction and never exceed max_linear_mps.
// - Scalar rotation deadband.
// - Optional smooth power/expo response curves (>= 1.0 for finer low-speed
//   control while reaching full scale at 1.0) and per-tick speed scaling
//   (e.g., slow-mode triggers).
// - Fail-closed non-finite input detection.

#include <algorithm>
#include <cmath>
#include <utility>

#include "talOS/teleop/deadband.h"

namespace driver {

// Normalized driver stick axes in robot/field forward (+x), left (+y), CCW
// (+r).
struct StickInput {
  double x_norm{0.0};
  double y_norm{0.0};
  double rotation_norm{0.0};
};

struct StickShaperConfig {
  double deadband_frac{0.05};
  double translation_exponent{1.0};
  double rotation_exponent{1.0};
};

struct ShapedStick {
  double vx_mps{0.0};
  double vy_mps{0.0};
  double omega_radps{0.0};
  bool translation_neutral{true};
  bool rotation_neutral{true};
  bool finite{true};
};

// Applies a signed power curve to a value in [-1, 1]; exponent == 1.0 is
// bit-identical to linear output.
inline double ApplyResponseCurve(double normalized, double exponent) {
  if (exponent == 1.0 || normalized == 0.0) return normalized;
  return std::copysign(std::pow(std::abs(normalized), exponent), normalized);
}

// Shapes raw joystick axes into physical chassis velocities. Fails closed
// (finite = false, zero velocities) if any input, scale, or parameter is
// non-finite or out of range.
inline ShapedStick ShapeStick(const StickInput& input,
                              const StickShaperConfig& config,
                              double max_linear_mps, double max_angular_radps,
                              double linear_scale = 1.0,
                              double angular_scale = 1.0) {
  ShapedStick out{};
  const double magnitude = std::hypot(input.x_norm, input.y_norm);
  const bool inputs_ok =
      std::isfinite(input.x_norm) && std::isfinite(input.y_norm) &&
      std::isfinite(magnitude) && std::isfinite(input.rotation_norm) &&
      std::isfinite(config.deadband_frac) &&
      std::isfinite(config.translation_exponent) &&
      config.translation_exponent > 0.0 &&
      std::isfinite(config.rotation_exponent) &&
      config.rotation_exponent > 0.0 && std::isfinite(max_linear_mps) &&
      max_linear_mps > 0.0 && std::isfinite(max_angular_radps) &&
      max_angular_radps > 0.0 && std::isfinite(linear_scale) &&
      linear_scale >= 0.0 && std::isfinite(angular_scale) &&
      angular_scale >= 0.0;
  if (!inputs_ok) {
    out.finite = false;
    out.translation_neutral = false;
    out.rotation_neutral = false;
    return out;
  }

  out.translation_neutral = magnitude <= config.deadband_frac;
  out.rotation_neutral = std::abs(input.rotation_norm) <= config.deadband_frac;

  if (magnitude > 0.0) {
    const double deadbanded =
        talos::teleop::Deadband(std::min(magnitude, 1.0), config.deadband_frac);
    const double curved =
        ApplyResponseCurve(deadbanded, config.translation_exponent);
    const double scale = curved * max_linear_mps * linear_scale / magnitude;
    out.vx_mps = input.x_norm * scale;
    out.vy_mps = input.y_norm * scale;
  }

  const double rot_deadbanded =
      talos::teleop::Deadband(input.rotation_norm, config.deadband_frac);
  const double rot_curved =
      ApplyResponseCurve(rot_deadbanded, config.rotation_exponent);
  out.omega_radps = rot_curved * max_angular_radps * angular_scale;

  if (!std::isfinite(out.vx_mps) || !std::isfinite(out.vy_mps) ||
      !std::isfinite(out.omega_radps)) {
    return ShapedStick{.vx_mps = 0.0,
                       .vy_mps = 0.0,
                       .omega_radps = 0.0,
                       .translation_neutral = false,
                       .rotation_neutral = false,
                       .finite = false};
  }
  return out;
}

}  // namespace driver
