#pragma once

// SO(2): planar rotations. Angle storage keeps composition a single add;
// rotationMatrix() materializes the 2x2 for batch point transforms.

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <type_traits>

namespace talos::geometry {

// Wraps an angle in radians to the half-open principal interval (-pi, pi],
// canonicalizing -0.0 to +0.0. Non-finite inputs return quiet_NaN.
template <typename Scalar = double>
inline Scalar WrapAngle(Scalar angle_rad) noexcept {
  static_assert(std::is_floating_point_v<Scalar>,
                "WrapAngle requires a floating-point Scalar");
  constexpr Scalar kPi = std::numbers::pi_v<Scalar>;
  constexpr Scalar kTwoPi = Scalar(2) * kPi;
  if (angle_rad > -kPi && angle_rad <= kPi) {
    return angle_rad == Scalar(0) ? Scalar(0) : angle_rad;
  }
  if (angle_rad == -kPi) return kPi;
  if (!std::isfinite(angle_rad)) {
    return std::numeric_limits<Scalar>::quiet_NaN();
  }
  const Scalar wrapped = std::remainder(angle_rad, kTwoPi);
  if (wrapped <= -kPi) return kPi;
  return wrapped == Scalar(0) ? Scalar(0) : wrapped;
}

// Fail-closed angle wrapping: wraps a finite angle in radians to (-pi, pi]
// (canonicalizing -0.0 to +0.0), or returns std::nullopt on non-finite input.
template <typename Scalar = double>
inline std::optional<Scalar> TryWrapAngle(Scalar angle_rad) noexcept {
  static_assert(std::is_floating_point_v<Scalar>,
                "TryWrapAngle requires a floating-point Scalar");
  if (!std::isfinite(angle_rad)) return std::nullopt;
  const Scalar wrapped = WrapAngle(angle_rad);
  if (!std::isfinite(wrapped)) return std::nullopt;
  return wrapped;
}

template <typename Scalar = double>
class SO2 {
 public:
  using Vector2 = Eigen::Matrix<Scalar, 2, 1>;
  using Matrix2 = Eigen::Matrix<Scalar, 2, 2>;

  SO2() : theta_(Scalar(0)) {}
  explicit SO2(Scalar theta) : theta_(Wrap(theta)) {}
  SO2(Scalar cos_theta, Scalar sin_theta)
      : theta_(FromCosSinAngle(cos_theta, sin_theta)) {}

  static SO2 Identity() { return SO2(Scalar(0)); }
  static SO2 FromAngle(Scalar theta) { return SO2(theta); }
  static SO2 FromCosSin(Scalar cos_theta, Scalar sin_theta) {
    return SO2(cos_theta, sin_theta);
  }

  // Exponential map: R = [cos w, -sin w; sin w, cos w]. Exact.
  static SO2 Exp(Scalar w) { return SO2(w); }
  // Logarithmic map. Exact up to angle wrapping.
  Scalar Log() const { return theta_; }

  Scalar angle() const { return theta_; }
  Scalar cos() const { return std::cos(theta_); }
  Scalar sin() const { return std::sin(theta_); }
  Matrix2 rotationMatrix() const {
    const Scalar c = std::cos(theta_);
    const Scalar s = std::sin(theta_);
    Matrix2 r;
    r << c, -s, s, c;
    return r;
  }

  SO2 operator*(const SO2& other) const { return SO2(theta_ + other.theta_); }
  SO2 inverse() const { return SO2(-theta_); }
  Vector2 act(const Vector2& v) const { return rotationMatrix() * v; }

  // Right perturbation: this (+) dx = this * Exp(dx). Exact.
  SO2 boxplus(Scalar dx) const { return *this * Exp(dx); }
  // dx such that other.boxplus(dx) == *this. Exact up to wrapping.
  Scalar boxminus(const SO2& other) const {
    return (other.inverse() * *this).Log();
  }

  // Right Jacobian of Exp is the 1x1 identity.
  static Scalar RightJacobianOfExp(Scalar /*w*/) { return Scalar(1); }

  // Adjoint of SO(2) is the identity.
  static Scalar Adjoint(const SO2& /*r*/) { return Scalar(1); }

  // Already principal-valued.
  SO2 wrapped() const { return *this; }

 private:
  static Scalar FromCosSinAngle(Scalar cos_theta, Scalar sin_theta) {
    constexpr Scalar kPi = std::numbers::pi_v<Scalar>;
    // IEEE 754 atan2(-0.0, -x) returns -pi (which on some libm float
    // implementations rounds toward zero to nextafter(-kPi, 0)), so map the
    // negative real axis explicitly to +kPi to keep (-pi, pi] canonical.
    if (sin_theta == Scalar(0) && cos_theta < Scalar(0)) return kPi;
    return WrapAngle(std::atan2(sin_theta, cos_theta));
  }
  static Scalar Wrap(Scalar theta) { return WrapAngle(theta); }
  Scalar theta_;
};

}  // namespace talos::geometry
