#pragma once

// Internal math, residual, and ADMM solver helpers shared between
// `mpcc_controller.cc` and `mpcc_controller_solver.cc`. Not part of the
// public `//frc/trajectory` header surface.

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

#include "frc/trajectory/mpcc_types.h"

namespace frc::trajectory::detail {

// Validates every field of `config` (including optional `dynamics`), throwing
// `std::invalid_argument` naming the offending field.
void ValidateMpccConfig(MpccConfig& config);

inline constexpr double kAdmmRelax = 1.6;
inline constexpr double kOmniPatchSpeedThresholdMps = 0.05;

struct AdmmSolveStats {
  int iterations = 0;
  double primal_residual = 0.0;
  double dual_residual = 0.0;
  bool converged = false;
};

struct AdmmRhoWeights {
  double rho_p = 0.0;
  double rho_v = 0.0;
  double rho_w = 0.0;
  double rho_s = 0.0;
  double rho_a = 0.0;
  double rho_f = 0.0;
  double rho_vs = 0.0;
};

// Diagonal/block ADMM penalty weights matched to the Hessian scale of each
// state and control block. rho_f is on wheel forces in units of g, where the
// acceleration limits bind.
inline AdmmRhoWeights MakeAdmmRhoWeights(double admm_rho) noexcept {
  return {
      8.0 * admm_rho, 2.0 * admm_rho, 1.0 * admm_rho,  4.0 * admm_rho,
      0.2 * admm_rho, 2.0 * admm_rho, 0.35 * admm_rho,
  };
}

inline void ClampDisk2D(double& x, double& y, double radius) noexcept {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(radius) ||
      radius <= 0.0) {
    x = 0.0;
    y = 0.0;
    return;
  }
  const double max_abs = std::max(std::abs(x), std::abs(y));
  if (max_abs == 0.0) return;
  const double sx = x / max_abs;
  const double sy = y / max_abs;
  const double unit_norm = std::hypot(sx, sy);  // in [1, sqrt(2)]
  const double norm = max_abs * unit_norm;
  if (!std::isfinite(norm) || norm > radius) {
    const double inv_u = 1.0 / unit_norm;
    x = (sx * inv_u) * radius;
    y = (sy * inv_u) * radius;
  }
}

inline void RotateToField(double vx_r, double vy_r, double yaw_rad,
                          double& vx_f, double& vy_f) noexcept {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  vx_f = vx_r * c - vy_r * s;
  vy_f = vx_r * s + vy_r * c;
}

inline void RotateToRobot(double vx_f, double vy_f, double yaw_rad,
                          double& vx_r, double& vy_r) noexcept {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  vx_r = vx_f * c + vy_f * s;
  vy_r = -vx_f * s + vy_f * c;
}

inline void AccumulateMaxResidual(double& acc, double val,
                                  bool& nonfinite) noexcept {
  if (!std::isfinite(val)) {
    nonfinite = true;
    return;
  }
  if (val > acc) acc = val;
}

template <typename Derived>
inline void AccumulateInfNormResidual(double& acc,
                                      const Eigen::MatrixBase<Derived>& vec,
                                      double scale, bool& nonfinite) noexcept {
  if (!vec.allFinite() || !std::isfinite(scale)) {
    nonfinite = true;
    return;
  }
  const double val = scale * vec.template lpNorm<Eigen::Infinity>();
  AccumulateMaxResidual(acc, val, nonfinite);
}

}  // namespace frc::trajectory::detail
