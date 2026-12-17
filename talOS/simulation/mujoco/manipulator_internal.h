#pragma once

// Package-private helpers shared by manipulator.cc, manipulator_hopper.cc, and
// manipulator_grasp.cc.

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "talOS/simulation/mujoco/manipulator.h"

namespace talos::simulation::mujoco::manip_internal {

inline constexpr double kSlotTransitionS = 0.12;
inline constexpr double kLoadPulseDurationS = 0.125;
inline constexpr double kMinPreloadMatchRadiusM = 0.08;
inline constexpr double kReleaseClearRadiusScale = 1.8;

template <typename T>
inline T* At(T* array, int stride, int index) noexcept {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

inline bool IsFinite(const mjtNum* values, int count) noexcept {
  for (int k = 0; k < count; ++k) {
    if (!std::isfinite(values[k])) return false;
  }
  return true;
}

inline bool InsideBox(const mjModel& m, const mjData& d, int site,
                      const mjtNum* point) noexcept {
  const mjtNum* origin = At(d.site_xpos, 3, site);
  const mjtNum* rotation = At(d.site_xmat, 9, site);
  const mjtNum* half = At(m.site_size, 3, site);
  if (!IsFinite(point, 3) || !IsFinite(origin, 3) || !IsFinite(rotation, 9) ||
      !IsFinite(half, 3)) {
    return false;
  }
  const std::array<mjtNum, 3> delta = {
      point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
  for (int k = 0; k < 3; ++k) {
    const mjtNum local = rotation[k] * delta[0] + rotation[3 + k] * delta[1] +
                         rotation[6 + k] * delta[2];
    if (!(std::fabs(local) <= half[k])) return false;
  }
  return true;
}

inline std::array<double, 3> RotateLocalToWorld(
    const mjtNum* mat, const std::array<double, 3>& v) noexcept {
  return {
      mat[0] * v[0] + mat[1] * v[1] + mat[2] * v[2],
      mat[3] * v[0] + mat[4] * v[1] + mat[5] * v[2],
      mat[6] * v[0] + mat[7] * v[1] + mat[8] * v[2],
  };
}

inline std::array<double, 3> RotateWorldToLocal(
    const mjtNum* mat, const std::array<double, 3>& v) noexcept {
  return {
      mat[0] * v[0] + mat[3] * v[1] + mat[6] * v[2],
      mat[1] * v[0] + mat[4] * v[1] + mat[7] * v[2],
      mat[2] * v[0] + mat[5] * v[1] + mat[8] * v[2],
  };
}

inline std::array<double, 3> Cross3(const std::array<double, 3>& a,
                                    const std::array<double, 3>& b) noexcept {
  return {
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  };
}

inline double Norm3(const std::array<double, 3>& v) noexcept {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline void ScaleToLimit(std::array<double, 3>& v, double limit) noexcept {
  const double mag = Norm3(v);
  if (mag > limit && mag > 0.0 && std::isfinite(mag)) {
    const double s = limit / mag;
    v[0] *= s;
    v[1] *= s;
    v[2] *= s;
  }
}

inline void NormalizeQuat(std::array<double, 4>& q) noexcept {
  const double n =
      std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (std::isfinite(n) && n > 1e-12) {
    q[0] /= n;
    q[1] /= n;
    q[2] /= n;
    q[3] /= n;
  } else {
    q = {1.0, 0.0, 0.0, 0.0};
  }
}

inline std::array<double, 3> QuatErrorWorldAxisAngle(
    const std::array<double, 4>& q_target, const mjtNum* q_current) noexcept {
  std::array<double, 4> q_cur = {q_current[0], q_current[1], q_current[2],
                                 q_current[3]};
  NormalizeQuat(q_cur);
  std::array<double, 4> q_cur_inv{};
  mju_negQuat(q_cur_inv.data(), q_cur.data());
  std::array<double, 4> q_err{};
  mju_mulQuat(q_err.data(), q_target.data(), q_cur_inv.data());
  if (q_err[0] < 0.0) {
    for (double& c : q_err) c = -c;
  }
  const double sin_half = std::sqrt(q_err[1] * q_err[1] + q_err[2] * q_err[2] +
                                    q_err[3] * q_err[3]);
  if (!(sin_half > 1e-12)) {
    return {2.0 * q_err[1], 2.0 * q_err[2], 2.0 * q_err[3]};
  }
  const double angle = 2.0 * std::atan2(sin_half, q_err[0]);
  const double scale = angle / sin_half;
  return {q_err[1] * scale, q_err[2] * scale, q_err[3] * scale};
}

// Computes the relative hold-to-piece quaternion upon grasp capture. When
// `spec.align_hold` is true, aligns the piece's local +Z axis coaxially with
// hold_site's local +Z axis while preserving which end entered first (180 deg
// rotation about X when dot(piece_z, hold_z) < 0 so it never flips
// end-for-end).
inline std::array<double, 4> ComputeGraspRelQuat(
    const ManipulatorRules::Spec& spec, const mjtNum* hold_mat,
    const mjtNum* piece_quat) noexcept {
  std::array<double, 4> q_piece = {piece_quat[0], piece_quat[1], piece_quat[2],
                                   piece_quat[3]};
  NormalizeQuat(q_piece);
  if (spec.align_hold) {
    constexpr std::array<mjtNum, 3> kUnitZ = {0.0, 0.0, 1.0};
    std::array<mjtNum, 3> piece_z{};
    mju_rotVecQuat(piece_z.data(), kUnitZ.data(), q_piece.data());
    const double z_dot = piece_z[0] * hold_mat[2] + piece_z[1] * hold_mat[5] +
                         piece_z[2] * hold_mat[8];
    if (z_dot < 0.0) {
      return {0.0, 1.0, 0.0, 0.0};
    }
    return {1.0, 0.0, 0.0, 0.0};
  }
  std::array<double, 4> q_hold{};
  mju_mat2Quat(q_hold.data(), hold_mat);
  std::array<double, 4> q_hold_inv{};
  mju_negQuat(q_hold_inv.data(), q_hold.data());
  std::array<double, 4> rel_quat{};
  mju_mulQuat(rel_quat.data(), q_hold_inv.data(), q_piece.data());
  NormalizeQuat(rel_quat);
  return rel_quat;
}

inline bool GateSatisfied(const mjData& data,
                          const ManipulatorRules::Spec& spec) noexcept {
  if (spec.gate_qpos < 0) return true;
  const double pos = data.qpos[spec.gate_qpos];
  if (!std::isfinite(pos)) return false;
  if (spec.min_gate_position.has_value() && !(pos >= *spec.min_gate_position)) {
    return false;
  }
  if (spec.max_gate_position.has_value() && !(pos <= *spec.max_gate_position)) {
    return false;
  }
  return true;
}

inline bool RollerCaptureSatisfied(
    const mjData& data, const ManipulatorRules::Spec& spec) noexcept {
  if (spec.roller_dof >= 0) {
    const double vel = spec.roller_sign * data.qvel[spec.roller_dof];
    if (!std::isfinite(vel)) return false;
    if (spec.min_roller_speed_radps > 0.0) {
      if (!(vel >= spec.min_roller_speed_radps)) return false;
    } else if (spec.eject_speed_radps.has_value()) {
      if (!(vel > -*spec.eject_speed_radps)) return false;
    }
  }
  if (spec.aux_roller_dof >= 0) {
    const double vel = spec.aux_roller_sign * data.qvel[spec.aux_roller_dof];
    if (!std::isfinite(vel)) return false;
    if (spec.aux_min_roller_speed_radps > 0.0) {
      if (!(vel >= spec.aux_min_roller_speed_radps)) return false;
    } else if (!(vel > 0.0)) {
      return false;
    }
  }
  return true;
}

inline bool CaptureGatesSatisfied(const mjData& data,
                                  const ManipulatorRules::Spec& spec) noexcept {
  return GateSatisfied(data, spec) && RollerCaptureSatisfied(data, spec);
}

inline bool ForwardFeedActive(const mjData& data,
                              const ManipulatorRules::Spec& spec) noexcept {
  if (spec.feed_dof < 0) return false;
  const double vel = spec.feed_sign * data.qvel[spec.feed_dof];
  if (!std::isfinite(vel)) return false;
  const bool main_ok = spec.min_feed_speed_radps > 0.0
                           ? vel >= spec.min_feed_speed_radps
                           : vel > 0.0;
  if (!main_ok) return false;
  if (spec.aux_feed_dof >= 0) {
    const double aux_vel = spec.aux_feed_sign * data.qvel[spec.aux_feed_dof];
    if (!std::isfinite(aux_vel)) return false;
    const bool aux_ok = spec.aux_min_feed_speed_radps > 0.0
                            ? aux_vel >= spec.aux_min_feed_speed_radps
                            : aux_vel > 0.0;
    if (!aux_ok) return false;
  }
  return true;
}

inline bool ReverseEjectActive(const mjData& data,
                               const ManipulatorRules::Spec& spec) noexcept {
  if (!spec.eject_speed_radps.has_value()) return false;
  const double threshold = *spec.eject_speed_radps;
  if (spec.roller_dof >= 0) {
    const double vel = spec.roller_sign * data.qvel[spec.roller_dof];
    if (!std::isfinite(vel) || !(vel <= -threshold)) return false;
    if (spec.aux_roller_dof >= 0) {
      const double aux_vel =
          spec.aux_roller_sign * data.qvel[spec.aux_roller_dof];
      const double aux_thresh =
          spec.aux_min_roller_speed_radps > 0.0
              ? std::min(threshold, spec.aux_min_roller_speed_radps)
              : threshold;
      if (!std::isfinite(aux_vel) || !(aux_vel <= -aux_thresh)) return false;
    }
    return true;
  }
  if (spec.feed_dof >= 0) {
    const double vel = spec.feed_sign * data.qvel[spec.feed_dof];
    return std::isfinite(vel) && vel <= -threshold;
  }
  return false;
}

inline double ResistiveDragTorque(double qvel, double nominal_nm) noexcept {
  if (!std::isfinite(qvel) || nominal_nm <= 0.0) return 0.0;
  const double speed = std::fabs(qvel);
  if (!(speed > 1e-3)) return 0.0;
  const double ramp = std::clamp(speed / 5.0, 0.0, 1.0);
  return (qvel > 0.0 ? -1.0 : 1.0) * nominal_nm * ramp;
}

}  // namespace talos::simulation::mujoco::manip_internal
