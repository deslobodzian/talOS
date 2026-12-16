#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "talOS/simulation/mujoco/scripted_shooter_internal.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco::internal {

namespace {

template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

bool IsFinite(const mjtNum* values, int count) {
  for (int k = 0; k < count; ++k) {
    if (!std::isfinite(values[k])) return false;
  }
  return true;
}

bool SegmentEnters(const mjModel& m, const mjData& d, int geom,
                   const mjtNum* from, const mjtNum* along) {
  mjtNum x = -1.0;
  switch (m.geom_type[geom]) {
    case mjGEOM_MESH:
      x = mj_rayMesh(&m, &d, geom, from, along, nullptr);
      break;
    case mjGEOM_HFIELD:
      x = mj_rayHfield(&m, &d, geom, from, along, nullptr);
      break;
    case mjGEOM_SPHERE:
    case mjGEOM_CAPSULE:
    case mjGEOM_ELLIPSOID:
    case mjGEOM_CYLINDER:
    case mjGEOM_BOX:
      x = mju_rayGeom(At(d.geom_xpos, 3, geom), At(d.geom_xmat, 9, geom),
                      At(m.geom_size, 3, geom), from, along, m.geom_type[geom],
                      nullptr);
      break;
    default:
      return false;
  }
  return x >= 0.0 && x <= 1.0;
}

double SegmentSegmentDistSq(const std::array<mjtNum, 3>& p0,
                            const std::array<mjtNum, 3>& p1,
                            const std::array<mjtNum, 3>& q0,
                            const std::array<mjtNum, 3>& q1) noexcept {
  const std::array<double, 3> d1 = {p1[0] - p0[0], p1[1] - p0[1],
                                    p1[2] - p0[2]};
  const std::array<double, 3> d2 = {q1[0] - q0[0], q1[1] - q0[1],
                                    q1[2] - q0[2]};
  const std::array<double, 3> r = {p0[0] - q0[0], p0[1] - q0[1], p0[2] - q0[2]};
  const double a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
  const double e = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
  const double f = d2[0] * r[0] + d2[1] * r[1] + d2[2] * r[2];
  constexpr double kEps = 1e-12;
  double s = 0.0;
  double t = 0.0;
  if (a <= kEps && e <= kEps) {
    return r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
  }
  if (a <= kEps) {
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1[0] * r[0] + d1[1] * r[1] + d1[2] * r[2];
    if (e <= kEps) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
      const double denom = a * e - b * b;
      s = denom > kEps ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  const double dx = p0[0] + d1[0] * s - (q0[0] + d2[0] * t);
  const double dy = p0[1] + d1[1] * s - (q0[1] + d2[1] * t);
  const double dz = p0[2] + d1[2] * s - (q0[2] + d2[2] * t);
  return dx * dx + dy * dy + dz * dz;
}

double SegmentBoxDistSq(const std::array<double, 3>& a,
                        const std::array<double, 3>& b,
                        const mjtNum e[3]) noexcept {
  const std::array<double, 3> d = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  std::array<double, 8> knots{};
  int n = 0;
  knots[n++] = 0.0;
  knots[n++] = 1.0;
  for (int k = 0; k < 3; ++k) {
    if (std::fabs(d[k]) <= 1e-15) continue;
    for (const double face :
         {-static_cast<double>(e[k]), static_cast<double>(e[k])}) {
      const double t = (face - a[k]) / d[k];
      if (t > 0.0 && t < 1.0 && n < static_cast<int>(knots.size())) {
        knots[n++] = t;
      }
    }
  }
  for (int i = 1; i < n; ++i) {
    const double key = knots[i];
    int j = i - 1;
    while (j >= 0 && knots[j] > key) {
      knots[j + 1] = knots[j];
      --j;
    }
    knots[j + 1] = key;
  }

  auto eval = [&](double t) {
    double dist2 = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double p = a[k] + t * d[k];
      const double over = std::max(0.0, std::fabs(p) - e[k]);
      dist2 += over * over;
    }
    return dist2;
  };

  double best = std::min(eval(0.0), eval(1.0));
  for (int i = 0; i + 1 < n; ++i) {
    const double t0 = knots[i];
    const double t1 = knots[i + 1];
    if (t1 - t0 <= 1e-15) continue;
    const double tm = 0.5 * (t0 + t1);
    double qa = 0.0;
    double qb = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double pm = a[k] + tm * d[k];
      if (pm > e[k]) {
        qa += d[k] * d[k];
        qb += (a[k] - e[k]) * d[k];
      } else if (pm < -e[k]) {
        qa += d[k] * d[k];
        qb += (a[k] + e[k]) * d[k];
      }
    }
    const double t_star = qa > 1e-18 ? std::clamp(-qb / qa, t0, t1) : t0;
    best = std::min(best, eval(t_star));
    best = std::min(best, eval(t1));
  }
  return best;
}

int FirstOverlap(const mjModel& m, mjData& d, int own, int body, int robot_root,
                 const std::array<mjtNum, 3>& centre, mjtNum own_bound) {
  const EffectiveGeomContact own_c = GetEffectiveGeomContact(m, d, own);
  if (own_c.contype == 0 && own_c.conaffinity == 0) return kNoOverlap;
  for (int other = 0; other < m.ngeom; ++other) {
    const int other_body = m.geom_bodyid[other];
    if (other_body == body || m.body_rootid[other_body] == robot_root) {
      continue;
    }
    const EffectiveGeomContact other_c = GetEffectiveGeomContact(m, d, other);
    if ((own_c.contype & other_c.conaffinity) == 0 &&
        (other_c.contype & own_c.conaffinity) == 0) {
      continue;
    }
    const mjtNum other_bound = m.geom_rbound[other];
    if (own_bound > 0.0 && other_bound > 0.0) {
      const mjtNum* at = At(d.geom_xpos, 3, other);
      const mjtNum reach = own_bound + other_bound;
      const mjtNum dx = at[0] - centre[0];
      const mjtNum dy = at[1] - centre[1];
      const mjtNum dz = at[2] - centre[2];
      if (dx * dx + dy * dy + dz * dz > reach * reach) continue;
    }
    if (mj_geomDistance(&m, &d, own, other, 0.0, nullptr) < 0.0) return other;
  }
  return kNoOverlap;
}

int SweptOverlap(const mjModel& m, mjData& d, int own, int body, int robot_root,
                 const mjtNum* travel) {
  const mjtNum radius = m.geom_rbound[own];
  const mjtNum length = mju_norm3(travel);
  if (!(radius > 0.0 && std::isfinite(radius)) ||
      !(length > 0.0 && std::isfinite(length))) {
    return kNoOverlap;
  }
  const EffectiveGeomContact own_c = GetEffectiveGeomContact(m, d, own);
  if (own_c.contype == 0 && own_c.conaffinity == 0) return kNoOverlap;

  mjtNum* pose = At(d.geom_xpos, 3, own);
  const std::array<mjtNum, 3> p0 = {pose[0], pose[1], pose[2]};
  const std::array<mjtNum, 3> p1 = {p0[0] + travel[0], p0[1] + travel[1],
                                    p0[2] + travel[2]};
  const std::array<mjtNum, 3> middle = {p0[0] + 0.5 * travel[0],
                                        p0[1] + 0.5 * travel[1],
                                        p0[2] + 0.5 * travel[2]};
  if (!IsFinite(p1.data(), 3) || !IsFinite(middle.data(), 3)) return kNotFinite;
  const mjtNum swept_bound = radius + 0.5 * length;
  const double radius_sq = static_cast<double>(radius) * radius;

  for (int other = 0; other < m.ngeom; ++other) {
    const int other_body = m.geom_bodyid[other];
    if (other_body == body || m.body_rootid[other_body] == robot_root) {
      continue;
    }
    const EffectiveGeomContact other_c = GetEffectiveGeomContact(m, d, other);
    if ((own_c.contype & other_c.conaffinity) == 0 &&
        (other_c.contype & own_c.conaffinity) == 0) {
      continue;
    }
    const mjtNum other_bound = m.geom_rbound[other];
    const mjtNum* other_pos = At(d.geom_xpos, 3, other);
    if (other_bound > 0.0) {
      const mjtNum reach = swept_bound + other_bound;
      const mjtNum dx = other_pos[0] - middle[0];
      const mjtNum dy = other_pos[1] - middle[1];
      const mjtNum dz = other_pos[2] - middle[2];
      if (dx * dx + dy * dy + dz * dz > reach * reach) continue;
    }
    if (SegmentEnters(m, d, other, p0.data(), travel)) return other;

    const mjtNum* other_mat = At(d.geom_xmat, 9, other);
    const mjtNum* other_size = At(m.geom_size, 3, other);
    switch (m.geom_type[other]) {
      case mjGEOM_PLANE: {
        const std::array<double, 3> n = {other_mat[2], other_mat[5],
                                         other_mat[8]};
        const double s0 = (p0[0] - other_pos[0]) * n[0] +
                          (p0[1] - other_pos[1]) * n[1] +
                          (p0[2] - other_pos[2]) * n[2];
        const double s1 = (p1[0] - other_pos[0]) * n[0] +
                          (p1[1] - other_pos[1]) * n[1] +
                          (p1[2] - other_pos[2]) * n[2];
        if (std::min(s0, s1) < radius) return other;
        break;
      }
      case mjGEOM_SPHERE: {
        const std::array<mjtNum, 3> c = {other_pos[0], other_pos[1],
                                         other_pos[2]};
        const double dist2 = SegmentSegmentDistSq(p0, p1, c, c);
        const double sum_r = static_cast<double>(radius) + other_size[0];
        if (dist2 < sum_r * sum_r) return other;
        break;
      }
      case mjGEOM_CAPSULE: {
        const double half = other_size[1];
        const std::array<mjtNum, 3> q0 = {other_pos[0] - half * other_mat[2],
                                          other_pos[1] - half * other_mat[5],
                                          other_pos[2] - half * other_mat[8]};
        const std::array<mjtNum, 3> q1 = {other_pos[0] + half * other_mat[2],
                                          other_pos[1] + half * other_mat[5],
                                          other_pos[2] + half * other_mat[8]};
        const double dist2 = SegmentSegmentDistSq(p0, p1, q0, q1);
        const double sum_r = static_cast<double>(radius) + other_size[0];
        if (dist2 < sum_r * sum_r) return other;
        break;
      }
      case mjGEOM_BOX: {
        auto to_local = [&](const std::array<mjtNum, 3>& pt) {
          const double dx = pt[0] - other_pos[0];
          const double dy = pt[1] - other_pos[1];
          const double dz = pt[2] - other_pos[2];
          return std::array<double, 3>{
              other_mat[0] * dx + other_mat[3] * dy + other_mat[6] * dz,
              other_mat[1] * dx + other_mat[4] * dy + other_mat[7] * dz,
              other_mat[2] * dx + other_mat[5] * dy + other_mat[8] * dz,
          };
        };
        if (SegmentBoxDistSq(to_local(p0), to_local(p1), other_size) <
            radius_sq) {
          return other;
        }
        break;
      }
      default: {
        const int samples = std::clamp(
            static_cast<int>(std::ceil(length / (0.25 * radius))), 2, 32);
        bool hit = false;
        for (int s = 1; s <= samples; ++s) {
          const double frac = static_cast<double>(s) / samples;
          pose[0] = p0[0] + frac * travel[0];
          pose[1] = p0[1] + frac * travel[1];
          pose[2] = p0[2] + frac * travel[2];
          if (mj_geomDistance(&m, &d, own, other, 0.0, nullptr) < 0.0) {
            hit = true;
            break;
          }
        }
        pose[0] = p0[0];
        pose[1] = p0[1];
        pose[2] = p0[2];
        if (hit) return other;
        break;
      }
    }
  }
  return kNoOverlap;
}

}  // namespace

int ExitOverlapsWorld(const mjModel& m, mjData& d, int robot_root, int body,
                      const mjtNum* exit, const mjtNum* travel) {
  if ((m.opt.disableflags & (mjDSBL_CONTACT | mjDSBL_CONSTRAINT)) != 0) {
    return kNoOverlap;
  }
  const mjtNum* origin = At(d.xpos, 3, body);
  if (!IsFinite(origin, 3) || !IsFinite(exit, 3)) return kNotFinite;
  const int first = m.body_geomadr[body];
  const int count = m.body_geomnum[body];
  if (first < 0 || count <= 0) return kNoOverlap;
  for (int own = first; own < first + count && own < m.ngeom; ++own) {
    const EffectiveGeomContact own_c = GetEffectiveGeomContact(m, d, own);
    if (own_c.contype == 0 && own_c.conaffinity == 0) continue;
    mjtNum* pose = At(d.geom_xpos, 3, own);
    const std::array<mjtNum, 3> saved = {pose[0], pose[1], pose[2]};
    std::array<mjtNum, 3> moved{};
    for (int k = 0; k < 3; ++k) moved[k] = saved[k] + (exit[k] - origin[k]);
    if (!IsFinite(moved.data(), 3)) return kNotFinite;
    for (int k = 0; k < 3; ++k) pose[k] = moved[k];
    int overlaps =
        FirstOverlap(m, d, own, body, robot_root, moved, m.geom_rbound[own]);
    if (overlaps == kNoOverlap) {
      overlaps = SweptOverlap(m, d, own, body, robot_root, travel);
    }
    for (int k = 0; k < 3; ++k) pose[k] = saved[k];
    if (overlaps != kNoOverlap) return overlaps;
  }
  return kNoOverlap;
}

}  // namespace talos::simulation::mujoco::internal
