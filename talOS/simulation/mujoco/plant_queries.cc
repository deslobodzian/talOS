#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_internal.h"

namespace talos::simulation::mujoco {

namespace {

using internal::At;
using internal::kTwoPi;

double Dot3(const mjtNum* a, const mjtNum* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void Cross3(const mjtNum* a, const mjtNum* b, mjtNum out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

// True when `body` equals `ancestor` or descends from `ancestor` (for a
// non-world body > 0). Used so `ignore_body_id = robot_root_body()` skips the
// whole robot subtree (chassis and child mechanism bodies) rather than only
// geoms directly on the root body.
bool IsBodyInSubtree(const mjModel* m, int body, int ancestor) {
  if (ancestor <= 0 || ancestor >= m->nbody || body <= 0 || body >= m->nbody) {
    return false;
  }
  // Fast O(1) tree check using MuJoCo's precomputed kinematic root id; handles
  // robot_root_body() (a top-level root) and cross-tree hits without walking.
  if (m->body_rootid[body] != m->body_rootid[ancestor]) return false;
  if (ancestor == m->body_rootid[ancestor]) return true;
  int current = body;
  while (current > 0 && current < m->nbody) {
    if (current == ancestor) return true;
    const int parent = m->body_parentid[current];
    if (parent == current) break;
    current = parent;
  }
  return false;
}

constexpr double kRayAabbPadM = 1e-6;
constexpr double kRayDirAxisEps = 1e-15;
// How far site field_centre may sit from the origin: rounding, not offset.
constexpr double kFieldCentreToleranceM = 1e-6;

bool RaySegmentHitsAabb(const double origin[3], const double dir[3],
                        const double inv_dir[3], const bool axis_parallel[3],
                        double max_t, const std::array<double, 3>& bmin,
                        const std::array<double, 3>& bmax) noexcept {
  double tmin = 0.0;
  double tmax = max_t;
  for (int k = 0; k < 3; ++k) {
    if (axis_parallel[k]) {
      if (origin[k] < bmin[k] || origin[k] > bmax[k]) return false;
      continue;
    }
    double t0 = (bmin[k] - origin[k]) * inv_dir[k];
    double t1 = (bmax[k] - origin[k]) * inv_dir[k];
    if (dir[k] < 0.0) std::swap(t0, t1);
    if (t0 > tmin) tmin = t0;
    if (t1 < tmax) tmax = t1;
    if (tmax < tmin) return false;
  }
  return true;
}

// Exact match for MuJoCo's ray_sphere / ray_quad (engine_ray.c) for a unit ray
// direction `unit_dir` (`a = 1`). Returns true iff an intersection exists in
// `[0, max_t)`.
bool UnitRayHitsSphereBefore(const double origin[3], const double unit_dir[3],
                             const mjtNum center[3], double radius_sq,
                             double max_t) noexcept {
  const double ox = origin[0] - center[0];
  const double oy = origin[1] - center[1];
  const double oz = origin[2] - center[2];
  const double b = unit_dir[0] * ox + unit_dir[1] * oy + unit_dir[2] * oz;
  const double c = ox * ox + oy * oy + oz * oz - radius_sq;
  const double det = b * b - c;
  if (det < 0.0) return false;
  const double s = std::sqrt(det);
  const double x0 = -b - s;
  if (x0 >= 0.0) return x0 < max_t;
  const double x1 = -b + s;
  return x1 >= 0.0 && x1 < max_t;
}

// Returns true iff the ray segment `[0, max_t]` intersects the solid ball
// `|p - center| <= sqrt(radius_sq)` (conservative bounding-sphere pre-check).
bool UnitRaySegmentIntersectsBall(const double origin[3],
                                  const double unit_dir[3],
                                  const mjtNum center[3], double radius_sq,
                                  double max_t) noexcept {
  const double ox = origin[0] - center[0];
  const double oy = origin[1] - center[1];
  const double oz = origin[2] - center[2];
  const double c = ox * ox + oy * oy + oz * oz - radius_sq;
  if (c <= 0.0) return true;  // origin inside bounding ball
  const double b = unit_dir[0] * ox + unit_dir[1] * oy + unit_dir[2] * oz;
  if (b > 0.0) return false;  // pointing away from ball
  const double det = b * b - c;
  if (det < 0.0) return false;
  const double x0 = -b - std::sqrt(det);
  return x0 < max_t;
}

mjtNum IntersectRayGeom(const mjModel* m, const mjData* d, int geom, int type,
                        const mjtNum pnt[3], const mjtNum unit_dir[3]) {
  if (type == mjGEOM_MESH) {
    return mj_rayMesh(m, d, geom, pnt, unit_dir, nullptr);
  }
  if (type == mjGEOM_HFIELD) {
    return mj_rayHfield(m, d, geom, pnt, unit_dir, nullptr);
  }
  return mju_rayGeom(At(d->geom_xpos, 3, geom), At(d->geom_xmat, 9, geom),
                     At(m->geom_size, 3, geom), pnt, unit_dir, type, nullptr);
}

}  // namespace

void MujocoPlant::BuildRayIndex() {
  ray_static_geoms_.clear();
  ray_dynamic_spheres_.clear();
  ray_dynamic_other_.clear();
  ray_use_fallback_ = false;
  if (!model_ || !data_) return;
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  // Match IsRayClearIgnoringBody's kGeomGroup = {1, 1, 1, 0, 0, 0} and
  // MuJoCo's ray_eliminate visibility rules once at MakePlant.
  for (int g = 0; g < m->ngeom; ++g) {
    const int group = std::clamp(m->geom_group[g], 0, mjNGROUP - 1);
    if (group > 2) continue;
    const int matid = m->geom_matid[g];
    if (matid < 0 && m->geom_rgba[4 * g + 3] == 0.0F) continue;
    if (matid >= 0 && matid < m->nmat && m->mat_rgba[4 * matid + 3] == 0.0F) {
      continue;
    }
    const int type = m->geom_type[g];
    if (type == mjGEOM_SDF) {
      ray_use_fallback_ = true;
      return;
    }
    const int body = m->geom_bodyid[g];
    const int root_id =
        (body >= 0 && body < m->nbody) ? m->body_rootid[body] : 0;
    const bool is_static =
        (body >= 0 && body < m->nbody) && m->body_weldid[body] == 0;
    if (is_static) {
      RayStaticGeom entry;
      entry.geom = g;
      entry.body = body;
      entry.type = type;
      const mjtNum* pos = At(d->geom_xpos, 3, g);
      const mjtNum* mat = At(d->geom_xmat, 9, g);
      const mjtNum* size = At(m->geom_size, 3, g);
      if (type == mjGEOM_PLANE) {
        entry.has_finite_aabb = false;
      } else if (type == mjGEOM_SPHERE && std::isfinite(size[0]) &&
                 size[0] >= 0.0) {
        const double r = size[0] + kRayAabbPadM;
        entry.has_finite_aabb = true;
        entry.aabb_min = {pos[0] - r, pos[1] - r, pos[2] - r};
        entry.aabb_max = {pos[0] + r, pos[1] + r, pos[2] + r};
      } else if (type == mjGEOM_BOX && std::isfinite(size[0]) &&
                 std::isfinite(size[1]) && std::isfinite(size[2])) {
        entry.has_finite_aabb = true;
        for (int k = 0; k < 3; ++k) {
          const double ext = std::fabs(mat[3 * k + 0]) * size[0] +
                             std::fabs(mat[3 * k + 1]) * size[1] +
                             std::fabs(mat[3 * k + 2]) * size[2] + kRayAabbPadM;
          entry.aabb_min[k] = pos[k] - ext;
          entry.aabb_max[k] = pos[k] + ext;
        }
      } else {
        const double rb = m->geom_rbound[g];
        if (std::isfinite(rb) && rb > 0.0) {
          const double r = rb + kRayAabbPadM;
          entry.has_finite_aabb = true;
          entry.aabb_min = {pos[0] - r, pos[1] - r, pos[2] - r};
          entry.aabb_max = {pos[0] + r, pos[1] + r, pos[2] + r};
        }
      }
      ray_static_geoms_.push_back(entry);
    } else if (type == mjGEOM_SPHERE) {
      const double r = At(m->geom_size, 3, g)[0];
      if (!std::isfinite(r) || !(r > 0.0)) continue;
      ray_dynamic_spheres_.push_back(RayDynamicSphere{
          .geom = g,
          .body = body,
          .root_id = root_id,
          .radius = r,
          .radius_sq = r * r,
      });
    } else {
      const double rb = m->geom_rbound[g];
      ray_dynamic_other_.push_back(RayDynamicGeom{
          .geom = g,
          .body = body,
          .root_id = root_id,
          .type = type,
          .rbound = (std::isfinite(rb) && rb > 0.0) ? rb : 0.0,
      });
    }
  }
}

std::size_t MujocoPlant::QueryWheelContacts(
    std::span<WheelContactSample> out) const {
  if (!model_ || !data_ || failed_ || wheels_.empty() || out.empty()) {
    return 0;
  }
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  const std::size_t count = std::min(out.size(), wheels_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const SwerveWheel& wheel = wheels_[i];
    WheelContactSample sample{};
    sample.steer_rad = static_cast<float>(d->qpos[wheel.steer_qpos_adr]);
    sample.wheel_speed_rps =
        static_cast<float>(d->qvel[wheel.drive_dof_adr] / kTwoPi);
    double total_normal_n = 0.0;
    double weighted_slip = 0.0;
    bool wheel_vel_loaded = false;
    std::array<mjtNum, 6> wheel_vel{};
    for (int c = 0; c < d->ncon; ++c) {
      const mjContact& con = d->contact[c];
      if (con.exclude != 0 || con.efc_address < 0) continue;
      const bool is_g0 = con.geom[0] == wheel.wheel_geom;
      const bool is_g1 = con.geom[1] == wheel.wheel_geom;
      if (!is_g0 && !is_g1) continue;
      std::array<mjtNum, 6> force6{};
      mj_contactForce(m, d, c, force6.data());
      if (!std::isfinite(force6[0]) || !(force6[0] > 0.0)) continue;
      const double fn = force6[0];
      if (!wheel_vel_loaded) {
        mj_objectVelocity(m, d, mjOBJ_XBODY, wheel.wheel_body, wheel_vel.data(),
                          /*flg_local=*/0);
        wheel_vel_loaded = true;
      }
      // Lever arm from the wheel body origin (where mjOBJ_XBODY evaluates
      // wheel_vel) directly to the contact patch, handling arbitrary wheel
      // geom offsets and contact penetration without assuming geom == xpos.
      // Note: con.pos/force6 are from the most recent mj_step solve while
      // d->xpos and wheel_vel are refreshed post-step (one-substep phase).
      const mjtNum* wheel_pos = At(d->xpos, 3, wheel.wheel_body);
      const std::array<mjtNum, 3> r_wheel = {
          con.pos[0] - wheel_pos[0],
          con.pos[1] - wheel_pos[1],
          con.pos[2] - wheel_pos[2],
      };
      std::array<mjtNum, 3> omega_x_r{};
      Cross3(wheel_vel.data(), r_wheel.data(), omega_x_r.data());
      std::array<mjtNum, 3> v_rel = {
          wheel_vel[3] + omega_x_r[0],
          wheel_vel[4] + omega_x_r[1],
          wheel_vel[5] + omega_x_r[2],
      };
      const int other_geom = is_g0 ? con.geom[1] : con.geom[0];
      const int other_body = (other_geom >= 0 && other_geom < m->ngeom)
                                 ? m->geom_bodyid[other_geom]
                                 : 0;
      if (other_body > 0 && other_body < m->nbody) {
        std::array<mjtNum, 6> other_vel{};
        mj_objectVelocity(m, d, mjOBJ_XBODY, other_body, other_vel.data(),
                          /*flg_local=*/0);
        const mjtNum* other_pos = At(d->xpos, 3, other_body);
        const std::array<mjtNum, 3> r_other = {
            con.pos[0] - other_pos[0],
            con.pos[1] - other_pos[1],
            con.pos[2] - other_pos[2],
        };
        std::array<mjtNum, 3> other_cross{};
        Cross3(other_vel.data(), r_other.data(), other_cross.data());
        for (int k = 0; k < 3; ++k) {
          v_rel[k] -= (other_vel[3 + k] + other_cross[k]);
        }
      }
      const double vt1 = Dot3(v_rel.data(), con.frame + 3);
      const double vt2 = Dot3(v_rel.data(), con.frame + 6);
      const double slip = std::hypot(vt1, vt2);
      total_normal_n += fn;
      if (std::isfinite(slip)) weighted_slip += fn * slip;
    }
    sample.normal_force_n = static_cast<float>(total_normal_n);
    sample.slip_mps = total_normal_n > 0.0
                          ? static_cast<float>(weighted_slip / total_normal_n)
                          : 0.0F;
    out[i] = sample;
  }
  return count;
}

bool MujocoPlant::IsRayClear(const double origin[3], const double target[3],
                             double backing_clearance_m,
                             int ignore_body_id) const {
  return IsRayClearIgnoringBody(origin, target, ignore_body_id,
                                /*target_ignore_body_id=*/-1,
                                backing_clearance_m);
}

bool MujocoPlant::IsRayClearIgnoringBody(const double origin[3],
                                         const double target[3],
                                         int ego_ignore_body_id,
                                         int target_ignore_body_id,
                                         double backing_clearance_m) const {
  if (!model_ || !data_ || failed_ || origin == nullptr || target == nullptr) {
    return false;
  }
  if (!std::isfinite(backing_clearance_m) || backing_clearance_m < 0.0) {
    return false;
  }
  for (int k = 0; k < 3; ++k) {
    if (!std::isfinite(origin[k]) || !std::isfinite(target[k])) return false;
  }
  const double dx = target[0] - origin[0];
  const double dy = target[1] - origin[1];
  const double dz = target[2] - origin[2];
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (!std::isfinite(dist)) return false;
  constexpr double kMinRayDistM = 1e-9;
  if (dist <= kMinRayDistM || dist <= backing_clearance_m) return true;
  const double max_hit_dist_m = dist - backing_clearance_m;
  const std::array<mjtNum, 3> unit_dir = {dx / dist, dy / dist, dz / dist};
  const mjModel* m = model_.get();
  const mjData* d = data_.get();

  if (ray_use_fallback_) {
    // Fallback for SDF geoms (which use MuJoCo's internal ray_sdf).
    constexpr std::array<mjtByte, mjNGROUP> kGeomGroup = {1, 1, 1, 0, 0, 0};
    constexpr int kMaxIgnoredSubtreeHits = 32;
    constexpr double kRayAdvanceEpsM = 1e-5;
    const int mj_body_exclude =
        ego_ignore_body_id > 0 ? ego_ignore_body_id : -1;
    double traveled_m = 0.0;
    for (int attempt = 0; attempt < kMaxIgnoredSubtreeHits; ++attempt) {
      const std::array<mjtNum, 3> pnt = {
          origin[0] + traveled_m * unit_dir[0],
          origin[1] + traveled_m * unit_dir[1],
          origin[2] + traveled_m * unit_dir[2],
      };
      int geomid = -1;
      const mjtNum hit =
          mj_ray(m, d, pnt.data(), unit_dir.data(), kGeomGroup.data(),
                 /*flg_static=*/1, mj_body_exclude, &geomid, nullptr);
      if (!(hit >= 0.0)) return true;
      const double total_hit_m = traveled_m + hit;
      if (!(total_hit_m < max_hit_dist_m)) return true;
      const int hit_body =
          (geomid >= 0 && geomid < m->ngeom) ? m->geom_bodyid[geomid] : -1;
      const bool ignore_ego = ego_ignore_body_id > 0 &&
                              IsBodyInSubtree(m, hit_body, ego_ignore_body_id);
      const bool ignore_carried =
          ego_ignore_body_id > 0 &&
          IsBodyInSubtree(m, ego_ignore_body_id, root_body_) &&
          IsBodyCarried(hit_body);
      const bool ignore_target =
          target_ignore_body_id > 0 &&
          IsBodyInSubtree(m, hit_body, target_ignore_body_id);
      if (ignore_ego || ignore_carried || ignore_target) {
        traveled_m = total_hit_m + kRayAdvanceEpsM;
        if (!(traveled_m < max_hit_dist_m)) return true;
        continue;
      }
      return false;
    }
    return false;
  }

  // Fast O(1) subtree skip parameters: top-level roots (e.g. robot_root_body_
  // or free-joint game pieces) match directly on body_rootid without walking.
  const bool has_ego = ego_ignore_body_id > 0 && ego_ignore_body_id < m->nbody;
  const int ego_root = has_ego ? m->body_rootid[ego_ignore_body_id] : -1;
  const bool ego_is_root = has_ego && ego_ignore_body_id == ego_root;
  const bool ego_is_robot = has_ego && ego_root == root_body_;
  const bool has_target =
      target_ignore_body_id > 0 && target_ignore_body_id < m->nbody;
  const int target_root =
      has_target ? m->body_rootid[target_ignore_body_id] : -1;
  const bool target_is_root =
      has_target && target_ignore_body_id == target_root;

  const auto is_ignored = [&](int body, int root_id) noexcept -> bool {
    if (body <= 0) return false;
    if (has_ego) {
      if (body == ego_ignore_body_id) return true;
      if (root_id == ego_root &&
          (ego_is_root || IsBodyInSubtree(m, body, ego_ignore_body_id))) {
        return true;
      }
      if (ego_is_robot && IsBodyCarried(body)) return true;
    }
    if (has_target) {
      if (body == target_ignore_body_id) return true;
      if (root_id == target_root &&
          (target_is_root || IsBodyInSubtree(m, body, target_ignore_body_id))) {
        return true;
      }
    }
    return false;
  };

  double inv_dir[3] = {0.0, 0.0, 0.0};
  bool axis_parallel[3] = {false, false, false};
  for (int k = 0; k < 3; ++k) {
    if (std::fabs(unit_dir[k]) < kRayDirAxisEps) {
      axis_parallel[k] = true;
    } else {
      inv_dir[k] = 1.0 / unit_dir[k];
    }
  }

  // 1. Static field/worldbody geoms first: most occlusions hit walls/hubs, and
  // precomputed world AABBs reject non-intersecting boxes in a few comparisons.
  for (const RayStaticGeom& entry : ray_static_geoms_) {
    if (entry.body > 0 && is_ignored(entry.body, m->body_rootid[entry.body])) {
      continue;
    }
    if (entry.has_finite_aabb &&
        !RaySegmentHitsAabb(origin, unit_dir.data(), inv_dir, axis_parallel,
                            max_hit_dist_m, entry.aabb_min, entry.aabb_max)) {
      continue;
    }
    const mjtNum hit =
        IntersectRayGeom(m, d, entry.geom, entry.type, origin, unit_dir.data());
    if (hit >= 0.0 && hit < max_hit_dist_m) return false;
  }

  // Ray-segment AABB for fast rejection of dynamic game-piece spheres.
  const double seg_end[3] = {
      origin[0] + max_hit_dist_m * unit_dir[0],
      origin[1] + max_hit_dist_m * unit_dir[1],
      origin[2] + max_hit_dist_m * unit_dir[2],
  };
  const double seg_min[3] = {
      std::min(origin[0], seg_end[0]),
      std::min(origin[1], seg_end[1]),
      std::min(origin[2], seg_end[2]),
  };
  const double seg_max[3] = {
      std::max(origin[0], seg_end[0]),
      std::max(origin[1], seg_end[1]),
      std::max(origin[2], seg_end[2]),
  };

  // 2. Dynamic sphere geoms (game pieces): segment AABB reject + inline
  // exact ray-sphere intersection.
  for (const RayDynamicSphere& entry : ray_dynamic_spheres_) {
    if (is_ignored(entry.body, entry.root_id)) continue;
    const mjtNum* c = At(d->geom_xpos, 3, entry.geom);
    const double r = entry.radius;
    if (c[0] + r < seg_min[0] || c[0] - r > seg_max[0] ||
        c[1] + r < seg_min[1] || c[1] - r > seg_max[1] ||
        c[2] + r < seg_min[2] || c[2] - r > seg_max[2]) {
      continue;
    }
    if (UnitRayHitsSphereBefore(origin, unit_dir.data(), c, entry.radius_sq,
                                max_hit_dist_m)) {
      return false;
    }
  }

  // 3. Other dynamic geoms (opponent robots, non-sphere mechanisms).
  for (const RayDynamicGeom& entry : ray_dynamic_other_) {
    if (is_ignored(entry.body, entry.root_id)) continue;
    if (entry.rbound > 0.0) {
      const mjtNum* c = At(d->geom_xpos, 3, entry.geom);
      const double r = entry.rbound + kRayAabbPadM;
      if (c[0] + r < seg_min[0] || c[0] - r > seg_max[0] ||
          c[1] + r < seg_min[1] || c[1] - r > seg_max[1] ||
          c[2] + r < seg_min[2] || c[2] - r > seg_max[2]) {
        continue;
      }
      if (!UnitRaySegmentIntersectsBall(origin, unit_dir.data(), c, r * r,
                                        max_hit_dist_m)) {
        continue;
      }
    }
    const mjtNum hit =
        IntersectRayGeom(m, d, entry.geom, entry.type, origin, unit_dir.data());
    if (hit >= 0.0 && hit < max_hit_dist_m) return false;
  }

  return true;
}

std::optional<FieldFloor> MujocoPlant::field_floor() const {
  if (!model_) return std::nullopt;
  const mjModel* m = model_.get();
  const int centre = mj_name2id(m, mjOBJ_SITE, "field_centre");
  if (centre < 0 || m->site_bodyid[centre] != 0) return std::nullopt;
  const mjtNum* pos = At(m->site_pos, 3, centre);
  const mjtNum* half_size = At(m->site_size, 3, centre);
  if (!(std::abs(pos[0]) <= kFieldCentreToleranceM &&
        std::abs(pos[1]) <= kFieldCentreToleranceM)) {
    std::ostringstream message;
    message << "field model: site field_centre is at (" << pos[0] << ", "
            << pos[1]
            << "), but the field frame's origin is the field centre (WPILib "
               "2027, +X toward the Blue wall); move the model there";
    throw std::invalid_argument(message.str());
  }
  if (m->site_type[centre] != mjGEOM_BOX || !std::isfinite(half_size[0]) ||
      !std::isfinite(half_size[1]) || half_size[0] <= 0.0 ||
      half_size[1] <= 0.0) {
    throw std::invalid_argument(
        "field model: site field_centre must be type=\"box\" with half the "
        "field's length and width as its first two sizes");
  }
  return FieldFloor{.length_m = 2.0 * half_size[0],
                    .width_m = 2.0 * half_size[1]};
}

StaticScene MujocoPlant::ExtractStaticScene() const {
  StaticScene scene;
  if (!model_ || !data_) return scene;
  const mjModel* m = model_.get();
  const mjData* d = data_.get();

  if (const std::optional<FieldFloor> floor = field_floor()) {
    scene.field_length_m = floor->length_m;
    scene.field_width_m = floor->width_m;
    scene.has_field_dimensions = true;
  }

  constexpr std::size_t kMaxSceneGeoms = 1024;
  constexpr std::size_t kMaxNameChars = 256;
  const auto clamp01 = [](double v) {
    if (!std::isfinite(v)) return 0.5;
    return std::clamp(v, 0.0, 1.0);
  };
  for (int g = 0; g < m->ngeom && scene.field_geoms.size() < kMaxSceneGeoms;
       ++g) {
    const int body = m->geom_bodyid[g];
    if (body < 0 || body >= m->nbody) continue;
    if (m->body_rootid[body] == root_body_) continue;
    if (m->body_weldid[body] != 0) continue;
    if ((m->geom_contype[g] & 1) == 0) continue;

    SceneGeom::Kind kind = SceneGeom::Kind::kBox;
    std::array<double, 3> size_m{};
    const mjtNum* gsize = At(m->geom_size, 3, g);
    switch (m->geom_type[g]) {
      case mjGEOM_BOX:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !std::isfinite(gsize[2]) || !(gsize[0] > 0.0) ||
            !(gsize[1] > 0.0) || !(gsize[2] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kBox;
        size_m = {gsize[0], gsize[1], gsize[2]};
        break;
      case mjGEOM_CYLINDER:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !(gsize[0] > 0.0) || !(gsize[1] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kCylinder;
        size_m = {gsize[0], gsize[1], 0.0};
        break;
      case mjGEOM_CAPSULE:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !(gsize[0] > 0.0) || !(gsize[1] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kCapsule;
        size_m = {gsize[0], gsize[1], 0.0};
        break;
      case mjGEOM_SPHERE:
        if (!std::isfinite(gsize[0]) || !(gsize[0] > 0.0)) continue;
        kind = SceneGeom::Kind::kSphere;
        size_m = {gsize[0], 0.0, 0.0};
        break;
      default:
        continue;
    }

    const mjtNum* xpos = At(d->geom_xpos, 3, g);
    const mjtNum* xmat = At(d->geom_xmat, 9, g);
    if (!std::isfinite(xpos[0]) || !std::isfinite(xpos[1]) ||
        !std::isfinite(xpos[2])) {
      continue;
    }
    std::array<mjtNum, 4> quat{1.0, 0.0, 0.0, 0.0};
    mju_mat2Quat(quat.data(), xmat);
    const double qnorm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] +
                                   quat[2] * quat[2] + quat[3] * quat[3]);
    if (!std::isfinite(qnorm) || !(qnorm > 1e-9)) {
      quat = {1.0, 0.0, 0.0, 0.0};
    } else {
      for (mjtNum& qv : quat) qv /= qnorm;
    }

    SceneGeom out;
    const char* raw_name = mj_id2name(m, mjOBJ_GEOM, g);
    out.name = (raw_name != nullptr && raw_name[0] != '\0')
                   ? std::string(raw_name)
                   : "geom_" + std::to_string(g);
    if (out.name.size() > kMaxNameChars) out.name.resize(kMaxNameChars);
    out.kind = kind;
    out.pos_m = {xpos[0], xpos[1], xpos[2]};
    out.quat_wxyz = {quat[0], quat[1], quat[2], quat[3]};
    out.size_m = size_m;
    const int matid = m->geom_matid[g];
    if (matid >= 0 && matid < m->nmat) {
      const float* rgba = At(m->mat_rgba, 4, matid);
      out.rgba = {clamp01(rgba[0]), clamp01(rgba[1]), clamp01(rgba[2]),
                  clamp01(rgba[3])};
    } else {
      const float* rgba = At(m->geom_rgba, 4, g);
      out.rgba = {clamp01(rgba[0]), clamp01(rgba[1]), clamp01(rgba[2]),
                  clamp01(rgba[3])};
    }
    scene.field_geoms.push_back(std::move(out));
  }

  // Extract robot frame/bumper/wheel/module anchors from root_body_ local
  // geoms and discovered swerve wheels.
  struct Aabb {
    bool valid{false};
    std::array<double, 3> lo{};
    std::array<double, 3> hi{};
    void Include(const std::array<double, 3>& center,
                 const std::array<double, 3>& half) {
      for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(center[k]) || !std::isfinite(half[k])) return;
      }
      if (!valid) {
        for (int k = 0; k < 3; ++k) {
          lo[k] = center[k] - half[k];
          hi[k] = center[k] + half[k];
        }
        valid = true;
        return;
      }
      for (int k = 0; k < 3; ++k) {
        lo[k] = std::min(lo[k], center[k] - half[k]);
        hi[k] = std::max(hi[k], center[k] + half[k]);
      }
    }
    std::array<double, 3> Extent() const {
      return {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
    }
  };
  Aabb frame_box;
  Aabb bumper_box;
  Aabb all_box;
  if (root_body_ > 0 && root_body_ < m->nbody) {
    const int g_start = m->body_geomadr[root_body_];
    const int g_end = g_start + m->body_geomnum[root_body_];
    for (int g = g_start; g < g_end && g < m->ngeom; ++g) {
      if (g < 0 || m->geom_contype[g] == 0) continue;
      const mjtNum* gpos = At(m->geom_pos, 3, g);
      const mjtNum* gquat = At(m->geom_quat, 4, g);
      const mjtNum* gsize = At(m->geom_size, 3, g);
      std::array<double, 3> half{};
      if (m->geom_type[g] == mjGEOM_BOX) {
        std::array<mjtNum, 9> rmat{};
        mju_quat2Mat(rmat.data(), gquat);
        for (int r = 0; r < 3; ++r) {
          half[r] = std::fabs(rmat[3 * r + 0]) * gsize[0] +
                    std::fabs(rmat[3 * r + 1]) * gsize[1] +
                    std::fabs(rmat[3 * r + 2]) * gsize[2];
        }
      } else {
        const double rb = m->geom_rbound[g];
        if (!std::isfinite(rb) || !(rb > 0.0)) continue;
        half = {rb, rb, rb};
      }
      const std::array<double, 3> center = {gpos[0], gpos[1], gpos[2]};
      all_box.Include(center, half);
      const char* raw_name = mj_id2name(m, mjOBJ_GEOM, g);
      const std::string_view name = raw_name != nullptr ? raw_name : "";
      if (name.starts_with("bumper_")) {
        bumper_box.Include(center, half);
      } else if (name.starts_with("rail_") || name == "belly") {
        frame_box.Include(center, half);
      }
    }
  }

  if (all_box.valid || !wheels_.empty()) {
    SceneRobot robot;
    const auto ensure_pos = [](std::array<double, 3> v, double min_v) {
      for (double& c : v) {
        if (!std::isfinite(c) || c < min_v) c = min_v;
      }
      return v;
    };
    if (frame_box.valid) {
      robot.frame_m = ensure_pos(frame_box.Extent(), 0.05);
    } else if (all_box.valid) {
      robot.frame_m = ensure_pos(all_box.Extent(), 0.05);
    } else {
      robot.frame_m = {0.6858, 0.6858, 0.12};
    }
    if (bumper_box.valid) {
      robot.bumper_m = ensure_pos(bumper_box.Extent(), 0.05);
      robot.bumper_z_m = 0.5 * (bumper_box.lo[2] + bumper_box.hi[2]);
    } else if (all_box.valid) {
      robot.bumper_m = robot.frame_m;
      robot.bumper_z_m = 0.5 * (all_box.lo[2] + all_box.hi[2]);
    } else {
      robot.bumper_m = {0.85, 0.85, 0.14};
      robot.bumper_z_m = 0.10;
    }
    if (!wheels_.empty()) {
      robot.wheel_radius_m = wheels_.front().radius_m;
      robot.wheel_width_m = 0.038;
      robot.modules.reserve(wheels_.size());
      for (const SwerveWheel& wheel : wheels_) {
        std::string name = wheel.name;
        if (name.size() > kMaxNameChars) name.resize(kMaxNameChars);
        robot.modules.push_back(
            SceneModule{std::move(name), wheel.mount_pos_m});
      }
    }
    scene.robot = std::move(robot);
  }
  return scene;
}

}  // namespace talos::simulation::mujoco
