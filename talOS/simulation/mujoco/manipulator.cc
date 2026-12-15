#include "talOS/simulation/mujoco/manipulator.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace talos::simulation::mujoco {

namespace {

constexpr int kRobotContypeBit = 4;
constexpr double kSlotTransitionS = 0.12;
constexpr double kGraspSettleRadiusM = 0.025;
constexpr double kGraspSettleSpeedMps = 0.25;
constexpr double kGraspSettleMaxS = 0.15;
constexpr double kGraspSettleForceFrac = 0.85;
constexpr double kMinPreloadMatchRadiusM = 0.08;
constexpr double kReleaseClearRadiusScale = 1.8;

template <typename T>
T* At(T* array, int stride, int index) noexcept {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(message);
}

bool IsFinite(const mjtNum* values, int count) noexcept {
  for (int k = 0; k < count; ++k) {
    if (!std::isfinite(values[k])) return false;
  }
  return true;
}

bool InsideBox(const mjModel& m, const mjData& d, int site,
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

std::array<double, 3> RotateLocalToWorld(
    const mjtNum* mat, const std::array<double, 3>& v) noexcept {
  return {
      mat[0] * v[0] + mat[1] * v[1] + mat[2] * v[2],
      mat[3] * v[0] + mat[4] * v[1] + mat[5] * v[2],
      mat[6] * v[0] + mat[7] * v[1] + mat[8] * v[2],
  };
}

std::array<double, 3> RotateWorldToLocal(
    const mjtNum* mat, const std::array<double, 3>& v) noexcept {
  return {
      mat[0] * v[0] + mat[3] * v[1] + mat[6] * v[2],
      mat[1] * v[0] + mat[4] * v[1] + mat[7] * v[2],
      mat[2] * v[0] + mat[5] * v[1] + mat[8] * v[2],
  };
}

std::array<double, 3> Cross3(const std::array<double, 3>& a,
                             const std::array<double, 3>& b) noexcept {
  return {
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  };
}

double Norm3(const std::array<double, 3>& v) noexcept {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

void ScaleToLimit(std::array<double, 3>& v, double limit) noexcept {
  const double mag = Norm3(v);
  if (mag > limit && mag > 0.0 && std::isfinite(mag)) {
    const double s = limit / mag;
    v[0] *= s;
    v[1] *= s;
    v[2] *= s;
  }
}

void NormalizeQuat(std::array<double, 4>& q) noexcept {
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

std::array<double, 3> QuatErrorWorldAxisAngle(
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

uint64_t SecondsToSteps(double seconds, double dt,
                        uint64_t min_steps) noexcept {
  if (!(dt > 0.0 && std::isfinite(dt)) ||
      !(seconds > 0.0 && std::isfinite(seconds))) {
    return min_steps;
  }
  const double raw = std::round(seconds / dt);
  if (!(raw >= static_cast<double>(min_steps)) || !std::isfinite(raw)) {
    return min_steps;
  }
  if (raw >= static_cast<double>(std::numeric_limits<uint64_t>::max() / 2)) {
    return std::numeric_limits<uint64_t>::max() / 2;
  }
  return static_cast<uint64_t>(raw);
}

int RequireRobotSite(const mjModel& model, int robot_root,
                     const std::string& site_name, const std::string& where,
                     const char* role, bool require_box) {
  const int site = mj_name2id(&model, mjOBJ_SITE, site_name.c_str());
  if (site < 0 || site >= model.nsite) {
    Refuse(where + role + " site '" + site_name + "' does not exist in model");
  }
  if (model.body_rootid[model.site_bodyid[site]] != robot_root) {
    Refuse(where + role + " site '" + site_name +
           "' is not attached to the robot tree");
  }
  if (require_box && model.site_type[site] != mjGEOM_BOX) {
    Refuse(where + role + " site '" + site_name +
           "' must be a box site (type=\"box\")");
  }
  return site;
}

int RequireRobot1DofJoint(const mjModel& model, int robot_root,
                          const std::string& joint_name,
                          const std::string& where, const char* role,
                          int& out_qpos, int& out_dof) {
  const int joint = mj_name2id(&model, mjOBJ_JOINT, joint_name.c_str());
  if (joint < 0 || joint >= model.njnt) {
    Refuse(where + role + " joint '" + joint_name +
           "' does not exist in model");
  }
  if (model.body_rootid[model.jnt_bodyid[joint]] != robot_root) {
    Refuse(where + role + " joint '" + joint_name +
           "' is not on the robot tree");
  }
  const int jtype = model.jnt_type[joint];
  if (jtype != mjJNT_HINGE && jtype != mjJNT_SLIDE) {
    Refuse(where + role + " joint '" + joint_name +
           "' must be a 1-DoF hinge or slide joint");
  }
  const int qpos = model.jnt_qposadr[joint];
  const int dof = model.jnt_dofadr[joint];
  if (qpos < 0 || qpos >= model.nq || dof < 0 || dof >= model.nv) {
    Refuse(where + role + " joint '" + joint_name +
           "' has out-of-range qpos or dof address");
  }
  out_qpos = qpos;
  out_dof = dof;
  return joint;
}

bool GateSatisfied(const mjData& data,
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

bool RollerCaptureSatisfied(const mjData& data,
                            const ManipulatorRules::Spec& spec) noexcept {
  if (spec.roller_dof < 0) return true;
  const double vel = spec.roller_sign * data.qvel[spec.roller_dof];
  if (!std::isfinite(vel)) return false;
  if (spec.min_roller_speed_radps > 0.0) {
    return vel >= spec.min_roller_speed_radps;
  }
  if (spec.eject_speed_radps.has_value()) {
    return vel > -*spec.eject_speed_radps;
  }
  return true;
}

bool CaptureGatesSatisfied(const mjData& data,
                           const ManipulatorRules::Spec& spec) noexcept {
  return GateSatisfied(data, spec) && RollerCaptureSatisfied(data, spec);
}

bool ForwardFeedActive(const mjData& data,
                       const ManipulatorRules::Spec& spec) noexcept {
  if (spec.feed_dof < 0) return false;
  const double vel = spec.feed_sign * data.qvel[spec.feed_dof];
  if (!std::isfinite(vel)) return false;
  return spec.min_feed_speed_radps > 0.0 ? vel >= spec.min_feed_speed_radps
                                         : vel > 0.0;
}

bool ReverseEjectActive(const mjData& data,
                        const ManipulatorRules::Spec& spec) noexcept {
  if (!spec.eject_speed_radps.has_value()) return false;
  const double threshold = *spec.eject_speed_radps;
  if (spec.roller_dof >= 0) {
    const double vel = spec.roller_sign * data.qvel[spec.roller_dof];
    return std::isfinite(vel) && vel <= -threshold;
  }
  if (spec.feed_dof >= 0) {
    const double vel = spec.feed_sign * data.qvel[spec.feed_dof];
    return std::isfinite(vel) && vel <= -threshold;
  }
  return false;
}

}  // namespace

ManipulatorRules::ManipulatorRules(std::vector<Spec> specs) {
  states_.reserve(specs.size());
  for (Spec& spec : specs) {
    RuntimeState st;
    st.spec = std::move(spec);
    states_.push_back(std::move(st));
  }
}

std::uint32_t ManipulatorRules::held_count(std::size_t index) const noexcept {
  if (index >= states_.size()) return 0;
  const RuntimeState& st = states_[index];
  if (st.spec.mode == config::SimulationManipulatorMode::kGrasp) {
    return st.grasped_body >= 0 ? 1u : 0u;
  }
  return st.held_count;
}

std::uint64_t ManipulatorRules::preloaded_count(
    std::size_t index) const noexcept {
  return index < states_.size() ? states_[index].preloaded : 0;
}

std::uint64_t ManipulatorRules::captures(std::size_t index) const noexcept {
  return index < states_.size() ? states_[index].captures : 0;
}

std::uint64_t ManipulatorRules::releases(std::size_t index) const noexcept {
  return index < states_.size() ? states_[index].releases : 0;
}

std::uint64_t ManipulatorRules::ejects(std::size_t index) const noexcept {
  return index < states_.size() ? states_[index].ejects : 0;
}

std::uint64_t ManipulatorRules::breakaways(std::size_t index) const noexcept {
  return index < states_.size() ? states_[index].breakaways : 0;
}

void ManipulatorRules::Attach(const mjModel& model, mjData& /*data*/) {
  const double dt = model.opt.timestep;
  if (!(dt > 0.0 && std::isfinite(dt))) {
    Refuse("manipulator rules: model timestep must be positive and finite");
  }

  for (RuntimeState& st : states_) {
    const Spec& spec = st.spec;
    const std::string where = "manipulator '" + spec.name + "': ";
    if (spec.robot_root <= 0 || spec.robot_root >= model.nbody) {
      Refuse(where + "robot_root body id is out of range");
    }
    if (spec.capture_site < 0 || spec.capture_site >= model.nsite ||
        model.site_type[spec.capture_site] != mjGEOM_BOX) {
      Refuse(where + "capture_site must be a valid box site");
    }
    if (spec.eject_site < 0 || spec.eject_site >= model.nsite) {
      Refuse(where + "eject_site is out of range");
    }
    if (spec.gate_qpos >= model.nq) {
      Refuse(where + "gate_qpos is out of range");
    }
    if (spec.roller_dof >= model.nv) {
      Refuse(where + "roller_dof is out of range");
    }
    if (spec.mode == config::SimulationManipulatorMode::kHopper) {
      if (spec.slot_sites.empty() || spec.capacity == 0 ||
          spec.capacity > spec.slot_sites.size()) {
        Refuse(where + "invalid hopper slot_sites or capacity");
      }
      for (const int site : spec.slot_sites) {
        if (site < 0 || site >= model.nsite) {
          Refuse(where + "slot_site id is out of range");
        }
      }
      if (spec.feed_dof >= model.nv) {
        Refuse(where + "feed_dof is out of range");
      }
      if (spec.release_site >= model.nsite) {
        Refuse(where + "release_site is out of range");
      }
      st.slots.assign(spec.capacity, HeldSlot{});
      st.feed_interval_steps = SecondsToSteps(1.0 / spec.feed_rate_hz, dt, 1);
    } else {
      if (spec.hold_site < 0 || spec.hold_site >= model.nsite) {
        Refuse(where + "hold_site is out of range");
      }
      st.slots.clear();
      st.feed_interval_steps = 1;
    }
    st.held_count = 0;
    st.grasped_body = -1;
    st.grasp_start_step = 0;
    st.breakaway_armed = false;
    st.grasp_rel_quat = {1.0, 0.0, 0.0, 0.0};
    st.recapture_cooldown_steps =
        spec.recapture_cooldown_s > 0.0
            ? SecondsToSteps(spec.recapture_cooldown_s, dt, 1)
            : 0;
    st.next_feed_step = 0;
    st.next_eject_step = 0;
    st.preloaded = 0;
    st.captures = 0;
    st.releases = 0;
    st.ejects = 0;
    st.breakaways = 0;
  }

  // Detect whether colliding robot geoms follow the talOS robot collision bit
  // (contype & 4, and not field bit 1) so grasp mode can suppress robot
  // self-collision without ever touching field/carpet/piece collisions.
  int robot_root = states_.empty() ? -1 : states_.front().spec.robot_root;
  bool any_robot_bit4 = false;
  bool any_robot_bit1 = false;
  for (int g = 0; g < model.ngeom; ++g) {
    if (model.body_rootid[model.geom_bodyid[g]] != robot_root) continue;
    const int ct = model.geom_contype[g];
    if (ct == 0) continue;
    if ((ct & kRobotContypeBit) != 0) any_robot_bit4 = true;
    if ((ct & 1) != 0) any_robot_bit1 = true;
  }
  robot_collision_bit_ =
      (any_robot_bit4 && !any_robot_bit1) ? kRobotContypeBit : 0;

  // Collect all non-robot free bodies and snapshot their original geom
  // collision bitmasks once at Attach.
  bodies_.clear();
  saved_geoms_.clear();
  for (int b = 1; b < model.nbody; ++b) {
    if (model.body_rootid[b] == robot_root || model.body_jntnum[b] < 1) {
      continue;
    }
    const int joint = model.body_jntadr[b];
    if (joint < 0 || joint >= model.njnt ||
        model.jnt_type[joint] != mjJNT_FREE) {
      continue;
    }
    const int qpos = model.jnt_qposadr[joint];
    const int dof = model.jnt_dofadr[joint];
    if (qpos < 0 || static_cast<std::int64_t>(qpos) + 7 > model.nq || dof < 0 ||
        static_cast<std::int64_t>(dof) + 6 > model.nv) {
      continue;
    }
    FreeBody fb;
    fb.body = b;
    fb.qpos = qpos;
    fb.dof = dof;
    fb.root = model.body_rootid[b];
    const double mass = model.body_mass[b];
    fb.mass_kg = (mass > 0.0 && std::isfinite(mass)) ? mass : 0.0;
    const mjtNum* inertia = At(model.body_inertia, 3, b);
    double min_i = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
      if (inertia[k] > 0.0 && std::isfinite(inertia[k])) {
        min_i = std::min(min_i, static_cast<double>(inertia[k]));
      }
    }
    fb.min_inertia_kg_m2 = std::isfinite(min_i) ? min_i : 0.0;

    fb.geom_start = saved_geoms_.size();
    const int g_first = model.body_geomadr[b];
    const int g_num = model.body_geomnum[b];
    double max_r = 0.0;
    for (int g = g_first; g >= 0 && g < g_first + g_num && g < model.ngeom;
         ++g) {
      saved_geoms_.push_back(SavedGeom{
          .geom = g,
          .orig_contype = model.geom_contype[g],
          .orig_conaffinity = model.geom_conaffinity[g],
      });
      const double r = model.geom_rbound[g];
      if (r > max_r && std::isfinite(r)) max_r = r;
    }
    fb.geom_count = saved_geoms_.size() - fb.geom_start;
    fb.radius_m = max_r;
    bodies_.push_back(fb);
  }

  body_owner_.assign(bodies_.size(), -1);
  body_cooldown_until_step_.assign(bodies_.size(), 0);
  dirty_xfrc_bodies_.clear();
  dirty_xfrc_bodies_.reserve(static_cast<std::size_t>(model.nbody));
  body_dirty_.assign(static_cast<std::size_t>(model.nbody), 0);
  preloads_scanned_ = false;
}

void ManipulatorRules::ClearDirtyXfrc(mjData& data) noexcept {
  for (const int body : dirty_xfrc_bodies_) {
    mjtNum* xfrc = At(data.xfrc_applied, 6, body);
    for (int k = 0; k < 6; ++k) xfrc[k] = 0.0;
    body_dirty_[static_cast<std::size_t>(body)] = 0;
  }
  dirty_xfrc_bodies_.clear();
}

void ManipulatorRules::AddBodyXfrc(
    mjData& data, int body, const std::array<double, 3>& force,
    const std::array<double, 3>& torque) noexcept {
  if (body <= 0 || static_cast<std::size_t>(body) >= body_dirty_.size()) return;
  if (!std::isfinite(force[0]) || !std::isfinite(force[1]) ||
      !std::isfinite(force[2]) || !std::isfinite(torque[0]) ||
      !std::isfinite(torque[1]) || !std::isfinite(torque[2])) {
    return;
  }
  if (body_dirty_[static_cast<std::size_t>(body)] == 0) {
    body_dirty_[static_cast<std::size_t>(body)] = 1;
    dirty_xfrc_bodies_.push_back(body);
  }
  mjtNum* xfrc = At(data.xfrc_applied, 6, body);
  xfrc[0] += force[0];
  xfrc[1] += force[1];
  xfrc[2] += force[2];
  xfrc[3] += torque[0];
  xfrc[4] += torque[1];
  xfrc[5] += torque[2];
}

void ManipulatorRules::SetPieceCollisionsDisabled(mjModel& model,
                                                  int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t i = fb.geom_start; i < fb.geom_start + fb.geom_count; ++i) {
    const int g = saved_geoms_[i].geom;
    model.geom_contype[g] = 0;
    model.geom_conaffinity[g] = 0;
  }
}

void ManipulatorRules::SetPieceGraspCollisions(mjModel& model,
                                               int body_index) noexcept {
  if (robot_collision_bit_ == 0) return;
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t i = fb.geom_start; i < fb.geom_start + fb.geom_count; ++i) {
    const SavedGeom& sg = saved_geoms_[i];
    const int reduced = sg.orig_conaffinity & ~robot_collision_bit_;
    if (reduced != 0) {
      model.geom_conaffinity[sg.geom] = reduced;
    }
  }
}

void ManipulatorRules::RestorePieceCollisions(mjModel& model,
                                              int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t i = fb.geom_start; i < fb.geom_start + fb.geom_count; ++i) {
    const SavedGeom& sg = saved_geoms_[i];
    model.geom_contype[sg.geom] = sg.orig_contype;
    model.geom_conaffinity[sg.geom] = sg.orig_conaffinity;
  }
}

bool ManipulatorRules::SiteClearOfFreePieces(
    const mjModel& model, const mjData& data, int site,
    double piece_radius_m) const noexcept {
  const mjtNum* site_pos = At(data.site_xpos, 3, site);
  if (!IsFinite(site_pos, 3)) return false;
  const bool is_box = model.site_type[site] == mjGEOM_BOX;
  const double min_clear =
      piece_radius_m > 0.0 ? kReleaseClearRadiusScale * piece_radius_m : 0.0;
  const double min_clear_sq = min_clear * min_clear;
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    if (body_owner_[i] >= 0) continue;
    const mjtNum* pos = data.qpos + bodies_[i].qpos;
    if (!IsFinite(pos, 3)) continue;
    if (is_box && InsideBox(model, data, site, pos)) return false;
    if (min_clear_sq > 0.0) {
      const double dx = pos[0] - site_pos[0];
      const double dy = pos[1] - site_pos[1];
      const double dz = pos[2] - site_pos[2];
      if (dx * dx + dy * dy + dz * dz < min_clear_sq) return false;
    }
  }
  return true;
}

void ManipulatorRules::ClaimPreloadedPieces(mjModel& model,
                                            mjData& data) noexcept {
  for (std::size_t m_idx = 0; m_idx < states_.size(); ++m_idx) {
    RuntimeState& st = states_[m_idx];
    const Spec& spec = st.spec;
    if (spec.mode != config::SimulationManipulatorMode::kHopper ||
        !spec.capture_preloaded_in_slots) {
      continue;
    }
    for (std::uint32_t s = 0;
         s < spec.capacity && st.held_count < spec.capacity; ++s) {
      const int site = spec.slot_sites[s];
      const mjtNum* site_pos = At(data.site_xpos, 3, site);
      if (!IsFinite(site_pos, 3)) continue;

      int best_body = -1;
      double best_dist_sq = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < bodies_.size(); ++i) {
        if (body_owner_[i] >= 0) continue;
        const FreeBody& fb = bodies_[i];
        const mjtNum* pos = data.qpos + fb.qpos;
        if (!IsFinite(pos, 3)) continue;
        const double max_r =
            std::max(1.5 * fb.radius_m, kMinPreloadMatchRadiusM);
        const double dx = pos[0] - site_pos[0];
        const double dy = pos[1] - site_pos[1];
        const double dz = pos[2] - site_pos[2];
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 <= max_r * max_r && d2 < best_dist_sq) {
          best_dist_sq = d2;
          best_body = static_cast<int>(i);
        }
      }
      if (best_body < 0) continue;

      const std::uint32_t assigned = st.held_count;
      const int assigned_site = spec.slot_sites[assigned];
      const mjtNum* assigned_pos = At(data.site_xpos, 3, assigned_site);
      std::array<mjtNum, 6> site_vel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, assigned_site,
                        site_vel.data(), 0);
      body_owner_[static_cast<std::size_t>(best_body)] =
          static_cast<int>(m_idx);
      SetPieceCollisionsDisabled(model, best_body);
      const FreeBody& fb = bodies_[static_cast<std::size_t>(best_body)];
      mjtNum* qpos = data.qpos + fb.qpos;
      mjtNum* qvel = data.qvel + fb.dof;
      qpos[0] = assigned_pos[0];
      qpos[1] = assigned_pos[1];
      qpos[2] = assigned_pos[2];
      qvel[0] = IsFinite(site_vel.data() + 3, 3) ? site_vel[3] : 0.0;
      qvel[1] = IsFinite(site_vel.data() + 3, 3) ? site_vel[4] : 0.0;
      qvel[2] = IsFinite(site_vel.data() + 3, 3) ? site_vel[5] : 0.0;
      qvel[3] = 0.0;
      qvel[4] = 0.0;
      qvel[5] = 0.0;
      st.slots[assigned] = HeldSlot{
          .body_index = best_body,
          .local_offset_m = {0.0, 0.0, 0.0},
          .transition_remaining_s = 0.0,
      };
      ++st.held_count;
      ++st.preloaded;
    }
  }
}

void ManipulatorRules::ReleaseGrasp(mjModel& model, mjData& data,
                                    RuntimeState& st, uint64_t step,
                                    bool apply_eject_velocity) noexcept {
  if (st.grasped_body < 0) return;
  const int body_idx = st.grasped_body;
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
  RestorePieceCollisions(model, body_idx);
  if (apply_eject_velocity && st.spec.eject_velocity_mps > 0.0) {
    const mjtNum* frame = At(data.site_xmat, 9, st.spec.eject_site);
    if (IsFinite(frame, 9)) {
      const std::array<double, 3> x_axis = {frame[0], frame[3], frame[6]};
      mjtNum* qvel = data.qvel + fb.dof;
      qvel[0] += st.spec.eject_velocity_mps * x_axis[0];
      qvel[1] += st.spec.eject_velocity_mps * x_axis[1];
      qvel[2] += st.spec.eject_velocity_mps * x_axis[2];
    }
  }
  body_owner_[static_cast<std::size_t>(body_idx)] = -1;
  body_cooldown_until_step_[static_cast<std::size_t>(body_idx)] =
      step + st.recapture_cooldown_steps;
  st.grasped_body = -1;
  st.breakaway_armed = false;
}

void ManipulatorRules::StepGraspBefore(mjModel& model, mjData& data,
                                       std::size_t manip_idx,
                                       uint64_t step) noexcept {
  RuntimeState& st = states_[manip_idx];
  const Spec& spec = st.spec;
  if (st.grasped_body < 0) return;

  if (spec.release_on_gate_open && !GateSatisfied(data, spec)) {
    ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/false);
    ++st.releases;
    return;
  }
  if (ReverseEjectActive(data, spec)) {
    ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/true);
    ++st.ejects;
    return;
  }

  const FreeBody& fb = bodies_[static_cast<std::size_t>(st.grasped_body)];
  const double dt = model.opt.timestep;
  const mjtNum* hold_pos = At(data.site_xpos, 3, spec.hold_site);
  const mjtNum* hold_mat = At(data.site_xmat, 9, spec.hold_site);
  const mjtNum* piece_pos = At(data.xpos, 3, fb.body);
  const mjtNum* piece_quat = At(data.xquat, 4, fb.body);
  if (!IsFinite(hold_pos, 3) || !IsFinite(hold_mat, 9) ||
      !IsFinite(piece_pos, 3) || !IsFinite(piece_quat, 4)) {
    return;
  }

  std::array<mjtNum, 6> hold_vel{};
  std::array<mjtNum, 6> piece_vel{};
  mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.hold_site, hold_vel.data(),
                    0);
  mj_objectVelocity(&model, &data, mjOBJ_XBODY, fb.body, piece_vel.data(), 0);
  if (!IsFinite(hold_vel.data(), 6) || !IsFinite(piece_vel.data(), 6)) {
    return;
  }

  const std::array<double, 3> pos_err = {
      hold_pos[0] - piece_pos[0],
      hold_pos[1] - piece_pos[1],
      hold_pos[2] - piece_pos[2],
  };
  const std::array<double, 3> vel_err = {
      hold_vel[3] - piece_vel[3],
      hold_vel[4] - piece_vel[4],
      hold_vel[5] - piece_vel[5],
  };

  // Explicit-Euler stability caps proportional to piece mass/inertia so small
  // pieces cannot blow up mj_step even with aggressive user gains.
  double kp_lin = spec.grasp_stiffness_n_per_m;
  double kd_lin = spec.grasp_damping_n_per_mps;
  if (fb.mass_kg > 0.0) {
    kp_lin = std::min(kp_lin, 0.25 * fb.mass_kg / (dt * dt));
    kd_lin = std::min(kd_lin, 0.65 * fb.mass_kg / dt);
  }
  std::array<double, 3> force = {
      kp_lin * pos_err[0] + kd_lin * vel_err[0],
      kp_lin * pos_err[1] + kd_lin * vel_err[1],
      kp_lin * pos_err[2] + kd_lin * vel_err[2],
  };

  std::array<double, 4> q_hold{};
  mju_mat2Quat(q_hold.data(), hold_mat);
  std::array<double, 4> q_target{};
  mju_mulQuat(q_target.data(), q_hold.data(), st.grasp_rel_quat.data());
  NormalizeQuat(q_target);
  const std::array<double, 3> rot_err =
      QuatErrorWorldAxisAngle(q_target, piece_quat);
  const std::array<double, 3> ang_vel_err = {
      hold_vel[0] - piece_vel[0],
      hold_vel[1] - piece_vel[1],
      hold_vel[2] - piece_vel[2],
  };

  double kp_rot = spec.grasp_rot_stiffness_nm_per_rad;
  double kd_rot = spec.grasp_rot_damping_nm_per_radps;
  if (fb.min_inertia_kg_m2 > 0.0) {
    kp_rot = std::min(kp_rot, 0.20 * fb.min_inertia_kg_m2 / (dt * dt));
    kd_rot = std::min(kd_rot, 0.60 * fb.min_inertia_kg_m2 / dt);
  }
  std::array<double, 3> torque = {
      kp_rot * rot_err[0] + kd_rot * ang_vel_err[0],
      kp_rot * rot_err[1] + kd_rot * ang_vel_err[1],
      kp_rot * rot_err[2] + kd_rot * ang_vel_err[2],
  };

  const double pos_err_mag = Norm3(pos_err);
  const double vel_err_mag = Norm3(vel_err);
  const double held_s =
      step >= st.grasp_start_step
          ? static_cast<double>(step - st.grasp_start_step) * dt
          : 0.0;
  if (!st.breakaway_armed && ((pos_err_mag <= kGraspSettleRadiusM &&
                               vel_err_mag <= kGraspSettleSpeedMps) ||
                              held_s >= kGraspSettleMaxS)) {
    st.breakaway_armed = true;
  }

  const double force_mag = Norm3(force);
  const double torque_mag = Norm3(torque);
  if (!st.breakaway_armed) {
    ScaleToLimit(force, kGraspSettleForceFrac * spec.breakaway_force_n);
    if (spec.breakaway_torque_nm.has_value()) {
      ScaleToLimit(torque, kGraspSettleForceFrac * *spec.breakaway_torque_nm);
    }
  } else {
    const bool force_exceeded = force_mag > spec.breakaway_force_n;
    const bool torque_exceeded = spec.breakaway_torque_nm.has_value() &&
                                 torque_mag > *spec.breakaway_torque_nm;
    if (force_exceeded || torque_exceeded) {
      ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/false);
      ++st.breakaways;
      return;
    }
  }

  // Apply spring-damper wrench to piece at piece_pos, and equal-and-opposite
  // reaction wrench to end-effector body at hold_pos (Newton's 3rd law).
  const mjtNum* piece_com = At(data.xipos, 3, fb.body);
  const std::array<double, 3> r_piece = {
      piece_pos[0] - piece_com[0],
      piece_pos[1] - piece_com[1],
      piece_pos[2] - piece_com[2],
  };
  const std::array<double, 3> piece_moment = Cross3(r_piece, force);
  AddBodyXfrc(data, fb.body, force,
              {torque[0] + piece_moment[0], torque[1] + piece_moment[1],
               torque[2] + piece_moment[2]});

  const int ee_body = model.site_bodyid[spec.hold_site];
  if (ee_body > 0) {
    const mjtNum* ee_com = At(data.xipos, 3, ee_body);
    const std::array<double, 3> neg_force = {-force[0], -force[1], -force[2]};
    const std::array<double, 3> r_ee = {
        hold_pos[0] - ee_com[0],
        hold_pos[1] - ee_com[1],
        hold_pos[2] - ee_com[2],
    };
    const std::array<double, 3> ee_moment = Cross3(r_ee, neg_force);
    AddBodyXfrc(data, ee_body, neg_force,
                {-torque[0] + ee_moment[0], -torque[1] + ee_moment[1],
                 -torque[2] + ee_moment[2]});
  }
}

bool ManipulatorRules::BeforeStep(mjModel& model, mjData& data, uint64_t step,
                                  const MatchInput& /*input*/) {
  ClearDirtyXfrc(data);
  if (!preloads_scanned_) {
    preloads_scanned_ = true;
    ClaimPreloadedPieces(model, data);
  }

  const bool gravity_on = (model.opt.disableflags & mjDSBL_GRAVITY) == 0 &&
                          IsFinite(model.opt.gravity, 3);
  for (std::size_t i = 0; i < states_.size(); ++i) {
    RuntimeState& st = states_[i];
    if (st.spec.mode == config::SimulationManipulatorMode::kHopper) {
      if (!gravity_on) continue;
      for (std::uint32_t s = 0; s < st.held_count; ++s) {
        const FreeBody& fb =
            bodies_[static_cast<std::size_t>(st.slots[s].body_index)];
        if (fb.mass_kg <= 0.0) continue;
        AddBodyXfrc(data, fb.body,
                    {-fb.mass_kg * model.opt.gravity[0],
                     -fb.mass_kg * model.opt.gravity[1],
                     -fb.mass_kg * model.opt.gravity[2]},
                    {0.0, 0.0, 0.0});
      }
    } else {
      StepGraspBefore(model, data, i, step);
    }
  }
  return true;
}

void ManipulatorRules::StepHopperAfter(mjModel& model, mjData& data,
                                       std::size_t manip_idx,
                                       uint64_t step) noexcept {
  RuntimeState& st = states_[manip_idx];
  const Spec& spec = st.spec;
  const double dt = model.opt.timestep;

  // 1. Hold and smoothly advance all currently held pieces in their slots.
  for (std::uint32_t s = 0; s < st.held_count; ++s) {
    HeldSlot& slot = st.slots[s];
    const int site = spec.slot_sites[s];
    const mjtNum* site_pos = At(data.site_xpos, 3, site);
    const mjtNum* site_mat = At(data.site_xmat, 9, site);
    if (!IsFinite(site_pos, 3) || !IsFinite(site_mat, 9)) continue;

    if (slot.transition_remaining_s > 0.0) {
      const double next_rem = std::max(0.0, slot.transition_remaining_s - dt);
      const double ratio = next_rem / slot.transition_remaining_s;
      slot.local_offset_m[0] *= ratio;
      slot.local_offset_m[1] *= ratio;
      slot.local_offset_m[2] *= ratio;
      slot.transition_remaining_s = next_rem;
    } else {
      slot.local_offset_m = {0.0, 0.0, 0.0};
    }

    const std::array<double, 3> world_off =
        RotateLocalToWorld(site_mat, slot.local_offset_m);
    std::array<mjtNum, 6> site_vel{};
    mj_objectVelocity(&model, &data, mjOBJ_SITE, site, site_vel.data(), 0);
    const FreeBody& fb = bodies_[static_cast<std::size_t>(slot.body_index)];
    mjtNum* qpos = data.qpos + fb.qpos;
    mjtNum* qvel = data.qvel + fb.dof;
    qpos[0] = site_pos[0] + world_off[0];
    qpos[1] = site_pos[1] + world_off[1];
    qpos[2] = site_pos[2] + world_off[2];
    if (IsFinite(site_vel.data() + 3, 3)) {
      qvel[0] = site_vel[3];
      qvel[1] = site_vel[4];
      qvel[2] = site_vel[5];
    } else {
      qvel[0] = 0.0;
      qvel[1] = 0.0;
      qvel[2] = 0.0;
    }
    qvel[3] = 0.0;
    qvel[4] = 0.0;
    qvel[5] = 0.0;
  }

  // 2. Reverse eject: pop intake-side piece (LIFO) out eject_site.
  if (st.held_count > 0 && ReverseEjectActive(data, spec) &&
      step >= st.next_eject_step) {
    const std::uint32_t eject_slot = st.held_count - 1;
    const int body_idx = st.slots[eject_slot].body_index;
    const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
    if (SiteClearOfFreePieces(model, data, spec.eject_site, fb.radius_m)) {
      const mjtNum* eject_pos = At(data.site_xpos, 3, spec.eject_site);
      const mjtNum* eject_mat = At(data.site_xmat, 9, spec.eject_site);
      std::array<mjtNum, 6> eject_vel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.eject_site,
                        eject_vel.data(), 0);
      if (IsFinite(eject_pos, 3) && IsFinite(eject_mat, 9) &&
          IsFinite(eject_vel.data(), 6)) {
        RestorePieceCollisions(model, body_idx);
        mjtNum* qpos = data.qpos + fb.qpos;
        mjtNum* qvel = data.qvel + fb.dof;
        const std::array<double, 3> x_axis = {eject_mat[0], eject_mat[3],
                                              eject_mat[6]};
        qpos[0] = eject_pos[0];
        qpos[1] = eject_pos[1];
        qpos[2] = eject_pos[2];
        qvel[0] = eject_vel[3] + spec.eject_velocity_mps * x_axis[0];
        qvel[1] = eject_vel[4] + spec.eject_velocity_mps * x_axis[1];
        qvel[2] = eject_vel[5] + spec.eject_velocity_mps * x_axis[2];
        qvel[3] = 0.0;
        qvel[4] = 0.0;
        qvel[5] = 0.0;
        body_owner_[static_cast<std::size_t>(body_idx)] = -1;
        body_cooldown_until_step_[static_cast<std::size_t>(body_idx)] =
            step + st.recapture_cooldown_steps;
        st.slots[eject_slot] = HeldSlot{};
        --st.held_count;
        ++st.ejects;
        st.next_eject_step = step + st.feed_interval_steps;
      }
    }
  }

  // 3. Forward feed: pop slot 0 (FIFO) into release_site (e.g. flywheel_inlet)
  //    and shift remaining pieces smoothly down the slot chain.
  if (st.held_count > 0 && spec.release_site >= 0 &&
      ForwardFeedActive(data, spec) && step >= st.next_feed_step) {
    const int body_idx = st.slots[0].body_index;
    const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
    if (SiteClearOfFreePieces(model, data, spec.release_site, fb.radius_m)) {
      const mjtNum* rel_pos = At(data.site_xpos, 3, spec.release_site);
      const mjtNum* rel_mat = At(data.site_xmat, 9, spec.release_site);
      std::array<mjtNum, 6> rel_vel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.release_site,
                        rel_vel.data(), 0);
      if (IsFinite(rel_pos, 3) && IsFinite(rel_mat, 9) &&
          IsFinite(rel_vel.data(), 6)) {
        RestorePieceCollisions(model, body_idx);
        mjtNum* qpos = data.qpos + fb.qpos;
        mjtNum* qvel = data.qvel + fb.dof;
        const std::array<double, 3> x_axis = {rel_mat[0], rel_mat[3],
                                              rel_mat[6]};
        qpos[0] = rel_pos[0];
        qpos[1] = rel_pos[1];
        qpos[2] = rel_pos[2];
        qvel[0] = rel_vel[3] + spec.release_velocity_mps * x_axis[0];
        qvel[1] = rel_vel[4] + spec.release_velocity_mps * x_axis[1];
        qvel[2] = rel_vel[5] + spec.release_velocity_mps * x_axis[2];
        qvel[3] = 0.0;
        qvel[4] = 0.0;
        qvel[5] = 0.0;
        body_owner_[static_cast<std::size_t>(body_idx)] = -1;
        body_cooldown_until_step_[static_cast<std::size_t>(body_idx)] =
            step + st.recapture_cooldown_steps;

        for (std::uint32_t s = 1; s < st.held_count; ++s) {
          const int moved_idx = st.slots[s].body_index;
          const FreeBody& moved_fb =
              bodies_[static_cast<std::size_t>(moved_idx)];
          const mjtNum* cur_pos = data.qpos + moved_fb.qpos;
          const int new_site = spec.slot_sites[s - 1];
          const mjtNum* new_site_pos = At(data.site_xpos, 3, new_site);
          const mjtNum* new_site_mat = At(data.site_xmat, 9, new_site);
          std::array<double, 3> local_off = {0.0, 0.0, 0.0};
          if (IsFinite(cur_pos, 3) && IsFinite(new_site_pos, 3) &&
              IsFinite(new_site_mat, 9)) {
            local_off = RotateWorldToLocal(
                new_site_mat,
                {cur_pos[0] - new_site_pos[0], cur_pos[1] - new_site_pos[1],
                 cur_pos[2] - new_site_pos[2]});
          }
          st.slots[s - 1] = HeldSlot{
              .body_index = moved_idx,
              .local_offset_m = local_off,
              .transition_remaining_s = kSlotTransitionS,
          };
        }
        st.slots[st.held_count - 1] = HeldSlot{};
        --st.held_count;
        ++st.releases;
        st.next_feed_step = step + st.feed_interval_steps;
      }
    }
  }

  // 4. Physics-gated capture from capture_site into the next free slot.
  if (st.held_count >= spec.capacity || !CaptureGatesSatisfied(data, spec)) {
    return;
  }
  std::array<mjtNum, 6> cap_vel{};
  if (spec.max_capture_speed_mps.has_value()) {
    mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.capture_site,
                      cap_vel.data(), 0);
    if (!IsFinite(cap_vel.data() + 3, 3)) return;
  }
  const double max_speed_sq =
      spec.max_capture_speed_mps.has_value()
          ? (*spec.max_capture_speed_mps) * (*spec.max_capture_speed_mps)
          : std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i < bodies_.size() && st.held_count < spec.capacity;
       ++i) {
    if (body_owner_[i] >= 0 || step < body_cooldown_until_step_[i]) continue;
    const FreeBody& fb = bodies_[i];
    const mjtNum* pos = data.qpos + fb.qpos;
    if (!InsideBox(model, data, spec.capture_site, pos)) continue;
    if (spec.max_capture_speed_mps.has_value()) {
      const mjtNum* vel = data.qvel + fb.dof;
      if (!IsFinite(vel, 3)) continue;
      const double dvx = vel[0] - cap_vel[3];
      const double dvy = vel[1] - cap_vel[4];
      const double dvz = vel[2] - cap_vel[5];
      if (dvx * dvx + dvy * dvy + dvz * dvz > max_speed_sq) continue;
    }

    const std::uint32_t slot_idx = st.held_count;
    const int slot_site = spec.slot_sites[slot_idx];
    const mjtNum* slot_pos = At(data.site_xpos, 3, slot_site);
    const mjtNum* slot_mat = At(data.site_xmat, 9, slot_site);
    std::array<mjtNum, 6> slot_vel{};
    mj_objectVelocity(&model, &data, mjOBJ_SITE, slot_site, slot_vel.data(), 0);
    if (!IsFinite(slot_pos, 3) || !IsFinite(slot_mat, 9)) continue;

    body_owner_[i] = static_cast<int>(manip_idx);
    SetPieceCollisionsDisabled(model, static_cast<int>(i));
    const std::array<double, 3> local_off = RotateWorldToLocal(
        slot_mat,
        {pos[0] - slot_pos[0], pos[1] - slot_pos[1], pos[2] - slot_pos[2]});
    mjtNum* qvel = data.qvel + fb.dof;
    if (IsFinite(slot_vel.data() + 3, 3)) {
      qvel[0] = slot_vel[3];
      qvel[1] = slot_vel[4];
      qvel[2] = slot_vel[5];
    } else {
      qvel[0] = 0.0;
      qvel[1] = 0.0;
      qvel[2] = 0.0;
    }
    qvel[3] = 0.0;
    qvel[4] = 0.0;
    qvel[5] = 0.0;
    st.slots[slot_idx] = HeldSlot{
        .body_index = static_cast<int>(i),
        .local_offset_m = local_off,
        .transition_remaining_s = kSlotTransitionS,
    };
    ++st.held_count;
    ++st.captures;
  }
}

void ManipulatorRules::StepGraspAfter(mjModel& model, mjData& data,
                                      std::size_t manip_idx,
                                      uint64_t step) noexcept {
  RuntimeState& st = states_[manip_idx];
  const Spec& spec = st.spec;

  if (st.grasped_body >= 0) {
    if (spec.release_on_gate_open && !GateSatisfied(data, spec)) {
      ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/false);
      ++st.releases;
    } else if (ReverseEjectActive(data, spec)) {
      ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/true);
      ++st.ejects;
    }
    return;
  }

  if (!CaptureGatesSatisfied(data, spec)) return;

  const mjtNum* hold_pos = At(data.site_xpos, 3, spec.hold_site);
  const mjtNum* hold_mat = At(data.site_xmat, 9, spec.hold_site);
  if (!IsFinite(hold_pos, 3) || !IsFinite(hold_mat, 9)) return;

  std::array<mjtNum, 6> cap_vel{};
  if (spec.max_capture_speed_mps.has_value()) {
    mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.capture_site,
                      cap_vel.data(), 0);
    if (!IsFinite(cap_vel.data() + 3, 3)) return;
  }
  const double max_speed_sq =
      spec.max_capture_speed_mps.has_value()
          ? (*spec.max_capture_speed_mps) * (*spec.max_capture_speed_mps)
          : std::numeric_limits<double>::infinity();

  int best_idx = -1;
  double best_dist_sq = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    if (body_owner_[i] >= 0 || step < body_cooldown_until_step_[i]) continue;
    const FreeBody& fb = bodies_[i];
    const mjtNum* pos = data.qpos + fb.qpos;
    if (!InsideBox(model, data, spec.capture_site, pos)) continue;
    if (spec.max_capture_speed_mps.has_value()) {
      const mjtNum* vel = data.qvel + fb.dof;
      if (!IsFinite(vel, 3)) continue;
      const double dvx = vel[0] - cap_vel[3];
      const double dvy = vel[1] - cap_vel[4];
      const double dvz = vel[2] - cap_vel[5];
      if (dvx * dvx + dvy * dvy + dvz * dvz > max_speed_sq) continue;
    }
    const double dx = pos[0] - hold_pos[0];
    const double dy = pos[1] - hold_pos[1];
    const double dz = pos[2] - hold_pos[2];
    const double d2 = dx * dx + dy * dy + dz * dz;
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best_idx = static_cast<int>(i);
    }
  }
  if (best_idx < 0) return;

  const FreeBody& fb = bodies_[static_cast<std::size_t>(best_idx)];
  const mjtNum* piece_quat = At(data.xquat, 4, fb.body);
  if (!IsFinite(piece_quat, 4)) return;

  std::array<double, 4> q_hold{};
  mju_mat2Quat(q_hold.data(), hold_mat);
  std::array<double, 4> q_hold_inv{};
  mju_negQuat(q_hold_inv.data(), q_hold.data());
  std::array<double, 4> q_piece = {piece_quat[0], piece_quat[1], piece_quat[2],
                                   piece_quat[3]};
  NormalizeQuat(q_piece);
  mju_mulQuat(st.grasp_rel_quat.data(), q_hold_inv.data(), q_piece.data());
  NormalizeQuat(st.grasp_rel_quat);

  body_owner_[static_cast<std::size_t>(best_idx)] = static_cast<int>(manip_idx);
  SetPieceGraspCollisions(model, best_idx);
  st.grasped_body = best_idx;
  st.grasp_start_step = step;
  st.breakaway_armed = false;
  ++st.captures;
}

bool ManipulatorRules::AfterStep(mjModel& model, mjData& data, uint64_t step,
                                 const MatchInput& /*input*/) {
  for (std::size_t i = 0; i < states_.size(); ++i) {
    if (states_[i].spec.mode == config::SimulationManipulatorMode::kHopper) {
      StepHopperAfter(model, data, i, step);
    } else {
      StepGraspAfter(model, data, i, step);
    }
  }
  return true;
}

std::unique_ptr<WorldRules> MakeManipulatorRules(
    const mjModel& model, int robot_root_body,
    std::span<const config::SimulationManipulatorConfig> configs) {
  if (configs.empty()) return nullptr;
  if (robot_root_body <= 0 || robot_root_body >= model.nbody) {
    Refuse("manipulator rules: robot_root_body " +
           std::to_string(robot_root_body) + " is out of range");
  }

  std::vector<ManipulatorRules::Spec> specs;
  specs.reserve(configs.size());
  for (const config::SimulationManipulatorConfig& cfg : configs) {
    const std::string where =
        "[simulation.mujoco.manipulators] '" + cfg.name + "': ";
    ManipulatorRules::Spec spec;
    spec.name = cfg.name;
    spec.mode = cfg.mode;
    spec.robot_root = robot_root_body;
    spec.capture_site =
        RequireRobotSite(model, robot_root_body, cfg.capture_site, where,
                         "capture_site", /*require_box=*/true);
    spec.eject_site =
        cfg.eject_site.empty()
            ? spec.capture_site
            : RequireRobotSite(model, robot_root_body, cfg.eject_site, where,
                               "eject_site", /*require_box=*/false);

    if (!cfg.gate_joint.empty()) {
      int unused_dof = -1;
      (void)RequireRobot1DofJoint(model, robot_root_body, cfg.gate_joint, where,
                                  "gate_joint", spec.gate_qpos, unused_dof);
    }
    spec.min_gate_position = cfg.min_gate_position;
    spec.max_gate_position = cfg.max_gate_position;

    if (!cfg.roller_joint.empty()) {
      int unused_qpos = -1;
      (void)RequireRobot1DofJoint(model, robot_root_body, cfg.roller_joint,
                                  where, "roller_joint", unused_qpos,
                                  spec.roller_dof);
    }
    spec.roller_sign = cfg.roller_sign;
    spec.min_roller_speed_radps = cfg.min_roller_speed_radps;
    spec.max_capture_speed_mps = cfg.max_capture_speed_mps;
    spec.eject_speed_radps = cfg.eject_speed_radps;
    spec.eject_velocity_mps = cfg.eject_velocity_mps;
    spec.recapture_cooldown_s = cfg.recapture_cooldown_s;

    if (cfg.mode == config::SimulationManipulatorMode::kHopper) {
      spec.slot_sites.reserve(cfg.slot_sites.size());
      for (const std::string& slot : cfg.slot_sites) {
        spec.slot_sites.push_back(RequireRobotSite(model, robot_root_body, slot,
                                                   where, "slot_sites",
                                                   /*require_box=*/false));
      }
      spec.capacity = cfg.capacity > 0
                          ? cfg.capacity
                          : static_cast<std::uint32_t>(spec.slot_sites.size());
      if (spec.capacity == 0 || spec.capacity > spec.slot_sites.size()) {
        Refuse(where + "capacity must be in [1, slot_sites.size()]");
      }
      spec.capture_preloaded_in_slots = cfg.capture_preloaded_in_slots;
      if (!cfg.feed_joint.empty()) {
        int unused_qpos = -1;
        (void)RequireRobot1DofJoint(model, robot_root_body, cfg.feed_joint,
                                    where, "feed_joint", unused_qpos,
                                    spec.feed_dof);
      }
      spec.feed_sign = cfg.feed_sign;
      spec.min_feed_speed_radps = cfg.min_feed_speed_radps;
      spec.feed_rate_hz = cfg.feed_rate_hz;
      if (!cfg.release_site.empty()) {
        spec.release_site = RequireRobotSite(
            model, robot_root_body, cfg.release_site, where, "release_site",
            /*require_box=*/false);
      }
      spec.release_velocity_mps = cfg.release_velocity_mps;
    } else {
      spec.hold_site = RequireRobotSite(model, robot_root_body, cfg.hold_site,
                                        where, "hold_site",
                                        /*require_box=*/false);
      spec.grasp_stiffness_n_per_m = cfg.grasp_stiffness_n_per_m;
      spec.grasp_damping_n_per_mps = cfg.grasp_damping_n_per_mps;
      spec.grasp_rot_stiffness_nm_per_rad = cfg.grasp_rot_stiffness_nm_per_rad;
      spec.grasp_rot_damping_nm_per_radps = cfg.grasp_rot_damping_nm_per_radps;
      spec.breakaway_force_n = cfg.breakaway_force_n;
      spec.breakaway_torque_nm = cfg.breakaway_torque_nm;
      spec.release_on_gate_open = cfg.release_on_gate_open;
    }
    specs.push_back(std::move(spec));
  }
  return std::make_unique<ManipulatorRules>(std::move(specs));
}

}  // namespace talos::simulation::mujoco
