#include "talOS/simulation/mujoco/manipulator.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/simulation/mujoco/manipulator_internal.h"

namespace talos::simulation::mujoco {

namespace {

using manip_internal::At;
using manip_internal::InsideBox;
using manip_internal::IsFinite;
using manip_internal::kReleaseClearRadiusScale;
using manip_internal::RotateWorldToLocal;

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(message);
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
  constexpr uint64_t kMaxStepCount = std::numeric_limits<uint64_t>::max() / 2;
  if (raw >= static_cast<double>(kMaxStepCount)) {
    return kMaxStepCount;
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
                          int& out_qpos, int& out_dof,
                          int* out_body = nullptr) {
  const int joint = mj_name2id(&model, mjOBJ_JOINT, joint_name.c_str());
  if (joint < 0 || joint >= model.njnt) {
    Refuse(where + role + " joint '" + joint_name +
           "' does not exist in model");
  }
  const int body = model.jnt_bodyid[joint];
  if (model.body_rootid[body] != robot_root) {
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
  if (out_body != nullptr) *out_body = body;
  return joint;
}

void ParseAuxJointToken(const mjModel& model, int robot_root,
                        const std::string& value, const std::string& where,
                        const char* role, int& out_dof, double& out_sign,
                        double& out_min_speed) {
  const std::size_t c1 = value.find(':');
  const std::size_t c2 =
      c1 != std::string::npos ? value.find(':', c1 + 1) : std::string::npos;
  if (c1 == std::string::npos || c2 == std::string::npos) {
    Refuse(where + role + " directive '" + value +
           "' must have format <joint>:<sign>:<min_radps>");
  }
  const std::string joint_name = value.substr(0, c1);
  double sign = 1.0;
  double min_speed = 0.0;
  try {
    sign = std::stod(value.substr(c1 + 1, c2 - c1 - 1));
    min_speed = std::stod(value.substr(c2 + 1));
  } catch (const std::exception&) {
    Refuse(where + role + " directive '" + value + "' has invalid numbers");
  }
  if ((sign != 1.0 && sign != -1.0) || !std::isfinite(min_speed) ||
      min_speed < 0.0) {
    Refuse(where + role + " directive '" + value +
           "' requires sign in {-1, +1} and finite non-negative min_radps");
  }
  int unused_qpos = -1;
  (void)RequireRobot1DofJoint(model, robot_root, joint_name, where, role,
                              unused_qpos, out_dof);
  out_sign = sign;
  out_min_speed = min_speed;
}

bool ParseAuxBoolToken(const std::string& value, const std::string& where,
                       const char* role) {
  if (value == "1" || value == "true") return true;
  if (value == "0" || value == "false") return false;
  Refuse(where + role + " directive '" + value +
         "' must be '0', '1', 'false', or 'true'");
}

void ApplyOptionalAuxDirectives(const mjModel& model, int robot_root,
                                const std::string& where,
                                ManipulatorRules::Spec& spec) {
  const std::string text_name = "manipulator_aux:" + spec.name;
  const int text_id = mj_name2id(&model, mjOBJ_TEXT, text_name.c_str());
  if (text_id < 0 || text_id >= model.ntext) return;
  const char* raw = model.text_data + model.text_adr[text_id];
  if (raw == nullptr || raw[0] == '\0') return;

  std::istringstream iss(raw);
  std::string token;
  while (iss >> token) {
    const std::size_t eq = token.find('=');
    if (eq == std::string::npos || eq == 0 || eq + 1 >= token.size()) {
      Refuse(where + "malformed manipulator_aux token '" + token + "'");
    }
    const std::string key = token.substr(0, eq);
    const std::string val = token.substr(eq + 1);
    if (key == "piece_prefix") {
      spec.piece_prefix = val;
    } else if (key == "aux_roller") {
      ParseAuxJointToken(model, robot_root, val, where, "aux_roller",
                         spec.aux_roller_dof, spec.aux_roller_sign,
                         spec.aux_min_roller_speed_radps);
    } else if (key == "aux_feed") {
      ParseAuxJointToken(model, robot_root, val, where, "aux_feed",
                         spec.aux_feed_dof, spec.aux_feed_sign,
                         spec.aux_min_feed_speed_radps);
    } else if (key == "align_hold") {
      spec.align_hold = ParseAuxBoolToken(val, where, "align_hold");
    } else if (key == "preload_capture") {
      spec.preload_capture = ParseAuxBoolToken(val, where, "preload_capture");
    } else {
      Refuse(where + "unknown manipulator_aux key '" + key + "'");
    }
  }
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

bool ManipulatorRules::IsBodyCarriedByRobot(int body_id) const noexcept {
  if (body_id <= 0 ||
      static_cast<std::size_t>(body_id) >= body_to_index_.size()) {
    return false;
  }
  const int idx = body_to_index_[static_cast<std::size_t>(body_id)];
  return idx >= 0 && body_owner_[static_cast<std::size_t>(idx)] >= 0;
}

void ManipulatorRules::Attach(const mjModel& model, mjData& data) {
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
    if (spec.roller_dof >= model.nv || spec.aux_roller_dof >= model.nv) {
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
      if (spec.feed_dof >= model.nv || spec.aux_feed_dof >= model.nv) {
        Refuse(where + "feed_dof is out of range");
      }
      if (spec.release_site >= model.nsite) {
        Refuse(where + "release_site is out of range");
      }
      st.slots.assign(spec.capacity, HeldSlot{});
      st.slot_root_pos.assign(spec.capacity, {0.0, 0.0, 0.0});
      const mjtNum* root_pos = At(data.xpos, 3, spec.robot_root);
      const mjtNum* root_mat = At(data.xmat, 9, spec.robot_root);
      if (IsFinite(root_pos, 3) && IsFinite(root_mat, 9)) {
        for (std::uint32_t s = 0; s < spec.capacity; ++s) {
          const mjtNum* spos = At(data.site_xpos, 3, spec.slot_sites[s]);
          if (IsFinite(spos, 3)) {
            st.slot_root_pos[s] = RotateWorldToLocal(
                root_mat, {spos[0] - root_pos[0], spos[1] - root_pos[1],
                           spos[2] - root_pos[2]});
          }
        }
      }
      st.feed_interval_steps = SecondsToSteps(1.0 / spec.feed_rate_hz, dt, 1);
    } else {
      if (spec.hold_site < 0 || spec.hold_site >= model.nsite) {
        Refuse(where + "hold_site is out of range");
      }
      st.slots.clear();
      st.slot_root_pos.clear();
      st.feed_interval_steps = 1;
    }
    st.held_count = 0;
    st.grasped_body = -1;
    st.grasp_start_step = 0;
    st.breakaway_armed = false;
    st.grasp_rel_quat = {1.0, 0.0, 0.0, 0.0};
    st.prev_hold_vel = {0.0, 0.0, 0.0};
    st.prev_hold_vel_valid = false;
    st.ignored_finger_bodies = {-1, -1, -1};
    st.ignored_finger_count = 0;
    st.recapture_cooldown_steps =
        spec.recapture_cooldown_s > 0.0
            ? SecondsToSteps(spec.recapture_cooldown_s, dt, 1)
            : 0;
    st.load_pulse_steps =
        SecondsToSteps(manip_internal::kLoadPulseDurationS, dt, 1);
    st.next_feed_step = 0;
    st.next_eject_step = 0;
    st.roller_load_until_step = 0;
    st.feed_load_until_step = 0;
    st.prev_root_vel = {0.0, 0.0, 0.0};
    st.prev_root_vel_valid = false;
    st.preloaded = 0;
    st.captures = 0;
    st.releases = 0;
    st.ejects = 0;
    st.breakaways = 0;
  }

  const int robot_root = states_.empty() ? -1 : states_.front().spec.robot_root;

  bodies_.clear();
  body_geoms_.clear();
  body_to_index_.assign(static_cast<std::size_t>(model.nbody), -1);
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

    fb.geom_start = body_geoms_.size();
    const int g_first = model.body_geomadr[b];
    const int g_num = model.body_geomnum[b];
    double max_r = 0.0;
    for (int g = g_first; g >= 0 && g < g_first + g_num && g < model.ngeom;
         ++g) {
      body_geoms_.push_back(g);
      const double r = model.geom_rbound[g];
      if (r > max_r && std::isfinite(r)) max_r = r;
    }
    fb.geom_count = body_geoms_.size() - fb.geom_start;
    fb.radius_m = max_r;
    body_to_index_[static_cast<std::size_t>(b)] =
        static_cast<int>(bodies_.size());
    bodies_.push_back(fb);
  }

  for (RuntimeState& st : states_) {
    st.eligible_body.assign(bodies_.size(), 1);
    if (!st.spec.piece_prefix.empty()) {
      for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const char* raw_name = mj_id2name(&model, mjOBJ_BODY, bodies_[i].body);
        const std::string_view name = raw_name != nullptr
                                          ? std::string_view(raw_name)
                                          : std::string_view();
        st.eligible_body[i] = name.starts_with(st.spec.piece_prefix) ? 1 : 0;
      }
    }
  }

  body_owner_.assign(bodies_.size(), -1);
  body_cooldown_until_step_.assign(bodies_.size(), 0);
  dirty_xfrc_bodies_.clear();
  dirty_xfrc_bodies_.reserve(static_cast<std::size_t>(model.nbody));
  body_dirty_.assign(static_cast<std::size_t>(model.nbody), 0);
  applied_xfrc_.assign(static_cast<std::size_t>(model.nbody),
                       std::array<double, 6>{});
  dirty_qfrc_.clear();
  dirty_qfrc_.reserve(static_cast<std::size_t>(model.nv) + states_.size() * 4);
  preloads_scanned_ = false;
}

void ManipulatorRules::Reset(const mjModel& model, mjData& data,
                             uint64_t /*seed*/) {
  // MujocoPlant::Reset runs mj_resetData before WorldRules::Reset, which
  // already zeroes data.xfrc_applied and data.qfrc_applied. Clearing internal
  // dirty trackers without subtracting from data avoids injecting negated
  // phantom wrenches/torques into the fresh episode.
  for (const int body : dirty_xfrc_bodies_) {
    const auto idx = static_cast<std::size_t>(body);
    applied_xfrc_[idx] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    body_dirty_[idx] = 0;
  }
  dirty_xfrc_bodies_.clear();
  dirty_qfrc_.clear();
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    if (body_owner_[i] >= 0) {
      RestorePieceCollisions(model, data, static_cast<int>(i));
    }
  }
  std::fill(body_owner_.begin(), body_owner_.end(), -1);
  std::fill(body_cooldown_until_step_.begin(), body_cooldown_until_step_.end(),
            0);
  for (RuntimeState& st : states_) {
    if (st.grasped_body >= 0) {
      ClearGraspCollisionIgnores(data, st, st.grasped_body);
    }
    std::fill(st.slots.begin(), st.slots.end(), HeldSlot{});
    st.held_count = 0;
    st.next_feed_step = 0;
    st.next_eject_step = 0;
    st.roller_load_until_step = 0;
    st.feed_load_until_step = 0;
    st.prev_root_vel = {0.0, 0.0, 0.0};
    st.prev_root_vel_valid = false;
    st.grasped_body = -1;
    st.grasp_start_step = 0;
    st.breakaway_armed = false;
    st.grasp_rel_quat = {1.0, 0.0, 0.0, 0.0};
    st.prev_hold_vel = {0.0, 0.0, 0.0};
    st.prev_hold_vel_valid = false;
    st.ignored_finger_bodies = {-1, -1, -1};
    st.ignored_finger_count = 0;
    st.preloaded = 0;
    st.captures = 0;
    st.releases = 0;
    st.ejects = 0;
    st.breakaways = 0;
  }
  preloads_scanned_ = false;
}

void ManipulatorRules::ClearDirtyForces(mjData& data) noexcept {
  for (const int body : dirty_xfrc_bodies_) {
    const auto idx = static_cast<std::size_t>(body);
    mjtNum* xfrc = At(data.xfrc_applied, 6, body);
    std::array<double, 6>& delta = applied_xfrc_[idx];
    for (int k = 0; k < 6; ++k) {
      xfrc[k] -= delta[k];
      delta[k] = 0.0;
    }
    body_dirty_[idx] = 0;
  }
  dirty_xfrc_bodies_.clear();
  for (const auto& [dof, torque] : dirty_qfrc_) {
    data.qfrc_applied[dof] -= torque;
  }
  dirty_qfrc_.clear();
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
  const auto idx = static_cast<std::size_t>(body);
  if (body_dirty_[idx] == 0) {
    body_dirty_[idx] = 1;
    dirty_xfrc_bodies_.push_back(body);
  }
  mjtNum* xfrc = At(data.xfrc_applied, 6, body);
  std::array<double, 6>& delta = applied_xfrc_[idx];
  for (int k = 0; k < 3; ++k) {
    xfrc[k] += force[k];
    delta[k] += force[k];
    xfrc[3 + k] += torque[k];
    delta[3 + k] += torque[k];
  }
}

void ManipulatorRules::AddDofQfrc(mjData& data, int dof,
                                  double torque) noexcept {
  if (dof < 0 || !std::isfinite(torque) || torque == 0.0) return;
  data.qfrc_applied[dof] += torque;
  dirty_qfrc_.emplace_back(dof, torque);
}

void ManipulatorRules::SetPieceCollisionsDisabled(const mjModel& model,
                                                  mjData& data,
                                                  int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t i = fb.geom_start; i < fb.geom_start + fb.geom_count; ++i) {
    SetGeomContactOverride(model, data, body_geoms_[i], 0, 0);
  }
}

void ManipulatorRules::SetPieceGraspCollisions(const mjModel& model,
                                               mjData& data, RuntimeState& st,
                                               int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  st.ignored_finger_count = 0;
  auto add_body = [&](int b) {
    if (b <= 0 || b == fb.body) return;
    for (std::size_t k = 0; k < st.ignored_finger_count; ++k) {
      if (st.ignored_finger_bodies[k] == b) return;
    }
    if (st.ignored_finger_count < st.ignored_finger_bodies.size()) {
      st.ignored_finger_bodies[st.ignored_finger_count++] = b;
      AddBodyPairContactIgnore(data, fb.body, b);
    }
  };
  add_body(model.site_bodyid[st.spec.hold_site]);
  add_body(model.site_bodyid[st.spec.capture_site]);
  if (st.spec.gate_body > 0 && st.spec.gate_body != st.spec.robot_root) {
    add_body(st.spec.gate_body);
  }
}

void ManipulatorRules::ClearGraspCollisionIgnores(mjData& data,
                                                  RuntimeState& st,
                                                  int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t k = 0; k < st.ignored_finger_count; ++k) {
    RemoveBodyPairContactIgnore(data, fb.body, st.ignored_finger_bodies[k]);
  }
  st.ignored_finger_count = 0;
}

void ManipulatorRules::RestorePieceCollisions(const mjModel& model,
                                              mjData& data,
                                              int body_index) noexcept {
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_index)];
  for (std::size_t i = fb.geom_start; i < fb.geom_start + fb.geom_count; ++i) {
    ClearGeomContactOverride(model, data, body_geoms_[i]);
  }
}

bool ManipulatorRules::PointClearOfFreePieces(
    const mjData& data, const std::array<double, 3>& point,
    double piece_radius_m) const noexcept {
  const double min_clear =
      piece_radius_m > 0.0 ? kReleaseClearRadiusScale * piece_radius_m : 0.0;
  const double min_clear_sq = min_clear * min_clear;
  if (!(min_clear_sq > 0.0)) return true;
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    if (body_owner_[i] >= 0) continue;
    const mjtNum* pos = data.qpos + bodies_[i].qpos;
    if (!IsFinite(pos, 3)) continue;
    const double dx = pos[0] - point[0];
    const double dy = pos[1] - point[1];
    const double dz = pos[2] - point[2];
    if (dx * dx + dy * dy + dz * dz < min_clear_sq) return false;
  }
  return true;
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

bool ManipulatorRules::BeforeStep(mjModel& model, mjData& data, uint64_t step,
                                  const MatchInput& /*input*/) {
  const mjModel& const_model = model;
  ClearDirtyForces(data);
  if (!preloads_scanned_) {
    preloads_scanned_ = true;
    ClaimPreloadedPieces(const_model, data, step);
  }
  for (std::size_t i = 0; i < states_.size(); ++i) {
    if (states_[i].spec.mode == config::SimulationManipulatorMode::kHopper) {
      StepHopperBefore(const_model, data, i, step);
    } else {
      StepGraspBefore(const_model, data, i, step);
    }
  }
  return true;
}

bool ManipulatorRules::AfterStep(mjModel& model, mjData& data, uint64_t step,
                                 const MatchInput& /*input*/) {
  const mjModel& const_model = model;
  for (std::size_t i = 0; i < states_.size(); ++i) {
    if (states_[i].spec.mode == config::SimulationManipulatorMode::kHopper) {
      StepHopperAfter(const_model, data, i, step);
    } else {
      StepGraspAfter(const_model, data, i, step);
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
                                  "gate_joint", spec.gate_qpos, unused_dof,
                                  &spec.gate_body);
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
    ApplyOptionalAuxDirectives(model, robot_root_body, where, spec);
    specs.push_back(std::move(spec));
  }
  return std::make_unique<ManipulatorRules>(std::move(specs));
}

}  // namespace talos::simulation::mujoco
