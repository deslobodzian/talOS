#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "talOS/simulation/mujoco/manipulator.h"
#include "talOS/simulation/mujoco/manipulator_internal.h"

namespace talos::simulation::mujoco {

namespace {

using manip_internal::At;
using manip_internal::CaptureGatesSatisfied;
using manip_internal::ComputeGraspRelQuat;
using manip_internal::Cross3;
using manip_internal::ForwardFeedActive;
using manip_internal::GateSatisfied;
using manip_internal::InsideBox;
using manip_internal::IsFinite;
using manip_internal::kMinPreloadMatchRadiusM;
using manip_internal::kSlotTransitionS;
using manip_internal::ResistiveDragTorque;
using manip_internal::ReverseEjectActive;
using manip_internal::RotateLocalToWorld;
using manip_internal::RotateWorldToLocal;
using manip_internal::ScaleToLimit;

constexpr double kLaneMatchTolM = 0.09;
constexpr double kMaxChassisInertialAccelMps2 = 15.0;
constexpr double kIntakeLoadTorqueNm = 0.35;
constexpr double kFloorPerBallTorqueNm = 0.05;
constexpr double kFeederLoadTorqueNm = 0.25;
constexpr double kUpstreamBeamGapM = 0.055;

}  // namespace

void ManipulatorRules::ClaimPreloadedPieces(const mjModel& model, mjData& data,
                                            uint64_t step) noexcept {
  for (std::size_t m_idx = 0; m_idx < states_.size(); ++m_idx) {
    RuntimeState& st = states_[m_idx];
    const Spec& spec = st.spec;
    if (spec.mode == config::SimulationManipulatorMode::kGrasp) {
      if (!spec.preload_capture || st.grasped_body >= 0) continue;
      if (spec.release_on_gate_open && !GateSatisfied(data, spec)) continue;
      const mjtNum* hold_pos = At(data.site_xpos, 3, spec.hold_site);
      const mjtNum* hold_mat = At(data.site_xmat, 9, spec.hold_site);
      if (!IsFinite(hold_pos, 3) || !IsFinite(hold_mat, 9)) continue;

      int best_idx = -1;
      double best_dist_sq = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < bodies_.size(); ++i) {
        if (body_owner_[i] >= 0 || st.eligible_body[i] == 0) continue;
        const FreeBody& fb = bodies_[i];
        const mjtNum* pos = data.qpos + fb.qpos;
        if (!InsideBox(model, data, spec.capture_site, pos)) continue;
        const double dx = pos[0] - hold_pos[0];
        const double dy = pos[1] - hold_pos[1];
        const double dz = pos[2] - hold_pos[2];
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < best_dist_sq) {
          best_dist_sq = d2;
          best_idx = static_cast<int>(i);
        }
      }
      if (best_idx < 0) continue;

      const FreeBody& fb = bodies_[static_cast<std::size_t>(best_idx)];
      const mjtNum* piece_quat = At(data.xquat, 4, fb.body);
      if (!IsFinite(piece_quat, 4)) continue;

      st.grasp_rel_quat = ComputeGraspRelQuat(spec, hold_mat, piece_quat);
      body_owner_[static_cast<std::size_t>(best_idx)] = static_cast<int>(m_idx);
      SetPieceGraspCollisions(model, data, st, best_idx);
      st.grasped_body = best_idx;
      st.grasp_start_step = step;
      st.breakaway_armed = false;
      st.prev_hold_vel_valid = false;
      ++st.preloaded;
      continue;
    }
    if (spec.mode != config::SimulationManipulatorMode::kHopper ||
        !spec.capture_preloaded_in_slots) {
      continue;
    }
    for (std::uint32_t s = 0;
         s < spec.capacity && st.held_count < spec.capacity; ++s) {
      if (st.slots[s].body_index >= 0) continue;
      const int site = spec.slot_sites[s];
      const mjtNum* site_pos = At(data.site_xpos, 3, site);
      if (!IsFinite(site_pos, 3)) continue;

      int best_body = -1;
      double best_dist_sq = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < bodies_.size(); ++i) {
        if (body_owner_[i] >= 0 || st.eligible_body[i] == 0) continue;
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

      std::array<mjtNum, 6> site_vel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, site, site_vel.data(), 0);
      body_owner_[static_cast<std::size_t>(best_body)] =
          static_cast<int>(m_idx);
      SetPieceCollisionsDisabled(model, data, best_body);
      const FreeBody& fb = bodies_[static_cast<std::size_t>(best_body)];
      mjtNum* qpos = data.qpos + fb.qpos;
      mjtNum* qvel = data.qvel + fb.dof;
      qpos[0] = site_pos[0];
      qpos[1] = site_pos[1];
      qpos[2] = site_pos[2];
      qvel[0] = IsFinite(site_vel.data() + 3, 3) ? site_vel[3] : 0.0;
      qvel[1] = IsFinite(site_vel.data() + 3, 3) ? site_vel[4] : 0.0;
      qvel[2] = IsFinite(site_vel.data() + 3, 3) ? site_vel[5] : 0.0;
      qvel[3] = 0.0;
      qvel[4] = 0.0;
      qvel[5] = 0.0;
      st.slots[s] = HeldSlot{
          .body_index = best_body,
          .local_offset_m = {0.0, 0.0, 0.0},
          .transition_remaining_s = 0.0,
      };
      ++st.held_count;
      ++st.preloaded;
    }
  }
}

void ManipulatorRules::StepHopperBefore(const mjModel& model, mjData& data,
                                        std::size_t manip_idx,
                                        uint64_t step) noexcept {
  RuntimeState& st = states_[manip_idx];
  const Spec& spec = st.spec;
  const double dt = model.opt.timestep;
  const bool gravity_on = (model.opt.disableflags & mjDSBL_GRAVITY) == 0 &&
                          IsFinite(model.opt.gravity, 3);

  // Compute clamped horizontal acceleration of robot_root so carried hopper
  // mass imparts real inertial resistance as well as static gravitational load.
  std::array<double, 3> root_accel = {0.0, 0.0, 0.0};
  const int root = spec.robot_root;
  if (root > 0 && root < model.nbody && dt > 0.0) {
    std::array<mjtNum, 6> root_vel{};
    mj_objectVelocity(&model, &data, mjOBJ_XBODY, root, root_vel.data(), 0);
    if (IsFinite(root_vel.data() + 3, 3)) {
      const std::array<double, 3> cur_v = {root_vel[3], root_vel[4],
                                           root_vel[5]};
      if (st.prev_root_vel_valid) {
        root_accel = {(cur_v[0] - st.prev_root_vel[0]) / dt,
                      (cur_v[1] - st.prev_root_vel[1]) / dt, 0.0};
        ScaleToLimit(root_accel, kMaxChassisInertialAccelMps2);
      }
      st.prev_root_vel = cur_v;
      st.prev_root_vel_valid = true;
    }
  }

  const mjtNum* root_com =
      (root > 0 && root < model.nbody) ? At(data.xipos, 3, root) : nullptr;
  const bool root_com_valid = root_com != nullptr && IsFinite(root_com, 3);

  for (std::uint32_t s = 0; s < spec.capacity; ++s) {
    const int body_idx = st.slots[s].body_index;
    if (body_idx < 0) continue;
    const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
    if (!(fb.mass_kg > 0.0)) continue;

    if (gravity_on) {
      AddBodyXfrc(data, fb.body,
                  {-fb.mass_kg * model.opt.gravity[0],
                   -fb.mass_kg * model.opt.gravity[1],
                   -fb.mass_kg * model.opt.gravity[2]},
                  {0.0, 0.0, 0.0});
    }

    // Equal-and-opposite gravitational + clamped inertial load onto robot root
    // at the slot's world position so carried pieces load suspension and drive.
    if (root_com_valid) {
      const std::array<double, 3> load = {
          (gravity_on ? fb.mass_kg * model.opt.gravity[0] : 0.0) -
              fb.mass_kg * root_accel[0],
          (gravity_on ? fb.mass_kg * model.opt.gravity[1] : 0.0) -
              fb.mass_kg * root_accel[1],
          (gravity_on ? fb.mass_kg * model.opt.gravity[2] : 0.0),
      };
      const mjtNum* slot_pos = At(data.site_xpos, 3, spec.slot_sites[s]);
      std::array<double, 3> torque = {0.0, 0.0, 0.0};
      if (IsFinite(slot_pos, 3)) {
        const std::array<double, 3> r = {slot_pos[0] - root_com[0],
                                         slot_pos[1] - root_com[1],
                                         slot_pos[2] - root_com[2]};
        torque = Cross3(r, load);
      }
      AddBodyXfrc(data, root, load, torque);
    }
  }

  // Resistive motor torque loads on intake/floor/feeder rollers while moving
  // pieces. Strictly dissipative (zeroed at rest).
  if (step < st.roller_load_until_step) {
    if (spec.roller_dof >= 0) {
      AddDofQfrc(
          data, spec.roller_dof,
          ResistiveDragTorque(data.qvel[spec.roller_dof], kIntakeLoadTorqueNm));
    }
    if (spec.aux_roller_dof >= 0) {
      AddDofQfrc(data, spec.aux_roller_dof,
                 ResistiveDragTorque(data.qvel[spec.aux_roller_dof],
                                     kIntakeLoadTorqueNm));
    }
  }
  if (st.held_count > 0 && ForwardFeedActive(data, spec)) {
    const double floor_load =
        kFloorPerBallTorqueNm * static_cast<double>(st.held_count);
    if (spec.aux_feed_dof >= 0) {
      AddDofQfrc(data, spec.aux_feed_dof,
                 ResistiveDragTorque(data.qvel[spec.aux_feed_dof], floor_load));
    }
    if (spec.feed_dof >= 0 && step < st.feed_load_until_step) {
      AddDofQfrc(
          data, spec.feed_dof,
          ResistiveDragTorque(data.qvel[spec.feed_dof], kFeederLoadTorqueNm));
    }
  }
}

void ManipulatorRules::StepHopperAfter(const mjModel& model, mjData& data,
                                       std::size_t manip_idx,
                                       uint64_t step) noexcept {
  RuntimeState& st = states_[manip_idx];
  const Spec& spec = st.spec;
  const double dt = model.opt.timestep;

  // 1. Hold and smoothly advance all currently held pieces in their slots.
  for (std::uint32_t s = 0; s < spec.capacity; ++s) {
    HeldSlot& slot = st.slots[s];
    if (slot.body_index < 0) continue;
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

  // Helper to move an occupied slot `src` into an empty slot `dst` smoothly.
  auto move_slot = [&](std::uint32_t src, std::uint32_t dst) {
    const int moved_idx = st.slots[src].body_index;
    const FreeBody& moved_fb = bodies_[static_cast<std::size_t>(moved_idx)];
    const mjtNum* cur_pos = data.qpos + moved_fb.qpos;
    const int new_site = spec.slot_sites[dst];
    const mjtNum* new_site_pos = At(data.site_xpos, 3, new_site);
    const mjtNum* new_site_mat = At(data.site_xmat, 9, new_site);
    std::array<double, 3> local_off = {0.0, 0.0, 0.0};
    if (IsFinite(cur_pos, 3) && IsFinite(new_site_pos, 3) &&
        IsFinite(new_site_mat, 9)) {
      local_off =
          RotateWorldToLocal(new_site_mat, {cur_pos[0] - new_site_pos[0],
                                            cur_pos[1] - new_site_pos[1],
                                            cur_pos[2] - new_site_pos[2]});
    }
    st.slots[dst] = HeldSlot{
        .body_index = moved_idx,
        .local_offset_m = local_off,
        .transition_remaining_s = kSlotTransitionS,
    };
    st.slots[src] = HeldSlot{};
  };

  // Pull the next upstream piece in the same Y-lane into `vac` (no sideways
  // zigzagging across the hopper).
  auto advance_lane = [&](std::uint32_t vac) {
    for (std::uint32_t hops = 0; hops < spec.capacity; ++hops) {
      const auto& vp = st.slot_root_pos[vac];
      int best_src = -1;
      double best_cost = std::numeric_limits<double>::infinity();
      for (std::uint32_t s = 0; s < spec.capacity; ++s) {
        if (s == vac || st.slots[s].body_index < 0) continue;
        const auto& sp = st.slot_root_pos[s];
        if (std::fabs(sp[1] - vp[1]) > kLaneMatchTolM) continue;
        // Prefer pieces behind (smaller x) or above (larger z), i.e. upstream.
        if (sp[0] > vp[0] + 0.02 && sp[2] < vp[2] - 0.02) continue;
        const double dx = vp[0] - sp[0];
        const double dz = sp[2] - vp[2];
        const double cost =
            (dz > 0.02 ? 2.0 * dz : 0.0) + std::fabs(dx) + 0.01 * s;
        if (cost < best_cost) {
          best_cost = cost;
          best_src = static_cast<int>(s);
        }
      }
      if (best_src < 0) break;
      move_slot(static_cast<std::uint32_t>(best_src), vac);
      vac = static_cast<std::uint32_t>(best_src);
    }
  };

  // 2. Reverse eject: requires gate deployed/open + reverse roller spin.
  //    Pops the rear-most (highest-index) occupied piece out eject_site.
  if (st.held_count > 0 && GateSatisfied(data, spec) &&
      ReverseEjectActive(data, spec) && step >= st.next_eject_step) {
    int eject_slot = -1;
    for (int s = static_cast<int>(spec.capacity) - 1; s >= 0; --s) {
      if (st.slots[static_cast<std::size_t>(s)].body_index >= 0) {
        eject_slot = s;
        break;
      }
    }
    if (eject_slot >= 0) {
      const int body_idx =
          st.slots[static_cast<std::size_t>(eject_slot)].body_index;
      const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
      if (SiteClearOfFreePieces(model, data, spec.eject_site, fb.radius_m)) {
        const mjtNum* eject_pos = At(data.site_xpos, 3, spec.eject_site);
        const mjtNum* eject_mat = At(data.site_xmat, 9, spec.eject_site);
        std::array<mjtNum, 6> eject_vel{};
        mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.eject_site,
                          eject_vel.data(), 0);
        if (IsFinite(eject_pos, 3) && IsFinite(eject_mat, 9) &&
            IsFinite(eject_vel.data(), 6)) {
          RestorePieceCollisions(model, data, body_idx);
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
          st.slots[static_cast<std::size_t>(eject_slot)] = HeldSlot{};
          --st.held_count;
          ++st.ejects;
          st.next_eject_step = step + st.feed_interval_steps;
          st.roller_load_until_step = step + st.load_pulse_steps;
        }
      }
    }
  }

  // 3. Forward feed: pop the front-most occupied slot into release_site (or
  //    immediately upstream of release_site when release_velocity_mps > 0 so
  //    the piece physically transits shooter beam breaks before launch), then
  //    advance the vacated lane smoothly without cross-hopper zigzagging.
  if (st.held_count > 0 && spec.release_site >= 0 &&
      ForwardFeedActive(data, spec) && step >= st.next_feed_step) {
    int feed_slot = -1;
    for (std::uint32_t s = 0; s < spec.capacity; ++s) {
      if (st.slots[s].body_index >= 0) {
        feed_slot = static_cast<int>(s);
        break;
      }
    }
    if (feed_slot >= 0) {
      const int body_idx =
          st.slots[static_cast<std::size_t>(feed_slot)].body_index;
      const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
      const mjtNum* rel_pos = At(data.site_xpos, 3, spec.release_site);
      const mjtNum* rel_mat = At(data.site_xmat, 9, spec.release_site);
      std::array<mjtNum, 6> rel_vel{};
      mj_objectVelocity(&model, &data, mjOBJ_SITE, spec.release_site,
                        rel_vel.data(), 0);
      if (IsFinite(rel_pos, 3) && IsFinite(rel_mat, 9) &&
          IsFinite(rel_vel.data(), 6)) {
        const std::array<double, 3> x_axis = {rel_mat[0], rel_mat[3],
                                              rel_mat[6]};
        std::array<double, 3> spawn_pos = {rel_pos[0], rel_pos[1], rel_pos[2]};
        const bool upstream_feed =
            spec.release_velocity_mps > 0.0 &&
            model.site_type[spec.release_site] == mjGEOM_BOX;
        if (upstream_feed) {
          const double half_x = At(model.site_size, 3, spec.release_site)[0];
          const double offset = half_x + kUpstreamBeamGapM;
          spawn_pos[0] -= offset * x_axis[0];
          spawn_pos[1] -= offset * x_axis[1];
          spawn_pos[2] -= offset * x_axis[2];
        }
        const bool clear =
            SiteClearOfFreePieces(model, data, spec.release_site,
                                  fb.radius_m) &&
            (!upstream_feed ||
             PointClearOfFreePieces(data, spawn_pos, fb.radius_m));
        if (clear) {
          RestorePieceCollisions(model, data, body_idx);
          mjtNum* qpos = data.qpos + fb.qpos;
          mjtNum* qvel = data.qvel + fb.dof;
          qpos[0] = spawn_pos[0];
          qpos[1] = spawn_pos[1];
          qpos[2] = spawn_pos[2];
          qvel[0] = rel_vel[3] + spec.release_velocity_mps * x_axis[0];
          qvel[1] = rel_vel[4] + spec.release_velocity_mps * x_axis[1];
          qvel[2] = rel_vel[5] + spec.release_velocity_mps * x_axis[2];
          qvel[3] = 0.0;
          qvel[4] = 0.0;
          qvel[5] = 0.0;
          body_owner_[static_cast<std::size_t>(body_idx)] = -1;
          body_cooldown_until_step_[static_cast<std::size_t>(body_idx)] =
              step + st.recapture_cooldown_steps;
          st.slots[static_cast<std::size_t>(feed_slot)] = HeldSlot{};
          --st.held_count;
          ++st.releases;
          st.next_feed_step = step + st.feed_interval_steps;
          st.feed_load_until_step = step + st.load_pulse_steps;

          advance_lane(static_cast<std::uint32_t>(feed_slot));
          // If slot 0 (feeder mouth) is now empty because its lane drained,
          // funnel one front-most occupied neighbor into slot 0 and advance
          // that neighbor's lane straight forward.
          if (st.slots[0].body_index < 0 && st.held_count > 0) {
            for (std::uint32_t s = 1; s < spec.capacity; ++s) {
              if (st.slots[s].body_index >= 0) {
                move_slot(s, 0);
                advance_lane(s);
                break;
              }
            }
          }
        }
      }
    }
  }

  // 4. Physics-gated capture from capture_site into the best lane-aligned
  //    empty slot (front-most lower-tier slot matching the piece's Y lane).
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

  const mjtNum* root_pos = At(data.xpos, 3, spec.robot_root);
  const mjtNum* root_mat = At(data.xmat, 9, spec.robot_root);
  const bool root_valid = IsFinite(root_pos, 3) && IsFinite(root_mat, 9);

  for (std::size_t i = 0; i < bodies_.size() && st.held_count < spec.capacity;
       ++i) {
    if (body_owner_[i] >= 0 || st.eligible_body[i] == 0 ||
        step < body_cooldown_until_step_[i]) {
      continue;
    }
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

    // Choose front-most lower-tier empty slot aligned with the piece's Y lane.
    std::array<double, 3> local_ball = {0.0, 0.0, 0.0};
    if (root_valid) {
      local_ball = RotateWorldToLocal(
          root_mat,
          {pos[0] - root_pos[0], pos[1] - root_pos[1], pos[2] - root_pos[2]});
    }
    int best_slot = -1;
    double best_score = std::numeric_limits<double>::infinity();
    for (std::uint32_t s = 0; s < spec.capacity; ++s) {
      if (st.slots[s].body_index >= 0) continue;
      const auto& sp = st.slot_root_pos[s];
      const double lane_pen =
          root_valid ? 2.5 * std::fabs(sp[1] - local_ball[1]) : 0.0;
      const double tier_pen = 1.5 * sp[2];
      const double front_pen = -0.5 * sp[0];
      const double score = lane_pen + tier_pen + front_pen + 0.001 * s;
      if (score < best_score) {
        best_score = score;
        best_slot = static_cast<int>(s);
      }
    }
    if (best_slot < 0) break;

    const int slot_site = spec.slot_sites[static_cast<std::size_t>(best_slot)];
    const mjtNum* slot_pos = At(data.site_xpos, 3, slot_site);
    const mjtNum* slot_mat = At(data.site_xmat, 9, slot_site);
    std::array<mjtNum, 6> slot_vel{};
    mj_objectVelocity(&model, &data, mjOBJ_SITE, slot_site, slot_vel.data(), 0);
    if (!IsFinite(slot_pos, 3) || !IsFinite(slot_mat, 9)) continue;

    body_owner_[i] = static_cast<int>(manip_idx);
    SetPieceCollisionsDisabled(model, data, static_cast<int>(i));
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
    st.slots[static_cast<std::size_t>(best_slot)] = HeldSlot{
        .body_index = static_cast<int>(i),
        .local_offset_m = local_off,
        .transition_remaining_s = kSlotTransitionS,
    };
    ++st.held_count;
    ++st.captures;
    st.roller_load_until_step = step + st.load_pulse_steps;
  }
}

}  // namespace talos::simulation::mujoco
