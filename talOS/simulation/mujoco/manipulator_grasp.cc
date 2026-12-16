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
using manip_internal::Cross3;
using manip_internal::GateSatisfied;
using manip_internal::InsideBox;
using manip_internal::IsFinite;
using manip_internal::Norm3;
using manip_internal::NormalizeQuat;
using manip_internal::QuatErrorWorldAxisAngle;
using manip_internal::ReverseEjectActive;
using manip_internal::ScaleToLimit;

constexpr double kGraspSettleRadiusM = 0.025;
constexpr double kGraspSettleSpeedMps = 0.25;
constexpr double kGraspSettleMaxS = 0.15;
constexpr double kGraspSettleForceFrac = 0.85;
constexpr double kMaxGraspFeedforwardAccelMps2 = 40.0;

}  // namespace

void ManipulatorRules::ReleaseGrasp(const mjModel& model, mjData& data,
                                    RuntimeState& st, uint64_t step,
                                    bool apply_eject_velocity) noexcept {
  if (st.grasped_body < 0) return;
  const int body_idx = st.grasped_body;
  const FreeBody& fb = bodies_[static_cast<std::size_t>(body_idx)];
  ClearGraspCollisionIgnores(data, st, body_idx);
  RestorePieceCollisions(model, data, body_idx);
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
  st.prev_hold_vel_valid = false;
}

void ManipulatorRules::StepGraspBefore(const mjModel& model, mjData& data,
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

  // Gravity + bounded end-effector acceleration feedforward keeps the piece
  // locked cleanly to fast elevator/arm lifts while still transferring full
  // Newton's 3rd-law weight & inertial load back onto the end-effector body.
  std::array<double, 3> hold_accel = {0.0, 0.0, 0.0};
  const std::array<double, 3> cur_hold_v = {hold_vel[3], hold_vel[4],
                                            hold_vel[5]};
  if (st.prev_hold_vel_valid && dt > 0.0) {
    hold_accel = {(cur_hold_v[0] - st.prev_hold_vel[0]) / dt,
                  (cur_hold_v[1] - st.prev_hold_vel[1]) / dt,
                  (cur_hold_v[2] - st.prev_hold_vel[2]) / dt};
    ScaleToLimit(hold_accel, kMaxGraspFeedforwardAccelMps2);
  }
  st.prev_hold_vel = cur_hold_v;
  st.prev_hold_vel_valid = true;

  const bool gravity_on = (model.opt.disableflags & mjDSBL_GRAVITY) == 0 &&
                          IsFinite(model.opt.gravity, 3);
  std::array<double, 3> ff_force = {0.0, 0.0, 0.0};
  if (fb.mass_kg > 0.0) {
    ff_force = {
        fb.mass_kg *
            (hold_accel[0] - (gravity_on ? model.opt.gravity[0] : 0.0)),
        fb.mass_kg *
            (hold_accel[1] - (gravity_on ? model.opt.gravity[1] : 0.0)),
        fb.mass_kg *
            (hold_accel[2] - (gravity_on ? model.opt.gravity[2] : 0.0)),
    };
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
  std::array<double, 3> pd_force = {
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

  // Evaluate breakaway on residual spring-damper force so high free-air
  // elevator/arm accelerations do not cause spurious drops, while real contact
  // impacts against field structures still snap the grasp cleanly.
  const double pd_force_mag = Norm3(pd_force);
  const double torque_mag = Norm3(torque);
  if (!st.breakaway_armed) {
    ScaleToLimit(pd_force, kGraspSettleForceFrac * spec.breakaway_force_n);
    if (spec.breakaway_torque_nm.has_value()) {
      ScaleToLimit(torque, kGraspSettleForceFrac * *spec.breakaway_torque_nm);
    }
  } else {
    const bool force_exceeded = pd_force_mag > spec.breakaway_force_n;
    const bool torque_exceeded = spec.breakaway_torque_nm.has_value() &&
                                 torque_mag > *spec.breakaway_torque_nm;
    if (force_exceeded || torque_exceeded) {
      ReleaseGrasp(model, data, st, step, /*apply_eject_velocity=*/false);
      ++st.breakaways;
      return;
    }
  }

  const std::array<double, 3> total_force = {
      ff_force[0] + pd_force[0],
      ff_force[1] + pd_force[1],
      ff_force[2] + pd_force[2],
  };

  const mjtNum* piece_com = At(data.xipos, 3, fb.body);
  const std::array<double, 3> r_piece = {
      piece_pos[0] - piece_com[0],
      piece_pos[1] - piece_com[1],
      piece_pos[2] - piece_com[2],
  };
  const std::array<double, 3> piece_moment = Cross3(r_piece, total_force);
  AddBodyXfrc(data, fb.body, total_force,
              {torque[0] + piece_moment[0], torque[1] + piece_moment[1],
               torque[2] + piece_moment[2]});

  const int ee_body = model.site_bodyid[spec.hold_site];
  if (ee_body > 0) {
    const mjtNum* ee_com = At(data.xipos, 3, ee_body);
    const std::array<double, 3> neg_force = {-total_force[0], -total_force[1],
                                             -total_force[2]};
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

void ManipulatorRules::StepGraspAfter(const mjModel& model, mjData& data,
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
  SetPieceGraspCollisions(model, data, st, best_idx);
  st.grasped_body = best_idx;
  st.grasp_start_step = step;
  st.breakaway_armed = false;
  st.prev_hold_vel_valid = false;
  ++st.captures;
}

}  // namespace talos::simulation::mujoco
