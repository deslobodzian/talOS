#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include "talOS/hardware/gateway.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_internal.h"
#include "talOS/simulation/mujoco/world_rules_internal.h"

namespace talos::simulation::mujoco {

namespace {

using internal::At;
using internal::kTwoPi;
using internal::ScopedHook;
using internal::Yaw;

// The warnings after which the world is not trusted (D). mjWARN_INERTIA is
// left to MuJoCo, which prints its first occurrence.
constexpr std::array<int, 6> kFatalWarnings = {
    mjWARN_CONTACTFULL, mjWARN_CNSTRFULL, mjWARN_BADQPOS,
    mjWARN_BADQVEL,     mjWARN_BADQACC,   mjWARN_BADCTRL,
};

// Roll and pitch of a body quaternion (w, x, y, z): intrinsic ZYX Euler angles
// (Rz(yaw) * Ry(pitch) * Rx(roll)).
double Roll(const mjtNum* q) {
  return std::atan2(2.0 * (q[0] * q[1] + q[2] * q[3]),
                    1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
}

double Pitch(const mjtNum* q) {
  const double sinp = 2.0 * (q[0] * q[2] - q[3] * q[1]);
  return std::asin(std::clamp(sinp, -1.0, 1.0));
}

// The joint whose qpos block holds `address` (joints are numbered in qpos
// order), or -1.
int JointOfQpos(const mjModel* m, int address) {
  if (address < 0 || address >= m->nq) return -1;
  int joint = -1;
  for (int j = 0; j < m->njnt && m->jnt_qposadr[j] <= address; ++j) {
    joint = j;
  }
  return joint;
}

const char* WarningName(int warning) {
  switch (warning) {
    case mjWARN_INERTIA:
      return "mjWARN_INERTIA";
    case mjWARN_CONTACTFULL:
      return "mjWARN_CONTACTFULL";
    case mjWARN_CNSTRFULL:
      return "mjWARN_CNSTRFULL";
    case mjWARN_BADQPOS:
      return "mjWARN_BADQPOS";
    case mjWARN_BADQVEL:
      return "mjWARN_BADQVEL";
    case mjWARN_BADQACC:
      return "mjWARN_BADQACC";
    case mjWARN_BADCTRL:
      return "mjWARN_BADCTRL";
    default:
      return "mjWARN_?";
  }
}

void LocalToGlobal(const mjData* d, int body, const mjtNum local_pos[3],
                   const mjtNum local_quat[4], mjtByte sameframe,
                   mjtNum global_pos[3], mjtNum global_mat[9]) {
  const mjtNum* bpos = At(d->xpos, 3, body);
  const mjtNum* bmat = At(d->xmat, 9, body);
  if (sameframe == mjSAMEFRAME_BODY) {
    mju_copy3(global_pos, bpos);
    mju_copy(global_mat, bmat, 9);
    return;
  }
  if (sameframe == mjSAMEFRAME_INERTIA) {
    mju_copy3(global_pos, At(d->xipos, 3, body));
    mju_copy(global_mat, At(d->ximat, 9, body), 9);
    return;
  }
  if (sameframe == mjSAMEFRAME_BODYROT) {
    mju_mulMatVec3(global_pos, bmat, local_pos);
    mju_addTo3(global_pos, bpos);
    mju_copy(global_mat, bmat, 9);
    return;
  }
  if (sameframe == mjSAMEFRAME_INERTIAROT) {
    mju_mulMatVec3(global_pos, bmat, local_pos);
    mju_addTo3(global_pos, bpos);
    mju_copy(global_mat, At(d->ximat, 9, body), 9);
    return;
  }
  mju_mulMatVec3(global_pos, bmat, local_pos);
  mju_addTo3(global_pos, bpos);
  mjtNum q[4];
  mju_mulQuat(q, At(d->xquat, 4, body), local_quat);
  mju_quat2Mat(global_mat, q);
}

void SyncLeafFreeBodyKinematics(const mjModel* m, mjData* d, int body, int jnt,
                                int qpos_adr, int dof_adr, int geom_start,
                                int geom_num) {
  mjtNum* xpos = At(d->xpos, 3, body);
  mjtNum* xquat = At(d->xquat, 4, body);
  mjtNum* xmat = At(d->xmat, 9, body);
  mju_copy3(xpos, d->qpos + qpos_adr);
  mju_copy4(xquat, d->qpos + qpos_adr + 3);
  mju_normalize4(xquat);
  mju_quat2Mat(xmat, xquat);
  mju_copy3(At(d->xanchor, 3, jnt), xpos);
  mju_copy3(At(d->xaxis, 3, jnt), At(m->jnt_axis, 3, jnt));

  mjtNum* xipos = At(d->xipos, 3, body);
  mjtNum* ximat = At(d->ximat, 9, body);
  LocalToGlobal(d, body, At(m->body_ipos, 3, body), At(m->body_iquat, 4, body),
                m->body_sameframe[body], xipos, ximat);
  mju_copy3(At(d->subtree_com, 3, body), xipos);

  for (int g = geom_start; g < geom_start + geom_num; ++g) {
    LocalToGlobal(d, body, At(m->geom_pos, 3, g), At(m->geom_quat, 4, g),
                  m->geom_sameframe[g], At(d->geom_xpos, 3, g),
                  At(d->geom_xmat, 9, g));
  }

  mjtNum* cdof = At(d->cdof, 6, dof_adr);
  mju_zero(cdof, 18);
  cdof[3] = 1.0;
  cdof[10] = 1.0;
  cdof[17] = 1.0;
  mjtNum offset[3];
  mju_sub3(offset, xipos, xpos);
  for (std::ptrdiff_t k = 0; k < 3; ++k) {
    mjtNum axis[3] = {xmat[k], xmat[3 + k], xmat[6 + k]};
    mjtNum* row = cdof + 18 + 6 * k;
    mju_copy3(row, axis);
    mju_cross(row + 3, axis, offset);
  }

  const mjtNum* v_lin = d->qvel + dof_adr;
  const mjtNum* w_body = d->qvel + dof_adr + 3;
  mjtNum* cvel = At(d->cvel, 6, body);
  mju_mulMatVec3(cvel, xmat, w_body);
  mjtNum w_cross_off[3];
  mju_cross(w_cross_off, cvel, offset);
  mju_add3(cvel + 3, v_lin, w_cross_off);
}

}  // namespace

static_assert(mjNWARNING == 7,
              "MujocoPlant::warnings_ holds one count per mjtWarning");

bool MujocoPlant::IsBodyCarried(int body_id) const noexcept {
  if (body_id <= 0) return false;
  for (const WorldRules* rule : rules_) {
    if (rule->IsBodyCarriedByRobot(body_id)) return true;
  }
  return false;
}

void MujocoPlant::ApplyMotorControls(
    std::span<const hardware::sim::PlantDrive> drives,
    bool pos_kinematics_fresh) {
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  if (has_tendon_actuator_) {
    if (!pos_kinematics_fresh) {
      mj_kinematics(m, d);
      mj_comPos(m, d);
    }
    mj_tendon(m, d);
    mj_transmission(m, d);
  }
  bemf_qfrc_deltas_.clear();
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantDrive& drive = drives[entry.motor];
    const Actuator& actuator = *entry.actuator;
    double velocity = 0.0;
    if (actuator.is_joint) {
      velocity = actuator.joint_gear * d->qvel[actuator.joint_dof];
    } else {
      const int out = actuator.output;
      const int start = d->moment_rowadr[out];
      for (int k = 0; k < d->moment_rownnz[out]; ++k) {
        velocity += d->actuator_moment[start + k] *
                    d->qvel[d->moment_colind[start + k]];
      }
    }
    const double g = entry.gear;
    const double kt_over_r =
        entry.torque_constant_nm_per_a / entry.resistance_ohm;
    const double bemf_damping =
        drive.back_emf ? g * g * kt_over_r * entry.back_emf_v_per_radps : 0.0;
    const double raw_force =
        g * kt_over_r * drive.volts - bemf_damping * velocity;
    const double low = g * drive.min_torque_nm;
    const double high = g * drive.max_torque_nm;
    const bool clamped = (raw_force <= low) || (raw_force >= high);
    const double applied_force = std::clamp(raw_force, low, high);

    // Main actuator carries the exact clamped net force (so d->actuator_force
    // reports the exact torque applied by the motor). When unclamped with
    // back-EMF enabled, the unnamed companion affine actuator injects the
    // implicit velocity derivative -bemf_damping into MuJoCo's qDeriv, while
    // +bemf_damping * velocity is temporarily added to d->qfrc_applied to
    // cancel the companion's static velocity term without touching mjModel.
    d->ctrl[actuator.ctrl] = applied_force;
    if (!clamped && bemf_damping > 0.0) {
      d->ctrl[actuator.bemf_ctrl] = bemf_damping;
      const double comp = bemf_damping * velocity;
      if (comp != 0.0) {
        if (actuator.is_joint) {
          const double delta = comp * actuator.joint_gear;
          d->qfrc_applied[actuator.joint_dof] += delta;
          bemf_qfrc_deltas_.emplace_back(actuator.joint_dof, delta);
        } else {
          const int out = actuator.output;
          const int start = d->moment_rowadr[out];
          for (int k = 0; k < d->moment_rownnz[out]; ++k) {
            const int dof = d->moment_colind[start + k];
            const double delta = comp * d->actuator_moment[start + k];
            d->qfrc_applied[dof] += delta;
            bemf_qfrc_deltas_.emplace_back(dof, delta);
          }
        }
      }
    } else {
      d->ctrl[actuator.bemf_ctrl] = 0.0;
    }
  }
}

void MujocoPlant::ClearMotorQfrcDeltas() {
  mjData* d = data_.get();
  for (const auto& [dof, delta] : bemf_qfrc_deltas_) {
    d->qfrc_applied[dof] -= delta;
  }
  bemf_qfrc_deltas_.clear();
}

bool MujocoPlant::SyncChangedLeafFreeBodies(bool& non_leaf_qpos_changed,
                                            bool& non_leaf_qvel_changed) {
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  non_leaf_qpos_changed = false;
  non_leaf_qvel_changed = false;
  const std::size_t qpos_bytes =
      m->nq > 0 ? static_cast<std::size_t>(m->nq) * sizeof(mjtNum) : 0;
  const std::size_t qvel_bytes =
      m->nv > 0 ? static_cast<std::size_t>(m->nv) * sizeof(mjtNum) : 0;
  const bool any_qpos = qpos_bytes > 0 && std::memcmp(qpos_snapshot_.data(),
                                                      d->qpos, qpos_bytes) != 0;
  const bool any_qvel = qvel_bytes > 0 && std::memcmp(qvel_snapshot_.data(),
                                                      d->qvel, qvel_bytes) != 0;
  if (!any_qpos && !any_qvel) return true;

  const bool sleep_enabled = (m->opt.enableflags & mjENBL_SLEEP) != 0;
  bool any_leaf_dirty = false;
  if (any_qpos) {
    for (int i = 0; i < m->nq; ++i) {
      if (d->qpos[i] == qpos_snapshot_[static_cast<std::size_t>(i)]) continue;
      const int leaf = qpos_to_leaf_[static_cast<std::size_t>(i)];
      if (leaf < 0) {
        non_leaf_qpos_changed = true;
      } else {
        const LeafFreeBody& fb =
            leaf_free_bodies_[static_cast<std::size_t>(leaf)];
        if (sleep_enabled && d->body_awake[fb.body] == mjS_ASLEEP) {
          non_leaf_qpos_changed = true;
        } else {
          leaf_dirty_[static_cast<std::size_t>(leaf)] = 1;
          any_leaf_dirty = true;
        }
      }
    }
  }
  if (any_qvel) {
    for (int i = 0; i < m->nv; ++i) {
      if (d->qvel[i] == qvel_snapshot_[static_cast<std::size_t>(i)]) continue;
      const int leaf = dof_to_leaf_[static_cast<std::size_t>(i)];
      if (leaf < 0) {
        non_leaf_qvel_changed = true;
      } else {
        const LeafFreeBody& fb =
            leaf_free_bodies_[static_cast<std::size_t>(leaf)];
        if (sleep_enabled && d->body_awake[fb.body] == mjS_ASLEEP) {
          non_leaf_qpos_changed = true;
          non_leaf_qvel_changed = true;
        } else {
          leaf_dirty_[static_cast<std::size_t>(leaf)] = 1;
          any_leaf_dirty = true;
        }
      }
    }
  }
  if (non_leaf_qpos_changed) {
    if (any_leaf_dirty) std::fill(leaf_dirty_.begin(), leaf_dirty_.end(), 0);
    return false;
  }
  if (any_leaf_dirty) {
    for (std::size_t i = 0; i < leaf_free_bodies_.size(); ++i) {
      if (leaf_dirty_[i] == 0) continue;
      leaf_dirty_[i] = 0;
      const LeafFreeBody& fb = leaf_free_bodies_[i];
      SyncLeafFreeBodyKinematics(m, d, fb.body, fb.jnt, fb.qpos, fb.dof,
                                 fb.geom_start, fb.geom_num);
    }
  }
  return true;
}

bool MujocoPlant::Step(int steps,
                       std::span<const hardware::sim::PlantDrive> drives) {
  if (failed_) return false;
  if (in_hook_) {
    Fail("reentrant Step from a world rule");
    return false;
  }
  mjModel* m = model_.get();
  mjData* d = data_.get();
  if (steps < 0 || drives.size() < rotors_.size()) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: Step(%d) with %zu drives for %zu motors",
                  steps, drives.size(), rotors_.size());
    failed_ = true;
    return false;
  }

  // Validate every bound motor's drive before writing into mjData.
  // -inf/+inf are the open torque limits; NaN, inverted bounds, min = +inf,
  // max = -inf, and any non-finite voltage are refused.
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantDrive& drive = drives[entry.motor];
    const bool bad_volts = !std::isfinite(drive.volts);
    const bool bad_bounds =
        std::isnan(drive.min_torque_nm) || std::isnan(drive.max_torque_nm) ||
        drive.min_torque_nm > drive.max_torque_nm ||
        drive.min_torque_nm == std::numeric_limits<double>::infinity() ||
        drive.max_torque_nm == -std::numeric_limits<double>::infinity();
    if (bad_volts || bad_bounds) {
      std::snprintf(
          failure_.data(), failure_.size(),
          "mujoco plant: invalid drive for actuator '%s' at plant time %.4f s "
          "(volts=%g, torque=[%g, %g])",
          entry.actuator->motor.c_str(), d->time, drive.volts,
          drive.min_torque_nm, drive.max_torque_nm);
      failed_ = true;
      return false;
    }
  }
  if (steps == 0) return true;

  internal::ScopedContactFilter filter_guard(contact_filter_.get(), d);

  static_assert(std::is_same_v<mjtNum, double>,
                "qpos_snapshot_/qvel_snapshot_ must match mjtNum layout");
  bool pos_kinematics_fresh = false;
  bool vel_kinematics_fresh = false;
  const std::size_t qpos_bytes =
      m->nq > 0 ? static_cast<std::size_t>(m->nq) * sizeof(mjtNum) : 0;
  const std::size_t qvel_bytes =
      m->nv > 0 ? static_cast<std::size_t>(m->nv) * sizeof(mjtNum) : 0;
  for (int step = 0; step < steps; ++step) {
    bool before_mutated_qpos = false;
    if (!rules_.empty()) {
      if (!step_kinematics_fresh_) {
        mj_kinematics(m, d);
        mj_comPos(m, d);
        mj_comVel(m, d);
        step_kinematics_fresh_ = true;
      }
      if (has_tendon_actuator_ && qpos_bytes > 0) {
        std::memcpy(qpos_snapshot_.data(), d->qpos, qpos_bytes);
      }
      try {
        ScopedHook guard(in_hook_);
        for (WorldRules* rules : rules_) {
          if (!rules->BeforeStep(*m, *d, steps_ + 1, match_input_)) {
            Fail(rules->failure());
            return false;
          }
          if (failed_) return false;
        }
      } catch (const std::exception& error) {
        Fail(error.what());
        return false;
      } catch (...) {
        Fail("a world rule threw something that is not a std::exception");
        return false;
      }
      if (has_tendon_actuator_ && qpos_bytes > 0) {
        before_mutated_qpos =
            std::memcmp(qpos_snapshot_.data(), d->qpos, qpos_bytes) != 0;
      }
      mj_checkPos(m, d);
      mj_checkVel(m, d);
      for (const int warning : kFatalWarnings) {
        if (d->warning[warning].number != warnings_[warning]) {
          Fail(warning, d->warning[warning].lastinfo);
          return false;
        }
      }
    }
    ApplyMotorControls(drives, step_kinematics_fresh_ && !before_mutated_qpos);
    // Added only around the engine step, so world rules see their own loads.
    ApplyPush();
    std::array<char, 512> engine_err{};
    const internal::AdaptiveStepResult step_result =
        internal::StepSubstepWithAdaptiveFallback(m, d, engine_err.data(),
                                                  engine_err.size());
    const bool used_cg_fallback = step_result.used_cg_fallback;
    const int active_iterations = step_result.active_iterations;
    RemovePush();
    ClearMotorQfrcDeltas();
    step_kinematics_fresh_ = false;
    if (!step_result.ok) {
      std::snprintf(failure_.data(), failure_.size(),
                    "mujoco plant: %s at plant time %.4f s", engine_err.data(),
                    d->time);
      failed_ = true;
      return false;
    }
    ++steps_;
    UpdateHealthMetrics(/*count_step_solver=*/true, active_iterations,
                        used_cg_fallback);
    for (const int warning : kFatalWarnings) {
      if (d->warning[warning].number != warnings_[warning]) {
        Fail(warning, d->warning[warning].lastinfo);
        return false;
      }
    }
    if (rules_.empty()) continue;
    // mj_step leaves the kinematics at the step's start; the rules read them
    // at its end (world_rules.h). Positions and velocities, no more: not
    // mj_forward, whose collision and constraint stages cost a step's worth.
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_comVel(m, d);
    const bool is_last_step = (step + 1 == steps);
    if (qpos_bytes > 0) {
      std::memcpy(qpos_snapshot_.data(), d->qpos, qpos_bytes);
    }
    if (qvel_bytes > 0) {
      std::memcpy(qvel_snapshot_.data(), d->qvel, qvel_bytes);
    }
    // A rule must not throw; one that does fails the plant like one that
    // returns false (no cost while none throws).
    try {
      ScopedHook guard(in_hook_);
      for (WorldRules* rules : rules_) {
        if (!rules->AfterStep(*m, *d, steps_, match_input_)) {
          Fail(rules->failure());
          return false;
        }
        if (failed_) return false;
      }
    } catch (const std::exception& error) {
      Fail(error.what());
      return false;
    } catch (...) {
      Fail("a world rule threw something that is not a std::exception");
      return false;
    }
    // A rule may write qpos/qvel; check them immediately so non-finite or
    // runaway values fail this step instead of leaking into rotor()/chassis().
    mj_checkPos(m, d);
    mj_checkVel(m, d);
    for (const int warning : kFatalWarnings) {
      if (d->warning[warning].number != warnings_[warning]) {
        Fail(warning, d->warning[warning].lastinfo);
        return false;
      }
    }
    // When rules only wrote leaf top-level free bodies (e.g. carried hopper
    // pieces or launched/parked game pieces), update ONLY those bodies'
    // kinematics in O(k) instead of re-running full-world mj_kinematics.
    bool non_leaf_qpos = false;
    bool non_leaf_qvel = false;
    const bool pos_ok = SyncChangedLeafFreeBodies(non_leaf_qpos, non_leaf_qvel);
    if (pos_ok && !non_leaf_qvel) {
      step_kinematics_fresh_ = true;
      if (is_last_step) {
        pos_kinematics_fresh = true;
        vel_kinematics_fresh = true;
      }
    } else if (pos_ok) {
      // Only non-leaf qvel changed (e.g. flywheel debit): positions stay fresh
      // and only mj_comVel is needed if another substep follows or on Refresh.
      step_kinematics_fresh_ = false;
      if (!is_last_step) {
        mj_comVel(m, d);
        step_kinematics_fresh_ = true;
      } else {
        pos_kinematics_fresh = true;
        vel_kinematics_fresh = false;
      }
    } else {
      step_kinematics_fresh_ = false;
      if (is_last_step) {
        pos_kinematics_fresh = false;
        vel_kinematics_fresh = false;
      }
    }
  }
  Refresh(pos_kinematics_fresh, vel_kinematics_fresh);
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantRotor& r = rotors_[entry.motor];
    if (!std::isfinite(r.position_rot) || !std::isfinite(r.velocity_rps)) {
      std::snprintf(failure_.data(), failure_.size(),
                    "mujoco plant: non-finite rotor state for actuator '%s' at "
                    "plant time %.4f s",
                    entry.actuator->motor.c_str(), d->time);
      failed_ = true;
      return false;
    }
  }
  if (root_free_ &&
      (!std::isfinite(chassis_.x_m) || !std::isfinite(chassis_.y_m) ||
       !std::isfinite(chassis_.z_m) || !std::isfinite(chassis_.roll_rad) ||
       !std::isfinite(chassis_.pitch_rad) || !std::isfinite(chassis_.yaw_rad) ||
       !std::isfinite(chassis_.vx_mps) || !std::isfinite(chassis_.vy_mps) ||
       !std::isfinite(chassis_.vz_mps) || !std::isfinite(chassis_.wx_radps) ||
       !std::isfinite(chassis_.wy_radps) || !std::isfinite(chassis_.wz_radps) ||
       !std::isfinite(chassis_.omega_radps))) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: non-finite chassis state at plant time %.4f s",
                  d->time);
    failed_ = true;
    return false;
  }
  for (std::size_t b = 0; b < bound_.size(); ++b) {
    const bool over = std::fabs(rotors_[bound_[b].motor].velocity_rps) >
                      hardware::Gateway::kMaxRotorRps;
    if (over && !overspeed_[b]) ++overspeed_excursions_;
    overspeed_[b] = over;
  }
  return true;
}

void MujocoPlant::UpdateHealthMetrics(bool count_step_solver,
                                      int active_iterations,
                                      bool cg_fallback) noexcept {
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  if (m == nullptr || d == nullptr) return;
  health_.peak_ncon = std::max(health_.peak_ncon, d->ncon);
  health_.peak_nefc = std::max(health_.peak_nefc, d->nefc);
  for (int c = 0; c < d->ncon; ++c) {
    const mjContact& con = d->contact[c];
    if (con.exclude != 0) continue;
    if (std::isfinite(con.dist) && con.dist < 0.0) {
      health_.max_penetration_m =
          std::max(health_.max_penetration_m, -con.dist);
    }
  }
  if (count_step_solver) {
    if (cg_fallback) {
      ++health_.cg_fallback_steps;
    }
    int step_niter = 0;
    for (int island = 0; island < mjNISLAND; ++island) {
      step_niter = std::max(step_niter, d->solver_niter[island]);
    }
    health_.max_solver_niter = std::max(health_.max_solver_niter, step_niter);
    const int iters =
        active_iterations >= 0 ? active_iterations : m->opt.iterations;
    const int cap = iters + m->opt.noslip_iterations;
    if (d->nefc > 0 && cap > 0 && step_niter >= cap) {
      ++health_.solver_saturation_steps;
    }
  }
  if ((m->opt.enableflags & mjENBL_ENERGY) != 0 &&
      std::isfinite(d->energy[0]) && std::isfinite(d->energy[1])) {
    health_.total_energy_j = d->energy[0] + d->energy[1];
    health_.energy_valid = true;
  } else {
    health_.energy_valid = false;
  }
  for (std::size_t w = 0; w < health_.warning_counts.size(); ++w) {
    health_.warning_counts[w] = d->warning[w].number;
  }
}

void MujocoPlant::Fail(int warning, int info) {
  const std::string text = internal::FormatWarningMessage(
      model_.get(), data_.get(), warning, info, /*include_time=*/true);
  std::snprintf(failure_.data(), failure_.size(), "%s", text.c_str());
  failed_ = true;
}

void MujocoPlant::Fail(std::string_view text) {
  const char* ptr = text.empty() ? "" : text.data();
  const int len = static_cast<int>(std::min(text.size(), failure_.size()));
  std::snprintf(failure_.data(), failure_.size(),
                "mujoco world rule at plant time %.4f s: %.*s", data_->time,
                len, ptr);
  failed_ = true;
}

void MujocoPlant::AddRules(WorldRules& rules) {
  if (failed_) {
    throw std::logic_error("MujocoPlant::AddRules on a failed plant: " +
                           std::string(failure()));
  }
  if (in_hook_) {
    throw std::logic_error(
        "MujocoPlant::AddRules called reentrantly from a world rule");
  }
  if (steps_ != 0) {
    throw std::logic_error(
        "MujocoPlant::AddRules after the first Step; rules attach before the "
        "world moves");
  }
  if (std::find(rules_.begin(), rules_.end(), &rules) != rules_.end()) {
    throw std::invalid_argument(
        "MujocoPlant::AddRules: this rule is already added; a rule runs once "
        "after each step");
  }
  mjModel* m = model_.get();
  mjData* d = data_.get();
  internal::ScopedContactFilter filter_guard(contact_filter_.get(), d);
  {
    ScopedHook guard(in_hook_);
    rules.Attach(*m, *d);
  }
  // What Attach placed is the world every reader and the next Attach see,
  // checked as mj_step checks it, so a bad placement is refused here, naming
  // the warning, not blamed on the first Step.
  std::array<char, 512> engine_err{};
  if (!internal::RunGuardedMjForward(m, d, engine_err.data(),
                                     engine_err.size())) {
    Fail(engine_err.data());
    throw std::invalid_argument(
        "a world rule's Attach caused a MuJoCo engine error: " +
        std::string(failure()));
  }
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_checkAcc(m, d);
  for (const int warning : kFatalWarnings) {
    if (d->warning[warning].number != warnings_[warning]) {
      Fail(warning, d->warning[warning].lastinfo);
      throw std::invalid_argument(
          "a world rule's Attach left the world unstable: " +
          std::string(failure()));
    }
  }
  Refresh();
  step_kinematics_fresh_ = true;
  rules_.push_back(&rules);
}

bool MujocoPlant::ResetTo(uint64_t seed,
                          const std::optional<ChassisPose>& pose) {
  if (in_hook_) {
    Fail("reentrant Reset from a world rule");
    return false;
  }
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  failed_ = false;
  failure_[0] = '\0';
  steps_ = 0;
  overspeed_excursions_ = 0;
  std::fill(overspeed_.begin(), overspeed_.end(), false);
  health_ = PlantHealthMetrics{};
  step_kinematics_fresh_ = false;
  match_input_ = MatchInput{};
  push_ = PlanarWrench{};
  bemf_qfrc_deltas_.clear();

  contact_filter_->Reset(*m);
  const WheelAngles wheel_angles = ReadWheelAngles();
  // Clear stack and thread-lock state in case a prior guarded step longjmp'd
  // mid-call; mj_resetData preserves d->threadpool (zero heap allocations)
  // while skipping pstack reset whenever d->threadpool is non-null.
  d->threadlock = 0;
  d->pstack = 0;
  mj_resetData(m, d);
  // Re-attach the thread pool if a prior guarded longjmp during mju_dispatch
  // tore it down to stop worker threads safely; normal Reset() leaves
  // d->threadpool intact with zero heap allocations.
  if (solver_worker_threads_ > 0 && d->threadpool == 0) {
    mju_threadpool(d, solver_worker_threads_);
  }
  if (pose.has_value()) {
    PlaceRoot(*pose);
    SetWheelAngles(wheel_angles);
  }

  internal::ScopedContactFilter filter_guard(contact_filter_.get(), d);
  std::array<char, 512> engine_err{};
  if (!internal::RunGuardedMjForward(m, d, engine_err.data(),
                                     engine_err.size())) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: Reset mj_forward failed: %s",
                  engine_err.data());
    failed_ = true;
    return false;
  }
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_checkAcc(m, d);
  constexpr std::array<int, 7> kResetFatalWarnings = {
      mjWARN_INERTIA, mjWARN_CONTACTFULL, mjWARN_CNSTRFULL, mjWARN_BADQPOS,
      mjWARN_BADQVEL, mjWARN_BADQACC,     mjWARN_BADCTRL,
  };
  for (const int warning : kResetFatalWarnings) {
    if (d->warning[warning].number > 0) {
      Fail(warning, d->warning[warning].lastinfo);
      return false;
    }
  }
  for (std::size_t w = 0; w < warnings_.size(); ++w) {
    warnings_[w] = d->warning[w].number;
  }
  UpdateHealthMetrics(/*count_step_solver=*/false);
  if (!rules_.empty()) {
    try {
      ScopedHook guard(in_hook_);
      for (WorldRules* rule : rules_) {
        rule->Reset(*m, *d, seed);
      }
    } catch (const std::exception& error) {
      Fail(error.what());
      return false;
    } catch (...) {
      Fail("a world rule's Reset threw something that is not a std::exception");
      return false;
    }
    if (!internal::RunGuardedMjForward(m, d, engine_err.data(),
                                       engine_err.size())) {
      std::snprintf(failure_.data(), failure_.size(),
                    "mujoco plant: Reset post-rule mj_forward failed: %s",
                    engine_err.data());
      failed_ = true;
      return false;
    }
    mj_checkPos(m, d);
    mj_checkVel(m, d);
    mj_checkAcc(m, d);
    for (const int warning : kFatalWarnings) {
      if (d->warning[warning].number != warnings_[warning]) {
        Fail(warning, d->warning[warning].lastinfo);
        return false;
      }
    }
  }
  raw_yaw_rad_ = Yaw(At(d->xquat, 4, root_body_));
  const double yaw_rad = pose.has_value() ? pose->yaw_rad : start_yaw_rad_;
  chassis_.yaw_rad = yaw_rad + std::remainder(raw_yaw_rad_ - yaw_rad, kTwoPi);
  Refresh();
  step_kinematics_fresh_ = true;
  for (std::size_t b = 0; b < bound_.size(); ++b) {
    overspeed_[b] = std::fabs(rotors_[bound_[b].motor].velocity_rps) >
                    hardware::Gateway::kMaxRotorRps;
  }
  return true;
}

void MujocoPlant::SetPush(const PlanarWrench& push) {
  if (!std::isfinite(push.fx_n) || !std::isfinite(push.fy_n) ||
      !std::isfinite(push.torque_nm)) {
    Fail("non-finite push");
    return;
  }
  push_ = push;
}

// Row layout of mjData::xfrc_applied: force xyz, then torque xyz, both in the
// world frame at the body's centre of mass.
constexpr int kLoadTorqueZ = 5;

void MujocoPlant::ApplyPush() {
  mjtNum* load = At(data_->xfrc_applied, 6, root_body_);
  load_before_push_ = {load[0], load[1], load[kLoadTorqueZ]};
  load[0] += push_.fx_n;
  load[1] += push_.fy_n;
  load[kLoadTorqueZ] += push_.torque_nm;
}

void MujocoPlant::RemovePush() {
  // Restored, not subtracted: subtracting would leave rounding error behind.
  mjtNum* load = At(data_->xfrc_applied, 6, root_body_);
  load[0] = load_before_push_[0];
  load[1] = load_before_push_[1];
  load[kLoadTorqueZ] = load_before_push_[2];
}

void MujocoPlant::SetMatchInput(const MatchInput& input) {
  if (failed_) {
    match_input_ = input;
    return;
  }
  if (in_hook_) {
    Fail("reentrant SetMatchInput from a world rule");
    return;
  }
  match_input_ = input;
  // Each rule observes the input now, so what it reports follows the input
  // on a tick whose plant time rounds to no step.
  try {
    ScopedHook guard(in_hook_);
    for (WorldRules* rules : rules_) {
      if (!rules->ObserveMatch(input)) {
        Fail(rules->failure());
        return;
      }
      if (failed_) return;
    }
  } catch (const std::exception& error) {
    Fail(error.what());
  } catch (...) {
    Fail("a world rule threw something that is not a std::exception");
  }
}

void MujocoPlant::Refresh(bool pos_kinematics_fresh,
                          bool vel_kinematics_fresh) {
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  // mj_step leaves the derived quantities at the start of its last step;
  // these recompute what the rotors and the chassis read from the new qpos
  // and qvel. Skip mj_kinematics/mj_comPos/mj_comVel when the final substep
  // already computed them for the exact current qpos and qvel.
  if (!pos_kinematics_fresh) {
    mj_kinematics(m, d);
    mj_comPos(m, d);
  }
  mj_tendon(m, d);
  mj_transmission(m, d);

  for (const Bound& entry : bound_) {
    const int out = entry.actuator->output;
    double velocity = 0.0;
    const int start = d->moment_rowadr[out];
    for (int k = 0; k < d->moment_rownnz[out]; ++k) {
      velocity +=
          d->actuator_moment[start + k] * d->qvel[d->moment_colind[start + k]];
    }
    hardware::sim::PlantRotor& rotor = rotors_[entry.motor];
    rotor.position_rot = entry.gear *
                         (d->actuator_length[out] - m->actuator_length0[out]) /
                         kTwoPi;
    rotor.velocity_rps = entry.gear * velocity / kTwoPi;
  }

  if ((root_free_ || !wheels_.empty()) && !vel_kinematics_fresh) {
    mj_comVel(m, d);
  }
  if (root_free_) {
    const int root = root_body_;
    std::array<mjtNum, 6> velocity{};
    mj_objectVelocity(m, d, mjOBJ_XBODY, root, velocity.data(), 0);
    const mjtNum* quat = At(d->xquat, 4, root);
    const double raw = Yaw(quat);
    chassis_.yaw_rad += std::remainder(raw - raw_yaw_rad_, kTwoPi);
    raw_yaw_rad_ = raw;
    chassis_.roll_rad = Roll(quat);
    chassis_.pitch_rad = Pitch(quat);
    const mjtNum* position = At(d->xpos, 3, root);
    chassis_.x_m = position[0];
    chassis_.y_m = position[1];
    chassis_.z_m = position[2];
    chassis_.vx_mps = velocity[3];
    chassis_.vy_mps = velocity[4];
    chassis_.vz_mps = velocity[5];
    chassis_.wx_radps = velocity[0];
    chassis_.wy_radps = velocity[1];
    chassis_.wz_radps = velocity[2];
    chassis_.omega_radps = velocity[2];
  }
  // Both position kinematics (mj_kinematics/mj_comPos) and velocity kinematics
  // (mj_comVel) are now current for d->qpos/d->qvel when vel_kinematics_fresh
  // held or this call refreshed mj_comVel. Recording that avoids repeating the
  // full-world kinematics pass at the start of the next Step().
  if (vel_kinematics_fresh || root_free_ || !wheels_.empty()) {
    step_kinematics_fresh_ = true;
  }
}

hardware::sim::PlantRotor MujocoPlant::rotor(std::size_t motor) const {
  return motor < rotors_.size() ? rotors_[motor] : hardware::sim::PlantRotor{};
}

std::optional<hardware::sim::PlantChassis> MujocoPlant::chassis() const {
  if (!root_free_) return std::nullopt;
  return chassis_;
}

bool MujocoPlant::input_closed(std::size_t input) const {
  if (input >= inputs_.size()) return false;
  const Input& entry = inputs_[input];
  const double value = data_->sensordata[entry.address];
  if (!std::isfinite(value)) return false;
  return entry.rangefinder ? value >= 0.0 && value < entry.cutoff : value > 0.0;
}

std::optional<double> MujocoPlant::input_distance_m(std::size_t input) const {
  if (input >= inputs_.size() || !inputs_[input].rangefinder) {
    return std::nullopt;
  }
  const Input& entry = inputs_[input];
  const double value = data_->sensordata[entry.address];
  // MuJoCo reads -1 for no surface and clips a farther one to the cutoff.
  if (!std::isfinite(value) || value < 0.0 || value >= entry.cutoff) {
    return std::nullopt;
  }
  return value;
}

std::string_view MujocoPlant::failure() const {
  return failed_ ? std::string_view(failure_.data()) : std::string_view();
}

namespace internal {

std::string FormatWarningMessage(const mjModel* m, const mjData* d, int warning,
                                 int info, bool include_time) {
  const char* element = nullptr;
  const char* kind = "";
  if (m != nullptr) {
    if (warning == mjWARN_BADQPOS) {
      // Its info is a qpos address, which a free joint (7 of them for 6 dofs)
      // sets apart from a dof.
      if (const int joint = JointOfQpos(m, info); joint >= 0) {
        element = mj_id2name(m, mjOBJ_JOINT, joint);
        kind = "joint";
      }
    } else if (warning == mjWARN_BADQVEL || warning == mjWARN_BADQACC ||
               warning == mjWARN_INERTIA) {
      if (info >= 0 && info < m->nv) {
        const int joint = m->dof_jntid[info];
        if (joint >= 0 && joint < m->njnt) {
          element = mj_id2name(m, mjOBJ_JOINT, joint);
          kind = "joint";
        }
      }
    } else if (warning == mjWARN_BADCTRL) {
      if (info >= 0 && info < m->nu) {
        for (int a = 0; a < m->nactuator; ++a) {
          const int start = m->actuator_ctrladr[a];
          const int count = m->actuator_ctrlnum[a];
          if (info >= start && info < start + count) {
            element = mj_id2name(m, mjOBJ_ACTUATOR, a);
            kind = "actuator";
            break;
          }
        }
      }
    }
  }
  const std::size_t text_info = info < 0 ? 0 : static_cast<std::size_t>(info);
  const char* detail = mju_warningText(warning, text_info);
  std::array<char, 768> buf{};
  if (include_time && d != nullptr) {
    if (element != nullptr) {
      std::snprintf(buf.data(), buf.size(),
                    "mujoco %s at plant time %.4f s (%s '%s'): %s",
                    WarningName(warning), d->time, kind, element, detail);
    } else {
      std::snprintf(buf.data(), buf.size(),
                    "mujoco %s at plant time %.4f s: %s", WarningName(warning),
                    d->time, detail);
    }
  } else {
    if (element != nullptr) {
      std::snprintf(buf.data(), buf.size(), "mujoco %s (%s '%s'): %s",
                    WarningName(warning), kind, element, detail);
    } else {
      std::snprintf(buf.data(), buf.size(), "mujoco %s: %s",
                    WarningName(warning), detail);
    }
  }
  return std::string(buf.data());
}

}  // namespace internal

}  // namespace talos::simulation::mujoco
