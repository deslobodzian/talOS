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

}  // namespace

static_assert(mjNWARNING == 7,
              "MujocoPlant::warnings_ holds one count per mjtWarning");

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

  // Validate every bound motor's drive before writing into mjModel/mjData.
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

  // A: the torque law of PlantDrive, in mechanism units (actuator length is
  // mechanism radians, so rotor speed is G times its velocity):
  //   force = G·k_t/R·volts − G²·k_t·k_e/R·v, clamped to G·[min, max],
  // with the passive G²·b_m·v compiled into the actuator's damping.
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantDrive& drive = drives[entry.motor];
    const Actuator& actuator = *entry.actuator;
    const double g = entry.gear;
    const double kt_over_r =
        entry.torque_constant_nm_per_a / entry.resistance_ohm;
    d->ctrl[actuator.ctrl] = drive.volts;
    mjtNum* gain = At(m->actuator_gainprm, mjNGAIN, actuator.id);
    mjtNum* bias = At(m->actuator_biasprm, mjNBIAS, actuator.id);
    gain[0] = g * kt_over_r;
    bias[0] = 0.0;
    bias[1] = 0.0;
    bias[2] =
        drive.back_emf ? -g * g * kt_over_r * entry.back_emf_v_per_radps : 0.0;
    mjtNum* range = At(m->actuator_forcerange, 2, actuator.id);
    range[0] = g * drive.min_torque_nm;
    range[1] = g * drive.max_torque_nm;
  }

  static_assert(std::is_same_v<mjtNum, double>,
                "qpos_snapshot_/qvel_snapshot_ must match mjtNum layout");
  bool pos_kinematics_fresh = false;
  bool vel_kinematics_fresh = false;
  const std::size_t qpos_bytes =
      m->nq > 0 ? static_cast<std::size_t>(m->nq) * sizeof(mjtNum) : 0;
  const std::size_t qvel_bytes =
      m->nv > 0 ? static_cast<std::size_t>(m->nv) * sizeof(mjtNum) : 0;
  for (int step = 0; step < steps; ++step) {
    if (!rules_.empty()) {
      if (!step_kinematics_fresh_) {
        mj_kinematics(m, d);
        mj_comPos(m, d);
        mj_comVel(m, d);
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
      mj_checkPos(m, d);
      mj_checkVel(m, d);
      for (const int warning : kFatalWarnings) {
        if (d->warning[warning].number != warnings_[warning]) {
          Fail(warning, d->warning[warning].lastinfo);
          return false;
        }
      }
    }
    mj_step(m, d);
    step_kinematics_fresh_ = false;
    ++steps_;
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
    const bool qpos_changed =
        qpos_bytes > 0 &&
        std::memcmp(qpos_snapshot_.data(), d->qpos, qpos_bytes) != 0;
    const bool qvel_changed =
        qvel_bytes > 0 &&
        std::memcmp(qvel_snapshot_.data(), d->qvel, qvel_bytes) != 0;
    step_kinematics_fresh_ = !qpos_changed && !qvel_changed;
    if (is_last_step) {
      pos_kinematics_fresh = !qpos_changed;
      vel_kinematics_fresh = step_kinematics_fresh_;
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

void MujocoPlant::Fail(int warning, int info) {
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  const char* element = nullptr;
  const char* kind = "";
  if (warning == mjWARN_BADQPOS) {
    // Its info is a qpos address, which a free joint (7 of them for 6 dofs)
    // sets apart from a dof.
    if (const int joint = JointOfQpos(m, info); joint >= 0) {
      element = mj_id2name(m, mjOBJ_JOINT, joint);
      kind = "joint";
    }
  } else if (warning == mjWARN_BADQVEL || warning == mjWARN_BADQACC) {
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
  const std::size_t text_info = info < 0 ? 0 : static_cast<std::size_t>(info);
  if (element != nullptr) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco %s at plant time %.4f s (%s '%s'): %s",
                  WarningName(warning), d->time, kind, element,
                  mju_warningText(warning, text_info));
  } else {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco %s at plant time %.4f s: %s", WarningName(warning),
                  d->time, mju_warningText(warning, text_info));
  }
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
  {
    ScopedHook guard(in_hook_);
    rules.Attach(*m, *d);
  }
  // What Attach placed is the world every reader and the next Attach see,
  // checked as mj_step checks it, so a bad placement is refused here, naming
  // the warning, not blamed on the first Step.
  mj_forward(m, d);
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

std::string_view MujocoPlant::failure() const {
  return failed_ ? std::string_view(failure_.data()) : std::string_view();
}

}  // namespace talos::simulation::mujoco
