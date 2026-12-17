#pragma once

// WorldRules: what changes the MuJoCo world after a step besides physics (a
// robot's scripted shot, a game's referee), run by MujocoPlant::Step after
// every MuJoCo step (MujocoPlant::AddRules). A rule is a pure function of the
// model, the data, its own fixed-size state, the step count and the match
// input, so the plant's bit identity (REQ-DEV-37) covers what it does.

#include <cstdint>
#include <string_view>
#include <utility>

#define TALOS_WORLD_RULES_HAS_RESET 1
#define TALOS_WORLD_RULES_HAS_CONTACT_FILTER 1

// MuJoCo's model and data (mujoco.h typedefs them as mjModel and mjData).
struct mjModel_;
struct mjData_;

namespace talos::simulation::mujoco {

// Per-mjData contact filtering helpers (immutable mjModel): rules override
// geom contact bitmasks or ignore specific body pairs strictly per mjData
// without mutating mjModel. Zero heap allocations inside MujocoPlant.
// SetGeomContactOverride and AddBodyPairContactIgnore return false if the
// geom/body IDs are invalid or if the fixed-capacity override table is full.
struct EffectiveGeomContact {
  int contype{0};
  int conaffinity{0};
};

bool SetGeomContactOverride(const mjModel_& model, mjData_& data, int geom_id,
                            int contype, int conaffinity) noexcept;
void ClearGeomContactOverride(const mjModel_& model, mjData_& data,
                              int geom_id) noexcept;
bool AddBodyPairContactIgnore(mjData_& data, int body1, int body2) noexcept;
void RemoveBodyPairContactIgnore(mjData_& data, int body1, int body2) noexcept;
bool BodyHasAnyContactIgnore(const mjData_& data, int body_id) noexcept;
EffectiveGeomContact GetEffectiveGeomContact(const mjModel_& model,
                                             const mjData_& data,
                                             int geom_id) noexcept;
void ClearAllContactOverrides(const mjModel_& model, mjData_& data) noexcept;

// The match as the gateway's Driver Station and schedule show it this tick.
struct MatchInput {
  enum class Mode : uint8_t { kNone, kAutonomous, kTeleop, kTest };
  Mode mode{Mode::kNone};
  bool enabled{false};       // driver_station::GatewayEnabled of the flags
  bool red_alliance{false};  // fms.alliance
  bool scheduled{false};     // false until the schedules' time zero is reached
  uint64_t schedule_us{0};   // since that time zero
};

// Runs inside MujocoPlant::Step before and after every MuJoCo step that raised
// no fatal warning. mjModel is immutable at runtime: rules must not write to
// mjModel (use SetGeomContactOverride / AddBodyPairContactIgnore for dynamic
// contact filtering). BeforeStep may write data.xfrc_applied, qfrc_applied,
// qpos/qvel of free joints, and per-data contact overrides; AfterStep may write
// qpos/qvel of free joints, qvel of joints it names, and per-data contact
// overrides; nothing else, except queries that restore data fields bit for bit
// before returning. Reads the step's kinematics. No clock, no allocation after
// Attach, no thread.
//
// What is fresh when BeforeStep and AfterStep run: qpos, qvel and time, and
// the plant has brought the position and velocity kinematics up to them
// (mj_kinematics, mj_comPos, mj_comVel): body, geom and site poses (xpos,
// xquat, xmat, geom_xpos, site_xpos, site_xmat), subtree_com, cdof and cvel,
// so mj_objectVelocity of a body or site is current. Everything else
// (contacts, sensors, forces, the mass matrix, tendon lengths) is as of the
// step's start. Every rule of a step sees the same kinematics: what a rule
// writes to qpos or qvel is not reflected in them (read the written qpos or
// qvel itself), and the plant recomputes what it reports after the step's last
// rule, as the next step does before it uses anything.
class WorldRules {
 public:
  virtual ~WorldRules() = default;
  // Once, after compile and before the first step; may place bodies.
  // Throws std::invalid_argument naming a missing site, numeric or body.
  // The data is mj_forward's at the plant's current qpos and qvel.
  virtual void Attach(const mjModel_& model, mjData_& data) = 0;
  // Each time the plant is given a match input (MujocoPlant::SetMatchInput),
  // before the steps that use it and whether or not any follow: what a rule
  // reports that depends on the input alone (a match clock, its period)
  // follows it here, so it is current on a tick whose plant time rounds to
  // no step. It touches no model or data, and the steps then see the same
  // input in BeforeStep/AfterStep. No clock, no allocation. False, or a throw:
  // the plant fails with failure().
  virtual bool ObserveMatch(const MatchInput& /*input*/) { return true; }
  // Runs before each MuJoCo step (`step` counts plant steps from 1, matching
  // AfterStep). No clock, no allocation. False, or a throw: the plant fails
  // with failure().
  virtual bool BeforeStep(mjModel_& /*model*/, mjData_& /*data*/,
                          uint64_t /*step*/, const MatchInput& /*input*/) {
    return true;
  }
  // `step` counts plant steps from 1. False: the plant fails with failure().
  virtual bool AfterStep(mjModel_& model, mjData_& data, uint64_t step,
                         const MatchInput& input) = 0;
  // Resets rule state in place after MujocoPlant::Reset runs mj_resetData and
  // mj_forward (zero XML re-parse, zero mj_compile, zero allocation). When
  // `seed != 0`, stochastic rules re-seed from `seed`; when `seed == 0`, they
  // restore their initial seed.
  virtual void Reset(const mjModel_& /*model*/, mjData_& /*data*/,
                     uint64_t /*seed*/ = 0) {}
  // Returns true while this rule holds `body_id` inside or attached to the
  // robot (e.g. hopper slot or held grasp piece), so camera detections and ego
  // ray occlusion ignore carried pieces.
  virtual bool IsBodyCarriedByRobot(int /*body_id*/) const noexcept {
    return false;
  }
  virtual std::string_view failure() const = 0;
};

}  // namespace talos::simulation::mujoco
