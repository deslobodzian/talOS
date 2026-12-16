#pragma once

// MujocoPlant: a hardware::sim::ExternalPlant whose world is a MuJoCo model,
// the robot MJCF attached to a field MJCF (or to a flat carpet), stepped at
// the option table's 5 ms (REQ-DEV-37). PhysicsSimBackend stays the only
// controller and electrical model: each Step writes, per bound motor, the
// winding's torque law into its actuator, and MuJoCo applies it at every one
// of its steps at that step's rotor speed.
//
// Its Bazel visibility keeps it inside this package tree, so MuJoCo stays
// behind it; tools/check_layers.py --source-only refuses the @mujoco label
// outside the tree.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

// MuJoCo's model and data (mujoco.h typedefs them as mjModel and mjData).
struct mjModel_;
struct mjData_;

namespace talos::simulation::mujoco {

namespace internal {
struct ContactFilterState;
}  // namespace internal

// MuJoCo's log handling is process-wide (3.17.0 engine_util_errmem.c): by
// default it appends every warning to MUJOCO_LOG.TXT in the working directory
// and an engine error (an arena overflow inside mj_step, say) exits the
// process without saying which program. A program that steps a MujocoPlant
// calls this once, before MakePlant: MuJoCo's log goes to stderr only; an
// engine error prints a line naming the MuJoCo plant and MuJoCo's message and
// exits 1; and the warning every MakePlant raises by design ("Attaching a spec
// with an empty prefix") is dropped, while every other warning still prints.
void InstallMujocoProcessHandlers();

enum class SolverType : uint8_t { kPgs, kCg, kNewton };
enum class FrictionCone : uint8_t { kPyramidal, kElliptic };

struct PlantModel {
  std::string field_xml;  // field MJCF path; empty: flat carpet built in code
  std::string robot_xml;  // robot MJCF path
  double start_x_m{}, start_y_m{}, start_yaw_rad{};  // z from the model
  // MuJoCo's sleeping (mjENBL_SLEEP, MuJoCo's default tolerance): a tree
  // whose every velocity stays under it for 10 steps sleeps, and is not
  // integrated or collided with other sleepers until a contact with an awake
  // tree, an applied force or a written qpos or qvel wakes it. Never a
  // robot tree: MakePlant sets each to mjSLEEP_NEVER.
  bool sleeping{false};
  // Deterministic pre-compile physical perturbation overrides applied to the
  // robot mjSpec before mj_compile (REQ-DEV-53). Default is identity.
  hardware::sim::PlantPerturbations perturbations{};
  // Configurable solver arena and integrator options (defaults match
  // REQ-DEV-37: 64 MiB arena, 5 ms timestep, CG solver, 20 iterations,
  // elliptic cone).
  std::size_t arena_bytes{std::size_t{64} << 20};
  double timestep_s{0.005};
  SolverType solver{SolverType::kCg};
  int iterations{20};
  FrictionCone cone{FrictionCone::kElliptic};
};

// Maximum swerve wheel modules reported per robot (matches sim.WheelContacts).
inline constexpr std::size_t kMaxWheelModules = 8;

// Per-wheel contact kinematics and load snapshot from MuJoCo contacts
// (REQ-DEV-53).
struct WheelContactSample {
  float steer_rad{0.0F};
  float wheel_speed_rps{0.0F};
  float normal_force_n{0.0F};
  float slip_mps{0.0F};
};

// Static primitive geom extracted from the compiled field model for
// sim_scene.json export (REQ-DEV-56).
struct SceneGeom {
  enum class Kind { kBox, kCylinder, kSphere, kCapsule };
  std::string name;
  Kind kind{Kind::kBox};
  std::array<double, 3> pos_m{};
  std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> size_m{};
  std::array<double, 4> rgba{0.5, 0.5, 0.5, 1.0};
};

struct SceneModule {
  std::string name;
  std::array<double, 3> pos_m{};
};

struct SceneRobot {
  std::array<double, 3> frame_m{};
  std::array<double, 3> bumper_m{};
  double bumper_z_m{0.0};
  double wheel_radius_m{0.0508};
  double wheel_width_m{0.038};
  std::vector<SceneModule> modules;
};

struct StaticScene {
  double field_length_m{16.0};
  double field_width_m{8.0};
  bool has_field_dimensions{false};
  std::vector<SceneGeom> field_geoms;
  std::optional<SceneRobot> robot;
};

class MujocoPlant final : public hardware::sim::ExternalPlant {
 public:
  struct ModelDeleter {
    void operator()(mjModel_* model) const;
  };
  struct DataDeleter {
    void operator()(mjData_* data) const;
  };

  ~MujocoPlant() override;
  MujocoPlant(const MujocoPlant&) = delete;
  MujocoPlant& operator=(const MujocoPlant&) = delete;
  MujocoPlant(MujocoPlant&&) = delete;
  MujocoPlant& operator=(MujocoPlant&&) = delete;

  uint32_t step_us() const override { return step_us_; }
  bool Bind(std::span<const hardware::sim::PlantMotor> motors,
            std::span<const hardware::sim::PlantInput> inputs,
            std::span<bool> owned, hardware::ConfigError& error) override;
  bool Step(int steps,
            std::span<const hardware::sim::PlantDrive> drives) override;
  hardware::sim::PlantRotor rotor(std::size_t motor) const override;
  std::optional<hardware::sim::PlantChassis> chassis() const override;
  // Reads the world as of the start of the last MuJoCo step (MuJoCo computes
  // sensors before it integrates), one step behind rotor() and chassis().
  bool input_closed(std::size_t input) const override;
  std::string_view failure() const override;

  // A bound motor of the last successful Bind, with its inertias at the
  // model's reference pose: J_act = 1/(moment·M⁻¹·moment) in the actuator's
  // coordinate (mechanism radians), armature included, and J_rotor =
  // J_act/G². J_act is the free-flight value there, with no contacts, so a
  // free chassis's own mobility lowers it for a mechanism mounted on it. Both
  // are NaN, and `light` false, when the actuator has no moment at the
  // reference pose. `light` when J_rotor < h·b_em/2: its transients are wrong
  // until the actuator's `armature` carries G²·J_rotor of the real rotor.
  struct Binding {
    std::size_t motor{};
    double inertia_kg_m2{};
    double rotor_inertia_kg_m2{};
    bool light{false};
  };
  std::span<const Binding> bindings() const { return bindings_; }
  // The same as text, one line per motor (its actuator, joint or tendon, G,
  // J_act and J_rotor) and a warning line for each light one. For the gateway
  // to print.
  const std::string& binding_table() const { return binding_table_; }
  // How many times a bound rotor's speed rose above Gateway::kMaxRotorRps
  // (one per excursion, not per Step): logged by the caller, not fatal (Q9).
  uint64_t overspeed_excursions() const { return overspeed_excursions_; }
  // The compiled world and its state, for a truth publisher; mjModel is
  // strictly immutable after compile and mjData changes only in Bind,
  // AddRules, Step, and Reset.
  const mjModel_* model() const { return model_.get(); }
  const mjData_* data() const { return data_.get(); }
  // Fast in-place reset (mj_resetData + rule Reset): zero XML re-parse, zero
  // mj_compile, clears failed_, and resets all attached rules and contact
  // overrides. When `seed != 0`, stochastic rules re-seed from `seed`.
  bool Reset(uint64_t seed = 0);
  // True iff any attached WorldRules reports `body_id` as carried by the robot.
  bool IsBodyCarried(int body_id) const noexcept;
  // The robot model's root body in model(): every robot body is in its
  // subtree (body_rootid), and no other body is.
  int robot_root_body() const { return root_body_; }
  // Swerve wheel modules discovered on the robot in deterministic body order
  // (up to kMaxWheelModules; 0 for non-swerve models).
  std::size_t wheel_count() const { return wheels_.size(); }
  // Fills `out` with per-wheel steer angle, wheel spin speed, contact normal
  // force, and contact-plane tangential slip (0 when airborne) in module
  // order. Zero allocation. Returns the number of entries written.
  std::size_t QueryWheelContacts(std::span<WheelContactSample> out) const;
  // Deterministic CPU ray occlusion query (REQ-DEV-54): casts a ray from
  // `origin` to `target` against geom groups {0, 1, 2} (excluding carpet_robot
  // group 3 and visual sites group 4) with `flg_static = 1`. When
  // `ignore_body_id > 0` (e.g. `robot_root_body()`), geoms on that body and
  // its kinematic descendants are ignored so robot mechanisms do not
  // self-occlude cameras. Returns false on invalid input or when any
  // non-ignored geom is struck strictly nearer than
  // `dist(origin, target) - backing_clearance_m`.
  bool IsRayClear(const double origin[3], const double target[3],
                  double backing_clearance_m = 0.02,
                  int ignore_body_id = -1) const;
  // Target-body-aware ray occlusion query: behaves like IsRayClear while
  // ignoring both `ego_ignore_body_id` (> 0) and `target_ignore_body_id` (> 0)
  // subtrees. Static `worldbody` (0) is never ignored.
  bool IsRayClearIgnoringBody(const double origin[3], const double target[3],
                              int ego_ignore_body_id, int target_ignore_body_id,
                              double backing_clearance_m = 0.02) const;
  // Extracts static field obstacles (`contype & 1`, non-robot, non-plane
  // primitive geoms) and robot frame/bumper/wheel/module anchors from the
  // compiled model for sim_scene.json export (REQ-DEV-56).
  StaticScene ExtractStaticScene() const;

  // World rules (world_rules.h). Before the first Step; not owned; run in the
  // order added. Calls Attach, then mj_forward and mj_step's position,
  // velocity and acceleration checks, so the next rule's Attach and every
  // reader see what it placed; a fatal warning there fails the plant and
  // throws std::invalid_argument naming it. Throws std::invalid_argument for
  // a rule already added, and std::logic_error after the first Step or on a
  // failed plant. While rules are attached, each MuJoCo step that passes the
  // fatal-warning check is followed by mj_kinematics, mj_comPos and
  // mj_comVel, then every rule's AfterStep. AfterStep must not throw: a rule
  // that returns false, or throws anyway, fails the plant for good with its
  // failure() text (or the exception's), and no rule runs again. Such a rule
  // may have written part of what it meant to (some bodies placed, others
  // not); the failure is permanent, so nothing reads that world as valid.
  void AddRules(WorldRules& rules);
  // The match input every rule sees in every Step until the next call. Each
  // rule first observes it here (WorldRules::ObserveMatch), in the order
  // added, whether or not a step follows; a rule that returns false or
  // throws fails the plant for good, as in AfterStep. On a failed plant it
  // only holds the input.
  void SetMatchInput(const MatchInput& input);

 private:
  friend std::unique_ptr<MujocoPlant> MakePlant(
      const PlantModel& model,
      std::span<const hardware::sim::PlantMotor> motors);

  // One model actuator, all of which name a motor (MakePlant refuses one
  // that does not).
  struct Actuator {
    std::string motor;  // its name, the actuator's
    int id{-1};
    int ctrl{-1};       // d->ctrl index (net clamped torque)
    int output{-1};     // actuator_length / moment row
    int bemf_id{-1};    // unnamed companion affine back-EMF actuator
    int bemf_ctrl{-1};  // d->ctrl index (implicit back-EMF damping)
    bool is_joint{false};
    int joint_dof{-1};
    double joint_gear{1.0};
    std::string target;  // joint or tendon name, for the binding table
    // From MakePlant's motors: compiled into the actuator's damping, G²·b_m.
    double gear{1.0};
    double no_load_damping_nm_per_radps{};
    double inertia_kg_m2{};  // J_act, from MakePlant
  };
  // A motor of the last Bind that an actuator binds.
  struct Bound {
    std::size_t motor{};
    const Actuator* actuator{};  // in actuators_, fixed after MakePlant
    double gear{1.0};
    double torque_constant_nm_per_a{};
    double back_emf_v_per_radps{};
    double resistance_ohm{};
  };
  struct Input {
    int address{-1};  // d->sensordata index
    bool rangefinder{false};
    double cutoff{};
  };
  // One swerve module discovered at MakePlant in deterministic body order.
  struct SwerveWheel {
    std::string name;
    int steer_body{-1};
    int steer_qpos_adr{-1};
    int wheel_body{-1};
    int drive_dof_adr{-1};
    int wheel_geom{-1};
    double radius_m{0.0};
    std::array<double, 3> mount_pos_m{};  // wheel center in root_body_ frame
  };

  // Compact precomputed ray-occlusion entries for IsRayClearIgnoringBody
  // (groups 0..2, visible geoms only; built once at MakePlant).
  struct RayStaticGeom {
    int geom{-1};
    int body{0};
    int type{0};
    bool has_finite_aabb{false};
    std::array<double, 3> aabb_min{};
    std::array<double, 3> aabb_max{};
  };
  struct RayDynamicSphere {
    int geom{-1};
    int body{0};
    int root_id{0};
    double radius{0.0};
    double radius_sq{0.0};
  };
  struct RayDynamicGeom {
    int geom{-1};
    int body{0};
    int root_id{0};
    int type{0};
    double rbound{0.0};
  };

  struct LeafFreeBody {
    int body{-1};
    int jnt{-1};
    int qpos{-1};
    int dof{-1};
    int geom_start{0};
    int geom_num{0};
  };

  MujocoPlant();
  void BuildRayIndex();
  void BuildLeafFreeBodyIndex();
  bool SyncChangedLeafFreeBodies(bool& non_leaf_qpos_changed,
                                 bool& non_leaf_qvel_changed);
  void ApplyMotorControls(std::span<const hardware::sim::PlantDrive> drives,
                          bool pos_kinematics_fresh);
  void ClearMotorQfrcDeltas();
  // Brings positions, tendons, transmissions and (for a free root or swerve
  // wheels) body velocities up to the current qpos and qvel, then the rotors
  // and chassis. Callers that already ran mj_kinematics/mj_comPos/mj_comVel
  // for the exact current qpos/qvel pass the corresponding freshness flags to
  // avoid redundant recomputation.
  void Refresh(bool pos_kinematics_fresh = false,
               bool vel_kinematics_fresh = false);
  void Fail(int warning, int info);
  // Fails the plant for good with `text`, at the current plant time.
  void Fail(std::string_view text);

  std::unique_ptr<mjModel_, ModelDeleter> model_;
  std::unique_ptr<mjData_, DataDeleter> data_;
  std::unique_ptr<internal::ContactFilterState> contact_filter_;
  uint32_t step_us_{};
  double start_yaw_rad_{0.0};
  bool has_tendon_actuator_{false};
  std::vector<Actuator> actuators_;
  std::vector<Bound> bound_;
  std::vector<std::pair<int, double>> bemf_qfrc_deltas_;
  std::vector<hardware::sim::PlantRotor> rotors_;  // by motor of the last Bind
  std::vector<bool> overspeed_;                    // by entry of bound_
  std::vector<Input> inputs_;
  std::vector<SwerveWheel> wheels_;
  std::vector<RayStaticGeom> ray_static_geoms_;
  std::vector<RayDynamicSphere> ray_dynamic_spheres_;
  std::vector<RayDynamicGeom> ray_dynamic_other_;
  bool ray_use_fallback_{false};
  std::vector<LeafFreeBody> leaf_free_bodies_;
  std::vector<int> qpos_to_leaf_;
  std::vector<int> dof_to_leaf_;
  std::vector<uint8_t> leaf_dirty_;
  std::vector<Binding> bindings_;
  std::string binding_table_;
  uint64_t overspeed_excursions_{};
  int root_body_{-1};
  bool root_free_{false};
  hardware::sim::PlantChassis chassis_{};
  double raw_yaw_rad_{};
  std::array<int, 7> warnings_{};  // d->warning[].number per mjtWarning
  std::vector<WorldRules*> rules_;
  // Pre-allocated qpos/qvel snapshots taken around WorldRules::AfterStep so
  // BeforeStep and Refresh() skip redundant mj_kinematics / mj_comPos /
  // mj_comVel when rules did not mutate state.
  std::vector<double> qpos_snapshot_;
  std::vector<double> qvel_snapshot_;
  bool step_kinematics_fresh_{false};
  MatchInput match_input_{};
  uint64_t steps_{};  // MuJoCo steps taken, the rules' step count
  bool in_hook_{false};
  bool failed_{false};
  std::array<char, 768> failure_{};
};

// Assembles (H), compiles and makes the data. A robot model is
// self-contained: it compiles on its own and names no field element, so one
// model runs on every field and on the flat carpet. The robot's whole
// <option> and <size> are dropped when it is attached (the field's win:
// MuJoCo warns for each field the robot authored, and drops its flags
// silently); the option table then replaces the field's solver settings
// (sleeping included: off unless `model.sleeping`), and the field's other
// options (gravity, say) stay. `motors` are the local
// config's, for the compile-time damping G²·b_m; Bind later refuses a pushed
// config that changes a bound motor's gear or motor type. Throws
// std::invalid_argument naming the file, element or rule.
std::unique_ptr<MujocoPlant> MakePlant(
    const PlantModel& model, std::span<const hardware::sim::PlantMotor> motors);

}  // namespace talos::simulation::mujoco
