#pragma once

// MujocoPlant: a hardware::sim::ExternalPlant stepping a robot+field MuJoCo
// world (default 2.5 ms, REQ-DEV-37). PhysicsSimBackend remains the electrical
// and controller model; each Step writes winding torque laws to actuators.
// Bazel visibility confines @mujoco to this package tree.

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
#include "talOS/simulation/mujoco/static_scene.h"
#include "talOS/simulation/mujoco/world_rules.h"
#include "talOS/simulation/schedules.h"

// MuJoCo's model and data (mujoco.h typedefs them as mjModel and mjData).
struct mjModel_;
struct mjData_;

namespace talos::simulation::mujoco {

namespace internal {
struct ContactFilterState;
}  // namespace internal

// Installs process-wide MuJoCo handlers (stderr-only warnings, exits 1 on
// engine error, suppresses empty-prefix attach warning). Call before MakePlant.
void InstallMujocoProcessHandlers();

enum class SolverType : uint8_t { kPgs, kCg, kNewton };
enum class FrictionCone : uint8_t { kPyramidal, kElliptic };

inline constexpr std::size_t kDefaultArenaBytes = std::size_t{64} << 20;
inline constexpr double kDefaultTimestepS = 0.0025;
inline constexpr int kDefaultSolverIterations = 50;
inline constexpr double kDefaultImpratio = 10.0;
inline constexpr int kDefaultNoslipIterations = 0;
inline constexpr std::size_t kMujocoWarningCount = 7;
// Adaptive CG fallback & deterministic thread pool bounds (REQ-DEV-37,
// REQ-RT-06).
inline constexpr int kAdaptiveCgMaxIslandTrees = 20;
inline constexpr int kAdaptiveCgMaxConstraints = 200;
// Newton's cost grows with an island's degrees of freedom. One hollow game
// piece standing on the carpet has hundreds of constraint rows but six of
// those, so the row limit applies only to islands of at least this many bodies'
// trees.
inline constexpr int kAdaptiveCgMinTreesForConstraints = 5;
inline constexpr int kAdaptiveCgIterations = 35;
inline constexpr int kMaxExplicitSolverThreads = 64;

struct PlantModel {
  std::string field_xml;  // field MJCF path; empty: flat carpet built in code
  std::string robot_xml;  // robot MJCF path
  double start_x_m{}, start_y_m{}, start_yaw_rad{};  // z from the model
  // MuJoCo sleeping (mjENBL_SLEEP): inactive trees sleep after 10 steps; robot
  // trees are pinned to mjSLEEP_NEVER.
  bool sleeping{false};
  // Pre-compile physical perturbations applied to robot mjSpec (REQ-DEV-53).
  hardware::sim::PlantPerturbations perturbations{};
  // Solver arena and integrator options (REQ-DEV-37, REQ-DEV-53): 64 MiB arena,
  // 2.5 ms step (2 substeps/5 ms tick), Newton, 50 iters, elliptic,
  // impratio=10.
  std::size_t arena_bytes{kDefaultArenaBytes};
  double timestep_s{kDefaultTimestepS};
  SolverType solver{SolverType::kNewton};
  int iterations{kDefaultSolverIterations};
  FrictionCone cone{FrictionCone::kElliptic};
  double impratio{kDefaultImpratio};
  int noslip_iterations{kDefaultNoslipIterations};
  // Total solver threads including the calling thread (0 or 1 = default
  // single-threaded; > 1 = explicit opt-in MuJoCo thread pool up to
  // kMaxExplicitSolverThreads). Real-time gateways stay single-threaded by
  // default because MuJoCo's ThreadPoolContext::Dispatch busy-spins
  // (_mm_pause) at per-step barriers and convoys under host CPU contention.
  int solver_threads{0};
  // Enables mjENBL_ENERGY to populate PlantHealthMetrics::total_energy_j.
  bool enable_energy_diagnostics{false};
};

// Cumulative physics-health and solver diagnostics tracked per MujocoPlant
// episode (reset by Reset()). Zero allocation in Step().
struct PlantHealthMetrics {
  int max_solver_niter{0};
  uint64_t solver_saturation_steps{0};
  uint64_t cg_fallback_steps{0};
  double max_penetration_m{0.0};
  int peak_ncon{0};
  int peak_nefc{0};
  double total_energy_j{0.0};
  bool energy_valid{false};
  std::array<int, kMujocoWarningCount> warning_counts{};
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
  bool TeleportChassis(double x_m, double y_m, double yaw_rad) override;
  // Reset() with the robot at (x_m, y_m, yaw_rad), so that a rule which places
  // pieces in the robot finds it there. The wheels keep their angles: a jump in
  // them would read as driven distance.
  bool RestartMatch(double x_m, double y_m, double yaw_rad) override;
  // Reads the world as of the start of the last MuJoCo step (MuJoCo computes
  // sensors before it integrates), one step behind rotor() and chassis().
  bool input_closed(std::size_t input) const override;
  std::optional<double> input_distance_m(std::size_t input) const override;
  std::string_view failure() const override;

  // Bound motor inertias at reference pose: J_act = 1/(moment·M⁻¹·moment)
  // (armature included), J_rotor = J_act/G². NaN if moment is zero; `light`
  // when J_rotor < h·b_em/2 (needs armature = G²·J_rotor).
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
  // Cumulative solver, contact, energy, and warning health metrics since
  // MakePlant or the most recent Reset().
  const PlantHealthMetrics& health_metrics() const { return health_; }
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
  // Per-wheel steer, spin, normal force, and slip (0 airborne), zero alloc.
  // Phase: contacts/forces come from the last mj_step; kinematics post-step.
  std::size_t QueryWheelContacts(std::span<WheelContactSample> out) const;
  // Deterministic CPU ray occlusion (REQ-DEV-54) against geom groups {0,1,2}
  // (excluding carpet_robot group 3 and visuals group 4). Ignores descendants
  // of `ignore_body_id` (> 0). False on invalid input or hit nearer than
  // `dist(origin, target) - backing_clearance_m`.
  bool IsRayClear(const double origin[3], const double target[3],
                  double backing_clearance_m = 0.02,
                  int ignore_body_id = -1) const;
  // Like IsRayClear, ignoring both ego and target subtrees (> 0; worldbody 0
  // is never ignored).
  bool IsRayClearIgnoringBody(const double origin[3], const double target[3],
                              int ego_ignore_body_id, int target_ignore_body_id,
                              double backing_clearance_m = 0.02) const;
  // The compiled world's floor, from its world-body site `field_centre`: a box
  // at the origin whose half sizes are half the field's length and width.
  // nullopt without that site. Throws std::invalid_argument when the site is
  // not such a box, as in a model drawn from a field corner, whose every pose
  // would be off by half a field.
  std::optional<FieldFloor> field_floor() const;

  // Static field obstacles (`contype & 1`) and robot anchors for sim_scene.json
  // (REQ-DEV-56).
  StaticScene ExtractStaticScene() const;

  // Attaches non-owned WorldRules before first Step (in order). Calls Attach
  // then mj_forward/checks; throws std::invalid_argument on duplicate or fatal
  // warning, std::logic_error after first Step or failure. After each Step,
  // refreshes kinematics/COM velocity and runs AfterStep; any false return or
  // exception permanently fails the plant.
  void AddRules(WorldRules& rules);
  // Updates MatchInput for rules and calls WorldRules::ObserveMatch immediately
  // (permanently fails the plant on false return or exception).
  void SetMatchInput(const MatchInput& input);
  // Load on the robot from now on (field frame, through its root body's centre
  // of mass), until the next call or Reset. A non-finite one fails the plant.
  void SetPush(const PlanarWrench& push);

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

  struct ChassisPose {
    double x_m{};
    double y_m{};
    double yaw_rad{};
  };
  bool HasFreeRootJoint() const;
  // Sets the free root joint to `pose` at its compiled resting height.
  void PlaceRoot(const ChassisPose& pose);
  struct WheelAngles {
    std::array<double, kMaxWheelModules> steer_rad{};
    std::array<double, kMaxWheelModules> drive_rad{};
  };
  WheelAngles ReadWheelAngles() const;
  void SetWheelAngles(const WheelAngles& angles);
  bool ResetTo(uint64_t seed, const std::optional<ChassisPose>& pose);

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
  void ApplyPush();
  void RemovePush();
  void ClearMotorQfrcDeltas();
  // Brings positions, tendons, transmissions and (for a free root or swerve
  // wheels) body velocities up to the current qpos and qvel, then the rotors
  // and chassis. Callers that already ran mj_kinematics/mj_comPos/mj_comVel
  // for the exact current qpos/qvel pass the corresponding freshness flags to
  // avoid redundant recomputation.
  void Refresh(bool pos_kinematics_fresh = false,
               bool vel_kinematics_fresh = false);
  void UpdateHealthMetrics(bool count_step_solver = false,
                           int active_iterations = -1,
                           bool cg_fallback = false) noexcept;
  void Fail(int warning, int info);
  // Fails the plant for good with `text`, at the current plant time.
  void Fail(std::string_view text);

  std::unique_ptr<mjModel_, ModelDeleter> model_;
  std::unique_ptr<mjData_, DataDeleter> data_;
  int solver_worker_threads_{0};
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
  std::array<int, kMujocoWarningCount> warnings_{};  // per mjtWarning
  PlantHealthMetrics health_{};
  std::vector<WorldRules*> rules_;
  // Pre-allocated qpos/qvel snapshots taken around WorldRules::AfterStep so
  // BeforeStep and Refresh() skip redundant mj_kinematics / mj_comPos /
  // mj_comVel when rules did not mutate state.
  std::vector<double> qpos_snapshot_;
  std::vector<double> qvel_snapshot_;
  bool step_kinematics_fresh_{false};
  MatchInput match_input_{};
  PlanarWrench push_{};
  std::array<double, 3> load_before_push_{};  // root body's fx, fy, torque z
  uint64_t steps_{};  // MuJoCo steps taken, the rules' step count
  bool in_hook_{false};
  bool failed_{false};
  std::array<char, 768> failure_{};
};

// Assembles robot+field mjSpecs, applies solver options and motor compile-time
// damping (G²·b_m), compiles mjModel, and validates startup state fail-closed.
// Throws std::invalid_argument naming the offending file, element, or rule.
std::unique_ptr<MujocoPlant> MakePlant(
    const PlantModel& model, std::span<const hardware::sim::PlantMotor> motors);

}  // namespace talos::simulation::mujoco
