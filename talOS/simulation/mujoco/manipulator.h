#pragma once

// Hybrid MuJoCo manipulation WorldRules (hopper + compliant 6-DoF grasp).
//
// Configured via `[[simulation.mujoco.manipulators]]` in robot TOML, with
// optional per-manipulator MJCF `<custom><text name="manipulator_aux:<name>"/>`
// directives (`piece_prefix=...`, `aux_roller=<joint>:<sign>:<min_radps>`,
// `aux_feed=<joint>:<sign>:<min_radps>`, `align_hold=0|1`,
// `preload_capture=0|1`).
//
// - `mode = "hopper"`: physics-gated capture from a moving box `<site>`,
//   lane-preserving CAD-aligned hopper `<site>` slots (real chassis weight +
//   inertial coupling + resistive roller/feeder motor loads, zero mjModel
//   mutations), optional t=0 preload claiming, forward feed handoff to
//   `release_site` (or upstream of `release_site` when `release_velocity_mps`
//   > 0 so pieces traverse beam breaks before launch), and gate-checked reverse
//   eject back into full MuJoCo rigid-body physics.
// - `mode = "grasp"`: physics-gated pick-and-place using a gravity- and
//   acceleration-feedforward compliant 6-DoF spring-damper wrench with
//   Newton's 3rd-law reaction on the end-effector body, finger-only per-mjData
//   contact filtering, breakaway on external contact load, and clean release.
//
// Zero heap allocations in BeforeStep, AfterStep, and Reset after Attach.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/simulation_config.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {

class ManipulatorRules final : public WorldRules {
 public:
  struct Spec {
    std::string name;
    config::SimulationManipulatorMode mode{
        config::SimulationManipulatorMode::kHopper};
    int robot_root{-1};
    int capture_site{-1};
    int eject_site{-1};
    // Optional body-name prefix filter for heterogeneous multi-piece fields
    // (empty accepts all non-robot free bodies).
    std::string piece_prefix;

    // Optional physics gates (-1 when unused).
    int gate_qpos{-1};
    int gate_body{-1};
    std::optional<double> min_gate_position;
    std::optional<double> max_gate_position;
    int roller_dof{-1};
    double roller_sign{1.0};
    double min_roller_speed_radps{0.0};
    // Optional second intake roller that must also spin to capture/eject.
    int aux_roller_dof{-1};
    double aux_roller_sign{1.0};
    double aux_min_roller_speed_radps{0.0};
    std::optional<double> max_capture_speed_mps;
    std::optional<double> eject_speed_radps;
    double eject_velocity_mps{0.0};
    double recapture_cooldown_s{0.35};

    // Hopper-mode fields.
    std::vector<int> slot_sites;
    std::uint32_t capacity{0};
    bool capture_preloaded_in_slots{true};
    int feed_dof{-1};
    double feed_sign{1.0};
    double min_feed_speed_radps{0.0};
    // Optional floor/indexer roller that must also spin with feed_dof to feed.
    int aux_feed_dof{-1};
    double aux_feed_sign{1.0};
    double aux_min_feed_speed_radps{0.0};
    double feed_rate_hz{4.0};
    int release_site{-1};
    double release_velocity_mps{0.0};

    // Grasp-mode fields.
    int hold_site{-1};
    double grasp_stiffness_n_per_m{400.0};
    double grasp_damping_n_per_mps{25.0};
    double grasp_rot_stiffness_nm_per_rad{4.0};
    double grasp_rot_damping_nm_per_radps{0.05};
    double breakaway_force_n{80.0};
    std::optional<double> breakaway_torque_nm;
    bool release_on_gate_open{true};
    bool align_hold{false};
    bool preload_capture{false};
  };

  explicit ManipulatorRules(std::vector<Spec> specs);

  void Attach(const mjModel_& model, mjData_& data) override;
  bool BeforeStep(mjModel_& model, mjData_& data, uint64_t step,
                  const MatchInput& input) override;
  bool AfterStep(mjModel_& model, mjData_& data, uint64_t step,
                 const MatchInput& input) override;
  void Reset(const mjModel_& model, mjData_& data, uint64_t seed = 0) override;
  bool IsBodyCarriedByRobot(int body_id) const noexcept override;
  std::string_view failure() const override { return {}; }

  std::size_t manipulator_count() const noexcept { return states_.size(); }
  std::uint32_t held_count(std::size_t index) const noexcept;
  std::uint64_t preloaded_count(std::size_t index) const noexcept;
  std::uint64_t captures(std::size_t index) const noexcept;
  std::uint64_t releases(std::size_t index) const noexcept;
  std::uint64_t ejects(std::size_t index) const noexcept;
  std::uint64_t breakaways(std::size_t index) const noexcept;

 private:
  struct FreeBody {
    int body{-1};
    int qpos{-1};
    int dof{-1};
    int root{-1};
    double mass_kg{0.0};
    double min_inertia_kg_m2{0.0};
    double radius_m{0.0};
    std::size_t geom_start{0};
    std::size_t geom_count{0};
  };

  struct HeldSlot {
    int body_index{-1};
    std::array<double, 3> local_offset_m{0.0, 0.0, 0.0};
    double transition_remaining_s{0.0};
  };

  struct RuntimeState {
    Spec spec;
    std::vector<HeldSlot> slots;
    std::vector<std::array<double, 3>> slot_root_pos;
    std::vector<std::uint8_t> eligible_body;
    std::uint32_t held_count{0};
    uint64_t feed_interval_steps{1};
    uint64_t recapture_cooldown_steps{1};
    uint64_t load_pulse_steps{1};
    uint64_t next_feed_step{0};
    uint64_t next_eject_step{0};
    uint64_t roller_load_until_step{0};
    uint64_t feed_load_until_step{0};
    std::array<double, 3> prev_root_vel{0.0, 0.0, 0.0};
    bool prev_root_vel_valid{false};

    // Grasp-mode runtime state.
    int grasped_body{-1};
    uint64_t grasp_start_step{0};
    bool breakaway_armed{false};
    std::array<double, 4> grasp_rel_quat{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> prev_hold_vel{0.0, 0.0, 0.0};
    bool prev_hold_vel_valid{false};
    std::array<int, 3> ignored_finger_bodies{-1, -1, -1};
    std::size_t ignored_finger_count{0};

    // Telemetry counters.
    uint64_t preloaded{0};
    uint64_t captures{0};
    uint64_t releases{0};
    uint64_t ejects{0};
    uint64_t breakaways{0};
  };

  void ClearDirtyForces(mjData_& data) noexcept;
  void AddBodyXfrc(mjData_& data, int body, const std::array<double, 3>& force,
                   const std::array<double, 3>& torque) noexcept;
  void AddDofQfrc(mjData_& data, int dof, double torque) noexcept;
  void SetPieceCollisionsDisabled(const mjModel_& model, mjData_& data,
                                  int body_index) noexcept;
  void SetPieceGraspCollisions(const mjModel_& model, mjData_& data,
                               RuntimeState& st, int body_index) noexcept;
  void RestorePieceCollisions(const mjModel_& model, mjData_& data,
                              int body_index) noexcept;
  void ClearGraspCollisionIgnores(mjData_& data, RuntimeState& st,
                                  int body_index) noexcept;
  void ClaimPreloadedPieces(const mjModel_& model, mjData_& data,
                            uint64_t step) noexcept;
  void StepHopperBefore(const mjModel_& model, mjData_& data,
                        std::size_t manip_idx, uint64_t step) noexcept;
  void StepHopperAfter(const mjModel_& model, mjData_& data,
                       std::size_t manip_idx, uint64_t step) noexcept;
  void StepGraspBefore(const mjModel_& model, mjData_& data,
                       std::size_t manip_idx, uint64_t step) noexcept;
  void StepGraspAfter(const mjModel_& model, mjData_& data,
                      std::size_t manip_idx, uint64_t step) noexcept;
  void ReleaseGrasp(const mjModel_& model, mjData_& data, RuntimeState& state,
                    uint64_t step, bool apply_eject_velocity) noexcept;
  bool PointClearOfFreePieces(const mjData_& data,
                              const std::array<double, 3>& point,
                              double piece_radius_m) const noexcept;
  bool SiteClearOfFreePieces(const mjModel_& model, const mjData_& data,
                             int site, double piece_radius_m) const noexcept;

  std::vector<RuntimeState> states_;
  std::vector<FreeBody> bodies_;
  std::vector<int> body_geoms_;
  std::vector<int> body_to_index_;  // size model.nbody; -1 if not tracked
  std::vector<int> body_owner_;     // -1: free, else index into states_
  std::vector<uint64_t> body_cooldown_until_step_;
  std::vector<int> dirty_xfrc_bodies_;
  std::vector<std::uint8_t> body_dirty_;
  std::vector<std::array<double, 6>> applied_xfrc_;
  std::vector<std::pair<int, double>> dirty_qfrc_;
  bool preloads_scanned_{false};
};

// Resolves `configs` against compiled `model` and `robot_root_body`, returning
// nullptr when `configs` is empty. Throws std::invalid_argument naming the
// manipulator and missing/invalid site or joint on any contract violation.
std::unique_ptr<WorldRules> MakeManipulatorRules(
    const mjModel_& model, int robot_root_body,
    std::span<const config::SimulationManipulatorConfig> configs);

}  // namespace talos::simulation::mujoco
