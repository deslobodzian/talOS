#pragma once

// Static and dynamic MuJoCo asset & physics auditor (REQ-DEV-37, REQ-DEV-51,
// REQ-DEV-53). Runs offline in C++ tests on compiled mjModels without mutating
// the caller's model:
//  - Static checks: solref >= 2*dt, margin == 0 & gap == 0, mjENBL_OVERRIDE
//    disabled, positive mass & inertia triangle inequality on movable bodies,
//    zero startup warnings, bounded initial qpos0 contact penetration.
//  - Dynamic scenarios: S1 drop & settle, S2 dual-axis gravity tilt sweep,
//    S3 planar push / roll decay / passive energy monotonicity (mjENBL_ENERGY),
//    S6 joint-limit articulation sweep, S10 high-speed (18 m/s) thin-slab
//    non-tunneling.

#include <array>
#include <cstddef>
#include <string>
#include <vector>

struct mjModel_;

namespace talos::simulation::mujoco {

struct AuditFinding {
  std::string check;
  std::string detail;
};

struct StaticAuditOptions {
  double max_initial_penetration_m{0.002};
  bool check_zero_margin_gap{true};
  bool check_inertia_triangle{true};
};

struct StaticAuditReport {
  std::vector<AuditFinding> findings;
  double max_initial_penetration_m{0.0};
  int initial_contact_count{0};

  bool ok() const { return findings.empty(); }
  std::string Summary() const;
};

// Audits a compiled mjModel at its reference pose qpos0 without modifying it.
StaticAuditReport AuditCompiledModel(const mjModel_& model,
                                     const StaticAuditOptions& options = {});

// S1: Resting drop and settle on a flat floor.
struct DropSettleOptions {
  int target_body{-1};  // Body to monitor (> 0).
  double drop_height_m{0.0};
  double duration_s{1.0};
  double max_settled_penetration_m{0.003};
  double max_impact_penetration_m{0.008};
  double max_settled_linear_mps{0.02};
  double max_settled_angular_radps{0.05};
  double normal_force_rel_tol{0.05};
};

struct DropSettleReport {
  bool passed{false};
  double expected_weight_n{0.0};
  double settled_normal_force_n{0.0};
  double max_impact_penetration_m{0.0};
  double settled_penetration_m{0.0};
  double settled_linear_mps{0.0};
  double settled_angular_radps{0.0};
  double settled_z_m{0.0};
  int warning_count{0};
  std::string failure;
};

DropSettleReport RunDropSettleAudit(const mjModel_& model,
                                    const DropSettleOptions& options);

// S2: Dual-axis (+/-X, +/-Y) gravity tilt sweep to verify implied static
// friction mu = tan(theta_slip) and elliptic-cone isotropy.
struct TiltSweepOptions {
  int target_body{-1};  // Free body to monitor (> 0).
  double max_tilt_deg{60.0};
  double step_tilt_deg{2.0};
  double settle_s{0.25};
  double hold_per_angle_s{0.25};
  double slip_displacement_m{0.005};
  double slip_speed_mps{0.02};
  bool lock_internal_joints{true};
};

struct TiltSweepReport {
  bool passed{false};
  // Implied static friction tan(theta_slip) for +X, -X, +Y, -Y.
  std::array<double, 4> implied_mu{};
  std::array<double, 4> slip_angle_deg{};
  int warning_count{0};
  std::string failure;
};

TiltSweepReport RunTiltSweepAudit(const mjModel_& model,
                                  const TiltSweepOptions& options);

// S3: Planar impulse push, roll/slide decay, and passive mechanical energy
// monotonicity (mjENBL_ENERGY).
struct PushEnergyOptions {
  int target_body{-1};  // Free body to push (> 0).
  double settle_s{0.25};
  double push_speed_mps{2.0};
  double duration_s{1.5};
  double max_energy_increase_j{0.05};
  double min_speed_decay_fraction{0.05};
};

struct PushEnergyReport {
  bool passed{false};
  double initial_energy_j{0.0};
  double peak_energy_j{0.0};
  double final_energy_j{0.0};
  double initial_speed_mps{0.0};
  double final_speed_mps{0.0};
  int warning_count{0};
  std::string failure;
};

PushEnergyReport RunPushAndEnergyAudit(const mjModel_& model,
                                       const PushEnergyOptions& options);

// S6: Sweep limited hinge/slide joints across their full [range_min, range_max]
// to catch self-collision lockup, warnings, or NaNs at range extremes.
struct ArticulationSweepOptions {
  int root_body{-1};  // Robot subtree root (> 0); -1 sweeps all limited joints.
  int samples_per_joint{9};
  double max_self_penetration_m{0.005};
};

struct ArticulationSweepReport {
  bool passed{false};
  int joints_swept{0};
  double max_self_penetration_m{0.0};
  int warning_count{0};
  std::string failure;
};

ArticulationSweepReport RunArticulationSweepAudit(
    const mjModel_& model, const ArticulationSweepOptions& options = {});

// S10: High-speed projectile impact against a thin static slab using the given
// model's solver and timestep options, verifying zero tunneling, bounded
// penetration, and calibrated bounce ratio.
struct ThinSlabOptions {
  double launch_speed_mps{18.0};
  double piece_radius_m{0.075};
  double piece_mass_kg{0.215};
  double slab_thickness_m{0.01};
  double duration_s{0.15};
  // At 18 m/s and dt = 2.5 ms, one step travels 45 mm (< 75 mm radius), so
  // impact penetration stays well below the piece radius without tunneling.
  double max_penetration_m{0.050};
  double max_bounce_ratio{0.85};
};

struct ThinSlabReport {
  bool passed{false};
  bool tunneled{false};
  double max_x_m{0.0};
  double slab_x_m{0.0};
  double max_penetration_m{0.0};
  double bounce_ratio{0.0};
  int warning_count{0};
  std::string failure;
};

ThinSlabReport RunThinSlabTunnelingAudit(const mjModel_& reference_model,
                                         const ThinSlabOptions& options = {});

}  // namespace talos::simulation::mujoco
