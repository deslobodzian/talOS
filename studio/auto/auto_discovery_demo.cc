// Offline demo workspace fixture for `//studio/auto:auto_api`.

#include <numbers>
#include <optional>
#include <string>

#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_discovery_internal.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {
namespace {

using frc::trajectory::SerializeSpatialPathSpec;
using frc::trajectory::SpatialPathSpec;
using frc::trajectory::SwerveDynamicModel;

constexpr double kDefaultFieldLength_m = 16.5;
constexpr double kDefaultFieldWidth_m = 8.2;

constexpr double kDemoMass_kg = 58.5;
constexpr double kDemoMoi_kg_m2 = 6.2;
constexpr double kDemoTractionCoeff = 1.05;
constexpr double kDemoCgHeight_m = 0.28;
constexpr double kDemoDriveGearRatio = 6.12;
constexpr double kDemoStatorLimit_a = 80.0;
constexpr double kDemoSupplyLimit_a = 60.0;
constexpr double kDemoNominalVoltage_v = 12.2;
constexpr double kDemoInternalRes_ohm = 0.022;
constexpr double kDemoNonDriveCurrent_a = 18.0;
constexpr double kDemoArmTimeout_s = 0.6;
constexpr double kDemoLaunchTimeout_s = 1.2;

// Center-origin demo coordinates (field spans [-8.25, +8.25] x [-4.1, +4.1] m;
// all waypoints stay well inside [-7.5, +7.5] x [-3.5, +3.5] m for positive
// oriented-bumper wall clearance on both Blue and Red alliances).
constexpr double kCycleStartX_m = -6.45;
constexpr double kCycleStartY_m = 0.0;
constexpr double kCyclePickupX_m = 0.35;
constexpr double kCyclePickupY_m = 2.1;
constexpr double kCycleScoreX_m = -6.15;
constexpr double kCycleScoreY_m = -1.9;
constexpr double kSprintStartX_m = -6.55;
constexpr double kSprintStartY_m = 2.5;

SpatialPathSpec BuildDemoCycleSpec() {
  SpatialPathSpec spec;
  spec.name = "center_cycle";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.42;
  spec.default_max_speed_mps = 3.2;
  spec.default_max_accel_mps2 = 3.0;
  spec.waypoints = {
      {kCycleStartX_m, kCycleStartY_m, 0.0, std::nullopt, 0.55, 1.5, true, 0.35,
       std::nullopt},
      {-3.45, 2.0, 0.15, std::nullopt, 0.18, 1.6, false, std::nullopt,
       std::nullopt},
      {kCyclePickupX_m, kCyclePickupY_m, 0.0, std::nullopt, -0.35, 1.6, true,
       0.45, std::nullopt},
      {3.15, -0.2, -1.8, std::nullopt, -1.85, 1.6, false, std::nullopt,
       std::nullopt},
      {-0.85, -2.2, std::numbers::pi, std::nullopt, 2.95, 1.7, false,
       std::nullopt, std::nullopt},
      {kCycleScoreX_m, kCycleScoreY_m, std::numbers::pi, std::nullopt,
       std::numbers::pi, 1.4, true, 0.40, std::nullopt},
  };
  spec.zones = {
      {"pickup_approach", 5.5, 8.2, 2.2, std::nullopt, 0.28},
  };
  spec.obstacles = {
      {-2.15, 0.0, 0.48, "center_pillar"},
      {0.75, 0.0, 0.42, "mid_barrier"},
  };
  spec.events = {
      {"intake_deploy", 2.2, "intake_on"},
      {"arm_stage", 7.4, "arm_ready"},
      {"score_release", 17.5, "launch_piece"},
  };
  return spec;
}

SpatialPathSpec BuildDemoSprintSpec() {
  SpatialPathSpec spec;
  spec.name = "side_sprint";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.40;
  spec.default_max_speed_mps = 4.8;
  spec.default_max_accel_mps2 = 6.0;
  spec.waypoints = {
      {kSprintStartX_m, kSprintStartY_m, 0.0, std::nullopt, 0.0, 1.3, true,
       0.15, std::nullopt},
      {-2.45, 2.7, 0.0, std::nullopt, -0.1, 1.2, false, std::nullopt,
       std::nullopt},
      {-1.55, 1.1, -1.4, std::nullopt, -1.6, 0.85, false, std::nullopt,
       std::nullopt},
      {-3.85, 0.6, std::numbers::pi, std::nullopt, std::numbers::pi, 1.1, true,
       0.30, std::nullopt},
  };
  spec.obstacles = {
      {-3.05, 1.70, 0.42, "center_pillar"},
  };
  spec.events = {
      {"intake_open", 2.2, "intake_on"},
      {"launch_now", 7.4, "launch_piece"},
  };
  return spec;
}

}  // namespace

void InitDemoWorkspace(WorkspaceState& state) {
  state.demo = true;
  state.robot_dir = "demo://offline-workspace";
  state.config_path = "demo://configuration/robot.toml";
  state.config_sha256.clear();
  state.field = {kDefaultFieldLength_m, kDefaultFieldWidth_m};
  state.field_config = talos::config::FieldConfig{
      .length_m = kDefaultFieldLength_m,
      .width_m = kDefaultFieldWidth_m,
  };

  state.dynamics = SwerveDynamicModel{};
  state.motor_type = "kraken_x60";
  state.auto_max_linear_mps = std::nullopt;
  state.auto_drive_limits.reset();
  state.auto_max_angular_radps = std::nullopt;
  state.autonomous_period_s = kDefaultAutonomousPeriodS;
  state.default_routine = "center_two_cycle";
  state.dynamics.mass_kg = kDemoMass_kg;
  state.dynamics.moment_of_inertia_kg_m2 = kDemoMoi_kg_m2;
  state.dynamics.traction_coefficient = kDemoTractionCoeff;
  state.dynamics.cg_height_m = kDemoCgHeight_m;
  state.dynamics.drive_motor.gear_ratio = kDemoDriveGearRatio;
  state.dynamics.drive_motor.stator_limit_a = kDemoStatorLimit_a;
  state.dynamics.drive_motor.supply_limit_a = kDemoSupplyLimit_a;
  state.dynamics.battery.nominal_voltage_v = kDemoNominalVoltage_v;
  state.dynamics.battery.internal_resistance_ohm = kDemoInternalRes_ohm;
  state.dynamics.battery.non_drive_current_a = kDemoNonDriveCurrent_a;
  state.non_drive_current_a =
      state.dynamics.battery.total_non_drive_current_a();
  state.dynamics.Validate();
  state.robot_footprint = ComputeRobotFootprint(state.dynamics, {}, nullptr);
  state.subsystems = {"arm", "autonomous", "drivetrain", "intake", "launcher"};

  const SpatialPathSpec cycle = BuildDemoCycleSpec();
  const SpatialPathSpec sprint = BuildDemoSprintSpec();
  const std::string cycle_json = SerializeSpatialPathSpec(cycle);
  const std::string sprint_json = SerializeSpatialPathSpec(sprint);
  state.paths = {
      {cycle.name, "trajectories/center_cycle.path.json", Sha256Hex(cycle_json),
       cycle_json, cycle},
      {sprint.name, "trajectories/side_sprint.path.json",
       Sha256Hex(sprint_json), sprint_json, sprint},
  };
  state.config_trajectories = {cycle.name, sprint.name};
  RebuildKnownTrajectories(state);

  state.routines = {
      {"center_two_cycle",
       {"start intake_on", "mpcc center_cycle", "do launch_piece",
        "stop intake_on"},
       true,
       kCycleStartX_m,
       kCycleStartY_m,
       0.0},
      {"side_fast_lane",
       {"mpcc side_sprint", "wait 0.25", "do launch_piece"},
       true,
       kSprintStartX_m,
       kSprintStartY_m,
       0.0},
  };
  state.poses = {
      {"start_center", kCycleStartX_m, kCycleStartY_m, 0.0},
      {"start_north", kSprintStartX_m, kSprintStartY_m, 0.0},
      {"pickup_north", kCyclePickupX_m, kCyclePickupY_m, 0.0},
      {"score_south", kCycleScoreX_m, kCycleScoreY_m, std::numbers::pi},
  };
  state.actions = {
      {"intake_on",
       ActionKind::kToml,
       "intake",
       "auto",
       "Run intake roller at capture speed",
       std::nullopt,
       {},
       false,
       {},
       0},
      {"intake_off",
       ActionKind::kToml,
       "intake",
       "auto",
       "Coast intake roller to neutral",
       std::nullopt,
       {},
       false,
       {},
       0},
      {"arm_ready",
       ActionKind::kToml,
       "arm",
       "auto",
       "Move arm to launch elevation",
       kDemoArmTimeout_s,
       {},
       false,
       {},
       0},
      {"launch_piece",
       ActionKind::kCpp,
       "launcher",
       "auto",
       "Spin flywheel and feed piece",
       kDemoLaunchTimeout_s,
       {},
       false,
       {},
       0},
  };

  state.autonomous_toml_path = "subsystems/autonomous.toml";
  state.autonomous_toml_text =
      "# Demo autonomous routine table.\n"
      "# Comments are preserved verbatim in unified diffs.\n\n"
      "[subsystem]\n"
      "name = \"autonomous\"\n"
      "default_routine = \"center_two_cycle\"\n"
      "routines = [\"center_two_cycle\", \"side_fast_lane\"]\n\n"
      "[subsystem.routine.center_two_cycle]\n"
      "start_x_m = -6.450\n"
      "start_y_m = 0.000\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"start intake_on\",\n"
      "  \"mpcc center_cycle\",\n"
      "  \"do launch_piece\",\n"
      "  \"stop intake_on\",\n"
      "]\n\n"
      "[subsystem.routine.side_fast_lane]\n"
      "start_x_m = -6.550\n"
      "start_y_m = 2.500\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"mpcc side_sprint\",\n"
      "  \"wait 0.25\",\n"
      "  \"do launch_piece\",\n"
      "]\n";
  state.autonomous_toml_sha256 = Sha256Hex(state.autonomous_toml_text);
}

}  // namespace studio::auto_builder::internal
