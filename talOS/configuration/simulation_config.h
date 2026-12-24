#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace talos::config {

struct SimulationSwerveModule {
  std::string drive;
  std::string steer;
  double x_m{0.0};
  double y_m{0.0};

  bool operator==(const SimulationSwerveModule&) const = default;
};

struct SimulationHardStop {
  std::string motor;
  std::optional<double> min_rot;
  std::optional<double> max_rot;

  bool operator==(const SimulationHardStop&) const = default;
};

struct SimulationBatteryConfig {
  double nominal_voltage_v{12.8};
  double internal_resistance_ohm{0.0};
  double base_current_a{0.0};
  double brownout_voltage_v{6.75};
  bool brownout_disables_outputs{false};
  double brownout_recovery_voltage_v{7.5};

  bool operator==(const SimulationBatteryConfig&) const = default;
};

struct SimulationNoiseConfig {
  std::uint64_t seed{0};
  std::uint32_t can_status_jitter_us{0};
  double gyro_rate_noise_radps{0.0};
  double gyro_bias_walk_radps_per_sqrt_s{0.0};
  double encoder_position_noise_rot{0.0};
  double encoder_velocity_noise_rps{0.0};

  bool operator==(const SimulationNoiseConfig&) const = default;
};

struct SimulationChassisConfig {
  double mass_kg{0.0};                            // required > 0 when present
  std::optional<double> moment_of_inertia_kg_m2;  // optional > 0
  std::optional<double> traction_coefficient;     // optional > 0
  double cg_height_m{0.0};                        // optional >= 0
  std::optional<double> length_m;  // optional > 0 (X incl. bumpers)
  std::optional<double> width_m;   // optional > 0 (Y incl. bumpers)

  bool operator==(const SimulationChassisConfig&) const = default;
};

enum class SimulationLoadKind : std::uint8_t { kRoller = 0, kFlywheel = 1 };

struct SimulationMechanismConfig {
  std::string motor;          // required non-empty master motor, no duplicates
  double inertia_kg_m2{0.0};  // required > 0 (mechanism-shaft J)
  SimulationLoadKind load{SimulationLoadKind::kRoller};
  double viscous_damping_nm_per_radps{0.0};  // optional >= 0
  double static_friction_nm{0.0};            // optional >= 0

  bool operator==(const SimulationMechanismConfig&) const = default;
};

// Optional `[simulation.start_pose]`: where the simulator places the robot
// at start, in the field frame (metres, yaw radians CCW+). A file that sets
// it sets all three keys, each a finite number; with `[field]`, (x_m, y_m)
// lies on that floor (the MuJoCo gateway also checks the compiled world's
// `field_centre` site). Unset, the gateway starts the robot at the defaults
// below; its `--start-pose` overrides either.
struct SimulationStartPose {
  double x_m{2.0};
  double y_m{2.0};
  double yaw_rad{0.0};
  bool operator==(const SimulationStartPose&) const = default;
};

// Semantic robot alliance class for synthetic vision targets in
// `[simulation.mujoco.vision].robot_bodies`.
enum class SimulationVisionRobotClass : std::uint8_t {
  kBlue = 0,
  kRed = 1,
};

// Optional simulated robot body tracked by the MuJoCo synthetic detector.
struct SimulationVisionRobotBody {
  static constexpr double kDefaultRadiusM = 0.45;
  static constexpr std::uint32_t kDefaultId = 1;

  std::string body;
  SimulationVisionRobotClass object_class{SimulationVisionRobotClass::kBlue};
  double radius_m{kDefaultRadiusM};
  std::uint32_t id{kDefaultId};

  bool operator==(const SimulationVisionRobotBody&) const = default;
};

// Optional static or articulated field objective site tracked by the MuJoCo
// synthetic detector.
struct SimulationVisionObjectiveSite {
  static constexpr double kDefaultRadiusM = 0.45;
  static constexpr std::uint32_t kDefaultId = 1;

  std::string site;
  double radius_m{kDefaultRadiusM};
  std::uint32_t id{kDefaultId};

  bool operator==(const SimulationVisionObjectiveSite&) const = default;
};

// Optional `[simulation.mujoco.vision]`: deterministic AprilTag visibility
// evaluation against a field layout JSON file and configured camera subsystems,
// plus opt-in synthetic 2D/monocular object detections on
// `/sim/event/detections`.
struct SimulationMujocoVisionConfig {
  static constexpr double kDefaultTagSizeM = 0.1651;
  static constexpr double kDefaultPixelNoiseStdPx = 1.5;
  static constexpr double kDefaultDepthNoiseStdM = 0.05;
  static constexpr double kDefaultDropoutProb = 0.02;

  std::string field_layout;  // resolved relative .json path
  double tag_size_m{kDefaultTagSizeM};
  std::vector<std::string> cameras;  // subsystem names
  bool publish_detections{false};
  std::optional<double> detection_hz;
  bool simulate_monocular_depth{false};
  double pixel_noise_std_px{kDefaultPixelNoiseStdPx};
  double depth_noise_std_m{kDefaultDepthNoiseStdM};
  double dropout_prob{kDefaultDropoutProb};
  std::vector<SimulationVisionRobotBody> robot_bodies;
  std::vector<SimulationVisionObjectiveSite> objective_sites;

  bool operator==(const SimulationMujocoVisionConfig&) const = default;
};

enum class SimulationManipulatorMode : std::uint8_t {
  kHopper = 0,
  kGrasp = 1,
};

// Optional `[[simulation.mujoco.manipulators]]`: physics-gated game-piece
// manipulation rule for bulk multi-piece hoppers (`mode = "hopper"`) and
// compliant 6-DoF pick-and-place end-effectors (`mode = "grasp"`).
struct SimulationManipulatorConfig {
  static constexpr double kDefaultRollerSign = 1.0;
  static constexpr double kDefaultFeedSign = 1.0;
  static constexpr double kDefaultMinFeedSpeedRadps = 1.0;
  static constexpr double kDefaultFeedRateHz = 4.0;
  static constexpr double kDefaultHopperEjectVelocityMps = 2.0;
  static constexpr double kDefaultGraspEjectVelocityMps = 0.0;
  static constexpr double kDefaultRecaptureCooldownS = 0.35;
  static constexpr double kDefaultGraspStiffnessNPerM = 400.0;
  static constexpr double kDefaultGraspDampingNPerMps = 25.0;
  static constexpr double kDefaultGraspRotStiffnessNmPerRad = 4.0;
  static constexpr double kDefaultGraspRotDampingNmPerRadps = 0.05;
  static constexpr double kDefaultBreakawayForceN = 80.0;

  std::string name;
  SimulationManipulatorMode mode{SimulationManipulatorMode::kHopper};
  std::string capture_site;

  // Optional physics gating (both modes).
  std::string gate_joint;
  std::optional<double> min_gate_position;
  std::optional<double> max_gate_position;
  std::string roller_joint;
  double roller_sign{kDefaultRollerSign};
  double min_roller_speed_radps{0.0};
  std::optional<double> max_capture_speed_mps;
  std::optional<double> eject_speed_radps;
  std::string eject_site;
  double eject_velocity_mps{kDefaultHopperEjectVelocityMps};
  double recapture_cooldown_s{kDefaultRecaptureCooldownS};

  // Hopper-mode settings (`mode == kHopper`).
  std::vector<std::string> slot_sites;
  std::uint32_t capacity{0};  // defaults to slot_sites.size() when parsed
  bool capture_preloaded_in_slots{true};
  std::string feed_joint;
  double feed_sign{kDefaultFeedSign};
  double min_feed_speed_radps{0.0};
  double feed_rate_hz{kDefaultFeedRateHz};
  std::string release_site;
  double release_velocity_mps{0.0};

  // Grasp-mode settings (`mode == kGrasp`).
  std::string hold_site;
  double grasp_stiffness_n_per_m{kDefaultGraspStiffnessNPerM};
  double grasp_damping_n_per_mps{kDefaultGraspDampingNPerMps};
  double grasp_rot_stiffness_nm_per_rad{kDefaultGraspRotStiffnessNmPerRad};
  double grasp_rot_damping_nm_per_radps{kDefaultGraspRotDampingNmPerRadps};
  double breakaway_force_n{kDefaultBreakawayForceN};
  std::optional<double> breakaway_torque_nm;
  bool release_on_gate_open{true};

  bool operator==(const SimulationManipulatorConfig&) const = default;
};

// Optional `[simulation.mujoco]`: the MuJoCo model to simulate. A config file's
// paths are relative to the file that sets them, never absolute
// (ResolveRobotConfig refuses one), and resolved here; a config parsed from a
// string keeps them as written, relative to the working directory. Config load
// refuses a file that does not exist, and the build lists each in the config's
// CONFIG_FILES.
struct SimulationMujocoConfig {
  std::string robot_model;                     // resolved
  std::vector<std::string> robot_model_files;  // resolved
  // Optional field MJCF path (resolved); "" uses the gateway's default field
  // (flat carpet on the stock //talOS/simulation/mujoco:sim_gateway).
  std::string field_model;
  std::vector<std::string> field_model_files;  // resolved
  // The seed a field's game rules draw from: 0 to 2^63 - 1 (a TOML integer
  // is signed 64-bit; a negative one is refused).
  std::uint64_t seed{1};
  // Whether MuJoCo puts resting free bodies to sleep (the robot's never
  // sleep): on by default unless a file sets sleeping = false.
  bool sleeping{true};
  // Optional override for /sim/telemetry/pieces and /sim/state/wheels publish
  // cadence in gateway ticks (0 = automatic PiecesEveryTicks(period_us),
  // defaulting to ~20 Hz).
  std::uint32_t pieces_every_ticks{0};
  std::optional<SimulationMujocoVisionConfig> vision;
  std::vector<SimulationManipulatorConfig> manipulators;
  bool operator==(const SimulationMujocoConfig&) const = default;
};

// Optional `[simulation]` table: physics simulator geometry, battery, noise,
// chassis, mechanisms, end-of-travel hard stops, the start pose and the MuJoCo
// model, all off the hardware wire and never affecting
// hardware::ConfigurationId.
struct SimulationConfig {
  static constexpr double kDefaultWheelRadiusM = 0.0508;
  double wheel_radius_m{kDefaultWheelRadiusM};
  std::vector<SimulationSwerveModule> swerve_modules;
  std::vector<SimulationHardStop> hard_stops;
  std::optional<SimulationBatteryConfig> battery;
  std::optional<SimulationNoiseConfig> noise;
  std::optional<SimulationChassisConfig> chassis;
  std::vector<SimulationMechanismConfig> mechanisms;
  std::optional<SimulationStartPose> start_pose;  // unset: the defaults
  std::optional<SimulationMujocoConfig> mujoco;

  bool operator==(const SimulationConfig&) const = default;
};

}  // namespace talos::config
