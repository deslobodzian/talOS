#pragma once

// Workspace/demo state loader, robot footprint & AprilTag layout extractor,
// and config SHA-256 helper for `//studio/auto:auto_api`.

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_toml.h"
#include "talOS/configuration/field_config.h"

namespace studio::auto_builder {

inline constexpr double kDefaultAutonomousPeriodS = 15.0;
inline constexpr double kMaxAutonomousPeriodS = 120.0;
inline constexpr double kUsPerS = 1e6;

struct LoadedPath {
  std::string name;
  std::string file_path;  // relative to config_dir (POSIX)
  std::string sha256;
  std::string canonical_json;
  frc::trajectory::SpatialPathSpec spec;
};

struct LoadedAprilTag {
  int id = 0;
  double x_m = 0.0;
  double y_m = 0.0;
  double z_m = 0.0;
  double yaw_rad = 0.0;
};

struct RobotModuleFootprint {
  std::string name;
  double x_m = 0.0;
  double y_m = 0.0;
};

struct RobotFootprint {
  double length_m = 0.88;
  double width_m = 0.88;
  std::vector<RobotModuleFootprint> modules;
};

// Full autonomous drive limits, tolerances, loop period, and opt-in lag
// compensation discovered from `autonomous.toml` over defaults
// (REQ-CONTRACT-29).
struct AutoDriveLimits {
  double max_linear_mps =
      frc::trajectory::kDefaultAutoDriveLimits.max_linear_mps;
  double max_linear_accel_mps2 =
      frc::trajectory::kDefaultAutoDriveLimits.max_linear_accel_mps2;
  // Paths only; straight drive_to lines keep to max_linear_accel_mps2.
  double path_max_linear_accel_mps2 =
      frc::trajectory::kDefaultAutoDriveLimits.max_linear_accel_mps2;
  double max_angular_radps =
      frc::trajectory::kDefaultAutoDriveLimits.max_angular_radps;
  double max_angular_accel_radps2 =
      frc::trajectory::kDefaultAutoDriveLimits.max_angular_accel_radps2;
  double position_tolerance_m = frc::trajectory::kDefaultMpccPositionToleranceM;
  double yaw_tolerance_rad = frc::trajectory::kDefaultMpccYawToleranceRad;
  double period_s = frc::trajectory::kDefaultMpccControlPeriodS;
  double delay_compensation_s = 0.0;
  double velocity_lag_compensation_s = 0.0;

  frc::trajectory::StraightLineLimits straight_line() const noexcept {
    return {max_linear_mps, max_linear_accel_mps2, max_angular_radps,
            max_angular_accel_radps2};
  }
};

// How long the MPCC controller is predicted to take to drive one path.
struct DrivePrediction {
  double duration_s = 0.0;
  bool finished = false;
};

// Predictions by everything they depend on in a request. What they take from
// the robot's config is not in the key: a reload builds a new state without
// them.
using DrivePredictionCache = std::map<std::string, DrivePrediction>;

struct WorkspaceState {
  DrivePredictionCache drive_predictions;
  Options options;
  bool demo = false;
  std::filesystem::path robot_dir;
  std::filesystem::path config_path;
  std::filesystem::path config_dir;
  std::filesystem::path trajectories_dir;
  std::string config_sha256;

  frc::trajectory::FieldDimensions field{16.5, 8.2};
  talos::config::FieldConfig field_config{16.5, 8.2, {}, {}};
  frc::trajectory::SwerveDynamicModel dynamics{};
  std::string motor_type{"kraken_x60"};
  std::optional<double> auto_max_linear_mps;
  std::optional<double> auto_max_angular_radps;
  // What the autonomous node drives at: autonomous.toml over its defaults.
  // Empty without an autonomous subsystem.
  std::optional<AutoDriveLimits> auto_drive_limits;
  double autonomous_period_s = kDefaultAutonomousPeriodS;
  // autonomous.toml's default_routine, the one the robot starts on. Empty when
  // it names none.
  std::string default_routine;
  double non_drive_current_a = 18.0;
  RobotFootprint robot_footprint{};
  std::vector<std::string> subsystems;

  std::vector<LoadedPath> paths;
  // On-disk SHA-256 of each `.path.json` loaded from or written to disk,
  // keyed by normalized POSIX relative path (`trajectories/<name>.path.json`).
  // Absent for unsaved/synthetic paths that do not exist on disk yet.
  std::map<std::string, std::string> path_disk_sha256;
  std::set<std::string> config_trajectories;
  std::map<std::string, std::filesystem::path> config_trajectory_files;
  std::set<std::string> known_trajectories;
  std::vector<internal::LoadedRoutine> routines;
  std::vector<internal::LoadedPose> poses;
  std::vector<internal::LoadedAction> actions;
  std::vector<LoadedAprilTag> apriltags;
  std::vector<std::string> load_warnings;

  std::string autonomous_toml_path;
  std::string autonomous_toml_text;
  std::string autonomous_toml_sha256;

  std::vector<std::filesystem::path> config_files;
  std::uint64_t save_seq = 0;
};

namespace internal {

void RebuildKnownTrajectories(WorkspaceState& state);

// Resolves a `[trajectories]` path entry relative to `abs_toml`'s parent
// directory, matching `talOS/configuration/config_parser.cc`
// `RebaseTrajectories`.
std::filesystem::path ResolveTrajectoryEntryPath(
    const std::filesystem::path& abs_toml, std::string_view raw_path);

// Returns true iff `a` and `b` refer to the same normalized/canonical path.
bool SameNormalizedPath(const std::filesystem::path& a,
                        const std::filesystem::path& b);

// Formats `abs_target` as a POSIX path relative to `abs_toml`'s parent
// directory (e.g. `"../trajectories/foo.path.json"` when `autonomous.toml` is
// in `subsystems/`).
std::string RelativePathFromToml(const std::filesystem::path& abs_toml,
                                 const std::filesystem::path& abs_target);

// Updates `state.config_trajectories`, `state.config_trajectory_files`,
// `state.config_files`, and `state.known_trajectories` after `patch` has been
// written to `abs_toml`.
void ApplyTrajectoriesPatchToState(WorkspaceState& state,
                                   const std::filesystem::path& abs_toml,
                                   const TrajectoriesPatch& patch);

void InitDemoWorkspace(WorkspaceState& state);
void LoadDiskWorkspace(WorkspaceState& state);
bool ReloadWorkspace(WorkspaceState& state, std::string& out_error);
std::string ComputeConfigSha256(const WorkspaceState& state);

void LoadAprilTagsFile(const std::filesystem::path& layout_path,
                       std::vector<LoadedAprilTag>& out_tags,
                       std::vector<std::string>& warnings);

}  // namespace internal
}  // namespace studio::auto_builder
