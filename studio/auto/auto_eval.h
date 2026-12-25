#pragma once

// Lossless UI JSON <-> SpatialPathSpec conversion, path evaluation
// (`POST /api/evaluate`), full-routine timeline evaluation
// (`POST /api/routine/evaluate`), and Choreo `.traj` import
// (`POST /api/path/import-choreo`) for `//studio/auto:auto_api`.

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_eval.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"

namespace studio::auto_builder::internal {

// Losslessly converts a C++ SpatialPathSpec into the UI JSON schema (preserving
// per-waypoint `corridor_m`, `stop_dwell_s`, tangents, provenance, zones,
// obstacles, and event actions).
nlohmann::json SpecToUiJson(const frc::trajectory::SpatialPathSpec& spec);

// Losslessly parses UI or canonical v1 JSON into a validated SpatialPathSpec
// (validating `std::isfinite` on every float and preserving `corridor_m` and
// `stop_dwell_s`).
frc::trajectory::SpatialPathSpecLoadResult UiJsonToSpec(
    const nlohmann::json& spec_json, std::string_view source);

// Shared helpers used by both path and routine evaluation.
// `spec` as the robot drives it: held to autonomous.toml's limits, unchanged
// without an autonomous subsystem.
frc::trajectory::SpatialPathSpec CapToAutoLimits(
    const WorkspaceState& state, const frc::trajectory::SpatialPathSpec& spec);

bool ParseAllianceAndFlip(const nlohmann::json& req, std::string& alliance_out,
                          frc::trajectory::AllianceFlip& flip_out,
                          std::string& flip_str_out, std::string& error_out);

bool ApplyDynamicsOverride(const frc::trajectory::SwerveDynamicModel& base,
                           const nlohmann::json& req,
                           frc::trajectory::SwerveDynamicModel& out,
                           std::string& error_out);

bool ApplyFootprintOverride(const RobotFootprint& base,
                            const nlohmann::json& req, RobotFootprint& out,
                            std::string& error_out);

// Exact signed clearance (m) from an oriented rectangular robot footprint
// (`length_m` along heading +X, `width_m` along +Y) at
// `(robot_x_m, robot_y_m, heading_rad)` to a circular obstacle at
// `(obs_x_m, obs_y_m)` with radius `obs_radius_m`. Negative when overlapping.
double OrientedBoxCircleClearanceM(double robot_x_m, double robot_y_m,
                                   double heading_rad, double length_m,
                                   double width_m, double obs_x_m,
                                   double obs_y_m,
                                   double obs_radius_m) noexcept;

// Recomputes `eval.obstacles` against the oriented rectangular `footprint`
// across every path sample (length along heading +X, width along +Y).
void EvaluateFootprintObstacles(const frc::trajectory::SpatialPath& path,
                                const RobotFootprint& footprint,
                                frc::trajectory::SpatialPathEvaluation& eval);

double EffectiveAutonomousBudgetS(double configured_s) noexcept;

void AppendPathEvalWarnings(const frc::trajectory::SpatialPath& path,
                            const frc::trajectory::SpatialPathEvaluation& eval,
                            const RobotFootprint& footprint,
                            std::optional<std::size_t> step_index,
                            bool include_budget_warning,
                            double autonomous_period_s,
                            nlohmann::json& out_warnings);

nlohmann::json SubsampleEvalSamples(
    const std::vector<frc::trajectory::SpatialEvalSample>& samples,
    std::size_t max_count, std::optional<double> t_offset_s = std::nullopt,
    std::span<const frc::trajectory::SpatialSample> path_samples = {});

nlohmann::json RoutinesToJson(const std::vector<LoadedRoutine>& routines);

Response EvaluatePathRequest(const WorkspaceState& state,
                             std::string_view body);

Response EvaluateRoutineRequest(const WorkspaceState& state,
                                std::string_view body);

Response ImportChoreoRequest(const WorkspaceState& state,
                             std::string_view body);

}  // namespace studio::auto_builder::internal
