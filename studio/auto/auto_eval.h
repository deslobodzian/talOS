#pragma once

// Lossless UI JSON <-> SpatialPathSpec conversion, path evaluation
// (`POST /api/evaluate`), full-routine timeline evaluation
// (`POST /api/routine/evaluate`), and Choreo `.traj` import
// (`POST /api/path/import-choreo`) for `//studio/auto:auto_api`.

#include <cstddef>
#include <optional>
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
bool ParseAllianceAndFlip(const nlohmann::json& req, std::string& alliance_out,
                          frc::trajectory::AllianceFlip& flip_out,
                          std::string& flip_str_out, std::string& error_out);

bool ApplyDynamicsOverride(const frc::trajectory::SwerveDynamicModel& base,
                           const nlohmann::json& req,
                           frc::trajectory::SwerveDynamicModel& out,
                           std::string& error_out);

double EffectiveAutonomousBudgetS(double configured_s) noexcept;

void AppendPathEvalWarnings(const frc::trajectory::SpatialPath& path,
                            const frc::trajectory::SpatialPathEvaluation& eval,
                            std::optional<std::size_t> step_index,
                            bool include_budget_warning,
                            double autonomous_period_s,
                            nlohmann::json& out_warnings);

nlohmann::json SubsampleEvalSamples(
    const std::vector<frc::trajectory::SpatialEvalSample>& samples,
    std::size_t max_count, std::optional<double> t_offset_s = std::nullopt);

nlohmann::json RoutinesToJson(const std::vector<LoadedRoutine>& routines);

Response EvaluatePathRequest(const WorkspaceState& state,
                             std::string_view body);

Response EvaluateRoutineRequest(const WorkspaceState& state,
                                std::string_view body);

Response ImportChoreoRequest(std::string_view body);

}  // namespace studio::auto_builder::internal
