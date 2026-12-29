#pragma once

// Oriented-bumper wall/perimeter clearance helpers (`REQ-DEV-57`) and
// closed-loop MPCC rollout evaluation (`POST /api/rollout` and optional
// `POST /api/evaluate` `include_rollout`, `REQ-CONTRACT-29`) for
// `//studio/auto:auto_api`.

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "frc/trajectory/mpcc_rollout.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/footprint_clearance.h"

namespace studio::auto_builder::internal {

// Default simulated plant lag assumption (30 ms) until measured on-robot.
inline constexpr double kDefaultRolloutVelocityLagS = 0.03;
inline constexpr double kDefaultRolloutDelayS = 0.0;
// Default tick cap (1000 ticks = 20.0 s at 20 ms) and hard API upper bound.
inline constexpr int kDefaultApiRolloutMaxTicks = 1000;
inline constexpr int kMinApiRolloutMaxTicks = 1;
inline constexpr int kMaxApiRolloutMaxTicks = 1500;
inline constexpr double kMinRolloutCmdDtS = 0.001;
inline constexpr double kMaxRolloutCmdDtS = 0.5;
inline constexpr double kMaxClearanceMarginM = 100.0;
inline constexpr std::size_t kMaxRolloutSamples = 1200;
inline constexpr std::size_t kMaxDrivePredictions = 256;

struct RolloutRequestParams {
  double delay_s = kDefaultRolloutDelayS;
  double velocity_lag_s = kDefaultRolloutVelocityLagS;
  double cmd_dt_s = frc::trajectory::kDefaultRolloutCmdDtS;
  int max_ticks = kDefaultApiRolloutMaxTicks;
};

struct DualAllianceClearance {
  talos::geometry::FootprintClearanceEvaluation blue;
  talos::geometry::FootprintClearanceEvaluation red;
  bool active_is_red = false;
  double margin_m = talos::geometry::kDefaultFootprintClearanceMarginM;

  const talos::geometry::FootprintClearanceEvaluation& active() const noexcept {
    return active_is_red ? red : blue;
  }
  const talos::geometry::FootprintClearanceEvaluation& opposite()
      const noexcept {
    return active_is_red ? blue : red;
  }
};

// Parses optional `clearance_margin_m` (default 0.05 m), failing closed on
// non-numeric, non-finite, negative, or oversized values.
bool ParseOptionalClearanceMargin(const nlohmann::json& req, double& margin_out,
                                  std::string& error_out);

// Parses optional `delay_s`, `velocity_lag_s`, `cmd_dt_s`, and `max_ticks`
// from `obj` (either a `/api/rollout` request or `/api/evaluate`'s
// `rollout_options`), failing closed on out-of-range or non-finite values.
bool ParseRolloutParams(const WorkspaceState& state, const nlohmann::json& obj,
                        RolloutRequestParams& out, std::string& error_out);

// Evaluates exact oriented-bumper wall/perimeter clearance across BOTH Blue
// and Red field-frame paths against `field_config`.
DualAllianceClearance EvaluatePathWallClearance(
    const frc::trajectory::SpatialPath& blue_path,
    const frc::trajectory::SpatialPath& red_path, bool active_is_red,
    const RobotFootprint& footprint,
    const talos::config::FieldConfig& field_config, double margin_m);

// Selects sorted unique indices into `[0, total_count)` bounded by `max_count`,
// always preserving endpoints, global worst clearance sample, and low-clearance
// span anchors so emitted sample arrays and wall-clearance spans stay aligned.
std::vector<std::size_t> SelectRetainedIndices(
    std::size_t total_count, std::size_t max_count,
    const talos::geometry::FootprintClearanceEvaluation* clearance);

// Serializes `clearance` into the shared `wall_clearance` JSON object,
// remapping sample indices onto `retained_indices`.
nlohmann::json WallClearanceToJson(
    const DualAllianceClearance& clearance,
    std::span<const std::size_t> retained_indices);

// Appends active-alliance and opposite-alliance wall collision / low-clearance
// warnings to `out_warnings`.
void AppendWallClearanceWarnings(const DualAllianceClearance& clearance,
                                 std::span<const double> active_s_m,
                                 std::span<const double> opposite_s_m,
                                 std::string_view collision_kind,
                                 std::string_view low_clearance_kind,
                                 std::string_view label_prefix,
                                 nlohmann::json& out_warnings);

// Executes closed-loop MPCC rollout + dual-alliance wall clearance on
// `active_path` and formats the complete rollout payload JSON.
nlohmann::json ExecuteRolloutToJson(
    const WorkspaceState& state,
    const frc::trajectory::SpatialPath& active_path, bool active_is_red,
    frc::trajectory::AllianceFlip flip,
    const frc::trajectory::SwerveDynamicModel& model,
    const RobotFootprint& footprint, double clearance_margin_m,
    const RolloutRequestParams& params);

// Runs `path` closed-loop and returns only how long it takes, reusing `cache`
// when `key` (every request input that changes the answer) was run before.
DrivePrediction PredictDrive(const WorkspaceState& state,
                             const frc::trajectory::SpatialPath& path,
                             const frc::trajectory::SwerveDynamicModel& model,
                             const RolloutRequestParams& params,
                             const std::string& key,
                             DrivePredictionCache& cache);

// Handles `POST /api/rollout`.
Response RolloutPathRequest(const WorkspaceState& state, std::string_view body);

}  // namespace studio::auto_builder::internal
