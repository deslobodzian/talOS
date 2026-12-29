#include "studio/auto/auto_rollout.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/mpcc_config_builder.h"
#include "frc/trajectory/mpcc_rollout.h"
#include "frc/trajectory/mpcc_types.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/footprint_clearance.h"
#include "talOS/geometry/se2.h"

namespace studio::auto_builder::internal {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::BuildMpccConfig;
using frc::trajectory::Flip;
using frc::trajectory::MpccConfig;
using frc::trajectory::MpccDriveParams;
using frc::trajectory::MpccRolloutOptions;
using frc::trajectory::MpccRolloutResult;
using frc::trajectory::MpccRolloutSample;
using frc::trajectory::RolloutMpcc;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialSample;
using frc::trajectory::SwerveDynamicModel;
using nlohmann::json;
using talos::config::FieldConfig;
using talos::geometry::EvaluateFootprintClearance;
using talos::geometry::FootprintClearanceEvaluation;
using talos::geometry::FootprintClearanceSample;
using talos::geometry::FootprintClearanceSpan;
using talos::geometry::FootprintPose2d;
using talos::geometry::kDefaultFootprintClearanceMarginM;
using talos::geometry::RectangularFootprint;
using talos::geometry::SE2;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr double kGravityMps2 = 9.80665;
constexpr double kMinFallbackLinearMps = 0.5;
constexpr double kMinFallbackAccelMps2 = 0.5;
constexpr double kMaxFallbackAccelMps2 = 6.0;
constexpr double kDefaultFallbackAccelMps2 = 3.5;
constexpr double kMinFallbackAngularRadps = 0.5;
constexpr double kMinFallbackAngAccelRadps2 = 1.0;
constexpr double kMaxFallbackAngAccelRadps2 = 20.0;
constexpr double kFallbackAngAccelRatio = 2.0;
constexpr std::size_t kMaxPrioritySpanIndices = 128;
constexpr std::size_t kPriorityBudgetDivisor = 4;
constexpr int kClearanceMessageDecimals = 3;
constexpr int kMarginMessageDecimals = 2;

RectangularFootprint ToRectangularFootprint(const RobotFootprint& fp) noexcept {
  return RectangularFootprint{.length_m = fp.length_m, .width_m = fp.width_m};
}

std::vector<FootprintPose2d> ExtractPathPoses(const SpatialPath& path) {
  const std::span<const SpatialSample> samples = path.samples();
  std::vector<FootprintPose2d> poses;
  poses.reserve(samples.size());
  for (const SpatialSample& s : samples) {
    poses.push_back(FootprintPose2d{
        .x_m = s.x_m,
        .y_m = s.y_m,
        .yaw_rad = s.heading_rad,
    });
  }
  return poses;
}

std::size_t MapToRetainedIndex(std::span<const std::size_t> retained,
                               std::size_t full_idx) noexcept {
  if (retained.empty()) return 0;
  const auto it = std::lower_bound(retained.begin(), retained.end(), full_idx);
  if (it == retained.end()) return retained.size() - 1;
  if (*it == full_idx || it == retained.begin()) {
    return static_cast<std::size_t>(it - retained.begin());
  }
  const auto prev = it - 1;
  if ((full_idx - *prev) <= (*it - full_idx)) {
    return static_cast<std::size_t>(prev - retained.begin());
  }
  return static_cast<std::size_t>(it - retained.begin());
}

double SafeArcLengthAt(std::span<const double> s_values,
                       std::size_t index) noexcept {
  if (s_values.empty()) return 0.0;
  return s_values[std::min(index, s_values.size() - 1)];
}

MpccDriveParams BuildDriveParamsForRollout(const WorkspaceState& state,
                                           const SwerveDynamicModel& model,
                                           double cmd_dt_s) noexcept {
  MpccDriveParams params{};
  if (state.auto_drive_limits) {
    const AutoDriveLimits& lim = *state.auto_drive_limits;
    params.max_linear_mps = lim.max_linear_mps;
    params.max_linear_accel_mps2 = lim.path_max_linear_accel_mps2;
    params.max_angular_radps = lim.max_angular_radps;
    params.max_angular_accel_radps2 = lim.max_angular_accel_radps2;
    params.position_tolerance_m = lim.position_tolerance_m;
    params.yaw_tolerance_rad = lim.yaw_tolerance_rad;
    params.delay_compensation_s = lim.delay_compensation_s;
    params.velocity_lag_compensation_s = lim.velocity_lag_compensation_s;
  } else {
    const double v_max = model.max_linear_speed_mps();
    const double w_max = model.max_angular_speed_radps();
    params.max_linear_mps =
        std::isfinite(v_max) && v_max > kMinFallbackLinearMps
            ? v_max
            : kMinFallbackLinearMps;
    double accel = kDefaultFallbackAccelMps2;
    if (std::isfinite(model.traction_coefficient) &&
        model.traction_coefficient > 0.0) {
      accel = model.traction_coefficient * model.traction_margin * kGravityMps2;
    }
    params.max_linear_accel_mps2 =
        std::clamp(accel, kMinFallbackAccelMps2, kMaxFallbackAccelMps2);
    params.max_angular_radps =
        std::isfinite(w_max) && w_max > kMinFallbackAngularRadps
            ? w_max
            : kMinFallbackAngularRadps;
    params.max_angular_accel_radps2 =
        std::clamp(params.max_angular_radps * kFallbackAngAccelRatio,
                   kMinFallbackAngAccelRadps2, kMaxFallbackAngAccelRadps2);
  }
  params.control_period_s = cmd_dt_s;
  params.dynamics = model;
  return params;
}

bool ReadBoundedDouble(const json& obj, const char* key, double min_val,
                       double max_val, double& out, std::string& error_out) {
  const auto it = obj.find(key);
  if (it == obj.end() || it->is_null()) return true;
  if (!it->is_number()) {
    error_out = std::string("'") + key + "' must be a finite number";
    return false;
  }
  const double v = it->get<double>();
  if (!(std::isfinite(v) && v >= min_val && v <= max_val)) {
    error_out = std::string("'") + key + "' must be finite in [" +
                FormatFixed(min_val, 3) + ", " + FormatFixed(max_val, 3) + "]";
    return false;
  }
  out = v;
  return true;
}

MpccRolloutResult RunRollout(const WorkspaceState& state,
                             const SpatialPath& path,
                             const SwerveDynamicModel& model,
                             const RolloutRequestParams& params) {
  const MpccConfig config = BuildMpccConfig(
      BuildDriveParamsForRollout(state, model, params.cmd_dt_s));
  MpccRolloutOptions opts{};
  opts.cmd_dt_s = params.cmd_dt_s;
  opts.max_ticks = params.max_ticks;
  opts.delay_s = params.delay_s;
  opts.velocity_lag_s = params.velocity_lag_s;
  return RolloutMpcc(path, config, opts);
}

json AllianceCheckSummary(const FootprintClearanceEvaluation& eval) {
  return {
      {"min_clearance_m", eval.min_clearance_m},
      {"collided", eval.collided},
      {"below_margin", eval.below_margin},
      {"structure_name", eval.structure_name},
  };
}

}  // namespace

bool ParseOptionalClearanceMargin(const json& req, double& margin_out,
                                  std::string& error_out) {
  margin_out = kDefaultFootprintClearanceMarginM;
  return ReadBoundedDouble(req, "clearance_margin_m", 0.0, kMaxClearanceMarginM,
                           margin_out, error_out);
}

bool ParseRolloutParams(const WorkspaceState& state, const json& obj,
                        RolloutRequestParams& out, std::string& error_out) {
  out = RolloutRequestParams{};
  out.cmd_dt_s = state.auto_drive_limits
                     ? state.auto_drive_limits->period_s
                     : frc::trajectory::kDefaultRolloutCmdDtS;
  if (!ReadBoundedDouble(obj, "delay_s", 0.0,
                         frc::trajectory::kMaxRolloutDelayS, out.delay_s,
                         error_out) ||
      !ReadBoundedDouble(obj, "velocity_lag_s", 0.0,
                         frc::trajectory::kMaxRolloutVelocityLagS,
                         out.velocity_lag_s, error_out) ||
      !ReadBoundedDouble(obj, "cmd_dt_s", kMinRolloutCmdDtS, kMaxRolloutCmdDtS,
                         out.cmd_dt_s, error_out)) {
    return false;
  }
  if (const auto it = obj.find("max_ticks");
      it != obj.end() && !it->is_null()) {
    std::int64_t ticks_i64 = 0;
    if (it->is_number_integer()) {
      ticks_i64 = it->get<std::int64_t>();
    } else if (it->is_number_float()) {
      const double v = it->get<double>();
      if (!std::isfinite(v) || std::floor(v) != v ||
          v < static_cast<double>(kMinApiRolloutMaxTicks) ||
          v > static_cast<double>(kMaxApiRolloutMaxTicks)) {
        error_out = "'max_ticks' must be an integer in [" +
                    std::to_string(kMinApiRolloutMaxTicks) + ", " +
                    std::to_string(kMaxApiRolloutMaxTicks) + "]";
        return false;
      }
      ticks_i64 = static_cast<std::int64_t>(v);
    } else {
      error_out = "'max_ticks' must be an integer in [" +
                  std::to_string(kMinApiRolloutMaxTicks) + ", " +
                  std::to_string(kMaxApiRolloutMaxTicks) + "]";
      return false;
    }
    if (ticks_i64 < kMinApiRolloutMaxTicks ||
        ticks_i64 > kMaxApiRolloutMaxTicks) {
      error_out = "'max_ticks' must be an integer in [" +
                  std::to_string(kMinApiRolloutMaxTicks) + ", " +
                  std::to_string(kMaxApiRolloutMaxTicks) + "]";
      return false;
    }
    out.max_ticks = static_cast<int>(ticks_i64);
  }
  return true;
}

DualAllianceClearance EvaluatePathWallClearance(const SpatialPath& blue_path,
                                                const SpatialPath& red_path,
                                                bool active_is_red,
                                                const RobotFootprint& footprint,
                                                const FieldConfig& field_config,
                                                double margin_m) {
  const RectangularFootprint rect = ToRectangularFootprint(footprint);
  const std::vector<FootprintPose2d> blue_poses = ExtractPathPoses(blue_path);
  const std::vector<FootprintPose2d> red_poses = ExtractPathPoses(red_path);
  return DualAllianceClearance{
      .blue =
          EvaluateFootprintClearance(blue_poses, rect, field_config, margin_m),
      .red =
          EvaluateFootprintClearance(red_poses, rect, field_config, margin_m),
      .active_is_red = active_is_red,
      .margin_m = margin_m,
  };
}

std::vector<std::size_t> SelectRetainedIndices(
    std::size_t total_count, std::size_t max_count,
    const FootprintClearanceEvaluation* clearance) {
  std::vector<std::size_t> out;
  if (total_count == 0) return out;
  if (max_count < 2 || total_count <= max_count) {
    out.resize(total_count);
    for (std::size_t i = 0; i < total_count; ++i) out[i] = i;
    return out;
  }

  std::set<std::size_t> chosen;
  chosen.insert(0);
  chosen.insert(total_count - 1);
  if (clearance != nullptr) {
    if (clearance->worst_sample_index < total_count) {
      chosen.insert(clearance->worst_sample_index);
    }
    const std::size_t priority_cap =
        std::min(kMaxPrioritySpanIndices, max_count / kPriorityBudgetDivisor);
    for (const FootprintClearanceSpan& span : clearance->low_clearance_spans) {
      if (chosen.size() >= priority_cap) break;
      if (span.worst_sample_index < total_count) {
        chosen.insert(span.worst_sample_index);
      }
      if (chosen.size() < priority_cap && span.start_index < total_count) {
        chosen.insert(span.start_index);
      }
      if (chosen.size() < priority_cap && span.end_index < total_count) {
        chosen.insert(span.end_index);
      }
    }
  }

  const std::size_t uniform_budget =
      max_count > chosen.size() ? (max_count - chosen.size()) : 0;
  if (uniform_budget > 0) {
    const std::size_t denom = uniform_budget > 1 ? (uniform_budget - 1) : 1;
    for (std::size_t k = 0; k < uniform_budget; ++k) {
      const std::size_t idx = (k * (total_count - 1)) / denom;
      chosen.insert(idx);
    }
  }

  out.assign(chosen.begin(), chosen.end());
  return out;
}

json WallClearanceToJson(const DualAllianceClearance& clearance,
                         std::span<const std::size_t> retained_indices) {
  const FootprintClearanceEvaluation& active = clearance.active();
  json jspans = json::array();
  for (const FootprintClearanceSpan& span : active.low_clearance_spans) {
    const std::size_t mapped_worst =
        MapToRetainedIndex(retained_indices, span.worst_sample_index);
    const std::size_t mapped_start = std::min(
        mapped_worst, MapToRetainedIndex(retained_indices, span.start_index));
    const std::size_t mapped_end = std::max(
        mapped_worst, MapToRetainedIndex(retained_indices, span.end_index));
    jspans.push_back({
        {"start_index", mapped_start},
        {"end_index", mapped_end},
        {"min_clearance_m", span.min_clearance_m},
        {"collided", span.collided},
        {"worst_sample_index", mapped_worst},
        {"structure_name", span.structure_name},
    });
  }

  return {
      {"min_clearance_m", active.min_clearance_m},
      {"collided", active.collided},
      {"below_margin", active.below_margin},
      {"margin_m", clearance.margin_m},
      {"structure_name", active.structure_name},
      {"worst_sample_index",
       MapToRetainedIndex(retained_indices, active.worst_sample_index)},
      {"worst_pose",
       {
           {"x_m", active.worst_pose.x_m},
           {"y_m", active.worst_pose.y_m},
           {"yaw_rad", active.worst_pose.yaw_rad},
       }},
      {"low_clearance_spans", std::move(jspans)},
      {"alliance_checks",
       {
           {"blue", AllianceCheckSummary(clearance.blue)},
           {"red", AllianceCheckSummary(clearance.red)},
       }},
  };
}

void AppendWallClearanceWarnings(const DualAllianceClearance& clearance,
                                 std::span<const double> active_s_m,
                                 std::span<const double> opposite_s_m,
                                 std::string_view collision_kind,
                                 std::string_view low_clearance_kind,
                                 std::string_view label_prefix,
                                 json& out_warnings) {
  const std::string_view active_name = clearance.active_is_red ? "red" : "blue";
  const std::string_view opposite_name =
      clearance.active_is_red ? "blue" : "red";

  const auto emit = [&](const FootprintClearanceEvaluation& eval,
                        std::span<const double> s_values,
                        std::string_view alliance_name, bool is_opposite) {
    if (!eval.collided && !eval.below_margin) return;
    const double s_m = SafeArcLengthAt(s_values, eval.worst_sample_index);
    const std::string prefix =
        is_opposite ? ("Opposite alliance (" + std::string(alliance_name) +
                       ") " + std::string(label_prefix))
                    : std::string(label_prefix);
    json w = {
        {"kind",
         std::string(eval.collided ? collision_kind : low_clearance_kind)},
        {"s_m", s_m},
        {"clearance_m", eval.min_clearance_m},
        {"structure_name", eval.structure_name},
        {"alliance", std::string(alliance_name)},
        {"message",
         eval.collided
             ? (prefix + " collides with \"" + eval.structure_name +
                "\" (clearance " +
                FormatFixed(eval.min_clearance_m, kClearanceMessageDecimals) +
                " m)")
             : (prefix + " clearance to \"" + eval.structure_name + "\" is " +
                FormatFixed(eval.min_clearance_m, kClearanceMessageDecimals) +
                " m (< " +
                FormatFixed(clearance.margin_m, kMarginMessageDecimals) +
                " m margin)")},
    };
    if (is_opposite) w["opposite_alliance"] = true;
    out_warnings.push_back(std::move(w));
  };

  emit(clearance.active(), active_s_m, active_name, /*is_opposite=*/false);
  emit(clearance.opposite(), opposite_s_m, opposite_name, /*is_opposite=*/true);
}

json ExecuteRolloutToJson(const WorkspaceState& state,
                          const SpatialPath& active_path, bool active_is_red,
                          AllianceFlip flip, const SwerveDynamicModel& model,
                          const RobotFootprint& footprint,
                          double clearance_margin_m,
                          const RolloutRequestParams& params) {
  const MpccRolloutResult rollout =
      RunRollout(state, active_path, model, params);

  const std::size_t n = rollout.samples.size();
  std::vector<FootprintPose2d> active_poses;
  std::vector<FootprintPose2d> opposite_poses;
  std::vector<double> progress_s;
  active_poses.reserve(n);
  opposite_poses.reserve(n);
  progress_s.reserve(n);
  for (const MpccRolloutSample& s : rollout.samples) {
    active_poses.push_back(FootprintPose2d{
        .x_m = s.x_m,
        .y_m = s.y_m,
        .yaw_rad = s.heading_rad,
    });
    const SE2<double> flipped =
        Flip(SE2<double>(s.heading_rad, SE2<double>::Vector2(s.x_m, s.y_m)),
             flip, state.field);
    opposite_poses.push_back(FootprintPose2d{
        .x_m = flipped.translation().x(),
        .y_m = flipped.translation().y(),
        .yaw_rad = flipped.angle(),
    });
    progress_s.push_back(s.progress_s_m);
  }

  const RectangularFootprint rect = ToRectangularFootprint(footprint);
  FootprintClearanceEvaluation active_clear = EvaluateFootprintClearance(
      active_poses, rect, state.field_config, clearance_margin_m);
  FootprintClearanceEvaluation opposite_clear = EvaluateFootprintClearance(
      opposite_poses, rect, state.field_config, clearance_margin_m);
  DualAllianceClearance dual{
      .blue =
          active_is_red ? std::move(opposite_clear) : std::move(active_clear),
      .red =
          active_is_red ? std::move(active_clear) : std::move(opposite_clear),
      .active_is_red = active_is_red,
      .margin_m = clearance_margin_m,
  };

  const FootprintClearanceEvaluation& active_eval = dual.active();
  const std::vector<std::size_t> retained =
      SelectRetainedIndices(n, kMaxRolloutSamples, &active_eval);

  json jsamples = json::array();
  for (const std::size_t idx : retained) {
    const MpccRolloutSample& s = rollout.samples[idx];
    const FootprintClearanceSample& cs = active_eval.samples[idx];
    jsamples.push_back({
        {"t_s", s.t_s},
        {"x_m", s.x_m},
        {"y_m", s.y_m},
        {"heading_rad", s.heading_rad},
        {"vx_mps", s.vx_mps},
        {"vy_mps", s.vy_mps},
        {"omega_radps", s.omega_radps},
        {"progress_s_m", s.progress_s_m},
        {"contour_error_m", s.contour_error_m},
        {"heading_error_rad", s.heading_error_rad},
        {"clearance_m", cs.clearance_m},
        {"collided", cs.collided},
        {"below_margin", cs.below_margin},
    });
  }

  json jwarnings = json::array();
  const double end_s_m = progress_s.empty() ? 0.0 : progress_s.back();
  if (!rollout.finished) {
    jwarnings.push_back({
        {"kind", "rollout_did_not_finish"},
        {"s_m", end_s_m},
        {"message",
         "MPCC rollout did not finish within " + std::to_string(rollout.ticks) +
             " ticks (" +
             FormatFixed(rollout.duration_s, kMarginMessageDecimals) +
             " s; final pos err " +
             FormatFixed(rollout.final_pos_err_m, kMarginMessageDecimals) +
             " m)"},
    });
  }
  if (rollout.any_fallback) {
    jwarnings.push_back({
        {"kind", "rollout_used_fallback"},
        {"s_m", end_s_m},
        {"message",
         "MPCC rollout triggered deterministic fallback solver during "
         "closed-loop preview"},
    });
  }
  AppendWallClearanceWarnings(
      dual, progress_s, progress_s, "rollout_wall_collision",
      "rollout_wall_low_clearance", "MPCC rollout bumper", jwarnings);

  return {
      {"ok", true},
      {"duration_s", rollout.duration_s},
      {"finished", rollout.finished},
      {"any_fallback", rollout.any_fallback},
      {"ticks", rollout.ticks},
      {"max_abs_contour_m", rollout.max_abs_contour_m},
      {"max_abs_heading_error_rad", rollout.max_abs_heading_error_rad},
      {"max_linear_speed_mps", rollout.max_linear_speed_mps},
      {"final_pos_err_m", rollout.final_pos_err_m},
      {"final_yaw_err_rad", rollout.final_yaw_err_rad},
      {"delay_s", params.delay_s},
      {"velocity_lag_s", params.velocity_lag_s},
      {"lag_is_assumption", true},
      {"samples", std::move(jsamples)},
      {"wall_clearance", WallClearanceToJson(dual, retained)},
      {"warnings", std::move(jwarnings)},
  };
}

DrivePrediction PredictDrive(const WorkspaceState& state,
                             const SpatialPath& path,
                             const SwerveDynamicModel& model,
                             const RolloutRequestParams& params,
                             const std::string& key,
                             DrivePredictionCache& cache) {
  if (const auto it = cache.find(key); it != cache.end()) return it->second;
  const MpccRolloutResult rollout = RunRollout(state, path, model, params);
  // Every edit adds an entry. Starting over costs one run per path in use.
  if (cache.size() >= kMaxDrivePredictions) cache.clear();
  const DrivePrediction prediction{.duration_s = rollout.duration_s,
                                   .finished = rollout.finished};
  cache.emplace(key, prediction);
  return prediction;
}

Response RolloutPathRequest(const WorkspaceState& state,
                            std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("spec")) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "expected JSON object with 'spec'"}});
  }

  const auto parsed = UiJsonToSpec(req["spec"], "rollout");
  if (!parsed.ok()) {
    return JsonResponse(kHttpStatusBadRequest,
                        {{"ok", false}, {"error", parsed.error}});
  }

  std::string alliance;
  AllianceFlip flip = AllianceFlip::kRotate;
  std::string flip_str;
  std::string err;
  if (!ParseAllianceAndFlip(req, alliance, flip, flip_str, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  SwerveDynamicModel model;
  if (!ApplyDynamicsOverride(state.dynamics, req, model, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  RobotFootprint footprint;
  if (!ApplyFootprintOverride(state.robot_footprint, req, footprint, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  double clearance_margin_m = kDefaultFootprintClearanceMarginM;
  if (!ParseOptionalClearanceMargin(req, clearance_margin_m, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  RolloutRequestParams params;
  if (!ParseRolloutParams(state, req, params, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  try {
    const bool active_is_red = (alliance == "red");
    SpatialPath path =
        SpatialPath::FromSpec(CapToAutoLimits(state, parsed.spec));
    if (active_is_red) path = path.flipped(flip, state.field);
    json payload = ExecuteRolloutToJson(state, path, active_is_red, flip, model,
                                        footprint, clearance_margin_m, params);
    return JsonResponse(kHttpStatusOk, std::move(payload));
  } catch (const std::exception& e) {
    return JsonResponse(kHttpStatusBadRequest,
                        {{"ok", false}, {"error", e.what()}});
  }
}

}  // namespace studio::auto_builder::internal
