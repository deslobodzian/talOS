#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_eval.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_rollout.h"
#include "talOS/geometry/se2.h"

namespace studio::auto_builder::internal {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::EvaluateSpatialPath;
using frc::trajectory::Flip;
using frc::trajectory::kStraightLineSamples;
using frc::trajectory::MakeStraightLine;
using frc::trajectory::ParseChoreo;
using frc::trajectory::ParseRoutineStep;
using frc::trajectory::RoutineStep;
using frc::trajectory::RoutineStepKind;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialPathEvaluation;
using frc::trajectory::SpatialPathSpec;
using frc::trajectory::StraightLineLimits;
using frc::trajectory::SwerveDynamicModel;
using frc::trajectory::Trajectory;
using frc::trajectory::TrajectorySample;
using nlohmann::json;
using talos::geometry::SE2;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr std::size_t kMaxRoutineSegmentSamples = 400;
constexpr double kPoseDiscontinuityThreshold_m = 0.25;
constexpr double kGravity_mps2 = 9.80665;
constexpr double kMinStraightLinear_mps = 0.5;
constexpr double kMinStraightAccel_mps2 = 0.5;
constexpr double kMaxStraightAccel_mps2 = 6.0;
constexpr double kDefaultStraightAccel_mps2 = 3.5;
constexpr double kMinStraightAngular_radps = 0.5;
constexpr double kMinStraightAngAccel_radps2 = 1.0;
constexpr double kMaxStraightAngAccel_radps2 = 20.0;
constexpr double kAngAccelSpeedRatio = 2.0;
constexpr double kStraightLineSampleDt_s = 0.05;
constexpr std::size_t kMaxStraightSamples = 200;

SE2<double> MakePose(double x_m, double y_m, double yaw_rad) {
  return SE2<double>(yaw_rad, SE2<double>::Vector2(x_m, y_m));
}

json PoseToJson(const SE2<double>& p) {
  return {
      {"x_m", p.translation().x()},
      {"y_m", p.translation().y()},
      {"yaw_rad", p.angle()},
  };
}

StraightLineLimits DeriveStraightLineLimits(const SwerveDynamicModel& model) {
  StraightLineLimits limits;
  const double v_max = model.max_linear_speed_mps();
  const double w_max = model.max_angular_speed_radps();
  limits.max_linear_mps = std::isfinite(v_max) && v_max > kMinStraightLinear_mps
                              ? v_max
                              : kMinStraightLinear_mps;
  double accel = kDefaultStraightAccel_mps2;
  if (std::isfinite(model.traction_coefficient) &&
      model.traction_coefficient > 0.0) {
    accel = model.traction_coefficient * model.traction_margin * kGravity_mps2;
  }
  limits.max_linear_accel_mps2 =
      std::clamp(accel, kMinStraightAccel_mps2, kMaxStraightAccel_mps2);
  limits.max_angular_radps =
      std::isfinite(w_max) && w_max > kMinStraightAngular_radps
          ? w_max
          : kMinStraightAngular_radps;
  limits.max_angular_accel_radps2 =
      std::clamp(limits.max_angular_radps * kAngAccelSpeedRatio,
                 kMinStraightAngAccel_radps2, kMaxStraightAngAccel_radps2);
  return limits;
}

std::string_view StepKindName(RoutineStepKind kind) noexcept {
  switch (kind) {
    case RoutineStepKind::kMpcc:
      return "mpcc";
    case RoutineStepKind::kFollow:
      return "follow";
    case RoutineStepKind::kDriveTo:
      return "drive_to";
    case RoutineStepKind::kWait:
      return "wait";
    case RoutineStepKind::kDo:
      return "do";
    case RoutineStepKind::kStart:
      return "start";
    case RoutineStepKind::kStop:
      return "stop";
    case RoutineStepKind::kParallel:
      return "parallel";
    case RoutineStepKind::kDeadline:
      return "deadline";
    case RoutineStepKind::kRace:
      return "race";
  }
  return "unknown";
}

bool IsMotionKind(RoutineStepKind kind) noexcept {
  return kind == RoutineStepKind::kMpcc || kind == RoutineStepKind::kFollow ||
         kind == RoutineStepKind::kDriveTo;
}

void CollectReferencedPathNames(const RoutineStep& step,
                                std::set<std::string, std::less<>>& out) {
  if (step.kind == RoutineStepKind::kMpcc ||
      step.kind == RoutineStepKind::kFollow) {
    out.insert(step.target);
    return;
  }
  if (step.kind == RoutineStepKind::kParallel ||
      step.kind == RoutineStepKind::kDeadline ||
      step.kind == RoutineStepKind::kRace) {
    for (const RoutineStep& br : step.branches) {
      CollectReferencedPathNames(br, out);
    }
  }
}

struct LeafEvalOutcome {
  double duration_s = 0.0;
  // The duration came from running the MPCC controller, not from the plan.
  bool predicted = false;
  bool estimated = false;
  bool is_motion = false;
  std::optional<SE2<double>> end_pose;
};

struct RoutineEvalContext {
  const WorkspaceState& state;
  const SwerveDynamicModel& model;
  const RobotFootprint& footprint;
  const StraightLineLimits& straight_limits;
  const std::map<std::string, SpatialPathSpec>& path_overrides;
  bool alliance_red = false;
  AllianceFlip flip = AllianceFlip::kRotate;
  json& segments;
  json& discontinuities;
  json& warnings;
  // Set to time each `mpcc` drive by prediction instead of by plan.
  const RolloutRequestParams* prediction_params = nullptr;
  std::string prediction_key_prefix;
  DrivePredictionCache& predictions;
};

const SpatialPathSpec* FindSpatialSpec(const RoutineEvalContext& ctx,
                                       std::string_view name) {
  if (const auto it = ctx.path_overrides.find(std::string(name));
      it != ctx.path_overrides.end()) {
    return &it->second;
  }
  for (const LoadedPath& lp : ctx.state.paths) {
    if (lp.name == name) return &lp.spec;
  }
  return nullptr;
}

void CheckDiscontinuity(const RoutineEvalContext& ctx, std::size_t step_index,
                        std::string_view path_name,
                        const std::optional<SE2<double>>& prior_pose,
                        const SE2<double>& start_pose) {
  if (!prior_pose.has_value()) return;
  const double dx =
      start_pose.translation().x() - prior_pose->translation().x();
  const double dy =
      start_pose.translation().y() - prior_pose->translation().y();
  const double gap_m = std::hypot(dx, dy);
  if (gap_m > kPoseDiscontinuityThreshold_m) {
    ctx.discontinuities.push_back({
        {"step_index", step_index},
        {"path_name", path_name},
        {"gap_m", gap_m},
        {"from_pose", PoseToJson(*prior_pose)},
        {"to_pose", PoseToJson(start_pose)},
        {"message", "Step " + std::to_string(step_index + 1) + " (" +
                        std::string(path_name) + ") starts " +
                        FormatFixed(gap_m, 2) + " m from prior end pose"},
    });
  }
}

LeafEvalOutcome EvaluateTrajectorySegment(
    const RoutineEvalContext& ctx, std::size_t step_index,
    std::string_view kind_str, std::string_view target_name,
    const Trajectory& traj, double t_start_s,
    const std::optional<SE2<double>>& prior_pose) {
  LeafEvalOutcome out;
  out.is_motion = true;
  if (traj.empty()) {
    out.estimated = true;
    return out;
  }
  const Trajectory active =
      ctx.alliance_red ? traj.flipped(ctx.flip, ctx.state.field) : traj;
  CheckDiscontinuity(ctx, step_index, target_name, prior_pose,
                     active.initial_pose());

  const double dur_s = active.total_time_s();
  const std::size_t steps =
      dur_s > 0.0
          ? std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(
                                        dur_s / kStraightLineSampleDt_s)),
                                    1, kMaxStraightSamples)
          : 0;
  json jsamples = json::array();
  double accum_s_m = 0.0;
  TrajectorySample prev = active.sample(0.0);
  for (std::size_t i = 0; i <= steps; ++i) {
    const double t =
        (steps == 0)
            ? 0.0
            : (dur_s * static_cast<double>(i) / static_cast<double>(steps));
    const TrajectorySample cur = active.sample(t);
    if (i > 0) {
      accum_s_m += std::hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
    }
    const double speed = std::hypot(cur.vx_mps, cur.vy_mps);
    const double accel = std::hypot(cur.ax_mps2, cur.ay_mps2);
    jsamples.push_back({
        {"s_m", accum_s_m},
        {"t_s", t},
        {"routine_t_s", t_start_s + t},
        {"x_m", cur.x_m},
        {"y_m", cur.y_m},
        {"heading_rad", cur.heading_rad},
        {"curvature_radpm", 0.0},
        {"speed_mps", speed},
        {"speed_limit_mps", speed},
        {"accel_mps2", accel},
        {"omega_radps", cur.omega_radps},
        {"wheel_grip", {0.0, 0.0, 0.0, 0.0}},
        {"voltage_v", ctx.model.resting_supply_voltage_v()},
    });
    prev = cur;
  }

  ctx.segments.push_back({
      {"step_index", step_index},
      {"kind", kind_str},
      {"target", target_name},
      {"t_start_s", t_start_s},
      {"t_end_s", t_start_s + dur_s},
      {"duration_s", dur_s},
      {"total_length_m", accum_s_m},
      {"samples", std::move(jsamples)},
      {"markers", json::array()},
  });
  out.duration_s = dur_s;
  out.end_pose = active.final_pose();
  return out;
}

LeafEvalOutcome EvaluateLeafStep(const RoutineEvalContext& ctx,
                                 const RoutineStep& step,
                                 std::size_t step_index, double t_start_s,
                                 const std::optional<SE2<double>>& prior_pose) {
  LeafEvalOutcome out;
  out.is_motion = IsMotionKind(step.kind);

  switch (step.kind) {
    case RoutineStepKind::kMpcc:
    case RoutineStepKind::kFollow: {
      if (const SpatialPathSpec* spec = FindSpatialSpec(ctx, step.target)) {
        SpatialPath path =
            SpatialPath::FromSpec(CapToAutoLimits(ctx.state, *spec));
        if (ctx.alliance_red) path = path.flipped(ctx.flip, ctx.state.field);
        CheckDiscontinuity(ctx, step_index, step.target, prior_pose,
                           path.initial_pose());
        SpatialPathEvaluation eval = EvaluateSpatialPath(path, ctx.model);
        EvaluateFootprintObstacles(path, ctx.footprint, eval);
        AppendPathEvalWarnings(path, eval, ctx.footprint, step_index,
                               /*include_budget_warning=*/false,
                               ctx.state.autonomous_period_s, ctx.warnings);
        json jmarkers = json::array();
        for (const auto& m : eval.markers) {
          jmarkers.push_back({
              {"name", m.name},
              {"s_m", m.s_m},
              {"t_s", m.t_s},
              {"routine_t_s", t_start_s + m.t_s},
              {"x_m", m.x_m},
              {"y_m", m.y_m},
              {"action", m.action},
          });
        }
        ctx.segments.push_back({
            {"step_index", step_index},
            {"kind", StepKindName(step.kind)},
            {"target", step.target},
            {"t_start_s", t_start_s},
            {"t_end_s", t_start_s + eval.duration_s},
            {"duration_s", eval.duration_s},
            {"total_length_m", eval.total_length_m},
            {"samples",
             SubsampleEvalSamples(eval.samples, kMaxRoutineSegmentSamples,
                                  t_start_s, path.samples())},
            {"markers", std::move(jmarkers)},
        });
        out.duration_s = eval.duration_s;
        out.end_pose = path.final_pose();
        if (step.kind == RoutineStepKind::kMpcc &&
            ctx.prediction_params != nullptr) {
          const DrivePrediction drive = PredictDrive(
              ctx.state, path, ctx.model, *ctx.prediction_params,
              ctx.prediction_key_prefix + SpecToUiJson(*spec).dump(),
              ctx.predictions);
          if (drive.finished) {
            out.duration_s = drive.duration_s;
            out.predicted = true;
          } else {
            // Where the run gave up says nothing about the time, so the plan
            // stands in for it.
            out.estimated = true;
            ctx.warnings.push_back({
                {"step_index", step_index},
                {"kind", "drive_did_not_finish"},
                {"message", "The controller is predicted not to finish \"" +
                                step.target + "\"; its planned time is used"},
            });
          }
        }
        return out;
      }
      if (step.kind == RoutineStepKind::kFollow) {
        if (const auto it = ctx.state.config_trajectory_files.find(step.target);
            it != ctx.state.config_trajectory_files.end()) {
          const std::string text = ReadWholeFile(it->second);
          const auto loaded = ParseChoreo(text, step.target, ctx.state.field);
          if (loaded.ok()) {
            Trajectory traj = loaded.trajectory;
            if (step.split_index) {
              if (*step.split_index < traj.split_count()) {
                traj = traj.split(*step.split_index);
              } else {
                ctx.warnings.push_back({
                    {"step_index", step_index},
                    {"kind", "invalid_split"},
                    {"message",
                     "Split index " + std::to_string(*step.split_index) +
                         " out of range for \"" + step.target + "\""},
                });
                out.estimated = true;
                return out;
              }
            }
            return EvaluateTrajectorySegment(ctx, step_index, "follow",
                                             step.target, traj, t_start_s,
                                             prior_pose);
          }
        }
      }
      ctx.warnings.push_back({
          {"step_index", step_index},
          {"kind", "missing_path"},
          {"message", "Path/trajectory \"" + step.target + "\" not found"},
      });
      out.estimated = true;
      return out;
    }
    case RoutineStepKind::kDriveTo: {
      const LoadedPose* target_pose = nullptr;
      for (const LoadedPose& p : ctx.state.poses) {
        if (p.name == step.target) {
          target_pose = &p;
          break;
        }
      }
      if (target_pose == nullptr) {
        ctx.warnings.push_back({
            {"step_index", step_index},
            {"kind", "missing_pose"},
            {"message", "Named pose \"" + step.target + "\" not found"},
        });
        out.estimated = true;
        return out;
      }
      SE2<double> dest =
          MakePose(target_pose->x_m, target_pose->y_m, target_pose->yaw_rad);
      if (ctx.alliance_red) dest = Flip(dest, ctx.flip, ctx.state.field);
      const SE2<double> origin = prior_pose.value_or(dest);
      if (!prior_pose.has_value()) {
        ctx.warnings.push_back({
            {"step_index", step_index},
            {"kind", "no_prior_pose"},
            {"message", "No start_pose or prior motion before drive_to \"" +
                            step.target + "\""},
        });
      }
      Trajectory line;
      line.reserve(kStraightLineSamples);
      const auto sl_res =
          MakeStraightLine(origin, dest, ctx.straight_limits, line);
      if (!sl_res) {
        ctx.warnings.push_back({
            {"step_index", step_index},
            {"kind", "straight_line_error"},
            {"message", std::string("drive_to failed: ") +
                            frc::trajectory::ToString(sl_res.error)},
        });
        out.estimated = true;
        out.end_pose = dest;
        return out;
      }
      RoutineEvalContext no_flip_ctx = ctx;
      no_flip_ctx.alliance_red = false;
      return EvaluateTrajectorySegment(no_flip_ctx, step_index, "drive_to",
                                       step.target, line, t_start_s,
                                       prior_pose);
    }
    case RoutineStepKind::kWait:
      out.duration_s = step.wait_s;
      return out;
    case RoutineStepKind::kDo: {
      double est_s =
          (step.timeout_s && *step.timeout_s > 0.0) ? *step.timeout_s : 0.0;
      bool found = false;
      for (const LoadedAction& a : ctx.state.actions) {
        if (a.name == step.target) {
          found = true;
          if (est_s <= 0.0 && a.default_timeout_s &&
              *a.default_timeout_s > 0.0) {
            est_s = *a.default_timeout_s;
          }
          break;
        }
      }
      if (!found) {
        ctx.warnings.push_back({
            {"step_index", step_index},
            {"kind", "unregistered_action"},
            {"message", "Action \"" + step.target + "\" is not registered"},
        });
      }
      out.duration_s = est_s;
      out.estimated = (est_s <= 0.0);
      return out;
    }
    case RoutineStepKind::kStart:
    case RoutineStepKind::kStop:
      return out;
    case RoutineStepKind::kParallel:
    case RoutineStepKind::kDeadline:
    case RoutineStepKind::kRace:
      break;
  }
  return out;
}

}  // namespace

Response EvaluateRoutineRequest(WorkspaceState& state, std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("steps") ||
      !req["steps"].is_array()) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "expected JSON object with 'steps' array"}});
  }

  std::string name;
  if (const auto nit = req.find("name"); nit != req.end() && !nit->is_null()) {
    if (!nit->is_string()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "'name' must be a string"}});
    }
    name = nit->get<std::string>();
  }

  std::vector<std::string> steps;
  for (const auto& s : req["steps"]) {
    if (!s.is_string()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "all 'steps' entries must be strings"}});
    }
    steps.push_back(s.get<std::string>());
  }

  std::string alliance;
  AllianceFlip flip = AllianceFlip::kRotate;
  std::string flip_str;
  std::string err;
  if (!ParseAllianceAndFlip(req, alliance, flip, flip_str, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }
  const bool alliance_red = (alliance == "red");

  std::optional<SE2<double>> current_pose;
  if (const auto sp_it = req.find("start_pose");
      sp_it != req.end() && !sp_it->is_null()) {
    if (!sp_it->is_object() || !sp_it->contains("x_m") ||
        !sp_it->at("x_m").is_number() || !sp_it->contains("y_m") ||
        !sp_it->at("y_m").is_number() || !sp_it->contains("yaw_rad") ||
        !sp_it->at("yaw_rad").is_number()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"error",
            "start_pose must have finite numeric x_m, y_m, and yaw_rad"}});
    }
    const double sx = sp_it->at("x_m").get<double>();
    const double sy = sp_it->at("y_m").get<double>();
    const double syaw = sp_it->at("yaw_rad").get<double>();
    if (!(std::isfinite(sx) && std::isfinite(sy) && std::isfinite(syaw))) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "start_pose coordinates must be finite"}});
    }
    SE2<double> start = MakePose(sx, sy, syaw);
    if (alliance_red) start = Flip(start, flip, state.field);
    current_pose = start;
  }

  SwerveDynamicModel model;
  if (!ApplyDynamicsOverride(state.dynamics, req, model, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  RobotFootprint footprint;
  if (!ApplyFootprintOverride(state.robot_footprint, req, footprint, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  std::optional<RolloutRequestParams> prediction_params;
  std::string prediction_key_prefix;
  if (const auto it = req.find("predict_drives");
      it != req.end() && !it->is_null()) {
    if (!it->is_object()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "predict_drives must be an object"}});
    }
    if (!ParseRolloutParams(state, *it, prediction_params.emplace(), err)) {
      return JsonResponse(kHttpStatusBadRequest,
                          {{"ok", false}, {"error", err}});
    }
    prediction_key_prefix =
        json{alliance, flip_str, *it, req.value("dynamics_override", json())}
            .dump();
  }

  const auto po_it = req.find("path_overrides");
  const bool has_path_overrides = po_it != req.end() && !po_it->is_null();
  if (has_path_overrides && !po_it->is_object()) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "path_overrides must be an object"}});
  }

  // Parse steps first so only path_overrides actually referenced by this
  // routine are parsed and validated; unrelated in-progress/invalid paths in
  // the workspace must not fail an otherwise valid routine evaluation.
  std::vector<RoutineStep> parsed_steps;
  parsed_steps.reserve(steps.size());
  std::set<std::string, std::less<>> referenced_paths;
  for (std::size_t i = 0; i < steps.size(); ++i) {
    const auto parsed = ParseRoutineStep(steps[i]);
    if (!parsed.ok()) {
      return JsonResponse(
          kHttpStatusOk,
          {{"ok", false},
           {"step_index", i},
           {"error", "step " + std::to_string(i) + ": " + parsed.error}});
    }
    CollectReferencedPathNames(*parsed.step, referenced_paths);
    parsed_steps.push_back(*parsed.step);
  }

  std::map<std::string, SpatialPathSpec> path_overrides;
  if (has_path_overrides) {
    for (auto it = po_it->begin(); it != po_it->end(); ++it) {
      if (!referenced_paths.contains(it.key())) continue;
      const auto parsed = UiJsonToSpec(it.value(), it.key());
      if (!parsed.ok()) {
        return JsonResponse(kHttpStatusOk,
                            {{"ok", false}, {"error", parsed.error}});
      }
      path_overrides.emplace(it.key(), parsed.spec);
    }
  }

  const StraightLineLimits straight_limits =
      state.auto_drive_limits ? state.auto_drive_limits->straight_line()
                              : DeriveStraightLineLimits(model);
  json step_timings = json::array();
  json segments = json::array();
  json discontinuities = json::array();
  json warnings = json::array();
  RoutineEvalContext ctx{state,
                         model,
                         footprint,
                         straight_limits,
                         path_overrides,
                         alliance_red,
                         flip,
                         segments,
                         discontinuities,
                         warnings,
                         prediction_params ? &*prediction_params : nullptr,
                         std::move(prediction_key_prefix),
                         state.drive_predictions};

  double t_cursor_s = 0.0;
  try {
    for (std::size_t i = 0; i < parsed_steps.size(); ++i) {
      const RoutineStep& st = parsed_steps[i];
      if (st.kind == RoutineStepKind::kParallel ||
          st.kind == RoutineStepKind::kDeadline ||
          st.kind == RoutineStepKind::kRace) {
        std::size_t motion_count = 0;
        std::optional<SE2<double>> next_pose;
        json jbranches = json::array();
        std::vector<LeafEvalOutcome> branch_outcomes;
        branch_outcomes.reserve(st.branches.size());

        for (const RoutineStep& br : st.branches) {
          const LeafEvalOutcome br_out =
              EvaluateLeafStep(ctx, br, i, t_cursor_s, current_pose);
          if (br_out.is_motion) ++motion_count;
          if (br_out.end_pose) next_pose = br_out.end_pose;
          jbranches.push_back({
              {"kind", StepKindName(br.kind)},
              {"target", br.target},
              {"t_start_s", t_cursor_s},
              {"t_end_s", t_cursor_s + br_out.duration_s},
              {"duration_s", br_out.duration_s},
              {"estimated", br_out.estimated},
              {"predicted", br_out.predicted},
          });
          branch_outcomes.push_back(br_out);
        }
        if (motion_count > 1) {
          warnings.push_back({
              {"step_index", i},
              {"kind", "multiple_motion_branches"},
              {"message",
               "Compound step has multiple simultaneous motion branches"},
          });
        }

        double step_dur_s = 0.0;
        bool step_estimated = false;
        if (st.kind == RoutineStepKind::kParallel) {
          for (const LeafEvalOutcome& bo : branch_outcomes) {
            step_dur_s = std::max(step_dur_s, bo.duration_s);
            step_estimated = step_estimated || bo.estimated;
          }
        } else if (st.kind == RoutineStepKind::kDeadline) {
          step_dur_s = branch_outcomes.front().duration_s;
          step_estimated = branch_outcomes.front().estimated;
        } else {
          step_dur_s = branch_outcomes.front().duration_s;
          step_estimated = branch_outcomes.front().estimated;
          for (std::size_t bi = 1; bi < branch_outcomes.size(); ++bi) {
            if (branch_outcomes[bi].duration_s < step_dur_s) {
              step_dur_s = branch_outcomes[bi].duration_s;
              step_estimated = branch_outcomes[bi].estimated;
            }
          }
        }

        if (next_pose) current_pose = next_pose;
        step_timings.push_back({
            {"step_index", i},
            {"text", steps[i]},
            {"kind", StepKindName(st.kind)},
            {"target", ""},
            {"t_start_s", t_cursor_s},
            {"t_end_s", t_cursor_s + step_dur_s},
            {"duration_s", step_dur_s},
            {"estimated", step_estimated},
            {"branches", std::move(jbranches)},
        });
        t_cursor_s += step_dur_s;
      } else {
        const LeafEvalOutcome outcome =
            EvaluateLeafStep(ctx, st, i, t_cursor_s, current_pose);
        if (outcome.end_pose) current_pose = outcome.end_pose;
        step_timings.push_back({
            {"step_index", i},
            {"text", steps[i]},
            {"kind", StepKindName(st.kind)},
            {"target", st.target},
            {"t_start_s", t_cursor_s},
            {"t_end_s", t_cursor_s + outcome.duration_s},
            {"duration_s", outcome.duration_s},
            {"estimated", outcome.estimated},
            {"predicted", outcome.predicted},
        });
        t_cursor_s += outcome.duration_s;
      }
    }
  } catch (const std::exception& e) {
    return JsonResponse(kHttpStatusOk, {{"ok", false}, {"error", e.what()}});
  }

  const double budget_s = EffectiveAutonomousBudgetS(state.autonomous_period_s);
  if (t_cursor_s > budget_s) {
    warnings.push_back({
        {"step_index", -1},
        {"kind", "cycle_over_budget"},
        {"message", "Routine duration " + FormatFixed(t_cursor_s, 2) +
                        " s exceeds " + FormatFixed(budget_s, 2) +
                        " s autonomous period"},
    });
  }

  return JsonResponse(kHttpStatusOk,
                      {
                          {"ok", true},
                          {"name", name},
                          {"alliance", alliance},
                          {"flip", flip_str},
                          {"total_duration_s", t_cursor_s},
                          {"step_timings", std::move(step_timings)},
                          {"segments", std::move(segments)},
                          {"discontinuities", std::move(discontinuities)},
                          {"warnings", std::move(warnings)},
                      });
}

}  // namespace studio::auto_builder::internal
