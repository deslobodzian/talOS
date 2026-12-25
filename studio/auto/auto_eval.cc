#include "studio/auto/auto_eval.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/choreo.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_eval.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "frc/trajectory/trajectory.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_rollout.h"

namespace studio::auto_builder::internal {
namespace {

using frc::trajectory::AllianceFlip;
using frc::trajectory::CapSpatialPathSpec;
using frc::trajectory::EvaluateSpatialPath;
using frc::trajectory::ParseChoreo;
using frc::trajectory::ParseSpatialPathSpec;
using frc::trajectory::SerializeSpatialPathSpec;
using frc::trajectory::SpatialEvalSample;
using frc::trajectory::SpatialObstacle;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialPathEvaluation;
using frc::trajectory::SpatialPathSpec;
using frc::trajectory::SpatialSample;
using frc::trajectory::SpatialWaypointSpec;
using frc::trajectory::SpatialZoneSpec;
using frc::trajectory::SwerveDynamicModel;
using nlohmann::json;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr std::size_t kMaxPathEvalSamples = 1200;
constexpr double kSpeedClampEps_mps = 1e-3;
constexpr double kGripClampThreshold = 0.99;
constexpr double kPercentScale = 100.0;
constexpr double kDefaultChoreoSpacing_m = 1.0;
constexpr double kDefaultChoreoCorridor_m = 0.25;
constexpr double kDefaultFootprintDim_m = 0.88;
constexpr double kTau = 2.0 * std::numbers::pi;

json EvalSampleToJson(const SpatialEvalSample& s,
                      const SpatialSample* path_sample = nullptr,
                      std::optional<double> routine_t_s = std::nullopt) {
  json j = {
      {"s_m", s.s_m},
      {"t_s", s.t_s},
      {"x_m", s.x_m},
      {"y_m", s.y_m},
      {"heading_rad", s.heading_rad},
      {"curvature_radpm", s.curvature_radpm},
      {"speed_mps", s.speed_mps},
      {"speed_limit_mps", s.speed_limit_mps},
      {"accel_mps2", s.accel_mps2},
      {"omega_radps", s.omega_radps},
      {"wheel_grip",
       {s.wheel_grip[0], s.wheel_grip[1], s.wheel_grip[2], s.wheel_grip[3]}},
      {"module_angles_rad",
       {s.module_angles_rad[0], s.module_angles_rad[1], s.module_angles_rad[2],
        s.module_angles_rad[3]}},
      {"module_speeds_mps",
       {s.module_speeds_mps[0], s.module_speeds_mps[1], s.module_speeds_mps[2],
        s.module_speeds_mps[3]}},
      {"voltage_v", s.voltage_v},
  };
  if (path_sample != nullptr) {
    j["corridor_left_m"] = path_sample->corridor_left_m;
    j["corridor_right_m"] = path_sample->corridor_right_m;
  }
  if (routine_t_s) j["routine_t_s"] = *routine_t_s;
  return j;
}

double FindObstacleCollisionArcLength(const SpatialPath& path,
                                      std::size_t obs_idx,
                                      const RobotFootprint& footprint) {
  const std::span<const SpatialObstacle> obstacles = path.obstacles();
  const std::span<const SpatialSample> samples = path.samples();
  if (obs_idx >= obstacles.size() || samples.empty()) return 0.0;
  const SpatialObstacle& obs = obstacles[obs_idx];
  const double length_m =
      (std::isfinite(footprint.length_m) && footprint.length_m > 0.0)
          ? footprint.length_m
          : kDefaultFootprintDim_m;
  const double width_m =
      (std::isfinite(footprint.width_m) && footprint.width_m > 0.0)
          ? footprint.width_m
          : kDefaultFootprintDim_m;
  double best_clear_m = std::numeric_limits<double>::infinity();
  double best_s_m = 0.0;
  for (const SpatialSample& s : samples) {
    const double clear_m =
        OrientedBoxCircleClearanceM(s.x_m, s.y_m, s.heading_rad, length_m,
                                    width_m, obs.x_m, obs.y_m, obs.radius_m);
    if (clear_m < best_clear_m) {
      best_clear_m = clear_m;
      best_s_m = s.s_m;
    }
  }
  return best_s_m;
}

double FindPeakGripArcLength(const SpatialPathEvaluation& eval) {
  double best_grip = -1.0;
  double best_s_m = 0.0;
  for (const SpatialEvalSample& s : eval.samples) {
    const double g = std::max(
        {s.wheel_grip[0], s.wheel_grip[1], s.wheel_grip[2], s.wheel_grip[3]});
    if (g > best_grip) {
      best_grip = g;
      best_s_m = s.s_m;
    }
  }
  return best_s_m;
}

double FindWorstClampArcLength(const SpatialPath& path,
                               const SpatialPathEvaluation& eval) {
  const std::span<const SpatialSample> raw = path.samples();
  const std::size_t n = std::min(raw.size(), eval.samples.size());
  double best_deficit_mps = -1.0;
  double best_s_m = 0.0;
  bool found = false;
  for (std::size_t k = 0; k < n; ++k) {
    const SpatialEvalSample& es = eval.samples[k];
    const double sample_grip = std::max({es.wheel_grip[0], es.wheel_grip[1],
                                         es.wheel_grip[2], es.wheel_grip[3]});
    const double deficit = raw[k].max_linear_mps - es.speed_limit_mps;
    if (deficit > kSpeedClampEps_mps || sample_grip > kGripClampThreshold) {
      if (!found || deficit > best_deficit_mps) {
        best_deficit_mps = deficit;
        best_s_m = es.s_m;
        found = true;
      }
    }
  }
  return best_s_m;
}

double FindBudgetExceededArcLength(const SpatialPathEvaluation& eval,
                                   double budget_s) {
  for (const SpatialEvalSample& s : eval.samples) {
    if (s.t_s > budget_s) return s.s_m;
  }
  return eval.total_length_m;
}

}  // namespace

SpatialPathSpec CapToAutoLimits(const WorkspaceState& state,
                                const SpatialPathSpec& spec) {
  if (!state.auto_drive_limits) return spec;
  return CapSpatialPathSpec(spec, state.auto_drive_limits->max_linear_mps,
                            state.auto_drive_limits->max_linear_accel_mps2);
}

bool ParseAllianceAndFlip(const json& req, std::string& alliance_out,
                          AllianceFlip& flip_out, std::string& flip_str_out,
                          std::string& error_out) {
  alliance_out = "blue";
  if (const auto it = req.find("alliance"); it != req.end() && !it->is_null()) {
    if (!it->is_string()) {
      error_out = "alliance must be 'blue' or 'red'";
      return false;
    }
    alliance_out = it->get<std::string>();
    if (alliance_out != "blue" && alliance_out != "red") {
      error_out = "alliance must be 'blue' or 'red'";
      return false;
    }
  }
  flip_str_out = "rotate";
  flip_out = AllianceFlip::kRotate;
  if (const auto it = req.find("flip"); it != req.end() && !it->is_null()) {
    if (!it->is_string()) {
      error_out = "flip must be 'rotate' or 'mirror'";
      return false;
    }
    flip_str_out = it->get<std::string>();
    if (flip_str_out == "rotate") {
      flip_out = AllianceFlip::kRotate;
    } else if (flip_str_out == "mirror") {
      flip_out = AllianceFlip::kMirror;
    } else {
      error_out = "flip must be 'rotate' or 'mirror'";
      return false;
    }
  }
  return true;
}

bool ApplyDynamicsOverride(const SwerveDynamicModel& base, const json& req,
                           SwerveDynamicModel& out, std::string& error_out) {
  out = base;
  const auto ov_it = req.find("dynamics_override");
  if (ov_it == req.end() || ov_it->is_null()) return true;
  if (!ov_it->is_object()) {
    error_out = "dynamics_override must be an object";
    return false;
  }
  const json& ov = *ov_it;
  auto opt_num = [&](const char* key, double& dst) -> bool {
    const auto it = ov.find(key);
    if (it == ov.end() || it->is_null()) return true;
    if (!it->is_number()) {
      error_out =
          std::string("dynamics_override.") + key + " must be a finite number";
      return false;
    }
    const double v = it->get<double>();
    if (!std::isfinite(v)) {
      error_out = std::string("dynamics_override.") + key + " must be finite";
      return false;
    }
    dst = v;
    return true;
  };
  if (!opt_num("mass_kg", out.mass_kg) ||
      !opt_num("moment_of_inertia_kg_m2", out.moment_of_inertia_kg_m2) ||
      !opt_num("traction_coefficient", out.traction_coefficient) ||
      !opt_num("cg_height_m", out.cg_height_m) ||
      !opt_num("drive_gear_ratio", out.drive_motor.gear_ratio) ||
      !opt_num("stator_limit_a", out.drive_motor.stator_limit_a) ||
      !opt_num("supply_limit_a", out.drive_motor.supply_limit_a) ||
      !opt_num("nominal_voltage_v", out.battery.nominal_voltage_v) ||
      !opt_num("internal_resistance_ohm",
               out.battery.internal_resistance_ohm) ||
      !opt_num("non_drive_current_a", out.battery.non_drive_current_a)) {
    return false;
  }
  if (const auto it = ov.find("wheel_radius_m");
      it != ov.end() && !it->is_null()) {
    if (!it->is_number()) {
      error_out = "dynamics_override.wheel_radius_m must be a finite number";
      return false;
    }
    const double wr = it->get<double>();
    if (!std::isfinite(wr)) {
      error_out = "dynamics_override.wheel_radius_m must be finite";
      return false;
    }
    for (auto& m : out.modules) m.wheel_radius_m = wr;
  }
  if (const auto it = ov.find("max_module_speed_mps");
      it != ov.end() && !it->is_null()) {
    if (!it->is_number()) {
      error_out =
          "dynamics_override.max_module_speed_mps must be a finite number";
      return false;
    }
    const double v_cap_mps = it->get<double>();
    if (!(std::isfinite(v_cap_mps) && v_cap_mps > 0.0)) {
      error_out =
          "dynamics_override.max_module_speed_mps must be finite and positive";
      return false;
    }
    double min_wheel_r_m = std::numeric_limits<double>::infinity();
    const std::size_t n_mod =
        std::min(out.module_count, SwerveDynamicModel::kMaxModules);
    for (std::size_t i = 0; i < n_mod; ++i) {
      const double r = out.modules[i].wheel_radius_m;
      if (std::isfinite(r) && r > 0.0) {
        min_wheel_r_m = std::min(min_wheel_r_m, r);
      }
    }
    if (std::isfinite(min_wheel_r_m) && min_wheel_r_m > 0.0) {
      out.drive_motor.max_wheel_rps = v_cap_mps / (kTau * min_wheel_r_m);
    }
  }
  try {
    out.Validate();
  } catch (const std::exception& e) {
    error_out = e.what();
    return false;
  }
  return true;
}

bool ApplyFootprintOverride(const RobotFootprint& base, const json& req,
                            RobotFootprint& out, std::string& error_out) {
  out = base;
  if (!(std::isfinite(out.length_m) && out.length_m > 0.0)) {
    out.length_m = kDefaultFootprintDim_m;
  }
  if (!(std::isfinite(out.width_m) && out.width_m > 0.0)) {
    out.width_m = kDefaultFootprintDim_m;
  }
  const auto fp_it = req.find("robot_footprint");
  if (fp_it == req.end() || fp_it->is_null()) return true;
  if (!fp_it->is_object()) {
    error_out = "robot_footprint must be an object";
    return false;
  }
  const json& fp = *fp_it;
  auto opt_pos = [&](const char* key, double& dst) -> bool {
    const auto it = fp.find(key);
    if (it == fp.end() || it->is_null()) return true;
    if (!it->is_number()) {
      error_out =
          std::string("robot_footprint.") + key + " must be a finite number";
      return false;
    }
    const double v = it->get<double>();
    if (!(std::isfinite(v) && v > 0.0)) {
      error_out = std::string("robot_footprint.") + key +
                  " must be finite and positive";
      return false;
    }
    dst = v;
    return true;
  };
  return opt_pos("length_m", out.length_m) && opt_pos("width_m", out.width_m);
}

double OrientedBoxCircleClearanceM(double robot_x_m, double robot_y_m,
                                   double heading_rad, double length_m,
                                   double width_m, double obs_x_m,
                                   double obs_y_m,
                                   double obs_radius_m) noexcept {
  const double dx = obs_x_m - robot_x_m;
  const double dy = obs_y_m - robot_y_m;
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  // Rotate obstacle center into robot body frame (+X forward, +Y left).
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  const double half_l =
      (std::isfinite(length_m) && length_m > 0.0) ? (0.5 * length_m) : 0.0;
  const double half_w =
      (std::isfinite(width_m) && width_m > 0.0) ? (0.5 * width_m) : 0.0;
  const double qx = std::abs(local_x) - half_l;
  const double qy = std::abs(local_y) - half_w;
  const double outside_dist = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0));
  const double inside_dist = std::min(std::max(qx, qy), 0.0);
  const double radius_m =
      (std::isfinite(obs_radius_m) && obs_radius_m > 0.0) ? obs_radius_m : 0.0;
  return (outside_dist + inside_dist) - radius_m;
}

void EvaluateFootprintObstacles(const SpatialPath& path,
                                const RobotFootprint& footprint,
                                SpatialPathEvaluation& eval) {
  const std::span<const SpatialObstacle> obstacles = path.obstacles();
  const std::span<const SpatialSample> samples = path.samples();
  const double length_m =
      (std::isfinite(footprint.length_m) && footprint.length_m > 0.0)
          ? footprint.length_m
          : kDefaultFootprintDim_m;
  const double width_m =
      (std::isfinite(footprint.width_m) && footprint.width_m > 0.0)
          ? footprint.width_m
          : kDefaultFootprintDim_m;
  eval.obstacles.clear();
  eval.obstacles.reserve(obstacles.size());
  for (std::size_t oi = 0; oi < obstacles.size(); ++oi) {
    const SpatialObstacle& obs = obstacles[oi];
    double min_clear_m = std::numeric_limits<double>::infinity();
    for (const SpatialSample& rk : samples) {
      const double clear_m =
          OrientedBoxCircleClearanceM(rk.x_m, rk.y_m, rk.heading_rad, length_m,
                                      width_m, obs.x_m, obs.y_m, obs.radius_m);
      min_clear_m = std::min(min_clear_m, clear_m);
    }
    if (!std::isfinite(min_clear_m)) min_clear_m = 0.0;
    eval.obstacles.push_back(
        {obs.name.empty() ? ("obstacle_" + std::to_string(oi)) : obs.name,
         min_clear_m, min_clear_m < 0.0});
  }
}

double EffectiveAutonomousBudgetS(double configured_s) noexcept {
  return (std::isfinite(configured_s) && configured_s > 0.0 &&
          configured_s <= kMaxAutonomousPeriodS)
             ? configured_s
             : kDefaultAutonomousPeriodS;
}

void AppendPathEvalWarnings(const SpatialPath& path,
                            const SpatialPathEvaluation& eval,
                            const RobotFootprint& footprint,
                            std::optional<std::size_t> step_index,
                            bool include_budget_warning,
                            double autonomous_period_s, json& out_warnings) {
  auto push_warn = [&](std::string kind, double s_m, std::string msg) {
    json w = {
        {"kind", std::move(kind)},
        {"s_m", s_m},
        {"message", std::move(msg)},
    };
    if (step_index) w["step_index"] = *step_index;
    out_warnings.push_back(std::move(w));
  };

  for (std::size_t oi = 0; oi < eval.obstacles.size(); ++oi) {
    const auto& o = eval.obstacles[oi];
    if (o.collided) {
      push_warn("obstacle_collision",
                FindObstacleCollisionArcLength(path, oi, footprint),
                "Obstacle \"" + o.name + "\" collided (clearance " +
                    FormatFixed(o.min_clearance_m, 2) + " m)");
    }
  }
  if (eval.max_wheel_grip > 1.0) {
    push_warn("wheel_grip_exceeded", FindPeakGripArcLength(eval),
              "Peak wheel grip reaches " +
                  FormatFixed(eval.max_wheel_grip * kPercentScale, 0) + "%");
  }
  if (eval.clamped_samples > 0) {
    push_warn("speed_clamped", FindWorstClampArcLength(path, eval),
              std::to_string(eval.clamped_samples) +
                  " sample(s) clamped by swerve dynamics");
  }
  const double budget_s = EffectiveAutonomousBudgetS(autonomous_period_s);
  if (include_budget_warning && eval.duration_s > budget_s) {
    push_warn("cycle_over_budget", FindBudgetExceededArcLength(eval, budget_s),
              "Cycle time " + FormatFixed(eval.duration_s, 2) + " s exceeds " +
                  FormatFixed(budget_s, 2) + " s autonomous period");
  }
}

json SubsampleEvalSamples(const std::vector<SpatialEvalSample>& samples,
                          std::size_t max_count,
                          std::optional<double> t_offset_s,
                          std::span<const SpatialSample> path_samples) {
  json out = json::array();
  const std::size_t n = samples.size();
  const std::size_t stride =
      n > max_count ? (n + max_count - 1) / max_count : 1;
  const auto sample_ptr = [&](std::size_t idx) -> const SpatialSample* {
    return idx < path_samples.size() ? &path_samples[idx] : nullptr;
  };
  for (std::size_t i = 0; i < n; i += stride) {
    const auto routine_t =
        t_offset_s ? std::optional<double>(*t_offset_s + samples[i].t_s)
                   : std::nullopt;
    out.push_back(EvalSampleToJson(samples[i], sample_ptr(i), routine_t));
  }
  if (n > 0 && ((n - 1) % stride) != 0) {
    const auto routine_t =
        t_offset_s ? std::optional<double>(*t_offset_s + samples.back().t_s)
                   : std::nullopt;
    out.push_back(
        EvalSampleToJson(samples.back(), sample_ptr(n - 1), routine_t));
  }
  return out;
}

json SpecToUiJson(const SpatialPathSpec& spec) {
  json waypoints = json::array();
  for (const SpatialWaypointSpec& wp : spec.waypoints) {
    json jw = {
        {"x_m", wp.x_m},
        {"y_m", wp.y_m},
        {"heading_rad", wp.yaw_rad},
    };
    if (wp.corridor_m) jw["corridor_m"] = *wp.corridor_m;
    if (wp.tangent_rad) jw["tangent_rad"] = *wp.tangent_rad;
    if (wp.tangent_strength) jw["tangent_strength"] = *wp.tangent_strength;
    if (wp.stop) jw["stop"] = true;
    if (wp.stop_dwell_s) jw["stop_dwell_s"] = *wp.stop_dwell_s;
    if (wp.provenance) {
      jw["provenance"] = {
          {"source", wp.provenance->source},
          {"timestamp_iso", wp.provenance->timestamp_iso},
          {"pose_std_m", wp.provenance->pose_std_m},
      };
    }
    waypoints.push_back(std::move(jw));
  }

  json zones = json::array();
  for (std::size_t i = 0; i < spec.zones.size(); ++i) {
    const SpatialZoneSpec& z = spec.zones[i];
    json jz = {
        {"name", z.name.empty() ? ("zone_" + std::to_string(i + 1)) : z.name},
        {"s_start_m", z.s_start_m},
        {"s_end_m", z.s_end_m},
    };
    if (z.max_linear_mps) jz["max_speed_mps"] = *z.max_linear_mps;
    if (z.max_linear_accel_mps2) {
      jz["max_accel_mps2"] = *z.max_linear_accel_mps2;
    }
    if (z.corridor_m) jz["corridor_m"] = *z.corridor_m;
    zones.push_back(std::move(jz));
  }

  json obstacles = json::array();
  for (std::size_t i = 0; i < spec.obstacles.size(); ++i) {
    const SpatialObstacle& o = spec.obstacles[i];
    obstacles.push_back({
        {"name",
         o.name.empty() ? ("obstacle_" + std::to_string(i + 1)) : o.name},
        {"x_m", o.x_m},
        {"y_m", o.y_m},
        {"radius_m", o.radius_m},
    });
  }

  json events = json::array();
  for (const auto& ev : spec.events) {
    events.push_back({
        {"name", ev.name},
        {"s_m", ev.s_m},
        {"action", ev.action},
    });
  }

  json gates = json::array();
  for (std::size_t i = 0; i < spec.gates.size(); ++i) {
    const frc::trajectory::SpatialGateSpec& g = spec.gates[i];
    json jg = {
        {"name", g.name.empty() ? ("gate_" + std::to_string(i + 1)) : g.name},
        {"entry_x_m", g.entry_x_m},
        {"entry_y_m", g.entry_y_m},
        {"exit_x_m", g.exit_x_m},
        {"exit_y_m", g.exit_y_m},
        {"corridor_left_m", g.corridor_left_m},
        {"corridor_right_m", g.corridor_right_m},
        {"allowed_headings_rad", g.allowed_headings_rad},
        {"heading_tolerance_rad", g.heading_tolerance_rad},
    };
    if (g.max_linear_mps) jg["max_linear_mps"] = *g.max_linear_mps;
    if (g.pre_entry_align_m) jg["pre_entry_align_m"] = *g.pre_entry_align_m;
    gates.push_back(std::move(jg));
  }

  return {
      {"version", frc::trajectory::kSpatialPathSchemaVersion},
      {"name", spec.name.empty() ? "unnamed_path" : spec.name},
      {"sample_spacing_m", spec.sample_spacing_m},
      {"default_corridor_m", spec.default_corridor_m},
      {"default_max_speed_mps", spec.default_max_speed_mps},
      {"default_max_accel_mps2", spec.default_max_accel_mps2},
      {"waypoints", std::move(waypoints)},
      {"zones", std::move(zones)},
      {"obstacles", std::move(obstacles)},
      {"events", std::move(events)},
      {"gates", std::move(gates)},
  };
}

frc::trajectory::SpatialPathSpecLoadResult UiJsonToSpec(
    const json& spec_json, std::string_view source) {
  return ParseSpatialPathSpec(spec_json.dump(), source);
}

Response EvaluatePathRequest(const WorkspaceState& state,
                             std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("spec")) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "expected JSON object with 'spec'"}});
  }

  const auto parsed = UiJsonToSpec(req["spec"], "evaluate");
  if (!parsed.ok()) {
    return JsonResponse(kHttpStatusOk,
                        {{"ok", false}, {"error", parsed.error}});
  }

  std::string alliance;
  AllianceFlip flip = AllianceFlip::kRotate;
  std::string flip_str;
  std::string err;
  if (!ParseAllianceAndFlip(req, alliance, flip, flip_str, err)) {
    return JsonResponse(kHttpStatusOk, {{"ok", false}, {"error", err}});
  }

  SwerveDynamicModel model;
  if (!ApplyDynamicsOverride(state.dynamics, req, model, err)) {
    return JsonResponse(kHttpStatusOk, {{"ok", false}, {"error", err}});
  }

  RobotFootprint footprint;
  if (!ApplyFootprintOverride(state.robot_footprint, req, footprint, err)) {
    return JsonResponse(kHttpStatusOk, {{"ok", false}, {"error", err}});
  }

  double clearance_margin_m =
      talos::geometry::kDefaultFootprintClearanceMarginM;
  if (!ParseOptionalClearanceMargin(req, clearance_margin_m, err)) {
    return JsonResponse(kHttpStatusBadRequest, {{"ok", false}, {"error", err}});
  }

  bool include_rollout = false;
  if (const auto it = req.find("include_rollout");
      it != req.end() && !it->is_null()) {
    if (!it->is_boolean()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "'include_rollout' must be a boolean"}});
    }
    include_rollout = it->get<bool>();
  }

  RolloutRequestParams rollout_params;
  if (const auto it = req.find("rollout_options");
      it != req.end() && !it->is_null()) {
    if (!it->is_object()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "'rollout_options' must be an object"}});
    }
    if (!ParseRolloutParams(state, *it, rollout_params, err)) {
      return JsonResponse(kHttpStatusBadRequest,
                          {{"ok", false}, {"error", err}});
    }
  } else {
    (void)ParseRolloutParams(state, json::object(), rollout_params, err);
  }

  try {
    // Everything below is what the robot will do, held to autonomous.toml.
    // Only the speed the author asked for comes from the uncapped path.
    const SpatialPath authored = SpatialPath::FromSpec(parsed.spec);
    double authored_peak_mps = 0.0;
    double authored_peak_s_m = 0.0;
    for (const SpatialSample& s : authored.samples()) {
      if (s.speed_hint_mps > authored_peak_mps) {
        authored_peak_mps = s.speed_hint_mps;
        authored_peak_s_m = s.s_m;
      }
    }
    const bool active_is_red = (alliance == "red");
    const SpatialPath blue_path =
        SpatialPath::FromSpec(CapToAutoLimits(state, parsed.spec));
    const SpatialPath red_path = blue_path.flipped(flip, state.field);
    const SpatialPath& path = active_is_red ? red_path : blue_path;
    const SpatialPath& opp_path = active_is_red ? blue_path : red_path;

    // EvaluateSpatialPath includes stop dwells directly in duration_s and t_s;
    // recompute obstacle clearances against the oriented rectangular footprint.
    SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
    EvaluateFootprintObstacles(path, footprint, eval);

    const DualAllianceClearance wall_clearance =
        EvaluatePathWallClearance(blue_path, red_path, active_is_red, footprint,
                                  state.field_config, clearance_margin_m);
    const std::vector<std::size_t> retained = SelectRetainedIndices(
        eval.samples.size(), kMaxPathEvalSamples, &wall_clearance.active());

    const std::span<const SpatialSample> raw_samples = path.samples();
    json jsamples = json::array();
    for (const std::size_t idx : retained) {
      const SpatialSample* raw_ptr =
          idx < raw_samples.size() ? &raw_samples[idx] : nullptr;
      jsamples.push_back(EvalSampleToJson(eval.samples[idx], raw_ptr));
    }

    json jgate_traversals = json::array();
    for (const frc::trajectory::SpatialGateTraversal& gt :
         path.gate_traversals()) {
      jgate_traversals.push_back({
          {"gate_index", gt.gate_index},
          {"name", gt.name},
          {"s_enter_m", gt.s_enter_m},
          {"s_exit_m", gt.s_exit_m},
          {"forward", gt.forward},
          {"selected_heading_rad", gt.selected_heading_rad},
      });
    }

    json jmarkers = json::array();
    for (const auto& m : eval.markers) {
      jmarkers.push_back({
          {"name", m.name},
          {"s_m", m.s_m},
          {"t_s", m.t_s},
          {"x_m", m.x_m},
          {"y_m", m.y_m},
          {"action", m.action},
      });
    }

    json jobstacles = json::array();
    for (const auto& o : eval.obstacles) {
      jobstacles.push_back({
          {"name", o.name},
          {"min_clearance_m", o.min_clearance_m},
          {"collided", o.collided},
      });
    }

    json jwarnings = json::array();
    AppendPathEvalWarnings(path, eval, footprint, /*step_index=*/std::nullopt,
                           /*include_budget_warning=*/true,
                           state.autonomous_period_s, jwarnings);
    std::vector<double> active_s_m;
    active_s_m.reserve(raw_samples.size());
    for (const SpatialSample& s : raw_samples) active_s_m.push_back(s.s_m);
    std::vector<double> opp_s_m;
    opp_s_m.reserve(opp_path.samples().size());
    for (const SpatialSample& s : opp_path.samples()) opp_s_m.push_back(s.s_m);
    AppendWallClearanceWarnings(wall_clearance, active_s_m, opp_s_m,
                                "wall_collision", "wall_low_clearance",
                                "Bumper", jwarnings);

    if (state.auto_drive_limits &&
        authored_peak_mps >
            state.auto_drive_limits->max_linear_mps + kSpeedClampEps_mps) {
      jwarnings.push_back({
          {"kind", "auto_speed_cap_exceeded"},
          {"s_m", authored_peak_s_m},
          {"message",
           "Path asks for " + FormatFixed(authored_peak_mps, 2) +
               " m/s; the robot is held to autonomous.toml max_linear_mps (" +
               FormatFixed(state.auto_drive_limits->max_linear_mps, 2) +
               " m/s), and so is this timing"},
      });
    }

    double peak_module_speed_mps = 0.0;
    const std::size_t n_mod =
        std::min(model.module_count, SwerveDynamicModel::kMaxModules);
    for (const SpatialEvalSample& s : eval.samples) {
      for (std::size_t i = 0; i < n_mod; ++i) {
        if (std::isfinite(s.module_speeds_mps[i])) {
          peak_module_speed_mps =
              std::max(peak_module_speed_mps, s.module_speeds_mps[i]);
        }
      }
    }
    const double hardware_max_module_speed_mps = model.max_linear_speed_mps();

    json payload = {
        {"ok", true},
        {"duration_s", eval.duration_s},
        {"total_length_m", eval.total_length_m},
        {"peak_module_speed_mps", peak_module_speed_mps},
        {"hardware_max_module_speed_mps", hardware_max_module_speed_mps},
        {"samples", std::move(jsamples)},
        {"gate_traversals", std::move(jgate_traversals)},
        {"wall_clearance", WallClearanceToJson(wall_clearance, retained)},
        {"markers", std::move(jmarkers)},
        {"obstacles", std::move(jobstacles)},
        {"warnings", std::move(jwarnings)},
        {"requested_vs_actual",
         {
             {"max_requested_speed_mps", authored_peak_mps},
             {"max_actual_speed_mps", eval.max_actual_speed_mps},
             {"max_wheel_grip", eval.max_wheel_grip},
             {"clamped_samples", eval.clamped_samples},
         }},
        {"robot_footprint",
         {
             {"length_m", footprint.length_m},
             {"width_m", footprint.width_m},
         }},
        {"solver_source", "cpp"},
    };
    if (include_rollout) {
      payload["rollout"] =
          ExecuteRolloutToJson(state, path, active_is_red, flip, model,
                               footprint, clearance_margin_m, rollout_params);
    }
    return JsonResponse(kHttpStatusOk, std::move(payload));
  } catch (const std::exception& e) {
    return JsonResponse(kHttpStatusOk, {{"ok", false}, {"error", e.what()}});
  }
}

Response ImportChoreoRequest(const WorkspaceState& state,
                             std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("choreo_json")) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "expected JSON object with 'choreo_json'"}});
  }

  std::string choreo_text;
  std::string fallback_name = "imported_choreo";
  const json& cj = req["choreo_json"];
  if (cj.is_string()) {
    choreo_text = cj.get<std::string>();
    const json parsed_doc =
        json::parse(choreo_text.begin(), choreo_text.end(), nullptr,
                    /*allow_exceptions=*/false);
    if (!parsed_doc.is_discarded() && parsed_doc.is_object()) {
      if (const auto nit = parsed_doc.find("name");
          nit != parsed_doc.end() && nit->is_string() &&
          !nit->get_ref<const std::string&>().empty()) {
        fallback_name = nit->get<std::string>();
      }
    }
  } else if (cj.is_object()) {
    if (const auto nit = cj.find("name");
        nit != cj.end() && nit->is_string() &&
        !nit->get_ref<const std::string&>().empty()) {
      fallback_name = nit->get<std::string>();
    }
    choreo_text = cj.dump();
  } else {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "'choreo_json' must be a string or object"}});
  }

  std::string path_name = fallback_name;
  if (const auto it = req.find("name"); it != req.end() && !it->is_null()) {
    if (!it->is_string() || it->get_ref<const std::string&>().empty()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "'name' must be a non-empty string"}});
    }
    path_name = it->get<std::string>();
  }

  double max_spacing_m = kDefaultChoreoSpacing_m;
  if (const auto it = req.find("max_waypoint_spacing_m");
      it != req.end() && !it->is_null()) {
    if (!it->is_number()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"error", "'max_waypoint_spacing_m' must be a finite number"}});
    }
    max_spacing_m = it->get<double>();
    if (!(std::isfinite(max_spacing_m) && max_spacing_m > 0.0)) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"error", "'max_waypoint_spacing_m' must be finite and positive"}});
    }
  }

  double corridor_m = kDefaultChoreoCorridor_m;
  if (const auto it = req.find("corridor_m");
      it != req.end() && !it->is_null()) {
    if (!it->is_number()) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"error", "'corridor_m' must be a finite number"}});
    }
    corridor_m = it->get<double>();
    if (!(std::isfinite(corridor_m) && corridor_m > 0.0)) {
      return JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"error", "'corridor_m' must be finite and positive"}});
    }
  }

  const frc::trajectory::LoadResult loaded =
      ParseChoreo(choreo_text, "import-choreo", state.field);
  if (!loaded.ok()) {
    return JsonResponse(kHttpStatusBadRequest,
                        {{"ok", false}, {"error", loaded.error}});
  }

  try {
    const SpatialPathSpec spec = frc::trajectory::SpatialPathSpecFromTrajectory(
        loaded.trajectory, path_name, max_spacing_m, corridor_m);
    const std::string canonical_json = SerializeSpatialPathSpec(spec);
    const std::string sha = Sha256Hex(canonical_json);
    return JsonResponse(
        kHttpStatusOk,
        {
            {"ok", true},
            {"spec", SpecToUiJson(spec)},
            {"canonical_json", canonical_json},
            {"sha256", sha},
            {"source_duration_s", loaded.trajectory.total_time_s()},
            {"split_count", loaded.trajectory.split_count()},
            {"event_count", spec.events.size()},
        });
  } catch (const std::exception& e) {
    return JsonResponse(kHttpStatusBadRequest,
                        {{"ok", false}, {"error", e.what()}});
  }
}

}  // namespace studio::auto_builder::internal
