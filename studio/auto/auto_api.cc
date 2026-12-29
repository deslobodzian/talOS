#include "studio/auto/auto_api.h"

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_rollout.h"
#include "studio/auto/auto_toml.h"
#include "studio/http/loopback.h"
#include "talOS/configuration/field_config.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusInternalError = 500;
constexpr double kDefaultWheelRadius_m = 0.0508;

}  // namespace

AutoApi::AutoApi(Options options) : state_(std::make_unique<WorkspaceState>()) {
  state_->options = std::move(options);
  state_->demo = state_->options.demo;
  if (state_->demo) {
    internal::InitDemoWorkspace(*state_);
  } else {
    internal::LoadDiskWorkspace(*state_);
  }
}

AutoApi::~AutoApi() = default;
AutoApi::AutoApi(AutoApi&&) noexcept = default;
AutoApi& AutoApi::operator=(AutoApi&&) noexcept = default;

bool AutoApi::is_demo() const noexcept { return state_->demo; }
const fs::path& AutoApi::config_path() const noexcept {
  return state_->config_path;
}
const fs::path& AutoApi::trajectories_dir() const noexcept {
  return state_->trajectories_dir;
}
const std::string& AutoApi::config_sha256() const noexcept {
  return state_->config_sha256;
}

Response AutoApi::HandleRequest(std::string_view method, std::string_view url,
                                std::string_view query, std::string_view body) {
  if (method == "GET" && url == "/api/project") return GetProject();
  if (method == "POST" && url == "/api/reload") return PostReload();
  if (method == "POST" && url == "/api/evaluate") return PostEvaluate(body);
  if (method == "POST" && url == "/api/rollout") return PostRollout(body);
  if (method == "POST" && url == "/api/path/save") return PostPathSave(body);
  if (method == "POST" && url == "/api/path/delete") {
    return PostPathDelete(body);
  }
  if (method == "POST" && url == "/api/path/rename") {
    return PostPathRename(body);
  }
  if (method == "POST" && url == "/api/path/import-choreo") {
    return PostPathImportChoreo(body);
  }
  if (method == "POST" && url == "/api/routine/validate") {
    return PostRoutineValidate(body);
  }
  if (method == "POST" && url == "/api/routine/save") {
    return PostRoutineSave(body);
  }
  if (method == "POST" && url == "/api/routine/evaluate") {
    return PostRoutineEvaluate(body);
  }
  if (method == "GET" && url == "/api/robot/manifest") {
    return GetRobotManifest(query);
  }
  return internal::JsonResponse(
      kHttpStatusNotFound, {{"ok", false}, {"error", "unknown API endpoint"}});
}

Response AutoApi::GetProject() {
  json jpaths = json::array();
  for (const LoadedPath& lp : state_->paths) {
    jpaths.push_back({
        {"name", lp.name},
        {"file_path", lp.file_path},
        {"sha256", lp.sha256},
        {"canonical_json", lp.canonical_json},
        {"spec", internal::SpecToUiJson(lp.spec)},
    });
  }

  json jposes = json::array();
  for (const internal::LoadedPose& p : state_->poses) {
    jposes.push_back({
        {"name", p.name},
        {"x_m", p.x_m},
        {"y_m", p.y_m},
        {"yaw_rad", p.yaw_rad},
    });
  }

  json jactions = json::array();
  for (const internal::LoadedAction& a : state_->actions) {
    json ja = {
        {"name", a.name},
        {"kind", internal::ActionKindToString(a.kind)},
        {"subsystem", a.subsystem},
        {"source", a.source},
        {"summary", a.summary},
        {"requirements", internal::EffectiveActionRequirements(a)},
    };
    if (a.default_timeout_s.has_value() && *a.default_timeout_s > 0.0) {
      ja["default_timeout_s"] = *a.default_timeout_s;
    }
    if (!a.file_path.empty()) ja["file_path"] = a.file_path;
    if (a.line > 0) ja["line"] = a.line;
    jactions.push_back(std::move(ja));
  }

  json jmodules = json::array();
  for (const RobotModuleFootprint& m : state_->robot_footprint.modules) {
    jmodules.push_back({{"name", m.name}, {"x_m", m.x_m}, {"y_m", m.y_m}});
  }

  json japriltags = json::array();
  for (const LoadedAprilTag& tag : state_->apriltags) {
    japriltags.push_back({
        {"id", tag.id},
        {"x_m", tag.x_m},
        {"y_m", tag.y_m},
        {"z_m", tag.z_m},
        {"yaw_rad", tag.yaw_rad},
    });
  }

  const double wheel_r = state_->dynamics.module_count > 0
                             ? state_->dynamics.modules[0].wheel_radius_m
                             : kDefaultWheelRadius_m;
  const double max_wheel_rps = state_->dynamics.drive_motor.max_wheel_rps > 0.0
                                   ? state_->dynamics.drive_motor.max_wheel_rps
                                   : 0.0;
  json jdynamics = {
      {"mass_kg", state_->dynamics.mass_kg},
      {"moment_of_inertia_kg_m2", state_->dynamics.effective_moi_kg_m2()},
      {"traction_coefficient", state_->dynamics.traction_coefficient},
      {"cg_height_m", state_->dynamics.cg_height_m},
      {"wheel_radius_m", wheel_r},
      {"drive_gear_ratio", state_->dynamics.drive_motor.gear_ratio},
      {"stator_limit_a", state_->dynamics.drive_motor.stator_limit_a},
      {"supply_limit_a", state_->dynamics.drive_motor.supply_limit_a},
      {"nominal_voltage_v", state_->dynamics.battery.nominal_voltage_v},
      {"internal_resistance_ohm",
       state_->dynamics.battery.internal_resistance_ohm},
      {"non_drive_current_a", state_->non_drive_current_a},
      {"motor_type", state_->motor_type},
      {"max_wheel_rps", max_wheel_rps},
      {"max_module_speed_mps", state_->dynamics.max_linear_speed_mps()},
  };
  if (state_->auto_max_linear_mps) {
    jdynamics["auto_max_linear_mps"] = *state_->auto_max_linear_mps;
  }
  if (state_->auto_max_angular_radps) {
    jdynamics["auto_max_angular_radps"] = *state_->auto_max_angular_radps;
  }

  json jkeepouts = json::array();
  for (const talos::config::FieldKeepout& ko : state_->field_config.keepouts) {
    if (ko.kind == talos::config::FieldKeepoutKind::kBox) {
      jkeepouts.push_back({
          {"name", ko.name},
          {"kind", "box"},
          {"x_m", ko.x_m},
          {"y_m", ko.y_m},
          {"length_m", ko.length_m},
          {"width_m", ko.width_m},
          {"yaw_rad", ko.yaw_rad},
      });
    } else if (ko.kind == talos::config::FieldKeepoutKind::kPolygon) {
      json verts = json::array();
      for (const talos::config::FieldPoint2d& pt : ko.vertices) {
        verts.push_back(json::array({pt.x_m, pt.y_m}));
      }
      jkeepouts.push_back({
          {"name", ko.name},
          {"kind", "polygon"},
          {"vertices", std::move(verts)},
      });
    }
  }

  const AutoDriveLimits eff_limits =
      state_->auto_drive_limits.value_or(AutoDriveLimits{});
  json jauto_limits = {
      {"max_linear_mps", eff_limits.max_linear_mps},
      {"max_linear_accel_mps2", eff_limits.max_linear_accel_mps2},
      {"max_angular_radps", eff_limits.max_angular_radps},
      {"max_angular_accel_radps2", eff_limits.max_angular_accel_radps2},
      {"position_tolerance_m", eff_limits.position_tolerance_m},
      {"yaw_tolerance_rad", eff_limits.yaw_tolerance_rad},
      {"period_s", eff_limits.period_s},
      {"delay_compensation_s", eff_limits.delay_compensation_s},
      {"velocity_lag_compensation_s", eff_limits.velocity_lag_compensation_s},
  };

  return internal::JsonResponse(
      kHttpStatusOk,
      {
          {"mode", state_->demo ? "demo" : "workspace"},
          {"robot_dir", state_->robot_dir.generic_string()},
          {"config_path", state_->config_path.generic_string()},
          {"config_sha256", state_->config_sha256},
          {"field",
           {{"length_m", state_->field.length_m},
            {"width_m", state_->field.width_m}}},
          {"field_keepouts", std::move(jkeepouts)},
          {"auto_drive_limits", std::move(jauto_limits)},
          {"dynamics", std::move(jdynamics)},
          {"robot_footprint",
           {
               {"length_m", state_->robot_footprint.length_m},
               {"width_m", state_->robot_footprint.width_m},
               {"modules", std::move(jmodules)},
           }},
          {"subsystems", state_->subsystems},
          {"apriltags", std::move(japriltags)},
          {"load_warnings", state_->load_warnings},
          {"paths", std::move(jpaths)},
          {"routines", internal::RoutinesToJson(state_->routines)},
          {"poses", std::move(jposes)},
          {"actions", std::move(jactions)},
          {"autonomous_toml_path", state_->autonomous_toml_path},
          {"autonomous_toml_text", state_->autonomous_toml_text},
          {"autonomous_toml_sha256", state_->autonomous_toml_sha256},
          {"autonomous_period_s", state_->autonomous_period_s},
          {"default_routine", state_->default_routine},
      });
}

Response AutoApi::PostReload() {
  std::string err;
  if (!internal::ReloadWorkspace(*state_, err)) {
    return internal::JsonResponse(
        kHttpStatusInternalError,
        {{"ok", false}, {"code", "reload_failed"}, {"error", err}});
  }
  Response res = GetProject();
  json payload = json::parse(res.body.begin(), res.body.end(), nullptr,
                             /*allow_exceptions=*/false);
  if (payload.is_object()) {
    payload["ok"] = true;
    return internal::JsonResponse(kHttpStatusOk, payload);
  }
  return res;
}

Response AutoApi::PostEvaluate(std::string_view body) {
  return internal::EvaluatePathRequest(*state_, body);
}

Response AutoApi::PostRollout(std::string_view body) {
  return internal::RolloutPathRequest(*state_, body);
}

Response AutoApi::PostPathImportChoreo(std::string_view body) {
  return internal::ImportChoreoRequest(*state_, body);
}

Response AutoApi::PostRoutineEvaluate(std::string_view body) {
  return internal::EvaluateRoutineRequest(*state_, body);
}

Response AutoApi::GetRobotManifest(std::string_view query) {
  const auto target_opt = studio::http::QueryParam(query, "target");
  if (!target_opt || target_opt->empty()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"error", "missing 'target' query parameter"}});
  }
  const RawManifestFetch fetched = FetchRobotManifestRaw(*target_opt);
  return FormatRobotManifest(*target_opt, fetched);
}

Response AutoApi::FormatRobotManifest(std::string_view target,
                                      const RawManifestFetch& fetched) const {
  if (!fetched.ok) {
    return internal::JsonResponse(kHttpStatusOk,
                                  {{"ok", false}, {"error", fetched.error}});
  }

  const json doc =
      json::parse(fetched.body.begin(), fetched.body.end(), nullptr,
                  /*allow_exceptions=*/false);
  if (doc.is_discarded() || !doc.is_object()) {
    return internal::JsonResponse(
        kHttpStatusOk,
        {{"ok", false}, {"error", "robot /manifest.json is not valid JSON"}});
  }

  std::string robot_sha;
  if (const auto it = doc.find("config_sha256");
      it != doc.end() && it->is_string()) {
    robot_sha = internal::TrimCopy(it->get<std::string>());
  }

  std::string config_status = "unknown";
  std::string reason;
  if (robot_sha.empty()) {
    config_status = "unknown";
    reason =
        "Robot manifest has empty config_sha256 (for example //:sim or source "
        "launch).";
  } else if (state_->config_sha256.empty()) {
    config_status = "unknown";
    reason = state_->demo ? "Demo mode has no local bundle config_sha256."
                          : "Local workspace config_sha256 is unavailable.";
  } else if (robot_sha == state_->config_sha256) {
    config_status = "matches";
  } else {
    config_status = "differs";
    reason =
        "Compares the full bundle config_sha256 (not just a single path file).";
  }

  json subsystems = json::array();
  if (const auto it = doc.find("declared_subsystems");
      it != doc.end() && it->is_array()) {
    subsystems = *it;
  } else if (const auto nit = doc.find("nodes");
             nit != doc.end() && nit->is_array()) {
    for (const auto& n : *nit) {
      if (n.is_object() && n.contains("name") && n["name"].is_string()) {
        subsystems.push_back(n["name"]);
      } else if (n.is_string()) {
        subsystems.push_back(n);
      }
    }
  }

  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();

  json payload = {
      {"ok", true},
      {"target", target},
      {"config_sha256", robot_sha},
      {"config_status", config_status},
      {"declared_subsystems", std::move(subsystems)},
      {"fetched_at_ms", now_ms},
  };
  if (!reason.empty()) payload["reason"] = reason;
  return internal::JsonResponse(kHttpStatusOk, payload);
}

}  // namespace studio::auto_builder
