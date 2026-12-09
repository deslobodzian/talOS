#include "studio/auto/auto_api.h"

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::ParseSpatialPathSpec;
using frc::trajectory::SerializeSpatialPathSpec;
using frc::trajectory::SpatialPath;
using frc::trajectory::SpatialPathSpec;
using nlohmann::json;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusConflict = 409;
constexpr int kHttpStatusInternalError = 500;
constexpr std::size_t kMaxRelPathBytes = 256;
constexpr unsigned char kMinControlAscii = 0x20U;
constexpr double kDefaultWheelRadius_m = 0.0508;

std::string PathStemWithoutSuffix(const fs::path& p) {
  std::string stem = p.filename().string();
  constexpr std::string_view kSuffix = ".path.json";
  if (stem.ends_with(kSuffix)) stem.erase(stem.size() - kSuffix.size());
  return stem;
}

std::optional<Response> CheckExistingRegularPath(const fs::path& abs_path,
                                                 std::string_view display_rel,
                                                 std::string_view role) {
  struct stat st {};
  if (::lstat(abs_path.c_str(), &st) != 0) {
    if (errno == ENOENT) {
      return internal::JsonResponse(
          kHttpStatusNotFound, {{"ok", false},
                                {"code", "not_found"},
                                {"error", std::string(role) + " not found: " +
                                              std::string(display_rel)}});
    }
    return internal::JsonResponse(
        kHttpStatusInternalError,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", "cannot inspect " + std::string(display_rel) + ": " +
                       std::strerror(errno)}});
  }
  if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", std::string(role) + " is not a regular file"}});
  }
  return std::nullopt;
}

std::optional<Response> EnsureSafeTrajectoriesParent(
    const WorkspaceState& state, const fs::path& abs_target,
    std::string_view display_rel) {
  std::error_code ec;
  fs::create_directories(abs_target.parent_path(), ec);
  if (ec) {
    const bool perm =
        (ec.value() == EACCES || ec.value() == EROFS || ec.value() == EPERM);
    return internal::JsonResponse(
        perm ? kHttpStatusForbidden : kHttpStatusInternalError,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error", "cannot create directory for " + std::string(display_rel) +
                       ": " + ec.message()}});
  }
  std::error_code ec_cfg;
  std::error_code ec_traj;
  const fs::path config_canon = fs::weakly_canonical(state.config_dir, ec_cfg);
  const fs::path traj_canon =
      fs::weakly_canonical(state.trajectories_dir, ec_traj);
  if (ec_cfg || ec_traj ||
      !internal::PathStaysInsideDir(config_canon,
                                    config_canon / "trajectories") ||
      !internal::PathStaysInsideDir(traj_canon, abs_target)) {
    return internal::JsonResponse(kHttpStatusBadRequest,
                                  {{"ok", false},
                                   {"code", "invalid_path"},
                                   {"error", "target escapes trajectories/"}});
  }
  return std::nullopt;
}

json RoutinesToJson(const std::vector<internal::LoadedRoutine>& routines) {
  json jroutines = json::array();
  for (const internal::LoadedRoutine& lr : routines) {
    json jr = {
        {"name", lr.name},
        {"steps", lr.steps},
    };
    if (lr.has_start_pose) {
      jr["start_pose"] = {
          {"x_m", lr.start_x_m},
          {"y_m", lr.start_y_m},
          {"yaw_rad", lr.start_yaw_rad},
      };
    }
    jroutines.push_back(std::move(jr));
  }
  return jroutines;
}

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

bool AutoApi::ResolveSafeSaveTarget(std::string_view rel_path,
                                    fs::path& out_abs,
                                    std::string& out_normalized_rel,
                                    std::string& out_error) const {
  if (rel_path.empty() || rel_path.size() > kMaxRelPathBytes) {
    out_error = "file_path must be a non-empty relative path";
    return false;
  }
  for (const unsigned char ch : rel_path) {
    if (ch == '\0' || ch == '\\' || ch < kMinControlAscii) {
      out_error = "file_path contains forbidden characters";
      return false;
    }
  }
  if (rel_path.front() == '/') {
    out_error = "absolute file_path is forbidden";
    return false;
  }
  if (!rel_path.ends_with(".path.json")) {
    out_error = "file_path must end with .path.json";
    return false;
  }
  const fs::path rel{std::string(rel_path)};
  for (const fs::path& part : rel) {
    if (part == "..") {
      out_error = "path traversal ('..') is forbidden";
      return false;
    }
  }
  const fs::path norm = rel.lexically_normal();
  const std::string norm_str = norm.generic_string();
  if (norm_str.empty() || norm_str.starts_with("..") ||
      norm_str.front() == '/') {
    out_error = "file_path escapes workspace";
    return false;
  }

  fs::path under_traj;
  if (norm_str.starts_with("trajectories/")) {
    under_traj = norm.lexically_relative("trajectories");
  } else if (norm_str.find('/') == std::string::npos) {
    under_traj = norm;
  } else {
    out_error = "file_path must reside inside trajectories/";
    return false;
  }
  if (under_traj.empty() || under_traj.generic_string().starts_with("..")) {
    out_error = "file_path escapes trajectories/";
    return false;
  }

  std::error_code ec;
  const fs::path config_canon = fs::weakly_canonical(state_->config_dir, ec);
  if (ec) {
    out_error = "cannot resolve configuration directory";
    return false;
  }
  if (!internal::PathStaysInsideDir(config_canon,
                                    config_canon / "trajectories")) {
    out_error = "trajectories directory escapes configuration root";
    return false;
  }
  const fs::path traj_canon =
      fs::weakly_canonical(state_->trajectories_dir, ec);
  if (ec) {
    out_error = "cannot resolve trajectories directory";
    return false;
  }
  const fs::path candidate = traj_canon / under_traj;
  if (!internal::PathStaysInsideDir(traj_canon, candidate)) {
    out_error = "file_path or symlink escapes trajectories/";
    return false;
  }

  out_abs = candidate;
  out_normalized_rel = (fs::path("trajectories") / under_traj).generic_string();
  return true;
}

Response AutoApi::HandleRequest(std::string_view method, std::string_view url,
                                std::string_view query, std::string_view body) {
  if (method == "GET" && url == "/api/project") return GetProject();
  if (method == "POST" && url == "/api/evaluate") return PostEvaluate(body);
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
        {"name", a.name},           {"kind", a.kind.empty() ? "toml" : a.kind},
        {"subsystem", a.subsystem}, {"source", a.source},
        {"summary", a.summary},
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
          {"dynamics",
           {
               {"mass_kg", state_->dynamics.mass_kg},
               {"moment_of_inertia_kg_m2",
                state_->dynamics.effective_moi_kg_m2()},
               {"traction_coefficient", state_->dynamics.traction_coefficient},
               {"cg_height_m", state_->dynamics.cg_height_m},
               {"wheel_radius_m", wheel_r},
               {"drive_gear_ratio", state_->dynamics.drive_motor.gear_ratio},
               {"stator_limit_a", state_->dynamics.drive_motor.stator_limit_a},
               {"supply_limit_a", state_->dynamics.drive_motor.supply_limit_a},
               {"nominal_voltage_v",
                state_->dynamics.battery.nominal_voltage_v},
               {"internal_resistance_ohm",
                state_->dynamics.battery.internal_resistance_ohm},
               {"non_drive_current_a", state_->non_drive_current_a},
           }},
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
          {"routines", RoutinesToJson(state_->routines)},
          {"poses", std::move(jposes)},
          {"actions", std::move(jactions)},
          {"autonomous_toml_path", state_->autonomous_toml_path},
          {"autonomous_toml_text", state_->autonomous_toml_text},
          {"autonomous_toml_sha256", state_->autonomous_toml_sha256},
      });
}

Response AutoApi::PostEvaluate(std::string_view body) {
  return internal::EvaluatePathRequest(*state_, body);
}

Response AutoApi::PostPathImportChoreo(std::string_view body) {
  return internal::ImportChoreoRequest(body);
}

Response AutoApi::PostRoutineEvaluate(std::string_view body) {
  return internal::EvaluateRoutineRequest(*state_, body);
}

Response AutoApi::PostPathSave(std::string_view body) {
  if (state_->demo) {
    return internal::JsonResponse(
        kHttpStatusForbidden,
        {{"ok", false},
         {"code", "demo_readonly"},
         {"error",
          "Demo mode cannot write to disk; run auto_builder with --robot-dir "
          "or export JSON."}});
  }
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("file_path") ||
      !req["file_path"].is_string() || !req.contains("spec")) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", "expected JSON object with 'file_path' and 'spec'"}});
  }

  fs::path abs_target;
  std::string norm_rel;
  std::string path_err;
  if (!ResolveSafeSaveTarget(req["file_path"].get<std::string>(), abs_target,
                             norm_rel, path_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", path_err}});
  }

  const auto parsed = internal::UiJsonToSpec(req["spec"], norm_rel);
  if (!parsed.ok()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", parsed.error}});
  }

  std::string canonical_json;
  try {
    (void)SpatialPath::FromSpec(parsed.spec);
    canonical_json = SerializeSpatialPathSpec(parsed.spec);
  } catch (const std::exception& e) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", e.what()}});
  }

  if (auto err_res =
          EnsureSafeTrajectoriesParent(*state_, abs_target, norm_rel)) {
    return *err_res;
  }

  const internal::AtomicWriteResult wr = internal::WriteFileAtomically(
      abs_target, norm_rel, canonical_json, state_->save_seq,
      /*refuse_overwrite=*/false);
  if (!wr.ok) {
    return internal::JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }

  const std::string sha = Sha256Hex(canonical_json);
  const std::string name =
      parsed.spec.name.empty() ? norm_rel : parsed.spec.name;
  bool updated = false;
  for (LoadedPath& lp : state_->paths) {
    if (lp.file_path == norm_rel) {
      lp.name = name;
      lp.sha256 = sha;
      lp.canonical_json = canonical_json;
      lp.spec = parsed.spec;
      updated = true;
      break;
    }
  }
  if (!updated) {
    state_->paths.push_back({name, norm_rel, sha, canonical_json, parsed.spec});
  }
  internal::RebuildKnownTrajectories(*state_);
  state_->config_sha256 = internal::ComputeConfigSha256(*state_);

  return internal::JsonResponse(kHttpStatusOk,
                                {
                                    {"ok", true},
                                    {"file_path", norm_rel},
                                    {"canonical_json", canonical_json},
                                    {"sha256", sha},
                                    {"config_sha256", state_->config_sha256},
                                });
}

Response AutoApi::PostPathDelete(std::string_view body) {
  if (state_->demo) {
    return internal::JsonResponse(
        kHttpStatusForbidden,
        {{"ok", false},
         {"code", "demo_readonly"},
         {"error", "Demo mode cannot delete files on disk."}});
  }
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("file_path") ||
      !req["file_path"].is_string()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", "expected JSON object with 'file_path'"}});
  }

  fs::path abs_target;
  std::string norm_rel;
  std::string path_err;
  if (!ResolveSafeSaveTarget(req["file_path"].get<std::string>(), abs_target,
                             norm_rel, path_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", path_err}});
  }

  if (auto err_res =
          CheckExistingRegularPath(abs_target, norm_rel, "path file")) {
    return *err_res;
  }
  if (::unlink(abs_target.c_str()) != 0) {
    const int err = errno;
    if (err == ENOENT) {
      return internal::JsonResponse(
          kHttpStatusNotFound, {{"ok", false},
                                {"code", "not_found"},
                                {"error", "path file not found: " + norm_rel}});
    }
    const bool perm = (err == EACCES || err == EROFS || err == EPERM);
    return internal::JsonResponse(
        perm ? kHttpStatusForbidden : kHttpStatusInternalError,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error", "cannot delete " + norm_rel + ": " + std::strerror(err)}});
  }

  state_->paths.erase(std::remove_if(state_->paths.begin(), state_->paths.end(),
                                     [&](const LoadedPath& lp) {
                                       return lp.file_path == norm_rel;
                                     }),
                      state_->paths.end());
  internal::RebuildKnownTrajectories(*state_);
  state_->config_sha256 = internal::ComputeConfigSha256(*state_);

  return internal::JsonResponse(kHttpStatusOk,
                                {
                                    {"ok", true},
                                    {"file_path", norm_rel},
                                    {"config_sha256", state_->config_sha256},
                                });
}

Response AutoApi::PostPathRename(std::string_view body) {
  if (state_->demo) {
    return internal::JsonResponse(
        kHttpStatusForbidden,
        {{"ok", false},
         {"code", "demo_readonly"},
         {"error", "Demo mode cannot rename files on disk."}});
  }
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() ||
      !req.contains("from_file_path") || !req["from_file_path"].is_string() ||
      !req.contains("to_file_path") || !req["to_file_path"].is_string()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error",
          "expected JSON object with 'from_file_path' and 'to_file_path'"}});
  }

  std::optional<std::string> requested_name;
  if (const auto nit = req.find("name"); nit != req.end() && !nit->is_null()) {
    if (!nit->is_string() || nit->get_ref<const std::string&>().empty()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"code", "invalid_path"},
           {"error", "'name' must be a non-empty string"}});
    }
    requested_name = nit->get<std::string>();
  }

  fs::path from_abs;
  std::string from_rel;
  std::string err;
  if (!ResolveSafeSaveTarget(req["from_file_path"].get<std::string>(), from_abs,
                             from_rel, err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", err}});
  }
  fs::path to_abs;
  std::string to_rel;
  if (!ResolveSafeSaveTarget(req["to_file_path"].get<std::string>(), to_abs,
                             to_rel, err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", err}});
  }

  if (auto err_res =
          CheckExistingRegularPath(from_abs, from_rel, "source path")) {
    return *err_res;
  }

  const bool path_differs = (from_rel != to_rel);
  if (path_differs) {
    struct stat to_st {};
    if (::lstat(to_abs.c_str(), &to_st) == 0) {
      return internal::JsonResponse(
          kHttpStatusConflict,
          {{"ok", false},
           {"code", "conflict"},
           {"error", "destination already exists: " + to_rel}});
    }
  }

  std::string read_err;
  const auto raw_text = internal::ReadRegularFileBounded(
      from_abs, kMaxRequestBodyBytes, read_err);
  if (!raw_text) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", "cannot read " + from_rel + ": " + read_err}});
  }
  auto parsed = ParseSpatialPathSpec(*raw_text, from_rel);
  if (!parsed.ok()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", parsed.error}});
  }
  SpatialPathSpec spec = std::move(parsed.spec);
  if (requested_name) {
    spec.name = *requested_name;
  } else if (spec.name.empty()) {
    spec.name = PathStemWithoutSuffix(to_abs);
  }

  std::string canonical_json;
  try {
    (void)SpatialPath::FromSpec(spec);
    canonical_json = SerializeSpatialPathSpec(spec);
  } catch (const std::exception& e) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", e.what()}});
  }

  if (auto err_res = EnsureSafeTrajectoriesParent(*state_, to_abs, to_rel)) {
    return *err_res;
  }

  const internal::AtomicWriteResult wr = internal::WriteFileAtomically(
      to_abs, to_rel, canonical_json, state_->save_seq,
      /*refuse_overwrite=*/path_differs);
  if (!wr.ok) {
    return internal::JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }

  if (path_differs && ::unlink(from_abs.c_str()) != 0 && errno != ENOENT) {
    const int uerr = errno;
    const bool perm = (uerr == EACCES || uerr == EROFS || uerr == EPERM);
    return internal::JsonResponse(
        perm ? kHttpStatusForbidden : kHttpStatusInternalError,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error",
          "cannot remove old path " + from_rel + ": " + std::strerror(uerr)}});
  }

  const std::string sha = Sha256Hex(canonical_json);
  bool updated = false;
  for (LoadedPath& lp : state_->paths) {
    if (lp.file_path == from_rel) {
      lp.name = spec.name;
      lp.file_path = to_rel;
      lp.sha256 = sha;
      lp.canonical_json = canonical_json;
      lp.spec = spec;
      updated = true;
      break;
    }
  }
  if (!updated) {
    state_->paths.push_back({spec.name, to_rel, sha, canonical_json, spec});
  }
  internal::RebuildKnownTrajectories(*state_);
  state_->config_sha256 = internal::ComputeConfigSha256(*state_);

  return internal::JsonResponse(kHttpStatusOk,
                                {
                                    {"ok", true},
                                    {"from_file_path", from_rel},
                                    {"to_file_path", to_rel},
                                    {"name", spec.name},
                                    {"canonical_json", canonical_json},
                                    {"sha256", sha},
                                    {"config_sha256", state_->config_sha256},
                                });
}

Response AutoApi::GetRobotManifest(std::string_view query) {
  const auto target_opt = internal::QueryParam(query, "target");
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
