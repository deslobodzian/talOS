// Routine validation and atomic autonomous.toml save handlers for AutoApi.

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/stat.h>
#endif

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::FormatRoutineStep;
using frc::trajectory::IsValidRoutineSegment;
using frc::trajectory::ParseRoutineStep;
using frc::trajectory::RoutineStep;
using frc::trajectory::RoutineStepKind;
using nlohmann::json;

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr std::string_view kDrivetrainSubsystem = "drivetrain";

bool IsMotionStepKind(RoutineStepKind kind) noexcept {
  return kind == RoutineStepKind::kMpcc || kind == RoutineStepKind::kFollow ||
         kind == RoutineStepKind::kDriveTo;
}

std::string_view CompoundKindLabel(RoutineStepKind kind) noexcept {
  if (kind == RoutineStepKind::kParallel) return "parallel";
  if (kind == RoutineStepKind::kDeadline) return "deadline";
  if (kind == RoutineStepKind::kRace) return "race";
  return "compound";
}

bool HasRequirement(const std::vector<std::string>& reqs,
                    std::string_view subsystem) noexcept {
  return std::find(reqs.begin(), reqs.end(), subsystem) != reqs.end();
}

std::optional<std::string_view> FindSharedRequirement(
    const std::vector<std::string>& a,
    const std::vector<std::string>& b) noexcept {
  for (const std::string& req_a : a) {
    if (HasRequirement(b, req_a)) return req_a;
  }
  return std::nullopt;
}

std::map<std::string_view, std::vector<std::string>> BuildActionRequirementsMap(
    const std::vector<internal::LoadedAction>& actions) {
  std::map<std::string_view, std::vector<std::string>> action_reqs;
  for (const internal::LoadedAction& a : actions) {
    action_reqs[a.name] = internal::EffectiveActionRequirements(a);
  }
  return action_reqs;
}

// Validates compound (`parallel`, `deadline`, `race`) branches against
// `frc::autonomous::RoutineRunner::Compile` exclusivity rules: at most one
// motion branch, no action requiring `"drivetrain"` alongside motion, no
// duplicate actions, and no overlapping subsystem `requirements`.
void ValidateCompoundBranchConflicts(
    const RoutineStep& step, std::size_t step_index,
    const std::map<std::string_view, std::vector<std::string>>& action_reqs,
    json& jerrors) {
  const std::string_view verb = CompoundKindLabel(step.kind);
  const std::string step_label =
      std::string(verb) + " step " + std::to_string(step_index + 1);

  std::vector<std::string> motion_labels;
  for (const RoutineStep& br : step.branches) {
    if (IsMotionStepKind(br.kind)) {
      motion_labels.push_back(FormatRoutineStep(br));
    }
  }
  if (motion_labels.size() > 1) {
    jerrors.push_back({
        {"step_index", step_index},
        {"kind", "requirement_conflict"},
        {"subsystem", kDrivetrainSubsystem},
        {"actions", motion_labels},
        {"message",
         step_label + ": compound step cannot run multiple motion branches "
                      "simultaneously (conflicting subsystem \"drivetrain\")"},
    });
  }

  const bool has_motion = !motion_labels.empty();
  for (std::size_t i = 0; i < step.branches.size(); ++i) {
    const RoutineStep& a = step.branches[i];
    if (a.kind != RoutineStepKind::kDo && a.kind != RoutineStepKind::kStart) {
      continue;
    }
    const auto it_a = action_reqs.find(a.target);
    if (has_motion && it_a != action_reqs.end() &&
        HasRequirement(it_a->second, kDrivetrainSubsystem)) {
      jerrors.push_back({
          {"step_index", step_index},
          {"kind", "requirement_conflict"},
          {"subsystem", kDrivetrainSubsystem},
          {"actions", json::array({motion_labels.front(), a.target})},
          {"message", step_label + ": motion branch \"" +
                          motion_labels.front() + "\" and action \"" +
                          a.target +
                          "\" conflict on required subsystem \"drivetrain\""},
      });
    }
    for (std::size_t j = i + 1; j < step.branches.size(); ++j) {
      const RoutineStep& b = step.branches[j];
      if (b.kind != RoutineStepKind::kDo && b.kind != RoutineStepKind::kStart) {
        continue;
      }
      if (a.target == b.target) {
        jerrors.push_back({
            {"step_index", step_index},
            {"kind", "duplicate_action"},
            {"actions", json::array({a.target, b.target})},
            {"message", step_label + ": duplicate action \"" + a.target +
                            "\" in " + std::string(verb) + " step"},
        });
        continue;
      }
      if (it_a == action_reqs.end()) continue;
      const auto it_b = action_reqs.find(b.target);
      if (it_b == action_reqs.end()) continue;
      if (const auto shared = FindSharedRequirement(it_a->second, it_b->second);
          shared.has_value()) {
        jerrors.push_back({
            {"step_index", step_index},
            {"kind", "requirement_conflict"},
            {"subsystem", *shared},
            {"actions", json::array({a.target, b.target})},
            {"message", step_label + ": actions \"" + a.target + "\" and \"" +
                            b.target + "\" conflict on required subsystem \"" +
                            std::string(*shared) + "\""},
        });
      }
    }
  }
}

void CollectMpccTargets(const RoutineStep& step,
                        std::set<std::string>& out_targets) {
  if (step.kind == RoutineStepKind::kMpcc) {
    out_targets.insert(step.target);
    return;
  }
  if (step.kind == RoutineStepKind::kParallel ||
      step.kind == RoutineStepKind::kDeadline ||
      step.kind == RoutineStepKind::kRace) {
    for (const RoutineStep& br : step.branches) {
      if (br.kind == RoutineStepKind::kMpcc) {
        out_targets.insert(br.target);
      }
    }
  }
}

internal::TrajectoriesPatch BuildRoutineMpccTrajectoriesPatch(
    const WorkspaceState& state, const fs::path& abs_toml,
    std::string_view toml_text, const std::set<std::string>& mpcc_targets) {
  internal::TrajectoriesPatch patch;
  if (mpcc_targets.empty()) return patch;

  std::error_code ec;
  const fs::path config_canon = fs::weakly_canonical(state.config_dir, ec);
  if (ec || !internal::PathStaysInsideDir(config_canon,
                                          config_canon / "trajectories")) {
    return patch;
  }
  const fs::path traj_canon = fs::weakly_canonical(state.trajectories_dir, ec);
  if (ec) return patch;

  const auto existing = internal::ParseTrajectoriesTable(toml_text);
  for (const std::string& target : mpcc_targets) {
    if (!IsValidRoutineSegment(target)) continue;
    const fs::path candidate = traj_canon / (target + ".path.json");
    if (!internal::PathStaysInsideDir(traj_canon, candidate)) continue;
#ifdef _WIN32
    const DWORD attrs = ::GetFileAttributesW(candidate.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES ||
        (attrs & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY |
                  FILE_ATTRIBUTE_DEVICE)) != 0) {
      continue;
    }
#else
    struct stat st {};
    if (::lstat(candidate.c_str(), &st) != 0 || S_ISLNK(st.st_mode) ||
        !S_ISREG(st.st_mode)) {
      continue;
    }
#endif
    if (const auto it = existing.find(target); it != existing.end()) {
      const fs::path existing_abs =
          internal::ResolveTrajectoryEntryPath(abs_toml, it->second);
      std::error_code exist_ec;
      if (internal::SameNormalizedPath(existing_abs, candidate) ||
          fs::is_regular_file(existing_abs, exist_ec)) {
        continue;
      }
    }
    patch.set_entries[target] =
        internal::RelativePathFromToml(abs_toml, candidate);
  }
  if (!patch.set_entries.empty()) {
    patch.create_section_if_missing = true;
  }
  return patch;
}

bool ParseOptionalStartPose(const json& req, bool& has_start, double& sx,
                            double& sy, double& syaw, std::string& error_out) {
  has_start = false;
  sx = 0.0;
  sy = 0.0;
  syaw = 0.0;
  const auto sp_it = req.find("start_pose");
  if (sp_it == req.end() || sp_it->is_null()) return true;
  if (!sp_it->is_object() || !sp_it->contains("x_m") ||
      !sp_it->at("x_m").is_number() || !sp_it->contains("y_m") ||
      !sp_it->at("y_m").is_number() || !sp_it->contains("yaw_rad") ||
      !sp_it->at("yaw_rad").is_number()) {
    error_out =
        "start_pose must be an object with finite numeric x_m, y_m, yaw_rad";
    return false;
  }
  const double x = sp_it->at("x_m").get<double>();
  const double y = sp_it->at("y_m").get<double>();
  const double yaw = sp_it->at("yaw_rad").get<double>();
  if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw))) {
    error_out = "start_pose coordinates must be finite";
    return false;
  }
  has_start = true;
  sx = x;
  sy = y;
  syaw = yaw;
  return true;
}

void ValidateLeafStepSemantics(const RoutineStep& st, std::size_t step_index,
                               const std::set<std::string>& known_trajectories,
                               const std::set<std::string>& known_poses,
                               const std::set<std::string>& known_actions,
                               const std::set<std::string>& known_subsystems,
                               bool allow_unregistered_actions, json& jerrors,
                               json& jwarnings) {
  if (st.kind == RoutineStepKind::kMpcc ||
      st.kind == RoutineStepKind::kFollow) {
    if (!known_trajectories.empty() &&
        !known_trajectories.contains(st.target)) {
      jerrors.push_back(
          {{"step_index", step_index},
           {"message", "unknown path/trajectory \"" + st.target + "\""}});
    }
  } else if (st.kind == RoutineStepKind::kDriveTo) {
    if (!known_poses.empty() && !known_poses.contains(st.target)) {
      jerrors.push_back({{"step_index", step_index},
                         {"message", "unknown pose \"" + st.target + "\""}});
    }
  } else if (st.kind == RoutineStepKind::kDo ||
             st.kind == RoutineStepKind::kStart) {
    if (!known_actions.contains(st.target)) {
      if (allow_unregistered_actions) {
        jwarnings.push_back(
            {{"step_index", step_index},
             {"kind", "unregistered_action"},
             {"message", "unregistered action \"" + st.target + "\""}});
      } else if (!known_actions.empty()) {
        jerrors.push_back(
            {{"step_index", step_index},
             {"message", "unknown action \"" + st.target + "\""}});
      }
    }
  } else if (st.kind == RoutineStepKind::kStop) {
    if (st.source.has_value()) {
      if (!known_subsystems.contains(st.target)) {
        if (allow_unregistered_actions) {
          jwarnings.push_back(
              {{"step_index", step_index},
               {"kind", "unknown_stop_target"},
               {"message", "unknown subsystem \"" + st.target + "\""}});
        } else if (!known_subsystems.empty()) {
          jerrors.push_back(
              {{"step_index", step_index},
               {"message", "unknown subsystem \"" + st.target + "\""}});
        }
      }
    } else {
      const bool known = known_actions.contains(st.target) ||
                         known_subsystems.contains(st.target);
      if (!known) {
        if (allow_unregistered_actions) {
          jwarnings.push_back(
              {{"step_index", step_index},
               {"kind", "unregistered_action"},
               {"message", "unregistered stop target \"" + st.target + "\""}});
        } else if (!known_actions.empty() || !known_subsystems.empty()) {
          jerrors.push_back(
              {{"step_index", step_index},
               {"message", "unknown stop target \"" + st.target + "\""}});
        }
      }
    }
  }
}

}  // namespace

namespace internal {

json RoutinesToJson(const std::vector<LoadedRoutine>& routines) {
  json jroutines = json::array();
  for (const LoadedRoutine& lr : routines) {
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

}  // namespace internal

bool AutoApi::ResolveSafeAutonomousToml(fs::path& out_abs,
                                        std::string& out_error) const {
  if (state_->autonomous_toml_path.empty()) {
    out_error = "workspace has no autonomous.toml subsystem file";
    return false;
  }
  const fs::path rel{state_->autonomous_toml_path};
  if (rel.is_absolute() || !state_->autonomous_toml_path.ends_with(".toml")) {
    out_error = "autonomous_toml_path must be a relative .toml path";
    return false;
  }
  for (const fs::path& part : rel) {
    if (part == "..") {
      out_error = "autonomous_toml_path escapes configuration directory";
      return false;
    }
  }
  std::error_code ec;
  const fs::path config_canon = fs::weakly_canonical(state_->config_dir, ec);
  if (ec) {
    out_error = "cannot resolve configuration directory";
    return false;
  }
  const fs::path candidate = (config_canon / rel).lexically_normal();
  if (!internal::PathStaysInsideDir(config_canon, candidate)) {
    out_error = "autonomous.toml or symlink escapes configuration directory";
    return false;
  }
#ifdef _WIN32
  const DWORD attrs = ::GetFileAttributesW(candidate.c_str());
  if (attrs == INVALID_FILE_ATTRIBUTES) {
    out_error = "cannot stat autonomous.toml: Win32 error " +
                std::to_string(::GetLastError());
    return false;
  }
  if ((attrs & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY |
                FILE_ATTRIBUTE_DEVICE)) != 0) {
    out_error = "autonomous.toml must be a regular non-symlink file";
    return false;
  }
#else
  struct stat st {};
  if (::lstat(candidate.c_str(), &st) != 0) {
    out_error =
        std::string("cannot stat autonomous.toml: ") + std::strerror(errno);
    return false;
  }
  if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
    out_error = "autonomous.toml must be a regular non-symlink file";
    return false;
  }
#endif
  out_abs = candidate;
  return true;
}

Response AutoApi::PostRoutineValidate(std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("name") ||
      !req["name"].is_string() || !req.contains("steps") ||
      !req["steps"].is_array()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"errors", json::array()},
         {"warnings", json::array()},
         {"toml_snippet", ""},
         {"unified_diff", ""},
         {"error", "expected JSON object with 'name' and 'steps'"}});
  }

  const std::string name = req["name"].get<std::string>();
  if (!internal::IsValidRoutineName(name)) {
    const std::string msg =
        "invalid routine name \"" + name +
        "\" (must match bare TOML key [A-Za-z0-9_][A-Za-z0-9_-]*)";
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"error", msg},
         {"errors", json::array({{{"step_index", -1}, {"message", msg}}})},
         {"warnings", json::array()},
         {"toml_snippet", ""},
         {"unified_diff", ""}});
  }

  bool allow_unregistered_actions = false;
  if (const auto it = req.find("allow_unregistered_actions");
      it != req.end() && !it->is_null()) {
    if (!it->is_boolean()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"error", "'allow_unregistered_actions' must be a boolean"},
           {"errors", json::array()},
           {"warnings", json::array()},
           {"toml_snippet", ""},
           {"unified_diff", ""}});
    }
    allow_unregistered_actions = it->get<bool>();
  }

  std::vector<std::string> steps;
  for (const auto& s : req["steps"]) {
    if (!s.is_string()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"errors",
            json::array({{{"step_index", 0},
                          {"message", "all steps must be strings"}}})},
           {"warnings", json::array()},
           {"toml_snippet", ""},
           {"unified_diff", ""}});
    }
    steps.push_back(s.get<std::string>());
  }

  bool has_start = false;
  double sx = 0.0;
  double sy = 0.0;
  double syaw = 0.0;
  std::string start_err;
  if (!ParseOptionalStartPose(req, has_start, sx, sy, syaw, start_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"error", start_err},
         {"errors",
          json::array({{{"step_index", -1}, {"message", start_err}}})},
         {"warnings", json::array()},
         {"toml_snippet", ""},
         {"unified_diff", ""}});
  }

  std::set<std::string> known_poses;
  for (const internal::LoadedPose& p : state_->poses) {
    known_poses.insert(p.name);
  }
  std::set<std::string> known_actions;
  std::set<std::string> known_subsystems(state_->subsystems.begin(),
                                         state_->subsystems.end());
  for (const internal::LoadedAction& a : state_->actions) {
    known_actions.insert(a.name);
    if (!a.subsystem.empty()) known_subsystems.insert(a.subsystem);
  }
  const std::map<std::string_view, std::vector<std::string>> action_reqs =
      BuildActionRequirementsMap(state_->actions);

  json jerrors = json::array();
  json jwarnings = json::array();
  std::vector<std::string> canonical_steps;
  canonical_steps.reserve(steps.size());
  std::set<std::string> mpcc_targets;
  for (std::size_t i = 0; i < steps.size(); ++i) {
    const auto parsed = ParseRoutineStep(steps[i]);
    if (!parsed.ok() || !parsed.step.has_value()) {
      jerrors.push_back({{"step_index", i}, {"message", parsed.error}});
      canonical_steps.push_back(steps[i]);
      continue;
    }
    const RoutineStep& st = *parsed.step;
    canonical_steps.push_back(FormatRoutineStep(st));
    CollectMpccTargets(st, mpcc_targets);
    if (st.kind == RoutineStepKind::kParallel ||
        st.kind == RoutineStepKind::kDeadline ||
        st.kind == RoutineStepKind::kRace) {
      for (const RoutineStep& br : st.branches) {
        ValidateLeafStepSemantics(
            br, i, state_->known_trajectories, known_poses, known_actions,
            known_subsystems, allow_unregistered_actions, jerrors, jwarnings);
      }
      ValidateCompoundBranchConflicts(st, i, action_reqs, jerrors);
    } else {
      ValidateLeafStepSemantics(st, i, state_->known_trajectories, known_poses,
                                known_actions, known_subsystems,
                                allow_unregistered_actions, jerrors, jwarnings);
    }
  }

  const std::string snippet = internal::FormatRoutineTomlSnippet(
      name, canonical_steps, has_start, sx, sy, syaw);
  const std::string toml_path = state_->autonomous_toml_path.empty()
                                    ? "subsystems/autonomous.toml"
                                    : state_->autonomous_toml_path;
  internal::RoutineTomlPatchResult patched =
      internal::PatchAutonomousToml(state_->autonomous_toml_text, name, snippet,
                                    internal::RoutineTomlOp::kUpsert, "",
                                    /*ensure_routines_key=*/false);
  if (patched.ok && !state_->demo && !state_->autonomous_toml_path.empty() &&
      !mpcc_targets.empty()) {
    fs::path abs_toml;
    std::string toml_err;
    if (ResolveSafeAutonomousToml(abs_toml, toml_err)) {
      const internal::TrajectoriesPatch traj_patch =
          BuildRoutineMpccTrajectoriesPatch(*state_, abs_toml,
                                            patched.patched_toml, mpcc_targets);
      if (!traj_patch.set_entries.empty()) {
        const internal::RoutineTomlPatchResult with_traj =
            internal::PatchTrajectoriesToml(patched.patched_toml, traj_patch);
        if (with_traj.ok) patched = with_traj;
      }
    }
  }
  const std::string diff =
      patched.ok
          ? internal::BuildUnifiedDiff(toml_path, state_->autonomous_toml_text,
                                       patched.patched_toml)
          : std::string{};

  return internal::JsonResponse(kHttpStatusOk,
                                {
                                    {"ok", jerrors.empty()},
                                    {"errors", std::move(jerrors)},
                                    {"warnings", std::move(jwarnings)},
                                    {"toml_snippet", snippet},
                                    {"unified_diff", diff},
                                });
}

Response AutoApi::PostRoutineSave(std::string_view body) {
  if (state_->demo) {
    return internal::JsonResponse(
        kHttpStatusForbidden,
        {{"ok", false},
         {"code", "demo_readonly"},
         {"error", "Demo mode cannot write autonomous.toml to disk."}});
  }

  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("name") ||
      !req["name"].is_string()) {
    return internal::JsonResponse(
        kHttpStatusBadRequest, {{"ok", false},
                                {"code", "invalid_routine"},
                                {"error", "expected JSON object with 'name'"}});
  }

  const std::string name = req["name"].get<std::string>();
  if (!internal::IsValidRoutineName(name)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_routine"},
         {"error",
          "invalid routine name \"" + name +
              "\" (must match bare TOML key [A-Za-z0-9_][A-Za-z0-9_-]*)"}});
  }

  internal::RoutineTomlOp op = internal::RoutineTomlOp::kUpsert;
  if (const auto oit = req.find("op"); oit != req.end() && !oit->is_null()) {
    if (!oit->is_string()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"code", "invalid_routine"},
           {"error", "'op' must be 'upsert' or 'delete'"}});
    }
    const std::string op_str = oit->get<std::string>();
    if (op_str == "upsert") {
      op = internal::RoutineTomlOp::kUpsert;
    } else if (op_str == "delete") {
      op = internal::RoutineTomlOp::kDelete;
    } else {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"code", "invalid_routine"},
           {"error", "'op' must be 'upsert' or 'delete'"}});
    }
  }

  std::string rename_from;
  if (const auto rit = req.find("rename_from");
      rit != req.end() && !rit->is_null()) {
    if (!rit->is_string()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest, {{"ok", false},
                                  {"code", "invalid_routine"},
                                  {"error", "'rename_from' must be a string"}});
    }
    rename_from = rit->get<std::string>();
    if (!rename_from.empty() && !internal::IsValidRoutineName(rename_from)) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"code", "invalid_routine"},
           {"error",
            "invalid rename_from identifier \"" + rename_from + "\""}});
    }
  }

  std::string snippet;
  std::set<std::string> mpcc_targets;
  if (op == internal::RoutineTomlOp::kUpsert) {
    if (!req.contains("steps") || !req["steps"].is_array()) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false},
           {"code", "invalid_step"},
           {"error", "expected 'steps' array for routine upsert"}});
    }
    std::vector<std::string> canonical_steps;
    canonical_steps.reserve(req["steps"].size());
    const std::map<std::string_view, std::vector<std::string>> action_reqs =
        BuildActionRequirementsMap(state_->actions);
    json step_errors = json::array();
    for (std::size_t i = 0; i < req["steps"].size(); ++i) {
      if (!req["steps"][i].is_string()) {
        return internal::JsonResponse(kHttpStatusBadRequest,
                                      {{"ok", false},
                                       {"code", "invalid_step"},
                                       {"error", "all steps must be strings"}});
      }
      const std::string s = req["steps"][i].get<std::string>();
      const auto parsed = ParseRoutineStep(s);
      if (!parsed.ok() || !parsed.step.has_value()) {
        step_errors.push_back({{"step_index", i}, {"message", parsed.error}});
        continue;
      }
      const RoutineStep& st = *parsed.step;
      if (st.kind == RoutineStepKind::kParallel ||
          st.kind == RoutineStepKind::kDeadline ||
          st.kind == RoutineStepKind::kRace) {
        const std::size_t prev_err_count = step_errors.size();
        ValidateCompoundBranchConflicts(st, i, action_reqs, step_errors);
        if (step_errors.size() > prev_err_count) continue;
      }
      CollectMpccTargets(st, mpcc_targets);
      canonical_steps.push_back(FormatRoutineStep(st));
    }
    if (!step_errors.empty()) {
      return internal::JsonResponse(kHttpStatusBadRequest,
                                    {{"ok", false},
                                     {"code", "invalid_step"},
                                     {"error", step_errors[0]["message"]},
                                     {"errors", std::move(step_errors)}});
    }

    bool has_start = false;
    double sx = 0.0;
    double sy = 0.0;
    double syaw = 0.0;
    std::string start_err;
    if (!ParseOptionalStartPose(req, has_start, sx, sy, syaw, start_err)) {
      return internal::JsonResponse(kHttpStatusBadRequest,
                                    {{"ok", false},
                                     {"code", "invalid_start_pose"},
                                     {"error", start_err}});
    }
    snippet = internal::FormatRoutineTomlSnippet(name, canonical_steps,
                                                 has_start, sx, sy, syaw);
  }

  bool force = false;
  std::string force_err;
  if (!internal::ParseOptionalForceFlag(req, force, force_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_routine"}, {"error", force_err}});
  }

  fs::path abs_toml;
  std::string path_err;
  if (!ResolveSafeAutonomousToml(abs_toml, path_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", path_err}});
  }

  if (!force) {
    if (auto conflict = internal::CheckDiskSha256Conflict(
            abs_toml, state_->autonomous_toml_path,
            state_->autonomous_toml_sha256, kMaxRequestBodyBytes)) {
      return *conflict;
    }
  }

  internal::RoutineTomlPatchResult patched = internal::PatchAutonomousToml(
      state_->autonomous_toml_text, name, snippet, op, rename_from,
      /*ensure_routines_key=*/true);
  if (!patched.ok) {
    return internal::JsonResponse(
        patched.http_status,
        {{"ok", false}, {"code", patched.code}, {"error", patched.error}});
  }

  internal::TrajectoriesPatch traj_patch;
  bool sync_traj = false;
  if (op == internal::RoutineTomlOp::kUpsert && !mpcc_targets.empty()) {
    traj_patch = BuildRoutineMpccTrajectoriesPatch(
        *state_, abs_toml, patched.patched_toml, mpcc_targets);
    if (!traj_patch.set_entries.empty()) {
      const internal::RoutineTomlPatchResult with_traj =
          internal::PatchTrajectoriesToml(patched.patched_toml, traj_patch,
                                          &sync_traj);
      if (!with_traj.ok) {
        return internal::JsonResponse(with_traj.http_status,
                                      {{"ok", false},
                                       {"code", with_traj.code},
                                       {"error", with_traj.error}});
      }
      patched = with_traj;
    }
  }

  const internal::AtomicWriteResult wr = internal::WriteFileAtomically(
      abs_toml, state_->autonomous_toml_path, patched.patched_toml,
      state_->save_seq, /*refuse_overwrite=*/false);
  if (!wr.ok) {
    return internal::JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }

  state_->autonomous_toml_text = patched.patched_toml;
  state_->autonomous_toml_sha256 = Sha256Hex(state_->autonomous_toml_text);
  if (sync_traj) {
    internal::ApplyTrajectoriesPatchToState(*state_, abs_toml, traj_patch);
  }
  std::string reload_err;
  (void)internal::ParseRoutinesFromAutonomousTomlText(
      state_->autonomous_toml_text, state_->routines, reload_err);
  state_->config_sha256 = internal::ComputeConfigSha256(*state_);

  return internal::JsonResponse(
      kHttpStatusOk,
      {
          {"ok", true},
          {"routines", internal::RoutinesToJson(state_->routines)},
          {"autonomous_toml_text", state_->autonomous_toml_text},
          {"autonomous_toml_sha256", state_->autonomous_toml_sha256},
          {"config_sha256", state_->config_sha256},
      });
}

}  // namespace studio::auto_builder
