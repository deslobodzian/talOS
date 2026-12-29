// Trajectory path CRUD handlers (save, delete, rename) for AutoApi.

#ifdef _WIN32
#include <io.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <exception>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_api_internal.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_eval.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"
#include "talOS/configuration/config_toml.h"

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

}  // namespace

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

  bool force = false;
  std::string force_err;
  if (!internal::ParseOptionalForceFlag(req, force, force_err)) {
    return internal::JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false}, {"code", "invalid_path"}, {"error", force_err}});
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

  if (auto err_res = internal::EnsureSafeTrajectoriesParent(*state_, abs_target,
                                                            norm_rel)) {
    return *err_res;
  }

  // If autonomous.toml has `[trajectories]` and the saved stem is a valid
  // NAMING.md segment, prepare the comment-preserving registration patch before
  // touching disk so unsafe autonomous.toml states fail closed cleanly.
  internal::PendingTomlSync toml_sync;
  const std::string stem = internal::PathStemWithoutSuffix(abs_target);
  if (!state_->autonomous_toml_path.empty() &&
      frc::trajectory::IsValidRoutineSegment(stem) &&
      internal::HasTrajectoriesSection(state_->autonomous_toml_text)) {
    std::string toml_err;
    if (!ResolveSafeAutonomousToml(toml_sync.abs_toml, toml_err)) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"code", "invalid_path"}, {"error", toml_err}});
    }
    const auto entries =
        internal::ParseTrajectoriesTable(state_->autonomous_toml_text);
    bool needs_register = true;
    if (const auto it = entries.find(stem); it != entries.end()) {
      const fs::path existing_abs =
          internal::ResolveTrajectoryEntryPath(toml_sync.abs_toml, it->second);
      std::error_code ec;
      if (internal::SameNormalizedPath(existing_abs, abs_target) ||
          fs::is_regular_file(existing_abs, ec)) {
        needs_register = false;
      }
    }
    if (needs_register) {
      toml_sync.patch.set_entries[stem] =
          internal::RelativePathFromToml(toml_sync.abs_toml, abs_target);
      if (auto err_res = internal::BuildPendingTomlPatch(*state_, toml_sync)) {
        return *err_res;
      }
    }
  }

  if (!force) {
    std::string expected_sha;
    if (const auto it = state_->path_disk_sha256.find(norm_rel);
        it != state_->path_disk_sha256.end()) {
      expected_sha = it->second;
    }
    if (auto conflict = internal::CheckDiskSha256Conflict(
            abs_target, norm_rel, expected_sha, kMaxRequestBodyBytes)) {
      return *conflict;
    }
    if (toml_sync.needed) {
      if (auto conflict = internal::CheckDiskSha256Conflict(
              toml_sync.abs_toml, state_->autonomous_toml_path,
              state_->autonomous_toml_sha256, kMaxRequestBodyBytes)) {
        return *conflict;
      }
    }
  }

  const internal::AtomicWriteResult wr = internal::WriteFileAtomically(
      abs_target, norm_rel, canonical_json, state_->save_seq,
      /*refuse_overwrite=*/false);
  if (!wr.ok) {
    return internal::JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }

  if (auto err_res = internal::WritePendingToml(*state_, toml_sync)) {
    return *err_res;
  }
  internal::CommitPendingTomlState(*state_, toml_sync);

  const std::string sha = Sha256Hex(canonical_json);
  state_->path_disk_sha256[norm_rel] = sha;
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

  if (auto err_res = internal::CheckExistingRegularPath(abs_target, norm_rel,
                                                        "path file")) {
    return *err_res;
  }

  // Remove any `[trajectories]` entry resolving to the deleted path BEFORE
  // unlinking so ResolveRobotConfig can never observe a dangling path.
  internal::PendingTomlSync toml_sync;
  const std::vector<std::string> matched_keys =
      internal::FindTrajectoryKeysPointingTo(*state_, abs_target);
  if (!matched_keys.empty()) {
    std::string toml_err;
    if (!ResolveSafeAutonomousToml(toml_sync.abs_toml, toml_err)) {
      return internal::JsonResponse(
          kHttpStatusBadRequest,
          {{"ok", false}, {"code", "invalid_path"}, {"error", toml_err}});
    }
    toml_sync.patch.remove_keys.insert(matched_keys.begin(),
                                       matched_keys.end());
    if (auto err_res = internal::BuildPendingTomlPatch(*state_, toml_sync)) {
      return *err_res;
    }
  }

  if (auto err_res = internal::WritePendingToml(*state_, toml_sync)) {
    return *err_res;
  }

#ifdef _WIN32
  const int unlink_rc = ::_wunlink(abs_target.c_str());
#else
  const int unlink_rc = ::unlink(abs_target.c_str());
#endif
  if (unlink_rc != 0) {
    const int err = errno;
    if (toml_sync.needed) {
      (void)internal::WriteFileAtomically(
          toml_sync.abs_toml, state_->autonomous_toml_path,
          state_->autonomous_toml_text, state_->save_seq,
          /*refuse_overwrite=*/false);
    }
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

  internal::CommitPendingTomlState(*state_, toml_sync);

  state_->path_disk_sha256.erase(norm_rel);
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

  if (auto err_res = internal::CheckExistingRegularPath(from_abs, from_rel,
                                                        "source path")) {
    return *err_res;
  }

  const bool path_differs = (from_rel != to_rel);
  if (path_differs) {
    std::error_code exist_ec;
    const auto to_st = fs::symlink_status(to_abs, exist_ec);
    if (!exist_ec && to_st.type() != fs::file_type::not_found) {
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
    spec.name = internal::PathStemWithoutSuffix(to_abs);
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

  if (auto err_res =
          internal::EnsureSafeTrajectoriesParent(*state_, to_abs, to_rel)) {
    return *err_res;
  }

  // Prepare any `[trajectories]` update pointing from `from_abs` -> `to_abs`.
  // Order on disk: write `to_abs` -> atomically update `autonomous.toml` ->
  // unlink `from_abs`, so ResolveRobotConfig never sees a missing file.
  internal::PendingTomlSync toml_sync;
  if (path_differs) {
    const std::vector<std::string> matched_keys =
        internal::FindTrajectoryKeysPointingTo(*state_, from_abs);
    if (!matched_keys.empty()) {
      std::string toml_err;
      if (!ResolveSafeAutonomousToml(toml_sync.abs_toml, toml_err)) {
        return internal::JsonResponse(
            kHttpStatusBadRequest,
            {{"ok", false}, {"code", "invalid_path"}, {"error", toml_err}});
      }
      const std::string new_rel_from_toml =
          internal::RelativePathFromToml(toml_sync.abs_toml, to_abs);
      for (const std::string& key : matched_keys) {
        toml_sync.patch.set_entries[key] = new_rel_from_toml;
      }
      if (auto err_res = internal::BuildPendingTomlPatch(*state_, toml_sync)) {
        return *err_res;
      }
    }
  }

  const internal::AtomicWriteResult wr = internal::WriteFileAtomically(
      to_abs, to_rel, canonical_json, state_->save_seq,
      /*refuse_overwrite=*/path_differs);
  if (!wr.ok) {
    return internal::JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }

  if (auto err_res = internal::WritePendingToml(*state_, toml_sync)) {
    if (path_differs) {
#ifdef _WIN32
      (void)::_wunlink(to_abs.c_str());
#else
      (void)::unlink(to_abs.c_str());
#endif
    }
    return *err_res;
  }

#ifdef _WIN32
  const int remove_from_rc = path_differs ? ::_wunlink(from_abs.c_str()) : 0;
#else
  const int remove_from_rc = path_differs ? ::unlink(from_abs.c_str()) : 0;
#endif
  if (path_differs && remove_from_rc != 0 && errno != ENOENT) {
    const int uerr = errno;
    if (toml_sync.needed) {
      (void)internal::WriteFileAtomically(
          toml_sync.abs_toml, state_->autonomous_toml_path,
          state_->autonomous_toml_text, state_->save_seq,
          /*refuse_overwrite=*/false);
    }
    const bool perm = (uerr == EACCES || uerr == EROFS || uerr == EPERM);
    return internal::JsonResponse(
        perm ? kHttpStatusForbidden : kHttpStatusInternalError,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error",
          "cannot remove old path " + from_rel + ": " + std::strerror(uerr)}});
  }

  internal::CommitPendingTomlState(*state_, toml_sync);

  const std::string sha = Sha256Hex(canonical_json);
  state_->path_disk_sha256.erase(from_rel);
  state_->path_disk_sha256[to_rel] = sha;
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

}  // namespace studio::auto_builder
