// Path confinement and autonomous.toml trajectory-sync I/O helpers for AutoApi.

#include <cerrno>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_api_internal.h"
#include "studio/auto/auto_discovery.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;

constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusInternalError = 500;
constexpr std::size_t kMaxRelPathBytes = 256;
constexpr unsigned char kMinControlAscii = 0x20U;

}  // namespace

namespace internal {

std::string PathStemWithoutSuffix(const fs::path& p) {
  std::string stem = p.filename().string();
  constexpr std::string_view kSuffix = ".path.json";
  if (stem.ends_with(kSuffix)) stem.erase(stem.size() - kSuffix.size());
  return stem;
}

std::optional<Response> EnsureSafeTrajectoriesParent(
    const WorkspaceState& state, const fs::path& abs_target,
    std::string_view display_rel) {
  std::error_code ec;
  fs::create_directories(abs_target.parent_path(), ec);
  if (ec) {
    const bool perm =
        (ec.value() == EACCES || ec.value() == EROFS || ec.value() == EPERM);
    return JsonResponse(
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
      !PathStaysInsideDir(config_canon, config_canon / "trajectories") ||
      !PathStaysInsideDir(traj_canon, abs_target)) {
    return JsonResponse(kHttpStatusBadRequest,
                        {{"ok", false},
                         {"code", "invalid_path"},
                         {"error", "target escapes trajectories/"}});
  }
  return std::nullopt;
}

std::vector<std::string> FindTrajectoryKeysPointingTo(
    const WorkspaceState& state, const fs::path& abs_target) {
  std::vector<std::string> matched;
  if (state.autonomous_toml_path.empty()) return matched;
  const auto entries = ParseTrajectoriesTable(state.autonomous_toml_text);
  if (entries.empty()) return matched;
  std::error_code ec;
  const fs::path config_canon = fs::weakly_canonical(state.config_dir, ec);
  const fs::path toml_base =
      ((ec ? state.config_dir : config_canon) / state.autonomous_toml_path)
          .lexically_normal();
  for (const auto& [key, raw_path] : entries) {
    const fs::path resolved = ResolveTrajectoryEntryPath(toml_base, raw_path);
    if (SameNormalizedPath(resolved, abs_target)) {
      matched.push_back(key);
    }
  }
  return matched;
}

std::optional<Response> BuildPendingTomlPatch(const WorkspaceState& state,
                                              PendingTomlSync& sync) {
  const RoutineTomlPatchResult res = PatchTrajectoriesToml(
      state.autonomous_toml_text, sync.patch, &sync.needed);
  if (!res.ok) {
    return JsonResponse(
        res.http_status,
        {{"ok", false}, {"code", res.code}, {"error", res.error}});
  }
  sync.patched_toml = res.patched_toml;
  return std::nullopt;
}

std::optional<Response> WritePendingToml(WorkspaceState& state,
                                         const PendingTomlSync& sync) {
  if (!sync.needed) return std::nullopt;
  const AtomicWriteResult wr = WriteFileAtomically(
      sync.abs_toml, state.autonomous_toml_path, sync.patched_toml,
      state.save_seq, /*refuse_overwrite=*/false);
  if (!wr.ok) {
    return JsonResponse(
        wr.http_status,
        {{"ok", false}, {"code", wr.code}, {"error", wr.error}});
  }
  return std::nullopt;
}

void CommitPendingTomlState(WorkspaceState& state,
                            const PendingTomlSync& sync) {
  if (!sync.needed) return;
  state.autonomous_toml_text = sync.patched_toml;
  state.autonomous_toml_sha256 = Sha256Hex(state.autonomous_toml_text);
  ApplyTrajectoriesPatchToState(state, sync.abs_toml, sync.patch);
}

}  // namespace internal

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
  const std::string filename = under_traj.generic_string();
  if (filename.find('/') != std::string::npos) {
    out_error = "subdirectories under trajectories/ are not supported";
    return false;
  }
  constexpr std::string_view kPathSuffix = ".path.json";
  if (!filename.ends_with(kPathSuffix)) {
    out_error = "file_path must end with .path.json";
    return false;
  }
  const std::string_view stem = std::string_view(filename).substr(
      0, filename.size() - kPathSuffix.size());
  if (!frc::trajectory::IsValidRoutineIdentifier(stem)) {
    out_error =
        "file_path stem must match [A-Za-z0-9_][A-Za-z0-9_.-]* (no empty or "
        "leading-dot stems)";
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

}  // namespace studio::auto_builder
