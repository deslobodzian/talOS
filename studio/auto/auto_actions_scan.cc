#include "studio/auto/auto_actions_scan.h"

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
#include <string>
#include <utility>
#include <vector>

#include "frc/trajectory/routine_grammar.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::IsValidRoutineIdentifier;
using nlohmann::json;

constexpr std::size_t kMaxActionManifestBytes = std::size_t{1} << 20;
constexpr int kActionManifestSchemaVersion = 1;

void AppendUniqueNonEmpty(std::vector<std::string>& out, std::string value) {
  if (value.empty()) return;
  if (std::find(out.begin(), out.end(), value) == out.end()) {
    out.push_back(std::move(value));
  }
}

}  // namespace

void MergeDiscoveredAction(std::vector<LoadedAction>& actions,
                           LoadedAction incoming) {
  for (LoadedAction& existing : actions) {
    if (existing.name != incoming.name) continue;
    if (existing.summary.empty() || existing.summary == "TOML action") {
      if (!incoming.summary.empty()) existing.summary = incoming.summary;
    }
    if (existing.subsystem.empty() && !incoming.subsystem.empty()) {
      existing.subsystem = incoming.subsystem;
    }
    if (!existing.default_timeout_s.has_value() &&
        incoming.default_timeout_s.has_value()) {
      existing.default_timeout_s = incoming.default_timeout_s;
    }
    if (!existing.has_explicit_requirements && existing.requirements.empty() &&
        (incoming.has_explicit_requirements ||
         !incoming.requirements.empty())) {
      existing.requirements = incoming.requirements;
      existing.has_explicit_requirements = incoming.has_explicit_requirements;
    }
    if (existing.file_path.empty() && !incoming.file_path.empty()) {
      existing.file_path = incoming.file_path;
      existing.line = incoming.line;
    }
    if ((incoming.kind == ActionKind::kCpp ||
         incoming.kind == ActionKind::kPython) &&
        existing.kind == ActionKind::kManifest) {
      existing.kind = incoming.kind;
    }
    return;
  }
  actions.push_back(std::move(incoming));
}

void DiscoverActionManifest(const fs::path& manifest_path,
                            std::vector<LoadedAction>& actions,
                            std::vector<std::string>& warnings) {
#ifdef _WIN32
  const DWORD attrs = ::GetFileAttributesW(manifest_path.c_str());
  if (attrs == INVALID_FILE_ATTRIBUTES) {
    const DWORD err = ::GetLastError();
    if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) return;
    warnings.push_back(manifest_path.filename().string() + ": Win32 error " +
                       std::to_string(err));
    return;
  }
#else
  struct stat st {};
  if (::lstat(manifest_path.c_str(), &st) != 0) {
    if (errno == ENOENT) return;
    warnings.push_back(manifest_path.filename().string() + ": " +
                       std::strerror(errno));
    return;
  }
#endif
  std::string read_err;
  const auto text =
      ReadRegularFileBounded(manifest_path, kMaxActionManifestBytes, read_err);
  if (!text) {
    warnings.push_back(manifest_path.filename().string() + ": " + read_err);
    return;
  }
  const json doc = json::parse(text->begin(), text->end(), nullptr,
                               /*allow_exceptions=*/false);
  if (doc.is_discarded() || !doc.is_object()) {
    warnings.push_back(manifest_path.filename().string() + ": invalid JSON");
    return;
  }
  if (const auto sv = doc.find("schema_version"); sv != doc.end()) {
    if (!sv->is_number_integer() ||
        sv->get<int>() != kActionManifestSchemaVersion) {
      warnings.push_back(manifest_path.filename().string() +
                         ": unsupported schema_version");
      return;
    }
  }
  const auto act_it = doc.find("actions");
  if (act_it == doc.end() || !act_it->is_array()) {
    warnings.push_back(manifest_path.filename().string() +
                       ": missing 'actions' array");
    return;
  }
  for (const json& item : *act_it) {
    if (!item.is_object()) continue;
    const auto name_it = item.find("name");
    if (name_it == item.end() || !name_it->is_string()) continue;
    const std::string name = name_it->get<std::string>();
    if (!IsValidRoutineIdentifier(name)) continue;

    LoadedAction act;
    act.name = name;
    act.summary = item.value("summary", std::string{});
    act.subsystem = item.value("subsystem", std::string{});
    act.source = item.value("source", std::string{"auto"});
    const std::string raw_kind = item.value("kind", std::string{});
    act.kind = ParseActionKind(raw_kind, ActionKind::kManifest);
    if (const auto t_it = item.find("default_timeout_s");
        t_it != item.end() && t_it->is_number()) {
      const double t = t_it->get<double>();
      if (std::isfinite(t) && t >= 0.0) act.default_timeout_s = t;
    }
    if (const auto r_it = item.find("requirements");
        r_it != item.end() && r_it->is_array()) {
      act.has_explicit_requirements = true;
      for (const json& req : *r_it) {
        if (!req.is_string()) continue;
        AppendUniqueNonEmpty(act.requirements, req.get<std::string>());
      }
    }
    MergeDiscoveredAction(actions, std::move(act));
  }
}

}  // namespace studio::auto_builder::internal
