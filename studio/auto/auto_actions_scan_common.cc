#include "studio/auto/auto_actions_scan_common.h"

#include <sys/stat.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;

void CollectFilesBounded(const fs::path& dir, int depth,
                         const SourceScanConfig& config,
                         std::set<fs::path>& visited_dirs,
                         std::set<fs::path>& seen_files,
                         std::vector<fs::path>& out_files) {
  if (depth > config.max_depth || out_files.size() >= config.max_files) return;
  struct stat dir_st {};
  if (::lstat(dir.c_str(), &dir_st) != 0 || S_ISLNK(dir_st.st_mode) ||
      !S_ISDIR(dir_st.st_mode)) {
    return;
  }
  std::error_code ec;
  const fs::path canon_dir = fs::weakly_canonical(dir, ec);
  if (ec || !visited_dirs.insert(canon_dir).second) return;

  std::vector<fs::path> entries;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    entries.push_back(entry.path());
  }
  std::sort(entries.begin(), entries.end());
  for (const fs::path& p : entries) {
    if (out_files.size() >= config.max_files) break;
    struct stat st {};
    if (::lstat(p.c_str(), &st) != 0 || S_ISLNK(st.st_mode)) continue;
    if (S_ISDIR(st.st_mode)) {
      if (!config.skip_dir || !config.skip_dir(p.filename().string())) {
        CollectFilesBounded(p, depth + 1, config, visited_dirs, seen_files,
                            out_files);
      }
    } else if (S_ISREG(st.st_mode) && config.accept_file(p)) {
      const fs::path canon_file = fs::weakly_canonical(p, ec);
      if (!ec && seen_files.insert(canon_file).second) {
        out_files.push_back(p);
      }
    }
  }
}

}  // namespace

std::optional<double> ParseNonNegativeDoubleLiteral(std::string_view text,
                                                    bool allow_underscores,
                                                    bool allow_float_suffix) {
  if (text.empty()) return std::nullopt;
  if (allow_float_suffix && (text.back() == 'f' || text.back() == 'F')) {
    text.remove_suffix(1);
    if (text.empty()) return std::nullopt;
  }
  std::string cleaned;
  cleaned.reserve(text.size());
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (allow_underscores && c == '_' && i > 0 && i + 1 < text.size()) {
      continue;
    }
    if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' ||
        c == '+' || c == '-') {
      cleaned.push_back(c);
    } else {
      return std::nullopt;
    }
  }
  if (cleaned.empty() || cleaned.front() == '-') return std::nullopt;
  char* end = nullptr;
  errno = 0;
  const double v = std::strtod(cleaned.c_str(), &end);
  if (errno == ERANGE || end != cleaned.c_str() + cleaned.size() ||
      !std::isfinite(v) || v < 0.0) {
    return std::nullopt;
  }
  return v;
}

void AppendUniqueNonEmpty(std::vector<std::string>& out, std::string value) {
  if (value.empty()) return;
  if (std::find(out.begin(), out.end(), value) == out.end()) {
    out.push_back(std::move(value));
  }
}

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

void MergeDiscoveredActions(std::vector<LoadedAction>& actions,
                            std::vector<LoadedAction>& file_actions) {
  for (LoadedAction& act : file_actions) {
    MergeDiscoveredAction(actions, std::move(act));
  }
}

void ApplyExplicitActionRequirements(std::string_view target,
                                     const std::vector<std::string>& reqs,
                                     std::vector<LoadedAction>& file_actions,
                                     std::vector<LoadedAction>& actions) {
  for (LoadedAction& act : file_actions) {
    if (act.name == target) {
      act.requirements = reqs;
      act.has_explicit_requirements = true;
      return;
    }
  }
  for (LoadedAction& act : actions) {
    if (act.name == target && !act.has_explicit_requirements) {
      act.requirements = reqs;
      act.has_explicit_requirements = true;
      return;
    }
  }
}

void DiscoverSourceActions(const fs::path& robot_dir,
                           std::span<const fs::path> scan_roots,
                           const SourceScanConfig& config,
                           std::vector<LoadedAction>& actions,
                           std::vector<std::string>& warnings) {
  std::set<fs::path> visited_dirs;
  std::set<fs::path> seen_files;
  std::vector<fs::path> files;
  for (const fs::path& root : scan_roots) {
    if (files.size() >= config.max_files) break;
    CollectFilesBounded(root, 0, config, visited_dirs, seen_files, files);
  }
  std::sort(files.begin(), files.end());
  for (const fs::path& file : files) {
    std::string read_err;
    const std::string rel = file.lexically_relative(robot_dir).generic_string();
    if (const auto text =
            ReadRegularFileBounded(file, config.max_file_bytes, read_err)) {
      config.scan_source(*text, rel, actions);
    } else {
      warnings.push_back(rel + ": skipped " +
                         std::string{config.language_label} + " action scan (" +
                         read_err + ")");
    }
  }
}

}  // namespace studio::auto_builder::internal
