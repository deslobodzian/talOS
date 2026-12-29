#include "talOS/launcher/roster.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/launcher/file_digest.h"
#include "toml.hpp"

namespace talos::launcher {

namespace {

constexpr std::size_t kSha256HexLen = 64;
constexpr std::size_t kHashReadChunkBytes = 1U << 16;

bool IsValidSha256Hex(std::string_view hex) {
  if (hex.size() != kSha256HexLen) return false;
  for (const char c : hex) {
    const bool valid = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
    if (!valid) return false;
  }
  return true;
}

bool ComputeBundleConfigDirSha256(const std::filesystem::path& config_dir,
                                  std::string& out_digest, std::string& error) {
  std::error_code ec;
  const auto dir_stat = std::filesystem::symlink_status(config_dir, ec);
  if (ec || dir_stat.type() == std::filesystem::file_type::not_found ||
      std::filesystem::is_symlink(dir_stat) ||
      !std::filesystem::is_directory(dir_stat)) {
    error =
        "config_sha256 verification failed: bundle config directory "
        "invalid: " +
        config_dir.string();
    return false;
  }

  std::vector<std::pair<std::string, std::filesystem::path>> files;
  std::filesystem::recursive_directory_iterator it(
      config_dir, std::filesystem::directory_options::none, ec);
  if (ec) {
    error = "config_sha256 verification failed: cannot scan " +
            config_dir.string() + ": " + ec.message();
    return false;
  }
  for (; it != std::filesystem::recursive_directory_iterator{};
       it.increment(ec)) {
    if (ec) {
      error = "config_sha256 verification failed: error scanning " +
              config_dir.string() + ": " + ec.message();
      return false;
    }
    const auto st = std::filesystem::symlink_status(it->path(), ec);
    if (ec) {
      error = "config_sha256 verification failed: cannot stat " +
              it->path().string() + ": " + ec.message();
      return false;
    }
    if (std::filesystem::is_symlink(st)) {
      error = "config_sha256 verification failed: symlink not allowed in " +
              it->path().string();
      return false;
    }
    if (std::filesystem::is_directory(st)) continue;
    if (!std::filesystem::is_regular_file(st)) {
      error = "config_sha256 verification failed: non-regular entry " +
              it->path().string();
      return false;
    }
    const std::string rel =
        it->path().lexically_relative(config_dir).generic_string();
    files.emplace_back(rel, it->path());
  }
  if (files.empty()) {
    error = "config_sha256 verification failed: no config files in " +
            config_dir.string();
    return false;
  }

  std::sort(files.begin(), files.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  Sha256 hasher;
  std::array<char, kHashReadChunkBytes> chunk{};
  for (const auto& [rel, file_path] : files) {
    std::ifstream in(file_path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
      error = "config_sha256 verification failed: cannot read " +
              file_path.string();
      return false;
    }
    const std::ifstream::pos_type end_pos = in.tellg();
    if (end_pos < 0) {
      error = "config_sha256 verification failed: cannot size " +
              file_path.string();
      return false;
    }
    const auto byte_len = static_cast<std::uint64_t>(end_pos);
    in.seekg(0, std::ios::beg);
    if (!in.good()) {
      error = "config_sha256 verification failed: cannot seek " +
              file_path.string();
      return false;
    }
    // Matches bundle_builder.py hash_staged_config_bytes: `rel\0len\0bytes`.
    std::string header = rel;
    header.push_back('\0');
    header += std::to_string(byte_len);
    header.push_back('\0');
    hasher.Update(header);

    std::uint64_t read_total = 0;
    while (in.read(chunk.data(), chunk.size()) || in.gcount() > 0) {
      const auto n = static_cast<std::size_t>(in.gcount());
      hasher.Update(reinterpret_cast<const unsigned char*>(chunk.data()), n);
      read_total += n;
    }
    if (!in.eof() || read_total != byte_len) {
      error = "config_sha256 verification failed: truncated read on " +
              file_path.string();
      return false;
    }
  }
  out_digest = hasher.HexDigest();
  return true;
}

bool VerifyManifestFileDigest(const toml::node* digest_node,
                              const std::filesystem::path& resolved_path,
                              std::string_view field,
                              const std::filesystem::path& manifest_path,
                              std::string& error) {
  if (digest_node == nullptr) return true;
  const auto expected = digest_node->value<std::string>();
  if (!expected || !IsValidSha256Hex(*expected)) {
    error = manifest_path.string() + ": invalid " + std::string{field} +
            " (expected 64 lowercase hex characters)";
    return false;
  }
  std::error_code ec;
  const auto st = std::filesystem::symlink_status(resolved_path, ec);
  if (ec || std::filesystem::is_symlink(st) ||
      !std::filesystem::is_regular_file(st)) {
    error = manifest_path.string() + ": " + std::string{field} +
            " target is not a regular file: " + resolved_path.string();
    return false;
  }
  const std::string actual = FileSha256(resolved_path.string());
  if (actual.empty()) {
    error = manifest_path.string() + ": cannot hash " + std::string{field} +
            " file: " + resolved_path.string();
    return false;
  }
  if (actual != *expected) {
    error = manifest_path.string() + ": " + std::string{field} +
            " mismatch for " + resolved_path.string() + ": expected " +
            *expected + ", got " + actual;
    return false;
  }
  return true;
}

std::optional<std::string> ReadFileContents(const std::filesystem::path& path) {
  std::error_code ec;
  if (!std::filesystem::is_regular_file(path, ec)) return std::nullopt;
  std::ifstream input(path);
  if (!input.is_open()) return std::nullopt;
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

std::optional<std::string> ReadMappingBesideExecutable(
    const std::filesystem::path& exe_path) {
  if (exe_path.empty()) return std::nullopt;
  const std::string base = exe_path.string();
  if (auto content = ReadFileContents(
          std::filesystem::path{base + ".runfiles"} / "_repo_mapping")) {
    return content;
  }
  return ReadFileContents(std::filesystem::path{base + ".repo_mapping"});
}

std::filesystem::path CurrentExecutablePath() {
#ifdef _WIN32
  std::wstring buffer(MAX_PATH, L'\0');
  for (;;) {
    const DWORD len = ::GetModuleFileNameW(nullptr, buffer.data(),
                                           static_cast<DWORD>(buffer.size()));
    if (len == 0) return {};
    if (len < buffer.size()) {
      buffer.resize(len);
      return std::filesystem::path{buffer};
    }
    buffer.resize(buffer.size() * 2);
  }
#elif defined(__APPLE__)
  uint32_t size = 0;
  _NSGetExecutablePath(nullptr, &size);
  if (size == 0) return {};
  std::string buffer(size, '\0');
  if (_NSGetExecutablePath(buffer.data(), &size) != 0) return {};
  return std::filesystem::path{buffer.c_str()};
#elif defined(__linux__)
  std::error_code ec;
  auto path = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (ec) return {};
  return path;
#else
  return {};
#endif
}

bool IsExecutablePath(const std::string& path) {
  if (path.empty()) return false;
#ifdef _WIN32
  std::error_code ec;
  return std::filesystem::is_regular_file(std::filesystem::path{path}, ec) &&
         !ec;
#else
  return ::access(path.c_str(), X_OK) == 0;
#endif
}

std::string MaybeAppendExeSuffix(std::string path) {
#ifdef _WIN32
  if (path.empty() || path.ends_with(".exe")) return path;
  std::error_code ec;
  if (!std::filesystem::is_regular_file(std::filesystem::path{path}, ec) &&
      std::filesystem::is_regular_file(std::filesystem::path{path + ".exe"},
                                       ec)) {
    path += ".exe";
  }
#endif
  return path;
}

bool ResolveBundleSubpath(const std::filesystem::path& root,
                          std::string_view raw, std::string_view field,
                          const std::filesystem::path& manifest_path,
                          std::filesystem::path& out, std::string& error) {
  const std::filesystem::path rel{raw};
  if (raw.empty() || rel.is_absolute() || rel.has_root_path()) {
    error = manifest_path.string() + ": " + std::string{field} +
            " must be a relative path inside the bundle: " + std::string{raw};
    return false;
  }
  const std::filesystem::path norm = rel.lexically_normal();
  if (norm.empty() || *norm.begin() == "..") {
    error = manifest_path.string() + ": " + std::string{field} +
            " escapes bundle directory: " + std::string{raw};
    return false;
  }
  out = root / norm;
  return true;
}

}  // namespace

RepoMapping ParseRepoMapping(std::string_view content) {
  RepoMapping mapping;
  std::size_t pos = 0;
  while (pos < content.size()) {
    const std::size_t nl = content.find('\n', pos);
    std::string_view line = nl == std::string_view::npos
                                ? content.substr(pos)
                                : content.substr(pos, nl - pos);
    pos = nl == std::string_view::npos ? content.size() : nl + 1;
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    const std::size_t first_comma = line.find(',');
    if (first_comma == std::string_view::npos) continue;
    const std::size_t second_comma = line.find(',', first_comma + 1);
    if (second_comma == std::string_view::npos) continue;
    // Only 3-column rows for the main repository (empty source_canonical).
    if (line.find(',', second_comma + 1) != std::string_view::npos) continue;
    const std::string_view source = line.substr(0, first_comma);
    const std::string_view apparent =
        line.substr(first_comma + 1, second_comma - first_comma - 1);
    const std::string_view canonical = line.substr(second_comma + 1);
    if (source.empty() && !apparent.empty() && !canonical.empty()) {
      mapping.emplace(std::string{apparent}, std::string{canonical});
    }
  }
  return mapping;
}

RepoMapping LoadRepoMapping(std::string_view argv0) {
  if (!argv0.empty()) {
    if (auto content =
            ReadMappingBesideExecutable(std::filesystem::path{argv0})) {
      return ParseRepoMapping(*content);
    }
    return {};
  }
  if (const char* runfiles_dir = std::getenv("RUNFILES_DIR");
      runfiles_dir != nullptr && *runfiles_dir != '\0') {
    if (auto content = ReadFileContents(std::filesystem::path{runfiles_dir} /
                                        "_repo_mapping")) {
      return ParseRepoMapping(*content);
    }
    return {};
  }
  if (auto content = ReadMappingBesideExecutable(CurrentExecutablePath())) {
    return ParseRepoMapping(*content);
  }
  return {};
}

bool LoadBundle(LauncherOptions& options, std::string& error) {
  std::error_code ec;
  std::string next_bundle_dir = options.bundle_dir;
  if (next_bundle_dir.empty()) {
    // A working directory holding no entry of that name is no bundle. One
    // holding an entry that cannot be used (a dangling link, a directory) is
    // refused below for its reason, as under --bundle, rather than read as
    // absent and launched as something else. A lookup that fails (a working
    // directory the launcher may not search) cannot tell: with --config the
    // launch is what --config names; without it, it is refused for the error.
    const auto manifest = std::filesystem::symlink_status(kBundleManifest, ec);
    if (manifest.type() == std::filesystem::file_type::not_found) return true;
    if (ec) {
      if (!options.config_path.empty()) return true;
      error = "cannot access ./" + std::string{kBundleManifest} + ": " +
              ec.message() + "; pass --bundle or --config";
      return false;
    }
    next_bundle_dir = ".";
  }

  // status() reports a missing path both as file_type::not_found and in `ec`,
  // so not_found is read before `ec` is taken for an access error.
  const std::filesystem::path root{next_bundle_dir};
  const auto root_status = std::filesystem::status(root, ec);
  if (root_status.type() == std::filesystem::file_type::not_found) {
    error = "bundle directory does not exist: " + next_bundle_dir;
    return false;
  }
  if (ec) {
    error = "cannot access bundle directory " + next_bundle_dir + ": " +
            ec.message();
    return false;
  }
  if (!std::filesystem::is_directory(root_status)) {
    error = "bundle path is not a directory: " + next_bundle_dir;
    return false;
  }

  // Every talos_bundle writes a manifest: a directory without one is not a
  // bundle.
  const std::filesystem::path manifest_path = root / kBundleManifest;
  const auto manifest_status = std::filesystem::status(manifest_path, ec);
  if (manifest_status.type() == std::filesystem::file_type::not_found) {
    std::error_code link_ec;
    if (std::filesystem::is_symlink(manifest_path, link_ec)) {
      error = manifest_path.string() +
              " is a symlink to a file that does not exist";
    } else {
      error = "not a talOS bundle: no " + std::string{kBundleManifest} +
              " in " + next_bundle_dir;
    }
    return false;
  }
  if (ec) {
    error = "cannot access " + manifest_path.string() + ": " + ec.message();
    return false;
  }
  if (!std::filesystem::is_regular_file(manifest_status)) {
    error = manifest_path.string() + " is not a regular file";
    return false;
  }
  toml::table manifest;
  try {
    manifest = toml::parse_file(manifest_path.string());
  } catch (const toml::parse_error& e) {
    error = "cannot read " + manifest_path.string() + ": " +
            std::string{e.description()};
    return false;
  }

  // Every talos_bundle names its config (bundle_builder.py has written
  // config_path since its first TOML manifest), so a manifest that does not
  // was not written by one. --config, when given, still picks the config.
  const auto config = manifest["config_path"].value<std::string>();
  if (!config) {
    error = manifest_path.string() +
            " names no config_path: not written by talos_bundle";
    return false;
  }
  std::filesystem::path resolved_config;
  if (!ResolveBundleSubpath(root, *config, "config_path", manifest_path,
                            resolved_config, error)) {
    return false;
  }

  LauncherOptions staged = options;
  staged.bundle_dir = next_bundle_dir;
  if (staged.config_path.empty()) {
    staged.config_path = resolved_config.string();
  }
  if (const auto* config_sha_node = manifest.get("config_sha256")) {
    const auto expected_sha = config_sha_node->value<std::string>();
    if (!expected_sha || !IsValidSha256Hex(*expected_sha)) {
      error = manifest_path.string() +
              ": invalid config_sha256 (expected 64 lowercase hex characters)";
      return false;
    }
    std::string actual_sha;
    if (!ComputeBundleConfigDirSha256(root / "config", actual_sha, error)) {
      return false;
    }
    if (actual_sha != *expected_sha) {
      error = manifest_path.string() + ": config_sha256 mismatch: expected " +
              *expected_sha + ", got " + actual_sha;
      return false;
    }
    staged.bundle_config_sha256 = *expected_sha;
  }
  staged.bundle_git_revision = manifest["git_revision"].value_or(std::string{});
  staged.bundle_git_dirty = manifest["git_dirty"].value_or(false);
  staged.bundle_talos_git_revision =
      manifest["talos_git_revision"].value_or(std::string{});
  staged.bundle_talos_git_dirty = manifest["talos_git_dirty"].value_or(false);

  if (const auto* nodes = manifest["nodes"].as_array()) {
    for (const auto& entry : *nodes) {
      const auto* node = entry.as_table();
      if (node == nullptr) continue;
      const auto name = (*node)["name"].value<std::string>();
      if (!name) continue;
      std::vector<std::string> keys{*name};
      if (const auto* targets = (*node)["targets"].as_array()) {
        for (const auto& target : *targets) {
          if (auto label = target.value<std::string>()) keys.push_back(*label);
        }
      }
      const auto* bin_sha_node = node->get("binary_sha256");
      const auto binary = (*node)["binary"].value<std::string>();
      if (bin_sha_node != nullptr && !binary) {
        error = manifest_path.string() + ": node '" + *name +
                "' sets binary_sha256 without binary";
        return false;
      }
      if (binary) {
        std::filesystem::path resolved;
        if (!ResolveBundleSubpath(root, *binary, "nodes.binary", manifest_path,
                                  resolved, error)) {
          return false;
        }
        if (!VerifyManifestFileDigest(bin_sha_node, resolved,
                                      "nodes.binary_sha256", manifest_path,
                                      error)) {
          return false;
        }
        const std::string path = resolved.string();
        for (const auto& key : keys) {
          staged.binary_overrides[key] = path;
        }
      }
    }
  }

  if (const auto* studio = manifest["studio"].as_table()) {
    const auto bridge = (*studio)["bridge"].value<std::string>();
    const auto webroot = (*studio)["webroot"].value<std::string>();
    if (!bridge || !webroot) {
      error = manifest_path.string() +
              ": [studio] needs both `bridge` and `webroot`";
      return false;
    }
    std::filesystem::path resolved_bridge;
    if (!ResolveBundleSubpath(root, *bridge, "[studio].bridge", manifest_path,
                              resolved_bridge, error)) {
      return false;
    }
    if (!VerifyManifestFileDigest((*studio).get("bridge_sha256"),
                                  resolved_bridge, "[studio].bridge_sha256",
                                  manifest_path, error)) {
      return false;
    }
    std::filesystem::path resolved_webroot;
    if (!ResolveBundleSubpath(root, *webroot, "[studio].webroot", manifest_path,
                              resolved_webroot, error)) {
      return false;
    }
    const std::string path = resolved_bridge.string();
    staged.binary_overrides[std::string{kStudioBridgeName}] = path;
    if (const auto* targets = (*studio)["targets"].as_array()) {
      for (const auto& target : *targets) {
        if (auto label = target.value<std::string>()) {
          staged.binary_overrides[*label] = path;
        }
      }
    }
    staged.bundle_has_studio = true;
    const auto abs_webroot = std::filesystem::absolute(resolved_webroot, ec);
    if (ec) {
      error = "cannot resolve studio webroot " + resolved_webroot.string() +
              ": " + ec.message();
      return false;
    }
    staged.bundle_studio_webroot = abs_webroot.lexically_normal().string();
  }

  options = std::move(staged);
  return true;
}

std::string NormalizeTargetKey(std::string_view target,
                               const RepoMapping& repo_mapping) {
  std::string_view rest = target;
  bool canonical = false;
  if (rest.starts_with("@@")) {
    canonical = true;
    rest.remove_prefix(2);
  } else if (rest.starts_with("@")) {
    rest.remove_prefix(1);
  } else {
    return std::string{target};
  }
  const std::size_t slashes = rest.find("//");
  if (slashes == std::string_view::npos) return std::string{target};
  const std::string_view repo = rest.substr(0, slashes);
  const std::string_view path = rest.substr(slashes + 2);
  if (repo.find_first_of("@/:") != std::string_view::npos) {
    return std::string{target};
  }
  if (!canonical) {
    if (repo.empty()) return std::string{target};
    if (const auto it = repo_mapping.find(std::string{repo});
        it != repo_mapping.end()) {
      if (it->second == "_main") return "//" + std::string{path};
      return it->second + "//" + std::string{path};
    }
  } else {
    if (repo.empty() || repo == "_main") return "//" + std::string{path};
    for (const auto& [apparent, mapped] : repo_mapping) {
      if (mapped == repo) {
        return std::string{repo} + "//" + std::string{path};
      }
    }
  }
  // Fallback when `_repo_mapping` does not cover this repository: strip
  // Bazel 8 (`+`) or Bazel 7 (`~`) canonical suffixes so `@wrist` and
  // `@@wrist+` / `@@wrist~` compare equal.
  std::string_view base = repo;
  if (const std::size_t sep = base.find_first_of("+~");
      sep != std::string_view::npos) {
    base = base.substr(0, sep);
  }
  if (base.empty()) return std::string{target};
  return std::string{base} + "//" + std::string{path};
}

std::string NormalizeTargetKey(std::string_view target) {
  return NormalizeTargetKey(target, LoadRepoMapping());
}

std::string ResolveBinary(const std::string& target_or_path,
                          const std::map<std::string, std::string>& overrides,
                          const RepoMapping& repo_mapping) {
  const std::string want = NormalizeTargetKey(target_or_path, repo_mapping);
  for (const auto& [key, path] : overrides) {
    if (NormalizeTargetKey(key, repo_mapping) == want) {
      return MaybeAppendExeSuffix(path);
    }
  }
  if (target_or_path.starts_with("@")) {
    const bool canonical = target_or_path.starts_with("@@");
    const std::size_t repo_start = canonical ? 2 : 1;
    const std::size_t slashes = target_or_path.find("//", repo_start);
    const std::size_t colon = slashes == std::string::npos
                                  ? std::string::npos
                                  : target_or_path.find(':', slashes + 2);
    if (slashes == std::string::npos || colon == std::string::npos ||
        (!canonical && slashes == repo_start)) {
      return target_or_path;
    }
    std::string repo = target_or_path.substr(repo_start, slashes - repo_start);
    if (!canonical) {
      if (const auto it = repo_mapping.find(repo); it != repo_mapping.end()) {
        repo = it->second;
      } else if (!repo.ends_with('+') && !repo.ends_with('~')) {
        // Fallback when no `_repo_mapping` covers this repo: Bazel 8 Bzlmod
        // places apparent `@repo` under `bazel-bin/external/<repo>+/`.
        repo += '+';
      }
    }
    std::string subpath = target_or_path.substr(slashes + 2);
    if (subpath.starts_with(':')) {
      subpath.erase(0, 1);
    } else {
      std::replace(subpath.begin(), subpath.end(), ':', '/');
    }
    if (repo.empty() || repo == "_main") {
      return MaybeAppendExeSuffix("bazel-bin/" + subpath);
    }
    return MaybeAppendExeSuffix("bazel-bin/external/" + repo + "/" + subpath);
  }
  if (!target_or_path.starts_with("//"))
    return MaybeAppendExeSuffix(target_or_path);
  std::string subpath = target_or_path.substr(2);
  if (subpath.starts_with(':')) {
    subpath.erase(0, 1);
  } else {
    std::replace(subpath.begin(), subpath.end(), ':', '/');
  }
  return MaybeAppendExeSuffix("bazel-bin/" + subpath);
}

std::string ResolveBinary(const std::string& target_or_path,
                          const std::map<std::string, std::string>& overrides) {
  return ResolveBinary(target_or_path, overrides, LoadRepoMapping());
}

namespace {

NodeSpec MakeNodeSpecWithMapping(std::string_view name,
                                 const std::string& target,
                                 const LauncherOptions& options,
                                 const RepoMapping& repo_mapping,
                                 bool studio_bridge = false) {
  NodeSpec spec{std::string{name}, target,
                ResolveBinary(target, options.binary_overrides, repo_mapping)};
  spec.studio_bridge = studio_bridge;
  if (studio_bridge) spec.critical = false;
  if (!IsExecutablePath(spec.binary_path) &&
      (studio_bridge || name != kStudioBridgeName)) {
    auto it = options.binary_overrides.find(spec.name);
    if (it != options.binary_overrides.end()) spec.binary_path = it->second;
  }
  return spec;
}

}  // namespace

NodeSpec MakeNodeSpec(std::string_view name, const std::string& target,
                      const LauncherOptions& options, bool studio_bridge) {
  const RepoMapping repo_mapping =
      options.repo_mapping ? *options.repo_mapping : LoadRepoMapping();
  return MakeNodeSpecWithMapping(name, target, options, repo_mapping,
                                 studio_bridge);
}

std::vector<NodeSpec> DiscoverNodes(const config::RobotConfig& robot_config,
                                    const LauncherOptions& options) {
  const RepoMapping repo_mapping =
      options.repo_mapping ? *options.repo_mapping : LoadRepoMapping();
  std::vector<NodeSpec> specs;
  const auto robot_string = [&](std::string_view key) {
    return talos::config::TomlData(robot_config)["robot"][key]
        .value<std::string>();
  };

  // 1. The hardware bridge.
  specs.push_back(MakeNodeSpecWithMapping(
      kHardwareNodeName,
      robot_string("hardware_node").value_or("//talOS/bridge:hardware_node"),
      options, repo_mapping));
  specs.back().extra_args = ControllerArgs(robot_config, options);

  // 2. Subsystems.
  if (const auto* subsystems =
          talos::config::TomlData(robot_config)["subsystems"].as_table()) {
    for (auto&& [key, value] : *subsystems) {
      if (const auto* table = value.as_table()) {
        if (auto node = (*table)["node"].value<std::string>()) {
          auto spec =
              MakeNodeSpecWithMapping(key.str(), *node, options, repo_mapping);
          spec.critical = (*table)["critical"].value_or(true);
          if (const auto* devices =
                  robot_config.GetDevices(std::string{key.str()})) {
            spec.owns_actuators = devices->owns_actuators();
          }
          specs.push_back(std::move(spec));
        }
      }
    }
  }

  // 3. The sim gateway stands in for a controller processor, so which binary
  // that is belongs to the robot config, not to the framework.
  if (options.start_sim_gateway && options.simulation) {
    if (auto gateway = robot_string("sim_gateway")) {
      specs.push_back(MakeNodeSpecWithMapping(kSimGatewayName, *gateway,
                                              options, repo_mapping));
      specs.back().sim_gateway = true;
      specs.back().extra_args = SimulatorArgs(robot_config, options);
    }
  }

  // 4. The Studio bridge: a viewer named by [studio], in any session, so a
  // deployed robot is viewable too (an observer: see StudioBridge). A bundle
  // without Studio has none; probing a binary it lacks would fail the graph.
  if (options.start_studio_bridge && !BundleWithoutStudio(options)) {
    specs.push_back(MakeNodeSpecWithMapping(
        kStudioBridgeName, robot_config.studio.bridge, options, repo_mapping,
        /*studio_bridge=*/true));
  }
  return specs;
}

bool BundleWithoutStudio(const LauncherOptions& options) {
  return !options.bundle_dir.empty() && !options.bundle_has_studio;
}

std::string EffectiveRemoteAddress(const config::RobotConfig& config,
                                   const LauncherOptions& options) {
  return config::ResolveControllerAddress(config, options.remote);
}

std::string EffectiveLocalAddress(const config::RobotConfig& config,
                                  const LauncherOptions& options) {
  return config::ResolveLocalAddress(config, options.local_address);
}

uint16_t EffectiveRemotePort(const config::RobotConfig& config,
                             const LauncherOptions& options) {
  return config::ResolveControllerPort(config, options.remote_port);
}

uint16_t EffectiveLocalPort(const config::RobotConfig& config,
                            const LauncherOptions& options) {
  return config::ResolveLocalPort(config, options.local_port);
}

std::vector<std::string> ControllerArgs(const config::RobotConfig& config,
                                        const LauncherOptions& options) {
  std::vector<std::string> args{
      "--remote",      EffectiveRemoteAddress(config, options),
      "--remote-port", std::to_string(EffectiveRemotePort(config, options)),
      "--local-port",  std::to_string(EffectiveLocalPort(config, options))};
  if (const std::string local_address = EffectiveLocalAddress(config, options);
      !local_address.empty()) {
    args.emplace_back("--local-address");
    args.push_back(local_address);
  }
  return args;
}

std::vector<std::string> SimulatorArgs(const config::RobotConfig& config,
                                       const LauncherOptions& options) {
  std::vector<std::string> args{
      "--port", std::to_string(EffectiveRemotePort(config, options)),
      "--remote-port", std::to_string(EffectiveLocalPort(config, options))};
  args.insert(args.end(), options.sim_gateway_args.begin(),
              options.sim_gateway_args.end());
  return args;
}

bool IsSimulatorPortArg(std::string_view arg) {
  return arg == "--port" || arg == "--remote-port";
}

bool HasSimulatorScheduleStartArg(const std::vector<std::string>& args) {
  return std::any_of(args.begin(), args.end(), [](const std::string& arg) {
    return arg == "--schedule-start-file" ||
           arg.starts_with("--schedule-start-file=");
  });
}

bool HasSimulatorSimSceneOutArg(const std::vector<std::string>& args) {
  return std::any_of(args.begin(), args.end(), [](const std::string& arg) {
    return arg == "--sim-scene-out" || arg.starts_with("--sim-scene-out=");
  });
}

bool HasSimulatorSimDsArg(const std::vector<std::string>& args) {
  return std::any_of(args.begin(), args.end(), [](const std::string& arg) {
    return arg == "--sim-ds-port" || arg.starts_with("--sim-ds-port=") ||
           arg == "--sim-ds-port-file" ||
           arg.starts_with("--sim-ds-port-file=");
  });
}

uint16_t EffectiveStudioHttpPort(const config::RobotConfig& config,
                                 const LauncherOptions& options) {
  return options.studio_http_port.value_or(config.studio.http_port);
}

std::string EffectiveStudioWebroot(const config::RobotConfig& config,
                                   const LauncherOptions& options) {
  const std::string& configured = config.studio.webroot;
  if (!options.bundle_has_studio ||
      std::filesystem::path{configured}.is_absolute()) {
    return configured;
  }
  return options.bundle_studio_webroot;
}

}  // namespace talos::launcher
