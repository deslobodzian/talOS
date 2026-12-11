#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/bridge/toml_patch.h"
#include "studio/http/atomic_write.h"
#include "studio/http/bounded_file.h"
#include "studio/http/path_confinement.h"
#include "studio/http/toml_text_util.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/launcher/file_digest.h"
#include "toml.hpp"

namespace studio {
namespace {

namespace fs = std::filesystem;

constexpr std::uintmax_t kMaxConfigTomlBytes = std::uintmax_t{1024} * 1024;
constexpr int kHttpOk = 200;
constexpr int kHttpBadRequest = 400;
constexpr int kHttpForbidden = 403;
constexpr int kHttpNotFound = 404;
constexpr int kHttpConflict = 409;
constexpr int kHttpInternalError = 500;
constexpr int kHttpNotImplemented = 501;

// Collects every `commissioned` and `can_id` scalar value in a TOML AST keyed
// by dotted path, used to verify save-back never alters hardware identity or
// commissioning status (REQ-SAFE-49).
void CollectProtectedAstValues(const toml::node& node, const std::string& path,
                               std::map<std::string, std::string>& out) {
  if (const auto* tbl = node.as_table()) {
    for (const auto& [k, v] : *tbl) {
      const std::string key_str{k.str()};
      const std::string next = path.empty() ? key_str : (path + "." + key_str);
      const std::string lower = studio::http::AsciiLowerCopy(key_str);
      if (lower == "commissioned" || lower == "can_id") {
        if (const auto b = v.value_exact<bool>()) {
          out[next] = *b ? "bool:true" : "bool:false";
        } else if (const auto i = v.value_exact<std::int64_t>()) {
          out[next] = "int:" + std::to_string(*i);
        } else {
          out[next] = "other";
        }
      }
      CollectProtectedAstValues(v, next, out);
    }
  } else if (const auto* arr = node.as_array()) {
    for (std::size_t idx = 0; idx < arr->size(); ++idx) {
      CollectProtectedAstValues((*arr)[idx],
                                path + "[" + std::to_string(idx) + "]", out);
    }
  }
}

bool VerifyProtectedAstUnchanged(std::string_view original_toml,
                                 std::string_view patched_toml,
                                 std::string& error) {
  try {
    const toml::table orig_doc = toml::parse(original_toml);
    const toml::table new_doc = toml::parse(patched_toml);
    std::map<std::string, std::string> orig_protected;
    std::map<std::string, std::string> new_protected;
    CollectProtectedAstValues(orig_doc, "", orig_protected);
    CollectProtectedAstValues(new_doc, "", new_protected);
    if (orig_protected != new_protected) {
      error = "refused patch that would alter commissioned or can_id";
      return false;
    }
    return true;
  } catch (const std::exception& e) {
    error = std::string{"patched TOML failed parse verification: "} + e.what();
    return false;
  }
}

bool VerifyPatchedRobotConfig(const std::string& config_path,
                              const fs::path& canonical_target,
                              std::string_view patched_toml,
                              std::string& error) {
  try {
    const auto reader = [&](const std::string& file) -> toml::table {
      std::error_code ec;
      const fs::path cand = fs::weakly_canonical(file, ec);
      if (!ec && cand == canonical_target) {
        return toml::parse(patched_toml, file);
      }
      return talos::config::detail::ParseTomlFile(file);
    };
    toml::table resolved =
        talos::config::ResolveRobotConfig(config_path, reader);
    static_cast<void>(
        talos::config::ParseRobotConfigTable(std::move(resolved)));
    return true;
  } catch (const std::exception& e) {
    error = std::string{"patched config failed validation: "} + e.what();
    return false;
  }
}

bool IsSubsystemFileDoc(const toml::table& doc, std::string_view subsystem) {
  if (const auto* header = doc["subsystem"].as_table()) {
    const auto name = (*header)["name"].value<std::string_view>();
    return !name || *name == subsystem;
  }
  return false;
}

std::string Sha256OfString(std::string_view data) {
  talos::launcher::Sha256 hash;
  hash.Update(data);
  return hash.HexDigest();
}

std::optional<std::string> ReadRegularTomlBounded(const fs::path& path,
                                                  std::string& error) {
  const auto res = studio::http::ReadBoundedFile(path, kMaxConfigTomlBytes,
                                                 {.follow_symlinks = false});
  if (res.status == studio::http::BoundedFileStatus::kTooLarge) {
    error = "TOML file exceeds 1 MiB limit";
    return std::nullopt;
  }
  if (res.status != studio::http::BoundedFileStatus::kOk) {
    error = "cannot read regular TOML file (missing or symlink)";
    return std::nullopt;
  }
  return res.body;
}

TomlPatchResult SavePatchedToml(const std::string& config_path,
                                const fs::path& write_root,
                                const TomlTargetFile& target,
                                std::string_view expected_sha256,
                                const auto& apply_patch) {
  TomlPatchResult out;
  if (write_root.empty()) {
    out.status = kHttpNotImplemented;
    out.error = "TOML save is not enabled (no writable --config-write-root)";
    return out;
  }
  const fs::path target_path{target.path};
  if (target_path.extension() != ".toml") {
    out.status = kHttpForbidden;
    out.error = "refused non-.toml target path";
    return out;
  }
  const auto confined = studio::http::ConfinePathUnderDir(
      write_root, target_path, {.require_existing_regular_file = true});
  if (!confined) {
    out.status = kHttpForbidden;
    out.error = "target TOML path escapes --config-write-root or is a symlink";
    return out;
  }

  std::string read_err;
  const auto original = ReadRegularTomlBounded(*confined, read_err);
  if (!original) {
    out.status = kHttpForbidden;
    out.error = read_err;
    return out;
  }

  const std::string live_config_sha = ComputeConfigSha256(config_path);
  const std::string live_file_sha = Sha256OfString(*original);
  if (!expected_sha256.empty() && expected_sha256 != live_config_sha &&
      expected_sha256 != live_file_sha) {
    out.status = kHttpConflict;
    out.error_code = "disk_conflict";
    out.error = "config file changed on disk; reload before saving";
    out.expected_sha256 = std::string{expected_sha256};
    out.sha256 = live_config_sha.empty() ? live_file_sha : live_config_sha;
    return out;
  }

  TomlPatchResult patched = apply_patch(*original);
  if (!patched.ok) {
    patched.target_file = confined->string();
    return patched;
  }

  std::string verify_err;
  if (!VerifyProtectedAstUnchanged(*original, patched.patched_content,
                                   verify_err)) {
    out.status = kHttpForbidden;
    out.error = verify_err;
    return out;
  }
  if (!VerifyPatchedRobotConfig(config_path, *confined, patched.patched_content,
                                verify_err)) {
    out.status = kHttpBadRequest;
    out.error = verify_err;
    return out;
  }

  const studio::http::AtomicWriteOutcome write_res =
      studio::http::AtomicWriteRegularFile(
          *confined, patched.patched_content,
          {.temp_prefix = ".talos_tuning",
           .require_existing_regular_file = true,
           .preserve_existing_mode = true,
           .fail_on_fsync_error = true,
           .fsync_parent_dir = true});
  if (!write_res.ok) {
    out.status = kHttpInternalError;
    out.error = write_res.error;
    return out;
  }

  patched.ok = true;
  patched.status = kHttpOk;
  patched.target_file = confined->string();
  const std::string updated_config_sha = ComputeConfigSha256(config_path);
  patched.sha256 = updated_config_sha.empty()
                       ? Sha256OfString(patched.patched_content)
                       : updated_config_sha;
  return patched;
}

std::optional<TomlTargetFile> LocateKeyTomlFile(const std::string& config_path,
                                                std::string_view subsystem,
                                                std::string_view key) {
  if (config_path.empty() || subsystem.empty() || key.empty()) {
    return std::nullopt;
  }
  std::optional<TomlTargetFile> best;
  const auto reader = [&](const std::string& file) {
    toml::table doc = talos::config::detail::ParseTomlFile(file);
    const bool is_sub = IsSubsystemFileDoc(doc, subsystem);
    bool sets = false;
    if (const auto* tables = doc["subsystems"].as_table()) {
      if (const auto* sub = (*tables)[subsystem].as_table()) {
        sets = static_cast<bool>(sub->at_path(key));
      }
    } else if (is_sub) {
      const auto* header = doc["subsystem"].as_table();
      sets = static_cast<bool>(doc.at_path(key)) ||
             (header != nullptr && static_cast<bool>(header->at_path(key)));
    }
    if (sets) {
      const bool has_explicit_sub_name =
          is_sub &&
          doc["subsystem"]["name"].value<std::string_view>().has_value();
      if (!best || (is_sub && has_explicit_sub_name)) {
        best = TomlTargetFile{.path = file, .subsystem_file = is_sub};
      }
    }
    return doc;
  };
  try {
    static_cast<void>(talos::config::ResolveRobotConfig(config_path, reader));
  } catch (const std::exception&) {
    return std::nullopt;
  }
  return best;
}

}  // namespace

std::vector<std::string> ResolveConfigTomlFiles(
    const std::string& config_path) {
  std::vector<std::string> files;
  if (config_path.empty()) return files;
  std::set<std::string> seen;
  const auto reader = [&](const std::string& file) {
    if (seen.insert(file).second) files.push_back(file);
    return talos::config::detail::ParseTomlFile(file);
  };
  try {
    static_cast<void>(talos::config::ResolveRobotConfig(config_path, reader));
  } catch (const std::exception&) {
    files.clear();
  }
  return files;
}

std::string ComputeConfigSha256(const std::string& config_path) {
  const std::vector<std::string> files = ResolveConfigTomlFiles(config_path);
  if (files.empty()) return {};
  if (files.size() == 1) {
    return talos::launcher::FileSha256(files.front());
  }
  std::vector<std::string> sorted = files;
  std::sort(sorted.begin(), sorted.end());
  talos::launcher::Sha256 composite;
  for (const std::string& file : sorted) {
    const std::string digest = talos::launcher::FileSha256(file);
    if (digest.empty()) return {};
    composite.Update(file);
    composite.Update("\n");
    composite.Update(digest);
    composite.Update("\n");
  }
  return composite.HexDigest();
}

std::optional<TomlTargetFile> LocateMotorTomlFile(
    const std::string& config_path, std::string_view subsystem,
    std::string_view motor_name) {
  if (motor_name.empty()) return std::nullopt;
  return LocateKeyTomlFile(config_path, subsystem,
                           "motors." + std::string{motor_name});
}

std::optional<TomlTargetFile> LocateParamTomlFile(
    const std::string& config_path, std::string_view subsystem,
    std::string_view key) {
  return LocateKeyTomlFile(config_path, subsystem, key);
}

TomlPatchResult SaveMotorTomlPatch(
    const std::string& config_path, const fs::path& write_root,
    std::string_view subsystem, std::string_view motor_name, std::uint8_t slot,
    const MotorTuningSnapshot& desired, const MotorTuningSnapshot& saved,
    std::string_view expected_sha256) {
  if (write_root.empty()) {
    return {
        .ok = false,
        .status = kHttpNotImplemented,
        .error = "TOML save is not enabled (no writable --config-write-root)"};
  }
  const auto located = LocateMotorTomlFile(config_path, subsystem, motor_name);
  if (!located) {
    return {.ok = false,
            .status = kHttpNotFound,
            .error = "cannot locate TOML file defining motor '" +
                     std::string{motor_name} + "'"};
  }
  return SavePatchedToml(config_path, write_root, *located, expected_sha256,
                         [&](std::string_view original) {
                           return PatchMotorTomlText(
                               original, located->subsystem_file, subsystem,
                               motor_name, slot, desired, saved);
                         });
}

TomlPatchResult SaveParamTomlPatch(const std::string& config_path,
                                   const fs::path& write_root,
                                   std::string_view subsystem,
                                   std::string_view key, double value,
                                   std::string_view expected_sha256) {
  if (IsForbiddenTuningParamKey(key)) {
    return {
        .ok = false,
        .status = kHttpForbidden,
        .error = "refused to patch protected key '" + std::string{key} + "'"};
  }
  if (write_root.empty()) {
    return {
        .ok = false,
        .status = kHttpNotImplemented,
        .error = "TOML save is not enabled (no writable --config-write-root)"};
  }
  const auto located = LocateParamTomlFile(config_path, subsystem, key);
  if (!located) {
    return {.ok = false,
            .status = kHttpNotFound,
            .error = "cannot locate TOML file defining parameter '" +
                     std::string{subsystem} + "." + std::string{key} + "'"};
  }
  return SavePatchedToml(config_path, write_root, *located, expected_sha256,
                         [&](std::string_view original) {
                           return PatchParamTomlText(original,
                                                     located->subsystem_file,
                                                     subsystem, key, value);
                         });
}

}  // namespace studio
