#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/bridge/static_files.h"
#include "studio/review/session_internal.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/log/log_reader.h"

namespace studio::review::detail {
namespace {

namespace fs = std::filesystem;
namespace tlog = talos::event::log;
using talos::event::EventKind;

constexpr std::string_view kHardwareStatusTopic = "/hw/status";
constexpr std::uint8_t kUtf8ContinuationMask = 0xC0u;
constexpr std::uint8_t kUtf8ContinuationValue = 0x80u;
constexpr std::uint64_t kMaxProtocolVersion = 0xFFFFu;

// Truncates `text` to at most `max_bytes` bytes without splitting a multi-byte
// UTF-8 sequence.
std::string TruncateUtf8(std::string_view text, std::size_t max_bytes) {
  if (text.size() <= max_bytes) return std::string{text};
  std::size_t len = max_bytes;
  while (len > 0 && (static_cast<unsigned char>(text[len]) &
                     kUtf8ContinuationMask) == kUtf8ContinuationValue) {
    --len;
  }
  return std::string{text.substr(0, len)};
}

// Resolves `target` strictly within `session_dir` (`canonical_root` is
// fs::canonical(session_dir)), rejecting any symlink leaf, any symlink
// directory component inside `session_dir`, non-regular files, and any path
// escaping `canonical_root` (REQ-OPS-42, REQ-SAFE-35).
std::optional<fs::path> ConfinedRegularFile(const fs::path& session_dir,
                                            const fs::path& canonical_root,
                                            const fs::path& target) {
  std::error_code ec;
  const fs::path abs_dir = fs::absolute(session_dir, ec).lexically_normal();
  if (ec) return std::nullopt;
  const fs::path path = target.is_absolute() ? target : abs_dir / target;
  const fs::file_status leaf_st = fs::symlink_status(path, ec);
  if (ec || fs::is_symlink(leaf_st) || !fs::is_regular_file(leaf_st)) {
    return std::nullopt;
  }
  fs::path canonical_path = fs::canonical(path, ec);
  if (ec) return std::nullopt;
  const fs::path rel = canonical_path.lexically_relative(canonical_root);
  if (rel.empty() || rel == "." || rel.is_absolute() || *rel.begin() == "..") {
    return std::nullopt;
  }
  // Reject any symlink component inside the session directory (while allowing
  // OS-level symlink ancestors above `session_dir`, e.g. /var -> /private/var).
  const fs::path norm = path.lexically_normal();
  fs::path check_base;
  fs::path check_rel = norm.lexically_relative(abs_dir);
  if (!check_rel.empty() && !check_rel.is_absolute() &&
      *check_rel.begin() != "..") {
    check_base = abs_dir;
  } else {
    check_rel = norm.lexically_relative(canonical_root);
    if (check_rel.empty() || check_rel.is_absolute() ||
        *check_rel.begin() == "..") {
      return std::nullopt;
    }
    check_base = canonical_root;
  }
  fs::path cur = check_base;
  for (const fs::path& part : check_rel) {
    cur /= part;
    const fs::file_status st = fs::symlink_status(cur, ec);
    if (ec || fs::is_symlink(st)) return std::nullopt;
  }
  return canonical_path;
}

// Reads a confined, non-symlink regular TOML file up to kMaxConfigBytes
// without hanging on FIFOs or device nodes or allocating unbounded memory
// (REQ-OPS-42, REQ-SAFE-35).
std::optional<toml::table> ReadBoundedToml(const fs::path& path) {
  const auto content = ReadBoundedRegularFile(path, kMaxConfigBytes);
  if (!content) return std::nullopt;
  try {
    return toml::parse(*content, path.string());
  } catch (const toml::parse_error&) {
    return std::nullopt;
  }
}

// Extracts `[studio] pose_topic` from `config_path` confined within
// `session_dir` (following at most one direct top-level `include`, also
// confined within `session_dir`, without following symlinks or expanding
// subsystem manifests). Returns std::nullopt on any missing, symlinked,
// out-of-session, non-regular, oversized, or unparseable file.
std::optional<std::string> ReadPoseTopicFromConfig(
    const fs::path& session_dir, const fs::path& config_path) {
  const auto extract =
      [](const toml::table& tbl,
         bool& explicit_invalid) -> std::optional<std::string> {
    if (!tbl.contains("studio")) return std::nullopt;
    const auto* studio = tbl["studio"].as_table();
    if (studio == nullptr) {
      explicit_invalid = true;
      return std::nullopt;
    }
    if (!studio->contains("pose_topic")) return std::nullopt;
    auto val = (*studio)["pose_topic"].value_exact<std::string>();
    if (!val || val->empty()) {
      explicit_invalid = true;
      return std::nullopt;
    }
    return val;
  };

  std::error_code ec;
  const fs::path canonical_root = fs::canonical(session_dir, ec);
  if (ec) return std::nullopt;
  const auto confined_root =
      ConfinedRegularFile(session_dir, canonical_root, config_path);
  if (!confined_root) return std::nullopt;
  const auto root = ReadBoundedToml(*confined_root);
  if (!root) return std::nullopt;
  bool explicit_invalid = false;
  if (auto pose = extract(*root, explicit_invalid)) return pose;
  if (explicit_invalid) return std::nullopt;

  if (root->contains("include")) {
    const auto inc = (*root)["include"].value_exact<std::string>();
    if (!inc || inc->empty()) return std::nullopt;
    const fs::path base_dir = confined_root->parent_path();
    const fs::path inc_rel{*inc};
    const fs::path inc_path = inc_rel.is_absolute() || base_dir.empty()
                                  ? inc_rel
                                  : base_dir / inc_rel;
    const auto confined_inc =
        ConfinedRegularFile(session_dir, canonical_root, inc_path);
    if (!confined_inc) return std::nullopt;
    const auto base = ReadBoundedToml(*confined_inc);
    if (!base) return std::nullopt;
    return extract(*base, explicit_invalid);
  }
  return std::nullopt;
}

bool ReadManifestInt(const nlohmann::json& object, std::string_view key,
                     std::int64_t& out) {
  const auto it = object.find(key);
  if (it == object.end()) return false;
  if (it->is_number_integer()) {
    if (it->is_number_unsigned() &&
        it->get<std::uint64_t>() >
            static_cast<std::uint64_t>(
                std::numeric_limits<std::int64_t>::max())) {
      return false;
    }
    out = it->get<std::int64_t>();
    return true;
  }
  if (it->is_string()) {
    const std::string& text = it->get_ref<const std::string&>();
    const auto [end, ec] =
        std::from_chars(text.data(), text.data() + text.size(), out);
    return ec == std::errc{} && end == text.data() + text.size() &&
           !text.empty();
  }
  return false;
}

bool RunLess(const RunInterval& a, const RunInterval& b) {
  const std::int64_t a_end =
      a.end_ns.value_or(std::numeric_limits<std::int64_t>::max());
  const std::int64_t b_end =
      b.end_ns.value_or(std::numeric_limits<std::int64_t>::max());
  return std::tie(a.start_ns, a.node, a_end, a.reason) <
         std::tie(b.start_ns, b.node, b_end, b.reason);
}

void ReadManifestRuns(const nlohmann::json& manifest,
                      std::int64_t origin_wall_ns,
                      std::vector<RunInterval>& runs,
                      std::uint64_t& runs_dropped) {
  if (!manifest.is_object()) return;
  const auto nodes = manifest.find("nodes");
  if (nodes == manifest.end() || !nodes->is_array()) return;
  for (const auto& node : *nodes) {
    if (!node.is_object()) continue;
    const auto name_it = node.find("name");
    if (name_it == node.end() || !name_it->is_string()) continue;
    const std::string node_name = TruncateUtf8(
        name_it->get_ref<const std::string&>(), kMaxRunStringBytes);
    std::int64_t node_dropped = 0;
    if (ReadManifestInt(node, "runs_dropped", node_dropped) &&
        node_dropped > 0) {
      SaturatingAdd(runs_dropped, static_cast<std::uint64_t>(node_dropped));
    }
    const auto node_runs = node.find("runs");
    if (node_runs == node.end() || !node_runs->is_array()) continue;
    for (const auto& run : *node_runs) {
      if (!run.is_object()) continue;
      std::int64_t start_wall_ns = 0;
      if (!ReadManifestInt(run, "start_wall_ns", start_wall_ns) ||
          start_wall_ns <= 0) {
        continue;
      }
      const auto reason_it = run.find("reason");
      if (reason_it == run.end() || !reason_it->is_string()) continue;
      std::int64_t end_wall_ns = 0;
      (void)ReadManifestInt(run, "end_wall_ns", end_wall_ns);
      const std::int64_t start_ns =
          ClampedSubI64(start_wall_ns, origin_wall_ns, 0);
      std::optional<std::int64_t> end_ns;
      if (end_wall_ns > 0) {
        end_ns =
            std::max(start_ns, ClampedSubI64(end_wall_ns, origin_wall_ns, 0));
      }
      RunInterval item{node_name, start_ns, end_ns,
                       TruncateUtf8(reason_it->get_ref<const std::string&>(),
                                    kMaxRunStringBytes)};
      if (runs.size() < kMaxTimelineRuns) {
        runs.push_back(std::move(item));
        if (runs.size() == kMaxTimelineRuns) {
          std::make_heap(runs.begin(), runs.end(), RunLess);
        }
      } else {
        SaturatingAdd(runs_dropped, 1);
        if (RunLess(item, runs.front())) {
          std::pop_heap(runs.begin(), runs.end(), RunLess);
          runs.back() = std::move(item);
          std::push_heap(runs.begin(), runs.end(), RunLess);
        }
      }
    }
  }
  std::sort(runs.begin(), runs.end(), RunLess);
  runs.shrink_to_fit();
}

// The protocol_version_id of the first /hw/status SEND in `path` within its
// first second of records, matching hardware_record.cc's
// RecordedProtocolVersion without scanning the directory again.
std::optional<std::uint16_t> FirstBridgeStatusVersion(const std::string& path) {
  try {
    tlog::WindowedLogReader reader{path};
    std::optional<std::uint16_t> id;
    std::optional<talos::launcher::ProtocolVersionField> version_field;
    for (const auto& source : reader.manifest()) {
      if (source.kind == talos::event::SourceKind::SENDER &&
          source.name == kHardwareStatusTopic) {
        version_field = talos::launcher::ResolveProtocolVersionField(
            source.schema.bfbs, source.schema.name, source.message_bytes);
        if (version_field) id = source.id;
        break;
      }
    }
    if (!id || !version_field) return std::nullopt;
    tlog::LogReader::Record record;
    std::optional<std::int64_t> first_ns;
    while (reader.next(record)) {
      if (!first_ns) first_ns = record.header.event_time_ns;
      if (record.header.event_time_ns > *first_ns &&
          static_cast<std::uint64_t>(record.header.event_time_ns) -
                  static_cast<std::uint64_t>(*first_ns) >
              static_cast<std::uint64_t>(kBridgeStatusSearchNs)) {
        return std::nullopt;
      }
      if (record.header.source_id != *id ||
          record.header.kind != static_cast<std::uint16_t>(EventKind::SEND)) {
        continue;
      }
      return talos::launcher::ReadProtocolVersion(*version_field,
                                                  record.payload);
    }
  } catch (const std::exception&) {
    return std::nullopt;
  }
  return std::nullopt;
}

}  // namespace

// Lists regular, non-symlink `.tlog` files directly inside non-symlink `dir`,
// verified with O_NOFOLLOW | O_NONBLOCK and fstat(S_ISREG) so symlinks and
// FIFOs never escape confinement or hang Session::Open (REQ-OPS-41, REQ-OPS-42,
// REQ-SAFE-35).
std::vector<std::string> SessionLogFiles(const fs::path& dir) {
  std::error_code ec;
  const fs::file_status dir_st = fs::symlink_status(dir, ec);
  if (ec || fs::is_symlink(dir_st) || !fs::is_directory(dir_st)) {
    return {};
  }
  std::vector<std::string> paths;
  for (fs::directory_iterator it{dir, ec};
       !ec && it != fs::directory_iterator{}; it.increment(ec)) {
    if (it->path().extension() != ".tlog") continue;
    std::error_code entry_ec;
    const fs::file_status st = it->symlink_status(entry_ec);
    if (entry_ec || fs::is_symlink(st) || !fs::is_regular_file(st)) continue;
    const int fd = ::open(it->path().c_str(),
                          O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) continue;
    struct stat sb {};
    const bool regular = (::fstat(fd, &sb) == 0) && S_ISREG(sb.st_mode);
    ::close(fd);
    if (!regular) continue;
    paths.push_back(it->path().string());
  }
  std::sort(paths.begin(), paths.end());
  return paths;
}

SessionManifestMetadata LoadSessionManifest(const fs::path& dir) {
  SessionManifestMetadata result;
  auto manifest_text =
      ReadBoundedRegularFile(dir / "manifest.json", kMaxManifestBytes);
  if (!manifest_text) return result;
  auto parsed = nlohmann::json::parse(*manifest_text, nullptr,
                                      /*allow_exceptions=*/false);
  if (!parsed.is_object()) return result;

  const auto ver_it = parsed.find("hardware_protocol_version");
  if (ver_it != parsed.end() && ver_it->is_number_integer()) {
    if (ver_it->is_number_unsigned()) {
      const auto ver = ver_it->get<std::uint64_t>();
      if (ver >= 1 && ver <= kMaxProtocolVersion) {
        result.hardware_protocol_version = static_cast<std::uint16_t>(ver);
      }
    } else {
      const auto ver = ver_it->get<std::int64_t>();
      if (ver >= 1 && ver <= static_cast<std::int64_t>(kMaxProtocolVersion)) {
        result.hardware_protocol_version = static_cast<std::uint16_t>(ver);
      }
    }
  }
  const auto cfg_it = parsed.find("config_path");
  if (cfg_it != parsed.end() && cfg_it->is_string()) {
    result.config_path = cfg_it->get_ref<const std::string&>();
  }
  result.raw_json = std::move(*manifest_text);
  return result;
}

talos::launcher::HardwareProtocolCheck BuildHardwareProtocolCheck(
    const fs::path& dir, const std::vector<std::string>& paths,
    std::optional<std::uint16_t> manifest_protocol_version) {
  talos::launcher::RecordedProtocol recorded;
  recorded.manifest = manifest_protocol_version;
  for (const std::string& log_path : paths) {
    const auto version = FirstBridgeStatusVersion(log_path);
    if (version && std::find(recorded.bridge.begin(), recorded.bridge.end(),
                             *version) == recorded.bridge.end()) {
      recorded.bridge.push_back(*version);
    }
  }
  if (const std::string line = recorded.Disagreement(); !line.empty()) {
    std::cerr << "studio_review: " << dir.string() << ": " << line << '\n';
  }
  return talos::launcher::HardwareProtocolCheck{std::move(recorded)};
}

std::int64_t ComputeOriginWallNs(const std::vector<LogFile>& files) {
  std::optional<std::pair<std::int64_t, std::int64_t>> origin;
  for (const LogFile& log_file : files) {
    const tlog::WindowedLogReader reader{log_file.path};
    const std::int64_t monotonic_ns = reader.start_time().nanos();
    const std::int64_t wall_ns = reader.start_wall_ns();
    if (!origin || monotonic_ns < origin->first) {
      origin = {monotonic_ns, wall_ns};
    }
  }
  if (!origin) return 0;
  return ClampedSubI64(origin->second, origin->first,
                       std::numeric_limits<std::int64_t>::min());
}

void ApplySessionManifest(const fs::path& dir,
                          const SessionManifestMetadata& manifest,
                          std::int64_t origin_wall_ns,
                          std::vector<RunInterval>& runs,
                          std::uint64_t& runs_dropped,
                          std::string& pose_topic) {
  if (manifest.raw_json.empty()) return;
  auto parsed = nlohmann::json::parse(manifest.raw_json, nullptr,
                                      /*allow_exceptions=*/false);
  if (parsed.is_object()) {
    ReadManifestRuns(parsed, origin_wall_ns, runs, runs_dropped);
  }
  if (!manifest.config_path.empty()) {
    if (auto pose = ReadPoseTopicFromConfig(dir, manifest.config_path)) {
      pose_topic = std::move(*pose);
    }
  }
}

}  // namespace studio::review::detail
