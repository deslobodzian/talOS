#include "studio/auto/auto_api.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/bridge/static_files.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/trajectory/routine_grammar.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/spatial_path_eval.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;
using talos::trajectory::AllianceFlip;
using talos::trajectory::EvaluateSpatialPath;
using talos::trajectory::FieldDimensions;
using talos::trajectory::ParseRoutineStep;
using talos::trajectory::ParseSpatialPathSpec;
using talos::trajectory::RoutineStepKind;
using talos::trajectory::SerializeSpatialPathSpec;
using talos::trajectory::SpatialObstacle;
using talos::trajectory::SpatialPath;
using talos::trajectory::SpatialPathEvaluation;
using talos::trajectory::SpatialPathSpec;
using talos::trajectory::SpatialWaypointSpec;
using talos::trajectory::SpatialZoneSpec;
using talos::trajectory::SwerveDynamicModel;

constexpr std::string_view kLoopbackNames[] = {"127.0.0.1", "localhost",
                                               "[::1]"};

struct ScopedFd {
  int fd = -1;
  explicit ScopedFd(int f = -1) noexcept : fd(f) {}
  ~ScopedFd() { reset(); }
  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;
  void reset(int next = -1) noexcept {
    if (fd >= 0) ::close(fd);
    fd = next;
  }
  int release() noexcept {
    const int out = fd;
    fd = -1;
    return out;
  }
};

int LoopbackPort(std::string_view text) {
  for (const std::string_view name : kLoopbackNames) {
    if (!text.starts_with(name) || text.size() <= name.size() + 1 ||
        text[name.size()] != ':') {
      continue;
    }
    const std::string_view digits = text.substr(name.size() + 1);
    int port = -1;
    const auto [end, error] =
        std::from_chars(digits.data(), digits.data() + digits.size(), port);
    if (error != std::errc{} || end != digits.data() + digits.size() ||
        digits.front() == '0' || port < 1 || port > 65535) {
      return -1;
    }
    return port;
  }
  return -1;
}

Response JsonResponse(int status, const json& payload) {
  return {status, "application/json; charset=utf-8", payload.dump()};
}

Response PlainResponse(int status, std::string message) {
  return {status, "text/plain; charset=utf-8", std::move(message) + "\n"};
}

std::string ReadWholeFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string UrlDecode(std::string_view raw) {
  std::string out;
  out.reserve(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const char c = raw[i];
    if (c == '+') {
      out.push_back(' ');
    } else if (c == '%' && i + 2 < raw.size()) {
      auto hex = [](char ch) -> int {
        if (ch >= '0' && ch <= '9') return ch - '0';
        if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
        if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
        return -1;
      };
      const int hi = hex(raw[i + 1]);
      const int lo = hex(raw[i + 2]);
      if (hi >= 0 && lo >= 0) {
        out.push_back(static_cast<char>((hi << 4) | lo));
        i += 2;
      } else {
        out.push_back(c);
      }
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key) {
  std::size_t pos = 0;
  while (pos <= query.size()) {
    const std::size_t amp = query.find('&', pos);
    const std::string_view pair = amp == std::string_view::npos
                                      ? query.substr(pos)
                                      : query.substr(pos, amp - pos);
    const std::size_t eq = pair.find('=');
    const std::string_view k =
        eq == std::string_view::npos ? pair : pair.substr(0, eq);
    if (k == key) {
      if (eq == std::string_view::npos) return std::string{};
      return UrlDecode(pair.substr(eq + 1));
    }
    if (amp == std::string_view::npos) break;
    pos = amp + 1;
  }
  return std::nullopt;
}

// Converts a C++ SpatialPathSpec into the exact UI JSON schema expected by
// `studio/auto/web/src/types.ts` (heading_rad, max_speed_mps, max_accel_mps2).
json SpecToUiJson(const SpatialPathSpec& spec) {
  json waypoints = json::array();
  for (const SpatialWaypointSpec& wp : spec.waypoints) {
    json jw = {
        {"x_m", wp.x_m},
        {"y_m", wp.y_m},
        {"heading_rad", wp.yaw_rad},
    };
    if (wp.tangent_rad) jw["tangent_rad"] = *wp.tangent_rad;
    if (wp.tangent_strength) jw["tangent_strength"] = *wp.tangent_strength;
    if (wp.stop) jw["stop"] = true;
    if (wp.stop_dwell_s) jw["stop_dwell_s"] = *wp.stop_dwell_s;
    if (wp.provenance) {
      jw["provenance"] = {
          {"source", wp.provenance->source},
          {"timestamp_iso", wp.provenance->timestamp_iso},
          {"pose_std_m", wp.provenance->pose_std_m},
      };
    }
    waypoints.push_back(std::move(jw));
  }

  json zones = json::array();
  for (std::size_t i = 0; i < spec.zones.size(); ++i) {
    const SpatialZoneSpec& z = spec.zones[i];
    json jz = {
        {"name", z.name.empty() ? ("zone_" + std::to_string(i + 1)) : z.name},
        {"s_start_m", z.s_start_m},
        {"s_end_m", z.s_end_m},
    };
    if (z.max_linear_mps) jz["max_speed_mps"] = *z.max_linear_mps;
    if (z.max_linear_accel_mps2)
      jz["max_accel_mps2"] = *z.max_linear_accel_mps2;
    if (z.corridor_m) jz["corridor_m"] = *z.corridor_m;
    zones.push_back(std::move(jz));
  }

  json obstacles = json::array();
  for (std::size_t i = 0; i < spec.obstacles.size(); ++i) {
    const SpatialObstacle& o = spec.obstacles[i];
    obstacles.push_back({
        {"name",
         o.name.empty() ? ("obstacle_" + std::to_string(i + 1)) : o.name},
        {"x_m", o.x_m},
        {"y_m", o.y_m},
        {"radius_m", o.radius_m},
    });
  }

  json events = json::array();
  for (const auto& ev : spec.events) {
    events.push_back({
        {"name", ev.name},
        {"s_m", ev.s_m},
        {"action", ev.action.empty() ? ev.name : ev.action},
    });
  }

  return {
      {"version", talos::trajectory::kSpatialPathSchemaVersion},
      {"name", spec.name.empty() ? "unnamed_path" : spec.name},
      {"sample_spacing_m", spec.sample_spacing_m},
      {"default_corridor_m", spec.default_corridor_m},
      {"default_max_speed_mps", spec.default_max_speed_mps},
      {"default_max_accel_mps2", spec.default_max_accel_mps2},
      {"waypoints", std::move(waypoints)},
      {"zones", std::move(zones)},
      {"obstacles", std::move(obstacles)},
      {"events", std::move(events)},
  };
}

std::string EscapeTomlString(std::string_view text) {
  std::string out;
  out.reserve(text.size() + 4);
  for (const char c : text) {
    if (c == '\\' || c == '"') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

std::string FormatFixed(double v, int prec) {
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  if (n <= 0) return "0";
  return std::string(buf, static_cast<std::size_t>(n));
}

std::string FormatRoutineTomlSnippet(const std::string& name,
                                     const std::vector<std::string>& steps,
                                     bool has_start_pose, double start_x_m,
                                     double start_y_m, double start_yaw_rad) {
  std::string out = "[subsystem.routine." + name + "]\n";
  if (has_start_pose) {
    out += "start_x_m = " + FormatFixed(start_x_m, 3) + "\n";
    out += "start_y_m = " + FormatFixed(start_y_m, 3) + "\n";
    out += "start_yaw_rad = " + FormatFixed(start_yaw_rad, 4) + "\n";
  }
  out += "steps = [\n";
  for (const std::string& step : steps) {
    out += "  \"" + EscapeTomlString(step) + "\",\n";
  }
  out += "]\n";
  return out;
}

std::vector<std::string> SplitLines(std::string_view text) {
  std::vector<std::string> lines;
  std::size_t start = 0;
  while (start < text.size()) {
    std::size_t nl = text.find('\n', start);
    if (nl == std::string_view::npos) nl = text.size();
    std::string line(text.substr(start, nl - start));
    if (!line.empty() && line.back() == '\r') line.pop_back();
    lines.push_back(std::move(line));
    start = nl < text.size() ? nl + 1 : nl;
  }
  return lines;
}

std::string TrimCopy(std::string_view sv) {
  std::size_t a = 0;
  while (a < sv.size() &&
         std::isspace(static_cast<unsigned char>(sv[a])) != 0) {
    ++a;
  }
  std::size_t b = sv.size();
  while (b > a && std::isspace(static_cast<unsigned char>(sv[b - 1])) != 0) {
    --b;
  }
  return std::string(sv.substr(a, b - a));
}

std::string PatchAutonomousTomlPreservingComments(
    std::string_view original_toml, const std::string& routine_name,
    const std::string& snippet) {
  const std::string header = "[subsystem.routine." + routine_name + "]";
  const std::vector<std::string> orig = SplitLines(original_toml);
  const std::vector<std::string> snip = SplitLines(snippet);

  std::size_t start_idx = orig.size();
  for (std::size_t i = 0; i < orig.size(); ++i) {
    if (TrimCopy(orig[i]) == header) {
      start_idx = i;
      break;
    }
  }
  if (start_idx == orig.size()) {
    std::string out(original_toml);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) {
      out.pop_back();
    }
    if (!out.empty()) out += "\n\n";
    out += snippet;
    return out;
  }

  std::size_t end_idx = orig.size();
  for (std::size_t i = start_idx + 1; i < orig.size(); ++i) {
    const std::string trimmed = TrimCopy(orig[i]);
    if (trimmed.size() >= 2 && trimmed.front() == '[' &&
        trimmed.back() == ']') {
      end_idx = i;
      break;
    }
  }
  // Keep trailing blank lines and comments attached to the next section intact.
  std::size_t block_end = end_idx;
  while (block_end > start_idx + 1) {
    const std::string prev = TrimCopy(orig[block_end - 1]);
    if (prev.empty() || prev.front() == '#') {
      --block_end;
    } else {
      break;
    }
  }

  std::string out;
  for (std::size_t i = 0; i < start_idx; ++i) {
    out += orig[i] + "\n";
  }
  for (const std::string& line : snip) {
    out += line + "\n";
  }
  for (std::size_t i = block_end; i < orig.size(); ++i) {
    out += orig[i] + "\n";
  }
  return out;
}

std::string BuildUnifiedDiff(const std::string& file_path,
                             std::string_view before_text,
                             std::string_view after_text,
                             std::size_t context_lines = 3) {
  if (before_text == after_text) {
    return "--- a/" + file_path + "\n+++ b/" + file_path +
           "\n(no changes against disk)\n";
  }
  const std::vector<std::string> a = SplitLines(before_text);
  const std::vector<std::string> b = SplitLines(after_text);
  const std::size_t m = a.size();
  const std::size_t n = b.size();

  // Bounded LCS table (autonomous.toml files are small configs).
  std::vector<std::vector<int>> dp(m + 1, std::vector<int>(n + 1, 0));
  for (std::size_t i = m; i-- > 0;) {
    for (std::size_t j = n; j-- > 0;) {
      if (a[i] == b[j]) {
        dp[i][j] = dp[i + 1][j + 1] + 1;
      } else {
        dp[i][j] = std::max(dp[i + 1][j], dp[i][j + 1]);
      }
    }
  }

  struct Op {
    char kind;
    std::string line;
    std::size_t a_line;
    std::size_t b_line;
  };
  std::vector<Op> ops;
  std::size_t i = 0;
  std::size_t j = 0;
  while (i < m && j < n) {
    if (a[i] == b[j]) {
      ops.push_back({' ', a[i], i + 1, j + 1});
      ++i;
      ++j;
    } else if (dp[i + 1][j] >= dp[i][j + 1]) {
      ops.push_back({'-', a[i], i + 1, j + 1});
      ++i;
    } else {
      ops.push_back({'+', b[j], i + 1, j + 1});
      ++j;
    }
  }
  while (i < m) {
    ops.push_back({'-', a[i], i + 1, j + 1});
    ++i;
  }
  while (j < n) {
    ops.push_back({'+', b[j], i + 1, j + 1});
    ++j;
  }

  std::vector<std::size_t> changed;
  for (std::size_t idx = 0; idx < ops.size(); ++idx) {
    if (ops[idx].kind != ' ') changed.push_back(idx);
  }
  if (changed.empty()) {
    return "--- a/" + file_path + "\n+++ b/" + file_path +
           "\n(no changes against disk)\n";
  }

  std::vector<std::pair<std::size_t, std::size_t>> ranges;
  for (const std::size_t idx : changed) {
    const std::size_t start = idx > context_lines ? idx - context_lines : 0;
    const std::size_t end = std::min(ops.size() - 1, idx + context_lines);
    if (!ranges.empty() && start <= ranges.back().second + 1) {
      ranges.back().second = std::max(ranges.back().second, end);
    } else {
      ranges.emplace_back(start, end);
    }
  }

  std::string out = "--- a/" + file_path + "\n+++ b/" + file_path + "\n";
  for (const auto& [start, end] : ranges) {
    const std::size_t a_start = ops[start].a_line;
    const std::size_t b_start = ops[start].b_line;
    std::size_t a_count = 0;
    std::size_t b_count = 0;
    for (std::size_t k = start; k <= end; ++k) {
      if (ops[k].kind != '+') ++a_count;
      if (ops[k].kind != '-') ++b_count;
    }
    out += "@@ -" + std::to_string(a_start) + "," + std::to_string(a_count) +
           " +" + std::to_string(b_start) + "," + std::to_string(b_count) +
           " @@\n";
    for (std::size_t k = start; k <= end; ++k) {
      out.push_back(ops[k].kind);
      out += ops[k].line + "\n";
    }
  }
  return out;
}

SpatialPathSpec BuildDemoCycleSpec() {
  SpatialPathSpec spec;
  spec.name = "center_cycle";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.42;
  spec.default_max_speed_mps = 3.2;
  spec.default_max_accel_mps2 = 3.0;
  spec.waypoints = {
      {1.8, 4.1, 0.0, std::nullopt, 0.55, 1.5, true, 0.35, std::nullopt},
      {4.8, 6.1, 0.15, std::nullopt, 0.18, 1.6, false, std::nullopt,
       std::nullopt},
      {8.6, 6.2, 0.0, std::nullopt, -0.35, 1.6, true, 0.45, std::nullopt},
      {11.4, 3.9, -1.8, std::nullopt, -1.85, 1.6, false, std::nullopt,
       std::nullopt},
      {7.4, 1.9, 3.14159, std::nullopt, 2.95, 1.7, false, std::nullopt,
       std::nullopt},
      {2.1, 2.2, 3.14159, std::nullopt, 3.14159, 1.4, true, 0.40, std::nullopt},
  };
  spec.zones = {
      {"pickup_approach", 5.5, 8.2, 2.2, std::nullopt, 0.28},
  };
  spec.obstacles = {
      {6.1, 4.1, 0.48, "center_pillar"},
      {9.0, 4.1, 0.42, "mid_barrier"},
  };
  spec.events = {
      {"intake_deploy", 2.2, "intake_on"},
      {"arm_stage", 7.4, "arm_ready"},
      {"score_release", 17.5, "launch_piece"},
  };
  return spec;
}

SpatialPathSpec BuildDemoSprintSpec() {
  SpatialPathSpec spec;
  spec.name = "side_sprint";
  spec.sample_spacing_m = 0.1;
  spec.default_corridor_m = 0.40;
  spec.default_max_speed_mps = 4.8;
  spec.default_max_accel_mps2 = 6.0;
  spec.waypoints = {
      {1.7, 6.6, 0.0, std::nullopt, 0.0, 1.3, true, 0.15, std::nullopt},
      {5.8, 6.8, 0.0, std::nullopt, -0.1, 1.2, false, std::nullopt,
       std::nullopt},
      {6.7, 5.2, -1.4, std::nullopt, -1.6, 0.85, false, std::nullopt,
       std::nullopt},
      {4.4, 4.7, 3.14159, std::nullopt, 3.14159, 1.1, true, 0.30, std::nullopt},
  };
  spec.obstacles = {
      {5.6, 5.6, 0.42, "center_pillar"},
  };
  spec.events = {
      {"intake_open", 2.2, "intake_on"},
      {"launch_now", 7.4, "launch_piece"},
  };
  return spec;
}

std::filesystem::path DiscoverConfigPath(const fs::path& robot_dir,
                                         const fs::path& explicit_config) {
  if (!explicit_config.empty()) return explicit_config;
  const fs::path candidates[] = {
      robot_dir / "main_processor" / "configuration" / "robot.toml",
      robot_dir / "configuration" / "robot.toml",
      robot_dir / "robot.toml",
  };
  std::error_code ec;
  for (const fs::path& candidate : candidates) {
    if (fs::is_regular_file(candidate, ec)) return candidate;
  }
  throw std::runtime_error("cannot find robot.toml under --robot-dir " +
                           robot_dir.string() +
                           " (checked main_processor/configuration/robot.toml, "
                           "configuration/robot.toml, robot.toml)");
}

// Reads an existing symlink target chain check: returns true iff every
// component inside `root` stays inside canonical `root` with no escaping
// symlinks.
bool PathStaysInsideDir(const fs::path& canonical_root,
                        const fs::path& candidate_abs) {
  std::error_code ec;
  const fs::path rel = candidate_abs.lexically_relative(canonical_root);
  if (rel.empty() || rel.is_absolute()) return false;
  fs::path current = canonical_root;
  for (const fs::path& part : rel) {
    const std::string s = part.string();
    if (s.empty() || s == "." || s == "..") return false;
    current /= part;
    struct stat st {};
    if (::lstat(current.c_str(), &st) == 0) {
      if (S_ISLNK(st.st_mode)) return false;
    } else if (errno != ENOENT) {
      return false;
    }
  }
  const fs::path parent_canon =
      fs::weakly_canonical(candidate_abs.parent_path(), ec);
  if (ec) return false;
  const fs::path root_with_sep = canonical_root / "";
  const fs::path parent_with_sep = parent_canon / "";
  const std::string rstr = root_with_sep.generic_string();
  const std::string pstr = parent_with_sep.generic_string();
  return pstr.starts_with(rstr);
}

int RemainingMs(std::chrono::steady_clock::time_point deadline) {
  const auto now = std::chrono::steady_clock::now();
  if (now >= deadline) return 0;
  return static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
          .count());
}

}  // namespace

// --- HTTP Host / Origin / Static helpers ------------------------------------

bool AllowedHost(std::string_view host, std::uint16_t port) {
  constexpr std::uint16_t kHttpPort = 80;
  if (port == kHttpPort &&
      std::find(std::begin(kLoopbackNames), std::end(kLoopbackNames), host) !=
          std::end(kLoopbackNames)) {
    return true;
  }
  return LoopbackPort(host) == port;
}

std::string AllowedOrigin(std::string_view origin) {
  constexpr std::string_view kScheme = "http://";
  if (!origin.starts_with(kScheme)) return {};
  return LoopbackPort(origin.substr(kScheme.size())) > 0 ? std::string{origin}
                                                         : std::string{};
}

bool IsJsonContentType(std::string_view content_type) {
  const std::size_t semi = content_type.find(';');
  const std::string media =
      TrimCopy(semi == std::string_view::npos ? content_type
                                              : content_type.substr(0, semi));
  if (media.size() != std::string_view("application/json").size()) return false;
  static constexpr std::string_view kExpected = "application/json";
  for (std::size_t i = 0; i < kExpected.size(); ++i) {
    if (std::tolower(static_cast<unsigned char>(media[i])) != kExpected[i]) {
      return false;
    }
  }
  return true;
}

std::string ExtractManifestTargetQuery(std::string_view query) {
  const auto target = QueryParam(query, "target");
  return target ? *target : std::string{};
}

Response StaticFile(const fs::path& root, std::string_view url) {
  const std::string_view mapped =
      (url == "/" || url == "/auto" || url == "/auto/") ? "/auto.html" : url;
  const studio::StaticFileResult result = studio::ReadStaticFile(
      root, mapped, {.containment = studio::Containment::kLexical});
  switch (result.status) {
    case 200:
      return {200, std::string{result.content_type}, result.body};
    case 400:
      return PlainResponse(400, "bad path");
    case 413:
      return PlainResponse(413, "too large");
    default:
      return PlainResponse(404, "not found");
  }
}

// --- FIPS 180-4 SHA-256 -----------------------------------------------------

std::string Sha256Hex(std::string_view data) {
  static constexpr std::array<std::uint32_t, 64> kK = {
      0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu,
      0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u, 0xd807aa98u, 0x12835b01u,
      0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u,
      0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
      0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u,
      0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u,
      0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
      0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
      0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u,
      0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u, 0x1e376c08u,
      0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu,
      0x682e6ff3u, 0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
      0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
  };
  auto rotr = [](std::uint32_t x, unsigned n) noexcept -> std::uint32_t {
    return (x >> n) | (x << (32u - n));
  };

  std::array<std::uint32_t, 8> h = {
      0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
      0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
  };

  const std::uint64_t bit_len = static_cast<std::uint64_t>(data.size()) * 8u;
  const std::size_t pad_len = (data.size() + 9u + 63u) & ~std::size_t{63u};
  std::vector<std::uint8_t> buf(pad_len, 0u);
  if (!data.empty()) {
    std::memcpy(buf.data(), data.data(), data.size());
  }
  buf[data.size()] = 0x80u;
  for (int i = 0; i < 8; ++i) {
    buf[pad_len - 1u - static_cast<std::size_t>(i)] =
        static_cast<std::uint8_t>((bit_len >> (i * 8)) & 0xffu);
  }

  std::array<std::uint32_t, 64> w{};
  for (std::size_t off = 0; off < pad_len; off += 64u) {
    for (std::size_t i = 0; i < 16u; ++i) {
      const std::size_t p = off + i * 4u;
      w[i] = (static_cast<std::uint32_t>(buf[p]) << 24u) |
             (static_cast<std::uint32_t>(buf[p + 1u]) << 16u) |
             (static_cast<std::uint32_t>(buf[p + 2u]) << 8u) |
             static_cast<std::uint32_t>(buf[p + 3u]);
    }
    for (std::size_t i = 16u; i < 64u; ++i) {
      const std::uint32_t s0 =
          rotr(w[i - 15u], 7u) ^ rotr(w[i - 15u], 18u) ^ (w[i - 15u] >> 3u);
      const std::uint32_t s1 =
          rotr(w[i - 2u], 17u) ^ rotr(w[i - 2u], 19u) ^ (w[i - 2u] >> 10u);
      w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    std::uint32_t a = h[0];
    std::uint32_t b = h[1];
    std::uint32_t c = h[2];
    std::uint32_t d = h[3];
    std::uint32_t e = h[4];
    std::uint32_t f = h[5];
    std::uint32_t g = h[6];
    std::uint32_t hh = h[7];
    for (std::size_t i = 0; i < 64u; ++i) {
      const std::uint32_t s1 = rotr(e, 6u) ^ rotr(e, 11u) ^ rotr(e, 25u);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t t1 = hh + s1 + ch + kK[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2u) ^ rotr(a, 13u) ^ rotr(a, 22u);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  static constexpr char kHex[] = "0123456789abcdef";
  std::string hex;
  hex.reserve(64);
  for (const std::uint32_t word : h) {
    for (int shift = 28; shift >= 0; shift -= 4) {
      hex.push_back(kHex[(word >> static_cast<unsigned>(shift)) & 0xfu]);
    }
  }
  return hex;
}

// --- Bounded POSIX HTTP/1.0 GET /manifest.json ------------------------------

bool ParseManifestTarget(std::string_view target, std::string& host_out,
                         std::uint16_t& port_out) {
  if (target.empty() || target.size() > 255) return false;
  for (const unsigned char ch : target) {
    if (ch <= 0x20u || ch >= 0x7fu || ch == '/' || ch == '?' || ch == '#' ||
        ch == '@' || ch == '\\') {
      return false;
    }
  }

  std::string_view host_part;
  std::string_view port_part;
  if (target.front() == '[') {
    const std::size_t close = target.find(']');
    if (close == std::string_view::npos || close + 2 >= target.size() ||
        target[close + 1] != ':') {
      return false;
    }
    host_part = target.substr(1, close - 1);
    port_part = target.substr(close + 2);
  } else {
    const std::size_t colon = target.rfind(':');
    if (colon == std::string_view::npos || colon == 0 ||
        colon + 1 >= target.size()) {
      return false;
    }
    if (target.find(':') != colon) return false;  // unbracketed IPv6
    host_part = target.substr(0, colon);
    port_part = target.substr(colon + 1);
  }
  if (host_part.empty() || port_part.empty() || port_part.front() == '0') {
    return false;
  }
  int port = 0;
  const auto [end, err] = std::from_chars(
      port_part.data(), port_part.data() + port_part.size(), port);
  if (err != std::errc{} || end != port_part.data() + port_part.size() ||
      port < 1 || port > 65535) {
    return false;
  }
  host_out = std::string(host_part);
  port_out = static_cast<std::uint16_t>(port);
  return true;
}

RawManifestFetch FetchRobotManifestRaw(std::string_view target, int timeout_ms,
                                       std::size_t max_bytes) {
  RawManifestFetch out;
  std::string host;
  std::uint16_t port = 0;
  if (!ParseManifestTarget(target, host, port)) {
    out.error = "invalid target (expected host:port)";
    return out;
  }

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* res = nullptr;
  const std::string port_str = std::to_string(port);
  const int gai = ::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res);
  if (gai != 0 || res == nullptr) {
    out.error =
        std::string("cannot resolve target ") + host + ": " + gai_strerror(gai);
    return out;
  }

  ScopedFd sock;
  std::string last_connect_err = "connection failed";
  for (addrinfo* ai = res; ai != nullptr; ai = ai->ai_next) {
    ScopedFd candidate(
        ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol));
    if (candidate.fd < 0) continue;
    const int flags = ::fcntl(candidate.fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(candidate.fd, F_SETFL, flags | O_NONBLOCK) < 0) {
      continue;
    }
    const int rc = ::connect(candidate.fd, ai->ai_addr, ai->ai_addrlen);
    if (rc == 0) {
      sock.reset(candidate.release());
      break;
    }
    if (errno == EINPROGRESS) {
      int prc = 0;
      do {
        const int rem = RemainingMs(deadline);
        if (rem <= 0) {
          prc = 0;
          break;
        }
        pollfd pfd{candidate.fd, POLLOUT, 0};
        prc = ::poll(&pfd, 1, rem);
      } while (prc < 0 && errno == EINTR);
      if (prc > 0) {
        int so_err = 0;
        socklen_t len = sizeof(so_err);
        if (::getsockopt(candidate.fd, SOL_SOCKET, SO_ERROR, &so_err, &len) ==
                0 &&
            so_err == 0) {
          sock.reset(candidate.release());
          break;
        }
        last_connect_err =
            std::string("connect failed: ") + std::strerror(so_err);
      } else if (prc == 0) {
        last_connect_err = "timed out connecting to " + std::string(target);
      } else {
        last_connect_err = std::string("poll error: ") + std::strerror(errno);
      }
    } else {
      last_connect_err = std::string("connect failed: ") + std::strerror(errno);
    }
  }
  ::freeaddrinfo(res);

  if (sock.fd < 0) {
    out.error = last_connect_err;
    return out;
  }

  const std::string request =
      "GET /manifest.json HTTP/1.0\r\nHost: " + std::string(target) +
      "\r\nConnection: close\r\n\r\n";
  std::size_t sent = 0;
  while (sent < request.size()) {
    int prc = 0;
    do {
      const int rem = RemainingMs(deadline);
      if (rem <= 0) {
        prc = 0;
        break;
      }
      pollfd pfd{sock.fd, POLLOUT, 0};
      prc = ::poll(&pfd, 1, rem);
    } while (prc < 0 && errno == EINTR);
    if (prc <= 0) {
      out.error = prc == 0
                      ? ("timed out sending request to " + std::string(target))
                      : (std::string("poll error: ") + std::strerror(errno));
      return out;
    }
    const ssize_t n =
        ::send(sock.fd, request.data() + sent, request.size() - sent, 0);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
      out.error = std::string("send error: ") + std::strerror(errno);
      return out;
    }
    sent += static_cast<std::size_t>(n);
  }

  // Read strictly bounded HTTP response (headers + body <= max_bytes + 16 KiB).
  constexpr std::size_t kMaxHeaderBytes = 16384;
  const std::size_t raw_cap = max_bytes + kMaxHeaderBytes;
  std::string raw;
  char chunk[8192];
  while (true) {
    const int rem = RemainingMs(deadline);
    if (rem <= 0) {
      out.error = "timed out reading manifest from " + std::string(target);
      return out;
    }
    pollfd pfd{sock.fd, POLLIN, 0};
    const int prc = ::poll(&pfd, 1, rem);
    if (prc < 0) {
      if (errno == EINTR) continue;
      out.error = std::string("poll error: ") + std::strerror(errno);
      return out;
    }
    if (prc == 0) {
      out.error = "timed out reading manifest from " + std::string(target);
      return out;
    }
    const ssize_t n = ::recv(sock.fd, chunk, sizeof(chunk), 0);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
      out.error = std::string("recv error: ") + std::strerror(errno);
      return out;
    }
    if (n == 0) break;
    if (raw.size() + static_cast<std::size_t>(n) > raw_cap) {
      out.error = "manifest response exceeds 1 MiB cap";
      return out;
    }
    raw.append(chunk, static_cast<std::size_t>(n));
  }

  const std::size_t header_end = raw.find("\r\n\r\n");
  if (header_end == std::string::npos) {
    out.error = "malformed HTTP response (missing header terminator)";
    return out;
  }
  const std::string_view headers(raw.data(), header_end);
  const std::size_t first_eol = headers.find("\r\n");
  const std::string_view status_line = first_eol == std::string_view::npos
                                           ? headers
                                           : headers.substr(0, first_eol);
  if (!status_line.starts_with("HTTP/1.")) {
    out.error = "unexpected HTTP status line";
    return out;
  }
  const std::size_t sp = status_line.find(' ');
  if (sp == std::string_view::npos || sp + 4 > status_line.size()) {
    out.error = "malformed HTTP status code";
    return out;
  }
  int status_code = 0;
  const std::string_view code_sv = status_line.substr(sp + 1, 3);
  const auto [cend, cerr] = std::from_chars(
      code_sv.data(), code_sv.data() + code_sv.size(), status_code);
  if (cerr != std::errc{} || cend != code_sv.data() + code_sv.size()) {
    out.error = "non-numeric HTTP status code";
    return out;
  }
  out.http_status = status_code;
  if (status_code >= 300 && status_code < 400) {
    out.error = "redirect refused (HTTP " + std::to_string(status_code) + ")";
    return out;
  }
  if (status_code != 200) {
    out.error = "robot manifest returned HTTP " + std::to_string(status_code);
    return out;
  }

  const std::size_t body_len = raw.size() - (header_end + 4);
  if (body_len > max_bytes) {
    out.error = "manifest body exceeds 1 MiB cap";
    return out;
  }
  out.body = raw.substr(header_end + 4);
  out.ok = true;
  return out;
}

// --- AutoApi ----------------------------------------------------------------

AutoApi::AutoApi(Options options)
    : options_(std::move(options)), demo_(options_.demo) {
  if (demo_) {
    InitDemo();
  } else {
    LoadWorkspace();
  }
}

void AutoApi::InitDemo() {
  robot_dir_ = "demo://offline-workspace";
  config_path_ = "demo://configuration/robot.toml";
  config_sha256_.clear();
  field_ = {16.5, 8.2};

  dynamics_ = SwerveDynamicModel{};
  dynamics_.mass_kg = 58.5;
  dynamics_.moment_of_inertia_kg_m2 = 6.2;
  dynamics_.traction_coefficient = 1.05;
  dynamics_.cg_height_m = 0.28;
  dynamics_.drive_motor.gear_ratio = 6.12;
  dynamics_.drive_motor.stator_limit_a = 80.0;
  dynamics_.drive_motor.supply_limit_a = 60.0;
  dynamics_.battery.nominal_voltage_v = 12.2;
  dynamics_.battery.internal_resistance_ohm = 0.022;
  dynamics_.battery.non_drive_current_a = 18.0;
  non_drive_current_a_ = 18.0;
  dynamics_.Validate();

  const SpatialPathSpec cycle = BuildDemoCycleSpec();
  const SpatialPathSpec sprint = BuildDemoSprintSpec();
  const std::string cycle_json = SerializeSpatialPathSpec(cycle);
  const std::string sprint_json = SerializeSpatialPathSpec(sprint);
  paths_ = {
      {cycle.name, "trajectories/center_cycle.path.json", Sha256Hex(cycle_json),
       cycle},
      {sprint.name, "trajectories/side_sprint.path.json",
       Sha256Hex(sprint_json), sprint},
  };
  known_trajectories_ = {cycle.name, sprint.name};

  routines_ = {
      {"center_two_cycle",
       {"start intake_on", "mpcc center_cycle", "do launch_piece",
        "stop intake_on"},
       true,
       1.8,
       4.1,
       0.0},
      {"side_fast_lane",
       {"mpcc side_sprint", "wait 0.25", "do launch_piece"},
       true,
       1.7,
       6.6,
       0.0},
  };
  poses_ = {
      {"start_center", 1.8, 4.1, 0.0},
      {"start_north", 1.7, 6.6, 0.0},
      {"pickup_north", 8.6, 6.2, 0.0},
      {"score_south", 2.1, 2.2, 3.14159},
  };
  actions_ = {
      {"intake_on", "intake", "auto", "Run intake roller at capture speed"},
      {"intake_off", "intake", "auto", "Coast intake roller to neutral"},
      {"arm_ready", "arm", "auto", "Move arm to launch elevation"},
      {"launch_piece", "launcher", "auto", "Spin flywheel and feed piece"},
  };

  autonomous_toml_path_ = "subsystems/autonomous.toml";
  autonomous_toml_text_ =
      "# Demo autonomous routine table.\n"
      "# Comments are preserved verbatim in unified diffs.\n\n"
      "[subsystem]\n"
      "name = \"autonomous\"\n"
      "default_routine = \"center_two_cycle\"\n\n"
      "[subsystem.routine.center_two_cycle]\n"
      "start_x_m = 1.800\n"
      "start_y_m = 4.100\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"start intake_on\",\n"
      "  \"mpcc center_cycle\",\n"
      "  \"do launch_piece\",\n"
      "  \"stop intake_on\",\n"
      "]\n\n"
      "[subsystem.routine.side_fast_lane]\n"
      "start_x_m = 1.700\n"
      "start_y_m = 6.600\n"
      "start_yaw_rad = 0.0000\n"
      "steps = [\n"
      "  \"mpcc side_sprint\",\n"
      "  \"wait 0.25\",\n"
      "  \"do launch_piece\",\n"
      "]\n";
  autonomous_toml_sha256_ = Sha256Hex(autonomous_toml_text_);
}

void AutoApi::LoadWorkspace() {
  std::error_code ec;
  const fs::path abs_explicit_config =
      options_.config_path.empty()
          ? fs::path{}
          : fs::absolute(options_.config_path, ec).lexically_normal();
  robot_dir_ = options_.robot_dir.empty()
                   ? abs_explicit_config.parent_path()
                   : fs::absolute(options_.robot_dir, ec).lexically_normal();
  config_path_ =
      fs::absolute(DiscoverConfigPath(robot_dir_, abs_explicit_config), ec)
          .lexically_normal();
  config_dir_ = config_path_.parent_path();
  trajectories_dir_ = config_dir_ / "trajectories";

  // Keep symlink-preserving lexically_normal() paths matching resolve.cc /
  // talos_bundle so bundle_builder.py --config-sha256 computes identical
  // relative paths even when config files are symlinks.
  std::set<fs::path> tracked_files;
  std::map<std::string, fs::path> subsystem_files;
  auto read_cb = [&](const std::string& path) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && norm != config_path_) tracked_files.insert(norm);
    auto doc = talos::config::detail::ParseTomlFile(path);
    if (auto sub = doc["subsystem"]["name"].value<std::string>()) {
      subsystem_files.try_emplace(*sub, norm);
    }
    return doc;
  };
  auto data_cb = [&](const std::string& path, const std::string& /*label*/) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && fs::is_regular_file(norm, ec)) tracked_files.insert(norm);
  };

  toml::table resolved = talos::config::ResolveRobotConfig(
      config_path_.string(), read_cb, data_cb);
  talos::config::RobotConfig cfg = talos::config::ParseRobotConfigTable(
      std::move(resolved), /*validate_hardware=*/false);

  config_files_.assign(tracked_files.begin(), tracked_files.end());

  if (cfg.field) {
    field_ = {cfg.field->length_m, cfg.field->width_m};
  }

  // Build SwerveDynamicModel from real robot simulation + drivetrain config.
  dynamics_ = SwerveDynamicModel{};
  if (cfg.simulation.chassis) {
    if (cfg.simulation.chassis->mass_kg > 0.0) {
      dynamics_.mass_kg = cfg.simulation.chassis->mass_kg;
    }
    if (cfg.simulation.chassis->moment_of_inertia_kg_m2 &&
        *cfg.simulation.chassis->moment_of_inertia_kg_m2 > 0.0) {
      dynamics_.moment_of_inertia_kg_m2 =
          *cfg.simulation.chassis->moment_of_inertia_kg_m2;
    }
    if (cfg.simulation.chassis->traction_coefficient &&
        *cfg.simulation.chassis->traction_coefficient > 0.0) {
      dynamics_.traction_coefficient =
          *cfg.simulation.chassis->traction_coefficient;
    }
    if (cfg.simulation.chassis->cg_height_m >= 0.0) {
      dynamics_.cg_height_m = cfg.simulation.chassis->cg_height_m;
    }
  }
  if (cfg.simulation.battery) {
    dynamics_.battery.nominal_voltage_v =
        cfg.simulation.battery->nominal_voltage_v;
    dynamics_.battery.internal_resistance_ohm =
        cfg.simulation.battery->internal_resistance_ohm;
    dynamics_.battery.base_current_a = cfg.simulation.battery->base_current_a;
    dynamics_.battery.brownout_voltage_v =
        cfg.simulation.battery->brownout_voltage_v;
  }
  const double wheel_r = cfg.simulation.wheel_radius_m > 0.0
                             ? cfg.simulation.wheel_radius_m
                             : 0.0508;
  if (!cfg.simulation.swerve_modules.empty() &&
      cfg.simulation.swerve_modules.size() <= SwerveDynamicModel::kMaxModules) {
    dynamics_.module_count = cfg.simulation.swerve_modules.size();
    for (std::size_t i = 0; i < cfg.simulation.swerve_modules.size(); ++i) {
      dynamics_.modules[i] = {cfg.simulation.swerve_modules[i].x_m,
                              cfg.simulation.swerve_modules[i].y_m, wheel_r};
    }
  } else {
    for (auto& m : dynamics_.modules) m.wheel_radius_m = wheel_r;
  }
  if (const auto* dt = cfg.GetSubsystemTable("drivetrain")) {
    if (const auto steer = (*dt)["max_steer_radps"].value<double>();
        steer && *steer > 0.0) {
      dynamics_.max_steer_radps = *steer;
    }
    if (const auto* motors = (*dt)["motors"].as_table()) {
      for (const auto& [mname, mval] : *motors) {
        const std::string_view key = mname.str();
        if (key.find("drive") == std::string_view::npos) continue;
        const auto* mt = mval.as_table();
        if (mt == nullptr) continue;
        if (const auto ratio =
                (*mt)["sensor_to_mechanism_ratio"].value<double>();
            ratio && *ratio > 0.0) {
          dynamics_.drive_motor.gear_ratio = *ratio;
        }
        if (const auto stator = (*mt)["stator_limit_a"].value<double>();
            stator && *stator > 0.0) {
          dynamics_.drive_motor.stator_limit_a = *stator;
        }
        if (const auto supply = (*mt)["supply_limit_a"].value<double>();
            supply && *supply > 0.0) {
          dynamics_.drive_motor.supply_limit_a = *supply;
        }
        if (const auto vmax = (*mt)["max_voltage"].value<double>();
            vmax && *vmax > 0.0) {
          dynamics_.drive_motor.max_voltage_v = *vmax;
        }
        break;
      }
    }
  }
  non_drive_current_a_ = dynamics_.battery.total_non_drive_current_a();
  dynamics_.Validate();

  // Extract autonomous.toml text, routines, poses, actions, trajectories.
  if (const auto it = subsystem_files.find("autonomous");
      it != subsystem_files.end()) {
    const fs::path rel = it->second.lexically_relative(config_dir_);
    autonomous_toml_path_ = rel.generic_string();
    autonomous_toml_text_ = ReadWholeFile(it->second);
    autonomous_toml_sha256_ = Sha256Hex(autonomous_toml_text_);
  }

  if (const auto it = cfg.trajectories.find("autonomous");
      it != cfg.trajectories.end()) {
    for (const auto& [tname, tpath] : it->second) {
      known_trajectories_.insert(tname);
      (void)tpath;
    }
  }

  if (const auto* auto_tbl = cfg.GetSubsystemTable("autonomous")) {
    // Named poses under [subsystem.pose.<name>]
    if (const auto* pose_tbl = (*auto_tbl)["pose"].as_table()) {
      for (const auto& [pname, pval] : *pose_tbl) {
        const auto* pt = pval.as_table();
        if (pt == nullptr) continue;
        LoadedPose pose;
        pose.name = std::string(pname.str());
        pose.x_m = (*pt)["x_m"].value_or(0.0);
        pose.y_m = (*pt)["y_m"].value_or(0.0);
        pose.yaw_rad = (*pt)["yaw_rad"].value_or(0.0);
        poses_.push_back(std::move(pose));
      }
    }
    // Named actions under [subsystem.action.<name>]
    if (const auto* act_tbl = (*auto_tbl)["action"].as_table()) {
      for (const auto& [aname, aval] : *act_tbl) {
        const auto* at = aval.as_table();
        if (at == nullptr) continue;
        LoadedAction act;
        act.name = std::string(aname.str());
        act.subsystem = (*at)["subsystem"].value_or(std::string(""));
        act.source = (*at)["source"].value_or(std::string("auto"));
        act.summary = act.subsystem + "/" + act.source;
        actions_.push_back(std::move(act));
      }
    }
    // Routines under [subsystem.routine.<name>], ordered by `routines = [...]`
    if (const auto* rout_tbl = (*auto_tbl)["routine"].as_table()) {
      std::vector<std::string> order;
      std::set<std::string> seen;
      if (const auto* list = (*auto_tbl)["routines"].as_array()) {
        for (const auto& elem : *list) {
          if (auto s = elem.value<std::string>()) {
            order.push_back(*s);
            seen.insert(*s);
          }
        }
      }
      for (const auto& [rname, _] : *rout_tbl) {
        const std::string s(rname.str());
        if (seen.insert(s).second) order.push_back(s);
      }
      for (const std::string& rname : order) {
        const auto* rt = (*rout_tbl)[rname].as_table();
        if (rt == nullptr) continue;
        LoadedRoutine lr;
        lr.name = rname;
        if (const auto* steps = (*rt)["steps"].as_array()) {
          for (const auto& s : *steps) {
            if (auto sv = s.value<std::string>()) lr.steps.push_back(*sv);
          }
        }
        const auto sx = (*rt)["start_x_m"].value<double>();
        const auto sy = (*rt)["start_y_m"].value<double>();
        const auto syaw = (*rt)["start_yaw_rad"].value<double>();
        if (sx && sy && syaw) {
          lr.has_start_pose = true;
          lr.start_x_m = *sx;
          lr.start_y_m = *sy;
          lr.start_yaw_rad = *syaw;
        }
        routines_.push_back(std::move(lr));
      }
    }
  }

  // Discover `.path.json` files under `trajectories/`.
  if (fs::is_directory(trajectories_dir_, ec)) {
    std::vector<fs::path> found;
    for (const auto& entry : fs::directory_iterator(trajectories_dir_, ec)) {
      if (!entry.is_regular_file(ec)) continue;
      const std::string fname = entry.path().filename().string();
      if (fname.ends_with(".path.json")) found.push_back(entry.path());
    }
    std::sort(found.begin(), found.end());
    for (const fs::path& p : found) {
      const std::string text = ReadWholeFile(p);
      const auto parsed = ParseSpatialPathSpec(text, p.filename().string());
      if (!parsed.ok()) continue;
      SpatialPathSpec spec = parsed.spec;
      if (spec.name.empty()) {
        std::string stem = p.filename().string();
        if (stem.ends_with(".path.json")) {
          stem.erase(stem.size() - std::string_view(".path.json").size());
        }
        spec.name = stem;
      }
      const std::string rel =
          p.lexically_relative(config_dir_).generic_string();
      known_trajectories_.insert(spec.name);
      paths_.push_back({spec.name, rel, Sha256Hex(text), std::move(spec)});
    }
  }

  // If the workspace has no `.path.json` files yet (e.g. only `.traj` files),
  // provide one clean editable starter spatial path inside the field so the
  // engineer can author and save immediately.
  if (paths_.empty()) {
    SpatialPathSpec starter;
    starter.name = "auto_path";
    starter.sample_spacing_m = 0.05;
    starter.default_corridor_m = 0.35;
    starter.default_max_speed_mps = 3.5;
    starter.default_max_accel_mps2 = 3.5;
    const double mid_y = field_.width_m * 0.5;
    starter.waypoints = {
        {2.0, mid_y, 0.0, std::nullopt, 0.0, 1.2, true, 0.0, std::nullopt},
        {std::min(field_.length_m - 2.0, 5.5),
         std::min(field_.width_m - 1.5, mid_y + 1.2), 0.25, std::nullopt,
         std::nullopt, std::nullopt, false, std::nullopt, std::nullopt},
        {std::min(field_.length_m - 2.0, 7.5), mid_y, 0.0, std::nullopt,
         std::nullopt, std::nullopt, true, 0.0, std::nullopt},
    };
    const std::string canon = SerializeSpatialPathSpec(starter);
    known_trajectories_.insert(starter.name);
    paths_.push_back({starter.name, "trajectories/auto_path.path.json",
                      Sha256Hex(canon), std::move(starter)});
  }

  if (routines_.empty()) {
    routines_.push_back({"default_auto",
                         {"mpcc " + paths_.front().name},
                         false,
                         0.0,
                         0.0,
                         0.0});
  }

  config_sha256_ = ComputeConfigSha256();
}

std::string AutoApi::ComputeConfigSha256() {
  if (demo_ || config_path_.empty() || options_.bundle_builder_path.empty()) {
    return {};
  }
  std::error_code ec;
  if (!fs::is_regular_file(options_.bundle_builder_path, ec)) return {};

  std::vector<std::string> argv_storage;
  argv_storage.push_back(options_.bundle_builder_path.string());
  argv_storage.push_back("--config-sha256");
  argv_storage.push_back("--config");
  argv_storage.push_back(config_path_.string());
  for (const fs::path& cf : config_files_) {
    if (fs::is_regular_file(cf, ec)) {
      argv_storage.push_back("--config-file");
      argv_storage.push_back(cf.string());
    }
  }
  std::vector<char*> argv;
  argv.reserve(argv_storage.size() + 1);
  for (std::string& s : argv_storage) argv.push_back(s.data());
  argv.push_back(nullptr);

  int pipefd[2];
  if (::pipe(pipefd) != 0) return {};
  ScopedFd rd(pipefd[0]);
  ScopedFd wr(pipefd[1]);

  const pid_t pid = ::fork();
  if (pid < 0) return {};
  if (pid == 0) {
    for (const auto& [k, v] : options_.bundle_builder_env) {
      ::setenv(k.c_str(), v.c_str(), 1);
    }
    ::dup2(wr.fd, STDOUT_FILENO);
    rd.reset();
    wr.reset();
    ::execv(argv[0], argv.data());
    ::_exit(127);
  }
  wr.reset();

  std::string out;
  char buf[256];
  while (true) {
    const ssize_t n = ::read(rd.fd, buf, sizeof(buf));
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    out.append(buf, static_cast<std::size_t>(n));
    if (out.size() > 1024) break;
  }
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) return {};
  std::string trimmed = TrimCopy(out);
  if (trimmed.size() != 64) return {};
  return trimmed;
}

bool AutoApi::ResolveSafeSaveTarget(std::string_view rel_path,
                                    fs::path& out_abs,
                                    std::string& out_normalized_rel,
                                    std::string& out_error) const {
  if (rel_path.empty() || rel_path.size() > 256) {
    out_error = "file_path must be a non-empty relative path";
    return false;
  }
  for (const unsigned char ch : rel_path) {
    if (ch == '\0' || ch == '\\' || ch < 0x20u) {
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

  fs::path rel{std::string(rel_path)};
  for (const fs::path& part : rel) {
    if (part == "..") {
      out_error = "path traversal ('..') is forbidden";
      return false;
    }
  }
  fs::path norm = rel.lexically_normal();
  const std::string norm_str = norm.generic_string();
  if (norm_str.empty() || norm_str.starts_with("..") ||
      norm_str.front() == '/') {
    out_error = "file_path escapes workspace";
    return false;
  }

  // Confine strictly to `<config_dir>/trajectories/`.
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
  const fs::path config_canon = fs::weakly_canonical(config_dir_, ec);
  if (ec) {
    out_error = "cannot resolve configuration directory";
    return false;
  }
  // Refuse a symlink `trajectories` directory itself so it cannot redirect
  // saves outside config_dir_.
  if (!PathStaysInsideDir(config_canon, config_canon / "trajectories")) {
    out_error = "trajectories directory escapes configuration root";
    return false;
  }
  const fs::path traj_canon = fs::weakly_canonical(trajectories_dir_, ec);
  if (ec) {
    out_error = "cannot resolve trajectories directory";
    return false;
  }
  const fs::path candidate = traj_canon / under_traj;
  if (!PathStaysInsideDir(traj_canon, candidate)) {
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
  if (method == "POST" && url == "/api/routine/validate") {
    return PostRoutineValidate(body);
  }
  if (method == "GET" && url == "/api/robot/manifest") {
    return GetRobotManifest(query);
  }
  return JsonResponse(404, {{"ok", false}, {"error", "unknown API endpoint"}});
}

Response AutoApi::GetProject() {
  json jpaths = json::array();
  for (const LoadedPath& lp : paths_) {
    jpaths.push_back({
        {"name", lp.name},
        {"file_path", lp.file_path},
        {"sha256", lp.sha256},
        {"spec", SpecToUiJson(lp.spec)},
    });
  }

  json jroutines = json::array();
  for (const LoadedRoutine& lr : routines_) {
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

  json jposes = json::array();
  for (const LoadedPose& p : poses_) {
    jposes.push_back({
        {"name", p.name},
        {"x_m", p.x_m},
        {"y_m", p.y_m},
        {"yaw_rad", p.yaw_rad},
    });
  }

  json jactions = json::array();
  for (const LoadedAction& a : actions_) {
    jactions.push_back({
        {"name", a.name},
        {"subsystem", a.subsystem},
        {"source", a.source},
        {"summary", a.summary},
    });
  }

  const double wheel_r =
      dynamics_.module_count > 0 ? dynamics_.modules[0].wheel_radius_m : 0.0508;

  return JsonResponse(
      200,
      {
          {"mode", demo_ ? "demo" : "workspace"},
          {"robot_dir", robot_dir_.generic_string()},
          {"config_path", config_path_.generic_string()},
          {"config_sha256", config_sha256_},
          {"field",
           {{"length_m", field_.length_m}, {"width_m", field_.width_m}}},
          {"dynamics",
           {
               {"mass_kg", dynamics_.mass_kg},
               {"moment_of_inertia_kg_m2", dynamics_.effective_moi_kg_m2()},
               {"traction_coefficient", dynamics_.traction_coefficient},
               {"cg_height_m", dynamics_.cg_height_m},
               {"wheel_radius_m", wheel_r},
               {"drive_gear_ratio", dynamics_.drive_motor.gear_ratio},
               {"stator_limit_a", dynamics_.drive_motor.stator_limit_a},
               {"supply_limit_a", dynamics_.drive_motor.supply_limit_a},
               {"nominal_voltage_v", dynamics_.battery.nominal_voltage_v},
               {"internal_resistance_ohm",
                dynamics_.battery.internal_resistance_ohm},
               {"non_drive_current_a", non_drive_current_a_},
           }},
          {"paths", std::move(jpaths)},
          {"routines", std::move(jroutines)},
          {"poses", std::move(jposes)},
          {"actions", std::move(jactions)},
          {"autonomous_toml_path", autonomous_toml_path_},
          {"autonomous_toml_text", autonomous_toml_text_},
          {"autonomous_toml_sha256", autonomous_toml_sha256_},
      });
}

Response AutoApi::PostEvaluate(std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("spec")) {
    return JsonResponse(
        400, {{"ok", false}, {"error", "expected JSON object with 'spec'"}});
  }

  const std::string spec_text = req["spec"].dump();
  const auto parsed = ParseSpatialPathSpec(spec_text, "evaluate");
  if (!parsed.ok()) {
    return JsonResponse(200, {{"ok", false}, {"error", parsed.error}});
  }

  try {
    SpatialPath path = SpatialPath::FromSpec(parsed.spec);
    const std::string alliance = req.value("alliance", "blue");
    if (alliance == "red") {
      path = path.flipped(AllianceFlip::kRotate, field_);
    } else if (alliance != "blue") {
      return JsonResponse(
          200, {{"ok", false}, {"error", "alliance must be 'blue' or 'red'"}});
    }

    SwerveDynamicModel model = dynamics_;
    if (const auto ov_it = req.find("dynamics_override");
        ov_it != req.end() && ov_it->is_object()) {
      const json& ov = *ov_it;
      auto opt_num = [&](const char* key, double& dst) {
        if (const auto it = ov.find(key); it != ov.end() && it->is_number()) {
          dst = it->get<double>();
        }
      };
      opt_num("mass_kg", model.mass_kg);
      opt_num("moment_of_inertia_kg_m2", model.moment_of_inertia_kg_m2);
      opt_num("traction_coefficient", model.traction_coefficient);
      opt_num("cg_height_m", model.cg_height_m);
      opt_num("drive_gear_ratio", model.drive_motor.gear_ratio);
      opt_num("stator_limit_a", model.drive_motor.stator_limit_a);
      opt_num("supply_limit_a", model.drive_motor.supply_limit_a);
      opt_num("nominal_voltage_v", model.battery.nominal_voltage_v);
      opt_num("internal_resistance_ohm", model.battery.internal_resistance_ohm);
      opt_num("non_drive_current_a", model.battery.non_drive_current_a);
      if (const auto it = ov.find("wheel_radius_m");
          it != ov.end() && it->is_number()) {
        const double wr = it->get<double>();
        for (auto& m : model.modules) m.wheel_radius_m = wr;
      }
    }
    model.Validate();

    SpatialPathEvaluation eval = EvaluateSpatialPath(path, model);
    for (const SpatialWaypointSpec& wp : parsed.spec.waypoints) {
      if (wp.stop_dwell_s && *wp.stop_dwell_s > 0.0) {
        eval.duration_s += *wp.stop_dwell_s;
      }
    }

    json jsamples = json::array();
    // Subsample only if extraordinarily dense (> 1200 samples) to keep JSON
    // payload compact and evaluate latency < 5 ms.
    const std::size_t n = eval.samples.size();
    const std::size_t stride = n > 1200 ? (n + 1199) / 1200 : 1;
    for (std::size_t i = 0; i < n; i += stride) {
      const auto& s = eval.samples[i];
      jsamples.push_back({
          {"s_m", s.s_m},
          {"x_m", s.x_m},
          {"y_m", s.y_m},
          {"heading_rad", s.heading_rad},
          {"curvature_radpm", s.curvature_radpm},
          {"speed_mps", s.speed_mps},
          {"speed_limit_mps", s.speed_limit_mps},
          {"wheel_grip",
           {s.wheel_grip[0], s.wheel_grip[1], s.wheel_grip[2],
            s.wheel_grip[3]}},
          {"voltage_v", s.voltage_v},
      });
    }
    if (n > 0 && ((n - 1) % stride) != 0) {
      const auto& s = eval.samples.back();
      jsamples.push_back({
          {"s_m", s.s_m},
          {"x_m", s.x_m},
          {"y_m", s.y_m},
          {"heading_rad", s.heading_rad},
          {"curvature_radpm", s.curvature_radpm},
          {"speed_mps", s.speed_mps},
          {"speed_limit_mps", s.speed_limit_mps},
          {"wheel_grip",
           {s.wheel_grip[0], s.wheel_grip[1], s.wheel_grip[2],
            s.wheel_grip[3]}},
          {"voltage_v", s.voltage_v},
      });
    }

    json jmarkers = json::array();
    for (const auto& m : eval.markers) {
      jmarkers.push_back({
          {"name", m.name},
          {"s_m", m.s_m},
          {"x_m", m.x_m},
          {"y_m", m.y_m},
      });
    }

    json jobstacles = json::array();
    json jwarnings = json::array();
    for (const auto& o : eval.obstacles) {
      jobstacles.push_back({
          {"name", o.name},
          {"min_clearance_m", o.min_clearance_m},
          {"collided", o.collided},
      });
      if (o.collided) {
        jwarnings.push_back({
            {"kind", "obstacle_collision"},
            {"s_m", 0.0},
            {"message", "Obstacle \"" + o.name + "\" collided (clearance " +
                            FormatFixed(o.min_clearance_m, 2) + " m)"},
        });
      }
    }

    if (eval.max_wheel_grip > 1.0) {
      jwarnings.push_back({
          {"kind", "wheel_grip_exceeded"},
          {"s_m", 0.0},
          {"message", "Peak wheel grip reaches " +
                          FormatFixed(eval.max_wheel_grip * 100.0, 0) + "%"},
      });
    }
    if (eval.clamped_samples > 0) {
      jwarnings.push_back({
          {"kind", "speed_clamped"},
          {"s_m", 0.0},
          {"message", std::to_string(eval.clamped_samples) +
                          " sample(s) clamped by swerve dynamics"},
      });
    }
    if (eval.duration_s > 15.0) {
      jwarnings.push_back({
          {"kind", "cycle_over_budget"},
          {"s_m", eval.total_length_m},
          {"message", "Cycle time " + FormatFixed(eval.duration_s, 2) +
                          " s exceeds 15.00 s autonomous period"},
      });
    }

    return JsonResponse(
        200, {
                 {"ok", true},
                 {"duration_s", eval.duration_s},
                 {"total_length_m", eval.total_length_m},
                 {"samples", std::move(jsamples)},
                 {"markers", std::move(jmarkers)},
                 {"obstacles", std::move(jobstacles)},
                 {"warnings", std::move(jwarnings)},
                 {"requested_vs_actual",
                  {
                      {"max_requested_speed_mps", eval.max_requested_speed_mps},
                      {"max_actual_speed_mps", eval.max_actual_speed_mps},
                      {"max_wheel_grip", eval.max_wheel_grip},
                      {"clamped_samples", eval.clamped_samples},
                  }},
                 {"solver_source", "cpp"},
             });
  } catch (const std::exception& e) {
    return JsonResponse(200, {{"ok", false}, {"error", e.what()}});
  }
}

Response AutoApi::PostPathSave(std::string_view body) {
  if (demo_) {
    return JsonResponse(
        403,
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
    return JsonResponse(
        400, {{"ok", false},
              {"code", "invalid_path"},
              {"error", "expected JSON object with 'file_path' and 'spec'"}});
  }

  fs::path abs_target;
  std::string norm_rel;
  std::string path_err;
  if (!ResolveSafeSaveTarget(req["file_path"].get<std::string>(), abs_target,
                             norm_rel, path_err)) {
    return JsonResponse(
        400, {{"ok", false}, {"code", "invalid_path"}, {"error", path_err}});
  }

  const std::string spec_text = req["spec"].dump();
  const auto parsed = ParseSpatialPathSpec(spec_text, norm_rel);
  if (!parsed.ok()) {
    return JsonResponse(
        400,
        {{"ok", false}, {"code", "invalid_path"}, {"error", parsed.error}});
  }

  std::string canonical_json;
  try {
    (void)SpatialPath::FromSpec(parsed.spec);
    canonical_json = SerializeSpatialPathSpec(parsed.spec);
  } catch (const std::exception& e) {
    return JsonResponse(
        400, {{"ok", false}, {"code", "invalid_path"}, {"error", e.what()}});
  }

  // Ensure trajectories directory exists without creating anything outside it.
  std::error_code ec;
  fs::create_directories(abs_target.parent_path(), ec);
  if (ec) {
    const bool perm =
        (ec.value() == EACCES || ec.value() == EROFS || ec.value() == EPERM);
    return JsonResponse(perm ? 403 : 500,
                        {{"ok", false},
                         {"code", perm ? "permission_denied" : "invalid_path"},
                         {"error", "cannot create directory for " + norm_rel +
                                       ": " + ec.message()}});
  }

  // Re-verify canonical containment of both trajectories_dir_ and target
  // after parent directories exist.
  std::error_code ec_cfg;
  std::error_code ec_traj;
  const fs::path config_canon = fs::weakly_canonical(config_dir_, ec_cfg);
  const fs::path traj_canon = fs::weakly_canonical(trajectories_dir_, ec_traj);
  if (ec_cfg || ec_traj ||
      !PathStaysInsideDir(config_canon, config_canon / "trajectories") ||
      !PathStaysInsideDir(traj_canon, abs_target)) {
    return JsonResponse(400, {{"ok", false},
                              {"code", "invalid_path"},
                              {"error", "target escapes trajectories/"}});
  }

  // Atomic temp-file write + fsync + rename.
  const fs::path tmp_path =
      abs_target.parent_path() /
      ("." + abs_target.filename().string() + ".tmp." +
       std::to_string(::getpid()) + "." + std::to_string(++save_seq_));
  ScopedFd fd(
      ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0644));
  if (fd.fd < 0) {
    const int err = errno;
    const bool perm = (err == EACCES || err == EROFS || err == EPERM);
    return JsonResponse(
        perm ? 403 : 500,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error", "cannot write " + norm_rel + ": " + std::strerror(err)}});
  }

  std::size_t written = 0;
  while (written < canonical_json.size()) {
    const ssize_t n = ::write(fd.fd, canonical_json.data() + written,
                              canonical_json.size() - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      const int err = errno;
      fd.reset();
      ::unlink(tmp_path.c_str());
      const bool perm = (err == EACCES || err == EROFS || err == EPERM);
      return JsonResponse(
          perm ? 403 : 500,
          {{"ok", false},
           {"code", perm ? "permission_denied" : "invalid_path"},
           {"error",
            "write failed for " + norm_rel + ": " + std::strerror(err)}});
    }
    written += static_cast<std::size_t>(n);
  }
  (void)::fsync(fd.fd);
  fd.reset();

  if (::rename(tmp_path.c_str(), abs_target.c_str()) != 0) {
    const int err = errno;
    ::unlink(tmp_path.c_str());
    const bool perm = (err == EACCES || err == EROFS || err == EPERM);
    return JsonResponse(perm ? 403 : 500,
                        {{"ok", false},
                         {"code", perm ? "permission_denied" : "invalid_path"},
                         {"error", "rename failed for " + norm_rel + ": " +
                                       std::strerror(err)}});
  }

  const std::string sha = Sha256Hex(canonical_json);
  const std::string name =
      parsed.spec.name.empty() ? norm_rel : parsed.spec.name;
  known_trajectories_.insert(name);

  bool updated_existing = false;
  for (LoadedPath& lp : paths_) {
    if (lp.file_path == norm_rel) {
      lp.name = name;
      lp.sha256 = sha;
      lp.spec = parsed.spec;
      updated_existing = true;
      break;
    }
  }
  if (!updated_existing) {
    paths_.push_back({name, norm_rel, sha, parsed.spec});
  }

  // Recompute config_sha256 in case this path is referenced by robot.toml.
  config_sha256_ = ComputeConfigSha256();

  return JsonResponse(200, {
                               {"ok", true},
                               {"file_path", norm_rel},
                               {"canonical_json", canonical_json},
                               {"sha256", sha},
                               {"config_sha256", config_sha256_},
                           });
}

Response AutoApi::PostRoutineValidate(std::string_view body) {
  const json req = json::parse(body.begin(), body.end(), nullptr,
                               /*allow_exceptions=*/false);
  if (req.is_discarded() || !req.is_object() || !req.contains("name") ||
      !req["name"].is_string() || !req.contains("steps") ||
      !req["steps"].is_array()) {
    return JsonResponse(
        400, {{"ok", false},
              {"errors", json::array()},
              {"toml_snippet", ""},
              {"unified_diff", ""},
              {"error", "expected JSON object with 'name' and 'steps'"}});
  }

  const std::string name = req["name"].get<std::string>();
  std::vector<std::string> steps;
  for (const auto& s : req["steps"]) {
    if (!s.is_string()) {
      return JsonResponse(
          400, {{"ok", false},
                {"errors",
                 json::array({{{"step_index", 0},
                               {"message", "all steps must be strings"}}})},
                {"toml_snippet", ""},
                {"unified_diff", ""}});
    }
    steps.push_back(s.get<std::string>());
  }

  bool has_start = false;
  double sx = 0.0;
  double sy = 0.0;
  double syaw = 0.0;
  if (const auto sp_it = req.find("start_pose");
      sp_it != req.end() && sp_it->is_object()) {
    const json& sp = *sp_it;
    if (sp.contains("x_m") && sp["x_m"].is_number() && sp.contains("y_m") &&
        sp["y_m"].is_number() && sp.contains("yaw_rad") &&
        sp["yaw_rad"].is_number()) {
      has_start = true;
      sx = sp["x_m"].get<double>();
      sy = sp["y_m"].get<double>();
      syaw = sp["yaw_rad"].get<double>();
    }
  }

  std::set<std::string> known_poses;
  for (const LoadedPose& p : poses_) known_poses.insert(p.name);
  std::set<std::string> known_actions;
  for (const LoadedAction& a : actions_) known_actions.insert(a.name);

  json jerrors = json::array();
  for (std::size_t i = 0; i < steps.size(); ++i) {
    const auto parsed = ParseRoutineStep(steps[i]);
    if (!parsed.ok()) {
      jerrors.push_back({{"step_index", i}, {"message", parsed.error}});
      continue;
    }
    const auto& st = *parsed.step;
    if (st.kind == RoutineStepKind::kMpcc ||
        st.kind == RoutineStepKind::kFollow) {
      if (!known_trajectories_.empty() &&
          !known_trajectories_.contains(st.target)) {
        jerrors.push_back(
            {{"step_index", i},
             {"message", "unknown path/trajectory \"" + st.target + "\""}});
      }
    } else if (st.kind == RoutineStepKind::kDriveTo) {
      if (!known_poses.empty() && !known_poses.contains(st.target)) {
        jerrors.push_back({{"step_index", i},
                           {"message", "unknown pose \"" + st.target + "\""}});
      }
    } else if (st.kind == RoutineStepKind::kDo ||
               st.kind == RoutineStepKind::kStart) {
      if (!known_actions.empty() && !known_actions.contains(st.target)) {
        jerrors.push_back(
            {{"step_index", i},
             {"message", "unknown action \"" + st.target + "\""}});
      }
    }
  }

  const std::string snippet =
      FormatRoutineTomlSnippet(name, steps, has_start, sx, sy, syaw);
  const std::string toml_path = autonomous_toml_path_.empty()
                                    ? "subsystems/autonomous.toml"
                                    : autonomous_toml_path_;
  const std::string patched = PatchAutonomousTomlPreservingComments(
      autonomous_toml_text_, name, snippet);
  const std::string diff =
      BuildUnifiedDiff(toml_path, autonomous_toml_text_, patched);

  return JsonResponse(200, {
                               {"ok", jerrors.empty()},
                               {"errors", std::move(jerrors)},
                               {"toml_snippet", snippet},
                               {"unified_diff", diff},
                           });
}

Response AutoApi::GetRobotManifest(std::string_view query) {
  const auto target_opt = QueryParam(query, "target");
  if (!target_opt || target_opt->empty()) {
    return JsonResponse(
        400, {{"ok", false}, {"error", "missing 'target' query parameter"}});
  }
  const RawManifestFetch fetched = FetchRobotManifestRaw(*target_opt);
  return FormatRobotManifest(*target_opt, fetched);
}

Response AutoApi::FormatRobotManifest(std::string_view target,
                                      const RawManifestFetch& fetched) const {
  if (!fetched.ok) {
    return JsonResponse(200, {{"ok", false}, {"error", fetched.error}});
  }

  const json doc =
      json::parse(fetched.body.begin(), fetched.body.end(), nullptr,
                  /*allow_exceptions=*/false);
  if (doc.is_discarded() || !doc.is_object()) {
    return JsonResponse(
        200,
        {{"ok", false}, {"error", "robot /manifest.json is not valid JSON"}});
  }

  std::string robot_sha;
  if (const auto it = doc.find("config_sha256");
      it != doc.end() && it->is_string()) {
    robot_sha = TrimCopy(it->get<std::string>());
  }

  std::string config_status = "unknown";
  std::string reason;
  if (robot_sha.empty()) {
    config_status = "unknown";
    reason =
        "Robot manifest has empty config_sha256 (for example //:sim or source "
        "launch).";
  } else if (config_sha256_.empty()) {
    config_status = "unknown";
    reason = demo_ ? "Demo mode has no local bundle config_sha256."
                   : "Local workspace config_sha256 is unavailable.";
  } else if (robot_sha == config_sha256_) {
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
  return JsonResponse(200, payload);
}

}  // namespace studio::auto_builder
