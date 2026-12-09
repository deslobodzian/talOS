#pragma once

// HTTP request handling, workspace/demo state, and C++ trajectory/routine
// evaluation for `//studio/auto:auto_builder` (loopback-only offline server;
// zero RTMS, zero IPC, zero UDP hardware traffic; REQ-SAFE-35).
//
// Everything except the listening socket lives here so every endpoint, path
// confinement rule, manifest fetch bound, and Host/CORS guard can be tested
// in-process as well as over loopback.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace studio::auto_builder {

struct WorkspaceState;

struct Response {
  int status = 200;
  std::string content_type = "application/json; charset=utf-8";
  std::string body;
};

struct Options {
  bool demo = false;
  std::filesystem::path robot_dir;
  std::filesystem::path config_path;
  // Path to the hermetic `bundle_builder` executable (for --config-sha256) and
  // any runfiles environment variables needed when executing it.
  // Empty disables external config_sha256 computation (yields "").
  std::filesystem::path bundle_builder_path;
  std::vector<std::pair<std::string, std::string>> bundle_builder_env;
};

// Maximum size of an incoming POST JSON request body (1 MiB).
inline constexpr std::size_t kMaxRequestBodyBytes = std::size_t{1} << 20;

// Maximum response size accepted from GET /manifest.json (1 MiB).
inline constexpr std::size_t kMaxManifestResponseBytes = std::size_t{1} << 20;

// Timeout for GET /manifest.json over POSIX sockets (1.5 s).
inline constexpr int kManifestTimeoutMs = 1500;

// Maximum concurrent outbound `/api/robot/manifest` fetches allowed before
// shedding load with HTTP 503.
inline constexpr int kMaxInFlightManifests = 4;

// Whether `content_type` has media type `application/json` (ignoring optional
// `; charset=...` parameters and ASCII case).
bool IsJsonContentType(std::string_view content_type);

// Extracts the decoded `target` query parameter from `query`, or empty string
// if absent.
std::string ExtractManifestTargetQuery(std::string_view query);

// Whether `host` (a request's Host header) names this loopback server:
// 127.0.0.1, localhost, or [::1] with `port` (or bare name on port 80).
bool AllowedHost(std::string_view host, std::uint16_t port);

// Access-Control-Allow-Origin for a single loopback Origin header
// (http://127.0.0.1:<port>, http://localhost:<port>, http://[::1]:<port>),
// or empty string for any other origin.
std::string AllowedOrigin(std::string_view origin);

// Serves static files from `root` ("/" and "/auto" map to "/auto.html") using
// studio::ReadStaticFile with lexical containment (follows Bazel runfiles
// symlinks while refusing traversal and invalid characters).
Response StaticFile(const std::filesystem::path& root, std::string_view url);

// Deterministic FIPS 180-4 SHA-256 lowercase hex digest of `data`.
std::string Sha256Hex(std::string_view data);

// Parses a `host:port` target for `/api/robot/manifest` (supports IPv4,
// hostname, or `[ipv6]` plus decimal port in [1, 65535]; rejects paths,
// schemes, whitespace, and control characters).
bool ParseManifestTarget(std::string_view target, std::string& host_out,
                         std::uint16_t& port_out);

// Bounded POSIX HTTP/1.0 GET to `http://<target>/manifest.json`.
// Enforces `timeout_ms` total deadline, `max_bytes` cap, and refuses redirects
// (3xx). Returns empty `error` on HTTP 200 with raw body in `body`.
struct RawManifestFetch {
  bool ok = false;
  int http_status = 0;
  std::string body;
  std::string error;
};

RawManifestFetch FetchRobotManifestRaw(
    std::string_view target, int timeout_ms = kManifestTimeoutMs,
    std::size_t max_bytes = kMaxManifestResponseBytes);

// Stateful workspace/demo API handler for `/api/*`.
class AutoApi {
 public:
  explicit AutoApi(Options options);
  ~AutoApi();
  AutoApi(AutoApi&&) noexcept;
  AutoApi& operator=(AutoApi&&) noexcept;
  AutoApi(const AutoApi&) = delete;
  AutoApi& operator=(const AutoApi&) = delete;

  bool is_demo() const noexcept;
  const std::filesystem::path& config_path() const noexcept;
  const std::filesystem::path& trajectories_dir() const noexcept;
  const std::string& config_sha256() const noexcept;

  // Dispatches GET/POST `/api/*` requests.
  Response HandleRequest(std::string_view method, std::string_view url,
                         std::string_view query, std::string_view body);

  Response GetProject();
  Response PostEvaluate(std::string_view body);
  Response PostPathSave(std::string_view body);
  Response PostPathDelete(std::string_view body);
  Response PostPathRename(std::string_view body);
  Response PostPathImportChoreo(std::string_view body);
  Response PostRoutineValidate(std::string_view body);
  Response PostRoutineSave(std::string_view body);
  Response PostRoutineEvaluate(std::string_view body);
  Response GetRobotManifest(std::string_view query);

  // Formats a pre-fetched raw `/manifest.json` result against the workspace's
  // current `config_sha256` (called on the event loop thread after async
  // fetch).
  Response FormatRobotManifest(std::string_view target,
                               const RawManifestFetch& fetched) const;

 private:
  bool ResolveSafeSaveTarget(std::string_view rel_path,
                             std::filesystem::path& out_abs,
                             std::string& out_normalized_rel,
                             std::string& out_error) const;
  bool ResolveSafeAutonomousToml(std::filesystem::path& out_abs,
                                 std::string& out_error) const;

  std::unique_ptr<WorkspaceState> state_;
};

}  // namespace studio::auto_builder
