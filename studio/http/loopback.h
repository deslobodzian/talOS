#pragma once

// Socket-free loopback HTTP primitives shared by studio/bridge, studio/review,
// and studio/auto (REQ-SAFE-35, REQ-OPS-41): Response value type, plain-text
// helper, lexical StaticFile adapter over //studio/bridge:static_files,
// unified authority/Host/Origin/CSRF checks, and strict fail-closed query
// parsing.
//
// Deliberately free of uWebSockets/uSockets and talOS/ dependencies so pure
// unit tests link without sockets or runtime transport.

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace studio::http {

struct Response {
  int status{200};
  std::string content_type{"application/json"};
  std::string body;
};

// Plain-text UTF-8 response with a trailing newline.
Response Plain(int status, std::string message);

// Serves static files under `root` using lexical containment (following Bazel
// runfiles symlinks while refusing traversal, '%', '\\', and '\0'). Maps "/"
// to `index_path` (default "/index.html").
Response StaticFile(const std::filesystem::path& root, std::string_view url,
                    std::string_view index_path = "/index.html");

// Strict `<host>[:<port>]` authority (lowercased host, bracketed IPv6,
// optional decimal port in [1, 65535] with no leading zero).
struct ParsedAuthority {
  std::string host;
  std::optional<std::uint16_t> port;
};

// Parses a strict `<host>[:<port>]` authority (no userinfo, path, query,
// fragment, whitespace, or non-ASCII). Returns std::nullopt on invalid input.
std::optional<ParsedAuthority> ParseAuthority(std::string_view authority);

// Extracts the port from a strict `<host>[:<port>]` authority, or std::nullopt
// when absent or malformed.
std::optional<std::uint16_t> ExtractAuthorityPort(std::string_view authority);

// Whether a lowercased authority host names loopback (`127.0.0.1`,
// `localhost`, or `[::1]`).
bool IsLoopbackHost(std::string_view lower_host) noexcept;

// Parses `<loopback>:<port>` where `<loopback>` is `127.0.0.1`, `localhost`,
// or `[::1]` and `<port>` is a strict decimal port in [1, 65535] with no
// leading zero. Returns the port number on success, or -1 otherwise.
int LoopbackPort(std::string_view text);

// Whether `host` (a request's Host header) names this loopback server on
// `port` (allowing bare `127.0.0.1`, `localhost`, or `[::1]` only on port 80,
// where browsers omit the default port).
bool AllowedHost(std::string_view host, std::uint16_t port);

// Explicit policy governing Origin validation in IsAllowedLoopbackOrigin and
// AllowedOrigin. Defaults to strict `http://<loopback>:<port>` matching
// loopback-only servers (studio_review, auto_builder).
struct LoopbackOriginPolicy {
  // Whether `https://` origins are accepted alongside `http://`.
  bool allow_https{false};
  // Whether the origin may omit an explicit port (default port 80/443).
  bool allow_default_port{false};
  // When set, validates `matching_host` as a strict authority (failing closed
  // on empty or malformed Host) and permits origins whose host matches it in
  // addition to loopback hosts (used by studio_bridge on non-loopback deploys).
  std::optional<std::string_view> matching_host{std::nullopt};
};

// Whether a single `origin` header satisfies `policy`.
bool IsAllowedLoopbackOrigin(std::string_view origin,
                             const LoopbackOriginPolicy& policy = {});

// Access-Control-Allow-Origin value for a single Origin header satisfying
// `policy` (default: strict `http://<loopback>:<port>`), or empty string
// otherwise.
std::string AllowedOrigin(std::string_view origin,
                          const LoopbackOriginPolicy& policy = {});

// Policy for validating Host, Origin, and optional JSON Content-Type headers
// on HTTP write / preflight endpoints.
struct WriteOriginPolicy {
  std::uint16_t bound_port{0};
  bool loopback_only{true};
  bool require_json_content_type{false};
  bool allow_https_origin{true};
  bool allow_default_origin_port{true};
  bool allow_matching_host_origin{true};
};

struct WriteOriginCheck {
  bool ok{false};
  int status{403};
  std::string error;
  std::string allowed_origin;
};

// Validates lowercased (name, value) HTTP request headers against `policy`.
WriteOriginCheck CheckWriteOriginHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    const WriteOriginPolicy& policy);

// Extracts an allowed CORS Origin header from lowercased (name, value)
// headers, requiring a single Host and single Origin matching `policy` (when
// `allow_matching_host` is true, `matching_host` is bound to the request's
// Host header). Returns empty string otherwise.
std::string AllowedCorsOriginForHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    bool allow_https = true, bool allow_default_port = true,
    bool allow_matching_host = true);

// Whether `content_type` has media type `application/json` (ignoring optional
// `; charset=...` parameters, surrounding ASCII whitespace, and ASCII case).
bool IsJsonContentType(std::string_view content_type) noexcept;

// Parses `query` (`k1=v1&k2=v2`) in order, percent-decoding both keys and
// values (`+` as space, `%XX` hex escapes). Fails closed (clears `out` and
// returns false) on any malformed `%` escape.
bool ParseQuery(std::string_view query,
                std::vector<std::pair<std::string, std::string>>& out);

// Returns the first decoded value for `key` in `query`, or std::nullopt if
// `key` is absent or `query` contains any malformed `%` escape (fail closed).
std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key);

}  // namespace studio::http
