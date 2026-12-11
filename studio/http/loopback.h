#pragma once

// Socket-free loopback HTTP primitives shared by studio/review and studio/auto
// (REQ-SAFE-35, REQ-OPS-41): Response value type, plain-text helper, lexical
// StaticFile adapter over //studio/bridge:static_files, loopback Host/Origin
// checks, and strict fail-closed query parsing.
//
// Deliberately free of uWebSockets/uSockets and talOS/ dependencies so pure
// unit tests link without sockets or runtime transport.

#include <cstdint>
#include <filesystem>
#include <optional>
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

// Parses `<loopback>:<port>` where `<loopback>` is `127.0.0.1`, `localhost`,
// or `[::1]` and `<port>` is a strict decimal port in [1, 65535] with no
// leading zero. Returns the port number on success, or -1 otherwise.
int LoopbackPort(std::string_view text);

// Whether `host` (a request's Host header) names this loopback server on
// `port` (allowing bare `127.0.0.1`, `localhost`, or `[::1]` only on port 80,
// where browsers omit the default port).
bool AllowedHost(std::string_view host, std::uint16_t port);

// Access-Control-Allow-Origin value for a single loopback Origin header
// (`http://127.0.0.1:<port>`, `http://localhost:<port>`, or
// `http://[::1]:<port>`), or empty string for any other origin.
std::string AllowedOrigin(std::string_view origin);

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
