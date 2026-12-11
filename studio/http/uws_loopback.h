#pragma once

// Shared uWebSockets loopback server primitives for studio_review,
// auto_builder, and studio_bridge (REQ-SAFE-35, REQ-OPS-34, REQ-OPS-41):
// RFC 9110 status lines, strict unsigned/port parsing, exclusive 127.0.0.1
// binding, duplicate-Host rejection, parameterized CORS/CSRF security header
// writing, and clean process shutdown.

#include <App.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "studio/http/loopback.h"

namespace studio::http {

// The one interface loopback-only servers bind (studio_review, auto_builder).
inline constexpr const char* kLoopbackHost = "127.0.0.1";
inline constexpr std::uint16_t kMaxTcpPort = 65535;

// RFC 9110 HTTP status line (including standardized "413 Content Too Large").
const char* StatusLine(int status);

// Parses a non-empty unsigned decimal integer in [0, `max`].
bool ParseUnsigned(std::string_view text, std::uint64_t max,
                   std::uint64_t& out);

// Parses a TCP port in [0, 65535] (port 0 asks the OS for an ephemeral port).
bool ParsePort(std::string_view text, std::uint16_t& out);

// Resolves `path` relative to BUILD_WORKING_DIRECTORY when invoked via
// `bazel run` with a relative path.
std::filesystem::path ResolveFromInvocationDir(std::string_view path);

// Returns the listening socket's kernel-assigned address as "host:port"
// (or "?" on getsockname failure).
std::string BoundAddress(us_listen_socket_t* listener);

struct LoopbackListener {
  us_listen_socket_t* socket = nullptr;
  std::uint16_t port = 0;
  std::string bound_address;
};

// Binds `app` exclusively to 127.0.0.1:`port` (LIBUS_LISTEN_EXCLUSIVE_PORT,
// preventing SO_REUSEPORT sharing with another process). Throws
// std::runtime_error if binding or reading the bound port fails.
LoopbackListener ListenLoopbackExclusive(uWS::App& app, std::uint16_t port);

enum class CorsPolicy {
  // Read-only loopback viewer (studio_review): echoes a single valid loopback
  // Origin in Access-Control-Allow-Origin and omits the header on
  // non-loopback or duplicate Origin without rejecting the request.
  kReadOnlyLoopback,
  // Mutating loopback server (auto_builder): rejects any non-loopback or
  // duplicate Origin with 403 (CSRF guard) and emits Access-Control-Allow-*
  // headers on valid loopback Origins.
  kStrictCsrfLoopback,
};

struct LoopbackHeaderPolicy {
  std::string_view server_name = "server";
  CorsPolicy cors = CorsPolicy::kReadOnlyLoopback;
  std::string_view allow_methods = "GET";
  std::string_view cors_allow_headers;
};

struct LoopbackRequestCheck {
  bool ok = false;
  int error_status = 403;
  std::string error_body;
  std::string allowed_origin;
};

// Pure header validation over lowercased (name, value) pairs: enforces exactly
// one valid loopback Host header (400 on missing/duplicate Host, 403 on
// non-loopback or wrong-port Host) and applies `policy.cors` to Origin headers.
LoopbackRequestCheck CheckLoopbackHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    std::uint16_t bound_port, const LoopbackHeaderPolicy& policy);

// Validates a live uWebSockets request using CheckLoopbackHeaders.
LoopbackRequestCheck CheckLoopbackRequest(uWS::HttpRequest* req,
                                          std::uint16_t bound_port,
                                          const LoopbackHeaderPolicy& policy);

// Writes status, optional Allow header, policy-appropriate CORS headers,
// Vary: Origin, Content-Type, X-Content-Type-Options: nosniff, and
// Cache-Control: no-store, then ends the response with `response.body`.
void WriteLoopbackResponse(uWS::HttpResponse<false>* res,
                           const Response& response,
                           std::string_view allowed_origin,
                           const LoopbackHeaderPolicy& policy,
                           bool emit_allow_header = false);

// Accumulates a uWebSockets POST/PUT request body up to `max_bytes`, tracking
// client aborts. Calls `on_too_large()` once if the payload exceeds
// `max_bytes`, or `on_complete(std::string)` once the final chunk arrives.
template <typename OnComplete, typename OnTooLarge>
void ReadUwsBodyBounded(uWS::HttpResponse<false>* res, std::size_t max_bytes,
                        OnComplete&& on_complete, OnTooLarge&& on_too_large) {
  struct BodyState {
    std::string body;
    bool aborted = false;
  };
  auto state = std::make_shared<BodyState>();
  res->onAborted([state]() { state->aborted = true; });
  res->onData([state, max_bytes,
               on_complete = std::forward<OnComplete>(on_complete),
               on_too_large = std::forward<OnTooLarge>(on_too_large)](
                  std::string_view chunk, bool is_last) mutable {
    if (state->aborted) return;
    if (chunk.size() > max_bytes ||
        state->body.size() > max_bytes - chunk.size()) {
      state->aborted = true;
      on_too_large();
      return;
    }
    state->body.append(chunk.data(), chunk.size());
    if (is_last) on_complete(std::move(state->body));
  });
}

// Runs `app.run()` and terminates cleanly via std::exit(0) without running
// uWS::App's destructor (which deletes its topic tree before passing the freed
// pointer to Loop::removePostHandler as a map key).
[[noreturn]] void RunLoopbackAppAndExit(uWS::App& app);

}  // namespace studio::http
