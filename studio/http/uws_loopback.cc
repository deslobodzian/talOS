#include "studio/http/uws_loopback.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

#include <charconv>
#include <cstddef>
#include <cstdlib>
#include <stdexcept>
#include <vector>

namespace studio::http {
namespace {

constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusNoContent = 204;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusMethodNotAllowed = 405;
constexpr int kHttpStatusConflict = 409;
constexpr int kHttpStatusContentTooLarge = 413;
constexpr int kHttpStatusUnsupportedMediaType = 415;
constexpr int kHttpStatusUnprocessableContent = 422;
constexpr int kHttpStatusServiceUnavailable = 503;

}  // namespace

const char* StatusLine(int status) {
  switch (status) {
    case kHttpStatusOk:
      return "200 OK";
    case kHttpStatusNoContent:
      return "204 No Content";
    case kHttpStatusBadRequest:
      return "400 Bad Request";
    case kHttpStatusForbidden:
      return "403 Forbidden";
    case kHttpStatusNotFound:
      return "404 Not Found";
    case kHttpStatusMethodNotAllowed:
      return "405 Method Not Allowed";
    case kHttpStatusConflict:
      return "409 Conflict";
    case kHttpStatusContentTooLarge:
      return "413 Content Too Large";
    case kHttpStatusUnsupportedMediaType:
      return "415 Unsupported Media Type";
    case kHttpStatusUnprocessableContent:
      return "422 Unprocessable Content";
    case kHttpStatusServiceUnavailable:
      return "503 Service Unavailable";
    default:
      return "500 Internal Server Error";
  }
}

bool ParseUnsigned(std::string_view text, std::uint64_t max,
                   std::uint64_t& out) {
  if (text.empty()) return false;
  const auto [end, error] =
      std::from_chars(text.data(), text.data() + text.size(), out);
  return error == std::errc{} && end == text.data() + text.size() && out <= max;
}

bool ParsePort(std::string_view text, std::uint16_t& out) {
  std::uint64_t parsed = 0;
  if (!ParseUnsigned(text, kMaxTcpPort, parsed)) return false;
  out = static_cast<std::uint16_t>(parsed);
  return true;
}

std::filesystem::path ResolveFromInvocationDir(std::string_view path) {
  std::filesystem::path given{path};
  const char* invoked = std::getenv("BUILD_WORKING_DIRECTORY");
  if (given.is_absolute() || invoked == nullptr) return given;
  return std::filesystem::path{invoked} / given;
}

std::string BoundAddress(us_listen_socket_t* listener) {
  if (listener == nullptr) return "?";
#ifdef _WIN32
  const auto fd = reinterpret_cast<SOCKET>(
      us_socket_get_native_handle(0, reinterpret_cast<us_socket_t*>(listener)));
#else
  const auto fd = static_cast<int>(
      reinterpret_cast<std::intptr_t>(us_socket_get_native_handle(
          0, reinterpret_cast<us_socket_t*>(listener))));
#endif
  sockaddr_storage address{};
  socklen_t length = sizeof(address);
  if (::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) != 0) {
    return "?";
  }
  char host[INET6_ADDRSTRLEN] = {};
  std::uint16_t port = 0;
  if (address.ss_family == AF_INET) {
    const auto* v4 = reinterpret_cast<const sockaddr_in*>(&address);
    ::inet_ntop(AF_INET, &v4->sin_addr, host, sizeof(host));
    port = ntohs(v4->sin_port);
  } else if (address.ss_family == AF_INET6) {
    const auto* v6 = reinterpret_cast<const sockaddr_in6*>(&address);
    ::inet_ntop(AF_INET6, &v6->sin6_addr, host, sizeof(host));
    port = ntohs(v6->sin6_port);
  }
  return std::string{host} + ':' + std::to_string(port);
}

LoopbackListener ListenLoopbackExclusive(uWS::App& app, std::uint16_t port) {
  us_listen_socket_t* listener = nullptr;
  app.listen(kLoopbackHost, static_cast<int>(port), LIBUS_LISTEN_EXCLUSIVE_PORT,
             [&listener](us_listen_socket_t* token) { listener = token; });
  if (listener == nullptr) {
    throw std::runtime_error("cannot listen on " + std::string{kLoopbackHost} +
                             ':' + std::to_string(port));
  }
  const std::string bound = BoundAddress(listener);
  const std::size_t colon = bound.rfind(':');
  std::uint16_t parsed_port = 0;
  if (colon == std::string::npos ||
      !ParsePort(std::string_view{bound}.substr(colon + 1), parsed_port)) {
    throw std::runtime_error("cannot read the bound port");
  }
  return {.socket = listener, .port = parsed_port, .bound_address = bound};
}

LoopbackRequestCheck CheckLoopbackHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    std::uint16_t bound_port, const LoopbackHeaderPolicy& policy) {
  LoopbackRequestCheck out;
  std::string_view host;
  int host_count = 0;
  std::string_view origin;
  int origin_count = 0;
  for (const auto& [key, value] : headers) {
    if (key == "host") {
      ++host_count;
      host = value;
    } else if (key == "origin") {
      ++origin_count;
      origin = value;
    }
  }
  if (host_count != 1) {
    out.error_status = kHttpStatusBadRequest;
    out.error_body = "missing or duplicate Host header\n";
    return out;
  }
  if (!AllowedHost(host, bound_port)) {
    out.error_status = kHttpStatusForbidden;
    out.error_body = std::string{policy.server_name} +
                     " answers only 127.0.0.1, localhost or [::1] with its "
                     "port\n";
    return out;
  }
  if (policy.cors == CorsPolicy::kStrictCsrfLoopback) {
    if (origin_count > 1) {
      out.error_status = kHttpStatusForbidden;
      out.error_body = "duplicate Origin header refused\n";
      return out;
    }
    if (origin_count == 1) {
      out.allowed_origin = AllowedOrigin(origin);
      if (out.allowed_origin.empty()) {
        out.error_status = kHttpStatusForbidden;
        out.error_body = "cross-origin request refused\n";
        return out;
      }
    }
  } else {
    // Read-only CORS: emit Access-Control-Allow-Origin only for a single valid
    // loopback Origin; omit it on non-loopback or duplicate Origin.
    if (origin_count == 1) {
      out.allowed_origin = AllowedOrigin(origin);
    }
  }
  out.ok = true;
  return out;
}

LoopbackRequestCheck CheckLoopbackRequest(uWS::HttpRequest* req,
                                          std::uint16_t bound_port,
                                          const LoopbackHeaderPolicy& policy) {
  std::vector<std::pair<std::string_view, std::string_view>> headers;
  for (const auto& [key, value] : *req) {
    if (key == "host" || key == "origin") {
      headers.emplace_back(key, value);
    }
  }
  return CheckLoopbackHeaders(headers, bound_port, policy);
}

void WriteLoopbackResponse(uWS::HttpResponse<false>* res,
                           const Response& response,
                           std::string_view allowed_origin,
                           const LoopbackHeaderPolicy& policy,
                           bool emit_allow_header) {
  res->writeStatus(StatusLine(response.status));
  if (emit_allow_header && !policy.allow_methods.empty()) {
    res->writeHeader("Allow", policy.allow_methods);
  }
  if (!allowed_origin.empty()) {
    res->writeHeader("Access-Control-Allow-Origin", allowed_origin);
    if (policy.cors == CorsPolicy::kStrictCsrfLoopback) {
      if (!policy.allow_methods.empty()) {
        res->writeHeader("Access-Control-Allow-Methods", policy.allow_methods);
      }
      if (!policy.cors_allow_headers.empty()) {
        res->writeHeader("Access-Control-Allow-Headers",
                         policy.cors_allow_headers);
      }
    }
  }
  res->writeHeader("Vary", "Origin")
      ->writeHeader("Content-Type", response.content_type)
      ->writeHeader("X-Content-Type-Options", "nosniff")
      ->writeHeader("Cache-Control", "no-store")
      ->end(response.body);
}

[[noreturn]] void RunLoopbackAppAndExit(uWS::App& app) {
  app.run();
  std::exit(0);
}

}  // namespace studio::http
