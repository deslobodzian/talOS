#pragma once

// WebSocket Origin validation for studio_bridge: when a browser sends an
// Origin header on a WebSocket upgrade (/telemetry or /drive), require a
// single http:// or https:// Origin whose host matches the request's Host
// (or is a loopback name: localhost, 127.0.0.1, [::1]), rejecting cross-origin
// browser hijacks while allowing non-browser clients that omit Origin.

#include <charconv>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace studio {

namespace detail {

inline bool IsValidPort(std::string_view digits) {
  if (digits.empty() || digits.front() == '0') return false;
  int port = 0;
  const auto [end, error] =
      std::from_chars(digits.data(), digits.data() + digits.size(), port);
  return error == std::errc{} && end == digits.data() + digits.size() &&
         port >= 1 && port <= 65535;
}

inline char AsciiLower(char c) {
  return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

inline bool EqualsIgnoreCase(std::string_view a, std::string_view b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (AsciiLower(a[i]) != AsciiLower(b[i])) return false;
  }
  return true;
}

inline bool IsHostChar(char c) {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '-' || c == '.';
}

inline bool IsIpv6Char(char c) {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
         (c >= 'A' && c <= 'F') || c == ':' || c == '.';
}

// Extracts and lowercases the host component from a strict `<host>[:<port>]`
// authority (no userinfo, path, query, fragment, whitespace, or non-ASCII).
inline std::optional<std::string> ExtractAuthorityHost(
    std::string_view authority) {
  if (authority.empty()) return std::nullopt;
  std::string_view host;
  if (authority.front() == '[') {
    const std::size_t close = authority.find(']');
    if (close == std::string_view::npos || close <= 1) return std::nullopt;
    const std::string_view inside = authority.substr(1, close - 1);
    for (const char c : inside) {
      if (!IsIpv6Char(c)) return std::nullopt;
    }
    const std::string_view rest = authority.substr(close + 1);
    if (!rest.empty()) {
      if (rest.front() != ':' || !IsValidPort(rest.substr(1))) {
        return std::nullopt;
      }
    }
    host = authority.substr(0, close + 1);
  } else {
    const std::size_t colon = authority.find(':');
    if (colon != std::string_view::npos) {
      if (!IsValidPort(authority.substr(colon + 1))) return std::nullopt;
      host = authority.substr(0, colon);
    } else {
      host = authority;
    }
    if (host.empty()) return std::nullopt;
    for (const char c : host) {
      if (!IsHostChar(c)) return std::nullopt;
    }
  }
  std::string lower;
  lower.reserve(host.size());
  for (const char c : host) lower.push_back(AsciiLower(c));
  return lower;
}

inline bool IsLoopbackHost(std::string_view lower_host) {
  return lower_host == "localhost" || lower_host == "127.0.0.1" ||
         lower_host == "[::1]";
}

}  // namespace detail

// Whether a present WebSocket `Origin` header is allowed for a request carrying
// `host`. Callers must handle absent Origin (allowed for non-browser clients)
// and duplicate Origin/Host headers (rejected) before calling this.
inline bool AllowedWebSocketOrigin(std::string_view origin,
                                   std::string_view host) {
  const std::size_t sep = origin.find("://");
  if (sep == std::string_view::npos) return false;
  const std::string_view scheme = origin.substr(0, sep);
  if (!detail::EqualsIgnoreCase(scheme, "http") &&
      !detail::EqualsIgnoreCase(scheme, "https")) {
    return false;
  }
  const auto origin_host = detail::ExtractAuthorityHost(origin.substr(sep + 3));
  const auto request_host = detail::ExtractAuthorityHost(host);
  if (!origin_host || !request_host) return false;
  return *origin_host == *request_host || detail::IsLoopbackHost(*origin_host);
}

}  // namespace studio
