#pragma once

// WebSocket Origin and Host validation for studio_bridge: delegates to the
// unified authority/origin validator in studio/http/loopback.h, requiring a
// single http:// or https:// Origin whose host matches the validated request
// Host (or is a loopback name: localhost, 127.0.0.1, [::1]), while binding
// Host against the listener's port and address policy to block DNS rebinding.
// Non-browser clients that omit Origin are handled by callers.

#include <cstdint>
#include <string>
#include <string_view>

#include "studio/http/loopback.h"

namespace studio {

struct WebSocketOriginPolicy {
  std::uint16_t bound_port = 0;
  bool loopback_only = false;
  std::string_view listen_host;
};

namespace detail {

inline bool AsciiLowerEq(std::string_view a, std::string_view b) noexcept {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    auto lower = [](char c) noexcept {
      return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    };
    if (lower(a[i]) != lower(b[i])) return false;
  }
  return true;
}

inline bool IsWildcardListenHost(std::string_view host) noexcept {
  return host.empty() || host == "0.0.0.0" || host == "::" || host == "[::]";
}

inline bool IsIpv4Literal(std::string_view host) noexcept {
  constexpr std::size_t kMaxIpv4OctetDigits = 3;
  constexpr int kDecimalBase = 10;
  constexpr int kMaxIpv4OctetValue = 255;
  constexpr int kIpv4OctetCount = 4;
  if (host.empty()) return false;
  int parts = 0;
  std::size_t pos = 0;
  while (pos < host.size()) {
    const std::size_t dot = host.find('.', pos);
    const std::string_view seg = (dot == std::string_view::npos)
                                     ? host.substr(pos)
                                     : host.substr(pos, dot - pos);
    if (seg.empty() || seg.size() > kMaxIpv4OctetDigits) return false;
    if (seg.size() > 1 && seg.front() == '0') return false;
    int val = 0;
    for (const char c : seg) {
      if (c < '0' || c > '9') return false;
      val = val * kDecimalBase + (c - '0');
    }
    if (val > kMaxIpv4OctetValue) return false;
    ++parts;
    if (dot == std::string_view::npos) break;
    pos = dot + 1;
    if (pos == host.size()) return false;
  }
  return parts == kIpv4OctetCount;
}

inline bool IsLocalMdnsHost(std::string_view host) noexcept {
  constexpr std::string_view kSuffix = ".local";
  if (host.size() <= kSuffix.size()) return false;
  return AsciiLowerEq(host.substr(host.size() - kSuffix.size()), kSuffix);
}

inline bool MatchesListenHost(std::string_view parsed_host,
                              std::string_view listen_host) {
  std::string wrapped;
  std::string_view candidate = listen_host;
  if (listen_host.find(':') != std::string_view::npos &&
      !listen_host.starts_with('[')) {
    wrapped = "[" + std::string{listen_host} + "]";
    candidate = wrapped;
  }
  const auto listen_auth = studio::http::ParseAuthority(candidate);
  if (!listen_auth || listen_auth->port.has_value()) return false;
  return AsciiLowerEq(parsed_host, listen_auth->host);
}

}  // namespace detail

// Whether a present WebSocket `Origin` header is allowed for `host` under the
// listener's bound port and address policy. Callers must handle absent Origin
// (allowed for non-browser clients) and duplicate Origin/Host headers
// (rejected) before calling this.
inline bool AllowedWebSocketRequest(std::string_view origin,
                                    std::string_view host,
                                    const WebSocketOriginPolicy& policy) {
  constexpr std::uint16_t kHttpDefaultPort = 80;
  const auto host_auth = studio::http::ParseAuthority(host);
  if (!host_auth) return false;
  if (policy.bound_port != 0 &&
      host_auth->port.value_or(kHttpDefaultPort) != policy.bound_port) {
    return false;
  }
  if (policy.loopback_only) {
    if (!studio::http::IsLoopbackHost(host_auth->host)) return false;
  } else if (!detail::IsWildcardListenHost(policy.listen_host)) {
    if (!studio::http::IsLoopbackHost(host_auth->host) &&
        !detail::MatchesListenHost(host_auth->host, policy.listen_host)) {
      return false;
    }
  } else {
    const bool is_ip =
        detail::IsIpv4Literal(host_auth->host) ||
        (host_auth->host.starts_with('[') && host_auth->host.ends_with(']'));
    if (!studio::http::IsLoopbackHost(host_auth->host) && !is_ip &&
        !detail::IsLocalMdnsHost(host_auth->host)) {
      return false;
    }
  }
  return studio::http::IsAllowedLoopbackOrigin(
      origin, studio::http::LoopbackOriginPolicy{
                  .allow_https = true,
                  .allow_default_port = true,
                  .matching_host = host,
              });
}

inline bool AllowedWebSocketOrigin(std::string_view origin,
                                   std::string_view host) {
  return AllowedWebSocketRequest(origin, host, {});
}

}  // namespace studio
