#include "studio/http/loopback.h"

#include <charconv>
#include <cstddef>
#include <utility>

#include "studio/bridge/static_files.h"

namespace studio::http {
namespace {

namespace fs = std::filesystem;

constexpr int kMinTcpPort = 1;
constexpr int kMaxTcpPort = 65535;
constexpr std::uint16_t kHttpDefaultPort = 80;
constexpr int kHexDigitBase = 10;
constexpr int kHexHighNibbleMultiplier = 16;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusContentTooLarge = 413;
constexpr int kHttpStatusUnsupportedMediaType = 415;
constexpr std::string_view kSchemeSep = "://";

char AsciiLower(char c) noexcept {
  return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool EqualsIgnoreCase(std::string_view a, std::string_view b) noexcept {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (AsciiLower(a[i]) != AsciiLower(b[i])) return false;
  }
  return true;
}

bool IsHostChar(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '-' || c == '.';
}

bool IsIpv6Char(char c) noexcept {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
         (c >= 'A' && c <= 'F') || c == ':' || c == '.';
}

std::optional<std::uint16_t> ParseStrictPort(std::string_view digits) noexcept {
  if (digits.empty() || digits.front() == '0') return std::nullopt;
  int port = 0;
  const auto [end, error] =
      std::from_chars(digits.data(), digits.data() + digits.size(), port);
  if (error != std::errc{} || end != digits.data() + digits.size() ||
      port < kMinTcpPort || port > kMaxTcpPort) {
    return std::nullopt;
  }
  return static_cast<std::uint16_t>(port);
}

int HexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + kHexDigitBase;
  if (c >= 'A' && c <= 'F') return c - 'A' + kHexDigitBase;
  return -1;
}

bool PercentDecodeStrict(std::string_view text, std::string& out) {
  out.clear();
  out.reserve(text.size());
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c == '+') {
      out.push_back(' ');
    } else if (c != '%') {
      out.push_back(c);
    } else {
      if (i + 2 >= text.size()) return false;
      const int high = HexNibble(text[i + 1]);
      const int low = HexNibble(text[i + 2]);
      if (high < 0 || low < 0) return false;
      out.push_back(static_cast<char>(high * kHexHighNibbleMultiplier + low));
      i += 2;
    }
  }
  return true;
}

}  // namespace

Response Plain(int status, std::string message) {
  return {status, "text/plain; charset=utf-8", std::move(message) + "\n"};
}

Response StaticFile(const fs::path& root, std::string_view url,
                    std::string_view index_path) {
  const std::string_view mapped = url == "/" ? index_path : url;
  const studio::StaticFileResult result = studio::ReadStaticFile(
      root, mapped, {.containment = studio::Containment::kLexical});
  switch (result.status) {
    case kHttpStatusOk:
      return {kHttpStatusOk, std::string{result.content_type}, result.body};
    case kHttpStatusBadRequest:
      return Plain(kHttpStatusBadRequest, "bad path");
    case kHttpStatusContentTooLarge:
      return Plain(kHttpStatusContentTooLarge, "too large");
    default:
      return Plain(kHttpStatusNotFound, "not found");
  }
}

std::optional<ParsedAuthority> ParseAuthority(std::string_view authority) {
  if (authority.empty()) return std::nullopt;
  std::string_view host;
  std::optional<std::uint16_t> port;
  if (authority.front() == '[') {
    const std::size_t close = authority.find(']');
    if (close == std::string_view::npos || close <= 1) return std::nullopt;
    const std::string_view inside = authority.substr(1, close - 1);
    for (const char c : inside) {
      if (!IsIpv6Char(c)) return std::nullopt;
    }
    const std::string_view rest = authority.substr(close + 1);
    if (!rest.empty()) {
      if (rest.front() != ':') return std::nullopt;
      port = ParseStrictPort(rest.substr(1));
      if (!port) return std::nullopt;
    }
    host = authority.substr(0, close + 1);
  } else {
    const std::size_t colon = authority.find(':');
    if (colon != std::string_view::npos) {
      port = ParseStrictPort(authority.substr(colon + 1));
      if (!port) return std::nullopt;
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
  return ParsedAuthority{.host = std::move(lower), .port = port};
}

std::optional<std::uint16_t> ExtractAuthorityPort(std::string_view authority) {
  const auto parsed = ParseAuthority(authority);
  return parsed ? parsed->port : std::nullopt;
}

bool IsLoopbackHost(std::string_view lower_host) noexcept {
  return lower_host == "127.0.0.1" || lower_host == "localhost" ||
         lower_host == "[::1]";
}

int LoopbackPort(std::string_view text) {
  const auto parsed = ParseAuthority(text);
  if (!parsed || !parsed->port || !IsLoopbackHost(parsed->host)) return -1;
  return static_cast<int>(*parsed->port);
}

bool AllowedHost(std::string_view host, std::uint16_t port) {
  const auto parsed = ParseAuthority(host);
  if (!parsed || !IsLoopbackHost(parsed->host)) return false;
  if (!parsed->port) return port == kHttpDefaultPort;
  return *parsed->port == port;
}

bool IsAllowedLoopbackOrigin(std::string_view origin,
                             const LoopbackOriginPolicy& policy) {
  const std::size_t sep = origin.find(kSchemeSep);
  if (sep == std::string_view::npos) return false;
  const std::string_view scheme = origin.substr(0, sep);
  const bool scheme_ok =
      EqualsIgnoreCase(scheme, "http") ||
      (policy.allow_https && EqualsIgnoreCase(scheme, "https"));
  if (!scheme_ok) return false;

  const auto origin_auth =
      ParseAuthority(origin.substr(sep + kSchemeSep.size()));
  if (!origin_auth) return false;
  if (!policy.allow_default_port && !origin_auth->port) return false;

  if (policy.matching_host.has_value()) {
    const auto request_auth = ParseAuthority(*policy.matching_host);
    if (!request_auth) return false;
    return origin_auth->host == request_auth->host ||
           IsLoopbackHost(origin_auth->host);
  }
  return IsLoopbackHost(origin_auth->host);
}

std::string AllowedOrigin(std::string_view origin,
                          const LoopbackOriginPolicy& policy) {
  return IsAllowedLoopbackOrigin(origin, policy) ? std::string{origin}
                                                 : std::string{};
}

WriteOriginCheck CheckWriteOriginHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    const WriteOriginPolicy& policy) {
  WriteOriginCheck out;
  std::string_view host;
  int host_count = 0;
  std::string_view origin;
  int origin_count = 0;
  std::string_view content_type;
  int content_type_count = 0;
  for (const auto& [key, value] : headers) {
    if (key == "host") {
      ++host_count;
      host = value;
    } else if (key == "origin") {
      ++origin_count;
      origin = value;
    } else if (key == "content-type") {
      ++content_type_count;
      content_type = value;
    }
  }
  if (host_count != 1) {
    out.status = kHttpStatusForbidden;
    out.error = "missing or duplicate Host header";
    return out;
  }
  const auto host_auth = ParseAuthority(host);
  if (!host_auth) {
    out.status = kHttpStatusForbidden;
    out.error = "invalid Host header";
    return out;
  }
  if (policy.loopback_only && !IsLoopbackHost(host_auth->host)) {
    out.status = kHttpStatusForbidden;
    out.error = "non-loopback Host header refused";
    return out;
  }
  if (policy.bound_port != 0 && host_auth->port &&
      *host_auth->port != policy.bound_port) {
    out.status = kHttpStatusForbidden;
    out.error = "Host header port does not match listener";
    return out;
  }
  if (origin_count > 1) {
    out.status = kHttpStatusForbidden;
    out.error = "duplicate Origin header refused";
    return out;
  }
  if (origin_count == 1) {
    LoopbackOriginPolicy origin_policy{
        .allow_https = policy.allow_https_origin,
        .allow_default_port = policy.allow_default_origin_port,
        .matching_host = policy.allow_matching_host_origin
                             ? std::optional<std::string_view>{host}
                             : std::nullopt,
    };
    if (!IsAllowedLoopbackOrigin(origin, origin_policy)) {
      out.status = kHttpStatusForbidden;
      out.error = "cross-origin write request refused";
      return out;
    }
    out.allowed_origin = std::string{origin};
  }
  if (policy.require_json_content_type &&
      (content_type_count != 1 || !IsJsonContentType(content_type))) {
    out.status = kHttpStatusUnsupportedMediaType;
    out.error = "Content-Type must be application/json";
    return out;
  }
  out.ok = true;
  out.status = kHttpStatusOk;
  return out;
}

std::string AllowedCorsOriginForHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    bool allow_https, bool allow_default_port, bool allow_matching_host) {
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
  if (origin_count != 1 || host_count != 1) return {};
  const LoopbackOriginPolicy policy{
      .allow_https = allow_https,
      .allow_default_port = allow_default_port,
      .matching_host = allow_matching_host
                           ? std::optional<std::string_view>{host}
                           : std::nullopt,
  };
  return AllowedOrigin(origin, policy);
}

bool IsJsonContentType(std::string_view content_type) noexcept {
  const std::size_t semi = content_type.find(';');
  std::string_view media = semi == std::string_view::npos
                               ? content_type
                               : content_type.substr(0, semi);
  while (!media.empty() && (media.front() == ' ' || media.front() == '\t' ||
                            media.front() == '\r' || media.front() == '\n')) {
    media.remove_prefix(1);
  }
  while (!media.empty() && (media.back() == ' ' || media.back() == '\t' ||
                            media.back() == '\r' || media.back() == '\n')) {
    media.remove_suffix(1);
  }
  constexpr std::string_view kExpected = "application/json";
  if (media.size() != kExpected.size()) return false;
  for (std::size_t i = 0; i < kExpected.size(); ++i) {
    char c = media[i];
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    if (c != kExpected[i]) return false;
  }
  return true;
}

bool ParseQuery(std::string_view query,
                std::vector<std::pair<std::string, std::string>>& out) {
  out.clear();
  while (!query.empty()) {
    const std::size_t amp = query.find('&');
    const std::string_view part = query.substr(0, amp);
    query = amp == std::string_view::npos ? std::string_view{}
                                          : query.substr(amp + 1);
    if (part.empty()) continue;
    const std::size_t eq = part.find('=');
    std::string key;
    std::string value;
    if (!PercentDecodeStrict(part.substr(0, eq), key)) {
      out.clear();
      return false;
    }
    if (eq != std::string_view::npos &&
        !PercentDecodeStrict(part.substr(eq + 1), value)) {
      out.clear();
      return false;
    }
    out.emplace_back(std::move(key), std::move(value));
  }
  return true;
}

std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key) {
  std::vector<std::pair<std::string, std::string>> params;
  if (!ParseQuery(query, params)) return std::nullopt;
  for (auto& [k, v] : params) {
    if (k == key) return std::move(v);
  }
  return std::nullopt;
}

}  // namespace studio::http
