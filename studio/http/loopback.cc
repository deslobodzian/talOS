#include "studio/http/loopback.h"

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <utility>

#include "studio/bridge/static_files.h"

namespace studio::http {
namespace {

namespace fs = std::filesystem;

constexpr std::string_view kLoopbackNames[] = {"127.0.0.1", "localhost",
                                               "[::1]"};
constexpr int kMinTcpPort = 1;
constexpr int kMaxTcpPort = 65535;
constexpr std::uint16_t kHttpDefaultPort = 80;
constexpr int kHexDigitBase = 10;
constexpr int kHexHighNibbleMultiplier = 16;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusContentTooLarge = 413;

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
        digits.front() == '0' || port < kMinTcpPort || port > kMaxTcpPort) {
      return -1;
    }
    return port;
  }
  return -1;
}

bool AllowedHost(std::string_view host, std::uint16_t port) {
  if (port == kHttpDefaultPort &&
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
