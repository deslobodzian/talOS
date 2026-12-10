#include "studio/auto/auto_http_util.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/auto/auto_api.h"
#include "studio/http/bounded_file.h"
#include "studio/http/loopback.h"
#include "studio/http/path_confinement.h"
#include "talOS/launcher/file_digest.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;

constexpr int kMinTcpPort = 1;
constexpr int kMaxTcpPort = 65535;
constexpr std::size_t kMaxTargetBytes = 255;
constexpr unsigned char kMinPrintableAscii = 0x20U;
constexpr unsigned char kDelAscii = 0x7fU;
constexpr std::size_t kFormatBufBytes = 64;
constexpr std::size_t kHttpHeaderBufBytes = 16384;
constexpr std::size_t kReadChunkBytes = 8192;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusRedirectMin = 300;
constexpr int kHttpStatusRedirectMax = 400;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusForbidden = 403;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusConflict = 409;
constexpr int kHttpStatusInternalError = 500;
constexpr mode_t kRegularFileMode = 0644;
constexpr std::size_t kHttpStatusCodeDigits = 3;
constexpr std::size_t kHttpHeaderTerminatorBytes = 4;
constexpr std::size_t kTomlEscapeReservePadBytes = 4;
constexpr unsigned int kNibbleMask = 0xfU;
constexpr int kNibbleBits = 4;

int RemainingMs(std::chrono::steady_clock::time_point deadline) {
  const auto now = std::chrono::steady_clock::now();
  if (now >= deadline) return 0;
  return static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
          .count());
}

bool IsPermissionErrno(int err) noexcept {
  return err == EACCES || err == EROFS || err == EPERM;
}

}  // namespace

namespace internal {

Response JsonResponse(int status, const nlohmann::json& payload) {
  return {status, "application/json; charset=utf-8", payload.dump()};
}

Response PlainResponse(int status, std::string message) {
  return studio::http::Plain(status, std::move(message));
}

std::string ReadWholeFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::optional<std::string> ReadRegularFileBounded(const fs::path& path,
                                                  std::size_t max_bytes,
                                                  std::string& out_error) {
  auto result = studio::http::ReadBoundedFile(
      path, max_bytes, {.follow_symlinks = false, .allow_empty = true});
  if (result.status != studio::http::BoundedFileStatus::kOk) {
    out_error = std::move(result.error);
    return std::nullopt;
  }
  return std::move(result.body);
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

std::string FormatFixed(double value, int precision) {
  char buf[kFormatBufBytes];
  const int n = std::snprintf(buf, sizeof(buf), "%.*f", precision, value);
  if (n <= 0) return "0";
  const auto len =
      std::min<std::size_t>(static_cast<std::size_t>(n), sizeof(buf) - 1);
  return std::string(buf, len);
}

std::string EscapeTomlString(std::string_view text) {
  static constexpr char kHexDigits[] = "0123456789abcdef";
  std::string out;
  out.reserve(text.size() + kTomlEscapeReservePadBytes);
  for (const char c : text) {
    const auto uc = static_cast<unsigned char>(c);
    if (c == '\\') {
      out += "\\\\";
    } else if (c == '"') {
      out += "\\\"";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c == '\t') {
      out += "\\t";
    } else if (uc < kMinPrintableAscii || uc == kDelAscii) {
      out += "\\u00";
      out.push_back(kHexDigits[(uc >> kNibbleBits) & kNibbleMask]);
      out.push_back(kHexDigits[uc & kNibbleMask]);
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key) {
  return studio::http::QueryParam(query, key);
}

bool PathStaysInsideDir(const fs::path& canonical_root,
                        const fs::path& candidate_abs) {
  return studio::http::ConfinePathUnderDir(
             canonical_root, candidate_abs,
             {.require_existing_regular_file = false})
      .has_value();
}

AtomicWriteResult WriteFileAtomically(const fs::path& abs_target,
                                      std::string_view display_path,
                                      std::string_view content,
                                      std::uint64_t& save_seq,
                                      bool refuse_overwrite) {
  const fs::path tmp_path =
      abs_target.parent_path() /
      ("." + abs_target.filename().string() + ".tmp." +
       std::to_string(::getpid()) + "." + std::to_string(++save_seq));
  ScopedFd fd(::open(tmp_path.c_str(),
                     O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC,
                     kRegularFileMode));
  if (!fd.valid()) {
    const int err = errno;
    const bool perm = IsPermissionErrno(err);
    return {false, perm ? kHttpStatusForbidden : kHttpStatusInternalError,
            perm ? "permission_denied" : "invalid_path",
            "cannot write " + std::string(display_path) + ": " +
                std::strerror(err)};
  }

  std::size_t written = 0;
  while (written < content.size()) {
    const ssize_t n =
        ::write(fd.get(), content.data() + written, content.size() - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      const int err = errno;
      fd.reset();
      ::unlink(tmp_path.c_str());
      const bool perm = IsPermissionErrno(err);
      return {false, perm ? kHttpStatusForbidden : kHttpStatusInternalError,
              perm ? "permission_denied" : "invalid_path",
              "write failed for " + std::string(display_path) + ": " +
                  std::strerror(err)};
    }
    written += static_cast<std::size_t>(n);
  }
  (void)::fsync(fd.get());
  fd.reset();

  if (refuse_overwrite) {
    if (::link(tmp_path.c_str(), abs_target.c_str()) != 0) {
      const int err = errno;
      ::unlink(tmp_path.c_str());
      if (err == EEXIST) {
        return {false, kHttpStatusConflict, "conflict",
                "destination already exists: " + std::string(display_path)};
      }
      const bool perm = IsPermissionErrno(err);
      return {false, perm ? kHttpStatusForbidden : kHttpStatusInternalError,
              perm ? "permission_denied" : "invalid_path",
              "cannot publish " + std::string(display_path) + ": " +
                  std::strerror(err)};
    }
    (void)::unlink(tmp_path.c_str());
    return {true, kHttpStatusOk, {}, {}};
  }

  if (::rename(tmp_path.c_str(), abs_target.c_str()) != 0) {
    const int err = errno;
    ::unlink(tmp_path.c_str());
    const bool perm = IsPermissionErrno(err);
    return {false, perm ? kHttpStatusForbidden : kHttpStatusInternalError,
            perm ? "permission_denied" : "invalid_path",
            "rename failed for " + std::string(display_path) + ": " +
                std::strerror(err)};
  }
  return {true, kHttpStatusOk, {}, {}};
}

bool ParseOptionalForceFlag(const nlohmann::json& req, bool& force_out,
                            std::string& error_out) {
  force_out = false;
  const auto it = req.find("force");
  if (it == req.end() || it->is_null()) return true;
  if (!it->is_boolean()) {
    error_out = "'force' must be a boolean";
    return false;
  }
  force_out = it->get<bool>();
  return true;
}

std::optional<Response> CheckExistingRegularPath(const fs::path& abs_path,
                                                 std::string_view display_rel,
                                                 std::string_view role) {
  struct stat st {};
  if (::lstat(abs_path.c_str(), &st) != 0) {
    if (errno == ENOENT) {
      return JsonResponse(kHttpStatusNotFound,
                          {{"ok", false},
                           {"code", "not_found"},
                           {"error", std::string(role) + " not found: " +
                                         std::string(display_rel)}});
    }
    return JsonResponse(
        kHttpStatusInternalError,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", "cannot inspect " + std::string(display_rel) + ": " +
                       std::strerror(errno)}});
  }
  if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", std::string(role) + " is not a regular file"}});
  }
  return std::nullopt;
}

std::optional<Response> CheckDiskSha256Conflict(
    const fs::path& abs_target, std::string_view display_path,
    std::string_view expected_sha256, std::size_t max_bytes) {
  struct stat st {};
  if (::lstat(abs_target.c_str(), &st) != 0) {
    const int err = errno;
    if (err == ENOENT) {
      if (expected_sha256.empty()) return std::nullopt;
      return JsonResponse(
          kHttpStatusConflict,
          {{"ok", false},
           {"code", "disk_conflict"},
           {"error", std::string(display_path) +
                         " was removed on disk since it was loaded"},
           {"path", std::string(display_path)},
           {"expected_sha256", std::string(expected_sha256)},
           {"actual_sha256", ""}});
    }
    const bool perm = IsPermissionErrno(err);
    return JsonResponse(
        perm ? kHttpStatusForbidden : kHttpStatusInternalError,
        {{"ok", false},
         {"code", perm ? "permission_denied" : "invalid_path"},
         {"error", "cannot inspect " + std::string(display_path) + ": " +
                       std::strerror(err)}});
  }
  if (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) {
    return JsonResponse(
        kHttpStatusBadRequest,
        {{"ok", false},
         {"code", "invalid_path"},
         {"error", std::string(display_path) + " is not a regular file"}});
  }
  std::string read_err;
  const auto disk_text =
      ReadRegularFileBounded(abs_target, max_bytes, read_err);
  if (!disk_text) {
    return JsonResponse(kHttpStatusInternalError,
                        {{"ok", false},
                         {"code", "invalid_path"},
                         {"error", "cannot read " + std::string(display_path) +
                                       " to verify disk hash: " + read_err}});
  }
  const std::string actual_sha = Sha256Hex(*disk_text);
  if (actual_sha != expected_sha256) {
    const std::string msg =
        expected_sha256.empty()
            ? (std::string(display_path) +
               " was created on disk since workspace was loaded")
            : (std::string(display_path) +
               " changed on disk since it was loaded");
    return JsonResponse(kHttpStatusConflict,
                        {{"ok", false},
                         {"code", "disk_conflict"},
                         {"error", msg},
                         {"path", std::string(display_path)},
                         {"expected_sha256", std::string(expected_sha256)},
                         {"actual_sha256", actual_sha}});
  }
  return std::nullopt;
}

}  // namespace internal

// --- Public HTTP Host / Origin / Static helpers -----------------------------

bool AllowedHost(std::string_view host, std::uint16_t port) {
  return studio::http::AllowedHost(host, port);
}

std::string AllowedOrigin(std::string_view origin) {
  return studio::http::AllowedOrigin(origin);
}

bool IsJsonContentType(std::string_view content_type) {
  const std::size_t semi = content_type.find(';');
  const std::string media = internal::TrimCopy(
      semi == std::string_view::npos ? content_type
                                     : content_type.substr(0, semi));
  static constexpr std::string_view kExpected = "application/json";
  if (media.size() != kExpected.size()) return false;
  for (std::size_t i = 0; i < kExpected.size(); ++i) {
    if (std::tolower(static_cast<unsigned char>(media[i])) != kExpected[i]) {
      return false;
    }
  }
  return true;
}

std::string ExtractManifestTargetQuery(std::string_view query) {
  const auto target = internal::QueryParam(query, "target");
  return target ? *target : std::string{};
}

Response StaticFile(const fs::path& root, std::string_view url) {
  const std::string_view mapped =
      (url == "/auto" || url == "/auto/") ? "/" : url;
  return studio::http::StaticFile(root, mapped, "/auto.html");
}

// --- FIPS 180-4 SHA-256 -----------------------------------------------------

std::string Sha256Hex(std::string_view data) {
  talos::launcher::Sha256 hash;
  hash.Update(data);
  return hash.HexDigest();
}

// --- Bounded POSIX HTTP/1.0 GET /manifest.json ------------------------------

bool ParseManifestTarget(std::string_view target, std::string& host_out,
                         std::uint16_t& port_out) {
  if (target.empty() || target.size() > kMaxTargetBytes) return false;
  for (const unsigned char ch : target) {
    if (ch <= kMinPrintableAscii || ch >= kDelAscii || ch == '/' || ch == '?' ||
        ch == '#' || ch == '@' || ch == '\\') {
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
    if (target.find(':') != colon) return false;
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
      port < kMinTcpPort || port > kMaxTcpPort) {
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

  internal::ScopedFd sock;
  std::string last_connect_err = "connection failed";
  for (addrinfo* ai = res; ai != nullptr; ai = ai->ai_next) {
    internal::ScopedFd candidate(
        ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol));
    if (!candidate.valid()) continue;
    const int flags = ::fcntl(candidate.get(), F_GETFL, 0);
    if (flags < 0 ||
        ::fcntl(candidate.get(), F_SETFL, flags | O_NONBLOCK) < 0) {
      continue;
    }
    const int rc = ::connect(candidate.get(), ai->ai_addr, ai->ai_addrlen);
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
        pollfd pfd{candidate.get(), POLLOUT, 0};
        prc = ::poll(&pfd, 1, rem);
      } while (prc < 0 && errno == EINTR);
      if (prc > 0) {
        int so_err = 0;
        socklen_t len = sizeof(so_err);
        if (::getsockopt(candidate.get(), SOL_SOCKET, SO_ERROR, &so_err,
                         &len) == 0 &&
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

  if (!sock.valid()) {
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
      pollfd pfd{sock.get(), POLLOUT, 0};
      prc = ::poll(&pfd, 1, rem);
    } while (prc < 0 && errno == EINTR);
    if (prc <= 0) {
      out.error = prc == 0
                      ? ("timed out sending request to " + std::string(target))
                      : (std::string("poll error: ") + std::strerror(errno));
      return out;
    }
    const ssize_t n =
        ::send(sock.get(), request.data() + sent, request.size() - sent, 0);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
      out.error = std::string("send error: ") + std::strerror(errno);
      return out;
    }
    sent += static_cast<std::size_t>(n);
  }

  const std::size_t raw_cap = max_bytes + kHttpHeaderBufBytes;
  std::string raw;
  char chunk[kReadChunkBytes];
  while (true) {
    const int rem = RemainingMs(deadline);
    if (rem <= 0) {
      out.error = "timed out reading manifest from " + std::string(target);
      return out;
    }
    pollfd pfd{sock.get(), POLLIN, 0};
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
    const ssize_t n = ::recv(sock.get(), chunk, sizeof(chunk), 0);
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
  if (sp == std::string_view::npos ||
      sp + 1 + kHttpStatusCodeDigits > status_line.size()) {
    out.error = "malformed HTTP status code";
    return out;
  }
  int status_code = 0;
  const std::string_view code_sv =
      status_line.substr(sp + 1, kHttpStatusCodeDigits);
  const auto [cend, cerr] = std::from_chars(
      code_sv.data(), code_sv.data() + code_sv.size(), status_code);
  if (cerr != std::errc{} || cend != code_sv.data() + code_sv.size()) {
    out.error = "non-numeric HTTP status code";
    return out;
  }
  out.http_status = status_code;
  if (status_code >= kHttpStatusRedirectMin &&
      status_code < kHttpStatusRedirectMax) {
    out.error = "redirect refused (HTTP " + std::to_string(status_code) + ")";
    return out;
  }
  if (status_code != kHttpStatusOk) {
    out.error = "robot manifest returned HTTP " + std::to_string(status_code);
    return out;
  }

  const std::size_t body_len =
      raw.size() - (header_end + kHttpHeaderTerminatorBytes);
  if (body_len > max_bytes) {
    out.error = "manifest body exceeds 1 MiB cap";
    return out;
  }
  out.body = raw.substr(header_end + kHttpHeaderTerminatorBytes);
  out.ok = true;
  return out;
}

}  // namespace studio::auto_builder
