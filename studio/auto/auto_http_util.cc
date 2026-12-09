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
#include "studio/bridge/static_files.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;

constexpr std::string_view kLoopbackNames[] = {"127.0.0.1", "localhost",
                                               "[::1]"};
constexpr int kMinTcpPort = 1;
constexpr int kMaxTcpPort = 65535;
constexpr std::uint16_t kHttpDefaultPort = 80;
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
constexpr int kHttpStatusPayloadTooLarge = 413;
constexpr int kHttpStatusInternalError = 500;
constexpr mode_t kRegularFileMode = 0644;
constexpr std::size_t kHttpStatusCodeDigits = 3;
constexpr std::size_t kHttpHeaderTerminatorBytes = 4;

// SHA-256 block and digest constants (FIPS 180-4).
constexpr std::size_t kSha256BlockBytes = 64;
constexpr std::size_t kSha256PadReserveBytes = 9;
constexpr std::size_t kSha256DigestWords = 8;
constexpr std::size_t kSha256DigestHexBytes = 64;
constexpr std::size_t kSha256ScheduleWords = 64;
constexpr std::size_t kSha256InputWords = 16;
constexpr std::size_t kWordBytes = 4;
constexpr std::uint32_t kBitsPerWord = 32U;
constexpr std::uint64_t kBitsPerByte = 8U;
constexpr std::uint8_t kSha256PadMarker = 0x80U;
constexpr std::uint8_t kByteMask = 0xffU;
constexpr std::uint32_t kNibbleMask = 0xfU;
constexpr int kTopNibbleShift = 28;
constexpr int kNibbleBits = 4;
constexpr int kHexDigitBase = 10;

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
  return {status, "text/plain; charset=utf-8", std::move(message) + "\n"};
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
  const ScopedFd fd(::open(path.c_str(), O_RDONLY | O_NOFOLLOW));
  if (fd.fd < 0) {
    out_error = std::strerror(errno);
    return std::nullopt;
  }
  struct stat st {};
  if (::fstat(fd.fd, &st) != 0) {
    out_error = std::strerror(errno);
    return std::nullopt;
  }
  if (!S_ISREG(st.st_mode)) {
    out_error = "not a regular file";
    return std::nullopt;
  }
  if (st.st_size < 0 || static_cast<std::size_t>(st.st_size) > max_bytes) {
    out_error = "file exceeds maximum allowed size";
    return std::nullopt;
  }
  std::string out;
  out.reserve(static_cast<std::size_t>(st.st_size));
  char buf[kReadChunkBytes];
  while (true) {
    const ssize_t n = ::read(fd.fd, buf, sizeof(buf));
    if (n < 0) {
      if (errno == EINTR) continue;
      out_error = std::strerror(errno);
      return std::nullopt;
    }
    if (n == 0) break;
    if (out.size() + static_cast<std::size_t>(n) > max_bytes) {
      out_error = "file exceeds maximum allowed size";
      return std::nullopt;
    }
    out.append(buf, static_cast<std::size_t>(n));
  }
  return out;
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
  out.reserve(text.size() + kWordBytes);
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

std::string UrlDecode(std::string_view raw) {
  std::string out;
  out.reserve(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const char c = raw[i];
    if (c == '+') {
      out.push_back(' ');
    } else if (c == '%' && i + 2 < raw.size()) {
      auto hex = [](char ch) -> int {
        if (ch >= '0' && ch <= '9') return ch - '0';
        if (ch >= 'a' && ch <= 'f') return ch - 'a' + kHexDigitBase;
        if (ch >= 'A' && ch <= 'F') return ch - 'A' + kHexDigitBase;
        return -1;
      };
      const int hi = hex(raw[i + 1]);
      const int lo = hex(raw[i + 2]);
      if (hi >= 0 && lo >= 0) {
        out.push_back(static_cast<char>((hi << kNibbleBits) | lo));
        i += 2;
      } else {
        out.push_back(c);
      }
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key) {
  std::size_t pos = 0;
  while (pos <= query.size()) {
    const std::size_t amp = query.find('&', pos);
    const std::string_view pair = amp == std::string_view::npos
                                      ? query.substr(pos)
                                      : query.substr(pos, amp - pos);
    const std::size_t eq = pair.find('=');
    const std::string_view k =
        eq == std::string_view::npos ? pair : pair.substr(0, eq);
    if (k == key) {
      if (eq == std::string_view::npos) return std::string{};
      return UrlDecode(pair.substr(eq + 1));
    }
    if (amp == std::string_view::npos) break;
    pos = amp + 1;
  }
  return std::nullopt;
}

bool PathStaysInsideDir(const fs::path& canonical_root,
                        const fs::path& candidate_abs) {
  std::error_code ec;
  const fs::path rel = candidate_abs.lexically_relative(canonical_root);
  if (rel.empty() || rel.is_absolute()) return false;
  fs::path current = canonical_root;
  for (const fs::path& part : rel) {
    const std::string s = part.string();
    if (s.empty() || s == "." || s == "..") return false;
    current /= part;
    struct stat st {};
    if (::lstat(current.c_str(), &st) == 0) {
      if (S_ISLNK(st.st_mode)) return false;
    } else if (errno != ENOENT) {
      return false;
    }
  }
  const fs::path parent_canon =
      fs::weakly_canonical(candidate_abs.parent_path(), ec);
  if (ec) return false;
  const fs::path root_with_sep = canonical_root / "";
  const fs::path parent_with_sep = parent_canon / "";
  return parent_with_sep.generic_string().starts_with(
      root_with_sep.generic_string());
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
  ScopedFd fd(::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW,
                     kRegularFileMode));
  if (fd.fd < 0) {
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
        ::write(fd.fd, content.data() + written, content.size() - written);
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
  (void)::fsync(fd.fd);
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

}  // namespace internal

// --- Public HTTP Host / Origin / Static helpers -----------------------------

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
      (url == "/" || url == "/auto" || url == "/auto/") ? "/auto.html" : url;
  const studio::StaticFileResult result = studio::ReadStaticFile(
      root, mapped, {.containment = studio::Containment::kLexical});
  switch (result.status) {
    case kHttpStatusOk:
      return {kHttpStatusOk, std::string{result.content_type}, result.body};
    case kHttpStatusBadRequest:
      return internal::PlainResponse(kHttpStatusBadRequest, "bad path");
    case kHttpStatusPayloadTooLarge:
      return internal::PlainResponse(kHttpStatusPayloadTooLarge, "too large");
    default:
      return internal::PlainResponse(kHttpStatusNotFound, "not found");
  }
}

// --- FIPS 180-4 SHA-256 -----------------------------------------------------

std::string Sha256Hex(std::string_view data) {
  static constexpr std::array<std::uint32_t, kSha256ScheduleWords> kK = {
      0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU,
      0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U,
      0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U,
      0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
      0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U,
      0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
      0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
      0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
      0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U,
      0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U, 0x1e376c08U,
      0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU,
      0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
      0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
  };
  auto rotr = [](std::uint32_t x, unsigned n) noexcept -> std::uint32_t {
    return (x >> n) | (x << (kBitsPerWord - n));
  };

  std::array<std::uint32_t, kSha256DigestWords> h = {
      0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
      0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
  };

  const std::uint64_t bit_len =
      static_cast<std::uint64_t>(data.size()) * kBitsPerByte;
  const std::size_t pad_len =
      (data.size() + kSha256PadReserveBytes + (kSha256BlockBytes - 1U)) &
      ~(kSha256BlockBytes - 1U);
  std::vector<std::uint8_t> buf(pad_len, 0U);
  if (!data.empty()) {
    std::memcpy(buf.data(), data.data(), data.size());
  }
  buf[data.size()] = kSha256PadMarker;
  for (std::size_t i = 0; i < kSha256DigestWords; ++i) {
    buf[pad_len - 1U - i] =
        static_cast<std::uint8_t>((bit_len >> (i * kBitsPerByte)) & kByteMask);
  }

  std::array<std::uint32_t, kSha256ScheduleWords> w{};
  for (std::size_t off = 0; off < pad_len; off += kSha256BlockBytes) {
    for (std::size_t i = 0; i < kSha256InputWords; ++i) {
      const std::size_t p = off + i * kWordBytes;
      w[i] = (static_cast<std::uint32_t>(buf[p]) << 24U) |
             (static_cast<std::uint32_t>(buf[p + 1U]) << 16U) |
             (static_cast<std::uint32_t>(buf[p + 2U]) << 8U) |
             static_cast<std::uint32_t>(buf[p + 3U]);
    }
    for (std::size_t i = kSha256InputWords; i < kSha256ScheduleWords; ++i) {
      const std::uint32_t s0 =
          rotr(w[i - 15U], 7U) ^ rotr(w[i - 15U], 18U) ^ (w[i - 15U] >> 3U);
      const std::uint32_t s1 =
          rotr(w[i - 2U], 17U) ^ rotr(w[i - 2U], 19U) ^ (w[i - 2U] >> 10U);
      w[i] = w[i - kSha256InputWords] + s0 + w[i - 7U] + s1;
    }
    std::uint32_t a = h[0];
    std::uint32_t b = h[1];
    std::uint32_t c = h[2];
    std::uint32_t d = h[3];
    std::uint32_t e = h[4];
    std::uint32_t f = h[5];
    std::uint32_t g = h[6];
    std::uint32_t hh = h[7];
    for (std::size_t i = 0; i < kSha256ScheduleWords; ++i) {
      const std::uint32_t s1 = rotr(e, 6U) ^ rotr(e, 11U) ^ rotr(e, 25U);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t t1 = hh + s1 + ch + kK[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2U) ^ rotr(a, 13U) ^ rotr(a, 22U);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  static constexpr char kHex[] = "0123456789abcdef";
  std::string hex;
  hex.reserve(kSha256DigestHexBytes);
  for (const std::uint32_t word : h) {
    for (int shift = kTopNibbleShift; shift >= 0; shift -= kNibbleBits) {
      hex.push_back(kHex[(word >> static_cast<unsigned>(shift)) & kNibbleMask]);
    }
  }
  return hex;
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
    if (candidate.fd < 0) continue;
    const int flags = ::fcntl(candidate.fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(candidate.fd, F_SETFL, flags | O_NONBLOCK) < 0) {
      continue;
    }
    const int rc = ::connect(candidate.fd, ai->ai_addr, ai->ai_addrlen);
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
        pollfd pfd{candidate.fd, POLLOUT, 0};
        prc = ::poll(&pfd, 1, rem);
      } while (prc < 0 && errno == EINTR);
      if (prc > 0) {
        int so_err = 0;
        socklen_t len = sizeof(so_err);
        if (::getsockopt(candidate.fd, SOL_SOCKET, SO_ERROR, &so_err, &len) ==
                0 &&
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

  if (sock.fd < 0) {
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
      pollfd pfd{sock.fd, POLLOUT, 0};
      prc = ::poll(&pfd, 1, rem);
    } while (prc < 0 && errno == EINTR);
    if (prc <= 0) {
      out.error = prc == 0
                      ? ("timed out sending request to " + std::string(target))
                      : (std::string("poll error: ") + std::strerror(errno));
      return out;
    }
    const ssize_t n =
        ::send(sock.fd, request.data() + sent, request.size() - sent, 0);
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
    pollfd pfd{sock.fd, POLLIN, 0};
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
    const ssize_t n = ::recv(sock.fd, chunk, sizeof(chunk), 0);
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
