#include "studio/bridge/sim_ds.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// clang-format off
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
// clang-format on
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <utility>

#include "studio/http/bounded_file.h"
#include "studio/http/scoped_fd.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/virtual_ds_wire.h"

namespace studio {
namespace {

namespace ds = talos::driver_station;
using json = nlohmann::json;

constexpr std::string_view kGlbMagic = "glTF";
constexpr int kHttpOk = 200;
constexpr int kHttpBadRequest = 400;
constexpr int kHttpMethodNotAllowed = 405;
constexpr int kHttpConflict = 409;
constexpr int kHttpInternalError = 500;
constexpr int kHttpServiceUnavailable = 503;

constexpr int kMinStation = 1;
constexpr int kMaxStation = 3;
constexpr std::uint32_t kMaxPortNumber = 65535u;
constexpr double kMaxAxisMagnitude = 1.001;
constexpr double kMaxResetPoseCoordM = 100.0;
constexpr int kMinPovDeg = 0;
constexpr int kMaxPovDeg = 359;
constexpr std::int64_t kNsPerUs = 1'000;
constexpr double kNsPerMs = 1'000'000.0;
constexpr std::int64_t kNsPerS = 1'000'000'000LL;
// Matches talos::simulation::kVirtualDsTimeoutUs (500 ms dead-man window).
constexpr std::int64_t kVirtualDsTimeoutNs = 500'000'000LL;
// Coarse filesystem mtime granularity on Linux (CONFIG_HZ=250 -> 4 ms) means
// back-to-back in-place overwrites within one coarse tick can share identical
// (dev, ino, size, mtime, ctime). Only serve the cached port once mtime is
// older than this settle window so steady-state 60 Hz POSTs skip disk opens
// while immediate same-tick overwrites always re-read cleanly.
constexpr std::int64_t kPortFileMtimeSettleWindowNs = 50'000'000LL;
constexpr std::string_view kVirtualJoystickName = "Studio Virtual DS";

bool MtimeSettled(std::int64_t mtime_sec, std::int64_t mtime_nsec) noexcept {
#ifdef _WIN32
  FILETIME now_ft{};
  ::GetSystemTimeAsFileTime(&now_ft);
  const std::uint64_t now_100ns =
      (static_cast<std::uint64_t>(now_ft.dwHighDateTime) << 32) |
      static_cast<std::uint64_t>(now_ft.dwLowDateTime);
  const std::uint64_t file_100ns =
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(mtime_sec))
       << 32) |
      static_cast<std::uint64_t>(static_cast<std::uint32_t>(mtime_nsec));
  if (now_100ns < file_100ns) return false;
  constexpr std::uint64_t kSettle100Ns =
      static_cast<std::uint64_t>(kPortFileMtimeSettleWindowNs / 100);
  return (now_100ns - file_100ns) >= kSettle100Ns;
#else
  struct timespec now {};
  if (::clock_gettime(CLOCK_REALTIME, &now) != 0) return false;
  const std::int64_t dsec = static_cast<std::int64_t>(now.tv_sec) - mtime_sec;
  if (dsec > 1) return true;
  if (dsec < 0) return false;
  const std::int64_t delta_ns =
      dsec * kNsPerS + (static_cast<std::int64_t>(now.tv_nsec) - mtime_nsec);
  return delta_ns >= kPortFileMtimeSettleWindowNs;
#endif
}

ApiResponse JsonError(int status, std::string_view message) {
  json doc = json::object();
  doc["ok"] = false;
  doc["error"] = std::string{message};
  return {status, doc.dump()};
}

std::string_view TrimAsciiWhitespace(std::string_view text) noexcept {
  while (!text.empty() && (text.front() == ' ' || text.front() == '\t' ||
                           text.front() == '\r' || text.front() == '\n')) {
    text.remove_prefix(1);
  }
  while (!text.empty() && (text.back() == ' ' || text.back() == '\t' ||
                           text.back() == '\r' || text.back() == '\n')) {
    text.remove_suffix(1);
  }
  return text;
}

bool ReadOptionalBool(const json& obj, const char* field, bool& out) {
  if (!obj.contains(field)) return true;
  if (!obj[field].is_boolean()) return false;
  out = obj[field].get<bool>();
  return true;
}

bool ReadRequiredFiniteDouble(const json& obj, const char* field, double& out) {
  if (!obj.contains(field)) return false;
  const auto& val = obj[field];
  if (val.is_boolean() || !val.is_number()) return false;
  const double v = val.get<double>();
  if (!std::isfinite(v)) return false;
  out = v;
  return true;
}

bool ReadStrictInt64(const json& value, std::int64_t& out) {
  if (value.is_boolean()) return false;
  if (value.is_number_unsigned()) {
    const auto u = value.get<std::uint64_t>();
    if (u >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      return false;
    }
    out = static_cast<std::int64_t>(u);
    return true;
  }
  if (value.is_number_integer()) {
    out = value.get<std::int64_t>();
    return true;
  }
  return false;
}

bool ReadStrictUint32(const json& value, std::uint32_t& out) {
  if (value.is_boolean()) return false;
  if (value.is_number_unsigned()) {
    const auto u = value.get<std::uint64_t>();
    if (u > std::numeric_limits<std::uint32_t>::max()) return false;
    out = static_cast<std::uint32_t>(u);
    return true;
  }
  if (value.is_number_integer()) {
    const auto s = value.get<std::int64_t>();
    if (s < 0 || s > std::numeric_limits<std::uint32_t>::max()) return false;
    out = static_cast<std::uint32_t>(s);
    return true;
  }
  return false;
}

bool ParseJoysticksArray(const json& joysticks_val, ds::DriverStationData& out,
                         std::string& error) {
  if (!joysticks_val.is_array()) {
    error = "joysticks must be an array";
    return false;
  }
  if (joysticks_val.size() > ds::kMaxJoysticks) {
    error = "joysticks exceeds maximum of 6 ports";
    return false;
  }

  std::array<bool, ds::kMaxJoysticks> seen_port{};
  for (const auto& entry : joysticks_val) {
    if (!entry.is_object()) {
      error = "each joystick entry must be an object";
      return false;
    }
    if (!entry.contains("port")) {
      error = "joystick entry missing port";
      return false;
    }
    std::int64_t port = -1;
    if (!ReadStrictInt64(entry["port"], port) || port < 0 ||
        static_cast<std::size_t>(port) >= ds::kMaxJoysticks) {
      error = "joystick port must be an integer in 0..5";
      return false;
    }
    const auto port_idx = static_cast<std::size_t>(port);
    if (seen_port[port_idx]) {
      error = "duplicate joystick port";
      return false;
    }
    seen_port[port_idx] = true;

    bool connected = false;
    if (!ReadOptionalBool(entry, "connected", connected)) {
      error = "joystick connected must be a boolean";
      return false;
    }

    ds::JoystickData stick{};
    stick.connected = connected;
    if (connected) {
      stick.button_count = static_cast<std::uint8_t>(ds::kMaxButtons);
      const std::size_t name_len = std::min<std::size_t>(
          kVirtualJoystickName.size(), ds::kMaxNameLength - 1);
      std::memcpy(stick.name, kVirtualJoystickName.data(), name_len);
      stick.name[name_len] = '\0';
    }

    if (entry.contains("axes")) {
      if (!entry["axes"].is_array()) {
        error = "joystick axes must be an array";
        return false;
      }
      if (entry["axes"].size() > ds::kMaxAxes) {
        error = "joystick axes exceeds maximum of 12";
        return false;
      }
      std::size_t axis_i = 0;
      for (const auto& axis_val : entry["axes"]) {
        if (axis_val.is_boolean() || !axis_val.is_number()) {
          error = "joystick axis must be a finite number";
          return false;
        }
        const double v = axis_val.get<double>();
        if (!std::isfinite(v) || std::fabs(v) > kMaxAxisMagnitude) {
          error = "joystick axis out of range [-1.001, 1.001]";
          return false;
        }
        stick.axes[axis_i++] = static_cast<float>(std::clamp(v, -1.0, 1.0));
      }
      stick.axis_count = static_cast<std::uint8_t>(axis_i);
    }

    if (entry.contains("buttons")) {
      std::uint32_t buttons = 0;
      if (!ReadStrictUint32(entry["buttons"], buttons)) {
        error = "joystick buttons must be a uint32";
        return false;
      }
      stick.buttons = buttons;
    }

    if (entry.contains("povs")) {
      if (!entry["povs"].is_array()) {
        error = "joystick povs must be an array";
        return false;
      }
      if (entry["povs"].size() > ds::kMaxPovs) {
        error = "joystick povs exceeds maximum of 4";
        return false;
      }
      std::size_t pov_i = 0;
      for (const auto& pov_val : entry["povs"]) {
        std::int64_t pov = 0;
        if (!ReadStrictInt64(pov_val, pov) ||
            (pov != -1 && (pov < kMinPovDeg || pov > kMaxPovDeg))) {
          error = "joystick pov must be -1 or integer degrees 0..359";
          return false;
        }
        stick.povs[pov_i++] = static_cast<std::int16_t>(pov);
      }
      stick.pov_count = static_cast<std::uint8_t>(pov_i);
    }

    out.joysticks[port_idx] = stick;
  }
  return true;
}

}  // namespace

bool ParseNonZeroPort(std::string_view text, std::uint16_t& port_out) noexcept {
  if (text.empty()) return false;
  std::uint32_t parsed = 0;
  const auto [end, ec] =
      std::from_chars(text.data(), text.data() + text.size(), parsed);
  if (ec != std::errc{} || end != text.data() + text.size() || parsed == 0 ||
      parsed > kMaxPortNumber) {
    return false;
  }
  port_out = static_cast<std::uint16_t>(parsed);
  return true;
}

FieldGlbResult ReadFieldGlb(const std::filesystem::path& path,
                            std::uintmax_t max_bytes) {
  if (path.empty() ||
      path.native().find(static_cast<std::filesystem::path::value_type>(
          '\0')) != std::filesystem::path::string_type::npos) {
    return {.status = studio::http::BoundedFileStatus::kNotFound};
  }
  // Follow symlinks so Bazel runfiles (`bazel-bin/.../*.glb`) work cleanly
  // while still enforcing S_ISREG, O_CLOEXEC, O_NONBLOCK, and max_bytes.
  studio::http::BoundedFileResult read = studio::http::ReadBoundedFile(
      path, max_bytes, {.follow_symlinks = true, .allow_empty = false});
  if (read.status == studio::http::BoundedFileStatus::kTooLarge) {
    return {.status = studio::http::BoundedFileStatus::kTooLarge};
  }
  if (read.status != studio::http::BoundedFileStatus::kOk) {
    return {.status = studio::http::BoundedFileStatus::kNotFound};
  }
  if (read.body.size() < kMinFieldGlbBytes ||
      std::string_view{read.body}.substr(0, kGlbMagic.size()) != kGlbMagic) {
    return {.status = studio::http::BoundedFileStatus::kNotFound};
  }
  return {.status = studio::http::BoundedFileStatus::kOk,
          .body = std::move(read.body)};
}

bool FieldGlbAvailable(const std::filesystem::path& path,
                       std::uintmax_t max_bytes) {
  if (path.empty() ||
      path.native().find(static_cast<std::filesystem::path::value_type>(
          '\0')) != std::filesystem::path::string_type::npos) {
    return false;
  }
#ifdef _WIN32
  HANDLE handle =
      ::CreateFileW(path.c_str(), GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                    nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (handle == INVALID_HANDLE_VALUE) return false;
  if (::GetFileType(handle) != FILE_TYPE_DISK) {
    ::CloseHandle(handle);
    return false;
  }
  BY_HANDLE_FILE_INFORMATION info{};
  if (!::GetFileInformationByHandle(handle, &info) ||
      (info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0) {
    ::CloseHandle(handle);
    return false;
  }
  const auto size = (static_cast<std::uintmax_t>(info.nFileSizeHigh) << 32) |
                    static_cast<std::uintmax_t>(info.nFileSizeLow);
  if (size < kMinFieldGlbBytes || size > max_bytes) {
    ::CloseHandle(handle);
    return false;
  }
  std::array<char, 4> magic{};
  std::size_t got_total = 0;
  while (got_total < magic.size()) {
    DWORD got = 0;
    if (!::ReadFile(handle, magic.data() + got_total,
                    static_cast<DWORD>(magic.size() - got_total), &got,
                    nullptr) ||
        got == 0) {
      ::CloseHandle(handle);
      return false;
    }
    got_total += static_cast<std::size_t>(got);
  }
  ::CloseHandle(handle);
  return std::string_view{magic.data(), magic.size()} == kGlbMagic;
#else
  int raw_fd = -1;
  do {
    raw_fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  } while (raw_fd < 0 && errno == EINTR);
  const studio::http::ScopedFd opened{raw_fd};
  if (!opened.valid()) return false;

  struct stat sb {};
  if (::fstat(opened.get(), &sb) != 0 || !S_ISREG(sb.st_mode)) return false;
  if (sb.st_size < static_cast<off_t>(kMinFieldGlbBytes)) return false;
  if (static_cast<std::uintmax_t>(sb.st_size) > max_bytes) return false;

  std::array<char, 4> magic{};
  std::size_t got_total = 0;
  while (got_total < magic.size()) {
    const ssize_t got = ::read(opened.get(), magic.data() + got_total,
                               magic.size() - got_total);
    if (got < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (got == 0) return false;
    got_total += static_cast<std::size_t>(got);
  }
  return std::string_view{magic.data(), magic.size()} == kGlbMagic;
#endif
}

std::string EnrichCapabilitiesJson(std::string_view base_capabilities_json,
                                   bool simulation, bool sim_ds_enabled,
                                   bool field_glb_available,
                                   bool robot_glb_available,
                                   std::optional<ViewerCount> viewers) {
  json doc = json::parse(base_capabilities_json, nullptr, false);
  if (doc.is_discarded() || !doc.is_object()) {
    doc = json::object();
  }
  doc["simulation"] = json(simulation);
  doc["sim_ds_enabled"] = json(sim_ds_enabled);
  doc["field_glb"] = field_glb_available ? json("/field.glb") : json(nullptr);
  doc["robot_glb"] = robot_glb_available ? json("/robot.glb") : json(nullptr);
  if (viewers) {
    doc["viewers"] =
        json{{"connected", viewers->connected}, {"limit", viewers->limit}};
  }
  return doc.dump();
}

#ifdef _WIN32
void SimDsClient::CloseSocket() noexcept {
  if (sock_ != kInvalidWinSocket) {
    ::closesocket(static_cast<SOCKET>(sock_));
    sock_ = kInvalidWinSocket;
  }
}
#endif

SimDsClient::~SimDsClient() {
#ifdef _WIN32
  CloseSocket();
#endif
}

void SimDsClient::Configure(const SimDsOptions& options) {
#ifdef _WIN32
  CloseSocket();
#else
  sock_.reset();
#endif
  simulation_ = options.simulation;
  fixed_port_ = options.simulation ? options.port : 0;
  port_file_ = options.simulation ? options.port_file : std::string{};
  field_length_m_ =
      (options.simulation && std::isfinite(options.field_length_m) &&
       options.field_length_m > 0.0)
          ? options.field_length_m
          : 0.0;
  field_width_m_ =
      (options.simulation && std::isfinite(options.field_width_m) &&
       options.field_width_m > 0.0)
          ? options.field_width_m
          : 0.0;
  port_cache_ = {};
  port_file_reads_ = 0;
  configured_ = simulation_ && (fixed_port_ > 0 || !port_file_.empty());
  mode_tracker_ = ds::ModeTracker{};
  sequence_ = 0;
  last_sequence_ = 0;
  reset_nonce_ = 0;
  has_sent_ = false;
  last_sent_ns_ = 0;
  last_ds_enabled_ = false;
  estop_latched_ = false;
}

std::uint16_t SimDsClient::ResolvePort() const {
  if (!configured_) return 0;
  if (fixed_port_ > 0) return fixed_port_;
  if (port_file_.empty()) return 0;

  PortFileCache stat_key{};
#ifdef _WIN32
  const std::filesystem::path port_path{port_file_};
  HANDLE handle = ::CreateFileW(
      port_path.c_str(), FILE_READ_ATTRIBUTES,
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
      OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT,
      nullptr);
  BY_HANDLE_FILE_INFORMATION info{};
  const bool regular =
      handle != INVALID_HANDLE_VALUE &&
      ::GetFileType(handle) == FILE_TYPE_DISK &&
      ::GetFileInformationByHandle(handle, &info) &&
      (info.dwFileAttributes &
       (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT)) == 0;
  if (handle != INVALID_HANDLE_VALUE) ::CloseHandle(handle);
  if (!regular) {
    port_cache_ = {};
    return 0;
  }
  stat_key.dev = info.dwVolumeSerialNumber;
  stat_key.ino = (static_cast<std::uint64_t>(info.nFileIndexHigh) << 32) |
                 static_cast<std::uint64_t>(info.nFileIndexLow);
  stat_key.size = static_cast<std::int64_t>(
      (static_cast<std::uint64_t>(info.nFileSizeHigh) << 32) |
      static_cast<std::uint64_t>(info.nFileSizeLow));
  stat_key.mtime_sec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwHighDateTime);
  stat_key.mtime_nsec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwLowDateTime);
  stat_key.ctime_sec =
      static_cast<std::int64_t>(info.ftCreationTime.dwHighDateTime);
  stat_key.ctime_nsec =
      static_cast<std::int64_t>(info.ftCreationTime.dwLowDateTime);
#else
  // lstat() (no symlink follow) matches ReadBoundedFile's O_NOFOLLOW rule:
  // missing files, symlinks, and non-regular files invalidate the cache and
  // fail closed without opening the path.
  struct stat st {};
  if (::lstat(port_file_.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
    port_cache_ = {};
    return 0;
  }

  stat_key.dev = static_cast<std::uint64_t>(st.st_dev);
  stat_key.ino = static_cast<std::uint64_t>(st.st_ino);
  stat_key.size = static_cast<std::int64_t>(st.st_size);
#if defined(__APPLE__)
  stat_key.mtime_sec = static_cast<std::int64_t>(st.st_mtimespec.tv_sec);
  stat_key.mtime_nsec = static_cast<std::int64_t>(st.st_mtimespec.tv_nsec);
  stat_key.ctime_sec = static_cast<std::int64_t>(st.st_ctimespec.tv_sec);
  stat_key.ctime_nsec = static_cast<std::int64_t>(st.st_ctimespec.tv_nsec);
#else
  stat_key.mtime_sec = static_cast<std::int64_t>(st.st_mtim.tv_sec);
  stat_key.mtime_nsec = static_cast<std::int64_t>(st.st_mtim.tv_nsec);
  stat_key.ctime_sec = static_cast<std::int64_t>(st.st_ctim.tv_sec);
  stat_key.ctime_nsec = static_cast<std::int64_t>(st.st_ctim.tv_nsec);
#endif
#endif
  const bool metadata_matches = port_cache_.valid && port_cache_.port > 0 &&
                                port_cache_.dev == stat_key.dev &&
                                port_cache_.ino == stat_key.ino &&
                                port_cache_.size == stat_key.size &&
                                port_cache_.mtime_sec == stat_key.mtime_sec &&
                                port_cache_.mtime_nsec == stat_key.mtime_nsec &&
                                port_cache_.ctime_sec == stat_key.ctime_sec &&
                                port_cache_.ctime_nsec == stat_key.ctime_nsec;
  if (metadata_matches &&
      MtimeSettled(stat_key.mtime_sec, stat_key.mtime_nsec)) {
    return port_cache_.port;
  }

  ++port_file_reads_;
  const studio::http::BoundedFileResult read = studio::http::ReadBoundedFile(
      port_file_, kMaxSimDsPortFileBytes,
      {.follow_symlinks = false, .allow_empty = false});
  if (read.status != studio::http::BoundedFileStatus::kOk) {
    port_cache_ = {};
    return 0;
  }
  std::uint16_t parsed = 0;
  if (!ParseNonZeroPort(TrimAsciiWhitespace(read.body), parsed)) {
    port_cache_ = {};
    return 0;
  }
  port_cache_ = stat_key;
  port_cache_.valid = true;
  port_cache_.port = parsed;
  return parsed;
}

bool SimDsClient::EnsureSocket() {
  if (!configured_) return false;
#ifdef _WIN32
  if (sock_ != kInvalidWinSocket) return true;
  static const bool wsa_ok = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  if (!wsa_ok) return false;
  const SOCKET raw = ::WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, 0,
                                  WSA_FLAG_NO_HANDLE_INHERIT);
  if (raw == INVALID_SOCKET) return false;
  u_long nonblock = 1;
  if (::ioctlsocket(raw, FIONBIO, &nonblock) != 0) {
    ::closesocket(raw);
    return false;
  }
  sock_ = static_cast<std::uintptr_t>(raw);
  return true;
#else
  if (sock_.valid()) return true;
  const int raw = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (raw < 0) return false;
  studio::http::ScopedFd candidate{raw};
  if (::fcntl(candidate.get(), F_SETFD, FD_CLOEXEC) != 0) return false;
  const int flags = ::fcntl(candidate.get(), F_GETFL, 0);
  if (flags < 0 || ::fcntl(candidate.get(), F_SETFL, flags | O_NONBLOCK) != 0) {
    return false;
  }
  sock_ = std::move(candidate);
  return true;
#endif
}

bool SimDsClient::SendDatagram(std::uint16_t port, const std::uint8_t* data,
                               std::size_t bytes) {
  if (!configured_ || port == 0 || !EnsureSocket()) return false;
  sockaddr_in dest{};
  dest.sin_family = AF_INET;
  // Strictly hardcoded IPv4 loopback; never configurable to another host.
  dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  dest.sin_port = htons(port);
#ifdef _WIN32
  const int sent =
      ::sendto(static_cast<SOCKET>(sock_), reinterpret_cast<const char*>(data),
               static_cast<int>(bytes), 0,
               reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
  return sent == static_cast<int>(bytes);
#else
  ssize_t sent = -1;
  do {
    sent = ::sendto(sock_.get(), data, bytes, 0,
                    reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
  } while (sent < 0 && errno == EINTR);
  return sent == static_cast<ssize_t>(bytes);
#endif
}

bool SimDsClient::SendWithPortRetry(std::uint16_t initial_port,
                                    const std::uint8_t* data, std::size_t bytes,
                                    std::uint16_t& sent_port_out) {
  sent_port_out = initial_port;
  if (SendDatagram(sent_port_out, data, bytes)) return true;
  if (fixed_port_ == 0 && !port_file_.empty()) {
    // Invalidate cache and re-resolve port file once on send error in case
    // sim_gateway restarted.
    port_cache_ = {};
    const std::uint16_t retry_port = ResolvePort();
    if (retry_port != 0 && retry_port != sent_port_out) {
      sent_port_out = retry_port;
      return SendDatagram(sent_port_out, data, bytes);
    }
  }
  return false;
}

bool SimDsClient::IsVirtualDsEnabled(std::int64_t now_ns) const noexcept {
  if (!last_ds_enabled_ || !has_sent_ || now_ns < last_sent_ns_) return false;
  return (now_ns - last_sent_ns_) <= kVirtualDsTimeoutNs;
}

ApiResponse SimDsClient::HandleGetSimDs(std::int64_t now_ns) const {
  const bool port_ready = configured_ && ResolvePort() > 0;
  json doc = json::object();
  doc["simulation"] = json(simulation_);
  doc["sim_ds_enabled"] = json(configured_);
  doc["port_ready"] = json(port_ready);
  doc["reset_pose_available"] = json(simulation_ && port_ready);
  doc["last_sequence"] = json(last_sequence_);
  doc["estop_latched"] = json(estop_latched_);
  if (has_sent_ && now_ns >= last_sent_ns_) {
    const double age_ms =
        static_cast<double>(now_ns - last_sent_ns_) / kNsPerMs;
    doc["last_sent_age_ms"] = json(age_ms);
  } else {
    doc["last_sent_age_ms"] = json(nullptr);
  }
  return {kHttpOk, doc.dump()};
}

ApiResponse SimDsClient::HandlePostSimDs(std::string_view body,
                                         std::int64_t now_ns) {
  if (!configured_) {
    return JsonError(kHttpMethodNotAllowed, "sim virtual DS is not enabled");
  }

  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object()) {
    return JsonError(kHttpBadRequest, "request body must be a JSON object");
  }

  std::string mode = "disabled";
  if (req.contains("mode")) {
    if (!req["mode"].is_string()) {
      return JsonError(kHttpBadRequest, "mode must be a string");
    }
    mode = req["mode"].get<std::string>();
    if (mode != "disabled" && mode != "teleop" && mode != "autonomous" &&
        mode != "test") {
      return JsonError(
          kHttpBadRequest,
          "mode must be one of disabled, teleop, autonomous, test");
    }
  }

  bool enabled = false;
  bool estop = false;
  bool clear_estop = false;
  bool release = false;
  bool override_joysticks = false;
  if (!ReadOptionalBool(req, "enabled", enabled) ||
      !ReadOptionalBool(req, "estop", estop) ||
      !ReadOptionalBool(req, "clear_estop", clear_estop) ||
      !ReadOptionalBool(req, "release", release) ||
      !ReadOptionalBool(req, "override_joysticks", override_joysticks)) {
    return JsonError(
        kHttpBadRequest,
        "enabled, estop, clear_estop, release, and override_joysticks must be "
        "booleans");
  }

  std::string alliance = "blue";
  if (req.contains("alliance")) {
    if (!req["alliance"].is_string()) {
      return JsonError(kHttpBadRequest, "alliance must be a string");
    }
    alliance = req["alliance"].get<std::string>();
    if (alliance != "blue" && alliance != "red") {
      return JsonError(kHttpBadRequest, "alliance must be blue or red");
    }
  }

  std::int64_t station = kMinStation;
  if (req.contains("station")) {
    if (!ReadStrictInt64(req["station"], station) || station < kMinStation ||
        station > kMaxStation) {
      return JsonError(kHttpBadRequest, "station must be an integer in 1..3");
    }
  }

  ds::VirtualDsPacket packet{};
  if (req.contains("joysticks")) {
    std::string joy_error;
    if (!ParseJoysticksArray(req["joysticks"], packet.data, joy_error)) {
      return JsonError(kHttpBadRequest, joy_error);
    }
  }

  const std::uint16_t port = ResolvePort();
  if (port == 0) {
    return JsonError(kHttpServiceUnavailable,
                     "sim_gateway virtual DS port not ready");
  }

  // Disabled mode or E-Stop always forces enabled = false (fail closed).
  const bool effective_enabled = enabled && mode != "disabled" && !estop;
  std::uint32_t flags = ds::kDsAttached;
  if (mode == "teleop") {
    flags |= ds::kTeleop;
  } else if (mode == "autonomous") {
    flags |= ds::kAutonomous;
  } else if (mode == "test") {
    flags |= ds::kTest;
  }
  if (effective_enabled) flags |= ds::kEnabled;
  if (estop) flags |= ds::kEStop;

  std::uint16_t control_flags = 0;
  if (release) control_flags |= ds::kVirtualDsControlRelease;
  if (clear_estop) control_flags |= ds::kVirtualDsControlClearEStop;
  if (override_joysticks) {
    control_flags |= ds::kVirtualDsControlOverrideJoysticks;
  }

  const std::uint64_t next_seq = sequence_ + 1;
  packet.sequence = next_seq;
  packet.control_flags = control_flags;
  packet.data.sample_time_us =
      now_ns > 0 ? static_cast<std::uint64_t>(now_ns / kNsPerUs) : 1u;
  packet.data.fms.flags = flags;
  packet.data.fms.alliance =
      (alliance == "red") ? ds::Alliance::kRed : ds::Alliance::kBlue;
  packet.data.fms.station = static_cast<std::uint8_t>(station);
  mode_tracker_.Stamp(packet.data);

  std::array<std::uint8_t, ds::kVirtualDsMaxBytes> encoded{};
  const std::size_t encoded_bytes = ds::EncodeVirtualDs(packet, encoded);
  if (encoded_bytes == 0) {
    return JsonError(kHttpInternalError, "failed to encode virtual DS packet");
  }

  std::uint16_t sent_port = port;
  if (!SendWithPortRetry(port, encoded.data(), encoded_bytes, sent_port)) {
    return JsonError(kHttpServiceUnavailable,
                     "failed to send virtual DS datagram");
  }

  if (estop) {
    estop_latched_ = true;
  } else if (clear_estop && !effective_enabled) {
    estop_latched_ = false;
  }
  last_ds_enabled_ = (release && !estop_latched_)
                         ? false
                         : (effective_enabled && !estop_latched_);

  sequence_ = next_seq;
  last_sequence_ = next_seq;
  has_sent_ = true;
  last_sent_ns_ = now_ns;

  json doc = json::object();
  doc["ok"] = true;
  doc["sequence"] = json(next_seq);
  doc["port"] = json(sent_port);
  return {kHttpOk, doc.dump()};
}

ApiResponse SimDsClient::HandlePostResetPose(std::string_view body,
                                             std::int64_t now_ns,
                                             const DisabledGate* gate) {
  if (!configured_) {
    return JsonError(kHttpMethodNotAllowed, "sim pose reset is not enabled");
  }

  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object()) {
    return JsonError(kHttpBadRequest, "request body must be a JSON object");
  }

  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
  if (!ReadRequiredFiniteDouble(req, "x_m", x_m) ||
      !ReadRequiredFiniteDouble(req, "y_m", y_m) ||
      !ReadRequiredFiniteDouble(req, "yaw_rad", yaw_rad)) {
    return JsonError(kHttpBadRequest,
                     "x_m, y_m, and yaw_rad must be finite numbers");
  }
  if (field_length_m_ > 0.0 && field_width_m_ > 0.0) {
    if (std::fabs(x_m) > 0.5 * field_length_m_ ||
        std::fabs(y_m) > 0.5 * field_width_m_) {
      return JsonError(kHttpBadRequest,
                       "x_m and y_m must be within configured field bounds");
    }
  } else if (std::fabs(x_m) > kMaxResetPoseCoordM ||
             std::fabs(y_m) > kMaxResetPoseCoordM) {
    return JsonError(kHttpBadRequest,
                     "x_m and y_m must be within [-100, 100] m");
  }

  if (estop_latched_) {
    return JsonError(kHttpConflict, "robot e-stopped");
  }
  if (IsVirtualDsEnabled(now_ns) ||
      (gate != nullptr && (gate->hw_enabled || gate->ds_enabled))) {
    return JsonError(kHttpConflict, "robot enabled");
  }

  const std::uint16_t port = ResolvePort();
  if (port == 0) {
    return JsonError(kHttpServiceUnavailable,
                     "sim_gateway virtual DS port not ready");
  }

  const std::uint64_t next_seq = sequence_ + 1;
  const std::uint64_t next_nonce = reset_nonce_ + 1;
  ds::VirtualDsPacket packet{};
  packet.sequence = next_seq;
  packet.control_flags = ds::kVirtualDsControlResetPose;
  packet.data.sample_time_us =
      now_ns > 0 ? static_cast<std::uint64_t>(now_ns / kNsPerUs) : 1u;
  // Leave fms.flags == 0 (no kDsAttached) so sim_gateway treats this as a
  // pose-only staging command without altering active DS mode or schedule.
  packet.reset_pose = ds::VirtualDsResetPose{
      .nonce = next_nonce,
      .x_m = x_m,
      .y_m = y_m,
      .yaw_rad = yaw_rad,
  };

  std::array<std::uint8_t, ds::kVirtualDsMaxBytes> encoded{};
  const std::size_t encoded_bytes = ds::EncodeVirtualDs(packet, encoded);
  if (encoded_bytes == 0) {
    return JsonError(kHttpInternalError, "failed to encode reset-pose packet");
  }

  std::uint16_t sent_port = port;
  if (!SendWithPortRetry(port, encoded.data(), encoded_bytes, sent_port)) {
    return JsonError(kHttpServiceUnavailable,
                     "failed to send sim reset-pose datagram");
  }

  sequence_ = next_seq;
  last_sequence_ = next_seq;
  reset_nonce_ = next_nonce;

  json doc = json::object();
  doc["ok"] = true;
  doc["reset_nonce"] = json(next_nonce);
  doc["sequence"] = json(next_seq);
  doc["port"] = json(sent_port);
  doc["pose"] = json{{"x_m", x_m}, {"y_m", y_m}, {"yaw_rad", yaw_rad}};
  return {kHttpOk, doc.dump()};
}

}  // namespace studio
