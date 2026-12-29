#include "talOS/simulation/virtual_ds.h"

#if defined(_WIN32)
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
#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <string_view>

namespace talos::simulation {
namespace {

namespace ds = talos::driver_station;

constexpr uint32_t kAllKnownDsFlags = ds::kDsAttached | ds::kFmsAttached |
                                      ds::kEnabled | ds::kAutonomous |
                                      ds::kTeleop | ds::kTest | ds::kEStop;

constexpr uint32_t kAnyModeFlags = ds::kAutonomous | ds::kTeleop | ds::kTest;

constexpr uint8_t kMaxAllianceStation = 3;
constexpr int16_t kMaxPovDeg = 359;
#if !defined(_WIN32)
constexpr mode_t kPortFileMode = 0644;
#endif

#if defined(_WIN32)
bool EnsureWinsock() noexcept {
  static const bool initialized = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  return initialized;
}

SOCKET ToSocket(int fd) noexcept {
  return static_cast<SOCKET>(static_cast<std::uintptr_t>(fd));
}
#endif

bool IsValidAlliance(ds::Alliance alliance) noexcept {
  return alliance == ds::Alliance::kUnknown || alliance == ds::Alliance::kRed ||
         alliance == ds::Alliance::kBlue;
}

bool ValidateAndNormalizePacket(ds::VirtualDsPacket& packet) noexcept {
  if ((packet.control_flags & ~ds::kVirtualDsControlMask) != 0) return false;
  if ((packet.data.fms.flags & ~kAllKnownDsFlags) != 0) return false;
  if (std::popcount(packet.data.fms.flags & kAnyModeFlags) > 1) return false;
  if (!IsValidAlliance(packet.data.fms.alliance)) return false;
  if (packet.data.fms.station > kMaxAllianceStation) return false;
  if (!std::isfinite(packet.data.fms.match_time_s)) return false;
  if ((packet.control_flags & ds::kVirtualDsControlResetPose) != 0 &&
      (packet.reset_pose.nonce == 0 || !std::isfinite(packet.reset_pose.x_m) ||
       !std::isfinite(packet.reset_pose.y_m) ||
       !std::isfinite(packet.reset_pose.yaw_rad))) {
    return false;
  }

  for (auto& stick : packet.data.joysticks) {
    if (!stick.connected) continue;
    if (stick.axis_count > ds::kMaxAxes ||
        stick.button_count > ds::kMaxButtons ||
        stick.pov_count > ds::kMaxPovs) {
      return false;
    }
    for (std::size_t a = 0; a < stick.axis_count; ++a) {
      const float v = stick.axes[a];
      if (!std::isfinite(v) || std::fabs(v) > kMaxVirtualDsAxisAbs) {
        return false;
      }
      stick.axes[a] = std::clamp(v, -1.0F, 1.0F);
    }
    for (std::size_t p = 0; p < stick.pov_count; ++p) {
      const int16_t pov = stick.povs[p];
      if (pov != -1 && (pov < 0 || pov > kMaxPovDeg)) return false;
    }
  }
  return true;
}

bool WritePortFileAtomically(const std::string& path, uint16_t port,
                             std::string& error) {
  const std::string tmp_path = path + ".tmp";
  const std::string payload = std::to_string(port) + "\n";
#if defined(_WIN32)
  const int fd =
      ::_open(tmp_path.c_str(),
              _O_WRONLY | _O_CREAT | _O_TRUNC | _O_BINARY | _O_NOINHERIT,
              _S_IREAD | _S_IWRITE);
  if (fd < 0) {
    error = "open " + tmp_path + ": " + std::strerror(errno);
    return false;
  }
  std::size_t written = 0;
  while (written < payload.size()) {
    const int n = ::_write(fd, payload.data() + written,
                           static_cast<unsigned int>(payload.size() - written));
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    const int err = errno;
    ::_close(fd);
    ::_unlink(tmp_path.c_str());
    error = "write " + tmp_path + ": " + std::strerror(err);
    return false;
  }
  if (::_close(fd) != 0) {
    const int err = errno;
    ::_unlink(tmp_path.c_str());
    error = "close " + tmp_path + ": " + std::strerror(err);
    return false;
  }
  if (::MoveFileExA(tmp_path.c_str(), path.c_str(),
                    MOVEFILE_REPLACE_EXISTING) == 0) {
    const DWORD err = ::GetLastError();
    ::_unlink(tmp_path.c_str());
    error = "MoveFileExA " + tmp_path + " -> " + path + ": error " +
            std::to_string(err);
    return false;
  }
  return true;
#else
  int fd = -1;
  do {
    fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
                kPortFileMode);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) {
    error = "open " + tmp_path + ": " + std::strerror(errno);
    return false;
  }

  std::size_t written = 0;
  while (written < payload.size()) {
    const ssize_t n =
        ::write(fd, payload.data() + written, payload.size() - written);
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    const int err = errno;
    ::close(fd);
    ::unlink(tmp_path.c_str());
    error = "write " + tmp_path + ": " + std::strerror(err);
    return false;
  }

  if (::close(fd) != 0) {
    const int err = errno;
    ::unlink(tmp_path.c_str());
    error = "close " + tmp_path + ": " + std::strerror(err);
    return false;
  }

  if (::rename(tmp_path.c_str(), path.c_str()) != 0) {
    const int err = errno;
    ::unlink(tmp_path.c_str());
    error = "rename " + tmp_path + " -> " + path + ": " + std::strerror(err);
    return false;
  }
  return true;
#endif
}

}  // namespace

VirtualDsReceiver::~VirtualDsReceiver() { Close(); }

bool VirtualDsReceiver::Open(uint16_t port, std::string_view port_file,
                             std::string& error) {
  Close();
  if (port_file.find('\0') != std::string_view::npos) {
    error = "port file path must not contain NUL bytes";
    return false;
  }

#if defined(_WIN32)
  if (!EnsureWinsock()) {
    error = "WSAStartup failed";
    return false;
  }
  const SOCKET sock = ::WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, 0,
                                   WSA_FLAG_NO_HANDLE_INHERIT);
  if (sock == INVALID_SOCKET) {
    error = "socket: WSA error " + std::to_string(::WSAGetLastError());
    return false;
  }
  u_long non_blocking = 1;
  if (::ioctlsocket(sock, FIONBIO, &non_blocking) != 0) {
    error = "ioctlsocket(FIONBIO): WSA error " +
            std::to_string(::WSAGetLastError());
    ::closesocket(sock);
    return false;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  if (::bind(sock, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) !=
      0) {
    error = "bind 127.0.0.1:" + std::to_string(port) + ": WSA error " +
            std::to_string(::WSAGetLastError());
    ::closesocket(sock);
    return false;
  }
  sockaddr_in bound{};
  int bound_len = sizeof(bound);
  if (::getsockname(sock, reinterpret_cast<sockaddr*>(&bound), &bound_len) !=
          0 ||
      bound_len < static_cast<int>(sizeof(sockaddr_in)) ||
      bound.sin_family != AF_INET ||
      bound.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
    error = "getsockname did not return IPv4 loopback address";
    ::closesocket(sock);
    return false;
  }
  const uint16_t actual_port = ntohs(bound.sin_port);
  if (actual_port == 0) {
    error = "getsockname returned port 0";
    ::closesocket(sock);
    return false;
  }
  if (!port_file.empty()) {
    const std::string path{port_file};
    if (!WritePortFileAtomically(path, actual_port, error)) {
      ::closesocket(sock);
      return false;
    }
    port_file_ = path;
    wrote_port_file_ = true;
  }
  fd_ = static_cast<int>(sock);
  bound_port_ = actual_port;
  return true;
#else
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    error = std::string{"socket: "} + std::strerror(errno);
    return false;
  }
  if (::fcntl(fd, F_SETFD, FD_CLOEXEC) != 0) {
    error = std::string{"fcntl(FD_CLOEXEC): "} + std::strerror(errno);
    ::close(fd);
    return false;
  }
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) {
    error = std::string{"fcntl(O_NONBLOCK): "} + std::strerror(errno);
    ::close(fd);
    return false;
  }

  // Strictly IPv4 loopback (127.0.0.1); never binds 0.0.0.0 (REQ-SAFE-35).
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    error =
        "bind 127.0.0.1:" + std::to_string(port) + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }

  sockaddr_in bound{};
  socklen_t bound_len = sizeof(bound);
  if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &bound_len) != 0 ||
      bound_len < sizeof(sockaddr_in) || bound.sin_family != AF_INET ||
      bound.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
    error = "getsockname did not return IPv4 loopback address";
    ::close(fd);
    return false;
  }
  const uint16_t actual_port = ntohs(bound.sin_port);
  if (actual_port == 0) {
    error = "getsockname returned port 0";
    ::close(fd);
    return false;
  }

  if (!port_file.empty()) {
    const std::string path{port_file};
    if (!WritePortFileAtomically(path, actual_port, error)) {
      ::close(fd);
      return false;
    }
    port_file_ = path;
    wrote_port_file_ = true;
  }

  fd_ = fd;
  bound_port_ = actual_port;
  return true;
#endif
}

void VirtualDsReceiver::Close() noexcept {
  if (fd_ >= 0) {
#if defined(_WIN32)
    ::closesocket(ToSocket(fd_));
#else
    ::close(fd_);
#endif
    fd_ = -1;
  }
  bound_port_ = 0;
  if (wrote_port_file_) {
#if defined(_WIN32)
    ::_unlink(port_file_.c_str());
#else
    ::unlink(port_file_.c_str());
#endif
    wrote_port_file_ = false;
  }
  port_file_.clear();
}

std::size_t VirtualDsReceiver::Poll(uint64_t now_us) noexcept {
  if (fd_ < 0) return 0;

  // One byte over kVirtualDsMaxBytes so oversized datagrams are detected and
  // rejected rather than silently truncated.
  std::array<uint8_t, ds::kVirtualDsMaxBytes + 1> buf{};
  std::size_t accepted = 0;

  for (std::size_t i = 0; i < kMaxVirtualDsPacketsPerTick; ++i) {
    sockaddr_in sender{};
#if defined(_WIN32)
    int sender_len = sizeof(sender);
    const int got =
        ::recvfrom(ToSocket(fd_), reinterpret_cast<char*>(buf.data()),
                   static_cast<int>(buf.size()), 0,
                   reinterpret_cast<sockaddr*>(&sender), &sender_len);
    if (got < 0) {
      break;
    }
    if (sender_len < static_cast<int>(sizeof(sockaddr_in)) ||
        sender.sin_family != AF_INET ||
        sender.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
      continue;
    }
#else
    socklen_t sender_len = sizeof(sender);
    const ssize_t got =
        ::recvfrom(fd_, buf.data(), buf.size(), 0,
                   reinterpret_cast<sockaddr*>(&sender), &sender_len);
    if (got < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      break;
    }
    if (sender_len < sizeof(sockaddr_in) || sender.sin_family != AF_INET ||
        sender.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
      continue;
    }
#endif
    if (IngestDatagram(
            std::span<const uint8_t>{buf.data(), static_cast<std::size_t>(got)},
            now_us)) {
      ++accepted;
    }
  }
  return accepted;
}

bool VirtualDsReceiver::IngestDatagram(std::span<const uint8_t> datagram,
                                       uint64_t now_us) noexcept {
  ds::VirtualDsPacket packet{};
  if (!ds::DecodeVirtualDs(datagram, packet)) return false;
  return IngestPacket(packet, now_us);
}

bool VirtualDsReceiver::IngestPacket(const ds::VirtualDsPacket& raw_packet,
                                     uint64_t now_us) noexcept {
  ds::VirtualDsPacket packet = raw_packet;
  if (!ValidateAndNormalizePacket(packet)) return false;

  const bool timed_out = have_rx_ && now_us > last_rx_us_ &&
                         (now_us - last_rx_us_) > kVirtualDsTimeoutUs;
  // Loopback UDP cannot deliver a > 500 ms stale datagram, so once timed out
  // or released any new positive sequence starts a fresh sender epoch (e.g.,
  // after studio_bridge restarts and its heartbeat advances past seq 1).
  const bool seq_ok = !have_sequence_ || packet.sequence == 0 ||
                      packet.sequence >= last_sequence_ || timed_out ||
                      !active_;
  if (!seq_ok) return false;

  if (packet.sequence > 0) {
    have_sequence_ = true;
    last_sequence_ = packet.sequence;
  }

  const bool has_reset_pose =
      (packet.control_flags & ds::kVirtualDsControlResetPose) != 0;
  if (has_reset_pose && packet.reset_pose.nonce > last_reset_nonce_) {
    last_reset_nonce_ = packet.reset_pose.nonce;
    pending_reset_pose_ = packet.reset_pose;
  }

  // Pure reset-pose command packet (no kDsAttached and no other DS control
  // bits): leaves active Virtual-DS / schedule mode, alliance, station,
  // joysticks, dead-man timer, and E-Stop latch completely untouched.
  if (has_reset_pose && (packet.data.fms.flags & ds::kDsAttached) == 0 &&
      (packet.control_flags & ~ds::kVirtualDsControlResetPose) == 0) {
    return true;
  }

  // E-Stop latch: setting kEStop latches until an explicit ClearEStop arrives
  // with kEnabled cleared and kEStop cleared.
  if ((packet.data.fms.flags & ds::kEStop) != 0) {
    estop_latched_ = true;
  } else if ((packet.control_flags & ds::kVirtualDsControlClearEStop) != 0 &&
             (packet.data.fms.flags & ds::kEnabled) == 0) {
    estop_latched_ = false;
  }

  if ((packet.control_flags & ds::kVirtualDsControlRelease) != 0) {
    // Never let Release bypass an active E-Stop latch.
    if (!estop_latched_) {
      active_ = false;
      have_rx_ = false;
      latest_ = {};
      return true;
    }
    active_ = true;
    have_rx_ = true;
    last_rx_us_ = now_us;
    latest_ = packet;
    latest_.data.fms.flags =
        (latest_.data.fms.flags | ds::kEStop) & ~ds::kEnabled;
    return true;
  }

  active_ = true;
  have_rx_ = true;
  last_rx_us_ = now_us;
  latest_ = packet;
  return true;
}

std::optional<ds::VirtualDsResetPose>
VirtualDsReceiver::TakePendingResetPose() noexcept {
  const auto pending = pending_reset_pose_;
  pending_reset_pose_.reset();
  return pending;
}

void VirtualDsReceiver::ApplyTo(uint64_t now_us, bool has_schedule,
                                uint32_t schedule_flags,
                                ds::Alliance schedule_alliance,
                                uint8_t gamepad_connected_mask,
                                ds::DriverStationData& ds_out) const noexcept {
  if (!active_) {
    const uint32_t default_flags =
        is_open() ? ds::kDsAttached
                  : (ds::kDsAttached | ds::kEnabled | ds::kTeleop);
    const uint32_t fallback_flags =
        has_schedule ? schedule_flags
                     : (schedule_flags != 0 ? schedule_flags : default_flags);
    ds_out.fms.flags = ds::ShownFlags(fallback_flags);
    ds_out.fms.alliance = schedule_alliance;
    ds_out.fms.station = 0;
    return;
  }

  const bool timed_out =
      !have_rx_ ||
      (now_us > last_rx_us_ && (now_us - last_rx_us_) > kVirtualDsTimeoutUs);
  ds_out.fms.alliance = latest_.data.fms.alliance != ds::Alliance::kUnknown
                            ? latest_.data.fms.alliance
                            : schedule_alliance;
  ds_out.fms.station = latest_.data.fms.station;

  if (timed_out) {
    // Fail closed to Disabled on dead-man timeout, preserving latched E-Stop
    // and zeroing all virtual joysticks.
    uint32_t flags = ds::kDsAttached;
    if (estop_latched_) {
      flags |= ds::kEStop;
    }
    ds_out.fms.flags = ds::ShownFlags(flags);
    for (std::size_t port = 0; port < ds::kMaxJoysticks; ++port) {
      if ((gamepad_connected_mask & static_cast<uint8_t>(uint8_t{1} << port)) ==
          0) {
        ds_out.joysticks[port] = {};
      }
    }
    return;
  }

  uint32_t flags = latest_.data.fms.flags | ds::kDsAttached;
  if ((flags & ds::kEnabled) != 0 && (flags & kAnyModeFlags) == 0) {
    flags &= ~ds::kEnabled;
  }
  if (estop_latched_) {
    flags |= ds::kEStop;
    flags &= ~ds::kEnabled;
  }
  ds_out.fms.flags = ds::ShownFlags(flags);

  if ((latest_.control_flags & ds::kVirtualDsControlOverrideJoysticks) != 0) {
    for (std::size_t port = 0; port < ds::kMaxJoysticks; ++port) {
      if ((gamepad_connected_mask & static_cast<uint8_t>(uint8_t{1} << port)) ==
          0) {
        ds_out.joysticks[port] = latest_.data.joysticks[port];
      }
    }
  }
}

}  // namespace talos::simulation
