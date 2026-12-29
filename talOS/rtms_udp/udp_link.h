#pragma once

// Non-blocking IPv4 UDP transport for the cross-host RTMS-over-UDP relay
// (REQ-CONTRACT-03, REQ-RT-06). Enforces MTU bounds and peer address checks
// without heap allocations on Send/Receive.

#if !defined(_WIN32)
#include <netinet/in.h>
#endif

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

#include "talOS/rtms_udp/wire.h"

namespace talos::rtms_udp {

inline constexpr int kUdpSocketBufferBytes = 256 * 1024;
inline constexpr int kUdpIpTosDscpEf = 0xB8;

enum class UdpSendStatus : std::uint8_t {
  kOk = 0,
  kWouldBlock,
  kInvalidArgument,
  kError,
};

enum class UdpReceiveStatus : std::uint8_t {
  kOk = 0,
  kWouldBlock,
  kOversizedDropped,
  kPeerMismatch,
  kError,
};

class UdpLink {
 public:
  UdpLink() = default;
  ~UdpLink();

  UdpLink(const UdpLink&) = delete;
  UdpLink& operator=(const UdpLink&) = delete;
  UdpLink(UdpLink&& other) noexcept;
  UdpLink& operator=(UdpLink&& other) noexcept;

  static bool ParseBindAddress(std::string_view address,
                               std::uint32_t& out_be) noexcept;
  static bool ParsePeerAddress(std::string_view address,
                               std::uint32_t& out_be) noexcept;

  static bool SendErrorNeedsNewSocket(int error) noexcept;
  static bool ReceiveErrorNeedsNewSocket(int error) noexcept;

  bool Open(std::string_view bind_address, std::uint16_t bind_port,
            std::string_view peer_address, std::uint16_t peer_port);
  bool Reopen();
  void Close() noexcept;

  bool IsOpen() const noexcept { return fd_ >= 0; }
  int fd() const noexcept { return fd_; }
  std::uint16_t bound_port() const noexcept { return bound_port_; }

  UdpSendStatus Send(std::span<const std::uint8_t> datagram) noexcept;
  UdpReceiveStatus Receive(
      std::span<const std::uint8_t>& out_datagram) noexcept;

  std::uint64_t oversized_drops_count() const noexcept {
    return oversized_drops_count_;
  }
  std::uint64_t peer_mismatch_drops_count() const noexcept {
    return peer_mismatch_drops_count_;
  }
  int last_send_error() const noexcept { return last_send_error_; }
  int last_recv_error() const noexcept { return last_recv_error_; }

 private:
  bool OpenSocket() noexcept;
  bool ConfigureSocket() noexcept;

  int fd_{-1};
  bool configured_{false};
  std::uint32_t bind_addr_be_{0};
  std::uint16_t requested_bind_port_{0};
  std::uint16_t bound_port_{0};
#if defined(_WIN32)
  std::uint32_t peer_addr_be_{0};
  std::uint16_t peer_port_be_{0};
#else
  sockaddr_in peer_addr_{};
#endif
  int last_send_error_{0};
  int last_recv_error_{0};
  std::uint64_t oversized_drops_count_{0};
  std::uint64_t peer_mismatch_drops_count_{0};
  // One byte past kMaxDatagramBytes to detect oversized UDP truncation.
  std::array<std::uint8_t, kMaxDatagramBytes + 1> rx_buffer_{};
};

}  // namespace talos::rtms_udp
