#include "talOS/rtms_udp/udp_link.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <utility>

namespace talos::rtms_udp {
namespace {

#if defined(MSG_NOSIGNAL)
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;
#endif

bool IsWouldBlock(int error) noexcept {
  return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS;
}

bool SetNonBlocking(int fd) noexcept {
  const int flags = ::fcntl(fd, F_GETFL, 0);
  return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

bool SetCloseOnExec(int fd) noexcept {
  const int flags = ::fcntl(fd, F_GETFD, 0);
  return flags >= 0 && ::fcntl(fd, F_SETFD, flags | FD_CLOEXEC) == 0;
}

bool ParseIpv4(std::string_view address, std::uint32_t& out_be) noexcept {
  if (address.empty() || address.size() >= INET_ADDRSTRLEN) {
    return false;
  }
  char buf[INET_ADDRSTRLEN]{};
  std::memcpy(buf, address.data(), address.size());
  in_addr addr{};
  if (::inet_pton(AF_INET, buf, &addr) != 1) {
    return false;
  }
  out_be = addr.s_addr;
  return true;
}

}  // namespace

UdpLink::~UdpLink() { Close(); }

UdpLink::UdpLink(UdpLink&& other) noexcept
    : fd_{std::exchange(other.fd_, -1)},
      configured_{std::exchange(other.configured_, false)},
      bind_addr_be_{other.bind_addr_be_},
      requested_bind_port_{other.requested_bind_port_},
      bound_port_{std::exchange(other.bound_port_, 0)},
      peer_addr_{other.peer_addr_},
      last_send_error_{other.last_send_error_},
      last_recv_error_{other.last_recv_error_},
      oversized_drops_count_{other.oversized_drops_count_},
      peer_mismatch_drops_count_{other.peer_mismatch_drops_count_},
      rx_buffer_{other.rx_buffer_} {}

UdpLink& UdpLink::operator=(UdpLink&& other) noexcept {
  if (this != &other) {
    Close();
    fd_ = std::exchange(other.fd_, -1);
    configured_ = std::exchange(other.configured_, false);
    bind_addr_be_ = other.bind_addr_be_;
    requested_bind_port_ = other.requested_bind_port_;
    bound_port_ = std::exchange(other.bound_port_, 0);
    peer_addr_ = other.peer_addr_;
    last_send_error_ = other.last_send_error_;
    last_recv_error_ = other.last_recv_error_;
    oversized_drops_count_ = other.oversized_drops_count_;
    peer_mismatch_drops_count_ = other.peer_mismatch_drops_count_;
    rx_buffer_ = other.rx_buffer_;
  }
  return *this;
}

bool UdpLink::ParseBindAddress(std::string_view address,
                               std::uint32_t& out_be) noexcept {
  if (address.empty() || address == "0.0.0.0") {
    out_be = htonl(INADDR_ANY);
    return true;
  }
  return ParseIpv4(address, out_be);
}

bool UdpLink::ParsePeerAddress(std::string_view address,
                               std::uint32_t& out_be) noexcept {
  if (!ParseIpv4(address, out_be)) {
    return false;
  }
  return out_be != htonl(INADDR_ANY);
}

bool UdpLink::SendErrorNeedsNewSocket(int error) noexcept {
  return error == EPIPE || error == ENOTCONN || error == EDESTADDRREQ ||
         error == EADDRNOTAVAIL || error == ENETUNREACH || error == EBADF ||
         error == ENOTSOCK;
}

bool UdpLink::ReceiveErrorNeedsNewSocket(int error) noexcept {
  return error == EBADF || error == ENOTCONN || error == ENOTSOCK ||
         error == EPIPE || error == ENETUNREACH || error == EADDRNOTAVAIL;
}

bool UdpLink::Open(std::string_view bind_address, std::uint16_t bind_port,
                   std::string_view peer_address, std::uint16_t peer_port) {
  Close();
  configured_ = false;
  last_send_error_ = 0;
  last_recv_error_ = 0;

  std::uint32_t bind_be = 0;
  std::uint32_t peer_be = 0;
  if (!ParseBindAddress(bind_address, bind_be) ||
      !ParsePeerAddress(peer_address, peer_be) || peer_port == 0) {
    return false;
  }

  bind_addr_be_ = bind_be;
  requested_bind_port_ = bind_port;
  peer_addr_ = sockaddr_in{};
  peer_addr_.sin_family = AF_INET;
  peer_addr_.sin_addr.s_addr = peer_be;
  peer_addr_.sin_port = htons(peer_port);

  if (!OpenSocket()) {
    return false;
  }
  configured_ = true;
  return true;
}

bool UdpLink::Reopen() {
  if (!configured_) {
    return false;
  }
  Close();
  return OpenSocket();
}

void UdpLink::Close() noexcept {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  bound_port_ = 0;
}

bool UdpLink::OpenSocket() noexcept {
#if defined(SOCK_CLOEXEC)
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, IPPROTO_UDP);
#else
  const int fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#endif
  if (fd < 0) {
    last_recv_error_ = errno;
    return false;
  }
  fd_ = fd;
  if (!ConfigureSocket()) {
    last_recv_error_ = errno;
    Close();
    return false;
  }

  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_addr.s_addr = bind_addr_be_;
  local.sin_port = htons(requested_bind_port_);
  if (::bind(fd_, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) !=
      0) {
    last_recv_error_ = errno;
    Close();
    return false;
  }

  sockaddr_in actual{};
  socklen_t actual_len = sizeof(actual);
  if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&actual), &actual_len) !=
      0) {
    last_recv_error_ = errno;
    Close();
    return false;
  }
  bound_port_ = ntohs(actual.sin_port);
  return true;
}

bool UdpLink::ConfigureSocket() noexcept {
  if (!SetCloseOnExec(fd_) || !SetNonBlocking(fd_)) {
    return false;
  }
#if defined(SO_NOSIGPIPE)
  int no_sigpipe = 1;
  if (::setsockopt(fd_, SOL_SOCKET, SO_NOSIGPIPE, &no_sigpipe,
                   sizeof(no_sigpipe)) != 0) {
    return false;
  }
#endif
  int reuse_addr = 0;
  if (::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse_addr,
                   sizeof(reuse_addr)) != 0) {
    return false;
  }
  int rcv_buf = kUdpSocketBufferBytes;
  if (::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcv_buf, sizeof(rcv_buf)) !=
      0) {
    return false;
  }
  int snd_buf = kUdpSocketBufferBytes;
  if (::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &snd_buf, sizeof(snd_buf)) !=
      0) {
    return false;
  }
  int tos = kUdpIpTosDscpEf;
  (void)::setsockopt(fd_, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
  return true;
}

UdpSendStatus UdpLink::Send(std::span<const std::uint8_t> datagram) noexcept {
  if (datagram.empty() || datagram.size() > kMaxDatagramBytes) {
    return UdpSendStatus::kInvalidArgument;
  }
  if (!IsOpen()) {
    last_send_error_ = EBADF;
    return UdpSendStatus::kError;
  }
  ssize_t sent = -1;
  do {
    sent = ::sendto(fd_, datagram.data(), datagram.size(), kSendFlags,
                    reinterpret_cast<const sockaddr*>(&peer_addr_),
                    sizeof(peer_addr_));
  } while (sent < 0 && errno == EINTR);

  if (sent < 0) {
    const int err = errno;
    if (IsWouldBlock(err)) {
      return UdpSendStatus::kWouldBlock;
    }
    last_send_error_ = err;
    return UdpSendStatus::kError;
  }
  if (static_cast<std::size_t>(sent) != datagram.size()) {
    last_send_error_ = 0;
    return UdpSendStatus::kError;
  }
  return UdpSendStatus::kOk;
}

UdpReceiveStatus UdpLink::Receive(
    std::span<const std::uint8_t>& out_datagram) noexcept {
  out_datagram = {};
  if (!IsOpen()) {
    last_recv_error_ = EBADF;
    return UdpReceiveStatus::kError;
  }

  sockaddr_in src{};
  socklen_t src_len = sizeof(src);
  ssize_t received = -1;
  do {
    src_len = sizeof(src);
    received = ::recvfrom(fd_, rx_buffer_.data(), rx_buffer_.size(), 0,
                          reinterpret_cast<sockaddr*>(&src), &src_len);
  } while (received < 0 && errno == EINTR);

  if (received < 0) {
    const int err = errno;
    if (IsWouldBlock(err)) {
      return UdpReceiveStatus::kWouldBlock;
    }
    last_recv_error_ = err;
    return UdpReceiveStatus::kError;
  }

  const auto n = static_cast<std::size_t>(received);
  if (n > kMaxDatagramBytes) {
    ++oversized_drops_count_;
    return UdpReceiveStatus::kOversizedDropped;
  }
  if (src_len < sizeof(sockaddr_in) || src.sin_family != AF_INET ||
      src.sin_addr.s_addr != peer_addr_.sin_addr.s_addr ||
      src.sin_port != peer_addr_.sin_port) {
    ++peer_mismatch_drops_count_;
    return UdpReceiveStatus::kPeerMismatch;
  }

  out_datagram = std::span<const std::uint8_t>{rx_buffer_.data(), n};
  return UdpReceiveStatus::kOk;
}

}  // namespace talos::rtms_udp
