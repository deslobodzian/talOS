#include "udp.h"

#include <cstring>
#include <utility>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace talos::protocol {
namespace {

#if defined(_WIN32)
constexpr uintptr_t kInvalidSocket = static_cast<uintptr_t>(INVALID_SOCKET);
using NativeSocket = SOCKET;

bool EnsureSocketRuntime() {
  static const bool initialized = [] {
    WSADATA data;
    return WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  return initialized;
}

int LastSocketError() { return WSAGetLastError(); }

void SetLastSocketError(int error) { WSASetLastError(error); }

bool IsWouldBlockError(int error) {
  return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS;
}

void CloseSocket(uintptr_t socket_handle) {
  closesocket(static_cast<NativeSocket>(socket_handle));
}

bool SetNonBlocking(uintptr_t socket_handle) {
  u_long enabled = 1;
  return ioctlsocket(static_cast<NativeSocket>(socket_handle), FIONBIO,
                     &enabled) == 0;
}
#else
constexpr uintptr_t kInvalidSocket = static_cast<uintptr_t>(-1);
using NativeSocket = int;

bool EnsureSocketRuntime() { return true; }

int LastSocketError() { return errno; }

void SetLastSocketError(int error) { errno = error; }

bool IsWouldBlockError(int error) {
  return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS;
}

void CloseSocket(uintptr_t socket_handle) {
  close(static_cast<NativeSocket>(socket_handle));
}

bool SetNonBlocking(uintptr_t socket_handle) {
  const NativeSocket fd = static_cast<NativeSocket>(socket_handle);
  const int flags = fcntl(fd, F_GETFL, 0);
  return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

#if !defined(SOCK_CLOEXEC)
bool SetCloseOnExec(uintptr_t socket_handle) {
  const NativeSocket fd = static_cast<NativeSocket>(socket_handle);
  const int flags = fcntl(fd, F_GETFD, 0);
  return flags >= 0 && fcntl(fd, F_SETFD, flags | FD_CLOEXEC) == 0;
}
#endif
#endif

// A send that fails returns its error, never SIGPIPE: MSG_NOSIGNAL on every
// send where the SDK defines it (Linux, and macOS SDKs that define it, as
// macOS 26.3's does), and SO_NOSIGPIPE on the socket where the OS has it
// (macOS; ConfigureSocket), which alone covers an SDK without MSG_NOSIGNAL.
// Either guard suffices; talOS/rtms/wake.cc does the same. Windows raises no
// signal.
#if defined(MSG_NOSIGNAL)
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;
#endif

NativeSocket ToNativeSocket(uintptr_t socket_handle) {
  return static_cast<NativeSocket>(socket_handle);
}

sockaddr_in MakeAddress(const char* address, uint16_t port, bool* ok) {
  sockaddr_in out{};
  out.sin_family = AF_INET;
  out.sin_port = htons(port);
  if (address == nullptr || std::strcmp(address, "0.0.0.0") == 0 ||
      std::strcmp(address, "") == 0) {
    out.sin_addr.s_addr = htonl(INADDR_ANY);
    *ok = true;
    return out;
  }
  *ok = inet_pton(AF_INET, address, &out.sin_addr) == 1;
  return out;
}

}  // namespace

RuntimeUdpPeer::RuntimeUdpPeer()
    : socket_(kInvalidSocket), next_send_sequence_(1), stats_{} {}

RuntimeUdpPeer::~RuntimeUdpPeer() { Close(); }

RuntimeUdpPeer::RuntimeUdpPeer(RuntimeUdpPeer&& other) noexcept
    : socket_(std::exchange(other.socket_, kInvalidSocket)),
      next_send_sequence_(other.next_send_sequence_),
      last_below_sequence_(other.last_below_sequence_),
      below_ascending_count_(other.below_ascending_count_),
      stats_(other.stats_),
      tx_buffer_(other.tx_buffer_),
      rx_buffer_(other.rx_buffer_),
      opened_(std::exchange(other.opened_, false)),
      local_address_(other.local_address_),
      local_port_(other.local_port_),
      remote_address_(other.remote_address_),
      remote_port_(other.remote_port_),
      options_(other.options_) {}

RuntimeUdpPeer& RuntimeUdpPeer::operator=(RuntimeUdpPeer&& other) noexcept {
  if (this != &other) {
    Close();
    socket_ = std::exchange(other.socket_, kInvalidSocket);
    next_send_sequence_ = other.next_send_sequence_;
    last_below_sequence_ = other.last_below_sequence_;
    below_ascending_count_ = other.below_ascending_count_;
    stats_ = other.stats_;
    tx_buffer_ = other.tx_buffer_;
    rx_buffer_ = other.rx_buffer_;
    opened_ = std::exchange(other.opened_, false);
    local_address_ = other.local_address_;
    local_port_ = other.local_port_;
    remote_address_ = other.remote_address_;
    remote_port_ = other.remote_port_;
    options_ = other.options_;
  }
  return *this;
}

UdpStatus RuntimeUdpPeer::Open(const char* local_address, uint16_t local_port,
                               const char* remote_address, uint16_t remote_port,
                               const UdpSocketOptions& options) {
  Close();
  opened_ = false;
  if (!EnsureSocketRuntime()) {
    return UdpStatus::kSocketError;
  }

  bool local_ok = false;
  const sockaddr_in local = MakeAddress(local_address, local_port, &local_ok);
  if (!local_ok || remote_address == nullptr || remote_address[0] == '\0') {
    return UdpStatus::kInvalidArgument;
  }
  bool remote_ok = false;
  const sockaddr_in remote =
      MakeAddress(remote_address, remote_port, &remote_ok);
  if (!remote_ok || remote.sin_addr.s_addr == htonl(INADDR_ANY) ||
      (options.connect_peer && remote_port == 0)) {
    return UdpStatus::kInvalidArgument;
  }
  local_address_ = local.sin_addr.s_addr;
  local_port_ = local.sin_port;
  remote_address_ = remote.sin_addr.s_addr;
  remote_port_ = remote.sin_port;
  options_ = options;

  const UdpStatus status = OpenSocket();
  if (status != UdpStatus::kOk) {
    return status;
  }
  opened_ = true;
  next_send_sequence_ = 1;
  last_below_sequence_ = 0;
  below_ascending_count_ = 0;
  stats_ = {};
  return UdpStatus::kOk;
}

UdpStatus RuntimeUdpPeer::Reopen() {
  if (!opened_) {
    return UdpStatus::kInvalidArgument;
  }
  Close();
  return OpenSocket();
}

UdpStatus RuntimeUdpPeer::OpenSocket() {
#if defined(_WIN32)
  const uintptr_t new_socket = static_cast<uintptr_t>(
      ::WSASocketW(AF_INET, SOCK_DGRAM, IPPROTO_UDP, nullptr, 0,
                   WSA_FLAG_NO_HANDLE_INHERIT));
#elif defined(SOCK_CLOEXEC)
  const uintptr_t new_socket = static_cast<uintptr_t>(
      socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, IPPROTO_UDP));
#else
  const uintptr_t new_socket =
      static_cast<uintptr_t>(socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
#endif
  if (new_socket == kInvalidSocket) {
    return UdpStatus::kSocketError;
  }
  socket_ = new_socket;

  const UdpStatus status = ConfigureSocket(options_);
  if (status != UdpStatus::kOk) {
    const int error = LastSocketError();
    Close();
    SetLastSocketError(error);
    return status;
  }

  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_addr.s_addr = local_address_;
  local.sin_port = local_port_;
  if (bind(ToNativeSocket(socket_), reinterpret_cast<const sockaddr*>(&local),
           sizeof(local)) != 0) {
    const int error = LastSocketError();
    Close();
    SetLastSocketError(error);
    return UdpStatus::kSocketError;
  }

  if (options_.connect_peer) {
    sockaddr_in remote{};
    remote.sin_family = AF_INET;
    remote.sin_addr.s_addr = remote_address_;
    remote.sin_port = remote_port_;
    if (connect(ToNativeSocket(socket_),
                reinterpret_cast<const sockaddr*>(&remote),
                sizeof(remote)) != 0) {
      const int error = LastSocketError();
      if (!options_.non_blocking || !IsWouldBlockError(error)) {
        Close();
        SetLastSocketError(error);
        return UdpStatus::kSocketError;
      }
    }
  }
  return UdpStatus::kOk;
}

void RuntimeUdpPeer::Close() {
  if (socket_ != kInvalidSocket) {
    CloseSocket(socket_);
    socket_ = kInvalidSocket;
  }
}

bool RuntimeUdpPeer::IsOpen() const { return socket_ != kInvalidSocket; }

int RuntimeUdpPeer::NativeFd() const {
#if defined(_WIN32)
  return IsOpen() ? static_cast<int>(socket_) : -1;
#else
  return IsOpen() ? ToNativeSocket(socket_) : -1;
#endif
}

UdpStatus RuntimeUdpPeer::SendFrame(FrameType type, uint16_t flags,
                                    uint64_t monotonic_time_us,
                                    const void* payload,
                                    std::size_t payload_size) {
  if (!IsOpen()) {
    return UdpStatus::kSocketError;
  }
  const std::size_t actual_frame_size =
      EncodeFrame(type, flags, next_send_sequence_, monotonic_time_us, payload,
                  payload_size, tx_buffer_.data(), tx_buffer_.size());
  if (actual_frame_size == 0) {
    return UdpStatus::kInvalidArgument;
  }

  return Send(actual_frame_size);
}

uint8_t* RuntimeUdpPeer::MutablePayloadBuffer(std::size_t payload_size) {
  if (payload_size > kMaxPayloadSize) {
    return nullptr;
  }
  return tx_buffer_.data() + kFrameHeaderSize;
}

UdpStatus RuntimeUdpPeer::SendBufferedFrame(FrameType type, uint16_t flags,
                                            uint64_t monotonic_time_us,
                                            std::size_t payload_size) {
  if (!IsOpen()) {
    return UdpStatus::kSocketError;
  }
  const std::size_t frame_size =
      EncodeFrameInPlace(type, flags, next_send_sequence_, monotonic_time_us,
                         payload_size, tx_buffer_.data(), tx_buffer_.size());
  if (frame_size == 0) {
    return UdpStatus::kInvalidArgument;
  }

  return Send(frame_size);
}

UdpStatus RuntimeUdpPeer::Send(std::size_t frame_size) {
#if defined(_WIN32)
  const int sent = send(ToNativeSocket(socket_),
                        reinterpret_cast<const char*>(tx_buffer_.data()),
                        static_cast<int>(frame_size), kSendFlags);
#else
  ssize_t sent = -1;
  do {
    sent = ::send(ToNativeSocket(socket_), tx_buffer_.data(), frame_size,
                  kSendFlags);
  } while (sent < 0 && errno == EINTR);
#endif
  if (sent < 0) {
    const int error = LastSocketError();
    if (IsWouldBlockError(error)) {
      ++stats_.send_would_block;
      return UdpStatus::kWouldBlock;
    }
    stats_.last_send_error = error;
    return UdpStatus::kSocketError;
  }
  if (static_cast<std::size_t>(sent) != frame_size) {
    stats_.last_send_error = 0;  // short, with no error to report
    return UdpStatus::kSocketError;
  }

  ++next_send_sequence_;
  ++stats_.sent_frames;
  stats_.sent_bytes += frame_size;
  return UdpStatus::kOk;
}

UdpStatus RuntimeUdpPeer::TryReceive(DecodedFrame* out) {
  if (!IsOpen() || out == nullptr) {
    return UdpStatus::kInvalidArgument;
  }

#if defined(_WIN32)
  const int received =
      recv(ToNativeSocket(socket_), reinterpret_cast<char*>(rx_buffer_.data()),
           static_cast<int>(rx_buffer_.size()), 0);
#else
  ssize_t received = -1;
  do {
    received = ::recv(ToNativeSocket(socket_), rx_buffer_.data(),
                      rx_buffer_.size(), 0);
  } while (received < 0 && errno == EINTR);
#endif
  if (received < 0) {
    const int error = LastSocketError();
    if (IsWouldBlockError(error)) {
      ++stats_.receive_would_block;
      return UdpStatus::kWouldBlock;
    }
    stats_.last_recv_error = error;
    return UdpStatus::kSocketError;
  }

  const auto received_size = static_cast<std::size_t>(received);
  DecodedFrame decoded;
  const DecodeStatus decode_status =
      DecodeFrame(rx_buffer_.data(), received_size, &decoded);
  stats_.last_decode_status = decode_status;
  if (decode_status == DecodeStatus::kUnsupportedVersion) {
    stats_.last_unsupported_version = decoded.header.version;
  }
  if (decode_status != DecodeStatus::kOk) {
    ++stats_.decode_failures;
    return UdpStatus::kDecodeError;
  }

  constexpr uint64_t kReorderWindow = 64;
  constexpr uint8_t kRestartAscendingSteps = 2;
  const uint64_t seq = decoded.header.sequence;
  const bool below_last = seq > 0 && seq < stats_.last_received_sequence;
  const bool long_run_restart =
      below_last && stats_.last_received_sequence - seq > kReorderWindow;
  const bool short_run_restart =
      below_last && seq <= kReorderWindow && last_below_sequence_ != 0 &&
      seq > last_below_sequence_ &&
      below_ascending_count_ + 1 >= kRestartAscendingSteps;
  if (stats_.last_received_sequence == 0 || long_run_restart ||
      short_run_restart) {
    // First frame, or peer restarted and reset its send sequence (large
    // backward jump after a long run, or three ascending frames below
    // last_received_sequence after a short run): re-baseline so subsequent
    // packet loss is still counted in sequence_gaps.
    stats_.last_received_sequence = seq;
    last_below_sequence_ = 0;
    below_ascending_count_ = 0;
  } else if (seq > stats_.last_received_sequence) {
    stats_.sequence_gaps += seq - stats_.last_received_sequence - 1;
    stats_.last_received_sequence = seq;
    last_below_sequence_ = 0;
    below_ascending_count_ = 0;
  } else {
    ++stats_.out_of_order_frames;
    if (below_last) {
      if (last_below_sequence_ != 0 && seq > last_below_sequence_) {
        ++below_ascending_count_;
      } else {
        below_ascending_count_ = 0;
      }
      last_below_sequence_ = seq;
    } else {
      last_below_sequence_ = 0;
      below_ascending_count_ = 0;
    }
  }
  ++stats_.received_frames;
  stats_.received_bytes += received_size;
  *out = decoded;
  return UdpStatus::kOk;
}

UdpStatus RuntimeUdpPeer::ConfigureSocket(const UdpSocketOptions& options) {
#if !defined(_WIN32) && !defined(SOCK_CLOEXEC)
  if (!SetCloseOnExec(socket_)) {
    return UdpStatus::kSocketError;
  }
#endif
#if defined(SO_NOSIGPIPE)
  int no_sigpipe = 1;
  if (setsockopt(ToNativeSocket(socket_), SOL_SOCKET, SO_NOSIGPIPE, &no_sigpipe,
                 sizeof(no_sigpipe)) != 0) {
    return UdpStatus::kSocketError;
  }
#endif

  if (options.reuse_address) {
    int enabled = 1;
    if (setsockopt(ToNativeSocket(socket_), SOL_SOCKET, SO_REUSEADDR,
                   reinterpret_cast<const char*>(&enabled),
                   sizeof(enabled)) != 0) {
      return UdpStatus::kSocketError;
    }
  }

  if (options.receive_buffer_bytes > 0) {
    int size = options.receive_buffer_bytes;
    if (setsockopt(ToNativeSocket(socket_), SOL_SOCKET, SO_RCVBUF,
                   reinterpret_cast<const char*>(&size), sizeof(size)) != 0) {
      return UdpStatus::kSocketError;
    }
  }

  if (options.send_buffer_bytes > 0) {
    int size = options.send_buffer_bytes;
    if (setsockopt(ToNativeSocket(socket_), SOL_SOCKET, SO_SNDBUF,
                   reinterpret_cast<const char*>(&size), sizeof(size)) != 0) {
      return UdpStatus::kSocketError;
    }
  }

  int tos = options.ip_tos;
  setsockopt(ToNativeSocket(socket_), IPPROTO_IP, IP_TOS,
             reinterpret_cast<const char*>(&tos), sizeof(tos));

  if (options.non_blocking && !SetNonBlocking(socket_)) {
    return UdpStatus::kSocketError;
  }

  return UdpStatus::kOk;
}

// Shut down for writing, or marked defunct by macOS (EPIPE; seen after sleep
// and wake); no longer connected (ENOTCONN, EDESTADDRREQ); no socket at all
// (EBADF, ENOTSOCK); or its source address gone from the host. connect() fixed
// that source, and every later send on the socket uses it, so the socket stays
// broken even once the host has a new address on the same network; a new
// socket's connect picks the current one. Linux reports a gone source as
// ENETUNREACH (its route lookup for a source that is not local fails so),
// macOS as EADDRNOTAVAIL.
//
// ENETUNREACH is also Linux's and macOS's error for no route to the peer at
// all (the interface down, no address yet), which a new socket does not
// cure: its connect() fails ENETUNREACH the same way, and the caller sits
// without a socket, retrying the open on its cadence, as at boot until the
// network comes up. Nothing could be sent meanwhile either way, so the only
// cost is that failed open (a few non-blocking calls) per retry.
//
// Every other error is the network's, and the same socket sends again once
// it clears: ECONNREFUSED (an ICMP port unreachable from an earlier
// datagram, reported once: the peer program is not running yet), ENETDOWN,
// EHOSTUNREACH (an ICMP host unreachable, or the peer not answering ARP) and
// ENOBUFS (a full interface queue). A new socket would fail those the same
// way, so reopening for them would only churn sockets. EAGAIN never gets
// here: Send() returns it as kWouldBlock.
bool SendErrorNeedsNewSocket(int error) {
#if defined(_WIN32)
  return error == WSAEBADF || error == WSAESHUTDOWN || error == WSAENOTCONN ||
         error == WSAEDESTADDRREQ || error == WSAEADDRNOTAVAIL ||
         error == WSAENETUNREACH || error == WSAENOTSOCK;
#else
  return error == EPIPE || error == ENOTCONN || error == EDESTADDRREQ ||
         error == EADDRNOTAVAIL || error == ENETUNREACH || error == EBADF ||
         error == ENOTSOCK;
#endif
}

bool ReceiveErrorNeedsNewSocket(int error) noexcept {
#if defined(_WIN32)
  return error == WSAEBADF || error == WSAENOTCONN || error == WSAENOTSOCK ||
         error == WSAESHUTDOWN || error == WSAENETUNREACH ||
         error == WSAEADDRNOTAVAIL;
#else
  return error == EBADF || error == ENOTCONN || error == ENOTSOCK ||
         error == EPIPE || error == ENETUNREACH || error == EADDRNOTAVAIL;
#endif
}

const char* UdpStatusName(UdpStatus status) {
  switch (status) {
    case UdpStatus::kOk:
      return "Ok";
    case UdpStatus::kWouldBlock:
      return "WouldBlock";
    case UdpStatus::kInvalidArgument:
      return "InvalidArgument";
    case UdpStatus::kSocketError:
      return "SocketError";
    case UdpStatus::kDecodeError:
      return "DecodeError";
  }
  return "Unknown";
}

}  // namespace talos::protocol
