#include "gateway_endpoint_test_support.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <vector>

namespace talos::hardware::endpoint_test {

namespace {

constexpr int kSocketBufferBytes = 256 * 1024;
constexpr int kMaxScanFd = 1024;
constexpr std::size_t kFrameVersionLoOffsetBytes = 8;
constexpr std::size_t kFrameVersionHiOffsetBytes = 9;
constexpr uint64_t kAwaitAckTickStepUs = 1'000;
constexpr uint64_t kPushConfigTickTimeUs = 2'000;

WaitFn g_endpoint_waiter = nullptr;

}  // namespace

void SetEndpointWaiter(WaitFn waiter) { g_endpoint_waiter = waiter; }

bool Eventually(const std::function<bool()>& done) {
  return g_endpoint_waiter != nullptr && g_endpoint_waiter(done);
}

Companion::~Companion() {
  if (fd_ >= 0) ::close(fd_);
}

::testing::AssertionResult Companion::Connect(Endpoint& endpoint) {
  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) return Failed("socket");
  // As a RuntimeUdpPeer's: room for the States a tick loop piles up.
  const int buffer_bytes = kSocketBufferBytes;
  if (::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &buffer_bytes,
                   sizeof(buffer_bytes)) != 0 ||
      ::fcntl(fd_, F_SETFL, O_NONBLOCK) != 0)
    return Failed("configure socket");
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t length = sizeof(address);
  if (::bind(fd_, reinterpret_cast<const sockaddr*>(&address),
             sizeof(address)) != 0 ||
      ::getsockname(fd_, reinterpret_cast<sockaddr*>(&address), &length) != 0)
    return Failed("bind port 0");
  const auto port = ntohs(address.sin_port);
  port_ = port;
  if (endpoint.Open("127.0.0.1", 0, "127.0.0.1", port) !=
      protocol::UdpStatus::kOk)
    return ::testing::AssertionFailure()
           << "Endpoint::Open toward port " << port;
  // The passthrough sends without ticking the gateway.
  const std::array<uint8_t, 1> hello{};
  if (endpoint.SendFrame(protocol::FrameType::kDriverStation, 0, hello.data(),
                         hello.size()) != protocol::UdpStatus::kOk)
    return ::testing::AssertionFailure() << "the endpoint did not send";
  sockaddr_in from{};
  socklen_t from_length = 0;
  const bool heard = Eventually([&] {
    from_length = sizeof(from);
    const auto got =
        ::recvfrom(fd_, rx_.data(), rx_.size(), 0,
                   reinterpret_cast<sockaddr*>(&from), &from_length);
    protocol::DecodedFrame frame;
    return got > 0 &&
           protocol::DecodeFrame(rx_.data(), static_cast<std::size_t>(got),
                                 &frame) == protocol::DecodeStatus::kOk &&
           frame.header.type == protocol::FrameType::kDriverStation;
  });
  if (!heard)
    return ::testing::AssertionFailure() << "no frame from the endpoint";
  if (::connect(fd_, reinterpret_cast<const sockaddr*>(&from), from_length) !=
      0)
    return Failed("connect");
  return ::testing::AssertionSuccess();
}

int Companion::EndpointFd() const {
  for (int fd = 0; fd < kMaxScanFd; ++fd) {
    if (fd == fd_) continue;
    sockaddr_in peer{};
    socklen_t length = sizeof(peer);
    int type = 0;
    socklen_t type_length = sizeof(type);
    if (::getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &type_length) == 0 &&
        type == SOCK_DGRAM &&
        ::getpeername(fd, reinterpret_cast<sockaddr*>(&peer), &length) == 0 &&
        peer.sin_family == AF_INET && ntohs(peer.sin_port) == port_)
      return fd;
  }
  return -1;
}

::testing::AssertionResult Companion::Reconnect() {
  const int endpoint_fd = EndpointFd();
  if (endpoint_fd < 0)
    return ::testing::AssertionFailure() << "no endpoint socket";
  sockaddr_in address{};
  socklen_t length = sizeof(address);
  if (::getsockname(endpoint_fd, reinterpret_cast<sockaddr*>(&address),
                    &length) != 0 ||
      ::connect(fd_, reinterpret_cast<const sockaddr*>(&address), length) != 0)
    return Failed("reconnect");
  return ::testing::AssertionSuccess();
}

::testing::AssertionResult Companion::MakeDeliverySynchronous() {
  const int endpoint_fd = EndpointFd();
  if (endpoint_fd < 0)
    return ::testing::AssertionFailure() << "no endpoint socket";
  std::array<int, 2> pair{-1, -1};
  if (::socketpair(AF_UNIX, SOCK_DGRAM, 0, pair.data()) != 0)
    return Failed("socketpair");
  // Room for a batch of commands one way and the States a test leaves
  // unread the other (macOS gives a datagram socket 2 KiB by default).
  const int buffer_bytes = kSocketBufferBytes;
  for (const int fd : pair) {
    if (::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buffer_bytes,
                     sizeof(buffer_bytes)) != 0 ||
        ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buffer_bytes,
                     sizeof(buffer_bytes)) != 0 ||
        ::fcntl(fd, F_SETFL, O_NONBLOCK) != 0) {
      auto failure = Failed("configure the socket pair");
      ::close(pair[0]);
      ::close(pair[1]);
      return failure;
    }
  }
  if (::dup2(pair[1], endpoint_fd) < 0) {
    auto failure = Failed("dup2 onto the endpoint's socket");
    ::close(pair[0]);
    ::close(pair[1]);
    return failure;
  }
  ::close(pair[1]);
  ::close(fd_);
  fd_ = pair[0];
  port_ = 0;
  return ::testing::AssertionSuccess();
}

protocol::UdpStatus Companion::SendFrame(
    protocol::FrameType type, uint16_t flags, uint64_t monotonic_time_us,
    const void* payload, std::size_t payload_size, uint16_t version) {
  std::array<uint8_t, protocol::kMaxFrameSize> frame{};
  const auto size =
      protocol::EncodeFrame(type, flags, next_send_sequence_, monotonic_time_us,
                            payload, payload_size, frame.data(), frame.size());
  if (size == 0) return protocol::UdpStatus::kInvalidArgument;
  frame[kFrameVersionLoOffsetBytes] = static_cast<uint8_t>(version);
  frame[kFrameVersionHiOffsetBytes] = static_cast<uint8_t>(version >> 8);
  if (::send(fd_, frame.data(), size, 0) != static_cast<ssize_t>(size))
    return protocol::UdpStatus::kSocketError;
  ++next_send_sequence_;
  return protocol::UdpStatus::kOk;
}

protocol::UdpStatus Companion::TryReceive(protocol::DecodedFrame* out) {
  const auto got = ::recv(fd_, rx_.data(), rx_.size(), 0);
  if (got < 0)
    return errno == EAGAIN || errno == EWOULDBLOCK
               ? protocol::UdpStatus::kWouldBlock
               : protocol::UdpStatus::kSocketError;
  return protocol::DecodeFrame(rx_.data(), static_cast<std::size_t>(got),
                               out) == protocol::DecodeStatus::kOk
             ? protocol::UdpStatus::kOk
             : protocol::UdpStatus::kDecodeError;
}

protocol::UdpStatus Companion::Receive(protocol::DecodedFrame* out) {
  auto status = protocol::UdpStatus::kWouldBlock;
  (void)Eventually([&] {
    status = TryReceive(out);
    return status != protocol::UdpStatus::kWouldBlock;
  });
  return status;
}

bool Companion::Receive(protocol::FrameType type, protocol::DecodedFrame* out) {
  while (Receive(out) == protocol::UdpStatus::kOk) {
    if (out->header.type == type) return true;
  }
  return false;
}

::testing::AssertionResult Companion::Failed(const char* step) {
  return ::testing::AssertionFailure() << step << ": " << std::strerror(errno);
}

std::optional<State> TickForState(Endpoint& endpoint, Companion& companion,
                                  uint64_t now_us, bool enabled) {
  if (endpoint.Tick(now_us, enabled) != protocol::UdpStatus::kOk)
    return std::nullopt;
  protocol::DecodedFrame frame;
  while (companion.Receive(protocol::FrameType::kHardwareState, &frame)) {
    State state;
    if (!Decode({frame.payload, frame.payload_size}, state))
      return std::nullopt;
    if (state.sample_time_us == now_us) return state;
  }
  return std::nullopt;
}

void SendChunks(Companion& companion,
                const std::vector<std::vector<uint8_t>>& chunks,
                uint64_t time_us, bool index_as_flags) {
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    const uint16_t flags = index_as_flags
                               ? static_cast<uint16_t>(i + 1)
                               : static_cast<uint16_t>(protocol::kFlagNone);
    EXPECT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig, flags,
                                  time_us, chunks[i].data(), chunks[i].size()),
              protocol::UdpStatus::kOk);
  }
}

void SendCommand(Companion& companion, const Command& command, uint64_t time_us,
                 uint16_t flags, std::optional<uint64_t> sequence,
                 uint16_t version) {
  std::array<uint8_t, kMaxCommandSize> bytes{};
  const auto size = Encode(command, bytes);
  ASSERT_GT(size, 0u);
  if (sequence) companion.set_next_send_sequence(*sequence);
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareCommand, flags,
                                time_us, bytes.data(), size, version),
            protocol::UdpStatus::kOk);
}

std::optional<ConfigAckPayload> ReceiveAck(Companion& companion) {
  protocol::DecodedFrame frame;
  if (!companion.Receive(protocol::FrameType::kHardwareConfigAck, &frame)) {
    return std::nullopt;
  }
  ConfigAckPayload ack{};
  if (!DecodeConfigAck({frame.payload, frame.payload_size}, ack)) {
    return std::nullopt;
  }
  return ack;
}

std::optional<ConfigAckPayload> AwaitAck(Endpoint& endpoint,
                                         Companion& companion, uint64_t& now_us,
                                         bool enabled) {
  std::optional<ConfigAckPayload> ack;
  EXPECT_TRUE(Eventually([&] {
    protocol::DecodedFrame frame;
    while (!ack && companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type != protocol::FrameType::kHardwareConfigAck) {
        continue;
      }
      ack.emplace();
      EXPECT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, *ack));
    }
    if (ack) return true;
    endpoint.Tick(now_us, enabled);
    now_us += kAwaitAckTickStepUs;
    return false;
  }));
  return ack;
}

std::optional<ConfigAckPayload> PushConfig(Endpoint& endpoint,
                                           const Gateway& gateway,
                                           Companion& companion,
                                           const Config& cfg, bool enabled) {
  SendChunks(companion, CreateConfigChunks(cfg));
  std::optional<ConfigAckPayload> ack;
  const bool answered = Eventually([&] {
    endpoint.Tick(kPushConfigTickTimeUs, enabled);
    protocol::DecodedFrame frame;
    while (!ack && companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type != protocol::FrameType::kHardwareConfigAck)
        continue;
      ack.emplace();
      EXPECT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, *ack));
    }
    return ack.has_value() || gateway.configuring();
  });
  EXPECT_TRUE(answered) << "no ACK, and no configure begun";
  return ack;
}

void ExpectNoAckUntilState(Companion& companion, uint64_t sample_time_us,
                           const char* message) {
  protocol::DecodedFrame frame;
  while (companion.Receive(&frame) == protocol::UdpStatus::kOk) {
    if (message != nullptr) {
      EXPECT_NE(frame.header.type, protocol::FrameType::kHardwareConfigAck)
          << message;
    } else {
      EXPECT_NE(frame.header.type, protocol::FrameType::kHardwareConfigAck);
    }
    State state;
    if (frame.header.type == protocol::FrameType::kHardwareState &&
        Decode({frame.payload, frame.payload_size}, state) &&
        state.sample_time_us == sample_time_us) {
      break;
    }
  }
}

void StampConfigId(std::vector<std::vector<uint8_t>>& chunks,
                   uint64_t config_id) {
  for (auto& ch : chunks) {
    ConfigChunkHeader hdr = DecodeConfigChunkHeader(ch.data());
    hdr.config_id = config_id;
    EncodeConfigChunkHeader(hdr, ch.data());
  }
}

}  // namespace talos::hardware::endpoint_test
