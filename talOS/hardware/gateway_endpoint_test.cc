// The gateway's UDP endpoint over a loopback socket: integration tier
// (docs/TESTING.md §2), kept apart from gateway_test so that target waits on
// no wall clock. Each wait polls a socket with a deadline that only bounds a
// hang (§6.3).

#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <thread>
#include <utility>
#include <vector>

#include "config_wire.h"
#include "endpoint.h"
#include "gateway.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "sim_backend.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/types.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)

// Polls `done` until it holds. The deadline only bounds a hang
// (docs/TESTING.md §6.3); no test asserts how long a wait took.
template <typename Done>
[[nodiscard]] bool Eventually(Done done) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds{10};
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  return true;
}

// The bridge's side of an Endpoint's link, on a raw loopback socket.
// Connect() binds an ephemeral port, opens the endpoint toward it from an
// ephemeral port of its own, and learns that port from a frame the endpoint
// sends, so no test binds a fixed port (docs/TESTING.md §6.4). A raw socket,
// since a RuntimeUdpPeer must know its peer's port before it binds, and sends
// only this build's protocol version.
class Companion {
 public:
  Companion() = default;
  ~Companion() {
    if (fd_ >= 0) ::close(fd_);
  }
  Companion(const Companion&) = delete;
  Companion& operator=(const Companion&) = delete;

  ::testing::AssertionResult Connect(Endpoint& endpoint) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return Failed("socket");
    // As a RuntimeUdpPeer's: room for the States a tick loop piles up.
    const int buffer_bytes = 256 * 1024;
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

  // The endpoint's socket, the one connected to this companion (the Endpoint
  // does not expose it), or -1: for a test to make its sends fail.
  int EndpointFd() const {
    for (int fd = 0; fd < 1024; ++fd) {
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

  // Connects to the endpoint's socket again, after Endpoint::Reopen: opened
  // on port 0, the new socket has a port of its own.
  ::testing::AssertionResult Reconnect() {
    const int endpoint_fd = EndpointFd();
    if (endpoint_fd < 0)
      return ::testing::AssertionFailure() << "no endpoint socket";
    sockaddr_in address{};
    socklen_t length = sizeof(address);
    if (::getsockname(endpoint_fd, reinterpret_cast<sockaddr*>(&address),
                      &length) != 0 ||
        ::connect(fd_, reinterpret_cast<const sockaddr*>(&address), length) !=
            0)
      return Failed("reconnect");
    return ::testing::AssertionSuccess();
  }

  // Frames carry this companion's own sequence, from 1, like a
  // RuntimeUdpPeer's; `version` stamps another protocol version.
  protocol::UdpStatus SendFrame(protocol::FrameType type, uint16_t flags,
                                uint64_t monotonic_time_us, const void* payload,
                                std::size_t payload_size,
                                uint16_t version = protocol::kProtocolVersion) {
    std::array<uint8_t, protocol::kMaxFrameSize> frame{};
    const auto size = protocol::EncodeFrame(
        type, flags, next_send_sequence_, monotonic_time_us, payload,
        payload_size, frame.data(), frame.size());
    if (size == 0) return protocol::UdpStatus::kInvalidArgument;
    frame[8] = static_cast<uint8_t>(version);  // The header's version field.
    frame[9] = static_cast<uint8_t>(version >> 8);
    if (::send(fd_, frame.data(), size, 0) != static_cast<ssize_t>(size))
      return protocol::UdpStatus::kSocketError;
    ++next_send_sequence_;
    return protocol::UdpStatus::kOk;
  }

  protocol::UdpStatus TryReceive(protocol::DecodedFrame* out) {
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

  // Waits for the next frame: a sent datagram need not be readable at once,
  // even on loopback.
  protocol::UdpStatus Receive(protocol::DecodedFrame* out) {
    auto status = protocol::UdpStatus::kWouldBlock;
    (void)Eventually([&] {
      status = TryReceive(out);
      return status != protocol::UdpStatus::kWouldBlock;
    });
    return status;
  }

  // Waits for the next frame of `type`, skipping the others (the State every
  // tick sends).
  bool Receive(protocol::FrameType type, protocol::DecodedFrame* out) {
    while (Receive(out) == protocol::UdpStatus::kOk) {
      if (out->header.type == type) return true;
    }
    return false;
  }

  uint64_t next_send_sequence() const { return next_send_sequence_; }
  // The next frame's sequence, to send frames out of sequence order.
  void set_next_send_sequence(uint64_t sequence) {
    next_send_sequence_ = sequence;
  }

 private:
  static ::testing::AssertionResult Failed(const char* step) {
    return ::testing::AssertionFailure()
           << step << ": " << std::strerror(errno);
  }

  int fd_{-1};
  uint16_t port_{0};
  uint64_t next_send_sequence_{1};
  std::array<uint8_t, protocol::kMaxFrameSize> rx_{};
};

// Ticks the endpoint and returns the State that tick sent, skipping the
// frames sent before it.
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

TEST(Endpoint, ClockProbeEchoUsesLaterSampleWhileDisabledAndUnconfigured) {
  SimBackend backend;
  Gateway gateway{backend, 2003};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kClockProbe, 0, 9000,
                                nullptr, 0),
            protocol::UdpStatus::kOk);
  // The State of the tick that receives the probe cannot echo it yet: that
  // tick's sample was taken before its receive.
  const auto expect_state = [&](uint64_t tick, uint64_t echo_us) {
    const auto state = TickForState(endpoint, companion, tick, false);
    ASSERT_TRUE(state.has_value()) << "tick " << tick;
    EXPECT_EQ(state->clock_probe_time_us, echo_us) << "tick " << tick;
    EXPECT_FALSE(state->flags & (kEnabled | kCommandActive));
    EXPECT_EQ(state->counters.rejected_command_count, 0u);
  };
  uint64_t tick = 1000;
  ASSERT_TRUE(Eventually([&] {
    expect_state(tick++, 0);
    return HasFailure() || endpoint.peer_contact().frame_us != 0;
  }));
  ASSERT_FALSE(HasFailure());
  expect_state(6000, 9000);
}

TEST(Endpoint, OutboundBlackoutPreservesReceiveAndSafetyTicks) {
  SimBackend backend;
  Gateway gateway{backend, 2002};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  endpoint.SetSendEnabled(false);
  const auto cfg = SwerveConfig(true);
  const auto chunks = CreateConfigChunks(cfg);
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig, i + 1,
                                  1000, chunks[i].data(), chunks[i].size()),
              protocol::UdpStatus::kOk);
  }
  // Receives config, but drops its ACK.
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(endpoint.Tick(2000, false), protocol::UdpStatus::kOk);
    return gateway.configured();
  }));
  ASSERT_EQ(endpoint.Tick(3000, true), protocol::UdpStatus::kOk);
  EXPECT_TRUE(gateway.snapshot().flags & kEnabled);
  Command command = Request(gateway);
  command.motors[0].demand = 5.0;
  std::array<uint8_t, kMaxCommandSize> command_bytes{};
  const auto command_size = Encode(command, command_bytes);
  ASSERT_GT(command_size, 0u);
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareCommand, 100,
                                3000, command_bytes.data(), command_size),
            protocol::UdpStatus::kOk);
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(endpoint.Tick(4000, true), protocol::UdpStatus::kOk);
    return (gateway.snapshot().flags & kCommandActive) != 0;
  }));
  ASSERT_EQ(endpoint.Tick(5000, true), protocol::UdpStatus::kOk);
  EXPECT_TRUE(gateway.snapshot().flags & kCommandActive);
  EXPECT_DOUBLE_EQ(gateway.snapshot().motors[0].velocity_rps, 5.0);
  ASSERT_EQ(endpoint.Tick(5000 + cfg.command_timeout_us, true),
            protocol::UdpStatus::kOk);
  EXPECT_FALSE(gateway.snapshot().flags & kCommandActive);
  EXPECT_DOUBLE_EQ(gateway.snapshot().motors[0].velocity_rps, 0.0);
  const std::array<uint8_t, 1> ds_payload{0};
  ASSERT_EQ(endpoint.SendFrame(protocol::FrameType::kDriverStation, 3000,
                               ds_payload.data(), ds_payload.size()),
            protocol::UdpStatus::kOk);

  // One sender to one receiver on loopback keeps its order, so the first
  // frame after the blackout shows that the ACK, every State and the Driver
  // Station frame of the blackout were dropped, not queued.
  endpoint.SetSendEnabled(true);
  const uint64_t resumed_at = 6000 + cfg.command_timeout_us;
  ASSERT_EQ(endpoint.Tick(resumed_at, false), protocol::UdpStatus::kOk);
  ASSERT_EQ(endpoint.SendFrame(protocol::FrameType::kDriverStation, resumed_at,
                               ds_payload.data(), ds_payload.size()),
            protocol::UdpStatus::kOk);
  protocol::DecodedFrame frame;
  ASSERT_EQ(companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
  State state;
  ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
  EXPECT_EQ(state.sample_time_us, resumed_at);
  EXPECT_FALSE(state.flags & kEnabled);
  ASSERT_EQ(companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kDriverStation);
  EXPECT_EQ(frame.header.monotonic_time_us, resumed_at);
}

// The RoboRIO program reports to the drive team whether its companion is
// talking, and in which protocol. A clock probe alone (all the bridge sends
// while nothing is commanded) is contact; a frame of another protocol version
// is recorded with that version, not dropped unseen, and is not contact: a
// Command from a bridge one protocol behind (whose PWM requests, for one,
// have another layout) never reaches the gateway.
// REQ-CONTRACT-01
TEST(Endpoint, PeerContactRecordsProbesCommandsAndForeignProtocolVersions) {
  SimBackend backend;
  Gateway gateway{backend, 2004};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  // Ticks at `now_us` until the endpoint has received what was sent.
  const auto tick_until = [&](uint64_t now_us, const uint64_t& heard_us) {
    return Eventually([&] {
      endpoint.Tick(now_us, false);
      return heard_us != 0;
    });
  };
  const auto& contact = endpoint.peer_contact();

  ASSERT_EQ(
      companion.SendFrame(protocol::FrameType::kClockProbe, 0, 0, nullptr, 0),
      protocol::UdpStatus::kOk);
  ASSERT_TRUE(tick_until(1000, contact.frame_us));
  EXPECT_EQ(contact.frame_us, 1000u);
  EXPECT_EQ(contact.command_us, 0u);

  std::array<uint8_t, kMaxCommandSize> command{};
  const auto command_size = Encode(Command{}, command);
  ASSERT_GT(command_size, 0u);
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareCommand, 0, 0,
                                command.data(), command_size),
            protocol::UdpStatus::kOk);
  ASSERT_TRUE(tick_until(2000, contact.command_us));
  EXPECT_EQ(contact.command_us, 2000u);
  EXPECT_EQ(contact.version_mismatch_us, 0u);

  const auto foreign = static_cast<uint16_t>(protocol::kProtocolVersion - 1);
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareCommand, 0, 0,
                                command.data(), command_size, foreign),
            protocol::UdpStatus::kOk);
  ASSERT_TRUE(tick_until(3000, contact.version_mismatch_us));
  EXPECT_EQ(contact.version_mismatch_us, 3000u);
  EXPECT_EQ(contact.mismatched_version, foreign);
  EXPECT_EQ(contact.frame_us, 2000u);
  EXPECT_EQ(contact.command_us, 2000u);
}

TEST(Endpoint, PushesConfigOverUdpAndAcknowledgesIt) {
  SimBackend backend;
  Gateway gateway{backend, 2002};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  // 1. Companion sees state with config_id = 0
  auto state = TickForState(endpoint, companion, 1000, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, 0u);
  EXPECT_EQ(state->boot_id, 2002u);

  // 2. Companion pushes config chunks
  auto cfg = SwerveConfig(true);
  auto chunks = CreateConfigChunks(cfg);
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig, i + 1,
                                  1000, chunks[i].data(), chunks[i].size()),
              protocol::UdpStatus::kOk);
  }

  // 3. Endpoint ticks, processes chunks, sends ACK. Hardware configuration
  // requires disabled operation, so the config push is serviced disabled.
  ASSERT_TRUE(Eventually([&] {
    endpoint.Tick(2000, false);
    return gateway.configured();
  }));

  // 4. Companion receives ACK
  protocol::DecodedFrame ack_frame;
  ASSERT_TRUE(
      companion.Receive(protocol::FrameType::kHardwareConfigAck, &ack_frame));
  ConfigAckPayload ack{};
  ASSERT_TRUE(
      DecodeConfigAck({ack_frame.payload, ack_frame.payload_size}, ack));
  EXPECT_EQ(ack.status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack.config_id, ConfigurationId(cfg));

  // 5. Subsequent state from endpoint has config_id set and kConfigured set
  state = TickForState(endpoint, companion, 3000, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, ConfigurationId(cfg));
  EXPECT_TRUE(state->flags & kConfigured);
}

// Pushes `cfg` and ticks until the endpoint acknowledges it or begins a
// backend configure that has not finished (whose ACK comes later): nullopt.
std::optional<ConfigAckPayload> PushConfig(Endpoint& endpoint,
                                           const Gateway& gateway,
                                           Companion& companion,
                                           const Config& cfg,
                                           bool enabled = false) {
  for (const auto& chunk : CreateConfigChunks(cfg)) {
    EXPECT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                  protocol::kFlagNone, 1000, chunk.data(),
                                  chunk.size()),
              protocol::UdpStatus::kOk);
  }
  std::optional<ConfigAckPayload> ack;
  const bool answered = Eventually([&] {
    endpoint.Tick(2000, enabled);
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

TEST(Endpoint, FailedConfigurationAcknowledgementBoundsReason) {
  FakeBackend backend;
  backend.configure_ok = false;
  ConfigError err;
  err.device_name = "front_left_drive";
  err.bus = "rio";
  err.can_id = 3;
  err.operation = "apply_talonfx_config";
  err.vendor_status = -1;
  err.message = "timeout waiting for device response; retries exhausted";
  backend.config_error = err;
  Gateway gateway{backend, 3003};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto ack = PushConfig(endpoint, gateway, companion, SwerveConfig(true));
  if (!ack.has_value()) {
    FAIL() << "no config ack";
  }
  EXPECT_EQ(ack->status, ConfigAckStatus::kBackendFailed);
  EXPECT_NE(std::find(std::begin(ack->reason), std::end(ack->reason), '\0'),
            std::end(ack->reason));
  EXPECT_EQ(ack->reason[sizeof(ack->reason) - 1], '\0');
}

// A configuration ACK whose send fails is sent again on a later tick, here
// once the socket that could not send it is replaced, as the RoboRIO program
// replaces it (Endpoint::Reopen). Lost, it would leave the bridge reporting
// the link unconfigured until its next push, at least 50 ms later. The tick
// reports the failed send, so the program learns the socket is lost.
// REQ-CONTRACT-04
TEST(Endpoint, SendsAgainAConfigAckWhoseSendFailed) {
  FakeBackend backend;
  Gateway gateway{backend, 3006};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const int endpoint_fd = companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0) << "the endpoint's socket was not found";
  const auto cfg = SwerveConfig(true);
  for (const auto& chunk : CreateConfigChunks(cfg)) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                  protocol::kFlagNone, 1000, chunk.data(),
                                  chunk.size()),
              protocol::UdpStatus::kOk);
  }
  // The socket can no longer send (EPIPE): the ACK of the tick that
  // completes the configuration fails, with that tick's State.
  ASSERT_EQ(::shutdown(endpoint_fd, SHUT_WR), 0);
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(endpoint.Tick(2000, false), protocol::UdpStatus::kSocketError);
    return gateway.configured();
  }));
  EXPECT_EQ(endpoint.udp_stats().last_send_error, EPIPE);

  ASSERT_EQ(endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(companion.Reconnect());
  ASSERT_EQ(endpoint.Tick(3000, false), protocol::UdpStatus::kOk);
  protocol::DecodedFrame frame;
  ASSERT_TRUE(
      companion.Receive(protocol::FrameType::kHardwareConfigAck, &frame))
      << "the ACK whose send failed was never sent again";
  ConfigAckPayload ack{};
  ASSERT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, ack));
  EXPECT_EQ(ack.status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack.config_id, ConfigurationId(cfg));
  // Sent once it went out: no further copy follows.
  ASSERT_EQ(endpoint.Tick(4000, false), protocol::UdpStatus::kOk);
  while (companion.Receive(&frame) == protocol::UdpStatus::kOk) {
    EXPECT_NE(frame.header.type, protocol::FrameType::kHardwareConfigAck);
    State state;
    if (frame.header.type == protocol::FrameType::kHardwareState &&
        Decode({frame.payload, frame.payload_size}, state) &&
        state.sample_time_us == 4000)
      break;
  }
}

// An ACK still unsent when a newer transfer completes into a pending
// configure answers a superseded push and is never sent: only the pending
// configure's ACK goes out. Here the bridge, hearing no answer to a push
// whose configure failed, pushes the same configuration again; the stale
// failure ACK arriving during that configure would double its push backoff.
// REQ-CONTRACT-04
TEST(Endpoint, DropsAnUnsentAckOnceANewerTransferBeginsConfiguring) {
  class SwitchingBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config& config) override {
      if (!pending) {
        FakeBackend::BeginConfigure(config);
        return;
      }
      started = true;
    }
    ConfigureStatus PollConfigure() override {
      if (!pending) return FakeBackend::PollConfigure();
      return complete ? ConfigureStatus::kDone : ConfigureStatus::kPending;
    }
    bool pending{}, started{}, complete{};
  } backend;
  backend.configure_ok = false;
  Gateway gateway{backend, 3012};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const int endpoint_fd = companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0) << "the endpoint's socket was not found";
  const auto cfg = SwerveConfig(true);
  const auto push = [&] {
    for (const auto& chunk : CreateConfigChunks(cfg)) {
      ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                    protocol::kFlagNone, 1000, chunk.data(),
                                    chunk.size()),
                protocol::UdpStatus::kOk);
    }
  };
  // The first push's configure fails at once; its failure ACK cannot leave.
  ASSERT_EQ(::shutdown(endpoint_fd, SHUT_WR), 0);
  push();
  ASSERT_TRUE(Eventually([&] {
    endpoint.Tick(2000, false);
    return backend.configure_calls == 1;
  }));
  ASSERT_FALSE(gateway.configured());
  // The second begins a configure that stays pending.
  backend.pending = true;
  push();
  ASSERT_TRUE(Eventually([&] {
    endpoint.Tick(3000, false);
    return backend.started;
  }));
  ASSERT_TRUE(gateway.configuring());

  // Sends work again; ticks while the configure is pending send no ACK.
  ASSERT_EQ(endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(companion.Reconnect());
  ASSERT_EQ(endpoint.Tick(4000, false), protocol::UdpStatus::kOk);
  protocol::DecodedFrame frame;
  while (companion.Receive(&frame) == protocol::UdpStatus::kOk) {
    EXPECT_NE(frame.header.type, protocol::FrameType::kHardwareConfigAck)
        << "an ACK went out while the newest push was still configuring";
    State state;
    if (frame.header.type == protocol::FrameType::kHardwareState &&
        Decode({frame.payload, frame.payload_size}, state) &&
        state.sample_time_us == 4000)
      break;
  }
  backend.complete = true;
  ASSERT_EQ(endpoint.Tick(5000, false), protocol::UdpStatus::kOk);
  ASSERT_TRUE(
      companion.Receive(protocol::FrameType::kHardwareConfigAck, &frame));
  ConfigAckPayload ack{};
  ASSERT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, ack));
  EXPECT_EQ(ack.status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack.config_id, ConfigurationId(cfg));
}

// The ACK is a frame type, not a flag: its header flags stay zero no matter
// which incoming sequence it answers.
TEST(Endpoint, ConfigAckFlagsIgnoreIncomingSequence) {
  FakeBackend backend;
  Gateway gateway{backend, 3005};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  // Advance the companion's sequence so its low bits are nonzero flag bits if
  // the incoming sequence leaked into the ACK header.
  const std::array<uint8_t, 1> junk{};
  for (int i = 0; i < 0xff; ++i) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kDriverStation,
                                  protocol::kFlagNone, 1000, junk.data(),
                                  junk.size()),
              protocol::UdpStatus::kOk);
    if (i % 16 == 15) endpoint.Tick(1000, false);
  }
  for (const auto& chunk : CreateConfigChunks(SwerveConfig(true))) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                  protocol::kFlagNone, 1000, chunk.data(),
                                  chunk.size()),
              protocol::UdpStatus::kOk);
  }
  ASSERT_GT(companion.next_send_sequence(), 0xffu);
  std::optional<uint16_t> ack_flags;
  uint64_t tick = 2000;
  ASSERT_TRUE(Eventually([&] {
    endpoint.Tick(tick++, false);
    protocol::DecodedFrame frame;
    while (companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      EXPECT_EQ(frame.header.flags, protocol::kFlagNone);
      if (frame.header.type == protocol::FrameType::kHardwareConfigAck)
        ack_flags = frame.header.flags;
    }
    return ack_flags.has_value();
  }));
  EXPECT_EQ(*ack_flags, protocol::kFlagNone);
}

// REQ-SAFE-21: an identical push succeeds enabled without device traffic
TEST(Endpoint, RestoredGatewayAcknowledgesIdenticalConfigWhileEnabled) {
  Config restored;
  ASSERT_TRUE(
      LoadPersistedConfig(PersistedConfig(SwerveConfig(true)), restored));
  FakeBackend backend;
  Gateway gateway{backend, 3010};
  ASSERT_TRUE(gateway.Reconfigure(restored));
  gateway.Tick(1000, true);
  const auto configure_calls = backend.configure_calls;
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto ack = PushConfig(endpoint, gateway, companion, restored, true);
  if (!ack.has_value()) {
    FAIL() << "Expected configuration acknowledgement";
  }
  const auto& acknowledgement = *ack;
  EXPECT_EQ(acknowledgement.status, ConfigAckStatus::kOk);
  EXPECT_EQ(backend.configure_calls, configure_calls);
  EXPECT_TRUE(gateway.Accept(Request(gateway), 1, 2000));
}

// REQ-SAFE-21: an identical push touches no device, so one that arrives
// while a device restore runs (a bridge restarted while a motor is
// missing) is acknowledged as applied, not as a backend failure (which the
// bridge reports as not configured), and leaves the restore running.
TEST(Endpoint, IdenticalPushDuringARestoreIsAcknowledged) {
  const auto config = SwerveConfig(true);
  FakeBackend backend;
  Gateway gateway{config, backend, 3011};
  gateway.Tick(1000, true);
  backend.resets = {config.motors[0].id};
  backend.pending_ticks = 1000000;  // The restore outlasts the push.
  gateway.Tick(1500, true);
  ASSERT_EQ(backend.restoring_ids, std::vector<uint16_t>{config.motors[0].id});
  const auto configure_calls = backend.configure_calls;
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto ack = PushConfig(endpoint, gateway, companion, config, true);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->config_id, ConfigurationId(config));
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk) << ack->reason;
  EXPECT_EQ(backend.configure_calls, configure_calls);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{config.motors[0].id});
  EXPECT_TRUE(std::none_of(
      backend.calls.begin(), backend.calls.end(), [](const auto& call) {
        return call.kind == FakeBackend::Call::kRestoreFinished;
      }));
}

// REQ-SAFE-21: a partial or rejected transfer never replaces the active
// config. After an accepted push, a transfer that stops one chunk short, one
// whose bytes fail its CRC, and a changed config pushed while enabled each
// leave the State's config id, the gateway's config and the devices it
// drives as they were, with no backend configure.
TEST(Endpoint, PartialOrRejectedTransferKeepsTheActiveConfig) {
  FakeBackend backend;
  Gateway gateway{backend, 3013};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto active = SwerveConfig(true);
  const auto accepted = PushConfig(endpoint, gateway, companion, active);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);
  const int configures = backend.configure_calls;

  auto partial = active;
  partial.motors[0].slots[0].p = 1.0;
  auto corrupt = active;
  corrupt.motors[0].slots[0].p = 2.0;
  auto changed = active;
  changed.motors[0].slots[0].p = 3.0;
  uint64_t now_us = 3000;
  // Sends one transfer's chunks and ticks until the endpoint has received
  // every one, so no two transfers' chunks interleave (UDP does not keep
  // order, even on loopback). Order within one transfer cannot change the
  // outcome: the assembler places each chunk by its index
  // (ConfigWire.ReassemblesOutOfOrderIgnoresDuplicatesAndChecksTheCrc).
  const auto deliver = [&](const std::vector<std::vector<uint8_t>>& chunks,
                           bool enabled) {
    const uint64_t received = endpoint.udp_stats().received_frames;
    for (const auto& chunk : chunks) {
      ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                    protocol::kFlagNone, 1000, chunk.data(),
                                    chunk.size()),
                protocol::UdpStatus::kOk);
    }
    ASSERT_TRUE(Eventually([&] {
      endpoint.Tick(now_us, enabled);
      now_us += 1000;
      return endpoint.udp_stats().received_frames >= received + chunks.size();
    }));
  };
  // Ticks until the endpoint's answer to the newest transfer arrives.
  const auto await_ack = [&](bool enabled) {
    std::optional<ConfigAckPayload> ack;
    EXPECT_TRUE(Eventually([&] {
      protocol::DecodedFrame frame;
      while (!ack && companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
        if (frame.header.type != protocol::FrameType::kHardwareConfigAck)
          continue;
        ack.emplace();
        EXPECT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, *ack));
      }
      if (ack) return true;
      endpoint.Tick(now_us, enabled);
      now_us += 1000;
      return false;
    }));
    return ack;
  };
  const auto expect_active = [&](bool enabled) {
    const auto state = TickForState(endpoint, companion, now_us, enabled);
    now_us += 1000;
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->config_id, ConfigurationId(active));
    EXPECT_TRUE(state->flags & kConfigured);
    EXPECT_EQ(std::size_t{state->motor_count}, active.motors.size());
    EXPECT_EQ(std::size_t{state->sensor_count}, active.sensors.size());
    EXPECT_EQ(gateway.config(), active);
    EXPECT_EQ(backend.configure_calls, configures);
  };

  {
    SCOPED_TRACE("a transfer one chunk short");
    auto chunks = CreateConfigChunks(partial, 200);
    ASSERT_GT(chunks.size(), 1u);
    chunks.pop_back();
    deliver(chunks, false);
    expect_active(false);
  }
  {
    SCOPED_TRACE("a transfer failing its CRC");
    auto chunks = CreateConfigChunks(corrupt, 200);
    chunks.front().back() ^= 0xff;  // data; the header stays whole
    deliver(chunks, false);
    const auto ack = await_ack(false);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kInvalidCrc);
    expect_active(false);
  }
  {
    SCOPED_TRACE("a changed config pushed while enabled");
    expect_active(true);
    deliver(CreateConfigChunks(changed), true);
    const auto ack = await_ack(true);
    ASSERT_TRUE(ack.has_value());
    EXPECT_NE(ack->status, ConfigAckStatus::kOk);
    expect_active(true);
  }
  // Still the active config's devices: a command built for it drives.
  EXPECT_TRUE(gateway.Accept(Request(gateway), 1, now_us));
}

// REQ-SAFE-21, REQ-OPS-20 (TODO.md RESET-4): pushing a changed configuration
// while the robot is enabled returns kBackendFailed with the reason telling the
// drive team to disable to accept the new configuration, without changing the
// wire protocol version or ConfigAckPayload layout.
TEST(Endpoint, EnabledReconfigurationRefusalExplainsToDisable) {
  FakeBackend backend;
  Gateway gateway{backend, 3014};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  const auto active = SwerveConfig(true);
  const auto accepted = PushConfig(endpoint, gateway, companion, active, false);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);

  // Transition gateway to enabled, then push a changed configuration.
  ASSERT_TRUE(TickForState(endpoint, companion, 3000, true).has_value());
  auto changed = active;
  changed.motors[0].slots[0].p = 4.25;
  const auto refused = PushConfig(endpoint, gateway, companion, changed, true);
  ASSERT_TRUE(refused.has_value());
  EXPECT_EQ(refused->config_id, ConfigurationId(changed));
  EXPECT_EQ(refused->status, ConfigAckStatus::kBackendFailed);
  EXPECT_STREQ(refused->reason, "disable to accept the new configuration");

  // Disabling lets the same configuration apply cleanly.
  const auto applied = PushConfig(endpoint, gateway, companion, changed, false);
  ASSERT_TRUE(applied.has_value());
  EXPECT_EQ(applied->config_id, ConfigurationId(changed));
  EXPECT_EQ(applied->status, ConfigAckStatus::kOk);
}

TEST(Endpoint, PendingDegradedConfigureDoesNotBlockTicksAndRecoversDevice) {
  class PendingBackend : public FakeBackend {
   public:
    void BeginConfigure(const Config&) override { started = true; }
    ConfigureStatus PollConfigure() override {
      return complete ? ConfigureStatus::kDone : ConfigureStatus::kPending;
    }
    bool started{}, complete{};
  } backend;
  const auto config = SwerveConfig(true);
  backend.unavailable = {config.motors[0].id};
  Gateway gateway{backend, 3011};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  EXPECT_FALSE(PushConfig(endpoint, gateway, companion, config).has_value());
  EXPECT_TRUE(backend.started);
  EXPECT_EQ(backend.configure_calls, 0);
  EXPECT_TRUE(gateway.configuring());
  endpoint.Tick(7000, true);
  EXPECT_EQ(gateway.snapshot().sample_time_us, 7000u);
  EXPECT_FALSE(gateway.Accept(Request(gateway), 1, 7000));
  backend.complete = true;
  endpoint.Tick(12000, true);
  EXPECT_TRUE(gateway.configured());
  EXPECT_FALSE(gateway.snapshot().motors[0].valid);
  // The first ACK is the completed configure's: none went out while it was
  // pending.
  protocol::DecodedFrame frame;
  ASSERT_TRUE(
      companion.Receive(protocol::FrameType::kHardwareConfigAck, &frame));
  ConfigAckPayload ack{};
  ASSERT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, ack));
  EXPECT_EQ(ack.status, ConfigAckStatus::kOk);
  auto command = Request(gateway);
  for (std::size_t i = 0; i < command.count; ++i)
    command.motors[i] = {config.motors[i].id, Mode::kDutyCycle, 0, 0.2};
  ASSERT_TRUE(gateway.Accept(command, 2, 12000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kDutyCycle);
  endpoint.Tick(262000, true);
  endpoint.Tick(267000, true);  // Restored, in a State read before it was.
  endpoint.Tick(272000, true);
  command.observed_time_us = 272000;
  command.epoch = gateway.snapshot().epoch;
  ASSERT_TRUE(gateway.Accept(command, 3, 272000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kDutyCycle);
}

// After a stall the socket holds a command backlog; replaying it would put
// every superseded demand on the CAN bus back-to-back.
// REQ-SAFE-17: only the newest command a tick drains is applied.
TEST(Endpoint, AppliesOnlyTheNewestQueuedCommand) {
  FakeBackend backend;
  Gateway gateway{backend, 3012};
  ASSERT_TRUE(gateway.Reconfigure(SwerveConfig(true)));
  gateway.Tick(1000, true);
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  auto command = Request(gateway);
  // Every frame the companion sends here, against the endpoint's count of
  // frames it received.
  const uint64_t received_at_start = endpoint.udp_stats().received_frames;
  uint64_t sent = 0;
  // Each command's demand is its sequence, so the applied demand names the
  // command it came from.
  const auto send_backlog = [&] {
    for (int i = 0; i < 5; ++i) {
      command.motors[0].demand =
          static_cast<double>(companion.next_send_sequence());
      std::array<uint8_t, kMaxCommandSize> bytes{};
      const auto size = Encode(command, bytes);
      ASSERT_GT(size, 0u);
      ASSERT_EQ(
          companion.SendFrame(protocol::FrameType::kHardwareCommand,
                              protocol::kFlagNone, 1000, bytes.data(), size),
          protocol::UdpStatus::kOk);
      ++sent;
    }
  };
  send_backlog();
  // Tick until one tick drains at least two queued commands: datagrams may
  // become readable one at a time, and a tick that drains a single command
  // proves nothing here. Should they all trickle in, queue another backlog.
  ASSERT_TRUE(Eventually([&] {
    const auto sequence_before = gateway.snapshot().last_command_sequence;
    const int applied_before = backend.applied;
    EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
    const auto sequence = gateway.snapshot().last_command_sequence;
    if (sequence - sequence_before >= 2) {
      EXPECT_EQ(backend.applied - applied_before, 1)
          << "commands " << sequence_before + 1 << " to " << sequence
          << " were drained by one tick";
      EXPECT_FALSE(backend.last_requests.empty());
      if (!backend.last_requests.empty()) {
        EXPECT_DOUBLE_EQ(backend.last_requests[0].demand,
                         static_cast<double>(sequence));
      }
      return true;
    }
    if (sequence == companion.next_send_sequence() - 1) send_backlog();
    return HasFailure();
  }));
  EXPECT_EQ(gateway.snapshot().counters.rejected_command_count, 0u);

  // Arrival order is not sequence order: of a tick's commands the highest
  // sequence is applied, not the last received. Each pair is sent higher
  // first, and only a tick that received both judges: a lower one drained
  // with it must not replace it. A pair that trickles into two ticks proves
  // nothing; its rest, and the backlog's, is drained before a fresh pair.
  int pairs = 0;
  ASSERT_TRUE(Eventually([&] {
    if (endpoint.udp_stats().received_frames - received_at_start < sent) {
      EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
      return HasFailure();
    }
    const uint64_t high = companion.next_send_sequence() + 1;
    for (const uint64_t sequence : {high, high - 1}) {
      companion.set_next_send_sequence(sequence);
      command.motors[0].demand = static_cast<double>(sequence) / 100;
      std::array<uint8_t, kMaxCommandSize> bytes{};
      const auto size = Encode(command, bytes);
      EXPECT_GT(size, 0u);
      EXPECT_EQ(
          companion.SendFrame(protocol::FrameType::kHardwareCommand,
                              protocol::kFlagNone, 1000, bytes.data(), size),
          protocol::UdpStatus::kOk);
      ++sent;
    }
    companion.set_next_send_sequence(high + 1);
    ++pairs;
    const uint64_t received_before = endpoint.udp_stats().received_frames;
    const int applied_before = backend.applied;
    EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
    if (endpoint.udp_stats().received_frames - received_before == 2) {
      EXPECT_EQ(backend.applied - applied_before, 1) << "pair " << pairs;
      EXPECT_EQ(gateway.snapshot().last_command_sequence, high)
          << "pair " << pairs;
      EXPECT_FALSE(backend.last_requests.empty());
      if (!backend.last_requests.empty()) {
        EXPECT_DOUBLE_EQ(backend.last_requests[0].demand,
                         static_cast<double>(high) / 100)
            << "pair " << pairs;
      }
      return true;
    }
    return HasFailure();
  }));
}

// A command frame the gateway refuses on identity (another boot,
// configuration, epoch or manifest size, an observation of a State it never
// published, or one already older than the command timeout) changes neither
// which command of its tick is applied, whatever its sequence, nor whether
// any later command is; one that passes identity but fails structure (a
// motor or output the configuration does not have) displaces every older
// command of its tick. Differential, over generated batches: one gateway
// drains each batch whole, a twin drains only the bridge's frames newer than
// every structure-refused one, and every output, sequence, epoch and
// acceptance must match; the refused frame the highest-sequence rule alone
// would pick is still counted, and so is the newest that passes identity.
// REQ-SAFE-17
TEST(Endpoint, RefusedCommandFramesChangeNoAppliedCommand) {
  struct Link {
    FakeBackend backend;
    Gateway gateway{backend, 3016};
    Endpoint endpoint{gateway};
    Companion companion;
  };
  uint64_t now_us = 1000000;
  const auto make_link = [&] {
    auto link = std::make_unique<Link>();
    EXPECT_TRUE(link->gateway.Reconfigure(SwerveConfig(true)));
    EXPECT_TRUE(link->companion.Connect(link->endpoint));
    EXPECT_EQ(link->endpoint.Tick(now_us, true), protocol::UdpStatus::kOk);
    return link;
  };
  auto junk = make_link();
  auto clean = make_link();
  ASSERT_FALSE(HasFailure());
  enum class Kind {
    kBridge,
    kIdentity,   // Refused on identity.
    kStructure,  // The bridge's identity; refused on structure.
  };
  struct Frame {
    uint64_t sequence;
    Command command;
    Kind kind;
  };
  std::mt19937_64 random{0x5ec3};  // Fixed: a failing batch reproduces.
  uint64_t next_sequence = 1;
  int judged = 0;
  for (int batch = 0; judged < 200 && batch < 400; ++batch) {
    now_us += 5000;
    const bool enabled = random() % 8 != 0;
    const auto valid = Request(clean->gateway);
    ASSERT_EQ(valid, Request(junk->gateway)) << "batch " << batch;
    const uint64_t timeout_us = clean->gateway.config().command_timeout_us;
    std::vector<Frame> frames;
    const int valid_count = static_cast<int>(random() % 4);
    const int structure_count = static_cast<int>(random() % 3);
    const int junk_count = static_cast<int>(random() % 4);
    // The bridge's and the structure-refused frames take consecutive
    // sequences in a random order, so either may be the newer.
    std::vector<Kind> kinds(static_cast<std::size_t>(valid_count),
                            Kind::kBridge);
    kinds.insert(kinds.end(), static_cast<std::size_t>(structure_count),
                 Kind::kStructure);
    std::shuffle(kinds.begin(), kinds.end(), random);
    uint64_t newest_structure = 0;
    for (int i = 0; i < static_cast<int>(kinds.size()); ++i) {
      Frame frame{next_sequence++, valid, kinds[static_cast<std::size_t>(i)]};
      auto& c = frame.command;
      if (frame.kind == Kind::kBridge) {
        c.motors[0].demand = 0.001 * (1 + ((batch * 4) + i) % 1000);
      } else {
        newest_structure = frame.sequence;
        c.motors[0].demand = -0.25;
        switch (random() % 3) {
          case 0:
            c.motors[0].id = 65535;
            break;
          case 1:
            c.motors[0].id = c.motors[1].id;
            break;
          default:
            c.digital_output_count = 1;
            c.digital_outputs[0] = {65535, true};
            break;
        }
      }
      frames.push_back(frame);
    }
    for (int i = 0; i < junk_count; ++i) {
      Frame frame{0, valid, Kind::kIdentity};
      auto& c = frame.command;
      c.motors[0].demand = -0.5;
      switch (random() % 7) {
        case 0:
          c.boot_id += 1 + random() % 1000;
          break;
        case 1:
          c.config_id ^= 1 + random() % 1000;
          break;
        case 2:
          // Past any epoch the tick itself can start (an enable edge).
          c.epoch += 1000 + random() % 1000;
          break;
        case 3:
          c.epoch = c.epoch > 0 ? c.epoch - 1 : c.epoch + 1;
          break;
        case 4:
          c.count = static_cast<uint16_t>(c.count - 1);
          break;
        case 5:
          // Newer than the State the tick publishes at now_us.
          c.observed_time_us = now_us + 1 + random() % 1000;
          break;
        default:
          c.observed_time_us = now_us - timeout_us;
          break;
      }
      switch (random() % 3) {
        case 0:
          frame.sequence = std::numeric_limits<uint64_t>::max();
          break;
        case 1:
          frame.sequence = next_sequence + random() % 1000;
          break;
        default:
          frame.sequence = random();
          break;
      }
      frames.push_back(frame);
    }
    std::shuffle(frames.begin(), frames.end(), random);
    // What the highest-sequence rule alone picks (the first received of
    // equal sequences): a refused frame it picks is still counted.
    const Frame* picked = nullptr;
    for (const auto& frame : frames) {
      if (picked == nullptr || frame.sequence > picked->sequence)
        picked = &frame;
    }
    const auto send = [&](Link& link, const Frame& frame) {
      std::array<uint8_t, kMaxCommandSize> bytes{};
      const auto size = Encode(frame.command, bytes);
      ASSERT_GT(size, 0u);
      link.companion.set_next_send_sequence(frame.sequence);
      ASSERT_EQ(link.companion.SendFrame(protocol::FrameType::kHardwareCommand,
                                         protocol::kFlagNone, now_us,
                                         bytes.data(), size),
                protocol::UdpStatus::kOk);
    };
    const auto received = [](const Link& link) {
      return link.endpoint.udp_stats().received_frames;
    };
    const uint64_t junk_received = received(*junk);
    const uint64_t clean_received = received(*clean);
    const uint64_t junk_rejected =
        junk->gateway.snapshot().counters.rejected_command_count;
    const uint64_t clean_rejected =
        clean->gateway.snapshot().counters.rejected_command_count;
    // What the twin receives: the bridge's frames a structure-refused frame
    // of this batch has not displaced.
    const auto to_clean = [&](const Frame& frame) {
      return frame.kind == Kind::kBridge && frame.sequence > newest_structure;
    };
    const auto clean_count = static_cast<uint64_t>(
        std::count_if(frames.begin(), frames.end(), to_clean));
    for (const auto& frame : frames) {
      send(*junk, frame);
      if (to_clean(frame)) send(*clean, frame);
    }
    ASSERT_FALSE(HasFailure());
    EXPECT_EQ(junk->endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    EXPECT_EQ(clean->endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    for (Link* link : {junk.get(), clean.get()}) {
      protocol::DecodedFrame state;
      while (link->companion.TryReceive(&state) !=
             protocol::UdpStatus::kWouldBlock) {
      }
    }
    if (received(*junk) - junk_received != frames.size() ||
        received(*clean) - clean_received != clean_count) {
      // A batch split across ticks proves nothing, and the twins have now
      // drained different frames: start both over.
      junk = make_link();
      clean = make_link();
      continue;
    }
    ++judged;
    EXPECT_EQ(junk->backend.applied, clean->backend.applied)
        << "batch " << batch;
    EXPECT_EQ(junk->backend.last_requests, clean->backend.last_requests)
        << "batch " << batch;
    const auto junk_state = junk->gateway.snapshot();
    const auto clean_state = clean->gateway.snapshot();
    EXPECT_EQ(junk_state.last_command_sequence,
              clean_state.last_command_sequence)
        << "batch " << batch;
    EXPECT_EQ(junk_state.epoch, clean_state.epoch) << "batch " << batch;
    EXPECT_EQ(junk_state.flags & kCommandActive,
              clean_state.flags & kCommandActive)
        << "batch " << batch;
    EXPECT_EQ(junk->endpoint.drained().accepted,
              clean->endpoint.drained().accepted)
        << "batch " << batch;
    // Every command here drives, so each one shown to Accept and refused is
    // counted: the frame the highest sequence picks when it fails the
    // identity check (refused on identity, or the bridge's own identity when
    // this tick began a new epoch), and then the newest that passes it, if
    // Accept refuses that one.
    const bool bridge_identity = valid.epoch == clean_state.epoch;
    const uint64_t clean_counted =
        clean_state.counters.rejected_command_count - clean_rejected;
    EXPECT_EQ(clean_counted,
              clean_count > 0 && !clean->endpoint.drained().accepted ? 1u : 0u)
        << "batch " << batch;
    const bool picked_fails_identity =
        picked != nullptr &&
        (picked->kind == Kind::kIdentity || !bridge_identity);
    const bool newest_refused = bridge_identity &&
                                valid_count + structure_count > 0 &&
                                !junk->endpoint.drained().accepted;
    const uint64_t junk_counted =
        (picked_fails_identity ? 1 : 0) + (newest_refused ? 1 : 0);
    EXPECT_EQ(junk_state.counters.rejected_command_count - junk_rejected,
              junk_counted)
        << "batch " << batch;
    if (HasFailure()) return;
  }
  EXPECT_EQ(judged, 200);
}

// The RoboRIO's latency line ages each drained command's observation on the
// RoboRIO's own clock, accepted and refused apart, so the endpoint reports
// the command a Tick handed the gateway (the newest it drained that passes
// the identity checks, else the newest it drained), what it observed and
// whether the gateway took it; a Tick that decoded none reports none.
// REQ-RT-25
TEST(Endpoint, ReportsTheCommandHandedToTheGatewayAndWhetherItWasAccepted) {
  SimBackend backend;
  Gateway gateway{backend, 3013};
  ASSERT_TRUE(gateway.Reconfigure(SwerveConfig(true)));
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  ASSERT_EQ(endpoint.Tick(5000, true), protocol::UdpStatus::kOk);
  EXPECT_FALSE(endpoint.drained().present);
  auto command = Request(gateway);
  ASSERT_EQ(command.observed_time_us, 5000u);
  const auto send = [&](uint64_t observed_time_us) {
    command.observed_time_us = observed_time_us;
    std::array<uint8_t, kMaxCommandSize> bytes{};
    const auto size = Encode(command, bytes);
    ASSERT_GT(size, 0u);
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareCommand,
                                  protocol::kFlagNone, observed_time_us,
                                  bytes.data(), size),
              protocol::UdpStatus::kOk);
  };
  // Ticks at `now_us` until a Tick decodes a command.
  const auto drain = [&](uint64_t now_us, bool enabled) {
    return Eventually([&] {
      EXPECT_EQ(endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
      return endpoint.drained().present;
    });
  };

  // Observed at 5000, drained by the tick at 10000 and taken.
  send(5000);
  ASSERT_TRUE(drain(10000, true));
  EXPECT_TRUE(endpoint.drained().accepted);
  EXPECT_EQ(endpoint.drained().observed_time_us, 5000u);
  EXPECT_EQ(gateway.snapshot().last_command_sequence, 1u);
  // Nothing sent, nothing decoded.
  ASSERT_EQ(endpoint.Tick(15000, true), protocol::UdpStatus::kOk);
  EXPECT_FALSE(endpoint.drained().present);

  // Disabled, the gateway refuses it; the endpoint still reports it.
  send(15000);
  ASSERT_TRUE(drain(20000, false));
  EXPECT_FALSE(endpoint.drained().accepted);
  EXPECT_EQ(endpoint.drained().observed_time_us, 15000u);

  // Of a backlog drained by one tick, the newest is reported. Each command's
  // observation is 30000 plus its sequence, so the report names the command.
  ASSERT_EQ(endpoint.Tick(40000, true), protocol::UdpStatus::kOk);
  command = Request(gateway);
  const auto send_backlog = [&] {
    for (int i = 0; i < 5; ++i) send(30000 + companion.next_send_sequence());
  };
  send_backlog();
  ASSERT_TRUE(Eventually([&] {
    const auto sequence_before = gateway.snapshot().last_command_sequence;
    EXPECT_EQ(endpoint.Tick(40000, true), protocol::UdpStatus::kOk);
    const auto sequence = gateway.snapshot().last_command_sequence;
    if (endpoint.drained().present) {
      EXPECT_TRUE(endpoint.drained().accepted) << "sequence " << sequence;
      EXPECT_EQ(endpoint.drained().observed_time_us, 30000 + sequence);
    }
    if (sequence - sequence_before >= 2) return true;
    if (sequence == companion.next_send_sequence() - 1) send_backlog();
    return HasFailure();
  }));
}

// A command frame whose payload does not decode (here one trailing byte) is a
// refused command: it counts in rejected_command_count, reaches no device
// and leaves the command in force to its own expiry.
// REQ-SAFE-17
TEST(Endpoint, CountsACommandWhosePayloadDoesNotDecode) {
  FakeBackend backend;
  Gateway gateway{backend, 3015};
  ASSERT_TRUE(gateway.Reconfigure(SwerveConfig(true)));
  gateway.Tick(1000, true);
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto send = [&](const Command& command, bool trailing_byte) {
    std::array<uint8_t, kMaxCommandSize + 1> bytes{};
    auto size = Encode(command, std::span{bytes}.first(kMaxCommandSize));
    ASSERT_GT(size, 0u);
    if (trailing_byte) ++size;
    ASSERT_EQ(
        companion.SendFrame(protocol::FrameType::kHardwareCommand,
                            protocol::kFlagNone, 1000, bytes.data(), size),
        protocol::UdpStatus::kOk);
  };
  // Ticks until the endpoint has received one more frame.
  const auto deliver = [&] {
    const uint64_t received = endpoint.udp_stats().received_frames;
    return Eventually([&] {
      EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
      return endpoint.udp_stats().received_frames > received;
    });
  };
  const auto command = Request(gateway);
  send(command, false);
  ASSERT_TRUE(deliver());
  ASSERT_TRUE(endpoint.drained().accepted);
  const auto accepted = gateway.snapshot();
  ASSERT_TRUE(accepted.flags & kCommandActive);
  const int applied = backend.applied;

  send(command, true);
  ASSERT_TRUE(deliver());
  EXPECT_FALSE(endpoint.drained().present);
  const auto state = gateway.snapshot();
  EXPECT_EQ(state.counters.rejected_command_count,
            accepted.counters.rejected_command_count + 1);
  EXPECT_EQ(state.last_command_sequence, accepted.last_command_sequence);
  EXPECT_TRUE(state.flags & kCommandActive);
  EXPECT_EQ(backend.applied, applied);
}

// Of one tick's command frames only the highest sequence is judged: an
// undecodable frame drained with a decoded command of a higher or equal
// sequence is superseded and not counted, one of a higher sequence is,
// whichever of the two arrived first; the decoded command is applied either
// way.
// REQ-SAFE-17
TEST(Endpoint, CountsAnUndecodableCommandWhateverItsArrivalOrder) {
  FakeBackend backend;
  Gateway gateway{backend, 3017};
  ASSERT_TRUE(gateway.Reconfigure(SwerveConfig(true)));
  gateway.Tick(1000, true);
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  const auto send = [&](uint64_t sequence, bool undecodable) {
    std::array<uint8_t, kMaxCommandSize + 1> bytes{};
    auto size =
        Encode(Request(gateway), std::span{bytes}.first(kMaxCommandSize));
    EXPECT_GT(size, 0u);
    if (undecodable) ++size;  // One trailing byte: Decode refuses it.
    companion.set_next_send_sequence(sequence);
    EXPECT_EQ(
        companion.SendFrame(protocol::FrameType::kHardwareCommand,
                            protocol::kFlagNone, 1000, bytes.data(), size),
        protocol::UdpStatus::kOk);
  };
  uint64_t next = 10;
  for (const int offset : {-1, 0, 1}) {
    for (const bool undecodable_first : {true, false}) {
      const uint64_t expected = offset > 0 ? 1 : 0;
      // Only a tick that drained both frames judges; a pair split across
      // ticks is drained and sent again with fresh sequences.
      ASSERT_TRUE(Eventually([&] {
        const uint64_t good = next;
        const uint64_t bad = good + offset;
        next += 3;
        const uint64_t received = endpoint.udp_stats().received_frames;
        const uint64_t rejected =
            gateway.snapshot().counters.rejected_command_count;
        if (undecodable_first) send(bad, true);
        send(good, false);
        if (!undecodable_first) send(bad, true);
        EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
        if (endpoint.udp_stats().received_frames - received != 2) {
          EXPECT_TRUE(Eventually([&] {
            EXPECT_EQ(endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
            return endpoint.udp_stats().received_frames - received >= 2;
          }));
          return HasFailure();
        }
        const auto state = gateway.snapshot();
        EXPECT_EQ(state.counters.rejected_command_count - rejected, expected)
            << "offset " << offset << ", undecodable first "
            << undecodable_first;
        EXPECT_EQ(state.last_command_sequence, good);
        EXPECT_TRUE(endpoint.drained().accepted);
        return true;
      }));
    }
  }
}

// Of one tick's commands, the newest that passes the identity checks is the
// tick's command even when Gateway::Accept then refuses its structure (a
// motor, digital output or PWM output that is not the configuration's): an
// older valid command drained with it was already replaced by the bridge, so
// it is never applied in its place, whichever arrived first. The refused one
// is counted once, nothing is applied, and the command in force before the
// tick keeps driving, its sequence the one the State echoes, until its own
// expiry. An older malformed command drained with a newer valid one is
// superseded: the valid one is applied and nothing is counted.
// REQ-SAFE-17
TEST(Endpoint, NewestCommandFailingStructureDisplacesAnOlderValidOne) {
  auto config = SwerveConfig(true);
  config.digital_outputs.push_back({40, "solenoid", 1});
  config.pwm_outputs.push_back({41, "servo", 0});
  FakeBackend backend;
  Gateway gateway{backend, 3018};
  ASSERT_TRUE(gateway.Reconfigure(config));
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));
  uint64_t now_us = 1000;
  // Ticks `step_us` later and returns the State that tick sent.
  const auto tick = [&](uint64_t step_us = 1000) {
    now_us += step_us;
    return TickForState(endpoint, companion, now_us, true);
  };
  ASSERT_TRUE(tick());
  // A command the gateway takes, its first motor's demand naming it.
  const auto valid = [&](double demand) {
    auto c = Request(gateway);
    c.motors[0].demand = demand;
    c.digital_output_count = 1;
    c.digital_outputs[0] = {40, false};
    c.pwm_output_count = 1;
    c.pwm_outputs[0] = {41, PwmMode::kOff, 0.0};
    return c;
  };
  const auto send = [&](uint64_t sequence, const Command& c) {
    std::array<uint8_t, kMaxCommandSize> bytes{};
    const auto size = Encode(c, bytes);
    EXPECT_GT(size, 0u);
    companion.set_next_send_sequence(sequence);
    EXPECT_EQ(
        companion.SendFrame(protocol::FrameType::kHardwareCommand,
                            protocol::kFlagNone, now_us, bytes.data(), size),
        protocol::UdpStatus::kOk);
  };
  constexpr double kPrior = 0.25, kGood = 0.5, kBad = 0.75;
  uint64_t next = 1;
  // Puts a fresh valid command in force: the one a refused command must not
  // stop.
  const auto apply_prior = [&] {
    const uint64_t prior = next++;
    send(prior, valid(kPrior));
    return Eventually([&] {
      EXPECT_TRUE(tick());
      return gateway.snapshot().last_command_sequence == prior;
    });
  };
  // Every structure error Accept refuses in a command that decodes and passes
  // the identity checks (a bad slot or mode does not decode; a motor count is
  // identity).
  struct Malformation {
    const char* name;
    void (*apply)(Command&);
  };
  const std::array<Malformation, 6> malformations{{
      {"unknown motor id", [](Command& c) { c.motors[0].id = 65535; }},
      {"motor id out of order",
       [](Command& c) { c.motors[0].id = c.motors[1].id; }},
      {"digital output count", [](Command& c) { c.digital_output_count = 0; }},
      {"digital output id", [](Command& c) { c.digital_outputs[0].id = 42; }},
      {"PWM output count", [](Command& c) { c.pwm_output_count = 0; }},
      {"PWM output id", [](Command& c) { c.pwm_outputs[0].id = 42; }},
  }};
  for (const auto& malformation : malformations) {
    for (const bool bad_newest : {true, false}) {
      for (const bool bad_first : {true, false}) {
        SCOPED_TRACE(::testing::Message()
                     << malformation.name << ", malformed newest " << bad_newest
                     << ", malformed first " << bad_first);
        // Only a tick that drained both frames judges; a pair split across
        // ticks is drained and sent again with fresh sequences.
        ASSERT_TRUE(Eventually([&] {
          if (!apply_prior()) {
            ADD_FAILURE() << "no valid command was applied";
            return true;
          }
          const uint64_t prior = next - 1;
          const uint64_t good = bad_newest ? next : next + 1;
          const uint64_t bad = bad_newest ? next + 1 : next;
          next += 2;
          auto malformed = valid(kBad);
          malformation.apply(malformed);
          const int applied = backend.applied;
          const uint64_t rejected =
              gateway.snapshot().counters.rejected_command_count;
          const uint64_t received = endpoint.udp_stats().received_frames;
          if (bad_first) send(bad, malformed);
          send(good, valid(kGood));
          if (!bad_first) send(bad, malformed);
          const auto state = tick();
          if (endpoint.udp_stats().received_frames - received != 2) {
            EXPECT_TRUE(Eventually([&] {
              EXPECT_TRUE(tick());
              return endpoint.udp_stats().received_frames - received >= 2;
            }));
            return HasFailure();
          }
          if (!state) {
            ADD_FAILURE() << "no State from the judged tick";
            return true;
          }
          EXPECT_TRUE(state->flags & kCommandActive);
          EXPECT_TRUE(endpoint.drained().present);
          EXPECT_FALSE(backend.last_requests.empty());
          if (bad_newest) {
            // Nothing applied: the prior command still drives.
            EXPECT_EQ(backend.applied, applied);
            EXPECT_EQ(state->last_command_sequence, prior);
            EXPECT_EQ(state->counters.rejected_command_count, rejected + 1);
            EXPECT_FALSE(endpoint.drained().accepted);
            if (!backend.last_requests.empty()) {
              EXPECT_DOUBLE_EQ(backend.last_requests[0].demand, kPrior);
            }
          } else {
            EXPECT_EQ(backend.applied, applied + 1);
            EXPECT_EQ(state->last_command_sequence, good);
            EXPECT_EQ(state->counters.rejected_command_count, rejected);
            EXPECT_TRUE(endpoint.drained().accepted);
            if (!backend.last_requests.empty()) {
              EXPECT_DOUBLE_EQ(backend.last_requests[0].demand, kGood);
            }
          }
          return true;
        }));
      }
    }
  }

  // Across two ticks: a malformed command arriving alone after the one in
  // force is refused and counted, and the one in force drives to its own
  // expiry, then the gateway goes neutral.
  ASSERT_TRUE(apply_prior());
  const uint64_t prior = next - 1;
  const int applied = backend.applied;
  const int neutrals = backend.neutral;
  const uint64_t rejected = gateway.snapshot().counters.rejected_command_count;
  auto malformed = valid(kBad);
  malformations[0].apply(malformed);
  const uint64_t received = endpoint.udp_stats().received_frames;
  send(next++, malformed);
  std::optional<State> state;
  ASSERT_TRUE(Eventually([&] {
    state = tick();
    return !state || endpoint.udp_stats().received_frames > received;
  }));
  ASSERT_TRUE(state);
  EXPECT_FALSE(endpoint.drained().accepted);
  EXPECT_EQ(state->counters.rejected_command_count, rejected + 1);
  EXPECT_EQ(state->last_command_sequence, prior);
  EXPECT_TRUE(state->flags & kCommandActive);
  EXPECT_EQ(backend.applied, applied);
  EXPECT_EQ(backend.neutral, neutrals);
  const uint64_t expiry_us = gateway.command_expiry_us();
  ASSERT_GT(expiry_us, now_us + 1);
  state = tick(expiry_us - 1 - now_us);
  ASSERT_TRUE(state);
  EXPECT_TRUE(state->flags & kCommandActive);
  EXPECT_EQ(backend.neutral, neutrals);
  state = tick(1);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->flags & kCommandActive);
  EXPECT_GT(backend.neutral, neutrals);
}

// Encode(state, buffer_) returns 0 when a State cannot be encoded (e.g. an
// unknown GatewayProgram). Endpoint::Tick must not transmit a 0-byte
// kHardwareState frame on the wire, and must keep sending normally once the
// State is encodable again.
// REQ-CONTRACT-02, REQ-CONTRACT-30
TEST(Endpoint, DoesNotSendZeroByteStateFrameWhenEncodeReturnsZero) {
  SimBackend backend;
  Gateway gateway{backend, 3014};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  // NOLINTNEXTLINE(clang-analyzer-optin.core.EnumCastOutOfRange)
  const auto invalid_program = static_cast<GatewayProgram>(
      static_cast<uint8_t>(kLastGatewayProgram) + 1);
  gateway.SetBuild({0, invalid_program, false});
  std::array<uint8_t, kMaxStateSize> scratch{};
  ASSERT_EQ(Encode(gateway.snapshot(), scratch), 0u);

  const uint64_t sent_before = endpoint.udp_stats().sent_frames;
  EXPECT_EQ(endpoint.Tick(1000, false), protocol::UdpStatus::kInvalidArgument);
  EXPECT_EQ(endpoint.udp_stats().sent_frames, sent_before);

  gateway.SetBuild({0, GatewayProgram::kSimGateway, false});
  ASSERT_EQ(endpoint.Tick(2000, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.udp_stats().sent_frames, sent_before + 1);

  protocol::DecodedFrame frame;
  ASSERT_EQ(companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
  EXPECT_GT(frame.payload_size, 0u);
  State state;
  ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
  EXPECT_EQ(state.sample_time_us, 2000u);
}

int pending_endpoint_recv_error = 0;
int TakeEndpointRecvError() {
  return std::exchange(pending_endpoint_recv_error, 0);
}

// Endpoint::Tick() surfaces permanent receive errors (ENETUNREACH, EBADF) via
// last_receive_status()/last_receive_error()/receive_needs_reopen() while
// ignoring transient ECONNREFUSED and continuing to drain frames.
// REQ-RT-22
TEST(Endpoint, SurfacesPermanentReceiveErrorsWhileIgnoringTransientErrors) {
  SimBackend backend;
  Gateway gateway{backend, 3015};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  // 1. Transient ECONNREFUSED: Tick records it with receive_needs_reopen()
  // false and continues draining subsequent queued frames.
  endpoint.SetReceiveErrorSeam(&TakeEndpointRecvError);
  ASSERT_EQ(companion.SendFrame(protocol::FrameType::kClockProbe, 0, 5000,
                                nullptr, 0),
            protocol::UdpStatus::kOk);
  pending_endpoint_recv_error = ECONNREFUSED;
  ASSERT_EQ(endpoint.Tick(1000, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.last_receive_status(), protocol::UdpStatus::kSocketError);
  EXPECT_EQ(endpoint.last_receive_error(), ECONNREFUSED);
  EXPECT_FALSE(endpoint.receive_needs_reopen());
  // Ensure the queued probe was still received (on this tick or the next once
  // loopback delivers it).
  uint64_t now_us = 2000;
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
    now_us += 1000;
    return endpoint.peer_contact().frame_us != 0;
  }));
  EXPECT_EQ(endpoint.last_receive_status(), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.last_receive_error(), 0);
  EXPECT_FALSE(endpoint.receive_needs_reopen());

  // 2. Permanent ENETUNREACH: Tick breaks out of the receive loop and surfaces
  // receive_needs_reopen() == true.
  pending_endpoint_recv_error = ENETUNREACH;
  ASSERT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.last_receive_status(), protocol::UdpStatus::kSocketError);
  EXPECT_EQ(endpoint.last_receive_error(), ENETUNREACH);
  EXPECT_TRUE(endpoint.receive_needs_reopen());
  now_us += 1000;

  // 3. Real EBADF from the OS socket (no seam): closing the underlying fd
  // causes TryReceive() to fail with EBADF; Close() + Reopen() restores it.
  endpoint.SetReceiveErrorSeam(nullptr);
  const int endpoint_fd = companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0);
  ASSERT_EQ(::close(endpoint_fd), 0);
  EXPECT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kSocketError);
  EXPECT_EQ(endpoint.last_receive_status(), protocol::UdpStatus::kSocketError);
  EXPECT_EQ(endpoint.last_receive_error(), EBADF);
  EXPECT_TRUE(endpoint.receive_needs_reopen());

  endpoint.Close();
  ASSERT_EQ(endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(companion.Reconnect());
  now_us += 1000;
  ASSERT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.last_receive_status(), protocol::UdpStatus::kOk);
  EXPECT_EQ(endpoint.last_receive_error(), 0);
  EXPECT_FALSE(endpoint.receive_needs_reopen());
}

// A transfer whose serialized payload and CRC are valid but whose
// ConfigChunkHeader::config_id does not match TryConfigurationId(parsed) must
// be rejected before Gateway::BeginReconfigure is called, keeping the active
// configuration untouched and stamping the rejected hdr.config_id on the ACK.
// REQ-SAFE-21, REQ-CONTRACT-05
TEST(Endpoint, MismatchedHeaderConfigIdRefusalPreservesActiveConfig) {
  FakeBackend backend;
  Gateway gateway{backend, 3016};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  const auto active = SwerveConfig(true);
  const auto accepted = PushConfig(endpoint, gateway, companion, active, false);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);
  ASSERT_EQ(accepted->config_id, ConfigurationId(active));
  const int configures_before = backend.configure_calls;

  auto other = active;
  other.motors[0].slots[0].p = 7.5;
  const uint64_t other_id = ConfigurationId(other);
  ASSERT_NE(other_id, ConfigurationId(active));
  const uint64_t wrong_id = other_id ^ 0x55AAULL;
  ASSERT_NE(wrong_id, 0u);
  ASSERT_NE(wrong_id, other_id);

  auto chunks = CreateConfigChunks(other, 200);
  ASSERT_GT(chunks.size(), 1u);
  for (auto& ch : chunks) {
    ConfigChunkHeader hdr = DecodeConfigChunkHeader(ch.data());
    hdr.config_id = wrong_id;
    EncodeConfigChunkHeader(hdr, ch.data());
  }
  for (const auto& ch : chunks) {
    ASSERT_EQ(
        companion.SendFrame(protocol::FrameType::kHardwareConfig,
                            protocol::kFlagNone, 3000, ch.data(), ch.size()),
        protocol::UdpStatus::kOk);
  }

  std::optional<ConfigAckPayload> ack;
  uint64_t now_us = 4000;
  ASSERT_TRUE(Eventually([&] {
    endpoint.Tick(now_us, false);
    now_us += 1000;
    protocol::DecodedFrame frame;
    while (!ack && companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type != protocol::FrameType::kHardwareConfigAck)
        continue;
      ack.emplace();
      EXPECT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, *ack));
    }
    return ack.has_value();
  }));
  EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
  EXPECT_EQ(ack->config_id, wrong_id);
  EXPECT_NE(ack->reason[0], '\0');

  // The gateway never replaced its active config or touched the backend.
  EXPECT_EQ(backend.configure_calls, configures_before);
  EXPECT_EQ(gateway.config(), active);
  const auto state = TickForState(endpoint, companion, now_us, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, ConfigurationId(active));
  EXPECT_TRUE(state->flags & kConfigured);
  EXPECT_TRUE(gateway.Accept(Request(gateway), 1, now_us));
}

// Every config refusal ACK (CRC mismatch, malformed payload, inconsistent
// chunk metadata, ceiling exceeded, mismatched hdr.config_id) carries the
// rejected transfer's nonzero hdr.config_id so HardwareNode matches it instead
// of dropping ACKs with config_id == 0 and retrying at 50 ms forever.
// REQ-CONTRACT-04, REQ-OPS-20
TEST(Endpoint, RefusalAcksCarryTransferConfigId) {
  FakeBackend backend;
  Gateway gateway{backend, 3017};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  uint64_t now_us = 1000;
  const auto send_and_await_ack =
      [&](const std::vector<std::vector<uint8_t>>& chunks) {
        for (const auto& ch : chunks) {
          EXPECT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                        protocol::kFlagNone, now_us, ch.data(),
                                        ch.size()),
                    protocol::UdpStatus::kOk);
        }
        std::optional<ConfigAckPayload> ack;
        EXPECT_TRUE(Eventually([&] {
          endpoint.Tick(now_us, false);
          now_us += 1000;
          protocol::DecodedFrame frame;
          while (!ack &&
                 companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
            if (frame.header.type != protocol::FrameType::kHardwareConfigAck)
              continue;
            ack.emplace();
            EXPECT_TRUE(
                DecodeConfigAck({frame.payload, frame.payload_size}, *ack));
          }
          return ack.has_value();
        }));
        return ack;
      };

  const auto base = SwerveConfig(true);
  const uint64_t base_id = ConfigurationId(base);

  // 1. kInvalidCrc
  {
    SCOPED_TRACE("kInvalidCrc");
    auto chunks = CreateConfigChunks(base, 200);
    chunks.front().back() ^= 0xFF;
    const auto ack = send_and_await_ack(chunks);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kInvalidCrc);
    EXPECT_EQ(ack->config_id, base_id);
  }

  // 2. kMalformed (undeserializable bytes with valid CRC)
  {
    SCOPED_TRACE("kMalformed_deserialize");
    constexpr uint64_t kMalformedId = 0x1122334455667788ULL;
    const std::array<uint8_t, 8> garbage{9, 8, 7, 6, 5, 4, 3, 2};
    std::vector<uint8_t> chunk(sizeof(ConfigChunkHeader) + garbage.size());
    ConfigChunkHeader hdr{};
    hdr.config_id = kMalformedId;
    hdr.total_crc32 = ComputeCrc32(garbage);
    hdr.total_bytes = static_cast<uint32_t>(garbage.size());
    hdr.chunk_index = 0;
    hdr.chunk_count = 1;
    hdr.chunk_bytes = static_cast<uint32_t>(garbage.size());
    EncodeConfigChunkHeader(hdr, chunk.data());
    std::memcpy(chunk.data() + sizeof(ConfigChunkHeader), garbage.data(),
                garbage.size());
    const auto ack = send_and_await_ack({chunk});
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, kMalformedId);
  }

  // 3. kMalformed (inconsistent chunk metadata mid-transfer)
  {
    SCOPED_TRACE("kMalformed_inconsistent_metadata");
    auto chunks = CreateConfigChunks(base, 200);
    ASSERT_GT(chunks.size(), 2u);
    auto bad_second = chunks[1];
    ConfigChunkHeader hdr = DecodeConfigChunkHeader(bad_second.data());
    ++hdr.total_bytes;
    EncodeConfigChunkHeader(hdr, bad_second.data());
    const auto ack = send_and_await_ack({chunks[0], bad_second});
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, base_id);
  }

  // 4. kCeilingExceeded
  {
    SCOPED_TRACE("kCeilingExceeded");
    auto ceiling = base;
    ceiling.motors[0].stator_limit_a = 150.0;
    const uint64_t ceiling_id = ConfigurationId(ceiling);
    const auto ack = send_and_await_ack(CreateConfigChunks(ceiling, 200));
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kCeilingExceeded);
    EXPECT_EQ(ack->config_id, ceiling_id);
  }

  // 5. kMalformed (mismatched hdr.config_id)
  {
    SCOPED_TRACE("kMalformed_id_mismatch");
    constexpr uint64_t kWrongId = 0xDEADBEEF12345678ULL;
    auto chunks = CreateConfigChunks(base, 200);
    for (auto& ch : chunks) {
      ConfigChunkHeader hdr = DecodeConfigChunkHeader(ch.data());
      hdr.config_id = kWrongId;
      EncodeConfigChunkHeader(hdr, ch.data());
    }
    const auto ack = send_and_await_ack(chunks);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, kWrongId);
  }

  // 6. Recovery: a valid push still succeeds cleanly afterward.
  {
    SCOPED_TRACE("recovery");
    const auto ack = send_and_await_ack(CreateConfigChunks(base, 200));
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
    EXPECT_EQ(ack->config_id, base_id);
  }
}

// REQ-RT-13: Endpoint::Tick emits exactly one kHardwareState frame per gateway
// tick across unconfigured-disabled, configured-disabled, enabled, and
// disabled-again operation.
TEST(Endpoint, EmitsExactlyOneStatePerTickWhileDisabledAndEnabled) {
  SimBackend backend;
  Gateway gateway{backend, 3018};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  constexpr uint64_t kPeriodUs = 5'000;
  uint64_t now_us = 10'000;
  uint64_t next_expected_seq = 0;

  const auto check_phase = [&](const char* label, std::size_t count,
                               bool enabled, bool configured) {
    SCOPED_TRACE(label);
    const uint64_t sent_before = endpoint.udp_stats().sent_frames;
    std::vector<uint64_t> expected_times;
    expected_times.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      now_us += kPeriodUs;
      expected_times.push_back(now_us);
      ASSERT_EQ(endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    }
    EXPECT_EQ(endpoint.udp_stats().sent_frames - sent_before, count);

    // Trailing DriverStation sentinel bounds the batch in loopback order so a
    // dropped State fails immediately instead of waiting on a hang deadline.
    const uint64_t sentinel_us = now_us + 1;
    const std::array<uint8_t, 1> sentinel{0x5A};
    ASSERT_EQ(endpoint.SendFrame(protocol::FrameType::kDriverStation,
                                 sentinel_us, sentinel.data(), sentinel.size()),
              protocol::UdpStatus::kOk);

    std::vector<State> states;
    std::vector<uint64_t> sequences;
    uint64_t sentinel_seq = 0;
    protocol::DecodedFrame frame;
    while (companion.Receive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type == protocol::FrameType::kDriverStation &&
          frame.header.monotonic_time_us == sentinel_us) {
        sentinel_seq = frame.header.sequence;
        break;
      }
      ASSERT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
      State state{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
      states.push_back(state);
      sequences.push_back(frame.header.sequence);
    }
    ASSERT_NE(sentinel_seq, 0u);
    ASSERT_EQ(states.size(), count);
    for (std::size_t i = 0; i < count; ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(states[i].sample_time_us, expected_times[i]);
      EXPECT_EQ((states[i].flags & kEnabled) != 0, enabled);
      EXPECT_EQ((states[i].flags & kConfigured) != 0, configured);
      if (next_expected_seq != 0) {
        EXPECT_EQ(sequences[i], next_expected_seq + i);
      } else if (i > 0) {
        EXPECT_EQ(sequences[i], sequences[i - 1] + 1);
      }
    }
    next_expected_seq = sentinel_seq + 1;
  };

  check_phase("unconfigured disabled", 4, /*enabled=*/false,
              /*configured=*/false);
  ASSERT_TRUE(gateway.Reconfigure(SwerveConfig(true)));
  check_phase("configured disabled", 8, /*enabled=*/false, /*configured=*/true);
  check_phase("configured enabled", 8, /*enabled=*/true, /*configured=*/true);
  check_phase("disabled again", 4, /*enabled=*/false, /*configured=*/true);
}

int g_ack_send_error = 0;
int g_state_send_error = 0;
int g_state_send_attempts = 0;
int EndpointSendErrorSeam(protocol::FrameType type) {
  if (type == protocol::FrameType::kHardwareConfigAck) {
    return g_ack_send_error;
  }
  if (type == protocol::FrameType::kHardwareState) {
    ++g_state_send_attempts;
    return g_state_send_error;
  }
  return 0;
}

// A kSocketError from SendAck must never be masked behind a later kWouldBlock
// State send, and a permanent SendAck error (SendErrorNeedsNewSocket, e.g.
// ENETUNREACH) must skip sending State so its fatal status and errno reach
// SocketRetry intact.
// REQ-CONTRACT-04, REQ-RT-22
TEST(Endpoint,
     AckSocketErrorIsNotMaskedByStateWouldBlockAndFatalAckSkipsState) {
  FakeBackend backend;
  Gateway gateway{backend, 3018};
  Endpoint endpoint{gateway};
  Companion companion;
  ASSERT_TRUE(companion.Connect(endpoint));

  // Push a valid config so Endpoint queues an ACK and tries to send it.
  const auto cfg = SwerveConfig(true);
  for (const auto& chunk : CreateConfigChunks(cfg)) {
    ASSERT_EQ(companion.SendFrame(protocol::FrameType::kHardwareConfig,
                                  protocol::kFlagNone, 1000, chunk.data(),
                                  chunk.size()),
              protocol::UdpStatus::kOk);
  }

  // 1. Transient SendAck kSocketError (ECONNREFUSED) + State kWouldBlock:
  // State send still runs, but Worse() prioritizes kSocketError over
  // kWouldBlock.
  g_ack_send_error = ECONNREFUSED;
  g_state_send_error = EAGAIN;
  g_state_send_attempts = 0;
  endpoint.SetSendErrorSeam(&EndpointSendErrorSeam);
  uint64_t now_us = 2000;
  ASSERT_TRUE(Eventually([&] {
    const auto status = endpoint.Tick(now_us, false);
    now_us += 1000;
    if (!gateway.configured()) return false;
    EXPECT_EQ(status, protocol::UdpStatus::kSocketError);
    return true;
  }));
  EXPECT_GT(g_state_send_attempts, 0);

  // 2. Permanent SendAck kSocketError (ENETUNREACH, SendErrorNeedsNewSocket)
  // on the queued ACK retry at the start of Tick: skips State send entirely
  // and returns kSocketError (cannot be masked by EAGAIN or overwritten by a
  // transient State send error).
  g_ack_send_error = ENETUNREACH;
  g_state_send_error = EAGAIN;
  g_state_send_attempts = 0;
  EXPECT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kSocketError);
  EXPECT_EQ(g_state_send_attempts, 0);
  now_us += 1000;

  // 3. Once the error clears, the still-queued ACK and State both go out.
  endpoint.SetSendErrorSeam(nullptr);
  ASSERT_EQ(endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  protocol::DecodedFrame frame;
  ASSERT_TRUE(
      companion.Receive(protocol::FrameType::kHardwareConfigAck, &frame));
  ConfigAckPayload ack{};
  ASSERT_TRUE(DecodeConfigAck({frame.payload, frame.payload_size}, ack));
  EXPECT_EQ(ack.status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack.config_id, ConfigurationId(cfg));
}
}  // namespace
}  // namespace talos::hardware
