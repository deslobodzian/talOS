#pragma once

// Loopback UDP companion and Endpoint test rig shared by
// gateway_endpoint_test.cc and gateway_endpoint_commands_test.cc.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "config_wire.h"
#include "endpoint.h"
#include "gateway.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/types.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware::endpoint_test {

inline constexpr uint64_t kDefaultFrameTimeUs = 1'000;

using WaitFn = bool (*)(const std::function<bool()>&);

// Registers the bounded-deadline waiter defined in gateway_endpoint_test.cc.
void SetEndpointWaiter(WaitFn waiter);

// Polls `done` via the registered waiter until it holds or times out.
[[nodiscard]] bool Eventually(const std::function<bool()>& done);

// The bridge's side of an Endpoint's link, on a raw loopback socket.
// Connect() binds an ephemeral port, opens the endpoint toward it from an
// ephemeral port of its own, and learns that port from a frame the endpoint
// sends, so no test binds a fixed port (docs/TESTING.md §6.4). A raw socket,
// since a RuntimeUdpPeer must know its peer's port before it binds, and sends
// only this build's protocol version.
class Companion {
 public:
  Companion() = default;
  ~Companion();
  Companion(const Companion&) = delete;
  Companion& operator=(const Companion&) = delete;

  ::testing::AssertionResult Connect(Endpoint& endpoint);
  int EndpointFd() const;
  ::testing::AssertionResult Reconnect();
  ::testing::AssertionResult MakeDeliverySynchronous();

  protocol::UdpStatus SendFrame(protocol::FrameType type, uint16_t flags,
                                uint64_t monotonic_time_us, const void* payload,
                                std::size_t payload_size,
                                uint16_t version = protocol::kProtocolVersion);

  protocol::UdpStatus TryReceive(protocol::DecodedFrame* out);
  protocol::UdpStatus Receive(protocol::DecodedFrame* out);
  bool Receive(protocol::FrameType type, protocol::DecodedFrame* out);

  uint64_t next_send_sequence() const { return next_send_sequence_; }
  void set_next_send_sequence(uint64_t sequence) {
    next_send_sequence_ = sequence;
  }

 private:
  static ::testing::AssertionResult Failed(const char* step);

  int fd_{-1};
  uint16_t port_{0};
  uint64_t next_send_sequence_{1};
  std::array<uint8_t, protocol::kMaxFrameSize> rx_{};
};

std::optional<State> TickForState(Endpoint& endpoint, Companion& companion,
                                  uint64_t now_us, bool enabled);

template <typename BackendT = gateway_test::FakeBackend>
struct EndpointRig {
  BackendT backend;
  Gateway gateway;
  Endpoint endpoint;
  Companion companion;

  explicit EndpointRig(uint64_t boot_id)
      : gateway(backend, boot_id), endpoint(gateway) {}
  EndpointRig(const Config& config, uint64_t boot_id)
      : gateway(config, backend, boot_id), endpoint(gateway) {}

  ::testing::AssertionResult Connect() { return companion.Connect(endpoint); }
  ::testing::AssertionResult ConnectSynchronous() {
    if (auto r = companion.Connect(endpoint); !r) return r;
    return companion.MakeDeliverySynchronous();
  }
};

void SendChunks(Companion& companion,
                const std::vector<std::vector<uint8_t>>& chunks,
                uint64_t time_us = kDefaultFrameTimeUs,
                bool index_as_flags = false);

void SendCommand(Companion& companion, const Command& command,
                 uint64_t time_us = kDefaultFrameTimeUs,
                 uint16_t flags = protocol::kFlagNone,
                 std::optional<uint64_t> sequence = std::nullopt,
                 uint16_t version = protocol::kProtocolVersion);

std::optional<ConfigAckPayload> ReceiveAck(Companion& companion);

std::optional<ConfigAckPayload> AwaitAck(Endpoint& endpoint,
                                         Companion& companion, uint64_t& now_us,
                                         bool enabled = false);

// Pushes `cfg` and ticks until the endpoint acknowledges it or begins a
// backend configure that has not finished (whose ACK comes later): nullopt.
std::optional<ConfigAckPayload> PushConfig(Endpoint& endpoint,
                                           const Gateway& gateway,
                                           Companion& companion,
                                           const Config& cfg,
                                           bool enabled = false);

void ExpectNoAckUntilState(Companion& companion, uint64_t sample_time_us,
                           const char* message = nullptr);

void StampConfigId(std::vector<std::vector<uint8_t>>& chunks,
                   uint64_t config_id);

}  // namespace talos::hardware::endpoint_test
