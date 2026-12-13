#pragma once

// Shared loopback-UDP helpers for HardwareNode integration tests
// (hardware_node_test.cc, hardware_node_loop_and_socket_test.cc,
// hardware_node_health_and_ordering_test.cc).

#include <gtest/gtest.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "bridge/topics.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/process.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/udp.h"
#include "talOS/protocol/udp_test_helpers.h"

namespace talos::hardware::bridge_test {

// Waits until the bridge's socket is readable, so the next Tick reads what is
// there: a loopback send can complete before the datagram is queued (notably
// on BSD). Readable is not "a datagram is queued": after the bridge sent to a
// port nobody had bound, the connected socket is readable for the pending
// error alone (macOS: POLLIN with FIONREAD 0), and the Tick that reads it
// consumes only the error. A caller waiting for a datagram's effect therefore
// ticks until it sees that effect, or checks QueuedBytes. The 10 s deadline
// only bounds a hang (TESTING.md 6.3).
inline bool DatagramQueued(const HardwareNode& node) {
  pollfd readable{node.udp_fd(), POLLIN, 0};
  return ::poll(&readable, 1, 10'000) == 1 && (readable.revents & POLLIN) != 0;
}

// Bytes of datagrams queued on the bridge's socket (FIONREAD), 0 when none.
inline int QueuedBytes(const HardwareNode& node) {
  int bytes = 0;
  return ::ioctl(node.udp_fd(), FIONREAD, &bytes) == 0 ? bytes : -1;
}

inline bool SendConfigAckFrame(protocol::RuntimeUdpPeer& gateway,
                               uint64_t config_id, uint64_t now_us,
                               ConfigAckStatus status = ConfigAckStatus::kOk,
                               uint64_t seq = 1) {
  ConfigAckPayload ack{};
  ack.config_id = config_id;
  ack.status = status;
  std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
  if (EncodeConfigAck(ack, bytes) != sizeof(ConfigAckPayload)) return false;
  return gateway.SendFrame(protocol::FrameType::kHardwareConfigAck, seq, now_us,
                           bytes.data(),
                           bytes.size()) == protocol::UdpStatus::kOk;
}

inline void AcknowledgeConfig(HardwareNode& node,
                              protocol::RuntimeUdpPeer& gateway,
                              uint64_t config_id, uint64_t now_us,
                              uint64_t seq = 1) {
  ASSERT_TRUE(SendConfigAckFrame(gateway, config_id, now_us,
                                 ConfigAckStatus::kOk, seq));
  while (!node.is_configured()) {
    ASSERT_TRUE(DatagramQueued(node)) << "no config ACK configured the bridge";
    node.Tick(now_us);
  }
  ASSERT_TRUE(node.is_configured());
}

inline void SendWrongProtocolState(protocol::RuntimeUdpPeer& gateway,
                                   uint64_t config_id, uint16_t version,
                                   uint64_t seq) {
  talos::hardware::Packet payload{};
  payload.size = static_cast<uint32_t>(
      Encode(TrustState(config_id, 42, 1, 1000), payload.data));
  std::array<uint8_t, protocol::kMaxFrameSize> frame{};
  const std::size_t size = protocol::EncodeFrame(
      protocol::FrameType::kHardwareState, protocol::kFlagNone, seq, 1000,
      payload.data.data(), payload.size, frame.data(), frame.size());
  ASSERT_NE(size, 0u);
  frame[8] = static_cast<uint8_t>(version & 0xFFu);
  frame[9] = static_cast<uint8_t>((version >> 8) & 0xFFu);
  ASSERT_EQ(::send(gateway.NativeFd(), frame.data(), size, 0),
            static_cast<ssize_t>(size));
}

inline std::size_t CountOccurrences(std::string_view text,
                                    std::string_view needle) {
  std::size_t count = 0;
  for (auto at = text.find(needle); at != std::string_view::npos;
       at = text.find(needle, at + 1)) {
    ++count;
  }
  return count;
}

inline unsigned DrainConfigFrames(protocol::RuntimeUdpPeer& gateway) {
  unsigned count = 0;
  protocol::DecodedFrame frame;
  while (gateway.TryReceive(&frame) == protocol::UdpStatus::kOk) {
    count += frame.header.type == protocol::FrameType::kHardwareConfig;
  }
  return count;
}

inline std::optional<introspect::NodeSnapshot> LatestBridgeRow(
    const introspect::RegistryReader& reader) {
  std::optional<introspect::NodeSnapshot> bridge;
  for (auto& row : reader.nodes()) {
    if (row.name == kNodeName &&
        row.pid == static_cast<std::uint64_t>(getpid()) &&
        (!bridge || row.generation > bridge->generation)) {
      bridge = std::move(row);
    }
  }
  return bridge;
}

inline std::pair<int, std::string> RunStoppedCapturingStdout(
    HardwareNode& node) {
  struct StopGuard {
    bool capturing{false};
    ~StopGuard() {
      if (capturing) (void)::testing::internal::GetCapturedStdout();
      process::stop_requested.store(false);
      static_cast<void>(process::ConsumeStopWake());
    }
  } guard;
  process::stop_requested.store(true);
  ::testing::internal::CaptureStdout();
  guard.capturing = true;
  const int status = node.Run();
  guard.capturing = false;
  std::string output = ::testing::internal::GetCapturedStdout();
  return {status, std::move(output)};
}

template <typename SendFn>
inline void DeliverRawDatagram(HardwareNode& node, uint64_t& now_us,
                               uint64_t step_us, SendFn&& send_one) {
  send_one();
  for (;;) {
    ASSERT_TRUE(DatagramQueued(node));
    const bool had_bytes = QueuedBytes(node) > 0;
    now_us += step_us;
    node.Tick(now_us);
    if (had_bytes && QueuedBytes(node) == 0) break;
  }
}

inline void SendRawClockProbeSeq(protocol::RuntimeUdpPeer& gateway,
                                 uint64_t seq) {
  std::array<uint8_t, protocol::kFrameHeaderSize> buf{};
  const std::size_t n = protocol::EncodeFrame(
      protocol::FrameType::kClockProbe, protocol::kFlagNone, seq, seq * 1000,
      nullptr, 0, buf.data(), buf.size());
  ASSERT_EQ(::send(gateway.NativeFd(), buf.data(), n, 0),
            static_cast<ssize_t>(n));
}

// The send time of the next clock probe the gateway receives, skipping other
// frames; nullopt when none arrives within kReceiveHangBound (a bound on a
// hang only: every caller expects a probe a Tick already sent).
inline std::optional<uint64_t> ReceiveNextProbeUs(
    protocol::RuntimeUdpPeer& gateway) {
  protocol::DecodedFrame frame{};
  while (protocol::testing::ReceiveFrame(gateway, &frame) ==
         protocol::UdpStatus::kOk) {
    if (frame.header.type == protocol::FrameType::kClockProbe) {
      return frame.header.monotonic_time_us;
    }
  }
  return std::nullopt;
}

inline int pending_send_error = 0;
inline int TakeSendError() { return std::exchange(pending_send_error, 0); }

}  // namespace talos::hardware::bridge_test
