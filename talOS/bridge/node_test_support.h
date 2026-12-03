#pragma once

// Helpers shared by the bridge's tests that drive it over UDP
// (hardware_node_test.cc, run_test.cc, run_timing_test.cc,
// shutdown_budget_test.cc): a bridge and fake gateway on loopback ports, the
// test config, and waits for the frames the two ends exchange. These waits
// read the real clock; the helpers that wait on nothing are in
// trust_test_support.h, which trust_test.cc uses alone.

#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>

#include "talOS/bridge/node.h"
#include "talOS/bridge/trust_test_support.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/process/process.h"
#include "talOS/protocol/udp_test_helpers.h"

namespace talos::hardware::bridge_test {

// How long a wait for an event (a datagram, a State ingested) may take before
// the test fails: it only bounds a hang (docs/TESTING.md §6.3). No wait here
// is a test's proof that something did not happen.
inline constexpr std::chrono::seconds kHangBound{10};

// Binds a UDP socket to 0.0.0.0:0 so the chosen port is not already held on a
// non-loopback interface, then connects it to 127.0.0.1 on that port so it
// accepts no datagram from another socket (connect narrows the local address to
// 127.0.0.1 while still blocking later 0.0.0.0 and 127.0.0.1 binds without
// SO_REUSEADDR). Returns the socket, or -1.
inline int ReservePort(uint16_t& port) {
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return -1;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  socklen_t size = sizeof(address);
  if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
      getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size) != 0) {
    close(fd);
    return -1;
  }
  sockaddr_in peer = address;
  peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(fd, reinterpret_cast<sockaddr*>(&peer), sizeof(peer)) != 0) {
    close(fd);
    return -1;
  }
  port = ntohs(address.sin_port);
  return fd;
}

inline void Release(int& fd) {
  if (fd >= 0) close(fd);
  fd = -1;
}

// A bridge under test and the fake gateway on the other end of its UDP link,
// each on a port the OS chose. A port stays reserved (ReservePort) until the
// endpoint that owns it binds it, so a port picked earlier in the test is
// never one another process has since been given. Another process can still
// bind a port in the instant between the release and the bind; Open() then
// starts over on a new pair, and a later OpenGateway() fails the test.
struct Link {
  Link() = default;
  Link(const Link&) = delete;
  Link& operator=(const Link&) = delete;
  ~Link() {
    Release(gateway_reservation);
    Release(node_reservation);
  }

  // Opens the bridge and, when `open_gateway`, the gateway; a test whose
  // bridge must first run with no gateway listening calls OpenGateway()
  // later, keeping the gateway port reserved until then. A non-empty
  // `log_path` is the bridge's --log, in session `session_id`.
  bool Open(const config::RobotConfig& cfg, bool open_gateway = true,
            const std::string& log_path = {}, uint64_t session_id = 0) {
    for (int attempt = 0; attempt < 64; ++attempt) {
      node.reset();
      gateway.Close();
      Release(gateway_reservation);
      Release(node_reservation);
      gateway_reservation = ReservePort(gateway_port);
      node_reservation = ReservePort(node_port);
      if (gateway_reservation < 0 || node_reservation < 0) return false;
      if (open_gateway && !OpenGateway()) continue;
      Release(node_reservation);
      node.emplace(cfg, "127.0.0.1", gateway_port, node_port, true, session_id,
                   log_path);
      if (node->Open()) return true;
    }
    return false;
  }

  bool OpenGateway() {
    Release(gateway_reservation);
    return gateway.Open("127.0.0.1", gateway_port, "127.0.0.1", node_port) ==
           protocol::UdpStatus::kOk;
  }

  std::optional<HardwareNode> node;
  protocol::RuntimeUdpPeer gateway;
  uint16_t gateway_port = 0;
  uint16_t node_port = 0;
  int gateway_reservation = -1;
  int node_reservation = -1;
};

inline constexpr std::string_view kTestToml = R"(
[robot]
name = "test_robot"
period_us = 5000

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.motors.drive]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.shooter]
period_us = 10000

[subsystems.shooter.motors.flywheel]
type = "TalonFX"
bus = "rio"
can_id = 2

[subsystems.driver]
period_us = 20000

[subsystems.beam_break]
period_us = 5000

[subsystems.beam_break.digital_inputs.gate]
dio = 3
)";

// Sends one controller state frame from a fake gateway, then ticks until the
// node ingests it, each further Tick only once the bridge's socket is readable
// (a datagram, or a pending error that Tick consumes alone). False means the
// state never arrived within kHangBound (a test failure, not a hang).
inline bool InjectState(HardwareNode& node, protocol::RuntimeUdpPeer& gateway,
                        const State& state, uint64_t now_us) {
  talos::hardware::Packet buf{};
  buf.size = static_cast<uint32_t>(Encode(state, buf.data));
  if (gateway.SendFrame(protocol::FrameType::kHardwareState, 1, now_us,
                        buf.data.data(),
                        buf.size) != protocol::UdpStatus::kOk) {
    return false;
  }
  const uint64_t before = node.states_received();
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  while (true) {
    node.Tick(now_us);
    if (node.states_received() > before) return true;
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        give_up - std::chrono::steady_clock::now());
    pollfd readable{node.udp_fd(), POLLIN, 0};
    if (left.count() <= 0 ||
        ::poll(&readable, 1, static_cast<int>(left.count()) + 1) != 1) {
      return false;
    }
  }
}

// UDP send completion does not imply that the peer's receive queue is ready,
// even on loopback (notably on BSD). Wait for the protocol event, without
// advancing the bridge's simulated clock or causing another retry.
inline unsigned ReceiveConfigs(protocol::RuntimeUdpPeer& gateway) {
  const auto deadline = std::chrono::steady_clock::now() + kHangBound;
  protocol::DecodedFrame frame;
  while (protocol::testing::ReceiveFrame(gateway, &frame, deadline) ==
         protocol::UdpStatus::kOk) {
    if (frame.header.type != protocol::FrameType::kHardwareConfig) continue;
    unsigned count = 1;
    while (gateway.TryReceive(&frame) == protocol::UdpStatus::kOk)
      count += frame.header.type == protocol::FrameType::kHardwareConfig;
    return count;
  }
  return 0;
}

// Polls `done` until it holds; false after kHangBound, a bound on a hang only.
template <class Done>
inline bool WaitFor(Done done) {
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  while (!done()) {
    if (std::chrono::steady_clock::now() >= give_up) return false;
    std::this_thread::sleep_for(std::chrono::microseconds{100});
  }
  return true;
}

// Sends one State from the fake gateway without ticking the bridge, for a
// bridge that Run() drives.
inline bool SendState(protocol::RuntimeUdpPeer& gateway, const State& state) {
  Packet packet{};
  packet.size = static_cast<uint32_t>(Encode(state, packet.data));
  return gateway.SendFrame(protocol::FrameType::kHardwareState, 0,
                           state.sample_time_us, packet.data.data(),
                           packet.size) == protocol::UdpStatus::kOk;
}

// Whether /hw/state now carries the State sampled at `sample_time_us`.
inline bool Forwarded(ipc::Subscriber<Packet>& states,
                      uint64_t sample_time_us) {
  const auto packet = states.read();
  State state{};
  return packet && Decode(packet->bytes(), state) &&
         state.sample_time_us == sample_time_us;
}

// The next command frame the gateway receives, skipping every other frame;
// nullopt after kHangBound, a bound on a hang only.
inline std::optional<SentCommand> NextCommand(
    protocol::RuntimeUdpPeer& gateway) {
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  protocol::DecodedFrame frame;
  while (protocol::testing::ReceiveFrame(gateway, &frame, give_up) ==
         protocol::UdpStatus::kOk) {
    if (frame.header.type != protocol::FrameType::kHardwareCommand) continue;
    SentCommand sent{frame.header.monotonic_time_us, {}};
    if (!Decode(std::span<const uint8_t>{frame.payload, frame.payload_size},
                sent.command)) {
      return std::nullopt;
    }
    return sent;
  }
  return std::nullopt;
}

// Runs the bridge's Run() on its own thread until Stop() or destruction,
// which stop it as SIGTERM does (process::RequestStop) and join it. The
// node's counters are read only once it has stopped.
class RunningBridge {
 public:
  explicit RunningBridge(HardwareNode& node)
      : thread_{[&node] { node.Run(); }} {}
  RunningBridge(const RunningBridge&) = delete;
  RunningBridge& operator=(const RunningBridge&) = delete;
  ~RunningBridge() { Stop(); }

  void Stop() {
    if (!thread_.joinable()) return;
    process::RequestStop(0);
    thread_.join();
    process::stop_requested.store(false);
  }

 private:
  std::thread thread_;
};

}  // namespace talos::hardware::bridge_test
