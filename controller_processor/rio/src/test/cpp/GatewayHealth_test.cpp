// Regression tests for RoboRIO GatewayHealth emission through
// TickSocketLink() and PhoenixBackend::Health() (REQ-OPS-20, REQ-SAFE-07,
// REQ-OPS-51).
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "LoopConsole.h"
#include "PhoenixBackend.h"
#include "RioLog.h"
#include "SocketLinkTick.h"
#include "SocketRetry.h"
#include "driver_station/driver_station.h"
#include "driver_station/sampler.h"
#include "hardware/config.h"
#include "hardware/endpoint.h"
#include "hardware/gateway.h"
#include "hardware/gateway_health.h"
#include "hardware/messages.h"
#include "protocol/frame.h"
#include "protocol/types.h"
#include "protocol/udp.h"

#ifndef _WIN32
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {

namespace ds = talos::driver_station;
namespace hw = talos::hardware;
namespace protocol = talos::protocol;

constexpr uint64_t kLoopPeriodUs = 5'000;
constexpr uint64_t kStartUs = 1'000'000;

#ifndef _WIN32
class LoopbackPeer {
 public:
  LoopbackPeer() {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return;
    constexpr int kRcvBufBytes = 256 * 1024;
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &kRcvBufBytes,
                 sizeof(kRcvBufBytes));
    ::fcntl(fd_, F_SETFL, O_NONBLOCK);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof(addr);
    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) ==
            0 &&
        ::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
      port_ = ntohs(addr.sin_port);
    }
  }
  ~LoopbackPeer() {
    if (fd_ >= 0) ::close(fd_);
  }
  uint16_t port() const { return port_; }

  std::vector<hw::GatewayHealth> DrainHealthFrames() {
    std::vector<hw::GatewayHealth> out;
    std::array<uint8_t, protocol::kMaxFrameSize> rx{};
    for (;;) {
      const ssize_t n = ::recv(fd_, rx.data(), rx.size(), 0);
      if (n <= 0) break;
      protocol::DecodedFrame frame{};
      if (protocol::DecodeFrame(rx.data(), static_cast<std::size_t>(n),
                                &frame) != protocol::DecodeStatus::kOk) {
        continue;
      }
      if (frame.header.type != protocol::FrameType::kGatewayHealth) continue;
      hw::GatewayHealth health{};
      if (hw::Decode({frame.payload, frame.payload_size}, health)) {
        out.push_back(health);
      }
    }
    return out;
  }

 private:
  int fd_{-1};
  uint16_t port_{0};
};

// REQ-OPS-20, REQ-OPS-51: TickSocketLink emits FrameType::kGatewayHealth at
// 10 Hz carrying outer loop stats and PhoenixBackend::Health() counters/masks
// without altering the 200 Hz State cadence.
TEST(GatewayHealth, TickSocketLinkEmits10HzHealthFromPhoenixBackend) {
  LoopbackPeer peer;
  ASSERT_NE(peer.port(), 0u);

  talos::rio::RioLog log{[](std::string_view) {}};
  PhoenixBackend backend{/*is_simulation=*/true, &log};
  hw::Config cfg{};
  cfg.commissioned = true;
  hw::MotorConfig motor{};
  motor.id = 1;
  motor.name = "drive";
  motor.can_id = 1;
  motor.bus = "rio";
  cfg.motors.push_back(motor);

  constexpr uint64_t kBootId = 4242;
  hw::Gateway gateway{cfg, backend, kBootId};
  hw::Endpoint endpoint{gateway};
  talos::rio::SocketRetry socket_retry;
  ds::Sampler ds_sampler;
  talos::rio::LoopConsole loop_console{log};
  std::array<uint8_t, protocol::kMaxPayloadSize> ds_buffer{};
  ds::DriverStationData ds_view{};
  ds_view.fms.flags = ds::kDsAttached | ds::kTeleop;
  ds::DriverStationData ds_packet{};

  const hw::GatewayLoopHealth loop_health{
      .loop_overrun_count = 2,
      .max_tick_us = 6'200,
      .watchdog_stall_count = 1,
  };

  constexpr std::size_t kTicks = 45;  // 225 ms -> 3 health frames at 10 Hz
  uint64_t now_us = kStartUs;
  std::vector<hw::GatewayHealth> health_frames;
  for (std::size_t i = 0; i < kTicks; ++i, now_us += kLoopPeriodUs) {
    talos::rio::SocketLinkTickContext ctx{
        .now_us = now_us,
        .boot_id = kBootId,
        .period_us = kLoopPeriodUs,
        .ds_refreshed_us = now_us,
        .driver_station_view = ds_view,
        .socket_retry = socket_retry,
        .ds_sampler = ds_sampler,
        .log = log,
        .loop_console = loop_console,
        .ds_buffer = ds_buffer,
        .ds_packet = ds_packet,
        .gateway_health = &loop_health,
    };
    talos::rio::TickSocketLink(
        ctx, endpoint, gateway,
        [&] { return endpoint.Open("127.0.0.1", 0, "127.0.0.1", peer.port()); },
        [](uint64_t) {}, [&] { return now_us * 1'000; });
    auto batch = peer.DrainHealthFrames();
    health_frames.insert(health_frames.end(), batch.begin(), batch.end());
  }
  auto tail = peer.DrainHealthFrames();
  health_frames.insert(health_frames.end(), tail.begin(), tail.end());
  ASSERT_EQ(health_frames.size(), 3u);
  EXPECT_EQ(health_frames[0].sample_time_us, kStartUs);
  EXPECT_EQ(health_frames[1].sample_time_us, kStartUs + 100'000);
  EXPECT_EQ(health_frames[2].sample_time_us, kStartUs + 200'000);
  for (const auto& h : health_frames) {
    EXPECT_EQ(h.boot_id, kBootId);
    EXPECT_EQ(h.config_id, hw::ConfigurationId(cfg));
    EXPECT_EQ(h.loop_overrun_count, 2u);
    EXPECT_EQ(h.max_tick_us, 6'200u);
    EXPECT_EQ(h.watchdog_stall_count, 1u);
    EXPECT_EQ(h.motor_unlicensed_mask, 0u);
    EXPECT_EQ(h.sensor_fault_mask, 0u);
    EXPECT_EQ(h.encoder_fault_mask, 0u);
  }
}
#endif

// REQ-SAFE-07, REQ-OPS-20: PhoenixBackend::Health() reports neutral send
// failures and clean device masks under desktop simulation.
TEST(GatewayHealth, PhoenixBackendHealthReportsZeroFaultsWhenHealthy) {
  talos::rio::RioLog log{[](std::string_view) {}};
  PhoenixBackend backend{/*is_simulation=*/true, &log};
  hw::Config cfg{};
  cfg.commissioned = true;
  hw::MotorConfig motor{};
  motor.id = 1;
  motor.name = "drive";
  motor.can_id = 1;
  motor.bus = "rio";
  cfg.motors.push_back(motor);

  ASSERT_TRUE(backend.Configure(cfg));
  hw::State state{};
  state.motor_count = 1;
  state.motors[0].id = 1;
  ASSERT_TRUE(backend.Read(state));
  const hw::BackendHealth health = backend.Health();
  EXPECT_EQ(health.neutral_send_failure_count, 0u);
  EXPECT_EQ(health.sensor_fault_mask, 0u);
  EXPECT_EQ(health.encoder_fault_mask, 0u);
  EXPECT_EQ(health.motor_unlicensed_mask, 0u);
}

}  // namespace
