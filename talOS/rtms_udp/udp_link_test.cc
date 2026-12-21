// Unit tests for talOS/rtms_udp non-blocking IPv4 UDP transport.

#include "talOS/rtms_udp/udp_link.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <random>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "talOS/node/allocation_probe.h"
#include "talOS/rtms_udp/wire.h"

namespace talos::rtms_udp {
namespace {

bool WaitReadable(int fd, int timeout_ms = 1000) {
  pollfd pfd{};
  pfd.fd = fd;
  pfd.events = POLLIN;
  return ::poll(&pfd, 1, timeout_ms) > 0 && (pfd.revents & POLLIN) != 0;
}

std::pair<std::uint16_t, std::uint16_t> TwoFreeUdpPorts() {
  constexpr int kBase = 20000;
  constexpr int kSpan = 12000;
  const int start = static_cast<int>(std::random_device{}() % kSpan);
  int held[2] = {-1, -1};
  std::uint16_t ports[2] = {0, 0};
  int found = 0;
  for (int offset = 0; offset < kSpan && found < 2; ++offset) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) break;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    const auto port =
        static_cast<std::uint16_t>(kBase + (start + offset) % kSpan);
    address.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&address),
               sizeof(address)) != 0) {
      ::close(fd);
      continue;
    }
    held[found] = fd;
    ports[found] = port;
    ++found;
  }
  for (const int fd : held) {
    if (fd >= 0) ::close(fd);
  }
  if (found < 2) {
    throw std::runtime_error("fewer than 2 free UDP ports in 20000..31999");
  }
  return {ports[0], ports[1]};
}

// REQ-CONTRACT-03: Socket opens with O_NONBLOCK, FD_CLOEXEC, SO_REUSEADDR=0,
// 256 KiB buffers, and round-trips datagrams over loopback.
TEST(RtmsUdpLinkTest, OpensBindsAndRoundTripsLoopbackDatagram) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();

  UdpLink link_a;
  UdpLink link_b;
  ASSERT_TRUE(link_a.Open("127.0.0.1", port_a, "127.0.0.1", port_b));
  ASSERT_TRUE(link_b.Open("127.0.0.1", port_b, "127.0.0.1", port_a));
  EXPECT_TRUE(link_a.IsOpen());
  EXPECT_EQ(link_a.bound_port(), port_a);
  EXPECT_EQ(link_b.bound_port(), port_b);

  const int fl_flags = ::fcntl(link_a.fd(), F_GETFL, 0);
  ASSERT_GE(fl_flags, 0);
  EXPECT_NE(fl_flags & O_NONBLOCK, 0);

  const int fd_flags = ::fcntl(link_a.fd(), F_GETFD, 0);
  ASSERT_GE(fd_flags, 0);
  EXPECT_NE(fd_flags & FD_CLOEXEC, 0);

  int reuse = 1;
  socklen_t reuse_len = sizeof(reuse);
  ASSERT_EQ(
      ::getsockopt(link_a.fd(), SOL_SOCKET, SO_REUSEADDR, &reuse, &reuse_len),
      0);
  EXPECT_EQ(reuse, 0);

  // Empty receive yields EAGAIN -> kWouldBlock.
  std::span<const std::uint8_t> rx;
  EXPECT_EQ(link_b.Receive(rx), UdpReceiveStatus::kWouldBlock);
  EXPECT_TRUE(rx.empty());

  std::array<std::uint8_t, 64> tx{};
  for (std::size_t i = 0; i < tx.size(); ++i) {
    tx[i] = static_cast<std::uint8_t>(i ^ 0x5Au);
  }
  EXPECT_EQ(link_a.Send(tx), UdpSendStatus::kOk);
  ASSERT_TRUE(WaitReadable(link_b.fd()));
  ASSERT_EQ(link_b.Receive(rx), UdpReceiveStatus::kOk);
  ASSERT_EQ(rx.size(), tx.size());
  for (std::size_t i = 0; i < tx.size(); ++i) {
    EXPECT_EQ(rx[i], tx[i]);
  }
}

// REQ-CONTRACT-03: Rejects invalid addresses, >1472 B datagrams, stray peers,
// and duplicate port binds (SO_REUSEADDR = 0).
TEST(RtmsUdpLinkTest, RejectsInvalidOptionsOversizedAndStrayDatagrams) {
  const auto [port_a, port_b] = TwoFreeUdpPorts();

  UdpLink invalid;
  EXPECT_FALSE(invalid.Open("not_an_ip", port_a, "127.0.0.1", port_b));
  EXPECT_FALSE(invalid.Open("127.0.0.1", port_a, "0.0.0.0", port_b));
  EXPECT_FALSE(invalid.Open("127.0.0.1", port_a, "127.0.0.1", 0));

  UdpLink link_a;
  UdpLink link_b;
  ASSERT_TRUE(link_a.Open("127.0.0.1", port_a, "127.0.0.1", port_b));
  ASSERT_TRUE(link_b.Open("127.0.0.1", port_b, "127.0.0.1", port_a));

  // SO_REUSEADDR = 0 prevents binding the same port a live link holds.
  UdpLink duplicate;
  EXPECT_FALSE(duplicate.Open("127.0.0.1", port_a, "127.0.0.1", port_b));

  // Outbound rejects empty and > kMaxDatagramBytes.
  EXPECT_EQ(link_a.Send(std::span<const std::uint8_t>{}),
            UdpSendStatus::kInvalidArgument);
  std::vector<std::uint8_t> too_big(kMaxDatagramBytes + 1, 0xAA);
  EXPECT_EQ(link_a.Send(too_big), UdpSendStatus::kInvalidArgument);

  // Inbound detects > kMaxDatagramBytes via 1473 B buffer and stray peer.
  const int stray_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(stray_fd, 0);
  sockaddr_in stray_bind{};
  stray_bind.sin_family = AF_INET;
  stray_bind.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  stray_bind.sin_port = htons(0);
  ASSERT_EQ(::bind(stray_fd, reinterpret_cast<const sockaddr*>(&stray_bind),
                   sizeof(stray_bind)),
            0);

  sockaddr_in target{};
  target.sin_family = AF_INET;
  target.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  target.sin_port = htons(port_b);

  // 1473-byte datagram from any source -> kOversizedDropped.
  ASSERT_EQ(
      ::sendto(stray_fd, too_big.data(), too_big.size(), 0,
               reinterpret_cast<const sockaddr*>(&target), sizeof(target)),
      static_cast<ssize_t>(too_big.size()));
  std::span<const std::uint8_t> rx;
  ASSERT_TRUE(WaitReadable(link_b.fd()));
  EXPECT_EQ(link_b.Receive(rx), UdpReceiveStatus::kOversizedDropped);
  EXPECT_EQ(link_b.oversized_drops_count(), 1u);

  // Valid-size datagram from stray port -> kPeerMismatch.
  const std::array<std::uint8_t, 32> stray_msg{};
  ASSERT_EQ(
      ::sendto(stray_fd, stray_msg.data(), stray_msg.size(), 0,
               reinterpret_cast<const sockaddr*>(&target), sizeof(target)),
      static_cast<ssize_t>(stray_msg.size()));
  ASSERT_TRUE(WaitReadable(link_b.fd()));
  EXPECT_EQ(link_b.Receive(rx), UdpReceiveStatus::kPeerMismatch);
  EXPECT_EQ(link_b.peer_mismatch_drops_count(), 1u);

  ::close(stray_fd);
}

// REQ-RT-06: Send and Receive allocate zero heap memory in steady state.
TEST(RtmsUdpLinkTest, SendAndReceiveAllocateZeroBytes) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  const auto [port_a, port_b] = TwoFreeUdpPorts();
  UdpLink link_a;
  UdpLink link_b;
  ASSERT_TRUE(link_a.Open("127.0.0.1", port_a, "127.0.0.1", port_b));
  ASSERT_TRUE(link_b.Open("127.0.0.1", port_b, "127.0.0.1", port_a));

  const std::array<std::uint8_t, 128> payload{};
  std::span<const std::uint8_t> rx;
  // Warm up before starting the allocation probe.
  ASSERT_EQ(link_a.Send(payload), UdpSendStatus::kOk);
  ASSERT_TRUE(WaitReadable(link_b.fd()));
  ASSERT_EQ(link_b.Receive(rx), UdpReceiveStatus::kOk);

  testing::AllocationProbe probe;
  probe.start();
  for (int i = 0; i < 64; ++i) {
    ASSERT_EQ(link_a.Send(payload), UdpSendStatus::kOk);
    ASSERT_TRUE(WaitReadable(link_b.fd()));
    ASSERT_EQ(link_b.Receive(rx), UdpReceiveStatus::kOk);
  }
  EXPECT_EQ(link_b.Receive(rx), UdpReceiveStatus::kWouldBlock);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

}  // namespace
}  // namespace talos::rtms_udp
