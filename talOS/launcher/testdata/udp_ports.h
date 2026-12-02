#pragma once

// Two UDP ports for a launcher process test's controller link (the gateway's
// and the bridge's), picked as talOS/build/udp_ports.py picks them
// (docs/TESTING.md §6.4): free on 0.0.0.0, below the OS ephemeral range
// (20000..31999), so a host's transient connect() or DNS lookup, which takes
// an ephemeral port, cannot be given one between this probe and the launch;
// and distinct, since the first stays bound while the second is chosen. Both
// are released on return, because the launcher refuses port 0.

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <random>
#include <stdexcept>
#include <utility>

namespace talos::launcher::testing {

inline std::pair<uint16_t, uint16_t> TwoFreeUdpPorts() {
  constexpr int kBase = 20000;
  constexpr int kSpan = 12000;
  const int start = static_cast<int>(std::random_device{}() % kSpan);
  int held[2] = {-1, -1};
  uint16_t ports[2] = {0, 0};
  int found = 0;
  for (int offset = 0; offset < kSpan && found < 2; ++offset) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) break;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    const auto port = static_cast<uint16_t>(kBase + (start + offset) % kSpan);
    address.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof address) !=
        0) {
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

}  // namespace talos::launcher::testing
