// The socket-error classification the bridge and the RoboRIO program use to
// decide whether a failed send or receive replaces the socket. Pure functions
// of errno, so they run in the fast lane apart from udp_test's real sockets.

#include <cerrno>
#include <cstring>

#include "gtest/gtest.h"
#include "udp.h"

namespace talos::protocol {
namespace {

// REQ-RT-22: permanent send errors trigger socket replacement, while transient
// errors such as ICMP port unreachable (ECONNREFUSED) keep it.
TEST(UdpErrorsTest, SendErrorNeedsNewSocketClassifiesPermanentAndTransient) {
  for (const int permanent : {EPIPE, ENOTCONN, EDESTADDRREQ, EBADF, ENOTSOCK,
                              ENETUNREACH, EADDRNOTAVAIL}) {
    EXPECT_TRUE(SendErrorNeedsNewSocket(permanent)) << std::strerror(permanent);
  }
  for (const int transient : {0, ECONNREFUSED, EAGAIN, EWOULDBLOCK, EINTR,
                              ENOBUFS, ENETDOWN, EHOSTUNREACH}) {
    EXPECT_FALSE(SendErrorNeedsNewSocket(transient))
        << std::strerror(transient);
  }
}

// REQ-RT-22: permanent receive errors trigger socket replacement, while
// transient errors such as ICMP port unreachable (ECONNREFUSED) keep it.
TEST(UdpErrorsTest, ReceiveErrorNeedsNewSocketClassifiesPermanentAndTransient) {
  for (const int permanent :
       {EBADF, ENOTCONN, ENOTSOCK, EPIPE, ENETUNREACH, EADDRNOTAVAIL}) {
    EXPECT_TRUE(ReceiveErrorNeedsNewSocket(permanent))
        << std::strerror(permanent);
  }
  for (const int transient : {0, ECONNREFUSED, EAGAIN, EWOULDBLOCK, EINTR,
                              ENOBUFS, ENETDOWN, EHOSTUNREACH}) {
    EXPECT_FALSE(ReceiveErrorNeedsNewSocket(transient))
        << std::strerror(transient);
  }
}

}  // namespace
}  // namespace talos::protocol
