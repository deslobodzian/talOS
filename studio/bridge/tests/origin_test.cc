#include "studio/bridge/origin.h"

#include <gtest/gtest.h>

namespace studio {
namespace {

TEST(OriginTest, AllowsMatchingHostAndLoopbackOrigins) {
  EXPECT_TRUE(AllowedWebSocketOrigin("http://10.0.0.2:5800", "10.0.0.2:5800"));
  EXPECT_TRUE(
      AllowedWebSocketOrigin("https://robot.local:5800", "robot.local:5800"));
  EXPECT_TRUE(
      AllowedWebSocketOrigin("HTTP://Robot.Local:5173", "robot.local:5800"));
  EXPECT_TRUE(AllowedWebSocketOrigin("http://localhost:5800", "localhost"));
  EXPECT_TRUE(AllowedWebSocketOrigin("http://127.0.0.1:5173", "10.0.0.2:5800"));
  EXPECT_TRUE(AllowedWebSocketOrigin("http://localhost:5173", "10.0.0.2:5800"));
  EXPECT_TRUE(AllowedWebSocketOrigin("http://[::1]:5173", "10.0.0.2:5800"));
  EXPECT_TRUE(AllowedWebSocketOrigin("http://[::1]:5800", "[::1]:5800"));
  EXPECT_TRUE(
      AllowedWebSocketOrigin("http://[FE80::1]:5800", "[fe80::1]:5800"));
}

TEST(OriginTest, RejectsCrossOriginAndMalformedOrigins) {
  EXPECT_FALSE(AllowedWebSocketOrigin("https://evil.example", "10.0.0.2:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://evil.example:5800", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://localhost.evil.example:5800",
                                      "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://127.0.0.1.evil.example:5800",
                                      "127.0.0.1:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://10.0.0.2.evil.example:5800",
                                      "10.0.0.2:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("null", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("file:///index.html", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("ws://localhost:5800", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://localhost@evil.example",
                                      "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:5800/", "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:5800/p", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://localhost:0", "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:05800", "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:70000", "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:abc", "localhost:5800"));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("\xffhttp://localhost:5800", "localhost:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://localhost:5800", ""));
  EXPECT_FALSE(
      AllowedWebSocketOrigin("http://localhost:5800", "bad host:5800"));
  EXPECT_FALSE(AllowedWebSocketOrigin("http://[]", "localhost:5800"));
}

// REQ-SAFE-35
TEST(OriginTest, BlocksDnsRebindingAndPortMismatchesUnderListenerPolicy) {
  const WebSocketOriginPolicy loopback_policy{
      .bound_port = 5800, .loopback_only = true, .listen_host = "127.0.0.1"};
  EXPECT_TRUE(AllowedWebSocketRequest("http://127.0.0.1:5173", "127.0.0.1:5800",
                                      loopback_policy));
  EXPECT_TRUE(AllowedWebSocketRequest("https://localhost:5800",
                                      "localhost:5800", loopback_policy));
  EXPECT_TRUE(AllowedWebSocketRequest("http://[::1]:5800", "[::1]:5800",
                                      loopback_policy));

  // DNS rebinding: attacker-controlled DNS Host + matching Origin on loopback
  // listener MUST fail closed, as must non-loopback LAN hosts or bare Hosts
  // defaulting to port 80 when listener is on 5800.
  EXPECT_FALSE(AllowedWebSocketRequest(
      "http://rebind.attacker:5800", "rebind.attacker:5800", loopback_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://evil.example:5800",
                                       "evil.example:5800", loopback_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://10.0.0.2:5800", "10.0.0.2:5800",
                                       loopback_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://127.0.0.1:5800", "127.0.0.1",
                                       loopback_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://127.0.0.1:5800",
                                       "127.0.0.1:5801", loopback_policy));

  // Wildcard non-loopback listener permits IP literals and .local mDNS +
  // loopback Origin on bound port, while still blocking public DNS rebinding.
  const WebSocketOriginPolicy wildcard_policy{
      .bound_port = 5800, .loopback_only = false, .listen_host = "0.0.0.0"};
  EXPECT_TRUE(AllowedWebSocketRequest("http://10.0.0.2:5800", "10.0.0.2:5800",
                                      wildcard_policy));
  EXPECT_TRUE(AllowedWebSocketRequest("http://127.0.0.1:5173", "10.0.0.2:5800",
                                      wildcard_policy));
  EXPECT_TRUE(AllowedWebSocketRequest("https://robot.local:5800",
                                      "robot.local:5800", wildcard_policy));
  EXPECT_FALSE(AllowedWebSocketRequest(
      "http://rebind.attacker:5800", "rebind.attacker:5800", wildcard_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://10.0.0.2:5800", "10.0.0.2",
                                       wildcard_policy));

  // Explicit LAN bind restricts Host to loopback or configured listen_host.
  const WebSocketOriginPolicy explicit_lan_policy{
      .bound_port = 5800, .loopback_only = false, .listen_host = "10.0.0.2"};
  EXPECT_TRUE(AllowedWebSocketRequest("http://10.0.0.2:5800", "10.0.0.2:5800",
                                      explicit_lan_policy));
  EXPECT_FALSE(AllowedWebSocketRequest("http://10.0.0.99:5800",
                                       "10.0.0.99:5800", explicit_lan_policy));
}

}  // namespace
}  // namespace studio
