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

}  // namespace
}  // namespace studio
