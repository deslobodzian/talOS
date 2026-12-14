// Standalone compile/link/behavior tests for the leaf configuration targets
// (:target_policy, :studio_config, :cli_flags) with zero TOML or hardware
// dependencies.

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/configuration/cli_flags.h"
#include "talOS/configuration/studio_config.h"
#include "talOS/configuration/target_policy.h"

namespace talos::config {
namespace {

TEST(LeafConfigHeadersTest, TargetPolicySourcesDeduplicatesInModeOrder) {
  TargetPolicy policy;
  policy.teleop = {"teleop", "override"};
  policy.autonomous = {"auto", "override"};
  policy.test = {"test", "teleop"};
  EXPECT_EQ(policy.Sources(),
            (std::vector<std::string>{"teleop", "override", "auto", "test"}));

  TeleopBinding binding;
  EXPECT_DOUBLE_EQ(binding.deadband_frac, kTeleopMinDeadbandFrac);
}

TEST(LeafConfigHeadersTest, StudioConfigDefaultsStaySafeReadOnly) {
  const StudioConfig studio;
  EXPECT_EQ(studio.http_port, 5800);
  EXPECT_EQ(studio.max_clients, 4);
  EXPECT_EQ(studio.topic, "/talos/telemetry");
  EXPECT_FALSE(studio.allow_disabled_writes);
  EXPECT_TRUE(studio.field_glb.empty());
  EXPECT_TRUE(studio.robot_glb.empty());
}

TEST(LeafConfigHeadersTest, CliFlagParsersValidateBoundsAndRejectGarbage) {
  EXPECT_EQ(ParsePortFlag("--port", "5800"), 5800);
  EXPECT_EQ(ParsePortFlag("--port", "0", /*allow_zero=*/true), 0);
  EXPECT_THROW(ParsePortFlag("--port", "0"), std::invalid_argument);
  EXPECT_THROW(ParsePortFlag("--port", "5800x"), std::invalid_argument);
  EXPECT_THROW(ParsePortFlag("--port", "70000"), std::invalid_argument);

  EXPECT_EQ(ParseIntFlag("--count", "42", 0), 42);
  EXPECT_EQ(ParseIntFlag("--offset", "-5", -10), -5);
  EXPECT_THROW(ParseIntFlag("--count", "-1", 0), std::invalid_argument);
  EXPECT_THROW(ParseIntFlag("--count", "42x", 0), std::invalid_argument);

  EXPECT_EQ(ParseUint64Flag("--session-id", "1234567890123"), 1234567890123ULL);
  EXPECT_THROW(ParseUint64Flag("--session-id", "-1"), std::invalid_argument);
  EXPECT_THROW(ParseUint64Flag("--session-id", ""), std::invalid_argument);
}

}  // namespace
}  // namespace talos::config
