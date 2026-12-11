// Tests for [studio] config parsing (REQ-SAFE-35, REQ-SAFE-49).

#include <gtest/gtest.h>

#include <stdexcept>

#include "talOS/configuration/config_parser.h"

namespace talos::config {
namespace {

constexpr const char* kBaseToml = R"(
[robot]
name = "studio_cfg_test"
period_us = 10000

[subsystems.drive.motors.m]
can_id = 1
)";

// REQ-SAFE-35, REQ-SAFE-49: allow_disabled_writes defaults to false and only
// turns on with an explicit boolean true under [studio].
TEST(StudioConfigTest, AllowDisabledWritesDefaultsFalseAndParsesBool) {
  const RobotConfig defaults = ParseRobotConfigString(kBaseToml);
  EXPECT_FALSE(defaults.studio.allow_disabled_writes);

  const RobotConfig enabled = ParseRobotConfigString(
      std::string{kBaseToml} + "\n[studio]\nallow_disabled_writes = true\n");
  EXPECT_TRUE(enabled.studio.allow_disabled_writes);

  const RobotConfig disabled = ParseRobotConfigString(
      std::string{kBaseToml} + "\n[studio]\nallow_disabled_writes = false\n");
  EXPECT_FALSE(disabled.studio.allow_disabled_writes);

  EXPECT_THROW(
      ParseRobotConfigString(std::string{kBaseToml} +
                             "\n[studio]\nallow_disabled_writes = \"yes\"\n"),
      std::invalid_argument);
}

}  // namespace
}  // namespace talos::config
