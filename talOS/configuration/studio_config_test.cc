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

// REQ-DEV-56: [studio] field_glb defaults to empty, accepts non-empty paths
// without requiring file existence at parse time, and rejects empty,
// non-string, or NUL-containing values.
TEST(StudioConfigTest, FieldGlbDefaultsEmptyAndValidatesString) {
  const RobotConfig defaults = ParseRobotConfigString(kBaseToml);
  EXPECT_TRUE(defaults.studio.field_glb.empty());

  const RobotConfig relative = ParseRobotConfigString(
      std::string{kBaseToml} +
      "\n[studio]\nfield_glb = \"bazel-bin/robot/sim/field.glb\"\n");
  EXPECT_EQ(relative.studio.field_glb, "bazel-bin/robot/sim/field.glb");

  const RobotConfig absolute = ParseRobotConfigString(
      std::string{kBaseToml} +
      "\n[studio]\nfield_glb = \"/nonexistent/path/field.glb\"\n");
  EXPECT_EQ(absolute.studio.field_glb, "/nonexistent/path/field.glb");

  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nfield_glb = \"\"\n"),
               std::invalid_argument);
  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nfield_glb = 42\n"),
               std::invalid_argument);
  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nfield_glb = true\n"),
               std::invalid_argument);
  EXPECT_THROW(
      ParseRobotConfigString(std::string{kBaseToml} +
                             "\n[studio]\nfield_glb = \"bad\\u0000.glb\"\n"),
      std::invalid_argument);
}

// REQ-DEV-56: [studio] robot_glb defaults to empty, accepts non-empty paths
// without requiring file existence at parse time, and rejects empty,
// non-string, or NUL-containing values.
TEST(StudioConfigTest, RobotGlbDefaultsEmptyAndValidatesString) {
  const RobotConfig defaults = ParseRobotConfigString(kBaseToml);
  EXPECT_TRUE(defaults.studio.robot_glb.empty());

  const RobotConfig relative = ParseRobotConfigString(
      std::string{kBaseToml} +
      "\n[studio]\nrobot_glb = \"bazel-bin/robot/sim/robot.glb\"\n");
  EXPECT_EQ(relative.studio.robot_glb, "bazel-bin/robot/sim/robot.glb");

  const RobotConfig absolute = ParseRobotConfigString(
      std::string{kBaseToml} +
      "\n[studio]\nrobot_glb = \"/nonexistent/path/robot.glb\"\n");
  EXPECT_EQ(absolute.studio.robot_glb, "/nonexistent/path/robot.glb");

  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nrobot_glb = \"\"\n"),
               std::invalid_argument);
  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nrobot_glb = 42\n"),
               std::invalid_argument);
  EXPECT_THROW(ParseRobotConfigString(std::string{kBaseToml} +
                                      "\n[studio]\nrobot_glb = true\n"),
               std::invalid_argument);
  EXPECT_THROW(
      ParseRobotConfigString(std::string{kBaseToml} +
                             "\n[studio]\nrobot_glb = \"bad\\u0000.glb\"\n"),
      std::invalid_argument);
}

}  // namespace
}  // namespace talos::config
