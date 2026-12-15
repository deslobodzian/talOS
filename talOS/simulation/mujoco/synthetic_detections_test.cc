#include "talOS/simulation/mujoco/synthetic_detections.h"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/sim_vision_id.h"

namespace talos::simulation::mujoco {
namespace {

constexpr const char* kMultiCameraVisionToml = R"(
[robot]
name = "multi_cam_vision_test"
period_us = 20000
command_timeout_us = 100000

[subsystems.legacy_cam.camera]
x_m = 0.30
y_m = 0.0
z_m = 0.50
roll_rad = 0.0
pitch_rad = 0.15
yaw_rad = 0.0
fx = 600.0
fy = 600.0
cx = 640.0
cy = 360.0
width = 1280
height = 720
max_range_m = 9.0

[subsystems.vision]
period_us = 20000
camera_names = ["front_left"]

[subsystems.vision.cameras.front_left]
x_m = 0.25
y_m = 0.20
z_m = 0.55
roll_rad = 0.0
pitch_rad = -0.10
yaw_rad = 0.35
fx = 800.0
fy = 800.0
cx = 640.0
cy = 400.0
width = 1280
height = 800
max_range_m = 8.5
)";

TEST(SyntheticDetectionsConfigTest,
     ParsesLegacySubsystemAndConsolidatedVisionCameraTables) {
  const config::RobotConfig cfg =
      config::ParseRobotConfigString(kMultiCameraVisionToml);

  const VisionCamera legacy = ParseVisionCameraConfig(cfg, "legacy_cam");
  EXPECT_EQ(legacy.name, "legacy_cam");
  EXPECT_EQ(legacy.camera_id, hardware::sim::VisionCameraId("legacy_cam"));
  EXPECT_DOUBLE_EQ(legacy.pos_m[0], 0.30);
  EXPECT_DOUBLE_EQ(legacy.max_range_m, 9.0);

  const VisionCamera consolidated = ParseVisionCameraConfig(cfg, "front_left");
  EXPECT_EQ(consolidated.name, "front_left");
  EXPECT_EQ(consolidated.camera_id,
            hardware::sim::VisionCameraId("front_left"));
  EXPECT_DOUBLE_EQ(consolidated.pos_m[0], 0.25);
  EXPECT_DOUBLE_EQ(consolidated.pos_m[1], 0.20);
  EXPECT_DOUBLE_EQ(consolidated.pos_m[2], 0.55);
  EXPECT_DOUBLE_EQ(consolidated.rpy_rad[1], -0.10);
  EXPECT_DOUBLE_EQ(consolidated.rpy_rad[2], 0.35);
  EXPECT_DOUBLE_EQ(consolidated.fx_px, 800.0);
  EXPECT_DOUBLE_EQ(consolidated.fy_px, 800.0);
  EXPECT_DOUBLE_EQ(consolidated.width_px, 1280.0);
  EXPECT_DOUBLE_EQ(consolidated.height_px, 800.0);
  EXPECT_DOUBLE_EQ(consolidated.max_range_m, 8.5);

  EXPECT_THROW(ParseVisionCameraConfig(cfg, "missing_cam"),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::simulation::mujoco
