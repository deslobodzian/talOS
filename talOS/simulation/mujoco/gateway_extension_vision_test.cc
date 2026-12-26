// Synthetic vision grazing-angle cutoff and tag-ID bounds checks for
// MujocoGatewayExtension.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <stdexcept>
#include <string>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"
#include "world/world_generated.h"

namespace talos::simulation::mujoco {
namespace {

constexpr const char* kSimpleChassisXml = R"(<mujoco model="vision_chassis">
  <compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="chassis" pos="0 0 0.25">
      <freejoint name="chassis_joint" align="false"/>
      <inertial pos="0 0 0" mass="20" diaginertia="1 1 1"/>
      <geom name="body_box" type="box" size="0.3 0.3 0.2"
            friction="0.8 0.005 0.0001"/>
    </body>
  </worldbody>
</mujoco>)";

constexpr char kVisionRobotToml[] = R"(
[robot]
name = "vision_grazing"
period_us = 5000
command_timeout_us = 100000

[subsystems.front_cam.camera]
x_m = 0.25
y_m = 0.0
z_m = 0.75
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0
hfov_rad = 1.2
vfov_rad = 0.8
max_range_m = 8.0

[simulation.mujoco]
robot_model = "chassis.xml"

[simulation.mujoco.vision]
field_layout = "tags.json"
tag_size_m = 0.1651
cameras = ["front_cam"]
)";

// REQ-DEV-54: AprilTag visibility drops steep grazing-angle tags (> 75 deg off
// surface normal) while accepting normal oblique views (<= 60 deg), and
// Configure fails closed on tag IDs > 64 that exceed the 64-bit visibility
// mask.
TEST(MujocoGatewayExtension, VisionDropsGrazingTagsAndRefusesOutOfRangeTagIds) {
  InstallMujocoProcessHandlers();
  const auto dir =
      std::filesystem::path(::testing::TempDir()) / "ext_vision_grazing";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "chassis.xml") << kSimpleChassisXml;

  // Camera sits at (2.25, 2.0, 0.75) facing +X; both tags sit at (5.0, 2.0,
  // 0.75) so vector from tag to camera is (-1, 0, 0).
  // Tag 1 normal yaw = 120 deg -> angle to (-1, 0, 0) is 60 deg (visible).
  // Tag 2 normal yaw = 98 deg  -> angle to (-1, 0, 0) is 82 deg (grazing).
  constexpr double kRadPerDeg = std::numbers::pi / 180.0;
  const double yaw1 = 120.0 * kRadPerDeg;
  const double yaw2 = 98.0 * kRadPerDeg;
  std::ofstream(dir / "tags.json")
      << "{\"field\":{\"length\":16.0,\"width\":8.0},\"tags\":["
      << "{\"ID\":1,\"pose\":{\"translation\":{\"x\":5.0,\"y\":2.0,\"z\":0.75},"
      << "\"rotation\":{\"quaternion\":{\"W\":" << std::cos(0.5 * yaw1)
      << ",\"X\":0.0,\"Y\":0.0,\"Z\":" << std::sin(0.5 * yaw1) << "}}}},"
      << "{\"ID\":2,\"pose\":{\"translation\":{\"x\":5.0,\"y\":2.0,\"z\":0.75},"
      << "\"rotation\":{\"quaternion\":{\"W\":" << std::cos(0.5 * yaw2)
      << ",\"X\":0.0,\"Y\":0.0,\"Z\":" << std::sin(0.5 * yaw2) << "}}}}]}";

  std::ofstream(dir / "robot.toml") << kVisionRobotToml;
  const config::RobotConfig cfg =
      config::ParseRobotConfig((dir / "robot.toml").string());
  MujocoGatewayExtension ext({.tests_only_skip_writes = true});
  hardware::sim::PhysicsOptions opts{.start_x_m = 2.0, .start_y_m = 2.0};
  hardware::sim::PhysicsSimBackend backend(opts);
  backend.SetLocalMotorTypes(cfg.hardware);
  ext.Configure(cfg, opts, backend);
  ext.AfterTick(5000);
  const uint64_t mask = ext.vision_visibility().visible_tag_mask()->Get(0);
  EXPECT_NE(mask & (uint64_t{1} << 0), 0u) << "60 deg tag must be visible";
  EXPECT_EQ(mask & (uint64_t{1} << 1), 0u)
      << "82 deg grazing tag must be dropped";

  // Tag ID > 64 fails closed at Configure instead of silent bitmask truncation.
  std::ofstream(dir / "bad_id_tags.json")
      << R"({"tags":[{"ID":65,"pose":{"translation":{"x":5.0,"y":2.0,"z":0.75},
              "rotation":{"quaternion":{"W":0.0,"X":0.0,"Y":0.0,"Z":1.0}}}}]})";
  config::RobotConfig bad_id_cfg = cfg;
  bad_id_cfg.simulation.mujoco->vision->field_layout =
      (dir / "bad_id_tags.json").string();
  MujocoGatewayExtension bad_ext({.tests_only_skip_writes = true});
  hardware::sim::PhysicsSimBackend bad_backend(opts);
  bad_backend.SetLocalMotorTypes(bad_id_cfg.hardware);
  EXPECT_THROW(bad_ext.Configure(bad_id_cfg, opts, bad_backend),
               std::invalid_argument);
}

// REQ-DEV-54: a layout measured from the Blue wall's corner, as WPILib's are up
// to 2026, puts its tags where the field's centre-origin model has them.
TEST(MujocoGatewayExtension, VisionReadsLayoutsMeasuredFromTheBlueWall) {
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / "ext_vision_blue_wall";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "chassis.xml") << kSimpleChassisXml;
  // On a 16 x 8 m field, field-centre (5, 2) facing -X is corner (3, 2) facing
  // +X; the second tag only shows which origin the file has.
  const auto tags = [](const std::string& origin, const std::string& dims) {
    return "{" + origin + dims + R"("tags":[
      {"ID":1,"pose":{"translation":{"x":3.0,"y":2.0,"z":0.75},
       "rotation":{"quaternion":{"W":1.0,"X":0.0,"Y":0.0,"Z":0.0}}}},
      {"ID":2,"pose":{"translation":{"x":15.0,"y":7.0,"z":0.75},
       "rotation":{"quaternion":{"W":1.0,"X":0.0,"Y":0.0,"Z":0.0}}}}]})";
  };
  const std::string dims = R"("field":{"length":16.0,"width":8.0},)";
  std::ofstream(dir / "tags.json") << tags("", dims);
  std::ofstream(dir / "robot.toml") << kVisionRobotToml;
  const config::RobotConfig cfg =
      config::ParseRobotConfig((dir / "robot.toml").string());
  const auto visible = [&](const std::string& layout) {
    std::ofstream(dir / "tags.json") << layout;
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    const hardware::sim::PhysicsOptions opts{.start_x_m = 2.0,
                                             .start_y_m = 2.0};
    hardware::sim::PhysicsSimBackend backend(opts);
    backend.SetLocalMotorTypes(cfg.hardware);
    ext.Configure(cfg, opts, backend);
    ext.AfterTick(5000);
    return ext.vision_visibility().visible_tag_mask()->Get(0);
  };
  EXPECT_EQ(visible(tags("", dims)), 1u) << "inferred from the coordinates";
  EXPECT_EQ(visible(tags(R"("origin":"blue_wall",)", dims)), 1u);
  EXPECT_EQ(visible(tags(R"("origin":"field_center",)", dims)), 0u);
  EXPECT_THROW(visible(tags(R"("origin":"blue_wall",)", "")),
               std::invalid_argument);
  EXPECT_THROW(visible(tags(R"("origin":"red_wall",)", dims)),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::simulation::mujoco
