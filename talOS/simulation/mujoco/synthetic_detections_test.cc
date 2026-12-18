#include "talOS/simulation/mujoco/synthetic_detections.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/sim_vision_id.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"
#include "talOS/simulation/mujoco/world_rules.h"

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

// REQ-DEV-43: Consolidated multi-camera configs under any subsystem owner
// (e.g. [subsystems.theia.cameras.*]) resolve cleanly and duplicate camera
// names across two owners fail closed.
TEST(SyntheticDetectionsConfigTest,
     ResolvesCustomCameraOwnerAndRejectsAmbiguousCameraNames) {
  constexpr const char* kTheiaToml = R"(
[robot]
name = "theia_cam_test"
period_us = 20000
command_timeout_us = 100000

[subsystems.theia]
period_us = 20000
camera_names = ["front_left"]

[subsystems.theia.cameras.front_left]
x_m = 0.28
y_m = 0.34
z_m = 0.24
roll_rad = 0.0
pitch_rad = -0.26
yaw_rad = 0.52
fx = 910.5
fy = 910.5
cx = 640.0
cy = 360.0
width = 1280
height = 720
max_range_m = 8.0
)";
  const config::RobotConfig theia_cfg =
      config::ParseRobotConfigString(kTheiaToml);
  const VisionCamera cam = ParseVisionCameraConfig(theia_cfg, "front_left");
  EXPECT_EQ(cam.name, "front_left");
  EXPECT_DOUBLE_EQ(cam.pos_m[0], 0.28);
  EXPECT_DOUBLE_EQ(cam.pos_m[1], 0.34);
  EXPECT_DOUBLE_EQ(cam.fx_px, 910.5);

  constexpr const char* kAmbiguousToml = R"(
[robot]
name = "ambiguous_cam_test"
period_us = 20000
command_timeout_us = 100000

[subsystems.theia.cameras.front_left]
x_m = 0.28
y_m = 0.34
z_m = 0.24
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0

[subsystems.vision.cameras.front_left]
x_m = 0.10
y_m = 0.10
z_m = 0.10
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0
)";
  const config::RobotConfig dup_cfg =
      config::ParseRobotConfigString(kAmbiguousToml);
  EXPECT_THROW(ParseVisionCameraConfig(dup_cfg, "front_left"),
               std::invalid_argument);
}

TEST(SyntheticDetectionsConfigTest,
     CarriedPiecesAreExcludedFromDetectionsAndOcclusion) {
  const std::string robot_xml = plant_test::RobotXml(
      R"(<body name="chassis" pos="0 0 0.2">
           <freejoint name="root" align="false"/>
           <inertial pos="0 0 0" mass="20" diaginertia="1 1 1"/>
           <geom name="body_g" type="box" size="0.2 0.2 0.1"
                 contype="4" conaffinity="21"/>
         </body>)",
      "", R"(<default><geom contype="4" conaffinity="21"/></default>)");
  const std::string field_xml = plant_test::FieldXml(
      R"(<body name="hopper_ball" pos="2.8 2.0 0.5">
           <freejoint/><geom type="sphere" size="0.075" mass="0.2"
                             contype="2" conaffinity="15"/>
         </body>
         <body name="field_ball" pos="4.5 2.0 0.5">
           <freejoint/><geom type="sphere" size="0.075" mass="0.2"
                             contype="2" conaffinity="15"/>
         </body>)",
      "", /*dual_carpet=*/true);
  auto plant = plant_test::Make("det_carried", robot_xml, {},
                                PlantModel{.start_x_m = 2.0, .start_y_m = 2.0},
                                field_xml);
  const int hopper_ball = mj_name2id(plant->model(), mjOBJ_BODY, "hopper_ball");
  const int field_ball = mj_name2id(plant->model(), mjOBJ_BODY, "field_ball");
  ASSERT_GT(hopper_ball, 0);
  ASSERT_GT(field_ball, 0);

  class CarryRule final : public WorldRules {
   public:
    explicit CarryRule(int body) : body_(body) {}
    void Attach(const mjModel&, mjData&) override {}
    bool AfterStep(mjModel&, mjData&, uint64_t, const MatchInput&) override {
      return true;
    }
    bool IsBodyCarriedByRobot(int body_id) const noexcept override {
      return carried_ && body_id == body_;
    }
    std::string_view failure() const override { return {}; }
    int body_;
    bool carried_{false};
  };
  CarryRule carry(hopper_ball);
  plant->AddRules(carry);

  const config::RobotConfig cfg = config::ParseRobotConfigString(R"(
[robot]
name = "det_test"
period_us = 20000
command_timeout_us = 100000
[subsystems.cam.camera]
x_m = 0.20
y_m = 0.0
z_m = 0.30
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0
fx = 600.0
fy = 600.0
cx = 640.0
cy = 360.0
width = 1280
height = 720
max_range_m = 9.0
)");
  const VisionCamera cam = ParseVisionCameraConfig(cfg, "cam");
  const std::vector<SyntheticTarget> targets = {
      {.kind = SyntheticTarget::Kind::kPiece,
       .body_id = hopper_ball,
       .target_ignore_body_id = hopper_ball,
       .object_class = world::ObjectClass::GamePiece,
       .class_id = 0,
       .radius_m = 0.075},
      {.kind = SyntheticTarget::Kind::kPiece,
       .body_id = field_ball,
       .target_ignore_body_id = field_ball,
       .object_class = world::ObjectClass::GamePiece,
       .class_id = 0,
       .radius_m = 0.075},
  };
  std::vector<DetectionCandidate> scratch;
  uint64_t rays = 0;
  world::ObjectDetectionFrame frame{};
  SyntheticDetectionConfig dcfg;
  dcfg.seed = 1;
  dcfg.pixel_noise_std_px = 0.0;
  dcfg.simulate_monocular_depth = true;

  // Free: hopper_ball is detected AND occludes field_ball directly behind it.
  GenerateCameraDetections(*plant, cam, 0, 1, 1000, 1, dcfg, nullptr, targets,
                           scratch, rays, frame);
  ASSERT_EQ(frame.detection_count(), 1u);
  EXPECT_LT(frame.detections()->Get(0)->depth_m(), 1.5F);

  // Carried: hopper_ball is NOT detected and does NOT occlude field_ball!
  carry.carried_ = true;
  GenerateCameraDetections(*plant, cam, 0, 2, 2000, 2, dcfg, nullptr, targets,
                           scratch, rays, frame);
  ASSERT_EQ(frame.detection_count(), 1u);
  EXPECT_GT(frame.detections()->Get(0)->depth_m(), 2.0F);
}

}  // namespace
}  // namespace talos::simulation::mujoco
