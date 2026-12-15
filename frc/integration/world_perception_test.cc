// End-to-end multi-node black-box acceptance tests for the 3D world perception
// pipeline under talos::Sim:
//   PoseEstimate (/pose_estimator/state) + ChassisAttitude
//   (/drivetrain/state/attitude)
//   -> EgoPose3dNode (/ego_pose3d/state)
//   + ObjectDetectionFrame (/<cam>/event/detections)
//   -> WorldTrackerNode (/world/state, /world/status)
//   -> Telemetry (TLM3 /talos/telemetry flattening and budget checks).

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "frc/perception/world_tracker/camera_model.h"
#include "frc/perception/world_tracker/world_tracker_node.h"
#include "frc/pose_estimator/ego_pose3d_node.h"
#include "geometry/geometry_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "talOS/telemetry/testing.h"
#include "talOS/telemetry/wire.h"
#include "world/world_generated.h"
#include "world_tracker/topics.h"

namespace integration {
namespace {

using namespace std::chrono_literals;
using frc::perception::world_tracker::CameraIdFromName;
using frc::perception::world_tracker::CameraModel;
using frc::perception::world_tracker::CameraSpec;
using frc::perception::world_tracker::ExtractRobotTransform;
using frc::perception::world_tracker::WorldTrackerNode;
using frc::pose_estimator::EgoPose3dNode;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

constexpr double kDegToRad = std::numbers::pi / 180.0;
constexpr double kRollTiltDeg = 12.0;
constexpr double kPitchTiltDeg = -8.0;
constexpr double kCameraWidthPx = 1280.0;
constexpr double kCameraHeightPx = 720.0;
constexpr double kCameraFocalPx = 800.0;
constexpr double kCameraMaxRangeM = 12.0;
constexpr double kPieceCenterZM = 0.075;
constexpr double kRobotCenterZM = 0.25;
constexpr double kObjectiveHeightM = 1.35;

constexpr const char* kWorldPipelineToml = R"(
[robot]
name = "world_perception_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[studio]
topic = "/talos/telemetry"
pose_topic = "/pose_estimator/state"

[subsystems.pose_estimator]
period_us = 20000

[subsystems.drivetrain]
period_us = 20000

[subsystems.altitude]
period_us = 20000

[subsystems.ego_pose3d]
period_us = 20000
pose_timeout_us = 100000
attitude_timeout_us = 100000
altitude_timeout_us = 200000
max_attitude_rate_radps = 25.0

[subsystems.cam_left.camera]
x_m = 0.25
y_m = 0.28
z_m = 0.65
roll_rad = 0.0
pitch_rad = 0.15
yaw_rad = -0.15
width = 1280.0
height = 720.0
fx = 800.0
fy = 800.0
max_range_m = 12.0

[subsystems.cam_right.camera]
x_m = 0.25
y_m = -0.28
z_m = 0.65
roll_rad = 0.0
pitch_rad = 0.15
yaw_rad = 0.15
width = 1280.0
height = 720.0
fx = 800.0
fy = 800.0
max_range_m = 12.0

[subsystems.world]
period_us = 20000
cameras = ["cam_left", "cam_right"]
confirm_hits = 2
pose_timeout_us = 150000
vision_timeout_us = 200000

[subsystems.telemetry]
period_us = 20000
stale_timeout_us = 100000
)";

// Synthetic SE(2) pose publisher representing /pose_estimator/state (read-only
// to 3D perception).
class PoseEstimatePublisherNode {
 public:
  explicit PoseEstimatePublisherNode(talos::Node& node)
      : pub_{node.publish<geometry::PoseEstimate>("state")} {}

  void Send(const geometry::PoseEstimate& msg) { pub_.send(msg); }

 private:
  talos::Publisher<geometry::PoseEstimate> pub_;
};

class AttitudePublisherNode {
 public:
  explicit AttitudePublisherNode(talos::Node& node)
      : pub_{node.publish<world::ChassisAttitude>("state/attitude")} {}

  void Send(const world::ChassisAttitude& msg) { pub_.send(msg); }

 private:
  talos::Publisher<world::ChassisAttitude> pub_;
};

class AltitudePublisherNode {
 public:
  explicit AltitudePublisherNode(talos::Node& node)
      : pub_{node.publish<world::ChassisAltitude>("state")} {}

  void Send(const world::ChassisAltitude& msg) { pub_.send(msg); }

 private:
  talos::Publisher<world::ChassisAltitude> pub_;
};

// Synthetic camera publisher representing external or simulated vision output
// on
// /<cam>/event/detections.
class CameraDetectionPublisherNode {
 public:
  explicit CameraDetectionPublisherNode(talos::Node& node)
      : pub_{node.publish<world::ObjectDetectionFrame>("event/detections")} {}

  void Send(const world::ObjectDetectionFrame& msg) { pub_.send(msg); }

 private:
  talos::Publisher<world::ObjectDetectionFrame> pub_;
};

CameraModel MakeLeftCameraModel() {
  return CameraModel::FromSpec(CameraSpec{
      .name = "cam_left",
      .camera_index = 0,
      .x_m = 0.25,
      .y_m = 0.28,
      .z_m = 0.65,
      .roll_rad = 0.0,
      .pitch_rad = 0.15,
      .yaw_rad = -0.15,
      .width_px = kCameraWidthPx,
      .height_px = kCameraHeightPx,
      .fx_px = kCameraFocalPx,
      .fy_px = kCameraFocalPx,
      .max_range_m = kCameraMaxRangeM,
  });
}

CameraModel MakeRightCameraModel() {
  return CameraModel::FromSpec(CameraSpec{
      .name = "cam_right",
      .camera_index = 1,
      .x_m = 0.25,
      .y_m = -0.28,
      .z_m = 0.65,
      .roll_rad = 0.0,
      .pitch_rad = 0.15,
      .yaw_rad = 0.15,
      .width_px = kCameraWidthPx,
      .height_px = kCameraHeightPx,
      .fx_px = kCameraFocalPx,
      .fy_px = kCameraFocalPx,
      .max_range_m = kCameraMaxRangeM,
  });
}

struct ProjectedCameraTarget {
  float u_px{0.0f};
  float v_px{0.0f};
  float range_m{0.0f};
  bool in_front{false};
};

ProjectedCameraTarget ProjectIntoCamera(const CameraModel& cam,
                                        const world::Pose3d& ego_pose,
                                        const Eigen::Vector3d& p_field) {
  Eigen::Matrix3d r_fr = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_fr = Eigen::Vector3d::Zero();
  EXPECT_TRUE(ExtractRobotTransform(ego_pose, r_fr, t_fr));
  const Eigen::Vector3d p_robot = r_fr.transpose() * (p_field - t_fr);
  const Eigen::Vector3d p_cam =
      cam.mount_rotation().transpose() * (p_robot - cam.mount_translation());
  if (p_cam.x() <= 0.1) return {};
  return ProjectedCameraTarget{
      .u_px = static_cast<float>(cam.cx_px() -
                                 cam.fx_px() * (p_cam.y() / p_cam.x())),
      .v_px = static_cast<float>(cam.cy_px() -
                                 cam.fy_px() * (p_cam.z() / p_cam.x())),
      .range_m = static_cast<float>(p_cam.norm()),
      .in_front = true,
  };
}

world::ObjectDetectionFrame MakeDetFrame(
    std::uint64_t sample_time_ns, std::uint32_t camera_id, std::uint32_t seq,
    std::initializer_list<world::ObjectDetection> dets) {
  world::ObjectDetectionFrame frame{};
  frame.mutate_sample_time_ns(sample_time_ns);
  frame.mutate_camera_id(camera_id);
  frame.mutate_detection_count(static_cast<std::uint32_t>(dets.size()));
  frame.mutate_sequence_count(seq);
  frame.mutate_valid(true);
  auto* arr = frame.mutable_detections();
  std::uint32_t idx = 0;
  for (const auto& det : dets) {
    arr->Mutate(idx++, det);
  }
  return frame;
}

std::optional<world::WorldObject> FindObjectByClass(
    const world::WorldState& state, world::ObjectClass object_class) {
  for (std::uint32_t i = 0; i < state.object_count(); ++i) {
    const world::WorldObject* obj = state.objects()->Get(i);
    if (obj->object_class() == object_class) {
      return *obj;
    }
  }
  return std::nullopt;
}

struct WorldPerceptionFixture {
  Sim sim{Sim::FromToml(kWorldPipelineToml)};
  PoseEstimatePublisherNode& pose_est =
      sim.add<PoseEstimatePublisherNode>("pose_estimator");
  AttitudePublisherNode& attitude =
      sim.add<AttitudePublisherNode>("drivetrain");
  AltitudePublisherNode& altitude = sim.add<AltitudePublisherNode>("altitude");
  EgoPose3dNode& ego_pose = sim.add<EgoPose3dNode>("ego_pose3d");
  CameraDetectionPublisherNode& cam_left =
      sim.add<CameraDetectionPublisherNode>("cam_left");
  CameraDetectionPublisherNode& cam_right =
      sim.add<CameraDetectionPublisherNode>("cam_right");
  WorldTrackerNode& world = sim.add<WorldTrackerNode>("world");

  CameraModel left_model = MakeLeftCameraModel();
  CameraModel right_model = MakeRightCameraModel();

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim.now().nanos());
  }

  void PublishTiltedEgoInputs(std::uint64_t t_ns, double x_m, double y_m,
                              double z_m, double roll_rad, double pitch_rad,
                              double yaw_rad) {
    pose_est.Send(geometry::PoseEstimate(
        t_ns, geometry::Pose2d(x_m, y_m, yaw_rad),
        geometry::Twist2d(0.0, 0.0, 0.0), true, true, 0u, 0u));
    attitude.Send(world::ChassisAttitude(t_ns, roll_rad, pitch_rad, true));
    altitude.Send(world::ChassisAltitude(t_ns, z_m, 0.0, true));
  }
};

// REQ-CONTRACT-25, REQ-CONTRACT-26: End-to-end 3D perception pipeline un-tilts
// detections under rolled/pitched EgoPose3d, confirms tracks across
// floor-plane, monocular depth, and 2-camera triangulation, estimates object
// velocities, and leaves /pose_estimator/state untouched as the SE(2) control
// state.
TEST(WorldPerceptionIntegration,
     TiltedEgoPipelineTracksAllClassesAcrossDepthModes) {
  WorldPerceptionFixture f;
  // Add Telemetry node as well to verify full graph compatibility.
  talos::telemetry::AddTelemetry(f.sim, "telemetry");

  const double robot_x_m = 2.5;
  const double robot_y_m = 3.0;
  const double robot_z_m = 0.14;
  const double roll_rad = kRollTiltDeg * kDegToRad;
  const double pitch_rad = kPitchTiltDeg * kDegToRad;
  const double yaw_rad = 0.15;

  // Targets in blue-origin field frame:
  // 1. Moving GamePiece (floor plane via cam_left only, +0.8 m/s in +Y)
  // 2. RobotBlue (monocular depth via cam_right only)
  // 3. RobotRed (floor plane via cam_right only)
  // 4. Elevated FieldObjective (2-cam triangulation across cam_left &
  // cam_right)
  const Eigen::Vector3d blue_robot_pos(6.2, 1.8, kRobotCenterZM);
  const Eigen::Vector3d red_robot_pos(7.0, 2.7, kRobotCenterZM);
  const Eigen::Vector3d objective_pos(6.5, 3.6, kObjectiveHeightM);

  const double piece_x0 = 5.4;
  const double piece_y0 = 3.4;
  const double piece_vy_mps = 0.8;

  // Step 0 settles initial node startup; then run 6 frames at 20 ms cadence.
  f.sim.step(20ms);
  for (int tick = 0; tick < 6; ++tick) {
    const std::uint64_t t_ns = f.NowNs();
    const double dt_s = 0.02 * static_cast<double>(tick);
    const Eigen::Vector3d piece_pos(piece_x0, piece_y0 + piece_vy_mps * dt_s,
                                    kPieceCenterZM);

    f.PublishTiltedEgoInputs(t_ns, robot_x_m, robot_y_m, robot_z_m, roll_rad,
                             pitch_rad, yaw_rad);
    // Advance one microstep or let EgoPose3dNode produce Pose3d in the same
    // tick before cameras fire, or step in sync at t_ns.
    const world::Pose3d expected_ego(t_ns, robot_x_m, robot_y_m, robot_z_m,
                                     roll_rad, pitch_rad, yaw_rad, 0.0, 0.0,
                                     0.0, 0.0, 0.0, 0.0, true, true, true);

    const ProjectedCameraTarget left_piece =
        ProjectIntoCamera(f.left_model, expected_ego, piece_pos);
    const ProjectedCameraTarget left_obj =
        ProjectIntoCamera(f.left_model, expected_ego, objective_pos);
    ASSERT_TRUE(left_piece.in_front);
    ASSERT_TRUE(left_obj.in_front);

    const ProjectedCameraTarget right_blue =
        ProjectIntoCamera(f.right_model, expected_ego, blue_robot_pos);
    const ProjectedCameraTarget right_red =
        ProjectIntoCamera(f.right_model, expected_ego, red_robot_pos);
    const ProjectedCameraTarget right_obj =
        ProjectIntoCamera(f.right_model, expected_ego, objective_pos);
    ASSERT_TRUE(right_blue.in_front);
    ASSERT_TRUE(right_red.in_front);
    ASSERT_TRUE(right_obj.in_front);

    f.cam_left.Send(MakeDetFrame(
        t_ns, CameraIdFromName("cam_left"), static_cast<std::uint32_t>(tick),
        {
            world::ObjectDetection(0.93f, left_piece.u_px, left_piece.v_px,
                                   24.0f, 24.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
                                   world::ObjectClass::GamePiece, false, false,
                                   true),
            world::ObjectDetection(0.96f, left_obj.u_px, left_obj.v_px, 48.0f,
                                   64.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9u,
                                   world::ObjectClass::FieldObjective, false,
                                   false, true),
        }));

    f.cam_right.Send(MakeDetFrame(
        t_ns, CameraIdFromName("cam_right"), static_cast<std::uint32_t>(tick),
        {
            world::ObjectDetection(0.91f, right_blue.u_px, right_blue.v_px,
                                   72.0f, 72.0f, 0.0f, 0.0f, right_blue.range_m,
                                   0.04f, 101u, world::ObjectClass::RobotBlue,
                                   true, false, true),
            world::ObjectDetection(0.89f, right_red.u_px, right_red.v_px, 68.0f,
                                   68.0f, 0.0f, 0.0f, 0.0f, 0.0f, 202u,
                                   world::ObjectClass::RobotRed, false, false,
                                   true),
            world::ObjectDetection(0.95f, right_obj.u_px, right_obj.v_px, 48.0f,
                                   64.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9u,
                                   world::ObjectClass::FieldObjective, false,
                                   false, true),
        }));

    f.sim.step(20ms);
  }

  // Verify /pose_estimator/state SE(2) contract was never altered or blocked.
  const auto se2 =
      f.sim.latest<geometry::PoseEstimate>("/pose_estimator/state");
  ASSERT_TRUE(se2.has_value());
  EXPECT_TRUE(se2->valid());
  EXPECT_DOUBLE_EQ(se2->pose().x_m(), robot_x_m);
  EXPECT_DOUBLE_EQ(se2->pose().y_m(), robot_y_m);
  EXPECT_DOUBLE_EQ(se2->pose().yaw_rad(), yaw_rad);

  // Verify /ego_pose3d/state fused 6-DoF roll/pitch/z.
  const auto ego = f.sim.latest<world::Pose3d>("/ego_pose3d/state");
  ASSERT_TRUE(ego.has_value());
  EXPECT_TRUE(ego->valid());
  EXPECT_TRUE(ego->attitude_valid());
  EXPECT_TRUE(ego->altitude_valid());
  EXPECT_NEAR(ego->roll_rad(), roll_rad, 1e-12);
  EXPECT_NEAR(ego->pitch_rad(), pitch_rad, 1e-12);
  EXPECT_DOUBLE_EQ(ego->z_m(), robot_z_m);

  // Verify /world/state and /world/status.
  const auto world_state =
      f.sim.latest<world::WorldState>(::world_tracker::topics::kState);
  const auto world_status =
      f.sim.latest<world::WorldTrackerStatus>(::world_tracker::topics::kStatus);
  ASSERT_TRUE(world_state.has_value());
  ASSERT_TRUE(world_status.has_value());
  EXPECT_TRUE(world_state->valid());
  EXPECT_TRUE(world_state->pose_valid());
  EXPECT_FALSE(world_status->alert_warning_pose_stale());
  EXPECT_FALSE(world_status->alert_warning_vision_stale());
  EXPECT_EQ(world_state->object_count(), 4u);
  EXPECT_EQ(world_status->active_track_count(), 4u);

  // 1. Moving GamePiece (GeometryPrior, cam_left bit 0)
  const auto piece =
      FindObjectByClass(*world_state, world::ObjectClass::GamePiece);
  ASSERT_TRUE(piece.has_value());
  EXPECT_EQ(piece->tracking_state(), world::TrackingState::Confirmed);
  EXPECT_EQ(piece->depth_source(), world::DepthSource::GeometryPrior);
  EXPECT_EQ(piece->source_mask(), 0b01u);
  const double expected_piece_y = piece_y0 + piece_vy_mps * (0.02 * 5.0);
  EXPECT_NEAR(piece->x_m(), piece_x0, 0.12);
  EXPECT_NEAR(piece->y_m(), expected_piece_y, 0.12);
  EXPECT_NEAR(piece->z_m(), kPieceCenterZM, 0.05);
  EXPECT_GT(piece->vy_mps(), 0.25f);

  // 2. RobotBlue (MonocularDepth, cam_right bit 1)
  const auto blue =
      FindObjectByClass(*world_state, world::ObjectClass::RobotBlue);
  ASSERT_TRUE(blue.has_value());
  EXPECT_EQ(blue->tracking_state(), world::TrackingState::Confirmed);
  EXPECT_EQ(blue->depth_source(), world::DepthSource::MonocularDepth);
  EXPECT_EQ(blue->source_mask(), 0b10u);
  EXPECT_NEAR(blue->x_m(), blue_robot_pos.x(), 0.05);
  EXPECT_NEAR(blue->y_m(), blue_robot_pos.y(), 0.05);
  EXPECT_NEAR(blue->z_m(), blue_robot_pos.z(), 0.05);

  // 3. RobotRed (GeometryPrior, cam_right bit 1)
  const auto red =
      FindObjectByClass(*world_state, world::ObjectClass::RobotRed);
  ASSERT_TRUE(red.has_value());
  EXPECT_EQ(red->tracking_state(), world::TrackingState::Confirmed);
  EXPECT_EQ(red->depth_source(), world::DepthSource::GeometryPrior);
  EXPECT_EQ(red->source_mask(), 0b10u);
  EXPECT_NEAR(red->x_m(), red_robot_pos.x(), 0.08);
  EXPECT_NEAR(red->y_m(), red_robot_pos.y(), 0.08);
  EXPECT_NEAR(red->z_m(), red_robot_pos.z(), 0.05);

  // 4. Elevated FieldObjective (MultiCameraTriangulation, both bits 0b11, no
  // ghost)
  const auto obj =
      FindObjectByClass(*world_state, world::ObjectClass::FieldObjective);
  ASSERT_TRUE(obj.has_value());
  EXPECT_EQ(obj->tracking_state(), world::TrackingState::Confirmed);
  EXPECT_EQ(obj->depth_source(), world::DepthSource::MultiCameraTriangulation);
  EXPECT_EQ(obj->source_mask(), 0b11u);
  EXPECT_NEAR(obj->x_m(), objective_pos.x(), 0.08);
  EXPECT_NEAR(obj->y_m(), objective_pos.y(), 0.08);
  EXPECT_NEAR(obj->z_m(), objective_pos.z(), 0.08);
}

// REQ-CONTRACT-25, REQ-SAFE-35: Non-finite or stale ChassisAttitude falls back
// cleanly in EgoPose3dNode (roll=pitch=0, attitude_valid=false) without
// affecting /pose_estimator/state, and non-finite detections are rejected
// fail-closed by WorldTrackerNode.
TEST(WorldPerceptionIntegration,
     StaleOrNonFiniteAttitudeAndBadDetectionsFailClosed) {
  WorldPerceptionFixture f;
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const float kNaNf = std::numeric_limits<float>::quiet_NaN();

  f.sim.step(20ms);
  const std::uint64_t t0 = f.NowNs();
  f.PublishTiltedEgoInputs(t0, 3.0, 2.0, 0.20, kRollTiltDeg * kDegToRad,
                           kPitchTiltDeg * kDegToRad, 0.0);
  f.sim.step(20ms);

  const auto ego_valid = f.sim.latest<world::Pose3d>("/ego_pose3d/state");
  ASSERT_TRUE(ego_valid.has_value());
  ASSERT_TRUE(ego_valid->attitude_valid());

  // 1. Inject non-finite attitude -> EgoPose3dNode clears attitude_valid and
  // zeroes roll/pitch while /pose_estimator/state remains valid and untouched.
  const std::uint64_t t1 = f.NowNs();
  f.pose_est.Send(geometry::PoseEstimate(t1, geometry::Pose2d(3.2, 2.1, 0.2),
                                         geometry::Twist2d(0.0, 0.0, 0.0), true,
                                         true, 0u, 0u));
  f.attitude.Send(world::ChassisAttitude(t1, kNaN, 0.1, true));
  f.sim.step(20ms);

  const auto ego_bad_att = f.sim.latest<world::Pose3d>("/ego_pose3d/state");
  ASSERT_TRUE(ego_bad_att.has_value());
  EXPECT_TRUE(ego_bad_att->valid());
  EXPECT_FALSE(ego_bad_att->attitude_valid());
  EXPECT_DOUBLE_EQ(ego_bad_att->roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(ego_bad_att->pitch_rad(), 0.0);
  EXPECT_DOUBLE_EQ(ego_bad_att->x_m(), 3.2);

  const auto se2 =
      f.sim.latest<geometry::PoseEstimate>("/pose_estimator/state");
  ASSERT_TRUE(se2.has_value());
  EXPECT_TRUE(se2->valid());
  EXPECT_DOUBLE_EQ(se2->pose().x_m(), 3.2);

  // 2. Restore attitude, then let attitude go stale (> 100 ms) while
  // refreshing /pose_estimator/state -> clean fallback to flat attitude.
  const std::uint64_t t2 = f.NowNs();
  f.pose_est.Send(geometry::PoseEstimate(t2, geometry::Pose2d(3.3, 2.1, 0.2),
                                         geometry::Twist2d(0.0, 0.0, 0.0), true,
                                         true, 0u, 0u));
  f.attitude.Send(world::ChassisAttitude(t2, 0.15, -0.1, true));
  f.sim.step(20ms);
  ASSERT_TRUE(
      f.sim.latest<world::Pose3d>("/ego_pose3d/state")->attitude_valid());

  f.sim.step(120ms);
  const std::uint64_t t3 = f.NowNs();
  f.pose_est.Send(geometry::PoseEstimate(t3, geometry::Pose2d(3.4, 2.1, 0.2),
                                         geometry::Twist2d(0.0, 0.0, 0.0), true,
                                         true, 0u, 0u));
  f.sim.step(20ms);

  const auto ego_stale_att = f.sim.latest<world::Pose3d>("/ego_pose3d/state");
  ASSERT_TRUE(ego_stale_att.has_value());
  EXPECT_TRUE(ego_stale_att->valid());
  EXPECT_FALSE(ego_stale_att->attitude_valid());
  EXPECT_DOUBLE_EQ(ego_stale_att->roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(ego_stale_att->pitch_rad(), 0.0);

  // 3. Inject non-finite pixel and invalid negative monocular depth -> rejected
  // fail-closed with zero NaNs in /world/state.
  const std::uint64_t t4 = f.NowNs();
  f.pose_est.Send(geometry::PoseEstimate(t4, geometry::Pose2d(3.4, 2.1, 0.2),
                                         geometry::Twist2d(0.0, 0.0, 0.0), true,
                                         true, 0u, 0u));
  f.cam_left.Send(MakeDetFrame(
      t4, CameraIdFromName("cam_left"), 1u,
      {
          world::ObjectDetection(0.9f, kNaNf, 360.0f, 30.0f, 30.0f, 0.0f, 0.0f,
                                 0.0f, 0.0f, 1u, world::ObjectClass::GamePiece,
                                 false, false, true),
          world::ObjectDetection(0.9f, 640.0f, 360.0f, 30.0f, 30.0f, 0.0f, 0.0f,
                                 -2.0f, 0.1f, 2u, world::ObjectClass::RobotBlue,
                                 true, false, true),
      }));
  f.sim.step(20ms);

  const auto world_state =
      f.sim.latest<world::WorldState>(::world_tracker::topics::kState);
  const auto world_status =
      f.sim.latest<world::WorldTrackerStatus>(::world_tracker::topics::kStatus);
  ASSERT_TRUE(world_state.has_value());
  ASSERT_TRUE(world_status.has_value());
  EXPECT_EQ(world_state->object_count(), 0u);
  EXPECT_EQ(world_status->accepted_detection_count(), 0u);
  EXPECT_EQ(world_status->rejected_detection_count(), 2u);
}

// REQ-DEV-56, REQ-CONTRACT-28: TLM3 telemetry flattens /world/state,
// /world/status, /ego_pose3d/state, and /drivetrain/state/attitude well below
// kMaxChannels (2048) and slot_count (64) while skipping event topics.
TEST(WorldPerceptionIntegration, TelemetryFlattensWorldTopicsWithinTlm3Budget) {
  static_assert(std::is_trivially_copyable_v<world::WorldState>);
  static_assert(sizeof(world::WorldState) == 2072);
  static_assert(sizeof(geometry::PoseEstimate) == 72);

  WorldPerceptionFixture f;
  talos::telemetry::AddTelemetry(f.sim, "telemetry");

  f.sim.step(20ms);
  const std::uint64_t t_ns = f.NowNs();
  f.PublishTiltedEgoInputs(t_ns, 2.0, 4.0, 0.1, 0.05, -0.04, 0.0);
  const world::Pose3d ego_pose(t_ns, 2.0, 4.0, 0.1, 0.05, -0.04, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, true, true, true);
  const ProjectedCameraTarget target = ProjectIntoCamera(
      f.left_model, ego_pose, Eigen::Vector3d(5.0, 4.0, kPieceCenterZM));
  ASSERT_TRUE(target.in_front);
  f.cam_left.Send(MakeDetFrame(
      t_ns, CameraIdFromName("cam_left"), 1u,
      {world::ObjectDetection(
          0.95f, target.u_px, target.v_px, 24.0f, 24.0f, 0.0f, 0.0f, 0.0f, 0.0f,
          1u, world::ObjectClass::GamePiece, false, false, true)}));
  f.sim.step(20ms);

  const std::optional<std::vector<std::byte>> tlm_bytes =
      f.sim.latest_bytes("/talos/telemetry");
  ASSERT_TRUE(tlm_bytes.has_value());
  const std::string_view payload = talos::telemetry_wire::payload(*tlm_bytes);
  ASSERT_EQ(payload.size(), tlm_bytes->size());
  flatbuffers::Verifier verifier{
      reinterpret_cast<const std::uint8_t*>(payload.data()), payload.size()};
  ASSERT_TRUE(Talos::Telemetry::VerifySizePrefixedFrameBuffer(verifier));

  const Talos::Telemetry::Frame* frame =
      Talos::Telemetry::GetSizePrefixedFrame(payload.data());
  ASSERT_NE(frame, nullptr);
  EXPECT_EQ(frame->dictionary(), nullptr);
  EXPECT_TRUE(frame->keyframe());
  EXPECT_LE(frame->channel_count(), talos::telemetry_wire::kMaxChannels);
  // WorldState (~516) + Pose3d (16) + PoseEstimate (11) + Attitude (3) +
  // Altitude (3) + Status (5) + pose/valid (1) ~= 555 channels; event topics
  // (/cam_*/event/detections) contribute 0 TLM3 channels.
  EXPECT_LT(frame->channel_count(), 650u);
  EXPECT_LT(frame->page_count(), talos::telemetry_wire::slot_count);
  ASSERT_NE(frame->chassis(), nullptr);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 2.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->y(), 4.0);
}

// REQ-RT-06: Steady-state EgoPose3dNode and WorldTrackerNode pipeline ticks
// perform zero heap allocations.
TEST(WorldPerceptionIntegration, SteadyStateChainDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  WorldPerceptionFixture f;
  f.sim.step(20ms);

  const world::Pose3d nominal_ego(0ULL, 2.0, 4.0, 0.1, 0.05, -0.05, 0.0, 0.0,
                                  0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  const ProjectedCameraTarget piece = ProjectIntoCamera(
      f.left_model, nominal_ego, Eigen::Vector3d(5.0, 4.0, kPieceCenterZM));
  ASSERT_TRUE(piece.in_front);

  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t_ns = f.NowNs();
    f.PublishTiltedEgoInputs(t_ns, 2.0, 4.0, 0.1, 0.05, -0.05, 0.0);
    f.cam_left.Send(MakeDetFrame(
        t_ns, CameraIdFromName("cam_left"), static_cast<std::uint32_t>(i),
        {world::ObjectDetection(
            0.9f, piece.u_px, piece.v_px, 24.0f, 24.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            1u, world::ObjectClass::GamePiece, false, false, true)}));
    f.sim.step(20ms);
  }

  for (int i = 4; i < 8; ++i) {
    const std::uint64_t t_ns = f.NowNs();
    f.PublishTiltedEgoInputs(t_ns, 2.0, 4.0, 0.1, 0.05, -0.05, 0.0);
    f.cam_left.Send(MakeDetFrame(
        t_ns, CameraIdFromName("cam_left"), static_cast<std::uint32_t>(i),
        {world::ObjectDetection(
            0.9f, piece.u_px, piece.v_px, 24.0f, 24.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            1u, world::ObjectClass::GamePiece, false, false, true)}));

    AllocationProbe probe;
    probe.start();
    f.sim.step(20ms);
    const std::uint64_t allocs = probe.stop();
    EXPECT_EQ(allocs, 0u) << probe.sites();
  }
}

}  // namespace
}  // namespace integration
