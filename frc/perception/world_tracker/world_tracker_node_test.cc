#include "frc/perception/world_tracker/world_tracker_node.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>

#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "world/world_generated.h"
#include "world_tracker/topics.h"

namespace frc::perception::world_tracker {
namespace {

using namespace std::chrono_literals;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

constexpr const char* kTrackerToml = R"(
[robot]
name = "world_tracker_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[subsystems.front_camera.camera]
x_m = 0.25
y_m = 0.0
z_m = 0.60
roll_rad = 0.0
pitch_rad = 0.20
yaw_rad = 0.0
hfov_rad = 1.2
vfov_rad = 0.8
max_range_m = 10.0

[subsystems.world]
period_us = 20000
cameras = ["front_camera"]
confirm_hits = 2
pose_timeout_us = 150000
vision_timeout_us = 200000
)";

world::ObjectDetectionFrame MakeCenterPieceFrame(std::uint64_t sample_time_ns,
                                                 std::uint32_t camera_id,
                                                 std::uint32_t seq) {
  world::ObjectDetectionFrame frame{};
  frame.mutate_sample_time_ns(sample_time_ns);
  frame.mutate_camera_id(camera_id);
  frame.mutate_detection_count(1u);
  frame.mutate_sequence_count(seq);
  frame.mutate_valid(true);
  frame.mutable_detections()->Mutate(
      0u, world::ObjectDetection(
              0.92f, 640.0f, 360.0f, 40.0f, 40.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u,
              world::ObjectClass::GamePiece, false, false, true));
  return frame;
}

class WorldTrackerNodeTest : public ::testing::Test {
 protected:
  WorldTrackerNodeTest()
      : sim_(Sim::FromToml(kTrackerToml)),
        node_(sim_.add<WorldTrackerNode>("world")) {}

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  world::WorldState State() {
    auto s = sim_.latest<world::WorldState>(::world_tracker::topics::kState);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  world::WorldTrackerStatus Status() {
    auto s = sim_.latest<world::WorldTrackerStatus>(
        ::world_tracker::topics::kStatus);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  WorldTrackerNode& node_;
};

// REQ-CONTRACT-25: publishes /world/state and /world/status every tick, fuses
// Pose3d + ObjectDetectionFrame into tracked WorldObjects, and raises/clears
// pose/vision stale alerts without latching.
TEST_F(WorldTrackerNodeTest, FusesDetectionsAndUpdatesHealthAlerts) {
  sim_.step(20ms);
  const auto initial_state = State();
  const auto initial_status = Status();
  EXPECT_FALSE(initial_state.valid());
  EXPECT_FALSE(initial_state.pose_valid());
  EXPECT_EQ(initial_state.object_count(), 0u);
  EXPECT_TRUE(initial_status.alert_warning_pose_stale());

  const std::uint32_t cam_id = CameraIdFromName("front_camera");
  for (std::uint32_t i = 0; i < 2; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/ego_pose3d/state",
                 world::Pose3d(t, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, true, true, true));
    sim_.publish("/front_camera/event/detections",
                 MakeCenterPieceFrame(t, cam_id, i));
    sim_.step(20ms);
  }

  const auto active_state = State();
  const auto active_status = Status();
  EXPECT_TRUE(active_state.valid());
  EXPECT_TRUE(active_state.pose_valid());
  ASSERT_EQ(active_state.object_count(), 1u);
  const world::WorldObject& obj = *active_state.objects()->Get(0);
  EXPECT_EQ(obj.object_class(), world::ObjectClass::GamePiece);
  EXPECT_EQ(obj.tracking_state(), world::TrackingState::Confirmed);
  EXPECT_EQ(obj.depth_source(), world::DepthSource::GeometryPrior);
  EXPECT_EQ(obj.source_mask(), 1u);
  // Camera at x=2.25, z=0.60 pitched down 0.20 rad -> piece at z=0.075 is at
  // x ~= 2.25 + (0.60 - 0.075) / tan(0.20) ~= 4.84 m.
  EXPECT_NEAR(obj.x_m(), 2.25 + (0.60 - 0.075) / std::tan(0.20), 0.1);
  EXPECT_NEAR(obj.y_m(), 3.0, 0.05);
  EXPECT_FALSE(active_status.alert_warning_pose_stale());
  EXPECT_FALSE(active_status.alert_warning_vision_stale());
  EXPECT_EQ(active_status.accepted_detection_count(), 2u);

  // Advance past pose_timeout_us (150 ms) and vision_timeout_us (200 ms) ->
  // both stale alerts activate.
  sim_.step(220ms);
  const auto stale_status = Status();
  EXPECT_TRUE(stale_status.alert_warning_pose_stale());
  EXPECT_TRUE(stale_status.alert_warning_vision_stale());
  EXPECT_FALSE(State().valid());

  // Fresh pose + detection clears both alerts immediately.
  const std::uint64_t t_rec = NowNs();
  sim_.publish("/ego_pose3d/state",
               world::Pose3d(t_rec, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, true, true, true));
  sim_.publish("/front_camera/event/detections",
               MakeCenterPieceFrame(t_rec, cam_id, 99u));
  sim_.step(20ms);
  EXPECT_FALSE(Status().alert_warning_pose_stale());
  EXPECT_FALSE(Status().alert_warning_vision_stale());
}

// REQ-CONTRACT-18: missing camera subsystem or bad extrinsic throws at
// construction.
TEST(WorldTrackerNodeConfigTest, RejectsMissingCameraSubsystem) {
  std::string bad_toml = kTrackerToml;
  const std::size_t pos = bad_toml.find("front_camera");
  ASSERT_NE(pos, std::string::npos);
  bad_toml.replace(pos, 12, "missing_camera");
  Sim sim = Sim::FromToml(bad_toml);
  EXPECT_THROW(sim.add<WorldTrackerNode>("world"), std::invalid_argument);
}

// REQ-CONTRACT-25: camera_subsystem reads per-camera extrinsics from
// [subsystems.<camera_subsystem>.cameras.<cam>] and defaults detection_topics
// to /<camera_subsystem>/event/detections.
TEST(WorldTrackerNodeConfigTest, ReadsConsolidatedVisionCameraSubsystem) {
  constexpr const char* kConsolidatedToml = R"(
[robot]
name = "world_tracker_vision_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[subsystems.vision.cameras.front_left]
x_m = 0.25
y_m = 0.0
z_m = 0.60
roll_rad = 0.0
pitch_rad = 0.20
yaw_rad = 0.0
hfov_rad = 1.2
vfov_rad = 0.8
max_range_m = 10.0

[subsystems.world]
period_us = 20000
camera_subsystem = "vision"
cameras = ["front_left"]
confirm_hits = 2
pose_timeout_us = 150000
vision_timeout_us = 200000
)";
  Sim sim = Sim::FromToml(kConsolidatedToml);
  (void)sim.add<WorldTrackerNode>("world");
  sim.step(20ms);

  const std::uint32_t cam_id = CameraIdFromName("front_left");
  for (std::uint32_t i = 0; i < 2; ++i) {
    const std::uint64_t t = static_cast<std::uint64_t>(sim.now().nanos());
    sim.publish("/ego_pose3d/state",
                world::Pose3d(t, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, true, true, true));
    sim.publish("/vision/event/detections", MakeCenterPieceFrame(t, cam_id, i));
    sim.step(20ms);
  }

  const auto state =
      sim.latest<world::WorldState>(::world_tracker::topics::kState);
  ASSERT_TRUE(state.has_value());
  EXPECT_TRUE(state->valid());
  ASSERT_EQ(state->object_count(), 1u);
  const world::WorldObject& obj = *state->objects()->Get(0);
  EXPECT_NEAR(obj.x_m(), 2.25 + (0.60 - 0.075) / std::tan(0.20), 0.1);
  EXPECT_NEAR(obj.y_m(), 3.0, 0.05);
}

// REQ-RT-06: steady-state update() and callbacks perform zero heap allocations.
TEST_F(WorldTrackerNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  const std::uint32_t cam_id = CameraIdFromName("front_camera");
  sim_.step(20ms);
  for (std::uint32_t i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/ego_pose3d/state",
                 world::Pose3d(t, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, true, true, true));
    sim_.publish("/front_camera/event/detections",
                 MakeCenterPieceFrame(t, cam_id, i));
    sim_.step(20ms);
  }

  for (std::uint32_t i = 4; i < 8; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/ego_pose3d/state",
                 world::Pose3d(t, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, true, true, true));
    sim_.publish("/front_camera/event/detections",
                 MakeCenterPieceFrame(t, cam_id, i));

    AllocationProbe probe;
    probe.start();
    sim_.step(20ms);
    const std::uint64_t allocs = probe.stop();
    EXPECT_EQ(allocs, 0u) << probe.sites();
  }
}

}  // namespace
}  // namespace frc::perception::world_tracker
