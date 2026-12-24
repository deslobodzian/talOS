#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/integration/cross_host/synthetic_vision.h"
#include "frc/integration/cross_host/world_observer.h"
#include "frc/perception/world_tracker/world_tracker_node.h"
#include "frc/pose_estimator/ego_pose3d_node.h"
#include "frc/pose_estimator/pose_estimator_node.h"
#include "geometry/geometry_generated.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "world/world_generated.h"
#include "world_tracker/topics.h"

namespace frc::integration::cross_host {
namespace {

using namespace std::chrono_literals;
using frc::perception::world_tracker::WorldTrackerNode;
using frc::pose_estimator::EgoPose3dNode;
using frc::pose_estimator::PoseEstimatorNode;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

std::string RunfilePath(const char* env_var) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env_var);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string("runfile unavailable for ") + env_var +
                             ": " + error);
  }
  return runfiles->Rlocation(location);
}

drivetrain::DrivetrainState MakeStationaryDrivetrain(
    std::uint64_t sample_time_ns) {
  const geometry::SwerveModulePosition mod{0.0, 0.0};
  return drivetrain::DrivetrainState(sample_time_ns, true, true, true, 0.0, 0.0,
                                     0.0, 0.0, mod, mod, mod, mod);
}

// REQ-CONTRACT-18: Both cross-host TOML configurations parse cleanly with
// simulation_only = true and commissioned = false.
TEST(CrossHostConfigTest, ParsesLinuxAndMacConfigsCleanly) {
  const auto linux_cfg =
      talos::config::ParseRobotConfig(RunfilePath("LINUX_RT_TOML"));
  EXPECT_TRUE(linux_cfg.simulation_only);
  EXPECT_FALSE(linux_cfg.hardware.commissioned);
  EXPECT_TRUE(linux_cfg.field.has_value());
  ASSERT_NE(talos::config::GetSubsystemTable(linux_cfg, "rtms_udp"), nullptr);
  ASSERT_NE(talos::config::GetSubsystemTable(linux_cfg, "world_observer"),
            nullptr);

  const auto mac_cfg =
      talos::config::ParseRobotConfig(RunfilePath("MAC_VISION_TOML"));
  EXPECT_TRUE(mac_cfg.simulation_only);
  EXPECT_FALSE(mac_cfg.hardware.commissioned);
  EXPECT_TRUE(mac_cfg.field.has_value());
  ASSERT_NE(talos::config::GetSubsystemTable(mac_cfg, "vision"), nullptr);
  ASSERT_NE(talos::config::GetSubsystemTable(mac_cfg, "world"), nullptr);
  ASSERT_NE(talos::config::GetSubsystemTable(mac_cfg, "rtms_udp"), nullptr);
}

// REQ-CONTRACT-25, REQ-CONTRACT-26, REQ-RT-06: End-to-end cross-host node
// graph (PoseEstimatorNode -> EgoPose3dNode -> SyntheticVisionNode ->
// WorldTrackerNode -> WorldObserverNode) produces valid confirmed 3D tracks
// with zero steady-state heap allocations.
TEST(CrossHostPipelineTest, EndToEndPipelineConfirmsTracksWithoutAllocation) {
  constexpr const char* kCombinedToml = R"(
[robot]
name = "cross_host_sim_test"
period_us = 20000
command_timeout_us = 100000
commissioned = false
simulation_only = true

[field]
length_m = 16.0
width_m = 8.0

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.geometry]
modules = [
  { x_m = -0.3, y_m = 0.3 },
  { x_m = -0.3, y_m = -0.3 },
  { x_m = 0.3, y_m = 0.3 },
  { x_m = 0.3, y_m = -0.3 },
]

[subsystems.pose_estimator]
period_us = 20000
backend = "ekf"
cameras = ["vision"]
initial_x_m = 2.0
initial_y_m = 4.0
initial_yaw_rad = 0.0
observation_future_tolerance_us = 50000.0

[subsystems.ego_pose3d]
period_us = 20000
pose_timeout_us = 100000
attitude_timeout_us = 100000
altitude_timeout_us = 200000
max_attitude_rate_radps = 25.0

[subsystems.vision]
period_us = 16667
camera_name = "front_left"
pose_std_m = 0.05
yaw_std_rad = 0.03
exposure_latency_us = 10000.0
target_piece_x_m = 4.84
target_piece_y_m = 4.0
target_piece_z_m = 0.075
target_robot_x_m = 5.5
target_robot_y_m = 3.5
target_robot_z_m = 0.25

[subsystems.vision.cameras.front_left]
x_m = 0.25
y_m = 0.0
z_m = 0.60
roll_rad = 0.0
pitch_rad = 0.20
yaw_rad = 0.0
width = 1280.0
height = 720.0
fx = 800.0
fy = 800.0
max_range_m = 10.0

[subsystems.world]
period_us = 16667
camera_subsystem = "vision"
cameras = ["front_left"]
confirm_hits = 2
pose_timeout_us = 500000
vision_timeout_us = 500000

[subsystems.world_observer]
period_us = 20000
)";

  Sim sim = Sim::FromToml(kCombinedToml);
  (void)sim.add<PoseEstimatorNode>("pose_estimator");
  (void)sim.add<EgoPose3dNode>("ego_pose3d");
  auto& vision = sim.add<SyntheticVisionNode>("vision");
  (void)sim.add<WorldTrackerNode>("world");
  auto& observer = sim.add<WorldObserverNode>("world_observer");

  sim.step(20ms);
  for (int i = 0; i < 12; ++i) {
    const std::uint64_t t_ns = static_cast<std::uint64_t>(sim.now().nanos());
    sim.publish(drivetrain::topics::kState, MakeStationaryDrivetrain(t_ns));
    sim.publish(drivetrain::topics::kAttitude,
                world::ChassisAttitude(t_ns, 0.0, 0.0, true));
    sim.step(20ms);
  }

  EXPECT_GT(vision.published_observations_count(), 0u);
  EXPECT_GT(vision.published_detections_count(), 0u);
  EXPECT_GT(observer.received_count(), 0u);
  EXPECT_GT(observer.valid_count(), 0u);
  EXPECT_EQ(observer.monotonic_violation_count(), 0u);
  EXPECT_EQ(observer.non_finite_count(), 0u);
  EXPECT_EQ(observer.last_object_count(), 2u);
  EXPECT_GT(observer.last_object0_last_seen_ns(), 0u);

  const auto world_state =
      sim.latest<world::WorldState>(::world_tracker::topics::kState);
  ASSERT_TRUE(world_state.has_value());
  EXPECT_TRUE(world_state->valid());
  EXPECT_TRUE(world_state->pose_valid());
  EXPECT_EQ(world_state->object_count(), 2u);

  if (AllocationProbe::Unsupported().empty()) {
    for (int i = 0; i < 4; ++i) {
      const std::uint64_t t_ns = static_cast<std::uint64_t>(sim.now().nanos());
      sim.publish(drivetrain::topics::kState, MakeStationaryDrivetrain(t_ns));
      sim.publish(drivetrain::topics::kAttitude,
                  world::ChassisAttitude(t_ns, 0.0, 0.0, true));
      AllocationProbe probe;
      probe.start();
      sim.step(20ms);
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    }
  }
}

}  // namespace
}  // namespace frc::integration::cross_host
