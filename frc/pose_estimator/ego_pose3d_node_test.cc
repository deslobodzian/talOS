#include "frc/pose_estimator/ego_pose3d_node.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include "geometry/geometry_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "world/world_generated.h"

namespace frc::pose_estimator {
namespace {

using namespace std::chrono_literals;
using talos::testing::AllocationProbe;
using talos::testing::Sim;

constexpr const char* kEgoPoseToml = R"(
[robot]
name = "ego_pose3d_test"
period_us = 20000
command_timeout_us = 100000

[subsystems.ego_pose3d]
period_us = 20000
pose_timeout_us = 100000
attitude_timeout_us = 100000
altitude_timeout_us = 200000
max_attitude_rate_radps = 25.0
)";

geometry::PoseEstimate MakePoseEstimate(
    std::uint64_t sample_time_ns, double x_m, double y_m, double yaw_rad,
    double vx_mps = 0.0, double vy_mps = 0.0, double omega_radps = 0.0,
    bool valid = true, bool localized = true) {
  return geometry::PoseEstimate(
      sample_time_ns, geometry::Pose2d(x_m, y_m, yaw_rad),
      geometry::Twist2d(vx_mps, vy_mps, omega_radps), valid, localized, 0u, 0u);
}

class EgoPose3dNodeTest : public ::testing::Test {
 protected:
  EgoPose3dNodeTest()
      : sim_(Sim::FromToml(kEgoPoseToml)),
        node_(sim_.add<EgoPose3dNode>("ego_pose3d")) {}

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  world::Pose3d State() {
    auto s = sim_.latest<world::Pose3d>("/ego_pose3d/state");
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  EgoPose3dNode& node_;
};

// REQ-CONTRACT-25: publishes invalid zeroed Pose3d until usable SE(2)
// PoseEstimate arrives, then fuses 2D pose without requiring optional feeds.
TEST_F(EgoPose3dNodeTest, PublishesEveryTickAndSupportsTwoDimOnly) {
  sim_.step(20ms);
  const auto initial = State();
  EXPECT_FALSE(initial.valid());
  EXPECT_FALSE(initial.attitude_valid());
  EXPECT_FALSE(initial.altitude_valid());
  EXPECT_DOUBLE_EQ(initial.x_m(), 0.0);
  EXPECT_DOUBLE_EQ(initial.roll_rad(), 0.0);

  const std::uint64_t t1 = NowNs();
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(t1, 4.5, 2.25, 1.1, 1.5, -0.3, 0.7));
  sim_.step(20ms);

  const auto fused = State();
  EXPECT_TRUE(fused.valid());
  EXPECT_FALSE(fused.attitude_valid());
  EXPECT_FALSE(fused.altitude_valid());
  EXPECT_EQ(fused.sample_time_ns(), t1);
  EXPECT_DOUBLE_EQ(fused.x_m(), 4.5);
  EXPECT_DOUBLE_EQ(fused.y_m(), 2.25);
  EXPECT_DOUBLE_EQ(fused.z_m(), 0.0);
  EXPECT_DOUBLE_EQ(fused.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(fused.pitch_rad(), 0.0);
  EXPECT_NEAR(fused.yaw_rad(), 1.1, 1e-12);
  EXPECT_DOUBLE_EQ(fused.vx_mps(), 1.5);
  EXPECT_DOUBLE_EQ(fused.vy_mps(), -0.3);
  EXPECT_DOUBLE_EQ(fused.vz_mps(), 0.0);
  EXPECT_DOUBLE_EQ(fused.wz_radps(), 0.7);
}

// REQ-CONTRACT-26: fuses SE(2) PoseEstimate, ChassisAttitude (with rate
// differentiation clamped to max_attitude_rate_radps), and ChassisAltitude.
TEST_F(EgoPose3dNodeTest, FusesAttitudeRatesAndAltitude) {
  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(t0, 3.0, 4.0, 0.25, 0.5, 0.1, -0.2));
  sim_.publish("/drivetrain/state/attitude",
               world::ChassisAttitude(t0, 0.05, -0.02, true));
  sim_.publish("/altitude/state", world::ChassisAltitude(t0, 0.42, 0.15, true));
  sim_.step(20ms);

  const auto p0 = State();
  EXPECT_TRUE(p0.valid());
  EXPECT_TRUE(p0.attitude_valid());
  EXPECT_TRUE(p0.altitude_valid());
  EXPECT_NEAR(p0.roll_rad(), 0.05, 1e-12);
  EXPECT_NEAR(p0.pitch_rad(), -0.02, 1e-12);
  EXPECT_DOUBLE_EQ(p0.wx_radps(), 0.0);
  EXPECT_DOUBLE_EQ(p0.wy_radps(), 0.0);
  EXPECT_DOUBLE_EQ(p0.z_m(), 0.42);
  EXPECT_DOUBLE_EQ(p0.vz_mps(), 0.15);

  // 20 ms later: roll steps +0.10 rad -> 5.0 rad/s; pitch steps -1.00 rad ->
  // -50.0 rad/s clamped to -25.0 rad/s.
  const std::uint64_t t1 = NowNs();
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(t1, 3.01, 4.0, 0.25, 0.5, 0.1, -0.2));
  sim_.publish("/drivetrain/state/attitude",
               world::ChassisAttitude(t1, 0.15, -1.02, true));
  sim_.publish("/altitude/state", world::ChassisAltitude(t1, 0.43, 0.20, true));
  sim_.step(20ms);

  const auto p1 = State();
  EXPECT_TRUE(p1.valid());
  EXPECT_TRUE(p1.attitude_valid());
  EXPECT_TRUE(p1.altitude_valid());
  EXPECT_NEAR(p1.roll_rad(), 0.15, 1e-12);
  EXPECT_NEAR(p1.pitch_rad(), -1.02, 1e-12);
  EXPECT_NEAR(p1.wx_radps(), 5.0, 1e-9);
  EXPECT_DOUBLE_EQ(p1.wy_radps(), -25.0);
  EXPECT_DOUBLE_EQ(p1.z_m(), 0.43);
  EXPECT_DOUBLE_EQ(p1.vz_mps(), 0.20);
}

// REQ-CONTRACT-25: non-finite or stale attitude/altitude degrades gracefully to
// flat/ground values while keeping valid SE(2) pose; invalid/non-finite SE(2)
// pose fails closed.
TEST_F(EgoPose3dNodeTest, FailsClosedOnNonFiniteAndStaleInputs) {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();

  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish("/pose_estimator/state", MakePoseEstimate(t0, 2.0, 1.0, 0.0));
  sim_.publish("/drivetrain/state/attitude",
               world::ChassisAttitude(t0, kNaN, 0.1, true));
  sim_.publish("/altitude/state", world::ChassisAltitude(t0, kInf, 0.0, true));
  sim_.step(20ms);

  const auto bad_aux = State();
  EXPECT_TRUE(bad_aux.valid());
  EXPECT_FALSE(bad_aux.attitude_valid());
  EXPECT_FALSE(bad_aux.altitude_valid());
  EXPECT_DOUBLE_EQ(bad_aux.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(bad_aux.pitch_rad(), 0.0);
  EXPECT_DOUBLE_EQ(bad_aux.z_m(), 0.0);

  // Stale attitude (> 100 ms) clears attitude_valid while keeping altitude
  // valid (< 200 ms) when pose is refreshed.
  sim_.publish("/drivetrain/state/attitude",
               world::ChassisAttitude(NowNs(), 0.2, -0.1, true));
  sim_.publish("/altitude/state",
               world::ChassisAltitude(NowNs(), 0.3, 0.0, true));
  sim_.step(20ms);
  EXPECT_TRUE(State().attitude_valid());

  sim_.step(120ms);
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(NowNs(), 2.1, 1.0, 0.0));
  sim_.step(20ms);
  const auto stale_att = State();
  EXPECT_TRUE(stale_att.valid());
  EXPECT_FALSE(stale_att.attitude_valid());
  EXPECT_TRUE(stale_att.altitude_valid());
  EXPECT_DOUBLE_EQ(stale_att.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(stale_att.pitch_rad(), 0.0);
  EXPECT_DOUBLE_EQ(stale_att.z_m(), 0.3);

  // Non-finite PoseEstimate invalidates Pose3d completely.
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(NowNs(), kNaN, 1.0, 0.0));
  sim_.step(20ms);
  const auto bad_pose = State();
  EXPECT_FALSE(bad_pose.valid());
  EXPECT_FALSE(bad_pose.attitude_valid());
  EXPECT_FALSE(bad_pose.altitude_valid());
  EXPECT_DOUBLE_EQ(bad_pose.x_m(), 0.0);
  EXPECT_DOUBLE_EQ(bad_pose.z_m(), 0.0);

  // Stale PoseEstimate (> 100 ms) invalidates Pose3d.
  sim_.publish("/pose_estimator/state",
               MakePoseEstimate(NowNs(), 2.5, 1.0, 0.0));
  sim_.step(20ms);
  ASSERT_TRUE(State().valid());
  sim_.step(120ms);
  EXPECT_FALSE(State().valid());
}

// REQ-CONTRACT-18: invalid parameters throw std::invalid_argument at
// construction.
TEST(EgoPose3dNodeConfigTest, RejectsInvalidParameters) {
  std::string bad_timeout = kEgoPoseToml;
  const std::size_t pos = bad_timeout.find("pose_timeout_us = 100000");
  ASSERT_NE(pos, std::string::npos);
  bad_timeout.replace(pos, 24, "pose_timeout_us = -5.0");
  Sim sim = Sim::FromToml(bad_timeout);
  EXPECT_THROW(sim.add<EgoPose3dNode>("ego_pose3d"), std::invalid_argument);
}

// REQ-RT-06: steady-state update() performs zero heap allocations.
TEST_F(EgoPose3dNodeTest, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  sim_.step(20ms);
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/pose_estimator/state",
                 MakePoseEstimate(t, 2.0 + 0.02 * i, 1.0, 0.1, 1.0));
    sim_.publish("/drivetrain/state/attitude",
                 world::ChassisAttitude(t, 0.05, -0.02, true));
    sim_.publish("/altitude/state", world::ChassisAltitude(t, 0.2, 0.05, true));
    sim_.step(20ms);
  }

  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish("/pose_estimator/state",
                 MakePoseEstimate(t, 2.1 + 0.02 * i, 1.0, 0.1, 1.0));
    sim_.publish("/drivetrain/state/attitude",
                 world::ChassisAttitude(t, 0.06, -0.03, true));
    sim_.publish("/altitude/state",
                 world::ChassisAltitude(t, 0.21, 0.05, true));

    AllocationProbe probe;
    probe.start();
    sim_.step(20ms);
    const std::uint64_t allocs = probe.stop();
    EXPECT_EQ(allocs, 0u) << probe.sites();
  }
}

}  // namespace
}  // namespace frc::pose_estimator
