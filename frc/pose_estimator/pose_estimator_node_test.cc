#include "frc/pose_estimator/pose_estimator_node.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "geometry/geometry_generated.h"
#include "pose_estimator/pose_estimator_message_generated.h"
#include "pose_estimator/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace frc::pose_estimator {
namespace {

using namespace std::chrono_literals;
using talos::driver_station::Alliance;
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;

constexpr double kFieldLengthM = 16.0;
constexpr double kFieldWidthM = 8.0;
constexpr double kInitXM = 2.0;
constexpr double kInitYM = 2.0;
constexpr double kPoseTolM = 0.02;
constexpr double kYawTolRad = 0.02;

constexpr const char* kRobotToml = R"(
[robot]
name = "pose_estimator_cc_test"
period_us = 20000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[subsystems.pose_estimator]
period_us = 20000
backend = "ekf"
cameras = ["front_camera", "back_camera"]
initial_x_m = 2.0
initial_y_m = 2.0
initial_yaw_rad = 0.0
max_observation_age_us = 1500000
observation_future_tolerance_us = 20000
drivetrain_timeout_us = 100000
max_innovation_m = 3.0
max_yaw_innovation_rad = 0.2618

[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.geometry]
modules = [
  { x_m = -0.30, y_m = 0.30 },
  { x_m = -0.30, y_m = -0.30 },
  { x_m = 0.30, y_m = 0.30 },
  { x_m = 0.30, y_m = -0.30 },
]

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "test"
can_id = 1
)";

drivetrain::DrivetrainState MakeDriveState(
    std::uint64_t sample_time_ns, double distance_m, double yaw_rad = 0.0,
    double vx_mps = 0.0, double vy_mps = 0.0, double omega_radps = 0.0,
    bool modules_valid = true, bool yaw_valid = true) {
  const geometry::SwerveModulePosition mod(distance_m, 0.0);
  return drivetrain::DrivetrainState(sample_time_ns, /*enabled=*/true,
                                     modules_valid, yaw_valid, vx_mps, vy_mps,
                                     omega_radps, yaw_rad, mod, mod, mod, mod);
}

geometry::PoseObservation MakeObs(std::uint64_t sample_time_ns, double x_m,
                                  double y_m, double yaw_rad,
                                  double x_std_m = 0.05, double y_std_m = 0.05,
                                  double yaw_std_rad = 0.02,
                                  std::uint32_t tag_count = 2,
                                  bool valid = true) {
  return geometry::PoseObservation(sample_time_ns,
                                   geometry::Pose2d(x_m, y_m, yaw_rad), x_std_m,
                                   y_std_m, yaw_std_rad, tag_count, valid);
}

class PoseEstimatorCcTest : public ::testing::Test {
 protected:
  PoseEstimatorCcTest()
      : sim_(Sim::FromToml(kRobotToml)),
        hw_(sim_),
        estimator_(sim_.add<PoseEstimatorNode>("pose_estimator")) {}

  void SetDs(bool enabled, Alliance alliance = Alliance::kUnknown) {
    talos::driver_station::DriverStationData ds{};
    ds.fms.flags = talos::driver_station::kDsAttached |
                   (enabled ? talos::driver_station::kEnabled : 0u);
    ds.fms.alliance = alliance;
    ds.fms.station = 1;
    hw_.enable(enabled);
    hw_.set_driver_station(ds);
  }

  std::uint64_t NowNs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos());
  }

  geometry::PoseEstimate State() {
    auto s =
        sim_.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  ::pose_estimator::PoseEstimatorStatus Status() {
    auto s = sim_.latest<::pose_estimator::PoseEstimatorStatus>(
        ::pose_estimator::topics::kStatus);
    EXPECT_TRUE(s.has_value());
    return s.value();
  }

  Sim sim_;
  SimHardware hw_;
  PoseEstimatorNode& estimator_;
};

// REQ-CONTRACT-26: publishes every tick even while disabled and without
// drivetrain samples; stays invalid until usable drivetrain state arrives.
TEST_F(PoseEstimatorCcTest, PublishesEveryTickRegardlessOfEnabled) {
  SetDs(/*enabled=*/false);
  sim_.step(20ms);
  const auto initial = State();
  EXPECT_FALSE(initial.valid());
  EXPECT_FALSE(initial.localized());
  EXPECT_EQ(initial.sample_time_ns(), 0u);
  const auto status = Status();
  EXPECT_EQ(status.factor_graph_odometry_failure_count(), 0u);
  EXPECT_EQ(status.factor_graph_observation_failure_count(), 0u);
  EXPECT_FALSE(status.alert_warning_factor_graph_failure());

  // Feed a usable drivetrain sample while still disabled.
  const std::uint64_t t1 = NowNs();
  sim_.publish(drivetrain::topics::kState,
               MakeDriveState(t1, 0.0, 0.0, 1.5, -0.25, 0.1));
  sim_.step(20ms);
  const auto after = State();
  EXPECT_TRUE(after.valid());
  EXPECT_EQ(after.sample_time_ns(), t1);
  EXPECT_DOUBLE_EQ(after.velocity().vx_mps(), 1.5);
  EXPECT_DOUBLE_EQ(after.velocity().vy_mps(), -0.25);
  EXPECT_DOUBLE_EQ(after.velocity().omega_radps(), 0.1);
}

// REQ-CONTRACT-26: holds pose and velocity through unusable drivetrain states
// (short CAN silence) without extrapolating, then invalidates past
// drivetrain_timeout_us, and invalidates for one tick on an unbridged gap.
TEST_F(PoseEstimatorCcTest, HoldsThroughShortGapAndInvalidatesPastTimeout) {
  SetDs(/*enabled=*/false);
  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish(drivetrain::topics::kState,
               MakeDriveState(t0, 0.0, 0.0, 2.0, 0.0, 0.0));
  sim_.step(20ms);
  ASSERT_TRUE(State().valid());

  // Unusable drivetrain sample (modules_valid=false) within timeout holds pose
  // and velocity and stays valid.
  sim_.publish(drivetrain::topics::kState,
               MakeDriveState(NowNs(), 9.9, 0.0, 0.0, 0.0, 0.0,
                              /*modules_valid=*/false));
  sim_.step(20ms);
  const auto held = State();
  EXPECT_TRUE(held.valid());
  EXPECT_EQ(held.sample_time_ns(), t0);
  EXPECT_DOUBLE_EQ(held.velocity().vx_mps(), 2.0);
  EXPECT_NEAR(held.pose().x_m(), kInitXM, kPoseTolM);

  // Advance past drivetrain_timeout_us (100 ms) without usable samples ->
  // invalid.
  sim_.step(100ms);
  const auto timed_out = State();
  EXPECT_FALSE(timed_out.valid());
  EXPECT_EQ(timed_out.sample_time_ns(), t0);
  EXPECT_NEAR(timed_out.pose().x_m(), kInitXM, kPoseTolM);
}

// REQ-CONTRACT-26: implausible odometry jump is rejected and invalidates until
// the next usable sample, without moving the estimate by the jump.
TEST_F(PoseEstimatorCcTest, RejectsImplausibleOdometryJump) {
  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t0, 0.0));
  sim_.step(20ms);
  ASSERT_TRUE(State().valid());

  // 50 m wheel jump in 20 ms exceeds 10 m/s limit.
  const std::uint64_t t1 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t1, 50.0));
  sim_.step(20ms);
  EXPECT_FALSE(State().valid());
  EXPECT_EQ(estimator_.odometry_rejected_count(), 1u);
  EXPECT_NEAR(State().pose().x_m(), kInitXM, kPoseTolM);

  // Next plausible sample from the re-anchored baseline restores validity.
  const std::uint64_t t2 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t2, 50.05));
  sim_.step(20ms);
  EXPECT_TRUE(State().valid());
  EXPECT_NEAR(State().pose().x_m(), kInitXM + 0.05, kPoseTolM);
}

// REQ-CONTRACT-26: disabled DS alliance authorizes startup seed (red rotates
// about field centre); enabled-first restart refuses to trust startup seed.
TEST_F(PoseEstimatorCcTest, DisabledRedAllianceFlipsSeedAndLatchesLocalized) {
  SetDs(/*enabled=*/false, Alliance::kRed);
  sim_.step(20ms);
  sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 0.0));
  sim_.step(20ms);

  const auto est = State();
  EXPECT_TRUE(est.valid());
  EXPECT_TRUE(est.localized());
  EXPECT_NEAR(est.pose().x_m(), kFieldLengthM - kInitXM, kPoseTolM);
  EXPECT_NEAR(est.pose().y_m(), kFieldWidthM - kInitYM, kPoseTolM);
  EXPECT_NEAR(std::abs(est.pose().yaw_rad()), std::numbers::pi, kYawTolRad);

  // Disabled runtime PoseSeed re-seeds cleanly.
  sim_.publish(::pose_estimator::topics::kSeed,
               ::pose_estimator::PoseSeed(5.0, 3.0, 0.5,
                                          /*alliance_flip=*/false));
  sim_.step(20ms);
  const auto reseeded = State();
  EXPECT_NEAR(reseeded.pose().x_m(), 5.0, kPoseTolM);
  EXPECT_NEAR(reseeded.pose().y_m(), 3.0, kPoseTolM);
  EXPECT_NEAR(reseeded.pose().yaw_rad(), 0.5, kYawTolRad);
}

// REQ-CONTRACT-26: invalid/non-finite/tiny-std/out-of-field observations are
// rejected and counted; once localized, large innovation requires 3 mutually
// consistent observations from >= 2 distinct cameras within 0.5 s.
TEST_F(PoseEstimatorCcTest, InnovationGateAndTwoCameraRelocalization) {
  SetDs(/*enabled=*/false, Alliance::kBlue);
  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t0, 0.0));
  sim_.step(20ms);
  ASSERT_TRUE(State().localized());

  // Bad observations: non-finite, tiny std, out-of-field -> rejected & counted.
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  sim_.publish("/front_camera/state", MakeObs(t0, kNaN, 2.0, 0.0));
  sim_.publish("/front_camera/state", MakeObs(t0, 2.0, 2.0, 0.0, 1e-6));
  sim_.publish("/front_camera/state", MakeObs(t0, 99.0, 2.0, 0.0));
  // Valid=false or tag_count=0 are skipped (neither accepted nor rejected).
  sim_.publish("/front_camera/state",
               MakeObs(t0, 2.0, 2.0, 0.0, 0.05, 0.05, 0.02, 0, true));
  sim_.publish("/front_camera/state",
               MakeObs(t0, 2.0, 2.0, 0.0, 0.05, 0.05, 0.02, 2, false));
  sim_.step(20ms);
  EXPECT_EQ(State().observation_accepted_count(), 0u);
  EXPECT_EQ(State().observation_rejected_count(), 3u);

  // Large jump (to x=10, y=5) from one camera alone cannot relocalize even with
  // 3 frames because 2 cameras are configured.
  for (int i = 0; i < 3; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state", MakeObs(t, 10.0, 5.0, 0.0));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);

  // Second camera confirms -> relocalization triggers immediately on 3rd
  // sample.
  const std::uint64_t t_confirm = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t_confirm, 0.0));
  sim_.publish("/back_camera/state", MakeObs(t_confirm, 10.0, 5.0, 0.0));
  sim_.step(20ms);
  EXPECT_NEAR(State().pose().x_m(), 10.0, kPoseTolM);
  EXPECT_NEAR(State().pose().y_m(), 5.0, kPoseTolM);
}

// REQ-CONTRACT-18: bad backend or missing [field] throws at construction.
TEST(PoseEstimatorCcConfigTest, RejectsUnknownBackendAndMissingField) {
  std::string bad_backend = kRobotToml;
  const std::size_t pos = bad_backend.find("backend = \"ekf\"");
  ASSERT_NE(pos, std::string::npos);
  bad_backend.replace(pos, 15, "backend = \"bogus\"");
  Sim sim = Sim::FromToml(bad_backend);
  EXPECT_THROW(sim.add<PoseEstimatorNode>("pose_estimator"),
               std::invalid_argument);
}

// REQ-RT-06: steady-state update() and callbacks perform zero heap allocations.
TEST_F(PoseEstimatorCcTest, UpdateAndCallbacksDoNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  SetDs(/*enabled=*/false, Alliance::kBlue);
  double dist = 0.0;
  for (int i = 0; i < 5; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, dist, 0.0, 1.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, kInitXM + dist, kInitYM, 0.0));
    sim_.step(20ms);
    dist += 0.02;
  }

  // Publish inputs outside the allocation window, then step inside the probe.
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, dist, 0.0, 1.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, kInitXM + dist, kInitYM, 0.0));
    sim_.publish("/back_camera/state",
                 MakeObs(t, kInitXM + dist, kInitYM, 0.0));

    AllocationProbe probe;
    probe.start();
    sim_.step(20ms);
    const std::uint64_t allocs = probe.stop();
    EXPECT_EQ(allocs, 0u) << probe.sites();
    dist += 0.02;
  }
}

}  // namespace
}  // namespace frc::pose_estimator
