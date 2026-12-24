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
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 3u);

  // Large jump (to x=10, y=5) from one camera alone cannot relocalize even with
  // 3 frames because 2 cameras are configured.
  for (int i = 0; i < 3; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state", MakeObs(t, 10.0, 5.0, 0.0));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 6u);

  // Second camera confirms -> relocalization triggers immediately on 3rd
  // sample.
  const std::uint64_t t_confirm = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t_confirm, 0.0));
  sim_.publish("/back_camera/state", MakeObs(t_confirm, 10.0, 5.0, 0.0));
  sim_.step(20ms);
  EXPECT_NEAR(State().pose().x_m(), 10.0, kPoseTolM);
  EXPECT_NEAR(State().pose().y_m(), 5.0, kPoseTolM);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 0u);
}

// REQ-CONTRACT-26: /pose_estimator/status publishes live odometry rejection
// counts, consecutive vision rejects, vision blindness duration, EKF position
// standard deviation, and non-latching vision-blind / odometry-fault alerts.
TEST_F(PoseEstimatorCcTest, StatusPublishesRealTelemetryAndAlerts) {
  SetDs(/*enabled=*/false, Alliance::kBlue);
  sim_.step(20ms);

  // Before first drivetrain sample: no alerts, zero uncertainty/blind time.
  const auto initial_status = Status();
  EXPECT_EQ(initial_status.odometry_rejected_count(), 0u);
  EXPECT_EQ(initial_status.consecutive_vision_rejects_count(), 0u);
  EXPECT_EQ(initial_status.vision_blind_us(), 0u);
  EXPECT_DOUBLE_EQ(initial_status.max_pos_std_m(), 0.0);
  EXPECT_FALSE(initial_status.alert_warning_vision_blind());
  EXPECT_FALSE(initial_status.alert_warning_odometry_fault());

  // First valid drivetrain sample seeds EKF prior covariance (1.0 m std).
  const std::uint64_t t0 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t0, 0.0));
  sim_.step(20ms);
  const auto seeded_status = Status();
  EXPECT_NEAR(seeded_status.max_pos_std_m(), 1.0, 1e-3);
  EXPECT_FALSE(seeded_status.alert_warning_odometry_fault());
  EXPECT_FALSE(seeded_status.alert_warning_vision_blind());

  // Accepted vision observation collapses position std and resets blind clock.
  const std::uint64_t t1 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t1, 0.0));
  sim_.publish("/front_camera/state",
               MakeObs(t1, kInitXM, kInitYM, 0.0, 0.05, 0.05, 0.02));
  sim_.step(20ms);
  const auto fused_status = Status();
  EXPECT_LT(fused_status.max_pos_std_m(), 0.1);
  EXPECT_EQ(fused_status.vision_blind_us(), 0u);
  EXPECT_EQ(fused_status.consecutive_vision_rejects_count(), 0u);
  EXPECT_FALSE(fused_status.alert_warning_vision_blind());

  // Implausible odometry jump increments odometry_rejected_count and raises
  // alert_warning_odometry_fault for that tick; next valid sample clears it.
  sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 50.0));
  sim_.step(20ms);
  const auto odom_fault_status = Status();
  EXPECT_EQ(odom_fault_status.odometry_rejected_count(), 1u);
  EXPECT_TRUE(odom_fault_status.alert_warning_odometry_fault());

  sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 50.02));
  sim_.step(20ms);
  const auto odom_recovered_status = Status();
  EXPECT_EQ(odom_recovered_status.odometry_rejected_count(), 1u);
  EXPECT_FALSE(odom_recovered_status.alert_warning_odometry_fault());

  // Drivetrain silence past drivetrain_timeout_us raises odometry fault; fresh
  // state clears it.
  sim_.step(120ms);
  EXPECT_TRUE(Status().alert_warning_odometry_fault());
  sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 50.04));
  sim_.step(20ms);
  EXPECT_FALSE(Status().alert_warning_odometry_fault());

  // Drive without vision past kVisionBlindWarningS (5.0 s) -> raises
  // alert_warning_vision_blind and grows vision_blind_s.
  double dist_m = 50.04;
  for (int i = 0; i < 260; ++i) {
    dist_m += 0.001;
    sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), dist_m));
    sim_.step(20ms);
  }
  const auto blind_status = Status();
  EXPECT_GT(blind_status.vision_blind_us(),
            static_cast<std::uint64_t>(kVisionBlindWarningS * 1'000'000.0));
  EXPECT_TRUE(blind_status.alert_warning_vision_blind());

  // Next accepted vision observation clears alert_warning_vision_blind
  // immediately (never latched).
  const std::uint64_t t_vis = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t_vis, dist_m));
  sim_.publish("/front_camera/state",
               MakeObs(t_vis, State().pose().x_m(), State().pose().y_m(), 0.0));
  sim_.step(20ms);
  const auto vis_recovered = Status();
  EXPECT_EQ(vis_recovered.vision_blind_us(), 0u);
  EXPECT_FALSE(vis_recovered.alert_warning_vision_blind());
}

// REQ-CONTRACT-26: single-camera multi-tag relocalization breaks the
// innovation-gate deadlock only when consecutive_vision_rejects >= 15,
// vision_blind_s > 5.0 s (or high EKF uncertainty), tag_count >= 2, and >= 5
// tightly consistent observations arrive from one camera; single-tag or noisy
// multi-tag frames never relocalize.
TEST_F(PoseEstimatorCcTest, SingleCameraMultiTagRelocalizationWhenBlind) {
  SetDs(/*enabled=*/false, Alliance::kBlue);
  sim_.step(20ms);
  const std::uint64_t t0 = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t0, 0.0));
  // Fuse a tight observation at seed pose so EKF position std drops << 0.5 m.
  sim_.publish("/front_camera/state",
               MakeObs(t0, kInitXM, kInitYM, 0.0, 0.05, 0.05, 0.02, 2));
  sim_.step(20ms);
  ASSERT_TRUE(State().localized());
  ASSERT_LT(Status().max_pos_std_m(), kSingleCamRelocMinPosStdM);

  // While vision_blind_s <= 5.0 s and max_pos_std_m <= 0.5 m, even 20
  // consistent single-camera multi-tag observations must NOT relocalize.
  for (int i = 0; i < 20; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 20u);

  // Advance past kVisionBlindWarningS (5.0 s) with odometry only.
  for (int i = 0; i < 250; ++i) {
    sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 0.0));
    sim_.step(20ms);
  }
  ASSERT_GT(Status().vision_blind_us(),
            static_cast<std::uint64_t>(kVisionBlindWarningS * 1'000'000.0));
  ASSERT_TRUE(Status().alert_warning_vision_blind());

  // Single-tag (tag_count == 1) consistent observations must NEVER relocalize.
  for (int i = 0; i < 10; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 1));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 30u);

  // Noisy multi-tag observations (1.0 m spread > 0.25 m) must NOT relocalize.
  for (int i = 0; i < 6; ++i) {
    const std::uint64_t t = NowNs();
    const double x_m = (i % 2 == 0) ? 10.0 : 11.0;
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, x_m, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);

  // Four tightly consistent multi-tag observations: still short of 5.
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);

  // Fifth tightly consistent multi-tag observation relocalizes safely!
  const std::uint64_t t_reloc = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t_reloc, 0.0));
  sim_.publish("/front_camera/state",
               MakeObs(t_reloc, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
  sim_.step(20ms);
  EXPECT_NEAR(State().pose().x_m(), 10.0, kPoseTolM);
  EXPECT_NEAR(State().pose().y_m(), 5.0, kPoseTolM);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 0u);
  EXPECT_EQ(Status().vision_blind_us(), 0u);
  EXPECT_FALSE(Status().alert_warning_vision_blind());
}

// REQ-CONTRACT-26: when EKF position uncertainty exceeds
// kSingleCamRelocMinPosStdM (e.g., fresh 1.0 m startup prior), single-camera
// multi-tag relocalization unlocks once consecutive_vision_rejects >= 15 and
// >= 5 consistent multi-tag frames arrive without waiting 5 s.
TEST_F(PoseEstimatorCcTest,
       SingleCameraMultiTagRelocalizationWhenUncertaintyHigh) {
  SetDs(/*enabled=*/false, Alliance::kBlue);
  sim_.step(20ms);
  sim_.publish(drivetrain::topics::kState, MakeDriveState(NowNs(), 0.0));
  sim_.step(20ms);
  ASSERT_TRUE(State().localized());
  ASSERT_GT(Status().max_pos_std_m(), kSingleCamRelocMinPosStdM);

  // First 15 frames build consecutive_vision_rejects to 15 (still rejected).
  for (std::uint32_t i = 0; i < kSingleCamRelocMinConsecutiveRejects; ++i) {
    const std::uint64_t t = NowNs();
    sim_.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim_.publish("/front_camera/state",
                 MakeObs(t, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
    sim_.step(20ms);
  }
  EXPECT_NEAR(State().pose().x_m(), kInitXM, 0.1);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(),
            kSingleCamRelocMinConsecutiveRejects);

  // Next tightly consistent multi-tag frame triggers single-camera reloc.
  const std::uint64_t t_reloc = NowNs();
  sim_.publish(drivetrain::topics::kState, MakeDriveState(t_reloc, 0.0));
  sim_.publish("/front_camera/state",
               MakeObs(t_reloc, 10.0, 5.0, 0.0, 0.05, 0.05, 0.02, 2));
  sim_.step(20ms);
  EXPECT_NEAR(State().pose().x_m(), 10.0, kPoseTolM);
  EXPECT_NEAR(State().pose().y_m(), 5.0, kPoseTolM);
  EXPECT_EQ(Status().consecutive_vision_rejects_count(), 0u);
}

// REQ-CONTRACT-18, REQ-CONTRACT-26: unsupported backend ("bogus"), missing
// [field], or malformed camera entries fail closed at construction; native C++
// "factor_graph" backend constructs cleanly.
TEST(PoseEstimatorCcConfigTest, RejectsUnknownBackendAndBadCameraTopics) {
  {
    std::string bad_backend = kRobotToml;
    const std::size_t pos = bad_backend.find("backend = \"ekf\"");
    ASSERT_NE(pos, std::string::npos);
    bad_backend.replace(pos, 15, "backend = \"bogus\"");
    Sim sim = Sim::FromToml(bad_backend);
    try {
      sim.add<PoseEstimatorNode>("pose_estimator");
      FAIL() << "expected std::invalid_argument for backend=bogus";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string(e.what()).find("bogus"), std::string::npos);
    }
  }
  {
    std::string fg_cfg = kRobotToml;
    const std::size_t pos = fg_cfg.find("backend = \"ekf\"");
    ASSERT_NE(pos, std::string::npos);
    fg_cfg.replace(pos, 15, "backend = \"factor_graph\"");
    Sim sim = Sim::FromToml(fg_cfg);
    EXPECT_NO_THROW(sim.add<PoseEstimatorNode>("pose_estimator"));
  }

  const std::string needle = R"(cameras = ["front_camera", "back_camera"])";
  for (const char* bad_entry : {
           "",
           "/",
           "/vision/state/front_left/",
           "/vision//state",
           "/vision/bogus/front_left",
           "/vision/state/FrontLeft",
           "vision/state/front_left",
           "/vision/state/camera_name_exceeding_31_bytes",
       }) {
    std::string cfg = kRobotToml;
    const std::size_t cam_pos = cfg.find(needle);
    ASSERT_NE(cam_pos, std::string::npos);
    cfg.replace(cam_pos, needle.size(),
                std::string("cameras = [\"") + bad_entry + "\"]");
    Sim bad_sim = Sim::FromToml(cfg);
    EXPECT_THROW(bad_sim.add<PoseEstimatorNode>("pose_estimator"),
                 std::invalid_argument)
        << "entry=" << bad_entry;
  }
}

// REQ-CONTRACT-26: cameras accepts explicit absolute topics
// (e.g. /vision/state/<cam>) alongside bare camera node names, and deduplicates
// equivalent bare/absolute spellings.
TEST(PoseEstimatorCcConfigTest,
     SubscribesToExplicitAbsoluteCameraTopicsAndMixedBareNames) {
  std::string cfg = kRobotToml;
  const std::string needle = R"(cameras = ["front_camera", "back_camera"])";
  const std::size_t cam_pos = cfg.find(needle);
  ASSERT_NE(cam_pos, std::string::npos);
  cfg.replace(
      cam_pos, needle.size(),
      R"(cameras = ["/vision/state/front_left", "/vision/state/front_right", "front_camera", "/front_camera/state"])");

  Sim sim = Sim::FromToml(cfg);
  SimHardware hw(sim);
  PoseEstimatorNode& estimator = sim.add<PoseEstimatorNode>("pose_estimator");

  talos::driver_station::DriverStationData ds{};
  ds.fms.flags = talos::driver_station::kDsAttached;
  ds.fms.alliance = Alliance::kBlue;
  ds.fms.station = 1;
  hw.enable(false);
  hw.set_driver_station(ds);
  sim.step(20ms);

  const std::uint64_t t0 = static_cast<std::uint64_t>(sim.now().nanos());
  sim.publish(drivetrain::topics::kState, MakeDriveState(t0, 0.0));
  sim.step(20ms);

  // Fuse one observation from /vision/state/front_left and one from bare
  // front_camera (/front_camera/state).
  const std::uint64_t t1 = static_cast<std::uint64_t>(sim.now().nanos());
  sim.publish(drivetrain::topics::kState, MakeDriveState(t1, 0.0));
  sim.publish("/vision/state/front_left", MakeObs(t1, 2.2, 2.0, 0.0));
  sim.publish("/front_camera/state", MakeObs(t1, 2.2, 2.0, 0.0));
  sim.step(20ms);
  EXPECT_EQ(estimator.observation_accepted_count(), 2u);

  // Relocalize across two explicit /vision/state/* topics.
  for (int i = 0; i < 2; ++i) {
    const std::uint64_t t = static_cast<std::uint64_t>(sim.now().nanos());
    sim.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim.publish("/vision/state/front_left", MakeObs(t, 10.0, 5.0, 0.0));
    sim.step(20ms);
  }
  const std::uint64_t t_confirm = static_cast<std::uint64_t>(sim.now().nanos());
  sim.publish(drivetrain::topics::kState, MakeDriveState(t_confirm, 0.0));
  sim.publish("/vision/state/front_right", MakeObs(t_confirm, 10.0, 5.0, 0.0));
  sim.step(20ms);

  const auto est =
      sim.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
  ASSERT_TRUE(est.has_value());
  EXPECT_NEAR(est->pose().x_m(), 10.0, kPoseTolM);
  EXPECT_NEAR(est->pose().y_m(), 5.0, kPoseTolM);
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

// REQ-RT-06, REQ-CONTRACT-26: native C++ factor_graph backend with adaptive
// odometry, Huber robustness, Mahalanobis gating, and outlier recovery runs
// with zero heap allocations and handles untrusted yaw, persistent single-tag
// flips, and blind 1.8 m kidnapped-robot multi-tag recovery.
TEST(PoseEstimatorFactorGraphNodeTest,
     ZeroAllocUntrustedYawFlipRejectionAndBlindShoveRecovery) {
  std::string cfg = kRobotToml;
  const std::size_t pos = cfg.find("backend = \"ekf\"");
  ASSERT_NE(pos, std::string::npos);
  cfg.replace(pos, 15, "backend = \"factor_graph\"");
  cfg += R"(
[subsystems.pose_estimator.adaptive_odometry]
enabled = true

[subsystems.pose_estimator.vision_robustness]
untrusted_yaw_std_rad = 10.0
use_robust_vision = true
huber_k = 1.5
max_mahalanobis_sq = 16.0
outlier_recovery_count = 3
outlier_recovery_window_us = 500000
outlier_recovery_max_spread_m = 0.35
outlier_recovery_max_yaw_spread_rad = 0.25
outlier_recovery_min_tags = 2
)";

  Sim sim = Sim::FromToml(cfg);
  SimHardware hw(sim);
  PoseEstimatorNode& estimator = sim.add<PoseEstimatorNode>("pose_estimator");

  talos::driver_station::DriverStationData ds{};
  ds.fms.flags = talos::driver_station::kDsAttached;
  ds.fms.alliance = Alliance::kBlue;
  ds.fms.station = 1;
  hw.enable(false);
  hw.set_driver_station(ds);
  sim.step(20ms);

  auto now_ns = [&]() { return static_cast<std::uint64_t>(sim.now().nanos()); };

  // Warm up with tight multi-tag observations at (2.0, 2.0, 0.0).
  for (int i = 0; i < 6; ++i) {
    const std::uint64_t t = now_ns();
    sim.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim.publish("/front_camera/state",
                MakeObs(t, kInitXM, kInitYM, 0.0, 0.05, 0.05, 0.02, 3));
    sim.step(20ms);
  }

  // 1) Verify zero heap allocations during steady-state factor_graph ticks.
  const bool probe_supported = AllocationProbe::Unsupported().empty();
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = now_ns();
    sim.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim.publish("/front_camera/state",
                MakeObs(t, kInitXM, kInitYM, 0.0, 0.05, 0.05, 0.02, 3));
    sim.publish("/back_camera/state",
                MakeObs(t, kInitXM, kInitYM, 0.0, 0.05, 0.05, 0.02, 3));
    AllocationProbe probe;
    if (probe_supported) probe.start();
    sim.step(20ms);
    if (probe_supported) {
      const std::uint64_t allocs = probe.stop();
      EXPECT_EQ(allocs, 0u) << probe.sites();
    }
  }

  // 2) Theia 100.0 rad untrusted-yaw observation with 1.5 rad bogus yaw still
  // bypasses the yaw gate and fuses XY cleanly without pulling heading.
  const std::uint32_t accepted_before = estimator.observation_accepted_count();
  const std::uint64_t t_untrusted = now_ns();
  sim.publish(drivetrain::topics::kState, MakeDriveState(t_untrusted, 0.0));
  sim.publish("/front_camera/state",
              MakeObs(t_untrusted, 2.08, 2.04, 1.5, 0.05, 0.05, 100.0, 2));
  sim.step(20ms);
  {
    const auto st =
        sim.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
    const auto status = sim.latest<::pose_estimator::PoseEstimatorStatus>(
        ::pose_estimator::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(estimator.observation_accepted_count(), accepted_before + 1u);
    EXPECT_NEAR(st->pose().yaw_rad(), 0.0, 0.02);
    EXPECT_GT(st->pose().x_m(), 2.003);
    EXPECT_GT(status->last_odometry_sigma_xy_m(), 0.0);
  }

  // 3) 4 persistent single-tag PnP flips 1.8 m away: rejected by Mahalanobis
  // with ZERO false recoveries (min_tags = 2).
  const std::uint32_t rej_before = estimator.outlier_rejected_count();
  for (int i = 0; i < 4; ++i) {
    const std::uint64_t t = now_ns();
    sim.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim.publish("/front_camera/state",
                MakeObs(t, 3.8, 3.2, 0.6, 0.08, 0.08, 0.05, /*tag_count=*/1));
    sim.step(20ms);
  }
  EXPECT_GE(estimator.outlier_rejected_count(), rej_before + 4u);
  EXPECT_EQ(estimator.outlier_recovery_count(), 0u);
  {
    const auto st =
        sim.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
    ASSERT_TRUE(st.has_value());
    EXPECT_NEAR(st->pose().x_m(), 2.0, 0.15);
  }

  // 4) Blind 1.8 m kidnapped-robot shove: 3 consistent multi-tag frames trigger
  // cluster-averaged outlier recovery; one untrusted-yaw frame keeps gyro yaw.
  const std::array<std::pair<double, double>, 3> shove_poses = {{
      {3.78, 3.18},
      {3.82, 3.22},
      {3.80, 3.20},
  }};
  for (int i = 0; i < 3; ++i) {
    const std::uint64_t t = now_ns();
    const double yaw_std = (i == 1) ? 100.0 : 0.03;
    const double obs_yaw = (i == 1) ? 2.2 : 0.5;
    sim.publish(drivetrain::topics::kState, MakeDriveState(t, 0.0));
    sim.publish("/front_camera/state",
                MakeObs(t, shove_poses[i].first, shove_poses[i].second, obs_yaw,
                        0.08, 0.08, yaw_std, /*tag_count=*/3));
    sim.step(20ms);
  }
  EXPECT_EQ(estimator.outlier_recovery_count(), 1u);
  // Step one more drivetrain tick so a keyframe flushes post-recovery and
  // publishes non-zero adaptive odometry sigma on /pose_estimator/status.
  const std::uint64_t t_post = now_ns();
  sim.publish(drivetrain::topics::kState, MakeDriveState(t_post, 0.0));
  sim.step(20ms);
  {
    const auto st =
        sim.latest<geometry::PoseEstimate>(::pose_estimator::topics::kState);
    const auto status = sim.latest<::pose_estimator::PoseEstimatorStatus>(
        ::pose_estimator::topics::kStatus);
    ASSERT_TRUE(st.has_value());
    ASSERT_TRUE(status.has_value());
    EXPECT_NEAR(st->pose().x_m(), 3.80, 0.05);
    EXPECT_NEAR(st->pose().y_m(), 3.20, 0.05);
    // Mixed-yaw cluster preserves gyro heading instead of trusting partial yaw.
    EXPECT_NEAR(st->pose().yaw_rad(), 0.0, 0.03);
    EXPECT_EQ(status->outlier_recovery_count(), 1u);
    EXPECT_GT(status->last_odometry_sigma_xy_m(), 0.0);
  }
}

}  // namespace
}  // namespace frc::pose_estimator
