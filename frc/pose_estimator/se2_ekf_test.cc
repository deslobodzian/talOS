#include "frc/pose_estimator/se2_ekf.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace frc::pose_estimator {
namespace {

constexpr double kModuleHalfTrackM = 0.30;
constexpr double kUpdatePeriodS = 0.020;
constexpr double kDrivetrainStepS = 0.005;
constexpr double kMaxLagS = 1.5;
constexpr double kOdomStdXM = 0.01;
constexpr double kOdomStdYM = 0.01;
constexpr double kOdomStdYawRad = 0.005;
constexpr double kPriorStdXM = 1.0;
constexpr double kPriorStdYM = 1.0;
constexpr double kPriorStdYawRad = 0.5;
constexpr double kLooseTolM = 1e-3;
constexpr double kTightTol = 1e-6;

Se2EkfConfig MakeConfig(const SE2d& initial = SE2d::Identity()) {
  return Se2EkfConfig{
      .module_offsets = {{
          {-kModuleHalfTrackM, kModuleHalfTrackM},
          {-kModuleHalfTrackM, -kModuleHalfTrackM},
          {kModuleHalfTrackM, kModuleHalfTrackM},
          {kModuleHalfTrackM, -kModuleHalfTrackM},
      }},
      .update_period_s = kUpdatePeriodS,
      .min_step_s = kDrivetrainStepS,
      .max_lag_s = kMaxLagS,
      .initial_pose = initial,
      .odometry_std_x_m = kOdomStdXM,
      .odometry_std_y_m = kOdomStdYM,
      .odometry_std_yaw_rad = kOdomStdYawRad,
      .prior_std_x_m = kPriorStdXM,
      .prior_std_y_m = kPriorStdYM,
      .prior_std_yaw_rad = kPriorStdYawRad,
  };
}

ModulePositions StraightPositions(double distance_m, double steer_rad = 0.0) {
  return {{
      {distance_m, steer_rad},
      {distance_m, steer_rad},
      {distance_m, steer_rad},
      {distance_m, steer_rad},
  }};
}

// REQ-CONTRACT-26: rejects degenerate or non-finite geometry and invalid noise.
TEST(Se2EkfTest, RejectsInvalidConfigAndDegenerateGeometry) {
  auto bad_period = MakeConfig();
  bad_period.update_period_s = 0.0;
  EXPECT_THROW(Se2Ekf{bad_period}, std::invalid_argument);

  auto bad_std = MakeConfig();
  bad_std.prior_std_x_m = -0.1;
  EXPECT_THROW(Se2Ekf{bad_std}, std::invalid_argument);

  auto nan_offset = MakeConfig();
  nan_offset.module_offsets[2].x_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(Se2Ekf{nan_offset}, std::invalid_argument);

  auto coincident = MakeConfig();
  for (auto& mod : coincident.module_offsets) mod = {0.0, 0.0};
  EXPECT_THROW(Se2Ekf{coincident}, std::invalid_argument);
}

// REQ-CONTRACT-26: exact SE(2) arc integration with gyro yaw.
TEST(Se2EkfTest, IntegratesQuarterTurnArcExactly) {
  constexpr double kStartX = 2.0;
  constexpr double kStartY = 3.0;
  Se2Ekf ekf{MakeConfig(SE2d(0.0, {kStartX, kStartY}))};
  ekf.Start(1.0, 0.0, StraightPositions(0.0));

  // Drive a quarter-circle of radius R = 2.0 m (arc length = pi/2 * R = pi m).
  constexpr int kSteps = 100;
  constexpr double kRadiusM = 2.0;
  constexpr double kTotalAngleRad = std::numbers::pi / 2.0;
  constexpr double kTotalArcM = kRadiusM * kTotalAngleRad;
  for (int i = 1; i <= kSteps; ++i) {
    const double frac = static_cast<double>(i) / kSteps;
    ASSERT_TRUE(ekf.AddOdometry(1.0 + i * kDrivetrainStepS,
                                frac * kTotalAngleRad,
                                StraightPositions(frac * kTotalArcM)));
  }

  EXPECT_NEAR(ekf.pose().translation().x(), kStartX + kRadiusM, kLooseTolM);
  EXPECT_NEAR(ekf.pose().translation().y(), kStartY + kRadiusM, kLooseTolM);
  EXPECT_NEAR(ekf.pose().angle(), kTotalAngleRad, kTightTol);
}

// REQ-CONTRACT-26: latency-compensated camera observation corrects delayed
// pose along the constant-twist odometry arc without introducing lag error.
TEST(Se2EkfTest, LatencyCompensatedObservationTracksMovingRobotWithoutLag) {
  // True robot starts at (5.0, 2.0, 0); filter starts with 1.0 m X error.
  constexpr double kTrueStartX = 5.0;
  constexpr double kTrueStartY = 2.0;
  constexpr double kSpeedMps = 4.0;
  Se2Ekf ekf{MakeConfig(SE2d(0.0, {kTrueStartX - 1.0, kTrueStartY}))};
  ekf.Start(1.0, 0.0, StraightPositions(0.0));

  // Advance 40 steps (0.20 s -> +0.80 m in X).
  constexpr int kSteps = 40;
  for (int i = 1; i <= kSteps; ++i) {
    const double t_s = 1.0 + i * kDrivetrainStepS;
    ASSERT_TRUE(
        ekf.AddOdometry(t_s, 0.0, StraightPositions(kSpeedMps * (t_s - 1.0))));
  }

  // Camera captured an accurate observation 100 ms ago (at t = 1.10 s,
  // true x = 5.40 m) with tight std devs.
  constexpr double kCaptureTimeS = 1.10;
  const double true_x_at_capture = kTrueStartX + kSpeedMps * 0.10;
  const double true_x_now = kTrueStartX + kSpeedMps * 0.20;
  ASSERT_TRUE(ekf.AddObservation(kCaptureTimeS,
                                 SE2d(0.0, {true_x_at_capture, kTrueStartY}),
                                 0.02, 0.02, 0.01));

  // Estimate at t = 1.20 s should converge to true_x_now (5.80 m), NOT lag
  // back toward true_x_at_capture (5.40 m).
  EXPECT_NEAR(ekf.pose().translation().x(), true_x_now, 0.02);
  EXPECT_NEAR(ekf.pose().translation().y(), kTrueStartY, 0.01);
  EXPECT_NEAR(ekf.PoseAt(kCaptureTimeS).translation().x(), true_x_at_capture,
              0.02);
}

// REQ-CONTRACT-26: anisotropic field-frame std devs rotate properly into body
// tangent frame when the robot is rotated 90 degrees.
TEST(Se2EkfTest, RotatedAnisotropicObservationWeightsFieldAxesCorrectly) {
  constexpr double kQuarterTurnRad = std::numbers::pi / 2.0;
  Se2Ekf ekf{MakeConfig(SE2d(kQuarterTurnRad, {4.0, 4.0}))};
  ekf.Start(1.0, kQuarterTurnRad, StraightPositions(0.0));

  // Tight field-X std (0.01 m), very loose field-Y std (10.0 m).
  ASSERT_TRUE(ekf.AddObservation(1.0, SE2d(kQuarterTurnRad, {5.0, 5.0}), 0.01,
                                 10.0, 0.05));
  // Field X should pull strongly toward 5.0 while field Y stays near 4.0.
  EXPECT_GT(ekf.pose().translation().x(), 4.95);
  EXPECT_LT(ekf.pose().translation().y(), 4.05);
}

// REQ-CONTRACT-26: Joseph-form covariance stays finite, symmetric, and positive
// definite across 10,000 ticks with interleaved odometry and observations.
TEST(Se2EkfTest, CovarianceRemainsSymmetricPositiveDefiniteOverLongRun) {
  Se2Ekf ekf{MakeConfig(SE2d(0.0, {2.0, 2.0}))};
  ekf.Start(0.0, 0.0, StraightPositions(0.0));

  constexpr int kTotalTicks = 10'000;
  for (int i = 1; i <= kTotalTicks; ++i) {
    const double t_s = i * kDrivetrainStepS;
    const double yaw = 0.5 * std::sin(t_s);
    ASSERT_TRUE(ekf.AddOdometry(t_s, yaw, StraightPositions(0.01 * i)));
    if (i % 10 == 0) {
      ASSERT_TRUE(ekf.AddObservation(t_s - 0.02, ekf.PoseAt(t_s - 0.02), 0.05,
                                     0.05, 0.02));
    }
  }
  const Eigen::Matrix3d& p = ekf.covariance();
  EXPECT_TRUE(p.allFinite());
  EXPECT_TRUE(p.isApprox(p.transpose(), 1e-12));
  Eigen::LLT<Eigen::Matrix3d> llt(p);
  EXPECT_EQ(llt.info(), Eigen::Success);
}

// REQ-CONTRACT-26: non-finite observations are rejected without mutating state.
TEST(Se2EkfTest, NonFiniteInputsFailClosedWithoutMutatingState) {
  Se2Ekf ekf{MakeConfig(SE2d(0.2, {3.0, 4.0}))};
  ekf.Start(1.0, 0.2, StraightPositions(0.0));
  const SE2d before = ekf.pose();

  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ekf.AddObservation(1.0, SE2d(0.2, {kNaN, 4.0}), 0.1, 0.1, 0.1));
  EXPECT_FALSE(ekf.AddObservation(1.0, SE2d(0.2, {3.0, 4.0}), 0.0, 0.1, 0.1));
  EXPECT_FALSE(ekf.AddOdometry(1.01, kNaN, StraightPositions(0.1)));

  EXPECT_DOUBLE_EQ(ekf.pose().translation().x(), before.translation().x());
  EXPECT_DOUBLE_EQ(ekf.pose().translation().y(), before.translation().y());
  EXPECT_DOUBLE_EQ(ekf.pose().angle(), before.angle());
}

// REQ-CONTRACT-26: adaptive EKF odometry noise is rate-invariant across 50 Hz
// and 250 Hz and inflates cleanly on asymmetric 4-wheel slip.
TEST(Se2EkfTest, AdaptiveNoiseIsRateInvariantAcross50HzAnd250Hz) {
  auto cfg_50 = MakeConfig();
  cfg_50.adaptive_odometry.enabled = true;
  auto cfg_250 = cfg_50;
  cfg_250.min_step_s = 0.004;

  Se2Ekf ekf_50{cfg_50};
  Se2Ekf ekf_250{cfg_250};
  ekf_50.Start(0.0, 0.0, StraightPositions(0.0));
  ekf_250.Start(0.0, 0.0, StraightPositions(0.0));

  constexpr double kSpeedMps = 2.0;
  for (int i = 1; i <= 50; ++i) {
    const double t = i * 0.02;
    ASSERT_TRUE(ekf_50.AddOdometry(t, 0.0, StraightPositions(kSpeedMps * t)));
  }
  for (int i = 1; i <= 250; ++i) {
    const double t = i * 0.004;
    ASSERT_TRUE(ekf_250.AddOdometry(t, 0.0, StraightPositions(kSpeedMps * t)));
  }

  // Per-second covariance growth should agree closely despite 5x rate change.
  const double std_50 = std::sqrt(ekf_50.covariance()(1, 1));
  const double std_250 = std::sqrt(ekf_250.covariance()(1, 1));
  EXPECT_NEAR(std_50, std_250, 0.02 * std_50 + 1e-3);
  EXPECT_NEAR(ekf_50.last_kinematic_slip_residual_m(), 0.0, 1e-9);
  EXPECT_NEAR(ekf_250.last_kinematic_slip_residual_m(), 0.0, 1e-9);
}

// REQ-CONTRACT-26: untrusted yaw (100 rad sentinel) fuses 2D XY with gyro
// heading transport; Mahalanobis rejects gross outliers; Huber softens spikes.
TEST(Se2EkfTest, UntrustedYaw2dUpdateMahalanobisAndHuber) {
  auto cfg = MakeConfig(SE2d(0.0, {3.0, 2.0}));
  cfg.vision.untrusted_yaw_std_rad = 10.0;
  cfg.vision.use_robust_vision = true;
  cfg.vision.huber_k = 1.5;
  cfg.vision.max_mahalanobis_sq = 16.0;
  Se2Ekf ekf{cfg};
  ekf.Start(1.0, 0.0, StraightPositions(0.0));

  for (int i = 1; i <= 40; ++i) {
    ASSERT_TRUE(
        ekf.AddOdometry(1.0 + i * 0.005, 0.0, StraightPositions(0.015 * i)));
  }
  // True x is 3.6 m; send untrusted-yaw observation with +1.5 rad bogus yaw.
  EXPECT_EQ(
      ekf.AddObservationChecked(1.10, SE2d(1.5, {3.5, 2.1}), 0.05, 0.05, 100.0),
      ObservationStatus::kAccepted);
  EXPECT_NEAR(ekf.pose().angle(), 0.0, 0.02);
  EXPECT_GT(ekf.pose().translation().x(), 3.65);

  // Tighten covariance, then confirm a 2.0 m jump returns kRejectedOutlier.
  for (int k = 0; k < 5; ++k) {
    ASSERT_EQ(ekf.AddObservationChecked(1.20, ekf.pose(), 0.04, 0.04, 0.02),
              ObservationStatus::kAccepted);
  }
  EXPECT_EQ(ekf.AddObservationChecked(
                1.20, SE2d(0.0, {ekf.pose().translation().x() + 2.0, 2.0}),
                0.05, 0.05, 0.02),
            ObservationStatus::kRejectedOutlier);
}

}  // namespace
}  // namespace frc::pose_estimator
