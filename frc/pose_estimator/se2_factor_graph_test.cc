#include "frc/pose_estimator/se2_factor_graph.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

#include "frc/pose_estimator/se2_ekf.h"

namespace frc::pose_estimator {
namespace {

constexpr double kWheelBaseHalfM = 0.3175;
constexpr double kTrackWidthHalfM = 0.2413;
constexpr double kUpdatePeriodS = 0.020;
constexpr double kDrivetrainStepS = 0.004;
constexpr double kMaxLagS = 1.5;
constexpr double kKeyframeMinDtS = 0.020;

ModuleOffsets DefaultOffsets() {
  return {{
      {-kWheelBaseHalfM, kTrackWidthHalfM},
      {-kWheelBaseHalfM, -kTrackWidthHalfM},
      {kWheelBaseHalfM, kTrackWidthHalfM},
      {kWheelBaseHalfM, -kTrackWidthHalfM},
  }};
}

Se2FactorGraphConfig MakeFgConfig(const SE2d& initial = SE2d::Identity(),
                                  bool adaptive = false, bool robust = false,
                                  double max_maha_sq = 0.0) {
  Se2FactorGraphConfig cfg{};
  cfg.module_offsets = DefaultOffsets();
  cfg.update_period_s = kUpdatePeriodS;
  cfg.min_step_s = kDrivetrainStepS;
  cfg.max_lag_s = kMaxLagS;
  cfg.keyframe_min_dt_s = kKeyframeMinDtS;
  cfg.initial_pose = initial;
  cfg.odometry_std_x_m = 0.08;
  cfg.odometry_std_y_m = 0.08;
  cfg.odometry_std_yaw_rad = 0.001;
  cfg.prior_std_x_m = 0.25;
  cfg.prior_std_y_m = 0.25;
  cfg.prior_std_yaw_rad = 0.10;
  cfg.adaptive_odometry.enabled = adaptive;
  cfg.vision.use_robust_vision = robust;
  cfg.vision.huber_k = 1.5;
  cfg.vision.max_mahalanobis_sq = max_maha_sq;
  return cfg;
}

Se2EkfConfig MakeBaselineEkfConfig(const SE2d& initial = SE2d::Identity()) {
  // Matches talOS's default non-adaptive pose_estimator.toml tuning.
  Se2EkfConfig cfg{};
  cfg.module_offsets = DefaultOffsets();
  cfg.update_period_s = kUpdatePeriodS;
  cfg.min_step_s = kDrivetrainStepS;
  cfg.max_lag_s = kMaxLagS;
  cfg.initial_pose = initial;
  cfg.odometry_std_x_m = 0.01;
  cfg.odometry_std_y_m = 0.01;
  cfg.odometry_std_yaw_rad = 0.005;
  cfg.prior_std_x_m = 0.25;
  cfg.prior_std_y_m = 0.25;
  cfg.prior_std_yaw_rad = 0.10;
  return cfg;
}

bool IsSymmetricPsd3(const Eigen::Matrix3d& cov) {
  if (!cov.allFinite() || !cov.isApprox(cov.transpose(), 1e-10)) return false;
  Eigen::LLT<Eigen::Matrix3d> llt(cov);
  return llt.info() == Eigen::Success;
}

struct SwerveSim {
  ModuleOffsets offsets{DefaultOffsets()};
  SE2d true_pose{SE2d::Identity()};
  std::array<double, kModuleCount> wheel_dist_m{};
  ModulePositions positions{};
  double gyro_yaw_rad{0.0};
  double wheel_scale{1.0};
  double gyro_scale{1.0};

  struct TruthRecord {
    double t_s{};
    SE2d pose{};
  };
  std::vector<TruthRecord> history{};

  explicit SwerveSim(const SE2d& start_pose = SE2d::Identity(),
                     double w_scale = 1.0, double g_scale = 1.0)
      : true_pose(start_pose), wheel_scale(w_scale), gyro_scale(g_scale) {}

  void Init(double t_s) {
    history.clear();
    history.push_back({t_s, true_pose});
  }

  void Step(double t_s, double dt_s, double true_vx, double true_vy,
            double true_omega, double wheel_vx, double wheel_vy,
            double wheel_omega,
            const std::array<double, kModuleCount>& asym_slip_m = {}) {
    const SE2d::Vector3 true_twist(true_omega * dt_s, true_vx * dt_s,
                                   true_vy * dt_s);
    true_pose = true_pose.boxplus(true_twist);
    true_pose = SE2d(WrapAngleRad(true_pose.angle()), true_pose.translation());

    gyro_yaw_rad += gyro_scale * true_omega * dt_s;
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      const double wx = wheel_vx - wheel_omega * offsets[i].y_m;
      const double wy = wheel_vy + wheel_omega * offsets[i].x_m;
      const double speed = std::hypot(wx, wy);
      if (speed > 1e-9) {
        positions[i].angle_rad = std::atan2(wy, wx);
      }
      wheel_dist_m[i] += wheel_scale * speed * dt_s + asym_slip_m[i];
      positions[i].distance_m = wheel_dist_m[i];
    }
    history.push_back({t_s, true_pose});
  }

  void StepNominal(double t_s, double dt_s, double vx, double vy,
                   double omega) {
    Step(t_s, dt_s, vx, vy, omega, vx, vy, omega);
  }

  SE2d TruePoseAt(double t_s) const {
    if (history.empty()) return true_pose;
    if (t_s <= history.front().t_s) return history.front().pose;
    if (t_s >= history.back().t_s) return history.back().pose;
    auto it = std::lower_bound(
        history.begin(), history.end(), t_s,
        [](const TruthRecord& r, double t) { return r.t_s < t; });
    if (it == history.begin()) return it->pose;
    const auto prev = std::prev(it);
    const double alpha =
        std::clamp((t_s - prev->t_s) / (it->t_s - prev->t_s), 0.0, 1.0);
    return prev->pose.boxplus(it->pose.boxminus(prev->pose) * alpha);
  }
};

// REQ-CONTRACT-26: rejects invalid config parameters and degenerate geometry.
TEST(Se2FactorGraphTest, RejectsInvalidConfigAndDegenerateGeometry) {
  auto bad_dt = MakeFgConfig();
  bad_dt.keyframe_min_dt_s = 0.0;
  EXPECT_THROW(Se2FactorGraph{bad_dt}, std::invalid_argument);

  auto bad_huber = MakeFgConfig();
  bad_huber.vision.huber_k = -1.0;
  EXPECT_THROW(Se2FactorGraph{bad_huber}, std::invalid_argument);

  auto bad_maha = MakeFgConfig();
  bad_maha.vision.max_mahalanobis_sq = -0.5;
  EXPECT_THROW(Se2FactorGraph{bad_maha}, std::invalid_argument);

  auto bad_geom = MakeFgConfig();
  for (auto& m : bad_geom.module_offsets) m = {0.0, 0.0};
  EXPECT_THROW(Se2FactorGraph{bad_geom}, std::invalid_argument);
}

// REQ-CONTRACT-26: exact arc integration, bounded fixed-lag window over 40 s at
// 250 Hz (10,000 samples), and symmetric PSD marginal covariance throughout.
TEST(Se2FactorGraphTest, BoundedFixedLagWindowAndPsdCovarianceOverLongRun) {
  const SE2d start(0.25, {2.0, 3.0});
  Se2FactorGraph fg{MakeFgConfig(start, /*adaptive=*/true, /*robust=*/true,
                                 /*max_maha_sq=*/16.0)};
  SwerveSim sim{start};
  sim.Init(1.0);
  fg.Start(1.0, sim.gyro_yaw_rad, sim.positions);
  EXPECT_EQ(fg.active_keyframe_count(), 1u);

  constexpr int kTotalSteps = 10'000;  // 40 s at 250 Hz.
  for (int i = 1; i <= kTotalSteps; ++i) {
    const double t_s = 1.0 + i * kDrivetrainStepS;
    const double vx = 1.5 + 0.5 * std::sin(0.5 * t_s);
    const double vy = 0.4 * std::cos(0.7 * t_s);
    const double omega = 0.6 * std::sin(0.3 * t_s);
    sim.StepNominal(t_s, kDrivetrainStepS, vx, vy, omega);
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));

    if (i % 15 == 0) {
      const double obs_t = t_s - 0.04;
      const SE2d gt = sim.TruePoseAt(obs_t);
      EXPECT_EQ(fg.AddObservationChecked(obs_t, gt, 0.05, 0.05, 0.02),
                ObservationStatus::kAccepted);
    }
    if (i % 500 == 0) {
      EXPECT_LE(fg.active_keyframe_count(), kMaxFactorGraphKeyframes);
      EXPECT_LE(fg.active_vision_factor_count(), kMaxFactorGraphVisionFactors);
      EXPECT_TRUE(IsSymmetricPsd3(fg.covariance()));
    }
  }

  EXPECT_EQ(fg.solver_failure_count(), 0u);
  EXPECT_LE(fg.active_keyframe_count(), 80u);
  EXPECT_NEAR(fg.pose().translation().x(), sim.true_pose.translation().x(),
              0.01);
  EXPECT_NEAR(fg.pose().translation().y(), sim.true_pose.translation().y(),
              0.01);
  EXPECT_NEAR(WrapAngleRad(fg.pose().angle() - sim.true_pose.angle()), 0.0,
              0.01);
}

// REQ-CONTRACT-26: adaptive odometry noise yields zero rigid-body slip
// residual, zero false acceleration during high-spin constant inertial
// velocity, and inflates cleanly on 4-wheel slip, gyro-vs-wheel yaw scrub, and
// impact.
TEST(Se2FactorGraphTest, AdaptiveOdometryDetectsSlipYawScrubAndImpact) {
  Se2FactorGraph fg{MakeFgConfig(SE2d::Identity(), /*adaptive=*/true)};
  SwerveSim sim{SE2d::Identity()};
  sim.Init(1.0);
  fg.Start(1.0, sim.gyro_yaw_rad, sim.positions);

  // 1) Stationary: tight sigma, zero slip residual.
  double t_s = 1.0;
  for (int i = 0; i < 20; ++i) {
    t_s += kDrivetrainStepS;
    sim.StepNominal(t_s, kDrivetrainStepS, 0.0, 0.0, 0.0);
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
  }
  const double stationary_sigma = fg.last_odometry_sigma_xy_m();
  EXPECT_LT(stationary_sigma, 0.01);
  EXPECT_NEAR(fg.last_kinematic_slip_residual_m(), 0.0, 1e-9);

  // 2) Constant inertial velocity while spinning briskly (3 rad/s):
  // rigid-body residual stays ~0 and rotated body velocity prevents false
  // impact acceleration spikes.
  for (int i = 0; i < 50; ++i) {
    t_s += kDrivetrainStepS;
    const double heading = sim.true_pose.angle();
    const double vx_body = 2.0 * std::cos(heading);
    const double vy_body = -2.0 * std::sin(heading);
    sim.StepNominal(t_s, kDrivetrainStepS, vx_body, vy_body, 3.0);
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
  }
  const double spinning_sigma = fg.last_odometry_sigma_xy_m();
  EXPECT_NEAR(fg.last_kinematic_slip_residual_m(), 0.0, 1e-6);
  EXPECT_GT(spinning_sigma, stationary_sigma);
  EXPECT_LT(spinning_sigma, 0.05);

  // 3) Asymmetric 4-wheel slip + gyro-vs-wheel yaw scrub + impact deceleration.
  double max_slip_sigma = 0.0;
  double max_kin_residual = 0.0;
  for (int i = 0; i < 25; ++i) {
    t_s += kDrivetrainStepS;
    sim.Step(t_s, kDrivetrainStepS, 0.2, -0.8, 1.8, 2.0, 0.2, 0.0,
             {0.008, -0.003, 0.006, -0.002});
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
    max_slip_sigma = std::max(max_slip_sigma, fg.last_odometry_sigma_xy_m());
    max_kin_residual =
        std::max(max_kin_residual, fg.last_kinematic_slip_residual_m());
  }
  EXPECT_GT(max_kin_residual, 0.01);
  EXPECT_GT(max_slip_sigma, 0.15);
}

// REQ-CONTRACT-26: untrusted yaw (Theia 100 rad sentinel or +inf) fuses pure 2D
// XY using gyro-tracked moving transport without corrupting heading.
TEST(Se2FactorGraphTest, UntrustedYawTransportsWithGyroAndLeavesHeadingIntact) {
  const SE2d est_start(0.0, {3.0, 2.0});
  const SE2d true_start(0.0, {3.4, 1.7});
  Se2FactorGraph fg{MakeFgConfig(est_start, /*adaptive=*/true)};
  SwerveSim sim{true_start};
  sim.Init(1.0);
  fg.Start(1.0, sim.gyro_yaw_rad, sim.positions);

  double t_s = 1.0;
  for (int i = 1; i <= 50; ++i) {
    t_s = 1.0 + i * kDrivetrainStepS;
    sim.StepNominal(t_s, kDrivetrainStepS, 3.0, 0.0, 0.5);
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
  }

  const double heading_before = fg.pose().angle();
  const double obs_t = t_s - 0.08;
  const SE2d gt_obs = sim.TruePoseAt(obs_t);
  // Wild 1.8 rad yaw error flagged via Theia's 100.0 rad untrusted sentinel.
  const SE2d bad_yaw_obs(WrapAngleRad(gt_obs.angle() + 1.8),
                         gt_obs.translation());
  for (int k = 0; k < 6; ++k) {
    EXPECT_EQ(fg.AddObservationChecked(obs_t, bad_yaw_obs, 0.05, 0.05, 100.0),
              ObservationStatus::kAccepted);
  }

  // Heading remains pinned to gyro while XY converges to ground truth.
  EXPECT_NEAR(WrapAngleRad(fg.pose().angle() - heading_before), 0.0, 0.03);
  EXPECT_NEAR(fg.pose().translation().x(), sim.true_pose.translation().x(),
              0.08);
  EXPECT_NEAR(fg.pose().translation().y(), sim.true_pose.translation().y(),
              0.08);

  // +infinity yaw std dev also routes cleanly to 2D XY-only fusion.
  EXPECT_EQ(
      fg.AddObservationChecked(
          obs_t,
          SE2d(std::numeric_limits<double>::quiet_NaN(), gt_obs.translation()),
          0.05, 0.05, std::numeric_limits<double>::infinity()),
      ObservationStatus::kAccepted);
}

// REQ-CONTRACT-26: Huber M-estimator downweights moderate outliers and
// Mahalanobis chi-squared gating rejects gross outliers cleanly.
TEST(Se2FactorGraphTest, HuberDownweightsAndMahalanobisRejectsOutliers) {
  const SE2d start(0.0, {4.0, 3.0});
  Se2FactorGraph gaussian_fg{MakeFgConfig(start, false, /*robust=*/false)};
  Se2FactorGraph huber_fg{MakeFgConfig(start, false, /*robust=*/true)};
  Se2FactorGraph gated_fg{
      MakeFgConfig(start, false, /*robust=*/true, /*max_maha_sq=*/16.0)};

  SwerveSim sim{start};
  sim.Init(1.0);
  gaussian_fg.Start(1.0, 0.0, sim.positions);
  huber_fg.Start(1.0, 0.0, sim.positions);
  gated_fg.Start(1.0, 0.0, sim.positions);

  // Establish tight pose covariance with a few clean observations.
  double t_s = 1.0;
  for (int i = 1; i <= 25; ++i) {
    t_s = 1.0 + i * kDrivetrainStepS;
    sim.StepNominal(t_s, kDrivetrainStepS, 0.0, 0.0, 0.0);
    ASSERT_TRUE(gaussian_fg.AddOdometry(t_s, 0.0, sim.positions));
    ASSERT_TRUE(huber_fg.AddOdometry(t_s, 0.0, sim.positions));
    ASSERT_TRUE(gated_fg.AddOdometry(t_s, 0.0, sim.positions));
    if (i % 5 == 0) {
      ASSERT_EQ(gaussian_fg.AddObservationChecked(t_s, start, 0.05, 0.05, 0.03),
                ObservationStatus::kAccepted);
      ASSERT_EQ(huber_fg.AddObservationChecked(t_s, start, 0.05, 0.05, 0.03),
                ObservationStatus::kAccepted);
      ASSERT_EQ(gated_fg.AddObservationChecked(t_s, start, 0.05, 0.05, 0.03),
                ObservationStatus::kAccepted);
    }
  }

  // Inject a 1.5 m outlier with overconfident 0.05 m std dev.
  const SE2d outlier(0.0, {5.5, 3.0});
  ASSERT_EQ(gaussian_fg.AddObservationChecked(t_s, outlier, 0.05, 0.05, 0.03),
            ObservationStatus::kAccepted);
  ASSERT_EQ(huber_fg.AddObservationChecked(t_s, outlier, 0.05, 0.05, 0.03),
            ObservationStatus::kAccepted);
  EXPECT_EQ(gated_fg.AddObservationChecked(t_s, outlier, 0.05, 0.05, 0.03),
            ObservationStatus::kRejectedOutlier);

  const double gauss_err =
      (gaussian_fg.pose().translation() - start.translation()).norm();
  const double huber_err =
      (huber_fg.pose().translation() - start.translation()).norm();
  const double gated_err =
      (gated_fg.pose().translation() - start.translation()).norm();
  EXPECT_LT(huber_err, gauss_err * 0.45);
  EXPECT_LT(gated_err, 1e-3);
}

// REQ-CONTRACT-26: Benchmark 1 (from 2027-swerve-theia) — defender impact +
// asymmetric wheel slip + 80 ms delayed vision recovery.
TEST(Se2FactorGraphTest, Benchmark1SlipImpactRecoveryBeatsFixedEkf) {
  const SE2d start(0.0, {4.0, 3.0});
  Se2FactorGraph fg{
      MakeFgConfig(start, /*adaptive=*/true, /*robust=*/true, 16.0)};
  Se2Ekf baseline_ekf{MakeBaselineEkfConfig(start)};

  SwerveSim sim{start};
  sim.Init(1.0);
  fg.Start(1.0, sim.gyro_yaw_rad, sim.positions);
  baseline_ekf.Start(1.0, sim.gyro_yaw_rad, sim.positions);

  std::mt19937 rng{202701u};
  std::normal_distribution<double> xy_noise{0.0, 0.04};
  std::normal_distribution<double> yaw_noise{0.0, 0.02};

  double fg_rec_sq = 0.0;
  double ekf_rec_sq = 0.0;
  double fg_all_sq = 0.0;
  double ekf_all_sq = 0.0;
  int rec_n = 0;
  int all_n = 0;
  double fg_conv_s = -1.0;
  double ekf_conv_s = -1.0;
  double max_slip_sigma = 0.0;

  for (int step = 1; step <= 1000; ++step) {
    const double t_s = 1.0 + step * kDrivetrainStepS;
    const double rel_t = step * kDrivetrainStepS;
    if (rel_t < 1.20) {
      sim.StepNominal(t_s, kDrivetrainStepS, 2.0, 0.3, 0.3);
    } else if (rel_t < 1.56) {
      sim.Step(t_s, kDrivetrainStepS, 0.2, -0.8, 1.6, 2.0, 0.2, 0.0,
               {0.008, -0.003, 0.006, -0.002});
    } else {
      sim.StepNominal(t_s, kDrivetrainStepS, 1.5, -0.4, -0.3);
    }

    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
    ASSERT_TRUE(baseline_ekf.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));
    if (rel_t >= 1.20 && rel_t < 1.60) {
      max_slip_sigma = std::max(max_slip_sigma, fg.last_odometry_sigma_xy_m());
    }

    const bool visible = (rel_t >= 0.12 && rel_t < 1.20) || (rel_t >= 1.60);
    if (visible && (step % 12 == 0)) {
      const double obs_t = t_s - 0.080;
      const SE2d gt = sim.TruePoseAt(obs_t);
      const SE2d meas(WrapAngleRad(gt.angle() + yaw_noise(rng)),
                      {gt.translation().x() + xy_noise(rng),
                       gt.translation().y() + xy_noise(rng)});
      (void)fg.AddObservationChecked(obs_t, meas, 0.18, 0.18, 0.08);
      (void)baseline_ekf.AddObservationChecked(obs_t, meas, 0.18, 0.18, 0.08);
    }

    const double fg_e =
        (fg.pose().translation() - sim.true_pose.translation()).norm();
    const double ekf_e =
        (baseline_ekf.pose().translation() - sim.true_pose.translation())
            .norm();
    if (rel_t >= 0.20) {
      fg_all_sq += fg_e * fg_e;
      ekf_all_sq += ekf_e * ekf_e;
      ++all_n;
    }
    if (rel_t >= 1.60 && rel_t <= 2.60) {
      fg_rec_sq += fg_e * fg_e;
      ekf_rec_sq += ekf_e * ekf_e;
      ++rec_n;
      if (fg_conv_s < 0.0 && fg_e < 0.15) fg_conv_s = rel_t - 1.60;
      if (ekf_conv_s < 0.0 && ekf_e < 0.15) ekf_conv_s = rel_t - 1.60;
    }
  }

  const double fg_rec_rmse = std::sqrt(fg_rec_sq / rec_n);
  const double ekf_rec_rmse = std::sqrt(ekf_rec_sq / rec_n);
  const double fg_all_rmse = std::sqrt(fg_all_sq / all_n);
  const double ekf_all_rmse = std::sqrt(ekf_all_sq / all_n);
  const double fg_final_err =
      (fg.pose().translation() - sim.true_pose.translation()).norm();
  EXPECT_GT(max_slip_sigma, 0.08);
  EXPECT_GE(fg_conv_s, 0.0);
  EXPECT_GE(ekf_conv_s, 0.0);
  EXPECT_LT(fg_conv_s, ekf_conv_s);
  EXPECT_LT(fg_rec_rmse, ekf_rec_rmse);
  EXPECT_LT(fg_all_rmse, ekf_all_rmse);
  EXPECT_LT(fg_final_err, 0.06);
}

// REQ-CONTRACT-26: Benchmark 3 & 5 (from 2027-swerve-theia) — curved S-path
// with 120 ms delayed multi-tag vision and noisy jitter rejection.
TEST(Se2FactorGraphTest, Benchmark5CurvedPathDelayedVisionAndJitterRejection) {
  const SE2d true_start(0.0, {4.0, 2.5});
  const SE2d est_start(8.0 * std::numbers::pi / 180.0, {4.15, 2.38});
  Se2FactorGraph fg{
      MakeFgConfig(est_start, /*adaptive=*/true, /*robust=*/true, 16.0)};
  SwerveSim sim{true_start, /*w_scale=*/1.02, /*g_scale=*/1.015};
  sim.Init(1.0);
  fg.Start(1.0, sim.gyro_yaw_rad, sim.positions);

  std::mt19937 rng{202705u};
  std::normal_distribution<double> xy_noise{0.0, 0.08};
  std::normal_distribution<double> yaw_noise{0.0, 0.04};

  double pos_sq = 0.0;
  double yaw_sq = 0.0;
  int n = 0;

  for (int step = 1; step <= 1250; ++step) {
    const double t_s = 1.0 + step * kDrivetrainStepS;
    const double rel_t = step * kDrivetrainStepS;
    const double omega = (rel_t < 2.5) ? 1.6 : -1.6;
    sim.StepNominal(t_s, kDrivetrainStepS, 2.0, 0.35, omega);
    ASSERT_TRUE(fg.AddOdometry(t_s, sim.gyro_yaw_rad, sim.positions));

    if (rel_t >= 0.16 && (step % 17 == 0)) {
      const double obs_t = t_s - 0.120;
      const SE2d gt = sim.TruePoseAt(obs_t);
      const SE2d meas(WrapAngleRad(gt.angle() + yaw_noise(rng)),
                      {gt.translation().x() + xy_noise(rng),
                       gt.translation().y() + xy_noise(rng)});
      (void)fg.AddObservationChecked(obs_t, meas, 0.12, 0.12, 0.05);
    }

    if (step % 25 == 0) {
      EXPECT_TRUE(IsSymmetricPsd3(fg.covariance()));
    }
    if (rel_t >= 0.60) {
      const double pe =
          (fg.pose().translation() - sim.true_pose.translation()).norm();
      const double ye = WrapAngleRad(fg.pose().angle() - sim.true_pose.angle());
      pos_sq += pe * pe;
      yaw_sq += ye * ye;
      ++n;
    }
  }

  const double pos_rmse_m = std::sqrt(pos_sq / n);
  const double yaw_rmse_deg =
      std::sqrt(yaw_sq / n) * (180.0 / std::numbers::pi);
  EXPECT_LT(pos_rmse_m, 0.08);
  EXPECT_LT(yaw_rmse_deg, 2.0);
}

}  // namespace
}  // namespace frc::pose_estimator
