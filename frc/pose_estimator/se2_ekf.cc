#include "frc/pose_estimator/se2_ekf.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace frc::pose_estimator {
namespace {

constexpr double kMinCovariancePivot = 1e-18;
constexpr double kSymmetryHalf = 0.5;

bool IsPositiveFinite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

Eigen::Matrix3d Symmetrize3(const Eigen::Matrix3d& m) noexcept {
  return kSymmetryHalf * (m + m.transpose());
}

Eigen::Matrix2d Symmetrize2(const Eigen::Matrix2d& m) noexcept {
  return kSymmetryHalf * (m + m.transpose());
}

Eigen::Matrix2d RotateFieldDiagCovToBody(const SE2d& pose, double x_std_m,
                                         double y_std_m) noexcept {
  const Eigen::Matrix2d r_field_to_body =
      pose.rotation().inverse().rotationMatrix();
  Eigen::Matrix2d r_xy_field = Eigen::Matrix2d::Zero();
  r_xy_field(0, 0) = x_std_m * x_std_m;
  r_xy_field(1, 1) = y_std_m * y_std_m;
  return Symmetrize2(r_field_to_body * r_xy_field *
                     r_field_to_body.transpose());
}

}  // namespace

Se2Ekf::Se2Ekf(const Se2EkfConfig& config)
    : config_(config), noise_model_(config.adaptive_odometry) {
  if (!IsPositiveFinite(config_.update_period_s)) {
    throw std::invalid_argument(
        "pose_estimator: update_period_s must be positive and finite");
  }
  if (!IsPositiveFinite(config_.min_step_s)) {
    throw std::invalid_argument(
        "pose_estimator: min_step_s must be positive and finite");
  }
  if (!IsPositiveFinite(config_.max_lag_s)) {
    throw std::invalid_argument(
        "pose_estimator: max_lag_s must be positive and finite");
  }
  if (!IsFinitePose(config_.initial_pose)) {
    throw std::invalid_argument("pose_estimator: initial_pose must be finite");
  }
  if (!IsPositiveFinite(config_.odometry_std_x_m) ||
      !IsPositiveFinite(config_.odometry_std_y_m) ||
      !IsPositiveFinite(config_.odometry_std_yaw_rad) ||
      !IsPositiveFinite(config_.prior_std_x_m) ||
      !IsPositiveFinite(config_.prior_std_y_m) ||
      !IsPositiveFinite(config_.prior_std_yaw_rad)) {
    throw std::invalid_argument(
        "pose_estimator: odometry_std and prior_std must be positive and "
        "finite");
  }
  ValidateVisionRobustConfig(config_.vision);

  kinematics_ldlt_ = BuildSwerveKinematicsLdlt(config_.module_offsets);
  estimate_ = config_.initial_pose;
  covariance_ = PriorCovariance();
}

Eigen::Matrix3d Se2Ekf::PriorCovariance() const noexcept {
  Eigen::Matrix3d p = Eigen::Matrix3d::Zero();
  p(0, 0) = config_.prior_std_yaw_rad * config_.prior_std_yaw_rad;
  p(1, 1) = config_.prior_std_x_m * config_.prior_std_x_m;
  p(2, 2) = config_.prior_std_y_m * config_.prior_std_y_m;
  return p;
}

void Se2Ekf::Start(double time_s, double yaw_rad,
                   const ModulePositions& positions) noexcept {
  head_ = 0;
  count_ = 0;
  estimate_ = config_.initial_pose;
  covariance_ = PriorCovariance();
  noise_model_.Reset();
  last_odometry_sigma_xy_m_ = 0.0;
  AppendSample(time_s, config_.initial_pose);
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
}

bool Se2Ekf::AddOdometry(double time_s, double yaw_rad,
                         const ModulePositions& positions) noexcept {
  if (count_ == 0 || !std::isfinite(time_s) || !std::isfinite(yaw_rad)) {
    return false;
  }
  const OdometrySample previous = SampleAt(count_ - 1);
  const double d_yaw_gyro_rad = WrapAngleRad(yaw_rad - last_yaw_rad_);
  const SwerveStepMetrics metrics =
      ComputeSwerveStepMetrics(last_positions_, positions, d_yaw_gyro_rad,
                               config_.module_offsets, kinematics_ldlt_);
  if (!metrics.kin_twist.allFinite()) return false;

  // Use gyro heading change in place of the wheel-derived angular delta,
  // matching SwerveDriveOdometry / SwerveDrive4PoseEstimator.
  SE2d::Vector3 twist = metrics.kin_twist;
  twist(0) = d_yaw_gyro_rad;

  const SE2d step_delta = SE2d::Exp(twist);
  const SE2d next_odom = previous.odometry * step_delta;
  const SE2d next_estimate = estimate_ * step_delta;
  if (!IsFinitePose(next_odom) || !IsFinitePose(next_estimate)) {
    return false;
  }

  // Exact SE(2) right-invariant prediction Jacobian:
  // (X * Exp(e)) * Exp(twist) = (X * Exp(twist)) * Exp(Ad_{Exp(-twist)} * e).
  const Eigen::Matrix3d f = SE2d::Exp(-twist).adjoint();
  const double dt_s = std::max(time_s - previous.time_s, config_.min_step_s);

  Eigen::Matrix3d q = Eigen::Matrix3d::Zero();
  if (config_.adaptive_odometry.enabled) {
    const OdometrySigmas sigmas = noise_model_.ComputeStepSigmas(
        dt_s, metrics, step_delta.translation().x(),
        step_delta.translation().y(), step_delta.angle());
    q(0, 0) = sigmas.yaw_rad * sigmas.yaw_rad;
    q(1, 1) = sigmas.x_m * sigmas.x_m;
    q(2, 2) = sigmas.y_m * sigmas.y_m;
    last_odometry_sigma_xy_m_ = noise_model_.last_sigma_xy_m();
  } else {
    const double scale = dt_s / config_.update_period_s;
    q(0, 0) =
        config_.odometry_std_yaw_rad * config_.odometry_std_yaw_rad * scale;
    q(1, 1) = config_.odometry_std_x_m * config_.odometry_std_x_m * scale;
    q(2, 2) = config_.odometry_std_y_m * config_.odometry_std_y_m * scale;
    last_odometry_sigma_xy_m_ =
        std::max(config_.odometry_std_x_m, config_.odometry_std_y_m) *
        std::sqrt(scale);
  }

  const Eigen::Matrix3d next_cov =
      Symmetrize3(f * covariance_ * f.transpose() + q);
  if (!next_cov.allFinite()) return false;

  AppendSample(time_s, next_odom);
  estimate_ =
      SE2d(WrapAngleRad(next_estimate.angle()), next_estimate.translation());
  covariance_ = next_cov;
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
  return true;
}

ObservationStatus Se2Ekf::AddObservationChecked(double time_s,
                                                const SE2d& obs_pose,
                                                double x_std_m, double y_std_m,
                                                double yaw_std_rad,
                                                bool gate_outlier) noexcept {
  if (count_ == 0 || !std::isfinite(time_s) || !IsPositiveFinite(x_std_m) ||
      !IsPositiveFinite(y_std_m) || std::isnan(yaw_std_rad) ||
      yaw_std_rad <= 0.0 || !std::isfinite(obs_pose.translation().x()) ||
      !std::isfinite(obs_pose.translation().y())) {
    return ObservationStatus::kRejectedInvalid;
  }

  const bool include_yaw = std::isfinite(yaw_std_rad) &&
                           yaw_std_rad < config_.vision.untrusted_yaw_std_rad;
  if (include_yaw && !std::isfinite(obs_pose.angle())) {
    return ObservationStatus::kRejectedInvalid;
  }

  // Latency compensation along the constant-twist odometry arc from capture
  // time `time_s` to the newest integrated sample. When vision yaw is
  // untrusted, transport translation using the filter's gyro-tracked heading
  // at `time_s` rather than rotating delta_odom by a noisy/untrusted yaw.
  const SE2d delta_odom = OdometryAt(time_s).inverse() * LatestOdometry();
  const SE2d base_obs =
      include_yaw ? obs_pose
                  : SE2d(WrapAngleRad(estimate_.angle() - delta_odom.angle()),
                         obs_pose.translation());
  const SE2d moved = base_obs * delta_odom;
  if (!IsFinitePose(moved)) {
    return ObservationStatus::kRejectedInvalid;
  }

  if (include_yaw) {
    return FuseObservation3d(moved, x_std_m, y_std_m, yaw_std_rad,
                             gate_outlier);
  }
  return FuseObservation2d(moved, x_std_m, y_std_m, gate_outlier);
}

bool Se2Ekf::AddObservation(double time_s, const SE2d& obs_pose, double x_std_m,
                            double y_std_m, double yaw_std_rad) noexcept {
  return AddObservationChecked(time_s, obs_pose, x_std_m, y_std_m, yaw_std_rad,
                               /*gate_outlier=*/true) ==
         ObservationStatus::kAccepted;
}

ObservationStatus Se2Ekf::FuseObservation3d(const SE2d& moved, double x_std_m,
                                            double y_std_m, double yaw_std_rad,
                                            bool gate_outlier) noexcept {
  const SE2d::Vector3 innovation = moved.boxminus(estimate_);
  if (!innovation.allFinite()) return ObservationStatus::kRejectedInvalid;

  Eigen::Matrix3d r_mat = Eigen::Matrix3d::Zero();
  r_mat(0, 0) = yaw_std_rad * yaw_std_rad;
  r_mat.block<2, 2>(1, 1) =
      RotateFieldDiagCovToBody(estimate_, x_std_m, y_std_m);

  Eigen::Matrix3d s_mat = Symmetrize3(covariance_ + r_mat);
  Eigen::LDLT<Eigen::Matrix3d> s_ldlt;
  s_ldlt.compute(s_mat);
  const auto s_diag = s_ldlt.vectorD();
  if (s_ldlt.info() != Eigen::Success || !s_diag.allFinite() ||
      s_diag.minCoeff() <= kMinCovariancePivot) {
    return ObservationStatus::kRejectedInvalid;
  }

  const double d2 = innovation.dot(s_ldlt.solve(innovation));
  if (!std::isfinite(d2) || d2 < 0.0) {
    return ObservationStatus::kRejectedInvalid;
  }
  if (gate_outlier && config_.vision.max_mahalanobis_sq > 0.0 &&
      d2 > config_.vision.max_mahalanobis_sq) {
    return ObservationStatus::kRejectedOutlier;
  }

  // Innovation-normalized Huber IRLS weight: full Gaussian gain inside huber_k
  // sigma and smooth linear attenuation for moderately noisy measurements.
  if (config_.vision.use_robust_vision && config_.vision.huber_k > 0.0 &&
      d2 > config_.vision.huber_k * config_.vision.huber_k) {
    const double scale = std::sqrt(d2) / config_.vision.huber_k;
    r_mat *= scale;
    s_mat = Symmetrize3(covariance_ + r_mat);
    s_ldlt.compute(s_mat);
    const auto s_diag_huber = s_ldlt.vectorD();
    if (s_ldlt.info() != Eigen::Success || !s_diag_huber.allFinite() ||
        s_diag_huber.minCoeff() <= kMinCovariancePivot) {
      return ObservationStatus::kRejectedInvalid;
    }
  }

  // K = P * S^{-1}; since P and S are symmetric, K = (S^{-1} * P)^T.
  const Eigen::Matrix3d gain = s_ldlt.solve(covariance_).transpose();
  if (!gain.allFinite()) return ObservationStatus::kRejectedInvalid;

  const SE2d::Vector3 delta = gain * innovation;
  if (!delta.allFinite()) return ObservationStatus::kRejectedInvalid;

  const SE2d next_estimate = estimate_.boxplus(delta);
  if (!IsFinitePose(next_estimate)) return ObservationStatus::kRejectedInvalid;

  // Joseph form preserves symmetry and positive-definiteness numerically.
  const Eigen::Matrix3d eye_minus_k = Eigen::Matrix3d::Identity() - gain;
  const Eigen::Matrix3d next_cov =
      Symmetrize3(eye_minus_k * covariance_ * eye_minus_k.transpose() +
                  gain * r_mat * gain.transpose());
  if (!next_cov.allFinite()) return ObservationStatus::kRejectedInvalid;

  estimate_ =
      SE2d(WrapAngleRad(next_estimate.angle()), next_estimate.translation());
  covariance_ = next_cov;
  return ObservationStatus::kAccepted;
}

ObservationStatus Se2Ekf::FuseObservation2d(const SE2d& moved, double x_std_m,
                                            double y_std_m,
                                            bool gate_outlier) noexcept {
  // Body-tangent 2D translation innovation with H = [0_{2x1}, I_2].
  const Eigen::Vector2d innovation = estimate_.rotation().inverse().act(
      moved.translation() - estimate_.translation());
  if (!innovation.allFinite()) return ObservationStatus::kRejectedInvalid;

  Eigen::Matrix2d r_mat = RotateFieldDiagCovToBody(estimate_, x_std_m, y_std_m);
  const Eigen::Matrix2d p_xy = covariance_.block<2, 2>(1, 1);
  Eigen::Matrix2d s_mat = Symmetrize2(p_xy + r_mat);
  Eigen::LDLT<Eigen::Matrix2d> s_ldlt;
  s_ldlt.compute(s_mat);
  const auto s_diag = s_ldlt.vectorD();
  if (s_ldlt.info() != Eigen::Success || !s_diag.allFinite() ||
      s_diag.minCoeff() <= kMinCovariancePivot) {
    return ObservationStatus::kRejectedInvalid;
  }

  const double d2 = innovation.dot(s_ldlt.solve(innovation));
  if (!std::isfinite(d2) || d2 < 0.0) {
    return ObservationStatus::kRejectedInvalid;
  }
  if (gate_outlier && config_.vision.max_mahalanobis_sq > 0.0 &&
      d2 > config_.vision.max_mahalanobis_sq) {
    return ObservationStatus::kRejectedOutlier;
  }

  if (config_.vision.use_robust_vision && config_.vision.huber_k > 0.0 &&
      d2 > config_.vision.huber_k * config_.vision.huber_k) {
    const double scale = std::sqrt(d2) / config_.vision.huber_k;
    r_mat *= scale;
    s_mat = Symmetrize2(p_xy + r_mat);
    s_ldlt.compute(s_mat);
    const auto s_diag_huber = s_ldlt.vectorD();
    if (s_ldlt.info() != Eigen::Success || !s_diag_huber.allFinite() ||
        s_diag_huber.minCoeff() <= kMinCovariancePivot) {
      return ObservationStatus::kRejectedInvalid;
    }
  }

  // K = P * H^T * S^{-1} = P_{:, 1:2} * S^{-1} = (S^{-1} * P_{1:2, :})^T.
  const Eigen::Matrix<double, 2, 3> p_rows_xy = covariance_.block<2, 3>(1, 0);
  const Eigen::Matrix<double, 3, 2> gain = s_ldlt.solve(p_rows_xy).transpose();
  if (!gain.allFinite()) return ObservationStatus::kRejectedInvalid;

  const SE2d::Vector3 delta = gain * innovation;
  if (!delta.allFinite()) return ObservationStatus::kRejectedInvalid;

  const SE2d next_estimate = estimate_.boxplus(delta);
  if (!IsFinitePose(next_estimate)) return ObservationStatus::kRejectedInvalid;

  Eigen::Matrix3d eye_minus_kh = Eigen::Matrix3d::Identity();
  eye_minus_kh.block<3, 2>(0, 1).noalias() -= gain;
  const Eigen::Matrix3d next_cov =
      Symmetrize3(eye_minus_kh * covariance_ * eye_minus_kh.transpose() +
                  gain * r_mat * gain.transpose());
  if (!next_cov.allFinite()) return ObservationStatus::kRejectedInvalid;

  estimate_ =
      SE2d(WrapAngleRad(next_estimate.angle()), next_estimate.translation());
  covariance_ = next_cov;
  return ObservationStatus::kAccepted;
}

void Se2Ekf::Reset(double yaw_rad, const ModulePositions& positions,
                   std::optional<SE2d> pose) noexcept {
  if (pose.has_value() && IsFinitePose(*pose)) {
    estimate_ = SE2d(WrapAngleRad(pose->angle()), pose->translation());
    covariance_ = PriorCovariance();
  }
  noise_model_.Reset();
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
}

const Se2Ekf::OdometrySample& Se2Ekf::SampleAt(
    std::size_t logical_index) const noexcept {
  return history_[(head_ + logical_index) % kMaxOdometryHistory];
}

void Se2Ekf::AppendSample(double time_s, const SE2d& odometry) noexcept {
  if (count_ == kMaxOdometryHistory) {
    head_ = (head_ + 1) % kMaxOdometryHistory;
    --count_;
  }
  history_[(head_ + count_) % kMaxOdometryHistory] = {time_s, odometry};
  ++count_;

  const double cutoff_s = time_s - config_.max_lag_s;
  while (count_ > 1 && SampleAt(1).time_s < cutoff_s) {
    head_ = (head_ + 1) % kMaxOdometryHistory;
    --count_;
  }
}

SE2d Se2Ekf::OdometryAt(double time_s) const noexcept {
  if (count_ == 0) return SE2d::Identity();
  if (count_ == 1 || time_s <= SampleAt(0).time_s) {
    return SampleAt(0).odometry;
  }
  if (time_s >= SampleAt(count_ - 1).time_s) {
    return SampleAt(count_ - 1).odometry;
  }

  std::size_t lo = 0;
  std::size_t hi = count_ - 1;
  while (lo < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (SampleAt(mid).time_s < time_s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  const OdometrySample& after = SampleAt(lo);
  const OdometrySample& before = SampleAt(lo > 0 ? lo - 1 : 0);
  const double span_s = after.time_s - before.time_s;
  if (span_s <= 0.0) return after.odometry;
  const double fraction =
      std::clamp((time_s - before.time_s) / span_s, 0.0, 1.0);
  const SE2d::Vector3 twist = after.odometry.boxminus(before.odometry);
  return before.odometry.boxplus(twist * fraction);
}

SE2d Se2Ekf::LatestOdometry() const noexcept {
  if (count_ == 0) return SE2d::Identity();
  return SampleAt(count_ - 1).odometry;
}

SE2d Se2Ekf::PoseAt(double time_s) const noexcept {
  if (count_ == 0) return estimate_;
  return estimate_ * LatestOdometry().inverse() * OdometryAt(time_s);
}

}  // namespace frc::pose_estimator
