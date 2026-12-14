#include "frc/pose_estimator/se2_ekf.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include "talOS/geometry/so2.h"

namespace frc::pose_estimator {
namespace {

constexpr double kMinPivotRatio = 1e-9;
constexpr double kMinCovariancePivot = 1e-18;
constexpr double kSymmetryHalf = 0.5;

bool IsPositiveFinite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

Eigen::Matrix3d Symmetrize(const Eigen::Matrix3d& m) noexcept {
  return kSymmetryHalf * (m + m.transpose());
}

}  // namespace

bool IsFinitePose(const SE2d& pose) noexcept {
  return std::isfinite(pose.angle()) && std::isfinite(pose.translation().x()) &&
         std::isfinite(pose.translation().y());
}

double WrapAngleRad(double angle_rad) noexcept {
  if (!std::isfinite(angle_rad)) return angle_rad;
  return talos::geometry::SO2<double>(angle_rad).angle();
}

Se2Ekf::Se2Ekf(const Se2EkfConfig& config) : config_(config) {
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

  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const ModuleOffset& mod = config_.module_offsets[i];
    if (!std::isfinite(mod.x_m) || !std::isfinite(mod.y_m)) {
      throw std::invalid_argument("pose_estimator: module[" +
                                  std::to_string(i) +
                                  "] offset must be finite");
    }
    const Eigen::Vector3d row_x(1.0, 0.0, -mod.y_m);
    const Eigen::Vector3d row_y(0.0, 1.0, mod.x_m);
    normal.noalias() += row_x * row_x.transpose();
    normal.noalias() += row_y * row_y.transpose();
  }
  kinematics_ldlt_.compute(normal);
  const auto diag = kinematics_ldlt_.vectorD();
  if (kinematics_ldlt_.info() != Eigen::Success || !diag.allFinite() ||
      diag.maxCoeff() <= 0.0 ||
      diag.minCoeff() <= kMinPivotRatio * diag.maxCoeff()) {
    throw std::invalid_argument(
        "pose_estimator: module offsets are geometrically degenerate");
  }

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
  SE2d::Vector3 twist = WheelsTwist(last_positions_, positions);
  if (!twist.allFinite()) return false;
  // Use gyro heading change in place of the wheel-derived angular delta,
  // matching SwerveDriveOdometry / SwerveDrive4PoseEstimator.
  twist(0) = WrapAngleRad(yaw_rad - last_yaw_rad_);

  const SE2d next_odom = previous.odometry.boxplus(twist);
  const SE2d next_estimate = estimate_.boxplus(twist);
  if (!IsFinitePose(next_odom) || !IsFinitePose(next_estimate)) {
    return false;
  }

  // Exact SE(2) right-invariant prediction Jacobian:
  // (X * Exp(e)) * Exp(twist) = (X * Exp(twist)) * Exp(Ad_{Exp(-twist)} * e).
  const Eigen::Matrix3d f = SE2d::Exp(-twist).adjoint();
  const double dt_s = std::max(time_s - previous.time_s, config_.min_step_s);
  const double scale = dt_s / config_.update_period_s;
  Eigen::Matrix3d q = Eigen::Matrix3d::Zero();
  q(0, 0) = config_.odometry_std_yaw_rad * config_.odometry_std_yaw_rad * scale;
  q(1, 1) = config_.odometry_std_x_m * config_.odometry_std_x_m * scale;
  q(2, 2) = config_.odometry_std_y_m * config_.odometry_std_y_m * scale;

  const Eigen::Matrix3d next_cov =
      Symmetrize(f * covariance_ * f.transpose() + q);
  if (!next_cov.allFinite()) return false;

  AppendSample(time_s, next_odom);
  estimate_ =
      SE2d(WrapAngleRad(next_estimate.angle()), next_estimate.translation());
  covariance_ = next_cov;
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
  return true;
}

bool Se2Ekf::AddObservation(double time_s, const SE2d& obs_pose, double x_std_m,
                            double y_std_m, double yaw_std_rad) noexcept {
  if (count_ == 0 || !std::isfinite(time_s) || !IsFinitePose(obs_pose) ||
      !IsPositiveFinite(x_std_m) || !IsPositiveFinite(y_std_m) ||
      !IsPositiveFinite(yaw_std_rad)) {
    return false;
  }

  // Latency compensation: move the observation forward along the constant-twist
  // odometry arc from capture time `time_s` to the newest integrated sample.
  const SE2d moved = obs_pose * OdometryAt(time_s).inverse() * LatestOdometry();
  if (!IsFinitePose(moved)) return false;

  // Right-invariant innovation r in body-tangent coordinates (yaw, x, y) such
  // that estimate_.boxplus(r) == moved.
  const SE2d::Vector3 innovation = moved.boxminus(estimate_);
  if (!innovation.allFinite()) return false;

  // Rotate field-frame diagonal measurement covariance into body-tangent frame.
  const Eigen::Matrix2d r_field_to_body =
      estimate_.rotation().inverse().rotationMatrix();
  Eigen::Matrix2d r_xy_field = Eigen::Matrix2d::Zero();
  r_xy_field(0, 0) = x_std_m * x_std_m;
  r_xy_field(1, 1) = y_std_m * y_std_m;
  Eigen::Matrix3d r_mat = Eigen::Matrix3d::Zero();
  r_mat(0, 0) = yaw_std_rad * yaw_std_rad;
  r_mat.block<2, 2>(1, 1) =
      r_field_to_body * r_xy_field * r_field_to_body.transpose();

  const Eigen::Matrix3d s_mat = Symmetrize(covariance_ + r_mat);
  Eigen::LDLT<Eigen::Matrix3d> s_ldlt;
  s_ldlt.compute(s_mat);
  const auto s_diag = s_ldlt.vectorD();
  if (s_ldlt.info() != Eigen::Success || !s_diag.allFinite() ||
      s_diag.minCoeff() <= kMinCovariancePivot) {
    return false;
  }

  // K = P * S^{-1}; since P and S are symmetric, K = (S^{-1} * P)^T.
  const Eigen::Matrix3d gain = s_ldlt.solve(covariance_).transpose();
  if (!gain.allFinite()) return false;

  const SE2d::Vector3 delta = gain * innovation;
  if (!delta.allFinite()) return false;

  const SE2d next_estimate = estimate_.boxplus(delta);
  if (!IsFinitePose(next_estimate)) return false;

  // Joseph form preserves symmetry and positive-definiteness numerically.
  const Eigen::Matrix3d eye_minus_k = Eigen::Matrix3d::Identity() - gain;
  const Eigen::Matrix3d next_cov =
      Symmetrize(eye_minus_k * covariance_ * eye_minus_k.transpose() +
                 gain * r_mat * gain.transpose());
  if (!next_cov.allFinite()) return false;

  estimate_ =
      SE2d(WrapAngleRad(next_estimate.angle()), next_estimate.translation());
  covariance_ = next_cov;
  return true;
}

void Se2Ekf::Reset(double yaw_rad, const ModulePositions& positions,
                   std::optional<SE2d> pose) noexcept {
  if (pose.has_value() && IsFinitePose(*pose)) {
    estimate_ = SE2d(WrapAngleRad(pose->angle()), pose->translation());
    covariance_ = PriorCovariance();
  }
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

SE2d::Vector3 Se2Ekf::WheelsTwist(const ModulePositions& prev,
                                  const ModulePositions& curr) const noexcept {
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double delta_m = curr[i].distance_m - prev[i].distance_m;
    const double angle_rad = curr[i].angle_rad;
    const double dx_m = delta_m * std::cos(angle_rad);
    const double dy_m = delta_m * std::sin(angle_rad);
    const ModuleOffset& mod = config_.module_offsets[i];
    const Eigen::Vector3d row_x(1.0, 0.0, -mod.y_m);
    const Eigen::Vector3d row_y(0.0, 1.0, mod.x_m);
    rhs.noalias() += row_x * dx_m + row_y * dy_m;
  }
  const Eigen::Vector3d solved = kinematics_ldlt_.solve(rhs);
  // SE2<double>::Vector3 orders tangent coordinates as (omega, dx, dy).
  return SE2d::Vector3(solved.z(), solved.x(), solved.y());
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
