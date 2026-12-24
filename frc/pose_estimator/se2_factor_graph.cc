#include "frc/pose_estimator/se2_factor_graph.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace frc::pose_estimator {
namespace {

constexpr double kMinCovariancePivot = 1e-12;
constexpr double kMaxCovarianceVariance = 100.0;
constexpr double kSymmetryHalf = 0.5;
constexpr double kMinInverseSigmaFloor = 1e-4;
constexpr double kStepConvergenceTol = 1e-6;
constexpr double kMaxStepNorm = 2.0;
constexpr double kInitialLmDamping = 1e-9;
constexpr double kFallbackLmDamping = 1e-4;
constexpr double kLmDampingMultiplier = 10.0;
constexpr int kMaxGaussNewtonIters = 5;
constexpr int kMaxDampingRetries = 4;

bool IsPositiveFinite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

Eigen::Matrix3d Symmetrize3(const Eigen::Matrix3d& m) noexcept {
  return kSymmetryHalf * (m + m.transpose());
}

Eigen::Matrix2d Symmetrize2(const Eigen::Matrix2d& m) noexcept {
  return kSymmetryHalf * (m + m.transpose());
}

// Exact inverse of SE2<double>::RightJacobianOfExp(tau) in (omega, vx, vy)
// ordering. Because SE2::Log wraps |omega| <= pi, det(Jr) >= 4 / pi^2 > 0.405,
// so the 2x2 lower-right rotation-like block M is unconditionally invertible.
Eigen::Matrix3d InverseRightJacobian(const SE2d::Vector3& tau) noexcept {
  const Eigen::Matrix3d jr = SE2d::RightJacobianOfExp(tau);
  const double s = jr(1, 1);
  const double a = jr(1, 2);
  const double denom = s * s + a * a;
  if (!std::isfinite(denom) || denom <= kMinCovariancePivot) {
    return Eigen::Matrix3d::Identity();
  }
  const double inv_d = 1.0 / denom;
  Eigen::Matrix2d m_inv;
  m_inv << s * inv_d, -a * inv_d, a * inv_d, s * inv_d;

  const Eigen::Vector2d u(jr(1, 0), jr(2, 0));
  Eigen::Matrix3d jr_inv = Eigen::Matrix3d::Identity();
  jr_inv.block<2, 1>(1, 0) = -(m_inv * u);
  jr_inv.block<2, 2>(1, 1) = m_inv;
  return jr_inv;
}

Eigen::Matrix2d RotateFieldDiagCovToBody(double theta_rad, double x_std_m,
                                         double y_std_m) noexcept {
  const double c = std::cos(theta_rad);
  const double s = std::sin(theta_rad);
  Eigen::Matrix2d rt;
  rt << c, s, -s, c;
  Eigen::Matrix2d r_world = Eigen::Matrix2d::Zero();
  r_world(0, 0) = x_std_m * x_std_m;
  r_world(1, 1) = y_std_m * y_std_m;
  return Symmetrize2(rt * r_world * rt.transpose());
}

Eigen::Matrix2d RotateFieldDiagInfoToBody(double theta_rad, double x_std_m,
                                          double y_std_m) noexcept {
  const double c = std::cos(theta_rad);
  const double s = std::sin(theta_rad);
  Eigen::Matrix2d rt;
  rt << c, s, -s, c;
  Eigen::Matrix2d info_world = Eigen::Matrix2d::Zero();
  info_world(0, 0) = 1.0 / (x_std_m * x_std_m);
  info_world(1, 1) = 1.0 / (y_std_m * y_std_m);
  return Symmetrize2(rt * info_world * rt.transpose());
}

Eigen::Matrix3d SanitizeCovariance3(const Eigen::Matrix3d& raw,
                                    const Eigen::Matrix3d& fallback) noexcept {
  if (!raw.allFinite()) return fallback;
  Eigen::Matrix3d cov = Symmetrize3(raw);
  for (int i = 0; i < 3; ++i) {
    if (cov(i, i) < 0.0) cov(i, i) = 0.0;
    if (cov(i, i) > kMaxCovarianceVariance) cov(i, i) = kMaxCovarianceVariance;
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = i + 1; j < 3; ++j) {
      const double max_off = std::sqrt(std::max(0.0, cov(i, i) * cov(j, j)));
      const double clamped = std::clamp(cov(i, j), -max_off, max_off);
      cov(i, j) = clamped;
      cov(j, i) = clamped;
    }
  }
  return cov;
}

Eigen::Matrix3d SafeInverseSpd3(const Eigen::Matrix3d& mat,
                                const Eigen::Matrix3d& fallback) noexcept {
  Eigen::LDLT<Eigen::Matrix3d> ldlt;
  ldlt.compute(Symmetrize3(mat));
  const auto diag = ldlt.vectorD();
  if (ldlt.info() != Eigen::Success || !diag.allFinite() ||
      diag.minCoeff() <= kMinCovariancePivot) {
    return fallback;
  }
  const Eigen::Matrix3d inv =
      Symmetrize3(ldlt.solve(Eigen::Matrix3d::Identity()));
  return inv.allFinite() ? inv : fallback;
}

}  // namespace

Se2FactorGraph::Se2FactorGraph(const Se2FactorGraphConfig& config)
    : config_(config), noise_model_(config.adaptive_odometry) {
  if (!IsPositiveFinite(config_.update_period_s) ||
      !IsPositiveFinite(config_.min_step_s) ||
      !IsPositiveFinite(config_.max_lag_s) ||
      !IsPositiveFinite(config_.keyframe_min_dt_s)) {
    throw std::invalid_argument(
        "pose_estimator: timing parameters must be positive and finite");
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
  live_pose_ = config_.initial_pose;
  live_cov_ = PriorCovariance();
}

Eigen::Matrix3d Se2FactorGraph::PriorCovariance() const noexcept {
  Eigen::Matrix3d p = Eigen::Matrix3d::Zero();
  p(0, 0) = config_.prior_std_yaw_rad * config_.prior_std_yaw_rad;
  p(1, 1) = config_.prior_std_x_m * config_.prior_std_x_m;
  p(2, 2) = config_.prior_std_y_m * config_.prior_std_y_m;
  return p;
}

Eigen::Matrix3d Se2FactorGraph::PriorInformation() const noexcept {
  Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
  info(0, 0) = 1.0 / (config_.prior_std_yaw_rad * config_.prior_std_yaw_rad);
  info(1, 1) = 1.0 / (config_.prior_std_x_m * config_.prior_std_x_m);
  info(2, 2) = 1.0 / (config_.prior_std_y_m * config_.prior_std_y_m);
  return info;
}

Se2FactorGraph::Keyframe& Se2FactorGraph::KfAt(
    std::size_t logical_idx) noexcept {
  return keyframes_[(kf_head_ + logical_idx) % kMaxFactorGraphKeyframes];
}

const Se2FactorGraph::Keyframe& Se2FactorGraph::KfAt(
    std::size_t logical_idx) const noexcept {
  return keyframes_[(kf_head_ + logical_idx) % kMaxFactorGraphKeyframes];
}

const Se2FactorGraph::OdometrySample& Se2FactorGraph::OdomAt(
    std::size_t logical_idx) const noexcept {
  return odom_history_[(odom_head_ + logical_idx) % kMaxOdometryHistory];
}

void Se2FactorGraph::AppendOdomSample(double time_s,
                                      const SE2d& odometry) noexcept {
  if (odom_count_ == kMaxOdometryHistory) {
    odom_head_ = (odom_head_ + 1) % kMaxOdometryHistory;
    --odom_count_;
  }
  odom_history_[(odom_head_ + odom_count_) % kMaxOdometryHistory] = {time_s,
                                                                     odometry};
  ++odom_count_;

  const double cutoff_s = time_s - config_.max_lag_s;
  while (odom_count_ > 1 && OdomAt(1).time_s < cutoff_s) {
    odom_head_ = (odom_head_ + 1) % kMaxOdometryHistory;
    --odom_count_;
  }
}

void Se2FactorGraph::InitSingleKeyframe(double time_s, const SE2d& pose,
                                        const SE2d& odom_pose) noexcept {
  kf_head_ = 0;
  kf_count_ = 1;
  vision_count_ = 0;
  accum_odom_delta_ = SE2d::Identity();
  noise_model_.Reset();
  last_odometry_sigma_xy_m_ = 0.0;

  const SE2d wrapped(WrapAngleRad(pose.angle()), pose.translation());
  Keyframe& kf = KfAt(0);
  kf.key_id = next_key_id_++;
  kf.time_s = time_s;
  kf.pose = wrapped;
  kf.odom_pose = odom_pose;
  kf.marginal_cov = PriorCovariance();
  kf.has_between = false;
  kf.between_delta = SE2d::Identity();
  kf.between_info_diag = Eigen::Vector3d::Ones();

  prior_anchor_ = wrapped;
  prior_info_ = PriorInformation();
  prior_b_ = Eigen::Vector3d::Zero();

  live_pose_ = wrapped;
  live_cov_ = kf.marginal_cov;
}

void Se2FactorGraph::Start(double time_s, double yaw_rad,
                           const ModulePositions& positions) noexcept {
  odom_head_ = 0;
  odom_count_ = 0;
  AppendOdomSample(time_s, config_.initial_pose);
  latest_odom_time_s_ = time_s;
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
  InitSingleKeyframe(time_s, config_.initial_pose, config_.initial_pose);
}

bool Se2FactorGraph::AddOdometry(double time_s, double yaw_rad,
                                 const ModulePositions& positions) noexcept {
  if (odom_count_ == 0 || kf_count_ == 0 || !std::isfinite(time_s) ||
      !std::isfinite(yaw_rad)) {
    return false;
  }
  const OdometrySample previous = OdomAt(odom_count_ - 1);
  const double d_yaw_gyro_rad = WrapAngleRad(yaw_rad - last_yaw_rad_);
  const SwerveStepMetrics metrics =
      ComputeSwerveStepMetrics(last_positions_, positions, d_yaw_gyro_rad,
                               config_.module_offsets, kinematics_ldlt_);
  if (!metrics.kin_twist.allFinite()) return false;

  SE2d::Vector3 twist = metrics.kin_twist;
  twist(0) = d_yaw_gyro_rad;
  const SE2d step_delta = SE2d::Exp(twist);
  const SE2d next_odom = previous.odometry * step_delta;
  const SE2d next_accum = accum_odom_delta_ * step_delta;
  const SE2d next_live = KfAt(kf_count_ - 1).pose * next_accum;
  if (!IsFinitePose(next_odom) || !IsFinitePose(next_accum) ||
      !IsFinitePose(next_live)) {
    return false;
  }

  AppendOdomSample(time_s, next_odom);
  accum_odom_delta_ =
      SE2d(WrapAngleRad(next_accum.angle()), next_accum.translation());
  noise_model_.AccumulateStep(metrics);
  latest_odom_time_s_ = time_s;
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;

  const double kf_dt_s = time_s - KfAt(kf_count_ - 1).time_s;
  const double kf_eps_s = std::min(1e-6, 0.01 * config_.keyframe_min_dt_s);
  if (kf_dt_s + kf_eps_s >= config_.keyframe_min_dt_s) {
    if (!FlushKeyframe(time_s, next_odom)) {
      return false;
    }
  }
  UpdateLiveEstimate();
  return true;
}

bool Se2FactorGraph::FlushKeyframe(double time_s,
                                   const SE2d& keyframe_odom_pose) noexcept {
  const Keyframe& prev_kf = KfAt(kf_count_ - 1);
  const double dt_s = std::max(time_s - prev_kf.time_s, config_.min_step_s);

  OdometrySigmas sigmas{};
  if (config_.adaptive_odometry.enabled) {
    sigmas = noise_model_.FlushKeyframeSigmas(
        dt_s, accum_odom_delta_.translation().x(),
        accum_odom_delta_.translation().y(), accum_odom_delta_.angle());
    last_odometry_sigma_xy_m_ = noise_model_.last_sigma_xy_m();
  } else {
    const double scale = std::sqrt(dt_s / config_.update_period_s);
    sigmas.x_m = std::max(config_.odometry_std_x_m * scale, kMinOdomSigmaM);
    sigmas.y_m = std::max(config_.odometry_std_y_m * scale, kMinOdomSigmaM);
    sigmas.yaw_rad =
        std::max(config_.odometry_std_yaw_rad * scale, kMinOdomSigmaRad);
    last_odometry_sigma_xy_m_ = std::max(sigmas.x_m, sigmas.y_m);
    noise_model_.ResetKeyframeAccumulators();
  }

  // Exact SE(2) leaf propagation: appending a new unconstrained keyframe linked
  // only by a BetweenFactor leaves the MAP estimate of older keyframes
  // unchanged and propagates marginal covariance exactly in O(1).
  const SE2d raw_next_pose = prev_kf.pose * accum_odom_delta_;
  if (!IsFinitePose(raw_next_pose)) return false;
  const SE2d next_pose(WrapAngleRad(raw_next_pose.angle()),
                       raw_next_pose.translation());

  const Eigen::Matrix3d f = accum_odom_delta_.inverse().adjoint();
  Eigen::Matrix3d q = Eigen::Matrix3d::Zero();
  q(0, 0) = sigmas.yaw_rad * sigmas.yaw_rad;
  q(1, 1) = sigmas.x_m * sigmas.x_m;
  q(2, 2) = sigmas.y_m * sigmas.y_m;
  const Eigen::Matrix3d next_cov = SanitizeCovariance3(
      f * prev_kf.marginal_cov * f.transpose() + q, PriorCovariance());

  if (kf_count_ == kMaxFactorGraphKeyframes) {
    MarginalizeOldestKeyframe();
  }

  Keyframe& next_kf = KfAt(kf_count_);
  next_kf.key_id = next_key_id_++;
  next_kf.time_s = time_s;
  next_kf.pose = next_pose;
  next_kf.odom_pose = keyframe_odom_pose;
  next_kf.marginal_cov = next_cov;
  next_kf.has_between = true;
  next_kf.between_delta = accum_odom_delta_;
  next_kf.between_info_diag = Eigen::Vector3d(
      1.0 / (sigmas.yaw_rad * sigmas.yaw_rad), 1.0 / (sigmas.x_m * sigmas.x_m),
      1.0 / (sigmas.y_m * sigmas.y_m));
  ++kf_count_;
  accum_odom_delta_ = SE2d::Identity();

  const double cutoff_s = time_s - config_.max_lag_s;
  while (kf_count_ > 2 && KfAt(0).time_s < cutoff_s) {
    MarginalizeOldestKeyframe();
  }
  return true;
}

void Se2FactorGraph::MarginalizeOldestKeyframe() noexcept {
  if (kf_count_ < 2) return;

  const Keyframe& kf0 = KfAt(0);
  const Keyframe& kf1 = KfAt(1);

  Eigen::Matrix3d a00 = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d a01 = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d a11 = Eigen::Matrix3d::Zero();
  Eigen::Vector3d b0 = Eigen::Vector3d::Zero();
  Eigen::Vector3d b1 = Eigen::Vector3d::Zero();

  AccumulatePriorFactor(kf0.pose, a00, b0);
  for (std::size_t i = 0; i < vision_count_; ++i) {
    if (vision_factors_[i].key_id == kf0.key_id) {
      AccumulateVisionFactor(vision_factors_[i], kf0.pose, a00, b0);
    }
  }
  if (kf1.has_between) {
    AccumulateBetweenFactor(kf0.pose, kf1.pose, kf1.between_delta,
                            kf1.between_info_diag, a00, a11, a01, b0, b1);
  }

  Eigen::LDLT<Eigen::Matrix3d> ldlt;
  ldlt.compute(Symmetrize3(a00));
  const auto diag0 = ldlt.vectorD();
  bool schur_ok = (ldlt.info() == Eigen::Success && diag0.allFinite() &&
                   diag0.minCoeff() > kMinCovariancePivot);

  Eigen::Matrix3d new_info = Eigen::Matrix3d::Zero();
  Eigen::Vector3d new_b = Eigen::Vector3d::Zero();
  if (schur_ok) {
    const Eigen::Matrix3d a00_inv_a01 = ldlt.solve(a01);
    const Eigen::Vector3d a00_inv_b0 = ldlt.solve(b0);
    new_info = Symmetrize3(a11 - a01.transpose() * a00_inv_a01);
    new_b = b1 - a01.transpose() * a00_inv_b0;
    Eigen::LDLT<Eigen::Matrix3d> info_check;
    info_check.compute(new_info);
    const auto d_new = info_check.vectorD();
    schur_ok = (info_check.info() == Eigen::Success && d_new.allFinite() &&
                d_new.minCoeff() > kMinCovariancePivot &&
                new_info.allFinite() && new_b.allFinite());
  }

  prior_anchor_ = kf1.pose;
  if (schur_ok) {
    prior_info_ = new_info;
    prior_b_ = new_b;
  } else {
    // Failsafe: fall back cleanly to the converged marginal covariance at X_1.
    prior_info_ = SafeInverseSpd3(kf1.marginal_cov, PriorInformation());
    prior_b_ = Eigen::Vector3d::Zero();
  }

  // Drop vision factors attached to the retiring keyframe in-place.
  const std::uint64_t retired_id = kf0.key_id;
  std::size_t write_idx = 0;
  for (std::size_t i = 0; i < vision_count_; ++i) {
    if (vision_factors_[i].key_id != retired_id) {
      if (write_idx != i) vision_factors_[write_idx] = vision_factors_[i];
      ++write_idx;
    }
  }
  vision_count_ = write_idx;

  kf_head_ = (kf_head_ + 1) % kMaxFactorGraphKeyframes;
  --kf_count_;
  KfAt(0).has_between = false;
}

std::size_t Se2FactorGraph::FindNearestKeyframeIndex(
    double time_s) const noexcept {
  if (kf_count_ <= 1 || time_s <= KfAt(0).time_s) return 0;
  if (time_s >= KfAt(kf_count_ - 1).time_s) return kf_count_ - 1;

  std::size_t lo = 0;
  std::size_t hi = kf_count_ - 1;
  while (lo < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (KfAt(mid).time_s < time_s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  if (lo == 0) return 0;
  const double dist_prev = std::abs(time_s - KfAt(lo - 1).time_s);
  const double dist_curr = std::abs(KfAt(lo).time_s - time_s);
  return (dist_prev <= dist_curr) ? (lo - 1) : lo;
}

void Se2FactorGraph::PushVisionFactor(const VisionFactor& factor) noexcept {
  if (vision_count_ == kMaxFactorGraphVisionFactors) {
    for (std::size_t i = 1; i < kMaxFactorGraphVisionFactors; ++i) {
      vision_factors_[i - 1] = vision_factors_[i];
    }
    --vision_count_;
  }
  vision_factors_[vision_count_++] = factor;
}

ObservationStatus Se2FactorGraph::AddObservationChecked(
    double time_s, const SE2d& obs_pose, double x_std_m, double y_std_m,
    double yaw_std_rad, bool gate_outlier) noexcept {
  if (odom_count_ == 0 || kf_count_ == 0 || !std::isfinite(time_s) ||
      !IsPositiveFinite(x_std_m) || !IsPositiveFinite(y_std_m) ||
      std::isnan(yaw_std_rad) || yaw_std_rad <= 0.0 ||
      !std::isfinite(obs_pose.translation().x()) ||
      !std::isfinite(obs_pose.translation().y())) {
    return ObservationStatus::kRejectedInvalid;
  }

  const bool include_yaw = std::isfinite(yaw_std_rad) &&
                           yaw_std_rad < config_.vision.untrusted_yaw_std_rad;
  if (include_yaw && !std::isfinite(obs_pose.angle())) {
    return ObservationStatus::kRejectedInvalid;
  }

  const std::size_t target_idx = FindNearestKeyframeIndex(time_s);
  const Keyframe& target_kf = KfAt(target_idx);

  // Latency transport from capture time `time_s` to nearest active keyframe.
  // When vision yaw is untrusted, use gyro-tracked heading at `time_s` so the
  // odometry lever arm is never rotated by noisy vision yaw.
  const SE2d delta_odom = OdometryAt(time_s).inverse() * target_kf.odom_pose;
  const SE2d base_obs =
      include_yaw
          ? obs_pose
          : SE2d(WrapAngleRad(target_kf.pose.angle() - delta_odom.angle()),
                 obs_pose.translation());
  const SE2d meas_at_kf = base_obs * delta_odom;
  if (!IsFinitePose(meas_at_kf)) {
    return ObservationStatus::kRejectedInvalid;
  }

  const double sx = std::max(x_std_m, kMinInverseSigmaFloor);
  const double sy = std::max(y_std_m, kMinInverseSigmaFloor);
  const double sth =
      include_yaw ? std::max(yaw_std_rad, kMinInverseSigmaFloor) : 1.0;

  // Mahalanobis chi-squared gating against the target keyframe's exact
  // Takahashi marginal covariance before modifying the factor graph.
  if (gate_outlier && config_.vision.max_mahalanobis_sq > 0.0) {
    double d2 = 0.0;
    if (include_yaw) {
      const SE2d::Vector3 r = meas_at_kf.boxminus(target_kf.pose);
      Eigen::Matrix3d r_meas = Eigen::Matrix3d::Zero();
      r_meas(0, 0) = sth * sth;
      r_meas.block<2, 2>(1, 1) =
          RotateFieldDiagCovToBody(target_kf.pose.angle(), sx, sy);
      const Eigen::Matrix3d s_mat =
          Symmetrize3(target_kf.marginal_cov + r_meas);
      Eigen::LDLT<Eigen::Matrix3d> ldlt;
      ldlt.compute(s_mat);
      const auto diag = ldlt.vectorD();
      if (ldlt.info() != Eigen::Success || !diag.allFinite() ||
          diag.minCoeff() <= kMinCovariancePivot) {
        return ObservationStatus::kRejectedInvalid;
      }
      d2 = r.dot(ldlt.solve(r));
    } else {
      const Eigen::Matrix2d r_body_to_world =
          target_kf.pose.rotation().rotationMatrix();
      const Eigen::Matrix2d cov_xy_world = Symmetrize2(
          r_body_to_world * target_kf.marginal_cov.block<2, 2>(1, 1) *
          r_body_to_world.transpose());
      Eigen::Matrix2d s2 = cov_xy_world;
      s2(0, 0) += sx * sx;
      s2(1, 1) += sy * sy;
      s2 = Symmetrize2(s2);
      Eigen::LDLT<Eigen::Matrix2d> ldlt;
      ldlt.compute(s2);
      const auto diag = ldlt.vectorD();
      if (ldlt.info() != Eigen::Success || !diag.allFinite() ||
          diag.minCoeff() <= kMinCovariancePivot) {
        return ObservationStatus::kRejectedInvalid;
      }
      const Eigen::Vector2d r =
          meas_at_kf.translation() - target_kf.pose.translation();
      d2 = r.dot(ldlt.solve(r));
    }
    if (!std::isfinite(d2) || d2 < 0.0) {
      return ObservationStatus::kRejectedInvalid;
    }
    if (d2 > config_.vision.max_mahalanobis_sq) {
      return ObservationStatus::kRejectedOutlier;
    }
  }

  VisionFactor vf{};
  vf.key_id = target_kf.key_id;
  vf.include_yaw = include_yaw;
  vf.meas_pose =
      SE2d(WrapAngleRad(meas_at_kf.angle()), meas_at_kf.translation());
  if (include_yaw) {
    vf.info_3d = Eigen::Matrix3d::Zero();
    vf.info_3d(0, 0) = 1.0 / (sth * sth);
    vf.info_3d.block<2, 2>(1, 1) =
        RotateFieldDiagInfoToBody(meas_at_kf.angle(), sx, sy);
  } else {
    vf.info_2d_diag = Eigen::Vector2d(1.0 / (sx * sx), 1.0 / (sy * sy));
  }

  PushVisionFactor(vf);
  if (!Solve()) {
    // Roll back the failed observation factor so the smoother stays healthy.
    if (vision_count_ > 0) --vision_count_;
    ++solver_failure_count_;
    return ObservationStatus::kRejectedInvalid;
  }

  UpdateLiveEstimate();
  return ObservationStatus::kAccepted;
}

bool Se2FactorGraph::AddObservation(double time_s, const SE2d& obs_pose,
                                    double x_std_m, double y_std_m,
                                    double yaw_std_rad) noexcept {
  return AddObservationChecked(time_s, obs_pose, x_std_m, y_std_m, yaw_std_rad,
                               /*gate_outlier=*/true) ==
         ObservationStatus::kAccepted;
}

void Se2FactorGraph::AccumulatePriorFactor(const SE2d& x0, Eigen::Matrix3d& h00,
                                           Eigen::Vector3d& g0) const noexcept {
  const SE2d::Vector3 xi = x0.boxminus(prior_anchor_);
  const Eigen::Matrix3d jr_inv = InverseRightJacobian(xi);
  h00.noalias() += jr_inv.transpose() * prior_info_ * jr_inv;
  g0.noalias() += jr_inv.transpose() * (prior_info_ * xi + prior_b_);
}

void Se2FactorGraph::AccumulateBetweenFactor(
    const SE2d& x_prev, const SE2d& x_curr, const SE2d& z_delta,
    const Eigen::Vector3d& info_diag, Eigen::Matrix3d& h_prev,
    Eigen::Matrix3d& h_curr, Eigen::Matrix3d& h_off, Eigen::Vector3d& g_prev,
    Eigen::Vector3d& g_curr) const noexcept {
  const SE2d predicted = x_prev.inverse() * x_curr;
  const SE2d::Vector3 r = predicted.boxminus(z_delta);
  const Eigen::Matrix3d jr_inv = InverseRightJacobian(r);
  const Eigen::Matrix3d j_curr = jr_inv;
  const Eigen::Matrix3d j_prev = -jr_inv * predicted.inverse().adjoint();

  const Eigen::Matrix3d w_j_prev = info_diag.asDiagonal() * j_prev;
  const Eigen::Matrix3d w_j_curr = info_diag.asDiagonal() * j_curr;
  const Eigen::Vector3d w_r = info_diag.asDiagonal() * r;

  h_prev.noalias() += j_prev.transpose() * w_j_prev;
  h_curr.noalias() += j_curr.transpose() * w_j_curr;
  h_off.noalias() += j_prev.transpose() * w_j_curr;
  g_prev.noalias() += j_prev.transpose() * w_r;
  g_curr.noalias() += j_curr.transpose() * w_r;
}

void Se2FactorGraph::AccumulateVisionFactor(
    const VisionFactor& vf, const SE2d& x_k, Eigen::Matrix3d& h_kk,
    Eigen::Vector3d& g_k) const noexcept {
  if (vf.include_yaw) {
    const SE2d::Vector3 r = x_k.boxminus(vf.meas_pose);
    const Eigen::Matrix3d jr_inv = InverseRightJacobian(r);
    double weight = 1.0;
    if (config_.vision.use_robust_vision && config_.vision.huber_k > 0.0) {
      const double norm_sq = r.dot(vf.info_3d * r);
      const double k_sq = config_.vision.huber_k * config_.vision.huber_k;
      if (std::isfinite(norm_sq) && norm_sq > k_sq) {
        weight = config_.vision.huber_k / std::sqrt(norm_sq);
      }
    }
    const Eigen::Matrix3d w_info = weight * vf.info_3d;
    h_kk.noalias() += jr_inv.transpose() * w_info * jr_inv;
    g_k.noalias() += jr_inv.transpose() * (w_info * r);
    return;
  }

  // Exact 2-DOF world-frame XY factor: r = t(x_k) - t_meas,
  // J = [0_{2x1}, R(theta_k)] in body-tangent (omega, dx, dy) coordinates.
  const Eigen::Vector2d r = x_k.translation() - vf.meas_pose.translation();
  double weight = 1.0;
  if (config_.vision.use_robust_vision && config_.vision.huber_k > 0.0) {
    const double norm_sq = r.x() * r.x() * vf.info_2d_diag.x() +
                           r.y() * r.y() * vf.info_2d_diag.y();
    const double k_sq = config_.vision.huber_k * config_.vision.huber_k;
    if (std::isfinite(norm_sq) && norm_sq > k_sq) {
      weight = config_.vision.huber_k / std::sqrt(norm_sq);
    }
  }
  const Eigen::Vector2d w_diag = weight * vf.info_2d_diag;
  const Eigen::Matrix2d rot = x_k.rotation().rotationMatrix();
  const Eigen::Matrix2d w_rot = w_diag.asDiagonal() * rot;
  h_kk.block<2, 2>(1, 1).noalias() += rot.transpose() * w_rot;
  g_k.tail<2>().noalias() += rot.transpose() * (w_diag.asDiagonal() * r);
}

bool Se2FactorGraph::FactorizeAndUpdateMarginals(double damping) noexcept {
  const std::size_t n = kf_count_;
  if (n == 0) return false;

  // Forward block-tridiagonal elimination: H = L D L^T.
  for (std::size_t k = 0; k < n; ++k) {
    Eigen::Matrix3d d_k = Symmetrize3(h_diag_[k]);
    if (k > 0) {
      d_k = Symmetrize3(d_k - h_off_[k - 1].transpose() * m_mat_[k - 1]);
    }
    if (damping > 0.0) {
      d_k.diagonal().array() += damping;
    }

    Eigen::LDLT<Eigen::Matrix3d> ldlt;
    ldlt.compute(d_k);
    const auto diag = ldlt.vectorD();
    if (ldlt.info() != Eigen::Success || !diag.allFinite() ||
        diag.minCoeff() <= kMinCovariancePivot) {
      return false;
    }

    d_inv_[k] = Symmetrize3(ldlt.solve(Eigen::Matrix3d::Identity()));
    if (!d_inv_[k].allFinite()) return false;

    Eigen::Vector3d y_k = -grad_[k];
    if (k > 0) {
      y_k.noalias() -= m_mat_[k - 1].transpose() * rhs_[k - 1];
    }
    rhs_[k] = y_k;

    if (k + 1 < n) {
      m_mat_[k] = ldlt.solve(h_off_[k]);
      if (!m_mat_[k].allFinite()) return false;
    }
  }

  // Backward substitution for Gauss-Newton step: L^T * step = D^{-1} * rhs.
  for (std::size_t k = n; k-- > 0;) {
    Eigen::Vector3d s_k = d_inv_[k] * rhs_[k];
    if (k + 1 < n) {
      s_k.noalias() -= m_mat_[k] * step_[k + 1];
    }
    if (!s_k.allFinite()) return false;
    step_[k] = s_k;
  }
  return true;
}

bool Se2FactorGraph::Solve() noexcept {
  const std::size_t n = kf_count_;
  if (n == 0) return false;

  for (std::size_t k = 0; k < n; ++k) {
    saved_poses_[k] = KfAt(k).pose;
  }

  const std::uint64_t base_key_id = KfAt(0).key_id;
  bool converged_once = false;

  for (int iter = 0; iter < kMaxGaussNewtonIters; ++iter) {
    for (std::size_t k = 0; k < n; ++k) {
      h_diag_[k].setZero();
      h_off_[k].setZero();
      grad_[k].setZero();
    }

    AccumulatePriorFactor(KfAt(0).pose, h_diag_[0], grad_[0]);

    for (std::size_t k = 1; k < n; ++k) {
      const Keyframe& curr = KfAt(k);
      if (curr.has_between) {
        AccumulateBetweenFactor(KfAt(k - 1).pose, curr.pose, curr.between_delta,
                                curr.between_info_diag, h_diag_[k - 1],
                                h_diag_[k], h_off_[k - 1], grad_[k - 1],
                                grad_[k]);
      }
    }

    // Key IDs are strictly consecutive within the active window, giving O(1)
    // lookup without hash tables or heap allocation.
    for (std::size_t i = 0; i < vision_count_; ++i) {
      const VisionFactor& vf = vision_factors_[i];
      if (vf.key_id < base_key_id) continue;
      const std::size_t idx = static_cast<std::size_t>(vf.key_id - base_key_id);
      if (idx < n && KfAt(idx).key_id == vf.key_id) {
        AccumulateVisionFactor(vf, KfAt(idx).pose, h_diag_[idx], grad_[idx]);
      }
    }

    bool factorized = FactorizeAndUpdateMarginals(kInitialLmDamping);
    double damping = kFallbackLmDamping;
    for (int retry = 0; !factorized && retry < kMaxDampingRetries; ++retry) {
      factorized = FactorizeAndUpdateMarginals(damping);
      damping *= kLmDampingMultiplier;
    }
    if (!factorized) {
      for (std::size_t k = 0; k < n; ++k) {
        KfAt(k).pose = saved_poses_[k];
      }
      return false;
    }
    converged_once = true;

    double max_norm = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
      Eigen::Vector3d delta = step_[k];
      const double norm = delta.norm();
      if (norm > kMaxStepNorm) {
        delta *= (kMaxStepNorm / norm);
      }
      max_norm = std::max(max_norm, norm);
      const SE2d updated = KfAt(k).pose.boxplus(delta);
      if (!IsFinitePose(updated)) {
        for (std::size_t j = 0; j < n; ++j) {
          KfAt(j).pose = saved_poses_[j];
        }
        return false;
      }
      KfAt(k).pose = SE2d(WrapAngleRad(updated.angle()), updated.translation());
    }
    if (max_norm < kStepConvergenceTol) {
      break;
    }
  }

  if (!converged_once) {
    for (std::size_t k = 0; k < n; ++k) {
      KfAt(k).pose = saved_poses_[k];
    }
    return false;
  }

  // Exact O(K) backward Takahashi recursion for marginal 3x3 covariances:
  //   Sigma_{n-1, n-1} = D_{n-1}^{-1}
  //   Sigma_{k, k}     = D_k^{-1} + M_k * Sigma_{k+1, k+1} * M_k^T
  const Eigen::Matrix3d prior_fallback = PriorCovariance();
  KfAt(n - 1).marginal_cov = SanitizeCovariance3(d_inv_[n - 1], prior_fallback);
  for (std::size_t k = n - 1; k-- > 0;) {
    const Eigen::Matrix3d cov_k = d_inv_[k] + m_mat_[k] *
                                                  KfAt(k + 1).marginal_cov *
                                                  m_mat_[k].transpose();
    KfAt(k).marginal_cov = SanitizeCovariance3(cov_k, prior_fallback);
  }
  return true;
}

void Se2FactorGraph::UpdateLiveEstimate() noexcept {
  if (kf_count_ == 0) return;
  const Keyframe& latest_kf = KfAt(kf_count_ - 1);
  const SE2d pose = latest_kf.pose * accum_odom_delta_;
  if (IsFinitePose(pose)) {
    live_pose_ = SE2d(WrapAngleRad(pose.angle()), pose.translation());
  }

  const double sub_dt_s = std::max(0.0, latest_odom_time_s_ - latest_kf.time_s);
  if (sub_dt_s <= 0.0) {
    live_cov_ = latest_kf.marginal_cov;
    return;
  }

  const Eigen::Matrix3d f = accum_odom_delta_.inverse().adjoint();
  Eigen::Matrix3d q = Eigen::Matrix3d::Zero();
  if (config_.adaptive_odometry.enabled) {
    const OdometrySigmas sigmas =
        noise_model_.PreviewAccumulatedSigmas(sub_dt_s);
    q(0, 0) = sigmas.yaw_rad * sigmas.yaw_rad;
    q(1, 1) = sigmas.x_m * sigmas.x_m;
    q(2, 2) = sigmas.y_m * sigmas.y_m;
  } else {
    const double scale = sub_dt_s / config_.update_period_s;
    q(0, 0) =
        config_.odometry_std_yaw_rad * config_.odometry_std_yaw_rad * scale;
    q(1, 1) = config_.odometry_std_x_m * config_.odometry_std_x_m * scale;
    q(2, 2) = config_.odometry_std_y_m * config_.odometry_std_y_m * scale;
  }
  live_cov_ = SanitizeCovariance3(
      f * latest_kf.marginal_cov * f.transpose() + q, latest_kf.marginal_cov);
}

void Se2FactorGraph::Reset(double yaw_rad, const ModulePositions& positions,
                           std::optional<SE2d> pose) noexcept {
  if (pose.has_value() && IsFinitePose(*pose) && odom_count_ > 0) {
    InitSingleKeyframe(latest_odom_time_s_, *pose, LatestOdometry());
  } else {
    noise_model_.Reset();
  }
  last_yaw_rad_ = yaw_rad;
  last_positions_ = positions;
}

SE2d Se2FactorGraph::OdometryAt(double time_s) const noexcept {
  if (odom_count_ == 0) return SE2d::Identity();
  if (odom_count_ == 1 || time_s <= OdomAt(0).time_s) {
    return OdomAt(0).odometry;
  }
  if (time_s >= OdomAt(odom_count_ - 1).time_s) {
    return OdomAt(odom_count_ - 1).odometry;
  }

  std::size_t lo = 0;
  std::size_t hi = odom_count_ - 1;
  while (lo < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (OdomAt(mid).time_s < time_s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  const OdometrySample& after = OdomAt(lo);
  const OdometrySample& before = OdomAt(lo > 0 ? lo - 1 : 0);
  const double span_s = after.time_s - before.time_s;
  if (span_s <= 0.0) return after.odometry;
  const double fraction =
      std::clamp((time_s - before.time_s) / span_s, 0.0, 1.0);
  const SE2d::Vector3 twist = after.odometry.boxminus(before.odometry);
  return before.odometry.boxplus(twist * fraction);
}

SE2d Se2FactorGraph::LatestOdometry() const noexcept {
  if (odom_count_ == 0) return SE2d::Identity();
  return OdomAt(odom_count_ - 1).odometry;
}

SE2d Se2FactorGraph::PoseAt(double time_s) const noexcept {
  if (kf_count_ == 0 || odom_count_ == 0) return live_pose_;
  const SE2d odom_at_t = OdometryAt(time_s);

  if (time_s <= KfAt(0).time_s) {
    const Keyframe& front = KfAt(0);
    return front.pose * (front.odom_pose.inverse() * odom_at_t);
  }
  if (time_s >= KfAt(kf_count_ - 1).time_s) {
    const Keyframe& back = KfAt(kf_count_ - 1);
    return back.pose * (back.odom_pose.inverse() * odom_at_t);
  }

  std::size_t lo = 0;
  std::size_t hi = kf_count_ - 1;
  while (lo < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (KfAt(mid).time_s < time_s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  const Keyframe& upper = KfAt(lo);
  const Keyframe& lower = KfAt(lo > 0 ? lo - 1 : 0);
  const SE2d pose_from_lower =
      lower.pose * (lower.odom_pose.inverse() * odom_at_t);
  const SE2d pose_from_upper =
      upper.pose * (upper.odom_pose.inverse() * odom_at_t);
  const double span_s = upper.time_s - lower.time_s;
  if (span_s <= 0.0) return pose_from_upper;
  const double alpha = std::clamp((time_s - lower.time_s) / span_s, 0.0, 1.0);
  const SE2d::Vector3 delta = pose_from_upper.boxminus(pose_from_lower);
  const SE2d blended = pose_from_lower.boxplus(delta * alpha);
  return SE2d(WrapAngleRad(blended.angle()), blended.translation());
}

}  // namespace frc::pose_estimator
