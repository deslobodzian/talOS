#include "frc/pose_estimator/odometry_noise.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "talOS/geometry/so2.h"

namespace frc::pose_estimator {
namespace {

constexpr double kMinPivotRatio = 1e-9;
constexpr double kMinSafeDtS = 1e-4;
constexpr double kChordReadyFraction = 0.75;
constexpr double kHalfFactor = 0.5;

bool IsPositiveFinite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

bool IsNonNegativeFinite(double value) noexcept {
  return std::isfinite(value) && value >= 0.0;
}

double RequirePositive(double value, const char* name) {
  if (!IsPositiveFinite(value)) {
    throw std::invalid_argument(std::string("pose_estimator: ") + name +
                                " must be positive and finite");
  }
  return value;
}

double RequireNonNegative(double value, const char* name) {
  if (!IsNonNegativeFinite(value)) {
    throw std::invalid_argument(std::string("pose_estimator: ") + name +
                                " must be non-negative and finite");
  }
  return value;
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

void ValidateAdaptiveOdometryConfig(const AdaptiveOdometryConfig& cfg) {
  RequirePositive(cfg.nominal_dt_s, "adaptive_odometry.nominal_dt_s");
  RequireNonNegative(cfg.stationary_xy_std_m,
                     "adaptive_odometry.stationary_xy_std_m");
  RequireNonNegative(cfg.distance_noise_fraction,
                     "adaptive_odometry.distance_noise_fraction");
  RequireNonNegative(cfg.rotation_to_xy_noise_m_per_rad,
                     "adaptive_odometry.rotation_to_xy_noise_m_per_rad");
  RequireNonNegative(cfg.slip_kinematic_gain,
                     "adaptive_odometry.slip_kinematic_gain");
  RequireNonNegative(cfg.slip_yaw_gain_m_per_rad,
                     "adaptive_odometry.slip_yaw_gain_m_per_rad");
  RequireNonNegative(cfg.slip_accel_threshold_mps2,
                     "adaptive_odometry.slip_accel_threshold_mps2");
  RequireNonNegative(cfg.slip_accel_gain_s,
                     "adaptive_odometry.slip_accel_gain_s");
  RequirePositive(cfg.max_xy_std_m, "adaptive_odometry.max_xy_std_m");
  RequireNonNegative(cfg.theta_base_std_rad,
                     "adaptive_odometry.theta_base_std_rad");
  RequireNonNegative(cfg.theta_rate_noise_fraction,
                     "adaptive_odometry.theta_rate_noise_fraction");
  RequirePositive(cfg.max_theta_std_rad, "adaptive_odometry.max_theta_std_rad");
}

void ValidateVisionRobustConfig(const VisionRobustConfig& cfg) {
  RequirePositive(cfg.untrusted_yaw_std_rad,
                  "vision_robustness.untrusted_yaw_std_rad");
  RequirePositive(cfg.huber_k, "vision_robustness.huber_k");
  RequireNonNegative(cfg.max_mahalanobis_sq,
                     "vision_robustness.max_mahalanobis_sq");
}

Eigen::LDLT<Eigen::Matrix3d> BuildSwerveKinematicsLdlt(
    const ModuleOffsets& offsets) {
  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const ModuleOffset& mod = offsets[i];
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
  Eigen::LDLT<Eigen::Matrix3d> ldlt;
  ldlt.compute(normal);
  const auto diag = ldlt.vectorD();
  if (ldlt.info() != Eigen::Success || !diag.allFinite() ||
      diag.maxCoeff() <= 0.0 ||
      diag.minCoeff() <= kMinPivotRatio * diag.maxCoeff()) {
    throw std::invalid_argument(
        "pose_estimator: module offsets are geometrically degenerate");
  }
  return ldlt;
}

SwerveStepMetrics ComputeSwerveStepMetrics(
    const ModulePositions& prev, const ModulePositions& curr,
    double d_yaw_gyro_rad, const ModuleOffsets& offsets,
    const Eigen::LDLT<Eigen::Matrix3d>& kinematics_ldlt) noexcept {
  SwerveStepMetrics out{};
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  std::array<double, kModuleCount> meas_x{};
  std::array<double, kModuleCount> meas_y{};

  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double delta_m = curr[i].distance_m - prev[i].distance_m;
    const double angle_rad = curr[i].angle_rad;
    meas_x[i] = delta_m * std::cos(angle_rad);
    meas_y[i] = delta_m * std::sin(angle_rad);
    const ModuleOffset& mod = offsets[i];
    const Eigen::Vector3d row_x(1.0, 0.0, -mod.y_m);
    const Eigen::Vector3d row_y(0.0, 1.0, mod.x_m);
    rhs.noalias() += row_x * meas_x[i] + row_y * meas_y[i];
  }

  const Eigen::Vector3d solved = kinematics_ldlt.solve(rhs);
  const double dx_m = solved.x();
  const double dy_m = solved.y();
  const double dtheta_kin_rad = solved.z();
  // SE2<double>::Vector3 orders tangent coordinates as (omega, vx, vy).
  out.kin_twist = SE2d::Vector3(dtheta_kin_rad, dx_m, dy_m);
  if (!out.kin_twist.allFinite() || !std::isfinite(d_yaw_gyro_rad)) {
    return out;
  }

  out.distance_m = std::hypot(dx_m, dy_m);
  out.abs_gyro_yaw_rad = std::abs(d_yaw_gyro_rad);
  out.yaw_disagreement_rad =
      std::abs(WrapAngleRad(d_yaw_gyro_rad - dtheta_kin_rad));

  double sum_sq_residual_m2 = 0.0;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double exp_x_m = dx_m - offsets[i].y_m * dtheta_kin_rad;
    const double exp_y_m = dy_m + offsets[i].x_m * dtheta_kin_rad;
    const double err_x_m = meas_x[i] - exp_x_m;
    const double err_y_m = meas_y[i] - exp_y_m;
    sum_sq_residual_m2 += err_x_m * err_x_m + err_y_m * err_y_m;
  }
  out.kinematic_residual_m =
      std::sqrt(sum_sq_residual_m2 / static_cast<double>(kModuleCount));
  return out;
}

OdometryNoiseModel::OdometryNoiseModel(const AdaptiveOdometryConfig& config)
    : config_(config) {
  ValidateAdaptiveOdometryConfig(config_);
}

void OdometryNoiseModel::Reset() noexcept {
  ResetKeyframeAccumulators();
  has_prev_vel_ = false;
  prev_vx_mps_ = 0.0;
  prev_vy_mps_ = 0.0;
  prev_vel_dt_s_ = 0.0;
  chord_dx_m_ = 0.0;
  chord_dy_m_ = 0.0;
  chord_dtheta_rad_ = 0.0;
  chord_dt_s_ = 0.0;
  last_chord_accel_sigma_m_ = 0.0;
  last_sigma_xy_m_ = 0.0;
  last_kinematic_slip_residual_m_ = 0.0;
}

void OdometryNoiseModel::ResetKeyframeAccumulators() noexcept {
  accum_dist_m_ = 0.0;
  accum_abs_yaw_rad_ = 0.0;
  accum_kin_residual_m_ = 0.0;
  accum_yaw_disagreement_rad_ = 0.0;
}

void OdometryNoiseModel::AccumulateStep(
    const SwerveStepMetrics& step) noexcept {
  if (std::isfinite(step.distance_m)) accum_dist_m_ += step.distance_m;
  if (std::isfinite(step.abs_gyro_yaw_rad)) {
    accum_abs_yaw_rad_ += step.abs_gyro_yaw_rad;
  }
  if (std::isfinite(step.kinematic_residual_m)) {
    accum_kin_residual_m_ += step.kinematic_residual_m;
  }
  if (std::isfinite(step.yaw_disagreement_rad)) {
    accum_yaw_disagreement_rad_ += step.yaw_disagreement_rad;
  }
}

OdometrySigmas OdometryNoiseModel::EvaluateSigmas(
    double dt_s, double dist_m, double abs_yaw_rad, double kin_residual_m,
    double yaw_disagreement_rad, double coherent_scale,
    double sigma_accel_m) const noexcept {
  const double safe_dt_s = std::max(dt_s, kMinSafeDtS);
  const double dt_scale = std::sqrt(safe_dt_s / config_.nominal_dt_s);

  const double sigma_base_m = config_.stationary_xy_std_m * dt_scale;
  const double sigma_dist_m =
      config_.distance_noise_fraction * dist_m * coherent_scale;
  const double sigma_rot_m =
      config_.rotation_to_xy_noise_m_per_rad * abs_yaw_rad * coherent_scale;
  const double sigma_kin_m =
      config_.slip_kinematic_gain * kin_residual_m * coherent_scale;
  const double sigma_yaw_m =
      config_.slip_yaw_gain_m_per_rad * yaw_disagreement_rad * coherent_scale;

  const double raw_xy_m =
      std::sqrt(sigma_base_m * sigma_base_m + sigma_dist_m * sigma_dist_m +
                sigma_rot_m * sigma_rot_m + sigma_kin_m * sigma_kin_m +
                sigma_yaw_m * sigma_yaw_m + sigma_accel_m * sigma_accel_m);
  const double max_xy_m = std::max(kMinOdomSigmaM, config_.max_xy_std_m);
  const double sigma_xy_m = std::isfinite(raw_xy_m)
                                ? std::clamp(raw_xy_m, kMinOdomSigmaM, max_xy_m)
                                : max_xy_m;

  const double sigma_theta_base_rad = config_.theta_base_std_rad * dt_scale;
  const double sigma_theta_rate_rad =
      config_.theta_rate_noise_fraction * abs_yaw_rad * coherent_scale;
  const double raw_theta_rad =
      std::hypot(sigma_theta_base_rad, sigma_theta_rate_rad);
  const double max_theta_rad =
      std::max(kMinOdomSigmaRad, config_.max_theta_std_rad);
  const double sigma_theta_rad =
      std::isfinite(raw_theta_rad)
          ? std::clamp(raw_theta_rad, kMinOdomSigmaRad, max_theta_rad)
          : max_theta_rad;

  return {sigma_xy_m, sigma_xy_m, sigma_theta_rad};
}

OdometrySigmas OdometryNoiseModel::FlushKeyframeSigmas(
    double dt_s, double delta_x_m, double delta_y_m,
    double delta_theta_rad) noexcept {
  double sigma_accel_m = 0.0;
  if (has_prev_vel_ && dt_s >= kMinSafeDtS) {
    const double cur_vx_mps = delta_x_m / dt_s;
    const double cur_vy_mps = delta_y_m / dt_s;
    const double dv_mps =
        std::hypot(cur_vx_mps - prev_vx_mps_, cur_vy_mps - prev_vy_mps_);
    const double dt_mid_s =
        (prev_vel_dt_s_ > 0.0) ? kHalfFactor * (prev_vel_dt_s_ + dt_s) : dt_s;
    const double excess_dv_mps =
        std::max(0.0, dv_mps - config_.slip_accel_threshold_mps2 * dt_mid_s);
    sigma_accel_m = config_.slip_accel_gain_s * excess_dv_mps;
  }

  const OdometrySigmas sigmas = EvaluateSigmas(
      dt_s, accum_dist_m_, accum_abs_yaw_rad_, accum_kin_residual_m_,
      accum_yaw_disagreement_rad_, /*coherent_scale=*/1.0, sigma_accel_m);

  last_sigma_xy_m_ = sigmas.x_m;
  last_kinematic_slip_residual_m_ = accum_kin_residual_m_;

  if (dt_s >= kMinSafeDtS && std::isfinite(delta_x_m) &&
      std::isfinite(delta_y_m) && std::isfinite(delta_theta_rad)) {
    const double cur_vx_mps = delta_x_m / dt_s;
    const double cur_vy_mps = delta_y_m / dt_s;
    const double c = std::cos(delta_theta_rad);
    const double s = std::sin(delta_theta_rad);
    // Rotate velocity into the new keyframe's body frame R(-dTheta) so
    // constant inertial velocity during rotation produces zero acceleration.
    prev_vx_mps_ = c * cur_vx_mps + s * cur_vy_mps;
    prev_vy_mps_ = -s * cur_vx_mps + c * cur_vy_mps;
    prev_vel_dt_s_ = dt_s;
    has_prev_vel_ = true;
  }

  ResetKeyframeAccumulators();
  return sigmas;
}

OdometrySigmas OdometryNoiseModel::PreviewAccumulatedSigmas(
    double sub_dt_s, double accum_scale) const noexcept {
  const double clamped = std::clamp(accum_scale, 0.0, 1.0);
  return EvaluateSigmas(
      sub_dt_s, accum_dist_m_ * clamped, accum_abs_yaw_rad_ * clamped,
      accum_kin_residual_m_ * clamped, accum_yaw_disagreement_rad_ * clamped,
      /*coherent_scale=*/1.0, /*sigma_accel_m=*/0.0);
}

double OdometryNoiseModel::UpdateVelocityChordAndAccelSigma(
    double dt_s, double delta_x_m, double delta_y_m,
    double delta_theta_rad) noexcept {
  if (!std::isfinite(dt_s) || dt_s < kMinSafeDtS || !std::isfinite(delta_x_m) ||
      !std::isfinite(delta_y_m) || !std::isfinite(delta_theta_rad)) {
    return 0.0;
  }
  // Compose body displacement into the chord's starting frame so velocity is
  // evaluated over ~nominal_dt_s without differentiating noisy 4 ms ticks.
  const double c_acc = std::cos(chord_dtheta_rad_);
  const double s_acc = std::sin(chord_dtheta_rad_);
  chord_dx_m_ += c_acc * delta_x_m - s_acc * delta_y_m;
  chord_dy_m_ += s_acc * delta_x_m + c_acc * delta_y_m;
  chord_dtheta_rad_ = WrapAngleRad(chord_dtheta_rad_ + delta_theta_rad);
  chord_dt_s_ += dt_s;

  if (chord_dt_s_ < kChordReadyFraction * config_.nominal_dt_s) {
    return last_chord_accel_sigma_m_ * std::sqrt(dt_s / config_.nominal_dt_s);
  }

  double chord_sigma_accel_m = 0.0;
  const double cur_vx_mps = chord_dx_m_ / chord_dt_s_;
  const double cur_vy_mps = chord_dy_m_ / chord_dt_s_;
  if (has_prev_vel_) {
    const double dv_mps =
        std::hypot(cur_vx_mps - prev_vx_mps_, cur_vy_mps - prev_vy_mps_);
    const double dt_mid_s = (prev_vel_dt_s_ > 0.0)
                                ? kHalfFactor * (prev_vel_dt_s_ + chord_dt_s_)
                                : chord_dt_s_;
    const double excess_dv_mps =
        std::max(0.0, dv_mps - config_.slip_accel_threshold_mps2 * dt_mid_s);
    chord_sigma_accel_m = config_.slip_accel_gain_s * excess_dv_mps;
  }

  const double c = std::cos(chord_dtheta_rad_);
  const double s = std::sin(chord_dtheta_rad_);
  prev_vx_mps_ = c * cur_vx_mps + s * cur_vy_mps;
  prev_vy_mps_ = -s * cur_vx_mps + c * cur_vy_mps;
  prev_vel_dt_s_ = chord_dt_s_;
  has_prev_vel_ = true;

  last_chord_accel_sigma_m_ = chord_sigma_accel_m;
  chord_dx_m_ = 0.0;
  chord_dy_m_ = 0.0;
  chord_dtheta_rad_ = 0.0;
  chord_dt_s_ = 0.0;
  return chord_sigma_accel_m;
}

OdometrySigmas OdometryNoiseModel::ComputeStepSigmas(
    double dt_s, const SwerveStepMetrics& step, double delta_x_m,
    double delta_y_m, double delta_theta_rad) noexcept {
  const double safe_dt_s = std::max(dt_s, kMinSafeDtS);
  // Variance scaling `max(1, nominal_dt / dt)` makes coherent per-second slip
  // and motion variance invariant across 50 Hz, 200 Hz, and 250 Hz pipelines.
  const double rate_var_factor =
      std::max(1.0, config_.nominal_dt_s / safe_dt_s);
  const double coherent_scale = std::sqrt(rate_var_factor);
  const double sigma_accel_m = UpdateVelocityChordAndAccelSigma(
      safe_dt_s, delta_x_m, delta_y_m, delta_theta_rad);

  const OdometrySigmas sigmas =
      EvaluateSigmas(safe_dt_s, step.distance_m, step.abs_gyro_yaw_rad,
                     step.kinematic_residual_m, step.yaw_disagreement_rad,
                     coherent_scale, sigma_accel_m);

  // Report nominal-dt-normalized XY sigma for consistent telemetry across
  // rates.
  const double report_scale = std::sqrt(config_.nominal_dt_s / safe_dt_s);
  last_sigma_xy_m_ = std::min(sigmas.x_m * report_scale, config_.max_xy_std_m);
  last_kinematic_slip_residual_m_ =
      step.kinematic_residual_m *
      std::max(1.0, config_.nominal_dt_s / safe_dt_s);
  return sigmas;
}

}  // namespace frc::pose_estimator
