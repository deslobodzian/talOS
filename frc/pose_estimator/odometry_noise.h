#pragma once

// Shared swerve odometry POD types, robust vision configuration, and a
// zero-allocation physics-calibrated, 4-wheel slip-adaptive odometry noise
// model used by both Se2Ekf and Se2FactorGraph.
//
// Noise terms (calibrated to 2027-swerve-theia's GTSAM localizer and extended
// with rate-invariant correlation-time scaling + windowed acceleration so
// 50 Hz, 200 Hz, and 250 Hz pipelines yield consistent per-second variance):
//   1. Stationary floor:       stationary_xy_std_m * sqrt(dt / nominal_dt)
//   2. Motion distance error:  distance_noise_fraction * dist_m
//   3. Rotation-to-XY scrub:   rotation_to_xy_noise_m_per_rad * |d_yaw|
//   4. 4-wheel slip residual:  slip_kinematic_gain * rms_wheel_residual_m
//   5. Gyro/wheel yaw scrub:   slip_yaw_gain_m_per_rad * |d_yaw_gyro -
//   d_yaw_kin|
//   6. Impact acceleration:    slip_accel_gain_s * max(0, dv - accel_thresh *
//   dt)

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>

#include "talOS/geometry/se2.h"

namespace frc::pose_estimator {

inline constexpr std::size_t kModuleCount = 4;
// At 250 Hz drivetrain cadence, 512 samples cover 2.048 s (> 1.5 s max lag).
inline constexpr std::size_t kMaxOdometryHistory = 512;
inline constexpr double kMinOdomSigmaM = 1e-4;
inline constexpr double kMinOdomSigmaRad = 1e-4;
inline constexpr double kDefaultNominalDtS = 0.02;
inline constexpr double kDefaultUntrustedYawStdRad = 10.0;
inline constexpr double kDefaultHuberK = 1.5;

struct ModuleOffset {
  double x_m{};
  double y_m{};
};

struct ModulePosition {
  double distance_m{};
  double angle_rad{};
};

using ModuleOffsets = std::array<ModuleOffset, kModuleCount>;
using ModulePositions = std::array<ModulePosition, kModuleCount>;
using SE2d = talos::geometry::SE2<double>;

struct AdaptiveOdometryConfig {
  bool enabled{false};
  double nominal_dt_s{kDefaultNominalDtS};
  double stationary_xy_std_m{0.003};
  double distance_noise_fraction{0.035};
  double rotation_to_xy_noise_m_per_rad{0.025};
  double slip_kinematic_gain{3.0};
  double slip_yaw_gain_m_per_rad{0.8};
  double slip_accel_threshold_mps2{10.0};
  double slip_accel_gain_s{0.35};
  double max_xy_std_m{1.0};
  double theta_base_std_rad{0.0005};
  double theta_rate_noise_fraction{0.002};
  double max_theta_std_rad{0.15};
};

struct VisionRobustConfig {
  // Observations with yaw_std_rad >= untrusted_yaw_std_rad (e.g. Theia's
  // 100.0 rad sentinel) fuse 2D world XY only using gyro-tracked latency
  // transport without touching yaw or conditioning a 3x3 matrix with 1e9.
  double untrusted_yaw_std_rad{kDefaultUntrustedYawStdRad};
  bool use_robust_vision{false};
  double huber_k{kDefaultHuberK};
  // Squared Mahalanobis chi-squared threshold; <= 0 disables hard gating.
  double max_mahalanobis_sq{0.0};
};

enum class ObservationStatus : std::uint8_t {
  kAccepted,
  kRejectedOutlier,
  kRejectedInvalid,
};

struct SwerveStepMetrics {
  SE2d::Vector3 kin_twist{SE2d::Vector3::Zero()};  // (dtheta_kin, dx, dy)
  double distance_m{0.0};
  double abs_gyro_yaw_rad{0.0};
  double kinematic_residual_m{0.0};
  double yaw_disagreement_rad{0.0};
};

struct OdometrySigmas {
  double x_m{kMinOdomSigmaM};
  double y_m{kMinOdomSigmaM};
  double yaw_rad{kMinOdomSigmaRad};
};

// Returns true iff translation and angle are all finite.
bool IsFinitePose(const SE2d& pose) noexcept;

// Wraps an angle in radians to (-pi, pi].
double WrapAngleRad(double angle_rad) noexcept;

// Throws std::invalid_argument if any field is non-finite or out of range.
void ValidateAdaptiveOdometryConfig(const AdaptiveOdometryConfig& cfg);
void ValidateVisionRobustConfig(const VisionRobustConfig& cfg);

// Computes the 4-module least-squares kinematics LDLT factorization; throws
// std::invalid_argument on non-finite or geometrically degenerate layouts.
Eigen::LDLT<Eigen::Matrix3d> BuildSwerveKinematicsLdlt(
    const ModuleOffsets& offsets);

// Computes rigid-body swerve twist, 4-wheel RMS kinematic slip residual, and
// gyro-vs-wheel yaw disagreement in zero allocations.
SwerveStepMetrics ComputeSwerveStepMetrics(
    const ModulePositions& prev, const ModulePositions& curr,
    double d_yaw_gyro_rad, const ModuleOffsets& offsets,
    const Eigen::LDLT<Eigen::Matrix3d>& kinematics_ldlt) noexcept;

// Stateful zero-allocation slip-adaptive odometry noise estimator. Supports
// both keyframe-accumulated flushing (Se2FactorGraph) and rate-invariant
// per-step propagation (Se2Ekf).
class OdometryNoiseModel {
 public:
  explicit OdometryNoiseModel(const AdaptiveOdometryConfig& config);

  void Reset() noexcept;
  void ResetKeyframeAccumulators() noexcept;

  // Accumulates sub-step slip/motion metrics for an upcoming keyframe flush.
  void AccumulateStep(const SwerveStepMetrics& step) noexcept;

  // Computes adaptive body-frame sigmas for a keyframe interval spanning
  // `dt_s` and relative displacement `(delta_x_m, delta_y_m, delta_theta_rad)`,
  // updates the rotated velocity reference, and resets keyframe accumulators.
  OdometrySigmas FlushKeyframeSigmas(double dt_s, double delta_x_m,
                                     double delta_y_m,
                                     double delta_theta_rad) noexcept;

  // Evaluates sub-keyframe propagation sigmas using currently accumulated
  // metrics without mutating state (for live pose covariance between
  // keyframes).
  OdometrySigmas PreviewAccumulatedSigmas(
      double sub_dt_s, double accum_scale = 1.0) const noexcept;

  // Computes rate-invariant per-step sigmas for a continuous EKF step of
  // duration `dt_s` and body displacement `(delta_x_m, delta_y_m,
  // delta_theta_rad)`. Uses correlation-time variance scaling
  // `max(1, nominal_dt / dt)` and a ~nominal_dt velocity chord for impact
  // detection so 50 Hz, 200 Hz, and 250 Hz yield identical per-second growth.
  OdometrySigmas ComputeStepSigmas(double dt_s, const SwerveStepMetrics& step,
                                   double delta_x_m, double delta_y_m,
                                   double delta_theta_rad) noexcept;

  double last_sigma_xy_m() const noexcept { return last_sigma_xy_m_; }
  double last_kinematic_slip_residual_m() const noexcept {
    return last_kinematic_slip_residual_m_;
  }
  const AdaptiveOdometryConfig& config() const noexcept { return config_; }

 private:
  OdometrySigmas EvaluateSigmas(double dt_s, double dist_m, double abs_yaw_rad,
                                double kin_residual_m,
                                double yaw_disagreement_rad,
                                double coherent_scale,
                                double sigma_accel_m) const noexcept;
  double UpdateVelocityChordAndAccelSigma(double dt_s, double delta_x_m,
                                          double delta_y_m,
                                          double delta_theta_rad) noexcept;

  AdaptiveOdometryConfig config_{};

  // Keyframe-window accumulators (FactorGraph path).
  double accum_dist_m_{0.0};
  double accum_abs_yaw_rad_{0.0};
  double accum_kin_residual_m_{0.0};
  double accum_yaw_disagreement_rad_{0.0};

  // Previous chord/keyframe body-frame velocity rotated into current body
  // frame so constant inertial velocity during rotation has zero acceleration.
  bool has_prev_vel_{false};
  double prev_vx_mps_{0.0};
  double prev_vy_mps_{0.0};
  double prev_vel_dt_s_{0.0};

  // Sub-chord velocity accumulator for rate-invariant per-step EKF acceleration
  // detection without differentiating noisy 4 ms steps.
  double chord_dx_m_{0.0};
  double chord_dy_m_{0.0};
  double chord_dtheta_rad_{0.0};
  double chord_dt_s_{0.0};
  double last_chord_accel_sigma_m_{0.0};

  double last_sigma_xy_m_{0.0};
  double last_kinematic_slip_residual_m_{0.0};
};

}  // namespace frc::pose_estimator
