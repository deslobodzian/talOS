#pragma once

// Deterministic, zero-allocation SE(2) Extended Kalman Filter for 4-module
// swerve odometry fused with latency-compensated field-frame pose observations.
//
// State lives on talos::geometry::SE2<double> (angle + planar translation) with
// a 3x3 body-tangent covariance P in (yaw_rad, x_m, y_m) ordering matching
// SE2<double>::Vector3. Supports:
//   - Optional physics-calibrated, 4-wheel slip-adaptive odometry noise
//   - True 2D XY-only vision updates when yaw_std_rad >= untrusted_yaw_std_rad
//     with gyro-tracked latency compensation (zero 1e9 conditioning issues)
//   - Exact Mahalanobis chi-squared outlier gating (2-DOF or 3-DOF)
//   - Innovation-normalized Huber robust M-estimator downweighting
// All buffers are fixed-capacity so AddOdometry, AddObservationChecked, Reset,
// and PoseAt never allocate on the heap (REQ-RT-06).

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <optional>

#include "frc/pose_estimator/odometry_noise.h"
#include "talOS/geometry/se2.h"

namespace frc::pose_estimator {

struct Se2EkfConfig {
  ModuleOffsets module_offsets{};
  double update_period_s{};
  double min_step_s{};
  double max_lag_s{};
  SE2d initial_pose{};
  // One-sigma odometry process noise accumulated over one update_period_s
  // (used when adaptive_odometry.enabled is false).
  double odometry_std_x_m{};
  double odometry_std_y_m{};
  double odometry_std_yaw_rad{};
  // One-sigma initial/reset prior standard deviation.
  double prior_std_x_m{};
  double prior_std_y_m{};
  double prior_std_yaw_rad{};
  // Optional slip-adaptive odometry and robust vision settings.
  AdaptiveOdometryConfig adaptive_odometry{};
  VisionRobustConfig vision{};
};

class Se2Ekf {
 public:
  // Validates configuration and precomputes the 4-module normal-equation LDLT
  // factorization; throws std::invalid_argument on invalid or degenerate input.
  explicit Se2Ekf(const Se2EkfConfig& config);

  // Seeds the filter on the first usable drivetrain sample.
  void Start(double time_s, double yaw_rad,
             const ModulePositions& positions) noexcept;

  // Integrates one drivetrain sample (wheels' twist with gyro yaw delta) and
  // propagates the 3x3 SE(2) covariance. Returns false without corrupting state
  // if the resulting pose or covariance would be non-finite.
  bool AddOdometry(double time_s, double yaw_rad,
                   const ModulePositions& positions) noexcept;

  // Fuses a field-frame pose observation taken at `time_s` with one-sigma
  // field-frame standard deviations. Returns kRejectedOutlier when Mahalanobis
  // gating rejects the measurement (and `gate_outlier` is true) so the node
  // can route it to outlier-recovery consensus.
  ObservationStatus AddObservationChecked(double time_s, const SE2d& obs_pose,
                                          double x_std_m, double y_std_m,
                                          double yaw_std_rad,
                                          bool gate_outlier = true) noexcept;

  // Backward-compatible wrapper returning true iff accepted.
  bool AddObservation(double time_s, const SE2d& obs_pose, double x_std_m,
                      double y_std_m, double yaw_std_rad) noexcept;

  // Adopts (yaw_rad, positions) as the new odometry baseline without
  // integrating the step to them. When `pose` is provided, resets the estimate
  // and covariance to that pose under prior_std_*.
  void Reset(double yaw_rad, const ModulePositions& positions,
             std::optional<SE2d> pose = std::nullopt) noexcept;

  bool started() const noexcept { return count_ > 0; }
  const SE2d& pose() const noexcept { return estimate_; }
  const Eigen::Matrix3d& covariance() const noexcept { return covariance_; }
  const SE2d& initial_pose() const noexcept { return config_.initial_pose; }
  double last_yaw_rad() const noexcept { return last_yaw_rad_; }
  const ModulePositions& last_positions() const noexcept {
    return last_positions_;
  }
  double last_odometry_sigma_xy_m() const noexcept {
    return last_odometry_sigma_xy_m_;
  }
  double last_kinematic_slip_residual_m() const noexcept {
    return noise_model_.last_kinematic_slip_residual_m();
  }

  // Constant-twist interpolated dead-reckoned odometry at `time_s` (clamped to
  // the retained history endpoints).
  SE2d OdometryAt(double time_s) const noexcept;
  SE2d LatestOdometry() const noexcept;

  // Estimated pose at `time_s`, reconstructed from the current estimate and the
  // dead-reckoned odometry arc back to `time_s`.
  SE2d PoseAt(double time_s) const noexcept;

 private:
  struct OdometrySample {
    double time_s{};
    SE2d odometry{};
  };

  ObservationStatus FuseObservation3d(const SE2d& moved, double x_std_m,
                                      double y_std_m, double yaw_std_rad,
                                      bool gate_outlier) noexcept;
  ObservationStatus FuseObservation2d(const SE2d& moved, double x_std_m,
                                      double y_std_m,
                                      bool gate_outlier) noexcept;
  const OdometrySample& SampleAt(std::size_t logical_index) const noexcept;
  void AppendSample(double time_s, const SE2d& odometry) noexcept;
  Eigen::Matrix3d PriorCovariance() const noexcept;

  Se2EkfConfig config_{};
  Eigen::LDLT<Eigen::Matrix3d> kinematics_ldlt_{};
  OdometryNoiseModel noise_model_;

  std::array<OdometrySample, kMaxOdometryHistory> history_{};
  std::size_t head_{0};
  std::size_t count_{0};

  double last_yaw_rad_{0.0};
  ModulePositions last_positions_{};
  SE2d estimate_{};
  Eigen::Matrix3d covariance_{Eigen::Matrix3d::Identity()};
  double last_odometry_sigma_xy_m_{0.0};
};

}  // namespace frc::pose_estimator
