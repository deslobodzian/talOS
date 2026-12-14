#pragma once

// Deterministic, zero-allocation SE(2) Extended Kalman Filter for 4-module
// swerve odometry fused with latency-compensated field-frame pose observations.
//
// State lives on talos::geometry::SE2<double> (angle + planar translation) with
// a 3x3 body-tangent covariance P in (yaw_rad, x_m, y_m) ordering matching
// SE2<double>::Vector3. All buffers are fixed-capacity so AddOdometry,
// AddObservation, Reset, and PoseAt never allocate on the heap (REQ-RT-06).

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <optional>

#include "talOS/geometry/se2.h"

namespace frc::pose_estimator {

inline constexpr std::size_t kModuleCount = 4;
// At 200 Hz drivetrain cadence, 512 samples cover 2.56 s (> 1.5 s max lag).
inline constexpr std::size_t kMaxOdometryHistory = 512;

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

struct Se2EkfConfig {
  ModuleOffsets module_offsets{};
  double update_period_s{};
  double min_step_s{};
  double max_lag_s{};
  SE2d initial_pose{};
  // One-sigma odometry process noise accumulated over one update_period_s.
  double odometry_std_x_m{};
  double odometry_std_y_m{};
  double odometry_std_yaw_rad{};
  // One-sigma initial/reset prior standard deviation.
  double prior_std_x_m{};
  double prior_std_y_m{};
  double prior_std_yaw_rad{};
};

// Returns true iff translation and angle are all finite.
bool IsFinitePose(const SE2d& pose) noexcept;

// Wraps an angle in radians to (-pi, pi].
double WrapAngleRad(double angle_rad) noexcept;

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
  // field-frame standard deviations via latency compensation along the
  // constant-twist odometry buffer and a Joseph-form 3x3 EKF update.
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

  const OdometrySample& SampleAt(std::size_t logical_index) const noexcept;
  void AppendSample(double time_s, const SE2d& odometry) noexcept;
  SE2d::Vector3 WheelsTwist(const ModulePositions& prev,
                            const ModulePositions& curr) const noexcept;
  Eigen::Matrix3d PriorCovariance() const noexcept;

  Se2EkfConfig config_{};
  Eigen::LDLT<Eigen::Matrix3d> kinematics_ldlt_{};

  std::array<OdometrySample, kMaxOdometryHistory> history_{};
  std::size_t head_{0};
  std::size_t count_{0};

  double last_yaw_rad_{0.0};
  ModulePositions last_positions_{};
  SE2d estimate_{};
  Eigen::Matrix3d covariance_{Eigen::Matrix3d::Identity()};
};

}  // namespace frc::pose_estimator
