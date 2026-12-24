#pragma once

// Deterministic, zero-allocation C++23 fixed-lag SE(2) factor-graph smoother
// (no GTSAM/Boost dependency; pure Eigen3, REQ-RT-06 compliant).
//
// Formulates the sliding lag window (up to kMaxKeyframes = 96 keyframes at
// keyframe_min_dt_s, covering >= 1.5 s) as a strictly 3x3 block-tridiagonal
// SE(2) pose chain:
//   - Marginalized Gaussian prior on the oldest active keyframe X_0, updated
//     by exact 3x3 Schur complement whenever X_0 retires past max_lag_s
//   - Exact Lie-group SE(2) BetweenFactors linking consecutive keyframes with
//     fixed or 4-wheel slip-adaptive body-frame odometry noise
//   - Latency-compensated vision PriorFactors (3-DOF SE(2) when yaw is trusted,
//     exact 2-DOF world XY-only when yaw_std_rad >= untrusted_yaw_std_rad)
//     with Huber robust IRLS weighting and exact Mahalanobis chi-squared gating
//     against Takahashi O(K) marginal covariances at the target keyframe.

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "frc/pose_estimator/odometry_noise.h"
#include "talOS/geometry/se2.h"

namespace frc::pose_estimator {

// 96 keyframes at 20 ms cadence cover 1.92 s (> 1.5 s max lag).
inline constexpr std::size_t kMaxFactorGraphKeyframes = 96;
// 512 active vision factors cover 4 cameras x 60 fps x 1.5 s = 360 with margin.
inline constexpr std::size_t kMaxFactorGraphVisionFactors = 512;
inline constexpr double kDefaultKeyframeMinDtS = 0.02;

struct Se2FactorGraphConfig {
  ModuleOffsets module_offsets{};
  double update_period_s{};
  double min_step_s{};
  double max_lag_s{};
  double keyframe_min_dt_s{kDefaultKeyframeMinDtS};
  SE2d initial_pose{};
  // Fixed one-sigma odometry noise per update_period_s (used when
  // adaptive_odometry.enabled is false).
  double odometry_std_x_m{};
  double odometry_std_y_m{};
  double odometry_std_yaw_rad{};
  // One-sigma initial/reset prior standard deviations.
  double prior_std_x_m{};
  double prior_std_y_m{};
  double prior_std_yaw_rad{};
  AdaptiveOdometryConfig adaptive_odometry{};
  VisionRobustConfig vision{};
};

class Se2FactorGraph {
 public:
  explicit Se2FactorGraph(const Se2FactorGraphConfig& config);

  void Start(double time_s, double yaw_rad,
             const ModulePositions& positions) noexcept;

  bool AddOdometry(double time_s, double yaw_rad,
                   const ModulePositions& positions) noexcept;

  ObservationStatus AddObservationChecked(double time_s, const SE2d& obs_pose,
                                          double x_std_m, double y_std_m,
                                          double yaw_std_rad,
                                          bool gate_outlier = true) noexcept;

  bool AddObservation(double time_s, const SE2d& obs_pose, double x_std_m,
                      double y_std_m, double yaw_std_rad) noexcept;

  void Reset(double yaw_rad, const ModulePositions& positions,
             std::optional<SE2d> pose = std::nullopt) noexcept;

  bool started() const noexcept { return odom_count_ > 0; }
  const SE2d& pose() const noexcept { return live_pose_; }
  const Eigen::Matrix3d& covariance() const noexcept { return live_cov_; }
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
  std::size_t active_keyframe_count() const noexcept { return kf_count_; }
  std::size_t active_vision_factor_count() const noexcept {
    return vision_count_;
  }
  std::uint64_t solver_failure_count() const noexcept {
    return solver_failure_count_;
  }

  SE2d OdometryAt(double time_s) const noexcept;
  SE2d LatestOdometry() const noexcept;
  SE2d PoseAt(double time_s) const noexcept;

 private:
  struct OdometrySample {
    double time_s{};
    SE2d odometry{};
  };

  struct Keyframe {
    std::uint64_t key_id{0};
    double time_s{0.0};
    SE2d pose{};
    SE2d odom_pose{};
    Eigen::Matrix3d marginal_cov{Eigen::Matrix3d::Identity()};
    // Incoming BetweenFactor from previous logical keyframe (k - 1 -> k).
    bool has_between{false};
    SE2d between_delta{};
    Eigen::Vector3d between_info_diag{Eigen::Vector3d::Ones()};
  };

  struct VisionFactor {
    std::uint64_t key_id{0};
    bool include_yaw{true};
    SE2d meas_pose{};
    // 3-DOF body-frame information matrix (yaw, x, y) when include_yaw == true.
    Eigen::Matrix3d info_3d{Eigen::Matrix3d::Identity()};
    // 2-DOF world-frame diagonal information (1/sx^2, 1/sy^2) otherwise.
    Eigen::Vector2d info_2d_diag{Eigen::Vector2d::Ones()};
  };

  Keyframe& KfAt(std::size_t logical_idx) noexcept;
  const Keyframe& KfAt(std::size_t logical_idx) const noexcept;
  const OdometrySample& OdomAt(std::size_t logical_idx) const noexcept;
  void AppendOdomSample(double time_s, const SE2d& odometry) noexcept;
  void InitSingleKeyframe(double time_s, const SE2d& pose,
                          const SE2d& odom_pose) noexcept;
  bool FlushKeyframe(double time_s, const SE2d& keyframe_odom_pose) noexcept;
  void MarginalizeOldestKeyframe() noexcept;
  std::size_t FindNearestKeyframeIndex(double time_s) const noexcept;
  void PushVisionFactor(const VisionFactor& factor) noexcept;

  bool Solve() noexcept;
  bool FactorizeAndUpdateMarginals(double damping) noexcept;
  void AccumulatePriorFactor(const SE2d& x0, Eigen::Matrix3d& h00,
                             Eigen::Vector3d& g0) const noexcept;
  void AccumulateBetweenFactor(const SE2d& x_prev, const SE2d& x_curr,
                               const SE2d& z_delta,
                               const Eigen::Vector3d& info_diag,
                               Eigen::Matrix3d& h_prev, Eigen::Matrix3d& h_curr,
                               Eigen::Matrix3d& h_off, Eigen::Vector3d& g_prev,
                               Eigen::Vector3d& g_curr) const noexcept;
  void AccumulateVisionFactor(const VisionFactor& vf, const SE2d& x_k,
                              Eigen::Matrix3d& h_kk,
                              Eigen::Vector3d& g_k) const noexcept;

  void UpdateLiveEstimate() noexcept;
  Eigen::Matrix3d PriorCovariance() const noexcept;
  Eigen::Matrix3d PriorInformation() const noexcept;

  Se2FactorGraphConfig config_{};
  Eigen::LDLT<Eigen::Matrix3d> kinematics_ldlt_{};
  OdometryNoiseModel noise_model_;

  std::array<OdometrySample, kMaxOdometryHistory> odom_history_{};
  std::size_t odom_head_{0};
  std::size_t odom_count_{0};

  std::array<Keyframe, kMaxFactorGraphKeyframes> keyframes_{};
  std::size_t kf_head_{0};
  std::size_t kf_count_{0};
  std::uint64_t next_key_id_{1};

  // Marginalized boundary prior on logical keyframe 0:
  // E(xi) = 0.5 * xi^T * prior_info_ * xi + prior_b_^T * xi, xi = X_0 (-)
  // anchor.
  SE2d prior_anchor_{};
  Eigen::Matrix3d prior_info_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d prior_b_{Eigen::Vector3d::Zero()};

  std::array<VisionFactor, kMaxFactorGraphVisionFactors> vision_factors_{};
  std::size_t vision_count_{0};

  // Sub-keyframe accumulation between keyframes_[kf_count_ - 1] and latest
  // odom.
  SE2d accum_odom_delta_{};
  double latest_odom_time_s_{0.0};
  double last_yaw_rad_{0.0};
  ModulePositions last_positions_{};

  SE2d live_pose_{};
  Eigen::Matrix3d live_cov_{Eigen::Matrix3d::Identity()};
  double last_odometry_sigma_xy_m_{0.0};
  std::uint64_t solver_failure_count_{0};

  // Pre-allocated solver scratch arrays (zero heap allocation in Solve()).
  std::array<Eigen::Matrix3d, kMaxFactorGraphKeyframes> h_diag_{};
  std::array<Eigen::Matrix3d, kMaxFactorGraphKeyframes> h_off_{};
  std::array<Eigen::Vector3d, kMaxFactorGraphKeyframes> grad_{};
  std::array<Eigen::Matrix3d, kMaxFactorGraphKeyframes> d_inv_{};
  std::array<Eigen::Matrix3d, kMaxFactorGraphKeyframes> m_mat_{};
  std::array<Eigen::Vector3d, kMaxFactorGraphKeyframes> rhs_{};
  std::array<Eigen::Vector3d, kMaxFactorGraphKeyframes> step_{};
  std::array<SE2d, kMaxFactorGraphKeyframes> saved_poses_{};
};

}  // namespace frc::pose_estimator
