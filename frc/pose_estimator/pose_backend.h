#pragma once

// Zero-allocation backend facade over Se2Ekf and Se2FactorGraph.
// Uses std::variant so PoseEstimatorNode dispatches without virtual heap
// allocation and stays strictly REQ-RT-06 compliant.

#include <Eigen/Dense>
#include <cstdint>
#include <optional>
#include <variant>

#include "frc/pose_estimator/odometry_noise.h"
#include "frc/pose_estimator/se2_ekf.h"
#include "frc/pose_estimator/se2_factor_graph.h"

namespace frc::pose_estimator {

class PoseBackend {
 public:
  explicit PoseBackend(const Se2EkfConfig& cfg)
      : impl_(std::in_place_type<Se2Ekf>, cfg) {}
  explicit PoseBackend(const Se2FactorGraphConfig& cfg)
      : impl_(std::in_place_type<Se2FactorGraph>, cfg) {}

  void Start(double time_s, double yaw_rad,
             const ModulePositions& positions) noexcept {
    std::visit([&](auto& b) { b.Start(time_s, yaw_rad, positions); }, impl_);
  }

  bool AddOdometry(double time_s, double yaw_rad,
                   const ModulePositions& positions) noexcept {
    return std::visit(
        [&](auto& b) { return b.AddOdometry(time_s, yaw_rad, positions); },
        impl_);
  }

  ObservationStatus AddObservationChecked(double time_s, const SE2d& obs_pose,
                                          double x_std_m, double y_std_m,
                                          double yaw_std_rad,
                                          bool gate_outlier = true) noexcept {
    return std::visit(
        [&](auto& b) {
          return b.AddObservationChecked(time_s, obs_pose, x_std_m, y_std_m,
                                         yaw_std_rad, gate_outlier);
        },
        impl_);
  }

  void Reset(double yaw_rad, const ModulePositions& positions,
             std::optional<SE2d> pose = std::nullopt) noexcept {
    std::visit([&](auto& b) { b.Reset(yaw_rad, positions, pose); }, impl_);
  }

  const SE2d& pose() const noexcept {
    return std::visit([](const auto& b) -> const SE2d& { return b.pose(); },
                      impl_);
  }

  const Eigen::Matrix3d& covariance() const noexcept {
    return std::visit(
        [](const auto& b) -> const Eigen::Matrix3d& { return b.covariance(); },
        impl_);
  }

  const SE2d& initial_pose() const noexcept {
    return std::visit(
        [](const auto& b) -> const SE2d& { return b.initial_pose(); }, impl_);
  }

  double last_yaw_rad() const noexcept {
    return std::visit([](const auto& b) { return b.last_yaw_rad(); }, impl_);
  }

  const ModulePositions& last_positions() const noexcept {
    return std::visit(
        [](const auto& b) -> const ModulePositions& {
          return b.last_positions();
        },
        impl_);
  }

  SE2d OdometryAt(double time_s) const noexcept {
    return std::visit([&](const auto& b) { return b.OdometryAt(time_s); },
                      impl_);
  }

  SE2d LatestOdometry() const noexcept {
    return std::visit([](const auto& b) { return b.LatestOdometry(); }, impl_);
  }

  SE2d PoseAt(double time_s) const noexcept {
    return std::visit([&](const auto& b) { return b.PoseAt(time_s); }, impl_);
  }

  double last_odometry_sigma_xy_m() const noexcept {
    return std::visit(
        [](const auto& b) { return b.last_odometry_sigma_xy_m(); }, impl_);
  }

  double last_kinematic_slip_residual_m() const noexcept {
    return std::visit(
        [](const auto& b) { return b.last_kinematic_slip_residual_m(); },
        impl_);
  }

  std::uint64_t solver_failure_count() const noexcept {
    if (const auto* fg = std::get_if<Se2FactorGraph>(&impl_)) {
      return fg->solver_failure_count();
    }
    return 0;
  }

 private:
  std::variant<Se2Ekf, Se2FactorGraph> impl_;
};

}  // namespace frc::pose_estimator
