#pragma once

// Test-only synthetic vision publisher for cross-host integration
// (//frc/integration/cross_host:vision).
//
// Subscribes to /ego_pose3d/state and /drivetrain/state, projects synthetic
// field objects through CameraModel, and publishes /vision/state
// (geometry::PoseObservation) and /vision/event/detections
// (world::ObjectDetectionFrame) at the configured tick rate with zero heap
// allocations in update() (REQ-RT-06).

#include <Eigen/Dense>
#include <cstdint>

#include "drivetrain/drive_message_generated.h"
#include "frc/perception/world_tracker/camera_model.h"
#include "geometry/geometry_generated.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace frc::integration::cross_host {

class SyntheticVisionNode {
 public:
  explicit SyntheticVisionNode(talos::Node& node);

  void update();

  std::uint64_t published_observations_count() const noexcept {
    return obs_count_;
  }
  std::uint64_t published_detections_count() const noexcept {
    return det_sequence_;
  }

 private:
  struct ProjectedPixel {
    float u_px{0.0f};
    float v_px{0.0f};
    float range_m{0.0f};
    bool in_view{false};
  };

  ProjectedPixel ProjectPoint(const Eigen::Matrix3d& r_fr,
                              const Eigen::Vector3d& t_fr,
                              const Eigen::Vector3d& p_field) const noexcept;

  talos::Node& node_;
  frc::perception::world_tracker::CameraModel camera_;
  double pose_std_m_{0.0};
  double yaw_std_rad_{0.0};
  std::uint64_t exposure_latency_ns_{0};
  Eigen::Vector3d target_piece_field_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_robot_field_{Eigen::Vector3d::Zero()};

  talos::Subscription<world::Pose3d> ego_pose_sub_;
  talos::Subscription<drivetrain::DrivetrainState> drive_sub_;
  talos::Publisher<geometry::PoseObservation> state_pub_;
  talos::Publisher<world::ObjectDetectionFrame> detections_pub_;

  std::uint64_t first_pose_ns_{0};
  bool has_second_pose_{false};
  std::uint64_t obs_count_{0};
  std::uint32_t det_sequence_{0};
};

}  // namespace frc::integration::cross_host
