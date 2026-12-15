#pragma once

// Decoupled 3D ego pose and attitude node (//frc/pose_estimator:ego_pose3d_cc).
//
// Combines the 200 Hz SE(2) control state (/pose_estimator/state) with optional
// chassis roll/pitch attitude (/drivetrain/state/attitude) and optional
// vertical altitude (/altitude/state) into world::Pose3d on relative "state"
// (/ego_pose3d/state) without modifying or feeding back into the SE(2) EKF
// (REQ-CONTRACT-25, REQ-RT-06).

#include <cstdint>

#include "geometry/geometry_generated.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace frc::pose_estimator {

inline constexpr double kDefaultPose3dTimeoutUs = 100'000.0;
inline constexpr double kDefaultAttitudeTimeoutUs = 100'000.0;
inline constexpr double kDefaultAltitudeTimeoutUs = 200'000.0;
inline constexpr double kDefaultMaxAttitudeRateRadps = 25.0;
inline constexpr std::int64_t kEgoPoseFutureSkewNs = 20'000'000;

class EgoPose3dNode {
 public:
  explicit EgoPose3dNode(talos::Node& node);

  void update();

 private:
  talos::Node& node_;

  talos::Duration pose_timeout_{0};
  talos::Duration attitude_timeout_{0};
  talos::Duration altitude_timeout_{0};
  std::int64_t pose_timeout_ns_{0};
  std::int64_t attitude_timeout_ns_{0};
  std::int64_t altitude_timeout_ns_{0};
  double max_attitude_rate_radps_{kDefaultMaxAttitudeRateRadps};

  talos::Subscription<geometry::PoseEstimate> pose_sub_;
  talos::Subscription<world::ChassisAttitude> attitude_sub_;
  talos::Subscription<world::ChassisAltitude> altitude_sub_;
  talos::Publisher<world::Pose3d> state_pub_;

  bool has_prev_attitude_{false};
  std::uint64_t prev_attitude_ns_{0};
  double prev_roll_rad_{0.0};
  double prev_pitch_rad_{0.0};
};

}  // namespace frc::pose_estimator
