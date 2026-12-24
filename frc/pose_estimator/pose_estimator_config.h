#pragma once

// Configuration parsing and validation for PoseEstimatorNode.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "frc/pose_estimator/odometry_noise.h"
#include "frc/pose_estimator/se2_ekf.h"
#include "frc/pose_estimator/se2_factor_graph.h"
#include "talOS/node/node.h"

namespace frc::pose_estimator {

// Maximum observation age supported (matches wpimath's 1.5 s pose buffer cap).
inline constexpr double kMaxObservationAgeLimitUs = 1'500'000.0;
// Maximum outlier-recovery cluster size (fixed-capacity, zero-allocation).
inline constexpr std::size_t kMaxOutlierRecoveryCount = 16;

enum class AllianceFlip : std::uint8_t {
  kRotate,
  kMirror,
};

enum class BackendKind : std::uint8_t {
  kEkf,
  kFactorGraph,
};

struct OutlierRecoveryConfig {
  std::size_t count{0};
  double window_s{0.5};
  double max_spread_m{0.35};
  double max_yaw_spread_rad{0.25};
  std::uint32_t min_tags{2};
};

struct ParsedPoseEstimatorConfig {
  BackendKind backend_kind{BackendKind::kEkf};
  Se2EkfConfig ekf_cfg{};
  Se2FactorGraphConfig fg_cfg{};
  OutlierRecoveryConfig outlier_recovery{};
  double untrusted_yaw_std_rad{kDefaultUntrustedYawStdRad};
  double max_age_s{0.0};
  double future_tolerance_s{0.0};
  std::int64_t drivetrain_timeout_ns{0};
  double max_odometry_speed_mps{0.0};
  double max_odometry_yaw_rate_radps{0.0};
  double field_length_m{0.0};
  double field_width_m{0.0};
  double max_innovation_m{0.0};
  double max_yaw_innovation_rad{0.0};
  AllianceFlip alliance_flip{AllianceFlip::kRotate};
  std::int64_t update_period_ns{0};
  std::vector<std::string> camera_topics;
};

ParsedPoseEstimatorConfig ParsePoseEstimatorConfig(talos::Node& node);

}  // namespace frc::pose_estimator
