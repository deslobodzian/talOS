#include "frc/pose_estimator/pose_estimator_config.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/introspection/names.h"

namespace frc::pose_estimator {
namespace {

constexpr std::string_view kDrivetrainSubsystem = "drivetrain";
constexpr double kUsPerSecond = 1e6;
constexpr double kNsPerSecond = 1e9;
constexpr double kNsPerUs = 1'000.0;

constexpr double kDefaultFutureToleranceUs = 20'000.0;
constexpr double kDefaultDrivetrainTimeoutUs = 100'000.0;
// Typical swerve wheel free speed is ~4.6 m/s; default includes >2x margin.
constexpr double kDefaultMaxOdometrySpeedMps = 10.0;
constexpr double kDefaultMaxOdometryYawRateRadps = 25.0;
constexpr double kDefaultMaxInnovationM = 3.0;
constexpr double kDefaultMaxYawInnovationRad = 0.2618;

constexpr double kDefaultKalmanStdXM = 0.1;
constexpr double kDefaultKalmanStdYM = 0.1;
constexpr double kDefaultKalmanStdYawRad = 0.1;
constexpr double kDefaultOdomStdXM = 0.01;
constexpr double kDefaultOdomStdYM = 0.01;
constexpr double kDefaultOdomStdYawRad = 0.005;
constexpr double kDefaultPriorStdXM = 1.0;
constexpr double kDefaultPriorStdYM = 1.0;
constexpr double kDefaultPriorStdYawRad = 0.5;
constexpr double kDefaultKeyframeMinDtUs = 20'000.0;
constexpr double kDefaultOutlierRecoveryWindowUs = 500'000.0;
constexpr double kDefaultOutlierRecoveryMaxSpreadM = 0.35;
constexpr double kDefaultOutlierRecoveryMaxYawSpreadRad = 0.25;
constexpr std::int64_t kDefaultOutlierRecoveryMinTags = 2;

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("pose_estimator: " + std::string(key) +
                                " must be positive and finite");
  }
  return value;
}

double NonNegativeParam(const talos::Node& node, std::string_view key,
                        double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument("pose_estimator: " + std::string(key) +
                                " must be non-negative and finite");
  }
  return value;
}

double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("pose_estimator: " + std::string(key) +
                                " must be finite");
  }
  return value;
}

ModuleOffsets ReadModuleOffsets(const talos::Node& node) {
  ModuleOffsets offsets{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const std::string prefix = "geometry.modules[" + std::to_string(i) + "]";
    const double x_m =
        node.param_of<double>(kDrivetrainSubsystem, prefix + ".x_m");
    const double y_m =
        node.param_of<double>(kDrivetrainSubsystem, prefix + ".y_m");
    if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
      throw std::invalid_argument("pose_estimator: drivetrain " + prefix +
                                  " offset must be finite");
    }
    offsets[i] = {x_m, y_m};
  }
  return offsets;
}

double ReadDrivetrainPeriodS(const talos::Node& node) {
  const double period_us =
      node.param_of<double>(kDrivetrainSubsystem, "period_us");
  if (!std::isfinite(period_us) || period_us <= 0.0) {
    throw std::invalid_argument(
        "pose_estimator: drivetrain period_us must be positive and finite");
  }
  return period_us / kUsPerSecond;
}

std::string ResolveCameraTopic(std::string_view entry) {
  if (entry.empty()) {
    throw std::invalid_argument(
        "pose_estimator: cameras must list non-empty camera node names or "
        "absolute topics");
  }
  if (entry.front() == '/') {
    if (const auto err = talos::introspect::naming::CheckTopicName(entry)) {
      throw std::invalid_argument(
          "pose_estimator: invalid camera topic in cameras: " + *err);
    }
    return std::string(entry);
  }
  if (entry.find('/') != std::string_view::npos) {
    throw std::invalid_argument(
        "pose_estimator: cameras entry '" + std::string(entry) +
        "' must not contain '/'; prefix absolute topics with '/'");
  }
  return "/" + std::string(entry) + "/state";
}

AdaptiveOdometryConfig ReadAdaptiveOdometryConfig(const talos::Node& node) {
  AdaptiveOdometryConfig defaults{};
  AdaptiveOdometryConfig cfg{};
  cfg.enabled = node.param<bool>("adaptive_odometry.enabled", defaults.enabled);
  cfg.nominal_dt_s = PositiveParam(node, "adaptive_odometry.nominal_dt_us",
                                   defaults.nominal_dt_s * kUsPerSecond) /
                     kUsPerSecond;
  cfg.stationary_xy_std_m =
      NonNegativeParam(node, "adaptive_odometry.stationary_xy_std_m",
                       defaults.stationary_xy_std_m);
  cfg.distance_noise_fraction =
      NonNegativeParam(node, "adaptive_odometry.distance_noise_fraction",
                       defaults.distance_noise_fraction);
  cfg.rotation_to_xy_noise_m_per_rad =
      NonNegativeParam(node, "adaptive_odometry.rotation_to_xy_noise_m_per_rad",
                       defaults.rotation_to_xy_noise_m_per_rad);
  cfg.slip_kinematic_gain =
      NonNegativeParam(node, "adaptive_odometry.slip_kinematic_gain",
                       defaults.slip_kinematic_gain);
  cfg.slip_yaw_gain_m_per_rad =
      NonNegativeParam(node, "adaptive_odometry.slip_yaw_gain_m_per_rad",
                       defaults.slip_yaw_gain_m_per_rad);
  cfg.slip_accel_threshold_mps2 =
      NonNegativeParam(node, "adaptive_odometry.slip_accel_threshold_mps2",
                       defaults.slip_accel_threshold_mps2);
  cfg.slip_accel_gain_s = NonNegativeParam(
      node, "adaptive_odometry.slip_accel_gain_s", defaults.slip_accel_gain_s);
  cfg.max_xy_std_m = PositiveParam(node, "adaptive_odometry.max_xy_std_m",
                                   defaults.max_xy_std_m);
  cfg.theta_base_std_rad =
      NonNegativeParam(node, "adaptive_odometry.theta_base_std_rad",
                       defaults.theta_base_std_rad);
  cfg.theta_rate_noise_fraction =
      NonNegativeParam(node, "adaptive_odometry.theta_rate_noise_fraction",
                       defaults.theta_rate_noise_fraction);
  cfg.max_theta_std_rad = PositiveParam(
      node, "adaptive_odometry.max_theta_std_rad", defaults.max_theta_std_rad);
  ValidateAdaptiveOdometryConfig(cfg);
  return cfg;
}

VisionRobustConfig ReadVisionRobustConfig(const talos::Node& node) {
  VisionRobustConfig defaults{};
  VisionRobustConfig cfg{};
  cfg.untrusted_yaw_std_rad =
      PositiveParam(node, "vision_robustness.untrusted_yaw_std_rad",
                    defaults.untrusted_yaw_std_rad);
  cfg.use_robust_vision = node.param<bool>(
      "vision_robustness.use_robust_vision", defaults.use_robust_vision);
  cfg.huber_k =
      PositiveParam(node, "vision_robustness.huber_k", defaults.huber_k);
  cfg.max_mahalanobis_sq =
      NonNegativeParam(node, "vision_robustness.max_mahalanobis_sq",
                       defaults.max_mahalanobis_sq);
  ValidateVisionRobustConfig(cfg);
  return cfg;
}

OutlierRecoveryConfig ReadOutlierRecoveryConfig(const talos::Node& node) {
  OutlierRecoveryConfig cfg{};
  const std::int64_t raw_count =
      node.param<std::int64_t>("vision_robustness.outlier_recovery_count", 0);
  if (raw_count < 0 ||
      raw_count > static_cast<std::int64_t>(kMaxOutlierRecoveryCount)) {
    throw std::invalid_argument(
        "pose_estimator: vision_robustness.outlier_recovery_count must be in "
        "[0, 16]");
  }
  cfg.count = static_cast<std::size_t>(raw_count);
  cfg.window_s =
      PositiveParam(node, "vision_robustness.outlier_recovery_window_us",
                    kDefaultOutlierRecoveryWindowUs) /
      kUsPerSecond;
  cfg.max_spread_m =
      PositiveParam(node, "vision_robustness.outlier_recovery_max_spread_m",
                    kDefaultOutlierRecoveryMaxSpreadM);
  cfg.max_yaw_spread_rad = PositiveParam(
      node, "vision_robustness.outlier_recovery_max_yaw_spread_rad",
      kDefaultOutlierRecoveryMaxYawSpreadRad);
  const std::int64_t raw_tags =
      node.param<std::int64_t>("vision_robustness.outlier_recovery_min_tags",
                               kDefaultOutlierRecoveryMinTags);
  if (raw_tags < 1) {
    throw std::invalid_argument(
        "pose_estimator: vision_robustness.outlier_recovery_min_tags must be "
        ">= 1");
  }
  cfg.min_tags = static_cast<std::uint32_t>(raw_tags);
  return cfg;
}

}  // namespace

ParsedPoseEstimatorConfig ParsePoseEstimatorConfig(talos::Node& node) {
  ParsedPoseEstimatorConfig out{};
  const ModuleOffsets module_offsets = ReadModuleOffsets(node);
  const double max_age_us =
      node.param<double>("max_observation_age_us", kMaxObservationAgeLimitUs);
  if (!std::isfinite(max_age_us) || max_age_us <= 0.0 ||
      max_age_us > kMaxObservationAgeLimitUs) {
    throw std::invalid_argument(
        "pose_estimator: max_observation_age_us must be in (0, 1500000]");
  }
  out.max_age_s = max_age_us / kUsPerSecond;
  out.future_tolerance_s =
      PositiveParam(node, "observation_future_tolerance_us",
                    kDefaultFutureToleranceUs) /
      kUsPerSecond;
  const double drivetrain_timeout_us =
      PositiveParam(node, "drivetrain_timeout_us", kDefaultDrivetrainTimeoutUs);
  out.drivetrain_timeout_ns =
      static_cast<std::int64_t>(std::llround(drivetrain_timeout_us * kNsPerUs));
  out.max_odometry_speed_mps = PositiveParam(node, "max_odometry_speed_mps",
                                             kDefaultMaxOdometrySpeedMps);
  out.max_odometry_yaw_rate_radps = PositiveParam(
      node, "max_odometry_yaw_rate_radps", kDefaultMaxOdometryYawRateRadps);

  const std::optional<talos::config::FieldConfig> field = node.field();
  if (!field.has_value() || !std::isfinite(field->length_m) ||
      !std::isfinite(field->width_m) || field->length_m <= 0.0 ||
      field->width_m <= 0.0) {
    throw std::invalid_argument(
        "pose_estimator: [field] length_m and width_m are required in "
        "robot.toml");
  }
  out.field_length_m = field->length_m;
  out.field_width_m = field->width_m;

  out.max_innovation_m =
      PositiveParam(node, "max_innovation_m", kDefaultMaxInnovationM);
  out.max_yaw_innovation_rad = PositiveParam(node, "max_yaw_innovation_rad",
                                             kDefaultMaxYawInnovationRad);

  const double init_x_m = FiniteParam(node, "initial_x_m", 0.0);
  const double init_y_m = FiniteParam(node, "initial_y_m", 0.0);
  const double init_yaw_rad = FiniteParam(node, "initial_yaw_rad", 0.0);
  const SE2d initial_pose(WrapAngleRad(init_yaw_rad), {init_x_m, init_y_m});

  const std::string flip = node.param<std::string>("alliance_flip", "rotate");
  if (flip == "rotate") {
    out.alliance_flip = AllianceFlip::kRotate;
  } else if (flip == "mirror") {
    out.alliance_flip = AllianceFlip::kMirror;
  } else {
    throw std::invalid_argument(
        "pose_estimator: alliance_flip must be \"rotate\" or \"mirror\", got " +
        flip);
  }

  // Read and validate every backend and robustness table so switching backends
  // never leaves undeclared keys in --describe.
  const std::string backend = node.param<std::string>("backend", "ekf");
  const double kalman_std_x =
      PositiveParam(node, "kalman.state_std_x_m", kDefaultKalmanStdXM);
  const double kalman_std_y =
      PositiveParam(node, "kalman.state_std_y_m", kDefaultKalmanStdYM);
  const double kalman_std_yaw =
      PositiveParam(node, "kalman.state_std_yaw_rad", kDefaultKalmanStdYawRad);
  const double odom_std_x =
      PositiveParam(node, "factor_graph.odometry_std_x_m", kDefaultOdomStdXM);
  const double odom_std_y =
      PositiveParam(node, "factor_graph.odometry_std_y_m", kDefaultOdomStdYM);
  const double odom_std_yaw = PositiveParam(
      node, "factor_graph.odometry_std_yaw_rad", kDefaultOdomStdYawRad);
  const double prior_std_x =
      PositiveParam(node, "factor_graph.prior_std_x_m", kDefaultPriorStdXM);
  const double prior_std_y =
      PositiveParam(node, "factor_graph.prior_std_y_m", kDefaultPriorStdYM);
  const double prior_std_yaw = PositiveParam(
      node, "factor_graph.prior_std_yaw_rad", kDefaultPriorStdYawRad);
  const double keyframe_min_dt_s =
      PositiveParam(node, "factor_graph.keyframe_min_dt_us",
                    kDefaultKeyframeMinDtUs) /
      kUsPerSecond;
  const AdaptiveOdometryConfig adaptive_cfg = ReadAdaptiveOdometryConfig(node);
  const VisionRobustConfig vision_cfg = ReadVisionRobustConfig(node);
  out.outlier_recovery = ReadOutlierRecoveryConfig(node);
  out.untrusted_yaw_std_rad = vision_cfg.untrusted_yaw_std_rad;

  const double drivetrain_period_s = ReadDrivetrainPeriodS(node);
  if (backend == "ekf" || backend == "kalman") {
    out.backend_kind = BackendKind::kEkf;
  } else if (backend == "factor_graph") {
    out.backend_kind = BackendKind::kFactorGraph;
  } else {
    throw std::invalid_argument(
        "pose_estimator: backend must be \"ekf\", \"kalman\", or "
        "\"factor_graph\", got " +
        backend);
  }

  out.update_period_ns = node.period().count();
  const double update_period_s =
      static_cast<double>(out.update_period_ns) / kNsPerSecond;
  const bool use_kalman_std = (backend == "kalman");
  out.ekf_cfg = Se2EkfConfig{
      .module_offsets = module_offsets,
      .update_period_s = update_period_s,
      .min_step_s = drivetrain_period_s,
      .max_lag_s = out.max_age_s,
      .initial_pose = initial_pose,
      .odometry_std_x_m = use_kalman_std ? kalman_std_x : odom_std_x,
      .odometry_std_y_m = use_kalman_std ? kalman_std_y : odom_std_y,
      .odometry_std_yaw_rad = use_kalman_std ? kalman_std_yaw : odom_std_yaw,
      .prior_std_x_m = prior_std_x,
      .prior_std_y_m = prior_std_y,
      .prior_std_yaw_rad = prior_std_yaw,
      .adaptive_odometry = adaptive_cfg,
      .vision = vision_cfg,
  };
  out.fg_cfg = Se2FactorGraphConfig{
      .module_offsets = module_offsets,
      .update_period_s = update_period_s,
      .min_step_s = drivetrain_period_s,
      .max_lag_s = out.max_age_s,
      .keyframe_min_dt_s = keyframe_min_dt_s,
      .initial_pose = initial_pose,
      .odometry_std_x_m = odom_std_x,
      .odometry_std_y_m = odom_std_y,
      .odometry_std_yaw_rad = odom_std_yaw,
      .prior_std_x_m = prior_std_x,
      .prior_std_y_m = prior_std_y,
      .prior_std_yaw_rad = prior_std_yaw,
      .adaptive_odometry = adaptive_cfg,
      .vision = vision_cfg,
  };

  const std::vector<std::string> raw_cameras =
      node.param<std::vector<std::string>>("cameras");
  out.camera_topics.reserve(raw_cameras.size());
  for (const std::string& cam : raw_cameras) {
    std::string topic = ResolveCameraTopic(cam);
    if (std::find(out.camera_topics.begin(), out.camera_topics.end(), topic) ==
        out.camera_topics.end()) {
      out.camera_topics.push_back(std::move(topic));
    }
  }
  return out;
}

}  // namespace frc::pose_estimator
