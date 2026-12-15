#include "frc/pose_estimator/ego_pose3d_node.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/geometry/so2.h"

namespace frc::pose_estimator {
namespace {

constexpr double kNsPerSecond = 1e9;
constexpr double kNsPerUs = 1'000.0;
constexpr double kMinAttitudeDtS = 1e-4;

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("ego_pose3d: " + std::string(key) +
                                " must be positive and finite");
  }
  return value;
}

std::string NonEmptyTopicParam(const talos::Node& node, std::string_view key,
                               std::string fallback) {
  std::string value = node.param<std::string>(key, std::move(fallback));
  if (value.empty() || value.front() != '/') {
    throw std::invalid_argument("ego_pose3d: " + std::string(key) +
                                " must be a non-empty absolute topic");
  }
  return value;
}

std::int64_t UsToNs(double us) noexcept {
  return static_cast<std::int64_t>(std::llround(us * kNsPerUs));
}

bool IsSampleTimeFresh(std::uint64_t sample_time_ns, std::int64_t now_ns,
                       std::int64_t timeout_ns) noexcept {
  if (now_ns < 0) return false;
  const std::uint64_t now_u = static_cast<std::uint64_t>(now_ns);
  const std::uint64_t max_future_u =
      now_u + static_cast<std::uint64_t>(kEgoPoseFutureSkewNs);
  if (sample_time_ns > max_future_u) return false;
  if (sample_time_ns > now_u) return true;
  return (now_u - sample_time_ns) <= static_cast<std::uint64_t>(timeout_ns);
}

bool IsPoseEstimateUsable(const geometry::PoseEstimate& est,
                          std::int64_t now_ns,
                          std::int64_t timeout_ns) noexcept {
  if (!est.valid()) return false;
  if (!IsSampleTimeFresh(est.sample_time_ns(), now_ns, timeout_ns)) {
    return false;
  }
  return std::isfinite(est.pose().x_m()) && std::isfinite(est.pose().y_m()) &&
         std::isfinite(est.pose().yaw_rad()) &&
         std::isfinite(est.velocity().vx_mps()) &&
         std::isfinite(est.velocity().vy_mps()) &&
         std::isfinite(est.velocity().omega_radps());
}

}  // namespace

EgoPose3dNode::EgoPose3dNode(talos::Node& node)
    : node_(node),
      pose_timeout_ns_(UsToNs(
          PositiveParam(node, "pose_timeout_us", kDefaultPose3dTimeoutUs))),
      attitude_timeout_ns_(UsToNs(PositiveParam(node, "attitude_timeout_us",
                                                kDefaultAttitudeTimeoutUs))),
      altitude_timeout_ns_(UsToNs(PositiveParam(node, "altitude_timeout_us",
                                                kDefaultAltitudeTimeoutUs))),
      max_attitude_rate_radps_(PositiveParam(node, "max_attitude_rate_radps",
                                             kDefaultMaxAttitudeRateRadps)) {
  pose_timeout_ = talos::Duration{pose_timeout_ns_};
  attitude_timeout_ = talos::Duration{attitude_timeout_ns_};
  altitude_timeout_ = talos::Duration{altitude_timeout_ns_};

  const std::string pose_topic =
      NonEmptyTopicParam(node_, "pose_topic", "/pose_estimator/state");
  const std::string attitude_topic =
      NonEmptyTopicParam(node_, "attitude_topic", "/drivetrain/state/attitude");
  const std::string altitude_topic =
      NonEmptyTopicParam(node_, "altitude_topic", "/altitude/state");

  pose_sub_ = node_.subscribe<geometry::PoseEstimate>(pose_topic);
  attitude_sub_ = node_.subscribe<world::ChassisAttitude>(
      attitude_topic, talos::SubscribeOptions{.optional = true});
  altitude_sub_ = node_.subscribe<world::ChassisAltitude>(
      altitude_topic, talos::SubscribeOptions{.optional = true});
  state_pub_ = node_.publish<world::Pose3d>("state");
}

void EgoPose3dNode::update() {
  const std::int64_t now_ns = node_.now().nanos();
  const std::uint64_t now_u =
      now_ns > 0 ? static_cast<std::uint64_t>(now_ns) : 0u;

  const bool pose_delivered =
      pose_sub_.has_value() && pose_sub_.age() <= pose_timeout_;
  if (!pose_delivered ||
      !IsPoseEstimateUsable(pose_sub_.value(), now_ns, pose_timeout_ns_)) {
    has_prev_attitude_ = false;
    state_pub_.send(world::Pose3d(now_u, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                  0.0, 0.0, 0.0, 0.0, false, false, false));
    return;
  }

  const geometry::PoseEstimate& est = pose_sub_.value();
  const double yaw_rad = talos::geometry::WrapAngle(est.pose().yaw_rad());

  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double wx_radps = 0.0;
  double wy_radps = 0.0;
  bool attitude_valid = false;
  if (attitude_sub_.has_value() && attitude_sub_.age() <= attitude_timeout_) {
    const world::ChassisAttitude& att = attitude_sub_.value();
    if (att.valid() &&
        IsSampleTimeFresh(att.sample_time_ns(), now_ns, attitude_timeout_ns_) &&
        std::isfinite(att.roll_rad()) && std::isfinite(att.pitch_rad())) {
      roll_rad = talos::geometry::WrapAngle(att.roll_rad());
      pitch_rad = talos::geometry::WrapAngle(att.pitch_rad());
      attitude_valid = true;

      if (has_prev_attitude_ && att.sample_time_ns() > prev_attitude_ns_) {
        const double dt_s =
            static_cast<double>(att.sample_time_ns() - prev_attitude_ns_) /
            kNsPerSecond;
        const double max_dt_s =
            static_cast<double>(attitude_timeout_ns_) / kNsPerSecond;
        if (dt_s >= kMinAttitudeDtS && dt_s <= max_dt_s) {
          const double raw_wx =
              talos::geometry::WrapAngle(roll_rad - prev_roll_rad_) / dt_s;
          const double raw_wy =
              talos::geometry::WrapAngle(pitch_rad - prev_pitch_rad_) / dt_s;
          if (std::isfinite(raw_wx) && std::isfinite(raw_wy)) {
            wx_radps = std::clamp(raw_wx, -max_attitude_rate_radps_,
                                  max_attitude_rate_radps_);
            wy_radps = std::clamp(raw_wy, -max_attitude_rate_radps_,
                                  max_attitude_rate_radps_);
          }
        }
      }
      if (!has_prev_attitude_ || att.sample_time_ns() > prev_attitude_ns_) {
        has_prev_attitude_ = true;
        prev_attitude_ns_ = att.sample_time_ns();
        prev_roll_rad_ = roll_rad;
        prev_pitch_rad_ = pitch_rad;
      }
    } else {
      has_prev_attitude_ = false;
    }
  } else {
    has_prev_attitude_ = false;
  }

  double z_m = 0.0;
  double vz_mps = 0.0;
  bool altitude_valid = false;
  if (altitude_sub_.has_value() && altitude_sub_.age() <= altitude_timeout_) {
    const world::ChassisAltitude& alt = altitude_sub_.value();
    if (alt.valid() &&
        IsSampleTimeFresh(alt.sample_time_ns(), now_ns, altitude_timeout_ns_) &&
        std::isfinite(alt.z_m()) && std::isfinite(alt.vz_mps())) {
      z_m = alt.z_m();
      vz_mps = alt.vz_mps();
      altitude_valid = true;
    }
  }

  state_pub_.send(world::Pose3d(
      est.sample_time_ns(), est.pose().x_m(), est.pose().y_m(), z_m, roll_rad,
      pitch_rad, yaw_rad, est.velocity().vx_mps(), est.velocity().vy_mps(),
      vz_mps, wx_radps, wy_radps, est.velocity().omega_radps(), /*valid=*/true,
      attitude_valid, altitude_valid));
}

}  // namespace frc::pose_estimator
