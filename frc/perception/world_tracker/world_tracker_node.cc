#include "frc/perception/world_tracker/world_tracker_node.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace frc::perception::world_tracker {
namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

double PositiveParam(const talos::Node& node, std::string_view key,
                     double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("world_tracker: " + std::string(key) +
                                " must be positive and finite");
  }
  return value;
}

double NonNegativeParam(const talos::Node& node, std::string_view key,
                        double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument("world_tracker: " + std::string(key) +
                                " must be finite and >= 0");
  }
  return value;
}

double FiniteParam(const talos::Node& node, std::string_view key,
                   double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("world_tracker: " + std::string(key) +
                                " must be finite");
  }
  return value;
}

std::optional<double> OptionalCamParam(const talos::Node& node,
                                       std::string_view camera_subsystem,
                                       std::string_view cam,
                                       std::string_view leaf) {
  if (!camera_subsystem.empty()) {
    const std::string key =
        "cameras." + std::string(cam) + "." + std::string(leaf);
    const double val = node.param_of<double>(camera_subsystem, key, kNan);
    if (!std::isnan(val)) {
      if (!std::isfinite(val)) {
        throw std::invalid_argument(std::string(camera_subsystem) + ": " + key +
                                    " must be finite");
      }
      return val;
    }
    return std::nullopt;
  }
  const std::string cam_key = "camera." + std::string(leaf);
  const std::string mount_key = "mount." + std::string(leaf);
  const double cam_val = node.param_of<double>(cam, cam_key, kNan);
  const double mount_val = node.param_of<double>(cam, mount_key, kNan);
  if (!std::isnan(cam_val)) {
    if (!std::isfinite(cam_val)) {
      throw std::invalid_argument(std::string(cam) + ": " + cam_key +
                                  " must be finite");
    }
    return cam_val;
  }
  if (!std::isnan(mount_val)) {
    if (!std::isfinite(mount_val)) {
      throw std::invalid_argument(std::string(cam) + ": " + mount_key +
                                  " must be finite");
    }
    return mount_val;
  }
  return std::nullopt;
}

double RequireCamParam(const talos::Node& node,
                       std::string_view camera_subsystem, std::string_view cam,
                       std::string_view leaf) {
  const std::optional<double> val =
      OptionalCamParam(node, camera_subsystem, cam, leaf);
  if (!val.has_value()) {
    if (!camera_subsystem.empty()) {
      throw std::invalid_argument(
          "[subsystems." + std::string(camera_subsystem) + ".cameras." +
          std::string(cam) + "] is missing " + std::string(leaf));
    }
    throw std::invalid_argument("[subsystems." + std::string(cam) +
                                "] is missing camera." + std::string(leaf) +
                                " (or mount." + std::string(leaf) + ")");
  }
  return *val;
}

CameraSpec ReadCameraSpec(const talos::Node& node,
                          std::string_view camera_subsystem,
                          std::string_view cam, std::uint32_t index) {
  CameraSpec spec;
  spec.name = std::string(cam);
  spec.camera_index = index;
  spec.x_m = RequireCamParam(node, camera_subsystem, cam, "x_m");
  spec.y_m = RequireCamParam(node, camera_subsystem, cam, "y_m");
  spec.z_m = RequireCamParam(node, camera_subsystem, cam, "z_m");
  spec.roll_rad = RequireCamParam(node, camera_subsystem, cam, "roll_rad");
  spec.pitch_rad = RequireCamParam(node, camera_subsystem, cam, "pitch_rad");
  spec.yaw_rad = RequireCamParam(node, camera_subsystem, cam, "yaw_rad");
  spec.width_px = OptionalCamParam(node, camera_subsystem, cam, "width");
  spec.height_px = OptionalCamParam(node, camera_subsystem, cam, "height");
  spec.fx_px = OptionalCamParam(node, camera_subsystem, cam, "fx");
  spec.fy_px = OptionalCamParam(node, camera_subsystem, cam, "fy");
  spec.hfov_rad = OptionalCamParam(node, camera_subsystem, cam, "hfov_rad");
  spec.vfov_rad = OptionalCamParam(node, camera_subsystem, cam, "vfov_rad");
  spec.cx_px = OptionalCamParam(node, camera_subsystem, cam, "cx");
  spec.cy_px = OptionalCamParam(node, camera_subsystem, cam, "cy");
  spec.max_range_m =
      OptionalCamParam(node, camera_subsystem, cam, "max_range_m")
          .value_or(kDefaultMaxRangeM);
  spec.pixel_bearing_std_rad =
      OptionalCamParam(node, camera_subsystem, cam, "pixel_bearing_std_rad")
          .value_or(kDefaultPixelBearingStdRad);
  return spec;
}

}  // namespace

WorldTrackerNode::ParsedConfig WorldTrackerNode::ParseConfig(
    talos::Node& node) {
  ParsedConfig out{};

  const std::string camera_subsystem =
      node.param<std::string>("camera_subsystem", "");
  const std::vector<std::string> raw_cameras =
      node.param<std::vector<std::string>>("cameras");
  if (raw_cameras.empty() || raw_cameras.size() > kMaxTrackerCameras) {
    throw std::invalid_argument(
        "world_tracker: cameras must list between 1 and 8 camera names");
  }

  out.tracker_cfg.cameras.reserve(raw_cameras.size());
  std::vector<std::string> default_topics;
  if (!camera_subsystem.empty()) {
    default_topics.push_back("/" + camera_subsystem + "/event/detections");
  } else {
    default_topics.reserve(raw_cameras.size());
  }
  for (std::size_t i = 0; i < raw_cameras.size(); ++i) {
    const std::string& cam = raw_cameras[i];
    if (cam.empty()) {
      throw std::invalid_argument(
          "world_tracker: cameras must list non-empty camera names");
    }
    out.tracker_cfg.cameras.push_back(ReadCameraSpec(
        node, camera_subsystem, cam, static_cast<std::uint32_t>(i)));
    if (camera_subsystem.empty()) {
      default_topics.push_back("/" + cam + "/event/detections");
    }
  }

  out.ego_pose_topic =
      node.param<std::string>("ego_pose_topic", "/ego_pose3d/state");
  if (out.ego_pose_topic.empty() || out.ego_pose_topic.front() != '/') {
    throw std::invalid_argument(
        "world_tracker: ego_pose_topic must be a non-empty absolute topic");
  }

  const std::vector<std::string> raw_topics =
      node.param<std::vector<std::string>>("detection_topics", default_topics);
  if (raw_topics.empty()) {
    throw std::invalid_argument(
        "world_tracker: detection_topics must not be empty");
  }
  out.detection_topics.reserve(raw_topics.size());
  for (const std::string& topic : raw_topics) {
    if (topic.empty() || topic.front() != '/') {
      throw std::invalid_argument(
          "world_tracker: detection_topics entries must be absolute topics");
    }
    if (std::find(out.detection_topics.begin(), out.detection_topics.end(),
                  topic) == out.detection_topics.end()) {
      out.detection_topics.push_back(topic);
    }
  }

  const double param_length = node.param<double>("field_length_m", kNan);
  const double param_width = node.param<double>("field_width_m", kNan);
  const std::optional<talos::config::FieldConfig> field = node.field();
  if (!std::isnan(param_length) || !std::isnan(param_width)) {
    if (!std::isfinite(param_length) || param_length <= 0.0 ||
        !std::isfinite(param_width) || param_width <= 0.0) {
      throw std::invalid_argument(
          "world_tracker: field_length_m and field_width_m must both be "
          "positive and finite");
    }
    out.tracker_cfg.has_field_bounds = true;
    out.tracker_cfg.field_length_m = param_length;
    out.tracker_cfg.field_width_m = param_width;
  } else if (field.has_value()) {
    if (!std::isfinite(field->length_m) || field->length_m <= 0.0 ||
        !std::isfinite(field->width_m) || field->width_m <= 0.0) {
      throw std::invalid_argument(
          "world_tracker: [field] length_m and width_m must be positive and "
          "finite");
    }
    out.tracker_cfg.has_field_bounds = true;
    out.tracker_cfg.field_length_m = field->length_m;
    out.tracker_cfg.field_width_m = field->width_m;
  }

  ClassPriorConfig& priors = out.tracker_cfg.priors;
  priors.piece_radius_m =
      PositiveParam(node, "piece_radius_m", kDefaultPieceRadiusM);
  priors.piece_center_z_m =
      FiniteParam(node, "piece_center_z_m", kDefaultPieceCenterZM);
  priors.robot_radius_m =
      PositiveParam(node, "robot_radius_m", kDefaultRobotRadiusM);
  priors.robot_center_z_m =
      FiniteParam(node, "robot_center_z_m", kDefaultRobotCenterZM);
  priors.objective_radius_m =
      PositiveParam(node, "objective_radius_m", kDefaultObjectiveRadiusM);
  priors.objective_height_m =
      NonNegativeParam(node, "objective_height_m", kDefaultObjectiveHeightM);
  priors.allow_size_range_prior =
      node.param<bool>("allow_size_range_prior", false);
  priors.min_confidence_frac =
      NonNegativeParam(node, "min_confidence_frac", kDefaultMinConfidenceFrac);
  if (priors.min_confidence_frac > 1.0) {
    throw std::invalid_argument(
        "world_tracker: min_confidence_frac must be in [0, 1]");
  }
  priors.min_triangulation_angle_rad = PositiveParam(
      node, "min_triangulation_angle_rad", kDefaultMinTriangulationAngleRad);
  priors.max_triangulation_gap_m = PositiveParam(
      node, "max_triangulation_gap_m", kDefaultMaxTriangulationGapM);

  out.tracker_cfg.max_detection_age_us =
      PositiveParam(node, "max_detection_age_us", kDefaultMaxDetectionAgeUs);
  out.tracker_cfg.future_tolerance_us =
      NonNegativeParam(node, "future_tolerance_us", kDefaultFutureToleranceUs);
  out.tracker_cfg.pose_timeout_us =
      PositiveParam(node, "pose_timeout_us", kDefaultPoseTimeoutUs);
  out.tracker_cfg.vision_timeout_us =
      PositiveParam(node, "vision_timeout_us", kDefaultVisionTimeoutUs);
  out.tracker_cfg.triangulation_window_us = NonNegativeParam(
      node, "triangulation_window_us", kDefaultTriangulationWindowUs);

  const std::int64_t confirm_hits = node.param<std::int64_t>(
      "confirm_hits", static_cast<std::int64_t>(kDefaultConfirmHits));
  if (confirm_hits < 1 ||
      confirm_hits > std::numeric_limits<std::uint32_t>::max()) {
    throw std::invalid_argument("world_tracker: confirm_hits must be >= 1");
  }
  out.tracker_cfg.confirm_hits = static_cast<std::uint32_t>(confirm_hits);
  out.tracker_cfg.confirm_window_us =
      PositiveParam(node, "confirm_window_us", kDefaultConfirmWindowUs);
  out.tracker_cfg.coast_after_us =
      PositiveParam(node, "coast_after_us", kDefaultCoastAfterUs);
  out.tracker_cfg.tentative_ttl_us =
      PositiveParam(node, "tentative_ttl_us", kDefaultTentativeTtlUs);
  out.tracker_cfg.max_coast_us =
      PositiveParam(node, "max_coast_us", kDefaultMaxCoastUs);
  out.tracker_cfg.max_objective_coast_us = PositiveParam(
      node, "max_objective_coast_us", kDefaultMaxObjectiveCoastUs);

  return out;
}

WorldTrackerNode::WorldTrackerNode(talos::Node& node)
    : WorldTrackerNode(node, ParseConfig(node)) {}

WorldTrackerNode::WorldTrackerNode(talos::Node& node, ParsedConfig cfg)
    : node_(node), tracker_(cfg.tracker_cfg) {
  ego_pose_sub_ = node_.subscribe<world::Pose3d>(
      cfg.ego_pose_topic,
      [this](const world::Pose3d& pose) { tracker_.OnPose(pose, NowNs()); },
      talos::Wake::kAtDrain);

  detection_subs_.reserve(cfg.detection_topics.size());
  for (const std::string& topic : cfg.detection_topics) {
    detection_subs_.push_back(node_.subscribe<world::ObjectDetectionFrame>(
        topic,
        [this](const world::ObjectDetectionFrame& frame) {
          tracker_.OnDetectionFrame(frame, NowNs());
        },
        talos::Wake::kAtDrain, talos::SubscribeOptions{.optional = true}));
  }

  state_pub_ = node_.publish<world::WorldState>("state");
  status_pub_ = node_.publish<world::WorldTrackerStatus>("status");
}

std::uint64_t WorldTrackerNode::NowNs() const noexcept {
  const std::int64_t now_ns = node_.now().nanos();
  return now_ns > 0 ? static_cast<std::uint64_t>(now_ns) : 0u;
}

void WorldTrackerNode::update() {
  tracker_.Step(NowNs(), state_out_, status_out_);
  state_pub_.send(state_out_);
  status_pub_.send(status_out_);
}

}  // namespace frc::perception::world_tracker
