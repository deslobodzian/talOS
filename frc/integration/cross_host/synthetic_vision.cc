#include "frc/integration/cross_host/synthetic_vision.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include "drivetrain/topics.h"

namespace frc::integration::cross_host {
namespace {

constexpr double kNsPerUs = 1'000.0;
constexpr double kDefaultPoseStdM = 0.05;
constexpr double kDefaultYawStdRad = 0.03;
constexpr double kDefaultExposureLatencyUs = 10'000.0;
constexpr double kDefaultCamXM = 0.25;
constexpr double kDefaultCamYM = 0.0;
constexpr double kDefaultCamZM = 0.60;
constexpr double kDefaultCamPitchRad = 0.20;
constexpr double kDefaultCamWidthPx = 1280.0;
constexpr double kDefaultCamHeightPx = 720.0;
constexpr double kDefaultCamFocalPx = 800.0;
constexpr double kDefaultCamMaxRangeM = 10.0;
constexpr double kDefaultPieceXM = 4.84;
constexpr double kDefaultPieceYM = 4.0;
constexpr double kDefaultPieceZM = 0.075;
constexpr double kDefaultRobotXM = 5.5;
constexpr double kDefaultRobotYM = 3.5;
constexpr double kDefaultRobotZM = 0.25;
constexpr double kMinProjectionDepthM = 0.1;
constexpr float kPieceConfidenceFrac = 0.94f;
constexpr float kRobotConfidenceFrac = 0.91f;
constexpr float kPieceBboxPx = 28.0f;
constexpr float kRobotBboxPx = 68.0f;
constexpr float kRobotDepthStdM = 0.05f;
constexpr std::uint32_t kSyntheticTagCount = 2;
constexpr std::uint32_t kPieceClassId = 1;
constexpr std::uint32_t kRobotClassId = 101;

double ReadPositiveParam(const talos::Node& node, std::string_view key,
                         double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("vision: " + std::string(key) +
                                " must be positive and finite");
  }
  return value;
}

double ReadNonNegativeParam(const talos::Node& node, std::string_view key,
                            double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument("vision: " + std::string(key) +
                                " must be finite and >= 0");
  }
  return value;
}

double ReadFiniteParam(const talos::Node& node, std::string_view key,
                       double fallback) {
  const double value = node.param<double>(key, fallback);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("vision: " + std::string(key) +
                                " must be finite");
  }
  return value;
}

frc::perception::world_tracker::CameraModel LoadCameraModel(
    const talos::Node& node) {
  const std::string cam_name =
      node.param<std::string>("camera_name", "front_left");
  if (cam_name.empty()) {
    throw std::invalid_argument("vision: camera_name must not be empty");
  }
  const std::string prefix = "cameras." + cam_name + ".";
  frc::perception::world_tracker::CameraSpec spec;
  spec.name = cam_name;
  spec.camera_index = 0;
  spec.x_m = ReadFiniteParam(node, prefix + "x_m", kDefaultCamXM);
  spec.y_m = ReadFiniteParam(node, prefix + "y_m", kDefaultCamYM);
  spec.z_m = ReadFiniteParam(node, prefix + "z_m", kDefaultCamZM);
  spec.roll_rad = ReadFiniteParam(node, prefix + "roll_rad", 0.0);
  spec.pitch_rad =
      ReadFiniteParam(node, prefix + "pitch_rad", kDefaultCamPitchRad);
  spec.yaw_rad = ReadFiniteParam(node, prefix + "yaw_rad", 0.0);
  spec.width_px = ReadPositiveParam(node, prefix + "width", kDefaultCamWidthPx);
  spec.height_px =
      ReadPositiveParam(node, prefix + "height", kDefaultCamHeightPx);
  spec.fx_px = ReadPositiveParam(node, prefix + "fx", kDefaultCamFocalPx);
  spec.fy_px = ReadPositiveParam(node, prefix + "fy", kDefaultCamFocalPx);
  spec.max_range_m =
      ReadPositiveParam(node, prefix + "max_range_m", kDefaultCamMaxRangeM);
  return frc::perception::world_tracker::CameraModel::FromSpec(spec);
}

bool IsPose3dUsable(const world::Pose3d& pose) noexcept {
  return pose.valid() && std::isfinite(pose.x_m()) &&
         std::isfinite(pose.y_m()) && std::isfinite(pose.z_m()) &&
         std::isfinite(pose.roll_rad()) && std::isfinite(pose.pitch_rad()) &&
         std::isfinite(pose.yaw_rad());
}

bool IsDrivetrainFinite(const drivetrain::DrivetrainState& drive) noexcept {
  return std::isfinite(drive.vx_mps()) && std::isfinite(drive.vy_mps()) &&
         std::isfinite(drive.omega_radps()) && std::isfinite(drive.yaw_rad());
}

}  // namespace

SyntheticVisionNode::SyntheticVisionNode(talos::Node& node)
    : node_(node),
      camera_(LoadCameraModel(node)),
      pose_std_m_(ReadPositiveParam(node, "pose_std_m", kDefaultPoseStdM)),
      yaw_std_rad_(ReadPositiveParam(node, "yaw_std_rad", kDefaultYawStdRad)),
      exposure_latency_ns_(static_cast<std::uint64_t>(
          std::llround(ReadNonNegativeParam(node, "exposure_latency_us",
                                            kDefaultExposureLatencyUs) *
                       kNsPerUs))),
      target_piece_field_(
          ReadFiniteParam(node, "target_piece_x_m", kDefaultPieceXM),
          ReadFiniteParam(node, "target_piece_y_m", kDefaultPieceYM),
          ReadFiniteParam(node, "target_piece_z_m", kDefaultPieceZM)),
      target_robot_field_(
          ReadFiniteParam(node, "target_robot_x_m", kDefaultRobotXM),
          ReadFiniteParam(node, "target_robot_y_m", kDefaultRobotYM),
          ReadFiniteParam(node, "target_robot_z_m", kDefaultRobotZM)),
      ego_pose_sub_(node_.subscribe<world::Pose3d>("/ego_pose3d/state")),
      drive_sub_(node_.subscribe<drivetrain::DrivetrainState>(
          drivetrain::topics::kState)),
      state_pub_(node_.publish<geometry::PoseObservation>("state")),
      detections_pub_(
          node_.publish<world::ObjectDetectionFrame>("event/detections")) {}

SyntheticVisionNode::ProjectedPixel SyntheticVisionNode::ProjectPoint(
    const Eigen::Matrix3d& r_fr, const Eigen::Vector3d& t_fr,
    const Eigen::Vector3d& p_field) const noexcept {
  const Eigen::Vector3d p_robot = r_fr.transpose() * (p_field - t_fr);
  const Eigen::Vector3d p_cam = camera_.mount_rotation().transpose() *
                                (p_robot - camera_.mount_translation());
  if (!p_cam.allFinite() || p_cam.x() <= kMinProjectionDepthM) {
    return {};
  }
  const double range_m = p_cam.norm();
  if (!std::isfinite(range_m) || range_m > camera_.max_range_m()) {
    return {};
  }
  const double u_px =
      camera_.cx_px() - camera_.fx_px() * (p_cam.y() / p_cam.x());
  const double v_px =
      camera_.cy_px() - camera_.fy_px() * (p_cam.z() / p_cam.x());
  if (!std::isfinite(u_px) || !std::isfinite(v_px) || u_px < 0.0 ||
      u_px >= camera_.width_px() || v_px < 0.0 || v_px >= camera_.height_px()) {
    return {};
  }
  return ProjectedPixel{
      .u_px = static_cast<float>(u_px),
      .v_px = static_cast<float>(v_px),
      .range_m = static_cast<float>(range_m),
      .in_view = true,
  };
}

void SyntheticVisionNode::update() {
  const std::int64_t raw_now_ns = node_.now().nanos();
  const std::uint64_t now_ns =
      raw_now_ns > 0 ? static_cast<std::uint64_t>(raw_now_ns) : 1u;
  const std::uint64_t sample_time_ns =
      now_ns > exposure_latency_ns_
          ? std::max<std::uint64_t>(1u, now_ns - exposure_latency_ns_)
          : 1u;

  if (drive_sub_.has_value()) {
    static_cast<void>(IsDrivetrainFinite(drive_sub_.value()));
  }

  world::ObjectDetectionFrame det_frame{};
  det_frame.mutate_sample_time_ns(sample_time_ns);
  det_frame.mutate_camera_id(camera_.camera_id());
  det_frame.mutate_sequence_count(++det_sequence_);

  if (!ego_pose_sub_.has_value() || !IsPose3dUsable(ego_pose_sub_.value())) {
    state_pub_.send(geometry::PoseObservation{
        sample_time_ns, geometry::Pose2d{0.0, 0.0, 0.0}, pose_std_m_,
        pose_std_m_, yaw_std_rad_, 0u, false});
    ++obs_count_;
    det_frame.mutate_detection_count(0u);
    det_frame.mutate_valid(false);
    detections_pub_.send(det_frame);
    return;
  }

  const world::Pose3d& ego = ego_pose_sub_.value();
  if (ego.sample_time_ns() > 0) {
    if (first_pose_ns_ == 0) {
      first_pose_ns_ = ego.sample_time_ns();
    } else if (ego.sample_time_ns() > first_pose_ns_) {
      has_second_pose_ = true;
    }
  }

  state_pub_.send(geometry::PoseObservation{
      sample_time_ns, geometry::Pose2d{ego.x_m(), ego.y_m(), ego.yaw_rad()},
      pose_std_m_, pose_std_m_, yaw_std_rad_, kSyntheticTagCount, true});
  ++obs_count_;

  Eigen::Matrix3d r_fr = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_fr = Eigen::Vector3d::Zero();
  if (!has_second_pose_ || sample_time_ns < first_pose_ns_ ||
      !frc::perception::world_tracker::ExtractRobotTransform(ego, r_fr, t_fr)) {
    det_frame.mutate_detection_count(0u);
    det_frame.mutate_valid(false);
    detections_pub_.send(det_frame);
    return;
  }

  std::uint32_t count = 0;
  auto* arr = det_frame.mutable_detections();

  const ProjectedPixel piece = ProjectPoint(r_fr, t_fr, target_piece_field_);
  if (piece.in_view) {
    arr->Mutate(count++,
                world::ObjectDetection(
                    kPieceConfidenceFrac, piece.u_px, piece.v_px, kPieceBboxPx,
                    kPieceBboxPx, 0.0f, 0.0f, 0.0f, 0.0f, kPieceClassId,
                    world::ObjectClass::GamePiece, false, false, true));
  }

  const ProjectedPixel robot = ProjectPoint(r_fr, t_fr, target_robot_field_);
  if (robot.in_view) {
    arr->Mutate(count++, world::ObjectDetection(
                             kRobotConfidenceFrac, robot.u_px, robot.v_px,
                             kRobotBboxPx, kRobotBboxPx, 0.0f, 0.0f,
                             robot.range_m, kRobotDepthStdM, kRobotClassId,
                             world::ObjectClass::RobotBlue, true, false, true));
  }

  det_frame.mutate_detection_count(count);
  det_frame.mutate_valid(count > 0);
  detections_pub_.send(det_frame);
}

}  // namespace frc::integration::cross_host
