#pragma once

// Camera extrinsics, pinhole intrinsics, ray un-tilting, monocular depth,
// floor-plane intersection, size-prior range, and two-ray triangulation
// (//frc/perception/world_tracker:camera_model).
//
// Coordinate conventions:
// - Field frame: origin at the field centre (+X toward the blue
//   wall, +Y left, +Z up).
// - Robot frame: +X forward, +Y left, +Z up; intrinsic Z-Y'-X'' (yaw, pitch,
//   roll) Euler angles.
// - Camera optical frame: +X forward, +Y left, +Z up.
// - Image pixels: top-left (0, 0), +u right, +v down.

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "world/world_generated.h"

namespace frc::perception::world_tracker {

inline constexpr std::size_t kMaxTrackerCameras = 8;
inline constexpr std::uint32_t kCameraIdFnvOffsetBasis = 2166136261u;
inline constexpr std::uint32_t kCameraIdFnvPrime = 16777619u;

inline constexpr double kDefaultCamWidthPx = 1280.0;
inline constexpr double kDefaultCamHeightPx = 720.0;
inline constexpr double kDefaultMaxRangeM = 8.0;
inline constexpr double kDefaultPixelBearingStdRad = 0.01;
inline constexpr double kMinDepthM = 0.05;
inline constexpr double kMinDepthStdM = 1e-4;
inline constexpr double kMinDownwardRayZ = 0.02;
inline constexpr double kMinBboxHeightPx = 4.0;
inline constexpr double kPixelBoundsMarginPx = 32.0;

inline constexpr double kDefaultPieceRadiusM = 0.075;
inline constexpr double kDefaultPieceCenterZM = 0.075;
inline constexpr double kDefaultRobotRadiusM = 0.45;
inline constexpr double kDefaultRobotCenterZM = 0.25;
inline constexpr double kDefaultObjectiveRadiusM = 0.35;
inline constexpr double kDefaultObjectiveHeightM = 0.0;
inline constexpr double kDefaultMinConfidenceFrac = 0.35;
inline constexpr double kDefaultMinTriangulationAngleRad = 0.087;
inline constexpr double kDefaultMaxTriangulationGapM = 0.35;

// Deterministic FNV-1a 32-bit camera ID matching sim_vision_id.h.
constexpr std::uint32_t CameraIdFromName(std::string_view name) noexcept {
  std::uint32_t hash = kCameraIdFnvOffsetBasis;
  for (const unsigned char c : name) {
    hash ^= c;
    hash *= kCameraIdFnvPrime;
  }
  return hash;
}

struct CameraSpec {
  std::string name;
  std::uint32_t camera_index{0};
  double x_m{0.0};
  double y_m{0.0};
  double z_m{0.0};
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double yaw_rad{0.0};
  std::optional<double> width_px;
  std::optional<double> height_px;
  std::optional<double> fx_px;
  std::optional<double> fy_px;
  std::optional<double> hfov_rad;
  std::optional<double> vfov_rad;
  std::optional<double> cx_px;
  std::optional<double> cy_px;
  double max_range_m{kDefaultMaxRangeM};
  double pixel_bearing_std_rad{kDefaultPixelBearingStdRad};
};

struct ClassPriorConfig {
  double piece_radius_m{kDefaultPieceRadiusM};
  double piece_center_z_m{kDefaultPieceCenterZM};
  double robot_radius_m{kDefaultRobotRadiusM};
  double robot_center_z_m{kDefaultRobotCenterZM};
  double objective_radius_m{kDefaultObjectiveRadiusM};
  double objective_height_m{kDefaultObjectiveHeightM};
  bool allow_size_range_prior{false};
  double min_confidence_frac{kDefaultMinConfidenceFrac};
  double min_triangulation_angle_rad{kDefaultMinTriangulationAngleRad};
  double max_triangulation_gap_m{kDefaultMaxTriangulationGapM};
};

struct FieldRay {
  std::uint64_t sample_time_ns{0};
  std::uint32_t camera_index{0};
  std::uint32_t class_id{0};
  world::ObjectClass object_class{world::ObjectClass::Unknown};
  float confidence_frac{0.0f};
  float bbox_height_px{0.0f};
  Eigen::Vector3d origin_field{Eigen::Vector3d::Zero()};
  Eigen::Vector3d dir_field{Eigen::Vector3d::UnitX()};
  bool consumed{false};
};

struct Measurement3d {
  std::uint64_t sample_time_ns{0};
  std::uint32_t class_id{0};
  std::uint32_t source_mask{0};
  world::ObjectClass object_class{world::ObjectClass::Unknown};
  world::DepthSource depth_source{world::DepthSource::None};
  float confidence_frac{0.0f};
  float radius_m{0.0f};
  Eigen::Vector3d p_field{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_field{Eigen::Matrix3d::Identity()};
};

// Intrinsic Z-Y'-X'' Euler rotation matrix (Rz(yaw) * Ry(pitch) * Rx(roll)).
Eigen::Matrix3d RotationFromRpy(double roll_rad, double pitch_rad,
                                double yaw_rad) noexcept;

// Extracts field-to-robot rotation and translation from a valid Pose3d,
// zeroing roll/pitch when !attitude_valid and z when !altitude_valid.
bool ExtractRobotTransform(const world::Pose3d& pose,
                           Eigen::Matrix3d& r_field_robot,
                           Eigen::Vector3d& t_field_robot) noexcept;

// Builds a symmetric positive-definite 3x3 covariance matrix in the field
// frame aligned with the camera ray direction `dir_field`.
Eigen::Matrix3d BuildAnisotropicCovariance(const Eigen::Vector3d& dir_field,
                                           double range_m, double radial_std_m,
                                           double bearing_std_rad) noexcept;

// Validates ClassPriorConfig fields, throwing std::invalid_argument on error.
void ValidateClassPriors(const ClassPriorConfig& priors);

// Returns nominal object radius for `object_class`.
float NominalRadiusForClass(world::ObjectClass object_class,
                            const ClassPriorConfig& priors) noexcept;

class CameraModel {
 public:
  static CameraModel FromSpec(const CameraSpec& spec);

  const std::string& name() const noexcept { return name_; }
  std::uint32_t camera_id() const noexcept { return camera_id_; }
  std::uint32_t camera_index() const noexcept { return camera_index_; }
  double width_px() const noexcept { return width_px_; }
  double height_px() const noexcept { return height_px_; }
  double fx_px() const noexcept { return fx_px_; }
  double fy_px() const noexcept { return fy_px_; }
  double cx_px() const noexcept { return cx_px_; }
  double cy_px() const noexcept { return cy_px_; }
  double max_range_m() const noexcept { return max_range_m_; }
  double pixel_bearing_std_rad() const noexcept {
    return pixel_bearing_std_rad_;
  }
  const Eigen::Vector3d& mount_translation() const noexcept {
    return t_robot_cam_;
  }
  const Eigen::Matrix3d& mount_rotation() const noexcept {
    return r_robot_cam_;
  }

  // Validates `det`, constructs its optical ray, and transforms it into the
  // field frame using `robot_pose`.
  bool DetectionToFieldRay(const world::Pose3d& robot_pose,
                           const world::ObjectDetection& det,
                           double min_confidence_frac,
                           FieldRay& out) const noexcept;

  // Priority 1: monocular/direct depth along `ray` when `det.has_depth()`.
  // Sets `bad_depth_rejected = true` if `has_depth` is true but depth/std is
  // non-finite, out of range, or non-positive.
  bool TryMonocularDepth(const FieldRay& ray, const world::ObjectDetection& det,
                         const ClassPriorConfig& priors, Measurement3d& out,
                         bool& bad_depth_rejected) const noexcept;

  // Priority 3: floor-plane ray intersection (or optional object-height size
  // prior when floor intersection is unavailable and `allow_size_range_prior`
  // is enabled).
  bool TryGeometryPrior(const FieldRay& ray, const ClassPriorConfig& priors,
                        Measurement3d& out) const noexcept;

 private:
  CameraModel() = default;

  std::string name_;
  std::uint32_t camera_id_{0};
  std::uint32_t camera_index_{0};
  Eigen::Vector3d t_robot_cam_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d r_robot_cam_{Eigen::Matrix3d::Identity()};
  double width_px_{kDefaultCamWidthPx};
  double height_px_{kDefaultCamHeightPx};
  double fx_px_{0.0};
  double fy_px_{0.0};
  double cx_px_{0.0};
  double cy_px_{0.0};
  double max_range_m_{kDefaultMaxRangeM};
  double pixel_bearing_std_rad_{kDefaultPixelBearingStdRad};
};

// Priority 2: triangulates a pair of un-anchored rays from distinct cameras.
bool TriangulateRays(const FieldRay& ray_a, const CameraModel& cam_a,
                     const FieldRay& ray_b, const CameraModel& cam_b,
                     const ClassPriorConfig& priors, Measurement3d& out,
                     double& gap_m_out) noexcept;

}  // namespace frc::perception::world_tracker
