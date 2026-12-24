#include "frc/perception/world_tracker/camera_model.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace frc::perception::world_tracker {
namespace {

constexpr double kHalfFactor = 0.5;
constexpr double kTwoFactor = 2.0;
constexpr double kDiameterPerRadius = 2.0;
constexpr double kMinLateralStdM = 1e-3;
constexpr double kMinFloorRangeStdM = 0.03;
constexpr double kMaxFloorRangeStdM = 2.5;
constexpr double kMinTriangulationStdM = 0.02;
constexpr double kMinSizePriorStdM = 0.10;
constexpr double kSizePriorRelStd = 0.25;
constexpr double kCrossProductAxisSwitchZ = 0.9;

void RequireFinitePositive(double value, std::string_view context,
                           std::string_view key) {
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(context) + ": " + std::string(key) +
                                " must be positive and finite");
  }
}

void RequireFiniteNonNegative(double value, std::string_view context,
                              std::string_view key) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(context) + ": " + std::string(key) +
                                " must be finite and >= 0");
  }
}

bool IsValidObjectClass(world::ObjectClass cls) noexcept {
  return cls == world::ObjectClass::GamePiece ||
         cls == world::ObjectClass::RobotBlue ||
         cls == world::ObjectClass::RobotRed ||
         cls == world::ObjectClass::FieldObjective;
}

double ResolveDimensionFromFov(std::optional<double> dim_opt,
                               std::optional<double> f_opt,
                               std::optional<double> fov_opt,
                               double default_dim, std::string_view cam,
                               std::string_view dim_key) {
  if (dim_opt.has_value()) {
    RequireFinitePositive(*dim_opt, cam, dim_key);
    return *dim_opt;
  }
  if (fov_opt.has_value() && !f_opt.has_value()) {
    return default_dim;
  }
  throw std::invalid_argument(std::string(cam) + ": missing " +
                              std::string(dim_key));
}

double ResolveFocalLength(std::optional<double> f_opt,
                          std::optional<double> fov_opt, double dim_px,
                          std::string_view cam, std::string_view f_key,
                          std::string_view fov_key) {
  if (fov_opt.has_value()) {
    if (!std::isfinite(*fov_opt) || *fov_opt <= 0.0 ||
        *fov_opt >= std::numbers::pi) {
      throw std::invalid_argument(std::string(cam) + ": " +
                                  std::string(fov_key) + " must be in (0, pi)");
    }
  }
  if (f_opt.has_value()) {
    RequireFinitePositive(*f_opt, cam, f_key);
    return *f_opt;
  }
  if (fov_opt.has_value()) {
    return dim_px / (kTwoFactor * std::tan(kHalfFactor * *fov_opt));
  }
  throw std::invalid_argument(std::string(cam) + ": missing " +
                              std::string(f_key) + " or " +
                              std::string(fov_key));
}

}  // namespace

Eigen::Matrix3d RotationFromRpy(double roll_rad, double pitch_rad,
                                double yaw_rad) noexcept {
  const double cr = std::cos(roll_rad);
  const double sr = std::sin(roll_rad);
  const double cp = std::cos(pitch_rad);
  const double sp = std::sin(pitch_rad);
  const double cy = std::cos(yaw_rad);
  const double sy = std::sin(yaw_rad);

  Eigen::Matrix3d r;
  r(0, 0) = cy * cp;
  r(0, 1) = cy * sp * sr - sy * cr;
  r(0, 2) = cy * sp * cr + sy * sr;
  r(1, 0) = sy * cp;
  r(1, 1) = sy * sp * sr + cy * cr;
  r(1, 2) = sy * sp * cr - cy * sr;
  r(2, 0) = -sp;
  r(2, 1) = cp * sr;
  r(2, 2) = cp * cr;
  return r;
}

bool ExtractRobotTransform(const world::Pose3d& pose,
                           Eigen::Matrix3d& r_field_robot,
                           Eigen::Vector3d& t_field_robot) noexcept {
  if (!pose.valid()) return false;
  if (!std::isfinite(pose.x_m()) || !std::isfinite(pose.y_m()) ||
      !std::isfinite(pose.z_m()) || !std::isfinite(pose.roll_rad()) ||
      !std::isfinite(pose.pitch_rad()) || !std::isfinite(pose.yaw_rad())) {
    return false;
  }
  const double z_m = pose.altitude_valid() ? pose.z_m() : 0.0;
  const double roll_rad = pose.attitude_valid() ? pose.roll_rad() : 0.0;
  const double pitch_rad = pose.attitude_valid() ? pose.pitch_rad() : 0.0;
  t_field_robot = Eigen::Vector3d(pose.x_m(), pose.y_m(), z_m);
  r_field_robot = RotationFromRpy(roll_rad, pitch_rad, pose.yaw_rad());
  return t_field_robot.allFinite() && r_field_robot.allFinite();
}

Eigen::Matrix3d BuildAnisotropicCovariance(const Eigen::Vector3d& dir_field,
                                           double range_m, double radial_std_m,
                                           double bearing_std_rad) noexcept {
  const double dir_norm = dir_field.norm();
  const Eigen::Vector3d u = (dir_norm > 0.0 && std::isfinite(dir_norm))
                                ? (dir_field / dir_norm).eval()
                                : Eigen::Vector3d::UnitX();
  const Eigen::Vector3d ref = (std::abs(u.z()) < kCrossProductAxisSwitchZ)
                                  ? Eigen::Vector3d::UnitZ()
                                  : Eigen::Vector3d::UnitX();
  const Eigen::Vector3d v = u.cross(ref).normalized();
  const Eigen::Vector3d w = u.cross(v).normalized();

  const double sigma_r = std::max(kMinDepthStdM, radial_std_m);
  const double sigma_lat = std::max(kMinLateralStdM, range_m * bearing_std_rad);
  const double var_r = sigma_r * sigma_r;
  const double var_lat = sigma_lat * sigma_lat;

  Eigen::Matrix3d cov = var_r * (u * u.transpose()) +
                        var_lat * (v * v.transpose() + w * w.transpose());
  cov = kHalfFactor * (cov + cov.transpose());
  return cov;
}

void ValidateClassPriors(const ClassPriorConfig& priors) {
  RequireFinitePositive(priors.piece_radius_m, "world_tracker",
                        "piece_radius_m");
  if (!std::isfinite(priors.piece_center_z_m)) {
    throw std::invalid_argument(
        "world_tracker: piece_center_z_m must be finite");
  }
  RequireFinitePositive(priors.robot_radius_m, "world_tracker",
                        "robot_radius_m");
  if (!std::isfinite(priors.robot_center_z_m)) {
    throw std::invalid_argument(
        "world_tracker: robot_center_z_m must be finite");
  }
  RequireFinitePositive(priors.objective_radius_m, "world_tracker",
                        "objective_radius_m");
  RequireFiniteNonNegative(priors.objective_height_m, "world_tracker",
                           "objective_height_m");
  if (!std::isfinite(priors.min_confidence_frac) ||
      priors.min_confidence_frac < 0.0 || priors.min_confidence_frac > 1.0) {
    throw std::invalid_argument(
        "world_tracker: min_confidence_frac must be in [0, 1]");
  }
  if (!std::isfinite(priors.min_triangulation_angle_rad) ||
      priors.min_triangulation_angle_rad <= 0.0 ||
      priors.min_triangulation_angle_rad >= std::numbers::pi) {
    throw std::invalid_argument(
        "world_tracker: min_triangulation_angle_rad must be in (0, pi)");
  }
  RequireFinitePositive(priors.max_triangulation_gap_m, "world_tracker",
                        "max_triangulation_gap_m");
}

float NominalRadiusForClass(world::ObjectClass object_class,
                            const ClassPriorConfig& priors) noexcept {
  switch (object_class) {
    case world::ObjectClass::GamePiece:
      return static_cast<float>(priors.piece_radius_m);
    case world::ObjectClass::RobotBlue:
    case world::ObjectClass::RobotRed:
      return static_cast<float>(priors.robot_radius_m);
    case world::ObjectClass::FieldObjective:
      return static_cast<float>(priors.objective_radius_m);
    case world::ObjectClass::Unknown:
    default:
      return 0.0f;
  }
}

CameraModel CameraModel::FromSpec(const CameraSpec& spec) {
  if (spec.name.empty()) {
    throw std::invalid_argument("world_tracker: camera name must not be empty");
  }
  if (spec.camera_index >= kMaxTrackerCameras) {
    throw std::invalid_argument(spec.name + ": camera_index out of range");
  }
  if (!std::isfinite(spec.x_m) || !std::isfinite(spec.y_m) ||
      !std::isfinite(spec.z_m) || !std::isfinite(spec.roll_rad) ||
      !std::isfinite(spec.pitch_rad) || !std::isfinite(spec.yaw_rad)) {
    throw std::invalid_argument(spec.name + ": camera mount must be finite");
  }
  RequireFinitePositive(spec.max_range_m, spec.name, "max_range_m");
  RequireFinitePositive(spec.pixel_bearing_std_rad, spec.name,
                        "pixel_bearing_std_rad");

  const double width_px =
      ResolveDimensionFromFov(spec.width_px, spec.fx_px, spec.hfov_rad,
                              kDefaultCamWidthPx, spec.name, "width");
  const double height_px =
      ResolveDimensionFromFov(spec.height_px, spec.fy_px, spec.vfov_rad,
                              kDefaultCamHeightPx, spec.name, "height");
  const double fx_px = ResolveFocalLength(spec.fx_px, spec.hfov_rad, width_px,
                                          spec.name, "fx", "hfov_rad");
  const double fy_px = ResolveFocalLength(spec.fy_px, spec.vfov_rad, height_px,
                                          spec.name, "fy", "vfov_rad");

  const double cx_px = spec.cx_px.value_or(kHalfFactor * width_px);
  const double cy_px = spec.cy_px.value_or(kHalfFactor * height_px);
  if (!std::isfinite(cx_px) || cx_px < 0.0 || cx_px > width_px) {
    throw std::invalid_argument(spec.name + ": cx must be in [0, width]");
  }
  if (!std::isfinite(cy_px) || cy_px < 0.0 || cy_px > height_px) {
    throw std::invalid_argument(spec.name + ": cy must be in [0, height]");
  }

  CameraModel out;
  out.name_ = spec.name;
  out.camera_id_ = CameraIdFromName(spec.name);
  out.camera_index_ = spec.camera_index;
  out.t_robot_cam_ = Eigen::Vector3d(spec.x_m, spec.y_m, spec.z_m);
  out.r_robot_cam_ =
      RotationFromRpy(spec.roll_rad, spec.pitch_rad, spec.yaw_rad);
  out.width_px_ = width_px;
  out.height_px_ = height_px;
  out.fx_px_ = fx_px;
  out.fy_px_ = fy_px;
  out.cx_px_ = cx_px;
  out.cy_px_ = cy_px;
  out.max_range_m_ = spec.max_range_m;
  out.pixel_bearing_std_rad_ = spec.pixel_bearing_std_rad;
  return out;
}

bool CameraModel::DetectionToFieldRay(const world::Pose3d& robot_pose,
                                      const world::ObjectDetection& det,
                                      double min_confidence_frac,
                                      FieldRay& out) const noexcept {
  if (!det.valid() || !IsValidObjectClass(det.object_class())) {
    return false;
  }
  const float conf = det.confidence_frac();
  if (!std::isfinite(conf) || conf < static_cast<float>(min_confidence_frac) ||
      conf > 1.0f) {
    return false;
  }
  if (!std::isfinite(det.bbox_width_px()) ||
      !std::isfinite(det.bbox_height_px()) || det.bbox_width_px() < 0.0f ||
      det.bbox_height_px() < 0.0f) {
    return false;
  }

  Eigen::Matrix3d r_field_robot;
  Eigen::Vector3d t_field_robot;
  if (!ExtractRobotTransform(robot_pose, r_field_robot, t_field_robot)) {
    return false;
  }

  Eigen::Vector3d ray_cam;
  if (det.has_bearing()) {
    const double yaw = static_cast<double>(det.bearing_yaw_rad());
    const double pitch = static_cast<double>(det.bearing_pitch_rad());
    constexpr double kHalfPi = kHalfFactor * std::numbers::pi;
    if (!std::isfinite(yaw) || !std::isfinite(pitch) ||
        std::abs(yaw) >= kHalfPi || std::abs(pitch) >= kHalfPi) {
      return false;
    }
    const double cp = std::cos(pitch);
    ray_cam = Eigen::Vector3d(cp * std::cos(yaw), cp * std::sin(yaw),
                              std::sin(pitch));
  } else {
    const double u = static_cast<double>(det.u_center_px());
    const double v = static_cast<double>(det.v_center_px());
    if (!std::isfinite(u) || !std::isfinite(v) || u < -kPixelBoundsMarginPx ||
        u > width_px_ + kPixelBoundsMarginPx || v < -kPixelBoundsMarginPx ||
        v > height_px_ + kPixelBoundsMarginPx) {
      return false;
    }
    const double y_cam = (cx_px_ - u) / fx_px_;
    const double z_cam = (cy_px_ - v) / fy_px_;
    ray_cam = Eigen::Vector3d(1.0, y_cam, z_cam).normalized();
  }

  const Eigen::Vector3d origin_field =
      t_field_robot + r_field_robot * t_robot_cam_;
  const Eigen::Vector3d dir_field =
      (r_field_robot * (r_robot_cam_ * ray_cam)).normalized();
  if (!origin_field.allFinite() || !dir_field.allFinite()) {
    return false;
  }

  out = FieldRay{
      .sample_time_ns = robot_pose.sample_time_ns(),
      .camera_index = camera_index_,
      .class_id = det.class_id(),
      .object_class = det.object_class(),
      .confidence_frac = conf,
      .bbox_height_px = det.bbox_height_px(),
      .origin_field = origin_field,
      .dir_field = dir_field,
      .consumed = false,
  };
  return true;
}

bool CameraModel::TryMonocularDepth(const FieldRay& ray,
                                    const world::ObjectDetection& det,
                                    const ClassPriorConfig& priors,
                                    Measurement3d& out,
                                    bool& bad_depth_rejected) const noexcept {
  bad_depth_rejected = false;
  if (!det.has_depth()) return false;
  const double depth_m = static_cast<double>(det.depth_m());
  const double depth_std_m = static_cast<double>(det.depth_std_m());
  if (!std::isfinite(depth_m) || !std::isfinite(depth_std_m) ||
      depth_m <= kMinDepthM || depth_m > max_range_m_ ||
      depth_std_m < kMinDepthStdM) {
    bad_depth_rejected = true;
    return false;
  }

  const Eigen::Vector3d p_field = ray.origin_field + depth_m * ray.dir_field;
  const Eigen::Matrix3d r_field = BuildAnisotropicCovariance(
      ray.dir_field, depth_m, depth_std_m, pixel_bearing_std_rad_);
  if (!p_field.allFinite() || !r_field.allFinite()) {
    bad_depth_rejected = true;
    return false;
  }

  out = Measurement3d{
      .sample_time_ns = ray.sample_time_ns,
      .class_id = ray.class_id,
      .source_mask = (std::uint32_t{1} << camera_index_),
      .object_class = ray.object_class,
      .depth_source = world::DepthSource::MonocularDepth,
      .confidence_frac = ray.confidence_frac,
      .radius_m = NominalRadiusForClass(ray.object_class, priors),
      .p_field = p_field,
      .R_field = r_field,
  };
  return true;
}

bool CameraModel::TryGeometryPrior(const FieldRay& ray,
                                   const ClassPriorConfig& priors,
                                   Measurement3d& out) const noexcept {
  bool has_floor_plane = false;
  double z_target_m = 0.0;
  double known_height_m = 0.0;
  switch (ray.object_class) {
    case world::ObjectClass::GamePiece:
      has_floor_plane = true;
      z_target_m = priors.piece_center_z_m;
      known_height_m = kDiameterPerRadius * priors.piece_radius_m;
      break;
    case world::ObjectClass::RobotBlue:
    case world::ObjectClass::RobotRed:
      has_floor_plane = true;
      z_target_m = priors.robot_center_z_m;
      known_height_m = kDiameterPerRadius * priors.robot_center_z_m;
      break;
    case world::ObjectClass::FieldObjective:
      has_floor_plane = false;
      known_height_m = priors.objective_height_m;
      break;
    case world::ObjectClass::Unknown:
    default:
      return false;
  }

  double range_m = 0.0;
  double radial_std_m = 0.0;
  bool resolved = false;

  if (has_floor_plane && ray.dir_field.z() < -kMinDownwardRayZ) {
    const double t = (z_target_m - ray.origin_field.z()) / ray.dir_field.z();
    if (std::isfinite(t) && t >= kMinDepthM && t <= max_range_m_) {
      range_m = t;
      const double raw_sigma =
          (range_m * pixel_bearing_std_rad_) /
          std::max(std::abs(ray.dir_field.z()), kMinDownwardRayZ);
      radial_std_m =
          std::clamp(raw_sigma, kMinFloorRangeStdM, kMaxFloorRangeStdM);
      resolved = true;
    }
  }

  if (!resolved && priors.allow_size_range_prior && known_height_m > 0.0 &&
      std::isfinite(ray.bbox_height_px) &&
      ray.bbox_height_px >= kMinBboxHeightPx) {
    const double t_size =
        (fy_px_ * known_height_m) / static_cast<double>(ray.bbox_height_px);
    if (std::isfinite(t_size) && t_size >= kMinDepthM &&
        t_size <= max_range_m_) {
      range_m = t_size;
      radial_std_m = std::max(kMinSizePriorStdM, kSizePriorRelStd * range_m);
      resolved = true;
    }
  }

  if (!resolved) return false;

  const Eigen::Vector3d p_field = ray.origin_field + range_m * ray.dir_field;
  const Eigen::Matrix3d r_field = BuildAnisotropicCovariance(
      ray.dir_field, range_m, radial_std_m, pixel_bearing_std_rad_);
  if (!p_field.allFinite() || !r_field.allFinite()) return false;

  out = Measurement3d{
      .sample_time_ns = ray.sample_time_ns,
      .class_id = ray.class_id,
      .source_mask = (std::uint32_t{1} << camera_index_),
      .object_class = ray.object_class,
      .depth_source = world::DepthSource::GeometryPrior,
      .confidence_frac = ray.confidence_frac,
      .radius_m = NominalRadiusForClass(ray.object_class, priors),
      .p_field = p_field,
      .R_field = r_field,
  };
  return true;
}

bool TriangulateRays(const FieldRay& ray_a, const CameraModel& cam_a,
                     const FieldRay& ray_b, const CameraModel& cam_b,
                     const ClassPriorConfig& priors, Measurement3d& out,
                     double& gap_m_out) noexcept {
  if (ray_a.camera_index == ray_b.camera_index) return false;
  if (ray_a.object_class != ray_b.object_class ||
      !IsValidObjectClass(ray_a.object_class)) {
    return false;
  }
  if (ray_a.class_id != 0 && ray_b.class_id != 0 &&
      ray_a.class_id != ray_b.class_id) {
    return false;
  }

  const Eigen::Vector3d& da = ray_a.dir_field;
  const Eigen::Vector3d& db = ray_b.dir_field;
  const double cos_theta = std::clamp(da.dot(db), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  if (!std::isfinite(theta) || theta < priors.min_triangulation_angle_rad ||
      theta > std::numbers::pi - priors.min_triangulation_angle_rad) {
    return false;
  }
  const double sin_theta = std::sin(theta);
  const double denom = 1.0 - cos_theta * cos_theta;
  if (!(denom > 0.0) || !(sin_theta > 0.0)) return false;

  const Eigen::Vector3d w0 = ray_a.origin_field - ray_b.origin_field;
  const double d = da.dot(w0);
  const double e = db.dot(w0);
  const double t_a = (cos_theta * e - d) / denom;
  const double t_b = (e - cos_theta * d) / denom;
  if (!std::isfinite(t_a) || !std::isfinite(t_b) || t_a < kMinDepthM ||
      t_a > cam_a.max_range_m() || t_b < kMinDepthM ||
      t_b > cam_b.max_range_m()) {
    return false;
  }

  const Eigen::Vector3d p_a = ray_a.origin_field + t_a * da;
  const Eigen::Vector3d p_b = ray_b.origin_field + t_b * db;
  const double gap_m = (p_a - p_b).norm();
  if (!std::isfinite(gap_m) || gap_m > priors.max_triangulation_gap_m) {
    return false;
  }

  const Eigen::Vector3d p_field = kHalfFactor * (p_a + p_b);
  const double r_a = (p_field - ray_a.origin_field).norm();
  const double r_b = (p_field - ray_b.origin_field).norm();
  const double r_avg = kHalfFactor * (r_a + r_b);
  const double sigma_b =
      std::max(cam_a.pixel_bearing_std_rad(), cam_b.pixel_bearing_std_rad());
  const double sigma_r =
      std::max(kMinTriangulationStdM, (r_avg * sigma_b) / sin_theta);
  const Eigen::Vector3d avg_dir = (da + db).normalized();
  const Eigen::Matrix3d r_field =
      BuildAnisotropicCovariance(avg_dir, r_avg, sigma_r, sigma_b);
  if (!p_field.allFinite() || !r_field.allFinite()) return false;

  gap_m_out = gap_m;
  out = Measurement3d{
      .sample_time_ns = std::max(ray_a.sample_time_ns, ray_b.sample_time_ns),
      .class_id = ray_a.class_id != 0 ? ray_a.class_id : ray_b.class_id,
      .source_mask = (std::uint32_t{1} << ray_a.camera_index) |
                     (std::uint32_t{1} << ray_b.camera_index),
      .object_class = ray_a.object_class,
      .depth_source = world::DepthSource::MultiCameraTriangulation,
      .confidence_frac = static_cast<float>(kHalfFactor) *
                         (ray_a.confidence_frac + ray_b.confidence_frac),
      .radius_m = NominalRadiusForClass(ray_a.object_class, priors),
      .p_field = p_field,
      .R_field = r_field,
  };
  return true;
}

}  // namespace frc::perception::world_tracker
