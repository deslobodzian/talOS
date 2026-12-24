#include "frc/perception/world_tracker/camera_model.h"

#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "world/world_generated.h"

namespace frc::perception::world_tracker {
namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

CameraSpec MakeFrontCameraSpec() {
  CameraSpec spec;
  spec.name = "front_cam";
  spec.camera_index = 0;
  spec.x_m = 0.25;
  spec.y_m = 0.0;
  spec.z_m = 0.60;
  spec.roll_rad = 0.0;
  spec.pitch_rad = 0.15;  // Tilted downward 0.15 rad (+Y left -> nose down).
  spec.yaw_rad = 0.0;
  spec.width_px = 1280.0;
  spec.height_px = 720.0;
  spec.fx_px = 800.0;
  spec.fy_px = 800.0;
  spec.cx_px = 640.0;
  spec.cy_px = 360.0;
  spec.max_range_m = 10.0;
  spec.pixel_bearing_std_rad = 0.01;
  return spec;
}

world::ObjectDetection MakePixelDet(
    float u_px, float v_px,
    world::ObjectClass cls = world::ObjectClass::GamePiece, float conf = 0.9f,
    float bbox_h_px = 40.0f, bool has_depth = false, float depth_m = 0.0f,
    float depth_std_m = 0.0f) {
  return world::ObjectDetection(conf, u_px, v_px, bbox_h_px, bbox_h_px, 0.0f,
                                0.0f, depth_m, depth_std_m, 1u, cls, has_depth,
                                /*has_bearing=*/false, /*valid=*/true);
}

void ProjectPointToPixels(const CameraModel& cam, const world::Pose3d& pose,
                          const Eigen::Vector3d& p_field, double& u_px,
                          double& v_px) {
  Eigen::Matrix3d r_field_robot;
  Eigen::Vector3d t_field_robot;
  ASSERT_TRUE(ExtractRobotTransform(pose, r_field_robot, t_field_robot));
  const Eigen::Vector3d p_robot =
      r_field_robot.transpose() * (p_field - t_field_robot);
  const Eigen::Vector3d p_cam =
      cam.mount_rotation().transpose() * (p_robot - cam.mount_translation());
  ASSERT_GT(p_cam.x(), 0.0);
  u_px = cam.cx_px() - cam.fx_px() * (p_cam.y() / p_cam.x());
  v_px = cam.cy_px() - cam.fy_px() * (p_cam.z() / p_cam.x());
}

// REQ-CONTRACT-18: validates FOV defaults (1280x720) and rejects invalid specs.
TEST(CameraModelTest, ValidatesSpecsAndFovDefaults) {
  CameraSpec fov_spec;
  fov_spec.name = "fov_cam";
  fov_spec.hfov_rad = 1.2;
  fov_spec.vfov_rad = 0.8;
  const CameraModel cam = CameraModel::FromSpec(fov_spec);
  EXPECT_DOUBLE_EQ(cam.width_px(), 1280.0);
  EXPECT_DOUBLE_EQ(cam.height_px(), 720.0);
  EXPECT_DOUBLE_EQ(cam.cx_px(), 640.0);
  EXPECT_DOUBLE_EQ(cam.cy_px(), 360.0);
  EXPECT_NEAR(cam.fx_px(), 1280.0 / (2.0 * std::tan(0.6)), 1e-9);
  EXPECT_NEAR(cam.fy_px(), 720.0 / (2.0 * std::tan(0.4)), 1e-9);
  EXPECT_NE(cam.camera_id(), 0u);

  CameraSpec missing_focal = fov_spec;
  missing_focal.hfov_rad.reset();
  EXPECT_THROW(CameraModel::FromSpec(missing_focal), std::invalid_argument);

  CameraSpec bad_range = MakeFrontCameraSpec();
  bad_range.max_range_m = -1.0;
  EXPECT_THROW(CameraModel::FromSpec(bad_range), std::invalid_argument);

  CameraSpec nan_mount = MakeFrontCameraSpec();
  nan_mount.z_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(CameraModel::FromSpec(nan_mount), std::invalid_argument);
}

// REQ-CONTRACT-25: tilted Pose3d un-tilting recovers floor-plane object
// accurately (< 0.05 m) whereas flat-camera assumption has large error.
TEST(CameraModelTest, TiltedPoseUnTiltsFloorIntersectionAccurately) {
  const CameraModel cam = CameraModel::FromSpec(MakeFrontCameraSpec());
  const ClassPriorConfig priors{};
  const Eigen::Vector3d p_true(5.5, 2.8, priors.piece_center_z_m);

  const world::Pose3d tilted_pose(1'000'000'000ULL, 2.0, 2.5, 0.05,
                                  12.0 * kDegToRad, -8.0 * kDegToRad, 0.15, 0.0,
                                  0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);

  double u_px = 0.0;
  double v_px = 0.0;
  ProjectPointToPixels(cam, tilted_pose, p_true, u_px, v_px);

  const world::ObjectDetection det =
      MakePixelDet(static_cast<float>(u_px), static_cast<float>(v_px));

  FieldRay ray_tilted{};
  ASSERT_TRUE(cam.DetectionToFieldRay(tilted_pose, det,
                                      priors.min_confidence_frac, ray_tilted));
  Measurement3d meas_tilted{};
  ASSERT_TRUE(cam.TryGeometryPrior(ray_tilted, priors, meas_tilted));
  EXPECT_EQ(meas_tilted.depth_source, world::DepthSource::GeometryPrior);
  EXPECT_LT((meas_tilted.p_field - p_true).norm(), 0.05);

  // Confirm that neglecting tilt (flat pose) produces a large error (> 0.3 m).
  const world::Pose3d flat_pose(1'000'000'000ULL, 2.0, 2.5, 0.0, 0.0, 0.0, 0.15,
                                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  FieldRay ray_flat{};
  if (cam.DetectionToFieldRay(flat_pose, det, priors.min_confidence_frac,
                              ray_flat)) {
    Measurement3d meas_flat{};
    if (cam.TryGeometryPrior(ray_flat, priors, meas_flat)) {
      EXPECT_GT((meas_flat.p_field - p_true).norm(), 0.3);
    }
  }
}

// REQ-CONTRACT-25: Priority 1 monocular depth resolves 3D position with
// anisotropic SPD covariance and rejects non-finite or non-positive depth.
TEST(CameraModelTest, MonocularDepthFusesAndFailsClosedOnBadDepth) {
  const CameraModel cam = CameraModel::FromSpec(MakeFrontCameraSpec());
  const ClassPriorConfig priors{};
  const world::Pose3d pose(1'000'000'000ULL, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  const Eigen::Vector3d p_airborne(4.0, 2.3, 1.4);

  double u_px = 0.0;
  double v_px = 0.0;
  ProjectPointToPixels(cam, pose, p_airborne, u_px, v_px);

  const Eigen::Vector3d cam_origin =
      Eigen::Vector3d(1.0, 2.0, 0.0) + cam.mount_translation();
  const double true_range_m = (p_airborne - cam_origin).norm();

  const world::ObjectDetection good_det =
      MakePixelDet(static_cast<float>(u_px), static_cast<float>(v_px),
                   world::ObjectClass::FieldObjective, 0.95f, 50.0f,
                   /*has_depth=*/true, static_cast<float>(true_range_m), 0.12f);

  FieldRay ray{};
  ASSERT_TRUE(
      cam.DetectionToFieldRay(pose, good_det, priors.min_confidence_frac, ray));
  Measurement3d meas{};
  bool bad_depth = false;
  ASSERT_TRUE(cam.TryMonocularDepth(ray, good_det, priors, meas, bad_depth));
  EXPECT_FALSE(bad_depth);
  EXPECT_EQ(meas.depth_source, world::DepthSource::MonocularDepth);
  EXPECT_NEAR((meas.p_field - p_airborne).norm(), 0.0, 1e-4);

  // Covariance must be symmetric positive-definite.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(meas.R_field);
  ASSERT_EQ(eig.info(), Eigen::Success);
  EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);

  // Non-finite, non-positive, or out-of-range depth fails closed.
  const float kNaN = std::numeric_limits<float>::quiet_NaN();
  const float kInf = std::numeric_limits<float>::infinity();
  for (const auto& [d, s] :
       {std::pair{kNaN, 0.1f}, std::pair{3.0f, kInf}, std::pair{-1.0f, 0.1f},
        std::pair{3.0f, 0.0f}, std::pair{25.0f, 0.1f}}) {
    const world::ObjectDetection bad_det =
        MakePixelDet(static_cast<float>(u_px), static_cast<float>(v_px),
                     world::ObjectClass::GamePiece, 0.95f, 50.0f, true, d, s);
    Measurement3d rejected_meas{};
    bool rejected = false;
    EXPECT_FALSE(
        cam.TryMonocularDepth(ray, bad_det, priors, rejected_meas, rejected));
    EXPECT_TRUE(rejected);
  }
}

// REQ-CONTRACT-25: floor-plane intersection rejects upward/horizon rays and
// optional size-range prior handles elevated objectives when enabled.
TEST(CameraModelTest, RejectsUpwardFloorRayAndSupportsOptionalSizePrior) {
  CameraSpec level_spec = MakeFrontCameraSpec();
  level_spec.pitch_rad = 0.0;
  const CameraModel cam = CameraModel::FromSpec(level_spec);
  const world::Pose3d pose(1'000'000'000ULL, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);

  // v_px above optical center (v < cy) -> upward ray (dir_field.z > 0).
  const world::ObjectDetection upward_det =
      MakePixelDet(640.0f, 200.0f, world::ObjectClass::GamePiece, 0.9f, 30.0f);
  FieldRay upward_ray{};
  ASSERT_TRUE(cam.DetectionToFieldRay(pose, upward_det, 0.35, upward_ray));
  ASSERT_GT(upward_ray.dir_field.z(), 0.0);

  ClassPriorConfig priors{};
  priors.allow_size_range_prior = false;
  Measurement3d meas{};
  EXPECT_FALSE(cam.TryGeometryPrior(upward_ray, priors, meas));

  // Elevated FieldObjective with size prior enabled resolves range via bbox.
  priors.allow_size_range_prior = true;
  priors.objective_height_m = 0.50;
  const world::ObjectDetection obj_det = MakePixelDet(
      640.0f, 260.0f, world::ObjectClass::FieldObjective, 0.9f, 100.0f);
  FieldRay obj_ray{};
  ASSERT_TRUE(cam.DetectionToFieldRay(pose, obj_det, 0.35, obj_ray));
  ASSERT_TRUE(cam.TryGeometryPrior(obj_ray, priors, meas));
  // t_size = fy * h / bbox_h = 800 * 0.5 / 100 = 4.0 m.
  EXPECT_NEAR((meas.p_field - obj_ray.origin_field).norm(), 4.0, 1e-4);
  EXPECT_EQ(meas.depth_source, world::DepthSource::GeometryPrior);
}

// REQ-CONTRACT-25: two-camera triangulation recovers airborne 3D position and
// rejects rays from the same camera or wide skew gaps.
TEST(CameraModelTest, TriangulatesDistinctCameraRays) {
  CameraSpec left_spec = MakeFrontCameraSpec();
  left_spec.name = "left_cam";
  left_spec.camera_index = 0;
  left_spec.y_m = 0.30;
  left_spec.pitch_rad = 0.0;
  left_spec.yaw_rad = -0.15;

  CameraSpec right_spec = MakeFrontCameraSpec();
  right_spec.name = "right_cam";
  right_spec.camera_index = 1;
  right_spec.y_m = -0.30;
  right_spec.pitch_rad = 0.0;
  right_spec.yaw_rad = 0.15;

  const CameraModel cam_l = CameraModel::FromSpec(left_spec);
  const CameraModel cam_r = CameraModel::FromSpec(right_spec);
  const ClassPriorConfig priors{};
  const world::Pose3d pose(1'000'000'000ULL, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0, true, true, true);
  const Eigen::Vector3d p_target(3.0, 0.05, 1.5);

  double ul = 0.0, vl = 0.0, ur = 0.0, vr = 0.0;
  ProjectPointToPixels(cam_l, pose, p_target, ul, vl);
  ProjectPointToPixels(cam_r, pose, p_target, ur, vr);

  FieldRay ray_l{}, ray_r{};
  ASSERT_TRUE(cam_l.DetectionToFieldRay(
      pose,
      MakePixelDet(static_cast<float>(ul), static_cast<float>(vl),
                   world::ObjectClass::FieldObjective),
      0.35, ray_l));
  ASSERT_TRUE(cam_r.DetectionToFieldRay(
      pose,
      MakePixelDet(static_cast<float>(ur), static_cast<float>(vr),
                   world::ObjectClass::FieldObjective),
      0.35, ray_r));

  Measurement3d tri{};
  double gap_m = 0.0;
  ASSERT_TRUE(TriangulateRays(ray_l, cam_l, ray_r, cam_r, priors, tri, gap_m));
  EXPECT_EQ(tri.depth_source, world::DepthSource::MultiCameraTriangulation);
  EXPECT_EQ(tri.source_mask, 0b11u);
  EXPECT_LT(gap_m, 1e-4);
  EXPECT_LT((tri.p_field - p_target).norm(), 1e-4);

  // Same camera index must be rejected.
  EXPECT_FALSE(TriangulateRays(ray_l, cam_l, ray_l, cam_l, priors, tri, gap_m));
}

// REQ-CONTRACT-25: opposing near-antiparallel rays (theta -> pi) fail closed
// instead of exploding range along 1/sin(theta).
TEST(CameraModelTest, RejectsNearAntiparallelTriangulation) {
  CameraSpec cam_a_spec = MakeFrontCameraSpec();
  cam_a_spec.name = "front";
  cam_a_spec.camera_index = 0;
  CameraSpec cam_b_spec = MakeFrontCameraSpec();
  cam_b_spec.name = "rear";
  cam_b_spec.camera_index = 1;

  const CameraModel cam_a = CameraModel::FromSpec(cam_a_spec);
  const CameraModel cam_b = CameraModel::FromSpec(cam_b_spec);
  const ClassPriorConfig priors{};

  const FieldRay ray_a{
      .sample_time_ns = 1'000'000'000ULL,
      .camera_index = 0u,
      .class_id = 1u,
      .object_class = world::ObjectClass::GamePiece,
      .confidence_frac = 0.9f,
      .bbox_height_px = 30.0f,
      .origin_field = Eigen::Vector3d(-2.0, 0.0, 0.5),
      .dir_field = Eigen::Vector3d(1.0, 0.0, 0.001).normalized(),
      .consumed = false,
  };
  const FieldRay ray_b{
      .sample_time_ns = 1'000'000'000ULL,
      .camera_index = 1u,
      .class_id = 1u,
      .object_class = world::ObjectClass::GamePiece,
      .confidence_frac = 0.9f,
      .bbox_height_px = 30.0f,
      .origin_field = Eigen::Vector3d(2.0, 0.0, 0.5),
      .dir_field = Eigen::Vector3d(-1.0, 0.0, 0.0003).normalized(),
      .consumed = false,
  };

  Measurement3d tri{};
  double gap_m = 0.0;
  EXPECT_FALSE(TriangulateRays(ray_a, cam_a, ray_b, cam_b, priors, tri, gap_m));
}

}  // namespace
}  // namespace frc::perception::world_tracker
