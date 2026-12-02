#include "talOS/vision/calibration.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <vector>

namespace talos::vision {
namespace {

TEST(CalibrationTest, IntrinsicsValidityAndMatrices) {
  CameraIntrinsics intr;
  EXPECT_FALSE(intr.IsValid());

  intr.fx = 600.0;
  intr.fy = 600.0;
  intr.cx = 320.0;
  intr.cy = 240.0;
  intr.image_width = 640;
  intr.image_height = 480;
  EXPECT_TRUE(intr.IsValid());

  const Eigen::Matrix3d K = intr.K();
  const Eigen::Matrix3d K_inv = intr.KInverse();
  const Eigen::Matrix3d prod = K * K_inv;

  EXPECT_TRUE(prod.isApprox(Eigen::Matrix3d::Identity(), 1e-9));
}

TEST(CalibrationTest, PointProjection) {
  CameraIntrinsics intr;
  intr.fx = 500.0;
  intr.fy = 500.0;
  intr.cx = 320.0;
  intr.cy = 240.0;

  // Point on optical axis at 2.0m depth
  Eigen::Vector3d p_center(0.0, 0.0, 2.0);
  Eigen::Vector2d uv;
  EXPECT_TRUE(intr.ProjectPoint(p_center, &uv));
  EXPECT_NEAR(uv.x(), 320.0, 1e-6);
  EXPECT_NEAR(uv.y(), 240.0, 1e-6);

  // Point at (0.5, -0.3, 1.0)
  Eigen::Vector3d p1(0.5, -0.3, 1.0);
  EXPECT_TRUE(intr.ProjectPoint(p1, &uv));
  EXPECT_NEAR(uv.x(), 320.0 + 500.0 * 0.5, 1e-6);
  EXPECT_NEAR(uv.y(), 240.0 - 500.0 * 0.3, 1e-6);

  // Point behind camera
  Eigen::Vector3d p_behind(0.0, 0.0, -1.0);
  EXPECT_FALSE(intr.ProjectPoint(p_behind, &uv));
}

TEST(CalibrationTest, DistortionAndUndistortRoundTrip) {
  CameraIntrinsics intr;
  intr.fx = 600.0;
  intr.fy = 600.0;
  intr.cx = 320.0;
  intr.cy = 240.0;
  intr.k1 = -0.15;
  intr.k2 = 0.05;
  intr.p1 = 0.001;
  intr.p2 = -0.002;
  intr.k3 = 0.01;

  // Test several points across the field of view
  const std::vector<Eigen::Vector3d> test_points = {
      {0.1, 0.1, 1.5},
      {-0.2, 0.15, 2.0},
      {0.25, -0.2, 1.8},
      {-0.15, -0.1, 1.2},
  };

  for (const auto& p : test_points) {
    Eigen::Vector2d uv;
    ASSERT_TRUE(intr.ProjectPoint(p, &uv));

    // Normalized ideal coordinates
    const double expected_x = p.x() / p.z();
    const double expected_y = p.y() / p.z();

    // Undistort pixel coordinates
    const Eigen::Vector2d norm_xy = intr.UndistortNormalizedPoint(uv, 15);
    EXPECT_NEAR(norm_xy.x(), expected_x, 1e-4);
    EXPECT_NEAR(norm_xy.y(), expected_y, 1e-4);
    const auto ideal = intr.UndistortPoint(uv, 15);
    EXPECT_NEAR(ideal.x(), intr.fx * expected_x + intr.cx, 1e-4);
    EXPECT_NEAR(ideal.y(), intr.fy * expected_y + intr.cy, 1e-4);
  }
}

// The calibrate tool writes OpenCV's (k1, k2, p1, p2, k3), so distortion is
// applied and undone in OpenCV's convention, checked against OpenCV itself
// rather than a round trip through our own pair (a round trip passes with p1
// and p2 swapped in both). OpenCV's model, for normalized (x, y) and
// r2 = x^2 + y^2, with radial = 1 + k1 r2 + k2 r2^2 + k3 r2^3:
//   x' = x radial + 2 p1 x y + p2 (r2 + 2 x^2)
//   y' = y radial + p1 (r2 + 2 y^2) + 2 p2 x y
// Points span a 1280x800 image to its corners, where the tangential terms are
// largest: swapping p1 and p2 moves the corner (0, 0) by 2.5 px in u and 1.0 px
// in v, over 10^4 times the undistort tolerance (ours and OpenCV's converged
// inverse agree within 4e-6 px) and 10^6 times the projection one.
TEST(CalibrationTest, DistortionMatchesOpenCvAcrossTheImage) {
  CameraIntrinsics intr;
  intr.fx = 900.0;
  intr.fy = 905.0;
  intr.cx = 641.5;
  intr.cy = 398.25;
  intr.k1 = -0.12;
  intr.k2 = 0.03;
  intr.p1 = 1.5e-3;
  intr.p2 = -1.0e-3;
  intr.k3 = -0.004;
  intr.image_width = 1280;
  intr.image_height = 800;
  const cv::Matx33d camera_matrix(intr.fx, 0, intr.cx, 0, intr.fy, intr.cy, 0,
                                  0, 1);
  const cv::Vec<double, 5> distortion(intr.k1, intr.k2, intr.p1, intr.p2,
                                      intr.k3);

  // Normalized rays on a 9 x 7 grid whose outer ring lands on the image edges.
  std::vector<cv::Point3d> rays;
  for (int i = 0; i <= 8; ++i) {
    for (int j = 0; j <= 6; ++j) {
      const double x = (-intr.cx + i * (1279.0 / 8.0)) / intr.fx;
      const double y = (-intr.cy + j * (799.0 / 6.0)) / intr.fy;
      const double z = 1.0 + 0.25 * ((i + j) % 4);
      rays.emplace_back(x * z, y * z, z);
    }
  }
  std::vector<cv::Point2d> opencv_pixels;
  cv::projectPoints(rays, cv::Vec3d::zeros(), cv::Vec3d::zeros(), camera_matrix,
                    distortion, opencv_pixels);
  std::vector<cv::Point2d> opencv_normalized;
  cv::undistortPoints(
      opencv_pixels, opencv_normalized, camera_matrix, distortion,
      cv::noArray(), cv::noArray(),
      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100,
                       1e-12));

  ASSERT_EQ(opencv_pixels.size(), rays.size());
  for (size_t n = 0; n < rays.size(); ++n) {
    const Eigen::Vector3d p(rays[n].x, rays[n].y, rays[n].z);
    Eigen::Vector2d uv;
    ASSERT_TRUE(intr.ProjectPoint(p, &uv));
    EXPECT_NEAR(uv.x(), opencv_pixels[n].x, 1e-6) << "point " << n;
    EXPECT_NEAR(uv.y(), opencv_pixels[n].y, 1e-6) << "point " << n;

    const Eigen::Vector2d pixel(opencv_pixels[n].x, opencv_pixels[n].y);
    const Eigen::Vector2d ideal = intr.UndistortPoint(pixel);
    EXPECT_NEAR(ideal.x(), intr.fx * opencv_normalized[n].x + intr.cx, 1e-4)
        << "point " << n;
    EXPECT_NEAR(ideal.y(), intr.fy * opencv_normalized[n].y + intr.cy, 1e-4)
        << "point " << n;
  }
}

TEST(CalibrationTest, CameraMounting) {
  CameraMounting mount = CameraMounting::Identity();

  EXPECT_TRUE(mount.T_robot_camera.act(Eigen::Vector3d::UnitZ())
                  .isApprox(Eigen::Vector3d::UnitX()));
  const auto yawed =
      CameraMounting::FromExtrinsics(0, 0, 0, 0, 0, std::acos(-1.0) / 2);
  EXPECT_TRUE(yawed.T_robot_camera.act(Eigen::Vector3d::UnitZ())
                  .isApprox(Eigen::Vector3d::UnitY()));
}

TEST(CalibrationTest, UndistortGuardsNonPositiveRadial) {
  CameraIntrinsics intr;
  intr.fx = 600.0;
  intr.fy = 600.0;
  intr.cx = 320.0;
  intr.cy = 240.0;
  intr.k1 = -0.5;

  // radial == 0.0 on first iteration (r2 = 2.0): must not divide by zero.
  const double x_zero = std::sqrt(2.0);
  const Eigen::Vector2d p_zero =
      intr.UndistortNormalizedPoint({intr.cx + intr.fx * x_zero, intr.cy});
  EXPECT_TRUE(std::isfinite(p_zero.x()));
  EXPECT_TRUE(std::isfinite(p_zero.y()));
  EXPECT_DOUBLE_EQ(p_zero.x(), x_zero);
  EXPECT_DOUBLE_EQ(p_zero.y(), 0.0);

  // radial < 0.0 on first iteration (r2 = 4.0): must not flip sign or diverge.
  const Eigen::Vector2d p_neg =
      intr.UndistortNormalizedPoint({intr.cx + intr.fx * 2.0, intr.cy});
  EXPECT_TRUE(std::isfinite(p_neg.x()));
  EXPECT_TRUE(std::isfinite(p_neg.y()));
  EXPECT_DOUBLE_EQ(p_neg.x(), 2.0);
  EXPECT_DOUBLE_EQ(p_neg.y(), 0.0);

  // Diverges into radial < 0.0 on second iteration (r2 = 1.96 -> x1 = 70.0).
  const Eigen::Vector2d p_div =
      intr.UndistortNormalizedPoint({intr.cx + intr.fx * 1.4, intr.cy});
  EXPECT_TRUE(std::isfinite(p_div.x()));
  EXPECT_TRUE(std::isfinite(p_div.y()));
  EXPECT_DOUBLE_EQ(p_div.x(), 1.4);
  EXPECT_DOUBLE_EQ(p_div.y(), 0.0);
}

TEST(CalibrationTest, IsValidRejectsNonFiniteIntrinsicsAndDistortion) {
  auto make_valid = [] {
    CameraIntrinsics intr;
    intr.fx = 600.0;
    intr.fy = 600.0;
    intr.cx = 320.0;
    intr.cy = 240.0;
    return intr;
  };
  ASSERT_TRUE(make_valid().IsValid());

  const double bad_values[] = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  double CameraIntrinsics::*const fields[] = {
      &CameraIntrinsics::fx, &CameraIntrinsics::fy, &CameraIntrinsics::cx,
      &CameraIntrinsics::cy, &CameraIntrinsics::k1, &CameraIntrinsics::k2,
      &CameraIntrinsics::p1, &CameraIntrinsics::p2, &CameraIntrinsics::k3,
  };
  for (const double bad : bad_values) {
    for (auto field : fields) {
      CameraIntrinsics intr = make_valid();
      intr.*field = bad;
      EXPECT_FALSE(intr.IsValid());
    }
  }
}

TEST(CalibrationTest, ProjectPointRejectsNonFiniteInputsAndOverflow) {
  CameraIntrinsics intr;
  intr.fx = 500.0;
  intr.fy = 500.0;
  intr.cx = 320.0;
  intr.cy = 240.0;
  intr.k3 = 1.0;

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  Eigen::Vector2d uv(123.0, 456.0);

  EXPECT_FALSE(intr.ProjectPoint({0.0, 0.0, nan}, &uv));
  EXPECT_FALSE(intr.ProjectPoint({nan, 0.0, 1.0}, &uv));
  EXPECT_FALSE(intr.ProjectPoint({0.0, inf, 1.0}, &uv));
  EXPECT_FALSE(intr.ProjectPoint({0.0, 0.0, inf}, &uv));
  EXPECT_FALSE(intr.ProjectPoint({1e60, 0.0, 1.0}, &uv));
  EXPECT_FALSE(intr.ProjectPoint({0.0, 0.0, 1.0}, nullptr));
  // Rejected projections must not clobber uv_out with non-finite values.
  EXPECT_DOUBLE_EQ(uv.x(), 123.0);
  EXPECT_DOUBLE_EQ(uv.y(), 456.0);
}

TEST(CalibrationTest, UndistortGuardsInfiniteRadialAndFinalIterationOverflow) {
  CameraIntrinsics intr;
  intr.fx = 600.0;
  intr.fy = 600.0;
  intr.cx = 320.0;
  intr.cy = 240.0;
  intr.k3 = 1.0;

  // r6 overflows to +inf so radial == +inf; must fall back to (x_dist, y_dist)
  // rather than collapsing to 0 or producing NaN.
  const double x_huge = 1e60;
  const Eigen::Vector2d uv_huge(intr.cx + intr.fx * x_huge, intr.cy);
  const Eigen::Vector2d p_inf_radial = intr.UndistortNormalizedPoint(uv_huge);
  EXPECT_TRUE(std::isfinite(p_inf_radial.x()));
  EXPECT_TRUE(std::isfinite(p_inf_radial.y()));
  EXPECT_DOUBLE_EQ(p_inf_radial.x(), (uv_huge.x() - intr.cx) / intr.fx);
  EXPECT_DOUBLE_EQ(p_inf_radial.y(), 0.0);

  // Overflow on the final iteration (radial == 1.0, dx == +inf) must not
  // return non-finite coordinates.
  CameraIntrinsics tangential;
  tangential.fx = 600.0;
  tangential.fy = 600.0;
  tangential.cx = 320.0;
  tangential.cy = 240.0;
  tangential.p2 = 1e300;
  const double x_big = 1e10;
  const Eigen::Vector2d uv_big(tangential.cx + tangential.fx * x_big,
                               tangential.cy);
  const Eigen::Vector2d p_overflow =
      tangential.UndistortNormalizedPoint(uv_big, /*max_iterations=*/1);
  EXPECT_TRUE(std::isfinite(p_overflow.x()));
  EXPECT_TRUE(std::isfinite(p_overflow.y()));
  EXPECT_DOUBLE_EQ(p_overflow.x(),
                   (uv_big.x() - tangential.cx) / tangential.fx);
  EXPECT_DOUBLE_EQ(p_overflow.y(), 0.0);
}

TEST(CalibrationTest, UndistortPointFallsBackWhenPixelScalingOverflows) {
  CameraIntrinsics intr;
  intr.fx = 1e-250;
  intr.fy = 1e-250;
  intr.cx = 1e200;
  intr.cy = 1e200;
  ASSERT_TRUE(intr.IsValid());

  const Eigen::Vector2d uv(1e10, -1e10);
  const Eigen::Vector2d undistorted = intr.UndistortPoint(uv);
  EXPECT_TRUE(undistorted.allFinite());
  EXPECT_DOUBLE_EQ(undistorted.x(), uv.x());
  EXPECT_DOUBLE_EQ(undistorted.y(), uv.y());
}

}  // namespace
}  // namespace talos::vision
