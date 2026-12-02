#include <gtest/gtest.h>

#include <array>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <string>
#include <vector>

#include "talOS/vision/evaluation/recording_eval.h"

namespace talos::vision::evaluation {
namespace {

// A PhotonVision export is OpenCV's: cameraIntrinsics is K row-major,
// [fx, 0, cx, 0, fy, cy, 0, 0, 1], and distCoeffs is OpenCV's distortion
// vector (k1, k2, p1, p2, k3). Every value here differs, so a swapped
// position lands on a wrong field.
TEST(RecordingEvalInputs, PhotonVisionCalibrationMapsEachValueToItsField) {
  std::string error;
  const auto calibration = ParsePhotonVisionCalibration(
      R"({"cameraIntrinsics": {"rows": 3, "cols": 3, "type": 6,
            "data": [612.5, 0, 331.25, 0, 598.75, 247.5, 0, 0, 1]},
          "distCoeffs": {"rows": 1, "cols": 5, "type": 6,
            "data": [-0.21, 0.043, 0.0015, -0.001, -0.0042]}})",
      &error);
  ASSERT_TRUE(calibration.has_value()) << error;
  const CameraIntrinsics& k = calibration->intrinsics;
  EXPECT_EQ(k.fx, 612.5);
  EXPECT_EQ(k.fy, 598.75);
  EXPECT_EQ(k.cx, 331.25);
  EXPECT_EQ(k.cy, 247.5);
  EXPECT_EQ(k.k1, -0.21);
  EXPECT_EQ(k.k2, 0.043);
  EXPECT_EQ(k.p1, 0.0015);
  EXPECT_EQ(k.p2, -0.001);
  EXPECT_EQ(k.k3, -0.0042);
  EXPECT_TRUE(calibration->opencv_distortion.empty());
}

// --intrinsics FX,FY,CX,CY,K1,K2,P1,P2,K3 (README.md), distinct values.
TEST(RecordingEvalInputs, IntrinsicsListMapsEachValueToItsField) {
  const CameraIntrinsics k = IntrinsicsFromList(
      {612.5, 598.75, 331.25, 247.5, -0.21, 0.043, 0.0015, -0.001, -0.0042});
  EXPECT_EQ(k.fx, 612.5);
  EXPECT_EQ(k.fy, 598.75);
  EXPECT_EQ(k.cx, 331.25);
  EXPECT_EQ(k.cy, 247.5);
  EXPECT_EQ(k.k1, -0.21);
  EXPECT_EQ(k.k2, 0.043);
  EXPECT_EQ(k.p1, 0.0015);
  EXPECT_EQ(k.p2, -0.001);
  EXPECT_EQ(k.k3, -0.0042);
}

// --equidistant K1,K2,K3,K4 rectifies with the equidistant model: a ray at
// angle theta from the axis lands at radius
// theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
// in normalized coordinates. K: fx 400, fy 380, cx 330, cy 250; D = (0.1,
// -0.05, 0.02, -0.01). The rectified pixel (530, 155) is the normalized
// ray (0.5, -0.25): r = sqrt(0.3125) = 0.559017, theta = atan r =
// 0.509740, theta^2 = 0.259834, theta^4 = 0.067514, theta^6 = 0.017542,
// theta^8 = 0.004558, so theta_d = 0.509740 * (1 + 0.025983 - 0.003376 +
// 0.000351 - 0.000046) = 0.521419 and the ray scales by theta_d / r =
// 0.932743: it is read from u = 330 + 400 * 0.5 * 0.932743 = 516.549,
// v = 250 - 380 * 0.25 * 0.932743 = 161.389. The Brown-Conrady model with
// the same four numbers as (k1, k2, p1, p2) reads it from (530.023,
// 156.770); k1 and k2 swapped, from (511.288, 163.888).
TEST(RecordingEvalInputs, EquidistantRectificationUsesTheFisheyeModel) {
  CameraIntrinsics k;
  k.fx = 400;
  k.fy = 380;
  k.cx = 330;
  k.cy = 250;
  cv::Mat map1, map2;
  RectifyMaps(k, std::array<double, 4>{0.1, -0.05, 0.02, -0.01}, {}, 640, 480,
              &map1, &map2);
  ASSERT_FALSE(map1.empty());
  cv::Mat x, y;
  cv::convertMaps(map1, map2, x, y, CV_32FC1);
  // The fixed-point maps resolve 1/32 px.
  EXPECT_NEAR(x.at<float>(155, 530), 516.549, 0.05);
  EXPECT_NEAR(y.at<float>(155, 530), 161.389, 0.05);
}

}  // namespace
}  // namespace talos::vision::evaluation
