// recording_eval's calibration inputs (README.md in this directory): the
// --intrinsics list, a PhotonVision calibration JSON, and the maps that
// rectify an --equidistant or --opencv-distortion recording before
// detection.

#pragma once

#include <array>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/vision/calibration.h"
#include "talOS/vision/field_sim/json_parser.h"
#include "talOS/vision/localization.h"

namespace talos::vision::evaluation {

// --intrinsics FX,FY,CX,CY[,K1,K2,P1,P2,K3]: 4 to 9 values, the distortion
// in OpenCV's (k1, k2, p1, p2, k3) order; missing coefficients are 0.
// `v` holds at least 4 values.
inline CameraIntrinsics IntrinsicsFromList(const std::vector<double>& v) {
  CameraIntrinsics k;
  k.fx = v.at(0);
  k.fy = v.at(1);
  k.cx = v.at(2);
  k.cy = v.at(3);
  if (v.size() > 4) k.k1 = v[4];
  if (v.size() > 5) k.k2 = v[5];
  if (v.size() > 6) k.p1 = v[6];
  if (v.size() > 7) k.p2 = v[7];
  if (v.size() > 8) k.k3 = v[8];
  return k;
}

struct PhotonVisionCalibration {
  CameraIntrinsics intrinsics;
  // Every coefficient of a rational (more than 5 coefficient) model, to be
  // rectified with OpenCV; empty for a 5-coefficient model, which is in
  // `intrinsics`.
  std::vector<double> opencv_distortion;
};

// A PhotonVision calibration export: OpenCV matrices as
// {"cameraIntrinsics": {"data": [9 row-major K entries]}, "distCoeffs":
// {"data": [k1, k2, p1, p2, k3(, k4, k5, k6, ...)]}}. nullopt, with
// *error set, for anything else.
inline std::optional<PhotonVisionCalibration> ParsePhotonVisionCalibration(
    std::string_view text, std::string* error) {
  field_sim::JsonValue json;
  if (!field_sim::ParseJson(std::string(text), &json, error)) {
    return std::nullopt;
  }
  const auto* k = json.Find("cameraIntrinsics");
  const auto* d = json.Find("distCoeffs");
  const auto* kd = k ? k->Find("data") : nullptr;
  const auto* dd = d ? d->Find("data") : nullptr;
  if (!kd || kd->arr.size() != 9 || !dd || dd->arr.size() < 5) {
    *error = "--photonvision-calibration: no cameraIntrinsics/distCoeffs data";
    return std::nullopt;
  }
  for (const auto& elem : kd->arr) {
    if (elem.type != field_sim::JsonValue::Type::kNumber ||
        !std::isfinite(elem.number)) {
      *error = "--photonvision-calibration: non-numeric cameraIntrinsics";
      return std::nullopt;
    }
  }
  for (const auto& elem : dd->arr) {
    if (elem.type != field_sim::JsonValue::Type::kNumber ||
        !std::isfinite(elem.number)) {
      *error = "--photonvision-calibration: non-numeric distCoeffs";
      return std::nullopt;
    }
  }
  PhotonVisionCalibration out;
  CameraIntrinsics& c = out.intrinsics;
  c.fx = kd->arr[0].number;
  c.cx = kd->arr[2].number;
  c.fy = kd->arr[4].number;
  c.cy = kd->arr[5].number;
  if (dd->arr.size() == 5) {
    c.k1 = dd->arr[0].number;
    c.k2 = dd->arr[1].number;
    c.p1 = dd->arr[2].number;
    c.p2 = dd->arr[3].number;
    c.k3 = dd->arr[4].number;
  } else {
    // The rational model (k4..k6) is beyond the pipeline's
    // Brown-Conrady: rectify with OpenCV instead.
    out.opencv_distortion.reserve(dd->arr.size());
    for (const auto& v : dd->arr) out.opencv_distortion.push_back(v.number);
  }
  if (!c.IsValid()) {
    *error = "--photonvision-calibration: invalid cameraIntrinsics";
    return std::nullopt;
  }
  return out;
}

// Maps (for cv::remap) from a pinhole image with k's fx, fy, cx and cy to
// the recording: an equidistant (Kalibr pinhole-equi) fisheye with
// coefficients (k1, k2, k3, k4) when `equidistant` is set, else OpenCV's
// model with `opencv_distortion` when that is nonempty. Both maps are left
// empty when neither is given.
inline void RectifyMaps(const CameraIntrinsics& k,
                        const std::optional<std::array<double, 4>>& equidistant,
                        const std::vector<double>& opencv_distortion, int width,
                        int height, cv::Mat* map1, cv::Mat* map2) {
  const cv::Matx33d K(k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  if (equidistant) {
    const cv::Vec4d D((*equidistant)[0], (*equidistant)[1], (*equidistant)[2],
                      (*equidistant)[3]);
    cv::fisheye::initUndistortRectifyMap(K, D, cv::Matx33d::eye(), K,
                                         cv::Size(width, height), CV_16SC2,
                                         *map1, *map2);
  } else if (!opencv_distortion.empty()) {
    cv::initUndistortRectifyMap(K, opencv_distortion, cv::Matx33d::eye(), K,
                                cv::Size(width, height), CV_16SC2, *map1,
                                *map2);
  }
}

// Returns the field rectangle when both dimensions are finite and positive,
// or std::nullopt for off-field evaluation (--aprilgrid, --detect-only, or a
// layout without field dimensions).
inline std::optional<FieldBounds> FieldBoundsFromDims(double length_m,
                                                      double width_m) {
  if (std::isfinite(length_m) && length_m > 0.0 && std::isfinite(width_m) &&
      width_m > 0.0) {
    return FieldBounds{length_m, width_m};
  }
  return std::nullopt;
}

// True when `recording_eval` counts `estimate` as published: delegates to
// `AcceptPoseEstimate` (localization.h) so evaluation enforces the same
// validity, translation/rotation finiteness, reprojection, and std-dev gates
// as the camera node and frame replay. When `field_bounds` is empty (off-field
// mode), only the field-rectangle bounds are omitted.
inline bool ShouldPublishEstimate(const RobotPoseEstimate& estimate,
                                  const PoseValidationOptions& validation,
                                  std::optional<FieldBounds> field_bounds) {
  return AcceptPoseEstimate(estimate, validation, field_bounds);
}

}  // namespace talos::vision::evaluation
