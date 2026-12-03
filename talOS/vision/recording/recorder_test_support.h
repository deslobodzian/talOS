#pragma once

// Fixtures shared by the frame recorder's tests (recorder_test.cc, its fast
// cases, and recorder_real_clock_test.cc, the cases that wait on the writer
// thread): a camera context, a frame record, a 4x2 gray frame and a fixture
// owning a per-process output directory under the test's temporary directory.

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/vision/frame.h"
#include "talOS/vision/recording/recording.h"

namespace talos::vision::recording::recorder_test {

inline CameraContext MakeContext() {
  CameraContext ctx;
  ctx.camera = "test_camera";
  ctx.width = 4;
  ctx.height = 2;
  ctx.intrinsics = {.fx = 500.0,
                    .fy = 501.0,
                    .cx = 320.0,
                    .cy = 240.0,
                    .k1 = 0.1,
                    .k2 = 0.2,
                    .p1 = 0.01,
                    .p2 = 0.02,
                    .k3 = 0.0};
  ctx.mounting = {.x_m = 1.0,
                  .y_m = 2.0,
                  .z_m = 3.0,
                  .roll_rad = 0.1,
                  .pitch_rad = 0.2,
                  .yaw_rad = 0.3};
  ctx.detector = {.backend = "cpu",
                  .decimate = 2.0,
                  .threads = 2,
                  .sigma = 0.0,
                  .refine_edges = true,
                  .hamming_threshold = 1,
                  .min_decision_margin = 30.0};
  return ctx;
}

inline FrameRecord MakeRecord(std::uint64_t capture_ns,
                              std::string_view reason) {
  FrameRecord r;
  r.capture_ns = capture_ns;
  r.reason = std::string{reason};
  DetectionRecord d;
  d.tag_id = 7;
  d.hamming = 0;
  d.decision_margin = 55.0;
  d.corners_px = {0, 0, 1, 0, 1, 1, 0, 1};
  d.valid = true;
  d.reprojection_error_px = 0.25;
  d.ambiguity = 0.1;
  r.detections.push_back(d);
  r.observation = {.valid = true,
                   .x_m = 1.0,
                   .y_m = 2.0,
                   .yaw_rad = 0.1,
                   .x_std_m = 0.02,
                   .y_std_m = 0.02,
                   .yaw_std_rad = 0.03,
                   .tag_count = 1};
  r.truth = TruthRecord{1.0, 2.0, 0.1};
  return r;
}

inline Frame MakeGrayFrame() {
  std::vector<std::uint8_t> data(8, 128);
  return Frame{0,
               0,
               0,
               talos::event::MonotonicTime::from_nanos(0),
               4,
               2,
               4,
               PixelFormat::kGray8,
               std::move(data)};
}

class RecorderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::path{::testing::TempDir()} /
           ("talos_recorder_" + std::to_string(::getpid()));
    std::filesystem::remove_all(dir_);
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }
  std::filesystem::path dir_;
};

}  // namespace talos::vision::recording::recorder_test
