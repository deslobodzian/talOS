// Replay applies detector overrides to recorded frames rendered without a robot
// dependency, preserving valid observations unless the quality gate rejects
// them.

#include "talOS/vision/recording/replay.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "talOS/vision/field_sim/field_layout_loader.h"
#include "talOS/vision/field_sim/sim_camera.h"
#include "talOS/vision/field_sim/tag_patterns.h"
#include "talOS/vision/field_sim/tag_rasterizer.h"
#include "talOS/vision/localization.h"
#include "talOS/vision/pipeline.h"
#include "talOS/vision/recording/recorder.h"
#include "talOS/vision/recording/recording.h"

namespace talos::vision::recording {
namespace {

using talos::event::MonotonicTime;

constexpr double kTagSize = 0.1651;
constexpr int kTagId = 7;
constexpr int kWidth = 640;
constexpr int kHeight = 480;

field_sim::FieldLayoutData MakeLayout() {
  field_sim::FieldLayoutData data;
  data.layout.set_default_tag_size_m(kTagSize);
  data.dims.length_m = 16.0;
  data.dims.width_m = 8.0;
  Eigen::Matrix3d upright;
  upright << -1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0;
  data.layout.SetTagPose(kTagId, talos::geometry::SE3<double>(
                                     talos::geometry::SO3<double>(upright),
                                     Eigen::Vector3d(3.5, 2.0, 0.5)));
  return data;
}

field_sim::SimCameraView MakeCamera() {
  field_sim::SimCameraView cam;
  cam.intrinsics.fx = 500.0;
  cam.intrinsics.fy = 500.0;
  cam.intrinsics.cx = 320.0;
  cam.intrinsics.cy = 240.0;
  cam.intrinsics.image_width = kWidth;
  cam.intrinsics.image_height = kHeight;
  cam.mounting = field_sim::MountFromXyzYpr(0.0, 0.0, 0.5, 0.0, 0.0, 0.0);
  cam.max_range_m = 8.0;
  return cam;
}

// Render and record a clear tag with a valid observation.
void RecordTagFrame(FrameRecorder& recorder,
                    std::map<int, field_sim::TagPattern>* patterns) {
  const auto layout = MakeLayout();
  const auto camera = MakeCamera();
  const auto pose = field_sim::RobotPoseOnField(2.0, 2.0, 0.0);

  std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
  field_sim::RenderScratch scratch;
  const int painted = field_sim::RenderInstantaneousFieldView(
      layout.layout, *patterns, camera, pose, kTagSize,
      field_sim::SimRenderOptions{}, &gray, &scratch.detections);
  ASSERT_GT(painted, 0);

  PipelineConfig config;
  config.backend_name = "cpu";
  config.intrinsics = camera.intrinsics;
  config.mounting = camera.mounting;
  config.layout = layout.layout;
  AprilTagPipeline pipeline{config};

  Frame frame{0,
              0,
              0,
              MonotonicTime::from_nanos(0),
              kWidth,
              kHeight,
              kWidth,
              PixelFormat::kGray8,
              std::move(gray)};
  PipelineResult result = pipeline.ProcessFrame(frame);
  std::vector<TagDetection3D> detections = result.detections;
  AnnotateDetectionReasons(detections, layout.layout, 8.0,
                           config.validation_options);

  FrameRecord record;
  record.capture_ns = static_cast<std::uint64_t>(1'000'000);
  record.observation.valid = true;
  record.observation.x_m = 2.0;
  record.observation.y_m = 2.0;
  record.observation.yaw_rad = 0.0;
  record.observation.x_std_m = 0.02;
  record.observation.y_std_m = 0.02;
  record.observation.yaw_std_rad = 0.03;
  record.observation.tag_count = static_cast<int>(detections.size());
  for (const auto& d : detections) {
    DetectionRecord dr;
    dr.tag_id = d.tag_id;
    dr.hamming = d.hamming;
    dr.decision_margin = d.decision_margin;
    dr.corners_px = d.corners;
    dr.valid = d.valid && d.reject_reason.empty();
    dr.reprojection_error_px = d.reprojection_error;
    dr.ambiguity = d.ambiguity;
    dr.reject_reason = d.reject_reason.empty()
                           ? std::optional<std::string>{}
                           : std::optional<std::string>{d.reject_reason};
    record.detections.push_back(std::move(dr));
  }
  record.truth = TruthRecord{2.0, 2.0, 0.0};
  record.reason = std::string{FrameReason(record)};
  recorder.Record(frame, record);
}

class ReplayTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::path{::testing::TempDir()} /
           ("talos_replay_" + std::to_string(::getpid()));
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
    ASSERT_TRUE(field_sim::LoadTag36h11Patterns(&patterns_, &error_)) << error_;
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }

  std::filesystem::path dir_;
  std::map<int, field_sim::TagPattern> patterns_;
  std::string error_;
};

TEST_F(ReplayTest, RaisingMinDecisionMarginReducesValidDetections) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.sample_hz = 1e12;
  opts.rejected_hz = 1e12;
  opts.context.camera = "test_camera";
  opts.context.width = kWidth;
  opts.context.height = kHeight;
  opts.context.intrinsics = MakeCamera().intrinsics;
  opts.context.mounting = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
  opts.context.detector = {.backend = "cpu",
                           .decimate = 1.0,
                           .threads = 1,
                           .sigma = 0.0,
                           .refine_edges = true,
                           .hamming_threshold = 1,
                           .min_decision_margin = 30.0};
  {
    FrameRecorder recorder{std::move(opts)};
    RecordTagFrame(recorder, &patterns_);
  }

  const auto layout = MakeLayout();
  ReplayStats default_stats;
  std::string error;
  ASSERT_TRUE(ReplayFrames(dir_.string(), layout, DetectorOverrides{},
                           &default_stats, &error))
      << error;
  EXPECT_EQ(default_stats.frames, 1u);
  EXPECT_EQ(default_stats.valid_before, 1u);
  EXPECT_EQ(default_stats.valid_after, 1u);
  EXPECT_GT(default_stats.rejections_after["(valid)"], 0u);

  DetectorOverrides high;
  high.min_decision_margin = 1000.0;  // maximum allowed, rejects any real tag
  ReplayStats high_stats;
  ASSERT_TRUE(ReplayFrames(dir_.string(), layout, high, &high_stats, &error))
      << error;
  EXPECT_EQ(high_stats.rejections_after["(valid)"], 0u);
  EXPECT_GT(high_stats.rejections_after["decision_margin"], 0u);
}

TEST_F(ReplayTest, HugeFiniteYawDoesNotHangWrapAngle) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.sample_hz = 1e12;
  opts.rejected_hz = 1e12;
  opts.context.camera = "test_camera";
  opts.context.width = kWidth;
  opts.context.height = kHeight;
  opts.context.intrinsics = MakeCamera().intrinsics;
  opts.context.mounting = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
  opts.context.detector = {.backend = "cpu",
                           .decimate = 1.0,
                           .threads = 1,
                           .sigma = 0.0,
                           .refine_edges = true,
                           .hamming_threshold = 1,
                           .min_decision_margin = 30.0};
  {
    FrameRecorder recorder{std::move(opts)};
    std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight,
                                   128);
    Frame frame{0,
                0,
                0,
                MonotonicTime::from_nanos(0),
                kWidth,
                kHeight,
                kWidth,
                PixelFormat::kGray8,
                std::move(gray)};
    FrameRecord record;
    record.capture_ns = 1'000'000;
    record.reason = "sampled";
    record.observation.valid = true;
    record.observation.x_m = 2.0;
    record.observation.y_m = 2.0;
    record.observation.yaw_rad = 1e20;
    record.truth = TruthRecord{2.0, 2.0, 0.0};
    ASSERT_TRUE(recorder.Record(frame, record));
  }

  ReplayStats stats;
  std::string error;
  ASSERT_TRUE(ReplayFrames(dir_.string(), MakeLayout(), DetectorOverrides{},
                           &stats, &error))
      << error;
  EXPECT_EQ(stats.frames, 1u);
  EXPECT_TRUE(std::isfinite(stats.rms_yaw_before));
  EXPECT_LE(stats.rms_yaw_before, 3.15);
}

TEST_F(ReplayTest, MissingOrNonDirectoryFramesPathReturnsError) {
  ReplayStats stats;
  std::string error;
  EXPECT_FALSE(ReplayFrames((dir_ / "missing").string(), MakeLayout(),
                            DetectorOverrides{}, &stats, &error));
  EXPECT_FALSE(error.empty());

  const auto file_path = dir_ / "not_a_dir";
  std::ofstream(file_path) << "hello";
  error.clear();
  EXPECT_FALSE(ReplayFrames(file_path.string(), MakeLayout(),
                            DetectorOverrides{}, &stats, &error));
  EXPECT_FALSE(error.empty());
}

TEST_F(ReplayTest,
       ReplaysMultipleFramesReusingAndRebuildingPipelineAcrossContexts) {
  constexpr int kOddWidth = 643;
  constexpr int kOddHeight = 480;
  const auto layout = MakeLayout();
  auto camera = MakeCamera();
  camera.intrinsics.image_width = kOddWidth;
  camera.intrinsics.image_height = kOddHeight;
  const auto pose = field_sim::RobotPoseOnField(2.0, 2.0, 0.0);

  std::vector<std::uint8_t> gray(static_cast<std::size_t>(kOddWidth) *
                                 kOddHeight);
  field_sim::RenderScratch scratch;
  const int painted = field_sim::RenderInstantaneousFieldView(
      layout.layout, patterns_, camera, pose, kTagSize,
      field_sim::SimRenderOptions{}, &gray, &scratch.detections);
  ASSERT_GT(painted, 0);

  const Frame frame{0,
                    0,
                    0,
                    MonotonicTime::from_nanos(0),
                    kOddWidth,
                    kOddHeight,
                    kOddWidth,
                    PixelFormat::kGray8,
                    std::move(gray)};

  auto make_opts = [&](double min_margin) {
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.sample_hz = 1e12;
    opts.rejected_hz = 1e12;
    opts.context.camera = "test_camera";
    opts.context.width = kOddWidth;
    opts.context.height = kOddHeight;
    opts.context.intrinsics = camera.intrinsics;
    opts.context.mounting = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
    opts.context.detector = {.backend = "cpu",
                             .decimate = 1.0,
                             .threads = 1,
                             .sigma = 0.0,
                             .refine_edges = true,
                             .hamming_threshold = 1,
                             .min_decision_margin = min_margin};
    return opts;
  };

  auto make_rec = [&](std::uint64_t ts) {
    FrameRecord r;
    r.capture_ns = ts;
    r.reason = "sampled";
    r.observation.valid = true;
    r.observation.x_m = 2.0;
    r.observation.y_m = 2.0;
    r.observation.yaw_rad = 0.0;
    r.truth = TruthRecord{2.0, 2.0, 0.0};
    return r;
  };

  // Two frames with identical context (exercise cached pipeline reuse).
  {
    FrameRecorder recorder{make_opts(30.0)};
    ASSERT_TRUE(recorder.Record(frame, make_rec(1'000'000)));
  }
  {
    FrameRecorder recorder{make_opts(30.0)};
    ASSERT_TRUE(recorder.Record(frame, make_rec(2'000'000)));
  }
  // Third frame with higher min_decision_margin (exercise pipeline rebuild).
  {
    FrameRecorder recorder{make_opts(1000.0)};
    ASSERT_TRUE(recorder.Record(frame, make_rec(3'000'000)));
  }

  ReplayStats stats;
  std::string error;
  ASSERT_TRUE(
      ReplayFrames(dir_.string(), layout, DetectorOverrides{}, &stats, &error))
      << error;
  EXPECT_EQ(stats.frames, 3u);
  EXPECT_EQ(stats.valid_after, 2u);
  EXPECT_EQ(stats.rejections_after["(valid)"], 2u);
  EXPECT_EQ(stats.rejections_after["decision_margin"], 1u);
}

// REQ-DEV-49: a pipeline refuses frames off its calibration's size, and the
// sidecar, not the intrinsics, carries that size as the camera's width and
// height. A sidecar without them is refused, naming the frame, rather than
// replayed at a size taken from the image.
TEST_F(ReplayTest, SidecarWithoutCameraSizeIsRefused) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.sample_hz = 1e12;
  opts.context.camera = "test_camera";
  opts.context.width = kWidth;
  opts.context.height = kHeight;
  opts.context.intrinsics = MakeCamera().intrinsics;
  opts.context.detector = {.backend = "cpu"};
  {
    FrameRecorder recorder{std::move(opts)};
    Frame frame{0,
                0,
                0,
                MonotonicTime::from_nanos(0),
                kWidth,
                kHeight,
                kWidth,
                PixelFormat::kGray8,
                std::vector<std::uint8_t>(
                    static_cast<std::size_t>(kWidth) * kHeight, 128)};
    FrameRecord record;
    record.capture_ns = 1'000'000;
    record.reason = "sampled";
    ASSERT_TRUE(recorder.Record(frame, record));
  }

  // Strip the camera's width and height from the one sidecar written.
  std::filesystem::path sidecar;
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    if (entry.path().extension() == ".json") {
      sidecar = entry.path();
    }
  }
  ASSERT_FALSE(sidecar.empty());
  std::string json;
  {
    std::ifstream in(sidecar);
    json.assign(std::istreambuf_iterator<char>{in}, {});
  }
  const std::string size = ",\"width\":" + std::to_string(kWidth) +
                           ",\"height\":" + std::to_string(kHeight);
  const std::size_t at = json.find(size);
  ASSERT_NE(at, std::string::npos) << json;
  json.erase(at, size.size());
  std::ofstream(sidecar, std::ios::trunc) << json;

  ReplayStats stats;
  std::string error;
  EXPECT_FALSE(ReplayFrames(dir_.string(), MakeLayout(), DetectorOverrides{},
                            &stats, &error));
  EXPECT_EQ(error,
            sidecar.stem().string() + ".json: no camera width and height");
  EXPECT_EQ(stats.frames, 0u);
}

// Replay's RMS is per axis over the truth frames: before from each recorded
// observation, after from its own re-detection, as sqrt(sum of squared
// error / frames). Two frames record one image, the robot rendered at
// (2.25, 2.0) with yaw 0.1 rad, under different truths, so every axis has
// its own error and the truth's x, y and yaw differ:
//   frame 1: truth (2.1, 1.55, -0.2), recorded (2.4, 1.15, 0.3)
//   frame 2: truth (1.8, 1.95, -0.3), recorded (1.7, 2.15, -0.4)
// Before (exact: no detection involved): x errors 0.3, -0.1 -> sqrt(0.05) =
// 0.2236; y -0.4, 0.2 -> sqrt(0.1) = 0.3162; yaw 0.5, -0.1 -> sqrt(0.13) =
// 0.3606. Dividing by frames + 1 gives x 0.1826; x and y swapped, x 0.7159.
// After, from the render pose: x 0.15, 0.45 -> sqrt(0.1125) = 0.3354; y
// 0.45, 0.05 -> sqrt(0.1025) = 0.3202; yaw 0.3, 0.4 -> sqrt(0.125) =
// 0.3536. x and y swapped give x 0.1581 and y 0.5385, the yaw's sign
// flipped 0.1581: each at least 0.18 away. The re-detection lands within
// 0.01 of the render on every axis, so the tolerance is 0.03.
TEST_F(ReplayTest, RmsIsPerAxisAgainstTruthBeforeAndAfter) {
  // A second tag beside tag 7 makes the re-detection a multi-tag solve: one
  // tag's yaw here is off by several hundredths of a radian.
  auto layout = MakeLayout();
  layout.layout.SetTagPose(
      kTagId + 1,
      talos::geometry::SE3<double>(layout.layout.GetTagPose(kTagId)->rotation(),
                                   Eigen::Vector3d(3.5, 2.5, 0.5)));
  const auto camera = MakeCamera();
  std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
  field_sim::RenderScratch scratch;
  ASSERT_GT(field_sim::RenderInstantaneousFieldView(
                layout.layout, patterns_, camera,
                field_sim::RobotPoseOnField(2.25, 2.0, 0.1), kTagSize,
                field_sim::SimRenderOptions{}, &gray, &scratch.detections),
            0);
  const Frame frame{0,
                    0,
                    0,
                    MonotonicTime::from_nanos(0),
                    kWidth,
                    kHeight,
                    kWidth,
                    PixelFormat::kGray8,
                    std::move(gray)};
  struct Sample {
    std::uint64_t capture_ns;
    TruthRecord truth;
    double x_m, y_m, yaw_rad;
  };
  for (const Sample& sample :
       {Sample{1'000'000, {2.1, 1.55, -0.2}, 2.4, 1.15, 0.3},
        Sample{2'000'000, {1.8, 1.95, -0.3}, 1.7, 2.15, -0.4}}) {
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.sample_hz = 1e12;
    opts.context.camera = "test_camera";
    opts.context.width = kWidth;
    opts.context.height = kHeight;
    opts.context.intrinsics = camera.intrinsics;
    opts.context.mounting = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
    opts.context.detector = {.backend = "cpu"};
    FrameRecord record;
    record.capture_ns = sample.capture_ns;
    record.reason = "sampled";
    record.observation.valid = true;
    record.observation.x_m = sample.x_m;
    record.observation.y_m = sample.y_m;
    record.observation.yaw_rad = sample.yaw_rad;
    record.truth = sample.truth;
    // One pair per recorder: its destructor finishes the pair in progress.
    FrameRecorder recorder{std::move(opts)};
    ASSERT_TRUE(recorder.Record(frame, record));
  }

  ReplayStats stats;
  std::string error;
  ASSERT_TRUE(
      ReplayFrames(dir_.string(), layout, DetectorOverrides{}, &stats, &error))
      << error;
  ASSERT_EQ(stats.truth_frames, 2u);
  ASSERT_EQ(stats.valid_after, 2u);
  EXPECT_NEAR(stats.rms_x_before, std::sqrt(0.05), 1e-9);
  EXPECT_NEAR(stats.rms_y_before, std::sqrt(0.1), 1e-9);
  EXPECT_NEAR(stats.rms_yaw_before, std::sqrt(0.13), 1e-9);
  EXPECT_NEAR(stats.rms_x_after, std::sqrt(0.1125), 0.03);
  EXPECT_NEAR(stats.rms_y_after, std::sqrt(0.1025), 0.03);
  EXPECT_NEAR(stats.rms_yaw_after, std::sqrt(0.125), 0.03);
}

// Guards: non-default PoseSolverOptions recorded in the sidecar survive record
// -> replay and govern SolveMultiTagRobotPose. A robot elevated 0.45 m above
// the floor viewing two tags is accepted under the default floor prior
// (floor_z_std_m = 0.05 m), whereas a tight floor prior (floor_z_std_m =
// 0.001 m, floor_tilt_std_rad = 0.001 rad) in CameraContext::solver pulls the
// joint solve down to z = 0 and rejects the frame on reprojection error.
// Stripping "solver" (legacy sidecar) still parses and replays using default
// PoseSolverOptions{}, accepting the frame with low RMS error (not failing or
// zero-initializing solver noise into kInvalidCovariance).
TEST_F(ReplayTest, RecordedSolverOptionsSurviveReplayAndLegacySidecarsDefault) {
  auto layout = MakeLayout();
  layout.layout.SetTagPose(
      kTagId + 1,
      talos::geometry::SE3<double>(layout.layout.GetTagPose(kTagId)->rotation(),
                                   Eigen::Vector3d(3.5, 2.5, 0.5)));
  const auto camera = MakeCamera();
  const talos::geometry::SE3<double> elevated_pose(
      talos::geometry::SO3<double>::Identity(),
      Eigen::Vector3d(2.0, 2.25, 0.45));

  std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
  field_sim::RenderScratch scratch;
  ASSERT_GT(field_sim::RenderInstantaneousFieldView(
                layout.layout, patterns_, camera, elevated_pose, kTagSize,
                field_sim::SimRenderOptions{}, &gray, &scratch.detections),
            0);
  const Frame frame{0,
                    0,
                    0,
                    MonotonicTime::from_nanos(0),
                    kWidth,
                    kHeight,
                    kWidth,
                    PixelFormat::kGray8,
                    std::move(gray)};

  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.sample_hz = 1e12;
  opts.rejected_hz = 1e12;
  opts.context.camera = "test_camera";
  opts.context.width = kWidth;
  opts.context.height = kHeight;
  opts.context.intrinsics = camera.intrinsics;
  opts.context.mounting = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
  opts.context.detector = {.backend = "cpu"};
  opts.context.solver.floor_z_std_m = 0.001;
  opts.context.solver.floor_tilt_std_rad = 0.001;

  FrameRecord record;
  record.capture_ns = 1'000'000;
  record.reason = "sampled";
  record.observation.valid = false;
  record.truth = TruthRecord{2.0, 2.25, 0.0};
  {
    FrameRecorder recorder{std::move(opts)};
    ASSERT_TRUE(recorder.Record(frame, record));
  }

  ReplayStats tight_stats;
  std::string error;
  ASSERT_TRUE(ReplayFrames(dir_.string(), layout, DetectorOverrides{},
                           &tight_stats, &error))
      << error;
  EXPECT_EQ(tight_stats.frames, 1u);
  EXPECT_EQ(tight_stats.valid_after, 0u);

  // Strip the "solver" section to simulate a legacy sidecar written before
  // solver options were recorded: replay must succeed using default
  // PoseSolverOptions{}, accepting the frame near the elevated pose.
  std::filesystem::path sidecar;
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    if (entry.path().extension() == ".json") {
      sidecar = entry.path();
    }
  }
  ASSERT_FALSE(sidecar.empty());
  std::string json;
  {
    std::ifstream in(sidecar);
    json.assign(std::istreambuf_iterator<char>{in}, {});
  }
  const std::size_t start = json.find(",\"solver\":{");
  ASSERT_NE(start, std::string::npos) << json;
  const std::size_t end = json.find('}', start);
  ASSERT_NE(end, std::string::npos) << json;
  json.erase(start, end - start + 1);
  std::ofstream(sidecar, std::ios::trunc) << json;

  ReplayStats legacy_stats;
  error.clear();
  ASSERT_TRUE(ReplayFrames(dir_.string(), layout, DetectorOverrides{},
                           &legacy_stats, &error))
      << error;
  EXPECT_EQ(legacy_stats.frames, 1u);
  EXPECT_EQ(legacy_stats.valid_after, 1u);
  EXPECT_LT(legacy_stats.rms_x_after, 0.05);
  EXPECT_LT(legacy_stats.rms_y_after, 0.05);
}

}  // namespace
}  // namespace talos::vision::recording
