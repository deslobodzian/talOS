// A recording (image files plus their timeline) plays through the
// CameraSource interface into the unmodified AprilTag pipeline, stamped on the
// recording's own timeline. Frames are rendered by the repo's field-sim
// renderer and written to TEST_TMPDIR; no third-party footage is checked in.

#include <gtest/gtest.h>

#include <atomic>
#include <cfenv>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/process/process.h"
#include "talOS/vision/field_sim/sim_camera.h"
#include "talOS/vision/field_sim/tag_patterns.h"
#include "talOS/vision/field_sim/tag_rasterizer.h"
#include "talOS/vision/pipeline.h"
#include "talOS/vision/playback/image_sequence.h"
#include "talOS/vision/playback/recorded_source.h"

namespace talos::vision::playback {
namespace {

constexpr double kTagSize = 0.1651;
constexpr int kTagId = 7;
constexpr int kWidth = 640;
constexpr int kHeight = 480;

FieldLayout MakeLayout() {
  FieldLayout layout(kTagSize);
  Eigen::Matrix3d facing_robot;
  facing_robot << -1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0;
  layout.SetTagPose(kTagId, talos::geometry::SE3<double>(
                                talos::geometry::SO3<double>(facing_robot),
                                Eigen::Vector3d(3.5, 2.0, 0.5)));
  return layout;
}

field_sim::SimCameraView MakeCamera() {
  field_sim::SimCameraView camera;
  camera.intrinsics.fx = 500.0;
  camera.intrinsics.fy = 500.0;
  camera.intrinsics.cx = 320.0;
  camera.intrinsics.cy = 240.0;
  camera.intrinsics.image_width = kWidth;
  camera.intrinsics.image_height = kHeight;
  camera.mounting = field_sim::MountFromXyzYpr(0.0, 0.0, 0.5, 0.0, 0.0, 0.0);
  return camera;
}

// A fresh recording directory under TEST_TMPDIR.
std::filesystem::path NewDirectory(const std::string& name) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  const auto dir = std::filesystem::path(tmp ? tmp : "/tmp") / name;
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir;
}

// Writes `file` in `dir`: the tag as seen from robot x = `robot_x_m`.
void RenderFrame(const std::filesystem::path& dir, const std::string& file,
                 double robot_x_m) {
  std::map<int, field_sim::TagPattern> patterns;
  std::string error;
  ASSERT_TRUE(field_sim::LoadTag36h11Patterns(&patterns, &error)) << error;
  std::vector<std::uint8_t> gray;
  std::vector<field_sim::SimTagDetection> visible;
  ASSERT_EQ(field_sim::RenderInstantaneousFieldView(
                MakeLayout(), patterns, MakeCamera(),
                field_sim::RobotPoseOnField(robot_x_m, 2.0, 0.0), kTagSize, {},
                &gray, &visible),
            1);
  const cv::Mat image(kHeight, kWidth, CV_8UC1, gray.data());
  ASSERT_TRUE(cv::imwrite((dir / file).string(), image));
}

void WriteTimeline(const std::filesystem::path& dir, const std::string& text) {
  std::ofstream(dir / kTimestampsFile) << text;
}

TEST(ImageSequenceTest, TimelineComesFromTimestampsFileElseFromFps) {
  const auto dir = NewDirectory("timeline");
  RenderFrame(dir, "b.png", 1.0);
  RenderFrame(dir, "a.png", 2.0);
  std::string error;
  {
    SCOPED_TRACE("fps, file-name order");
    const auto sequence = ImageSequence::Open(dir, 20.0, &error);
    ASSERT_TRUE(sequence) << error;
    ASSERT_EQ(sequence->size(), 2u);
    EXPECT_EQ((*sequence)[0].path.filename(), "a.png");
    EXPECT_EQ((*sequence)[1].pts_ns, 50'000'000);
    EXPECT_FALSE(ImageSequence::Open(dir, 0.0, &error));
  }
  {
    SCOPED_TRACE("timestamps.csv: its order, its clock, rebased to 0");
    WriteTimeline(dir,
                  "file,pts_ns\nb.png,1520527958463478167\n"
                  "a.png,1520527958530000000\n");
    const auto sequence = ImageSequence::Open(dir, 0.0, &error);
    ASSERT_TRUE(sequence) << error;
    ASSERT_EQ(sequence->size(), 2u);
    EXPECT_EQ((*sequence)[0].path.filename(), "b.png");
    EXPECT_EQ((*sequence)[0].pts_ns, 0);
    EXPECT_EQ((*sequence)[1].pts_ns, 66'521'833);
    EXPECT_EQ(sequence->origin_ns(), 1520527958463478167);
  }
}

TEST(ImageSequenceTest, RejectsATimelineThatGoesBackOrLeavesTheDirectory) {
  const auto dir = NewDirectory("bad_timeline");
  RenderFrame(dir, "a.png", 2.0);
  RenderFrame(dir, "b.png", 2.0);
  for (const auto& [name, text] :
       std::vector<std::pair<std::string, std::string>>{
           {"not increasing", "a.png,10\nb.png,10\n"},
           {"path out of the directory", "a.png,0\n../b.png,10\n"},
           {"missing file", "a.png,0\nc.png,10\n"}}) {
    SCOPED_TRACE(name);
    WriteTimeline(dir, text);
    std::string error;
    EXPECT_FALSE(ImageSequence::Open(dir, 30.0, &error));
    EXPECT_NE(error.find(kTimestampsFile), std::string::npos) << error;
  }
}

// The frames reach a consumer in order, at their recorded times (offset by
// the instant playback starts), and the unmodified pipeline decodes them.
TEST(RecordedCameraSourceTest,
     ManualPlaybackDeliversEachFrameAtItsRecordedTime) {
  const auto dir = NewDirectory("manual");
  RenderFrame(dir, "0.png", 1.5);
  RenderFrame(dir, "1.png", 2.0);
  RenderFrame(dir, "2.png", 2.5);
  // Uneven gaps: 30 ms, then 45 ms.
  WriteTimeline(dir, "0.png,1000000000\n1.png,1030000000\n2.png,1075000000\n");
  CameraSourceConfig config;
  config.camera_id = 3;
  config.device_path = std::string(kRecordingDevicePrefix) + dir.string();
  config.width = kWidth;
  config.height = kHeight;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);

  PipelineConfig pipeline_config;
  pipeline_config.intrinsics = MakeCamera().intrinsics;
  pipeline_config.mounting = MakeCamera().mounting;
  pipeline_config.layout = MakeLayout();
  AprilTagPipeline pipeline(pipeline_config);
  struct Delivered {
    std::int64_t stamp_ns;
    double range_m;
  };
  std::vector<Delivered> delivered;
  source.SetFrameCallback([&](const Frame& frame) {
    EXPECT_EQ(frame.timestamp_kind(), TimestampKind::kPresentation);
    const auto result = pipeline.ProcessFrame(frame);
    ASSERT_EQ(result.detections.size(), 1u);
    ASSERT_EQ(result.detections[0].tag_id, kTagId);
    ASSERT_TRUE(result.detections[0].valid);
    delivered.push_back({frame.capture_timestamp_ns(),
                         result.detections[0].T_camera_tag.translation().z()});
  });
  ASSERT_TRUE(source.Start());

  constexpr std::int64_t kStart = 5'000'000'000;
  EXPECT_EQ(source.DeliverUntil(kStart), 1u);
  EXPECT_EQ(source.DeliverUntil(kStart + 29'999'999), 0u);
  EXPECT_EQ(source.DeliverUntil(kStart + 30'000'000), 1u);
  EXPECT_EQ(source.DeliverUntil(kStart + 75'000'000), 1u);
  ASSERT_EQ(delivered.size(), 3u);
  EXPECT_EQ(delivered[0].stamp_ns, kStart);
  EXPECT_EQ(delivered[1].stamp_ns, kStart + 30'000'000);
  EXPECT_EQ(delivered[2].stamp_ns, kStart + 75'000'000);
  // Recorded order: the robot approached the tag, 2.0 m, 1.5 m, 1.0 m away.
  EXPECT_NEAR(delivered[0].range_m, 2.0, 0.05);
  EXPECT_NEAR(delivered[2].range_m, 1.0, 0.05);
  // The camera goes away one mean frame period (37.5 ms) after the last
  // frame, not with it: a consumer that sees the disconnect discards the
  // frame it has not processed yet, so the last frame would be lost.
  EXPECT_TRUE(source.IsConnected());
  EXPECT_EQ(source.DeliverUntil(kStart + 112'499'999), 0u);
  EXPECT_TRUE(source.IsConnected());
  EXPECT_EQ(source.DeliverUntil(kStart + 112'500'000), 0u);
  EXPECT_FALSE(source.IsConnected());
}

TEST(RecordedCameraSourceTest, RecordingOfAnotherSizeFailsStartWithItsSize) {
  const auto dir = NewDirectory("size");
  RenderFrame(dir, "0.png", 2.0);
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = 1280;
  config.height = 720;
  config.fps = 30;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
  std::vector<std::pair<ConnectionState, std::string>> reports;
  source.SetConnectionCallback(
      [&](ConnectionState state, std::string_view reason) {
        reports.emplace_back(state, std::string(reason));
      });
  EXPECT_FALSE(source.Start());
  EXPECT_FALSE(source.IsConnected());
  EXPECT_FALSE(source.IsRunning());
  EXPECT_EQ(source.frame_count(), 0u);
  ASSERT_EQ(reports.size(), 1u);
  EXPECT_EQ(reports[0].first, ConnectionState::kError);
  EXPECT_NE(reports[0].second.find("640x480"), std::string::npos)
      << reports[0].second;
}

// REQ-DEV-49: a camera that sets no size plays a recording at the
// recording's own 640x480; a pipeline calibrated at exactly twice that
// (1280x960, fx = fy = 1000) drops and counts every frame instead of
// decoding it at the wrong scale.
TEST(RecordedCameraSourceTest, PipelineDropsARecordingNotAtItsCalibratedSize) {
  const auto dir = NewDirectory("calibrated_size");
  RenderFrame(dir, "0.png", 2.0);
  RenderFrame(dir, "1.png", 1.5);
  WriteTimeline(dir, "0.png,0\n1.png,30000000\n");
  CameraSourceConfig config;
  config.device_path = std::string(kRecordingDevicePrefix) + dir.string();
  config.width = 0;
  config.height = 0;
  config.fps = 30;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
  std::string reason;
  source.SetConnectionCallback(
      [&](ConnectionState, std::string_view message) { reason = message; });

  PipelineConfig pipeline_config;
  pipeline_config.intrinsics = MakeCamera().intrinsics;
  pipeline_config.intrinsics.fx *= 2;
  pipeline_config.intrinsics.fy *= 2;
  pipeline_config.intrinsics.cx *= 2;
  pipeline_config.intrinsics.cy *= 2;
  pipeline_config.intrinsics.image_width = 2 * kWidth;
  pipeline_config.intrinsics.image_height = 2 * kHeight;
  pipeline_config.mounting = MakeCamera().mounting;
  pipeline_config.layout = MakeLayout();
  AprilTagPipeline pipeline(pipeline_config);
  int delivered = 0;
  source.SetFrameCallback([&](const Frame& frame) {
    ++delivered;
    const auto result = pipeline.ProcessFrame(frame);
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.detections.empty());
  });
  ASSERT_TRUE(source.Start()) << reason;

  constexpr std::int64_t kStart = 5'000'000'000;
  EXPECT_EQ(source.DeliverUntil(kStart), 1u);
  EXPECT_EQ(source.DeliverUntil(kStart + 30'000'000), 1u);
  EXPECT_EQ(delivered, 2);
  EXPECT_EQ(pipeline.frame_size_rejected_count(), 2u);
}

TEST(RecordedCameraSourceTest,
     FailedStartOnCorruptFirstFrameLeavesFrameCountZero) {
  const auto dir = NewDirectory("corrupt_first");
  std::ofstream(dir / "0.png") << "not a valid png";
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.fps = 30.0;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
  EXPECT_FALSE(source.Start());
  EXPECT_FALSE(source.IsRunning());
  EXPECT_FALSE(source.IsConnected());
  EXPECT_EQ(source.frame_count(), 0u);
}

TEST(RecordedCameraSourceTest,
     FinishClearsRunningAndAllowsStopOrRestartFromDisconnectCallback) {
  const auto dir = NewDirectory("eof_disconnect");
  RenderFrame(dir, "0.png", 2.0);
  WriteTimeline(dir, "0.png,0\n");

  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kWidth;
  config.height = kHeight;
  config.fps = 1000.0;  // 1 ms end period for fast deterministic EOF.

  // Calling Stop() from the worker's disconnect callback must not self-join,
  // and Finish() must clear IsRunning().
  {
    RecordedCameraSource source(config,
                                RecordedCameraSource::Pacing::kRealtime);
    std::mutex mu;
    std::condition_variable cv;
    bool disconnected = false;
    bool running_in_callback = true;
    source.SetConnectionCallback([&](ConnectionState state, std::string_view) {
      if (state != ConnectionState::kDisconnected) return;
      running_in_callback = source.IsRunning();
      source.Stop();
      {
        std::lock_guard lock(mu);
        disconnected = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnected; }));
    }
    EXPECT_FALSE(running_in_callback);
    EXPECT_FALSE(source.IsRunning());
    EXPECT_FALSE(source.IsConnected());
    source.Stop();
  }

  // Calling Start() from the disconnect callback reopens without self-join.
  {
    RecordedCameraSource source(config,
                                RecordedCameraSource::Pacing::kRealtime);
    std::mutex mu;
    std::condition_variable cv;
    int disconnects = 0;
    bool restarted = false;
    source.SetConnectionCallback([&](ConnectionState state, std::string_view) {
      if (state != ConnectionState::kDisconnected) return;
      {
        std::lock_guard lock(mu);
        ++disconnects;
        if (disconnects == 1) {
          restarted = source.Start();
        }
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnects >= 2; }));
    }
    EXPECT_TRUE(restarted);
    source.Stop();
    EXPECT_FALSE(source.IsRunning());
    EXPECT_FALSE(source.IsConnected());
  }
}

TEST(ImageSequenceTest, RejectsNegativeAndOverflowingTimestamps) {
  const auto dir = NewDirectory("overflow_timeline");
  RenderFrame(dir, "a.png", 2.0);
  RenderFrame(dir, "b.png", 2.0);
  for (const auto& [name, text] :
       std::vector<std::pair<std::string, std::string>>{
           {"negative pts", "a.png,-1\nb.png,10\n"},
           {"int64_min pts", "a.png,-9223372036854775808\nb.png,10\n"},
           {"overflowing pts on first line",
            "a.png,99999999999999999999999\nb.png,10\n"},
           {"overflowing pts on second line",
            "a.png,0\nb.png,99999999999999999999999\n"}}) {
    SCOPED_TRACE(name);
    WriteTimeline(dir, text);
    std::string error;
    EXPECT_FALSE(ImageSequence::Open(dir, 30.0, &error));
    EXPECT_FALSE(error.empty());
  }
  std::filesystem::remove(dir / kTimestampsFile);
  std::string error;
  std::feclearexcept(FE_ALL_EXCEPT);
  EXPECT_FALSE(ImageSequence::Open(dir, 1e-12, &error));
  EXPECT_EQ(std::fetestexcept(FE_INVALID), 0);
  EXPECT_FALSE(error.empty());
}

TEST(RecordedCameraSourceTest, FrameCallbackCanMutateCallbacksWithoutDeadlock) {
  const auto dir = NewDirectory("reentrant_cb");
  RenderFrame(dir, "0.png", 1.5);
  RenderFrame(dir, "1.png", 2.0);
  WriteTimeline(dir, "0.png,0\n1.png,30000000\n");
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kWidth;
  config.height = kHeight;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);

  int first_calls = 0;
  int second_calls = 0;
  source.SetFrameCallback([&](const Frame&) {
    ++first_calls;
    source.SetConnectionCallback([](ConnectionState, std::string_view) {});
    source.SetFrameCallback([&](const Frame&) { ++second_calls; });
  });
  ASSERT_TRUE(source.Start());
  EXPECT_EQ(source.DeliverUntil(1'000'000'000), 1u);
  EXPECT_EQ(source.DeliverUntil(1'030'000'000), 1u);
  EXPECT_EQ(first_calls, 1);
  EXPECT_EQ(second_calls, 1);
}

// REQ-RT-10: the recorded camera source's realtime playback thread runs at
// background priority below every loop thread.
TEST(RecordedCameraSourceTest, RealtimePlaybackThreadRunsAtBackgroundPriority) {
  const auto dir = NewDirectory("rt_bg");
  RenderFrame(dir, "0.png", 2.0);
  WriteTimeline(dir, "0.png,0\n");
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kWidth;
  config.height = kHeight;
  config.fps = 30.0;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kRealtime);

  std::mutex mu;
  std::condition_variable cv;
  bool delivered = false;
  bool is_background = false;
  source.SetFrameCallback([&](const Frame&) {
    const bool bg = talos::process::ThreadIsBackground();
    {
      std::lock_guard lock(mu);
      is_background = bg;
      delivered = true;
    }
    cv.notify_one();
  });
  ASSERT_TRUE(source.Start());
  {
    std::unique_lock lock(mu);
    // 10 s hang bound (docs/TESTING.md §6.3).
    ASSERT_TRUE(
        cv.wait_for(lock, std::chrono::seconds{10}, [&] { return delivered; }));
  }
  source.Stop();
  EXPECT_TRUE(is_background);
}

TEST(ImageSequenceTest, RejectsOverlongFilenamesAndSeededCsvMutationsSafely) {
  const auto dir = NewDirectory("fuzz_timeline");
  RenderFrame(dir, "a.png", 2.0);
  std::string error;

  // Filenames exceeding NAME_MAX must return nullopt rather than throwing.
  const std::string overlong_name(300, 'a');
  WriteTimeline(dir, "file,pts_ns\n" + overlong_name + ".png,1000\n");
  EXPECT_FALSE(ImageSequence::Open(dir, 30.0, &error));
  EXPECT_FALSE(error.empty());

  // Symlink loops in the recording directory must not throw filesystem_error.
  std::error_code ec;
  std::filesystem::create_symlink("loop.png", dir / "loop.png", ec);
  WriteTimeline(dir, "loop.png,1000\n");
  EXPECT_FALSE(ImageSequence::Open(dir, 30.0, &error));
  std::filesystem::remove(dir / "loop.png", ec);

  // Deterministic seeded mutations of timestamps.csv must never throw or crash.
  const std::string seed_csv =
      "file,pts_ns\na.png,1000000000\na.png,1030000000\n";
  uint32_t state = 0x706c6179U;
  auto next = [&] {
    state = state * 1664525U + 1013904223U;
    return state;
  };
  for (int iter = 0; iter < 128; ++iter) {
    std::string mutated = seed_csv;
    const int edits = 1 + static_cast<int>(next() % 5);
    for (int e = 0; e < edits; ++e) {
      const std::size_t pos = next() % (mutated.size() + 1);
      switch (next() % 3) {
        case 0:
          if (pos < mutated.size()) {
            mutated[pos] = static_cast<char>(next() & 0xffU);
          }
          break;
        case 1:
          mutated.insert(pos, 1, static_cast<char>(next() & 0xffU));
          break;
        case 2:
          if (pos < mutated.size()) mutated.erase(pos, 1);
          break;
        default:
          break;
      }
    }
    WriteTimeline(dir, mutated);
    (void)ImageSequence::Open(dir, 30.0, &error);
  }
}

TEST(RecordedCameraSourceTest, LargeTimestampsDoNotOverflowInt64) {
  const auto dir = NewDirectory("large_pts");
  RenderFrame(dir, "0.png", 1.5);
  RenderFrame(dir, "1.png", 2.0);
  WriteTimeline(dir, "0.png,0\n1.png,9223372036854775807\n");

  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kWidth;
  config.height = kHeight;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
  std::size_t delivered = 0;
  source.SetFrameCallback([&](const Frame&) { ++delivered; });
  ASSERT_TRUE(source.Start());
  EXPECT_EQ(source.DeliverUntil(0), 1u);
  EXPECT_EQ(source.DeliverUntil(std::numeric_limits<std::int64_t>::max() - 10),
            0u);
  EXPECT_EQ(source.DeliverUntil(std::numeric_limits<std::int64_t>::max()), 1u);
  EXPECT_EQ(delivered, 2u);
  source.Stop();

  // Anchoring at near-INT64_MAX must also never overflow int64_t.
  ASSERT_TRUE(source.Start());
  EXPECT_EQ(source.DeliverUntil(std::numeric_limits<std::int64_t>::max() - 10),
            1u);
  EXPECT_EQ(source.DeliverUntil(std::numeric_limits<std::int64_t>::max()), 0u);
  EXPECT_EQ(delivered, 3u);
  source.Stop();

  // WaitSliceNs caps each condition_variable::wait_for slice so INT64_MAX
  // never overflows steady_clock::now() + rel_time and spins.
  EXPECT_EQ(WaitSliceNs(100, 100), 0);
  EXPECT_EQ(WaitSliceNs(200, 100), 0);
  EXPECT_EQ(WaitSliceNs(100, 250), 150);
  EXPECT_EQ(
      WaitSliceNs(1'000'000'000LL, std::numeric_limits<std::int64_t>::max()),
      kMaxWaitSliceNs);
  EXPECT_EQ(WaitSliceNs(-10, std::numeric_limits<std::int64_t>::max()),
            kMaxWaitSliceNs);

  // Realtime playback with an INT64_MAX second frame delivers frame 0, sleeps
  // cleanly without overflow, and stops immediately when Stop() is called.
  RecordedCameraSource rt_source(config,
                                 RecordedCameraSource::Pacing::kRealtime);
  std::mutex mu;
  std::condition_variable cv;
  bool got_first = false;
  rt_source.SetFrameCallback([&](const Frame&) {
    {
      std::lock_guard lock(mu);
      got_first = true;
    }
    cv.notify_one();
  });
  ASSERT_TRUE(rt_source.Start());
  {
    std::unique_lock lock(mu);
    ASSERT_TRUE(
        cv.wait_for(lock, std::chrono::seconds{10}, [&] { return got_first; }));
  }
  rt_source.Stop();
  EXPECT_FALSE(rt_source.IsRunning());
}

void WriteSolidGrayFrame(const std::filesystem::path& dir,
                         const std::string& file, int width, int height,
                         std::uint8_t value) {
  const cv::Mat image(height, width, CV_8UC1, cv::Scalar(value));
  ASSERT_TRUE(cv::imwrite((dir / file).string(), image));
}

TEST(RecordedCameraSourceTest, FrameCallbackStartReturnsFalseCleanly) {
  constexpr int kSmallW = 16;
  constexpr int kSmallH = 16;
  const auto dir = NewDirectory("frame_cb_start");
  WriteSolidGrayFrame(dir, "0.png", kSmallW, kSmallH, 42);
  WriteSolidGrayFrame(dir, "1.png", kSmallW, kSmallH, 84);
  WriteTimeline(dir, "0.png,0\n1.png,5000000\n");

  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kSmallW;
  config.height = kSmallH;
  config.fps = 200.0;

  // Realtime mode: calling Start() from FrameCallback must fail cleanly
  // without freeing sequence_ or corrupting playback pixels.
  {
    RecordedCameraSource source(config,
                                RecordedCameraSource::Pacing::kRealtime);
    std::mutex mu;
    std::condition_variable cv;
    int frames = 0;
    bool restart_ok = true;
    bool restart_after_stop_ok = true;
    bool saw_error = false;
    bool disconnected = false;
    source.SetConnectionCallback([&](ConnectionState state, std::string_view) {
      std::lock_guard lock(mu);
      if (state == ConnectionState::kError) saw_error = true;
      if (state == ConnectionState::kDisconnected) {
        disconnected = true;
        cv.notify_one();
      }
    });
    source.SetFrameCallback([&](const Frame& frame) {
      ASSERT_EQ(frame.width(), static_cast<uint32_t>(kSmallW));
      ASSERT_EQ(frame.height(), static_cast<uint32_t>(kSmallH));
      ASSERT_NE(frame.data(), nullptr);
      ASSERT_EQ(frame.size(), static_cast<size_t>(kSmallW) * kSmallH);
      int idx = 0;
      {
        std::lock_guard lock(mu);
        idx = frames++;
      }
      if (idx == 0) {
        const bool ok = source.Start();
        std::lock_guard lock(mu);
        restart_ok = ok;
      }
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnected; }));
    }
    source.Stop();
    EXPECT_FALSE(restart_ok);
    EXPECT_TRUE(saw_error);
    EXPECT_GE(frames, 1);

    // Even after calling Stop() inside FrameCallback, Start() inside the same
    // FrameCallback must still return false.
    bool got_frame = false;
    source.SetConnectionCallback({});
    source.SetFrameCallback([&](const Frame&) {
      source.Stop();
      const bool ok = source.Start();
      {
        std::lock_guard lock(mu);
        restart_after_stop_ok = ok;
        got_frame = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return got_frame; }));
    }
    source.Stop();
    EXPECT_FALSE(restart_after_stop_ok);
    EXPECT_FALSE(source.IsRunning());
  }

  // Manual mode: calling Start() inside FrameCallback returns false and leaves
  // the current sequence intact for subsequent frames.
  {
    RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
    int frames = 0;
    bool restart_ok = true;
    source.SetFrameCallback([&](const Frame& frame) {
      EXPECT_EQ(frame.size(), static_cast<size_t>(kSmallW) * kSmallH);
      if (frames++ == 0) {
        restart_ok = source.Start();
      }
    });
    ASSERT_TRUE(source.Start());
    EXPECT_EQ(source.DeliverUntil(1'000'000), 1u);
    EXPECT_FALSE(restart_ok);
    EXPECT_EQ(source.DeliverUntil(6'000'000), 1u);
    EXPECT_EQ(frames, 2);
    source.Stop();
  }
}

TEST(RecordedCameraSourceTest,
     ConcurrentStartStopCurrentModeAndFrameCountAreSafe) {
  constexpr int kSmallW = 16;
  constexpr int kSmallH = 16;
  const auto dir = NewDirectory("concurrent_lifecycle");
  WriteSolidGrayFrame(dir, "0.png", kSmallW, kSmallH, 10);
  WriteSolidGrayFrame(dir, "1.png", kSmallW, kSmallH, 20);
  WriteTimeline(dir, "0.png,0\n1.png,10000000\n");

  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = 0;
  config.height = 0;
  config.fps = 100.0;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kRealtime);

  std::atomic<int> frames_seen{0};
  source.SetFrameCallback([&](const Frame& frame) {
    if (frame.data() != nullptr && frame.size() > 0) {
      frames_seen.fetch_add(1, std::memory_order_relaxed);
    }
  });

  std::atomic<bool> done{false};
  std::thread observer([&] {
    while (!done.load(std::memory_order_acquire)) {
      const CameraMode mode = source.CurrentMode();
      EXPECT_TRUE(mode.width == 0u ||
                  mode.width == static_cast<uint32_t>(kSmallW));
      EXPECT_TRUE(mode.height == 0u ||
                  mode.height == static_cast<uint32_t>(kSmallH));
      const std::size_t count = source.frame_count();
      EXPECT_TRUE(count == 0u || count == 2u);
      (void)source.IsRunning();
      (void)source.IsConnected();
      std::this_thread::yield();
    }
  });

  auto lifecycle_worker = [&](bool stop_every_other) {
    for (int i = 0; i < 20; ++i) {
      EXPECT_TRUE(source.Start());
      if (!stop_every_other || (i % 2 == 0)) {
        source.Stop();
      }
    }
  };

  std::thread t1(lifecycle_worker, false);
  std::thread t2(lifecycle_worker, true);
  t1.join();
  t2.join();
  done.store(true, std::memory_order_release);
  observer.join();

  source.Stop();
  EXPECT_FALSE(source.IsRunning());
  EXPECT_FALSE(source.IsConnected());
}

TEST(RecordedCameraSourceTest, FrameCallbackStopHaltsBeforeDecodingNextFrame) {
  constexpr int kSmallW = 16;
  constexpr int kSmallH = 16;
  const auto dir = NewDirectory("stop_before_next_decode");
  WriteSolidGrayFrame(dir, "0.png", kSmallW, kSmallH, 64);
  // Corrupt second frame: if Play() or DeliverUntil() tries to decode frame 1
  // after FrameCallback calls Stop(), Decode() will fail and increment
  // dropped_frames().
  std::ofstream(dir / "1.png") << "not a valid png";
  WriteTimeline(dir, "0.png,0\n1.png,10000000000\n");

  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kSmallW;
  config.height = kSmallH;
  config.fps = 30.0;

  // Realtime mode.
  {
    RecordedCameraSource source(config,
                                RecordedCameraSource::Pacing::kRealtime);
    std::mutex mu;
    std::condition_variable cv;
    int delivered = 0;
    source.SetFrameCallback([&](const Frame&) {
      source.Stop();
      {
        std::lock_guard lock(mu);
        ++delivered;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return delivered >= 1; }));
    }
    source.Stop();
    EXPECT_EQ(delivered, 1);
    EXPECT_EQ(source.dropped_frames(), 0u);
    EXPECT_FALSE(source.IsRunning());
    EXPECT_FALSE(source.IsConnected());
  }

  // Manual mode: both frames are due in one DeliverUntil() call.
  {
    WriteTimeline(dir, "0.png,0\n1.png,10000000\n");
    RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
    int delivered = 0;
    source.SetFrameCallback([&](const Frame&) {
      ++delivered;
      source.Stop();
    });
    ASSERT_TRUE(source.Start());
    EXPECT_EQ(source.DeliverUntil(100'000'000), 1u);
    EXPECT_EQ(delivered, 1);
    EXPECT_EQ(source.dropped_frames(), 0u);
    EXPECT_FALSE(source.IsRunning());
    EXPECT_FALSE(source.IsConnected());
  }
}

// Realtime playback skips a frame whose time passed by more than one mean
// frame period before its decode, and counts it dropped; one late by exactly
// a period is still delivered, at its own time. Frames 0..3 at 0, 1, 2 and
// 3 ms (period 1 ms) play on a test clock that frame 0's delivery moves
// `late_ns` past the start, so frame 1 (due 1 ms) and, past 3 ms, frame 2
// (due 2 ms) are late; frame 3's delivery moves the clock to the end.
TEST(RecordedCameraSourceTest, RealtimeSkipsAFrameMoreThanOnePeriodLate) {
  constexpr int kSmallW = 16;
  constexpr int kSmallH = 16;
  constexpr std::int64_t kStart = 7'000'000'000;
  constexpr std::int64_t kPeriod = 1'000'000;
  const auto dir = NewDirectory("realtime_late");
  for (int i = 0; i < 4; ++i) {
    WriteSolidGrayFrame(dir, std::to_string(i) + ".png", kSmallW, kSmallH,
                        static_cast<std::uint8_t>(40 * i));
  }
  WriteTimeline(dir, "0.png,0\n1.png,1000000\n2.png,2000000\n3.png,3000000\n");
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kSmallW;
  config.height = kSmallH;

  struct Row {
    const char* name;
    std::int64_t late_ns;
    std::vector<std::uint64_t> delivered;
    std::uint64_t dropped;
  };
  for (const Row& row : {
           // Frame 2 is late by exactly one period: delivered.
           Row{"clock at 3 ms", 3 * kPeriod, {0, 2, 3}, 1},
           // One nanosecond more: frame 2 is skipped too.
           Row{"clock at 3 ms + 1 ns", 3 * kPeriod + 1, {0, 3}, 2},
       }) {
    SCOPED_TRACE(row.name);
    std::atomic<std::int64_t> now{kStart};
    RecordedCameraSource source(config, RecordedCameraSource::Pacing::kRealtime,
                                [&now] { return now.load(); });
    std::mutex mu;
    std::condition_variable cv;
    std::vector<std::uint64_t> delivered;
    std::vector<std::int64_t> stamps;
    bool ended = false;
    source.SetFrameCallback([&](const Frame& frame) {
      if (frame.sequence_number() == 0) now = kStart + row.late_ns;
      if (frame.sequence_number() == 3) now = kStart + 4 * kPeriod;
      std::lock_guard lock(mu);
      delivered.push_back(frame.sequence_number());
      stamps.push_back(frame.capture_timestamp_ns());
    });
    source.SetConnectionCallback([&](ConnectionState state, std::string_view) {
      if (state != ConnectionState::kDisconnected) return;
      {
        std::lock_guard lock(mu);
        ended = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source.Start());
    {
      std::unique_lock lock(mu);
      // 10 s hang bound (docs/TESTING.md §6.3); the test clock sets every
      // frame's time.
      ASSERT_TRUE(
          cv.wait_for(lock, std::chrono::seconds{10}, [&] { return ended; }));
    }
    source.Stop();
    EXPECT_EQ(delivered, row.delivered);
    EXPECT_EQ(source.dropped_frames(), row.dropped);
    ASSERT_EQ(stamps.size(), delivered.size());
    for (std::size_t i = 0; i < stamps.size(); ++i) {
      EXPECT_EQ(stamps[i],
                kStart + static_cast<std::int64_t>(delivered[i]) * kPeriod)
          << "frame " << delivered[i];
    }
  }
}

// A frame that does not decode is not delivered and counts as dropped; the
// frames around it play on.
TEST(RecordedCameraSourceTest, UndecodableFrameIsSkippedAndCountedDropped) {
  constexpr int kSmallW = 16;
  constexpr int kSmallH = 16;
  const auto dir = NewDirectory("undecodable_middle");
  WriteSolidGrayFrame(dir, "0.png", kSmallW, kSmallH, 10);
  std::ofstream(dir / "1.png") << "not a valid png";
  WriteSolidGrayFrame(dir, "2.png", kSmallW, kSmallH, 30);
  WriteTimeline(dir, "0.png,0\n1.png,10000000\n2.png,20000000\n");
  CameraSourceConfig config;
  config.device_path = dir.string();
  config.width = kSmallW;
  config.height = kSmallH;
  RecordedCameraSource source(config, RecordedCameraSource::Pacing::kManual);
  std::vector<std::uint64_t> delivered;
  source.SetFrameCallback([&](const Frame& frame) {
    delivered.push_back(frame.sequence_number());
  });
  ASSERT_TRUE(source.Start());
  EXPECT_EQ(source.DeliverUntil(0), 1u);
  EXPECT_EQ(source.DeliverUntil(20'000'000), 1u);
  EXPECT_EQ(delivered, (std::vector<std::uint64_t>{0, 2}));
  EXPECT_EQ(source.dropped_frames(), 1u);
}

}  // namespace
}  // namespace talos::vision::playback
