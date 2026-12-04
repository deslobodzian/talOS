#include "talOS/vision/recording/recorder.h"

#include <gtest/gtest.h>
#if defined(__linux__)
#include <poll.h>
#include <sched.h>
#include <sys/inotify.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

#include <array>
#include <atomic>
#include <cerrno>
#include <cfenv>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "talOS/process/process.h"
#include "talOS/vision/frame.h"
#include "talOS/vision/recording/recorder_test_support.h"
#include "talOS/vision/recording/recording.h"

namespace talos::vision::recording {
namespace {

using recorder_test::MakeContext;
using recorder_test::MakeGrayFrame;
using recorder_test::MakeRecord;
using recorder_test::RecorderTest;
using talos::event::MonotonicTime;

TEST_F(RecorderTest, RejectsMismatchedSizeAndNullDataWithoutWriting) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  FrameRecorder rec{std::move(opts)};
  const Frame wrong_size{0, 0, 0, MonotonicTime::from_nanos(0), 8, 4};
  const Frame null_data{0,
                        0,
                        0,
                        MonotonicTime::from_nanos(0),
                        4,
                        2,
                        4,
                        PixelFormat::kGray8,
                        std::shared_ptr<const std::vector<std::uint8_t>>{}};
  ASSERT_EQ(null_data.data(), nullptr);
  EXPECT_FALSE(rec.Record(wrong_size, MakeRecord(0, "sampled")));
  EXPECT_FALSE(rec.Record(null_data, MakeRecord(0, "sampled")));
  EXPECT_EQ(rec.dropped(), 2u);
  EXPECT_EQ(rec.recorded(), 0u);
  EXPECT_TRUE(std::filesystem::is_empty(dir_));
}

TEST_F(RecorderTest, ConstructorReportsUncreatableDirectory) {
  std::filesystem::create_directories(dir_);
  const auto blocker = dir_ / "file";
  std::ofstream{blocker} << "not a directory";
  FrameRecorder::Options opts;
  opts.output_dir = blocker / "frames";
  opts.context = MakeContext();
  EXPECT_THROW(FrameRecorder{std::move(opts)},
               std::filesystem::filesystem_error);
}

TEST_F(RecorderTest, SerializeRecordEmitsTheStudioContract) {
  const CameraContext ctx = MakeContext();
  FrameRecord r = MakeRecord(1234567890, "sampled");
  // One invalid detection, with a reason, plus the valid one.
  DetectionRecord bad;
  bad.tag_id = 8;
  bad.hamming = 2;
  bad.decision_margin = 5.0;
  bad.valid = false;
  bad.reject_reason = "hamming";
  r.detections.push_back(bad);

  const std::string json = SerializeRecord(ctx, r);
  // capture_ns is a bare integer literal, never quoted and never a float.
  EXPECT_NE(json.find("\"capture_ns\":1234567890"), std::string::npos);
  EXPECT_EQ(json.find("\"capture_ns\":\"1234567890\""), std::string::npos);
  EXPECT_EQ(json.find("\"capture_ns\":1234567890.0"), std::string::npos);
  // Integer fields are integer literals.
  EXPECT_NE(json.find("\"format_version\":1"), std::string::npos);
  EXPECT_NE(json.find("\"threads\":2"), std::string::npos);
  EXPECT_NE(json.find("\"hamming_threshold\":1"), std::string::npos);
  EXPECT_NE(json.find("\"tag_id\":7"), std::string::npos);
  EXPECT_NE(json.find("\"width\":4"), std::string::npos);
  EXPECT_NE(json.find("\"height\":2"), std::string::npos);
  // Every detection carries a reject_reason: null when valid, a string
  // otherwise.
  EXPECT_NE(json.find("\"reject_reason\":null"), std::string::npos);
  EXPECT_NE(json.find("\"reject_reason\":\"hamming\""), std::string::npos);
  // Truth is an object here, not null.
  EXPECT_NE(json.find("\"truth\":{\"x_m\":1"), std::string::npos);

  // Parses back with all contract fields intact.
  CameraContext parsed_ctx;
  FrameRecord parsed;
  std::string error;
  ASSERT_TRUE(ParseRecord(json, &parsed_ctx, &parsed, &error)) << error;
  EXPECT_EQ(parsed_ctx.camera, "test_camera");
  EXPECT_EQ(parsed_ctx.width, 4);
  EXPECT_EQ(parsed_ctx.height, 2);
  EXPECT_DOUBLE_EQ(parsed_ctx.intrinsics.fx, 500.0);
  EXPECT_DOUBLE_EQ(parsed_ctx.mounting.yaw_rad, 0.3);
  EXPECT_EQ(parsed_ctx.detector.threads, 2);
  EXPECT_DOUBLE_EQ(parsed_ctx.detector.decimate, 2.0);
  EXPECT_EQ(parsed.capture_ns, 1234567890u);
  EXPECT_EQ(parsed.reason, "sampled");
  ASSERT_EQ(parsed.detections.size(), 2u);
  EXPECT_TRUE(parsed.detections[0].valid);
  EXPECT_FALSE(parsed.detections[0].reject_reason.has_value());
  EXPECT_FALSE(parsed.detections[1].valid);
  const auto& reject_reason = parsed.detections[1].reject_reason;
  if (!reject_reason.has_value()) {
    FAIL() << "missing rejection reason";
  }
  EXPECT_EQ(*reject_reason, "hamming");
  EXPECT_TRUE(parsed.observation.valid);
  EXPECT_EQ(parsed.observation.tag_count, 1);
  if (!parsed.truth.has_value()) {
    FAIL() << "missing truth";
  }
  EXPECT_DOUBLE_EQ(parsed.truth->x_m, 1.0);

  // Absent truth is an explicit null, not a missing key.
  r.truth.reset();
  EXPECT_NE(SerializeRecord(ctx, r).find("\"truth\":null"), std::string::npos);
}

// Every sidecar field survives SerializeRecord then ParseRecord. Each field
// holds its own value (no two equal, none a default; doubles exact in %.17g)
// so a key read into its neighbour fails, and the pairs a swap in both the
// writer and the reader would hide (fx/fy, cx/cy, width/height, roll/pitch,
// x/y) are also checked in the text, each value under its own key, as
// Studio and the robot's tools read the file. CameraIntrinsics'
// image_width and image_height are not in the sidecar; its width and height
// are.
TEST_F(RecorderTest, SidecarRoundTripsEveryFieldUnderItsOwnKey) {
  CameraContext ctx;
  ctx.camera = "front_left";
  ctx.width = 1280;
  ctx.height = 800;
  ctx.intrinsics = {.fx = 612.5,
                    .fy = 611.25,
                    .cx = 321.75,
                    .cy = 243.125,
                    .k1 = 0.0625,
                    .k2 = -0.03125,
                    .p1 = 0.0078125,
                    .p2 = -0.00390625,
                    .k3 = 0.015625};
  ctx.mounting = {.x_m = 0.375,
                  .y_m = -0.1875,
                  .z_m = 0.5625,
                  .roll_rad = 0.046875,
                  .pitch_rad = -0.21875,
                  .yaw_rad = 1.5};
  ctx.detector = {.backend = "metal",
                  .decimate = 1.75,
                  .threads = 3,
                  .sigma = 0.8125,
                  .refine_edges = false,
                  .hamming_threshold = 2,
                  .min_decision_margin = 42.5};
  ctx.solver = {.pixel_std_px = 0.625,
                .floor_z_std_m = 0.1875,
                .floor_tilt_std_rad = 0.125,
                .huber_delta_px = 3.5,
                .min_xy_std_m = 0.03125,
                .min_yaw_std_rad = 0.0625,
                .mount_angle_std_rad = 0.0234375,
                .mount_translation_std_m = 0.015625};
  FrameRecord rec;
  rec.capture_ns = 98765432123456789u;
  rec.reason = "rejected";
  rec.detections.push_back({.tag_id = 11,
                            .hamming = 1,
                            .decision_margin = 37.5,
                            .corners_px = {10.5f, 20.25f, 30.75f, 40.125f,
                                           50.5f, 60.25f, 70.75f, 80.125f},
                            .valid = false,
                            .reprojection_error_px = 2.25,
                            .ambiguity = 0.4375,
                            .reject_reason = "ambiguity"});
  rec.detections.push_back({.tag_id = 23,
                            .hamming = 0,
                            .decision_margin = 88.5,
                            .corners_px = {110.5f, 120.25f, 130.75f, 140.125f,
                                           150.5f, 160.25f, 170.75f, 180.125f},
                            .valid = true,
                            .reprojection_error_px = 0.3125,
                            .ambiguity = 0.15625,
                            .reject_reason = std::nullopt});
  rec.observation = {.valid = true,
                     .x_m = 3.25,
                     .y_m = 5.75,
                     .yaw_rad = -2.5,
                     .x_std_m = 0.09375,
                     .y_std_m = 0.109375,
                     .yaw_std_rad = 0.140625,
                     .tag_count = 4};
  rec.truth = TruthRecord{3.125, 5.875, -2.4375};

  const std::string json = SerializeRecord(ctx, rec);
  for (const char* key_value : {"\"fx\":612.5",
                                "\"fy\":611.25",
                                "\"cx\":321.75",
                                "\"cy\":243.125",
                                "\"width\":1280",
                                "\"height\":800",
                                "\"roll_rad\":0.046875",
                                "\"pitch_rad\":-0.21875",
                                "\"x_m\":0.375",
                                "\"y_m\":-0.1875",
                                "\"pixel_std_px\":0.625",
                                "\"floor_z_std_m\":0.1875",
                                "\"floor_tilt_std_rad\":0.125",
                                "\"huber_delta_px\":3.5",
                                "\"min_xy_std_m\":0.03125",
                                "\"min_yaw_std_rad\":0.0625",
                                "\"mount_angle_std_rad\":0.0234375",
                                "\"mount_translation_std_m\":0.015625",
                                "\"x_m\":3.25",
                                "\"y_m\":5.75",
                                "\"x_std_m\":0.09375",
                                "\"y_std_m\":0.109375",
                                "\"x_m\":3.125",
                                "\"y_m\":5.875"}) {
    EXPECT_NE(json.find(key_value), std::string::npos)
        << key_value << " not in " << json;
  }

  CameraContext c;
  FrameRecord r;
  std::string error;
  ASSERT_TRUE(ParseRecord(json, &c, &r, &error)) << error;
  EXPECT_EQ(c.camera, ctx.camera);
  EXPECT_EQ(c.width, ctx.width);
  EXPECT_EQ(c.height, ctx.height);
  EXPECT_EQ(c.intrinsics.fx, ctx.intrinsics.fx);
  EXPECT_EQ(c.intrinsics.fy, ctx.intrinsics.fy);
  EXPECT_EQ(c.intrinsics.cx, ctx.intrinsics.cx);
  EXPECT_EQ(c.intrinsics.cy, ctx.intrinsics.cy);
  EXPECT_EQ(c.intrinsics.k1, ctx.intrinsics.k1);
  EXPECT_EQ(c.intrinsics.k2, ctx.intrinsics.k2);
  EXPECT_EQ(c.intrinsics.p1, ctx.intrinsics.p1);
  EXPECT_EQ(c.intrinsics.p2, ctx.intrinsics.p2);
  EXPECT_EQ(c.intrinsics.k3, ctx.intrinsics.k3);
  EXPECT_EQ(c.mounting.x_m, ctx.mounting.x_m);
  EXPECT_EQ(c.mounting.y_m, ctx.mounting.y_m);
  EXPECT_EQ(c.mounting.z_m, ctx.mounting.z_m);
  EXPECT_EQ(c.mounting.roll_rad, ctx.mounting.roll_rad);
  EXPECT_EQ(c.mounting.pitch_rad, ctx.mounting.pitch_rad);
  EXPECT_EQ(c.mounting.yaw_rad, ctx.mounting.yaw_rad);
  EXPECT_EQ(c.detector.backend, ctx.detector.backend);
  EXPECT_EQ(c.detector.decimate, ctx.detector.decimate);
  EXPECT_EQ(c.detector.threads, ctx.detector.threads);
  EXPECT_EQ(c.detector.sigma, ctx.detector.sigma);
  EXPECT_EQ(c.detector.refine_edges, ctx.detector.refine_edges);
  EXPECT_EQ(c.detector.hamming_threshold, ctx.detector.hamming_threshold);
  EXPECT_EQ(c.detector.min_decision_margin, ctx.detector.min_decision_margin);
  EXPECT_EQ(c.solver.pixel_std_px, ctx.solver.pixel_std_px);
  EXPECT_EQ(c.solver.floor_z_std_m, ctx.solver.floor_z_std_m);
  EXPECT_EQ(c.solver.floor_tilt_std_rad, ctx.solver.floor_tilt_std_rad);
  EXPECT_EQ(c.solver.huber_delta_px, ctx.solver.huber_delta_px);
  EXPECT_EQ(c.solver.min_xy_std_m, ctx.solver.min_xy_std_m);
  EXPECT_EQ(c.solver.min_yaw_std_rad, ctx.solver.min_yaw_std_rad);
  EXPECT_EQ(c.solver.mount_angle_std_rad, ctx.solver.mount_angle_std_rad);
  EXPECT_EQ(c.solver.mount_translation_std_m,
            ctx.solver.mount_translation_std_m);
  EXPECT_EQ(r.capture_ns, rec.capture_ns);
  EXPECT_EQ(r.reason, rec.reason);
  ASSERT_EQ(r.detections.size(), rec.detections.size());
  for (std::size_t i = 0; i < rec.detections.size(); ++i) {
    SCOPED_TRACE("detection " + std::to_string(i));
    const DetectionRecord& want = rec.detections[i];
    const DetectionRecord& got = r.detections[i];
    EXPECT_EQ(got.tag_id, want.tag_id);
    EXPECT_EQ(got.hamming, want.hamming);
    EXPECT_EQ(got.decision_margin, want.decision_margin);
    EXPECT_EQ(got.corners_px, want.corners_px);
    EXPECT_EQ(got.valid, want.valid);
    EXPECT_EQ(got.reprojection_error_px, want.reprojection_error_px);
    EXPECT_EQ(got.ambiguity, want.ambiguity);
    EXPECT_EQ(got.reject_reason, want.reject_reason);
  }
  EXPECT_EQ(r.observation.valid, rec.observation.valid);
  EXPECT_EQ(r.observation.x_m, rec.observation.x_m);
  EXPECT_EQ(r.observation.y_m, rec.observation.y_m);
  EXPECT_EQ(r.observation.yaw_rad, rec.observation.yaw_rad);
  EXPECT_EQ(r.observation.x_std_m, rec.observation.x_std_m);
  EXPECT_EQ(r.observation.y_std_m, rec.observation.y_std_m);
  EXPECT_EQ(r.observation.yaw_std_rad, rec.observation.yaw_std_rad);
  EXPECT_EQ(r.observation.tag_count, rec.observation.tag_count);
  ASSERT_TRUE(r.truth.has_value());
  EXPECT_EQ(r.truth->x_m, rec.truth->x_m);
  EXPECT_EQ(r.truth->y_m, rec.truth->y_m);
  EXPECT_EQ(r.truth->yaw_rad, rec.truth->yaw_rad);

  // No detections and no truth round-trip as empty and absent.
  rec.detections.clear();
  rec.truth.reset();
  ASSERT_TRUE(ParseRecord(SerializeRecord(ctx, rec), &c, &r, &error)) << error;
  EXPECT_TRUE(r.detections.empty());
  EXPECT_FALSE(r.truth.has_value());

  // Legacy sidecars without "solver" (or with only a subset of solver keys)
  // default omitted fields to PoseSolverOptions{}.
  const std::string legacy_json =
      "{\"format_version\":1,\"camera\":\"legacy\",\"width\":640,"
      "\"height\":480}";
  const PoseSolverOptions defaults;
  ASSERT_TRUE(ParseRecord(legacy_json, &c, &r, &error)) << error;
  EXPECT_EQ(c.solver.pixel_std_px, defaults.pixel_std_px);
  EXPECT_EQ(c.solver.floor_z_std_m, defaults.floor_z_std_m);
  EXPECT_EQ(c.solver.floor_tilt_std_rad, defaults.floor_tilt_std_rad);
  EXPECT_EQ(c.solver.huber_delta_px, defaults.huber_delta_px);
  EXPECT_EQ(c.solver.min_xy_std_m, defaults.min_xy_std_m);
  EXPECT_EQ(c.solver.min_yaw_std_rad, defaults.min_yaw_std_rad);
  EXPECT_EQ(c.solver.mount_angle_std_rad, defaults.mount_angle_std_rad);
  EXPECT_EQ(c.solver.mount_translation_std_m, defaults.mount_translation_std_m);

  const std::string partial_solver_json =
      "{\"format_version\":1,\"solver\":{\"floor_z_std_m\":0.5}}";
  ASSERT_TRUE(ParseRecord(partial_solver_json, &c, &r, &error)) << error;
  EXPECT_EQ(c.solver.floor_z_std_m, 0.5);
  EXPECT_EQ(c.solver.pixel_std_px, defaults.pixel_std_px);
  EXPECT_EQ(c.solver.floor_tilt_std_rad, defaults.floor_tilt_std_rad);
  EXPECT_EQ(c.solver.huber_delta_px, defaults.huber_delta_px);
  EXPECT_EQ(c.solver.min_xy_std_m, defaults.min_xy_std_m);
  EXPECT_EQ(c.solver.min_yaw_std_rad, defaults.min_yaw_std_rad);
  EXPECT_EQ(c.solver.mount_angle_std_rad, defaults.mount_angle_std_rad);
  EXPECT_EQ(c.solver.mount_translation_std_m, defaults.mount_translation_std_m);
}

TEST_F(RecorderTest, RateLimitsSampledAndRejectedIndependently) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1.0;  // 1 Hz = 1 s interval
  opts.rejected_hz = 1.0;
  opts.queue_slots = 8;
  FrameRecorder rec{std::move(opts)};

  const Frame frame = MakeGrayFrame();
  // Sampled at 0 s and 1 s pass; at 0.5 s it is skipped.
  EXPECT_TRUE(rec.Record(frame, MakeRecord(0, "sampled")));
  EXPECT_FALSE(rec.Record(frame, MakeRecord(500'000'000, "sampled")));
  EXPECT_TRUE(rec.Record(frame, MakeRecord(1'000'000'000, "sampled")));
  // Rejected has its own budget: the first one always passes.
  EXPECT_TRUE(rec.Record(frame, MakeRecord(0, "rejected")));
  EXPECT_FALSE(rec.Record(frame, MakeRecord(400'000'000, "rejected")));
  EXPECT_TRUE(rec.Record(frame, MakeRecord(1'000'000'000, "rejected")));

  EXPECT_EQ(rec.recorded(), 4u);
  EXPECT_EQ(rec.dropped(), 0u);
}

TEST_F(RecorderTest, ZeroRatesRecordNothing) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 0.0;
  opts.rejected_hz = 0.0;
  FrameRecorder rec{std::move(opts)};

  const Frame frame = MakeGrayFrame();
  EXPECT_FALSE(rec.Record(frame, MakeRecord(0, "sampled")));
  EXPECT_FALSE(rec.Record(frame, MakeRecord(0, "rejected")));
  EXPECT_EQ(rec.recorded(), 0u);
}

TEST_F(RecorderTest, QueueOverflowAccountsForEverySubmission) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e12;  // effectively no rate limiting
  opts.rejected_hz = 1e12;
  opts.queue_slots = 2;
  FrameRecorder rec{std::move(opts)};

  const Frame frame = MakeGrayFrame();
  constexpr int kFrames = 200;
  for (int i = 0; i < kFrames; ++i) {
    rec.Record(frame, MakeRecord(static_cast<std::uint64_t>(i), "sampled"));
  }
  const std::uint64_t recorded = rec.recorded();
  const std::uint64_t dropped = rec.dropped();
  EXPECT_EQ(recorded + dropped, static_cast<std::uint64_t>(kFrames));
  EXPECT_GT(dropped, 0u);
}

// The recorder's destructor must be bounded: on stop it finishes at most the
// pair in progress and drops the rest, so a slow disk never makes shutdown
// block while draining a full queue. The writer's first pair is held until
// the destructor has asked it to stop, so that pair is by construction the
// one in progress at stop and the queue is still full behind it. Counting
// the pairs the writer starts holds in every thread schedule, where a
// wall-clock bound on the destructor cannot tell a drained queue from one
// slow write.
TEST_F(RecorderTest, DestructorFinishesOnlyThePairInProgress) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e12;
  opts.rejected_hz = 1e12;
  opts.queue_slots = 8;
  std::atomic<int> pairs_started{0};
  opts.test_before_pair =
      [&pairs_started](const std::function<bool()>& stop_requested) {
        if (pairs_started.fetch_add(1) == 0) {
          while (!stop_requested()) {
            std::this_thread::yield();
          }
        }
      };

  const Frame frame = MakeGrayFrame();
  {
    FrameRecorder rec{std::move(opts)};
    for (int i = 0; i < 64; ++i) {
      rec.Record(frame, MakeRecord(static_cast<std::uint64_t>(i), "sampled"));
    }
  }  // destructor: finish the pair in progress, drop the full queue behind it

  EXPECT_EQ(pairs_started.load(), 1)
      << "the writer started queued pairs after stop";
  std::size_t json_count = 0;
  std::size_t png_count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    const std::string ext = entry.path().extension().string();
    json_count += ext == ".json" ? 1 : 0;
    png_count += ext == ".png" ? 1 : 0;
  }
  EXPECT_EQ(json_count, 1u);
  EXPECT_EQ(png_count, 1u);
}

TEST_F(RecorderTest, BackwardTimestampDoesNotUnderflowRateLimit) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1.0;  // 1 s interval
  opts.rejected_hz = 1.0;
  opts.queue_slots = 8;
  FrameRecorder rec{std::move(opts)};

  const Frame frame = MakeGrayFrame();
  EXPECT_TRUE(rec.Record(frame, MakeRecord(1'000'000'000, "sampled")));
  // Out-of-order timestamp before the last accepted frame must not underflow
  // uint64_t subtraction and bypass the rate limit.
  EXPECT_FALSE(rec.Record(frame, MakeRecord(500'000'000, "sampled")));
  EXPECT_TRUE(rec.Record(frame, MakeRecord(2'000'000'000, "sampled")));
  EXPECT_EQ(rec.recorded(), 2u);
  EXPECT_EQ(rec.dropped(), 0u);
}

TEST_F(RecorderTest, RejectsFramesFailingHoldsImageCheck) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e12;
  opts.queue_slots = 8;
  FrameRecorder rec{std::move(opts)};

  // 4x2 RGB8 needs stride >= 12; stride == 4 fails holds_image().
  const Frame bad_stride_rgb{0,
                             0,
                             0,
                             MonotonicTime::from_nanos(0),
                             4,
                             2,
                             4,
                             PixelFormat::kRgb8,
                             std::vector<std::uint8_t>(24, 100)};
  ASSERT_FALSE(bad_stride_rgb.holds_image());

  // 4x2 Gray8 with stride == 4 needs 8 bytes; 4 bytes fails holds_image().
  const Frame short_gray{0,
                         0,
                         0,
                         MonotonicTime::from_nanos(0),
                         4,
                         2,
                         4,
                         PixelFormat::kGray8,
                         std::vector<std::uint8_t>(4, 100)};
  ASSERT_FALSE(short_gray.holds_image());

  EXPECT_FALSE(rec.Record(bad_stride_rgb, MakeRecord(0, "sampled")));
  EXPECT_FALSE(rec.Record(short_gray, MakeRecord(1, "sampled")));
  EXPECT_EQ(rec.recorded(), 0u);
  EXPECT_EQ(rec.dropped(), 2u);

  // Valid RGB8 frame with proper stride still succeeds.
  const Frame valid_rgb{0,
                        0,
                        0,
                        MonotonicTime::from_nanos(0),
                        4,
                        2,
                        12,
                        PixelFormat::kRgb8,
                        std::vector<std::uint8_t>(24, 100)};
  ASSERT_TRUE(valid_rgb.holds_image());
  EXPECT_TRUE(rec.Record(valid_rgb, MakeRecord(2, "sampled")));
  EXPECT_EQ(rec.recorded(), 1u);
}

// The recorded PNG is the frame's 8-bit gray, per format: Gray8 copied row by
// row through its stride, YUYV's Y bytes (offset 2x of each row; U and V
// ignored), and RGB, BGR and BGRA by OpenCV's BT.601 15-bit fixed-point
// rounding ((9798 R + 19235 G + 3735 B + 16384) >> 15; recorder.cc ToGray).
// Every frame is 4x2 with a stride wider than its row and padding bytes that
// differ from every pixel, so reading the padding (stride ignored), a chroma
// byte for Y, or R and B swapped changes a value. Expected values are worked
// by hand: pure red 76, pure green 150, pure blue 29, white 255,
// (100, 150, 200) 141, black 0, (10, 20, 30) 18, (200, 100, 50) 124. R and B
// swapped gives red 29 and blue 76.
TEST_F(RecorderTest, PngHoldsEachFormatsGrayThroughItsStride) {
  struct Row {
    const char* name;
    PixelFormat format;
    std::uint32_t stride;
    std::vector<std::uint8_t> bytes;
    std::array<int, 8> gray;
  };
  // Pixels of the colour rows, as (R, G, B): red, green, blue, white;
  // (100, 150, 200), black, (10, 20, 30), (200, 100, 50).
  const std::array<int, 8> colour_gray{76, 150, 29, 255, 141, 0, 18, 124};
  const std::vector<Row> rows{
      {"gray8, stride 6",
       PixelFormat::kGray8,
       6,
       {10, 20, 30, 40, 251, 252,  //
        50, 60, 70, 80, 253, 254},
       {10, 20, 30, 40, 50, 60, 70, 80}},
      {"yuyv, stride 10, extreme chroma",
       PixelFormat::kYuyv,
       10,
       {16, 0,   235, 255, 100, 255, 50, 0, 251, 252,  //
        1,  255, 2,   0,   3,   255, 4,  0, 253, 254},
       {16, 235, 100, 50, 1, 2, 3, 4}},
      {"rgb8, stride 15",
       PixelFormat::kRgb8,
       15,
       {255, 0,   0,   0, 255, 0, 0,  0,  255, 255, 255, 255, 9, 9, 9,
        100, 150, 200, 0, 0,   0, 10, 20, 30,  200, 100, 50,  9, 9, 9},
       colour_gray},
      {"bgr8, stride 15",
       PixelFormat::kBgr8,
       15,
       {0,   0,   255, 0, 255, 0, 255, 0,  0,  255, 255, 255, 9, 9, 9,
        200, 150, 100, 0, 0,   0, 30,  20, 10, 50,  100, 200, 9, 9, 9},
       colour_gray},
      {"bgra8, stride 20",
       PixelFormat::kBgra8,
       20,
       {0,   0,   255, 7,   0,   255, 0, 7, 255, 0,
        0,   7,   255, 255, 255, 7,   9, 9, 9,   9,  //
        200, 150, 100, 7,   0,   0,   0, 7, 30,  20,
        10,  7,   50,  100, 200, 7,   9, 9, 9,   9},
       colour_gray},
  };

  for (std::size_t i = 0; i < rows.size(); ++i) {
    const Frame frame{0,
                      0,
                      0,
                      MonotonicTime::from_nanos(0),
                      4,
                      2,
                      rows[i].stride,
                      rows[i].format,
                      rows[i].bytes};
    ASSERT_TRUE(frame.holds_image()) << rows[i].name;
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.context = MakeContext();
    // One pair per recorder: its destructor finishes the pair in progress,
    // so the PNG is on disk when it returns.
    FrameRecorder rec{std::move(opts)};
    ASSERT_TRUE(rec.Record(frame, MakeRecord(i, "sampled"))) << rows[i].name;
  }

  for (std::size_t i = 0; i < rows.size(); ++i) {
    SCOPED_TRACE(rows[i].name);
    const cv::Mat png =
        cv::imread((dir_ / (RecordStem(i, "sampled") + ".png")).string(),
                   cv::IMREAD_UNCHANGED);
    ASSERT_EQ(png.type(), CV_8UC1);
    ASSERT_EQ(png.cols, 4);
    ASSERT_EQ(png.rows, 2);
    std::array<int, 8> gray{};
    for (int y = 0; y < 2; ++y) {
      for (int x = 0; x < 4; ++x) {
        gray[static_cast<std::size_t>(y) * 4 + static_cast<std::size_t>(x)] =
            png.at<std::uint8_t>(y, x);
      }
    }
    EXPECT_EQ(gray, rows[i].gray);
  }
}

// Recorded grayscale PNGs match the detector's OpenCV cv::cvtColor conversion
// bit-for-bit across every supported PixelFormat (Gray8, RGB8, BGR8, BGRA8,
// YUYV), including pure R/G/B (76/150/29), edge values (0, 1, 127, 128, 254,
// 255), dense RGB combinations, and padded strides.
TEST_F(RecorderTest, RecordedGrayMatchesOpenCvAcrossAllPixelFormats) {
  // Build an exhaustive grid of edge/boundary values (8^3 = 512) plus a
  // uniform 17^3 = 4913 RGB grid packed into a 128 x 43 image (5504 pixels).
  constexpr std::uint32_t kWidth = 128;
  constexpr std::uint32_t kHeight = 43;
  constexpr std::size_t kPixels = static_cast<std::size_t>(kWidth) * kHeight;
  std::vector<std::array<std::uint8_t, 3>> rgb_pixels;
  rgb_pixels.reserve(kPixels);
  constexpr std::array<std::uint8_t, 8> kEdges = {0,   1,   2,   127,
                                                  128, 253, 254, 255};
  for (std::uint8_t r : kEdges) {
    for (std::uint8_t g : kEdges) {
      for (std::uint8_t b : kEdges) {
        rgb_pixels.push_back({r, g, b});
      }
    }
  }
  for (int r = 0; r <= 255; r += 16) {
    for (int g = 0; g <= 255; g += 16) {
      for (int b = 0; b <= 255; b += 16) {
        rgb_pixels.push_back({static_cast<std::uint8_t>(r),
                              static_cast<std::uint8_t>(g),
                              static_cast<std::uint8_t>(b)});
      }
    }
  }
  // Ensure explicit pure R/G/B and black/white are at known early indices too.
  while (rgb_pixels.size() < kPixels) {
    const std::size_t k = rgb_pixels.size();
    rgb_pixels.push_back({static_cast<std::uint8_t>((k * 37) & 0xff),
                          static_cast<std::uint8_t>((k * 73) & 0xff),
                          static_cast<std::uint8_t>((k * 131) & 0xff)});
  }
  rgb_pixels.resize(kPixels);

  const auto record_and_read = [&](const Frame& frame, std::uint64_t ns) {
    CameraContext ctx = MakeContext();
    ctx.width = static_cast<int>(frame.width());
    ctx.height = static_cast<int>(frame.height());
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.context = ctx;
    {
      FrameRecorder rec{std::move(opts)};
      EXPECT_TRUE(rec.Record(frame, MakeRecord(ns, "sampled")));
    }
    return cv::imread((dir_ / (RecordStem(ns, "sampled") + ".png")).string(),
                      cv::IMREAD_UNCHANGED);
  };

  // Check RGB8, BGR8, BGRA8 against cv::cvtColor with non-zero stride padding.
  const struct {
    const char* name;
    PixelFormat format;
    int cv_type;
    int cv_code;
    std::uint32_t bpp;
    std::uint64_t ns;
  } colour_cases[] = {
      {"rgb8", PixelFormat::kRgb8, CV_8UC3, cv::COLOR_RGB2GRAY, 3, 100},
      {"bgr8", PixelFormat::kBgr8, CV_8UC3, cv::COLOR_BGR2GRAY, 3, 200},
      {"bgra8", PixelFormat::kBgra8, CV_8UC4, cv::COLOR_BGRA2GRAY, 4, 300},
  };
  for (const auto& c : colour_cases) {
    SCOPED_TRACE(c.name);
    const std::uint32_t stride = kWidth * c.bpp + 7;
    std::vector<std::uint8_t> buf(static_cast<std::size_t>(stride) * kHeight,
                                  0xA5);
    for (std::uint32_t y = 0; y < kHeight; ++y) {
      std::uint8_t* row = buf.data() + static_cast<std::size_t>(y) * stride;
      for (std::uint32_t x = 0; x < kWidth; ++x) {
        const auto [r, g, b] =
            rgb_pixels[static_cast<std::size_t>(y) * kWidth + x];
        std::uint8_t* px = row + static_cast<std::size_t>(x) * c.bpp;
        if (c.format == PixelFormat::kRgb8) {
          px[0] = r;
          px[1] = g;
          px[2] = b;
        } else if (c.format == PixelFormat::kBgr8) {
          px[0] = b;
          px[1] = g;
          px[2] = r;
        } else {
          px[0] = b;
          px[1] = g;
          px[2] = r;
          px[3] = static_cast<std::uint8_t>((x + y) & 0xff);
        }
      }
    }
    const Frame frame{0,      0,       0,      MonotonicTime::from_nanos(0),
                      kWidth, kHeight, stride, c.format,
                      buf};
    const cv::Mat png = record_and_read(frame, c.ns);
    ASSERT_EQ(png.type(), CV_8UC1);
    ASSERT_EQ(png.cols, static_cast<int>(kWidth));
    ASSERT_EQ(png.rows, static_cast<int>(kHeight));

    cv::Mat src_mat(static_cast<int>(kHeight), static_cast<int>(kWidth),
                    c.cv_type, buf.data(), stride);
    cv::Mat expected;
    cv::cvtColor(src_mat, expected, c.cv_code);

    int mismatches = 0;
    for (int y = 0; y < static_cast<int>(kHeight); ++y) {
      for (int x = 0; x < static_cast<int>(kWidth); ++x) {
        const std::uint8_t got = png.at<std::uint8_t>(y, x);
        const std::uint8_t want = expected.at<std::uint8_t>(y, x);
        if (got != want) {
          if (mismatches < 5) {
            const auto [r, g, b] =
                rgb_pixels[static_cast<std::size_t>(y) * kWidth +
                           static_cast<std::size_t>(x)];
            ADD_FAILURE() << c.name << " mismatch at (" << x << "," << y
                          << ") RGB=(" << int{r} << "," << int{g} << ","
                          << int{b} << "): got " << int{got} << " vs OpenCV "
                          << int{want};
          }
          ++mismatches;
        }
      }
    }
    EXPECT_EQ(mismatches, 0);
  }

  // Check YUYV (even width) against cv::COLOR_YUV2GRAY_YUYV with padded stride.
  {
    const std::uint32_t stride = kWidth * 2 + 6;
    std::vector<std::uint8_t> buf(static_cast<std::size_t>(stride) * kHeight,
                                  0x5A);
    for (std::uint32_t y = 0; y < kHeight; ++y) {
      std::uint8_t* row = buf.data() + static_cast<std::size_t>(y) * stride;
      for (std::uint32_t x = 0; x < kWidth; ++x) {
        row[static_cast<std::size_t>(x) * 2] =
            static_cast<std::uint8_t>((y * kWidth + x) & 0xff);
        row[static_cast<std::size_t>(x) * 2 + 1] =
            static_cast<std::uint8_t>((255 - (x + y)) & 0xff);
      }
    }
    const Frame frame{0,      0,       0,      MonotonicTime::from_nanos(0),
                      kWidth, kHeight, stride, PixelFormat::kYuyv,
                      buf};
    const cv::Mat png = record_and_read(frame, 400);
    cv::Mat src_mat(static_cast<int>(kHeight), static_cast<int>(kWidth),
                    CV_8UC2, buf.data(), stride);
    cv::Mat expected;
    cv::cvtColor(src_mat, expected, cv::COLOR_YUV2GRAY_YUYV);
    ASSERT_EQ(png.size(), expected.size());
    EXPECT_EQ(cv::countNonZero(png != expected), 0);
  }

  // Check Gray8 identity with padded stride.
  {
    const std::uint32_t stride = kWidth + 5;
    std::vector<std::uint8_t> buf(static_cast<std::size_t>(stride) * kHeight,
                                  0xCC);
    for (std::uint32_t y = 0; y < kHeight; ++y) {
      std::uint8_t* row = buf.data() + static_cast<std::size_t>(y) * stride;
      for (std::uint32_t x = 0; x < kWidth; ++x) {
        row[x] = static_cast<std::uint8_t>((y * 17 + x) & 0xff);
      }
    }
    const Frame frame{0,      0,       0,      MonotonicTime::from_nanos(0),
                      kWidth, kHeight, stride, PixelFormat::kGray8,
                      buf};
    const cv::Mat png = record_and_read(frame, 500);
    cv::Mat expected(static_cast<int>(kHeight), static_cast<int>(kWidth),
                     CV_8UC1, buf.data(), stride);
    ASSERT_EQ(png.size(), expected.size());
    EXPECT_EQ(cv::countNonZero(png != expected), 0);
  }
}

#if defined(__linux__)
// REQ-RT-10: the frame recorder's writer thread runs at background priority
// (non-realtime policy, nice >= kBackgroundNice) below every node loop.
TEST_F(RecorderTest, WriterThreadRunsAtBackgroundPriority) {
  const auto list_tids = [] {
    std::set<int> tids;
    for (const auto& entry :
         std::filesystem::directory_iterator("/proc/self/task")) {
      tids.insert(std::stoi(entry.path().filename().string()));
    }
    return tids;
  };

  std::filesystem::create_directories(dir_);
  const int inotify_fd = ::inotify_init1(IN_CLOEXEC | IN_NONBLOCK);
  ASSERT_GE(inotify_fd, 0);
  const int wd = ::inotify_add_watch(inotify_fd, dir_.c_str(), IN_MOVED_TO);
  ASSERT_GE(wd, 0);

  const std::set<int> before = list_tids();
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e12;
  opts.queue_slots = 4;
  FrameRecorder rec{std::move(opts)};

  std::vector<int> spawned;
  for (const int tid : list_tids()) {
    if (!before.contains(tid)) spawned.push_back(tid);
  }
  ASSERT_EQ(spawned.size(), 1u);
  const int writer_tid = spawned.front();

  // Wait for one written JSON pair (moved atomically into dir_) so the writer
  // thread is guaranteed to have passed ConfigureBackgroundThread().
  ASSERT_TRUE(rec.Record(MakeGrayFrame(), MakeRecord(0, "sampled")));
  const auto committed = dir_ / "00000000000000000000_sampled.json";
  while (!std::filesystem::exists(committed)) {
    pollfd pfd{.fd = inotify_fd, .events = POLLIN, .revents = 0};
    // 10 s hang bound (docs/TESTING.md §6.3).
    const int ready = ::poll(&pfd, 1, 10000);
    ASSERT_GT(ready, 0) << "timed out waiting for recorder writer";
    char buf[4096];
    while (::read(inotify_fd, buf, sizeof buf) > 0) {
    }
  }
  ::close(inotify_fd);

  const int raw_policy = ::sched_getscheduler(writer_tid);
  ASSERT_GE(raw_policy, 0);
  const int policy = raw_policy & ~SCHED_RESET_ON_FORK;
  EXPECT_NE(policy, SCHED_FIFO);
  EXPECT_NE(policy, SCHED_RR);
  errno = 0;
  const int nice = ::getpriority(PRIO_PROCESS, static_cast<id_t>(writer_tid));
  ASSERT_EQ(errno, 0);
  EXPECT_GE(nice, talos::process::kBackgroundNice);
}
#endif

TEST_F(RecorderTest,
       ParseRecordRejectsDeepNestingUnquotedKeysAndOverflowingNumbers) {
  CameraContext ctx;
  FrameRecord rec;
  std::string error;

  // Nesting deeper than kMaxDepth (64) must fail instead of overflowing stack.
  const std::string deep =
      "{\"a\":" + std::string(100, '[') + std::string(100, ']') + "}";
  EXPECT_FALSE(ParseRecord(deep, &ctx, &rec, &error));
  EXPECT_FALSE(error.empty());

  // Unquoted object keys and truncated object keys must fail (no OOB ++pos_).
  for (const char* bad : {"{", "{foo:1}", "{x\"width\":1}", "{xwidth\":1}"}) {
    SCOPED_TRACE(bad);
    error.clear();
    EXPECT_FALSE(ParseRecord(bad, &ctx, &rec, &error));
    EXPECT_FALSE(error.empty());
  }

  // Overflowing integers and non-finite/overflowing floats must fail.
  for (const char* bad : {"{\"capture_ns\":99999999999999999999999999999}",
                          "{\"observation\":{\"x_m\":1e400}}",
                          "{\"observation\":{\"x_m\":-1e400}}"}) {
    SCOPED_TRACE(bad);
    error.clear();
    EXPECT_FALSE(ParseRecord(bad, &ctx, &rec, &error));
    EXPECT_FALSE(error.empty());
  }

  // Out-of-int64-range finite doubles read via AsInt() must return fallback
  // without undefined float-to-int conversion (verified by ASan/UBSan; do not
  // assert FE_INVALID because ARM64 clang speculatively hoists fcvtzs before
  // csel without FENV_ACCESS).
  ASSERT_TRUE(
      ParseRecord("{\"format_version\":1,\"width\":1e30,\"height\":-1e30,"
                  "\"capture_ns\":9223372036854775808.0}",
                  &ctx, &rec, &error))
      << error;
  EXPECT_EQ(ctx.width, 0);
  EXPECT_EQ(ctx.height, 0);
  EXPECT_EQ(rec.capture_ns, 0u);
}

TEST_F(RecorderTest, TinyRateClampsIntervalWithoutUbAndRateLimits) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e-20;
  opts.rejected_hz = 1e-20;
  opts.queue_slots = 4;
  FrameRecorder rec{std::move(opts)};

  const Frame frame = MakeGrayFrame();
  std::feclearexcept(FE_ALL_EXCEPT);
  EXPECT_TRUE(rec.Record(frame, MakeRecord(0, "sampled")));
  EXPECT_EQ(std::fetestexcept(FE_INVALID), 0);
  EXPECT_FALSE(rec.Record(frame, MakeRecord(1'000'000'000, "sampled")));
  EXPECT_EQ(rec.recorded(), 1u);
}

TEST_F(RecorderTest, DuplicateStemsDisambiguateAndTrimKeepsNewerFile) {
  const auto dup_dir = dir_ / "dup";
  const Frame frame = MakeGrayFrame();
  {
    FrameRecorder::Options opts;
    opts.output_dir = dup_dir;
    opts.context = MakeContext();
    opts.sample_hz = 1e12;
    opts.queue_slots = 4;
    FrameRecorder rec{std::move(opts)};
    FrameRecord first = MakeRecord(42, "sampled");
    first.detections[0].tag_id = 1;
    ASSERT_TRUE(rec.Record(frame, first));
  }  // single queued pair finishes on destruction
  const auto first_json = dup_dir / "00000000000000000042_sampled.json";
  const auto first_png = dup_dir / "00000000000000000042_sampled.png";
  ASSERT_TRUE(std::filesystem::exists(first_json));
  ASSERT_TRUE(std::filesystem::exists(first_png));
  const std::uint64_t pair_bytes = std::filesystem::file_size(first_json) +
                                   std::filesystem::file_size(first_png);

  // Budget fits 1 pair, not 2. Writing a second pair with the same capture_ns
  // and reason must disambiguate its stem so TrimToBudget deletes only the
  // older pair instead of double-counting and deleting the newer file.
  {
    FrameRecorder::Options opts;
    opts.output_dir = dup_dir;
    opts.context = MakeContext();
    opts.sample_hz = 1e12;
    opts.queue_slots = 4;
    opts.max_bytes = pair_bytes + pair_bytes / 2;
    FrameRecorder rec{std::move(opts)};
    FrameRecord second = MakeRecord(42, "sampled");
    second.detections[0].tag_id = 2;
    ASSERT_TRUE(rec.Record(frame, second));
  }

  std::vector<int> surviving_tag_ids;
  for (const auto& entry : std::filesystem::directory_iterator(dup_dir)) {
    const std::string name = entry.path().filename().string();
    if (name.size() < 5 || name.substr(name.size() - 5) != ".json") continue;
    const std::string stem = name.substr(0, name.size() - 5);
    EXPECT_TRUE(std::filesystem::exists(dup_dir / (stem + ".png")));
    std::ifstream in(entry.path());
    std::string text((std::istreambuf_iterator<char>(in)), {});
    CameraContext parsed_ctx;
    FrameRecord parsed;
    std::string err;
    ASSERT_TRUE(ParseRecord(text, &parsed_ctx, &parsed, &err)) << err;
    ASSERT_EQ(parsed.detections.size(), 1u);
    surviving_tag_ids.push_back(parsed.detections[0].tag_id);
  }
  EXPECT_EQ(surviving_tag_ids, (std::vector<int>{2}));
}

TEST_F(RecorderTest, QueueFullDropDoesNotAdvanceRateLimit) {
  std::mutex gate_mu;
  std::condition_variable gate_cv;
  int pairs_popped = 0;
  int allowed_pairs = 0;

  const Frame frame = MakeGrayFrame();
  {
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.context = MakeContext();
    opts.sample_hz = 1.0;  // 1 s interval
    opts.rejected_hz = 1.0;
    opts.queue_slots = 1;
    opts.test_before_pair = [&](const std::function<bool()>& stop_requested) {
      std::unique_lock lock(gate_mu);
      ++pairs_popped;
      gate_cv.notify_all();
      gate_cv.wait(lock, [&] {
        return pairs_popped <= allowed_pairs || stop_requested();
      });
    };
    FrameRecorder rec{std::move(opts)};
    // Always unblock the writer before ~FrameRecorder() joins it, even on
    // early ASSERT failure.
    struct ReleaseWriterOnExit {
      std::mutex& mu;
      std::condition_variable& cv;
      int& allowed;
      ~ReleaseWriterOnExit() {
        {
          std::lock_guard lock(mu);
          allowed = 100;
        }
        cv.notify_all();
      }
    } release_on_exit{gate_mu, gate_cv, allowed_pairs};

    // Enqueue the first sampled frame at t = 0.0 s and hold the writer inside
    // test_before_pair so the queue stays predictable.
    ASSERT_TRUE(rec.Record(frame, MakeRecord(0, "sampled")));
    {
      std::unique_lock lock(gate_mu);
      ASSERT_TRUE(gate_cv.wait_for(lock, std::chrono::seconds{10},
                                   [&] { return pairs_popped == 1; }));
    }

    // Fill the single queue slot with a rejected frame at t = 0.0 s so the
    // sampled rate-limit timestamp remains at 0.0 s.
    ASSERT_TRUE(rec.Record(frame, MakeRecord(0, "rejected")));

    // Queue is full: sampled frame at t = 1.0 s is dropped and must NOT
    // advance the sampled rate-limit timestamp.
    EXPECT_FALSE(rec.Record(frame, MakeRecord(1'000'000'000, "sampled")));
    EXPECT_EQ(rec.dropped(), 1u);

    // Release pair 1 so the writer pops pair 2 and frees the queue slot.
    {
      std::lock_guard lock(gate_mu);
      allowed_pairs = 1;
    }
    gate_cv.notify_all();
    {
      std::unique_lock lock(gate_mu);
      ASSERT_TRUE(gate_cv.wait_for(lock, std::chrono::seconds{10},
                                   [&] { return pairs_popped == 2; }));
    }

    // At t = 1.05 s, the slot is free and >= 1.0 s has elapsed since the last
    // actually enqueued sampled frame (t = 0.0 s): this frame must be queued.
    ASSERT_TRUE(rec.Record(frame, MakeRecord(1'050'000'000, "sampled")));
    EXPECT_EQ(rec.recorded(), 3u);
    EXPECT_EQ(rec.dropped(), 1u);

    // Rate-limit timestamp is now 1.05 s, so t = 1.50 s is rate-limited
    // (returns false without incrementing dropped).
    EXPECT_FALSE(rec.Record(frame, MakeRecord(1'500'000'000, "sampled")));
    EXPECT_EQ(rec.recorded(), 3u);
    EXPECT_EQ(rec.dropped(), 1u);

    // Let the writer pop pair 3 (t = 1.05 s) and finish writing it on
    // destruction.
    {
      std::lock_guard lock(gate_mu);
      allowed_pairs = 3;
    }
    gate_cv.notify_all();
    {
      std::unique_lock lock(gate_mu);
      ASSERT_TRUE(gate_cv.wait_for(lock, std::chrono::seconds{10},
                                   [&] { return pairs_popped == 3; }));
    }
  }

  EXPECT_FALSE(std::filesystem::exists(
      dir_ / (RecordStem(1'000'000'000, "sampled") + ".json")));
  EXPECT_TRUE(std::filesystem::exists(
      dir_ / (RecordStem(1'050'000'000, "sampled") + ".json")));
}

TEST_F(RecorderTest, ParseRecordRoundTripsSubnormalDoublesAndValidatesSchema) {
  CameraContext ctx = MakeContext();
  ctx.intrinsics.k1 = 1e-320;
  FrameRecord r = MakeRecord((std::uint64_t{1} << 63) + 42u, "sampled");
  r.observation.x_m = 1e-320;
  r.truth->x_m = -1e-320;

  const std::string json = SerializeRecord(ctx, r);
  EXPECT_EQ(json.find("\"capture_ns\":-"), std::string::npos) << json;

  CameraContext parsed_ctx;
  FrameRecord parsed;
  std::string error;
  ASSERT_TRUE(ParseRecord(json, &parsed_ctx, &parsed, &error)) << error;
  EXPECT_DOUBLE_EQ(parsed_ctx.intrinsics.k1, 1e-320);
  EXPECT_DOUBLE_EQ(parsed.observation.x_m, 1e-320);
  ASSERT_TRUE(parsed.truth.has_value());
  EXPECT_DOUBLE_EQ(parsed.truth->x_m, -1e-320);
  EXPECT_EQ(parsed.capture_ns, r.capture_ns);

  // Missing, non-integer, or unsupported format_version must fail.
  for (const char* bad : {
           "{}",
           "{\"format_version\":0}",
           "{\"format_version\":2}",
           "{\"format_version\":\"1\"}",
           "{\"format_version\":1.5}",
       }) {
    SCOPED_TRACE(bad);
    error.clear();
    EXPECT_FALSE(ParseRecord(bad, &parsed_ctx, &parsed, &error));
    EXPECT_FALSE(error.empty());
  }

  // Wrong nested JSON object/array/string types must fail.
  for (
      const char* bad : {
          "{\"format_version\":1,\"camera\":123}",
          "{\"format_version\":1,\"reason\":123}",
          "{\"format_version\":1,\"intrinsics\":123}",
          "{\"format_version\":1,\"mounting\":[]}",
          "{\"format_version\":1,\"detector\":\"cpu\"}",
          "{\"format_version\":1,\"solver\":[]}",
          "{\"format_version\":1,\"solver\":null}",
          "{\"format_version\":1,\"detections\":{}}",
          "{\"format_version\":1,\"detections\":[42]}",
          R"({"format_version":1,"detections":[{"tag_id":1,"corners_px":"bad"}]})",
          R"({"format_version":1,"detections":[{"tag_id":1,"reject_reason":123}]})",
          "{\"format_version\":1,\"observation\":[]}",
          "{\"format_version\":1,\"truth\":123}",
      }) {
    SCOPED_TRACE(bad);
    error.clear();
    EXPECT_FALSE(ParseRecord(bad, &parsed_ctx, &parsed, &error));
    EXPECT_FALSE(error.empty());
  }
}

TEST_F(RecorderTest, JsonWriteFailureRemovesOrphanedPng) {
  std::filesystem::create_directories(dir_);
  // Block only the JSON temp file with a non-empty directory so the PNG writes
  // and renames cleanly, then the JSON write fails deterministically.
  const auto json_tmp_dir = dir_ / "00000000000000000000_sampled.json.tmp";
  std::filesystem::create_directories(json_tmp_dir);
  std::ofstream{json_tmp_dir / "keep"} << "block";

  {
    FrameRecorder::Options opts;
    opts.output_dir = dir_;
    opts.context = MakeContext();
    opts.queue_slots = 4;
    FrameRecorder rec{std::move(opts)};
    ASSERT_TRUE(rec.Record(MakeGrayFrame(), MakeRecord(0, "sampled")));
  }  // destructor finishes the single queued pair and joins the writer thread
  EXPECT_FALSE(
      std::filesystem::exists(dir_ / "00000000000000000000_sampled.png"));
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    if (!entry.is_regular_file()) continue;
    EXPECT_NE(entry.path().extension(), ".png") << entry.path();
  }
}

TEST_F(RecorderTest, RejectsPathTraversalReasonAndSanitizesStem) {
  for (const std::string_view bad : {"../escape", "a/b\\c", ".."}) {
    const std::string stem = RecordStem(42, bad);
    EXPECT_EQ(stem.find('/'), std::string::npos) << stem;
    EXPECT_EQ(stem.find('\\'), std::string::npos) << stem;
    EXPECT_EQ(stem.find(".."), std::string::npos) << stem;
  }

  const auto frames_dir = dir_ / "frames";
  {
    FrameRecorder::Options opts;
    opts.output_dir = frames_dir;
    opts.context = MakeContext();
    opts.sample_hz = 1e12;
    opts.rejected_hz = 1e12;
    opts.queue_slots = 8;
    FrameRecorder rec{std::move(opts)};
    const Frame frame = MakeGrayFrame();

    EXPECT_FALSE(rec.Record(frame, MakeRecord(0, "../escape")));
    EXPECT_FALSE(rec.Record(frame, MakeRecord(1, "sub/dir")));
    EXPECT_FALSE(rec.Record(frame, MakeRecord(2, "a\\b")));
    EXPECT_FALSE(rec.Record(frame, MakeRecord(3, "..")));
    EXPECT_EQ(rec.recorded(), 0u);
    EXPECT_EQ(rec.dropped(), 4u);

    // The recorder must stay alive and accept subsequent valid records.
    EXPECT_TRUE(rec.Record(frame, MakeRecord(4, "sampled")));
    EXPECT_EQ(rec.recorded(), 1u);
  }

  EXPECT_TRUE(
      std::filesystem::exists(frames_dir / "00000000000000000004_sampled.png"));
  EXPECT_TRUE(std::filesystem::exists(frames_dir /
                                      "00000000000000000004_sampled.json"));
  // Nothing escaped into parent dir_.
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    EXPECT_EQ(entry.path().filename(), "frames") << entry.path();
  }
}

TEST_F(RecorderTest, RejectsSymlinkOutputDirAndSymlinkTempOrTargetFiles) {
  std::filesystem::create_directories(dir_);
  const auto victim_dir = dir_ / "victim_dir";
  std::filesystem::create_directories(victim_dir);
  const auto victim_file = dir_ / "victim.txt";
  {
    std::ofstream out(victim_file);
    out << "keep-intact";
  }

  // 1. Symlink as output_dir is refused at construction (with or without
  // trailing slash).
  const auto link_dir = dir_ / "link_dir";
  std::filesystem::create_directory_symlink(victim_dir, link_dir);
  for (const auto& path : {link_dir, link_dir / ""}) {
    FrameRecorder::Options opts;
    opts.output_dir = path;
    opts.context = MakeContext();
    EXPECT_THROW(FrameRecorder{std::move(opts)},
                 std::filesystem::filesystem_error);
  }

  // 2. Replacing output_dir with a symlink after construction stops recording
  // without writing into the symlink target directory.
  const auto swapped_dir = dir_ / "swapped";
  {
    FrameRecorder::Options opts;
    opts.output_dir = swapped_dir;
    opts.context = MakeContext();
    opts.queue_slots = 4;
    FrameRecorder rec{std::move(opts)};
    std::filesystem::remove(swapped_dir);
    std::filesystem::create_directory_symlink(victim_dir, swapped_dir);
    ASSERT_TRUE(rec.Record(MakeGrayFrame(), MakeRecord(0, "sampled")));
  }
  EXPECT_TRUE(std::filesystem::is_empty(victim_dir));

  // 3. Pre-existing symlink at .png.tmp is never followed, clobbered, or
  // unlinked.
  const auto tmp_link_dir = dir_ / "tmp_link";
  std::filesystem::create_directories(tmp_link_dir);
  const auto png_tmp_link =
      tmp_link_dir / "00000000000000000000_sampled.png.tmp";
  std::filesystem::create_symlink(victim_file, png_tmp_link);
  {
    FrameRecorder::Options opts;
    opts.output_dir = tmp_link_dir;
    opts.context = MakeContext();
    opts.queue_slots = 4;
    FrameRecorder rec{std::move(opts)};
    ASSERT_TRUE(rec.Record(MakeGrayFrame(), MakeRecord(0, "sampled")));
  }
  EXPECT_TRUE(std::filesystem::is_symlink(png_tmp_link));
  {
    std::ifstream in(victim_file);
    std::string content;
    std::getline(in, content);
    EXPECT_EQ(content, "keep-intact");
  }

  // 4. Pre-existing symlink at target .png is refused without modifying the
  // symlink target.
  const auto target_link_dir = dir_ / "target_link";
  std::filesystem::create_directories(target_link_dir);
  const auto png_link = target_link_dir / "00000000000000000000_sampled.png";
  std::filesystem::create_symlink(victim_file, png_link);
  {
    FrameRecorder::Options opts;
    opts.output_dir = target_link_dir;
    opts.context = MakeContext();
    opts.queue_slots = 4;
    FrameRecorder rec{std::move(opts)};
    ASSERT_TRUE(rec.Record(MakeGrayFrame(), MakeRecord(0, "sampled")));
  }
  EXPECT_TRUE(std::filesystem::is_symlink(png_link));
  {
    std::ifstream in(victim_file);
    std::string content;
    std::getline(in, content);
    EXPECT_EQ(content, "keep-intact");
  }
}

TEST_F(RecorderTest,
       ScanExistingIgnoresSymlinksAndRecordRejectsUnknownFormatAndLongReason) {
  std::filesystem::create_directories(dir_);
  const auto real_dir = dir_ / "external";
  std::filesystem::create_directories(real_dir);
  const auto ext_json = real_dir / "ext.json";
  const auto ext_png = real_dir / "ext.png";
  std::ofstream{ext_json} << "{}";
  std::ofstream{ext_png} << "png";

  const auto frames_dir = dir_ / "frames";
  std::filesystem::create_directories(frames_dir);
  const auto sym_json = frames_dir / "00000000000000000001_sampled.json";
  const auto sym_png = frames_dir / "00000000000000000001_sampled.png";
  std::filesystem::create_symlink(ext_json, sym_json);
  std::filesystem::create_symlink(ext_png, sym_png);

  FrameRecorder::Options opts;
  opts.output_dir = frames_dir;
  opts.context = MakeContext();
  opts.max_bytes = 0;  // Would trim every scanned regular pair at construction.
  opts.sample_hz = 1e12;
  opts.queue_slots = 4;
  FrameRecorder rec{std::move(opts)};

  // Symlinked entries were ignored by ScanExisting and untouched by Trim.
  EXPECT_TRUE(std::filesystem::is_symlink(sym_json));
  EXPECT_TRUE(std::filesystem::is_symlink(sym_png));

  // Unknown pixel format, "." reason, and overlong reason are dropped cleanly.
  const Frame bad_format{0,
                         0,
                         0,
                         MonotonicTime::from_nanos(0),
                         4,
                         2,
                         4,
                         static_cast<PixelFormat>(99),
                         std::vector<std::uint8_t>(8, 0)};
  EXPECT_FALSE(rec.Record(bad_format, MakeRecord(10, "sampled")));
  EXPECT_FALSE(rec.Record(MakeGrayFrame(), MakeRecord(11, ".")));
  EXPECT_FALSE(
      rec.Record(MakeGrayFrame(), MakeRecord(12, std::string(128, 'a'))));
  EXPECT_EQ(rec.recorded(), 0u);
  EXPECT_EQ(rec.dropped(), 3u);
}

}  // namespace
}  // namespace talos::vision::recording
