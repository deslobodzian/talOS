// The frame recorder's cases that wait on its writer thread in real time,
// kept out of recorder_test's fast lane (docs/TESTING.md §2 "one target, one
// lane"): a failed write and a written pair signal nothing to the test, so it
// polls the recorder's counters or the output directory until they show.

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <utility>

#include "talOS/vision/frame.h"
#include "talOS/vision/recording/recorder.h"
#include "talOS/vision/recording/recorder_test_support.h"

namespace talos::vision::recording {
namespace {

using recorder_test::MakeContext;
using recorder_test::MakeGrayFrame;
using recorder_test::MakeRecord;
using recorder_test::RecorderTest;

TEST_F(RecorderTest, WriterFailureDropsPairsAndStopsRecording) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_ / "frames";
  opts.context = MakeContext();
  opts.queue_slots = 4;
  FrameRecorder rec{std::move(opts)};
  // Replace the output directory after construction with a regular file:
  // creates fail deterministically, including when the test runs as root.
  std::filesystem::remove(dir_ / "frames");
  std::ofstream{dir_ / "frames"} << "not a directory";
  const Frame frame = MakeGrayFrame();
  EXPECT_TRUE(rec.Record(frame, MakeRecord(0, "sampled")));
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds{10};
  while (rec.dropped() < rec.recorded() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  EXPECT_EQ(rec.dropped(), rec.recorded());
  const auto dropped = rec.dropped();
  // Same timestamp would otherwise be rate-limited: a stopped recorder must
  // still count it as dropped.
  EXPECT_FALSE(rec.Record(frame, MakeRecord(0, "sampled")));
  EXPECT_EQ(rec.dropped(), dropped + 1);
}

TEST_F(RecorderTest, WritesPairsAtomicallyAndDeletesOldestUnderMaxBytes) {
  FrameRecorder::Options opts;
  opts.output_dir = dir_;
  opts.context = MakeContext();
  opts.sample_hz = 1e12;
  opts.rejected_hz = 1e12;
  opts.queue_slots = 16;  // enough that none are dropped by the queue
  opts.max_bytes = 2048;  // small: only the newest pairs fit
  {
    FrameRecorder rec{std::move(opts)};
    const Frame frame = MakeGrayFrame();
    for (int i = 0; i < 6; ++i) {
      rec.Record(frame, MakeRecord(static_cast<std::uint64_t>(i), "sampled"));
    }
    // Destruction drops queued pairs; wait for the newest JSON (committed
    // after its PNG), rather than assuming a fixed disk/encoder speed.
    const auto newest = dir_ / "00000000000000000005_sampled.json";
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds{10};
    while (!std::filesystem::exists(newest) &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    ASSERT_TRUE(std::filesystem::exists(newest));
  }  // destructor

  std::uint64_t total = 0;
  std::size_t json_count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(dir_)) {
    const std::string name = entry.path().filename().string();
    if (name.size() >= 5 && name.substr(name.size() - 5) == ".json") {
      ++json_count;
      const std::string stem = name.substr(0, name.size() - 5);
      EXPECT_TRUE(std::filesystem::exists(dir_ / (stem + ".png")))
          << "JSON without its PNG: " << name;
      total += std::filesystem::file_size(entry.path());
      total += std::filesystem::file_size(dir_ / (stem + ".png"));
    }
    // Atomic writes leave no temporary files behind.
    EXPECT_EQ(name.find(".tmp"), std::string::npos);
  }
  EXPECT_GT(json_count, 0u);
  EXPECT_LE(total, static_cast<std::uint64_t>(2048));
  // Oldest pairs are deleted; the newest survives.
  EXPECT_FALSE(
      std::filesystem::exists(dir_ / "00000000000000000000_sampled.json"));
  EXPECT_TRUE(
      std::filesystem::exists(dir_ / "00000000000000000005_sampled.json"));
}

}  // namespace
}  // namespace talos::vision::recording
