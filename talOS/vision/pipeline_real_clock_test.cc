// The pipeline's cases that wait on its background GPU thread in real time,
// kept out of pipeline_test's fast lane (docs/TESTING.md §2 "one target, one
// lane"): the pipeline adopts the GPU backend at the first frame after that
// thread finishes, which signals nothing, so frames are polled until it
// shows, and a required GPU is refused after a real gpu_init_timeout.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <thread>

#include "talOS/vision/pipeline.h"
#include "talOS/vision/pipeline_test_support.h"

namespace talos::vision {
namespace {

using pipeline_test::Config;
using pipeline_test::Gate;
using pipeline_test::SlowGpuBackend;
using pipeline_test::TagFrame;

TEST(PipelineTest, DeferredGpuInitNeverBlocksConstruction) {
  auto gate = std::make_shared<Gate>();
  auto config = Config();
  config.backend_name = "auto";
  config.deferred_gpu_init = true;
  config.gpu_backend_factory = [gate](const apriltag::DetectorOptions&) {
    return std::make_shared<SlowGpuBackend>(gate);
  };
  // Returns while the GPU backend is still blocked, and detects on the CPU.
  AprilTagPipeline pipeline(config);
  const auto frame = TagFrame();
  auto result = pipeline.ProcessFrame(frame);
  ASSERT_TRUE(result.success) << result.error_message;
  EXPECT_EQ(result.backend, "cpu");
  EXPECT_EQ(result.detections.size(), 1);
  // Once the GPU backend exists, the next frame runs on it.
  gate->Open();
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (pipeline.backend_name() != "metal" &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    result = pipeline.ProcessFrame(frame);
  }
  EXPECT_EQ(pipeline.ProcessFrame(frame).backend, "metal");

  // A required GPU waits only gpu_init_timeout, then construction fails.
  auto stuck = std::make_shared<Gate>();
  config.backend_name = "metal";
  config.gpu_init_timeout = std::chrono::milliseconds(20);
  config.gpu_backend_factory = [stuck](const apriltag::DetectorOptions&) {
    return std::make_shared<SlowGpuBackend>(stuck);
  };
  EXPECT_THROW(AprilTagPipeline{config}, std::invalid_argument);
  stuck->Open();
}

}  // namespace
}  // namespace talos::vision
