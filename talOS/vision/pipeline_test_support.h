#pragma once

// Fixtures shared by the pipeline's tests (pipeline_test.cc, its fast cases,
// and pipeline_real_clock_test.cc, the cases that wait on the background GPU
// thread): a camera config with tag 0 on the field, a frame holding that tag,
// and a GPU backend whose construction blocks on a gate.

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include "talOS/vision/compute_backend.h"
#include "talOS/vision/pipeline.h"
#include "talOS/vision/synthetic_source.h"

namespace talos::vision::pipeline_test {

inline PipelineConfig Config() {
  PipelineConfig config;
  config.intrinsics.fx = 500;
  config.intrinsics.fy = 500;
  config.intrinsics.cx = 320;
  config.intrinsics.cy = 240;
  config.intrinsics.image_width = 640;
  config.intrinsics.image_height = 480;
  config.mounting = CameraMounting::Identity();
  config.layout.set_default_tag_size_m(0.20);
  config.layout.SetTagPose(
      0, talos::geometry::SE3<double>(talos::geometry::SO3<double>::Identity(),
                                      Eigen::Vector3d(3, 0, 0.5)));
  config.validation_options.max_ambiguity = 1;
  return config;
}

inline Frame TagFrame() {
  SyntheticCameraSource source(0, "synthetic",
                               {640, 480, 0, PixelFormat::kGray8});
  source.AddTag(
      {.tag_id = 0, .center_x = 320, .center_y = 240, .size_pixels = 160});
  return source.GenerateFrame();
}

// Stands in for Metal: its construction blocks until the gate opens, like
// pipeline compilation waiting on Apple's compiler-cache lock (INC-7).
struct Gate {
  std::mutex mutex;
  std::condition_variable cv;
  bool open = false;
  void Open() {
    {
      std::lock_guard lock(mutex);
      open = true;
    }
    cv.notify_all();
  }
  void Wait() {
    std::unique_lock lock(mutex);
    cv.wait(lock, [this] { return open; });
  }
};

class SlowGpuBackend : public ComputeBackend {
 public:
  explicit SlowGpuBackend(const std::shared_ptr<Gate>& gate) { gate->Wait(); }
  std::string name() const override { return "metal"; }
  std::string device_info() const override { return "test gpu"; }
  bool supports_gpu() const override { return true; }
  BackendExecutionResult Execute(const Frame& frame) override {
    auto result = cpu_.Execute(frame);
    result.effective_backend = "metal";
    return result;
  }

 private:
  CpuAprilTagBackend cpu_;
};

}  // namespace talos::vision::pipeline_test
