#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "geometry/geometry_generated.h"
#include "talOS/node/node.h"

namespace localizer {

// A pose estimator.
// Reads geometry.PoseObservation from each camera node listed in `cameras`
// (/<camera>/state) and publishes geometry.PoseEstimate on its own state
// topic every tick. Each camera is read through a callback subscription,
// which delivers every observation in sequence (a latest-value read would lose
// all but the newest per tick); the callback queues at most 64 per camera (the
// oldest is dropped and counted as rejected) and update() checks every queued
// one. Only update() reads the queues, so the callback waits for the drain
// before it (at-drain) instead of waking the node for every frame. As
// generated it follows the most certain usable observation of the tick and is
// valid while one arrived within observation_timeout_us; fuse odometry here
// (for example wpimath's SwerveDrive4PoseEstimator or a GTSAM smoother, from
// talOS's Python requirements). It drives nothing, so it runs whether the
// robot is enabled or not.
class Localizer {
 public:
  using State = geometry::PoseEstimate;
  using Observation = geometry::PoseObservation;
  // Observations queued per camera between two update()s: the framework's
  // per-topic, per-drain delivery cap, over a second of a 60 fps camera.
  static constexpr std::size_t kMaxPendingObservations = 64;

  // The camera callbacks capture `this`: the node stays where it was built.
  Localizer(const Localizer&) = delete;
  Localizer& operator=(const Localizer&) = delete;
  Localizer(Localizer&&) = delete;
  Localizer& operator=(Localizer&&) = delete;

  explicit Localizer(talos::Node& node);

  void update();

 private:
  // A fixed ring of the newest observations, oldest first: no allocation
  // after construction.
  struct Pending {
    std::array<Observation, kMaxPendingObservations> slots{};
    std::size_t head = 0;  // index of the oldest
    std::size_t count = 0;
  };

  void Queue(std::size_t camera, const Observation& o);

  talos::Node& node_;
  talos::Duration timeout_;
  std::vector<talos::Subscription<Observation>> cameras_;
  std::vector<Pending> pending_;  // per camera, in sequence
  talos::Publisher<State> state_;
  geometry::Pose2d pose_{};  // held while no usable observation arrives
  std::uint64_t sample_time_ns_{0};
  std::optional<talos::Time> last_accepted_;
  std::uint32_t accepted_{0};
  std::uint32_t rejected_{0};
};

}  // namespace localizer
