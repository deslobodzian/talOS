#pragma once

// Reusable C++23 3D multi-object tracker node library
// (//frc/perception/world_tracker:world_tracker_node).
//
// Reads camera extrinsics/intrinsics via node.param_of<double>(cam, ...),
// subscribes to Pose3d and ObjectDetectionFrame feeds (Wake::kAtDrain), and
// publishes world::WorldState on relative "state" (/world/state) and
// world::WorldTrackerStatus on relative "status" (/world/status) every tick
// with zero heap allocations in update() (REQ-CONTRACT-25, REQ-RT-06).
//
// Wrap WorldTrackerNode in a thin talos_cc_node inside your robot repository.

#include <cstdint>
#include <string>
#include <vector>

#include "frc/perception/world_tracker/world_tracker.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace frc::perception::world_tracker {

class WorldTrackerNode {
 public:
  explicit WorldTrackerNode(talos::Node& node);

  void update();

  const WorldTracker& tracker() const noexcept { return tracker_; }

 private:
  struct ParsedConfig {
    TrackerConfig tracker_cfg{};
    std::string ego_pose_topic;
    std::vector<std::string> detection_topics;
  };

  static ParsedConfig ParseConfig(talos::Node& node);
  WorldTrackerNode(talos::Node& node, ParsedConfig cfg);

  std::uint64_t NowNs() const noexcept;

  talos::Node& node_;
  WorldTracker tracker_;

  talos::Subscription<world::Pose3d> ego_pose_sub_;
  std::vector<talos::Subscription<world::ObjectDetectionFrame>> detection_subs_;
  talos::Publisher<world::WorldState> state_pub_;
  talos::Publisher<world::WorldTrackerStatus> status_pub_;

  world::WorldState state_out_{};
  world::WorldTrackerStatus status_out_{};
};

}  // namespace frc::perception::world_tracker
