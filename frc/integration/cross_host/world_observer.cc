#include "frc/integration/cross_host/world_observer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "world_tracker/topics.h"

namespace frc::integration::cross_host {
namespace {

constexpr std::uint32_t kMaxWorldObjects = 32;

bool IsWorldObjectFinite(const world::WorldObject& obj) noexcept {
  return std::isfinite(obj.x_m()) && std::isfinite(obj.y_m()) &&
         std::isfinite(obj.z_m()) && std::isfinite(obj.vx_mps()) &&
         std::isfinite(obj.vy_mps()) && std::isfinite(obj.vz_mps()) &&
         std::isfinite(obj.yaw_rad()) && std::isfinite(obj.radius_m()) &&
         std::isfinite(obj.confidence_frac());
}

}  // namespace

WorldObserverNode::WorldObserverNode(talos::Node& node)
    : world_sub_(node.subscribe<world::WorldState>(
          ::world_tracker::topics::kState,
          [this](const world::WorldState& state) { OnWorldState(state); },
          talos::Wake::kOnPublish)) {}

void WorldObserverNode::OnWorldState(const world::WorldState& state) noexcept {
  ++received_count_;
  if (last_sample_time_ns_ > 0 &&
      state.sample_time_ns() < last_sample_time_ns_) {
    ++monotonic_violation_count_;
  }
  last_sample_time_ns_ = state.sample_time_ns();
  last_object_count_ = state.object_count();

  const std::uint32_t count =
      std::min<std::uint32_t>(state.object_count(), kMaxWorldObjects);
  bool all_finite = true;
  for (std::uint32_t i = 0; i < count; ++i) {
    if (!IsWorldObjectFinite(*state.objects()->Get(i))) {
      all_finite = false;
      break;
    }
  }
  if (!all_finite) {
    ++non_finite_count_;
  }
  if (count > 0) {
    last_object0_last_seen_ns_ = state.objects()->Get(0)->last_seen_ns();
  } else {
    last_object0_last_seen_ns_ = 0;
  }
  if (state.valid() && state.pose_valid() && all_finite) {
    ++valid_count_;
  }
}

}  // namespace frc::integration::cross_host
