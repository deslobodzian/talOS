#pragma once

// Test-only consumer of /world/state on the Linux host
// (//frc/integration/cross_host:world_observer).
//
// Registers a real non-reads_graph WATCHER in Pass-1 DeclaredGraph so
// RtmsUdpNode can relay /world/state onto Linux, and validates finite fields
// and monotonic translated timestamps with zero hot-path heap allocations.

#include <cstdint>

#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace frc::integration::cross_host {

class WorldObserverNode {
 public:
  explicit WorldObserverNode(talos::Node& node);

  void update() {}

  std::uint64_t received_count() const noexcept { return received_count_; }
  std::uint64_t valid_count() const noexcept { return valid_count_; }
  std::uint64_t last_sample_time_ns() const noexcept {
    return last_sample_time_ns_;
  }
  std::uint32_t last_object_count() const noexcept {
    return last_object_count_;
  }
  std::uint64_t last_object0_last_seen_ns() const noexcept {
    return last_object0_last_seen_ns_;
  }
  std::uint64_t monotonic_violation_count() const noexcept {
    return monotonic_violation_count_;
  }
  std::uint64_t non_finite_count() const noexcept { return non_finite_count_; }

 private:
  void OnWorldState(const world::WorldState& state) noexcept;

  talos::Subscription<world::WorldState> world_sub_;
  std::uint64_t received_count_{0};
  std::uint64_t valid_count_{0};
  std::uint64_t last_sample_time_ns_{0};
  std::uint32_t last_object_count_{0};
  std::uint64_t last_object0_last_seen_ns_{0};
  std::uint64_t monotonic_violation_count_{0};
  std::uint64_t non_finite_count_{0};
};

}  // namespace frc::integration::cross_host
