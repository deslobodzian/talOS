#pragma once

// Converts a Phoenix 6 `CANBusStatus` reading (`CANBus::GetStatus()`) into
// `talos::hardware::CanBusSample` while tracking per-slot read failures and
// stale fallback state. Kept free of SystemCore SDK headers so every edge case
// is unit-testable on macOS/Linux hosts (REQ-SAFE-11, REQ-DEV-34).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"

namespace talos::systemcore {

struct RawCanBusReading {
  bool ok{false};
  float utilization_frac{0.0f};
  uint32_t bus_off_count{0};
  uint32_t transmit_buffer_full_count{0};
  uint32_t receive_error_count{0};
  uint32_t transmit_error_count{0};
};

class CanBusStatusTracker {
 public:
  void Reset() noexcept {
    read_failures_.fill(0);
    last_good_.fill({});
    has_good_.fill(false);
  }

  hardware::CanBusSample Update(std::size_t slot,
                                const RawCanBusReading& raw) noexcept {
    if (slot >= hardware::kMaxCanBuses) {
      return {};
    }
    const bool usable = raw.ok && std::isfinite(raw.utilization_frac) &&
                        raw.utilization_frac >= 0.0f;
    if (usable) {
      hardware::CanBusSample sample{};
      sample.utilization_frac = std::clamp(raw.utilization_frac, 0.0f, 1.0f);
      sample.bus_off_count = raw.bus_off_count;
      sample.transmit_buffer_full_count = raw.transmit_buffer_full_count;
      sample.read_failure_count = read_failures_[slot];
      sample.receive_error_count = raw.receive_error_count;
      sample.transmit_error_count = raw.transmit_error_count;
      sample.read_state = hardware::CanBusReadState::kOk;
      last_good_[slot] = sample;
      has_good_[slot] = true;
      return sample;
    }

    if (read_failures_[slot] < std::numeric_limits<uint32_t>::max()) {
      ++read_failures_[slot];
    }
    if (has_good_[slot]) {
      hardware::CanBusSample stale = last_good_[slot];
      stale.read_failure_count = read_failures_[slot];
      stale.read_state = hardware::CanBusReadState::kStale;
      return stale;
    }

    hardware::CanBusSample failed{};
    failed.utilization_frac = 0.0f;
    failed.read_failure_count = read_failures_[slot];
    failed.read_state = hardware::CanBusReadState::kFailed;
    return failed;
  }

 private:
  std::array<uint32_t, hardware::kMaxCanBuses> read_failures_{};
  std::array<hardware::CanBusSample, hardware::kMaxCanBuses> last_good_{};
  std::array<bool, hardware::kMaxCanBuses> has_good_{};
};

}  // namespace talos::systemcore
