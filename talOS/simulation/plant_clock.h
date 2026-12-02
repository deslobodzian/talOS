#pragma once

// The physics backend's clock as both simulators print it, sim_gateway's
// analytic backend and the MuJoCo gateway's plant alike (README.md).

#include <cstdio>
#include <span>

namespace talos::simulation {

// Writes "stepped_s=S dropped_s=D dropped_ticks=N" into `out`, the seconds
// to the millisecond: the time the physics advanced, the time it dropped and
// the ticks that dropped it (PhysicsSimBackend::PlantTime's counts). Returns
// snprintf's result; `out` is always terminated when not empty. No
// allocation, so a loop hook may call it.
template <class PlantTime>
  requires requires(const PlantTime& time) {
    time.stepped_us;
    time.dropped_us;
    time.dropped_ticks;
  }
int FormatPlantClock(std::span<char> out, const PlantTime& time) noexcept {
  return std::snprintf(out.data(), out.size(),
                       "stepped_s=%.3f dropped_s=%.3f dropped_ticks=%llu",
                       static_cast<double>(time.stepped_us) * 1e-6,
                       static_cast<double>(time.dropped_us) * 1e-6,
                       static_cast<unsigned long long>(time.dropped_ticks));
}

}  // namespace talos::simulation
