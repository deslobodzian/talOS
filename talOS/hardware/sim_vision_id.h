#pragma once

// Deterministic FNV-1a 32-bit camera ID contract shared between MuJoCo's
// /sim/state/vision publisher and simulated vision camera nodes without
// pulling MuJoCo into node builds (REQ-DEV-54).

#include <cstdint>
#include <string_view>

namespace talos::hardware::sim {

// Standard 32-bit FNV-1a offset basis and prime (Fowler-Noll-Vo hash).
inline constexpr uint32_t kVisionCameraFnvOffsetBasis = 2166136261u;
inline constexpr uint32_t kVisionCameraFnvPrime = 16777619u;

// Computes the deterministic FNV-1a 32-bit camera ID derived from a camera
// subsystem's talOS node name (shared contract with sim.VisionVisibility;
// REQ-DEV-54).
constexpr uint32_t VisionCameraId(std::string_view name) noexcept {
  uint32_t hash = kVisionCameraFnvOffsetBasis;
  for (const unsigned char c : name) {
    hash ^= c;
    hash *= kVisionCameraFnvPrime;
  }
  return hash;
}

}  // namespace talos::hardware::sim
