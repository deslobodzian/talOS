#pragma once

// Deterministic portable PRNG and opt-in sensor noise / CAN status jitter
// configuration (REQ-DEV-55).

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

namespace talos::hardware::sim {

// Explicit portable PRNG (SplitMix64 + Box-Muller): zero dependence on
// std::normal_distribution, whose algorithm varies across standard libraries,
// guaranteeing bit-identical outputs for a given seed across hosts
// (REQ-DEV-55).
struct SplitMix64 {
  // Canonical SplitMix64 Weyl increment and Stafford Mix13 constants.
  static constexpr uint64_t kGamma = 0x9E3779B97F4A7C15ULL;
  static constexpr uint64_t kMixMul1 = 0xBF58476D1CE4E5B9ULL;
  static constexpr uint64_t kMixMul2 = 0x94D049BB133111EBULL;
  static constexpr unsigned kMixShift1 = 30;
  static constexpr unsigned kMixShift2 = 27;
  static constexpr unsigned kMixShift3 = 31;
  static constexpr unsigned kHigh32Shift = 32;
  // Discard the low 11 bits to obtain a uniform 53-bit IEEE-754 mantissa.
  static constexpr unsigned kMantissaDiscardBits = 11;
  // 2^-53: maps integers in [1, 2^53] onto (0, 1].
  static constexpr double kInvTwoPow53 = 1.0 / 9007199254740992.0;

  uint64_t state{0};
  bool has_spare{false};
  double spare{0.0};

  static constexpr uint64_t Mix(uint64_t a, uint64_t b) {
    uint64_t z = a ^ (b * kGamma + kGamma);
    z = (z ^ (z >> kMixShift1)) * kMixMul1;
    z = (z ^ (z >> kMixShift2)) * kMixMul2;
    return z ^ (z >> kMixShift3);
  }

  uint64_t NextU64() {
    uint64_t z = (state += kGamma);
    z = (z ^ (z >> kMixShift1)) * kMixMul1;
    z = (z ^ (z >> kMixShift2)) * kMixMul2;
    return z ^ (z >> kMixShift3);
  }

  // Uniform integer in [0, max_inclusive].
  uint32_t NextBoundedU32(uint32_t max_inclusive) {
    if (max_inclusive == 0) return 0;
    const uint64_t r = NextU64() >> kHigh32Shift;
    if (max_inclusive == std::numeric_limits<uint32_t>::max()) {
      return static_cast<uint32_t>(r);
    }
    return static_cast<uint32_t>(
        (r * (static_cast<uint64_t>(max_inclusive) + 1ULL)) >> kHigh32Shift);
  }

  // Uniform double in (0, 1], strictly positive so log(u1) is always finite.
  double NextUniformOpen0Closed1() {
    return static_cast<double>((NextU64() >> kMantissaDiscardBits) + 1ULL) *
           kInvTwoPow53;
  }

  // Standard normal N(0, 1) via Box-Muller transform.
  double NextNormal() {
    if (has_spare) {
      has_spare = false;
      return spare;
    }
    constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
    const double u1 = NextUniformOpen0Closed1();
    const double u2 = NextUniformOpen0Closed1();
    const double r = std::sqrt(-2.0 * std::log(u1));
    const double theta = kTwoPiRad * u2;
    spare = r * std::sin(theta);
    has_spare = true;
    return r * std::cos(theta);
  }
};

// Opt-in deterministic sensor noise and CAN status-frame jitter (REQ-DEV-55).
// All-zero defaults preserve bit-for-bit legacy behavior.
struct NoiseModel {
  uint64_t seed{0};
  uint32_t can_status_jitter_us{0};
  double gyro_rate_noise_radps{0.0};
  double gyro_bias_walk_radps_per_sqrt_s{0.0};
  double encoder_position_noise_rot{0.0};
  double encoder_velocity_noise_rps{0.0};

  bool operator==(const NoiseModel&) const = default;
};

}  // namespace talos::hardware::sim
