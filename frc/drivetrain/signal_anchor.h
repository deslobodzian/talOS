#pragma once

// Hardware signal continuity and acquisition-time helpers for swerve odometry:
// - MeasurementWindow: bounds acquisition age and inter-signal skew across
//   device feedback samples.
// - ContinuousAnchor: publishes a device counter as one continuous value across
//   brief feedback gaps, re-anchoring on device resets, oversized gaps, or
//   physically impossible jumps.
// - SteerTurnTracker: integrates an absolute azimuth as continuous rotations so
//   coaxial drive-steer coupling is immune to 0/1-rotation wraps.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "talOS/geometry/so2.h"

namespace drivetrain {

// Ten 5 ms control ticks of age and four of skew bound the error from
// publishing asynchronous hardware readings without extrapolation.
inline constexpr std::int64_t kDefaultMaxMeasurementAgeNs = 50'000'000;
inline constexpr std::int64_t kDefaultMaxMeasurementSkewNs = 20'000'000;
// A step across a longer feedback gap re-anchors: the device may have
// restarted its count meanwhile, and its reset can reach /hw/status after its
// first new sample.
inline constexpr std::int64_t kDefaultMaxBridgedGapNs = 100'000'000;
inline constexpr double kSecondsPerNs = 1e-9;

struct MeasurementWindow {
  explicit MeasurementWindow(
      std::int64_t now_ns,
      std::int64_t max_age_ns = kDefaultMaxMeasurementAgeNs,
      std::int64_t max_skew_ns = kDefaultMaxMeasurementSkewNs)
      : now_ns{now_ns},
        oldest_ns{now_ns},
        max_age_ns{max_age_ns},
        max_skew_ns{max_skew_ns} {}

  void Add(std::optional<std::int64_t> sample_ns) {
    if (!sample_ns || *sample_ns <= 0 || *sample_ns > now_ns ||
        now_ns - *sample_ns > max_age_ns) {
      known = false;
      return;
    }
    oldest_ns = std::min(oldest_ns, *sample_ns);
    newest_ns = std::max(newest_ns, *sample_ns);
  }

  bool Valid() const {
    return known && newest_ns > 0 && newest_ns - oldest_ns <= max_skew_ns;
  }

  std::int64_t now_ns;
  std::int64_t oldest_ns;
  std::int64_t newest_ns{0};
  std::int64_t max_age_ns;
  std::int64_t max_skew_ns;
  bool known{true};
};

// Publishes a device count as one continuous value. A sample's step from the
// last published value is motion, across feedback gaps too, unless the count
// may have restarted: a device reset reported since the previous sample, more
// than max_bridged_gap_ns of acquisition time since it, or a step faster than
// max_rate per second over that time plus margin_s. Such a sample re-anchors
// the count to the last published value instead.
struct ContinuousAnchor {
  double Publish(double raw, double last, std::int64_t sample_ns,
                 std::uint32_t reset_count, double margin_s) {
    const double fallback = std::isfinite(last) ? last : 0.0;
    if (!std::isfinite(raw) || !std::isfinite(last) || !std::isfinite(offset) ||
        !std::isfinite(margin_s) || !std::isfinite(max_rate)) {
      return fallback;
    }
    double next_offset = offset;
    const double unwrapped_step = raw + next_offset - last;
    double step = unwrapped_step;
    if (wrapped && std::isfinite(unwrapped_step)) {
      step = talos::geometry::WrapAngle(unwrapped_step);
    }
    const std::int64_t gap_ns = sample_ns - previous_ns;
    const double gap_s =
        static_cast<double>(std::max<std::int64_t>(gap_ns, 0)) * kSecondsPerNs;
    const bool reanchor =
        seen && (reset_count != resets || gap_ns > max_bridged_gap_ns ||
                 !std::isfinite(step) ||
                 std::abs(step) > max_rate * (gap_s + margin_s));
    if (reanchor) {
      next_offset = last - raw;
    } else if (seen && wrapped && std::isfinite(step)) {
      constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
      next_offset +=
          std::round((step - unwrapped_step) / kTwoPiRad) * kTwoPiRad;
    }
    const double published = raw + next_offset;
    if (!std::isfinite(next_offset) || !std::isfinite(published)) {
      return fallback;
    }
    offset = next_offset;
    seen = true;
    previous_ns = sample_ns;
    resets = reset_count;
    return published;
  }

  double max_rate{0.0};  // count units per second
  bool wrapped{false};   // radians: steps are judged modulo a turn
  std::int64_t max_bridged_gap_ns{kDefaultMaxBridgedGapNs};
  double offset{0.0};
  std::int64_t previous_ns{0};
  std::uint32_t resets{0};
  bool seen{false};
};

// Tracks a module's steering as one continuous count of rotations from its
// first reading, for coaxial drive-steer coupling: each reading's step is
// taken the short way round (modulo 1 rotation), so an azimuth wrap is never
// a turn of steering. A module cannot steer half a rotation between readings.
struct SteerTurnTracker {
  void Observe(double rot) {
    if (!std::isfinite(rot)) return;
    if (seen) turns += std::remainder(rot - last, 1.0);
    last = rot;
    seen = true;
  }

  double turns{0.0};
  double last{0.0};
  bool seen{false};
};

}  // namespace drivetrain
