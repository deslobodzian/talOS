#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "talOS/vision/camera_source.h"
namespace talos::vision {
struct CaptureDevice {
  std::string id, name;
  std::vector<CameraMode> modes;
};
struct CameraSourceConfig {
  uint32_t camera_id{0};
  std::string device_path;
  uint32_t width{1280};
  uint32_t height{720};
  double fps{60.0};
  PixelFormat format{PixelFormat::kGray8};
  double exposure_ms{0.0};
  double gain{0.0};
  bool auto_exposure{false};
  bool auto_gain{false};
};
// A frame duration as AVFoundation states one: value / timescale seconds.
struct FrameDuration {
  int64_t value{0};
  int32_t timescale{1};
  constexpr bool operator==(const FrameDuration&) const = default;
  constexpr double seconds() const {
    return static_cast<double>(value) / timescale;
  }
};
// The frame duration to set for `fps` in a format's frame-rate range
// [min_fps, max_fps], whose shortest and longest durations are `shortest` and
// `longest`, or nullopt when the range does not hold `fps`. UVC frame
// intervals are integers of 100 ns, so a camera's 30, 60 and 120 fps reach
// AVFoundation as single-rate ranges at 30.00003, 60.00024 and 120.00048 fps;
// a relative 1e-4 tolerance accepts them and stays far below the gap between
// two rates a camera offers. AVFoundation throws on a duration outside the
// range, so a rate at an end gets that end's own duration and any other gets
// 1 / fps clamped into the range.
inline std::optional<FrameDuration> FrameDurationFor(double fps, double min_fps,
                                                     double max_fps,
                                                     FrameDuration shortest,
                                                     FrameDuration longest) {
  if (!std::isfinite(fps) || !std::isfinite(min_fps) ||
      !std::isfinite(max_fps) || fps <= 0.0 || min_fps <= 0.0 ||
      max_fps <= 0.0 || min_fps > max_fps || shortest.value <= 0 ||
      shortest.timescale <= 0 || longest.value <= 0 || longest.timescale <= 0) {
    return std::nullopt;
  }
  constexpr double kTolerance = 1e-4;
  const auto near = [&](double rate) {
    return std::abs(fps - rate) <= rate * kTolerance;
  };
  if (near(max_fps)) return shortest;
  if (near(min_fps)) return longest;
  if (!(fps > min_fps && fps < max_fps)) return std::nullopt;
  FrameDuration duration{1000, 1};
  const double scaled = fps * 1000.0;
  if (scaled >= 1.0 &&
      scaled <= static_cast<double>(std::numeric_limits<int32_t>::max())) {
    duration = {
        1000, std::max<int32_t>(1, static_cast<int32_t>(std::lround(scaled)))};
  } else if (scaled < 1.0) {
    const double seconds = 1.0 / fps;
    if (!std::isfinite(seconds) ||
        seconds >
            static_cast<double>(std::numeric_limits<int64_t>::max()) / 1000.0) {
      return longest;
    }
    duration = {std::max<int64_t>(1, std::llround(seconds * 1000.0)), 1000};
  } else {
    return std::nullopt;
  }
  if (duration.seconds() < shortest.seconds()) return shortest;
  if (duration.seconds() > longest.seconds()) return longest;
  return duration;
}

inline constexpr double kMaxAVFoundationPresentationAgeS = 5.0;

struct AVFoundationResolvedTimestamp {
  int64_t capture_time_ns{0};
  TimestampKind kind{TimestampKind::kDelivery};
  TimestampMappingQuality quality{TimestampMappingQuality::kEstimated};
  constexpr bool operator==(const AVFoundationResolvedTimestamp&) const =
      default;
};

// A sample buffer's capture time in the node clock. `host_mapped` is whether
// the session has a synchronization clock and the presentation time (PTS) is
// numeric; `age_s` is the host clock's reading less the PTS converted to the
// host clock, in seconds (CMTimeGetSeconds of the CMTimeSubtract). A mapped
// age in [0 s, 5 s) is accepted: the frame is stamped `node_now_ns`, the
// node clock read after the host clock, less the age, with
// TimestampKind::kPresentation (the PTS, not asserted to be the exposure's
// midpoint) and TimestampMappingQuality::kInterpolated. The age converts to
// nanoseconds here only: `age_s * 1e9` rounded to the nearest double, then
// truncated toward zero. Anything else (unmapped, NaN or infinite, a PTS
// after the host reading, 5 s or older, or an age longer than `node_now_ns`,
// which would map before the node clock's zero) falls back to
// `node_delivery_ns`, the node clock read when the frame was built, with
// TimestampKind::kDelivery and TimestampMappingQuality::kEstimated.
inline AVFoundationResolvedTimestamp ResolveAVFoundationTimestamp(
    bool host_mapped, double age_s, int64_t node_now_ns,
    int64_t node_delivery_ns) {
  if (host_mapped && std::isfinite(age_s) && age_s >= 0 &&
      age_s < kMaxAVFoundationPresentationAgeS) {
    const auto age_ns = static_cast<int64_t>(age_s * 1e9);
    if (node_now_ns >= age_ns) {
      return {node_now_ns - age_ns, TimestampKind::kPresentation,
              TimestampMappingQuality::kInterpolated};
    }
  }
  return {node_delivery_ns, TimestampKind::kDelivery,
          TimestampMappingQuality::kEstimated};
}
// One call AVFoundation makes to a video data output's sample buffer
// delegate.
enum class AVFoundationDelegateEvent : uint8_t {
  kDelivered,   // didOutputSampleBuffer, a buffer the source can read
  kUnreadable,  // didOutputSampleBuffer, a buffer with no pixels
  kDiscarded,   // didDropSampleBuffer, no reason attached
  // didDropSampleBuffer, kCMSampleBufferDroppedFrameReason_FrameWasLate
  // attached.
  kDiscardedLate,
};
struct AVFoundationDelegateTally {
  uint64_t delivered{0};  // frames the frame callback received
  uint64_t dropped{0};    // the source's dropped_frames()
  constexpr bool operator==(const AVFoundationDelegateTally&) const = default;
};
// Test seam, macOS only: what a running source counts when its capture
// delegate, wired as Start() wires it, receives `events` in order with
// sample buffers made here. It opens no camera and asks for no permission.
AVFoundationDelegateTally AVFoundationDelegateTallyForTesting(
    const std::vector<AVFoundationDelegateEvent>& events);
std::unique_ptr<CameraSource> CreatePlatformCameraSource(
    const CameraSourceConfig& config);
// No discovery, permissions, or camera access until explicitly called by live
// Start.
std::vector<CaptureDevice> DiscoverCaptureDevices();
std::unique_ptr<CameraSource> CreateCaptureSource(uint32_t camera_id,
                                                  const std::string& device_id);
}  // namespace talos::vision
