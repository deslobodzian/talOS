#pragma once

#include <chrono>
#include <cstdint>

#include "RioLog.h"

namespace talos::rio::phoenix_internal {

inline constexpr uint64_t kNsPerUs = 1'000;
// CANrange's ShortRange100Hz ToF mode measures at 100 Hz; capping its status
// signal update frequency here avoids redundant CAN frames and aligns
// NoteLateness with its physical measurement period.
inline constexpr double kCanRangeSignalMaxHz = 100.0;

// One clock_gettime(CLOCK_MONOTONIC) per phase boundary of the tick.
inline uint64_t NowNs() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

// Adds the time from construction to destruction to `phase`, for a call
// with several returns.
class PhaseTimer {
 public:
  PhaseTimer(RioLog& log, TickPhase phase)
      : log_{log}, phase_{phase}, start_ns_{NowNs()} {}
  ~PhaseTimer() {
    const uint64_t end_ns = NowNs();
    log_.AddPhase(phase_, end_ns > start_ns_ ? end_ns - start_ns_ : 0);
  }
  PhaseTimer(const PhaseTimer&) = delete;
  PhaseTimer& operator=(const PhaseTimer&) = delete;

 private:
  RioLog& log_;
  TickPhase phase_;
  uint64_t start_ns_;
};

}  // namespace talos::rio::phoenix_internal
