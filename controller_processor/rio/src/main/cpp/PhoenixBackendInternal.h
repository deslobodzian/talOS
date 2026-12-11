#pragma once

#include <chrono>
#include <cstdint>
#include <ctre/phoenix6/TalonFX.hpp>

#include "RioLog.h"
#include "hardware/config.h"

namespace talos::rio::phoenix_internal {

inline constexpr uint64_t kNsPerUs = 1'000;
inline constexpr int kConfigRetryAttempts = 5;
// CANrange's ShortRange100Hz ToF mode measures at 100 Hz; capping its status
// signal update frequency here avoids redundant CAN frames and aligns
// NoteLateness with its physical measurement period.
inline constexpr double kCanRangeSignalMaxHz = 100.0;

// CTRE guidance: retry config/rate calls up to 5 times (~0.5 s bound) while a
// device boots or comes up in desktop simulation.
template <typename Call>
ctre::phoenix::StatusCode Retry(Call&& call) {
  ctre::phoenix::StatusCode status = call();
  for (int attempt = 1; attempt < kConfigRetryAttempts && !status.IsOK();
       ++attempt) {
    status = call();
  }
  return status;
}

template <typename Slot>
void SetGains(Slot& slot, const talos::hardware::Gains& gains) {
  slot.kP = gains.p;
  slot.kI = gains.i;
  slot.kD = gains.d;
  slot.kS = gains.s;
  slot.kV = gains.v;
  slot.kA = gains.a;
  slot.kG = gains.g;
  slot.GravityType =
      gains.gravity_type == talos::hardware::GravityType::kArmCosine
          ? ctre::phoenix6::signals::GravityTypeValue::Arm_Cosine
          : ctre::phoenix6::signals::GravityTypeValue::Elevator_Static;
}

template <typename MotionMagicCfg>
void FillMotionMagic(MotionMagicCfg& mm, double cruise_velocity_rps,
                     double acceleration_rps2, double jerk_rps3, double expo_kv,
                     double expo_ka) {
  mm.MotionMagicCruiseVelocity = units::turns_per_second_t{cruise_velocity_rps};
  mm.MotionMagicAcceleration =
      units::turns_per_second_squared_t{acceleration_rps2};
  mm.MotionMagicJerk = decltype(mm.MotionMagicJerk){jerk_rps3};
  mm.MotionMagicExpo_kV = decltype(mm.MotionMagicExpo_kV){expo_kv};
  mm.MotionMagicExpo_kA = decltype(mm.MotionMagicExpo_kA){expo_ka};
}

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
