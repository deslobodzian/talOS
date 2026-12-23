#pragma once

// CAN 2.0 bus-utilization budgeting and safe control-TX deduplication for
// SystemCore (`RealSystemCoreBackend`). Keeps 250 Hz closed-loop motion
// feedback (TalonFX Position/Velocity + Pigeon2 Yaw) and 0 ms latency on every
// setpoint change or neutral stop while trimming redundant diagnostics, unused
// background frames, and identical periodic TX frames so 1 Mbps classic CAN
// stays well clear of saturation.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "talOS/hardware/config.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/messages.h"

namespace talos::systemcore::can_budget {

inline constexpr double kUsPerS = 1'000'000.0;

// Non-master diagnostic signals (MotorVoltage, StatorCurrent, SupplyCurrent,
// FaultField) feed telemetry and fault masks, not the control loop. 10 Hz
// (100 ms) saves ~14% of a 1 Mbps CAN 2.0 bus on 8 motors vs 50 Hz.
inline constexpr double kDiagnosticSignalMaxHz = 10.0;
inline constexpr double kDiagnosticMaxAgePeriods = 2.5;

// Device temperature changes over tens of seconds; 2 Hz keeps freshness well
// below thermal time constants while freeing 16 fps across 8 motors.
inline constexpr double kTempSignalMaxHz = 2.0;
inline constexpr double kTempMaxAgeS = 1.25;

// Master motors with followers keep MotorVoltage/DutyCycle >= 20 Hz so Phoenix
// follower frames track smoothly.
inline constexpr double kFollowerSignalMinHz = 20.0;

// CANcoder fused feedback inside TalonFX + 100 ms connectivity checks only
// need 50 Hz (20 ms period = 5x faster than command_timeout_us); 250 Hz steer
// angles come from the steer TalonFX's fused Position/Velocity frame.
inline constexpr double kCanCoderSignalMaxHz = 50.0;

// Pigeon2 Pitch/Roll feed ego_pose3d; 100 Hz (10 ms max age) stays well inside
// swerve's 20 ms MeasurementWindow skew bound while Yaw runs at full status_hz.
inline constexpr double kPigeonAttitudeMaxHz = 100.0;
inline constexpr double kCanRangeSignalMaxHz = 100.0;

// OptimizeBusUtilization(0 Hz) disables unused background status frames on
// TalonFX/Pigeon2/CANdle; CANcoder keeps 4 Hz so internal MagnetHealth/Fault
// frames stay alive for FusedCANcoder.
inline constexpr double kOptimizeZeroHz = 0.0;
inline constexpr double kCanCoderOptimizeHz = 4.0;

// Redundant control-TX refresh intervals (both well below Phoenix's 100 ms
// motor safety timeout):
// - Active unchanged setpoints refresh at 50 Hz (every 20 ms).
// - Confirmed-neutral motors refresh at 25 Hz (every 40 ms).
// Any mode/setpoint change, transition to neutral, reset, or send failure
// transmits immediately on that exact tick (0 ms added latency).
inline constexpr uint64_t kActiveRefreshPeriodUs = 20'000;
inline constexpr uint64_t kNeutralRefreshPeriodUs = 40'000;

inline double MotorDiagnosticHz(double status_hz,
                                bool is_master_output) noexcept {
  const double base_hz = std::min(status_hz, kDiagnosticSignalMaxHz);
  if (is_master_output) {
    return std::min(status_hz, std::max(base_hz, kFollowerSignalMinHz));
  }
  return base_hz;
}

inline double MotorTempHz(double status_hz) noexcept {
  return std::min(status_hz, kTempSignalMaxHz);
}

inline double DiagnosticMaxAgeS(double status_hz) noexcept {
  const double base_s =
      static_cast<double>(hardware::DiagnosticMaxAgeUs(status_hz)) / kUsPerS;
  const double diag_hz = MotorDiagnosticHz(status_hz, false);
  if (!std::isfinite(diag_hz) || diag_hz <= 0.0) return base_s;
  return std::max(base_s, kDiagnosticMaxAgePeriods / diag_hz);
}

inline double TempMaxAgeS(double status_hz) noexcept {
  const double temp_hz = MotorTempHz(status_hz);
  if (!std::isfinite(temp_hz) || temp_hz <= 0.0) return kTempMaxAgeS;
  return std::max(kTempMaxAgeS, kDiagnosticMaxAgePeriods / temp_hz);
}

inline double SensorSignalHz(hardware::SensorKind kind, bool is_attitude,
                             double status_hz) noexcept {
  switch (kind) {
    case hardware::SensorKind::kCANcoder:
      return std::min(status_hz, kCanCoderSignalMaxHz);
    case hardware::SensorKind::kPigeon2:
      return is_attitude ? std::min(status_hz, kPigeonAttitudeMaxHz)
                         : status_hz;
    case hardware::SensorKind::kCANrange:
      return std::min(status_hz, kCanRangeSignalMaxHz);
  }
  return status_hz;
}

inline double OptimizeHzForSensor(hardware::SensorKind kind) noexcept {
  return kind == hardware::SensorKind::kCANcoder ? kCanCoderOptimizeHz
                                                 : kOptimizeZeroHz;
}

class MotorTxThrottle {
 public:
  void Reset() noexcept { slots_.fill({}); }

  void Invalidate(std::size_t index) noexcept {
    if (index < slots_.size()) slots_[index].valid = false;
  }

  bool ShouldSendNeutral(std::size_t index, uint64_t now_us,
                         bool force = false) const noexcept {
    if (force || index >= slots_.size()) return true;
    const Slot& s = slots_[index];
    if (!s.valid || !s.is_neutral) return true;
    if (now_us < s.sent_us) return true;
    return (now_us - s.sent_us) >= kNeutralRefreshPeriodUs;
  }

  void RecordNeutral(std::size_t index, uint64_t now_us, bool ok) noexcept {
    if (index >= slots_.size()) return;
    if (!ok) {
      slots_[index].valid = false;
      return;
    }
    slots_[index] = Slot{
        .valid = true,
        .is_neutral = true,
        .req = {},
        .duty_cap = 0.0,
        .sent_us = now_us,
    };
  }

  bool ShouldSendActive(std::size_t index, const hardware::MotorRequest& req,
                        double duty_cap, uint64_t now_us) const noexcept {
    if (index >= slots_.size()) return true;
    const Slot& s = slots_[index];
    if (!s.valid || s.is_neutral) return true;
    if (s.req.id != req.id || s.req.mode != req.mode ||
        s.req.slot != req.slot || s.req.demand != req.demand ||
        s.req.feedforward_v != req.feedforward_v || s.duty_cap != duty_cap) {
      return true;
    }
    if (now_us < s.sent_us) return true;
    return (now_us - s.sent_us) >= kActiveRefreshPeriodUs;
  }

  void RecordActive(std::size_t index, const hardware::MotorRequest& req,
                    double duty_cap, uint64_t now_us, bool ok) noexcept {
    if (index >= slots_.size()) return;
    if (!ok) {
      slots_[index].valid = false;
      return;
    }
    slots_[index] = Slot{
        .valid = true,
        .is_neutral = false,
        .req = req,
        .duty_cap = duty_cap,
        .sent_us = now_us,
    };
  }

 private:
  struct Slot {
    bool valid{false};
    bool is_neutral{false};
    hardware::MotorRequest req{};
    double duty_cap{0.0};
    uint64_t sent_us{0};
  };

  std::array<Slot, hardware::kMaxMotors> slots_{};
};

}  // namespace talos::systemcore::can_budget
