#pragma once

// Fail-closed duty-cycle ceiling helper shared between SystemCore's Phoenix 6
// backend (`phoenix_config.h` / `phoenix_backend.cc`) and the Lean 4
// differential conformance harness (`proofs/diff_check.py`, REQ-SAFE-07,
// REQ-SAFE-09, REQ-OPS-51). Kept WPILib/Phoenix-free so standalone C++20 tools
// compile it directly.

#include <algorithm>
#include <cmath>

namespace talos::systemcore {

// Minimum valid battery voltage (V) below which division is unsafe or ADC is
// invalid/disconnected, matching TalosProofs.VoltageSafety.kMinValidBatteryMv.
inline constexpr double kMinValidBatteryV = 1.0;

// Maximum absolute duty cycle corresponding to `max_voltage` at `battery_v`:
// applied to DutyCycleOut (which ignores PeakForwardVoltage/PeakReverseVoltage)
// and TorqueCurrentFOC's MaxAbsDutyCycle, so neither mode applies more than
// `max_voltage`. Returns 0.0 (no output) when either argument is non-finite or
// `battery_v <= kMinValidBatteryV`.
inline double VoltageDutyCap(double max_voltage, double battery_v) noexcept {
  if (!std::isfinite(max_voltage) || !std::isfinite(battery_v) ||
      battery_v <= kMinValidBatteryV) {
    return 0.0;
  }
  return std::clamp(max_voltage / battery_v, 0.0, 1.0);
}

}  // namespace talos::systemcore
