#pragma once

#include <memory>
#include <string>

#include "talOS/hardware/gateway.h"
#include "talOS/systemcore/ds_adapter.h"

namespace talos::systemcore {

// Platform WPILib HAL + Phoenix 6 interface for native SystemCore execution.
//
// Owns the WPILib 2027 HAL / MrcLib Driver Station connection and exposes a
// `talos::hardware::Backend` driven by `talos::hardware::Gateway` inside
// `SystemCoreNode`. All actuation safety checks (commissioning, DS enable,
// timeouts, demand clamping, fault isolation, reset restoration) are enforced
// by `Gateway` and defense-in-depth checks in `Backend`.
class SystemCoreHal {
 public:
  virtual ~SystemCoreHal() = default;

  // Configures whether SystemCore's native `can_s2` port should be switched to
  // CTRE CAN FD (`CANBus::SetSystemcoreCANSpeed`) before any Phoenix 6 devices
  // are constructed.
  virtual void SetCanS2FdEnabled(bool /*enabled*/) noexcept {}

  // Initializes WPILib HAL, disables Phoenix auto-logging, registers
  // selectable OpMode options, and signals user program starting so the Driver
  // Station displays "Robot Code" ready.
  virtual bool Init(std::string* error_out) = 0;

  // Refreshes Driver Station data, echoes the control word via
  // HAL_ObserveUserProgram (keeping the ~50 ms DS heartbeat alive), verifies
  // OS output enable (/dev/mrccan/enabledro), and reads joysticks, match info,
  // and SystemCore power telemetry.
  virtual bool PollDriverStation(RawDsSnapshot& out) = 0;

  // Returns the hardware backend driven by `talos::hardware::Gateway`.
  virtual hardware::Backend& backend() = 0;

  // Neutralizes outputs, tears down device handles, and shuts down HAL.
  virtual void Shutdown() = 0;
};

// Returns the real WPILib HAL + Phoenix 6 backend when built with
// `--config=systemcore`, or a fail-closed host stub on non-SystemCore hosts.
std::unique_ptr<SystemCoreHal> CreatePlatformSystemCoreHal();

}  // namespace talos::systemcore
