#pragma once

// SystemCore SDK adapter that wires `CANBus::SetSystemcoreCANSpeed`,
// `MRC_CanBus_GetState`, and `MRC_CanBus_GetOwner` into `RunCanS2FdSetup`.

#include <mrclib/CanBus.h>

#include <chrono>
#include <cstdio>
#include <ctre/phoenix6/CANBus.hpp>
#include <string>
#include <thread>

#include "talOS/hardware/config_error.h"
#include "talOS/systemcore/can_fd_setup.h"

namespace talos::systemcore::phoenix_detail {

inline CanBusOwnershipProbe ProbeSystemCoreCanS2() {
  CanBusOwnershipProbe probe;
  MRC_CanBusState state{};
  probe.service_published =
      MRC_CanBus_GetState(kSystemCoreCanS2Index, &state) == MRC_STATUS_SUCCESS;

  MRC_String owner{};
  if (MRC_CanBus_GetOwner(kSystemCoreCanS2Index, &owner) ==
          MRC_STATUS_SUCCESS &&
      owner.str != nullptr && owner.len > 0) {
    probe.owner.assign(owner.str, owner.len);
  }
  MRC_FreeString(&owner);
  return probe;
}

inline bool EnableSystemCoreCanS2CtreFd(hardware::ConfigError* error_out) {
  namespace ph = ctre::phoenix6;
  const CanFdSetupOutcome outcome = RunCanS2FdSetup(
      []() -> CanFdAttemptResult {
        const auto status = ph::CANBus::SetSystemcoreCANSpeed(
            wpi::CANPort::CAN_S2, ph::CANSpeed::CANFD_CTRE);
        return {
            .ok = status.IsOK(),
            .vendor_status = static_cast<int>(status),
            .status_name = status.GetName(),
        };
      },
      []() { return ProbeSystemCoreCanS2(); },
      [](int delay_ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds{delay_ms});
      });

  if (!outcome.ok) {
    if (error_out != nullptr) {
      hardware::ConfigError err;
      err.device_name = "can_s2";
      err.bus = "can_s2";
      err.can_id = -1;
      err.operation = "set_systemcore_can_speed";
      err.vendor_status = outcome.vendor_status;
      err.message = outcome.diagnostic;
      *error_out = std::move(err);
    }
    std::fprintf(
        stderr,
        "systemcore_node: [phoenix] failed to enable CTRE CAN FD on can_s2 "
        "after %d attempt(s): %s\n",
        outcome.attempts, outcome.diagnostic.c_str());
    return false;
  }

  const ph::CANBus s2_bus{wpi::CANPort::CAN_S2};
  const int ready_attempts = WaitForCanS2BusReady(
      [&]() { return s2_bus.GetStatus().Status.IsOK(); },
      [](int delay_ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds{delay_ms});
      });
  const bool is_fd = s2_bus.IsNetworkFD();
  std::fprintf(stderr,
               "systemcore_node: [phoenix] enabled CTRE CAN FD on can_s2 "
               "(is_fd=%d, attempts=%d, bus_ready_attempts=%d)\n",
               is_fd ? 1 : 0, outcome.attempts, ready_attempts);
  return true;
}

}  // namespace talos::systemcore::phoenix_detail
