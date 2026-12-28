#pragma once

// Retry and diagnostic policy for switching SystemCore `can_s2` into CTRE CAN
// FD mode (`CANBus::SetSystemcoreCANSpeed(CAN_S2, CANFD_CTRE)`). Kept free of
// SystemCore SDK headers so host unit tests exercise every failure mode
// hermetically with injectable callbacks.

#include <cstdint>
#include <string>
#include <string_view>

namespace talos::systemcore {

// MrcLib / SystemCore bus index for `can_s2` (buses 0..4 map to can_s0..s4).
inline constexpr uint8_t kSystemCoreCanS2Index = 2;

// CTRE Phoenix 6 StatusCode numeric values for SystemCore CAN FD setup.
inline constexpr int kStatusCodeFailedEnablingFd = -10044;
inline constexpr int kStatusCodeFailedSettingBusSpeed = -10045;

// Cold-boot MrcLib NT4 / limelight_canbusconfig connection typically completes
// in ~1-3 s, whereas Phoenix's internal MRC_CanBus_SetOwner timeout is 500 ms.
// Up to 8 attempts with 250 ms backoff (~5.75 s worst case) absorbs cold-boot
// startup without masking persistent misconfiguration.
inline constexpr int kCanFdSetupMaxAttempts = 8;
inline constexpr int kCanFdSetupRetryDelayMs = 250;

// After SetSystemcoreCANSpeed switches can_s2 to CTRE CAN FD on a cold boot,
// the kernel/daemon CAN FD interface can take ~0.5-3 s before accepting TX
// frames without TxFailed (-1001). Poll CANBus::GetStatus() until OK.
inline constexpr int kCanFdBusReadyMaxAttempts = 30;
inline constexpr int kCanFdBusReadyDelayMs = 100;

inline constexpr std::string_view kCtreCanBusOwner = "CTRE";

struct CanFdAttemptResult {
  bool ok{false};
  int vendor_status{0};
  std::string status_name;
};

struct CanBusOwnershipProbe {
  // True when MrcLib has received a /canbus/s2/* state from canbusconfig;
  // false when MRC_CanBus_GetState returned MRC_STATUS_NO_VALUE.
  bool service_published{false};
  // Current bus owner reported by MrcLib, empty when unowned or unavailable.
  std::string owner;
};

struct CanFdSetupOutcome {
  bool ok{false};
  int attempts{0};
  int vendor_status{0};
  std::string status_name;
  std::string diagnostic;
};

inline bool HasForeignOwner(const CanBusOwnershipProbe& probe) noexcept {
  return !probe.owner.empty() && probe.owner != kCtreCanBusOwner;
}

inline std::string DescribeCanFdFailure(int vendor_status,
                                        std::string_view status_name,
                                        const CanBusOwnershipProbe& probe) {
  std::string msg(status_name);
  if (vendor_status == kStatusCodeFailedEnablingFd) {
    msg += " — ensure ctre-canfd IPK is installed";
    return msg;
  }
  if (vendor_status == kStatusCodeFailedSettingBusSpeed) {
    if (HasForeignOwner(probe)) {
      msg += " — can_s2 is owned by '";
      msg += probe.owner;
      msg += "'";
    } else if (!probe.service_published) {
      msg +=
          " — canbusconfig has not published can_s2 "
          "(restart limelight_canbusconfig.service)";
    } else {
      msg += " — MrcLib canbusconfig ownership request timed out or refused";
    }
    return msg;
  }
  return msg;
}

template <typename SetSpeedFn, typename ProbeBusFn, typename SleepMsFn>
inline CanFdSetupOutcome RunCanS2FdSetup(
    SetSpeedFn&& set_speed, ProbeBusFn&& probe_bus, SleepMsFn&& sleep_ms,
    int max_attempts = kCanFdSetupMaxAttempts,
    int retry_delay_ms = kCanFdSetupRetryDelayMs) {
  const int bounded_attempts = max_attempts > 0 ? max_attempts : 1;
  CanFdSetupOutcome out;
  CanBusOwnershipProbe probe;

  for (int attempt = 1; attempt <= bounded_attempts; ++attempt) {
    out.attempts = attempt;
    const CanFdAttemptResult res = set_speed();
    out.vendor_status = res.vendor_status;
    out.status_name = res.status_name;
    if (res.ok) {
      out.ok = true;
      return out;
    }

    probe = probe_bus();
    const bool retryable =
        res.vendor_status == kStatusCodeFailedSettingBusSpeed &&
        !HasForeignOwner(probe);
    if (!retryable || attempt >= bounded_attempts) {
      break;
    }
    sleep_ms(retry_delay_ms);
  }

  out.diagnostic =
      DescribeCanFdFailure(out.vendor_status, out.status_name, probe);
  return out;
}

template <typename IsBusReadyFn, typename SleepMsFn>
inline int WaitForCanS2BusReady(
    IsBusReadyFn&& is_ready, SleepMsFn&& sleep_ms,
    int max_attempts = kCanFdBusReadyMaxAttempts,
    int delay_ms = kCanFdBusReadyDelayMs) {
  const int bounded = max_attempts > 0 ? max_attempts : 1;
  for (int attempt = 1; attempt <= bounded; ++attempt) {
    if (is_ready()) {
      return attempt;
    }
    if (attempt < bounded) {
      sleep_ms(delay_ms);
    }
  }
  return 0;
}

}  // namespace talos::systemcore
