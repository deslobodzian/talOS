#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace talos::hardware {

// Low-rate emission cadence for FrameType::kGatewayHealth (10 Hz), decoupled
// from the 200 Hz State frame so State stays within the 1432 B UDP payload MTU.
inline constexpr uint64_t kGatewayHealthPeriodUs = 100'000;

// GatewayHealth::flags bits. Decode fails closed on any bit outside
// kGatewayHealthKnownFlags so wire changes require bumping kProtocolVersion.
inline constexpr uint32_t kGatewayHealthDiagnosticZeroed = uint32_t{1} << 0;
inline constexpr uint32_t kGatewayHealthKnownFlags =
    kGatewayHealthDiagnosticZeroed;

// Backend-reported health counters and device fault/license masks folded into
// GatewayHealth by Gateway::BuildGatewayHealth().
struct BackendHealth {
  uint32_t neutral_send_failure_count{0};
  uint32_t sensor_fault_mask{0};
  uint32_t encoder_fault_mask{0};
  uint32_t motor_unlicensed_mask{0};
  bool diagnostic_zeroed{false};
  bool operator==(const BackendHealth&) const = default;
};

// Outer loop-level stats (RoboRIO loop overruns, max tick work, watchdog
// stalls) folded into GatewayHealth by Gateway::BuildGatewayHealth().
struct GatewayLoopHealth {
  uint32_t loop_overrun_count{0};
  uint32_t max_tick_us{0};
  uint32_t watchdog_stall_count{0};
  bool operator==(const GatewayLoopHealth&) const = default;
};

// Low-rate (10 Hz) gateway and RoboRIO health telemetry carried in
// FrameType::kGatewayHealth.
struct GatewayHealth {
  uint64_t boot_id{0};
  uint64_t config_id{0};
  uint64_t sample_time_us{0};
  uint32_t loop_overrun_count{0};
  uint32_t max_tick_us{0};
  uint32_t watchdog_stall_count{0};
  uint32_t neutral_send_failure_count{0};
  uint32_t restore_attempt_count{0};
  uint32_t sensor_fault_mask{0};
  uint32_t encoder_fault_mask{0};
  uint32_t motor_unlicensed_mask{0};
  uint32_t flags{0};
  bool operator==(const GatewayHealth&) const = default;
};

// Canonical little-endian wire size: 3 x u64 (24 B) + 9 x u32 (36 B) = 60 B.
inline constexpr std::size_t kGatewayHealthSize =
    std::size_t{3} * 8 + std::size_t{9} * 4;
static_assert(kGatewayHealthSize == 60, "Update tools/data_flow_sizes_test.cc");

// Explicit little-endian codecs: returns bytes written (kGatewayHealthSize) or
// 0 on error (too-small buffer or unknown flag bits). Decode rejects truncated,
// oversized, or unknown-flag payloads without modifying `out`.
std::size_t Encode(const GatewayHealth& health, std::span<uint8_t> data);
bool Decode(std::span<const uint8_t> data, GatewayHealth& out);

}  // namespace talos::hardware
