#include "gateway_health.h"

#include <cstddef>
#include <cstdint>
#include <span>

#include "../driver_station/little_endian.h"
#include "../protocol/frame.h"
#include "gateway.h"

namespace talos::hardware {
namespace {

constexpr std::size_t kMaskBits = 32;

}  // namespace

std::size_t Encode(const GatewayHealth& health, std::span<uint8_t> data) {
  if (data.size() < kGatewayHealthSize ||
      (health.flags & ~kGatewayHealthKnownFlags) != 0) {
    return 0;
  }
  driver_station::LittleEndianWriter w{data};
  w.Int(health.boot_id, 8);
  w.Int(health.config_id, 8);
  w.Int(health.sample_time_us, 8);
  w.Int(health.loop_overrun_count, 4);
  w.Int(health.max_tick_us, 4);
  w.Int(health.watchdog_stall_count, 4);
  w.Int(health.neutral_send_failure_count, 4);
  w.Int(health.restore_attempt_count, 4);
  w.Int(health.sensor_fault_mask, 4);
  w.Int(health.encoder_fault_mask, 4);
  w.Int(health.motor_unlicensed_mask, 4);
  w.Int(health.flags, 4);
  return w.ok ? w.pos : 0;
}

bool Decode(std::span<const uint8_t> data, GatewayHealth& out) {
  if (data.size() != kGatewayHealthSize) return false;
  GatewayHealth decoded{};
  driver_station::LittleEndianReader r{data};
  decoded.boot_id = r.Int(8);
  decoded.config_id = r.Int(8);
  decoded.sample_time_us = r.Int(8);
  decoded.loop_overrun_count = static_cast<uint32_t>(r.Int(4));
  decoded.max_tick_us = static_cast<uint32_t>(r.Int(4));
  decoded.watchdog_stall_count = static_cast<uint32_t>(r.Int(4));
  decoded.neutral_send_failure_count = static_cast<uint32_t>(r.Int(4));
  decoded.restore_attempt_count = static_cast<uint32_t>(r.Int(4));
  decoded.sensor_fault_mask = static_cast<uint32_t>(r.Int(4));
  decoded.encoder_fault_mask = static_cast<uint32_t>(r.Int(4));
  decoded.motor_unlicensed_mask = static_cast<uint32_t>(r.Int(4));
  decoded.flags = static_cast<uint32_t>(r.Int(4));
  if (!r.Done() || (decoded.flags & ~kGatewayHealthKnownFlags) != 0) {
    return false;
  }
  out = decoded;
  return true;
}

static_assert(kGatewayHealthSize <= protocol::kMaxPayloadSize);

GatewayHealth Gateway::BuildGatewayHealth(uint64_t now_us,
                                          const GatewayLoopHealth& loop) const {
  const BackendHealth backend_health = backend_.Health();
  GatewayHealth health{};
  health.boot_id = state_.boot_id;
  health.config_id = configured_ ? state_.config_id : uint64_t{0};
  health.sample_time_us = now_us;
  health.loop_overrun_count = loop.loop_overrun_count;
  health.max_tick_us = loop.max_tick_us;
  health.watchdog_stall_count = loop.watchdog_stall_count;
  health.neutral_send_failure_count = backend_health.neutral_send_failure_count;
  health.restore_attempt_count = restore_attempt_count_;
  if (configured_) {
    uint32_t sensor_fault_mask = backend_health.sensor_fault_mask;
    for (std::size_t i = 0; i < state_.sensor_count && i < kMaskBits; ++i) {
      if (!state_.sensors[i].valid) sensor_fault_mask |= uint32_t{1} << i;
    }
    uint32_t encoder_fault_mask = backend_health.encoder_fault_mask;
    for (std::size_t i = 0; i < state_.encoder_count && i < kMaskBits; ++i) {
      if (!state_.encoders[i].valid) encoder_fault_mask |= uint32_t{1} << i;
    }
    health.sensor_fault_mask = sensor_fault_mask;
    health.encoder_fault_mask = encoder_fault_mask;
    health.motor_unlicensed_mask = backend_health.motor_unlicensed_mask;
    health.flags = backend_health.diagnostic_zeroed
                       ? kGatewayHealthDiagnosticZeroed
                       : uint32_t{0};
  }
  return health;
}

}  // namespace talos::hardware
