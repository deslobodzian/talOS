#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "config.h"

namespace talos::hardware {

// Wire status codes for FrameType::kHardwareTuningAck; append-only.
enum class TuningAckStatus : uint8_t {
  kOk = 0,
  kRefusedEnabled = 1,
  kRefusedIdentity = 2,
  kUnknownMotor = 3,
  kInvalidValue = 4,
  kBackendFailed = 5,
  kBusyConfiguring = 6,
};
inline constexpr TuningAckStatus kLastTuningAckStatus =
    TuningAckStatus::kBusyConfiguring;

// Ephemeral disabled-only motor PID/FF/MotionMagic gain update over UDP
// (FrameType::kHardwareTuning). Does not change config_id or overwrite
// persisted RoboRIO config on flash (REQ-SAFE-21, REQ-SAFE-49).
struct MotorTuningRequest {
  uint64_t config_id{};
  uint64_t boot_id{};
  uint32_t sequence{};
  uint16_t motor_id{};
  uint8_t slot{};
  Gains gains{};
  double cruise_velocity_rps{};
  double acceleration_rps2{};
  double jerk_rps3{};
  double motion_magic_expo_kv{kDefaultMotionMagicExpoKv};
  double motion_magic_expo_ka{kDefaultMotionMagicExpoKa};
  bool operator==(const MotorTuningRequest&) const = default;
};

// Authoritative hardware readback for one MotorTuningRequest
// (FrameType::kHardwareTuningAck).
struct MotorTuningAck {
  uint64_t config_id{};
  uint64_t boot_id{};
  uint32_t sequence{};
  uint16_t motor_id{};
  uint8_t slot{};
  TuningAckStatus status{TuningAckStatus::kBackendFailed};
  Gains gains{};
  double cruise_velocity_rps{};
  double acceleration_rps2{};
  double jerk_rps3{};
  double motion_magic_expo_kv{kDefaultMotionMagicExpoKv};
  double motion_magic_expo_ka{kDefaultMotionMagicExpoKa};
  bool operator==(const MotorTuningAck&) const = default;
};

// Canonical little-endian wire sizes:
// Request: config_id(8) + boot_id(8) + sequence(4) + motor_id(2) + slot(1) +
//          gravity_type(1) + 7*gains(56) + 5*motion_magic(40) = 120 bytes.
// Ack:     same + status(1) = 121 bytes.
inline constexpr std::size_t kMotorTuningRequestSize =
    8 + 8 + 4 + 2 + 1 + 1 + 7 * 8 + 5 * 8;
inline constexpr std::size_t kMotorTuningAckSize = kMotorTuningRequestSize + 1;
static_assert(kMotorTuningRequestSize == 120);
static_assert(kMotorTuningAckSize == 121);

// Validates a tuning request against a configured motor's bounds and role
// (non-follower, slot 0..2, finite non-negative gains/MotionMagic, cruise
// within max_velocity_rps).
bool ValidateMotorTuning(const MotorConfig& motor,
                         const MotorTuningRequest& req) noexcept;

// Applies a validated tuning request to an in-memory Config (used by sim
// backends) and populates out_ack with the applied readback. Returns false if
// motor_id is not found or fails validation.
bool ApplyTuningToConfig(Config& config, const MotorTuningRequest& req,
                         MotorTuningAck& out_ack) noexcept;

// Explicit little-endian codecs (returns bytes written or 0 on error).
std::size_t Encode(const MotorTuningRequest& req, std::span<uint8_t> data);
bool Decode(std::span<const uint8_t> data, MotorTuningRequest& out);
std::size_t Encode(const MotorTuningAck& ack, std::span<uint8_t> data);
bool Decode(std::span<const uint8_t> data, MotorTuningAck& out);

}  // namespace talos::hardware
