#include "tuning.h"

#include <bit>
#include <cmath>
#include <limits>

#include "../driver_station/little_endian.h"
#include "../protocol/frame.h"
#include "gateway.h"

namespace talos::hardware {
namespace {

constexpr uint8_t kMaxTuningSlot = 2;

bool GainsFinite(const Gains& g) noexcept {
  return std::isfinite(g.p) && std::isfinite(g.i) && std::isfinite(g.d) &&
         std::isfinite(g.s) && std::isfinite(g.v) && std::isfinite(g.a) &&
         std::isfinite(g.g) &&
         (g.gravity_type == GravityType::kElevatorStatic ||
          g.gravity_type == GravityType::kArmCosine);
}

bool MotionMagicFinite(double cruise_rps, double accel_rps2, double jerk_rps3,
                       double expo_kv, double expo_ka) noexcept {
  return std::isfinite(cruise_rps) && std::isfinite(accel_rps2) &&
         std::isfinite(jerk_rps3) && std::isfinite(expo_kv) &&
         std::isfinite(expo_ka);
}

struct TuningWriter : driver_station::LittleEndianWriter {
  void Real(double x) noexcept { Int(std::bit_cast<uint64_t>(x), 8); }
};

struct TuningReader : driver_station::LittleEndianReader {
  double Real() noexcept {
    const double x = std::bit_cast<double>(Int(8));
    ok &= std::isfinite(x);
    return x;
  }
};

}  // namespace

bool ValidateMotorTuning(const MotorConfig& motor,
                         const MotorTuningRequest& req) noexcept {
  if (motor.master_id != 0) return false;
  if (req.slot > kMaxTuningSlot) return false;
  if (!GainsFinite(req.gains)) return false;
  if (!MotionMagicFinite(req.cruise_velocity_rps, req.acceleration_rps2,
                         req.jerk_rps3, req.motion_magic_expo_kv,
                         req.motion_magic_expo_ka)) {
    return false;
  }
  if (req.gains.p < 0.0 || req.gains.i < 0.0 || req.gains.d < 0.0 ||
      req.gains.s < 0.0 || req.gains.v < 0.0 || req.gains.a < 0.0) {
    return false;
  }
  if (req.cruise_velocity_rps < 0.0 || req.acceleration_rps2 < 0.0 ||
      req.jerk_rps3 < 0.0 || req.motion_magic_expo_kv < 0.0 ||
      req.motion_magic_expo_ka < 0.0) {
    return false;
  }
  if (req.cruise_velocity_rps > motor.max_velocity_rps) return false;
  return true;
}

bool ApplyTuningToConfig(Config& config, const MotorTuningRequest& req,
                         MotorTuningAck& out_ack) noexcept {
  for (auto& motor : config.motors) {
    if (motor.id != req.motor_id) continue;
    if (!ValidateMotorTuning(motor, req)) return false;
    motor.slots[req.slot] = req.gains;
    motor.cruise_velocity_rps = req.cruise_velocity_rps;
    motor.acceleration_rps2 = req.acceleration_rps2;
    motor.jerk_rps3 = req.jerk_rps3;
    motor.motion_magic_expo_kv = req.motion_magic_expo_kv;
    motor.motion_magic_expo_ka = req.motion_magic_expo_ka;
    out_ack.config_id = req.config_id;
    out_ack.boot_id = req.boot_id;
    out_ack.sequence = req.sequence;
    out_ack.motor_id = req.motor_id;
    out_ack.slot = req.slot;
    out_ack.status = TuningAckStatus::kOk;
    out_ack.gains = motor.slots[req.slot];
    out_ack.cruise_velocity_rps = motor.cruise_velocity_rps;
    out_ack.acceleration_rps2 = motor.acceleration_rps2;
    out_ack.jerk_rps3 = motor.jerk_rps3;
    out_ack.motion_magic_expo_kv = motor.motion_magic_expo_kv;
    out_ack.motion_magic_expo_ka = motor.motion_magic_expo_ka;
    return true;
  }
  return false;
}

std::size_t Encode(const MotorTuningRequest& req, std::span<uint8_t> data) {
  if (data.size() < kMotorTuningRequestSize || req.slot > kMaxTuningSlot ||
      !GainsFinite(req.gains) ||
      !MotionMagicFinite(req.cruise_velocity_rps, req.acceleration_rps2,
                         req.jerk_rps3, req.motion_magic_expo_kv,
                         req.motion_magic_expo_ka)) {
    return 0;
  }
  TuningWriter w{{data}};
  w.Int(req.config_id, 8);
  w.Int(req.boot_id, 8);
  w.Int(req.sequence, 4);
  w.Int(req.motor_id, 2);
  w.Int(req.slot, 1);
  w.Int(static_cast<uint8_t>(req.gains.gravity_type), 1);
  w.Real(req.gains.p);
  w.Real(req.gains.i);
  w.Real(req.gains.d);
  w.Real(req.gains.s);
  w.Real(req.gains.v);
  w.Real(req.gains.a);
  w.Real(req.gains.g);
  w.Real(req.cruise_velocity_rps);
  w.Real(req.acceleration_rps2);
  w.Real(req.jerk_rps3);
  w.Real(req.motion_magic_expo_kv);
  w.Real(req.motion_magic_expo_ka);
  return w.ok ? w.pos : 0;
}

bool Decode(std::span<const uint8_t> data, MotorTuningRequest& out) {
  if (data.size() != kMotorTuningRequestSize) return false;
  MotorTuningRequest req{};
  TuningReader r{{data}};
  req.config_id = r.Int(8);
  req.boot_id = r.Int(8);
  req.sequence = static_cast<uint32_t>(r.Int(4));
  req.motor_id = static_cast<uint16_t>(r.Int(2));
  req.slot = static_cast<uint8_t>(r.Int(1));
  const auto grav = static_cast<uint8_t>(r.Int(1));
  if (req.slot > kMaxTuningSlot ||
      grav > static_cast<uint8_t>(GravityType::kArmCosine)) {
    return false;
  }
  req.gains.gravity_type = static_cast<GravityType>(grav);
  req.gains.p = r.Real();
  req.gains.i = r.Real();
  req.gains.d = r.Real();
  req.gains.s = r.Real();
  req.gains.v = r.Real();
  req.gains.a = r.Real();
  req.gains.g = r.Real();
  req.cruise_velocity_rps = r.Real();
  req.acceleration_rps2 = r.Real();
  req.jerk_rps3 = r.Real();
  req.motion_magic_expo_kv = r.Real();
  req.motion_magic_expo_ka = r.Real();
  if (!r.Done()) return false;
  out = req;
  return true;
}

std::size_t Encode(const MotorTuningAck& ack, std::span<uint8_t> data) {
  if (data.size() < kMotorTuningAckSize || ack.slot > kMaxTuningSlot ||
      ack.status > kLastTuningAckStatus || !GainsFinite(ack.gains) ||
      !MotionMagicFinite(ack.cruise_velocity_rps, ack.acceleration_rps2,
                         ack.jerk_rps3, ack.motion_magic_expo_kv,
                         ack.motion_magic_expo_ka)) {
    return 0;
  }
  TuningWriter w{{data}};
  w.Int(ack.config_id, 8);
  w.Int(ack.boot_id, 8);
  w.Int(ack.sequence, 4);
  w.Int(ack.motor_id, 2);
  w.Int(ack.slot, 1);
  w.Int(static_cast<uint8_t>(ack.status), 1);
  w.Int(static_cast<uint8_t>(ack.gains.gravity_type), 1);
  w.Real(ack.gains.p);
  w.Real(ack.gains.i);
  w.Real(ack.gains.d);
  w.Real(ack.gains.s);
  w.Real(ack.gains.v);
  w.Real(ack.gains.a);
  w.Real(ack.gains.g);
  w.Real(ack.cruise_velocity_rps);
  w.Real(ack.acceleration_rps2);
  w.Real(ack.jerk_rps3);
  w.Real(ack.motion_magic_expo_kv);
  w.Real(ack.motion_magic_expo_ka);
  return w.ok ? w.pos : 0;
}

bool Decode(std::span<const uint8_t> data, MotorTuningAck& out) {
  if (data.size() != kMotorTuningAckSize) return false;
  MotorTuningAck ack{};
  TuningReader r{{data}};
  ack.config_id = r.Int(8);
  ack.boot_id = r.Int(8);
  ack.sequence = static_cast<uint32_t>(r.Int(4));
  ack.motor_id = static_cast<uint16_t>(r.Int(2));
  ack.slot = static_cast<uint8_t>(r.Int(1));
  const auto status = static_cast<uint8_t>(r.Int(1));
  const auto grav = static_cast<uint8_t>(r.Int(1));
  if (ack.slot > kMaxTuningSlot ||
      status > static_cast<uint8_t>(kLastTuningAckStatus) ||
      grav > static_cast<uint8_t>(GravityType::kArmCosine)) {
    return false;
  }
  ack.status = static_cast<TuningAckStatus>(status);
  ack.gains.gravity_type = static_cast<GravityType>(grav);
  ack.gains.p = r.Real();
  ack.gains.i = r.Real();
  ack.gains.d = r.Real();
  ack.gains.s = r.Real();
  ack.gains.v = r.Real();
  ack.gains.a = r.Real();
  ack.gains.g = r.Real();
  ack.cruise_velocity_rps = r.Real();
  ack.acceleration_rps2 = r.Real();
  ack.jerk_rps3 = r.Real();
  ack.motion_magic_expo_kv = r.Real();
  ack.motion_magic_expo_ka = r.Real();
  if (!r.Done()) return false;
  out = ack;
  return true;
}

static_assert(kMotorTuningRequestSize <= protocol::kMaxPayloadSize);
static_assert(kMotorTuningAckSize <= protocol::kMaxPayloadSize);

MotorTuningAck Gateway::ApplyTuning(const MotorTuningRequest& req) {
  MotorTuningAck ack{};
  ack.config_id = state_.config_id;
  ack.boot_id = state_.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  if (configuring_ || restoring_) {
    ack.status = TuningAckStatus::kBusyConfiguring;
    return ack;
  }
  if (!configured_ || req.config_id != state_.config_id ||
      req.boot_id != state_.boot_id) {
    ack.status = TuningAckStatus::kRefusedIdentity;
    return ack;
  }
  if (enabled_) {
    ack.status = TuningAckStatus::kRefusedEnabled;
    return ack;
  }
  const MotorConfig* found = nullptr;
  for (const auto& motor : config_.motors) {
    if (motor.id == req.motor_id) {
      found = &motor;
      break;
    }
  }
  if (found == nullptr) {
    ack.status = TuningAckStatus::kUnknownMotor;
    return ack;
  }
  if (!ValidateMotorTuning(*found, req)) {
    ack.status = TuningAckStatus::kInvalidValue;
    return ack;
  }
  if (!backend_.ApplyMotorTuning(req, ack)) {
    ack.config_id = state_.config_id;
    ack.boot_id = state_.boot_id;
    ack.sequence = req.sequence;
    ack.motor_id = req.motor_id;
    ack.slot = req.slot;
    ack.status = TuningAckStatus::kBackendFailed;
    return ack;
  }
  ack.config_id = state_.config_id;
  ack.boot_id = state_.boot_id;
  ack.sequence = req.sequence;
  ack.motor_id = req.motor_id;
  ack.slot = req.slot;
  ack.status = TuningAckStatus::kOk;
  return ack;
}

}  // namespace talos::hardware
