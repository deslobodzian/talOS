#include "PhoenixBackend.h"
#include "PhoenixBackendInternal.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;

namespace {

using talos::rio::phoenix_internal::FillMotionMagic;
using talos::rio::phoenix_internal::Retry;
using talos::rio::phoenix_internal::SetGains;

template <typename Slot>
void ReadSlot(const Slot& slot, hw::Gains& out) {
  out.p = slot.kP;
  out.i = slot.kI;
  out.d = slot.kD;
  out.s = slot.kS;
  out.v = slot.kV;
  out.a = slot.kA;
  out.g = slot.kG;
  out.gravity_type =
      slot.GravityType == ph::signals::GravityTypeValue::Arm_Cosine
          ? hw::GravityType::kArmCosine
          : hw::GravityType::kElevatorStatic;
}

template <typename SlotCfg, typename Configurator>
bool ApplyAndRefreshSlot(Configurator& cfg, const hw::MotorTuningRequest& r,
                         hw::MotorTuningAck& ack) {
  SlotCfg slot_cfg{};
  SetGains(slot_cfg, r.gains);
  if (!Retry([&] { return cfg.Apply(slot_cfg); }).IsOK()) return false;

  ph::configs::MotionMagicConfigs mm{};
  FillMotionMagic(mm, r.cruise_velocity_rps, r.acceleration_rps2, r.jerk_rps3,
                  r.motion_magic_expo_kv, r.motion_magic_expo_ka);
  if (!Retry([&] { return cfg.Apply(mm); }).IsOK()) return false;

  // Read back authoritative applied values from the controller so Studio shows
  // true hardware Actual vs Requested (REQ-SAFE-49).
  SlotCfg read_s{};
  if (!Retry([&] { return cfg.Refresh(read_s); }).IsOK()) return false;
  ReadSlot(read_s, ack.gains);

  ph::configs::MotionMagicConfigs read_mm{};
  if (!Retry([&] { return cfg.Refresh(read_mm); }).IsOK()) return false;
  ack.cruise_velocity_rps = read_mm.MotionMagicCruiseVelocity.value();
  ack.acceleration_rps2 = read_mm.MotionMagicAcceleration.value();
  ack.jerk_rps3 = read_mm.MotionMagicJerk.value();
  ack.motion_magic_expo_kv = read_mm.MotionMagicExpo_kV.value();
  ack.motion_magic_expo_ka = read_mm.MotionMagicExpo_kA.value();
  return true;
}

template <typename Configurator>
bool ApplyAndReadbackTuning(Configurator& cfg, const hw::MotorTuningRequest& r,
                            hw::MotorTuningAck& ack) {
  switch (r.slot) {
    case 0:
      return ApplyAndRefreshSlot<ph::configs::Slot0Configs>(cfg, r, ack);
    case 1:
      return ApplyAndRefreshSlot<ph::configs::Slot1Configs>(cfg, r, ack);
    case 2:
      return ApplyAndRefreshSlot<ph::configs::Slot2Configs>(cfg, r, ack);
    default:
      return false;
  }
}

}  // namespace

bool PhoenixBackend::ApplyMotorTuning(const hw::MotorTuningRequest& request,
                                      hw::MotorTuningAck& out_ack) {
  if (IsUnavailable(request.motor_id)) return false;
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    if (m.id != request.motor_id) continue;
    if (!hw::ValidateMotorTuning(m, request)) return false;
    if (m.controller == hw::ControllerKind::kTalonFXS) {
      if (i >= fxs_motors_.size() || !fxs_motors_[i]) return false;
      return ApplyAndReadbackTuning(fxs_motors_[i]->GetConfigurator(), request,
                                    out_ack);
    }
    if (i >= motors_.size() || !motors_[i]) return false;
    return ApplyAndReadbackTuning(motors_[i]->GetConfigurator(), request,
                                  out_ack);
  }
  return false;
}
