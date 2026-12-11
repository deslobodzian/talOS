#include <algorithm>

#include "PhoenixBackend.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;

namespace {

constexpr int kTuningRetryAttempts = 5;

template <typename Call>
ctre::phoenix::StatusCode RetryTuning(Call call) {
  ctre::phoenix::StatusCode status = call();
  for (int attempt = 1; attempt < kTuningRetryAttempts && !status.IsOK();
       ++attempt) {
    status = call();
  }
  return status;
}

template <typename Slot>
void FillSlot(Slot& slot, const hw::Gains& gains) {
  slot.kP = gains.p;
  slot.kI = gains.i;
  slot.kD = gains.d;
  slot.kS = gains.s;
  slot.kV = gains.v;
  slot.kA = gains.a;
  slot.kG = gains.g;
  slot.GravityType = gains.gravity_type == hw::GravityType::kArmCosine
                         ? ph::signals::GravityTypeValue::Arm_Cosine
                         : ph::signals::GravityTypeValue::Elevator_Static;
}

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

template <typename Configurator>
bool ApplyAndReadbackTuning(Configurator& cfg, const hw::MotorTuningRequest& r,
                            hw::MotorTuningAck& ack) {
  ctre::phoenix::StatusCode slot_status = ctre::phoenix::StatusCode::OK;
  if (r.slot == 0) {
    ph::configs::Slot0Configs s{};
    FillSlot(s, r.gains);
    slot_status = RetryTuning([&] { return cfg.Apply(s); });
  } else if (r.slot == 1) {
    ph::configs::Slot1Configs s{};
    FillSlot(s, r.gains);
    slot_status = RetryTuning([&] { return cfg.Apply(s); });
  } else if (r.slot == 2) {
    ph::configs::Slot2Configs s{};
    FillSlot(s, r.gains);
    slot_status = RetryTuning([&] { return cfg.Apply(s); });
  } else {
    return false;
  }
  if (!slot_status.IsOK()) return false;

  ph::configs::MotionMagicConfigs mm{};
  mm.MotionMagicCruiseVelocity =
      units::turns_per_second_t{r.cruise_velocity_rps};
  mm.MotionMagicAcceleration =
      units::turns_per_second_squared_t{r.acceleration_rps2};
  mm.MotionMagicJerk = decltype(mm.MotionMagicJerk){r.jerk_rps3};
  mm.MotionMagicExpo_kV =
      decltype(mm.MotionMagicExpo_kV){r.motion_magic_expo_kv};
  mm.MotionMagicExpo_kA =
      decltype(mm.MotionMagicExpo_kA){r.motion_magic_expo_ka};
  const auto mm_status = RetryTuning([&] { return cfg.Apply(mm); });
  if (!mm_status.IsOK()) return false;

  // Read back authoritative applied values from the controller so Studio shows
  // true hardware Actual vs Requested (REQ-SAFE-49).
  if (r.slot == 0) {
    ph::configs::Slot0Configs read_s{};
    if (!RetryTuning([&] { return cfg.Refresh(read_s); }).IsOK()) return false;
    ReadSlot(read_s, ack.gains);
  } else if (r.slot == 1) {
    ph::configs::Slot1Configs read_s{};
    if (!RetryTuning([&] { return cfg.Refresh(read_s); }).IsOK()) return false;
    ReadSlot(read_s, ack.gains);
  } else {
    ph::configs::Slot2Configs read_s{};
    if (!RetryTuning([&] { return cfg.Refresh(read_s); }).IsOK()) return false;
    ReadSlot(read_s, ack.gains);
  }
  ph::configs::MotionMagicConfigs read_mm{};
  if (!RetryTuning([&] { return cfg.Refresh(read_mm); }).IsOK()) return false;
  ack.cruise_velocity_rps = read_mm.MotionMagicCruiseVelocity.value();
  ack.acceleration_rps2 = read_mm.MotionMagicAcceleration.value();
  ack.jerk_rps3 = read_mm.MotionMagicJerk.value();
  ack.motion_magic_expo_kv = read_mm.MotionMagicExpo_kV.value();
  ack.motion_magic_expo_ka = read_mm.MotionMagicExpo_kA.value();
  return true;
}

}  // namespace

bool PhoenixBackend::ApplyMotorTuning(const hw::MotorTuningRequest& request,
                                      hw::MotorTuningAck& out_ack) {
  if (std::find(unavailable_.begin(), unavailable_.end(), request.motor_id) !=
      unavailable_.end()) {
    return false;
  }
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const auto& m = config_.motors[i];
    if (m.id != request.motor_id) continue;
    if (!hw::ValidateMotorTuning(m, request)) return false;
    if (m.controller == hw::ControllerKind::kTalonFXS) {
      if (i >= fxs_motors_.size() || !fxs_motors_[i]) return false;
      auto& cfg = fxs_motors_[i]->GetConfigurator();
      return ApplyAndReadbackTuning(cfg, request, out_ack);
    }
    if (i >= motors_.size() || !motors_[i]) return false;
    auto& cfg = motors_[i]->GetConfigurator();
    return ApplyAndReadbackTuning(cfg, request, out_ack);
  }
  return false;
}
