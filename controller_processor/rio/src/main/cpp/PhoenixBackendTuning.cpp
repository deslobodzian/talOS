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

bool PhoenixBackend::IsConfigureOrRestoreActive() const {
  if (configure_.valid() && configure_.wait_for(std::chrono::seconds{0}) !=
                                std::future_status::ready) {
    return true;
  }
  if (restore_.valid() &&
      restore_.wait_for(std::chrono::seconds{0}) != std::future_status::ready) {
    return true;
  }
  return false;
}

bool PhoenixBackend::BeginApplyMotorTuning(
    const hw::MotorTuningRequest& request, hw::MotorTuningAck& out_ack) {
  out_ack = {};
  out_ack.config_id = request.config_id;
  out_ack.boot_id = request.boot_id;
  out_ack.sequence = request.sequence;
  out_ack.motor_id = request.motor_id;
  out_ack.slot = request.slot;
  out_ack.status = hw::TuningAckStatus::kBackendFailed;

  if (IsConfigureOrRestoreActive()) {
    out_ack.status = hw::TuningAckStatus::kBusyConfiguring;
    return false;
  }

  const std::lock_guard lock{tuning_mutex_};
  if (tuning_state_ != TuningStatus::kIdle) {
    out_ack.status = hw::TuningAckStatus::kBusyConfiguring;
    return false;
  }

  PendingTuningJob job{};
  job.request = request;
  job.motor_blocked = IsMotorBlocked(request.motor_id);
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].id != request.motor_id) continue;
    job.motor_found = true;
    job.motor_index = i;
    job.motor = config_.motors[i];
    if (job.motor.controller == hw::ControllerKind::kTalonFXS) {
      if (i < fxs_motors_.size()) job.fxs = fxs_motors_[i].get();
    } else {
      if (i < motors_.size()) job.fx = motors_[i].get();
    }
    break;
  }

  pending_tuning_job_ = job;
  tuning_job_pending_ = true;
  tuning_state_ = TuningStatus::kPending;
  tuning_cv_.notify_one();
  return true;
}

PhoenixBackend::TuningStatus PhoenixBackend::PollApplyMotorTuning(
    hw::MotorTuningAck& out_ack) {
  const std::lock_guard lock{tuning_mutex_};
  if (tuning_state_ == TuningStatus::kIdle) return TuningStatus::kIdle;
  if (tuning_state_ == TuningStatus::kPending) return TuningStatus::kPending;
  const TuningStatus status = tuning_state_;
  if (status == TuningStatus::kDone &&
      tuning_result_index_ < config_.motors.size()) {
    auto& m = config_.motors[tuning_result_index_];
    m.slots[tuning_result_ack_.slot] = tuning_result_ack_.gains;
    m.cruise_velocity_rps = tuning_result_ack_.cruise_velocity_rps;
    m.acceleration_rps2 = tuning_result_ack_.acceleration_rps2;
    m.jerk_rps3 = tuning_result_ack_.jerk_rps3;
    m.motion_magic_expo_kv = tuning_result_ack_.motion_magic_expo_kv;
    m.motion_magic_expo_ka = tuning_result_ack_.motion_magic_expo_ka;
  }
  out_ack = tuning_result_ack_;
  tuning_state_ = TuningStatus::kIdle;
  return status;
}

void PhoenixBackend::TuningWorkerLoop() {
  for (;;) {
    PendingTuningJob job{};
    {
      std::unique_lock lock{tuning_mutex_};
      tuning_cv_.wait(lock,
                      [this] { return tuning_stop_ || tuning_job_pending_; });
      if (tuning_stop_ && !tuning_job_pending_) return;
      job = pending_tuning_job_;
      tuning_job_pending_ = false;
    }

    hw::MotorTuningAck ack{};
    ack.config_id = job.request.config_id;
    ack.boot_id = job.request.boot_id;
    ack.sequence = job.request.sequence;
    ack.motor_id = job.request.motor_id;
    ack.slot = job.request.slot;
    ack.status = hw::TuningAckStatus::kBackendFailed;

    bool ok = false;
    if (job.motor_found && !job.motor_blocked &&
        hw::ValidateMotorTuning(job.motor, job.request)) {
      const std::lock_guard config_lock{config_mutex_};
      if (job.motor.controller == hw::ControllerKind::kTalonFXS) {
        if (job.fxs != nullptr) {
          ok = ApplyAndReadbackTuning(job.fxs->GetConfigurator(), job.request,
                                      ack);
        }
      } else if (job.fx != nullptr) {
        ok =
            ApplyAndReadbackTuning(job.fx->GetConfigurator(), job.request, ack);
      }
    }
    ack.status =
        ok ? hw::TuningAckStatus::kOk : hw::TuningAckStatus::kBackendFailed;

    {
      const std::lock_guard lock{tuning_mutex_};
      if (ok && job.motor_index < restore_motors_.size()) {
        auto& rm = restore_motors_[job.motor_index];
        rm.slots[ack.slot] = ack.gains;
        rm.cruise_velocity_rps = ack.cruise_velocity_rps;
        rm.acceleration_rps2 = ack.acceleration_rps2;
        rm.jerk_rps3 = ack.jerk_rps3;
        rm.motion_magic_expo_kv = ack.motion_magic_expo_kv;
        rm.motion_magic_expo_ka = ack.motion_magic_expo_ka;
      }
      tuning_result_ack_ = ack;
      tuning_result_index_ = job.motor_index;
      tuning_state_ = ok ? TuningStatus::kDone : TuningStatus::kFailed;
    }
    tuning_cv_.notify_all();
  }
}

bool PhoenixBackend::ApplyMotorTuning(const hw::MotorTuningRequest& request,
                                      hw::MotorTuningAck& out_ack) {
  if (!BeginApplyMotorTuning(request, out_ack)) return false;
  {
    std::unique_lock lock{tuning_mutex_};
    tuning_cv_.wait(lock,
                    [this] { return tuning_state_ != TuningStatus::kPending; });
  }
  return PollApplyMotorTuning(out_ack) == TuningStatus::kDone;
}
