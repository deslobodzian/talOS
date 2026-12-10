#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <string>
#include <utility>
#include <vector>

#include "PhoenixBackend.h"
#include "PhoenixBackendInternal.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr units::millisecond_t kProLicenceWaitTimeout = 500_ms;

// RioLog kMessage indices (rate-limit keys) of this file's lines: RioMessage
// (RioLog.h). A licence refusal's line is keyed by its motor, so the logger
// coalesces no motor's line into another's.
using talos::rio::kProLicenceRefusedMessage;
using talos::rio::kRestoreFailedMessage;
using talos::rio::phoenix_internal::PhaseTimer;

static_assert(kProLicenceRefusedMessage + hw::kMaxMotors <=
              talos::rio::kRioMessageEnd);
static_assert(hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds <=
              talos::rio::RioLog::kKeysPerKind);

// Logs an exception from BeginRestoreAfterReset() or PollRestore() without
// heap allocation on the SCHED_FIFO loop thread or letting any exception
// escape.
void LogRestoreException(talos::rio::RioLog& log, const char* detail) noexcept {
  talos::rio::LogEvent event;
  event.index = kRestoreFailedMessage;
  const char* message = (detail != nullptr && detail[0] != '\0')
                            ? detail
                            : "unexpected exception";
  std::snprintf(event.text, sizeof event.text, "[phoenix] restore failed: %s",
                message);
  log.Post(event);
}

}  // namespace

std::optional<bool> PhoenixBackend::ReadProLicence(
    std::size_t index, ctre::phoenix::StatusCode& status) {
  status = ctre::phoenix::StatusCode::OK;
  std::optional<bool> licensed;
  if (pro_licensed_) {
    licensed = pro_licensed_(index);
    if (!licensed) status = ctre::phoenix::StatusCode::RxTimeout;
  } else if (is_simulation_) {
    licensed = true;
  } else {
    auto& signal = MotorTalon(index)->GetIsProLicensed(false);
    status = signal.WaitForUpdate(kProLicenceWaitTimeout).GetStatus();
    if (status.IsOK()) licensed = signal.GetValue();
  }
  licence_read_[index] = licensed.has_value();
  return licensed;
}

void PhoenixBackend::RefuseProLicence(std::size_t index, bool record_error) {
  const auto& master = config_.motors[index];
  // On a worker thread: the line is formatted here and posted, never written.
  const auto refuse = [&](std::size_t i, std::string message) {
    licence_refused_[i] = true;
    const auto& m = config_.motors[i];
    hw::ConfigError err;
    err.device_name = m.name;
    err.bus = m.bus;
    err.can_id = m.can_id;
    err.operation = "check_pro_license";
    err.message = std::move(message);
    talos::rio::LogEvent event;
    event.index = static_cast<uint16_t>(kProLicenceRefusedMessage + i);
    event.SetText("[phoenix] " + hw::FormatConfigError(err));
    log_->Post(event);
    if (record_error && !last_error_) last_error_ = std::move(err);
  };
  // LogEvent::text keeps 159 bytes. With 15-byte motor names, a 16-byte bus
  // and a two-digit CAN id, the line up to the message takes 123 bytes
  // ("[phoenix] config failed for '<name>' on bus '<bus>' CAN <id> during
  // check_pro_license (vendor status 0): "), so each message stays within
  // 36: the follower's 33, the motor's own 31-32.
  const std::string reason =
      !master.foc && hw::FeedbackNeedsPro(master.feedback)
          ? (master.feedback == hw::Feedback::kFusedCANcoder
                 ? "fused CANcoder needs Pro licence"
                 : "sync CANcoder needs Pro licence")
          : "foc needs a Phoenix Pro licence";
  refuse(index, reason);
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (config_.motors[i].master_id == master.id && !licence_refused_[i])
      refuse(i, "master " + master.name + " unlicensed");
  }
}

bool PhoenixBackend::RestoreProLicence(std::size_t index) {
  // Refused: failed until the next Configure. Read licensed: a reset does
  // not take the licence, so the restore reads only an unanswered one.
  if (licence_refused_[index] || licence_read_[index]) return true;
  ctre::phoenix::StatusCode status;
  const auto licensed = ReadProLicence(index, status);
  if (!licensed) return false;  // Still unread: unavailable, retried.
  if (!*licensed) RefuseProLicence(index, false);
  return true;
}

void PhoenixBackend::SyncUnlicensedAndPruneUnavailable() {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    const uint16_t id = config_.motors[i].id;
    if (licence_refused_[i] &&
        std::find(foc_unlicensed_.begin(), foc_unlicensed_.end(), id) ==
            foc_unlicensed_.end()) {
      foc_unlicensed_.push_back(id);
    }
  }
  std::erase_if(unavailable_, [this](uint16_t id) {
    return std::find(foc_unlicensed_.begin(), foc_unlicensed_.end(), id) !=
           foc_unlicensed_.end();
  });
}

bool PhoenixBackend::PollDeviceResets(std::vector<uint16_t>& reset_ids) {
  const PhaseTimer timer{*log_, talos::rio::TickPhase::kDevices};
  // HasResetOccurred reports (and clears) one device's reset latch.
  const auto has_reset = [this](ph::hardware::ParentDevice& device) {
    return poll_device_reset_ ? poll_device_reset_(device)
                              : device.HasResetOccurred();
  };
  reset_ids.clear();
  for (std::size_t i = 0; i < motors_.size() && i < config_.motors.size();
       ++i) {
    if (has_reset(*MotorDevice(i))) {
      const auto& motor = config_.motors[i];
      reset_ids.push_back(motor.id);
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kDeviceReset;
      event.index = static_cast<uint16_t>(i);
      event.id = motor.id;
      event.can_id = motor.can_id;
      event.SetName(motor.name);
      event.SetBus(motor.bus);
      log_->Post(event);
    }
  }
  for (std::size_t i = 0; i < sensors_.size() && i < config_.sensors.size();
       ++i) {
    if (has_reset(*sensors_[i].device())) {
      const auto& sensor = config_.sensors[i];
      reset_ids.push_back(sensor.id);
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kDeviceReset;
      // Sensor slots follow the motor slots in the rate-limit key.
      event.index = static_cast<uint16_t>(hw::kMaxMotors + i);
      event.flag = true;
      event.id = sensor.id;
      event.can_id = sensor.can_id;
      event.SetName(sensor.name);
      event.SetBus(sensor.bus);
      log_->Post(event);
    }
  }
  for (std::size_t i = 0; i < leds_.size() && i < config_.leds.size(); ++i) {
    if (has_reset(*leds_[i])) {
      const auto& led = config_.leds[i];
      reset_ids.push_back(led.id);
      talos::rio::LogEvent event;
      event.kind = talos::rio::LogKind::kDeviceReset;
      event.index = static_cast<uint16_t>(hw::kMaxMotors + hw::kMaxSensors + i);
      event.value = 1;
      event.id = led.id;
      event.can_id = led.can_id;
      event.SetName(led.name);
      event.SetBus(led.bus);
      log_->Post(event);
    }
  }
  return !reset_ids.empty();
}

void PhoenixBackend::BeginRestoreAfterReset(std::span<const uint16_t> ids) {
  restore_launch_failed_ = false;
  restoring_ids_.clear();
  const auto restoring_contains = [&](uint16_t id) {
    return std::find(restoring_ids_.begin(), restoring_ids_.end(), id) !=
           restoring_ids_.end();
  };
  for (const uint16_t id : ids) {
    if (!restoring_contains(id) &&
        restoring_ids_.size() < restoring_ids_.capacity()) {
      restoring_ids_.push_back(id);
    }
  }
  // Re-apply the affected control chain, never unrelated device settings.
  for (std::size_t pass = 0; pass < config_.motors.size(); ++pass) {
    for (const auto& motor : config_.motors) {
      if (!restoring_contains(motor.id) &&
          ((motor.master_id != 0 && restoring_contains(motor.master_id)) ||
           (hw::UsesCANcoder(motor.feedback) &&
            restoring_contains(motor.feedback_sensor_id))) &&
          restoring_ids_.size() < restoring_ids_.capacity()) {
        restoring_ids_.push_back(motor.id);
      }
    }
  }
  for (std::size_t i = 0; i < config_.leds.size() && i < applied_leds_.size();
       ++i) {
    if (restoring_contains(config_.leds[i].id)) applied_leds_[i].reset();
  }
  for (const uint16_t id : restoring_ids_) {
    if (std::find(unavailable_.begin(), unavailable_.end(), id) ==
            unavailable_.end() &&
        unavailable_.size() < unavailable_.capacity()) {
      unavailable_.push_back(id);
    }
  }
  hw::FixedVector<uint16_t, hw::kMaxMotors + hw::kMaxSensors + hw::kMaxLeds>
      worker_ids;
  for (const uint16_t id : restoring_ids_) {
    if (worker_ids.size() < worker_ids.capacity()) worker_ids.push_back(id);
  }
  auto work = [this,
               ids = worker_ids]() -> std::optional<std::vector<uint16_t>> {
    try {
      std::vector<uint16_t> failures;
      for (const auto& operation : restore_operations_) {
        if (std::find(ids.begin(), ids.end(), operation.id) == ids.end())
          continue;
        if (!operation.apply() && std::find(failures.begin(), failures.end(),
                                            operation.id) == failures.end()) {
          failures.push_back(operation.id);
        }
      }
      return failures;
    } catch (const std::exception& e) {
      LogRestoreException(*log_, e.what());
      return std::nullopt;
    } catch (...) {
      LogRestoreException(*log_, "unknown exception");
      return std::nullopt;
    }
  };
  try {
    restore_ = launch_restore_
                   ? launch_restore_(std::move(work))
                   : std::async(std::launch::async, std::move(work));
  } catch (const std::exception& e) {
    restore_ = {};
    restore_launch_failed_ = true;
    LogRestoreException(*log_, e.what());
  } catch (...) {
    restore_ = {};
    restore_launch_failed_ = true;
    LogRestoreException(*log_, "unknown exception");
  }
}

PhoenixBackend::RestoreStatus PhoenixBackend::PollRestore() {
  if (restore_launch_failed_) {
    restore_launch_failed_ = false;
    return RestoreStatus::kFailed;
  }
  if (!restore_.valid()) return RestoreStatus::kDone;
  if (restore_.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
    return RestoreStatus::kPending;
  std::optional<std::vector<uint16_t>> failures;
  try {
    failures = restore_.get();
  } catch (const std::exception& e) {
    restore_ = {};
    LogRestoreException(*log_, e.what());
    SyncUnlicensedAndPruneUnavailable();
    return RestoreStatus::kFailed;
  } catch (...) {
    restore_ = {};
    LogRestoreException(*log_, "unknown exception");
    SyncUnlicensedAndPruneUnavailable();
    return RestoreStatus::kFailed;
  }
  // A licence the restore read unlicensed fails its motor before the motor
  // leaves unavailable_, so it is never reported valid in between. Reserved
  // at Configure: no allocation on the loop thread.
  SyncUnlicensedAndPruneUnavailable();
  if (!failures.has_value()) {
    return RestoreStatus::kFailed;
  }
  std::erase_if(unavailable_, [this, &failures](uint16_t id) {
    return std::find(restoring_ids_.begin(), restoring_ids_.end(), id) !=
               restoring_ids_.end() &&
           std::find(failures->begin(), failures->end(), id) == failures->end();
  });
  return RestoreStatus::kDone;
}
