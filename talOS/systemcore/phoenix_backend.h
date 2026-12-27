#pragma once

// Phoenix 6 `talos::hardware::Backend` implementation for SystemCore
// (`--config=systemcore`). Mirrors the RoboRIO gateway's PhoenixBackend /
// PhoenixBackendIo / PhoenixBackendRecovery safety contracts using one-shot
// `UpdateFreqHz(0_Hz)` motor control frames so process freeze or termination
// trips TalonFX's hardware neutral timeout alongside MrcLib's OS enable latch.

#include <array>
#include <cstddef>
#include <cstdint>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/CANdle.hpp>
#include <ctre/phoenix6/CANrange.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

#include "talOS/hardware/config.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/fixed_containers.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/systemcore/can_budget.h"
#include "talOS/systemcore/can_bus_status.h"

namespace talos::systemcore {

class RealSystemCoreBackend final : public hardware::Backend {
 public:
  ~RealSystemCoreBackend() override;

  void SetCanS2FdEnabled(bool enabled) noexcept {
    can_s2_fd_enabled_ = enabled;
  }

  void ShutdownDevices();

  bool Configure(const hardware::Config& c) override;
  std::vector<uint16_t> UnavailableDevices() const override;
  std::optional<hardware::ConfigError> last_config_error() const override;
  bool Read(hardware::State& s) override;
  bool Apply(std::span<const hardware::MotorRequest> commands) override;
  std::span<const uint16_t> ApplyFailedDevices() const override;
  void Neutral() override;
  bool PollDeviceResets(std::vector<uint16_t>& reset_ids) override;
  void BeginRestoreAfterReset(std::span<const uint16_t> ids) override;
  RestoreStatus PollRestore() override;
  hardware::BackendHealth Health() const override;

 private:
  struct SensorDevice {
    std::unique_ptr<ctre::phoenix6::hardware::CANcoder> encoder;
    std::unique_ptr<ctre::phoenix6::hardware::Pigeon2> imu;
    std::unique_ptr<ctre::phoenix6::hardware::CANrange> range;

    ctre::phoenix6::hardware::ParentDevice* device() const noexcept {
      if (encoder) return encoder.get();
      if (imu) return imu.get();
      return range.get();
    }
  };

  struct RestoreOperation {
    uint16_t id{0};
    std::function<bool()> apply;
  };

  struct RefreshGroup {
    std::size_t begin{0};
    std::size_t count{0};
  };

  ctre::phoenix6::hardware::traits::CommonTalon* MotorTalon(
      std::size_t i) const noexcept;
  ctre::phoenix6::hardware::ParentDevice* MotorDevice(
      std::size_t i) const noexcept;
  bool IsMotorBlocked(uint16_t id) const noexcept;
  std::optional<bool> ReadProLicence(std::size_t index,
                                     ctre::phoenix::StatusCode& status);
  void RefuseProLicence(std::size_t index, bool record_error);
  bool RestoreProLicence(std::size_t index);
  void SyncUnlicensedAndPruneUnavailable();
  void GroupSignalsByNetwork(const hardware::Config& c);
  void SendNeutral(bool force);

  hardware::Config config_;
  std::mutex config_mutex_;
  ctre::phoenix6::controls::NeutralOut neutral_out_{
      ctre::phoenix6::controls::NeutralOut{}.WithUpdateFreqHz(
          wpi::units::hertz_t{0.0})};

  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFX>> motors_;
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFXS>> fxs_motors_;
  std::vector<SensorDevice> sensors_;
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::CANdle>> leds_;

  std::vector<ctre::phoenix6::BaseStatusSignal*> signals_;
  std::vector<uint16_t> signal_ids_;
  std::vector<ctre::phoenix6::BaseStatusSignal*> refresh_signals_;
  std::array<RefreshGroup, hardware::kMaxCanBuses> refresh_groups_{};
  std::size_t refresh_group_count_{0};

  std::vector<RestoreOperation> restore_operations_;
  hardware::FixedVector<uint16_t, hardware::kMaxMotors + hardware::kMaxSensors +
                                      hardware::kMaxLeds>
      unavailable_;
  hardware::FixedVector<uint16_t, hardware::kMaxMotors + hardware::kMaxSensors +
                                      hardware::kMaxLeds>
      restoring_ids_;
  hardware::FixedVector<uint16_t, hardware::kMaxMotors> foc_unlicensed_;
  std::array<bool, hardware::kMaxMotors> licence_refused_{};
  std::array<bool, hardware::kMaxMotors> licence_read_{};
  std::future<std::optional<std::vector<uint16_t>>> restore_;
  bool restore_launch_failed_{false};

  std::vector<uint16_t> apply_failed_;
  std::optional<hardware::ConfigError> last_error_;

  uint32_t invalid_battery_ticks_{0};
  double last_battery_v_{0.0};
  uint64_t neutral_send_failure_count_{0};
  uint32_t last_sensor_fault_mask_{0};
  bool last_diagnostic_zeroed_{false};
  bool can_s2_fd_enabled_{false};
  bool can_s2_fd_applied_{false};
  std::array<std::string, hardware::kMaxCanBuses> can_bus_names_{};
  std::size_t can_bus_count_{0};
  CanBusStatusTracker can_bus_tracker_;
  can_budget::MotorTxThrottle tx_throttle_;
};

}  // namespace talos::systemcore
