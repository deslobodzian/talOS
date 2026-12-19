#pragma once

#include <frc/AnalogInput.h>
#include <frc/DigitalInput.h>
#include <frc/DigitalOutput.h>
#include <frc/DutyCycleEncoder.h>
#include <frc/Encoder.h>
#include <frc/PWM.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/CANdle.hpp>
#include <ctre/phoenix6/CANrange.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <ctre/phoenix6/hardware/ParentDevice.hpp>
#include <ctre/phoenix6/hardware/traits/CommonTalon.hpp>
#include <ctre/phoenix6/sim/CANcoderSimState.hpp>
#include <ctre/phoenix6/sim/CANdleSimState.hpp>
#include <ctre/phoenix6/sim/CANrangeSimState.hpp>
#include <ctre/phoenix6/sim/Pigeon2SimState.hpp>
#include <ctre/phoenix6/sim/TalonFXSSimState.hpp>
#include <ctre/phoenix6/sim/TalonFXSimState.hpp>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "CanBusHealth.h"
#include "RioLog.h"
#include "hardware/gateway.h"

#ifndef __FRC_ROBORIO__
#include <frc/system/LinearSystem.h>
#include <frc/system/plant/DCMotor.h>
#include <frc/system/plant/LinearSystemId.h>
#endif

class PhoenixBackend final : public talos::hardware::Backend {
 public:
  // `log` must outlive the backend (starts its own if null). Loop-thread
  // methods (Read/Apply/Neutral/PollDeviceResets/ApplyOutputs) post only
  // fixed-size RioLog events and never block on I/O. Under desktop simulation,
  // sets WPILib's simulated battery to hardware::kSimRestingSupplyV.
  explicit PhoenixBackend(bool is_simulation = false,
                          talos::rio::RioLog* log = nullptr);
  ~PhoenixBackend() override;

  bool Configure(const talos::hardware::Config&) override;
  void BeginConfigure(const talos::hardware::Config&) override;
  ConfigureStatus PollConfigure() override;
  std::vector<uint16_t> UnavailableDevices() const override {
    return unavailable_;
  }
  bool Read(talos::hardware::State&) override;
  bool Apply(std::span<const talos::hardware::MotorRequest>) override;
  std::span<const uint16_t> ApplyFailedDevices() const override {
    return apply_failed_;
  }
  using talos::hardware::Backend::ApplyOutputs;
  bool ApplyOutputs(
      std::span<const talos::hardware::DigitalOutputRequest> digital_outputs,
      std::span<const talos::hardware::PwmRequest> pwm_outputs,
      std::span<const talos::hardware::LedRequest> leds) override;
  void Neutral() override;
  bool ApplyMotorTuning(const talos::hardware::MotorTuningRequest& request,
                        talos::hardware::MotorTuningAck& out_ack) override;
  bool BeginApplyMotorTuning(const talos::hardware::MotorTuningRequest& request,
                             talos::hardware::MotorTuningAck& out_ack) override;
  TuningStatus PollApplyMotorTuning(
      talos::hardware::MotorTuningAck& out_ack) override;
  // Called on the LoopWatchdog thread when the loop stalls: disables PWM,
  // clears DIO outputs, and sends NeutralOut to every motor without touching
  // loop bookkeeping or logging. Returns false if Configure holds
  // `devices_mutex_` or any NeutralOut failed. Note: Phoenix/HAL per-device
  // mutexes do not inherit priority, so a loop preempted inside a device call
  // can block that call until it resumes.
  bool WatchdogNeutral();
  // Cumulative non-OK NeutralOut sends (RIO-local; Gateway retries neutral).
  uint64_t neutral_send_failure_count() const {
    return neutral_send_failure_count_;
  }
  talos::hardware::BackendHealth Health() const override;
  // Precise failure behind the last false Configure().
  std::optional<talos::hardware::ConfigError> last_config_error()
      const override;
  // Per-device reset detection (HasResetOccurred) and restore.
  bool PollDeviceResets(std::vector<uint16_t>& reset_ids) override;
  void BeginRestoreAfterReset(std::span<const uint16_t> ids) override;
  RestoreStatus PollRestore() override;

 private:
  friend class PhoenixBackendFoc;
  friend class PhoenixBackendFollowerFeedback;
  friend class PhoenixBackendRecovery;
  friend class PhoenixBackendSharedCancoder;
  friend class PhoenixBackendTuningAsync;
  friend class PhoenixBackendWatchdog;
  friend class PhoenixBackendWave2;
#ifndef __FRC_ROBORIO__
  void ConfigureSimulation(const talos::hardware::Config& c);
  void UpdateSimulation(double dt);
#endif
  // Builds refresh_signals_ and refresh_groups_ from signals_ (Configure).
  void GroupSignalsByNetwork(const talos::hardware::Config& c);
  // Pro-licence checks run on the configure/restore worker (PhoenixBackend
  // README). ReadProLicence returns nullopt on timeout; RefuseProLicence marks
  // the motor + followers in licence_refused_; RestoreProLicence skips already-
  // read motors. SyncUnlicensedAndPruneUnavailable is loop-thread safe (no
  // allocation) and removes refused ids from unavailable_.
  std::optional<bool> ReadProLicence(std::size_t index,
                                     ctre::phoenix::StatusCode& status);
  void RefuseProLicence(std::size_t index, bool record_error);
  bool RestoreProLicence(std::size_t index);
  void SyncUnlicensedAndPruneUnavailable();
  static bool ContainsId(const std::vector<uint16_t>& ids,
                         uint16_t id) noexcept {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
  }
  bool IsUnavailable(uint16_t id) const noexcept {
    return ContainsId(unavailable_, id);
  }
  bool IsUnlicensed(uint16_t id) const noexcept {
    return ContainsId(foc_unlicensed_, id);
  }
  bool IsMotorBlocked(uint16_t id) const noexcept {
    return IsUnavailable(id) || IsUnlicensed(id);
  }
  // Motor slot `i` via its common Talon control/signal interface or Phoenix
  // ParentDevice base (works uniformly across TalonFX and TalonFXS).
  ctre::phoenix6::hardware::traits::CommonTalon* MotorTalon(
      std::size_t i) const noexcept {
    if (i < motors_.size() && motors_[i]) return motors_[i].get();
    if (i < fxs_motors_.size() && fxs_motors_[i]) return fxs_motors_[i].get();
    return nullptr;
  }
  ctre::phoenix6::hardware::ParentDevice* MotorDevice(
      std::size_t i) const noexcept {
    if (i < motors_.size() && motors_[i]) return motors_[i].get();
    if (i < fxs_motors_.size() && fxs_motors_[i]) return fxs_motors_[i].get();
    return nullptr;
  }
  // CANdle output helpers (PhoenixBackendLeds.cpp).
  void ApplyLedRequest(std::size_t index,
                       const talos::hardware::LedRequest& raw_request);
  void NeutralLeds();
  void WatchdogNeutralLeds();

  // Declared first, so destroyed last: the configure worker (configure_) may
  // still post while the backend is destroyed.
  std::unique_ptr<talos::rio::RioLog> owned_log_;
  talos::rio::RioLog* log_;

  struct Sensor {
    std::unique_ptr<ctre::phoenix6::hardware::CANcoder> encoder;
    std::unique_ptr<ctre::phoenix6::hardware::Pigeon2> imu;
    std::unique_ptr<ctre::phoenix6::hardware::CANrange> range;
    ctre::phoenix6::hardware::ParentDevice* device() const noexcept {
      if (encoder) return encoder.get();
      if (imu) return imu.get();
      return range.get();
    }
  };
  talos::hardware::Config config_;
  // Parallel to config_.motors: motors_[i] holds TalonFX handles (nullptr for
  // TalonFXS), fxs_motors_[i] holds TalonFXS handles (nullptr for TalonFX).
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFX>> motors_;
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::TalonFXS>> fxs_motors_;
  std::vector<Sensor> sensors_;
  std::vector<std::unique_ptr<ctre::phoenix6::hardware::CANdle>> leds_;
  std::array<std::optional<talos::hardware::LedRequest>,
             talos::hardware::kMaxLeds>
      applied_leds_{};
  std::array<uint32_t, talos::hardware::kMaxMotors> last_fault_flags_{};
  std::array<bool, talos::hardware::kMaxMotors> last_motor_valid_{};
  std::array<bool, talos::hardware::kMaxSensors> last_sensor_valid_{};
  // Whether a device's motion feedback is four status periods old (the LATE
  // line), and the oldest age of its current late spell.
  std::array<bool, talos::hardware::kMaxMotors> motor_late_{};
  std::array<uint32_t, talos::hardware::kMaxMotors> motor_peak_age_us_{};
  std::array<bool, talos::hardware::kMaxSensors> sensor_late_{};
  std::array<uint32_t, talos::hardware::kMaxSensors> sensor_peak_age_us_{};
  uint32_t last_motor_fault_mask_{0};
  uint32_t last_sensor_fault_mask_{0};
  uint32_t last_encoder_fault_mask_{0};
  bool last_diagnostic_zeroed_{false};
  std::array<bool, talos::hardware::kMaxMotors> neutral_send_failing_{};
  uint64_t neutral_send_failure_count_{0};
  std::array<bool, talos::hardware::kMaxMotors> apply_failing_{};
  std::vector<uint16_t> apply_failed_;
  bool last_brownout_{false};
  // State's CAN health ("rio" + CANivores). Destruction order: declared before
  // configure_ so any running Configure finishes before can_sampler_ stops;
  // can_sampler_ after can_health_ so the sampler stops before health destroys.
  talos::rio::CanBusHealth can_health_;
  talos::rio::CanBusSampler can_sampler_;
  std::vector<ctre::phoenix6::BaseStatusSignal*> signals_;
  // signals_ again, each CAN bus's contiguous, and each bus's span of them:
  // Read refreshes one span per RefreshAll, since Phoenix refuses a call
  // whose signals are on two networks. Built by Configure.
  struct RefreshGroup {
    std::size_t begin{0};
    std::size_t count{0};
  };
  std::vector<ctre::phoenix6::BaseStatusSignal*> refresh_signals_;
  std::array<RefreshGroup, talos::hardware::kMaxCanBuses> refresh_groups_{};
  std::size_t refresh_group_count_{0};
  std::vector<std::unique_ptr<frc::DigitalInput>> digital_inputs_;
  std::vector<std::unique_ptr<frc::DigitalOutput>> digital_outputs_;
  std::vector<std::unique_ptr<frc::AnalogInput>> analog_inputs_;
  struct RioEncoder {
    talos::hardware::EncoderConfig config{};
    std::unique_ptr<frc::Encoder> quadrature;
    std::unique_ptr<frc::DutyCycleEncoder> duty_cycle;
    // Duty-cycle devices report absolute position only; velocity is the
    // finite difference of offset-corrected position across Reads.
    double last_position_rot{0.0};
    std::optional<std::chrono::steady_clock::time_point> last_time;
  };
  std::vector<RioEncoder> rio_encoders_;
  std::vector<std::unique_ptr<frc::PWM>> pwm_outputs_;

  std::optional<talos::hardware::ConfigError> last_error_;
  struct RestoreOperation {
    uint16_t id;
    std::function<bool()> apply;
  };
  std::vector<RestoreOperation> restore_operations_;
  std::vector<uint16_t> signal_ids_;
  std::vector<uint16_t> unavailable_;
  std::vector<uint16_t> restoring_ids_;
  // Loop-thread copy of licence_refused_ (reserved at Configure so PollRestore
  // never allocates). Unlicensed motors/followers stay invalid/neutral until
  // next Configure and are excluded from unavailable_.
  std::vector<uint16_t> foc_unlicensed_;
  // Worker-written; loop reads only after configure_/restore_ future completes.
  std::array<bool, talos::hardware::kMaxMotors> licence_refused_{};
  // Worker-written across non-overlapping configure/restore runs (ordered by
  // future::get). Prevents re-reading licences on device reset.
  std::array<bool, talos::hardware::kMaxMotors> licence_read_{};
  // Test hook (phoenixTest); empty reads IsProLicensed off sim, true in sim.
  std::function<std::optional<bool>(std::size_t motor_index)> pro_licensed_;
  // Last finite battery voltage > 1 V from Read; 0 before first valid reading
  // or after debounced invalid/low reads, forcing duty/torque-current voltage
  // caps to 0 (fail-closed).
  double last_battery_v_{0};
  uint32_t invalid_battery_ticks_{0};

  bool is_simulation_{false};
  // Desktop sim only: true while the motor is commanded neutral (NeutralOut),
  // so UpdateSimulation decays the rotor per brake/coast instead of tracking
  // voltage.
  std::array<bool, talos::hardware::kMaxMotors> sim_neutral_{};
#ifndef __FRC_ROBORIO__
  struct SimMotorPlant {
    frc::LinearSystem<2, 1, 2> system{frc::LinearSystemId::DCMotorSystem(
        frc::DCMotor::KrakenX60(1), units::kilogram_square_meter_t{0.0005},
        1.0)};
    frc::Vectord<2> state{frc::Vectord<2>::Zero()};
    double gear_ratio{1.0};
  };
  struct SimChassisModule {
    std::size_t drive_index{0};
    // -1 for differential-drive wheels (fixed 0 rad azimuth).
    int steer_index{-1};
    double x_m{0.0};
    double y_m{0.0};
  };
  std::optional<std::chrono::steady_clock::time_point> last_sim_time_;
  std::array<SimMotorPlant, talos::hardware::kMaxMotors> sim_plants_{};
  std::array<int, talos::hardware::kMaxMotors> motor_to_sensor_map_{};
  std::array<SimChassisModule, talos::hardware::kMaxMotors>
      sim_chassis_modules_{};
  std::size_t sim_chassis_module_count_{0};
  double sim_yaw_deg_{0.0};
  double last_sim_supply_v_{0.0};
#endif
  using RestoreTask = std::function<std::optional<std::vector<uint16_t>>()>;
  // Launches the restore worker; empty calls std::async(std::launch::async).
  // phoenixTest sets it to inject thread-exhaustion (EAGAIN) failures.
  std::function<std::future<std::optional<std::vector<uint16_t>>>(RestoreTask)>
      launch_restore_;
  // Polls (and clears) one Phoenix device's reset latch. Empty calls
  // device.HasResetOccurred(). phoenixTest sets it because Phoenix 6 desktop
  // simulation provides no reset-latch trigger.
  std::function<bool(ctre::phoenix6::hardware::ParentDevice&)>
      poll_device_reset_;
  bool restore_launch_failed_{false};
  // Held by Configure while it rebuilds the device lists, and by
  // WatchdogNeutral, which only tries it: it never waits on a configure.
  // Declared before configure_, whose destruction waits for a Configure
  // still holding it.
  std::mutex devices_mutex_;
  // Serializes CAN configurator access across Configure, device-reset
  // restore operations, and the off-loop tuning worker. Lock order:
  // config_mutex_ -> devices_mutex_ / tuning_mutex_.
  std::mutex config_mutex_;
  std::future<bool> configure_;
  std::future<std::optional<std::vector<uint16_t>>> restore_;

  struct PendingTuningJob {
    talos::hardware::MotorTuningRequest request{};
    talos::hardware::MotorConfig motor{};
    std::size_t motor_index{0};
    bool motor_found{false};
    bool motor_blocked{false};
    ctre::phoenix6::hardware::TalonFX* fx{nullptr};
    ctre::phoenix6::hardware::TalonFXS* fxs{nullptr};
  };
  bool IsConfigureOrRestoreActive() const;
  void TuningWorkerLoop();
  std::mutex tuning_mutex_;
  std::condition_variable tuning_cv_;
  talos::hardware::FixedVector<talos::hardware::MotorConfig,
                               talos::hardware::kMaxMotors>
      restore_motors_;
  PendingTuningJob pending_tuning_job_{};
  bool tuning_job_pending_{false};
  TuningStatus tuning_state_{TuningStatus::kIdle};
  talos::hardware::MotorTuningAck tuning_result_ack_{};
  std::size_t tuning_result_index_{0};
  bool tuning_stop_{false};
  std::thread tuning_worker_;
};
