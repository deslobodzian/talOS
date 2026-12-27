#pragma once

// Package-private SimHardware::Impl, TestBackend, and CommandMerger shared
// across //talOS/devices:testing's implementation units (testing.cc,
// testing_backend.cc, testing_gateway.cc). Listed only in `srcs`; never
// exported to callers.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"

namespace talos::testing {

// CANcoders, gyros, and CANranges share the sensors table, and so its ids.
inline detail::DeviceKind DeviceTableOf(detail::DeviceKind kind) {
  return (kind == detail::DeviceKind::kGyro ||
          kind == detail::DeviceKind::kCANrange)
             ? detail::DeviceKind::kCANcoder
             : kind;
}

// Scriptable in-process hardware::Backend backing SimHardware's real
// hardware::Gateway. Holds scripted feedback, brake/coast ideal-motor
// kinematics, remote-CANcoder tracking, disconnect/stopped-frame aging, and
// reset injection; all safety gating (epoch, age bounds, masks, followers,
// range/soft limits, total loss) runs inside hardware::Gateway.
class TestBackend final : public hardware::Backend {
 public:
  bool Configure(const hardware::Config& config) override;
  bool Read(hardware::State& state) override;
  bool Apply(std::span<const hardware::MotorRequest> commands) override;
  std::span<const std::uint16_t> ApplyFailedDevices() const override {
    return {};
  }
  using hardware::Backend::ApplyOutputs;
  bool ApplyOutputs(
      std::span<const hardware::DigitalOutputRequest> digital_outputs,
      std::span<const hardware::PwmRequest> pwm_outputs,
      std::span<const hardware::LedRequest> leds) override;
  void Neutral() override;
  bool PollDeviceResets(std::vector<std::uint16_t>& reset_ids) override;
  void BeginRestoreAfterReset(std::span<const std::uint16_t> ids) override;
  RestoreStatus PollRestore() override;
  // Ideal position demands and set_motor() teleport, so a step is not a reset.
  bool PositionsArePhysical() const override { return false; }

  void SetIdeal(bool on) { ideal_ = on; }
  void SetSimNowUs(std::uint64_t now_us) { sim_now_us_ = now_us; }
  void OnReboot();

  void SetMotor(std::uint16_t id, double position_rot, double velocity_rps,
                std::uint32_t position_age_us, std::uint32_t velocity_age_us,
                double temperature_c, double supply_current_a,
                double stator_current_a);
  void SetLimitSwitches(std::uint16_t id, std::uint32_t flags);
  void SetDigitalInput(std::uint16_t id, bool value);
  void SetAnalogInput(std::uint16_t id, double volts);
  void SetEncoder(std::uint16_t id, double position_rot, double velocity_rps);
  void SetCancoder(std::uint16_t id, double position_rot, double velocity_rps,
                   std::uint32_t position_age_us,
                   std::uint32_t velocity_age_us);
  void SetGyro(std::uint16_t id, double yaw_rot, double yaw_rate_rps,
               std::uint32_t yaw_age_us, std::uint32_t yaw_rate_age_us);
  void SetGyroAttitude(std::uint16_t id, double pitch_rot, double roll_rot);
  void SetCanrange(std::uint16_t id, double distance_m, bool detected,
                   double signal_strength, double std_dev_m);
  void SetConnected(detail::DeviceKind table_kind, std::uint16_t id,
                    bool connected);
  void SimulateDeviceReset(std::uint16_t id);

  hardware::MotorRequest AppliedMotor(std::uint16_t id) const;
  bool AppliedDigitalOutput(std::uint16_t id) const;
  std::optional<double> AppliedPwm(std::uint16_t id) const;
  hardware::LedRequest AppliedLed(std::uint16_t id) const;

 private:
  struct Axis {
    double position = 0.0;
    double velocity = 0.0;
    std::uint32_t position_age_us = 0;
    std::uint32_t velocity_age_us = 0;
  };
  struct MotorAxis : Axis {
    double temperature_c = 0.0;
    double supply_current_a = 0.0;
    double stator_current_a = 0.0;
    std::uint32_t limit_flags = 0;
  };
  struct SensorAxis : Axis {
    double pitch_rot = 0.0;  // Pigeon2 pitch (rot), or CANrange std dev (m)
    double roll_rot = 0.0;   // Pigeon2 roll (rot)
    bool detected = false;
  };
  struct LastFrame {
    bool valid = false;
    std::uint64_t sample_time_us = 0;
    std::uint32_t position_age_us = 0;
    std::uint32_t velocity_age_us = 0;
    std::uint32_t fault_flags = 0;
  };
  // A CANcoder read by at least one motor as its remote feedback sensor
  // (REQ-DEV-47), anchored on set_cancoder() / set_motor().
  struct RemoteCANcoder {
    struct Reader {
      std::size_t motor_slot = 0;
      double ratio = 1.0;
    };
    std::size_t sensor_slot = 0;
    std::size_t turning_slot = 0;
    double sign = 1.0;
    double ratio = 1.0;
    std::vector<Reader> readers;
    bool anchor_pending = true;
    double sensor_rot = 0.0;
    double motor_rot = 0.0;
  };

  void Reanchor(detail::DeviceKind kind, std::size_t slot);
  void StepIdealMotors();
  static void ApplyIdeal(const hardware::MotorConfig& motor,
                         const hardware::MotorRequest& request, double dt_s,
                         Axis& axis);
  double AppliedVoltage(std::size_t motor_slot) const;
  LastFrame StoppedFrame(const LastFrame& last,
                         std::uint64_t sample_time_us) const;

  hardware::Config config_{};
  std::size_t can_bus_count_ = 1;
  bool configured_once_ = false;
  bool ideal_ = false;
  std::uint64_t sim_now_us_ = 0;

  std::unordered_map<std::uint16_t, std::size_t> motor_slot_;
  std::unordered_map<std::uint16_t, std::size_t> sensor_slot_;
  std::unordered_map<std::uint16_t, std::size_t> di_slot_;
  std::unordered_map<std::uint16_t, std::size_t> do_slot_;
  std::unordered_map<std::uint16_t, std::size_t> ai_slot_;
  std::unordered_map<std::uint16_t, std::size_t> enc_slot_;
  std::unordered_map<std::uint16_t, std::size_t> pwm_slot_;
  std::unordered_map<std::uint16_t, std::size_t> led_slot_;
  std::array<int, hardware::kMaxMotors> master_slot_{};
  std::vector<RemoteCANcoder> remote_cancoders_;

  std::array<MotorAxis, hardware::kMaxMotors> motors_{};
  std::array<bool, hardware::kMaxMotors> motor_connected_{};
  std::array<LastFrame, hardware::kMaxMotors> motor_last_frame_{};
  std::array<bool, hardware::kMaxMotors> motor_has_temp_read_{};
  std::array<std::uint64_t, hardware::kMaxMotors> motor_temp_read_us_{};
  std::array<bool, hardware::kMaxMotors> restoring_{};

  std::array<SensorAxis, hardware::kMaxSensors> sensors_{};
  std::array<bool, hardware::kMaxSensors> sensor_connected_{};
  std::array<LastFrame, hardware::kMaxSensors> sensor_last_frame_{};

  std::array<bool, hardware::kMaxDigitalInputs> digital_inputs_{};
  std::array<bool, hardware::kMaxDigitalInputs> di_connected_{};
  std::array<bool, hardware::kMaxDigitalOutputs> do_connected_{};
  std::array<double, hardware::kMaxAnalogInputs> analog_inputs_{};
  std::array<bool, hardware::kMaxAnalogInputs> ai_connected_{};
  std::array<Axis, hardware::kMaxEncoders> encoders_{};
  std::array<bool, hardware::kMaxEncoders> enc_connected_{};
  std::array<bool, hardware::kMaxPwmOutputs> pwm_connected_{};
  std::array<bool, hardware::kMaxLeds> led_connected_{};

  std::array<hardware::MotorRequest, hardware::kMaxMotors> applied_motors_{};
  std::array<bool, hardware::kMaxDigitalOutputs> applied_dos_{};
  std::array<hardware::PwmRequest, hardware::kMaxPwmOutputs> applied_pwms_{};
  std::array<hardware::LedRequest, hardware::kMaxLeds> applied_leds_{};

  std::vector<std::uint16_t> pending_resets_;
};

// Pure, transport-free per-subsystem request merger aligned with
// talOS/bridge/command_merge.cc (built on //talOS/hardware:merge). Maintains
// a full manifest-order hardware::Command plus raw-request inspection slots
// without steady-state heap allocations.
class CommandMerger {
 public:
  struct Owner {
    std::string topic;
    std::uint64_t cursor = 0;
    hardware::MergeOwner merge;
    hardware::Devices devices;
    std::vector<std::uint16_t> motor_slots;
    std::vector<std::uint16_t> do_slots;
    std::vector<std::uint16_t> pwm_slots;
    std::vector<std::uint16_t> led_slots;
  };

  void Initialize(const config::RobotConfig& config, std::uint64_t config_id);
  void Reset();

  std::vector<Owner>& owners() { return owners_; }
  const std::vector<Owner>& owners() const { return owners_; }
  // Records raw inspection for addressed devices, then (when `healthy`)
  // replaces `owner`'s slots in the merged Command and accepts into `owner`.
  // Returns true when the partial command merged.
  bool MergePartial(Owner& owner, const hardware::Command& partial,
                    std::uint64_t publish_time_us, bool healthy);
  // Expires owners at `now_us` and builds the full Command for Gateway::Accept
  // whenever any owner merged or newly expired.
  std::optional<hardware::Command> Finalize(std::uint64_t now_us,
                                            std::uint64_t boot_id,
                                            std::uint64_t gateway_epoch,
                                            std::uint64_t latest_sample_us,
                                            bool any_merged);

  hardware::MotorRequest RawMotor(std::uint16_t id) const;
  bool RawDigitalOutput(std::uint16_t id) const;
  std::optional<double> RawPwm(std::uint16_t id) const;
  hardware::LedRequest RawLed(std::uint16_t id) const;

  static bool OwnsRequestDevices(const Owner& owner,
                                 const hardware::Command& partial);

 private:
  void NeutralizeOwner(const Owner& owner);
  void NeutralizeAll();

  hardware::Command full_cmd_{};
  std::vector<Owner> owners_;
  std::unordered_map<std::uint16_t, std::uint16_t> motor_slot_;
  std::unordered_map<std::uint16_t, std::uint16_t> do_slot_;
  std::unordered_map<std::uint16_t, std::uint16_t> pwm_slot_;
  std::unordered_map<std::uint16_t, std::uint16_t> led_slot_;
  bool last_had_active_ = false;

  std::array<hardware::MotorRequest, hardware::kMaxMotors> raw_motors_{};
  std::array<bool, hardware::kMaxDigitalOutputs> raw_dos_{};
  std::array<hardware::PwmRequest, hardware::kMaxPwmOutputs> raw_pwms_{};
  std::array<hardware::LedRequest, hardware::kMaxLeds> raw_leds_{};
};

struct SimHardware::Impl {
  Sim& sim;
  config::RobotConfig config;
  std::uint64_t config_id = 0;
  hardware::CanBusTable can_buses{0};
  Duration period{};
  bool enabled = false;

  TestBackend backend;
  // Set by SimHardware(sim, backend); `backend` is then unused.
  hardware::Backend* physics = nullptr;
  std::function<void(driver_station::DriverStationData&)> stamp_driver_station;
  std::optional<hardware::Gateway> gateway;
  CommandMerger merger;

  std::uint64_t boot_id = 1;
  std::uint64_t command_sequence = 0;
  // Gateway starts disabled at epoch 1, so enabling before the first tick
  // advances Gateway::epoch 1 -> 2 on tick 1; bias keeps external epoch at 1
  // for pre-enabled boots while preserving every subsequent epoch transition.
  std::uint64_t epoch_bias = 0;
  bool first_tick_done = false;
  bool last_ticked_enabled = false;
  std::uint64_t last_gateway_epoch = 1;
  bool gateway_healthy = false;
  std::uint64_t latest_sample_us = 0;

  int lost_states = 0;
  std::optional<driver_station::DriverStationData> ds_packet;
  driver_station::ModeTracker ds_mode;
  Duration gateway_offset{};
  Duration latency{};
  hardware::ClockOffsetEstimator clock;
  std::uint64_t states_sent = 0;
  std::uint64_t ds_packets_sent = 0;

  explicit Impl(Sim& s) : sim{s} {}

  // `backend`, for the calls that script or inspect it.
  TestBackend& Scripted();

  std::uint64_t ExternalEpoch(std::uint64_t gateway_epoch) const {
    return gateway_epoch > epoch_bias ? gateway_epoch - epoch_bias : 0;
  }
  std::uint64_t GatewayEpoch(std::uint64_t external_epoch) const {
    return external_epoch == 0 ? 0 : external_epoch + epoch_bias;
  }
  std::uint64_t GatewayUs(Duration before = Duration{}) const;
  std::uint16_t Id(std::string_view node, detail::DeviceKind kind,
                   std::string_view device) const;
  std::vector<std::pair<detail::DeviceKind, std::uint16_t>> Keys(
      std::string_view node, std::string_view device) const;

  void Start(const std::shared_ptr<Impl>& self);
  void Collect();
  void Publish();
  void PublishDriverStation(driver_station::DriverStationData data);

  hardware::MotorRequest RawMotor(std::string_view node, std::uint16_t id);
  bool RawDigitalOutput(std::string_view node, std::uint16_t id);
  std::optional<double> RawPwm(std::string_view node, std::uint16_t id);
  hardware::LedRequest RawLed(std::string_view node, std::uint16_t id);

 private:
  template <class Fn>
  void PeekUnread(std::string_view node, Fn&& fn) const;
};

}  // namespace talos::testing
