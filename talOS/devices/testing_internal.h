#pragma once

// Package-private SimHardware::Impl definition shared across
// //talOS/devices:testing's implementation units (testing.cc,
// testing_gateway.cc). Listed only in `srcs`; never exported to callers.

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"

namespace talos::testing {

struct SimHardware::Impl {
  struct Axis {
    double position = 0;
    double velocity = 0;
    std::uint32_t position_age_us = 0;
    std::uint32_t velocity_age_us = 0;
  };

  struct MotorAxis : Axis {
    double temperature_c = 0;
    double supply_current_a = 0;
    double stator_current_a = 0;
  };

  struct SensorAxis : Axis {
    double pitch_rot = 0;  // Pigeon2 pitch (rot), or CANrange std dev (m)
    double roll_rot = 0;   // Pigeon2 roll (rot)
    bool detected = false;
  };

  // CANcoders, gyros, and CANranges share the sensors table, and so its ids.
  static detail::DeviceKind TableOf(detail::DeviceKind kind) {
    return (kind == detail::DeviceKind::kGyro ||
            kind == detail::DeviceKind::kCANrange)
               ? detail::DeviceKind::kCANcoder
               : kind;
  }

  template <class Map>
  static auto ValueOr(const Map& map, std::uint16_t id,
                      typename Map::mapped_type fallback) {
    const auto it = map.find(id);
    return it != map.end() ? it->second : fallback;
  }

  Sim& sim;
  config::RobotConfig config;
  std::uint64_t config_id = 0;
  // CanBuses(config.hardware).count, and /hw/status's table of them.
  std::uint8_t can_bus_count = 1;
  hardware::CanBusTable can_buses{0};
  Duration period{};
  bool enabled = false;
  bool ideal = false;

  std::map<std::uint16_t, MotorAxis> motors;
  std::map<std::uint16_t, std::uint32_t> motor_limit_flags;
  std::map<std::uint16_t, SensorAxis> sensors;
  std::map<std::uint16_t, Axis> encoders;
  // A CANcoder some motor reads as its remote sensor, with the one reading
  // SimBackend gives it (REQ-DEV-47). Its driver is
  // hardware::CANcoderDriver's; the motor that turns it is that driver, or
  // the driver's master when only followers read it. Under ideal_motors()
  // its continuous reading is sensor_rot + sign * (turning motor's position
  // - motor_rot) * SensorToMechanism(driver), from the anchor (sensor_rot,
  // motor_rot) the next ideal tick takes after set_cancoder() on it or
  // set_motor() on the turning motor; its velocity is sign * the turning
  // motor's velocity * that ratio. sign is 1 for a driver that follows none
  // and, for a follower driver, its master's direction (its own CANcoder's
  // `inverted` if it reads one, else its own) times this CANcoder's, as
  // SimBackend::CANcoderReading turns it. The CANcoder's sample is the
  // reading wrapped (CANcoderAbsoluteRot); every reader but a driver that
  // follows none reports the reading over its own ratio, as
  // SimBackend::Read does (ReadsOwnPosition).
  struct RemoteCANcoder {
    struct Reader {
      std::uint16_t id = 0;
      double ratio = 1;
    };
    std::uint16_t sensor_id = 0;
    std::uint16_t turning_id = 0;
    double sign = 1;
    double ratio = 1;
    std::vector<Reader> readers;
    bool anchor_pending = true;
    double sensor_rot = 0;
    double motor_rot = 0;
  };
  std::vector<RemoteCANcoder> remote_cancoders;
  std::map<std::uint16_t, bool> digital_inputs;
  std::map<std::uint16_t, double> analog_inputs;

  std::map<std::uint16_t, hardware::MotorRequest> motor_requests;
  std::map<std::uint16_t, hardware::MotorRequest> applied_motors;
  std::map<std::uint16_t, bool> digital_outputs;
  // A PWM output absent here sends no pulse; present, the pulse it sends.
  std::map<std::uint16_t, double> pwm_outputs;
  std::map<std::uint16_t, bool> applied_digital_outputs;
  std::map<std::uint16_t, double> applied_pwm_outputs;
  std::map<std::uint16_t, hardware::LedRequest> led_requests;
  std::map<std::uint16_t, hardware::LedRequest> applied_leds;
  // One per actuator-owning subsystem, merged by the bridge's rules
  // (talOS/hardware/merge.h) on sim-time microseconds.
  struct RequestTracker {
    std::string topic;
    std::uint64_t cursor = 0;
    hardware::MergeOwner owner;
  };
  std::map<std::string, RequestTracker> requests;
  // Collect's per-request scratch: each motor's config and resolved request,
  // in the request's order. Held here so a tick allocates nothing (node
  // tests count allocations across sim.step).
  std::array<hardware::MotorConfig, hardware::kMaxMotors> request_configs{};
  std::array<hardware::MotorRequest, hardware::kMaxMotors> resolved_requests{};
  std::set<std::pair<detail::DeviceKind, std::uint16_t>> disconnected;
  // Per motor, the sim time (µs) of the latest State that read it
  // connected: when its temperature signal last updated.
  std::map<std::uint16_t, std::uint64_t> temperature_read_us;
  static constexpr auto kTemperatureMaxAgeUs = hardware::kTemperatureMaxAgeUs;
  // Per motor and CAN sensor (keyed by table), what the latest State that
  // read it connected this boot reported: its sample time, its ages and, for
  // a motor, its fault field. A disconnected device's frames stopped there.
  struct LastFrame {
    std::uint64_t sample_time_us = 0;
    std::uint32_t position_age_us = 0;
    std::uint32_t velocity_age_us = 0;
    std::uint32_t fault_flags = 0;
  };
  std::map<std::pair<detail::DeviceKind, std::uint16_t>, LastFrame> last_frames;
  // Devices reset and not yet restored, with the States they stay masked
  // for; `masked` adds the chain restored with them: followers of a masked
  // motor and motors fed by a masked remote CANcoder. The RoboRIO reports a
  // motor of that chain invalid itself while it restores it (PhoenixBackend
  // Read); a CANcoder's or gyro's own sample stays valid there, and the
  // gateway's MaskUnavailable masks it (MaskUnable here).
  static constexpr int kRestoreStates = 2;
  std::map<std::pair<detail::DeviceKind, std::uint16_t>, int> resetting;
  std::set<std::pair<detail::DeviceKind, std::uint16_t>> masked;
  // As the gateway keeps them (Gateway::MaskUnavailable): the motors that
  // could not drive in the latest State (MayDrive false), and per motor the
  // earliest observation a request may drive it on, one past the last State
  // in which it could not.
  std::set<std::uint16_t> unable;
  std::map<std::uint16_t, std::uint64_t> motor_drives_from;
  std::uint32_t device_reset_count = 0;
  std::uint64_t sequence = 0;  // gateway ticks this boot
  // The gateway's epoch: Invalidate() moves it on, and a request built from
  // a State of another epoch never merges.
  std::uint64_t epoch = 1;
  // The enable the last tick of this boot ran with; none before its first.
  std::optional<bool> ticked_enabled;
  // As the gateway's healthy_: whether the latest State, as published (masks
  // included), had any valid motor or CAN sensor sample
  // (hardware::AnyFeedbackValid). While it is false the gateway refuses every
  // request.
  bool healthy = false;
  // Sample time of the latest State the bridge accepted this boot, against
  // which a request's observation is admitted.
  std::uint64_t latest_sample_us = 0;
  int lost_states = 0;  // ticks whose State goes nowhere
  std::optional<driver_station::DriverStationData> ds_packet;
  driver_station::ModeTracker ds_mode;
  Duration gateway_offset{};
  Duration latency{};
  hardware::ClockOffsetEstimator clock;
  std::uint64_t states_sent = 0;
  std::uint64_t ds_packets_sent = 0;

  explicit Impl(Sim& s) : sim{s} {}

  // The gateway boot, carried by its State and its Driver Station packets
  // alike; reboot() moves it on.
  std::uint64_t boot_id = 1;

  std::uint64_t GatewayUs(Duration before = Duration{}) const;
  std::uint16_t Id(std::string_view node, detail::DeviceKind kind,
                   std::string_view device) const;
  bool Connected(detail::DeviceKind kind, std::uint16_t id) const;
  bool Fresh(const Axis& axis) const;
  LastFrame StoppedFrame(detail::DeviceKind kind, std::uint16_t id,
                         std::uint64_t sample_time_us) const;
  std::vector<std::pair<detail::DeviceKind, std::uint16_t>> Keys(
      std::string_view node, std::string_view device) const;
  hardware::MotorConfig MotorConfigOf(std::uint16_t id) const;
  void Reanchor(detail::DeviceKind kind, std::uint16_t id);
  void Neutralize(const hardware::Devices& devices);
  static void SetPwm(std::map<std::uint16_t, double>& outputs,
                     const hardware::PwmRequest& request);

  void Collect();
  void CheckMergedObservation();
  void Invalidate();
  void ApplyIdealMotors();
  double AppliedVoltage(const hardware::MotorConfig& motor) const;
  static void ApplyIdeal(const hardware::MotorConfig& motor,
                         const hardware::MotorRequest& request, double dt,
                         Axis& axis);
  void MaskResets();
  void MaskUnable(hardware::State& state);
  void JudgeTotalLoss(hardware::State& state);
  void Publish();
  void PublishDriverStation(driver_station::DriverStationData data);
};

}  // namespace talos::testing
