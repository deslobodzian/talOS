#pragma once

// Hardware device handles for talos::Node (included by
// talOS/devices/devices.h): Motor, CANcoder, Gyro, CANrange, CANdle,
// DigitalInput, DigitalOutput, AnalogInput, Encoder and PwmOutput.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "talOS/node/node.h"
#include "talOS/units/units.h"

namespace talos {

class HardwareLink;

// Hardware handles: cheap copyable values. Output setters (Motor's set_* and
// stop(), DigitalOutput::set, PwmOutput::set and stop()) are taken only
// inside the node's update() and apply to the flush right after it; anything
// not set in that update() is neutral. From the constructor, every() or a
// message callback they throw std::logic_error naming the device, since such a
// command would reach the hardware for at most one tick. Feedback is in
// mechanism units (sensor_to_mechanism_ratio is applied on the controller).
class Motor {
 public:
  Motor() = default;
  Motor(Node& node, std::string_view name);

  void set_duty_cycle(double fraction);  // [-1, 1]
  void set_voltage(double volts);
  void set_velocity(double rps, double ff_volts = 0, int slot = 0);  // PID
  void set_position(double rot, double ff_volts = 0, int slot = 0);  // PID
  void set_motion_magic(double rot, double ff_volts = 0, int slot = 0);
  // Closed-loop TorqueCurrentFOC modes (stator A feedforward; need TalonFX,
  // foc = true, max_torque_current_a > 0). Position/MotionMagic modes require
  // a position frame (zeroed or position_frame = "absolute").
  void set_velocity_torque_current(double rps, double ff_amps = 0,
                                   int slot = 0);
  void set_position_torque_current(double rot, double ff_amps = 0,
                                   int slot = 0);
  void set_motion_magic_torque_current(double rot, double ff_amps = 0,
                                       int slot = 0);
  void set_motion_magic_expo(double rot, double ff_volts = 0, int slot = 0);
  void set_motion_magic_expo_torque_current(double rot, double ff_amps = 0,
                                            int slot = 0);
  // Stator current, amperes, through Phoenix TorqueCurrentFOC. Needs
  // [motors.*] foc = true and max_torque_current_a > 0, else it throws
  // std::invalid_argument naming the motor and the key. Clamped to
  // +-max_torque_current_a (clamped_count counts it); non-finite: neutral.
  // 0 A is a driving request, not neutral; stop() is neutral. What the motor
  // does at exactly 0 A: talOS/hardware/README.md, Supported Hardware
  // Requests.
  void set_torque_current(double amperes);
  // The same requests in any unit of the right kind, converted at compile
  // time: set_position(45_deg), set_velocity(3000_rpm), set_voltage(6_V).
  void set_voltage(units::volt_t voltage) { set_voltage(voltage.value()); }
  void set_velocity(units::turns_per_second_t velocity,
                    units::volt_t ff = units::volt_t{0}, int slot = 0) {
    set_velocity(velocity.value(), ff.value(), slot);
  }
  void set_position(units::turn_t position, units::volt_t ff = units::volt_t{0},
                    int slot = 0) {
    set_position(position.value(), ff.value(), slot);
  }
  void set_motion_magic(units::turn_t position,
                        units::volt_t ff = units::volt_t{0}, int slot = 0) {
    set_motion_magic(position.value(), ff.value(), slot);
  }
  void set_motion_magic_expo(units::turn_t position,
                             units::volt_t ff = units::volt_t{0},
                             int slot = 0) {
    set_motion_magic_expo(position.value(), ff.value(), slot);
  }
  void set_velocity_torque_current(units::turns_per_second_t velocity,
                                   units::ampere_t ff = units::ampere_t{0},
                                   int slot = 0) {
    set_velocity_torque_current(velocity.value(), ff.value(), slot);
  }
  void set_position_torque_current(units::turn_t position,
                                   units::ampere_t ff = units::ampere_t{0},
                                   int slot = 0) {
    set_position_torque_current(position.value(), ff.value(), slot);
  }
  void set_motion_magic_torque_current(units::turn_t position,
                                       units::ampere_t ff = units::ampere_t{0},
                                       int slot = 0) {
    set_motion_magic_torque_current(position.value(), ff.value(), slot);
  }
  void set_motion_magic_expo_torque_current(
      units::turn_t position, units::ampere_t ff = units::ampere_t{0},
      int slot = 0) {
    set_motion_magic_expo_torque_current(position.value(), ff.value(), slot);
  }
  void set_torque_current(units::ampere_t current) {
    set_torque_current(current.value());
  }
  void stop();  // neutral
  // Commands adjusted to configured limits or neutralized for non-finite
  // values, counted once per setter call over this handle's device lifetime.
  std::uint64_t clamped_count() const;
  // This motor's slot index in configured motor order (0..kMaxMotors-1),
  // matching its bit position in /hw/status motor_fault_mask,
  // motor_forward_limit_mask and motor_reverse_limit_mask.
  std::uint8_t hardware_index() const;
  // Node-shared software frame; ignored unless the sample is connected, its
  // position at most RezeroAgeBound old at its State, and both input and
  // resulting offset finite: zeroed() then stays as it was, so a homing
  // caller retries on a later tick. No hardware reset is sent. Position
  // goals use this frame; soft limits remain in the hardware frame.
  void rezero(double position_rot = 0);
  // Whether a rezero holds. The zero lives in this node, so a restarted node
  // starts unzeroed. It is dropped when its frame may have restarted: on a
  // gateway boot id change; on a device reset count change in the State
  // right after the last one seen (sequence + 1) that masks this motor; on a
  // device reset count change across any other sequence step. A disconnect
  // keeps it, and so does every reset of a motor whose config sets
  // position_frame = "absolute". A dropped zero keeps its offset (dropping
  // does not move position()). set_position and set_motion_magic go out
  // neutral while no rezero holds, unless position_frame = "absolute" (a
  // remote CANcoder's frame, usable from the first state). Other modes,
  // torque current included, are never held.
  bool zeroed() const;

  double position() const;  // rotations; the last valid one while invalid
  double velocity() const;  // rotations/s
  double voltage() const;   // applied volts
  double current() const;   // stator amps

  double temperature_c() const;     // controller temperature, Celsius
  double supply_current_a() const;  // supply amps (not stator current)

  bool connected() const;  // sample valid and hardware state fresh
  // Whether an enabled switch on the TalonFX's own forward (reverse) limit
  // input is asserted, so the TalonFX holds output that way neutral: the
  // motor's ForwardHardLimit (ReverseHardLimit) fault bit. Unlike the numeric
  // getters it is false unless connected(), since a stale or invalid sample
  // says nothing about the switch. While connected, the RoboRIO reports it
  // only from a FaultField signal within DiagnosticMaxAgeUs(status_hz) (50 ms
  // at status_hz >= 50 Hz, scaling to 2.5 periods of min(status_hz, 50) Hz for
  // slower valid rates; see talOS/hardware/feedback.h; it clears the bit once
  // that signal is staler). A normally closed switch whose wire is cut reads
  // asserted.
  bool forward_limit() const;
  bool reverse_limit() const;
  // Per-signal acquisition time on the node clock, with sample_time()'s
  // two-way mapping uncertainty. nullopt if disconnected, mapping/state
  // stale or invalid, or age unknown (UINT32_MAX).
  std::optional<Time> position_time() const;
  std::optional<Time> velocity_time() const;
  // How old each signal's sample was at the State it arrived in (the
  // gateway's per-signal age, carried in that State). Unlike *_time() it
  // needs no clock mapping, so it is known from the first accepted State.
  // nullopt unless connected(), or when the age is unknown (UINT32_MAX).
  std::optional<Duration> position_age() const;
  std::optional<Duration> velocity_age() const;

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class CANcoder {
 public:
  CANcoder() = default;
  CANcoder(Node& node, std::string_view name);
  double position() const;  // rotations
  double velocity() const;  // rotations/s
  bool connected() const;   // sample valid and hardware state fresh
  std::optional<Time> position_time() const;
  std::optional<Time> velocity_time() const;
  // How old each signal's sample was at the State it arrived in, like
  // Motor::position_age / velocity_age: known from the first accepted State,
  // nullopt unless connected() or when the age is unknown (UINT32_MAX).
  std::optional<Duration> position_age() const;
  std::optional<Duration> velocity_age() const;

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class Gyro {  // Pigeon2
 public:
  Gyro() = default;
  Gyro(Node& node, std::string_view name);
  // Node-shared software yaw frame; connected, finite samples/inputs only.
  // No hardware reset is sent; yaw rate is unchanged.
  void rezero(double yaw_rot = 0);
  // Whether a rezero holds; dropped like Motor::zeroed, keeping its offset,
  // so dropping does not move yaw().
  bool zeroed() const;
  double yaw() const;       // rotations, CCW+
  double yaw_rate() const;  // rotations/s, CCW+
  double pitch() const;     // rotations, 0 while invalid
  double roll() const;      // rotations, 0 while invalid
  bool connected() const;   // sample valid and hardware state fresh
  std::optional<Time> yaw_time() const;
  std::optional<Time> yaw_rate_time() const;

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class DigitalInput {
 public:
  DigitalInput() = default;
  DigitalInput(Node& node, std::string_view name);
  bool get() const;
  bool connected() const;  // sample valid and hardware state fresh

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class DigitalOutput {
 public:
  DigitalOutput() = default;
  DigitalOutput(Node& node, std::string_view name);
  void set(bool value);

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class AnalogInput {
 public:
  AnalogInput() = default;
  AnalogInput(Node& node, std::string_view name);
  double voltage() const;
  bool connected() const;  // sample valid and hardware state fresh

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class Encoder {
 public:
  Encoder() = default;
  Encoder(Node& node, std::string_view name);
  double position() const;  // rotations
  double velocity() const;  // rotations/s
  bool connected() const;   // sample valid and hardware state fresh

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

class PwmOutput {
 public:
  PwmOutput() = default;
  PwmOutput(Node& node, std::string_view name);
  // A pulse for `output`, clamped to [-1, 1] on frc::PWM::SetSpeed's scale:
  // 0 is the 1.5 ms centre pulse, which centres a servo and holds a PWM
  // motor controller at neutral. A non-finite output sends no pulse.
  void set(double output);
  // No pulse in this tick's flush: a servo goes limp and a PWM motor
  // controller sees no signal. The same as not calling set() in this update().
  void stop();

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

// CANdle LED request mode (matches talos::hardware::LedMode).
enum class LedMode : std::uint8_t {
  kOff = 0,
  kSolid = 1,
  kStrobe = 2,
  kRainbow = 3,
  kSingleFade = 4,
  kLarson = 5,
  kColorFlow = 6,
};

// CANrange Time-of-Flight distance and proximity sensor. All numeric getters
// return 0.0 and detected() returns false when valid() is false.
class CANrange {
 public:
  CANrange() = default;
  CANrange(Node& node, std::string_view name);
  bool valid() const;
  double distance_m() const;
  bool detected() const;
  double signal_strength() const;
  double distance_std_dev_m() const;

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

inline constexpr std::uint8_t kFullLedBrightness = 255;
inline constexpr float kDefaultLedAnimationRateHz = 4.0f;

// CANdle addressable LED controller (commanded inside update(); fails closed to
// kOff when disabled, untargeted, omitted, or given invalid bounds/rate).
class CANdle {
 public:
  CANdle() = default;
  CANdle(Node& node, std::string_view name);
  bool valid() const;
  void set_off();
  void set_solid(std::uint8_t r, std::uint8_t g, std::uint8_t b,
                 std::uint8_t w = 0, std::uint16_t start_index = 0,
                 std::uint16_t count = 0,
                 std::uint8_t brightness = kFullLedBrightness);
  void set_animation(LedMode mode, std::uint8_t r = 0, std::uint8_t g = 0,
                     std::uint8_t b = 0, std::uint8_t w = 0,
                     float rate_hz = kDefaultLedAnimationRateHz,
                     std::uint16_t start_index = 0, std::uint16_t count = 0,
                     std::uint8_t brightness = kFullLedBrightness);

 private:
  HardwareLink* link_{nullptr};
  std::size_t index_{0};
};

}  // namespace talos
