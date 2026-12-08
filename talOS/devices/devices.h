#pragma once

// Robot hardware for talOS nodes: motors, sensors and I/O reached through the
// RoboRIO bridge (//talOS/bridge:hardware_node), and the Driver Station it
// forwards.
//
//   #include "talOS/devices/devices.h"
//
//   struct Intake {
//     explicit Intake(talos::Node& n)
//         : target{n}, roller{n, "roller"}, beam{n, "beam"} {}
//     void update() {
//       const intake::IntakeTarget* t = target.get();  // null: neutral
//       if (t != nullptr && !beam.get()) roller.set_voltage(t->roller_v());
//     }
//     talos::Target<intake::IntakeTarget> target;  // target.h
//     talos::Motor roller;
//     talos::DigitalInput beam;
//   };
//
// Handles are named by their device key in this subsystem's config
// ([motors.roller] is "roller") and are taken in the constructor. Outputs
// drive only in a tick whose update() got a target from a talos::Target:
// see the flush below.
//
// A layer over talos::Node: the first handle attaches this node's
// HardwareLink (node.extension<HardwareLink>()), which subscribes to /hw/state
// and, on the first output, publishes /hw/request/<name>
// (detail::NodeAccess::add_hardware_request, the only publisher the node
// layer opens on a request topic) and flushes after every update():
//   - one command per tick once a hardware state has been accepted, echoing
//     that state's identity words like hardware::NeutralCommand;
//   - the tick drives only while robot_enabled() is true and a talos::Target
//     of the node returned a target from a get() (or source()) made during
//     that update(), or the constructor called AllowUntargetedOutputs; a
//     get() from the constructor, every(), a callback or an earlier
//     update() does not count, and any one of the node's Targets will do;
//   - in a tick that drives, every owned motor not set during that update()
//     is neutral, and digital/PWM outputs set during it are included as set
//     (a PWM output stopped or set non-finite as off: no pulse);
//   - in a tick that does not drive, every motor is neutral, every digital
//     output false and every PWM output off, and the command still goes
//     out; the first such tick of each enabled spell in which update() set
//     an output non-neutral (a PWM output to any pulse, 0 included) prints
//     one line on stderr naming the node, and every such tick marks the
//     node's registry row outputs held
//     (detail::NodeAccess::set_outputs_held), which the next flush that
//     drives, sets nothing or runs disabled clears.
// Incoming states pass hardware::AcceptState for this config's id and are
// latched with their publication time; getters read the latched state (0 before
// the first one), while connected() requires both a valid sample and a
// hardware state younger than [robot] command_timeout_us. While a device's
// sample is invalid (for a motor, CANcoder, gyro or encoder, a stale state
// included), a position getter (Motor, CANcoder and Encoder position(),
// Gyro::yaw()) reads the last valid sample's position, through the current
// rezero offset (0 before any valid sample), rather than the zero an invalid
// sample carries, which would read as a jump; an encoder's velocity reads
// zero, and every other numeric getter reads the sample as it is (zero for a
// motor's or CAN sensor's rates and efforts, hardware::MarkInvalid). Only
// connected() says whether a reading is live.
// The link also watches the bridge's /hw/status for the clock mapping
// sample_time() uses.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>

#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/target.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"

namespace talos {

namespace config {
struct RobotConfig;  // talOS/configuration/config_parser.h
}  // namespace config
namespace detail {
class DriverStationLink;  // devices.cc
struct DriverStationAccess;
struct HardwareAccess;
}  // namespace detail
namespace hardware {
struct Config;  // talOS/hardware/config.h
}  // namespace hardware

// One node's end of the hardware link, attached as node.extension<
// HardwareLink>() by the first handle.
class HardwareLink {
 public:
  explicit HardwareLink(Node& node);
  ~HardwareLink();
  HardwareLink(const HardwareLink&) = delete;
  HardwareLink& operator=(const HardwareLink&) = delete;

  // Accepted hardware state, gateway configured and enabled with no fault,
  // and that state younger than [robot] command_timeout_us.
  bool enabled() const;
  // Accepted hardware state younger than [robot] command_timeout_us.
  bool fresh() const;
  // Custom maximum age, independent of the configured command timeout.
  bool fresh(Duration max_age) const;
  // Age of the last accepted hardware state (Duration::max() if none).
  Duration age() const;
  // Node-clock time at which the gateway sampled the latest accepted
  // hardware state: its sample_time_us mapped through the bridge's clock
  // offset on /hw/status (talOS/hardware/clock_offset.h). nullopt before any
  // state, while that state is not fresh(), and until the bridge's mapping
  // for the state's gateway boot has converged. Independent of enabled().
  // Absolute mapping error is bounded by /hw/status
  // clock_offset_uncertainty_us, assuming <=1000 ppm relative clock drift.
  // No application-specific fusion accuracy threshold is imposed here.
  std::optional<Time> sample_time() const;
  // How many times in this node's life its outputs may have gone neutral
  // whatever it requested. It counts the pairs of consecutive hardware
  // requests this node's flush sent (the last one paired with a request
  // built now, while none has followed it) across which either
  //   - the latched hardware state is of another gateway boot or epoch than
  //     the state the earlier request echoed. Every gateway invalidation
  //     neutralizes every output and starts an epoch (a command expiry, a
  //     disable or an enable, total feedback loss, an apply failure, a
  //     reconfiguration; the RoboRIO's loop watchdog acts only past an
  //     expiry, which the next gateway tick then invalidates), a reboot
  //     starts a boot, and a request drives only in the boot and epoch it
  //     echoes; or
  //   - more than the node's owner timeout (hardware::OwnerTimeoutUs of
  //     node.period() and command_timeout_us; ARCHITECTURE.md "The tick")
  //     passed between the node.now() of the update()s that built them: the
  //     bridge may have timed the node out, which starts no epoch.
  // A pair counts once, however many of these hold. 0 until the node's
  // first request and across it; it never decreases, so compare it with a
  // value read earlier. Read inside update(), it already counts the pair
  // that update()'s own request closes: the update() that builds the first
  // request able to drive after a neutral it counts reads it advanced.
  // Not counted:
  //   - a bridge timeout the node's clock cannot see: the bridge times its
  //     requests as it takes them, after each update() ran to its flush and
  //     after its own wake-up latency, so a gap over the owner timeout only
  //     by the later update()'s run plus that latency, minus the earlier
  //     one's, is not counted (the neutral lasted at most that long);
  //   - a motor the gateway neutralizes alone (invalid feedback: a device
  //     reset, its remote CANcoder's or master's, a failed send), which
  //     starts no epoch; its connected() reads false in the states that
  //     mask it;
  //   - a hardware bridge restart shorter than command_timeout_us: the new
  //     bridge merges this node's outputs neutral until its next request
  //     arrives;
  //   - the flush's own neutral (a tick without robot_enabled() or a live
  //     target), which robot_enabled() and Target::get() already show.
  // A function of the node's latched states and its update() times, so a
  // replay reproduces it. Both the robot gateway and testing::SimHardware
  // start an epoch on each enable and disable, so a disabled spell with a
  // request sent during it advances the count twice (disable and enable).
  std::uint64_t output_interruptions() const;
  const config::RobotConfig& config() const;  // parsed node.config_path()

 private:
  friend struct detail::HardwareAccess;  // the handles' side: access.h
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Whether this node's outputs reach the hardware: see HardwareLink::enabled.
// The first call attaches the link, so make it (or take a handle) in the
// constructor.
bool robot_enabled(Node& node);

// Lifts the live-target half of the flush's gate for this node (RULES.md 1):
// its outputs are then sent as set whenever robot_enabled(node), whether or not
// a talos::Target returned a target that tick. For a test or bench fixture with
// no producer by design. --describe and the registry mark its hardware request
// "untargeted_outputs"; the graph lint warns, naming the node, and refuses the
// graph under [robot] require_target_coverage. Call in the constructor;
// afterwards it throws std::logic_error.
void AllowUntargetedOutputs(Node& node);

// Throws std::logic_error naming `what` unless called on `node`'s loop thread
// inside its update(), the rule every output setter enforces. For a layer
// above that holds a request for this tick's flush (talOS/mechanisms), so a
// request from the constructor, every() or a message callback is refused as
// a direct device command would be.
void RequireInUpdate(const Node& node, std::string_view what);

// How old a motor's position may be at the State it arrived in
// (Motor::position_age) for Motor::rezero to take it, and how far apart two
// samples a rezero combines may be (PositionMechanism's CANcoder homing):
// two status periods of [robot] status_hz (10 ms at 200 Hz). A status frame
// is under one period old when the RoboRIO reads it, so two devices' samples
// in one State are under one period apart; the second period absorbs
// jitter. Any wider gap is a late frame, and a mechanism moving at v would
// take a frame off by v times the gap (0.1 rot at 1 rot/s and the 100 ms
// feedback bound). A refused rezero only retries on a later tick, so the
// bound can be tight.
Duration RezeroAgeBound(const hardware::Config& config);

// How old a motor's feedback may be at a tick (Motor::position_age() or
// Motor::velocity_age() plus HardwareLink::age()) for
// talos::mechanisms::PositionMechanism::at_goal,
// VelocityMechanism::at_speed, and VelocityMechanism spin-down restarts to
// treat it as recent: four status periods (20 ms at 200 Hz), the age at
// which the RoboRIO itself reports a signal LATE (PhoenixBackend.cpp). Wider
// than RezeroAgeBound because readiness is judged every tick and must not
// flap: at two periods one late or dropped frame would drop readiness for
// several ticks and cut an action short. Still far below command_timeout_us,
// so a reading frozen by a CAN or link gap stops holding readiness long
// before the gateway invalidates it. Like Motor::rezero's use of
// RezeroAgeBound, it needs no clock mapping.
Duration ReadinessAgeBound(const hardware::Config& config);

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
  // Stator current, amperes, through Phoenix TorqueCurrentFOC. Needs
  // [motors.*] foc = true and max_torque_current_a > 0, else it throws
  // std::invalid_argument naming the motor and the key. Clamped to
  // +-max_torque_current_a (clamped_count counts it); non-finite: neutral.
  // 0 A is a driving request, not neutral; stop() is neutral. What the motor
  // does at exactly 0 A: talOS/hardware/README.md, Supported Hardware
  // Requests.
  void set_torque_current(double amperes);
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

// One Driver Station joystick as a DriverStation handle saw it. A value: it
// does not change after it is read.
class Joystick {
 public:
  Joystick() = default;  // disconnected

  bool connected() const { return data_.connected; }
  int axis_count() const { return data_.axis_count; }
  int button_count() const { return data_.button_count; }
  int pov_count() const { return data_.pov_count; }
  // [-1, 1], whatever the packet carried (clamped; non-finite reads 0); 0
  // past axis_count.
  double axis(int index) const;
  bool button(int number) const;  // 1-based, as the DS numbers them
  // Degrees clockwise from up, in [0, 360); -1 centred, past pov_count, or
  // any other value the packet carried.
  int pov(int index = 0) const;
  std::string_view name() const;

 private:
  friend class DriverStation;
  explicit Joystick(const driver_station::JoystickData& data) : data_{data} {}
  driver_station::JoystickData data_{};
};

// The Driver Station packet the bridge forwards on /hw/state/driver_station
// (talos::hardware::kDriverStationTopic), decoded and latched. Take it in the
// constructor; every handle on a node shares one subscription.
//
//   explicit Shooter(talos::Node& n) : ds{n} {}
//   void update() { if (ds.teleop() && ds.joystick(0).button(1)) ... }
//
// Mode getters are false unless connected(), and joystick() is disconnected,
// so a silent Driver Station reads as disabled rather than as its last word.
class DriverStation {
 public:
  DriverStation() = default;
  explicit DriverStation(Node& node);
  // on_packet runs as each packet arrives, once it is latched (corrupt
  // packets are dropped and run nothing).
  DriverStation(Node& node, std::function<void()> on_packet);

  // A packet younger than [robot] command_timeout_us says the DS is
  // attached.
  bool connected() const;
  bool enabled() const;
  bool autonomous() const;
  bool teleop() const;
  bool test() const;
  bool estop() const;
  bool fms_attached() const;

  // kUnknown until the first packet, and for a byte outside the enum
  // (data() keeps the byte as sent).
  driver_station::Alliance alliance() const;
  // 1-3; 0 until the first packet, and for a byte outside 1-3 (data() keeps
  // the byte as sent).
  int station() const;
  double match_time() const;  // seconds, as the DS counts

  Joystick joystick(std::size_t port) const;  // port < kMaxJoysticks

  // The latest decoded packet, as sent; zeros until the first.
  const driver_station::DriverStationData& data() const;

 private:
  friend struct detail::DriverStationAccess;  // the targets' side: access.h
  explicit DriverStation(detail::DriverStationLink* link) : link_{link} {}
  bool flag(driver_station::DsFlags flag) const;
  detail::DriverStationLink* link_{nullptr};
};

}  // namespace talos
