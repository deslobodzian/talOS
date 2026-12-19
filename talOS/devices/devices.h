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

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

#include "talOS/devices/driver_station.h"
#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/handles.h"
#include "talOS/devices/target.h"
#include "talOS/devices/tuning.h"
#include "talOS/node/node.h"

namespace talos {

namespace config {
struct RobotConfig;  // talOS/configuration/config_parser.h
}  // namespace config
namespace detail {
struct HardwareAccess;
}  // namespace detail
namespace hardware {
struct Config;  // talOS/hardware/config.h
}  // namespace hardware

// Default headroom added to node.period() for HardwareLink::EnablePhaseLock()
// (e.g. 7 ms fallback at 200 Hz / 5 ms period) so normal gateway jitter never
// triggers a spurious fallback tick while a stalled link still runs fail-closed
// neutral updates promptly (REQ-RT-06, REQ-SAFE-07).
inline constexpr Duration kDefaultPhaseLockFallbackMargin =
    std::chrono::milliseconds{2};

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

  // Opt-in phase-locked control trigger (default OFF): marks /hw/state prompt
  // (Delivery::ON_PUBLISH) and schedules update() immediately on every accepted
  // state, while keeping a bounded fallback timer at `fallback_period` (or
  // node.period() + kDefaultPhaseLockFallbackMargin) so a stalled/lost link
  // still runs fail-closed updates at the fallback cadence (REQ-RT-06,
  // REQ-SAFE-07). Constructor-only; throws std::logic_error after start().
  void EnablePhaseLock(Duration fallback_period);
  void EnablePhaseLock();
  bool phase_lock_enabled() const;
  Duration phase_lock_fallback() const;

 private:
  friend struct detail::HardwareAccess;  // the handles' side: access.h
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Whether this node's outputs reach the hardware: see HardwareLink::enabled.
// The first call attaches the link, so make it (or take a handle) in the
// constructor.
bool robot_enabled(Node& node);

// Opts `node` into phase-locked hardware ticks via its HardwareLink extension
// (default OFF). Call in the constructor; see HardwareLink::EnablePhaseLock.
void EnableHardwarePhaseLock(Node& node, Duration fallback_period);
void EnableHardwarePhaseLock(Node& node);

// Lifts the live-target half of the flush's gate for this node (REQ-SAFE-01):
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

}  // namespace talos
