#pragma once

// talos::testing::SimHardware: plays the bridge for a testing::Sim.
//
//   auto sim = talos::testing::Sim::FromToml(kRobotToml);
//   auto& shooter = sim.add<Shooter>("shooter");
//   talos::testing::SimHardware hw{sim};
//   hw.enable();
//   hw.ideal_motors();
//   sim.step(50ms);
//   EXPECT_EQ(hw.motor_request("shooter", "flywheel").mode,
//             talos::hardware::Mode::kVelocity);
//
// Every [robot] period it reads each subsystem's /hw/request/<name>, then
// publishes one /hw/state holding every device in the config: the feedback
// set here, this config's id (commissioned, as the bridge treats it under
// --sim), flags configured|enabled (configured only while disabled, the
// default), and the gateway tick sequence, one more each period. Once
// set_driver_station() has been called it also forwards that Driver Station
// packet on /hw/state/driver_station every period. Construct
// it before the first step to have a state at time 0; later, the first state
// goes out at that moment. Devices are keyed by (node, device) exactly as the
// node names them.
// Requests merge by the bridge's rules (talOS/hardware/merge.h): a node's
// outputs go neutral once its last admitted request is older than the
// bridge's owner timeout (ARCHITECTURE.md, "The tick"), and, as on the
// gateway, every output goes neutral (a new epoch) at a gateway tick that
// finds the oldest observation of any node still merged command_timeout_us
// old. Each node's latest request replaces its whole
// applied output: omitted devices are neutral, and disabled hardware applies
// only neutral outputs. As on the bridge and gateway, a request built from
// another boot's or epoch's State, or observed command_timeout_us before the
// latest State, is ignored. As on the gateway, a motor that cannot drive in
// a State (its feedback invalid: disconnected, too old, or masked by
// reset_device(); its remote CANcoder's; or a follower's master's) applies
// neutral from that tick, other motors and the epoch untouched, and only a
// request observed after the last such State drives it again; a follower's
// sample reads invalid while its master's does. An invalid motor or CAN
// sensor sample carries zero position, velocity, voltage and stator and
// supply current (hardware::MarkInvalid). A non-finite value given to a
// setter reaches the State as the gateway publishes one, by the gateway's own
// function (hardware::ReplaceNonFinite, talOS/hardware/gateway.h). As on the
// gateway, a State in which
// every motor and CAN sensor sample is invalid as published (disconnected, too
// old, masked by reset_device(), or a follower of an invalid master) carries
// kHardwareFault (so robot_enabled() is false) and, the first time, starts a
// new epoch with every output neutral, digital and PWM included; requests are
// refused until a State shows valid feedback again, which clears the fault in
// that epoch. So reset_device() on every motor and CAN sensor is total loss
// for the two States it masks them.
// As on the gateway (hardware::ResolveFollowers, its own rule), a follower
// applies its master's mode with no demand of its own, whatever it was sent,
// and neutral while it cannot drive itself; with ideal_motors() a following
// follower on its rotor reports its master's position and velocity,
// sign-flipped for oppose_master, as SimBackend does
// (hardware::FollowMasterSample), and one on a remote CANcoder reports that
// CANcoder's reading (ideal_motors).
// Each motor's sample reports the voltage SimBackend reports for its applied
// output, with or without ideal_motors(): a voltage demand as applied
// (hardware::IdealAppliedVoltage), 0 in every other mode and while neutral,
// and a following follower its master's, sign-flipped for oppose_master.
// As on the gateway, a tick that finds enable() changed since the last tick of
// the boot starts a new epoch with every output neutral, so a request built
// from a State before an enable or disable never drives after it.
// Unlike the RoboRIO endpoint, enable() is independent of the Driver Station
// packet set_driver_station() forwards (a test sets both), and that packet
// goes out with every State rather than on the 20 ms cadence and at each new
// mode. SimHardware runs an in-process hardware::Gateway over a scriptable
// backend, so config-id, epoch, motor-limit, soft-limit, follower, reset, and
// total-loss gates are the gateway's own. Three differences from
// hardware::Gateway over hardware::SimBackend are intentional and pinned in
// simhardware_differential_test.cc:
// 1. Latency (1 State earlier): each tick collects the requests published
//    before it and applies them in that tick's State, so a request built from
//    one State moves the ideal motors (and sets the reported voltage) in the
//    next, while the gateway reads its devices before it accepts the command
//    it drains in a tick, so its effect first shows in the State after that
//    one, and a node reading it through the bridge sees it later still.
// 2. Unscripted motor defaults: until set_motor() scripts them, SimHardware
//    reports temperature_c = 0 and supply_current_a = 0 (whatever voltage is
//    applied), whereas SimBackend reports placeholder ambient 25 °C and
//    |voltage| / 12 * supply_limit_a (talOS/hardware/sim_backend.h).
// 3. reboot() feedback continuity: reboot() starts a new boot without
//    re-running Backend::Configure, so scripted and ideal motor/sensor
//    positions and velocities carry on across the reboot (only disconnected
//    last-frame history clears), whereas a rebooted Gateway + SimBackend runs
//    Configure and restarts feedback at SimMotorStartRot / SimSensorStartRot.
//
// Each period it also publishes the bridge's /hw/status: the states and
// Driver Station packets it sent, configured, and the exact simulated gateway
// clock mapping. The normal eight-State convergence gate is retained;
// uncertainty and RTT are zero because this in-process helper knows truth.
// Transport/clock-bound tests use the real Endpoint and ClockOffsetEstimator.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "talOS/devices/target.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/node/testing.h"

namespace talos::testing {

inline constexpr double kDefaultCanrangeSignalStrength = 5000.0;

class SimHardware {
 public:
  explicit SimHardware(Sim& sim);
  // Runs the gateway over `backend`, a physics model, instead of the
  // scriptable one: a request then drives from the tick after the one that
  // collects it, as on the RoboRIO (difference 1 above does not apply). The
  // caller sets the backend up first and keeps it alive while the Sim steps.
  // enable(), the Driver Station and the link calls work as documented; a call
  // that scripts feedback or reads applied outputs throws std::logic_error.
  // Throws std::invalid_argument when `backend` refuses the configuration.
  // When `stamp_driver_station` is provided, it runs right after each
  // Gateway::Tick() and before publishing /hw/state/driver_station so FMS
  // match time and game message carry the current tick's values.
  SimHardware(Sim& sim, hardware::Backend& backend,
              std::function<void(driver_station::DriverStationData&)>
                  stamp_driver_station = {});
  ~SimHardware();
  SimHardware(const SimHardware&) = delete;
  SimHardware& operator=(const SimHardware&) = delete;

  void enable(bool on = true);
  // Each period, velocity/position/motion-magic requests are reached
  // instantly (velocity integrates into position). Neutral removes drive:
  // velocity decays by min(1, period/tau) each tick, with tau = 50 ms for
  // brake motors (near the Phoenix desktop sim's shorted-winding braking of
  // a Kraken X60) and 1 s for coast motors (its coast constant), snapping
  // below 0.01 rps. Position integrates the decayed
  // velocity. Other drive modes (duty cycle, voltage, torque current) are not
  // modeled: the axis keeps its velocity and position. Use the physics
  // simulator to model them. A follower applying its master's mode moves
  // with its master (above); a neutral one decays as any neutral motor.
  // A CANcoder that motors read as their remote feedback sensor has one
  // reading, as SimBackend gives it (REQ-DEV-47). Its driver is the first
  // reader that follows no motor, else the first reader
  // (hardware::CANcoderDriver), and the motor that turns it is that driver,
  // or its master when only followers read it. The reading moves by the
  // turning motor's motion times the driver's sensor_to_mechanism_ratio
  // (hardware::SensorToMechanism), negated when only followers read it and
  // the master's direction (its own CANcoder's `inverted` if it reads one,
  // else its own) and the CANcoder's `inverted` differ, from where
  // set_cancoder() on the CANcoder and set_motor() on the turning motor put
  // the pair (where SimBackend starts them unless scripted, set_motor
  // below); its velocity is the turning motor's
  // times the same factor. The CANcoder reports the reading wrapped to
  // [-0.5, 0.5) (hardware::CANcoderAbsoluteRot), and every reader but a
  // driver that follows no motor reports the reading over its own ratio,
  // neutral or not and an opposed follower's not negated, replacing what
  // set_motor() gave it. That an opposed follower's reading is not negated
  // follows PhoenixBackend's code; what Phoenix 6 reports there is
  // unmeasured (REQ-DEV-47).
  void ideal_motors(bool on = true);

  // Feedback. Until set here, each motor and CAN sensor reads where
  // SimBackend starts it (hardware::SimSensorStartRot, SimMotorStartRot): a
  // CANcoder its offset_rot, a Pigeon2 its offset_rot negated when inverted,
  // a motor on a remote CANcoder that CANcoder's offset_rot over its
  // sensor_to_mechanism_ratio, any other motor 0; every other value is 0.
  // Ages are microseconds before the gateway State sample time;
  // UINT32_MAX means unknown. Zero preserves simultaneous ideal feedback.
  // As on the gateway (hardware::FeedbackFresh), a motor, CANcoder or gyro
  // whose position or velocity age is command_timeout_us or more, or
  // unknown, goes out with valid == false and zero measurements, so its
  // handle reads connected() == false; a younger age is valid, whatever it
  // is.
  void set_motor(std::string_view node, std::string_view device,
                 double position, double velocity,
                 std::uint32_t position_age_us = 0,
                 std::uint32_t velocity_age_us = 0, double temperature_c = 0,
                 double supply_current_a = 0, double stator_current_a = 0);
  // The motor's TalonFX limit switches, asserted or not, reported from the
  // next state on as its ForwardHardLimit/ReverseHardLimit fault bits
  // (Motor::forward_limit, reverse_limit) while it is connected (held 50 ms
  // past a disconnect, as set_connected says). Reported
  // only: like soft limits, an asserted switch does not stop the request or
  // the ideal motor.
  void set_limit_switches(std::string_view node, std::string_view device,
                          bool forward, bool reverse);
  void set_digital_input(std::string_view node, std::string_view device,
                         bool value);
  void set_analog_input(std::string_view node, std::string_view device,
                        double volts);
  void set_encoder(std::string_view node, std::string_view device,
                   double position, double velocity);
  // A CANcoder's position goes out wrapped to [-0.5, 0.5) rotations, its
  // absolute position as the RoboRIO reports it
  // (hardware::CANcoderAbsoluteRot); a gyro's yaw is not wrapped. Under
  // ideal_motors() a remote CANcoder holds the position set here until the
  // motor that turns it moves, then moves on from it with that motor, and
  // reads that motor's velocity (ideal_motors); a set_motor() on that motor
  // moves the motor alone.
  void set_cancoder(std::string_view node, std::string_view device,
                    double position, double velocity,
                    std::uint32_t position_age_us = 0,
                    std::uint32_t velocity_age_us = 0);
  void set_gyro(std::string_view node, std::string_view device, double yaw,
                double yaw_rate, std::uint32_t yaw_age_us = 0,
                std::uint32_t yaw_rate_age_us = 0);
  void set_gyro_attitude(std::string_view node, std::string_view device,
                         double pitch_rot, double roll_rot);
  void set_canrange(std::string_view node, std::string_view device,
                    double distance_m, bool detected,
                    double signal_strength = kDefaultCanrangeSignalStrength,
                    double std_dev_m = 0.0);
  // The RoboRIO's clock and link: from now on the gateway clock reads sim
  // time + `gateway_offset` (states and Driver Station packets are stamped
  // with it), and each state, and the Driver Station packet sent with it, is
  // sampled `latency` before it goes out (so a packet is never sampled after
  // its tick's state, as on every gateway).
  // Defaults 0 and 0. sample_time() subtracts latency from publication time
  // using the exact known simulated clock offset. A latency increase of a
  // period or more makes the next states no newer than the last, dropped as
  // on a robot. Throws for negative latency or a gateway clock before 0.
  void set_gateway_clock(Duration gateway_offset, Duration latency);
  // A disconnected device keeps its slot in /hw/state with valid == false,
  // so its handle reads connected() == false. A motor or CAN sensor carries
  // what the gateway publishes for a device whose frames stopped
  // (hardware::MarkInvalid: every measurement zero), counted from the last
  // State that read it connected this boot: its position and velocity ages
  // are the ages injected at that State plus the sample time since (an
  // unknown age stays unknown; UINT32_MAX if no State read it connected this
  // boot); a motor's limit and limiter fault bits are those of that State
  // until hardware::DiagnosticMaxAgeUs(status_hz) after it (50 ms at
  // status_hz >= 50, as PhoenixBackend reads a FaultField), then clear; its
  // temperature reads 0 from the State 500 ms after it (0 at once if none),
  // as the RoboRIO reports a stale temperature signal. The robot counts both
  // from the signal's last frame, which is older than that State (the
  // temperature's by up to 250 ms at its 4 Hz), so it can clear the bits and
  // read 0 that much sooner. A connected device
  // carries its injected ages unchanged. Any other device carries zero
  // values. Every device of that node named `device` is affected, whatever
  // its kind; an unknown name throws std::invalid_argument.
  void set_connected(std::string_view node, std::string_view device,
                     bool connected);
  // A device reset, as the gateway reports one: the next state counts it in
  // device_reset_count, and that state and the one after mask it (valid ==
  // false) with what the gateway masks along with it: its followers and the
  // motors it feeds as a remote CANcoder. Applies to the motor, CANcoder,
  // gyro, CANrange or CANdle of the node so named; throws
  // std::invalid_argument when there is none (an unknown name, or only another
  // kind of device).
  void reset_device(std::string_view node, std::string_view device);
  // The next `count` gateway ticks happen (their sequence numbers are used)
  // but their States, Driver Station packets and /hw/status go nowhere, as
  // over a link outage. Each lost tick still observes the Driver Station mode,
  // as the RoboRIO does, so a mode change inside the outage starts a new
  // generation on the next delivered packet.
  void lose_states(int count);
  // A RoboRIO reboot: every output goes neutral until a node sends a request
  // built from a State of the new boot, later states and Driver Station
  // packets carry a new boot id, the tick sequence and device reset count
  // start over, and the Driver Station mode generation restarts. Unlike a
  // rebooted Gateway + SimBackend (which re-runs Configure and restarts every
  // device at SimMotorStartRot / SimSensorStartRot), feedback and the gateway
  // clock carry on without Configure, except that a device disconnected since
  // before the reboot has had no frame this boot (set_connected).
  void reboot();

  // The Driver Station packet to forward from now on, stamped with its
  // tick's state sample time on the gateway clock (set_gateway_clock), and
  // with its mode generation by one driver_station::ModeTracker, as the Rio's
  // sampler does.
  void set_driver_station(const driver_station::DriverStationData& data);
  // Stops forwarding: the Driver Station goes silent, as when its link
  // drops, while /hw/state keeps coming.
  void stop_driver_station();

  // Raw outputs: the last value explicitly requested for each device
  // (neutral, false and no pulse before any). Timeout, omission from a later
  // request, and disable do not change these inspection values. A PWM
  // output's is the pulse its last request asked for (0 is the centre
  // pulse), nullopt when that request asked for no pulse or none carried it.
  hardware::MotorRequest motor_request(std::string_view node,
                                       std::string_view device) const;
  bool digital_output(std::string_view node, std::string_view device) const;
  std::optional<double> pwm(std::string_view node,
                            std::string_view device) const;
  hardware::LedRequest led(std::string_view node,
                           std::string_view device) const;

  // Applied outputs after per-node expiry, the gateway's merged-observation
  // check, omitted-output neutralization, follower resolution and the
  // enabled gate. Inspecting
  // outputs never refreshes a request. A PWM output's is nullopt while it
  // sends no pulse, its neutral.
  hardware::MotorRequest applied_motor(std::string_view node,
                                       std::string_view device) const;
  bool applied_digital_output(std::string_view node,
                              std::string_view device) const;
  std::optional<double> applied_pwm(std::string_view node,
                                    std::string_view device) const;
  hardware::LedRequest applied_led(std::string_view node,
                                   std::string_view device) const;

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;  // the Sim's periodic callback holds a weak_ptr
};

// A Driver Station packet with `flags` (driver_station::kEnabled,
// kTeleop, ...) plus kDsAttached, and no joysticks:
//   hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
driver_station::DriverStationData DsPacket(std::uint32_t flags);

// Target lanes, as a producer node writes them (talos::TargetLane).
//   PublishTarget(sim, "shooter", "teleop", shooter::ShooterTarget{60.0});
//   ReleaseTarget<shooter::ShooterTarget>(sim, "shooter", "teleop");
//   LatestTarget<demo::ElevatorGoal>(sim, "elevator", "superstructure");
// Envelopes go through the same encoder TargetLane uses, stamped with
// DriverStationGeneration(sim): what a producer that has drained the latest
// Driver Station packet stamps. To stand in for a producer that has not (a
// target queued from an earlier mode, or a stale Driver Station view), pass
// the generation explicitly:
//   const std::uint64_t before = DriverStationGeneration(sim);
//   ... change mode ...
//   PublishTarget(sim, "shooter", "teleop", shooter::ShooterTarget{60.0},
//                 before);
//
// The mode generation of the newest packet on /hw/state/driver_station: its
// mode_since_us when its flags name a mode, 0 when they do not or there has
// been none.
std::uint64_t DriverStationGeneration(const Sim& sim);
void PublishTargetRaw(Sim& sim, std::string_view subsystem,
                      std::string_view source, const void* message,
                      std::size_t bytes, std::size_t alignment,
                      std::uint64_t mode_since_us);
// The newest envelope on the lane: its message copied into `out` and its
// header into `header`, or false when the lane has had none.
bool LatestTargetRaw(const Sim& sim, std::string_view subsystem,
                     std::string_view source, void* out, std::size_t bytes,
                     std::size_t alignment,
                     detail::TargetEnvelopeHeader& header);

template <Message M>
void PublishTarget(Sim& sim, std::string_view subsystem,
                   std::string_view source, const M& message,
                   std::uint64_t mode_since_us) {
  PublishTargetRaw(sim, subsystem, source, &message, sizeof(M), alignof(M),
                   mode_since_us);
}
template <Message M>
void PublishTarget(Sim& sim, std::string_view subsystem,
                   std::string_view source, const M& message) {
  PublishTarget(sim, subsystem, source, message, DriverStationGeneration(sim));
}
template <Message M>
void ReleaseTarget(Sim& sim, std::string_view subsystem,
                   std::string_view source) {
  PublishTargetRaw(sim, subsystem, source, nullptr, sizeof(M), alignof(M),
                   DriverStationGeneration(sim));
}
// The newest envelope on /<subsystem>/target/<source>, or nullopt.
template <Message M>
std::optional<TargetEnvelope<M>> LatestTarget(const Sim& sim,
                                              std::string_view subsystem,
                                              std::string_view source) {
  TargetEnvelope<M> envelope{};
  detail::TargetEnvelopeHeader header;
  if (!LatestTargetRaw(sim, subsystem, source, &envelope.message, sizeof(M),
                       alignof(M), header)) {
    return std::nullopt;
  }
  envelope.set_mode_since_us(header.mode_since_us);
  envelope.active = header.active ? 1 : 0;
  return envelope;
}

}  // namespace talos::testing
