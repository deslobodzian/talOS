#pragma once

// talos::mechanisms::VelocityMechanism: one motor held at a velocity on its
// controller's velocity loop. A flywheel, roller or conveyor, configured
// rather than written.
//
//   explicit Shooter(talos::Node& node)
//       : flywheel_{node, "flywheel"}, target_{node},
//         state_{node.publish<control::VelocityState>("state")} {}
//   void update() {
//     if (const control::VelocityTarget* t = target_.get()) {
//       flywheel_.set_goal(t->velocity_rps(), t->feedforward_v());
//     } else {
//       flywheel_.stop();
//     }
//     flywheel_.update();
//     state_.send(flywheel_.state());  // flywheel_.at_speed() for a feeder
//   }
//
// The motor is [motors.<name>]; the parameters are the [<name>] table
// (talOS/mechanisms/README.md). Velocities are mechanism rotations per
// second; goals clamp to the motor's own max_velocity_rps.
//
// set_goal() and stop() are this tick's request, accepted only inside the
// node's update() (std::logic_error otherwise) and consumed by this tick's
// update(); a tick without set_goal() drives nothing and the devices layer
// sends neutral (the motor coasts or brakes as its `brake` config says), and
// a request whose tick ended without update() is dropped. Call set_goal() only
// with a live talos::Target. spin_down_rps2 limits how fast a *live* goal
// winds down; losing the goal is neutral at once, and the first goal after a
// tick that drove nothing, more than two node periods after the last driving
// tick (a stalled node), or an advance of HardwareLink::output_interruptions()
// (a gateway neutral or owner timeout) winds down from the measured velocity
// if that sample is finite and at most ReadinessAgeBound old at the tick (its
// Motor::velocity_age plus HardwareLink::age); otherwise that tick drives
// nothing (neutral) and the next tries again. After such a gap or interruption
// the tick steps one node period's worth toward the goal from the measured
// velocity, so a node whose ticks are persistently that far apart still winds
// down.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/tuning.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"
#include "talOS/units/units.h"

namespace talos::mechanisms {

enum class VelocityPhase : std::uint8_t {
  kStopped,     // drove nothing this tick (neutral)
  kSpinningUp,  // driving, not at speed
  kAtSpeed,     // see at_speed()
};

class VelocityMechanism {
 public:
  // A goal this small is "stop": never at speed.
  static constexpr double kTargetEpsilonRps = 1e-3;

  // Opens [motors.<name>] and reads [<name>]. Throws std::invalid_argument,
  // naming the key, on an invalid parameter.
  VelocityMechanism(Node& node, std::string_view name);

  // This tick's request (the last call before update() wins). A non-finite
  // value drives nothing.
  void set_goal(double velocity_rps, double feedforward_v = 0);
  // The same goal with units: set_goal(3000_rpm).
  void set_goal(units::turns_per_second_t velocity,
                units::volt_t feedforward = units::volt_t{0}) {
    set_goal(velocity.value(), feedforward.value());
  }
  void stop();

  // Applies this tick's request. Call once from the owning node's update().
  void update();

  VelocityPhase phase() const { return phase_; }
  // Entered after at_speed_entry_tick_count consecutive ticks within
  // at_speed_entry_rps of the clamped goal; kept while within the exit band,
  // max(at_speed_entry_rps, at_speed_exit_frac * |goal|); lost when the
  // error leaves it, the clamped goal changes by more than
  // kTargetEpsilonRps, the goal stops, a driving tick comes more than two
  // node periods after the last (a stalled node), or
  // HardwareLink::output_interruptions() advances (a gateway neutral or owner
  // timeout), which counts as the first entry tick again. A tick
  // counts only on a recent velocity sample at this tick:
  // Motor::velocity_age() plus HardwareLink::age() (known without the bridge's
  // clock mapping) at most ReadinessAgeBound (four status periods). Any other
  // sample, an unknown age included, loses at_speed and restarts the entry
  // count, so a velocity frozen by a CAN or link gap, which the gateway keeps
  // valid up to command_timeout_us, does not hold it.
  bool at_speed() const { return phase_ == VelocityPhase::kAtSpeed; }
  bool driving() const { return driving_; }
  bool connected() const { return connected_; }
  units::turns_per_second_t velocity() const {
    return units::turns_per_second_t{velocity_rps_};
  }
  double velocity_rps() const { return velocity_rps_; }
  // The goal this tick after the max_velocity_rps clamp (0 when stopped),
  // and what went to the motor after the spin-down limit.
  double goal_rps() const { return goal_rps_; }
  double commanded_rps() const { return commanded_rps_; }

  // For /<sub>/state: velocity, requested = goal_rps(), current, enabled =
  // driving(), connected().
  control::VelocityState state() const;

 private:
  void readiness(double requested_rps, bool after_gap_or_interruption);
  bool velocity_recent() const;

  Node* node_;
  ForgottenUpdateCheck forgotten_update_;
  std::string label_;  // "VelocityMechanism '<name>'", for errors
  Motor motor_;
  const HardwareLink* link_;
  Duration velocity_age_bound_;  // ReadinessAgeBound of [robot] status_hz
  Duration period_;              // the node's period: a restart's one step
  // The longest gap since the last driving tick a spin-down ramp continues
  // across: ObservationGap, two of the node's periods, at most the bridge's
  // owner timeout (command_timeout_us / 2 for every actuator owner the
  // config accepts, whose period_us is at most a quarter of it).
  Duration ramp_gap_;

  double max_rps_{0};
  TunableDouble entry_rps_;
  TunableDouble exit_frac_;
  int entry_tick_count_{1};
  TunableDouble spin_down_rps2_;
  int slot_{0};

  bool requested_{false};
  double request_rps_{0};
  double request_ff_v_{0};
  std::uint64_t request_tick_{0};  // node.tick() of the update() it came from

  VelocityPhase phase_{VelocityPhase::kStopped};
  bool driving_{false};
  bool connected_{false};
  bool velocity_recent_{false};
  double velocity_rps_{0};
  double current_a_{0};
  double goal_rps_{0};
  double commanded_rps_{0};
  double readiness_goal_rps_{0};  // the clamped goal readiness counts toward
  int entry_ticks_{0};
  double last_commanded_rps_{0};
  std::optional<Time> last_drive_;  // when the last driving tick ran
  std::uint64_t last_drive_interruptions_{0};
};

}  // namespace talos::mechanisms
