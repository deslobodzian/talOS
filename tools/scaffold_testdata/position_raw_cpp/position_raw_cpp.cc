#include "position_raw_cpp/position_raw_cpp.h"

#include <algorithm>
#include <cmath>

#include "position_raw_cpp/topics.h"

namespace position_raw_cpp {

PositionRawCpp::PositionRawCpp(talos::Node& node)
    : motor_{node, "position_raw_cpp"},
      home_{node, "position_raw_cpp_home"},
      ds_{node},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void PositionRawCpp::update() {
  // The switch reads false when closed, true when open.
  const bool on_switch = home_.connected() && !home_.get();
  const bool off_switch = home_.connected() && home_.get();
  // Zero on the switch once the motor is at rest, so the first move does
  // not start at homing speed.
  if (!motor_.zeroed() && on_switch && std::abs(motor_.velocity()) < kRestRps) {
    motor_.rezero(0.0);
  }
  if (motor_.zeroed()) {
    push_ticks_ = 0;  // homed: a later re-home pushes from zero
    if (off_switch) left_switch_ = true;
  } else {
    left_switch_ = false;  // a dropped zero homes and checks again
  }
  // Only a Driver Station that reports disabled clears a failure: not a
  // release, a stale lane or a feedback blip, any of which would otherwise
  // start another push into the stop.
  if (ds_.connected() && !ds_.enabled()) {
    failed_ = false;
    push_ticks_ = 0;
  }
  // Still closed after the first move off it: the switch is stuck, or the
  // zero is wrong. Stop before the move reaches kHomeMarginRot.
  if (motor_.zeroed() && !left_switch_ &&
      motor_.position() > kHomeMarginRot - kToleranceRot) {
    failed_ = true;
  }
  const Target* t = target_.get();  // null: disabled, stale or released
  const bool live = t != nullptr && motor_.connected() &&
                    std::isfinite(t->position_rot()) && !failed_;
  bool drove = false;
  double goal = 0.0;
  if (live && motor_.zeroed()) {
    // Until the switch has opened, no farther than kHomeMarginRot.
    const double top = left_switch_ ? kMaxRot : kHomeMarginRot;
    goal = std::clamp(t->position_rot(), 0.0, top);
    motor_.set_motion_magic(goal);
    drove = true;
  } else if (live && !on_switch) {
    // The push is bounded: a switch that never closes (a cut wire reads
    // open) would otherwise push into the stop while the button is held.
    // The bound counts every push since the last zero or disable, so
    // releasing and pressing again does not start a new one.
    if (++push_ticks_ > kMaxPushTicks) {
      failed_ = true;  // pushed long enough to cross the travel: no switch
    } else {
      motor_.set_voltage(kHomingVolts);  // toward the switch
      drove = true;
    }
  }
  // Otherwise nothing is set and the flush sends neutral.
  const bool at_goal = drove && motor_.zeroed() &&
                       std::abs(motor_.position() - goal) < kToleranceRot;
  Homing homing = motor_.zeroed() ? Homing::HOMED : Homing::HOMING;
  if (failed_) homing = Homing::FAILED;
  state_.send(
      State{drove, motor_.position(), motor_.connected(), at_goal, homing});
}

}  // namespace position_raw_cpp
