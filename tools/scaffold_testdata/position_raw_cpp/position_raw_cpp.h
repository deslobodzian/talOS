#pragma once

#include "position_raw_cpp/position_raw_cpp_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace position_raw_cpp {

// Drives the mechanism to the position its target asks for and reports
// what it did on /position_raw_cpp/state. Producers write lanes
// /position_raw_cpp/target/<source> with talos::TargetLane; the
// policy comes from [robot.targets] or the subsystem's [targets].
//
// Every line of the control is in position_raw_cpp.cc: it homes on the switch
// position_raw_cpp_home, then runs Motion Magic inside a fixed travel.
// Positions count from that switch, not from where the motor powered on.
// Until the switch has zeroed the motor, and again after a motor reset or a
// RoboRIO reboot drops that zero, a live goal pushes toward the switch at
// kHomingVolts instead. A push that runs past its bound, or the switch still
// reading closed after the first move off it, latches FAILED, neutral, until
// the Driver Station reports disabled. docs/BRINGUP.md in the talos
// repository covers bring-up and safety checks for the mechanism.
class PositionRawCpp {
 public:
  using Target = PositionRawCppTarget;
  using State = PositionRawCppState;
  using Homing = PositionRawCppHoming;

  // PLACEHOLDER values, sized for the simulation new_subsystem's `Next:`
  // describes. Set each for your mechanism before the robot drives it.
  //
  // Travel above the switch, in rotations: goals clamp to 0..kMaxRot.
  // Measure it on the mechanism.
  static constexpr double kMaxRot = 2.0;
  // The homing push, in volts; negative drives toward the switch. Keep it
  // low: with the motor's stator_limit_a it bounds how hard the push meets
  // the stop. Check its direction before the first enable.
  static constexpr double kHomingVolts = -0.5;
  // The push bound, in ticks of the subsystem's period_us: time a push
  // across the full travel at kHomingVolts and allow about twice that.
  // 50 ticks is 1 s at period_us = 20000.
  static constexpr int kMaxPushTicks = 50;
  // The switch must read open by here after each zero, in rotations: the
  // distance from the zero at which it reliably opens, plus a little. Keep
  // it small: from a wrong zero the mechanism can still move this far.
  static constexpr double kHomeMarginRot = 0.15;
  // Within this of the goal, /position_raw_cpp/state reports at_goal.
  static constexpr double kToleranceRot = 0.05;
  // Slower than this the motor is at rest, and the switch may zero it.
  static constexpr double kRestRps = 0.05;

  explicit PositionRawCpp(talos::Node& node);

  void update();

 private:
  talos::Motor motor_;
  talos::DigitalInput home_;
  talos::DriverStation ds_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_;
  bool failed_ = false;
  bool left_switch_ = false;
  int push_ticks_ = 0;
};

}  // namespace position_raw_cpp
