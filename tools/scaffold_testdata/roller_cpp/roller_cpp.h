#pragma once

#include "roller_cpp/roller_cpp_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/mechanisms/roller_with_sensor.h"
#include "talOS/node/node.h"

namespace roller_cpp {

// Drives a roller with a piece sensor using talos::mechanisms::RollerWithSensor
// and reports what it did on /roller_cpp/state. Producers write lanes
// /roller_cpp/target/<source> with talos::TargetLane; the policy comes from
// [robot.targets] or the subsystem's [targets].
//
// Configured by the subsystem file: the motor [motors.roller_cpp], the piece
// sensor [digital_inputs.roller_cpp_sensor], and the parameter table
// [roller_cpp] (keys and units in talOS/mechanisms/roller_with_sensor.h).
class RollerCpp {
 public:
  using Command = RollerCppCommand;
  using Target = RollerCppTarget;
  using Phase = RollerCppPhase;
  using State = RollerCppState;

  explicit RollerCpp(talos::Node& node);

  void update();

 private:
  static talos::mechanisms::RollerCommand ToRollerCommand(Command command);
  static Phase ToPhase(talos::mechanisms::RollerPhase phase);

  talos::mechanisms::RollerWithSensor roller_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_;
};

}  // namespace roller_cpp
