#pragma once

#include "roller/roller_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace roller {

// Drives the motor at the velocity its target asks for and reports what it
// did on /roller/state. Gains live in the robot config, slot0 of
// [motors.roller_motor]; the motor controller closes the velocity loop
// onboard. For at_speed readiness or spin-down limiting, see
// talOS/mechanisms/velocity_mechanism.h.
//
// Nothing asks yet. A teleop or autonomous producer writes its own lane,
// /roller/target/<source>, with talos::TargetLane; talos::Target
// picks the live lane by the policy in [robot.targets] or the subsystem's
// [targets].
class Roller {
 public:
  using Target = RollerTarget;
  using State = RollerState;

  explicit Roller(talos::Node& node);

  void update();

 private:
  talos::Motor motor_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_;
};

}  // namespace roller
