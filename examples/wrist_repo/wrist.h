#pragma once

#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "wrist/wrist_message_generated.h"

namespace wrist {

// Drives the motor at the velocity its target asks for and reports what it
// did on /wrist/state. Gains live in the robot config, slot0 of
// [motors.wrist_motor]; the motor controller closes the velocity loop
// onboard. For at_speed readiness or spin-down limiting, see
// talOS/mechanisms/velocity_mechanism.h.
//
// Nothing asks yet. A teleop or autonomous producer writes its own lane,
// /wrist/target/<source>, with talos::TargetLane; talos::Target
// picks the live lane by the policy in [robot.targets] or the subsystem's
// [targets].
class Wrist {
 public:
  using Target = WristTarget;
  using State = WristState;

  explicit Wrist(talos::Node& node);

  void update();

 private:
  talos::Motor motor_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_;
};

}  // namespace wrist
