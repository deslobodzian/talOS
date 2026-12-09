#include "gripper/gripper.h"

#include <cmath>

#include "gripper/topics.h"

namespace gripper {

Gripper::Gripper(talos::Node& node)
    : motor_{node, "gripper_motor"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void Gripper::update() {
  const Target* t = target_.get();  // null: disabled, stale or released
  const bool drive =
      t != nullptr && motor_.connected() && std::isfinite(t->velocity_rps());
  // Otherwise nothing is set and the flush sends neutral.
  if (drive) motor_.set_velocity(t->velocity_rps());
  state_.send(State{drive, motor_.velocity(), motor_.connected()});
}

}  // namespace gripper
