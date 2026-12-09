#include "position_cpp/position_cpp.h"

#include "position_cpp/topics.h"

namespace position_cpp {

PositionCpp::PositionCpp(talos::Node& node)
    : mechanism_{node, "position_cpp"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void PositionCpp::update() {
  // The mechanism drives only on this tick's request. Without a live
  // target (disabled, stale, released, another mode's lane) stop(): the
  // motor goes neutral rather than holding an old goal.
  if (const Target* t = target_.get()) {
    mechanism_.set_goal(t->position_rot());  // homes first; NaN: neutral
  } else {
    mechanism_.stop();
  }
  mechanism_.update();
  state_.send(State{mechanism_.driving(), mechanism_.position_rot(),
                    mechanism_.connected(), mechanism_.at_goal(),
                    HomingState()});
}

PositionCpp::Homing PositionCpp::HomingState() const {
  using Phase = talos::mechanisms::PositionPhase;
  if (mechanism_.phase() == Phase::kFaulted) return Homing::FAILED;
  return mechanism_.homed() ? Homing::HOMED : Homing::HOMING;
}

}  // namespace position_cpp
