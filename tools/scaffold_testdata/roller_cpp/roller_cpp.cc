#include "roller_cpp/roller_cpp.h"

#include "roller_cpp/topics.h"

namespace roller_cpp {

RollerCpp::RollerCpp(talos::Node& node)
    : roller_{node, "roller_cpp"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void RollerCpp::update() {
  // The mechanism drives only on this tick's request. Without a live target
  // (disabled, stale, released, another mode's lane) stop(): the motor goes
  // neutral rather than holding an old command.
  if (const Target* t = target_.get()) {
    roller_.set_goal(ToRollerCommand(t->command()));
  } else {
    roller_.stop();
  }
  roller_.update();
  state_.send(State{roller_.driving(), roller_.has_piece(),
                    roller_.sensor_connected(), ToPhase(roller_.phase()),
                    roller_.output_v()});
}

talos::mechanisms::RollerCommand RollerCpp::ToRollerCommand(Command command) {
  using RollerCommand = talos::mechanisms::RollerCommand;
  switch (command) {
    case Command::IDLE:
      return RollerCommand::kIdle;
    case Command::INTAKE:
      return RollerCommand::kIntake;
    case Command::EJECT:
      return RollerCommand::kEject;
    case Command::FEED:
      return RollerCommand::kFeed;
  }
  return RollerCommand::kIdle;
}

RollerCpp::Phase RollerCpp::ToPhase(talos::mechanisms::RollerPhase phase) {
  using RollerPhase = talos::mechanisms::RollerPhase;
  switch (phase) {
    case RollerPhase::kIdle:
      return Phase::IDLE;
    case RollerPhase::kIntaking:
      return Phase::INTAKING;
    case RollerPhase::kHolding:
      return Phase::HOLDING;
    case RollerPhase::kEjecting:
      return Phase::EJECTING;
    case RollerPhase::kFeeding:
      return Phase::FEEDING;
  }
  return Phase::IDLE;
}

}  // namespace roller_cpp
