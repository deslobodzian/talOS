// The rig on the stepped simulator (talOS/simulation/mujoco/stepped_sim.h): two
// rollers, and an operator that spins the flywheel up in TELEOP, then feeds it.

#include <chrono>
#include <cmath>
#include <optional>
#include <string>

#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "stepped_rig/stepped_rig_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "talOS/simulation/mujoco/stepped_sim.h"

namespace {

using stepped_rig::RollerTarget;

// examples/mujoco_rig's speeds.
constexpr double kFlywheelRps = 43.0;
constexpr double kFeederRps = 30.0;
constexpr std::chrono::seconds kSpinUp{3};

class Roller {
 public:
  explicit Roller(talos::Node& node)
      : motor_{node, std::string{node.name()} + "_motor"}, target_{node} {}

  void update() {
    const RollerTarget* target = target_.get();
    if (target != nullptr && std::isfinite(target->velocity_rps())) {
      motor_.set_velocity(target->velocity_rps());
    }
  }

 private:
  talos::Motor motor_;
  talos::Target<RollerTarget> target_;
};

class Operator {
 public:
  explicit Operator(talos::Node& node)
      : node_{node},
        arming_{node},
        flywheel_{node, "flywheel", "teleop", arming_},
        feeder_{node, "feeder", "teleop", arming_},
        match_{node.subscribe<sim::MatchState>(sim::topics::kMatchState)} {}

  void update() {
    // At rest on the tick that arms it, as an operator's hands are.
    if (!arming_.evaluate(!arming_.armed()) ||
        match_.value().period() != sim::MatchPeriod::Teleop) {
      return;
    }
    if (!started_) started_ = node_.now();
    flywheel_.send(RollerTarget{kFlywheelRps});
    if (node_.now() - *started_ >= kSpinUp) {
      feeder_.send(RollerTarget{kFeederRps});
    }
  }

 private:
  talos::Node& node_;
  talos::OperatorArming arming_;
  talos::TargetLane<RollerTarget> flywheel_;
  talos::TargetLane<RollerTarget> feeder_;
  talos::Subscription<sim::MatchState> match_;
  std::optional<talos::Time> started_;
};

}  // namespace

int main(int argc, char** argv) {
  using talos::simulation::mujoco::Host;
  return talos::simulation::mujoco::RunSteppedSim(
      argc, argv,
      {.source_repository = BAZEL_CURRENT_REPOSITORY,
       .default_field_rlocation = TALOS_MUJOCO_DEFAULT_FIELD,
       .make_rules = &talos::simulation::mujoco::MakeGatewayGameRules,
       .nodes = {Host<Operator>("teleop"), Host<Roller>("flywheel"),
                 Host<Roller>("feeder")},
       .finished = {},
       .seeds = {}});
}
