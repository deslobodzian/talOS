#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/target.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using talos::testing::Sim;

struct LiftNode {
  explicit LiftNode(Node& node)
      : target_{node},
        state_pub_{node.publish<control::PositionState>("state")} {}
  void update() { (void)target_.get(); }
  Target<control::PositionTarget> target_;
  Publisher<control::PositionState> state_pub_;
};

struct SpecDrivenPlanner {
  static inline std::vector<DynamicActionSpec> next_specs;
  explicit SpecDrivenPlanner(Node& node) : actions{node, next_specs} {}
  void update() {}
  DynamicActions actions;
};

DynamicActionSpec RaiseAction() {
  DynamicActionSpec spec;
  spec.name = "raise";
  spec.subsystem = "lift";
  spec.source = "auto";
  spec.target = {{"position_rot", 2.5}};
  return spec;
}

void ExpectRefusedTeleop(std::string_view toml) {
  Sim sim = Sim::FromToml(toml);
  sim.add<LiftNode>("lift");
  SpecDrivenPlanner::next_specs = {RaiseAction()};
  try {
    sim.add<SpecDrivenPlanner>("planner");
    FAIL() << "expected std::invalid_argument refusing teleop lane collision";
  } catch (const std::invalid_argument& e) {
    const std::string_view what = e.what();
    EXPECT_NE(what.find("OperatorArming"), std::string_view::npos) << what;
    EXPECT_NE(what.find("REQ-SAFE-14"), std::string_view::npos) << what;
  }
}

// REQ-SAFE-14: DynamicActions refuses target lanes that collide with a
// subsystem's teleop target lane after ShmObjectName normalization (both
// remapped teleop lanes with dot/slash-colliding spellings and caller remaps
// colliding with direct or remapped teleop lanes).
TEST(DynamicActionsTeleopTest, RefusesShmNormalizedTeleopLaneCollisions) {
  // Target-subsystem remap: `auto` -> `/lift/target/routine`, while `teleop`
  // maps to a different string spelling with the exact same ShmObjectName.
  for (const std::string_view teleop_alias : {
           "/lift.target.routine",
           "//lift/target/routine",
           "/lift/target.routine",
           "/lift.target/routine",
       }) {
    SCOPED_TRACE(teleop_alias);
    const std::string toml = std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/routine"
"/lift/target/teleop" = ")"} +
                             std::string{teleop_alias} + R"("
[subsystems.planner]
)";
    ExpectRefusedTeleop(toml);
  }

  // Caller remap: `lift` moves `teleop` to `/lift.target.routine`, and
  // `planner` remaps `/lift/target/auto` to `/lift/target/routine` (same SHM
  // segment).
  ExpectRefusedTeleop(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/teleop" = "/lift.target.routine"
[subsystems.planner.remap]
"/lift/target/auto" = "/lift/target/routine"
)");

  // Caller remap: `planner` remaps `/lift/target/auto` to a dot/slash-colliding
  // spelling of `/lift/target/teleop`.
  for (const std::string_view colliding_teleop : {
           "/lift.target.teleop",
           "//lift/target/teleop",
       }) {
    SCOPED_TRACE(colliding_teleop);
    const std::string toml = std::string{R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift]
[subsystems.planner.remap]
"/lift/target/auto" = ")"} + std::string{colliding_teleop} +
                             "\"\n";
    ExpectRefusedTeleop(toml);
  }
}

}  // namespace
}  // namespace talos
