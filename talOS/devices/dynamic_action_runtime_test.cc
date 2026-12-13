#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "geometry/geometry_generated.h"
#include "schema_test/shapes_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/dynamic_action_test_support.h"
#include "talOS/devices/target.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using dynamic_action_test_support::DsWithFlags;
using dynamic_action_test_support::kAutoEnabled;
using dynamic_action_test_support::kBaseToml;
using dynamic_action_test_support::kDisabled;
using dynamic_action_test_support::kTeleopEnabled;
using dynamic_action_test_support::MakeMixedAction;
using dynamic_action_test_support::MakeRollerAction;
using dynamic_action_test_support::SpecDrivenPlanner;
using dynamic_action_test_support::SubsystemNode;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

// REQ-DEV-03, REQ-SAFE-13: binds multiple actions sharing one lane, encodes
// rich structs (bool, double, float, enums, uint, nested struct), stamps the
// producer's mode generation on TargetEnvelope, and respects mode/release
// gating on the consumer Target<M>.
TEST(DynamicActionsTest, SharedLaneRichStructEncodingAndRelease) {
  Sim sim = Sim::FromToml(kBaseToml);
  auto& mech = sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>(
      "mechanism");
  auto& roller =
      sim.add<SubsystemNode<control::VelocityTarget, control::VelocityState>>(
          "roller");

  SpecDrivenPlanner::next_specs = {
      MakeMixedAction("pose_high", true, 3.5, "TOP", 42, "HIGH", 1.25, 0.75),
      MakeMixedAction("pose_low", false, -1.25, "BOTTOM", 7, "LOW", -0.5, 0.25),
      MakeRollerAction("spin", 60.0, 1.5),
  };
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  EXPECT_TRUE(detail::NodeAccess::reads_graph(sim.node("planner")));
  EXPECT_TRUE(planner.actions.bound());
  EXPECT_EQ(planner.actions.action_count(), 3u);
  EXPECT_EQ(planner.actions.lane_count(), 2u);
  EXPECT_EQ(planner.actions.lane_of(0), 0u);
  EXPECT_EQ(planner.actions.lane_of(1), 0u);
  EXPECT_EQ(planner.actions.lane_of(2), 1u);
  EXPECT_EQ(planner.actions.find_action("pose_high"),
            std::optional<std::size_t>{0});
  EXPECT_EQ(planner.actions.find_action("pose_low"),
            std::optional<std::size_t>{1});
  EXPECT_EQ(planner.actions.find_action("spin"), std::optional<std::size_t>{2});
  EXPECT_EQ(planner.actions.find_action("missing"), std::nullopt);
  EXPECT_EQ(planner.actions.find_lane("mechanism", "auto"),
            std::optional<std::size_t>{0});
  EXPECT_EQ(planner.actions.find_lane("roller", "auto"),
            std::optional<std::size_t>{1});
  EXPECT_EQ(planner.actions.find_lane("roller", "teleop"), std::nullopt);

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsWithFlags(kAutoEnabled));

  // Send action 0 ("pose_high") and action 2 ("spin").
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(0));
    EXPECT_TRUE(a.send(2));
  };
  sim.step(60ms);

  ASSERT_TRUE(mech.seen.has_value());
  EXPECT_EQ(mech.source, "auto");
  EXPECT_TRUE(mech.seen->flag());
  EXPECT_DOUBLE_EQ(mech.seen->position_m(), 3.5);
  EXPECT_EQ(mech.seen->level(), schema_test::Level::TOP);
  EXPECT_EQ(mech.seen->sample_count(), 42u);
  EXPECT_EQ(mech.seen->inner().mode(), schema_test::Mode::HIGH);
  EXPECT_FLOAT_EQ(mech.seen->inner().offset_m(), 1.25f);
  EXPECT_FLOAT_EQ(mech.seen->speed_frac(), 0.75f);

  const auto env =
      testing::LatestTarget<schema_test::Mixed>(sim, "mechanism", "auto");
  ASSERT_TRUE(env.has_value());
  EXPECT_EQ(env->active, 1u);
  EXPECT_EQ(env->mode_since_us(), testing::DriverStationGeneration(sim));

  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 60.0);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), 1.5);

  // Switch the shared mechanism lane to action 1 ("pose_low").
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(1));
    EXPECT_TRUE(a.send(2));
  };
  sim.step(40ms);
  ASSERT_TRUE(mech.seen.has_value());
  EXPECT_FALSE(mech.seen->flag());
  EXPECT_DOUBLE_EQ(mech.seen->position_m(), -1.25);
  EXPECT_EQ(mech.seen->level(), schema_test::Level::BOTTOM);
  EXPECT_EQ(mech.seen->sample_count(), 7u);
  EXPECT_EQ(mech.seen->inner().mode(), schema_test::Mode::LOW);
  EXPECT_FLOAT_EQ(mech.seen->inner().offset_m(), -0.5f);
  EXPECT_FLOAT_EQ(mech.seen->speed_frac(), 0.25f);

  // release_action(0) releases the shared lane (even though action 1 sent last)
  // while roller keeps driving.
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.release_action(0));
    EXPECT_TRUE(a.send(2));
  };
  sim.step(40ms);
  EXPECT_FALSE(mech.seen.has_value());
  const auto released_env =
      testing::LatestTarget<schema_test::Mixed>(sim, "mechanism", "auto");
  ASSERT_TRUE(released_env.has_value());
  EXPECT_EQ(released_env->active, 0u);
  ASSERT_TRUE(roller.seen.has_value());

  // Re-engage both, then release_lane(1) clears only roller.
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(0));
    EXPECT_TRUE(a.release_lane(1));
  };
  sim.step(40ms);
  EXPECT_TRUE(mech.seen.has_value());
  EXPECT_FALSE(roller.seen.has_value());

  // Re-engage both, then release_all() clears every lane.
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(0));
    EXPECT_TRUE(a.send(2));
  };
  sim.step(40ms);
  ASSERT_TRUE(mech.seen.has_value());
  ASSERT_TRUE(roller.seen.has_value());

  planner.step_fn = [](DynamicActions& a) { a.release_all(); };
  sim.step(40ms);
  EXPECT_FALSE(mech.seen.has_value());
  EXPECT_FALSE(roller.seen.has_value());

  // Mode gating: when DS switches to disabled or teleop, autonomous lane
  // drives nothing on the consumer Target<M>.
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(0));
    EXPECT_TRUE(a.send(2));
  };
  hw.set_driver_station(DsWithFlags(kTeleopEnabled));
  sim.step(40ms);
  EXPECT_FALSE(mech.seen.has_value());
  EXPECT_FALSE(roller.seen.has_value());

  hw.enable(false);
  hw.set_driver_station(DsWithFlags(kDisabled));
  sim.step(40ms);
  EXPECT_FALSE(mech.seen.has_value());
  EXPECT_FALSE(roller.seen.has_value());
  const auto disabled_env =
      testing::LatestTarget<schema_test::Mixed>(sim, "mechanism", "auto");
  ASSERT_TRUE(disabled_env.has_value());
  EXPECT_EQ(disabled_env->mode_since_us(), 0u);
}

// REQ-DEV-03, REQ-SAFE-13: `until` evaluates kEquals, kNotEquals, kAtLeast,
// kAtMost across bool, enum, uint, double, and nested float fields; rejects
// NaN; deduplicates watched topics; and returns false when watched topic is
// absent or stale past command_timeout_us.
TEST(DynamicActionsTest, UntilEvaluatesAllTypesAndFreshness) {
  Sim sim = Sim::FromToml(kBaseToml);
  auto& mech = sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>(
      "mechanism");
  mech.publish_state = false;  // start absent so we observe pre-publish false
  mech.publish_status = true;

  SpecDrivenPlanner::next_specs = {
      // 0: bool == true (default /mechanism/state)
      MakeMixedAction(
          "wait_flag_eq", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
          DynamicUntilSpec{
              .field = "flag", .op = DynamicCompareOp::kEquals, .value = true}),
      // 1: bool != true
      MakeMixedAction("wait_flag_ne", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "flag",
                                       .op = DynamicCompareOp::kNotEquals,
                                       .value = true}),
      // 2: signed enum == TOP
      MakeMixedAction("wait_enum_eq", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "level",
                                       .op = DynamicCompareOp::kEquals,
                                       .value = std::string{"TOP"}}),
      // 3: nested ubyte enum != OFF
      MakeMixedAction("wait_nested_enum_ne", true, 0.0, "NONE", 0, "OFF", 0.0,
                      0.0,
                      DynamicUntilSpec{.field = "inner/mode",
                                       .op = DynamicCompareOp::kNotEquals,
                                       .value = std::string{"OFF"}}),
      // 4: uint >= 10
      MakeMixedAction("wait_count_ge", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "sample_count",
                                       .op = DynamicCompareOp::kAtLeast,
                                       .value = std::int64_t{10}}),
      // 5: uint <= 5
      MakeMixedAction("wait_count_le", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "sample_count",
                                       .op = DynamicCompareOp::kAtMost,
                                       .value = std::int64_t{5}}),
      // 6: double >= 2.5
      MakeMixedAction("wait_pos_ge", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "position_m",
                                       .op = DynamicCompareOp::kAtLeast,
                                       .value = 2.5}),
      // 7: double != 0.0
      MakeMixedAction("wait_pos_ne", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "position_m",
                                       .op = DynamicCompareOp::kNotEquals,
                                       .value = 0.0}),
      // 8: nested float <= 0.3 (exact float comparison boundary)
      MakeMixedAction("wait_offset_le", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "inner/offset_m",
                                       .op = DynamicCompareOp::kAtMost,
                                       .value = 0.3}),
      // 9: explicit custom topic /mechanism/status
      MakeMixedAction("wait_custom_topic", true, 0.0, "NONE", 0, "OFF", 0.0,
                      0.0,
                      DynamicUntilSpec{.topic = "/mechanism/status",
                                       .field = "flag",
                                       .op = DynamicCompareOp::kEquals,
                                       .value = true}),
      // 10: uint == 10 and double == 2.5
      MakeMixedAction("wait_count_eq", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "sample_count",
                                       .op = DynamicCompareOp::kEquals,
                                       .value = std::int64_t{10}}),
      MakeMixedAction("wait_pos_eq", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "position_m",
                                       .op = DynamicCompareOp::kEquals,
                                       .value = 2.5}),
      // 12: action without until
      MakeMixedAction("no_until", true, 0.0, "NONE", 0, "OFF", 0.0, 0.0),
  };
  auto& planner = sim.add<SpecDrivenPlanner>("planner");
  EXPECT_TRUE(planner.actions.has_until(0));
  EXPECT_FALSE(planner.actions.has_until(12));

  // Before /mechanism/state publishes, watches on it are neither fresh nor
  // satisfied, while /mechanism/status is fresh.
  sim.step(30ms);
  for (std::size_t i = 0; i < 9; ++i) {
    EXPECT_FALSE(planner.actions.until_fresh(i)) << "i=" << i;
    EXPECT_FALSE(planner.actions.until_satisfied(i)) << "i=" << i;
  }
  EXPECT_TRUE(planner.actions.until_fresh(9));
  EXPECT_FALSE(planner.actions.until_satisfied(9));
  EXPECT_FALSE(planner.actions.until_fresh(12));
  EXPECT_FALSE(planner.actions.until_satisfied(12));

  // Publish initial state: flag=false, level=BOTTOM, inner.mode=OFF, count=4,
  // pos=1.0, inner.offset_m=0.5.
  mech.publish_state = true;
  mech.state_to_publish =
      schema_test::Mixed{false,
                         1.0,
                         schema_test::Level::BOTTOM,
                         4u,
                         schema_test::Inner{schema_test::Mode::OFF, 0.5f},
                         0.0f};
  mech.status_to_publish =
      schema_test::Mixed{true,
                         0.0,
                         schema_test::Level::NONE,
                         0u,
                         schema_test::Inner{schema_test::Mode::OFF, 0.0f},
                         0.0f};
  sim.step(30ms);

  for (std::size_t i = 0; i < 12; ++i) {
    EXPECT_TRUE(planner.actions.until_fresh(i)) << "i=" << i;
  }
  EXPECT_FALSE(planner.actions.until_satisfied(0));   // flag == true
  EXPECT_TRUE(planner.actions.until_satisfied(1));    // flag != true
  EXPECT_FALSE(planner.actions.until_satisfied(2));   // level == TOP
  EXPECT_FALSE(planner.actions.until_satisfied(3));   // inner/mode != OFF
  EXPECT_FALSE(planner.actions.until_satisfied(4));   // count >= 10
  EXPECT_TRUE(planner.actions.until_satisfied(5));    // count <= 5
  EXPECT_FALSE(planner.actions.until_satisfied(6));   // pos >= 2.5
  EXPECT_TRUE(planner.actions.until_satisfied(7));    // pos != 0.0
  EXPECT_FALSE(planner.actions.until_satisfied(8));   // inner/offset_m <= 0.3
  EXPECT_TRUE(planner.actions.until_satisfied(9));    // status.flag == true
  EXPECT_FALSE(planner.actions.until_satisfied(10));  // count == 10
  EXPECT_FALSE(planner.actions.until_satisfied(11));  // pos == 2.5

  // Update state so the remaining conditions cross their thresholds.
  mech.state_to_publish =
      schema_test::Mixed{true,
                         2.5,
                         schema_test::Level::TOP,
                         10u,
                         schema_test::Inner{schema_test::Mode::HIGH, 0.3f},
                         0.0f};
  sim.step(30ms);

  EXPECT_TRUE(planner.actions.until_satisfied(0));   // flag == true
  EXPECT_FALSE(planner.actions.until_satisfied(1));  // flag != true
  EXPECT_TRUE(planner.actions.until_satisfied(2));   // level == TOP
  EXPECT_TRUE(planner.actions.until_satisfied(3));   // inner/mode != OFF
  EXPECT_TRUE(planner.actions.until_satisfied(4));   // count >= 10
  EXPECT_FALSE(planner.actions.until_satisfied(5));  // count <= 5
  EXPECT_TRUE(planner.actions.until_satisfied(6));   // pos >= 2.5
  EXPECT_TRUE(planner.actions.until_satisfied(7));   // pos != 0.0
  EXPECT_TRUE(planner.actions.until_satisfied(8));   // inner/offset_m <= 0.3
  EXPECT_TRUE(planner.actions.until_satisfied(10));  // count == 10
  EXPECT_TRUE(planner.actions.until_satisfied(11));  // pos == 2.5

  // NaN in live floating-point feedback satisfies NO comparator (even !=).
  mech.state_to_publish = schema_test::Mixed{
      true,
      std::numeric_limits<double>::quiet_NaN(),
      schema_test::Level::TOP,
      10u,
      schema_test::Inner{schema_test::Mode::HIGH,
                         std::numeric_limits<float>::quiet_NaN()},
      0.0f};
  sim.step(30ms);
  EXPECT_TRUE(planner.actions.until_fresh(6));
  EXPECT_FALSE(planner.actions.until_satisfied(6));
  EXPECT_FALSE(planner.actions.until_satisfied(7));
  EXPECT_FALSE(planner.actions.until_satisfied(8));

  // Restore satisfying state, then stop publishing past command_timeout_us
  // (100 ms): until_fresh and until_satisfied both drop to false.
  mech.state_to_publish =
      schema_test::Mixed{true,
                         3.0,
                         schema_test::Level::TOP,
                         12u,
                         schema_test::Inner{schema_test::Mode::HIGH, 0.1f},
                         0.0f};
  sim.step(30ms);
  ASSERT_TRUE(planner.actions.until_satisfied(0));

  mech.publish_state = false;
  sim.step(150ms);
  EXPECT_FALSE(planner.actions.until_fresh(0));
  EXPECT_FALSE(planner.actions.until_satisfied(0));
}

// REQ-DEV-03, REQ-SAFE-14: target-subsystem remaps on both target lanes and
// default `until` state topics bind, publish, trigger `until_satisfied`, and
// release cleanly; remaps moving a lane off its subsystem or onto a teleop
// lane fail closed, and caller remaps are validated against DeclaredGraph.
TEST(DynamicActionsTest, RemappedTargetLaneAndDefaultStateUntil) {
  constexpr const char* kRemapToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.lift]
period_us = 10000

[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/routine"
"/lift/state" = "/lift/state/actual"

[subsystems.planner]
period_us = 10000
)";

  Sim sim = Sim::FromToml(kRemapToml);
  auto& lift =
      sim.add<SubsystemNode<control::PositionTarget, control::PositionState>>(
          "lift");
  lift.state_to_publish =
      control::PositionState{0.5, 0.0, 0.0, true, false, true};

  DynamicActionSpec raise;
  raise.name = "raise";
  raise.subsystem = "lift";
  raise.source = "auto";
  raise.defaults = {{"feedforward_v", 0.25}};
  raise.target = {{"position_rot", 2.5}};
  raise.until = DynamicUntilSpec{
      .field = "position_rot",
      .op = DynamicCompareOp::kAtLeast,
      .value = 2.0,
  };
  SpecDrivenPlanner::next_specs = {raise};
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  EXPECT_TRUE(planner.actions.bound());
  EXPECT_EQ(planner.actions.find_lane("lift", "auto"),
            std::optional<std::size_t>{0});

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsWithFlags(kAutoEnabled));

  planner.step_fn = [](DynamicActions& a) { EXPECT_TRUE(a.send(0)); };
  sim.step(60ms);

  ASSERT_TRUE(lift.seen.has_value());
  EXPECT_EQ(lift.source, "auto");
  EXPECT_DOUBLE_EQ(lift.seen->position_rot(), 2.5);
  EXPECT_DOUBLE_EQ(lift.seen->feedforward_v(), 0.25);
  EXPECT_TRUE(planner.actions.until_fresh(0));
  EXPECT_FALSE(planner.actions.until_satisfied(0));

  lift.state_to_publish =
      control::PositionState{2.2, 0.0, 2.5, true, true, true};
  sim.step(30ms);
  EXPECT_TRUE(planner.actions.until_satisfied(0));

  planner.step_fn = [](DynamicActions& a) { EXPECT_TRUE(a.release_action(0)); };
  sim.step(30ms);
  EXPECT_FALSE(lift.seen.has_value());

  // Caller remap redirecting `/lift/target/auto` to another autonomous source
  // `/lift/target/routine` that `lift` reads also binds and publishes cleanly.
  {
    constexpr const char* kCallerRemapToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.lift]
period_us = 10000
[subsystems.lift.targets]
autonomous = ["auto", "routine"]

[subsystems.planner]
period_us = 10000
[subsystems.planner.remap]
"/lift/target/auto" = "/lift/target/routine"
)";
    Sim caller_sim = Sim::FromToml(kCallerRemapToml);
    auto& caller_lift = caller_sim.add<
        SubsystemNode<control::PositionTarget, control::PositionState>>("lift");
    SpecDrivenPlanner::next_specs = {raise};
    auto& caller_planner = caller_sim.add<SpecDrivenPlanner>("planner");
    SimHardware caller_hw{caller_sim};
    caller_hw.enable();
    caller_hw.set_driver_station(DsWithFlags(kAutoEnabled));
    caller_planner.step_fn = [](DynamicActions& a) { EXPECT_TRUE(a.send(0)); };
    caller_sim.step(60ms);
    ASSERT_TRUE(caller_lift.seen.has_value());
    EXPECT_EQ(caller_lift.source, "routine");
    EXPECT_DOUBLE_EQ(caller_lift.seen->position_rot(), 2.5);
  }

  auto expect_remap_refused = [&](std::string_view toml,
                                  std::vector<DynamicActionSpec> specs,
                                  std::string_view expected_substr) {
    Sim bad_sim = Sim::FromToml(toml);
    bad_sim.add<SubsystemNode<control::PositionTarget, control::PositionState>>(
        "lift");
    SpecDrivenPlanner::next_specs = std::move(specs);
    try {
      bad_sim.add<SpecDrivenPlanner>("planner");
      FAIL() << "Expected std::invalid_argument containing '" << expected_substr
             << "'";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string_view{e.what()}.find(expected_substr),
                std::string_view::npos)
          << "Actual error: " << e.what();
    }
  };

  // Target-subsystem remap moving lane off its subsystem fails closed.
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/other/target/auto"
[subsystems.planner]
)",
                       {raise}, "remap");

  // Target-subsystem remap moving lane to a non-target-lane topic fails closed.
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/command/auto"
[subsystems.planner]
)",
                       {raise}, "remap");

  // Target-subsystem remap redirecting `auto` onto `teleop` refused
  // (REQ-SAFE-14).
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/teleop"
[subsystems.planner]
)",
                       {raise}, "OperatorArming");

  // Target-subsystem remap colliding `auto` and `teleop` onto a shared lane
  // name refused (REQ-SAFE-14).
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/routine"
"/lift/target/teleop" = "/lift/target/routine"
[subsystems.planner]
)",
                       {raise}, "OperatorArming");

  // Caller remap redirecting lane to teleop refused (REQ-SAFE-14).
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift]
[subsystems.planner.remap]
"/lift/target/auto" = "/lift/target/teleop"
)",
                       {raise}, "OperatorArming");

  // Caller remap moving lane off target subsystem refused.
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift]
[subsystems.planner.remap]
"/lift/target/auto" = "/other/target/auto"
)",
                       {raise}, "remap");

  // Caller remap redirecting remapped lane to a topic with no reader fails
  // closed.
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/routine"
[subsystems.planner.remap]
"/lift/target/routine" = "/lift/target/missing"
)",
                       {raise}, "no reader");

  // Two distinct spec sources colliding onto the same resolved lane fails
  // closed in Stage 1.
  DynamicActionSpec raise_routine = raise;
  raise_routine.name = "raise_routine";
  raise_routine.source = "routine";
  expect_remap_refused(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.lift.targets]
autonomous = ["auto", "routine"]
[subsystems.lift.remap]
"/lift/target/auto" = "/lift/target/routine"
[subsystems.planner]
)",
                       {raise, raise_routine}, "multiple target lanes");
}

// REQ-DEV-03: std::uint64_t values above INT64_MAX encode verbatim into ULong
// fields, evaluate all CompareKind::kUint64 `until` operators accurately, and
// range-check cleanly against smaller integer, bool, and enum fields.
TEST(DynamicActionsTest, Uint64ValuesAboveInt64MaxEncodeAndWatch) {
  constexpr const char* kOdomToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.odometry]
period_us = 10000

[subsystems.mechanism]
period_us = 10000

[subsystems.planner]
period_us = 10000
)";

  constexpr std::uint64_t kHighStamp = (std::uint64_t{1} << 63) + 7;
  auto make_odom_action = [&](std::string name, DynamicCompareOp op) {
    DynamicActionSpec spec;
    spec.name = std::move(name);
    spec.subsystem = "odometry";
    spec.source = "auto";
    spec.defaults = {
        {"pose/x_m", 0.0},        {"pose/y_m", 0.0},
        {"pose/yaw_rad", 0.0},    {"velocity/vx_mps", 0.0},
        {"velocity/vy_mps", 0.0}, {"velocity/omega_radps", 0.0},
    };
    spec.target = {{"sample_time_ns", DynamicFieldValue{kHighStamp}}};
    spec.until = DynamicUntilSpec{
        .field = "sample_time_ns",
        .op = op,
        .value = DynamicFieldValue{kHighStamp},
    };
    return spec;
  };

  Sim sim = Sim::FromToml(kOdomToml);
  auto& odom = sim.add<
      SubsystemNode<geometry::OdometrySample, geometry::OdometrySample>>(
      "odometry");
  auto& mech = sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>(
      "mechanism");
  odom.state_to_publish =
      geometry::OdometrySample{kHighStamp - 1, geometry::Pose2d{0.0, 0.0, 0.0},
                               geometry::Twist2d{0.0, 0.0, 0.0}};

  // In-range std::uint64_t also encodes into smaller uint fields.
  DynamicActionSpec small_u64 =
      MakeMixedAction("small_u64", true, 1.0, "TOP", 0, "HIGH", 0.0, 0.0);
  small_u64.target["sample_count"] = DynamicFieldValue{std::uint64_t{99}};

  SpecDrivenPlanner::next_specs = {
      make_odom_action("eq", DynamicCompareOp::kEquals),
      make_odom_action("ne", DynamicCompareOp::kNotEquals),
      make_odom_action("ge", DynamicCompareOp::kAtLeast),
      make_odom_action("le", DynamicCompareOp::kAtMost),
      small_u64,
  };
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsWithFlags(kAutoEnabled));
  planner.step_fn = [](DynamicActions& a) {
    EXPECT_TRUE(a.send(0));
    EXPECT_TRUE(a.send(4));
  };
  sim.step(60ms);

  ASSERT_TRUE(odom.seen.has_value());
  EXPECT_EQ(odom.seen->sample_time_ns(), kHighStamp);
  ASSERT_TRUE(mech.seen.has_value());
  EXPECT_EQ(mech.seen->sample_count(), 99u);

  // State is kHighStamp - 1.
  EXPECT_TRUE(planner.actions.until_fresh(0));
  EXPECT_FALSE(planner.actions.until_satisfied(0));  // ==
  EXPECT_TRUE(planner.actions.until_satisfied(1));   // !=
  EXPECT_FALSE(planner.actions.until_satisfied(2));  // >=
  EXPECT_TRUE(planner.actions.until_satisfied(3));   // <=

  // State equals kHighStamp.
  odom.state_to_publish =
      geometry::OdometrySample{kHighStamp, geometry::Pose2d{0.0, 0.0, 0.0},
                               geometry::Twist2d{0.0, 0.0, 0.0}};
  sim.step(30ms);
  EXPECT_TRUE(planner.actions.until_satisfied(0));   // ==
  EXPECT_FALSE(planner.actions.until_satisfied(1));  // !=
  EXPECT_TRUE(planner.actions.until_satisfied(2));   // >=
  EXPECT_TRUE(planner.actions.until_satisfied(3));   // <=

  // State is kHighStamp + 1.
  odom.state_to_publish =
      geometry::OdometrySample{kHighStamp + 1, geometry::Pose2d{0.0, 0.0, 0.0},
                               geometry::Twist2d{0.0, 0.0, 0.0}};
  sim.step(30ms);
  EXPECT_FALSE(planner.actions.until_satisfied(0));  // ==
  EXPECT_TRUE(planner.actions.until_satisfied(1));   // !=
  EXPECT_TRUE(planner.actions.until_satisfied(2));   // >=
  EXPECT_FALSE(planner.actions.until_satisfied(3));  // <=

  // std::uint64_t > INT64_MAX refused for narrower integer, bool, and enum.
  auto expect_bad_u64 = [&](DynamicActionSpec bad, std::string_view substr) {
    Sim bad_sim = Sim::FromToml(kOdomToml);
    bad_sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>(
        "mechanism");
    SpecDrivenPlanner::next_specs = {std::move(bad)};
    try {
      bad_sim.add<SpecDrivenPlanner>("planner");
      FAIL() << "Expected std::invalid_argument containing '" << substr << "'";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string_view{e.what()}.find(substr), std::string_view::npos)
          << "Actual error: " << e.what();
    }
  };
  {
    auto bad =
        MakeMixedAction("overflow_u32", true, 1.0, "TOP", 0, "HIGH", 0.0, 0.0);
    bad.target["sample_count"] = DynamicFieldValue{kHighStamp};
    expect_bad_u64(std::move(bad), "fit");
  }
  {
    auto bad =
        MakeMixedAction("u64_for_bool", true, 1.0, "TOP", 0, "HIGH", 0.0, 0.0);
    bad.target["flag"] = DynamicFieldValue{std::uint64_t{1}};
    expect_bad_u64(std::move(bad), "bool");
  }
  {
    auto bad =
        MakeMixedAction("u64_for_enum", true, 1.0, "TOP", 0, "HIGH", 0.0, 0.0);
    bad.target["level"] = DynamicFieldValue{std::uint64_t{1}};
    expect_bad_u64(std::move(bad), "enum");
  }
}

}  // namespace
}  // namespace talos
