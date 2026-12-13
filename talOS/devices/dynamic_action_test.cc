#include "talOS/devices/dynamic_action.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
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
#include "talOS/devices/dynamic_action_test_support.h"
#include "talOS/devices/target.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/node_detail.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using dynamic_action_test_support::DsWithFlags;
using dynamic_action_test_support::kAutoEnabled;
using dynamic_action_test_support::kBaseToml;
using dynamic_action_test_support::MakeMixedAction;
using dynamic_action_test_support::MakeRollerAction;
using dynamic_action_test_support::SpecDrivenPlanner;
using dynamic_action_test_support::SubsystemNode;
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

struct ArrayTargetNode {
  explicit ArrayTargetNode(Node& node) : target_{node} {}
  void update() { (void)target_.get(); }
  Target<schema_test::Arrays> target_;
};

// Runs RunMain with `--describe --config <sim config>` in-process (Pass 1,
// where declared_graph is nullptr) and captures the resulting Description.
struct Pass1Result {
  int exit_code{-1};
  introspect::Description description;
  bool parsed{false};
  bool bound{true};
  bool reads_graph{true};
  std::size_t action_count{0};
  std::size_t lane_count{0};
  std::size_t first_lane{0};
  std::optional<std::size_t> found_action;
  std::optional<std::size_t> found_lane;
  bool send_result{true};
  bool release_lane_result{true};
  bool release_action_result{true};
  bool until_fresh_result{true};
  bool until_satisfied_result{true};
  bool threw{false};
  std::string error;
};

Pass1Result RunPass1Describe(std::string_view toml,
                             std::vector<DynamicActionSpec> specs) {
  Sim sim = Sim::FromToml(toml);
  std::string config_path = detail::SimAccess::config_path(sim);
  std::string prog = "dynamic_action_test";
  std::string flag_describe = "--describe";
  std::string flag_config = "--config";
  char* argv[] = {prog.data(), flag_describe.data(), flag_config.data(),
                  config_path.data()};

  Pass1Result result;
  ::testing::internal::CaptureStdout();
  ::testing::internal::CaptureStderr();
  result.exit_code = detail::RunMain(
      4, argv, "planner", "//talOS/devices:dynamic_action_test",
      [&](Node& node) -> detail::Instance {
        try {
          auto actions = std::make_shared<DynamicActions>(node, specs);
          result.bound = actions->bound();
          result.reads_graph = detail::NodeAccess::reads_graph(node);
          result.action_count = actions->action_count();
          result.lane_count = actions->lane_count();
          if (actions->action_count() > 0) {
            result.first_lane = actions->lane_of(0);
            result.found_action = actions->find_action(specs[0].name);
            result.found_lane =
                actions->find_lane(specs[0].subsystem, specs[0].source);
          }
          result.send_result = actions->send(0);
          result.release_lane_result = actions->release_lane(0);
          result.release_action_result = actions->release_action(0);
          actions->release_all();
          result.until_fresh_result = actions->until_fresh(0);
          result.until_satisfied_result = actions->until_satisfied(0);
          return actions;
        } catch (const std::exception& e) {
          result.threw = true;
          result.error = e.what();
          throw;
        }
      });
  const std::string stdout_text = ::testing::internal::GetCapturedStdout();
  (void)::testing::internal::GetCapturedStderr();
  if (result.exit_code == 0) {
    std::string parse_error;
    result.parsed = introspect::DescribeReader::Parse(
        stdout_text, result.description, parse_error);
  }
  return result;
}

// REQ-DEV-03: empty specs do not call declared_graph so the node does not
// become a Pass-2 graph reader.
TEST(DynamicActionsTest, EmptySpecsDoNotTriggerReadsGraph) {
  Sim sim = Sim::FromToml(kBaseToml);
  SpecDrivenPlanner::next_specs = {};
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  EXPECT_FALSE(detail::NodeAccess::reads_graph(sim.node("planner")));
  EXPECT_FALSE(planner.actions.bound());
  EXPECT_EQ(planner.actions.action_count(), 0u);
  EXPECT_EQ(planner.actions.lane_count(), 0u);
  EXPECT_EQ(planner.actions.lane_of(0),
            std::numeric_limits<std::size_t>::max());
  EXPECT_EQ(planner.actions.find_action("anything"), std::nullopt);
  EXPECT_EQ(planner.actions.find_lane("roller", "auto"), std::nullopt);
  EXPECT_FALSE(planner.actions.send(0));
  EXPECT_FALSE(planner.actions.release_lane(0));
  EXPECT_FALSE(planner.actions.release_action(0));
  planner.actions.release_all();
  EXPECT_FALSE(planner.actions.has_until(0));
  EXPECT_FALSE(planner.actions.until_fresh(0));
  EXPECT_FALSE(planner.actions.until_satisfied(0));

  const Pass1Result p1 = RunPass1Describe(kBaseToml, {});
  EXPECT_EQ(p1.exit_code, 0);
  ASSERT_TRUE(p1.parsed);
  EXPECT_FALSE(p1.reads_graph);
  EXPECT_FALSE(p1.description.reads_graph);
  EXPECT_FALSE(p1.bound);
}

// REQ-DEV-03: Pass 1 (declared_graph == nullptr) reports bound() == false and
// reads_graph == true, exposes action/lane metadata, and safely no-ops per-tick
// calls; malformed specs fail immediately in Pass 1.
TEST(DynamicActionsTest, Pass1ValidatesSyntaxAndReportsUnbound) {
  const std::vector<DynamicActionSpec> valid_specs = {
      MakeRollerAction("spin_fast", 50.0, 0.5,
                       DynamicUntilSpec{.field = "velocity_rps",
                                        .op = DynamicCompareOp::kAtLeast,
                                        .value = 45.0}),
      MakeRollerAction("spin_slow", 20.0),
  };
  const Pass1Result ok = RunPass1Describe(kBaseToml, valid_specs);
  EXPECT_EQ(ok.exit_code, 0);
  ASSERT_TRUE(ok.parsed);
  EXPECT_TRUE(ok.reads_graph);
  EXPECT_TRUE(ok.description.reads_graph);
  EXPECT_FALSE(ok.bound);
  EXPECT_EQ(ok.action_count, 2u);
  EXPECT_EQ(ok.lane_count, 1u);
  EXPECT_EQ(ok.first_lane, 0u);
  EXPECT_EQ(ok.found_action, std::optional<std::size_t>{0});
  EXPECT_EQ(ok.found_lane, std::optional<std::size_t>{0});
  EXPECT_FALSE(ok.send_result);
  EXPECT_FALSE(ok.release_lane_result);
  EXPECT_FALSE(ok.release_action_result);
  EXPECT_FALSE(ok.until_fresh_result);
  EXPECT_FALSE(ok.until_satisfied_result);

  // Empty action name refused in Pass 1.
  {
    auto bad = MakeRollerAction("", 10.0);
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  // Duplicate action name refused in Pass 1.
  {
    const Pass1Result r = RunPass1Describe(
        kBaseToml,
        {MakeRollerAction("dup", 10.0), MakeRollerAction("dup", 20.0)});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  // Invalid subsystem segment / reserved owner refused in Pass 1.
  for (const char* bad_sub : {"", "BadCaps", "hw", "test", "drive"}) {
    auto bad = MakeRollerAction("act", 10.0);
    bad.subsystem = bad_sub;
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0) << "subsystem=" << bad_sub;
    EXPECT_TRUE(r.threw);
  }
  // Invalid source segment refused in Pass 1.
  for (const char* bad_src : {"", "AUTO", "cmd", "a__b"}) {
    auto bad = MakeRollerAction("act", 10.0, 0.0, std::nullopt, bad_src);
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0) << "source=" << bad_src;
    EXPECT_TRUE(r.threw);
  }
  // Empty target map refused in Pass 1.
  {
    auto bad = MakeRollerAction("act", 10.0);
    bad.target.clear();
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  // Malformed field path and non-finite double refused in Pass 1.
  {
    auto bad = MakeRollerAction("act", 10.0);
    bad.target["/leading"] = 1.0;
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  {
    auto bad =
        MakeRollerAction("act", std::numeric_limits<double>::quiet_NaN());
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  // Malformed until topic, field path, and ordering comparator on bool/string
  // refused in Pass 1.
  {
    auto bad = MakeRollerAction(
        "act", 10.0, 0.0,
        DynamicUntilSpec{
            .topic = "no_slash", .field = "enabled", .value = true});
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  {
    auto bad = MakeRollerAction(
        "act", 10.0, 0.0, DynamicUntilSpec{.field = "a//b", .value = true});
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  {
    auto bad =
        MakeRollerAction("act", 10.0, 0.0,
                         DynamicUntilSpec{.field = "enabled",
                                          .op = DynamicCompareOp::kAtLeast,
                                          .value = true});
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
  {
    auto bad =
        MakeRollerAction("act", 10.0, 0.0,
                         DynamicUntilSpec{.field = "level",
                                          .op = DynamicCompareOp::kAtMost,
                                          .value = std::string{"TOP"}});
    const Pass1Result r = RunPass1Describe(kBaseToml, {bad});
    EXPECT_NE(r.exit_code, 0);
    EXPECT_TRUE(r.threw);
  }
}

// REQ-DEV-03, REQ-SAFE-14: Pass-2 validation fails closed on missing fields,
// unknown fields, type/enum/range errors, non-scalar array fields, bad policies
// (missing auto, teleop-policy lanes without arming), and bad until specs.
TEST(DynamicActionsTest, RefusesSchemaPolicyArmingAndUntilErrors) {
  auto expect_add_throws = [](std::string_view toml,
                              std::vector<DynamicActionSpec> specs,
                              std::string_view expected_substr,
                              bool add_array_node = false) {
    Sim sim = Sim::FromToml(toml);
    sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>("mechanism");
    sim.add<SubsystemNode<control::VelocityTarget, control::VelocityState>>(
        "roller");
    if (add_array_node) {
      sim.add<ArrayTargetNode>("array_node");
    }
    SpecDrivenPlanner::next_specs = std::move(specs);
    try {
      sim.add<SpecDrivenPlanner>("planner");
      FAIL() << "Expected std::invalid_argument containing '" << expected_substr
             << "'";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string_view{e.what()}.find(expected_substr),
                std::string_view::npos)
          << "Actual error: " << e.what();
    }
  };

  // 1. Missing unassigned scalar field (fail closed).
  {
    auto bad = MakeRollerAction("missing_ff", 40.0);
    bad.defaults.clear();
    expect_add_throws(kBaseToml, {bad}, "feedforward_v");
  }
  // 2. Unknown field in target.
  {
    auto bad = MakeRollerAction("unknown_tgt", 40.0);
    bad.target["bogus_rps"] = 1.0;
    expect_add_throws(kBaseToml, {bad}, "bogus_rps");
  }
  // 3. Unknown field in defaults.
  {
    auto bad = MakeRollerAction("unknown_def", 40.0);
    bad.defaults["bogus_v"] = 1.0;
    expect_add_throws(kBaseToml, {bad}, "bogus_v");
  }
  // 4. Non-scalar array target struct refused.
  {
    constexpr const char* kArrayToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.mechanism]
[subsystems.roller]
[subsystems.array_node]
[subsystems.planner]
)";
    DynamicActionSpec bad;
    bad.name = "bad_arr";
    bad.subsystem = "array_node";
    bad.source = "auto";
    bad.target = {{"samples_m", 1.0}};
    expect_add_throws(kArrayToml, {bad}, "scalar", /*add_array_node=*/true);
  }
  // 5. Wrong types: int for bool, bool for double, int for enum.
  {
    auto bad =
        MakeMixedAction("int_for_bool", true, 1.0, "TOP", 1, "HIGH", 0.5, 0.5);
    bad.target["flag"] = std::int64_t{1};
    expect_add_throws(kBaseToml, {bad}, "bool");
  }
  {
    auto bad = MakeRollerAction("bool_for_double", 10.0);
    bad.target["velocity_rps"] = true;
    expect_add_throws(kBaseToml, {bad}, "numeric");
  }
  {
    auto bad =
        MakeMixedAction("int_for_enum", true, 1.0, "TOP", 1, "HIGH", 0.5, 0.5);
    bad.target["level"] = std::int64_t{300};
    expect_add_throws(kBaseToml, {bad}, "enum");
  }
  // 6. Invalid enum label.
  {
    auto bad = MakeMixedAction("bad_enum", true, 1.0, "NOT_A_LEVEL", 1, "HIGH",
                               0.5, 0.5);
    expect_add_throws(kBaseToml, {bad}, "NOT_A_LEVEL");
  }
  // 7. Out-of-range uint (negative), overflow uint32, fractional uint, float
  //    overflow.
  {
    auto bad =
        MakeMixedAction("neg_uint", true, 1.0, "TOP", -1, "HIGH", 0.5, 0.5);
    expect_add_throws(kBaseToml, {bad}, "fit");
  }
  {
    auto bad = MakeMixedAction("big_uint", true, 1.0, "TOP",
                               std::int64_t{1} << 40, "HIGH", 0.5, 0.5);
    expect_add_throws(kBaseToml, {bad}, "fit");
  }
  {
    auto bad =
        MakeMixedAction("frac_uint", true, 1.0, "TOP", 1, "HIGH", 0.5, 0.5);
    bad.target["sample_count"] = 1.5;
    expect_add_throws(kBaseToml, {bad}, "fractional");
  }
  {
    auto bad =
        MakeMixedAction("big_float", true, 1.0, "TOP", 1, "HIGH", 0.5, 1e40);
    expect_add_throws(kBaseToml, {bad}, "floating-point");
  }
  // 8. Subsystem missing "auto" in autonomous policy (empty autonomous or
  //    "auto" only in test).
  {
    constexpr const char* kNoAutoToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.mechanism]
[subsystems.roller]
[subsystems.roller.targets]
autonomous = []
test = ["auto"]
[subsystems.planner]
)";
    expect_add_throws(kNoAutoToml, {MakeRollerAction("spin", 10.0)},
                      "autonomous target policy");
  }
  // 9. Source not in any mode of policy.
  {
    expect_add_throws(
        kBaseToml,
        {MakeRollerAction("spin", 10.0, 0.0, std::nullopt, "mystery")},
        "target policy");
  }
  // 10. Teleop-policy lane refused without OperatorArming (REQ-SAFE-14):
  //     direct "teleop", custom teleop source, and remapped teleop lane.
  {
    expect_add_throws(
        kBaseToml,
        {MakeRollerAction("spin", 10.0, 0.0, std::nullopt, "teleop")},
        "OperatorArming");
  }
  {
    constexpr const char* kCustomTeleopToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.mechanism]
[subsystems.roller]
[subsystems.roller.targets]
teleop = ["shared", "teleop"]
autonomous = ["shared", "auto"]
[subsystems.planner]
)";
    expect_add_throws(
        kCustomTeleopToml,
        {MakeRollerAction("spin", 10.0, 0.0, std::nullopt, "shared")},
        "OperatorArming");
  }
  {
    constexpr const char* kRemappedTeleopToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.dummy.motors.unused]
can_id = 1
[subsystems.mechanism]
[subsystems.roller]
[subsystems.roller.remap]
"target/teleop" = "/roller/target/auto"
[subsystems.planner]
)";
    expect_add_throws(kRemappedTeleopToml, {MakeRollerAction("spin", 10.0)},
                      "OperatorArming");
  }
  // 11. No reader in DeclaredGraph.
  {
    Sim sim = Sim::FromToml(kBaseToml);
    SpecDrivenPlanner::next_specs = {MakeRollerAction("spin", 10.0)};
    EXPECT_THROW(sim.add<SpecDrivenPlanner>("planner"), std::invalid_argument);
  }
  // 12. Unknown `until` topic, unknown `until` field, `until` on target
  //     envelope, ordering op on bool/enum, bad `until` value type/enum/range.
  {
    Sim sim = Sim::FromToml(kBaseToml);
    sim.add<SubsystemNode<control::VelocityTarget, control::VelocityState>>(
        "roller");
    // Static publisher of /roller/target/auto so it appears as a SENDER in the
    // DeclaredGraph with a TargetEnvelope schema.
    struct EnvelopePublisher {
      explicit EnvelopePublisher(Node& node) : lane{node, "roller", "auto"} {}
      TargetLane<control::VelocityTarget> lane;
    };
    sim.add<EnvelopePublisher>("other");
    SpecDrivenPlanner::next_specs = {
        MakeRollerAction("watch_envelope", 10.0, 0.0,
                         DynamicUntilSpec{.topic = "/roller/target/auto",
                                          .field = "velocity_rps",
                                          .op = DynamicCompareOp::kEquals,
                                          .value = 10.0})};
    EXPECT_THROW(sim.add<SpecDrivenPlanner>("planner"), std::invalid_argument);
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeRollerAction(
            "spin", 10.0, 0.0,
            DynamicUntilSpec{
                .topic = "/ghost/state", .field = "enabled", .value = true})},
        "/ghost/state");
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeRollerAction(
            "spin", 10.0, 0.0,
            DynamicUntilSpec{.field = "no_such_field", .value = true})},
        "no_such_field");
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeRollerAction("spin", 10.0, 0.0,
                          DynamicUntilSpec{.field = "enabled",
                                           .op = DynamicCompareOp::kAtLeast,
                                           .value = std::int64_t{1}})},
        "bool or enum");
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeMixedAction("bad_enum_ord", true, 1.0, "TOP", 1, "HIGH", 0.5, 0.5,
                         DynamicUntilSpec{.field = "level",
                                          .op = DynamicCompareOp::kAtMost,
                                          .value = std::int64_t{1}})},
        "bool or enum");
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeMixedAction("bad_until_label", true, 1.0, "TOP", 1, "HIGH", 0.5,
                         0.5,
                         DynamicUntilSpec{.field = "level",
                                          .op = DynamicCompareOp::kEquals,
                                          .value = std::string{"NOPE"}})},
        "NOPE");
  }
  {
    expect_add_throws(
        kBaseToml,
        {MakeMixedAction("bad_until_range", true, 1.0, "TOP", 1, "HIGH", 0.5,
                         0.5,
                         DynamicUntilSpec{.field = "sample_count",
                                          .op = DynamicCompareOp::kAtLeast,
                                          .value = std::int64_t{-5}})},
        "fit");
  }
}

// REQ-DEV-03: move construction and move assignment preserve bound state and
// leave the moved-from instance safely empty.
TEST(DynamicActionsTest, MoveSemantics) {
  Sim sim = Sim::FromToml(kBaseToml);
  sim.add<SubsystemNode<control::VelocityTarget, control::VelocityState>>(
      "roller");
  SpecDrivenPlanner::next_specs = {MakeRollerAction("spin", 35.0)};
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  DynamicActions moved{std::move(planner.actions)};
  EXPECT_FALSE(planner.actions.bound());
  EXPECT_EQ(planner.actions.action_count(), 0u);
  EXPECT_FALSE(planner.actions.send(0));

  EXPECT_TRUE(moved.bound());
  EXPECT_EQ(moved.action_count(), 1u);
  EXPECT_EQ(moved.lane_count(), 1u);
  EXPECT_EQ(moved.find_action("spin"), std::optional<std::size_t>{0});

  planner.actions = std::move(moved);
  EXPECT_TRUE(planner.actions.bound());
  EXPECT_EQ(planner.actions.action_count(), 1u);
  EXPECT_EQ(planner.actions.find_action("spin"), std::optional<std::size_t>{0});
}

// REQ-DEV-03: Pass-2 `--describe --graph` deduplicates shared target lanes and
// shared `until` subscriptions to one endpoint per unique topic, and passes
// LintGraph with zero errors.
TEST(DynamicActionsTest, Pass2DescribeDeduplicatesEndpointsAndPassesLintGraph) {
  Sim sim = Sim::FromToml(kBaseToml);
  std::string config_path = detail::SimAccess::config_path(sim);

  auto describe_node = [&](const std::string& name, const std::string& target,
                           const detail::InstanceFactory& make,
                           const std::string& graph_path = "") {
    std::string prog = "dynamic_action_test";
    std::string f_desc = "--describe";
    std::string f_cfg = "--config";
    std::string f_graph = "--graph";
    std::vector<char*> argv = {prog.data(), f_desc.data(), f_cfg.data(),
                               config_path.data()};
    std::string graph_copy = graph_path;
    if (!graph_copy.empty()) {
      argv.push_back(f_graph.data());
      argv.push_back(graph_copy.data());
    }
    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    const int code = detail::RunMain(static_cast<int>(argv.size()), argv.data(),
                                     name.c_str(), target.c_str(), make);
    const std::string out = ::testing::internal::GetCapturedStdout();
    const std::string err_out = ::testing::internal::GetCapturedStderr();
    EXPECT_EQ(code, 0) << err_out;
    introspect::Description desc;
    std::string err;
    EXPECT_TRUE(introspect::DescribeReader::Parse(out, desc, err)) << err;
    return desc;
  };

  const introspect::Description mech_desc = describe_node(
      "mechanism", "//example/mechanism:node",
      detail::MakeInstance<
          SubsystemNode<schema_test::Mixed, schema_test::Mixed>>());
  const introspect::Description roller_desc = describe_node(
      "roller", "//example/roller:node",
      detail::MakeInstance<
          SubsystemNode<control::VelocityTarget, control::VelocityState>>());

  const std::filesystem::path graph_file =
      std::filesystem::path{config_path}.parent_path() /
      "dynamic_action_pass2_graph.json";
  {
    std::ofstream out{graph_file};
    out << introspect::DeclaredGraphToJson(
        introspect::DeclaredGraph{mech_desc, roller_desc});
  }

  const std::vector<DynamicActionSpec> specs = {
      MakeMixedAction(
          "a1", true, 1.0, "TOP", 1, "HIGH", 0.5, 0.5,
          DynamicUntilSpec{
              .field = "flag", .op = DynamicCompareOp::kEquals, .value = true}),
      MakeMixedAction("a2", false, 2.0, "BOTTOM", 2, "OFF", 0.0, 0.0,
                      DynamicUntilSpec{.field = "position_m",
                                       .op = DynamicCompareOp::kAtLeast,
                                       .value = 1.5}),
      MakeRollerAction("r1", 50.0),
  };
  const introspect::Description planner_p2 = describe_node(
      "planner", "//example/planner:node",
      [&](Node& node) -> detail::Instance {
        return std::make_shared<DynamicActions>(node, specs);
      },
      graph_file.string());
  std::error_code ec;
  std::filesystem::remove(graph_file, ec);

  EXPECT_TRUE(planner_p2.reads_graph);
  int mech_lane_senders = 0;
  int roller_lane_senders = 0;
  int mech_state_watchers = 0;
  for (const auto& src : planner_p2.sources) {
    if (src.name == "/mechanism/target/auto" &&
        introspect::naming::IsSender(src.kind)) {
      ++mech_lane_senders;
    } else if (src.name == "/roller/target/auto" &&
               introspect::naming::IsSender(src.kind)) {
      ++roller_lane_senders;
    } else if (src.name == "/mechanism/state" &&
               introspect::naming::IsReader(src.kind)) {
      ++mech_state_watchers;
    }
  }
  EXPECT_EQ(mech_lane_senders, 1);
  EXPECT_EQ(roller_lane_senders, 1);
  EXPECT_EQ(mech_state_watchers, 1);

  // Lint the described graph (including a synthetic hardware_node publishing
  // /hw/state and /hw/state/driver_station) and confirm zero ERROR findings.
  introspect::naming::NodeShape bridge_shape;
  bridge_shape.name = std::string{introspect::naming::kHardwareBridgeNode};
  bridge_shape.target = "//talOS/bridge:hardware_node";
  bridge_shape.hardware_bridge = true;
  for (const auto& src : mech_desc.sources) {
    if (introspect::naming::IsReader(src.kind) &&
        (src.name == "/hw/state" || src.name == "/hw/status" ||
         src.name == "/hw/state/driver_station")) {
      auto pub = src;
      pub.kind = event::SourceKind::SENDER;
      pub.flags = 0;
      bridge_shape.sources.push_back(std::move(pub));
    }
  }
  auto to_shape = [](const introspect::Description& d) {
    return introspect::naming::NodeShape{
        .name = d.name, .target = d.target, .sources = d.sources};
  };
  const auto diagnostics = introspect::naming::LintGraph(
      {bridge_shape, to_shape(mech_desc), to_shape(roller_desc),
       to_shape(planner_p2)},
      {{"mechanism", {"teleop", "auto"}}, {"roller", {"teleop", "auto"}}});
  for (const auto& d : diagnostics) {
    EXPECT_NE(d.severity, introspect::naming::Severity::ERROR) << d.ToString();
  }
}

// REQ-RT-06: every per-tick operation on DynamicActions performs zero heap
// allocations inside update() in steady state.
TEST(DynamicActionsTest, PerTickOperationsAllocateNothing) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  Sim sim = Sim::FromToml(kBaseToml);
  auto& mech = sim.add<SubsystemNode<schema_test::Mixed, schema_test::Mixed>>(
      "mechanism");
  mech.state_to_publish =
      schema_test::Mixed{true,
                         4.0,
                         schema_test::Level::TOP,
                         15u,
                         schema_test::Inner{schema_test::Mode::HIGH, 0.2f},
                         0.5f};
  auto& roller =
      sim.add<SubsystemNode<control::VelocityTarget, control::VelocityState>>(
          "roller");
  roller.state_to_publish = control::VelocityState{50.0, 50.0, 5.0, true, true};

  SpecDrivenPlanner::next_specs = {
      MakeMixedAction("pose_high", true, 3.5, "TOP", 10, "HIGH", 1.25, 0.75,
                      DynamicUntilSpec{.field = "position_m",
                                       .op = DynamicCompareOp::kAtLeast,
                                       .value = 3.0}),
      MakeRollerAction("spin", 50.0, 0.5,
                       DynamicUntilSpec{.field = "velocity_rps",
                                        .op = DynamicCompareOp::kAtLeast,
                                        .value = 45.0}),
  };
  auto& planner = sim.add<SpecDrivenPlanner>("planner");

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsWithFlags(kAutoEnabled));

  int phase = 0;
  bool observed_fresh = false;
  bool observed_satisfied = false;
  planner.step_fn = [&](DynamicActions& a) {
    observed_fresh = a.until_fresh(0) && a.until_fresh(1);
    observed_satisfied = a.until_satisfied(0) && a.until_satisfied(1);
    (void)a.has_until(0);
    (void)a.lane_of(0);
    (void)a.find_action("pose_high");
    (void)a.find_lane("roller", "auto");
    switch (phase % 4) {
      case 0:
        (void)a.send(0);
        (void)a.send(1);
        break;
      case 1:
        (void)a.release_action(0);
        (void)a.send(1);
        break;
      case 2:
        (void)a.send(0);
        (void)a.release_lane(1);
        break;
      default:
        a.release_all();
        break;
    }
    ++phase;
  };

  // Warm up subscriptions, target lanes, and SimHardware buffers.
  sim.step(80ms);
  ASSERT_TRUE(observed_fresh);
  ASSERT_TRUE(observed_satisfied);

  {
    AllocationProbe probe;
    probe.start();
    sim.step(100ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
  EXPECT_GE(phase, 10);
}

// REQ-DEV-03: constructing DynamicActions even with empty specs inside update()
// throws std::logic_error and keeps reads_graph false.
TEST(DynamicActionsTest, EmptySpecsRefusedInsideUpdate) {
  struct LateOpener {
    explicit LateOpener(Node& node) : node_{node} {}
    void update() {
      if (attempted) return;
      attempted = true;
      try {
        DynamicActions late{node_, {}};
      } catch (const std::logic_error& e) {
        caught_logic_error = true;
        error = e.what();
      }
    }
    Node& node_;
    bool attempted{false};
    bool caught_logic_error{false};
    std::string error;
  };

  Sim sim = Sim::FromToml(kBaseToml);
  auto& planner = sim.add<LateOpener>("planner");
  sim.step(20ms);

  EXPECT_TRUE(planner.attempted);
  EXPECT_TRUE(planner.caught_logic_error);
  EXPECT_NE(planner.error.find("constructor"), std::string::npos)
      << planner.error;
  EXPECT_FALSE(detail::NodeAccess::reads_graph(sim.node("planner")));
}

}  // namespace
}  // namespace talos
