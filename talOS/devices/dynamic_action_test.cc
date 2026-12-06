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
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr std::uint32_t kAutoEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kAutonomous;
constexpr std::uint32_t kTeleopEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kTeleop;
constexpr std::uint32_t kDisabled = ds::kDsAttached | ds::kAutonomous;

ds::DriverStationData DsWithFlags(std::uint32_t flags) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  return data;
}

constexpr const char* kBaseToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.mechanism]
period_us = 10000

[subsystems.roller]
period_us = 10000

[subsystems.planner]
period_us = 10000
)";

template <class TargetMsg, class StateMsg>
struct SubsystemNode {
  explicit SubsystemNode(Node& node)
      : target_{node},
        state_pub_{node.publish<StateMsg>("state")},
        status_pub_{node.publish<StateMsg>("status")} {}

  void update() {
    const TargetMsg* t = target_.get();
    seen = t != nullptr ? std::optional<TargetMsg>{*t} : std::nullopt;
    source.assign(target_.source());
    if (publish_state) state_pub_.send(state_to_publish);
    if (publish_status) status_pub_.send(status_to_publish);
  }

  Target<TargetMsg> target_;
  Publisher<StateMsg> state_pub_;
  Publisher<StateMsg> status_pub_;
  std::optional<TargetMsg> seen;
  std::string source;
  bool publish_state{true};
  bool publish_status{false};
  StateMsg state_to_publish{};
  StateMsg status_to_publish{};
};

struct ArrayTargetNode {
  explicit ArrayTargetNode(Node& node) : target_{node} {}
  void update() { (void)target_.get(); }
  Target<schema_test::Arrays> target_;
};

struct SpecDrivenPlanner {
  static inline std::vector<DynamicActionSpec> next_specs;

  explicit SpecDrivenPlanner(Node& node) : actions{node, next_specs} {}

  void update() {
    if (step_fn) step_fn(actions);
  }

  DynamicActions actions;
  std::function<void(DynamicActions&)> step_fn;
};

DynamicActionSpec MakeMixedAction(
    std::string name, bool flag, double position_m, std::string level,
    std::int64_t sample_count, std::string inner_mode, double inner_offset_m,
    double speed_frac, std::optional<DynamicUntilSpec> until = std::nullopt,
    std::string source = "auto") {
  DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "mechanism";
  spec.source = std::move(source);
  spec.defaults = {
      {"flag", false},
      {"sample_count", std::int64_t{0}},
      {"speed_frac", 0.0},
  };
  spec.target = {
      {"flag", flag},
      {"position_m", position_m},
      {"level", std::move(level)},
      {"sample_count", sample_count},
      {"inner/mode", std::move(inner_mode)},
      {"inner/offset_m", inner_offset_m},
      {"speed_frac", speed_frac},
  };
  spec.until = std::move(until);
  return spec;
}

DynamicActionSpec MakeRollerAction(
    std::string name, double velocity_rps, double feedforward_v = 0.0,
    std::optional<DynamicUntilSpec> until = std::nullopt,
    std::string source = "auto") {
  DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "roller";
  spec.source = std::move(source);
  spec.defaults = {{"feedforward_v", feedforward_v}};
  spec.target = {{"velocity_rps", velocity_rps}};
  spec.until = std::move(until);
  return spec;
}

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
