#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "node_test/node_test_message_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using node_test::Count;
using testing::Sim;

constexpr std::string_view kConfigWithField = R"(
[robot]
period_us = 10000
command_timeout_us = 250000

[field]
length_m = 12.0
width_m = 6.0

[subsystems.planner]
gain = 2.5
whole = 3
zero = 0
big = 300
tag = "left"
empty_str = ""
enabled = true
disabled = false
cameras = ["front", "back"]
offsets_m = [0.5, 1, -2.25]
empty_list = []
mixed = [1, "two"]
limits = { max = 4.0 }
modules = [{ x_m = 0.25 }, { x_m = -0.25 }]
)";

constexpr std::string_view kConfigWithoutField = R"(
[robot]
period_us = 20000
command_timeout_us = 150000

[subsystems.planner]
)";

struct Empty {
  explicit Empty(Node&) {}
};

template <class Fn>
void ExpectInvalidArgumentNaming(Fn&& fn,
                                 std::initializer_list<const char*> parts) {
  try {
    fn();
    FAIL() << "expected std::invalid_argument";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    for (const char* part : parts) {
      EXPECT_NE(what.find(part), std::string::npos) << part << " in " << what;
    }
  }
}

// REQ-DEV-25, REQ-RT-06: Node::command_timeout() exposes [robot]
// command_timeout_us matching Subscription::fresh() and allocates nothing in
// update().
TEST(NodeConfig, CommandTimeoutMatchesConfigFreshnessAndIsAllocationFree) {
  struct Probe {
    explicit Probe(Node& n)
        : node{n},
          in{n.subscribe<Count>("/planner/in")},
          ctor_timeout{n.command_timeout()} {}
    void update() {
      const bool check_allocs = testing::AllocationProbe::Unsupported().empty();
      testing::AllocationProbe probe;
      if (check_allocs) probe.start();
      last_timeout = node.command_timeout();
      last_field = node.field();
      if (check_allocs) {
        update_allocs = probe.stop();
        alloc_sites = probe.sites();
      } else {
        update_allocs = 0;
      }
    }
    Node& node;
    Subscription<Count> in;
    Duration ctor_timeout{};
    Duration last_timeout{};
    std::optional<config::FieldConfig> last_field;
    std::uint64_t update_allocs = 999;
    std::string alloc_sites;
  };

  auto sim = Sim::FromToml(kConfigWithField);
  const auto& probe = sim.add<Probe>("planner");
  EXPECT_EQ(probe.ctor_timeout, 250ms);
  EXPECT_EQ(sim.node("planner").command_timeout(), 250ms);

  sim.publish("/planner/in", Count{1, 0});
  sim.step(10ms);
  EXPECT_EQ(probe.last_timeout, 250ms);
  EXPECT_EQ(probe.update_allocs, 0u) << probe.alloc_sites;
  ASSERT_TRUE(probe.last_field.has_value());
  EXPECT_DOUBLE_EQ(probe.last_field->length_m, 12.0);
  EXPECT_DOUBLE_EQ(probe.last_field->width_m, 6.0);
  EXPECT_TRUE(probe.in.fresh());

  // Just before command_timeout() is still fresh; at command_timeout() is
  // stale.
  sim.step(230ms);
  EXPECT_TRUE(probe.in.fresh());
  sim.step(10ms);
  EXPECT_FALSE(probe.in.fresh());
}

// REQ-DEV-25, REQ-DEV-51: Node::field() returns parsed [field] dimensions when
// configured, nullopt when absent, and fails closed on non-finite or
// non-positive values supplied via NodeSetup.
TEST(NodeConfig, FieldReturnsConfiguredDimensionsOrNulloptAndFailsClosed) {
  {
    auto sim = Sim::FromToml(kConfigWithField);
    sim.add<Empty>("planner");
    const std::optional<config::FieldConfig> floor =
        sim.node("planner").field();
    ASSERT_TRUE(floor.has_value());
    EXPECT_EQ(*floor, (config::FieldConfig{.length_m = 12.0, .width_m = 6.0}));
  }
  {
    auto sim = Sim::FromToml(kConfigWithoutField);
    sim.add<Empty>("planner");
    EXPECT_FALSE(sim.node("planner").field().has_value());
    EXPECT_EQ(sim.node("planner").command_timeout(), 150ms);
  }

  // Hand-crafted RobotConfig with non-finite or non-positive field dimensions
  // is refused at Node creation (fail closed).
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  for (const config::FieldConfig& bad : {
           config::FieldConfig{.length_m = kNaN, .width_m = 6.0},
           config::FieldConfig{.length_m = 12.0, .width_m = kInf},
           config::FieldConfig{.length_m = 0.0, .width_m = 6.0},
           config::FieldConfig{.length_m = 12.0, .width_m = -1.0},
       }) {
    auto cfg = std::make_shared<config::RobotConfig>(
        config::ParseRobotConfigString(kConfigWithoutField));
    cfg->field = bad;
    event::SimulationEnvironment env;
    event::SimulatedEventLoop<> loop{env};
    detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
    detail::NodeSetup setup;
    setup.name = "planner";
    setup.config = cfg;
    setup.loop = &port;
    ExpectInvalidArgumentNaming(
        [&] { (void)detail::NodeAccess::create(std::move(setup)); },
        {"planner", "[field]"});
  }
}

// REQ-CONTRACT-18, REQ-DEV-25: Node::optional_param<T>(key) returns
// std::optional<T> when present (distinguishing falsy values from absence),
// nullopt when absent, records reads for --describe, and fails closed on type
// mismatch or integer overflow.
TEST(NodeConfig, OptionalParamHandlesPresentAbsentAndTypeMismatch) {
  struct Reader {
    explicit Reader(Node& n)
        : gain{n.optional_param<double>("gain")},
          absent_double{n.optional_param<double>("absent_double")} {}
    std::optional<double> gain;
    std::optional<double> absent_double;
  };

  auto sim = Sim::FromToml(kConfigWithField);
  const auto& reader = sim.add<Reader>("planner");
  EXPECT_EQ(reader.gain, 2.5);
  EXPECT_EQ(reader.absent_double, std::nullopt);

  // Both present and absent optional_param reads in the constructor are
  // declared for --describe.
  const auto& declared = detail::NodeAccess::params_read(sim.node("planner"));
  EXPECT_EQ(declared, (std::vector<introspect::ParamRead>{
                          {"planner", "gain"},
                          {"planner", "absent_double"},
                      }));

  const Node& node = sim.node("planner");
  using Strings = std::vector<std::string>;
  using Doubles = std::vector<double>;

  // Present values across all supported types, including falsy/empty values.
  EXPECT_EQ(node.optional_param<double>("whole"), 3.0);
  EXPECT_EQ(node.optional_param<int>("whole"), 3);
  EXPECT_EQ(node.optional_param<std::int64_t>("zero"), 0);
  EXPECT_EQ(node.optional_param<std::uint8_t>("whole"), 3u);
  EXPECT_EQ(node.optional_param<std::string>("tag"), "left");
  EXPECT_EQ(node.optional_param<std::string>("empty_str"), "");
  EXPECT_EQ(node.optional_param<bool>("enabled"), true);
  EXPECT_EQ(node.optional_param<bool>("disabled"), false);
  EXPECT_EQ(node.optional_param<double>("limits.max"), 4.0);
  EXPECT_EQ(node.optional_param<double>("modules[1].x_m"), -0.25);
  EXPECT_EQ(node.optional_param<Strings>("cameras"),
            (Strings{"front", "back"}));
  EXPECT_EQ(node.optional_param<Doubles>("offsets_m"),
            (Doubles{0.5, 1.0, -2.25}));
  EXPECT_EQ(node.optional_param<Strings>("empty_list"), Strings{});
  EXPECT_EQ(node.optional_param<Doubles>("empty_list"), Doubles{});

  // Absent keys and past-end array indices return nullopt.
  EXPECT_EQ(node.optional_param<bool>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<int>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<double>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<std::string>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<Strings>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<Doubles>("absent"), std::nullopt);
  EXPECT_EQ(node.optional_param<double>("modules[2].x_m"), std::nullopt);

  // Type mismatches and integer overflow fail closed.
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<bool>("tag"); },
      {"planner", "'tag'", "boolean", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<int>("gain"); },
      {"planner", "'gain'", "integer", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<double>("tag"); },
      {"planner", "'tag'", "number", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<std::string>("whole"); },
      {"planner", "'whole'", "string", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<std::uint8_t>("big"); },
      {"planner", "'big'", "out of range", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<Doubles>("cameras"); },
      {"planner", "'cameras'", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<Strings>("offsets_m"); },
      {"planner", "'offsets_m'", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<Doubles>("mixed"); },
      {"planner", "'mixed'", "1", "[subsystems.planner]"});
  ExpectInvalidArgumentNaming(
      [&] { (void)node.optional_param<Doubles>("limits"); },
      {"planner", "'limits'", "[subsystems.planner]"});
}

// REQ-SAFE-14: an explicit Driver Station reader publishing on a remapped
// subsystem's teleop target lane is refused even when that subsystem inherits
// the default target policy from config.subsystems (absent from
// config.subsystem_targets), including SHM-name-colliding spellings.
TEST(NodeConfig, RemappedDefaultPolicySubsystemTeleopLaneRefused) {
  config::RobotConfig cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.lift.remap]
"/lift/target/teleop" = "/custom/lift_drive"

[subsystems.driver]
)");
  // Simulate a subsystem present in config.subsystems with default policy
  // (inheriting config.targets) and no entry in config.subsystem_targets.
  ASSERT_TRUE(cfg.subsystems.contains("lift"));
  cfg.subsystem_targets.erase("lift");
  ASSERT_FALSE(cfg.subsystem_targets.contains("lift"));

  EXPECT_FALSE(detail::TeleopLaneReason(cfg, "/custom/lift_drive").empty());
  EXPECT_FALSE(detail::TeleopLaneReason(cfg, "/custom.lift_drive").empty());
  EXPECT_FALSE(detail::TeleopLaneReason(cfg, "//custom/lift_drive").empty());
  EXPECT_TRUE(detail::TeleopLaneReason(cfg, "/lift/target/auto").empty());

  const auto shared_cfg =
      std::make_shared<const config::RobotConfig>(std::move(cfg));
  for (const std::string_view topic :
       {"/custom/lift_drive", "/custom.lift_drive", "//custom/lift_drive"}) {
    SCOPED_TRACE(topic);
    event::SimulationEnvironment env;
    event::SimulatedEventLoop<> loop{env};
    detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
    auto node = detail::NodeAccess::create(detail::NodeSetup{
        .name = "driver",
        .config_path = "inline.toml",
        .config = shared_cfg,
        .simulation = true,
        .loop = &port,
    });
    const auto ds =
        node->subscribe<Count>(introspect::naming::kDriverStationTopic);
    const auto pub = node->publish<Count>(topic);
    (void)ds;
    (void)pub;
    ExpectInvalidArgumentNaming(
        [&] { detail::NodeAccess::start(*node); },
        {"driver", "OperatorArming", "REQ-SAFE-14", "[subsystems.lift.remap]"});
  }
}

// REQ-SAFE-09: Non-finite TOML floats (nan, inf, -inf) fail closed in
// find_double, find_double_list, and find_param.
TEST(NodeConfig, NonFiniteTomlFloatsAreRejected) {
  for (const std::string_view bad : {"nan", "inf", "-inf"}) {
    SCOPED_TRACE(bad);
    const std::string scalar_toml =
        "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
        "[subsystems.planner]\ngain = " +
        std::string{bad} + "\n";
    auto sim_scalar = Sim::FromToml(scalar_toml);
    sim_scalar.add<Empty>("planner");
    Node& scalar_node = sim_scalar.node("planner");
    ExpectInvalidArgumentNaming(
        [&] { (void)scalar_node.param<double>("gain"); },
        {"planner", "gain", "finite"});
    ExpectInvalidArgumentNaming(
        [&] { (void)detail::NodeAccess::find_param(scalar_node, "gain"); },
        {"planner", "gain", "finite"});

    const std::string list_toml =
        "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
        "[subsystems.planner]\noffsets_m = [1.0, " +
        std::string{bad} + "]\n";
    auto sim_list = Sim::FromToml(list_toml);
    sim_list.add<Empty>("planner");
    Node& list_node = sim_list.node("planner");
    ExpectInvalidArgumentNaming(
        [&] { (void)list_node.param<std::vector<double>>("offsets_m"); },
        {"planner", "offsets_m", "element 1", "finite"});
    ExpectInvalidArgumentNaming(
        [&] { (void)detail::NodeAccess::find_param(list_node, "offsets_m"); },
        {"planner", "offsets_m", "element 1", "finite"});
  }
}

}  // namespace
}  // namespace talos
