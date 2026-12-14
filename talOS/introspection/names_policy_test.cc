// LintGraph target-policy, per-mode coverage, remapped-lane, actuator-output,
// operator-to-actuator hop-bound, and OperatorArming tests.

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/names_test_support.h"

namespace talos::introspect::naming {
namespace {

using names_test::About;
using names_test::ActuatorGraph;
using names_test::Describe;
using names_test::Errors;
using names_test::Find;
using names_test::LaneRead;
using names_test::Names;
using names_test::Sender;
using names_test::Watcher;

// A lane whose source no mode of the subsystem's policy lists is never read:
// a dead producer, refused before launch.
// REQ-CONTRACT-09
TEST(LintGraph, ALaneOutsideTheTargetPolicyIsAnError) {
  const std::vector<NodeShape> nodes = {
      {"aligner",
       "//robot/main_processor/aligner:node",
       {Sender("/drivetrain/target/align")}},
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Watcher("/drivetrain/target/teleop", 32, kSourceFlagOptional)}},
  };
  const auto diagnostics =
      LintGraph(nodes, {{"drivetrain", {"teleop", "auto"}}});
  EXPECT_NE(Find(diagnostics, Severity::ERROR, "/drivetrain/target/align"),
            nullptr)
      << Describe(diagnostics);

  // Listed: fine. A subsystem the policy map does not know is not checked.
  EXPECT_FALSE(HasError(
      LintGraph(nodes, {{"drivetrain", {"align", "teleop", "auto"}}})));
  EXPECT_FALSE(HasError(LintGraph(nodes, {{"shooter", {"teleop"}}})));
}

// Required coverage: each nonempty mode of a target-consuming subsystem's
// policy needs a writer on at least one of its lanes, judged per mode rather
// than over the union. Without it the gap is only a per-lane warning.
// REQ-CONTRACT-09
TEST(LintGraph, RequiredTargetCoverageIsCheckedPerMode) {
  const std::vector<NodeShape> nodes = {
      {"drivetrain",
       "//robot/drivetrain:node",
       {Watcher("/drivetrain/target/teleop", 32, kSourceFlagOptional),
        Watcher("/drivetrain/target/auto", 32, kSourceFlagOptional)}},
      {"driver", "//robot/driver:node", {Sender("/drivetrain/target/teleop")}},
  };
  const TargetSources sources{{"drivetrain", {"teleop", "auto", "pit"}}};
  struct Case {
    std::map<std::string, std::vector<std::string>, std::less<>> modes;
    const char* uncovered;  // nullptr: every mode is covered.
  };
  for (const auto& [modes, uncovered] : std::vector<Case>{
           // teleop is written; an empty mode needs nothing.
           {{{"teleop", {"teleop"}}, {"autonomous", {}}}, nullptr},
           // One written lane covers its mode.
           {{{"teleop", {"auto", "teleop"}}}, nullptr},
           // A declared but unwritten lane.
           {{{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}, "autonomous"},
           // A lane the subsystem does not even read.
           {{{"teleop", {"teleop"}}, {"test", {"pit"}}}, "test"},
       }) {
    const auto diagnostics =
        LintGraph(nodes, sources, {{"drivetrain", modes}}, true);
    if (uncovered == nullptr) {
      EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
      continue;
    }
    EXPECT_EQ(Errors(diagnostics), 1) << uncovered << Describe(diagnostics);
    const auto* error = Find(diagnostics, Severity::ERROR, "drivetrain");
    ASSERT_NE(error, nullptr) << uncovered << Describe(diagnostics);
    EXPECT_NE(error->message.find(uncovered), std::string::npos)
        << Describe(diagnostics);
  }

  const auto partial = LintGraph(
      nodes, sources,
      {{"drivetrain", {{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}}},
      false);
  EXPECT_FALSE(HasError(partial)) << Describe(partial);
  EXPECT_NE(Find(partial, Severity::WARNING, "/drivetrain/target/auto"),
            nullptr)
      << Describe(partial);
}

// Coverage judges the lanes the consumer reads, as its describe reports
// them, not the names its policy would give them: a remap that moved
// lift's teleop lane leaves the teleop mode uncovered although
// /lift/target/teleop, which lift no longer reads, has a writer. A Target
// lane read under a name that is not its own is a finding of its own, an
// error under coverage and a warning without, since neither its policy nor
// its writer can be judged; it is not "no target lane" either. The same
// graph without the remap passes.
// REQ-CONTRACT-09, REQ-SAFE-41
TEST(LintGraph, CoverageJudgesTheLanesTheConsumerReads) {
  const TargetSources sources{{"lift", {"teleop", "auto"}}};
  const TargetModeSources modes{
      {"lift", {{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}}};
  const auto graph = [](std::vector<SourceShape> lift_reads) {
    lift_reads.push_back(
        Sender(HardwareRequestTopic("lift"), 32, kSourceFlagHardwareRequest));
    return std::vector<NodeShape>{
        {"hardware_node",
         "//talOS/bridge:hardware_node",
         {Watcher(HardwareRequestTopic("lift"))},
         /*hardware_bridge=*/true},
        {"lift", "//robot/lift:node", std::move(lift_reads)},
        {"teleop", "//robot/teleop:node", {Sender("/lift/target/teleop")}},
        {"auto", "//robot/auto:node", {Sender("/lift/target/auto")}},
    };
  };

  const auto plain =
      graph({LaneRead("/lift/target/teleop"), LaneRead("/lift/target/auto")});
  const auto clean = LintGraph(plain, sources, modes, true);
  EXPECT_FALSE(HasError(clean)) << Describe(clean);
  EXPECT_TRUE(About(clean, "lift").empty()) << Describe(clean);

  const auto moved = graph(
      {LaneRead("/lift_left/target/teleop"), LaneRead("/lift/target/auto")});
  const auto required = LintGraph(moved, sources, modes, true);
  const auto lift = About(required, "lift");
  EXPECT_TRUE(std::any_of(lift.begin(), lift.end(),
                          [](const Diagnostic& d) {
                            return d.severity == Severity::ERROR &&
                                   Names(d.message, "teleop") &&
                                   Names(d.message, "/lift/target/teleop");
                          }))
      << "teleop is uncovered" << Describe(required);
  EXPECT_TRUE(std::any_of(lift.begin(), lift.end(),
                          [](const Diagnostic& d) {
                            return d.severity == Severity::ERROR &&
                                   Names(d.message, "/lift_left/target/teleop");
                          }))
      << "the moved lane is refused" << Describe(required);

  const auto development = LintGraph(moved, sources, modes, false);
  const auto* warned = Find(development, Severity::WARNING, "lift");
  ASSERT_NE(warned, nullptr) << Describe(development);
  EXPECT_TRUE(Names(warned->message, "/lift_left/target/teleop"))
      << Describe(development);
  EXPECT_EQ(Find(development, Severity::ERROR, "lift"), nullptr)
      << Describe(development);

  // Every lane moved: lift still consumes targets, so coverage judges it,
  // and it is not told that it reads no lane of its own.
  const auto all_moved = graph({LaneRead("/lift_left/target/teleop"),
                                LaneRead("/lift_left/target/auto")});
  const auto everything = LintGraph(all_moved, sources, modes, true);
  long uncovered = 0;
  for (const auto& d : About(everything, "lift")) {
    EXPECT_EQ(d.message.find("reads no target lane"), std::string::npos)
        << d.ToString();
    if (d.message.find("target coverage required") != std::string::npos)
      ++uncovered;
  }
  EXPECT_EQ(uncovered, 2) << Describe(everything);
}

// A remap that moves a talos::Target's lane to another name under its own
// subsystem, `/<subsystem>/target/<name>`, ties that lane to its policy
// source (TargetLanes, where the node's Target resolves `target/<source>`):
// its writer covers the source's modes and passes the lane policy, and an
// explicit Driver Station reader writing it for a teleop source must arm.
// Every other remap stays refused under coverage, naming the subsystem, the
// mode and the effective lane: a writer left at the old name or at a third
// one, a lane two sources of one subsystem share, a lane moved off the
// subsystem, and two subsystems moved onto one lane.
// REQ-CONTRACT-09, REQ-SAFE-14
TEST(LintGraph, ALaneARemapMovedWithinItsSubsystemIsJudgedAsItsSources) {
  const TargetSources sources{{"lift", {"teleop", "auto"}},
                              {"wrist", {"teleop"}}};
  const TargetModeSources modes{
      {"lift", {{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}},
      {"wrist", {{"teleop", {"teleop"}}}}};
  // lift reads `lift_reads` (as its describe reports them; /lift/target/auto
  // is written by an autonomous routine), wrist, when present, reads
  // `wrist_read`, and an explicit Driver Station reader writes `written`.
  struct Graph {
    std::vector<std::string> lift_reads;
    std::string written;
    std::uint32_t written_flags = kSourceFlagOperatorArming;
    std::string wrist_read;
  };
  const auto build = [](const Graph& g) {
    std::vector<SourceShape> requests = {Sender("/hw/state/driver_station"),
                                         Watcher(HardwareRequestTopic("lift"))};
    std::vector<SourceShape> lift;
    lift.reserve(g.lift_reads.size() + 1);
    for (const auto& lane : g.lift_reads) lift.push_back(LaneRead(lane));
    lift.push_back(
        Sender(HardwareRequestTopic("lift"), 32, kSourceFlagHardwareRequest));
    std::vector<SourceShape> driver = {Watcher("/hw/state/driver_station")};
    if (!g.written.empty())
      driver.push_back(Sender(g.written, 32, g.written_flags));
    std::vector<NodeShape> nodes = {
        {"lift", "//robot/lift:node", std::move(lift)},
        {"driver", "//robot/driver:node", std::move(driver)},
        {"routine", "//robot/routine:node", {Sender("/lift/target/auto")}},
    };
    if (!g.wrist_read.empty()) {
      requests.push_back(Watcher(HardwareRequestTopic("wrist")));
      nodes.push_back(
          {"wrist",
           "//robot/wrist:node",
           {LaneRead(g.wrist_read), Sender(HardwareRequestTopic("wrist"), 32,
                                           kSourceFlagHardwareRequest)}});
    }
    nodes.push_back({"hardware_node", "//talOS/bridge:hardware_node",
                     std::move(requests), /*hardware_bridge=*/true});
    return nodes;
  };
  // An error about `subject` naming the teleop mode and `lane`.
  const auto uncovered = [](const std::vector<Diagnostic>& diagnostics,
                            std::string_view subject, std::string_view lane) {
    const auto about = About(diagnostics, subject);
    return std::any_of(about.begin(), about.end(), [&](const Diagnostic& d) {
      return d.severity == Severity::ERROR &&
             d.message.find("target coverage required for mode 'teleop'") !=
                 std::string::npos &&
             Names(d.message, lane);
    });
  };
  const TargetLanes driver_lane{
      {"lift",
       {{"teleop", "/lift/target/driver"}, {"auto", "/lift/target/auto"}}}};

  {
    SCOPED_TRACE("moved within lift, written at its new name: covered");
    const auto nodes = build(
        {{"/lift/target/driver", "/lift/target/auto"}, "/lift/target/driver"});
    for (const bool coverage : {true, false}) {
      const auto diagnostics =
          LintGraph(nodes, sources, modes, coverage, driver_lane);
      EXPECT_FALSE(HasError(diagnostics)) << coverage << Describe(diagnostics);
    }
    // The tied lane is a teleop lane: an unarmed explicit Driver Station
    // reader writing it is refused, coverage or not.
    const auto unarmed = build({{"/lift/target/driver", "/lift/target/auto"},
                                "/lift/target/driver",
                                0});
    const auto refused = LintGraph(unarmed, sources, modes, false, driver_lane);
    const auto* arming = Find(refused, Severity::ERROR, "/lift/target/driver");
    ASSERT_NE(arming, nullptr) << Describe(refused);
    EXPECT_NE(arming->message.find("OperatorArming"), std::string::npos)
        << Describe(refused);
  }
  {
    SCOPED_TRACE("moved within lift, written at the old name");
    const auto diagnostics =
        LintGraph(build({{"/lift/target/driver", "/lift/target/auto"},
                         "/lift/target/teleop"}),
                  sources, modes, true, driver_lane);
    EXPECT_TRUE(uncovered(diagnostics, "lift", "/lift/target/driver"))
        << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("moved within lift, written at a third name");
    const auto diagnostics =
        LintGraph(build({{"/lift/target/driver", "/lift/target/auto"},
                         "/lift/target/joystick"}),
                  sources, modes, true, driver_lane);
    EXPECT_TRUE(uncovered(diagnostics, "lift", "/lift/target/driver"))
        << Describe(diagnostics);
    EXPECT_NE(Find(diagnostics, Severity::ERROR, "/lift/target/joystick"),
              nullptr)
        << "a lane no source reads stays outside the policy"
        << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("moved onto the auto lane, which the routine writes");
    const TargetLanes shared{
        {"lift",
         {{"teleop", "/lift/target/auto"}, {"auto", "/lift/target/auto"}}}};
    const auto diagnostics =
        LintGraph(build({{"/lift/target/auto", "/lift/target/auto"}, ""}),
                  sources, modes, true, shared);
    EXPECT_TRUE(uncovered(diagnostics, "lift", "/lift/target/auto"))
        << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("moved off lift, written at its new name");
    const TargetLanes away{{"lift",
                            {{"teleop", "/lift_left/target/teleop"},
                             {"auto", "/lift/target/auto"}}}};
    const auto diagnostics =
        LintGraph(build({{"/lift_left/target/teleop", "/lift/target/auto"},
                         "/lift_left/target/teleop"}),
                  sources, modes, true, away);
    EXPECT_TRUE(uncovered(diagnostics, "lift", "/lift_left/target/teleop"))
        << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("wrist moved onto lift's moved lane");
    TargetLanes both = driver_lane;
    both["wrist"]["teleop"] = "/lift/target/driver";
    const auto diagnostics =
        LintGraph(build({{"/lift/target/driver", "/lift/target/auto"},
                         "/lift/target/driver",
                         kSourceFlagOperatorArming,
                         "/lift/target/driver"}),
                  sources, modes, true, both);
    EXPECT_TRUE(uncovered(diagnostics, "wrist", "/lift/target/driver"))
        << Describe(diagnostics);
    EXPECT_FALSE(uncovered(diagnostics, "lift", "/lift/target/driver"))
        << Describe(diagnostics);
  }
}

// A node that opted out of the flush's live-target gate drives on
// robot_enabled alone: the lint names it, a warning while the graph does not
// require target coverage and an error while it does (commissioned = true
// implies it). It is then one finding: the no-target-lane warning, which
// the opt-out answers, stays silent.
// REQ-SAFE-42
TEST(LintGraph, UntargetedOutputsWarnAndErrorUnderTargetCoverage) {
  const auto nodes = ActuatorGraph("fixture", kSourceFlagUntargetedOutputs);
  for (const bool coverage : {false, true}) {
    SCOPED_TRACE(coverage ? "coverage required" : "coverage not required");
    const auto diagnostics = LintGraph(nodes, {}, {}, coverage);
    const auto findings = About(diagnostics, "fixture");
    ASSERT_EQ(findings.size(), 1u) << Describe(diagnostics);
    EXPECT_EQ(findings[0].severity,
              coverage ? Severity::ERROR : Severity::WARNING)
        << Describe(diagnostics);
    EXPECT_EQ(Errors(diagnostics), coverage ? 1 : 0) << Describe(diagnostics);
  }
}

// A node that writes its hardware request but reads no target lane never
// drives (the flush holds its outputs neutral without a live Target), so the
// lint warns, naming it, before anyone enables. A lane reader of its own, even
// of a lane nobody writes yet, silences it; so does having no outputs (no
// request). Another subsystem's lane is no consumer (a node's Target reads
// only its own lanes), nor is an observer's read of a lane.
// REQ-SAFE-41
TEST(LintGraph, AnActuatorNodeThatReadsNoTargetLaneIsWarned) {
  struct Case {
    const char* label;
    std::vector<NodeShape> nodes;
    bool warned;
  };
  for (const auto& [label, nodes, warned] : std::vector<Case>{
           {"request, no lane", ActuatorGraph("roller", 0), true},
           {"request and its teleop lane",
            ActuatorGraph(
                "roller", 0,
                {Watcher("/roller/target/teleop", 32, kSourceFlagOptional)}),
            false},
           {"request and another subsystem's lane",
            ActuatorGraph(
                "roller", 0,
                {Watcher("/arm/target/teleop", 32, kSourceFlagOptional)}),
            true},
           {"request and a lane read as an observer",
            ActuatorGraph("roller", 0,
                          {Watcher("/roller/target/teleop", 32,
                                   kSourceFlagOptional | kSourceFlagObserver)}),
            true},
           {"sensors only",
            {{"hardware_node",
              "//talOS/bridge:hardware_node",
              {Sender("/hw/state")},
              /*hardware_bridge=*/true},
             {"roller", "//robot/roller:node", {Watcher("/hw/state")}}},
            false},
       }) {
    SCOPED_TRACE(label);
    const auto diagnostics = LintGraph(nodes);
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    const auto findings = About(diagnostics, "roller");
    ASSERT_EQ(findings.size(), warned ? 1u : 0u) << Describe(diagnostics);
    if (warned) {
      EXPECT_EQ(findings[0].severity, Severity::WARNING);
      // The request it writes is named, since that is what makes it an
      // actuator node.
      EXPECT_NE(findings[0].message.find("/hw/request/roller"),
                std::string::npos)
          << findings[0].ToString();
    }
  }
}

// REQ-CONTRACT-09, REQ-RT-16: an operator producer (a non-bridge node reading
// /hw/state/driver_station and writing a target lane in a subsystem's teleop
// policy) reaching an actuator owner in more than 2 node hops over non-/hw,
// non-observer command-flow edges (target/request/command; teleop-policy target
// lanes out of the producer; not expanding past an actuator owner) is a warning
// naming the producer, the actuator owner, the hop count, and the shortest node
// chain.
TEST(LintGraph, OperatorToActuatorPathOverTwoHopsWarns) {
  const auto bridge = [](std::vector<SourceShape> requests) {
    requests.push_back(Sender("/hw/state/driver_station"));
    return NodeShape{"hardware_node", "//talOS/bridge:hardware_node",
                     std::move(requests), /*hardware_bridge=*/true};
  };

  {
    SCOPED_TRACE("1-hop direct teleop -> arm is clean");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/arm/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{{"arm", {{"teleop", {"teleop"}}}}};
    const auto diagnostics = LintGraph(nodes, {{"arm", {"teleop"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("2-hop teleop -> planner -> arm is clean");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop"), Sender("/arm/target/planner")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/planner"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"arm", {{"teleop", {"planner"}}}},
    };
    const auto diagnostics = LintGraph(
        nodes, {{"planner", {"teleop"}}, {"arm", {"planner"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("3-hop teleop -> planner -> coordinator -> arm warns");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"coordinator", {{"teleop", {"planner"}}}},
        {"arm", {{"teleop", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"teleop"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    const auto* warning = Find(diagnostics, Severity::WARNING, "teleop");
    ASSERT_NE(warning, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(warning->message, "teleop")) << warning->message;
    EXPECT_TRUE(Names(warning->message, "arm")) << warning->message;
    EXPECT_NE(warning->message.find('3'), std::string::npos)
        << warning->message;
    EXPECT_NE(warning->message.find("teleop -> planner -> coordinator -> arm"),
              std::string::npos)
        << warning->message;
    EXPECT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "autonomous DS reader writing only an auto lane does not warn");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"autonomous",
         "//robot/autonomous:node",
         {Watcher("/hw/state/driver_station"), Sender("/planner/target/auto")}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/auto"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"autonomous", {"auto"}}, {"teleop", {"teleop"}}}},
        {"coordinator", {{"autonomous", {"planner"}}}},
        {"arm", {{"autonomous", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"auto", "teleop"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("observer edges are not traversed");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming),
          Sender("/teleop/state")}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop")}},
        {"telemetry",
         "//talOS/telemetry:node",
         {Watcher("/teleop/state", 32, kSourceFlagObserver),
          Sender("/coordinator/target/telemetry")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/telemetry"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"coordinator", {{"teleop", {"telemetry"}}}},
        {"arm", {{"teleop", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"teleop"}},
                                        {"coordinator", {"telemetry"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "state feedback out of an actuator owner does not cause a false "
        "positive on another subsystem");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/drivetrain"),
                Watcher("/hw/request/shooter")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/drivetrain/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"drivetrain",
         "//robot/drivetrain:node",
         {Watcher("/drivetrain/target/teleop"), Sender("/drivetrain/state"),
          Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest)}},
        {"pose",
         "//robot/pose:node",
         {Watcher("/drivetrain/state"), Sender("/pose/state")}},
        {"shooter",
         "//robot/shooter:node",
         {Watcher("/pose/state"), Watcher("/shooter/target/auto"),
          Sender("/hw/request/shooter", 32, kSourceFlagHardwareRequest)}},
        {"autonomous",
         "//robot/autonomous:node",
         {Sender("/shooter/target/auto")}},
    };
    const TargetModeSources modes{
        {"drivetrain", {{"teleop", {"teleop"}}}},
        {"shooter", {{"autonomous", {"auto"}}}},
    };
    const auto diagnostics = LintGraph(
        nodes, {{"drivetrain", {"teleop"}}, {"shooter", {"auto"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "dual teleop and auto producer does not warn via its 3-hop auto lane");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/drivetrain"), Watcher("/hw/request/arm")}),
        {"operator",
         "//robot/operator:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/drivetrain/target/teleop", 32, kSourceFlagOperatorArming),
          Sender("/planner/target/auto")}},
        {"drivetrain",
         "//robot/drivetrain:node",
         {Watcher("/drivetrain/target/teleop"),
          Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/auto"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"drivetrain", {{"teleop", {"teleop"}}}},
        {"planner", {{"autonomous", {"auto"}}}},
        {"coordinator", {{"autonomous", {"planner"}}}},
        {"arm", {{"autonomous", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"drivetrain", {"teleop"}},
                                        {"planner", {"auto"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "reading producer status does not mask a real 3-hop command chain");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"), Sender("/teleop/status"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/teleop/status"), Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"coordinator", {{"teleop", {"planner"}}}},
        {"arm", {{"teleop", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"teleop"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    ASSERT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
    const auto* warning = Find(diagnostics, Severity::WARNING, "teleop");
    ASSERT_NE(warning, nullptr) << Describe(diagnostics);
    EXPECT_NE(warning->message.find("teleop -> planner -> coordinator -> arm"),
              std::string::npos)
        << warning->message;
  }

  {
    SCOPED_TRACE("3-hop path via request and command roles warns");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop"), Sender("/coordinator/request")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/request"), Sender("/arm/command")}},
        {"autonomous", "//robot/autonomous:node", {Sender("/arm/target/auto")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/command"), Watcher("/arm/target/auto"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"arm", {{"autonomous", {"auto"}}}},
    };
    const auto diagnostics =
        LintGraph(nodes, {{"planner", {"teleop"}}, {"arm", {"auto"}}}, modes);
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    ASSERT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
    const auto* warning = Find(diagnostics, Severity::WARNING, "teleop");
    ASSERT_NE(warning, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(warning->message, "teleop")) << warning->message;
    EXPECT_TRUE(Names(warning->message, "arm")) << warning->message;
    EXPECT_NE(warning->message.find('3'), std::string::npos)
        << warning->message;
    EXPECT_NE(warning->message.find("teleop -> planner -> coordinator -> arm"),
              std::string::npos)
        << warning->message;
  }

  {
    SCOPED_TRACE(
        "actuator owner emitting target and command edges does not expand past "
        "the first actuator owner");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/drivetrain"), Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/drivetrain/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"drivetrain",
         "//robot/drivetrain:node",
         {Watcher("/drivetrain/target/teleop"),
          Sender("/coordinator/target/drivetrain"),
          Sender("/coordinator/command"),
          Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest)}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/drivetrain"),
          Watcher("/coordinator/command"), Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"drivetrain", {{"teleop", {"teleop"}}}},
        {"coordinator", {{"teleop", {"drivetrain"}}}},
        {"arm", {{"teleop", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"drivetrain", {"teleop"}},
                                        {"coordinator", {"drivetrain"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "diamond graph with both 1-hop and 3-hop paths uses shortest path and "
        "does not warn");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"teleop",
         "//robot/teleop:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/planner/target/teleop", 32, kSourceFlagOperatorArming),
          Sender("/arm/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/teleop"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"), Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"teleop"}}}},
        {"coordinator", {{"teleop", {"planner"}}}},
        {"arm", {{"teleop", {"teleop", "coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"teleop"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"teleop", "coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }
}

// REQ-SAFE-14, REQ-CONTRACT-09: an explicit Driver Station reader writing a
// teleop-policy target lane without kSourceFlagOperatorArming is an error
// naming the lane and node. Armed lanes, autonomous-only lanes, internal-only
// DS watchers (kSourceFlagInternalDriverStation, modeling coordinators like
// Superstructure), and observer DS watchers pass; internal-only DS watchers
// are also excluded from operator-producer 2-hop warnings.
TEST(LintGraph, OperatorProducerTeleopLaneWithoutArmingIsAnError) {
  const auto bridge = [](std::vector<SourceShape> requests) {
    requests.push_back(Sender("/hw/state/driver_station"));
    return NodeShape{"hardware_node", "//talOS/bridge:hardware_node",
                     std::move(requests), /*hardware_bridge=*/true};
  };

  {
    SCOPED_TRACE("explicit DS + unarmed teleop lane errors naming lane & node");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"driver",
         "//robot/driver:node",
         {Watcher("/hw/state/driver_station"), Sender("/arm/target/teleop")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{{"arm", {{"teleop", {"teleop"}}}}};
    const auto diagnostics = LintGraph(nodes, {{"arm", {"teleop"}}}, modes);
    ASSERT_TRUE(HasError(diagnostics)) << Describe(diagnostics);
    const auto* err = Find(diagnostics, Severity::ERROR, "/arm/target/teleop");
    ASSERT_NE(err, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(err->message, "driver")) << err->message;
    EXPECT_NE(err->message.find("OperatorArming"), std::string::npos)
        << err->message;
    EXPECT_NE(err->message.find("REQ-SAFE-14"), std::string::npos)
        << err->message;
    EXPECT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("one armed + one unarmed teleop lane errors only on unarmed");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm"), Watcher("/hw/request/intake")}),
        {"driver",
         "//robot/driver:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/arm/target/teleop", 32, kSourceFlagOperatorArming),
          Sender("/intake/target/teleop")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
        {"intake",
         "//robot/intake:node",
         {Watcher("/intake/target/teleop"),
          Sender("/hw/request/intake", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"arm", {{"teleop", {"teleop"}}}},
        {"intake", {{"teleop", {"teleop"}}}},
    };
    const auto diagnostics =
        LintGraph(nodes, {{"arm", {"teleop"}}, {"intake", {"teleop"}}}, modes);
    ASSERT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
    EXPECT_EQ(Find(diagnostics, Severity::ERROR, "/arm/target/teleop"),
              nullptr);
    const auto* err =
        Find(diagnostics, Severity::ERROR, "/intake/target/teleop");
    ASSERT_NE(err, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(err->message, "driver")) << err->message;
  }

  {
    SCOPED_TRACE("explicit DS + armed teleop lane is clean");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"driver",
         "//robot/driver:node",
         {Watcher("/hw/state/driver_station"),
          Sender("/arm/target/teleop", 32, kSourceFlagOperatorArming)}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{{"arm", {{"teleop", {"teleop"}}}}};
    const auto diagnostics = LintGraph(nodes, {{"arm", {"teleop"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("explicit DS + autonomous-only lane without arming is clean");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"autonomous",
         "//robot/autonomous:node",
         {Watcher("/hw/state/driver_station"), Sender("/arm/target/auto")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/auto"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"arm", {{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}}};
    const auto diagnostics =
        LintGraph(nodes, {{"arm", {"teleop", "auto"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "internal-only DS watcher (Superstructure coordinator) + teleop lane "
        "is clean and excluded from operator-producer 2-hop warning");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"superstructure",
         "//robot/superstructure:node",
         {Watcher("/hw/state/driver_station", 32,
                  kSourceFlagInternalDriverStation),
          Sender("/planner/target/superstructure")}},
        {"planner",
         "//robot/planner:node",
         {Watcher("/planner/target/superstructure"),
          Sender("/coordinator/target/planner")}},
        {"coordinator",
         "//robot/coordinator:node",
         {Watcher("/coordinator/target/planner"),
          Sender("/arm/target/coordinator")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/coordinator"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{
        {"planner", {{"teleop", {"superstructure"}}}},
        {"coordinator", {{"teleop", {"planner"}}}},
        {"arm", {{"teleop", {"coordinator"}}}},
    };
    const auto diagnostics = LintGraph(nodes,
                                       {{"planner", {"superstructure"}},
                                        {"coordinator", {"planner"}},
                                        {"arm", {"coordinator"}}},
                                       modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE("observer DS watcher + unarmed teleop lane is clean");
    const std::vector<NodeShape> nodes = {
        bridge({Watcher("/hw/request/arm")}),
        {"replay_driver",
         "//robot/replay_driver:node",
         {Watcher("/hw/state/driver_station", 32, kSourceFlagObserver),
          Sender("/arm/target/teleop")}},
        {"arm",
         "//robot/arm:node",
         {Watcher("/arm/target/teleop"),
          Sender("/hw/request/arm", 32, kSourceFlagHardwareRequest)}},
    };
    const TargetModeSources modes{{"arm", {{"teleop", {"teleop"}}}}};
    const auto diagnostics = LintGraph(nodes, {{"arm", {"teleop"}}}, modes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }

  {
    SCOPED_TRACE(
        "remapped teleop lane on a non-lane-shaped topic still requires "
        "OperatorArming (command role, state role, and self-remap), while "
        "armed or autonomous-only remaps pass");
    const TargetSources sources{{"lift", {"teleop", "auto"}}};
    const TargetModeSources modes{
        {"lift", {{"teleop", {"teleop"}}, {"autonomous", {"auto"}}}}};

    // Unarmed explicit DS reader writing /operator/command/lift where lift's
    // Target reads target/teleop -> refused regardless of coverage.
    {
      const TargetLanes remapped{{"lift",
                                  {{"teleop", "/operator/command/lift"},
                                   {"auto", "/lift/target/auto"}}}};
      const std::vector<NodeShape> unarmed = {
          bridge({Watcher("/hw/request/lift")}),
          {"driver",
           "//robot/driver:node",
           {Watcher("/hw/state/driver_station"),
            Sender("/operator/command/lift")}},
          {"lift",
           "//robot/lift:node",
           {LaneRead("/operator/command/lift"),
            Sender("/hw/request/lift", 32, kSourceFlagHardwareRequest)}},
      };
      for (const bool coverage : {false, true}) {
        const auto diagnostics =
            LintGraph(unarmed, sources, modes, coverage, remapped);
        const auto* err =
            Find(diagnostics, Severity::ERROR, "/operator/command/lift");
        ASSERT_NE(err, nullptr) << coverage << Describe(diagnostics);
        EXPECT_TRUE(Names(err->message, "driver")) << err->message;
        EXPECT_NE(err->message.find("OperatorArming"), std::string::npos)
            << err->message;
        EXPECT_NE(err->message.find("REQ-SAFE-14"), std::string::npos)
            << err->message;
      }

      // Armed writer on the same remapped non-lane topic produces no
      // OperatorArming error.
      const std::vector<NodeShape> armed = {
          bridge({Watcher("/hw/request/lift")}),
          {"driver",
           "//robot/driver:node",
           {Watcher("/hw/state/driver_station"),
            Sender("/operator/command/lift", 32, kSourceFlagOperatorArming)}},
          {"lift",
           "//robot/lift:node",
           {LaneRead("/operator/command/lift"),
            Sender("/hw/request/lift", 32, kSourceFlagHardwareRequest)}},
      };
      const auto armed_diags =
          LintGraph(armed, sources, modes, false, remapped);
      EXPECT_EQ(Find(armed_diags, Severity::ERROR, "/operator/command/lift"),
                nullptr)
          << Describe(armed_diags);
    }

    // Non-command role (/driver/state) remapped as lift's teleop lane is also
    // refused unarmed.
    {
      const TargetLanes state_remap{
          {"lift",
           {{"teleop", "/driver/state"}, {"auto", "/lift/target/auto"}}}};
      const std::vector<NodeShape> nodes = {
          bridge({Watcher("/hw/request/lift")}),
          {"driver",
           "//robot/driver:node",
           {Watcher("/hw/state/driver_station"), Sender("/driver/state")}},
          {"lift",
           "//robot/lift:node",
           {LaneRead("/driver/state"),
            Sender("/hw/request/lift", 32, kSourceFlagHardwareRequest)}},
      };
      const auto diagnostics =
          LintGraph(nodes, sources, modes, false, state_remap);
      const auto* err = Find(diagnostics, Severity::ERROR, "/driver/state");
      ASSERT_NE(err, nullptr) << Describe(diagnostics);
      EXPECT_TRUE(Names(err->message, "driver")) << err->message;
      EXPECT_NE(err->message.find("OperatorArming"), std::string::npos)
          << err->message;
    }

    // Self-remap: lift itself reading DS explicitly and publishing /lift/state
    // while its Target reads target/teleop on /lift/state is refused unarmed,
    // matching node startup (TeleopLaneReason).
    {
      const TargetLanes self_remap{
          {"lift", {{"teleop", "/lift/state"}, {"auto", "/lift/target/auto"}}}};
      const std::vector<NodeShape> nodes = {
          bridge({Watcher("/hw/request/lift")}),
          {"lift",
           "//robot/lift:node",
           {Watcher("/hw/state/driver_station"), LaneRead("/lift/state"),
            Sender("/lift/state"),
            Sender("/hw/request/lift", 32, kSourceFlagHardwareRequest)}},
      };
      const auto diagnostics =
          LintGraph(nodes, sources, modes, false, self_remap);
      const auto* err = Find(diagnostics, Severity::ERROR, "/lift/state");
      ASSERT_NE(err, nullptr) << Describe(diagnostics);
      EXPECT_TRUE(Names(err->message, "lift")) << err->message;
      EXPECT_NE(err->message.find("OperatorArming"), std::string::npos)
          << err->message;
    }

    // Non-lane-shaped remap of an autonomous-only source requires no arming.
    {
      const TargetLanes auto_remap{{"lift",
                                    {{"teleop", "/lift/target/teleop"},
                                     {"auto", "/operator/command/auto"}}}};
      const std::vector<NodeShape> nodes = {
          bridge({Watcher("/hw/request/lift")}),
          {"autonomous",
           "//robot/autonomous:node",
           {Watcher("/hw/state/driver_station"),
            Sender("/operator/command/auto")}},
          {"lift",
           "//robot/lift:node",
           {LaneRead("/operator/command/auto"),
            Sender("/hw/request/lift", 32, kSourceFlagHardwareRequest)}},
      };
      const auto diagnostics =
          LintGraph(nodes, sources, modes, false, auto_remap);
      EXPECT_EQ(Find(diagnostics, Severity::ERROR, "/operator/command/auto"),
                nullptr)
          << Describe(diagnostics);
    }
  }
}

}  // namespace
}  // namespace talos::introspect::naming
