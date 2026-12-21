// Core LintGraph checks: structural validity, reader/writer constraints,
// namespace ownership, roster names, type/layout agreement, optional/observer
// semantics, alert-field schema rules, and diagnostic ordering.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "gtest/gtest.h"
#include "schema_test/shapes_generated.h"
#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/names_test_support.h"
#include "talOS/schema/identity.h"

namespace talos::introspect::naming {
namespace {

using event::SourceKind;
using names_test::About;
using names_test::Describe;
using names_test::Errors;
using names_test::Find;
using names_test::LaneRead;
using names_test::Names;
using names_test::Sender;
using names_test::Typed;
using names_test::Watcher;

// A linter that cries wolf is worse than none: a correct graph using every
// exemption (reserved namespaces, external and optional ends, observers,
// timer labels that would fail as topic names) produces no finding at all.
TEST(LintGraph, ACorrectGraphProducesNoFindings) {
  ASSERT_TRUE(CheckTopicName("swerve").has_value());
  const std::vector<NodeShape> nodes = {
      {"hardware_node",
       "//talOS/bridge:hardware_node",
       // /hw/* is published for a controller that is not a node, and
       // /hw/command is consumed over UDP.
       {Sender("/hw/state"), Sender("/hw/state/driver_station"),
        Sender("/hw/command", 32, kSourceFlagExternal),
        Watcher("/hw/request/drivetrain")},
       /*hardware_bridge=*/true},
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {{SourceKind::TIMER, "swerve", 0, 0},
        Watcher("/drivetrain/target/teleop", 32, kSourceFlagOptional),
        // Simulation ground truth, absent from a robot session.
        Watcher("/sim/state", 32, kSourceFlagOptional),
        Watcher("/hw/state"),
        Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest),
        Sender("/drivetrain/state")}},
      {"driver",
       "//robot/main_processor/driver:node",
       {Watcher("/hw/state/driver_station"),
        Sender("/drivetrain/target/teleop")}},
      {"odometry",
       "//robot/main_processor/odometry:node",
       {Watcher("/drivetrain/state"), Sender("/odometry/state")}},
      {"telemetry",
       "//talOS/telemetry:node",
       {Watcher("/drivetrain/state", 32, kSourceFlagObserver),
        Watcher("/odometry/state"),
        Sender("/talos/telemetry", 32, kSourceFlagExternal)}},
  };
  const auto diagnostics =
      LintGraph(nodes, {{"drivetrain", {"teleop", "auto"}}});
  EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
}

// Nine to 32 readers of one topic, observers included, lint clean; a 33rd is
// an error naming the topic and the limit. Nine is the first count the
// eight-slot table refused; 32 is about twice the Driver Station readers of
// a robot with six mechanisms.
// REQ-CONTRACT-36, REQ-CONTRACT-09
TEST(LintGraph, ReaderLimitIncludesObserversAndAllowsExactlyTheLimit) {
  // Written out, not MAX_READERS, so that a smaller table fails here.
  constexpr std::size_t kRequiredReaders = 32;
  std::vector<NodeShape> nodes = {
      {"drivetrain", "//robot/drivetrain:node", {Sender("/drivetrain/state")}}};
  for (std::size_t i = 0; i < kRequiredReaders; ++i) {
    // Every other reader an observer: both kinds take a slot.
    const auto name = "reader_" + std::to_string(i);
    nodes.push_back(
        {name,
         "//robot/" + name + ":node",
         {Watcher("/drivetrain/state", 32,
                  i % 2 == 0 ? kSourceFlagObserver : std::uint32_t{0})}});
    if (nodes.size() - 1 < 9) continue;
    SCOPED_TRACE(std::to_string(nodes.size() - 1) + " readers");
    const auto diagnostics = LintGraph(nodes);
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
  }
  nodes.push_back(
      {"consumer", "//robot/consumer:node", {Watcher("/drivetrain/state")}});
  const auto diagnostics = LintGraph(nodes);
  const auto* error = Find(diagnostics, Severity::ERROR, "/drivetrain/state");
  ASSERT_NE(error, nullptr) << Describe(diagnostics);
  EXPECT_NE(error->message.find(std::to_string(kRequiredReaders)),
            std::string::npos)
      << error->message;
}

// The defect this protocol exists to catch: both ends present, both valid
// names, different strings, so the reader is waiting on a topic nobody writes.
// REQ-CONTRACT-09
TEST(LintGraph, AReadTopicNobodyWritesIsAnError) {
  const std::vector<NodeShape> nodes = {
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Sender("/hw/request/drive_train")}},
      {"hardware_node",
       "//talOS/bridge:hardware_node",
       {Watcher("/hw/request/drivetrain")}},
  };
  const auto diagnostics = LintGraph(nodes);
  EXPECT_NE(Find(diagnostics, Severity::ERROR, "/hw/request/drivetrain"),
            nullptr)
      << Describe(diagnostics);
}

// REQ-SAFE-27: the roster's bridge writes the hw namespace, and
// /hw/request/<node> is written only by <node>'s devices-layer flush
// (kSourceFlagHardwareRequest), the one path that gates a request on
// robot_enabled and update(). A plain publisher on a node's own request, the
// flush aimed at another node's, or a node faking the bridge's state are each
// one error on that topic. The bridge is its roster slot, not its name: a
// replacement bridge binary may call itself anything, and a node calling
// itself hardware_node gains nothing.
// REQ-CONTRACT-09, REQ-SAFE-27
TEST(LintGraph, OnlyTheBridgeAndEachNodesFlushWriteTheHwNamespace) {
  struct Case {
    const char* writer;
    bool bridge;
    SourceShape source;
    bool error;
  };
  for (const auto& [writer, bridge, source, error] : std::vector<Case>{
           {"drivetrain", false,
            Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest),
            false},
           {"drivetrain", false, Sender("/hw/request/drivetrain"), true},
           {"rogue", false,
            Sender("/hw/request/drivetrain", 32, kSourceFlagHardwareRequest),
            true},
           {"rogue", false, Sender("/hw/state"), true},
           {"hardware_node", false, Sender("/hw/state"), true},
           {"rio_bridge", true, Sender("/hw/state"), false},
           {"hardware_node", true, Sender("/hw/request/drivetrain"), true},
       }) {
    const std::vector<NodeShape> nodes = {
        {writer, std::string{"//robot/"} + writer + ":node", {source}, bridge},
        {"reader", "//robot/reader:node", {Watcher(source.name)}},
    };
    const auto diagnostics = LintGraph(nodes);
    const auto label = std::string{writer} + " writing " + source.name;
    ASSERT_EQ(Errors(diagnostics), error ? 1 : 0)
        << label << Describe(diagnostics);
    if (error) {
      EXPECT_NE(Find(diagnostics, Severity::ERROR, source.name), nullptr)
          << label << Describe(diagnostics);
    }
  }
}

// One writer per topic keeps the dispatch log replayable. Both writers are
// named, because one of them has to be moved to its own lane.
// REQ-CONTRACT-09: two writers on one topic are a lint error naming both.
TEST(LintGraph, TwoWritersIsAnErrorNamingBoth) {
  const std::vector<NodeShape> nodes = {
      {"autonomous",
       "//robot/main_processor/autonomous:node",
       {Sender("/drivetrain/target/teleop")}},
      {"driver",
       "//robot/main_processor/driver:node",
       {Sender("/drivetrain/target/teleop")}},
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Watcher("/drivetrain/target/teleop")}},
  };
  const auto diagnostics = LintGraph(nodes);
  const auto* error =
      Find(diagnostics, Severity::ERROR, "/drivetrain/target/teleop");
  ASSERT_NE(error, nullptr) << Describe(diagnostics);
  EXPECT_NE(error->message.find("autonomous"), std::string::npos);
  EXPECT_NE(error->message.find("driver"), std::string::npos);
}

// The owner segment names the subject: state-like roles are published by it,
// target-like roles are published by anyone but it. Only the writing end makes
// that claim (ACorrectGraphProducesNoFindings reads others' topics).
TEST(LintGraph, OwnerRolesFlowTheRightWay) {
  struct Case {
    const char* writer;
    const char* topic;
  };
  for (const auto& [writer, topic] : std::vector<Case>{
           {"odometry", "/drivetrain/state"},
           {"drivetrain", "/drivetrain/target/teleop"},
       }) {
    const std::vector<NodeShape> nodes = {
        {writer, std::string{"//robot/"} + writer + ":node", {Sender(topic)}},
        {"reader", "//robot/reader:node", {Watcher(topic)}},
    };
    const auto diagnostics = LintGraph(nodes);
    EXPECT_NE(Find(diagnostics, Severity::ERROR, topic), nullptr)
        << writer << " writing " << topic << Describe(diagnostics);
  }
}

// A finding names a node by the roster's name for it, its [subsystems.<name>]
// key, and adds the name its binary describes itself as when the two differ:
// the user finds the first in the config, and the lint judged the second.
// REQ-SAFE-27, REQ-CONTRACT-09
TEST(LintGraph, AFindingNamesANodeByItsRosterName) {
  NodeShape alpha{
      "beta",
      "//robot/beta:node",
      {Sender("/hw/state"), Sender("/alpha/state"),
       Sender(HardwareRequestTopic("beta"), 32,
              kSourceFlagHardwareRequest | kSourceFlagUntargetedOutputs),
       LaneRead("/lift/target/teleop")}};
  alpha.roster_name = "alpha";
  const std::vector<NodeShape> nodes = {
      alpha,
      {"gamma", "//robot/gamma:node", {Sender("/alpha/state")}},
      {"hardware_node",
       "//talOS/bridge:hardware_node",
       {Watcher("/hw/state"), Watcher("/alpha/state"),
        Watcher(HardwareRequestTopic("beta"))},
       /*hardware_bridge=*/true},
  };
  const auto diagnostics = LintGraph(nodes);

  const auto* hw = Find(diagnostics, Severity::ERROR, "/hw/state");
  ASSERT_NE(hw, nullptr) << Describe(diagnostics);
  EXPECT_TRUE(Names(hw->message, "alpha") && Names(hw->message, "beta"))
      << Describe(diagnostics);
  const auto state = About(diagnostics, "/alpha/state");
  const auto finding = [&state](std::string_view words) {
    const auto it =
        std::find_if(state.begin(), state.end(), [&](const Diagnostic& d) {
          return d.message.find(words) != std::string::npos;
        });
    return it == state.end() ? std::string{} : it->message;
  };
  const std::string writers = finding("writers");
  EXPECT_TRUE(Names(writers, "alpha") && Names(writers, "beta") &&
              Names(writers, "gamma"))
      << Describe(diagnostics);
  EXPECT_NE(finding("published by 'alpha'"), "") << Describe(diagnostics);
  // A finding about the node is about its roster name, and the remap it
  // names is that subsystem's table.
  EXPECT_TRUE(About(diagnostics, "beta").empty()) << Describe(diagnostics);
  const auto about_alpha = About(diagnostics, "alpha");
  EXPECT_EQ(about_alpha.size(), 2U) << Describe(diagnostics);
  EXPECT_TRUE(std::any_of(about_alpha.begin(), about_alpha.end(),
                          [](const Diagnostic& d) {
                            return d.message.find("[subsystems.alpha.remap]") !=
                                   std::string::npos;
                          }))
      << Describe(diagnostics);
}

// A node runs under the name its binary describes itself by, so a topic's
// owner segment is judged against that name; one naming the subsystem key of
// such a node is still warned, but the warning says whose key it is rather
// than that no node of that name is in the session.
// REQ-CONTRACT-09
TEST(LintGraph, AnOwnerSegmentNamingASubsystemKeySaysWhoseItIs) {
  NodeShape alpha{"beta",
                  "//robot/beta:node",
                  {Sender("/alpha/state"), Sender("/beta/status")}};
  alpha.roster_name = "alpha";
  const std::vector<NodeShape> nodes = {
      alpha,
      {"gamma",
       "//robot/gamma:node",
       {Watcher("/alpha/state"), Watcher("/beta/status")}},
  };
  const auto diagnostics = LintGraph(nodes);
  const auto owner = [&diagnostics](std::string_view topic) {
    for (const auto& d : About(diagnostics, topic))
      if (d.message.find("owner segment") != std::string::npos)
        return std::optional<Diagnostic>{d};
    return std::optional<Diagnostic>{};
  };
  // The described name is the owner it runs as: no owner finding.
  EXPECT_FALSE(owner("/beta/status").has_value()) << Describe(diagnostics);
  const auto finding = owner("/alpha/state");
  ASSERT_TRUE(finding.has_value()) << Describe(diagnostics);
  EXPECT_EQ(finding->severity, Severity::WARNING);
  EXPECT_EQ(finding->message.find("not a node in this session"),
            std::string::npos)
      << finding->message;
  EXPECT_TRUE(Names(finding->message, "beta")) << finding->message;
}

// Both ends of a topic must agree on its type: by size when there is no schema
// (a registry snapshot) or when both share a schema (e.g. talos.Bytes), else by
// schema name and hash (a field can change type without changing size), and on
// the ring layout (slots and alignment) the segment is created with.
// A disagreement is exactly one error on the topic, naming both nodes.
// REQ-CONTRACT-09
TEST(LintGraph, BothEndsMustAgreeOnTypeAndRingLayout) {
  struct Case {
    std::uint32_t bytes;
    const char* writer_schema;  // nullptr: an untyped (registry) shape.
    const char* reader_schema;
    std::uint64_t writer_hash;
    std::uint64_t reader_hash;
    std::uint32_t alignment;
    std::uint32_t slots;
    bool error;
  };
  const std::uint64_t bytes_hash = schema::BytesHash();
  for (const auto& [bytes, writer_schema, reader_schema, writer_hash,
                    reader_hash, alignment, slots, error] : std::vector<Case>{
           {24, nullptr, nullptr, 0, 0, 8, 0, false},
           {32, nullptr, nullptr, 0, 0, 8, 0, true},
           {24, "shooter.State", "shooter.State", 0x1, 0x1, 8, 1024, false},
           {24, "shooter.State", "shooter.OldState", 0x1, 0x2, 8, 1024, true},
           // Schema name-only mismatch with equal hash.
           {24, "shooter.State", "shooter.OldState", 0x1, 0x1, 8, 1024, true},
           // Schema hash-only mismatch with equal name.
           {24, "shooter.State", "shooter.State", 0x1, 0x3, 8, 1024, true},
           // Slot count mismatch with equal schema, size and alignment.
           {24, "shooter.State", "shooter.State", 0x1, 0x1, 8, 64, true},
           // Alignment-only mismatch with equal schema, size and slots.
           {24, "shooter.State", "shooter.State", 0x1, 0x1, 4, 1024, true},
           // Byte-topic ends with equal schema/hash must still agree on size.
           {24, "talos.Bytes", "talos.Bytes", bytes_hash, bytes_hash, 8, 1024,
            false},
           {32, "talos.Bytes", "talos.Bytes", bytes_hash, bytes_hash, 8, 1024,
            true},
       }) {
    SourceShape writer = Sender("/shooter/state", 24);
    SourceShape reader = Watcher("/shooter/state", bytes);
    if (writer_schema != nullptr) {
      writer = Typed(writer, writer_schema, writer_hash, 1024, 8);
      reader = Typed(reader, reader_schema, reader_hash, slots, alignment);
    }
    const std::vector<NodeShape> nodes = {
        {"shooter", "//robot/shooter:node", {writer}},
        {"odometry", "//robot/odometry:node", {reader}},
    };
    const auto diagnostics = LintGraph(nodes);
    const auto label = std::to_string(bytes) + " " +
                       (reader_schema ? reader_schema : "-") + " " +
                       std::to_string(reader_hash) + " " +
                       std::to_string(alignment) + " " + std::to_string(slots);
    ASSERT_EQ(Errors(diagnostics), error ? 1 : 0)
        << label << Describe(diagnostics);
    if (!error) continue;
    const auto* finding = Find(diagnostics, Severity::ERROR, "/shooter/state");
    ASSERT_NE(finding, nullptr) << label << Describe(diagnostics);
    EXPECT_NE(finding->message.find("shooter"), std::string::npos);
    EXPECT_NE(finding->message.find("odometry"), std::string::npos);
  }
}

// What is normal during development or in a partial launch warns rather than
// refusing the launch: an unread topic, a policy lane nobody writes yet, an
// owner that is not in this session.
TEST(LintGraph, DevelopmentGapsAreWarningsNotErrors) {
  struct Case {
    std::vector<NodeShape> nodes;
    const char* subject;
  };
  for (const auto& [nodes, subject] : std::vector<Case>{
           {{{"telemetry",
              "//talOS/telemetry:node",
              {Sender("/talos/telemetry")}}},
            "/talos/telemetry"},
           {{{"drivetrain",
              "//robot/drivetrain:node",
              {Watcher("/drivetrain/target/auto", 32, kSourceFlagOptional)}}},
            "/drivetrain/target/auto"},
           {{{"drivetrain",
              "//robot/drivetrain:node",
              {Watcher("/shooterr/target")}},
             {"driver", "//robot/driver:node", {Sender("/shooterr/target")}}},
            "/shooterr/target"},
       }) {
    const auto diagnostics = LintGraph(nodes, {{"drivetrain", {"auto"}}});
    EXPECT_FALSE(HasError(diagnostics)) << subject << Describe(diagnostics);
    EXPECT_NE(Find(diagnostics, Severity::WARNING, subject), nullptr)
        << subject << Describe(diagnostics);
  }
}

// REQ-CONTRACT-09: a topic no node reads warns. One an observer records
// (telemetry) is read when the owner publishes it (state, status, event,
// telemetry): a mechanism's state published for display is a design, not a
// dead end, and a warning on every such topic of a robot reads as a fault.
// An instruction (target, request, command) only an observer reads still
// warns: telemetry observes every topic, so otherwise a writer whose only
// reader subscribed `optional` to a misspelled topic has no finding at all.
TEST(LintGraph, AnUnreadTopicWarnsUnlessAnObserverRecordsItsOwnersFeed) {
  const NodeShape motor{
      "motor", "//robot/motor:node", {Sender("/motor/state")}};
  const auto telemetry = [](const char* observed) {
    return NodeShape{"telemetry",
                     "//talOS/telemetry:node",
                     {Watcher(observed, 32, kSourceFlagObserver),
                      Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
  };
  for (const auto& [name, nodes, subject, warned] : std::vector<
           std::tuple<const char*, std::vector<NodeShape>, const char*, bool>>{
           {"no reader", {motor}, "/motor/state", true},
           {"an observer only",
            {motor, telemetry("/motor/state")},
            "/motor/state",
            false},
           {"an instruction its reader misspelled, observed",
            {telemetry("/arm/command"),
             {"planner", "//robot/planner:node", {Sender("/arm/command")}},
             {"arm",
              "//robot/arm:node",
              {Watcher("/arm/command/goal", 32, kSourceFlagOptional)}}},
            "/arm/command",
            true},
       }) {
    SCOPED_TRACE(name);
    const auto diagnostics = LintGraph(nodes);
    EXPECT_EQ(Find(diagnostics, Severity::WARNING, subject) != nullptr, warned)
        << Describe(diagnostics);
    EXPECT_EQ(diagnostics.size(), warned ? 1u : 0u) << Describe(diagnostics);
  }
}

// REQ-CONTRACT-09: the owner-published side of the case above. An `optional`
// read of a state topic nobody writes is no error (the reader tolerates its
// absence), and the topic the owner does write is recorded by telemetry, so
// it has no finding either; only the owner may write a state topic, so when
// the owner is a node in this session and writes no such topic, the read is
// misspelled and warns, naming the reader and the owner. With the owner
// outside the session the one finding stays the owner warning.
TEST(LintGraph, AnOptionalReadOfAFeedItsOwnerDoesNotPublishWarns) {
  const NodeShape motor{
      "motor", "//robot/motor:node", {Sender("/motor/state")}};
  const NodeShape telemetry{
      "telemetry",
      "//talOS/telemetry:node",
      {Watcher("/motor/state", 32, kSourceFlagObserver),
       Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
  const NodeShape arm{"arm",
                      "//robot/arm:node",
                      {Watcher("/motor/state/wheel", 32, kSourceFlagOptional)}};
  {
    SCOPED_TRACE("owner in the session");
    const auto diagnostics = LintGraph({motor, telemetry, arm});
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    const auto* warning =
        Find(diagnostics, Severity::WARNING, "/motor/state/wheel");
    ASSERT_NE(warning, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(warning->message, "arm")) << warning->message;
    EXPECT_TRUE(Names(warning->message, "motor")) << warning->message;
    EXPECT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("owner outside the session");
    const auto diagnostics = LintGraph({arm});
    const auto* warning =
        Find(diagnostics, Severity::WARNING, "/motor/state/wheel");
    ASSERT_NE(warning, nullptr) << Describe(diagnostics);
    EXPECT_NE(warning->message.find("not a node in this session"),
              std::string::npos)
        << warning->message;
    EXPECT_EQ(diagnostics.size(), 1u) << Describe(diagnostics);
  }
}

// REQ-CONTRACT-09: `optional` is one reader's tolerance, so it exempts only
// that reader: a required read of a topic nothing writes is an error naming
// the required reader even when another reader of it declared it optional.
// (Among readers that are not observers; telemetry's observer read here
// requires nothing.) With every reader optional the owner warning above is
// unchanged. `external`
// is a fact about the topic (written outside the graph), so one end
// declaring it exempts every reader.
TEST(LintGraph, AnOptionalReaderExemptsOnlyItselfFromTheUnwrittenError) {
  const NodeShape motor{
      "motor", "//robot/motor:node", {Sender("/motor/state")}};
  const NodeShape telemetry{
      "telemetry",
      "//talOS/telemetry:node",
      {Watcher("/motor/state", 32, kSourceFlagObserver),
       Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
  const auto reader = [](const char* name, std::uint32_t flags) {
    return NodeShape{name,
                     std::string("//robot/") + name + ":node",
                     {Watcher("/motor/state/wheel", 32, flags)}};
  };
  {
    SCOPED_TRACE("one required, one optional");
    const auto diagnostics = LintGraph({motor, telemetry, reader("arm", 0),
                                        reader("panel", kSourceFlagOptional)});
    const auto* error =
        Find(diagnostics, Severity::ERROR, "/motor/state/wheel");
    ASSERT_NE(error, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(error->message, "arm")) << error->message;
    EXPECT_FALSE(Names(error->message, "panel")) << error->message;
    EXPECT_EQ(Errors(diagnostics), 1) << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("every reader optional");
    const auto diagnostics =
        LintGraph({motor, telemetry, reader("arm", kSourceFlagOptional),
                   reader("panel", kSourceFlagOptional)});
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    EXPECT_NE(Find(diagnostics, Severity::WARNING, "/motor/state/wheel"),
              nullptr)
        << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("one required, one external");
    const auto diagnostics = LintGraph({motor, telemetry, reader("arm", 0),
                                        reader("panel", kSourceFlagExternal)});
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("observer only on unwritten topic");
    const NodeShape bad_telemetry{
        "telemetry",
        "//talOS/telemetry:node",
        {Watcher("/motor/state", 32, kSourceFlagObserver),
         Watcher("/motor/state/wheel", 32, kSourceFlagObserver),
         Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
    const auto diagnostics = LintGraph({motor, bad_telemetry});
    const auto* error =
        Find(diagnostics, Severity::ERROR, "/motor/state/wheel");
    ASSERT_NE(error, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(error->message, "telemetry")) << error->message;
    EXPECT_EQ(error->message.find("is read by  but"), std::string::npos)
        << error->message;
    EXPECT_EQ(Errors(diagnostics), 1) << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("regular reader and observer on unwritten topic");
    const NodeShape bad_telemetry{
        "telemetry",
        "//talOS/telemetry:node",
        {Watcher("/motor/state", 32, kSourceFlagObserver),
         Watcher("/motor/state/wheel", 32, kSourceFlagObserver),
         Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
    const auto diagnostics =
        LintGraph({motor, bad_telemetry, reader("arm", 0)});
    const auto* error =
        Find(diagnostics, Severity::ERROR, "/motor/state/wheel");
    ASSERT_NE(error, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(error->message, "arm")) << error->message;
    EXPECT_TRUE(Names(error->message, "telemetry")) << error->message;
    EXPECT_EQ(Errors(diagnostics), 1) << Describe(diagnostics);
  }
  {
    SCOPED_TRACE("observer plus optional reader stays non-error");
    const NodeShape bad_telemetry{
        "telemetry",
        "//talOS/telemetry:node",
        {Watcher("/motor/state", 32, kSourceFlagObserver),
         Watcher("/motor/state/wheel", 32, kSourceFlagObserver),
         Sender("/talos/telemetry", 32, kSourceFlagExternal)}};
    const auto diagnostics =
        LintGraph({motor, bad_telemetry, reader("panel", kSourceFlagOptional)});
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
    EXPECT_NE(Find(diagnostics, Severity::WARNING, "/motor/state/wheel"),
              nullptr)
        << Describe(diagnostics);
  }
}

// REQ-CONTRACT-33: from the writer's schema, an `alert_` field that is not a
// bool, not of a known level, or outside a `status` topic is an error naming
// the field (nested structs included). A reader's end, which carries the same
// schema, adds nothing.
TEST(LintGraph, AlertFieldsAreBoolsOfAKnownLevelInAStatusTopic) {
  const auto with = [](SourceShape shape, const schema::Identity& identity) {
    shape.schema = identity.name;
    shape.schema_hash = identity.hash;
    shape.bfbs = identity.bfbs;
    return shape;
  };
  const schema::Identity bad = schema::Of<schema_test::BadAlerts>();
  const schema::Identity good = schema::Of<schema_test::Alerts>();
  const auto alert_findings = [](const std::vector<Diagnostic>& diagnostics,
                                 std::string_view topic) {
    std::vector<Diagnostic> out;
    for (const auto& diagnostic : diagnostics) {
      if (diagnostic.subject == topic &&
          diagnostic.message.find("alert") != std::string::npos) {
        out.push_back(diagnostic);
      }
    }
    return out;
  };

  {
    SCOPED_TRACE("malformed alerts in a status topic");
    const std::vector<NodeShape> nodes = {
        {"shooter",
         "//robot/shooter:node",
         {with(Sender("/shooter/status"), bad)}},
        {"odometry",
         "//robot/odometry:node",
         {with(Watcher("/shooter/status"), bad)}},
    };
    const auto findings = alert_findings(LintGraph(nodes), "/shooter/status");
    ASSERT_EQ(findings.size(), 2u) << Describe(findings);
    for (const auto* field :
         {"alert_error_fault_count", "alert_fatal_overheat"}) {
      const auto it = std::find_if(
          findings.begin(), findings.end(), [field](const Diagnostic& d) {
            return d.message.find(field) != std::string::npos;
          });
      ASSERT_NE(it, findings.end()) << field << Describe(findings);
      EXPECT_EQ(it->severity, Severity::ERROR) << field;
    }
  }
  {
    SCOPED_TRACE("well-formed alerts outside a status topic");
    const std::vector<NodeShape> nodes = {
        {"shooter",
         "//robot/shooter:node",
         {with(Sender("/shooter/state"), good)}},
        {"odometry",
         "//robot/odometry:node",
         {with(Watcher("/shooter/state"), good)}},
    };
    const auto findings = alert_findings(LintGraph(nodes), "/shooter/state");
    ASSERT_EQ(findings.size(), 3u) << Describe(findings);
    for (const auto& finding : findings) {
      EXPECT_EQ(finding.severity, Severity::ERROR) << finding.ToString();
    }
  }
  {
    SCOPED_TRACE("nested alerts outside a status topic");
    const std::vector<NodeShape> nodes = {
        {"shooter",
         "//robot/shooter:node",
         {with(Sender("/shooter/state"), bad)}},
        {"odometry",
         "//robot/odometry:node",
         {with(Watcher("/shooter/state"), bad)}},
    };
    const auto findings = alert_findings(LintGraph(nodes), "/shooter/state");
    ASSERT_EQ(findings.size(), 5u) << Describe(findings);
    for (const auto* field :
         {"alert_error_fault_count", "alert_fatal_overheat",
          "nested.alert_error_link_lost", "nested.alert_warning_hot",
          "nested.alert_info_homed"}) {
      const auto it = std::find_if(
          findings.begin(), findings.end(), [field](const Diagnostic& d) {
            return d.message.find(field) != std::string::npos;
          });
      ASSERT_NE(it, findings.end()) << field << Describe(findings);
      EXPECT_EQ(it->severity, Severity::ERROR) << field;
    }
  }
  {
    SCOPED_TRACE("well-formed alerts in a status topic");
    const std::vector<NodeShape> nodes = {
        {"shooter",
         "//robot/shooter:node",
         {with(Sender("/shooter/status"), good)}},
        {"odometry",
         "//robot/odometry:node",
         {with(Watcher("/shooter/status"), good)}},
    };
    const auto diagnostics = LintGraph(nodes);
    EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
  }
  {
    // Corrupt or mismatched bfbs must fail closed with Severity::ERROR
    // rather than silently bypassing alert inspection.
    SCOPED_TRACE("corrupt bfbs is an error");
    SourceShape corrupt = Sender("/shooter/status");
    corrupt.schema = good.name;
    corrupt.schema_hash = good.hash;
    corrupt.bfbs = "not-a-valid-bfbs";
    const std::vector<NodeShape> nodes = {
        {"shooter", "//robot/shooter:node", {corrupt}},
        {"odometry", "//robot/odometry:node", {Watcher("/shooter/status")}},
    };
    const auto diagnostics = LintGraph(nodes);
    const auto* err = Find(diagnostics, Severity::ERROR, "/shooter/status");
    ASSERT_NE(err, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(err->message, "shooter")) << err->message;
  }
  {
    SCOPED_TRACE("bfbs missing declared root struct is an error");
    SourceShape mismatched = Sender("/shooter/status");
    mismatched.schema = "schema_test.DoesNotExist";
    mismatched.schema_hash = good.hash;
    mismatched.bfbs = good.bfbs;
    const std::vector<NodeShape> nodes = {
        {"shooter", "//robot/shooter:node", {mismatched}},
        {"odometry", "//robot/odometry:node", {Watcher("/shooter/status")}},
    };
    const auto diagnostics = LintGraph(nodes);
    const auto* err = Find(diagnostics, Severity::ERROR, "/shooter/status");
    ASSERT_NE(err, nullptr) << Describe(diagnostics);
    EXPECT_TRUE(Names(err->message, "shooter")) << err->message;
  }
  {
    // Target lanes wrap their payload struct in talos.TargetEnvelope<M>
    // while carrying M's bfbs. AlertPrefixedFields unwraps the envelope so
    // valid target lanes pass, illegal alerts inside target payloads are
    // caught, and malformed/missing inner structs fail closed.
    const schema::Identity plain_target =
        schema::Envelope(schema::Of<schema_test::Mixed>());
    {
      SCOPED_TRACE("valid target lane with TargetEnvelope passes");
      const std::vector<NodeShape> nodes = {
          {"driver",
           "//robot/driver:node",
           {with(Sender("/shooter/target/teleop"), plain_target)}},
          {"shooter",
           "//robot/shooter:node",
           {with(Watcher("/shooter/target/teleop"), plain_target)}},
      };
      const auto diagnostics = LintGraph(nodes, {{"shooter", {"teleop"}}});
      EXPECT_TRUE(diagnostics.empty()) << Describe(diagnostics);
    }
    {
      SCOPED_TRACE("alert fields inside TargetEnvelope payload are rejected");
      const schema::Identity alert_target = schema::Envelope(good);
      const std::vector<NodeShape> nodes = {
          {"driver",
           "//robot/driver:node",
           {with(Sender("/shooter/target/teleop"), alert_target)}},
          {"shooter",
           "//robot/shooter:node",
           {with(Watcher("/shooter/target/teleop"), alert_target)}},
      };
      const auto diagnostics = LintGraph(nodes, {{"shooter", {"teleop"}}});
      const auto findings =
          alert_findings(diagnostics, "/shooter/target/teleop");
      ASSERT_EQ(findings.size(), 3u) << Describe(diagnostics);
      for (const auto* field :
           {"alert_error_link_lost", "alert_warning_hot", "alert_info_homed"}) {
        const auto it = std::find_if(
            findings.begin(), findings.end(), [field](const Diagnostic& d) {
              return d.message.find(field) != std::string::npos;
            });
        ASSERT_NE(it, findings.end()) << field << Describe(findings);
        EXPECT_EQ(it->severity, Severity::ERROR) << field;
      }
    }
    for (const auto* bad_envelope :
         {"talos.TargetEnvelope<schema_test.DoesNotExist>",
          "talos.TargetEnvelope<>"}) {
      SCOPED_TRACE(std::string{"malformed envelope fails closed: "} +
                   bad_envelope);
      SourceShape bad_sender = Sender("/shooter/target/teleop");
      bad_sender.schema = bad_envelope;
      bad_sender.schema_hash = plain_target.hash;
      bad_sender.bfbs = plain_target.bfbs;
      SourceShape bad_watcher = Watcher("/shooter/target/teleop");
      bad_watcher.schema = bad_envelope;
      bad_watcher.schema_hash = plain_target.hash;
      bad_watcher.bfbs = plain_target.bfbs;
      const std::vector<NodeShape> nodes = {
          {"driver", "//robot/driver:node", {bad_sender}},
          {"shooter", "//robot/shooter:node", {bad_watcher}},
      };
      const auto diagnostics = LintGraph(nodes, {{"shooter", {"teleop"}}});
      const auto* err =
          Find(diagnostics, Severity::ERROR, "/shooter/target/teleop");
      ASSERT_NE(err, nullptr) << Describe(diagnostics);
      EXPECT_TRUE(Names(err->message, "driver")) << err->message;
    }
  }
}

TEST(LintGraph, ErrorsSortAheadOfWarnings) {
  const std::vector<NodeShape> nodes = {
      {"telemetry", "//talOS/telemetry:node", {Sender("/talos/telemetry")}},
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Watcher("/drivetrain/target")}},
  };
  const auto diagnostics = LintGraph(nodes);
  ASSERT_GE(diagnostics.size(), 2u);
  EXPECT_EQ(diagnostics.front().severity, Severity::ERROR)
      << Describe(diagnostics);
  EXPECT_EQ(diagnostics.back().severity, Severity::WARNING)
      << Describe(diagnostics);
}

TEST(LintGraph, RejectsTheTestNamespaceAndDuplicateNodeNames) {
  const std::vector<NodeShape> in_test_namespace = {
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Sender("/test/state")}},
  };
  EXPECT_NE(Find(LintGraph(in_test_namespace), Severity::ERROR, "/test/state"),
            nullptr);

  const std::vector<NodeShape> duplicated = {
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Sender("/drivetrain/state")}},
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Watcher("/drivetrain/state")}},
  };
  const auto diagnostics = LintGraph(duplicated);
  EXPECT_NE(Find(diagnostics, Severity::ERROR, "drivetrain"), nullptr)
      << Describe(diagnostics);
}

TEST(LintGraph, AMalformedNameDoesNotStopTheLint) {
  const std::vector<NodeShape> nodes = {
      {"drivetrain",
       "//robot/main_processor/drivetrain:node",
       {Sender("/drivetrain/tgt"), Sender("/drivetrain/state")}},
      {"odometry",
       "//robot/main_processor/odometry:node",
       {Watcher("/drivetrain/state"), Sender("/odometry/state")}},
  };
  const auto diagnostics = LintGraph(nodes);
  const auto* error = Find(diagnostics, Severity::ERROR, "/drivetrain/tgt");
  ASSERT_NE(error, nullptr) << Describe(diagnostics);
  // The declaring node is named, because the reader has to go and fix it.
  EXPECT_NE(error->message.find("drivetrain"), std::string::npos);
  // The rest of the graph is still checked: /odometry/state is unread.
  EXPECT_NE(Find(diagnostics, Severity::WARNING, "/odometry/state"), nullptr)
      << Describe(diagnostics);
}

// REQ-SAFE-27, REQ-CONTRACT-03: kSourceFlagRelay permits foreign published
// roles while enforcing /hw, target-lane, and single-writer invariants.
TEST(LintGraph, RelayPermitsForeignPublishedRolesWhileEnforcingSafetyRules) {
  // Without kSourceFlagRelay, publishing another owner's state fails.
  {
    const std::vector<NodeShape> nodes = {
        {"rtms_udp", "//talOS/rtms_udp:node", {Sender("/world/state")}},
        {"world_observer",
         "//frc/world_observer:node",
         {Watcher("/world/state")}},
    };
    EXPECT_NE(Find(LintGraph(nodes), Severity::ERROR, "/world/state"), nullptr);
  }

  // With kSourceFlagRelay, foreign state/status/event/telemetry topics produce
  // zero errors (only a warning when the remote owner is absent locally).
  {
    const std::vector<NodeShape> nodes = {
        {"rtms_udp",
         "//talOS/rtms_udp:node",
         {Sender("/world/state", 32, kSourceFlagRelay),
          Sender("/world/status", 32, kSourceFlagRelay),
          Sender("/vision/event", 32, kSourceFlagRelay),
          Sender("/planner/telemetry", 32, kSourceFlagRelay)}},
        {"consumer",
         "//robot/consumer:node",
         {Watcher("/world/state"), Watcher("/world/status"),
          Watcher("/vision/event"), Watcher("/planner/telemetry")}},
    };
    const auto diagnostics = LintGraph(nodes);
    EXPECT_FALSE(HasError(diagnostics)) << Describe(diagnostics);
  }

  // Still enforced on relay senders: /hw/*, target lanes, single writer, and
  // schema consistency.
  {
    const std::vector<NodeShape> hw_nodes = {
        {"rtms_udp",
         "//talOS/rtms_udp:node",
         {Sender("/hw/state", 32, kSourceFlagRelay)}},
    };
    EXPECT_NE(Find(LintGraph(hw_nodes), Severity::ERROR, "/hw/state"), nullptr);
  }
  {
    const std::vector<NodeShape> target_nodes = {
        {"rtms_udp",
         "//talOS/rtms_udp:node",
         {Sender("/drivetrain/target/teleop", 32, kSourceFlagRelay)}},
    };
    EXPECT_NE(Find(LintGraph(target_nodes), Severity::ERROR,
                   "/drivetrain/target/teleop"),
              nullptr);
  }
  {
    const std::vector<NodeShape> two_writers = {
        {"rtms_udp",
         "//talOS/rtms_udp:node",
         {Sender("/world/state", 32, kSourceFlagRelay)}},
        {"world", "//robot/world:node", {Sender("/world/state")}},
        {"consumer", "//robot/consumer:node", {Watcher("/world/state")}},
    };
    EXPECT_NE(Find(LintGraph(two_writers), Severity::ERROR, "/world/state"),
              nullptr);
  }
  {
    SourceShape relay_sender = Sender("/world/state", 32, kSourceFlagRelay);
    relay_sender.schema = "world.WorldState";
    relay_sender.schema_hash = 1;
    SourceShape mismatched_watcher = Watcher("/world/state", 32);
    mismatched_watcher.schema = "world.OtherState";
    mismatched_watcher.schema_hash = 2;
    const std::vector<NodeShape> schema_mismatch = {
        {"rtms_udp", "//talOS/rtms_udp:node", {relay_sender}},
        {"consumer", "//robot/consumer:node", {mismatched_watcher}},
    };
    EXPECT_NE(Find(LintGraph(schema_mismatch), Severity::ERROR, "/world/state"),
              nullptr);
  }
}

}  // namespace
}  // namespace talos::introspect::naming
