// Unit tests for launcher phase-1 graph and roster rules (REQ-SAFE-28) and
// its lints, in process. The cases that fork --describe stubs are in
// describe_graph_process_test.cc (the integration lane).
#include "talOS/launcher/describe_graph.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "schema_test/shapes_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/devices/target.h"
#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/roster.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

const NodeSpec* FindSpec(const std::vector<NodeSpec>& specs,
                         std::string_view name) {
  const auto it =
      std::find_if(specs.begin(), specs.end(),
                   [name](const NodeSpec& spec) { return spec.name == name; });
  return it == specs.end() ? nullptr : &*it;
}

naming::SourceShape MakeSource(event::SourceKind kind, std::string name,
                               std::uint32_t flags = 0) {
  naming::SourceShape source;
  source.kind = kind;
  source.name = std::move(name);
  source.flags = flags;
  return source;
}

// REQ-SAFE-28
TEST(DescribeGraphUnitTest, HardwareBridgeIsAlwaysCritical) {
  constexpr std::string_view kConfig = R"(
[robot]
name = "optional_everything"
period_us = 5000
hardware_node = "//example/bridge:node"

[subsystems.alpha]
node = "//example/alpha:node"
critical = false
)";
  const auto specs =
      DiscoverNodes(config::ParseRobotConfigString(kConfig), LauncherOptions{});
  const NodeSpec* bridge = FindSpec(specs, kHardwareNodeName);
  ASSERT_NE(bridge, nullptr);
  EXPECT_EQ(bridge->target, "//example/bridge:node");
  EXPECT_TRUE(bridge->critical);

  const NodeSpec* alpha = FindSpec(specs, "alpha");
  ASSERT_NE(alpha, nullptr);
  EXPECT_FALSE(alpha->critical);
  EXPECT_FALSE(alpha->owns_actuators);

  std::vector<NodeDescription> described;
  described.reserve(specs.size());
  for (const auto& spec : specs) {
    described.push_back(NodeDescription{
        .roster_name = spec.name, .target = spec.target, .answered = true});
  }
  EXPECT_TRUE(LintCriticalNodes(specs, described).empty());
}

// REQ-SAFE-28
TEST(DescribeGraphUnitTest, NonCriticalActuatorOwnersProduceGraphError) {
  struct ActuatorCase {
    const char* section;
    const char* device_toml;
  };
  const std::vector<ActuatorCase> cases{
      {"motors",
       "[subsystems.alpha.motors.lift]\n"
       "type = \"TalonFX\"\nbus = \"test\"\ncan_id = 1\n"
       "slot0 = { p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, "
       "g = 0.0 }\n"},
      {"digital_outputs",
       "[subsystems.alpha.digital_outputs.solenoid]\ndio = 1\n"},
      {"pwm_outputs", "[subsystems.alpha.pwm_outputs.servo]\nchannel = 1\n"},
  };

  for (const auto& c : cases) {
    SCOPED_TRACE(c.section);
    const std::string base =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 100000\n"
        "[subsystems.alpha]\nnode = \"//example/alpha:node\"\n";

    // critical = false on any actuator owner -> graph error naming the node.
    const auto non_critical_specs =
        DiscoverNodes(config::ParseRobotConfigString(
                          base + "critical = false\n" + c.device_toml),
                      LauncherOptions{});
    const NodeSpec* alpha = FindSpec(non_critical_specs, "alpha");
    ASSERT_NE(alpha, nullptr);
    EXPECT_FALSE(alpha->critical);
    EXPECT_TRUE(alpha->owns_actuators);

    std::vector<NodeDescription> described;
    described.reserve(non_critical_specs.size());
    for (const auto& spec : non_critical_specs) {
      described.push_back(NodeDescription{
          .roster_name = spec.name, .target = spec.target, .answered = true});
    }
    const auto findings = LintCriticalNodes(non_critical_specs, described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "alpha");
    EXPECT_NE(findings[0].message.find("critical=false"), std::string::npos)
        << findings[0].message;

    // Even when the actuator owner did not answer --describe (answered =
    // false), critical = false is still a graph ERROR.
    std::vector<NodeDescription> unanswered;
    unanswered.reserve(non_critical_specs.size());
    for (const auto& spec : non_critical_specs) {
      unanswered.push_back(NodeDescription{
          .roster_name = spec.name, .target = spec.target, .answered = false});
    }
    const auto unanswered_findings =
        LintCriticalNodes(non_critical_specs, unanswered);
    ASSERT_EQ(unanswered_findings.size(), 1u);
    EXPECT_EQ(unanswered_findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(unanswered_findings[0].subject, "alpha");
    EXPECT_NE(unanswered_findings[0].message.find("critical=false"),
              std::string::npos)
        << unanswered_findings[0].message;

    // Default (critical = true) actuator owner -> no error.
    const auto critical_specs =
        DiscoverNodes(config::ParseRobotConfigString(base + c.device_toml),
                      LauncherOptions{});
    const NodeSpec* critical_alpha = FindSpec(critical_specs, "alpha");
    ASSERT_NE(critical_alpha, nullptr);
    EXPECT_TRUE(critical_alpha->critical);
    EXPECT_TRUE(critical_alpha->owns_actuators);
    EXPECT_TRUE(LintCriticalNodes(critical_specs, described).empty());
  }
}

// REQ-SAFE-28
TEST(DescribeGraphUnitTest, NonCriticalTargetLaneSenderProducesGraphError) {
  constexpr std::string_view kConfig = R"(
[robot]
period_us = 5000

[subsystems.alpha]
node = "//example/alpha:node"
critical = false
)";
  const auto specs =
      DiscoverNodes(config::ParseRobotConfigString(kConfig), LauncherOptions{});
  std::vector<NodeDescription> described;
  described.reserve(specs.size());
  for (const auto& spec : specs) {
    NodeDescription desc{
        .roster_name = spec.name, .target = spec.target, .answered = true};
    if (spec.name == "alpha") {
      desc.declared.sources.push_back(
          MakeSource(event::SourceKind::SENDER, "/beta/target/teleop"));
    }
    described.push_back(std::move(desc));
  }

  const auto findings = LintCriticalNodes(specs, described);
  ASSERT_EQ(findings.size(), 1u);
  EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
  EXPECT_EQ(findings[0].subject, "alpha");
  EXPECT_NE(findings[0].message.find("critical=false"), std::string::npos)
      << findings[0].message;

  // Reading a target lane (WATCHER) or sending a non-target topic is allowed
  // on a non-critical node.
  for (auto& desc : described) {
    if (desc.roster_name == "alpha") {
      desc.declared.sources = {
          MakeSource(event::SourceKind::WATCHER, "/beta/target/teleop"),
          MakeSource(event::SourceKind::SENDER, "/alpha/state"),
      };
    }
  }
  EXPECT_TRUE(LintCriticalNodes(specs, described).empty());
}

// REQ-OPS-34, REQ-OPS-35, REQ-OPS-38, REQ-OPS-39, REQ-CONTRACT-33 (VIS-1):
// LintTelemetryConfig promotes invalid [[subsystem.labels]] entries and
// invalid [studio] dashboard layouts to hard phase-1 ERROR diagnostics even
// when telemetry is non-critical or did not answer --describe.
TEST(DescribeGraphUnitTest, LintTelemetryConfigRefusesBadLabelsAndDashboard) {
  const auto make_alerts_sender = [](std::string topic) {
    const schema::Identity id = schema::Of<schema_test::Alerts>();
    naming::SourceShape source;
    source.kind = event::SourceKind::SENDER;
    source.name = std::move(topic);
    source.message_bytes = sizeof(schema_test::Alerts);
    source.alignment = alignof(schema_test::Alerts);
    source.schema = id.name;
    source.schema_hash = id.hash;
    source.bfbs.assign(id.bfbs.begin(), id.bfbs.end());
    return source;
  };
  const auto make_mixed_sender = [](std::string topic) {
    const schema::Identity id = schema::Of<schema_test::Mixed>();
    naming::SourceShape source;
    source.kind = event::SourceKind::SENDER;
    source.name = std::move(topic);
    source.message_bytes = sizeof(schema_test::Mixed);
    source.alignment = alignof(schema_test::Mixed);
    source.schema = id.name;
    source.schema_hash = id.hash;
    source.bfbs.assign(id.bfbs.begin(), id.bfbs.end());
    return source;
  };

  NodeDescription shooter{.roster_name = "shooter",
                          .target = "//example/shooter:node",
                          .answered = true};
  shooter.declared.name = "shooter";
  shooter.declared.target = "//example/shooter:node";
  shooter.declared.sources = {make_alerts_sender("/shooter/status"),
                              make_mixed_sender("/shooter/state")};

  NodeDescription telemetry_unanswered{.roster_name = "telemetry",
                                       .target = "//talOS/telemetry:node",
                                       .answered = false};
  const std::vector<NodeDescription> described{shooter, telemetry_unanswered};

  // Valid [[subsystem.labels]] produces no diagnostics.
  {
    const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[subsystems.shooter]
node = "//example/shooter:node"
[subsystems.autonomous]
node = "//example/autonomous:node"
routines = ["preload", "none"]
[subsystems.telemetry]
node = "//talOS/telemetry:node"
critical = false
[[subsystems.telemetry.labels]]
channel = "shooter/status/routine_index"
from = "autonomous.routines"
)");
    EXPECT_TRUE(LintTelemetryConfig(cfg, described).empty());
  }

  // Invalid [[subsystem.labels]] cases (config-only and dictionary-level).
  struct LabelCase {
    const char* name;
    const char* telemetry_toml;
    const char* expect_substr;
  };
  const std::vector<LabelCase> label_cases{
      {"non-array labels", "labels = \"bad\"\n", "labels"},
      {"empty table entry", "[[subsystems.telemetry.labels]]\n",
       "labels[0].channel"},
      {"unknown key in label entry",
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/routine_index\"\nfrom = \"autonomous.routines\"\n"
       "extra = \"oops\"\n",
       "labels[0].extra"},
      {"missing from subsystem",
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/routine_index\"\nfrom = \"ghost.routines\"\n",
       "labels[0].from"},
      {"channel absent from dictionary",
       "[[subsystems.telemetry.labels]]\nchannel = \"shooter/status/nope\"\n"
       "from = \"autonomous.routines\"\n",
       "labels[0].channel"},
      {"excluded channel",
       "exclude = [\"shooter/status/routine_index\"]\n"
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/routine_index\"\nfrom = \"autonomous.routines\"\n",
       "labels[0].channel"},
      {"non-integer channel",
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/supply_v\"\nfrom = \"autonomous.routines\"\n",
       "labels[0].channel"},
      {"already labelled enum channel",
       "[[subsystems.telemetry.labels]]\nchannel = \"shooter/state/mode\"\n"
       "from = \"autonomous.routines\"\n",
       "labels[0].channel"},
      {"duplicate label entry for same channel",
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/routine_index\"\nfrom = \"autonomous.routines\"\n"
       "[[subsystems.telemetry.labels]]\nchannel = "
       "\"shooter/status/routine_index\"\nfrom = \"autonomous.routines\"\n",
       "labels[1].channel"},
  };
  for (const auto& c : label_cases) {
    SCOPED_TRACE(c.name);
    const std::string toml =
        "[robot]\nperiod_us = 10000\n"
        "[subsystems.shooter]\nnode = \"//example/shooter:node\"\n"
        "[subsystems.autonomous]\nnode = \"//example/autonomous:node\"\n"
        "routines = [\"preload\", \"none\"]\n"
        "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n"
        "critical = false\n" +
        std::string{c.telemetry_toml};
    const auto cfg = config::ParseRobotConfigString(toml);
    const auto findings = LintTelemetryConfig(cfg, described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "telemetry");
    EXPECT_NE(findings[0].message.find(c.expect_substr), std::string::npos)
        << findings[0].message;
  }

  // Dashboard layout checks (file-level, dictionary channel presence, budget
  // with alerts, excluded channel, and no-telemetry config).
  const char* tmp = std::getenv("TEST_TMPDIR");
  ASSERT_NE(tmp, nullptr);
  const std::filesystem::path dir =
      std::filesystem::path{tmp} / "lint_telemetry_dashboard";
  std::filesystem::create_directories(dir);
  const std::filesystem::path layout_file = dir / "dashboard.toml";

  const auto run_dashboard = [&](const std::string& layout_text,
                                 const std::string& telemetry_section,
                                 const std::vector<NodeDescription>& nodes) {
    std::ofstream(layout_file) << layout_text;
    const std::string toml =
        "[robot]\nperiod_us = 10000\n"
        "[studio]\ndashboard = \"" +
        layout_file.string() +
        "\"\n"
        "[subsystems.shooter]\nnode = \"//example/shooter:node\"\n" +
        telemetry_section;
    const auto cfg = config::ParseRobotConfigString(toml);
    return LintTelemetryConfig(cfg, nodes);
  };

  const std::string telemetry_sec =
      "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n"
      "critical = false\n";

  // Valid layout passes.
  {
    const auto findings = run_dashboard(
        "[dashboard]\ntitle = \"Drive\"\n"
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"shooter/status/supply_v\"\n",
        telemetry_sec, described);
    EXPECT_TRUE(findings.empty());
  }

  // File-level error (overlapping widgets) fails even with no telemetry node
  // and even when no producer answered --describe.
  {
    NodeDescription unanswered_shooter{.roster_name = "shooter",
                                       .target = "//example/shooter:node",
                                       .answered = false};
    const auto findings = run_dashboard(
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"shooter/status/supply_v\"\n"
        "[[widgets]]\nkind = \"number\"\nat = [1, 0, 2, 1]\n"
        "channel = \"shooter/status/supply_v\"\n",
        "", {unanswered_shooter});
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "studio");
    EXPECT_NE(findings[0].message.find("widgets[1].at"), std::string::npos)
        << findings[0].message;
  }

  // Dictionary-level channel absent fails.
  {
    const auto findings = run_dashboard(
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"shooter/status/missing\"\n",
        telemetry_sec, described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "studio");
    EXPECT_NE(findings[0].message.find("widgets[0].channel"), std::string::npos)
        << findings[0].message;
  }

  // Dictionary-level channel excluded by telemetry.exclude fails.
  {
    const auto findings = run_dashboard(
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"shooter/status/supply_v\"\n",
        telemetry_sec + "exclude = [\"shooter/status/supply_v\"]\n", described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "studio");
    EXPECT_NE(findings[0].message.find("widgets[0].channel"), std::string::npos)
        << findings[0].message;
  }

  // Dictionary-level budget overflow once alerts widget adds alert channels.
  {
    const auto findings = run_dashboard(
        "[dashboard]\nupdate_hz = 10\nbudget_bytes_per_s = 12532\n"
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 1, 1]\n"
        "channel = \"shooter/status/supply_v\"\n"
        "[[widgets]]\nkind = \"alerts\"\nat = [1, 0, 1, 1]\n",
        telemetry_sec, described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "studio");
    EXPECT_NE(findings[0].message.find("[dashboard].budget_bytes_per_s"),
              std::string::npos)
        << findings[0].message;
  }

  // When no producer answered (e.g. binaries not built yet), a file-valid
  // dashboard layout does not emit spurious dictionary-channel errors.
  {
    NodeDescription unanswered_shooter{.roster_name = "shooter",
                                       .target = "//example/shooter:node",
                                       .answered = false};
    const auto findings = run_dashboard(
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"shooter/status/supply_v\"\n",
        telemetry_sec, {unanswered_shooter, telemetry_unanswered});
    EXPECT_TRUE(findings.empty());
  }

  // Dictionary-page overflow from an oversized [[subsystem.labels]] array
  // (500 labels x 40 bytes exceeds the 16 KiB dictionary page) must be refused
  // in --describe-only rather than slipping through to non-critical runtime.
  {
    std::string big_names = "[";
    for (int i = 0; i < 500; ++i) {
      if (i > 0) big_names += ", ";
      big_names +=
          "\"label_" + std::to_string(i) + "_" + std::string(32, 'x') + "\"";
    }
    big_names += "]";
    const std::string cfg_text =
        "[robot]\nname = \"r\"\n"
        "[subsystems.auto]\nnode = \"//example/auto:node\"\n"
        "routines = " +
        big_names +
        "\n"
        "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n"
        "[[subsystems.telemetry.labels]]\n"
        "channel = \"shooter/status/routine_index\"\n"
        "from = \"auto.routines\"\n";
    const auto cfg = config::ParseRobotConfigString(cfg_text);
    const auto findings = LintTelemetryConfig(cfg, described);
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "telemetry");
    EXPECT_NE(findings[0].message.find("shooter/status/routine_index"),
              std::string::npos)
        << findings[0].message;
  }

  // A non-critical node (gyro) that did not answer --describe leaves the
  // dictionary incomplete: a label or widget naming its channels is a warning
  // naming gyro, not an error refusing the launch. With every node answered,
  // the same absent channel is an error (the "channel absent from dictionary"
  // label case and the dictionary-level channel-absent dashboard case above).
  // Malformed label entries and an unparsable layout stay errors.
  {
    NodeDescription gyro_unanswered{.roster_name = "gyro",
                                    .target = "//example/gyro:node",
                                    .answered = false};
    const std::vector<NodeDescription> partial{shooter, gyro_unanswered,
                                               telemetry_unanswered};
    const std::string gyro_sec =
        "[subsystems.gyro]\nnode = \"//example/gyro:node\"\n"
        "critical = false\n"
        "[subsystems.autonomous]\nnode = \"//example/autonomous:node\"\n"
        "routines = [\"preload\", \"none\"]\n";
    const std::string gyro_label =
        "[[subsystems.telemetry.labels]]\nchannel = \"gyro/state/mode_index\"\n"
        "from = \"autonomous.routines\"\n";
    const std::string gyro_widget =
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
        "channel = \"gyro/state/hardware_fresh\"\n";
    const std::string overlapping =
        gyro_widget + "[[widgets]]\nkind = \"number\"\nat = [1, 0, 2, 1]\n" +
        "channel = \"shooter/status/supply_v\"\n";
    struct PartialCase {
      const char* name;
      std::string layout;
      std::string telemetry_extra;
      naming::Severity severity;
      std::size_t count;
      const char* expect_substr;
    };
    const std::vector<PartialCase> partial_cases{
        {"label and widget on an unanswered node's channels", gyro_widget,
         gyro_label, naming::Severity::WARNING, 2, "gyro did not answer"},
        {"malformed label entry",
         "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
         "channel = \"shooter/status/supply_v\"\n",
         "[[subsystems.telemetry.labels]]\n", naming::Severity::ERROR, 1,
         "labels[0].channel"},
        {"unparsable layout", overlapping, "", naming::Severity::ERROR, 1,
         "widgets[1].at"},
    };
    for (const auto& c : partial_cases) {
      SCOPED_TRACE(c.name);
      const auto findings = run_dashboard(
          c.layout, telemetry_sec + c.telemetry_extra + gyro_sec, partial);
      ASSERT_EQ(findings.size(), c.count);
      for (const auto& finding : findings) {
        EXPECT_EQ(finding.severity, c.severity) << finding.message;
        EXPECT_NE(finding.message.find(c.expect_substr), std::string::npos)
            << finding.message;
      }
    }
  }

  // A telemetry subsystem named in a robot repository's form,
  // `@talos//talOS/telemetry:node`, is linted whatever its subsystem name.
  {
    const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[subsystems.shooter]
node = "//example/shooter:node"
[subsystems.autonomous]
node = "//example/autonomous:node"
routines = ["preload", "none"]
[subsystems.recorder]
node = "@talos//talOS/telemetry:node"
[[subsystems.recorder.labels]]
channel = "shooter/status/nope"
from = "autonomous.routines"
)");
    const auto findings = LintTelemetryConfig(cfg, {shooter});
    ASSERT_EQ(findings.size(), 1u);
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
    EXPECT_EQ(findings[0].subject, "recorder");
    EXPECT_NE(findings[0].message.find("labels[0].channel"), std::string::npos)
        << findings[0].message;
  }

  std::filesystem::remove_all(dir);
}

// REQ-OPS-22, REQ-CONTRACT-28: LintTelemetryConfig refuses a dictionary whose
// combined dictionary + value pages exceed the 64-slot `/talos/telemetry` ring
// (matching Telemetry construction).
TEST(DescribeGraphUnitTest,
     LintTelemetryConfigRefusesCombinedPagesOverSlotCount) {
  const schema::Identity alerts_id = schema::Of<schema_test::Alerts>();
  NodeDescription producer{
      .roster_name = "bank", .target = "//example/bank:node", .answered = true};
  producer.declared.name = "bank";
  producer.declared.target = "//example/bank:node";

  // 64 status topics each carrying routine_index labelled with 100 x 110-byte
  // labels (~12 KiB per channel -> 1 channel per dictionary page): 64
  // dictionary pages + value pages > 64 slots, while total channels (321) stay
  // far below kMaxChannels (2048).
  std::string big_labels = "[";
  for (int i = 0; i < 100; ++i) {
    if (i > 0) big_labels += ", ";
    big_labels +=
        "\"lbl_" + std::to_string(i) + "_" + std::string(100, 'x') + "\"";
  }
  big_labels += "]";

  std::string toml =
      "[robot]\nperiod_us = 10000\n"
      "[subsystems.bank]\nnode = \"//example/bank:node\"\n"
      "names = " +
      big_labels +
      "\n"
      "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n";
  for (int i = 0; i < 64; ++i) {
    naming::SourceShape source;
    source.kind = event::SourceKind::SENDER;
    source.name = "/bank/status/ch" + std::to_string(i);
    source.message_bytes = sizeof(schema_test::Alerts);
    source.alignment = alignof(schema_test::Alerts);
    source.schema = alerts_id.name;
    source.schema_hash = alerts_id.hash;
    source.bfbs.assign(alerts_id.bfbs.begin(), alerts_id.bfbs.end());
    producer.declared.sources.push_back(std::move(source));

    toml +=
        "[[subsystems.telemetry.labels]]\n"
        "channel = \"bank/status/ch" +
        std::to_string(i) +
        "/routine_index\"\n"
        "from = \"bank.names\"\n";
  }
  const auto cfg = config::ParseRobotConfigString(toml);
  const auto findings = LintTelemetryConfig(cfg, {producer});
  ASSERT_EQ(findings.size(), 1u);
  EXPECT_EQ(findings[0].severity, naming::Severity::ERROR);
  EXPECT_EQ(findings[0].subject, "telemetry");
  EXPECT_NE(findings[0].message.find("64-slot"), std::string::npos)
      << findings[0].message;
}

// REQ-OPS-38, REQ-CONTRACT-10: LintParameterKeys accepts an explicit empty
// `labels = []` when telemetry reports reading `"labels"`.
TEST(DescribeGraphUnitTest, LintParameterKeysAcceptsEmptyTelemetryLabels) {
  const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[subsystems.telemetry]
node = "//talOS/telemetry:node"
labels = []
)");
  NodeDescription telemetry{.roster_name = "telemetry",
                            .target = "//talOS/telemetry:node",
                            .answered = true};
  telemetry.declared.name = "telemetry";
  telemetry.declared.target = "//talOS/telemetry:node";
  telemetry.declared.params = std::vector<introspect::ParamRead>{
      {"telemetry", "stale_timeout_us"},  {"telemetry", "include"},
      {"telemetry", "exclude"},           {"telemetry", "labels"},
      {"telemetry", "labels[0].channel"}, {"telemetry", "labels[0].from"},
  };
  EXPECT_TRUE(LintParameterKeys(cfg, {telemetry}, "").empty());
}

// A member the launcher adds reads no subsystem table, so its describe's
// lack of params says nothing about another subsystem's keys: the bridge
// answering without them, beside a table of its name, leaves an unread key
// of `arm` an error. A subsystem's own node without params leaves only its
// own table unchecked, which is the one warning, naming it: an unread key of
// `arm`, whose node reports its parameters, stays an error that names the
// silent node (it may read the key with param_of).
// REQ-CONTRACT-10, REQ-CONTRACT-42
TEST(DescribeGraphUnitTest, ASilentNodeLeavesOnlyItsOwnParameterKeysUnchecked) {
  const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[subsystems.hardware_node]
gain = 1
[subsystems.arm]
node = "//example/arm:node"
homing_vv = 2
[subsystems.legacy]
node = "//example/legacy:node"
gain_typo = 3
)");
  NodeDescription bridge{.roster_name = std::string{kHardwareNodeName},
                         .target = "//talOS/bridge:hardware_node",
                         .answered = true};
  NodeDescription arm{
      .roster_name = "arm", .target = "//example/arm:node", .answered = true};
  arm.declared.params = std::vector<introspect::ParamRead>{{"arm", "homing_v"}};
  NodeDescription legacy{.roster_name = "legacy",
                         .target = "//example/legacy:node",
                         .answered = true};
  legacy.declared.params = std::vector<introspect::ParamRead>{};
  const auto about = [](const std::vector<naming::Diagnostic>& all,
                        std::string_view subject) {
    std::vector<naming::Diagnostic> found;
    for (const auto& d : all)
      if (d.subject == subject) found.push_back(d);
    return found;
  };
  const auto reporting = LintParameterKeys(cfg, {bridge, arm, legacy}, "");
  for (const auto& subject : {"arm", "legacy"}) {
    const auto findings = about(reporting, subject);
    ASSERT_EQ(findings.size(), 1u) << subject;
    EXPECT_EQ(findings[0].severity, naming::Severity::ERROR)
        << findings[0].message;
  }

  legacy.declared.params.reset();
  const auto silent = LintParameterKeys(cfg, {bridge, arm, legacy}, "");
  const auto arm_findings = about(silent, "arm");
  ASSERT_EQ(arm_findings.size(), 1u);
  EXPECT_EQ(arm_findings[0].severity, naming::Severity::ERROR)
      << arm_findings[0].message;
  EXPECT_NE(arm_findings[0].message.find("homing_vv"), std::string::npos)
      << arm_findings[0].message;
  EXPECT_NE(arm_findings[0].message.find("legacy"), std::string::npos)
      << arm_findings[0].message;
  const auto legacy_findings = about(silent, "legacy");
  ASSERT_EQ(legacy_findings.size(), 1u);
  EXPECT_EQ(legacy_findings[0].severity, naming::Severity::WARNING)
      << legacy_findings[0].message;
}

// A remap entry whose key names no topic the node opens changes nothing,
// silently: the launcher warns, naming the subsystem and the key. An entry
// that moved a topic (its target appears among the described ends,
// absolute or relative to the node) is no finding.
// REQ-CONTRACT-09
TEST(DescribeGraphUnitTest, ARemapEntryThatChangesNoTopicIsWarned) {
  const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[subsystems.lift]
node = "//example/lift:node"
[subsystems.lift.remap]
"target/teleop" = "/lift_left/target/teleop"
"status" = "state/main"
"state/main" = "/other/state"
"state/typo" = "state/other"
"empty" = ""
)");
  NodeDescription lift{
      .roster_name = "lift", .target = "//example/lift:node", .answered = true};
  lift.declared.sources = {
      MakeSource(event::SourceKind::WATCHER, "/lift_left/target/teleop"),
      MakeSource(event::SourceKind::SENDER, "/lift/state/main"),
      // "/lift/" would falsely match "empty" = "" under manual "/<node>/"
      // prefixing, whereas config::ResolveNodeTopic keeps an empty value empty.
      MakeSource(event::SourceKind::SENDER, "/lift/"),
  };
  const auto findings = LintRemapEntries(cfg, {lift});
  ASSERT_EQ(findings.size(), 3u);
  const auto find_key = [&findings](std::string_view key) {
    return std::find_if(findings.begin(), findings.end(),
                        [key](const naming::Diagnostic& d) {
                          return d.severity == naming::Severity::WARNING &&
                                 d.subject == "lift" &&
                                 d.message.find("'" + std::string{key} + "'") !=
                                     std::string::npos;
                        });
  };
  EXPECT_NE(find_key("state/typo"), findings.end());
  EXPECT_NE(find_key("state/main"), findings.end());
  const auto empty_it = find_key("empty");
  ASSERT_NE(empty_it, findings.end());
  EXPECT_EQ(empty_it->message.find("/lift/"), std::string::npos)
      << empty_it->message;
  EXPECT_EQ(find_key("status"), findings.end());
  EXPECT_EQ(find_key("target/teleop"), findings.end());

  lift.answered = false;
  EXPECT_TRUE(LintRemapEntries(cfg, {lift}).empty());
}

// A subsystem node with one talos::Target, as a consumer opens it.
struct LaneConsumer {
  explicit LaneConsumer(Node& node) : target{node} {}
  void update() {}
  talos::Target<schema_test::Mixed> target;
};

// A framework node that reads the declared graph: testing::Sim hands it
// every node added before it, described as --describe describes it.
struct GraphReader {
  explicit GraphReader(Node& node)
      : graph{*talos::detail::NodeAccess::declared_graph(node)} {}
  void update() {}
  talos::detail::DeclaredGraph graph;
};

// Differential: TargetLanesOf, the lanes the lint ties to each policy source,
// are exactly where each node's Target reads them, as its describe reports
// (a relative key and value, an expanded key, the key as opened winning
// over its expansion, a lane moved off the subsystem, and none moved). Both
// resolve through config::ResolveNodeTopic, so this proves the wiring:
// TargetLanesOf asks it for every policy source's relative `target/<source>`
// under the subsystem's own name, as each Target opens it. On
// that graph the lint then counts lift's moved lanes, written at their new
// names, as covering their modes, and refuses wrist's lane moved off wrist.
// REQ-CONTRACT-09
TEST(DescribeGraphUnitTest, TargetLanesAreWhereEachTargetReadsItsSources) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[robot.targets]
teleop = ["align", "teleop"]
autonomous = ["auto"]

[subsystems.lift.remap]
"target/teleop" = "target/driver"
"/lift/target/teleop" = "target/ignored"
"/lift/target/auto" = "/lift/target/routine"

[subsystems.wrist.remap]
"target/align" = "/left_wrist/target/align"

[subsystems.arm]
)";
  const auto cfg = config::ParseRobotConfigString(kToml);
  const naming::TargetLanes lanes = TargetLanesOf(cfg);
  auto sim = testing::Sim::FromToml(kToml);
  sim.add<LaneConsumer>("lift");
  sim.add<LaneConsumer>("wrist");
  sim.add<LaneConsumer>("arm");
  const auto& graph = sim.add<GraphReader>("graph_reader").graph;

  std::vector<naming::NodeShape> shapes;
  for (const auto& described : graph) {
    SCOPED_TRACE(described.name);
    // Target opens one non-observer envelope reader per source in
    // policy.Sources() order (talOS/devices/target.cc). Comparing per-source
    // maps rather than flat topic sets catches swapped or miskeyed sources.
    const std::vector<std::string> policy_sources =
        cfg.TargetsFor(described.name).Sources();
    std::vector<std::string> read;
    for (const auto& source : described.sources) {
      if (naming::IsReader(source.kind) && !source.observer() &&
          !schema::EnvelopeInner(source.schema).empty()) {
        read.push_back(source.name);
      }
    }
    ASSERT_EQ(read.size(), policy_sources.size());
    naming::TargetLanes::mapped_type read_by_source;
    for (std::size_t i = 0; i < policy_sources.size(); ++i) {
      read_by_source.emplace(policy_sources[i], read[i]);
    }
    ASSERT_TRUE(lanes.contains(described.name));
    EXPECT_EQ(lanes.at(described.name), read_by_source);
    shapes.push_back({described.name, "", described.sources});
  }
  ASSERT_EQ(shapes.size(), 3u);
  EXPECT_EQ(lanes.size(), 3u);
  EXPECT_EQ(lanes.at("lift").at("teleop"), "/lift/target/driver");
  EXPECT_EQ(lanes.at("arm").at("auto"), "/arm/target/auto");

  shapes.push_back(
      {"driver",
       "",
       {MakeSource(event::SourceKind::SENDER, "/lift/target/driver"),
        MakeSource(event::SourceKind::SENDER, "/arm/target/teleop"),
        MakeSource(event::SourceKind::SENDER, "/wrist/target/teleop")}});
  shapes.push_back(
      {"routine",
       "",
       {MakeSource(event::SourceKind::SENDER, "/lift/target/routine"),
        MakeSource(event::SourceKind::SENDER, "/arm/target/auto"),
        MakeSource(event::SourceKind::SENDER, "/wrist/target/auto")}});
  shapes.push_back(
      {std::string{kHardwareNodeName},
       "",
       {MakeSource(event::SourceKind::SENDER, "/hw/state"),
        MakeSource(event::SourceKind::SENDER, "/hw/status"),
        MakeSource(event::SourceKind::SENDER, "/hw/state/driver_station")},
       /*hardware_bridge=*/true});
  const auto findings =
      naming::LintGraph(shapes, TargetSourcesOf(cfg), TargetModeSourcesOf(cfg),
                        /*require_target_coverage=*/true, lanes);
  std::vector<std::string> refused;
  for (const auto& finding : findings)
    if (finding.severity == naming::Severity::ERROR)
      refused.push_back(finding.subject);
  EXPECT_EQ(refused, std::vector<std::string>{"wrist"})
      << "lift and arm are covered; wrist reads /left_wrist/target/align";
}

// End-to-end through config::ResolveNodeTopic -> TargetLanesOf -> LintGraph:
// a teleop source remapped onto a non-lane-shaped topic still requires
// OperatorArming on any explicit Driver Station reader writing that topic
// (REQ-SAFE-14, REQ-CONTRACT-09).
TEST(DescribeGraphUnitTest,
     TargetLanesOfRefusesUnarmedWriterOfNonLaneRemappedTeleopSource) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[robot.targets]
teleop = ["teleop"]

[subsystems.lift.remap]
"target/teleop" = "/operator/command/lift"
)";
  const auto cfg = config::ParseRobotConfigString(kToml);
  const naming::TargetLanes lanes = TargetLanesOf(cfg);
  ASSERT_EQ(lanes.at("lift").at("teleop"), "/operator/command/lift");

  auto make_shapes = [](std::uint32_t writer_flags) {
    return std::vector<naming::NodeShape>{
        {"driver",
         "",
         {MakeSource(event::SourceKind::WATCHER, "/hw/state/driver_station"),
          MakeSource(event::SourceKind::SENDER, "/operator/command/lift",
                     writer_flags)}},
        {"lift",
         "",
         {MakeSource(event::SourceKind::WATCHER, "/operator/command/lift"),
          MakeSource(event::SourceKind::SENDER, "/hw/request/lift",
                     naming::kSourceFlagHardwareRequest)}},
        {std::string{kHardwareNodeName},
         "",
         {MakeSource(event::SourceKind::SENDER, "/hw/state/driver_station"),
          MakeSource(event::SourceKind::WATCHER, "/hw/request/lift")},
         /*hardware_bridge=*/true},
    };
  };

  const auto unarmed = naming::LintGraph(
      make_shapes(0), TargetSourcesOf(cfg), TargetModeSourcesOf(cfg),
      /*require_target_coverage=*/false, lanes);
  const auto arming_err = std::find_if(
      unarmed.begin(), unarmed.end(), [](const naming::Diagnostic& d) {
        return d.severity == naming::Severity::ERROR &&
               d.subject == "/operator/command/lift" &&
               d.message.find("OperatorArming") != std::string::npos &&
               d.message.find("REQ-SAFE-14") != std::string::npos;
      });
  EXPECT_NE(arming_err, unarmed.end());

  const auto armed = naming::LintGraph(
      make_shapes(naming::kSourceFlagOperatorArming), TargetSourcesOf(cfg),
      TargetModeSourcesOf(cfg), /*require_target_coverage=*/false, lanes);
  const auto armed_err =
      std::find_if(armed.begin(), armed.end(), [](const naming::Diagnostic& d) {
        return d.severity == naming::Severity::ERROR &&
               d.subject == "/operator/command/lift";
      });
  EXPECT_EQ(armed_err, armed.end());
}

// METHODOLOGY §6 for parameters: LintParameterUnits skips framework subsystem
// sections (motors, sensors, etc.) and recursively walks nested user parameter
// tables, warning with dotted paths on numeric leaves (or non-empty numeric
// arrays) without a unit suffix while accepting unit-suffixed leaves.
TEST(DescribeGraphUnitTest, LintParameterUnitsWalksNestedUserTables) {
  const auto cfg = config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.arm]
node = "//example/arm:node"
[subsystems.arm.pid]
gain = 1.5
kp_per_rad = 4.0
gains = [0.1, 0.2]
offsets_m = [0.0, 0.5]
mode = "trap"
enabled = true
empty_arr = []
[subsystems.arm.control.nested]
damping = 0.25
[subsystems.arm.limits]
max_speed_mps = 2.0
[subsystems.arm.motors.shoulder]
type = "TalonFX"
bus = "can_s2"
can_id = 1
max_voltage = 12.0
slot0 = { p = 0.1, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }
[subsystems.arm.sensors.encoder]
type = "CANcoder"
bus = "can_s2"
can_id = 2
[subsystems.arm.digital_inputs.limit]
dio = 1
[subsystems.arm.pwm_outputs.servo]
channel = 1

[subsystems.wrist]
node = "//example/wrist:node"
[subsystems.wrist.pid]
kp_per_rad = 2.0
[subsystems.wrist.limits]
max_speed_mps = 1.5
[subsystems.wrist.motors.wrist]
type = "TalonFX"
bus = "can_s2"
can_id = 3
max_voltage = 12.0
slot0 = { p = 0.2, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0 }
)");
  const auto findings = LintParameterUnits(cfg);
  ASSERT_EQ(findings.size(), 1u);
  EXPECT_EQ(findings[0].severity, naming::Severity::WARNING);
  EXPECT_EQ(findings[0].subject, "arm");
  EXPECT_NE(findings[0].message.find("control.nested.damping"),
            std::string::npos)
      << findings[0].message;
  EXPECT_NE(findings[0].message.find("pid.gain"), std::string::npos)
      << findings[0].message;
  EXPECT_NE(findings[0].message.find("pid.gains"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("kp_per_rad"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("max_speed_mps"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("offsets_m"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("max_voltage"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("slot0"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("dio"), std::string::npos)
      << findings[0].message;
  EXPECT_EQ(findings[0].message.find("channel"), std::string::npos)
      << findings[0].message;

  // Framework sub-tables without unit-suffixed keys (e.g. motors, sensors)
  // are skipped even when they hold arbitrary unitless numeric keys.
  config::RobotConfig raw;
  talos::config::MutableTomlData(raw) = toml::parse(R"(
[subsystems.s.motors.m]
can_id = 1
wobble = 2
[subsystems.s.sensors.enc]
can_id = 2
raw_ticks = 42
[subsystems.s.pid]
kp_per_rad = 1.0
)");
  EXPECT_TRUE(LintParameterUnits(raw).empty());
}

// REQ-CONTRACT-29: GraphToJson shares SourceShapeToJson with DescribeToJson so
// all 8 SourceShape flags appear in graph.json (the 3 always-emitted flags and
// the 5 safety/delivery flags when set, omitted when false) without bfbs.
TEST(DescribeGraphTest, GraphToJsonEmitsAllEightSourceShapeFlags) {
  constexpr std::uint64_t kSchemaHash = 0x0123456789abcdefULL;
  constexpr std::uint32_t kMessageBytes = 64;
  constexpr std::uint32_t kAlignment = 8;
  constexpr std::uint32_t kSlots = 1024;

  naming::SourceShape all_flags;
  all_flags.kind = event::SourceKind::SENDER;
  all_flags.name = "/hw/request/arm";
  all_flags.message_bytes = kMessageBytes;
  all_flags.flags =
      naming::kSourceFlagExternal | naming::kSourceFlagOptional |
      naming::kSourceFlagObserver | naming::kSourceFlagHardwareRequest |
      naming::kSourceFlagUntargetedOutputs | naming::kSourceFlagOperatorArming |
      naming::kSourceFlagInternalDriverStation | naming::kSourceFlagLatestOnly;
  all_flags.schema = "talos.hardware.Packet";
  all_flags.schema_hash = kSchemaHash;
  all_flags.alignment = kAlignment;
  all_flags.slots = kSlots;
  all_flags.bfbs = "opaque-bfbs-payload";

  naming::SourceShape plain;
  plain.kind = event::SourceKind::WATCHER;
  plain.name = "/arm/state";
  plain.message_bytes = kMessageBytes;
  plain.flags = 0;
  plain.schema = "arm.ArmState";
  plain.schema_hash = kSchemaHash;
  plain.alignment = kAlignment;
  plain.slots = kSlots;

  NodeDescription node;
  node.roster_name = "arm";
  node.target = "//example/arm:node";
  node.answered = true;
  node.declared.name = "arm";
  node.declared.target = "//example/arm:node";
  node.declared.sources = {all_flags, plain};

  const std::string json =
      GraphToJson(1, "/robot/robot.toml", {node}, {}, "", {});

  for (const std::string_view expected : {
           "\"external\": true",
           "\"optional\": true",
           "\"observer\": true",
           "\"hardware_request\": true",
           "\"untargeted_outputs\": true",
           "\"operator_arming\": true",
           "\"internal_driver_station\": true",
           "\"latest_only\": true",
       }) {
    EXPECT_NE(json.find(expected), std::string::npos)
        << "missing " << expected << " in:\n"
        << json;
  }
  EXPECT_EQ(json.find("\"bfbs\""), std::string::npos) << json;

  // Verify false optional flags are omitted on plain sources (golden parity).
  const std::string plain_json = GraphToJson(1, "/robot/robot.toml", {[&] {
                                               NodeDescription d = node;
                                               d.declared.sources = {plain};
                                               return d;
                                             }()},
                                             {}, "", {});
  EXPECT_NE(
      plain_json.find(
          "\"external\": false, \"optional\": false, \"observer\": false"),
      std::string::npos)
      << plain_json;
  for (const std::string_view omitted : {
           "\"hardware_request\"",
           "\"untargeted_outputs\"",
           "\"operator_arming\"",
           "\"internal_driver_station\"",
           "\"latest_only\"",
       }) {
    EXPECT_EQ(plain_json.find(omitted), std::string::npos)
        << "unexpected " << omitted << " in:\n"
        << plain_json;
  }
}

}  // namespace
}  // namespace talos::launcher
