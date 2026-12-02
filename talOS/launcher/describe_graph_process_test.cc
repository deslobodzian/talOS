// DescribeGraph and ProbeDescribe against shell stubs they fork and exec:
// the integration lane (docs/TESTING.md §2), kept out of describe_graph_test.
// The stubs answer at once; each case is judged by what the probe reports.
#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/describe_graph_test_support.h"
#include "talOS/launcher/roster.h"

namespace talos::launcher {
namespace {

using testing::DescribingStubAt;
using testing::FindingAbout;
using testing::StubSpec;
using testing::WriteExecutableStub;

naming::SourceShape MakeSource(event::SourceKind kind, std::string name) {
  naming::SourceShape source;
  source.kind = kind;
  source.name = std::move(name);
  return source;
}

// REQ-OPS-01, REQ-OPS-03: a Pass-2 --graph probe failure clears any Pass-1
// declared.sources so stale topics never reach GraphToJson, topic counts,
// session segments, or target-lane criticality checks.
TEST(DescribeGraphProcessTest,
     Pass2FailureClearsStalePass1SourcesFromGraphAndTopics) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} /
      "describe_graph_pass2_failure";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);

  introspect::Description pass1;
  pass1.name = "reader";
  pass1.target = "//example/reader:node";
  pass1.reads_graph = true;
  naming::SourceShape state_sender =
      MakeSource(event::SourceKind::SENDER, "/reader/state");
  state_sender.message_bytes = 16;
  state_sender.alignment = 8;
  state_sender.slots = 16;
  state_sender.schema = "example.State";
  state_sender.schema_hash = 0x123456789abcdef0ULL;
  pass1.sources.push_back(state_sender);

  const std::filesystem::path stub = dir / "reader_stub.sh";
  ASSERT_NO_FATAL_FAILURE(
      WriteExecutableStub(stub,
                          "#!/bin/sh\n"
                          "for arg in \"$@\"; do\n"
                          "  if [ \"$arg\" = \"--graph\" ]; then\n"
                          "    exit 1\n"
                          "  fi\n"
                          "done\n"
                          "cat <<'TALOS_DESCRIBE'\n" +
                              introspect::DescribeToJson(pass1) +
                              "TALOS_DESCRIBE\n"
                              "exit 0\n"));

  NodeSpec spec;
  spec.name = "reader";
  spec.target = "//example/reader:node";
  spec.binary_path = stub.string();
  spec.critical = false;
  spec.owns_actuators = false;

  LauncherOptions options;
  options.config_path = (dir / "robot.toml").string();
  options.output_dir = dir.string();

  std::vector<NodeDescription> described;
  const auto diagnostics = DescribeGraph({spec}, options, described);
  EXPECT_FALSE(naming::HasError(diagnostics));
  ASSERT_EQ(described.size(), 1u);
  EXPECT_FALSE(described[0].answered);
  EXPECT_TRUE(described[0].declared.sources.empty());
  EXPECT_EQ(CountDeclaredTopics(described), 0u);

  const std::string json =
      GraphToJson(1, options.config_path, described, diagnostics);
  EXPECT_NE(json.find("\"described\": false"), std::string::npos) << json;
  EXPECT_NE(json.find("\"sources\": []"), std::string::npos) << json;
  EXPECT_EQ(json.find("/reader/state"), std::string::npos) << json;

  // Synthetic unanswered NodeDescription carrying stale sources (including a
  // target-lane sender and invalid slots = 0) must be ignored by all
  // downstream helpers.
  NodeSpec synthetic_spec;
  synthetic_spec.name = "reader";
  synthetic_spec.target = "//example/reader:node";
  synthetic_spec.critical = false;
  synthetic_spec.owns_actuators = false;

  NodeDescription synthetic{.roster_name = "reader",
                            .target = "//example/reader:node",
                            .answered = false,
                            .error = "probe failed"};
  naming::SourceShape stale_target =
      MakeSource(event::SourceKind::SENDER, "/beta/target/teleop");
  stale_target.message_bytes = 16;
  stale_target.alignment = 8;
  stale_target.slots = 0;
  stale_target.schema = "example.Target";
  stale_target.schema_hash = 0x1111222233334444ULL;
  synthetic.declared.sources.push_back(std::move(stale_target));

  EXPECT_EQ(CountDeclaredTopics({synthetic}), 0u);
  EXPECT_TRUE(LintCriticalNodes({synthetic_spec}, {synthetic}).empty());
  EXPECT_NO_THROW({
    const std::vector<RTMSQueue> segments = CreateSessionSegments({synthetic});
    EXPECT_TRUE(segments.empty());
  });

  const std::string synthetic_json = GraphToJson(2, "", {synthetic}, {});
  EXPECT_NE(synthetic_json.find("\"described\": false"), std::string::npos)
      << synthetic_json;
  EXPECT_NE(synthetic_json.find("\"sources\": []"), std::string::npos)
      << synthetic_json;
  EXPECT_EQ(synthetic_json.find("/beta/target/teleop"), std::string::npos)
      << synthetic_json;

  std::filesystem::remove_all(dir);
}

// A subsystem whose binary describes itself by another name runs as that
// name: without its subsystem's table, so without its target policy, and
// target coverage, keyed by the subsystem, never judges it. Where coverage
// is required that is an error naming the subsystem; elsewhere a warning.
// The hardware bridge is known by its roster slot, so a replacement binary
// of another name stays a warning.
// REQ-CONTRACT-09, REQ-SAFE-41
TEST(DescribeGraphProcessTest,
     ASubsystemWhoseBinaryHasAnotherNameFailsCoverage) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} / "describe_graph_misnamed";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const std::vector<NodeSpec> specs{
      StubSpec(std::string{kHardwareNodeName}, "//example/rio_bridge:node",
               DescribingStubAt(dir, "bridge.sh", "rio_bridge",
                                "//example/rio_bridge:node")),
      StubSpec("superstructure", "//example/coordinator:node",
               DescribingStubAt(dir, "coordinator.sh", "coordinator",
                                "//example/coordinator:node")),
  };
  LauncherOptions options;
  options.output_dir = dir.string();
  for (const bool coverage : {false, true}) {
    SCOPED_TRACE(coverage ? "coverage required" : "coverage not required");
    std::vector<NodeDescription> described;
    const auto diagnostics =
        DescribeGraph(specs, options, described, {}, {}, coverage);
    const auto* misnamed =
        FindingAbout(diagnostics, "superstructure", "coordinator");
    ASSERT_NE(misnamed, nullptr);
    EXPECT_EQ(misnamed->severity,
              coverage ? naming::Severity::ERROR : naming::Severity::WARNING)
        << misnamed->ToString();
    const auto* bridge =
        FindingAbout(diagnostics, kHardwareNodeName, "rio_bridge");
    ASSERT_NE(bridge, nullptr);
    EXPECT_EQ(bridge->severity, naming::Severity::WARNING)
        << bridge->ToString();
  }
  std::filesystem::remove_all(dir);
}

// The hw namespace's one writer is the roster's bridge slot, not whichever
// binary calls itself `hardware_node`: the bridge slot's binary describing
// itself as `rio_bridge` may write /hw/state, while a subsystem whose binary
// describes itself as `hardware_node` may not.
// REQ-SAFE-27, REQ-CONTRACT-09
TEST(DescribeGraphProcessTest, TheHwWriterExemptionFollowsTheRosterSlot) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} / "describe_graph_hw_slot";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  naming::SourceShape state =
      MakeSource(event::SourceKind::SENDER, "/hw/state");
  state.message_bytes = 48;
  state.alignment = 8;
  state.slots = 1024;
  state.schema = "example.State";
  state.schema_hash = 0x5555666677778888ULL;
  LauncherOptions options;
  options.output_dir = dir.string();
  const auto hw_writer_error =
      [](const std::vector<naming::Diagnostic>& diagnostics) {
        const auto* finding = FindingAbout(
            diagnostics, "/hw/state", "written only by the hardware bridge");
        return finding != nullptr &&
               finding->severity == naming::Severity::ERROR;
      };

  const std::vector<NodeSpec> bridge{
      StubSpec(std::string{kHardwareNodeName}, "//example/rio_bridge:node",
               DescribingStubAt(dir, "bridge.sh", "rio_bridge",
                                "//example/rio_bridge:node", "", {state}))};
  std::vector<NodeDescription> described;
  const auto bridge_findings = DescribeGraph(bridge, options, described);
  ASSERT_EQ(described.size(), 1U);
  ASSERT_TRUE(described[0].answered);
  EXPECT_FALSE(hw_writer_error(bridge_findings));

  const std::vector<NodeSpec> impostor{
      StubSpec("alpha", "//example/alpha:node",
               DescribingStubAt(dir, "alpha.sh", std::string{kHardwareNodeName},
                                "//example/alpha:node", "", {state}))};
  described.clear();
  const auto impostor_findings = DescribeGraph(impostor, options, described);
  ASSERT_EQ(described.size(), 1U);
  ASSERT_TRUE(described[0].answered);
  EXPECT_TRUE(hw_writer_error(impostor_findings));
  // Named by its [subsystems.<name>] key, and by what it calls itself.
  EXPECT_NE(FindingAbout(impostor_findings, "/hw/state",
                         "is written by 'alpha' (its binary describes itself "
                         "as 'hardware_node')"),
            nullptr);
  EXPECT_NE(FindingAbout(impostor_findings, "alpha", "hardware_node"), nullptr);
  std::filesystem::remove_all(dir);
}

// REQ-OPS-01: ProbeDescribe refuses a probe that prints valid JSON and then
// exits non-zero or dies by a fatal signal, clearing `out` rather than
// keeping parsed or pre-existing fields.
TEST(DescribeGraphProcessTest,
     ProbeDescribeRefusesNonZeroExitOrSignalAfterValidJson) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} /
      "describe_graph_probe_exit_status";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);

  introspect::Description valid;
  valid.name = "probe_node";
  valid.target = "//example/probe_node:node";
  naming::SourceShape state_sender =
      MakeSource(event::SourceKind::SENDER, "/probe_node/state");
  state_sender.message_bytes = 16;
  state_sender.alignment = 8;
  state_sender.slots = 16;
  state_sender.schema = "example.State";
  state_sender.schema_hash = 0x123456789abcdef0ULL;
  valid.sources.push_back(state_sender);
  const std::string valid_json = introspect::DescribeToJson(valid);

  const std::filesystem::path ok_stub = dir / "ok.sh";
  ASSERT_NO_FATAL_FAILURE(WriteExecutableStub(ok_stub,
                                              "#!/bin/sh\n"
                                              "cat <<'TALOS_DESCRIBE'\n" +
                                                  valid_json +
                                                  "TALOS_DESCRIBE\n"
                                                  "exit 0\n"));

  const std::filesystem::path exit1_stub = dir / "exit1.sh";
  ASSERT_NO_FATAL_FAILURE(WriteExecutableStub(exit1_stub,
                                              "#!/bin/sh\n"
                                              "cat <<'TALOS_DESCRIBE'\n" +
                                                  valid_json +
                                                  "TALOS_DESCRIBE\n"
                                                  "exit 1\n"));

  const std::filesystem::path abrt_stub = dir / "abrt.sh";
  ASSERT_NO_FATAL_FAILURE(
      WriteExecutableStub(abrt_stub,
                          "#!/bin/sh\n"
                          "cat <<'TALOS_DESCRIBE'\n" +
                              valid_json +
                              "TALOS_DESCRIBE\n"
                              "ulimit -c 0 2>/dev/null || true\n"
                              "kill -ABRT $$\n"));

  // Positive control: the same JSON with exit 0 succeeds.
  {
    introspect::Description out;
    std::string error;
    EXPECT_TRUE(ProbeDescribe({ok_stub.string(), "--describe"},
                              std::chrono::seconds{10}, out, error))
        << error;
    EXPECT_EQ(out.name, "probe_node");
    ASSERT_EQ(out.sources.size(), 1u);
  }

  // Non-zero exit after valid JSON is refused and clears pre-seeded `out`.
  {
    introspect::Description out;
    out.name = "sentinel";
    out.sources.push_back(
        MakeSource(event::SourceKind::SENDER, "/sentinel/state"));
    std::string error;
    EXPECT_FALSE(ProbeDescribe({exit1_stub.string(), "--describe"},
                               std::chrono::seconds{10}, out, error));
    EXPECT_TRUE(out.sources.empty());
    EXPECT_TRUE(out.name.empty());
    EXPECT_NE(error.find("exit code 1"), std::string::npos) << error;
  }

  // Fatal signal after valid JSON is refused and clears pre-seeded `out`.
  {
    introspect::Description out;
    out.name = "sentinel";
    out.sources.push_back(
        MakeSource(event::SourceKind::SENDER, "/sentinel/state"));
    std::string error;
    EXPECT_FALSE(ProbeDescribe({abrt_stub.string(), "--describe"},
                               std::chrono::seconds{10}, out, error));
    EXPECT_TRUE(out.sources.empty());
    EXPECT_TRUE(out.name.empty());
    EXPECT_NE(error.find("SIGABRT"), std::string::npos) << error;
  }

  std::filesystem::remove_all(dir);
}

}  // namespace
}  // namespace talos::launcher
