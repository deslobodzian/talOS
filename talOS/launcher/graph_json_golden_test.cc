// graph.json's one golden (REQ-CONTRACT-29): GraphToJson's output for a fixed
// graph, which //studio:declared_test parses with studio/src/system.ts.
#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/describe_graph.h"

namespace talos::launcher {
namespace {

naming::SourceShape Topic(event::SourceKind kind, std::string name,
                          std::string schema, std::uint64_t schema_hash,
                          std::uint32_t message_bytes,
                          std::uint32_t flags = 0) {
  naming::SourceShape source;
  source.kind = kind;
  source.name = std::move(name);
  source.message_bytes = message_bytes;
  source.flags = flags;
  source.schema = std::move(schema);
  source.schema_hash = schema_hash;
  source.alignment = 8;
  source.slots = 1024;
  return source;
}

naming::SourceShape Timer(std::string name) {
  naming::SourceShape source;
  source.kind = event::SourceKind::TIMER;
  source.name = std::move(name);
  return source;
}

NodeDescription Answered(std::string name, std::string target,
                         std::vector<naming::SourceShape> sources) {
  NodeDescription node;
  node.roster_name = name;
  node.target = target;
  node.answered = true;
  node.declared.name = std::move(name);
  node.declared.target = std::move(target);
  node.declared.sources = std::move(sources);
  return node;
}

// Every field Studio reads takes a value its parser's default would not
// give: an end of each attribute, a timer (no schema), a node that did not
// answer, both severities and two CAN buses. A writer that renames a key
// then fails here, and a golden regenerated with the new key fails
// //studio:declared_test, which reads the values back.
std::string GoldenGraph() {
  constexpr std::uint64_t kPacket = 0x0123456789abcdefULL;
  constexpr std::uint64_t kShooterTarget = 0x1111222233334444ULL;
  constexpr std::uint64_t kShooterState = 0xfedcba9876543210ULL;
  using event::SourceKind;
  std::vector<NodeDescription> described;
  described.push_back(Answered(
      "hardware_node", "//talOS/bridge:hardware_node",
      {Topic(SourceKind::SENDER, "/hw/state", "talos.hardware.Packet", kPacket,
             1436),
       Topic(SourceKind::SENDER, "/hw/command", "talos.hardware.Packet",
             kPacket, 1436, naming::kSourceFlagExternal),
       Topic(SourceKind::WATCHER, "/hw/request/shooter",
             "talos.hardware.Packet", kPacket, 1436)}));
  described.push_back(
      Answered("shooter", "//bench/main_processor/shooter:node",
               {Timer("update"),
                Topic(SourceKind::WATCHER, "/shooter/target/teleop",
                      "shooter.ShooterTarget", kShooterTarget, 24,
                      naming::kSourceFlagOptional),
                Topic(SourceKind::SENDER, "/shooter/state",
                      "shooter.ShooterState", kShooterState, 16),
                Topic(SourceKind::SENDER, "/hw/request/shooter",
                      "talos.hardware.Packet", kPacket, 1436)}));
  described.push_back(Answered(
      "telemetry", "//talOS/telemetry:node",
      {Topic(SourceKind::FETCHER, "/shooter/state", "shooter.ShooterState",
             kShooterState, 16, naming::kSourceFlagObserver)}));
  NodeDescription camera;
  camera.roster_name = "front_camera";
  camera.target = "//bench/main_processor/camera:node";
  camera.error = "no answer to --describe within 5 s";
  described.push_back(std::move(camera));
  const std::vector<naming::Diagnostic> diagnostics = {
      {naming::Severity::ERROR, "front_camera",
       "did not answer --describe: no answer to --describe within 5 s"},
      {naming::Severity::WARNING, "/shooter/target/teleop",
       "no node writes this target lane yet"},
  };
  return GraphToJson(
      42, "/robot/main_processor/configuration/robot.toml", described,
      diagnostics,
      "0f1e2d3c4b5a69788796a5b4c3d2e1f00f1e2d3c4b5a69788796a5b4c3d2e1f0",
      {"can_s2", "canivore"});
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream stream{path, std::ios::binary};
  return {std::istreambuf_iterator<char>{stream}, {}};
}

// testdata/graph_golden.json is GraphToJson's output, byte for byte, and
// Studio parses that file (studio/tests/declared.test.ts): so the writer and
// the reader are held to one document. An intended change regenerates it:
//   TALOS_UPDATE_GOLDEN=1 bazel run //talOS/launcher:graph_json_golden_test
// then fix studio/src/system.ts against it in the same commit.
// REQ-CONTRACT-29
TEST(GraphJsonGolden, WriterReproducesTheDocumentStudioParses) {
  const std::string written = GoldenGraph();
  const char* update = std::getenv("TALOS_UPDATE_GOLDEN");
  if (update != nullptr && std::string_view{update} == "1") {
    const char* workspace = std::getenv("BUILD_WORKSPACE_DIRECTORY");
    ASSERT_NE(workspace, nullptr) << "update the golden file with bazel run";
    std::ofstream{std::filesystem::path{workspace} /
                      "talOS/launcher/testdata/graph_golden.json",
                  std::ios::binary}
        << written;
    return;
  }
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  ASSERT_NE(runfiles, nullptr) << error;
  const char* golden = std::getenv("TALOS_GRAPH_GOLDEN");
  ASSERT_NE(golden, nullptr) << "TALOS_GRAPH_GOLDEN is not set";
  const std::filesystem::path path{runfiles->Rlocation(golden)};
  EXPECT_EQ(written, ReadFile(path))
      << path.string()
      << " differs from GraphToJson's output; regenerate it as this test's "
         "comment says";
}

}  // namespace
}  // namespace talos::launcher
