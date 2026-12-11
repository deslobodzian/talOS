// launcher_test_support against the real writers it stands in front of:
// manifest.json as SessionManifest::ToJson writes it, and a describing stub
// whose --describe answer the real parser reads back. No REQ row: test
// infrastructure.

#include "talOS/launcher/launcher_test_support.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

#include "talOS/introspection/describe.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/session.h"
#include "talOS/process/test_support.h"

namespace talos::launcher::testing {
namespace {

using talos::testing::ScopedTempDir;
using talos::testing::ThrowsContaining;

constexpr std::uint64_t kSessionIdPastInt64 = 0xF000'0000'0000'0001;
constexpr int kAlphaRestarts = 1;
constexpr pid_t kFirstRunPid = 41;
constexpr pid_t kSecondRunPid = 42;
// Only bounds a hang (docs/TESTING.md §6.3): a stub answers at once.
constexpr std::chrono::milliseconds kProbeHang{20'000};

TEST(LauncherTestSupport, ReadsTheManifestTheSessionWrites) {
  const ScopedTempDir dir;
  SessionManifest manifest;
  manifest.session_id = kSessionIdPastInt64;
  NodeProcessInfo alpha;
  alpha.name = "alpha";
  alpha.restart_count = kAlphaRestarts;
  alpha.runs.push_back(NodeRun{.pid = kFirstRunPid});
  alpha.runs.push_back(NodeRun{.pid = kSecondRunPid});
  NodeProcessInfo beta;
  beta.name = "beta";
  manifest.nodes = {alpha, beta};
  dir.write("manifest.json", manifest.ToJson());

  const nlohmann::json loaded = LoadManifestJson(dir.path());
  const nlohmann::json* node = ManifestNode(loaded, "alpha");
  ASSERT_NE(node, nullptr);
  EXPECT_EQ(EntryInteger(*node, "restart_count"), kAlphaRestarts);
  EXPECT_EQ(EntryInteger(*node, "no_such_key"), std::nullopt);
  EXPECT_EQ(EntryInteger(*node, "name"), std::nullopt) << "a string";
  EXPECT_EQ(EntryInteger(loaded, "session_id"), std::nullopt)
      << "a uint64 past int64 must not read negative";

  const nlohmann::json runs = ManifestRuns(loaded, "alpha");
  ASSERT_EQ(runs.size(), 2U);
  EXPECT_EQ(EntryInteger(runs[0], "pid"), kFirstRunPid);
  EXPECT_EQ(EntryInteger(runs[1], "pid"), kSecondRunPid);
  EXPECT_TRUE(ManifestRuns(loaded, "beta").empty());
  EXPECT_EQ(ManifestNode(loaded, "gamma"), nullptr);
  EXPECT_TRUE(ManifestRuns(loaded, "gamma").empty());
}

TEST(LauncherTestSupport, AMissingOrTruncatedManifestThrowsNamingIt) {
  const ScopedTempDir dir;
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { (void)LoadManifestJson(dir.path()); }, "manifest.json"));
  dir.write("manifest.json", "{\"nodes\": [");
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { (void)LoadManifestJson(dir.path()); },
      {"manifest.json", "not a JSON object"}));
}

TEST(LauncherTestSupport, FixtureTomlCarriesRobotKeysInItsRobotTable) {
  const ScopedTempDir dir;
  const std::string path = WriteFixtureToml(dir, "log_max_bytes = 1200\n");
  EXPECT_EQ(path, dir.file("robot.toml").string());
  const std::string text = dir.read("robot.toml");
  EXPECT_EQ(text.find("[robot]\nlog_max_bytes = 1200\nname ="), 0U) << text;
}

TEST(LauncherTestSupport, ADescribingStubAnswersAsItsNodeAndRunsItsBody) {
  const ScopedTempDir dir;
  const std::string stub = WriteDescribingStub(
      dir, "alpha_stub.sh", "alpha", "echo ran > \"$(dirname \"$0\")/ran\"\n");
  introspect::Description description;
  std::string error;
  ASSERT_TRUE(
      ProbeDescribe({stub, "--describe"}, kProbeHang, description, error))
      << error;
  EXPECT_EQ(description.name, "alpha");
  EXPECT_EQ(description.target, "//example/alpha:node");
  EXPECT_FALSE(std::filesystem::exists(dir.file("ran")))
      << "--describe ran the body";
  ASSERT_EQ(std::system(stub.c_str()), 0);
  EXPECT_EQ(dir.read("ran"), "ran\n");
  EXPECT_EQ(StubDescription("hardware_node").target,
            "//talOS/bridge:hardware_node");
}

TEST(LauncherTestSupport, EndpointsAgreeOnASizeAndDifferAcrossSizes) {
  const auto small = Sender("/alpha/state");
  const auto same = Watcher("/alpha/state");
  const auto large = Watcher("/alpha/state", kEndpointBytes * 2);
  EXPECT_EQ(small.message_bytes, kEndpointBytes);
  EXPECT_EQ(small.schema, same.schema);
  EXPECT_EQ(small.schema_hash, same.schema_hash);
  EXPECT_NE(small.schema_hash, large.schema_hash);
  EXPECT_EQ(same.kind, event::SourceKind::WATCHER);
}

}  // namespace
}  // namespace talos::launcher::testing
