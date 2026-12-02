// The Studio bridge's --describe probe against its grace on the real clock
// (REQ-OPS-30): the integration lane (docs/TESTING.md §2), kept out of
// describe_graph_test.
#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/names.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/describe_graph_test_support.h"
#include "talOS/launcher/roster.h"

namespace talos::launcher {
namespace {

using testing::DescribingStubAt;
using testing::FindingAbout;
using testing::StubSpec;

// The Studio bridge, an observer, does not hold the roster's start on its
// probe: one still running `studio_probe_grace` after the other members'
// probes have returned is killed and left out (its one warning), while the
// members are described; one that answers inside the grace is described
// like any member. Both sides are judged by the probe's outcome, not by a
// clock: the late bridge answers 10 s after it starts, a third of the 30 s
// describe deadline, so a wait for anything but the 50 ms grace (the
// deadline less a second, say) sees it answer; the prompt bridge answers
// after 1.5 s, inside its 20 s grace, so a wait shorter than that (none, or
// the production 1 s in place of the option) cuts it. That 1.5 s is the
// case's subject, a real poll timeout with no clock seam, so it runs here.
// REQ-OPS-30
TEST(DescribeGraphStudioProbeTest, AStudioProbeIsCutAtItsGraceNotTheDeadline) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} / "describe_graph_studio";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  NodeSpec alpha = StubSpec(
      "alpha", "//example/alpha:node",
      DescribingStubAt(dir, "alpha.sh", "alpha", "//example/alpha:node"));
  const auto studio = [&](std::string_view file, std::string_view before) {
    NodeSpec spec = StubSpec(
        std::string{kStudioBridgeName}, "//studio/bridge:studio_bridge",
        DescribingStubAt(dir, file, "studio_bridge",
                         "//studio/bridge:studio_bridge", before));
    spec.studio_bridge = true;
    spec.critical = false;
    return spec;
  };
  LauncherOptions options;
  options.output_dir = dir.string();
  options.describe_timeout_ms = 30000;

  options.studio_probe_grace = std::chrono::milliseconds{50};
  std::vector<NodeDescription> described;
  const auto diagnostics = DescribeGraph(
      {alpha, studio("late.sh", "sleep 10\n")}, options, described);
  ASSERT_EQ(described.size(), 2u);
  EXPECT_TRUE(described[0].answered) << described[0].error;
  EXPECT_FALSE(described[1].answered)
      << "the roster waited past the 50 ms grace for the Studio probe";
  EXPECT_NE(described[1].error.find("no answer within 50 ms"),
            std::string::npos)
      << described[1].error;
  EXPECT_FALSE(naming::HasError(diagnostics));
  EXPECT_NE(FindingAbout(diagnostics, kStudioBridgeName, "without Studio"),
            nullptr);

  options.studio_probe_grace = std::chrono::milliseconds{20000};
  DescribeGraph({alpha, studio("prompt.sh", "sleep 1.5\n")}, options,
                described);
  ASSERT_EQ(described.size(), 2u);
  EXPECT_TRUE(described[0].answered) << described[0].error;
  EXPECT_TRUE(described[1].answered)
      << "a Studio probe answering inside its grace was cut: "
      << described[1].error;
  std::filesystem::remove_all(dir);
}

}  // namespace
}  // namespace talos::launcher
