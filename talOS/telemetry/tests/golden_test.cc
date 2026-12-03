// The telemetry stream, C++ side, against the golden files Studio decodes.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "geometry/geometry_generated.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/config_validation.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/node.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "telemetry_golden/golden_message_generated.h"

namespace talos::telemetry {

namespace telemetry_test {

// node.h's seam: fixes a constructed node's stream id before its first tick.
class FixedStreamId {
 public:
  static void Set(Telemetry& telemetry, std::uint64_t stream_id) {
    telemetry.stream_id_ = stream_id;
  }
};

}  // namespace telemetry_test

namespace {

using telemetry_golden::Gear;
using telemetry_golden::GoldenStatus;
using telemetry_golden::Wheel;

constexpr std::string_view kTopic = "/golden/status";

// Every value distinct per channel, at each kind's edges: integers of every
// width at a negative or past-2^53 value, a double with all 52 mantissa bits
// set, -0, NaN and both infinities.
GoldenStatus Message(double slip_ratio) {
  return GoldenStatus{true,
                      false,
                      true,
                      -100,
                      -30000,
                      -2000000000,
                      -4611686018427387907,  // -(2^62 + 3)
                      250,
                      65000,
                      4000000000u,
                      18446744073709551557ull,  // the largest prime below 2^64
                      9007199254740993,         // 2^53 + 1
                      12.375f,
                      1.9999999999999998,  // 2 - 2^-52: every mantissa bit set
                      -0.0,
                      std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::infinity(),
                      -std::numeric_limits<double>::infinity(),
                      Gear::HIGH,
                      Wheel{Gear::MID, slip_ratio}};
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream stream{path, std::ios::binary};
  return {std::istreambuf_iterator<char>{stream}, {}};
}

// With TALOS_UPDATE_GOLDEN=1 (under bazel run) writes `stream` to `file` in
// the source tree; otherwise requires it to equal the golden file at the
// runfiles path environment variable `variable` names.
void ExpectGolden(const std::string& stream, const char* variable,
                  std::string_view file) {
  const char* update = std::getenv("TALOS_UPDATE_GOLDEN");
  if (update != nullptr && std::string_view{update} == "1") {
    const char* workspace = std::getenv("BUILD_WORKSPACE_DIRECTORY");
    ASSERT_NE(workspace, nullptr) << "update the golden file with bazel run";
    std::ofstream{std::filesystem::path{workspace} / file, std::ios::binary}
        << stream;
    return;
  }
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  ASSERT_NE(runfiles, nullptr) << error;
  const char* golden = std::getenv(variable);
  ASSERT_NE(golden, nullptr) << variable << " is not set";
  const std::filesystem::path path{runfiles->Rlocation(golden)};
  const std::string expected = ReadFile(path);
  // The first differing byte, not two dumps of binary.
  const auto [ours, theirs] = std::mismatch(stream.begin(), stream.end(),
                                            expected.begin(), expected.end());
  EXPECT_TRUE(ours == stream.end() && theirs == expected.end())
      << path.string() << " (" << expected.size()
      << " B) differs from the encoder's output (" << stream.size()
      << " B) from byte " << (ours - stream.begin())
      << "; regenerate it as the test's comment says";
}

// Guards the telemetry stream Studio decodes against the checked-in golden
// testdata/golden/stream.bin, which //studio:telemetry_golden_test decodes
// with Studio's TelemetryDecoder (the worker's live path) and holds to the
// values below: a page or sample encoding changed on this side changes these
// bytes, and the same change on the browser side fails that test. The
// stream is what the producer and the Studio bridge write, through the
// channel model (FlattenTopic, ReadChannel), the node's dictionary rules
// (AppendValidatedChannel) and the page encoder (frames.h): the dictionary
// pages, a keyframe, then a change-only update that changes
// golden/status/wheel/slip_ratio and makes golden/status/cold_degc absent.
// An intended change regenerates it (talOS/telemetry/README.md, "Pages"):
//   TALOS_UPDATE_GOLDEN=1 bazel run //talOS/telemetry:golden_test
// REQ-CONTRACT-28
TEST(TelemetryGolden, StreamEqualsTheGoldenFile) {
  const schema::Identity identity = schema::Of<GoldenStatus>();
  const std::vector<Channel> fields =
      FlattenTopic(kTopic, identity.name, identity.bfbs);
  // As the node builds its dictionary: pose/valid first, then each topic's
  // channels.
  std::vector<ChannelDef> dictionary;
  AppendValidatedChannel(dictionary, {}, "pose/valid",
                         Talos::Telemetry::ChannelKind_Bool);
  for (const Channel& field : fields) {
    AppendValidatedChannel(dictionary, {}, field.name, field.kind, field.unit,
                           field.labels, field.alert);
  }
  ASSERT_EQ(dictionary.size(), 22u);

  // Each channel's raw sample of `message`, as the node's tick reads it.
  const auto read = [&fields](const GoldenStatus& message) {
    std::vector<std::uint64_t> values{1};  // pose/valid
    const std::span<const std::byte> bytes =
        std::as_bytes(std::span{&message, 1});
    for (const Channel& field : fields) {
      std::uint64_t raw = 0;
      EXPECT_TRUE(ReadChannel(field, bytes, raw)) << field.name;
      values.push_back(raw);
    }
    return values;
  };
  std::vector<std::uint32_t> every(dictionary.size());
  for (std::uint32_t i = 0; i < every.size(); ++i) every[i] = i;

  PageHeader header{
      .stream_id = 0xF00DFACE12345678ull,
      .sequence_id = 700,
      .timestamp_ns = 1767225600123456789ull,
      .dictionary_id = DictionaryId(dictionary),
      .channel_count = static_cast<std::uint32_t>(dictionary.size())};
  const Talos::Telemetry::Pose chassis{1.5,    -2.25,    0.125,
                                       0.0625, -0.03125, 3.0};
  std::string stream;
  const auto append = [&stream](std::span<const std::uint8_t> page) {
    stream.append(reinterpret_cast<const char*>(page.data()), page.size());
  };
  flatbuffers::FlatBufferBuilder builder{1024};
  EncodeDictionaryPages(builder, header, dictionary, append);
  ASSERT_TRUE(EncodeValuePages(builder, header, chassis, true, every,
                               read(Message(-1234.5678)), {},
                               [&append](std::span<const std::uint8_t> page,
                                         const PageSpan&) { append(page); }));

  // The bridge's change-only update: one changed value, one channel absent.
  const std::vector<std::uint64_t> next = read(Message(0.25));
  std::uint32_t slip = 0;
  std::uint32_t cold = 0;
  for (std::uint32_t i = 0; i < dictionary.size(); ++i) {
    if (dictionary[i].name == "golden/status/wheel/slip_ratio") slip = i;
    if (dictionary[i].name == "golden/status/cold_degc") cold = i;
  }
  ASSERT_NE(slip, 0u);
  ASSERT_NE(cold, 0u);
  header.sequence_id = 701;
  header.timestamp_ns += 10'000'000;
  const std::uint32_t changed[] = {slip};
  const std::uint64_t changed_values[] = {next[slip]};
  const std::uint32_t absent[] = {cold};
  ASSERT_TRUE(EncodeValuePages(builder, header, chassis, false, changed,
                               changed_values, absent,
                               [&append](std::span<const std::uint8_t> page,
                                         const PageSpan&) { append(page); }));

  ExpectGolden(stream, "TALOS_GOLDEN_STREAM",
               "talOS/telemetry/testdata/golden/stream.bin");
}

// The golden node stream's source: a pose estimate (the [studio] pose
// topic) and the golden status on four topics, 96 channels with pose/valid,
// so a tick of every channel takes two value pages.
class GoldenSource {
 public:
  explicit GoldenSource(Node& node)
      : pose{node.publish<::geometry::PoseEstimate>("/golden/state")},
        status{node.publish<GoldenStatus>("/golden/status")},
        left{node.publish<GoldenStatus>("/golden/status/left")},
        right{node.publish<GoldenStatus>("/golden/status/right")},
        rear{node.publish<GoldenStatus>("/golden/status/rear")} {}

  Publisher<::geometry::PoseEstimate> pose;
  Publisher<GoldenStatus> status;
  Publisher<GoldenStatus> left;
  Publisher<GoldenStatus> right;
  Publisher<GoldenStatus> rear;
};

// Appends every page published on a byte topic, in order.
class PageTopic final : public talos::detail::ByteTopic {
 public:
  explicit PageTopic(std::vector<std::string>& pages) : pages_{pages} {}
  bool write(std::span<const std::byte> message) override {
    pages_.emplace_back(reinterpret_cast<const char*>(message.data()),
                        message.size());
    return true;
  }

 private:
  std::vector<std::string>& pages_;
};

// A simulated loop's port whose byte topics keep every page (testing::Sim's
// keep only the newest).
class PagePort final
    : public talos::detail::LoopPortFor<event::SimulatedEventLoop<>> {
 public:
  PagePort(event::SimulatedEventLoop<>& loop, std::vector<std::string>& pages)
      : LoopPortFor{loop}, pages_{pages} {}
  std::unique_ptr<talos::detail::ByteTopic> open_byte_topic(
      std::string_view, std::size_t, const BytePublishOptions&) override {
    return std::make_unique<PageTopic>(pages_);
  }

 private:
  std::vector<std::string>& pages_;
};

constexpr std::uint64_t kNodeStreamId = 0x0123456789ABCDEFull;

// Guards what the telemetry node itself puts in a frame against the
// checked-in golden testdata/golden/node_stream.bin, which
// //studio:telemetry_golden_test decodes with Studio's TelemetryDecoder and
// holds to values it states from the script below. The stream is the real
// node's update() on a simulated clock, its stream id fixed through node.h's
// seam (telemetry_test::FixedStreamId), fed by a source node:
//   t = 0 ms   the pose estimate (valid, x 1.5 m, y -2.25 m, yaw 3 rad,
//              sample_time_ns 4000000) and Message(slip) on /golden/status
//              (-1234.5678), /left (0.5), /right (-0.75), /rear (1.0);
//   t = 12 ms  Message(0.25) on /golden/status only;
// and ticks every 10 ms with stale_timeout_us 25000:
//   10 ms  sequence 0: the dictionary, then every channel (two value pages);
//   20 ms  sequence 1: every channel, /golden/status's slip 0.25;
//   30 ms  sequence 2: the pose and the three other topics are 30 ms old, so
//          absent; pose/valid 0, a zero chassis, /golden/status carried;
//   40 ms  sequence 3: nothing fresh; one last keyframe of pose/valid 0;
//   50 ms  nothing: no source fresh since the last frame.
// So the node's dictionary order, its channel reads (offset, width, kind),
// its chassis and staleness rules, its sequence and its timestamp (the
// tick's time, not a message's) are each in these bytes. An intended change
// regenerates it (talOS/telemetry/README.md, "Pages"):
//   TALOS_UPDATE_GOLDEN=1 bazel run //talOS/telemetry:golden_test
// REQ-CONTRACT-28
TEST(TelemetryGolden, NodeStreamEqualsTheGoldenFile) {
  const auto config = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[studio]
topic = "/talos/telemetry"
pose_topic = "/golden/state"
[subsystems.golden]
node = "//golden:node"
[subsystems.telemetry]
node = "//talOS/telemetry:node"
stale_timeout_us = 25000
)"));

  event::SimulationEnvironment env;
  event::SimulatedEventLoop<> source_loop{env};
  talos::detail::LoopPortFor<event::SimulatedEventLoop<>> source_port{
      source_loop};
  auto source_node = talos::detail::NodeAccess::create(talos::detail::NodeSetup{
      .name = "golden", .config = config, .loop = &source_port});
  GoldenSource source{*source_node};
  talos::detail::NodeAccess::start(*source_node);
  talos::detail::DeclaredGraph graph;
  graph.push_back(talos::detail::DescribeNode(
      *source_node, "//golden:node", source_loop.manifest(),
      introspect::LoopSourceFlags(source_loop)));

  std::vector<std::string> pages;
  event::SimulatedEventLoop<> telemetry_loop{env};
  PagePort telemetry_port{telemetry_loop, pages};
  auto telemetry_node = talos::detail::NodeAccess::create(
      talos::detail::NodeSetup{.name = "telemetry",
                               .config = config,
                               .loop = &telemetry_port,
                               .graph = [&graph] { return &graph; }});
  Telemetry telemetry{*telemetry_node};
  telemetry_test::FixedStreamId::Set(telemetry, kNodeStreamId);
  talos::detail::NodeAccess::set_update(*telemetry_node,
                                        [&telemetry] { telemetry.update(); });
  talos::detail::NodeAccess::start(*telemetry_node);
  ASSERT_EQ(telemetry.dictionary().size(), 96u);

  const auto run_to = [&](std::int64_t ms) {
    const auto at = event::MonotonicTime::from_nanos(ms * 1'000'000);
    source_loop.run_until(at);
    telemetry_loop.run_until(at);
  };
  source.pose.send(::geometry::PoseEstimate{
      4'000'000, ::geometry::Pose2d{1.5, -2.25, 3.0},
      ::geometry::Twist2d{0.5, -0.25, 0.125}, true, true, 7, 2});
  source.status.send(Message(-1234.5678));
  source.left.send(Message(0.5));
  source.right.send(Message(-0.75));
  source.rear.send(Message(1.0));
  std::vector<std::size_t> pages_by_tick;
  for (const std::int64_t ms : {10, 20, 30, 40, 50}) {
    if (ms == 20) {
      run_to(12);
      source.status.send(Message(0.25));
    }
    const std::size_t before = pages.size();
    run_to(ms);
    pages_by_tick.push_back(pages.size() - before);
  }
  // The script's shape; the bytes are the golden's.
  EXPECT_EQ(pages_by_tick, (std::vector<std::size_t>{3, 2, 1, 1, 0}));

  std::string stream;
  for (const std::string& page : pages) stream += page;
  ExpectGolden(stream, "TALOS_GOLDEN_NODE_STREAM",
               "talOS/telemetry/testdata/golden/node_stream.bin");
}

// The production path the seam above bypasses: each constructed node draws
// its own nonzero stream id, so a viewer sees a restarted producer as a new
// stream (README.md, "Pages").
// REQ-CONTRACT-28
TEST(TelemetryGolden, EachNodeDrawsItsOwnNonzeroStreamId) {
  const auto config = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfigString(R"(
[robot]
period_us = 10000
[studio]
topic = "/talos/telemetry"
[subsystems.telemetry]
node = "//talOS/telemetry:node"
)"));
  const auto draw = [&config] {
    event::SimulationEnvironment env;
    event::SimulatedEventLoop<> loop{env};
    std::vector<std::string> pages;
    PagePort port{loop, pages};
    auto node = talos::detail::NodeAccess::create(talos::detail::NodeSetup{
        .name = "telemetry", .config = config, .loop = &port});
    return Telemetry{*node}.stream_id();
  };
  const std::uint64_t first = draw();
  const std::uint64_t second = draw();
  EXPECT_NE(first, 0u);
  EXPECT_NE(second, 0u);
  EXPECT_NE(first, second);
}

}  // namespace
}  // namespace talos::telemetry
