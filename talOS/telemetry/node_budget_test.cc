#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "schema_test/shapes_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/node.h"
#include "talOS/telemetry/node_test_support.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "talOS/telemetry/wire.h"

// matrix: n/a 1, 3, 9, 12 (channel-budget and paging tests; node matrix in
// node_test.cc)

namespace talos::telemetry {
namespace {

using namespace std::chrono_literals;
using Talos::Telemetry::Frame;
using test_support::DecodeRaw;
using test_support::DictionaryMap;
using test_support::FrameHolder;
using test_support::LatestFrame;
using test_support::MakeDoubleStructSchema;
using test_support::ShapesNode;
using test_support::Sub;
using test_support::TelemetryToml;
using testing::ScopedTempDir;
using testing::Sim;
using testing::ThrowsContaining;

// Each topic contributes one channel after excluding its offset field.
class BoundaryChannelsNode {
 public:
  explicit BoundaryChannelsNode(talos::Node& node) {
    const auto count = node.param<std::int64_t>("channel_count", 0);
    for (std::int64_t i = 0; i < count; ++i) {
      publishers_.push_back(node.publish<schema_test::Inner>(
          "/budget/state/" + std::to_string(i)));
    }
  }

  void send() {
    for (auto& publisher : publishers_) {
      publisher.send(schema_test::Inner{schema_test::Mode::LOW, 1.0f});
    }
  }

 private:
  std::vector<talos::Publisher<schema_test::Inner>> publishers_;
};

// A tick past one page's worth of channels publishes as several pages of one
// sequence, each within the page cap. (The Studio bridge's telemetry_test
// reassembles such pages channel by channel.)
TEST(TelemetryTest, ValuesPastOnePagePublishInPages) {
  Sim sim = Sim::FromToml(TelemetryToml(
      {.subsystems = {Sub("budget", "//budget:node", "m",
                          "channel_count = 300\n")},
       .telemetry_keys = "exclude = [\"budget/state/*/offset_m\"]\n"}));
  auto& source = sim.add<BoundaryChannelsNode>("budget");
  const auto& telemetry = sim.add<Telemetry>("telemetry");
  ASSERT_EQ(telemetry.dictionary().size(), 301u);
  const PageBudget budget = MeasurePages(telemetry.dictionary());
  ASSERT_GE(budget.value_pages, 3u);
  EXPECT_LE(budget.largest_value_page, telemetry_wire::kMaxValueFrameBytes);

  source.send();
  sim.step(20ms);
  const auto last = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(last, nullptr);
  ASSERT_EQ(last->dictionary(), nullptr);
  EXPECT_TRUE(last->keyframe());
  EXPECT_EQ(last->channel_count(), 301u);
  EXPECT_EQ(last->page_count(), budget.value_pages);
  EXPECT_EQ(last->page(), last->page_count() - 1);
  EXPECT_LE(last.bytes.size(), telemetry_wire::kMaxValueFrameBytes);
}

// The channel cap is exact: a dictionary of kMaxChannels constructs, one more
// is refused naming the largest source (a keyframe of it could not fit the
// Studio bridge's burst, so no client could ever be sent one whole).
// REQ-CONTRACT-28
TEST(TelemetryTest, ChannelCapAdmitsExactlyMaxChannels) {
  const auto config = [](std::string_view exclude) {
    return TelemetryToml(
        {.subsystems = {Sub(
             "budget", "//budget:node", "m",
             "channel_count = " +
                 std::to_string(telemetry_wire::kMaxChannels / 2) + "\n")},
         .telemetry_keys = "exclude = [" + std::string{exclude} + "]\n"});
  };
  // Two channels per topic plus pose/valid, less one excluded.
  Sim at_cap = Sim::FromToml(config(R"("budget/state/0/offset_m")"));
  at_cap.add<BoundaryChannelsNode>("budget");
  EXPECT_EQ(at_cap.add<Telemetry>("telemetry").dictionary().size(),
            telemetry_wire::kMaxChannels);

  Sim over = Sim::FromToml(config(""));
  over.add<BoundaryChannelsNode>("budget");
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { over.add<Telemetry>("telemetry"); },
      {"2049 channels", "budget/state"}));
}

// `/budget/state` as a struct of `field_count` doubles, each named
// `name_bytes` long; the schema is built by hand so a test sets any length.
class LongNamesNode {
 public:
  explicit LongNamesNode(talos::Node& node) {
    const auto count =
        static_cast<std::size_t>(node.param<std::int64_t>("field_count", 1));
    const auto name_bytes =
        static_cast<std::size_t>(node.param<std::int64_t>("name_bytes", 1));
    schema_ = MakeDoubleStructSchema("budget.State", count, name_bytes);
    talos::detail::NodeAccess::add_publisher(
        node, "/budget/state", count * sizeof(double), 8,
        talos::schema::Identity{"budget.State", 12345, schema_});
  }

 private:
  std::string schema_;
};

// LongNamesNode's channels are this prefix plus the field name, so this is
// the longest field name whose channel Studio still decodes.
constexpr std::string_view kLongNamesPrefix = "budget/state/";
constexpr std::size_t kLongestFieldName =
    telemetry_wire::kMaxDictionaryStringBytes - kLongNamesPrefix.size();

// The channel LongNamesNode's first field produces.
std::string LongChannelName(std::size_t name_bytes) {
  std::string field = "0";
  field.resize(name_bytes, 'x');
  return std::string{kLongNamesPrefix} + field;
}

std::string LongNamesConfig(std::size_t field_count, std::size_t name_bytes,
                            std::string_view telemetry_keys = "") {
  return TelemetryToml(
      {.include_studio = false,
       .subsystems = {Sub("budget", "//budget:node", "m",
                          "field_count = " + std::to_string(field_count) +
                              "\nname_bytes = " + std::to_string(name_bytes) +
                              "\n")},
       .telemetry_keys = std::string{telemetry_keys}});
}

// A node may declare a message of more scalars than a dictionary holds; the
// config's exclude brings it within the cap, as for any large source. Here
// /budget/state has 2100 doubles (fields "0xxx" to "2099") and excluding
// the names starting with 1
// leaves 989: telemetry constructs and serves exactly those. Counting the
// excluded channels against the topic cap refused the whole node.
// REQ-CONTRACT-28
TEST(TelemetryTest, ExcludedChannelsDoNotCountAgainstATopicsCap) {
  Sim sim = Sim::FromToml(
      LongNamesConfig(2100, 4, R"(exclude = ["budget/state/1*"])"));
  sim.add<LongNamesNode>("budget");
  const auto& telemetry = sim.add<Telemetry>("telemetry");
  std::size_t served = 0;
  for (const ChannelDef& channel : telemetry.dictionary()) {
    if (!channel.name.starts_with(kLongNamesPrefix)) continue;
    ++served;
    EXPECT_NE(channel.name[kLongNamesPrefix.size()], '1') << channel.name;
  }
  EXPECT_EQ(served, 2100u - 1111u);

  // Excluding nothing keeps all 2100: the refusal names that many, not the
  // cap plus one, so the author knows how much to exclude.
  Sim over = Sim::FromToml(LongNamesConfig(2100, 4));
  over.add<LongNamesNode>("budget");
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { over.add<Telemetry>("telemetry"); }, "budget/state (2100)"));
}

TEST(TelemetryTest, DictionaryPastOneSlotPagesAndOneChannelMustFitAPage) {
  // 64 channels of the longest name Studio decodes: more dictionary than one
  // slot holds, so it takes several pages.
  Sim sim = Sim::FromToml(LongNamesConfig(64, kLongestFieldName));
  sim.add<LongNamesNode>("budget");
  const auto& telemetry = sim.add<Telemetry>("telemetry");
  EXPECT_GE(MeasurePages(telemetry.dictionary()).dictionary_pages, 2u);

  // One channel whose entry alone outgrows a page cannot be paged; the
  // refusal names it.
  const std::vector<ChannelDef> oversized{
      {"status/huge", "",
       std::vector<std::string>(1024, std::string(256, 'x'))}};
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { static_cast<void>(MeasurePages(oversized)); }, "'status/huge'"));
}

// Owns a topic whose channels fall under Studio's derived/ prefix.
class DerivedOwnerNode {
 public:
  explicit DerivedOwnerNode(talos::Node& node)
      : state_{node.publish<schema_test::Inner>("/derived/state")} {}

  talos::Publisher<schema_test::Inner> state_;
};

// Studio refuses a whole dictionary over one channel it cannot decode, which
// blanks the stream; construction refuses that channel instead, by name.
TEST(TelemetryTest, ChannelStudioCannotDecodeIsRefusedByName) {
  Sim at_limit = Sim::FromToml(LongNamesConfig(1, kLongestFieldName));
  at_limit.add<LongNamesNode>("budget");
  EXPECT_NO_THROW(at_limit.add<Telemetry>("telemetry"));

  const std::string over_limit = LongChannelName(kLongestFieldName + 1);
  Sim over = Sim::FromToml(LongNamesConfig(1, kLongestFieldName + 1));
  over.add<LongNamesNode>("budget");
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { over.add<Telemetry>("telemetry"); }, "'" + over_limit + "'"));

  // The remedy the refusal points at: excluding the channel.
  Sim excluded = Sim::FromToml(LongNamesConfig(
      1, kLongestFieldName + 1, "exclude = [\"" + over_limit + "\"]\n"));
  excluded.add<LongNamesNode>("budget");
  EXPECT_NO_THROW(excluded.add<Telemetry>("telemetry"));

  Sim derived = Sim::FromToml(
      TelemetryToml({.include_studio = false,
                     .subsystems = {Sub("derived", "//derived:node", "m")}}));
  derived.add<DerivedOwnerNode>("derived");
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { derived.add<Telemetry>("telemetry"); }, "'derived/state/mode'"));
}

// REQ-CONTRACT-28: enum labels admit exactly kMaxEnumLabels (1024) labels at
// construction (and fit the dictionary page cap on tick 0) and refuse one more
// (1025) cleanly at construction.
TEST(TelemetryTest, EnumLabelCapAdmitsMaxLabelsAndRefusesOneMore) {
  const auto make_labels = [](std::size_t count) {
    std::string array = "[";
    for (std::size_t i = 0; i < count; ++i) {
      if (i != 0) array += ", ";
      array += "\"" + std::to_string(i) + "\"";
    }
    array += "]";
    return array;
  };
  const auto config = [&](std::size_t count) {
    return TelemetryToml(
        {.subsystems = {Sub("demo", "//demo:node", "m"),
                        Sub("autonomous", "//autonomous:node", "",
                            "routines = " + make_labels(count) + "\n")},
         .trailing = "[[subsystems.telemetry.labels]]\n"
                     "channel = \"demo/state/sample_count\"\n"
                     "from = \"autonomous.routines\"\n"});
  };

  Sim at_cap = Sim::FromToml(config(telemetry_wire::kMaxEnumLabels));
  auto& shapes = at_cap.add<ShapesNode>("demo");
  const auto& telemetry = at_cap.add<Telemetry>("telemetry");
  const auto dict = DictionaryMap(telemetry);
  ASSERT_TRUE(dict.contains("demo/state/sample_count"));
  const auto& labels = dict.at("demo/state/sample_count")->labels;
  ASSERT_EQ(labels.size(), telemetry_wire::kMaxEnumLabels);
  EXPECT_EQ(labels.front(), "0");
  EXPECT_EQ(labels.back(), std::to_string(telemetry_wire::kMaxEnumLabels - 1));
  const PageBudget budget = MeasurePages(telemetry.dictionary());
  EXPECT_GE(budget.dictionary_pages, 1u);
  EXPECT_LE(budget.dictionary_pages + budget.value_pages,
            telemetry_wire::slot_count);
  shapes.mixed_.send(schema_test::Mixed{true,
                                        1.0,
                                        schema_test::Level::TOP,
                                        1023,
                                        {schema_test::Mode::LOW, 0.0f},
                                        0.0f});
  at_cap.step(20ms);
  const auto frame = LatestFrame(at_cap, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  EXPECT_EQ(DecodeRaw(telemetry, frame.get()).at("demo/state/sample_count"),
            1023u);

  Sim over = Sim::FromToml(config(telemetry_wire::kMaxEnumLabels + 1));
  over.add<ShapesNode>("demo");
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { over.add<Telemetry>("telemetry"); },
      {"labels[0].from", "1025 labels", "1024-label limit"}));
}

class BadBfbsNode {
 public:
  explicit BadBfbsNode(talos::Node& node) {
    using talos::detail::NodeAccess;
    NodeAccess::add_publisher(
        node, "/bad/state", 16, 8,
        talos::schema::Identity{"bad.State", 12345, "invalid schema bytes"});
  }
};

class MissingObjectNode {
 public:
  explicit MissingObjectNode(talos::Node& node) {
    using talos::detail::NodeAccess;
    const auto schema = talos::schema::Of<schema_test::Mixed>();
    NodeAccess::add_publisher(
        node, "/missing_obj/state", 16, 8,
        talos::schema::Identity{"bad.NonExistent", 12345, schema.bfbs});
  }
};

TEST(TelemetryTest, BadBfbsAndMissingObjectErrors) {
  Sim sim1 = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("bad", "//bad:node", "m_bad")}}));
  sim1.add<BadBfbsNode>("bad");
  EXPECT_THROW(sim1.add<Telemetry>("telemetry"), std::invalid_argument);

  Sim sim2 = Sim::FromToml(TelemetryToml(
      {.subsystems = {Sub("missing", "//missing:node", "m_missing")}}));
  sim2.add<MissingObjectNode>("missing");
  EXPECT_THROW(sim2.add<Telemetry>("telemetry"), std::invalid_argument);
}

// ByteTopic sink that appends every frame published on `/talos/telemetry` in
// order, unlike testing::Sim's LatestBytes which retains only the last page of
// each tick.
class CollectingByteTopic final : public talos::detail::ByteTopic {
 public:
  explicit CollectingByteTopic(std::vector<FrameHolder>& frames)
      : frames_{frames} {}

  bool write(std::span<const std::byte> message) override {
    frames_.push_back(
        FrameHolder{std::vector<std::byte>(message.begin(), message.end())});
    return true;
  }

 private:
  std::vector<FrameHolder>& frames_;
};

class CollectingPort final
    : public talos::detail::LoopPortFor<event::SimulatedEventLoop<>> {
 public:
  CollectingPort(event::SimulatedEventLoop<>& loop,
                 std::vector<FrameHolder>& frames)
      : LoopPortFor{loop}, frames_{frames} {}

  std::unique_ptr<talos::detail::ByteTopic> open_byte_topic(
      std::string_view, std::size_t, const BytePublishOptions&) override {
    return std::make_unique<CollectingByteTopic>(frames_);
  }

 private:
  std::vector<FrameHolder>& frames_;
};

// Runs a source node alongside Telemetry with a CollectingPort capturing every
// frame emitted on each tick.
template <typename SourceNode>
struct CollectingHarness {
  ScopedTempDir tmp;
  std::string config_path;
  std::shared_ptr<const config::RobotConfig> config;
  event::SimulationEnvironment env;
  event::SimulatedEventLoop<> src_loop{env};
  talos::detail::LoopPortFor<event::SimulatedEventLoop<>> src_port{src_loop};
  std::unique_ptr<talos::Node> src_node;
  std::unique_ptr<SourceNode> src;
  talos::detail::DeclaredGraph graph;
  std::vector<FrameHolder> collected;
  event::SimulatedEventLoop<> tel_loop{env};
  CollectingPort tel_port{tel_loop, collected};
  std::unique_ptr<talos::Node> tel_node;
  std::unique_ptr<Telemetry> telemetry;

  CollectingHarness(std::string_view toml, std::string_view src_name,
                    std::string_view src_target)
      : config_path{tmp.write("robot.toml", toml).string()},
        config{std::make_shared<const config::RobotConfig>(
            config::ParseRobotConfig(config_path))} {
    src_node = talos::detail::NodeAccess::create(talos::detail::NodeSetup{
        .name = std::string{src_name},
        .config_path = config_path,
        .config = config,
        .loop = &src_port,
    });
    src = std::make_unique<SourceNode>(*src_node);
    talos::detail::NodeAccess::set_update(*src_node, [this] { src->update(); });
    talos::detail::NodeAccess::start(*src_node);
    graph.push_back(talos::detail::DescribeNode(
        *src_node, std::string{src_target}, src_loop.manifest(),
        introspect::LoopSourceFlags(src_loop)));

    tel_node = talos::detail::NodeAccess::create(talos::detail::NodeSetup{
        .name = "telemetry",
        .config_path = config_path,
        .config = config,
        .loop = &tel_port,
        .graph = [this] { return &graph; },
    });
    telemetry = std::make_unique<Telemetry>(*tel_node);
    talos::detail::NodeAccess::set_update(*tel_node,
                                          [this] { telemetry->update(); });
    talos::detail::NodeAccess::start(*tel_node);
  }

  void run_until_ns(std::int64_t nanos) {
    const auto at = event::MonotonicTime::from_nanos(nanos);
    src_loop.run_until(at);
    tel_loop.run_until(at);
  }
};

// Publishes `/budget/state` with enough long-named double channels that both
// dictionary pages and value pages span multiple frames each tick.
class MultiPageSourceNode {
 public:
  static constexpr std::size_t kFields = 250;

  explicit MultiPageSourceNode(talos::Node& node)
      : node_{node},
        schema_{MakeDoubleStructSchema("budget.MultiPage", kFields,
                                       kLongestFieldName)},
        pub_index_{talos::detail::NodeAccess::add_publisher(
            node, "/budget/state", kFields * sizeof(double), 8,
            talos::schema::Identity{"budget.MultiPage", 54321, schema_})},
        payload_(kFields, 1.5) {}

  void update() {
    payload_[0] = static_cast<double>(node_.tick());
    talos::detail::NodeAccess::publisher_send(
        node_, pub_index_, payload_.data(), payload_.size() * sizeof(double));
  }

 private:
  talos::Node& node_;
  std::string schema_;
  std::size_t pub_index_;
  std::vector<double> payload_;
};

// REQ-OPS-22: on tick 0 and every 100th tick thereafter (tick 100), Telemetry
// emits every dictionary page before its value pages; ticks 1..99 emit value
// pages only.
TEST(TelemetryTest, DictionaryPagesEmitFirstOnTick0AndEvery100thTick) {
  CollectingHarness<MultiPageSourceNode> harness{
      TelemetryToml({.subsystems = {Sub("budget", "//budget:node")}}), "budget",
      "//budget:node"};
  const Telemetry& telemetry = *harness.telemetry;
  const auto& collected = harness.collected;

  const PageBudget budget = MeasurePages(telemetry.dictionary());
  ASSERT_GE(budget.dictionary_pages, 2u);
  ASSERT_GE(budget.value_pages, 2u);

  constexpr std::uint64_t kTicks = 101;
  for (std::uint64_t tick = 0; tick < kTicks; ++tick) {
    SCOPED_TRACE("tick " + std::to_string(tick));
    const std::size_t before = collected.size();
    harness.run_until_ns(static_cast<std::int64_t>((tick + 1) * 10'000'000LL));

    const std::size_t emitted = collected.size() - before;
    const bool expect_dict = (tick % 100 == 0);
    const std::size_t expected_dict = expect_dict ? budget.dictionary_pages : 0;
    ASSERT_EQ(emitted, expected_dict + budget.value_pages);

    std::vector<std::string> dict_names;
    for (std::size_t i = 0; i < expected_dict; ++i) {
      const Frame* frame = collected[before + i].get();
      ASSERT_NE(frame, nullptr);
      EXPECT_EQ(frame->sequence_id(), tick);
      EXPECT_EQ(frame->stream_id(), telemetry.stream_id());
      EXPECT_EQ(frame->dictionary_id(), telemetry.dictionary_id());
      EXPECT_EQ(frame->channel_count(), telemetry.dictionary().size());
      ASSERT_NE(frame->dictionary(), nullptr);
      EXPECT_EQ(frame->channels(), nullptr);
      EXPECT_EQ(frame->page(), i);
      EXPECT_EQ(frame->page_count(), budget.dictionary_pages);
      for (const auto* info : *frame->dictionary()) {
        dict_names.push_back(info->name()->str());
      }
    }
    if (expect_dict) {
      ASSERT_EQ(dict_names.size(), telemetry.dictionary().size());
      for (std::size_t c = 0; c < dict_names.size(); ++c) {
        EXPECT_EQ(dict_names[c], telemetry.dictionary()[c].name);
      }
    }
    for (std::size_t i = 0; i < budget.value_pages; ++i) {
      const Frame* frame = collected[before + expected_dict + i].get();
      ASSERT_NE(frame, nullptr);
      EXPECT_EQ(frame->sequence_id(), tick);
      EXPECT_EQ(frame->stream_id(), telemetry.stream_id());
      EXPECT_EQ(frame->dictionary_id(), telemetry.dictionary_id());
      EXPECT_EQ(frame->channel_count(), telemetry.dictionary().size());
      EXPECT_EQ(frame->dictionary(), nullptr);
      EXPECT_TRUE(frame->keyframe());
      EXPECT_EQ(frame->page(), i);
      EXPECT_EQ(frame->page_count(), budget.value_pages);
    }
  }
}

// Publishes four topics with distinct channel counts whose alphabetical order
// disagrees with their descending size order:
//   /alpha/state  (10)   - alphabetically first, third largest
//   /middle/state (1500) - largest
//   /tiny/state   (1)    - smallest (tied with pose/valid; omitted from top 3)
//   /zeta/state   (600)  - alphabetically last, second largest
class DistinctSizedTopicsNode {
 public:
  explicit DistinctSizedTopicsNode(talos::Node& node) {
    const struct {
      const char* topic;
      const char* schema;
      std::size_t fields;
      std::uint64_t hash;
    } specs[] = {
        {"/alpha/state", "sized.Alpha", 10, 1001},
        {"/middle/state", "sized.Middle", 1500, 1002},
        {"/tiny/state", "sized.Tiny", 1, 1003},
        {"/zeta/state", "sized.Zeta", 600, 1004},
    };
    schemas_.reserve(4);
    for (const auto& s : specs) {
      schemas_.push_back(MakeDoubleStructSchema(s.schema, s.fields, 4));
      talos::detail::NodeAccess::add_publisher(
          node, s.topic, s.fields * sizeof(double), 8,
          talos::schema::Identity{s.schema, s.hash, schemas_.back()});
    }
  }

 private:
  std::vector<std::string> schemas_;
};

// REQ-OPS-22: when the dictionary exceeds kMaxChannels, construction fails
// listing the largest contributing topics in descending channel-count order
// and omitting smaller topics beyond the top three.
TEST(TelemetryTest, ChannelCapErrorOrdersLargestSourcesDescending) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("sized", "//sized:node")}}));
  sim.add<DistinctSizedTopicsNode>("sized");
  try {
    sim.add<Telemetry>("telemetry");
    ADD_FAILURE() << "a dictionary past the channel cap constructed";
  } catch (const std::runtime_error& error) {
    const std::string_view msg = error.what();
    // 10 + 1500 + 1 + 600 + 1 (pose/valid) = 2112 channels.
    EXPECT_NE(msg.find("2112 channels"), std::string_view::npos) << msg;
    const std::size_t pos_largest = msg.find("middle/state (1500)");
    const std::size_t pos_second = msg.find("zeta/state (600)");
    const std::size_t pos_third = msg.find("alpha/state (10)");
    ASSERT_NE(pos_largest, std::string_view::npos) << msg;
    ASSERT_NE(pos_second, std::string_view::npos) << msg;
    ASSERT_NE(pos_third, std::string_view::npos) << msg;
    EXPECT_LT(pos_largest, pos_second) << msg;
    EXPECT_LT(pos_second, pos_third) << msg;
    // Smallest topics fall outside the top three and are omitted.
    EXPECT_EQ(msg.find("tiny/state"), std::string_view::npos) << msg;
    EXPECT_EQ(msg.find("pose/valid"), std::string_view::npos) << msg;
  }
}

// Publishes `/budget/state` as a struct of `field_count` unsigned bytes
// (`f0`..`f<N-1>`) so attaching large label arrays puts exactly one channel per
// dictionary page while keeping <= 83 channels in one value page.
class LabelledBytesSourceNode {
 public:
  explicit LabelledBytesSourceNode(talos::Node& node)
      : node_{node},
        count_{static_cast<std::size_t>(
            node.param<std::int64_t>("field_count", 1))},
        payload_(count_, 1) {
    flatbuffers::FlatBufferBuilder fbb;
    std::vector<flatbuffers::Offset<reflection::Field>> fields;
    fields.reserve(count_);
    for (std::size_t i = 0; i < count_; ++i) {
      const auto type =
          reflection::CreateType(fbb, reflection::BaseType::UByte,
                                 reflection::BaseType::None, -1, 0, 1, 0);
      fields.push_back(reflection::CreateFieldDirect(
          fbb, ("f" + std::to_string(i)).c_str(), type,
          static_cast<std::uint16_t>(i), static_cast<std::uint16_t>(i)));
    }
    std::vector<flatbuffers::Offset<reflection::Object>> objects{
        reflection::CreateObjectDirect(fbb, "budget.Bytes", &fields,
                                       /*is_struct=*/true, /*minalign=*/1,
                                       static_cast<std::int32_t>(count_))};
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    schema_.assign(reinterpret_cast<const char*>(fbb.GetBufferPointer()),
                   fbb.GetSize());
    pub_index_ = talos::detail::NodeAccess::add_publisher(
        node, "/budget/state", count_, 1,
        talos::schema::Identity{"budget.Bytes", 98765, schema_});
  }

  void update() {
    talos::detail::NodeAccess::publisher_send(node_, pub_index_,
                                              payload_.data(), payload_.size());
  }

 private:
  talos::Node& node_;
  std::size_t count_;
  std::string schema_;
  std::size_t pub_index_{0};
  std::vector<std::uint8_t> payload_;
};

// REQ-CONTRACT-28, REQ-OPS-22: on tick 0 (and every 100th tick), Telemetry
// emits every dictionary page followed by every value page in one tick into
// the 64-slot OVERWRITE_OLDEST `/talos/telemetry` ring, whose intact burst
// capacity is `slot_count - 1` (63 pages). Exact boundary: 63 combined pages
// construct and drain through a 64-slot OVERWRITE_OLDEST RTMSQueue with 0
// drops; 64 combined pages would self-lap page 0 and are refused naming the
// page counts, burst limit and `slot_count`.
TEST(TelemetryTest, CombinedPagesExceedingRingSlotCountIsRefused) {
  std::string big_labels = "[";
  for (std::size_t i = 0; i < 80; ++i) {
    if (i > 0) big_labels += ", ";
    big_labels +=
        "\"l" + std::to_string(i) + "_" + std::string(136, 'x') + "\"";
  }
  big_labels += "]";
  const auto make_config = [&big_labels](std::size_t count) {
    std::string trailing;
    for (std::size_t i = 0; i < count; ++i) {
      trailing +=
          "[[subsystems.telemetry.labels]]\nchannel = \"budget/state/f" +
          std::to_string(i) + "\"\nfrom = \"budget.big_labels\"\n";
    }
    return TelemetryToml(
        {.subsystems = {Sub("budget", "//budget:node", "",
                            "field_count = " + std::to_string(count) +
                                "\nbig_labels = " + big_labels + "\n")},
         .trailing = std::move(trailing)});
  };

  // Exact boundary 63 (62 dictionary + 1 value): accepted, and tick 0 drains
  // all 63 pages intact (dropped == 0) through a 64-slot OVERWRITE_OLDEST ring.
  {
    CollectingHarness<LabelledBytesSourceNode> harness{
        make_config(telemetry_wire::slot_count - 2), "budget", "//budget:node"};
    const PageBudget budget = MeasurePages(harness.telemetry->dictionary());
    ASSERT_EQ(budget.dictionary_pages, telemetry_wire::slot_count - 2);
    ASSERT_EQ(budget.value_pages, 1u);
    ASSERT_EQ(budget.dictionary_pages + budget.value_pages,
              telemetry_wire::slot_count - 1);

    harness.run_until_ns(10'000'000LL);
    const auto& collected = harness.collected;
    ASSERT_EQ(collected.size(), telemetry_wire::slot_count - 1);

    const std::string topic = "/test/telemetry/b" + std::to_string(::getpid());
    RTMSQueue writer{topic,
                     telemetry_wire::slot_bytes,
                     kMessageAlignment,
                     schema::Bytes(),
                     kTopicOptions.slots,
                     {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                      .read_mode = ReadMode::SEQUENCE,
                      .publisher = true}};
    RTMSQueue reader_q{topic,
                       telemetry_wire::slot_bytes,
                       kMessageAlignment,
                       schema::Bytes(),
                       telemetry_wire::slot_count,
                       {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                        .read_mode = ReadMode::SEQUENCE}};
    const auto reader = reader_q.register_reader();
    ASSERT_TRUE(reader.has_value());

    for (std::size_t i = 0; i < collected.size(); ++i) {
      ASSERT_EQ(writer.write(collected[i].bytes).result, WriteResult::SUCCESS)
          << i;
    }
    std::vector<std::byte> slot(telemetry_wire::slot_bytes);
    MessageInfo info{};
    for (std::size_t i = 0; i < collected.size(); ++i) {
      ASSERT_EQ(reader_q.read_next(*reader, slot, info), ReadResult::OK) << i;
      EXPECT_EQ(info.dropped, 0u) << i;
      const auto payload = telemetry_wire::payload(slot);
      ASSERT_EQ(payload.size(), collected[i].bytes.size()) << i;
      const Frame* frame = Talos::Telemetry::GetSizePrefixedFrame(slot.data());
      ASSERT_NE(frame, nullptr) << i;
      if (i < budget.dictionary_pages) {
        ASSERT_NE(frame->dictionary(), nullptr) << i;
        EXPECT_EQ(frame->page(), i);
        EXPECT_EQ(frame->page_count(), budget.dictionary_pages);
      } else {
        EXPECT_EQ(frame->dictionary(), nullptr) << i;
        EXPECT_TRUE(frame->keyframe());
        EXPECT_EQ(frame->page(), 0u);
        EXPECT_EQ(frame->page_count(), 1u);
      }
    }
    EXPECT_EQ(reader_q.read_next(*reader, slot, info), ReadResult::EMPTY);
    reader_q.release_reader(*reader);
  }

  // Exact boundary 64 (63 dictionary + 1 value): refused because writing 64
  // pages into a 64-slot OVERWRITE_OLDEST ring self-laps dictionary page 0.
  Sim over = Sim::FromToml(make_config(telemetry_wire::slot_count - 1));
  over.add<LabelledBytesSourceNode>("budget");
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { over.add<Telemetry>("telemetry"); },
      {"64 pages", "63 dictionary + 1 value", "63-page", "64-slot"}));
}

// Publishes a 3-segment topic `/big/state/sub` with 2100 doubles so excess
// channels past the flattening cap must bucket under `big/state` together with
// the built channels rather than splitting into `big/state/sub`.
class ThreeSegmentOversizedNode {
 public:
  explicit ThreeSegmentOversizedNode(talos::Node& node)
      : schema_{MakeDoubleStructSchema("big.Sub", 2100, 4)} {
    talos::detail::NodeAccess::add_publisher(
        node, "/big/state/sub", 2100 * sizeof(double), 8,
        talos::schema::Identity{"big.Sub", 6789, schema_});
  }

 private:
  std::string schema_;
};

// REQ-OPS-22: excess channels on a 3-segment topic bucket under `owner/role`
// together with its built channels in the cap refusal.
TEST(TelemetryTest, ExcessChannelsBucketByOwnerAndRole) {
  Sim sim =
      Sim::FromToml(TelemetryToml({.subsystems = {Sub("big", "//big:node")}}));
  sim.add<ThreeSegmentOversizedNode>("big");
  try {
    sim.add<Telemetry>("telemetry");
    ADD_FAILURE() << "a dictionary past the channel cap constructed";
  } catch (const std::runtime_error& error) {
    const std::string_view msg = error.what();
    EXPECT_NE(msg.find("2101 channels"), std::string_view::npos) << msg;
    EXPECT_NE(msg.find("big/state (2100)"), std::string_view::npos) << msg;
    EXPECT_EQ(msg.find("big/state/sub"), std::string_view::npos) << msg;
  }
}

// REQ-OPS-42: EnvelopeChannels prepends two header channels (`mode_since_us`,
// `active`) and bounds total channels to `kMaxTopicChannels` (2048), admitting
// 2046 inner fields and refusing 2047.
TEST(TelemetryTest, EnvelopeChannelsEnforcesMaxTopicChannels) {
  const std::string ok_bfbs =
      MakeDoubleStructSchema("env.InnerOk", kMaxTopicChannels - 2, 4);
  const std::vector<Channel> ok =
      EnvelopeChannels("/demo/target/teleop", "env.InnerOk", ok_bfbs);
  ASSERT_EQ(ok.size(), kMaxTopicChannels);
  EXPECT_EQ(ok[0].name, "demo/target/teleop/mode_since_us");
  EXPECT_EQ(ok[1].name, "demo/target/teleop/active");
  EXPECT_EQ(ok[2].name, "demo/target/teleop/message/0xxx");

  const std::string over_bfbs =
      MakeDoubleStructSchema("env.InnerOver", kMaxTopicChannels - 1, 4);
  EXPECT_THROW(static_cast<void>(EnvelopeChannels("/demo/target/teleop",
                                                  "env.InnerOver", over_bfbs)),
               std::invalid_argument);
}

// REQ-OPS-22, REQ-CONTRACT-28: cached dictionary page resends on ticks 100 and
// 200 verify as valid TLM3 FlatBuffers and match a fresh EncodeDictionaryPages
// call bit-for-bit (including stream_id, sequence_id, and timestamp_ns).
TEST(TelemetryTest, CachedDictionaryResendsMatchFreshEncodeBitForBit) {
  CollectingHarness<MultiPageSourceNode> harness{
      TelemetryToml({.subsystems = {Sub("budget", "//budget:node")}}), "budget",
      "//budget:node"};
  const Telemetry& telemetry = *harness.telemetry;
  const auto& collected = harness.collected;
  const PageBudget budget = MeasurePages(telemetry.dictionary());
  ASSERT_GE(budget.dictionary_pages, 2u);

  for (const std::uint64_t target_tick :
       {std::uint64_t{100}, std::uint64_t{200}}) {
    SCOPED_TRACE("tick " + std::to_string(target_tick));
    harness.run_until_ns(static_cast<std::int64_t>(target_tick * 10'000'000LL));
    const std::size_t before = collected.size();
    harness.run_until_ns(
        static_cast<std::int64_t>((target_tick + 1) * 10'000'000LL));
    ASSERT_EQ(collected.size() - before,
              budget.dictionary_pages + budget.value_pages);

    const Frame* first_frame = collected[before].get();
    ASSERT_NE(first_frame, nullptr);
    const PageHeader expected_header{
        .stream_id = telemetry.stream_id(),
        .sequence_id = target_tick,
        .timestamp_ns = first_frame->timestamp_ns(),
        .dictionary_id = telemetry.dictionary_id(),
        .channel_count =
            static_cast<std::uint32_t>(telemetry.dictionary().size())};
    ASSERT_GT(expected_header.timestamp_ns, 0u);

    std::vector<std::vector<std::byte>> fresh_pages;
    flatbuffers::FlatBufferBuilder builder{4096};
    EncodeDictionaryPages(builder, expected_header, telemetry.dictionary(),
                          [&](std::span<const std::uint8_t> page) {
                            const auto b = std::as_bytes(page);
                            fresh_pages.emplace_back(b.begin(), b.end());
                          });
    ASSERT_EQ(fresh_pages.size(), budget.dictionary_pages);

    for (std::size_t i = 0; i < budget.dictionary_pages; ++i) {
      const auto& actual = collected[before + i].bytes;
      flatbuffers::Verifier verifier{
          reinterpret_cast<const std::uint8_t*>(actual.data()), actual.size()};
      EXPECT_TRUE(Talos::Telemetry::VerifySizePrefixedFrameBuffer(verifier));
      EXPECT_EQ(actual, fresh_pages[i]) << "page " << i;
    }
  }
}

}  // namespace
}  // namespace talos::telemetry
