#include "talOS/telemetry/node.h"

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "geometry/geometry_generated.h"
#include "schema_test/shapes_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/node_test_support.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "talOS/telemetry/wire.h"

namespace talos::telemetry {
namespace {

using namespace std::chrono_literals;
using test_support::AlertsNode;
using test_support::DecodeChannels;
using test_support::DecodeRaw;
using test_support::DictionaryMap;
using test_support::EstimatorNode;
using test_support::HardwareNode;
using test_support::kAlertsConfig;
using test_support::LatestFrame;
using test_support::PiecesNode;
using test_support::ShapesNode;
using test_support::Sub;
using test_support::TelemetryToml;
using testing::ScopedTempDir;
using testing::Sim;
using testing::ThrowsContaining;

TEST(TelemetryTest, SchemaLessStateIsSilentlyExcluded) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node"),
                                    Sub("hw", "//hw:node", "m")}}));
  sim.add<HardwareNode>("hw");
  auto& shapes = sim.add<ShapesNode>("demo");

  ::testing::internal::CaptureStderr();
  auto& telemetry = sim.add<Telemetry>("telemetry");
  const std::string stderr_output = ::testing::internal::GetCapturedStderr();
  // Only the budget report; nothing about the excluded schema-less topic.
  EXPECT_EQ(stderr_output.find("hw/state"), std::string::npos) << stderr_output;
  EXPECT_NE(stderr_output.find("value page(s) per tick"), std::string::npos)
      << stderr_output;

  const auto dict = DictionaryMap(telemetry);
  EXPECT_TRUE(dict.contains("demo/state/position_m"));
  EXPECT_TRUE(dict.contains("demo/status/samples_m/0"));
  for (const auto& [name, channel] : dict) {
    EXPECT_NE(name, "hw/state");
    EXPECT_FALSE(name.starts_with("hw/state/") &&
                 !name.starts_with("hw/state/driver_station/"));
  }

  shapes.mixed_.send(schema_test::Mixed{true,
                                        4.5,
                                        schema_test::Level::TOP,
                                        1234,
                                        {schema_test::Mode::HIGH, 1.25f},
                                        0.8f});
  sim.step(20ms);
  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  EXPECT_DOUBLE_EQ(DecodeChannels(telemetry, frame).at("demo/state/position_m"),
                   4.5);
}

// REQ-DEV-43: only state and status topics become channels, so the game
// pieces' telemetry topic (its 2,560 fields would also overrun the channel
// cap) puts nothing in the feed or its recording.
TEST(TelemetryTest, TelemetryRoleTopicIsNotObserved) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node"),
                                    Sub("gateway", "//gateway:node")}}));
  sim.add<ShapesNode>("demo");
  sim.add<PiecesNode>("gateway");
  auto& telemetry = sim.add<Telemetry>("telemetry");
  const auto dict = DictionaryMap(telemetry);
  EXPECT_TRUE(dict.contains("demo/state/position_m"));
  for (const auto& [name, channel] : dict) {
    EXPECT_FALSE(name.starts_with("sim/")) << name;
  }
}

TEST(TelemetryTest, SchemaLessPoseTopicIsStillAnError) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.pose_topic = "/hw/state",
                     .subsystems = {Sub("hw", "//hw:node", "m")}}));
  sim.add<HardwareNode>("hw");
  EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
}

TEST(TelemetryTest, FlatteningAndUnits) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node", "m")}}));
  auto& shapes = sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);

  // Check nested struct and scalar field names and derived units
  struct ExpectedField {
    std::string_view name;
    std::string_view unit;
    bool has_labels = false;
  };
  for (const auto& f : std::initializer_list<ExpectedField>{
           {"demo/state/flag", ""},
           {"demo/state/position_m", "m"},
           {"demo/state/level", "", true},
           {"demo/state/sample_count", ""},
           {"demo/state/inner/mode", "", true},
           {"demo/state/inner/offset_m", "m"},
           {"demo/state/speed_frac", ""},
           {"demo/status/samples_m/0", "m"},
           {"demo/status/samples_m/1", "m"},
           {"demo/status/samples_m/2", "m"},
           {"demo/status/modes/0", ""},
           {"demo/status/inners/0/offset_m", "m"},
       }) {
    const std::string key{f.name};
    ASSERT_TRUE(dict.contains(key)) << key;
    EXPECT_EQ(dict.at(key)->unit, f.unit) << key;
    if (f.has_labels) {
      EXPECT_FALSE(dict.at(key)->labels.empty()) << key;
    }
  }
  ASSERT_TRUE(dict.contains("demo/status/modes/1"));
  ASSERT_TRUE(dict.contains("demo/status/inners/1/offset_m"));

  // Publish values and verify they are decoded into values array
  schema_test::Mixed mixed{true,
                           4.5,
                           schema_test::Level::TOP,
                           1234,
                           {schema_test::Mode::HIGH, 1.25f},
                           0.8f};
  shapes.mixed_.send(mixed);

  sim.step(20ms);

  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  const auto channels = DecodeChannels(telemetry, frame);

  EXPECT_DOUBLE_EQ(channels.at("demo/state/flag"), 1.0);
  EXPECT_DOUBLE_EQ(channels.at("demo/state/position_m"), 4.5);
  EXPECT_DOUBLE_EQ(channels.at("demo/state/level"),
                   static_cast<double>(schema_test::Level::TOP));
  EXPECT_DOUBLE_EQ(channels.at("demo/state/sample_count"), 1234.0);
  EXPECT_DOUBLE_EQ(channels.at("demo/state/inner/mode"),
                   static_cast<double>(schema_test::Mode::HIGH));
  EXPECT_NEAR(channels.at("demo/state/inner/offset_m"), 1.25, 1e-5);
  EXPECT_NEAR(channels.at("demo/state/speed_frac"), 0.8, 1e-5);
}

TEST(TelemetryTest, IncludeExcludeFiltering) {
  Sim sim = Sim::FromToml(TelemetryToml(
      {.subsystems = {Sub("demo", "//demo:node", "m")},
       .telemetry_keys =
           "include = [\"*/status\"]\nexclude = [\"*state*\"]\n"}));
  sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);

  // Status topics included
  EXPECT_TRUE(dict.contains("demo/status/samples_m/0"));
  // State topics excluded
  EXPECT_FALSE(dict.contains("demo/state/flag"));
  EXPECT_FALSE(dict.contains("demo/state/position_m"));
}

TEST(TelemetryTest, ChannelExcludePreservesOtherChannels) {
  const std::string config =
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node", "m")}});
  Sim baseline = Sim::FromToml(config);
  baseline.add<ShapesNode>("demo");
  const auto& original = baseline.add<Telemetry>("telemetry");
  auto expected = DictionaryMap(original);
  ASSERT_EQ(expected.erase("demo/state/sample_count"), 1u);

  for (const std::string pattern :
       {"demo/state/sample_count", "/demo/state/sample_count"}) {
    std::string filtered_config = config;
    filtered_config += "exclude = [\"";
    filtered_config += pattern;
    filtered_config += "\"]\n";
    Sim filtered = Sim::FromToml(filtered_config);
    auto& shapes = filtered.add<ShapesNode>("demo");
    const auto& telemetry = filtered.add<Telemetry>("telemetry");
    const auto actual = DictionaryMap(telemetry);
    ASSERT_EQ(actual.size(), expected.size());
    for (const auto& [name, definition] : expected) {
      EXPECT_TRUE(actual.contains(name)) << name;
    }
    EXPECT_FALSE(actual.contains("demo/state/sample_count"));

    shapes.mixed_.send(schema_test::Mixed{true,
                                          4.5,
                                          schema_test::Level::TOP,
                                          1234,
                                          {schema_test::Mode::HIGH, 1.25f},
                                          0.8f});
    filtered.step(20ms);
    const auto frame = LatestFrame(filtered, "/talos/telemetry");
    ASSERT_NE(frame, nullptr);
    const auto values = DecodeChannels(telemetry, frame);
    EXPECT_DOUBLE_EQ(values.at("demo/state/position_m"), 4.5);
    EXPECT_FALSE(values.contains("demo/state/sample_count"));
    filtered.step(200ms);
    shapes.arrays_.send(schema_test::Arrays{});
    filtered.step(20ms);
    const auto stale = LatestFrame(filtered, "/talos/telemetry");
    ASSERT_NE(stale, nullptr);
    EXPECT_FALSE(
        DecodeChannels(telemetry, stale).contains("demo/state/position_m"));
  }
}

// Absent means only that the topic was not published (or went stale); a NaN
// or infinite reading is a reading, and travels with its bits.
TEST(TelemetryTest, StaleIsAbsentWhileNaNAndInfinityAreReadings) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node", "m")},
                     .telemetry_keys = "stale_timeout_us = 50000\n"}));
  auto& shapes = sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  schema_test::Mixed mixed{true,
                           std::numeric_limits<double>::quiet_NaN(),
                           schema_test::Level::TOP,
                           1234,
                           {schema_test::Mode::HIGH, 1.25f},
                           -std::numeric_limits<float>::infinity()};
  shapes.mixed_.send(mixed);

  sim.step(20ms);
  const auto frame1 = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame1, nullptr);
  auto channels1 = DecodeChannels(telemetry, frame1);
  ASSERT_TRUE(channels1.contains("demo/state/position_m"));
  EXPECT_TRUE(std::isnan(channels1.at("demo/state/position_m")));
  ASSERT_TRUE(channels1.contains("demo/state/speed_frac"));
  EXPECT_EQ(channels1.at("demo/state/speed_frac"),
            -std::numeric_limits<double>::infinity());

  // Advance time past stale_timeout_us without new publications
  sim.step(100ms);
  // Send arrays message to trigger a frame while mixed is now stale
  schema_test::Arrays arrays{};
  shapes.arrays_.send(arrays);
  sim.step(20ms);

  const auto frame2 = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame2, nullptr);
  auto channels2 = DecodeChannels(telemetry, frame2);
  // demo/state went stale, so its channels are absent: not carried.
  EXPECT_FALSE(channels2.contains("demo/state/position_m"));
  EXPECT_TRUE(channels2.contains("demo/status/samples_m/0"));
}

// REQ-OPS-22: stale_timeout_us is how long a topic whose writer stopped is
// still carried. Zero or less makes every topic stale at once, so the node
// publishes nothing; past 500 ms a stopped writer's last value rides every
// keyframe as current (and past about 106 days the nanosecond conversion
// wraps negative). Construction refuses both sides, naming the key.
TEST(TelemetryTest, StaleTimeoutOutsideItsRangeIsRefusedNamingTheKey) {
  const auto make_sim = [](std::string_view value) {
    Sim sim = Sim::FromToml(TelemetryToml(
        {.subsystems = {Sub("demo", "//demo:node", "m")},
         .telemetry_keys = "stale_timeout_us = " + std::string{value} + "\n"}));
    sim.add<ShapesNode>("demo");
    return sim;
  };
  for (const std::string_view refused :
       {"0", "-1", "500001", "9223372036854775807"}) {
    SCOPED_TRACE(refused);
    Sim sim = make_sim(refused);
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); }, "stale_timeout_us"));
  }
  for (const std::string_view accepted : {"1", "500000"}) {
    SCOPED_TRACE(accepted);
    Sim sim = make_sim(accepted);
    EXPECT_NO_THROW(sim.add<Telemetry>("telemetry"));
  }
}

TEST(TelemetryTest, DriverStationDecoding) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("hw", "//hw:node", "m")}}));
  auto& hw = sim.add<HardwareNode>("hw");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);
  ASSERT_TRUE(dict.contains("hw/state/driver_station/connected"));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/enabled"));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/teleop"));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/autonomous"));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/alliance"));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/match_time_s"));
  EXPECT_EQ(dict.at("hw/state/driver_station/match_time_s")->unit, "s");
  EXPECT_EQ(dict.at("hw/state/driver_station/alliance")->labels,
            (std::vector<std::string>{"unknown", "red", "blue"}));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/match_type"));
  EXPECT_EQ(dict.at("hw/state/driver_station/match_type")->labels,
            (std::vector<std::string>{"none", "practice", "qualification",
                                      "elimination"}));
  ASSERT_TRUE(dict.contains("hw/state/driver_station/joysticks/0/connected"));
  EXPECT_EQ(dict.at("hw/state/driver_station/joysticks/0/connected")->kind,
            Talos::Telemetry::ChannelKind_Bool);
  ASSERT_TRUE(dict.contains("hw/state/driver_station/joysticks/0/buttons"));
  EXPECT_EQ(dict.at("hw/state/driver_station/joysticks/0/buttons")->kind,
            Talos::Telemetry::ChannelKind_UInt);
  ASSERT_TRUE(dict.contains("hw/state/driver_station/joysticks/0/axes/0"));
  EXPECT_EQ(dict.at("hw/state/driver_station/joysticks/0/axes/0")->kind,
            Talos::Telemetry::ChannelKind_Double);
  ASSERT_TRUE(dict.contains("hw/state/driver_station/joysticks/0/povs/0"));
  EXPECT_EQ(dict.at("hw/state/driver_station/joysticks/0/povs/0")->kind,
            Talos::Telemetry::ChannelKind_Int);
  ASSERT_TRUE(dict.contains("hw/state/driver_station/joysticks/5/povs/3"));

  driver_station::DriverStationData ds_data{};
  ds_data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                      driver_station::kTeleop;
  ds_data.fms.alliance = driver_station::Alliance::kRed;
  ds_data.fms.match_time_s = 75.5f;
  ds_data.fms.station = 3;
  ds_data.fms.match_type = driver_station::MatchType::kQualification;
  ds_data.fms.match_number = 412;
  ds_data.joysticks[0].connected = true;
  ds_data.joysticks[0].axis_count = 6;
  ds_data.joysticks[0].button_count = 10;
  ds_data.joysticks[0].pov_count = 1;
  ds_data.joysticks[0].buttons = 0x05u;
  ds_data.joysticks[0].axes[0] = -0.5f;
  ds_data.joysticks[0].axes[1] = 0.875f;
  ds_data.joysticks[0].axes[5] = 1.0f;
  ds_data.joysticks[0].povs[0] = -1;
  ds_data.joysticks[2].connected = true;
  ds_data.joysticks[2].axis_count = 2;
  ds_data.joysticks[2].button_count = 4;
  ds_data.joysticks[2].pov_count = 1;
  ds_data.joysticks[2].buttons = 0x10u;
  ds_data.joysticks[2].axes[0] = 0.25f;
  ds_data.joysticks[2].povs[0] = 270;

  hardware::Packet packet{};
  packet.size =
      static_cast<uint32_t>(driver_station::Encode(ds_data, packet.data));
  hw.ds_.send(packet);

  sim.step(20ms);

  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  const auto channels = DecodeChannels(telemetry, frame);

  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/connected"), 1.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/enabled"), 1.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/teleop"), 1.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/autonomous"), 0.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/alliance"), 1.0);
  EXPECT_NEAR(channels.at("hw/state/driver_station/match_time_s"), 75.5, 1e-3);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/station"), 3.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/match_type"), 2.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/match_number"), 412.0);

  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/connected"),
                   1.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/buttons"),
                   5.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/axes/0"),
                   -0.5);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/axes/1"),
                   0.875);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/axes/5"),
                   1.0);
  EXPECT_FALSE(channels.contains("hw/state/driver_station/joysticks/0/axes/6"));
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/0/povs/0"),
                   -1.0);
  EXPECT_FALSE(channels.contains("hw/state/driver_station/joysticks/0/povs/1"));

  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/1/connected"),
                   0.0);
  EXPECT_FALSE(
      channels.contains("hw/state/driver_station/joysticks/1/buttons"));
  EXPECT_FALSE(channels.contains("hw/state/driver_station/joysticks/1/axes/0"));

  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/2/connected"),
                   1.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/2/buttons"),
                   16.0);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/2/axes/0"),
                   0.25);
  EXPECT_DOUBLE_EQ(channels.at("hw/state/driver_station/joysticks/2/povs/0"),
                   270.0);

  // Disconnecting joystick 0 clears its connected flag and drops its axes.
  ds_data.joysticks[0] = {};
  packet.size =
      static_cast<uint32_t>(driver_station::Encode(ds_data, packet.data));
  hw.ds_.send(packet);
  sim.step(20ms);
  const auto disconnected_frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(disconnected_frame, nullptr);
  const auto disconnected_channels =
      DecodeChannels(telemetry, disconnected_frame);
  EXPECT_DOUBLE_EQ(
      disconnected_channels.at("hw/state/driver_station/joysticks/0/connected"),
      0.0);
  EXPECT_FALSE(disconnected_channels.contains(
      "hw/state/driver_station/joysticks/0/axes/0"));
  EXPECT_FALSE(disconnected_channels.contains(
      "hw/state/driver_station/joysticks/0/buttons"));
}

TEST(TelemetryTest, EnumLabelsExtraction) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.subsystems = {Sub("demo", "//demo:node", "m")}}));
  sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);
  ASSERT_TRUE(dict.contains("demo/state/inner/mode"));
  const auto& mode_labels = dict.at("demo/state/inner/mode")->labels;
  ASSERT_GE(mode_labels.size(), 5u);
  EXPECT_EQ(mode_labels[0], "OFF");
  EXPECT_EQ(mode_labels[3], "LOW");
  EXPECT_EQ(mode_labels[4], "HIGH");
}

// Integer fields travel as their exact value, not through a double: 2^53 + 1
// has no double representation.
TEST(TelemetryTest, IntegerAbove2To53TravelsExactly) {
  Sim sim = Sim::FromToml(TelemetryToml(
      {.subsystems = {Sub("pose_estimator", "//estimator:node", "m")}}));
  auto& estimator = sim.add<EstimatorNode>("pose_estimator");
  const auto& telemetry = sim.add<Telemetry>("telemetry");
  const auto dict = DictionaryMap(telemetry);
  ASSERT_EQ(dict.at("pose_estimator/state/sample_time_ns")->kind,
            Talos::Telemetry::ChannelKind_UInt);
  ASSERT_EQ(dict.at("pose_estimator/state/valid")->kind,
            Talos::Telemetry::ChannelKind_Bool);

  constexpr std::uint64_t kExact = (std::uint64_t{1} << 53) + 1;
  ASSERT_NE(static_cast<std::uint64_t>(static_cast<double>(kExact)), kExact);
  estimator.pose_.send(::geometry::PoseEstimate{
      kExact, ::geometry::Pose2d{1.0, 2.0, 0.5},
      ::geometry::Twist2d{0.0, 0.0, 0.0}, true, true, 0, 0});
  sim.step(20ms);
  const auto raw =
      DecodeRaw(telemetry, LatestFrame(sim, "/talos/telemetry").get());
  EXPECT_EQ(raw.at("pose_estimator/state/sample_time_ns"), kExact);
}

// Observer matrix (//tools:check_node_matrix): the node observes every state
// and status topic; an input's "validity" is its channels' presence.

// REQ-OPS-37, REQ-OPS-38: each alert field's channel carries its level in
// the dictionary (other fields none), a labelled integer channel carries
// another subsystem's string array as its labels, and every value is carried
// each tick, so a viewer names both without parsing a name or reading TOML.
TEST(TelemetryMatrix, PublishesFromALiveInput) {
  Sim sim = Sim::FromToml(std::string{kAlertsConfig});
  auto& shooter = sim.add<AlertsNode>("shooter");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);
  using Talos::Telemetry::AlertLevel;
  for (const auto& [name, level] :
       std::initializer_list<std::pair<std::string_view, AlertLevel>>{
           {"shooter/status/alert_error_link_lost",
            Talos::Telemetry::AlertLevel_Error},
           {"shooter/status/alert_warning_hot",
            Talos::Telemetry::AlertLevel_Warning},
           {"shooter/status/alert_info_homed",
            Talos::Telemetry::AlertLevel_Info},
           {"shooter/status/routine_index", Talos::Telemetry::AlertLevel_None},
           {"shooter/status/supply_v", Talos::Telemetry::AlertLevel_None},
       }) {
    ASSERT_TRUE(dict.contains(std::string{name})) << name;
    EXPECT_EQ(static_cast<int>(dict.at(std::string{name})->alert),
              static_cast<int>(level))
        << name;
  }

  EXPECT_EQ(dict.at("shooter/status/routine_index")->labels,
            (std::vector<std::string>{"preload", "none", "taxi"}));

  shooter.status_.send(schema_test::Alerts{true, false, true, 2, 12.5});
  sim.step(20ms);
  const auto raw =
      DecodeRaw(telemetry, LatestFrame(sim, "/talos/telemetry").get());
  EXPECT_EQ(raw.at("shooter/status/alert_error_link_lost"), 1u);
  EXPECT_EQ(raw.at("shooter/status/alert_warning_hot"), 0u);
  EXPECT_EQ(raw.at("shooter/status/alert_info_homed"), 1u);
  EXPECT_EQ(raw.at("shooter/status/routine_index"), 2u);
}

// Test node publishing the alert-shaped schema on its `state` topic.
class StateAlertsNode {
 public:
  explicit StateAlertsNode(talos::Node& node)
      : state_{node.publish<schema_test::Alerts>("/arm/state")} {}

  talos::Publisher<schema_test::Alerts> state_;
};

// REQ-OPS-37, REQ-CONTRACT-33: an alert is a `status` topic's field, as
// session_report reads it; an alert-shaped bool on another role is a plain
// bool, so the dashboard's alert feed (and its budget count) and the
// post-match report agree on which channels are alerts.
TEST(TelemetryMatrix, TagsAlertsOnlyOnStatusTopics) {
  std::string config{kAlertsConfig};
  config += R"(
[subsystems.arm]
node = "//arm:node"
)";
  Sim sim = Sim::FromToml(config);
  sim.add<AlertsNode>("shooter");
  sim.add<StateAlertsNode>("arm");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);
  ASSERT_TRUE(dict.contains("arm/state/alert_warning_hot"));
  EXPECT_EQ(static_cast<int>(dict.at("arm/state/alert_warning_hot")->alert),
            static_cast<int>(Talos::Telemetry::AlertLevel_None));
  EXPECT_EQ(
      static_cast<int>(dict.at("shooter/status/alert_warning_hot")->alert),
      static_cast<int>(Talos::Telemetry::AlertLevel_Warning));
  // What the `alerts` widget adds to the feed mask and its budget.
  std::size_t alerts = 0;
  for (const auto& [name, info] : dict) {
    if (info->alert != Talos::Telemetry::AlertLevel_None) ++alerts;
  }
  EXPECT_EQ(alerts, 3u);
}

// The channels a dashboard layout names, each from one of its key shapes.
struct LayoutChannels {
  std::string routine = "shooter/status/routine_index";
  std::string phase = "shooter/status/supply_v";  // optional key
  std::string pose = "pose_estimator/state/pose";
  std::string localized = "pose_estimator/state/localized";  // optional key
  std::string series = "pose_estimator/state/localized";     // channels[1]
  std::string item = "shooter/status/alert_error_link_lost";
};

std::string DashboardLayoutText(const LayoutChannels& c) {
  return R"([[widgets]]
kind = "match"
at = [0, 0, 4, 2]
[[widgets]]
kind = "routine"
at = [4, 0, 3, 2]
channel = ")" +
         c.routine + R"("
phase = ")" +
         c.phase +
         R"("
[[widgets]]
kind = "field"
at = [7, 0, 5, 4]
pose = ")" +
         c.pose +
         R"("
valid = "pose_estimator/state/valid"
localized = ")" +
         c.localized +
         R"("
[[widgets]]
kind = "graph"
at = [0, 2, 4, 2]
channels = ["shooter/status/supply_v", ")" +
         c.series + R"("]
[[widgets]]
kind = "checks"
at = [0, 4, 4, 2]
items = [{ label = "Link", channel = ")" +
         c.item + R"(", equals = false }]
[[widgets]]
kind = "alerts"
at = [4, 2, 3, 2]
)";
}

// Publishes `/signed_int/state` with one signed 32-bit integer field
// `mode_index` (ChannelKind_Int, unlabelled) for REQ-OPS-38 label tests.
class SignedIntNode {
 public:
  explicit SignedIntNode(talos::Node& node) {
    flatbuffers::FlatBufferBuilder fbb;
    const auto type =
        reflection::CreateType(fbb, reflection::BaseType::Int,
                               reflection::BaseType::None, -1, 0, 4, 0);
    std::vector<flatbuffers::Offset<reflection::Field>> fields{
        reflection::CreateFieldDirect(fbb, "mode_index", type, 0, 0)};
    std::vector<flatbuffers::Offset<reflection::Object>> objects{
        reflection::CreateObjectDirect(fbb, "signed_int.State", &fields,
                                       /*is_struct=*/true, /*minalign=*/4,
                                       /*bytesize=*/4)};
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    schema_.assign(reinterpret_cast<const char*>(fbb.GetBufferPointer()),
                   fbb.GetSize());
    talos::detail::NodeAccess::add_publisher(
        node, "/signed_int/state", sizeof(std::int32_t), alignof(std::int32_t),
        talos::schema::Identity{"signed_int.State", 7777, schema_});
  }

 private:
  std::string schema_;
};

// REQ-OPS-38: a [[subsystem.labels]] entry that cannot label an integer
// channel with a string array refuses construction, naming its key, rather
// than leaving a routine shown as a bare number.
// REQ-OPS-39, REQ-OPS-35: so does a dashboard layout ([studio] dashboard)
// the drive feed could not fill, naming the file and the key: a channel
// absent from this dictionary, whichever key named it (optional keys
// too), and a feed over its budget once the dictionary's alert channels,
// which an `alerts` widget adds, are counted.
TEST(TelemetryMatrix, BadParameterFailsConstruction) {
  std::string many = "[";
  for (std::size_t i = 0; i <= telemetry_wire::kMaxEnumLabels; ++i) {
    many += (i == 0 ? "\"r" : ", \"r") + std::to_string(i) + "\"";
  }
  many += "]";
  const std::string max_label_str(telemetry_wire::kMaxDictionaryStringBytes,
                                  'a');
  const std::string overlong_label_str(
      telemetry_wire::kMaxDictionaryStringBytes + 1, 'a');

  // A 256-byte label is accepted at Telemetry construction.
  {
    Sim sim = Sim::FromToml(TelemetryToml(
        {.subsystems = {Sub("shooter", "//shooter:node", "m"),
                        Sub("autonomous", "//autonomous:node", "",
                            "exact_len = [\"" + max_label_str + "\"]\n")},
         .trailing = "[[subsystems.telemetry.labels]]\n"
                     "channel = \"shooter/status/routine_index\"\n"
                     "from = \"autonomous.exact_len\"\n"}));
    sim.add<AlertsNode>("shooter");
    const auto& telemetry = sim.add<Telemetry>("telemetry");
    const auto dict = DictionaryMap(telemetry);
    ASSERT_TRUE(dict.contains("shooter/status/routine_index"));
    EXPECT_EQ(dict.at("shooter/status/routine_index")->labels,
              (std::vector<std::string>{max_label_str}));
  }
  // ApplyLabelSpecs accepts a signed integer (ChannelKind_Int) channel, not
  // only unsigned integers.
  {
    Sim sim = Sim::FromToml(TelemetryToml(
        {.subsystems = {Sub("signed_int", "//signed_int:node"),
                        Sub("autonomous", "//autonomous:node", "",
                            "routines = [\"preload\", \"none\", \"taxi\"]\n")},
         .trailing = "[[subsystems.telemetry.labels]]\n"
                     "channel = \"signed_int/state/mode_index\"\n"
                     "from = \"autonomous.routines\"\n"}));
    sim.add<SignedIntNode>("signed_int");
    const auto& telemetry = sim.add<Telemetry>("telemetry");
    const auto dict = DictionaryMap(telemetry);
    ASSERT_TRUE(dict.contains("signed_int/state/mode_index"));
    EXPECT_EQ(dict.at("signed_int/state/mode_index")->kind,
              Talos::Telemetry::ChannelKind_Int);
    EXPECT_EQ(dict.at("signed_int/state/mode_index")->labels,
              (std::vector<std::string>{"preload", "none", "taxi"}));
  }
  // Non-array `labels` and non-table elements inside `labels` are refused
  // naming `labels` and `labels[0]`.
  struct RawLabelsCase {
    const char* what;
    const char* body;
    const char* key;
  };
  for (const RawLabelsCase& c : {
           RawLabelsCase{"non-array labels", "labels = \"bad\"\n", "labels"},
           RawLabelsCase{"non-table labels element", "labels = [\"bad\"]\n",
                         "labels[0]"},
       }) {
    SCOPED_TRACE(c.what);
    Sim sim = Sim::FromToml(TelemetryToml({.telemetry_keys = c.body}));
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); }, c.key));
  }
  // An .fbs enum channel already carries labels from reflection and must be
  // refused with "already has labels", not overwritten.
  {
    Sim sim = Sim::FromToml(TelemetryToml(
        {.subsystems = {Sub("demo", "//demo:node"),
                        Sub("autonomous", "//autonomous:node", "",
                            "routines = [\"preload\", \"none\", \"taxi\"]\n")},
         .trailing = "[[subsystems.telemetry.labels]]\n"
                     "channel = \"demo/state/inner/mode\"\n"
                     "from = \"autonomous.routines\"\n"}));
    sim.add<ShapesNode>("demo");
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); },
        {"labels[0].channel", "already has labels"}));
  }

  struct Case {
    const char* what;
    std::string labels;  // the [[subsystems.telemetry.labels]] body
    const char* key;     // the key the error names
  };
  const auto entry = [](std::string_view channel, std::string_view from) {
    return "channel = \"" + std::string{channel} + "\"\nfrom = \"" +
           std::string{from} + "\"\n";
  };
  const std::string kIndex = "shooter/status/routine_index";
  const std::string kAutoParams =
      "routines = [\"preload\", \"none\", \"taxi\"]\n"
      "empty = []\n"
      "mixed = [\"a\", 1]\n"
      "overlong = [\"" +
      overlong_label_str +
      "\"]\n"
      "speeds = [1.0, 2.0]\n"
      "name_text = \"preload\"\n"
      "many = " +
      many + "\n";
  for (const auto& [what, labels, key] : std::vector<Case>{
           {"unknown channel",
            entry("shooter/status/nope", "autonomous.routines"),
            "labels[0].channel"},
           {"double channel",
            entry("shooter/status/supply_v", "autonomous.routines"),
            "labels[0].channel"},
           {"bool channel",
            entry("shooter/status/alert_warning_hot", "autonomous.routines"),
            "labels[0].channel"},
           {"missing subsystem", entry(kIndex, "ghost.routines"),
            "labels[0].from"},
           {"missing key", entry(kIndex, "autonomous.missing"),
            "labels[0].from"},
           {"empty array", entry(kIndex, "autonomous.empty"), "labels[0].from"},
           {"mixed string and int array", entry(kIndex, "autonomous.mixed"),
            "labels[0].from"},
           {"257-byte label", entry(kIndex, "autonomous.overlong"),
            "labels[0].from"},
           {"number array", entry(kIndex, "autonomous.speeds"),
            "labels[0].from"},
           {"not an array", entry(kIndex, "autonomous.name_text"),
            "labels[0].from"},
           {"no key", entry(kIndex, "autonomous"), "labels[0].from"},
           {"too many labels", entry(kIndex, "autonomous.many"),
            "labels[0].from"},
           {"missing from", "channel = \"" + kIndex + "\"\n", "labels[0].from"},
           {"missing channel", "from = \"autonomous.routines\"\n",
            "labels[0].channel"},
           {"empty entry", "", "labels[0].channel"},
           {"unknown key",
            entry(kIndex, "autonomous.routines") + "typo = \"x\"\n",
            "labels[0].typo"},
           {"non-string channel",
            "channel = 7\nfrom = \"autonomous.routines\"\n",
            "labels[0].channel"},
           {"duplicate labelled channel",
            entry(kIndex, "autonomous.routines") +
                "[[subsystems.telemetry.labels]]\n" +
                entry(kIndex, "autonomous.routines"),
            "labels[1].channel"},
       }) {
    SCOPED_TRACE(what);
    Sim sim = Sim::FromToml(TelemetryToml(
        {.subsystems = {Sub("shooter", "//shooter:node", "m"),
                        Sub("autonomous", "//autonomous:node", "",
                            kAutoParams)},
         .trailing = "[[subsystems.telemetry.labels]]\n" + labels}));
    sim.add<AlertsNode>("shooter");
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); }, key));
  }

  ScopedTempDir tmp;
  const std::string file = tmp.file("dashboard.toml").string();
  // Writes `layout` to `file` and constructs every node of a config that
  // names it, with `telemetry` added to [subsystems.telemetry].
  const auto construct = [&tmp, &file](const std::string& layout,
                                       const std::string& telemetry) {
    tmp.write("dashboard.toml", layout);
    Sim sim = Sim::FromToml(TelemetryToml(
        {.dashboard = file,
         .subsystems = {Sub("shooter", "//shooter:node", "m"),
                        Sub("hw", "//hw:node"),
                        Sub("pose_estimator", "//pose_estimator:node")},
         .telemetry_keys = telemetry}));
    sim.add<AlertsNode>("shooter");
    sim.add<HardwareNode>("hw");
    sim.add<EstimatorNode>("pose_estimator");
    sim.add<Telemetry>("telemetry");
  };
  // Every key shape naming a channel the dictionary holds constructs.
  EXPECT_NO_THROW(construct(DashboardLayoutText({}), ""));

  struct LayoutCase {
    const char* what;
    std::string layout;
    std::string telemetry;  // keys of [subsystems.telemetry]
    const char* key;        // the key the error names
  };
  const auto with = [](auto change) {
    LayoutChannels channels;
    change(channels);
    return DashboardLayoutText(channels);
  };
  // One number channel at 10 Hz fits 12,532 B/s exactly (dashboard_layout
  // test); the three alert channels an `alerts` widget adds do not.
  const std::string over_budget = R"([dashboard]
update_hz = 10
budget_bytes_per_s = 12532
[[widgets]]
kind = "number"
at = [0, 0, 1, 1]
channel = "shooter/status/supply_v"
[[widgets]]
kind = "alerts"
at = [1, 0, 1, 1]
)";
  for (const auto& [what, layout, telemetry, key] : std::vector<LayoutCase>{
           {"absent channel",
            with([](auto& c) { c.routine = "shooter/status/nope"; }), "",
            "widgets[1].channel"},
           {"absent optional channel",
            with([](auto& c) { c.phase = "autonomous/state/phase"; }), "",
            "widgets[1].phase"},
           {"absent pose fields",
            with([](auto& c) { c.pose = "pose_estimator/state/nope"; }), "",
            "widgets[2].pose"},
           {"absent field localized channel",
            with([](auto& c) { c.localized = "pose_estimator/state/nope"; }),
            "", "widgets[2].localized"},
           {"absent graph series",
            with([](auto& c) { c.series = "shooter/status/nope"; }), "",
            "widgets[3].channels[1]"},
           {"absent check channel",
            with([](auto& c) { c.item = "shooter/status/nope"; }), "",
            "widgets[4].items[0].channel"},
           {"excluded fixed channel", DashboardLayoutText({}),
            "exclude = [\"hw/state/driver_station/alliance\"]\n",
            "widgets[0].kind"},
           {"absent power fixed channels",
            "[[widgets]]\nkind = \"power\"\nat = [0, 0, 2, 1]\n", "",
            "widgets[0].kind"},
           {"over budget with alert channels", over_budget, "",
            "[dashboard].budget_bytes_per_s"},
       }) {
    SCOPED_TRACE(what);
    EXPECT_TRUE(ThrowsContaining<DashboardLayoutError>(
        [&] { construct(layout, telemetry); }, {file, key}));
  }
}

// Test node: the hardware bridge's /hw/status with an alert of each level
// (schema_test.Alerts), so the dictionary holds
// hw/status/alert_error_link_lost as a graph with the bridge does.
class HardwareStatusNode {
 public:
  explicit HardwareStatusNode(talos::Node& node)
      : status_{node.publish<schema_test::Alerts>("/hw/status")} {}

  talos::Publisher<schema_test::Alerts> status_;
};

// REQ-OPS-35, REQ-OPS-36: the drive feed carries the RoboRIO link's alert
// channel whatever the layout's widgets, so construction counts it in the
// worst case once the dictionary holds it, and once only beside an `alerts`
// widget; a graph without /hw/status adds nothing.
TEST(TelemetryMatrix, DriveFeedBudgetCountsTheRoboRioLinkChannel) {
  ScopedTempDir tmp;
  const std::string file = tmp.file("link_dashboard.toml").string();
  const auto construct = [&tmp, &file](std::uint32_t budget, bool alerts_widget,
                                       bool hardware_status) {
    tmp.write("link_dashboard.toml",
              "[dashboard]\nupdate_hz = 10\nbudget_bytes_per_s = " +
                  std::to_string(budget) +
                  "\n[[widgets]]\nkind = \"number\"\nat = [0, 0, 1, 1]\n"
                  "channel = \"shooter/status/supply_v\"\n" +
                  std::string{alerts_widget ? "[[widgets]]\nkind = \"alerts\"\n"
                                              "at = [1, 0, 1, 1]\n"
                                            : ""});
    Sim sim = Sim::FromToml(
        TelemetryToml({.dashboard = file,
                       .subsystems = {Sub("shooter", "//shooter:node"),
                                      Sub("hw", "//hw:node")}}));
    sim.add<AlertsNode>("shooter");
    if (hardware_status) sim.add<HardwareStatusNode>("hw");
    sim.add<Telemetry>("telemetry");
  };
  // update_hz 10: 10 x (12 x channels + 210) + 10,312 B/s, so one channel
  // needs 12,532, two 12,652 and seven (the number, the shooter's three
  // alerts and /hw/status's three) 13,252.
  struct Case {
    const char* what;
    std::uint32_t budget;
    bool alerts_widget;
    bool hardware_status;
    bool constructs;
  };
  for (const Case& c : {
           Case{"no /hw/status: the named channel only", 12532, false, false,
                true},
           Case{"the link channel counts", 12532, false, true, false},
           Case{"the link channel fits", 12652, false, true, true},
           Case{"beside an alerts widget, counted once", 13252, true, true,
                true},
       }) {
    SCOPED_TRACE(c.what);
    if (c.constructs) {
      EXPECT_NO_THROW(construct(c.budget, c.alerts_widget, c.hardware_status));
    } else {
      EXPECT_TRUE(ThrowsContaining<DashboardLayoutError>(
          [&] { construct(c.budget, c.alerts_widget, c.hardware_status); },
          "[dashboard].budget_bytes_per_s"));
    }
  }
}

// REQ-OPS-37: an alert whose topic went stale is absent, neither a frozen
// "active" nor a "clear", while the node keeps publishing its other inputs.
TEST(TelemetryMatrix, StaleInputClearsValidity) {
  Sim sim = Sim::FromToml(std::string{kAlertsConfig});
  auto& shooter = sim.add<AlertsNode>("shooter");
  auto& shapes = sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  shooter.status_.send(schema_test::Alerts{true, true, false, 0, 12.0});
  shapes.arrays_.send(schema_test::Arrays{});
  sim.step(20ms);
  auto raw = DecodeRaw(telemetry, LatestFrame(sim, "/talos/telemetry").get());
  ASSERT_EQ(raw.at("shooter/status/alert_error_link_lost"), 1u);
  ASSERT_EQ(raw.at("shooter/status/alert_info_homed"), 0u);

  // Past stale_timeout_us (50 ms) with the demo topic still fresh.
  for (int i = 0; i < 8; ++i) {
    shapes.arrays_.send(schema_test::Arrays{});
    sim.step(10ms);
  }
  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  ASSERT_TRUE(frame->keyframe());
  raw = DecodeRaw(telemetry, frame.get());
  EXPECT_TRUE(raw.contains("demo/status/samples_m/0"));
  for (const auto* name : {"shooter/status/alert_error_link_lost",
                           "shooter/status/alert_warning_hot",
                           "shooter/status/alert_info_homed"}) {
    EXPECT_FALSE(raw.contains(name)) << name;
  }
}

// Sources whose every topic changes on each of their ticks: nested structs,
// arrays and enums, a pose, a Driver Station packet, and enough topics that
// one telemetry tick takes several value pages.
class LiveSources {
 public:
  static constexpr int kPagingTopics = 300;

  explicit LiveSources(talos::Node& node)
      : node_{node},
        mixed_{node.publish<schema_test::Mixed>("/demo/state")},
        arrays_{node.publish<schema_test::Arrays>("/demo/status")},
        alerts_{node.publish<schema_test::Alerts>("/demo/status/alerts")},
        pose_{node.publish<::geometry::PoseEstimate>("/pose_estimator/state")},
        driver_station_{
            node.publish<hardware::Packet>("/hw/state/driver_station")} {
    for (int i = 0; i < kPagingTopics; ++i) {
      paging_.push_back(
          node.publish<schema_test::Inner>("/demo/state/" + std::to_string(i)));
    }
  }

  void update() {
    const auto tick = static_cast<double>(node_.tick());
    mixed_.send(schema_test::Mixed{
        node_.tick() % 2 == 0, tick, schema_test::Level::TOP,
        static_cast<std::uint32_t>(node_.tick()),
        schema_test::Inner{schema_test::Mode::HIGH, static_cast<float>(tick)},
        0.5f});
    arrays_.send(schema_test::Arrays{});
    const bool odd = node_.tick() % 2 != 0;
    alerts_.send(schema_test::Alerts{
        odd, !odd, odd, static_cast<std::uint8_t>(node_.tick()), tick});
    pose_.send(::geometry::PoseEstimate{0, ::geometry::Pose2d{tick, 1.0, 0.5},
                                        ::geometry::Twist2d{0.0, 0.0, 0.0},
                                        true, true, 0, 0});
    driver_station::DriverStationData data{};
    data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                     driver_station::kTeleop;
    data.fms.match_time_s = static_cast<float>(tick);
    data.joysticks[0].connected = true;
    data.joysticks[0].axis_count = 6;
    data.joysticks[0].button_count = 10;
    data.joysticks[0].pov_count = 1;
    data.joysticks[0].buttons = static_cast<std::uint32_t>(node_.tick());
    data.joysticks[0].axes[0] = odd ? 0.5f : -0.5f;
    data.joysticks[0].povs[0] = odd ? std::int16_t{90} : std::int16_t{-1};
    hardware::Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
    driver_station_.send(packet);
    for (auto& publisher : paging_) {
      publisher.send(
          schema_test::Inner{schema_test::Mode::LOW, static_cast<float>(tick)});
    }
  }

 private:
  talos::Node& node_;
  talos::Publisher<schema_test::Mixed> mixed_;
  talos::Publisher<schema_test::Arrays> arrays_;
  talos::Publisher<schema_test::Alerts> alerts_;
  talos::Publisher<::geometry::PoseEstimate> pose_;
  talos::Publisher<hardware::Packet> driver_station_;
  std::vector<talos::Publisher<schema_test::Inner>> paging_;
};

// REQ-RT-06: with every source changing each tick (alerts toggling among
// them), the producer's reads, value pages and its dictionary resend (every
// 100th tick, alert levels and configured labels included) allocate nothing.
TEST(TelemetryMatrix, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Sim sim = Sim::FromToml(TelemetryToml(
      {.pose_topic = "/pose_estimator/state",
       .subsystems = {Sub("demo", "//demo:node", "m"),
                      Sub("autonomous", "//autonomous:node", "",
                          "routines = [\"preload\", \"none\", \"taxi\"]\n")},
       .trailing = "[[subsystems.telemetry.labels]]\n"
                   "channel = \"demo/status/alerts/routine_index\"\n"
                   "from = \"autonomous.routines\"\n"}));
  sim.add<LiveSources>("demo");
  const auto& telemetry = sim.add<Telemetry>("telemetry");
  ASSERT_GE(MeasurePages(telemetry.dictionary()).value_pages, 2u);
  ASSERT_EQ(DictionaryMap(telemetry)
                .at("demo/status/alerts/routine_index")
                ->labels.size(),
            3u);
  // Warm up through the dictionary resend at sequence 100: the first send,
  // at sequence 0, omits the zero sequence field, so its pages are smaller.
  sim.step(1030ms);
  const auto before = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(before, nullptr);
  const std::uint64_t first_sequence = before->sequence_id();

  talos::testing::AllocationProbe probe;
  probe.start();
  // Past the next dictionary resend, at sequence 200.
  sim.step(1100ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();

  const auto after = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(after, nullptr);
  EXPECT_GE(after->sequence_id(), first_sequence + 105);
  EXPECT_GE(after->page_count(), 2u);
}

// The viewer stream outlives its viewers: a reader that registered and then
// stopped reading (a stalled Studio bridge) is lapped, not obeyed. Under
// drop_newest the writer refused every frame past the ring, for every reader.
// testing::Sim keeps byte topics in memory without a ring, so the topic is
// exercised on RTMS directly, as Node::publish_bytes opens it without
// drop_newest.
TEST(TelemetryTopic, AStoppedReaderDoesNotStopPublication) {
  ASSERT_FALSE(kTopicOptions.drop_newest);
  const std::string topic = "/test/telemetry/p" + std::to_string(::getpid());
  RTMSQueue writer{topic,
                   telemetry_wire::slot_bytes,
                   kMessageAlignment,
                   schema::Bytes(),
                   kTopicOptions.slots,
                   {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                    .read_mode = ReadMode::SEQUENCE,
                    .publisher = true}};
  RTMSQueue stalled{topic,
                    telemetry_wire::slot_bytes,
                    kMessageAlignment,
                    schema::Bytes(),
                    telemetry_wire::slot_count,
                    {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                     .read_mode = ReadMode::SEQUENCE}};
  const auto reader = stalled.register_reader();
  ASSERT_TRUE(reader.has_value());

  const std::uint64_t frames = 3 * telemetry_wire::slot_count;
  std::vector<std::byte> frame(64, std::byte{1});
  for (std::uint64_t i = 0; i < frames; ++i) {
    EXPECT_EQ(writer.write(frame).result, WriteResult::SUCCESS) << i;
  }

  // Resuming, the reader gets the oldest intact frame and the count it missed.
  std::vector<std::byte> slot(telemetry_wire::slot_bytes);
  MessageInfo info{};
  ASSERT_EQ(stalled.read_next(*reader, slot, info), ReadResult::OK);
  EXPECT_EQ(info.dropped, frames - (telemetry_wire::slot_count - 1));
  stalled.release_reader(*reader);
}

// REQ-OPS-38, REQ-CONTRACT-10: an explicit empty `labels = []` in
// `[subsystems.telemetry]` constructs cleanly and records a read of `"labels"`
// so `LintParameterKeys` never flags it as unread.
TEST(TelemetryTest, EmptyLabelsArrayRecordsParamRead) {
  ScopedTempDir tmp;
  const std::string config_path =
      tmp.write("robot.toml",
                TelemetryToml({.telemetry_keys = "labels = []\n"}))
          .string();
  const auto config = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfig(config_path));
  event::SimulationEnvironment env;
  event::SimulatedEventLoop<> loop{env};
  talos::detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
  auto node = talos::detail::NodeAccess::create(talos::detail::NodeSetup{
      .name = "telemetry",
      .config_path = config_path,
      .config = config,
      .loop = &port,
  });
  Telemetry telemetry{*node};
  const auto desc = talos::detail::DescribeNode(
      *node, "//talOS/telemetry:node", loop.manifest(),
      introspect::LoopSourceFlags(loop));
  ASSERT_TRUE(desc.params.has_value());
  bool saw_labels = false;
  for (const auto& read : *desc.params) {
    if (read.subsystem == "telemetry" && read.key == "labels") {
      saw_labels = true;
    }
  }
  EXPECT_TRUE(saw_labels);
}

// REQ-OPS-37, REQ-CONTRACT-33: FlattenTopic tags alert levels identically on
// `status` topics with or without a leading `/`, and leaves alert-shaped bools
// as AlertLevel_None on non-`status` topics.
TEST(TelemetryTest, FlattenTopicTagsAlertsOnSlashlessStatusTopic) {
  const schema::Identity alerts = schema::Of<schema_test::Alerts>();
  const std::vector<Channel> slashed =
      FlattenTopic("/shooter/status", alerts.name, alerts.bfbs);
  const std::vector<Channel> slashless =
      FlattenTopic("shooter/status", alerts.name, alerts.bfbs);
  ASSERT_EQ(slashless.size(), slashed.size());
  for (std::size_t i = 0; i < slashed.size(); ++i) {
    EXPECT_EQ(slashless[i].name, slashed[i].name);
    EXPECT_EQ(static_cast<int>(slashless[i].alert),
              static_cast<int>(slashed[i].alert))
        << slashless[i].name;
  }
  auto level_of = [](const std::vector<Channel>& channels,
                     std::string_view name) {
    for (const auto& ch : channels) {
      if (ch.name == name) return ch.alert;
    }
    return Talos::Telemetry::AlertLevel_None;
  };
  EXPECT_EQ(level_of(slashless, "shooter/status/alert_error_link_lost"),
            Talos::Telemetry::AlertLevel_Error);
  EXPECT_EQ(level_of(slashless, "shooter/status/alert_warning_hot"),
            Talos::Telemetry::AlertLevel_Warning);
  EXPECT_EQ(level_of(slashless, "shooter/status/alert_info_homed"),
            Talos::Telemetry::AlertLevel_Info);

  const std::vector<Channel> non_status =
      FlattenTopic("shooter/state", alerts.name, alerts.bfbs);
  for (const auto& ch : non_status) {
    EXPECT_EQ(ch.alert, Talos::Telemetry::AlertLevel_None) << ch.name;
  }
}

}  // namespace
}  // namespace talos::telemetry
