// The naming grammar (talOS/NAMING.md), hardware-config lint, and alert-field
// reflection tests. The rejected names include the ones that shipped in this
// repo once, so no edit to the rules can quietly re-admit them. Graph lint
// tests live in names_lint_test.cc and names_policy_test.cc; the real robot's
// graph is checked by the launcher against its binaries (launcher_test).

#include "talOS/introspection/names.h"

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "flatbuffers/reflection.h"
#include "gtest/gtest.h"
#include "schema_test/shapes_generated.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/hardware_lint.h"
#include "talOS/introspection/names_test_support.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos::introspect::naming {
namespace {

using names_test::Describe;
using names_test::Find;

static_assert(std::string_view{hardware::kRequestTopicPrefix} ==
                  kRequestTopicPrefix,
              "naming::kRequestTopicPrefix must match "
              "hardware::kRequestTopicPrefix");
static_assert(std::string_view{hardware::kDriverStationTopic} ==
                  kDriverStationTopic,
              "naming::kDriverStationTopic must match "
              "hardware::kDriverStationTopic");
static_assert(
    std::string_view{kDriverStationTopic} == "/hw/state/driver_station",
    "naming::kDriverStationTopic must spell /hw/state/driver_station");
static_assert(kMaxTopicReaders == MAX_READERS,
              "naming::kMaxTopicReaders must match rtms MAX_READERS");

TEST(TopicName, AcceptsAndRejectsPerTheNamingRules) {
  // 31 bytes is the transport's limit; 24 the segment limit.
  const std::string longest = "/drivetrain/state/" + std::string(13, 'x');
  ASSERT_EQ(longest.size(), 31u);
  const std::string longest_segment = "/" + std::string(24, 'a') + "/state";

  for (const std::string& name : {
           std::string{"/hw/state"},
           std::string{"/hw/command"},
           std::string{"/hw/state/driver_station"},
           std::string{"/hw/request/drivetrain"},
           std::string{"/drivetrain/state"},
           std::string{"/drivetrain/target"},
           std::string{"/drivetrain/target/teleop"},
           std::string{"/shooter/status"},
           std::string{"/shooter/event"},
           std::string{"/talos/telemetry"},
           std::string{"/a/state/b/c"},
           std::string{"/odometry2/state"},
           longest,
           longest_segment,
       }) {
    const auto problem = CheckTopicName(name);
    EXPECT_FALSE(problem.has_value()) << name << ": " << problem.value_or("");
  }

  for (const std::string& name : {
           // Form: leading '/', 2 to 4 non-empty segments.
           std::string{""},
           std::string{"drivetrain/state"},
           std::string{"/drivetrain/state/"},
           std::string{"/drivetrain//state"},
           std::string{"/odometry"},
           std::string{"/talos_studio"},
           std::string{"/a/state/b/c/d"},
           // Length: 31 bytes total, 24 per segment.
           longest + "x",
           "/" + std::string(25, 'a') + "/state",
           // Segment characters: lowercase start, [a-z0-9_], no __ or trailing
           // _.
           std::string{"/Drivetrain/state"},
           std::string{"/drive-train/state"},
           std::string{"/2026/state"},
           std::string{"/drivetrain__x/state"},
           std::string{"/drivetrain_/state"},
           // Role outside the closed set.
           std::string{"/drivetrain/pose"},
           // Abbreviations, in any segment.
           std::string{"/hw/req/drivetrain"},
           std::string{"/hw/request/drive"},
           std::string{"/hw/cmd"},
           std::string{"/hw/ds"},
           std::string{"/drivetrain/tgt"},
           std::string{"/dt/state"},
           std::string{"/odom/state"},
           std::string{"/shooter/state/vel"},
           // Direction suffixes.
           std::string{"/hw/command_in"},
           std::string{"/drivetrain/state_out"},
           std::string{"/shooter/state_pub"},
           std::string{"/shooter/target_sub"},
           std::string{"/odometry/state_tx"},
           std::string{"/odometry/state/vision_rx"},
           std::string{"/odometry/state_topic"},
       }) {
    EXPECT_TRUE(CheckTopicName(name).has_value()) << name;
  }
}

// Every abbreviation is refused as a whole segment in each position of a
// topic (owner, role, either qualifier), with the reason and the full word;
// it is not a word filter: the same letters as one `_`-separated word of a
// longer segment, or as a prefix of one, are accepted, as is the full word.
// The list is the test's own (NAMING.md's examples among it), held equal to
// names.h's table as topic_grammar_test holds contract.bzl's: an entry
// dropped from the table fails here, and one added must be added here.
// REQ-CONTRACT-08
TEST(TopicName, EveryAbbreviationIsRefusedAsASegmentInEveryPosition) {
  const std::set<std::pair<std::string, std::string>> expected{
      {"tgt", "target"},       {"cmd", "command"},
      {"req", "request"},      {"ds", "driver_station"},
      {"st", "state"},         {"stat", "status"},
      {"pos", "position"},     {"vel", "velocity"},
      {"acc", "acceleration"}, {"dt", "drivetrain"},
      {"drive", "drivetrain"}, {"tlm", "telemetry"},
      {"odom", "odometry"},    {"msg", "message"},
      {"pkt", "packet"},       {"cfg", "config"},
      {"idx", "index"},        {"cnt", "count"},
  };
  std::set<std::pair<std::string, std::string>> table;
  for (const auto& [wrong, right] : kAbbreviations)
    table.emplace(std::string{wrong}, std::string{right});
  EXPECT_EQ(table, expected);
  for (const auto& [wrong, right] : expected) {
    SCOPED_TRACE(wrong);
    for (const std::string& topic :
         {"/" + wrong + "/state", "/hw/" + wrong, "/hw/state/" + wrong,
          "/hw/state/x/" + wrong}) {
      const auto problem = CheckTopicName(topic);
      ASSERT_TRUE(problem.has_value()) << topic;
      EXPECT_NE(problem->find("'" + wrong + "' is an abbreviation; use '" +
                              right + "'"),
                std::string::npos)
          << *problem;
    }
    for (const std::string& topic :
         {"/x_" + wrong + "/state", "/" + wrong + "_x/state",
          "/hw/state/x_" + wrong, "/hw/state/" + wrong + "_x",
          "/hw/state/x/" + wrong + "x", "/hw/state/" + right}) {
      const auto problem = CheckTopicName(topic);
      EXPECT_FALSE(problem.has_value())
          << topic << ": " << problem.value_or("");
    }
  }
}

// Every direction suffix names.h lists is refused at the end of a segment in
// each position (owner, role, either qualifier), with the reason; the same
// letters inside a segment, or without their underscore, are accepted.
// REQ-CONTRACT-08
TEST(TopicName, EveryDirectionSuffixIsRefusedAtTheEndOfAnySegment) {
  for (const auto suffix_view : kDirectionSuffixes) {
    const std::string suffix{suffix_view};
    SCOPED_TRACE(suffix);
    for (const std::string& topic :
         {"/x" + suffix + "/state", "/hw/state" + suffix,
          "/hw/state/x" + suffix, "/hw/state/x/y" + suffix}) {
      const auto problem = CheckTopicName(topic);
      ASSERT_TRUE(problem.has_value()) << topic;
      EXPECT_NE(problem->find("encodes direction in '" + suffix + "'"),
                std::string::npos)
          << *problem;
    }
    const std::string bare = suffix.substr(1);
    for (const std::string& topic :
         {"/x" + suffix + "_y/state", "/hw/state/x" + suffix + "_y",
          "/hw/state/x/" + bare, "/hw/state/x" + bare}) {
      const auto problem = CheckTopicName(topic);
      EXPECT_FALSE(problem.has_value())
          << topic << ": " << problem.value_or("");
    }
  }
}

// REQ-SAFE-27: ShmObjectName strips all leading '/' and maps interior '/' to
// '.', so IsHardwareRequest must recognise multiple-leading-slash and
// dot-colliding spellings so Node::publish / publish_bytes refuse them all.
TEST(TopicName, IsHardwareRequestRecognisesLeadingSlashesAndDotCollisions) {
  for (const std::string_view topic : {
           "/hw/request",
           "/hw/request/foo",
           "//hw/request",
           "//hw/request/foo",
           "///hw/request/foo",
           "////hw/request/foo/bar",
           "/hw.request",
           "/hw.request.foo",
           "//hw.request.foo",
           "/hw.request/foo",
           "/hw/request.foo",
       }) {
    EXPECT_TRUE(IsHardwareRequest(topic)) << topic;
  }
  for (const std::string_view topic : {
           "",
           "/",
           "//",
           "///",
           "hw/request/foo",
           "/hw/state",
           "/hw/requests/foo",
           "/other/request/foo",
           "/hw/request_other/foo",
       }) {
    EXPECT_FALSE(IsHardwareRequest(topic)) << topic;
  }
}

TEST(TargetLane, OneGrammarRecognisesAndBuildsLanes) {
  EXPECT_EQ(TargetLaneTopic("drivetrain", "teleop"),
            "/drivetrain/target/teleop");
  EXPECT_TRUE(IsTargetLane("/drivetrain/target/teleop"));

  // A source and subsystem must each be a segment, and the lane must fit the
  // transport's 31 bytes.
  for (const auto& [subsystem, source] :
       std::initializer_list<std::pair<std::string_view, std::string_view>>{
           {"drivetrain", "Teleop"},
           {"drivetrain", "tele/op"},
           {"drivetrain", ""},
           {"drivetrain", "cmd"},
           {"drivetrain", "auto_"},
           {"Drivetrain", "teleop"},
           {"drivetrain", "a_source_that_is_long"},
       }) {
    EXPECT_TRUE(CheckTargetLane(subsystem, source).has_value()) << source;
    EXPECT_THROW(TargetLaneTopic(subsystem, source), std::invalid_argument)
        << subsystem << " " << source;
  }

  // Not lanes, though each contains "target": the launcher's critical = false
  // rule for target producers must not apply to their writers.
  for (const auto* topic :
       {"/target/state", "/drivetrain/target", "/drivetrain/target/a/b",
        "/drivetrain/state/target/x", "/Drivetrain/target/teleop",
        "/drivetrain/target/teleop_"}) {
    EXPECT_FALSE(IsTargetLane(topic)) << topic;
  }
}

// REQ-CONTRACT-33: the one alert grammar. Telemetry tags a channel with the
// level it returns and the lint refuses an `alert_` field it does not accept,
// so a viewer never sees an alert of a level nobody defined.
TEST(AlertField, OneGrammarAcceptsThreeLevelsAndRefusesTheRest) {
  for (const auto& [field, level, name] : std::initializer_list<
           std::tuple<std::string_view, AlertLevel, std::string_view>>{
           {"alert_error_link_lost", AlertLevel::kError, "link_lost"},
           {"alert_warning_brownout", AlertLevel::kWarning, "brownout"},
           {"alert_info_homed", AlertLevel::kInfo, "homed"},
           {"alert_error_can2", AlertLevel::kError, "can2"},
           // The level is the first word: the rest is the name.
           {"alert_info_error_x", AlertLevel::kInfo, "error_x"},
       }) {
    const auto parsed = ParseAlertField(field);
    ASSERT_TRUE(parsed.has_value()) << field;
    EXPECT_EQ(parsed->level, level) << field;
    EXPECT_EQ(parsed->name, name) << field;
  }
  for (const auto* field : {
           "link_lost",               // no prefix
           "alerts_error_x",          // not the prefix
           "Alert_error_x",           // not the prefix
           "alert_error",             // no name
           "alert_error_",            // empty name
           "alert_fatal_x",           // unknown level
           "alert_errors_x",          // unknown level
           "alert_Error_x",           // unknown level
           "alert__error_x",          // unknown level
           "alert_warning_Hot",       // name not lowercase
           "alert_warning_2hot",      // name not starting with a letter
           "alert_warning_hot_",      // trailing underscore
           "alert_warning_too__hot",  // doubled underscore
           "alert_info_ok-ish",       // not a letter, digit or underscore
       }) {
    EXPECT_FALSE(ParseAlertField(field).has_value()) << field;
  }
}

TEST(NodeName, FollowsTheSegmentRulesAndIsNotReserved) {
  for (const auto* name :
       {"drivetrain", "shooter", "driver_station", "hardware_node"}) {
    EXPECT_FALSE(CheckNodeName(name).has_value()) << name;
  }
  for (const auto* name : {"", "Drivetrain", "drive-train", "odom", "state_out",
                           "hw", "talos", "sim", "replay", "test"}) {
    EXPECT_TRUE(CheckNodeName(name).has_value()) << name;
  }
}

TEST(NodeTarget, MatchesThePackageLeafRepositoryOrRule) {
  struct Case {
    const char* name;
    const char* target;
    bool ok;
  };
  for (const auto& [name, target, ok] : std::vector<Case>{
           {"odometry", "//robot/main_processor/odometry:node", true},
           {"hardware_node", "//talOS/bridge:hardware_node", true},
           {"wrist", "@wrist//:node", true},
           {"node", "@wrist//pkg:node", true},
           {"canon", "@@canon//:node", true},
           {"wrist", "@@wrist+//:node", true},
           {"arm", "@@//arm:node", true},
           {"node", "@@//:node", true},
           {"wrist", "@@wrist~//:node", true},
           {"wrist", "@@wrist+1.0//:node", true},
           {"wrist", "@@wrist~1.2.3//:node", true},
           {"wrist", "@@wrist~override+ext//:node", true},
           {"arm", "@//arm:node", false},
           {"arm", "@@//:node", false},
           {"wrist", "@@+//:node", false},
           {"wrist", "@@~//:node", false},
           {"wrist", "@@wrist+bad/seg//:node", false},
           {"wrist", "@@wrist+bad:seg//:node", false},
           {"wrist", "@@@wrist//:node", false},
           {"shooter", "//robot/main_processor/odometry:node", false},
           {"wrist", "@wrist//pkg:other", false},
           {"odometry", "@talos_odometry//:node", false},
           {"wrist", "wrist//:node", false},
           {"odometry", "odometry/node", false},
           {"odometry", "//robot/main_processor/odometry", false},
       }) {
    EXPECT_EQ(!CheckNodeTarget(name, target).has_value(), ok)
        << name << " built by " << target;
  }
}

TEST(HardwareConfig, SensorVelocityLimitIsAdvisoryAndUsesMechanismRatio) {
  hardware::Config config;
  hardware::MotorConfig motor;
  motor.name = "wrist";
  motor.max_velocity_rps = 21;
  motor.sensor_to_mechanism_ratio = 5;
  motor.rotor_to_sensor_ratio = 100;
  config.motors.push_back(motor);
  EXPECT_TRUE(CheckHardwareConfig(config).empty());

  config.motors.front().max_velocity_rps = 21.1;
  const auto diagnostics = CheckHardwareConfig(config);
  ASSERT_EQ(diagnostics.size(), 1u);
  EXPECT_NE(Find(diagnostics, Severity::WARNING, "wrist"), nullptr)
      << Describe(diagnostics);
}

// `motors` Talon FX, `cancoders` CANcoders and `gyros` Pigeon 2 on `bus`.
void AddDevices(hardware::Config& config, const std::string& bus,
                std::size_t motors, std::size_t cancoders, std::size_t gyros) {
  for (std::size_t i = 0; i < motors; ++i) {
    hardware::MotorConfig motor;
    motor.bus = bus;
    config.motors.push_back(motor);
  }
  for (std::size_t i = 0; i < cancoders + gyros; ++i) {
    hardware::SensorConfig sensor;
    sensor.bus = bus;
    sensor.kind = i < cancoders ? hardware::SensorKind::kCANcoder
                                : hardware::SensorKind::kPigeon2;
    config.sensors.push_back(sensor);
  }
}

// Each CAN bus's load is estimated from its own devices and judged on its
// own: the bench's five devices on a CANivore stay far under 70 %, a full
// swerve-and-mechanisms load on one CANivore and ten motors on the
// RoboRIO's classic bus warn, naming the bus, and two CANivores each under
// the threshold do not warn however much they carry together.
// REQ-CONTRACT-37
TEST(HardwareConfig, EachCanBusIsWarnedAboveSeventyPercentOnItsOwnLoad) {
  struct Case {
    const char* what;
    std::vector<std::tuple<std::string, std::size_t, std::size_t, std::size_t>>
        buses;
    std::vector<std::string> warned;
  };
  const Case cases[] = {
      {"bench: 3 motors, a CANcoder and a Pigeon 2 on a CANivore",
       {{"Shooter", 3, 1, 1}},
       {}},
      {"20 motors, 4 CANcoders and a Pigeon 2 on one CANivore",
       {{"canivore", 20, 4, 1}},
       {"canivore"}},
      {"10 motors on the RoboRIO's bus", {{"can_s2", 10, 0, 0}}, {"can_s2"}},
      {"12 motors on each of two CANivores",
       {{"left", 12, 0, 0}, {"right", 12, 0, 0}},
       {}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.what);
    hardware::Config config;
    config.status_hz = 200;
    for (const auto& [bus, motors, cancoders, gyros] : c.buses) {
      AddDevices(config, bus, motors, cancoders, gyros);
    }
    const auto diagnostics = CheckHardwareConfig(config);
    std::vector<std::string> warned;
    for (const auto& d : diagnostics) {
      EXPECT_EQ(d.severity, Severity::WARNING) << d.ToString();
      warned.push_back(d.subject);
      EXPECT_NE(d.message.find("0.70"), std::string::npos) << d.ToString();
    }
    EXPECT_EQ(warned, c.warned) << Describe(diagnostics);
  }
  // The estimate the warning names, calibrated to the bench's measured 0.16
  // to 0.18: 2 x (3 x 0.018 + 0.009 + 0.013) + 0.05.
  hardware::Config bench;
  bench.status_hz = 200;
  AddDevices(bench, "Shooter", 3, 1, 1);
  const auto loads = EstimateCanBusLoads(bench);
  ASSERT_EQ(loads.size(), 1u);
  EXPECT_NEAR(loads[0].estimate_frac, 0.202, 1e-9);
  // Ten motors on "can_s2": 2 x 10 x 0.041 + 0.05, named with its counts.
  hardware::Config rio;
  rio.status_hz = 200;
  AddDevices(rio, "can_s2", 10, 0, 0);
  const auto diagnostics = CheckHardwareConfig(rio);
  ASSERT_EQ(diagnostics.size(), 1u);
  EXPECT_NE(diagnostics[0].message.find("0.87"), std::string::npos)
      << diagnostics[0].message;
  EXPECT_NE(diagnostics[0].message.find("10 motors"), std::string::npos)
      << diagnostics[0].message;

  // Halving status_hz scales per-device load linearly: the same ten motors on
  // "can_s2" at 100 Hz drop from 0.87 (warning) to 0.46 (clean).
  rio.status_hz = 100;
  const auto rio_100_loads = EstimateCanBusLoads(rio);
  ASSERT_EQ(rio_100_loads.size(), 1u);
  EXPECT_NEAR(rio_100_loads[0].estimate_frac, 0.46, 1e-9);
  EXPECT_TRUE(CheckHardwareConfig(rio).empty())
      << Describe(CheckHardwareConfig(rio));

  // Boundary straddling kCanBusWarnFrac (0.70): 18 CANivore motors at 200 Hz
  // estimate 0.698 (clean), while 19 estimate 0.734 (warning).
  hardware::Config boundary;
  boundary.status_hz = 200;
  AddDevices(boundary, "canivore", 18, 0, 0);
  const auto below_loads = EstimateCanBusLoads(boundary);
  ASSERT_EQ(below_loads.size(), 1u);
  EXPECT_NEAR(below_loads[0].estimate_frac, 0.698, 1e-9);
  EXPECT_TRUE(CheckHardwareConfig(boundary).empty())
      << Describe(CheckHardwareConfig(boundary));

  AddDevices(boundary, "canivore", 1, 0, 0);
  const auto above_loads = EstimateCanBusLoads(boundary);
  ASSERT_EQ(above_loads.size(), 1u);
  EXPECT_NEAR(above_loads[0].estimate_frac, 0.734, 1e-9);
  const auto above_diagnostics = CheckHardwareConfig(boundary);
  ASSERT_EQ(above_diagnostics.size(), 1u) << Describe(above_diagnostics);
  EXPECT_EQ(above_diagnostics[0].severity, Severity::WARNING);
  EXPECT_EQ(above_diagnostics[0].subject, "canivore");
  EXPECT_NE(above_diagnostics[0].message.find("0.73"), std::string::npos)
      << above_diagnostics[0].message;
  EXPECT_NE(above_diagnostics[0].message.find("0.70"), std::string::npos)
      << above_diagnostics[0].message;
}

TEST(AlertPrefixedFields, RejectsOutOfRangeBaseTypeWithoutUb) {
  for (const std::int8_t bad_byte :
       {static_cast<std::int8_t>(-128), static_cast<std::int8_t>(127)}) {
    SCOPED_TRACE("raw BaseType=" + std::to_string(bad_byte));
    flatbuffers::FlatBufferBuilder builder;
    const auto obj_name = builder.CreateString("bad.Status");
    const auto field_name = builder.CreateString("alert_error_fault");
    const auto type_start = builder.StartTable();
    builder.AddElement<std::int8_t>(reflection::Type::VT_BASE_TYPE, bad_byte,
                                    0);
    const flatbuffers::Offset<reflection::Type> type{
        builder.EndTable(type_start)};
    reflection::FieldBuilder fb(builder);
    fb.add_name(field_name);
    fb.add_type(type);
    const auto field = fb.Finish();
    const auto fields = builder.CreateVector(&field, 1);
    reflection::ObjectBuilder ob(builder);
    ob.add_name(obj_name);
    ob.add_fields(fields);
    ob.add_is_struct(true);
    ob.add_bytesize(8);
    const auto obj = ob.Finish();
    const auto objects = builder.CreateVector(&obj, 1);
    const auto enums = builder.CreateVector(
        std::vector<flatbuffers::Offset<reflection::Enum>>{});
    reflection::SchemaBuilder sb(builder);
    sb.add_objects(objects);
    sb.add_enums(enums);
    reflection::FinishSchemaBuffer(builder, sb.Finish());
    const std::string_view bfbs{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
    const auto result = detail::AlertPrefixedFields(bfbs, "bad.Status");
    EXPECT_TRUE(result.fields.empty());
    EXPECT_FALSE(result.error.empty());
  }
}

TEST(AlertPrefixedFields, DeepObjectChainAndSeededMutationsDoNotCrash) {
  // Deep 500-object chain must not stack-overflow (and bounds depth safely).
  {
    flatbuffers::FlatBufferBuilder builder;
    constexpr int kChain = 500;
    std::vector<flatbuffers::Offset<reflection::Object>> objs;
    objs.reserve(kChain);
    for (int i = 0; i < kChain; ++i) {
      const auto obj_name = builder.CreateString("c.o" + std::to_string(i));
      const auto field_name = builder.CreateString("alert_error_x");
      reflection::TypeBuilder tb(builder);
      if (i + 1 < kChain) {
        tb.add_base_type(reflection::BaseType::Obj);
        tb.add_index(i + 1);
      } else {
        tb.add_base_type(reflection::BaseType::Bool);
      }
      const auto type = tb.Finish();
      reflection::FieldBuilder fb(builder);
      fb.add_name(field_name);
      fb.add_type(type);
      const auto field = fb.Finish();
      const auto fields = builder.CreateVector(&field, 1);
      reflection::ObjectBuilder ob(builder);
      ob.add_name(obj_name);
      ob.add_fields(fields);
      ob.add_is_struct(true);
      ob.add_bytesize(8);
      objs.push_back(ob.Finish());
    }
    const auto objects = builder.CreateVector(objs);
    const auto enums = builder.CreateVector(
        std::vector<flatbuffers::Offset<reflection::Enum>>{});
    reflection::SchemaBuilder sb(builder);
    sb.add_objects(objects);
    sb.add_enums(enums);
    reflection::FinishSchemaBuffer(builder, sb.Finish());
    const std::string_view bfbs{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
    const auto found = detail::AlertPrefixedFields(bfbs, "c.o0");
    EXPECT_TRUE(found.error.empty()) << found.error;
    EXPECT_FALSE(found.fields.empty());
    EXPECT_LE(found.fields.size(), 64u);
  }

  // Deterministic seeded mutations over AlertPrefixedFields.
  const schema::Identity alerts = schema::Of<schema_test::BadAlerts>();
  std::uint64_t rng_state = 0x414c45525453ULL;
  auto next_u64 = [&]() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
  };
  for (int iter = 0; iter < 1500; ++iter) {
    std::string bfbs = alerts.bfbs;
    const auto op = next_u64() % 3;
    if (op == 0 && bfbs.size() > 8) {
      bfbs.resize(1 + (next_u64() % bfbs.size()));
    } else if (op == 1 && !bfbs.empty()) {
      for (int k = 0; k < 3; ++k) {
        char& byte = bfbs[next_u64() % bfbs.size()];
        byte = static_cast<char>(static_cast<unsigned char>(byte) ^
                                 (1u << (next_u64() % 8)));
      }
    } else {
      bfbs.resize(next_u64() % 96);
      for (char& c : bfbs) c = static_cast<char>(next_u64() & 0xffu);
    }
    (void)detail::AlertPrefixedFields(bfbs, "schema_test.BadAlerts");
  }
}

}  // namespace
}  // namespace talos::introspect::naming
