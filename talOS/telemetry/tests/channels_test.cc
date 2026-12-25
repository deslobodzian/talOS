#include "talOS/telemetry/channels.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "schema_test/shapes_generated.h"
#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/packet.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/identity.h"

namespace talos::telemetry {
namespace {

// The node reads whole shared-memory slots, so its tests (node_test.cc, which
// cover names, kinds, units, labels and values) never hand the channel model
// a short message. A reader of recorded messages hands it what a log holds:
// a scalar or a Driver Station packet that ends past the bytes it was given
// reads as absent, never past them.
TEST(TelemetryChannels, AValueEndingPastTheMessageIsNotRead) {
  const schema::Identity identity = schema::Of<schema_test::Mixed>();
  const std::vector<Channel> channels =
      FlattenTopic("/demo/state", identity.name, identity.bfbs);
  ASSERT_FALSE(channels.empty());
  const auto end = [](const Channel& channel) {
    return channel.offset + schema::ScalarSize(channel.base);
  };
  const Channel& last = *std::max_element(
      channels.begin(), channels.end(),
      [&](const Channel& a, const Channel& b) { return end(a) < end(b); });
  SCOPED_TRACE(last.name);

  const schema_test::Mixed message{
      true,
      1.0,
      schema_test::Level::TOP,
      7,
      schema_test::Inner{schema_test::Mode::HIGH, 0.5f},
      0.5f};
  const std::span<const std::byte> bytes =
      std::as_bytes(std::span{&message, 1});
  std::uint64_t raw = 0;
  ASSERT_TRUE(ReadChannel(last, bytes.first(end(last)), raw));
  EXPECT_EQ(DoubleFromRaw(raw), 0.5);
  EXPECT_FALSE(ReadChannel(last, bytes.first(end(last) - 1), raw));

  hardware::Packet packet{};
  driver_station::DriverStationData data;
  data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled;
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  ASSERT_GT(packet.size, 0u);
  const std::span<const std::byte> packet_bytes =
      std::as_bytes(std::span{&packet, 1});
  const std::size_t packet_end = offsetof(hardware::Packet, data) + packet.size;
  std::array<std::uint64_t, kDriverStationChannelCount> values{};
  ASSERT_TRUE(ReadDriverStation(packet_bytes.first(packet_end), values));
  EXPECT_FALSE(ReadDriverStation(packet_bytes.first(packet_end - 1), values));
}

// REQ-DEV-40: /sim/state/match reports the match to Studio through telemetry
// alone (no Studio code), so its message must flatten into channels with
// their units and the period's labels, each read at the offset the simulator
// writes. The offsets are the slot layout other readers and recorded logs
// rely on (tools/data_flow_sizes_test.cc): a reordered or repadded field fails
// here, a size change fails sim_layout_asserts.cc, and a field without a unit
// suffix fails the build.
TEST(TelemetryChannels, MatchStateFlattensWithUnitsLabelsAndPinnedOffsets) {
  const schema::Identity identity = schema::Of<sim::MatchState>();
  const std::vector<Channel> channels =
      FlattenTopic(sim::topics::kMatchState, identity.name, identity.bfbs);

  using reflection::BaseType;
  const std::vector<std::string> period_labels = {"None", "Autonomous",
                                                  "Teleop", "Ended"};
  const struct {
    const char* name;
    const char* unit;
    std::size_t offset;
    BaseType base;
    std::uint64_t value;
  } expected[] = {
      {"sim/state/match/sample_time_ns", "ns", 0, BaseType::ULong, 101},
      {"sim/state/match/schedule_time_us", "us", 8, BaseType::ULong, 102},
      {"sim/state/match/period_remaining_us", "us", 16, BaseType::ULong, 103},
      {"sim/state/match/blue_points_count", "", 24, BaseType::UInt, 4},
      {"sim/state/match/red_points_count", "", 28, BaseType::UInt, 5},
      {"sim/state/match/shots_count", "", 32, BaseType::UInt, 10},
      {"sim/state/match/pieces_in_play_count", "", 36, BaseType::UShort, 11},
      {"sim/state/match/period", "", 38, BaseType::UByte, 2},
  };
  ASSERT_EQ(channels.size(), std::size(expected));

  const sim::MatchState message{101, 102, 103, 4,
                                5,   10,  11,  sim::MatchPeriod::Teleop};
  const std::span<const std::byte> bytes =
      std::as_bytes(std::span{&message, 1});
  for (std::size_t i = 0; i < channels.size(); ++i) {
    const Channel& channel = channels[i];
    SCOPED_TRACE(expected[i].name);
    EXPECT_EQ(channel.name, expected[i].name);
    EXPECT_EQ(channel.unit, expected[i].unit);
    EXPECT_EQ(channel.offset, expected[i].offset);
    EXPECT_EQ(channel.base, expected[i].base);
    EXPECT_EQ(channel.kind, KindOf(expected[i].base));
    EXPECT_EQ(channel.alert, Talos::Telemetry::AlertLevel_None);
    EXPECT_EQ(channel.labels, channel.name == "sim/state/match/period"
                                  ? period_labels
                                  : std::vector<std::string>{});
    std::uint64_t raw = 0;
    ASSERT_TRUE(ReadChannel(channel, bytes, raw));
    EXPECT_EQ(raw, expected[i].value);
  }
}

// REQ-OPS-41: studio_review reads a recorded target lane through these
// channels. Each reads its own field of the whole envelope: the header's
// generation and active flag, and every inner field at the header's offset
// past where the bare struct has it (a channel read at the bare offset would
// show the header's bytes as the message).
TEST(TelemetryChannels, EnvelopeChannelsReadTheHeaderAndTheMessageBehindIt) {
  const schema::Identity identity = schema::Of<schema_test::Mixed>();
  const schema_test::Mixed message{
      true,
      2.5,
      schema_test::Level::TOP,
      7,
      schema_test::Inner{schema_test::Mode::HIGH, 0.25f},
      -1.5f};
  struct Envelope {
    std::uint64_t mode_since_us;
    std::uint8_t active;
    std::array<std::uint8_t, 7> padding;
    schema_test::Mixed message;
  };
  static_assert(offsetof(Envelope, active) == schema::kEnvelopeActiveOffset);
  static_assert(offsetof(Envelope, message) == schema::kEnvelopeHeaderBytes);
  const Envelope envelope{123'456, 1, {}, message};
  const std::span<const std::byte> bytes =
      std::as_bytes(std::span{&envelope, 1});

  const std::vector<Channel> inner =
      FlattenTopic("/demo/target/teleop/message", identity.name, identity.bfbs);
  const std::vector<Channel> channels =
      EnvelopeChannels("/demo/target/teleop", identity.name, identity.bfbs);
  ASSERT_EQ(channels.size(), inner.size() + 2);
  std::uint64_t raw = 0;
  ASSERT_TRUE(ReadChannel(channels[0], bytes, raw));
  EXPECT_EQ(raw, 123'456u) << channels[0].name;
  ASSERT_TRUE(ReadChannel(channels[1], bytes, raw));
  EXPECT_EQ(raw, 1u) << channels[1].name;
  const std::span<const std::byte> bare = std::as_bytes(std::span{&message, 1});
  for (std::size_t i = 0; i < inner.size(); ++i) {
    SCOPED_TRACE(inner[i].name);
    const Channel& channel = channels[i + 2];
    EXPECT_EQ(channel.name, inner[i].name);
    std::uint64_t expected = 0;
    ASSERT_TRUE(ReadChannel(inner[i], bare, expected));
    ASSERT_TRUE(ReadChannel(channel, bytes, raw));
    EXPECT_EQ(raw, expected);
  }
}

// One field of a crafted reflection struct. Stores raw int8_t bytes so hostile
// out-of-range BaseType values can be written to the FlatBuffer without UB.
struct CraftedField {
  std::int8_t base;
  std::int8_t element;
  std::int32_t index;  // object index for Obj, or Obj elements
  std::uint16_t fixed_length;

  constexpr CraftedField(reflection::BaseType b, reflection::BaseType e,
                         std::int32_t idx, std::uint16_t len)
      : base(static_cast<std::int8_t>(b)),
        element(static_cast<std::int8_t>(e)),
        index(idx),
        fixed_length(len) {}

  static constexpr CraftedField Raw(std::int8_t b, std::int8_t e,
                                    std::int32_t idx, std::uint16_t len) {
    return CraftedField{b, e, idx, len};
  }

 private:
  constexpr CraftedField(std::int8_t b, std::int8_t e, std::int32_t idx,
                         std::uint16_t len)
      : base(b), element(e), index(idx), fixed_length(len) {}
};

// A reflection schema of structs "t.o00", "t.o01", ... (so object i is at
// index i), each field at offset 0 of a struct with `bytesizes[i]` (default 1):
// offsets do not matter to the bounds, only the shape and bytesize do.
std::string CraftSchema(const std::vector<std::vector<CraftedField>>& objects,
                        const std::vector<std::int32_t>& bytesizes = {}) {
  flatbuffers::FlatBufferBuilder fbb;
  std::vector<flatbuffers::Offset<reflection::Object>> made;
  for (std::size_t i = 0; i < objects.size(); ++i) {
    std::vector<flatbuffers::Offset<reflection::Field>> fields;
    for (std::size_t k = 0; k < objects[i].size(); ++k) {
      const CraftedField& f = objects[i][k];
      const auto type_start = fbb.StartTable();
      fbb.AddElement<std::int8_t>(reflection::Type::VT_BASE_TYPE, f.base, 0);
      fbb.AddElement<std::int8_t>(reflection::Type::VT_ELEMENT, f.element, 0);
      fbb.AddElement<std::int32_t>(reflection::Type::VT_INDEX, f.index, -1);
      fbb.AddElement<std::uint16_t>(reflection::Type::VT_FIXED_LENGTH,
                                    f.fixed_length, 0);
      fbb.AddElement<std::uint32_t>(reflection::Type::VT_BASE_SIZE, 1, 4);
      fbb.AddElement<std::uint32_t>(reflection::Type::VT_ELEMENT_SIZE, 1, 0);
      const flatbuffers::Offset<reflection::Type> type{
          fbb.EndTable(type_start)};
      const std::string name = "f" + std::to_string(k) + "_m";
      fields.push_back(reflection::CreateFieldDirect(
          fbb, name.c_str(), type, static_cast<std::uint16_t>(k), 0));
    }
    char name[32];
    std::snprintf(name, sizeof name, "t.o%02zu", i);
    const std::int32_t bytesize = i < bytesizes.size() ? bytesizes[i] : 1;
    made.push_back(
        reflection::CreateObjectDirect(fbb, name, &fields, true, 1, bytesize));
  }
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &made, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

// REQ-OPS-41, REQ-OPS-42, REQ-CONTRACT-20: studio_review flattens the schemas a
// recorded log carries, which may be damaged or crafted. Each is refused with
// the topic named (std::invalid_argument, as for a schema that does not verify)
// instead of reading out of bounds, recursing until the stack overflows, or
// expanding to billions of channels. A real schema still flattens (the test
// above).
TEST(TelemetryChannels, HostileSchemaIsRefusedNamingTheTopic) {
  using reflection::BaseType;
  constexpr BaseType kNone = BaseType::None;
  std::vector<std::vector<CraftedField>> deep;
  deep.reserve(19);
  for (std::int32_t i = 0; i < 18; ++i) {
    deep.push_back({{BaseType::Obj, kNone, i + 1, 0}});
  }
  deep.push_back({{BaseType::Double, kNone, -1, 0}});
  const struct {
    const char* name;
    std::vector<std::vector<CraftedField>> objects;
    std::vector<std::int32_t> bytesizes;
  } cases[] = {
      {"field names an object past the schema's",
       {{{BaseType::Obj, kNone, 99, 0}}},
       {}},
      {"array element names an object past the schema's",
       {{{BaseType::Array, BaseType::Obj, 99, 2}}},
       {}},
      {"struct contains itself", {{{BaseType::Obj, kNone, 0, 0}}}, {}},
      {"structs nest 18 deep", deep, {}},
      {"arrays of arrays expand to 65535 x 65535 channels",
       {{{BaseType::Array, BaseType::Obj, 1, 65535}},
        {{BaseType::Array, BaseType::Double, -1, 65535}}},
       {}},
      {"arrays of fieldless structs expand to 65535 x 65535 instances",
       {{{BaseType::Array, BaseType::Obj, 1, 65535}},
        {{BaseType::Array, BaseType::Obj, 2, 65535}},
        {}},
       {}},
      {"array element has negative out-of-range BaseType (-128)",
       {{CraftedField::Raw(static_cast<std::int8_t>(BaseType::Array), -128, -1,
                           2)}},
       {}},
      {"array element has positive out-of-range BaseType (127)",
       {{CraftedField::Raw(static_cast<std::int8_t>(BaseType::Array), 127, -1,
                           2)}},
       {}},
      {"array element is non-scalar sentinel (MaxBaseType)",
       {{{BaseType::Array, BaseType::MaxBaseType, -1, 2}}},
       {}},
      {"array element is non-scalar non-Obj (String)",
       {{{BaseType::Array, BaseType::String, -1, 2}}},
       {}},
      {"array element is BaseType::None",
       {{{BaseType::Array, BaseType::None, -1, 2}}},
       {}},
      {"array of Obj with negative bytesize",
       {{{BaseType::Array, BaseType::Obj, 1, 2}},
        {{BaseType::Double, kNone, -1, 0}}},
       {8, -1}},
      {"array of Obj with INT32_MIN bytesize",
       {{{BaseType::Array, BaseType::Obj, 1, 2}},
        {{BaseType::Double, kNone, -1, 0}}},
       {8, std::numeric_limits<std::int32_t>::min()}},
      {"array of Obj with zero bytesize",
       {{{BaseType::Array, BaseType::Obj, 1, 2}},
        {{BaseType::Double, kNone, -1, 0}}},
       {8, 0}},
      {"field has non-scalar BaseType (String)",
       {{{BaseType::String, kNone, -1, 0}}},
       {}},
      {"field has out-of-range BaseType (127)",
       {{CraftedField::Raw(127, static_cast<std::int8_t>(kNone), -1, 0)}},
       {}},
      {"scalar array with zero fixed_length",
       {{{BaseType::Array, BaseType::Double, -1, 0}}},
       {8}},
      {"struct array with zero fixed_length",
       {{{BaseType::Array, BaseType::Obj, 1, 0}},
        {{BaseType::Double, kNone, -1, 0}}},
       {8, 8}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    const std::string bfbs = CraftSchema(c.objects, c.bytesizes);
    try {
      FlattenTopic("/crafted/state", "t.o00", bfbs);
      ADD_FAILURE() << "FlattenTopic flattened";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find("/crafted/state"),
                std::string::npos)
          << error.what();
    }
    try {
      EnvelopeChannels("/crafted/target/teleop", "t.o00", bfbs);
      ADD_FAILURE() << "EnvelopeChannels flattened";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find("/crafted/target/teleop"),
                std::string::npos)
          << error.what();
    }
  }

  // Non-struct table, zero bytesize, and out-of-bounds field offset are also
  // rejected naming the topic.
  for (const auto& [is_struct, bytesize, offset] :
       {std::tuple{false, 8, std::uint16_t{0}},
        std::tuple{true, 0, std::uint16_t{0}},
        std::tuple{true, 4, std::uint16_t{4}}}) {
    flatbuffers::FlatBufferBuilder fbb;
    const auto t_start = fbb.StartTable();
    fbb.AddElement<std::int8_t>(
        reflection::Type::VT_BASE_TYPE,
        static_cast<std::int8_t>(reflection::BaseType::Double), 0);
    const flatbuffers::Offset<reflection::Type> ftype{fbb.EndTable(t_start)};
    const auto fn = fbb.CreateString("x_m");
    const auto f = reflection::CreateField(fbb, fn, ftype, 0, offset);
    std::vector<flatbuffers::Offset<reflection::Field>> fields{f};
    const auto obj = reflection::CreateObjectDirect(fbb, "t.bad", &fields,
                                                    is_struct, 1, bytesize);
    std::vector<flatbuffers::Offset<reflection::Object>> objs{obj};
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objs, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
    EXPECT_THROW(FlattenTopic("/crafted/status", "t.bad", bfbs),
                 std::invalid_argument);
  }
}

// EnumLabels handles schemas with omitted/null enum vectors safely, and
// deterministic seeded mutation fuzzing over FlattenTopic/EnvelopeChannels/
// ReadChannel/ReadDriverStation never crashes or triggers ASan/UBSan.
TEST(TelemetryChannels, EnumLabelsNullSafeAndSeededMutationFuzz) {
  {
    flatbuffers::FlatBufferBuilder fbb;
    const auto start = fbb.StartTable();
    const flatbuffers::Offset<reflection::Schema> s{fbb.EndTable(start)};
    reflection::FinishSchemaBuffer(fbb, s);
    const auto* raw_schema = reflection::GetSchema(fbb.GetBufferPointer());
    EXPECT_TRUE(EnumLabels(*raw_schema, 0).empty());
    EXPECT_TRUE(EnumLabels(*raw_schema, -1).empty());
  }

  const schema::Identity mixed = schema::Of<schema_test::Mixed>();
  const schema::Identity arrays = schema::Of<schema_test::Arrays>();
  const std::array<std::string_view, 2> seeds = {mixed.bfbs, arrays.bfbs};
  std::mt19937_64 rng(0x4348414e4e454cULL);

  for (int iter = 0; iter < 1500; ++iter) {
    const std::string_view seed = seeds[static_cast<std::size_t>(iter) % 2];
    std::string bfbs(seed);
    const std::uint64_t mode = rng() % 4;
    if (mode == 0 && bfbs.size() > 8) {
      bfbs.resize(1 + (rng() % bfbs.size()));
    } else if (mode == 1 && !bfbs.empty()) {
      for (std::size_t k = 0; k < 3; ++k) {
        char& byte = bfbs[rng() % bfbs.size()];
        byte = static_cast<char>(static_cast<unsigned char>(byte) ^
                                 (1u << (rng() % 8)));
      }
    } else if (mode == 2) {
      bfbs.resize(rng() % 128);
      for (char& c : bfbs) c = static_cast<char>(rng() & 0xffu);
    }

    std::vector<std::byte> payload(rng() % 128);
    for (std::byte& b : payload) b = static_cast<std::byte>(rng() & 0xffu);

    for (std::string_view topic : {"/demo/status", "/demo/state"}) {
      try {
        FlattenOptions opts;
        opts.truncate = (iter & 1) != 0;
        const auto channels =
            FlattenTopic(topic, "schema_test.Mixed", bfbs, opts);
        std::uint64_t raw = 0;
        for (const auto& ch : channels) {
          (void)ReadChannel(ch, payload, raw);
        }
      } catch (const std::invalid_argument& e) {
        // Malformed fuzzed .bfbs schemas are expected to throw
        // invalid_argument.
        (void)e;
      }
      try {
        const auto channels =
            EnvelopeChannels(topic, "schema_test.Mixed", bfbs);
        std::uint64_t raw = 0;
        for (const auto& ch : channels) {
          (void)ReadChannel(ch, payload, raw);
        }
      } catch (const std::invalid_argument& e) {
        // Malformed fuzzed .bfbs schemas are expected to throw
        // invalid_argument.
        (void)e;
      }
    }
    std::array<std::uint64_t, kDriverStationChannelCount> ds{};
    (void)ReadDriverStation(payload, ds);
  }
}

// REQ-OPS-41, REQ-OPS-42: scalar-array expansion is bounded per topic even
// when `options.truncate` is true or `options.keep` rejects every channel, so
// a crafted `.bfbs` cannot spin through millions of scalar elements.
TEST(TelemetryChannels, ScalarArrayExpansionIsBoundedUnderTruncateAndExclude) {
  using reflection::BaseType;
  // Single huge scalar array: [double: 65535].
  const std::string single_huge =
      CraftSchema({{{BaseType::Array, BaseType::Double, -1, 65535}}},
                  {65535 * static_cast<std::int32_t>(sizeof(double))});
  // Nested struct array whose total scalar elements exceed the per-topic
  // element cap while staying well under kMaxTopicStructs: 200 * 100 = 20000.
  const std::string nested_huge =
      CraftSchema({{{BaseType::Array, BaseType::Obj, 1, 200}},
                   {{BaseType::Array, BaseType::Double, -1, 100}}},
                  {200 * 100 * static_cast<std::int32_t>(sizeof(double)),
                   100 * static_cast<std::int32_t>(sizeof(double))});

  for (const auto& [label, bfbs] :
       {std::pair{"single [double:65535]", &single_huge},
        std::pair{"nested 200x[double:100]", &nested_huge}}) {
    SCOPED_TRACE(label);
    {
      FlattenOptions opts;
      opts.truncate = true;
      try {
        FlattenTopic("/dos/state", "t.o00", *bfbs, opts);
        ADD_FAILURE() << "accepted unbounded scalar array under truncate=true";
      } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string{error.what()}.find("/dos/state"),
                  std::string::npos)
            << error.what();
      }
    }
    {
      FlattenOptions opts;
      opts.keep = [](std::string_view) { return false; };
      try {
        FlattenTopic("/dos/state", "t.o00", *bfbs, opts);
        ADD_FAILURE() << "accepted unbounded scalar array under keep=false";
      } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string{error.what()}.find("/dos/state"),
                  std::string::npos)
            << error.what();
      }
    }
  }
}

// REQ-OPS-41, REQ-OPS-42: a crafted `.bfbs` with `type.index() >= 0` on a
// Float, Double, or Bool field must not attach enum labels or drop the numeric
// field's unit suffix; integer fields still receive enum labels.
TEST(TelemetryChannels, NonIntegerFieldsIgnoreEnumTypeIndex) {
  flatbuffers::FlatBufferBuilder fbb;
  auto make_field = [&](const char* name, reflection::BaseType base,
                        std::int32_t index, std::uint16_t id,
                        std::uint16_t offset) {
    const auto type = reflection::CreateType(
        fbb, base, reflection::BaseType::None, index, 0, 1, 0);
    return reflection::CreateFieldDirect(fbb, name, type, id, offset);
  };
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      make_field("dist_m", reflection::BaseType::Double, 0, 0, 0),
      make_field("speed_mps", reflection::BaseType::Float, 0, 1, 8),
      make_field("alert_error_fault", reflection::BaseType::Bool, 0, 2, 12),
      make_field("mode", reflection::BaseType::UByte, 0, 3, 13),
  };
  const auto obj =
      reflection::CreateObjectDirect(fbb, "t.Crafted", &fields, true, 8, 16);
  std::vector<flatbuffers::Offset<reflection::Object>> objects{obj};

  std::vector<flatbuffers::Offset<reflection::EnumVal>> vals{
      reflection::CreateEnumValDirect(fbb, "OFF", 0),
      reflection::CreateEnumValDirect(fbb, "ON", 1),
  };
  const auto enum_type =
      reflection::CreateType(fbb, reflection::BaseType::UByte,
                             reflection::BaseType::None, -1, 0, 1, 0);
  const auto enum_def =
      reflection::CreateEnumDirect(fbb, "t.Mode", &vals, false, enum_type);
  std::vector<flatbuffers::Offset<reflection::Enum>> enums{enum_def};
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  const std::string bfbs{reinterpret_cast<const char*>(fbb.GetBufferPointer()),
                         fbb.GetSize()};

  const std::vector<Channel> channels =
      FlattenTopic("/demo/status", "t.Crafted", bfbs);
  ASSERT_EQ(channels.size(), 4u);

  EXPECT_EQ(channels[0].name, "demo/status/dist_m");
  EXPECT_EQ(channels[0].unit, "m");
  EXPECT_TRUE(channels[0].labels.empty());

  EXPECT_EQ(channels[1].name, "demo/status/speed_mps");
  EXPECT_EQ(channels[1].unit, "m/s");
  EXPECT_TRUE(channels[1].labels.empty());

  EXPECT_EQ(channels[2].name, "demo/status/alert_error_fault");
  EXPECT_EQ(channels[2].unit, "");
  EXPECT_TRUE(channels[2].labels.empty());
  EXPECT_EQ(channels[2].alert, Talos::Telemetry::AlertLevel_Error);

  EXPECT_EQ(channels[3].name, "demo/status/mode");
  EXPECT_EQ(channels[3].unit, "");
  EXPECT_EQ(channels[3].labels, (std::vector<std::string>{"OFF", "ON"}));
}

// REQ-OPS-42: FlattenOptions::max_metadata_bytes bounds cumulative channel
// metadata bytes (names, units, enum labels, and per-channel/per-label storage)
// during recursive flattening, stopping cleanly with a clear error when
// exceeded while allowing schemas within budget.
TEST(TelemetryChannels, MetadataByteBudgetBoundsFlattening) {
  const auto total_metadata_bytes = [](const std::vector<Channel>& channels) {
    std::size_t total = 0;
    for (const Channel& ch : channels) total += ChannelMetadataBytes(ch);
    return total;
  };

  // 1. Exact boundary on a real schema.
  {
    const schema::Identity identity = schema::Of<schema_test::Mixed>();
    const std::vector<Channel> baseline =
        FlattenTopic("/demo/state", identity.name, identity.bfbs);
    ASSERT_FALSE(baseline.empty());
    const std::size_t exact = total_metadata_bytes(baseline);

    FlattenOptions at_budget;
    at_budget.max_metadata_bytes = exact;
    const std::vector<Channel> allowed =
        FlattenTopic("/demo/state", identity.name, identity.bfbs, at_budget);
    ASSERT_EQ(allowed.size(), baseline.size());
    for (std::size_t i = 0; i < baseline.size(); ++i) {
      EXPECT_EQ(allowed[i].name, baseline[i].name);
    }

    FlattenOptions under_budget;
    under_budget.max_metadata_bytes = exact - 1;
    try {
      (void)FlattenTopic("/demo/state", identity.name, identity.bfbs,
                         under_budget);
      ADD_FAILURE() << "accepted schema past max_metadata_bytes";
    } catch (const std::invalid_argument& error) {
      const std::string msg = error.what();
      EXPECT_NE(msg.find("/demo/state"), std::string::npos) << msg;
      EXPECT_NE(msg.find("metadata"), std::string::npos) << msg;
    }
  }

  // 2. Deeply nested structs with long field names stop cleanly when cumulative
  // metadata exceeds max_metadata_bytes, even when truncate is true.
  {
    flatbuffers::FlatBufferBuilder fbb;
    constexpr std::uint16_t kLeafCount = 8;
    constexpr std::int32_t kLeafBytes =
        static_cast<std::int32_t>(kLeafCount * sizeof(double));
    const std::string long_segment(128, 'a');
    std::vector<flatbuffers::Offset<reflection::Object>> objects;
    for (std::int32_t i = 0; i < 4; ++i) {
      const flatbuffers::Offset<reflection::Type> ftype =
          i < 3 ? reflection::CreateType(fbb, reflection::BaseType::Obj,
                                         reflection::BaseType::None, i + 1, 0,
                                         1, 0)
                : reflection::CreateType(fbb, reflection::BaseType::Array,
                                         reflection::BaseType::Double, -1,
                                         kLeafCount, 8, 8);
      const std::string fname = i < 3 ? long_segment : long_segment + "_m";
      std::vector<flatbuffers::Offset<reflection::Field>> fields{
          reflection::CreateFieldDirect(fbb, fname.c_str(), ftype, 0, 0)};
      char obj_name[32];
      std::snprintf(obj_name, sizeof obj_name, "t.n%02d", i);
      objects.push_back(reflection::CreateObjectDirect(fbb, obj_name, &fields,
                                                       true, 8, kLeafBytes));
    }
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};

    const std::vector<Channel> baseline =
        FlattenTopic("/nested/state", "t.n00", bfbs);
    ASSERT_EQ(baseline.size(), kLeafCount);
    const std::size_t exact = total_metadata_bytes(baseline);
    ASSERT_GT(exact, 4096u);

    FlattenOptions at_budget;
    at_budget.max_metadata_bytes = exact;
    EXPECT_EQ(FlattenTopic("/nested/state", "t.n00", bfbs, at_budget).size(),
              kLeafCount);

    for (const bool truncate : {false, true}) {
      FlattenOptions over_budget;
      over_budget.max_metadata_bytes = 2048;
      over_budget.truncate = truncate;
      try {
        (void)FlattenTopic("/nested/state", "t.n00", bfbs, over_budget);
        ADD_FAILURE() << "accepted nested schema past max_metadata_bytes";
      } catch (const std::invalid_argument& error) {
        const std::string msg = error.what();
        EXPECT_NE(msg.find("/nested/state"), std::string::npos) << msg;
        EXPECT_NE(msg.find("metadata"), std::string::npos) << msg;
      }
    }
  }

  // 3. Enum label storage and label text count against max_metadata_bytes.
  {
    flatbuffers::FlatBufferBuilder fbb;
    const auto ftype =
        reflection::CreateType(fbb, reflection::BaseType::UByte,
                               reflection::BaseType::None, 0, 0, 1, 0);
    std::vector<flatbuffers::Offset<reflection::Field>> fields{
        reflection::CreateFieldDirect(fbb, "mode", ftype, 0, 0)};
    std::vector<flatbuffers::Offset<reflection::Object>> objects{
        reflection::CreateObjectDirect(fbb, "t.EnumStruct", &fields, true, 1,
                                       1)};
    std::vector<flatbuffers::Offset<reflection::EnumVal>> vals;
    vals.reserve(64);
    for (std::int64_t v = 0; v < 64; ++v) {
      const std::string label =
          "v" + std::to_string(v) + "_" + std::string(60, 'x');
      vals.push_back(reflection::CreateEnumValDirect(fbb, label.c_str(), v));
    }
    const auto enum_type =
        reflection::CreateType(fbb, reflection::BaseType::UByte,
                               reflection::BaseType::None, -1, 0, 1, 0);
    std::vector<flatbuffers::Offset<reflection::Enum>> enums{
        reflection::CreateEnumDirect(fbb, "t.BigEnum", &vals, false,
                                     enum_type)};
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};

    const std::vector<Channel> baseline =
        FlattenTopic("/enum/state", "t.EnumStruct", bfbs);
    ASSERT_EQ(baseline.size(), 1u);
    ASSERT_EQ(baseline[0].labels.size(), 64u);
    const std::size_t exact = total_metadata_bytes(baseline);

    FlattenOptions at_budget;
    at_budget.max_metadata_bytes = exact;
    EXPECT_EQ(
        FlattenTopic("/enum/state", "t.EnumStruct", bfbs, at_budget).size(),
        1u);

    FlattenOptions under_budget;
    under_budget.max_metadata_bytes = exact - 1;
    try {
      (void)FlattenTopic("/enum/state", "t.EnumStruct", bfbs, under_budget);
      ADD_FAILURE() << "accepted enum schema past max_metadata_bytes";
    } catch (const std::invalid_argument& error) {
      const std::string msg = error.what();
      EXPECT_NE(msg.find("/enum/state"), std::string::npos) << msg;
      EXPECT_NE(msg.find("metadata"), std::string::npos) << msg;
    }
  }

  // 4. Default kMaxTopicMetadataBytes stops adversarial expansion in both
  // FlattenTopic and EnvelopeChannels even when channel/element/depth counts
  // are well below their caps.
  {
    flatbuffers::FlatBufferBuilder fbb;
    constexpr std::uint16_t kCount = 600;
    const std::string huge_field = std::string(4096, 'x') + "_m";
    const auto ftype =
        reflection::CreateType(fbb, reflection::BaseType::Array,
                               reflection::BaseType::Double, -1, kCount, 8, 8);
    std::vector<flatbuffers::Offset<reflection::Field>> fields{
        reflection::CreateFieldDirect(fbb, huge_field.c_str(), ftype, 0, 0)};
    std::vector<flatbuffers::Offset<reflection::Object>> objects{
        reflection::CreateObjectDirect(
            fbb, "t.HugeMeta", &fields, true, 8,
            static_cast<std::int32_t>(kCount * sizeof(double)))};
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};

    try {
      (void)FlattenTopic("/huge/state", "t.HugeMeta", bfbs);
      ADD_FAILURE() << "FlattenTopic accepted schema past default metadata cap";
    } catch (const std::invalid_argument& error) {
      const std::string msg = error.what();
      EXPECT_NE(msg.find("/huge/state"), std::string::npos) << msg;
      EXPECT_NE(msg.find("metadata"), std::string::npos) << msg;
    }

    try {
      (void)EnvelopeChannels("/huge/target/teleop", "t.HugeMeta", bfbs);
      ADD_FAILURE()
          << "EnvelopeChannels accepted schema past default metadata cap";
    } catch (const std::invalid_argument& error) {
      const std::string msg = error.what();
      EXPECT_NE(msg.find("/huge/target/teleop"), std::string::npos) << msg;
      EXPECT_NE(msg.find("metadata"), std::string::npos) << msg;
    }
  }
}

// REQ-OPS-42: empty or malformed topic and field names (slashes, embedded NULs)
// are refused cleanly rather than emitting corrupt channel paths.
TEST(TelemetryChannels, EmptyOrMalformedTopicAndFieldNamesAreRefused) {
  const schema::Identity identity = schema::Of<schema_test::Mixed>();
  const std::array<std::string_view, 6> bad_topics = {
      "",
      "/",
      "//demo/state",
      "/demo/state/",
      "/demo//state",
      std::string_view{"/demo\0/state", 12},
  };
  for (const std::string_view bad_topic : bad_topics) {
    EXPECT_THROW((void)FlattenTopic(bad_topic, identity.name, identity.bfbs),
                 std::invalid_argument);
    EXPECT_THROW(
        (void)EnvelopeChannels(bad_topic, identity.name, identity.bfbs),
        std::invalid_argument);
  }

  const std::array<std::string_view, 3> bad_fields = {
      "",
      "bad/name",
      std::string_view{"bad\0name", 8},
  };
  for (const std::string_view bad_field : bad_fields) {
    flatbuffers::FlatBufferBuilder fbb;
    const auto ftype =
        reflection::CreateType(fbb, reflection::BaseType::Double,
                               reflection::BaseType::None, -1, 0, 8, 0);
    const auto fname = fbb.CreateString(bad_field.data(), bad_field.size());
    std::vector<flatbuffers::Offset<reflection::Field>> fields{
        reflection::CreateField(fbb, fname, ftype, 0, 0)};
    std::vector<flatbuffers::Offset<reflection::Object>> objects{
        reflection::CreateObjectDirect(fbb, "t.BadField", &fields, true, 8, 8)};
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};

    try {
      (void)FlattenTopic("/crafted/state", "t.BadField", bfbs);
      ADD_FAILURE() << "FlattenTopic accepted malformed field name";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find("/crafted/state"),
                std::string::npos)
          << error.what();
    }
    try {
      (void)EnvelopeChannels("/crafted/target/teleop", "t.BadField", bfbs);
      ADD_FAILURE() << "EnvelopeChannels accepted malformed field name";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find("/crafted/target/teleop"),
                std::string::npos)
          << error.what();
    }
  }
}

// REQ-DEV-53, REQ-DEV-54: /sim/state/chassis, /sim/state/vision, and
// /sim/state/wheels flatten with pinned channel names, display units, byte
// offsets, and values read back through ReadChannel.
TEST(TelemetryChannels, SimChassisVisionAndWheelsFlattenWithPinnedOffsets) {
  using reflection::BaseType;

  // 1. sim::ChassisPose on /sim/state/chassis (13 channels, 104 B).
  {
    const schema::Identity identity = schema::Of<sim::ChassisPose>();
    const std::vector<Channel> channels =
        FlattenTopic(sim::topics::kChassis, identity.name, identity.bfbs);
    const struct {
      const char* name;
      const char* unit;
      std::size_t offset;
      BaseType base;
      double expected;
    } kExpected[] = {
        {"sim/state/chassis/sample_time_ns", "ns", 0, BaseType::ULong, 777.0},
        {"sim/state/chassis/x_m", "m", 8, BaseType::Double, 1.5},
        {"sim/state/chassis/y_m", "m", 16, BaseType::Double, -2.25},
        {"sim/state/chassis/z_m", "m", 24, BaseType::Double, 0.15},
        {"sim/state/chassis/roll_rad", "rad", 32, BaseType::Double, 0.05},
        {"sim/state/chassis/pitch_rad", "rad", 40, BaseType::Double, -0.08},
        {"sim/state/chassis/yaw_rad", "rad", 48, BaseType::Double, 1.2},
        {"sim/state/chassis/vx_mps", "m/s", 56, BaseType::Double, 2.0},
        {"sim/state/chassis/vy_mps", "m/s", 64, BaseType::Double, -0.5},
        {"sim/state/chassis/vz_mps", "m/s", 72, BaseType::Double, 0.25},
        {"sim/state/chassis/wx_radps", "rad/s", 80, BaseType::Double, 0.1},
        {"sim/state/chassis/wy_radps", "rad/s", 88, BaseType::Double, -0.2},
        {"sim/state/chassis/wz_radps", "rad/s", 96, BaseType::Double, 0.6},
    };
    ASSERT_EQ(channels.size(), std::size(kExpected));
    const sim::ChassisPose msg{777, 1.5,  -2.25, 0.15, 0.05, -0.08, 1.2,
                               2.0, -0.5, 0.25,  0.1,  -0.2, 0.6};
    const std::span<const std::byte> bytes = std::as_bytes(std::span{&msg, 1});
    for (std::size_t i = 0; i < channels.size(); ++i) {
      SCOPED_TRACE(kExpected[i].name);
      EXPECT_EQ(channels[i].name, kExpected[i].name);
      EXPECT_EQ(channels[i].unit, kExpected[i].unit);
      EXPECT_EQ(channels[i].offset, kExpected[i].offset);
      EXPECT_EQ(channels[i].base, kExpected[i].base);
      std::uint64_t raw = 0;
      ASSERT_TRUE(ReadChannel(channels[i], bytes, raw));
      if (kExpected[i].base == BaseType::ULong) {
        EXPECT_EQ(raw, 777u);
      } else {
        EXPECT_DOUBLE_EQ(DoubleFromRaw(raw), kExpected[i].expected);
      }
    }
  }

  // 2. sim::VisionVisibility on /sim/state/vision (19 channels, 112 B).
  {
    const schema::Identity identity = schema::Of<sim::VisionVisibility>();
    const std::vector<Channel> channels =
        FlattenTopic(sim::topics::kVision, identity.name, identity.bfbs);
    ASSERT_EQ(channels.size(), 19u);
    sim::VisionVisibility msg{};
    msg.mutate_sample_time_ns(999);
    msg.mutate_camera_count(2);
    msg.mutate_tag_count(16);
    msg.mutable_camera_id()->Mutate(0, 10);
    msg.mutable_camera_id()->Mutate(1, 20);
    msg.mutable_visible_tag_mask()->Mutate(0, 0xA5ULL);
    msg.mutable_visible_tag_mask()->Mutate(7, 0xFF00ULL);
    const std::span<const std::byte> bytes = std::as_bytes(std::span{&msg, 1});
    EXPECT_EQ(channels[0].name, "sim/state/vision/sample_time_ns");
    EXPECT_EQ(channels[0].unit, "ns");
    EXPECT_EQ(channels[0].offset, 0u);
    EXPECT_EQ(channels[1].name, "sim/state/vision/camera_count");
    EXPECT_EQ(channels[1].offset, 8u);
    EXPECT_EQ(channels[2].name, "sim/state/vision/tag_count");
    EXPECT_EQ(channels[2].offset, 12u);
    EXPECT_EQ(channels[3].name, "sim/state/vision/camera_id/0");
    EXPECT_EQ(channels[3].offset, 16u);
    EXPECT_EQ(channels[11].name, "sim/state/vision/visible_tag_mask/0");
    EXPECT_EQ(channels[11].offset, 48u);
    EXPECT_EQ(channels[18].name, "sim/state/vision/visible_tag_mask/7");
    EXPECT_EQ(channels[18].offset, 104u);
    std::uint64_t raw = 0;
    ASSERT_TRUE(ReadChannel(channels[0], bytes, raw));
    EXPECT_EQ(raw, 999u);
    ASSERT_TRUE(ReadChannel(channels[3], bytes, raw));
    EXPECT_EQ(raw, 10u);
    ASSERT_TRUE(ReadChannel(channels[11], bytes, raw));
    EXPECT_EQ(raw, 0xA5u);
    ASSERT_TRUE(ReadChannel(channels[18], bytes, raw));
    EXPECT_EQ(raw, 0xFF00u);
  }

  // 3. sim::WheelContacts on /sim/state/wheels (34 channels, 144 B).
  {
    const schema::Identity identity = schema::Of<sim::WheelContacts>();
    const std::vector<Channel> channels =
        FlattenTopic(sim::topics::kWheels, identity.name, identity.bfbs);
    ASSERT_EQ(channels.size(), 34u);
    sim::WheelContacts msg{};
    msg.mutate_sample_time_ns(12345);
    msg.mutate_wheel_count(4);
    msg.mutable_steer_rad()->Mutate(0, 0.5f);
    msg.mutable_wheel_speed_rps()->Mutate(1, 12.25f);
    msg.mutable_normal_force_n()->Mutate(2, 135.5f);
    msg.mutable_slip_mps()->Mutate(3, 0.75f);
    const std::span<const std::byte> bytes = std::as_bytes(std::span{&msg, 1});
    EXPECT_EQ(channels[0].name, "sim/state/wheels/sample_time_ns");
    EXPECT_EQ(channels[0].unit, "ns");
    EXPECT_EQ(channels[0].offset, 0u);
    EXPECT_EQ(channels[1].name, "sim/state/wheels/wheel_count");
    EXPECT_EQ(channels[1].offset, 8u);
    EXPECT_EQ(channels[2].name, "sim/state/wheels/steer_rad/0");
    EXPECT_EQ(channels[2].unit, "rad");
    EXPECT_EQ(channels[2].offset, 12u);
    EXPECT_EQ(channels[10].name, "sim/state/wheels/wheel_speed_rps/0");
    EXPECT_EQ(channels[10].unit, "rot/s");
    EXPECT_EQ(channels[10].offset, 44u);
    EXPECT_EQ(channels[18].name, "sim/state/wheels/normal_force_n/0");
    EXPECT_EQ(channels[18].unit, "N");
    EXPECT_EQ(channels[18].offset, 76u);
    EXPECT_EQ(channels[26].name, "sim/state/wheels/slip_mps/0");
    EXPECT_EQ(channels[26].unit, "m/s");
    EXPECT_EQ(channels[26].offset, 108u);
    std::uint64_t raw = 0;
    ASSERT_TRUE(ReadChannel(channels[2], bytes, raw));
    EXPECT_DOUBLE_EQ(DoubleFromRaw(raw), 0.5);
    ASSERT_TRUE(ReadChannel(channels[11], bytes, raw));
    EXPECT_DOUBLE_EQ(DoubleFromRaw(raw), 12.25);
    ASSERT_TRUE(ReadChannel(channels[20], bytes, raw));
    EXPECT_DOUBLE_EQ(DoubleFromRaw(raw), 135.5);
    ASSERT_TRUE(ReadChannel(channels[29], bytes, raw));
    EXPECT_DOUBLE_EQ(DoubleFromRaw(raw), 0.75);
  }
}

// REQ-CONTRACT-03, REQ-OPS-22: ReadDriverStation decodes the 12 FMS/DS header
// channels and all 6 raw joysticks (connected, buttons bitmask, axes, and
// sign-extended POVs), marks disconnected ports and out-of-range axes/POVs
// absent via `present`, and rejects truncated packets, non-finite floats, and
// malformed wire fields.
TEST(TelemetryChannels,
     ReadDriverStationParsesFmsHeaderWithPopulatedJoysticksAndRejectsBad) {
  const std::vector<Channel> ds_channels = DriverStationChannels();
  ASSERT_EQ(ds_channels.size(), kDriverStationChannelCount);
  EXPECT_EQ(ds_channels[kDriverStationFmsChannelCount].name,
            "hw/state/driver_station/joysticks/0/connected");
  EXPECT_EQ(ds_channels[kDriverStationFmsChannelCount +
                        kDriverStationJoystickButtonsOffset]
                .name,
            "hw/state/driver_station/joysticks/0/buttons");
  EXPECT_EQ(ds_channels[kDriverStationFmsChannelCount +
                        kDriverStationJoystickAxesOffset]
                .name,
            "hw/state/driver_station/joysticks/0/axes/0");
  EXPECT_EQ(ds_channels[kDriverStationFmsChannelCount +
                        kDriverStationJoystickPovsOffset]
                .name,
            "hw/state/driver_station/joysticks/0/povs/0");
  EXPECT_EQ(ds_channels.back().name,
            "hw/state/driver_station/joysticks/5/povs/3");

  driver_station::DriverStationData data{};
  data.sample_time_us = 123'456'789;
  data.mode_since_us = 12'345;
  data.boot_id = 0xCAFEBABEull;
  data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                   driver_station::kTeleop | driver_station::kFmsAttached;
  data.fms.alliance = driver_station::Alliance::kBlue;
  data.fms.station = 3;
  data.fms.match_type = driver_station::MatchType::kElimination;
  data.fms.match_number = 42;
  data.fms.replay_number = 1;
  data.fms.match_time_s = 87.25f;
  std::snprintf(data.fms.game_specific_message,
                sizeof(data.fms.game_specific_message), "RLR");
  std::snprintf(data.fms.event_name, sizeof(data.fms.event_name), "2026test");
  for (std::size_t i = 0; i < driver_station::kMaxJoysticks; ++i) {
    auto& stick = data.joysticks[i];
    stick.connected = true;
    stick.axis_count = static_cast<std::uint8_t>(driver_station::kMaxAxes);
    stick.button_count = 32;
    stick.pov_count = static_cast<std::uint8_t>(driver_station::kMaxPovs);
    stick.buttons = 0xA5A50000u | static_cast<std::uint32_t>(i);
    for (std::size_t a = 0; a < driver_station::kMaxAxes; ++a) {
      stick.axes[a] = static_cast<float>(a) * 0.125f - 0.5f;
    }
    for (std::size_t p = 0; p < driver_station::kMaxPovs; ++p) {
      stick.povs[p] =
          p == 0 ? std::int16_t{-1} : static_cast<std::int16_t>(p * 90);
    }
    std::snprintf(stick.name, sizeof(stick.name), "stick_%zu", i);
  }

  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  ASSERT_GT(packet.size, 200u);
  const std::span<const std::byte> packet_bytes =
      std::as_bytes(std::span{&packet, 1});
  std::array<std::uint64_t, kDriverStationChannelCount> raw{};
  std::array<std::uint8_t, kDriverStationChannelCount> present{};
  ASSERT_TRUE(ReadDriverStation(packet_bytes, raw, &present));
  for (std::size_t i = 0; i < present.size(); ++i) {
    EXPECT_EQ(present[i], 1u) << ds_channels[i].name;
  }
  EXPECT_EQ(raw[0], 1u);  // connected
  EXPECT_EQ(raw[1], 1u);  // enabled
  EXPECT_EQ(raw[2], 0u);  // autonomous
  EXPECT_EQ(raw[3], 1u);  // teleop
  EXPECT_EQ(raw[4], 0u);  // test
  EXPECT_EQ(raw[5], 0u);  // estop
  EXPECT_EQ(raw[6], 1u);  // fms_attached
  EXPECT_EQ(raw[7],
            static_cast<std::uint64_t>(driver_station::Alliance::kBlue));
  EXPECT_DOUBLE_EQ(DoubleFromRaw(raw[8]), 87.25);
  EXPECT_EQ(raw[9], 42u);  // match_number
  EXPECT_EQ(raw[10], static_cast<std::uint64_t>(
                         driver_station::MatchType::kElimination));
  EXPECT_EQ(raw[11], 3u);  // station
  for (std::size_t port = 0; port < driver_station::kMaxJoysticks; ++port) {
    const std::size_t base = kDriverStationFmsChannelCount +
                             port * kDriverStationJoystickChannelCount;
    EXPECT_EQ(raw[base + kDriverStationJoystickConnectedOffset], 1u);
    EXPECT_EQ(raw[base + kDriverStationJoystickButtonsOffset],
              0xA5A50000u | static_cast<std::uint32_t>(port));
    for (std::size_t a = 0; a < driver_station::kMaxAxes; ++a) {
      EXPECT_DOUBLE_EQ(
          DoubleFromRaw(raw[base + kDriverStationJoystickAxesOffset + a]),
          static_cast<double>(static_cast<float>(a) * 0.125f - 0.5f));
    }
    EXPECT_EQ(
        static_cast<std::int64_t>(raw[base + kDriverStationJoystickPovsOffset]),
        -1);
    for (std::size_t p = 1; p < driver_station::kMaxPovs; ++p) {
      EXPECT_EQ(static_cast<std::int64_t>(
                    raw[base + kDriverStationJoystickPovsOffset + p]),
                static_cast<std::int64_t>(p * 90));
    }
  }

  // Partially populated & disconnected ports: disconnected ports report only
  // connected=0; connected ports mark axes/POVs past their counts absent.
  {
    driver_station::DriverStationData partial{};
    partial.fms.flags = driver_station::kDsAttached | driver_station::kTeleop;
    partial.joysticks[0].connected = true;
    partial.joysticks[0].axis_count = 6;
    partial.joysticks[0].button_count = 10;
    partial.joysticks[0].pov_count = 1;
    partial.joysticks[0].buttons = 0x2Au;
    partial.joysticks[0].axes[0] = -0.75f;
    partial.joysticks[0].axes[5] = 1.0f;
    partial.joysticks[0].povs[0] = -1;
    hardware::Packet partial_pkt{};
    partial_pkt.size = static_cast<std::uint32_t>(
        driver_station::Encode(partial, partial_pkt.data));
    ASSERT_TRUE(ReadDriverStation(std::as_bytes(std::span{&partial_pkt, 1}),
                                  raw, &present));
    const std::size_t p0 = kDriverStationFmsChannelCount;
    EXPECT_EQ(present[p0 + kDriverStationJoystickConnectedOffset], 1u);
    EXPECT_EQ(raw[p0 + kDriverStationJoystickConnectedOffset], 1u);
    EXPECT_EQ(present[p0 + kDriverStationJoystickButtonsOffset], 1u);
    EXPECT_EQ(raw[p0 + kDriverStationJoystickButtonsOffset], 0x2Au);
    EXPECT_EQ(present[p0 + kDriverStationJoystickAxesOffset + 0], 1u);
    EXPECT_DOUBLE_EQ(
        DoubleFromRaw(raw[p0 + kDriverStationJoystickAxesOffset + 0]), -0.75);
    EXPECT_EQ(present[p0 + kDriverStationJoystickAxesOffset + 5], 1u);
    EXPECT_DOUBLE_EQ(
        DoubleFromRaw(raw[p0 + kDriverStationJoystickAxesOffset + 5]), 1.0);
    EXPECT_EQ(present[p0 + kDriverStationJoystickAxesOffset + 6], 0u);
    EXPECT_EQ(present[p0 + kDriverStationJoystickPovsOffset + 0], 1u);
    EXPECT_EQ(static_cast<std::int64_t>(
                  raw[p0 + kDriverStationJoystickPovsOffset + 0]),
              -1);
    EXPECT_EQ(present[p0 + kDriverStationJoystickPovsOffset + 1], 0u);

    const std::size_t p1 =
        kDriverStationFmsChannelCount + kDriverStationJoystickChannelCount;
    EXPECT_EQ(present[p1 + kDriverStationJoystickConnectedOffset], 1u);
    EXPECT_EQ(raw[p1 + kDriverStationJoystickConnectedOffset], 0u);
    EXPECT_EQ(present[p1 + kDriverStationJoystickButtonsOffset], 0u);
    EXPECT_EQ(present[p1 + kDriverStationJoystickAxesOffset + 0], 0u);
    EXPECT_EQ(present[p1 + kDriverStationJoystickPovsOffset + 0], 0u);
  }

  // Non-finite match_time_s (NaN at wire offset 34..37) must be rejected.
  {
    hardware::Packet bad = packet;
    constexpr std::size_t kMatchTimeOffset = 34;
    bad.data[kMatchTimeOffset + 0] = 0x00;
    bad.data[kMatchTimeOffset + 1] = 0x00;
    bad.data[kMatchTimeOffset + 2] = 0xC0;
    bad.data[kMatchTimeOffset + 3] = 0x7F;
    EXPECT_FALSE(ReadDriverStation(std::as_bytes(std::span{&bad, 1}), raw));
  }
  // Non-finite joystick axis (NaN in port 0 axis 0) must be rejected.
  {
    driver_station::DriverStationData one_stick{};
    one_stick.joysticks[0].connected = true;
    one_stick.joysticks[0].axis_count = 1;
    hardware::Packet bad{};
    bad.size =
        static_cast<std::uint32_t>(driver_station::Encode(one_stick, bad.data));
    // Fixed header (40) + connected(1) + axis_count(1) + button_count(1) +
    // pov_count(1) + buttons(4) = 48.
    constexpr std::size_t kPort0Axis0Offset =
        driver_station::kFixedEncodedSize + 8;
    bad.data[kPort0Axis0Offset + 0] = 0x00;
    bad.data[kPort0Axis0Offset + 1] = 0x00;
    bad.data[kPort0Axis0Offset + 2] = 0xC0;
    bad.data[kPort0Axis0Offset + 3] = 0x7F;
    EXPECT_FALSE(ReadDriverStation(std::as_bytes(std::span{&bad, 1}), raw));
  }
  // Out-of-range game_specific_message length (>= kMaxGameMessageLength).
  {
    hardware::Packet bad = packet;
    constexpr std::size_t kGameMsgLenOffset = 38;
    bad.data[kGameMsgLenOffset] =
        static_cast<std::uint8_t>(driver_station::kMaxGameMessageLength);
    EXPECT_FALSE(ReadDriverStation(std::as_bytes(std::span{&bad, 1}), raw));
  }
  // Payload size shorter than minimum valid encoded DriverStationData.
  {
    hardware::Packet bad = packet;
    bad.size = static_cast<std::uint32_t>(driver_station::kFixedEncodedSize +
                                          driver_station::kMaxJoysticks - 1);
    EXPECT_FALSE(ReadDriverStation(std::as_bytes(std::span{&bad, 1}), raw));
  }
}

}  // namespace
}  // namespace talos::telemetry
