#include "studio/bridge/telemetry.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "studio/bridge/tests/telemetry_test_support.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio {
namespace {

using talos::telemetry::AlertLevel;
using talos::telemetry::ChannelDef;
using talos::telemetry::PageHeader;
using talos::telemetry::RawFromDouble;
using telemetry_test::DictionaryPages;
using telemetry_test::IngestAll;
using telemetry_test::kBeyondDouble;
using telemetry_test::kDefaultChassisXM;
using telemetry_test::kDefaultChassisYawRad;
using telemetry_test::kDefaultChassisYM;
using telemetry_test::kDictionaryId;
using telemetry_test::kMsNs;
using telemetry_test::kSecNs;
using telemetry_test::kSmallChannelCount;
using telemetry_test::kStream;
using telemetry_test::Mirror;
using telemetry_test::SmallDictionary;
using telemetry_test::SmallState;
using telemetry_test::SmallTick;
using telemetry_test::TickPages;

TEST(TelemetryJson, SelfDescribesTheLatestTick) {
  const TelemetryState state = SmallState();
  ASSERT_TRUE(state.has_dictionary);
  ASSERT_TRUE(state.has_frame);

  constexpr std::int64_t kQueryNowNs = kSecNs + 250 * kMsNs;
  const std::string json = TelemetryJson(state, kQueryNowNs);
  EXPECT_NE(json.find("\"kind\":\"talos.telemetry\""), std::string::npos);
  EXPECT_NE(json.find("\"version\":3"), std::string::npos);
  // uint64 past 2^53 survives as a decimal string.
  EXPECT_NE(json.find("\"stream_id\":\"9007199254740993\""), std::string::npos);
  EXPECT_NE(json.find("\"sequence_id\":\"7\""), std::string::npos);
  EXPECT_NE(json.find("\"dictionary_id\":4242"), std::string::npos);
  EXPECT_NE(json.find("\"age_ms\":250"), std::string::npos);
  EXPECT_NE(json.find("\"x\":1.5"), std::string::npos);
  EXPECT_NE(json.find("\"drive/velocity\":{\"value\":0.75,\"unit\":\"m/s\"}"),
            std::string::npos);
  // A unitless channel still carries "unit", so readers never branch on it.
  EXPECT_NE(json.find("\"pose/valid\":{\"value\":1,\"unit\":\"\"}"),
            std::string::npos);
  // An integer channel past 2^53 keeps every digit.
  EXPECT_NE(json.find("\"hw/status/clock_boot_id\":{\"value\":"
                      "\"9007199254740993\""),
            std::string::npos)
      << json;
}

TEST(TelemetryJson, AbsentLeavesAsNullAndEnumLabelsOnlyInRange) {
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(SmallDictionary())));
  // drive/velocity absent this tick.
  ASSERT_TRUE(
      IngestAll(state, TickPages(kSmallChannelCount, 7, {1, 2}, {1, 1})));
  std::string json = TelemetryJson(state, 0);
  EXPECT_NE(json.find("\"drive/velocity\":{\"value\":null,"),
            std::string::npos);
  EXPECT_NE(json.find("\"intake/inhibit\":{\"value\":1,\"unit\":\"\","
                      "\"label\":\"TARGET_STALE\"}"),
            std::string::npos);

  // Out of range: a number with no invented label.
  const TelemetryState out_of_range = SmallState(1.0, 9);
  json = TelemetryJson(out_of_range, 0);
  EXPECT_NE(json.find("\"intake/inhibit\":{\"value\":9,\"unit\":\"\"}"),
            std::string::npos);
  EXPECT_EQ(json.find("\"label\""), std::string::npos);
}

TEST(TelemetryJson, ValuePagesWithoutTheirDictionaryAreNotUsable) {
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, SmallTick(1.0, 0)));
  EXPECT_FALSE(state.has_dictionary);
  EXPECT_FALSE(state.has_frame);
  // The dictionary for the same stream unlocks later ticks.
  ASSERT_TRUE(IngestAll(state, DictionaryPages(SmallDictionary())));
  ASSERT_TRUE(IngestAll(state, SmallTick(2.0, 0), 5));
  EXPECT_TRUE(state.has_frame);
  EXPECT_EQ(state.values[0], RawFromDouble(2.0));

  // A different dictionary invalidates the values decoded against the old
  // one; a repeat of the same dictionary does not.
  ASSERT_TRUE(IngestAll(state, DictionaryPages(SmallDictionary())));
  EXPECT_TRUE(state.has_frame);
  constexpr std::uint32_t kOtherDictId = 99;
  ASSERT_TRUE(IngestAll(
      state, DictionaryPages(SmallDictionary(), kStream, kOtherDictId)));
  EXPECT_FALSE(state.has_frame);
}

TEST(TelemetryJson, RejectsInvalidPagesWithoutChangingCachedState) {
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  constexpr std::uint64_t kOtherStream = 55;
  constexpr std::uint32_t kOtherDictId = 99;
  const std::vector<std::vector<std::string>> invalid{
      // The chassis is a pose the field view draws, never a reading.
      SmallTick(1.0, 0, nan), SmallTick(1.0, 0, infinity),
      // A bool carries 0 or 1.
      TickPages(kSmallChannelCount, 8, {2}, {2}),
      // A channel index past the dictionary.
      TickPages(kSmallChannelCount, 8, {4}, {1}),
      // A dictionary past the channel cap: no client could be sent a
      // keyframe of it whole.
      TickPages(talos::telemetry_wire::kMaxChannels + 1, 8, {0}, {1}),
      DictionaryPages(SmallDictionary("drive/velocity"), kOtherStream,
                      kOtherDictId),
      DictionaryPages(SmallDictionary("derived/spoof"), kOtherStream,
                      kOtherDictId)};
  for (const auto& pages : invalid) {
    TelemetryState state = SmallState();
    const std::string before = TelemetryJson(state, 10);
    EXPECT_FALSE(IngestAll(state, pages, 20));
    EXPECT_EQ(TelemetryJson(state, 10), before);
    ASSERT_TRUE(IngestAll(state, SmallTick(2.0, 0), 30));
    EXPECT_EQ(state.values[0], RawFromDouble(2.0));
  }
}

// A tick past one page reassembles channel by channel, and a tick missing a
// page (the reader was lapped) is never half-applied.
TEST(TelemetryPages, PagedTickReassemblesEveryChannel) {
  constexpr std::uint32_t kChannels = 300;
  std::vector<ChannelDef> dictionary;
  std::vector<std::uint32_t> channels;
  std::vector<std::uint64_t> values;
  for (std::uint32_t i = 0; i < kChannels; ++i) {
    dictionary.push_back({"test/state/channel_" + std::to_string(i),
                          "",
                          {},
                          Talos::Telemetry::ChannelKind_Int});
    channels.push_back(i);
    values.push_back(static_cast<std::uint64_t>(-std::int64_t{i}));
  }
  const auto pages = TickPages(kChannels, 1, channels, values);
  ASSERT_GE(pages.size(), 3u);
  for (const std::string& page : pages) {
    EXPECT_LE(page.size(), talos::telemetry_wire::kMaxValueFrameBytes);
  }

  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  ASSERT_TRUE(IngestAll(state, pages));
  ASSERT_TRUE(state.has_frame);
  EXPECT_EQ(state.values, values);
  EXPECT_EQ(state.present, std::vector<std::uint8_t>(kChannels, 1));

  // Tick 2 loses its middle page: tick 1 stays the latest, whole.
  std::vector<std::uint64_t> next(kChannels, 7);
  auto lapped = TickPages(kChannels, 2, channels, next);
  lapped.erase(lapped.begin() + 1);
  ASSERT_TRUE(IngestAll(state, lapped));
  EXPECT_EQ(state.sequence_id, 1u);
  EXPECT_EQ(state.values, values);
  EXPECT_EQ(state.incomplete_ticks, 1u);
}

// NaN and the infinities are readings, not absences: they are kept and leave
// as the strings JSON numbers cannot spell.
TEST(TelemetryJson, NonFiniteReadingsAreKeptAndLeaveAsStrings) {
  const std::vector<std::pair<double, std::string>> cases{
      {std::numeric_limits<double>::quiet_NaN(), "\"NaN\""},
      {std::numeric_limits<double>::infinity(), "\"Infinity\""},
      {-std::numeric_limits<double>::infinity(), "\"-Infinity\""}};
  for (const auto& [reading, spelled] : cases) {
    const TelemetryState state = SmallState(reading);
    ASSERT_TRUE(state.has_frame);
    EXPECT_EQ(state.present[0], 1);
    EXPECT_NE(TelemetryJson(state, 0).find("\"drive/velocity\":{\"value\":" +
                                           spelled + ",\"unit\":\"m/s\"}"),
              std::string::npos)
        << spelled;
  }
}

TEST(ChannelsJson, DescribesTheDictionaryOnItsOwn) {
  const TelemetryState state = SmallState();
  const std::string json = ChannelsJson(state);
  EXPECT_NE(json.find("\"kind\":\"talos.telemetry.channels\""),
            std::string::npos);
  EXPECT_NE(json.find("\"version\":3"), std::string::npos);
  EXPECT_NE(json.find("\"name\":\"drive/velocity\",\"unit\":\"m/s\","
                      "\"kind\":\"double\",\"labels\":[]"),
            std::string::npos);
  EXPECT_NE(json.find("\"kind\":\"uint\",\"labels\":[\"DRIVE\","
                      "\"TARGET_STALE\"]"),
            std::string::npos);
}

// REQ-OPS-37
// Each channel carries its alert level, so Studio and the driver dashboard
// read levels from /channels.json without decoding dictionary pages or
// parsing field names.
TEST(ChannelsJson, CarriesEachChannelsAlertLevel) {
  std::vector<ChannelDef> dictionary = SmallDictionary();
  const std::vector<std::pair<std::string, AlertLevel>> alerts{
      {"hw/status/alert_info_ready", Talos::Telemetry::AlertLevel_Info},
      {"hw/status/alert_warning_brownout",
       Talos::Telemetry::AlertLevel_Warning},
      {"hw/status/alert_error_link_lost", Talos::Telemetry::AlertLevel_Error}};
  dictionary.reserve(dictionary.size() + alerts.size());
  for (const auto& [name, level] : alerts) {
    dictionary.push_back(
        {name, "", {}, Talos::Telemetry::ChannelKind_Bool, level});
  }
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  const std::string json = ChannelsJson(state);
  EXPECT_NE(json.find("\"name\":\"drive/velocity\",\"unit\":\"m/s\","
                      "\"kind\":\"double\",\"labels\":[],\"alert\":\"none\"}"),
            std::string::npos)
      << json;
  for (const auto& [name, spelled] :
       std::vector<std::pair<std::string, std::string>>{
           {"hw/status/alert_info_ready", "info"},
           {"hw/status/alert_warning_brownout", "warning"},
           {"hw/status/alert_error_link_lost", "error"}}) {
    EXPECT_NE(json.find("\"name\":\"" + name +
                        "\",\"unit\":\"\",\"kind\":\"bool\",\"labels\":[],"
                        "\"alert\":\"" +
                        spelled + "\"}"),
              std::string::npos)
        << name << " in " << json;
  }
}

TEST(TelemetryJson, RejectsBytesThatAreNotV3Pages) {
  TelemetryState state;
  EXPECT_FALSE(IngestTelemetry(state, "not a frame", 0));
  EXPECT_FALSE(state.has_dictionary);
  EXPECT_FALSE(state.has_frame);
}

// REQ-CONTRACT-28, REQ-OPS-23
// A dictionary re-sent with the same (stream_id, dictionary_id) is accepted
// without mutating cached state only when its decoded channels are identical;
// a mismatched dictionary under the same id is rejected so state.dictionary
// never diverges from state.values/state.present or a ClientFeed's arrays.
TEST(TelemetryJson, RejectsSameIdDictionaryMismatchWithoutMutatingState) {
  TelemetryState state = SmallState();
  ClientFeed feed;
  Mirror mirror;
  const auto pump = [&](std::int64_t now_ns) {
    feed.Pump(
        state, now_ns, [](std::size_t) { return true; },
        [&](std::string_view page) {
          mirror.Apply(page);
          return true;
        });
  };
  pump(0);
  ASSERT_TRUE(feed.current(state));
  ASSERT_EQ(state.dictionary.size(), kSmallChannelCount);
  ASSERT_EQ(state.values.size(), kSmallChannelCount);
  ASSERT_EQ(state.present.size(), kSmallChannelCount);

  // Larger dictionary claiming the exact same (stream_id, dictionary_id).
  std::vector<ChannelDef> larger = SmallDictionary();
  larger.push_back({"extra/a", "m", {}, Talos::Telemetry::ChannelKind_Double});
  larger.push_back({"extra/b", "m", {}, Talos::Telemetry::ChannelKind_Double});
  EXPECT_FALSE(IngestAll(state, DictionaryPages(larger, kStream, kDictionaryId),
                         kSecNs + 100 * kMsNs));
  EXPECT_EQ(state.dictionary.size(), kSmallChannelCount);
  EXPECT_EQ(state.values.size(), kSmallChannelCount);
  EXPECT_EQ(state.present.size(), kSmallChannelCount);
  EXPECT_TRUE(state.has_frame);

  // Same channel count and (stream_id, dictionary_id), but different channel.
  std::vector<ChannelDef> altered = SmallDictionary("pose/other");
  EXPECT_FALSE(IngestAll(state,
                         DictionaryPages(altered, kStream, kDictionaryId),
                         kSecNs + 200 * kMsNs));
  EXPECT_EQ(state.dictionary[2].name, "pose/valid");
  EXPECT_TRUE(state.has_frame);

  // Identical dictionary repeat (even with a newer sequence_id / timestamp_ns)
  // succeeds and preserves cached frame state.
  {
    std::vector<std::string> repeat_pages;
    flatbuffers::FlatBufferBuilder builder;
    const auto dict = SmallDictionary();
    constexpr std::uint64_t kRepeatSeq = 99;
    constexpr std::uint64_t kRepeatTimestampNs = 999'999;
    talos::telemetry::EncodeDictionaryPages(
        builder,
        PageHeader{kStream, kRepeatSeq, kRepeatTimestampNs, kDictionaryId,
                   static_cast<std::uint32_t>(dict.size())},
        dict, [&](std::span<const std::uint8_t> page) {
          repeat_pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                                    page.size());
        });
    EXPECT_TRUE(IngestAll(state, repeat_pages, kSecNs + 300 * kMsNs));
    EXPECT_TRUE(state.has_frame);
  }

  // A subsequent delta value page and ClientFeed::Pump stay in bounds.
  {
    flatbuffers::FlatBufferBuilder builder;
    const Talos::Telemetry::Pose chassis{
        kDefaultChassisXM, kDefaultChassisYM, 0, 0, 0, kDefaultChassisYawRad};
    const std::uint32_t ch = 0;
    const std::uint64_t val = RawFromDouble(3.25);
    std::vector<std::string> delta_pages;
    constexpr std::uint64_t kDeltaTimestampNs = 123456800;
    ASSERT_TRUE(talos::telemetry::EncodeValuePages(
        builder,
        PageHeader{kStream, 8, kDeltaTimestampNs, kDictionaryId,
                   kSmallChannelCount},
        chassis,
        /*keyframe=*/false, {&ch, 1}, {&val, 1}, {},
        [&](std::span<const std::uint8_t> page,
            const talos::telemetry::PageSpan&) {
          delta_pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                                   page.size());
        }));
    ASSERT_TRUE(IngestAll(state, delta_pages, kSecNs + 400 * kMsNs));
  }
  pump(kSecNs + 400 * kMsNs);
  EXPECT_TRUE(feed.current(state));
  EXPECT_TRUE(mirror.Equals(state));
  EXPECT_EQ(state.values[0], RawFromDouble(3.25));
}

// REQ-CONTRACT-28
// Multi-page dictionary assembly rejects empty pages, page_count exceeding
// channel_count (or kMaxChannels), oversized pages, and cumulative buffered
// bytes past the pending-dictionary cap, while still accepting a single-page
// empty dictionary.
TEST(TelemetryPages, RejectsEmptyMultiPageAndOversizedPendingDictionary) {
  static constexpr std::uint32_t kDefaultRawDictId = 777;
  const auto raw_dict_page = [](std::uint16_t page, std::uint16_t page_count,
                                std::uint32_t channel_count,
                                std::uint32_t first_channel,
                                std::span<const ChannelDef> entries,
                                std::uint32_t dict_id = kDefaultRawDictId) {
    flatbuffers::FlatBufferBuilder builder;
    talos::telemetry::DictionaryScratch scratch;
    talos::telemetry::detail::FinishDictionaryPage(
        builder, scratch, PageHeader{kStream, 0, 1, dict_id, channel_count},
        page, page_count, first_channel, entries);
    return std::string{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
  };

  // 1. Empty page with huge page_count (65535) is rejected without buffering.
  {
    TelemetryState state;
    constexpr std::uint16_t kMaxPageCount = 65535;
    EXPECT_FALSE(
        IngestTelemetry(state, raw_dict_page(0, kMaxPageCount, 0, 0, {}), 0));
    EXPECT_TRUE(state.pending_dictionary.pages.empty());
  }

  // 2. Empty page with page_count > 1 and channel_count > 0 is rejected.
  {
    TelemetryState state;
    EXPECT_FALSE(IngestTelemetry(state, raw_dict_page(0, 2, 2, 0, {}), 0));
    EXPECT_TRUE(state.pending_dictionary.pages.empty());
  }

  // 3. page_count > channel_count is rejected immediately on page 0.
  {
    TelemetryState state;
    const std::vector<ChannelDef> one{
        {"test/ch0", "", {}, Talos::Telemetry::ChannelKind_Double}};
    EXPECT_FALSE(IngestTelemetry(state, raw_dict_page(0, 3, 2, 0, one), 0));
    EXPECT_TRUE(state.pending_dictionary.pages.empty());
  }

  // 4. Multi-page dictionary whose buffered bytes exceed the 4 MiB cap is
  //    rejected and pending pages are cleared.
  {
    TelemetryState state;
    // Build a ~15 KiB single-channel entry (under kMaxDictionaryPageBytes).
    constexpr std::uint16_t kPages = 300;  // ~4.5 MiB total > 4 MiB cap
    constexpr int kLabelsPerChannel = 70;
    constexpr std::size_t kLabelLenBytes = 200;
    constexpr std::size_t kMinPageBytes = 14000;
    constexpr std::uint32_t kOversizedDictId = 888;
    std::vector<std::string> big_labels;
    big_labels.reserve(kLabelsPerChannel);
    for (int i = 0; i < kLabelsPerChannel; ++i) {
      big_labels.emplace_back(kLabelLenBytes,
                              static_cast<char>('a' + (i % 26)));
    }
    bool rejected = false;
    for (std::uint16_t p = 0; p < kPages; ++p) {
      const std::vector<ChannelDef> one{{"test/enum_" + std::to_string(p), "",
                                         big_labels,
                                         Talos::Telemetry::ChannelKind_UInt}};
      const std::string bytes =
          raw_dict_page(p, kPages, kPages, p, one, kOversizedDictId);
      ASSERT_LE(bytes.size(), talos::telemetry_wire::kMaxDictionaryPageBytes);
      ASSERT_GT(bytes.size(), kMinPageBytes);
      if (!IngestTelemetry(state, bytes, p)) {
        rejected = true;
        break;
      }
    }
    EXPECT_TRUE(rejected);
    EXPECT_TRUE(state.pending_dictionary.pages.empty());
  }

  // 5. A legitimate single-page empty dictionary (0 channels) is still valid.
  {
    TelemetryState state;
    constexpr std::uint32_t kEmptyDictId = 999;
    EXPECT_TRUE(
        IngestTelemetry(state, raw_dict_page(0, 1, 0, 0, {}, kEmptyDictId), 0));
    EXPECT_TRUE(state.has_dictionary);
    EXPECT_TRUE(state.dictionary.empty());
  }
}

// REQ-CONTRACT-28, REQ-OPS-23
// Dictionary ingestion enforces Studio's wire caps (non-empty names,
// kMaxDictionaryStringBytes, kMaxEnumLabels, no `absent` vector on dictionary
// pages, and a per-page text budget bounded by the page's wire size against
// FlatBuffers shared-offset DAG decode bombs) without mutating cached state.
TEST(TelemetryPages, RejectsDictionaryCapsAbsentAndSharedOffsetDagBomb) {
  static constexpr std::uint32_t kDefaultRawDictId = 777;
  const auto raw_dict_page = [](std::span<const ChannelDef> entries,
                                std::uint32_t dict_id = kDefaultRawDictId) {
    flatbuffers::FlatBufferBuilder builder;
    talos::telemetry::DictionaryScratch scratch;
    talos::telemetry::detail::FinishDictionaryPage(
        builder, scratch,
        PageHeader{kStream, 0, 1, dict_id,
                   static_cast<std::uint32_t>(entries.size())},
        0, 1, 0, entries);
    return std::string{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
  };

  // Boundary acceptance: strings at kMaxDictionaryStringBytes and enums at
  // kMaxEnumLabels are accepted.
  {
    const std::string max_str(talos::telemetry_wire::kMaxDictionaryStringBytes,
                              'a');
    std::vector<std::string> max_labels(talos::telemetry_wire::kMaxEnumLabels,
                                        "x");
    const std::vector<ChannelDef> at_limits{
        {max_str, max_str, {max_str}, Talos::Telemetry::ChannelKind_UInt},
        {"test/max_labels", "", max_labels, Talos::Telemetry::ChannelKind_UInt},
    };
    const std::string page = raw_dict_page(at_limits, 1001);
    ASSERT_LE(page.size(), talos::telemetry_wire::kMaxDictionaryPageBytes);
    TelemetryState state;
    EXPECT_TRUE(IngestTelemetry(state, page, 0));
    EXPECT_TRUE(state.has_dictionary);
    ASSERT_EQ(state.dictionary.size(), 2u);
    EXPECT_EQ(state.dictionary[0].name.size(),
              talos::telemetry_wire::kMaxDictionaryStringBytes);
    EXPECT_EQ(state.dictionary[1].labels.size(),
              talos::telemetry_wire::kMaxEnumLabels);
  }

  // Build adversarial dictionary pages that must each be rejected without
  // mutating cached state.
  std::vector<std::pair<std::string, std::string>> invalid_pages;

  // 1. Dictionary page carrying a non-null `absent` vector.
  {
    flatbuffers::FlatBufferBuilder builder;
    const auto name = builder.CreateString("test/with_absent");
    const auto entry = Talos::Telemetry::CreateChannelInfo(
        builder, name, 0, 0, Talos::Telemetry::ChannelKind_Double,
        Talos::Telemetry::AlertLevel_None);
    const std::vector<flatbuffers::Offset<Talos::Telemetry::ChannelInfo>>
        entries{entry};
    const auto dict = builder.CreateVector(entries);
    const std::uint32_t absent_channel = 0;
    const auto absent = builder.CreateVector(&absent_channel, 1);
    Talos::Telemetry::FrameBuilder frame{builder};
    frame.add_stream_id(kStream);
    frame.add_dictionary_id(1002);
    frame.add_page(0);
    frame.add_page_count(1);
    frame.add_channel_count(1);
    frame.add_first_channel(0);
    frame.add_dictionary(dict);
    frame.add_absent(absent);
    Talos::Telemetry::FinishSizePrefixedFrameBuffer(builder, frame.Finish());
    invalid_pages.emplace_back(
        "dictionary_with_absent",
        std::string{reinterpret_cast<const char*>(builder.GetBufferPointer()),
                    builder.GetSize()});
  }

  // 2. Empty channel name.
  invalid_pages.emplace_back(
      "empty_name", raw_dict_page(
                        std::vector<ChannelDef>{
                            {"", "", {}, Talos::Telemetry::ChannelKind_Double}},
                        1003));

  // 3. Name, unit, and label exceeding kMaxDictionaryStringBytes (256).
  const std::string too_long(
      talos::telemetry_wire::kMaxDictionaryStringBytes + 1, 'z');
  invalid_pages.emplace_back(
      "name_too_long",
      raw_dict_page(
          std::vector<ChannelDef>{
              {too_long, "", {}, Talos::Telemetry::ChannelKind_Double}},
          1004));
  invalid_pages.emplace_back(
      "unit_too_long",
      raw_dict_page(
          std::vector<ChannelDef>{{"test/unit_long",
                                   too_long,
                                   {},
                                   Talos::Telemetry::ChannelKind_Double}},
          1005));
  invalid_pages.emplace_back(
      "label_too_long",
      raw_dict_page(
          std::vector<ChannelDef>{{"test/label_long",
                                   "",
                                   {too_long},
                                   Talos::Telemetry::ChannelKind_UInt}},
          1006));

  // 4. Enum channel exceeding kMaxEnumLabels (1024).
  {
    std::vector<std::string> too_many_labels(
        talos::telemetry_wire::kMaxEnumLabels + 1, "a");
    const std::string page = raw_dict_page(
        std::vector<ChannelDef>{{"test/too_many_labels", "",
                                 std::move(too_many_labels),
                                 Talos::Telemetry::ChannelKind_UInt}},
        1007);
    ASSERT_LE(page.size(), talos::telemetry_wire::kMaxDictionaryPageBytes);
    invalid_pages.emplace_back("too_many_labels", page);
  }

  // 5. Shared-offset FlatBuffers DAG decode bomb: every string is <= 256 B and
  //    labels->size() <= 1024, and the wire page is ~2 KiB, yet sharing one
  //    256 B label string across 200 entries and 20 channels expands to >1 MiB
  //    of text (far exceeding bytes.size()).
  {
    flatbuffers::FlatBufferBuilder builder;
    const auto shared_label = builder.CreateString(
        std::string(talos::telemetry_wire::kMaxDictionaryStringBytes, 'x'));
    constexpr std::size_t kSharedLabelsPerChannel = 200;
    const std::vector<flatbuffers::Offset<flatbuffers::String>> label_offsets(
        kSharedLabelsPerChannel, shared_label);
    const auto shared_labels = builder.CreateVector(label_offsets);
    std::vector<flatbuffers::Offset<Talos::Telemetry::ChannelInfo>> entries;
    constexpr std::uint32_t kChannels = 20;
    entries.reserve(kChannels);
    for (std::uint32_t i = 0; i < kChannels; ++i) {
      const auto name = builder.CreateString("test/dag_" + std::to_string(i));
      entries.push_back(Talos::Telemetry::CreateChannelInfo(
          builder, name, 0, shared_labels, Talos::Telemetry::ChannelKind_UInt,
          Talos::Telemetry::AlertLevel_None));
    }
    const auto dict = builder.CreateVector(entries);
    Talos::Telemetry::FrameBuilder frame{builder};
    frame.add_stream_id(kStream);
    frame.add_dictionary_id(1008);
    frame.add_page(0);
    frame.add_page_count(1);
    frame.add_channel_count(kChannels);
    frame.add_first_channel(0);
    frame.add_dictionary(dict);
    Talos::Telemetry::FinishSizePrefixedFrameBuffer(builder, frame.Finish());
    const std::string dag_page{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
    ASSERT_LE(dag_page.size(), talos::telemetry_wire::kMaxDictionaryPageBytes);
    flatbuffers::Verifier verifier{
        reinterpret_cast<const std::uint8_t*>(dag_page.data()),
        dag_page.size()};
    ASSERT_TRUE(Talos::Telemetry::VerifySizePrefixedFrameBuffer(verifier));
    invalid_pages.emplace_back("shared_offset_dag_bomb", dag_page);
  }

  for (const auto& [label, page] : invalid_pages) {
    SCOPED_TRACE(label);
    TelemetryState state = SmallState();
    const std::string before = TelemetryJson(state, 10);
    EXPECT_FALSE(IngestTelemetry(state, page, 20));
    EXPECT_EQ(TelemetryJson(state, 10), before);
    EXPECT_EQ(state.dictionary_id, kDictionaryId);
    ASSERT_TRUE(IngestAll(state, SmallTick(2.5, 0), 30));
    EXPECT_EQ(state.values[0], RawFromDouble(2.5));
  }
}

// REQ-OPS-23, REQ-CONTRACT-28
// Delta value pages arriving before any keyframe are ignored rather than
// promoted into a keyframe, multi-page ticks validate timestamp_ns and
// keyframe consistency across pages, and a failing continuation page clears
// pending_tick.active so no later page can stitch onto the aborted tick.
TEST(TelemetryPages, RejectsDeltaBeforeKeyframeAndValidatesPendingTickPages) {
  const auto raw_value_page = [](std::uint64_t sequence,
                                 std::uint64_t timestamp_ns, bool keyframe,
                                 std::uint16_t page, std::uint16_t page_count,
                                 const std::vector<std::uint32_t>& channels,
                                 const std::vector<std::uint64_t>& values,
                                 double yaw_rad = kDefaultChassisYawRad) {
    flatbuffers::FlatBufferBuilder builder;
    const Talos::Telemetry::Pose chassis{
        kDefaultChassisXM, kDefaultChassisYM, 0, 0, 0, yaw_rad};
    talos::telemetry::detail::FinishValuePage(
        builder,
        PageHeader{kStream, sequence, timestamp_ns, kDictionaryId,
                   kSmallChannelCount},
        chassis, keyframe, page, page_count, channels, values, {});
    return std::string{
        reinterpret_cast<const char*>(builder.GetBufferPointer()),
        builder.GetSize()};
  };

  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(SmallDictionary())));
  ASSERT_FALSE(state.has_frame);

  // 1. Single-page and multi-page delta updates before any keyframe never
  //    establish a frame or leave a pending tick active.
  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(1, 1000, false, 0, 1, {0}, {RawFromDouble(1.25)}),
      10));
  EXPECT_FALSE(state.has_frame);
  EXPECT_FALSE(state.pending_tick.active);

  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(2, 2000, false, 0, 2, {0}, {RawFromDouble(1.5)}),
      20));
  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(2, 2000, false, 1, 2, {1}, {1}), 21));
  EXPECT_FALSE(state.has_frame);
  EXPECT_FALSE(state.pending_tick.active);

  // Establish a baseline keyframe (tick 3) and verify a subsequent delta
  // (tick 4) preserves unchanged channels.
  ASSERT_TRUE(
      IngestTelemetry(state,
                      raw_value_page(3, 3000, true, 0, 1, {0, 1, 2, 3},
                                     {RawFromDouble(1.0), 1, 1, kBeyondDouble}),
                      30));
  ASSERT_TRUE(state.has_frame);
  EXPECT_EQ(state.sequence_id, 3u);
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(4, 4000, false, 0, 1, {0}, {RawFromDouble(2.0)}),
      40));
  EXPECT_EQ(state.sequence_id, 4u);
  EXPECT_EQ(state.values[0], RawFromDouble(2.0));
  EXPECT_EQ(state.present[1], 1);
  EXPECT_EQ(state.values[1], 1u);

  // 2. Invalid continuation page (bad bool) aborts pending_tick and increments
  //    incomplete_ticks, so a later valid page 1 cannot stitch onto it.
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(5, 5000, true, 0, 2, {0}, {RawFromDouble(5.0)}),
      50));
  ASSERT_TRUE(state.pending_tick.active);
  EXPECT_FALSE(IngestTelemetry(
      state, raw_value_page(5, 5000, true, 1, 2, {2}, {2}), 51));
  EXPECT_FALSE(state.pending_tick.active);
  EXPECT_EQ(state.incomplete_ticks, 1u);
  EXPECT_EQ(state.sequence_id, 4u);
  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(5, 5000, true, 1, 2, {2}, {1}), 52));
  EXPECT_EQ(state.sequence_id, 4u);
  EXPECT_EQ(state.values[0], RawFromDouble(2.0));

  // 3. Invalid continuation page (non-finite chassis) also aborts pending_tick.
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(6, 6000, true, 0, 2, {0}, {RawFromDouble(6.0)}),
      60));
  ASSERT_TRUE(state.pending_tick.active);
  EXPECT_FALSE(
      IngestTelemetry(state,
                      raw_value_page(6, 6000, true, 1, 2, {2}, {1},
                                     std::numeric_limits<double>::quiet_NaN()),
                      61));
  EXPECT_FALSE(state.pending_tick.active);
  EXPECT_EQ(state.incomplete_ticks, 2u);
  EXPECT_EQ(state.sequence_id, 4u);

  // 4. Continuation page with mismatched timestamp_ns aborts pending_tick and
  //    prevents later stitching.
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(7, 7000, true, 0, 2, {0}, {RawFromDouble(7.0)}),
      70));
  ASSERT_TRUE(state.pending_tick.active);
  EXPECT_FALSE(IngestTelemetry(
      state, raw_value_page(7, 7999, true, 1, 2, {2}, {1}), 71));
  EXPECT_FALSE(state.pending_tick.active);
  EXPECT_EQ(state.incomplete_ticks, 3u);
  EXPECT_EQ(state.sequence_id, 4u);
  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(7, 7000, true, 1, 2, {2}, {1}), 72));
  EXPECT_EQ(state.sequence_id, 4u);

  // 5. Continuation page with mismatched keyframe flag aborts pending_tick and
  //    prevents later stitching.
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(8, 8000, true, 0, 2, {0}, {RawFromDouble(8.0)}),
      80));
  ASSERT_TRUE(state.pending_tick.active);
  EXPECT_FALSE(IngestTelemetry(
      state, raw_value_page(8, 8000, false, 1, 2, {2}, {1}), 81));
  EXPECT_FALSE(state.pending_tick.active);
  EXPECT_EQ(state.incomplete_ticks, 4u);
  EXPECT_EQ(state.sequence_id, 4u);
  EXPECT_TRUE(IngestTelemetry(
      state, raw_value_page(8, 8000, true, 1, 2, {2}, {1}), 82));
  EXPECT_EQ(state.sequence_id, 4u);

  // 6. A subsequent consistent 2-page delta tick completes and commits cleanly.
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(9, 9000, false, 0, 2, {0}, {RawFromDouble(9.5)}),
      90));
  ASSERT_TRUE(IngestTelemetry(
      state, raw_value_page(9, 9000, false, 1, 2, {2}, {0}), 91));
  EXPECT_FALSE(state.pending_tick.active);
  EXPECT_EQ(state.sequence_id, 9u);
  EXPECT_EQ(state.timestamp_ns, 9000u);
  EXPECT_EQ(state.values[0], RawFromDouble(9.5));
  EXPECT_EQ(state.values[2], 0u);
  EXPECT_EQ(state.present[1], 1);
  EXPECT_EQ(state.values[1], 1u);
}

}  // namespace
}  // namespace studio
