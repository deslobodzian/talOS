#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "studio/bridge/tests/telemetry_test_support.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio {
namespace {

using talos::telemetry::ChannelDef;
using talos::telemetry::RawFromDouble;
using telemetry_test::Between;
using telemetry_test::DictionaryPages;
using telemetry_test::IngestAll;
using telemetry_test::kBeyondDouble;
using telemetry_test::kMsNs;
using telemetry_test::kRefreshPeriodNs;
using telemetry_test::kSecNs;
using telemetry_test::kSmallChannelCount;
using telemetry_test::kStaleLimitNs;
using telemetry_test::MakeDoubleDictionary;
using telemetry_test::MakeTickValues;
using telemetry_test::Mirror;
using telemetry_test::Registry;
using telemetry_test::SequentialChannels;
using telemetry_test::SmallState;
using telemetry_test::SmallTick;
using telemetry_test::TickPages;
using telemetry_test::ValuePagesOf;

// A channel that loses its sample is named in the update's `absent`, so the
// client stops showing its last value; nothing else is re-sent.
TEST(ClientFeed, ChannelThatLosesItsSampleIsSentAsAbsent) {
  TelemetryState state = SmallState();
  ClientFeed feed;
  std::vector<std::string> sent;
  const auto pump = [&](std::int64_t now_ns) {
    feed.Pump(
        state, now_ns, [](std::size_t) { return true; },
        [&sent](std::string_view page) {
          sent.emplace_back(page);
          return true;
        });
  };
  pump(0);
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 8, {1, 2, 3},
                                         {1, 1, kBeyondDouble})));
  sent.clear();
  pump(1);
  const auto pages = ValuePagesOf(sent);
  ASSERT_EQ(pages.size(), 1u);
  EXPECT_FALSE(pages[0]->keyframe());
  EXPECT_EQ(pages[0]->channels(), nullptr);
  ASSERT_NE(pages[0]->absent(), nullptr);
  ASSERT_EQ(pages[0]->absent()->size(), 1u);
  EXPECT_EQ(pages[0]->absent()->Get(0), 0u);
  EXPECT_TRUE(feed.current(state));
}

// A page the socket refused leaves the client's view unknown: the next update
// is a keyframe, carrying every channel.
TEST(ClientFeed, RefusedPageBringsAKeyframe) {
  TelemetryState state = SmallState();
  ClientFeed feed;
  std::vector<std::string> sent;
  bool refuse = false;
  const auto pump = [&](std::int64_t now_ns) {
    feed.Pump(
        state, now_ns, [](std::size_t) { return true; },
        [&](std::string_view page) {
          if (refuse) return false;
          sent.emplace_back(page);
          return true;
        });
  };
  pump(0);
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 8, {0, 1, 2, 3},
                                         {RawFromDouble(2.0), 0, 1, 1})));
  refuse = true;
  pump(1);
  EXPECT_FALSE(feed.current(state));
  refuse = false;
  sent.clear();
  pump(2);
  const auto pages = ValuePagesOf(sent);
  ASSERT_EQ(pages.size(), 1u);
  EXPECT_TRUE(pages[0]->keyframe());
  ASSERT_NE(pages[0]->channels(), nullptr);
  EXPECT_EQ(pages[0]->channels()->size(), kSmallChannelCount);
  EXPECT_TRUE(feed.current(state));
}

// With nothing changed, even with the producer silent, the client still hears
// from the stream every kHeartbeatNs, so it can tell a quiet robot from a
// dead link; the update repeats the tick it holds.
TEST(ClientFeed, HeartbeatWhenNothingChanged) {
  const TelemetryState state = SmallState();
  ClientFeed feed;
  std::vector<std::string> sent;
  const auto pump = [&](std::int64_t now_ns) {
    feed.Pump(
        state, now_ns, [](std::size_t) { return true; },
        [&sent](std::string_view page) {
          sent.emplace_back(page);
          return true;
        });
  };
  pump(0);
  sent.clear();
  pump(ClientFeed::kHeartbeatNs - 1);
  EXPECT_TRUE(sent.empty());
  pump(ClientFeed::kHeartbeatNs);
  const auto pages = ValuePagesOf(sent);
  ASSERT_EQ(pages.size(), 1u);
  EXPECT_FALSE(pages[0]->keyframe());
  EXPECT_EQ(pages[0]->channels(), nullptr);
  EXPECT_EQ(pages[0]->absent(), nullptr);
  EXPECT_EQ(pages[0]->sequence_id(), state.sequence_id);
}

// A client that connects mid-stream gets the dictionary and then a keyframe
// of the latest tick, exact integers included.
TEST(ClientFeed, LateJoinerGetsDictionaryThenKeyframe) {
  TelemetryState state = SmallState();
  ASSERT_TRUE(IngestAll(state, SmallTick(0.5, 0), 2));  // a later tick

  ClientFeed feed;
  Mirror mirror;
  feed.Pump(
      state, 0, [](std::size_t) { return true; },
      [&mirror](std::string_view page) {
        mirror.Apply(page);
        return true;
      });
  EXPECT_EQ(mirror.dictionary_pages, state.dictionary_pages.size());
  EXPECT_EQ(mirror.updates, 1u);
  EXPECT_TRUE(mirror.Equals(state));
  EXPECT_EQ(mirror.values[3], kBeyondDouble);
  EXPECT_TRUE(feed.current(state));
}

// Under a starved budget the client skips ticks but never shows a wrong
// value: each update it completes is exactly one producer tick, and once the
// producer stops it converges on the latest tick. Bytes stay within budget.
TEST(ClientFeed, StarvedBudgetDefersChangesAndConvergesWithinBudget) {
  constexpr std::uint32_t kChannels = 200;
  const std::vector<ChannelDef> dictionary = MakeDoubleDictionary(kChannels);
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);

  // About 2.5 kB per update against 20 kB/s: under a tenth of 100 Hz ticks.
  constexpr double kRateBytesPerS = 20000;
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  ClientFeed feed;
  EgressBudget budget;
  Mirror mirror;
  std::size_t sent = 0;
  std::size_t coherent_updates = 0;
  std::int64_t now_ns = 0;
  const auto pump = [&] {
    feed.Pump(
        state, now_ns,
        [&](std::size_t bytes) {
          return budget.available(bytes, kRateBytesPerS, now_ns);
        },
        [&](std::string_view page) {
          const std::size_t updates = mirror.updates;
          mirror.Apply(page);
          budget.spend(EgressBudget::framed(page.size()));
          sent += EgressBudget::framed(page.size());
          if (mirror.updates != updates &&
              mirror.values == MakeTickValues(kChannels, mirror.sequence_id)) {
            ++coherent_updates;
          }
          return true;
        });
  };

  constexpr std::uint64_t kTicks = 300;  // 3 s at 100 Hz
  constexpr int kStepsPerTick = 10;
  for (std::uint64_t tick = 1; tick <= kTicks; ++tick) {
    ASSERT_TRUE(IngestAll(state, TickPages(kChannels, tick, channels,
                                           MakeTickValues(kChannels, tick))));
    for (int ms = 0; ms < kStepsPerTick; ++ms, now_ns += kMsNs) pump();
  }
  EXPECT_LT(mirror.updates, kTicks / 4);
  EXPECT_EQ(coherent_updates, mirror.updates);

  // The producer stops; the deferred changes still arrive.
  constexpr std::int64_t kMaxDrainNs = 10 * kSecNs;
  while (!feed.current(state) && now_ns < kMaxDrainNs) {
    now_ns += kMsNs;
    pump();
  }
  EXPECT_TRUE(feed.current(state));
  EXPECT_TRUE(mirror.Equals(state));
  EXPECT_EQ(mirror.sequence_id, kTicks);
  EXPECT_LE(static_cast<double>(sent),
            EgressBudget::kBurstBytes +
                kRateBytesPerS * static_cast<double>(now_ns) * 1e-9);
}

// REQ-OPS-37
// An alert channel that activates and clears between two ticks sent to a
// client (e.g. during read_queue batching or budget deferral) is never
// coalesced away: the client receives an intermediate activation update with
// strictly increasing sequence_id and timestamp_ns, followed by the latest
// tick that clears (or marks absent) the alert. Plain bool channels still
// coalesce, and a late joiner connecting after the clear gets only a keyframe.
TEST(ClientFeed, CoalescedAlertActivationIsDeliveredBeforeClearing) {
  const std::vector<ChannelDef> dictionary{
      {"drive/velocity", "m/s", {}, Talos::Telemetry::ChannelKind_Double},
      {"pose/valid", "", {}, Talos::Telemetry::ChannelKind_Bool},
      {"hw/status/alert_warning_brownout",
       "",
       {},
       Talos::Telemetry::ChannelKind_Bool,
       Talos::Telemetry::AlertLevel_Warning},
      {"hw/status/alert_error_link_lost",
       "",
       {},
       Talos::Telemetry::ChannelKind_Bool,
       Talos::Telemetry::AlertLevel_Error},
  };
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 1, {0, 1, 2, 3},
                                         {RawFromDouble(1.0), 0, 0, 0})));

  ClientFeed feed;
  std::vector<std::string> sent;
  Mirror mirror;
  const auto pump = [&](std::int64_t now_ns) {
    feed.Pump(
        state, now_ns, [](std::size_t) { return true; },
        [&](std::string_view page) {
          sent.emplace_back(page);
          mirror.Apply(page);
          return true;
        });
  };
  pump(0);
  ASSERT_TRUE(feed.current(state));
  const std::uint64_t initial_ts = state.timestamp_ns;
  sent.clear();

  // Coalesce three ticks before pumping: brownout pulses on tick 2, link_lost
  // pulses on tick 3, plain bool pose/valid pulses on tick 2, and all clear by
  // tick 4 (with no other channel changing so only the alerts differ).
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 2, {0, 1, 2, 3},
                                         {RawFromDouble(1.0), 1, 1, 0})));
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 3, {0, 1, 2, 3},
                                         {RawFromDouble(1.0), 0, 0, 1})));
  // A periodic repeat of the same dictionary must not wipe pending alerts.
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 4, {0, 1, 2, 3},
                                         {RawFromDouble(1.0), 0, 0, 0})));
  EXPECT_FALSE(feed.current(state))
      << "client has not yet seen the coalesced alert activations";

  pump(10 * kMsNs);
  const auto pages = ValuePagesOf(sent);
  ASSERT_EQ(pages.size(), 2u);
  // First update: activation pulse for both alert channels, never plain bool.
  EXPECT_FALSE(pages[0]->keyframe());
  EXPECT_GT(pages[0]->sequence_id(), 1u);
  EXPECT_LT(pages[0]->sequence_id(), 4u);
  EXPECT_GT(pages[0]->timestamp_ns(), initial_ts);
  EXPECT_LT(pages[0]->timestamp_ns(), state.timestamp_ns);
  ASSERT_NE(pages[0]->channels(), nullptr);
  ASSERT_EQ(pages[0]->channels()->size(), 2u);
  EXPECT_EQ(pages[0]->channels()->Get(0), 2u);
  EXPECT_EQ(pages[0]->values()->Get(0), 1u);
  EXPECT_EQ(pages[0]->channels()->Get(1), 3u);
  EXPECT_EQ(pages[0]->values()->Get(1), 1u);

  // Second update: latest tick clears both alerts back to 0.
  EXPECT_FALSE(pages[1]->keyframe());
  EXPECT_EQ(pages[1]->sequence_id(), 4u);
  EXPECT_EQ(pages[1]->timestamp_ns(), state.timestamp_ns);
  ASSERT_NE(pages[1]->channels(), nullptr);
  ASSERT_EQ(pages[1]->channels()->size(), 2u);
  EXPECT_EQ(pages[1]->channels()->Get(0), 2u);
  EXPECT_EQ(pages[1]->values()->Get(0), 0u);
  EXPECT_EQ(pages[1]->channels()->Get(1), 3u);
  EXPECT_EQ(pages[1]->values()->Get(1), 0u);
  EXPECT_TRUE(feed.current(state));
  EXPECT_TRUE(mirror.Equals(state));

  // A coalesced alert whose topic then goes absent is pulsed to 1 and then
  // marked absent on the latest tick.
  sent.clear();
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 5, {0, 1, 2, 3},
                                         {RawFromDouble(1.0), 0, 1, 0})));
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 6, {0, 1, 3},
                                         {RawFromDouble(1.0), 0, 0})));
  pump(20 * kMsNs);
  const auto absent_pages = ValuePagesOf(sent);
  ASSERT_EQ(absent_pages.size(), 2u);
  EXPECT_EQ(absent_pages[0]->sequence_id(), 5u);
  ASSERT_NE(absent_pages[0]->channels(), nullptr);
  ASSERT_EQ(absent_pages[0]->channels()->size(), 1u);
  EXPECT_EQ(absent_pages[0]->channels()->Get(0), 2u);
  EXPECT_EQ(absent_pages[0]->values()->Get(0), 1u);
  EXPECT_EQ(absent_pages[1]->sequence_id(), 6u);
  ASSERT_NE(absent_pages[1]->absent(), nullptr);
  ASSERT_EQ(absent_pages[1]->absent()->size(), 1u);
  EXPECT_EQ(absent_pages[1]->absent()->Get(0), 2u);
  EXPECT_TRUE(feed.current(state));
  EXPECT_TRUE(mirror.Equals(state));

  // A late joiner connecting after the clear gets only the keyframe of tick 6.
  ClientFeed late_joiner;
  std::vector<std::string> late_sent;
  late_joiner.Pump(
      state, 30 * kMsNs, [](std::size_t) { return true; },
      [&](std::string_view page) {
        late_sent.emplace_back(page);
        return true;
      });
  const auto late_pages = ValuePagesOf(late_sent);
  ASSERT_EQ(late_pages.size(), 1u);
  EXPECT_TRUE(late_pages[0]->keyframe());
  EXPECT_EQ(late_pages[0]->sequence_id(), 6u);

  // Under a tight egress budget that affords the pulse first and defers the
  // clearing tick, both arrive in order once the budget refills.
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 7, {0, 1, 2, 3},
                                         {RawFromDouble(2.0), 0, 0, 1})));
  ASSERT_TRUE(IngestAll(state, TickPages(kSmallChannelCount, 8, {0, 1, 2, 3},
                                         {RawFromDouble(3.0), 0, 0, 0})));
  EgressBudget budget;
  constexpr double kRateBytesPerS = 1000;
  constexpr std::int64_t kBudgetStartNs = 40 * kMsNs;
  constexpr std::int64_t kBudgetEndNs = 500 * kMsNs;
  constexpr std::size_t kSinglePageRoomBytes = 160;
  ASSERT_TRUE(budget.available(0, kRateBytesPerS, kBudgetStartNs));
  // Drain to leave room for only the first small page (~110 B).
  budget.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes) -
               kSinglePageRoomBytes);
  sent.clear();
  for (std::int64_t now_ns = kBudgetStartNs;
       !feed.current(state) && now_ns <= kBudgetEndNs; now_ns += 10 * kMsNs) {
    feed.Pump(
        state, now_ns,
        [&](std::size_t bytes) {
          return budget.available(bytes, kRateBytesPerS, now_ns);
        },
        [&](std::string_view page) {
          budget.spend(EgressBudget::framed(page.size()));
          sent.emplace_back(page);
          mirror.Apply(page);
          return true;
        });
  }
  const auto budget_pages = ValuePagesOf(sent);
  ASSERT_EQ(budget_pages.size(), 2u);
  EXPECT_EQ(budget_pages[0]->sequence_id(), 7u);
  ASSERT_NE(budget_pages[0]->channels(), nullptr);
  EXPECT_EQ(budget_pages[0]->channels()->Get(0), 3u);
  EXPECT_EQ(budget_pages[0]->values()->Get(0), 1u);
  EXPECT_EQ(budget_pages[1]->sequence_id(), 8u);
  EXPECT_TRUE(feed.current(state));
  EXPECT_TRUE(mirror.Equals(state));
}

// A client whose share the telemetry alone would exhaust: it still holds a
// graph no more than a few refreshes old, hears from the graph often enough
// that Studio never marks it stale while it is merely deferred (including
// across a restart that resends the whole document), converges on the
// current graph and tick, and stays within the budget.
TEST(ClientFeeds, StarvedClientKeepsTheGraphCurrentAndNeverStale) {
  constexpr std::uint32_t kChannels = 200;
  const std::vector<ChannelDef> dictionary = MakeDoubleDictionary(kChannels);
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);

  // About 250 kB/s of telemetry changes and a 25 kB graph against a
  // 20 kB/s share: the whole graph alone takes over a second to afford.
  constexpr double kRateBytesPerS = 20000;
  constexpr int kNodes = 9;
  constexpr std::size_t kMinGraphBytes = 24000;
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  std::uint64_t refresh = 0;
  std::uint64_t restarts = 0;
  SystemGraphDocument document = BuildSystemGraph(Registry(kNodes, 0, 0));
  ASSERT_GT(document.json.size(), kMinGraphBytes);
  std::map<std::string, std::uint64_t> refresh_of{{document.values, 0}};

  ClientFeeds feeds;
  EgressBudget budget;
  Mirror mirror;
  std::string held_structure;
  std::string held_values;
  std::size_t sent = 0;
  std::size_t documents = 0;
  std::size_t notices = 0;
  std::int64_t now_ns = 0;
  std::int64_t last_text_ns = -1;
  std::int64_t longest_silence_ns = 0;
  std::int64_t worst_lag_ns = 0;
  const auto spend = [&](std::string_view bytes) {
    budget.spend(EgressBudget::framed(bytes.size()));
    sent += EgressBudget::framed(bytes.size());
  };
  const auto pump = [&] {
    feeds.Pump(
        document, state, now_ns, kRateBytesPerS,
        [&](std::size_t bytes) {
          return budget.available(bytes, kRateBytesPerS, now_ns);
        },
        [&](std::string_view text) {
          spend(text);
          if (last_text_ns >= 0) {
            longest_silence_ns =
                std::max(longest_silence_ns, now_ns - last_text_ns);
          }
          last_text_ns = now_ns;
          if (text == document.json) {
            ++documents;
            held_structure = document.structure;
            held_values = document.values;
          } else if (text.starts_with(
                         "{\"kind\":\"talos.system_graph.update\"")) {
            EXPECT_EQ(Between(text, "\"structure\":\"", "\""), held_structure);
            held_values = Between(text, "\"values\":", "}");
          } else {
            EXPECT_TRUE(
                text.starts_with("{\"kind\":\"talos.system_graph.deferred\""));
            EXPECT_EQ(Between(text, "\"structure\":\"", "\""), held_structure);
            ++notices;
          }
          return true;
        },
        [&](std::string_view page) {
          spend(page);
          mirror.Apply(page);
          return true;
        });
  };

  constexpr std::uint64_t kTicks = 1500;  // 15 s at 100 Hz
  constexpr std::uint64_t kTicksPerRefresh = 25;
  constexpr std::uint64_t kRestartTick = 800;
  constexpr int kStepsPerTick = 10;
  for (std::uint64_t tick = 1; tick <= kTicks; ++tick) {
    ASSERT_TRUE(IngestAll(state, TickPages(kChannels, tick, channels,
                                           MakeTickValues(kChannels, tick))));
    if (tick % kTicksPerRefresh == 0) {
      // A refresh every 250 ms; at 8 s every node restarts.
      restarts = tick >= kRestartTick ? 1 : 0;
      document = BuildSystemGraph(Registry(kNodes, ++refresh, restarts));
      refresh_of[document.values] = refresh;
    }
    for (int ms = 0; ms < kStepsPerTick; ++ms, now_ns += kMsNs) {
      pump();
      if (!held_values.empty()) {
        worst_lag_ns = std::max(
            worst_lag_ns,
            static_cast<std::int64_t>(refresh - refresh_of.at(held_values)) *
                kRefreshPeriodNs);
      }
    }
  }
  EXPECT_LT(longest_silence_ns, kStaleLimitNs);
  // The 25 kB whole graph after the restart gets about half the share while
  // telemetry is thinned beside it (ClientFeeds::kHoldNs), so about 2.5 s,
  // plus one 250 ms refresh.
  constexpr std::int64_t kMaxLagNs = 3 * kSecNs;
  EXPECT_LE(worst_lag_ns, kMaxLagNs);
  EXPECT_EQ(documents, 2u);  // on connect, and after the restart
  EXPECT_GT(notices, 0u);
  EXPECT_GT(mirror.updates, 50u);  // telemetry keeps its share

  // Both feeds stop changing: the client converges on each.
  const std::int64_t stopped_ns = now_ns;
  constexpr std::int64_t kConvergeWindowNs = 5 * kSecNs;
  while (now_ns - stopped_ns < kConvergeWindowNs &&
         (held_values != document.values || !feeds.telemetry.current(state))) {
    now_ns += kMsNs;
    pump();
  }
  EXPECT_EQ(held_structure, document.structure);
  EXPECT_EQ(held_values, document.values);
  EXPECT_TRUE(mirror.Equals(state));
  EXPECT_LE(static_cast<double>(sent),
            EgressBudget::kBurstBytes +
                kRateBytesPerS * static_cast<double>(now_ns) * 1e-9);
}

// The largest graph sent in one message is the one whose framed size is the
// burst. One byte larger it goes in parts (REQ-OPS-23), and telemetry is
// never held behind a message that could never be afforded.
TEST(ClientFeeds, GraphAtTheBurstGoesAndOneByteLargerNeverHoldsTelemetry) {
  constexpr double kRateBytesPerS = 40000;
  constexpr std::int64_t kRunDurationNs = 3 * kSecNs;
  for (const std::size_t size :
       {EgressBudget::kMaxPayloadBytes, EgressBudget::kMaxPayloadBytes + 1}) {
    SCOPED_TRACE(size);
    const SystemGraphDocument document{
        .json = std::string(size, ' '), .structure = "s", .values = "[]"};
    const TelemetryState state = SmallState();
    ClientFeeds feeds;
    EgressBudget budget;
    std::size_t documents = 0;
    std::string joined;
    std::int64_t last_page_ns = 0;
    std::int64_t longest_gap_ns = 0;
    for (std::int64_t now_ns = 0; now_ns <= kRunDurationNs; now_ns += kMsNs) {
      feeds.Pump(
          document, state, now_ns, kRateBytesPerS,
          [&](std::size_t bytes) {
            return budget.available(bytes, kRateBytesPerS, now_ns);
          },
          [&](std::string_view text) {
            budget.spend(EgressBudget::framed(text.size()));
            documents += text == document.json ? 1 : 0;
            if (text.starts_with("{\"kind\":\"talos.system_graph.part\"")) {
              joined += nlohmann::json::parse(text)["text"].get<std::string>();
            }
            return true;
          },
          [&](std::string_view page) {
            budget.spend(EgressBudget::framed(page.size()));
            longest_gap_ns = std::max(longest_gap_ns, now_ns - last_page_ns);
            last_page_ns = now_ns;
            return true;
          });
    }
    EXPECT_EQ(documents, size == EgressBudget::kMaxPayloadBytes ? 1u : 0u);
    if (size > EgressBudget::kMaxPayloadBytes) {
      EXPECT_LE(longest_gap_ns, ClientFeed::kHeartbeatNs);
      EXPECT_EQ(joined, document.json);
    }
  }
}

// A graph over the burst reaches the client whole: the parts join to exactly
// one refresh's document even when the graph changes while they go, no part
// splits a UTF-8 character, and updates follow the joined graph.
// REQ-OPS-23
TEST(GraphFeed, SendsAGraphOverTheBurstInPartsOfOneRefresh) {
  constexpr std::size_t kMaxBytes = EgressBudget::kMaxPayloadBytes;
  std::string text = "{\"kind\":\"talos.system_graph\",\"pad\":\"x";
  while (text.size() <= kMaxBytes + GraphFeed::kPartBytes) text += "\u00e9";
  text += "\"}";
  const SystemGraphDocument first{
      .json = text, .structure = "a", .values = "[1]"};
  const SystemGraphDocument newer{
      .json = "{\"new\":1}", .structure = "b", .values = "[2]"};
  GraphFeed feed;
  std::vector<nlohmann::json> sent;
  std::size_t allowance = 1;
  const auto afford = [&](std::size_t bytes) {
    EXPECT_LE(bytes, kMaxBytes);
    return allowance > 0;
  };
  const auto send = [&](std::string_view message) {
    --allowance;
    sent.push_back(nlohmann::json::parse(message));
    return true;
  };
  // One part a turn, the next due at once; held back, it waits on the budget.
  EXPECT_FALSE(feed.Pump(first, 0, kMaxBytes, afford, send));
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(feed.NextDueNs(first), 0);
  EXPECT_TRUE(feed.Pump(first, 0, kMaxBytes, afford, send));
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(feed.NextDueNs(first), kNeverNs);

  // The structure changes with the first graph still on its way.
  allowance = 1000;
  const std::size_t parts = text.size() / GraphFeed::kPartBytes + 1;
  while (!sent.back()["last"].get<bool>() && sent.size() < 2 * parts) {
    EXPECT_FALSE(feed.Pump(newer, 1, kMaxBytes, afford, send));
  }
  std::string joined;
  for (std::size_t i = 0; i < sent.size(); ++i) {
    EXPECT_EQ(sent[i]["kind"], "talos.system_graph.part");
    EXPECT_EQ(sent[i]["structure"], "a");
    EXPECT_EQ(sent[i]["offset"], joined.size());
    EXPECT_EQ(sent[i]["last"], i + 1 == sent.size());
    joined += sent[i]["text"].get<std::string>();
  }
  EXPECT_EQ(joined, text);

  // The newer graph follows once a whole one may go again.
  sent.clear();
  EXPECT_FALSE(
      feed.Pump(newer, 1 + GraphFeed::kResendNs, kMaxBytes, afford, send));
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0]["new"], 1);
}

// A node restarting every second changes the graph's structure every second,
// and each change needs the whole graph, about the client's whole share for a
// second. Whole graphs go at most every GraphFeed::kResendNs and telemetry is
// held at most ClientFeeds::kHoldNs at a time, so neither the client's
// readings nor its graph go stale in Studio (one second each) during the
// crash loop, and the graph converges once it stops.
TEST(ClientFeeds, CrashLoopKeepsTelemetryAndGraphFresh) {
  constexpr std::uint32_t kChannels = 200;
  constexpr std::uint32_t kChangeStride = 3;
  const std::vector<ChannelDef> dictionary = MakeDoubleDictionary(kChannels);
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);
  // A third of the channels change every tick: about 80 kB/s of demand,
  // twice the default 4-client share.
  constexpr double kRateBytesPerS = 40000;
  constexpr int kNodes = 15;
  constexpr std::size_t kMinGraphBytes = 38000;
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  std::uint64_t refresh = 0;
  std::uint64_t restarts = 0;
  SystemGraphDocument document = BuildSystemGraph(Registry(kNodes, 0, 0));
  ASSERT_GT(document.json.size(), kMinGraphBytes);

  ClientFeeds feeds;
  EgressBudget budget;
  Mirror mirror;
  std::string held_structure;
  std::string held_values;
  std::size_t documents = 0;
  std::int64_t now_ns = 0;
  std::int64_t last_text_ns = 0;
  std::int64_t last_page_ns = 0;
  std::int64_t text_gap_ns = 0;
  std::int64_t page_gap_ns = 0;
  const auto pump = [&] {
    feeds.Pump(
        document, state, now_ns, kRateBytesPerS,
        [&](std::size_t bytes) {
          return budget.available(bytes, kRateBytesPerS, now_ns);
        },
        [&](std::string_view text) {
          budget.spend(EgressBudget::framed(text.size()));
          text_gap_ns = std::max(text_gap_ns, now_ns - last_text_ns);
          last_text_ns = now_ns;
          if (text == document.json) {
            ++documents;
            held_structure = document.structure;
            held_values = document.values;
          } else if (text.starts_with(
                         "{\"kind\":\"talos.system_graph.update\"")) {
            EXPECT_EQ(Between(text, "\"structure\":\"", "\""), held_structure);
            held_values = Between(text, "\"values\":", "}");
          }
          return true;
        },
        [&](std::string_view page) {
          budget.spend(EgressBudget::framed(page.size()));
          page_gap_ns = std::max(page_gap_ns, now_ns - last_page_ns);
          last_page_ns = now_ns;
          mirror.Apply(page);
          return true;
        });
  };

  constexpr std::uint64_t kTicks = 1200;  // 12 s at 100 Hz
  constexpr std::uint64_t kTicksPerRefresh = 25;
  constexpr std::uint64_t kTicksPerSecond = 100;
  constexpr std::uint64_t kCrashEndTick = 1000;
  constexpr int kStepsPerTick = 10;
  for (std::uint64_t tick = 1; tick <= kTicks; ++tick) {
    ASSERT_TRUE(IngestAll(
        state, TickPages(kChannels, tick, channels,
                         MakeTickValues(kChannels, tick, kChangeStride))));
    if (tick % kTicksPerRefresh == 0) {
      // A refresh every 250 ms; from 1 s to 10 s every node restarts each
      // second.
      if (tick % kTicksPerSecond == 0 && tick >= kTicksPerSecond &&
          tick <= kCrashEndTick) {
        ++restarts;
      }
      document = BuildSystemGraph(Registry(kNodes, ++refresh, restarts));
    }
    for (int ms = 0; ms < kStepsPerTick; ++ms, now_ns += kMsNs) pump();
  }
  EXPECT_LT(page_gap_ns, kStaleLimitNs);
  EXPECT_LT(text_gap_ns, kStaleLimitNs);
  EXPECT_GE(documents, 3u);
  EXPECT_LE(documents, 7u);  // at most one per kResendNs, not one a second
  // Spared a whole graph a second, telemetry keeps over 25 updates/s (235 in
  // all when every restart resends the whole graph).
  EXPECT_GT(mirror.updates, 300u);

  const std::int64_t stopped_ns = now_ns;
  constexpr std::int64_t kConvergeWindowNs = 5 * kSecNs;
  while (now_ns - stopped_ns < kConvergeWindowNs &&
         (held_values != document.values || !feeds.telemetry.current(state))) {
    now_ns += kMsNs;
    pump();
  }
  EXPECT_EQ(held_structure, document.structure);
  EXPECT_EQ(held_values, document.values);
  EXPECT_TRUE(mirror.Equals(state));
}

// One telemetry update costs more than a hold window's refill (here 850
// changing channels, about 10.8 kB, against the 10 kB a 40 kB/s share refills
// in ClientFeeds::kHoldNs) but less than the waiting whole graph: telemetry
// alone could still afford one update per window and drain the bucket every
// time, so the graph never went and the client kept the old structure
// forever. The graph reserves its share of the refill instead, so it goes
// within the derived bound, while telemetry keeps flowing beside it and every
// update the client completes is still one whole producer tick.
TEST(ClientFeeds, GraphGoesWithinItsBoundWhenAnUpdateOutcostsTheHoldWindow) {
  constexpr std::uint32_t kChannels = 850;
  const std::vector<ChannelDef> dictionary = MakeDoubleDictionary(kChannels);
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);
  constexpr double kRateBytesPerS = 40000;  // the default 4-client share
  const talos::telemetry::PageBudget pages =
      talos::telemetry::MeasurePages(dictionary);
  const double update_bytes = static_cast<double>(
      pages.value_bytes + pages.value_pages * EgressBudget::kMaxHeaderBytes);
  constexpr std::size_t kGraphBytes = 40000;
  ASSERT_GE(update_bytes, kRateBytesPerS * 1e-9 * ClientFeeds::kHoldNs);
  ASSERT_LT(update_bytes, static_cast<double>(kGraphBytes));

  // The client holds a small graph; at 3 s a node restart replaces it with a
  // whole 40 kB one while telemetry has the bucket drained.
  constexpr std::size_t kSmallGraphBytes = 1000;
  const SystemGraphDocument small{.json = std::string(kSmallGraphBytes, ' '),
                                  .structure = "0123456789abcdef",
                                  .values = "[]"};
  const SystemGraphDocument large{.json = std::string(kGraphBytes, ' '),
                                  .structure = "fedcba9876543210",
                                  .values = "[]"};
  // Bound: the graph reserves kGraphShare of the refill from the moment it
  // waits, less the deferral notices it sends meanwhile.
  const double notice_bytes = static_cast<double>(EgressBudget::framed(
      std::string_view("{\"kind\":\"talos.system_graph.deferred\","
                       "\"structure\":\"0123456789abcdef\"}")
          .size()));
  const double bound_s =
      (static_cast<double>(EgressBudget::framed(kGraphBytes)) + notice_bytes) /
      (ClientFeeds::kGraphShare * kRateBytesPerS -
       notice_bytes / (GraphFeed::kNoticeNs * 1e-9));
  const auto bound_ns = static_cast<std::int64_t>(bound_s * 1e9) + kMsNs;
  constexpr std::int64_t kMaxBoundNs = 2'100'000'000;
  ASSERT_LT(bound_ns, kMaxBoundNs);

  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  const SystemGraphDocument* document = &small;
  ClientFeeds feeds;
  EgressBudget budget;
  Mirror mirror;
  std::size_t coherent_updates = 0;
  std::size_t updates_while_waiting = 0;
  std::size_t updates_after = 0;
  std::int64_t now_ns = 0;
  std::int64_t large_sent_ns = -1;
  constexpr std::int64_t kChangeNs = 3 * kSecNs;
  const auto pump = [&] {
    feeds.Pump(
        *document, state, now_ns, kRateBytesPerS,
        [&](std::size_t bytes) {
          return budget.available(bytes, kRateBytesPerS, now_ns);
        },
        [&](std::string_view text) {
          budget.spend(EgressBudget::framed(text.size()));
          if (text == large.json) large_sent_ns = now_ns;
          return true;
        },
        [&](std::string_view page) {
          budget.spend(EgressBudget::framed(page.size()));
          const std::size_t updates = mirror.updates;
          mirror.Apply(page);
          if (mirror.updates != updates) {
            if (mirror.values ==
                MakeTickValues(kChannels, mirror.sequence_id)) {
              ++coherent_updates;
            }
            if (large_sent_ns >= 0) {
              ++updates_after;
            } else if (now_ns >= kChangeNs) {
              ++updates_while_waiting;
            }
          }
          return true;
        });
  };

  constexpr int kStepsPerTick = 10;
  for (std::uint64_t tick = 1; now_ns < kChangeNs + 2 * bound_ns; ++tick) {
    if (now_ns >= kChangeNs) document = &large;
    ASSERT_TRUE(IngestAll(state, TickPages(kChannels, tick, channels,
                                           MakeTickValues(kChannels, tick))));
    for (int ms = 0; ms < kStepsPerTick; ++ms, now_ns += kMsNs) pump();
  }
  ASSERT_GE(large_sent_ns, kChangeNs);
  EXPECT_LE(large_sent_ns - kChangeNs, bound_ns);
  EXPECT_GT(updates_while_waiting, 0u);  // thinned, not stopped
  EXPECT_GT(updates_after, 0u);
  EXPECT_EQ(coherent_updates, mirror.updates);
}

}  // namespace
}  // namespace studio
