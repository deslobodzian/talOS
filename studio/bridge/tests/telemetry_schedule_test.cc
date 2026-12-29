#include "studio/bridge/telemetry_schedule.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "studio/bridge/tests/telemetry_test_support.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio {
namespace {

using talos::telemetry::ChannelDef;
using telemetry_test::Between;
using telemetry_test::DictionaryPages;
using telemetry_test::IngestAll;
using telemetry_test::kDictionaryId;
using telemetry_test::kMsNs;
using telemetry_test::kRefreshPeriodNs;
using telemetry_test::kSecNs;
using telemetry_test::kStaleLimitNs;
using telemetry_test::kStream;
using telemetry_test::kTickPeriodNs;
using telemetry_test::MakeDoubleDictionary;
using telemetry_test::MakeTickValues;
using telemetry_test::Mirror;
using telemetry_test::Registry;
using telemetry_test::SequentialChannels;
using telemetry_test::SmallState;
using telemetry_test::SmallTick;
using telemetry_test::TickPages;

// REQ-RT-21
// The bridge does not poll: it runs a pass when a tick is published and
// otherwise only when its WakeSchedule says (the graph refresh, a client's
// NextDueNs, the instant a deferred send's budget refills). Driven by that
// schedule, as Bridge::service and Bridge::next_wake_ns drive it, a starved
// client still hears from the graph before Studio would mark it stale, gets
// its telemetry heartbeat on time once the producer goes quiet, and
// converges on the latest graph and tick.
TEST(WakeSchedule, PassesOnlyWhenDueKeepGraphHeartbeatAndConvergence) {
  constexpr std::uint32_t kChannels = 200;
  const std::vector<ChannelDef> dictionary = MakeDoubleDictionary(kChannels);
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);

  // As in StarvedClientKeepsTheGraphCurrentAndNeverStale: telemetry alone
  // would exhaust the share, and the whole graph takes over a second.
  constexpr double kRateBytesPerS = 20000;
  constexpr int kNodes = 9;
  constexpr std::int64_t kTicksEndNs = 3 * kSecNs;
  constexpr std::int64_t kRefreshesEndNs = 8 * kSecNs;
  constexpr std::int64_t kEndNs = 12 * kSecNs;
  TelemetryState state;
  ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
  std::uint64_t tick = 0;
  std::uint64_t refresh = 0;
  SystemGraphDocument document = BuildSystemGraph(Registry(kNodes, 0, 0));

  ClientFeeds feeds;
  EgressBudget budget;
  WakeSchedule schedule;
  schedule.check_due_ns = kNeverNs;  // no segment to check
  Mirror mirror;
  std::string held_values;
  std::int64_t now_ns = 0;
  std::int64_t last_text_ns = -1;
  std::int64_t last_page_ns = -1;
  std::int64_t longest_silence_ns = 0;
  std::int64_t longest_quiet_gap_ns = 0;
  std::size_t passes = 0;
  // One Bridge::service pass: the refresh when due, then the client's pump,
  // a budget deferral recorded in the schedule as Bridge::affordable does.
  const auto pass = [&] {
    ++passes;
    schedule.BeginPass();
    if (schedule.RefreshDue(now_ns)) {
      schedule.refreshed_ns = now_ns;
      if (now_ns <= kRefreshesEndNs) {
        document = BuildSystemGraph(Registry(kNodes, ++refresh, 0));
      }
    }
    feeds.Pump(
        document, state, now_ns, kRateBytesPerS,
        [&](std::size_t bytes) {
          if (budget.available(bytes, kRateBytesPerS, now_ns)) return true;
          schedule.Deferred(now_ns, budget.wait_ns(bytes, kRateBytesPerS));
          return false;
        },
        [&](std::string_view text) {
          budget.spend(EgressBudget::framed(text.size()));
          if (last_text_ns >= 0) {
            longest_silence_ns =
                std::max(longest_silence_ns, now_ns - last_text_ns);
          }
          last_text_ns = now_ns;
          if (text == document.json) {
            held_values = document.values;
          } else if (text.starts_with(
                         "{\"kind\":\"talos.system_graph.update\"")) {
            held_values = Between(text, "\"values\":", "}");
          }
          return true;
        },
        [&](std::string_view page) {
          budget.spend(EgressBudget::framed(page.size()));
          mirror.Apply(page);
          // Once the producer has been quiet long enough for the client to
          // catch up, its updates are heartbeats.
          if (now_ns >= kTicksEndNs + kStaleLimitNs && last_page_ns >= 0) {
            longest_quiet_gap_ns =
                std::max(longest_quiet_gap_ns, now_ns - last_page_ns);
          }
          last_page_ns = now_ns;
          return true;
        });
  };

  pass();  // the client connects
  while (now_ns < kEndNs) {
    std::int64_t next_ns = schedule.NextWakeNs(
        now_ns, false, document, [&](const auto& visit) { visit(feeds); });
    const auto next_tick_ns =
        static_cast<std::int64_t>(tick + 1) * kTickPeriodNs;
    const bool published =
        next_tick_ns <= kTicksEndNs && next_tick_ns <= next_ns;
    if (published) next_ns = next_tick_ns;  // the publication wakes the bridge
    now_ns = next_ns;
    if (published) {
      ++tick;
      ASSERT_TRUE(IngestAll(state, TickPages(kChannels, tick, channels,
                                             MakeTickValues(kChannels, tick))));
    }
    pass();
  }
  EXPECT_LT(longest_silence_ns, kStaleLimitNs);
  EXPECT_LE(longest_quiet_gap_ns, ClientFeed::kHeartbeatNs);
  EXPECT_EQ(held_values, document.values);
  EXPECT_TRUE(mirror.Equals(state));
  EXPECT_EQ(mirror.sequence_id, tick);
  // Not a poll: about one pass per tick, refresh and due message, against
  // the 12000 a 1 ms timer would make.
  constexpr std::size_t kMaxExpectedPasses = 1500;
  EXPECT_LT(passes, kMaxExpectedPasses)
      << "passes over " << kEndNs / kMsNs << " ms";
}

// REQ-RT-21
// An update the egress budget holds back is due again the instant the
// budget affords it, not at the bridge's next 250 ms refresh: the schedule
// wakes the bridge then, and the held update goes out on that pass.
TEST(WakeSchedule, ASendHeldByTheBudgetIsDueWhenTheBudgetAffordsIt) {
  constexpr double kRateBytesPerS = 4000;
  const TelemetryState state = SmallState();
  const SystemGraphDocument no_graph;
  ClientFeeds feeds;
  EgressBudget budget;
  ASSERT_TRUE(budget.available(0, kRateBytesPerS, 0));
  budget.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes));  // dry
  WakeSchedule schedule;
  schedule.check_due_ns = kNeverNs;
  std::size_t pages = 0;
  const auto pass = [&](std::int64_t now_ns) {
    schedule.BeginPass();
    feeds.Pump(
        no_graph, state, now_ns, kRateBytesPerS,
        [&](std::size_t bytes) {
          if (budget.available(bytes, kRateBytesPerS, now_ns)) return true;
          schedule.Deferred(now_ns, budget.wait_ns(bytes, kRateBytesPerS));
          return false;
        },
        [](std::string_view) { return true; },
        [&](std::string_view page) {
          budget.spend(EgressBudget::framed(page.size()));
          ++pages;
          return true;
        });
    return schedule.NextWakeNs(now_ns, false, no_graph,
                               [&](const auto& visit) { visit(feeds); });
  };

  const std::int64_t due_ns = pass(0);
  ASSERT_EQ(pages, 0u) << "the dry budget sent a page";
  EXPECT_LT(due_ns, WakeSchedule::kSystemRefreshNs)
      << "a held send waits for the next refresh";
  pass(due_ns - 1);
  EXPECT_EQ(pages, 0u) << "affordable before the wake the schedule set, "
                       << due_ns;
  pass(due_ns);
  EXPECT_GE(pages, 1u) << "not sent at the wake the schedule set, " << due_ns;
}

// REQ-OPS-23
TEST(ClientSendBuffer, HoldsAQuarterSecondOfTheShareAboveAFloor) {
  // max_clients = 1: the whole budget, so a 250 ms round trip still
  // carries the client's share.
  EXPECT_EQ(ClientSendBuffer::Bytes(160000), 40000);
  EXPECT_EQ(ClientSendBuffer::Bytes(80000), 20000);
  // At and below 65,536 B/s (max_clients >= 3) the floor holds.
  EXPECT_EQ(ClientSendBuffer::Bytes(65536), 16 * 1024);
  EXPECT_EQ(ClientSendBuffer::Bytes(40000), 16 * 1024);
  EXPECT_EQ(ClientSendBuffer::Bytes(2500), 16 * 1024);
}

// Clients that each take one send when the bucket holds a token, in the
// order the bridge offered them.
struct Grants {
  int tokens = 0;
  std::string order;
  bool operator()(char client) {
    if (tokens == 0) return false;
    --tokens;
    order.push_back(client);
    return true;
  }
};

// REQ-OPS-23
TEST(ClientRotation, ADrainedClientWaitsForItsTurn) {
  ClientRotation<char> rotation;
  for (const char client : {'a', 'b', 'c'}) rotation.Add(client);
  Grants grants;
  for (int pass = 0; pass < 4; ++pass) {
    grants.tokens = 1;
    rotation.Pass(grants);
  }
  // `a` was just sent to, its output was partly buffered, and it drained
  // with one send's budget in the bucket: `b` is owed that send.
  grants.tokens = 1;
  rotation.Drained('a', grants);
  EXPECT_EQ(grants.order, "abcab");
}

// REQ-OPS-23
TEST(ClientRotation, ADisconnectDoesNotSkipTheClientOwedTheTurn) {
  ClientRotation<char> rotation;
  for (const char client : {'a', 'b', 'c'}) rotation.Add(client);
  Grants grants;
  for (int pass = 0; pass < 2; ++pass) {
    grants.tokens = 1;
    rotation.Pass(grants);
  }
  // `c` is owed the next send when `b`, ahead of it, disconnects.
  rotation.Remove('b');
  grants.tokens = 1;
  rotation.Pass(grants);
  EXPECT_EQ(grants.order, "abc");
}

// REQ-OPS-23
// Under a 64-client continuous small-update flood, a client waiting on a large
// graph message (60,000 B, and at the exact kBurstBytes boundary) is reserved
// the shared bucket after kSharedReserveDelayNs and sends strictly within
// kSharedReserveDelayNs + G / R_shared, driven purely by WakeSchedule; a
// graph one byte past kBurstBytes goes in parts, never whole, and stalls
// neither the client's own telemetry nor others.
TEST(SharedReservation, LargeMessageSendsWithinBoundUnderSixtyFourClientFlood) {
  constexpr std::size_t kClients = 64;
  constexpr double kSharedRateBytesPerS = 112000;  // default programmer share
  constexpr double kClientRateBytesPerS =
      kSharedRateBytesPerS / static_cast<double>(kClients);
  constexpr std::uint32_t kChannels = 80;
  const std::vector<ChannelDef> dictionary =
      MakeDoubleDictionary(kChannels, "test/state/ch_");
  const std::vector<std::uint32_t> channels = SequentialChannels(kChannels);

  constexpr std::size_t kLargeGraphBytes = 60000;
  constexpr std::size_t kSmallGraphBytes = 400;
  for (const std::size_t graph_bytes :
       {kLargeGraphBytes, EgressBudget::kMaxPayloadBytes,
        EgressBudget::kMaxPayloadBytes + 1}) {
    SCOPED_TRACE(graph_bytes);
    const bool fits_burst = graph_bytes <= EgressBudget::kMaxPayloadBytes;

    TelemetryState state;
    ASSERT_TRUE(IngestAll(state, DictionaryPages(dictionary)));
    ASSERT_TRUE(IngestAll(state, TickPages(kChannels, 1, channels,
                                           MakeTickValues(kChannels, 1))));

    const SystemGraphDocument small_graph{
        .json = std::string(kSmallGraphBytes, 's'),
        .structure = "0123456789abcdef",
        .values = "[]"};
    const SystemGraphDocument large_graph{.json = std::string(graph_bytes, 'g'),
                                          .structure = "fedcba9876543210",
                                          .values = "[]"};

    struct Peer {
      EgressBudget budget;
      ClientFeeds feeds;
      std::int64_t large_sent_ns = -1;
      std::size_t binary_sends = 0;
    };
    std::vector<Peer> peers(kClients);
    ClientRotation<std::size_t> rotation;
    SharedReservation<std::size_t> reservation;
    // Sync all 64 clients at t = 0 so by t0 = GraphFeed::kResendNs client 0
    // already holds small_graph (making both large_graph and deferral notices
    // eligible at t0) and clients 1..63 send only small delta updates.
    constexpr std::int64_t kStartNs = GraphFeed::kResendNs;
    for (std::size_t i = 0; i < kClients; ++i) {
      rotation.Add(i);
      peers[i].feeds.Pump(
          small_graph, state, 0, kClientRateBytesPerS,
          [](std::size_t) { return true; },
          [](std::string_view) { return true; },
          [](std::string_view) { return true; });
    }

    EgressBudget shared;
    ASSERT_TRUE(shared.available(0, kSharedRateBytesPerS, kStartNs));
    shared.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes));  // empty
    WakeSchedule schedule;
    schedule.refreshed_ns = kStartNs;
    schedule.check_due_ns = kNeverNs;

    std::size_t total_shared_bytes =
        static_cast<std::size_t>(EgressBudget::kBurstBytes);
    std::size_t passes = 0;
    const auto run_pass = [&](std::int64_t now_ns) {
      ++passes;
      schedule.BeginPass();
      if (schedule.RefreshDue(now_ns)) schedule.refreshed_ns = now_ns;
      reservation.Pass(rotation, now_ns, [&](std::size_t idx) {
        const SystemGraphDocument& doc = idx == 0 ? large_graph : small_graph;
        bool sent = false;
        peers[idx].feeds.Pump(
            doc, state, now_ns, kClientRateBytesPerS,
            [&](std::size_t framed, ClientFeeds::Feed feed) {
              if (!reservation.MaySpend(idx, framed, peers[idx].budget,
                                        kClientRateBytesPerS, now_ns)) {
                return false;
              }
              const bool fits_own = peers[idx].budget.available(
                  framed, kClientRateBytesPerS, now_ns);
              const bool fits_shared =
                  shared.available(framed, kSharedRateBytesPerS, now_ns);
              if (!fits_own || !fits_shared) {
                std::int64_t wait_ns = fits_own
                                           ? 0
                                           : peers[idx].budget.wait_ns(
                                                 framed, kClientRateBytesPerS);
                if (!fits_shared) {
                  wait_ns = std::max(
                      wait_ns, shared.wait_ns(framed, kSharedRateBytesPerS));
                }
                schedule.Deferred(now_ns, wait_ns);
                if (fits_own) reservation.BlockedOnShared(idx, framed, feed);
                return false;
              }
              return true;
            },
            [&](std::string_view text) {
              const std::size_t framed = EgressBudget::framed(text.size());
              peers[idx].budget.spend(framed);
              shared.spend(framed);
              total_shared_bytes += framed;
              reservation.OnSend(idx);
              if (idx == 0 && text == large_graph.json) {
                peers[idx].large_sent_ns = now_ns;
              }
              sent = true;
              return true;
            },
            [&](std::string_view page) {
              const std::size_t framed = EgressBudget::framed(page.size());
              peers[idx].budget.spend(framed);
              shared.spend(framed);
              total_shared_bytes += framed;
              reservation.OnSend(idx);
              ++peers[idx].binary_sends;
              sent = true;
              return true;
            },
            reservation.PreferTelemetry(idx));
        return sent;
      });
    };

    const std::int64_t bound_ns =
        kSharedReserveDelayNs +
        static_cast<std::int64_t>(
            std::ceil(static_cast<double>(EgressBudget::framed(graph_bytes)) /
                      kSharedRateBytesPerS * 1e9));
    constexpr std::int64_t kEndNs = kStartNs + 2 * kSecNs;
    std::int64_t now_ns = kStartNs;
    std::uint64_t tick = 1;
    run_pass(now_ns);
    while (now_ns < kEndNs) {
      std::int64_t next_ns = schedule.NextWakeNs(
          now_ns, false, small_graph, [&](const auto& visit) {
            visit(reservation);
            for (const Peer& peer : peers) visit(peer.feeds);
          });
      const std::int64_t next_tick_ns =
          kStartNs + static_cast<std::int64_t>(tick) * kTickPeriodNs;
      const bool published = next_tick_ns <= next_ns;
      if (published) next_ns = next_tick_ns;
      now_ns = next_ns;
      if (published) {
        ++tick;
        ASSERT_TRUE(
            IngestAll(state, TickPages(kChannels, tick, channels,
                                       MakeTickValues(kChannels, tick))));
      }
      run_pass(now_ns);
    }

    if (fits_burst) {
      ASSERT_GE(peers[0].large_sent_ns, kStartNs)
          << "client 0's " << graph_bytes << " B graph was starved";
      EXPECT_LE(peers[0].large_sent_ns - kStartNs, bound_ns);
    } else {
      EXPECT_EQ(peers[0].large_sent_ns, -1);
      // The oversized graph's parts never blocked client 0's own telemetry or
      // any peer.
      EXPECT_GT(peers[0].binary_sends, 0u);
      EXPECT_LE(static_cast<double>(reservation.reserved_bytes()),
                EgressBudget::kBurstBytes);
    }
    // Other clients kept receiving updates, and total egress stayed in budget.
    std::size_t other_sends = 0;
    for (std::size_t i = 1; i < kClients; ++i) {
      other_sends += peers[i].binary_sends;
    }
    EXPECT_GT(other_sends, 50u);
    constexpr std::size_t kMaxExpectedPasses = 1000;
    EXPECT_LT(passes, kMaxExpectedPasses)
        << "WakeSchedule should wake on duties, not spin";
    EXPECT_LE(static_cast<double>(total_shared_bytes),
              EgressBudget::kBurstBytes +
                  kSharedRateBytesPerS *
                      static_cast<double>(now_ns - kStartNs) * 1e-9 +
                  1.0);
  }
}

// REQ-OPS-23
// A client waiting on a large telemetry dictionary page is not preempted or
// starved by its own periodic system_graph.update (500 ms) or by flooding
// peers: it sends strictly within kSharedReserveDelayNs + G / R_shared.
TEST(SharedReservation,
     WaitingDictionaryPageSendsWithinBoundBesideGraphUpdates) {
  constexpr std::size_t kClients = 8;
  constexpr double kSharedRateBytesPerS = 112000;
  constexpr double kClientRateBytesPerS =
      kSharedRateBytesPerS / static_cast<double>(kClients);
  // 220 channels with long names produces a ~16 KB first dictionary page.
  constexpr int kLargeDictChannels = 220;
  std::vector<ChannelDef> large_dict;
  large_dict.reserve(kLargeDictChannels);
  for (int i = 0; i < kLargeDictChannels; ++i) {
    large_dict.push_back({"subsystem_alpha/telemetry_channel_with_long_name_" +
                              std::to_string(i),
                          "rad/s",
                          {},
                          Talos::Telemetry::ChannelKind_Double});
  }
  const std::vector<std::string> large_pages =
      DictionaryPages(large_dict, kStream, kDictionaryId + 1);
  ASSERT_FALSE(large_pages.empty());
  const std::size_t page0_framed = EgressBudget::framed(large_pages[0].size());
  constexpr std::size_t kMinLargePageBytes = 10000;
  ASSERT_GT(page0_framed, kMinLargePageBytes);
  ASSERT_LE(static_cast<double>(page0_framed), EgressBudget::kBurstBytes);

  TelemetryState small_state = SmallState();
  TelemetryState large_state;
  ASSERT_TRUE(IngestAll(large_state, large_pages));

  constexpr int kGraphNodes = 4;
  SystemGraphDocument graph = BuildSystemGraph(Registry(kGraphNodes, 0, 0));
  struct Peer {
    EgressBudget budget;
    ClientFeeds feeds;
    std::int64_t dict_sent_ns = -1;
  };
  std::vector<Peer> peers(kClients);
  ClientRotation<std::size_t> rotation;
  SharedReservation<std::size_t> reservation;
  for (std::size_t i = 0; i < kClients; ++i) {
    rotation.Add(i);
    peers[i].feeds.Pump(
        graph, small_state, 0, kClientRateBytesPerS,
        [](std::size_t) { return true; }, [](std::string_view) { return true; },
        [](std::string_view) { return true; });
  }
  // Client 0's own bucket holds just enough for page 0 so any small graph
  // update sent ahead of it would dip `own` below page 0.
  ASSERT_TRUE(peers[0].budget.available(0, kClientRateBytesPerS, 0));
  peers[0].budget.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes) -
                        page0_framed);

  EgressBudget shared;
  ASSERT_TRUE(shared.available(0, kSharedRateBytesPerS, 0));
  shared.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes));

  const std::int64_t bound_ns =
      kSharedReserveDelayNs +
      static_cast<std::int64_t>(std::ceil(static_cast<double>(page0_framed) /
                                          kSharedRateBytesPerS * 1e9));

  constexpr std::int64_t kRunDurationNs = 1'500 * kMsNs;
  std::uint64_t refresh = 0;
  for (std::int64_t now_ns = 0; now_ns <= kRunDurationNs; now_ns += kMsNs) {
    if (now_ns > 0 && now_ns % kRefreshPeriodNs == 0) {
      graph = BuildSystemGraph(Registry(kGraphNodes, ++refresh, 0));
    }
    // Peers 1..7 keep receiving new small ticks to drain shared.
    if (now_ns % kTickPeriodNs == 0) {
      ASSERT_TRUE(IngestAll(small_state,
                            SmallTick(static_cast<double>(now_ns),
                                      static_cast<std::uint64_t>(now_ns))));
    }
    reservation.Pass(rotation, now_ns, [&](std::size_t idx) {
      const TelemetryState& st = idx == 0 ? large_state : small_state;
      bool sent = false;
      peers[idx].feeds.Pump(
          graph, st, now_ns, kClientRateBytesPerS,
          [&](std::size_t framed, ClientFeeds::Feed feed) {
            if (!reservation.MaySpend(idx, framed, peers[idx].budget,
                                      kClientRateBytesPerS, now_ns)) {
              return false;
            }
            const bool fits_own = peers[idx].budget.available(
                framed, kClientRateBytesPerS, now_ns);
            const bool fits_shared =
                shared.available(framed, kSharedRateBytesPerS, now_ns);
            if (!fits_own || !fits_shared) {
              if (fits_own) reservation.BlockedOnShared(idx, framed, feed);
              return false;
            }
            return true;
          },
          [&](std::string_view text) {
            const std::size_t framed = EgressBudget::framed(text.size());
            peers[idx].budget.spend(framed);
            shared.spend(framed);
            reservation.OnSend(idx);
            sent = true;
            return true;
          },
          [&](std::string_view page) {
            const std::size_t framed = EgressBudget::framed(page.size());
            peers[idx].budget.spend(framed);
            shared.spend(framed);
            reservation.OnSend(idx);
            if (idx == 0 && page == large_pages[0] &&
                peers[0].dict_sent_ns < 0) {
              peers[0].dict_sent_ns = now_ns;
            }
            sent = true;
            return true;
          },
          reservation.PreferTelemetry(idx));
      return sent;
    });
  }
  ASSERT_GE(peers[0].dict_sent_ns, 0);
  EXPECT_LE(peers[0].dict_sent_ns, bound_ns);
}

// REQ-OPS-23
// Disconnecting or backpressuring the reserved client immediately releases
// the shared-bucket reservation so other clients are never stalled.
TEST(SharedReservation,
     DisconnectAndBackpressureReleaseReservationImmediately) {
  for (const bool disconnect : {true, false}) {
    SCOPED_TRACE(disconnect ? "disconnect" : "backpressure");
    constexpr double kSharedRateBytesPerS = 160000;
    constexpr double kClientRateBytesPerS = 80000;
    constexpr std::size_t kLargeBytes = 60000;
    constexpr std::size_t kSmallBytes = 1000;

    ClientRotation<int> rotation;
    SharedReservation<int> reservation;
    rotation.Add(0);
    rotation.Add(1);

    EgressBudget own[2];
    EgressBudget shared;
    ASSERT_TRUE(shared.available(0, kSharedRateBytesPerS, 0));
    shared.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes));  // empty

    bool backpressured = false;
    std::size_t client1_sends = 0;
    const auto pass = [&](std::int64_t now_ns) {
      reservation.Pass(rotation, now_ns, [&](int idx) {
        const std::size_t want = idx == 0 ? kLargeBytes : kSmallBytes;
        if (!reservation.MaySpend(idx, want, own[idx], kClientRateBytesPerS,
                                  now_ns)) {
          return false;
        }
        const bool fits_own =
            own[idx].available(want, kClientRateBytesPerS, now_ns);
        const bool fits_shared =
            shared.available(want, kSharedRateBytesPerS, now_ns);
        const bool buffered = idx == 0 && backpressured;
        if (!fits_own || !fits_shared) {
          if (fits_own && !buffered) {
            reservation.BlockedOnShared(idx, want, ClientFeeds::Feed::kGraph);
          }
          return false;
        }
        if (buffered) return false;
        own[idx].spend(want);
        shared.spend(want);
        reservation.OnSend(idx);
        if (idx == 1) ++client1_sends;
        return true;
      });
    };

    // Wait past kSharedReserveDelayNs while client 1 drains shared.
    for (std::int64_t now_ns = 0; now_ns < kSharedReserveDelayNs;
         now_ns += kTickPeriodNs) {
      pass(now_ns);
    }
    EXPECT_GT(client1_sends, 0u);
    pass(kSharedReserveDelayNs);
    ASSERT_EQ(reservation.reserved(), std::optional<int>{0});

    // While client 0 holds the reservation, client 1 cannot spend shared.
    const std::size_t sends_at_reserve = client1_sends;
    pass(kSharedReserveDelayNs + 20 * kMsNs);
    EXPECT_EQ(client1_sends, sends_at_reserve);

    // Client 0 disconnects or backs up: reservation clears and client 1 sends
    // immediately on the next pass.
    if (disconnect) {
      reservation.Remove(0);
      rotation.Remove(0);
      EXPECT_FALSE(reservation.reserved().has_value());
    } else {
      backpressured = true;
    }
    pass(kSharedReserveDelayNs + 30 * kMsNs);
    EXPECT_FALSE(reservation.reserved().has_value());
    EXPECT_GT(client1_sends, sends_at_reserve);
  }

  // A message over kBurstBytes can never fit and is never reserved.
  ClientRotation<int> rotation;
  SharedReservation<int> reservation;
  rotation.Add(0);
  reservation.Pass(rotation, 0, [&](int idx) {
    reservation.BlockedOnShared(
        idx, static_cast<std::size_t>(EgressBudget::kBurstBytes) + 1,
        ClientFeeds::Feed::kGraph);
    return false;
  });
  reservation.Pass(rotation, kSharedReserveDelayNs, [&](int idx) {
    reservation.BlockedOnShared(
        idx, static_cast<std::size_t>(EgressBudget::kBurstBytes) + 1,
        ClientFeeds::Feed::kGraph);
    return false;
  });
  EXPECT_FALSE(reservation.reserved().has_value());
  EXPECT_EQ(reservation.NextDueNs(), kNeverNs);
}

// REQ-OPS-23
// Multiple clients waiting simultaneously on large messages are served FIFO
// (tie-broken by rotation order) within kSharedReserveDelayNs + k * G / R.
TEST(SharedReservation, MultipleWaitingLargeClientsAreServedFifoWithinBound) {
  constexpr std::size_t kLargeClients = 4;
  constexpr std::size_t kTotalClients = 8;
  constexpr double kSharedRateBytesPerS = 160000;
  constexpr double kClientRateBytesPerS =
      kSharedRateBytesPerS / static_cast<double>(kTotalClients);
  constexpr std::size_t kLargeBytes = 60000;
  constexpr std::size_t kSmallBytes = 1000;

  ClientRotation<std::size_t> rotation;
  SharedReservation<std::size_t> reservation;
  std::vector<EgressBudget> own(kTotalClients);
  std::vector<bool> large_done(kLargeClients, false);
  std::vector<std::size_t> completion_order;
  std::vector<std::int64_t> completion_ns(kLargeClients, -1);
  for (std::size_t i = 0; i < kTotalClients; ++i) rotation.Add(i);

  EgressBudget shared;
  ASSERT_TRUE(shared.available(0, kSharedRateBytesPerS, 0));
  shared.spend(static_cast<std::size_t>(EgressBudget::kBurstBytes));

  constexpr std::int64_t kRunDurationNs = 3 * kSecNs;
  for (std::int64_t now_ns = 0; now_ns <= kRunDurationNs; now_ns += kMsNs) {
    reservation.Pass(rotation, now_ns, [&](std::size_t idx) {
      const bool needs_large = idx < kLargeClients && !large_done[idx];
      const std::size_t want = needs_large ? kLargeBytes : kSmallBytes;
      if (!reservation.MaySpend(idx, want, own[idx], kClientRateBytesPerS,
                                now_ns)) {
        return false;
      }
      const bool fits_own =
          own[idx].available(want, kClientRateBytesPerS, now_ns);
      const bool fits_shared =
          shared.available(want, kSharedRateBytesPerS, now_ns);
      if (!fits_own || !fits_shared) {
        if (fits_own) {
          reservation.BlockedOnShared(idx, want, ClientFeeds::Feed::kGraph);
        }
        return false;
      }
      own[idx].spend(want);
      shared.spend(want);
      reservation.OnSend(idx);
      if (needs_large) {
        large_done[idx] = true;
        completion_order.push_back(idx);
        completion_ns[idx] = now_ns;
      }
      return true;
    });
  }

  ASSERT_EQ(completion_order, (std::vector<std::size_t>{0, 1, 2, 3}));
  const std::int64_t per_client_ns = static_cast<std::int64_t>(
      std::ceil(static_cast<double>(kLargeBytes) / kSharedRateBytesPerS * 1e9));
  for (std::size_t i = 0; i < kLargeClients; ++i) {
    EXPECT_LE(completion_ns[i],
              kSharedReserveDelayNs +
                  static_cast<std::int64_t>(i + 1) * per_client_ns + kMsNs)
        << "large client " << i;
  }
}

// REQ-OPS-23, REQ-OPS-30, REQ-OPS-36
// A one-shot deadline timer that fires even 1 ns before its recorded due_ns
// (e.g. timer coalescing or clock slack) must clear due_ns in OnFired() so the
// next pass re-arms the timer instead of hanging permanently.
TEST(DeadlineTimer, RearmsAfterEarlyOneShotFire) {
  DeadlineTimer timer;
  constexpr std::int64_t kStartNs = kSecNs;
  constexpr std::int64_t kDutyNs = kRefreshPeriodNs;

  // Initial arm: 250 ms.
  ASSERT_EQ(timer.ArmMs(kStartNs, kStartNs + kDutyNs), std::optional<int>{250});
  EXPECT_EQ(timer.due_ns, kStartNs + kDutyNs);

  // Mid-interval non-timer wake with unchanged next_ns keeps existing arm.
  EXPECT_EQ(timer.ArmMs(kStartNs + 100 * kMsNs, kStartNs + kDutyNs),
            std::nullopt);

  // Earlier duty re-arms sooner.
  EXPECT_EQ(timer.ArmMs(kStartNs + 100 * kMsNs, kStartNs + 150 * kMsNs),
            std::optional<int>{50});
  EXPECT_EQ(timer.due_ns, kStartNs + 150 * kMsNs);

  // One-shot fires 1 ns early; service advances next_ns past the old due_ns.
  // Without OnFired(), ArmMs would see due_ns > now_ns && next_ns >= due_ns
  // and skip arming permanently.
  const std::int64_t early_now_ns = timer.due_ns - 1;
  timer.OnFired();
  EXPECT_EQ(timer.due_ns, 0);
  EXPECT_EQ(timer.ArmMs(early_now_ns, early_now_ns + kDutyNs + 1),
            std::optional<int>{251});

  // Even when the next duty is still just 1 ns away after an early fire, ArmMs
  // returns at least 1 ms (never 0, which disarms us_timer_set).
  const std::int64_t early_again_ns = timer.due_ns - 1;
  timer.OnFired();
  EXPECT_EQ(timer.ArmMs(early_again_ns, early_again_ns + 1),
            std::optional<int>{1});
}

}  // namespace
}  // namespace studio
