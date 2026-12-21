// Unit tests for talOS/rtms_udp Relay state machine, clock gating, chunking,
// timestamp translation, and zero-allocation hot path.

#include "talOS/rtms_udp/relay.h"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "geometry/geometry_descriptor.h"
#include "geometry/geometry_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/schema/identity.h"
#include "world/world_descriptor.h"
#include "world/world_generated.h"

namespace talos::rtms_udp {
namespace {

template <typename M>
TimestampPatchPlan CompilePlan() {
  const auto id = schema::Of<M>();
  const std::span<const std::uint8_t> bfbs{
      reinterpret_cast<const std::uint8_t*>(id.bfbs.data()), id.bfbs.size()};
  std::string err;
  auto plan = TimestampPatchPlan::Compile(bfbs, id.name, &err);
  if (!plan) {
    ADD_FAILURE() << "TimestampPatchPlan::Compile failed for " << id.name
                  << ": " << err;
    return TimestampPatchPlan{};
  }
  return std::move(*plan);
}

struct WireChannel {
  std::vector<std::vector<std::uint8_t>> packets;
  std::size_t max_packets_reserve{64};

  WireChannel() { packets.reserve(max_packets_reserve); }
};

struct ImportedRecord {
  std::size_t index{0};
  std::int64_t publish_time_ns{0};
  std::vector<std::byte> bytes;
};

struct PeerRig {
  WireChannel outbox;
  std::vector<ImportedRecord> imported;
  std::unique_ptr<Relay> relay;

  void Create(Relay::Options opts) {
    imported.reserve(32);
    relay = std::make_unique<Relay>(
        opts,
        [this](std::span<const std::uint8_t> dgram) {
          outbox.packets.emplace_back(dgram.begin(), dgram.end());
          return UdpSendStatus::kOk;
        },
        [this](std::size_t idx, std::span<const std::byte> payload,
               std::int64_t publish_ns) {
          if (imported.size() < imported.capacity()) {
            imported.push_back(ImportedRecord{
                .index = idx,
                .publish_time_ns = publish_ns,
                .bytes = std::vector<std::byte>(payload.begin(), payload.end()),
            });
          }
          return true;
        });
  }
};

void DeliverAll(PeerRig& from, PeerRig& to, std::uint64_t arrival_now_us) {
  for (const auto& pkt : from.outbox.packets) {
    to.relay->OnDatagramReceived(pkt, arrival_now_us);
  }
  from.outbox.packets.clear();
}

// REQ-CONTRACT-03: Incoming kData is fail-closed before clock sync and never
// switches active_peer_boot_id_ on kData alone.
TEST(RtmsUdpRelayTest, FailClosedBeforeClockSyncAndIgnoresUnvalidatedData) {
  PeerRig a;
  PeerRig b;
  a.Create({.local_boot_id = 101});
  b.Create({.local_boot_id = 202});

  const auto pose_schema = schema::Of<geometry::PoseEstimate>();
  const std::size_t a_exp =
      a.relay->AddExportTopic("/pose_estimator/state", pose_schema.hash,
                              sizeof(geometry::PoseEstimate));
  b.relay->AddImportTopic("/pose_estimator/state", pose_schema.hash,
                          sizeof(geometry::PoseEstimate),
                          CompilePlan<geometry::PoseEstimate>());

  geometry::PoseEstimate msg{};
  msg.mutate_sample_time_ns(5'000'000'000ULL);
  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp, std::as_bytes(std::span{&msg, std::size_t{1}}), 5'000'000,
      5'000'000));
  DeliverAll(a, b, 10'000'000);

  const auto st = b.relay->BuildStatus(10'000'000);
  EXPECT_FALSE(st.clock_synced());
  EXPECT_FALSE(st.peer_alive());
  EXPECT_TRUE(st.alert_warning_peer_offline());
  EXPECT_FALSE(st.alert_error_clock_unsynced());
  EXPECT_EQ(st.clock_unsynced_drops_count(), 1u);
  EXPECT_EQ(st.messages_imported_count(), 0u);
  EXPECT_EQ(b.relay->active_peer_boot_id(), 0u);
  EXPECT_TRUE(b.imported.empty());
}

// REQ-CONTRACT-03, REQ-RT-06: Two-way ClockPing/ClockPong establishes causal
// offset, and multi-chunk WorldState translates sample_time_ns, active
// objects[i].last_seen_ns, and publish_time_ns with 0-sentinel preservation.
TEST(RtmsUdpRelayTest, PingPongSyncsAndTranslatesMultiChunkWorldState) {
  PeerRig a;
  PeerRig b;
  a.Create({.local_boot_id = 101});
  b.Create({.local_boot_id = 202});

  const auto world_schema = schema::Of<world::WorldState>();
  const std::size_t a_exp = a.relay->AddExportTopic(
      "/world/state", world_schema.hash, sizeof(world::WorldState));
  b.relay->AddImportTopic("/world/state", world_schema.hash,
                          sizeof(world::WorldState),
                          CompilePlan<world::WorldState>());

  // Clock A runs at 10 s; Clock B runs at 50 s (offset B - A = +40,000,000 us).
  constexpr std::uint64_t t_a0 = 10'000'000;
  constexpr std::uint64_t t_b0 = 50'000'000;
  constexpr std::uint64_t kRttUs = 400;

  b.relay->Tick(t_b0);
  ASSERT_EQ(b.outbox.packets.size(), 1u);
  DeliverAll(b, a, t_a0 + 200);
  ASSERT_EQ(a.outbox.packets.size(), 1u);
  DeliverAll(a, b, t_b0 + kRttUs);

  const auto st_b = b.relay->BuildStatus(t_b0 + kRttUs);
  EXPECT_TRUE(st_b.clock_synced());
  EXPECT_TRUE(st_b.peer_alive());
  EXPECT_EQ(st_b.clock_boot_id(), 101u);
  EXPECT_EQ(st_b.clock_round_trip_us(), kRttUs);
  EXPECT_LT(st_b.clock_uncertainty_us(), 2000u);
  EXPECT_EQ(st_b.clock_offset_us(), 40'000'000);
  EXPECT_FALSE(st_b.alert_warning_peer_offline());
  EXPECT_FALSE(st_b.alert_error_clock_unsynced());

  // Build 2072 B WorldState (2 chunks) with active + inactive array entries.
  world::WorldState ws{};
  ws.mutate_sample_time_ns(10'000'500'000ULL);
  ws.mutate_object_count(2);
  world::WorldObject obj0{};
  obj0.mutate_track_id(1);
  obj0.mutate_object_class(world::ObjectClass::GamePiece);
  obj0.mutate_tracking_state(world::TrackingState::Confirmed);
  obj0.mutate_last_seen_ns(9'800'000'000ULL);
  ws.mutable_objects()->Mutate(0, obj0);

  world::WorldObject obj1{};
  obj1.mutate_track_id(2);
  obj1.mutate_object_class(world::ObjectClass::RobotBlue);
  obj1.mutate_tracking_state(world::TrackingState::Confirmed);
  obj1.mutate_last_seen_ns(0ULL);  // 0 sentinel preserved
  ws.mutable_objects()->Mutate(1, obj1);

  world::WorldObject obj2{};
  obj2.mutate_track_id(3);
  obj2.mutate_object_class(world::ObjectClass::GamePiece);
  obj2.mutate_last_seen_ns(7'000'000'000ULL);  // past object_count
  ws.mutable_objects()->Mutate(2, obj2);

  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp, std::as_bytes(std::span{&ws, std::size_t{1}}), t_a0 + 500,
      t_a0 + 500));
  EXPECT_EQ(a.outbox.packets.size(), 2u);
  DeliverAll(a, b, t_b0 + 1000);

  ASSERT_EQ(b.imported.size(), 1u);
  EXPECT_EQ(b.imported[0].publish_time_ns,
            static_cast<std::int64_t>((t_b0 + 500) * 1000));
  world::WorldState out{};
  ASSERT_EQ(b.imported[0].bytes.size(), sizeof(world::WorldState));
  std::memcpy(&out, b.imported[0].bytes.data(), sizeof(out));
  EXPECT_EQ(out.sample_time_ns(), 50'000'500'000ULL);
  EXPECT_EQ(out.objects()->Get(0)->last_seen_ns(), 49'800'000'000ULL);
  EXPECT_EQ(out.objects()->Get(1)->last_seen_ns(), 0ULL);
  EXPECT_EQ(out.objects()->Get(2)->last_seen_ns(), 7'000'000'000ULL);
}

// REQ-CONTRACT-03: Enforces sync_stale_timeout_us, RTT outlier rejection,
// unmatched ClockPong rejection, and ClockPing-never-switches-boot rule.
TEST(RtmsUdpRelayTest, StaleTimeoutRttRejectionAndUnmatchedPongGuards) {
  PeerRig a;
  PeerRig b;
  a.Create({.local_boot_id = 101});
  b.Create({.local_boot_id = 202,
            .sync_stale_timeout_us = 200'000,
            .max_rtt_us = 50'000});

  const auto pose_schema = schema::Of<geometry::PoseEstimate>();
  const std::size_t a_exp =
      a.relay->AddExportTopic("/pose_estimator/state", pose_schema.hash,
                              sizeof(geometry::PoseEstimate));
  b.relay->AddImportTopic("/pose_estimator/state", pose_schema.hash,
                          sizeof(geometry::PoseEstimate),
                          CompilePlan<geometry::PoseEstimate>());

  // Initial sync at t = 10,000,000 us.
  b.relay->Tick(10'000'000);
  DeliverAll(b, a, 10'000'100);
  DeliverAll(a, b, 10'000'200);
  ASSERT_TRUE(b.relay->ClockSynced(10'000'200));

  // Unmatched ClockPong (bogus msg_seq) must not alter active_peer_boot_id_.
  {
    std::array<std::uint8_t, kHeaderBytes + kClockExchangePayloadBytes> buf{};
    const WireHeader hdr{
        .frame_type = FrameType::kClockPong,
        .flags = kWireFlagNone,
        .boot_id = 999,
        .topic_hash = 0,
        .schema_hash = 0,
        .msg_seq = 99999,
        .chunk_index = 0,
        .chunk_count = 1,
        .total_bytes = static_cast<std::uint16_t>(kClockExchangePayloadBytes),
        .publish_time_us = 0,
    };
    const ClockExchangePayload pong{
        .t1_us = 10'000'000, .t2_us = 10'000'100, .t3_us = 10'000'100};
    ASSERT_TRUE(EncodeHeader(hdr, buf));
    ASSERT_TRUE(EncodeClockExchange(
        FrameType::kClockPong, pong,
        std::span<std::uint8_t>{buf}.subspan(kHeaderBytes)));
    b.relay->OnDatagramReceived(buf, 10'000'300);
    EXPECT_EQ(b.relay->active_peer_boot_id(), 101u);
  }

  // RTT outlier (> max_rtt_us = 50,000 us) is rejected before boot switch.
  {
    b.relay->Tick(10'020'000);
    ASSERT_EQ(b.outbox.packets.size(), 1u);
    const auto ping_decoded = DecodeDatagram(b.outbox.packets[0]);
    ASSERT_TRUE(ping_decoded.has_value());
    b.outbox.packets.clear();

    std::array<std::uint8_t, kHeaderBytes + kClockExchangePayloadBytes> buf{};
    const WireHeader hdr{
        .frame_type = FrameType::kClockPong,
        .flags = kWireFlagNone,
        .boot_id = 555,
        .topic_hash = 0,
        .schema_hash = 0,
        .msg_seq = ping_decoded->header.msg_seq,
        .chunk_index = 0,
        .chunk_count = 1,
        .total_bytes = static_cast<std::uint16_t>(kClockExchangePayloadBytes),
        .publish_time_us = 0,
    };
    const ClockExchangePayload pong{
        .t1_us = 10'020'000, .t2_us = 10'050'000, .t3_us = 10'050'000};
    ASSERT_TRUE(EncodeHeader(hdr, buf));
    ASSERT_TRUE(EncodeClockExchange(
        FrameType::kClockPong, pong,
        std::span<std::uint8_t>{buf}.subspan(kHeaderBytes)));
    // Arrival 60,000 us after t1 > 50,000 us max_rtt_us.
    b.relay->OnDatagramReceived(buf, 10'080'000);
    EXPECT_EQ(b.relay->active_peer_boot_id(), 101u);
    EXPECT_EQ(b.relay->BuildStatus(10'080'000).rtt_rejected_count(), 1u);
  }

  // Advance past sync_stale_timeout_us (200,000 us from last exchange at
  // 10,000,200 us).
  const std::uint64_t stale_t = 10'250'000;
  EXPECT_FALSE(b.relay->ClockSynced(stale_t));
  const auto stale_st = b.relay->BuildStatus(stale_t);
  EXPECT_TRUE(stale_st.alert_warning_peer_offline());
  EXPECT_FALSE(stale_st.alert_error_clock_unsynced());

  geometry::PoseEstimate msg{};
  msg.mutate_sample_time_ns(10'250'000'000ULL);
  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp, std::as_bytes(std::span{&msg, std::size_t{1}}), stale_t, stale_t));
  DeliverAll(a, b, stale_t);
  EXPECT_EQ(b.relay->BuildStatus(stale_t).clock_unsynced_drops_count(), 1u);
  EXPECT_TRUE(b.imported.empty());
}

// REQ-CONTRACT-03: Enforces pre-reassembly schema filtering, alert windows,
// and peer boot restart resync.
TEST(RtmsUdpRelayTest, SchemaMismatchAndPeerRestartResync) {
  PeerRig a;
  PeerRig b;
  a.Create({.local_boot_id = 101});
  b.Create({.local_boot_id = 202});

  const auto pose_schema = schema::Of<geometry::PoseEstimate>();
  const std::size_t a_exp =
      a.relay->AddExportTopic("/pose_estimator/state", pose_schema.hash,
                              sizeof(geometry::PoseEstimate));
  b.relay->AddImportTopic("/pose_estimator/state", pose_schema.hash,
                          sizeof(geometry::PoseEstimate),
                          CompilePlan<geometry::PoseEstimate>());

  // Sync peer A (101) -> peer B (202).
  b.relay->Tick(1'000'000);
  DeliverAll(b, a, 1'000'100);
  DeliverAll(a, b, 1'000'200);
  ASSERT_TRUE(b.relay->ClockSynced(1'000'200));

  // Schema mismatch datagram drops pre-reassembly and triggers 1 s alert.
  {
    std::array<std::uint8_t, kHeaderBytes + sizeof(geometry::PoseEstimate)>
        bad{};
    const WireHeader hdr{
        .frame_type = FrameType::kData,
        .flags = kWireFlagNone,
        .boot_id = 101,
        .topic_hash = Fnv1a64TopicHash("/pose_estimator/state"),
        .schema_hash = pose_schema.hash ^ 1ULL,
        .msg_seq = 1,
        .chunk_index = 0,
        .chunk_count = 1,
        .total_bytes =
            static_cast<std::uint16_t>(sizeof(geometry::PoseEstimate)),
        .publish_time_us = 1'000'200,
    };
    ASSERT_TRUE(EncodeHeader(hdr, bad));
    b.relay->OnDatagramReceived(bad, 1'000'300);
    const auto st = b.relay->BuildStatus(1'000'300);
    EXPECT_EQ(st.schema_mismatch_drops_count(), 1u);
    EXPECT_TRUE(st.alert_warning_schema_mismatch());
    EXPECT_FALSE(
        b.relay->BuildStatus(2'000'300).alert_warning_schema_mismatch());
  }

  // Peer A restarts with new boot_id = 102 and clock restarted at 100,000 us.
  PeerRig a_restarted;
  a_restarted.Create({.local_boot_id = 102});
  const std::size_t a2_exp = a_restarted.relay->AddExportTopic(
      "/pose_estimator/state", pose_schema.hash,
      sizeof(geometry::PoseEstimate));

  // Unauthenticated kData from new boot_id = 102 is dropped before ClockPong.
  geometry::PoseEstimate msg{};
  msg.mutate_sample_time_ns(100'000'000ULL);
  ASSERT_TRUE(a_restarted.relay->ExportMessage(
      a2_exp, std::as_bytes(std::span{&msg, std::size_t{1}}), 100'000,
      100'000));
  DeliverAll(a_restarted, b, 1'020'000);
  EXPECT_EQ(b.relay->active_peer_boot_id(), 101u);
  EXPECT_EQ(b.relay->BuildStatus(1'020'000).clock_unsynced_drops_count(), 1u);

  // ClockPong from boot_id = 102 switches boot, resets reassembler, and
  // resumes importing.
  b.relay->Tick(1'020'100);
  DeliverAll(b, a_restarted, 100'500);
  DeliverAll(a_restarted, b, 1'020'300);
  const auto st_resynced = b.relay->BuildStatus(1'020'300);
  EXPECT_EQ(st_resynced.clock_boot_id(), 102u);
  EXPECT_EQ(st_resynced.peer_boot_resets_count(), 1u);
  EXPECT_TRUE(st_resynced.clock_synced());
  EXPECT_TRUE(st_resynced.alert_warning_peer_restarted());
  EXPECT_FALSE(b.relay->BuildStatus(2'020'300).alert_warning_peer_restarted());

  msg.mutate_sample_time_ns(120'000'000ULL);
  ASSERT_TRUE(a_restarted.relay->ExportMessage(
      a2_exp, std::as_bytes(std::span{&msg, std::size_t{1}}), 120'000,
      120'000));
  DeliverAll(a_restarted, b, 1'040'000);
  EXPECT_EQ(b.imported.size(), 1u);

  // Late packet from retired boot 101 is dropped.
  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp, std::as_bytes(std::span{&msg, std::size_t{1}}), 1'050'000,
      1'050'000));
  DeliverAll(a, b, 1'050'000);
  EXPECT_EQ(b.relay->BuildStatus(1'050'000).clock_unsynced_drops_count(), 2u);
  EXPECT_EQ(b.imported.size(), 1u);
}

// REQ-RT-06: ExportMessage, OnDatagramReceived, Tick, and BuildStatus execute
// with zero heap allocations.
TEST(RtmsUdpRelayTest, HotPathZeroHeapAllocations) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  PeerRig a;
  PeerRig b;
  a.Create({.local_boot_id = 101});
  b.Create({.local_boot_id = 202});

  const auto world_schema = schema::Of<world::WorldState>();
  const std::size_t a_exp = a.relay->AddExportTopic(
      "/world/state", world_schema.hash, sizeof(world::WorldState));
  b.relay->AddImportTopic("/world/state", world_schema.hash,
                          sizeof(world::WorldState),
                          CompilePlan<world::WorldState>());

  // Replace import callback with one that does not allocate a std::vector.
  std::size_t imported_count = 0;
  b.relay = std::make_unique<Relay>(
      Relay::Options{.local_boot_id = 202},
      [&b](std::span<const std::uint8_t> dgram) {
        if (b.outbox.packets.size() < b.outbox.max_packets_reserve) {
          b.outbox.packets.emplace_back(dgram.begin(), dgram.end());
        }
        return UdpSendStatus::kOk;
      },
      [&imported_count](std::size_t, std::span<const std::byte>, std::int64_t) {
        ++imported_count;
        return true;
      });
  b.relay->AddImportTopic("/world/state", world_schema.hash,
                          sizeof(world::WorldState),
                          CompilePlan<world::WorldState>());
  // Pre-allocate packet slots in outbox vectors so test storage never allocs.
  a.outbox.packets.resize(16);
  a.outbox.packets.clear();
  b.outbox.packets.resize(16);
  b.outbox.packets.clear();
  for (std::size_t i = 0; i < 4; ++i) {
    a.outbox.packets.emplace_back(kMaxDatagramBytes);
    b.outbox.packets.emplace_back(kMaxDatagramBytes);
  }
  a.outbox.packets.clear();
  b.outbox.packets.clear();

  // Warm up ping/pong + 1 WorldState transfer.
  std::uint64_t now_us = 1'000'000;
  b.relay->Tick(now_us);
  DeliverAll(b, a, now_us + 100);
  DeliverAll(a, b, now_us + 200);
  ASSERT_TRUE(b.relay->ClockSynced(now_us + 200));

  world::WorldState ws{};
  ws.mutate_sample_time_ns(1'000'000'000ULL);
  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp, std::as_bytes(std::span{&ws, std::size_t{1}}), now_us, now_us));
  DeliverAll(a, b, now_us + 300);
  ASSERT_EQ(imported_count, 1u);

  // Measure hot path with fixed pre-reserved std::array buffers for transport.
  std::array<std::array<std::uint8_t, kMaxDatagramBytes>, 4> a_ring{};
  std::array<std::size_t, 4> a_lens{};
  std::size_t a_count = 0;
  std::array<std::array<std::uint8_t, kMaxDatagramBytes>, 4> b_ring{};
  std::array<std::size_t, 4> b_lens{};
  std::size_t b_count = 0;

  a.relay = std::make_unique<Relay>(
      Relay::Options{.local_boot_id = 101},
      [&](std::span<const std::uint8_t> dgram) {
        std::memcpy(a_ring[a_count].data(), dgram.data(), dgram.size());
        a_lens[a_count++] = dgram.size();
        return UdpSendStatus::kOk;
      },
      [](std::size_t, std::span<const std::byte>, std::int64_t) {
        return true;
      });
  const std::size_t a_exp2 = a.relay->AddExportTopic(
      "/world/state", world_schema.hash, sizeof(world::WorldState));

  b.relay = std::make_unique<Relay>(
      Relay::Options{.local_boot_id = 202},
      [&](std::span<const std::uint8_t> dgram) {
        std::memcpy(b_ring[b_count].data(), dgram.data(), dgram.size());
        b_lens[b_count++] = dgram.size();
        return UdpSendStatus::kOk;
      },
      [&imported_count](std::size_t, std::span<const std::byte>, std::int64_t) {
        ++imported_count;
        return true;
      });
  b.relay->AddImportTopic("/world/state", world_schema.hash,
                          sizeof(world::WorldState),
                          CompilePlan<world::WorldState>());

  testing::AllocationProbe probe;
  probe.start();
  now_us += 20'000;
  b.relay->Tick(now_us);
  for (std::size_t i = 0; i < b_count; ++i) {
    a.relay->OnDatagramReceived({b_ring[i].data(), b_lens[i]}, now_us + 100);
  }
  b_count = 0;
  for (std::size_t i = 0; i < a_count; ++i) {
    b.relay->OnDatagramReceived({a_ring[i].data(), a_lens[i]}, now_us + 200);
  }
  a_count = 0;
  ASSERT_TRUE(a.relay->ExportMessage(
      a_exp2, std::as_bytes(std::span{&ws, std::size_t{1}}), now_us + 300,
      now_us + 300));
  for (std::size_t i = 0; i < a_count; ++i) {
    b.relay->OnDatagramReceived({a_ring[i].data(), a_lens[i]}, now_us + 400);
  }
  a_count = 0;
  (void)b.relay->BuildStatus(now_us + 400);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(imported_count, 2u);
}

// REQ-CONTRACT-03, REQ-RT-06: Sent-ping ring covers max_rtt_us (450 ms RTT at
// 50 Hz ping cadence does not wrap and drop the outstanding ping).
TEST(RtmsUdpRelayTest, LongRtt450MsWithinMaxRttSucceedsWith50HzPings) {
  std::vector<std::vector<std::uint8_t>> tx_packets;
  Relay relay{Relay::Options{.local_boot_id = 101,
                             .sync_stale_timeout_us = 1'000'000,
                             .max_rtt_us = 500'000},
              [&](std::span<const std::uint8_t> dgram) {
                tx_packets.emplace_back(dgram.begin(), dgram.end());
                return UdpSendStatus::kOk;
              },
              [](std::size_t, std::span<const std::byte>, std::int64_t) {
                return true;
              }};

  std::uint64_t now_us = 10'000'000;
  relay.Tick(now_us);
  ASSERT_EQ(tx_packets.size(), 1u);

  const auto decoded_ping = DecodeDatagram(tx_packets[0]);
  ASSERT_TRUE(decoded_ping.has_value());
  ASSERT_EQ(decoded_ping->header.frame_type, FrameType::kClockPing);
  const auto ping_clock =
      DecodeClockExchange(FrameType::kClockPing, decoded_ping->payload);
  ASSERT_TRUE(ping_clock.has_value());
  const std::uint64_t first_t1_us = ping_clock->t1_us;

  // Advance 440 ms at 50 Hz (22 additional pings) before the first pong
  // arrives.
  for (int i = 0; i < 22; ++i) {
    now_us += 20'000;
    relay.Tick(now_us);
  }
  ASSERT_EQ(tx_packets.size(), 23u);

  // Inject ClockPong for the initial ping at 450 ms RTT (<= 500 ms max_rtt_us).
  now_us = 10'000'000 + 450'000;
  std::array<std::uint8_t, kMaxDatagramBytes> pong_buf{};
  WireHeader pong_hdr{};
  pong_hdr.frame_type = FrameType::kClockPong;
  pong_hdr.boot_id = 909;
  pong_hdr.msg_seq = 1;
  pong_hdr.total_bytes = kClockExchangePayloadBytes;
  std::array<std::uint8_t, kClockExchangePayloadBytes> pong_payload{};
  ASSERT_TRUE(EncodeClockExchange(
      FrameType::kClockPong,
      ClockExchangePayload{
          .t1_us = first_t1_us, .t2_us = 50'450'000, .t3_us = 50'450'000},
      pong_payload));
  std::size_t pong_len = 0;
  ASSERT_TRUE(EncodeDatagram(pong_hdr, pong_payload, pong_buf, &pong_len));
  ASSERT_GT(pong_len, 0u);

  relay.OnDatagramReceived({pong_buf.data(), pong_len}, now_us);
  EXPECT_TRUE(relay.ClockSynced(now_us));
  EXPECT_EQ(relay.active_peer_boot_id(), 909u);
}

}  // namespace
}  // namespace talos::rtms_udp
