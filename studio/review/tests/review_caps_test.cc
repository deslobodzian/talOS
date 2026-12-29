#include <gtest/gtest.h>
#include <sys/resource.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach/mach.h>
#endif

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "review_test/review_message_descriptor.h"
#include "review_test/review_message_generated.h"
#include "studio/review/review.h"
#include "studio/review/series_cache.h"
#include "studio/review/testdata/fixture.h"
#include "studio/review/tests/review_test_support.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/frames.h"

namespace studio::review {
namespace {

namespace fs = std::filesystem;
namespace tlog = talos::event::log;
using nlohmann::json;
using talos::event::Context;
using talos::event::EventKind;
using talos::event::MonotonicTime;
using talos::event::Registration;
using talos::event::SourceKind;
using talos::testing::ScopedTempDir;
using test_support::FindSample;
using test_support::kDefaultCacheBytes;
using test_support::kMs;
using test_support::kSecond;
using test_support::LogFixtureBuilder;
using test_support::MakeCustomReg;
using test_support::MakeReg;
using test_support::ManyBoolsSchema;
using test_support::NestedStructSchema;
using test_support::ReviewFixture;
using test_support::SelfContainingSchema;
using test_support::WideStructSchema;
using test_support::WriteManyBoolTopicsLog;
using testing::kStartNs;

// Current resident set size of this process in bytes, or 0 if unavailable.
std::uint64_t CurrentResidentBytes() {
#if defined(__linux__)
  std::ifstream statm{"/proc/self/statm"};
  std::uint64_t size_pages = 0;
  std::uint64_t rss_pages = 0;
  if (!(statm >> size_pages >> rss_pages)) return 0;
  const long page_bytes = ::sysconf(_SC_PAGESIZE);
  if (page_bytes <= 0) return 0;
  return rss_pages * static_cast<std::uint64_t>(page_bytes);
#elif defined(__APPLE__)
  mach_task_basic_info_data_t info{};
  mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
  if (::task_info(::mach_task_self(), MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&info),
                  &count) != KERN_SUCCESS) {
    return 0;
  }
  return info.resident_size;
#else
  return 0;
#endif
}

class ReviewCapsTest : public ReviewFixture {};

// Guards the cache's bound (--cache-mb): its accounted bytes never pass the
// capacity, the least recently used entry goes first, and an entry larger
// than the whole capacity is not kept.
// REQ-OPS-42
TEST(SeriesCacheTest, StaysUnderItsCapacityEvictingLeastRecentlyUsed) {
  const auto entry = [](std::uint32_t points) {
    auto series = std::make_shared<Series>();
    series->t_ns.assign(points, 0);
    series->min = series->max = series->last = series->t_ns;
    series->count.assign(points, 0);
    return series;
  };
  constexpr std::size_t kCapacity = std::size_t{16} * 1024;
  SeriesCache cache{kCapacity};
  cache.Put("first", entry(64));
  for (int i = 0; i < 100; ++i) {
    cache.Put("key" + std::to_string(i), entry(64));
    ASSERT_NE(cache.Get("first"), nullptr) << "evicted after " << i;
    EXPECT_LE(cache.bytes(), kCapacity) << "after " << i;
  }
  EXPECT_EQ(cache.Get("key0"), nullptr);
  EXPECT_NE(cache.Get("key99"), nullptr);
  cache.Put("huge", entry(kCapacity / 36 + 1));
  EXPECT_EQ(cache.Get("huge"), nullptr);
  EXPECT_LE(cache.bytes(), kCapacity);
}

// Guards the bound on a snapshot's reads (studio/README.md, "Reviewing a
// session"): a topic published once at the session's start, then only read
// every tick (a watcher's READ records, which hold no value), costs a
// snapshot at the end one second of reading, not a walk back over every
// second its reader touched it.
// REQ-OPS-42
TEST(SnapshotCostTest, TopicPublishedOnceIsReadFromItsOneSecond) {
  const ScopedTempDir tmp;
  const fs::path library = tmp.path() / "once";
  fs::create_directories(library / "s1");
  constexpr int kSeconds = 60;
  constexpr int kTicksPerSecond = 50;
  {
    Registration tick;
    tick.id = 1;
    tick.kind = SourceKind::TIMER;
    tick.name = "update";
    LogFixtureBuilder log(
        (library / "s1/reader.tlog").string(), "reader",
        {tick,
         MakeReg<review_test::Shot>(2, "/once/state", SourceKind::WATCHER),
         MakeReg<review_test::Shot>(3, "/every/state", SourceKind::WATCHER)},
        kStartNs, 8192);
    const review_test::Shot value{1.5, 1, review_test::Mode::IDLE, false, 7};
    const auto bytes = std::as_bytes(std::span{&value, 1});
    std::uint64_t index = 0;
    for (int k = 0; k < kSeconds * kTicksPerSecond; ++k) {
      const std::int64_t t = kStartNs + k * (kSecond / kTicksPerSecond);
      Context context{};
      context.dispatch_index = ++index;
      context.event_time = context.now = MonotonicTime::from_nanos(t);
      context.publish_time = MonotonicTime::from_nanos(t);
      context.sequence = static_cast<std::uint64_t>(k) + 1;
      context.kind = EventKind::MESSAGE;
      context.source_id = k == 0 ? 2 : 3;
      log.raw().dispatch(context, bytes);
      context.kind = EventKind::READ;
      context.source_id = 2;
      context.publish_time = MonotonicTime::from_nanos(kStartNs);
      context.sequence = 1;
      log.raw().dispatch(context, {});
    }
    log.Finish();
  }
  Review review{library, kDefaultCacheBytes};
  const Response response =
      review.Get("/review/s1/snapshot",
                 "t_ns=" + std::to_string(kStartNs + kSeconds * kSecond));
  ASSERT_EQ(response.status, 200) << response.body;
  const json channels = json::parse(response.body)["channels"];
  ASSERT_TRUE(channels.contains("once/state/position_m")) << response.body;
  EXPECT_EQ(channels["once/state/position_m"]["sample_ns"],
            std::to_string(kStartNs));
  // Each second holds 50 ticks of two records; the once topic's second and
  // the every topic's last are read, one seek each.
  const std::uint64_t second_bytes =
      kTicksPerSecond *
      (2 * sizeof(tlog::RecordHeader) + sizeof(review_test::Shot));
  EXPECT_EQ(review.last_read().seeks, 2u);
  EXPECT_LE(review.last_read().bytes, 2 * second_bytes);
}

struct SkewShot {
  std::int64_t event_s;
  std::int64_t publish_s;
  double pos;
};

struct SkewSnapExpectation {
  std::int64_t query_s;
  double expected_value;
  std::int64_t expected_sample_s;
};

struct SkewCase {
  const char* name;
  const char* session_id;
  const char* topic;
  const char* channel;
  std::array<SkewShot, 2> shots;
  std::int64_t expected_lead_s;
  std::int64_t expected_lag_s;
  std::int64_t series_start_s;
  std::int64_t series_end_s;
  double expected_series_last;
  std::vector<SkewSnapExpectation> snaps;
};

class PublishReceiptSkewTest : public ReviewFixture,
                               public ::testing::WithParamInterface<SkewCase> {
};

// Guards REQ-OPS-41/REQ-OPS-42 publish/receipt skew > 1 s: a message published
// 5 s before or after its event/receipt time is returned by both ReadSeries
// and Snapshot, and Snapshot checks overlapping seconds instead of stopping at
// the first (older-published) record it sees.
// REQ-OPS-41, REQ-OPS-42
TEST_P(PublishReceiptSkewTest, OverOneSecond) {
  const SkewCase& c = GetParam();
  const ScopedSession sess(c.session_id);
  {
    LogFixtureBuilder log(
        sess.file("obs.tlog"), "obs",
        {MakeReg<review_test::Shot>(2, c.topic, SourceKind::WATCHER)}, kStartNs,
        8192);
    for (const SkewShot& s : c.shots) {
      log.Dispatch(
          2, kStartNs + s.event_s * kSecond, kStartNs + s.publish_s * kSecond,
          review_test::Shot{s.pos, 1, review_test::Mode::IDLE, true, 1});
    }
    log.Finish();
  }
  const auto session = Session::Open(sess.dir());
  ASSERT_EQ(session->files().size(), 1u);
  EXPECT_EQ(session->files()[0].max_lead_s, c.expected_lead_s);
  EXPECT_EQ(session->files()[0].max_lag_s, c.expected_lag_s);
  const auto ref = session->Find(c.channel);
  ASSERT_TRUE(ref.has_value());

  const auto series = session->ReadSeries(
      std::span{&*ref, 1}, kStartNs + c.series_start_s * kSecond,
      kStartNs + c.series_end_s * kSecond, 2);
  ASSERT_EQ(series.size(), 1u);
  EXPECT_EQ(series[0].count[1], 1u);
  EXPECT_EQ(series[0].last[1], c.expected_series_last);

  for (const SkewSnapExpectation& exp : c.snaps) {
    const auto snap = session->Snapshot(kStartNs + exp.query_s * kSecond);
    const Sample* sample = FindSample(snap, *ref);
    ASSERT_NE(sample, nullptr);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, sample->raw),
              exp.expected_value);
    EXPECT_EQ(sample->sample_ns, kStartNs + exp.expected_sample_s * kSecond);
  }
}

INSTANTIATE_TEST_SUITE_P(
    SkewDirections, PublishReceiptSkewTest,
    ::testing::Values(SkewCase{"Lead",
                               "skew_lead",
                               "/lead/state",
                               "lead/state/position_m",
                               {{{4, 4, 40.0}, {7, 2, 20.0}}},
                               5,
                               0,
                               1,
                               3,
                               20.0,
                               {{3, 20.0, 2}, {7, 40.0, 4}}},
                      SkewCase{"Lag",
                               "skew_lag",
                               "/lag/state",
                               "lag/state/position_m",
                               {{{7, 12, 120.0}, {9, 9, 90.0}}},
                               0,
                               5,
                               11,
                               13,
                               120.0,
                               {{13, 120.0, 12}}}),
    [](const ::testing::TestParamInfo<SkewCase>& info) {
      return info.param.name;
    });

// Guards one series request's share of the heap bound (README "Reviewing a
// session"): a request past kMaxSeriesValues (channels x points; here one
// channel named 14 times at 20,000 points) is refused naming the limit, and
// one at it answers within kMaxSeriesRequestBytes. Without the cap, 256
// channels at 20,000 points held ~400 MB however small --cache-mb was.
// REQ-OPS-42
TEST_F(ReviewCapsTest, SeriesPastItsValueCeilingIsRefused) {
  Review review{Library(), 1u << 20};
  const auto request = [&review](std::size_t channels) {
    std::string query = "start_ns=" + std::to_string(kStartNs) +
                        "&end_ns=" + std::to_string(kStartNs + 10 * kSecond) +
                        "&points=" + std::to_string(kMaxSeriesPoints) + "&c=";
    for (std::size_t i = 0; i < channels; ++i) {
      query += "shooter/state/position_m,";
    }
    return review.Get("/review/s1/series", query);
  };
  constexpr std::size_t kFits = kMaxSeriesValues / kMaxSeriesPoints;
  const Response over = request(kFits + 1);
  ASSERT_EQ(over.status, 400);
  EXPECT_NE(over.body.find(std::to_string(kMaxSeriesValues)), std::string::npos)
      << over.body;
  const Response at = request(kFits);
  ASSERT_EQ(at.status, 200) << at.body;
  EXPECT_LE(SeriesRequestBytes(kFits, kMaxSeriesPoints),
            kMaxSeriesRequestBytes);
  EXPECT_EQ(at.body.size(), 8 + kFits * kMaxSeriesPoints * 36);
}

// Guards the series channel-count cap and early-stop query splitting: exactly
// kMaxSeriesChannels succeeds (trailing comma included), kMaxSeriesChannels + 1
// is refused with 400 naming the cap, and a ~500 KiB c=a,a,... query stops
// splitting at kMaxSeriesChannels without allocating hundreds of thousands of
// channel strings.
// REQ-OPS-42
TEST_F(ReviewCapsTest, SeriesPastItsChannelCapIsRefused) {
  Review review{Library(), 1u << 20};
  const auto request = [&review](std::size_t channels,
                                 std::string_view channel_name) {
    std::string query = "start_ns=" + std::to_string(kStartNs) +
                        "&end_ns=" + std::to_string(kStartNs + 10 * kSecond) +
                        "&points=1&c=";
    query.reserve(query.size() + channels * (channel_name.size() + 1));
    for (std::size_t i = 0; i < channels; ++i) {
      query += channel_name;
      query += ',';
    }
    return review.Get("/review/s1/series", query);
  };
  const Response at = request(kMaxSeriesChannels, "shooter/state/position_m");
  ASSERT_EQ(at.status, 200) << at.body;
  EXPECT_EQ(at.body.size(), 8 + kMaxSeriesChannels * 36);

  const Response over =
      request(kMaxSeriesChannels + 1, "shooter/state/position_m");
  ASSERT_EQ(over.status, 400);
  EXPECT_NE(over.body.find(std::to_string(kMaxSeriesChannels)),
            std::string::npos)
      << over.body;

  const Response huge = request(250'000, "a");
  ASSERT_EQ(huge.status, 400);
  EXPECT_NE(huge.body.find(std::to_string(kMaxSeriesChannels)),
            std::string::npos)
      << huge.body;
}

// Guards the bound on open sessions: opening one past kMaxOpenSessions
// closes the least recently used, and a closed session reopens (its index
// rebuilt) with the same answers. Without it every session ever opened
// kept its index for the server's life.
// REQ-OPS-42
TEST_F(ReviewCapsTest, OpenSessionsStayWithinTheirCap) {
  const ScopedTempDir tmp;
  const fs::path library = tmp.path() / "many";
  fs::create_directories(library);
  for (std::size_t i = 0; i <= kMaxOpenSessions; ++i) {
    fs::copy(Library() + "/s1", library / ("s" + std::to_string(i)),
             fs::copy_options::recursive);
  }
  Review review{library, kDefaultCacheBytes};
  const Response first = review.Get("/review/s0/bounds.json", "");
  ASSERT_EQ(first.status, 200) << first.body;
  for (std::size_t i = 1; i <= kMaxOpenSessions; ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(
        review.Get("/review/s" + std::to_string(i) + "/bounds.json", "").status,
        200);
    EXPECT_LE(review.open_sessions(), kMaxOpenSessions);
  }
  const Response again = review.Get("/review/s0/bounds.json", "");
  EXPECT_EQ(again.status, 200);
  EXPECT_EQ(again.body, first.body);
  EXPECT_EQ(review.open_sessions(), kMaxOpenSessions);
}

// Guards that a crafted log (a library may come from a USB stick) fails only
// its own session: "huge" holds one record claiming 4 GiB of payload with a
// checksum its author computed, so it holds no intact record and is refused
// (422) without allocating what the record claims; "loop" sends a topic
// whose schema contains itself, which is not reviewed (no channels) instead
// of recursing until the stack overflows. The server answers s1 throughout.
// REQ-OPS-41
TEST_F(ReviewCapsTest, CraftedLogFailsOnlyItsSession) {
  const ScopedSession huge_sess("huge");
  {
    LogFixtureBuilder log(huge_sess.file("crafted.tlog"), "crafted",
                          {MakeReg<review_test::Shot>(2, "/huge/state")},
                          kStartNs, 8192);
    log.Finish();
  }
  tlog::RecordHeader huge{};
  huge.magic = tlog::RECORD_MAGIC;
  huge.kind = static_cast<std::uint16_t>(EventKind::SEND);
  huge.source_id = 2;
  huge.dispatch_index = 1;
  huge.event_time_ns = huge.now_ns = huge.publish_time_ns = kStartNs;
  huge.payload_bytes = 0xFFFF'FFFFu;
  huge.crc32 = tlog::crc32(std::span<const std::byte>{
      reinterpret_cast<const std::byte*>(&huge), sizeof huge});
  std::ofstream{huge_sess.file("crafted.tlog"),
                std::ios::binary | std::ios::app}
      .write(reinterpret_cast<const char*>(&huge), sizeof huge);

  const ScopedSession loop_sess("loop");
  {
    const std::byte one{1};
    LogFixtureBuilder log(
        loop_sess.file("crafted.tlog"), "crafted",
        {MakeCustomReg(2, "/loop/state", 1,
                       {"t.Loop", 1, SelfContainingSchema()})},
        kStartNs, 8192);
    log.SendBytes(2, kStartNs, std::span{&one, 1});
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  EXPECT_EQ(review.Get("/review/huge/bounds.json", "").status, 422);
  const Response channels = review.Get("/review/loop/channels.json", "");
  ASSERT_EQ(channels.status, 200) << channels.body;
  EXPECT_EQ(channels.body.find("loop/state"), std::string::npos)
      << channels.body;
  EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
  EXPECT_EQ(review.Get("/review/sessions.json", "").status, 200);
}

// Guards REQ-OPS-42's snapshot ceiling: a session with more than
// kMaxSnapshotChannels channels returns valid JSON capped at
// kMaxSnapshotChannels, and one whose channel names would exceed
// kMaxSnapshotBytes stops before exceeding kMaxSnapshotBytes while keeping
// valid JSON.
// REQ-OPS-42
TEST_F(ReviewCapsTest, SnapshotStaysWithinChannelAndByteCaps) {
  {
    const ScopedSession sess("snap_channels");
    WriteManyBoolTopicsLog(sess.file("many.tlog"), "many", "snap_channels", "t",
                           "f", 9, 1000, 100);
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/snap_channels/snapshot",
                                     "t_ns=" + std::to_string(kStartNs));
    ASSERT_EQ(resp.status, 200) << resp.body;
    EXPECT_LE(resp.body.size(), kMaxSnapshotBytes);
    EXPECT_EQ(json::parse(resp.body)["channels"].size(), kMaxSnapshotChannels);
  }

  {
    const ScopedSession sess("snap_bytes");
    WriteManyBoolTopicsLog(sess.file("many.tlog"), "many", "snap_bytes", "t",
                           std::string(240, 'x') + "_", 9, 1000, 100);
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/snap_bytes/snapshot",
                                     "t_ns=" + std::to_string(kStartNs));
    ASSERT_EQ(resp.status, 200) << resp.body;
    EXPECT_LE(resp.body.size(), kMaxSnapshotBytes);
    const json parsed = json::parse(resp.body);
    EXPECT_GT(parsed["channels"].size(), 0u);
    EXPECT_LT(parsed["channels"].size(), kMaxSnapshotChannels);
  }
}

// Guards REQ-OPS-42 lazy overflow bitset for source ids >= 63: Checkpoint stays
// 24 B, logs with <= 63 sources allocate zero overflow memory, and source ids
// >= 63 (including across multiple 64-bit overflow words) are indexed
// independently without aliasing on bit 63.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewCapsTest, SourceIdsAtOrAbove63DoNotAlias) {
  static_assert(sizeof(Checkpoint) == 24);

  {
    const auto fixture_session = Session::Open(Library() + "/s1");
    for (const LogFile& file : fixture_session->files()) {
      EXPECT_TRUE(file.overflow_source_ids.empty());
      EXPECT_TRUE(file.overflow_bits.empty());
      EXPECT_EQ(file.overflow_words_per_cp, 0u);
    }
  }

  const ScopedSession sess("high_sources");
  {
    std::vector<Registration> regs;
    regs.push_back(MakeReg<review_test::Shot>(64, "/src64/state"));
    regs.push_back(MakeReg<review_test::Shot>(70, "/src70/state"));
    for (std::uint16_t id = 80; id <= 144; ++id) {
      regs.push_back(MakeReg<review_test::Shot>(
          id, "/pad" + std::to_string(id) + "/state"));
    }
    LogFixtureBuilder log(sess.file("high.tlog"), "high", regs, kStartNs,
                          65536);
    const auto send = [&](std::uint16_t id, std::int64_t offset_s, double pos) {
      log.Send(id, kStartNs + offset_s * kSecond,
               review_test::Shot{pos, 1, review_test::Mode::IDLE, true, 1});
    };
    send(64, 1, 64.5);
    for (std::int64_t s = 2; s <= 10; ++s) {
      send(70, s, 70.0 + static_cast<double>(s));
      if (s == 3) {
        for (std::uint16_t id = 80; id <= 144; ++id) {
          send(id, 3, static_cast<double>(id));
        }
      }
    }
    log.Finish();
  }

  const auto session = Session::Open(sess.dir());
  ASSERT_EQ(session->files().size(), 1u);
  EXPECT_GE(session->files()[0].overflow_words_per_cp, 2u);

  const auto ref64 = session->Find("src64/state/position_m");
  const auto ref70 = session->Find("src70/state/position_m");
  const auto ref144 = session->Find("pad144/state/position_m");
  ASSERT_TRUE(ref64.has_value());
  ASSERT_TRUE(ref70.has_value());
  ASSERT_TRUE(ref144.has_value());

  {
    ReadStats stats{};
    const auto series =
        session->ReadSeries(std::span{&*ref64, 1}, kStartNs + 5 * kSecond,
                            kStartNs + 10 * kSecond, 5, &stats);
    EXPECT_EQ(stats.seeks, 0u);
    EXPECT_EQ(stats.records, 0u);
    for (const auto c : series[0].count) EXPECT_EQ(c, 0u);
  }

  {
    ReadStats skip_stats{};
    (void)session->ReadSeries(std::span{&*ref144, 1}, kStartNs + 5 * kSecond,
                              kStartNs + 10 * kSecond, 2, &skip_stats);
    EXPECT_EQ(skip_stats.seeks, 0u);

    const auto hit =
        session->ReadSeries(std::span{&*ref144, 1}, kStartNs + 3 * kSecond,
                            kStartNs + 4 * kSecond, 1);
    EXPECT_EQ(hit[0].count[0], 1u);
    EXPECT_EQ(hit[0].last[0], 144.0);
  }

  {
    ReadStats stats{};
    const auto snap = session->Snapshot(kStartNs + 10 * kSecond, &stats);
    EXPECT_EQ(stats.seeks, 3u);
    const auto get_val = [&](ChannelRef ref) -> std::optional<double> {
      const Sample* s = FindSample(snap, ref);
      return s == nullptr ? std::nullopt
                          : std::optional<double>{
                                ValueOf(session->channel(ref).kind, s->raw)};
    };
    EXPECT_EQ(get_val(*ref64), 64.5);
    EXPECT_EQ(get_val(*ref70), 80.0);
    EXPECT_EQ(get_val(*ref144), 144.0);
  }
}

// Guards REQ-OPS-42 schema and record payload caps through Review:
//   - nesting depth 17 is refused (no channels) while depth 16 is accepted;
//   - 2049 topic channels are refused (no channels) while 2048 are accepted;
//   - a record whose payload_bytes is message_bytes + 1 (even with a valid
//     CRC32) is rejected, failing that session (422).
// Throughout, the healthy sibling session `s1` still returns 200.
// REQ-OPS-42
TEST_F(ReviewCapsTest,
       SchemaDepthChannelAndRecordPayloadCapsFailOnlyTheirSession) {
  const auto write_single = [](const ScopedSession& sess, Registration source,
                               std::span<const std::byte> payload) {
    source.id = 2;
    source.kind = SourceKind::SENDER;
    LogFixtureBuilder log(sess.file("node.tlog"), "node", {std::move(source)},
                          kStartNs, 65536);
    if (!payload.empty()) log.SendBytes(2, kStartNs, payload);
    log.Finish();
  };

  const ScopedSession s_d16("depth16"), s_d17("depth17"), s_c2048("cap2048"),
      s_c2049("cap2049"), s_over("over_msg");

  // 1. Nesting depth 16 (accepted) vs depth 17 (refused).
  {
    const std::byte one{1};
    write_single(s_d16,
                 MakeCustomReg(2, "/depth16/state", 1,
                               {"t.D00", 2016, NestedStructSchema(16)}),
                 std::span{&one, 1});
    write_single(s_d17,
                 MakeCustomReg(2, "/depth17/state", 1,
                               {"t.D00", 2017, NestedStructSchema(17)}),
                 std::span{&one, 1});
  }

  // 2. Topic channels: 2048 (kMaxTopicChannels, accepted) vs 2049 (refused).
  {
    constexpr std::uint16_t kCap =
        static_cast<std::uint16_t>(talos::telemetry::kMaxTopicChannels);
    static_assert(kCap == 2048);
    write_single(
        s_c2048,
        MakeCustomReg(2, "/cap2048/state", kCap,
                      {"review_test.Cap2048", 2048,
                       ManyBoolsSchema("review_test.Cap2048", "f", kCap)}),
        std::vector<std::byte>(kCap, std::byte{1}));
    write_single(
        s_c2049,
        MakeCustomReg(2, "/cap2049/state", kCap + 1,
                      {"review_test.Cap2049", 2049,
                       ManyBoolsSchema("review_test.Cap2049", "f", kCap + 1)}),
        std::vector<std::byte>(kCap + 1, std::byte{1}));
  }

  // 3. Record claiming message_bytes + 1 with a valid CRC32.
  {
    write_single(s_over, MakeReg<review_test::Shot>(2, "/over/state"), {});
    std::vector<std::byte> oversized(sizeof(review_test::Shot) + 1,
                                     std::byte{0x2A});
    tlog::RecordHeader hdr{};
    hdr.kind = static_cast<std::uint16_t>(EventKind::SEND);
    hdr.source_id = 2;
    hdr.dispatch_index = 1;
    hdr.event_time_ns = hdr.now_ns = hdr.publish_time_ns = kStartNs;
    hdr.sequence = 1;
    const auto stored = tlog::SealRecord(hdr, oversized);
    ASSERT_EQ(hdr.payload_bytes, sizeof(review_test::Shot) + 1);
    std::ofstream out{s_over.file("node.tlog"),
                      std::ios::binary | std::ios::app};
    out.write(reinterpret_cast<const char*>(&hdr), sizeof hdr);
    out.write(reinterpret_cast<const char*>(stored.data()),
              static_cast<std::streamsize>(stored.size()));
    ASSERT_TRUE(out);
  }

  Review review{Library(), kDefaultCacheBytes};

  const Response ok_d16 = review.Get("/review/depth16/channels.json", "");
  ASSERT_EQ(ok_d16.status, 200) << ok_d16.body;
  const json d16_channels = json::parse(ok_d16.body)["channels"];
  ASSERT_EQ(d16_channels.size(), 1u) << ok_d16.body;
  const std::string d16_name = d16_channels[0]["name"];
  EXPECT_TRUE(d16_name.starts_with("depth16/state/")) << d16_name;
  EXPECT_TRUE(d16_name.ends_with("/leaf")) << d16_name;

  ::testing::internal::CaptureStderr();
  const Response bad_d17 = review.Get("/review/depth17/channels.json", "");
  const std::string d17_err = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(bad_d17.status, 200) << bad_d17.body;
  EXPECT_TRUE(json::parse(bad_d17.body)["channels"].empty()) << bad_d17.body;
  EXPECT_NE(d17_err.find("is not reviewed"), std::string::npos) << d17_err;

  const Response ok_2048 = review.Get("/review/cap2048/channels.json", "");
  ASSERT_EQ(ok_2048.status, 200) << ok_2048.body;
  EXPECT_EQ(json::parse(ok_2048.body)["channels"].size(), 2048u);

  ::testing::internal::CaptureStderr();
  const Response bad_2049 = review.Get("/review/cap2049/channels.json", "");
  const std::string cap_err = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(bad_2049.status, 200) << bad_2049.body;
  EXPECT_TRUE(json::parse(bad_2049.body)["channels"].empty()) << bad_2049.body;
  EXPECT_NE(cap_err.find("is not reviewed"), std::string::npos) << cap_err;

  EXPECT_EQ(review.Get("/review/over_msg/bounds.json", "").status, 422);
  EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
  EXPECT_EQ(review.Get("/review/s1/channels.json", "").status, 200);
}

// Guards REQ-OPS-42: undeclared source_ids >= 63 and declared unreviewed
// sources (e.g. raw talos.Bytes) never allocate overflow_source_ids or
// overflow_bits during Session::Open().
// REQ-OPS-42
TEST_F(ReviewCapsTest,
       UndeclaredAndUnreviewedHighSourceIdsDoNotAllocateOverflow) {
  const ScopedSession sess("undeclared_high_sources");
  {
    LogFixtureBuilder log(
        sess.file("node.tlog"), "node",
        {MakeReg<review_test::Shot>(0, "/reviewed/state"),
         MakeCustomReg(200, "/raw/telemetry", 8, talos::schema::Bytes())},
        kStartNs, 65536);
    const std::array<std::byte, 8> dummy{};
    for (std::int64_t s = 0; s < 10; ++s) {
      const std::int64_t t = kStartNs + s * kSecond;
      log.Send(0, t,
               review_test::Shot{static_cast<double>(s),
                                 static_cast<std::uint32_t>(s),
                                 review_test::Mode::IDLE, true,
                                 static_cast<std::uint64_t>(s + 1)});
      log.SendBytes(200, t, dummy);
      for (std::uint16_t id = 100; id < 180; ++id) log.SendBytes(id, t, dummy);
    }
    log.Finish();
  }

  const auto session = Session::Open(sess.dir());
  ASSERT_EQ(session->files().size(), 1u);
  const LogFile& file = session->files()[0];
  EXPECT_TRUE(file.overflow_source_ids.empty());
  EXPECT_TRUE(file.overflow_bits.empty());
  EXPECT_EQ(file.overflow_words_per_cp, 0u);

  const auto ref = session->Find("reviewed/state/position_m");
  ASSERT_TRUE(ref.has_value());
  const auto series = session->ReadSeries(std::span{&*ref, 1}, kStartNs,
                                          kStartNs + 10 * kSecond, 10);
  EXPECT_EQ(series[0].count[0], 1u);
  EXPECT_EQ(series[0].last[9], 9.0);
}

// Heavy macOS TSan cases are kept consecutive below so shard_count = 6 assigns
// each multi-second test to a distinct shard.

// REQ-OPS-42: opening and querying a multi-MiB `.tlog` streams through
// a fixed read window and never reads the file whole, so both the session's
// index and the process's RSS delta stay far below the file size on disk.
TEST_F(ReviewCapsTest, MultiMiBLogStreamsWithoutReadingFileWhole) {
  const ScopedSession sess("multi_mib");
  constexpr std::size_t kPayloadBytes = 1024;
  constexpr std::uint64_t kRecords = 25'000;  // >24 MiB on disk even compressed
  const std::string log_path = sess.file("wide.tlog");
  {
    LogFixtureBuilder log(
        log_path, "wide",
        {MakeCustomReg(2, "/wide/state", kPayloadBytes,
                       {"review_test.Wide", 991024,
                        WideStructSchema("review_test.Wide")})},
        kStartNs, 1u << 20, 4);
    std::array<std::byte, kPayloadBytes> payload;
    std::uint64_t rng = 0x9E3779B97F4A7C15ULL;
    for (std::uint64_t i = 0; i < kRecords; ++i) {
      const double pos = static_cast<double>(i) * 0.25;
      std::memcpy(payload.data(), &pos, sizeof pos);
      // Fill padding with deterministic high-entropy bytes so even the
      // compressed v9 log exceeds 24 MiB on disk to test streaming RSS bounds.
      for (std::size_t off = sizeof(pos); off < kPayloadBytes;
           off += sizeof(rng)) {
        rng ^= rng << 13U;
        rng ^= rng >> 7U;
        rng ^= rng << 17U;
        std::memcpy(payload.data() + off, &rng, sizeof(rng));
      }
      log.SendBytes(2, kStartNs + static_cast<std::int64_t>(i) * kMs, payload);
    }
    log.Finish();
  }

  const std::uint64_t file_bytes = fs::file_size(log_path);
  ASSERT_GE(file_bytes, std::uint64_t{24} << 20);

  const std::uint64_t rss_before = CurrentResidentBytes();
  const auto session = Session::Open(sess.dir());
  const auto ref = session->Find("wide/state/position_m");
  ASSERT_TRUE(ref.has_value());
  const auto series = session->ReadSeries(
      std::span{&*ref, 1}, session->start_ns(), session->end_ns() + 1, 16);
  ASSERT_EQ(series.size(), 1u);
  EXPECT_DOUBLE_EQ(series[0].last.back(),
                   static_cast<double>(kRecords - 1) * 0.25);
  const auto snap = session->Snapshot(session->end_ns());
  ASSERT_FALSE(snap.empty());
  const std::uint64_t rss_after = CurrentResidentBytes();

  ASSERT_EQ(session->log_seconds(), 25u);
  EXPECT_EQ(session->files()[0].checkpoints.capacity(), 25u);
  EXPECT_EQ(session->index_bytes(), session->log_seconds() * 24u);
  EXPECT_LT(session->index_bytes(), file_bytes / 1000u);
  if (rss_before > 0 && rss_after > rss_before) {
    EXPECT_LT(rss_after - rss_before, file_bytes / 4u)
        << "rss_before=" << rss_before << " rss_after=" << rss_after
        << " file_bytes=" << file_bytes;
  }
}

// Guards REQ-OPS-41, REQ-OPS-42: LogFile's overflow bitset for source_id >= 63
// stays within its per-file source and byte caps even on a crafted log with
// >= 512 reviewed overflow sources across 2,000 checkpoints, falling back to
// Checkpoint::sources bit 63 past either cap so ReadSeries and Snapshot stay
// exact while keeping heap bounded.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewCapsTest, OverflowBitmapIsBoundedAndFallsBackToBit63) {
  constexpr std::uint16_t kLowId = 1;
  constexpr std::uint16_t kFirstHighId = 64;
  constexpr std::uint16_t kHighCount = 512;
  constexpr std::int64_t kCheckpoints = 2000;

  const ScopedSession sess("overflow_cap");
  {
    std::vector<Registration> regs;
    regs.reserve(kHighCount + 1);
    regs.push_back(MakeReg<review_test::Shot>(kLowId, "/low/state"));
    for (std::uint16_t i = 0; i < kHighCount; ++i) {
      const std::uint16_t id = static_cast<std::uint16_t>(kFirstHighId + i);
      regs.push_back(MakeReg<review_test::Shot>(
          id, "/ov" + std::to_string(id) + "/state"));
    }
    LogFixtureBuilder log(sess.file("many_sources.tlog"), "many_sources", regs,
                          kStartNs, 65536);
    const auto send = [&](std::uint16_t id, std::int64_t s, double pos) {
      log.Send(id, kStartNs + s * kSecond,
               review_test::Shot{pos, 1, review_test::Mode::IDLE, true, 1});
    };
    for (std::int64_t s = 0; s < kCheckpoints; ++s) {
      if (s < kHighCount) {
        const std::uint16_t id = static_cast<std::uint16_t>(kFirstHighId + s);
        send(id, s, static_cast<double>(id));
      } else {
        send(kLowId, s, static_cast<double>(s));
      }
      if (s == 10) send(kFirstHighId, s, 1001.5);
      if (s == 1900) send(kFirstHighId, s, 1900.5);
      if (s == 1950) {
        send(static_cast<std::uint16_t>(kFirstHighId + kHighCount - 1), s,
             1950.25);
      }
    }
    log.Finish();
  }

  const auto session = Session::Open(sess.dir());
  ASSERT_EQ(session->files().size(), 1u);
  ASSERT_EQ(session->log_seconds(), static_cast<std::size_t>(kCheckpoints));
  const LogFile& file = session->files()[0];
  EXPECT_TRUE(file.overflow_capped);
  EXPECT_LE(file.overflow_source_ids.size(), kMaxOverflowSources);
  EXPECT_LE(file.overflow_words_per_cp, kMaxOverflowWordsPerCheckpoint);
  EXPECT_LE(file.overflow_bits.size() * sizeof(std::uint64_t),
            kMaxOverflowBytesPerFile);
  EXPECT_LE(session->index_bytes(),
            session->log_seconds() * sizeof(Checkpoint) +
                kMaxOverflowBytesPerFile +
                kMaxOverflowSources * sizeof(std::uint16_t));

  const auto ref_low = session->Find("low/state/position_m");
  const auto ref_first =
      session->Find("ov" + std::to_string(kFirstHighId) + "/state/position_m");
  const auto ref_mid = session->Find("ov" + std::to_string(kFirstHighId + 255) +
                                     "/state/position_m");
  const auto ref_last =
      session->Find("ov" + std::to_string(kFirstHighId + kHighCount - 1) +
                    "/state/position_m");
  ASSERT_TRUE(ref_low.has_value());
  ASSERT_TRUE(ref_first.has_value());
  ASSERT_TRUE(ref_mid.has_value());
  ASSERT_TRUE(ref_last.has_value());

  {
    const auto early =
        session->ReadSeries(std::span{&*ref_first, 1}, kStartNs + 10 * kSecond,
                            kStartNs + 11 * kSecond, 1);
    EXPECT_EQ(early[0].count[0], 1u);
    EXPECT_EQ(early[0].last[0], 1001.5);

    const auto late = session->ReadSeries(std::span{&*ref_first, 1},
                                          kStartNs + 1900 * kSecond,
                                          kStartNs + 1901 * kSecond, 1);
    EXPECT_EQ(late[0].count[0], 1u);
    EXPECT_EQ(late[0].last[0], 1900.5);
  }

  {
    const auto early =
        session->ReadSeries(std::span{&*ref_last, 1}, kStartNs + 511 * kSecond,
                            kStartNs + 512 * kSecond, 1);
    EXPECT_EQ(early[0].count[0], 1u);
    EXPECT_EQ(early[0].last[0],
              static_cast<double>(kFirstHighId + kHighCount - 1));

    const auto late =
        session->ReadSeries(std::span{&*ref_last, 1}, kStartNs + 1950 * kSecond,
                            kStartNs + 1951 * kSecond, 1);
    EXPECT_EQ(late[0].count[0], 1u);
    EXPECT_EQ(late[0].last[0], 1950.25);
  }

  {
    ReadStats stats{};
    const std::array<ChannelRef, 2> refs{*ref_first, *ref_last};
    const auto empty = session->ReadSeries(
        refs, kStartNs + 1200 * kSecond, kStartNs + 1500 * kSecond, 3, &stats);
    EXPECT_EQ(stats.seeks, 0u);
    for (const auto& s : empty) {
      for (const auto c : s.count) EXPECT_EQ(c, 0u);
    }
  }

  {
    const auto snap = session->Snapshot(kStartNs + 1960 * kSecond);
    const auto get_val = [&](ChannelRef ref) -> std::optional<double> {
      const Sample* s = FindSample(snap, ref);
      return s == nullptr ? std::nullopt
                          : std::optional<double>{
                                ValueOf(session->channel(ref).kind, s->raw)};
    };
    EXPECT_EQ(get_val(*ref_low), 1960.0);
    EXPECT_EQ(get_val(*ref_first), 1900.5);
    EXPECT_EQ(get_val(*ref_mid), static_cast<double>(kFirstHighId + 255));
    EXPECT_EQ(get_val(*ref_last), 1950.25);
  }
}

// Guards REQ-OPS-42 session-wide channel metadata byte cap: a session within
// kMaxSessionChannels (9,000 <= 16,384) whose channel metadata exceeds
// kMaxSessionChannelBytes (8 MiB) fails with HTTP 422 while s1 stays 200.
// REQ-OPS-42
TEST_F(ReviewCapsTest,
       SessionChannelByteCapRefusesOversizedMetadataAndPreservesSiblings) {
  const ScopedSession sess("over_channel_bytes");
  // 9 x 1,000 x ~1,012 B = ~9.1 MiB > kMaxSessionChannelBytes (8 MiB).
  WriteManyBoolTopicsLog(sess.file("wide.tlog"), "wide", "WideNames", "w",
                         std::string(1000, 'a') + "_", 9, 1000, 900);

  Review review{Library(), kDefaultCacheBytes};
  EXPECT_EQ(review.Get("/review/over_channel_bytes/channels.json", "").status,
            422);
  EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
}

// Guards REQ-OPS-42 overflow_bits geometric growth, post-merge compaction, and
// the kMaxSessionOverflowBytes (8 MiB) session-wide ceiling (-> HTTP 422 while
// sibling s1 stays 200).
// REQ-OPS-42
TEST_F(ReviewCapsTest, OverflowBitmapGeometricGrowthCompactionAndSessionCap) {
  const std::string bfbs = ManyBoolsSchema("review_test.OneBool", "b", 1);
  const auto make_regs = [&](std::uint16_t first_id, std::uint16_t count) {
    std::vector<Registration> regs;
    regs.reserve(count);
    for (std::uint16_t i = 0; i < count; ++i) {
      const std::uint16_t id = static_cast<std::uint16_t>(first_id + i);
      regs.push_back(MakeCustomReg(id, "/ov" + std::to_string(id) + "/state", 1,
                                   {"review_test.OneBool", 777, bfbs}));
    }
    return regs;
  };
  const std::array<std::byte, 1> one{std::byte{1}};

  {
    const ScopedSession sess("overflow_compact");
    constexpr std::uint16_t kFirstId = 64;
    constexpr std::uint16_t kCount = 130;
    {
      LogFixtureBuilder log(sess.file("compact.tlog"), "compact",
                            make_regs(kFirstId, kCount), kStartNs, 65536);
      for (std::uint16_t i = 0; i < kCount; ++i) {
        log.SendBytes(static_cast<std::uint16_t>(kFirstId + i),
                      kStartNs + std::int64_t{i % 10} * kSecond, one);
      }
      log.Finish();
    }
    const auto session = Session::Open(sess.dir());
    ASSERT_EQ(session->files().size(), 1u);
    EXPECT_EQ(session->files()[0].overflow_source_ids.size(), kCount);
    EXPECT_EQ(session->files()[0].overflow_words_per_cp, 3u);
    EXPECT_EQ(session->index_bytes(),
              session->log_seconds() *
                      (sizeof(Checkpoint) + 3 * sizeof(std::uint64_t)) +
                  kCount * sizeof(std::uint16_t));
    const auto last_ref = session->Find(
        "ov" + std::to_string(kFirstId + kCount - 1) + "/state/b0");
    ASSERT_TRUE(last_ref.has_value());
    const auto series = session->ReadSeries(std::span{&*last_ref, 1}, kStartNs,
                                            kStartNs + 10 * kSecond, 1);
    EXPECT_EQ(series[0].count[0], 1u);
  }

  struct rlimit rl {};
  bool raised_limit = false;
  struct rlimit old_rl {};
  if (::getrlimit(RLIMIT_NOFILE, &rl) == 0 && rl.rlim_cur < 320) {
    old_rl = rl;
    rl.rlim_cur = std::min<rlim_t>(rl.rlim_max, 512);
    if (rl.rlim_cur >= 320 && ::setrlimit(RLIMIT_NOFILE, &rl) == 0) {
      raised_limit = true;
    }
  }
  if (rl.rlim_cur >= 320) {
    const ScopedSession sess("overflow_session_cap");
    constexpr std::uint16_t kFirstId = 64;
    constexpr std::uint16_t kSources = 129;
    constexpr std::size_t kFiles =
        (kMaxSessionOverflowBytes / kMaxOverflowBytesPerFile) + 1;
    constexpr std::int64_t kCheckpoints = static_cast<std::int64_t>(
        kMaxOverflowBytesPerFile / (kMaxOverflowWordsPerCheckpoint * 8));
    const auto regs = make_regs(kFirstId, kSources);
    for (std::size_t f = 0; f < kFiles; ++f) {
      const std::string proc = "p" + std::to_string(f);
      LogFixtureBuilder log(sess.file(proc + ".tlog"), proc, regs, kStartNs,
                            65536);
      for (std::uint16_t i = 0; i < kSources; ++i) {
        log.SendBytes(static_cast<std::uint16_t>(kFirstId + i), kStartNs, one);
      }
      for (std::int64_t s = 1; s < kCheckpoints; ++s) {
        log.SendBytes(kFirstId, kStartNs + s * kSecond, one);
      }
      log.Finish();
    }

    Review review{Library(), kDefaultCacheBytes};
    const Response resp =
        review.Get("/review/overflow_session_cap/bounds.json", "");
    EXPECT_EQ(resp.status, 422) << resp.body;
    EXPECT_NE(resp.body.find("overflow"), std::string::npos) << resp.body;
    EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
  }
  if (raised_limit) {
    (void)::setrlimit(RLIMIT_NOFILE, &old_rl);
  }
}

// Guards REQ-OPS-42 session-wide channel cap and Snapshot early stopping:
//   - a crafted multi-topic session exceeding the session-wide channel cap
//     fails with HTTP 422 while sibling sessions stay 200;
//   - Session::Snapshot stops seeking/decoding remaining topic files once
//     earlier topics in output order have already filled max_channels.
// REQ-OPS-42
TEST_F(ReviewCapsTest,
       SessionChannelCapFailsOnlyThatSessionAndSnapshotStopsAtCap) {
  {
    const ScopedSession over("over_session_cap");
    WriteManyBoolTopicsLog(over.file("many.tlog"), "many", "many", "m", "f", 9,
                           2000, 500);
    const ScopedSession under("under_session_cap");
    WriteManyBoolTopicsLog(under.file("ok.tlog"), "ok", "ok", "ok", "f", 8,
                           2000, 500);

    Review review{Library(), kDefaultCacheBytes};
    const Response bad_ch =
        review.Get("/review/over_session_cap/channels.json", "");
    EXPECT_EQ(bad_ch.status, 422) << "body bytes=" << bad_ch.body.size();
    const Response bad_bounds =
        review.Get("/review/over_session_cap/bounds.json", "");
    EXPECT_EQ(bad_bounds.status, 422) << bad_bounds.body;

    EXPECT_EQ(review.Get("/review/under_session_cap/bounds.json", "").status,
              200);
    EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
    EXPECT_EQ(review.Get("/review/s1/channels.json", "").status, 200);
  }

  {
    const ScopedSession early("snap_early_stop");
    WriteManyBoolTopicsLog(early.file("alpha.tlog"), "alpha", "alpha", "a", "f",
                           9, 1000, 500);
    WriteManyBoolTopicsLog(early.file("zeta.tlog"), "zeta", "zeta", "z", "f", 5,
                           1000, 500);

    const auto session = Session::Open(early.dir());
    ReadStats stats{};
    const auto snap = session->Snapshot(kStartNs, &stats, kMaxSnapshotChannels);
    EXPECT_EQ(snap.size(), kMaxSnapshotChannels);
    EXPECT_EQ(stats.seeks, 1u);
  }
}

// Guards REQ-OPS-41, REQ-OPS-42 timestamp edge cases:
//   - Session::Snapshot returns a record published at INT64_MIN;
//   - Session::Snapshot breaks equal publish_ns ties across two files in favor
//     of the later file (matching ReadSeries);
//   - Extreme FileHeader timestamps (INT64_MAX, -1000) and manifest.json
//     UINT64_MAX fields clamp without signed overflow UB or negative wrap.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewCapsTest,
       SnapshotHandlesInt64MinAndTieBreakAndClampsExtremeTimestamps) {
  const auto shot_reg = MakeReg<review_test::Shot>(1, "/shooter/state");

  {
    const ScopedSession sess("snap_int64_min");
    {
      LogFixtureBuilder log(sess.file("shooter.tlog"), "shooter", {shot_reg},
                            kStartNs, 8192);
      log.SendAt(1, kStartNs, std::numeric_limits<std::int64_t>::min(),
                 review_test::Shot{3.25, 7, review_test::Mode::IDLE, true, 1});
      log.Finish();
    }
    const auto session = Session::Open(sess.dir());
    const auto snap =
        session->Snapshot(std::numeric_limits<std::int64_t>::min());
    const auto ref = session->Find("shooter/state/position_m");
    ASSERT_TRUE(ref.has_value());
    const Sample* s = FindSample(snap, *ref);
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->sample_ns, std::numeric_limits<std::int64_t>::min());
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s->raw), 3.25);
  }

  {
    const ScopedSession sess("snap_tie_break");
    const std::int64_t pub_ns = kStartNs + 100 * kMs;
    struct FileCase {
      const char* name;
      double val;
      std::int64_t ev_ns;
    };
    for (const FileCase& fc : {
             FileCase{"shooter.tlog", 1.5, kStartNs},
             FileCase{"shooter.restart1.tlog", 2.5, kStartNs + kSecond},
         }) {
      LogFixtureBuilder log(sess.file(fc.name), "shooter", {shot_reg}, fc.ev_ns,
                            8192);
      log.SendAt(
          1, fc.ev_ns, pub_ns,
          review_test::Shot{fc.val, 1, review_test::Mode::IDLE, true, 1});
      log.Finish();
    }
    const auto session = Session::Open(sess.dir());
    const auto ref = session->Find("shooter/state/position_m");
    ASSERT_TRUE(ref.has_value());
    const auto series =
        session->ReadSeries(std::span{&*ref, 1}, pub_ns, pub_ns + kMs, 1);
    ASSERT_EQ(series[0].count[0], 2u);
    const auto snap = session->Snapshot(pub_ns);
    const Sample* s = FindSample(snap, *ref);
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s->raw), series[0].last[0]);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s->raw), 2.5);
  }

  {
    const ScopedSession sess("extreme_timestamps");
    {
      LogFixtureBuilder log(sess.file("shooter.tlog"), "shooter", {shot_reg},
                            -1000, 8192);
      log.Send(1, kStartNs,
               review_test::Shot{1.0, 1, review_test::Mode::IDLE, true, 1});
      log.Finish();
    }
    {
      std::fstream f{sess.file("shooter.tlog"),
                     std::ios::in | std::ios::out | std::ios::binary};
      const std::int64_t wall = std::numeric_limits<std::int64_t>::max();
      f.seekp(offsetof(tlog::FileHeader, start_wall_ns));
      f.write(reinterpret_cast<const char*>(&wall), sizeof wall);
      ASSERT_TRUE(f.good());
    }
    {
      const std::uint64_t umax = std::numeric_limits<std::uint64_t>::max();
      std::ofstream{sess.file("manifest.json")}
          << "{\n  \"session_id\": 1,\n  \"simulation\": true,\n"
          << "  \"start_wall_ns\": " << umax << ",\n"
          << "  \"end_wall_ns\": " << umax << ",\n"
          << "  \"nodes\": [{\"name\": \"shooter\", \"runs_dropped\": " << umax
          << ", \"runs\": [{\"start_wall_ns\": 1, \"end_wall_ns\": 10, "
             "\"reason\": \"stop\"}]}]\n}\n";
    }

    Review review{Library(), kDefaultCacheBytes};
    const Response list_resp = review.Get("/review/sessions.json", "");
    ASSERT_EQ(list_resp.status, 200) << list_resp.body;
    bool found = false;
    for (const auto& entry : json::parse(list_resp.body)) {
      if (entry["id"] == "extreme_timestamps") {
        found = true;
        EXPECT_EQ(entry["start_wall_ns"], "0");
        EXPECT_EQ(entry["end_wall_ns"], "0");
      }
    }
    EXPECT_TRUE(found);

    const Response bounds_resp =
        review.Get("/review/extreme_timestamps/bounds.json", "");
    ASSERT_EQ(bounds_resp.status, 200) << bounds_resp.body;
    EXPECT_EQ(json::parse(bounds_resp.body)["origin_wall_ns"],
              std::to_string(std::numeric_limits<std::int64_t>::max()));

    const Response tl_resp =
        review.Get("/review/extreme_timestamps/timeline.json", "");
    ASSERT_EQ(tl_resp.status, 200) << tl_resp.body;
    const json tl = json::parse(tl_resp.body);
    EXPECT_EQ(tl["runs_dropped"], 0);
    ASSERT_EQ(tl["runs"].size(), 1u);
    EXPECT_EQ(tl["runs"][0]["start_ns"], "0");
    EXPECT_EQ(tl["runs"][0]["end_ns"], "0");
  }
}

}  // namespace
}  // namespace studio::review
