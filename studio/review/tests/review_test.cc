#include "studio/review/review.h"

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "review_test/review_message_descriptor.h"
#include "review_test/review_message_generated.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/review/hardware_channels.h"
#include "studio/review/testdata/fixture.h"
#include "studio/review/tests/review_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"
#include "talOS/telemetry/frames.h"

namespace studio::review {
namespace {

namespace ds = talos::driver_station;
namespace fs = std::filesystem;
namespace hw = talos::hardware;
namespace tlog = talos::event::log;
using nlohmann::json;
using talos::event::EventKind;
using talos::event::SourceKind;
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;
using test_support::BridgeStatusProtocolSchema;
using test_support::EncodeDs;
using test_support::EncodeHwState;
using test_support::HasChannel;
using test_support::kDefaultCacheBytes;
using test_support::kMs;
using test_support::kSecond;
using test_support::LogFixtureBuilder;
using test_support::MakeCustomReg;
using test_support::MakeReg;
using test_support::PatchManifest;
using test_support::ReviewFixture;
using testing::kStartNs;

// `log_dump --format jsonl <dir>`, one object per record.
std::vector<json> LogDump(const std::string& dir, const fs::path& scratch_dir) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  if (runfiles == nullptr) throw std::runtime_error(error);
  const char* location = std::getenv("TALOS_LOG_DUMP");
  if (location == nullptr) throw std::runtime_error("TALOS_LOG_DUMP unset");
  const std::string binary = runfiles->Rlocation(location);
  const std::string output = (scratch_dir / "log_dump.jsonl").string();
  const pid_t child = fork();
  if (child == 0) {
    if (std::freopen(output.c_str(), "w", stdout) == nullptr) _exit(126);
    execl(binary.c_str(), binary.c_str(), "--format", "jsonl", dir.c_str(),
          static_cast<char*>(nullptr));
    _exit(127);
  }
  int status = 0;
  if (child < 0 || waitpid(child, &status, 0) != child || !WIFEXITED(status) ||
      WEXITSTATUS(status) != 0) {
    throw std::runtime_error("log_dump failed");
  }
  std::vector<json> records;
  std::ifstream stream{output};
  for (std::string line; std::getline(stream, line);) {
    records.push_back(json::parse(line));
  }
  return records;
}

// One value of a channel as log_dump decoded it: the record's publication
// time (its publish_ms, from the earliest event time, kStartNs) and value.
struct Expected {
  std::int64_t publish_ns;
  double value;
};

// `{position_m: 0.125, shot_count: 0, mode: IDLE, ready: false}` by field.
std::map<std::string, std::string> Fields(const std::string& decoded) {
  std::map<std::string, std::string> fields;
  std::string body = decoded.substr(1, decoded.size() - 2);
  std::size_t at = 0;
  while (at < body.size()) {
    const std::size_t end = std::min(body.find(", ", at), body.size());
    const std::string item = body.substr(at, end - at);
    const std::size_t colon = item.find(": ");
    fields[item.substr(0, colon)] = item.substr(colon + 2);
    at = end + 2;
  }
  return fields;
}

// The values of the records of `topic` that `process` logged as `kind`, by
// `value` (which returns false for a record without one); a SEND only when
// its transport accepted it (aux 0), as only those reached a reader.
std::vector<Expected> Values(
    const std::vector<json>& records, const std::string& process,
    const std::string& kind, const std::string& topic,
    const std::function<bool(const json&, double&)>& value) {
  std::vector<Expected> out;
  for (const json& r : records) {
    if (r["process"] != process || r["kind"] != kind || r["topic"] != topic ||
        (kind == "SEND" && r["aux"] != 0)) {
      continue;
    }
    double v = 0;
    if (!value(r, v)) continue;
    out.push_back(
        {kStartNs + std::llround(r["publish_ms"].get<double>() * 1e6), v});
  }
  return out;
}

class ReviewTest : public ReviewFixture {
 protected:
  static void SetUpTestSuite() {
    ReviewFixture::SetUpTestSuite();
    records_ = new std::vector<json>(
        LogDump(Library() + "/s1", fs::path{Directory()}));
  }
  static void TearDownTestSuite() {
    delete records_;
    records_ = nullptr;
    ReviewFixture::TearDownTestSuite();
  }
  static std::vector<json> RunLogDump(const std::string& dir) {
    return LogDump(dir, fs::path{Directory()});
  }

  // Shot positions, Driver Station match times and request demands, as
  // log_dump decodes them from each channel's canonical records: the
  // shooter's SENDs and, with no writer logged, the observer's receipts.
  static std::vector<Expected> Positions() {
    return Values(*records_, "shooter", "SEND", "/shooter/state",
                  [](const json& r, double& v) {
                    v = std::stod(Fields(r["decoded"])["position_m"]);
                    return true;
                  });
  }
  static std::vector<Expected> MatchTimes() {
    return Values(
        *records_, "observer", "MESSAGE", "/hw/state/driver_station",
        [](const json& r, double& v) {
          // Printed with 9 digits: a float's exact value.
          v = static_cast<float>(r["hardware"]["match_time_s"].get<double>());
          return true;
        });
  }
  static std::vector<Expected> Demands() {
    return Values(*records_, "shooter", "SEND", "/hw/request/shooter",
                  [](const json& r, double& v) {
                    v = r["hardware"]["motors"][0]["demand"].get<double>();
                    return true;
                  });
  }

  static std::vector<json>* records_;
};

std::vector<json>* ReviewTest::records_ = nullptr;

// The value an expected series' bucket holds: count, min, max, last and the
// last's publication time, over [start, end) cut into `points` equal
// buckets.
struct Bucket {
  std::uint32_t count{0};
  double min{NAN}, max{NAN}, last{NAN}, t_ns{NAN};
};

std::vector<Bucket> Bucketed(const std::vector<Expected>& values,
                             std::int64_t start, std::int64_t end,
                             std::uint32_t points) {
  std::vector<Bucket> buckets(points);
  std::vector<std::int64_t> last_ns(points, INT64_MIN);
  for (const Expected& e : values) {
    if (e.publish_ns < start || e.publish_ns >= end) continue;
    const auto b = static_cast<std::size_t>(
        static_cast<__int128>(e.publish_ns - start) * points / (end - start));
    Bucket& bucket = buckets[b];
    bucket.min = bucket.count == 0 ? e.value : std::min(bucket.min, e.value);
    bucket.max = bucket.count == 0 ? e.value : std::max(bucket.max, e.value);
    ++bucket.count;
    if (e.publish_ns >= last_ns[b]) {
      last_ns[b] = e.publish_ns;
      bucket.last = e.value;
      bucket.t_ns = static_cast<double>(e.publish_ns);
    }
  }
  return buckets;
}

// The series body (review.h) as buckets, per channel.
std::vector<std::vector<Bucket>> ParseSeries(const std::string& body) {
  std::uint32_t channels = 0;
  std::uint32_t points = 0;
  std::memcpy(&channels, body.data(), 4);
  std::memcpy(&points, body.data() + 4, 4);
  EXPECT_EQ(body.size(), 8 + std::size_t{channels} * points * 36);
  std::vector<std::vector<Bucket>> out(channels, std::vector<Bucket>(points));
  const char* at = body.data() + 8;
  for (auto& series : out) {
    for (double Bucket::*field :
         {&Bucket::t_ns, &Bucket::min, &Bucket::max, &Bucket::last}) {
      for (Bucket& bucket : series) {
        std::memcpy(&(bucket.*field), at, 8);
        at += 8;
      }
    }
    for (Bucket& bucket : series) {
      std::memcpy(&bucket.count, at, 4);
      at += 4;
    }
  }
  return out;
}

void ExpectSameBuckets(const std::vector<Bucket>& actual,
                       const std::vector<Bucket>& expected,
                       const std::string& channel) {
  ASSERT_EQ(actual.size(), expected.size()) << channel;
  const auto same = [](double a, double b) {
    return (std::isnan(a) && std::isnan(b)) || a == b;
  };
  for (std::size_t b = 0; b < actual.size(); ++b) {
    SCOPED_TRACE(channel + " bucket " + std::to_string(b));
    EXPECT_EQ(actual[b].count, expected[b].count);
    if (expected[b].count == 0) continue;  // the rest is ignored (NaN)
    EXPECT_TRUE(same(actual[b].min, expected[b].min))
        << actual[b].min << " vs " << expected[b].min;
    EXPECT_TRUE(same(actual[b].max, expected[b].max))
        << actual[b].max << " vs " << expected[b].max;
    EXPECT_TRUE(same(actual[b].last, expected[b].last))
        << actual[b].last << " vs " << expected[b].last;
    EXPECT_TRUE(same(actual[b].t_ns, expected[b].t_ns))
        << actual[b].t_ns << " vs " << expected[b].t_ns;
  }
}

// Guards that a reviewed value is log_dump's decoding of the same record,
// with its publication time, across a rotated log, a restart and a damaged
// record: a schema'd struct field, a Driver Station channel under its live
// telemetry name, and a decoded hardware request. Reading a reader's copy
// instead of the writer's, a receipt time instead of the publication time,
// a skipped segment or restart, a damaged record decoded anyway, or a failed
// send (tick kFailedShot's, logged after the accepted one, at 4 s) taken as
// a value, changes a count, a value or a time. Every channel shares the same
// bucket edges, dividing [start_ns, end_ns) evenly: a shot published exactly at
// end_ns is in no bucket. REQ-OPS-41
TEST_F(ReviewTest, SnapshotAndSeriesEqualLogDump) {
  Review review{Library(), 1u << 20};
  const std::vector<std::pair<std::string, std::vector<Expected>>> channels{
      {"shooter/state/position_m", Positions()},
      {"hw/state/driver_station/match_time_s", MatchTimes()},
      {"hw/request/shooter/motors/1/demand", Demands()}};
  for (const auto& [name, values] : channels) {
    ASSERT_FALSE(values.empty()) << name;
  }

  // Just after packet 40, whose record is damaged: both readers skip it.
  for (const std::int64_t t :
       {kStartNs + 4 * kSecond + 5 * kMs, kStartNs + 8 * kSecond + 13 * kMs}) {
    SCOPED_TRACE("t_ns " + std::to_string(t));
    const Response response =
        review.Get("/review/s1/snapshot", "t_ns=" + std::to_string(t));
    ASSERT_EQ(response.status, 200) << response.body;
    const json snapshot = json::parse(response.body);
    EXPECT_EQ(snapshot["t_ns"], std::to_string(t));
    for (const auto& [name, values] : channels) {
      const Expected* latest = nullptr;
      for (const Expected& e : values) {
        if (e.publish_ns <= t &&
            (latest == nullptr || e.publish_ns >= latest->publish_ns)) {
          latest = &e;
        }
      }
      ASSERT_NE(latest, nullptr) << name;
      ASSERT_TRUE(snapshot["channels"].contains(name)) << name;
      EXPECT_EQ(snapshot["channels"][name]["value"].get<double>(),
                latest->value)
          << name;
      EXPECT_EQ(snapshot["channels"][name]["sample_ns"],
                std::to_string(latest->publish_ns))
          << name;
    }
  }

  // Both runs, the gap between them, and the rotated segments.
  const std::int64_t start = kStartNs + kSecond + 7 * kMs;
  // Shot 450's publication time.
  const std::int64_t end = kStartNs + 9 * kSecond + kMs / 2;
  constexpr std::uint32_t kPoints = 17;
  std::string query = "start_ns=" + std::to_string(start) +
                      "&end_ns=" + std::to_string(end) +
                      "&points=" + std::to_string(kPoints);
  query += "&c=";
  for (const auto& [name, values] : channels) query += name + ",";
  const Response response = review.Get("/review/s1/series", query);
  ASSERT_EQ(response.status, 200) << response.body;
  EXPECT_EQ(response.content_type, "application/octet-stream");
  const auto series = ParseSeries(response.body);
  ASSERT_EQ(series.size(), channels.size());
  for (std::size_t i = 0; i < channels.size(); ++i) {
    ExpectSameBuckets(series[i],
                      Bucketed(channels[i].second, start, end, kPoints),
                      channels[i].first);
  }
}

// Guards what a session time means on the wall clock: origin_wall_ns is the
// wall time of session time zero, from the header of the log whose loop
// started first (the observer's, half a second before any record), so wall
// time = origin_wall_ns + t_ns. Taking the wall time at start_ns, or another
// log's header, shifts it.
// REQ-OPS-41
TEST_F(ReviewTest, OriginWallIsTheWallClockAtSessionTimeZero) {
  talos::event::log::FileHeader header{};
  std::ifstream stream{Library() + "/s1/observer.tlog", std::ios::binary};
  ASSERT_TRUE(stream.read(reinterpret_cast<char*>(&header), sizeof header));
  ASSERT_EQ(header.start_monotonic_ns, kStartNs + testing::kObserverOriginNs);
  Review review{Library(), 1u << 20};
  const Response response = review.Get("/review/s1/bounds.json", "");
  ASSERT_EQ(response.status, 200) << response.body;
  const json bounds = json::parse(response.body);
  EXPECT_EQ(bounds["origin_wall_ns"],
            std::to_string(header.start_wall_ns - header.start_monotonic_ns));
  EXPECT_EQ(bounds["start_ns"], std::to_string(kStartNs));
  EXPECT_EQ(bounds["end_ns"],
            std::to_string(kStartNs + 10 * kSecond + 2 * kMs));
}

// Guards the snapshot's sample format, the bridge's /telemetry.json one: a
// NaN reading is the string "NaN", not a number JSON cannot hold or an
// absent channel.
// REQ-OPS-41
TEST_F(ReviewTest, SnapshotWritesANonFiniteReadingAsTheBridgeDoes) {
  Review review{Library(), 1u << 20};
  const std::int64_t t = kStartNs + 9 * kSecond + 990 * kMs;
  const Response response =
      review.Get("/review/s1/snapshot", "t_ns=" + std::to_string(t));
  ASSERT_EQ(response.status, 200) << response.body;
  const json channels = json::parse(response.body)["channels"];
  ASSERT_TRUE(channels.contains("shooter/state/position_m")) << response.body;
  EXPECT_EQ(channels["shooter/state/position_m"]["value"], "NaN");
  EXPECT_EQ(channels["shooter/state/shot_count"]["value"], testing::kLastShot);
}

// Guards that a request reads only the seconds it covers: a series late in
// the session starts at its index checkpoint, so it walks the last seconds
// of the restart's log and none of the first run's rotated segments.
// Reading from each file's start, or ignoring which sources a second holds,
// walks more records.
// REQ-OPS-42
TEST_F(ReviewTest, LateRangeReadsOnlyItsSeconds) {
  Review review{Library(), 1u << 20};
  const std::int64_t start = kStartNs + 9 * kSecond;
  const std::int64_t end = kStartNs + 9 * kSecond + 900 * kMs;
  const Response response = review.Get(
      "/review/s1/series",
      "c=shooter/state/position_m&start_ns=" + std::to_string(start) +
          "&end_ns=" + std::to_string(end) + "&points=4");
  ASSERT_EQ(response.status, 200) << response.body;
  // Seconds 8 and 9 of the restart: 100 ticks of a timer record and two
  // sends, out of 450 such ticks in the shooter's logs.
  EXPECT_EQ(review.last_read().seeks, 1u);
  EXPECT_LE(review.last_read().records, 300u);
  EXPECT_GT(ParseSeries(response.body)[0][0].count, 0u);
}

// Guards a bucket whose every sample is NaN (here only the last shot's,
// published at 9.9805 s): it counts its sample and reports NaN for min, max
// and last, not +Inf and -Inf (fmin and fmax skip a NaN, leaving their
// starting values).
// REQ-OPS-41
TEST_F(ReviewTest, AllNaNBucketHasNaNExtremes) {
  Review review{Library(), 1u << 20};
  const Response response = review.Get(
      "/review/s1/series",
      "c=shooter/state/position_m&start_ns=" +
          std::to_string(kStartNs + 9 * kSecond + 970 * kMs) + "&end_ns=" +
          std::to_string(kStartNs + 9 * kSecond + 990 * kMs) + "&points=1");
  ASSERT_EQ(response.status, 200) << response.body;
  const Bucket bucket = ParseSeries(response.body)[0][0];
  EXPECT_EQ(bucket.count, 1u);
  EXPECT_TRUE(std::isnan(bucket.min)) << bucket.min;
  EXPECT_TRUE(std::isnan(bucket.max)) << bucket.max;
  EXPECT_TRUE(std::isnan(bucket.last)) << bucket.last;
}

// Guards that a log of another format version is refused, naming the file
// and both versions, rather than read as this version.
// REQ-OPS-41
TEST_F(ReviewTest, UnknownLogVersionIsRefusedNamingFileAndVersions) {
  const ScopedSession sess("old", /*with_fixture=*/true);
  const std::string path = sess.file("observer.tlog");
  {
    std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
    const std::uint32_t version = tlog::OLDEST_READABLE_VERSION - 1;
    file.seekp(offsetof(tlog::FileHeader, version));
    file.write(reinterpret_cast<const char*>(&version), sizeof version);
  }
  Review review{Library(), kDefaultCacheBytes};
  const Response response = review.Get("/review/old/bounds.json", "");
  EXPECT_EQ(response.status, 422);
  EXPECT_NE(response.body.find(path), std::string::npos) << response.body;
  // The version read, then those this build reads.
  for (const std::string& version :
       {"version " + std::to_string(tlog::OLDEST_READABLE_VERSION - 1),
        std::to_string(tlog::OLDEST_READABLE_VERSION) + " to " +
            std::to_string(tlog::FORMAT_VERSION)}) {
    EXPECT_NE(response.body.find(version), std::string::npos) << response.body;
  }
}

// Guards: a session recorded under another hardware protocol (its manifest
// says so, though every packet decodes under this build) serves no hardware
// channel, the Driver Station's included, while its schema'd topics are
// served; bounds.json carries log_dump's line naming both versions, and the
// fixture session, of this build's protocol, carries null.
// REQ-OPS-51, REQ-OPS-41
TEST_F(ReviewTest, SessionOfAnotherHardwareProtocolServesNoHardwareChannel) {
  const ScopedSession sess("older", /*with_fixture=*/true);
  const std::uint16_t other = talos::protocol::kProtocolVersion - 1;
  PatchManifest(sess.dir(), "\n  \"hardware_protocol_version\": " +
                                std::to_string(other) + ",");
  Review review{Library(), kDefaultCacheBytes};
  const Response channels = review.Get("/review/older/channels.json", "");
  ASSERT_EQ(channels.status, 200) << channels.body;
  const json listed = json::parse(channels.body);
  std::vector<std::string> names;
  for (const auto& channel : listed["channels"]) {
    names.push_back(channel["name"]);
  }
  EXPECT_EQ(std::count_if(names.begin(), names.end(),
                          [](const std::string& name) {
                            return name.starts_with("hw/");
                          }),
            0);
  EXPECT_EQ(std::count(names.begin(), names.end(), "shooter/state/position_m"),
            1);
  const json bounds =
      json::parse(review.Get("/review/older/bounds.json", "").body);
  ASSERT_TRUE(bounds["hardware_not_decoded"].is_string()) << bounds;
  const std::string line = bounds["hardware_not_decoded"];
  for (const std::uint16_t version :
       {other, talos::protocol::kProtocolVersion}) {
    EXPECT_NE(line.find(" " + std::to_string(version)), std::string::npos)
        << line;
  }
  EXPECT_TRUE(
      json::parse(
          review.Get("/review/s1/bounds.json", "").body)["hardware_not_decoded"]
          .is_null());
}

// The 0-based index of the first intact record of the log at `path` that
// `match` accepts (CopyWithGap's record numbering).
std::size_t RecordIndex(
    const std::string& path,
    const std::function<bool(const talos::event::log::RecordHeader&)>& match) {
  talos::event::log::LogReader reader{path};
  talos::event::log::LogReader::Record record;
  for (std::size_t i = 0; reader.next(record); ++i) {
    if (match(record.header)) return i;
  }
  throw std::runtime_error("no such record in " + path);
}

// The fixture session copied to `dir` with two gaps, made as the writer
// would make them (CopyWithGap): the observer's records of Driver Station
// packets 60..64 (published 6.0 s to 6.4 s; capture resumed with packet 65,
// received at 6.502 s), and the shooter restart's ticks 490..499 to its end
// (a gap closed at the stop: 30 records, ending at tick 499's 9.9805 s).
// Returns the session directory.
std::string WriteGappedSession(const std::string& dir) {
  const std::string source = dir + ".source";
  testing::WriteFixtureSession(source);
  fs::create_directories(dir);
  for (const auto& entry : fs::directory_iterator{source}) {
    fs::copy(entry.path(), fs::path{dir} / entry.path().filename());
  }
  const std::string observer = source + "/observer.tlog";
  const std::size_t packet60 =
      RecordIndex(observer, [](const tlog::RecordHeader& h) {
        return h.publish_time_ns == kStartNs + 6 * kSecond;
      });
  tlog::CopyWithGap(observer, dir + "/observer.tlog", packet60, packet60 + 5);
  const std::string restart = source + "/shooter.restart1.tlog";
  const std::size_t tick490 =
      RecordIndex(restart, [](const tlog::RecordHeader& h) {
        return h.kind == static_cast<std::uint16_t>(EventKind::TIMER) &&
               h.event_time_ns == kStartNs + 490 * (20 * kMs);
      });
  std::size_t records = 0;
  {
    tlog::LogReader reader{restart};
    tlog::LogReader::Record record;
    while (reader.next(record)) ++records;
  }
  tlog::CopyWithGap(restart, dir + "/shooter.restart1.tlog", tick490, records);
  fs::remove_all(source);
  return dir;
}

// Guards REQ-OPS-41's gap list and REQ-OPS-42's per-gap heap term:
// bounds.json lists every GAP record of the session, from two processes, in
// order of start (then process), each with the process, its start and end
// (resumed, or the stop) as decimal strings, the records, dispatches and
// sends it lost and whether the stop closed it; a session without one has
// an empty list (the golden bounds.json). A gap's records are never values:
// a series bucket inside the shooter's gap holds no sample, and a snapshot
// in it holds the last value published before it (tick 489's), as for any
// stretch a topic was not published, never one from the gap's own record.
// The index keeps 48 B per gap beside its checkpoints.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, BoundsListEveryGap) {
  const ScopedSession sess("gapped");
  WriteGappedSession(sess.dir());
  Review review{Library(), kDefaultCacheBytes};
  const Response response = review.Get("/review/gapped/bounds.json", "");
  ASSERT_EQ(response.status, 200) << response.body;
  const json bounds = json::parse(response.body);
  ASSERT_TRUE(bounds.contains("gaps")) << response.body;
  const json expected = json::parse(
      R"([{"process":"observer","start_ns":"1006000000000",)"
      R"("end_ns":"1006502000000","records":5,"dispatches":5,"sends":0,)"
      R"("closed_at_flush":false},)"
      R"({"process":"shooter","start_ns":"1009800000000",)"
      R"("end_ns":"1009980500000","records":30,"dispatches":10,"sends":20,)"
      R"("closed_at_flush":true}])");
  EXPECT_EQ(bounds["gaps"], expected);
  EXPECT_EQ(bounds["start_ns"], std::to_string(kStartNs));
  EXPECT_EQ(bounds["end_ns"],
            std::to_string(kStartNs + 10 * kSecond + 2 * kMs));

  const std::int64_t gap_start = kStartNs + 9 * kSecond + 800 * kMs;
  const Response series = review.Get(
      "/review/gapped/series",
      "c=shooter/state/position_m&start_ns=" + std::to_string(gap_start) +
          "&end_ns=" + std::to_string(gap_start + 200 * kMs) + "&points=2");
  ASSERT_EQ(series.status, 200) << series.body;
  const auto parsed = ParseSeries(series.body);
  ASSERT_EQ(parsed.size(), 1u);
  for (const Bucket& bucket : parsed[0]) {
    EXPECT_EQ(bucket.count, 0u);
  }
  const Response snapshot =
      review.Get("/review/gapped/snapshot",
                 "t_ns=" + std::to_string(kStartNs + 9 * kSecond + 950 * kMs));
  ASSERT_EQ(snapshot.status, 200) << snapshot.body;
  const json position =
      json::parse(snapshot.body)["channels"]["shooter/state/position_m"];
  EXPECT_EQ(position["value"], testing::ShotPosition(489));
  EXPECT_EQ(position["sample_ns"],
            std::to_string(kStartNs + 489 * (20 * kMs) + kMs / 2));

  const auto session = Session::Open(sess.dir());
  EXPECT_EQ(session->index_bytes(),
            session->log_seconds() * sizeof(Checkpoint) + std::size_t{2} * 48);
}

// Guards that a damaged GAP record is damage, as log_dump reads it: skipped
// and warned about naming its log, never listed as a gap (log_dump returns
// no GAP record either), and the rest of the session is served.
// REQ-OPS-41
TEST_F(ReviewTest, DamagedGapIsDamageNotAGap) {
  const ScopedSession sess("damaged_gap", /*with_fixture=*/true);
  const std::string path = sess.file("shooter.restart1.tlog");
  const std::string copy = sess.file("copy.tmp");
  tlog::CopyWithGap(path, copy, 30, 60);  // ticks 360..369
  fs::rename(copy, path);
  std::uint64_t offset = 0;
  {
    tlog::WindowedLogReader reader{path};
    tlog::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind == static_cast<std::uint16_t>(EventKind::GAP)) {
        offset = record.offset;
      }
    }
  }
  ASSERT_NE(offset, 0u);
  {
    std::fstream file{path, std::ios::in | std::ios::out | std::ios::binary};
    const std::uint64_t block_offset = tlog::BlockFileOffsetOf(offset);
    const auto at =
        static_cast<std::streamoff>(block_offset + sizeof(tlog::BlockHeader));
    file.seekg(at);
    char byte = 0;
    file.read(&byte, 1);
    byte = static_cast<char>(byte ^ 0x7F);
    file.seekp(at);
    file.write(&byte, 1);
    ASSERT_TRUE(file);
  }

  Review review{Library(), kDefaultCacheBytes};
  ::testing::internal::CaptureStderr();
  const Response response = review.Get("/review/damaged_gap/bounds.json", "");
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(response.status, 200) << response.body;
  EXPECT_EQ(json::parse(response.body)["gaps"], json::array()) << response.body;
  EXPECT_NE(stderr_text.find("warning: damaged log " + path + ": "),
            std::string::npos)
      << stderr_text;
  for (const json& record : RunLogDump(sess.dir())) {
    EXPECT_NE(record["kind"], "GAP") << record.dump();
  }
}

// The golden responses (testdata/golden), by file name, and the request each
// answers. The series covers [9.9 s, 10.1 s) in four buckets: the position
// ends its second bucket on the last shot's NaN and has two empty buckets
// after the last shot, shot_id is past 2^53, and the status, sent once at
// 0 s, has no data in it.
std::vector<std::pair<std::string, std::pair<std::string, std::string>>>
GoldenRequests() {
  const std::string end = std::to_string(kStartNs + 10 * kSecond + 2 * kMs);
  return {
      {"sessions.json", {"/review/sessions.json", ""}},
      {"channels.json", {"/review/s1/channels.json", ""}},
      {"bounds.json", {"/review/s1/bounds.json", ""}},
      {"timeline.json", {"/review/s1/timeline.json", ""}},
      {"declared.json", {"/review/s1/declared.json", ""}},
      {"snapshot.json", {"/review/s1/snapshot", "t_ns=" + end}},
      {"series.bin",
       {"/review/s1/series",
        "c=shooter/state/position_m,shooter/state/shot_id,"
        "shooter/status/boot_id&start_ns=" +
            std::to_string(kStartNs + 9 * kSecond + 900 * kMs) + "&end_ns=" +
            std::to_string(kStartNs + 10 * kSecond + 100 * kMs) + "&points=4"}},
  };
}

// Guards the review API's shapes against the checked-in golden responses,
// which //studio:review_golden_test decodes with Studio's review.ts: a field
// renamed, reordered or re-encoded on the server changes these bytes, and
// the same change on the browser side fails that test. An intentional change
// regenerates them (studio/README.md, "Reviewing a session"):
//   TALOS_UPDATE_GOLDEN=1 bazel run //studio/review:review_test --
//       --gtest_filter=ReviewTest.ResponsesEqualTheGoldenFiles
// REQ-OPS-41
TEST_F(ReviewTest, ResponsesEqualTheGoldenFiles) {
  Review review{Library(), 1u << 20};
  const char* update = std::getenv("TALOS_UPDATE_GOLDEN");
  fs::path golden;
  if (update != nullptr && std::string_view{update} == "1") {
    const char* workspace = std::getenv("BUILD_WORKSPACE_DIRECTORY");
    ASSERT_NE(workspace, nullptr) << "update the golden files with bazel run";
    golden = fs::path{workspace} / "studio/review/testdata/golden";
  } else {
    std::string error;
    std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
        rules_cc::cc::runfiles::Runfiles::CreateForTest(
            BAZEL_CURRENT_REPOSITORY, &error));
    ASSERT_NE(runfiles, nullptr) << error;
    const char* bounds = std::getenv("TALOS_GOLDEN_BOUNDS");
    if (bounds == nullptr) FAIL() << "TALOS_GOLDEN_BOUNDS is not set";
    golden = fs::path{runfiles->Rlocation(bounds)}.parent_path();
  }
  for (const auto& [file, request] : GoldenRequests()) {
    SCOPED_TRACE(file);
    const Response response = review.Get(request.first, request.second);
    ASSERT_EQ(response.status, 200) << response.body;
    if (update != nullptr && std::string_view{update} == "1") {
      WriteTextFile(golden / file, response.body);
      continue;
    }
    EXPECT_EQ(response.body, ReadTextFile(golden / file))
        << "the response differs from " << (golden / file).string();
  }
}

// One file's name, size and modification time.
using Listing =
    std::map<std::string, std::pair<std::uintmax_t, fs::file_time_type>>;
Listing List(const fs::path& root) {
  Listing listing;
  for (const auto& entry : fs::recursive_directory_iterator{root}) {
    listing[entry.path().string()] = {
        entry.is_regular_file() ? entry.file_size() : 0,
        entry.last_write_time()};
  }
  return listing;
}

// Guards that review never writes into the library it reads: a library may
// be a read-only copy, and classifying a session is the launcher's
// retention's business. A non-simulation session with no session_class
// (so "unknown") is served by every endpoint and its files are unchanged,
// no session_class added; then, with every mode bit made read-only, every
// endpoint still answers.
// REQ-OPS-41
TEST_F(ReviewTest, LibraryIsNeverWritten) {
  const ScopedTempDir tmp;
  const fs::path library = tmp.path() / "read_only";
  testing::WriteFixtureSession((library / "s1").string());
  std::string manifest = ReadTextFile(library / "s1/manifest.json");
  const auto at = manifest.find("\"simulation\": true");
  ASSERT_NE(at, std::string::npos);
  manifest.replace(at, 18, "\"simulation\": false");
  WriteTextFile(library / "s1/manifest.json", manifest);

  const auto every_endpoint = [&library] {
    Review review{library, kDefaultCacheBytes};
    for (const auto& [file, request] : GoldenRequests()) {
      SCOPED_TRACE(file);
      const Response response = review.Get(request.first, request.second);
      EXPECT_EQ(response.status, 200) << response.body;
    }
    const json sessions =
        json::parse(review.Get("/review/sessions.json", "").body);
    ASSERT_EQ(sessions.size(), 1u);
    EXPECT_EQ(sessions[0]["class"], "unknown");
  };
  const Listing before = List(library);
  every_endpoint();
  EXPECT_EQ(List(library), before);
  EXPECT_FALSE(fs::exists(library / "s1/session_class"));

  using fs::perms;
  const auto read_only = [&library](perms dir, perms file) {
    for (const auto& entry : fs::recursive_directory_iterator{library}) {
      fs::permissions(entry.path(), entry.is_directory() ? dir : file);
    }
    fs::permissions(library, dir);
  };
  read_only(perms::owner_read | perms::owner_exec, perms::owner_read);
  every_endpoint();
  read_only(perms::owner_all, perms::owner_read | perms::owner_write);
  EXPECT_EQ(List(library), before);
}

// Guards which reader a topic with no writer log is read from: the one whose
// log path sorts first (session.h), whatever its records' times. Here
// b_reader's log starts first in merge order and logged the same message
// with another position; picking the first log in merge order shows 2.
// REQ-OPS-41
TEST(ReaderChoiceTest, TopicIsReadFromTheFirstReaderByLogPath) {
  const ScopedTempDir tmp;
  const fs::path library = tmp.path() / "readers";
  fs::create_directories(library / "s1");
  const auto write = [&library](const std::string& name, std::int64_t at_ns,
                                double position) {
    LogFixtureBuilder log(
        (library / "s1" / (name + ".tlog")).string(), name,
        {MakeReg<review_test::Shot>(2, "/x/state", SourceKind::WATCHER)},
        kStartNs, 8192);
    log.Dispatch(
        2, at_ns, kStartNs,
        review_test::Shot{position, 1, review_test::Mode::IDLE, false, 7});
    log.Finish();
  };
  write("a_reader", kStartNs + 2 * kMs, 1.0);
  write("b_reader", kStartNs + kMs, 2.0);
  Review review{library, kDefaultCacheBytes};
  const Response response = review.Get(
      "/review/s1/snapshot", "t_ns=" + std::to_string(kStartNs + kSecond));
  ASSERT_EQ(response.status, 200) << response.body;
  const json channels = json::parse(response.body)["channels"];
  ASSERT_TRUE(channels.contains("x/state/position_m")) << response.body;
  EXPECT_EQ(channels["x/state/position_m"]["value"], 1.0);
}

// Off (no pulse) and a centre pulse both have an output of 0; review reads
// them apart by the request's mode channel, its wire value. Dropping the
// mode, as the flattener did for every string, shows both as 0.
// REQ-OPS-41, REQ-SAFE-03
TEST(HardwareChannelsTest, PwmModeReadsOffApartFromACentrePulse) {
  hw::Command command;
  command.pwm_output_count = 2;
  command.pwm_outputs[0] = {41, hw::PwmMode::kOff, 0.0};
  command.pwm_outputs[1] = {42, hw::PwmMode::kPulse, 0.0};
  hw::Packet packet{};
  packet.size = static_cast<std::uint32_t>(hw::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  std::vector<HardwareSample> samples;
  FlattenHardware(hw::kCommandTopic, talos::launcher::HardwareRecord::kCommand,
                  std::as_bytes(std::span{&packet, 1}), samples);
  std::map<std::string, double> values;
  for (const HardwareSample& sample : samples) {
    EXPECT_EQ(sample.kind, Talos::Telemetry::ChannelKind_Double) << sample.name;
    values[sample.name] = talos::telemetry::DoubleFromRaw(sample.raw);
  }
  const std::map<std::string, double> expected{
      {"hw/command/pwm_outputs/41/mode", 0.0},
      {"hw/command/pwm_outputs/41/output", 0.0},
      {"hw/command/pwm_outputs/42/mode", 1.0},
      {"hw/command/pwm_outputs/42/output", 0.0}};
  for (const auto& [name, value] : expected) {
    ASSERT_TRUE(values.contains(name)) << name;
    EXPECT_EQ(values[name], value) << name;
  }
}

// A neutral motor request and a 0 V voltage request both carry demand 0;
// review tells them apart by the request's mode channel, its wire value.
// REQ-OPS-41
TEST(HardwareChannelsTest, MotorModeReadsNeutralApartFromZeroVolts) {
  hw::Command command;
  command.count = 2;
  command.motors[0] = {1, hw::Mode::kNeutral, 0, 0.0, 0.0};
  command.motors[1] = {2, hw::Mode::kVoltage, 0, 0.0, 0.0};
  hw::Packet packet{};
  packet.size = static_cast<std::uint32_t>(hw::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  std::vector<HardwareSample> samples;
  FlattenHardware(hw::kCommandTopic, talos::launcher::HardwareRecord::kCommand,
                  std::as_bytes(std::span{&packet, 1}), samples);
  std::map<std::string, double> values;
  for (const HardwareSample& sample : samples) {
    values[sample.name] = talos::telemetry::DoubleFromRaw(sample.raw);
  }
  const std::map<std::string, double> expected{
      {"hw/command/motors/1/mode", static_cast<double>(hw::Mode::kNeutral)},
      {"hw/command/motors/1/demand", 0.0},
      {"hw/command/motors/2/mode", static_cast<double>(hw::Mode::kVoltage)},
      {"hw/command/motors/2/demand", 0.0}};
  for (const auto& [name, value] : expected) {
    ASSERT_TRUE(values.contains(name)) << name;
    EXPECT_EQ(values[name], value) << name;
  }
}

// Guards REQ-OPS-41 version-7 compatibility: a session whose `.tlog` files
// carry FileHeader::version == 7 (uncompressed raw records) opens with no
// conversion and serves HTTP 200 with identical decoded bounds, channels,
// timeline, snapshot and series as the compressed version-9 session.
// REQ-OPS-41
TEST_F(ReviewTest, Version7LogsOpenAndDecodeIdenticallyToVersion8) {
  const ScopedSession sess("v7", /*with_fixture=*/true);
  std::size_t rewritten = 0;
  for (const auto& entry : fs::directory_iterator{sess.dir()}) {
    if (entry.path().extension() != ".tlog") continue;
    const std::string path = entry.path().string();
    std::vector<char> orig;
    {
      std::ifstream in{path, std::ios::binary};
      orig.assign(std::istreambuf_iterator<char>{in},
                  std::istreambuf_iterator<char>{});
    }
    tlog::FileHeader fh{};
    ASSERT_GE(orig.size(), sizeof(fh)) << path;
    std::memcpy(&fh, orig.data(), sizeof(fh));
    const std::size_t prefix_bytes =
        std::size_t{fh.header_bytes} +
        std::size_t{fh.manifest_count} * sizeof(tlog::ManifestEntry) +
        static_cast<std::size_t>(fh.schema_bytes);
    ASSERT_LE(prefix_bytes, orig.size()) << path;
    static_assert(tlog::OLDEST_READABLE_VERSION == 7);
    fh.version = 7;

    std::vector<std::byte> raw_records;
    {
      tlog::WindowedLogReader reader{path};
      tlog::LogReader::Record record;
      while (reader.next(record)) {
        tlog::RecordHeader rh = record.header;
        const std::span<const std::byte> stored =
            tlog::SealRecord(rh, record.payload);
        const auto* hb = reinterpret_cast<const std::byte*>(&rh);
        raw_records.insert(raw_records.end(), hb, hb + sizeof(rh));
        raw_records.insert(raw_records.end(), stored.begin(), stored.end());
      }
    }
    std::ofstream out{path, std::ios::binary | std::ios::trunc};
    out.write(reinterpret_cast<const char*>(&fh), sizeof(fh));
    out.write(orig.data() + sizeof(fh),
              static_cast<std::streamsize>(prefix_bytes - sizeof(fh)));
    out.write(reinterpret_cast<const char*>(raw_records.data()),
              static_cast<std::streamsize>(raw_records.size()));
    ASSERT_TRUE(out) << path;
    ++rewritten;
  }
  ASSERT_GT(rewritten, 0u);

  Review review{Library(), kDefaultCacheBytes};
  const std::string end = std::to_string(kStartNs + 10 * kSecond + 2 * kMs);
  const std::vector<std::pair<std::string, std::string>> endpoints{
      {"bounds.json", ""},
      {"channels.json", ""},
      {"timeline.json", ""},
      {"snapshot", "t_ns=" + end},
      {"series",
       "c=shooter/state/position_m,hw/state/driver_station/"
       "match_time_s,hw/request/shooter/motors/1/demand&start_ns=" +
           std::to_string(kStartNs) + "&end_ns=" + end + "&points=16"},
  };
  for (const auto& [endpoint, query] : endpoints) {
    SCOPED_TRACE(endpoint);
    const Response v8 = review.Get("/review/s1/" + endpoint, query);
    const Response v7 = review.Get("/review/v7/" + endpoint, query);
    ASSERT_EQ(v8.status, 200) << v8.body;
    ASSERT_EQ(v7.status, 200) << v7.body;
    EXPECT_EQ(v7.body, v8.body);
  }
}

struct CodecRejectionCase {
  const char* name;
  const char* session_id;
  bool with_matching_manifest;
};

class CodecRejectedHardwareTest
    : public ReviewFixture,
      public ::testing::WithParamInterface<CodecRejectionCase> {};

// Guards REQ-OPS-51 codec-rejection refusal when a session has no recorded
// protocol version or records this build's kProtocolVersion: a single
// codec-rejected `/hw/state` packet beside a decodable Driver Station packet
// refuses every hardware channel (no `hw/` channels in channels.json,
// `hardware_not_decoded` naming kProtocolVersion in bounds.json,
// `hardware_not_decoded: true` and `modes: []` in timeline.json, and one
// refusal line on stderr), while still serving non-hardware channels.
// REQ-OPS-51
TEST_P(CodecRejectedHardwareTest, RefusesAllHardwareChannels) {
  const CodecRejectionCase& c = GetParam();
  const std::string build_ver =
      std::to_string(talos::protocol::kProtocolVersion);
  const std::string id = c.session_id;
  const ScopedSession sess(id);
  if (c.with_matching_manifest) {
    WriteTextFile(sess.file("manifest.json"),
                  "{\n  \"session_id\": 1,\n  "
                  "\"hardware_protocol_version\": " +
                      build_ver + ",\n  \"nodes\": []\n}\n");
  }
  {
    LogFixtureBuilder log(sess.file("bridge.tlog"), "bridge",
                          {MakeReg<hw::Packet>(2, "/hw/state/driver_station"),
                           MakeReg<hw::Packet>(3, "/hw/state"),
                           MakeReg<review_test::Shot>(4, "/shooter/state")},
                          kStartNs, 8192);
    hw::Packet bad_state{};
    bad_state.size = 4;
    bad_state.data[0] = bad_state.data[1] = bad_state.data[2] =
        bad_state.data[3] = 0xFF;
    log.Send(2, kStartNs,
             EncodeDs(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
    log.Send(3, kStartNs + kMs, bad_state);
    log.Send(4, kStartNs + 2 * kMs,
             review_test::Shot{2.5, 1, review_test::Mode::IDLE, true, 1});
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  ::testing::internal::CaptureStderr();
  const Response channels = review.Get("/review/" + id + "/channels.json", "");
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(channels.status, 200) << channels.body;

  EXPECT_EQ(std::count(stderr_text.begin(), stderr_text.end(), '\n'), 1)
      << stderr_text;
  EXPECT_NE(stderr_text.find("hardware packets not decoded:"),
            std::string::npos)
      << stderr_text;
  EXPECT_NE(stderr_text.find(build_ver), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find("/hw/state"), std::string::npos) << stderr_text;

  const json listed = json::parse(channels.body);
  bool has_shooter = false;
  for (const auto& ch : listed["channels"]) {
    const std::string name = ch["name"];
    EXPECT_FALSE(name.starts_with("hw/")) << name;
    if (name == "shooter/state/position_m") has_shooter = true;
  }
  EXPECT_TRUE(has_shooter) << channels.body;

  const Response bounds_resp = review.Get("/review/" + id + "/bounds.json", "");
  ASSERT_EQ(bounds_resp.status, 200) << bounds_resp.body;
  const json bounds = json::parse(bounds_resp.body);
  ASSERT_TRUE(bounds["hardware_not_decoded"].is_string()) << bounds;
  const std::string reason = bounds["hardware_not_decoded"];
  EXPECT_NE(reason.find(build_ver), std::string::npos) << reason;
  EXPECT_NE(reason.find("/hw/state"), std::string::npos) << reason;

  const Response tl_resp = review.Get("/review/" + id + "/timeline.json", "");
  ASSERT_EQ(tl_resp.status, 200) << tl_resp.body;
  const json tl = json::parse(tl_resp.body);
  EXPECT_EQ(tl["hardware_not_decoded"], true);
  EXPECT_TRUE(tl["modes"].empty()) << tl.dump();
}

INSTANTIATE_TEST_SUITE_P(
    ManifestModes, CodecRejectedHardwareTest,
    ::testing::Values(
        CodecRejectionCase{"NoManifest", "hw_reject_noversion", false},
        CodecRejectionCase{"MatchingManifest", "hw_reject_match", true}),
    [](const ::testing::TestParamInfo<CodecRejectionCase>& info) {
      return info.param.name;
    });

struct ProtocolDisagreementCase {
  const char* name;
  const char* id;
  bool bridge_matches_build;
  bool expect_decoded;
};

class BridgeManifestDisagreementTest
    : public ReviewFixture,
      public ::testing::WithParamInterface<ProtocolDisagreementCase> {};

// Guards REQ-OPS-51: when a session's bridge `/hw/status` protocol_version_id
// disagrees with its manifest's hardware_protocol_version, studio_review prints
// one warning naming both versions and reads the session under the bridge's
// version (decoding hardware channels when the bridge matches this build even
// if the manifest disagrees, and refusing them when the bridge is foreign even
// if the manifest matches this build).
// REQ-OPS-51
TEST_P(BridgeManifestDisagreementTest, WarnsAndUsesBridgeProtocol) {
  const ProtocolDisagreementCase& c = GetParam();
  const std::uint16_t build = talos::protocol::kProtocolVersion;
  const std::uint16_t other = static_cast<std::uint16_t>(build - 1);
  const std::uint16_t bridge_ver = c.bridge_matches_build ? build : other;
  const std::uint16_t manifest_ver = c.bridge_matches_build ? other : build;
  const std::string status_bfbs = BridgeStatusProtocolSchema();

  const ScopedSession sess(c.id);
  WriteTextFile(sess.file("manifest.json"),
                "{\n  \"session_id\": 1,\n  "
                "\"hardware_protocol_version\": " +
                    std::to_string(manifest_ver) + ",\n  \"nodes\": []\n}\n");
  {
    LogFixtureBuilder log(
        sess.file("hardware_node.tlog"), "hardware_node",
        {MakeCustomReg(2, "/hw/status", sizeof(std::uint16_t),
                       {"bridge.BridgeStatus", 77001, status_bfbs}),
         MakeReg<hw::Packet>(3, "/hw/state/driver_station")},
        kStartNs, 8192);
    log.Send(2, kStartNs, bridge_ver);
    log.Send(3, kStartNs + kMs,
             EncodeDs(ds::kDsAttached | ds::kEnabled | ds::kTeleop, 42.0f));
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  ::testing::internal::CaptureStderr();
  const Response channels =
      review.Get("/review/" + std::string{c.id} + "/channels.json", "");
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(channels.status, 200) << channels.body;

  const std::string bridge_str = std::to_string(bridge_ver);
  const std::string manifest_str = std::to_string(manifest_ver);
  EXPECT_NE(stderr_text.find("bridge recorded hardware protocol " + bridge_str),
            std::string::npos)
      << stderr_text;
  EXPECT_NE(stderr_text.find("its launcher " + manifest_str), std::string::npos)
      << stderr_text;
  EXPECT_NE(stderr_text.find("read under the bridge's"), std::string::npos)
      << stderr_text;
  if (c.expect_decoded) {
    EXPECT_EQ(std::count(stderr_text.begin(), stderr_text.end(), '\n'), 1)
        << stderr_text;
  }

  const json listed = json::parse(channels.body);
  bool has_ds_channel = false;
  bool has_status_channel = false;
  for (const auto& ch : listed["channels"]) {
    const std::string name = ch["name"];
    if (name == "hw/state/driver_station/match_time_s") has_ds_channel = true;
    if (name == "hw/status/protocol_version_id") has_status_channel = true;
    if (!c.expect_decoded) {
      EXPECT_FALSE(name.starts_with("hw/state/") ||
                   name.starts_with("hw/request/") ||
                   name.starts_with("hw/command"))
          << name;
    }
  }
  EXPECT_TRUE(has_status_channel) << channels.body;
  EXPECT_EQ(has_ds_channel, c.expect_decoded) << channels.body;

  const json bounds = json::parse(
      review.Get("/review/" + std::string{c.id} + "/bounds.json", "").body);
  if (c.expect_decoded) {
    EXPECT_TRUE(bounds["hardware_not_decoded"].is_null()) << bounds;
  } else {
    ASSERT_TRUE(bounds["hardware_not_decoded"].is_string()) << bounds;
    const std::string reason = bounds["hardware_not_decoded"];
    EXPECT_NE(reason.find(bridge_str), std::string::npos) << reason;
    EXPECT_NE(reason.find(std::to_string(build)), std::string::npos) << reason;
  }
}

INSTANTIATE_TEST_SUITE_P(
    DisagreementDirections, BridgeManifestDisagreementTest,
    ::testing::Values(ProtocolDisagreementCase{"BridgeOkManifestForeign",
                                               "disagree_bridge_ok", true,
                                               true},
                      ProtocolDisagreementCase{"BridgeForeignManifestOk",
                                               "disagree_bridge_foreign", false,
                                               false}),
    [](const ::testing::TestParamInfo<ProtocolDisagreementCase>& info) {
      return info.param.name;
    });

// Guards REQ-OPS-51: a foreign-protocol session refuses hardware and Driver
// Station packets without decoding them while still serving non-hardware
// struct topics.
// REQ-OPS-51
TEST_F(ReviewTest, ForeignProtocolRefusesHardwareAndDriverStationTopics) {
  const std::uint16_t foreign_ver =
      static_cast<std::uint16_t>(talos::protocol::kProtocolVersion - 1);
  const ScopedSession sess("foreign_hw_ds");
  WriteTextFile(sess.file("manifest.json"),
                "{\n  \"session_id\": 1,\n  "
                "\"hardware_protocol_version\": " +
                    std::to_string(foreign_ver) + ",\n  \"nodes\": []\n}\n");
  {
    LogFixtureBuilder log(sess.file("hardware_node.tlog"), "hardware_node",
                          {MakeReg<hw::Packet>(0, "/hw/state"),
                           MakeReg<hw::Packet>(1, "/hw/state/driver_station"),
                           MakeReg<review_test::Shot>(2, "/shooter/state")});
    hw::Packet hw_pkt{};
    hw_pkt.size = 16;
    std::memset(hw_pkt.data.data(), 0xA5, hw_pkt.size);
    log.Send(0, kStartNs, hw_pkt);
    log.Send(1, kStartNs,
             EncodeDs(ds::kDsAttached | ds::kEnabled | ds::kTeleop, 12.0f));
    log.Send(2, kStartNs,
             review_test::Shot{3.5, 1, review_test::Mode::IDLE, true, 1});
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response bounds_resp =
      review.Get("/review/foreign_hw_ds/bounds.json", "");
  ASSERT_EQ(bounds_resp.status, 200) << bounds_resp.body;
  ASSERT_TRUE(json::parse(bounds_resp.body)["hardware_not_decoded"].is_string())
      << bounds_resp.body;

  const Response channels_resp =
      review.Get("/review/foreign_hw_ds/channels.json", "");
  ASSERT_EQ(channels_resp.status, 200) << channels_resp.body;
  const json channels = json::parse(channels_resp.body);
  bool found_shot = false;
  for (const auto& ch : channels["channels"]) {
    const std::string name = ch["name"];
    EXPECT_FALSE(name.starts_with("hw/")) << name;
    if (name == "shooter/state/position_m") found_shot = true;
  }
  EXPECT_TRUE(found_shot);

  const Response tl_resp =
      review.Get("/review/foreign_hw_ds/timeline.json", "");
  ASSERT_EQ(tl_resp.status, 200) << tl_resp.body;
  const json tl = json::parse(tl_resp.body);
  EXPECT_EQ(tl["hardware_not_decoded"], true);
  EXPECT_TRUE(tl["modes"].empty());
  EXPECT_EQ(tl["modes_dropped"], 0);
}

// Guards REQ-OPS-41, REQ-OPS-42 hardware channel discovery:
//   (a) <1 s session adding motor 2 + PWM 41 + DO 3 at t=20 ms discovers all
//       new devices (skipping null gateway_build_id) and matches log_dump;
//   (b) mid-second transient motor 7 appearing only at t=0.5 s is discovered
//       and read by ReadSeries;
//   (c) reader MESSAGE at t=0 (motor 1 + bogus 99) before writer SEND at
//       t=10 ms (motors 1 & 2) resets to canonical SEND (motor 2 present,
//       motor 99 absent);
//   (d) /hw/state rotating > kMaxTopicChannels (2,048) across motor IDs fails
//       with HTTP 422 while sibling s1 stays 200.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest,
       HardwareChannelDiscoveryTracksLateDevicesCanonicalStreamAndCap) {
  // (a) <1 s session adding motor 2 + PWM 41 + DO 3 at t=20 ms.
  {
    const ScopedSession sess("hw_late_devices");
    {
      LogFixtureBuilder log(sess.file("hardware_node.tlog"), "hardware_node",
                            {MakeReg<hw::Packet>(1, "/hw/state")});
      hw::State s0{};
      s0.build.revision = 0;
      s0.motor_count = 1;
      s0.motors[0].id = 1;
      s0.motors[0].valid = true;
      s0.motors[0].velocity_rps = 1.5;

      hw::State s1 = s0;
      s1.motor_count = 2;
      s1.motors[1].id = 2;
      s1.motors[1].valid = true;
      s1.motors[1].velocity_rps = 7.25;
      s1.pwm_output_count = 1;
      s1.pwm_outputs[0] = {41, true, 0.75};
      s1.digital_output_count = 1;
      s1.digital_outputs[0] = {3, true, true};

      log.Send(1, kStartNs, EncodeHwState(s0));
      log.Send(1, kStartNs + 20 * kMs, EncodeHwState(s1));
      log.Finish();
    }

    const auto dumped = RunLogDump(sess.dir());
    ASSERT_EQ(dumped.size(), 2u);
    const double dumped_vel =
        dumped[1]["hardware"]["motors"][1]["velocity_rps"].get<double>();

    Review review{Library(), kDefaultCacheBytes};
    const Response ch_resp =
        review.Get("/review/hw_late_devices/channels.json", "");
    ASSERT_EQ(ch_resp.status, 200) << ch_resp.body;
    const json ch_doc = json::parse(ch_resp.body);
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/motors/1/velocity_rps"));
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/motors/2/velocity_rps"));
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/pwm_outputs/41/output"));
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/digital_outputs/3/value"));
    EXPECT_FALSE(HasChannel(ch_doc, "hw/state/gateway_build_id"));

    const Response snap_resp =
        review.Get("/review/hw_late_devices/snapshot",
                   "t_ns=" + std::to_string(kStartNs + 20 * kMs));
    ASSERT_EQ(snap_resp.status, 200) << snap_resp.body;
    const json snap = json::parse(snap_resp.body)["channels"];
    ASSERT_TRUE(snap.contains("hw/state/motors/2/velocity_rps"));
    EXPECT_EQ(snap["hw/state/motors/2/velocity_rps"]["value"].get<double>(),
              dumped_vel);
    EXPECT_EQ(snap["hw/state/pwm_outputs/41/output"]["value"].get<double>(),
              0.75);
    EXPECT_EQ(snap["hw/state/digital_outputs/3/value"]["value"].get<double>(),
              1.0);
  }

  // (b) Mid-second transient motor 7 appearing only at t=0.5 s.
  {
    const ScopedSession sess("hw_transient_motor");
    {
      LogFixtureBuilder log(sess.file("hardware_node.tlog"), "hardware_node",
                            {MakeReg<hw::Packet>(1, "/hw/state")});
      hw::State base{};
      base.motor_count = 1;
      base.motors[0].id = 1;
      base.motors[0].valid = true;
      hw::State with_7 = base;
      with_7.motor_count = 2;
      with_7.motors[1].id = 7;
      with_7.motors[1].valid = true;
      with_7.motors[1].velocity_rps = 12.5;
      const hw::Packet p_base = EncodeHwState(base);
      const hw::Packet p_with_7 = EncodeHwState(with_7);
      log.Send(1, kStartNs, p_base);
      log.Send(1, kStartNs + 500 * kMs, p_with_7);
      log.Send(1, kStartNs + 600 * kMs, p_base);
      log.Finish();
    }

    const auto session = Session::Open(sess.dir());
    const auto ref = session->Find("hw/state/motors/7/velocity_rps");
    ASSERT_TRUE(ref.has_value());
    const auto series = session->ReadSeries(std::span{&*ref, 1}, kStartNs,
                                            kStartNs + kSecond, 1);
    EXPECT_EQ(series[0].count[0], 1u);
    EXPECT_EQ(series[0].last[0], 12.5);
  }

  // (c) Reader MESSAGE at t=0 (motor 1 + bogus 99) before writer SEND at
  //     t=10 ms (motors 1 & 2) -> motor 2 present, motor 99 absent.
  {
    const ScopedSession sess("hw_canon_reset");
    {
      LogFixtureBuilder reader(
          sess.file("alpha.tlog"), "alpha",
          {MakeReg<hw::Packet>(1, "/hw/state", SourceKind::WATCHER)});
      hw::State bogus{};
      bogus.motor_count = 2;
      bogus.motors[0].id = 1;
      bogus.motors[0].valid = true;
      bogus.motors[1].id = 99;
      bogus.motors[1].valid = true;
      reader.Dispatch(1, kStartNs, kStartNs, EncodeHwState(bogus));
      reader.Finish();
    }
    {
      LogFixtureBuilder writer(sess.file("hardware_node.tlog"), "hardware_node",
                               {MakeReg<hw::Packet>(1, "/hw/state")});
      hw::State real{};
      real.motor_count = 2;
      real.motors[0].id = 1;
      real.motors[0].valid = true;
      real.motors[1].id = 2;
      real.motors[1].valid = true;
      writer.Send(1, kStartNs + 10 * kMs, EncodeHwState(real));
      writer.Finish();
    }

    Review review{Library(), kDefaultCacheBytes};
    const Response resp =
        review.Get("/review/hw_canon_reset/channels.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json ch_doc = json::parse(resp.body);
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/motors/1/velocity_rps"));
    EXPECT_TRUE(HasChannel(ch_doc, "hw/state/motors/2/velocity_rps"));
    EXPECT_FALSE(HasChannel(ch_doc, "hw/state/motors/99/velocity_rps"));
  }

  // (d) /hw/state rotating > kMaxTopicChannels (2,048) across motor IDs -> 422
  //     while s1 stays 200.
  {
    const ScopedSession sess("hw_topic_cap");
    {
      LogFixtureBuilder log(sess.file("hardware_node.tlog"), "hardware_node",
                            {MakeReg<hw::Packet>(1, "/hw/state")}, kStartNs,
                            65536);
      for (std::uint16_t id = 1; id <= 170; ++id) {
        hw::State s{};
        s.motor_count = 1;
        s.motors[0].id = id;
        s.motors[0].valid = true;
        log.Send(1, kStartNs + std::int64_t{id} * kMs, EncodeHwState(s));
      }
      log.Finish();
    }

    Review review{Library(), kDefaultCacheBytes};
    EXPECT_EQ(review.Get("/review/hw_topic_cap/channels.json", "").status, 422);
    EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
  }
}

}  // namespace
}  // namespace studio::review
