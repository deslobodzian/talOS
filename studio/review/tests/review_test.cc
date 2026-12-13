#include "studio/review/review.h"

#include <gtest/gtest.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <mach/mach.h>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "nlohmann/json.hpp"
#include "review_test/review_alert_descriptor.h"
#include "review_test/review_alert_generated.h"
#include "review_test/review_message_descriptor.h"
#include "review_test/review_message_generated.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/review/hardware_channels.h"
#include "studio/review/series_cache.h"
#include "studio/review/testdata/fixture.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/launcher/session_retention.h"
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
using talos::event::Context;
using talos::event::EventKind;
using talos::event::MonotonicTime;
using talos::event::Registration;
using talos::event::SourceKind;
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;
using testing::kStartNs;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kSecond = 1'000 * kMs;
constexpr std::size_t kDefaultCacheBytes = 1u << 20;

// Builds a Registration for any FlatBuffers struct T (carrying its reflection
// schema) or talos::hardware::Packet (schema name + hash only).
template <typename T>
Registration MakeReg(std::uint16_t id, std::string name,
                     SourceKind kind = SourceKind::SENDER) {
  using D = talos::Descriptor<T>;
  Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::move(name);
  reg.message_bytes = sizeof(T);
  if constexpr (std::is_same_v<T, hw::Packet>) {
    reg.schema = {std::string{D::kName}, D::kHash, {}};
  } else {
    reg.schema = {std::string{D::kName}, D::kHash,
                  std::string{reinterpret_cast<const char*>(D::kBfbs.data()),
                              D::kBfbs.size()}};
  }
  return reg;
}

Registration MakeCustomReg(std::uint16_t id, std::string name,
                           std::size_t message_bytes,
                           talos::schema::Identity schema,
                           SourceKind kind = SourceKind::SENDER) {
  Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::move(name);
  reg.message_bytes = message_bytes;
  reg.schema = std::move(schema);
  return reg;
}

hw::Packet EncodeDs(std::uint32_t flags, float match_time_s = 0.0f) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  data.fms.match_time_s = match_time_s;
  hw::Packet pkt{};
  pkt.size = static_cast<std::uint32_t>(ds::Encode(data, pkt.data));
  EXPECT_GT(pkt.size, 0u);
  return pkt;
}

hw::Packet EncodeHwState(const hw::State& s) {
  hw::Packet pkt{};
  pkt.size = static_cast<std::uint32_t>(hw::Encode(s, pkt.data));
  EXPECT_GT(pkt.size, 0u);
  return pkt;
}

// Concise builder around tlog::LogWriter for synthetic `.tlog` files in tests.
class LogFixtureBuilder {
 public:
  LogFixtureBuilder(const std::string& path, const std::string& process,
                    const std::vector<Registration>& regs,
                    std::int64_t start_ns = kStartNs,
                    std::size_t buf_bytes = 16384, std::size_t max_files = 1,
                    std::uint64_t session_id = 1)
      : writer_{path, process,
                tlog::LogWriterOptions{buf_bytes, max_files, false},
                session_id} {
    writer_.start(regs, MonotonicTime::from_nanos(start_ns));
  }

  void SendBytes(std::uint16_t id, std::int64_t time_ns,
                 std::span<const std::byte> bytes,
                 std::int64_t publish_ns = -1) {
    Context ctx{};
    ctx.dispatch_index = ++seq_;
    ctx.event_time = MonotonicTime::from_nanos(time_ns);
    ctx.now =
        MonotonicTime::from_nanos(publish_ns == -1 ? time_ns : publish_ns);
    writer_.send(ctx, id, bytes, 0, seq_);
  }

  template <typename T>
  void Send(std::uint16_t id, std::int64_t time_ns, const T& msg) {
    SendBytes(id, time_ns, std::as_bytes(std::span{&msg, 1}));
  }

  template <typename T>
  void SendAt(std::uint16_t id, std::int64_t event_ns, std::int64_t publish_ns,
              const T& msg) {
    Context ctx{};
    ctx.dispatch_index = ++seq_;
    ctx.event_time = MonotonicTime::from_nanos(event_ns);
    ctx.now = MonotonicTime::from_nanos(publish_ns);
    writer_.send(ctx, id, std::as_bytes(std::span{&msg, 1}), 0, seq_);
  }

  void DispatchBytes(std::uint16_t id, std::int64_t event_ns,
                     std::int64_t publish_ns, std::span<const std::byte> bytes,
                     EventKind kind = EventKind::MESSAGE) {
    Context ctx{};
    ctx.kind = kind;
    ctx.source_id = id;
    ctx.dispatch_index = ++seq_;
    ctx.sequence = seq_;
    ctx.event_time = ctx.now = MonotonicTime::from_nanos(event_ns);
    ctx.publish_time = MonotonicTime::from_nanos(publish_ns);
    writer_.dispatch(ctx, bytes);
  }

  template <typename T>
  void Dispatch(std::uint16_t id, std::int64_t event_ns,
                std::int64_t publish_ns, const T& msg) {
    DispatchBytes(id, event_ns, publish_ns, std::as_bytes(std::span{&msg, 1}));
  }

  tlog::LogWriter& raw() { return writer_; }

  void Finish() {
    writer_.flush();
    ASSERT_FALSE(writer_.failed()) << writer_.error();
  }

 private:
  tlog::LogWriter writer_;
  std::uint64_t seq_{0};
};

void PatchManifest(const std::string& dir, std::string_view insertion) {
  std::string text = ReadTextFile(dir + "/manifest.json");
  text.insert(1, insertion);
  WriteTextFile(dir + "/manifest.json", text);
}

const Sample* FindSample(const std::vector<Sample>& snap, ChannelRef ref) {
  const auto it = std::find_if(snap.begin(), snap.end(), [&](const Sample& s) {
    return s.channel.topic == ref.topic && s.channel.channel == ref.channel;
  });
  return it == snap.end() ? nullptr : &*it;
}

bool HasChannel(const json& doc, std::string_view name) {
  for (const auto& ch : doc["channels"]) {
    if (ch["name"] == name) return true;
  }
  return false;
}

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
    if (freopen(output.c_str(), "w", stdout) == nullptr) _exit(126);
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

class ReviewTest : public ::testing::Test {
 protected:
  // RAII session directory inside Library(); removed on destruction even if an
  // ASSERT returns early.
  class ScopedSession {
   public:
    explicit ScopedSession(std::string id, bool with_fixture = false)
        : id_{std::move(id)}, dir_{Library() + "/" + id_} {
      if (with_fixture) {
        testing::WriteFixtureSession(dir_);
      } else {
        fs::create_directories(dir_);
      }
    }
    ~ScopedSession() {
      std::error_code ec;
      fs::remove_all(dir_, ec);
    }
    ScopedSession(const ScopedSession&) = delete;
    ScopedSession& operator=(const ScopedSession&) = delete;
    ScopedSession(ScopedSession&& other) noexcept
        : id_{std::move(other.id_)}, dir_{std::exchange(other.dir_, {})} {}

    const std::string& id() const { return id_; }
    const std::string& dir() const { return dir_; }
    std::string file(std::string_view rel) const {
      return dir_ + "/" + std::string{rel};
    }

   private:
    std::string id_;
    std::string dir_;
  };

  static void SetUpTestSuite() {
    root_ = new ScopedTempDir();
    testing::WriteFixtureSession(Library() + "/s1");
    records_ = new std::vector<json>(LogDump(Library() + "/s1", root_->path()));
  }
  static void TearDownTestSuite() {
    delete records_;
    records_ = nullptr;
    delete root_;
    root_ = nullptr;
  }
  static std::string Directory() { return root_->path().string(); }
  static std::string Library() { return (root_->path() / "library").string(); }
  static std::vector<json> RunLogDump(const std::string& dir) {
    return LogDump(dir, root_->path());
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

  static ScopedTempDir* root_;
  static std::vector<json>* records_;
};

ScopedTempDir* ReviewTest::root_ = nullptr;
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

// Guards the Host check on port 80, where a browser omits the default port
// from Host: a bare loopback name is this server only there.
// REQ-OPS-41
TEST(HostTest, BareLoopbackNameIsThisServerOnlyOnPort80) {
  const struct {
    std::string_view host;
    std::uint16_t port;
    bool allowed;
  } rows[] = {
      {"127.0.0.1:5805", 5805, true},
      {"127.0.0.1", 5805, false},
      {"127.0.0.1", 80, true},
      {"localhost", 80, true},
      {"[::1]", 80, true},
      {"127.0.0.1:80", 80, true},
      {"evil.example", 80, false},
      {"127.0.0.1:81", 80, false},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(std::string{row.host} + " on " + std::to_string(row.port));
    EXPECT_EQ(http::AllowedHost(row.host, row.port), row.allowed);
  }
}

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

// Guards one series request's share of the heap bound (README "Reviewing a
// session"): a request past kMaxSeriesValues (channels x points; here one
// channel named 14 times at 20,000 points) is refused naming the limit, and
// one at it answers within kMaxSeriesRequestBytes. Without the cap, 256
// channels at 20,000 points held ~400 MB however small --cache-mb was.
// REQ-OPS-42
TEST_F(ReviewTest, SeriesPastItsValueCeilingIsRefused) {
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
TEST_F(ReviewTest, SeriesPastItsChannelCapIsRefused) {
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
TEST_F(ReviewTest, OpenSessionsStayWithinTheirCap) {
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

// Guards that a request names only a session directory inside the library:
// a parent, a hidden or encoded name, and a symlink out of the library are
// refused, never opened.
// REQ-OPS-41
TEST_F(ReviewTest, SessionIdOutsideTheLibraryIsRefused) {
  const ScopedTempDir outside_tmp;
  testing::WriteFixtureSession(outside_tmp.path().string());
  fs::create_directory_symlink(outside_tmp.path(), Library() + "/link");
  Review review{Library(), kDefaultCacheBytes};
  EXPECT_EQ(review.Get("/review/s1/bounds.json", "").status, 200);
  for (const std::string id :
       {"..", ".", "%2e%2e", ".hidden", "a\\b", "link", "missing"}) {
    SCOPED_TRACE(id);
    const Response response = review.Get("/review/" + id + "/bounds.json", "");
    EXPECT_TRUE(response.status == 400 || response.status == 404)
        << response.status;
  }
  const json sessions =
      json::parse(review.Get("/review/sessions.json", "").body);
  ASSERT_EQ(sessions.size(), 1u) << sessions.dump();
  EXPECT_EQ(sessions[0]["id"], "s1");
  fs::remove(Library() + "/link");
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

// A reflection schema whose one struct, "t.Loop", holds a field of its own
// type: one a crafted log can carry, never flatc.
std::string SelfContainingSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto type = reflection::CreateType(fbb, reflection::BaseType::Obj,
                                           reflection::BaseType::None, 0, 0, 1);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "inner", type, 0, 0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "t.Loop", &fields, true, 1, 1)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

// Guards that a crafted log (a library may come from a USB stick) fails only
// its own session: "huge" holds one record claiming 4 GiB of payload with a
// checksum its author computed, so it holds no intact record and is refused
// (422) without allocating what the record claims; "loop" sends a topic
// whose schema contains itself, which is not reviewed (no channels) instead
// of recursing until the stack overflows. The server answers s1 throughout.
// REQ-OPS-41
TEST_F(ReviewTest, CraftedLogFailsOnlyItsSession) {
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

// Guards that a reviewed session's dictionary names each alert channel's
// level exactly as the live bridge's /channels.json does ("alert" after
// "labels", `studio::AlertLevelName`): a `status` topic's
// `alert_error_<name>` bool is "error", every other channel "none", so the
// page that lists alerts reads a recorded session like a live one.
// REQ-OPS-37
TEST_F(ReviewTest, ChannelsCarryEachAlertLevelAsTheBridgeDoes) {
  const ScopedSession sess("alerts");
  {
    LogFixtureBuilder log(sess.file("alerts.tlog"), "thing",
                          {MakeReg<review_test::Health>(2, "/thing/status")},
                          kStartNs, 8192);
    log.Send(2, kStartNs, review_test::Health{true, false});
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response channels = review.Get("/review/alerts/channels.json", "");
  ASSERT_EQ(channels.status, 200) << channels.body;
  EXPECT_NE(channels.body.find(
                R"({"name":"thing/status/alert_error_link_lost","unit":"",)"
                R"("kind":"bool","labels":[],"alert":"error"})"),
            std::string::npos)
      << channels.body;
  EXPECT_NE(channels.body.find(R"({"name":"thing/status/ready","unit":"",)"
                               R"("kind":"bool","labels":[],"alert":"none"})"),
            std::string::npos)
      << channels.body;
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
  namespace tlog = talos::event::log;
  const std::string source = dir + ".source";
  testing::WriteFixtureSession(source);
  std::filesystem::create_directories(dir);
  for (const auto& entry : std::filesystem::directory_iterator{source}) {
    std::filesystem::copy(entry.path(),
                          std::filesystem::path{dir} / entry.path().filename());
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
        return h.kind ==
                   static_cast<std::uint16_t>(talos::event::EventKind::TIMER) &&
               h.event_time_ns == kStartNs + 490 * (20 * kMs);
      });
  std::size_t records = 0;
  {
    tlog::LogReader reader{restart};
    tlog::LogReader::Record record;
    while (reader.next(record)) ++records;
  }
  tlog::CopyWithGap(restart, dir + "/shooter.restart1.tlog", tick490, records);
  std::filesystem::remove_all(source);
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
    const auto at =
        static_cast<std::streamoff>(offset + sizeof(tlog::RecordHeader) +
                                    offsetof(tlog::GapRecord, records));
    file.seekp(at);
    const char byte = 0x7F;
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
  std::filesystem::path golden;
  if (update != nullptr && std::string_view{update} == "1") {
    const char* workspace = std::getenv("BUILD_WORKSPACE_DIRECTORY");
    ASSERT_NE(workspace, nullptr) << "update the golden files with bazel run";
    golden = std::filesystem::path{workspace} / "studio/review/testdata/golden";
  } else {
    std::string error;
    std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
        rules_cc::cc::runfiles::Runfiles::CreateForTest(
            BAZEL_CURRENT_REPOSITORY, &error));
    ASSERT_NE(runfiles, nullptr) << error;
    const char* bounds = std::getenv("TALOS_GOLDEN_BOUNDS");
    if (bounds == nullptr) FAIL() << "TALOS_GOLDEN_BOUNDS is not set";
    golden = std::filesystem::path{runfiles->Rlocation(bounds)}.parent_path();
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

// Guards that listing sessions reads no event log (README "Reviewing a
// session": no log file is read whole): a non-simulation session's class is
// the launcher's session_class when current, else "unknown", even when its
// logs would answer. Reading the logs (RecordedMatch) lists the fixture,
// which has no FMS-attached packet, as "other" without a cache.
// REQ-OPS-42
TEST_F(ReviewTest, ListingClassifiesFromTheLauncherCacheOnly) {
  const ScopedTempDir tmp;
  const fs::path library = tmp.path() / "classes";
  testing::WriteFixtureSession((library / "s1").string());
  std::string manifest = ReadTextFile(library / "s1/manifest.json");
  const auto at = manifest.find("\"simulation\": true");
  ASSERT_NE(at, std::string::npos);
  manifest.replace(at, 18, "\"simulation\": false");
  WriteTextFile(library / "s1/manifest.json", manifest);
  std::uintmax_t log_bytes = 0;
  for (const auto& entry : fs::directory_iterator{library / "s1"}) {
    if (entry.path().extension() == ".tlog") log_bytes += entry.file_size();
  }
  const struct {
    const char* cache;  // session_class's content, or null for none
    const char* expected;
  } cases[] = {
      {nullptr, "unknown"},        {"match 0\n", "match"}, {"stale", "unknown"},
      {"stale_reader", "unknown"}, {"current", "other"},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.cache == nullptr ? "no cache" : c.cache);
    const auto file = library / "s1/session_class";
    if (c.cache == nullptr) {
      fs::remove(file);
    } else if (std::string_view{c.cache} == "stale") {
      WriteTextFile(file, "other " + std::to_string(log_bytes + 1) + "\n");
    } else if (std::string_view{c.cache} == "stale_reader") {
      WriteTextFile(file,
                    "other " + std::to_string(log_bytes) + " old.reader\n");
    } else if (std::string_view{c.cache} == "current") {
      fs::remove(file);
      ASSERT_EQ(talos::launcher::RecordedMatch(
                    library / "s1", talos::launcher::ClassCache::kReadWrite),
                talos::launcher::MatchVerdict::kOther);
    } else {
      WriteTextFile(file, c.cache);
    }
    Review review{library, kDefaultCacheBytes};
    const json sessions =
        json::parse(review.Get("/review/sessions.json", "").body);
    ASSERT_EQ(sessions.size(), 1u);
    EXPECT_EQ(sessions[0]["class"], std::string{c.expected});
  }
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

// Guards the static handler that serves the built Studio: "/" is
// index.html, a file has its content type, and nothing outside the root is
// served, whether named by ".." or encoded.
// REQ-OPS-41
TEST(StaticFileTest, ServesOnlyFilesInsideTheRoot) {
  const ScopedTempDir tmp;
  const fs::path& dir = tmp.path();
  tmp.write("root/index.html", "<div id=\"root\"></div>");
  tmp.write("root/assets/app.js", "export {};");
  tmp.write("secret.txt", "secret");

  const Response index = http::StaticFile(dir / "root", "/");
  EXPECT_EQ(index.status, 200);
  EXPECT_EQ(index.content_type, "text/html; charset=utf-8");
  EXPECT_EQ(index.body, "<div id=\"root\"></div>");
  const Response script = http::StaticFile(dir / "root", "/assets/app.js");
  EXPECT_EQ(script.status, 200);
  EXPECT_EQ(script.content_type, "text/javascript");
  for (const std::string url : {"/../secret.txt", "/assets/../../secret.txt",
                                "//etc/passwd", "/missing", "/assets"}) {
    SCOPED_TRACE(url);
    EXPECT_EQ(http::StaticFile(dir / "root", url).status, 404);
  }
  EXPECT_EQ(http::StaticFile(dir / "root", "/%2e%2e/secret.txt").status, 400);
  EXPECT_EQ(http::StaticFile({}, "/").status, 404);
}

// Off (no pulse) and a centre pulse both have an output of 0; review reads
// them apart by the request's mode channel, its wire value. Dropping the
// mode, as the flattener did for every string, shows both as 0.
// REQ-OPS-41, REQ-SAFE-03
TEST(HardwareChannelsTest, PwmModeReadsOffApartFromACentrePulse) {
  talos::hardware::Command command;
  command.pwm_output_count = 2;
  command.pwm_outputs[0] = {41, talos::hardware::PwmMode::kOff, 0.0};
  command.pwm_outputs[1] = {42, talos::hardware::PwmMode::kPulse, 0.0};
  talos::hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(talos::hardware::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  std::vector<HardwareSample> samples;
  FlattenHardware(talos::hardware::kCommandTopic,
                  talos::launcher::HardwareRecord::kCommand,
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
  talos::hardware::Command command;
  command.count = 2;
  command.motors[0] = {1, talos::hardware::Mode::kNeutral, 0, 0.0, 0.0};
  command.motors[1] = {2, talos::hardware::Mode::kVoltage, 0, 0.0, 0.0};
  talos::hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(talos::hardware::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  std::vector<HardwareSample> samples;
  FlattenHardware(talos::hardware::kCommandTopic,
                  talos::launcher::HardwareRecord::kCommand,
                  std::as_bytes(std::span{&packet, 1}), samples);
  std::map<std::string, double> values;
  for (const HardwareSample& sample : samples) {
    values[sample.name] = talos::telemetry::DoubleFromRaw(sample.raw);
  }
  const std::map<std::string, double> expected{
      {"hw/command/motors/1/mode",
       static_cast<double>(talos::hardware::Mode::kNeutral)},
      {"hw/command/motors/1/demand", 0.0},
      {"hw/command/motors/2/mode",
       static_cast<double>(talos::hardware::Mode::kVoltage)},
      {"hw/command/motors/2/demand", 0.0}};
  for (const auto& [name, value] : expected) {
    ASSERT_TRUE(values.contains(name)) << name;
    EXPECT_EQ(values[name], value) << name;
  }
}

// Guards timeline.json mode transitions (all 5 modes + FMS flag) and
// REQ-OPS-51: when hardware_not_decoded is true, modes is empty so consumers
// never misread undecoded hardware packets as "disabled".
// REQ-OPS-41, REQ-OPS-51
TEST_F(ReviewTest, TimelineModesAndHardwareNotDecoded) {
  // All 5 modes + FMS transition in a small synthetic session.
  {
    const ScopedSession sess("modes");
    LogFixtureBuilder log(sess.file("bridge.tlog"), "bridge",
                          {MakeReg<hw::Packet>(2, "/hw/state/driver_station")},
                          kStartNs, 8192);
    const struct {
      std::int64_t offset_ms;
      std::uint32_t flags;
    } packets[] = {
        {0, ds::kDsAttached},
        {1000, ds::kDsAttached | ds::kFmsAttached},
        {2000,
         ds::kDsAttached | ds::kFmsAttached | ds::kEnabled | ds::kAutonomous},
        {3000, ds::kDsAttached | ds::kFmsAttached | ds::kEnabled | ds::kTeleop},
        {4000, ds::kDsAttached | ds::kEnabled | ds::kTest},
        {5000, ds::kDsAttached | ds::kEStop},
    };
    for (const auto& p : packets) {
      log.Send(2, kStartNs + p.offset_ms * kMs, EncodeDs(p.flags));
    }
    log.Finish();

    Review review{Library(), kDefaultCacheBytes};
    const Response modes_resp = review.Get("/review/modes/timeline.json", "");
    ASSERT_EQ(modes_resp.status, 200) << modes_resp.body;
    const json tl = json::parse(modes_resp.body);
    EXPECT_EQ(tl["hardware_not_decoded"], false);
    EXPECT_EQ(tl["modes_dropped"], 0);
    ASSERT_EQ(tl["modes"].size(), 6u);
    EXPECT_EQ(tl["modes"][0]["mode"], "disabled");
    EXPECT_EQ(tl["modes"][0]["fms"], false);
    EXPECT_EQ(tl["modes"][1]["mode"], "disabled");
    EXPECT_EQ(tl["modes"][1]["fms"], true);
    EXPECT_EQ(tl["modes"][2]["mode"], "auto");
    EXPECT_EQ(tl["modes"][2]["fms"], true);
    EXPECT_EQ(tl["modes"][3]["mode"], "teleop");
    EXPECT_EQ(tl["modes"][3]["fms"], true);
    EXPECT_EQ(tl["modes"][4]["mode"], "test");
    EXPECT_EQ(tl["modes"][4]["fms"], false);
    EXPECT_EQ(tl["modes"][5]["mode"], "estop");
    EXPECT_EQ(tl["modes"][5]["start_ns"],
              std::to_string(kStartNs + 5 * kSecond));
    EXPECT_EQ(tl["modes"][5]["end_ns"], std::to_string(kStartNs + 5 * kSecond));
  }

  // Hardware protocol mismatch: hardware_not_decoded is true and modes is [].
  {
    const ScopedSession foreign("foreign_tl", /*with_fixture=*/true);
    const std::uint16_t other = talos::protocol::kProtocolVersion - 1;
    PatchManifest(foreign.dir(), "\n  \"hardware_protocol_version\": " +
                                     std::to_string(other) + ",");
    Review review{Library(), kDefaultCacheBytes};
    const Response foreign_resp =
        review.Get("/review/foreign_tl/timeline.json", "");
    ASSERT_EQ(foreign_resp.status, 200) << foreign_resp.body;
    const json foreign_tl = json::parse(foreign_resp.body);
    EXPECT_EQ(foreign_tl["hardware_not_decoded"], true);
    EXPECT_TRUE(foreign_tl["modes"].empty());
    EXPECT_EQ(foreign_tl["modes_dropped"], 0);
    EXPECT_EQ(foreign_tl["alerts"].size(), 1u);
    EXPECT_EQ(foreign_tl["runs"].size(), 3u);
  }
}

// Guards alert intervals in timeline.json: an alert raised and cleared closes
// at the clearing record's publish_ns; one still active at session end closes
// at session end_ns.
// REQ-OPS-37, REQ-OPS-41
TEST_F(ReviewTest, TimelineAlertsCoverClearedAndActiveToEnd) {
  const ScopedSession sess("alert_tl");
  {
    LogFixtureBuilder log(sess.file("thing.tlog"), "thing",
                          {MakeReg<review_test::Health>(2, "/thing/status")},
                          kStartNs, 8192);
    const struct {
      std::int64_t offset_ms;
      bool active;
    } samples[] = {
        {0, false},    {1000, true}, {2000, true},
        {3000, false}, {5000, true}, {8000, true},
    };
    for (const auto& s : samples) {
      log.Send(2, kStartNs + s.offset_ms * kMs,
               review_test::Health{s.active, !s.active});
    }
    log.Finish();
  }
  Review review{Library(), kDefaultCacheBytes};
  const Response resp = review.Get("/review/alert_tl/timeline.json", "");
  ASSERT_EQ(resp.status, 200) << resp.body;
  const json tl = json::parse(resp.body);
  ASSERT_EQ(tl["alerts"].size(), 2u);
  EXPECT_EQ(tl["alerts"][0]["channel"], "thing/status/alert_error_link_lost");
  EXPECT_EQ(tl["alerts"][0]["level"], "error");
  EXPECT_EQ(tl["alerts"][0]["start_ns"],
            std::to_string(kStartNs + 1 * kSecond));
  EXPECT_EQ(tl["alerts"][0]["end_ns"], std::to_string(kStartNs + 3 * kSecond));
  EXPECT_EQ(tl["alerts"][1]["start_ns"],
            std::to_string(kStartNs + 5 * kSecond));
  EXPECT_EQ(tl["alerts"][1]["end_ns"], std::to_string(kStartNs + 8 * kSecond));
}

// Guards manifest runs[] mapping via origin_wall_ns, end_wall_ns == 0 -> null,
// runs_dropped preservation, and never guessing runs from .restart<N>.tlog
// filenames when manifest.json has no runs.
// REQ-OPS-41
TEST_F(ReviewTest, TimelineRunsMapFromManifestAndHandleUnfinishedRuns) {
  Review review{Library(), kDefaultCacheBytes};
  {
    const ScopedSession sess("runs_tl", /*with_fixture=*/true);
    std::ofstream{sess.file("manifest.json")}
        << "{\n  \"session_id\": " << testing::kSessionId
        << ",\n  \"simulation\": true,\n  \"start_wall_ns\": "
        << testing::kStartWallNs << ",\n  \"end_wall_ns\": 0,\n  \"nodes\": [\n"
        << "    {\"name\": \"shooter\", \"runs_dropped\": 3, \"runs\": [\n"
        << "      {\"pid\": 1, \"start_wall_ns\": " << testing::kStartWallNs
        << ", \"end_wall_ns\": " << (testing::kStartWallNs + 2 * kSecond)
        << ", \"reason\": \"stalled\"},\n"
        << "      {\"pid\": 2, \"start_wall_ns\": "
        << (testing::kStartWallNs + 4 * kSecond)
        << ", \"end_wall_ns\": 0, \"reason\": \"running\"}\n"
        << "    ]}\n  ]\n}\n";
    const Response resp = review.Get("/review/runs_tl/timeline.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json tl = json::parse(resp.body);
    EXPECT_EQ(tl["runs_dropped"], 3);
    ASSERT_EQ(tl["runs"].size(), 2u);
    EXPECT_EQ(tl["runs"][0]["node"], "shooter");
    EXPECT_EQ(tl["runs"][0]["start_ns"], std::to_string(kStartNs));
    EXPECT_EQ(tl["runs"][0]["end_ns"], std::to_string(kStartNs + 2 * kSecond));
    EXPECT_EQ(tl["runs"][0]["reason"], "stalled");
    EXPECT_EQ(tl["runs"][1]["start_ns"],
              std::to_string(kStartNs + 4 * kSecond));
    EXPECT_TRUE(tl["runs"][1]["end_ns"].is_null());
    EXPECT_EQ(tl["runs"][1]["reason"], "running");
  }

  {
    const ScopedSession no_manifest("no_manifest_tl", /*with_fixture=*/true);
    fs::remove(no_manifest.file("manifest.json"));
    const Response no_m =
        review.Get("/review/no_manifest_tl/timeline.json", "");
    ASSERT_EQ(no_m.status, 200) << no_m.body;
    const json no_m_tl = json::parse(no_m.body);
    EXPECT_TRUE(no_m_tl["runs"].empty());
    EXPECT_EQ(no_m_tl["runs_dropped"], 0);
  }
}

// Guards REQ-OPS-42 timeline heap caps: pathological flapping past
// kMaxTimelineModes and kMaxTimelineAlerts stays capped at the exact ceiling
// and reports the dropped counts, closing the last kept mode at its actual
// transition rather than falsely extending it to session end.
// REQ-OPS-42
TEST_F(ReviewTest, TimelineCapsFlappingModesAndAlerts) {
  const ScopedSession sess("flap");
  constexpr std::size_t kExtraModes = 5;
  constexpr std::size_t kExtraAlerts = 7;
  {
    LogFixtureBuilder log(sess.file("flap.tlog"), "flap",
                          {MakeReg<hw::Packet>(2, "/hw/state/driver_station"),
                           MakeReg<review_test::Health>(3, "/thing/status")},
                          kStartNs, 65536);
    const std::size_t total_modes = kMaxTimelineModes + kExtraModes;
    const std::size_t total_alert_edges =
        (kMaxTimelineAlerts + kExtraAlerts) * 2;
    const std::size_t steps = std::max(total_modes, total_alert_edges);
    for (std::size_t i = 0; i < steps; ++i) {
      const std::int64_t t = kStartNs + static_cast<std::int64_t>(i) * kMs;
      if (i < total_modes) {
        log.Send(2, t,
                 EncodeDs(ds::kDsAttached |
                          ((i % 2 == 1) ? (ds::kEnabled | ds::kTeleop) : 0)));
      }
      if (i < total_alert_edges) {
        log.Send(3, t, review_test::Health{i % 2 == 0, i % 2 == 1});
      }
    }
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response resp = review.Get("/review/flap/timeline.json", "");
  ASSERT_EQ(resp.status, 200) << resp.body;
  const json tl = json::parse(resp.body);
  EXPECT_EQ(tl["modes"].size(), kMaxTimelineModes);
  EXPECT_EQ(tl["modes_dropped"], kExtraModes);
  EXPECT_EQ(tl["modes"].back()["end_ns"],
            std::to_string(kStartNs +
                           static_cast<std::int64_t>(kMaxTimelineModes) * kMs));
  EXPECT_EQ(tl["alerts"].size(), kMaxTimelineAlerts);
  EXPECT_EQ(tl["alerts_dropped"], kExtraAlerts);
}

// A reflection schema for one status struct with three alert bools (offsets
// 0, 1, 2), used to test multi-alert status topics without altering the
// checked-in fixture schema.
std::string MultiAlertSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto bool_type = reflection::CreateType(
      fbb, reflection::BaseType::Bool, reflection::BaseType::None, -1, 0, 1);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "alert_error_held", bool_type, 0, 0),
      reflection::CreateFieldDirect(fbb, "alert_error_late", bool_type, 1, 1),
      reflection::CreateFieldDirect(fbb, "alert_warning_flap", bool_type, 2, 2),
  };
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "review_test.MultiAlert", &fields,
                                     /*is_struct=*/true, /*minalign=*/1,
                                     /*bytesize=*/3),
  };
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

void SendMultiAlert(LogFixtureBuilder& log, std::int64_t offset_ms, bool held,
                    bool late, bool flap) {
  const std::array<std::byte, 3> payload{
      static_cast<std::byte>(held ? 1 : 0),
      static_cast<std::byte>(late ? 1 : 0),
      static_cast<std::byte>(flap ? 1 : 0),
  };
  log.SendBytes(2, kStartNs + offset_ms * kMs, payload);
}

// Guards the per-channel alert cap on a multi-alert status topic: a peer
// alert flapping past kMaxTimelineAlerts cannot starve an earlier long-lived
// alert that closes after the flaps or stays active until session end, and
// alerts_dropped counts every dropped interval across per-channel and global
// truncation.
// REQ-OPS-37, REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, TimelineAlertCapPreservesEarlyAlertDespiteFlappingPeer) {
  const ScopedSession sess("multi_alert_flap");
  constexpr std::size_t kExtraFlaps = 5;
  constexpr std::size_t kTotalFlaps = kMaxTimelineAlerts + kExtraFlaps;
  const std::int64_t last_ms = 2 + static_cast<std::int64_t>(kTotalFlaps) * 2;
  {
    LogFixtureBuilder log(
        sess.file("multi.tlog"), "multi",
        {MakeCustomReg(2, "/multi/status", 3,
                       {"review_test.MultiAlert", 2, MultiAlertSchema()})},
        kStartNs, 65536);
    SendMultiAlert(log, 0, true, false, false);
    SendMultiAlert(log, 1, true, true, false);
    for (std::size_t i = 0; i < kTotalFlaps; ++i) {
      const std::int64_t base_ms = 2 + static_cast<std::int64_t>(i) * 2;
      SendMultiAlert(log, base_ms, true, true, true);
      SendMultiAlert(log, base_ms + 1, true, true, false);
    }
    SendMultiAlert(log, last_ms, true, false, false);
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response resp =
      review.Get("/review/multi_alert_flap/timeline.json", "");
  ASSERT_EQ(resp.status, 200) << resp.body;
  const json tl = json::parse(resp.body);
  ASSERT_EQ(tl["alerts"].size(), kMaxTimelineAlerts);
  EXPECT_EQ(tl["alerts_dropped"], kExtraFlaps + 2);

  EXPECT_EQ(tl["alerts"][0]["channel"], "multi/status/alert_error_held");
  EXPECT_EQ(tl["alerts"][0]["level"], "error");
  EXPECT_EQ(tl["alerts"][0]["start_ns"], std::to_string(kStartNs));
  EXPECT_EQ(tl["alerts"][0]["end_ns"],
            std::to_string(kStartNs + last_ms * kMs));

  EXPECT_EQ(tl["alerts"][1]["channel"], "multi/status/alert_error_late");
  EXPECT_EQ(tl["alerts"][1]["level"], "error");
  EXPECT_EQ(tl["alerts"][1]["start_ns"], std::to_string(kStartNs + 1 * kMs));
  EXPECT_EQ(tl["alerts"][1]["end_ns"],
            std::to_string(kStartNs + last_ms * kMs));

  EXPECT_EQ(tl["alerts"][2]["channel"], "multi/status/alert_warning_flap");
  EXPECT_EQ(tl["alerts"][2]["level"], "warning");
  EXPECT_EQ(tl["alerts"][2]["start_ns"], std::to_string(kStartNs + 2 * kMs));
  EXPECT_EQ(tl["alerts"][2]["end_ns"], std::to_string(kStartNs + 3 * kMs));

  const std::int64_t last_kept_flap_ms =
      2 + static_cast<std::int64_t>(kMaxTimelineAlerts - 3) * 2;
  EXPECT_EQ(tl["alerts"].back()["channel"], "multi/status/alert_warning_flap");
  EXPECT_EQ(tl["alerts"].back()["start_ns"],
            std::to_string(kStartNs + last_kept_flap_ms * kMs));
  EXPECT_EQ(tl["alerts"].back()["end_ns"],
            std::to_string(kStartNs + (last_kept_flap_ms + 1) * kMs));
}

// Guards GET /review/<id>/declared.json: serves graph.json verbatim when
// present and 404 plain text when absent.
// REQ-OPS-41, REQ-CONTRACT-29
TEST_F(ReviewTest, DeclaredServesGraphJsonOr404WhenAbsent) {
  Review review{Library(), kDefaultCacheBytes};
  const Response present = review.Get("/review/s1/declared.json", "");
  ASSERT_EQ(present.status, 200) << present.body;
  EXPECT_EQ(present.content_type, "application/json");
  EXPECT_EQ(present.body, ReadTextFile(Library() + "/s1/graph.json"));

  const ScopedSession sess("no_graph", /*with_fixture=*/true);
  fs::remove(sess.file("graph.json"));
  const Response absent = review.Get("/review/no_graph/declared.json", "");
  EXPECT_EQ(absent.status, 404);
  EXPECT_EQ(absent.content_type, "text/plain; charset=utf-8");
}

// Guards that GET /review/<id>/declared.json refuses a graph.json symlink
// pointing outside the session library with 404 instead of reading it.
// REQ-OPS-41
TEST_F(ReviewTest, DeclaredRefusesSymlinkOutsideLibrary) {
  const ScopedTempDir outside_tmp;
  const fs::path outside =
      outside_tmp.write("outside_graph.json", R"({"secret":true})");
  const ScopedSession sess("symlink_graph", /*with_fixture=*/true);
  fs::remove(sess.file("graph.json"));
  fs::create_symlink(outside, sess.file("graph.json"));

  Review review{Library(), kDefaultCacheBytes};
  const Response resp = review.Get("/review/symlink_graph/declared.json", "");
  EXPECT_EQ(resp.status, 404);
  EXPECT_EQ(resp.content_type, "text/plain; charset=utf-8");
  EXPECT_EQ(resp.body.find("secret"), std::string::npos) << resp.body;
}

// Guards canonical alert stream selection during Session::Open(): a sender's
// SEND stream beats receive-side MESSAGE streams even when a receiver logs
// earlier or its path sorts first, and when only receivers exist the
// lexicographically smallest log path wins while keeping intervals across that
// process's restarted log files.
// REQ-OPS-37, REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, TimelineAlertsFollowCanonicalStreamAndSkipNonCanonical) {
  const auto write_messages =
      [](const std::string& path, const std::string& process,
         const std::vector<std::pair<std::int64_t, bool>>& samples) {
        LogFixtureBuilder log(path, process,
                              {MakeReg<review_test::Health>(
                                  2, "/thing/status", SourceKind::WATCHER)},
                              kStartNs, 8192);
        for (const auto& [offset_ms, active] : samples) {
          const std::int64_t t = kStartNs + offset_ms * kMs;
          log.Dispatch(2, t, t, review_test::Health{active, !active});
        }
        log.Finish();
      };

  {
    const ScopedSession sess("canon_sender");
    write_messages(sess.file("alpha.tlog"), "alpha",
                   {{0, true}, {500, false}, {1500, true}, {2500, false}});
    {
      LogFixtureBuilder log(sess.file("thing.tlog"), "thing",
                            {MakeReg<review_test::Health>(2, "/thing/status")},
                            kStartNs, 8192);
      log.Send(2, kStartNs + 1000 * kMs, review_test::Health{true, false});
      log.Send(2, kStartNs + 3000 * kMs, review_test::Health{false, true});
      log.Finish();
    }
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/canon_sender/timeline.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json tl = json::parse(resp.body);
    EXPECT_EQ(tl["alerts_dropped"], 0);
    ASSERT_EQ(tl["alerts"].size(), 1u);
    EXPECT_EQ(tl["alerts"][0]["start_ns"],
              std::to_string(kStartNs + 1 * kSecond));
    EXPECT_EQ(tl["alerts"][0]["end_ns"],
              std::to_string(kStartNs + 3 * kSecond));
  }

  {
    const ScopedSession sess("canon_receiver");
    write_messages(sess.file("beta.tlog"), "beta",
                   {{0, true}, {1000, false}, {4000, true}, {4500, false}});
    write_messages(sess.file("gamma.tlog"), "gamma",
                   {{500, true}, {1500, false}, {6500, true}, {7000, false}});
    write_messages(sess.file("alpha.tlog"), "alpha",
                   {{2000, true}, {3000, false}});
    write_messages(sess.file("alpha.restart1.tlog"), "alpha",
                   {{5000, true}, {6000, false}});
    Review review{Library(), kDefaultCacheBytes};
    const Response resp =
        review.Get("/review/canon_receiver/timeline.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json tl = json::parse(resp.body);
    EXPECT_EQ(tl["alerts_dropped"], 0);
    ASSERT_EQ(tl["alerts"].size(), 2u);
    EXPECT_EQ(tl["alerts"][0]["start_ns"],
              std::to_string(kStartNs + 2 * kSecond));
    EXPECT_EQ(tl["alerts"][0]["end_ns"],
              std::to_string(kStartNs + 3 * kSecond));
    EXPECT_EQ(tl["alerts"][1]["start_ns"],
              std::to_string(kStartNs + 5 * kSecond));
    EXPECT_EQ(tl["alerts"][1]["end_ns"],
              std::to_string(kStartNs + 6 * kSecond));
  }
}

// A reflection schema for one struct of `count` bool fields, each named
// `<prefix><0..count-1>`, used to exercise snapshot channel and byte caps.
std::string ManyBoolsSchema(const std::string& struct_name,
                            const std::string& prefix, std::uint16_t count) {
  flatbuffers::FlatBufferBuilder fbb;
  const auto bool_type = reflection::CreateType(
      fbb, reflection::BaseType::Bool, reflection::BaseType::None, -1, 0, 1);
  std::vector<std::pair<std::string, std::uint16_t>> names;
  names.reserve(count);
  for (std::uint16_t i = 0; i < count; ++i) {
    names.emplace_back(prefix + std::to_string(i), i);
  }
  std::sort(names.begin(), names.end());
  std::vector<flatbuffers::Offset<reflection::Field>> fields;
  fields.reserve(count);
  for (const auto& [name, id] : names) {
    fields.push_back(
        reflection::CreateFieldDirect(fbb, name.c_str(), bool_type, id, id));
  }
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, struct_name.c_str(), &fields,
                                     /*is_struct=*/true, /*minalign=*/1,
                                     /*bytesize=*/count),
  };
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

void WriteManyBoolTopicsLog(
    const std::string& tlog_path, const std::string& proc,
    const std::string& schema_suffix, const std::string& topic_prefix,
    const std::string& field_prefix, std::size_t topic_count,
    std::uint16_t fields_per_topic, std::uint64_t hash_base) {
  const std::string schema_name = "review_test." + schema_suffix;
  const std::string bfbs =
      ManyBoolsSchema(schema_name, field_prefix, fields_per_topic);
  std::vector<Registration> regs;
  regs.reserve(topic_count);
  for (std::size_t t = 0; t < topic_count; ++t) {
    regs.push_back(
        MakeCustomReg(static_cast<std::uint16_t>(t + 1),
                      "/" + topic_prefix + std::to_string(t) + "/state",
                      fields_per_topic, {schema_name, hash_base + t, bfbs}));
  }
  LogFixtureBuilder log(tlog_path, proc, regs, kStartNs, 65536);
  const std::vector<std::byte> payload(fields_per_topic, std::byte{1});
  for (std::size_t t = 0; t < topic_count; ++t) {
    log.SendBytes(static_cast<std::uint16_t>(t + 1), kStartNs, payload);
  }
  log.Finish();
}

// Guards REQ-OPS-42's snapshot ceiling: a session with more than
// kMaxSnapshotChannels channels returns valid JSON capped at
// kMaxSnapshotChannels, and one whose channel names would exceed
// kMaxSnapshotBytes stops before exceeding kMaxSnapshotBytes while keeping
// valid JSON.
// REQ-OPS-42
TEST_F(ReviewTest, SnapshotStaysWithinChannelAndByteCaps) {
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

// Guards the end_ns == bounds.end_ns alert ambiguity: an alert that genuinely
// clears on the exact final timestamp reports active_at_end == false, while one
// still active at session end reports active_at_end == true (both share the
// same end_ns == bounds.end_ns).
// REQ-OPS-37, REQ-OPS-41
TEST_F(ReviewTest, TimelineAlertsDistinguishClearedAtEndFromActiveAtEnd) {
  const ScopedSession sess("alert_end_ambiguity");
  constexpr std::int64_t kEndMs = 4000;
  {
    LogFixtureBuilder log(
        sess.file("multi.tlog"), "multi",
        {MakeCustomReg(2, "/multi/status", 3,
                       {"review_test.MultiAlert", 2, MultiAlertSchema()})},
        kStartNs, 8192);
    SendMultiAlert(log, 0, true, false, false);
    SendMultiAlert(log, 1000, true, true, true);
    SendMultiAlert(log, 2000, true, true, false);
    SendMultiAlert(log, kEndMs, true, false, false);
    log.Finish();
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response bounds_resp =
      review.Get("/review/alert_end_ambiguity/bounds.json", "");
  const Response tl_resp =
      review.Get("/review/alert_end_ambiguity/timeline.json", "");
  ASSERT_EQ(bounds_resp.status, 200) << bounds_resp.body;
  ASSERT_EQ(tl_resp.status, 200) << tl_resp.body;
  const std::string end_ns = json::parse(bounds_resp.body)["end_ns"];
  ASSERT_EQ(end_ns, std::to_string(kStartNs + kEndMs * kMs));
  const json alerts = json::parse(tl_resp.body)["alerts"];
  ASSERT_EQ(alerts.size(), 3u) << alerts.dump();

  EXPECT_EQ(alerts[0]["channel"], "multi/status/alert_error_held");
  EXPECT_EQ(alerts[0]["end_ns"], end_ns);
  ASSERT_TRUE(alerts[0].contains("active_at_end")) << alerts[0].dump();
  EXPECT_EQ(alerts[0]["active_at_end"], true);

  EXPECT_EQ(alerts[1]["channel"], "multi/status/alert_warning_flap");
  EXPECT_EQ(alerts[1]["end_ns"], std::to_string(kStartNs + 2 * kSecond));
  ASSERT_TRUE(alerts[1].contains("active_at_end")) << alerts[1].dump();
  EXPECT_EQ(alerts[1]["active_at_end"], false);

  EXPECT_EQ(alerts[2]["channel"], "multi/status/alert_error_late");
  EXPECT_EQ(alerts[2]["end_ns"], end_ns);
  ASSERT_TRUE(alerts[2].contains("active_at_end")) << alerts[2].dump();
  EXPECT_EQ(alerts[2]["active_at_end"], false);
}

// Guards bounds.json pose_topic: reads [studio] pose_topic from the session's
// manifest config_path when readable, and reports null without failing open
// when absent or unreadable (e.g. a session copied from a robot).
// REQ-OPS-41
TEST_F(ReviewTest, BoundsExposeConfiguredStudioPoseTopic) {
  const ScopedSession sess("pose_cfg", /*with_fixture=*/true);
  const std::string config_path = sess.file("robot.toml");
  WriteTextFile(config_path,
                "[studio]\npose_topic = \"/alt_odom/state\"\n\n[subsystems]\n");
  PatchManifest(sess.dir(), "\n  \"config_path\": \"" + config_path + "\",");

  {
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/pose_cfg/bounds.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json bounds = json::parse(resp.body);
    ASSERT_TRUE(bounds.contains("pose_topic")) << resp.body;
    EXPECT_EQ(bounds["pose_topic"], "/alt_odom/state");
  }

  fs::remove(config_path);
  {
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/pose_cfg/bounds.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json bounds = json::parse(resp.body);
    ASSERT_TRUE(bounds.contains("pose_topic")) << resp.body;
    EXPECT_TRUE(bounds["pose_topic"].is_null());
  }
}

// Guards REQ-OPS-42 on manifest.json's config_path: Session::Open refuses
// oversized (> 1 MiB) and non-regular (FIFO, symlink to FIFO) configs without
// hanging or allocating unbounded memory, returning pose_topic == null while
// still reading [studio] pose_topic through a single bounded include.
// REQ-OPS-42, REQ-OPS-41
TEST_F(ReviewTest, BoundedConfigReadRefusesOversizedAndNonRegularConfigPath) {
  {
    const ScopedSession sess("pose_huge", /*with_fixture=*/true);
    const std::string cfg = sess.file("robot.toml");
    PatchManifest(sess.dir(), "\n  \"config_path\": \"" + cfg + "\",");
    {
      std::ofstream out{cfg, std::ios::binary};
      out << "[studio]\npose_topic = \"/huge/state\"\n\n[subsystems]\n";
      const std::string pad(1024, 'x');
      for (int i = 0; i < 1025; ++i) out << "# " << pad << '\n';
    }
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/pose_huge/bounds.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json bounds = json::parse(resp.body);
    ASSERT_TRUE(bounds.contains("pose_topic")) << resp.body;
    EXPECT_TRUE(bounds["pose_topic"].is_null()) << bounds["pose_topic"];
  }

  {
    const ScopedSession sess("pose_fifo", /*with_fixture=*/true);
    const std::string fifo = sess.file("config.fifo");
    const std::string link = sess.file("link.toml");
    const std::string inc_cfg = sess.file("inc.toml");
    PatchManifest(sess.dir(), "\n  \"config_path\": \"" + fifo + "\",");
    ASSERT_EQ(mkfifo(fifo.c_str(), 0600), 0);
    fs::create_symlink(fifo, link);
    WriteTextFile(inc_cfg, "include = \"config.fifo\"\n");

    const auto check_null = [&](const std::string& path) {
      std::string manifest = ReadTextFile(sess.file("manifest.json"));
      const auto pos = manifest.find("\"config_path\"");
      ASSERT_NE(pos, std::string::npos);
      const auto end = manifest.find('\n', pos);
      manifest.replace(pos, end - pos, "\"config_path\": \"" + path + "\",");
      WriteTextFile(sess.file("manifest.json"), manifest);
      Review review{Library(), kDefaultCacheBytes};
      const Response resp = review.Get("/review/pose_fifo/bounds.json", "");
      ASSERT_EQ(resp.status, 200) << resp.body;
      const json bounds = json::parse(resp.body);
      ASSERT_TRUE(bounds.contains("pose_topic")) << resp.body;
      EXPECT_TRUE(bounds["pose_topic"].is_null()) << path << ": " << bounds;
    };
    check_null(fifo);
    check_null(link);
    check_null(inc_cfg);
  }

  {
    const ScopedSession sess("pose_inc", /*with_fixture=*/true);
    const std::string cfg = sess.file("robot.toml");
    PatchManifest(sess.dir(), "\n  \"config_path\": \"" + cfg + "\",");
    WriteTextFile(sess.file("base.toml"),
                  "[studio]\npose_topic = \"/base_odom/state\"\n");
    WriteTextFile(cfg, "include = \"base.toml\"\n");
    Review review{Library(), kDefaultCacheBytes};
    const Response resp = review.Get("/review/pose_inc/bounds.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    EXPECT_EQ(json::parse(resp.body)["pose_topic"], "/base_odom/state");
  }
}

// Guards REQ-OPS-41/REQ-OPS-42 publish/receipt skew > 1 s: a message published
// 5 s before or after its event/receipt time is returned by both ReadSeries
// and Snapshot, and Snapshot checks overlapping seconds instead of stopping at
// the first (older-published) record it sees.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, PublishReceiptSkewOverOneSecond) {
  const auto dispatch_shot = [](LogFixtureBuilder& log, std::int64_t event_ns,
                                std::int64_t publish_ns, double pos) {
    log.Dispatch(2, event_ns, publish_ns,
                 review_test::Shot{pos, 1, review_test::Mode::IDLE, true, 1});
  };

  {
    const ScopedSession sess("skew_lead");
    {
      LogFixtureBuilder log(
          sess.file("obs.tlog"), "obs",
          {MakeReg<review_test::Shot>(2, "/lead/state", SourceKind::WATCHER)},
          kStartNs, 8192);
      dispatch_shot(log, kStartNs + 4 * kSecond, kStartNs + 4 * kSecond, 40.0);
      dispatch_shot(log, kStartNs + 7 * kSecond, kStartNs + 2 * kSecond, 20.0);
      log.Finish();
    }
    const auto session = Session::Open(sess.dir());
    ASSERT_EQ(session->files().size(), 1u);
    EXPECT_EQ(session->files()[0].max_lead_s, 5);
    EXPECT_EQ(session->files()[0].max_lag_s, 0);
    const auto ref = session->Find("lead/state/position_m");
    ASSERT_TRUE(ref.has_value());

    const auto series = session->ReadSeries(
        std::span{&*ref, 1}, kStartNs + 1 * kSecond, kStartNs + 3 * kSecond, 2);
    ASSERT_EQ(series.size(), 1u);
    EXPECT_EQ(series[0].count[1], 1u);
    EXPECT_EQ(series[0].last[1], 20.0);

    const auto snap3 = session->Snapshot(kStartNs + 3 * kSecond);
    const Sample* s3 = FindSample(snap3, *ref);
    ASSERT_NE(s3, nullptr);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s3->raw), 20.0);
    EXPECT_EQ(s3->sample_ns, kStartNs + 2 * kSecond);

    const auto snap7 = session->Snapshot(kStartNs + 7 * kSecond);
    const Sample* s7 = FindSample(snap7, *ref);
    ASSERT_NE(s7, nullptr);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s7->raw), 40.0);
    EXPECT_EQ(s7->sample_ns, kStartNs + 4 * kSecond);
  }

  {
    const ScopedSession sess("skew_lag");
    {
      LogFixtureBuilder log(
          sess.file("obs.tlog"), "obs",
          {MakeReg<review_test::Shot>(2, "/lag/state", SourceKind::WATCHER)},
          kStartNs, 8192);
      dispatch_shot(log, kStartNs + 7 * kSecond, kStartNs + 12 * kSecond,
                    120.0);
      dispatch_shot(log, kStartNs + 9 * kSecond, kStartNs + 9 * kSecond, 90.0);
      log.Finish();
    }
    const auto session = Session::Open(sess.dir());
    ASSERT_EQ(session->files().size(), 1u);
    EXPECT_EQ(session->files()[0].max_lead_s, 0);
    EXPECT_EQ(session->files()[0].max_lag_s, 5);
    const auto ref = session->Find("lag/state/position_m");
    ASSERT_TRUE(ref.has_value());

    const auto series =
        session->ReadSeries(std::span{&*ref, 1}, kStartNs + 11 * kSecond,
                            kStartNs + 13 * kSecond, 2);
    ASSERT_EQ(series.size(), 1u);
    EXPECT_EQ(series[0].count[1], 1u);
    EXPECT_EQ(series[0].last[1], 120.0);

    const auto snap13 = session->Snapshot(kStartNs + 13 * kSecond);
    const Sample* s13 = FindSample(snap13, *ref);
    ASSERT_NE(s13, nullptr);
    EXPECT_EQ(ValueOf(session->channel(*ref).kind, s13->raw), 120.0);
    EXPECT_EQ(s13->sample_ns, kStartNs + 12 * kSecond);
  }
}

// Guards REQ-OPS-42 lazy overflow bitset for source ids >= 63: Checkpoint stays
// 24 B, logs with <= 63 sources allocate zero overflow memory, and source ids
// >= 63 (including across multiple 64-bit overflow words) are indexed
// independently without aliasing on bit 63.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, SourceIdsAtOrAbove63DoNotAlias) {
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

// Guards GET /review/<id>/manifest.json: serves manifest.json verbatim when
// present, 404 when absent, symlinked, or oversized (> kMaxManifestBytes), and
// 400 on path traversal.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, ManifestServesManifestJsonOr404WhenAbsentOrUnsafe) {
  Review review{Library(), kDefaultCacheBytes};
  const Response present = review.Get("/review/s1/manifest.json", "");
  ASSERT_EQ(present.status, 200) << present.body;
  EXPECT_EQ(present.content_type, "application/json");
  EXPECT_EQ(present.body, ReadTextFile(Library() + "/s1/manifest.json"));

  {
    const ScopedSession sess("no_manifest", /*with_fixture=*/true);
    fs::remove(sess.file("manifest.json"));
    const Response absent = review.Get("/review/no_manifest/manifest.json", "");
    EXPECT_EQ(absent.status, 404);
    EXPECT_EQ(absent.content_type, "text/plain; charset=utf-8");
  }

  {
    const ScopedTempDir outside_tmp;
    const fs::path outside =
        outside_tmp.write("outside_manifest.json", R"({"secret":true})");
    const ScopedSession sess("symlink_manifest", /*with_fixture=*/true);
    fs::remove(sess.file("manifest.json"));
    fs::create_symlink(outside, sess.file("manifest.json"));
    const Response sym =
        review.Get("/review/symlink_manifest/manifest.json", "");
    EXPECT_EQ(sym.status, 404);
    EXPECT_EQ(sym.content_type, "text/plain; charset=utf-8");
    EXPECT_EQ(sym.body.find("secret"), std::string::npos) << sym.body;
  }

  {
    const ScopedSession sess("huge_manifest", /*with_fixture=*/true);
    {
      std::ofstream out{sess.file("manifest.json"), std::ios::binary};
      out << "{\"pad\":\"";
      const std::string chunk(65536, 'a');
      for (std::size_t i = 0; i < 65; ++i) out << chunk;
      out << "\"}";
    }
    const Response huge = review.Get("/review/huge_manifest/manifest.json", "");
    EXPECT_EQ(huge.status, 404);
    EXPECT_EQ(huge.content_type, "text/plain; charset=utf-8");
  }

  EXPECT_EQ(review.Get("/review/../manifest.json", "").status, 400);
}

// Guards GET /review/<id>/sim/scene.json: serves sim_scene.json verbatim up to
// kMaxSimSceneBytes (256 KiB), 404 when absent/empty/symlinked, 413 when over
// limit, and 400 on path traversal.
// REQ-DEV-56, REQ-SAFE-35
TEST_F(ReviewTest, SimSceneServesSceneJsonOr404Or413) {
  Review review{Library(), kDefaultCacheBytes};

  {
    const Response absent = review.Get("/review/s1/sim/scene.json", "");
    EXPECT_EQ(absent.status, 404);
    EXPECT_EQ(absent.content_type, "text/plain; charset=utf-8");
  }

  {
    const ScopedSession sess("with_scene", /*with_fixture=*/true);
    const std::string scene =
        R"({"version":1,"field":{"length_m":12.0,"width_m":6.0,"geoms":[]}})";
    WriteTextFile(sess.file("sim_scene.json"), scene);
    const Response ok = review.Get("/review/with_scene/sim/scene.json", "");
    ASSERT_EQ(ok.status, 200) << ok.body;
    EXPECT_EQ(ok.content_type, "application/json; charset=utf-8");
    EXPECT_EQ(ok.body, scene);
  }

  {
    const ScopedSession sess("scene_cap", /*with_fixture=*/true);
    const std::string prefix = R"({"version":1,"pad":")";
    const std::string suffix = R"("})";
    const std::size_t pad = kMaxSimSceneBytes - prefix.size() - suffix.size();
    const std::string exact = prefix + std::string(pad, 'a') + suffix;
    ASSERT_EQ(exact.size(), kMaxSimSceneBytes);
    WriteTextFile(sess.file("sim_scene.json"), exact);
    const Response at_cap = review.Get("/review/scene_cap/sim/scene.json", "");
    ASSERT_EQ(at_cap.status, 200);
    EXPECT_EQ(at_cap.body, exact);

    const std::string over = prefix + std::string(pad + 1, 'a') + suffix;
    ASSERT_EQ(over.size(), kMaxSimSceneBytes + 1);
    WriteTextFile(sess.file("sim_scene.json"), over);
    const Response too_large =
        review.Get("/review/scene_cap/sim/scene.json", "");
    EXPECT_EQ(too_large.status, 413);
    EXPECT_EQ(too_large.content_type, "text/plain; charset=utf-8");
  }

  {
    const ScopedTempDir outside_tmp;
    const fs::path outside =
        outside_tmp.write("outside_scene.json", R"({"secret":true})");
    const ScopedSession sess("symlink_scene", /*with_fixture=*/true);
    fs::create_symlink(outside, sess.file("sim_scene.json"));
    const Response sym = review.Get("/review/symlink_scene/sim/scene.json", "");
    EXPECT_EQ(sym.status, 404);
    EXPECT_EQ(sym.content_type, "text/plain; charset=utf-8");
    EXPECT_EQ(sym.body.find("secret"), std::string::npos) << sym.body;
  }

  {
    const ScopedSession sess("empty_scene", /*with_fixture=*/true);
    WriteTextFile(sess.file("sim_scene.json"), "");
    const Response empty = review.Get("/review/empty_scene/sim/scene.json", "");
    EXPECT_EQ(empty.status, 404);
  }
  EXPECT_EQ(review.Get("/review/../sim/scene.json", "").status, 400);
}

// Guards REQ-OPS-41 version-7 compatibility: a session whose `.tlog` files
// carry FileHeader::version == 7 opens with no conversion and serves HTTP 200
// with identical decoded bounds, channels, timeline, snapshot and series as
// the version-8 session.
// REQ-OPS-41
TEST_F(ReviewTest, Version7LogsOpenAndDecodeIdenticallyToVersion8) {
  const ScopedSession sess("v7", /*with_fixture=*/true);
  std::size_t rewritten = 0;
  for (const auto& entry : fs::directory_iterator{sess.dir()}) {
    if (entry.path().extension() != ".tlog") continue;
    std::fstream file{entry.path(),
                      std::ios::in | std::ios::out | std::ios::binary};
    const std::uint32_t version = 7;
    static_assert(tlog::OLDEST_READABLE_VERSION == 7);
    file.seekp(offsetof(tlog::FileHeader, version));
    file.write(reinterpret_cast<const char*>(&version), sizeof version);
    ASSERT_TRUE(file) << entry.path();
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

// Reflection schema with `depth` levels of nested structs: t.D00 (root, depth
// 0) -> t.D01 (depth 1) -> ... -> t.D<depth> (depth `depth`, holding one bool
// field `leaf`). Object names are zero-padded so they stay sorted for
// FlatBuffers LookupByKey.
std::string NestedStructSchema(std::size_t depth) {
  flatbuffers::FlatBufferBuilder fbb;
  std::vector<flatbuffers::Offset<reflection::Object>> objects;
  objects.reserve(depth + 1);
  const auto obj_name = [](std::size_t i) {
    return std::string{"t.D"} + (i < 10 ? "0" : "") + std::to_string(i);
  };
  for (std::size_t i = 0; i <= depth; ++i) {
    std::vector<flatbuffers::Offset<reflection::Field>> fields;
    if (i < depth) {
      const auto child_type = reflection::CreateType(
          fbb, reflection::BaseType::Obj, reflection::BaseType::None,
          static_cast<std::int32_t>(i + 1), 0, 1);
      fields.push_back(
          reflection::CreateFieldDirect(fbb, "inner", child_type, 0, 0));
    } else {
      const auto bool_type =
          reflection::CreateType(fbb, reflection::BaseType::Bool,
                                 reflection::BaseType::None, -1, 0, 1);
      fields.push_back(
          reflection::CreateFieldDirect(fbb, "leaf", bool_type, 0, 0));
    }
    objects.push_back(reflection::CreateObjectDirect(
        fbb, obj_name(i).c_str(), &fields, /*is_struct=*/true, /*minalign=*/1,
        /*bytesize=*/1));
  }
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

// Guards REQ-OPS-42 schema and record payload caps through Review:
//   - nesting depth 17 is refused (no channels) while depth 16 is accepted;
//   - 2049 topic channels are refused (no channels) while 2048 are accepted;
//   - a record whose payload_bytes is message_bytes + 1 (even with a valid
//     CRC32) is rejected, failing that session (422).
// Throughout, the healthy sibling session `s1` still returns 200.
// REQ-OPS-42
TEST_F(ReviewTest, SchemaDepthChannelAndRecordPayloadCapsFailOnlyTheirSession) {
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

// Guards REQ-OPS-51 codec-rejection refusal when a session has no recorded
// protocol version or records this build's kProtocolVersion: a single
// codec-rejected `/hw/state` packet beside a decodable Driver Station packet
// refuses every hardware channel (no `hw/` channels in channels.json,
// `hardware_not_decoded` naming kProtocolVersion in bounds.json,
// `hardware_not_decoded: true` and `modes: []` in timeline.json, and one
// refusal line on stderr), while still serving non-hardware channels.
// REQ-OPS-51
TEST_F(ReviewTest, CodecRejectedHardwarePacketRefusesAllHardwareChannels) {
  const std::string build_ver =
      std::to_string(talos::protocol::kProtocolVersion);

  for (const bool with_matching_manifest : {false, true}) {
    const std::string id =
        with_matching_manifest ? "hw_reject_match" : "hw_reject_noversion";
    SCOPED_TRACE(id);
    const ScopedSession sess(id);
    if (with_matching_manifest) {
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
    const Response channels =
        review.Get("/review/" + id + "/channels.json", "");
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

    const Response bounds_resp =
        review.Get("/review/" + id + "/bounds.json", "");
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
}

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

// A reflection schema for a 1024-byte struct with one double field at offset 0.
std::string WideStructSchema(const std::string& struct_name) {
  flatbuffers::FlatBufferBuilder fbb;
  const auto double_type = reflection::CreateType(
      fbb, reflection::BaseType::Double, reflection::BaseType::None, -1, 0, 8);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "position_m", double_type, 0, 0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, struct_name.c_str(), &fields,
                                     /*is_struct=*/true, /*minalign=*/8,
                                     /*bytesize=*/1024)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

// REQ-OPS-42: opening and querying a multi-MiB `.tlog` streams through
// a fixed read window and never reads the file whole, so both the session's
// index and the process's RSS delta stay far below the file size on disk.
TEST_F(ReviewTest, MultiMiBLogStreamsWithoutReadingFileWhole) {
  const ScopedSession sess("multi_mib");
  constexpr std::size_t kPayloadBytes = 1024;
  constexpr std::uint64_t kRecords = 24'000;  // ~25.7 MiB on disk
  const std::string log_path = sess.file("wide.tlog");
  {
    LogFixtureBuilder log(
        log_path, "wide",
        {MakeCustomReg(2, "/wide/state", kPayloadBytes,
                       {"review_test.Wide", 991024,
                        WideStructSchema("review_test.Wide")})},
        kStartNs, 1u << 20, 4);
    std::array<std::byte, kPayloadBytes> payload;
    payload.fill(std::byte{0x5A});
    for (std::uint64_t i = 0; i < kRecords; ++i) {
      const double pos = static_cast<double>(i) * 0.25;
      std::memcpy(payload.data(), &pos, sizeof pos);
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

  ASSERT_EQ(session->log_seconds(), 24u);
  EXPECT_EQ(session->files()[0].checkpoints.capacity(), 24u);
  EXPECT_EQ(session->index_bytes(), session->log_seconds() * 24u);
  EXPECT_LT(session->index_bytes(), file_bytes / 1000u);
  if (rss_before > 0 && rss_after > rss_before) {
    EXPECT_LT(rss_after - rss_before, file_bytes / 4u)
        << "rss_before=" << rss_before << " rss_after=" << rss_after
        << " file_bytes=" << file_bytes;
  }
}

// Reflection schema for `/hw/status` carrying a `protocol_version_id` ushort.
std::string BridgeStatusProtocolSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto ushort_type = reflection::CreateType(
      fbb, reflection::BaseType::UShort, reflection::BaseType::None, -1, 0, 2);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "protocol_version_id", ushort_type, 0,
                                    0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "bridge.BridgeStatus", &fields,
                                     /*is_struct=*/true, /*minalign=*/2,
                                     /*bytesize=*/2)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

// Guards REQ-OPS-51: when a session's bridge `/hw/status` protocol_version_id
// disagrees with its manifest's hardware_protocol_version, studio_review prints
// one warning naming both versions and reads the session under the bridge's
// version (decoding hardware channels when the bridge matches this build even
// if the manifest disagrees, and refusing them when the bridge is foreign even
// if the manifest matches this build).
// REQ-OPS-51
TEST_F(ReviewTest, BridgeVsManifestProtocolDisagreementWarnsAndUsesBridge) {
  const std::uint16_t build = talos::protocol::kProtocolVersion;
  const std::uint16_t other = static_cast<std::uint16_t>(build - 1);
  const std::string status_bfbs = BridgeStatusProtocolSchema();

  struct Case {
    const char* id;
    std::uint16_t bridge_ver;
    std::uint16_t manifest_ver;
    bool expect_decoded;
  };
  for (const Case& c : {
           Case{"disagree_bridge_ok", build, other, true},
           Case{"disagree_bridge_foreign", other, build, false},
       }) {
    SCOPED_TRACE(c.id);
    const ScopedSession sess(c.id);
    WriteTextFile(sess.file("manifest.json"),
                  "{\n  \"session_id\": 1,\n  "
                  "\"hardware_protocol_version\": " +
                      std::to_string(c.manifest_ver) +
                      ",\n  \"nodes\": []\n}\n");
    {
      LogFixtureBuilder log(
          sess.file("hardware_node.tlog"), "hardware_node",
          {MakeCustomReg(2, "/hw/status", sizeof(std::uint16_t),
                         {"bridge.BridgeStatus", 77001, status_bfbs}),
           MakeReg<hw::Packet>(3, "/hw/state/driver_station")},
          kStartNs, 8192);
      log.Send(2, kStartNs, c.bridge_ver);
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

    const std::string bridge_str = std::to_string(c.bridge_ver);
    const std::string manifest_str = std::to_string(c.manifest_ver);
    EXPECT_NE(
        stderr_text.find("bridge recorded hardware protocol " + bridge_str),
        std::string::npos)
        << stderr_text;
    EXPECT_NE(stderr_text.find("its launcher " + manifest_str),
              std::string::npos)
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
      EXPECT_NE(reason.find(std::to_string(build)), std::string::npos)
          << reason;
    }
  }
}

// Guards REQ-OPS-42, REQ-SAFE-35: manifest.json config_path and TOML includes
// cannot escape the session directory or follow symlinks; IsSession and
// ReadEntry reject symlinked manifest.json and .tlog entries.
// REQ-OPS-42, REQ-SAFE-35
TEST_F(ReviewTest, RejectsSymlinksAndOutsideConfigPathsInSessionAndManifest) {
  const ScopedTempDir outside_tmp;
  const fs::path outside_toml = outside_tmp.write(
      "outside_robot.toml",
      "[studio]\npose_topic = \"/leaked/state\"\n\n[subsystems]\n");

  {
    const ScopedSession sess("pose_escape", /*with_fixture=*/true);
    fs::create_symlink(outside_toml, sess.file("link_out.toml"));
    WriteTextFile(sess.file("real_in.toml"),
                  "[studio]\npose_topic = \"/inside/state\"\n");
    fs::create_symlink(sess.file("real_in.toml"), sess.file("link_in.toml"));
    WriteTextFile(sess.file("inc_rel.toml"),
                  "include = \"../../outside_robot.toml\"\n");
    WriteTextFile(sess.file("inc_abs.toml"),
                  "include = \"" + outside_toml.string() + "\"\n");
    WriteTextFile(sess.file("inc_sym.toml"), "include = \"link_in.toml\"\n");

    const std::string base_manifest = ReadTextFile(sess.file("manifest.json"));
    for (const std::string& cfg : {
             outside_toml.string(),
             sess.dir() + "/../../outside_robot.toml",
             sess.file("link_out.toml"),
             sess.file("link_in.toml"),
             sess.file("inc_rel.toml"),
             sess.file("inc_abs.toml"),
             sess.file("inc_sym.toml"),
         }) {
      SCOPED_TRACE(cfg);
      std::string manifest = base_manifest;
      manifest.insert(1, "\n  \"config_path\": \"" + cfg + "\",");
      WriteTextFile(sess.file("manifest.json"), manifest);
      Review review{Library(), kDefaultCacheBytes};
      const Response resp = review.Get("/review/pose_escape/bounds.json", "");
      ASSERT_EQ(resp.status, 200) << resp.body;
      const json bounds = json::parse(resp.body);
      ASSERT_TRUE(bounds.contains("pose_topic")) << resp.body;
      EXPECT_TRUE(bounds["pose_topic"].is_null()) << cfg << ": " << bounds;
    }
  }

  {
    const fs::path outside_manifest = outside_tmp.write(
        "outside_sess_manifest.json",
        R"({"start_wall_ns": 123456789, "end_wall_ns": 223456789, "nodes": [{"name": "evil", "runs": [{"start_wall_ns": 123456789, "end_wall_ns": 223456789, "reason": "leaked"}]}]})");
    const fs::path outside_tlog =
        outside_tmp.write("outside_fake.tlog", "not a real log");

    const ScopedSession sym_m("sym_manifest_only");
    fs::create_symlink(outside_manifest, sym_m.file("manifest.json"));

    const ScopedSession sym_t("sym_tlog_only");
    fs::create_symlink(outside_tlog, sym_t.file("fake.tlog"));

    const ScopedSession real_sym("real_with_sym_manifest",
                                 /*with_fixture=*/true);
    fs::remove(real_sym.file("manifest.json"));
    fs::create_symlink(outside_manifest, real_sym.file("manifest.json"));

    Review review{Library(), kDefaultCacheBytes};
    const Response list_resp = review.Get("/review/sessions.json", "");
    ASSERT_EQ(list_resp.status, 200) << list_resp.body;
    bool found_real = false;
    for (const auto& entry : json::parse(list_resp.body)) {
      const std::string id = entry["id"];
      EXPECT_NE(id, "sym_manifest_only");
      EXPECT_NE(id, "sym_tlog_only");
      if (id == "real_with_sym_manifest") {
        found_real = true;
        EXPECT_EQ(entry["start_wall_ns"], "0");
        EXPECT_EQ(entry["end_wall_ns"], "0");
        for (const auto& f : entry["files"]) {
          EXPECT_NE(f["path"], "manifest.json");
        }
      }
    }
    EXPECT_TRUE(found_real);
    EXPECT_EQ(review.Get("/review/sym_manifest_only/bounds.json", "").status,
              404);
    EXPECT_EQ(review.Get("/review/sym_tlog_only/bounds.json", "").status, 404);

    const Response tl_resp =
        review.Get("/review/real_with_sym_manifest/timeline.json", "");
    ASSERT_EQ(tl_resp.status, 200) << tl_resp.body;
    EXPECT_TRUE(json::parse(tl_resp.body)["runs"].empty()) << tl_resp.body;
  }
}

// Guards REQ-OPS-42: undeclared source_ids >= 63 and declared unreviewed
// sources (e.g. raw talos.Bytes) never allocate overflow_source_ids or
// overflow_bits during Session::Open().
// REQ-OPS-42
TEST_F(ReviewTest, UndeclaredAndUnreviewedHighSourceIdsDoNotAllocateOverflow) {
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

// Guards REQ-OPS-41, REQ-OPS-42: LogFile's overflow bitset for source_id >= 63
// stays within its per-file source and byte caps even on a crafted log with
// >= 512 reviewed overflow sources across 2,000 checkpoints, falling back to
// Checkpoint::sources bit 63 past either cap so ReadSeries and Snapshot stay
// exact while keeping heap bounded.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, OverflowBitmapIsBoundedAndFallsBackToBit63) {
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

// Guards REQ-OPS-42 session-wide channel cap and Snapshot early stopping:
//   - a crafted multi-topic session exceeding the session-wide channel cap
//     fails with HTTP 422 while sibling sessions stay 200;
//   - Session::Snapshot stops seeking/decoding remaining topic files once
//     earlier topics in output order have already filled max_channels.
// REQ-OPS-42
TEST_F(ReviewTest, SessionChannelCapFailsOnlyThatSessionAndSnapshotStopsAtCap) {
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

// Guards REQ-OPS-41, REQ-OPS-42: declared.json and manifest.json validate the
// session id and directory without calling Open(), so manifest-only and
// foreign-format-version sessions still return 200 and requesting them never
// opens a session or evicts an LRU OpenSession.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, DeclaredAndManifestServeWithoutOpeningOrEvictingSessions) {
  const std::string manifest_body =
      R"({"session_id":42,"start_wall_ns":100,"end_wall_ns":200,"nodes":[]})";
  const std::string graph_body = R"({"nodes":[],"topics":[]})";
  const auto corrupt_tlogs = [](const std::string& dir) {
    for (const auto& entry : fs::directory_iterator(dir)) {
      if (entry.path().extension() != ".tlog") continue;
      std::fstream f{entry.path(),
                     std::ios::in | std::ios::out | std::ios::binary};
      const std::uint32_t bad_ver = 99;
      f.seekp(4);
      f.write(reinterpret_cast<const char*>(&bad_ver), sizeof bad_ver);
    }
  };

  const ScopedSession manifest_only("manifest_only");
  WriteTextFile(manifest_only.file("manifest.json"), manifest_body);
  WriteTextFile(manifest_only.file("graph.json"), graph_body);

  const ScopedSession foreign_fmt("foreign_fmt", /*with_fixture=*/true);
  WriteTextFile(foreign_fmt.file("manifest.json"), manifest_body);
  WriteTextFile(foreign_fmt.file("graph.json"), graph_body);
  corrupt_tlogs(foreign_fmt.dir());

  const ScopedSession not_a_session("not_a_session");
  WriteTextFile(not_a_session.file("graph.json"), graph_body);

  {
    Review review{Library(), kDefaultCacheBytes};
    for (const char* id : {"manifest_only", "foreign_fmt"}) {
      SCOPED_TRACE(id);
      const Response m =
          review.Get(std::string{"/review/"} + id + "/manifest.json", "");
      ASSERT_EQ(m.status, 200) << m.body;
      EXPECT_EQ(m.body, manifest_body);
      const Response d =
          review.Get(std::string{"/review/"} + id + "/declared.json", "");
      ASSERT_EQ(d.status, 200) << d.body;
      EXPECT_EQ(d.body, graph_body);
      EXPECT_EQ(review.open_sessions(), 0u);
      EXPECT_EQ(
          review.Get(std::string{"/review/"} + id + "/bounds.json", "").status,
          422);
    }
    EXPECT_EQ(review.Get("/review/not_a_session/declared.json", "").status,
              404);
    EXPECT_EQ(review.Get("/review/missing_id/manifest.json", "").status, 404);
    EXPECT_EQ(review.Get("/review/../declared.json", "").status, 400);
  }

  std::vector<ScopedSession> lru_sessions;
  lru_sessions.reserve(kMaxOpenSessions);
  for (std::size_t i = 0; i < kMaxOpenSessions; ++i) {
    lru_sessions.emplace_back("lru" + std::to_string(i), /*with_fixture=*/true);
  }
  {
    Review review{Library(), kDefaultCacheBytes};
    for (std::size_t i = 0; i < kMaxOpenSessions; ++i) {
      ASSERT_EQ(
          review.Get("/review/lru" + std::to_string(i) + "/bounds.json", "")
              .status,
          200);
    }
    ASSERT_EQ(review.open_sessions(), kMaxOpenSessions);
    corrupt_tlogs(lru_sessions[0].dir());

    EXPECT_EQ(review.Get("/review/s1/manifest.json", "").status, 200);
    EXPECT_EQ(review.Get("/review/s1/declared.json", "").status, 200);
    EXPECT_EQ(review.open_sessions(), kMaxOpenSessions);
    EXPECT_EQ(review.Get("/review/lru0/bounds.json", "").status, 200);
  }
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

// Guards REQ-OPS-42 session-wide channel metadata byte cap: a session within
// kMaxSessionChannels (9,000 <= 16,384) whose channel metadata exceeds
// kMaxSessionChannelBytes (8 MiB) fails with HTTP 422 while s1 stays 200.
// REQ-OPS-42
TEST_F(ReviewTest,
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

// Guards REQ-OPS-42 on ReadManifestRuns: oversized node names/reasons are
// truncated UTF-8-safely to kMaxRunStringBytes, runs are kept incrementally in
// a bounded max-heap of size kMaxTimelineRuns preserving the earliest runs,
// timeline.json stays <= 2 MiB, and runs_dropped saturates at UINT64_MAX.
// REQ-OPS-42
TEST_F(ReviewTest, ManifestRunsBoundMemoryTruncateStringsAndSaturateDropped) {
  const ScopedSession sess("manifest_runs_cap", /*with_fixture=*/true);
  std::string huge_name(kMaxRunStringBytes - 1, 'a');
  huge_name += "\xE2\x82\xAC";
  huge_name.append((std::size_t{1} << 20) - huge_name.size(), 'z');

  std::string long_reason(kMaxRunStringBytes - 2, 'r');
  long_reason += "\xE2\x82\xAC";
  long_reason.append(64, 'x');

  const std::int64_t base_wall = testing::kStartWallNs;
  {
    std::ofstream out{sess.file("manifest.json"), std::ios::binary};
    out << "{\n  \"session_id\": " << testing::kSessionId
        << ",\n  \"simulation\": true,\n  \"nodes\": [\n"
        << "    {\"name\": \"" << huge_name
        << "\", \"runs_dropped\": " << std::numeric_limits<std::int64_t>::max()
        << ", \"runs\": [\n";
    constexpr int kRunCount = 5000;
    for (int i = kRunCount - 1; i >= 0; --i) {
      if (i != kRunCount - 1) out << ",\n";
      const std::int64_t s = base_wall + std::int64_t{i + 10} * kMs;
      out << "{\"start_wall_ns\":" << s << ",\"end_wall_ns\":" << (s + kMs)
          << ",\"reason\":\"" << (i == 0 ? long_reason : "crash") << "\"}";
    }
    out << "\n    ]},\n"
        << "    {\"name\": \"early_node\", \"runs_dropped\": "
        << std::numeric_limits<std::int64_t>::max() << ", \"runs\": [\n"
        << "{\"start_wall_ns\":" << (base_wall + kMs)
        << ",\"end_wall_ns\":" << (base_wall + 2 * kMs)
        << ",\"reason\":\"stop\"}\n    ]}\n  ]\n}\n";
  }

  Review review{Library(), kDefaultCacheBytes};
  const Response resp =
      review.Get("/review/manifest_runs_cap/timeline.json", "");
  ASSERT_EQ(resp.status, 200) << resp.body;
  EXPECT_LE(resp.body.size(), std::size_t{2} << 20);
  const json tl = json::parse(resp.body);
  ASSERT_EQ(tl["runs"].size(), kMaxTimelineRuns);
  EXPECT_EQ(tl["runs_dropped"].get<std::uint64_t>(),
            std::numeric_limits<std::uint64_t>::max());
  EXPECT_EQ(tl["runs"][0]["node"], "early_node");
  const std::string trunc_node = tl["runs"][1]["node"];
  const std::string trunc_reason = tl["runs"][1]["reason"];
  EXPECT_EQ(trunc_node.size(), kMaxRunStringBytes - 1);
  EXPECT_EQ(trunc_node, std::string(kMaxRunStringBytes - 1, 'a'));
  EXPECT_EQ(trunc_reason.size(), kMaxRunStringBytes - 2);
  EXPECT_EQ(trunc_reason, std::string(kMaxRunStringBytes - 2, 'r'));
}

// Guards REQ-OPS-41, REQ-OPS-42, REQ-SAFE-35 session directory confinement:
//   (a) regular manifest.json + symlink .tlog -> 422 without leaking outside;
//   (b) regular manifest.json + FIFO .tlog -> 422 immediately without blocking;
//   (c) regular .tlog + symlink manifest.json (foreign protocol 999) -> 200
//       with hardware decoded;
//   (d) regular .tlog + symlink extra.tlog -> 200 without external topic;
//   (e) non-sim sessions with FIFO or symlink session_class -> sessions.json
//       returns 200 immediately with "class": "unknown".
// REQ-OPS-41, REQ-OPS-42, REQ-SAFE-35
TEST_F(ReviewTest,
       SessionConfinementRejectsSymlinkAndFifoLogsManifestAndClass) {
  const ScopedTempDir outside_tmp;
  const std::string outside_tlog = outside_tmp.file("leaked.tlog").string();
  {
    LogFixtureBuilder log(outside_tlog, "leaked",
                          {MakeReg<review_test::Shot>(1, "/leaked/state")},
                          kStartNs, 8192, 1, testing::kSessionId);
    log.Send(1, kStartNs,
             review_test::Shot{42.0, 1, review_test::Mode::IDLE, true, 1});
    log.Finish();
  }
  const fs::path outside_manifest = outside_tmp.write(
      "foreign_manifest.json",
      "{\n  \"session_id\": " + std::to_string(testing::kSessionId) +
          ",\n  \"hardware_protocol_version\": 999,\n  \"nodes\": []\n}\n");
  const fs::path outside_class =
      outside_tmp.write("outside_class", "match 0\n");

  const ScopedSession sym_tlog("confine_sym_tlog");
  WriteTextFile(sym_tlog.file("manifest.json"), "{\"nodes\":[]}\n");
  fs::create_symlink(outside_tlog, sym_tlog.file("leaked.tlog"));

  const ScopedSession fifo_tlog("confine_fifo_tlog");
  WriteTextFile(fifo_tlog.file("manifest.json"), "{\"nodes\":[]}\n");
  ASSERT_EQ(mkfifo(fifo_tlog.file("hang.tlog").c_str(), 0600), 0);

  const ScopedSession sym_manifest("confine_sym_manifest",
                                   /*with_fixture=*/true);
  fs::remove(sym_manifest.file("manifest.json"));
  fs::create_symlink(outside_manifest, sym_manifest.file("manifest.json"));

  const ScopedSession extra_tlog("confine_extra_tlog", /*with_fixture=*/true);
  fs::create_symlink(outside_tlog, extra_tlog.file("extra.tlog"));

  const std::string class_file{talos::launcher::kSessionClassFile};
  const ScopedSession fifo_class("confine_fifo_class");
  WriteTextFile(fifo_class.file("manifest.json"),
                "{\"session_id\":1,\"simulation\":false,\"nodes\":[]}\n");
  ASSERT_EQ(mkfifo(fifo_class.file(class_file).c_str(), 0600), 0);

  const ScopedSession sym_class("confine_sym_class");
  WriteTextFile(sym_class.file("manifest.json"),
                "{\"session_id\":2,\"simulation\":false,\"nodes\":[]}\n");
  fs::create_symlink(outside_class, sym_class.file(class_file));

  Review review{Library(), kDefaultCacheBytes};
  EXPECT_EQ(review.Get("/review/confine_sym_tlog/bounds.json", "").status, 422);
  EXPECT_EQ(review.Get("/review/confine_fifo_tlog/bounds.json", "").status,
            422);

  const Response sm_bounds =
      review.Get("/review/confine_sym_manifest/bounds.json", "");
  ASSERT_EQ(sm_bounds.status, 200) << sm_bounds.body;
  EXPECT_TRUE(json::parse(sm_bounds.body)["hardware_not_decoded"].is_null());
  const Response ex_ch =
      review.Get("/review/confine_extra_tlog/channels.json", "");
  ASSERT_EQ(ex_ch.status, 200) << ex_ch.body;
  const json ex_ch_json = json::parse(ex_ch.body);
  for (const auto& ch : ex_ch_json["channels"]) {
    const std::string name = ch["name"];
    EXPECT_FALSE(name.starts_with("leaked/")) << name;
  }

  const Response list_resp = review.Get("/review/sessions.json", "");
  ASSERT_EQ(list_resp.status, 200) << list_resp.body;
  bool saw_fifo_class = false;
  bool saw_sym_class = false;
  for (const auto& entry : json::parse(list_resp.body)) {
    if (entry["id"] == "confine_fifo_class") {
      saw_fifo_class = true;
      EXPECT_EQ(entry["class"], "unknown");
    } else if (entry["id"] == "confine_sym_class") {
      saw_sym_class = true;
      EXPECT_EQ(entry["class"], "unknown");
    }
  }
  EXPECT_TRUE(saw_fifo_class);
  EXPECT_TRUE(saw_sym_class);
}

// Guards REQ-OPS-41, REQ-OPS-42 canonical stream selection for Driver Station
// mode_streams: a non-canonical receiver flapping modes beside a canonical
// sender (and receiver-only lexicographic path tie-break across restarts)
// yields exact timeline.json modes and modes_dropped.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest, TimelineModesFollowCanonicalStreamAndSkipNonCanonical) {
  const auto write_ds_messages =
      [](const std::string& path, const std::string& proc,
         const std::vector<std::pair<std::int64_t, std::uint32_t>>& samples) {
        LogFixtureBuilder log(
            path, proc,
            {MakeReg<hw::Packet>(2, "/hw/state/driver_station",
                                 SourceKind::WATCHER)});
        for (const auto& [offset_ms, flags] : samples) {
          const std::int64_t t = kStartNs + offset_ms * kMs;
          log.Dispatch(2, t, t, EncodeDs(flags));
        }
        log.Finish();
      };

  {
    const ScopedSession sess("modes_canon_sender");
    write_ds_messages(
        sess.file("alpha.tlog"), "alpha",
        {{0, ds::kDsAttached | ds::kEnabled | ds::kAutonomous},
         {100, ds::kDsAttached | ds::kEnabled | ds::kTest},
         {200, ds::kDsAttached | ds::kEStop},
         {800, ds::kDsAttached | ds::kEnabled | ds::kAutonomous}});
    {
      LogFixtureBuilder log(
          sess.file("hardware_node.tlog"), "hardware_node",
          {MakeReg<hw::Packet>(2, "/hw/state/driver_station")});
      log.Send(2, kStartNs + 500 * kMs,
               EncodeDs(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
      log.Finish();
    }
    Review review{Library(), kDefaultCacheBytes};
    const Response resp =
        review.Get("/review/modes_canon_sender/timeline.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json tl = json::parse(resp.body);
    EXPECT_EQ(tl["modes_dropped"], 0);
    ASSERT_EQ(tl["modes"].size(), 1u);
    EXPECT_EQ(tl["modes"][0]["mode"], "teleop");
    EXPECT_EQ(tl["modes"][0]["start_ns"], std::to_string(kStartNs + 500 * kMs));
  }

  {
    const ScopedSession sess("modes_canon_receiver");
    write_ds_messages(sess.file("beta.tlog"), "beta",
                      {{0, ds::kDsAttached | ds::kEStop},
                       {400, ds::kDsAttached | ds::kEnabled | ds::kTest}});
    write_ds_messages(
        sess.file("alpha.tlog"), "alpha",
        {{200, ds::kDsAttached | ds::kEnabled | ds::kAutonomous}});
    write_ds_messages(sess.file("alpha.restart1.tlog"), "alpha",
                      {{800, ds::kDsAttached | ds::kEnabled | ds::kTeleop}});
    Review review{Library(), kDefaultCacheBytes};
    const Response resp =
        review.Get("/review/modes_canon_receiver/timeline.json", "");
    ASSERT_EQ(resp.status, 200) << resp.body;
    const json tl = json::parse(resp.body);
    EXPECT_EQ(tl["modes_dropped"], 0);
    ASSERT_EQ(tl["modes"].size(), 2u);
    EXPECT_EQ(tl["modes"][0]["mode"], "auto");
    EXPECT_EQ(tl["modes"][1]["mode"], "teleop");
  }
}

// Guards REQ-OPS-42 overflow_bits geometric growth, post-merge compaction, and
// the kMaxSessionOverflowBytes (8 MiB) session-wide ceiling (-> HTTP 422 while
// sibling s1 stays 200).
// REQ-OPS-42
TEST_F(ReviewTest, OverflowBitmapGeometricGrowthCompactionAndSessionCap) {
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

// Guards REQ-OPS-41, REQ-OPS-42 timestamp edge cases:
//   - Session::Snapshot returns a record published at INT64_MIN;
//   - Session::Snapshot breaks equal publish_ns ties across two files in favor
//     of the later file (matching ReadSeries);
//   - Extreme FileHeader timestamps (INT64_MAX, -1000) and manifest.json
//     UINT64_MAX fields clamp without signed overflow UB or negative wrap.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewTest,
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
