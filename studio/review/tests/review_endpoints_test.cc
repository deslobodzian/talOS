#include <gtest/gtest.h>
#include <sys/stat.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "review_test/review_alert_descriptor.h"
#include "review_test/review_alert_generated.h"
#include "review_test/review_message_descriptor.h"
#include "review_test/review_message_generated.h"
#include "studio/http/loopback.h"
#include "studio/review/review.h"
#include "studio/review/testdata/fixture.h"
#include "studio/review/tests/review_test_support.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/hardware/packet.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"

namespace studio::review {
namespace {

namespace ds = talos::driver_station;
namespace fs = std::filesystem;
namespace hw = talos::hardware;
using nlohmann::json;
using talos::event::SourceKind;
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;
using test_support::EncodeDs;
using test_support::kDefaultCacheBytes;
using test_support::kMs;
using test_support::kSecond;
using test_support::LogFixtureBuilder;
using test_support::MakeCustomReg;
using test_support::MakeReg;
using test_support::MultiAlertSchema;
using test_support::PatchManifest;
using test_support::ReviewFixture;
using test_support::SendMultiAlert;
using testing::kStartNs;

class ReviewEndpointsTest : public ReviewFixture {};

struct HostCase {
  const char* name;
  std::string_view host;
  std::uint16_t port;
  bool allowed;
};

class HostCheckTest : public ::testing::TestWithParam<HostCase> {};

// Guards the Host check on port 80, where a browser omits the default port
// from Host: a bare loopback name is this server only there.
// REQ-OPS-41
TEST_P(HostCheckTest, BareLoopbackNameIsThisServerOnlyOnPort80) {
  const HostCase& row = GetParam();
  SCOPED_TRACE(std::string{row.host} + " on " + std::to_string(row.port));
  EXPECT_EQ(http::AllowedHost(row.host, row.port), row.allowed);
}

INSTANTIATE_TEST_SUITE_P(
    HostCases, HostCheckTest,
    ::testing::Values(HostCase{"LoopbackExplicitPort", "127.0.0.1:5805", 5805,
                               true},
                      HostCase{"BareLoopbackNon80", "127.0.0.1", 5805, false},
                      HostCase{"BareIpv4Port80", "127.0.0.1", 80, true},
                      HostCase{"BareLocalhostPort80", "localhost", 80, true},
                      HostCase{"BareIpv6Port80", "[::1]", 80, true},
                      HostCase{"ExplicitPort80", "127.0.0.1:80", 80, true},
                      HostCase{"ForeignHostPort80", "evil.example", 80, false},
                      HostCase{"WrongPort81On80", "127.0.0.1:81", 80, false}),
    [](const ::testing::TestParamInfo<HostCase>& info) {
      return info.param.name;
    });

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

// Guards that a request names only a session directory inside the library:
// a parent, a hidden or encoded name, and a symlink out of the library are
// refused, never opened.
// REQ-OPS-41
TEST_F(ReviewEndpointsTest, SessionIdOutsideTheLibraryIsRefused) {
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

// Guards that a reviewed session's dictionary names each alert channel's
// level exactly as the live bridge's /channels.json does ("alert" after
// "labels", `studio::AlertLevelName`): a `status` topic's
// `alert_error_<name>` bool is "error", every other channel "none", so the
// page that lists alerts reads a recorded session like a live one.
// REQ-OPS-37
TEST_F(ReviewEndpointsTest, ChannelsCarryEachAlertLevelAsTheBridgeDoes) {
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

// Guards that listing sessions reads no event log (README "Reviewing a
// session": no log file is read whole): a non-simulation session's class is
// the launcher's session_class when current, else "unknown", even when its
// logs would answer. Reading the logs (RecordedMatch) lists the fixture,
// which has no FMS-attached packet, as "other" without a cache.
// REQ-OPS-42
TEST_F(ReviewEndpointsTest, ListingClassifiesFromTheLauncherCacheOnly) {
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

// Guards timeline.json mode transitions (all 5 modes + FMS flag) and
// REQ-OPS-51: when hardware_not_decoded is true, modes is empty so consumers
// never misread undecoded hardware packets as "disabled".
// REQ-OPS-41, REQ-OPS-51
TEST_F(ReviewEndpointsTest, TimelineModesAndHardwareNotDecoded) {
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
TEST_F(ReviewEndpointsTest, TimelineAlertsCoverClearedAndActiveToEnd) {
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
TEST_F(ReviewEndpointsTest,
       TimelineRunsMapFromManifestAndHandleUnfinishedRuns) {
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
TEST_F(ReviewEndpointsTest, TimelineCapsFlappingModesAndAlerts) {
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

// Guards the per-channel alert cap on a multi-alert status topic: a peer
// alert flapping past kMaxTimelineAlerts cannot starve an earlier long-lived
// alert that closes after the flaps or stays active until session end, and
// alerts_dropped counts every dropped interval across per-channel and global
// truncation.
// REQ-OPS-37, REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewEndpointsTest,
       TimelineAlertCapPreservesEarlyAlertDespiteFlappingPeer) {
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
TEST_F(ReviewEndpointsTest, DeclaredServesGraphJsonOr404WhenAbsent) {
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
TEST_F(ReviewEndpointsTest, DeclaredRefusesSymlinkOutsideLibrary) {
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
TEST_F(ReviewEndpointsTest,
       TimelineAlertsFollowCanonicalStreamAndSkipNonCanonical) {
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

// Guards the end_ns == bounds.end_ns alert ambiguity: an alert that genuinely
// clears on the exact final timestamp reports active_at_end == false, while one
// still active at session end reports active_at_end == true (both share the
// same end_ns == bounds.end_ns).
// REQ-OPS-37, REQ-OPS-41
TEST_F(ReviewEndpointsTest,
       TimelineAlertsDistinguishClearedAtEndFromActiveAtEnd) {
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
TEST_F(ReviewEndpointsTest, BoundsExposeConfiguredStudioPoseTopic) {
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
TEST_F(ReviewEndpointsTest,
       BoundedConfigReadRefusesOversizedAndNonRegularConfigPath) {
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

// Guards GET /review/<id>/manifest.json: serves manifest.json verbatim when
// present, 404 when absent, symlinked, or oversized (> kMaxManifestBytes), and
// 400 on path traversal.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewEndpointsTest, ManifestServesManifestJsonOr404WhenAbsentOrUnsafe) {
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
TEST_F(ReviewEndpointsTest, SimSceneServesSceneJsonOr404Or413) {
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

// Guards REQ-OPS-42, REQ-SAFE-35: manifest.json config_path and TOML includes
// cannot escape the session directory or follow symlinks; IsSession and
// ReadEntry reject symlinked manifest.json and .tlog entries.
// REQ-OPS-42, REQ-SAFE-35
TEST_F(ReviewEndpointsTest,
       RejectsSymlinksAndOutsideConfigPathsInSessionAndManifest) {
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

// Guards REQ-OPS-41, REQ-OPS-42: declared.json and manifest.json validate the
// session id and directory without calling Open(), so manifest-only and
// foreign-format-version sessions still return 200 and requesting them never
// opens a session or evicts an LRU OpenSession.
// REQ-OPS-41, REQ-OPS-42
TEST_F(ReviewEndpointsTest,
       DeclaredAndManifestServeWithoutOpeningOrEvictingSessions) {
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

// Guards REQ-OPS-42 on ReadManifestRuns: oversized node names/reasons are
// truncated UTF-8-safely to kMaxRunStringBytes, runs are kept incrementally in
// a bounded max-heap of size kMaxTimelineRuns preserving the earliest runs,
// timeline.json stays <= 2 MiB, and runs_dropped saturates at UINT64_MAX.
// REQ-OPS-42
TEST_F(ReviewEndpointsTest,
       ManifestRunsBoundMemoryTruncateStringsAndSaturateDropped) {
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
TEST_F(ReviewEndpointsTest,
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
TEST_F(ReviewEndpointsTest,
       TimelineModesFollowCanonicalStreamAndSkipNonCanonical) {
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

}  // namespace
}  // namespace studio::review
