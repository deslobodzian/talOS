#include "studio/bridge/drive.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/registry.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/wire.h"

namespace studio {
namespace {

using talos::telemetry::ChannelDef;
using talos::telemetry::PageHeader;
using talos::telemetry::RawFromDouble;

constexpr std::uint64_t kStream = 77;
constexpr std::uint32_t kDictionaryId = 4242;
constexpr std::int64_t kMs = 1'000'000;

// Channel 0 is named by the layout, 4 and 5 are hardware link/protocol alerts,
// the rest neither.
std::vector<ChannelDef> Dictionary() {
  return {
      {"drive/velocity", "m/s", {}, Talos::Telemetry::ChannelKind_Double},
      {"intake/inhibit", "", {}, Talos::Telemetry::ChannelKind_UInt},
      {"pose/valid", "", {}, Talos::Telemetry::ChannelKind_Bool},
      {"hw/status/clock_boot_id", "", {}, Talos::Telemetry::ChannelKind_UInt},
      {"hw/status/alert_error_link_lost",
       "",
       {},
       Talos::Telemetry::ChannelKind_Bool,
       Talos::Telemetry::AlertLevel_Error},
      {"hw/status/alert_error_protocol_mismatch",
       "",
       {},
       Talos::Telemetry::ChannelKind_Bool,
       Talos::Telemetry::AlertLevel_Error},
  };
}

void Ingest(TelemetryState& state, const std::vector<std::string>& pages) {
  for (const std::string& page : pages) {
    ASSERT_TRUE(IngestTelemetry(state, page, 0));
  }
}

TelemetryState WithDictionary() {
  TelemetryState state;
  const auto dictionary = Dictionary();
  std::vector<std::string> pages;
  flatbuffers::FlatBufferBuilder builder;
  talos::telemetry::EncodeDictionaryPages(
      builder,
      PageHeader{kStream, 0, 1, kDictionaryId,
                 static_cast<std::uint32_t>(dictionary.size())},
      dictionary, [&](std::span<const std::uint8_t> page) {
        pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                           page.size());
      });
  Ingest(state, pages);
  return state;
}

// A keyframe tick: velocity `velocity`, inhibit `inhibit`, the rest fixed.
void Tick(TelemetryState& state, std::uint64_t sequence, double velocity,
          std::uint64_t inhibit = 0) {
  std::vector<std::string> pages;
  flatbuffers::FlatBufferBuilder builder;
  const Talos::Telemetry::Pose chassis{1, 2, 0, 0, 0, 0.5};
  const std::vector<std::uint32_t> channels{0, 1, 2, 3, 4, 5};
  const std::vector<std::uint64_t> values{
      RawFromDouble(velocity), inhibit, 1, 9, 0, 0};
  ASSERT_TRUE(talos::telemetry::EncodeValuePages(
      builder, PageHeader{kStream, sequence, 1000 + sequence, kDictionaryId, 6},
      chassis, true, channels, values, {},
      [&](std::span<const std::uint8_t> page,
          const talos::telemetry::PageSpan&) {
        pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                           page.size());
      }));
  Ingest(state, pages);
}

// What one drive client received.
struct Received {
  std::size_t dictionary_pages{0};
  std::vector<const Talos::Telemetry::Frame*> value_pages;
  std::deque<std::string> bytes;  // the frames' storage, never moved
  std::vector<std::string> texts;
  std::vector<std::int64_t> value_times;

  // Channels any value page carried or named absent.
  std::set<std::uint32_t> channels() const {
    std::set<std::uint32_t> seen;
    for (const auto* frame : value_pages) {
      if (frame->channels() != nullptr) {
        seen.insert(frame->channels()->begin(), frame->channels()->end());
      }
      if (frame->absent() != nullptr) {
        seen.insert(frame->absent()->begin(), frame->absent()->end());
      }
    }
    return seen;
  }
};

// Pumps `feed` with an unlimited budget, recording what it sends.
void Pump(DriveFeed& feed, const TelemetryState& state,
          const std::vector<std::uint8_t>& mask, std::int64_t now,
          Received& received, std::string_view summary = {}) {
  feed.Pump(
      summary, state, mask, now, [](std::size_t) { return true; },
      [&](std::string_view text) {
        received.texts.emplace_back(text);
        return true;
      },
      [&](std::string_view page) {
        received.bytes.emplace_back(page);
        const auto* frame = Talos::Telemetry::GetSizePrefixedFrame(
            received.bytes.back().data());
        if (frame->dictionary() != nullptr) {
          ++received.dictionary_pages;
        } else {
          received.value_pages.push_back(frame);
          received.value_times.push_back(now);
        }
        return true;
      });
}

// REQ-OPS-35
// A drive client gets the whole dictionary, so indices mean what they mean
// to Studio, but only its layout's channels, plus every alert channel when
// the layout has an `alerts` widget. A change to any other channel sends it
// nothing.
TEST(DriveFeed, SendsTheDictionaryThenOnlyItsMask) {
  struct Case {
    bool alerts;
    std::set<std::uint32_t> expected;
  };
  for (const Case& c : {Case{false, {0}}, Case{true, {0, 4, 5}}}) {
    SCOPED_TRACE(c.alerts ? "with an alerts widget" : "without");
    TelemetryState state = WithDictionary();
    Tick(state, 1, 0.5);
    DriveMask mask({{"drive/velocity", "not/in/dictionary"}, c.alerts});
    DriveFeed feed;
    feed.Configure(20);
    Received received;
    Pump(feed, state, mask.For(state), 0, received);
    EXPECT_EQ(received.dictionary_pages, state.dictionary_pages.size());
    ASSERT_EQ(received.value_pages.size(), 1u);
    EXPECT_TRUE(received.value_pages[0]->keyframe());
    EXPECT_EQ(received.channels(), c.expected);

    // Only unmasked channels change: past the update interval and before
    // the heartbeat, nothing goes.
    Tick(state, 2, 0.5, 1);
    Pump(feed, state, mask.For(state), 60 * kMs, received);
    EXPECT_EQ(received.value_pages.size(), 1u);
    // A masked channel changes: one update, carrying only it.
    Tick(state, 3, 0.75, 1);
    Pump(feed, state, mask.For(state), 70 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 2u);
    const auto* update = received.value_pages[1];
    ASSERT_NE(update->channels(), nullptr);
    ASSERT_EQ(update->channels()->size(), 1u);
    EXPECT_EQ(update->channels()->Get(0), 0u);
    EXPECT_EQ(received.channels(), c.expected);
    EXPECT_TRUE(feed.telemetry().current(state, &mask.For(state)));
  }
}

// REQ-OPS-35
// The RoboRIO link and protocol-mismatch alert channels reach a drive client
// whatever the layout's widgets, so the page can name a protocol mismatch or a
// lost link: a layout with no `alerts` widget gets both beside its own channel,
// and one with an `alerts` widget gets the same channels.
TEST(DriveFeed, CarriesTheRoboRioLinkChannelWithoutAnAlertsWidget) {
  const std::string number =
      "[[widgets]]\nkind = \"number\"\nat = [0, 0, 1, 1]\n"
      "channel = \"drive/velocity\"\n";
  for (const bool alerts_widget : {false, true}) {
    SCOPED_TRACE(alerts_widget ? "with an alerts widget" : "without");
    const auto layout = talos::telemetry::ParseDashboardLayoutString(
        number + (alerts_widget
                      ? "[[widgets]]\nkind = \"alerts\"\nat = [1, 0, 1, 1]\n"
                      : ""),
        "dashboard.toml");
    TelemetryState state = WithDictionary();
    DriveMask mask(talos::telemetry::DriveFeedChannels(layout));
    DriveFeed feed;
    feed.Configure(layout.update_hz);
    Received received;
    Tick(state, 1, 0.5);
    Pump(feed, state, mask.For(state), 0, received);
    EXPECT_EQ(received.channels(), (std::set<std::uint32_t>{0, 4, 5}));
  }
}

// REQ-OPS-35
// With a change every 10 ms, a 20 Hz layout's client gets an update every
// 50 ms and no more, and the last change still reaches it, at the instant
// the update interval ends (NextDueNs, which wakes the bridge).
TEST(DriveFeed, AtMostUpdateHzUpdatesASecondAndTheLastChangeArrives) {
  constexpr std::uint32_t kUpdateHz = 20;
  constexpr std::int64_t kIntervalNs = 1'000'000'000 / kUpdateHz;
  TelemetryState state = WithDictionary();
  DriveMask mask({{"drive/velocity"}, false});
  DriveFeed feed;
  feed.Configure(kUpdateHz);
  Received received;
  std::uint64_t sequence = 0;
  std::int64_t now = 0;
  for (; now < 1'000'000'000; now += 10 * kMs) {
    ++sequence;
    Tick(state, sequence, static_cast<double>(sequence));
    Pump(feed, state, mask.For(state), now, received);
  }
  ASSERT_EQ(received.value_times.size(), kUpdateHz)
      << "updates in one second at " << kUpdateHz << " Hz";
  for (std::size_t i = 1; i < received.value_times.size(); ++i) {
    EXPECT_GE(received.value_times[i] - received.value_times[i - 1],
              kIntervalNs)
        << "update " << i;
  }
  // The producer stops; the last change waits for the interval only.
  const std::int64_t due = feed.NextDueNs();
  EXPECT_EQ(due, received.value_times.back() + kIntervalNs);
  Pump(feed, state, mask.For(state), due - 1, received);
  EXPECT_FALSE(feed.telemetry().current(state, &mask.For(state)));
  Pump(feed, state, mask.For(state), due, received);
  EXPECT_TRUE(feed.telemetry().current(state, &mask.For(state)));
}

// REQ-OPS-36
// A layout slower than the heartbeat (2 Hz) still hears from the stream
// every 100 ms while a change waits, so the page never takes a held update
// for a dead link; each such heartbeat carries the tick the client holds,
// never the newer one whose values it has not been sent.
TEST(DriveFeed, HeldChangesStillHeartbeatTheTickTheClientHolds) {
  TelemetryState state = WithDictionary();
  DriveMask mask({{"drive/velocity"}, false});
  DriveFeed feed;
  feed.Configure(2);
  Received received;
  std::uint64_t sequence = 0;
  for (std::int64_t now = 0; now < 1'000'000'000; now += 10 * kMs) {
    ++sequence;
    Tick(state, sequence, static_cast<double>(sequence));
    Pump(feed, state, mask.For(state), now, received);
    // The bridge also wakes at the feed's own due instants.
    for (std::int64_t due = feed.NextDueNs(); due < now + 10 * kMs;
         due = feed.NextDueNs()) {
      Pump(feed, state, mask.For(state), due, received);
    }
  }
  ASSERT_GE(received.value_times.size(), 2u);
  std::uint64_t held = 0;
  double held_velocity = 0;
  for (std::size_t i = 0; i < received.value_pages.size(); ++i) {
    SCOPED_TRACE("page " + std::to_string(i));
    const auto* page = received.value_pages[i];
    if (i > 0) {
      EXPECT_LE(received.value_times[i] - received.value_times[i - 1],
                ClientFeed::kHeartbeatNs);
    }
    if (page->channels() != nullptr) {
      held = page->sequence_id();
      held_velocity = talos::telemetry::DoubleFromRaw(page->values()->Get(0));
    } else {
      EXPECT_EQ(page->sequence_id(), held);
    }
    // A tick's velocity is its sequence: what the client shows is the tick
    // it is stamped with.
    EXPECT_EQ(held_velocity, static_cast<double>(held));
  }
}

// REQ-OPS-36
// Before any telemetry tick (the telemetry node is down or not started) a
// drive client still hears from the bridge every 100 ms, so the page tells
// "telemetry stale" from "dashboard to bridge"; once it holds a tick, the
// telemetry heartbeat takes over and the text heartbeat stops.
TEST(DriveFeed, WithoutTelemetryTheBridgeStillHeartbeats) {
  TelemetryState state;  // nothing published yet
  DriveMask mask({{"drive/velocity"}, false});
  DriveFeed feed;
  feed.Configure(20);
  Received received;
  const auto heartbeats = [&] {
    return std::count(received.texts.begin(), received.texts.end(),
                      DriveFeed::kHeartbeat);
  };
  Pump(feed, state, mask.For(state), 0, received);
  EXPECT_EQ(heartbeats(), 1);
  EXPECT_EQ(feed.NextDueNs(), ClientFeed::kHeartbeatNs);
  Pump(feed, state, mask.For(state), ClientFeed::kHeartbeatNs - 1, received);
  EXPECT_EQ(heartbeats(), 1);
  Pump(feed, state, mask.For(state), ClientFeed::kHeartbeatNs, received);
  EXPECT_EQ(heartbeats(), 2);

  state = WithDictionary();
  Tick(state, 1, 0.5);
  Pump(feed, state, mask.For(state), 150 * kMs, received);
  ASSERT_EQ(received.value_pages.size(), 1u);
  for (std::int64_t now = 160 * kMs; now < 1'000'000'000; now += 10 * kMs) {
    Pump(feed, state, mask.For(state), now, received);
  }
  EXPECT_EQ(heartbeats(), 2);
  EXPECT_GE(received.value_pages.size(), 8u) << "telemetry heartbeats";
}

// REQ-OPS-35
// The summary goes when it changes, at most every 500 ms, and never past
// 4,096 B; each bound at its edge.
TEST(DriveSummaryFeed, OnChangeAtMostEveryIntervalAndNeverPastTheCap) {
  DriveSummaryFeed feed;
  std::vector<std::pair<std::int64_t, std::string>> sent;
  const auto pump = [&](std::string_view summary, std::int64_t now) {
    feed.Pump(
        summary, now, [](std::size_t) { return true; },
        [&](std::string_view text) {
          sent.emplace_back(now, text);
          return true;
        });
  };
  const std::string a(100, 'a');
  const std::string b(DriveSummaryFeed::kMaxBytes, 'b');
  const std::string too_large(DriveSummaryFeed::kMaxBytes + 1, 'c');
  pump(a, 0);
  pump(a, 50 * kMs);  // unchanged: not resent
  ASSERT_EQ(sent.size(), 1u);
  pump(b, 100 * kMs);
  EXPECT_EQ(feed.NextDueNs(), DriveSummaryFeed::kIntervalNs);
  pump(b, DriveSummaryFeed::kIntervalNs - 1);
  ASSERT_EQ(sent.size(), 1u) << "a change inside the interval went";
  pump(b, DriveSummaryFeed::kIntervalNs);
  ASSERT_EQ(sent.size(), 2u) << "the change did not go at the interval";
  EXPECT_EQ(sent[1].second.size(), DriveSummaryFeed::kMaxBytes);
  pump(too_large, 10'000'000'000);
  EXPECT_EQ(sent.size(), 2u) << "a summary past the cap was sent";
  EXPECT_EQ(feed.NextDueNs(), kNeverNs);
}

// REQ-OPS-35
// DriveSummaryJson keeps every node up to exactly 4,096 B; one byte more and
// the last node is left out and counted, and the message still fits.
TEST(DriveSummary, CapKeepsWholeNodesAndCountsTheRest) {
  DriveSummary summary;
  summary.supervised = true;
  summary.nodes.reserve(36);
  for (int i = 0; i < 36; ++i) {
    DriveSummaryNode node;
    node.name = "subsystem_" + std::to_string(i);
    node.alive = i % 2 == 0;
    node.restarts = static_cast<std::uint64_t>(i);
    node.drives = "teleop";
    summary.nodes.push_back(node);
  }
  const std::size_t base = DriveSummaryJson(summary, SIZE_MAX).size();
  ASSERT_LT(base, talos::telemetry_wire::kDriveSummaryMaxBytes);
  // The session pads the message to exactly the cap.
  summary.session.assign(talos::telemetry_wire::kDriveSummaryMaxBytes - base,
                         '7');
  std::string json = DriveSummaryJson(summary);
  EXPECT_EQ(json.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  EXPECT_TRUE(json.ends_with("],\"omitted\":0}")) << json;
  EXPECT_NE(json.find("\"subsystem_35\""), std::string::npos);

  summary.session += '7';
  json = DriveSummaryJson(summary);
  EXPECT_LE(json.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  EXPECT_TRUE(json.ends_with("],\"omitted\":1}")) << json;
  EXPECT_EQ(json.find("\"subsystem_35\""), std::string::npos);
  EXPECT_NE(json.find("\"subsystem_34\""), std::string::npos);
}

// REQ-OPS-35
// The summary says what the `subsystems` widget shows and channels cannot:
// each member the launcher supervises, in its manifest's order (the sim
// gateway and the Studio bridge included, with `studio_bridge` non-critical so
// its restarts show on /drive), alive from the registry (a dead node raises no
// alert), its lane from its Target's selection, restarts and quarantine from
// the manifest, critical from the config by name. Without a manifest the
// config's roster is listed and it says so instead of reporting zero
// restarts as a fact.
TEST(DriveSummary, BuildsFromManifestRosterRegistryAndConfig) {
  const std::vector<DriveRosterEntry> config{{"hardware_node", true},
                                             {"drivetrain", true},
                                             {"intake", false},
                                             {"shooter", true}};
  std::vector<talos::introspect::NodeSnapshot> registry(4);
  registry[0].name = "hardware_node";
  registry[0].alive = true;
  registry[0].session_id = 41;
  registry[1].name = "drivetrain";
  registry[1].alive = true;
  registry[1].selections.push_back({{"teleop", "auto"}, 2, 1});
  registry[2].name = "intake";  // its row outlived it
  registry[2].alive = false;
  registry[2].selections.push_back({{"teleop"}, 1, 0});
  registry[3].name = "studio_bridge";
  registry[3].alive = true;
  // As the launcher writes it with the simulation's gateway and Studio.
  const std::string manifest =
      R"({"session_id": 42, "nodes": [)"
      R"({"name": "hardware_node", "restart_count": 0, "quarantined": false},)"
      R"({"name": "drivetrain", "restart_count": 2, "quarantined": false},)"
      R"({"name": "intake", "restart_count": 5, "quarantined": true},)"
      R"({"name": "shooter", "restart_count": 0, "quarantined": false},)"
      R"({"name": "sim_gateway", "restart_count": 2, "quarantined": false},)"
      R"({"name": "studio_bridge", "restart_count": 3, "quarantined": false}]})";

  const DriveSummary summary = BuildDriveSummary(config, &registry, manifest);
  EXPECT_EQ(summary.session, "42");
  EXPECT_TRUE(summary.supervised);
  std::vector<std::string> names;
  names.reserve(summary.nodes.size());
  for (const auto& node : summary.nodes) names.push_back(node.name);
  ASSERT_EQ(names, (std::vector<std::string>{"hardware_node", "drivetrain",
                                             "intake", "shooter", "sim_gateway",
                                             "studio_bridge"}));
  const auto& hardware = summary.nodes[0];
  EXPECT_TRUE(hardware.alive);
  EXPECT_FALSE(hardware.drives.has_value());
  const auto& drivetrain = summary.nodes[1];
  EXPECT_TRUE(drivetrain.alive);
  EXPECT_EQ(drivetrain.drives, "auto");
  EXPECT_EQ(drivetrain.restarts, 2u);
  const auto& intake = summary.nodes[2];
  EXPECT_FALSE(intake.alive);
  EXPECT_FALSE(intake.critical);
  EXPECT_FALSE(intake.drives.has_value()) << "a dead node drives nothing";
  EXPECT_EQ(intake.restarts, 5u);
  EXPECT_TRUE(intake.quarantined);
  EXPECT_FALSE(summary.nodes[3].alive) << "never registered";
  const auto& gateway = summary.nodes[4];
  EXPECT_EQ(gateway.restarts, 2u);
  EXPECT_TRUE(gateway.critical) << "a member the config does not list";
  const auto& bridge = summary.nodes[5];
  EXPECT_TRUE(bridge.alive);
  EXPECT_FALSE(bridge.critical) << "studio_bridge is non-critical";
  EXPECT_EQ(bridge.restarts, 3u);
  EXPECT_FALSE(bridge.quarantined);

  const DriveSummary unsupervised =
      BuildDriveSummary(config, &registry, "{not json");
  EXPECT_FALSE(unsupervised.supervised);
  EXPECT_EQ(unsupervised.session, "41");
  ASSERT_EQ(unsupervised.nodes.size(), config.size());
  EXPECT_EQ(unsupervised.nodes[2].name, "intake");
  EXPECT_FALSE(unsupervised.nodes[2].critical);
  EXPECT_EQ(unsupervised.nodes[2].restarts, 0u);
}

// REQ-OPS-35
// Integration of BuildDriveSummary and DriveSummaryJson against a full
// launcher-shaped manifest.json (every key the launcher writes, including
// hardware_node, subsystems, sim_gateway and studio_bridge): the JSON stays
// valid and preserves restarts, quarantine, criticality and liveness, and a
// serving studio_bridge stays alive even when the registry has no row for it.
TEST(DriveSummary, BuildsFromLauncherManifestShape) {
  const std::vector<DriveRosterEntry> config{{"hardware_node", true},
                                             {"gyro", false},
                                             {"swerve_module", true},
                                             {"telemetry", false}};
  std::vector<talos::introspect::NodeSnapshot> registry(3);
  registry[0].name = "hardware_node";
  registry[0].alive = true;
  registry[0].session_id = 1794813782;
  registry[1].name = "swerve_module";
  registry[1].alive = true;
  registry[1].selections.push_back({{"teleop", "auto"}, 2, 0});
  registry[2].name = "telemetry";
  registry[2].alive = true;
  // Launcher manifest shape matching studio/tests/session_manifest.json plus
  // studio_bridge with a restart and a quarantined gyro.
  const std::string manifest = R"({
    "session_id": 1794813782,
    "config_path": "/home/robot/talos/bench/main_processor/configuration/robot_physics_sim.toml",
    "config_sha256": "",
    "git_revision": "",
    "git_dirty": false,
    "output_dir": "/tmp/talos_logs/1794813782",
    "launcher_log": "/tmp/talos_logs/1794813782/talos.log",
    "simulation": true,
    "hardware_protocol_version": 8,
    "start_wall_ns": 1794813796036418138,
    "end_wall_ns": 0,
    "stopped_before_start": false,
    "nodes": [
      {
        "name": "hardware_node",
        "target": "//talOS/bridge:hardware_node",
        "binary_path": "bazel-bin/talOS/bridge/hardware_node",
        "pid": 1205436,
        "exit_code": 0,
        "exit_signal": 0,
        "restart_count": 0,
        "quarantined": false,
        "retry_at_monotonic_ns": 0,
        "recorder_failed": false,
        "log_capped": false,
        "log_gap": false,
        "described": true,
        "endpoint_mismatch": false,
        "loop_tier": "bridge",
        "realtime": "not_requested",
        "wake_failures": 0,
        "stalled_arms": 0,
        "wake_fallbacks": 0,
        "requests_skipped": 0,
        "requests_skipped_by_subsystem": {},
        "record_count": 5254,
        "runs_dropped": 0,
        "runs": []
      },
      {
        "name": "gyro",
        "target": "//bench/main_processor/gyro:node",
        "pid": 1205438,
        "restart_count": 4,
        "quarantined": true,
        "loop_tier": "observer",
        "runs": []
      },
      {
        "name": "swerve_module",
        "target": "//bench/main_processor/swerve_module:node",
        "pid": 1205443,
        "restart_count": 1,
        "quarantined": false,
        "loop_tier": "control",
        "runs": []
      },
      {
        "name": "telemetry",
        "target": "//talOS/telemetry:node",
        "pid": 1205448,
        "restart_count": 0,
        "quarantined": false,
        "loop_tier": "observer",
        "runs": []
      },
      {
        "name": "sim_gateway",
        "target": "//talOS/simulation:sim_gateway",
        "pid": 1205452,
        "restart_count": 0,
        "quarantined": false,
        "loop_tier": "bridge",
        "runs": []
      },
      {
        "name": "studio_bridge",
        "target": "//studio/bridge:studio_bridge",
        "pid": 1205455,
        "restart_count": 2,
        "quarantined": false,
        "loop_tier": "observer",
        "runs": []
      }
    ]
  })";

  const DriveSummary summary = BuildDriveSummary(config, &registry, manifest);
  const std::string wire = DriveSummaryJson(summary);
  ASSERT_LE(wire.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  const nlohmann::json parsed = nlohmann::json::parse(wire);
  EXPECT_EQ(parsed["kind"], "talos.drive.summary");
  EXPECT_EQ(parsed["session"], "1794813782");
  EXPECT_EQ(parsed["supervised"], true);
  EXPECT_EQ(parsed["registry"], true);
  EXPECT_EQ(parsed["omitted"], 0);
  ASSERT_EQ(parsed["nodes"].size(), 6u);

  const auto& gyro = parsed["nodes"][1];
  EXPECT_EQ(gyro["name"], "gyro");
  EXPECT_EQ(gyro["alive"], false);
  EXPECT_EQ(gyro["critical"], false);
  EXPECT_EQ(gyro["restarts"], 4);
  EXPECT_EQ(gyro["quarantined"], true);

  const auto& swerve = parsed["nodes"][2];
  EXPECT_EQ(swerve["name"], "swerve_module");
  EXPECT_EQ(swerve["alive"], true);
  EXPECT_EQ(swerve["critical"], true);
  EXPECT_EQ(swerve["restarts"], 1);
  EXPECT_EQ(swerve["drives"], "teleop");

  const auto& bridge = parsed["nodes"][5];
  EXPECT_EQ(bridge["name"], "studio_bridge");
  EXPECT_EQ(bridge["alive"], true)
      << "studio_bridge is serving this summary and has a readable registry";
  EXPECT_EQ(bridge["critical"], false);
  EXPECT_EQ(bridge["restarts"], 2);
  EXPECT_EQ(bridge["quarantined"], false);

  // Without a readable registry, studio_bridge stays alive: false with
  // registry: false so the page still renders unknown instead of UP.
  const DriveSummary unreadable = BuildDriveSummary(config, nullptr, manifest);
  EXPECT_FALSE(unreadable.registry);
  ASSERT_EQ(unreadable.nodes.size(), 6u);
  EXPECT_FALSE(unreadable.nodes[5].alive);
}

// REQ-OPS-30, REQ-OPS-35: BuildDriveSummary reads `studio_bridge` and
// `critical` directly from the launcher manifest (avoiding name-matching when
// present), and falls back to config / name-matching on legacy manifests.
TEST(DriveSummary,
     ReadsManifestCriticalAndStudioBridgeFlagsWithLegacyFallback) {
  const std::vector<talos::introspect::NodeSnapshot> empty_registry;

  // New manifest with explicit flags and an empty config:
  // - launcher-added bridge (`studio_bridge: true`) is alive when registry is
  //   readable and non-critical, even under a non-default name;
  // - a robot subsystem named `studio_bridge` (`studio_bridge: false,
  //   critical: true`) is NOT forced alive and stays critical;
  // - an explicit `critical: false` subsystem is respected without config.
  const std::string modern_manifest = R"({
    "session_id": 99,
    "nodes": [
      {"name": "drivetrain", "critical": true, "studio_bridge": false,
       "restart_count": 0, "quarantined": false},
      {"name": "telemetry", "critical": false, "studio_bridge": false,
       "restart_count": 0, "quarantined": false},
      {"name": "studio_bridge", "critical": true, "studio_bridge": false,
       "restart_count": 0, "quarantined": false},
      {"name": "viewer_bridge", "critical": false, "studio_bridge": true,
       "restart_count": 1, "quarantined": false}
    ]
  })";
  const DriveSummary modern =
      BuildDriveSummary(/*config=*/{}, &empty_registry, modern_manifest);
  ASSERT_EQ(modern.nodes.size(), 4u);
  EXPECT_TRUE(modern.nodes[0].critical);
  EXPECT_FALSE(modern.nodes[0].alive);
  EXPECT_FALSE(modern.nodes[1].critical);
  EXPECT_FALSE(modern.nodes[1].alive);
  EXPECT_EQ(modern.nodes[2].name, "studio_bridge");
  EXPECT_TRUE(modern.nodes[2].critical)
      << "a subsystem named studio_bridge with studio_bridge:false stays "
         "critical";
  EXPECT_FALSE(modern.nodes[2].alive)
      << "a subsystem named studio_bridge with studio_bridge:false is not "
         "forced alive";
  EXPECT_EQ(modern.nodes[3].name, "viewer_bridge");
  EXPECT_FALSE(modern.nodes[3].critical);
  EXPECT_TRUE(modern.nodes[3].alive)
      << "studio_bridge:true is alive when the registry is readable";

  // Legacy manifest lacking `studio_bridge` and `critical` falls back to
  // config lookup and the `studio_bridge` name heuristic.
  const std::vector<DriveRosterEntry> config{{"intake", false}};
  const std::string legacy_manifest = R"({
    "session_id": 100,
    "nodes": [
      {"name": "intake", "restart_count": 0, "quarantined": false},
      {"name": "studio_bridge", "restart_count": 0, "quarantined": false}
    ]
  })";
  const DriveSummary legacy =
      BuildDriveSummary(config, &empty_registry, legacy_manifest);
  ASSERT_EQ(legacy.nodes.size(), 2u);
  EXPECT_FALSE(legacy.nodes[0].critical);
  EXPECT_FALSE(legacy.nodes[0].alive);
  EXPECT_FALSE(legacy.nodes[1].critical);
  EXPECT_TRUE(legacy.nodes[1].alive);
}

// REQ-OPS-35
// A registry the bridge cannot open is said, `"registry":false` right
// after `supervised`, so the page reads every `alive: false` as unknown
// instead of every node dead; a readable one, even with no row, says true.
TEST(DriveSummary, SaysWhenTheRegistryIsUnreadable) {
  const std::vector<DriveRosterEntry> config{{"hardware_node", true}};
  const DriveSummary unread = BuildDriveSummary(config, nullptr, "");
  EXPECT_FALSE(unread.registry);
  EXPECT_NE(DriveSummaryJson(unread).find(
                R"("supervised":false,"registry":false,"nodes":[)"),
            std::string::npos)
      << DriveSummaryJson(unread);
  const std::vector<talos::introspect::NodeSnapshot> none;
  const DriveSummary read = BuildDriveSummary(config, &none, "");
  EXPECT_TRUE(read.registry);
  EXPECT_NE(DriveSummaryJson(read).find(
                R"("supervised":false,"registry":true,"nodes":[)"),
            std::string::npos)
      << DriveSummaryJson(read);
}

// REQ-OPS-35
// The drive budget is reserved out of the total: four programmer clients
// that spend every byte the shared bucket affords never defer a drive
// client's update, and the rates still add up to 160,000 B/s.
TEST(BridgeEgress, AProgrammerFloodNeverDefersADriveClient) {
  constexpr std::size_t kMaxClients = 4;
  constexpr std::uint32_t kDriveClients = 2;
  constexpr std::uint32_t kDriveBudget = 24000;
  const EgressPlan plan =
      EgressPlan::Of(kMaxClients, kDriveClients, kDriveBudget);
  EXPECT_EQ(plan.programmer_bytes_per_s + static_cast<double>(kDriveClients) *
                                              plan.drive_client_bytes_per_s,
            EgressPlan::kTotalBytesPerSecond);
  EXPECT_EQ(plan.programmer_client_bytes_per_s,
            plan.programmer_bytes_per_s / static_cast<double>(kMaxClients));

  BridgeEgress egress{plan};
  std::vector<EgressBudget> programmers(kMaxClients);
  std::vector<EgressBudget> drives(kDriveClients);
  // A drive update of the layout's worst case at 20 Hz, framed.
  constexpr std::size_t kDriveUpdate = kDriveBudget / 20 - 100;
  constexpr std::size_t kPage = 1210;
  constexpr std::int64_t kEndNs = 10'000'000'000;
  double programmer_bytes = 0;
  std::size_t drive_updates = 0;
  for (std::int64_t now = 0; now < kEndNs; now += kMs) {
    for (auto& own : programmers) {
      std::int64_t wait = 0;
      while (egress.Affordable(own, false, kPage, now, wait)) {
        egress.Spend(own, false, kPage);
        programmer_bytes += static_cast<double>(kPage);
      }
    }
    if (now % (50 * kMs) != 0) continue;
    for (std::size_t d = 0; d < drives.size(); ++d) {
      std::int64_t wait = 0;
      ASSERT_TRUE(egress.Affordable(drives[d], true, kDriveUpdate, now, wait))
          << "drive client " << d << " deferred at " << now << " ns, " << wait
          << " ns to wait";
      egress.Spend(drives[d], true, kDriveUpdate);
      ++drive_updates;
    }
  }
  EXPECT_EQ(drive_updates, 2u * 200u);
  // Programmer clients took no more than their share and its burst.
  EXPECT_LE(programmer_bytes,
            plan.programmer_bytes_per_s * 10 + EgressBudget::kBurstBytes);
}

// REQ-OPS-35
// At most `drive_clients` are held; the newest evicts the oldest, so a
// laptop reconnecting after a Wi-Fi drop always gets a slot.
TEST(DriveSlots, ANewClientPastCapacityEvictsTheOldest) {
  DriveSlots<char> slots(2);
  EXPECT_FALSE(slots.Admit('a').evicted.has_value());
  EXPECT_FALSE(slots.Admit('b').evicted.has_value());
  const auto c = slots.Admit('c');
  EXPECT_EQ(c.evicted, 'a');
  EXPECT_EQ(c.slot, 0u) << "c takes the slot a held";
  EXPECT_EQ(slots.Budget('a'), nullptr) << "an evicted client is sent nothing";
  EXPECT_EQ(slots.clients(), (std::vector<char>{'b', 'c'}));
  slots.Remove('b');
  const auto d = slots.Admit('d');
  EXPECT_FALSE(d.evicted.has_value());
  EXPECT_EQ(d.slot, 1u) << "d takes the slot b freed";
  EXPECT_EQ(slots.Admit('e').evicted, 'c');
  EXPECT_EQ(slots.clients(), (std::vector<char>{'d', 'e'}));
}

// REQ-OPS-35
// Reconnecting never mints bytes: three pages on two slots replace each
// other every 20 ms for 10 s, and each new connection is sent the
// dictionary, a keyframe and a 4,000 B summary from the bucket of the slot
// it fills. Every drive byte sent by any instant t stays within
// drive_clients x budget_bytes_per_s x t + drive_clients x burst, so the
// reservation out of the bridge's 160,000 B/s holds. Once the churn stops,
// the newest page still gets the whole dictionary, in order, then a
// keyframe.
TEST(DriveSlots, ReconnectingNeverMintsBytes) {
  constexpr std::uint32_t kDriveClients = 2;
  constexpr std::uint32_t kBudget = 24000;
  constexpr std::int64_t kChurnEndNs = 10'000'000'000;
  BridgeEgress egress{EgressPlan::Of(4, kDriveClients, kBudget)};
  DriveSlots<int> slots(kDriveClients);
  std::map<int, DriveFeed> feeds;
  std::map<int, std::vector<std::string>> binaries;
  TelemetryState state = WithDictionary();
  Tick(state, 1, 0.5);
  DriveMask mask({{"drive/velocity"}, true});
  const std::string summary(4000, 's');
  double sent = 0;
  const auto pump = [&](int client, std::int64_t now) {
    EgressBudget* budget = slots.Budget(client);
    ASSERT_NE(budget, nullptr);
    const auto charge = [&](std::string_view bytes) {
      const std::size_t framed = EgressBudget::framed(bytes.size());
      egress.Spend(*budget, true, framed);
      sent += static_cast<double>(framed);
      return true;
    };
    feeds[client].Pump(
        summary, state, mask.For(state), now,
        [&](std::size_t framed) {
          std::int64_t wait = 0;
          return egress.Affordable(*budget, true, framed, now, wait);
        },
        charge,
        [&](std::string_view page) {
          binaries[client].emplace_back(page);
          return charge(page);
        });
  };
  int next = 0;
  for (std::int64_t now = 0; now <= kChurnEndNs; now += kMs) {
    if (now % (20 * kMs) == 0) {
      const auto admitted = slots.Admit(next);
      if (admitted.evicted) feeds.erase(*admitted.evicted);
      feeds[next].Configure(20);
      ++next;
    }
    for (const int client : slots.clients()) pump(client, now);
    const double bound =
        static_cast<double>(kDriveClients) * kBudget *
            (static_cast<double>(now) * 1e-9) +
        static_cast<double>(kDriveClients) * EgressBudget::kBurstBytes;
    ASSERT_LE(sent, bound) << "drive bytes past the reservation at " << now
                           << " ns, after " << next << " connections";
  }
  const int newest = next - 1;
  for (std::int64_t now = kChurnEndNs; now <= kChurnEndNs + 1'000'000'000;
       now += kMs) {
    pump(newest, now);
  }
  const std::vector<std::string>& got = binaries[newest];
  ASSERT_GT(got.size(), state.dictionary_pages.size());
  for (std::size_t i = 0; i < state.dictionary_pages.size(); ++i) {
    EXPECT_EQ(got[i], state.dictionary_pages[i]) << "dictionary page " << i;
  }
  const auto* first_update = Talos::Telemetry::GetSizePrefixedFrame(
      got[state.dictionary_pages.size()].data());
  EXPECT_TRUE(first_update->keyframe());
}

// REQ-OPS-34, REQ-OPS-35, REQ-OPS-36:
// BuildRefusalDriveSummary and DriveSummaryJson carry launch_refused and
// refusal_reason within kDriveSummaryMaxBytes (truncating cleanly at a UTF-8
// boundary), leave normal summaries backwards-compatible (no refusal fields),
// and kRefusalDriveLayoutJson parses as a valid minimal layout.
TEST(DriveSummary,
     RefusalSummaryEncodesReasonWithinCapAndPreservesNormalShape) {
  // Normal summary stays backwards-compatible (no launch_refused key).
  const nlohmann::json normal =
      nlohmann::json::parse(DriveSummaryJson(DriveSummary{}));
  EXPECT_FALSE(normal.contains("launch_refused"));
  EXPECT_FALSE(normal.contains("refusal_reason"));

  // Valid last_refusal.json carries exact reason.
  const DriveSummary refused = BuildRefusalDriveSummary(
      R"({"refused":true,"reason":"error: alpha: duplicate writer on /alpha/state","config_path":"/opt/talos/current/robot.toml","wall_ns":42})");
  EXPECT_TRUE(refused.launch_refused);
  EXPECT_EQ(refused.refusal_reason,
            "error: alpha: duplicate writer on /alpha/state");
  const std::string wire = DriveSummaryJson(refused);
  EXPECT_LE(wire.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  const nlohmann::json parsed = nlohmann::json::parse(wire);
  EXPECT_EQ(parsed["kind"], "talos.drive.summary");
  EXPECT_EQ(parsed["launch_refused"], true);
  EXPECT_EQ(parsed["refusal_reason"],
            "error: alpha: duplicate writer on /alpha/state");
  EXPECT_EQ(parsed["nodes"].size(), 0u);
  EXPECT_EQ(parsed["omitted"], 0);

  // Fallback when file is empty or corrupt still produces a clear refusal.
  const DriveSummary fallback =
      BuildRefusalDriveSummary("{not json", "config parse error");
  EXPECT_TRUE(fallback.launch_refused);
  EXPECT_EQ(fallback.refusal_reason, "config parse error");

  const DriveSummary empty_fallback = BuildRefusalDriveSummary("");
  EXPECT_TRUE(empty_fallback.launch_refused);
  EXPECT_FALSE(empty_fallback.refusal_reason.empty());

  // Oversized UTF-8 reason is truncated within kDriveSummaryMaxBytes as valid
  // JSON without splitting a multi-byte character.
  DriveSummary huge;
  huge.launch_refused = true;
  for (int i = 0; i < 2000; ++i) huge.refusal_reason += "—refusal ";
  const std::string capped = DriveSummaryJson(huge);
  EXPECT_LE(capped.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  const nlohmann::json capped_parsed = nlohmann::json::parse(capped);
  EXPECT_EQ(capped_parsed["launch_refused"], true);
  EXPECT_TRUE(
      capped_parsed["refusal_reason"].get<std::string>().ends_with("..."));

  // Minimal layout JSON is valid and has a 1x1 grid with zero widgets.
  const nlohmann::json layout = nlohmann::json::parse(kRefusalDriveLayoutJson);
  EXPECT_EQ(layout["columns"], 1);
  EXPECT_EQ(layout["rows"], 1);
  EXPECT_TRUE(layout["widgets"].is_array());
  EXPECT_TRUE(layout["widgets"].empty());
}

// REQ-SAFE-41: BuildDriveSummary propagates `kFlagOutputsHeld` for alive rows
// only, and DriveSummaryJson emits `"outputs_held":true` only when true
// (omitting the key when false so the 4,096 B cap budget stays unchanged).
TEST(DriveSummary, OutputsHeldPropagatesForAliveRowsAndIsOmittedWhenFalse) {
  const std::vector<DriveRosterEntry> config{
      {"drivetrain", true}, {"shooter", true}, {"intake", false}};
  std::vector<talos::introspect::NodeSnapshot> registry(3);
  registry[0].name = "drivetrain";
  registry[0].alive = true;
  registry[0].flags = talos::introspect::kFlagOutputsHeld;
  registry[1].name = "shooter";
  registry[1].alive = true;
  registry[1].flags = 0;
  registry[2].name = "intake";
  registry[2].alive = false;
  registry[2].flags = talos::introspect::kFlagOutputsHeld;

  const DriveSummary summary = BuildDriveSummary(config, &registry, "");
  ASSERT_EQ(summary.nodes.size(), 3u);
  EXPECT_TRUE(summary.nodes[0].outputs_held);
  EXPECT_FALSE(summary.nodes[1].outputs_held);
  EXPECT_FALSE(summary.nodes[2].outputs_held)
      << "dead rows never report outputs_held";

  const std::string wire = DriveSummaryJson(summary);
  const nlohmann::json parsed = nlohmann::json::parse(wire);
  ASSERT_EQ(parsed["nodes"].size(), 3u);
  EXPECT_EQ(parsed["nodes"][0]["outputs_held"], true);
  EXPECT_FALSE(parsed["nodes"][1].contains("outputs_held"))
      << "outputs_held:false must be omitted from JSON: " << wire;
  EXPECT_FALSE(parsed["nodes"][2].contains("outputs_held"))
      << "dead node must omit outputs_held: " << wire;

  const DriveSummary unreadable = BuildDriveSummary(config, nullptr, "");
  for (const auto& node : unreadable.nodes) {
    EXPECT_FALSE(node.outputs_held);
  }
}

// REQ-OPS-35, REQ-OPS-37
// A /drive client limited to update_hz never loses a masked alert that rises
// and clears inside one update interval: the activation pulse goes when the
// interval opens, NextDueNs wakes the bridge one interval later to send the
// clearing tick (so update_hz is never exceeded), heartbeats at slow rates
// restamp the held tick without dropping the pending pulse, and unmasked
// alert channels never trigger a pulse.
TEST(DriveFeed, CoalescedAlertActivationRespectsMaskUpdateRateAndBudget) {
  auto tick_with_alerts = [](TelemetryState& state, std::uint64_t sequence,
                             double velocity, std::uint64_t link_lost,
                             std::uint64_t mismatch) {
    std::vector<std::string> pages;
    flatbuffers::FlatBufferBuilder builder;
    const Talos::Telemetry::Pose chassis{1, 2, 0, 0, 0, 0.5};
    const std::vector<std::uint32_t> channels{0, 1, 2, 3, 4, 5};
    const std::vector<std::uint64_t> values{
        RawFromDouble(velocity), 0, 1, 9, link_lost, mismatch};
    ASSERT_TRUE(talos::telemetry::EncodeValuePages(
        builder,
        PageHeader{kStream, sequence, 1000 + sequence, kDictionaryId, 6},
        chassis, true, channels, values, {},
        [&](std::span<const std::uint8_t> page,
            const talos::telemetry::PageSpan&) {
          pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                             page.size());
        }));
    Ingest(state, pages);
  };

  // 1. Masked alert at 20 Hz (50 ms interval): rise on tick 2, clear on tick 3.
  {
    TelemetryState state = WithDictionary();
    DriveMask mask({{"drive/velocity"}, true});
    DriveFeed feed;
    feed.Configure(20);
    Received received;

    tick_with_alerts(state, 1, 0.5, 0, 0);
    Pump(feed, state, mask.For(state), 0, received);
    ASSERT_EQ(received.value_pages.size(), 1u);

    tick_with_alerts(state, 2, 0.6, 1, 0);
    tick_with_alerts(state, 3, 0.7, 0, 0);
    Pump(feed, state, mask.For(state), 20 * kMs, received);
    EXPECT_EQ(received.value_pages.size(), 1u) << "held inside 50 ms interval";
    EXPECT_EQ(feed.NextDueNs(), 50 * kMs);

    // At 50 ms, the activation pulse goes and NextDueNs schedules 100 ms to
    // clear it even with no further producer ticks.
    Pump(feed, state, mask.For(state), 50 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 2u);
    EXPECT_EQ(received.value_pages[1]->sequence_id(), 2u);
    ASSERT_NE(received.value_pages[1]->channels(), nullptr);
    ASSERT_EQ(received.value_pages[1]->channels()->size(), 1u);
    EXPECT_EQ(received.value_pages[1]->channels()->Get(0), 4u);
    EXPECT_EQ(received.value_pages[1]->values()->Get(0), 1u);
    EXPECT_FALSE(feed.telemetry().current(state, &mask.For(state)));
    EXPECT_EQ(feed.NextDueNs(), 100 * kMs);

    Pump(feed, state, mask.For(state), 99 * kMs, received);
    EXPECT_EQ(received.value_pages.size(), 2u)
        << "update_hz must not be exceeded";

    Pump(feed, state, mask.For(state), 100 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 3u);
    EXPECT_EQ(received.value_pages[2]->sequence_id(), 3u);
    EXPECT_TRUE(feed.telemetry().current(state, &mask.For(state)));
    EXPECT_EQ(received.value_times,
              (std::vector<std::int64_t>{0, 50 * kMs, 100 * kMs}));
  }

  // 2. Unmasked alert channel never triggers a pulse (REQ-OPS-35).
  {
    TelemetryState state = WithDictionary();
    DriveMask mask({{"drive/velocity"}, false});  // only channel 0
    DriveFeed feed;
    feed.Configure(20);
    Received received;

    tick_with_alerts(state, 1, 0.5, 0, 0);
    Pump(feed, state, mask.For(state), 0, received);
    tick_with_alerts(state, 2, 0.5, 1, 1);
    tick_with_alerts(state, 3, 0.5, 0, 0);
    EXPECT_TRUE(feed.telemetry().current(state, &mask.For(state)));
    Pump(feed, state, mask.For(state), 50 * kMs, received);
    EXPECT_EQ(received.value_pages.size(), 1u)
        << "unmasked alerts must not cause updates";
  }

  // 3. Slow layout (2 Hz = 500 ms interval): heartbeat at 100 ms restamps
  // tick 1 without losing the pending pulse, which goes at 500 ms, then tick 3
  // clears it at 1000 ms.
  {
    TelemetryState state = WithDictionary();
    DriveMask mask({{"drive/velocity"}, true});
    DriveFeed feed;
    feed.Configure(2);
    Received received;

    tick_with_alerts(state, 1, 0.5, 0, 0);
    Pump(feed, state, mask.For(state), 0, received);
    tick_with_alerts(state, 2, 0.5, 1, 0);
    tick_with_alerts(state, 3, 0.5, 0, 0);

    Pump(feed, state, mask.For(state), 100 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 2u);
    EXPECT_EQ(received.value_pages[1]->sequence_id(), 1u);
    EXPECT_EQ(received.value_pages[1]->channels(), nullptr);

    Pump(feed, state, mask.For(state), 500 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 3u);
    EXPECT_EQ(received.value_pages[2]->sequence_id(), 2u);
    ASSERT_NE(received.value_pages[2]->channels(), nullptr);
    EXPECT_EQ(received.value_pages[2]->channels()->Get(0), 4u);
    EXPECT_EQ(received.value_pages[2]->values()->Get(0), 1u);

    Pump(feed, state, mask.For(state), 1000 * kMs, received);
    ASSERT_EQ(received.value_pages.size(), 4u);
    EXPECT_EQ(received.value_pages[3]->sequence_id(), 3u);
    EXPECT_TRUE(feed.telemetry().current(state, &mask.For(state)));
  }
}

// REQ-OPS-35, REQ-OPS-37: /drive alert channels are change-driven (delivered
// immediately on any transition once the update interval opens) plus refreshed
// at 1 Hz steady-state, rather than sent unconditionally on every 20 Hz update.
TEST(DriveFeed, AlertsDeliverTransitionsImmediatelyAndRefreshAtOneHz) {
  auto tick_with_alerts = [](TelemetryState& state, std::uint64_t sequence,
                             double velocity, std::uint64_t link_lost,
                             std::uint64_t mismatch) {
    std::vector<std::string> pages;
    flatbuffers::FlatBufferBuilder builder;
    const Talos::Telemetry::Pose chassis{1, 2, 0, 0, 0, 0.5};
    const std::vector<std::uint32_t> channels{0, 1, 2, 3, 4, 5};
    const std::vector<std::uint64_t> values{
        RawFromDouble(velocity), 0, 1, 9, link_lost, mismatch};
    ASSERT_TRUE(talos::telemetry::EncodeValuePages(
        builder,
        PageHeader{kStream, sequence, 1000 + sequence, kDictionaryId, 6},
        chassis, true, channels, values, {},
        [&](std::span<const std::uint8_t> page,
            const talos::telemetry::PageSpan&) {
          pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                             page.size());
        }));
    Ingest(state, pages);
  };
  auto carried_channels = [](const Talos::Telemetry::Frame* frame) {
    std::set<std::uint32_t> out;
    if (frame->channels() != nullptr) {
      out.insert(frame->channels()->begin(), frame->channels()->end());
    }
    return out;
  };

  TelemetryState state = WithDictionary();
  DriveMask mask({{"drive/velocity"}, true});
  DriveFeed feed;
  feed.Configure(20);
  Received received;

  // Tick 1 at t = 0: keyframe carries channel 0 plus both alert channels (4,5).
  tick_with_alerts(state, 1, 1.0, 0, 0);
  Pump(feed, state, mask.For(state), 0, received);
  ASSERT_EQ(received.value_pages.size(), 1u);
  EXPECT_EQ(carried_channels(received.value_pages[0]),
            (std::set<std::uint32_t>{0, 4, 5}));

  // At 20 Hz (50 ms..200 ms), velocity changes every tick while alerts stay 0:
  // alerts are NOT re-sent on steady-state 20 Hz updates.
  std::uint64_t seq = 1;
  for (std::int64_t now = 50 * kMs; now <= 200 * kMs; now += 50 * kMs) {
    ++seq;
    tick_with_alerts(state, seq, 1.0 + static_cast<double>(seq), 0, 0);
    Pump(feed, state, mask.For(state), now, received);
    EXPECT_EQ(carried_channels(received.value_pages.back()),
              (std::set<std::uint32_t>{0}))
        << "unchanged alerts must not ride 20 Hz updates at " << now;
  }

  // At t = 260 ms (well before the 1 Hz refresh), alert 4 rises 0 -> 1 with
  // unchanged velocity: delivered immediately with only channel 4.
  const double steady_velocity = 1.0 + static_cast<double>(seq);
  ++seq;
  tick_with_alerts(state, seq, steady_velocity, 1, 0);
  const std::size_t before_rise = received.value_pages.size();
  Pump(feed, state, mask.For(state), 260 * kMs, received);
  ASSERT_EQ(received.value_pages.size(), before_rise + 1);
  EXPECT_EQ(carried_channels(received.value_pages.back()),
            (std::set<std::uint32_t>{4}));
  EXPECT_EQ(received.value_pages.back()->values()->Get(0), 1u);

  // At t = 320 ms, alert 4 clears 1 -> 0: delivered immediately.
  ++seq;
  tick_with_alerts(state, seq, steady_velocity, 0, 0);
  Pump(feed, state, mask.For(state), 320 * kMs, received);
  ASSERT_EQ(received.value_pages.size(), before_rise + 2);
  EXPECT_EQ(carried_channels(received.value_pages.back()),
            (std::set<std::uint32_t>{4}));
  EXPECT_EQ(received.value_pages.back()->values()->Get(0), 0u);

  // Velocity keeps updating up to 950 ms; still no alert samples sent.
  for (std::int64_t now = 400 * kMs; now <= 950 * kMs; now += 50 * kMs) {
    ++seq;
    tick_with_alerts(state, seq, 100.0 + static_cast<double>(seq), 0, 0);
    Pump(feed, state, mask.For(state), now, received);
    EXPECT_EQ(carried_channels(received.value_pages.back()),
              (std::set<std::uint32_t>{0}));
  }

  // NextDueNs wakes at exact 1 s (1000 ms) for the 1 Hz alert refresh even
  // though the last update was at 950 ms (heartbeat would be 1050 ms).
  EXPECT_EQ(feed.NextDueNs(), talos::telemetry::kDriveAlertRefreshIntervalNs);
  const std::size_t before_refresh = received.value_pages.size();
  Pump(feed, state, mask.For(state),
       talos::telemetry::kDriveAlertRefreshIntervalNs, received);
  ASSERT_EQ(received.value_pages.size(), before_refresh + 1);
  EXPECT_EQ(carried_channels(received.value_pages.back()),
            (std::set<std::uint32_t>{4, 5}))
      << "1 Hz heartbeat must refresh all present masked alerts";

  // Between 1000 ms and 2000 ms, unchanged alerts stay quiet again, then
  // refresh once more at 2000 ms.
  tick_with_alerts(state, ++seq, 200.0, 0, 0);
  Pump(feed, state, mask.For(state), 1500 * kMs, received);
  EXPECT_EQ(carried_channels(received.value_pages.back()),
            (std::set<std::uint32_t>{0}));
  Pump(feed, state, mask.For(state),
       2 * talos::telemetry::kDriveAlertRefreshIntervalNs, received);
  EXPECT_EQ(carried_channels(received.value_pages.back()),
            (std::set<std::uint32_t>{4, 5}));
}

// REQ-OPS-35: DriveSummaryNode::health_flags encodes all 7 per-node fault bits
// from manifest.json and is omitted from DriveSummaryJson when 0 so healthy
// nodes add 0 bytes against kDriveSummaryMaxBytes.
TEST(DriveSummary, HealthFlagsBitmaskEncodesAllFaultsAndOmitsWhenZero) {
  const std::string manifest = R"({
    "session_id": 77,
    "simulation": false,
    "nodes": [
      {"name": "healthy", "recorder_failed": false, "log_gap": false,
       "log_capped": false, "endpoint_mismatch": false,
       "realtime": "full", "realtime_refused": "",
       "wake_failures": 0, "stalled_arms": 0, "wake_fallbacks": 0,
       "requests_skipped": 0, "crash_loop": false},
      {"name": "sim_ok", "realtime": "not_requested"},
      {"name": "b0", "recorder_failed": true},
      {"name": "b1", "log_gap": true},
      {"name": "b2", "log_capped": true},
      {"name": "b3", "endpoint_mismatch": true},
      {"name": "b4a", "realtime": "refused"},
      {"name": "b4b", "realtime": "partial"},
      {"name": "b4c", "realtime_refused": "ring mlock"},
      {"name": "b5a", "wake_failures": 1},
      {"name": "b5b", "stalled_arms": 2},
      {"name": "b5c", "wake_fallbacks": 1},
      {"name": "b5d", "requests_skipped": 3},
      {"name": "b6", "crash_loop": true},
      {"name": "all", "recorder_failed": true, "log_gap": true,
       "log_capped": true, "endpoint_mismatch": true,
       "realtime": "refused", "wake_failures": 1, "crash_loop": true}
    ]
  })";
  const std::vector<talos::introspect::NodeSnapshot> empty_registry;
  const DriveSummary summary = BuildDriveSummary({}, &empty_registry, manifest);
  ASSERT_EQ(summary.nodes.size(), 15u);
  EXPECT_EQ(summary.nodes[0].health_flags, 0u);
  EXPECT_EQ(summary.nodes[1].health_flags, 0u);
  EXPECT_EQ(summary.nodes[2].health_flags, kDriveHealthRecorderFailed);
  EXPECT_EQ(summary.nodes[3].health_flags, kDriveHealthLogGap);
  EXPECT_EQ(summary.nodes[4].health_flags, kDriveHealthLogCapped);
  EXPECT_EQ(summary.nodes[5].health_flags, kDriveHealthEndpointMismatch);
  EXPECT_EQ(summary.nodes[6].health_flags, kDriveHealthRealtimeRefused);
  EXPECT_EQ(summary.nodes[7].health_flags, kDriveHealthRealtimeRefused);
  EXPECT_EQ(summary.nodes[8].health_flags, kDriveHealthRealtimeRefused);
  EXPECT_EQ(summary.nodes[9].health_flags, kDriveHealthDeliveryLoss);
  EXPECT_EQ(summary.nodes[10].health_flags, kDriveHealthDeliveryLoss);
  EXPECT_EQ(summary.nodes[11].health_flags, kDriveHealthDeliveryLoss);
  EXPECT_EQ(summary.nodes[12].health_flags, kDriveHealthDeliveryLoss);
  EXPECT_EQ(summary.nodes[13].health_flags, kDriveHealthCrashLoop);
  constexpr std::uint32_t kAllBits =
      kDriveHealthRecorderFailed | kDriveHealthLogGap | kDriveHealthLogCapped |
      kDriveHealthEndpointMismatch | kDriveHealthRealtimeRefused |
      kDriveHealthDeliveryLoss | kDriveHealthCrashLoop;
  EXPECT_EQ(kAllBits, 0x7Fu);
  EXPECT_EQ(summary.nodes[14].health_flags, kAllBits);

  const std::string wire = DriveSummaryJson(summary);
  EXPECT_LE(wire.size(), talos::telemetry_wire::kDriveSummaryMaxBytes);
  const nlohmann::json parsed = nlohmann::json::parse(wire);
  ASSERT_EQ(parsed["nodes"].size(), 15u);
  EXPECT_FALSE(parsed["nodes"][0].contains("health_flags"))
      << "healthy node must omit health_flags for 0-byte overhead";
  EXPECT_FALSE(parsed["nodes"][1].contains("health_flags"));
  EXPECT_EQ(parsed["nodes"][2]["health_flags"], 1);
  EXPECT_EQ(parsed["nodes"][14]["health_flags"], 127);
}

// REQ-SAFE-35, REQ-OPS-35: DriveMask and /drive exclude /world/state
// (objects/*), /ego_pose3d/state, /drivetrain/state/attitude,
// /sim/event/detections, and /vision/event/detections from the FMS radio feed
// (forwarding at most optional alert_warning_* bools when an alerts widget is
// configured) and stay within the 28,000 B/s radio budget.
TEST(DriveFeed, ExcludesWorldPerceptionTopicsFromFmsRadioBudget) {
  constexpr std::uint32_t kRadioBudgetBytesPerS = 28000;
  constexpr std::uint32_t kWorldSlotsToSample = 32;

  std::vector<ChannelDef> dict = Dictionary();
  const std::size_t base_count = dict.size();
  std::set<std::uint32_t> excluded_indices;
  auto add_excluded = [&](std::string name,
                          Talos::Telemetry::ChannelKind kind) {
    excluded_indices.insert(static_cast<std::uint32_t>(dict.size()));
    dict.push_back({std::move(name), "", {}, kind});
  };
  add_excluded("world/state/sample_time_ns",
               Talos::Telemetry::ChannelKind_UInt);
  add_excluded("world/state/object_count", Talos::Telemetry::ChannelKind_UInt);
  add_excluded("world/state/valid", Talos::Telemetry::ChannelKind_Bool);
  for (std::uint32_t i = 0; i < kWorldSlotsToSample; ++i) {
    const std::string prefix = "world/state/objects/" + std::to_string(i) + "/";
    add_excluded(prefix + "track_id", Talos::Telemetry::ChannelKind_UInt);
    add_excluded(prefix + "x_m", Talos::Telemetry::ChannelKind_Double);
    add_excluded(prefix + "y_m", Talos::Telemetry::ChannelKind_Double);
    add_excluded(prefix + "z_m", Talos::Telemetry::ChannelKind_Double);
  }
  add_excluded("ego_pose3d/state/x_m", Talos::Telemetry::ChannelKind_Double);
  add_excluded("ego_pose3d/state/roll_rad",
               Talos::Telemetry::ChannelKind_Double);
  add_excluded("ego_pose3d/state/pitch_rad",
               Talos::Telemetry::ChannelKind_Double);
  add_excluded("ego_pose3d/state/valid", Talos::Telemetry::ChannelKind_Bool);
  add_excluded("drivetrain/state/attitude/roll_rad",
               Talos::Telemetry::ChannelKind_Double);
  add_excluded("drivetrain/state/attitude/pitch_rad",
               Talos::Telemetry::ChannelKind_Double);
  add_excluded("drivetrain/state/attitude/valid",
               Talos::Telemetry::ChannelKind_Bool);
  add_excluded("sim/event/detections/detection_count",
               Talos::Telemetry::ChannelKind_UInt);
  add_excluded("sim/event/detections/detections/0/depth_m",
               Talos::Telemetry::ChannelKind_Double);
  add_excluded("vision/event/detections/detection_count",
               Talos::Telemetry::ChannelKind_UInt);
  add_excluded("vision/event/detections/detections/0/u_center_px",
               Talos::Telemetry::ChannelKind_Double);

  const std::uint32_t pose_stale_alert_idx =
      static_cast<std::uint32_t>(dict.size());
  dict.push_back({"world/status/alert_warning_pose_stale",
                  "",
                  {},
                  Talos::Telemetry::ChannelKind_Bool,
                  Talos::Telemetry::AlertLevel_Warning});
  const std::uint32_t vision_stale_alert_idx =
      static_cast<std::uint32_t>(dict.size());
  dict.push_back({"world/status/alert_warning_vision_stale",
                  "",
                  {},
                  Talos::Telemetry::ChannelKind_Bool,
                  Talos::Telemetry::AlertLevel_Warning});

  auto build_state = [&]() {
    TelemetryState state;
    std::vector<std::string> pages;
    flatbuffers::FlatBufferBuilder builder;
    talos::telemetry::EncodeDictionaryPages(
        builder,
        PageHeader{kStream, 0, 1, kDictionaryId,
                   static_cast<std::uint32_t>(dict.size())},
        dict, [&](std::span<const std::uint8_t> page) {
          pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                             page.size());
        });
    Ingest(state, pages);
    return state;
  };

  auto push_tick = [&](TelemetryState& state, std::uint64_t sequence,
                       double delta) {
    std::vector<std::uint32_t> channels;
    std::vector<std::uint64_t> values;
    channels.reserve(dict.size());
    values.reserve(dict.size());
    for (std::uint32_t idx = 0; idx < dict.size(); ++idx) {
      channels.push_back(idx);
      if (idx == 0) {
        values.push_back(RawFromDouble(1.0 + delta));
      } else if (idx < base_count) {
        values.push_back(0);
      } else if (idx == pose_stale_alert_idx || idx == vision_stale_alert_idx) {
        values.push_back(0);
      } else if (dict[idx].kind == Talos::Telemetry::ChannelKind_Double) {
        values.push_back(RawFromDouble(delta + static_cast<double>(idx)));
      } else if (dict[idx].kind == Talos::Telemetry::ChannelKind_Bool) {
        values.push_back(sequence % 2);
      } else {
        values.push_back(sequence);
      }
    }
    std::vector<std::string> pages;
    flatbuffers::FlatBufferBuilder builder;
    const Talos::Telemetry::Pose chassis{1, 2, 0, 0, 0, 0.5};
    ASSERT_TRUE(talos::telemetry::EncodeValuePages(
        builder,
        PageHeader{kStream, sequence, 1000 + sequence, kDictionaryId,
                   static_cast<std::uint32_t>(dict.size())},
        chassis, true, channels, values, {},
        [&](std::span<const std::uint8_t> page,
            const talos::telemetry::PageSpan&) {
          pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                             page.size());
        }));
    Ingest(state, pages);
  };

  for (const bool alerts_widget : {false, true}) {
    SCOPED_TRACE(alerts_widget ? "with alerts widget" : "without alerts");
    const std::string toml =
        "[dashboard]\nbudget_bytes_per_s = 28000\n"
        "[[widgets]]\nkind = \"number\"\nat = [0, 0, 1, 1]\n"
        "channel = \"drive/velocity\"\n" +
        std::string(alerts_widget
                        ? "[[widgets]]\nkind = \"alerts\"\nat = [1, 0, 1, 1]\n"
                        : "");
    const auto layout =
        talos::telemetry::ParseDashboardLayoutString(toml, "dashboard.toml");
    TelemetryState state = build_state();
    push_tick(state, 1, 0.1);

    DriveMask mask(talos::telemetry::DriveFeedChannels(layout));
    const std::vector<std::uint8_t>& bits = mask.For(state);
    ASSERT_EQ(bits.size(), dict.size());
    for (const std::uint32_t idx : excluded_indices) {
      EXPECT_EQ(bits[idx], 0u)
          << "excluded channel forwarded: " << dict[idx].name;
    }
    EXPECT_EQ(bits[pose_stale_alert_idx], alerts_widget ? 1u : 0u);
    EXPECT_EQ(bits[vision_stale_alert_idx], alerts_widget ? 1u : 0u);

    DriveFeed feed;
    feed.Configure(layout.update_hz);
    Received received;
    Pump(feed, state, bits, 0, received);
    push_tick(state, 2, 0.2);
    Pump(feed, state, bits, 50 * kMs, received);

    const std::set<std::uint32_t> forwarded = received.channels();
    for (const std::uint32_t idx : excluded_indices) {
      EXPECT_EQ(forwarded.count(idx), 0u)
          << "DriveFeed emitted excluded channel: " << dict[idx].name;
    }
    const std::set<std::uint32_t> expected =
        alerts_widget ? std::set<std::uint32_t>{0, 4, 5, pose_stale_alert_idx,
                                                vision_stale_alert_idx}
                      : std::set<std::uint32_t>{0, 4, 5};
    EXPECT_EQ(forwarded, expected);

    std::size_t non_alert_carried = 0;
    std::size_t alert_carried = 0;
    for (std::size_t i = 0; i < dict.size(); ++i) {
      if (bits[i] == 0) continue;
      if (dict[i].alert != Talos::Telemetry::AlertLevel_None) {
        ++alert_carried;
      } else {
        ++non_alert_carried;
      }
    }
    const std::uint64_t worst_bytes_per_s =
        talos::telemetry::DashboardWorstCaseBytesPerSecond(
            layout.update_hz, non_alert_carried, alert_carried);
    EXPECT_LE(worst_bytes_per_s, kRadioBudgetBytesPerS);
    EXPECT_NO_THROW(talos::telemetry::CheckDashboardBudget(
        layout, non_alert_carried, alert_carried));
  }
}

// Local --sim mode uses kSimTotalBytesPerSecond while non-sim preserves the
// exact 160,000 B/s FRC radio budget (REQ-OPS-35).
TEST(BridgeEgress, SimModeUsesSimulationBudgetWhileRealModeKeepsRadioCap) {
  constexpr std::size_t kMaxClients = 4;
  constexpr std::uint32_t kDriveClients = 2;
  constexpr std::uint32_t kDriveBudget = 24000;

  const EgressPlan real_plan = EgressPlan::ForMode(
      /*simulation=*/false, kMaxClients, kDriveClients, kDriveBudget);
  EXPECT_EQ(EgressPlan::kTotalBytesPerSecond, 160000.0);
  EXPECT_EQ(real_plan.programmer_bytes_per_s, 160000.0 - 48000.0);
  EXPECT_EQ(
      real_plan.programmer_client_bytes_per_s,
      real_plan.programmer_bytes_per_s / static_cast<double>(kMaxClients));
  EXPECT_EQ(real_plan.drive_client_bytes_per_s, kDriveBudget);
  EXPECT_EQ(real_plan.drive_clients, kDriveClients);

  const EgressPlan sim_plan = EgressPlan::ForMode(
      /*simulation=*/true, kMaxClients, kDriveClients, kDriveBudget);
  EXPECT_EQ(sim_plan.programmer_bytes_per_s,
            EgressPlan::kSimTotalBytesPerSecond - 48000.0);
  EXPECT_EQ(sim_plan.programmer_client_bytes_per_s,
            sim_plan.programmer_bytes_per_s / static_cast<double>(kMaxClients));
  EXPECT_EQ(sim_plan.drive_client_bytes_per_s, kDriveBudget);
  EXPECT_EQ(sim_plan.drive_clients, kDriveClients);

  // Programmer client sustains 100 Hz 8 KB updates (~800 KB/s) without skipping
  // under --sim while the same stream is throttled under the 160 KB/s radio
  // cap.
  BridgeEgress sim_egress{sim_plan};
  EgressBudget own;
  std::int64_t wait_ns = 0;
  for (int tick = 0; tick < 100; ++tick) {
    const std::int64_t now_ns = static_cast<std::int64_t>(tick) * 10 * kMs;
    ASSERT_TRUE(sim_egress.Affordable(own, false, 8000, now_ns, wait_ns))
        << "sim tick " << tick << " deferred (" << wait_ns << " ns)";
    sim_egress.Spend(own, false, 8000);
  }
}

}  // namespace
}  // namespace studio
