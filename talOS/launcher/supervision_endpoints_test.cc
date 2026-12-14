// Launcher supervision: live endpoint verification, construction
// deadlines, delivery-loss and log-gap accounting, bridge protocol
// mismatch warnings, and late ring-lock refusals.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/supervision_test_support.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/launcher/testdata/udp_ports.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;
using ::talos::launcher::supervision_testing::EmptyDescription;
using ::talos::launcher::supervision_testing::HasReason;
using ::talos::launcher::supervision_testing::kHangSeconds;
using ::talos::launcher::supervision_testing::ManifestEntry;
using ::talos::launcher::supervision_testing::ManifestRuns;
using ::talos::launcher::supervision_testing::ObserveTwoPasses;
using ::talos::launcher::supervision_testing::ReadIfExists;
using ::talos::launcher::supervision_testing::ReadLines;
using ::talos::launcher::supervision_testing::RecordLogArgThen;
using ::talos::launcher::supervision_testing::Registered;
using ::talos::launcher::supervision_testing::SessionEndedWhileHeld;
using ::talos::launcher::supervision_testing::SessionLength;
using ::talos::launcher::supervision_testing::SupervisionEnv;
using ::talos::launcher::supervision_testing::WaitFor;
using ::talos::launcher::testing::DescribingScript;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

// Unlinks /alpha/event left behind by endpoint_drift_node after tests finish.
class DriftTopicCleanup : public ::testing::Environment {
 public:
  void TearDown() override {
    ::shm_unlink(ShmObjectName("/alpha/event").c_str());
  }
};
[[maybe_unused]] ::testing::Environment* const kDriftTopicCleanup =
    ::testing::AddGlobalTestEnvironment(new DriftTopicCleanup);

SupervisionEnv MakeConstructionEnv(int delay_ms) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.SetAlphaInt("construction_ms", delay_ms);
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_CONSTRUCTION_NODE");
  env.SetStub("beta", "exit 0\n");
  return env;
}

SupervisionEnv MakeEndpointEnv(bool drift) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  env.SetAlphaInt("drift", drift ? 1 : 0);
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_ENDPOINT_DRIFT_NODE");
  env.SetStub("beta", "exit 0\n");
  return env;
}

SupervisionEnv MakeLaneEnv(std::string_view lane) {
  SupervisionEnv env = MakeEndpointEnv(false);
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  std::tie(env.options.remote_port, env.options.local_port) =
      testing::TwoFreeUdpPorts();
  auto config = toml::parse_file(env.options.config_path);
  for (const char* name : {"alpha", "beta"})
    config["subsystems"][name].as_table()->erase("motors");
  config["subsystems"]["alpha"].as_table()->insert_or_assign("lane",
                                                             std::string{lane});
  std::ofstream{env.options.config_path} << config;
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      RunfileFromEnv("TALOS_BRIDGE");
  return env;
}

std::pair<std::string, std::string> MismatchEnds(std::string_view text,
                                                 std::string_view member) {
  const std::string head =
      "[launcher] error: " + std::string{member} + " (pid ";
  const std::size_t at = text.find(head);
  if (at == std::string_view::npos) return {};
  const std::string_view line = text.substr(at, text.find('\n', at) - at);
  const auto between = [line](std::string_view open, std::string_view close) {
    const std::size_t from = line.find(open);
    if (from == std::string_view::npos) return std::string{};
    const std::size_t start = from + open.size();
    return std::string{line.substr(start, line.find(close, start) - start)};
  };
  return {between("live only: ", "; described only: "),
          between("; described only: ", "; ")};
}

// REQ-CONTRACT-11: live endpoints differing from the probe stop the session.
TEST(Supervision, LiveEndpointsThatDifferFromTheProbeStopTheSession) {
  {
    auto env = MakeEndpointEnv(true);
    EXPECT_EQ(env.Run(), 1);
    const std::string manifest = env.manifest();
    EXPECT_LT(SessionLength(manifest), std::chrono::seconds{kHangSeconds});
    const std::string alpha = ManifestEntry(manifest, "alpha");
    EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
        << alpha;
  }

  auto allowed = MakeEndpointEnv(true);
  allowed.options.allow_graph_errors = true;
  allowed.options.simulation = true;
  std::string seen;
  EXPECT_NE(allowed.RunUntil(
                [](const std::string& live) {
                  return ManifestEntry(live, "alpha")
                             .find("\"endpoint_mismatch\": true") !=
                         std::string::npos;
                },
                seen),
            1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded the mismatch";
  const std::string manifest = allowed.manifest();
  const std::string alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  const auto runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(runs.size(), 1u) << manifest;
  EXPECT_NE(runs[0].find("\"reason\": \"stop"), std::string::npos) << runs[0];
}

TEST(Supervision, LiveEndpointMismatchStopsOnlyANonCriticalMember) {
  auto env = MakeEndpointEnv(true);
  env.MakeAlphaNonCritical();
  env.options.max_restarts = 5;
  env.SetStub("beta", "exec sleep 30\n");
  std::string seen;
  EXPECT_NE(
      env.RunUntil(
          [](const std::string& live) {
            return ManifestEntry(live, "alpha").find("\"exit_signal\": 9") !=
                   std::string::npos;
          },
          seen),
      1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded alpha's kill";
  const auto killed = ManifestEntry(seen, "alpha");
  EXPECT_NE(killed.find("\"retry_at_monotonic_ns\": 0"), std::string::npos)
      << killed;
  const std::string manifest = env.manifest();
  const auto alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"exit_signal\": 9"), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"restart_count\": 0"), std::string::npos) << alpha;
  const auto beta = ManifestRuns(manifest, "beta");
  ASSERT_EQ(beta.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(beta[0], "stop")) << beta[0];
}

// REQ-CONTRACT-11
TEST(Supervision, ACriticalMembersRestartThatDiffersIsOnlyReported) {
  auto env = MakeEndpointEnv(false);
  env.options.max_restarts = 2;
  env.SetStubs({"hardware_node", "beta"}, "exec sleep 30\n");
  const uint64_t session = env.options.session_id;
  const std::string config_path = env.options.config_path;
  const auto alpha_pid = [session]() -> pid_t {
    const auto registry = introspect::RegistryReader::open();
    if (!registry) return 0;
    for (const auto& node : registry->nodes()) {
      if (node.name == "alpha" && node.session_id == session &&
          (node.flags & introspect::kFlagConstructing) == 0 &&
          ::kill(static_cast<pid_t>(node.pid), 0) == 0) {
        return static_cast<pid_t>(node.pid);
      }
    }
    return 0;
  };
  pid_t first = 0;
  std::string seen;
  const int status = env.RunUntil(
      [&](const std::string& live) {
        if (first == 0) {
          first = alpha_pid();
          if (first == 0) return false;
          auto config = toml::parse_file(config_path);
          config["subsystems"]["alpha"].as_table()->insert_or_assign("drift",
                                                                     1);
          const std::string staged = config_path + ".drift";
          std::ofstream{staged} << config;
          std::filesystem::rename(staged, config_path);
          ::kill(first, SIGKILL);
          return false;
        }
        const pid_t now = alpha_pid();
        return now != 0 && now != first &&
               ManifestRuns(live, "alpha").size() == 2 &&
               ManifestEntry(live, "alpha")
                       .find("\"endpoint_mismatch\": true") !=
                   std::string::npos;
      },
      seen);
  EXPECT_NE(status, 1);
  ASSERT_FALSE(seen.empty()) << "no running session recorded the restart's "
                                "mismatch";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestEntry(manifest, "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": true"), std::string::npos)
      << alpha;
  EXPECT_NE(alpha.find("\"restart_count\": 1"), std::string::npos) << alpha;
  const auto runs = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(runs.size(), 2u) << manifest;
  EXPECT_NE(runs[1].find("\"reason\": \"stop"), std::string::npos) << runs[1];
  const auto beta = ManifestRuns(manifest, "beta");
  ASSERT_EQ(beta.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(beta[0], "stop")) << beta[0];
}

TEST(Supervision, LiveEndpointsThatMatchTheProbeAreNotReported) {
  auto env = MakeEndpointEnv(false);
  const uint64_t session = env.options.session_id;
  std::string seen;
  env.RunUntil(
      [session](const std::string&) { return Registered("alpha", session); },
      seen);
  ASSERT_FALSE(seen.empty()) << "alpha's row was never constructed";
  const auto alpha = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(alpha.find("\"endpoint_mismatch\": false"), std::string::npos)
      << alpha;
}

// REQ-SAFE-14, REQ-CONTRACT-11
TEST(Supervision, AnEndDifferingOnlyInAnArmingAttributeIsAMismatch) {
  struct Row {
    std::string_view lane;
    std::string_view topic;
    std::string_view attribute;
    bool probe_has_it;
  };
  for (const Row& row : {
           Row{"armed_in_probe", "/beta/target/teleop", ", operator_arming",
               true},
           Row{"armed_live", "/beta/target/teleop", ", operator_arming", false},
           Row{"driver_station_live", "/hw/state/driver_station",
               ", internal_driver_station", true},
       }) {
    SCOPED_TRACE(std::string{row.lane});
    auto env = MakeLaneEnv(row.lane);
    ::testing::internal::CaptureStderr();
    EXPECT_EQ(env.Run(), 1);
    const std::string stderr_text = ::testing::internal::GetCapturedStderr();
    const auto [live, described] = MismatchEnds(stderr_text, "alpha");
    const std::string& with = row.probe_has_it ? described : live;
    const std::string& without = row.probe_has_it ? live : described;
    EXPECT_NE(without.find(std::string{" "} + std::string{row.topic} + " ("),
              std::string::npos)
        << stderr_text;
    EXPECT_EQ(std::count(without.begin(), without.end(), '('), 1)
        << stderr_text;
    EXPECT_TRUE(without.ends_with(")")) << stderr_text;
    const std::string bare =
        without.ends_with(")") ? without.substr(0, without.size() - 1) : "";
    EXPECT_EQ(with, bare + std::string{row.attribute} + ")") << stderr_text;
    const std::string manifest = env.manifest();
    EXPECT_LT(SessionLength(manifest), std::chrono::seconds{kHangSeconds});
    EXPECT_NE(
        ManifestEntry(manifest, "alpha").find("\"endpoint_mismatch\": true"),
        std::string::npos)
        << manifest;
  }

  auto env = MakeLaneEnv("armed");
  const uint64_t session = env.options.session_id;
  std::string seen;
  ::testing::internal::CaptureStderr();
  env.RunUntil(
      [session](const std::string&) { return Registered("alpha", session); },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_FALSE(seen.empty()) << "alpha's row was never constructed";
  EXPECT_EQ(stderr_text.find("live endpoints differ"), std::string::npos)
      << stderr_text;
  EXPECT_NE(ManifestEntry(env.manifest(), "alpha")
                .find("\"endpoint_mismatch\": false"),
            std::string::npos);
}

// REQ-OPS-05
TEST(Supervision, HeartbeatingConstructorStillHasAFiniteDeadline) {
  auto env = MakeConstructionEnv(60000);
  env.options.heartbeat_startup_grace_ms = 2000;
  env.options.construction_timeout = 3000ms;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  const uint64_t session = env.options.session_id;
  testing::SupervisionPasses passes;
  bool observed_constructing = false;
  bool alive_past_grace = false;
  bool ended_while_held = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto constructing_heartbeat = [&]() -> std::optional<int64_t> {
      const auto registry = introspect::RegistryReader::open();
      if (!registry) return std::nullopt;
      for (const auto& node : registry->nodes()) {
        if (node.name == "alpha" && node.session_id == session &&
            (node.flags & introspect::kFlagConstructing) != 0 &&
            ::kill(static_cast<pid_t>(node.pid), 0) == 0) {
          return node.heartbeat_monotonic_ns;
        }
      }
      return std::nullopt;
    };
    if (!WaitFor(stop, [&] { return constructing_heartbeat().has_value(); }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    clock.HoldAt(start + 1800ms);
    if (!ObserveTwoPasses(stop, passes)) return;
    const auto beat_at_1800 = constructing_heartbeat();
    if (!beat_at_1800) return;
    if (!WaitFor(stop,
                 [&] {
                   const auto beat = constructing_heartbeat();
                   return beat && *beat > *beat_at_1800;
                 }) ||
        !ObserveTwoPasses(stop, passes)) {
      return;
    }
    observed_constructing = true;
    clock.HoldAt(start + 2200ms);
    if (!ObserveTwoPasses(stop, passes)) return;
    alive_past_grace = constructing_heartbeat().has_value();
    clock.HoldAt(start + env.options.construction_timeout);
    ended_while_held = SessionEndedWhileHeld(stop);
  }};
  EXPECT_NE(env.Run(), 0);
  driver.request_stop();
  driver.join();
  EXPECT_TRUE(observed_constructing)
      << "alpha never published a moving construction heartbeat";
  EXPECT_TRUE(alive_past_grace)
      << "alpha did not stay alive past startup grace";
  EXPECT_TRUE(ended_while_held)
      << "the session did not end at the construction deadline";
  const std::string manifest = env.manifest();
  EXPECT_NE(ManifestEntry(manifest, "alpha").find("\"restart_count\": 0"),
            std::string::npos)
      << manifest;
  const auto history = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(history.size(), 1u) << manifest;
  EXPECT_TRUE(HasReason(history[0], "construction_deadline")) << history[0];
}

TEST(Supervision, ConstructorFailureExitsNonzeroAndIsReported) {
  auto env = MakeConstructionEnv(-1);
  env.options.duration_s = kHangSeconds;
  EXPECT_NE(env.Run(), 0);
  const auto entry = ManifestEntry(env.manifest(), "alpha");
  EXPECT_NE(entry.find("\"exit_code\": 1"), std::string::npos) << entry;
}

TEST(Supervision, StoppedEventLogReachesTheLiveManifest) {
  auto env = MakeConstructionEnv(0);
  auto config = toml::parse_file(env.options.config_path);
  config["robot"].as_table()->insert_or_assign("log_max_bytes", 2);
  std::ofstream{env.options.config_path} << config;
  env.options.duration_s = kHangSeconds;
  std::string seen;
  EXPECT_EQ(
      env.RunUntil(
          [](const std::string& live) {
            return ManifestEntry(live, "alpha").find("\"log_capped\": true") !=
                   std::string::npos;
          },
          seen),
      0);
  ASSERT_FALSE(seen.empty()) << "no live manifest recorded the capped log";
  const auto live = ManifestEntry(seen, "alpha");
  EXPECT_NE(live.find("\"recorder_failed\": false"), std::string::npos) << live;
  std::uintmax_t kept = 0;
  for (const auto& file : std::filesystem::directory_iterator{env.run_dir()}) {
    if (file.path().filename().string().starts_with("alpha.tlog"))
      kept += file.file_size();
  }
  EXPECT_LE(kept, 1u) << "alpha's event log kept more than its share";
}

// REQ-OPS-43, REQ-OPS-16, REQ-RT-19
TEST(Supervision, DeliveryLossOfEachRunReachesTheManifest) {
  SupervisionEnv env;
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,4,run");
  env.UseDeliveryLoss("alpha", "3,1,2,0,exit 5,4,7,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string& live) {
                  const auto runs = ManifestRuns(live, "alpha");
                  return runs.size() == 2 &&
                         runs[1].find("\"wake_failures\": 5,") !=
                             std::string::npos &&
                         ManifestEntry(live, "hardware_node")
                                 .find("\"requests_skipped\": 4,\n") !=
                             std::string::npos &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried every count";
  const std::string manifest = env.manifest();

  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 2u) << manifest;
  EXPECT_NE(
      alpha[0].find("\"reason\": \"crash\", \"stopped_by_session\": false, "
                    "\"wake_failures\": 3, \"stalled_arms\": 1, "
                    "\"wake_fallbacks\": 2, \"requests_skipped\": 0}"),
      std::string::npos)
      << alpha[0];
  EXPECT_NE(alpha[1].find("\"wake_failures\": 5, \"stalled_arms\": 4, "
                          "\"wake_fallbacks\": 7, \"requests_skipped\": 0}"),
            std::string::npos)
      << alpha[1];
  const auto alpha_entry = ManifestEntry(manifest, "alpha");
  for (const char* sum : {"\"wake_failures\": 8,\n", "\"stalled_arms\": 5,\n",
                          "\"wake_fallbacks\": 9,\n"}) {
    EXPECT_NE(alpha_entry.find(sum), std::string::npos)
        << sum << " in " << alpha_entry;
  }
  const auto beta = ManifestEntry(manifest, "beta");
  for (const char* zero :
       {"\"wake_failures\": 0,\n", "\"stalled_arms\": 0,\n",
        "\"wake_fallbacks\": 0,\n", "\"requests_skipped\": 0,\n"}) {
    EXPECT_NE(beta.find(zero), std::string::npos) << zero << " in " << beta;
  }
  const auto bridge = ManifestEntry(manifest, "hardware_node");
  EXPECT_NE(bridge.find("\"requests_skipped\": 4,\n"), std::string::npos)
      << bridge;
  EXPECT_NE(bridge.find("\"requests_skipped_by_subsystem\": {\"alpha\": 4}"),
            std::string::npos)
      << bridge;
}

// REQ-OPS-43
TEST(Supervision, DeliveryLossDuringTheStopReachesTheFinalManifest) {
  SupervisionEnv env;
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,6,stop");
  env.UseDeliveryLoss("alpha", "2,1,3,0,stop");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string&) {
                  return Registered("alpha", session) &&
                         Registered("hardware_node", session) &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "a stub never registered";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 1u) << manifest;
  EXPECT_NE(
      alpha[0].find("\"reason\": \"stop\", \"stopped_by_session\": false, "
                    "\"wake_failures\": 2, \"stalled_arms\": 1, "
                    "\"wake_fallbacks\": 3, \"requests_skipped\": 0}"),
      std::string::npos)
      << alpha[0];
  const auto bridge = ManifestEntry(manifest, "hardware_node");
  EXPECT_NE(bridge.find("\"requests_skipped_by_subsystem\": {\"alpha\": 6}"),
            std::string::npos)
      << bridge;
}

// REQ-OPS-52
TEST(Supervision, ALogGapInTheRowMarksTheMemberThoughItsLogHasNoGapRecord) {
  SupervisionEnv env;
  env.options.simulation = true;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("alpha", "0,0,0,0,gap");
  env.UseDeliveryLoss("beta", "0,0,0,0,gapexit 0,0,0,0,run");
  std::string seen;
  ::testing::internal::CaptureStderr();
  const int status = env.RunUntil(
      [](const std::string& live) {
        return ManifestEntry(live, "alpha").find("\"log_gap\": true") !=
                   std::string::npos &&
               ManifestRuns(live, "beta").size() == 2 &&
               ManifestEntry(live, "beta").find("\"log_gap\": true") !=
                   std::string::npos;
      },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(status, 0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried both gaps";
  const std::string manifest = env.manifest();
  for (const char* name : {"alpha", "beta"}) {
    const auto entry = ManifestEntry(manifest, name);
    EXPECT_NE(entry.find("\"log_gap\": true"), std::string::npos) << entry;
    EXPECT_NE(entry.find("\"recorder_failed\": true"), std::string::npos)
        << entry;
    EXPECT_NE(entry.find("\"recorder_failed_logs\": []"), std::string::npos)
        << entry;
    const std::string expected_gap =
        "\"gap_logs\": [\"" + env.run_dir() + "/" + name + ".tlog\"]";
    EXPECT_NE(entry.find(expected_gap), std::string::npos) << entry;
  }
  std::vector<std::string> named;
  std::istringstream text{stderr_text};
  for (std::string line; std::getline(text, line);) {
    if (line.find("lost records") == std::string::npos) continue;
    const std::size_t at = line.rfind('/');
    named.push_back(at == std::string::npos
                        ? line
                        : line.substr(at + 1, line.find(' ', at) - at - 1));
  }
  std::sort(named.begin(), named.end());
  EXPECT_EQ(named, (std::vector<std::string>{"alpha.tlog", "beta.tlog"}))
      << stderr_text;
  for (const char* log : {"/alpha.tlog", "/beta.tlog"}) {
    EXPECT_FALSE(std::filesystem::exists(env.run_dir() + log)) << log;
  }
}

// REQ-OPS-14
TEST(Supervision, RecorderFailedLogsTrackEveryRunAcrossRestarts) {
  auto env = MakeConstructionEnv(0);
  env.options.simulation = true;
  env.options.max_restarts = 2;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  const std::string real_node =
      env.options.binary_overrides["//example/alpha:node"];
  const std::string wrapper = env.file("rec_failed_alpha.sh");
  WriteTextFile(
      wrapper,
      "#!/bin/sh\n"
      "for arg in \"$@\"; do\n"
      "  if [ \"$arg\" = \"--describe\" ]; then\n"
      "    exec \"" +
          real_node +
          "\" \"$@\"\n"
          "  fi\n"
          "done\n"
          "log=\"\"\nprev=\"\"\n"
          "for arg in \"$@\"; do\n"
          "  if [ \"$prev\" = \"--log\" ]; then log=\"$arg\"; break; fi\n"
          "  prev=\"$arg\"\n"
          "done\n"
          "mkdir -p \"$log\"\n"
          "case \"$log\" in\n"
          "  *.restart*) exec \"" +
          real_node +
          "\" \"$@\" ;;\n"
          "  *)\n"
          "    parent=$$\n"
          "    manifest=\"$(dirname \"$log\")/manifest.json\"\n"
          "    (\n"
          "      i=0\n"
          "      while [ $i -lt 200 ]; do\n"
          "        if grep -q '\"recorder_failed_logs\": \\[\"' \"$manifest\" "
          "2>/dev/null; then\n"
          "          kill -9 $parent 2>/dev/null\n"
          "          exit 0\n"
          "        fi\n"
          "        sleep 0.02\n"
          "        i=$((i + 1))\n"
          "      done\n"
          "    ) &\n"
          "    exec \"" +
          real_node + "\" \"$@\"\n    ;;\nesac\n");
  ASSERT_EQ(::chmod(wrapper.c_str(), 0755), 0);
  env.options.binary_overrides["//example/alpha:node"] = wrapper;

  std::string seen;
  ::testing::internal::CaptureStderr();
  const int status = env.RunUntil(
      [](const std::string& live) {
        const std::string alpha = ManifestEntry(live, "alpha");
        const std::size_t key = alpha.find("\"recorder_failed_logs\": [");
        if (key == std::string::npos) return false;
        const std::size_t end = alpha.find(']', key);
        if (end == std::string::npos) return false;
        const std::string arr = alpha.substr(key, end - key + 1);
        return arr.find("alpha.tlog") != std::string::npos &&
               arr.find("alpha.restart1.tlog") != std::string::npos;
      },
      seen);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(status, 1);
  ASSERT_FALSE(seen.empty())
      << "live manifest never recorded both runs in recorder_failed_logs";
  const auto alpha = ManifestEntry(env.manifest(), "alpha");
  const std::string expected = "\"recorder_failed_logs\": [\"" + env.run_dir() +
                               "/alpha.tlog\", \"" + env.run_dir() +
                               "/alpha.restart1.tlog\"]";
  EXPECT_NE(alpha.find(expected), std::string::npos) << alpha;
  EXPECT_NE(alpha.find("\"recorder_failed\": true"), std::string::npos)
      << alpha;
  std::size_t warnings = 0;
  for (std::size_t pos = 0;
       (pos = stderr_text.find("failed; the rest of this run is not recorded",
                               pos)) != std::string::npos;
       ++warnings, ++pos) {
  }
  EXPECT_EQ(warnings, 1u) << stderr_text;
}

// REQ-OPS-43
TEST(Supervision, AnEarlierRunsRowWithTheSamePidIsNotTheRunsCounts) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  const std::string pid_file = env.file("pid");
  const std::string go_file = env.file("go");
  env.SetStub("alpha", "echo $$ > " + pid_file + "\nwhile [ ! -e " + go_file +
                           " ]; do sleep 0.01; done\nexit 0\n");
  env.SetStub("beta", "exit 0\n");
  const int64_t before = introspect::monotonic_now_ns();
  std::atomic<bool> planted{false};
  std::jthread plant{[&, session_id = env.options.session_id](
                         const std::stop_token& stop) {
    pid_t pid = 0;
    (void)WaitFor(stop, [&] {
      std::ifstream input{pid_file};
      return static_cast<bool>(input >> pid) && pid > 0;
    });
    if (pid <= 0) return;
    {
      introspect::NodeRegistration registration{
          {"alpha", "//example/alpha:node", session_id, 0}};
      introspect::RegistryMapping mapping;
      for (auto& row : mapping.header()->nodes) {
        if (row.state.load(std::memory_order_acquire) !=
                static_cast<uint64_t>(introspect::SlotState::ACTIVE) ||
            row.session_id != session_id ||
            row.pid != static_cast<uint64_t>(::getpid())) {
          continue;
        }
        row.state.store(static_cast<uint64_t>(introspect::SlotState::CLAIMING),
                        std::memory_order_release);
        row.pid = static_cast<uint64_t>(pid);
        row.pid_start = 0;
        row.heartbeat_monotonic_ns.store(before);
        row.wake_failures.store(3);
        row.stalled_arms.store(1);
        row.wake_fallbacks.store(2);
        row.state.store(static_cast<uint64_t>(introspect::SlotState::FREE),
                        std::memory_order_release);
        planted = true;
        break;
      }
    }
    WriteTextFile(go_file, "go\n");
  }};
  env.Run();
  plant.request_stop();
  plant.join();
  ASSERT_TRUE(planted) << "no row to leave behind";
  const std::string manifest = env.manifest();
  const auto alpha = ManifestRuns(manifest, "alpha");
  ASSERT_EQ(alpha.size(), 1u) << manifest;
  const auto alpha_entry = ManifestEntry(manifest, "alpha");
  for (const char* key :
       {"\"wake_failures\"", "\"stalled_arms\"", "\"wake_fallbacks\"",
        "\"requests_skipped\"", "\"requests_skipped_by_subsystem\""}) {
    EXPECT_EQ(alpha_entry.find(key), std::string::npos) << alpha_entry;
    EXPECT_EQ(alpha[0].find(key), std::string::npos) << alpha[0];
  }
}

// REQ-OPS-05, REQ-OPS-43
TEST(Supervision, AnEarlierRunsActiveRowIsNotTheRunsRow) {
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  const testing::SteppedClock::ReleaseOnExit release{clock};
  const std::string pid_file = env.file("pid");
  const std::string go_file = env.file("go");
  env.SetStub("alpha", "echo $$ > " + pid_file + ".tmp && mv " + pid_file +
                           ".tmp " + pid_file + "\nwhile [ ! -e " + go_file +
                           " ]; do sleep 0.01; done\nexit 0\n");
  env.SetStub("beta", "exit 0\n");
  const int64_t before = introspect::monotonic_now_ns();
  testing::SupervisionPasses passes;
  bool planted = false;
  bool passed = false;
  std::jthread driver{[&, session_id = env.options.session_id](
                          const std::stop_token& stop) {
    pid_t pid = 0;
    (void)WaitFor(stop, [&] {
      std::ifstream input{pid_file};
      return static_cast<bool>(input >> pid) && pid > 0;
    });
    introspect::RegistryMapping mapping;
    const auto plant = [&](int64_t heartbeat, uint64_t wake_failures) {
      const introspect::NodeRegistration registration{
          {"alpha", "//example/alpha:node", session_id, 0}};
      auto& rows = mapping.header()->nodes;
      for (auto& row : rows) {
        if (row.state.load(std::memory_order_acquire) !=
                static_cast<uint64_t>(introspect::SlotState::ACTIVE) ||
            row.session_id != session_id ||
            row.pid != static_cast<uint64_t>(::getpid())) {
          continue;
        }
        row.state.store(static_cast<uint64_t>(introspect::SlotState::CLAIMING),
                        std::memory_order_release);
        row.pid = static_cast<uint64_t>(pid);
        row.pid_start = 0;
        row.flags.store(0, std::memory_order_release);
        row.heartbeat_monotonic_ns.store(heartbeat);
        row.dispatch_count.store(7);
        row.wake_failures.store(wake_failures);
        row.state.store(static_cast<uint64_t>(introspect::SlotState::ACTIVE),
                        std::memory_order_release);
        return static_cast<std::ptrdiff_t>(&row - &rows[0]);
      }
      return std::ptrdiff_t{-1};
    };
    const std::ptrdiff_t earlier = pid > 0 ? plant(before, 3) : -1;
    const std::ptrdiff_t own =
        earlier >= 0 ? plant(introspect::monotonic_now_ns(), 0) : -1;
    planted = earlier >= 0 && own > earlier;
    passed = planted;
    for (int step = 0; passed && step < 15; ++step) {
      auto& row = mapping.header()->nodes[own];
      row.dispatch_count.fetch_add(1);
      row.heartbeat_monotonic_ns.store(introspect::monotonic_now_ns());
      clock.Advance(400ms);
      passed = ObserveTwoPasses(stop, passes);
    }
    WriteTextFile(go_file, "go\n");
    for (const std::ptrdiff_t row : {earlier, own}) {
      if (row >= 0) {
        mapping.header()->nodes[row].state.store(
            static_cast<uint64_t>(introspect::SlotState::FREE),
            std::memory_order_release);
      }
    }
  }};
  env.Run();
  driver.join();
  ASSERT_TRUE(planted) << "no rows to plant";
  EXPECT_TRUE(passed) << "the supervision passes did not run";
  const auto alpha = ManifestRuns(env.manifest(), "alpha");
  ASSERT_EQ(alpha.size(), 1u);
  EXPECT_TRUE(HasReason(alpha[0], "exit")) << alpha[0];
  EXPECT_EQ(alpha[0].find("\"wake_failures\": 3"), std::string::npos)
      << alpha[0];
}

struct StrictReport {
  int status{-1};
  std::string stderr_text;
};

StrictReport RunStrictReport(const ScopedTempDir& dir,
                             const std::string& session_dir) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles{
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error)};
  if (!runfiles) return {};
  for (const auto& [key, value] : runfiles->EnvVars())
    ::setenv(key.c_str(), value.c_str(), 1);
  const char* report = std::getenv("TALOS_SESSION_REPORT");
  if (report == nullptr) return {};
  const std::string errors = dir.file("strict_report.stderr").string();
  const std::string command = "'" + runfiles->Rlocation(report) +
                              "' --strict '" + session_dir +
                              "' >/dev/null 2>'" + errors + "'";
  const int status = std::system(command.c_str());
  return {.status = WIFEXITED(status) ? WEXITSTATUS(status) : -1,
          .stderr_text = ReadIfExists(errors)};
}

// REQ-OPS-43, REQ-RT-19
TEST(Supervision, AWakeLostOnAByteTopicFailsTheStrictReport) {
#if defined(__SANITIZE_ADDRESS__)
  GTEST_SKIP() << "ASan runtime calls pipe() while byte_wake_loss exhausts "
                  "RLIMIT_NOFILE";
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
  GTEST_SKIP() << "ASan runtime calls pipe() while byte_wake_loss exhausts "
                  "RLIMIT_NOFILE";
#endif
#endif
  SupervisionEnv env;
  env.options.max_restarts = 0;
  env.options.duration_s = kHangSeconds;
  env.UseDeliveryLoss("hardware_node", "0,0,0,0,run");
  env.UseDeliveryLoss("beta", "0,0,0,0,run");
  env.options.binary_overrides["//example/alpha:node"] =
      RunfileFromEnv("TALOS_BYTE_WAKE_LOSS_NODE");
  const uint64_t session = env.options.session_id;
  std::string seen;
  EXPECT_EQ(env.RunUntil(
                [session](const std::string& live) {
                  return ManifestEntry(live, "alpha")
                                 .find("\"wake_failures\": 1,\n") !=
                             std::string::npos &&
                         Registered("hardware_node", session) &&
                         Registered("beta", session);
                },
                seen),
            0);
  ASSERT_FALSE(seen.empty()) << "no live manifest carried alpha's lost wake";
  const StrictReport report = RunStrictReport(env.dir, env.run_dir());
  EXPECT_EQ(report.status, 2) << report.stderr_text;
  EXPECT_NE(report.stderr_text.find(
                "session_report: strict: alpha: wake_failures=1\n"),
            std::string::npos)
      << report.stderr_text;
}

TEST(Supervision,
     NonCriticalDescribeFailureWarnsAndRestartsWithoutBlockingPeers) {
  SupervisionEnv env;
  env.MakeAlphaNonCritical();
  const std::string runs = env.file("runs");
  env.SetStub(
      "alpha",
      RecordLogArgThen(runs,
                       "case \"$log\" in *restart1.tlog) exit 0;; esac\n"
                       "exit 3\n"),
      /*answers_describe=*/false);
  env.SetStub("beta", "exit 0\n");
  const auto config = config::ParseRobotConfig(env.options.config_path);
  std::vector<NodeDescription> described;
  const auto findings =
      DescribeGraph(DiscoverNodes(config, env.options), env.options, described);
  EXPECT_FALSE(naming::HasError(findings));
  EXPECT_TRUE(std::any_of(findings.begin(), findings.end(), [](const auto& d) {
    return d.subject == "alpha" && d.severity == naming::Severity::WARNING;
  }));
  EXPECT_EQ(env.Run(), 0);
  EXPECT_EQ(ReadLines(runs).size(), 2u);
  EXPECT_NE(ManifestEntry(env.manifest(), "beta").find("\"exit_code\": 0"),
            std::string::npos);
}

// REQ-OPS-51
TEST(Supervision, BridgeProtocolMismatchWarnsOncePerRunAndRewarnsOnRestart) {
  const auto status_schema = talos::schema::Of<bridge::BridgeStatus>();
  introspect::naming::SourceShape status_sender;
  status_sender.kind = event::SourceKind::SENDER;
  status_sender.name = std::string{bridge::topics::kStatus};
  status_sender.message_bytes = sizeof(bridge::BridgeStatus);
  status_sender.alignment = alignof(bridge::BridgeStatus);
  status_sender.slots = MAX_SLOTS;
  status_sender.schema = status_schema.name;
  status_sender.schema_hash = status_schema.hash;
  status_sender.bfbs = status_schema.bfbs;

  introspect::Description bridge_desc = EmptyDescription("hardware_node");
  bridge_desc.sources.push_back(status_sender);

  {
    const auto has_reader_limit_error =
        [](const std::vector<introspect::naming::Diagnostic>& diags) {
          return std::any_of(diags.begin(), diags.end(), [](const auto& d) {
            return d.severity == introspect::naming::Severity::ERROR &&
                   d.subject == bridge::topics::kStatus &&
                   d.message.find("reader limit") != std::string::npos;
          });
        };
    ScopedTempDir dir;
    const std::string bridge_bin = testing::WriteStub(
        dir, "hw.sh", DescribingScript(bridge_desc, "exit 0\n"));
    for (const std::size_t readers : {MAX_READERS - 1, MAX_READERS}) {
      introspect::Description reader_desc = EmptyDescription("alpha");
      introspect::naming::SourceShape reader_shape = status_sender;
      reader_shape.kind = event::SourceKind::FETCHER;
      reader_desc.sources.assign(readers, reader_shape);
      const std::string alpha_bin =
          testing::WriteStub(dir, "alpha_" + std::to_string(readers) + ".sh",
                             DescribingScript(reader_desc, "exit 0\n"));
      SupervisionEnv env;
      const std::vector<NodeSpec> specs{
          {.name = "hardware_node",
           .target = "//talOS/bridge:hardware_node",
           .binary_path = bridge_bin,
           .critical = true},
          {.name = "alpha",
           .target = "//example/alpha:node",
           .binary_path = alpha_bin,
           .critical = true},
      };
      std::vector<NodeDescription> described;
      const auto diags = DescribeGraph(specs, env.options, described);
      EXPECT_EQ(has_reader_limit_error(diags), readers == MAX_READERS)
          << "readers=" << readers;
    }
  }

  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.max_restarts = 2;
  const std::string hw_runs = env.file("hw_runs");
  const std::string crash_run1 = env.file("crash1");
  env.SetDescribedStub("hardware_node", bridge_desc,
                       "echo $$ >> '" + hw_runs + "'\n" +
                           testing::CountLines("runs", hw_runs) +
                           "if [ \"$runs\" -eq 1 ]; then\n"
                           "  while [ ! -e '" +
                           crash_run1 +
                           "' ]; do sleep 0.01; done\n"
                           "  exit 1\n"
                           "fi\nexec sleep 86400\n");
  env.SetStubs({"alpha", "beta"}, "exec sleep 86400\n");

  const std::string talos_log = env.talos_log_path();
  const std::string live = env.manifest_path();
  const std::uint16_t wrong_version =
      static_cast<std::uint16_t>(talos::protocol::kProtocolVersion - 1);
  const std::string needle = "reports hardware protocol " +
                             std::to_string(wrong_version) + " on /hw/status";
  const auto count_warnings = [&] {
    const std::string text = ReadIfExists(talos_log);
    std::size_t count = 0;
    for (std::size_t at = text.find(needle); at != std::string::npos;
         at = text.find(needle, at + needle.size())) {
      ++count;
    }
    return count;
  };

  testing::SupervisionPasses passes;
  bool warned_run1 = false;
  std::size_t count_after_extra_publishes = 0;
  bool warned_run2 = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] { return ReadLines(hw_runs).size() == 1; })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    RTMSQueue status_pub{bridge::topics::kStatus,
                         sizeof(bridge::BridgeStatus),
                         alignof(bridge::BridgeStatus),
                         status_schema,
                         MAX_SLOTS,
                         RTMSOptions{.publisher = true}};
    bridge::BridgeStatus msg{};
    msg.mutate_protocol_version_id(wrong_version);
    const auto payload = std::as_bytes(std::span{&msg, 1});
    status_pub.write(payload);
    SupervisionWakeup::Wake();
    warned_run1 = WaitFor(stop, [&] { return count_warnings() == 1; });
    if (warned_run1) {
      status_pub.write(payload);
      status_pub.write(payload);
      if (!ObserveTwoPasses(stop, passes)) {
        ADD_FAILURE() << "no two supervision passes after extra publishes";
      }
      count_after_extra_publishes = count_warnings();

      WriteTextFile(crash_run1, "");
      if (WaitFor(stop, [&] { return ReadLines(hw_runs).size() == 2; })) {
        (void)WaitFor(stop, [&] {
          return ManifestRuns(ReadIfExists(live), "hardware_node").size() == 2;
        });
        status_pub.write(payload);
        SupervisionWakeup::Wake();
        warned_run2 = WaitFor(stop, [&] { return count_warnings() == 2; });
      }
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  EXPECT_TRUE(warned_run1) << env.talos_log();
  EXPECT_EQ(count_after_extra_publishes, 1u) << env.talos_log();
  EXPECT_TRUE(warned_run2) << env.talos_log();
  EXPECT_EQ(count_warnings(), 2u) << env.talos_log();
  const auto pids = ReadLines(hw_runs);
  ASSERT_EQ(pids.size(), 2u);
  const std::string log_text = env.talos_log();
  EXPECT_NE(log_text.find("hardware_node (pid " + pids[0] + ") " + needle),
            std::string::npos);
  EXPECT_NE(log_text.find("hardware_node (pid " + pids[1] + ") " + needle),
            std::string::npos);
}

// REQ-RT-09, REQ-OPS-18
TEST(Supervision, LateRingLockRefusalWarnsAndMergesIntoManifest) {
  {
    const std::string reg_path =
        "/late_rt_test_" + std::to_string(GenerateSessionId()) + ".reg";
    introspect::RegistryMapping::unlink(reg_path);
    {
      introspect::NodeRegistration reg{{.name = "alpha", .session_id = 1},
                                       reg_path};
      auto reader = introspect::RegistryReader::open(reg_path);
      ASSERT_TRUE(reader.has_value());
      reg.note_realtime_refused(process::kStepRingLock);
      EXPECT_EQ(reader->nodes().front().realtime(), std::nullopt);
      reg.set_realtime({.tier = process::LoopTier::kControl,
                        .requested = false,
                        .refused = 0});
      reg.note_realtime_refused(process::kStepRingLock);
      ASSERT_TRUE(reader->nodes().front().realtime().has_value());
      EXPECT_EQ(reader->nodes().front().realtime()->refused, 0u);
    }
    introspect::RegistryMapping::unlink(reg_path);
    {
      introspect::NodeRegistration reg{{.name = "alpha", .session_id = 2},
                                       reg_path};
      auto reader = introspect::RegistryReader::open(reg_path);
      ASSERT_TRUE(reader.has_value());
      reg.set_realtime({.tier = process::LoopTier::kControl,
                        .requested = true,
                        .refused = process::kStepStackLock});
      reg.note_realtime_refused(process::kStepRingLock);
      const auto rt = reader->nodes().front().realtime();
      ASSERT_TRUE(rt.has_value());
      EXPECT_EQ(rt->grant(), process::RealtimeGrant::kPartial);
      EXPECT_EQ(rt->refused, process::kStepStackLock | process::kStepRingLock);
    }
    introspect::RegistryMapping::unlink(reg_path);
  }

  SupervisionEnv env;
  env.options.duration_s = kHangSeconds;
  env.options.max_restarts = 0;
  env.UseHealthyRegisteringNodes();

  const std::string live = env.manifest_path();
  const uint64_t session = env.options.session_id;
  const auto set_member_flags = [&](std::string_view name, uint32_t bits) {
    introspect::RegistryMapping mapping{introspect::kRegistryPath,
                                        /*read_only=*/false};
    for (auto& row : mapping.header()->nodes) {
      if (row.state.load(std::memory_order_acquire) !=
          static_cast<uint64_t>(introspect::SlotState::ACTIVE)) {
        continue;
      }
      if (row.session_id == session &&
          introspect::read_name(row.name, introspect::kMaxNameBytes) == name) {
        row.flags.fetch_or(bits, std::memory_order_release);
        return true;
      }
    }
    return false;
  };

  bool initial_seen = false;
  bool late_seen = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] {
          return Registered("hardware_node", session) &&
                 Registered("alpha", session) && Registered("beta", session);
        })) {
      ::kill(::getpid(), SIGTERM);
      return;
    }
    set_member_flags("hardware_node", introspect::RealtimeFlags(
                                          {.tier = process::LoopTier::kBridge,
                                           .requested = true,
                                           .refused = 0}));
    set_member_flags(
        "alpha", introspect::RealtimeFlags({.tier = process::LoopTier::kControl,
                                            .requested = true,
                                            .refused = 0}));
    set_member_flags("beta", introspect::RealtimeFlags(
                                 {.tier = process::LoopTier::kControl,
                                  .requested = true,
                                  .refused = process::kStepStackLock}));
    SupervisionWakeup::Wake();
    initial_seen = WaitFor(stop, [&] {
      const std::string m = ReadIfExists(live);
      return ManifestEntry(m, "hardware_node").find("\"realtime\": \"full\"") !=
                 std::string::npos &&
             ManifestEntry(m, "alpha").find("\"realtime\": \"full\"") !=
                 std::string::npos &&
             ManifestEntry(m, "beta").find(
                 "\"realtime_refused\": \"stack mlock\"") != std::string::npos;
    });
    if (initial_seen) {
      const uint32_t late_ring = static_cast<uint32_t>(process::kStepRingLock)
                                 << (introspect::kFlagRealtimeShift + 3);
      set_member_flags("alpha", late_ring);
      set_member_flags("beta", late_ring);
      SupervisionWakeup::Wake();
      late_seen = WaitFor(stop, [&] {
        const std::string m = ReadIfExists(live);
        return ManifestEntry(m, "alpha")
                       .find("\"realtime_refused\": \"ring mlock\"") !=
                   std::string::npos &&
               ManifestEntry(m, "beta").find(
                   "\"realtime_refused\": \"ring mlock, stack mlock\"") !=
                   std::string::npos;
      });
      set_member_flags("hardware_node", late_ring);
    }
    ::kill(::getpid(), SIGTERM);
  }};

  EXPECT_EQ(env.Run(), 0);
  driver.join();
  ASSERT_TRUE(initial_seen);
  ASSERT_TRUE(late_seen);

  const std::string manifest = env.manifest();
  const std::string log_text = env.talos_log();
  const auto expect_partial = [&](const char* name, std::string_view refused) {
    const std::string entry = ManifestEntry(manifest, name);
    EXPECT_NE(entry.find("\"realtime\": \"partial\""), std::string::npos)
        << entry;
    EXPECT_NE(
        entry.find("\"realtime_refused\": \"" + std::string{refused} + "\""),
        std::string::npos)
        << entry;
  };
  expect_partial("alpha", "ring mlock");
  expect_partial("beta", "ring mlock, stack mlock");
  expect_partial("hardware_node", "ring mlock");
  EXPECT_NE(log_text.find("alpha (pid "), std::string::npos) << log_text;
  EXPECT_NE(log_text.find("partial (ring mlock)"), std::string::npos)
      << log_text;
  EXPECT_NE(log_text.find("partial (ring mlock, stack mlock)"),
            std::string::npos)
      << log_text;
}

}  // namespace
}  // namespace talos::launcher
