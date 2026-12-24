#include "talOS/launcher/launcher.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <sstream>
#include <stop_token>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/launcher_process_test_support.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/launcher/log_merge.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/test_support.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::BridgeDescribeThen;
using ::talos::launcher::testing::DescribingStub;
using ::talos::launcher::testing::Endpoint;
using ::talos::launcher::testing::EntryInteger;
using ::talos::launcher::testing::FixtureTomlText;
using ::talos::launcher::testing::ForkLauncher;
using ::talos::launcher::testing::kHang;
using ::talos::launcher::testing::kStubThatHangsOnDescribe;
using ::talos::launcher::testing::LoadManifestJson;
using ::talos::launcher::testing::ManifestNode;
using ::talos::launcher::testing::ManifestRuns;
using ::talos::launcher::testing::NodeDescribeThenSleep;
using ::talos::launcher::testing::ReadIfExists;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::SessionEnv;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::launcher::testing::WriteTestLog;
using ::talos::testing::ReadTextFile;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

// Polls `done()` until it holds, `stop` is requested, or `kHang` elapses.
[[nodiscard]] bool WaitFor(const std::stop_token& stop,
                           const std::function<bool()>& done) {
  const auto give_up = std::chrono::steady_clock::now() + kHang;
  while (!stop.stop_requested() && !done() &&
         std::chrono::steady_clock::now() < give_up) {
    std::this_thread::sleep_for(std::chrono::milliseconds{2});
  }
  return !stop.stop_requested() && done();
}

void WriteGappedAlphaLog(const std::string& path, bool with_gap) {
  event::log::LogWriter writer{
      path, "alpha",
      event::log::LogWriterOptions{with_gap ? std::size_t{512} : 4096, 1,
                                   /*background=*/false}};
  writer.start({}, {});
  const std::vector<std::byte> small(16, std::byte{1});
  const std::vector<std::byte> oversized(1024, std::byte{1});
  const uint64_t n = with_gap ? 3u : 2u;
  for (uint64_t d = 1; d <= n; ++d) {
    event::Context ctx{};
    ctx.kind = event::EventKind::TIMER;
    ctx.dispatch_index = d;
    writer.dispatch(ctx, (with_gap && d == 2) ? oversized : small);
  }
  writer.flush();
  ASSERT_EQ(writer.gaps(), with_gap ? 1u : 0u);
}

TEST(LauncherTest, SessionIdGenerationIsUniqueAndNonZero) {
  const uint64_t id1 = GenerateSessionId();
  const uint64_t id2 = GenerateSessionId();
  const uint64_t id3 = GenerateSessionId();
  EXPECT_NE(id1, 0u);
  EXPECT_NE(id2, 0u);
  EXPECT_NE(id3, 0u);
  EXPECT_NE(id1, id2);
  EXPECT_NE(id2, id3);
  EXPECT_NE(id1, id3);
}

TEST(LauncherTest, SimGatewayComesFromRobotConfigNotTheFramework) {
  LauncherOptions options;
  options.simulation = true;
  options.start_sim_gateway = true;
  const auto count_gw = [](const std::vector<NodeSpec>& nodes) {
    return std::count_if(nodes.begin(), nodes.end(), [](const NodeSpec& n) {
      return n.name == "sim_gateway";
    });
  };
  EXPECT_EQ(count_gw(DiscoverNodes(
                config::ParseRobotConfigString(FixtureTomlText()), options)),
            1);
  EXPECT_EQ(
      count_gw(DiscoverNodes(
          config::ParseRobotConfigString(testing::kFixtureToml), options)),
      0);
}

// REQ-OPS-30: the flag alone decides; --sim does not.
TEST(LauncherTest, StudioBridgeNeedsOnlyTheFlag) {
  const auto robot = config::ParseRobotConfigString(FixtureTomlText());
  const auto has_bridge = [](const std::vector<NodeSpec>& nodes) {
    return std::count_if(nodes.begin(), nodes.end(), [](const NodeSpec& n) {
      return n.name == "studio_bridge";
    });
  };
  for (const bool simulation : {false, true}) {
    LauncherOptions no_flag;
    no_flag.simulation = simulation;
    EXPECT_EQ(has_bridge(DiscoverNodes(robot, no_flag)), 0)
        << "simulation=" << simulation;

    LauncherOptions flag;
    flag.simulation = simulation;
    flag.start_studio_bridge = true;
    const auto nodes = DiscoverNodes(robot, flag);
    ASSERT_EQ(has_bridge(nodes), 1) << "simulation=" << simulation;
    for (const auto& n : nodes) {
      if (n.name == "studio_bridge") {
        EXPECT_EQ(n.target, "//studio/bridge:studio_bridge");
      }
    }
  }
}

TEST(LauncherTest, StudioBridgeWatchTopicFollowsDescribe) {
  config::RobotConfig robot;
  NodeDescription bridge;
  bridge.roster_name = "studio_bridge";
  bridge.answered = true;
  bridge.declared.name = "studio_bridge";
  EXPECT_EQ(StudioBridgeWatchTopic(bridge, robot), "/talos/telemetry");
  robot.studio.topic = "/config/telemetry";
  EXPECT_EQ(StudioBridgeWatchTopic(bridge, robot), "/config/telemetry");
  bridge.declared.sources.push_back(Watcher("/custom/telemetry", 48));
  EXPECT_EQ(StudioBridgeWatchTopic(bridge, robot), "/custom/telemetry");
}

TEST(LauncherTest, NumericParametersWithoutAUnitSuffixAreWarned) {
  config::RobotConfig robot;
  talos::config::MutableTomlData(robot) = toml::parse(R"(
[subsystems.shooter]
period_us = 5000
gain = 0.5
tolerance_rot = 0.1
gains = [1, 2.5]
offsets_m = [0.1]
label = "x"
enabled = true
names = ["a"]
[subsystems.shooter.motors.flywheel]
can_id = 3
inverted_count = 1
wobble = 2

[subsystems.intake]
speed_rps = 40.0
)");
  const auto findings = LintParameterUnits(robot);
  ASSERT_EQ(findings.size(), 1u);
  EXPECT_EQ(findings[0].severity, introspect::naming::Severity::WARNING);
  EXPECT_EQ(findings[0].subject, "shooter");
}

// REQ-CONTRACT-10
TEST(LauncherTest, ASubsystemKeyNoNodeReadsIsAnErrorNamingTheNearestReadKey) {
  constexpr std::string_view kToml = R"(
[subsystems.elevator]
node = "//e:elevator"
period_us = 10000
homing_vv = -3.0
tolerance_rot = 0.1
names = ["a", "b"]
recording = false
count = 5
[subsystems.elevator.detector]
sigma = 0.0
[subsystems.elevator.routine.none]
[subsystems.elevator.motors.lift]
can_id = 2
[[subsystems.elevator.geometry.modules]]
x_m = 1.0

[subsystems.drivetrain]
node = "//d:drivetrain"
offset_m = 0.5
)";
  ScopedTempDir dir;
  const std::string path = dir.write("parameter_keys.toml", kToml).string();
  config::RobotConfig robot;
  talos::config::MutableTomlData(robot) = toml::parse(kToml);

  NodeDescription elevator{.roster_name = "elevator", .answered = true};
  elevator.declared.params = {{"elevator", "homing_v"},
                              {"elevator", "tolerance_rot"},
                              {"elevator", "names[1]"},
                              {"elevator", "recording.enabled"},
                              {"elevator", "count[1]"},
                              {"elevator", "detector.sigma"},
                              {"elevator", "routine.none.speed_rps"},
                              {"elevator", "geometry.modules[0].x_m"},
                              {"drivetrain", "offset_m"}};
  NodeDescription drivetrain{.roster_name = "drivetrain", .answered = true};
  drivetrain.declared.params.emplace();
  const NodeDescription bridge{.roster_name = std::string{kHardwareNodeName},
                               .answered = true};

  const auto subjects = [](const std::vector<naming::Diagnostic>& findings) {
    std::vector<std::string> keys;
    for (const auto& finding : findings) {
      const auto begin = finding.message.find('\'') + 1;
      keys.push_back(finding.message.substr(
          begin, finding.message.find('\'', begin) - begin));
    }
    return keys;
  };
  const auto findings =
      LintParameterKeys(robot, {elevator, drivetrain, bridge}, path);
  EXPECT_EQ(subjects(findings),
            (std::vector<std::string>{"count", "homing_vv", "recording"}));
  for (const auto& finding : findings) {
    EXPECT_EQ(finding.severity, naming::Severity::ERROR) << finding.message;
    EXPECT_EQ(finding.subject, "elevator");
  }
  ASSERT_EQ(findings.size(), 3u);
  const std::string& typo = findings[1].message;
  EXPECT_NE(typo.find("'homing_vv' (" + path + ")"), std::string::npos) << typo;
  EXPECT_NE(typo.find("did you mean 'homing_v'?"), std::string::npos) << typo;

  drivetrain.answered = false;
  drivetrain.declared.params.reset();
  const auto failed = LintParameterKeys(robot, {elevator, drivetrain}, path);
  ASSERT_EQ(subjects(failed),
            (std::vector<std::string>{"count", "homing_vv", "recording"}));
  EXPECT_EQ(failed[0].severity, naming::Severity::ERROR);
  EXPECT_NE(failed[0].message.find("drivetrain did not answer"),
            std::string::npos)
      << failed[0].message;

  drivetrain.answered = true;
  const auto unsure = LintParameterKeys(robot, {elevator, drivetrain}, path);
  ASSERT_EQ(unsure.size(), 4u);
  for (const auto& finding : unsure) {
    EXPECT_EQ(finding.severity, finding.subject == "drivetrain"
                                    ? naming::Severity::WARNING
                                    : naming::Severity::ERROR)
        << finding.message;
  }
}

TEST(LauncherTest, DescribeDeadlineAppliesAfterStdoutCloses) {
  ScopedTempDir dir;
  const std::string closed = dir.file("closed_marker").string();
  const std::string binary =
      WriteStub(dir, "closed_stdout.sh",
                "#!/bin/sh\nexec 1>&-\n: > '" + closed + "'\nexec sleep 60\n");
  introspect::Description description;
  std::string error;
  const auto started = std::chrono::steady_clock::now();
  EXPECT_FALSE(ProbeDescribe({binary, "--describe"},
                             std::chrono::milliseconds{1000}, description,
                             error));
  const auto elapsed = std::chrono::steady_clock::now() - started;
  EXPECT_TRUE(std::filesystem::exists(closed))
      << "probe timed out before child closed stdout";
  EXPECT_LT(elapsed, kHang);
}

TEST(LauncherTest, DescribeOutputIsBounded) {
  ScopedTempDir dir;
  const std::string binary = WriteStub(
      dir, "excess_output.sh",
      "#!/bin/sh\nexec dd if=/dev/zero bs=4096 count=1025 2>/dev/null\n");
  introspect::Description description;
  std::string error;
  EXPECT_FALSE(
      ProbeDescribe({binary, "--describe"}, kHang, description, error));
  EXPECT_NE(error.find("exceeds"), std::string::npos) << error;
}

// REQ-OPS-09, REQ-SAFE-29
TEST(TrimRunLogs, DeletesEvenWhenItsMarkerCannotBeMade) {
  ScopedTempDir dir;
  const std::string first =
      dir.write("alpha.tlog", std::string(600, 'a')).string();
  const std::string second =
      dir.write("alpha.restart1.tlog", std::string(400, 'b')).string();
  std::filesystem::create_symlink(dir.file("missing/capped"),
                                  event::log::CappedMarkerPath(first));
  EXPECT_TRUE(TrimRunLogs({first, second}, 1000, 500))
      << "a run that lost a file was not reported capped";
  EXPECT_FALSE(std::filesystem::exists(first))
      << "the trim kept a file it had no marker for, on a full disk";
  EXPECT_TRUE(std::filesystem::exists(second));
}

// REQ-OPS-09
TEST(LauncherTest, RestartSharesByteBudgetAndManifestEnospcDoesNotStopIt) {
  SessionEnv env{/*session_id=*/12345};
  env.SetConfig("log_max_bytes = 1200\n");
  env.options.simulation = true;
  env.options.duration_s = static_cast<int>(kHang.count());
  const std::string attempts = env.dir.file("attempts").string();
  const std::string alpha_body =
      "log=''\ncap=''\n"
      "while [ $# -gt 0 ]; do\n"
      " case \"$1\" in\n"
      " --log) shift; log=\"$1\" ;;\n"
      " --log-max-bytes) shift; cap=\"$1\" ;;\n"
      " esac\n shift\n done\n"
      "echo \"$cap\" >> '" +
      attempts +
      "'\n"
      "[ -n \"$cap\" ] || exit 2\n" +
      testing::CountLines("runs", attempts) +
      "if [ \"$runs\" -eq 1 ]; then\n"
      " dd if=/dev/zero of=\"$log\" bs=1 count=100 2>/dev/null\n"
      " until ln -s /dev/full '" +
      env.out_dir +
      "/manifest.json.tmp' 2>/dev/null; do sleep 0.01; done\n"
      " exit 1\nfi\n"
      "if [ \"$runs\" -eq 2 ]; then\n"
      " dd if=/dev/zero of=\"$log\" bs=1 count=\"$cap\" 2>/dev/null\n"
      " exit 1\nfi\n"
      "exec sleep 30\n";
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "alpha_b.sh",
                DescribingStub("alpha", "//example/alpha:node",
                               {Sender("/alpha/state")}, alpha_body));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_b.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node",
                                      {Watcher("/alpha/state")}, 30));
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      WriteStub(env.dir, "hw_b.sh",
                NodeDescribeThenSleep("hardware_node",
                                      "//talOS/bridge:hardware_node", {}, 30));

  std::jthread stopper{[&](const std::stop_token& stop) {
    if (WaitFor(stop, [&] {
          const std::string caps = ReadIfExists(attempts);
          return std::count(caps.begin(), caps.end(), '\n') >= 3;
        })) {
      ::kill(::getpid(), SIGTERM);
    }
  }};
  Launcher{env.options}.Run();
  stopper.request_stop();

  std::istringstream caps{ReadTextFile(attempts)};
  uint64_t first = 0;
  uint64_t second = 0;
  uint64_t third = 0;
  ASSERT_TRUE(caps >> first >> second >> third);
  EXPECT_GT(first, 200u);
  EXPECT_EQ(second, first / 2);
  EXPECT_EQ(third, first / 2);
  EXPECT_FALSE(std::filesystem::exists(env.out_dir + "/alpha.tlog"));
  EXPECT_TRUE(std::filesystem::exists(env.out_dir + "/alpha.tlog.capped"));
  EXPECT_TRUE(std::filesystem::exists(env.out_dir + "/alpha.restart1.tlog"));
  const nlohmann::json manifest = LoadManifestJson(env.out_dir);
  const auto* alpha = ManifestNode(manifest, "alpha");
  ASSERT_NE(alpha, nullptr) << manifest.dump(2);
  EXPECT_EQ(EntryInteger(*alpha, "restart_count"), 2);
  EXPECT_TRUE(alpha->value("log_capped", false));
}

// REQ-OPS-30
// REQ-DEV-51
TEST(LauncherTest, DurationDeadlineIsNotDelayedByFailingBridge) {
  SessionEnv env{0xDEAD1100ULL,
                 NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                       {Sender("/alpha/state")}, 30),
                 NodeDescribeThenSleep("beta", "//example/beta:node",
                                       {Watcher("/alpha/state")}, 30)};
  env.options.simulation = true;
  env.options.start_studio_bridge = true;
  env.options.duration_s = 1;
  env.options.heartbeat_startup_grace_ms = 60000;
  testing::SteppedClock clock;
  const SupervisionTime start = clock.Freeze();
  env.options.supervision_clock = clock.clock();
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "bridge.sh", BridgeDescribeThen("exit 1\n"));

  const std::string live = env.out_dir + "/manifest.json";
  bool advanced = false;
  std::jthread driver{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    if (!WaitFor(stop, [&] {
          const std::string manifest = ReadIfExists(live);
          const std::size_t bridge =
              manifest.find("\"name\": \"studio_bridge\"");
          if (bridge == std::string::npos ||
              manifest.find("\n  \"end_wall_ns\": 0,") == std::string::npos) {
            return false;
          }
          const std::string entry = manifest.substr(
              bridge, manifest.find("\"runs\": [", bridge) - bridge);
          return entry.find("\"exit_code\": 1") != std::string::npos;
        })) {
      return;
    }
    advanced = true;
    clock.HoldAt(start + std::chrono::seconds{env.options.duration_s});
  }};

  const auto started = std::chrono::steady_clock::now();
  Launcher{env.options}.Run();
  const auto elapsed = std::chrono::steady_clock::now() - started;
  driver.request_stop();
  driver.join();

  EXPECT_TRUE(advanced) << "studio_bridge never recorded its failing run";
  EXPECT_LT(elapsed, kHang);
  const nlohmann::json manifest = LoadManifestJson(env.out_dir);
  const auto* bridge = ManifestNode(manifest, "studio_bridge");
  ASSERT_NE(bridge, nullptr) << manifest.dump(2);
  EXPECT_TRUE(bridge->value("recorder_failed", false));
  EXPECT_FALSE(manifest.contains("field"));
}

// REQ-OPS-52
TEST(LauncherTest, ALogWithAGapMarksTheMemberAtShutdown) {
  SessionEnv env{0x6A9};
  const std::string gapped = env.dir.file("source.tlog").string();
  const std::string restarted = env.dir.file("restarted").string();
  WriteGappedAlphaLog(gapped, /*with_gap=*/true);

  env.options.simulation = true;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.heartbeat_startup_grace_ms = 60000;
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_gap.sh",
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")},
                     "while [ $# -gt 0 ]; do\n"
                     " [ \"$1\" = --log ] && { shift; log=\"$1\"; cp '" +
                         gapped +
                         "' \"$1\"; }\n"
                         " shift\n done\n"
                         "case \"$log\" in *.restart*) : > '" +
                         restarted +
                         "'; exec sleep 30 ;; esac\n"
                         "exit 1\n"));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_gap.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node",
                                      {Watcher("/alpha/state")}, 30));
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      WriteStub(env.dir, "hw_gap.sh",
                NodeDescribeThenSleep("hardware_node",
                                      "//talOS/bridge:hardware_node", {}, 30));

  bool saw_restart = false;
  std::jthread stopper{[&](const std::stop_token& stop) {
    saw_restart =
        WaitFor(stop, [&] { return std::filesystem::exists(restarted); });
    if (saw_restart) ::kill(::getpid(), SIGTERM);
  }};
  ::testing::internal::CaptureStderr();
  Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  stopper.request_stop();
  stopper.join();
  EXPECT_TRUE(saw_restart) << "alpha's restart never wrote its gapped log";

  const nlohmann::json manifest = LoadManifestJson(env.out_dir);
  const auto* alpha = ManifestNode(manifest, "alpha");
  const auto* beta = ManifestNode(manifest, "beta");
  ASSERT_NE(alpha, nullptr);
  ASSERT_NE(beta, nullptr);
  EXPECT_TRUE(alpha->value("log_gap", false));
  EXPECT_TRUE(alpha->value("recorder_failed", false));
  EXPECT_FALSE(beta->value("log_gap", true));

  std::vector<std::string> named;
  std::istringstream text{stderr_text};
  for (std::string line; std::getline(text, line);) {
    if (line.find("alpha event log") != std::string::npos &&
        line.find("lost records") != std::string::npos) {
      const std::size_t at = line.find("/alpha.");
      named.push_back(at == std::string::npos
                          ? line
                          : line.substr(at + 1, line.find(' ', at) - at - 1));
    }
  }
  std::sort(named.begin(), named.end());
  EXPECT_EQ(named,
            (std::vector<std::string>{"alpha.restart1.tlog", "alpha.tlog"}))
      << stderr_text;
}

// REQ-OPS-52
TEST(LauncherTest, ARotatedSegmentWithAGapMarksTheMemberAtShutdown) {
  SessionEnv env{0x6AA};
  const std::string gapped = env.dir.file("gapped.tlog").string();
  const std::string clean = env.dir.file("clean.tlog").string();
  WriteGappedAlphaLog(gapped, /*with_gap=*/true);
  WriteGappedAlphaLog(clean, /*with_gap=*/false);

  env.options.simulation = true;
  env.options.max_restarts = 0;
  env.options.heartbeat_startup_grace_ms = 60000;
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_rot.sh",
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")},
                     "while [ $# -gt 0 ]; do\n"
                     "  if [ \"$1\" = --log ]; then\n"
                     "    shift\n"
                     "    cp '" +
                         gapped +
                         "' \"${1%.tlog}.segment0.tlog\"\n"
                         "    cp '" +
                         clean +
                         "' \"$1\"\n"
                         "  fi\n"
                         "  shift\n"
                         "done\n"
                         "exit 0\n"));
  env.options.binary_overrides["//example/beta:node"] = WriteStub(
      env.dir, "beta_rot.sh",
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")}));

  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();

  ASSERT_TRUE(std::filesystem::exists(env.out_dir + "/alpha.segment0.tlog"));
  ASSERT_TRUE(std::filesystem::exists(env.out_dir + "/alpha.tlog"));
  const nlohmann::json manifest = LoadManifestJson(env.out_dir);
  const auto* alpha = ManifestNode(manifest, "alpha");
  const auto* beta = ManifestNode(manifest, "beta");
  ASSERT_NE(alpha, nullptr);
  ASSERT_NE(beta, nullptr);
  EXPECT_TRUE(alpha->value("log_gap", false));
  EXPECT_TRUE(alpha->value("recorder_failed", false));
  EXPECT_FALSE(beta->value("log_gap", true));

  bool found_stderr_line = false;
  std::istringstream lines{stderr_text};
  for (std::string line; std::getline(lines, line);) {
    if (line.find("alpha") != std::string::npos &&
        line.find("alpha.tlog") != std::string::npos &&
        line.find("lost records") != std::string::npos) {
      found_stderr_line = true;
      break;
    }
  }
  EXPECT_TRUE(found_stderr_line) << stderr_text;
}

TEST(LauncherTest, ShutdownKillsChildrenIgnoringInterrupt) {
  SessionEnv env{0xDEAD2200ULL};
  const std::string trapped = env.dir.file("trapped").string();
  env.options.simulation = true;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.heartbeat_startup_grace_ms = 60000;
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      WriteStub(env.dir, "hw_ig.sh",
                NodeDescribeThenSleep("hardware_node",
                                      "//talOS/bridge:hardware_node", {}, 30));
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_ig.sh",
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")},
                     "trap '' INT\n: > '" + trapped + "'\nexec sleep 30\n"));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_ig.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node",
                                      {Watcher("/alpha/state")}, 30));

  const std::string live = env.out_dir + "/manifest.json";
  const auto runs_of = [](const std::string& manifest, std::string_view name) {
    const auto at = manifest.find("\"name\": \"" + std::string{name} + "\"");
    if (at == std::string::npos) return std::string{};
    const auto runs = manifest.find("\"runs\": [", at);
    if (runs == std::string::npos) return std::string{};
    return manifest.substr(runs, manifest.find(']', runs) - runs);
  };
  testing::SupervisionPasses passes;
  bool beta_stopped = false;
  bool held_short = false;
  int64_t short_of_timeout_ns = 0;
  bool late = false;
  std::jthread stopper{[&](const std::stop_token& stop) {
    const testing::SteppedClock::ReleaseOnExit release{clock};
    const auto passes_from_now = [&](uint64_t count) {
      const uint64_t until = passes.Started() + count;
      return WaitFor(stop, [&] { return passes.Started() >= until; });
    };
    if (!WaitFor(stop, [&] {
          return std::filesystem::exists(trapped) &&
                 runs_of(ReadIfExists(live), "beta")
                         .find("\"reason\": \"running\"") != std::string::npos;
        })) {
      return;
    }
    const SupervisionTime stopped_at = clock.Freeze();
    ::kill(::getpid(), SIGTERM);
    beta_stopped = WaitFor(stop, [&] {
      const std::string manifest = ReadIfExists(live);
      return runs_of(manifest, "beta").find("\"reason\": \"stop\"") !=
                 std::string::npos &&
             runs_of(manifest, "hardware_node").find("\"reason\": \"stop\"") !=
                 std::string::npos;
    });
    if (!beta_stopped) return;
    clock.HoldAt(stopped_at + kStopTimeout - std::chrono::milliseconds{100});
    held_short = passes_from_now(4);
    if (!held_short) return;
    short_of_timeout_ns = WallClockNanos();
    clock.HoldAt(stopped_at + kStopTimeout);
    late = passes_from_now(4);
  }};
  const auto started = std::chrono::steady_clock::now();
  EXPECT_EQ(Launcher{env.options}.Run(), -1);
  const auto elapsed = std::chrono::steady_clock::now() - started;
  stopper.request_stop();
  stopper.join();

  EXPECT_LT(elapsed, kHang);
  ASSERT_TRUE(beta_stopped) << "the stop's SIGINT ended no peer";
  ASSERT_TRUE(held_short) << "alpha was killed before the stop timeout";
  EXPECT_FALSE(late)
      << "alpha was not killed once the clock reached the stop timeout";
  const nlohmann::json runs =
      ManifestRuns(LoadManifestJson(env.out_dir), "alpha");
  ASSERT_EQ(runs.size(), 1u) << runs.dump(2);
  EXPECT_EQ(EntryInteger(runs[0], "exit_signal"), 9);
  EXPECT_EQ(runs[0].value("reason", ""), "stop_timeout");
  EXPECT_GE(EntryInteger(runs[0], "end_wall_ns").value_or(0),
            short_of_timeout_ns)
      << runs.dump(2);
}

// REQ-OPS-30, REQ-OPS-16, REQ-DEV-51
TEST(LauncherTest, StableBridgeJoinsDeployedSessionUntilDeadline) {
  SessionEnv env{0x57AB1EULL,
                 NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                       {Sender("/alpha/state")}, 30),
                 NodeDescribeThenSleep("beta", "//example/beta:node",
                                       {Watcher("/alpha/state")}, 30)};
  env.options.start_studio_bridge = true;
  env.options.duration_s = 3;
  env.options.heartbeat_startup_grace_ms = 60000;
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  std::string toml = FixtureTomlText();
  const std::string_view old_period = "period_us = 5000\n";
  const std::size_t pos = toml.find(old_period);
  ASSERT_NE(pos, std::string::npos);
  toml.replace(pos, old_period.size(),
               "period_us = 4000\ncommand_timeout_us = 120000\n");
  toml.insert(0, "[field]\nlength_m = 16.5\nwidth_m = 8.25\n");
  env.options.config_path = env.dir.write("stable.toml", toml).string();
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "bridge_st.sh", BridgeDescribeThen("exec sleep 30\n"));

  const auto bridge_spawned = [](const std::string& manifest) {
    const auto bridge = manifest.find("\"name\": \"studio_bridge\"");
    const auto runs = manifest.find("\"runs\": [", bridge);
    return bridge != std::string::npos && runs != std::string::npos &&
           manifest.find("\n  \"end_wall_ns\": 0,") != std::string::npos &&
           manifest.find("{\"pid\": ", runs) < manifest.find(']', runs) &&
           manifest.find("{\"pid\": -1", runs) > manifest.find(']', runs);
  };
  bool advanced = false;
  std::jthread advance{[&](const std::stop_token& stop) {
    if (!WaitFor(stop, [&] { return bridge_spawned(env.manifest_text()); })) {
      return;
    }
    advanced = true;
    clock.Advance(std::chrono::seconds{env.options.duration_s});
  }};

  const auto started = std::chrono::steady_clock::now();
  Launcher{env.options}.Run();
  const auto elapsed = std::chrono::steady_clock::now() - started;
  advance.request_stop();
  advance.join();

  EXPECT_TRUE(advanced) << "the bridge never spawned";
  EXPECT_LT(elapsed, kHang);
  ASSERT_TRUE(env.has_manifest());
  const std::string manifest = env.manifest_text();
  EXPECT_NE(manifest.find("\"simulation\": false,\n"
                          "  \"period_us\": 4000,\n"
                          "  \"command_timeout_us\": 120000,\n"
                          "  \"field\": {\"length_m\": 16.5, "
                          "\"width_m\": 8.25},\n"),
            std::string::npos)
      << manifest;
  const nlohmann::json runs =
      ManifestRuns(LoadManifestJson(env.out_dir), "studio_bridge");
  ASSERT_FALSE(runs.empty()) << manifest;
  EXPECT_GT(EntryInteger(runs[0], "pid").value_or(-1), 0) << manifest;
  EXPECT_EQ(manifest.find("\"recorder_failed\": true"), std::string::npos)
      << manifest;
}

// REQ-OPS-30, REQ-OPS-06
TEST(LauncherTest, StudioBridgeEndingNeverSetsTheSessionStatus) {
  struct Row {
    const char* name;
    bool crashes;
    const char* recorded;
  };
  for (const Row row : {Row{"ignores the stop", false, "\"exit_signal\": 9,"},
                        Row{"crashed", true, "\"exit_code\": 3,"}}) {
    SCOPED_TRACE(row.name);
    SessionEnv env{0xB51A7ULL,
                   NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                         {Sender("/alpha/state")}, 30),
                   NodeDescribeThenSleep("beta", "//example/beta:node",
                                         {Watcher("/alpha/state")}, 30)};
    const std::string ready = env.dir.file("ready").string();
    const std::string crash = env.dir.file("crash").string();
    env.options.start_studio_bridge = true;
    env.options.duration_s = static_cast<int>(kHang.count());
    env.options.heartbeat_startup_grace_ms = 60000;
    testing::SteppedClock clock;
    env.options.supervision_clock = clock.clock();
    env.options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteStub(env.dir, "hw_s.sh",
                  NodeDescribeThenSleep(
                      "hardware_node", "//talOS/bridge:hardware_node", {}, 30));
    env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
        env.dir, "bridge_s.sh",
        BridgeDescribeThen(
            row.crashes ? ": > '" + ready + "'\nwhile [ ! -e '" + crash +
                              "' ]; do sleep 0.01; done\nexit 3\n"
                        : "trap '' INT\n: > '" + ready + "'\nexec sleep 30\n"));

    const auto bridge_entry = [](const std::string& manifest) {
      const auto at = manifest.find("\"name\": \"studio_bridge\"");
      if (at == std::string::npos) return std::string{};
      return manifest.substr(at, manifest.find("\"name\": ", at + 1) - at);
    };
    testing::SupervisionPasses passes;
    bool stopped = false;
    std::jthread stopper{[&](const std::stop_token& stop) {
      const testing::SteppedClock::ReleaseOnExit release{clock};
      if (!WaitFor(stop, [&] { return std::filesystem::exists(ready); })) {
        return;
      }
      if (row.crashes) {
        clock.Advance(kStudioBridgeSettleInterval);
        const uint64_t until = passes.Started() + 2;
        if (!WaitFor(stop, [&] { return passes.Started() >= until; })) return;
        WriteTextFile(crash, "");
        if (!WaitFor(stop, [&] {
              return bridge_entry(env.manifest_text()).find(row.recorded) !=
                     std::string::npos;
            })) {
          return;
        }
      } else {
        clock.Freeze();
      }
      stopped = true;
      ::kill(::getpid(), SIGTERM);
      static_cast<void>(WaitFor(stop, [] { return false; }));
    }};
    const int status = Launcher{env.options}.Run();
    stopper.request_stop();
    stopper.join();

    ASSERT_TRUE(stopped) << "the bridge never came up";
    EXPECT_EQ(status, 0);
    const std::string entry = bridge_entry(env.manifest_text());
    EXPECT_NE(entry.find(row.recorded), std::string::npos) << entry;
  }
}

TEST(LauncherTest, SessionReadersSkipALogCutBeforeItsHeader) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const uint64_t session_id = 77;
  WriteTestLog(dir + "/whole.tlog", "whole", session_id, {1'000'000});
  WriteTestLog(dir + "/short.tlog", "short", session_id, {2'000'000});
  std::filesystem::resize_file(dir + "/short.tlog",
                               sizeof(event::log::FileHeader) / 2);
  tmp.write("zeros.tlog",
            std::string(sizeof(event::log::FileHeader) + 64, '\0'));

  std::vector<std::string> merged;
  std::string error;
  ASSERT_TRUE(MergeLogs(
      event::log::FindLogFiles(dir),
      [&](const MergedRecord& r) {
        merged.push_back(r.process_name());
        return true;
      },
      error))
      << error;
  EXPECT_EQ(merged, std::vector<std::string>{"whole"});
  EXPECT_EQ(event::RecordedSession{dir}.session_id(), session_id);
  EXPECT_THROW(event::log::SummarizeLog(dir + "/zeros.tlog"),
               event::log::IncompleteLogHeader);
}

// REQ-OPS-32
TEST(LauncherTest, ExpectedLogRateCountsWhatEachLogStoresAtItsRate) {
  const auto robot = config::ParseRobotConfigString(FixtureTomlText());
  using event::SourceKind;
  const auto packet = [](SourceKind kind, std::string topic) {
    return Endpoint(kind, std::move(topic), sizeof(hardware::Packet));
  };
  auto latest = Watcher("/alpha/state", 48);
  latest.flags = introspect::naming::kSourceFlagLatestOnly;
  NodeDescription alpha{.roster_name = "alpha", .answered = true};
  alpha.declared = {"alpha", "", {Sender("/alpha/state", 48)}};
  NodeDescription beta{.roster_name = "beta", .answered = true};
  beta.declared = {
      "beta",
      "",
      {packet(SourceKind::WATCHER, hardware::kStateTopic), latest,
       packet(SourceKind::SENDER, hardware::RequestTopic("beta"))}};
  NodeDescription bridge{.roster_name = "hardware_node", .answered = true};
  bridge.declared = {
      "hardware_node",
      "",
      {packet(SourceKind::SENDER, hardware::kStateTopic),
       packet(SourceKind::SENDER, hardware::kCommandTopic),
       packet(SourceKind::SENDER, hardware::kDriverStationTopic),
       Endpoint(SourceKind::SENDER, ::bridge::topics::kStatus,
                sizeof(::bridge::BridgeStatus)),
       packet(SourceKind::FETCHER, hardware::RequestTopic("alpha")),
       packet(SourceKind::FETCHER, hardware::RequestTopic("beta"))}};
  const TopicLoads loads = DeclaredTopicLoads({alpha, beta, bridge}, robot);

  const double state_b =
      4 + hardware::kStateBaseSize + 2 * hardware::kMotorSampleSize;
  const double cmd_b =
      4 + hardware::kCommandBaseSize + hardware::kMotorRequestSize;
  EXPECT_DOUBLE_EQ(loads.at(hardware::kStateTopic).per_second, 200);
  EXPECT_DOUBLE_EQ(loads.at(hardware::kStateTopic).stored_bytes, state_b);
  EXPECT_DOUBLE_EQ(loads.at(hardware::RequestTopic("beta")).stored_bytes,
                   cmd_b);
  EXPECT_DOUBLE_EQ(loads.at(hardware::kCommandTopic).per_second, 100);
  EXPECT_DOUBLE_EQ(loads.at(hardware::kCommandTopic).stored_bytes, cmd_b);
  EXPECT_DOUBLE_EQ(ExpectedLogRate(beta.declared, 10000, false, loads),
                   200 * (64 + state_b) + 100 * (64 + 48) + 100 * (64 + cmd_b));
  const auto& ds_load = loads.at(hardware::kDriverStationTopic);
  EXPECT_DOUBLE_EQ(
      ExpectedLogRate(bridge.declared, 5000, true, loads),
      200 * (64 + state_b) + ds_load.per_second * (64 + ds_load.stored_bytes) +
          100 * (64 + cmd_b) + 50 * (64 + sizeof(::bridge::BridgeStatus)));
}

// REQ-RT-09
TEST(LauncherTest, ARefusedRealtimeGrantIsWarnedAndOutlivesALaterFullRun) {
  using process::LoopTier;
  const process::RealtimeOutcome refused{.tier = LoopTier::kControl,
                                         .requested = true,
                                         .refused = process::kStepPolicy};
  const process::RealtimeOutcome full{.tier = LoopTier::kControl,
                                      .requested = true};
  const process::RealtimeOutcome unasked{.tier = LoopTier::kControl};

  EXPECT_NE(RealtimeWarning("shooter", 42, refused, true).find("shooter"),
            std::string::npos);
  EXPECT_FALSE(RealtimeWarning("shooter", 42, unasked, false).empty());
  EXPECT_TRUE(RealtimeWarning("shooter", 42, unasked, true).empty());
  EXPECT_TRUE(RealtimeWarning("shooter", 42, full, false).empty());
  EXPECT_TRUE(RealtimeWarning("telemetry", 42,
                              {.tier = LoopTier::kObserver,
                               .requested = true,
                               .refused = process::kStepPolicy},
                              false)
                  .empty());

  NodeProcessInfo shooter;
  shooter.name = "shooter";
  EXPECT_TRUE(shooter.RecordRealtime(refused));
  EXPECT_FALSE(shooter.RecordRealtime(full));
  SessionManifest manifest;
  manifest.nodes.push_back(shooter);
  const std::string json = manifest.ToJson();
  EXPECT_NE(json.find("\"loop_tier\": \"control\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"realtime\": \"refused\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"realtime_refused\": \"policy\""), std::string::npos)
      << json;
}

// REQ-OPS-11, REQ-OPS-30
TEST(LauncherTest, ManifestSerializesLockFlagsCriticalAndStudioBridge) {
  SessionManifest defaults;
  NodeProcessInfo critical_node;
  critical_node.name = "drivetrain";
  NodeProcessInfo bridge;
  bridge.name = "studio_bridge";
  bridge.critical = false;
  bridge.studio_bridge = true;
  defaults.nodes = {critical_node, bridge};

  const nlohmann::json def = nlohmann::json::parse(defaults.ToJson());
  EXPECT_FALSE(def.at("session_lock_lost").get<bool>());
  EXPECT_FALSE(def.at("directory_lock_lost").get<bool>());
  EXPECT_FALSE(def.at("directory_lock_retaken").get<bool>());
  const auto* dt = ManifestNode(def, "drivetrain");
  const auto* br = ManifestNode(def, "studio_bridge");
  ASSERT_NE(dt, nullptr);
  ASSERT_NE(br, nullptr);
  EXPECT_TRUE(dt->at("critical").get<bool>());
  EXPECT_FALSE(dt->at("studio_bridge").get<bool>());
  EXPECT_FALSE(br->at("critical").get<bool>());
  EXPECT_TRUE(br->at("studio_bridge").get<bool>());

  SessionManifest anomalous;
  anomalous.session_lock_lost = true;
  anomalous.directory_lock_lost = true;
  anomalous.directory_lock_retaken = true;
  const nlohmann::json anom = nlohmann::json::parse(anomalous.ToJson());
  EXPECT_TRUE(anom.at("session_lock_lost").get<bool>());
  EXPECT_TRUE(anom.at("directory_lock_lost").get<bool>());
  EXPECT_TRUE(anom.at("directory_lock_retaken").get<bool>());

  LauncherOptions options;
  options.start_studio_bridge = true;
  const auto specs =
      DiscoverNodes(config::ParseRobotConfigString(FixtureTomlText()), options);
  const auto it = std::find_if(specs.begin(), specs.end(), [](const auto& s) {
    return s.name == kStudioBridgeName;
  });
  ASSERT_NE(it, specs.end());
  EXPECT_TRUE(it->studio_bridge);
  EXPECT_FALSE(it->critical);
}

// REQ-CONTRACT-17
TEST(LauncherTest, MaxRestartsComesFromFlagThenConfigThenDefault) {
  const auto with_robot_keys = [](std::string_view keys) {
    return config::ParseRobotConfigString(FixtureTomlText(keys));
  };
  const auto raw_with_robot_keys = [](std::string_view keys) {
    config::RobotConfig cfg;
    talos::config::MutableTomlData(cfg) = toml::parse(FixtureTomlText(keys));
    return cfg;
  };
  int max = -1;
  std::string error;

  EXPECT_TRUE(ResolveMaxRestarts(with_robot_keys(""), {}, max, error));
  EXPECT_EQ(max, kDefaultMaxRestarts);
  EXPECT_EQ(kDefaultMaxRestarts, 5);
  EXPECT_TRUE(ResolveMaxRestarts(with_robot_keys("max_restarts = 2\n"), {}, max,
                                 error));
  EXPECT_EQ(max, 2);

  LauncherOptions flag;
  flag.max_restarts = 0;
  EXPECT_TRUE(ResolveMaxRestarts(with_robot_keys("max_restarts = 2\n"), flag,
                                 max, error));
  EXPECT_EQ(max, 0);

  for (const std::string_view bad :
       {"max_restarts = -1\n", "max_restarts = 0\n", "max_restarts = 1.5\n",
        "max_restarts = \"3\"\n"}) {
    SCOPED_TRACE(bad);
    EXPECT_THROW((void)with_robot_keys(bad), std::invalid_argument);
    EXPECT_FALSE(ResolveMaxRestarts(raw_with_robot_keys(bad), {}, max, error));
  }
}

TEST(FirstExecStubs, StoreIsRemovedWhenItsProcessExits) {
  ScopedTempDir dir;
  const std::string parent_stub = WriteStub(dir, "store_parent", "#!/bin/sh\n");
  const std::string parent_store =
      ::testing::TempDir() + "/talos_first_exec_" + std::to_string(::getpid());
  ASSERT_TRUE(std::filesystem::is_directory(parent_store)) << parent_store;
  const std::filesystem::path child_tmp = dir.file("child_tmp");
  std::filesystem::create_directories(child_tmp);
  const std::string child_stub = (child_tmp / "stub").string();
  std::fflush(nullptr);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0) << std::strerror(errno);
  if (child == 0) {
    ::setenv("TEST_TMPDIR", child_tmp.c_str(), 1);
    testing::WriteWarmStub(child_stub, "#!/bin/sh\nexit 7\n");
    std::exit(0);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << status;
  EXPECT_FALSE(std::filesystem::exists(
      child_tmp / ("talos_first_exec_" + std::to_string(child))));
  EXPECT_EQ(std::system(child_stub.c_str()), 7 << 8);
  EXPECT_TRUE(std::filesystem::is_directory(parent_store)) << parent_store;
  EXPECT_TRUE(std::filesystem::exists(parent_stub));
}

TEST(LauncherGraphTest, ANodeThatHangsOnDescribeDoesNotHangTheLaunch) {
  SessionEnv env{
      0x0123456789ABCDEFULL, kStubThatHangsOnDescribe,
      DescribingStub("beta", "//example/beta:node", {Sender("/beta/state")})};
  env.options.describe_timeout_ms = 3000;
  const auto started = std::chrono::steady_clock::now();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(env.has_manifest());
  EXPECT_LT(std::chrono::steady_clock::now() - started, kHang);
}

// REQ-OPS-08
TEST(LauncherSessions, KilledLauncherLeavesCompleteManifest) {
  SessionEnv env{1, NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                          {Sender("/alpha/state")}, 2)};
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) ::_exit(Launcher{env.options}.Run());
  const bool running = WaitFor(std::stop_token{}, [&] {
    const std::string before = env.manifest_text();
    return before.find("\"name\": \"alpha\"") != std::string::npos &&
           before.find("\n      \"pid\": -1") == std::string::npos;
  });
  ::kill(child, SIGKILL);
  int status = 0;
  ::waitpid(child, &status, 0);
  EXPECT_TRUE(running) << "the manifest never showed alpha running";
  ::shm_unlink(ShmObjectName("/alpha/state").c_str());
  const auto manifest = LoadManifestJson(env.out_dir);
  EXPECT_EQ(manifest.at("end_wall_ns").get<int64_t>(), 0);
  EXPECT_NO_THROW(static_cast<void>(ManifestNode(manifest, "alpha")));
}

// REQ-OPS-06
TEST(LauncherSessions, AStopWhileProbingKillsTheProbeAndStartsNothing) {
  SessionEnv env{1};
  for (const std::string topic : {"/alpha/state", "/beta/state"}) {
    ::shm_unlink(ShmObjectName(topic).c_str());
  }
  const std::chrono::milliseconds describe_deadline{std::chrono::seconds{30}};
  env.options.describe_timeout_ms = static_cast<int>(describe_deadline.count());
  const std::string probe = env.dir.file("probe_pid").string();
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "alpha_p.sh",
                "#!/bin/sh\necho $$ > '" + probe + ".tmp' && mv '" + probe +
                    ".tmp' '" + probe + "'\nexec sleep 60\n");
  env.options.binary_overrides["//example/beta:node"] = WriteStub(
      env.dir, "beta_p.sh",
      DescribingStub("beta", "//example/beta:node", {Sender("/beta/state")}));
  const pid_t launcher = ForkLauncher(env.options);
  ASSERT_GE(launcher, 0);
  pid_t probe_pid = 0;
  const bool probe_started = WaitFor(std::stop_token{}, [&] {
    const std::string text = ReadIfExists(probe);
    pid_t read = 0;
    if (std::from_chars(text.data(), text.data() + text.size(), read).ec ==
        std::errc{}) {
      probe_pid = read;
    }
    return probe_pid > 0;
  });
  const auto stopped_at = std::chrono::steady_clock::now();
  ::kill(launcher, SIGINT);
  int status = 0;
  ASSERT_EQ(::waitpid(launcher, &status, 0), launcher);
  const auto stopping = std::chrono::steady_clock::now() - stopped_at;
  ASSERT_TRUE(probe_started && probe_pid > 0) << "alpha's probe never started";
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << "the launcher ended with " << ExitReason(status);
  EXPECT_LT(stopping, describe_deadline / 2)
      << "the stop waited for the probe's describe deadline";
  errno = 0;
  EXPECT_TRUE(::kill(probe_pid, 0) != 0 && errno == ESRCH)
      << "alpha's probe (pid " << probe_pid << ") outlived the launcher";
  EXPECT_FALSE(std::filesystem::exists(env.out_dir + "/graph.json"));
  EXPECT_FALSE(env.has_manifest());
  for (const std::string topic : {"/alpha/state", "/beta/state"}) {
    const std::string shm = ShmObjectName(topic);
    errno = 0;
    const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
    if (fd >= 0) {
      ::close(fd);
      ::shm_unlink(shm.c_str());
    }
    EXPECT_LT(fd, 0) << topic << " segment was created before stop";
    EXPECT_EQ(errno, ENOENT) << topic << ": " << std::strerror(errno);
  }
  EXPECT_FALSE(SessionDirectoryLock::Held(env.out_dir, false))
      << "session.lock remained held after stop while probing";
  const std::string namespace_lock =
      introspect::LockFilePath(ShmObjectName(kSessionLockName));
  const bool namespaced =
      ShmObjectName(introspect::kRegistryPath).starts_with("/~");
  if (namespaced) {
    EXPECT_FALSE(std::filesystem::exists(namespace_lock))
        << "namespace session lock file " << namespace_lock
        << " survived stop while probing";
  }
  std::string lock_error;
  {
    const auto reacquired = SessionLock::Acquire(lock_error);
    EXPECT_TRUE(reacquired.has_value())
        << "namespace session lock remained held: " << lock_error;
  }
  if (namespaced) ::unlink(namespace_lock.c_str());
}

}  // namespace
}  // namespace talos::launcher
