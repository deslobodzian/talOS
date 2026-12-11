#include "talOS/launcher/launcher.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "schema_test/shapes_generated.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/session_manifest.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/file_digest.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/log_budget.h"
#include "talOS/launcher/log_merge.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::DescribingScript;
using ::talos::launcher::testing::Endpoint;
using ::talos::launcher::testing::EntryInteger;
using ::talos::launcher::testing::LoadManifestJson;
using ::talos::launcher::testing::ManifestNode;
using ::talos::launcher::testing::ManifestRuns;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::StubDescription;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

// A wait for an event gives up after this, and a session that ends on an
// event sets it as its duration: it only bounds a hang (docs/TESTING.md §6.3).
constexpr std::chrono::seconds kHang{20};
constexpr std::string_view kSimGatewayKey =
    "sim_gateway = \"//example/sim:gateway\"\n";
constexpr std::string_view kStubWithoutDescribe =
    "#!/bin/sh\n"
    "for arg in \"$@\"; do\n"
    "  if [ \"$arg\" = \"--describe\" ]; then\n"
    "    echo \"usage: node [--sim] [--log PATH]\" >&2\n"
    "    exit 1\n"
    "  fi\n"
    "done\n"
    "exit 0\n";
constexpr std::string_view kStubThatHangsOnDescribe =
    "#!/bin/sh\n"
    "for arg in \"$@\"; do\n"
    "  if [ \"$arg\" = \"--describe\" ]; then\n"
    "    exec sleep 60\n"
    "  fi\n"
    "done\n"
    "exit 0\n";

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

std::string ReadIfExists(const std::filesystem::path& path) {
  std::ifstream in{path, std::ios::binary};
  if (!in) return {};
  return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

std::string FixtureTomlText(std::string_view extra_robot_keys = {},
                            std::string_view extra_tail = {}) {
  std::string toml{testing::kFixtureToml};
  const std::string_view header = "[robot]\n";
  toml.insert(toml.find(header) + header.size(),
              std::string{kSimGatewayKey} + std::string{extra_robot_keys});
  toml += extra_tail;
  return toml;
}

std::string WriteFixtureConfig(const ScopedTempDir& dir,
                               std::string_view extra_robot_keys = {},
                               std::string_view extra_tail = {},
                               std::string_view file_name = "robot.toml") {
  return dir.write(file_name, FixtureTomlText(extra_robot_keys, extra_tail))
      .string();
}

introspect::Description MakeDescription(
    std::string_view node, std::string_view target,
    std::vector<introspect::naming::SourceShape> sources = {}) {
  introspect::Description d;
  d.name = std::string{node};
  d.target = std::string{target};
  d.sources = std::move(sources);
  return d;
}

std::string DescribingStub(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources = {},
    std::string_view body = "exit 0\n") {
  return DescribingScript(MakeDescription(node, target, sources), body);
}

std::string NodeDescribeThenSleep(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources, int sleep_s) {
  return DescribingStub(node, target, sources,
                        "exec sleep " + std::to_string(sleep_s) + "\n");
}

std::string BridgeDescribeThen(std::string_view runtime) {
  return DescribingStub("studio_bridge", "//studio/bridge:studio_bridge",
                        {Watcher("/alpha/state")}, runtime);
}

std::string RecordingStub(
    std::string_view node, std::string_view target, const std::string& record,
    const std::vector<introspect::naming::SourceShape>& sources = {}) {
  const std::string stub = DescribingStub(node, target, sources);
  constexpr std::string_view kShebang = "#!/bin/sh\n";
  return std::string{kShebang} + "echo \"" + std::string{node} + " $*\" >> '" +
         record + "'\n" + stub.substr(kShebang.size());
}

std::string DescribeThenRecord(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources,
    const std::string& record) {
  return DescribingStub(
      node, target, sources,
      "echo " + std::string{node} + " >> '" + record + "'\nexit 0\n");
}

// Self-cleaning scratch directory + pre-wired LauncherOptions with fixture
// config and stubs.
struct SessionEnv {
  ScopedTempDir dir;
  LauncherOptions options;
  std::string out_dir;  // <output_dir>/<session_id>

  explicit SessionEnv(uint64_t session_id = 0x0123456789ABCDEFULL,
                      std::string_view alpha_script = {},
                      std::string_view beta_script = {}) {
    options.output_dir = dir.file("logs").string();
    options.session_id = session_id;
    out_dir = options.output_dir + "/" + std::to_string(session_id);
    options.config_path = WriteFixtureConfig(dir);
    options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
        dir, "hw.sh",
        DescribingStub("hardware_node", "//talOS/bridge:hardware_node"));
    options.binary_overrides["//example/alpha:node"] = WriteStub(
        dir, "alpha.sh",
        alpha_script.empty() ? DescribingStub("alpha", "//example/alpha:node")
                             : alpha_script);
    options.binary_overrides["//example/beta:node"] = WriteStub(
        dir, "beta.sh",
        beta_script.empty() ? DescribingStub("beta", "//example/beta:node")
                            : beta_script);
    options.available_bytes = [](const std::filesystem::path&) {
      return std::optional{std::numeric_limits<uint64_t>::max()};
    };
  }

  void SetConfig(std::string_view extra_robot_keys,
                 std::string_view extra_tail = {}) {
    options.config_path = WriteFixtureConfig(dir, extra_robot_keys, extra_tail);
  }

  void SetRecordingAll(
      const std::string& record,
      const std::vector<introspect::naming::SourceShape>& alpha_sources = {},
      const std::vector<introspect::naming::SourceShape>& beta_sources = {}) {
    options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
        dir, "hw_rec.sh",
        RecordingStub("hardware_node", "//talOS/bridge:hardware_node", record));
    options.binary_overrides["//example/alpha:node"] = WriteStub(
        dir, "alpha_rec.sh",
        RecordingStub("alpha", "//example/alpha:node", record, alpha_sources));
    options.binary_overrides["//example/beta:node"] = WriteStub(
        dir, "beta_rec.sh",
        RecordingStub("beta", "//example/beta:node", record, beta_sources));
  }

  void MakeAlphaNonCritical() {
    auto config = toml::parse_file(options.config_path);
    auto* alpha = config["subsystems"]["alpha"].as_table();
    alpha->erase("motors");
    alpha->insert_or_assign("critical", false);
    std::ofstream{options.config_path} << config;
  }

  std::string session_path(uint64_t id) const {
    return options.output_dir + "/" + std::to_string(id);
  }
  std::string graph_json() const {
    return ReadIfExists(out_dir + "/graph.json");
  }
  bool has_manifest() const {
    return std::filesystem::exists(out_dir + "/manifest.json");
  }
  std::string manifest_text() const {
    return ReadIfExists(out_dir + "/manifest.json");
  }
};

std::optional<SessionDirectoryLock> CreateDirLock(
    const std::filesystem::path& dir, std::error_code& error,
    FlockFunction lock = nullptr) {
  const auto mkdir = [](const std::filesystem::path& p, std::error_code& ec) {
    std::filesystem::create_directories(p, ec);
  };
  return lock ? SessionDirectoryLock::Create(dir, mkdir, error, std::move(lock))
              : SessionDirectoryLock::Create(dir, mkdir, error);
}

event::Manifest MakeTestManifest(std::string_view name) {
  event::Registration reg;
  reg.id = 1;
  reg.kind = event::SourceKind::TIMER;
  reg.name = std::string{name};
  reg.message_bytes = 8;
  reg.period_ns = 1'000'000;
  return {reg};
}

void WriteTestLog(const std::string& path, const std::string& process_name,
                  uint64_t session_id,
                  const std::vector<int64_t>& event_times_ns) {
  event::log::LogWriter writer{
      path, process_name,
      event::log::LogWriterOptions{4096, 1, /*background=*/false}, session_id};
  writer.start(MakeTestManifest(process_name + "_src"),
               event::MonotonicTime::from_nanos(
                   event_times_ns.empty() ? 0 : event_times_ns.front()));
  for (std::size_t i = 0; i < event_times_ns.size(); ++i) {
    event::Context ctx{};
    ctx.kind = event::EventKind::TIMER;
    ctx.source_id = 1;
    ctx.dispatch_index = i + 1;
    ctx.event_time = event::MonotonicTime::from_nanos(event_times_ns[i]);
    ctx.now = event::MonotonicTime::from_nanos(event_times_ns[i] + 100);
    ctx.sequence = i + 1;
    const uint64_t payload_val = i;
    writer.dispatch(ctx, std::as_bytes(std::span{&payload_val, 1}));
  }
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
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

std::vector<std::string> GraphErrors(const std::string& graph) {
  std::vector<std::string> errors;
  std::istringstream lines{graph};
  for (std::string line; std::getline(lines, line);) {
    if (line.find("\"severity\": \"error\"") != std::string::npos) {
      errors.push_back(line);
    }
  }
  return errors;
}

std::vector<std::string> GraphFindings(const std::string& graph,
                                       std::string_view severity,
                                       std::string_view subject) {
  std::vector<std::string> found;
  std::istringstream lines{graph};
  const std::string sev = "\"severity\": \"" + std::string{severity} + "\"";
  const std::string sub = "\"subject\": \"" + std::string{subject} + "\"";
  for (std::string line; std::getline(lines, line);) {
    if (line.find(sev) != std::string::npos &&
        line.find(sub) != std::string::npos) {
      found.push_back(line);
    }
  }
  return found;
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
  robot.toml_data = toml::parse(R"(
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
  robot.toml_data = toml::parse(kToml);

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
  EXPECT_DOUBLE_EQ(ExpectedLogRate(bridge.declared, 5000, true, loads),
                   200 * (64 + state_b) + 100 * (64 + cmd_b) +
                       50 * (64 + sizeof(::bridge::BridgeStatus)));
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
    cfg.toml_data = toml::parse(FixtureTomlText(keys));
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

TEST(LauncherGraphTest, ProbesEveryBinaryAndPutsWhatItSaysInTheGraph) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string graph = env.graph_json();
  EXPECT_NE(graph.find("\"session_id\": \"81985529216486895\""),
            std::string::npos)
      << graph;
  EXPECT_NE(graph.find("\"can_buses\": [\"rio\"]"), std::string::npos) << graph;
  EXPECT_NE(graph.find("\"name\": \"alpha\""), std::string::npos) << graph;
  EXPECT_NE(graph.find("\"kind\": \"SENDER\", \"name\": \"/alpha/state\""),
            std::string::npos)
      << graph;
  EXPECT_NE(graph.find("\"kind\": \"WATCHER\", \"name\": \"/alpha/state\""),
            std::string::npos)
      << graph;
  EXPECT_EQ(graph.find("\"severity\": \"error\""), std::string::npos) << graph;
  ASSERT_TRUE(env.has_manifest());
  EXPECT_NE(env.manifest_text().find("\"described\": true"), std::string::npos);
}

// REQ-OPS-23
TEST(LauncherGraphTest, WritesConfiguredCanBusesInSlotOrderToGraphJson) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  env.options.config_path = env.dir
                                .write("can_buses.toml", R"(
[robot]
name = "can_buses_fixture"
period_us = 5000
sim_gateway = "//example/sim:gateway"

[subsystems.alpha]
node = "//example/alpha:node"
period_us = 5000

[subsystems.alpha.motors.m1]
type = "TalonFX"
bus = "Shooter"
can_id = 1

[subsystems.beta]
node = "//example/beta:node"
period_us = 10000

[subsystems.beta.motors.m2]
type = "TalonFX"
bus = "Drive"
can_id = 2
)")
                                .string();
  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_NE(
      env.graph_json().find("\"can_buses\": [\"rio\", \"Drive\", \"Shooter\"]"),
      std::string::npos)
      << env.graph_json();
}

TEST(LauncherGraphTest, RefusesToSpawnWhenTheTwoEndsAreSpelledDifferently) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node",
                     {Watcher("/alpha/status")})};
  EXPECT_NE(Launcher{env.options}.Run(), 0);
  EXPECT_NE(env.graph_json().find("\"severity\": \"error\""),
            std::string::npos);
  EXPECT_FALSE(env.has_manifest());
}

TEST(LauncherGraphTest, AllowGraphErrorsLaunchesTheBrokenGraphAnyway) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node",
                     {Watcher("/alpha/status")})};
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_TRUE(env.has_manifest());
  EXPECT_NE(env.graph_json().find("\"severity\": \"error\""),
            std::string::npos);
}

// Helper for tests asserting a launch is refused before any probe or session
// directory is created.
void ExpectPreProbeRefusal(const std::function<void(SessionEnv&)>& configure) {
  SessionEnv env;
  const std::string invoked = env.dir.file("invoked").string();
  env.SetRecordingAll(invoked);
  configure(env);
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(invoked)) << ReadIfExists(invoked);
  EXPECT_FALSE(std::filesystem::exists(env.out_dir)) << env.out_dir;
}

// REQ-CONTRACT-09, REQ-SAFE-27, REQ-SAFE-28
TEST(LauncherGraphTest, AllowGraphErrorsWithoutSimIsRefusedBeforeAnyProbe) {
  for (const bool describe_only : {false, true}) {
    SCOPED_TRACE(describe_only ? "--describe-only" : "launch");
    ExpectPreProbeRefusal([&](SessionEnv& env) {
      env.options.allow_graph_errors = true;
      env.options.describe_only = describe_only;
    });
  }
}

// REQ-DEV-31
TEST(LauncherGraphTest, ASimulatorPortWrittenByHandIsRefusedBeforeAnyProbe) {
  for (const std::string_view flag : {"--port", "--remote-port"}) {
    SCOPED_TRACE(flag);
    ExpectPreProbeRefusal([&](SessionEnv& env) {
      env.options.simulation = true;
      env.options.start_sim_gateway = true;
      env.options.sim_gateway_args = {"--physics", std::string{flag}, "5900"};
    });
  }
}

// REQ-SAFE-40, REQ-OPS-50
TEST(LauncherGraphTest, ASimulationOnlyConfigIsRefusedWithoutSim) {
  struct Row {
    const char* name;
    bool simulation;
    bool describe_only;
    bool as_launch;
    bool replay_inputs;
    bool refused;
    bool names_simulation_only;
  };
  for (const Row row :
       {Row{"launch", false, false, false, false, true, true},
        Row{"--sim", true, false, false, false, false, false},
        Row{"--describe-only", false, true, false, false, false, false},
        Row{"--replay-inputs", false, false, false, true, false, false},
        Row{"--describe-only --describe-as-launch", false, true, true, false,
            true, true},
        Row{"--sim --describe-only --describe-as-launch", true, true, true,
            false, false, false},
        Row{"--sim --describe-as-launch", true, false, true, false, true,
            false}}) {
    SCOPED_TRACE(row.name);
    SessionEnv env;
    const std::string invoked = env.dir.file("invoked").string();
    env.SetRecordingAll(invoked);
    const std::string sim_config =
        env.dir
            .write("sim_only.toml", "include = \"" + env.options.config_path +
                                        "\"\n[robot]\nsimulation_only = true\n")
            .string();
    env.options.config_path = sim_config;
    env.options.simulation = row.simulation;
    env.options.describe_only = row.describe_only;
    env.options.describe_as_launch = row.as_launch;
    if (row.replay_inputs) {
      env.dir.write("recorded/manifest.json", "{}\n");
      env.options.replay_inputs = env.dir.file("recorded").string();
      env.options.only = "alpha";
    }

    ::testing::internal::CaptureStderr();
    const int status = Launcher{env.options}.Run();
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_EQ(status, row.refused ? 1 : 0) << err;
    EXPECT_EQ(std::filesystem::exists(invoked), !row.refused)
        << ReadIfExists(invoked);
    EXPECT_EQ(std::filesystem::exists(env.out_dir), !row.refused)
        << env.out_dir;
    if (row.names_simulation_only) {
      EXPECT_NE(err.find("simulation_only"), std::string::npos) << err;
      EXPECT_NE(
          err.find(std::filesystem::weakly_canonical(sim_config).string()),
          std::string::npos)
          << err;
    }
  }
}

TEST(LauncherGraphTest, ABinaryThatIgnoresDescribeRefusesLaunch) {
  SessionEnv env{0x0123456789ABCDEFULL, kStubWithoutDescribe,
                 kStubWithoutDescribe};
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(env.has_manifest());
  const std::string graph = env.graph_json();
  EXPECT_NE(graph.find("\"described\": false"), std::string::npos) << graph;
  EXPECT_NE(graph.find("\"severity\": \"error\""), std::string::npos) << graph;
}

TEST(LauncherGraphTest, AllowGraphErrorsPermitsFailedDescribe) {
  SessionEnv env{0x0123456789ABCDEFULL, kStubWithoutDescribe,
                 kStubWithoutDescribe};
  env.options.allow_graph_errors = true;
  env.options.simulation = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_TRUE(env.has_manifest());
  EXPECT_NE(env.graph_json().find("\"severity\": \"error\""),
            std::string::npos);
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

struct EndpointFieldCase {
  std::string_view field;
  introspect::naming::SourceShape probe;
  introspect::naming::SourceShape live;
  std::string_view named;
};

introspect::naming::SourceShape WithFlags(introspect::naming::SourceShape end,
                                          std::uint32_t flags) {
  end.flags = flags;
  return end;
}

introspect::naming::SourceShape WithLayout(introspect::naming::SourceShape end,
                                           std::uint32_t bytes,
                                           std::uint32_t alignment) {
  end.message_bytes = bytes;
  end.alignment = alignment;
  return end;
}

std::vector<EndpointFieldCase> EndpointFieldCases() {
  namespace naming = introspect::naming;
  const auto request = WithFlags(Sender("/hw/request/alpha", 64),
                                 naming::kSourceFlagHardwareRequest);
  const auto teleop = Sender("/alpha/target/teleop", 24);
  const auto station = Watcher("/hw/state/driver_station", 1436);
  const auto feed = Watcher("/beta/state", 48);
  return {
      {"kind", Watcher("/alpha/target/auto", 24),
       Sender("/alpha/target/auto", 24), "SENDER"},
      {"message_bytes", feed, WithLayout(feed, 56, feed.alignment), "56 B"},
      {"alignment", feed, WithLayout(feed, feed.message_bytes, 4), "align 4"},
      {"external", feed, WithFlags(feed, naming::kSourceFlagExternal),
       "external"},
      {"optional", feed, WithFlags(feed, naming::kSourceFlagOptional),
       "optional"},
      {"observer", feed, WithFlags(feed, naming::kSourceFlagObserver),
       "observer"},
      {"hardware_request", request, Sender("/hw/request/alpha", 64),
       "hardware_request"},
      {"untargeted_outputs", request,
       WithFlags(request, naming::kSourceFlagHardwareRequest |
                              naming::kSourceFlagUntargetedOutputs),
       "untargeted_outputs"},
      {"operator_arming", WithFlags(teleop, naming::kSourceFlagOperatorArming),
       teleop, "operator_arming"},
      {"internal_driver_station",
       WithFlags(station, naming::kSourceFlagInternalDriverStation), station,
       "internal_driver_station"},
  };
}

// REQ-CONTRACT-11, REQ-SAFE-14, REQ-SAFE-27, REQ-SAFE-42
TEST(LauncherGraphTest, EachComparedEndpointFieldIsAnEndpointMismatch) {
  for (const auto& row : EndpointFieldCases()) {
    SCOPED_TRACE(std::string{row.field});
    for (const auto& [probe, live] :
         {std::pair{row.probe, row.live}, std::pair{row.live, row.probe}}) {
      const std::string mismatch = EndpointMismatch({probe}, {live});
      EXPECT_NE(mismatch.find(row.probe.name), std::string::npos) << mismatch;
      EXPECT_NE(mismatch.find(row.named), std::string::npos) << mismatch;
      EXPECT_NE(mismatch.find("live only: "), std::string::npos) << mismatch;
      EXPECT_NE(mismatch.find("described only: "), std::string::npos)
          << mismatch;
    }
    EXPECT_EQ(EndpointMismatch({row.probe}, {row.probe}), "");
    EXPECT_EQ(EndpointMismatch({row.live}, {row.live}), "");
  }
}

// REQ-CONTRACT-11
TEST(LauncherGraphTest, UncomparedEndpointFieldsAreNoEndpointMismatch) {
  const auto probe = Watcher("/beta/state", 48);
  auto live = probe;
  live.flags = introspect::naming::kSourceFlagLatestOnly;
  live.schema.clear();
  live.schema_hash = 0;
  live.slots = 0;
  introspect::naming::SourceShape timer;
  timer.kind = event::SourceKind::TIMER;
  timer.name = "update";
  EXPECT_EQ(EndpointMismatch({probe, timer}, {live}), "");
}

// REQ-CONTRACT-11
TEST(LauncherGraphTest, AnEndOnlyOneSideHasIsAnEndpointMismatch) {
  const auto shared = Watcher("/beta/state", 48);
  const auto extra = Sender("/alpha/state", 32);

  const std::string live_only = EndpointMismatch({shared}, {shared, extra});
  EXPECT_EQ(live_only.rfind("live only: ", 0), 0U) << live_only;
  EXPECT_NE(live_only.find("/alpha/state"), std::string::npos) << live_only;
  EXPECT_EQ(live_only.find("/beta/state"), std::string::npos) << live_only;

  const std::string described_only =
      EndpointMismatch({shared, extra}, {shared});
  EXPECT_EQ(described_only.rfind("described only: ", 0), 0U) << described_only;
  EXPECT_NE(described_only.find("/alpha/state"), std::string::npos)
      << described_only;
  EXPECT_EQ(EndpointMismatch({shared, extra}, {shared}, false), "");
  EXPECT_NE(EndpointMismatch({shared}, {shared, shared}), "");
}

// REQ-SAFE-42, REQ-CONTRACT-11
TEST(LauncherGraphTest, PassesTargetedOutputsOnlyToTargetedActuatorMembers) {
  constexpr std::string_view kCfg = R"(
[robot]
name = "targeted_outputs_fixture"
period_us = 5000

[subsystems.alpha]
node = "//example/alpha:node"

[subsystems.alpha.motors.m1]
type = "TalonFX"
bus = "rio"
can_id = 1

[subsystems.beta]
node = "//example/beta:node"

[subsystems.beta.motors.m2]
type = "TalonFX"
bus = "rio"
can_id = 2

[subsystems.gamma]
node = "//example/gamma:node"
critical = false
)";
  auto alpha_req = Sender("/hw/request/alpha", 64);
  alpha_req.flags = introspect::naming::kSourceFlagHardwareRequest;
  auto beta_req = Sender("/hw/request/beta", 64);
  beta_req.flags = introspect::naming::kSourceFlagHardwareRequest |
                   introspect::naming::kSourceFlagUntargetedOutputs;
  const std::vector<introspect::naming::SourceShape> hw_sources{
      Endpoint(event::SourceKind::FETCHER, "/hw/request/alpha", 64),
      Endpoint(event::SourceKind::FETCHER, "/hw/request/beta", 64)};

  const auto lines_matching =
      [](const std::string& text,
         const std::function<bool(const std::string&)>& pred) {
        std::vector<std::string> out;
        std::istringstream in{text};
        for (std::string line; std::getline(in, line);) {
          if (pred(line)) out.push_back(std::move(line));
        }
        return out;
      };
  const auto live_lines_of = [&](const std::string& text,
                                 std::string_view member) {
    const std::string prefix = std::string{member} + " ";
    return lines_matching(text, [&](const std::string& l) {
      return l.starts_with(prefix) && l.find("--describe") == std::string::npos;
    });
  };
  const auto run_targeted = [&](bool allow_errors, bool silent_gamma) {
    SessionEnv env{GenerateSessionId()};
    const std::string invoked = env.dir.file("invoked").string();
    env.options.config_path = env.dir.write("targeted.toml", kCfg).string();
    env.options.max_restarts = 0;
    if (allow_errors) {
      env.options.simulation = true;
      env.options.allow_graph_errors = true;
    }
    env.options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteStub(env.dir, "hw.sh",
                  RecordingStub("hardware_node", "//talOS/bridge:hardware_node",
                                invoked, hw_sources));
    env.options.binary_overrides["//example/alpha:node"] = WriteStub(
        env.dir, "alpha.sh",
        RecordingStub("alpha", "//example/alpha:node", invoked, {alpha_req}));
    env.options.binary_overrides["//example/beta:node"] = WriteStub(
        env.dir, "beta.sh",
        RecordingStub("beta", "//example/beta:node", invoked, {beta_req}));
    const std::string gamma_script =
        silent_gamma ? "#!/bin/sh\necho \"gamma $*\" >> '" + invoked + "'\n" +
                           std::string{kStubWithoutDescribe}.substr(
                               std::string_view{"#!/bin/sh\n"}.size())
                     : RecordingStub("gamma", "//example/gamma:node", invoked,
                                     {Sender("/gamma/state")});
    env.options.binary_overrides["//example/gamma:node"] =
        WriteStub(env.dir, "gamma.sh", gamma_script);
    EXPECT_EQ(Launcher{env.options}.Run(), 0);
    return ReadIfExists(invoked);
  };

  {
    SCOPED_TRACE("normal launch gates only targeted actuator member");
    const std::string recorded = run_targeted(false, false);
    for (const auto& line : lines_matching(recorded, [](const std::string& l) {
           return l.find("--describe") != std::string::npos;
         })) {
      EXPECT_EQ(line.find("--targeted-outputs"), std::string::npos) << line;
    }
    const auto alpha_live = live_lines_of(recorded, "alpha");
    ASSERT_EQ(alpha_live.size(), 1u) << recorded;
    EXPECT_NE(alpha_live[0].find("--targeted-outputs"), std::string::npos)
        << alpha_live[0];
    for (const std::string_view other : {"beta", "gamma", "hardware_node"}) {
      const auto lines = live_lines_of(recorded, other);
      ASSERT_EQ(lines.size(), 1u) << other << "\n" << recorded;
      EXPECT_EQ(lines[0].find("--targeted-outputs"), std::string::npos)
          << other << ": " << lines[0];
    }
  }
  {
    SCOPED_TRACE("--allow-graph-errors omits --targeted-outputs");
    const std::string recorded = run_targeted(true, false);
    const auto alpha_live = live_lines_of(recorded, "alpha");
    ASSERT_EQ(alpha_live.size(), 1u) << recorded;
    EXPECT_EQ(alpha_live[0].find("--targeted-outputs"), std::string::npos)
        << alpha_live[0];
  }
  {
    SCOPED_TRACE("unanswered non-critical probe omits --targeted-outputs");
    const std::string recorded = run_targeted(false, true);
    const auto gamma_live = live_lines_of(recorded, "gamma");
    ASSERT_EQ(gamma_live.size(), 1u) << recorded;
    EXPECT_EQ(gamma_live[0].find("--targeted-outputs"), std::string::npos)
        << gamma_live[0];
  }
}

// REQ-SAFE-42, REQ-CONTRACT-11
TEST(LauncherGraphTest, HiddenOptOutRefusesBothFirstRunAndRestart) {
  SessionEnv env{GenerateSessionId()};
  const std::string runs_file = env.dir.file("runs").string();
  const std::string ticked_file = env.dir.file("ticked").string();
  const std::string done_fifo = env.dir.file("done.fifo").string();
  ASSERT_EQ(::mkfifo(done_fifo.c_str(), 0600), 0) << std::strerror(errno);
  const int fifo_fd = ::open(done_fifo.c_str(), O_RDWR | O_CLOEXEC);
  ASSERT_GE(fifo_fd, 0) << std::strerror(errno);

  auto alpha_req = Sender("/hw/request/alpha", 64);
  alpha_req.flags = introspect::naming::kSourceFlagHardwareRequest;
  const std::string alpha_body =
      "echo \"$*\" >> '" + runs_file +
      "'\n"
      "has_flag=0\n"
      "for arg in \"$@\"; do\n"
      "  [ \"$arg\" = \"--targeted-outputs\" ] && has_flag=1\n"
      "done\n"
      "if [ \"$has_flag\" -eq 0 ]; then\n"
      "  echo untargeted >> '" +
      ticked_file +
      "'\n  exit 0\nfi\n"
      "count=$(wc -l < '" +
      runs_file +
      "')\n"
      "[ \"$count\" -ge 2 ] && printf 'd' > '" +
      done_fifo +
      "'\n"
      "echo 'alpha: AllowUntargetedOutputs refused under --targeted-outputs' "
      ">&2\nexit 1\n";
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      env.dir, "hw_r.sh",
      NodeDescribeThenSleep(
          "hardware_node", "//talOS/bridge:hardware_node",
          {Endpoint(event::SourceKind::FETCHER, "/hw/request/alpha", 64)}, 30));
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_r.sh",
      DescribingStub("alpha", "//example/alpha:node", {alpha_req}, alpha_body));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_r.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node", {}, 30));

  std::jthread stopper{[fifo_fd](const std::stop_token& stop) {
    char byte = 0;
    if (::read(fifo_fd, &byte, 1) == 1 && byte == 'd' &&
        !stop.stop_requested()) {
      ::kill(::getpid(), SIGTERM);
    }
  }};
  Launcher{env.options}.Run();
  stopper.request_stop();
  const char wake = 'x';
  (void)::write(fifo_fd, &wake, 1);
  stopper.join();
  ::close(fifo_fd);

  EXPECT_FALSE(std::filesystem::exists(ticked_file))
      << ReadIfExists(ticked_file);
  std::vector<std::string> run_lines;
  std::istringstream in{ReadIfExists(runs_file)};
  for (std::string line; std::getline(in, line);) {
    if (!line.empty()) run_lines.push_back(std::move(line));
  }
  ASSERT_GE(run_lines.size(), 2u) << ReadIfExists(runs_file);
  EXPECT_NE(run_lines[0].find("alpha.tlog"), std::string::npos) << run_lines[0];
  EXPECT_NE(run_lines[1].find("alpha.restart1.tlog"), std::string::npos)
      << run_lines[1];
  for (std::size_t i = 0; i < run_lines.size(); ++i) {
    EXPECT_NE(run_lines[i].find("--targeted-outputs"), std::string::npos)
        << "run " << i << ": " << run_lines[i];
  }
}

// REQ-OPS-01
TEST(LauncherGraphTest, MissingBinariesAreOneRefusalWithTheBuildCommand) {
  SessionEnv env{0x0123456789ABCDEFULL, kStubWithoutDescribe,
                 kStubWithoutDescribe};
  env.options.describe_only = true;
  env.options.binary_overrides["//example/alpha:node"] =
      env.dir.file("never_built_alpha").string();
  env.options.binary_overrides["//example/beta:node"] =
      env.dir.file("never_built_beta").string();

  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(env.has_manifest());
  const auto errors = GraphErrors(env.graph_json());
  ASSERT_EQ(errors.size(), 1u) << env.graph_json();
  EXPECT_NE(errors[0].find("bazel build"), std::string::npos) << errors[0];
  EXPECT_NE(errors[0].find("//example/alpha:node"), std::string::npos)
      << errors[0];
  EXPECT_NE(errors[0].find("//example/beta:node"), std::string::npos)
      << errors[0];
  EXPECT_EQ(errors[0].find("//talOS/bridge:hardware_node"), std::string::npos)
      << errors[0];
}

// REQ-OPS-01
TEST(LauncherGraphTest, MissingBundleBinaryNamesTheBundleNotABazelBuild) {
  const NodeSpec missing{.name = "alpha",
                         .target = "//example/alpha:node",
                         .binary_path = "/opt/robot/bin/alpha",
                         .owns_actuators = true};
  const auto finding = MissingBinariesFinding({missing}, "/opt/robot");
  ASSERT_TRUE(finding.has_value());
  EXPECT_EQ(finding->severity, naming::Severity::ERROR);
  EXPECT_NE(finding->message.find("/opt/robot/bin/alpha"), std::string::npos);
  EXPECT_NE(finding->message.find("bundle /opt/robot"), std::string::npos);
  EXPECT_NE(finding->message.find("deploy"), std::string::npos);
  EXPECT_EQ(finding->message.find("bazel"), std::string::npos);
}

// REQ-OPS-01
TEST(LauncherGraphTest, MissingBinaryDoesNotHideOneThatDoesNotAnswer) {
  SessionEnv env{0x0123456789ABCDEFULL, kStubWithoutDescribe,
                 kStubWithoutDescribe};
  env.options.describe_only = true;
  env.options.binary_overrides["//example/alpha:node"] =
      env.dir.file("never_built_alpha").string();

  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const auto errors = GraphErrors(env.graph_json());
  ASSERT_EQ(errors.size(), 2u) << env.graph_json();
  const auto missing =
      std::find_if(errors.begin(), errors.end(), [](const std::string& e) {
        return e.find("//example/alpha:node") != std::string::npos;
      });
  ASSERT_NE(missing, errors.end()) << env.graph_json();
  EXPECT_EQ(missing->find("//example/beta:node"), std::string::npos)
      << *missing;
  EXPECT_TRUE(std::any_of(errors.begin(), errors.end(), [](const auto& e) {
    return e.find("\"subject\": \"beta\"") != std::string::npos;
  })) << env.graph_json();
}

// REQ-OPS-01
TEST(LauncherGraphTest, MissingNonCriticalBinariesWarnAndLaunchProceeds) {
  SessionEnv env;
  const NodeSpec missing{
      .name = "alpha",
      .target = "//example/alpha:node",
      .binary_path = env.dir.file("never_built_opt").string(),
      .critical = false,
      .owns_actuators = false};
  const auto finding = MissingBinariesFinding({missing}, "");
  ASSERT_TRUE(finding.has_value());
  EXPECT_EQ(finding->severity, naming::Severity::WARNING);
  EXPECT_NE(finding->message.find("bazel build"), std::string::npos);
  EXPECT_NE(finding->message.find("//example/alpha:node"), std::string::npos);

  const std::string beta_runs = env.dir.file("beta_runs").string();
  env.MakeAlphaNonCritical();
  env.options.binary_overrides["//example/alpha:node"] = missing.binary_path;
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_m.sh",
                RecordingStub("beta", "//example/beta:node", beta_runs,
                              {Sender("/beta/state")}));
  env.options.max_restarts = 0;

  Launcher{env.options}.Run();
  const std::string graph = env.graph_json();
  EXPECT_EQ(GraphErrors(graph), std::vector<std::string>{}) << graph;
  const auto warnings = GraphFindings(graph, "warning", "alpha");
  ASSERT_EQ(warnings.size(), 1u) << graph;
  EXPECT_NE(warnings[0].find("bazel build"), std::string::npos);
  EXPECT_NE(warnings[0].find("//example/alpha:node"), std::string::npos);
  EXPECT_TRUE(env.has_manifest());
  bool beta_launched = false;
  std::istringstream lines{ReadIfExists(beta_runs)};
  for (std::string line; std::getline(lines, line);) {
    if (line.find("--describe") == std::string::npos &&
        line.starts_with("beta ")) {
      beta_launched = true;
    }
  }
  EXPECT_TRUE(beta_launched) << ReadIfExists(beta_runs);
}

// REQ-OPS-30
TEST(LauncherGraphTest, AnUnbuiltStudioBridgeIsAWarningAndLeavesTheSession) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  const std::string missing_bridge =
      env.dir.file("never_built_studio_bridge").string();
  env.options.start_studio_bridge = true;
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      missing_bridge;

  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string graph = env.graph_json();
  EXPECT_EQ(GraphErrors(graph), std::vector<std::string>{}) << graph;
  const auto warnings = GraphFindings(graph, "warning", "studio_bridge");
  ASSERT_EQ(warnings.size(), 1u) << graph;
  EXPECT_NE(warnings[0].find("bazel build //studio/bridge:studio_bridge"),
            std::string::npos);
  ASSERT_TRUE(env.has_manifest());
  const std::string manifest = env.manifest_text();
  EXPECT_NE(manifest.find("\"name\": \"alpha\""), std::string::npos);
  EXPECT_EQ(manifest.find("\"name\": \"studio_bridge\""), std::string::npos);
  EXPECT_NE(manifest.find("\"studio_bridge_left_out\": \"no binary at " +
                          missing_bridge),
            std::string::npos)
      << manifest;

  env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
      env.dir, "studio_late.sh",
      "#!/bin/sh\nsleep 10\n" +
          DescribingStub("studio_bridge", "//studio/bridge:studio_bridge")
              .substr(std::string_view{"#!/bin/sh\n"}.size()));
  env.options.studio_probe_grace = std::chrono::milliseconds{50};
  ++env.options.session_id;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string late =
      ReadTextFile(env.session_path(env.options.session_id) + "/manifest.json");
  EXPECT_EQ(late.find("\"name\": \"studio_bridge\""), std::string::npos)
      << late;
  EXPECT_NE(late.find("\"studio_bridge_left_out\": \"did not answer "
                      "--describe (no answer within 50 ms"),
            std::string::npos)
      << late;
  --env.options.session_id;

  env.options.describe_only = true;
  env.options.binary_overrides["//example/alpha:node"] =
      env.dir.file("never_built_alpha").string();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string refused = env.graph_json();
  EXPECT_EQ(GraphFindings(refused, "error", "alpha").size(), 1u) << refused;
  EXPECT_EQ(GraphFindings(refused, "error", "studio_bridge").size(), 0u)
      << refused;
}

// REQ-OPS-30
TEST(LauncherGraphTest, ABundleWithoutStudioRecordsWhyTheBridgeIsLeftOut) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  env.dir.write("bundle/bundle_manifest.toml",
                "bundle_version = 1\nconfig_path = \"robot.toml\"\n");
  env.options.bundle_dir = env.dir.file("bundle").string();
  env.options.start_studio_bridge = true;

  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  ASSERT_TRUE(env.has_manifest());
  const nlohmann::json manifest = LoadManifestJson(env.out_dir);
  EXPECT_NE(ManifestNode(manifest, "alpha"), nullptr);
  EXPECT_NE(ManifestNode(manifest, "beta"), nullptr);
  EXPECT_EQ(ManifestNode(manifest, "studio_bridge"), nullptr);
  const std::string reason = manifest.value("studio_bridge_left_out", "");
  EXPECT_TRUE(reason.starts_with("this bundle carries no Studio"))
      << manifest.dump(2);
}

TEST(LauncherGraphTest, ProbesRunInParallel) {
  SessionEnv env;
  const std::string started = env.dir.file("started").string();
  std::filesystem::create_directories(started);
  const auto together = [&](std::string_view node, std::string_view target) {
    const std::string stub = DescribingStub(node, target);
    constexpr std::string_view kShebang = "#!/bin/sh\n";
    return std::string{kShebang} + ": > '" + started + "/" + std::string{node} +
           "'\nwhile [ \"$(ls '" + started +
           "' | wc -l)\" -lt 3 ]; do sleep 0.01; done\n" +
           stub.substr(kShebang.size());
  };
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "pa.sh", together("alpha", "//example/alpha:node"));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "pb.sh", together("beta", "//example/beta:node"));
  env.options.binary_overrides["//talOS/bridge:hardware_node"] =
      WriteStub(env.dir, "ph.sh",
                together("hardware_node", "//talOS/bridge:hardware_node"));
  const auto specs = DiscoverNodes(
      config::ParseRobotConfig(env.options.config_path), env.options);
  ASSERT_EQ(specs.size(), 3u);
  std::vector<NodeDescription> described;
  DescribeGraph(specs, env.options, described);
  for (const auto& node : described) {
    EXPECT_TRUE(node.answered) << node.roster_name << ": " << node.error;
  }
}

// REQ-SAFE-28
TEST(LauncherGraphTest, NonCriticalActuatorOrTargetProducerRefusesLaunch) {
  const auto check_only_described = [](const std::string& record) {
    std::istringstream in{ReadIfExists(record)};
    bool saw_any = false;
    for (std::string line; std::getline(in, line);) {
      if (line.empty()) continue;
      saw_any = true;
      EXPECT_NE(line.find("--describe"), std::string::npos) << line;
    }
    EXPECT_TRUE(saw_any) << "expected --describe invocations";
  };
  const auto assert_refused = [&](const SessionEnv& env,
                                  const std::string& record) {
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(env.has_manifest());
    const std::string graph = env.graph_json();
    const std::size_t err_pos = graph.find("\"severity\": \"error\"");
    ASSERT_NE(err_pos, std::string::npos) << graph;
    const std::string diag = graph.substr(err_pos);
    EXPECT_NE(diag.find("alpha"), std::string::npos) << diag;
    EXPECT_NE(diag.find("critical"), std::string::npos) << diag;
    check_only_described(record);
  };

  for (const auto* section : {"motors", "digital_outputs", "pwm_outputs"}) {
    SCOPED_TRACE(section);
    SessionEnv env;
    const std::string record = env.dir.file("runs").string();
    env.SetRecordingAll(record);
    auto config = toml::parse_file(env.options.config_path);
    auto* alpha = config["subsystems"]["alpha"].as_table();
    alpha->erase("motors");
    alpha->insert_or_assign("critical", false);
    toml::table device;
    device.insert(section == std::string_view{"motors"}            ? "can_id"
                  : section == std::string_view{"digital_outputs"} ? "dio"
                                                                   : "channel",
                  1);
    alpha->insert_or_assign(section,
                            toml::table{{"output", std::move(device)}});
    std::ofstream{env.options.config_path} << config;
    assert_refused(env, record);
  }
  {
    SCOPED_TRACE("non_critical_target_producer");
    SessionEnv env;
    const std::string record = env.dir.file("runs").string();
    env.SetRecordingAll(record, {Sender("/beta/target/teleop")},
                        {Watcher("/beta/target/teleop")});
    auto config = toml::parse_file(env.options.config_path);
    auto* alpha = config["subsystems"]["alpha"].as_table();
    alpha->erase("motors");
    alpha->insert_or_assign("critical", false);
    auto* beta = config["subsystems"]["beta"].as_table();
    toml::table targets;
    targets.insert("teleop", toml::array{"teleop"});
    beta->insert_or_assign("targets", std::move(targets));
    std::ofstream{env.options.config_path} << config;
    assert_refused(env, record);
  }
}

// REQ-OPS-01
TEST(LauncherGraphTest, NonCriticalDescribeTimeoutAllowsPeersToLaunch) {
  SessionEnv env{
      0x0123456789ABCDEFULL, kStubThatHangsOnDescribe,
      DescribingStub("beta", "//example/beta:node", {Sender("/beta/state")})};
  env.MakeAlphaNonCritical();
  env.options.describe_timeout_ms = 5000;
  env.options.max_restarts = 0;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_TRUE(env.has_manifest());
  const std::string graph = env.graph_json();
  EXPECT_EQ(graph.find("\"severity\": \"error\""), std::string::npos) << graph;
  EXPECT_EQ(GraphFindings(graph, "warning", "alpha").size(), 1u) << graph;
}

TEST(LauncherGraphTest, NonCriticalDoesNotRelaxNamingRules) {
  SessionEnv env{0x0123456789ABCDEFULL,
                 DescribingStub("alpha", "//example/alpha:node",
                                {Sender("/invalid/topic")}),
                 DescribingStub("beta", "//example/beta:node")};
  env.MakeAlphaNonCritical();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(env.has_manifest());
}

// REQ-DEV-04
TEST(LauncherGraphTest, DescribeOnlyLintsWithoutStartingAnything) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(env.has_manifest());
  EXPECT_NE(env.graph_json().find("\"name\": \"beta\""), std::string::npos);
}

// REQ-DEV-04, REQ-OPS-01
TEST(LauncherGraphTest, DescribeOnlyReportsABrokenGraphAsAFailure) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node",
                     {Watcher("/alpha/status")})};
  env.options.describe_only = true;
  EXPECT_NE(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(env.has_manifest());
}

// REQ-CONTRACT-09
TEST(LauncherGraphTest, DescribeOnlyEnforcesTargetCoverageWhenRequired) {
  struct Row {
    const char* name;
    const char* robot_keys;
    bool refused;
  };
  for (const Row row : {
           Row{"optional_mode_coverage", "require_target_coverage = false\n",
               false},
           Row{"required_mode_coverage", "require_target_coverage = true\n",
               true},
           Row{"commissioned_mode_coverage", "commissioned = true\n", true},
       }) {
    SCOPED_TRACE(row.name);
    auto teleop_lane = Watcher("/alpha/target/teleop");
    auto auto_lane = Watcher("/alpha/target/auto");
    teleop_lane.flags = introspect::naming::kSourceFlagOptional;
    auto_lane.flags = introspect::naming::kSourceFlagOptional;
    SessionEnv env{0x0123456789ABCDEFULL,
                   DescribingStub("alpha", "//example/alpha:node",
                                  {teleop_lane, auto_lane}),
                   DescribingStub("beta", "//example/beta:node",
                                  {Sender("/alpha/target/teleop")})};
    env.SetConfig(row.robot_keys);
    env.options.describe_only = true;
    EXPECT_EQ(Launcher{env.options}.Run(), row.refused ? 1 : 0);
    EXPECT_FALSE(env.has_manifest());
    const std::string graph = env.graph_json();
    const auto uncovered = GraphFindings(graph, "error", "alpha");
    if (row.refused) {
      ASSERT_EQ(uncovered.size(), 1u) << graph;
      EXPECT_NE(uncovered[0].find("autonomous"), std::string::npos);
      EXPECT_NE(uncovered[0].find("/alpha/target/auto"), std::string::npos);
    } else {
      EXPECT_EQ(GraphErrors(graph), std::vector<std::string>{}) << graph;
      EXPECT_EQ(GraphFindings(graph, "warning", "/alpha/target/auto").size(),
                1u)
          << graph;
    }
  }
}

TEST(LauncherGraphTest, WarnsWhenABinaryDisagreesWithTheConfigAboutItsName) {
  ScopedTempDir dir;
  NodeSpec spec;
  spec.name = "alpha";
  spec.target = "//example/alpha:node";
  spec.binary_path = WriteStub(dir, "renamed.sh",
                               DescribingStub("gamma", "//example/gamma:node",
                                              {Sender("/gamma/state")}));
  LauncherOptions options;
  std::vector<NodeDescription> described;
  const auto diagnostics = DescribeGraph({spec}, options, described);
  ASSERT_EQ(described.size(), 1u);
  ASSERT_TRUE(described[0].answered) << described[0].error;
  EXPECT_EQ(described[0].declared.name, "gamma");
  EXPECT_EQ(described[0].roster_name, "alpha");
  EXPECT_TRUE(std::any_of(diagnostics.begin(), diagnostics.end(),
                          [](const introspect::naming::Diagnostic& d) {
                            return d.severity ==
                                       introspect::naming::Severity::WARNING &&
                                   d.subject == "alpha";
                          }));
}

// REQ-OPS-01
TEST(LauncherGraphTest, ProbeReportsWhyABinaryCannotRun) {
  introspect::Description out;
  std::string error;
  EXPECT_FALSE(ProbeDescribe({"/nonexistent/talos_node", "--describe"}, kHang,
                             out, error));
  EXPECT_NE(error.find("execv"), std::string::npos) << error;
  EXPECT_NE(error.find("/nonexistent/talos_node"), std::string::npos) << error;
  EXPECT_NE(error.find(std::strerror(ENOENT)), std::string::npos) << error;
}

TEST(LauncherTest, ARefusedSetpgidOfAGroupLeaderStillEntersItsGroup) {
  int results[2];
  ASSERT_EQ(::pipe(results), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(results[0]);
    ChildReport report;
    report.fatal = ::setsid() < 0 || !EnterOwnProcessGroup(report);
    [[maybe_unused]] const ssize_t written =
        ::write(results[1], &report, sizeof report);
    ::_exit(0);
  }
  ::close(results[1]);
  ChildReport report;
  const ssize_t got = ::read(results[0], &report, sizeof report);
  ::close(results[0]);
  ::waitpid(child, nullptr, 0);
  ASSERT_EQ(got, static_cast<ssize_t>(sizeof report));
  EXPECT_FALSE(report.fatal);
  EXPECT_EQ(report.code, EPERM);
  EXPECT_EQ(report.attempts, 1);
  EXPECT_FALSE(report.new_session);
  EXPECT_EQ(report.pid, child);
  EXPECT_EQ(report.pgrp, child);
  EXPECT_EQ(report.sid, child);
}

TEST(LauncherTest, ChildReportsReadPastARecoveredRefusal) {
  ChildReport refusal;
  refusal.step = ChildStep::kProcessGroup;
  refusal.code = EPERM;
  refusal.attempts = 3;
  refusal.new_session = true;
  refusal.pid = 812;
  refusal.pgrp = 640;
  refusal.sid = 101;
  refusal.ppid = 640;
  ChildReport exec_failure;
  exec_failure.code = ENOENT;
  exec_failure.fatal = true;
  for (const bool then_fails : {false, true}) {
    int pipe_ends[2];
    ASSERT_EQ(::pipe(pipe_ends), 0);
    ASSERT_EQ(::write(pipe_ends[1], &refusal, sizeof refusal),
              static_cast<ssize_t>(sizeof refusal));
    if (then_fails) {
      ASSERT_EQ(::write(pipe_ends[1], &exec_failure, sizeof exec_failure),
                static_cast<ssize_t>(sizeof exec_failure));
    }
    ::close(pipe_ends[1]);
    std::ostringstream notes;
    const std::optional<ChildReport> fatal =
        ReadChildReports(pipe_ends[0], "/bin/alpha", 812, EACCES, notes);
    ::close(pipe_ends[0]);
    EXPECT_NE(notes.str().find("pgrp 640, sid 101"), std::string::npos);
    EXPECT_NE(notes.str().find(std::strerror(EACCES)), std::string::npos);
    ASSERT_EQ(fatal.has_value(), then_fails);
    if (then_fails) {
      EXPECT_EQ(fatal->step, ChildStep::kExec);
      EXPECT_EQ(fatal->code, ENOENT);
    }
  }
}

TEST(LauncherGraphTest, TransientProbeSpawnFailureIsRetried) {
  ScopedTempDir dir;
  NodeSpec spec{"alpha", "//example/alpha:node",
                WriteStub(dir, "transient.sh",
                          DescribingStub("alpha", "//example/alpha:node",
                                         {Sender("/alpha/state")}))};
  LauncherOptions options;
  options.probe_spawn_failures["alpha"] = 2;
  std::vector<NodeDescription> described;
  const auto diagnostics = DescribeGraph({spec}, options, described);
  ASSERT_EQ(described.size(), 1u);
  EXPECT_TRUE(described[0].answered) << described[0].error;
  for (const auto& diagnostic : diagnostics) {
    EXPECT_NE(diagnostic.subject, "alpha") << diagnostic.message;
  }
}

std::string TwoPassStub(const introspect::Description& pass1,
                        const introspect::Description& pass2,
                        const std::string& save_graph_path = {},
                        const std::string& log_args_path = {}) {
  std::string out = "#!/bin/sh\n";
  if (!log_args_path.empty()) {
    out += "echo \"$@\" >> '" + log_args_path + "'\n";
  }
  out +=
      "describe=0\ngraph=''\n"
      "while [ $# -gt 0 ]; do\n"
      "  case \"$1\" in\n"
      "    --describe) describe=1 ;;\n"
      "    --graph) shift; graph=\"$1\" ;;\n"
      "  esac\n  shift\ndone\n"
      "[ $describe = 1 ] || exit 0\n"
      "if [ -z \"$graph\" ]; then\n"
      "  cat <<'TALOS_DESCRIBE'\n" +
      introspect::DescribeToJson(pass1) + "TALOS_DESCRIBE\n  exit 0\nfi\n";
  if (!save_graph_path.empty()) {
    out += "cp \"$graph\" '" + save_graph_path + "'\n";
  }
  out += "cat <<'TALOS_DESCRIBE'\n" + introspect::DescribeToJson(pass2) +
         "TALOS_DESCRIBE\n";
  return out;
}

std::string GraphReaderStub(std::string_view node, std::string_view target,
                            const std::string& record) {
  introspect::Description first = MakeDescription(node, target);
  first.reads_graph = true;
  introspect::Description second = first;
  auto observed = Watcher("/alpha/state");
  observed.flags = introspect::naming::kSourceFlagObserver;
  second.sources = {observed};
  return TwoPassStub(first, second, record + "/graph", record + "/args");
}

TEST(LauncherGraphTest, AGraphReaderIsDescribedAgainWithTheOtherNodesGraph) {
  ScopedTempDir dir;
  const std::string record = dir.file("record").string();
  std::filesystem::create_directories(record);
  NodeSpec alpha{"alpha", "//example/alpha:node",
                 WriteStub(dir, "ga.sh",
                           DescribingStub("alpha", "//example/alpha:node",
                                          {Sender("/alpha/state")}))};
  NodeSpec gamma{
      "gamma", "//example/gamma:node",
      WriteStub(dir, "gg.sh",
                GraphReaderStub("gamma", "//example/gamma:node", record))};
  LauncherOptions options;
  options.output_dir = dir.file("out").string();
  std::vector<NodeDescription> described;
  const auto diagnostics = DescribeGraph({gamma, alpha}, options, described);

  ASSERT_EQ(described.size(), 2u);
  ASSERT_TRUE(described[0].answered) << described[0].error;
  EXPECT_TRUE(described[0].declared.reads_graph);
  ASSERT_EQ(described[0].declared.sources.size(), 1u);
  EXPECT_TRUE(described[0].declared.sources[0].observer());

  introspect::DeclaredGraph graph;
  std::string error;
  ASSERT_TRUE(introspect::DescribeReader::ParseGraph(
      ReadTextFile(record + "/graph"), graph, error))
      << error;
  ASSERT_EQ(graph.size(), 1u);
  EXPECT_EQ(graph[0].name, "alpha");
  EXPECT_EQ(graph[0].sources.at(0).schema, Sender("/alpha/state").schema);
  EXPECT_FALSE(std::any_of(diagnostics.begin(), diagnostics.end(),
                           [](const introspect::naming::Diagnostic& d) {
                             return d.subject == "/alpha/state" &&
                                    d.severity ==
                                        introspect::naming::Severity::WARNING;
                           }));
}

// REQ-OPS-55
TEST(LauncherGraphTest,
     TelemetrySeesOtherGraphReadersPass1StaticSenderAndNotItsOwn) {
  ScopedTempDir dir;
  const std::string saved_graph = dir.file("graph").string();
  auto teleop_p1 = MakeDescription(
      "teleop", "//example/teleop:node",
      {Sender("/teleop/status"), Watcher("/hw/state/driver_station")});
  teleop_p1.reads_graph = true;
  auto teleop_p2 = teleop_p1;
  teleop_p2.sources.push_back(Sender("/alpha/target/teleop"));

  auto telemetry_p1 = MakeDescription("telemetry", "//example/telemetry:node",
                                      {Sender("/talos/telemetry")});
  telemetry_p1.reads_graph = true;
  auto telemetry_p2 = telemetry_p1;
  for (std::string topic : {"/alpha/state", "/teleop/status"}) {
    auto obs = Watcher(std::move(topic));
    obs.flags = introspect::naming::kSourceFlagObserver;
    telemetry_p2.sources.push_back(obs);
  }

  NodeSpec alpha{"alpha", "//example/alpha:node",
                 WriteStub(dir, "p1a.sh",
                           DescribingStub("alpha", "//example/alpha:node",
                                          {Sender("/alpha/state")}))};
  NodeSpec teleop{"teleop", "//example/teleop:node",
                  WriteStub(dir, "p1t.sh", TwoPassStub(teleop_p1, teleop_p2))};
  NodeSpec telemetry{
      "telemetry", "//example/telemetry:node",
      WriteStub(dir, "p1m.sh",
                TwoPassStub(telemetry_p1, telemetry_p2, saved_graph))};
  LauncherOptions options;
  options.output_dir = dir.file("out").string();
  std::vector<NodeDescription> described;
  DescribeGraph({telemetry, teleop, alpha}, options, described);
  ASSERT_EQ(described.size(), 3u);
  for (const auto& d : described) EXPECT_TRUE(d.answered) << d.error;

  introspect::DeclaredGraph graph;
  std::string error;
  ASSERT_TRUE(introspect::DescribeReader::ParseGraph(ReadTextFile(saved_graph),
                                                     graph, error))
      << error;
  ASSERT_EQ(graph.size(), 2u);
  const auto find_node = [&](std::string_view name) {
    return std::find_if(graph.begin(), graph.end(),
                        [&](const auto& d) { return d.name == name; });
  };
  EXPECT_NE(find_node("alpha"), graph.end());
  EXPECT_EQ(find_node("telemetry"), graph.end());
  const auto teleop_it = find_node("teleop");
  ASSERT_NE(teleop_it, graph.end());
  ASSERT_EQ(teleop_it->sources.size(), 1u);
  EXPECT_EQ(teleop_it->sources[0].kind, event::SourceKind::SENDER);
  EXPECT_EQ(teleop_it->sources[0].name, "/teleop/status");
}

TEST(LauncherGraphTest, AGraphFileThatCannotBeWrittenRefusesTheLaunch) {
  for (const std::string_view file :
       {kSessionQuietFiles[2], kSessionQuietFiles[1]}) {
    SessionEnv env;
    const std::string record = env.dir.file("record").string();
    std::filesystem::create_directories(record);
    env.options.binary_overrides["//example/alpha:node"] =
        WriteStub(env.dir, "ua.sh",
                  DescribingStub("alpha", "//example/alpha:node",
                                 {Sender("/alpha/state")}));
    env.options.binary_overrides["//example/beta:node"] =
        WriteStub(env.dir, "ub.sh",
                  GraphReaderStub("beta", "//example/beta:node", record));
    std::filesystem::create_directories(env.out_dir + "/" + std::string{file});
    EXPECT_EQ(Launcher{env.options}.Run(), 1) << file;
    EXPECT_FALSE(env.has_manifest()) << file;
  }
}

TEST(LauncherBundleTest, ResolveBinaryPrefersOverrideThenBazelBin) {
  std::map<std::string, std::string> overrides;
  overrides["//example/alpha:node"] = "/bin/alpha";
  overrides["@override_mod//:node"] = "/bin/override_mod";
  EXPECT_EQ(ResolveBinary("//example/alpha:node", overrides), "/bin/alpha");
  EXPECT_EQ(ResolveBinary("@override_mod//:node", overrides),
            "/bin/override_mod");
  EXPECT_EQ(ResolveBinary("//example/beta:node", overrides),
            "bazel-bin/example/beta/node");
  EXPECT_EQ(ResolveBinary("@wrist//:node", overrides),
            "bazel-bin/external/wrist+/node");
  EXPECT_EQ(ResolveBinary("@wrist//pkg:node", overrides),
            "bazel-bin/external/wrist+/pkg/node");
  EXPECT_EQ(ResolveBinary("@@wrist+//:node", overrides),
            "bazel-bin/external/wrist+/node");
  EXPECT_EQ(ResolveBinary("@@wrist+//pkg:node", overrides),
            "bazel-bin/external/wrist+/pkg/node");
  overrides["@@wrist+//:node"] = "/opt/talos/bundles/current/bin/wrist";
  EXPECT_EQ(ResolveBinary("@wrist//:node", overrides),
            "/opt/talos/bundles/current/bin/wrist");
  EXPECT_EQ(ResolveBinary("@@wrist+//:node", overrides),
            "/opt/talos/bundles/current/bin/wrist");
}

TEST(LauncherBundleTest, RepoMappingResolvesCustomApparentAndCanonicalNames) {
  const RepoMapping mapping = ParseRepoMapping(
      ",my_talos,talos+\n"
      ",legacy_talos,talos~\n"
      ",robot,_main\n"
      "talos+,rules_cc,rules_cc+\n"
      "malformed_line\n");
  ASSERT_EQ(mapping.size(), 3U);
  EXPECT_EQ(mapping.at("my_talos"), "talos+");
  EXPECT_EQ(mapping.at("legacy_talos"), "talos~");
  EXPECT_EQ(mapping.at("robot"), "_main");

  const std::map<std::string, std::string> empty;
  EXPECT_EQ(ResolveBinary("@my_talos//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos+/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@legacy_talos//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos~/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@@talos~//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos~/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@@plain_canon//pkg:node", empty, mapping),
            "bazel-bin/external/plain_canon/pkg/node");
  EXPECT_EQ(ResolveBinary("@robot//gate:node", empty, mapping),
            "bazel-bin/gate/node");
  EXPECT_EQ(ResolveBinary("@@//gate:node", empty, mapping),
            "bazel-bin/gate/node");
  EXPECT_EQ(ResolveBinary("@@_main//gate:node", empty, mapping),
            "bazel-bin/gate/node");

  EXPECT_EQ(NormalizeTargetKey("@my_talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos+//talOS/teleop:node", mapping));
  EXPECT_EQ(NormalizeTargetKey("@legacy_talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos~//talOS/teleop:node", mapping));
  EXPECT_NE(NormalizeTargetKey("@talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos+//talOS/teleop:node", mapping));
  EXPECT_EQ(NormalizeTargetKey("@robot//gate:node", mapping), "//gate:node");
  EXPECT_EQ(NormalizeTargetKey("@@//gate:node", mapping), "//gate:node");
  EXPECT_EQ(NormalizeTargetKey("@@_main//gate:node", mapping), "//gate:node");

  std::map<std::string, std::string> overrides{
      {"@@talos+//talOS/teleop:node", "/bundle/bin/teleop"},
      {"@@talos~//talOS/telemetry:node", "/bundle/bin/telemetry"}};
  EXPECT_EQ(ResolveBinary("@my_talos//talOS/teleop:node", overrides, mapping),
            "/bundle/bin/teleop");
  EXPECT_EQ(
      ResolveBinary("@legacy_talos//talOS/telemetry:node", overrides, mapping),
      "/bundle/bin/telemetry");

  ScopedTempDir dir;
  dir.write("launcher.runfiles/_repo_mapping", ",custom_talos,talos+\n");
  const RepoMapping loaded = LoadRepoMapping(dir.file("launcher").string());
  ASSERT_EQ(loaded.size(), 1U);
  EXPECT_EQ(loaded.at("custom_talos"), "talos+");
}

TEST(LauncherBundleTest, LoadBundleParsesManifestAndOverrides) {
  ScopedTempDir dir;
  const std::string bundle_dir = dir.path().string();
  const std::string cfg_path =
      dir.write("config/robot.toml",
                "[robot]\nname = \"bundle_bot\"\nperiod_us = 5000\n")
          .string();
  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n"
            "config_sha256 = \"abc123\"\n\n[[nodes]]\nname = \"alpha\"\n"
            "targets = [\"//example/alpha:node\", \"//example/alpha:alias\"]\n"
            "binary = \"bin/alpha\"\nlanguage = \"cpp\"\n");
  WriteStub(dir, "bin/alpha", "#!/bin/sh\nexit 0\n");

  LauncherOptions options;
  options.bundle_dir = bundle_dir;
  std::string error;
  EXPECT_TRUE(LoadBundle(options, error)) << error;
  EXPECT_EQ(options.config_path, cfg_path);
  EXPECT_EQ(options.binary_overrides["//example/alpha:node"],
            bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.binary_overrides["alpha"], bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.binary_overrides["//example/alpha:alias"],
            bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.bundle_config_sha256, "abc123");

  dir.write("bundle_manifest.toml", "nodes = [\n");
  LauncherOptions broken;
  broken.bundle_dir = bundle_dir;
  EXPECT_FALSE(LoadBundle(broken, error));
}

// REQ-OPS-25
TEST(LauncherBundleTest, LoadBundleAndManifestCarryTalosRevisionWhenPresent) {
  ScopedTempDir dir;
  dir.write("config/robot.toml", "[robot]\n");
  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n"
            "git_revision = \"1111aaaa\"\ngit_dirty = false\n"
            "talos_git_revision = \"2222bbbb\"\ntalos_git_dirty = true\n");

  LauncherOptions options;
  options.bundle_dir = dir.path().string();
  std::string error;
  ASSERT_TRUE(LoadBundle(options, error)) << error;
  EXPECT_EQ(options.bundle_git_revision, "1111aaaa");
  EXPECT_FALSE(options.bundle_git_dirty);
  EXPECT_EQ(options.bundle_talos_git_revision, "2222bbbb");
  EXPECT_TRUE(options.bundle_talos_git_dirty);

  SessionManifest dual;
  dual.git_revision = options.bundle_git_revision;
  dual.git_dirty = options.bundle_git_dirty;
  dual.talos_git_revision = options.bundle_talos_git_revision;
  dual.talos_git_dirty = options.bundle_talos_git_dirty;
  const std::string dual_json = dual.ToJson();
  EXPECT_NE(dual_json.find("\"talos_git_revision\": \"2222bbbb\""),
            std::string::npos);
  EXPECT_NE(dual_json.find("\"talos_git_dirty\": true"), std::string::npos);

  SessionManifest single;
  single.git_revision = "1111aaaa";
  const std::string single_json = single.ToJson();
  EXPECT_EQ(single_json.find("talos_git_revision"), std::string::npos);
  EXPECT_EQ(single_json.find("talos_git_dirty"), std::string::npos);
}

// REQ-OPS-30
TEST(LauncherBundleTest, BundledStudioResolvesThroughTheStudioKeys) {
  ScopedTempDir dir;
  const std::string bundle_dir = dir.path().string();
  dir.write("config/robot.toml", "[robot]\n");
  std::filesystem::create_directories(dir.file("studio/webroot"));
  const std::string bridge =
      WriteStub(dir, "studio/studio_bridge", "#!/bin/sh\nexit 0\n");
  const auto write_manifest = [&](bool studio) {
    std::string text =
        "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n";
    if (studio) {
      text +=
          "\n[studio]\nbridge = \"studio/studio_bridge\"\n"
          "targets = [\"//viewer:bridge\"]\nwebroot = \"studio/webroot\"\n";
    }
    dir.write("bundle_manifest.toml", text);
  };

  write_manifest(true);
  LauncherOptions options;
  options.bundle_dir = bundle_dir;
  options.start_studio_bridge = true;
  std::string error;
  ASSERT_TRUE(LoadBundle(options, error)) << error;

  config::RobotConfig robot;
  robot.studio.bridge = "//viewer:bridge";
  EXPECT_EQ(MakeNodeSpec(kStudioBridgeName, robot.studio.bridge, options, true)
                .binary_path,
            bridge);
  EXPECT_EQ(MakeNodeSpec(kStudioBridgeName, "//studio/bridge:studio_bridge",
                         options, true)
                .binary_path,
            bridge);
  EXPECT_EQ(std::filesystem::path{EffectiveStudioWebroot(robot, options)},
            std::filesystem::absolute(bundle_dir + "/studio/webroot")
                .lexically_normal());
  robot.studio.webroot = "/srv/studio";
  EXPECT_EQ(EffectiveStudioWebroot(robot, options), "/srv/studio");

  write_manifest(false);
  LauncherOptions bare;
  bare.bundle_dir = bundle_dir;
  bare.start_studio_bridge = true;
  ASSERT_TRUE(LoadBundle(bare, error)) << error;
  const auto nodes =
      DiscoverNodes(config::ParseRobotConfigString(FixtureTomlText()), bare);
  EXPECT_EQ(std::count_if(
                nodes.begin(), nodes.end(),
                [](const NodeSpec& n) { return n.name == kStudioBridgeName; }),
            0);
}

TEST(LauncherBundleTest, FileSha256MatchesTheStandardDigest) {
  ScopedTempDir dir;
  const auto digest = [&](std::string_view bytes) {
    return FileSha256(dir.write("input", bytes).string());
  };
  EXPECT_EQ(digest(""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(digest("abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(digest("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  EXPECT_EQ(digest(std::string(1000000, 'a')),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  EXPECT_EQ(FileSha256(dir.file("missing").string()), "");
}

TEST(LauncherTest, RunHistoryKeepsFirstAndNewestRunsAndCountsTheRest) {
  NodeProcessInfo proc;
  const int total = static_cast<int>(kMaxRecordedRuns) + 8;
  for (int pid = 1; pid <= total; ++pid) {
    proc.BeginRun(pid);
    proc.exit_signal = SIGKILL;
    proc.EndRun(kRunStalled);
  }
  ASSERT_EQ(proc.runs.size(), kMaxRecordedRuns);
  EXPECT_EQ(proc.runs_dropped, 8u);
  EXPECT_EQ(proc.runs.front().pid, 1);
  EXPECT_EQ(proc.runs[1].pid, 10);
  EXPECT_EQ(proc.runs.back().pid, total);
  EXPECT_EQ(proc.runs.back().reason, kRunStalled);
  EXPECT_EQ(proc.runs.back().exit_signal, SIGKILL);
}

TEST(LauncherTest, RunEndReasonKeepsACrashDuringAStop) {
  const auto exited = [](int code) { return code << 8; };
  EXPECT_EQ(RunEndReason({}, false, exited(0)), kRunExit);
  EXPECT_EQ(RunEndReason({}, false, SIGSEGV), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStalled, false, SIGKILL), kRunStalled);
  EXPECT_EQ(RunEndReason(kRunEndpointMismatch, true, exited(0)),
            kRunEndpointMismatch);
  EXPECT_EQ(RunEndReason(kRunStop, true, exited(0)), kRunStop);
  EXPECT_EQ(RunEndReason({}, true, SIGTERM), kRunStop);
  EXPECT_EQ(RunEndReason(kRunStop, true, SIGABRT), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStop, true, exited(1)), kRunCrash);
  EXPECT_EQ(RunEndReason(kRunStopTimeout, true, SIGKILL), kRunStopTimeout);
  EXPECT_EQ(RunEndReason(kRunStopTimeout, true, SIGINT), kRunStop);
}

// REQ-OPS-30
TEST(LauncherBundleTest, LauncherRunsFromBundleDirectoryWithDescribeOnly) {
  ScopedTempDir dir;
  dir.write("config/robot.toml",
            "[robot]\nname = \"bundle_robot\"\nperiod_us = 5000\n"
            "[subsystems.alpha]\nnode = \"//bundle/alpha:node\"\n"
            "period_us = 5000\n"
            "[subsystems.alpha.motors.m1]\ntype = \"TalonFX\"\n"
            "bus = \"rio\"\ncan_id = 1\n");
  std::filesystem::create_directories(dir.file("bin"));
  WriteStub(
      dir, "bin/alpha",
      DescribingStub("alpha", "//bundle/alpha:node", {Sender("/alpha/state")}));
  WriteStub(dir, "bin/hardware_node",
            DescribingStub("hardware_node", "//talOS/bridge:hardware_node",
                           {Watcher("/alpha/state")}));
  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n\n"
            "[[nodes]]\nname = \"hardware_node\"\n"
            "targets = [\"//talOS/bridge:hardware_node\"]\n"
            "binary = \"bin/hardware_node\"\nlanguage = \"cpp\"\n\n"
            "[[nodes]]\nname = \"alpha\"\n"
            "targets = [\"//bundle/alpha:node\"]\n"
            "binary = \"bin/alpha\"\nlanguage = \"cpp\"\n\n"
            "[studio]\nbridge = \"studio/studio_bridge\"\n"
            "targets = [\"//studio/bridge:studio_bridge\"]\n"
            "webroot = \"studio/webroot\"\n");
  std::filesystem::create_directories(dir.file("studio/webroot"));
  WriteStub(dir, "studio/studio_bridge",
            "#!/bin/sh\necho 'cannot load libstudio' >&2\nexit 127\n");

  LauncherOptions options;
  options.bundle_dir = dir.path().string();
  options.describe_only = true;
  options.start_studio_bridge = true;
  options.output_dir = dir.file("logs").string();
  options.session_id = 1;

  EXPECT_EQ(Launcher{options}.Run(), 0);
  const std::string graph = ReadTextFile(dir.file("logs/1/graph.json"));
  EXPECT_EQ(GraphErrors(graph), std::vector<std::string>{}) << graph;
  EXPECT_EQ(GraphFindings(graph, "warning", "studio_bridge").size(), 1u)
      << graph;
}

void WriteSessionManifest(const std::string& dir, uint64_t id, int64_t start_s,
                          int64_t end_s = 0, bool summarized = true) {
  std::filesystem::create_directories(dir);
  SessionManifest manifest;
  manifest.session_id = id;
  manifest.output_dir = dir;
  manifest.start_wall_ns = start_s * 1'000'000'000;
  manifest.end_wall_ns = end_s * 1'000'000'000;
  manifest.final_version = end_s != 0 && summarized;
  WriteTextFile(dir + "/manifest.json", manifest.ToJson());
}

void WriteDriverStationLog(const std::string& dir, const std::string& node,
                           uint64_t id, const std::vector<bool>& fms,
                           std::size_t pad_bytes = 0) {
  using D = talos::Descriptor<hardware::Packet>;
  event::Registration source;
  source.id = 1;
  source.kind = event::SourceKind::WATCHER;
  source.name = hardware::kDriverStationTopic;
  source.message_bytes = sizeof(hardware::Packet);
  source.schema = {std::string{D::kName}, D::kHash, {}};
  event::Registration timer;
  timer.id = 2;
  timer.kind = event::SourceKind::TIMER;
  timer.name = "pad";
  timer.message_bytes = 64;
  timer.period_ns = 1'000'000;
  event::log::LogWriter writer{
      dir + "/" + node + ".tlog", node,
      event::log::LogWriterOptions{8192, 1, /*background=*/false}, id};
  writer.start({source, timer},
               event::MonotonicTime::from_nanos(1'000'000'000));
  uint64_t index = 0;
  for (const bool attached : fms) {
    driver_station::DriverStationData ds;
    ds.sample_time_us = index + 1;
    ds.mode_since_us = 1;
    ds.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                   driver_station::kTeleop |
                   (attached ? driver_station::kFmsAttached : 0u);
    hardware::Packet packet{};
    packet.size =
        static_cast<uint32_t>(driver_station::Encode(ds, packet.data));
    event::Context ctx{};
    ctx.kind = event::EventKind::MESSAGE;
    ctx.source_id = 1;
    ctx.dispatch_index = ++index;
    ctx.event_time =
        event::MonotonicTime::from_nanos(1'000'000'000 + int64_t(index));
    ctx.now = ctx.event_time;
    writer.dispatch(ctx, std::as_bytes(std::span{&packet, 1}));
  }
  const std::vector<uint8_t> pad(64, 0xA5);
  for (std::size_t bytes = 0; bytes < pad_bytes; bytes += 128) {
    event::Context ctx{};
    ctx.kind = event::EventKind::TIMER;
    ctx.source_id = 2;
    ctx.dispatch_index = ++index;
    ctx.event_time =
        event::MonotonicTime::from_nanos(1'000'000'000 + int64_t(index));
    ctx.now = ctx.event_time;
    writer.dispatch(ctx, std::as_bytes(std::span{pad}));
  }
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
}

void WriteOldFormatSession(const std::string& dir, uint64_t id,
                           int64_t start_s) {
  WriteSessionManifest(dir, id, start_s);
  WriteDriverStationLog(dir, "late", id, {true});
  std::fstream log{dir + "/late.tlog",
                   std::ios::binary | std::ios::in | std::ios::out};
  const uint32_t old_version = event::log::OLDEST_READABLE_VERSION - 1;
  log.seekp(offsetof(event::log::FileHeader, version));
  log.write(reinterpret_cast<const char*>(&old_version), sizeof old_version);
}

void WriteBridgeStatusLog(const std::string& dir, uint64_t id,
                          uint16_t protocol_version) {
  event::Registration status_source;
  status_source.id = 1;
  status_source.kind = event::SourceKind::SENDER;
  status_source.name = std::string{::bridge::topics::kStatus};
  status_source.message_bytes = sizeof(::bridge::BridgeStatus);
  status_source.schema = schema::Of<::bridge::BridgeStatus>();
  event::log::LogWriter writer{
      dir + "/hardware_node.tlog", "hardware_node",
      event::log::LogWriterOptions{1 << 14, 1, /*background=*/false}, id};
  writer.start({status_source},
               event::MonotonicTime::from_nanos(1'000'000'000));
  ::bridge::BridgeStatus status{};
  status.mutate_protocol_version_id(protocol_version);
  event::Context ctx{};
  ctx.kind = event::EventKind::SEND;
  ctx.event_time = event::MonotonicTime::from_nanos(1'020'000'000);
  ctx.now = ctx.event_time;
  ctx.publish_time = ctx.event_time;
  writer.send(ctx, 1, std::as_bytes(std::span{&status, 1}), 0, 1);
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
}

uintmax_t DirectoryBytes(const std::string& dir) {
  uintmax_t bytes = 0;
  for (const auto& file : std::filesystem::recursive_directory_iterator{dir}) {
    if (file.is_regular_file()) bytes += file.file_size();
  }
  return bytes;
}

std::map<std::string, std::string> DirectoryContents(const std::string& dir) {
  std::map<std::string, std::string> contents;
  for (const auto& file : std::filesystem::recursive_directory_iterator{dir}) {
    if (!file.is_regular_file()) continue;
    contents[std::filesystem::relative(file.path(), dir).string()] =
        ReadTextFile(file.path());
  }
  return contents;
}

std::map<std::string, std::map<std::string, std::string>>
SeedSessionsAboveRetentionCap(const std::string& root) {
  std::map<std::string, std::map<std::string, std::string>> seeded;
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] : {std::pair{100, 3}, std::pair{101, 2}}) {
    const std::string dir = root + "/" + std::to_string(id);
    WriteSessionManifest(dir, static_cast<uint64_t>(id), 1000 + id, 1100 + id);
    WriteTestLog(dir + "/alpha.tlog", "alpha", static_cast<uint64_t>(id),
                 {1'000'000});
    std::filesystem::last_write_time(dir, now - std::chrono::hours{age});
    seeded[dir] = DirectoryContents(dir);
  }
  return seeded;
}

void ExpectSeededUntouched(
    const std::map<std::string, std::map<std::string, std::string>>& seeded) {
  for (const auto& [dir, contents] : seeded) {
    EXPECT_TRUE(std::filesystem::exists(dir)) << "retention pruned " << dir;
    EXPECT_EQ(DirectoryContents(dir), contents) << "retention altered " << dir;
  }
}

constexpr uint64_t kFixtureRetentionFloorBaseBytes =
    10'000'000 + (3 + 1) * kChildOutputLogMaxBytes;

auto LockNoRoomAfter(int no_room_calls) {
  return [calls = 0, no_room_calls](std::string& error, bool* no_room) mutable {
    if (calls++ < no_room_calls) {
      error = "cannot open the session lock: No space left on device";
      *no_room = true;
      return std::optional<SessionLock>{};
    }
    return SessionLock::Acquire(error, no_room);
  };
}

pid_t ForkLauncher(const LauncherOptions& options) {
  const pid_t child = ::fork();
  if (child == 0) {
    ::signal(SIGINT, SIG_DFL);
    ::_exit(Launcher{options}.Run());
  }
  return child;
}

bool SegmentLeft(const std::string& topic) {
  const std::string name = ShmObjectName(topic);
  const int fd = ::shm_open(name.c_str(), O_RDONLY, 0);
  if (fd < 0) return false;
  ::close(fd);
  ::shm_unlink(name.c_str());
  return true;
}

TEST(LauncherSessions, TwoLaunchesPreserveBothSessions) {
  SessionEnv env{1};
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  const std::string first =
      ReadTextFile(env.session_path(1) + "/manifest.json");
  env.options.session_id = 2;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_EQ(ReadTextFile(env.session_path(1) + "/manifest.json"), first);
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionDeletesOnlyOldSessions) {
  SessionEnv env{1};
  env.SetConfig("log_keep_sessions = 2\n");
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  env.options.session_id = 2;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  const auto old =
      std::filesystem::file_time_type::clock::now() - std::chrono::hours{1};
  std::filesystem::last_write_time(env.session_path(1), old);
  WriteTextFile(env.options.output_dir + "/unrelated/keep", "untouched");
  env.options.session_id = 3;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(3) + "/manifest.json"));
  EXPECT_EQ(ReadTextFile(env.options.output_dir + "/unrelated/keep"),
            "untouched");
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionPassesOverLockedSessions) {
  if (::geteuid() == 0) GTEST_SKIP() << "root reads and removes any directory";
  SessionEnv env{4};
  env.SetConfig("log_keep_sessions = 1\n");
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const int id : {1, 2, 3}) {
    const std::string dir = env.session_path(id);
    WriteTextFile(dir + "/manifest.json", "{}\n");
    std::filesystem::last_write_time(dir, now - std::chrono::hours{4 - id});
  }
  const std::string unreadable = env.session_path(1);
  const std::string unremovable = env.session_path(2);
  ASSERT_EQ(::chmod(unreadable.c_str(), 0), 0);
  ASSERT_EQ(::chmod(unremovable.c_str(), 0555), 0);
  const int result = Launcher{env.options}.Run();
  ::chmod(unreadable.c_str(), 0755);
  ::chmod(unremovable.c_str(), 0755);
  EXPECT_EQ(result, 0);
  EXPECT_FALSE(std::filesystem::exists(env.session_path(3)));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(4) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionPrunesReplayOutputAndAbandonedLaunchesOnly) {
  SessionEnv env{14};
  env.SetConfig("log_keep_sessions = 2\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {5, 6, 7, 8, 9, 10, 11, 12, 13, 2026}) {
    std::filesystem::create_directories(dir(id));
  }
  WriteTextFile(dir(5) + "/" + std::string{kRetentionRecordFile},
                "retention removes session\n");
  WriteTestLog(dir(6) + "/consumer.tlog", "consumer", 6, {1'000'000});
  WriteTextFile(dir(7) + "/manifest.json", "{}\n");
  WriteTextFile(dir(9) + "/declared_graph.json", "[]\n");
  WriteTextFile(dir(9) + "/consumer.tlog", "");
  WriteTextFile(dir(10) + "/manifest.json", "{}\n");
  WriteTestLog(dir(12) + "/other.tlog", "other", 99, {1'000'000});
  WriteTextFile(dir(13) + "/graph.json", "{}\n");
  WriteTextFile(dir(13) + "/declared_graph.json", "[]\n");
  WriteTextFile(dir(2026) + "/photo.jpg", "not a session");
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] :
       {std::pair{5, 10}, std::pair{12, 9}, std::pair{6, 8}, std::pair{7, 7},
        std::pair{8, 6}, std::pair{9, 5}, std::pair{10, 4}, std::pair{13, 3},
        std::pair{11, 2}, std::pair{2026, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
  }

  env.options.replay_inputs = dir(7);
  env.options.only = "alpha";
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {6, 7, 8, 9, 10, 11, 12, 13}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id))) << id;
  }

  env.options.session_id = 15;
  env.options.replay_inputs.clear();
  env.options.only.clear();
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {6, 7, 8, 9, 11, 13}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {5, 10, 12, 14, 15}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id))) << id;
  }
  EXPECT_EQ(ReadTextFile(dir(2026) + "/photo.jpg"), "not a session");
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionRemovesPitSessionsBeforeAnOlderMatch) {
  SessionEnv env{6};
  env.SetConfig("log_keep_sessions = 4\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "early", 1, {false});
  WriteDriverStationLog(dir(1), "late", 1, {false, true}, 4096);
  WriteOldFormatSession(dir(2), 2, 1002);
  for (const int id : {3, 4, 5}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {false});
  }
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] :
       {std::pair{5, 5}, std::pair{1, 4}, std::pair{2, 3}, std::pair{4, 2},
        std::pair{3, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
  }
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {3, 4}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {1, 2, 5, 6}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionProtectsOnlyTheNewestUnclassifiableSessions) {
  const int unknown = kProtectedMatches + 1;
  const int pit = unknown + 1;
  SessionEnv env{static_cast<uint64_t>(pit + 1)};
  env.SetConfig("log_keep_sessions = " + std::to_string(unknown + 1) + "\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (int id = 1; id <= unknown; ++id) {
    WriteOldFormatSession(dir(id), id, 1000 + id);
  }
  WriteSessionManifest(dir(pit), pit, 1000 + pit);
  WriteDriverStationLog(dir(pit), "late", pit, {false});
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  for (const int id : {2, unknown, pit, pit + 1}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-51: retention reads Driver Station packets only under the recorded
// hardware protocol (bridge `/hw/status` first, else `manifest.json`).
TEST(LauncherSessions, ClassifiesOnlyUnderTheRecordedHardwareProtocol) {
  ScopedTempDir root;
  constexpr uint16_t kCurrent = protocol::kProtocolVersion;
  constexpr uint16_t kOther = kCurrent - 1;
  const auto make_case = [&](uint64_t id, std::optional<uint16_t> manifest_ver,
                             bool fms, std::optional<uint16_t> bridge_ver) {
    const std::string dir = root.file(std::to_string(id)).string();
    std::filesystem::create_directories(dir);
    SessionManifest manifest;
    manifest.session_id = id;
    manifest.start_wall_ns = static_cast<int64_t>(1000 + id) * 1'000'000'000;
    manifest.hardware_protocol_version = manifest_ver;
    WriteTextFile(dir + "/manifest.json", manifest.ToJson());
    WriteDriverStationLog(dir, "late", id, {fms});
    if (bridge_ver) WriteBridgeStatusLog(dir, id, *bridge_ver);
    return dir;
  };

  EXPECT_EQ(InspectSession(make_case(1, kOther, false, std::nullopt)).verdict,
            MatchVerdict::kUnknown);
  {
    const std::string cached = make_case(2, kCurrent, true, std::nullopt);
    WriteTextFile(
        cached + "/" + std::string{kSessionClassFile},
        "other " +
            std::to_string(std::filesystem::file_size(cached + "/late.tlog")) +
            "\n");
    EXPECT_EQ(InspectSession(cached).verdict, MatchVerdict::kMatch);
  }
  EXPECT_EQ(InspectSession(make_case(3, kCurrent, false, kOther)).verdict,
            MatchVerdict::kUnknown);
  EXPECT_EQ(InspectSession(make_case(4, std::nullopt, false, kOther)).verdict,
            MatchVerdict::kUnknown);
  EXPECT_EQ(InspectSession(make_case(5, kOther, false, kCurrent)).verdict,
            MatchVerdict::kOther);
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionKeepsTheNewestMatchesBeyondTheBudgets) {
  SessionEnv env{4};
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {1, 2}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {true}, 1'000'000);
  }
  WriteSessionManifest(dir(3), 3, 1003);
  WriteDriverStationLog(dir(3), "late", 3, {false});

  env.SetConfig("log_keep_sessions = 1\n");
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
  EXPECT_TRUE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2)));

  for (const int id : {5, 6}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {false}, 1'000'000);
  }
  ASSERT_GT(DirectoryBytes(dir(1)) + DirectoryBytes(dir(2)), 1'500'000U);
  env.SetConfig("log_max_bytes = 3000000\n");
  env.options.session_id = 7;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(5)));
  for (const int id : {1, 2, 4, 6, 7}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionRemovesProtectedMatchesLastForFreeSpace) {
  SessionEnv env{6};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {1, 2, 4}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {true}, 1'000'000);
  }
  WriteSessionManifest(dir(3), 3, 1005);
  WriteDriverStationLog(dir(3), "late", 3, {false}, 1'000'000);
  const uintmax_t needed = DirectoryBytes(dir(3)) + DirectoryBytes(dir(1));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             needed +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {1, 3}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {2, 4}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
  const std::string record =
      ReadTextFile(dir(6) + "/" + std::string{kRetentionRecordFile});
  for (const int id : {1, 3}) {
    EXPECT_NE(record.find(dir(id) + " ("), std::string::npos) << record;
  }
}

TEST(LauncherSessions, FullDiskLaunchFreesRoomBeforeCreatingItsSession) {
  SessionEnv env{2};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  const std::string old_session = dir(1);
  env.options.create_session_directory =
      [old_session](const std::filesystem::path& path, std::error_code& error) {
        if (std::filesystem::exists(old_session)) {
          error = std::make_error_code(std::errc::no_space_on_device);
          return;
        }
        std::filesystem::create_directories(path, error);
      };
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2) + "/manifest.json"));
  EXPECT_NE(ReadTextFile(dir(2) + "/" + std::string{kRetentionRecordFile})
                .find(dir(1) + " ("),
            std::string::npos);

  env.options.create_session_directory = [](const std::filesystem::path&,
                                            std::error_code& error) {
    error = std::make_error_code(std::errc::no_space_on_device);
  };
  env.options.session_id = 3;
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
}

TEST(LauncherSessions, LockFileWithoutRoomPrunesOnlyFinishedSessions) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  const auto write_finished = [&dir] {
    WriteSessionManifest(dir(1), 1, 1001, 1101);
    WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  };
  write_finished();
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 1'000'000);
  const uintmax_t both = DirectoryBytes(dir(1)) + DirectoryBytes(dir(2));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             both +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };

  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    error = "cannot open the session lock: Permission denied";
    *no_room = false;
    return std::optional<SessionLock>{};
  };
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_TRUE(std::filesystem::exists(dir(1)));
  EXPECT_FALSE(std::filesystem::exists(dir(3)));

  env.options.acquire_session_lock = LockNoRoomAfter(3);
  ::testing::internal::CaptureStderr();
  const int refused = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(refused, 1);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
  EXPECT_NE(stderr_text.find(dir(1) + " ("), std::string::npos) << stderr_text;

  write_finished();
  env.options.acquire_session_lock = LockNoRoomAfter(2);
  env.options.session_id = 4;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, FinalManifestVersionGuardsALogSummaryOnALockLessRoot) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  env.options.lock_session_directory = [](int, int) {
    errno = EOPNOTSUPP;
    return -1;
  };
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001, 1101, /*summarized=*/false);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  WriteSessionManifest(dir(2), 2, 1002, 1102);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 1'000'000);
  const uintmax_t both = DirectoryBytes(dir(1)) + DirectoryBytes(dir(2));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             both +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  env.options.acquire_session_lock = LockNoRoomAfter(2);
  ::testing::internal::CaptureStderr();
  const int unlocked = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(unlocked, 0) << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(dir(2)));
  EXPECT_TRUE(std::filesystem::exists(dir(1) + "/manifest.json"))
      << stderr_text;

  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    return SessionLock::Acquire(error, no_room);
  };
  env.options.session_id = 4;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
}

// REQ-DEV-04: --describe-only lints without touching shared memory or running
// session retention, even when the log root already exceeds log_keep_sessions.
TEST(LauncherSessions, DescribeOnlyLeavesSessionsAndSharedMemoryUntouched) {
  SessionEnv env{
      5,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  env.SetConfig("log_keep_sessions = 1\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  const auto now = std::filesystem::file_time_type::clock::now();
  std::map<int, std::map<std::string, std::string>> before;
  for (const int id : {1, 2, 3}) {
    WriteSessionManifest(dir(id), static_cast<uint64_t>(id), 1000 + id,
                         1100 + id);
    WriteTestLog(dir(id) + "/alpha.tlog", "alpha", static_cast<uint64_t>(id),
                 {1'000'000});
  }
  WriteTextFile(dir(4) + "/graph.json", "{}\n");
  for (const auto& [id, age] :
       {std::pair{1, 4}, std::pair{2, 3}, std::pair{3, 2}, std::pair{4, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
    before[id] = DirectoryContents(dir(id));
  }

  struct ScopedNamespace {
    bool set = false;
    explicit ScopedNamespace(const std::string& ns) {
      if (std::getenv("TEST_TMPDIR") == nullptr &&
          std::getenv("TALOS_SHM_NAMESPACE") == nullptr) {
        ::setenv("TALOS_SHM_NAMESPACE", ns.c_str(), 1);
        set = true;
      }
    }
    ~ScopedNamespace() {
      if (set) ::unsetenv("TALOS_SHM_NAMESPACE");
    }
  } scoped_ns{"talos_describe_only_" + env.dir.path().filename().string()};

  const std::vector<std::string> shm_topics{"/alpha/state",
                                            "/talos_registry.6"};
  for (const std::string& topic : shm_topics) {
    const std::string shm = ShmObjectName(topic);
    ::shm_unlink(shm.c_str());
    errno = 0;
    const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
    ASSERT_EQ(fd, -1) << topic << " (" << shm << ") still exists";
    ASSERT_EQ(errno, ENOENT) << topic << " (" << shm << ")";
  }

  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(5) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(5) + "/graph.json"));

  for (const auto& [id, expected] : before) {
    ASSERT_TRUE(std::filesystem::exists(dir(id)))
        << "session dir " << id << " was removed by --describe-only";
    EXPECT_EQ(DirectoryContents(dir(id)), expected) << "session dir " << id;
  }
  for (const std::string& topic : shm_topics) {
    const std::string shm = ShmObjectName(topic);
    errno = 0;
    const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
    if (fd >= 0) {
      ::close(fd);
      ::shm_unlink(shm.c_str());
    }
    EXPECT_EQ(fd, -1) << topic << " (" << shm << ") created by --describe-only";
    EXPECT_EQ(errno, ENOENT) << topic << " (" << shm << ")";
  }
}

// REQ-OPS-11: a running launch in another shared-memory namespace sharing the
// same log root is passed over by retention; a dead launch's session is pruned.
TEST(LauncherSessions, RetentionKeepsAnotherNamespacesRunningSession) {
  SessionEnv env{4};
  env.SetConfig("log_keep_sessions = 2\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  std::string helper = RunfileFromEnv("TALOS_OTHER_NAMESPACE_LAUNCH");
  ASSERT_FALSE(helper.empty());
  std::string other_namespace = env.dir.file("other_ns").string();
  const auto lock_name = [](const std::string& path) {
    return std::filesystem::path{path}.filename().string();
  };
  const std::string other_lock = lock_name(introspect::LockFilePath(
      ShmObjectName(kSessionLockName, other_namespace)));
  ASSERT_NE(
      other_lock,
      lock_name(introspect::LockFilePath(ShmObjectName(kSessionLockName))))
      << "the two namespaces share a session lock";
  struct OtherLaunch {
    pid_t pid{-1};
    int input{-1};
    std::string lock;
  };
  const auto launch = [&](int id, const char* mode) {
    OtherLaunch started;
    int input[2];
    int output[2];
    for (int* fds : {input, output}) {
      if (::pipe(fds) != 0) return started;
      for (int end = 0; end < 2; ++end) ::fcntl(fds[end], F_SETFD, FD_CLOEXEC);
    }
    std::string directory = dir(id);
    std::string mode_arg{mode};
    char* const argv[] = {helper.data(), other_namespace.data(),
                          directory.data(), mode_arg.data(), nullptr};
    started.pid = ::fork();
    if (started.pid == 0) {
      ::dup2(input[0], STDIN_FILENO);
      ::dup2(output[1], STDOUT_FILENO);
      ::execv(argv[0], argv);
      ::_exit(127);
    }
    ::close(input[0]);
    ::close(output[1]);
    started.input = input[1];
    char c = 0;
    for (;;) {
      const ssize_t got = ::read(output[0], &c, 1);
      if (got < 0 && errno == EINTR) continue;
      if (got <= 0 || c == '\n') break;
      started.lock.push_back(c);
    }
    ::close(output[0]);
    started.lock = lock_name(started.lock);
    return started;
  };

  const OtherLaunch dead = launch(1, "die");
  ASSERT_GT(dead.pid, 0);
  int status = 0;
  ASSERT_EQ(::waitpid(dead.pid, &status, 0), dead.pid);
  ::close(dead.input);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << status;
  EXPECT_EQ(dead.lock, other_lock) << "the dead launch's namespace";
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 4096);

  const OtherLaunch running = launch(2, "run");
  ASSERT_GT(running.pid, 0);
  ASSERT_EQ(running.lock, other_lock) << "the running launch's namespace";
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 4096);
  WriteSessionManifest(dir(3), 3, 1003, 1103);
  WriteDriverStationLog(dir(3), "late", 3, {false});
  const auto before = DirectoryContents(dir(2));
  ASSERT_TRUE(before.contains("manifest.json"));

  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  const bool survived = std::filesystem::exists(dir(2));
  const auto after = survived ? DirectoryContents(dir(2)) : decltype(before){};
  ::close(running.input);
  ASSERT_EQ(::waitpid(running.pid, &status, 0), running.pid);
  EXPECT_EQ(result, 0);
  EXPECT_TRUE(survived) << "retention removed the running session " << dir(2);
  EXPECT_EQ(after, before) << dir(2);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(3) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
  EXPECT_NE(stderr_text.find("passes over running session " + dir(2)),
            std::string::npos)
      << stderr_text;
  EXPECT_EQ(ReadTextFile(dir(4) + "/" + std::string{kRetentionRecordFile})
                .find(dir(2)),
            std::string::npos)
      << "retention.txt records removals only";
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionKeepsASessionLockedAfterItsListing) {
  SessionEnv env{2};
  env.SetConfig("log_max_bytes = 10000000\n");
  const std::string listed = env.session_path(1);
  WriteSessionManifest(listed, 1, 1001, 1101);
  WriteDriverStationLog(listed, "late", 1, {false}, 4096);
  WriteTextFile(listed + "/" + std::string{kSessionDirectoryLockFile}, "");
  const auto before = DirectoryContents(listed);
  const auto launch = std::make_shared<std::optional<SessionDirectoryLock>>();
  env.options.available_bytes = [launch, listed](const std::filesystem::path&) {
    if (!*launch) {
      std::error_code error;
      *launch = CreateDirLock(listed, error);
    }
    return std::optional<uint64_t>{kFixtureRetentionFloorBaseBytes - 1};
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(result, 0) << stderr_text;
  ASSERT_TRUE(launch->has_value())
      << "the injected launch could not lock " << listed;
  auto after = std::filesystem::exists(listed) ? DirectoryContents(listed)
                                               : decltype(before){};
  after.erase("session_class");
  EXPECT_EQ(after, before)
      << "retention removed or changed the session a launch locked";
  EXPECT_NE(stderr_text.find("passes over running session " + listed),
            std::string::npos)
      << stderr_text;
  launch->reset();
}

// REQ-OPS-11
TEST(LauncherSessions, ACrashLoopBesideARunningSessionLeavesOneDirectory) {
  SessionEnv env{2};
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  std::error_code error;
  const auto running = CreateDirLock(dir(1), error);
  ASSERT_TRUE(running.has_value()) << error.message();
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "silent_alpha.sh", kStubWithoutDescribe);
  const auto start = std::filesystem::file_time_type::clock::now();
  constexpr int kAttempts = 5;
  for (int id = 2; id < 2 + kAttempts; ++id) {
    env.options.session_id = static_cast<uint64_t>(id);
    ASSERT_EQ(Launcher{env.options}.Run(), 1) << "attempt " << id;
    std::filesystem::last_write_time(dir(id), start + std::chrono::minutes{id});
  }
  int left = 0;
  for (int id = 2; id < 2 + kAttempts; ++id) {
    left += std::filesystem::exists(dir(id)) ? 1 : 0;
  }
  EXPECT_LE(left, 2) << "attempts' directories left behind";
  EXPECT_TRUE(std::filesystem::exists(dir(2 + kAttempts - 1)));
  EXPECT_TRUE(std::filesystem::exists(dir(1) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, ALogRootWithoutLocksStillLaunches) {
  SessionEnv env{2};
  env.SetConfig("log_keep_sessions = 1\n");
  WriteSessionManifest(env.session_path(1), 1, 1001, 1101);
  env.options.lock_session_directory = [](int, int) {
    errno = EOPNOTSUPP;
    return -1;
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(result, 0) << stderr_text;
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
  EXPECT_NE(
      stderr_text.find("WARNING: cannot lock " + env.session_path(2) + "/"),
      std::string::npos)
      << stderr_text;
}

// REQ-OPS-11
TEST(LauncherSessions, AnUnlockedSessionIsLockedAtItsNextRefresh) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  bool answering = false;
  const FlockFunction lock = [&answering](int fd, int operation) {
    if (answering) return ::flock(fd, operation);
    errno = ENOLCK;
    return -1;
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  ASSERT_FALSE(session->held());
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kNone);
  answering = true;
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kTaken);
  EXPECT_TRUE(session->held());
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
  bool held = false;
  EXPECT_FALSE(SessionDirectoryLock::TakeIdle(
                   dir, /*root_takes_no_locks=*/false, held, error)
                   .has_value());
  EXPECT_TRUE(held) << error.message();
}

// REQ-OPS-11
TEST(LauncherSessions, ARefreshTouchesTheSessionsQuietFiles) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  std::error_code error;
  auto session = CreateDirLock(dir, error);
  ASSERT_TRUE(session.has_value()) << error.message();
  constexpr time_t kAged = 1'000'000;
  const std::vector<std::string> quiet = {
      std::string{event::session_manifest::kFileName},
      std::string{kSessionQuietFiles[1]}, std::string{kRetentionRecordFile}};
  for (const auto& name : quiet) {
    WriteTextFile(dir / name, "{}");
    const timespec times[2] = {{kAged, 0}, {kAged, 0}};
    ASSERT_EQ(::utimensat(AT_FDCWD, (dir / name).c_str(), times, 0), 0);
  }
  EXPECT_EQ(session->Refresh(), SessionDirectoryLock::Refreshed::kHeld);
  for (const auto& name : quiet) {
    struct stat status {};
    ASSERT_EQ(::stat((dir / name).c_str(), &status), 0) << name;
    EXPECT_NE(status.st_mtime, kAged) << name << " was not touched";
  }
  EXPECT_FALSE(std::filesystem::exists(dir / kSessionQuietFiles[2]));
}

// REQ-OPS-11
TEST(LauncherSessions, ExclusiveLocksHoldWhereReadOnlyDescriptorsCannot) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  const FlockFunction lock = [](int fd, int operation) {
    if ((operation & LOCK_EX) != 0 &&
        (::fcntl(fd, F_GETFL) & O_ACCMODE) == O_RDONLY) {
      errno = EBADF;
      return -1;
    }
    return ::flock(fd, operation);
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  EXPECT_TRUE(session->held());
  std::filesystem::remove(session->path());
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kRetaken);
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
  session.reset();
  bool held = false;
  EXPECT_TRUE(SessionDirectoryLock::TakeIdle(dir, /*root_takes_no_locks=*/false,
                                             held, error, lock)
                  .has_value())
      << error.message();
  EXPECT_FALSE(held);
}

// REQ-OPS-11
TEST(LauncherSessions,
     AnOwnLockThatKeepsFailingOnALockingRootRefusesTheLaunch) {
  SessionEnv env{1};
  const std::string lock_file =
      env.session_path(1) + "/" + std::string{kSessionDirectoryLockFile};
  env.options.lock_session_directory = [lock_file](int fd, int operation) {
    struct stat locked {};
    struct stat named {};
    if (::fstat(fd, &locked) == 0 && ::stat(lock_file.c_str(), &named) == 0 &&
        locked.st_ino == named.st_ino && locked.st_dev == named.st_dev) {
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(result, 1) << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1) + "/manifest.json"))
      << stderr_text;
  EXPECT_NE(stderr_text.find(env.session_path(1)), std::string::npos)
      << stderr_text;
}

// REQ-OPS-11
TEST(LauncherSessions, AnOwnLockThatFailsOnceIsTakenOnTheNextAttempt) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  int refusals = 0;
  const FlockFunction lock = [&refusals](int fd, int operation) {
    if ((operation & LOCK_EX) != 0 && refusals == 0) {
      ++refusals;
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  EXPECT_EQ(refusals, 1);
  EXPECT_TRUE(session->held());
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
}

// REQ-OPS-11
TEST(LauncherSessions, AOneOffLockFailureLeavesARunningSession) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 4096);
  std::error_code error;
  const auto first = CreateDirLock(dir(1), error);
  ASSERT_TRUE(first.has_value() && first->held()) << error.message();
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 4096);
  WriteTextFile(dir(2) + "/" + std::string{kSessionDirectoryLockFile}, "");
  const auto before_first = DirectoryContents(dir(1));
  const auto before_second = DirectoryContents(dir(2));
  const auto inode = [](const std::string& path) {
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0 ? status.st_ino : ino_t{0};
  };
  const ino_t first_lock =
      inode(dir(1) + "/" + std::string{kSessionDirectoryLockFile});
  const ino_t second_lock =
      inode(dir(2) + "/" + std::string{kSessionDirectoryLockFile});
  ASSERT_NE(first_lock, ino_t{0});
  ASSERT_NE(second_lock, ino_t{0});
  env.options.lock_session_directory = [first_lock, second_lock](
                                           int fd, int operation) {
    struct stat status {};
    if (::fstat(fd, &status) == 0 &&
        (status.st_ino == first_lock ||
         (status.st_ino == second_lock && (operation & LOCK_EX) != 0))) {
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  const auto second = std::make_shared<std::optional<SessionDirectoryLock>>();
  const std::string listed = dir(2);
  env.options.available_bytes = [second, listed](const std::filesystem::path&) {
    if (!*second) {
      std::error_code failed;
      *second = CreateDirLock(listed, failed);
    }
    return std::optional<uint64_t>{kFixtureRetentionFloorBaseBytes / 2};
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(result, 0) << stderr_text;
  ASSERT_TRUE(second->has_value() && (*second)->held())
      << "the injected launch could not lock " << listed;
  auto after_first = std::filesystem::exists(dir(1)) ? DirectoryContents(dir(1))
                                                     : decltype(before_first){};
  auto after_second = std::filesystem::exists(dir(2))
                          ? DirectoryContents(dir(2))
                          : decltype(before_second){};
  after_second.erase("session_class");
  EXPECT_EQ(after_first, before_first)
      << "retention removed or changed running session " << dir(1) << "\n"
      << stderr_text;
  EXPECT_EQ(after_second, before_second)
      << "retention removed or changed running session " << dir(2) << "\n"
      << stderr_text;
  second->reset();
}

// REQ-OPS-30, REQ-OPS-01, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemNamedStudioBridgeIsAnOrdinaryNode) {
  SessionEnv env{1};
  env.SetConfig(
      "log_keep_sessions = 1\n",
      "\n[subsystems.studio_bridge]\nnode = \"//example/studio:node\"\n"
      "period_us = 5000\n");
  env.options.binary_overrides["//example/studio:node"] =
      WriteStub(env.dir, "user_studio.sh", kStubWithoutDescribe);
  env.options.describe_only = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string refused = ::testing::internal::GetCapturedStderr();
  const std::string graph = env.graph_json();
  const auto errors = GraphErrors(graph);
  EXPECT_TRUE(std::any_of(errors.begin(), errors.end(),
                          [](const std::string& line) {
                            return line.find("studio_bridge") !=
                                   std::string::npos;
                          }))
      << graph << refused;

  env.options.session_id = 2;
  env.options.start_studio_bridge = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string twice = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(twice.find("[subsystems.studio_bridge]"), std::string::npos)
      << twice;

  const std::string invoked = env.dir.file("invoked").string();
  env.options.binary_overrides["//example/studio:node"] = WriteStub(
      env.dir, "user_studio_rec.sh",
      RecordingStub("studio_bridge", "//example/studio:node", invoked));
  const auto seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
  env.options.session_id = 3;
  env.options.describe_only = false;
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  env.options.allow_graph_errors = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string allowed_refused = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(allowed_refused.find("[subsystems.studio_bridge]"),
            std::string::npos)
      << allowed_refused;
  EXPECT_EQ(ReadIfExists(invoked), "") << "the subsystem's binary was run";
  EXPECT_FALSE(std::filesystem::exists(env.session_path(3)));
  ExpectSeededUntouched(seeded);
}

// REQ-OPS-30
TEST(LauncherSessions, ASubsystemNamedStudioBridgeNeverRunsTheBundledBridge) {
  ScopedTempDir dir;
  LauncherOptions options;
  options.binary_overrides[std::string{kStudioBridgeName}] = WriteStub(
      dir, "bundled_bridge.sh",
      DescribingStub("studio_bridge", "//studio/bridge:studio_bridge"));
  options.start_studio_bridge = true;
  const auto specs = DiscoverNodes(
      config::ParseRobotConfigString(
          "[robot]\nname = \"bot\"\nperiod_us = 5000\n"
          "[subsystems.studio_bridge]\nnode = \"//example/studio:unbuilt\"\n"),
      options);
  const auto spec = [&](bool bridge) {
    const auto found =
        std::find_if(specs.begin(), specs.end(), [&](const NodeSpec& s) {
          return s.name == kStudioBridgeName && s.studio_bridge == bridge;
        });
    return found == specs.end() ? std::string{"(none)"} : found->binary_path;
  };
  EXPECT_EQ(spec(/*bridge=*/false), "bazel-bin/example/studio/unbuilt");
  EXPECT_EQ(spec(/*bridge=*/true),
            options.binary_overrides[std::string{kStudioBridgeName}]);
}

// REQ-SAFE-28, REQ-CONTRACT-09, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemCannotTakeTheHardwareBridgesName) {
  for (const std::string_view table :
       {"node = \"//example/hardware_node:node\"\nperiod_us = 5000\n"
        "critical = false\n",
        "gain = 1\n"}) {
    SCOPED_TRACE(table);
    SessionEnv env{1};
    const std::string invoked = env.dir.file("invoked").string();
    env.SetConfig("log_keep_sessions = 1\n",
                  "\n[subsystems.hardware_node]\n" + std::string{table});
    env.options.binary_overrides["//example/hardware_node:node"] =
        WriteStub(env.dir, "sub_hw.sh",
                  RecordingStub("hardware_node", "//example/hardware_node:node",
                                invoked, {Sender("/hw/state")}));
    const auto seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
    env.options.simulation = true;
    env.options.remote = "127.0.0.1";
    env.options.allow_graph_errors = true;
    ::testing::internal::CaptureStderr();
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    const std::string refused = ::testing::internal::GetCapturedStderr();
    EXPECT_NE(refused.find("[subsystems.hardware_node]"), std::string::npos)
        << refused;
    EXPECT_EQ(ReadIfExists(invoked), "") << "the subsystem's binary was run";
    EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
    ExpectSeededUntouched(seeded);
  }
}

// REQ-OPS-09, REQ-OPS-14, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemNamedSimGatewayIsAnOrdinaryNode) {
  struct Outcome {
    int status{-1};
    std::string err;
    std::string record;
    std::string launched;
    std::string manifest;
    int replay_status{-1};
    std::string replay_err;
    std::string replay_line;
    bool retention_untouched{true};
    bool session_dir_created{false};
  };
  const auto run = [](bool subsystem, bool gateway,
                      bool allow_graph_errors = false) {
    Outcome out;
    SessionEnv env{1};
    const std::string invoked = env.dir.file("invoked").string();
    env.SetConfig(
        subsystem && gateway ? "log_keep_sessions = 1\n" : "",
        subsystem ? "\n[subsystems.sim_gateway]\n"
                    "node = \"//example/sim_gateway:node\"\nperiod_us = 5000\n"
                  : "");
    std::map<std::string, std::map<std::string, std::string>> seeded;
    if (subsystem && gateway) {
      seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
    }
    env.options.binary_overrides["//example/sim_gateway:node"] = WriteStub(
        env.dir, "sub_gw.sh",
        RecordingStub("sim_gateway", "//example/sim_gateway:node", invoked));
    env.options.binary_overrides["//example/sim:gateway"] =
        WriteStub(env.dir, "own_gw.sh",
                  RecordingStub("sim_gateway", "//talOS/simulation:sim_gateway",
                                invoked));
    env.options.simulation = true;
    env.options.remote = "127.0.0.1";
    env.options.start_sim_gateway = gateway;
    env.options.allow_graph_errors = allow_graph_errors;
    ::testing::internal::CaptureStderr();
    out.status = Launcher{env.options}.Run();
    out.err = ::testing::internal::GetCapturedStderr();
    out.record = ReadIfExists(invoked);
    for (const auto& [dir, contents] : seeded) {
      if (!std::filesystem::exists(dir) || DirectoryContents(dir) != contents) {
        out.retention_untouched = false;
      }
    }
    out.session_dir_created = std::filesystem::exists(env.session_path(1));
    std::istringstream lines{out.record};
    for (std::string line; std::getline(lines, line);) {
      if (line.find("--describe") == std::string::npos) out.launched = line;
    }
    out.manifest = env.manifest_text();
    if (out.status == 0 && subsystem) {
      env.options.replay_inputs = env.out_dir;
      env.options.only = "sim_gateway";
      env.options.output_dir = env.dir.file("replay").string();
      ::testing::internal::CaptureStderr();
      out.replay_status = Launcher{env.options}.Run();
      out.replay_err = ::testing::internal::GetCapturedStderr();
      const std::string record = ReadIfExists(invoked);
      const std::string replayed =
          "sim_gateway --replay-inputs " + env.options.replay_inputs + " ";
      if (const auto at = record.find(replayed); at != std::string::npos) {
        out.replay_line = record.substr(at, record.find('\n', at) - at);
      }
    }
    return out;
  };

  const Outcome ordinary = run(true, false);
  EXPECT_EQ(ordinary.status, 0) << ordinary.err;
  EXPECT_NE(ordinary.launched.find(" --log "), std::string::npos)
      << ordinary.launched;
  EXPECT_NE(ordinary.launched.find(" --sim"), std::string::npos)
      << ordinary.launched;
  EXPECT_NE(ordinary.manifest.find("/sim_gateway.tlog\""), std::string::npos)
      << ordinary.manifest;
  EXPECT_EQ(ordinary.replay_status, 0) << ordinary.replay_err;
  EXPECT_NE(ordinary.replay_line.find(" --log "), std::string::npos)
      << "no replay run of sim_gateway:\n"
      << ordinary.replay_err;

  const Outcome own = run(false, true);
  EXPECT_EQ(own.status, 0) << own.err;
  EXPECT_EQ(own.launched.rfind("sim_gateway --config ", 0), 0u) << own.launched;
  EXPECT_EQ(own.launched.find("--log"), std::string::npos) << own.launched;
  EXPECT_EQ(own.manifest.find("sim_gateway.tlog"), std::string::npos)
      << own.manifest;

  for (const bool allow : {false, true}) {
    const Outcome both = run(true, true, allow);
    EXPECT_EQ(both.status, 1) << "allow_graph_errors=" << allow;
    EXPECT_NE(both.err.find("[subsystems.sim_gateway]"), std::string::npos)
        << both.err;
    EXPECT_EQ(both.record, "") << "a member was run or probed";
    EXPECT_TRUE(both.retention_untouched)
        << "retention pruned or altered pre-seeded sessions";
    EXPECT_FALSE(both.session_dir_created);
  }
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

// REQ-OPS-03, REQ-OPS-06
TEST(LauncherSessions, AStopOnceSegmentsExistEndsTheSessionBeforeAnySpawn) {
  struct SegmentSnapshot {
    std::uint64_t lifetime{0};
    std::uint64_t schema_hash{0};
    std::uint64_t message_bytes{0};
    std::uint64_t message_alignment{0};
    std::uint64_t slots{0};
    char schema_name[talos::schema::kMaxSchemaName + 1]{};
    bool had_record_before_spawn{false};
  };
  const auto expected = Sender("/alpha/state");
  const auto snapshot_segment = [&](const std::string& rec_path) {
    SegmentSnapshot snap{};
    snap.had_record_before_spawn = !ReadIfExists(rec_path).empty();
    SharedMemoryPtr segment{"/alpha/state", sizeof(RTMSHeader)};
    const auto* header = static_cast<const RTMSHeader*>(segment.ptr());
    snap.lifetime = header->lifetime.load(std::memory_order_acquire);
    snap.schema_hash = header->schema_hash;
    snap.message_bytes = header->message_bytes;
    snap.message_alignment = header->message_alignment;
    snap.slots = header->slots;
    std::memcpy(snap.schema_name, header->schema_name,
                sizeof(snap.schema_name));
    return snap;
  };
  const auto check_snapshot = [&](const SegmentSnapshot& snap) {
    EXPECT_FALSE(snap.had_record_before_spawn)
        << "a member ran before session_segments_created";
    EXPECT_NE(snap.lifetime & kLifetimeSessionOwned, 0u);
    EXPECT_EQ(std::string_view{snap.schema_name}, expected.schema);
    EXPECT_EQ(snap.schema_hash, expected.schema_hash);
    EXPECT_EQ(snap.message_bytes, expected.message_bytes);
    EXPECT_EQ(snap.message_alignment, expected.alignment);
    EXPECT_EQ(snap.slots, expected.slots);
  };
  const auto wire_recording = [&](SessionEnv& env, const std::string& record) {
    env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
        env.dir, "hw_r.sh",
        DescribeThenRecord("hardware_node", "//talOS/bridge:hardware_node", {},
                           record));
    env.options.binary_overrides["//example/alpha:node"] =
        WriteStub(env.dir, "alpha_r.sh",
                  DescribeThenRecord("alpha", "//example/alpha:node",
                                     {expected}, record));
    env.options.binary_overrides["//example/beta:node"] =
        WriteStub(env.dir, "beta_r.sh",
                  DescribeThenRecord("beta", "//example/beta:node",
                                     {Watcher("/alpha/state")}, record));
  };

  // Case 1: stop arriving once segments exist unlinks them before any spawn.
  {
    SessionEnv env{1};
    const std::string record = env.dir.file("runs").string();
    env.options.duration_s = static_cast<int>(kHang.count());
    wire_recording(env, record);
    int snap_pipe[2]{-1, -1};
    ASSERT_EQ(::pipe(snap_pipe), 0);
    env.options.session_segments_created = [&, write_fd = snap_pipe[1]] {
      const SegmentSnapshot snap = snapshot_segment(record);
      [[maybe_unused]] const ssize_t n = ::write(write_fd, &snap, sizeof(snap));
      ::close(write_fd);
      ::raise(SIGINT);
    };
    const pid_t launcher = ForkLauncher(env.options);
    ASSERT_GE(launcher, 0);
    ::close(snap_pipe[1]);
    SegmentSnapshot snap{};
    const ssize_t got = ::read(snap_pipe[0], &snap, sizeof(snap));
    ::close(snap_pipe[0]);
    int status = 0;
    ASSERT_EQ(::waitpid(launcher, &status, 0), launcher);
    const bool left = SegmentLeft("/alpha/state");
    ASSERT_EQ(got, static_cast<ssize_t>(sizeof(snap)))
        << "session_segments_created did not run";
    check_snapshot(snap);
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "the launcher ended with " << ExitReason(status);
    EXPECT_EQ(ReadIfExists(record), "") << "members spawned after the stop";
    EXPECT_FALSE(left) << "the session's /alpha/state segment was not unlinked";
    const auto manifest = LoadManifestJson(env.out_dir);
    EXPECT_NE(manifest.at("end_wall_ns").get<int64_t>(), 0);
    EXPECT_TRUE(manifest.at("stopped_before_start").get<bool>());
  }

  // Case 2: normal session end creates /alpha/state before spawn and unlinks.
  {
    SessionEnv env{1};
    const std::string record = env.dir.file("runs").string();
    wire_recording(env, record);
    bool saw_segments = false;
    SegmentSnapshot snap{};
    env.options.session_segments_created = [&] {
      snap = snapshot_segment(record);
      saw_segments = true;
    };
    EXPECT_EQ(Launcher{env.options}.Run(), 0);
    const bool left = SegmentLeft("/alpha/state");
    ASSERT_TRUE(saw_segments);
    check_snapshot(snap);
    EXPECT_FALSE(left)
        << "the session's /alpha/state segment survived normal end";
    EXPECT_NE(ReadIfExists(record).find("alpha"), std::string::npos);
  }
}

// REQ-OPS-06
TEST(LauncherSessions, AStopBetweenTwoSpawnsStopsTheStartedAndStartsNoOther) {
  SessionEnv env{1};
  const std::string spawned = env.dir.file("spawned").string();
  env.options.duration_s = static_cast<int>(kHang.count());
  const int sleep_s = 3 * env.options.duration_s;
  env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      env.dir, "hw_s.sh",
      NodeDescribeThenSleep("hardware_node", "//talOS/bridge:hardware_node", {},
                            sleep_s));
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "alpha_s.sh",
                NodeDescribeThenSleep("alpha", "//example/alpha:node",
                                      {Sender("/alpha/state")}, sleep_s));
  env.options.binary_overrides["//example/beta:node"] =
      WriteStub(env.dir, "beta_s.sh",
                NodeDescribeThenSleep("beta", "//example/beta:node",
                                      {Watcher("/alpha/state")}, sleep_s));
  env.options.member_spawned = [spawned,
                                count = 0](const std::string& member) mutable {
    std::ofstream{spawned, std::ios::app} << member << "\n";
    if (++count == 2) ::raise(SIGINT);
  };
  const pid_t launcher = ForkLauncher(env.options);
  ASSERT_GE(launcher, 0);
  int status = 0;
  ASSERT_EQ(::waitpid(launcher, &status, 0), launcher);
  const bool left = SegmentLeft("/alpha/state");
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
      << "the launcher ended with " << ExitReason(status);
  EXPECT_FALSE(left) << "the session's /alpha/state segment was not unlinked";
  std::vector<std::string> started;
  {
    std::istringstream lines{ReadIfExists(spawned)};
    for (std::string line; std::getline(lines, line);) started.push_back(line);
  }
  EXPECT_EQ(started.size(), 2u) << "members spawned: " << ReadIfExists(spawned);
  const auto manifest = LoadManifestJson(env.out_dir);
  EXPECT_NE(manifest.at("end_wall_ns").get<int64_t>(), 0);
  EXPECT_TRUE(manifest.at("stopped_before_start").get<bool>());
  int unstarted = 0;
  for (const std::string name : {"hardware_node", "alpha", "beta"}) {
    const auto runs = ManifestRuns(manifest, name);
    if (std::find(started.begin(), started.end(), name) == started.end()) {
      ++unstarted;
      EXPECT_TRUE(runs.empty()) << name << " was never started";
      continue;
    }
    ASSERT_EQ(runs.size(), 1u) << name << ": " << runs.dump();
    EXPECT_EQ(runs[0].at("exit_signal").get<int>(), SIGINT) << name;
    EXPECT_EQ(runs[0].at("reason").get<std::string>(), "stop") << name;
  }
  EXPECT_EQ(unstarted, 1);
}

// REQ-OPS-06
TEST(LauncherSessions, ARosterRunPutsBackTheStopSignalDispositions) {
  SessionEnv env{1};
  constexpr std::array kStopSignals{SIGINT, SIGTERM, SIGHUP};
  struct sigaction own {};
  own.sa_handler = [](int) {};
  sigemptyset(&own.sa_mask);
  std::array<struct sigaction, kStopSignals.size()> before{};
  for (std::size_t i = 0; i < kStopSignals.size(); ++i)
    ASSERT_EQ(::sigaction(kStopSignals[i], &own, &before[i]), 0);
  const int status = Launcher{env.options}.Run();
  std::array<struct sigaction, kStopSignals.size()> after{};
  for (std::size_t i = 0; i < kStopSignals.size(); ++i)
    ::sigaction(kStopSignals[i], &before[i], &after[i]);
  EXPECT_EQ(status, 0);
  for (std::size_t i = 0; i < kStopSignals.size(); ++i) {
    EXPECT_EQ(after[i].sa_handler, own.sa_handler)
        << "signal " << SignalText(kStopSignals[i])
        << " kept the launcher's handler after Run returned";
  }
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

void ExpectRefusedBeforeProbe(const std::function<void(SessionEnv&)>& setup) {
  SessionEnv env;
  const std::string invoked = env.dir.file("invoked").string();
  env.SetRecordingAll(invoked);
  setup(env);
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(invoked)) << ReadIfExists(invoked);
  EXPECT_FALSE(std::filesystem::exists(env.out_dir)) << env.out_dir;
}

// REQ-SAFE-20
TEST(LauncherRemoteTest, SimulationRefusesPhysicalEffectiveRemote) {
  struct Row {
    const char* name;
    const char* remote_flag;
    const char* controller_address;
  };
  for (const Row row : {Row{"--remote", "10.12.34.2", nullptr},
                        Row{"controller_address", "", "10.56.87.2"}}) {
    SCOPED_TRACE(row.name);
    ExpectRefusedBeforeProbe([&](SessionEnv& env) {
      if (row.controller_address != nullptr) {
        env.SetConfig(std::string{"controller_address = \""} +
                      row.controller_address + "\"\n");
      }
      env.options.simulation = true;
      env.options.remote = row.remote_flag;
    });
  }
}

// REQ-OPS-25
TEST(LauncherRemoteTest, BridgeProbeGetsTheEffectiveRemote) {
  SessionEnv env{1};
  env.SetConfig("controller_address = \"10.56.87.2\"\n");
  const std::string stub =
      DescribingStub("hardware_node", "//talOS/bridge:hardware_node");
  constexpr std::string_view kShebang = "#!/bin/sh\n";
  env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      env.dir, "probe_remote_hw.sh",
      std::string{kShebang} +
          "remote=\"\"\nprev=\"\"\n"
          "for arg in \"$@\"; do\n"
          "  if [ \"$prev\" = \"--remote\" ]; then remote=\"$arg\"; fi\n"
          "  prev=\"$arg\"\n"
          "done\n"
          "if [ \"$remote\" != \"127.0.0.1\" ]; then\n"
          "  echo \"--sim requires --remote 127.0.0.1, got '$remote'\" >&2\n"
          "  exit 1\n"
          "fi\n" +
          stub.substr(kShebang.size()));
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string graph = env.graph_json();
  EXPECT_EQ(graph.find("\"described\": false"), std::string::npos) << graph;
}

// REQ-OPS-25, REQ-RT-22
TEST(LauncherRemoteTest, LocalAddressResolvesAndForwardsToBridge) {
  {
    const auto unset = config::ParseRobotConfigString(FixtureTomlText());
    LauncherOptions options;
    EXPECT_EQ(EffectiveLocalAddress(unset, options), "");
    const auto unset_args = ControllerArgs(unset, options);
    EXPECT_EQ(
        std::find(unset_args.begin(), unset_args.end(), "--local-address"),
        unset_args.end());

    const auto configured = config::ParseRobotConfigString(
        FixtureTomlText("local_address = \"10.56.87.5\"\n"));
    const auto expect_flag = [](const std::vector<std::string>& args,
                                std::string_view expected) {
      const auto it = std::find(args.begin(), args.end(), "--local-address");
      ASSERT_NE(it, args.end());
      ASSERT_NE(std::next(it), args.end());
      EXPECT_EQ(*std::next(it), expected);
    };
    EXPECT_EQ(EffectiveLocalAddress(configured, options), "10.56.87.5");
    expect_flag(ControllerArgs(configured, options), "10.56.87.5");

    options.local_address = "10.0.0.37";
    EXPECT_EQ(EffectiveLocalAddress(configured, options), "10.0.0.37");
    expect_flag(ControllerArgs(configured, options), "10.0.0.37");
  }

  for (const char* bad : {"not-an-ip", "10.0.0.999", "010.0.0.1"}) {
    SCOPED_TRACE(bad);
    ExpectRefusedBeforeProbe(
        [&](SessionEnv& env) { env.options.local_address = bad; });
  }

  struct SimLocalRow {
    const char* name;
    const char* cli_local;
    const char* config_local;
  };
  for (const SimLocalRow row :
       {SimLocalRow{"--local-address", "10.56.87.5", nullptr},
        SimLocalRow{"config local_address", "", "10.56.87.5"}}) {
    SCOPED_TRACE(row.name);
    ExpectRefusedBeforeProbe([&](SessionEnv& env) {
      if (row.config_local != nullptr) {
        env.SetConfig(std::string{"local_address = \""} + row.config_local +
                      "\"\n");
      }
      env.options.simulation = true;
      env.options.local_address = row.cli_local;
    });
  }

  const auto run_bridge_case = [](bool bound) {
    SessionEnv env{1};
    const std::string args_file = env.dir.file("bridge_args").string();
    const std::string base =
        DescribingStub("hardware_node", "//talOS/bridge:hardware_node");
    constexpr std::string_view kShebang = "#!/bin/sh\n";
    env.options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteStub(env.dir, "hw_rec.sh",
                  std::string{kShebang} + "printf '%s\\n' \"$*\" >> '" +
                      args_file + "'\n" + base.substr(kShebang.size()));
    env.options.max_restarts = 0;
    if (bound) {
      env.SetConfig(
          "controller_address = \"10.56.87.2\"\n"
          "local_address = \"10.56.87.5\"\n");
      env.options.simulation = true;
      env.options.remote = "127.0.0.1";
      env.options.local_address = "127.0.0.1";
    }
    ASSERT_EQ(Launcher{env.options}.Run(), 0);
    const std::string recorded = ReadIfExists(args_file);
    std::vector<std::string> probe_lines;
    std::vector<std::string> runtime_lines;
    std::istringstream lines{recorded};
    for (std::string line; std::getline(lines, line);) {
      if (line.empty()) continue;
      (line.find("--describe") != std::string::npos ? probe_lines
                                                    : runtime_lines)
          .push_back(std::move(line));
    }
    ASSERT_EQ(probe_lines.size(), 1u) << recorded;
    ASSERT_EQ(runtime_lines.size(), 1u) << recorded;
    for (const std::string& invocation : {probe_lines[0], runtime_lines[0]}) {
      EXPECT_NE(invocation.find("--remote 127.0.0.1"), std::string::npos)
          << invocation;
      if (bound) {
        EXPECT_NE(invocation.find("--local-address 127.0.0.1"),
                  std::string::npos)
            << invocation;
        EXPECT_EQ(invocation.find("10.56.87.2"), std::string::npos)
            << invocation;
        EXPECT_EQ(invocation.find("10.56.87.5"), std::string::npos)
            << invocation;
      } else {
        EXPECT_EQ(invocation.find("--local-address"), std::string::npos)
            << invocation;
      }
    }
    const std::string talos_log = ReadTextFile(env.out_dir + "/talos.log");
    const std::string_view expected_log =
        bound ? "[launcher] Controller 127.0.0.1:5802 (local 127.0.0.1:5803)"
              : "[launcher] Controller 127.0.0.1:5802 (local port 5803)";
    EXPECT_NE(talos_log.find(expected_log), std::string::npos) << talos_log;
  };
  run_bridge_case(/*bound=*/true);
  run_bridge_case(/*bound=*/false);
}

// REQ-OPS-25
TEST(LauncherRemoteTest, DescribeOnlyWarnsWhenLocalAddressUnsetOnNonLoopback) {
  struct Row {
    const char* name;
    const char* controller_address;
    const char* config_local_address;
    const char* cli_remote;
    const char* cli_local_address;
    bool simulation;
    bool expect_warning;
  };
  for (const Row row : {
           Row{"non_loopback_config_unset", "10.56.87.2", nullptr, "", "",
               false, true},
           Row{"non_loopback_cli_unset", "127.0.0.1", nullptr, "10.56.87.2", "",
               false, true},
           Row{"non_loopback_config_local_set", "10.56.87.2", "10.56.87.5", "",
               "", false, false},
           Row{"non_loopback_cli_local_set", "127.0.0.1", nullptr, "10.56.87.2",
               "10.56.87.5", false, false},
           Row{"loopback_unset", "127.0.0.1", nullptr, "", "", false, false},
           Row{"sim_override_unset", "10.56.87.2", nullptr, "127.0.0.1", "",
               true, false},
       }) {
    SCOPED_TRACE(row.name);
    SessionEnv env{1};
    std::string extra = std::string{"controller_address = \""} +
                        row.controller_address + "\"\n";
    if (row.config_local_address != nullptr) {
      extra +=
          std::string{"local_address = \""} + row.config_local_address + "\"\n";
    }
    env.SetConfig(extra);
    env.options.remote = row.cli_remote;
    env.options.local_address = row.cli_local_address;
    env.options.simulation = row.simulation;
    env.options.describe_only = true;
    EXPECT_EQ(Launcher{env.options}.Run(), 0);
    const std::string graph = env.graph_json();
    const bool has_warning =
        graph.find(
            "\"severity\": \"warning\", \"subject\": \"hardware_node\", "
            "\"message\": \"[robot] local_address is unset") !=
        std::string::npos;
    EXPECT_EQ(has_warning, row.expect_warning) << graph;
  }
}

std::string HttpGetLoopback(uint16_t port, std::string_view path) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return {};
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) !=
      0) {
    ::close(fd);
    return {};
  }
  const std::string request = "GET " + std::string{path} +
                              " HTTP/1.1\r\nHost: localhost\r\n"
                              "Connection: close\r\n\r\n";
  (void)::send(fd, request.data(), request.size(), 0);
  std::string response;
  char buf[1024];
  for (;;) {
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) break;
    response.append(buf, static_cast<std::size_t>(n));
  }
  ::close(fd);
  return response;
}

std::string RefusalBridgeStub(const std::string& ready_fifo) {
  return R"(#!/bin/sh
exec python3 - "$@" <<'PYEOF'
import http.server, json, os, signal, sys

if "--describe" in sys.argv:
    print(json.dumps({
        "describe_version": 1,
        "name": "studio_bridge",
        "target": "//studio/bridge:studio_bridge",
        "sources": [{"kind": "WATCHER", "name": "/talos/telemetry",
                     "message_bytes": 1200, "alignment": 8,
                     "schema": "bytes", "schema_hash": 0, "slots": 64}]
    }))
    sys.exit(0)

refusal_file = ""
for i, arg in enumerate(sys.argv):
    if arg == "--refusal-file" and i + 1 < len(sys.argv):
        refusal_file = sys.argv[i + 1]

with open(refusal_file, encoding="utf-8") as f:
    rec = json.load(f)
body = json.dumps({
    "kind": "talos.drive.summary",
    "session": "",
    "supervised": False,
    "registry": False,
    "launch_refused": True,
    "refusal_reason": rec.get("reason", ""),
    "nodes": [],
    "omitted": 0,
}).encode("utf-8")

class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/drive/summary.json":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()
    def log_message(self, *args):
        pass

server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
port = server.server_address[1]
print(f"listening {port}", flush=True)

def on_stop(signum, frame):
    os._exit(0)

signal.signal(signal.SIGINT, on_stop)
signal.signal(signal.SIGTERM, on_stop)

with open(")" +
         ready_fifo + R"(", "w", encoding="utf-8") as fifo:
    fifo.write(f"{port}\n")
    fifo.flush()

server.serve_forever()
PYEOF
)";
}

class NotifyCapture {
 public:
  NotifyCapture() {
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path_.c_str(), path_.size() + 1);
    const auto len = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) +
                                            path_.size() + 1);
    if (fd_ >= 0 &&
        ::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), len) == 0) {
      ::fcntl(fd_, F_SETFL, O_NONBLOCK);
      ::setenv("NOTIFY_SOCKET", path_.c_str(), 1);
    }
  }
  ~NotifyCapture() {
    ::unsetenv("NOTIFY_SOCKET");
    if (fd_ >= 0) ::close(fd_);
  }
  NotifyCapture(const NotifyCapture&) = delete;
  NotifyCapture& operator=(const NotifyCapture&) = delete;

  std::vector<std::string> Drain() const {
    std::vector<std::string> out;
    if (fd_ < 0) return out;
    char buf[128];
    for (;;) {
      const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
      if (n <= 0) break;
      out.emplace_back(buf, static_cast<std::size_t>(n));
    }
    return out;
  }

  bool WaitFor(std::string_view expected, std::chrono::seconds timeout) const {
    if (fd_ < 0) return false;
    const int timeout_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(timeout).count());
    for (int attempt = 0; attempt < 64; ++attempt) {
      for (const auto& msg : Drain()) {
        if (msg == expected) return true;
      }
      pollfd pfd{.fd = fd_, .events = POLLIN, .revents = 0};
      const int ready = ::poll(&pfd, 1, timeout_ms);
      if (ready <= 0) return false;
    }
    return false;
  }

 private:
  testing::SocketDir dir_;
  std::string path_ = dir_.Path("notify");
  int fd_{-1};
};

// REQ-OPS-34, REQ-OPS-36
TEST(LauncherGraphTest, ServeRefusalStartsBridgeAndServesSummaryUntilStopped) {
  NotifyCapture notify;
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")})};
  const std::string ready_fifo = env.dir.file("ready.fifo").string();
  ASSERT_EQ(::mkfifo(ready_fifo.c_str(), 0600), 0);
  env.options.start_studio_bridge = true;
  env.options.serve_refusal = true;
  env.options.studio_http_port = 0;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "refusal_bridge.sh", RefusalBridgeStub(ready_fifo));

  int exit_code = -1;
  std::thread runner([&] { exit_code = Launcher{env.options}.Run(); });

  uint16_t bound_port = 0;
  {
    std::ifstream in{ready_fifo};
    int parsed = 0;
    ASSERT_TRUE(in >> parsed) << "refusal bridge did not report a port";
    bound_port = static_cast<uint16_t>(parsed);
  }
  ASSERT_GT(bound_port, 0u);
  EXPECT_TRUE(notify.WaitFor("READY=1", kHang))
      << "launcher did not send READY=1 after refusal bridge announced port";

  const std::string response =
      HttpGetLoopback(bound_port, "/drive/summary.json");
  EXPECT_NE(response.find("200 OK"), std::string::npos) << response;
  EXPECT_NE(response.find("\"launch_refused\": true"), std::string::npos)
      << response;
  EXPECT_NE(response.find("/alpha/state"), std::string::npos) << response;

  const std::string refusal_json = ReadTextFile(env.options.output_dir + "/" +
                                                std::string{kLastRefusalFile});
  EXPECT_NE(refusal_json.find("\"refused\": true"), std::string::npos)
      << refusal_json;
  EXPECT_NE(refusal_json.find("/alpha/state"), std::string::npos)
      << refusal_json;

  ASSERT_EQ(::raise(SIGINT), 0);
  runner.join();

  EXPECT_EQ(exit_code, 1);
  EXPECT_FALSE(env.has_manifest());
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefusalWithoutServeFlagOrWithExitingBridgeReturnsOneImmediately) {
  const std::string writer_alpha =
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")});
  const std::string writer_beta =
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")});

  // Case 1: serve_refusal = false -> refusal bridge is never spawned.
  {
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    const std::string spawned = env.dir.file("spawned").string();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = false;
    env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
        env.dir, "bridge.sh",
        DescribingStub("studio_bridge", "//studio/bridge:studio_bridge", {},
                       "echo spawned > \"" + spawned + "\"\nexit 0\n"));
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(spawned))
        << "refusal bridge ran without --serve-refusal";
    const std::string refusal_json = ReadTextFile(
        env.options.output_dir + "/" + std::string{kLastRefusalFile});
    EXPECT_NE(refusal_json.find("/alpha/state"), std::string::npos)
        << refusal_json;
  }

  // Case 2: --describe-only with --serve-refusal writes no last_refusal.json.
  {
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    env.options.describe_only = true;
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(env.options.output_dir + "/" +
                                         std::string{kLastRefusalFile}))
        << "--describe-only must not write last_refusal.json";
  }

  // Case 3: refusal bridge exits immediately (e.g. EADDRINUSE) -> returns 1
  // without waiting for duration_s and without sending READY=1.
  {
    NotifyCapture notify;
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    testing::SteppedClock clock;
    env.options.supervision_clock = clock.clock();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    env.options.duration_s = static_cast<int>(kHang.count());
    env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
        env.dir, "bridge.sh",
        DescribingStub("studio_bridge", "//studio/bridge:studio_bridge", {},
                       "echo 'cannot listen on port 5800 (another process "
                       "holds it?)' >&2\n"
                       "exit 1\n"));
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    const auto notifications = notify.Drain();
    EXPECT_EQ(std::find(notifications.begin(), notifications.end(), "READY=1"),
              notifications.end())
        << "READY=1 must not be sent when refusal bridge exits before "
           "listening";
  }
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefusalWithoutSessionLockPreservesLastRefusalAndSkipsBridge) {
  const std::string sentinel =
      "{\"refused\":true,\"reason\":\"existing live refusal\"}\n";
  const std::string writer_alpha =
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")});
  const std::string writer_beta =
      DescribingStub("beta", "//example/beta:node", {Sender("/alpha/state")});

  for (const bool held_lock : {true, false}) {
    SCOPED_TRACE(held_lock ? "held_lock" : "pre_lock");
    SessionEnv env{0x0123456789ABCDEFULL, writer_alpha, writer_beta};
    const std::string spawned = env.dir.file("spawned").string();
    const std::string refusal_path =
        env.options.output_dir + "/" + std::string{kLastRefusalFile};
    WriteTextFile(refusal_path, sentinel);
    testing::SteppedClock clock;
    env.options.supervision_clock = clock.clock();
    env.options.start_studio_bridge = true;
    env.options.serve_refusal = true;
    env.options.duration_s = static_cast<int>(kHang.count());
    if (held_lock) {
      env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
        error = "another launcher (pid 99999) is running a session";
        if (no_room != nullptr) *no_room = false;
        return std::optional<SessionLock>{};
      };
    } else {
      env.options.allow_graph_errors = true;
      env.options.simulation = false;
    }
    env.options.binary_overrides["//studio/bridge:studio_bridge"] =
        WriteStub(env.dir, "bridge.sh",
                  "#!/bin/sh\necho spawned > \"" + spawned + "\"\nexit 0\n");

    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    EXPECT_FALSE(std::filesystem::exists(spawned))
        << "refusal bridge must not spawn without session lock";
    EXPECT_EQ(ReadTextFile(refusal_path), sentinel)
        << "existing last_refusal.json must not be clobbered";
  }
}

// REQ-OPS-34
TEST(LauncherGraphTest,
     RefuseLaunchHonorsPendingStopSignalWithoutSpawningBridge) {
  SessionEnv env{1};
  const std::string spawned = env.dir.file("spawned").string();
  WriteTextFile(env.options.config_path, "[robot\n");
  testing::SteppedClock clock;
  env.options.supervision_clock = clock.clock();
  env.options.start_studio_bridge = true;
  env.options.serve_refusal = true;
  env.options.duration_s = static_cast<int>(kHang.count());
  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    auto lock = SessionLock::Acquire(error, no_room);
    if (lock) ::raise(SIGINT);
    return lock;
  };
  env.options.binary_overrides["//studio/bridge:studio_bridge"] =
      WriteStub(env.dir, "bridge.sh",
                "#!/bin/sh\necho spawned > \"" + spawned + "\"\nsleep 60\n");

  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(spawned))
      << "refusal bridge must not spawn when a stop signal is already pending";
}

// REQ-OPS-20
TEST(LauncherTest, CheckSessionLockReportsFreeAndHeldWithoutConfig) {
  ScopedTempDir dir;
  const std::string log_root = dir.file("out").string();
  LauncherOptions options;
  options.check_session_lock = true;
  options.output_dir = log_root;

  EXPECT_EQ(Launcher{options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(log_root));
  {
    std::string lock_error;
    EXPECT_TRUE(SessionLock::Acquire(lock_error).has_value()) << lock_error;
  }

  int ready_pipe[2]{-1, -1};
  int hold_pipe[2]{-1, -1};
  ASSERT_EQ(::pipe(ready_pipe), 0);
  ASSERT_EQ(::pipe(hold_pipe), 0);
  const pid_t holder = ::fork();
  ASSERT_GE(holder, 0);
  if (holder == 0) {
    ::close(ready_pipe[0]);
    ::close(hold_pipe[1]);
    std::string err;
    auto lock = SessionLock::Acquire(err);
    const char ok = lock ? '1' : '0';
    static_cast<void>(::write(ready_pipe[1], &ok, 1));
    ::close(ready_pipe[1]);
    char sink = 0;
    static_cast<void>(::read(hold_pipe[0], &sink, 1));
    ::close(hold_pipe[0]);
    _exit(lock ? 0 : 2);
  }
  ::close(ready_pipe[1]);
  ::close(hold_pipe[0]);
  char ok = 0;
  ASSERT_EQ(::read(ready_pipe[0], &ok, 1), 1);
  ::close(ready_pipe[0]);
  ASSERT_EQ(ok, '1');

  ::testing::internal::CaptureStderr();
  const int held_status = Launcher{options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(held_status, 1) << stderr_text;
  EXPECT_NE(stderr_text.find("pid " + std::to_string(holder)),
            std::string::npos)
      << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(log_root));

  ::close(hold_pipe[1]);
  int wait_status = 0;
  ASSERT_EQ(::waitpid(holder, &wait_status, 0), holder);
  EXPECT_EQ(Launcher{options}.Run(), 0);
}

// VIS-1 (REQ-OPS-34, REQ-OPS-38, REQ-OPS-39, REQ-CONTRACT-33)
TEST(LauncherGraphTest,
     DescribeOnlyRefusesInvalidTelemetryLabelsAndDashboardLayout) {
  const std::string telemetry_bin = RunfileFromEnv("TALOS_TELEMETRY");
  ASSERT_FALSE(telemetry_bin.empty());

  const schema::Identity alerts_id = schema::Of<schema_test::Alerts>();
  introspect::naming::SourceShape shooter_status;
  shooter_status.kind = event::SourceKind::SENDER;
  shooter_status.name = "/shooter/status";
  shooter_status.message_bytes = sizeof(schema_test::Alerts);
  shooter_status.alignment = alignof(schema_test::Alerts);
  shooter_status.schema = alerts_id.name;
  shooter_status.schema_hash = alerts_id.hash;
  shooter_status.bfbs.assign(alerts_id.bfbs.begin(), alerts_id.bfbs.end());

  ScopedTempDir dir;
  const std::string hw_stub = WriteStub(
      dir, "hw.sh",
      DescribingStub("hardware_node", "//talOS/bridge:hardware_node"));
  const std::string shooter_stub = WriteStub(
      dir, "shooter.sh",
      DescribingStub("shooter", "//example/shooter:node", {shooter_status}));
  const std::string auto_stub =
      WriteStub(dir, "auto.sh",
                DescribingStub("autonomous", "//example/autonomous:node"));

  const auto run_case =
      [&](const std::string& tag, const std::string& studio_extra,
          const std::string& telemetry_extra, const std::string& dashboard_toml,
          bool describe_only, bool allow_graph_errors,
          std::string& out_graph) -> int {
    const std::string case_dir = dir.file(tag).string();
    if (!dashboard_toml.empty()) {
      WriteTextFile(case_dir + "/dashboard.toml", dashboard_toml);
    }
    const std::string config_path = case_dir + "/robot.toml";
    WriteTextFile(
        config_path,
        "[robot]\nperiod_us = 10000\n"
        "[studio]\ntopic = \"/talos/telemetry\"\n" +
            studio_extra +
            "[subsystems.shooter]\nnode = \"//example/shooter:node\"\n"
            "[subsystems.autonomous]\nnode = \"//example/autonomous:node\"\n"
            "routines = [\"preload\", \"none\", \"taxi\"]\n"
            "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n"
            "critical = false\n" +
            telemetry_extra);
    LauncherOptions opts;
    opts.config_path = config_path;
    opts.output_dir = case_dir + "/out";
    opts.session_id = 7001;
    opts.describe_only = describe_only;
    opts.simulation = allow_graph_errors;
    opts.allow_graph_errors = allow_graph_errors;
    opts.binary_overrides["//talOS/bridge:hardware_node"] = hw_stub;
    opts.binary_overrides["//example/shooter:node"] = shooter_stub;
    opts.binary_overrides["//example/autonomous:node"] = auto_stub;
    opts.binary_overrides["//talOS/telemetry:node"] = telemetry_bin;
    const int rc = Launcher{opts}.Run();
    out_graph = ReadIfExists(opts.output_dir + "/7001/graph.json");
    return rc;
  };

  {
    std::string graph;
    EXPECT_EQ(
        run_case(
            "valid", "dashboard = \"dashboard.toml\"\n",
            "[[subsystems.telemetry.labels]]\n"
            "channel = \"shooter/status/routine_index\"\n"
            "from = \"autonomous.routines\"\n",
            "[dashboard]\ntitle = \"Drive\"\n[[widgets]]\nkind = \"number\"\n"
            "at = [0, 0, 2, 1]\nchannel = \"shooter/status/supply_v\"\n",
            /*describe_only=*/true, /*allow_graph_errors=*/false, graph),
        0)
        << graph;
    EXPECT_TRUE(GraphErrors(graph).empty()) << graph;
  }

  for (const bool describe_only : {true, false}) {
    SCOPED_TRACE(describe_only ? "bad_label_describe" : "bad_label_launch");
    std::string graph;
    EXPECT_EQ(run_case(describe_only ? "bad_label_d" : "bad_label_l", "",
                       "[[subsystems.telemetry.labels]]\n"
                       "channel = \"shooter/status/nonexistent\"\n"
                       "from = \"autonomous.routines\"\n",
                       "", describe_only, /*allow_graph_errors=*/false, graph),
              1)
        << graph;
    const auto errors = GraphFindings(graph, "error", "telemetry");
    ASSERT_FALSE(errors.empty()) << graph;
    EXPECT_NE(errors[0].find("labels[0].channel"), std::string::npos)
        << errors[0];
  }

  struct LayoutCase {
    const char* tag;
    const char* toml;
    const char* expected_substring;
    bool allow_errors;
    int expected_rc;
  };
  for (const LayoutCase c : {
           LayoutCase{"bad_layout_kind",
                      "[dashboard]\ntitle = \"Drive\"\n[[widgets]]\n"
                      "kind = \"not_a_widget\"\nat = [0, 0, 2, 1]\n",
                      "widgets[0].kind", false, 1},
           LayoutCase{"bad_layout_channel",
                      "[dashboard]\ntitle = \"Drive\"\n[[widgets]]\n"
                      "kind = \"number\"\nat = [0, 0, 2, 1]\n"
                      "channel = \"shooter/status/nope\"\n",
                      "widgets[0].channel", false, 1},
           LayoutCase{"allow_errors",
                      "[dashboard]\n[[widgets]]\nkind = \"number\"\n"
                      "at = [0, 0, 2, 1]\nchannel = \"shooter/status/nope\"\n",
                      "", true, 0},
       }) {
    SCOPED_TRACE(c.tag);
    std::string graph;
    EXPECT_EQ(run_case(c.tag, "dashboard = \"dashboard.toml\"\n", "", c.toml,
                       /*describe_only=*/true, c.allow_errors, graph),
              c.expected_rc)
        << graph;
    const auto errors = GraphFindings(graph, "error", "studio");
    ASSERT_FALSE(errors.empty()) << graph;
    if (c.expected_substring[0] != '\0') {
      EXPECT_NE(errors[0].find(c.expected_substring), std::string::npos)
          << errors[0];
    }
  }
}

// REQ-OPS-12
TEST(LauncherTest, WriteFileAtomicallySyncsTempBeforeRenameAndDirAfterRename) {
  ScopedTempDir dir;
  const std::string target =
      dir.write("manifest.json", "prior-version").string();
  const std::string temp = target + ".tmp";

  struct stat dir_stat {};
  ASSERT_EQ(::stat(dir.path().c_str(), &dir_stat), 0);

  {
    std::vector<std::string> events;
    std::string error;
    const SyncFunction record_sync = [&](int fd) {
      struct stat st {};
      if (::fstat(fd, &st) != 0) {
        events.push_back("fstat_failed");
        errno = EIO;
        return -1;
      }
      if (S_ISREG(st.st_mode)) {
        struct stat tmp_st {};
        const bool matches_tmp = ::stat(temp.c_str(), &tmp_st) == 0 &&
                                 st.st_dev == tmp_st.st_dev &&
                                 st.st_ino == tmp_st.st_ino;
        events.push_back(matches_tmp &&
                                 ReadIfExists(target) == "prior-version" &&
                                 ReadIfExists(temp) == "new-version"
                             ? "sync_temp_before_rename"
                             : "sync_temp_wrong_state");
      } else if (S_ISDIR(st.st_mode)) {
        const bool matches_dir =
            st.st_dev == dir_stat.st_dev && st.st_ino == dir_stat.st_ino;
        events.push_back(matches_dir && ReadIfExists(target) == "new-version" &&
                                 !std::filesystem::exists(temp)
                             ? "sync_dir_after_rename"
                             : "sync_dir_wrong_state");
      } else {
        events.push_back("sync_unexpected_kind");
      }
      return 0;
    };
    EXPECT_TRUE(WriteFileAtomically(target, "new-version", record_sync, error))
        << error;
    EXPECT_EQ(events, (std::vector<std::string>{"sync_temp_before_rename",
                                                "sync_dir_after_rename"}));
    EXPECT_EQ(ReadTextFile(target), "new-version");
    EXPECT_FALSE(std::filesystem::exists(temp));
  }

  {
    int sync_calls = 0;
    std::string error;
    EXPECT_FALSE(WriteFileAtomically(
        target, "corrupt-attempt",
        [&](int) {
          ++sync_calls;
          errno = EIO;
          return -1;
        },
        error));
    EXPECT_FALSE(error.empty());
    EXPECT_EQ(sync_calls, 1);
    EXPECT_EQ(ReadTextFile(target), "new-version");
    EXPECT_FALSE(std::filesystem::exists(temp));
  }
}

// REQ-OPS-08, REQ-OPS-11
TEST(LauncherTest, ManifestWriterStopsBeforeTeardownOnException) {
  SessionEnv env{
      0x0123456789ABCDEFULL,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  const std::string session_dir = env.out_dir;
  const std::thread::id main_thread = std::this_thread::get_id();

  std::mutex mutex;
  std::condition_variable cv;
  bool worker_in_sync = false;
  bool worker_synced = false;
  bool lock_lost_while_writing = false;

  env.options.sync_file = [&](int) {
    if (std::this_thread::get_id() == main_thread) return 0;
    {
      const std::lock_guard lock{mutex};
      worker_in_sync = true;
      worker_synced = true;
    }
    cv.notify_all();
    std::unique_lock lock{mutex};
    for (int i = 0; i < 30; ++i) {
      if (!SessionDirectoryLock::Held(session_dir, false)) {
        lock_lost_while_writing = true;
        break;
      }
      cv.wait_for(lock, std::chrono::milliseconds{5});
    }
    errno = EIO;
    return -1;
  };

  bool threw_once = false;
  env.options.member_spawned = [&](const std::string&) {
    if (threw_once) return;
    threw_once = true;
    std::unique_lock lock{mutex};
    cv.wait_for(lock, kHang, [&] { return worker_in_sync; });
    throw std::runtime_error("injected unwind");
  };

  EXPECT_THROW(static_cast<void>(Launcher{env.options}.Run()),
               std::runtime_error);
  EXPECT_TRUE(worker_synced);
  EXPECT_FALSE(lock_lost_while_writing)
      << "SessionDirectoryLock was released while ManifestWriter was still "
         "running";
  EXPECT_FALSE(SessionDirectoryLock::Held(session_dir, false));
  const std::string talos_log =
      ReadTextFile(session_dir + "/" + std::string{kLauncherOutputFile});
  EXPECT_NE(talos_log.find("cannot persist"), std::string::npos) << talos_log;
}

void WireAlphaWaitForBridge(SessionEnv& env, const std::string& invoked,
                            const std::string& done_fifo) {
  ASSERT_EQ(::mkfifo(done_fifo.c_str(), 0600), 0);
  env.options.binary_overrides["//example/alpha:node"] = WriteStub(
      env.dir, "alpha_wait.sh",
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")},
                     "read _ < '" + done_fifo + "'\nexit 0\n"));
  env.options.binary_overrides["//studio/bridge:studio_bridge"] = WriteStub(
      env.dir, "bridge_rec.sh",
      BridgeDescribeThen("echo \"studio_bridge $*\" >> '" + invoked +
                         "'\necho ok > '" + done_fifo + "'\nexit 0\n"));
}

// REQ-RT-08, REQ-OPS-30
TEST(LauncherTest, StudioBridgeReceivesSimFlagIffSessionIsSimulation) {
  for (const bool simulation : {false, true}) {
    SCOPED_TRACE(simulation ? "simulation" : "robot");
    SessionEnv env{1};
    env.options.simulation = simulation;
    if (simulation) env.options.remote = "127.0.0.1";
    env.options.start_studio_bridge = true;
    env.options.max_restarts = 0;
    const std::string invoked = env.dir.file("invoked").string();
    WireAlphaWaitForBridge(env, invoked, env.dir.file("done.fifo").string());

    ASSERT_EQ(Launcher{env.options}.Run(), 0);
    const std::string launched = ReadIfExists(invoked);
    ASSERT_FALSE(launched.empty()) << "studio_bridge did not record args";
    const bool has_sim = launched.find(" --sim ") != std::string::npos ||
                         launched.find(" --sim\n") != std::string::npos;
    EXPECT_EQ(has_sim, simulation) << launched;
  }
}

// REQ-DEV-56
TEST(LauncherTest, SimSceneFlagsWireGatewayAndStudioBridge) {
  EXPECT_FALSE(HasSimulatorSimSceneOutArg({}));
  EXPECT_FALSE(HasSimulatorSimSceneOutArg({"--physics", "--duration-s", "5"}));
  EXPECT_TRUE(HasSimulatorSimSceneOutArg({"--sim-scene-out", "/tmp/s.json"}));
  EXPECT_TRUE(HasSimulatorSimSceneOutArg({"--sim-scene-out=/tmp/s.json"}));

  auto run_case = [](bool simulation, bool start_gateway,
                     std::vector<std::string> custom_gw_args) {
    SessionEnv env{1};
    std::string toml = ReadTextFile(env.options.config_path);
    const auto pos = toml.find("//example/sim:gateway");
    if (pos != std::string::npos) {
      toml.replace(pos, std::string_view{"//example/sim:gateway"}.size(),
                   "//talOS/simulation:sim_gateway");
    }
    WriteTextFile(env.options.config_path, toml);
    env.options.simulation = simulation;
    if (simulation) env.options.remote = "127.0.0.1";
    env.options.start_sim_gateway = start_gateway;
    env.options.sim_gateway_args = std::move(custom_gw_args);
    env.options.start_studio_bridge = true;
    env.options.max_restarts = 0;

    const std::string invoked = env.dir.file("invoked").string();
    WireAlphaWaitForBridge(env, invoked, env.dir.file("done.fifo").string());
    env.options.binary_overrides["//talOS/simulation:sim_gateway"] =
        WriteStub(env.dir, "gw_rec.sh",
                  RecordingStub("sim_gateway", "//talOS/simulation:sim_gateway",
                                invoked));

    const int rc = Launcher{env.options}.Run();
    return std::tuple{rc, env.out_dir, ReadIfExists(invoked)};
  };

  {
    const auto [rc, session_dir, launched] =
        run_case(/*simulation=*/true, /*start_gateway=*/true, {});
    ASSERT_EQ(rc, 0) << launched;
    const std::string expected_scene =
        session_dir + "/" + std::string{kSimSceneFile};
    EXPECT_NE(launched.find("--sim-scene-out " + expected_scene),
              std::string::npos)
        << launched;
    EXPECT_NE(launched.find("--sim-scene " + expected_scene), std::string::npos)
        << launched;
  }
  {
    ScopedTempDir custom_dir;
    const std::string custom_path =
        custom_dir.file("custom_sim_scene.json").string();
    const auto [rc, session_dir, launched] = run_case(
        /*simulation=*/true, /*start_gateway=*/true,
        {"--sim-scene-out", custom_path});
    ASSERT_EQ(rc, 0) << launched;
    const std::string default_scene =
        session_dir + "/" + std::string{kSimSceneFile};
    EXPECT_NE(launched.find("--sim-scene-out " + custom_path),
              std::string::npos)
        << launched;
    EXPECT_EQ(launched.find("--sim-scene-out " + default_scene),
              std::string::npos)
        << launched;
    EXPECT_NE(launched.find("--sim-scene " + default_scene), std::string::npos)
        << launched;
  }
  {
    const auto [rc, session_dir, launched] =
        run_case(/*simulation=*/false, /*start_gateway=*/false, {});
    ASSERT_EQ(rc, 0) << launched;
    EXPECT_EQ(launched.find("--sim-scene"), std::string::npos) << launched;
  }
}

}  // namespace
}  // namespace talos::launcher
