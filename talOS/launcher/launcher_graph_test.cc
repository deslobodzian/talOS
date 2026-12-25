#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "schema_test/shapes_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_process_test_support.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::DescribingStub;
using ::talos::launcher::testing::Endpoint;
using ::talos::launcher::testing::ExpectPreProbeRefusal;
using ::talos::launcher::testing::GraphErrors;
using ::talos::launcher::testing::GraphFindings;
using ::talos::launcher::testing::kHang;
using ::talos::launcher::testing::kStubThatHangsOnDescribe;
using ::talos::launcher::testing::kStubWithoutDescribe;
using ::talos::launcher::testing::LoadManifestJson;
using ::talos::launcher::testing::MakeDescription;
using ::talos::launcher::testing::ManifestNode;
using ::talos::launcher::testing::NodeDescribeThenSleep;
using ::talos::launcher::testing::ReadIfExists;
using ::talos::launcher::testing::RecordingStub;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::SessionEnv;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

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
  EXPECT_NE(graph.find("\"can_buses\": [\"can_s2\"]"), std::string::npos)
      << graph;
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
  EXPECT_NE(env.graph_json().find(
                "\"can_buses\": [\"can_s2\", \"Drive\", \"Shooter\"]"),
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
bus = "can_s2"
can_id = 1

[subsystems.beta]
node = "//example/beta:node"

[subsystems.beta.motors.m2]
type = "TalonFX"
bus = "can_s2"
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

}  // namespace
}  // namespace talos::launcher
