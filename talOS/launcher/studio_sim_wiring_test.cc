// Regression tests for Wave 4 interactive sim launcher wiring:
// - HasSimulatorSimDsArg detection for --sim-ds-port / --sim-ds-port-file
// - sim_gateway receiving --sim-ds-port-file <session_dir>/sim_ds_port unless
//   caller already supplied a --sim-ds-port* flag
// - studio_bridge receiving --sim-ds-port-file ONLY when simulation &&
//   start_sim_gateway && !output_dir.empty() (never on real-robot or
//   non-gateway sessions)
// - studio_bridge receiving --field-glb and --robot-glb when
//   [studio].field_glb / [studio].robot_glb are configured.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/introspection/describe.h"
#include "talOS/launcher/child_output.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/roster.h"
#include "talOS/launcher/studio_bridge.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/launcher/testdata/supervision_events.h"

namespace talos::launcher {
namespace {

using namespace std::chrono_literals;

constexpr int kHangMs = 10'000;
constexpr int kPollStepMs = 50;

std::filesystem::path TestRoot(std::string_view tag) {
  return std::filesystem::path{::testing::TempDir()} /
         ("studio_sim_wiring_" + std::string{tag});
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream in{path};
  return std::string{(std::istreambuf_iterator<char>(in)),
                     std::istreambuf_iterator<char>()};
}

bool ReadLineFromFifo(const std::filesystem::path& fifo_path, std::string& line,
                      int timeout_ms) {
  // Open O_RDWR | O_NONBLOCK so macOS poll() waits for the child writer
  // instead of returning immediate POLLHUP/EOF before the stub opens it.
  const int fd = ::open(fifo_path.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) return false;
  std::string buf;
  int remaining = timeout_ms;
  while (remaining > 0) {
    ::pollfd pfd{fd, POLLIN, 0};
    const int step = std::min(remaining, kPollStepMs);
    const int rc = ::poll(&pfd, 1, step);
    if (rc > 0) {
      char chunk[256];
      const ssize_t n = ::read(fd, chunk, sizeof(chunk));
      if (n > 0) {
        buf.append(chunk, static_cast<std::size_t>(n));
        const std::size_t nl = buf.find('\n');
        if (nl != std::string::npos) {
          line = buf.substr(0, nl);
          ::close(fd);
          return true;
        }
      } else if (n == 0) {
        break;
      }
    }
    remaining -= step;
  }
  ::close(fd);
  return false;
}

std::string WriteDescribingStub(const std::filesystem::path& path,
                                std::string_view node, std::string_view target,
                                const std::vector<naming::SourceShape>& sources,
                                std::string_view body) {
  introspect::Description desc;
  desc.name = std::string{node};
  desc.target = std::string{target};
  desc.sources = sources;
  std::ostringstream out;
  out << "#!/bin/sh\n"
      << "for arg in \"$@\"; do\n"
      << "  if [ \"$arg\" = \"--describe\" ]; then\n"
      << "    cat <<'TALOS_DESCRIBE'\n"
      << introspect::DescribeToJson(desc) << "TALOS_DESCRIBE\n"
      << "    exit 0\n"
      << "  fi\n"
      << "done\n"
      << body;
  return testing::WriteWarmStub(path.string(), out.str());
}

std::string WriteRobotToml(const std::filesystem::path& path,
                           std::string_view field_glb,
                           std::string_view robot_glb = {}) {
  std::ofstream out{path};
  out << "[robot]\n"
      << "name = \"studio_sim_wiring\"\n"
      << "period_us = 5000\n"
      << "controller_address = \"127.0.0.1\"\n"
      << "sim_gateway = \"//talOS/simulation:sim_gateway\"\n\n"
      << "[subsystems.alpha]\n"
      << "node = \"//example/alpha:node\"\n"
      << "period_us = 5000\n\n"
      << "[subsystems.alpha.motors.m1]\n"
      << "can_id = 1\n";
  if (!field_glb.empty() || !robot_glb.empty()) {
    out << "\n[studio]\n";
    if (!field_glb.empty()) {
      out << "field_glb = \"" << field_glb << "\"\n";
    }
    if (!robot_glb.empty()) {
      out << "robot_glb = \"" << robot_glb << "\"\n";
    }
  }
  return path.string();
}

bool HasFlagValue(const std::vector<std::string>& args, std::string_view flag,
                  std::string_view expected) {
  for (std::size_t i = 0; i + 1 < args.size(); ++i) {
    if (args[i] == flag && args[i + 1] == expected) return true;
  }
  return false;
}

bool HasFlag(const std::vector<std::string>& args, std::string_view flag) {
  return std::find(args.begin(), args.end(), flag) != args.end();
}

// REQ-DEV-05, REQ-DEV-56, REQ-SAFE-35: HasSimulatorSimDsArg detects both
// --sim-ds-port and --sim-ds-port-file (separate or '=' forms).
TEST(StudioSimWiringTest, HasSimulatorSimDsArgDetectsAllForms) {
  EXPECT_FALSE(HasSimulatorSimDsArg({}));
  EXPECT_FALSE(HasSimulatorSimDsArg(
      {"--physics", "--sim-scene-out", "/tmp/sim_scene.json"}));
  EXPECT_TRUE(HasSimulatorSimDsArg({"--sim-ds-port", "12345"}));
  EXPECT_TRUE(HasSimulatorSimDsArg({"--sim-ds-port=12345"}));
  EXPECT_TRUE(HasSimulatorSimDsArg({"--sim-ds-port-file", "/tmp/sim_ds_port"}));
  EXPECT_TRUE(HasSimulatorSimDsArg({"--sim-ds-port-file=/tmp/sim_ds_port"}));
}

// REQ-DEV-05, REQ-DEV-56, REQ-SAFE-35: StudioBridge passes --sim-ds-port-file
// ONLY when simulation && start_sim_gateway && !output_dir.empty(), and passes
// --field-glb / --robot-glb whenever [studio].field_glb / robot_glb are set.
TEST(StudioSimWiringTest, StudioBridgeArgsGateSimDsAndForwardFieldGlb) {
  namespace fs = std::filesystem;
  const fs::path root = TestRoot("bridge_args");
  fs::remove_all(root);
  fs::create_directories(root / "out");

  const auto capture = [&](const std::string& tag, bool simulation,
                           bool start_sim_gateway, std::string_view field_glb,
                           std::string_view robot_glb = {}) {
    const fs::path args_file = root / ("args_" + tag + ".txt");
    const fs::path done_fifo = root / ("done_" + tag + ".fifo");
    ::unlink(done_fifo.c_str());
    EXPECT_EQ(::mkfifo(done_fifo.c_str(), 0600), 0);

    const std::string cfg_path =
        WriteRobotToml(root / ("robot_" + tag + ".toml"), field_glb, robot_glb);
    const config::RobotConfig robot_config = config::ParseRobotConfig(cfg_path);

    const std::string bin = WriteDescribingStub(
        root / ("bridge_" + tag + ".sh"), kStudioBridgeName,
        "//studio/bridge:studio_bridge", {},
        "printf '%s\\n' \"$@\" > \"" + args_file.string() +
            "\"\nprintf 'ok\\n' > \"" + done_fifo.string() + "\"\nexit 0\n");

    LauncherOptions options;
    options.session_id = GenerateSessionId();
    options.output_dir = (root / "out").string();
    options.config_path = cfg_path;
    options.simulation = simulation;
    options.start_sim_gateway = start_sim_gateway;
    options.studio_http_port = 0;

    NodeSpec spec;
    spec.name = std::string{kStudioBridgeName};
    spec.target = "//studio/bridge:studio_bridge";
    spec.binary_path = bin;
    spec.critical = false;
    spec.studio_bridge = true;

    NodeProcessInfo proc;
    proc.name = spec.name;
    proc.target = spec.target;
    proc.critical = false;
    proc.studio_bridge = true;
    proc.binary_path = spec.binary_path;

    NodeDescription desc;
    desc.roster_name = spec.name;
    desc.target = spec.target;
    desc.answered = true;

    testing::SteppedClock clock;
    clock.Freeze();
    ChildOutput output;
    StudioBridge bridge{0,       spec,
                        proc,    robot_config,
                        options, RestartLimits{0, 60000ms},
                        {desc},  (root / "out" / "graph.json").string(),
                        output};
    bridge.Start(proc, clock.clock());
    EXPECT_GT(proc.pid, 0);

    std::string line;
    EXPECT_TRUE(ReadLineFromFifo(done_fifo, line, kHangMs));
    bridge.Finish(proc, /*stop_requested=*/true);
    output.Stop();
    ::unlink(done_fifo.c_str());

    std::vector<std::string> captured;
    std::ifstream in{args_file};
    for (std::string arg; std::getline(in, arg);) captured.push_back(arg);
    return captured;
  };

  const std::string expected_port_file =
      (root / "out" / std::string{kSimDsPortFile}).string();

  // 1. Sim + sim_gateway + field_glb + robot_glb: passes --sim-ds-port-file,
  // --field-glb, and --robot-glb.
  const auto sim_gw =
      capture("sim_gw", true, true, "assets/field.glb", "assets/robot.glb");
  EXPECT_TRUE(HasFlag(sim_gw, "--sim"));
  EXPECT_TRUE(HasFlagValue(sim_gw, "--sim-ds-port-file", expected_port_file));
  EXPECT_TRUE(HasFlagValue(sim_gw, "--field-glb", "assets/field.glb"));
  EXPECT_TRUE(HasFlagValue(sim_gw, "--robot-glb", "assets/robot.glb"));

  // 2. Sim without sim_gateway (e.g. WPILib sim): omits --sim-ds-port-file and
  // unset GLB flags.
  const auto sim_no_gw = capture("sim_no_gw", true, false, "");
  EXPECT_TRUE(HasFlag(sim_no_gw, "--sim"));
  EXPECT_FALSE(HasFlag(sim_no_gw, "--sim-ds-port-file"));
  EXPECT_FALSE(HasFlag(sim_no_gw, "--field-glb"));
  EXPECT_FALSE(HasFlag(sim_no_gw, "--robot-glb"));

  // 3. Real robot (not simulation): omits --sim and --sim-ds-port-file, keeps
  // --field-glb and --robot-glb when configured.
  const auto real_robot =
      capture("real_robot", false, false, "/srv/field.glb", "/srv/robot.glb");
  EXPECT_FALSE(HasFlag(real_robot, "--sim"));
  EXPECT_FALSE(HasFlag(real_robot, "--sim-ds-port-file"));
  EXPECT_TRUE(HasFlagValue(real_robot, "--field-glb", "/srv/field.glb"));
  EXPECT_TRUE(HasFlagValue(real_robot, "--robot-glb", "/srv/robot.glb"));

  // 4. Even if start_sim_gateway were set without simulation, fail closed and
  // never pass --sim-ds-port-file.
  const auto non_sim_gw = capture("non_sim_gw", false, true, "");
  EXPECT_FALSE(HasFlag(non_sim_gw, "--sim"));
  EXPECT_FALSE(HasFlag(non_sim_gw, "--sim-ds-port-file"));

  fs::remove_all(root);
}

// REQ-DEV-05, REQ-DEV-56, REQ-SAFE-35: Launcher wires --sim-ds-port-file
// between sim_gateway and studio_bridge in --sim --start-sim-gateway launches,
// and preserves caller-supplied --sim-ds-port / --sim-ds-port-file overrides.
TEST(StudioSimWiringTest, LauncherWiresSimDsPortFileAndRespectsOverride) {
  namespace fs = std::filesystem;
  const fs::path root = TestRoot("launcher_wire");
  fs::remove_all(root);
  fs::create_directories(root);

  const auto run_case = [&](const std::string& tag,
                            std::vector<std::string> custom_gw_args,
                            std::string_view field_glb,
                            std::string_view robot_glb = {}) {
    const fs::path case_dir = root / tag;
    fs::create_directories(case_dir);
    const fs::path invoked = case_dir / "invoked.txt";
    const fs::path done_fifo = case_dir / "done.fifo";
    EXPECT_EQ(::mkfifo(done_fifo.c_str(), 0600), 0);

    const std::string cfg_path =
        WriteRobotToml(case_dir / "robot.toml", field_glb, robot_glb);

    LauncherOptions options;
    options.session_id = GenerateSessionId();
    options.output_dir = (case_dir / "logs").string();
    options.config_path = cfg_path;
    options.simulation = true;
    options.remote = "127.0.0.1";
    options.start_sim_gateway = true;
    options.sim_gateway_args = std::move(custom_gw_args);
    options.start_studio_bridge = true;
    options.max_restarts = 0;

    options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteDescribingStub(case_dir / "hw.sh", kHardwareNodeName,
                            "//talOS/bridge:hardware_node", {}, "exit 0\n");
    options.binary_overrides["//example/alpha:node"] = WriteDescribingStub(
        case_dir / "alpha.sh", "alpha", "//example/alpha:node", {},
        "read _ < \"" + done_fifo.string() + "\"\nexit 0\n");
    options.binary_overrides["//talOS/simulation:sim_gateway"] =
        WriteDescribingStub(case_dir / "gw.sh", kSimGatewayName,
                            "//talOS/simulation:sim_gateway", {},
                            "echo \"sim_gateway $*\" >> \"" + invoked.string() +
                                "\"\nexit 0\n");
    options.binary_overrides["//studio/bridge:studio_bridge"] =
        WriteDescribingStub(case_dir / "bridge.sh", kStudioBridgeName,
                            "//studio/bridge:studio_bridge", {},
                            "echo \"studio_bridge $*\" >> \"" +
                                invoked.string() + "\"\nprintf 'ok\\n' > \"" +
                                done_fifo.string() + "\"\nexit 0\n");

    const int rc = Launcher{options}.Run();
    const std::string session_dir =
        options.output_dir + "/" + std::to_string(options.session_id);
    const std::string log = ReadFile(invoked);
    ::unlink(done_fifo.c_str());
    return std::tuple{rc, session_dir, log};
  };

  // 1. Default wiring passes identical <session_dir>/sim_ds_port to both.
  {
    const auto [rc, session_dir, log] =
        run_case("default", {}, "bazel-bin/robot/field.glb",
                 "bazel-bin/robot/robot.glb");
    ASSERT_EQ(rc, 0) << log;
    const std::string expected =
        session_dir + "/" + std::string{kSimDsPortFile};
    EXPECT_NE(log.find("sim_gateway "), std::string::npos) << log;
    EXPECT_NE(log.find("--sim-ds-port-file " + expected), std::string::npos)
        << log;
    const std::size_t gw_line = log.find("sim_gateway ");
    const std::size_t bridge_line = log.find("studio_bridge ");
    ASSERT_NE(gw_line, std::string::npos) << log;
    ASSERT_NE(bridge_line, std::string::npos) << log;
    EXPECT_NE(log.find("--field-glb bazel-bin/robot/field.glb", bridge_line),
              std::string::npos)
        << log;
    EXPECT_NE(log.find("--robot-glb bazel-bin/robot/robot.glb", bridge_line),
              std::string::npos)
        << log;
  }

  // 2. Caller-supplied --sim-ds-port-file is preserved without injecting a
  // duplicate default path on sim_gateway.
  {
    const std::string custom_file = (root / "custom_ds_port").string();
    const auto [rc, session_dir, log] =
        run_case("custom_file", {"--sim-ds-port-file", custom_file}, "");
    ASSERT_EQ(rc, 0) << log;
    const std::string default_file =
        session_dir + "/" + std::string{kSimDsPortFile};
    const std::size_t gw_start = log.find("sim_gateway ");
    ASSERT_NE(gw_start, std::string::npos) << log;
    const std::size_t gw_end = log.find('\n', gw_start);
    const std::string gw_cmd = log.substr(gw_start, gw_end - gw_start);
    EXPECT_NE(gw_cmd.find("--sim-ds-port-file " + custom_file),
              std::string::npos)
        << gw_cmd;
    EXPECT_EQ(gw_cmd.find("--sim-ds-port-file " + default_file),
              std::string::npos)
        << gw_cmd;
  }

  // 3. Caller-supplied --sim-ds-port prevents default --sim-ds-port-file on
  // sim_gateway.
  {
    const auto [rc, session_dir, log] =
        run_case("custom_port", {"--sim-ds-port", "0"}, "");
    ASSERT_EQ(rc, 0) << log;
    const std::size_t gw_start = log.find("sim_gateway ");
    ASSERT_NE(gw_start, std::string::npos) << log;
    const std::size_t gw_end = log.find('\n', gw_start);
    const std::string gw_cmd = log.substr(gw_start, gw_end - gw_start);
    EXPECT_NE(gw_cmd.find("--sim-ds-port 0"), std::string::npos) << gw_cmd;
    EXPECT_EQ(gw_cmd.find("--sim-ds-port-file"), std::string::npos) << gw_cmd;
  }

  fs::remove_all(root);
}

}  // namespace
}  // namespace talos::launcher
