// Sim/bench tool only: publishes a chassis target on one drivetrain lane,
// /drivetrain/target/<source>, bypassing the operator interface. The
// drivetrain follows it only while the robot is enabled and the Driver
// Station mode's [robot.targets] policy selects that source (teleop by
// default). Uses talos::TargetLane so each envelope carries the mode
// generation of the newest Driver Station packet on /hw/state/driver_station
// (0 while there is none or it names no mode). Never use it on a robot at a
// match.

#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "drivetrain/drive_message_generated.h"
#include "talOS/devices/target.h"
#include "talOS/introspection/names.h"
#include "talOS/node/node.h"

namespace {

constexpr const char* kUsage =
    "usage: send_target [--source NAME] VX_MPS VY_MPS OMEGA_RADPS DURATION_S\n"
    "  Sim/bench tool only: writes /drivetrain/target/<NAME> (default teleop)\n"
    "  directly, bypassing the operator interface. The drivetrain drives only\n"
    "  while enabled in a Driver Station mode whose policy selects NAME.";

struct Options {
  std::string source = "teleop";
  double vx = 0;
  double vy = 0;
  double omega = 0;
  int seconds = 0;
};

Options g_options;

class SendTargetNode {
 public:
  explicit SendTargetNode(talos::Node& node)
      : lane_{node, "drivetrain", g_options.source} {}

  ~SendTargetNode() { lane_.release(); }

  void update() {
    lane_.send(
        drivetrain::ChassisTarget{g_options.vx, g_options.vy, g_options.omega});
  }

 private:
  talos::TargetLane<drivetrain::ChassisTarget> lane_;
};

struct TempFile {
  std::filesystem::path path;
  ~TempFile() {
    std::error_code ec;
    if (!path.empty()) std::filesystem::remove(path, ec);
  }
};

}  // namespace

int main(int argc, char** argv) {
  try {
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--source" && i + 1 < argc) {
        g_options.source = argv[++i];
      } else {
        positional.push_back(arg);
      }
    }
    if (positional.size() != 4 || g_options.source.empty()) {
      throw std::invalid_argument(kUsage);
    }
    g_options.vx = std::stod(positional[0]);
    g_options.vy = std::stod(positional[1]);
    g_options.omega = std::stod(positional[2]);
    g_options.seconds = std::stoi(positional[3]);
    if (!std::isfinite(g_options.vx) || !std::isfinite(g_options.vy) ||
        !std::isfinite(g_options.omega) || g_options.seconds <= 0) {
      throw std::invalid_argument("invalid target");
    }
    // Validate the target lane name up front.
    (void)talos::introspect::naming::TargetLaneTopic("drivetrain",
                                                     g_options.source);

    const auto pid =
#if defined(_WIN32)
        ::_getpid();
#else
        ::getpid();
#endif
    const std::string stem = "talos_send_target_" + std::to_string(pid);
    const TempFile cfg{std::filesystem::temp_directory_path() /
                       (stem + ".toml")};
    const TempFile log{std::filesystem::temp_directory_path() /
                       (stem + ".tlog")};
    {
      std::ofstream out{cfg.path};
      out << "[robot]\n"
             "period_us = 20000\n"
             "command_timeout_us = 100000\n"
             "[subsystems.drivetrain_send_target]\n";
      if (!out) throw std::runtime_error("cannot write temporary config");
    }

    std::string prog = argc > 0 ? argv[0] : "send_target";
    std::string sim_flag = "--sim";
    std::string cfg_flag = "--config";
    std::string cfg_val = cfg.path.string();
    std::string dur_flag = "--duration-s";
    std::string dur_val = std::to_string(g_options.seconds);
    std::string log_flag = "--log";
    std::string log_val = log.path.string();
    char* node_argv[] = {
        prog.data(),     sim_flag.data(), cfg_flag.data(),
        cfg_val.data(),  dur_flag.data(), dur_val.data(),
        log_flag.data(), log_val.data(),  nullptr,
    };
    return talos::detail::RunMain(
        8, node_argv, "drivetrain_send_target", "//frc/drivetrain:send_target",
        talos::detail::MakeInstance<SendTargetNode>());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
}
