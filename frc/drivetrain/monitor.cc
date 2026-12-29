// A read-only view of the drivetrain link, for watching a simulation or a real
// robot work.
//
// It subscribes to /hw/status, /drivetrain/state and one target lane
// (/drivetrain/target/<source>) through the public talOS node API and prints
// what is on them: gateway configuration/faults, enable state, target lane,
// chassis velocities, and each module's measured angle and wheel travel. It
// publishes nothing and holds no hardware, so it is safe to start and stop at
// any time.

#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/kinematics/geometry.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/target.h"
#include "talOS/introspection/names.h"
#include "talOS/node/node.h"

namespace {

struct MonitorOptions {
  double rate_hz = 10.0;
  std::string source = "teleop";
  std::array<std::string, drivetrain::kModuleCount> module_names{
      "module0", "module1", "module2", "module3"};
};

MonitorOptions g_options;

const char* on_off(bool value) { return value ? "yes" : " no"; }

std::string FormatAge(talos::Duration age) {
  const double ms = std::chrono::duration<double, std::milli>(age).count();
  char text[32];
  std::snprintf(text, sizeof(text), "%.0f ms", ms);
  return text;
}

class MonitorNode {
 public:
  explicit MonitorNode(talos::Node& node)
      : status_{node.subscribe<bridge::BridgeStatus>(bridge::topics::kStatus,
                                                     {.optional = true})},
        state_{node.subscribe<drivetrain::DrivetrainState>(
            drivetrain::topics::kState, {.optional = true})},
        target_{
            node.subscribe<talos::TargetEnvelope<drivetrain::ChassisTarget>>(
                talos::introspect::naming::TargetLaneTopic("drivetrain",
                                                           g_options.source),
                {.optional = true})} {
    const auto period = std::chrono::duration_cast<talos::Duration>(
        std::chrono::duration<double>{1.0 / g_options.rate_hz});
    node.every(period, [this] { Draw(); });
  }

  void update() {}

 private:
  void Draw() const {
    std::printf("\033[H\033[J");  // Home, then clear: redraw without flicker.
    std::printf("talOS drivetrain monitor        Ctrl-C to stop\n\n");

    std::printf("gateway   ");
    if (!status_.has_value()) {
      std::printf("no /hw/status received. Is hardware_node running?\n\n");
    } else {
      const bridge::BridgeStatus& s = status_.value();
      const bool fault =
          s.alert_error_hardware_fault() || s.alert_error_motor_fault();
      std::printf(
          "configured %s   commissioned %s   enabled %s   fault %s\n"
          "          battery %5.2f V   state age %llu us   age %s   states "
          "%llu\n\n",
          on_off(s.configured()), on_off(s.commissioned()),
          on_off(state_.has_value() && state_->enabled()), on_off(fault),
          s.battery_v(), static_cast<unsigned long long>(s.state_age_us()),
          FormatAge(status_.age()).c_str(),
          static_cast<unsigned long long>(s.states_received_count()));
    }

    std::printf("target    %s lane   ", g_options.source.c_str());
    if (!target_.has_value()) {
      std::printf(
          "none. Try: bazel run "
          "//frc/drivetrain:send_target -- "
          "1 0 0 5\n\n");
    } else {
      const auto& lane = target_.value();
      const drivetrain::ChassisTarget& t = lane.message;
      std::printf(
          "vx %6.2f m/s   vy %6.2f m/s   omega %6.2f rad/s   active %s   "
          "age %s\n"
          "          mode generation %llu\n\n",
          t.vx_mps(), t.vy_mps(), t.omega_radps(), on_off(lane.active != 0),
          FormatAge(target_.age()).c_str(),
          static_cast<unsigned long long>(lane.mode_since_us()));
    }

    std::printf("chassis   ");
    if (!state_.has_value()) {
      std::printf("no /drivetrain/state received.\n");
    } else {
      const drivetrain::DrivetrainState& d = state_.value();
      std::printf(
          "vx %6.2f m/s   vy %6.2f m/s   omega %6.2f rad/s   yaw %6.2f rad\n"
          "          modules_valid %s   yaw_valid %s   age %s\n\n",
          d.vx_mps(), d.vy_mps(), d.omega_radps(), d.yaw_rad(),
          on_off(d.modules_valid()), on_off(d.yaw_valid()),
          FormatAge(state_.age()).c_str());

      std::printf("%-13s %12s %12s\n", "module", "angle (rot)", "travel (m)");
      const std::array<const geometry::SwerveModulePosition*,
                       drivetrain::kModuleCount>
          positions{&d.module0(), &d.module1(), &d.module2(), &d.module3()};
      constexpr double kRadPerRot = 2.0 * std::numbers::pi;
      for (std::size_t i = 0; i < drivetrain::kModuleCount; ++i) {
        std::printf("%-13s %12.4f %12.3f\n", g_options.module_names[i].c_str(),
                    positions[i]->angle_rad() / kRadPerRot,
                    positions[i]->distance_m());
      }
    }
    std::fflush(stdout);
  }

  talos::Subscription<bridge::BridgeStatus> status_;
  talos::Subscription<drivetrain::DrivetrainState> state_;
  talos::Subscription<talos::TargetEnvelope<drivetrain::ChassisTarget>> target_;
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
    int duration_s = 0;
    std::string config_path = "main_processor/configuration/robot.toml";
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--duration-s" && i + 1 < argc) {
        duration_s = std::stoi(argv[++i]);
      } else if (arg == "--rate-hz" && i + 1 < argc) {
        g_options.rate_hz = std::stod(argv[++i]);
      } else if (arg == "--config" && i + 1 < argc) {
        config_path = argv[++i];
      } else if (arg == "--source" && i + 1 < argc) {
        g_options.source = argv[++i];
      } else {
        throw std::invalid_argument(
            "usage: monitor [--duration-s N] [--rate-hz N] [--config PATH] "
            "[--source NAME]\n"
            "  --config: path to robot.toml (default "
            "main_processor/configuration/robot.toml)\n"
            "  --source: the /drivetrain/target/<NAME> lane to watch "
            "(default teleop)");
      }
    }
    if (duration_s < 0) {
      throw std::invalid_argument("duration must be nonnegative");
    }
    if (!std::isfinite(g_options.rate_hz) || g_options.rate_hz <= 0 ||
        g_options.rate_hz > 100) {
      throw std::invalid_argument("rate must be between 0 and 100 Hz");
    }
    (void)talos::introspect::naming::TargetLaneTopic("drivetrain",
                                                     g_options.source);
    const auto geometry = drivetrain::BuildSwerveGeometry(
        talos::config::ParseRobotConfig(config_path), "drivetrain");
    for (std::size_t i = 0; i < drivetrain::kModuleCount; ++i) {
      g_options.module_names[i] = geometry.modules[i].name;
    }

    const auto pid =
#if defined(_WIN32)
        ::_getpid();
#else
        ::getpid();
#endif
    const TempFile log{std::filesystem::temp_directory_path() /
                       ("talos_monitor_" + std::to_string(pid) + ".tlog")};
    std::string prog = argc > 0 ? argv[0] : "monitor";
    std::string sim_flag = "--sim";
    std::string cfg_flag = "--config";
    std::string dur_flag = "--duration-s";
    std::string dur_val = std::to_string(duration_s);
    std::string log_flag = "--log";
    std::string log_val = log.path.string();
    char* node_argv[] = {
        prog.data(),        sim_flag.data(), cfg_flag.data(),
        config_path.data(), dur_flag.data(), dur_val.data(),
        log_flag.data(),    log_val.data(),  nullptr,
    };
    return talos::detail::RunMain(8, node_argv, "drivetrain_monitor",
                                  "//frc/drivetrain:monitor",
                                  talos::detail::MakeInstance<MonitorNode>());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
}
