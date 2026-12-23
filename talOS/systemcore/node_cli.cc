#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/introspection/describe.h"
#include "talOS/systemcore/hal_interface.h"
#include "talOS/systemcore/node.h"

namespace talos::systemcore {
namespace {

constexpr int kMaxCanId = 62;

constexpr const char* kUsageMessage =
    "usage: systemcore_node --config PATH [--remote IP] [--local-address IP] "
    "[--remote-port PORT] [--local-port PORT] [--duration-s N] [--sim] "
    "[--log PATH] [--log-max-bytes N] [--log-window-us N] [--session-id ID] "
    "[--probe-motor-id CAN_ID] [--probe-can-bus BUS] [--print-status] "
    "[--describe]";

std::string ParseNonEmptyFlag(std::string_view flag, std::string_view value) {
  if (value.empty()) {
    throw std::invalid_argument("empty value for " + std::string{flag});
  }
  return std::string{value};
}

}  // namespace

int RunSystemCoreNodeMain(int argc, char** argv) {
  try {
    std::string config_path;
    int duration_s = 0;
    bool describe = false;
    SystemCoreNodeOptions opts{};
    std::optional<uint8_t> probe_motor_id;
    std::string probe_can_bus;

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--config" && i + 1 < argc) {
        config_path = ParseNonEmptyFlag(arg, argv[++i]);
      } else if ((arg == "--remote" || arg == "--local-address") &&
                 i + 1 < argc) {
        static_cast<void>(ParseNonEmptyFlag(arg, argv[++i]));
      } else if ((arg == "--remote-port" || arg == "--local-port") &&
                 i + 1 < argc) {
        static_cast<void>(config::ParsePortFlag(arg, argv[++i]));
      } else if (arg == "--duration-s" && i + 1 < argc) {
        duration_s = config::ParseIntFlag(arg, argv[++i], 0);
      } else if (arg == "--sim") {
        opts.simulation = true;
      } else if (arg == "--describe") {
        describe = true;
      } else if (arg == "--log" && i + 1 < argc) {
        opts.log_path = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--log-max-bytes" && i + 1 < argc) {
        opts.log_max_bytes = config::ParseUint64Flag(arg, argv[++i]);
      } else if (arg == "--log-window-us" && i + 1 < argc) {
        opts.log_window = event::log::ParseLogWindowUs(argv[++i]);
      } else if (arg == "--session-id" && i + 1 < argc) {
        opts.session_id = config::ParseUint64Flag(arg, argv[++i]);
      } else if (arg == "--probe-motor-id" && i + 1 < argc) {
        const int parsed = config::ParseIntFlag(arg, argv[++i], 0);
        if (parsed > kMaxCanId) {
          throw std::invalid_argument("--probe-motor-id exceeds max CAN ID 62");
        }
        probe_motor_id = static_cast<uint8_t>(parsed);
      } else if (arg == "--probe-can-bus" && i + 1 < argc) {
        probe_can_bus = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--print-status") {
        opts.print_status = true;
      } else {
        throw std::invalid_argument(kUsageMessage);
      }
    }

    if (config_path.empty()) {
      throw std::invalid_argument(kUsageMessage);
    }
    if (probe_motor_id.has_value()) {
      opts.probe_motor = ProbeMotorOverride{
          .can_id = *probe_motor_id,
          .can_bus = probe_can_bus,
      };
    }

    auto robot_config = config::ParseRobotConfig(config_path);
    if (robot_config.simulation_only && !opts.simulation && !describe) {
      throw std::invalid_argument(
          config_path +
          " sets [robot] simulation_only = true; systemcore_node refuses it "
          "without --sim");
    }

    SystemCoreNode node{std::move(robot_config), CreatePlatformSystemCoreHal(),
                        std::move(opts)};
    if (describe) {
      std::fputs(introspect::DescribeToJson(node.Describe()).c_str(), stdout);
      return 0;
    }
    if (!node.Open()) {
      throw std::runtime_error("failed to open systemcore_node");
    }
    return node.Run(duration_s);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "systemcore_node error: %s\n", e.what());
    return 1;
  }
}

}  // namespace talos::systemcore
