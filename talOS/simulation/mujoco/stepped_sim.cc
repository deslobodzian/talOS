#include "talOS/simulation/mujoco/stepped_sim.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>

#include "geometry/geometry_generated.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/schedule.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/gateway_internal.h"
#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/mujoco/default_field.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

namespace ds = driver_station;
using talos::detail::SimAccess;
namespace gateway = simulation::internal;

constexpr double kUsPerS = 1e6;
constexpr std::uint64_t kNsPerUs = 1000;
constexpr const char* kDefaultModeSchedule = "disabled:2,auto:15";
constexpr const char* kDefaultDurationS = "18";
constexpr int kTraceDecimals = 6;
// Apart enough that no --seed gives one of SteppedSimProgram::seeds the value
// another has.
constexpr std::int64_t kSeedStride = 1'000'003;
constexpr std::int64_t kMaxSeed =
    std::numeric_limits<std::int64_t>::max() / kSeedStride;
// Lower bound on --speed and upper bound on sleep horizon so
// sim.now_s() / *flags.speed never overflows steady_clock::duration (int64 ns).
constexpr double kMinSpeed = 1e-6;
constexpr double kMaxSleepDurationS = 86'400.0;

struct Flags {
  std::vector<std::string> settings;
  std::optional<double> speed;
  std::optional<std::int64_t> seed;
  std::string trace_out;
  std::vector<std::string> gateway;  // sim_gateway's own, argv[0] first
};

Flags ParseFlags(int argc, char** argv) {
  Flags flags;
  const std::string argv0 = (argc > 0 && argv != nullptr && argv[0] != nullptr)
                                ? argv[0]
                                : "stepped_sim";
  flags.gateway.push_back(argv0);
  bool schedule = false;
  bool duration = false;
  for (int i = 1; i < argc && argv != nullptr; ++i) {
    if (argv[i] == nullptr) {
      throw std::invalid_argument("stepped_sim: null argument in argv");
    }
    const std::string arg{argv[i]};
    const auto value = [&] {
      if (i + 1 >= argc || argv[i + 1] == nullptr || *argv[i + 1] == '\0') {
        throw std::invalid_argument(arg + " needs a value");
      }
      return std::string{argv[++i]};
    };
    if (arg == "--auto") {
      flags.settings.push_back("autonomous.default_routine=\"" + value() +
                               "\"");
    } else if (arg == "--set") {
      flags.settings.push_back(value());
    } else if (arg == "--speed") {
      flags.speed = ds::ParseFiniteDecimal(value());
      if (!flags.speed || !std::isfinite(*flags.speed) ||
          !(*flags.speed >= kMinSpeed)) {
        throw std::invalid_argument("--speed must be a finite number >= 1e-6");
      }
    } else if (arg == "--seed") {
      const std::string text = value();
      std::int64_t seed = 0;
      const auto [end, error] =
          std::from_chars(text.data(), text.data() + text.size(), seed);
      if (error != std::errc{} || end != text.data() + text.size() ||
          seed < 0) {
        throw std::invalid_argument("--seed must be a whole number, 0 or more");
      }
      if (seed > kMaxSeed) {
        throw std::invalid_argument("--seed is out of range");
      }
      flags.seed = seed;
    } else if (arg == "--trace-out") {
      flags.trace_out = value();
    } else {
      schedule = schedule || arg == "--mode-schedule";
      duration = duration || arg == "--duration-s";
      flags.gateway.push_back(arg);
    }
  }
  if (!schedule) {
    flags.gateway.insert(flags.gateway.end(),
                         {"--mode-schedule", kDefaultModeSchedule});
    if (!duration) {
      flags.gateway.insert(flags.gateway.end(),
                           {"--duration-s", kDefaultDurationS});
    }
  }
  return flags;
}

// Applies one `--set SUBSYSTEM.KEY=VALUE`: KEY may be dotted into tables, and
// VALUE is TOML, so a string needs its quotes. The key must exist already, so
// a misspelt one is refused rather than ignored.
void SetParameter(config::RobotConfig& config, const std::string& setting) {
  const auto refuse = [&setting](std::string_view why) {
    throw std::invalid_argument("--set " + setting + ": " + std::string{why});
  };
  const std::size_t equals = setting.find('=');
  if (equals == std::string::npos || setting.find('.') > equals) {
    refuse("needs SUBSYSTEM.KEY=VALUE");
  }
  const std::string key = setting.substr(0, equals);
  toml::node* target =
      config::MutableTomlData(config).at_path("subsystems." + key).node();
  if (target == nullptr) refuse("no such parameter in the config");
  toml::table parsed;
  try {
    parsed = toml::parse("value = " + setting.substr(equals + 1));
  } catch (const toml::parse_error& error) {
    refuse(error.description());
  }
  const toml::node& value = *parsed.get("value");
  target->visit([&](auto& old) {
    using Node = std::remove_cvref_t<decltype(old)>;
    if constexpr (toml::is_floating_point<Node>) {
      const auto number = value.value<double>();
      if (!number || !std::isfinite(*number)) refuse("needs a finite number");
      old = *number;
    } else {
      const auto* same = value.as<Node>();
      if (same == nullptr) refuse("has another type in the config");
      old = *same;
    }
  });
}

class SteppedSim {
 public:
  SteppedSim(const SteppedSimProgram& program, gateway::GatewayArgs args,
             MujocoGatewayExtension& extension, config::RobotConfig config,
             const std::string& config_path)
      : program_{program},
        args_{std::move(args)},
        extension_{extension},
        config_{std::move(config)},
        sim_{config_path, config_} {
    config_.hardware.commissioned = true;
    args_.options.wheel_radius_m = config_.simulation.wheel_radius_m *
                                   args_.perturbations.wheel_radius_scale;
    ApplyStartPose(config_, args_.start_pose_flag, args_.options);
    backend_.emplace(args_.options);
    gateway::ConfigurePhysicsBackend(config_, config_.hardware,
                                     args_.perturbations, *backend_);
    extension_.SetPerturbations(args_.perturbations);
    extension_.Configure(config_, args_.options, *backend_);
    ResolveFaults(args_.faults, config_.hardware);

    for (const HostedNode& node : program_.nodes) node.add(sim_);
    // In order, once a period: the Driver Station, the gateway (which stamps
    // FMS time/message right after Gateway::Tick, before publishing the Driver
    // Station packet, matching gateway_main.cc), the results.
    const std::chrono::microseconds period{config_.hardware.period_us};
    SimAccess::every(sim_, period, [this] { return BeforeGateway(); });
    hardware_.emplace(sim_, *backend_, [this](ds::DriverStationData& ds_data) {
      FmsStamp stamp;
      extension_.Stamp(stamp);
      ds_data.fms.match_time_s =
          std::isfinite(stamp.match_time_s) ? stamp.match_time_s : 0.0F;
      static_assert(std::tuple_size_v<decltype(stamp.game_specific_message)> ==
                    ds::kMaxGameMessageLength);
      std::copy(stamp.game_specific_message.begin(),
                stamp.game_specific_message.end() - 1,
                std::begin(ds_data.fms.game_specific_message));
      std::end(ds_data.fms.game_specific_message)[-1] = '\0';
    });
    SimAccess::every(sim_, period, [this] { return AfterGateway(); });
  }

  // Runs one period, the first of them the instant 0 as well.
  void Step() {
    sim_.step(std::chrono::microseconds{config_.hardware.period_us});
  }

  void Publish(std::string_view topic, std::span<const std::byte> message) {
    SimAccess::publish_raw(sim_, topic, message.data(), message.size());
  }

  double now_s() const { return static_cast<double>(NowUs()) / kUsPerS; }
  double duration_s() const { return args_.duration_s; }
  bool finished() const {
    return enabled_at_us_ && program_.finished && program_.finished(sim_);
  }
  // Since the robot was first enabled, as the match clock counts it.
  double enabled_s() const {
    return enabled_at_us_
               ? static_cast<double>(NowUs() - *enabled_at_us_) / kUsPerS
               : 0.0;
  }
  const auto& truth() const { return backend_->truth(); }

 private:
  std::uint64_t NowUs() const {
    return static_cast<std::uint64_t>(sim_.now().nanos()) / kNsPerUs;
  }

  bool BeforeGateway() {
    const std::uint64_t now_us = NowUs();
    const std::chrono::microseconds elapsed{now_us};
    while (phase_ + 1 < args_.phases.size() &&
           elapsed >= args_.phases[phase_].end) {
      ++phase_;
    }
    while (joystick_ < args_.joysticks.size() &&
           elapsed >= args_.joysticks[joystick_].start) {
      station_.joysticks[0] = args_.joysticks[joystick_++].joystick;
    }
    if (ApplyFaults(args_.faults, now_s(), *backend_)) {
      hardware_->lose_states(1);
    }
    station_.sample_time_us = now_us;
    station_.fms.alliance = args_.alliance;
    station_.fms.flags = ds::ShownFlags(args_.phases[phase_].flags);
    const bool enabled = ds::GatewayEnabled(station_.fms.flags);
    if (enabled && !enabled_at_us_) enabled_at_us_ = now_us;
    hardware_->enable(enabled);
    extension_.BeforeTick({.now_us = now_us,
                           .schedule_us = now_us,
                           .driver_station = &station_,
                           .push = PushAt(args_.pushes, now_s())});
    hardware_->set_driver_station(station_);
    return true;
  }

  bool AfterGateway() {
    const std::uint64_t now_us = NowUs();
    extension_.AfterTick(now_us);

    const auto lag_us = static_cast<std::uint64_t>(
        std::max<std::int32_t>(backend_->plant_time().lag_us, 0));
    const std::uint64_t truth_ns =
        (now_us - std::min(now_us, lag_us)) * kNsPerUs;
    const auto& t = backend_->truth();
    sim_.publish(::sim::topics::kState,
                 geometry::OdometrySample{
                     truth_ns, geometry::Pose2d{t.x_m, t.y_m, t.yaw_rad},
                     geometry::Twist2d{t.vx_mps, t.vy_mps, t.omega_radps}});
    sim_.publish(
        ::sim::topics::kChassis,
        ::sim::ChassisPose{truth_ns, t.x_m, t.y_m, t.z_m, t.roll_rad,
                           t.pitch_rad, t.yaw_rad, t.vx_mps, t.vy_mps, t.vz_mps,
                           t.wx_radps, t.wy_radps, t.wz_radps});
    return true;
  }

  const SteppedSimProgram& program_;
  gateway::GatewayArgs args_;
  MujocoGatewayExtension& extension_;
  config::RobotConfig config_;
  // After the backend and before the hardware that drives it.
  std::optional<hardware::sim::PhysicsSimBackend> backend_;
  testing::Sim sim_;
  std::optional<testing::SimHardware> hardware_;
  ds::DriverStationData station_{};
  std::size_t phase_{0};
  std::size_t joystick_{0};
  std::optional<std::uint64_t> enabled_at_us_;
};

int Run(int argc, char** argv, const SteppedSimProgram& program) {
  InstallMujocoProcessHandlers();
  Flags flags = ParseFlags(argc, argv);
  SteppedSim* running = nullptr;
  const std::string argv0 =
      (argc > 0 && argv != nullptr && argv[0] != nullptr) ? argv[0] : "";
  MujocoGatewayExtension extension{{
      .default_field = DefaultField(argv0, program.source_repository,
                                    program.default_field_rlocation),
      .make_rules = program.make_rules,
      .log = &std::cerr,
      .sink =
          [&running](std::string_view topic,
                     std::span<const std::byte> message) {
            running->Publish(topic, message);
          },
  }};
  std::vector<char*> gateway_argv;
  for (std::string& arg : flags.gateway) gateway_argv.push_back(arg.data());
  gateway::GatewayArgs args = gateway::ParseGatewayArgs(
      static_cast<int>(gateway_argv.size()), gateway_argv.data(),
      {"stepped_sim", "mujoco", true}, &extension);
  if (args.config_path == nullptr) {
    throw std::invalid_argument("stepped_sim needs --config PATH");
  }
  if (!(args.duration_s > 0.0)) {
    throw std::invalid_argument("stepped_sim needs a positive --duration-s");
  }
  if (args.sim_ds_port || args.sim_ds_port_file || args.schedule_start_file) {
    throw std::invalid_argument(
        "stepped_sim takes no --sim-ds-port or --schedule-start-file: nothing "
        "outside it shares its clock");
  }
  const std::string config_path{args.config_path};
  config::RobotConfig config = config::ParseRobotConfig(config_path);
  for (const std::string& setting : flags.settings) {
    SetParameter(config, setting);
  }
  if (flags.seed) {
    toml::table* mujoco =
        config::MutableTomlData(config).at_path("simulation.mujoco").as_table();
    if (mujoco == nullptr) {
      throw std::invalid_argument("--seed needs [simulation.mujoco]");
    }
    mujoco->insert_or_assign("seed", *flags.seed);
    if (toml::table* noise = config::MutableTomlData(config)
                                 .at_path("simulation.noise")
                                 .as_table();
        noise != nullptr) {
      noise->insert_or_assign("seed", *flags.seed);
    }
    const std::int64_t offset = *flags.seed * kSeedStride;
    for (const std::string& key : program.seeds) {
      toml::value<std::int64_t>* const seed = config::MutableTomlData(config)
                                                  .at_path("subsystems." + key)
                                                  .as_integer();
      if (seed == nullptr) {
        throw std::invalid_argument("--seed: " + key +
                                    " is no whole number in the config");
      }
      const std::int64_t base = seed->get();
      if (base > std::numeric_limits<std::int64_t>::max() - offset) {
        throw std::invalid_argument("--seed: " + key + " overflows int64");
      }
      *seed = base + offset;
    }
  }
  // Again, for the hardware config and its checks to see the settings too.
  config = config::ParseRobotConfigTable(config::MutableTomlData(config));
  SteppedSim sim{program, std::move(args), extension, std::move(config),
                 config_path};
  running = &sim;

  std::ofstream trace;
  if (!flags.trace_out.empty()) {
    trace.open(flags.trace_out);
    trace << std::fixed << std::setprecision(kTraceDecimals)
          << "time_s,x_m,y_m,yaw_rad,blue_points,red_points\n";
  }
  const auto started = std::chrono::steady_clock::now();
  const auto wall_s = [&started] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                         started)
        .count();
  };
  std::optional<double> finished_at_s;  // since enabled
  double end_s = sim.duration_s();
  while (sim.now_s() < end_s) {
    sim.Step();
    if (trace.is_open()) {
      const auto& t = sim.truth();
      trace << sim.now_s() << ',' << t.x_m << ',' << t.y_m << ',' << t.yaw_rad
            << ',' << extension.match_state().blue_points_count() << ','
            << extension.match_state().red_points_count() << '\n';
    }
    if (!finished_at_s && sim.finished()) {
      finished_at_s = sim.enabled_s();
      end_s = std::min(end_s, sim.now_s() + kSettleS);
    }
    if (flags.speed) {
      const double target_s = sim.now_s() / *flags.speed;
      if (std::isfinite(target_s) && target_s > 0.0) {
        const auto wake_offset =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(
                    std::min(target_s, kMaxSleepDurationS)));
        const auto max_offset =
            std::chrono::steady_clock::time_point::max() - started;
        std::this_thread::sleep_until(started +
                                      std::min(wake_offset, max_offset));
      }
    }
  }
  const double took_s = wall_s();
  if (!flags.trace_out.empty() && !trace.flush()) {
    throw std::runtime_error("cannot write " + flags.trace_out);
  }
  const std::string finished =
      finished_at_s ? std::to_string(*finished_at_s) : "never";
  const double speed_x = took_s > 0.0 ? sim.now_s() / took_s : 0.0;
  std::printf(
      "stepped_sim: blue_points=%u red_points=%u finished_s=%s "
      "simulated_s=%.3f wall_s=%.3f speed=%.1fx\n",
      extension.match_state().blue_points_count(),
      extension.match_state().red_points_count(), finished.c_str(), sim.now_s(),
      took_s, speed_x);
  return 0;
}

}  // namespace

int RunSteppedSim(int argc, char** argv, const SteppedSimProgram& program) {
  try {
    return Run(argc, argv, program);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "stepped_sim: %s\n", e.what());
    return 1;
  }
}

}  // namespace talos::simulation::mujoco
