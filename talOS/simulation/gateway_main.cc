#include "talOS/simulation/gateway_main.h"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <iostream>
#include <iterator>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "geometry/geometry_descriptor.h"
#include "geometry/geometry_generated.h"
#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/sampler.h"
#include "talOS/driver_station/schedule.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/endpoint.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"
#include "talOS/simulation/plant_clock.h"
#include "talOS/simulation/ports.h"
#include "talOS/simulation/schedules.h"

namespace {

namespace ds = talos::driver_station;

constexpr const char* kNodeName = "sim_gateway";
constexpr const char* kUsage =
    "usage: sim_gateway --config PATH [--physics "
    "[--start-pose X_M,Y_M,YAW_RAD] [--wheel-radius-error FRAC] "
    "[--wheel-slip-gain G] [--gyro-drift-radps R] "
    "[--friction-scale S] [--mass-scale S] [--cg-offset-m DX,DY,DZ] "
    "[--wheel-radius-scale S] [--battery-voltage-offset-v V] "
    "[--battery-resistance-scale S]] [--sim-scene-out PATH] [--duration-s N] "
    "[--mode-schedule mode:seconds,...] [--alliance blue|red] "
    "[--joystick-schedule 'time:axes=...;buttons=MASK;pov=DEG|...'] "
    "[--fault-schedule 'start:end:kind:target[:volts]|...'] "
    "[--schedule-start-file PATH] [--port N] [--remote-port N] [--session-id "
    "N]";

// Shared-memory slot contracts: docs/DATA_FLOW.md.
static_assert(sizeof(geometry::OdometrySample) == 56);
static_assert(sizeof(sim::ChassisPose) == 104);

// Next loop deadline on the node clock after a tick finishes at `end`, with
// `deadline` the previous deadline and `period` the configured tick period.
// While each tick finishes on time, advancing by `period` keeps phase; after a
// host pause or tick overrun (`deadline + period <= end`), missed deadlines are
// dropped and the next tick aligns to `end + period` instead of firing a
// zero-sleep UDP catch-up burst (matching LoopSchedule::NextWakeUs semantics).
constexpr talos::event::MonotonicTime NextTickDeadline(
    talos::event::MonotonicTime deadline, talos::event::MonotonicTime end,
    talos::event::Duration period) {
  const auto next = deadline + period;
  return next > end ? next : end + period;
}
static_assert(
    NextTickDeadline(talos::event::MonotonicTime::from_nanos(10'000'000),
                     talos::event::MonotonicTime::from_nanos(10'500'000),
                     std::chrono::milliseconds{5}) ==
    talos::event::MonotonicTime::from_nanos(15'000'000));
static_assert(
    NextTickDeadline(talos::event::MonotonicTime::from_nanos(10'000'000),
                     talos::event::MonotonicTime::from_nanos(15'000'000),
                     std::chrono::milliseconds{5}) ==
    talos::event::MonotonicTime::from_nanos(20'000'000));
static_assert(
    NextTickDeadline(talos::event::MonotonicTime::from_nanos(10'000'000),
                     talos::event::MonotonicTime::from_nanos(200'000'000),
                     std::chrono::milliseconds{5}) ==
    talos::event::MonotonicTime::from_nanos(205'000'000));

// Each value parser takes the flag it parses for, so a refusal names it.
double FiniteNumber(std::string_view flag, const std::string& text) {
  const auto refuse = [&] {
    return std::invalid_argument(std::string{flag} +
                                 " must be a finite decimal number: " + text);
  };
  if (text.empty() ||
      std::isspace(static_cast<unsigned char>(text.front())) != 0) {
    throw refuse();
  }
  std::string_view digits{text};
  if (digits.front() == '+' || digits.front() == '-') {
    digits.remove_prefix(1);
  }
  if (digits.size() >= 2 && digits[0] == '0' &&
      (digits[1] == 'x' || digits[1] == 'X')) {
    throw refuse();
  }
  std::size_t used = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception&) {
    throw refuse();
  }
  if (used != text.size() || !std::isfinite(value)) {
    throw refuse();
  }
  return value;
}

talos::config::SimulationStartPose StartPose(const std::string& text) {
  constexpr std::string_view kFlag = "--start-pose";
  const auto first = text.find(',');
  const auto second =
      first == std::string::npos ? first : text.find(',', first + 1);
  if (first == std::string::npos || second == std::string::npos ||
      text.find(',', second + 1) != std::string::npos) {
    throw std::invalid_argument("--start-pose needs X_M,Y_M,YAW_RAD");
  }
  return {
      .x_m = FiniteNumber(kFlag, text.substr(0, first)),
      .y_m = FiniteNumber(kFlag, text.substr(first + 1, second - first - 1)),
      .yaw_rad = FiniteNumber(kFlag, text.substr(second + 1))};
}

double PositiveScale(std::string_view flag, const std::string& text) {
  const double value = FiniteNumber(flag, text);
  if (!(value > 0.0)) {
    throw std::invalid_argument(std::string{flag} +
                                " must be finite and positive: " + text);
  }
  return value;
}

std::array<double, 3> CgOffset(const std::string& text) {
  constexpr std::string_view kFlag = "--cg-offset-m";
  const auto first = text.find(',');
  const auto second =
      first == std::string::npos ? first : text.find(',', first + 1);
  if (first == std::string::npos || second == std::string::npos ||
      text.find(',', second + 1) != std::string::npos) {
    throw std::invalid_argument("--cg-offset-m needs DX,DY,DZ");
  }
  return {FiniteNumber(kFlag, text.substr(0, first)),
          FiniteNumber(kFlag, text.substr(first + 1, second - first - 1)),
          FiniteNumber(kFlag, text.substr(second + 1))};
}

std::string Shortest(double value) {
  std::array<char, 32> text{};
  const auto result =
      std::to_chars(text.data(), text.data() + text.size(), value);
  return {text.data(), result.ptr};
}

double DurationSeconds(const std::string& text) {
  const double value = FiniteNumber("--duration-s", text);
  if (value < 0.0 || std::signbit(value)) {
    throw std::invalid_argument("--duration-s must be finite and nonnegative");
  }
  return value;
}

// Reads `--schedule-start-file` atomically written by a harness (rename).
// Returns nullopt while the file does not exist yet (ENOENT); throws on any
// other open/read error (e.g. EACCES, EISDIR) or oversized/malformed content
// instead of hanging or allocating without bound.
std::optional<int64_t> ReadScheduleStartFile(const std::string& path) {
  int fd = -1;
  do {
    fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) {
    const int err = errno;
    if (err == ENOENT) return std::nullopt;
    throw std::runtime_error(path + ": " + std::strerror(err));
  }
  // A valid schedule start is at most 18 decimal digits and one newline
  // (ParseScheduleStart); reading up to 32 bytes detects oversized input
  // without unbounded memory growth.
  std::array<char, 32> buf{};
  std::size_t total = 0;
  while (total < buf.size()) {
    const ssize_t got = ::read(fd, buf.data() + total, buf.size() - total);
    if (got > 0) {
      total += static_cast<std::size_t>(got);
      continue;
    }
    if (got == 0) break;
    const int err = errno;
    if (err == EINTR) continue;
    ::close(fd);
    if (err == EAGAIN || err == EWOULDBLOCK) {
      throw std::runtime_error(path + ": schedule start file is not readable");
    }
    throw std::runtime_error(path + ": " + std::strerror(err));
  }
  ::close(fd);
  try {
    return talos::simulation::ParseScheduleStart(
        std::string{buf.data(), total});
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(path + ": " + e.what());
  }
}

bool AllAsciiDigits(const std::string& text) {
  return !text.empty() && std::all_of(text.begin(), text.end(), [](char c) {
    return c >= '0' && c <= '9';
  });
}

uint16_t Port(std::string_view flag, const std::string& text) {
  const auto refuse = [&] {
    return std::invalid_argument(std::string{flag} +
                                 " must be between 1 and 65535: " + text);
  };
  if (!AllAsciiDigits(text)) {
    throw refuse();
  }
  std::size_t used = 0;
  int value = 0;
  try {
    value = std::stoi(text, &used);
  } catch (const std::out_of_range&) {
    throw refuse();
  }
  if (used != text.size() || value <= 0 || value > 65535) {
    throw refuse();
  }
  return static_cast<uint16_t>(value);
}

uint64_t SessionId(const std::string& text) {
  if (!AllAsciiDigits(text)) {
    throw std::invalid_argument("--session-id must be an unsigned integer");
  }
  std::size_t used = 0;
  uint64_t value = 0;
  try {
    value = std::stoull(text, &used);
  } catch (const std::out_of_range&) {
    throw std::invalid_argument("--session-id must be an unsigned integer");
  }
  if (used != text.size()) {
    throw std::invalid_argument("--session-id must be an unsigned integer");
  }
  return value;
}

// /sim/state and /sim/state/chassis under --physics, then the extension's own
// topics (Topics(), asked once per program), numbered after them. Refuses empty
// or overlong names, non-SENDER entries, a topic declared twice (the gateway's
// own included), and more sources than a registry row holds, which the row
// would otherwise drop.
talos::event::Manifest Manifest(bool physics,
                                const talos::event::Manifest& extension) {
  talos::event::Manifest manifest;
  if (physics) {
    manifest.push_back({
        .id = 0,
        .kind = talos::event::SourceKind::SENDER,
        .name = sim::topics::kState,
        .message_bytes = sizeof(geometry::OdometrySample),
        .alignment = alignof(geometry::OdometrySample),
        .schema = talos::schema::Of<geometry::OdometrySample>(),
    });
    manifest.push_back({
        .id = 1,
        .kind = talos::event::SourceKind::SENDER,
        .name = sim::topics::kChassis,
        .message_bytes = sizeof(sim::ChassisPose),
        .alignment = alignof(sim::ChassisPose),
        .schema = talos::schema::Of<sim::ChassisPose>(),
    });
  }
  if (manifest.size() + extension.size() >
      talos::introspect::kMaxSourcesPerNode) {
    throw std::invalid_argument(
        "sim_gateway: " + std::to_string(manifest.size() + extension.size()) +
        " topics, more than the " +
        std::to_string(talos::introspect::kMaxSourcesPerNode) +
        " a registry row holds");
  }
  for (const auto& topic : extension) {
    if (topic.name.empty()) {
      throw std::invalid_argument(
          "sim_gateway: extension topic name must not be empty");
    }
    if (topic.name.size() > talos::event::MAX_SOURCE_NAME) {
      throw std::invalid_argument(
          "sim_gateway: extension topic " + topic.name +
          " exceeds maximum name length " +
          std::to_string(talos::event::MAX_SOURCE_NAME));
    }
    if (topic.kind != talos::event::SourceKind::SENDER) {
      throw std::invalid_argument("sim_gateway: extension topic " + topic.name +
                                  " must have kind SENDER");
    }
    for (const auto& earlier : manifest) {
      if (earlier.name == topic.name) {
        throw std::invalid_argument("sim_gateway: topic " + topic.name +
                                    " is declared twice");
      }
    }
    manifest.push_back(topic);
    manifest.back().id = static_cast<uint16_t>(manifest.size() - 1);
  }
  return manifest;
}

// The ring of each extension topic (GatewayExtension::TopicSlots), MAX_SLOTS
// for 0; refuses one RTMS cannot open.
std::vector<uint32_t> ExtensionSlots(
    const talos::simulation::GatewayExtension* extension,
    const talos::event::Manifest& topics) {
  if (extension == nullptr) return {};
  std::vector<uint32_t> slots;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    const uint32_t ring = extension->TopicSlots(i);
    if (ring != 0 &&
        (ring < 2 || ring > MAX_SLOTS || !std::has_single_bit(ring))) {
      throw std::invalid_argument(
          "sim_gateway: topic " + topics[i].name + " declares a ring of " +
          std::to_string(ring) + " slots; RTMS needs a power of two in [2, " +
          std::to_string(MAX_SLOTS) + "]");
    }
    slots.push_back(ring == 0 ? static_cast<uint32_t>(MAX_SLOTS) : ring);
  }
  return slots;
}

// Use the same manifest for the launcher probe and the live registration;
// the extension's topics, last in it, on their own rings.
int Describe(std::string_view target, const talos::event::Manifest& manifest,
             const std::vector<uint32_t>& extension_slots) {
  talos::introspect::Description description =
      talos::introspect::DescribeManifest(kNodeName, std::string{target},
                                          manifest, MAX_SLOTS);
  const std::size_t first = description.sources.size() - extension_slots.size();
  for (std::size_t i = 0; i < extension_slots.size(); ++i) {
    description.sources[first + i].slots = extension_slots[i];
  }
  std::cout << talos::introspect::DescribeToJson(description) << std::flush;
  return std::cout ? 0 : 1;
}

void PrintSummary(uint64_t active_ticks,
                  const talos::hardware::State& snapshot) {
  const double first_wheel_rot =
      snapshot.motor_count > 0 ? snapshot.motors[0].position_rot : 0.0;
  const double first_wheel_rps =
      snapshot.motor_count > 0 ? snapshot.motors[0].velocity_rps : 0.0;
  std::printf(
      "sim_gateway: active_ticks=%llu first_wheel_rotations=%.6f "
      "first_wheel_rps=%.6f command_active=%d\n",
      static_cast<unsigned long long>(active_ticks), first_wheel_rot,
      first_wheel_rps, (snapshot.flags & talos::hardware::kCommandActive) != 0);
  // Flush before any extension writes its own summary (e.g. to std::cout).
  std::fflush(stdout);
}

// The analytic physics backend's clock (PhysicsSimBackend::plant_time()):
// what its models stepped and what a Read longer than its cap dropped. An
// extension with a plant reports the plant's clock itself.
void ReportPhysicsClock(
    std::FILE* out, const char* prefix,
    const talos::hardware::sim::PhysicsSimBackend& backend) {
  std::array<char, 96> clock{};
  talos::simulation::FormatPlantClock(clock, backend.plant_time());
  std::fprintf(out, "%s%s\n", prefix, clock.data());
  std::fflush(out);
}

// Ensures backend outputs are neutralised and the UDP socket is closed on any
// exit path from the live run, including when a hook or poller throws.
struct CleanupGuard {
  talos::hardware::Backend* backend{nullptr};
  talos::hardware::Endpoint* endpoint{nullptr};

  void Release() noexcept {
    if (backend != nullptr) {
      backend->Neutral();
      backend = nullptr;
    }
    if (endpoint != nullptr) {
      endpoint->Close();
      endpoint = nullptr;
    }
  }

  ~CleanupGuard() { Release(); }
};

// The program's body stays outside talos:: so its unqualified namespaces
// resolve at global scope (geometry:: is the FlatBuffers message namespace,
// not talos::geometry).
int Run(int argc, char** argv,
        const talos::simulation::GatewayProgramInfo& program,
        talos::simulation::GatewayExtension* extension) {
  try {
    bool describe = false;
    bool saw_sim = false;
    // An extension configures the physics backend, so it implies --physics.
    bool physics = program.physics_only || extension != nullptr;
    double duration_s = 0;
    std::vector<ds::SchedulePhase> phases;
    std::vector<ds::JoystickEvent> joysticks;
    std::vector<talos::simulation::FaultEvent> faults;
    ds::Alliance alliance = ds::Alliance::kBlue;
    bool physics_options = false;
    uint64_t session_id = 0;
    // Where a harness writes the node-clock time the schedules count from;
    // unset, they count from the loop's start.
    std::optional<std::string> schedule_start_file;
    talos::hardware::sim::PhysicsOptions options;
    talos::hardware::sim::PlantPerturbations perturbations;
    std::optional<std::string> sim_scene_out;
    // --start-pose's pose; unset, the config's or the default applies.
    std::optional<talos::config::SimulationStartPose> start_pose_flag;
    const char* config_path = nullptr;
    // 0 until a flag sets one; unset, the config's port applies.
    uint16_t port_flag = 0;
    uint16_t remote_port_flag = 0;
    if (argc < 0 || (argc > 1 && argv == nullptr)) {
      throw std::invalid_argument(kUsage);
    }
    const auto require_value = [&](int& index, const char* flag) {
      if (index + 1 >= argc || argv[index + 1] == nullptr) {
        throw std::invalid_argument(std::string{flag} + " needs a value\n" +
                                    kUsage);
      }
      const std::string value{argv[++index]};
      if (value.empty()) {
        throw std::invalid_argument(std::string{flag} + " must not be empty");
      }
      return value;
    };
    // The schedule parsers are shared with tests and harnesses and do not know
    // the flag; a refusal names it here.
    const auto parse_schedule = [&](int& index, const char* flag,
                                    const auto& parse) {
      const std::string value = require_value(index, flag);
      try {
        return parse(value);
      } catch (const std::invalid_argument& e) {
        throw std::invalid_argument(std::string{flag} + ": " + e.what());
      }
    };
    for (int i = 1; i < argc; ++i) {
      if (argv[i] == nullptr) {
        throw std::invalid_argument(kUsage);
      }
      const std::string arg{argv[i]};
      if (arg == "--describe") {
        describe = true;
        continue;
      }
      if (arg == "--sim") {
        saw_sim = true;
        continue;
      }
      if (arg == "--physics") {
        physics = true;
      } else if (arg == "--start-pose") {
        physics_options = true;
        start_pose_flag = StartPose(require_value(i, "--start-pose"));
      } else if (arg == "--wheel-radius-error") {
        physics_options = true;
        options.wheel_radius_error_frac = FiniteNumber(
            "--wheel-radius-error", require_value(i, "--wheel-radius-error"));
        if (options.wheel_radius_error_frac <= -0.5 ||
            options.wheel_radius_error_frac >= 0.5) {
          throw std::invalid_argument(
              "--wheel-radius-error must be > -0.5 and < 0.5");
        }
      } else if (arg == "--wheel-slip-gain") {
        physics_options = true;
        options.wheel_slip_gain = FiniteNumber(
            "--wheel-slip-gain", require_value(i, "--wheel-slip-gain"));
        if (options.wheel_slip_gain < 0.0) {
          throw std::invalid_argument("--wheel-slip-gain must be nonnegative");
        }
      } else if (arg == "--gyro-drift-radps") {
        physics_options = true;
        options.gyro_drift_radps = FiniteNumber(
            "--gyro-drift-radps", require_value(i, "--gyro-drift-radps"));
      } else if (arg == "--friction-scale") {
        physics_options = true;
        perturbations.friction_scale = PositiveScale(
            "--friction-scale", require_value(i, "--friction-scale"));
      } else if (arg == "--mass-scale") {
        physics_options = true;
        perturbations.mass_scale =
            PositiveScale("--mass-scale", require_value(i, "--mass-scale"));
      } else if (arg == "--cg-offset-m") {
        physics_options = true;
        const auto cg = CgOffset(require_value(i, "--cg-offset-m"));
        perturbations.cg_offset_x_m = cg[0];
        perturbations.cg_offset_y_m = cg[1];
        perturbations.cg_offset_z_m = cg[2];
      } else if (arg == "--wheel-radius-scale") {
        physics_options = true;
        perturbations.wheel_radius_scale = PositiveScale(
            "--wheel-radius-scale", require_value(i, "--wheel-radius-scale"));
      } else if (arg == "--battery-voltage-offset-v") {
        physics_options = true;
        perturbations.battery_voltage_offset_v =
            FiniteNumber("--battery-voltage-offset-v",
                         require_value(i, "--battery-voltage-offset-v"));
      } else if (arg == "--battery-resistance-scale") {
        physics_options = true;
        perturbations.battery_resistance_scale =
            PositiveScale("--battery-resistance-scale",
                          require_value(i, "--battery-resistance-scale"));
      } else if (arg == "--sim-scene-out") {
        sim_scene_out = require_value(i, "--sim-scene-out");
      } else if (arg == "--session-id") {
        session_id = SessionId(require_value(i, "--session-id"));
      } else if (arg == "--schedule-start-file") {
        schedule_start_file = require_value(i, "--schedule-start-file");
      } else if (arg == "--port") {
        port_flag = Port("--port", require_value(i, "--port"));
      } else if (arg == "--remote-port") {
        remote_port_flag =
            Port("--remote-port", require_value(i, "--remote-port"));
      } else if (arg == "--duration-s") {
        duration_s = DurationSeconds(require_value(i, "--duration-s"));
      } else if (arg == "--mode-schedule") {
        phases = parse_schedule(i, "--mode-schedule", ds::ParseModeSchedule);
      } else if (arg == "--joystick-schedule") {
        joysticks =
            parse_schedule(i, "--joystick-schedule", ds::ParseJoystickSchedule);
      } else if (arg == "--fault-schedule") {
        physics_options = true;
        faults = parse_schedule(i, "--fault-schedule",
                                talos::simulation::ParseFaults);
      } else if (arg == "--alliance") {
        const std::string value = require_value(i, "--alliance");
        if (value == "blue") {
          alliance = ds::Alliance::kBlue;
        } else if (value == "red") {
          alliance = ds::Alliance::kRed;
        } else {
          throw std::invalid_argument("--alliance must be blue or red: " +
                                      value);
        }
      } else if (arg == "--config") {
        require_value(i, "--config");
        config_path = argv[i];
      } else {
        throw std::invalid_argument("unknown argument " + arg + "\n" + kUsage);
      }
    }
    if (saw_sim && !describe) {
      throw std::invalid_argument(kUsage);
    }
    if (physics_options && !physics) {
      throw std::invalid_argument(
          std::string{"physics options require --physics\n"} + kUsage);
    }
    if (port_flag != 0 && remote_port_flag != 0 &&
        port_flag == remote_port_flag) {
      throw std::invalid_argument(
          "simulator --port and --remote-port must differ");
    }
    // The extension's topics, asked once: the probe and the live row must
    // declare the same endpoints.
    const talos::event::Manifest extension_topics =
        extension != nullptr ? extension->Topics() : talos::event::Manifest{};
    const talos::event::Manifest manifest = Manifest(physics, extension_topics);
    const std::vector<uint32_t> extension_slots =
        extension != nullptr ? ExtensionSlots(extension, extension_topics)
                             : std::vector<uint32_t>{};
    if (describe) return Describe(program.target, manifest, extension_slots);
    if (config_path == nullptr) {
      throw std::invalid_argument(
          "sim_gateway needs --config PATH: an unconfigured gateway stamps "
          "config_id 0, which every mechanism's AcceptState gate rejects, so "
          "nothing downstream would ever move");
    }
    talos::process::InstallStopHandlers();
    talos::simulation::GatewayPorts ports{};
    talos::hardware::Config hw_config;
    std::vector<talos::hardware::sim::HomeSwitch> home_switches;
    std::vector<talos::hardware::sim::SwerveModuleSpec> swerve_modules;
    std::vector<talos::hardware::sim::HardStop> hard_stops;
    std::optional<talos::hardware::sim::BatteryModel> battery_model;
    std::optional<talos::hardware::sim::NoiseModel> noise_model;
    std::optional<talos::hardware::sim::ChassisDynamics> chassis_dynamics;
    std::vector<talos::hardware::sim::MechanismSpec> mechanisms;
    const auto robot_config = talos::config::ParseRobotConfig(config_path);
    std::string_view start_pose_source;
    if (extension == nullptr && robot_config.simulation.mujoco) {
      std::fprintf(stderr,
                   "sim_gateway: ignoring [simulation.mujoco]; "
                   "//talOS/simulation/mujoco:sim_gateway simulates it\n");
    }
    {
      ports = talos::simulation::ResolveGatewayPorts(robot_config, port_flag,
                                                     remote_port_flag);
      options.wheel_radius_m = robot_config.simulation.wheel_radius_m *
                               perturbations.wheel_radius_scale;
      start_pose_source = talos::simulation::ApplyStartPose(
          robot_config, start_pose_flag, options);
      hw_config = robot_config.hardware;
      hw_config.commissioned = true;
      home_switches.reserve(hw_config.digital_inputs.size());
      for (const auto& input : hw_config.digital_inputs) {
        const auto& sim = input.sim_home_switch;
        if (sim.motor.empty()) continue;
        home_switches.push_back({.input = input.name.str(),
                                 .motor = sim.motor,
                                 .closed_at_rot = sim.closed_at_rot,
                                 .closed_above = sim.closed_above,
                                 .closed_reads = sim.closed_reads});
      }
      swerve_modules.reserve(robot_config.simulation.swerve_modules.size());
      for (const auto& m : robot_config.simulation.swerve_modules) {
        swerve_modules.push_back(
            {.drive = m.drive, .steer = m.steer, .x_m = m.x_m, .y_m = m.y_m});
      }
      hard_stops.reserve(robot_config.simulation.hard_stops.size());
      for (const auto& stop : robot_config.simulation.hard_stops) {
        hard_stops.push_back({.motor = stop.motor,
                              .min_rot = stop.min_rot,
                              .max_rot = stop.max_rot});
      }
      if (robot_config.simulation.battery) {
        const auto& b = *robot_config.simulation.battery;
        battery_model = talos::hardware::sim::BatteryModel{
            .nominal_voltage_v = b.nominal_voltage_v,
            .internal_resistance_ohm = b.internal_resistance_ohm,
            .base_current_a = b.base_current_a,
            .brownout_voltage_v = b.brownout_voltage_v,
            .brownout_disables_outputs = b.brownout_disables_outputs,
            .brownout_recovery_voltage_v = b.brownout_recovery_voltage_v,
        };
      }
      if (perturbations.battery_voltage_offset_v != 0.0 ||
          perturbations.battery_resistance_scale != 1.0) {
        if (!battery_model) {
          battery_model.emplace();
        }
        battery_model->nominal_voltage_v =
            std::clamp(battery_model->nominal_voltage_v +
                           perturbations.battery_voltage_offset_v,
                       0.0, 16.0);
        battery_model->internal_resistance_ohm *=
            perturbations.battery_resistance_scale;
      }
      if (robot_config.simulation.noise) {
        const auto& n = *robot_config.simulation.noise;
        noise_model = talos::hardware::sim::NoiseModel{
            .seed = n.seed,
            .can_status_jitter_us = n.can_status_jitter_us,
            .gyro_rate_noise_radps = n.gyro_rate_noise_radps,
            .gyro_bias_walk_radps_per_sqrt_s =
                n.gyro_bias_walk_radps_per_sqrt_s,
            .encoder_position_noise_rot = n.encoder_position_noise_rot,
            .encoder_velocity_noise_rps = n.encoder_velocity_noise_rps,
        };
      }
      if (robot_config.simulation.chassis) {
        const auto& c = *robot_config.simulation.chassis;
        chassis_dynamics = talos::hardware::sim::ChassisDynamics{
            .mass_kg = c.mass_kg,
            .moment_of_inertia_kg_m2 = c.moment_of_inertia_kg_m2.value_or(0.0),
            .traction_coefficient = c.traction_coefficient.value_or(0.0),
            .cg_height_m = c.cg_height_m,
        };
      }
      mechanisms.reserve(robot_config.simulation.mechanisms.size());
      for (const auto& mech : robot_config.simulation.mechanisms) {
        mechanisms.push_back({
            .motor = mech.motor,
            .inertia_kg_m2 = mech.inertia_kg_m2,
            .load = mech.load == talos::config::SimulationLoadKind::kFlywheel
                        ? talos::hardware::sim::LoadKind::kFlywheel
                        : talos::hardware::sim::LoadKind::kRoller,
            .viscous_damping_nm_per_radps = mech.viscous_damping_nm_per_radps,
            .static_friction_nm = mech.static_friction_nm,
        });
      }
    }
    talos::hardware::SimBackend ideal;
    talos::hardware::sim::PhysicsSimBackend physics_backend{options};
    talos::hardware::Backend& backend =
        physics ? static_cast<talos::hardware::Backend&>(physics_backend)
                : static_cast<talos::hardware::Backend&>(ideal);
    const std::string backend_name =
        physics ? std::string{program.backend_name} : std::string{"ideal"};
    // An extension's plant reports its own clock (GatewayExtension::Finish).
    const bool analytic_physics = physics && extension == nullptr;
    if (physics) {
      // Shortest round-trip text, so the line repeats the pose exactly.
      const std::string pose = Shortest(options.start_x_m) + "," +
                               Shortest(options.start_y_m) + "," +
                               Shortest(options.start_yaw_rad);
      // A MuJoCo world with sleeping on says so (nothing is added when off).
      const bool sleeping = extension != nullptr &&
                            robot_config.simulation.mujoco &&
                            robot_config.simulation.mujoco->sleeping;
      std::fprintf(stderr, "sim_gateway: backend=%s start_pose=%s (%.*s)%s\n",
                   backend_name.c_str(), pose.c_str(),
                   static_cast<int>(start_pose_source.size()),
                   start_pose_source.data(), sleeping ? " sleeping=on" : "");
    } else {
      std::fprintf(stderr, "sim_gateway: backend=%s\n", backend_name.c_str());
    }
    std::random_device random;
    // One boot id for the State and the Driver Station packets alike.
    const uint64_t boot_id = (uint64_t{random()} << 32) | random() | 1;
    talos::hardware::Gateway gateway{backend, boot_id};
    // No revision: it builds with the main processor's nodes, from the same
    // Bazel checkout, so it names only the program.
    gateway.SetBuild({.revision = 0,
                      .program = talos::hardware::GatewayProgram::kSimGateway,
                      .dirty = false});
    // Configure from the robot manifest before the loop: an unconfigured
    // gateway stamps config_id 0 and no configured flag, which every
    // mechanism's AcceptState/GatewayReady gates reject, so nothing
    // downstream would ever move. Commissioned is forced the way the
    // Driver Station enable already is below: this fake stands in for
    // commissioned hardware, and a simulator that coasts every demand to
    // zero for lack of a commissioning bit would conceal the control it is
    // meant to exercise.
    //
    // The wire carries no motor type, home switches ([digital_inputs.*]
    // sim_motor) or [simulation] swerve geometry, hard stops, battery,
    // chassis, or mechanism inertia: configured before Reconfigure, they apply
    // on the first State and survive any config the bridge pushes later.
    if (physics) {
      physics_backend.SetLocalMotorTypes(hw_config);
      physics_backend.SetHomeSwitches(std::move(home_switches));
      physics_backend.SetHardStops(std::move(hard_stops));
      if (!swerve_modules.empty()) {
        physics_backend.SetSwerveModules(std::move(swerve_modules));
      }
      if (battery_model) {
        physics_backend.SetBatteryModel(*battery_model);
      }
      if (noise_model) {
        physics_backend.SetNoiseModel(*noise_model);
      }
      if (chassis_dynamics) {
        physics_backend.SetChassisDynamics(*chassis_dynamics);
      }
      if (!mechanisms.empty()) {
        physics_backend.SetMechanisms(std::move(mechanisms));
      }
    }
    if (extension != nullptr) {
      extension->SetPerturbations(perturbations);
      if (sim_scene_out) {
        extension->SetSimSceneOut(*sim_scene_out);
      }
      extension->Configure(robot_config, options, physics_backend);
    }
    if (!gateway.Reconfigure(hw_config)) {
      const std::optional<talos::hardware::ConfigError>& error =
          gateway.config_error();
      throw std::runtime_error(
          "sim_gateway: Reconfigure failed for the robot config" +
          (error ? ": " + talos::hardware::FormatConfigError(*error)
                 : std::string()));
    }
    talos::simulation::ResolveFaults(faults, hw_config);
    if (talos::process::stop_requested.load()) {
      backend.Neutral();
      PrintSummary(0, gateway.snapshot());
      if (analytic_physics) {
        ReportPhysicsClock(stdout, "sim_gateway: ", physics_backend);
      }
      if (extension != nullptr) extension->Finish();
      std::fflush(stdout);
      return 0;
    }
    talos::hardware::Endpoint endpoint{gateway};
    if (const auto open_status =
            endpoint.Open("127.0.0.1", ports.listen, "127.0.0.1", ports.send);
        open_status != talos::protocol::UdpStatus::kOk) {
      const int err = errno;
      const char* detail =
          (open_status == talos::protocol::UdpStatus::kSocketError && err != 0)
              ? std::strerror(err)
              : talos::protocol::UdpStatusName(open_status);
      throw std::runtime_error("cannot open simulation socket (listen=" +
                               std::to_string(ports.listen) + ", send=" +
                               std::to_string(ports.send) + "): " + detail);
    }
    CleanupGuard cleanup{&backend, &endpoint};
    std::optional<ipc::Publisher<geometry::OdometrySample>> truth_publisher;
    std::optional<ipc::Publisher<sim::ChassisPose>> pose_publisher;
    if (physics) {
      truth_publisher.emplace(sim::topics::kState);
      pose_publisher.emplace(sim::topics::kChassis);
    }
    std::optional<talos::introspect::NodeRegistration> registration;
    try {
      registration.emplace(talos::introspect::NodeRegistration::Identity{
          .name = kNodeName,
          .target = std::string{program.target},
          .session_id = session_id,
          .flags = talos::introspect::kFlagSimulation,
      });
      registration->publish(manifest);
    } catch (const std::exception& e) {
      registration.reset();
      std::fprintf(stderr, "sim_gateway: node registry unavailable: %s\n",
                   e.what());
    }
    // The gateway stands in for the RoboRIO, whose loop never waits behind the
    // main processor's nodes, so it takes the bridge's tier whenever the node
    // loops take theirs (TALOS_REALTIME=1 under --sim): left at timeshare, a
    // host stall that the time-constraint nodes ride out would stop every
    // State and expire their targets. Called last, from the only thread.
    talos::process::RealtimeOutcome realtime{
        .tier = talos::process::LoopTier::kBridge};
    if (talos::process::RealtimeRequested(/*simulation=*/true)) {
      realtime = talos::process::ConfigureRealtime(
          {.period = std::chrono::microseconds{gateway.config().period_us},
           .tier = realtime.tier});
    }
    if (registration) registration->set_realtime(realtime);
    // One node clock (Poller::now(): CLOCK_MONOTONIC on Linux,
    // CLOCK_MONOTONIC_RAW on macOS) drives schedules, State/DS stamps,
    // /sim/state truth, and loop wakeups so macOS sleep never skews them apart.
    talos::event::Poller poller;
    const int stop_fd = talos::process::StopFd();
    if (stop_fd >= 0) {
      poller.add_fd(stop_fd);
    }
    auto next = talos::event::Poller::now();
    // The mode, joystick and fault schedules and --duration-s count from one
    // node-clock time zero, so a harness that chose it times its own actions
    // from the same instant. Until it is known and reached, the gateway holds
    // the schedules' time-zero state.
    std::optional<int64_t> start_ns;
    if (!schedule_start_file) start_ns = next.nanos();
    std::size_t phase = 0;
    std::size_t joystick_event = 0;
    // The Driver Station generations and packet cadence (sampler.h).
    ds::Sampler ds_sampler;
    ds::DriverStationData ds_packet;
    ds::DriverStationData driver_station;
    driver_station.fms.alliance = alliance;
    driver_station.boot_id = boot_id;
    std::array<uint8_t, talos::protocol::kMaxPayloadSize> ds_buffer{};
    uint64_t active_ticks = 0;
    bool socket_open = true;
    uint64_t next_reopen_us = 0;
    bool reopen_error_logged = false;
    constexpr uint64_t kSocketReopenPeriodUs = 100'000;
    uint64_t ticks = 0;
    uint64_t reported_dropped_us = 0;
    uint64_t dropped_logged_us = 0;
    bool dropped_logged = false;
    constexpr uint64_t kDroppedReportPeriodUs = 1'000'000;
    uint64_t truth_samples = 0;
    uint64_t truth_dropped = 0;
    uint64_t truth_sequence = 0;
    int64_t last_truth_ns = 0;
    uint64_t pose_samples = 0;
    uint64_t pose_dropped = 0;
    uint64_t pose_sequence = 0;
    int64_t last_pose_ns = 0;
    // What the extension stamps into the Driver Station packets (FmsStamp),
    // kept across ticks; and its topics' counts, sized once.
    talos::simulation::FmsStamp fms_stamp;
    std::vector<talos::simulation::TopicCount> topic_counts(
        extension_topics.size());
    const std::size_t first_extension_source =
        manifest.size() - extension_topics.size();
    while (!talos::process::stop_requested.load()) {
      const auto tick_time = talos::event::Poller::now();
      if (!start_ns && schedule_start_file) {
        if (const auto parsed = ReadScheduleStartFile(*schedule_start_file)) {
          start_ns = parsed;
          const int64_t late_ns = tick_time.nanos() - *start_ns;
          if (late_ns > 0) {
            std::fprintf(stderr,
                         "sim_gateway: schedule start is %.1f ms in the past\n",
                         static_cast<double>(late_ns) / 1e6);
            talos::simulation::SkipPastFaults(
                faults, static_cast<double>(late_ns) / 1e9);
          }
        }
      }
      const int64_t since_ns =
          start_ns ? std::max<int64_t>(0, tick_time.nanos() - *start_ns) : 0;
      const auto elapsed = std::chrono::floor<std::chrono::microseconds>(
          std::chrono::nanoseconds{since_ns});
      const double elapsed_s = std::chrono::duration<double>(elapsed).count();
      if (duration_s > 0 && elapsed_s >= duration_s) break;
      while (phase + 1 < phases.size() && elapsed >= phases[phase].end) {
        ++phase;
      }
      while (joystick_event < joysticks.size() &&
             elapsed >= joysticks[joystick_event].start) {
        driver_station.joysticks[0] = joysticks[joystick_event++].joystick;
      }
      endpoint.SetSendEnabled(
          !talos::simulation::ApplyFaults(faults, elapsed_s, physics_backend));
      const uint64_t now =
          static_cast<uint64_t>(std::max<int64_t>(0, tick_time.nanos()) / 1000);
      driver_station.sample_time_us = now;
      driver_station.fms.flags = ds::ShownFlags(
          phases.empty() ? ds::kDsAttached | ds::kEnabled | ds::kTeleop
                         : phases[phase].flags);
      // Every tick, socket open or not, so a new mode's generation starts on
      // the tick that first sees it.
      ds_sampler.Observe(driver_station.fms.flags, now);
      if (extension != nullptr) {
        std::optional<uint64_t> schedule_us;
        if (start_ns && tick_time.nanos() >= *start_ns) {
          schedule_us = static_cast<uint64_t>(elapsed.count());
        }
        extension->BeforeTick({.now_us = now,
                               .schedule_us = schedule_us,
                               .driver_station = &driver_station});
      }
      if (!socket_open && now >= next_reopen_us) {
        const auto reopen_status = endpoint.Reopen();
        if (reopen_status == talos::protocol::UdpStatus::kOk) {
          socket_open = true;
          reopen_error_logged = false;
          std::fprintf(stderr, "sim_gateway: reopened simulation UDP socket\n");
        } else {
          if (!reopen_error_logged) {
            const int err = errno;
            const char* detail =
                (reopen_status == talos::protocol::UdpStatus::kSocketError &&
                 err != 0)
                    ? std::strerror(err)
                    : talos::protocol::UdpStatusName(reopen_status);
            std::fprintf(stderr,
                         "sim_gateway: simulation UDP socket reopen failed "
                         "(%s); retrying\n",
                         detail);
            reopen_error_logged = true;
          }
          next_reopen_us = now + kSocketReopenPeriodUs;
        }
      }
      if (socket_open) {
        const auto tick_status =
            endpoint.Tick(now, ds::GatewayEnabled(driver_station.fms.flags));
        const bool tick_broken =
            endpoint.receive_needs_reopen() ||
            (tick_status == talos::protocol::UdpStatus::kSocketError &&
             talos::protocol::SendErrorNeedsNewSocket(
                 endpoint.udp_stats().last_send_error));
        if (tick_broken) {
          const int err = endpoint.receive_needs_reopen()
                              ? endpoint.last_receive_error()
                              : endpoint.udp_stats().last_send_error;
          std::fprintf(stderr,
                       "sim_gateway: simulation UDP socket broken (%s); "
                       "reopening\n",
                       std::strerror(err));
          endpoint.Close();
          socket_open = false;
          next_reopen_us = now;
        }
      } else {
        // REQ-RT-22: a tick with no socket open ticks the gateway disabled and
        // sends nothing.
        gateway.Tick(now, false);
      }
      // After the tick's plant steps, so a packet sent on this tick carries
      // the extension's stamp as of this tick.
      if (extension != nullptr) {
        extension->Stamp(fms_stamp);
        driver_station.fms.match_time_s = std::isfinite(fms_stamp.match_time_s)
                                              ? fms_stamp.match_time_s
                                              : 0.0F;
        static_assert(
            std::tuple_size_v<decltype(fms_stamp.game_specific_message)> ==
            ds::kMaxGameMessageLength);
        std::copy(fms_stamp.game_specific_message.begin(),
                  fms_stamp.game_specific_message.end() - 1,
                  std::begin(driver_station.fms.game_specific_message));
        std::end(driver_station.fms.game_specific_message)[-1] = '\0';
      }
      if (truth_publisher) {
        // The instant the pose describes: the sample time of this tick's
        // State, less the plant's lag behind it (the age its motion samples
        // carry; 0 without a plant), not a clock read after the tick's work.
        const uint64_t state_us = gateway.snapshot().sample_time_us;
        const uint64_t lag_us = static_cast<uint64_t>(
            std::max<int32_t>(physics_backend.plant_time().lag_us, 0));
        const uint64_t truth_ns =
            (state_us - std::min(state_us, lag_us)) * 1000;
        const auto& truth = physics_backend.truth();
        const auto status = truth_publisher->write(geometry::OdometrySample{
            truth_ns, geometry::Pose2d{truth.x_m, truth.y_m, truth.yaw_rad},
            geometry::Twist2d{truth.vx_mps, truth.vy_mps, truth.omega_radps}});
        if (status == WriteResult::SUCCESS) {
          ++truth_samples;
          truth_sequence = status.sequence;
          last_truth_ns = static_cast<int64_t>(truth_ns);
        } else {
          ++truth_dropped;
        }
        if (pose_publisher) {
          const auto pose_status = pose_publisher->write(sim::ChassisPose{
              truth_ns, truth.x_m, truth.y_m, truth.z_m, truth.roll_rad,
              truth.pitch_rad, truth.yaw_rad, truth.vx_mps, truth.vy_mps,
              truth.vz_mps, truth.wx_radps, truth.wy_radps, truth.wz_radps});
          if (pose_status == WriteResult::SUCCESS) {
            ++pose_samples;
            pose_sequence = pose_status.sequence;
            last_pose_ns = static_cast<int64_t>(truth_ns);
          } else {
            ++pose_dropped;
          }
        }
      }
      // As the RoboRIO: a DS snapshot every 20 ms, independently of the
      // hardware/physics tick rate, and one at once on the tick that observes
      // a new mode (ds::Sampler). A packet that does not go out is reverted,
      // so a transient EAGAIN retries on the next tick instead of delaying a
      // mode transition by 20 ms.
      if (ds_sampler.Sample(driver_station, now, boot_id, socket_open,
                            ds_packet)) {
        const auto ds_size = ds::Encode(ds_packet, ds_buffer);
        const auto ds_status =
            ds_size > 0
                ? endpoint.SendFrame(talos::protocol::FrameType::kDriverStation,
                                     now, ds_buffer.data(), ds_size)
                : talos::protocol::UdpStatus::kOk;
        if (ds_size == 0 || ds_status != talos::protocol::UdpStatus::kOk) {
          ds_sampler.RevertSample();
        }
        if (ds_status == talos::protocol::UdpStatus::kSocketError &&
            talos::protocol::SendErrorNeedsNewSocket(
                endpoint.udp_stats().last_send_error)) {
          std::fprintf(stderr,
                       "sim_gateway: simulation UDP socket broken on DS send "
                       "(%s); reopening\n",
                       std::strerror(endpoint.udp_stats().last_send_error));
          endpoint.Close();
          socket_open = false;
          next_reopen_us = now;
        }
      }
      if (extension != nullptr) extension->AfterTick(now);
      // A tick longer than the analytic backend's cap (a host stall) drops
      // the time past it: say so, at most once a second of the node clock.
      if (analytic_physics &&
          physics_backend.plant_time().dropped_us > reported_dropped_us &&
          (!dropped_logged ||
           now - dropped_logged_us >= kDroppedReportPeriodUs)) {
        ReportPhysicsClock(stderr,
                           "sim_gateway: time dilation, the host ran slower "
                           "than real time: ",
                           physics_backend);
        reported_dropped_us = physics_backend.plant_time().dropped_us;
        dropped_logged_us = now;
        dropped_logged = true;
      }
      ++ticks;
      if (registration) {
        registration->begin_sample();
        registration->heartbeat();
        registration->set_dispatch_count(ticks);
        if (physics) {
          registration->set_source(0, truth_samples, truth_dropped,
                                   truth_sequence, last_truth_ns, 0, 0);
          registration->set_source(1, pose_samples, pose_dropped, pose_sequence,
                                   last_pose_ns, 0, 0);
        }
        if (!topic_counts.empty()) {
          std::fill(topic_counts.begin(), topic_counts.end(),
                    talos::simulation::TopicCount{});
          extension->Counts(topic_counts);
          for (std::size_t i = 0; i < topic_counts.size(); ++i) {
            const auto& count = topic_counts[i];
            registration->set_source(
                static_cast<uint32_t>(first_extension_source + i),
                count.samples, count.dropped, count.sequence, count.last_ns, 0,
                0);
          }
        }
        if (talos::memory::LateLockRefused()) {
          registration->note_realtime_refused(talos::process::kStepRingLock);
        }
        registration->end_sample();
      }
      active_ticks +=
          (gateway.snapshot().flags & talos::hardware::kCommandActive) != 0;
      const uint32_t tick_period_us =
          gateway.configured() && gateway.config().period_us > 0
              ? gateway.config().period_us
              : 5000U;
      const auto period =
          talos::event::Duration{std::chrono::microseconds{tick_period_us}};
      next = NextTickDeadline(next, talos::event::Poller::now(), period);
      while (!talos::process::stop_requested.load()) {
        if (poller.wait_until(next) ==
            talos::event::Poller::WakeReason::DEADLINE) {
          break;
        }
        if (stop_fd >= 0 && poller.reported_readable(stop_fd) &&
            talos::process::ConsumeStopWake()) {
          break;
        }
      }
    }
    cleanup.Release();
    PrintSummary(active_ticks, gateway.snapshot());
    if (analytic_physics) {
      ReportPhysicsClock(stdout, "sim_gateway: ", physics_backend);
    }
    if (extension != nullptr) extension->Finish();
    std::fflush(stdout);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
  return 0;
}

}  // namespace

namespace talos::simulation {

std::string_view ApplyStartPose(
    const config::RobotConfig& config,
    const std::optional<config::SimulationStartPose>& flag,
    hardware::sim::PhysicsOptions& options) {
  std::string_view source = "default";
  config::SimulationStartPose pose;
  if (flag) {
    pose = *flag;
    source = "--start-pose";
  } else if (config.simulation.start_pose) {
    pose = *config.simulation.start_pose;
    source = "config";
  }
  options.start_x_m = pose.x_m;
  options.start_y_m = pose.y_m;
  options.start_yaw_rad = pose.yaw_rad;
  return source;
}

int RunSimGateway(int argc, char** argv, const GatewayProgramInfo& program,
                  GatewayExtension* extension) {
  return Run(argc, argv, program, extension);
}

}  // namespace talos::simulation
