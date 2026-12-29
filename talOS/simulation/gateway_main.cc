#include "talOS/simulation/gateway_main.h"

#if defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <iterator>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "geometry/geometry_generated.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/sampler.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/endpoint.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"
#include "talOS/simulation/gamepad.h"
#include "talOS/simulation/gateway_internal.h"
#include "talOS/simulation/plant_clock.h"
#include "talOS/simulation/ports.h"
#include "talOS/simulation/schedules.h"
#include "talOS/simulation/virtual_ds.h"

namespace {

namespace ds = talos::driver_station;
namespace sim_internal = talos::simulation::internal;

// A valid schedule start is at most 18 decimal digits and one newline
// (ParseScheduleStart); reading up to 32 bytes detects oversized input without
// unbounded memory growth.
constexpr std::size_t kScheduleStartBufferBytes = 32;
constexpr std::size_t kPlantClockBufferBytes = 96;
constexpr unsigned kBootIdHighShiftBits = 32;
constexpr uint64_t kSocketReopenPeriodUs = 100'000;
constexpr uint64_t kDroppedReportPeriodUs = 1'000'000;
constexpr int64_t kNsPerUs = 1'000;
constexpr double kNsPerMs = 1e6;
constexpr double kNsPerS = 1e9;
constexpr uint32_t kDefaultTickPeriodUs = 5'000U;

static_assert(talos::simulation::NextTickDeadline(
                  talos::event::MonotonicTime::from_nanos(10'000'000),
                  talos::event::MonotonicTime::from_nanos(10'000'000),
                  talos::event::MonotonicTime::from_nanos(10'500'000),
                  std::chrono::milliseconds{5}) ==
              talos::event::MonotonicTime::from_nanos(15'000'000));
static_assert(talos::simulation::NextTickDeadline(
                  talos::event::MonotonicTime::from_nanos(10'000'000),
                  talos::event::MonotonicTime::from_nanos(10'000'000),
                  talos::event::MonotonicTime::from_nanos(16'000'000),
                  std::chrono::milliseconds{5}) ==
              talos::event::MonotonicTime::from_nanos(16'000'000));
static_assert(talos::simulation::NextTickDeadline(
                  talos::event::MonotonicTime::from_nanos(10'000'000),
                  talos::event::MonotonicTime::from_nanos(200'000'000),
                  talos::event::MonotonicTime::from_nanos(200'500'000),
                  std::chrono::milliseconds{5}) ==
              talos::event::MonotonicTime::from_nanos(205'000'000));

// Reads `--schedule-start-file` atomically written by a harness (rename).
// Returns nullopt while the file does not exist yet (ENOENT); throws on any
// other open/read error (e.g. EACCES, EISDIR) or oversized/malformed content
// instead of hanging or allocating without bound.
std::optional<int64_t> ReadScheduleStartFile(const std::string& path) {
  int fd = -1;
#if defined(_WIN32)
  fd = ::_open(path.c_str(), _O_RDONLY | _O_BINARY | _O_NOINHERIT);
#else
  do {
    fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  } while (fd < 0 && errno == EINTR);
#endif
  if (fd < 0) {
    const int err = errno;
    if (err == ENOENT) return std::nullopt;
    throw std::runtime_error(path + ": " + std::strerror(err));
  }
  std::array<char, kScheduleStartBufferBytes> buf{};
  std::size_t total = 0;
  while (total < buf.size()) {
#if defined(_WIN32)
    const int got = ::_read(fd, buf.data() + total,
                            static_cast<unsigned int>(buf.size() - total));
#else
    const ssize_t got = ::read(fd, buf.data() + total, buf.size() - total);
#endif
    if (got > 0) {
      total += static_cast<std::size_t>(got);
      continue;
    }
    if (got == 0) break;
    const int err = errno;
    if (err == EINTR) continue;
#if defined(_WIN32)
    ::_close(fd);
#else
    ::close(fd);
#endif
    if (err == EAGAIN || err == EWOULDBLOCK) {
      throw std::runtime_error(path + ": schedule start file is not readable");
    }
    throw std::runtime_error(path + ": " + std::strerror(err));
  }
#if defined(_WIN32)
  ::_close(fd);
#else
  ::close(fd);
#endif
  try {
    return talos::simulation::ParseScheduleStart(
        std::string{buf.data(), total});
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(path + ": " + e.what());
  }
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
  std::array<char, kPlantClockBufferBytes> clock{};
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
    sim_internal::GatewayArgs args =
        sim_internal::ParseGatewayArgs(argc, argv, program, extension);
    // The extension's topics, asked once: the probe and the live row must
    // declare the same endpoints.
    const talos::event::Manifest extension_topics =
        extension != nullptr ? extension->Topics() : talos::event::Manifest{};
    const talos::event::Manifest manifest =
        sim_internal::BuildGatewayManifest(args.physics, extension_topics);
    const std::vector<uint32_t> extension_slots =
        extension != nullptr
            ? sim_internal::ValidateExtensionSlots(extension, extension_topics)
            : std::vector<uint32_t>{};
    if (args.describe) {
      return sim_internal::DescribeGateway(program.target, manifest,
                                           extension_slots);
    }
    if (args.config_path == nullptr) {
      throw std::invalid_argument(
          "sim_gateway needs --config PATH: an unconfigured gateway stamps "
          "config_id 0, which every mechanism's AcceptState gate rejects, so "
          "nothing downstream would ever move");
    }
    talos::process::InstallStopHandlers();
    const auto robot_config = talos::config::ParseRobotConfig(args.config_path);
    if (extension == nullptr && robot_config.simulation.mujoco) {
      std::fprintf(stderr,
                   "sim_gateway: ignoring [simulation.mujoco]; "
                   "//talOS/simulation/mujoco:sim_gateway simulates it\n");
    }
    const talos::simulation::GatewayPorts ports =
        talos::simulation::ResolveGatewayPorts(robot_config, args.port_flag,
                                               args.remote_port_flag);
    if (args.sim_ds_port && *args.sim_ds_port != 0 &&
        (*args.sim_ds_port == ports.listen ||
         *args.sim_ds_port == ports.send)) {
      throw std::invalid_argument(
          "simulator --sim-ds-port must differ from controller ports");
    }
    args.options.wheel_radius_m = robot_config.simulation.wheel_radius_m *
                                  args.perturbations.wheel_radius_scale;
    const std::string_view start_pose_source =
        talos::simulation::ApplyStartPose(robot_config, args.start_pose_flag,
                                          args.options);
    talos::hardware::Config hw_config = robot_config.hardware;
    hw_config.commissioned = true;

    talos::hardware::SimBackend ideal;
    talos::hardware::sim::PhysicsSimBackend physics_backend{args.options};
    talos::hardware::Backend& backend =
        args.physics ? static_cast<talos::hardware::Backend&>(physics_backend)
                     : static_cast<talos::hardware::Backend&>(ideal);
    const std::string_view backend_name =
        args.physics ? program.backend_name : std::string_view{"ideal"};
    // An extension's plant reports its own clock (GatewayExtension::Finish).
    const bool analytic_physics = args.physics && extension == nullptr;
    // A MuJoCo world with sleeping on says so (nothing is added when off).
    const bool sleeping = extension != nullptr &&
                          robot_config.simulation.mujoco &&
                          robot_config.simulation.mujoco->sleeping;
    sim_internal::PrintBackendBanner(args.physics, backend_name, args.options,
                                     start_pose_source, sleeping);
    std::random_device random;
    // One boot id for the State and the Driver Station packets alike.
    const uint64_t boot_id =
        (uint64_t{random()} << kBootIdHighShiftBits) | random() | 1;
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
    if (args.physics) {
      sim_internal::ConfigurePhysicsBackend(
          robot_config, hw_config, args.perturbations, physics_backend);
    }
    if (extension != nullptr) {
      extension->SetPerturbations(args.perturbations);
      if (args.sim_scene_out) {
        extension->SetSimSceneOut(*args.sim_scene_out);
      }
      extension->Configure(robot_config, args.options, physics_backend);
    }
    if (!gateway.Reconfigure(hw_config)) {
      const std::optional<talos::hardware::ConfigError>& error =
          gateway.config_error();
      throw std::runtime_error(
          "sim_gateway: Reconfigure failed for the robot config" +
          (error ? ": " + talos::hardware::FormatConfigError(*error)
                 : std::string()));
    }
    talos::simulation::ResolveFaults(args.faults, hw_config);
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
    talos::simulation::GamepadReader gamepad{args.gamepad};
    talos::simulation::VirtualDsReceiver virtual_ds;
    if (args.sim_ds_port || args.sim_ds_port_file) {
      const uint16_t ds_port = args.sim_ds_port.value_or(0);
      const std::string_view port_file =
          args.sim_ds_port_file ? std::string_view{*args.sim_ds_port_file}
                                : std::string_view{};
      std::string vds_error;
      if (!virtual_ds.Open(ds_port, port_file, vds_error)) {
        throw std::runtime_error("cannot open virtual DS receiver: " +
                                 vds_error);
      }
    }
    std::optional<ipc::Publisher<geometry::OdometrySample>> truth_publisher;
    std::optional<ipc::Publisher<sim::ChassisPose>> pose_publisher;
    if (args.physics) {
      truth_publisher.emplace(sim::topics::kState);
      pose_publisher.emplace(sim::topics::kChassis);
    }
    std::optional<talos::introspect::NodeRegistration> registration;
    try {
      registration.emplace(talos::introspect::NodeRegistration::Identity{
          .name = sim_internal::kNodeName,
          .target = std::string{program.target},
          .session_id = args.session_id,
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
    if (!args.schedule_start_file) start_ns = next.nanos();
    std::size_t phase = 0;
    std::size_t joystick_event = 0;
    // The Driver Station generations and packet cadence (sampler.h).
    ds::Sampler ds_sampler;
    ds::DriverStationData ds_packet;
    ds::DriverStationData driver_station;
    ds::JoystickData scheduled_joystick0{};
    driver_station.fms.alliance = args.alliance;
    driver_station.boot_id = boot_id;
    std::array<uint8_t, talos::protocol::kMaxPayloadSize> ds_buffer{};
    uint64_t active_ticks = 0;
    bool socket_open = true;
    uint64_t next_reopen_us = 0;
    bool reopen_error_logged = false;
    uint64_t ticks = 0;
    uint64_t reported_dropped_us = 0;
    uint64_t dropped_logged_us = 0;
    bool dropped_logged = false;
    uint64_t truth_samples = 0;
    uint64_t truth_dropped = 0;
    uint64_t truth_sequence = 0;
    int64_t last_truth_ns = 0;
    uint64_t pose_samples = 0;
    uint64_t pose_dropped = 0;
    uint64_t pose_sequence = 0;
    int64_t last_pose_ns = 0;
    // Non-zero simulated FMS match identity when Virtual-DS is active so
    // Autonomous's once-per-match MatchKey latch starts non-empty and
    // increments cleanly on disabled sim pose resets (REQ-DEV-05, REQ-SAFE-35).
    uint16_t sim_match_number = 1;
    uint64_t last_ds_mode_since_us = 0;
    bool force_ds_send = false;
    // What the extension stamps into the Driver Station packets (FmsStamp),
    // kept across ticks; and its topics' counts, sized once.
    talos::simulation::FmsStamp fms_stamp;
    std::vector<talos::simulation::TopicCount> topic_counts(
        extension_topics.size());
    const std::size_t first_extension_source =
        manifest.size() - extension_topics.size();
    while (!talos::process::stop_requested.load()) {
      const auto tick_time = talos::event::Poller::now();
      if (!start_ns && args.schedule_start_file) {
        if (const auto parsed =
                ReadScheduleStartFile(*args.schedule_start_file)) {
          start_ns = parsed;
          const int64_t late_ns = tick_time.nanos() - *start_ns;
          if (late_ns > 0) {
            std::fprintf(stderr,
                         "sim_gateway: schedule start is %.1f ms in the past\n",
                         static_cast<double>(late_ns) / kNsPerMs);
            talos::simulation::SkipPastFaults(
                args.faults, static_cast<double>(late_ns) / kNsPerS);
          }
        }
      }
      const int64_t since_ns =
          start_ns ? std::max<int64_t>(0, tick_time.nanos() - *start_ns) : 0;
      const auto elapsed = std::chrono::floor<std::chrono::microseconds>(
          std::chrono::nanoseconds{since_ns});
      const double elapsed_s = std::chrono::duration<double>(elapsed).count();
      if (args.duration_s > 0 && elapsed_s >= args.duration_s) break;
      while (phase + 1 < args.phases.size() &&
             elapsed >= args.phases[phase].end) {
        ++phase;
      }
      while (joystick_event < args.joysticks.size() &&
             elapsed >= args.joysticks[joystick_event].start) {
        scheduled_joystick0 = args.joysticks[joystick_event++].joystick;
      }
      endpoint.SetSendEnabled(!talos::simulation::ApplyFaults(
          args.faults, elapsed_s, physics_backend));
      const uint64_t now = static_cast<uint64_t>(
          std::max<int64_t>(0, tick_time.nanos()) / kNsPerUs);
      driver_station.sample_time_us = now;
      driver_station.joysticks = {};
      driver_station.joysticks[0] = scheduled_joystick0;
      gamepad.Poll(now);
      const uint8_t gamepad_mask = gamepad.ApplyTo(driver_station.joysticks);
      const bool has_schedule = !args.phases.empty();
      // When Virtual-DS is open without an explicit --mode-schedule, boot
      // Disabled (and return to Disabled on Release) so nodes that seed state
      // while disabled (e.g. pose estimator, REQ-CONTRACT-26) observe a
      // disabled tick before the operator enables (REQ-DEV-05, REQ-SAFE-35).
      // Headless runs without Virtual-DS keep the Teleop Enabled default.
      const uint32_t default_flags =
          virtual_ds.is_open() ? ds::kDsAttached
                               : (ds::kDsAttached | ds::kEnabled | ds::kTeleop);
      const uint32_t schedule_flags = ds::ShownFlags(
          has_schedule ? args.phases[phase].flags : default_flags);
      virtual_ds.Poll(now);
      virtual_ds.ApplyTo(now, has_schedule, schedule_flags, args.alliance,
                         gamepad_mask, driver_station);
      if (virtual_ds.is_open()) {
        driver_station.fms.match_type = ds::MatchType::kPractice;
        driver_station.fms.match_number = sim_match_number;
      }
      if (const auto reset_pose = virtual_ds.TakePendingResetPose()) {
        // Fail closed (REQ-DEV-05, REQ-SAFE-35): never teleport or reset match
        // identity while enabled or e-stopped, and never queue a rejected
        // teleport to fire on a later disable.
        const bool ds_disabled_safe =
            !ds::GatewayEnabled(driver_station.fms.flags) &&
            (driver_station.fms.flags & ds::kEnabled) == 0 &&
            (driver_station.fms.flags & ds::kEStop) == 0 &&
            !virtual_ds.estop_latched();
        if (ds_disabled_safe) {
          const bool restarted =
              !args.physics ||
              physics_backend.RestartMatch(reset_pose->x_m, reset_pose->y_m,
                                           reset_pose->yaw_rad);
          if (restarted) {
            sim_match_number =
                sim_match_number == std::numeric_limits<uint16_t>::max()
                    ? uint16_t{1}
                    : static_cast<uint16_t>(sim_match_number + 1U);
            driver_station.fms.match_number = sim_match_number;
            force_ds_send = true;
          }
        }
      }
      // Every tick, socket open or not, so a new mode's generation starts on
      // the tick that first sees it.
      ds_sampler.Observe(driver_station.fms.flags, now);
      if (extension != nullptr) {
        std::optional<uint64_t> schedule_us;
        if (start_ns && tick_time.nanos() >= *start_ns) {
          schedule_us = static_cast<uint64_t>(elapsed.count());
        }
        extension->BeforeTick(
            {.now_us = now,
             .schedule_us = schedule_us,
             .driver_station = &driver_station,
             .push = talos::simulation::PushAt(args.pushes, elapsed_s)});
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
        const uint64_t truth_ns = (state_us - std::min(state_us, lag_us)) *
                                  static_cast<uint64_t>(kNsPerUs);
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
      const bool sampled_ds = ds_sampler.Sample(driver_station, now, boot_id,
                                                socket_open, ds_packet);
      bool forced_ds = false;
      if (sampled_ds) {
        last_ds_mode_since_us = ds_packet.mode_since_us;
        force_ds_send = false;
      } else if (force_ds_send && socket_open && last_ds_mode_since_us > 0) {
        ds_packet = driver_station;
        ds_packet.sample_time_us = now;
        ds_packet.mode_since_us = last_ds_mode_since_us;
        ds_packet.boot_id = boot_id;
        ds_packet.fms.flags = ds::ShownFlags(ds_packet.fms.flags);
        forced_ds = true;
      }
      if (sampled_ds || forced_ds) {
        const auto ds_size = ds::Encode(ds_packet, ds_buffer);
        const auto ds_status =
            ds_size > 0
                ? endpoint.SendFrame(talos::protocol::FrameType::kDriverStation,
                                     now, ds_buffer.data(), ds_size)
                : talos::protocol::UdpStatus::kOk;
        if (ds_size == 0 || ds_status != talos::protocol::UdpStatus::kOk) {
          if (sampled_ds) ds_sampler.RevertSample();
        } else if (forced_ds) {
          force_ds_send = false;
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
      if (socket_open) {
        const auto health_status = endpoint.SendGatewayHealthIfDue(now);
        if (health_status == talos::protocol::UdpStatus::kSocketError &&
            talos::protocol::SendErrorNeedsNewSocket(
                endpoint.udp_stats().last_send_error)) {
          std::fprintf(stderr,
                       "sim_gateway: simulation UDP socket broken on health "
                       "send (%s); reopening\n",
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
        if (args.physics) {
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
              : kDefaultTickPeriodUs;
      const auto period =
          talos::event::Duration{std::chrono::microseconds{tick_period_us}};
      next = talos::simulation::NextTickDeadline(
          next, tick_time, talos::event::Poller::now(), period);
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
    virtual_ds.Close();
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
