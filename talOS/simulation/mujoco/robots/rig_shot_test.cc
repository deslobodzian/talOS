// The MuJoCo rig example's shot (examples/mujoco_rig) without processes:
// its model (testdata/mujoco_rig, the example's own, which the example's
// model_twin_test holds byte for byte equal) on the test arena, assembled as
// the MuJoCo gateway assembles it (MujocoGatewayExtension) and ticked as
// RunSimGateway ticks it, at the example's start pose, with the commands the
// example's nodes send for its joystick schedule: disabled, then TELEOP; the
// flywheel at the shot's speed from 2 s, the feeder from 4 s. Its launches
// are held to the scripted shooter's speed and their flight to a drag-free
// ballistic, worked by hand.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/sim_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/mujoco/arena/rules.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

namespace ds = driver_station;
using hardware::Mode;
using hardware::MotorRequest;

// The example's numbers (examples/mujoco_rig/README.md "The shot"): its
// start pose, its teleop bindings' speeds, its schedule.
constexpr hardware::sim::PhysicsOptions kStartPose{
    .start_x_m = 6.093,
    .start_y_m = -1.302,
    .start_yaw_rad = 2.705 - std::numbers::pi};
constexpr double kFlywheelRps = 43.0;
constexpr double kFeederRps = 30.0;
constexpr uint64_t kTickUs = 5000;
constexpr int kTeleopFromTick = 200;  // disabled for 1 s
constexpr int kSpinFromTick = 400;    // button 3 from 2 s
constexpr int kFeedFromTick = 800;    // buttons 3 and 4 from 4 s
constexpr int kTicks = 1600;          // 8 s
constexpr unsigned kPreloads = 8;

std::string Runfile(const char* env) {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv(env);
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", " + env + " unset");
  }
  return runfiles->Rlocation(path);
}

// The example's simulated config as the gateway reads it: the two motors
// with robot_sim.toml's simulated gains, the arena field model and its seed.
config::RobotConfig RigConfig() {
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / "rig_shot";
  std::filesystem::create_directories(dir);
  // Removed first: the copy keeps the source's mode, so in a read-only
  // checkout (CI, prepush) a second case could not overwrite the first's.
  std::filesystem::remove(dir / "robot.xml");
  std::filesystem::copy_file(Runfile("RIG_XML"), dir / "robot.xml");
  std::filesystem::remove(dir / "field.xml");
  std::filesystem::copy_file(Runfile("FIELD_XML"), dir / "field.xml");
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"rig_shot\"\nperiod_us = 5000\n"
         "command_timeout_us = 100000\n\n"
         "[subsystems.flywheel.motors.flywheel_motor]\ncan_id = 1\n"
         "supply_limit_a = 40.0\nstator_limit_a = 80.0\n"
         "brake = false\nslot0 = { p = 1.0, v = 0.12 }\n\n"
         "[subsystems.feeder.motors.feeder_motor]\ncan_id = 2\n"
         "supply_limit_a = 40.0\nstator_limit_a = 80.0\n"
         "slot0 = { v = 0.12 }\n\n"
         "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
         "field_model = \"field.xml\"\nseed = 1\nsleeping = true\n";
  return config::ParseRobotConfig((dir / "robot.toml").string());
}

// The program's assembly (MujocoGatewayExtension, then the gateway's
// Reconfigure), ticked as RunSimGateway ticks: BeforeTick, the gateway's
// tick, Stamp, AfterTick.
struct Rig {
  explicit Rig(const config::RobotConfig& config)
      : extension({.make_rules = &MakeArenaRules,
                   .wall_clock_ns = [] { return int64_t{0}; },
                   .log = &log,
                   .summary = &log,
                   // Two rigs in one process: one writer per topic.
                   .tests_only_skip_writes = true}) {
    hardware::Config hw = config.hardware;
    hw.commissioned = true;
    InstallMujocoProcessHandlers();
    backend.SetLocalMotorTypes(hw);
    extension.Configure(config, kStartPose, backend);
    gateway = std::make_unique<hardware::Gateway>(backend, 0x5eed);
    EXPECT_TRUE(gateway->Reconfigure(hw))
        << (gateway->config_error()
                ? hardware::FormatConfigError(*gateway->config_error())
                : std::string("no config error"));
    for (const auto& motor : hw.motors) {
      (motor.name == "flywheel_motor" ? flywheel : feeder) = motor.id;
    }
  }

  // One tick at `index`; returns the tick's /sim/state/match bytes.
  std::array<uint8_t, sizeof(::sim::MatchState)> Tick(int index) {
    const uint64_t now_us = 1000 + kTickUs * static_cast<uint64_t>(index + 1);
    ds::DriverStationData station;
    station.fms.flags = index < kTeleopFromTick
                            ? ds::kDsAttached
                            : ds::kDsAttached | ds::kEnabled | ds::kTeleop;
    station.fms.alliance = ds::Alliance::kBlue;
    extension.BeforeTick({.now_us = now_us,
                          .schedule_us = now_us - 1000,
                          .driver_station = &station});
    const hardware::State snap = gateway->snapshot();
    hardware::Command command{};
    command.config_id = snap.config_id;
    command.boot_id = snap.boot_id;
    command.epoch = snap.epoch;
    command.observed_time_us = snap.sample_time_us;
    // In id order, as the bridge merges them.
    const MotorRequest requests[] = {
        MotorRequest{flywheel,
                     index >= kSpinFromTick ? Mode::kVelocity : Mode::kNeutral,
                     0, kFlywheelRps, 0.0},
        MotorRequest{feeder,
                     index >= kFeedFromTick ? Mode::kVelocity : Mode::kNeutral,
                     0, kFeederRps, 0.0}};
    const bool flywheel_first = flywheel < feeder;
    command.count = 2;
    command.motors[0] = requests[flywheel_first ? 0 : 1];
    command.motors[1] = requests[flywheel_first ? 1 : 0];
    gateway->Accept(command, sequence++, last_us);
    gateway->Tick(now_us, (station.fms.flags & ds::kEnabled) != 0);
    FmsStamp stamp;
    extension.Stamp(stamp);
    extension.AfterTick(now_us);
    last_us = now_us;
    std::array<uint8_t, sizeof(::sim::MatchState)> match{};
    std::memcpy(match.data(), &extension.match_state(), match.size());
    return match;
  }

  std::ostringstream log;
  hardware::sim::PhysicsSimBackend backend{kStartPose};
  MujocoGatewayExtension extension;
  std::unique_ptr<hardware::Gateway> gateway;
  uint16_t flywheel{};
  uint16_t feeder{};
  uint64_t sequence = 1;
  uint64_t last_us = 0;
};

::sim::MatchState MatchOf(
    const std::array<uint8_t, sizeof(::sim::MatchState)>& bytes) {
  ::sim::MatchState match;
  std::memcpy(&match, bytes.data(), sizeof(match));
  return match;
}

// REQ-DEV-37, REQ-DEV-39, REQ-DEV-40, REQ-DEV-41: the rig's generated model
// on the test arena launches all eight preloads ArenaRules placed in its
// chute, and at least seven score in the blue target bin in TELEOP; two runs
// give the same /sim/state/match every tick.
TEST(RigShot, ScoresItsPreloadsTheSameEveryRun) {
  const config::RobotConfig config = RigConfig();
  Rig first(config);
  Rig second(config);
  ::sim::MatchState last{};
  for (int i = 0; i < kTicks; ++i) {
    const auto a = first.Tick(i);
    ASSERT_EQ(a, second.Tick(i)) << "tick " << i;
    last = MatchOf(a);
  }
  EXPECT_EQ(last.period(), ::sim::MatchPeriod::Teleop);
  EXPECT_EQ(last.shots_count(), kPreloads);
  EXPECT_GE(last.blue_points_count(), kPreloads - 1)
      << "points " << last.blue_points_count() << " of " << last.shots_count()
      << " launched";
}

// REQ-DEV-39, REQ-DEV-41: each of the rig's first kChecked launches, in the
// gateway's world, leaves the exit along its axis at the speed README.md
// "Scripted shooter" gives, v = η · r_c · w with w the flywheel's speed the
// launch leaves (η 0.5 and r_c 0.0508 m, testdata/mujoco_rig's
// flywheel.efficiency and radius_m, by hand), and then flies as a body under
// gravity alone: the world's air is still (density, viscosity and wind 0),
// its gravity is 9.81 m/s² down, and for kWatchS (well before it reaches the
// target bin, about 0.9 s out, where the referee may move it) it touches
// nothing and its centre after n steps of h is, as the integrator steps a free
// body (velocity first, then position from it), p0 + v0 · n·h + g · h² ·
// n(n+1)/2, within kFlightToleranceM (measured: 6e-14 m). A 3 % error in
// gravity moves the centre 37 mm by 0.5 s, and one in the launch speed
// 0.1 m. Measured: the first launch
// leaves at 6.386 m/s, 0.4653 of the flywheel's surface speed the tick
// before, as η / (1 + η · r_c · k) gives with J 0.0026 kg·m².
TEST(RigShot, LaunchesAtTheShootersSpeedAndFliesUnderGravityAlone) {
  constexpr double kEfficiency = 0.5;
  constexpr double kContactRadiusM = 0.0508;
  constexpr double kGravityMPerS2 = 9.81;
  constexpr double kFlightToleranceM = 1e-3;
  constexpr double kWatchS = 0.5;
  constexpr unsigned kChecked = 3;
  const config::RobotConfig config = RigConfig();
  Rig rig(config);
  const mjModel* m = rig.extension.plant()->model();
  const mjData* d = rig.extension.plant()->data();
  EXPECT_EQ(m->opt.density, 0.0);
  EXPECT_EQ(m->opt.viscosity, 0.0);
  for (int k = 0; k < 3; ++k) {
    EXPECT_EQ(m->opt.wind[k], 0.0);
    EXPECT_NEAR(m->opt.gravity[k], k == 2 ? -kGravityMPerS2 : 0.0, 1e-12);
  }
  const double h = m->opt.timestep;
  const int exit = mj_name2id(m, mjOBJ_SITE, "flywheel_motor_exit");
  const int flywheel = mj_name2id(m, mjOBJ_JOINT, "flywheel_motor_joint");
  ASSERT_GE(exit, 0);
  ASSERT_GE(flywheel, 0);
  const int flywheel_dof = m->jnt_dofadr[flywheel];

  // The piece in flight: its body, free joint, launch state and time.
  struct Flight {
    int body{-1};
    int joint{-1};
    std::array<double, 3> p0{};
    std::array<double, 3> v0{};
    double launched_s{};
    double free_s{};
    double worst_m{};
    bool flying{false};
  };
  std::vector<Flight> flights;
  unsigned shots = 0;
  double flywheel_before = 0.0;
  for (int i = 0; i < kTicks; ++i) {
    const ::sim::MatchState match = MatchOf(rig.Tick(i));
    for (Flight& flight : flights) {
      if (!flight.flying) continue;
      bool touches = false;
      for (int c = 0; c < d->ncon; ++c) {
        touches = touches ||
                  m->geom_bodyid[d->contact[c].geom[0]] == flight.body ||
                  m->geom_bodyid[d->contact[c].geom[1]] == flight.body;
      }
      if (touches) {
        flight.flying = false;
        continue;
      }
      const double t = d->time - flight.launched_s;
      const double n = std::round(t / h);
      flight.flying = t < kWatchS - h / 2;
      const double* p = d->qpos + m->jnt_qposadr[flight.joint];
      for (int k = 0; k < 3; ++k) {
        const double expected =
            flight.p0[k] + flight.v0[k] * n * h -
            (k == 2 ? kGravityMPerS2 : 0.0) * h * h * n * (n + 1) / 2;
        flight.worst_m = std::max(flight.worst_m, std::abs(p[k] - expected));
      }
      flight.free_s = t;
    }
    if (match.shots_count() > shots) {
      shots = match.shots_count();
      if (flights.size() < kChecked) {
        const double* exit_pos =
            d->site_xpos + static_cast<std::ptrdiff_t>(3) * exit;
        constexpr double kUsToS = 1e-6;
        const int substeps_per_tick = std::max(
            1, static_cast<int>(
                   std::lround(static_cast<double>(kTickUs) * kUsToS / h)));
        // The launched piece: a free body placed at `exit` on one of this
        // tick's substeps (age r in [0, substeps_per_tick - 1] substeps ago).
        // Inverting r steps of symplectic Euler under gravity -kGravityMPerS2:
        //   v0 = v + (0, 0, r * g * h)
        //   p0 = p - r * h * v - (0, 0, 0.5 * r * (r - 1) * g * h^2)
        Flight flight;
        int launch_age = -1;
        for (int j = 0; j < m->njnt; ++j) {
          if (m->jnt_type[j] != mjJNT_FREE) continue;
          const double* p = d->qpos + m->jnt_qposadr[j];
          const double* v = d->qvel + m->jnt_dofadr[j];
          for (int age = 0; age < substeps_per_tick; ++age) {
            const double r = static_cast<double>(age);
            const double back_p[3] = {
                p[0] - r * h * v[0],
                p[1] - r * h * v[1],
                p[2] - r * h * v[2] -
                    0.5 * r * (r - 1.0) * kGravityMPerS2 * h * h,
            };
            if (mju_dist3(back_p, exit_pos) < 1e-6) {
              flight.joint = j;
              flight.body = m->jnt_bodyid[j];
              launch_age = age;
              break;
            }
          }
        }
        EXPECT_GE(flight.joint, 0) << "launch " << shots << " at tick " << i;
        if (flight.joint >= 0) {
          const double* v = d->qvel + m->jnt_dofadr[flight.joint];
          const double r = static_cast<double>(launch_age);
          std::copy(exit_pos, exit_pos + 3, flight.p0.begin());
          flight.v0 = {v[0], v[1], v[2] + r * kGravityMPerS2 * h};
          flight.launched_s = d->time - r * h;
          flight.flying = true;
          const double* axis =
              d->site_xmat + static_cast<std::ptrdiff_t>(9) * exit;
          const double speed = mju_norm3(flight.v0.data());
          const double w = d->qvel[flywheel_dof];
          EXPECT_GT((flight.v0[0] * axis[0] + flight.v0[1] * axis[3] +
                     flight.v0[2] * axis[6]) /
                        speed,
                    1 - 1e-9)
              << "launch " << shots << " leaves off the exit's axis";
          if (launch_age == 0) {
            EXPECT_NEAR(speed, kEfficiency * kContactRadiusM * w, 1e-9 * speed)
                << "launch " << shots;
          } else {
            // Launch occurred `launch_age` substeps earlier in this tick, so
            // the flywheel velocity loop has begun recovering toward setpoint.
            constexpr double kMinRecoveryRatio = 0.9;
            constexpr double kUpperMargin = 1.0 + 1e-6;
            EXPECT_LE(speed, kEfficiency * kContactRadiusM * w * kUpperMargin)
                << "launch " << shots;
            EXPECT_GT(speed,
                      kMinRecoveryRatio * kEfficiency * kContactRadiusM * w)
                << "launch " << shots;
          }
          std::cout << "launch " << shots << ": " << speed << " m/s, flywheel "
                    << flywheel_before << " rad/s the tick before, " << w
                    << " after; speed / (r_c w before) "
                    << speed / (kContactRadiusM * flywheel_before) << "\n";
          flights.push_back(flight);
        }
      }
    }
    flywheel_before = d->qvel[flywheel_dof];
    bool done = flights.size() == kChecked;
    for (const Flight& flight : flights) done = done && !flight.flying;
    if (done) break;
  }
  ASSERT_EQ(flights.size(), kChecked);
  for (std::size_t k = 0; k < flights.size(); ++k) {
    EXPECT_LE(flights[k].worst_m, kFlightToleranceM) << "launch " << k + 1;
    EXPECT_GE(flights[k].free_s, kWatchS - h / 2)
        << "launch " << k + 1 << " touched something";
    std::cout << "launch " << k + 1 << ": free for " << flights[k].free_s
              << " s, off the ballistic by at most " << flights[k].worst_m
              << " m\n";
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
