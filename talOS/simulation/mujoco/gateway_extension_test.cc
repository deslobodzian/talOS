// MujocoGatewayExtension's hooks. REQ-DEV-37: a model that owns the chassis
// (its root body has a free joint) refuses each analytic chassis key and
// odometry-error flag, naming it, where a welded-root model accepts them; the
// robot starts at the start pose the program resolves; a refused Configure
// can be retried, a second one after success cannot; and the hooks survive
// null optional callbacks and short Counts spans. REQ-DEV-40: the match input
// is the tick's Driver Station. REQ-DEV-43: PiecesEveryTicks rounds the 50 ms
// pieces period to the nearest tick, without overflow at its bounds.

#include "talOS/simulation/mujoco/gateway_extension.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

using rules_cc::cc::runfiles::Runfiles;

struct Row {
  const char* what;
  const char* model_env;  // ROVER_XML (free root) or ARM_XML (welded)
  const char* motor;      // the model's actuator
  std::string toml;       // added before [simulation.mujoco]
  hardware::sim::PhysicsOptions options;
  const char* refused;  // the key or flag named; nullptr: accepted
};

// Writes the row's config beside a copy of its testdata model and parses it.
config::RobotConfig RowConfig(const Row& row, int index) {
  std::string error;
  const std::unique_ptr<Runfiles> runfiles(
      Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY, &error));
  const char* model = std::getenv(row.model_env);
  if (runfiles == nullptr || model == nullptr) {
    throw std::runtime_error("no runfiles or no " + std::string(row.model_env) +
                             ": " + error);
  }
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) /
      ("extension_" + std::to_string(index));
  std::filesystem::create_directories(dir);
  std::filesystem::copy_file(runfiles->Rlocation(model), dir / "model.xml",
                             std::filesystem::copy_options::overwrite_existing);
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"extension_test\"\nperiod_us = 5000\n"
         "command_timeout_us = 100000\n\n"
      << "[subsystems.s.motors." << row.motor << "]\ncan_id = 1\n"
      << "[subsystems.s.motors.d]\ncan_id = 2\n"
      << "[subsystems.s.motors.t]\ncan_id = 3\n\n"
      << row.toml << "\n[simulation.mujoco]\nrobot_model = \"model.xml\"\n";
  return config::ParseRobotConfig((dir / "robot.toml").string());
}

// REQ-DEV-37
TEST(MujocoGatewayExtension, ChassisOwnerRefusesEachAnalyticChassisSetting) {
  constexpr hardware::sim::PhysicsOptions kNone{};
  const Row rows[] = {
      {"wheel radius", "ROVER_XML", "roller",
       "[simulation]\nwheel_radius_m = 0.06\n", kNone,
       "[simulation] wheel_radius_m"},
      {"swerve modules", "ROVER_XML", "roller",
       "[[simulation.swerve_modules]]\ndrive = \"d\"\nsteer = \"t\"\n"
       "x_m = 0.3\ny_m = 0.3\n",
       kNone, "[[simulation.swerve_modules]]"},
      {"chassis dynamics", "ROVER_XML", "roller",
       "[simulation.chassis]\nmass_kg = 50.0\n", kNone, "[simulation.chassis]"},
      {"wheel radius error",
       "ROVER_XML",
       "roller",
       "",
       {.wheel_radius_error_frac = 0.1},
       "--wheel-radius-error"},
      {"wheel slip",
       "ROVER_XML",
       "roller",
       "",
       {.wheel_slip_gain = 0.2},
       "--wheel-slip-gain"},
      {"welded root keeps the analytic chassis",
       "ARM_XML",
       "arm",
       "[simulation]\nwheel_radius_m = 0.06\n"
       "[simulation.chassis]\nmass_kg = 50.0\n",
       {.wheel_radius_error_frac = 0.1, .wheel_slip_gain = 0.2},
       nullptr},
  };
  InstallMujocoProcessHandlers();
  int index = 0;
  for (const Row& row : rows) {
    SCOPED_TRACE(row.what);
    const config::RobotConfig config = RowConfig(row, index++);
    std::ostringstream log;
    MujocoGatewayExtension extension(
        {.field = [](std::string_view) -> std::string { return {}; },
         .wall_clock_ns = [] { return int64_t{0}; },
         .log = &log,
         .summary = &log});
    hardware::sim::PhysicsSimBackend backend(row.options);
    if (row.refused == nullptr) {
      EXPECT_NO_THROW(extension.Configure(config, row.options, backend));
      continue;
    }
    try {
      extension.Configure(config, row.options, backend);
      ADD_FAILURE() << "accepted; expected a refusal naming " << row.refused;
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string_view(e.what()).find(row.refused),
                std::string_view::npos)
          << e.what();
    }
  }
}

// REQ-DEV-37: the robot's root body starts where the gateway's start pose
// says: --start-pose when given, else the config's [simulation.start_pose],
// else 2, 2, 0, as the program applies it (ApplyStartPose) before Configure.
TEST(MujocoGatewayExtension, RobotStartsAtTheFlagElseTheConfigsPose) {
  struct Case {
    const char* what;
    std::string toml;
    std::optional<config::SimulationStartPose> flag;
    std::string_view source;
    config::SimulationStartPose at;
  };
  const std::string pose =
      "[simulation.start_pose]\nx_m = 1.907\ny_m = 5.302\nyaw_rad = 2.705\n";
  const Case cases[] = {
      {"default", "", std::nullopt, "default", {2.0, 2.0, 0.0}},
      {"config", pose, std::nullopt, "config", {1.907, 5.302, 2.705}},
      {"flag over config",
       pose,
       config::SimulationStartPose{3.0, 4.0, -1.0},
       "--start-pose",
       {3.0, 4.0, -1.0}},
  };
  InstallMujocoProcessHandlers();
  int index = 100;
  for (const Case& c : cases) {
    SCOPED_TRACE(c.what);
    const config::RobotConfig config = RowConfig(
        {c.what, "ROVER_XML", "roller", c.toml, {}, nullptr}, index++);
    hardware::sim::PhysicsOptions options;
    EXPECT_EQ(ApplyStartPose(config, c.flag, options), c.source);
    std::ostringstream log;
    MujocoGatewayExtension extension(
        {.field = [](std::string_view) -> std::string { return {}; },
         .wall_clock_ns = [] { return int64_t{0}; },
         .log = &log,
         .summary = &log});
    hardware::sim::PhysicsSimBackend backend(options);
    extension.Configure(config, options, backend);
    ASSERT_TRUE(extension.plant()->chassis().has_value());
    const hardware::sim::PlantChassis chassis =
        extension.plant()->chassis().value_or(hardware::sim::PlantChassis{});
    EXPECT_NEAR(chassis.x_m, c.at.x_m, 1e-12);
    EXPECT_NEAR(chassis.y_m, c.at.y_m, 1e-12);
    EXPECT_NEAR(chassis.yaw_rad, c.at.yaw_rad, 1e-12);
  }
}

// REQ-DEV-40: the match input a tick shows the rules is the Driver Station's
// mode (its bits only while one is attached), the gateway's own enable
// (driver_station::GatewayEnabled: attached, enabled and not e-stopped), the
// FMS alliance and the schedule clock.
TEST(MujocoGatewayExtension, MatchInputIsTheTicksDriverStation) {
  namespace ds = driver_station;
  using Mode = MatchInput::Mode;
  struct Case {
    const char* what;
    uint32_t flags;
    ds::Alliance alliance;
    std::optional<uint64_t> schedule_us;
    MatchInput expected;
  };
  constexpr uint32_t kOn = ds::kDsAttached | ds::kEnabled;
  const Case cases[] = {
      {"disabled teleop",
       ds::kDsAttached | ds::kTeleop,
       ds::Alliance::kBlue,
       0,
       {Mode::kTeleop, false, false, true, 0}},
      {"autonomous",
       kOn | ds::kAutonomous,
       ds::Alliance::kBlue,
       1500,
       {Mode::kAutonomous, true, false, true, 1500}},
      {"teleop",
       kOn | ds::kTeleop,
       ds::Alliance::kBlue,
       20'000'000,
       {Mode::kTeleop, true, false, true, 20'000'000}},
      {"e-stopped",
       kOn | ds::kTeleop | ds::kEStop,
       ds::Alliance::kBlue,
       7,
       {Mode::kTeleop, false, false, true, 7}},
      {"test",
       kOn | ds::kTest,
       ds::Alliance::kBlue,
       7,
       {Mode::kTest, true, false, true, 7}},
      {"red",
       kOn | ds::kTeleop,
       ds::Alliance::kRed,
       7,
       {Mode::kTeleop, true, true, true, 7}},
      {"no Driver Station: no mode, not enabled",
       ds::kEnabled | ds::kTeleop,
       ds::Alliance::kBlue,
       7,
       {Mode::kNone, false, false, true, 7}},
      {"test and autonomous: test",
       kOn | ds::kTest | ds::kAutonomous,
       ds::Alliance::kBlue,
       7,
       {Mode::kTest, true, false, true, 7}},
      {"autonomous and teleop: autonomous",
       kOn | ds::kAutonomous | ds::kTeleop,
       ds::Alliance::kBlue,
       7,
       {Mode::kAutonomous, true, false, true, 7}},
      {"before the schedule",
       kOn | ds::kAutonomous,
       ds::Alliance::kRed,
       std::nullopt,
       {Mode::kAutonomous, true, true, false, 0}},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.what);
    ds::DriverStationData station;
    station.fms.flags = c.flags;
    station.fms.alliance = c.alliance;
    const MatchInput input = MatchInputOf({.now_us = 1,
                                           .schedule_us = c.schedule_us,
                                           .driver_station = &station});
    EXPECT_EQ(input.mode, c.expected.mode);
    EXPECT_EQ(input.enabled, c.expected.enabled);
    EXPECT_EQ(input.red_alliance, c.expected.red_alliance);
    EXPECT_EQ(input.scheduled, c.expected.scheduled);
    EXPECT_EQ(input.schedule_us, c.expected.schedule_us);
  }
}

// REQ-DEV-37: a refused Configure leaves the extension unconfigured so a
// subsequent Configure succeeds cleanly, and a second Configure after success
// is refused.
TEST(MujocoGatewayExtension, ConfigureFailureLeavesCleanStateAndAllowsRetry) {
  InstallMujocoProcessHandlers();
  const config::RobotConfig bad =
      RowConfig({"bad",
                 "ROVER_XML",
                 "roller",
                 "[simulation]\nwheel_radius_m = 0.06\n",
                 {},
                 nullptr},
                200);
  const config::RobotConfig good =
      RowConfig({"good", "ARM_XML", "arm", "", {}, nullptr}, 201);
  MujocoGatewayExtension extension({.tests_only_skip_writes = true});
  hardware::sim::PhysicsOptions options;
  hardware::sim::PhysicsSimBackend backend(options);
  EXPECT_THROW(extension.Configure(bad, options, backend),
               std::invalid_argument);
  EXPECT_EQ(extension.plant(), nullptr);

  // Missing field resolver throws invalid_argument (not bad_function_call) and
  // leaves the extension unconfigured.
  config::RobotConfig with_field = good;
  ASSERT_TRUE(with_field.simulation.mujoco.has_value());
  if (with_field.simulation.mujoco.has_value()) {
    with_field.simulation.mujoco->field = "rebuilt_2026";
  }
  EXPECT_THROW(extension.Configure(with_field, options, backend),
               std::invalid_argument);
  EXPECT_EQ(extension.plant(), nullptr);

  ASSERT_NO_THROW(extension.Configure(good, options, backend));
  EXPECT_NE(extension.plant(), nullptr);
  EXPECT_THROW(extension.Configure(good, options, backend), std::logic_error);
}

// REQ-DEV-37: null optional streams/callbacks and short Counts spans do not
// crash any hook.
TEST(MujocoGatewayExtension, NullOptionalCallbacksAndShortCountsSpanAreSafe) {
  InstallMujocoProcessHandlers();
  const config::RobotConfig config =
      RowConfig({"null_opts", "ARM_XML", "arm", "", {}, nullptr}, 210);
  MujocoGatewayExtension extension({.tests_only_skip_writes = true});
  hardware::sim::PhysicsOptions options;
  hardware::sim::PhysicsSimBackend backend(options);
  ASSERT_NO_THROW(extension.Configure(config, options, backend));
  EXPECT_NO_THROW(extension.BeforeTick({.now_us = 1000}));
  FmsStamp stamp{};
  EXPECT_NO_THROW(extension.Stamp(stamp));
  EXPECT_NO_THROW(extension.AfterTick(1000));
  EXPECT_NO_THROW(extension.Counts({}));
  std::array<TopicCount, 1> single{};
  EXPECT_NO_THROW(extension.Counts(single));
  EXPECT_NO_THROW(extension.Finish());
}

// REQ-DEV-43: PiecesEveryTicks handles zero, small, nominal, and UINT32_MAX
// periods without overflow.
TEST(MujocoGatewayExtension, PiecesEveryTicksHandlesBoundariesWithoutOverflow) {
  EXPECT_EQ(PiecesEveryTicks(0), 1u);
  EXPECT_EQ(PiecesEveryTicks(1), 50'000u);
  EXPECT_EQ(PiecesEveryTicks(5'000), 10u);
  EXPECT_EQ(PiecesEveryTicks(20'000), 3u);
  EXPECT_EQ(PiecesEveryTicks(50'000), 1u);
  EXPECT_EQ(PiecesEveryTicks(100'000), 1u);
  EXPECT_EQ(PiecesEveryTicks(100'001), 1u);
  EXPECT_EQ(PiecesEveryTicks(std::numeric_limits<uint32_t>::max()), 1u);
}

// REQ-DEV-43: PiecesEveryTicks rounds 50 ms / period to the nearest tick,
// not down or up: 12 ms (4.17) is every 4th tick, 9 ms (5.56) every 6th,
// and 14285 and 14286 us fall either side of 3.5. Over every period the
// hardware config accepts (1000 to 20000 us), /sim/telemetry/pieces then
// runs at 16.7 to 23.3 Hz, the band DATA_FLOW.md states, fastest at
// 14286 us and slowest at 20000 us; ceil would give 15 Hz at 16666 us and
// floor 25 Hz at 10001 us.
TEST(MujocoGatewayExtension, PiecesEveryTicksRoundsToTheNearestTick) {
  EXPECT_EQ(PiecesEveryTicks(12'000), 4u);
  EXPECT_EQ(PiecesEveryTicks(9'000), 6u);
  EXPECT_EQ(PiecesEveryTicks(14'285), 4u);
  EXPECT_EQ(PiecesEveryTicks(14'286), 3u);
  double fastest_hz = 0.0;
  double slowest_hz = std::numeric_limits<double>::infinity();
  uint32_t fastest_at = 0;
  uint32_t slowest_at = 0;
  for (uint32_t period_us = 1'000; period_us <= 20'000; ++period_us) {
    const uint32_t every = PiecesEveryTicks(period_us);
    const double ticks = 50'000.0 / period_us;
    ASSERT_LE(std::abs(static_cast<double>(every) - ticks), 0.5)
        << period_us << " us";
    const double hz = 1e6 / (static_cast<double>(period_us) * every);
    if (hz > fastest_hz) {
      fastest_hz = hz;
      fastest_at = period_us;
    }
    if (hz < slowest_hz) {
      slowest_hz = hz;
      slowest_at = period_us;
    }
  }
  EXPECT_EQ(fastest_at, 14'286u);
  EXPECT_NEAR(fastest_hz, 23.3, 0.05);
  EXPECT_EQ(slowest_at, 20'000u);
  EXPECT_NEAR(slowest_hz, 16.7, 0.05);
}

}  // namespace
}  // namespace talos::simulation::mujoco
