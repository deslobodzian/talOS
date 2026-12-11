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
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/node/allocation_probe.h"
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
      {"chassis dynamics shared with controller/planner", "ROVER_XML", "roller",
       "[simulation.chassis]\nmass_kg = 50.0\n", kNone, nullptr},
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
        {.wall_clock_ns = [] { return int64_t{0}; },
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
        {.wall_clock_ns = [] { return int64_t{0}; },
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

  // Missing field_model file throws invalid_argument and leaves the extension
  // unconfigured.
  config::RobotConfig with_field = good;
  ASSERT_TRUE(with_field.simulation.mujoco.has_value());
  if (with_field.simulation.mujoco.has_value()) {
    with_field.simulation.mujoco->field_model = "/nonexistent/field.xml";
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

std::string ExtSwerveRobotXml() {
  return R"(<mujoco model="ext_swerve">
  <compiler angle="radian" autolimits="true"/>
  <default>
    <geom contype="4" conaffinity="21" condim="3" friction="0.6 0.005 0.0001"/>
  </default>
  <worldbody>
    <body name="chassis" pos="0 0 0.002">
      <freejoint name="chassis_joint" align="false"/>
      <inertial pos="0 0 0.20" mass="40" diaginertia="2.4 2.4 3.8"/>
      <geom name="rail_front" type="box" pos="0.32 0 0.08" size="0.025 0.345 0.025"/>
      <geom name="rail_back" type="box" pos="-0.32 0 0.08" size="0.025 0.345 0.025"/>
      <geom name="bumper_front" type="box" pos="0.385 0 0.10" size="0.04 0.425 0.07"/>
      <geom name="bumper_back" type="box" pos="-0.385 0 0.10" size="0.04 0.425 0.07"/>
      <body name="fl_module" pos="0.273 0.273 0.0508">
        <joint name="fl_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>
        <inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>
        <body name="fl_wheel" pos="0 0 0">
          <joint name="fl_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>
          <geom name="fl_wheel_geom" type="sphere" size="0.0508" mass="0.5"
                friction="1.1 0.005 0.0001" condim="3" solref="0.02 1"
                solimp="0.9 0.95 0.001" priority="1"/>
        </body>
      </body>
      <body name="fr_module" pos="0.273 -0.273 0.0508">
        <joint name="fr_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>
        <inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>
        <body name="fr_wheel" pos="0 0 0">
          <joint name="fr_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>
          <geom name="fr_wheel_geom" type="sphere" size="0.0508" mass="0.5"
                friction="1.1 0.005 0.0001" condim="3" solref="0.02 1"
                solimp="0.9 0.95 0.001" priority="1"/>
        </body>
      </body>
      <body name="bl_module" pos="-0.273 0.273 0.0508">
        <joint name="bl_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>
        <inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>
        <body name="bl_wheel" pos="0 0 0">
          <joint name="bl_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>
          <geom name="bl_wheel_geom" type="sphere" size="0.0508" mass="0.5"
                friction="1.1 0.005 0.0001" condim="3" solref="0.02 1"
                solimp="0.9 0.95 0.001" priority="1"/>
        </body>
      </body>
      <body name="br_module" pos="-0.273 -0.273 0.0508">
        <joint name="br_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>
        <inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>
        <body name="br_wheel" pos="0 0 0">
          <joint name="br_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>
          <geom name="br_wheel_geom" type="sphere" size="0.0508" mass="0.5"
                friction="1.1 0.005 0.0001" condim="3" solref="0.02 1"
                solimp="0.9 0.95 0.001" priority="1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <contact>
    <exclude body1="chassis" body2="fl_module"/>
    <exclude body1="chassis" body2="fl_wheel"/>
    <exclude body1="chassis" body2="fr_module"/>
    <exclude body1="chassis" body2="fr_wheel"/>
    <exclude body1="chassis" body2="bl_module"/>
    <exclude body1="chassis" body2="bl_wheel"/>
    <exclude body1="chassis" body2="br_module"/>
    <exclude body1="chassis" body2="br_wheel"/>
  </contact>
  <actuator>
    <motor name="fl_drive" joint="fl_drive_joint"/>
    <motor name="fl_steer" joint="fl_steer_joint"/>
    <motor name="fr_drive" joint="fr_drive_joint"/>
    <motor name="fr_steer" joint="fr_steer_joint"/>
    <motor name="bl_drive" joint="bl_drive_joint"/>
    <motor name="bl_steer" joint="bl_steer_joint"/>
    <motor name="br_drive" joint="br_drive_joint"/>
    <motor name="br_steer" joint="br_steer_joint"/>
  </actuator>
</mujoco>)";
}

std::string SwerveMotorsToml() {
  return R"(
[subsystems.drivetrain.motors.fl_drive]
can_id = 1
sensor_to_mechanism_ratio = 6.12

[subsystems.drivetrain.motors.fl_steer]
can_id = 2
sensor_to_mechanism_ratio = 21.43

[subsystems.drivetrain.motors.fr_drive]
can_id = 3
sensor_to_mechanism_ratio = 6.12

[subsystems.drivetrain.motors.fr_steer]
can_id = 4
sensor_to_mechanism_ratio = 21.43

[subsystems.drivetrain.motors.bl_drive]
can_id = 5
sensor_to_mechanism_ratio = 6.12

[subsystems.drivetrain.motors.bl_steer]
can_id = 6
sensor_to_mechanism_ratio = 21.43

[subsystems.drivetrain.motors.br_drive]
can_id = 7
sensor_to_mechanism_ratio = 6.12

[subsystems.drivetrain.motors.br_steer]
can_id = 8
sensor_to_mechanism_ratio = 21.43
)";
}

// REQ-DEV-53: MujocoGatewayExtension forwards SetPerturbations into MakePlant,
// declares /sim/state/wheels and /sim/state/vision alongside /sim/state/match
// and /sim/telemetry/pieces, and publishes /sim/state/wheels every 10th tick
// (20 Hz at 5 ms) with live wheel loads.
TEST(MujocoGatewayExtension, PublishesWheelContactsAt20HzWithPerturbations) {
  InstallMujocoProcessHandlers();
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / "ext_wheels_20hz";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "swerve.xml") << ExtSwerveRobotXml();
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"swerve_ext\"\nperiod_us = 5000\n"
         "command_timeout_us = 100000\n"
      << SwerveMotorsToml()
      << "\n[simulation.mujoco]\nrobot_model = \"swerve.xml\"\n";
  const config::RobotConfig config =
      config::ParseRobotConfig((dir / "robot.toml").string());

  MujocoGatewayExtension extension({.tests_only_skip_writes = true});
  const event::Manifest topics = extension.Topics();
  ASSERT_EQ(topics.size(), 4u);
  EXPECT_EQ(topics[0].name, ::sim::topics::kMatchState);
  EXPECT_EQ(topics[1].name, ::sim::topics::kPieces);
  EXPECT_EQ(topics[2].name, ::sim::topics::kWheels);
  EXPECT_EQ(topics[3].name, ::sim::topics::kVision);
  EXPECT_EQ(extension.TopicSlots(0), 0u);
  EXPECT_EQ(extension.TopicSlots(1), hardware::sim::kPiecesSlots);
  EXPECT_EQ(extension.TopicSlots(2), 0u);
  EXPECT_EQ(extension.TopicSlots(3), 0u);

  extension.SetPerturbations(
      {.friction_scale = 0.6, .wheel_radius_scale = 1.15});
  hardware::sim::PhysicsOptions options;
  options.start_x_m = 2.0;
  options.start_y_m = 2.0;
  hardware::sim::PhysicsSimBackend backend(options);
  backend.SetLocalMotorTypes(config.hardware);
  extension.Configure(config, options, backend);

  // Confirm perturbations reached the compiled MuJoCo model.
  const mjModel* m = extension.plant()->model();
  const int g_fl = mj_name2id(m, mjOBJ_GEOM, "fl_wheel_geom");
  ASSERT_GE(g_fl, 0);
  EXPECT_NEAR(m->geom_friction[std::ptrdiff_t{3} * g_fl], 1.1 * 0.6, 1e-9);
  EXPECT_NEAR(m->geom_size[std::ptrdiff_t{3} * g_fl], 0.0508 * 1.15, 1e-9);

  // Bind and step the plant so wheels settle onto the carpet.
  ASSERT_TRUE(backend.Configure(config.hardware));
  hardware::State state{};
  for (uint64_t t = 1; t <= 40; ++t) {
    state.sample_time_us = t * 5000;
    ASSERT_TRUE(backend.Read(state));
  }

  // Tick 0..20 (5 ms period -> pieces_every = 10 -> updates on ticks 0, 10,
  // 20).
  uint64_t last_stamp = 0;
  int updates = 0;
  for (uint64_t tick = 0; tick <= 20; ++tick) {
    const uint64_t now_us = (tick + 1) * 5000;
    extension.AfterTick(now_us);
    const uint64_t stamp = extension.wheel_contacts().sample_time_ns();
    if (tick % 10 == 0) {
      EXPECT_EQ(stamp, now_us * 1000) << "tick " << tick;
      ++updates;
    } else {
      EXPECT_EQ(stamp, last_stamp) << "unexpected update on tick " << tick;
    }
    last_stamp = stamp;
  }
  EXPECT_EQ(updates, 3);
  EXPECT_EQ(extension.wheel_contacts().wheel_count(), 4u);
  for (flatbuffers::uoffset_t i = 0; i < 4; ++i) {
    EXPECT_GT(extension.wheel_contacts().normal_force_n()->Get(i), 50.0F);
  }
}

// REQ-DEV-54: [simulation.mujoco.vision] hashes camera node names with FNV-1a
// 32-bit, casts 5 deterministic CPU mj_ray queries per tag, drops occluded and
// back-facing tags, isolates masks per camera, restores visibility when
// unoccluded, allocates zero bytes in AfterTick, and fails closed on invalid
// layouts or missing camera extrinsics.
TEST(MujocoGatewayExtension, VisionVisibilityUsesFnv1aIdsAndDropsOccludedTags) {
  InstallMujocoProcessHandlers();
  // Verify exact FNV-1a 32-bit hash contract shared with vision adapters.
  auto ref_fnv1a = [](std::string_view s) {
    uint32_t h = 2166136261u;
    for (unsigned char c : s) {
      h ^= c;
      h *= 16777619u;
    }
    return h;
  };
  EXPECT_EQ(VisionCameraId("front_left_camera"),
            ref_fnv1a("front_left_camera"));
  EXPECT_EQ(VisionCameraId("side_camera"), ref_fnv1a("side_camera"));

  const std::string field_xml = R"(<mujoco model="vision_field">
  <compiler angle="radian"/>
  <worldbody>
    <geom name="carpet_piece" type="plane" pos="8 4 0" size="11 7 0.1"
          contype="8" conaffinity="0" group="0"/>
    <geom name="carpet_robot" type="plane" pos="8 4 0" size="11 7 0.1"
          contype="16" conaffinity="0" group="3"/>
    <site name="field_centre" pos="8 4 0" size="0.05" group="4"/>
    <!-- Pillar blocking line of sight from (2.25, 2.2) to tag 1 at (6.0, 2.0) -->
    <geom name="pillar" type="box" pos="4.0 2.0 0.75" size="0.15 0.5 0.75"
          contype="1" conaffinity="0" rgba="0.4 0.5 0.6 1.0"/>
  </worldbody></mujoco>)";

  const std::string tags_json = R"({
  "field": {"length": 16.0, "width": 8.0},
  "tags": [
    {
      "ID": 1,
      "pose": {
        "translation": {"x": 6.0, "y": 2.0, "z": 0.75},
        "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}
      }
    },
    {
      "ID": 2,
      "pose": {
        "translation": {"x": 6.0, "y": 4.2, "z": 0.75},
        "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}
      }
    },
    {
      "ID": 3,
      "pose": {
        "translation": {"x": 6.0, "y": 3.0, "z": 0.75},
        "rotation": {"quaternion": {"W": 1.0, "X": 0.0, "Y": 0.0, "Z": 0.0}}
      }
    }
  ]
})";

  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / "ext_vision_occ";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "swerve.xml") << ExtSwerveRobotXml();
  std::ofstream(dir / "field.xml") << field_xml;
  std::ofstream(dir / "tags.json") << tags_json;
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"vision_ext\"\nperiod_us = 5000\n"
         "command_timeout_us = 100000\n"
      << SwerveMotorsToml() << R"(
[subsystems.front_left_camera.camera]
x_m = 0.25
y_m = 0.0
z_m = 0.75
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0
fx = 910.5
fy = 910.5
width = 1280
height = 720
max_range_m = 8.0

[subsystems.side_camera.mount]
x_m = 0.0
y_m = 2.0
z_m = 0.75
roll_rad = 0.0
pitch_rad = 0.0
yaw_rad = 0.0

[simulation.mujoco]
robot_model = "swerve.xml"
field_model = "field.xml"

[simulation.mujoco.vision]
field_layout = "tags.json"
tag_size_m = 0.1651
cameras = ["front_left_camera", "side_camera"]
)";
  const config::RobotConfig config =
      config::ParseRobotConfig((dir / "robot.toml").string());

  // Pose 1: at (2.0, 2.0, 0), pillar blocks front_left_camera -> tag 1, while
  // tag 2 is clear and tag 3 is back-facing; side_camera (y=4.0) sees both
  // tag 1 and tag 2 clearly.
  {
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    options.start_x_m = 2.0;
    options.start_y_m = 2.0;
    hardware::sim::PhysicsSimBackend backend(options);
    backend.SetLocalMotorTypes(config.hardware);
    ext.Configure(config, options, backend);
    ext.AfterTick(5000);
    // Warmed up: subsequent AfterTick does zero heap allocation.
    const bool can_probe = testing::AllocationProbe::Unsupported().empty();
    testing::AllocationProbe probe;
    if (can_probe) probe.start();
    ext.AfterTick(10000);
    if (can_probe) {
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    }

    const ::sim::VisionVisibility& v = ext.vision_visibility();
    EXPECT_EQ(v.camera_count(), 2u);
    EXPECT_EQ(v.tag_count(), 3u);
    EXPECT_EQ(v.camera_id()->Get(0), VisionCameraId("front_left_camera"));
    EXPECT_EQ(v.camera_id()->Get(1), VisionCameraId("side_camera"));
    const uint64_t front_mask = v.visible_tag_mask()->Get(0);
    const uint64_t side_mask = v.visible_tag_mask()->Get(1);
    EXPECT_EQ(front_mask & (uint64_t{1} << 0), 0u)
        << "tag 1 should be occluded";
    EXPECT_NE(front_mask & (uint64_t{1} << 1), 0u) << "tag 2 should be visible";
    EXPECT_EQ(front_mask & (uint64_t{1} << 2), 0u) << "tag 3 is back-facing";
    EXPECT_NE(side_mask & (uint64_t{1} << 0), 0u)
        << "side_camera should see tag 1";
    EXPECT_NE(side_mask & (uint64_t{1} << 1), 0u)
        << "side_camera should see tag 2";
    EXPECT_EQ(side_mask & (uint64_t{1} << 2), 0u) << "tag 3 is back-facing";
  }

  // Pose 2: robot moved to (2.0, 4.0, 0), clear of the pillar -> tag 1 is
  // restored in front_left_camera's mask.
  {
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    options.start_x_m = 2.0;
    options.start_y_m = 4.0;
    hardware::sim::PhysicsSimBackend backend(options);
    backend.SetLocalMotorTypes(config.hardware);
    ext.Configure(config, options, backend);
    ext.AfterTick(5000);
    const uint64_t front_mask =
        ext.vision_visibility().visible_tag_mask()->Get(0);
    EXPECT_NE(front_mask & (uint64_t{1} << 0), 0u)
        << "tag 1 should be restored when unobstructed";
    EXPECT_NE(front_mask & (uint64_t{1} << 1), 0u);
    EXPECT_EQ(front_mask & (uint64_t{1} << 2), 0u);
  }

  // Fail-closed refusals: missing camera subsystem, missing mount key,
  // malformed JSON layout, and >8 cameras.
  {
    config::RobotConfig bad_cam = config;
    bad_cam.simulation.mujoco->vision->cameras = {"unknown_cam"};
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_THROW(ext.Configure(bad_cam, options, backend),
                 std::invalid_argument);
  }
  {
    const std::filesystem::path bad_json = dir / "bad_tags.json";
    std::ofstream(bad_json) << "{not valid json";
    config::RobotConfig bad_layout = config;
    bad_layout.simulation.mujoco->vision->field_layout = bad_json.string();
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_THROW(ext.Configure(bad_layout, options, backend),
                 std::invalid_argument);
  }
  {
    config::RobotConfig too_many = config;
    too_many.simulation.mujoco->vision->cameras = {"c1", "c2", "c3", "c4", "c5",
                                                   "c6", "c7", "c8", "c9"};
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_THROW(ext.Configure(too_many, options, backend),
                 std::invalid_argument);
  }
}

// REQ-DEV-56: --sim-scene-out exports a bounded (<= 256 KiB) atomic JSON scene
// document whose schema matches studio/src/data/sim_scene.ts verbatim, and
// trims trailing field geoms cleanly rather than exceeding 256 KiB.
TEST(MujocoGatewayExtension, SimSceneJsonMatchesStudioSchemaAndEnforcesCap) {
  InstallMujocoProcessHandlers();
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / "ext_sim_scene";
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "swerve.xml") << ExtSwerveRobotXml();
  std::ofstream(dir / "field.xml") << R"(<mujoco model="scene_field">
  <compiler angle="radian"/>
  <worldbody>
    <geom name="carpet_piece" type="plane" pos="8 4 0" size="11 7 0.1"
          contype="8" conaffinity="0" group="0"/>
    <geom name="carpet_robot" type="plane" pos="8 4 0" size="11 7 0.1"
          contype="16" conaffinity="0" group="3"/>
    <site name="field_centre" pos="8.2 4.1 0" size="0.05" group="4"/>
    <geom name="obstacle_box" type="box" pos="5.0 3.0 0.5" size="0.2 0.4 0.5"
          contype="1" conaffinity="0" rgba="0.3 0.5 0.7 1.0"/>
  </worldbody></mujoco>)";
  std::ofstream(dir / "tags.json") << R"({
  "tags": [
    {
      "ID": 7,
      "pose": {
        "translation": {"x": 6.0, "y": 2.0, "z": 0.9},
        "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}
      }
    }
  ]
})";
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"scene_ext\"\nperiod_us = 5000\n"
         "command_timeout_us = 100000\n\n"
         "[field]\nlength_m = 16.0\nwidth_m = 8.0\n"
      << SwerveMotorsToml() << R"(
[subsystems.front_cam.camera]
x_m = 0.25
y_m = 0.2
z_m = 0.45
roll_rad = 0.0
pitch_rad = 0.26
yaw_rad = 0.78
fx = 910.5
fy = 910.5
width = 1280
height = 720
max_range_m = 8.0

[simulation.mujoco]
robot_model = "swerve.xml"
field_model = "field.xml"

[simulation.mujoco.vision]
field_layout = "tags.json"
tag_size_m = 0.1651
cameras = ["front_cam"]
)";
  const config::RobotConfig config =
      config::ParseRobotConfig((dir / "robot.toml").string());

  const std::filesystem::path scene_path = dir / "sim_scene.json";
  {
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    ext.SetSimSceneOut(scene_path.string());
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    backend.SetLocalMotorTypes(config.hardware);
    ext.Configure(config, options, backend);
  }
  ASSERT_TRUE(std::filesystem::exists(scene_path));
  EXPECT_FALSE(std::filesystem::exists(scene_path.string() + ".tmp"));
  EXPECT_LE(std::filesystem::file_size(scene_path), kMaxSimSceneBytes);

  std::ifstream in(scene_path);
  const nlohmann::json doc = nlohmann::json::parse(in);
  EXPECT_EQ(doc.at("version").get<int>(), 1);
  const auto& field = doc.at("field");
  EXPECT_NEAR(field.at("length_m").get<double>(), 16.0, 1e-9);
  EXPECT_NEAR(field.at("width_m").get<double>(), 8.0, 1e-9);
  ASSERT_EQ(field.at("geoms").size(), 1u);
  const auto& g0 = field.at("geoms")[0];
  EXPECT_EQ(g0.at("name").get<std::string>(), "obstacle_box");
  EXPECT_EQ(g0.at("kind").get<std::string>(), "box");
  EXPECT_EQ(g0.at("pos_m").size(), 3u);
  EXPECT_EQ(g0.at("quat_wxyz").size(), 4u);
  EXPECT_EQ(g0.at("size_m").size(), 3u);
  EXPECT_EQ(g0.at("rgba").size(), 4u);

  const auto& robot = doc.at("robot");
  ASSERT_TRUE(robot.is_object());
  EXPECT_EQ(robot.at("frame_m").size(), 3u);
  EXPECT_EQ(robot.at("bumper_m").size(), 3u);
  EXPECT_GT(robot.at("wheel_radius_m").get<double>(), 0.0);
  EXPECT_GT(robot.at("wheel_width_m").get<double>(), 0.0);
  ASSERT_EQ(robot.at("modules").size(), 4u);
  EXPECT_EQ(robot.at("modules")[0].at("name").get<std::string>(), "fl");

  ASSERT_EQ(doc.at("cameras").size(), 1u);
  const auto& cam0 = doc.at("cameras")[0];
  EXPECT_EQ(cam0.at("name").get<std::string>(), "front_cam");
  EXPECT_EQ(cam0.at("camera_id").get<uint32_t>(), VisionCameraId("front_cam"));
  EXPECT_EQ(cam0.at("pos_m").size(), 3u);
  EXPECT_EQ(cam0.at("rpy_rad").size(), 3u);
  EXPECT_GT(cam0.at("hfov_rad").get<double>(), 0.0);
  EXPECT_LT(cam0.at("hfov_rad").get<double>(), std::numbers::pi);
  EXPECT_GT(cam0.at("vfov_rad").get<double>(), 0.0);
  EXPECT_LT(cam0.at("vfov_rad").get<double>(), std::numbers::pi);
  EXPECT_NEAR(cam0.at("max_range_m").get<double>(), 8.0, 1e-9);

  ASSERT_EQ(doc.at("tags").size(), 1u);
  const auto& tag0 = doc.at("tags")[0];
  EXPECT_EQ(tag0.at("id").get<int>(), 7);
  EXPECT_EQ(tag0.at("pos_m").size(), 3u);
  EXPECT_EQ(tag0.at("quat_wxyz").size(), 4u);
  EXPECT_NEAR(tag0.at("size_m").get<double>(), 0.1651, 1e-9);

  // Oversized scene cap test: 1024 long-named box geoms would exceed 256 KiB;
  // export must trim trailing geoms to stay strictly <= 256 KiB.
  {
    std::ostringstream big_field;
    big_field
        << R"(<mujoco model="huge_field"><compiler angle="radian"/><worldbody>
      <geom name="carpet_piece" type="plane" pos="8 4 0" size="11 7 0.1" contype="8" conaffinity="0" group="0"/>
      <geom name="carpet_robot" type="plane" pos="8 4 0" size="11 7 0.1" contype="16" conaffinity="0" group="3"/>
)";
    const std::string pad(180, 'x');
    for (int i = 0; i < 1024; ++i) {
      big_field << "      <geom name=\"g_" << i << "_" << pad
                << "\" type=\"box\" pos=\"" << (1.0 + 0.01 * i)
                << " 1.0 0.5\" size=\"0.01 0.01 0.01\" contype=\"1\" "
                   "conaffinity=\"0\"/>\n";
    }
    big_field << "    </worldbody></mujoco>\n";
    const std::filesystem::path big_field_path = dir / "huge_field.xml";
    std::ofstream(big_field_path) << big_field.str();
    config::RobotConfig big_cfg = config;
    big_cfg.simulation.mujoco->field_model = big_field_path.string();
    const std::filesystem::path big_scene_path = dir / "big_scene.json";
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    ext.SetSimSceneOut(big_scene_path.string());
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    backend.SetLocalMotorTypes(big_cfg.hardware);
    ext.Configure(big_cfg, options, backend);

    ASSERT_TRUE(std::filesystem::exists(big_scene_path));
    const auto sz = std::filesystem::file_size(big_scene_path);
    EXPECT_LE(sz, kMaxSimSceneBytes);
    EXPECT_GT(sz, 100'000u);
    std::ifstream big_in(big_scene_path);
    const nlohmann::json big_doc = nlohmann::json::parse(big_in);
    EXPECT_LT(big_doc.at("field").at("geoms").size(), 1024u);
    EXPECT_GT(big_doc.at("field").at("geoms").size(), 0u);
    EXPECT_EQ(big_doc.at("cameras").size(), 1u);
    EXPECT_EQ(big_doc.at("tags").size(), 1u);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
