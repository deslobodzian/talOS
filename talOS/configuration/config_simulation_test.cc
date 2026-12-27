#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_test_support.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/config_wire.h"

namespace talos::config {
namespace {

constexpr std::string_view kSwerveDevices = R"(
[subsystems.drive.motors]
m_d0 = { can_id = 10 }
m_s0 = { can_id = 11 }
m_d1 = { can_id = 12 }
m_s1 = { can_id = 13 }
[subsystems.drive.sensors.imu]
type = "Pigeon2"
can_id = 20
)";

constexpr std::string_view kHardStopDevices = R"(
[subsystems.lift.motors]
m_lift = { can_id = 10 }
m_arm = { can_id = 11 }
m_wrist = { can_id = 12 }
[subsystems.lift.sensors.enc]
can_id = 20
)";

// A simulated home switch is bound in configuration, but only sim_gateway
// --physics reads it: the RoboRIO's config, and so its ConfigurationId, is
// the same with and without it, and a key that could not bind is refused
// naming the key and the input.
// REQ-DEV-10
TEST(ConfigTest, SimHomeSwitchKeysStayOffTheWireAndRefuseWhatCannotBind) {
  const std::string input = "[subsystems.test.digital_inputs.home]\ndio = 3\n";
  const auto plain = Parse(input);
  const auto with = Parse(input +
                          "sim_motor = \"m1\"\nsim_closed_at_rot = -0.1\n"
                          "sim_closed_above = true\nsim_closed_reads = true\n");
  const auto& sim = with.hardware.digital_inputs.at(0).sim_home_switch;
  EXPECT_EQ(sim.motor, "m1");
  EXPECT_EQ(sim.closed_at_rot, -0.1);
  EXPECT_TRUE(sim.closed_above);
  EXPECT_TRUE(sim.closed_reads);
  EXPECT_TRUE(
      plain.hardware.digital_inputs.at(0).sim_home_switch.motor.empty());
  ExpectOffWire(with, plain);

  for (const char* key : {"sim_closed_at_rot", "sim_closed_above"}) {
    const std::string value =
        std::string_view{key} == "sim_closed_at_rot" ? "0.0" : "true";
    ExpectRejectedNaming(input + std::string{key} + " = " + value + "\n",
                         {key, "home", "sim_motor"});
  }
  ExpectRejectedNaming(input + "sim_motor = \"m1\"\n",
                       {"sim_closed_at_rot", "home"});
  for (const char* value : {"nan", "inf"}) {
    ExpectRejectedNaming(
        input + "sim_motor = \"m1\"\nsim_closed_at_rot = " + value + "\n",
        {"sim_closed_at_rot", "home", "finite"});
  }
  // A motor of another subsystem, and a device that is no motor.
  ExpectRejectedNaming(input +
                           "sim_motor = \"m2\"\nsim_closed_at_rot = 0.0\n"
                           "[subsystems.other.motors.m2]\ncan_id = 2\n",
                       {"sim_motor", "m2", "home"});
  ExpectRejectedNaming(
      input + "sim_motor = \"home\"\nsim_closed_at_rot = 0.0\n",
      {"sim_motor", "'home'"});
}

// A digital input bound to a MuJoCo model sensor: only the MuJoCo gateway
// reads it, so the config the RoboRIO receives is the same bytes with and
// without it, and a binding that could not mean one thing is refused naming
// the key and the input.
// REQ-DEV-37
TEST(ConfigTest, SimSensorStaysOffTheWireAndExcludesSimMotor) {
  const std::string input = "[subsystems.test.digital_inputs.home]\ndio = 3\n";
  const auto plain = Parse(input);
  const auto with =
      Parse(input + "sim_sensor = \"beam\"\nsim_closed_reads = true\n");
  const auto& sim = with.hardware.digital_inputs.at(0).sim_sensor;
  EXPECT_EQ(sim.sensor, "beam");
  EXPECT_TRUE(sim.closed_reads);
  EXPECT_TRUE(with.hardware.digital_inputs.at(0).sim_home_switch.motor.empty());
  EXPECT_EQ(hardware::SerializeConfig(with.hardware),
            hardware::SerializeConfig(plain.hardware));
  ExpectOffWire(with, plain);

  struct Case {
    const char* body;
    std::vector<const char*> parts;
  };
  for (const auto& c : std::vector<Case>{
           {"sim_sensor = \"\"\n", {"sim_sensor", "home"}},
           {"sim_sensor = 1\n", {"sim_sensor", "home"}},
           {"sim_sensor = \"beam\"\nsim_motor = \"m1\"\n"
            "sim_closed_at_rot = 0.0\n",
            {"sim_sensor", "sim_motor", "home"}},
           {"sim_sensor = \"beam\"\nsim_closed_at_rot = 0.0\n",
            {"sim_closed_at_rot", "sim_motor", "home"}},
           {"sim_sensor = \"beam\"\nsim_closed_above = true\n",
            {"sim_closed_above", "sim_motor", "home"}},
           {"sim_closed_reads = true\n",
            {"sim_closed_reads", "sim_motor", "sim_sensor", "home"}},
       }) {
    SCOPED_TRACE(c.body);
    ExpectInvalidNamingRange([&] { static_cast<void>(Parse(input + c.body)); },
                             c.parts);
  }
}

// A CANrange bound to a MuJoCo rangefinder is off the wire too, and only a
// CANrange takes the key.
// REQ-DEV-37
TEST(ConfigTest, CanRangeSimSensorStaysOffTheWire) {
  const std::string range =
      "[subsystems.test.sensors.back]\ntype = \"CANrange\"\n"
      "bus = \"can_s2\"\ncan_id = 1\n";
  const auto plain = Parse(range);
  const auto with = Parse(range + "sim_sensor = \"back_ray\"\n");
  EXPECT_EQ(with.hardware.sensors.at(0).sim_sensor.sensor, "back_ray");
  EXPECT_EQ(hardware::SerializeConfig(with.hardware),
            hardware::SerializeConfig(plain.hardware));
  ExpectOffWire(with, plain);
  ExpectInvalidNamingRange(
      [&] { static_cast<void>(Parse(range + "sim_sensor = \"\"\n")); },
      std::vector<const char*>{"sim_sensor", "back"});
  ExpectInvalidNamingRange(
      [&] {
        static_cast<void>(
            Parse("[subsystems.test.sensors.enc]\ntype = \"CANcoder\"\n"
                  "can_id = 1\nsim_sensor = \"back_ray\"\n"));
      },
      std::vector<const char*>{"sim_sensor", "enc"});
}

// [simulation.mujoco] parses to resolved paths, against the include that sets
// the model, with robot.toml's field and seed (0, a valid seed) over the
// include's. (Which files the build lists is the shared cases' `files`,
// SharedResolutionCases.)
// REQ-DEV-37, REQ-DEV-40
TEST(ConfigTest, SimulationMujocoResolvesPathsAgainstTheFileThatSetsThem) {
  const std::string root =
      "talOS/configuration/testdata/accept_simulation_mujoco";
  const auto config = ParseRobotConfig(root + "/robot.toml");
  ASSERT_TRUE(config.simulation.mujoco.has_value());
  EXPECT_EQ(*config.simulation.mujoco,
            (SimulationMujocoConfig{
                .robot_model = root + "/base/mujoco/robot.xml",
                .robot_model_files = {root + "/base/mujoco/meshes/a.stl",
                                      root + "/base/mujoco/meshes/b.stl"},
                .field_model = root + "/field/arena.xml",
                .field_model_files = {root + "/field/asset.stl"},
                .seed = 0}));
  const auto& input = config.hardware.digital_inputs.at(0);
  EXPECT_EQ(input.sim_sensor.sensor, "intake_beam");
  EXPECT_TRUE(input.sim_sensor.closed_reads);

  // Child field_model = "" clears base's field_model and field_model_files.
  const std::string override_root =
      "talOS/configuration/testdata/accept_simulation_mujoco_override";
  const auto overridden = ParseRobotConfig(override_root + "/robot.toml");
  ASSERT_TRUE(overridden.simulation.mujoco.has_value());
  EXPECT_EQ(*overridden.simulation.mujoco,
            (SimulationMujocoConfig{
                .robot_model = override_root + "/mujoco/robot.xml",
                .field_model = "",
                .field_model_files = {}}));
}

// [simulation.mujoco] seed, the draws of a field's game rules: 1 when no file
// sets it, and the whole range of a TOML integer that is not negative.
// REQ-DEV-40
TEST_F(ManifestTest, SimulationMujocoSeedDefaultsToOneAndTakesTheFullRange) {
  Write("robot.xml", "<mujoco/>\n");
  const struct {
    const char* seed_line;
    std::uint64_t seed;
  } cases[] = {
      {"", 1},
      {"seed = 9223372036854775807\n", 9223372036854775807u},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.seed_line);
    Write("robot.toml", "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
                            std::string(c.seed_line) + std::string(kMotor));
    const auto config = ParseRobotConfig(Robot());
    ASSERT_TRUE(config.simulation.mujoco.has_value());
    EXPECT_EQ(config.simulation.mujoco->seed, c.seed);
  }
}

struct MujocoSleepingCase {
  const char* robot_line;  // robot.toml's, after robot_model
  const char* base;        // base.toml, included when set
  bool sleeping;
};

class SimulationMujocoSleepingTest
    : public ManifestTest,
      public ::testing::WithParamInterface<MujocoSleepingCase> {};

// [simulation.mujoco] sleeping: on by default when no file sets it, off when
// a file sets sleeping = false, and an include's value is kept unless
// robot.toml sets its own.
// REQ-DEV-37
TEST_P(SimulationMujocoSleepingTest, SleepingIsOnUnlessAFileSetsIt) {
  const auto& c = GetParam();
  Write("robot.xml", "<mujoco/>\n");
  if (c.base != nullptr) Write("base.toml", c.base);
  Write("robot.toml",
        std::string(c.base != nullptr ? "include = \"base.toml\"\n" : "") +
            "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
            c.robot_line + std::string(kMotor));
  const auto config = ParseRobotConfig(Robot());
  ASSERT_TRUE(config.simulation.mujoco.has_value());
  EXPECT_EQ(config.simulation.mujoco->sleeping, c.sleeping);
}

INSTANTIATE_TEST_SUITE_P(
    SleepingCases, SimulationMujocoSleepingTest,
    ::testing::Values(
        MujocoSleepingCase{"", nullptr, true},
        MujocoSleepingCase{"sleeping = true\n", nullptr, true},
        MujocoSleepingCase{"sleeping = false\n", nullptr, false},
        MujocoSleepingCase{"", "[simulation.mujoco]\nsleeping = false\n",
                           false},
        MujocoSleepingCase{"sleeping = true\n",
                           "[simulation.mujoco]\nsleeping = false\n", true},
        MujocoSleepingCase{"sleeping = false\n",
                           "[simulation.mujoco]\nsleeping = true\n", false}));

// Each refusal of [simulation.mujoco] names the key and the file that set it
// (an include's own name when the include set it).
// REQ-DEV-37, REQ-DEV-40
TEST_F(ManifestTest, SimulationMujocoRefusalsNameTheKeyAndFile) {
  Write("robot.xml", "<mujoco/>\n");
  Write("field.xml", "<mujoco/>\n");
  const std::string m = "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n";
  const std::string mf = m + "field_model = \"field.xml\"\n";
  ExpectOverlayRefusals({
      {m + "model = 1\n", nullptr, {"'model'", "robot.toml"}},
      {m + "field = \"arena\"\n", nullptr, {"'field'", "robot.toml"}},
      {"[simulation.mujoco]\nfield_model = \"field.xml\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = 1\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {m + "robot_model_files = \"robot.xml\"\n",
       nullptr,
       {"robot_model_files", "robot.toml"}},
      {m + "robot_model_files = [\"robot.xml\", 2]\n",
       nullptr,
       {"robot_model_files[1]", "robot.toml"}},
      // An absolute path to a file that exists.
      {"[simulation.mujoco]\nrobot_model = \"" +
           (dir_ / "robot.xml").generic_string() + "\"\n",
       nullptr,
       {"robot_model", "robot.toml"}},
      {"[simulation.mujoco]\nrobot_model = \"absent.xml\"\n",
       nullptr,
       {"robot_model", "absent.xml", "robot.toml"}},
      {m + "robot_model_files = [\"robot.xml\", \"absent.stl\"]\n",
       nullptr,
       {"robot_model_files[1]", "absent.stl", "robot.toml"}},
      {m + "field_model = 3\n", nullptr, {"field_model", "robot.toml"}},
      {m + "field_model = \"" + (dir_ / "field.xml").generic_string() + "\"\n",
       nullptr,
       {"field_model", "robot.toml"}},
      {m + "field_model = \"absent_field.xml\"\n",
       nullptr,
       {"field_model", "absent_field.xml", "robot.toml"}},
      {mf + "field_model_files = \"field.xml\"\n",
       nullptr,
       {"field_model_files", "robot.toml"}},
      {mf + "field_model_files = [\"field.xml\", 2]\n",
       nullptr,
       {"field_model_files[1]", "robot.toml"}},
      {mf + "field_model_files = [\"field.xml\", \"absent_field.stl\"]\n",
       nullptr,
       {"field_model_files[1]", "absent_field.stl", "robot.toml"}},
      {m + "field_model = \"\"\nfield_model_files = [\"field.xml\"]\n",
       nullptr,
       {"field_model_files", "robot.toml"}},
      {m + "seed = -1\n", nullptr, {"seed", "robot.toml"}},
      {m + "seed = 1.0\n", nullptr, {"seed", "robot.toml"}},
      {m + "seed = \"1\"\n", nullptr, {"seed", "robot.toml"}},
      // Past a TOML integer: the TOML parser refuses it, naming the file.
      {m + "seed = 9223372036854775808\n", nullptr, {"robot.toml"}},
      // An include's negative seed names the include.
      {"include = \"base.toml\"\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\nseed = -1\n",
       {"seed", "base.toml"}},
      {m + "sleeping = 1\n", nullptr, {"sleeping", "robot.toml"}},
      {m + "sleeping = \"true\"\n", nullptr, {"sleeping", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\nsleeping = 1\n",
       {"sleeping", "base.toml"}},
      {m + "pieces_every_ticks = -1\n",
       nullptr,
       {"pieces_every_ticks", "robot.toml"}},
      {m + "pieces_every_ticks = 3.0\n",
       nullptr,
       {"pieces_every_ticks", "robot.toml"}},
      {m + "pieces_every_ticks = \"3\"\n",
       nullptr,
       {"pieces_every_ticks", "robot.toml"}},
      {m + "pieces_every_ticks = true\n",
       nullptr,
       {"pieces_every_ticks", "robot.toml"}},
      {m + "pieces_every_ticks = 4294967296\n",
       nullptr,
       {"pieces_every_ticks", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "pieces_every_ticks = -1\n",
       {"pieces_every_ticks", "base.toml"}},
      {"[simulation]\nmujoco = 1\n",
       nullptr,
       {"[simulation.mujoco]", "robot.toml"}},
      // robot.toml sets field_model only; the include's model is missing.
      {"include = \"base.toml\"\n[simulation.mujoco]\nfield_model = \"\"\n",
       "[simulation.mujoco]\nrobot_model = \"absent.xml\"\n",
       {"robot_model", "absent.xml", "base.toml"}},
      // The file that sets robot_model sets its files: a list without a
      // model would travel with the include's model.
      {"include = \"base.toml\"\n[simulation.mujoco]\n"
       "robot_model_files = [\"robot.xml\"]\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n",
       {"robot_model_files", "robot.toml"}},
      // Same for field_model_files without a non-empty field_model in the same
      // file.
      {"include = \"base.toml\"\n[simulation.mujoco]\n"
       "field_model_files = [\"field.xml\"]\n",
       "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
       "field_model = \"field.xml\"\n",
       {"field_model_files", "robot.toml"}},
  });
}

// [simulation.mujoco] pieces_every_ticks defaults to 0 (automatic ~20 Hz) and
// accepts uint32 overrides including overlay inheritance.
TEST_F(ManifestTest, SimulationMujocoPiecesEveryTicksParsesAndInherits) {
  Write("robot.xml", "<mujoco/>\n");
  Write("robot.toml", "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
                          std::string(kMotor));
  EXPECT_EQ(ParseRobotConfig(Robot()).simulation.mujoco->pieces_every_ticks,
            0u);

  Write("base.toml",
        "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
        "pieces_every_ticks = 3\n");
  Write("robot.toml", "include = \"base.toml\"\n" + std::string(kMotor));
  EXPECT_EQ(ParseRobotConfig(Robot()).simulation.mujoco->pieces_every_ticks,
            3u);

  Write("robot.toml",
        "include = \"base.toml\"\n[simulation.mujoco]\n"
        "pieces_every_ticks = 0\n" +
            std::string(kMotor));
  EXPECT_EQ(ParseRobotConfig(Robot()).simulation.mujoco->pieces_every_ticks,
            0u);
}

struct StartPoseParseCase {
  const char* what;
  const char* robot;  // robot.toml before its subsystem
  const char* base;   // base.toml, which robot.toml includes when set
  std::optional<SimulationStartPose> pose;
};

class SimulationStartPoseParseTest
    : public ManifestTest,
      public ::testing::WithParamInterface<StartPoseParseCase> {};

// [simulation.start_pose]: unset when no file sets it (the gateway then
// starts at SimulationStartPose's 2, 2, 0); a file's whole pose, integers
// read as metres, over its include's; an include's when the file sets none.
// REQ-DEV-37
TEST_P(SimulationStartPoseParseTest, ParsesTheFileThatSetsIt) {
  EXPECT_EQ(SimulationStartPose{}, (SimulationStartPose{2.0, 2.0, 0.0}));
  const auto& c = GetParam();
  Write("robot.toml", std::string(c.robot) + std::string(kMotor));
  if (c.base != nullptr) Write("base.toml", c.base);
  EXPECT_EQ(ParseRobotConfig(Robot()).simulation.start_pose, c.pose);
}

INSTANTIATE_TEST_SUITE_P(
    StartPoseCases, SimulationStartPoseParseTest,
    ::testing::Values(
        StartPoseParseCase{"unset", "", nullptr, std::nullopt},
        StartPoseParseCase{"set",
                           "[simulation.start_pose]\nx_m = 1.907\ny_m = "
                           "5.302\nyaw_rad = -2.705\n",
                           nullptr, SimulationStartPose{1.907, 5.302, -2.705}},
        StartPoseParseCase{
            "integers",
            "[simulation.start_pose]\nx_m = 3\ny_m = 4\nyaw_rad = 0\n", nullptr,
            SimulationStartPose{3.0, 4.0, 0.0}},
        StartPoseParseCase{
            "over the include's",
            "include = \"base.toml\"\n[simulation.start_pose]\nx_m = 1.0\n"
            "y_m = 1.5\nyaw_rad = 0.5\n",
            "[simulation.start_pose]\nx_m = 9.0\ny_m = 9.0\nyaw_rad = 9.0\n",
            SimulationStartPose{1.0, 1.5, 0.5}},
        StartPoseParseCase{
            "the include's", "include = \"base.toml\"\n",
            "[simulation.start_pose]\nx_m = 9.0\ny_m = 3.0\nyaw_rad = 1.0\n",
            SimulationStartPose{9.0, 3.0, 1.0}}));

// Each refusal of [simulation.start_pose] names the key and the file that set
// it (an include's own name when the include set it; "config" for a parsed
// string): not a table, an unknown or missing key, or a value that is not a
// finite number.
// REQ-DEV-37
TEST_F(ManifestTest, SimulationStartPoseRefusalsNameTheKeyAndFile) {
  const std::string pose = "[simulation.start_pose]\n";
  ExpectOverlayRefusals({
      {"[simulation]\nstart_pose = [1.0, 2.0, 0.0]\n",
       nullptr,
       {"[simulation.start_pose]", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\nyaw_rad = 0.0\nz_m = 0.0\n",
       nullptr,
       {"'z_m'", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\n", nullptr, {"yaw_rad", "robot.toml"}},
      {pose + "x_m = \"1.0\"\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = true\nyaw_rad = 0.0\n",
       nullptr,
       {"y_m", "robot.toml"}},
      {pose + "x_m = nan\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "finite", "robot.toml"}},
      {pose + "x_m = 1.0\ny_m = 1.0\nyaw_rad = -inf\n",
       nullptr,
       {"yaw_rad", "finite", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[simulation.start_pose]\nx_m = 1.0\ny_m = inf\nyaw_rad = 0.0\n",
       {"y_m", "base.toml"}},
  });
  // A parsed string names "config".
  ExpectRejectedNaming("[simulation.start_pose]\nx_m = 1.0\ny_m = 1.0\n",
                       "config: [simulation.start_pose]");
}

// REQ-DEV-05, REQ-DEV-23: [simulation] configures physics wheel radius and
// swerve module placement, defaults when omitted, and stays off the hardware
// wire (ConfigurationId unchanged).
TEST(ConfigTest, SimulationTableParsesDefaultsAndStaysOffWire) {
  const auto plain = Parse(kSwerveDevices);
  EXPECT_DOUBLE_EQ(plain.simulation.wheel_radius_m, 0.0508);
  EXPECT_TRUE(plain.simulation.swerve_modules.empty());

  const auto with_sim = Parse(std::string(kSwerveDevices) + R"(
[simulation]
wheel_radius_m = 0.06
[[simulation.swerve_modules]]
drive = "m_d0"
steer = "m_s0"
x_m = 0.40
y_m = 0.25
[[simulation.swerve_modules]]
drive = "m_d1"
steer = "m_s1"
x_m = -0.40
y_m = -0.25
)");
  EXPECT_DOUBLE_EQ(with_sim.simulation.wheel_radius_m, 0.06);
  ASSERT_EQ(with_sim.simulation.swerve_modules.size(), 2u);
  EXPECT_EQ(with_sim.simulation.swerve_modules[0],
            (SimulationSwerveModule{"m_d0", "m_s0", 0.40, 0.25}));
  EXPECT_EQ(with_sim.simulation.swerve_modules[1],
            (SimulationSwerveModule{"m_d1", "m_s1", -0.40, -0.25}));
  ExpectOffWire(with_sim, plain);
}

class SimulationSwerveRejectionTest
    : public ::testing::TestWithParam<std::string_view> {};

// REQ-DEV-05, REQ-DEV-23: [simulation] and [[simulation.swerve_modules]]
// reject invalid table shapes, keys, values, or motor refs.
TEST_P(SimulationSwerveRejectionTest, RejectsInvalidEntry) {
  ExpectRejected(std::string(kSwerveDevices) + std::string(GetParam()));
}

INSTANTIATE_TEST_SUITE_P(
    InvalidSimulationSwerve, SimulationSwerveRejectionTest,
    ::testing::Values(
        // Invalid [simulation] table shapes, keys and wheel_radius_m values.
        "simulation = 1\n", "[simulation]\nunknown = 1\n",
        "[simulation]\nwheel_radius_m = 0.0\n",
        "[simulation]\nwheel_radius_m = -0.05\n",
        "[simulation]\nwheel_radius_m = nan\n",
        "[simulation]\nwheel_radius_m = inf\n",
        "[simulation]\nwheel_radius_m = -inf\n",
        "[simulation]\nwheel_radius_m = \"0.05\"\n",
        "[simulation]\nswerve_modules = {}\n",
        "[simulation]\nswerve_modules = [1]\n",
        // Unknown key.
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\nz_m = 0\n",
        // Missing required keys.
        "[[simulation.swerve_modules]]\n"
        "steer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nx_m = 0.3\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\n",
        // Empty motor names.
        "[[simulation.swerve_modules]]\n"
        "drive = \"\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"\"\nx_m = 0.3\ny_m = 0.3\n",
        // Non-finite or zero coordinates.
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = nan\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = inf\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.0\ny_m = 0.0\n",
        // Unknown motor or non-motor device.
        "[[simulation.swerve_modules]]\n"
        "drive = \"missing\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"imu\"\nx_m = 0.3\ny_m = 0.3\n",
        // Same motor as drive and steer, or reused across modules.
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_d0\"\nx_m = 0.3\ny_m = 0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n"
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s1\"\nx_m = -0.3\ny_m = -0.3\n",
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_d0\"\nsteer = \"m_s0\"\nx_m = 0.3\ny_m = 0.3\n"
        "[[simulation.swerve_modules]]\n"
        "drive = \"m_s0\"\nsteer = \"m_s1\"\nx_m = -0.3\ny_m = -0.3\n"));

TEST_F(ManifestTest, SimulationTableMergesAcrossIncludeOverlays) {
  Write("robot.toml", R"(
[robot]
period_us = 5000

[simulation]
wheel_radius_m = 0.055

[[simulation.swerve_modules]]
drive = "d0"
steer = "s0"
x_m = 0.35
y_m = 0.25

[subsystems.drive.motors]
d0 = { can_id = 1 }
s0 = { can_id = 2 }
d1 = { can_id = 3 }
s1 = { can_id = 4 }
)");
  // Overlay overrides only wheel_radius_m and inherits swerve_modules.
  Write("override_radius.toml", R"(
include = "robot.toml"

[simulation]
wheel_radius_m = 0.065
)");
  const auto radius_only =
      ParseRobotConfig((dir_ / "override_radius.toml").string());
  EXPECT_DOUBLE_EQ(radius_only.simulation.wheel_radius_m, 0.065);
  ASSERT_EQ(radius_only.simulation.swerve_modules.size(), 1u);
  EXPECT_EQ(radius_only.simulation.swerve_modules[0],
            (SimulationSwerveModule{"d0", "s0", 0.35, 0.25}));

  // Overlay replaces swerve_modules while inheriting wheel_radius_m.
  Write("override_modules.toml", R"(
include = "robot.toml"

[[simulation.swerve_modules]]
drive = "d1"
steer = "s1"
x_m = -0.40
y_m = -0.20
)");
  const auto modules_only =
      ParseRobotConfig((dir_ / "override_modules.toml").string());
  EXPECT_DOUBLE_EQ(modules_only.simulation.wheel_radius_m, 0.055);
  ASSERT_EQ(modules_only.simulation.swerve_modules.size(), 1u);
  EXPECT_EQ(modules_only.simulation.swerve_modules[0],
            (SimulationSwerveModule{"d1", "s1", -0.40, -0.20}));
}

// REQ-DEV-10: [[simulation.hard_stops]] configures physical end-of-travel
// bounds per motor off the hardware wire (ConfigurationId unchanged) and
// rejects follower motors naming both follower and master.
TEST(ConfigTest, SimulationHardStopsParseStayOffWireAndRejectFollower) {
  const auto plain = Parse(kHardStopDevices);
  EXPECT_TRUE(plain.simulation.hard_stops.empty());

  const auto with_stops = Parse(std::string(kHardStopDevices) + R"(
[simulation]
[[simulation.hard_stops]]
motor = "m_lift"
min_rot = -0.3
max_rot = 5.0
[[simulation.hard_stops]]
motor = "m_arm"
min_rot = 0.0
[[simulation.hard_stops]]
motor = "m_wrist"
max_rot = 1.5
)");
  ASSERT_EQ(with_stops.simulation.hard_stops.size(), 3u);
  EXPECT_EQ(with_stops.simulation.hard_stops[0],
            (SimulationHardStop{"m_lift", -0.3, 5.0}));
  EXPECT_EQ(with_stops.simulation.hard_stops[1],
            (SimulationHardStop{"m_arm", 0.0, std::nullopt}));
  EXPECT_EQ(with_stops.simulation.hard_stops[2],
            (SimulationHardStop{"m_wrist", std::nullopt, 1.5}));
  ExpectOffWire(with_stops, plain);

  // A hard stop targeting a follower motor is refused, naming both follower and
  // master so the user configures the stop on the master instead.
  ExpectRejectedNaming(
      std::string(kHardStopDevices) +
          "[subsystems.lift.motors.m_follower]\ncan_id = 13\n"
          "follow = \"m_lift\"\n"
          "[[simulation.hard_stops]]\nmotor = \"m_follower\"\nmin_rot = 0.0\n",
      {"m_follower", "m_lift"});
}

class SimulationHardStopRejectionTest
    : public ::testing::TestWithParam<std::string_view> {};

// REQ-DEV-10: [[simulation.hard_stops]] rejects invalid shapes, bounds,
// unknown keys, unknown/non-motor devices, and duplicate motors.
TEST_P(SimulationHardStopRejectionTest, RejectsInvalidHardStop) {
  ExpectRejected(std::string(kHardStopDevices) + std::string(GetParam()));
}

INSTANTIATE_TEST_SUITE_P(
    InvalidHardStops, SimulationHardStopRejectionTest,
    ::testing::Values(
        "[simulation]\nhard_stops = {}\n", "[simulation]\nhard_stops = [1]\n",
        // Unknown key.
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 0.0\n"
        "extra = 1\n",
        // Missing or empty motor.
        "[[simulation.hard_stops]]\nmin_rot = 0.0\n",
        "[[simulation.hard_stops]]\nmotor = \"\"\nmin_rot = 0.0\n",
        // Neither min_rot nor max_rot set.
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\n",
        // Non-finite bounds or wrong type.
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = nan\n",
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmax_rot = inf\n",
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = \"0\"\n",
        // min_rot >= max_rot.
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 1.0\n"
        "max_rot = 1.0\n",
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 2.0\n"
        "max_rot = 1.0\n",
        // Unknown motor or non-motor device.
        "[[simulation.hard_stops]]\nmotor = \"missing\"\nmin_rot = 0.0\n",
        "[[simulation.hard_stops]]\nmotor = \"enc\"\nmin_rot = 0.0\n",
        // Duplicate motor.
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmin_rot = 0.0\n"
        "[[simulation.hard_stops]]\nmotor = \"m_lift\"\nmax_rot = 2.0\n"));

// REQ-CONTRACT-17, REQ-DEV-10, REQ-DEV-55: [simulation.battery] defaults to
// unset when omitted, applies default battery parameters when present, stays
// off the hardware wire (ConfigurationId unchanged), and rejects invalid
// shapes, keys, types, and voltage/resistance/current/hysteresis bounds.
TEST(ConfigTest, SimulationBatteryParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.battery, std::nullopt);

  const auto empty_table = Parse("[simulation.battery]\n");
  ASSERT_TRUE(empty_table.simulation.battery.has_value());
  EXPECT_EQ(*empty_table.simulation.battery,
            (SimulationBatteryConfig{12.8, 0.0, 0.0, 6.75, false, 7.5}));
  ExpectOffWire(empty_table, plain);

  const auto custom = Parse(R"(
[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.018
base_current_a = 2.5
brownout_voltage_v = 6.5
)");
  ASSERT_TRUE(custom.simulation.battery.has_value());
  EXPECT_EQ(*custom.simulation.battery,
            (SimulationBatteryConfig{12.6, 0.018, 2.5, 6.5, false, 7.25}));
  ExpectOffWire(custom, plain);

  // Boundary values: nominal_voltage_v == 16.0 and zeros for resistance,
  // base current, and brownout voltage are valid.
  const auto bounds = Parse(R"(
[simulation.battery]
nominal_voltage_v = 16.0
internal_resistance_ohm = 0.0
base_current_a = 0.0
brownout_voltage_v = 0.0
)");
  ASSERT_TRUE(bounds.simulation.battery.has_value());
  EXPECT_EQ(*bounds.simulation.battery,
            (SimulationBatteryConfig{16.0, 0.0, 0.0, 0.0, false, 0.75}));

  // Opt-in brownout_disables_outputs and explicit brownout_recovery_voltage_v
  // stay off the hardware wire.
  const auto hysteresis = Parse(R"(
[simulation.battery]
brownout_voltage_v = 6.5
brownout_disables_outputs = true
brownout_recovery_voltage_v = 7.8
)");
  ASSERT_TRUE(hysteresis.simulation.battery.has_value());
  EXPECT_EQ(*hysteresis.simulation.battery,
            (SimulationBatteryConfig{12.8, 0.0, 0.0, 6.5, true, 7.8}));
  ExpectOffWire(hysteresis, plain);

  for (const std::string_view bad :
       {"[simulation]\nbattery = 1\n", "[simulation]\nbattery = []\n",
        "[simulation.battery]\nunknown = 1\n",
        "[simulation.battery]\nnominal_voltage_v = 12.0\n"
        "brownout_voltage_v = 12.0\n"}) {
    ExpectRejected(bad);
  }
  constexpr std::string_view kBatt = "[simulation.battery]\n";
  ExpectKeyBadValues(kBatt, "nominal_voltage_v",
                     {"0.0", "-1.0", "16.01", "6.75", "6.0", "nan", "inf",
                      "-inf", "\"12.8\"", "true"});
  ExpectKeyBadValues(kBatt, "internal_resistance_ohm",
                     {"-0.001", "nan", "inf", "-inf", "\"0.02\"", "false"});
  ExpectKeyBadValues(kBatt, "base_current_a",
                     {"-0.1", "nan", "inf", "-inf", "\"1.5\"", "true"});
  ExpectKeyBadValues(
      kBatt, "brownout_voltage_v",
      {"-0.1", "12.8", "13.0", "nan", "inf", "-inf", "\"6.75\"", "true"});
  ExpectKeyBadValues(kBatt, "brownout_disables_outputs", {"\"true\"", "1"});
  ExpectKeyBadValues(kBatt, "brownout_recovery_voltage_v",
                     {"6.75", "6.5", "nan", "inf", "-inf", "\"7.5\"", "true"});
}

// REQ-CONTRACT-17, REQ-DEV-10: [simulation.chassis] defaults to unset when
// omitted, requires positive finite mass_kg when present, stays off the
// hardware wire (ConfigurationId unchanged), and rejects invalid shapes, keys,
// types, and non-positive or non-finite values.
TEST(ConfigTest, SimulationChassisParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.chassis, std::nullopt);

  const auto minimal = Parse("[simulation.chassis]\nmass_kg = 52.0\n");
  ASSERT_TRUE(minimal.simulation.chassis.has_value());
  EXPECT_EQ(*minimal.simulation.chassis,
            (SimulationChassisConfig{52.0, std::nullopt, std::nullopt}));
  ExpectOffWire(minimal, plain);

  const auto full = Parse(R"(
[simulation.chassis]
mass_kg = 54.5
moment_of_inertia_kg_m2 = 6.2
traction_coefficient = 1.15
cg_height_m = 0.25
length_m = 0.753
width_m = 0.905
)");
  ASSERT_TRUE(full.simulation.chassis.has_value());
  EXPECT_EQ(*full.simulation.chassis,
            (SimulationChassisConfig{54.5, 6.2, 1.15, 0.25, 0.753, 0.905}));
  ExpectOffWire(full, plain);

  const auto zero_cg =
      Parse("[simulation.chassis]\nmass_kg = 52.0\ncg_height_m = 0.0\n");
  ASSERT_TRUE(zero_cg.simulation.chassis.has_value());
  EXPECT_EQ(zero_cg.simulation.chassis->cg_height_m, 0.0);

  for (const std::string_view bad :
       {"[simulation]\nchassis = 1\n", "[simulation]\nchassis = []\n",
        "[simulation.chassis]\n",
        "[simulation.chassis]\ntraction_coefficient = 1.1\n",
        "[simulation.chassis]\nmass_kg = 50.0\nunknown = 1\n"}) {
    ExpectRejected(bad);
  }
  ExpectKeyBadValues("[simulation.chassis]\n", "mass_kg",
                     {"0.0", "-5.0", "nan", "inf", "-inf", "\"50\"", "true"});
  constexpr std::string_view kWithMass =
      "[simulation.chassis]\nmass_kg = 50.0\n";
  ExpectKeyBadValues(kWithMass, "moment_of_inertia_kg_m2",
                     {"0.0", "-1.0", "nan", "inf", "-inf", "\"6.0\"", "false"});
  ExpectKeyBadValues(kWithMass, "traction_coefficient",
                     {"0.0", "-0.5", "nan", "inf", "-inf", "\"1.1\"", "true"});
  ExpectKeyBadValues(kWithMass, "cg_height_m",
                     {"-0.1", "nan", "inf", "-inf", "\"0.25\"", "true"});
  ExpectKeyBadValues(kWithMass, "length_m",
                     {"0.0", "-0.8", "nan", "inf", "-inf", "\"0.8\"", "true"});
  ExpectKeyBadValues(kWithMass, "width_m",
                     {"0.0", "-0.9", "nan", "inf", "-inf", "\"0.9\"", "false"});
}

// REQ-CONTRACT-17, REQ-DEV-10: [[simulation.mechanisms]] configures per-motor
// mechanism inertia and losses off the hardware wire (ConfigurationId
// unchanged) and rejects invalid shapes, keys, types, bounds, unknown/non-motor
// devices, duplicate motors, and follower motors.
TEST(ConfigTest, SimulationMechanismsParseStayOffWireAndValidate) {
  const std::string devices = R"(
[subsystems.shooter.motors]
m_roller = { can_id = 10 }
m_flywheel = { can_id = 11 }
[subsystems.shooter.sensors.enc]
can_id = 20
)";
  const auto plain = Parse(devices);
  EXPECT_TRUE(plain.simulation.mechanisms.empty());

  const auto with_mechs = Parse(devices + R"(
[[simulation.mechanisms]]
motor = "m_roller"
inertia_kg_m2 = 0.02

[[simulation.mechanisms]]
motor = "m_flywheel"
inertia_kg_m2 = 0.08
load = "flywheel"
viscous_damping_nm_per_radps = 0.005
static_friction_nm = 0.04
)");
  ASSERT_EQ(with_mechs.simulation.mechanisms.size(), 2u);
  EXPECT_EQ(with_mechs.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m_roller", 0.02,
                                       SimulationLoadKind::kRoller, 0.0, 0.0}));
  EXPECT_EQ(
      with_mechs.simulation.mechanisms[1],
      (SimulationMechanismConfig{"m_flywheel", 0.08,
                                 SimulationLoadKind::kFlywheel, 0.005, 0.04}));
  ExpectOffWire(with_mechs, plain);

  // Explicit "roller" and explicit zero damping/friction are accepted.
  const auto explicit_defaults = Parse(devices + R"(
[[simulation.mechanisms]]
motor = "m_roller"
inertia_kg_m2 = 0.01
load = "roller"
viscous_damping_nm_per_radps = 0.0
static_friction_nm = 0.0
)");
  ASSERT_EQ(explicit_defaults.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(explicit_defaults.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m_roller", 0.01,
                                       SimulationLoadKind::kRoller, 0.0, 0.0}));

  for (const std::string_view bad : {
           "[simulation]\nmechanisms = {}\n",
           "[simulation]\nmechanisms = [1]\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\nextra = 1\n",
           "[[simulation.mechanisms]]\ninertia_kg_m2 = 0.02\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n",
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.02\n"
           "[[simulation.mechanisms]]\nmotor = \"m_roller\"\n"
           "inertia_kg_m2 = 0.05\n",
       }) {
    SCOPED_TRACE(bad);
    ExpectRejected(devices + std::string{bad});
  }
  const std::string mech_hdr = devices + "[[simulation.mechanisms]]\n";
  ExpectKeyBadValues(mech_hdr + "inertia_kg_m2 = 0.02\n", "motor",
                     {"\"\"", "1", "\"missing\"", "\"enc\""});
  ExpectKeyBadValues(
      mech_hdr + "motor = \"m_roller\"\n", "inertia_kg_m2",
      {"0.0", "-0.02", "nan", "inf", "-inf", "\"0.02\"", "true"});
  const std::string mech_base =
      mech_hdr + "motor = \"m_roller\"\ninertia_kg_m2 = 0.02\n";
  ExpectKeyBadValues(mech_base, "load", {"\"arm\"", "\"\"", "1"});
  ExpectKeyBadValues(mech_base, "viscous_damping_nm_per_radps",
                     {"-0.01", "nan", "inf", "\"0\""});
  ExpectKeyBadValues(mech_base, "static_friction_nm",
                     {"-0.01", "nan", "-inf", "false"});

  // A mechanism targeting a follower motor is refused, naming both follower
  // and master so the user configures it on the master instead.
  ExpectRejectedNaming(
      devices +
          "[subsystems.shooter.motors.m_follower]\ncan_id = 12\n"
          "follow = \"m_flywheel\"\n"
          "[[simulation.mechanisms]]\nmotor = \"m_follower\"\n"
          "inertia_kg_m2 = 0.05\n",
      {"m_follower", "m_flywheel"});
}

// REQ-CONTRACT-17, REQ-DEV-10: [simulation.battery] and [simulation.chassis]
// merge key-by-key across include overlays while [[simulation.mechanisms]]
// replaces the base list.
TEST_F(ManifestTest,
       SimulationBatteryChassisAndMechanismsMergeAcrossIncludeOverlays) {
  Write("robot.toml", R"(
[robot]
period_us = 5000

[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.02
base_current_a = 1.5
brownout_voltage_v = 6.5

[simulation.chassis]
mass_kg = 54.0
moment_of_inertia_kg_m2 = 6.0
traction_coefficient = 1.1

[[simulation.mechanisms]]
motor = "m0"
inertia_kg_m2 = 0.03
load = "roller"

[subsystems.mech.motors]
m0 = { can_id = 1 }
m1 = { can_id = 2 }
)");

  Write("override_tables.toml", R"(
include = "robot.toml"

[simulation.battery]
nominal_voltage_v = 12.0

[simulation.chassis]
traction_coefficient = 0.9
)");
  const auto tables_only =
      ParseRobotConfig((dir_ / "override_tables.toml").string());
  ASSERT_TRUE(tables_only.simulation.battery.has_value());
  EXPECT_EQ(*tables_only.simulation.battery,
            (SimulationBatteryConfig{12.0, 0.02, 1.5, 6.5, false, 7.25}));
  ASSERT_TRUE(tables_only.simulation.chassis.has_value());
  EXPECT_EQ(*tables_only.simulation.chassis,
            (SimulationChassisConfig{54.0, 6.0, 0.9}));
  ASSERT_EQ(tables_only.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(tables_only.simulation.mechanisms[0],
            (SimulationMechanismConfig{"m0", 0.03, SimulationLoadKind::kRoller,
                                       0.0, 0.0}));

  Write("override_mechanisms.toml", R"(
include = "robot.toml"

[[simulation.mechanisms]]
motor = "m1"
inertia_kg_m2 = 0.09
load = "flywheel"
viscous_damping_nm_per_radps = 0.01
static_friction_nm = 0.02
)");
  const auto mechs_only =
      ParseRobotConfig((dir_ / "override_mechanisms.toml").string());
  ASSERT_TRUE(mechs_only.simulation.battery.has_value());
  EXPECT_EQ(*mechs_only.simulation.battery,
            (SimulationBatteryConfig{12.6, 0.02, 1.5, 6.5, false, 7.25}));
  ASSERT_TRUE(mechs_only.simulation.chassis.has_value());
  EXPECT_EQ(*mechs_only.simulation.chassis,
            (SimulationChassisConfig{54.0, 6.0, 1.1}));
  ASSERT_EQ(mechs_only.simulation.mechanisms.size(), 1u);
  EXPECT_EQ(mechs_only.simulation.mechanisms[0],
            (SimulationMechanismConfig{
                "m1", 0.09, SimulationLoadKind::kFlywheel, 0.01, 0.02}));
}

// REQ-DEV-37, REQ-CONTRACT-17: [simulation.mujoco] robot_model and
// robot_model_files refuse '..' path traversal, embedded NUL bytes, and
// absolute paths (both in files and in string-parsed configs).
TEST_F(ManifestTest,
       SimulationMujocoRejectsPathTraversalAbsoluteStringAndNulPaths) {
  std::filesystem::create_directories(dir_ / "sub" / "nested");
  Write("outside.xml", "<mujoco/>\n");
  Write("outside.stl", "solid\n");
  Write("sub/robot.xml", "<mujoco/>\n");

  const std::string m = "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n";
  const std::string mf = m + "field_model = \"robot.xml\"\n";
  const struct {
    const char* name;
    std::string content;
    std::vector<const char*> parts;
  } cases[] = {
      {"robot_model parent traversal",
       "[simulation.mujoco]\nrobot_model = \"../outside.xml\"\n",
       {"robot_model", "sub/robot.toml"}},
      {"robot_model interior parent traversal",
       "[simulation.mujoco]\nrobot_model = \"nested/../robot.xml\"\n",
       {"robot_model", "sub/robot.toml"}},
      {"robot_model_files parent traversal",
       m + "robot_model_files = [\"../outside.stl\"]\n",
       {"robot_model_files[0]", "sub/robot.toml"}},
      {"robot_model_files interior traversal",
       m + "robot_model_files = [\"nested/../../outside.stl\"]\n",
       {"robot_model_files[0]", "sub/robot.toml"}},
      {"robot_model NUL byte",
       "[simulation.mujoco]\nrobot_model = \"robot\\u0000.xml\"\n",
       {"robot_model", "NUL"}},
      {"robot_model_files NUL byte",
       m + "robot_model_files = [\"mesh\\u0000.stl\"]\n",
       {"robot_model_files[0]", "NUL"}},
      {"field_model parent traversal",
       m + "field_model = \"../outside.xml\"\n",
       {"field_model", "sub/robot.toml"}},
      {"field_model_files parent traversal",
       mf + "field_model_files = [\"../outside.stl\"]\n",
       {"field_model_files[0]", "sub/robot.toml"}},
      {"field_model NUL byte",
       m + "field_model = \"field\\u0000.xml\"\n",
       {"field_model", "NUL"}},
      {"field_model_files NUL byte",
       mf + "field_model_files = [\"asset\\u0000.stl\"]\n",
       {"field_model_files[0]", "NUL"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    Write("sub/robot.toml", c.content + std::string(kMotor));
    ExpectInvalidNamingRange(
        [&] { static_cast<void>(ParseFile("sub/robot.toml")); }, c.parts);
  }

  // String-parsed configs also refuse absolute paths and '..' traversal in
  // [simulation.mujoco].
  const std::string abs_model = (dir_ / "outside.xml").generic_string();
  for (const auto& [toml_body, key] : {
           std::pair{
               "[simulation.mujoco]\nrobot_model = \"" + abs_model + "\"\n",
               "robot_model"},
           std::pair{std::string("[simulation.mujoco]\n"
                                 "robot_model = \"../outside.xml\"\n"),
                     "robot_model"},
           std::pair{m + "robot_model_files = [\"../outside.stl\"]\n",
                     "robot_model_files[0]"},
           std::pair{m + "field_model = \"" + abs_model + "\"\n",
                     "field_model"},
           std::pair{m + "field_model = \"../outside.xml\"\n", "field_model"},
           std::pair{mf + "field_model_files = [\"../outside.stl\"]\n",
                     "field_model_files[0]"},
       }) {
    ExpectRejectedNaming(toml_body, {"config: [simulation.mujoco]", key});
  }
}

// REQ-DEV-55: [simulation.noise] defaults to unset when omitted, parses all
// zeroed defaults when empty, stays off the hardware wire (ConfigurationId
// unchanged), and fails closed on unknown keys, negative/non-finite/overflow
// values, and wrong types.
TEST(ConfigTest, SimulationNoiseParsesDefaultsStaysOffWireAndValidates) {
  const auto plain = Parse("");
  EXPECT_EQ(plain.simulation.noise, std::nullopt);

  const auto empty_table = Parse("[simulation.noise]\n");
  ASSERT_TRUE(empty_table.simulation.noise.has_value());
  EXPECT_EQ(*empty_table.simulation.noise,
            (SimulationNoiseConfig{0, 0, 0.0, 0.0, 0.0, 0.0}));
  ExpectOffWire(empty_table, plain);

  const auto custom = Parse(R"(
[simulation.noise]
seed = 123456789
can_status_jitter_us = 1500
gyro_rate_noise_radps = 0.004
gyro_bias_walk_radps_per_sqrt_s = 0.0005
encoder_position_noise_rot = 0.0002
encoder_velocity_noise_rps = 0.01
)");
  ASSERT_TRUE(custom.simulation.noise.has_value());
  EXPECT_EQ(
      *custom.simulation.noise,
      (SimulationNoiseConfig{123456789u, 1500u, 0.004, 0.0005, 0.0002, 0.01}));
  ExpectOffWire(custom, plain);

  ExpectRejected("[simulation]\nnoise = 1\n");
  ExpectRejected("[simulation.noise]\nunknown = 1\n");
  constexpr std::string_view kNoise = "[simulation.noise]\n";
  ExpectKeyBadValues(kNoise, "seed", {"-1", "1.5", "\"1\""});
  ExpectKeyBadValues(kNoise, "can_status_jitter_us",
                     {"-1", "4294967296", "1.5", "\"100\""});
  ExpectKeyBadValues(kNoise, "gyro_rate_noise_radps",
                     {"-0.01", "nan", "inf", "\"0.1\""});
  ExpectKeyBadValues(kNoise, "gyro_bias_walk_radps_per_sqrt_s",
                     {"-0.01", "nan", "inf"});
  ExpectKeyBadValues(kNoise, "encoder_position_noise_rot",
                     {"-0.001", "nan", "inf"});
  ExpectKeyBadValues(kNoise, "encoder_velocity_noise_rps",
                     {"-0.001", "nan", "inf"});
}

// REQ-DEV-54: [simulation.mujoco.vision] resolves field_layout relative to the
// setting config file, registers it with ResolveRobotConfig's data callback
// (CONFIG_FILES manifest tracking), merges cleanly across include overlays,
// defaults tag_size_m to 0.1651, and fails closed on invalid paths, sizes, or
// camera subsystem names.
TEST_F(ManifestTest, SimulationMujocoVisionResolvesTracksAndValidates) {
  std::filesystem::create_directories(dir_ / "models");
  std::filesystem::create_directories(dir_ / "vision");
  Write("models/robot.xml", "<mujoco/>");
  Write("vision/field_tags.json", "{\"tags\":[]}");

  Write("base.toml", R"(
[simulation.mujoco]
robot_model = "models/robot.xml"

[simulation.mujoco.vision]
field_layout = "vision/field_tags.json"
cameras = ["front_camera", "rear_camera"]

[subsystems.arm.motors.m]
can_id = 1
)");

  std::vector<std::pair<std::string, std::string>> tracked_files;
  const toml::table resolved = ResolveRobotConfig(
      (dir_ / "base.toml").string(), detail::ParseTomlFile,
      [&](const std::string& path, const std::string& label) {
        tracked_files.emplace_back(path, label);
      });
  const RobotConfig base_cfg = ParseRobotConfigTable(resolved);
  ASSERT_TRUE(base_cfg.simulation.mujoco.has_value());
  ASSERT_TRUE(base_cfg.simulation.mujoco->vision.has_value());
  const auto& v = *base_cfg.simulation.mujoco->vision;
  const std::string expected_layout =
      (dir_ / "vision/field_tags.json").lexically_normal().string();
  EXPECT_EQ(v.field_layout, expected_layout);
  EXPECT_DOUBLE_EQ(v.tag_size_m, 0.1651);
  EXPECT_EQ(v.cameras,
            (std::vector<std::string>{"front_camera", "rear_camera"}));
  bool saw_layout = false;
  for (const auto& [path, label] : tracked_files) {
    if (path == expected_layout &&
        label.find("[simulation.mujoco.vision] field_layout") !=
            std::string::npos) {
      saw_layout = true;
    }
  }
  EXPECT_TRUE(saw_layout);

  // Overlay inherits field_layout from base and overrides tag_size_m.
  Write("overlay.toml", R"(
include = "base.toml"

[simulation.mujoco.vision]
tag_size_m = 0.2
)");
  const RobotConfig overlay_cfg =
      ParseRobotConfig((dir_ / "overlay.toml").string());
  ASSERT_TRUE(overlay_cfg.simulation.mujoco.has_value());
  ASSERT_TRUE(overlay_cfg.simulation.mujoco->vision.has_value());
  EXPECT_EQ(overlay_cfg.simulation.mujoco->vision->field_layout,
            expected_layout);
  EXPECT_DOUBLE_EQ(overlay_cfg.simulation.mujoco->vision->tag_size_m, 0.2);
  EXPECT_EQ(overlay_cfg.simulation.mujoco->vision->cameras,
            (std::vector<std::string>{"front_camera", "rear_camera"}));

  // Fail-closed validation cases.
  const std::string valid_layout =
      "[simulation.mujoco.vision]\nfield_layout = \"vision/field_tags.json\"\n";
  for (const std::string& bad_vision : std::vector<std::string>{
           "vision = 1\n",
           "[simulation.mujoco.vision]\n",  // missing field_layout
           "[simulation.mujoco.vision]\nfield_layout = \"\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"vision/tags.toml\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"/abs/tags.json\"\n",
           "[simulation.mujoco.vision]\nfield_layout = \"../tags.json\"\n",
           std::string("[simulation.mujoco.vision]\n") +
               "field_layout = \"vision/missing.json\"\n",
           valid_layout + "unknown = 1\n",
           valid_layout + "detection_topic = \"/sim/event/other\"\n",
           valid_layout + "tag_size_m = 0.0\n",
           valid_layout + "tag_size_m = -0.1\n",
           valid_layout + "tag_size_m = nan\n",
           valid_layout + "cameras = \"front_camera\"\n",
           valid_layout + "cameras = [\"\"]\n",
           valid_layout + "cameras = [\"Bad-Camera\"]\n",
           valid_layout + "cameras = [\"sim\"]\n",
           valid_layout + "cameras = [\"front_camera\", \"front_camera\"]\n",
           valid_layout + "publish_detections = \"true\"\n",
           valid_layout + "simulate_monocular_depth = 1\n",
           valid_layout + "detection_hz = 0.0\n",
           valid_layout + "detection_hz = -10.0\n",
           valid_layout + "detection_hz = nan\n",
           valid_layout + "detection_hz = inf\n",
           valid_layout + "pixel_noise_std_px = -0.1\n",
           valid_layout + "pixel_noise_std_px = nan\n",
           valid_layout + "depth_noise_std_m = -0.01\n",
           valid_layout + "depth_noise_std_m = inf\n",
           valid_layout + "dropout_prob = -0.01\n",
           valid_layout + "dropout_prob = 1.0\n",
           valid_layout + "dropout_prob = nan\n",
           valid_layout + "robot_bodies = {}\n",
           valid_layout + "robot_bodies = [1]\n",
           valid_layout + "robot_bodies = [{ class = \"robot_red\" }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"\", class = \"robot_red\" }]\n",
           valid_layout + "robot_bodies = [{ body = \"opp\" }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"green\" }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"robot_red\", "
               "radius_m = 0.0 }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"robot_red\", "
               "radius_m = nan }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"robot_red\", "
               "id = -1 }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"robot_red\", "
               "extra = 1 }]\n",
           valid_layout +
               "robot_bodies = [{ body = \"opp\", class = \"robot_blue\" }, "
               "{ body = \"opp\", class = \"robot_red\" }]\n",
           valid_layout + "objective_sites = {}\n",
           valid_layout + "objective_sites = [\"goal\"]\n",
           valid_layout + "objective_sites = [{ radius_m = 0.4 }]\n",
           valid_layout + "objective_sites = [{ site = \"\" }]\n",
           valid_layout +
               "objective_sites = [{ site = \"goal\", radius_m = -0.2 }]\n",
           valid_layout +
               "objective_sites = [{ site = \"goal\", radius_m = inf }]\n",
           valid_layout +
               "objective_sites = [{ site = \"goal\", id = 4294967296 }]\n",
           valid_layout +
               "objective_sites = [{ site = \"goal\", extra = true }]\n",
           valid_layout +
               "objective_sites = [{ site = \"goal\" }, { site = \"goal\" }]\n",
       }) {
    SCOPED_TRACE(bad_vision);
    Write("bad.toml",
          "[simulation.mujoco]\nrobot_model = \"models/robot.xml\"\n" +
              bad_vision + "\n[subsystems.arm.motors.m]\ncan_id = 1\n");
    EXPECT_THROW(static_cast<void>(ParseFile("bad.toml")),
                 std::invalid_argument);
  }
}

// REQ-DEV-54: [simulation.mujoco.vision] synthetic detection keys default
// safely when omitted, parse robot_bodies and objective_sites with bounds
// checks, merge across include overlays, and stay off the hardware wire.
TEST_F(ManifestTest,
       SimulationMujocoVisionSyntheticDetectionOptionsParseAndMerge) {
  std::filesystem::create_directories(dir_ / "models");
  std::filesystem::create_directories(dir_ / "vision");
  Write("models/robot.xml", "<mujoco/>");
  Write("vision/field_tags.json", "{\"tags\":[]}");

  Write("plain.toml", R"(
[simulation.mujoco]
robot_model = "models/robot.xml"

[simulation.mujoco.vision]
field_layout = "vision/field_tags.json"

[subsystems.arm.motors.m]
can_id = 1
)");
  const RobotConfig plain = ParseFile("plain.toml");
  ASSERT_TRUE(plain.simulation.mujoco.has_value());
  ASSERT_TRUE(plain.simulation.mujoco->vision.has_value());
  const auto& pv = *plain.simulation.mujoco->vision;
  EXPECT_FALSE(pv.publish_detections);
  EXPECT_EQ(pv.detection_hz, std::nullopt);
  EXPECT_FALSE(pv.simulate_monocular_depth);
  EXPECT_DOUBLE_EQ(pv.pixel_noise_std_px, 1.5);
  EXPECT_DOUBLE_EQ(pv.depth_noise_std_m, 0.05);
  EXPECT_DOUBLE_EQ(pv.dropout_prob, 0.02);
  EXPECT_TRUE(pv.robot_bodies.empty());
  EXPECT_TRUE(pv.objective_sites.empty());

  Write("base.toml", R"(
[simulation.mujoco]
robot_model = "models/robot.xml"

[simulation.mujoco.vision]
field_layout = "vision/field_tags.json"
cameras = ["front_camera"]
publish_detections = true
detection_hz = 30.0
simulate_monocular_depth = true
pixel_noise_std_px = 0.75
depth_noise_std_m = 0.02
dropout_prob = 0.0
robot_bodies = [
  { body = "ally_bot", class = "robot_blue", radius_m = 0.42, id = 2 },
  { body = "opp_bot", class = "robot_red" }
]
objective_sites = [
  { site = "blue_goal", radius_m = 0.5, id = 7 },
  { site = "red_goal" }
]

[subsystems.arm.motors.m]
can_id = 1
)");
  const RobotConfig base = ParseFile("base.toml");
  ExpectOffWire(base, plain);
  ASSERT_TRUE(base.simulation.mujoco.has_value());
  ASSERT_TRUE(base.simulation.mujoco->vision.has_value());
  const auto& bv = *base.simulation.mujoco->vision;
  EXPECT_TRUE(bv.publish_detections);
  ASSERT_TRUE(bv.detection_hz.has_value());
  EXPECT_DOUBLE_EQ(*bv.detection_hz, 30.0);
  EXPECT_TRUE(bv.simulate_monocular_depth);
  EXPECT_DOUBLE_EQ(bv.pixel_noise_std_px, 0.75);
  EXPECT_DOUBLE_EQ(bv.depth_noise_std_m, 0.02);
  EXPECT_DOUBLE_EQ(bv.dropout_prob, 0.0);
  ASSERT_EQ(bv.robot_bodies.size(), 2u);
  EXPECT_EQ(bv.robot_bodies[0],
            (SimulationVisionRobotBody{
                "ally_bot", SimulationVisionRobotClass::kBlue, 0.42, 2u}));
  EXPECT_EQ(bv.robot_bodies[1],
            (SimulationVisionRobotBody{
                "opp_bot", SimulationVisionRobotClass::kRed, 0.45, 1u}));
  ASSERT_EQ(bv.objective_sites.size(), 2u);
  EXPECT_EQ(bv.objective_sites[0],
            (SimulationVisionObjectiveSite{"blue_goal", 0.5, 7u}));
  EXPECT_EQ(bv.objective_sites[1],
            (SimulationVisionObjectiveSite{"red_goal", 0.45, 1u}));

  Write("child.toml", R"(
include = "base.toml"

[simulation.mujoco.vision]
detection_hz = 25.0
dropout_prob = 0.05
)");
  const RobotConfig child = ParseFile("child.toml");
  ASSERT_TRUE(child.simulation.mujoco.has_value());
  ASSERT_TRUE(child.simulation.mujoco->vision.has_value());
  const auto& cv = *child.simulation.mujoco->vision;
  EXPECT_TRUE(cv.publish_detections);
  ASSERT_TRUE(cv.detection_hz.has_value());
  EXPECT_DOUBLE_EQ(*cv.detection_hz, 25.0);
  EXPECT_DOUBLE_EQ(cv.dropout_prob, 0.05);
  EXPECT_EQ(cv.robot_bodies, bv.robot_bodies);
  EXPECT_EQ(cv.objective_sites, bv.objective_sites);
}

}  // namespace
}  // namespace talos::config
