#include <gtest/gtest.h>

#include <algorithm>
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
#include "talOS/hardware/config.h"

namespace talos::config {
namespace {

TEST_F(ManifestTest, RejectsUnknownDeviceKeysInDefaults) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"test\"\npath = \"subsystems/test.toml\"\n");
  Write("subsystems/test.toml",
        "[subsystem]\nname = \"test\"\ndefaults = \"defaults.toml\"\n"
        "[sensors.encoder]\ncan_id = 2\n");
  Write("subsystems/defaults.toml", "[sensors.encoder]\noffest_rot = 0.25\n");
  EXPECT_THROW(ParseFile(), std::invalid_argument);
}

// tools/check_commissioning.py finds robot configs by the `.toml` suffix, so
// a robot config, include, subsystem or defaults file of another name would
// load with nothing judging a commit that commissions it. Each is refused
// naming the file; the same layout with `.toml` names loads.
// REQ-DEV-33
TEST_F(ManifestTest, RefusesAConfigFileWhoseNameDoesNotEndInToml) {
  const auto layout = [this](std::string_view ext) {
    const std::string e(ext);
    Write("robot" + e, "include = \"base" + e +
                           "\"\n[[subsystems]]\nname = \"arm\"\n"
                           "path = \"subsystems/arm" +
                           e + "\"\n");
    Write("base" + e, "[robot]\ncommissioned = false\n");
    Write("subsystems/arm" + e, "[subsystem]\nname = \"arm\"\ndefaults = \"d" +
                                    e + "\"\n[motors.m]\ncan_id = 1\n");
    Write("subsystems/d" + e, "[motors.m]\ninverted = false\n");
    return (dir_ / ("robot" + e)).string();
  };
  ParseRobotConfig(layout(".toml"));
  for (const std::string ext : {".conf", ".toml.in", ".TOML", ""}) {
    SCOPED_TRACE(ext);
    ExpectInvalidNaming([&] { ParseRobotConfig(layout(ext)); },
                        {"robot" + ext, ".toml"});
  }
  // Each file a .toml robot config points at, in turn.
  const std::string robot = layout(".toml");
  Write("robot.toml",
        "include = \"base.inc\"\n[[subsystems]]\nname = \"arm\"\n"
        "path = \"subsystems/arm.toml\"\n");
  Write("base.inc", "[robot]\ncommissioned = false\n");
  ExpectInvalidNaming([&] { ParseRobotConfig(robot); }, {"base.inc", ".toml"});
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.conf\"\n");
  Write("subsystems/arm.conf", "[subsystem]\nname = \"arm\"\n");
  ExpectInvalidNaming([&] { ParseRobotConfig(robot); },
                      {"subsystems/arm.conf", ".toml"});
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n"
        "defaults = \"subsystems/d.txt\"\n");
  Write("subsystems/d.txt", "[motors.m]\ninverted = false\n");
  ExpectInvalidNaming([&] { ParseRobotConfig(robot); },
                      {"subsystems/d.txt", ".toml"});
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"d.txt\"\n"
        "[motors.m]\ncan_id = 1\n");
  ExpectInvalidNaming([&] { ParseRobotConfig(robot); },
                      {"subsystems/d.txt", ".toml"});
}

// `[target]` for `[targets]` would otherwise parse as a node parameter and
// leave the subsystem on the default target policy.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesASingularSectionNamingTheKeyAndFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[target]\nteleop = [\"align\"]\n");
  ExpectRobotRefused({"subsystems/arm.toml", "'target'"});
  // In a defaults file, the error names the defaults file, not the
  // subsystem file the key would have been merged into.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml", "[target]\nteleop = [\"align\"]\n");
  ExpectRobotRefused({"subsystems/base.toml", "'target'"});
  // The single-file form is refused too.
  ExpectRejected("[subsystems.arm.target]\nteleop = [\"align\"]\n");
}

// [simulation] is the robot config's: in a subsystem's table it would be a
// node parameter that no simulator reads (the MuJoCo gateway then says the
// config sets no robot model). Refused naming the file (or table) that sets
// it and saying where it belongs, in a subsystem file, its [subsystem]
// header, its defaults file and the single-file form; the robot config's own
// [simulation] still loads.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesSimulationInASubsystemNamingTheFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  constexpr std::string_view kPose = "x_m = 1.0\ny_m = 2.0\nyaw_rad = 0.0\n";
  for (const std::string& section :
       {std::string("[simulation]\nwheel_radius_m = 0.05\n"),
        std::string("[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"),
        "[simulation.start_pose]\n" + std::string(kPose)}) {
    Write("subsystems/arm.toml", "[subsystem]\nname = \"arm\"\n" + section);
    ExpectRobotRefused({"subsystems/arm.toml", "[simulation]", "robot config"});
  }
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n"
        "[subsystem.simulation]\nwheel_radius_m = 0.05\n");
  ExpectRobotRefused({"subsystems/arm.toml", "[simulation]", "robot config"});
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml",
        "[simulation.start_pose]\n" + std::string(kPose));
  ExpectRobotRefused({"subsystems/base.toml", "[simulation]", "robot config"});
  ExpectRejectedNaming(
      "[subsystems.arm.simulation.start_pose]\n" + std::string(kPose),
      {"[subsystems.arm]", "robot config"});
  // The robot config's own [simulation] loads, in either layout.
  Write("subsystems/arm.toml", "[subsystem]\nname = \"arm\"\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n"
        "[simulation.start_pose]\n" +
            std::string(kPose));
  EXPECT_DOUBLE_EQ(ParseFile().simulation.start_pose->x_m, 1.0);
  EXPECT_NO_THROW(Parse("[simulation.start_pose]\n" + std::string(kPose)));
}

// A `remap` that is not a table would remap nothing, silently: the node
// reads its entries only from a table. Refused naming the key and the file
// (or table) that sets it, in a subsystem file, its [subsystem] header, its
// defaults file and the single-file form.
// REQ-CONTRACT-10
TEST_F(ManifestTest, RefusesARemapThatIsNotATableNamingTheKeyAndFile) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  Write("subsystems/arm.toml",
        "remap = [\"state\", \"/arm/state\"]\n"
        "[subsystem]\nname = \"arm\"\n");
  ExpectRobotRefused({"subsystems/arm.toml", "'remap'"});
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\nremap = \"/arm/state\"\n");
  ExpectRobotRefused({"subsystems/arm.toml", "'remap'"});
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"base.toml\"\n");
  Write("subsystems/base.toml", "remap = []\n");
  ExpectRobotRefused({"subsystems/base.toml", "'remap'"});
  ExpectRejectedNaming("[subsystems.arm]\nremap = [\"state\"]\n",
                       {"[subsystems.arm]", "'remap'"});
  // A table is accepted.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[remap]\nstate = \"/arm/state\"\n");
  EXPECT_NO_THROW(ParseFile());
}

struct BadTrajectoryCase {
  const char* name;
  const char* section;
  std::vector<std::string> named;  // what the error must contain
  bool top_level = false;          // a bare key, so written before [subsystem]
  bool expect_missing_path = false;
};

class BadTrajectoryEntryTest
    : public ManifestTest,
      public ::testing::WithParamInterface<BadTrajectoryCase> {};

// A [trajectories] entry a node could not open on the robot fails config load
// instead, naming the file that sets it and the key (REQ-CONTRACT-10).
// REQ-CONTRACT-31
TEST_P(BadTrajectoryEntryTest, RefusesEntryNamingTheFileAndKey) {
  const auto& c = GetParam();
  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  const std::string header = "[subsystem]\nname = \"auto\"\n";
  Write("subsystems/auto.toml",
        c.top_level ? std::string(c.section) + header : header + c.section);
  std::vector<std::string> named = c.named;
  if (c.expect_missing_path) {
    named.push_back(
        (dir_ / "trajectories" / "two_piece.traj").lexically_normal().string());
  }
  ExpectInvalidNamingRange([&] { static_cast<void>(ParseFile()); }, named);
}

INSTANTIATE_TEST_SUITE_P(
    BadEntries, BadTrajectoryEntryTest,
    ::testing::Values(
        BadTrajectoryCase{
            "missing file",
            "[trajectories]\ntwo_piece = \"../trajectories/two_piece.traj\"\n",
            {"subsystems/auto.toml", "trajectories.two_piece"},
            /*top_level=*/false,
            /*expect_missing_path=*/true},
        BadTrajectoryCase{"not a string",
                          "[trajectories]\ntwo_piece = 3\n",
                          {"subsystems/auto.toml", "trajectories.two_piece"}},
        BadTrajectoryCase{"empty path",
                          "[trajectories]\ntwo_piece = \"\"\n",
                          {"subsystems/auto.toml", "trajectories.two_piece"}},
        BadTrajectoryCase{"not a segment name",
                          "[trajectories]\nTwoPiece = \"a.traj\"\n",
                          {"subsystems/auto.toml", "trajectories.TwoPiece"}},
        BadTrajectoryCase{"not a table",
                          "trajectories = \"a.traj\"\n",
                          {"subsystems/auto.toml", "'trajectories'"},
                          /*top_level=*/true},
        BadTrajectoryCase{"singular section",
                          "[trajectory]\ntwo_piece = \"a.traj\"\n",
                          {"subsystems/auto.toml", "'trajectory'"}},
        // Merged into the subsystem's table and then replaced by a top-level
        // [trajectories], it would be resolved and bundled but never read.
        BadTrajectoryCase{
            "under the header",
            "[subsystem.trajectories]\ntwo_piece = \"a.traj\"\n",
            {"subsystems/auto.toml", "[subsystem.trajectories]"}}));

// Paths resolve against the subsystem file, not robot.toml, so the node opens
// the same file the manifest lists; an undeclared name throws naming it
// (REQ-CONTRACT-19).
// REQ-CONTRACT-31
TEST_F(ManifestTest, TrajectoryPathResolvesAgainstTheSubsystemFile) {
  Write("trajectories/two_piece.traj", "{}\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n"
        "[trajectories]\ntwo_piece = \"../trajectories/two_piece.traj\"\n"
        "[motors.m]\ncan_id = 1\n");
  const auto cfg = ParseFile();
  const auto path = cfg.TrajectoryPath("auto", "two_piece");
  EXPECT_TRUE(path.is_absolute()) << path;
  EXPECT_TRUE(
      std::filesystem::equivalent(path, dir_ / "trajectories/two_piece.traj"))
      << path;
  for (const auto& entry :
       {std::pair{"auto", "three_piece"}, std::pair{"other", "two_piece"}}) {
    ExpectInvalidNaming(
        [&] {
          static_cast<void>(cfg.TrajectoryPath(entry.first, entry.second));
        },
        {std::string("trajectories.") + entry.second, entry.first});
  }
}

// The bridge and the telemetry node open the dashboard layout at the path
// config load resolved: against the file that set the key, the including
// file's setting winning, and a missing file is refused naming that file and
// the key. (Shared cases accept_studio_dashboard and
// reject_studio_dashboard_missing_file prove it is a listed dependency.)
// REQ-OPS-39
TEST_F(ManifestTest, StudioDashboardResolvesAgainstTheFileThatSetsIt) {
  Write("base/layouts/dashboard.toml", "");
  Write("subsystems/test.toml",
        "[subsystem]\nname = \"test\"\n[motors.m]\ncan_id = 1\n");
  Write(
      "base/robot.toml",
      "[studio]\ndashboard = \"layouts/dashboard.toml\"\n"
      "[[subsystems]]\nname = \"test\"\npath = \"../subsystems/test.toml\"\n");
  Write("robot.toml", "include = \"base/robot.toml\"\n");
  EXPECT_TRUE(std::filesystem::equivalent(
      ParseFile().studio.dashboard, dir_ / "base/layouts/dashboard.toml"));

  Write("drive.toml", "");
  Write("robot.toml",
        "include = \"base/robot.toml\"\n[studio]\ndashboard = "
        "\"drive.toml\"\n");
  EXPECT_TRUE(std::filesystem::equivalent(ParseFile().studio.dashboard,
                                          dir_ / "drive.toml"));

  Write("robot.toml",
        "include = \"base/robot.toml\"\n[studio]\ndashboard = "
        "\"missing.toml\"\n");
  ExpectRobotRefused({Robot(), "[studio] dashboard"});
}

// The TalonFX applies soft limits in its own position frame, which a reset
// restarts unless it is a remote CANcoder's absolute frame.
// REQ-SAFE-26
TEST_F(ManifestTest, RefusesSoftLimitsOutsideAnAbsolutePositionFrame) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "soft_limits = true\n");
  ExpectRobotRefused({"soft_limits", "winch", "position_frame = \"absolute\""});
  ExpectRejectedNaming("soft_limits = true\n", "soft_limits");
  const auto absolute = Parse(R"(
[subsystems.test.sensors.encoder]
can_id = 2
[subsystems.test.motors.arm]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "encoder"
position_frame = "absolute"
soft_limits = true
reverse_limit_rot = -0.5
forward_limit_rot = 0.25
)");
  const auto arm = std::find_if(
      absolute.hardware.motors.begin(), absolute.hardware.motors.end(),
      [](const auto& motor) { return motor.name == "arm"; });
  ASSERT_NE(arm, absolute.hardware.motors.end());
  EXPECT_TRUE(arm->soft_limits);
}

// The physics simulator models each motor's windings by its type, so a bench
// Kraken X44 must not stall at a Kraken X60's current. An absent key is a
// Kraken X60; any other value is refused naming the key, the motor and its
// file.
TEST_F(ManifestTest, MotorTypeSetsThePhysicsModelAndRefusesUnknownTypes) {
  using hardware::MotorType;
  EXPECT_EQ(Parse("").hardware.motors.at(0).motor_type.value,
            MotorType::kKrakenX60);
  for (const auto& [value, type] :
       {std::pair{"kraken_x60", MotorType::kKrakenX60},
        std::pair{"kraken_x44", MotorType::kKrakenX44},
        std::pair{"falcon_500", MotorType::kFalcon500}}) {
    SCOPED_TRACE(value);
    EXPECT_EQ(Parse(std::string{"motor_type = \""} + value + "\"\n")
                  .hardware.motors.at(0)
                  .motor_type.value,
              type);
  }
  ExpectRejected("motor_type = 60\n");
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "motor_type = \"KrakenX44\"\n");
  ExpectRobotRefused({"motor_type", "winch", "subsystems/lift.toml"});
}

TEST_F(ManifestTest, UnknownMotorKeyReportsSubsystemFilePath) {
  Write("robot.toml",
        "[[subsystems]]\nname = \"lift\"\npath = \"subsystems/lift.toml\"\n");
  Write("subsystems/lift.toml",
        "[subsystem]\nname = \"lift\"\n[motors.winch]\ncan_id = 1\n"
        "unknown_key = 1\n");
  ExpectRobotRefused({"unknown_key", "winch", "subsystems/lift.toml"});
}

struct FieldParseCase {
  const char* what;
  const char* robot;  // robot.toml before its subsystem
  const char* base;   // base.toml, which robot.toml includes when set
  std::optional<FieldConfig> field;
};

class FieldParseTest : public ManifestTest,
                       public ::testing::WithParamInterface<FieldParseCase> {};

// [field]: unset when no file sets it; a file's whole floor, integers read as
// metres, over its include's; an include's when the file sets none; in the
// single-file form too. A start pose on the floor's edges loads.
// REQ-DEV-51
TEST_P(FieldParseTest, ParsesTheFileThatSetsIt) {
  const auto& c = GetParam();
  Write("robot.toml", std::string(c.robot) + std::string(kMotor));
  if (c.base != nullptr) Write("base.toml", c.base);
  EXPECT_EQ(ParseRobotConfig(Robot()).field, c.field);
}

INSTANTIATE_TEST_SUITE_P(
    FieldCases, FieldParseTest,
    ::testing::Values(
        FieldParseCase{"unset", "", nullptr, std::nullopt},
        FieldParseCase{"set", "[field]\nlength_m = 16.5\nwidth_m = 8.25\n",
                       nullptr, FieldConfig{16.5, 8.25}},
        FieldParseCase{"integers, just above 0",
                       "[field]\nlength_m = 18\nwidth_m = 1e-9\n", nullptr,
                       FieldConfig{18.0, 1e-9}},
        FieldParseCase{
            "over the include's",
            "include = \"base.toml\"\n[field]\nlength_m = 10.0\nwidth_m = "
            "5.0\n",
            "[field]\nlength_m = 20.0\nwidth_m = 9.0\n",
            FieldConfig{10.0, 5.0}},
        FieldParseCase{"the include's", "include = \"base.toml\"\n",
                       "[field]\nlength_m = 20.0\nwidth_m = 9.0\n",
                       FieldConfig{20.0, 9.0}},
        FieldParseCase{"a pose on the far corner",
                       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n"
                       "[simulation.start_pose]\n"
                       "x_m = 5.0\ny_m = 2.5\nyaw_rad = 0.0\n",
                       nullptr, FieldConfig{10.0, 5.0}},
        FieldParseCase{"a pose on the near corner",
                       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n"
                       "[simulation.start_pose]\n"
                       "x_m = -5.0\ny_m = -2.5\nyaw_rad = 0.0\n",
                       nullptr, FieldConfig{10.0, 5.0}},
        FieldParseCase{"a pose on the origin",
                       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n"
                       "[simulation.start_pose]\n"
                       "x_m = 0.0\ny_m = 0.0\nyaw_rad = 0.0\n",
                       nullptr, FieldConfig{10.0, 5.0}}));

// REQ-DEV-51
TEST_F(ManifestTest, FieldParsesInSingleFileForm) {
  EXPECT_EQ(Parse("[field]\nlength_m = 10.0\nwidth_m = 5.0\n").field,
            (FieldConfig{10.0, 5.0}));
}

// Each refusal of [field] names the key and the file that set it: not a
// table, a missing or unknown key, a value that is not a finite number above
// 0; and a start pose off its floor, naming the pose's file, the key, its
// value and the bound ("config" for a parsed string).
// REQ-DEV-51
TEST_F(ManifestTest, FieldRefusalsNameTheKeyAndFile) {
  const std::string field = "[field]\nlength_m = 10.0\nwidth_m = 5.0\n";
  const std::string pose = "[simulation.start_pose]\n";
  ExpectOverlayRefusals({
      {"field = 16.5\n", nullptr, {"[field]", "table", "robot.toml"}},
      {"[field]\nlength_m = 10.0\n", nullptr, {"width_m", "robot.toml"}},
      {"[field]\nwidth_m = 5.0\n", nullptr, {"length_m", "robot.toml"}},
      {field + "height_m = 1.0\n", nullptr, {"'height_m'", "robot.toml"}},
      {"[field]\nlength_m = \"10\"\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "robot.toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = nan\n",
       nullptr,
       {"width_m", "finite", "robot.toml"}},
      {"[field]\nlength_m = inf\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "finite", "robot.toml"}},
      {"[field]\nlength_m = 0.0\nwidth_m = 5.0\n",
       nullptr,
       {"length_m", "above 0", "robot.toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = -1\n",
       nullptr,
       {"width_m", "above 0", "robot.toml"}},
      {"include = \"base.toml\"\n",
       "[field]\nlength_m = 10.0\nwidth_m = 0\n",
       {"width_m", "base.toml"}},
      // Off the floor, just past either axis's edges.
      {field + pose + "x_m = -5.01\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "-5.01", "[field]", "-5 to 5", "robot.toml"}},
      {field + pose + "x_m = 5.01\ny_m = 1.0\nyaw_rad = 0.0\n",
       nullptr,
       {"x_m", "5.01", "[field]", "-5 to 5", "robot.toml"}},
      {field + pose + "x_m = 1.0\ny_m = 2.51\nyaw_rad = 0.0\n",
       nullptr,
       {"y_m", "2.51", "[field]", "-2.5 to 2.5", "robot.toml"}},
      // The include's field and robot.toml's pose: the pose's file.
      {"include = \"base.toml\"\n" + pose + "x_m = 1.0\ny_m = 6.0\n" +
           "yaw_rad = 0.0\n",
       "[field]\nlength_m = 10.0\nwidth_m = 5.0\n",
       {"y_m", "[field]", "robot.toml"}},
      // The include's pose and robot.toml's field: the include.
      {"include = \"base.toml\"\n" + field,
       "[simulation.start_pose]\nx_m = 11.0\ny_m = 1.0\nyaw_rad = 0.0\n",
       {"x_m", "[field]", "base.toml"}},
  });
  // A parsed string names "config", and its pose check runs too.
  for (const std::string& body :
       {std::string("[field]\nlength_m = 10.0\n"),
        field + pose + "x_m = 1.0\ny_m = 5.5\nyaw_rad = 0.0\n"}) {
    ExpectRejectedNaming(body, "config: ");
  }
}

TEST_F(ManifestTest, MergesSubsystemFilesAndKeepsTopLevelTables) {
  Write("robot.toml", R"(
[robot]
period_us = 10000
[studio]
http_port = 9000
topic = "/talos/telemetry"
[[subsystems]]
name = "shooter"
path = "subsystems/shooter.toml"
[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
)");
  Write("subsystems/shooter.toml", R"(
[subsystem]
name = "shooter"
topic = "/shooter/state"
[motors.flywheel]
can_id = 2
)");
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
[motors.roller]
can_id = 1
)");
  const auto cfg = ParseRobotConfig(Robot());
  EXPECT_EQ(cfg.hardware.period_us, 10000u);
  EXPECT_EQ(cfg.studio.http_port, 9000);
  EXPECT_EQ(cfg.GetDevices("intake")->motors, (std::vector<uint16_t>{1}));
  EXPECT_EQ(cfg.GetDevices("shooter")->motors, (std::vector<uint16_t>{2}));
  const auto* shooter = talos::config::GetSubsystemTable(cfg, "shooter");
  ASSERT_NE(shooter, nullptr);
  EXPECT_EQ((*shooter)["topic"].value_or(std::string{}), "/shooter/state");
  EXPECT_FALSE(shooter->contains("name"));
}

TEST_F(ManifestTest, EntryNodeOverridesSubsystemFileNode) {
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
node = "//cpp:intake"
period_us = 20000
[motors.roller]
can_id = 1
)");
  Write("subsystems/planner.toml", R"(
[subsystem]
name = "planner"
gain = 2.0
)");
  Write("robot.toml", R"(
[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
node = "//py:intake"
[[subsystems]]
name = "planner"
path = "subsystems/planner.toml"
node = "//py:planner"
)");
  const auto cfg = ParseRobotConfig(Robot());
  const auto* intake = talos::config::GetSubsystemTable(cfg, "intake");
  ASSERT_NE(intake, nullptr);
  EXPECT_EQ((*intake)["node"].value_or(std::string{}), "//py:intake");
  EXPECT_EQ((*intake)["period_us"].value_or(0), 20000);
  EXPECT_EQ(cfg.GetDevices("intake")->motors, (std::vector<uint16_t>{1}));
  // The file has no `node`; the entry supplies it.
  const auto* planner = talos::config::GetSubsystemTable(cfg, "planner");
  ASSERT_NE(planner, nullptr);
  EXPECT_EQ((*planner)["node"].value_or(std::string{}), "//py:planner");
  EXPECT_EQ((*planner)["gain"].value_or(0.0), 2.0);

  // Without the override the file's own label stands.
  Write(
      "robot.toml",
      "[[subsystems]]\nname = \"intake\"\npath = \"subsystems/intake.toml\"\n");
  EXPECT_EQ((*GetSubsystemTable(ParseRobotConfig(Robot()), "intake"))["node"]
                .value_or(std::string{}),
            "//cpp:intake");
}

TEST_F(ManifestTest, TopLevelIncludeMergesTablesAndSubsystemOverrides) {
  Write("subsystems/intake.toml", R"(
[subsystem]
name = "intake"
node = "//cpp:intake"
[motors.roller]
can_id = 1
)");
  Write("subsystems/elevator.toml", R"(
[subsystem]
name = "elevator"
node = "//cpp:elevator"
[motors.lift]
can_id = 2
)");
  Write("subsystems/extra.toml", R"(
[subsystem]
name = "extra"
[motors.aux]
can_id = 3
)");
  Write("robot.toml", R"(
[robot]
name = "base_robot"
period_us = 10000
controller_port = 5804

[studio]
http_port = 8080
webroot = "base/dist"
topic = "/talos/telemetry"

[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
node = "//cpp:intake"

[[subsystems]]
name = "elevator"
path = "subsystems/elevator.toml"
node = "//cpp:elevator"
)");
  Write("robot_py.toml", R"(
include = "robot.toml"

[robot]
period_us = 5000

[studio]
http_port = 9090
topic = "/talos/telemetry"

[[subsystems]]
name = "intake"
node = "//py:intake"

[[subsystems]]
name = "extra"
path = "subsystems/extra.toml"
node = "//py:extra"
)");
  const auto cfg = ParseRobotConfig((dir_ / "robot_py.toml").string());
  EXPECT_EQ(cfg.hardware.period_us, 5000u);
  EXPECT_EQ(cfg.controller_port, 5804);
  EXPECT_EQ(cfg.studio.http_port, 9090);
  EXPECT_EQ(cfg.studio.webroot, "base/dist");
  EXPECT_FALSE(talos::config::TomlData(cfg).contains("include"));

  const auto* intake = talos::config::GetSubsystemTable(cfg, "intake");
  ASSERT_NE(intake, nullptr);
  EXPECT_EQ((*intake)["node"].value_or(std::string{}), "//py:intake");
  const auto* elevator = talos::config::GetSubsystemTable(cfg, "elevator");
  ASSERT_NE(elevator, nullptr);
  EXPECT_EQ((*elevator)["node"].value_or(std::string{}), "//cpp:elevator");
  const auto* extra = talos::config::GetSubsystemTable(cfg, "extra");
  ASSERT_NE(extra, nullptr);
  EXPECT_EQ((*extra)["node"].value_or(std::string{}), "//py:extra");

  // An empty include names no file.
  Write("bad_empty.toml", "include = \"\"\n");
  EXPECT_THROW(ParseRobotConfig((dir_ / "bad_empty.toml").string()),
               std::invalid_argument);
  Write("bad_missing.toml", "include = \"missing.toml\"\n");
  EXPECT_THROW(ParseRobotConfig((dir_ / "bad_missing.toml").string()),
               std::invalid_argument);
}

// An include takes the whole robot whichever form either file lists its
// subsystems in: a base of [subsystems.<name>] tables keeps them under a
// file that adds [[subsystems]] entries, and a name both files define is
// refused, naming both, since neither form says which one wins.
// REQ-CONTRACT-46
TEST_F(ManifestTest, IncludeKeepsBaseSubsystemTablesUnderAManifest) {
  Write("subsystems/probe.toml",
        "[subsystem]\nname = \"probe\"\n[motors.spin]\ncan_id = 2\n");
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\n[motors.other]\ncan_id = 3\n");
  Write("robot.toml",
        "[subsystems.arm]\nnode = \"//robot/arm:node\"\n"
        "[subsystems.arm.motors.lift]\ncan_id = 1\n");
  Write("robot_bench.toml",
        "include = \"robot.toml\"\n[[subsystems]]\nname = \"probe\"\n"
        "path = \"subsystems/probe.toml\"\n");
  const auto cfg = ParseRobotConfig((dir_ / "robot_bench.toml").string());
  const auto* arm = talos::config::GetSubsystemTable(cfg, "arm");
  ASSERT_NE(arm, nullptr) << "the base's [subsystems.arm] was dropped";
  EXPECT_EQ((*arm)["node"].value_or(std::string{}), "//robot/arm:node");
  EXPECT_NE(talos::config::GetSubsystemTable(cfg, "probe"), nullptr);
  std::vector<std::string> motors;
  for (const auto& motor : cfg.hardware.motors) {
    motors.emplace_back(motor.name.str());
  }
  EXPECT_NE(std::find(motors.begin(), motors.end(), "lift"), motors.end());
  EXPECT_NE(std::find(motors.begin(), motors.end(), "spin"), motors.end());

  Write("robot_clash.toml",
        "include = \"robot.toml\"\n[[subsystems]]\nname = \"arm\"\n"
        "path = \"subsystems/arm.toml\"\n");
  ExpectRobotRefused({"arm", "robot_clash.toml", "robot.toml"},
                     "robot_clash.toml");
}

// `[robot] simulation_only` reaches the config through an
// include like any [robot] key, and an including file may set it true over a
// deployable base. Once a file sets it true, a file including that one
// cannot set it back to false: refused, naming the key and both files.
// REQ-SAFE-40
TEST_F(ManifestTest, SimulationOnlyIsInheritedAndNeverUnsetByAnInclude) {
  Write("deployable.toml", "[robot]\nperiod_us = 5000\n" + std::string{kMotor});
  Write("sim.toml",
        "include = \"deployable.toml\"\n[robot]\n"
        "simulation_only = true\n");
  Write("sim_only_base.toml",
        "[robot]\nsimulation_only = true\n" + std::string{kMotor});
  Write("inherits.toml", "include = \"sim_only_base.toml\"\n");
  Write("unsets.toml",
        "include = \"sim_only_base.toml\"\n[robot]\n"
        "simulation_only = false\n");
  EXPECT_FALSE(ParseFile("deployable.toml").simulation_only);
  EXPECT_TRUE(ParseFile("sim.toml").simulation_only);
  EXPECT_TRUE(ParseFile("inherits.toml").simulation_only);
  ExpectRobotRefused({"simulation_only", "unsets.toml", "sim_only_base.toml"},
                     "unsets.toml");
  Write("not_bool.toml",
        "[robot]\nsimulation_only = 1\n" + std::string{kMotor});
  EXPECT_THROW(ParseFile("not_bool.toml"), std::invalid_argument);
}

// REQ-DEV-34
TEST_F(ManifestTest, SystemCoreCanS2FdDefaultsFalseAndRefusesNonBoolean) {
  Write("default.toml", "[robot]\nperiod_us = 5000\n" + std::string{kMotor});
  Write("fd.toml", "[robot]\nperiod_us = 5000\nsystemcore_can_s2_fd = true\n" +
                       std::string{kMotor});
  Write("bad_fd.toml",
        "[robot]\nperiod_us = 5000\nsystemcore_can_s2_fd = \"can_s2\"\n" +
            std::string{kMotor});
  EXPECT_FALSE(ParseFile("default.toml").systemcore_can_s2_fd);
  EXPECT_TRUE(ParseFile("fd.toml").systemcore_can_s2_fd);
  EXPECT_THROW(ParseFile("bad_fd.toml"), std::invalid_argument);
}

TEST_F(ManifestTest, SubsystemDefaultsLayerDeviceAndSubsystemTables) {
  Write("subsystems/mech_defaults.toml", R"(
[subsystem]
period_us = 20000
feed_volts = 6.0
hold_volts = 1.5

[motors.roller]
type = "TalonFX"
supply_limit_a = 40.0
stator_limit_a = 80.0
sensor_to_mechanism_ratio = 3.0
slot0 = { p = 1.0, v = 0.2 }
)");
  // Defaults referenced inside [subsystem].
  Write("subsystems/mech.toml", R"(
[subsystem]
name = "mech"
defaults = "mech_defaults.toml"
feed_volts = 8.0

[motors.roller]
can_id = 21
supply_limit_a = 35.0
slot0 = { p = 2.5, d = 0.05 }
)");
  // Defaults referenced on the [[subsystems]] manifest entry.
  Write("robot.toml", R"(
[[subsystems]]
name = "mech"
path = "subsystems/mech.toml"
)");
  const auto cfg = ParseRobotConfig(Robot());
  ASSERT_EQ(cfg.hardware.motors.size(), 1u);
  const auto& m1 = cfg.hardware.motors[0];
  EXPECT_EQ(m1.can_id, 21);
  EXPECT_DOUBLE_EQ(m1.supply_limit_a, 35.0);
  EXPECT_DOUBLE_EQ(m1.stator_limit_a, 80.0);
  EXPECT_DOUBLE_EQ(m1.sensor_to_mechanism_ratio, 3.0);
  EXPECT_DOUBLE_EQ(m1.slots[0].p, 2.5);
  EXPECT_DOUBLE_EQ(m1.slots[0].v, 0.2);
  EXPECT_DOUBLE_EQ(m1.slots[0].d, 0.05);

  // Defaults referenced on the [[subsystems]] manifest entry.
  Write("subsystems/mech2.toml", R"(
[subsystem]
name = "mech2"

[motors.roller]
can_id = 22
)");
  Write("robot2.toml", R"(
[[subsystems]]
name = "mech2"
path = "subsystems/mech2.toml"
defaults = "subsystems/mech_defaults.toml"
)");
  const auto cfg2 = ParseRobotConfig((dir_ / "robot2.toml").string());
  ASSERT_EQ(cfg2.hardware.motors.size(), 1u);
  const auto& m2 = cfg2.hardware.motors[0];
  EXPECT_EQ(m2.can_id, 22);
  EXPECT_DOUBLE_EQ(m2.supply_limit_a, 40.0);
  EXPECT_DOUBLE_EQ(m2.sensor_to_mechanism_ratio, 3.0);
  EXPECT_DOUBLE_EQ(m2.slots[0].p, 1.0);
  const auto* mech_tbl = talos::config::GetSubsystemTable(cfg, "mech");
  ASSERT_NE(mech_tbl, nullptr);
  EXPECT_FALSE(mech_tbl->contains("name"));
  EXPECT_FALSE(mech_tbl->contains("defaults"));
  EXPECT_EQ((*mech_tbl)["period_us"].value_or(0), 20000);
  EXPECT_DOUBLE_EQ((*mech_tbl)["feed_volts"].value_or(0.0), 8.0);
  EXPECT_DOUBLE_EQ((*mech_tbl)["hold_volts"].value_or(0.0), 1.5);
}

// REQ-CONTRACT-17, REQ-CONTRACT-31: when a table-based overlay includes a
// [[subsystems]] manifest base, [subsystems.<sub>.trajectories] overrides take
// effect before trajectory files are listed or required to exist.
TEST_F(ManifestTest,
       TableOverlayOverridesIncludedManifestTrajectoryBeforeValidation) {
  Write("override.traj", "{}\n");
  Write("subsystems/kept.traj", "{}\n");
  Write("subsystems/auto.toml", R"(
[subsystem]
name = "auto"
node = "//bot/auto:node"
[trajectories]
taxi = "missing_base.traj"
keep = "kept.traj"
[motors.m]
can_id = 1
)");
  Write("base.toml", R"(
[[subsystems]]
name = "auto"
path = "subsystems/auto.toml"
)");
  Write("robot.toml", R"(
include = "base.toml"
[subsystems.auto.trajectories]
taxi = "override.traj"
)");

  std::vector<std::string> seen_data;
  const toml::table resolved = ResolveRobotConfig(
      Robot(), detail::ParseTomlFile,
      [&](const std::string& path, const std::string& /*label*/) {
        seen_data.push_back(path);
      });
  ASSERT_EQ(seen_data.size(), 2u);
  for (const auto& p : seen_data) {
    EXPECT_EQ(p.find("missing_base.traj"), std::string::npos) << p;
  }
  const auto cfg = ParseRobotConfig(Robot());
  EXPECT_TRUE(std::filesystem::equivalent(cfg.TrajectoryPath("auto", "taxi"),
                                          dir_ / "override.traj"));
  EXPECT_TRUE(std::filesystem::equivalent(cfg.TrajectoryPath("auto", "keep"),
                                          dir_ / "subsystems/kept.traj"));

  // Unoverridden base trajectory missing -> error names the subsystem file.
  std::filesystem::remove(dir_ / "subsystems/kept.traj");
  ExpectRobotRefused({"subsystems/auto.toml", "trajectories.keep"});
}

// REQ-CONTRACT-31, REQ-OPS-39, REQ-CONTRACT-17: [trajectories] and [studio]
// dashboard paths reject embedded NUL bytes before the data callback runs,
// while preserving existing absolute-path resolution for test/temp configs.
TEST_F(ManifestTest, RejectsNulTrajectoryAndDashboardPathsInFiles) {
  Write("existing.traj", "{}\n");
  Write("existing_dashboard.toml", "[dashboard]\n");
  const std::string abs_traj = (dir_ / "existing.traj").generic_string();
  const std::string abs_dash =
      (dir_ / "existing_dashboard.toml").generic_string();

  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n"
        "[studio]\ndashboard = \"" +
            abs_dash + "\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n[trajectories]\ntaxi = \"" + abs_traj +
            "\"\n[motors.m]\ncan_id = 1\n");
  const toml::table resolved =
      ResolveRobotConfig(Robot(), detail::ParseTomlFile);
  EXPECT_EQ(resolved["studio"]["dashboard"].value_or(std::string{}),
            (dir_ / "existing_dashboard.toml").lexically_normal().string());
  EXPECT_EQ(resolved["subsystems"]["auto"]["trajectories"]["taxi"].value_or(
                std::string{}),
            (dir_ / "existing.traj").lexically_normal().string());
  EXPECT_NO_THROW(static_cast<void>(ParseRobotConfig(Robot())));

  // NUL bytes fail before the ResolveRobotConfig data callback is invoked.
  Write("robot.toml",
        "[studio]\ndashboard = \"a\\u0000b.toml\"\n" + std::string(kMotor));
  bool data_called = false;
  EXPECT_THROW(
      static_cast<void>(ResolveRobotConfig(
          Robot(), detail::ParseTomlFile,
          [&](const std::string&, const std::string&) { data_called = true; })),
      std::invalid_argument);
  EXPECT_FALSE(data_called);

  Write("robot.toml",
        "[[subsystems]]\nname = \"auto\"\npath = \"subsystems/auto.toml\"\n");
  Write("subsystems/auto.toml",
        "[subsystem]\nname = \"auto\"\n[trajectories]\ntaxi = "
        "\"a\\u0000b.traj\"\n[motors.m]\ncan_id = 1\n");
  data_called = false;
  EXPECT_THROW(
      static_cast<void>(ResolveRobotConfig(
          Robot(), detail::ParseTomlFile,
          [&](const std::string&, const std::string&) { data_called = true; })),
      std::invalid_argument);
  EXPECT_FALSE(data_called);
}

// REQ-CONTRACT-10, REQ-CONTRACT-17: malformed singular sections in an included
// base file cannot be silently overwritten by an overlay; subsystem files
// refuse framework sections under [subsystem], duplicate keys across
// [subsystem] and top level, and nested defaults; unexpanded include and
// non-positive [robot] rates are rejected.
TEST_F(ManifestTest,
       RejectsMalformedBaseSectionsHeaderCollisionsAndNestedDefaults) {
  const std::string valid_overlay = R"(
include = "base.toml"
[robot]
period_us = 5000
[robot.targets]
teleop = ["teleop"]
[studio]
http_port = 5800
[simulation.battery]
nominal_voltage_v = 12.6
[simulation.chassis]
mass_kg = 50.0
[subsystems.arm.motors.m]
can_id = 1
)";
  Write("robot.toml", valid_overlay);
  for (const char* broken_base : {
           "robot = 1\n",
           "studio = 1\n",
           "simulation = 1\n",
           "subsystems = 1\n",
           "[robot]\ntargets = 1\n",
           "[simulation]\nbattery = 1\n",
           "[simulation]\nchassis = 1\n",
           "[simulation]\nswerve_modules = {}\n",
           "[subsystems]\narm = 1\n",
           "[subsystems.arm]\nmotors = 1\n",
       }) {
    SCOPED_TRACE(broken_base);
    Write("base.toml", broken_base);
    ExpectRobotRefused({"base.toml"});
  }

  // Subsystem files refuse framework section tables placed under [subsystem]
  // and keys duplicated between [subsystem] and top level.
  Write("robot.toml",
        "[[subsystems]]\nname = \"arm\"\npath = \"subsystems/arm.toml\"\n");
  for (const auto& [sub_toml, expected] : {
           std::pair{"[subsystem]\nname = \"arm\"\n"
                     "[subsystem.targets]\nteleop = [\"teleop\"]\n",
                     "[subsystem.targets]"},
           std::pair{"[subsystem]\nname = \"arm\"\n"
                     "[subsystem.motors.m]\ncan_id = 1\n",
                     "[subsystem.motors]"},
           std::pair{"period_us = 5000\n[subsystem]\nname = \"arm\"\n"
                     "period_us = 10000\n",
                     "duplicate key 'period_us'"},
       }) {
    SCOPED_TRACE(sub_toml);
    Write("subsystems/arm.toml", sub_toml);
    ExpectRobotRefused({"subsystems/arm.toml", expected});
  }

  // Nested defaults and non-table [subsystem] in a defaults file are refused.
  Write("subsystems/arm.toml",
        "[subsystem]\nname = \"arm\"\ndefaults = \"defaults.toml\"\n"
        "[motors.m]\ncan_id = 1\n");
  for (const auto& [def_toml, expected] : {
           std::pair{"[subsystem]\ndefaults = \"grandparent.toml\"\n",
                     "nested [subsystem] defaults"},
           std::pair{"subsystem = 1\n", "[subsystem]"},
       }) {
    SCOPED_TRACE(def_toml);
    Write("subsystems/defaults.toml", def_toml);
    ExpectRobotRefused({"defaults.toml", expected});
  }

  // Unexpanded top-level include in ParseRobotConfigString is refused.
  ExpectInvalidNaming(
      [&] {
        static_cast<void>(ParseRobotConfigString("include = \"base.toml\"\n" +
                                                 std::string(kMotor)));
      },
      {"include", "ParseRobotConfig"});

  // Empty field name in teleop assignments is refused.
  ExpectRejected("[subsystems.test.teleop.defaults]\n\"\" = 1.0\n");

  // Non-positive or non-finite [robot] timing/status fields fail even when
  // validate_hardware = false (build-time resolve.cc).
  for (const std::string_view bad_robot : {
           "[robot]\nperiod_us = 0\n",
           "[robot]\ncommand_timeout_us = 0\n",
           "[robot]\nstatus_hz = 0.0\n",
           "[robot]\nstatus_hz = -10.0\n",
           "[robot]\nstatus_hz = nan\n",
           "[robot]\nstatus_hz = inf\n",
       }) {
    SCOPED_TRACE(bad_robot);
    EXPECT_THROW(ParseRobotConfigTable(
                     toml::parse(std::string(bad_robot) + std::string(kMotor)),
                     /*validate_hardware=*/false),
                 std::invalid_argument);
  }
}

// REQ-DEV-56, REQ-DEV-33: ResolveRobotConfig rebases [studio].field_glb and
// [studio].robot_glb relative to the declaring file, emits them to `data`
// (CONFIG_FILES), honors root-over-include overrides, and fails closed when
// missing on disk.
TEST_F(ManifestTest, ResolveRobotConfigRebasesEmitsAndValidatesStudioGlbs) {
  Write("assets/base_field.glb", "glb");
  Write("assets/base_robot.glb", "glb");
  Write("override_robot.glb", "glb");
  Write("assets/base.toml", R"(
[robot]
name = "glb_bot"
period_us = 5000

[studio]
field_glb = "base_field.glb"
robot_glb = "base_robot.glb"

[subsystems.drive.motors.m]
can_id = 1
)");
  Write("robot.toml", R"(
include = "assets/base.toml"
[studio]
robot_glb = "override_robot.glb"
)");

  std::vector<std::pair<std::string, std::string>> data_files;
  const toml::table resolved =
      ResolveRobotConfig(Robot(), detail::ParseTomlFile,
                         [&](const std::string& p, const std::string& label) {
                           data_files.emplace_back(p, label);
                         });
  const std::string expected_field =
      (dir_ / "assets" / "base_field.glb").lexically_normal().string();
  const std::string expected_robot =
      (dir_ / "override_robot.glb").lexically_normal().string();
  EXPECT_EQ(resolved["studio"]["field_glb"].value_or(std::string{}),
            expected_field);
  EXPECT_EQ(resolved["studio"]["robot_glb"].value_or(std::string{}),
            expected_robot);
  EXPECT_EQ(data_files.size(), 2u);
  EXPECT_EQ(data_files[0].first, expected_field);
  EXPECT_NE(data_files[0].second.find("assets/base.toml"), std::string::npos);
  EXPECT_EQ(data_files[1].first, expected_robot);
  EXPECT_NE(data_files[1].second.find("robot.toml"), std::string::npos);

  const auto cfg = ParseRobotConfig(Robot());
  EXPECT_EQ(cfg.studio.field_glb, expected_field);
  EXPECT_EQ(cfg.studio.robot_glb, expected_robot);

  // Missing field_glb or robot_glb fails closed in ResolveRobotConfig, naming
  // the declaring file and field.
  std::filesystem::remove(dir_ / "assets" / "base_field.glb");
  ExpectRobotRefused({"assets/base.toml", "[studio] field_glb"});
  Write("assets/base_field.glb", "glb");
  std::filesystem::remove(dir_ / "override_robot.glb");
  ExpectRobotRefused({"robot.toml", "[studio] robot_glb"});
}

}  // namespace
}  // namespace talos::config
