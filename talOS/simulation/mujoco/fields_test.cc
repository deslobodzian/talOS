// Component tier (REQ-DEV-37, REQ-DEV-40): MujocoGatewayExtension field_model
// loading, default_field fallback, compiled `field_centre` start-pose bounds
// checking (config [simulation.start_pose] checked against 2 * field_centre;
// --start-pose and fields without field_centre unrestricted), and custom
// GameRulesFactory injection.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/sim_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/mujoco/arena/rules.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

constexpr std::string_view kProbeRobot = R"(<mujoco><worldbody>
  <body name="probe_base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
  </body>
</worldbody></mujoco>)";

std::string ArenaXml() {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv("ARENA_XML");
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", ARENA_XML unset");
  }
  return runfiles->Rlocation(path);
}

config::RobotConfig MakeConfig(const std::string& name,
                               const std::string& field_source,
                               const std::string& extra_toml = "") {
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / name;
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "robot.xml") << kProbeRobot;
  if (!field_source.empty()) {
    std::filesystem::remove(dir / "field.xml");
    std::filesystem::copy_file(field_source, dir / "field.xml");
  }
  std::ofstream(dir / "robot.toml")
      << "[robot]\nname = \"" << name
      << "\"\nperiod_us = 5000\ncommand_timeout_us = 100000\n\n"
      << "[subsystems]\n\n"
      << extra_toml << "\n[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
      << (field_source.empty() ? "" : "field_model = \"field.xml\"\n");
  return config::ParseRobotConfig((dir / "robot.toml").string());
}

// REQ-DEV-37, REQ-DEV-40: field_model loads the configured field, empty
// field_model falls back to default_field (or flat carpet when unset), and
// make_rules attaches custom GameRules to the compiled world.
TEST(MujocoGatewayFields, LoadsFieldModelDefaultFieldAndCustomGameRules) {
  InstallMujocoProcessHandlers();
  // Explicit field_model + custom GameRulesFactory.
  {
    const config::RobotConfig cfg = MakeConfig("explicit_field", ArenaXml());
    MujocoGatewayExtension ext(
        {.make_rules = &MakeArenaRules, .tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    ASSERT_NO_THROW(ext.Configure(cfg, options, backend));
    ASSERT_NE(ext.plant(), nullptr);
    EXPECT_EQ(ext.game_pieces().pieces_count(), 16u);
    ext.AfterTick(1000);
    EXPECT_EQ(ext.match_state().pieces_in_play_count(), 8u);
  }
  // Empty field_model falls back to Options::default_field.
  {
    const config::RobotConfig cfg = MakeConfig("default_field", "");
    MujocoGatewayExtension ext({.default_field = [] { return ArenaXml(); },
                                .make_rules = &MakeArenaRules,
                                .tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    ASSERT_NO_THROW(ext.Configure(cfg, options, backend));
    EXPECT_EQ(ext.game_pieces().pieces_count(), 16u);
  }
  // Empty field_model and no default_field selects the flat carpet.
  {
    const config::RobotConfig cfg = MakeConfig("flat_carpet", "");
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    ASSERT_NO_THROW(ext.Configure(cfg, options, backend));
    EXPECT_EQ(ext.game_pieces().pieces_count(), 0u);
    EXPECT_GE(mj_name2id(ext.plant()->model(), mjOBJ_GEOM, "carpet_piece"), 0);
  }
}

// REQ-DEV-37, REQ-DEV-40: when [simulation.start_pose] is set and the compiled
// world has world-body site `field_centre` with positive x and y, Configure
// enforces 0 <= x_m <= 2*pos[0] and 0 <= y_m <= 2*pos[1]; --start-pose
// (options without config start_pose) and worlds without field_centre impose
// no box.
TEST(MujocoGatewayFields, ChecksConfigStartPoseAgainstCompiledFieldCentre) {
  InstallMujocoProcessHandlers();
  // Edges of arena.xml (field_centre = (8, 4, 0) -> [0, 16] x [0, 8]) pass.
  for (const auto& [name, pose] : {
           std::pair{"origin",
                     "[simulation.start_pose]\nx_m = 0.0\ny_m = 0.0\n"
                     "yaw_rad = 0.0\n"},
           std::pair{"far_corner",
                     "[simulation.start_pose]\nx_m = 16.0\ny_m = 8.0\n"
                     "yaw_rad = 1.5\n"},
       }) {
    SCOPED_TRACE(name);
    const config::RobotConfig cfg =
        MakeConfig(std::string("edge_") + name, ArenaXml(), pose);
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_NO_THROW(ext.Configure(cfg, options, backend));
  }
  // Off either axis on either side throws naming [simulation.start_pose]
  // x_m/y_m.
  for (const auto& [name, pose, key] : {
           std::tuple{"x_low",
                      "[simulation.start_pose]\nx_m = -0.01\ny_m = 4.0\n"
                      "yaw_rad = 0.0\n",
                      "[simulation.start_pose] x_m"},
           std::tuple{"x_high",
                      "[simulation.start_pose]\nx_m = 16.01\ny_m = 4.0\n"
                      "yaw_rad = 0.0\n",
                      "[simulation.start_pose] x_m"},
           std::tuple{"y_low",
                      "[simulation.start_pose]\nx_m = 8.0\ny_m = -0.01\n"
                      "yaw_rad = 0.0\n",
                      "[simulation.start_pose] y_m"},
           std::tuple{"y_high",
                      "[simulation.start_pose]\nx_m = 8.0\ny_m = 8.01\n"
                      "yaw_rad = 0.0\n",
                      "[simulation.start_pose] y_m"},
       }) {
    SCOPED_TRACE(name);
    const config::RobotConfig cfg =
        MakeConfig(std::string("off_") + name, ArenaXml(), pose);
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    try {
      ext.Configure(cfg, options, backend);
      FAIL() << "off-field pose accepted";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string_view(e.what()).find(key), std::string_view::npos)
          << e.what();
    }
  }
  // --start-pose (options only, config start_pose unset) bypasses floor bounds.
  {
    const config::RobotConfig cfg = MakeConfig("flag_off_floor", ArenaXml());
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options{.start_x_m = -5.0, .start_y_m = 25.0};
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_NO_THROW(ext.Configure(cfg, options, backend));
  }
  // Flat carpet has no field_centre site -> imposes no floor box.
  {
    const config::RobotConfig cfg = MakeConfig(
        "flat_off_floor", "",
        "[simulation.start_pose]\nx_m = -5.0\ny_m = 25.0\nyaw_rad = 0.0\n");
    MujocoGatewayExtension ext({.tests_only_skip_writes = true});
    hardware::sim::PhysicsOptions options;
    hardware::sim::PhysicsSimBackend backend(options);
    EXPECT_NO_THROW(ext.Configure(cfg, options, backend));
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
