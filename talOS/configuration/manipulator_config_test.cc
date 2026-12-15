#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_test_support.h"

namespace talos::config {
namespace {

TEST_F(ManifestTest, ParsesHopperAndGraspManipulatorsWithDefaultsAndOffWire) {
  Write("robot.xml", "<mujoco/>\n");
  Write("plain.toml", "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n" +
                          std::string(kMotor));
  const RobotConfig plain = ParseFile("plain.toml");
  ASSERT_TRUE(plain.simulation.mujoco.has_value());
  EXPECT_TRUE(plain.simulation.mujoco->manipulators.empty());

  Write("robot.toml", R"(
[simulation.mujoco]
robot_model = "robot.xml"

[[simulation.mujoco.manipulators]]
name = "intake_hopper"
mode = "hopper"
capture_site = "intake_capture"
gate_joint = "intake_slide_joint"
min_gate_position = 0.2
max_gate_position = 0.35
roller_joint = "intake_roller_joint"
roller_sign = -1.0
min_roller_speed_radps = 8.0
max_capture_speed_mps = 6.5
eject_speed_radps = 6.0
eject_site = "intake_eject"
eject_velocity_mps = 2.5
recapture_cooldown_s = 0.4
slot_sites = ["hopper_slot_0", "hopper_slot_1", "hopper_slot_2"]
capacity = 2
capture_preloaded_in_slots = false
feed_joint = "feeder_joint"
feed_sign = -1.0
min_feed_speed_radps = 5.0
feed_rate_hz = 6.0
release_site = "flywheel_inlet"
release_velocity_mps = 0.5

[[simulation.mujoco.manipulators]]
name = "arm_claw"
mode = "grasp"
capture_site = "claw_capture"
hold_site = "claw_hold"
gate_joint = "claw_joint"
min_gate_position = 0.1
grasp_stiffness_n_per_m = 600.0
grasp_damping_n_per_mps = 30.0
grasp_rot_stiffness_nm_per_rad = 2.0
grasp_rot_damping_nm_per_radps = 0.04
breakaway_force_n = 95.0
breakaway_torque_nm = 12.0
release_on_gate_open = false
)" + std::string(kMotor));

  const RobotConfig cfg = ParseFile("robot.toml");
  ExpectOffWire(cfg, plain);
  ASSERT_TRUE(cfg.simulation.mujoco.has_value());
  ASSERT_EQ(cfg.simulation.mujoco->manipulators.size(), 2u);

  const SimulationManipulatorConfig& hopper =
      cfg.simulation.mujoco->manipulators[0];
  EXPECT_EQ(hopper.name, "intake_hopper");
  EXPECT_EQ(hopper.mode, SimulationManipulatorMode::kHopper);
  EXPECT_EQ(hopper.capture_site, "intake_capture");
  EXPECT_EQ(hopper.gate_joint, "intake_slide_joint");
  EXPECT_EQ(hopper.min_gate_position, 0.2);
  EXPECT_EQ(hopper.max_gate_position, 0.35);
  EXPECT_EQ(hopper.roller_joint, "intake_roller_joint");
  EXPECT_DOUBLE_EQ(hopper.roller_sign, -1.0);
  EXPECT_DOUBLE_EQ(hopper.min_roller_speed_radps, 8.0);
  EXPECT_EQ(hopper.max_capture_speed_mps, 6.5);
  EXPECT_EQ(hopper.eject_speed_radps, 6.0);
  EXPECT_EQ(hopper.eject_site, "intake_eject");
  EXPECT_DOUBLE_EQ(hopper.eject_velocity_mps, 2.5);
  EXPECT_DOUBLE_EQ(hopper.recapture_cooldown_s, 0.4);
  EXPECT_EQ(hopper.slot_sites,
            (std::vector<std::string>{"hopper_slot_0", "hopper_slot_1",
                                      "hopper_slot_2"}));
  EXPECT_EQ(hopper.capacity, 2u);
  EXPECT_FALSE(hopper.capture_preloaded_in_slots);
  EXPECT_EQ(hopper.feed_joint, "feeder_joint");
  EXPECT_DOUBLE_EQ(hopper.feed_sign, -1.0);
  EXPECT_DOUBLE_EQ(hopper.min_feed_speed_radps, 5.0);
  EXPECT_DOUBLE_EQ(hopper.feed_rate_hz, 6.0);
  EXPECT_EQ(hopper.release_site, "flywheel_inlet");
  EXPECT_DOUBLE_EQ(hopper.release_velocity_mps, 0.5);

  const SimulationManipulatorConfig& grasp =
      cfg.simulation.mujoco->manipulators[1];
  EXPECT_EQ(grasp.name, "arm_claw");
  EXPECT_EQ(grasp.mode, SimulationManipulatorMode::kGrasp);
  EXPECT_EQ(grasp.capture_site, "claw_capture");
  EXPECT_EQ(grasp.hold_site, "claw_hold");
  EXPECT_EQ(grasp.gate_joint, "claw_joint");
  EXPECT_EQ(grasp.min_gate_position, 0.1);
  EXPECT_EQ(grasp.max_gate_position, std::nullopt);
  EXPECT_DOUBLE_EQ(grasp.eject_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(grasp.grasp_stiffness_n_per_m, 600.0);
  EXPECT_DOUBLE_EQ(grasp.grasp_damping_n_per_mps, 30.0);
  EXPECT_DOUBLE_EQ(grasp.grasp_rot_stiffness_nm_per_rad, 2.0);
  EXPECT_DOUBLE_EQ(grasp.grasp_rot_damping_nm_per_radps, 0.04);
  EXPECT_DOUBLE_EQ(grasp.breakaway_force_n, 95.0);
  EXPECT_EQ(grasp.breakaway_torque_nm, 12.0);
  EXPECT_FALSE(grasp.release_on_gate_open);
}

TEST_F(ManifestTest, AppliesSensibleDefaultsForMinimalHopperAndGrasp) {
  Write("robot.xml", "<mujoco/>\n");
  Write("robot.toml", R"(
[simulation.mujoco]
robot_model = "robot.xml"

[[simulation.mujoco.manipulators]]
name = "h"
mode = "hopper"
capture_site = "cap"
slot_sites = ["s0", "s1"]
feed_joint = "fj"
release_site = "rel"

[[simulation.mujoco.manipulators]]
name = "g"
mode = "grasp"
capture_site = "cap_g"
hold_site = "hold_g"
)" + std::string(kMotor));

  const RobotConfig cfg = ParseFile("robot.toml");
  ASSERT_EQ(cfg.simulation.mujoco->manipulators.size(), 2u);
  const auto& h = cfg.simulation.mujoco->manipulators[0];
  EXPECT_EQ(h.capacity, 2u);
  EXPECT_TRUE(h.capture_preloaded_in_slots);
  EXPECT_DOUBLE_EQ(h.roller_sign, 1.0);
  EXPECT_DOUBLE_EQ(h.feed_sign, 1.0);
  EXPECT_DOUBLE_EQ(h.min_feed_speed_radps, 1.0);
  EXPECT_DOUBLE_EQ(h.feed_rate_hz, 4.0);
  EXPECT_DOUBLE_EQ(h.eject_velocity_mps, 2.0);
  EXPECT_DOUBLE_EQ(h.recapture_cooldown_s, 0.35);

  const auto& g = cfg.simulation.mujoco->manipulators[1];
  EXPECT_DOUBLE_EQ(g.eject_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(g.grasp_stiffness_n_per_m, 400.0);
  EXPECT_DOUBLE_EQ(g.grasp_damping_n_per_mps, 25.0);
  EXPECT_DOUBLE_EQ(g.grasp_rot_stiffness_nm_per_rad, 4.0);
  EXPECT_DOUBLE_EQ(g.grasp_rot_damping_nm_per_radps, 0.05);
  EXPECT_DOUBLE_EQ(g.breakaway_force_n, 80.0);
  EXPECT_EQ(g.breakaway_torque_nm, std::nullopt);
  EXPECT_TRUE(g.release_on_gate_open);
}

TEST_F(ManifestTest, RejectsInvalidManipulatorConfigsFailClosed) {
  Write("robot.xml", "<mujoco/>\n");
  const std::string hdr = "[simulation.mujoco]\nrobot_model = \"robot.xml\"\n";
  const std::string hopper_base =
      hdr +
      "[[simulation.mujoco.manipulators]]\n"
      "name = \"h\"\nmode = \"hopper\"\ncapture_site = \"cap\"\n"
      "slot_sites = [\"s0\"]\n";
  const std::string grasp_base =
      hdr +
      "[[simulation.mujoco.manipulators]]\n"
      "name = \"g\"\nmode = \"grasp\"\ncapture_site = \"cap\"\n"
      "hold_site = \"hold\"\n";

  const std::vector<std::pair<std::string, std::vector<const char*>>> cases = {
      {hdr + "manipulators = 1\n", {"manipulators"}},
      {hdr + "manipulators = [1]\n", {"manipulators[0]"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nmode = \"hopper\"\n",
       {"name"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nname = \"x\"\n"
             "mode = \"magic\"\ncapture_site = \"c\"\n",
       {"mode", "magic"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nname = \"x\"\n"
             "mode = \"hopper\"\ncapture_site = \"c\"\n",
       {"slot_sites"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nname = \"x\"\n"
             "mode = \"hopper\"\ncapture_site = \"c\"\nslot_sites = []\n",
       {"slot_sites"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nname = \"x\"\n"
             "mode = \"hopper\"\ncapture_site = \"c\"\n"
             "slot_sites = [\"a\", \"a\"]\n",
       {"slot_sites", "twice"}},
      {hopper_base + "capacity = 0\n", {"capacity"}},
      {hopper_base + "capacity = 2\n", {"capacity"}},
      {hopper_base + "min_gate_position = 0.1\n", {"gate_joint"}},
      {hopper_base + "gate_joint = \"g\"\nmin_gate_position = 0.5\n"
                     "max_gate_position = 0.2\n",
       {"min_gate_position", "max_gate_position"}},
      {hopper_base + "roller_sign = 1.0\n", {"roller_joint"}},
      {hopper_base + "roller_joint = \"r\"\nroller_sign = 2.0\n",
       {"roller_sign"}},
      {hopper_base + "min_roller_speed_radps = 5.0\n", {"roller_joint"}},
      {hopper_base + "roller_joint = \"r\"\nmin_roller_speed_radps = -1.0\n",
       {"min_roller_speed_radps"}},
      {hopper_base + "max_capture_speed_mps = 0.0\n",
       {"max_capture_speed_mps"}},
      {hopper_base + "eject_speed_radps = 5.0\n", {"eject_speed_radps"}},
      {hopper_base + "release_site = \"inlet\"\n", {"feed_joint"}},
      {hopper_base + "release_velocity_mps = 1.0\n", {"release_site"}},
      {hopper_base + "feed_sign = 1.0\n", {"feed_joint"}},
      {hopper_base + "hold_site = \"bad_cross_mode\"\n", {"hold_site"}},
      {hopper_base + "unknown_knob = 1\n", {"unknown_knob"}},
      {hdr + "[[simulation.mujoco.manipulators]]\nname = \"g\"\n"
             "mode = \"grasp\"\ncapture_site = \"c\"\n",
       {"hold_site"}},
      {grasp_base + "slot_sites = [\"s0\"]\n", {"slot_sites"}},
      {grasp_base + "grasp_stiffness_n_per_m = 0.0\n",
       {"grasp_stiffness_n_per_m"}},
      {grasp_base + "breakaway_force_n = -10.0\n", {"breakaway_force_n"}},
      {grasp_base + "breakaway_torque_nm = 0.0\n", {"breakaway_torque_nm"}},
      {grasp_base + "eject_speed_radps = 5.0\n", {"roller_joint"}},
      {hopper_base +
           "[[simulation.mujoco.manipulators]]\nname = \"h\"\n"
           "mode = \"grasp\"\ncapture_site = \"c2\"\nhold_site = \"h2\"\n",
       {"duplicate", "'h'"}},
  };

  for (const auto& [content, expected] : cases) {
    SCOPED_TRACE(content);
    Write("robot.toml", content + std::string(kMotor));
    ExpectInvalidNamingRange([&] { static_cast<void>(ParseFile()); }, expected);
  }
}

}  // namespace
}  // namespace talos::config
