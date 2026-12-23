#include "talOS/simulation/mujoco/manipulator.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/simulation_config.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"

namespace talos::simulation::mujoco {
namespace {

using config::SimulationManipulatorConfig;
using config::SimulationManipulatorMode;
using hardware::sim::PlantDrive;
using hardware::sim::PlantInput;
using hardware::sim::PlantMotor;
using plant_test::At;
using plant_test::Bind;
using plant_test::FieldXml;
using plant_test::Make;
using plant_test::Motor;
using plant_test::RobotXml;
using talos::testing::ScopedTempDir;
using talos::testing::ThrowsContaining;

constexpr double kPieceRadiusM = 0.075;

std::string PieceBodyXml(const std::string& name, double x, double y, double z,
                         double mass_kg = 0.215,
                         double radius_m = kPieceRadiusM) {
  return "<body name=\"" + name + "\" pos=\"" + std::to_string(x) + " " +
         std::to_string(y) + " " + std::to_string(z) + "\"><freejoint name=\"" +
         name + "_jnt\"/><geom name=\"" + name +
         "_geom\" type=\"sphere\" size=\"" + std::to_string(radius_m) +
         "\" mass=\"" + std::to_string(mass_kg) +
         "\" contype=\"2\" conaffinity=\"15\" friction=\"0.7 0.005 0.0001\"/>"
         "</body>";
}

// Free-chassis robot with a sliding intake deployer (-X), intake roller,
// ordered hopper slots, rangefinder beam break across slot 0, feeder roller,
// and a scripted shooter.
std::string HopperRobotXml() {
  return RobotXml(
      R"(
      <body name="chassis" pos="0 0 0.05">
        <freejoint name="chassis_joint" align="false"/>
        <inertial pos="0 0 0.15" mass="40" diaginertia="2.0 2.0 3.0"/>
        <geom name="base" type="box" pos="0 0 0.05" size="0.35 0.35 0.05"
              contype="4" conaffinity="21"/>
        <body name="intake_deployer" pos="-0.35 0 0.10">
          <joint name="deploy_joint" type="slide" axis="-1 0 0"
                 limited="true" range="0 0.30" damping="1.0" armature="0.05"/>
          <inertial pos="0 0 0" mass="2.0" diaginertia="0.02 0.02 0.02"/>
          <body name="intake_roller" pos="-0.10 0 0.0">
            <joint name="roller_joint" type="hinge" axis="0 1 0"
                   armature="0.001"/>
            <inertial pos="0 0 0" mass="0.3" diaginertia="0.002 0.002 0.002"/>
          </body>
          <site name="intake_capture" type="box" pos="-0.15 0 0.0"
                size="0.14 0.30 0.14" xyaxes="-1 0 0 0 -1 0"/>
          <site name="intake_eject" type="sphere" pos="-0.28 0 0.04"
                size="0.02" xyaxes="-1 0 0 0 -1 0"/>
        </body>
        <body name="feeder_roller" pos="0.15 0 0.25">
          <joint name="feeder_joint" type="hinge" axis="0 1 0"
                 armature="0.001"/>
          <inertial pos="0 0 0" mass="0.3" diaginertia="0.002 0.002 0.002"/>
        </body>
        <body name="flywheel_body" pos="0.25 0 0.40">
          <joint name="flywheel_joint" type="hinge" axis="0 1 0"
                 armature="0.005"/>
          <inertial pos="0 0 0" mass="0.8" diaginertia="0.003 0.004 0.003"/>
        </body>
        <site name="hopper_slot_0" pos="0.05 0 0.28" size="0.02"/>
        <site name="hopper_slot_1" pos="-0.10 0 0.28" size="0.02"/>
        <site name="hopper_slot_2" pos="-0.25 0 0.28" size="0.02"/>
        <site name="beam_break_site" pos="0.05 -0.25 0.28" zaxis="0 1 0"
              size="0.01"/>
        <site name="flywheel_inlet" type="box" pos="0.22 0 0.30"
              size="0.09 0.20 0.09"/>
        <site name="flywheel_exit" pos="0.35 0 0.52"
              xyaxes="0.707107 0 0.707107 0 1 0" size="0.02"/>
      </body>
      )",
      R"(
      <actuator>
        <motor name="deploy" joint="deploy_joint"/>
        <motor name="roller" joint="roller_joint"/>
        <motor name="feeder" joint="feeder_joint"/>
        <motor name="flywheel" joint="flywheel_joint"/>
      </actuator>
      <sensor>
        <rangefinder name="beam_break" site="beam_break_site" cutoff="0.50"/>
      </sensor>
      <custom>
        <numeric name="flywheel_shooter" data="0.5 0.0508"/>
      </custom>
      )",
      R"(<default><geom contype="4" conaffinity="21"/></default>)");
}

SimulationManipulatorConfig MakeHopperConfig() {
  SimulationManipulatorConfig cfg;
  cfg.name = "intake_hopper";
  cfg.mode = SimulationManipulatorMode::kHopper;
  cfg.capture_site = "intake_capture";
  cfg.eject_site = "intake_eject";
  cfg.gate_joint = "deploy_joint";
  cfg.min_gate_position = 0.18;
  cfg.roller_joint = "roller_joint";
  cfg.roller_sign = 1.0;
  cfg.min_roller_speed_radps = 5.0;
  cfg.eject_speed_radps = 5.0;
  cfg.eject_velocity_mps = 2.5;
  cfg.recapture_cooldown_s = 0.4;
  cfg.slot_sites = {"hopper_slot_0", "hopper_slot_1", "hopper_slot_2"};
  cfg.capacity = 3;
  cfg.capture_preloaded_in_slots = true;
  cfg.feed_joint = "feeder_joint";
  cfg.feed_sign = 1.0;
  cfg.min_feed_speed_radps = 5.0;
  cfg.feed_rate_hz = 10.0;
  cfg.release_site = "flywheel_inlet";
  cfg.release_velocity_mps = 0.0;
  return cfg;
}

// Welded base with a 1-DoF pitching arm (hinge about +Y; +theta pitches down
// in +X/-Z, -theta pitches up in +X/+Z) and a sliding claw gate + roller.
std::string GraspArmRobotXml() {
  return RobotXml(
      R"(
      <body name="base" pos="0 0 0.90">
        <inertial pos="0 0 0" mass="30" diaginertia="1 1 1"/>
        <geom name="post" type="box" pos="0 0 -0.40" size="0.10 0.10 0.40"
              contype="4" conaffinity="21"/>
        <body name="arm" pos="0 0 0">
          <joint name="arm_joint" type="hinge" axis="0 1 0"
                 limited="true" range="-0.5 0.5" damping="4.0" armature="0.08"/>
          <inertial pos="0.30 0 0" mass="1.5" diaginertia="0.05 0.05 0.05"/>
          <geom name="arm_bar" type="box" pos="0.25 0 0" size="0.25 0.03 0.03"
                contype="4" conaffinity="21"/>
          <body name="claw_finger" pos="0.55 0 0">
            <joint name="claw_joint" type="slide" axis="0 1 0"
                   limited="true" range="0 0.12" damping="0.5" armature="0.02"/>
            <inertial pos="0 0 0" mass="0.2" diaginertia="0.002 0.002 0.002"/>
            <geom name="finger_geom" type="box" pos="0 0.08 0"
                  size="0.04 0.01 0.04" contype="4" conaffinity="21"/>
          </body>
          <body name="ee_roller" pos="0.55 0 0.08">
            <joint name="ee_roller_joint" type="hinge" axis="0 1 0"
                   armature="0.001"/>
            <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
          </body>
          <site name="claw_capture" type="box" pos="0.60 0 0"
                size="0.14 0.14 0.14"/>
          <site name="claw_hold" pos="0.60 0 0" size="0.02"/>
        </body>
      </body>
      )",
      R"(
      <contact>
        <exclude body1="base" body2="arm"/>
        <exclude body1="arm" body2="claw_finger"/>
      </contact>
      <actuator>
        <motor name="arm" joint="arm_joint"/>
        <motor name="claw" joint="claw_joint"/>
        <motor name="ee_roller" joint="ee_roller_joint"/>
      </actuator>
      )",
      R"(<default><geom contype="4" conaffinity="21"/></default>)");
}

SimulationManipulatorConfig MakeGraspConfig() {
  SimulationManipulatorConfig cfg;
  cfg.name = "arm_grasp";
  cfg.mode = SimulationManipulatorMode::kGrasp;
  cfg.capture_site = "claw_capture";
  cfg.hold_site = "claw_hold";
  cfg.gate_joint = "claw_joint";
  cfg.min_gate_position = 0.06;
  cfg.roller_joint = "ee_roller_joint";
  cfg.roller_sign = 1.0;
  cfg.min_roller_speed_radps = 0.0;
  cfg.eject_speed_radps = 8.0;
  cfg.eject_velocity_mps = 1.5;
  cfg.recapture_cooldown_s = 0.5;
  cfg.grasp_stiffness_n_per_m = 600.0;
  cfg.grasp_damping_n_per_mps = 30.0;
  cfg.grasp_rot_stiffness_nm_per_rad = 4.0;
  cfg.grasp_rot_damping_nm_per_radps = 0.05;
  cfg.breakaway_force_n = 60.0;
  cfg.release_on_gate_open = true;
  return cfg;
}

double Dist3(const mjtNum* a, const mjtNum* b) {
  const double dx = a[0] - b[0];
  const double dy = a[1] - b[1];
  const double dz = a[2] - b[2];
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

TEST(ManipulatorTest, HopperRefusesCaptureWhenStowedOrRollersOffOrReversed) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  // Robot at (2, 2, 0.05): stowed capture_site center is at x = 2 - 0.50
  // = 1.50; deployed (ext=0.25..0.30) capture_site center is at x = 1.25..1.20.
  const std::string field =
      FieldXml(PieceBodyXml("ball_stowed", 1.50, 2.0, 0.10) +
                   PieceBodyXml("ball_deployed", 1.22, 2.0, 0.10),
               "", /*dual_carpet=*/true);
  auto plant = Make("hopper_gates", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors);

  const SimulationManipulatorConfig cfg = MakeHopperConfig();
  std::unique_ptr<WorldRules> rules = MakeManipulatorRules(
      *plant->model(), plant->robot_root_body(), std::span(&cfg, 1));
  auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
  ASSERT_NE(manip, nullptr);
  plant->AddRules(*rules);

  // 1. Stowed gate + rollers spinning forward -> MUST refuse capture!
  std::vector<PlantDrive> drives(motors.size());
  for (PlantDrive& d : drives) d.back_emf = true;
  drives[0].volts = -4.0;  // keep stowed at 0
  drives[1].volts = 6.0;   // rollers forward
  ASSERT_TRUE(plant->Step(30, drives));
  EXPECT_EQ(manip->held_count(0), 0u);
  EXPECT_EQ(manip->captures(0), 0u);

  // Stop rollers with back-EMF braking while still stowed.
  drives[1].volts = 0.0;
  ASSERT_TRUE(plant->Step(40, drives));
  EXPECT_EQ(manip->held_count(0), 0u);

  // 2. Extend deployer past min_gate_position, rollers OFF -> MUST refuse!
  drives[0].volts = 6.0;
  drives[1].volts = 0.0;
  ASSERT_TRUE(plant->Step(40, drives));
  EXPECT_EQ(manip->held_count(0), 0u);

  // 3. Deployed, rollers spinning in REVERSE -> MUST refuse!
  drives[1].volts = -6.0;
  ASSERT_TRUE(plant->Step(25, drives));
  EXPECT_EQ(manip->held_count(0), 0u);

  // 4. Deployed + rollers spinning FORWARD -> captures ball_deployed cleanly!
  drives[1].volts = 6.0;
  ASSERT_TRUE(plant->Step(25, drives));
  EXPECT_GE(manip->held_count(0), 1u);
  EXPECT_GE(manip->captures(0), 1u);
}

TEST(ManipulatorTest,
     HopperHoldsWithoutSpillUnderHardDrivingAndSpinningAndTriggersBeamBreak) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::vector<PlantInput> inputs = {
      PlantInput{"beam_break", "beam_break"},
  };
  // Place two pieces directly at hopper_slot_0 and hopper_slot_1 (t=0 preloads)
  // relative to chassis start pose (2.0, 2.0, 0.05).
  const std::string field = FieldXml(
      PieceBodyXml("p0", 2.05, 2.0, 0.33) + PieceBodyXml("p1", 1.90, 2.0, 0.33),
      "", /*dual_carpet=*/true);
  auto plant = Make("hopper_hold", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors, inputs);

  const SimulationManipulatorConfig cfg = MakeHopperConfig();
  std::unique_ptr<WorldRules> rules = MakeManipulatorRules(
      *plant->model(), plant->robot_root_body(), std::span(&cfg, 1));
  auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
  ASSERT_NE(manip, nullptr);
  plant->AddRules(*rules);

  std::vector<PlantDrive> drives(motors.size());
  ASSERT_TRUE(plant->Step(5, drives));
  EXPECT_EQ(manip->preloaded_count(0), 2u);
  EXPECT_EQ(manip->held_count(0), 2u);
  // Rangefinder aimed across hopper_slot_0 sees the held ball even though
  // robot/piece collisions are disabled while held.
  EXPECT_TRUE(plant->input_closed(0));

  // Impart hard linear velocity + high yaw spin to chassis via a helper rule
  // wouldn't even be needed if we read directly, wait: we can use a tiny rule
  // to drive the free chassis fast and spin hard (4 m/s, 8 rad/s yaw)!
  // Let's step with a chassis-velocity driver on a second plant or verify
  // directly by re-running with a velocity-perturbing WorldRules.
  class HardDriveRule final : public WorldRules {
   public:
    explicit HardDriveRule(int root) : root_(root) {}
    void Attach(const mjModel& model, mjData&) override {
      dof_ = model.jnt_dofadr[model.body_jntadr[root_]];
    }
    bool AfterStep(mjModel&, mjData& data, uint64_t step,
                   const MatchInput&) override {
      // Aggressive S-curve acceleration & hard yaw spin.
      data.qvel[dof_ + 0] = 4.0 * std::cos(0.05 * static_cast<double>(step));
      data.qvel[dof_ + 1] = 4.0 * std::sin(0.05 * static_cast<double>(step));
      data.qvel[dof_ + 5] = 8.0;
      return true;
    }
    std::string_view failure() const override { return {}; }

   private:
    int root_;
    int dof_{-1};
  };

  auto plant2 = Make("hopper_spin", HopperRobotXml(), motors,
                     PlantModel{.start_x_m = 4.0, .start_y_m = 4.0},
                     FieldXml(PieceBodyXml("p0", 4.05, 4.0, 0.33) +
                                  PieceBodyXml("p1", 3.90, 4.0, 0.33),
                              "", /*dual_carpet=*/true));
  Bind(*plant2, motors, inputs);
  std::unique_ptr<WorldRules> rules2 = MakeManipulatorRules(
      *plant2->model(), plant2->robot_root_body(), std::span(&cfg, 1));
  auto* manip2 = dynamic_cast<ManipulatorRules*>(rules2.get());
  HardDriveRule driver(plant2->robot_root_body());
  plant2->AddRules(*rules2);
  plant2->AddRules(driver);

  const mjModel* m2 = plant2->model();
  const int s0 = mj_name2id(m2, mjOBJ_SITE, "hopper_slot_0");
  const int s1 = mj_name2id(m2, mjOBJ_SITE, "hopper_slot_1");
  const int b0 = mj_name2id(m2, mjOBJ_BODY, "p0");
  const int b1 = mj_name2id(m2, mjOBJ_BODY, "p1");
  const int q0 = m2->jnt_qposadr[m2->body_jntadr[b0]];
  const int q1 = m2->jnt_qposadr[m2->body_jntadr[b1]];

  double max_err_m = 0.0;
  for (int k = 0; k < 100; ++k) {
    ASSERT_TRUE(plant2->Step(1, drives));
    const mjData* d2 = plant2->data();
    EXPECT_EQ(manip2->held_count(0), 2u);
    max_err_m =
        std::max(max_err_m, Dist3(d2->qpos + q0, At(d2->site_xpos, 3, s0)));
    max_err_m =
        std::max(max_err_m, Dist3(d2->qpos + q1, At(d2->site_xpos, 3, s1)));
  }
  EXPECT_LT(max_err_m, 0.01);
  EXPECT_TRUE(plant2->input_closed(0));
}

TEST(ManipulatorTest, HopperFeedsToScriptedShooterAndReverseEjectsCleanly) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::vector<PlantInput> inputs = {
      PlantInput{"beam_break", "beam_break"},
  };
  const std::string field = FieldXml(PieceBodyXml("p0", 2.05, 2.0, 0.33) +
                                         PieceBodyXml("p1", 1.90, 2.0, 0.33) +
                                         PieceBodyXml("p2", 1.75, 2.0, 0.33),
                                     "", /*dual_carpet=*/true);
  auto plant = Make("hopper_shoot", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors, inputs);

  const SimulationManipulatorConfig cfg = MakeHopperConfig();
  std::unique_ptr<WorldRules> manip_rules = MakeManipulatorRules(
      *plant->model(), plant->robot_root_body(), std::span(&cfg, 1));
  std::unique_ptr<WorldRules> shooter_rules =
      MakeScriptedShooters(*plant->model(), motors);
  auto* manip = dynamic_cast<ManipulatorRules*>(manip_rules.get());
  auto* shooter = dynamic_cast<ScriptedShooters*>(shooter_rules.get());
  ASSERT_NE(manip, nullptr);
  ASSERT_NE(shooter, nullptr);
  // ManipulatorRules MUST run before ScriptedShooters for same-step handoff!
  plant->AddRules(*manip_rules);
  plant->AddRules(*shooter_rules);

  // Spin up flywheel first while feeder is off -> all 3 preloads stay held.
  const auto steps_for = [](const MujocoPlant& p, double s) {
    return std::max(
        1, static_cast<int>(std::llround(s / p.model()->opt.timestep)));
  };
  std::vector<PlantDrive> drives(motors.size());
  drives[3].volts = 10.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.20), drives));
  EXPECT_EQ(manip->preloaded_count(0), 3u);
  EXPECT_EQ(manip->held_count(0), 3u);
  EXPECT_EQ(shooter->shots(), 0u);
  EXPECT_TRUE(plant->input_closed(0));

  // Reversing rollers while STOWED must NOT eject!
  drives[0].volts = -4.0;  // keep stowed at 0 (< min_gate_position 0.18)
  drives[1].volts = -8.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.10), drives));
  EXPECT_EQ(manip->ejects(0), 0u);
  EXPECT_EQ(manip->held_count(0), 3u);

  // Deploy intake + reverse rollers -> ejects at least 1 piece (slot 2, intake
  // side) out intake_eject along robot -X (eject_site +X)!
  for (PlantDrive& d : drives) d.back_emf = true;
  drives[0].volts = 6.0;
  drives[1].volts = -8.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.175), drives));
  EXPECT_GE(manip->ejects(0), 1u);
  // Stow intake and brake intake rollers to a stop before feeding.
  drives[0].volts = -6.0;
  drives[1].volts = 0.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.125), drives));
  const uint32_t held_after_eject = manip->held_count(0);
  EXPECT_LT(held_after_eject, 3u);
  EXPECT_GE(held_after_eject, 1u);
  // Ejected piece p2 should have moved in -X away from robot and restored
  // effective collision bits without mutating mjModel!
  const mjModel* m = plant->model();
  const int p2_body = mj_name2id(m, mjOBJ_BODY, "p2");
  const int p2_geom = m->body_geomadr[p2_body];
  const EffectiveGeomContact p2_c =
      GetEffectiveGeomContact(*m, *plant->data(), p2_geom);
  EXPECT_EQ(p2_c.contype, 2);
  EXPECT_EQ(p2_c.conaffinity, 15);
  EXPECT_LT(At(plant->data()->xpos, 3, p2_body)[0], 1.50);

  // Keep flywheel spinning and spin feeder forward -> remaining pieces advance
  // into flywheel_inlet and launch via ScriptedShooters!
  drives[2].volts = 8.0;
  drives[3].volts = 10.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.50), drives));
  EXPECT_EQ(manip->held_count(0), 0u);
  EXPECT_EQ(manip->releases(0), held_after_eject);
  EXPECT_EQ(shooter->shots(), held_after_eject);
  EXPECT_FALSE(plant->input_closed(0));
}

TEST(ManipulatorTest, HopperEnforcesCapacityAndMaxCaptureSpeed) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::string field = FieldXml(PieceBodyXml("c0", 1.22, 1.90, 0.10) +
                                         PieceBodyXml("c1", 1.22, 2.00, 0.10) +
                                         PieceBodyXml("c2", 1.22, 2.10, 0.10),
                                     "", /*dual_carpet=*/true);
  auto plant = Make("hopper_cap", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors);

  SimulationManipulatorConfig cfg = MakeHopperConfig();
  cfg.capacity = 2;
  cfg.max_capture_speed_mps = 3.0;
  std::unique_ptr<WorldRules> rules = MakeManipulatorRules(
      *plant->model(), plant->robot_root_body(), std::span(&cfg, 1));
  auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
  ASSERT_NE(manip, nullptr);
  plant->AddRules(*rules);

  std::vector<PlantDrive> drives(motors.size());
  drives[0].volts = 6.0;
  drives[1].volts = 8.0;
  const int capture_steps = std::max(
      1, static_cast<int>(std::llround(0.30 / plant->model()->opt.timestep)));
  ASSERT_TRUE(plant->Step(capture_steps, drives));
  EXPECT_EQ(manip->held_count(0), 2u);
  EXPECT_EQ(manip->captures(0), 2u);
}

TEST(ManipulatorTest, GraspLoadsArmWithRealMassBreaksAwayAndDropsOntoShelf) {
  const std::vector<PlantMotor> motors = {
      Motor("arm", 25.0),
      Motor("claw", 10.0),
      Motor("ee_roller", 2.0),
  };

  // Helper to build a grasp arm world with optional heavy piece (1.5 kg) and
  // an elevated shelf below the hold site (top at z = 0.25 m).
  const auto make_world = [&](bool with_piece, bool with_wall) {
    std::string extra =
        R"(<geom name="shelf" type="box" pos="0.60 0 0.20" size="0.35 0.35 0.05"
                 contype="1" conaffinity="0"/>)";
    if (with_wall) {
      // Rigid overhang at x in [0.58, 0.82], bottom z = 1.03 m so coral
      // (x = 0.60, r = 0.06 m) hits it while arm_bar (x <= 0.50) swings past.
      extra +=
          R"(<geom name="crash_wall" type="box" pos="0.70 0 1.08"
                   size="0.12 0.30 0.05" contype="1" conaffinity="0"/>)";
    }
    if (with_piece) {
      // Piece starts at claw_hold (0.60, 0, 0.90), heavy 1.5 kg!
      extra += PieceBodyXml("coral", 0.60, 0.0, 0.90, /*mass_kg=*/1.5,
                            /*radius_m=*/0.06);
    }
    return Make(with_piece ? "grasp_loaded" : "grasp_empty", GraspArmRobotXml(),
                motors, PlantModel{},
                FieldXml(extra, "", /*dual_carpet=*/true));
  };

  // 1. Compare arm equilibrium sag angle under small holding voltage WITH vs
  //    WITHOUT a 1.5 kg grasped piece -> real piece mass must deflect the arm!
  auto empty_plant = make_world(/*with_piece=*/false, /*with_wall=*/false);
  auto loaded_plant = make_world(/*with_piece=*/true, /*with_wall=*/false);
  Bind(*empty_plant, motors);
  Bind(*loaded_plant, motors);

  const SimulationManipulatorConfig cfg = MakeGraspConfig();
  std::unique_ptr<WorldRules> loaded_rules =
      MakeManipulatorRules(*loaded_plant->model(),
                           loaded_plant->robot_root_body(), std::span(&cfg, 1));
  auto* loaded_manip = dynamic_cast<ManipulatorRules*>(loaded_rules.get());
  ASSERT_NE(loaded_manip, nullptr);
  loaded_plant->AddRules(*loaded_rules);

  // First check gate refusal: with claw open (0 V, stays at 0 < 0.06), no
  // capture occurs on step 1.
  std::vector<PlantDrive> drives(motors.size());
  for (PlantDrive& d : drives) d.back_emf = true;
  drives[0].volts = -0.60;  // ~8.9 Nm upward (> 6.0 Nm empty, < 14.9 Nm loaded)
  drives[1].volts = 0.0;    // claw open -> refuses capture
  ASSERT_TRUE(loaded_plant->Step(1, drives));
  EXPECT_EQ(loaded_manip->held_count(0), 0u);

  // Now close claw rapidly (high voltage on claw) to capture before coral falls
  // out of the 0.28 m tall capture_site box!
  drives[1].volts = 8.0;
  ASSERT_TRUE(empty_plant->Step(140, drives));
  ASSERT_TRUE(loaded_plant->Step(140, drives));
  ASSERT_EQ(loaded_manip->held_count(0), 1u);

  const int empty_arm_qpos = empty_plant->model()->jnt_qposadr[mj_name2id(
      empty_plant->model(), mjOBJ_JOINT, "arm_joint")];
  const int loaded_arm_qpos = loaded_plant->model()->jnt_qposadr[mj_name2id(
      loaded_plant->model(), mjOBJ_JOINT, "arm_joint")];
  const double empty_angle_rad = empty_plant->data()->qpos[empty_arm_qpos];
  const double loaded_angle_rad = loaded_plant->data()->qpos[loaded_arm_qpos];
  // Positive hinge about +Y pitches the +X arm downward (-Z), so loaded arm
  // MUST sag noticeably lower (larger angle) than empty arm!
  EXPECT_GT(loaded_angle_rad - empty_angle_rad, 0.05)
      << "empty=" << empty_angle_rad << " loaded=" << loaded_angle_rad;

  // 2. Open claw (`release_on_gate_open = true`) -> piece drops under full
  //    MuJoCo rigid-body physics and lands/rests on the shelf (top z = 0.25 m,
  //    piece radius = 0.06 m -> expected resting center z ≈ 0.31 m)!
  drives[1].volts = -8.0;  // open claw back toward 0
  ASSERT_TRUE(loaded_plant->Step(240, drives));
  EXPECT_EQ(loaded_manip->held_count(0), 0u);
  EXPECT_EQ(loaded_manip->releases(0), 1u);
  const int coral_body = mj_name2id(loaded_plant->model(), mjOBJ_BODY, "coral");
  const double rest_z_m = At(loaded_plant->data()->xpos, 3, coral_body)[2];
  EXPECT_NEAR(rest_z_m, 0.31, 0.025);
  // Collisions fully restored after release.
  const int coral_geom = loaded_plant->model()->body_geomadr[coral_body];
  EXPECT_EQ(loaded_plant->model()->geom_conaffinity[coral_geom], 15);

  // 3. Breakaway test: swing grasped piece hard upward into rigid crash_wall ->
  //    contact blocks the piece while the arm keeps moving, spring force
  //    exceeds breakaway_force_n (45 N) and snaps the grasp loose!
  auto crash_plant = make_world(/*with_piece=*/true, /*with_wall=*/true);
  Bind(*crash_plant, motors);
  std::unique_ptr<WorldRules> crash_rules =
      MakeManipulatorRules(*crash_plant->model(),
                           crash_plant->robot_root_body(), std::span(&cfg, 1));
  auto* crash_manip = dynamic_cast<ManipulatorRules*>(crash_rules.get());
  ASSERT_NE(crash_manip, nullptr);
  crash_plant->AddRules(*crash_rules);

  // Capture & settle first.
  drives[0].volts = -0.8;
  drives[1].volts = 8.0;
  ASSERT_TRUE(crash_plant->Step(45, drives));
  ASSERT_EQ(crash_manip->held_count(0), 1u);

  // Drive arm strongly upward (-12 V) into crash_wall at z=1.08 -> breakaway!
  drives[0].volts = -12.0;
  ASSERT_TRUE(crash_plant->Step(100, drives));
  const int crash_arm_qpos = crash_plant->model()->jnt_qposadr[mj_name2id(
      crash_plant->model(), mjOBJ_JOINT, "arm_joint")];
  const int crash_coral_body =
      mj_name2id(crash_plant->model(), mjOBJ_BODY, "coral");
  const int crash_hold_site =
      mj_name2id(crash_plant->model(), mjOBJ_SITE, "claw_hold");
  EXPECT_EQ(crash_manip->breakaways(0), 1u)
      << "arm=" << crash_plant->data()->qpos[crash_arm_qpos]
      << " coral_z=" << At(crash_plant->data()->xpos, 3, crash_coral_body)[2]
      << " hold_z="
      << At(crash_plant->data()->site_xpos, 3, crash_hold_site)[2];
  EXPECT_EQ(crash_manip->held_count(0), 0u);

  // 4. Reverse-roller eject in grasp mode: spinning ee_roller in reverse
  //    releases the piece with outward +X eject velocity and cooldown.
  auto eject_plant = make_world(/*with_piece=*/true, /*with_wall=*/false);
  Bind(*eject_plant, motors);
  std::unique_ptr<WorldRules> eject_rules =
      MakeManipulatorRules(*eject_plant->model(),
                           eject_plant->robot_root_body(), std::span(&cfg, 1));
  auto* eject_manip = dynamic_cast<ManipulatorRules*>(eject_rules.get());
  ASSERT_NE(eject_manip, nullptr);
  eject_plant->AddRules(*eject_rules);

  const auto steps_for = [](const MujocoPlant& p, double s) {
    return std::max(
        1, static_cast<int>(std::llround(s / p.model()->opt.timestep)));
  };
  drives[0].volts = -0.9;
  drives[1].volts = 8.0;
  drives[2].volts = 0.0;
  ASSERT_TRUE(eject_plant->Step(steps_for(*eject_plant, 0.20), drives));
  ASSERT_EQ(eject_manip->held_count(0), 1u);

  const int eject_coral = mj_name2id(eject_plant->model(), mjOBJ_BODY, "coral");
  const double x_before = At(eject_plant->data()->xpos, 3, eject_coral)[0];
  drives[2].volts = -8.0;  // reverse roller -> eject along +X
  ASSERT_TRUE(eject_plant->Step(steps_for(*eject_plant, 0.15), drives));
  EXPECT_EQ(eject_manip->ejects(0), 1u);
  EXPECT_EQ(eject_manip->held_count(0), 0u);
  EXPECT_GT(At(eject_plant->data()->xpos, 3, eject_coral)[0], x_before + 0.15);
}

TEST(ManipulatorTest, ZeroHeapAllocationsAndBitIdenticalDeterminism) {
  const std::vector<PlantMotor> hopper_motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::string hopper_field = FieldXml(
      PieceBodyXml("p0", 2.05, 2.0, 0.33) + PieceBodyXml("p1", 1.22, 2.0, 0.10),
      "", /*dual_carpet=*/true);

  const auto run_hopper = [&](bool check_alloc) {
    auto plant =
        Make("det_hopper", HopperRobotXml(), hopper_motors,
             PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, hopper_field);
    Bind(*plant, hopper_motors);
    const SimulationManipulatorConfig cfg = MakeHopperConfig();
    std::unique_ptr<WorldRules> manip = MakeManipulatorRules(
        *plant->model(), plant->robot_root_body(), std::span(&cfg, 1));
    std::unique_ptr<WorldRules> shooter =
        MakeScriptedShooters(*plant->model(), hopper_motors);
    plant->AddRules(*manip);
    plant->AddRules(*shooter);

    std::vector<PlantDrive> drives(hopper_motors.size());
    drives[0].volts = 6.0;
    drives[1].volts = 8.0;
    drives[3].volts = 10.0;

    if (check_alloc && talos::testing::AllocationProbe::Unsupported().empty()) {
      talos::testing::AllocationProbe probe;
      probe.start();
      EXPECT_TRUE(plant->Step(40, drives));
      drives[2].volts = 8.0;
      EXPECT_TRUE(plant->Step(40, drives));
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    } else {
      EXPECT_TRUE(plant->Step(40, drives));
      drives[2].volts = 8.0;
      EXPECT_TRUE(plant->Step(40, drives));
    }

    std::vector<double> state;
    state.insert(state.end(), plant->data()->qpos,
                 plant->data()->qpos + plant->model()->nq);
    state.insert(state.end(), plant->data()->qvel,
                 plant->data()->qvel + plant->model()->nv);
    return state;
  };

  const std::vector<double> run_a = run_hopper(/*check_alloc=*/true);
  const std::vector<double> run_b = run_hopper(/*check_alloc=*/false);
  ASSERT_EQ(run_a.size(), run_b.size());
  EXPECT_EQ(
      std::memcmp(run_a.data(), run_b.data(), run_a.size() * sizeof(double)),
      0);

  // Also verify zero heap allocations for grasp mode!
  const std::vector<PlantMotor> grasp_motors = {
      Motor("arm", 25.0),
      Motor("claw", 10.0),
      Motor("ee_roller", 2.0),
  };
  auto grasp_plant =
      Make("alloc_grasp", GraspArmRobotXml(), grasp_motors, PlantModel{},
           FieldXml(PieceBodyXml("c", 0.60, 0.0, 0.90, 1.0), "",
                    /*dual_carpet=*/true));
  Bind(*grasp_plant, grasp_motors);
  const SimulationManipulatorConfig gcfg = MakeGraspConfig();
  std::unique_ptr<WorldRules> grules =
      MakeManipulatorRules(*grasp_plant->model(),
                           grasp_plant->robot_root_body(), std::span(&gcfg, 1));
  grasp_plant->AddRules(*grules);
  std::vector<PlantDrive> gdrives(grasp_motors.size());
  gdrives[0].volts = -2.0;
  gdrives[1].volts = 8.0;
  if (talos::testing::AllocationProbe::Unsupported().empty()) {
    talos::testing::AllocationProbe probe;
    probe.start();
    ASSERT_TRUE(grasp_plant->Step(50, gdrives));
    gdrives[1].volts = -8.0;
    ASSERT_TRUE(grasp_plant->Step(30, gdrives));
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

TEST(ManipulatorTest, RefusesMalformedContractsAndWiresViaGatewayExtension) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  auto plant = Make("contract", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0},
                    FieldXml(R"(<site name="world_box" type="box" pos="0 0 0"
                                      size="0.1 0.1 0.1"/>)",
                             "", /*dual_carpet=*/true));

  // Missing capture_site.
  {
    SimulationManipulatorConfig bad = MakeHopperConfig();
    bad.capture_site = "no_such_site";
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(
              *plant->model(), plant->robot_root_body(), std::span(&bad, 1)));
        },
        {"intake_hopper", "no_such_site"}));
  }
  // Non-box capture_site.
  {
    SimulationManipulatorConfig bad = MakeHopperConfig();
    bad.capture_site = "hopper_slot_0";
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(
              *plant->model(), plant->robot_root_body(), std::span(&bad, 1)));
        },
        {"intake_hopper", "box"}));
  }
  // Site off robot tree (on worldbody).
  {
    SimulationManipulatorConfig bad = MakeHopperConfig();
    bad.capture_site = "world_box";
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(
              *plant->model(), plant->robot_root_body(), std::span(&bad, 1)));
        },
        {"intake_hopper", "robot tree"}));
  }
  // Missing joint.
  {
    SimulationManipulatorConfig bad = MakeHopperConfig();
    bad.gate_joint = "missing_joint";
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(
              *plant->model(), plant->robot_root_body(), std::span(&bad, 1)));
        },
        {"intake_hopper", "missing_joint"}));
  }
  // Free joint (not 1-DoF hinge/slide).
  {
    SimulationManipulatorConfig bad = MakeHopperConfig();
    bad.gate_joint = "chassis_joint";
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(
              *plant->model(), plant->robot_root_body(), std::span(&bad, 1)));
        },
        {"intake_hopper", "1-DoF"}));
  }

  // End-to-end MujocoGatewayExtension::Configure wiring test.
  ScopedTempDir tmp;
  tmp.write("robot.xml", HopperRobotXml());
  tmp.write("field.xml",
            FieldXml(PieceBodyXml("p0", 2.05, 2.0, 0.33), "", true));
  const auto toml_path = tmp.write("robot.toml", R"(
[simulation.start_pose]
x_m = 2.0
y_m = 2.0
yaw_rad = 0.0

[simulation.mujoco]
robot_model = "robot.xml"
field_model = "field.xml"

[[simulation.mujoco.manipulators]]
name = "intake_hopper"
mode = "hopper"
capture_site = "intake_capture"
gate_joint = "deploy_joint"
min_gate_position = 0.18
roller_joint = "roller_joint"
min_roller_speed_radps = 5.0
slot_sites = ["hopper_slot_0", "hopper_slot_1", "hopper_slot_2"]
feed_joint = "feeder_joint"
min_feed_speed_radps = 5.0
release_site = "flywheel_inlet"

[subsystems.mech.motors]
deploy = { can_id = 1 }
roller = { can_id = 2 }
feeder = { can_id = 3 }
flywheel = { can_id = 4 }
)");

  const config::RobotConfig cfg = config::ParseRobotConfig(toml_path.string());
  hardware::sim::PhysicsOptions opts;
  opts.start_x_m = 2.0;
  opts.start_y_m = 2.0;
  hardware::sim::PhysicsSimBackend backend(opts);
  MujocoGatewayExtension ext(
      MujocoGatewayExtension::Options{.tests_only_skip_writes = true});
  ASSERT_NO_THROW(ext.Configure(cfg, opts, backend));
  ASSERT_NE(ext.manipulators(), nullptr);
  EXPECT_EQ(ext.manipulators()->manipulator_count(), 1u);
}

TEST(ManipulatorTest,
     PiecePrefixChassisMassLoadHighAccelGraspAndImmutableModel) {
  // 1. piece_prefix filtering + chassis weight coupling + mjModel immutability.
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::string field =
      FieldXml(PieceBodyXml("algae_0", 1.22, 1.95, 0.10, /*mass_kg=*/0.5) +
                   PieceBodyXml("coral_0", 1.22, 2.05, 0.10, /*mass_kg=*/2.0),
               "", /*dual_carpet=*/true);
  auto plant = Make("prefix_load", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors);

  const mjModel* m = plant->model();
  std::vector<uint8_t> model_before(static_cast<std::size_t>(m->nbuffer));
  std::memcpy(model_before.data(), m->buffer, model_before.size());

  const SimulationManipulatorConfig cfg = MakeHopperConfig();
  auto rules_ptr =
      MakeManipulatorRules(*m, plant->robot_root_body(), std::span(&cfg, 1));
  // Build directly with piece_prefix = "coral_" to filter out algae_0.
  ManipulatorRules::Spec spec;
  spec.name = "coral_hopper";
  spec.mode = SimulationManipulatorMode::kHopper;
  spec.robot_root = plant->robot_root_body();
  spec.capture_site = mj_name2id(m, mjOBJ_SITE, "intake_capture");
  spec.eject_site = mj_name2id(m, mjOBJ_SITE, "intake_eject");
  spec.piece_prefix = "coral_";
  spec.gate_qpos = m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "deploy_joint")];
  spec.min_gate_position = 0.18;
  spec.roller_dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "roller_joint")];
  spec.roller_sign = 1.0;
  spec.min_roller_speed_radps = 5.0;
  spec.slot_sites = {mj_name2id(m, mjOBJ_SITE, "hopper_slot_0"),
                     mj_name2id(m, mjOBJ_SITE, "hopper_slot_1"),
                     mj_name2id(m, mjOBJ_SITE, "hopper_slot_2")};
  spec.capacity = 3;
  ManipulatorRules manip({spec});
  plant->AddRules(manip);

  const auto steps_for = [](const MujocoPlant& p, double s) {
    return std::max(
        1, static_cast<int>(std::llround(s / p.model()->opt.timestep)));
  };
  std::vector<PlantDrive> drives(motors.size());
  drives[0].volts = 6.0;
  drives[1].volts = 8.0;
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.30), drives));
  EXPECT_EQ(manip.held_count(0), 1u);
  const int coral_body = mj_name2id(m, mjOBJ_BODY, "coral_0");
  const int algae_body = mj_name2id(m, mjOBJ_BODY, "algae_0");
  EXPECT_TRUE(plant->IsBodyCarried(coral_body));
  EXPECT_FALSE(plant->IsBodyCarried(algae_body));
  // Carried 2 kg coral applies real -19.62 N Z gravitational load to chassis.
  EXPECT_LT(At(plant->data()->xfrc_applied, 6, plant->robot_root_body())[2],
            -15.0);
  EXPECT_EQ(std::memcmp(model_before.data(), m->buffer, model_before.size()),
            0);

  // Reset clears carried state cleanly.
  ASSERT_TRUE(plant->Reset());
  EXPECT_EQ(manip.held_count(0), 0u);
  EXPECT_FALSE(plant->IsBodyCarried(coral_body));

  // 2. High-acceleration vertical elevator lift in grasp mode: acceleration
  //    feedforward prevents spurious breakaways on a 1.5 kg piece!
  const std::string elev_xml = RobotXml(
      R"(
      <body name="base" pos="0 0 0.50">
        <inertial pos="0 0 0" mass="30" diaginertia="1 1 1"/>
        <body name="carriage" pos="0 0 0">
          <joint name="elev_joint" type="slide" axis="0 0 1"
                 limited="true" range="0 1.5" damping="2.0" armature="0.02"/>
          <inertial pos="0 0 0" mass="3.0" diaginertia="0.05 0.05 0.05"/>
          <body name="finger" pos="0.20 0 0">
            <joint name="claw_joint" type="slide" axis="0 1 0"
                   limited="true" range="0 0.12" damping="0.5" armature="0.02"/>
            <inertial pos="0 0 0" mass="0.2" diaginertia="0.002 0.002 0.002"/>
            <geom name="finger_g" type="box" pos="0 0.05 0"
                  size="0.04 0.01 0.04" contype="4" conaffinity="21"/>
          </body>
          <site name="claw_capture" type="box" pos="0.25 0 0"
                size="0.12 0.12 0.12"/>
          <site name="claw_hold" pos="0.25 0 0" size="0.02"/>
        </body>
      </body>
      )",
      R"(<actuator>
           <motor name="elev" joint="elev_joint"/>
           <motor name="claw" joint="claw_joint"/>
         </actuator>)",
      R"(<default><geom contype="4" conaffinity="21"/></default>)");
  const std::vector<PlantMotor> elev_motors = {Motor("elev", 15.0),
                                               Motor("claw", 10.0)};
  auto elev_plant =
      Make("grasp_elev", elev_xml, elev_motors, PlantModel{},
           FieldXml(PieceBodyXml("algae", 0.25, 0.0, 0.50, /*mass_kg=*/1.5,
                                 /*radius_m=*/0.08),
                    "", /*dual_carpet=*/true));
  Bind(*elev_plant, elev_motors);
  SimulationManipulatorConfig gcfg;
  gcfg.name = "elev_grasp";
  gcfg.mode = SimulationManipulatorMode::kGrasp;
  gcfg.capture_site = "claw_capture";
  gcfg.hold_site = "claw_hold";
  gcfg.gate_joint = "claw_joint";
  gcfg.min_gate_position = 0.06;
  gcfg.grasp_stiffness_n_per_m = 600.0;
  gcfg.grasp_damping_n_per_mps = 30.0;
  gcfg.breakaway_force_n = 55.0;
  gcfg.release_on_gate_open = true;
  auto grules = MakeManipulatorRules(
      *elev_plant->model(), elev_plant->robot_root_body(), std::span(&gcfg, 1));
  auto* gmanip = dynamic_cast<ManipulatorRules*>(grules.get());
  ASSERT_NE(gmanip, nullptr);
  elev_plant->AddRules(*grules);

  std::vector<PlantDrive> edrives(2);
  for (auto& d : edrives) d.back_emf = true;
  edrives[1].volts = 8.0;  // close claw and settle
  ASSERT_TRUE(elev_plant->Step(steps_for(*elev_plant, 0.175), edrives));
  ASSERT_EQ(gmanip->held_count(0), 1u);

  // Rapid upward elevator punch (12 V): lifts carriage > 0.8 m with ZERO
  // spurious breakaway!
  edrives[0].volts = 12.0;
  ASSERT_TRUE(elev_plant->Step(steps_for(*elev_plant, 0.40), edrives));
  EXPECT_EQ(gmanip->breakaways(0), 0u);
  EXPECT_EQ(gmanip->held_count(0), 1u);
  const int algae_id = mj_name2id(elev_plant->model(), mjOBJ_BODY, "algae");
  EXPECT_GT(At(elev_plant->data()->xpos, 3, algae_id)[2], 1.20);
}

// REQ-DEV-37, REQ-DEV-53: ManipulatorRules preserves external xfrc_applied
// wrenches on robot_root instead of wiping all 6 channels, and hopper load
// pulse duration (0.125 s) is invariant to plant timestep.
TEST(ManipulatorTest, PreservesExternalWrenchAndLoadPulseIsTimestepInvariant) {
  const std::vector<PlantMotor> motors = {
      Motor("deploy", 10.0),
      Motor("roller", 2.0),
      Motor("feeder", 2.0),
      Motor("flywheel", 1.0),
  };
  const std::string field = FieldXml(PieceBodyXml("p0", 2.05, 2.00, 0.28), "",
                                     /*dual_carpet=*/true);
  auto plant = Make("xfrc_preserve", HopperRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
  Bind(*plant, motors);
  SimulationManipulatorConfig cfg = MakeHopperConfig();
  auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                    std::span(&cfg, 1));
  plant->AddRules(*rules);

  const int root = plant->robot_root_body();
  auto* d = const_cast<mjData*>(plant->data());
  auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
  ASSERT_NE(manip, nullptr);
  constexpr double kExternalForceXN = 12.5;
  constexpr double kExternalTorqueZNm = -3.25;
  d->xfrc_applied[6 * root + 0] = kExternalForceXN;
  d->xfrc_applied[6 * root + 5] = kExternalTorqueZNm;

  std::vector<PlantDrive> drives(motors.size());
  ASSERT_TRUE(plant->Step(10, drives)) << plant->failure();
  // Manipulator's hopper adds only its own inertial/weight delta during each
  // step and subtracts ONLY its own delta on ClearDirtyForces (never wiping
  // external xfrc_applied). Once the held piece is fed out, the next
  // BeforeStep's ClearDirtyForces restores the exact external wrench.
  EXPECT_NEAR(d->xfrc_applied[6 * root + 0], kExternalForceXN, 0.5);
  EXPECT_NEAR(d->xfrc_applied[6 * root + 5], kExternalTorqueZNm, 0.1);
  drives[2].volts = 10.0;
  for (int s = 0; s < 40 && manip->held_count(0) > 0u; ++s) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
  }
  ASSERT_EQ(manip->held_count(0), 0u);
  drives[2].volts = 0.0;
  ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
  EXPECT_NEAR(d->xfrc_applied[6 * root + 0], kExternalForceXN, 1e-12);
  EXPECT_NEAR(d->xfrc_applied[6 * root + 2], 0.0, 1e-12);
  EXPECT_NEAR(d->xfrc_applied[6 * root + 5], kExternalTorqueZNm, 1e-12);

  // Verify load-pulse resistive torque is active at t = 0.08 s after capture
  // and cleared by t = 0.16 s at both 5 ms and 2.5 ms timesteps.
  for (const double dt_s : {0.005, 0.0025}) {
    SCOPED_TRACE("dt_s = " + std::to_string(dt_s));
    const std::string cap_field =
        FieldXml(PieceBodyXml("c0", 1.22, 2.00, 0.10), "",
                 /*dual_carpet=*/true);
    auto p =
        Make("pulse_dt", HopperRobotXml(), motors,
             PlantModel{.start_x_m = 2.0, .start_y_m = 2.0, .timestep_s = dt_s},
             cap_field);
    Bind(*p, motors);
    auto r = MakeManipulatorRules(*p->model(), p->robot_root_body(),
                                  std::span(&cfg, 1));
    auto* m_rules = dynamic_cast<ManipulatorRules*>(r.get());
    ASSERT_NE(m_rules, nullptr);
    p->AddRules(*r);
    std::vector<PlantDrive> cap_drives(motors.size());
    cap_drives[0].volts = 6.0;
    cap_drives[1].volts = 8.0;
    int cap_step = 0;
    const int max_steps = static_cast<int>(std::ceil(0.40 / dt_s));
    for (int s = 1; s <= max_steps; ++s) {
      ASSERT_TRUE(p->Step(1, cap_drives)) << p->failure();
      if (m_rules->captures(0) == 1u) {
        cap_step = s;
        break;
      }
    }
    ASSERT_GT(cap_step, 0);
    const int roller_jnt = mj_name2id(p->model(), mjOBJ_JOINT, "roller_joint");
    ASSERT_GE(roller_jnt, 0);
    const int roller_dof = p->model()->jnt_dofadr[roller_jnt];
    // At +0.05 s (< 0.125 s), resistive roller drag torque is active
    // (non-zero).
    const int mid_steps = static_cast<int>(std::llround(0.05 / dt_s));
    ASSERT_TRUE(p->Step(mid_steps, cap_drives));
    EXPECT_LT(p->data()->qfrc_applied[roller_dof], -0.1);
    // At +0.16 s (> 0.125 s), the load pulse has expired cleanly.
    const int after_steps = static_cast<int>(std::llround(0.11 / dt_s));
    ASSERT_TRUE(p->Step(after_steps, cap_drives));
    EXPECT_DOUBLE_EQ(p->data()->qfrc_applied[roller_dof], 0.0);
  }
}

// REQ-DEV-37, REQ-DEV-53: opt-in `align_hold=1` pulls a tilted cylindrical
// piece coaxially onto hold_site's +Z axis without flipping end-for-end when
// dot(piece_z, hold_z) < 0, while default (`align_hold=0`) freezes the
// captured tilt.
TEST(ManipulatorTest, GraspAlignHoldCoaxiallyAlignsTiltedPieceWithoutEndFlip) {
  const auto make_robot_xml = [](const std::string& aux_data) {
    const std::string custom =
        aux_data.empty()
            ? ""
            : "<custom><text name=\"manipulator_aux:roller_grasp\" data=\"" +
                  aux_data + "\"/></custom>";
    return RobotXml(
        R"(
        <body name="base" pos="0 0 0.80">
          <inertial pos="0 0 0" mass="30" diaginertia="1 1 1"/>
          <body name="ee_roller" pos="0.30 0 0.08">
            <joint name="ee_roller_joint" type="hinge" axis="0 1 0"
                   armature="0.001"/>
            <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
          </body>
          <site name="tunnel_capture" type="box" pos="0.35 0 0"
                size="0.18 0.18 0.18"/>
          <site name="tunnel_hold" pos="0.35 0 0" zaxis="1 0 0" size="0.02"/>
          <site name="tunnel_eject" pos="0.35 0 0" size="0.02"/>
        </body>
        )",
        R"(<actuator><motor name="ee_roller" joint="ee_roller_joint"/></actuator>)" +
            custom,
        R"(<default><geom contype="4" conaffinity="21"/></default>)");
  };

  // Quaternion rotation about +Y by `pitch_rad` (unit-independent of MJCF
  // compiler angle mode): maps local +Z to (+sin(pitch), 0, +cos(pitch)).
  const auto make_cyl_piece = [](double pitch_rad) {
    const double qw = std::cos(0.5 * pitch_rad);
    const double qy = std::sin(0.5 * pitch_rad);
    return "<body name=\"tube_0\" pos=\"0.35 0 0.80\" quat=\"" +
           std::to_string(qw) + " 0 " + std::to_string(qy) +
           " 0\"><freejoint name=\"tube_0_jnt\"/>"
           "<geom name=\"tube_0_geom\" type=\"cylinder\" size=\"0.057 0.15\" "
           "mass=\"0.65\" contype=\"2\" conaffinity=\"15\"/></body>";
  };

  const auto run_case = [&](const std::string& name,
                            const std::string& aux_data,
                            double init_pitch_rad) -> double {
    const std::vector<PlantMotor> motors = {Motor("ee_roller", 2.0)};
    auto plant = Make(name, make_robot_xml(aux_data), motors, PlantModel{},
                      FieldXml(make_cyl_piece(init_pitch_rad), "",
                               /*dual_carpet=*/true));
    Bind(*plant, motors);

    SimulationManipulatorConfig cfg;
    cfg.name = "roller_grasp";
    cfg.mode = SimulationManipulatorMode::kGrasp;
    cfg.capture_site = "tunnel_capture";
    cfg.hold_site = "tunnel_hold";
    cfg.eject_site = "tunnel_eject";
    cfg.roller_joint = "ee_roller_joint";
    cfg.roller_sign = 1.0;
    cfg.min_roller_speed_radps = 5.0;
    cfg.eject_speed_radps = 8.0;
    cfg.eject_velocity_mps = 2.0;
    cfg.grasp_stiffness_n_per_m = 400.0;
    cfg.grasp_damping_n_per_mps = 25.0;
    cfg.grasp_rot_stiffness_nm_per_rad = 6.0;
    cfg.grasp_rot_damping_nm_per_radps = 0.25;
    cfg.breakaway_force_n = 80.0;
    cfg.release_on_gate_open = false;

    auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                      std::span(&cfg, 1));
    auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
    EXPECT_NE(manip, nullptr);
    plant->AddRules(*rules);

    std::vector<PlantDrive> drives(1);
    drives[0].volts = 8.0;
    drives[0].back_emf = true;
    const int settle_steps =
        static_cast<int>(std::llround(0.45 / plant->model()->opt.timestep));
    EXPECT_TRUE(plant->Step(settle_steps, drives)) << plant->failure();
    EXPECT_EQ(manip->held_count(0), 1u);

    const mjModel* m = plant->model();
    const mjData* d = plant->data();
    const int tube_body = mj_name2id(m, mjOBJ_BODY, "tube_0");
    const int hold_site = mj_name2id(m, mjOBJ_SITE, "tunnel_hold");
    const mjtNum* tube_mat = At(d->xmat, 9, tube_body);
    const mjtNum* hold_mat = At(d->site_xmat, 9, hold_site);
    return tube_mat[2] * hold_mat[2] + tube_mat[5] * hold_mat[5] +
           tube_mat[8] * hold_mat[8];
  };

  // hold_site +Z is world +X. euler=(0, +pi/4, 0) maps piece +Z to
  // (+sin(pi/4), 0, +cos(pi/4)), so dot(piece_z, hold_z) = +0.707 > 0.
  const double dot_pos =
      run_case("align_pos", "align_hold=1", 0.25 * std::numbers::pi);
  EXPECT_GT(dot_pos, 0.99);

  // euler=(0, -pi/4, 0) maps piece +Z to (-sin(pi/4), 0, +cos(pi/4)), so
  // dot(piece_z, hold_z) = -0.707 < 0 -> aligns piece -Z with hold +Z without
  // flipping end-for-end!
  const double dot_neg =
      run_case("align_neg", "align_hold=1", -0.25 * std::numbers::pi);
  EXPECT_LT(dot_neg, -0.99);

  // Default (align_hold omitted / false): preserves the ~45 deg captured tilt.
  const double dot_default = run_case("align_off", "", 0.25 * std::numbers::pi);
  EXPECT_NEAR(dot_default, std::cos(0.25 * std::numbers::pi), 0.12);
}

// REQ-DEV-37, REQ-DEV-53: opt-in `preload_capture=1` claims a free piece
// sitting inside capture_site at step 1 in grasp mode even with rollers off,
// applies `align_hold=1` when set, sets per-mjData body contact ignores,
// re-claims deterministically on Reset(), and refuses malformed aux flags.
TEST(ManipulatorTest,
     GraspPreloadCaptureClaimsPieceAtStep1AndAppliesAlignHold) {
  const auto make_robot_xml = [](const std::string& aux_data) {
    const std::string custom =
        aux_data.empty()
            ? ""
            : "<custom><text name=\"manipulator_aux:roller_grasp\" data=\"" +
                  aux_data + "\"/></custom>";
    return RobotXml(
        R"(
        <body name="base" pos="0 0 0.80">
          <inertial pos="0 0 0" mass="30" diaginertia="1 1 1"/>
          <body name="ee_roller" pos="0.30 0 0.08">
            <joint name="ee_roller_joint" type="hinge" axis="0 1 0"
                   armature="0.001"/>
            <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
          </body>
          <site name="tunnel_capture" type="box" pos="0.35 0 0"
                size="0.18 0.18 0.18"/>
          <site name="tunnel_hold" pos="0.35 0 0" zaxis="1 0 0" size="0.02"/>
          <site name="tunnel_eject" pos="0.35 0 0" size="0.02"/>
        </body>
        )",
        R"(<actuator><motor name="ee_roller" joint="ee_roller_joint"/></actuator>)" +
            custom,
        R"(<default><geom contype="4" conaffinity="21"/></default>)");
  };

  // Tilted +45 deg cylinder starting right inside tunnel_capture at t = 0
  // (quaternion about +Y so tilt is exact radians independent of MJCF angle).
  const double preload_qw = std::cos(0.125 * std::numbers::pi);
  const double preload_qy = std::sin(0.125 * std::numbers::pi);
  const std::string piece_xml =
      "<body name=\"tube_preload\" pos=\"0.35 0 0.80\" quat=\"" +
      std::to_string(preload_qw) + " 0 " + std::to_string(preload_qy) +
      " 0\"><freejoint name=\"tube_preload_jnt\"/>"
      "<geom name=\"tube_preload_geom\" type=\"cylinder\" size=\"0.057 0.15\" "
      "mass=\"0.65\" contype=\"2\" conaffinity=\"15\"/></body>";
  const std::vector<PlantMotor> motors = {Motor("ee_roller", 2.0)};

  auto make_cfg = []() {
    SimulationManipulatorConfig cfg;
    cfg.name = "roller_grasp";
    cfg.mode = SimulationManipulatorMode::kGrasp;
    cfg.capture_site = "tunnel_capture";
    cfg.hold_site = "tunnel_hold";
    cfg.eject_site = "tunnel_eject";
    cfg.roller_joint = "ee_roller_joint";
    cfg.roller_sign = 1.0;
    cfg.min_roller_speed_radps = 5.0;
    cfg.eject_speed_radps = 8.0;
    cfg.eject_velocity_mps = 2.0;
    cfg.grasp_stiffness_n_per_m = 400.0;
    cfg.grasp_damping_n_per_mps = 25.0;
    cfg.grasp_rot_stiffness_nm_per_rad = 6.0;
    cfg.grasp_rot_damping_nm_per_radps = 0.25;
    cfg.breakaway_force_n = 80.0;
    cfg.release_on_gate_open = false;
    return cfg;
  };

  // 1. With preload_capture=1 align_hold=1: claimed on step 1 with rollers off,
  //    held against gravity, coaxially aligned, contact-ignored, ejectable, and
  //    re-claimed on Reset().
  {
    auto plant = Make(
        "grasp_preload_on", make_robot_xml("preload_capture=1 align_hold=1"),
        motors, PlantModel{}, FieldXml(piece_xml, "", /*dual_carpet=*/true));
    Bind(*plant, motors);
    const SimulationManipulatorConfig cfg = make_cfg();
    auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                      std::span(&cfg, 1));
    auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
    ASSERT_NE(manip, nullptr);
    plant->AddRules(*rules);

    const mjModel* m = plant->model();
    const int tube_body = mj_name2id(m, mjOBJ_BODY, "tube_preload");
    const int hold_site = mj_name2id(m, mjOBJ_SITE, "tunnel_hold");
    ASSERT_GT(tube_body, 0);
    EXPECT_FALSE(BodyHasAnyContactIgnore(*plant->data(), tube_body));

    // Step 1 with zero voltage (rollers stopped): preload_capture claims it!
    std::vector<PlantDrive> drives(1);
    drives[0].volts = 0.0;
    drives[0].back_emf = true;
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    EXPECT_EQ(manip->preloaded_count(0), 1u);
    EXPECT_EQ(manip->held_count(0), 1u);
    EXPECT_EQ(manip->captures(0), 0u);
    EXPECT_TRUE(plant->IsBodyCarried(tube_body));
    EXPECT_TRUE(BodyHasAnyContactIgnore(*plant->data(), tube_body));

    // Hold for 0.45 s with rollers still off: stays at hold_site and aligns Z!
    const int hold_steps =
        static_cast<int>(std::llround(0.45 / m->opt.timestep));
    ASSERT_TRUE(plant->Step(hold_steps, drives)) << plant->failure();
    EXPECT_EQ(manip->held_count(0), 1u);
    EXPECT_LT(Dist3(At(plant->data()->xpos, 3, tube_body),
                    At(plant->data()->site_xpos, 3, hold_site)),
              0.02);
    const mjtNum* tube_mat = At(plant->data()->xmat, 9, tube_body);
    const mjtNum* hold_mat = At(plant->data()->site_xmat, 9, hold_site);
    const double z_dot = tube_mat[2] * hold_mat[2] + tube_mat[5] * hold_mat[5] +
                         tube_mat[8] * hold_mat[8];
    EXPECT_GT(z_dot, 0.99);

    // Reverse roller eject releases piece and clears contact ignore.
    drives[0].volts = -10.0;
    const int eject_steps =
        static_cast<int>(std::llround(0.15 / m->opt.timestep));
    ASSERT_TRUE(plant->Step(eject_steps, drives)) << plant->failure();
    EXPECT_EQ(manip->held_count(0), 0u);
    EXPECT_EQ(manip->ejects(0), 1u);
    EXPECT_FALSE(BodyHasAnyContactIgnore(*plant->data(), tube_body));

    // Reset + 1 step re-claims preload cleanly.
    ASSERT_TRUE(plant->Reset());
    drives[0].volts = 0.0;
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    EXPECT_EQ(manip->preloaded_count(0), 1u);
    EXPECT_EQ(manip->held_count(0), 1u);
    EXPECT_TRUE(BodyHasAnyContactIgnore(*plant->data(), tube_body));
  }

  // 2. Default (preload_capture omitted): NOT claimed at step 1 when rollers
  //    are stopped.
  {
    auto plant =
        Make("grasp_preload_off", make_robot_xml(""), motors, PlantModel{},
             FieldXml(piece_xml, "", /*dual_carpet=*/true));
    Bind(*plant, motors);
    const SimulationManipulatorConfig cfg = make_cfg();
    auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                      std::span(&cfg, 1));
    auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
    ASSERT_NE(manip, nullptr);
    plant->AddRules(*rules);

    std::vector<PlantDrive> drives(1);
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    EXPECT_EQ(manip->preloaded_count(0), 0u);
    EXPECT_EQ(manip->held_count(0), 0u);
  }

  // 3. Invalid boolean value in manipulator_aux is refused fail-closed.
  {
    auto bad_plant =
        Make("grasp_aux_bad", make_robot_xml("align_hold=maybe"), motors,
             PlantModel{}, FieldXml(piece_xml, "", /*dual_carpet=*/true));
    const SimulationManipulatorConfig cfg = make_cfg();
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] {
          static_cast<void>(MakeManipulatorRules(*bad_plant->model(),
                                                 bad_plant->robot_root_body(),
                                                 std::span(&cfg, 1)));
        },
        {"align_hold", "maybe"}));
  }
}

// REQ-DEV-37, REQ-DEV-53: multi-episode MujocoPlant::Reset(seed) leaves
// xfrc_applied and qfrc_applied strictly zero across hopper and grasp modes
// with zero phantom wrenches or accelerations in the subsequent episode.
TEST(ManipulatorTest,
     MultiEpisodeResetLeavesZeroPhantomForcesInHopperAndGrasp) {
  auto expect_all_applied_forces_zero = [](const MujocoPlant& p) {
    const mjModel* m = p.model();
    const mjData* d = p.data();
    for (int i = 0; i < 6 * m->nbody; ++i) {
      EXPECT_DOUBLE_EQ(d->xfrc_applied[i], 0.0) << "xfrc_applied[" << i << "]";
    }
    for (int i = 0; i < m->nv; ++i) {
      EXPECT_DOUBLE_EQ(d->qfrc_applied[i], 0.0) << "qfrc_applied[" << i << "]";
    }
  };

  // 1. Hopper mode: capture piece so chassis/piece xfrc_applied and roller
  //    load-pulse qfrc_applied are all non-zero before Reset(seed).
  {
    const std::vector<PlantMotor> motors = {
        Motor("deploy", 10.0),
        Motor("roller", 2.0),
        Motor("feeder", 2.0),
        Motor("flywheel", 1.0),
    };
    const std::string field =
        FieldXml(PieceBodyXml("p0", 1.22, 2.00, 0.10, /*mass_kg=*/2.0), "",
                 /*dual_carpet=*/true);
    auto plant = Make("multi_ep_hopper", HopperRobotXml(), motors,
                      PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field);
    Bind(*plant, motors);
    SimulationManipulatorConfig cfg = MakeHopperConfig();
    auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                      std::span(&cfg, 1));
    auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
    ASSERT_NE(manip, nullptr);
    plant->AddRules(*rules);

    // Capture baseline 20-step neutral settling from clean start before episode
    // 1 captures, then compare with episode 2 after Reset(seed).
    std::vector<PlantDrive> zero_drives(motors.size());
    ASSERT_TRUE(plant->Step(20, zero_drives)) << plant->failure();
    ASSERT_TRUE(plant->chassis().has_value());
    const double baseline_z_m = plant->chassis()->z_m;
    const double baseline_vz_mps = plant->chassis()->vz_mps;
    ASSERT_TRUE(plant->Reset(/*seed=*/1)) << plant->failure();

    std::vector<PlantDrive> drives(motors.size());
    drives[0].volts = 6.0;
    drives[1].volts = 8.0;
    for (int s = 0; s < 120 && manip->captures(0) == 0u; ++s) {
      ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    }
    ASSERT_EQ(manip->captures(0), 1u);
    ASSERT_TRUE(plant->Step(4, drives)) << plant->failure();
    const int root = plant->robot_root_body();
    const int roller_dof = plant->model()->jnt_dofadr[mj_name2id(
        plant->model(), mjOBJ_JOINT, "roller_joint")];
    ASSERT_LT(At(plant->data()->xfrc_applied, 6, root)[2], -15.0);
    ASSERT_LT(plant->data()->qfrc_applied[roller_dof], -0.1);

    ASSERT_TRUE(plant->Reset(/*seed=*/7)) << plant->failure();
    expect_all_applied_forces_zero(*plant);
    EXPECT_EQ(manip->held_count(0), 0u);

    // Stepping fresh episode with neutral drives must keep xfrc/qfrc zero and
    // reproduce the baseline trajectory bit-for-bit (zero phantom wrenches).
    ASSERT_TRUE(plant->Step(20, zero_drives)) << plant->failure();
    expect_all_applied_forces_zero(*plant);
    ASSERT_TRUE(plant->chassis().has_value());
    EXPECT_DOUBLE_EQ(plant->chassis()->z_m, baseline_z_m);
    EXPECT_DOUBLE_EQ(plant->chassis()->vz_mps, baseline_vz_mps);
  }

  // 2. Grasp mode: hold heavy piece so spring-damper + gravity feedforward
  //    wrenches on piece and end-effector are non-zero before Reset(seed).
  {
    const std::vector<PlantMotor> motors = {
        Motor("arm", 5.0),
        Motor("claw", 2.0),
        Motor("ee_roller", 2.0),
    };
    const std::string field =
        FieldXml(PieceBodyXml("g0", 0.60, 0.0, 0.90, /*mass_kg=*/1.5), "",
                 /*dual_carpet=*/true);
    auto plant =
        Make("multi_ep_grasp", GraspArmRobotXml(), motors, PlantModel{}, field);
    Bind(*plant, motors);
    SimulationManipulatorConfig cfg = MakeGraspConfig();
    auto rules = MakeManipulatorRules(*plant->model(), plant->robot_root_body(),
                                      std::span(&cfg, 1));
    auto* manip = dynamic_cast<ManipulatorRules*>(rules.get());
    ASSERT_NE(manip, nullptr);
    plant->AddRules(*rules);

    std::vector<PlantDrive> drives(motors.size());
    drives[1].volts = 8.0;
    drives[2].volts = 8.0;
    for (int s = 0; s < 100 && manip->held_count(0) == 0u; ++s) {
      ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    }
    ASSERT_EQ(manip->held_count(0), 1u);
    ASSERT_TRUE(plant->Step(5, drives)) << plant->failure();
    const int g0_body = mj_name2id(plant->model(), mjOBJ_BODY, "g0");
    ASSERT_GT(At(plant->data()->xfrc_applied, 6, g0_body)[2], 10.0);

    ASSERT_TRUE(plant->Reset(/*seed=*/11)) << plant->failure();
    expect_all_applied_forces_zero(*plant);
    EXPECT_EQ(manip->held_count(0), 0u);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
