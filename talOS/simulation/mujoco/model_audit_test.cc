// Component tests for static and dynamic MuJoCo asset auditing: static checks
// (solref >= 2*dt, zero margin/gap, override disabled, positive mass & inertia
// triangle inequality, zero startup warnings, initial qpos0 penetration) and
// dynamic scenarios S1 (drop/settle), S2 (dual-axis tilt sweep / elliptic cone
// isotropy), S3 (push, roll decay, and passive mjENBL_ENERGY monotonicity), S6
// (joint articulation sweep), and S10 (18 m/s thin-slab non-tunneling) on
// arena.xml, checked-in robot XMLs, and a full 4-module swerve+climber robot.

#include "talOS/simulation/mujoco/model_audit.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"

namespace talos::simulation::mujoco {
namespace {

using plant_test::Make;
using plant_test::Motor;

std::string Runfile(const char* env_var) {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv(env_var);
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", unset " + env_var);
  }
  return runfiles->Rlocation(path);
}

std::string SwerveClimberRobotXml() {
  std::string modules;
  std::string excludes;
  std::string actuators;
  struct Corner {
    const char* id;
    const char* xy;
  };
  for (const Corner& c :
       {Corner{"fl", "0.273 0.273"}, Corner{"fr", "0.273 -0.273"},
        Corner{"bl", "-0.273 0.273"}, Corner{"br", "-0.273 -0.273"}}) {
    const std::string p{c.id};
    modules +=
        "<body name=\"" + p + "_module\" pos=\"" + c.xy +
        R"( 0.0508"><joint name=")" + p +
        R"(_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>)"
        R"(<inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>)"
        R"(<body name=")" +
        p + R"(_wheel" pos="0 0 0"><joint name=")" + p +
        R"(_drive_joint" type="hinge" axis="0 1 0" armature="0.0045"/>)"
        R"(<geom name=")" +
        p +
        R"(_wheel_geom" type="sphere" size="0.0508" mass="0.5" )"
        R"(friction="1.1 0.005 0.0001" condim="3" solref="0.02 1" )"
        R"(solimp="0.9 0.95 0.001" priority="1"/></body></body>)";
    excludes += "<exclude body1=\"chassis\" body2=\"" + p +
                "_module\"/><exclude body1=\"chassis\" body2=\"" + p +
                "_wheel\"/>";
    actuators += "<motor name=\"" + p + "_drive\" joint=\"" + p +
                 "_drive_joint\"/><motor name=\"" + p + "_steer\" joint=\"" +
                 p + "_steer_joint\"/>";
  }
  return R"(<mujoco model="audit_swerve_climber">
  <compiler angle="radian" autolimits="true"/>
  <default><geom contype="4" conaffinity="21" condim="3" friction="0.6 0.005 0.0001"/></default>
  <worldbody><body name="chassis" pos="0 0 0.002">
      <freejoint name="chassis_joint" align="false"/>
      <inertial pos="0 0 0.22" mass="45" diaginertia="2.4 2.4 3.8"/>
      <geom name="belly" type="box" pos="0 0 0.055" size="0.345 0.345 0.003"/>
      <geom name="bumper_front" type="box" pos="0.385 0 0.12" size="0.04 0.425 0.06"/>
      <geom name="bumper_back" type="box" pos="-0.385 0 0.12" size="0.04 0.425 0.06"/>
      <geom name="bumper_left" type="box" pos="0 0.385 0.12" size="0.345 0.04 0.06"/>
      <geom name="bumper_right" type="box" pos="0 -0.385 0.12" size="0.345 0.04 0.06"/>
      <body name="climber_carriage" pos="-0.25 0 0.45">
        <joint name="climber_joint" type="slide" axis="0 0 1" limited="true"
               range="0 0.85" armature="64.0" damping="1.0"/>
        <inertial pos="0 0 -0.20" mass="2.0" diaginertia="0.03 0.03 0.01"/>
        <geom name="climber_mast" type="box" pos="0 0 -0.20"
              size="0.0125 0.10 0.20"/>
      </body>)" +
         modules + "</body></worldbody><contact>" + excludes +
         R"(<exclude body1="chassis" body2="climber_carriage"/></contact><actuator>)" +
         actuators +
         R"(<motor name="climber" joint="climber_joint" gear="40"/></actuator></mujoco>)";
}

std::vector<hardware::sim::PlantMotor> SwerveClimberMotors() {
  return {
      Motor("fl_drive", 6.75), Motor("fl_steer", 12.8), Motor("fr_drive", 6.75),
      Motor("fr_steer", 12.8), Motor("bl_drive", 6.75), Motor("bl_steer", 12.8),
      Motor("br_drive", 6.75), Motor("br_steer", 12.8), Motor("climber", 20.0),
  };
}

std::vector<hardware::sim::PlantMotor> RigMotors() {
  return {Motor("flywheel_motor", 1.0), Motor("feeder_motor", 3.0)};
}

std::vector<hardware::sim::PlantMotor> ExampleShooterRigMotors() {
  return {Motor("roller", 1.0), Motor("flywheel", 1.0)};
}

std::vector<hardware::sim::PlantMotor> ExampleSwerveRobotMotors() {
  return {
      Motor("front_left_drive", 6.75),
      Motor("front_left_steer", 12.8),
      Motor("front_right_drive", 6.75),
      Motor("front_right_steer", 12.8),
      Motor("back_left_drive", 6.75),
      Motor("back_left_steer", 12.8),
      Motor("back_right_drive", 6.75),
      Motor("back_right_steer", 12.8),
      Motor("roller", 1.0),
      Motor("feeder", 1.0),
      Motor("flywheel", 1.0),
  };
}

// REQ-DEV-37, REQ-DEV-51, REQ-DEV-53: arena.xml + checked-in rig, shooter_rig,
// swerve_robot, rover, arm, and swerve+climber robots pass the compiled-model
// static audit.
TEST(ModelAuditTest, StaticAuditPassesOnArenaAndCheckedInRobots) {
  InstallMujocoProcessHandlers();
  const std::string arena = Runfile("ARENA_XML");

  {
    auto plant = MakePlant({.field_xml = arena,
                            .robot_xml = Runfile("SWERVE_ROBOT_XML"),
                            .start_x_m = 2.0,
                            .start_y_m = 4.0},
                           ExampleSwerveRobotMotors());
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
    const DropSettleReport s1 = RunDropSettleAudit(
        *plant->model(), {.target_body = plant->robot_root_body(),
                          .drop_height_m = 0.01,
                          .duration_s = 1.0});
    EXPECT_TRUE(s1.passed) << s1.failure;
    EXPECT_LE(s1.settled_penetration_m, 0.003);
  }
  {
    auto plant = MakePlant({.field_xml = arena,
                            .robot_xml = Runfile("SHOOTER_RIG_XML"),
                            .start_x_m = 2.0,
                            .start_y_m = 4.0},
                           ExampleShooterRigMotors());
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
  }
  {
    auto plant = MakePlant({.field_xml = arena,
                            .robot_xml = Runfile("RIG_XML"),
                            .start_x_m = 2.0,
                            .start_y_m = 4.0},
                           RigMotors());
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
  }
  {
    const std::vector<hardware::sim::PlantMotor> rover_motors = {
        Motor("roller", 2.0)};
    auto plant = MakePlant({.field_xml = arena,
                            .robot_xml = Runfile("ROVER_XML"),
                            .start_x_m = 2.0,
                            .start_y_m = 2.0},
                           rover_motors);
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
  }
  {
    const std::vector<hardware::sim::PlantMotor> arm_motors = {
        Motor("arm", 50.0)};
    auto plant = MakePlant({.field_xml = arena,
                            .robot_xml = Runfile("ARM_XML"),
                            .start_x_m = 2.0,
                            .start_y_m = 2.0},
                           arm_motors);
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
  }
  {
    auto plant = Make(
        "audit_swerve", SwerveClimberRobotXml(), SwerveClimberMotors(),
        PlantModel{.field_xml = arena, .start_x_m = 2.0, .start_y_m = 2.0});
    const StaticAuditReport report = AuditCompiledModel(*plant->model());
    EXPECT_TRUE(report.ok()) << report.Summary();
    EXPECT_LE(report.max_initial_penetration_m, 0.002);
  }
}

// REQ-DEV-51, REQ-DEV-53: static auditor catches solref < 2*dt, non-zero
// margin/gap, mjENBL_OVERRIDE, violated inertia triangle inequality, and
// initial qpos0 interpenetration.
TEST(ModelAuditTest, StaticAuditCatchesEachAssetDefect) {
  InstallMujocoProcessHandlers();
  const std::string bad_robot = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="box" pos="0 0 0.04">
      <freejoint name="box_joint" align="false"/>
      <inertial pos="0 0 0" mass="5" diaginertia="0.1 0.1 0.1"/>
      <geom name="bad_geom" type="box" size="0.1 0.1 0.05"
            solref="0.003 1" margin="0.005"/>
    </body>
  </worldbody></mujoco>)";
  auto plant = Make("static_bad", bad_robot, {});
  const std::unique_ptr<mjModel, MujocoPlant::ModelDeleter> m(
      mj_copyModel(nullptr, plant->model()));
  m->opt.enableflags |= static_cast<int>(mjENBL_OVERRIDE);
  const int box_body = mj_name2id(m.get(), mjOBJ_BODY, "box");
  ASSERT_GT(box_body, 0);
  // Violate triangle inequality: I0 + I1 = 0.02 < I2 = 0.5.
  m->body_inertia[3 * box_body + 0] = 0.01;
  m->body_inertia[3 * box_body + 1] = 0.01;
  m->body_inertia[3 * box_body + 2] = 0.50;

  const StaticAuditReport report = AuditCompiledModel(*m);
  EXPECT_FALSE(report.ok());
  const std::string summary = report.Summary();
  EXPECT_NE(summary.find("option.override_disabled"), std::string::npos)
      << summary;
  EXPECT_NE(summary.find("geom.solref_stability_margin"), std::string::npos)
      << summary;
  EXPECT_NE(summary.find("geom.zero_margin_gap"), std::string::npos) << summary;
  EXPECT_NE(summary.find("body.inertia_triangle"), std::string::npos)
      << summary;
  EXPECT_NE(summary.find("startup.initial_penetration"), std::string::npos)
      << summary;
}

// REQ-DEV-37, REQ-DEV-53: S1 drop & settle on arena piece and swerve robot.
TEST(ModelAuditTest, DynamicS1DropSettleMatchesWeightWithBoundedPenetration) {
  InstallMujocoProcessHandlers();
  auto plant = Make("s1_swerve", SwerveClimberRobotXml(), SwerveClimberMotors(),
                    PlantModel{.field_xml = Runfile("ARENA_XML"),
                               .start_x_m = 2.0,
                               .start_y_m = 2.0});
  const mjModel& m = *plant->model();

  const DropSettleReport robot_s1 =
      RunDropSettleAudit(m, {.target_body = plant->robot_root_body(),
                             .drop_height_m = 0.01,
                             .duration_s = 1.0});
  EXPECT_TRUE(robot_s1.passed) << robot_s1.failure;
  EXPECT_LE(robot_s1.settled_penetration_m, 0.003);

  const int piece0 = mj_name2id(&m, mjOBJ_BODY, "piece_00");
  ASSERT_GT(piece0, 0);
  const DropSettleReport piece_s1 = RunDropSettleAudit(
      m, {.target_body = piece0, .drop_height_m = 0.02, .duration_s = 1.0});
  EXPECT_TRUE(piece_s1.passed) << piece_s1.failure;
  EXPECT_LE(piece_s1.settled_penetration_m, 0.003);
}

// REQ-DEV-53: S2 dual-axis gravity tilt sweep verifies implied static friction
// mu = tan(theta_slip) and elliptic-cone directional isotropy.
TEST(ModelAuditTest, DynamicS2DualAxisTiltSweepMeasuresIsotropicFriction) {
  InstallMujocoProcessHandlers();
  constexpr double kTargetMu = 0.70;
  const std::string sled_xml = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="sled" pos="0 0 0.052">
      <freejoint name="sled_joint" align="false"/>
      <geom name="sled_geom" type="box" size="0.25 0.25 0.05" mass="20"
            friction="0.70 0.005 0.0001" condim="3" priority="1"
            solref="0.02 1"/>
    </body>
  </worldbody></mujoco>)";
  auto plant = Make("tilt_sled", sled_xml, {});
  const TiltSweepReport s2 = RunTiltSweepAudit(
      *plant->model(),
      {.target_body = plant->robot_root_body(), .max_tilt_deg = 55.0});
  ASSERT_TRUE(s2.passed) << s2.failure;
  for (int axis = 0; axis < 4; ++axis) {
    EXPECT_NEAR(s2.implied_mu[axis], kTargetMu, 0.12)
        << "axis " << axis << " slipped at " << s2.slip_angle_deg[axis]
        << " deg";
  }
  const double mu_min =
      *std::min_element(s2.implied_mu.begin(), s2.implied_mu.end());
  const double mu_max =
      *std::max_element(s2.implied_mu.begin(), s2.implied_mu.end());
  EXPECT_LE(mu_max - mu_min, 0.08) << "elliptic cone should be isotropic";
}

// REQ-DEV-37, REQ-DEV-53: S3 planar push verifies rolling deceleration on
// arena pieces and passive mechanical energy monotonicity (mjENBL_ENERGY).
TEST(ModelAuditTest, DynamicS3PushRollDecayAndPassiveEnergyMonotonicity) {
  InstallMujocoProcessHandlers();
  auto plant = MakePlant({.field_xml = Runfile("ARENA_XML"),
                          .robot_xml = Runfile("RIG_XML"),
                          .start_x_m = 2.0,
                          .start_y_m = 4.0},
                         RigMotors());
  const mjModel& m = *plant->model();
  const int piece0 = mj_name2id(&m, mjOBJ_BODY, "piece_00");
  ASSERT_GT(piece0, 0);

  const PushEnergyReport s3 =
      RunPushAndEnergyAudit(m, {.target_body = piece0,
                                .settle_s = 0.25,
                                .push_speed_mps = 2.0,
                                .duration_s = 1.5,
                                .max_energy_increase_j = 0.02,
                                .min_speed_decay_fraction = 0.15});
  EXPECT_TRUE(s3.passed) << s3.failure;
  EXPECT_LT(s3.final_speed_mps, s3.initial_speed_mps * 0.85);
  EXPECT_LE(s3.peak_energy_j, s3.initial_energy_j + 0.02);
}

// REQ-DEV-41, REQ-DEV-53: S6 joint-limit articulation sweep checks limited
// joints across [rmin, rmax] for self-collision or warnings.
TEST(ModelAuditTest, DynamicS6ArticulationSweepAcrossClimberStroke) {
  InstallMujocoProcessHandlers();
  auto plant =
      Make("s6_climber", SwerveClimberRobotXml(), SwerveClimberMotors(),
           PlantModel{.start_x_m = 2.0, .start_y_m = 2.0});
  const ArticulationSweepReport s6 = RunArticulationSweepAudit(
      *plant->model(), {.root_body = plant->robot_root_body()});
  EXPECT_TRUE(s6.passed) << s6.failure;
  EXPECT_GE(s6.joints_swept, 1);
  EXPECT_LE(s6.max_self_penetration_m, 0.005);
}

// REQ-DEV-37, REQ-DEV-53: S10 high-speed (18 m/s) projectile impact against a
// 10 mm thin slab does not tunnel at default 2.5 ms timestep and bounds
// penetration and bounce ratio.
TEST(ModelAuditTest, DynamicS10HighSpeedThinSlabDoesNotTunnel) {
  InstallMujocoProcessHandlers();
  auto plant = MakePlant({.field_xml = Runfile("ARENA_XML"),
                          .robot_xml = Runfile("RIG_XML"),
                          .start_x_m = 2.0,
                          .start_y_m = 4.0},
                         RigMotors());
  const ThinSlabReport s10 =
      RunThinSlabTunnelingAudit(*plant->model(), {.launch_speed_mps = 18.0,
                                                  .piece_radius_m = 0.075,
                                                  .piece_mass_kg = 0.215,
                                                  .slab_thickness_m = 0.01});
  EXPECT_TRUE(s10.passed) << s10.failure;
  EXPECT_FALSE(s10.tunneled);
  EXPECT_LT(s10.max_x_m, s10.slab_x_m);
}

// REQ-DEV-37, REQ-DEV-53: solver convergence check on 4-module swerve +
// arena.xml verifying Newton converges cleanly without solver saturation,
// excessive penetration, or MuJoCo warnings at 2.5 ms timestep + impratio=10.
TEST(ModelAuditTest, SolverConvergenceAndSpeedOnArenaSwerve) {
  InstallMujocoProcessHandlers();
  const std::string arena = Runfile("ARENA_XML");
  const auto motors = SwerveClimberMotors();
  constexpr int kSimSteps = 400;  // 1.0 s at 2.5 ms/step

  for (const SolverType solver : {SolverType::kCg, SolverType::kNewton}) {
    auto plant = Make("bench_swerve", SwerveClimberRobotXml(), motors,
                      PlantModel{.field_xml = arena,
                                 .start_x_m = 2.0,
                                 .start_y_m = 2.0,
                                 .sleeping = true,
                                 .solver = solver,
                                 .iterations = kDefaultSolverIterations,
                                 .impratio = kDefaultImpratio});
    plant_test::Bind(*plant, motors);
    std::vector<hardware::sim::PlantDrive> drives(motors.size());
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (motors[i].name.ends_with("_drive")) {
        drives[i] = {.volts = 4.0, .back_emf = true};
      }
    }
    ASSERT_TRUE(plant->Step(kSimSteps, drives)) << plant->failure();
    const PlantHealthMetrics& h = plant->health_metrics();
    std::cout << (solver == SolverType::kCg ? "CG" : "Newton")
              << " (1.0 s sim = " << kSimSteps
              << " steps @ 2.5 ms): max_niter=" << h.max_solver_niter
              << ", sat_steps=" << h.solver_saturation_steps
              << ", max_pen_mm=" << (h.max_penetration_m * 1000.0)
              << ", peak_ncon=" << h.peak_ncon << "\n";
    if (solver == SolverType::kNewton) {
      EXPECT_EQ(h.solver_saturation_steps, 0u);
      EXPECT_LE(h.max_solver_niter, 15);
    }
    EXPECT_LE(h.max_penetration_m, 0.005);
    for (int w = 0; w < mjNWARNING; ++w) {
      EXPECT_EQ(h.warning_counts[static_cast<std::size_t>(w)], 0);
    }
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
