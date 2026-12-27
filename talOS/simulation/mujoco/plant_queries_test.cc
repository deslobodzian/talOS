// MujocoPlant swerve perturbations, 6-DoF chassis ramp tracking, per-wheel
// contact queries, ray occlusion checks, and static scene extraction.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/hardware/sim_physics.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::sim::PlantDrive;
using hardware::sim::PlantMotor;
using plant_test::At;
using plant_test::Bind;
using plant_test::FieldXml;
using plant_test::Make;
using plant_test::Motor;
using plant_test::RobotXml;

std::string SwerveTestRobotXml(double chassis_z_m = 0.002) {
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
        R"(_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>)"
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
  return R"(<mujoco model="test_swerve">
  <compiler angle="radian" autolimits="true"/>
  <default><geom contype="4" conaffinity="21" condim="3" friction="0.6 0.005 0.0001"/></default>
  <worldbody><body name="chassis" pos="0 0 )" +
         std::to_string(chassis_z_m) + R"(">
      <freejoint name="chassis_joint" align="false"/>
      <inertial pos="0 0 0.22" mass="40" diaginertia="2.4 2.4 3.8"/>
      <geom name="rail_front" type="box" pos="0.32 0 0.08" size="0.025 0.345 0.025"/>
      <geom name="rail_back" type="box" pos="-0.32 0 0.08" size="0.025 0.345 0.025"/>
      <geom name="rail_left" type="box" pos="0 0.32 0.08" size="0.345 0.025 0.025"/>
      <geom name="rail_right" type="box" pos="0 -0.32 0.08" size="0.345 0.025 0.025"/>
      <geom name="belly" type="box" pos="0 0 0.055" size="0.345 0.345 0.003"/>
      <geom name="bumper_front" type="box" pos="0.385 0 0.10" size="0.04 0.425 0.07"/>
      <geom name="bumper_back" type="box" pos="-0.385 0 0.10" size="0.04 0.425 0.07"/>
      <geom name="bumper_left" type="box" pos="0 0.385 0.10" size="0.345 0.04 0.07"/>
      <geom name="bumper_right" type="box" pos="0 -0.385 0.10" size="0.345 0.04 0.07"/>)" +
         modules + "</body></worldbody><contact>" + excludes +
         "</contact><actuator>" + actuators + "</actuator></mujoco>";
}

std::vector<PlantDrive> SwerveDriveVolts(
    double volts,
    double torque_limit_nm = std::numeric_limits<double>::infinity()) {
  std::vector<PlantDrive> drives(8);
  for (std::size_t m_idx : {0u, 2u, 4u, 6u}) {
    drives[m_idx] = {.volts = volts,
                     .back_emf = true,
                     .min_torque_nm = -torque_limit_nm,
                     .max_torque_nm = torque_limit_nm};
  }
  return drives;
}

std::vector<PlantMotor> SwerveTestMotors() {
  return {
      Motor("fl_drive", 6.12), Motor("fl_steer", 21.43),
      Motor("fr_drive", 6.12), Motor("fr_steer", 21.43),
      Motor("bl_drive", 6.12), Motor("bl_steer", 21.43),
      Motor("br_drive", 6.12), Motor("br_steer", 21.43),
  };
}

// REQ-DEV-53: pre-compile PlantPerturbations scale wheel sliding friction on
// high-priority wheel geoms, scale subtree mass and inertia, shift root ipos
// and subtree_com (for both explicit and geom-inferred bodies), scale wheel
// radius while shifting module mount z so wheel bottoms remain grounded, and
// refuse non-positive or non-finite perturbation values fail-closed.
TEST(MujocoPlant, PreCompilePerturbationsModifyCompiledModelAndStayGrounded) {
  const std::vector<PlantMotor> motors = SwerveTestMotors();
  const std::string swerve_xml = SwerveTestRobotXml();
  PlantModel base_model{.start_x_m = 2.0, .start_y_m = 2.0};
  auto base = Make("perturb_base", swerve_xml, motors, base_model);

  PlantModel pert_model = base_model;
  pert_model.perturbations = {
      .friction_scale = 0.5,
      .mass_scale = 1.5,
      .cg_offset_x_m = 0.04,
      .cg_offset_y_m = -0.02,
      .cg_offset_z_m = 0.03,
      .wheel_radius_scale = 1.25,
  };
  auto pert = Make("perturb_applied", swerve_xml, motors, pert_model);

  const mjModel* mb = base->model();
  const mjData* db = base->data();
  const mjModel* mp = pert->model();
  const mjData* dp = pert->data();
  const int rb = base->robot_root_body();
  const int rp = pert->robot_root_body();

  // Mass and root inertia scale cleanly across the whole robot subtree.
  EXPECT_NEAR(mp->body_subtreemass[rp], mb->body_subtreemass[rb] * 1.5, 1e-9);
  EXPECT_NEAR(mp->body_mass[rp], mb->body_mass[rb] * 1.5, 1e-9);
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(At(mp->body_inertia, 3, rp)[k],
                At(mb->body_inertia, 3, rb)[k] * 1.5, 1e-9);
  }

  // Root inertial ipos scales by (M_total / M_root) so composite multi-body
  // subtree_com shifts by the exact requested cg_offset in robot frame.
  const double cg_scale = mb->body_subtreemass[rb] / mb->body_mass[rb];
  const mjtNum* base_ipos = At(mb->body_ipos, 3, rb);
  const mjtNum* pert_ipos = At(mp->body_ipos, 3, rp);
  EXPECT_NEAR(pert_ipos[0] - base_ipos[0], cg_scale * 0.04, 1e-9);
  EXPECT_NEAR(pert_ipos[1] - base_ipos[1], cg_scale * -0.02, 1e-9);
  EXPECT_NEAR(pert_ipos[2] - base_ipos[2], cg_scale * 0.03, 1e-9);

  const mjtNum* base_com = At(db->subtree_com, 3, rb);
  const mjtNum* pert_com = At(dp->subtree_com, 3, rp);
  EXPECT_NEAR(pert_com[0] - base_com[0], 0.04, 1e-9);
  EXPECT_NEAR(pert_com[1] - base_com[1], -0.02, 1e-9);
  // Wheel radius scale also raises wheel bodies by +delta_r = 0.0127 m, so z
  // COM shifts by 0.03 + wheel_frac*delta_r.
  EXPECT_GT(pert_com[2] - base_com[2], 0.03);

  // Pure multi-body cg_offset without wheel radius scaling shifts all 3 axes of
  // composite subtree_com by exact (dx, dy, dz).
  {
    PlantModel cg_only = base_model;
    cg_only.perturbations = {
        .cg_offset_x_m = 0.04, .cg_offset_y_m = -0.02, .cg_offset_z_m = 0.03};
    auto cg_plant = Make("perturb_cg_only", swerve_xml, motors, cg_only);
    const mjtNum* cg_com =
        At(cg_plant->data()->subtree_com, 3, cg_plant->robot_root_body());
    EXPECT_NEAR(cg_com[0] - base_com[0], 0.04, 1e-9);
    EXPECT_NEAR(cg_com[1] - base_com[1], -0.02, 1e-9);
    EXPECT_NEAR(cg_com[2] - base_com[2], 0.03, 1e-9);
  }

  // Every swerve wheel geom has all 3 friction components (sliding, torsional,
  // rolling) scaled proportionally (priority 1) and scaled radius with its
  // bottom staying at the exact same grounded z.
  for (const char* geom_name :
       {"fl_wheel_geom", "fr_wheel_geom", "bl_wheel_geom", "br_wheel_geom"}) {
    const int gb = mj_name2id(mb, mjOBJ_GEOM, geom_name);
    const int gp = mj_name2id(mp, mjOBJ_GEOM, geom_name);
    ASSERT_GE(gb, 0);
    ASSERT_GE(gp, 0);
    EXPECT_EQ(mp->geom_priority[gp], 1);
    for (int k = 0; k < 3; ++k) {
      EXPECT_NEAR(At(mp->geom_friction, 3, gp)[k],
                  At(mb->geom_friction, 3, gb)[k] * 0.5, 1e-12);
    }
    const double r_base = At(mb->geom_size, 3, gb)[0];
    const double r_pert = At(mp->geom_size, 3, gp)[0];
    EXPECT_NEAR(r_pert, r_base * 1.25, 1e-9);
    const double bottom_base = At(db->geom_xpos, 3, gb)[2] - r_base;
    const double bottom_pert = At(dp->geom_xpos, 3, gp)[2] - r_pert;
    EXPECT_NEAR(bottom_pert, bottom_base, 1e-9);
  }

  // Settling the perturbed robot keeps all 4 wheels cleanly grounded (no
  // sinking or bouncing off carpet).
  Bind(*pert, motors);
  const std::vector<PlantDrive> zero_drives(motors.size());
  ASSERT_TRUE(pert->Step(40, zero_drives));
  ASSERT_TRUE(pert->chassis().has_value());
  EXPECT_NEAR(pert->chassis()->z_m, 0.0, 0.005);
  std::array<WheelContactSample, 4> contacts{};
  ASSERT_EQ(pert->QueryWheelContacts(contacts), 4u);
  for (const auto& c : contacts) {
    EXPECT_GT(c.normal_force_n, 10.0F);
  }

  // Also verify cg_offset + mass_scale on a root body whose inertia is
  // inferred from geoms (no explicit <inertial> element).
  const std::string inferred_xml = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="box_chassis" pos="0 0 0.1">
      <freejoint name="box_joint" align="false"/>
      <geom name="box_geom" type="box" size="0.2 0.2 0.05" mass="10"/>
    </body>
  </worldbody></mujoco>)";
  auto inf_base = Make("inf_base", inferred_xml, {}, base_model);
  PlantModel inf_pert_model = base_model;
  inf_pert_model.perturbations = {.mass_scale = 2.0,
                                  .cg_offset_x_m = 0.05,
                                  .cg_offset_y_m = -0.03,
                                  .cg_offset_z_m = 0.02};
  auto inf_pert = Make("inf_pert", inferred_xml, {}, inf_pert_model);
  const int irb = inf_base->robot_root_body();
  const int irp = inf_pert->robot_root_body();
  EXPECT_NEAR(inf_pert->model()->body_subtreemass[irp],
              inf_base->model()->body_subtreemass[irb] * 2.0, 1e-9);
  EXPECT_NEAR(At(inf_pert->data()->subtree_com, 3, irp)[0] -
                  At(inf_base->data()->subtree_com, 3, irb)[0],
              0.05, 1e-9);
  EXPECT_NEAR(At(inf_pert->data()->subtree_com, 3, irp)[1] -
                  At(inf_base->data()->subtree_com, 3, irb)[1],
              -0.03, 1e-9);
  EXPECT_NEAR(At(inf_pert->data()->subtree_com, 3, irp)[2] -
                  At(inf_base->data()->subtree_com, 3, irb)[2],
              0.02, 1e-9);

  // Invalid perturbations fail closed.
  const std::vector<hardware::sim::PlantPerturbations> invalid = {
      {.friction_scale = 0.0},
      {.friction_scale = -1.0},
      {.friction_scale = std::numeric_limits<double>::quiet_NaN()},
      {.mass_scale = 0.0},
      {.cg_offset_x_m = std::numeric_limits<double>::infinity()},
      {.wheel_radius_scale = 0.0},
      {.battery_resistance_scale = -0.5},
  };
  for (const auto& bad : invalid) {
    PlantModel bad_model = base_model;
    bad_model.perturbations = bad;
    EXPECT_THROW(Make("perturb_bad", swerve_xml, motors, bad_model),
                 std::invalid_argument);
  }
}

// REQ-DEV-53, REQ-DEV-54: 6-DoF PlantChassis reports roll, pitch, z, vz, wx,
// wy, and wz = omega_radps matching MuJoCo's ZYX rotation matrix as a robot
// climbs a tilted ramp.
TEST(MujocoPlant, Chassis6DofTracksElevationPitchAndTwistOnRamp) {
  // Ramp pitched up along +X (~12 deg, rising from z=0 around x=2.0 to z~0.42
  // around x=4.0), with contype=1 so robot wheels collide with it.
  const std::string ramp_field = FieldXml(
      R"(<geom name="ramp" type="box" pos="3.5 2.0 0.16" size="1.5 1.5 0.04" euler="0 -0.21 0" contype="1" conaffinity="0" friction="1.0 0.005 0.0001"/>)",
      R"(<compiler angle="radian"/>)", /*dual_carpet=*/true);

  const std::vector<PlantMotor> motors = SwerveTestMotors();
  // Place robot directly over the ramp slope so it settles pitched nose-up
  // and rolls/drives along the slope.
  PlantModel model{.start_x_m = 3.2, .start_y_m = 2.0, .start_yaw_rad = 0.0};
  auto plant =
      Make("ramp_6dof", SwerveTestRobotXml(0.35), motors, model, ramp_field);
  Bind(*plant, motors);

  // Drive gently forward up the ramp (0.50 s).
  const int drive_steps = std::max(
      1, static_cast<int>(std::llround(0.50 / plant->model()->opt.timestep)));
  ASSERT_TRUE(plant->Step(drive_steps, SwerveDriveVolts(4.0)));
  ASSERT_TRUE(plant->chassis().has_value());
  const hardware::sim::PlantChassis c = *plant->chassis();
  // Nose pitched up around +Y -> negative pitch_rad in right-handed Z-up;
  // elevated well above carpet z=0.
  EXPECT_GT(c.z_m, 0.08);
  EXPECT_LT(c.pitch_rad, -0.10);
  EXPECT_NEAR(c.omega_radps, c.wz_radps, 1e-12);
  EXPECT_GT(std::fabs(c.vx_mps), 0.1);
  EXPECT_GT(std::fabs(c.vz_mps), 0.01);

  // Reconstruct R = Rz(yaw) * Ry(pitch) * Rx(roll) and verify it matches
  // MuJoCo's exact root xmat to machine precision.
  const double cr = std::cos(c.roll_rad), sr = std::sin(c.roll_rad);
  const double cp = std::cos(c.pitch_rad), sp = std::sin(c.pitch_rad);
  const double cy = std::cos(c.yaw_rad), sy = std::sin(c.yaw_rad);
  const std::array<double, 9> r_zyx = {
      cy * cp,
      cy * sp * sr - sy * cr,
      cy * sp * cr + sy * sr,
      sy * cp,
      sy * sp * sr + cy * cr,
      sy * sp * cr - cy * sr,
      -sp,
      cp * sr,
      cp * cr,
  };
  const mjtNum* xmat = At(plant->data()->xmat, 9, plant->robot_root_body());
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(r_zyx[i], xmat[i], 1e-12) << "entry " << i;
  }
}

// REQ-DEV-53: per-wheel contact query reports static weight matching mg,
// longitudinal weight transfer under acceleration, tangential slip on low
// friction, zero load and zero slip when airborne, and zero heap allocation.
TEST(MujocoPlant, WheelContactsReportLoadTransferSlipAndAirborneZero) {
  const std::vector<PlantMotor> motors = SwerveTestMotors();
  const std::string swerve_xml = SwerveTestRobotXml();
  PlantModel model{.start_x_m = 2.0, .start_y_m = 2.0};
  auto plant = Make("wheel_contacts", swerve_xml, motors, model);
  Bind(*plant, motors);
  ASSERT_EQ(plant->wheel_count(), 4u);

  // Settle at rest on flat carpet (0.30 s).
  const auto steps_for = [](const MujocoPlant& p, double s) {
    return std::max(
        1, static_cast<int>(std::llround(s / p.model()->opt.timestep)));
  };
  const std::vector<PlantDrive> zero_drives(motors.size());
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.30), zero_drives));
  std::array<WheelContactSample, 4> rest{};
  {
    const bool can_probe = testing::AllocationProbe::Unsupported().empty();
    testing::AllocationProbe probe;
    if (can_probe) probe.start();
    const std::size_t count = plant->QueryWheelContacts(rest);
    if (can_probe) {
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    }
    ASSERT_EQ(count, 4u);
  }
  const double total_mass =
      plant->model()->body_subtreemass[plant->robot_root_body()];
  const double expected_weight_n = total_mass * 9.81;
  double rest_sum_n = 0.0;
  for (const auto& w : rest) {
    rest_sum_n += w.normal_force_n;
    EXPECT_GT(w.normal_force_n, 80.0F);
    EXPECT_LT(w.slip_mps, 0.02F);
    EXPECT_NEAR(w.steer_rad, 0.0F, 1e-3F);
    EXPECT_NEAR(w.wheel_speed_rps, 0.0F, 0.05F);
  }
  EXPECT_NEAR(rest_sum_n, expected_weight_n, expected_weight_n * 0.02);

  // Forward acceleration for 0.10 s shifts normal load from front (fl, fr) to
  // rear (bl, br) due to elevated CG height (0.22 m) without lifting chassis.
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.10), SwerveDriveVolts(5.0, 1.5)));
  std::array<WheelContactSample, 4> accel{};
  ASSERT_EQ(plant->QueryWheelContacts(accel), 4u);
  const float front_load = accel[0].normal_force_n + accel[1].normal_force_n;
  const float rear_load = accel[2].normal_force_n + accel[3].normal_force_n;
  EXPECT_GT(front_load, 20.0F);
  EXPECT_GT(rear_load, front_load + 20.0F)
      << "z=" << plant->chassis()->z_m
      << " pitch=" << plant->chassis()->pitch_rad
      << " vx=" << plant->chassis()->vx_mps << " ncon=" << plant->data()->ncon
      << " nefc=" << plant->data()->nefc << " fl=" << accel[0].normal_force_n
      << " fr=" << accel[1].normal_force_n << " bl=" << accel[2].normal_force_n
      << " br=" << accel[3].normal_force_n;
  for (const auto& w : accel) {
    EXPECT_GT(w.wheel_speed_rps, 0.5F);
  }

  // Low friction under drive voltage induces measurable tangential slip while
  // all 4 wheels remain loaded on the carpet. Measure across a steady-slip
  // 0.05 s window so single-step high-slip elliptic-cone micro-chatter (<1 mm)
  // does not alias the check while asserting strictly stronger per-wheel load,
  // total mg conservation, groundedness, and slip bounds.
  PlantModel slick_model = model;
  slick_model.perturbations.friction_scale = 0.05;
  auto slick = Make("wheel_slick", swerve_xml, motors, slick_model);
  Bind(*slick, motors);
  ASSERT_TRUE(slick->Step(steps_for(*slick, 0.30), zero_drives));
  const std::vector<PlantDrive> slick_drives = SwerveDriveVolts(5.0, 0.6);
  ASSERT_TRUE(slick->Step(steps_for(*slick, 0.10), slick_drives));
  const int sample_steps = steps_for(*slick, 0.05);
  std::array<double, 4> mean_fn{};
  std::array<double, 4> grounded_slip_sum{};
  std::array<int, 4> grounded_count{};
  double max_z_m = -1.0;
  for (int k = 0; k < sample_steps; ++k) {
    ASSERT_TRUE(slick->Step(1, slick_drives));
    max_z_m = std::max(max_z_m, slick->chassis()->z_m);
    std::array<WheelContactSample, 4> step_contacts{};
    ASSERT_EQ(slick->QueryWheelContacts(step_contacts), 4u);
    for (std::size_t idx = 0; idx < step_contacts.size(); ++idx) {
      mean_fn[idx] += step_contacts[idx].normal_force_n;
      if (step_contacts[idx].normal_force_n > 20.0F) {
        grounded_slip_sum[idx] += step_contacts[idx].slip_mps;
        ++grounded_count[idx];
      }
    }
  }
  EXPECT_LT(max_z_m, 0.002);
  double total_mean_fn = 0.0;
  for (std::size_t idx = 0; idx < 4u; ++idx) {
    mean_fn[idx] /= static_cast<double>(sample_steps);
    total_mean_fn += mean_fn[idx];
    EXPECT_GT(mean_fn[idx], 80.0) << "wheel " << idx;
    ASSERT_GT(grounded_count[idx], 0) << "wheel " << idx;
    const double mean_slip =
        grounded_slip_sum[idx] / static_cast<double>(grounded_count[idx]);
    EXPECT_GT(mean_slip, 0.50) << "wheel " << idx;
  }
  EXPECT_NEAR(total_mean_fn, expected_weight_n, expected_weight_n * 0.10);

  // Airborne robot (dropped from z = 1.0 m) has zero normal force and zero
  // slip on all 4 wheels.
  auto airborne =
      Make("wheel_airborne", SwerveTestRobotXml(1.0), motors, model);
  Bind(*airborne, motors);
  ASSERT_TRUE(airborne->Step(1, zero_drives));
  std::array<WheelContactSample, 4> air{};
  ASSERT_EQ(airborne->QueryWheelContacts(air), 4u);
  for (const auto& w : air) {
    EXPECT_EQ(w.normal_force_n, 0.0F);
    EXPECT_EQ(w.slip_mps, 0.0F);
  }
}

// REQ-DEV-53: QueryWheelContacts computes wheel contact-patch velocity from the
// body-relative lever arm (con.pos - xpos[wheel_body]) rather than assuming the
// wheel geom is centered at the wheel body origin.
TEST(MujocoPlant, WheelContactsUseBodyRelativeContactLeverArm) {
  constexpr double kWheelRadiusM = 0.0508;
  constexpr double kGeomOffsetZM = -0.02;
  // Build a swerve robot whose wheel body origins sit 20 mm above the sphere
  // centers while the sphere bottoms still rest on z = 0.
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
        R"( 0.0708"><joint name=")" + p +
        R"(_steer_joint" type="hinge" axis="0 0 1" armature="0.02"/>)"
        R"(<inertial pos="0 0 0.05" mass="1.5" diaginertia="0.004 0.004 0.004"/>)"
        R"(<body name=")" +
        p + R"(_wheel" pos="0 0 0"><joint name=")" + p +
        R"(_drive_joint" type="hinge" axis="0 1 0" armature="0.001"/>)"
        R"(<geom name=")" +
        p +
        R"(_wheel_geom" type="sphere" pos="0 0 -0.02" size="0.0508" mass="0.5" )"
        R"(friction="1.1 0.005 0.0001" condim="3" solref="0.02 1" )"
        R"(solimp="0.9 0.95 0.001" priority="1"/></body></body>)";
    excludes += "<exclude body1=\"chassis\" body2=\"" + p +
                "_module\"/><exclude body1=\"chassis\" body2=\"" + p +
                "_wheel\"/>";
    actuators += "<motor name=\"" + p + "_drive\" joint=\"" + p +
                 "_drive_joint\"/><motor name=\"" + p + "_steer\" joint=\"" +
                 p + "_steer_joint\"/>";
  }
  const std::string offset_xml =
      R"(<mujoco model="offset_wheel_swerve">
  <compiler angle="radian" autolimits="true"/>
  <default><geom contype="4" conaffinity="21" condim="3" friction="0.6 0.005 0.0001"/></default>
  <worldbody><body name="chassis" pos="0 0 0.002">
      <freejoint name="chassis_joint" align="false"/>
      <inertial pos="0 0 0.22" mass="40" diaginertia="2.4 2.4 3.8"/>)" +
      modules + "</body></worldbody><contact>" + excludes +
      "</contact><actuator>" + actuators + "</actuator></mujoco>";

  const std::vector<PlantMotor> motors = SwerveTestMotors();
  PlantModel model{.start_x_m = 2.0, .start_y_m = 2.0};
  model.perturbations.friction_scale = 0.05;
  auto plant = Make("offset_wheel", offset_xml, motors, model);
  Bind(*plant, motors);
  const auto steps_for = [](const MujocoPlant& p, double s) {
    return std::max(
        1, static_cast<int>(std::llround(s / p.model()->opt.timestep)));
  };
  const std::vector<PlantDrive> zero_drives(motors.size());
  ASSERT_TRUE(plant->Step(steps_for(*plant, 0.20), zero_drives));
  // One short drive step spins the offset wheels while keeping |theta| tiny so
  // all 4 wheels remain loaded and the effective lever arm is ~0.0708 m.
  ASSERT_TRUE(plant->Step(2, SwerveDriveVolts(5.0, 0.6)));

  std::array<WheelContactSample, 4> contacts{};
  ASSERT_EQ(plant->QueryWheelContacts(contacts), 4u);
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  ASSERT_EQ(d->ncon, 4);

  const std::array<const char*, 4> wheel_names = {"fl_wheel", "fr_wheel",
                                                  "bl_wheel", "br_wheel"};
  const std::array<const char*, 4> geom_names = {
      "fl_wheel_geom", "fr_wheel_geom", "bl_wheel_geom", "br_wheel_geom"};
  for (std::size_t i = 0; i < 4u; ++i) {
    ASSERT_GT(contacts[i].normal_force_n, 40.0F) << "wheel " << i;
    const int body_id = mj_name2id(m, mjOBJ_BODY, wheel_names[i]);
    const int geom_id = mj_name2id(m, mjOBJ_GEOM, geom_names[i]);
    ASSERT_GE(body_id, 0);
    ASSERT_GE(geom_id, 0);
    // Find the contact for this wheel and compute exact world tangential speed.
    int con_idx = -1;
    for (int c = 0; c < d->ncon; ++c) {
      if (d->contact[c].geom[0] == geom_id ||
          d->contact[c].geom[1] == geom_id) {
        con_idx = c;
        break;
      }
    }
    ASSERT_GE(con_idx, 0) << "wheel " << i;
    const mjContact& con = d->contact[con_idx];
    std::array<mjtNum, 6> vel{};
    mj_objectVelocity(m, d, mjOBJ_XBODY, body_id, vel.data(), /*flg_local=*/0);
    const mjtNum* xpos = At(d->xpos, 3, body_id);
    const std::array<double, 3> r_exact = {
        con.pos[0] - xpos[0], con.pos[1] - xpos[1], con.pos[2] - xpos[2]};
    const double expected_lever_m = kWheelRadiusM - kGeomOffsetZM;
    EXPECT_NEAR(std::abs(r_exact[2]), expected_lever_m, 0.005) << "wheel " << i;
    const std::array<double, 3> v_exact = {
        vel[3] + vel[1] * r_exact[2] - vel[2] * r_exact[1],
        vel[4] + vel[2] * r_exact[0] - vel[0] * r_exact[2],
        vel[5] + vel[0] * r_exact[1] - vel[1] * r_exact[0],
    };
    const double exact_vt1 = v_exact[0] * con.frame[3] +
                             v_exact[1] * con.frame[4] +
                             v_exact[2] * con.frame[5];
    const double exact_vt2 = v_exact[0] * con.frame[6] +
                             v_exact[1] * con.frame[7] +
                             v_exact[2] * con.frame[8];
    const double exact_slip = std::hypot(exact_vt1, exact_vt2);
    // Naive geom-radius formula misses the 20 mm z offset.
    const std::array<double, 3> r_naive = {0.0, 0.0, -kWheelRadiusM};
    const std::array<double, 3> v_naive = {
        vel[3] + vel[1] * r_naive[2] - vel[2] * r_naive[1],
        vel[4] + vel[2] * r_naive[0] - vel[0] * r_naive[2],
        vel[5] + vel[0] * r_naive[1] - vel[1] * r_naive[0],
    };
    const double naive_vt1 = v_naive[0] * con.frame[3] +
                             v_naive[1] * con.frame[4] +
                             v_naive[2] * con.frame[5];
    const double naive_vt2 = v_naive[0] * con.frame[6] +
                             v_naive[1] * con.frame[7] +
                             v_naive[2] * con.frame[8];
    const double naive_slip = std::hypot(naive_vt1, naive_vt2);

    EXPECT_GT(exact_slip, 0.05) << "wheel " << i;
    EXPECT_NEAR(contacts[i].slip_mps, exact_slip, 1e-4) << "wheel " << i;
    EXPECT_GT(std::abs(contacts[i].slip_mps - naive_slip), 0.15 * exact_slip)
        << "wheel " << i;
  }
}

// REQ-DEV-54: CPU mj_ray occlusion detects static obstacles, respects
// wall-backing clearance, ignores carpet_robot (group 3) and visual geoms
// (group 4), honors ignore_body_id for chassis self-body exclusion, and fails
// closed on invalid inputs.
TEST(MujocoPlant, IsRayClearDetectsObstaclesAndHonorsClearanceAndExclusions) {
  const std::string field_xml = FieldXml(
      R"(<geom name="obstacle_wall" type="box" pos="4.0 2.0 0.75" size="0.1 0.5 0.75" contype="1" conaffinity="0" group="0"/>
    <geom name="visual_banner" type="box" pos="3.0 3.5 0.75" size="0.05 0.5 0.5" contype="0" conaffinity="0" group="4"/>)",
      R"(<compiler angle="radian"/>)", /*dual_carpet=*/true);

  const std::string robot_xml = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5">
      <freejoint name="root_jnt" align="false"/>
      <geom name="chassis_box" type="box" size="0.3 0.3 0.3" mass="10"/></body>)",
      "", R"(<default><geom contype="4" conaffinity="21"/></default>)");

  PlantModel model{.start_x_m = 2.0, .start_y_m = 2.0};
  auto plant = Make("ray_test", robot_xml, {}, model, field_xml);
  const int root = plant->robot_root_body();

  // Clear line of sight before obstacle wall.
  const double cam[3] = {2.0, 2.0, 0.75};
  const double before_wall[3] = {3.5, 2.0, 0.75};
  EXPECT_TRUE(plant->IsRayClear(cam, before_wall, 0.02, root));

  // Blocked by obstacle wall at x in [3.9, 4.1].
  const double behind_wall[3] = {5.0, 2.0, 0.75};
  EXPECT_FALSE(plant->IsRayClear(cam, behind_wall, 0.02, root));

  // Flush-mounted tag on front face of wall (x = 3.905, 5 mm behind face at
  // 3.90): clear with 0.02 m backing clearance, occluded with 0.0 clearance.
  const double wall_mounted_tag[3] = {3.905, 2.0, 0.75};
  EXPECT_TRUE(plant->IsRayClear(cam, wall_mounted_tag, 0.02, root));
  EXPECT_FALSE(plant->IsRayClear(cam, wall_mounted_tag, 0.0, root));

  // Group-4 visual banner between origin and target never occludes.
  const double vis_origin[3] = {2.0, 3.5, 0.75};
  const double vis_target[3] = {4.5, 3.5, 0.75};
  EXPECT_TRUE(plant->IsRayClear(vis_origin, vis_target, 0.02, root));

  // Self-body exclusion: ray starting inside chassis_box (at (2.0, 2.0, 0.5))
  // is blocked by chassis_box when ignore_body_id = -1, clear when
  // ignore_body_id = root.
  const double inside_chassis[3] = {2.0, 2.0, 0.5};
  const double clear_side[3] = {2.0, 4.0, 0.5};
  EXPECT_FALSE(plant->IsRayClear(inside_chassis, clear_side, 0.02, -1));
  EXPECT_TRUE(plant->IsRayClear(inside_chassis, clear_side, 0.02, root));

  // Invalid inputs fail closed.
  const double nan_pt[3] = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
  EXPECT_FALSE(plant->IsRayClear(nan_pt, clear_side, 0.02, root));
  EXPECT_FALSE(plant->IsRayClear(cam, clear_side, -0.01, root));
}

TEST(MujocoPlant,
     IsRayClearIgnoringBodyHandlesDynamicSpheresAndTargetExclusion) {
  const std::string field_xml = FieldXml(
      R"(<geom name="pillar" type="box" pos="4.0 3.0 0.5" size="0.15 0.15 0.5" contype="1" conaffinity="0"/>
    <body name="ball_front" pos="3.5 2.0 0.5">
      <freejoint name="bf_jnt"/><geom type="sphere" size="0.1" mass="0.2"/>
    </body>
    <body name="ball_back" pos="5.0 2.0 0.5">
      <freejoint name="bb_jnt"/><geom type="sphere" size="0.1" mass="0.2"/>
    </body>
    <body name="opp_box" pos="3.5 1.0 0.5">
      <freejoint name="ob_jnt"/><geom type="box" size="0.2 0.2 0.2" mass="5.0"/>
    </body>)",
      R"(<compiler angle="radian"/>)", /*dual_carpet=*/true);

  const std::string robot_xml = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5">
      <freejoint name="root_jnt" align="false"/>
      <geom name="chassis_box" type="box" size="0.3 0.3 0.3" mass="10"/>
      <body name="child_arm" pos="0.4 0 0">
        <geom name="arm_box" type="box" size="0.1 0.1 0.1" mass="1"/>
      </body>
    </body>)",
      "", R"(<default><geom contype="4" conaffinity="21"/></default>)");

  PlantModel model{.start_x_m = 2.0, .start_y_m = 2.0};
  auto plant = Make("ray_dyn_test", robot_xml, {}, model, field_xml);
  const int root = plant->robot_root_body();
  const int ball_front = mj_name2id(plant->model(), mjOBJ_BODY, "ball_front");
  const int ball_back = mj_name2id(plant->model(), mjOBJ_BODY, "ball_back");
  const int opp_box = mj_name2id(plant->model(), mjOBJ_BODY, "opp_box");
  ASSERT_GT(ball_front, 0);
  ASSERT_GT(ball_back, 0);
  ASSERT_GT(opp_box, 0);

  const double cam[3] = {2.0, 2.0, 0.5};
  const double front_center[3] = {3.5, 2.0, 0.5};
  const double back_center[3] = {5.0, 2.0, 0.5};
  const double opp_center[3] = {3.5, 1.0, 0.5};
  const double behind_opp[3] = {5.0, 0.0, 0.5};

  // Ego subtree (chassis + child_arm) is ignored, and target ball_front is
  // ignored so the ray to ball_front's center is clear.
  EXPECT_TRUE(
      plant->IsRayClearIgnoringBody(cam, front_center, root, ball_front, 0.02));
  // Without ignoring ball_front, ball_front occludes ball_back.
  EXPECT_FALSE(
      plant->IsRayClearIgnoringBody(cam, back_center, root, ball_back, 0.02));
  // Opponent dynamic box is clear when targeted, but occludes points behind it.
  EXPECT_TRUE(
      plant->IsRayClearIgnoringBody(cam, opp_center, root, opp_box, 0.02));
  EXPECT_FALSE(plant->IsRayClearIgnoringBody(cam, behind_opp, root, -1, 0.02));
}

// REQ-DEV-56: ExtractStaticScene extracts static field structure primitives
// (excluding planes, carpet, and robot geoms), field_centre dimensions, and
// swerve robot frame/bumper/wheel/module anchors including scaled wheel radius.
TEST(MujocoPlant, ExtractStaticSceneCapturesFieldGeomsAndRobotAnchors) {
  const std::string field_xml = FieldXml(
      R"(<site name="field_centre" type="box" size="8.25 4.10 0.05" group="4"/>
    <geom name="wall_box" type="box" pos="4.0 2.0 0.5" size="0.1 0.5 0.5" contype="1" conaffinity="0" rgba="0.2 0.4 0.6 1.0"/>
    <geom name="post_cyl" type="cylinder" pos="6.0 3.0 0.4" size="0.08 0.4" contype="1" conaffinity="0"/>
    <geom name="visual_marker" type="box" pos="1.0 1.0 0.5" size="0.1 0.1 0.1" contype="0" conaffinity="0"/>)",
      R"(<compiler angle="radian"/>)", /*dual_carpet=*/true);

  const std::vector<PlantMotor> motors = SwerveTestMotors();
  PlantModel model{.start_x_m = 2.0, .start_y_m = 2.0};
  model.perturbations.wheel_radius_scale = 1.2;
  auto plant =
      Make("scene_extract", SwerveTestRobotXml(), motors, model, field_xml);
  const StaticScene scene = plant->ExtractStaticScene();

  EXPECT_TRUE(scene.has_field_dimensions);
  EXPECT_NEAR(scene.field_length_m, 16.5, 1e-9);
  EXPECT_NEAR(scene.field_width_m, 8.2, 1e-9);
  ASSERT_EQ(scene.field_geoms.size(), 2u);
  EXPECT_EQ(scene.field_geoms[0].name, "wall_box");
  EXPECT_EQ(scene.field_geoms[0].kind, SceneGeom::Kind::kBox);
  EXPECT_NEAR(scene.field_geoms[0].pos_m[0], 4.0, 1e-9);
  EXPECT_NEAR(scene.field_geoms[0].rgba[2], 0.6, 1e-5);
  EXPECT_EQ(scene.field_geoms[1].name, "post_cyl");
  EXPECT_EQ(scene.field_geoms[1].kind, SceneGeom::Kind::kCylinder);
  EXPECT_NEAR(scene.field_geoms[1].size_m[0], 0.08, 1e-9);
  EXPECT_NEAR(scene.field_geoms[1].size_m[1], 0.4, 1e-9);

  ASSERT_TRUE(scene.robot.has_value());
  EXPECT_NEAR(scene.robot->frame_m[0], 0.69, 1e-3);
  EXPECT_NEAR(scene.robot->frame_m[1], 0.69, 1e-3);
  EXPECT_NEAR(scene.robot->bumper_m[0], 0.85, 1e-3);
  EXPECT_NEAR(scene.robot->bumper_m[1], 0.85, 1e-3);
  EXPECT_NEAR(scene.robot->bumper_z_m, 0.10, 1e-3);
  EXPECT_NEAR(scene.robot->wheel_radius_m, 0.0508 * 1.2, 1e-6);
  ASSERT_EQ(scene.robot->modules.size(), 4u);
  EXPECT_EQ(scene.robot->modules[0].name, "fl");
  EXPECT_NEAR(scene.robot->modules[0].pos_m[0], 0.273, 1e-6);
  EXPECT_NEAR(scene.robot->modules[0].pos_m[1], 0.273, 1e-6);
  EXPECT_NEAR(scene.robot->modules[0].pos_m[2], 0.0508 * 1.2, 1e-6);
}

// REQ-DEV-40: `field_centre` states the field's floor in the field frame, whose
// origin is the field centre. A model still drawn from the Blue corner, or a
// site that gives no half-extents, is refused rather than read as some floor.
TEST(MujocoPlant, FieldFloorRefusesACornerOriginOrSizelessFieldCentre) {
  const std::vector<PlantMotor> motors = SwerveTestMotors();
  const auto floor_of = [&](const char* name, const std::string& site) {
    auto plant = Make(name, SwerveTestRobotXml(), motors,
                      PlantModel{.start_x_m = 2.0, .start_y_m = 2.0},
                      FieldXml(site, R"(<compiler angle="radian"/>)",
                               /*dual_carpet=*/true));
    return plant->field_floor();
  };
  const auto floor = floor_of(
      "floor_ok",
      R"(<site name="field_centre" type="box" size="8.25 4.10 0.05"/>)");
  ASSERT_TRUE(floor.has_value());
  EXPECT_NEAR(floor->length_m, 16.5, 1e-9);
  EXPECT_NEAR(floor->width_m, 8.2, 1e-9);
  EXPECT_FALSE(floor_of("floor_none", "").has_value());
  EXPECT_THROW(
      floor_of(
          "floor_corner",
          R"(<site name="field_centre" type="box" pos="8.25 4.10 0" size="8.25 4.10 0.05"/>)"),
      std::invalid_argument);
  EXPECT_THROW(
      floor_of("floor_sphere", R"(<site name="field_centre" size="0.05"/>)"),
      std::invalid_argument);
}

TEST(MujocoPlant, CarriedPiecesExcludedFromEgoRayOcclusion) {
  const std::string field_xml = FieldXml(
      R"(<body name="carried_ball" pos="2.0 2.0 0.50">
           <freejoint name="cb_jnt"/>
           <geom name="cb_geom" type="sphere" size="0.10" mass="0.2"
                 contype="2" conaffinity="15"/>
         </body>)",
      R"(<compiler angle="radian"/>)", /*dual_carpet=*/true);
  const std::vector<PlantMotor> motors = SwerveTestMotors();
  auto plant = Make("carried_ray", SwerveTestRobotXml(), motors,
                    PlantModel{.start_x_m = 2.0, .start_y_m = 2.0}, field_xml);
  const int ball_body = mj_name2id(plant->model(), mjOBJ_BODY, "carried_ball");
  ASSERT_GT(ball_body, 0);

  class FakeCarryRule final : public WorldRules {
   public:
    explicit FakeCarryRule(int body) : body_(body) {}
    void Attach(const mjModel&, mjData&) override {}
    bool AfterStep(mjModel&, mjData&, uint64_t, const MatchInput&) override {
      return true;
    }
    bool IsBodyCarriedByRobot(int body_id) const noexcept override {
      return carried_ && body_id == body_;
    }
    std::string_view failure() const override { return {}; }
    int body_;
    bool carried_{false};
  };
  FakeCarryRule carry(ball_body);
  plant->AddRules(carry);

  const double origin[3] = {2.4, 2.0, 0.50};
  const double target[3] = {1.0, 2.0, 0.50};
  // When free, the ball sits directly across the ray and occludes it.
  EXPECT_FALSE(
      plant->IsRayClear(origin, target, 0.02, plant->robot_root_body()));
  // When carried inside the robot's hopper, ego rays ignore it.
  carry.carried_ = true;
  EXPECT_TRUE(
      plant->IsRayClear(origin, target, 0.02, plant->robot_root_body()));
  // Non-ego rays (ignore_body_id = -1) still see the carried ball.
  EXPECT_FALSE(plant->IsRayClear(origin, target, 0.02, -1));
}

// REQ-DEV-05: MujocoPlant::TeleportChassis moves a free-root swerve robot to
// (x_m, y_m, yaw_rad) with zero linear/angular velocity and zero wheel spin
// while preserving resting z_m and wheel encoder positions, stays stable over
// subsequent steps, rejects non-finite inputs, and returns false on welded
// models. PhysicsSimBackend::TeleportChassis works for both bound MuJoCo and
// analytic backends while keeping reported Pigeon2 yaw continuous across the
// instantaneous teleport.
TEST(MujocoPlant, TeleportChassisResetsPoseAndVelocityCleanlyOnBothBackends) {
  // Build hardware::Config first so MakePlant and PhysicsSimBackend::Configure
  // derive identical PlantMotors (gear + winding damping).
  hardware::Config cfg{};
  cfg.period_us = 5000;
  uint16_t next_id = 1;
  for (const PlantMotor& m : SwerveTestMotors()) {
    hardware::MotorConfig mc{};
    mc.id = next_id++;
    mc.name = m.name;
    mc.sensor_to_mechanism_ratio = m.gear;
    mc.slots[0].p = 10.0;
    cfg.motors.push_back(mc);
  }
  hardware::SensorConfig gyro{};
  gyro.id = next_id++;
  gyro.name = "imu";
  gyro.kind = hardware::SensorKind::kPigeon2;
  cfg.sensors.push_back(gyro);

  const std::vector<PlantMotor> motors =
      hardware::sim::PhysicsSimBackend::PlantMotors(cfg);
  auto plant = Make(
      "teleport_swerve", SwerveTestRobotXml(), motors,
      PlantModel{.start_x_m = 2.0, .start_y_m = 2.0, .start_yaw_rad = 0.25});

  hardware::sim::PhysicsSimBackend backend(
      {.start_x_m = 2.0, .start_y_m = 2.0, .start_yaw_rad = 0.25});
  backend.SetPlant(plant.get());
  ASSERT_TRUE(backend.Configure(cfg));

  // Drive all four wheels forward and turn slightly to accumulate motion and
  // wheel rotation.
  std::vector<hardware::MotorRequest> drive_cmds(cfg.motors.size());
  for (std::size_t i = 0; i < cfg.motors.size(); ++i) {
    drive_cmds[i].id = cfg.motors[i].id;
    if (cfg.motors[i].name.view().ends_with("_drive")) {
      drive_cmds[i].mode = hardware::Mode::kVoltage;
      drive_cmds[i].demand = 6.0;
    } else {
      drive_cmds[i].mode = hardware::Mode::kPosition;
      drive_cmds[i].demand = 0.05;
    }
  }
  ASSERT_TRUE(backend.Apply(drive_cmds));
  hardware::State state{};
  for (uint64_t t = 1; t <= 40; ++t) {
    state.sample_time_us = t * 5000;
    ASSERT_TRUE(backend.Read(state));
  }
  ASSERT_GT(std::hypot(backend.truth().vx_mps, backend.truth().vy_mps), 0.2);
  const double wheel_pos_before = state.motors[0].position_rot;
  const double gyro_yaw_before = state.sensors[0].position_rot;
  const double resting_z0 =
      plant->model()
          ->qpos0[plant->model()->jnt_qposadr
                      [plant->model()->body_jntadr[plant->robot_root_body()]] +
                  2];

  // Neutralize outputs (disabled) and reject non-finite teleport targets.
  backend.Neutral();
  EXPECT_FALSE(backend.TeleportChassis(std::numeric_limits<double>::quiet_NaN(),
                                       3.0, 0.0));
  EXPECT_FALSE(backend.TeleportChassis(
      3.0, std::numeric_limits<double>::infinity(), 0.0));

  // Teleport to a distant field pose with rotated heading.
  constexpr double kTargetXM = 12.75;
  constexpr double kTargetYM = 5.5;
  constexpr double kTargetYawRad = 2.4;
  ASSERT_TRUE(backend.TeleportChassis(kTargetXM, kTargetYM, kTargetYawRad));

  const auto& truth = backend.truth();
  EXPECT_NEAR(truth.x_m, kTargetXM, 1e-9);
  EXPECT_NEAR(truth.y_m, kTargetYM, 1e-9);
  EXPECT_NEAR(truth.z_m, resting_z0, 1e-6);
  EXPECT_NEAR(truth.yaw_rad, kTargetYawRad, 1e-9);
  EXPECT_NEAR(truth.vx_mps, 0.0, 1e-9);
  EXPECT_NEAR(truth.vy_mps, 0.0, 1e-9);
  EXPECT_NEAR(truth.vz_mps, 0.0, 1e-9);
  EXPECT_NEAR(truth.wx_radps, 0.0, 1e-9);
  EXPECT_NEAR(truth.wy_radps, 0.0, 1e-9);
  EXPECT_NEAR(truth.wz_radps, 0.0, 1e-9);

  // Subsequent disabled steps settle cleanly with zero wheel encoder jump and
  // continuous Pigeon2 gyro yaw.
  state.sample_time_us = std::uint64_t{41} * 5000;
  ASSERT_TRUE(backend.Read(state));
  EXPECT_NEAR(state.motors[0].position_rot, wheel_pos_before, 1e-3);
  EXPECT_NEAR(state.motors[0].velocity_rps, 0.0, 1e-2);
  EXPECT_NEAR(state.sensors[0].position_rot, gyro_yaw_before, 1e-3);
  EXPECT_NEAR(state.sensors[0].velocity_rps, 0.0, 1e-2);
  for (uint64_t t = 42; t <= 60; ++t) {
    state.sample_time_us = t * 5000;
    ASSERT_TRUE(backend.Read(state));
  }
  EXPECT_TRUE(plant->failure().empty()) << plant->failure();
  EXPECT_NEAR(backend.truth().x_m, kTargetXM, 1e-3);
  EXPECT_NEAR(backend.truth().y_m, kTargetYM, 1e-3);
  EXPECT_NEAR(backend.truth().yaw_rad, kTargetYawRad, 1e-3);

  // Welded-root model refuses MujocoPlant::TeleportChassis directly.
  const std::vector<PlantMotor> arm_motors = {Motor("arm", 10.0)};
  auto welded = Make(
      "teleport_welded",
      RobotXml(R"(<body name="base" pos="0 0 0.5">
        <inertial pos="0 0 0" mass="5" diaginertia="0.1 0.1 0.1"/>
        <body name="link">
          <joint name="arm_jnt" type="hinge" axis="0 1 0"/>
          <inertial pos="0.2 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
        </body></body>)",
               R"(<actuator><motor name="arm" joint="arm_jnt"/></actuator>)"),
      arm_motors);
  EXPECT_FALSE(welded->TeleportChassis(5.0, 3.0, 1.0));

  // Analytic dynamic swerve backend teleports cleanly with zeroed velocity and
  // continuous Pigeon2 gyro yaw.
  hardware::sim::PhysicsSimBackend analytic(
      {.start_x_m = 1.0, .start_y_m = 1.0, .start_yaw_rad = 0.0});
  analytic.SetChassisDynamics({.mass_kg = 50.0,
                               .moment_of_inertia_kg_m2 = 5.0,
                               .traction_coefficient = 1.0});
  analytic.SetSwerveModules({
      {.drive = "fl_drive", .steer = "fl_steer", .x_m = 0.273, .y_m = 0.273},
      {.drive = "fr_drive", .steer = "fr_steer", .x_m = 0.273, .y_m = -0.273},
      {.drive = "bl_drive", .steer = "bl_steer", .x_m = -0.273, .y_m = 0.273},
      {.drive = "br_drive", .steer = "br_steer", .x_m = -0.273, .y_m = -0.273},
  });
  ASSERT_TRUE(analytic.Configure(cfg));
  ASSERT_TRUE(analytic.Apply(drive_cmds));
  for (uint64_t t = 1; t <= 40; ++t) {
    state.sample_time_us = t * 5000;
    ASSERT_TRUE(analytic.Read(state));
  }
  ASSERT_GT(std::hypot(analytic.truth().vx_mps, analytic.truth().vy_mps), 0.2);
  const double analytic_gyro_before = state.sensors[0].position_rot;
  analytic.Neutral();
  ASSERT_TRUE(analytic.TeleportChassis(8.5, 4.25, -1.75));
  EXPECT_DOUBLE_EQ(analytic.truth().x_m, 8.5);
  EXPECT_DOUBLE_EQ(analytic.truth().y_m, 4.25);
  EXPECT_DOUBLE_EQ(analytic.truth().yaw_rad, -1.75);
  EXPECT_DOUBLE_EQ(analytic.truth().vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(analytic.truth().vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(analytic.truth().omega_radps, 0.0);
  state.sample_time_us = std::uint64_t{41} * 5000;
  ASSERT_TRUE(analytic.Read(state));
  EXPECT_NEAR(state.sensors[0].position_rot, analytic_gyro_before, 1e-6);
  EXPECT_NEAR(state.sensors[0].velocity_rps, 0.0, 1e-6);
  EXPECT_NEAR(analytic.truth().x_m, 8.5, 1e-6);
  EXPECT_NEAR(analytic.truth().y_m, 4.25, 1e-6);
}

// REQ-DEV-05: RestartMatch puts the world back to its start with the robot at
// the pose asked for, without the wheel encoders or the gyro jumping.
TEST(MujocoPlant, RestartMatchPutsTheWorldBackWithTheRobotAtThePose) {
  constexpr double kStartXM = 2.0;
  constexpr double kStartYM = 2.0;
  constexpr double kBallXM = 5.0;
  constexpr double kTargetXM = 9.0;
  constexpr double kTargetYM = 4.0;
  constexpr double kTargetYawRad = -2.0;
  constexpr double kDriveV = 6.0;
  constexpr uint64_t kPeriodUs = 5000;
  constexpr uint64_t kDriveTicks = 40;
  constexpr double kExactM = 1e-9;

  hardware::Config cfg{};
  cfg.period_us = kPeriodUs;
  uint16_t next_id = 1;
  for (const PlantMotor& m : SwerveTestMotors()) {
    hardware::MotorConfig mc{};
    mc.id = next_id++;
    mc.name = m.name;
    mc.sensor_to_mechanism_ratio = m.gear;
    cfg.motors.push_back(mc);
  }
  hardware::SensorConfig gyro{};
  gyro.id = next_id++;
  gyro.name = "imu";
  gyro.kind = hardware::SensorKind::kPigeon2;
  cfg.sensors.push_back(gyro);
  auto plant = Make("restart_match", SwerveTestRobotXml(),
                    hardware::sim::PhysicsSimBackend::PlantMotors(cfg),
                    PlantModel{.start_x_m = kStartXM, .start_y_m = kStartYM},
                    R"(<mujoco><worldbody>
             <geom name="floor" type="plane" size="0 0 1"/>
             <body name="ball" pos="5 0 0.1"><freejoint/>
               <geom type="sphere" size="0.1" mass="0.2"/></body>
           </worldbody></mujoco>)");
  hardware::sim::PhysicsSimBackend backend(
      {.start_x_m = kStartXM, .start_y_m = kStartYM});
  backend.SetPlant(plant.get());
  ASSERT_TRUE(backend.Configure(cfg));

  std::vector<hardware::MotorRequest> drive(cfg.motors.size());
  for (std::size_t i = 0; i < drive.size(); ++i) {
    drive[i].id = cfg.motors[i].id;
    if (cfg.motors[i].name.view().ends_with("_drive")) {
      drive[i].mode = hardware::Mode::kVoltage;
      drive[i].demand = kDriveV;
    }
  }
  ASSERT_TRUE(backend.Apply(drive));
  hardware::State state{};
  uint64_t tick = 0;
  while (tick < kDriveTicks) {
    state.sample_time_us = ++tick * kPeriodUs;
    ASSERT_TRUE(backend.Read(state));
  }
  ASSERT_GT(backend.truth().x_m, kStartXM);
  mjModel const* m = plant->model();
  const int ball_qpos =
      m->jnt_qposadr[m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "ball")]];
  // A piece the last run knocked away.
  const_cast<mjData*>(plant->data())->qpos[ball_qpos] = kBallXM + 1.0;
  const hardware::State before = state;

  backend.Neutral();
  EXPECT_FALSE(backend.RestartMatch(std::numeric_limits<double>::quiet_NaN(),
                                    kTargetYM, kTargetYawRad));
  EXPECT_GT(plant->data()->qpos[ball_qpos], kBallXM);
  ASSERT_TRUE(backend.RestartMatch(kTargetXM, kTargetYM, kTargetYawRad));
  EXPECT_DOUBLE_EQ(plant->data()->qpos[ball_qpos], kBallXM);
  EXPECT_NEAR(backend.truth().x_m, kTargetXM, kExactM);
  EXPECT_NEAR(backend.truth().y_m, kTargetYM, kExactM);
  EXPECT_NEAR(backend.truth().yaw_rad, kTargetYawRad, kExactM);
  EXPECT_NEAR(backend.truth().vx_mps, 0.0, kExactM);

  constexpr double kEncoderToleranceRot = 1e-3;
  state.sample_time_us = ++tick * kPeriodUs;
  ASSERT_TRUE(backend.Read(state));
  for (std::size_t i = 0; i < cfg.motors.size(); ++i) {
    EXPECT_NEAR(state.motors[i].position_rot, before.motors[i].position_rot,
                kEncoderToleranceRot)
        << cfg.motors[i].name.view();
  }
  EXPECT_NEAR(state.sensors[0].position_rot, before.sensors[0].position_rot,
              kEncoderToleranceRot);
  EXPECT_TRUE(plant->failure().empty()) << plant->failure();
}

// REQ-DEV-05: RestartMatch from an actively driven state neutralizes motor
// commands without requiring a manual Neutral() call first, so same-tick
// Disable + Reset produces zero post-reset drive spike on the next Read().
TEST(MujocoPlant, RestartMatchNeutralizesActiveDriveWithoutManualNeutral) {
  constexpr double kStartXM = 2.0;
  constexpr double kStartYM = 2.0;
  constexpr double kTargetXM = 8.0;
  constexpr double kTargetYM = 3.5;
  constexpr double kTargetYawRad = 1.25;
  constexpr double kDriveV = 6.0;
  constexpr uint64_t kPeriodUs = 5000;
  constexpr uint64_t kDriveTicks = 40;
  constexpr double kPoseTolM = 1e-3;
  constexpr double kVelTolMps = 1e-3;

  hardware::Config cfg{};
  cfg.period_us = kPeriodUs;
  uint16_t next_id = 1;
  for (const PlantMotor& m : SwerveTestMotors()) {
    hardware::MotorConfig mc{};
    mc.id = next_id++;
    mc.name = m.name;
    mc.sensor_to_mechanism_ratio = m.gear;
    cfg.motors.push_back(mc);
  }
  auto plant = Make("restart_match_neutralizes_drive", SwerveTestRobotXml(),
                    hardware::sim::PhysicsSimBackend::PlantMotors(cfg),
                    PlantModel{.start_x_m = kStartXM, .start_y_m = kStartYM});
  hardware::sim::PhysicsSimBackend backend(
      {.start_x_m = kStartXM, .start_y_m = kStartYM});
  backend.SetPlant(plant.get());
  ASSERT_TRUE(backend.Configure(cfg));

  std::vector<hardware::MotorRequest> drive(cfg.motors.size());
  for (std::size_t i = 0; i < drive.size(); ++i) {
    drive[i].id = cfg.motors[i].id;
    if (cfg.motors[i].name.view().ends_with("_drive")) {
      drive[i].mode = hardware::Mode::kVoltage;
      drive[i].demand = kDriveV;
    }
  }
  ASSERT_TRUE(backend.Apply(drive));
  hardware::State state{};
  uint64_t tick = 0;
  while (tick < kDriveTicks) {
    state.sample_time_us = ++tick * kPeriodUs;
    ASSERT_TRUE(backend.Read(state));
  }
  ASSERT_GT(std::hypot(backend.truth().vx_mps, backend.truth().vy_mps), 0.2);

  // Do NOT call backend.Neutral() before RestartMatch.
  ASSERT_TRUE(backend.RestartMatch(kTargetXM, kTargetYM, kTargetYawRad));
  state.sample_time_us = ++tick * kPeriodUs;
  ASSERT_TRUE(backend.Read(state));
  for (std::size_t i = 0; i < cfg.motors.size(); ++i) {
    EXPECT_DOUBLE_EQ(backend.applied_voltage(i), 0.0)
        << cfg.motors[i].name.view();
    EXPECT_DOUBLE_EQ(state.motors[i].voltage, 0.0) << cfg.motors[i].name.view();
  }
  EXPECT_NEAR(backend.truth().x_m, kTargetXM, kPoseTolM);
  EXPECT_NEAR(backend.truth().y_m, kTargetYM, kPoseTolM);
  EXPECT_NEAR(backend.truth().yaw_rad, kTargetYawRad, kPoseTolM);
  EXPECT_NEAR(backend.truth().vx_mps, 0.0, kVelTolMps);
  EXPECT_NEAR(backend.truth().vy_mps, 0.0, kVelTolMps);
  EXPECT_NEAR(backend.truth().omega_radps, 0.0, kVelTolMps);
  EXPECT_TRUE(plant->failure().empty()) << plant->failure();
}

}  // namespace
}  // namespace talos::simulation::mujoco
