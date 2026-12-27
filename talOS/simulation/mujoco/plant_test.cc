// MujocoPlant and MakePlant (REQ-DEV-37), on inline MJCF: binding by name,
// the torque law MuJoCo integrates per step, rotor frames, the chassis,
// world inputs, failure, and the WorldRules seam.

#include "talOS/simulation/mujoco/plant.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/plant_test_support.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::ConfigError;
using hardware::sim::PlantDrive;
using hardware::sim::PlantInput;
using hardware::sim::PlantMotor;
using plant_test::At;
using plant_test::Bind;
using plant_test::FieldXml;
using plant_test::HingeRobot;
using plant_test::kBackEmfConstantVPerRadS;
using plant_test::kNoLoadDragNmPerRadS;
using plant_test::kStepS;
using plant_test::kTorqueConstantNmPerA;
using plant_test::kWindingResistanceOhm;
using plant_test::Make;
using plant_test::ModelBytes;
using plant_test::Motor;
using plant_test::RobotXml;
using testing::ThrowsContaining;

// Minimal callback-driven WorldRules for focused one-off hooks.
class CallbackRule final : public WorldRules {
 public:
  std::function<void(const mjModel&, mjData&)> on_attach;
  std::function<bool(mjModel&, mjData&, uint64_t, const MatchInput&)>
      on_after_step;
  void Attach(const mjModel& m, mjData& d) override {
    if (on_attach) on_attach(m, d);
  }
  bool AfterStep(mjModel& m, mjData& d, uint64_t step,
                 const MatchInput& in) override {
    return on_after_step ? on_after_step(m, d, step, in) : true;
  }
  std::string_view failure() const override { return {}; }
};

// REQ-DEV-37: a motor is bound by the actuator of its name, whatever the
// order of either list; one no actuator names stays unbound.
TEST(MujocoPlant, BindsEachMotorToTheActuatorOfItsName) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="base">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="link_b"><joint name="joint_b" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
    <body name="link_a"><joint name="joint_a" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
  </body>
</worldbody>
<actuator>
  <motor name="b" joint="joint_b"/>
  <motor name="a" joint="joint_a"/>
</actuator></mujoco>)";
  const std::vector<PlantMotor> motors = {Motor("a"), Motor("x"), Motor("b")};
  auto plant = Make("binds", robot, motors);
  EXPECT_EQ(Bind(*plant, motors), (std::vector<bool>{true, false, true}));

  // Drive only motor 2, "b": joint_b turns, joint_a does not.
  std::vector<PlantDrive> drives(3);
  drives[2].volts = 6.0;
  ASSERT_TRUE(plant->Step(4, drives));
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const int joint_a = mj_name2id(m, mjOBJ_JOINT, "joint_a");
  const int joint_b = mj_name2id(m, mjOBJ_JOINT, "joint_b");
  EXPECT_GT(d->qvel[m->jnt_dofadr[joint_b]], 0.0);
  EXPECT_EQ(d->qvel[m->jnt_dofadr[joint_a]], 0.0);
  EXPECT_GT(plant->rotor(2).velocity_rps, 0.0);
  EXPECT_EQ(plant->rotor(0).velocity_rps, 0.0);
  EXPECT_EQ(plant->rotor(1).velocity_rps, 0.0);
}

// REQ-DEV-37: one mj_step is the implicit update of PlantDrive's torque law
// through the gear: rotor torque k_t/R·(V − k_e·ω_r) − b_m·ω_r at ω_r = G·v,
// so the mechanism sees G·k_t/R·V − G²·(k_t·k_e/R + b_m)·v, its velocity
// term integrated implicitly. G = 5 tells G from G².
TEST(MujocoPlant, OneStepIsTheImplicitTorqueLawThroughTheGear) {
  constexpr double kJ = 0.002;
  for (const double gear : {1.0, 5.0}) {
    SCOPED_TRACE("G = " + std::to_string(gear));
    const std::vector<PlantMotor> motors = {Motor("arm", gear)};
    auto plant = Make("implicit", HingeRobot(kJ), motors);
    Bind(*plant, motors);
    const PlantDrive drive{.volts = 12.0, .back_emf = true};
    const double gain = gear * kTorqueConstantNmPerA / kWindingResistanceOhm;
    const double velocity_term =
        gear * gear *
        (kTorqueConstantNmPerA * kBackEmfConstantVPerRadS /
             kWindingResistanceOhm +
         kNoLoadDragNmPerRadS);
    double v = 0.0;
    double q = 0.0;
    for (int step = 1; step <= 2; ++step) {
      ASSERT_TRUE(plant->Step(1, std::span(&drive, 1)));
      // qfrc = gain·V − G²·k_t·k_e/R·v − G²·b_m·v; qH = J + h·velocity_term.
      v += kStepS * (gain * drive.volts - velocity_term * v) /
           (kJ + kStepS * velocity_term);
      q += kStepS * v;
      const double expected_rps = gear * v / (2.0 * std::numbers::pi);
      EXPECT_NEAR(plant->rotor(0).velocity_rps, expected_rps,
                  1e-12 * expected_rps)
          << "step " << step;
      EXPECT_NEAR(plant->rotor(0).position_rot,
                  gear * q / (2.0 * std::numbers::pi), 1e-12 * gear * q)
          << "step " << step;
    }
  }
}

// The torque limits clamp at every mj_step, at that step's speed, on both
// sides. Each row's Steps start clamped (constant torque, only the drag
// implicit) and, as back EMF moves, leave the clamp mid-Step for the implicit
// law; the last row is the 0 A torque-current drive {0 V, back EMF, [0, +∞]}
// on a rotor already turning forward, whose lower bound holds it at zero
// torque.
TEST(MujocoPlant, TorqueLimitsClampAtEveryStep) {
  constexpr double kJ = 0.004;
  constexpr double kGear = 3.0;
  constexpr double kInf = std::numeric_limits<double>::infinity();
  struct Phase {
    PlantDrive drive;
    int steps;
  };
  struct Case {
    const char* what;
    std::vector<Phase> phases;
  };
  // Stall torque at 12 V is 7.1 N·m at the rotor.
  const auto steps_for = [](double s) {
    return std::max(1, static_cast<int>(std::llround(s / kStepS)));
  };
  const std::vector<Case> cases = {
      {"upper bound", {{{12.0, true, -kInf, 3.0}, steps_for(0.10)}}},
      {"lower bound", {{{-12.0, true, -3.0, kInf}, steps_for(0.10)}}},
      {"0 A on a forward rotor",
       {{{12.0, true, -kInf, kInf}, steps_for(0.05)},
        {{0.0, true, 0.0, kInf}, steps_for(0.05)}}},
  };
  const double gain = kGear * kTorqueConstantNmPerA / kWindingResistanceOhm;
  const double back_emf = kGear * kGear * kTorqueConstantNmPerA *
                          kBackEmfConstantVPerRadS / kWindingResistanceOhm;
  const double drag = kGear * kGear * kNoLoadDragNmPerRadS;
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    const std::vector<PlantMotor> motors = {Motor("arm", kGear)};
    auto plant = Make("clamp", HingeRobot(kJ), motors);
    Bind(*plant, motors);
    double v = 0.0;
    int clamped = 0;
    int free = 0;
    for (const Phase& phase : row.phases) {
      ASSERT_TRUE(plant->Step(phase.steps, std::span(&phase.drive, 1)));
      const double low = kGear * phase.drive.min_torque_nm;
      const double high = kGear * phase.drive.max_torque_nm;
      for (int step = 0; step < phase.steps; ++step) {
        const double force = gain * phase.drive.volts - back_emf * v;
        if (force <= low || force >= high) {
          ++clamped;
          const double held = force <= low ? low : high;
          v += kStepS * (held - drag * v) / (kJ + kStepS * drag);
        } else {
          ++free;
          v += kStepS * (force - drag * v) / (kJ + kStepS * (back_emf + drag));
        }
      }
    }
    ASSERT_GT(clamped, 0);
    ASSERT_GT(free, 0) << "the clamp never released; the test cannot tell a "
                          "per-Step clamp from a per-step one";
    const double expected_rps = kGear * v / (2.0 * std::numbers::pi);
    EXPECT_NEAR(plant->rotor(0).velocity_rps, expected_rps,
                1e-12 * std::fabs(expected_rps))
        << clamped << " steps clamped, " << free << " free";
  }
}

// REQ-DEV-37: a rotor reads zero at the model's reference configuration and
// counts G·(length − length0)/2π: a hinge with a nonzero `ref`, a slide whose
// gear maps metres to drum radians, and a tendon with a rest length.
TEST(MujocoPlant, RotorCountsFromTheActuatorsReferenceLength) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="base" pos="0 0 1">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <site name="anchor" pos="0 0 0"/>
    <body name="arm"><joint name="hinge" axis="0 0 1" ref="0.3"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
    <body name="carriage"><joint name="slide" type="slide" axis="1 0 0" ref="0.1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
    <body name="sled" pos="0.62 0 0">
      <joint name="rope_joint" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <site name="hook" pos="0 0 0"/>
    </body>
  </body>
</worldbody>
<tendon><spatial name="rope"><site site="anchor"/><site site="hook"/></spatial></tendon>
<actuator>
  <motor name="arm" joint="hinge"/>
  <motor name="lift" joint="slide" gear="20"/>
  <motor name="winch" tendon="rope"/>
</actuator></mujoco>)";
  const std::vector<PlantMotor> motors = {Motor("arm", 2.0), Motor("lift", 3.0),
                                          Motor("winch", 4.0)};
  auto plant = Make("frames", robot, motors);
  Bind(*plant, motors);
  for (std::size_t i = 0; i < motors.size(); ++i) {
    EXPECT_EQ(plant->rotor(i).position_rot, 0.0) << motors[i].name;
  }

  const std::vector<PlantDrive> drives(3, PlantDrive{.volts = 3.0});
  ASSERT_TRUE(plant->Step(10, drives));
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const auto qpos = [&](const char* joint) {
    return d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, joint)]];
  };
  // Lengths in mechanism radians: the hinge's angle, the slide's metres times
  // its gear, the rope's metres.
  const double hinge = qpos("hinge") - 0.3;
  const double slide = 20.0 * (qpos("slide") - 0.1);
  const double rope = d->ten_length[mj_name2id(m, mjOBJ_TENDON, "rope")] - 0.62;
  ASSERT_GT(std::fabs(hinge), 1e-3);
  ASSERT_GT(std::fabs(slide), 1e-3);
  ASSERT_GT(std::fabs(rope), 1e-4);
  EXPECT_NEAR(plant->rotor(0).position_rot,
              2.0 * hinge / (2.0 * std::numbers::pi), 1e-12);
  EXPECT_NEAR(plant->rotor(1).position_rot,
              3.0 * slide / (2.0 * std::numbers::pi), 1e-12);
  EXPECT_NEAR(plant->rotor(2).position_rot,
              4.0 * rope / (2.0 * std::numbers::pi), 1e-12);
}

// A free root's chassis heading is continuous: a root spun past ±π by the
// reaction of a motor reads a yaw that keeps going, at the rate it reports.
TEST(MujocoPlant, ChassisYawIsContinuousAcrossPi) {
  const std::string field = FieldXml("", R"(<option gravity="0 0 0"/>)");
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 1"><freejoint name="root"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
    <body name="flywheel"><joint name="spin_joint" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.02"/></body>
  </body>)",
      R"(<actuator><motor name="spin" joint="spin_joint"/></actuator>)");
  const std::vector<PlantMotor> motors = {Motor("spin")};
  auto plant = Make("yaw", robot, motors, {}, field);
  Bind(*plant, motors);
  // A constant 0.5 N·m on the flywheel turns the chassis the other way.
  const PlantDrive drive{
      .volts = 12.0, .min_torque_nm = 0.5, .max_torque_nm = 0.5};
  ASSERT_TRUE(plant->chassis().has_value());
  double yaw = plant->chassis().value_or(hardware::sim::PlantChassis{}).yaw_rad;
  const int total_steps =
      std::max(1, static_cast<int>(std::llround(0.80 / kStepS)));
  for (int step = 1; step <= total_steps; ++step) {
    ASSERT_TRUE(plant->Step(1, std::span(&drive, 1)));
    ASSERT_TRUE(plant->chassis().has_value());
    const hardware::sim::PlantChassis chassis =
        plant->chassis().value_or(hardware::sim::PlantChassis{});
    EXPECT_NEAR(chassis.yaw_rad - yaw, kStepS * chassis.omega_radps, 1e-9)
        << "step " << step;
    yaw = chassis.yaw_rad;
  }
  EXPECT_LT(yaw, -3.0 * std::numbers::pi);
  const mjtNum* q = At(plant->data()->xquat, 4,
                       mj_name2id(plant->model(), mjOBJ_BODY, "chassis"));
  const double raw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
  EXPECT_NEAR(std::remainder(yaw - raw, 2.0 * std::numbers::pi), 0.0, 1e-9);
}

// REQ-DEV-37: the chassis velocity is the root's, in the field frame
// (sim_plant.h's PlantChassis): a free root heading 30 degrees off the field
// x axis and turning, set moving at a known field velocity, reports that
// velocity, not its robot-frame components and not x and y swapped, and its
// pose advances by it every step. Zero gravity and no contact leave no force
// on the root, whose centre of mass is its origin and whose inertia is
// symmetric about z, so the velocity stays as set to rounding (1e-9) and
// semi-implicit Euler advances x by h·vx exactly; a swap or the robot frame
// puts a component 0.6 m/s or more off.
TEST(MujocoPlant, ChassisVelocityIsTheRootsInTheFieldFrame) {
  const std::string field = FieldXml("", R"(<option gravity="0 0 0"/>)");
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 1"><freejoint name="root"/>
    <inertial pos="0 0 0" mass="20" diaginertia="1 1 2"/>
  </body>)");
  constexpr double kVx = 1.2;     // field frame, m/s
  constexpr double kVy = 0.5;     // field frame, m/s
  constexpr double kOmega = 0.8;  // rad/s about field z
  // Sets the root's velocity once, after the first step: a free joint's
  // linear velocity is in the world frame, its angular one in the body's,
  // whose z is the world's while the root stays level.
  int dof = 0;
  CallbackRule launch;
  launch.on_attach = [&dof](const mjModel& model, mjData&) {
    dof = model.jnt_dofadr[model.body_jntadr[mj_name2id(&model, mjOBJ_BODY,
                                                        "chassis")]];
  };
  launch.on_after_step = [&dof](mjModel&, mjData& data, uint64_t step,
                                const MatchInput&) {
    if (step != 1) return true;
    mjtNum* v = data.qvel + dof;
    v[0] = kVx;
    v[1] = kVy;
    v[2] = v[3] = v[4] = 0.0;
    v[5] = kOmega;
    return true;
  };
  PlantModel pose;
  pose.start_x_m = 1.0;
  pose.start_y_m = -0.5;
  pose.start_yaw_rad = std::numbers::pi / 6.0;
  auto plant = Make("velocity", robot, {}, pose, field);
  plant->AddRules(launch);
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_TRUE(plant->chassis().has_value());
  hardware::sim::PlantChassis last =
      plant->chassis().value_or(hardware::sim::PlantChassis{});
  const hardware::sim::PlantChassis first = last;
  EXPECT_NEAR(first.yaw_rad, std::numbers::pi / 6.0, 1e-9);
  constexpr int kSteps = 100;
  for (int step = 2; step <= kSteps + 1; ++step) {
    SCOPED_TRACE("step " + std::to_string(step));
    ASSERT_TRUE(plant->Step(1, {}));
    const hardware::sim::PlantChassis now =
        plant->chassis().value_or(hardware::sim::PlantChassis{});
    ASSERT_NEAR(now.vx_mps, kVx, 1e-9);
    ASSERT_NEAR(now.vy_mps, kVy, 1e-9);
    ASSERT_NEAR(now.omega_radps, kOmega, 1e-9);
    ASSERT_NEAR((now.x_m - last.x_m) / kStepS, now.vx_mps, 1e-9);
    ASSERT_NEAR((now.y_m - last.y_m) / kStepS, now.vy_mps, 1e-9);
    last = now;
  }
  // Over 0.5 s at that velocity, from the start pose: the heading turned
  // 0.4 rad, past 45 degrees, and the root went where it was sent.
  EXPECT_NEAR(last.x_m - first.x_m, kVx * kSteps * kStepS, 1e-9);
  EXPECT_NEAR(last.y_m - first.y_m, kVy * kSteps * kStepS, 1e-9);
  EXPECT_NEAR(last.yaw_rad - first.yaw_rad, kOmega * kSteps * kStepS, 1e-9);
}

// A root without a free joint is welded at the start pose and reports no
// chassis (the backend keeps its analytic one).
TEST(MujocoPlant, WeldedRootHasNoChassis) {
  const std::vector<PlantMotor> motors = {Motor("arm")};
  PlantModel pose;
  pose.start_x_m = 2.0;
  pose.start_y_m = 1.0;
  auto plant = Make("welded", HingeRobot(0.01), motors, pose);
  Bind(*plant, motors);
  const std::vector<PlantDrive> drives(1);
  ASSERT_TRUE(plant->Step(40, drives));
  EXPECT_FALSE(plant->chassis().has_value());
  const mjtNum* base = At(plant->data()->xpos, 3,
                          mj_name2id(plant->model(), mjOBJ_BODY, "base"));
  EXPECT_NEAR(base[0], 2.0, 1e-12);
  EXPECT_NEAR(base[1], 1.0, 1e-12);
  EXPECT_NEAR(base[2], 0.5, 1e-12);
}

// An unstable step fails the plant for good, naming the warning and the
// joint, with the world left as it was (MuJoCo's autoreset is off) and
// nothing written to MUJOCO_LOG.TXT.
TEST(MujocoPlant, InstabilityFailsForGoodWithoutReset) {
  std::filesystem::remove("MUJOCO_LOG.TXT");
  const std::vector<PlantMotor> motors = {Motor("arm")};
  auto plant = Make("unstable", HingeRobot(1e-3), motors);
  Bind(*plant, motors);
  // 1e9 V is below MuJoCo's 1e10 bad-control bound; its acceleration is not.
  const PlantDrive drive{.volts = 1e9};
  EXPECT_FALSE(plant->Step(3, std::span(&drive, 1)));
  EXPECT_NE(plant->failure().find("BADQACC"), std::string_view::npos)
      << plant->failure();
  EXPECT_NE(plant->failure().find("arm_joint"), std::string_view::npos)
      << plant->failure();
  const mjData* d = plant->data();
  EXPECT_EQ(d->time, kStepS) << "stepped past the failure, or reset";
  EXPECT_NE(d->qvel[0], 0.0) << "the world was reset";
  EXPECT_FALSE(plant->Step(1, std::span(&drive, 1)));
  EXPECT_EQ(d->time, kStepS);
  EXPECT_FALSE(std::filesystem::exists("MUJOCO_LOG.TXT"));
}

// A rangefinder input is closed while it sees a surface nearer than its
// cutoff (−1, no surface, is open); a touch input while its zone has contact
// force.
TEST(MujocoPlant, WorldInputsFollowTheirSensors) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="probe">
      <joint name="drop" type="slide" axis="0 0 1" range="-0.46 0"/>
      <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
      <geom name="probe_ball" type="sphere" size="0.06" contype="4" conaffinity="21"/>
      <site name="down" zaxis="0 0 -1"/>
      <site name="up" zaxis="0 0 1"/>
      <site name="zone" type="sphere" size="0.08"/>
    </body>
  </body>
</worldbody>
<sensor>
  <rangefinder name="beam" site="down" cutoff="0.1"/>
  <rangefinder name="sky" site="up" cutoff="0.1"/>
  <touch name="bumper" site="zone"/>
</sensor></mujoco>)";
  auto plant = Make("inputs", robot, {});
  const std::vector<PlantInput> inputs = {{"intake_beam", "beam"},
                                          {"bumper", "bumper"},
                                          {"sky", "sky"},
                                          {"range", "beam", /*ranging=*/true}};
  Bind(*plant, {}, inputs);
  // Beyond the cutoff, no surface, and a sensor that measures none.
  EXPECT_FALSE(plant->input_distance_m(3).has_value());
  EXPECT_FALSE(plant->input_distance_m(2).has_value());
  EXPECT_FALSE(plant->input_distance_m(1).has_value());
  // 0.5 m above the carpet, in the air.
  EXPECT_FALSE(plant->input_closed(0));
  EXPECT_FALSE(plant->input_closed(1));
  EXPECT_FALSE(plant->input_closed(2));
  // Fallen onto the carpet: 0.06 m to it, resting on it.
  ASSERT_TRUE(plant->Step(200, {}));
  EXPECT_TRUE(plant->input_closed(0));
  EXPECT_TRUE(plant->input_closed(1));
  EXPECT_FALSE(plant->input_closed(2));
  const std::optional<double> resting_m = plant->input_distance_m(3);
  ASSERT_TRUE(resting_m.has_value());
  constexpr double kSinkageM = 0.005;
  EXPECT_NEAR(*resting_m, 0.06, kSinkageM);
  EXPECT_FALSE(plant->input_distance_m(2).has_value());
}

// REQ-DEV-37: a CANrange needs a sensor that measures distance.
TEST(MujocoPlant, RefusesARangingInputOnATouchSensor) {
  const std::string robot = R"(<mujoco><worldbody>
  <body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <site name="zone" type="sphere" size="0.08"/>
  </body>
</worldbody>
<sensor><touch name="bumper" site="zone"/></sensor></mujoco>)";
  auto plant = Make("ranging_touch", robot, {});
  const std::vector<PlantInput> inputs = {
      {"coral_back", "bumper", /*ranging=*/true}};
  hardware::ConfigError error;
  EXPECT_FALSE(plant->Bind({}, inputs, {}, error));
  EXPECT_EQ(error.device_name, "coral_back");
  EXPECT_NE(error.message.find("not a rangefinder"), std::string::npos)
      << error.message;
}

// A rotor above Gateway::kMaxRotorRps counts one excursion, however long it
// stays there, and does not fail the plant (Q9).
TEST(MujocoPlant, OverspeedCountsExcursionsAndIsNotFatal) {
  const std::vector<PlantMotor> motors = {Motor("arm")};
  auto plant = Make("overspeed", HingeRobot(1e-3), motors);
  Bind(*plant, motors);
  const PlantDrive drive{.volts = 12.0};  // no back EMF: it keeps speeding up
  constexpr double kOverspeedDurationS = 0.4;
  const int steps =
      std::max(1, static_cast<int>(std::ceil(kOverspeedDurationS / kStepS)));
  for (int step = 0; step < steps; ++step) {
    ASSERT_TRUE(plant->Step(1, std::span(&drive, 1)));
  }
  ASSERT_GT(plant->rotor(0).velocity_rps, 300.0);
  EXPECT_EQ(plant->overspeed_excursions(), 1u);
}

// Step runs inside the gateway's tick: it allocates nothing.
TEST(MujocoPlant, StepDoesNotAllocate) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 0.2"><freejoint/>
    <geom type="box" size="0.3 0.3 0.05" contype="4" conaffinity="21" mass="20"/>
    <body name="arm"><joint name="arm_joint" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0.1 0.3 0 0.1" size="0.02" contype="0" conaffinity="0" mass="1"/></body>
  </body>
</worldbody>
<actuator><motor name="arm" joint="arm_joint"/></actuator></mujoco>)";
  const std::vector<PlantMotor> motors = {Motor("arm", 5.0)};
  auto plant = Make("allocation", robot, motors);
  Bind(*plant, motors);
  const PlantDrive drive{.volts = 4.0, .back_emf = true};
  ASSERT_TRUE(plant->Step(2, std::span(&drive, 1)));
  testing::AllocationProbe probe;
  probe.start();
  for (int tick = 0; tick < 20; ++tick) {
    plant->Step(2, std::span(&drive, 1));
  }
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_TRUE(plant->failure().empty()) << plant->failure();
}

// A world rule that logs each AfterStep and, at step `fail_at` (0: never),
// returns false or, with `throws`, throws.
struct RuleCall {
  int rule{};
  uint64_t step{};
  MatchInput::Mode mode{};
  uint64_t schedule_us{};
  bool operator==(const RuleCall&) const = default;
};

class LoggingRule final : public WorldRules {
 public:
  LoggingRule(int id, std::vector<RuleCall>& log, uint64_t fail_at = 0,
              bool throws = false)
      : id_(id), log_(log), fail_at_(fail_at), throws_(throws) {}
  void Attach(const mjModel& /*model*/, mjData& /*data*/) override {
    ++attached;
  }
  bool AfterStep(mjModel& /*model*/, mjData& /*data*/, uint64_t step,
                 const MatchInput& input) override {
    log_.push_back({id_, step, input.mode, input.schedule_us});
    if (step == fail_at_ && throws_) {
      throw std::runtime_error("the hub ran dry");
    }
    return step != fail_at_;
  }
  std::string_view failure() const override { return "the hub ran dry"; }
  int attached{0};

 private:
  int id_;
  std::vector<RuleCall>& log_;
  uint64_t fail_at_;
  bool throws_;
};

// The rules seam: rules attach once when added (a rule added twice is
// refused) and run after every MuJoCo step, in the order added, numbered
// from 1, with the match input last set.
TEST(MujocoPlant, RulesRunInOrderAfterEveryStepWithTheMatchInput) {
  const std::vector<PlantMotor> motors = {Motor("arm")};
  auto plant = Make("rules", HingeRobot(0.01), motors);
  std::vector<RuleCall> log;
  LoggingRule first(0, log);
  LoggingRule second(1, log);
  plant->AddRules(first);
  plant->AddRules(second);
  EXPECT_THROW(plant->AddRules(first), std::invalid_argument);
  EXPECT_EQ(first.attached, 1);
  EXPECT_EQ(second.attached, 1);

  using Mode = MatchInput::Mode;
  plant->SetMatchInput({.mode = Mode::kTeleop, .schedule_us = 7000});
  ASSERT_TRUE(plant->Step(2, {}));
  plant->SetMatchInput({.mode = Mode::kAutonomous, .schedule_us = 12000});
  ASSERT_TRUE(plant->Step(1, {}));
  EXPECT_EQ(log, (std::vector<RuleCall>{{0, 1, Mode::kTeleop, 7000},
                                        {1, 1, Mode::kTeleop, 7000},
                                        {0, 2, Mode::kTeleop, 7000},
                                        {1, 2, Mode::kTeleop, 7000},
                                        {0, 3, Mode::kAutonomous, 12000},
                                        {1, 3, Mode::kAutonomous, 12000}}));
  LoggingRule late(2, log);
  EXPECT_THROW(plant->AddRules(late), std::logic_error);
}

// The rules seam fails closed: a rule that returns false, or throws, fails
// the plant for good with its text; no rule runs after it, in that step or
// in a later Step.
TEST(MujocoPlant, AFailingRuleFailsThePlantForGood) {
  for (const bool throws : {false, true}) {
    SCOPED_TRACE(throws ? "throws" : "returns false");
    const std::vector<PlantMotor> motors = {Motor("arm")};
    auto plant = Make("failing_rule", HingeRobot(0.01), motors);
    std::vector<RuleCall> log;
    LoggingRule failing(0, log, 2, throws);
    LoggingRule after(1, log);
    plant->AddRules(failing);
    plant->AddRules(after);
    EXPECT_FALSE(plant->Step(3, {}));
    EXPECT_NE(plant->failure().find("the hub ran dry"), std::string_view::npos)
        << plant->failure();
    const std::vector<RuleCall> expected = {{0, 1}, {1, 1}, {0, 2}};
    EXPECT_EQ(log, expected);
    EXPECT_FALSE(plant->Step(1, {}));
    EXPECT_EQ(log, expected);
    EXPECT_EQ(plant->data()->time, 2 * kStepS);
  }
}

// A rule whose Attach leaves the world unstable is refused by AddRules,
// naming the warning and the joint, not blamed on the first Step; the plant
// is failed and takes no further rule.
TEST(MujocoPlant, AnUnstableAttachIsRefusedWhenAdded) {
  CallbackRule bad;
  bad.on_attach = [](const mjModel&, mjData& data) {
    data.qpos[0] = std::numeric_limits<double>::quiet_NaN();
  };
  const std::vector<PlantMotor> motors = {Motor("arm")};
  auto plant = Make("bad_attach", HingeRobot(0.01), motors);
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { plant->AddRules(bad); }, {"Attach", "BADQPOS", "arm_joint"}));
  EXPECT_FALSE(plant->failure().empty());
  EXPECT_FALSE(plant->Step(1, {}));
  std::vector<RuleCall> log;
  LoggingRule later(0, log);
  EXPECT_THROW(plant->AddRules(later), std::logic_error);
}

// Bind refuses, with the device and the reason in its ConfigError, a pushed
// config that changes a bound motor's gear or drops its motor, and a world
// input whose sensor is missing or cannot be read as a switch.
TEST(MujocoPlant, BindRefusesWhatTheCompiledModelCannotServe) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="arm"><joint name="arm_joint" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <site name="eye"/></body>
  </body>
</worldbody>
<actuator><motor name="arm" joint="arm_joint"/></actuator>
<sensor>
  <rangefinder name="no_cutoff" site="eye"/>
  <jointpos name="angle" joint="arm_joint"/>
</sensor></mujoco>)";
  const std::vector<PlantMotor> compiled = {Motor("arm", 5.0)};
  auto plant = Make("bind_refused", robot, compiled);
  struct Case {
    const char* what;
    std::vector<PlantMotor> motors;
    std::vector<PlantInput> inputs;
    const char* device;
  };
  const std::vector<Case> cases = {
      {"changed gear", {Motor("arm", 4.0)}, {}, "arm"},
      {"motor dropped", {Motor("other", 5.0)}, {}, "arm"},
      {"missing sensor", compiled, {{"intake_beam", "nowhere"}}, "intake_beam"},
      {"rangefinder without cutoff", compiled, {{"beam", "no_cutoff"}}, "beam"},
      {"unsupported sensor type", compiled, {{"limit", "angle"}}, "limit"},
  };
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    std::unique_ptr<bool[]> flags(new bool[row.motors.size() + 1]());
    ConfigError error;
    EXPECT_FALSE(plant->Bind(row.motors, row.inputs,
                             std::span<bool>(flags.get(), row.motors.size()),
                             error));
    EXPECT_EQ(error.device_name, row.device);
    EXPECT_FALSE(error.operation.empty());
    EXPECT_FALSE(error.message.empty());
  }
}

// REQ-DEV-37: the binding reports each bound actuator's inertia in its own
// coordinate, 1/(moment·M⁻¹·moment) with armature, and J_rotor = J_act/G²,
// light below h·b_em/2: a hinge of 0.002 kg·m² plus 0.001 armature at G 5,
// a 0.5 kg slide geared 20 to drum radians at G 10, which is light, and a
// tendon across its sled's travel, with no moment at the reference pose,
// whose inertia is unknown (not zero, and not light).
TEST(MujocoPlant, BindingReportsReflectedInertia) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="base" pos="0 0 1">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <site name="anchor" pos="0 0.5 0"/>
    <body name="sled"><joint name="sled_slide" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.001 0.001 0.001"/>
      <site name="hook"/></body>
    <body name="arm"><joint name="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.002"/></body>
    <body name="carriage"><joint name="slide" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="0.5" diaginertia="0.001 0.001 0.001"/></body>
  </body>
</worldbody>
<actuator>
  <motor name="arm" joint="hinge" armature="0.001"/>
  <motor name="lift" joint="slide" gear="20"/>
  <motor name="winch" tendon="rope"/>
</actuator>
<tendon><spatial name="rope"><site site="anchor"/><site site="hook"/></spatial></tendon>
</mujoco>)";
  const std::vector<PlantMotor> motors = {
      Motor("arm", 5.0), Motor("lift", 10.0), Motor("winch", 2.0)};
  auto plant = Make("inertia", robot, motors);
  Bind(*plant, motors);
  const std::span<const MujocoPlant::Binding> bindings = plant->bindings();
  ASSERT_EQ(bindings.size(), 3u);
  struct Expected {
    double inertia;
    double rotor;
    bool light;
  };
  // h·b_em/2 = 0.005·k_t·k_e/R/2 = 2.8e-5 kg·m².
  constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
  const Expected expected[] = {{0.003, 0.003 / 25.0, false},
                               {0.5 / 400.0, 0.5 / 400.0 / 100.0, true},
                               {kUnknown, kUnknown, false}};
  for (std::size_t i = 0; i < bindings.size(); ++i) {
    SCOPED_TRACE(motors[bindings[i].motor].name);
    ASSERT_EQ(bindings[i].motor, i);
    EXPECT_EQ(bindings[i].light, expected[i].light);
    if (std::isnan(expected[i].inertia)) {
      EXPECT_TRUE(std::isnan(bindings[i].inertia_kg_m2))
          << bindings[i].inertia_kg_m2;
      EXPECT_TRUE(std::isnan(bindings[i].rotor_inertia_kg_m2))
          << bindings[i].rotor_inertia_kg_m2;
      continue;
    }
    EXPECT_NEAR(bindings[i].inertia_kg_m2, expected[i].inertia,
                1e-12 * expected[i].inertia);
    EXPECT_NEAR(bindings[i].rotor_inertia_kg_m2, expected[i].rotor,
                1e-12 * expected[i].rotor);
  }
}

// A bad position names the joint that holds it: MuJoCo reports a qpos
// address, which a free joint ahead of it (7 positions, 6 dofs) sets apart
// from a dof index. Caught both fail-closed at MakePlant startup and on Step.
TEST(MujocoPlant, BadPositionNamesItsJoint) {
  const std::string bad_startup_robot =
      R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 1"><freejoint/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="arm"><joint name="first_hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
    <body name="carriage"><joint name="bad_slide" type="slide" axis="1 0 0" ref="2e10"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
  </body>
</worldbody></mujoco>)";
  try {
    (void)Make("bad_position_startup", bad_startup_robot, {});
    FAIL() << "MakePlant should fail closed on startup BADQPOS";
  } catch (const std::invalid_argument& err) {
    const std::string msg = err.what();
    EXPECT_NE(msg.find("BADQPOS"), std::string::npos) << msg;
    EXPECT_NE(msg.find("bad_slide"), std::string::npos) << msg;
  }

  const std::string runtime_robot =
      R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 1"><freejoint/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="arm"><joint name="first_hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
    <body name="carriage"><joint name="bad_slide" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
  </body>
</worldbody></mujoco>)";
  auto plant = Make("bad_position_runtime", runtime_robot, {});
  Bind(*plant, {});
  const int jnt = mj_name2id(plant->model(), mjOBJ_JOINT, "bad_slide");
  ASSERT_GE(jnt, 0);
  const_cast<mjData*>(plant->data())->qpos[plant->model()->jnt_qposadr[jnt]] =
      2e10;
  EXPECT_FALSE(plant->Step(1, {}));
  EXPECT_NE(plant->failure().find("BADQPOS"), std::string_view::npos)
      << plant->failure();
  EXPECT_NE(plant->failure().find("bad_slide"), std::string_view::npos)
      << plant->failure();
}

// REQ-DEV-37: Bind refuses non-finite/non-positive resistance, negative or
// non-finite k_t/k_e, duplicate motor names, and a failed plant.
TEST(MujocoPlant, BindRefusesInvalidWindingConstantsDuplicatesAndFailedPlant) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const std::vector<PlantMotor> compiled = {Motor("arm", 5.0)};
  auto plant = Make("bind_winding", HingeRobot(0.01), compiled);
  const std::vector<std::vector<PlantMotor>> cases = {
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  0.0, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  -0.1, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  kNaN, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  kInf, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, -0.01, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kNaN, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kInf, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, -0.01,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kNaN,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {PlantMotor{"arm", 5.0, kTorqueConstantNmPerA, kInf,
                  kWindingResistanceOhm, kNoLoadDragNmPerRadS}},
      {Motor("arm", 5.0), Motor("arm", 5.0)},
  };
  for (const auto& motors : cases) {
    std::unique_ptr<bool[]> flags(new bool[motors.size() + 1]());
    ConfigError error;
    EXPECT_FALSE(plant->Bind(
        motors, {}, std::span<bool>(flags.get(), motors.size()), error));
    EXPECT_EQ(error.device_name, "arm");
    EXPECT_FALSE(error.message.empty());
  }
  // Fail the plant, then verify Bind refuses it.
  EXPECT_FALSE(plant->Step(-1, {}));
  bool owned = false;
  ConfigError error;
  EXPECT_FALSE(plant->Bind(compiled, {}, std::span(&owned, 1), error));
  EXPECT_FALSE(error.message.empty());
}

// REQ-DEV-37: Step refuses non-finite voltages, NaN torque limits, inverted
// torque bounds, and degenerate infinite bounds without mutating ctrl, even
// when steps == 0.
TEST(MujocoPlant, StepRefusesNonFiniteAndInvertedDrivesWithoutMutatingState) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  struct Case {
    const char* what;
    int steps;
    PlantDrive drive;
  };
  const std::vector<Case> cases = {
      {"NaN volts (0 steps)", 0, {.volts = kNaN}},
      {"NaN volts (1 step)", 1, {.volts = kNaN}},
      {"+Inf volts", 1, {.volts = kInf}},
      {"-Inf volts", 1, {.volts = -kInf}},
      {"NaN min torque", 1, {.volts = 1.0, .min_torque_nm = kNaN}},
      {"NaN max torque", 1, {.volts = 1.0, .max_torque_nm = kNaN}},
      {"inverted bounds",
       1,
       {.volts = 1.0, .min_torque_nm = 2.0, .max_torque_nm = -2.0}},
      {"min +Inf", 1, {.volts = 1.0, .min_torque_nm = kInf}},
      {"max -Inf", 1, {.volts = 1.0, .max_torque_nm = -kInf}},
  };
  const std::vector<PlantMotor> motors = {Motor("arm")};
  const PlantDrive valid{.volts = 3.0};
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    auto plant = Make("bad_drive", HingeRobot(0.01), motors);
    Bind(*plant, motors);
    ASSERT_TRUE(plant->Step(1, std::span(&valid, 1)));
    const double prev_ctrl = plant->data()->ctrl[0];
    ASSERT_GT(prev_ctrl, 0.0);
    EXPECT_FALSE(plant->Step(row.steps, std::span(&row.drive, 1)));
    EXPECT_FALSE(plant->failure().empty());
    EXPECT_EQ(plant->data()->ctrl[0], prev_ctrl);
    EXPECT_FALSE(plant->Step(1, std::span(&valid, 1)));
  }
}

// REQ-DEV-37: a WorldRules::AfterStep that writes NaN or Inf into qpos or qvel
// fails that Step immediately rather than leaking non-finite rotor state.
TEST(MujocoPlant, RuleWritingNonFiniteStateFailsThatStep) {
  const std::vector<PlantMotor> motors = {Motor("arm")};
  const PlantDrive drive{.volts = 0.0};
  for (const bool corrupt_vel : {false, true}) {
    SCOPED_TRACE(corrupt_vel ? "qvel" : "qpos");
    auto plant = Make("corrupt_rule", HingeRobot(0.01), motors);
    Bind(*plant, motors);
    CallbackRule rule;
    rule.on_after_step = [corrupt_vel](mjModel&, mjData& data, uint64_t,
                                       const MatchInput&) {
      if (corrupt_vel) {
        data.qvel[0] = std::numeric_limits<double>::infinity();
      } else {
        data.qpos[0] = std::numeric_limits<double>::quiet_NaN();
      }
      return true;
    };
    plant->AddRules(rule);
    EXPECT_FALSE(plant->Step(1, std::span(&drive, 1)));
    EXPECT_NE(plant->failure().find(corrupt_vel ? "BADQVEL" : "BADQPOS"),
              std::string_view::npos)
        << plant->failure();
    EXPECT_NE(plant->failure().find("arm_joint"), std::string_view::npos)
        << plant->failure();
  }
}

// REQ-DEV-37: reentrant calls into MujocoPlant from WorldRules hooks fail
// closed without corrupting rule iteration or state.
TEST(MujocoPlant, ReentrantRuleHookFailsClosed) {
  class ReentrantRule final : public WorldRules {
   public:
    enum class Kind { kStep, kMatchInput, kAddInObserve };
    ReentrantRule(MujocoPlant& plant, Kind kind, WorldRules& extra)
        : plant_(plant), kind_(kind), extra_(extra) {}
    void Attach(const mjModel& /*model*/, mjData& /*data*/) override {}
    bool ObserveMatch(const MatchInput& /*input*/) override {
      if (kind_ == Kind::kAddInObserve) plant_.AddRules(extra_);
      return true;
    }
    bool AfterStep(mjModel& /*model*/, mjData& /*data*/, uint64_t /*step*/,
                   const MatchInput& input) override {
      if (kind_ == Kind::kStep) {
        const PlantDrive drive{};
        EXPECT_FALSE(plant_.Step(1, std::span(&drive, 1)));
      } else if (kind_ == Kind::kMatchInput) {
        plant_.SetMatchInput(input);
      }
      return true;
    }
    std::string_view failure() const override { return {}; }

   private:
    MujocoPlant& plant_;
    Kind kind_;
    WorldRules& extra_;
  };
  const std::vector<PlantMotor> motors = {Motor("arm")};
  const PlantDrive drive{};
  for (const auto kind :
       {ReentrantRule::Kind::kStep, ReentrantRule::Kind::kMatchInput,
        ReentrantRule::Kind::kAddInObserve}) {
    auto plant = Make("reentrant", HingeRobot(0.01), motors);
    Bind(*plant, motors);
    CallbackRule extra;
    ReentrantRule rule(*plant, kind, extra);
    plant->AddRules(rule);
    if (kind == ReentrantRule::Kind::kAddInObserve) plant->SetMatchInput({});
    EXPECT_FALSE(plant->Step(1, std::span(&drive, 1)));
    EXPECT_NE(plant->failure().find("reentrant"), std::string_view::npos)
        << plant->failure();
  }
}

// REQ-DEV-37: non-finite sensor data (NaN or +Inf) never falsely closes a
// touch input.
TEST(MujocoPlant, TouchInputIgnoresNonFiniteSensorData) {
  const std::string robot = RobotXml(
      R"(<body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <site name="zone" type="sphere" size="0.08"/></body>)",
      R"(<sensor><touch name="bumper" site="zone"/></sensor>)");
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    auto plant = Make("touch_nonfinite", robot, {});
    const std::vector<PlantInput> inputs = {{"bumper", "bumper"}};
    Bind(*plant, {}, inputs);
    CallbackRule rule;
    rule.on_after_step = [bad](mjModel&, mjData& data, uint64_t,
                               const MatchInput&) {
      data.sensordata[0] = bad;
      return true;
    };
    plant->AddRules(rule);
    ASSERT_TRUE(plant->Step(1, {}));
    EXPECT_FALSE(plant->input_closed(0));
  }
}

// REQ-DEV-37: skipping duplicate mj_kinematics/mj_comPos/mj_comVel in Refresh()
// when rules are active and leave qpos/qvel untouched matches a rule-free plant
// bit-for-bit, still refreshes immediately whenever a rule mutates qpos or qvel
// on the final substep, and allocates zero bytes in Step().
TEST(MujocoPlant,
     FinalSubstepKinematicsReuseMatchesBitForBitAndRefreshesWrites) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 0.2"><freejoint name="root" align="false"/>
    <geom type="box" size="0.3 0.3 0.05" contype="4" conaffinity="21" mass="20"/>
    <body name="arm"><joint name="arm_joint" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0.1 0.3 0 0.1" size="0.02" contype="0" conaffinity="0" mass="1"/></body>
  </body>
</worldbody>
<actuator><motor name="arm" joint="arm_joint"/></actuator></mujoco>)";
  const std::vector<PlantMotor> motors = {Motor("arm", 5.0)};

  // 1. Bit-for-bit identity between rule-free plant and plant with a no-op
  // rule over multi-substep Step() calls.
  auto baseline = Make("kin_base", robot, motors);
  auto with_rule = Make("kin_rule", robot, motors);
  Bind(*baseline, motors);
  Bind(*with_rule, motors);
  CallbackRule noop_rule;
  with_rule->AddRules(noop_rule);

  for (int tick = 0; tick < 20; ++tick) {
    const PlantDrive drive{.volts = 4.0 * std::sin(tick * 0.2),
                           .back_emf = true};
    ASSERT_TRUE(baseline->Step(2, std::span(&drive, 1)));
    ASSERT_TRUE(with_rule->Step(2, std::span(&drive, 1)));
    EXPECT_DOUBLE_EQ(with_rule->rotor(0).position_rot,
                     baseline->rotor(0).position_rot);
    EXPECT_DOUBLE_EQ(with_rule->rotor(0).velocity_rps,
                     baseline->rotor(0).velocity_rps);
    ASSERT_TRUE(baseline->chassis().has_value());
    ASSERT_TRUE(with_rule->chassis().has_value());
    const auto cb = *baseline->chassis();
    const auto cr = *with_rule->chassis();
    EXPECT_DOUBLE_EQ(cr.x_m, cb.x_m);
    EXPECT_DOUBLE_EQ(cr.y_m, cb.y_m);
    EXPECT_DOUBLE_EQ(cr.z_m, cb.z_m);
    EXPECT_DOUBLE_EQ(cr.yaw_rad, cb.yaw_rad);
    EXPECT_DOUBLE_EQ(cr.vx_mps, cb.vx_mps);
    EXPECT_DOUBLE_EQ(cr.vy_mps, cb.vy_mps);
    EXPECT_DOUBLE_EQ(cr.vz_mps, cb.vz_mps);
    EXPECT_DOUBLE_EQ(cr.omega_radps, cb.omega_radps);
    const mjModel* m = baseline->model();
    EXPECT_EQ(
        std::memcmp(with_rule->data()->xpos, baseline->data()->xpos,
                    static_cast<std::size_t>(m->nbody) * 3 * sizeof(mjtNum)),
        0);
    EXPECT_EQ(
        std::memcmp(with_rule->data()->cvel, baseline->data()->cvel,
                    static_cast<std::size_t>(m->nbody) * 6 * sizeof(mjtNum)),
        0);
  }

  // Zero heap allocation in Step() with an active rule.
  if (testing::AllocationProbe::Unsupported().empty()) {
    const PlantDrive drive{.volts = 2.0, .back_emf = true};
    testing::AllocationProbe probe;
    probe.start();
    for (int tick = 0; tick < 10; ++tick) {
      ASSERT_TRUE(with_rule->Step(2, std::span(&drive, 1)));
    }
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  // 2. When a rule mutates qpos or qvel on the final substep, Refresh()
  // recomputes kinematics so xpos/chassis immediately reflect the mutation.
  auto mutated = Make("kin_mutated", robot, motors);
  Bind(*mutated, motors);
  int root_qpos = 0;
  int root_dof = 0;
  CallbackRule mutator;
  mutator.on_attach = [&](const mjModel& m, mjData&) {
    const int jnt = m.body_jntadr[mutated->robot_root_body()];
    root_qpos = m.jnt_qposadr[jnt];
    root_dof = m.jnt_dofadr[jnt];
  };
  mutator.on_after_step = [&](mjModel&, mjData& d, uint64_t step,
                              const MatchInput&) {
    if (step == 2) {
      d.qpos[root_qpos] = 3.25;
    } else if (step == 4) {
      d.qvel[root_dof] = 1.75;
    }
    return true;
  };
  mutated->AddRules(mutator);
  const PlantDrive zero_drive{};
  ASSERT_TRUE(mutated->Step(2, std::span(&zero_drive, 1)));
  ASSERT_TRUE(mutated->chassis().has_value());
  EXPECT_DOUBLE_EQ(mutated->chassis()->x_m, 3.25);
  EXPECT_DOUBLE_EQ(At(mutated->data()->xpos, 3, mutated->robot_root_body())[0],
                   3.25);
  ASSERT_TRUE(mutated->Step(2, std::span(&zero_drive, 1)));
  EXPECT_NEAR(mutated->chassis()->vx_mps, 1.75, 1e-12);
}

TEST(MujocoPlant, ResetIsDeterministicRecoversFailureAndKeepsModelImmutable) {
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5">
           <freejoint name="root" align="false"/>
           <inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>
           <geom name="body_box" type="box" size="0.2 0.2 0.1"
                 contype="4" conaffinity="21"/>
           <body name="wheel" pos="0 0 0">
             <joint name="wheel_jnt" type="hinge" axis="0 0 1" armature="0.01"/>
             <inertial pos="0 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
           </body>
         </body>)",
      R"(<actuator><motor name="drive" joint="wheel_jnt"/></actuator>)",
      R"(<default><geom contype="4" conaffinity="21"/></default>)");
  const std::string field = FieldXml(
      R"(<body name="ball" pos="0.6 0 0.2">
           <freejoint name="ball_jnt"/>
           <geom name="ball_geom" type="sphere" size="0.075" mass="0.215"
                 contype="2" conaffinity="15"/>
         </body>)");
  const std::vector<PlantMotor> motors = {Motor("drive", 4.0)};
  auto plant =
      Make("reset_immut", robot, motors,
           PlantModel{.start_x_m = 1.0, .start_y_m = 2.0, .start_yaw_rad = 0.4},
           field);
  Bind(*plant, motors);

  const mjModel* m = plant->model();
  const int ball_geom = mj_name2id(m, mjOBJ_GEOM, "ball_geom");
  ASSERT_GE(ball_geom, 0);

  // Snapshot the entire mjModel before stepping.
  const std::vector<std::byte> model_bytes = ModelBytes(m);

  class OverrideRule final : public WorldRules {
   public:
    explicit OverrideRule(int geom) : geom_(geom) {}
    void Attach(const mjModel&, mjData&) override { resets_ = 0; }
    bool AfterStep(mjModel& m, mjData& d, uint64_t step,
                   const MatchInput&) override {
      if (step == 3) SetGeomContactOverride(m, d, geom_, 0, 0);
      return true;
    }
    void Reset(const mjModel&, mjData&, uint64_t seed) override {
      last_seed_ = seed;
      ++resets_;
    }
    std::string_view failure() const override { return {}; }
    int geom_;
    int resets_{0};
    uint64_t last_seed_{0};
  };
  OverrideRule rule(ball_geom);
  plant->AddRules(rule);

  const PlantDrive drive{.volts = 6.0, .back_emf = true, .max_torque_nm = 2.0};
  auto run_episode = [&]() {
    std::vector<double> traj;
    for (int i = 0; i < 20; ++i) {
      EXPECT_TRUE(plant->Step(2, std::span(&drive, 1)));
      traj.push_back(plant->rotor(0).position_rot);
      traj.push_back(plant->rotor(0).velocity_rps);
      traj.push_back(plant->chassis()->x_m);
      traj.push_back(plant->chassis()->yaw_rad);
    }
    return traj;
  };

  const std::vector<double> ep1 = run_episode();
  EXPECT_EQ(GetEffectiveGeomContact(*m, *plant->data(), ball_geom).contype, 0);
  // mjModel MUST remain bit-for-bit identical after stepping &
  // overrides.
  EXPECT_TRUE(ModelBytes(m) == model_bytes);

  // Trigger a failure via NaN drive, then recover cleanly with Reset().
  const PlantDrive bad{.volts = std::numeric_limits<double>::quiet_NaN()};
  EXPECT_FALSE(plant->Step(1, std::span(&bad, 1)));
  EXPECT_FALSE(plant->failure().empty());

  if (testing::AllocationProbe::Unsupported().empty()) {
    testing::AllocationProbe probe;
    probe.start();
    ASSERT_TRUE(plant->Reset(/*seed=*/42));
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  } else {
    ASSERT_TRUE(plant->Reset(/*seed=*/42));
  }
  EXPECT_TRUE(plant->failure().empty());
  EXPECT_EQ(rule.resets_, 1);
  EXPECT_EQ(rule.last_seed_, 42u);
  EXPECT_EQ(GetEffectiveGeomContact(*m, *plant->data(), ball_geom).contype, 2);

  const std::vector<double> ep2 = run_episode();
  ASSERT_EQ(ep1.size(), ep2.size());
  EXPECT_EQ(std::memcmp(ep1.data(), ep2.data(), ep1.size() * sizeof(double)),
            0);
  EXPECT_TRUE(ModelBytes(m) == model_bytes);
}

TEST(MujocoPlant, ConfigurableArenaAndSolverOptionsAndNonFatalErrors) {
  const std::vector<PlantMotor> motors = {Motor("arm")};
  PlantModel custom{
      .arena_bytes = 4u << 20,
      .timestep_s = 0.002,
      .solver = SolverType::kNewton,
      .iterations = 12,
      .cone = FrictionCone::kPyramidal,
      .impratio = 5.0,
      .noslip_iterations = 2,
      .enable_energy_diagnostics = true,
  };
  auto plant = Make("custom_opt", HingeRobot(0.05), motors, custom);
  const mjModel* m = plant->model();
  EXPECT_EQ(plant->step_us(), 2000u);
  EXPECT_DOUBLE_EQ(m->opt.timestep, 0.002);
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, 12);
  EXPECT_EQ(m->opt.cone, mjCONE_PYRAMIDAL);
  EXPECT_DOUBLE_EQ(m->opt.impratio, 5.0);
  EXPECT_EQ(m->opt.noslip_iterations, 2);
  EXPECT_NE(m->opt.enableflags & mjENBL_ENERGY, 0);
  EXPECT_EQ(static_cast<std::size_t>(m->narena), 4u << 20);

  // Invalid options are refused cleanly.
  PlantModel bad_arena{.arena_bytes = 512};
  EXPECT_THROW(Make("bad_arena", HingeRobot(0.05), motors, bad_arena),
               std::invalid_argument);
  PlantModel bad_dt{.timestep_s = -0.001};
  EXPECT_THROW(Make("bad_dt", HingeRobot(0.05), motors, bad_dt),
               std::invalid_argument);
  PlantModel bad_iter{.iterations = 0};
  EXPECT_THROW(Make("bad_iter", HingeRobot(0.05), motors, bad_iter),
               std::invalid_argument);
  PlantModel bad_impratio{.impratio = 0.0};
  EXPECT_THROW(Make("bad_impratio", HingeRobot(0.05), motors, bad_impratio),
               std::invalid_argument);
  PlantModel bad_noslip{.noslip_iterations = -1};
  EXPECT_THROW(Make("bad_noslip", HingeRobot(0.05), motors, bad_noslip),
               std::invalid_argument);

  // Non-fatal error trapping: triggering a MuJoCo engine error inside a
  // guarded Step/Forward (via an intentionally tiny arena on a crowded body
  // stack) fails ONLY that plant without exiting the process.
  std::string balls;
  for (int i = 0; i < 40; ++i) {
    balls += "<body name=\"b" + std::to_string(i) + "\" pos=\"0 0 " +
             std::to_string(0.05 + 0.01 * i) +
             "\"><freejoint/><geom type=\"sphere\" size=\"0.05\" mass=\"0.1\" "
             "contype=\"2\" conaffinity=\"15\"/></body>\n";
  }
  auto healthy = Make("sibling_healthy", HingeRobot(0.05), motors);
  Bind(*healthy, motors);
  PlantModel tiny{.arena_bytes = 16384};
  try {
    auto cramped =
        Make("tiny_arena", HingeRobot(0.05), motors, tiny, FieldXml(balls));
    Bind(*cramped, motors);
    const PlantDrive drive{.volts = 1.0};
    bool ok = true;
    for (int s = 0; s < 5 && ok; ++s) {
      ok = cramped->Step(1, std::span(&drive, 1));
    }
    EXPECT_FALSE(ok);
    EXPECT_FALSE(cramped->failure().empty());
  } catch (const std::invalid_argument& e) {
    // Also acceptable if initial mj_forward inside MakePlant caught the
    // arena overflow non-fatally and threw std::invalid_argument.
    EXPECT_FALSE(std::string_view(e.what()).empty());
  }
  // Sibling plant still steps cleanly!
  const PlantDrive drive{.volts = 2.0};
  EXPECT_TRUE(healthy->Step(5, std::span(&drive, 1)));
  EXPECT_TRUE(healthy->failure().empty());
}

// REQ-DEV-37, REQ-DEV-53: PlantHealthMetrics tracks solver iterations,
// saturation steps, penetration, contact/constraint peaks, mechanical energy
// (when enabled), warning counts, and resets cleanly on Reset().
TEST(MujocoPlant, HealthMetricsTrackSolverPenetrationEnergyAndReset) {
  const std::string ball_robot = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="ball" pos="0 0 0.15">
      <freejoint name="ball_jnt" align="false"/>
      <geom name="ball_geom" type="sphere" size="0.05" mass="1.0"
            solref="0.02 1"/>
    </body>
  </worldbody></mujoco>)";

  PlantModel opts{.enable_energy_diagnostics = true};
  auto plant = Make("health_ok", ball_robot, {}, opts);
  Bind(*plant, {});
  EXPECT_TRUE(plant->health_metrics().energy_valid);
  const double initial_energy_j = plant->health_metrics().total_energy_j;
  EXPECT_GT(initial_energy_j, 0.0);

  ASSERT_TRUE(plant->Step(120, {})) << plant->failure();
  const PlantHealthMetrics& h = plant->health_metrics();
  EXPECT_GT(h.peak_ncon, 0);
  EXPECT_GT(h.peak_nefc, 0);
  EXPECT_GT(h.max_solver_niter, 0);
  EXPECT_EQ(h.solver_saturation_steps, 0u);
  EXPECT_EQ(h.cg_fallback_steps, 0u);
  EXPECT_GT(h.max_penetration_m, 0.0);
  EXPECT_LT(h.max_penetration_m, 0.01);
  EXPECT_TRUE(h.energy_valid);
  EXPECT_LT(h.total_energy_j, initial_energy_j);
  for (int count : h.warning_counts) EXPECT_EQ(count, 0);

  ASSERT_TRUE(plant->Reset());
  EXPECT_EQ(plant->health_metrics().max_solver_niter, 0);
  EXPECT_EQ(plant->health_metrics().solver_saturation_steps, 0u);
  EXPECT_EQ(plant->health_metrics().peak_ncon, 0);

  // An artificially starved 1-iteration CG solver saturates on contact steps.
  PlantModel starved{
      .solver = SolverType::kCg,
      .iterations = 1,
      .impratio = 10.0,
  };
  auto sat_plant = Make("health_sat", ball_robot, {}, starved);
  Bind(*sat_plant, {});
  ASSERT_TRUE(sat_plant->Step(120, {})) << sat_plant->failure();
  EXPECT_GT(sat_plant->health_metrics().solver_saturation_steps, 0u);
}

// REQ-DEV-37, REQ-DEV-51: MakePlant refuses models that trigger startup
// mjWARN_BADQACC instead of absorbing startup warnings into warnings_.
TEST(MujocoPlant, MakePlantFailsClosedOnStartupWarnings) {
  const std::string stiff_robot =
      R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="post" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="flap">
      <joint name="flap_joint" type="hinge" axis="0 0 1" stiffness="1e12"
             springref="1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="1e-3 1e-3 1e-3"/>
    </body>
  </body>
</worldbody></mujoco>)";
  try {
    (void)Make("startup_badqacc", stiff_robot, {});
    FAIL() << "MakePlant must refuse startup mjWARN_BADQACC";
  } catch (const std::invalid_argument& err) {
    const std::string msg = err.what();
    EXPECT_NE(msg.find("BADQACC"), std::string::npos) << msg;
    EXPECT_NE(msg.find("flap_joint"), std::string::npos) << msg;
  }
}

// REQ-DEV-37: world_rules contact overrides report capacity overflow cleanly
// (no silent drops) and mutations applied outside Step() on a MujocoPlant's
// mjData take effect during Step() and clear on Reset().
TEST(MujocoPlant, ContactFilterDetectsOverflowAndHonorsExternalPlantOverrides) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="ball" pos="0 0 0.10">
      <freejoint name="ball_jnt" align="false"/>
      <geom name="ball_geom" type="sphere" size="0.05" mass="1.0"/>
    </body>
  </worldbody></mujoco>)";
  auto plant = Make("contact_filter_ext", robot, {});
  Bind(*plant, {});
  const mjModel* m = plant->model();
  auto* d = const_cast<mjData*>(plant->data());
  const int geom = mj_name2id(m, mjOBJ_GEOM, "ball_geom");
  ASSERT_GE(geom, 0);

  // SetGeomContactOverride called OUTSIDE Step() must apply inside Step().
  ASSERT_TRUE(SetGeomContactOverride(*m, *d, geom, 0, 0));
  ASSERT_TRUE(plant->Step(80, {})) << plant->failure();
  const int body = mj_name2id(m, mjOBJ_BODY, "ball");
  EXPECT_LT(At(plant->data()->xpos, 3, body)[2], -0.05)
      << "external override should disable carpet collision during Step()";

  // Reset restores original contact bits so the ball lands on carpet.
  ASSERT_TRUE(plant->Reset());
  ASSERT_TRUE(plant->Step(80, {})) << plant->failure();
  EXPECT_NEAR(At(plant->data()->xpos, 3, body)[2], 0.05, 0.005);

  // Fixed-capacity body-pair ignore table returns false cleanly on overflow
  // instead of silently dropping entries.
  constexpr int kMaxIgnoredPairs = 64;
  for (int i = 0; i < kMaxIgnoredPairs; ++i) {
    EXPECT_TRUE(AddBodyPairContactIgnore(*d, 100 + i, 200 + i)) << "pair " << i;
  }
  EXPECT_FALSE(AddBodyPairContactIgnore(*d, 999, 1000));
  ClearAllContactOverrides(*m, *d);
  EXPECT_TRUE(AddBodyPairContactIgnore(*d, 999, 1000));
  ClearAllContactOverrides(*m, *d);
}

// REQ-DEV-37: BodyHasAnyContactIgnore reports per-mjData body-pair contact
// ignores accurately across add, partial/full remove, clear, and the hot
// in-Step TLS path with zero heap allocations.
TEST(MujocoPlant, BodyHasAnyContactIgnoreTracksLifecycleAndAllocatesZero) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody>
    <body name="base" pos="0 0 0.5">
      <inertial pos="0 0 0" mass="5" diaginertia="0.5 0.5 0.5"/>
      <geom name="base_box" type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody></mujoco>)";
  const std::string field = FieldXml(
      R"(<body name="piece_a" pos="1 0 0.2"><freejoint/>
           <geom type="sphere" size="0.05" mass="0.3" contype="2" conaffinity="15"/>
         </body>
         <body name="piece_b" pos="2 0 0.2"><freejoint/>
           <geom type="sphere" size="0.05" mass="0.3" contype="2" conaffinity="15"/>
         </body>)");
  auto plant = Make("body_ignore_query", robot, {}, PlantModel{}, field);
  Bind(*plant, {});
  const mjModel* m = plant->model();
  auto* d = const_cast<mjData*>(plant->data());
  const int base_id = mj_name2id(m, mjOBJ_BODY, "base");
  const int piece_a = mj_name2id(m, mjOBJ_BODY, "piece_a");
  const int piece_b = mj_name2id(m, mjOBJ_BODY, "piece_b");
  ASSERT_GT(base_id, 0);
  ASSERT_GT(piece_a, 0);
  ASSERT_GT(piece_b, 0);

  // Initially false for all bodies and invalid negative IDs.
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, -1));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, base_id));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_a));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_b));

  // Add one pair -> true for both participants, false for unrelated body.
  ASSERT_TRUE(AddBodyPairContactIgnore(*d, piece_a, base_id));
  EXPECT_TRUE(BodyHasAnyContactIgnore(*d, piece_a));
  EXPECT_TRUE(BodyHasAnyContactIgnore(*d, base_id));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_b));

  // Add second pair sharing piece_a -> removing first pair leaves piece_a true
  // and base_id false; removing second pair clears piece_a and piece_b.
  ASSERT_TRUE(AddBodyPairContactIgnore(*d, piece_a, piece_b));
  RemoveBodyPairContactIgnore(*d, base_id, piece_a);
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, base_id));
  EXPECT_TRUE(BodyHasAnyContactIgnore(*d, piece_a));
  EXPECT_TRUE(BodyHasAnyContactIgnore(*d, piece_b));
  RemoveBodyPairContactIgnore(*d, piece_a, piece_b);
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_a));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_b));

  // ClearAllContactOverrides clears active body-pair ignores.
  ASSERT_TRUE(AddBodyPairContactIgnore(*d, piece_a, base_id));
  EXPECT_TRUE(BodyHasAnyContactIgnore(*d, piece_a));
  ClearAllContactOverrides(*m, *d);
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, piece_a));
  EXPECT_FALSE(BodyHasAnyContactIgnore(*d, base_id));

  // Verify hot in-Step TLS path inside WorldRules::AfterStep with zero allocs.
  bool observed_before = true;
  bool observed_during = false;
  bool observed_after = true;
  CallbackRule rule;
  rule.on_after_step = [&](mjModel& /*model*/, mjData& data, uint64_t step,
                           const MatchInput&) {
    if (step == 1) {
      observed_before = BodyHasAnyContactIgnore(data, piece_a);
      EXPECT_TRUE(AddBodyPairContactIgnore(data, piece_a, base_id));
      observed_during = BodyHasAnyContactIgnore(data, piece_a);
      RemoveBodyPairContactIgnore(data, piece_a, base_id);
      observed_after = BodyHasAnyContactIgnore(data, piece_a);
    }
    return true;
  };
  plant->AddRules(rule);
  if (testing::AllocationProbe::Unsupported().empty()) {
    testing::AllocationProbe probe;
    probe.start();
    ASSERT_TRUE(plant->Step(2, {})) << plant->failure();
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  } else {
    ASSERT_TRUE(plant->Step(2, {})) << plant->failure();
  }
  EXPECT_FALSE(observed_before);
  EXPECT_TRUE(observed_during);
  EXPECT_FALSE(observed_after);
}

// REQ-DEV-53: a push accelerates the robot by F/m and torque/J in the field
// frame while it is set, and leaves no load behind once cleared.
TEST(MujocoPlant, PushAcceleratesRobotUntilCleared) {
  constexpr double kMassKg = 50.0;
  constexpr double kYawInertiaKgM2 = 4.0;
  constexpr double kForceXN = 200.0;
  constexpr double kForceYN = -100.0;
  constexpr double kTorqueNm = 8.0;
  constexpr int kPushSteps = 40;
  constexpr double kPushS = kPushSteps * kStepS;
  constexpr double kTolerance = 1e-6;
  PlantModel pose;
  pose.start_yaw_rad = 1.0;  // the force must not turn with the robot
  auto plant =
      Make("push", RobotXml(R"(<body name="base" pos="0 0 5"><freejoint/>
                      <inertial pos="0 0 0" mass="50" diaginertia="4 4 4"/>
                    </body>)"),
           {}, pose);
  Bind(*plant, {});
  plant->SetPush({kForceXN, kForceYN, kTorqueNm});
  ASSERT_TRUE(plant->Step(kPushSteps, {})) << plant->failure();
  const mjtNum* qvel = plant->data()->qvel;
  EXPECT_NEAR(qvel[0], kForceXN / kMassKg * kPushS, kTolerance);
  EXPECT_NEAR(qvel[1], kForceYN / kMassKg * kPushS, kTolerance);
  EXPECT_NEAR(qvel[5], kTorqueNm / kYawInertiaKgM2 * kPushS, kTolerance);
  for (int i = 0; i < 6 * plant->model()->nbody; ++i) {
    EXPECT_EQ(plant->data()->xfrc_applied[i], 0.0) << i;
  }

  const double released_mps = qvel[0];
  plant->SetPush({});
  ASSERT_TRUE(plant->Step(kPushSteps, {})) << plant->failure();
  EXPECT_NEAR(plant->data()->qvel[0], released_mps, kTolerance);

  plant->SetPush({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
  EXPECT_FALSE(plant->Step(1, {}));
}

}  // namespace
}  // namespace talos::simulation::mujoco
