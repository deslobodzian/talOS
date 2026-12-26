// MakePlant spec assembly, validation, units, defaults, option overrides,
// flat-carpet collision contract, and MuJoCo process handlers on inline MJCF.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::sim::PlantMotor;
using plant_test::At;
using plant_test::FieldXml;
using plant_test::HingeRobot;
using plant_test::kBackEmfConstantVPerRadS;
using plant_test::kTorqueConstantNmPerA;
using plant_test::kWindingResistanceOhm;
using plant_test::Make;
using plant_test::Motor;
using plant_test::RobotXml;
using testing::ThrowsContaining;

// A model MakePlant cannot bind or place is refused before it runs, naming
// the element and the file.
TEST(MakePlant, RefusesAModelItCannotBindOrPlace) {
  const std::string field =
      FieldXml(R"(<site name="blue_hub_score" pos="1 1 1"/>)");
  const auto robot = [](std::string_view body, std::string_view actuator,
                        std::string_view world = "",
                        std::string_view joint = "",
                        std::string_view sections = "") {
    return std::string(R"(<mujoco><compiler angle="radian"/><worldbody>)") +
           std::string(world) + R"(
  <body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <site name="anchor"/>
    <body name="arm"><joint name="arm_joint" axis="0 0 1" )" +
           std::string(joint) + R"(/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <site name="hook" pos="0.1 0 0"/>)" +
           std::string(body) + R"(</body>
  </body>
</worldbody>)" +
           std::string(sections) + "<actuator>" + std::string(actuator) +
           "</actuator></mujoco>";
  };
  const std::string motor = R"(<motor name="arm" joint="arm_joint"/>)";
  struct Case {
    const char* what;
    std::string xml;
    const char* names;
  };
  const std::vector<Case> cases = {
      {"position actuator",
       robot("", R"(<position name="arm" joint="arm_joint" kp="10"/>)"), "arm"},
      {"ctrlrange",
       robot("", R"(<motor name="arm" joint="arm_joint" ctrlrange="-1 1"/>)"),
       "arm"},
      {"forcerange",
       robot("", R"(<motor name="arm" joint="arm_joint" forcerange="-1 1"/>)"),
       "arm"},
      {"delay",
       robot(
           "",
           R"(<motor name="arm" joint="arm_joint" delay="0.01" nsample="4"/>)"),
       "arm"},
      {"actuator naming no motor",
       robot("", R"(<motor name="ghost" joint="arm_joint"/>)" + motor),
       "ghost"},
      {"default collision bits",
       robot(R"(<geom name="plate" type="box" size="0.1 0.1 0.01"/>)", motor),
       "plate"},
      {"geom in the robot's worldbody",
       robot(
           "", motor,
           R"(<geom name="own_floor" type="plane" size="1 1 0.1" contype="4" conaffinity="21"/>)"),
       "own_floor"},
      {"two root bodies",
       robot(
           "", motor,
           R"(<body name="second_root"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>)"),
       "second_root"},
      {"name of a field element of another type",
       robot(
           R"(<geom name="blue_hub_score" type="sphere" size="0.05" contype="4" conaffinity="21"/>)",
           motor),
       "blue_hub_score"},
      // mjs_attach would drop each of these silently.
      {"actuator on a missing joint",
       robot("", R"(<motor name="arm" joint="arm_jiont"/>)"), "arm_jiont"},
      {"actuator on a missing tendon",
       robot("", R"(<motor name="arm" tendon="no_rope"/>)"), "no_rope"},
      {"sensor on a missing site",
       robot("", motor, "", "",
             R"(<sensor><touch name="bump" site="no_site"/></sensor>)"),
       "no_site"},
      // What would change the force behind the motor's law.
      {"joint actuatorfrcrange",
       robot("", motor, "", R"(actuatorfrcrange="-1 1")"), "arm_joint"},
      {"joint actuatorgravcomp",
       robot("", motor, "", R"(actuatorgravcomp="true")"), "arm_joint"},
      {"tendon actuatorfrcrange",
       robot("", R"(<motor name="arm" tendon="rope"/>)", "", "",
             R"(<tendon><spatial name="rope" actuatorfrcrange="-1 1">)"
             R"(<site site="anchor"/><site site="hook"/></spatial></tendon>)"),
       "rope"},
      // A robot model is self-contained: it names no field element.
      {"robot pair naming a field geom",
       robot(
           R"(<geom name="wheel" type="sphere" size="0.05" contype="4" conaffinity="21"/>)",
           motor, "", "",
           R"(<contact><pair geom1="wheel" geom2="carpet_robot"/></contact>)"),
       "carpet_robot"},
      {"free root MuJoCo would align",
       std::string(R"(<mujoco><worldbody><body name="lone" pos="0 0 1">
         <freejoint name="lone_root" align="true"/>
         <geom type="box" pos="0.1 0 0" size="0.1 0.1 0.1" contype="4" conaffinity="21"/>
       </body></worldbody></mujoco>)"),
       "lone_root"},
  };
  const std::vector<PlantMotor> motors = {Motor("arm")};
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { Make("refused", row.xml, motors, {}, field); },
        {row.names, "refused_robot.xml"}));
  }
}

// The robot lands at the start pose with its authored pose composed after it
// and its authored height kept. Its free joint asks for alignment, which
// MuJoCo does not apply to a root with a child body, so it is accepted and
// the chassis is the root's own frame, not its centre of mass.
TEST(MakePlant, StartPoseComposesWithTheAuthoredPose) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0.5 0 0.2" euler="0 0 1.5707963267948966">
    <freejoint align="true"/>
    <geom type="box" pos="0.1 0.05 0" size="0.3 0.3 0.05" contype="4" conaffinity="21" mass="20"/>
    <body name="intake" pos="0.3 0 0">
      <geom type="box" size="0.05 0.2 0.05" contype="4" conaffinity="21" mass="2"/>
    </body>
  </body>
</worldbody></mujoco>)";
  PlantModel pose;
  pose.start_x_m = 1.0;
  pose.start_y_m = 2.0;
  pose.start_yaw_rad = std::numbers::pi / 2.0;
  auto plant = Make("pose", robot, {}, pose);
  ASSERT_TRUE(plant->chassis().has_value());
  const hardware::sim::PlantChassis chassis =
      plant->chassis().value_or(hardware::sim::PlantChassis{});
  EXPECT_NEAR(chassis.x_m, 1.0, 1e-12);
  EXPECT_NEAR(chassis.y_m, 2.5, 1e-12);
  EXPECT_NEAR(chassis.yaw_rad, std::numbers::pi, 1e-12);
  const int body = mj_name2id(plant->model(), mjOBJ_BODY, "chassis");
  EXPECT_NEAR(At(plant->data()->xpos, 3, body)[2], 0.2, 1e-12);
}

// A robot whose angles are radians, attached to a field in MJCF's default
// degrees, keeps its own unit, and the field keeps its.
TEST(MakePlant, RadianRobotInADegreeFieldKeepsItsAngles) {
  const std::string field = FieldXml(
      R"(<geom name="ramp" type="box" size="1 1 0.1" euler="0 0 90" pos="3 3 0" contype="1" conaffinity="0"/>)");
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5" euler="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="arm"><joint name="arm_joint" axis="0 0 1" range="0 1.5" limited="true"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
  </body>)");
  auto plant = Make("units", robot, {}, {}, field);
  const mjModel* m = plant->model();
  const int joint = mj_name2id(m, mjOBJ_JOINT, "arm_joint");
  EXPECT_NEAR(At(m->jnt_range, 2, joint)[1], 1.5, 1e-12);
  const mjtNum* body =
      At(m->body_quat, 4, mj_name2id(m, mjOBJ_BODY, "chassis"));
  EXPECT_NEAR(2.0 * std::atan2(body[3], body[0]), 0.5, 1e-12);
  const mjtNum* ramp = At(m->geom_quat, 4, mj_name2id(m, mjOBJ_GEOM, "ramp"));
  EXPECT_NEAR(2.0 * std::atan2(ramp[3], ramp[0]), std::numbers::pi / 2.0,
              1e-12);
}

// A robot default class named like a field class (and both models' main
// class) applies to the robot's geoms only, and the field's to its own.
TEST(MakePlant, SameNamedDefaultClassesStayApart) {
  const std::string field = FieldXml(
      R"(<geom name="wall" class="structure" type="box" size="1 0.1 0.5" pos="3 0 0.5"/>
  <geom name="plain_field" type="box" size="0.1 0.1 0.1" pos="4 0 0.1" contype="1" conaffinity="0"/>)",
      R"(<default><geom friction="0.6"/>
  <default class="structure"><geom contype="1" conaffinity="0" friction="0.4"/></default></default>)");
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <geom name="bumper" class="structure" type="box" size="0.3 0.05 0.05"/>
    <geom name="plain_robot" type="box" size="0.3 0.3 0.05"/>
  </body>)",
      "",
      R"(<default><geom contype="4" conaffinity="21" friction="0.9"/>
  <default class="structure"><geom contype="0" conaffinity="0" friction="0.3"/></default></default>)");
  auto plant = Make("classes", robot, {}, {}, field);
  const mjModel* m = plant->model();
  struct Expected {
    const char* geom;
    int contype;
    int conaffinity;
    double friction;
  };
  for (const Expected& row :
       {Expected{"wall", 1, 0, 0.4}, Expected{"plain_field", 1, 0, 0.6},
        Expected{"bumper", 0, 0, 0.3}, Expected{"plain_robot", 4, 21, 0.9}}) {
    SCOPED_TRACE(row.geom);
    const int geom = mj_name2id(m, mjOBJ_GEOM, row.geom);
    ASSERT_GE(geom, 0);
    EXPECT_EQ(m->geom_contype[geom], row.contype);
    EXPECT_EQ(m->geom_conaffinity[geom], row.conaffinity);
    EXPECT_EQ(At(m->geom_friction, 3, geom)[0], row.friction);
    EXPECT_DOUBLE_EQ(At(m->geom_solref, mjNREF, geom)[0], 0.02);
    EXPECT_DOUBLE_EQ(At(m->geom_solref, mjNREF, geom)[1], 1.0);
    EXPECT_DOUBLE_EQ(m->geom_margin[geom], 0.0);
    EXPECT_DOUBLE_EQ(m->geom_gap[geom], 0.0);
  }
}

// The option table wins over the field's and the robot's <option> and
// <size>, and step_us comes from it.
TEST(MakePlant, OptionTableWinsOverBothModels) {
  const std::string field = FieldXml(
      "", R"(<option timestep="0.002" cone="pyramidal" iterations="5"/>)");
  const std::string robot = RobotXml(
      R"(<body name="chassis" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/></body>)",
      "",
      R"(<option timestep="0.001" iterations="50" integrator="RK4" solver="Newton" tolerance="1e-3">
  <flag sleep="enable" autoreset="enable"/></option><size memory="1M"/>)");
  auto plant = Make("options", robot, {}, {}, field);
  const mjOption& option = plant->model()->opt;
  EXPECT_EQ(plant->step_us(), 2500u);
  EXPECT_DOUBLE_EQ(option.timestep, kDefaultTimestepS);
  EXPECT_EQ(option.solver, mjSOL_NEWTON);
  EXPECT_EQ(option.iterations, kDefaultSolverIterations);
  EXPECT_DOUBLE_EQ(option.impratio, kDefaultImpratio);
  EXPECT_EQ(option.noslip_iterations, kDefaultNoslipIterations);
  EXPECT_EQ(option.tolerance, 1e-8);
  EXPECT_EQ(option.cone, mjCONE_ELLIPTIC);
  EXPECT_EQ(option.integrator, mjINT_IMPLICITFAST);
  EXPECT_EQ(option.enableflags & mjENBL_SLEEP, 0);
  EXPECT_EQ(option.enableflags & mjENBL_ENERGY, 0);
  EXPECT_NE(option.disableflags & mjDSBL_AUTORESET, 0);
  EXPECT_GE(plant->model()->narena, mjtSize{64} << 20);
}

// With no field the world is the two carpets and follows the collision
// contract: a robot geom (4, 21) rests on carpet_robot (no rolling
// resistance), a game-piece geom (2, 15) on carpet_piece (rolling resistance
// slows it), and a visual geom (0, 0) falls through.
TEST(MakePlant, FlatCarpetFollowsTheCollisionContract) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="ball" pos="0 0 0.3"><freejoint/>
    <geom name="ball_geom" type="sphere" size="0.05" contype="4" conaffinity="21" mass="1"/>
  </body>
</worldbody></mujoco>)";
  auto plant = Make("carpet", robot, {});
  struct Case {
    const char* what;
    int contype;
    int conaffinity;
    const char* carpet;  // the only geom it touches; null: falls through
  };
  for (const Case& row :
       {Case{"robot", 4, 21, "carpet_robot"},
        Case{"piece", 2, 15, "carpet_piece"}, Case{"visual", 0, 0, nullptr}}) {
    SCOPED_TRACE(row.what);
    const std::unique_ptr<mjModel, MujocoPlant::ModelDeleter> m(
        mj_copyModel(nullptr, plant->model()));
    const int ball = mj_name2id(m.get(), mjOBJ_GEOM, "ball_geom");
    m->geom_contype[ball] = row.contype;
    m->geom_conaffinity[ball] = row.conaffinity;
    const std::unique_ptr<mjData, MujocoPlant::DataDeleter> d(
        mj_makeData(m.get()));
    d->qvel[0] = 1.0;  // rolling along x
    for (int step = 0; step < 200; ++step) mj_step(m.get(), d.get());
    const mjtNum* position =
        At(d->xpos, 3, mj_name2id(m.get(), mjOBJ_BODY, "ball"));
    if (row.carpet == nullptr) {
      EXPECT_LT(position[2], -0.1);
      continue;
    }
    EXPECT_NEAR(position[2], 0.05, 2e-3);
    const int carpet = mj_name2id(m.get(), mjOBJ_GEOM, row.carpet);
    ASSERT_GT(d->ncon, 0);
    for (int c = 0; c < d->ncon; ++c) {
      const int g0 = d->contact[c].geom[0];
      const int g1 = d->contact[c].geom[1];
      EXPECT_TRUE((g0 == ball && g1 == carpet) || (g0 == carpet && g1 == ball))
          << "contact " << c << ": geoms " << g0 << ", " << g1;
    }
    const double speed = d->qvel[0];
    if (row.contype == 2) {
      EXPECT_LT(speed, 0.4) << "rolling resistance did not slow it";
    } else {
      EXPECT_GT(speed, 0.6);
    }
  }
}

// REQ-DEV-37: a grip surface answers to grip bits the field's pieces carry, and
// to neither the piece bit nor the piece carpet; a field that offers none of
// its bits is refused, and the flat carpet (no pieces) is not.
TEST(MakePlant, GripSurfacesNeedAMatchingBitOnTheField) {
  const auto robot = [](const std::string& bits) {
    return R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 0.5"><freejoint align="false"/>
    <geom name="roller" type="sphere" size="0.05" mass="1" )" +
           bits + R"(/>
  </body>
</worldbody></mujoco>)";
  };
  const auto field = [](const std::string& contype) {
    return R"(<mujoco><worldbody>
  <body name="piece" pos="2 0 0.3"><freejoint/>
    <geom name="piece_grip" type="sphere" size="0.05" mass="1" conaffinity="0" contype=")" +
           contype + R"("/>
  </body>
</worldbody></mujoco>)";
  };
  const std::string grips = R"(contype="0" conaffinity="32")";
  EXPECT_NO_THROW(Make("grip", robot(grips), {}, {}, field("32")));
  EXPECT_NO_THROW(Make("grip", robot(grips), {}));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { Make("grip", robot(grips), {}, {}, field("64")); },
      {"roller", "32", "grip_robot.xml"}));
  // With the piece bit, with the piece carpet's, and as the first of a pair.
  for (const char* bits :
       {R"(contype="0" conaffinity="34")", R"(contype="0" conaffinity="40")",
        R"(contype="4" conaffinity="53")", R"(contype="0" conaffinity="16")"}) {
    SCOPED_TRACE(bits);
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { Make("grip", robot(bits), {}, {}, field("32")); },
        {"roller", "collision contract"}));
  }
}

// The process handlers drop the warning every MakePlant raises by design and
// still print MuJoCo's other warnings (here, the robot's ignored <option>).
TEST(MakePlant, ProcessHandlersDropOnlyTheEmptyPrefixWarning) {
  const std::string robot = R"(<mujoco><compiler angle="radian"/>
<option timestep="0.001"/>
<worldbody><body name="chassis" pos="0 0 0.5">
  <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
</body></worldbody></mujoco>)";
  ::testing::internal::CaptureStderr();
  Make("handlers", robot, {});
  const std::string printed = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(printed.find("empty prefix"), std::string::npos) << printed;
  EXPECT_NE(printed.find("timestep"), std::string::npos) << printed;
}

// An engine error (MuJoCo's handler must not return) exits 1 with a line
// naming the MuJoCo plant and MuJoCo's message.
TEST(MujocoProcessHandlersDeathTest, EngineErrorExitsOneNamingThePlant) {
  EXPECT_EXIT(
      {
        InstallMujocoProcessHandlers();
        mju_error("probe arena overflow");
      },
      ::testing::ExitedWithCode(1), "mujoco plant.*probe arena overflow");
}

// REQ-DEV-37: MakePlant refuses non-finite start poses and invalid or
// duplicate motor parameters before compiling.
TEST(MakePlant, RefusesNonFiniteStartPoseAndInvalidMotorParameters) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const std::vector<PlantMotor> valid_motors = {Motor("arm")};
  for (const PlantModel& pose :
       {PlantModel{.start_x_m = kNaN}, PlantModel{.start_y_m = kInf},
        PlantModel{.start_yaw_rad = -kInf}}) {
    EXPECT_THROW(Make("bad_pose", HingeRobot(0.01), valid_motors, pose),
                 std::invalid_argument);
  }
  const std::vector<std::vector<PlantMotor>> bad_motors = {
      {Motor("arm", 0.0)},
      {Motor("arm", -2.0)},
      {Motor("arm", kNaN)},
      {Motor("arm", kInf)},
      {PlantMotor{"arm", 1.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, -1e-4}},
      {PlantMotor{"arm", 1.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, kNaN}},
      {PlantMotor{"arm", 1.0, kTorqueConstantNmPerA, kBackEmfConstantVPerRadS,
                  kWindingResistanceOhm, kInf}},
      {Motor("arm", 1.0), Motor("arm", 1.0)},
  };
  for (const auto& motors : bad_motors) {
    EXPECT_THROW(Make("bad_motor", HingeRobot(0.01), motors),
                 std::invalid_argument);
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
