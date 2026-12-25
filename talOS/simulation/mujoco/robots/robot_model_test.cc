// The generated example models (REQ-DEV-41) against the plant's rules and
// the conventions README.md states: each assembles on the flat carpet and the
// test arena, binds every motor its parameter file names and carries a
// scripted-shooter contract MakeScriptedShooters accepts; each motor's joint
// carries the inertia worked by hand from its parameter file; each exit and
// each preload site clears the robot's geoms; each beam break closes on a piece
// in its path; at rest on the carpet it stays still, warns nothing, reads its
// beam breaks open, and touches the carpet with its wheels alone; and the
// hopper holds its preloads behind a stopped feeder and feeds every one of
// them to the inlet through a turning one. A positive steer motor turns a
// swerve module counter-clockwise.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <numbers>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::ConfigError;
using hardware::sim::PlantDrive;
using hardware::sim::PlantInput;
using hardware::sim::PlantMotor;

// A Kraken X60's winding, as plant_test.cc gives it.
constexpr double kR = 0.0328;
constexpr double kKt = 0.01937;
constexpr double kKe = 0.01899;
constexpr double kBm = 2e-4;
constexpr double kPieceRadiusM = 0.075;  // the parameter files' game piece
constexpr double kExitCheckM = 0.3;

// Convert a physical duration to an exact integer step count from the compiled
// model's timestep so tests stay invariant across timestep changes (5 ms / 2.5
// ms).
int StepsFor(const mjModel* m, double duration_s) {
  return std::max(1,
                  static_cast<int>(std::lround(duration_s / m->opt.timestep)));
}

// A [[beam_breaks]] entry of a parameter file.
struct Beam {
  std::string_view name;
  std::array<double, 3> position_m;
  std::array<double, 3> direction;  // unit
  double cutoff_m;
};

// A motor of a parameter file: its name as a config gives it, its gear, and
// the inertia its joint `<name>_joint` carries, worked by hand from the
// parameter file (below): the part's own about the joint's axis plus the
// joint's armature, gear² × rotor_inertia_kg_m2 (README.md "Rotor inertia").
struct Motor {
  std::string_view name;
  double gear;
  double joint_inertia_kg_m2;
};

// The examples' parts (examples/*.toml), about each joint's axis. Every
// rotor_inertia_kg_m2 is 1e-4.
// A roller: a solid cylinder about its axis, ½ m r², m 0.3 kg, r 0.0254 m.
constexpr double kRollerKgM2 = 0.5 * 0.3 * 0.0254 * 0.0254;  // 9.6774e-5
// A swerve wheel: a solid sphere, 2/5 m r², m 0.25 kg, r 0.0508 m.
constexpr double kWheelKgM2 = 0.4 * 0.25 * 0.0508 * 0.0508;  // 2.58064e-4
// A swerve module's steering housing about z: solid cylinder 1/2 m (1.25 r)²,
// m 1.5 kg, r 0.0508 m (robot_builder.py).
constexpr double kModuleRadiusM = 1.25 * 0.0508;
constexpr double kModuleKgM2 = 0.5 * 1.5 * kModuleRadiusM * kModuleRadiusM;
// The flywheel: flywheel.inertia_kg_m2, about its spin axis.
constexpr double kFlywheelSpinKgM2 = 0.0025;
constexpr double kRotorKgM2 = 1e-4;
// Drive (G 6.75): the wheel, 2.58064e-4 + 6.75² × 1e-4 = 4.814314e-3.
constexpr double kDriveJointKgM2 = kWheelKgM2 + 6.75 * 6.75 * kRotorKgM2;
// Steer (G 12.8) turns the module and its wheel about z:
// kModuleKgM2 + kWheelKgM2 + 12.8² × 1e-4.
constexpr double kSteerJointKgM2 =
    kModuleKgM2 + kWheelKgM2 + 12.8 * 12.8 * kRotorKgM2;
// A roller (G 1): 9.6774e-5 + 1e-4 = 1.96774e-4.
constexpr double kRollerJointKgM2 = kRollerKgM2 + kRotorKgM2;
// The flywheel (G 1): 0.0025 + 1e-4 = 2.6e-3.
constexpr double kFlywheelJointKgM2 = kFlywheelSpinKgM2 + kRotorKgM2;

struct Robot {
  const char* name;
  const char* xml_variable;
  // The motors and beam breaks of its parameter file, as a config names them.
  std::vector<Motor> motors;
  std::vector<Beam> beams;
  bool free_root;
  std::size_t preloads;
  std::size_t feeder;    // index in motors of the hopper's gate
  std::size_t flywheel;  // and of the flywheel
};

// gtest prints a parameter by this, not as its bytes.
void PrintTo(const Robot& robot, std::ostream* os) { *os << robot.name; }

const std::vector<Robot>& Robots() {
  static const auto* const robots = new std::vector<Robot>{
      {"swerve_robot",
       "SWERVE_ROBOT_XML",
       {{"front_left_drive", 6.75, kDriveJointKgM2},
        {"front_left_steer", 12.8, kSteerJointKgM2},
        {"front_right_drive", 6.75, kDriveJointKgM2},
        {"front_right_steer", 12.8, kSteerJointKgM2},
        {"back_left_drive", 6.75, kDriveJointKgM2},
        {"back_left_steer", 12.8, kSteerJointKgM2},
        {"back_right_drive", 6.75, kDriveJointKgM2},
        {"back_right_steer", 12.8, kSteerJointKgM2},
        {"roller", 1.0, kRollerJointKgM2},
        {"feeder", 1.0, kRollerJointKgM2},
        {"flywheel", 1.0, kFlywheelJointKgM2}},
       {{"intake_beam", {0.41925, -0.28, 0.29556}, {0, 1, 0}, 0.54},
        {"beam_break", {-0.21776, -0.27, 0.15}, {0, 1, 0}, 0.54}},
       true,
       8,
       9,
       10},
      {"shooter_rig",
       "SHOOTER_RIG_XML",
       {{"roller", 1.0, kRollerJointKgM2},
        {"flywheel", 1.0, kFlywheelJointKgM2}},
       {{"intake_beam", {-0.06, -0.27, 0.195}, {0, 1, 0}, 0.54},
        {"beam_break", {-0.21776, -0.27, 0.18}, {0, 1, 0}, 0.54}},
       false,
       8,
       0,
       1},
  };
  return *robots;
}

std::string Runfile(const char* variable) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv(variable);
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", " + variable + " unset");
  }
  return runfiles->Rlocation(path);
}

std::vector<PlantMotor> Motors(const Robot& robot) {
  std::vector<PlantMotor> motors;
  motors.reserve(robot.motors.size());
  for (const Motor& motor : robot.motors) {
    motors.push_back(PlantMotor{motor.name, motor.gear, kKt, kKe, kR, kBm});
  }
  return motors;
}

std::vector<PlantInput> Beams(const Robot& robot) {
  std::vector<PlantInput> inputs;
  inputs.reserve(robot.beams.size());
  for (const Beam& beam : robot.beams) {
    inputs.push_back(PlantInput{beam.name, beam.name});
  }
  return inputs;
}

std::unique_ptr<MujocoPlant> Make(const Robot& robot,
                                  const std::string& field_xml,
                                  std::span<const PlantMotor> motors,
                                  double start_x_m = 0.0,
                                  double start_y_m = 0.0) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.field_xml = field_xml;
  model.robot_xml = Runfile(robot.xml_variable);
  model.start_x_m = start_x_m;
  model.start_y_m = start_y_m;
  return MakePlant(model, motors);
}

// A world of the field's two carpets and `bodies`, written for MakePlant.
std::string TestField(const std::string& name, const std::string& bodies) {
  const std::string path = ::testing::TempDir() + "/" + name + "_field.xml";
  std::ofstream(path) << R"(<mujoco><worldbody>
  <geom name="carpet_robot" type="plane" size="20 20 0.1" contype="16"
        conaffinity="0" condim="3" friction="0.8 0.005 0.0001"/>
  <geom name="carpet_piece" type="plane" size="20 20 0.1" contype="8"
        conaffinity="0" condim="6" friction="0.8 0.001 0.01"/>
)" << bodies << "</worldbody></mujoco>";
  return path;
}

std::string Xyz(const mjtNum* v) {
  return std::to_string(v[0]) + " " + std::to_string(v[1]) + " " +
         std::to_string(v[2]);
}

using ModelPtr = std::unique_ptr<mjModel, void (*)(mjModel*)>;
using DataPtr = std::unique_ptr<mjData, void (*)(mjData*)>;

// The robot model alone at its authored pose, which is where the plant puts
// it with the start pose at the origin.
struct Alone {
  ModelPtr model{nullptr, mj_deleteModel};
  DataPtr data{nullptr, mj_deleteData};
};
Alone CompileAlone(const Robot& robot) {
  std::array<char, 1024> error{};
  Alone alone;
  alone.model.reset(mj_loadXML(Runfile(robot.xml_variable).c_str(), nullptr,
                               error.data(), static_cast<int>(error.size())));
  if (!alone.model) throw std::runtime_error(error.data());
  alone.data.reset(mj_makeData(alone.model.get()));
  mj_kinematics(alone.model.get(), alone.data.get());
  return alone;
}

// Binds the robot's motors and beams; every motor must be the model's.
void BindAll(MujocoPlant& plant, const Robot& robot,
             std::span<const PlantMotor> motors) {
  const std::vector<PlantInput> inputs = Beams(robot);
  std::unique_ptr<bool[]> owned(new bool[motors.size()]());
  ConfigError error;
  ASSERT_TRUE(plant.Bind(motors, inputs,
                         std::span<bool>(owned.get(), motors.size()), error))
      << FormatConfigError(error);
  for (std::size_t i = 0; i < motors.size(); ++i) {
    EXPECT_TRUE(owned[i]) << motors[i].name << " has no actuator";
  }
}

// The `index`th group of `stride` entries of a MuJoCo array.
template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

bool IsRobotGeom(const mjModel* m, int geom, int root) {
  return m->body_rootid[m->geom_bodyid[geom]] == root;
}

class RobotModelTest : public ::testing::TestWithParam<Robot> {};

// REQ-DEV-41: one model assembles on the flat carpet and on the test arena
// (self-contained, the collision contract, names clear of the field's), and
// every motor its parameter file names binds an actuator that is not light,
// whose inertia J_act (plant.h's Binding: free flight at the reference pose,
// armature included) is the joint's inertia worked by hand (Motor: its parts
// about the axis plus the armature, G² × rotor_inertia_kg_m2) and whose
// J_rotor is J_act / G². On the welded rig the two are equal; a free
// chassis's mobility lowers J_act, by at most kFreeChassisFraction (measured:
// 5.1e-4 for the swerve example's flywheel, 1.1e-4 for its steering).
TEST_P(RobotModelTest, AssemblesOnEveryWorldAndBindsEveryMotor) {
  constexpr double kFreeChassisFraction = 1e-3;
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  for (const std::string& field : {std::string(), Runfile("FIELD_XML")}) {
    SCOPED_TRACE(field.empty() ? "flat carpet" : field);
    std::unique_ptr<WorldRules> shooters;  // outlives the plant it is in
    // On the field: in the blue half, clear of every element.
    std::unique_ptr<MujocoPlant> plant =
        Make(robot, field, motors, field.empty() ? 0.0 : 2.5,
             field.empty() ? 0.0 : 2.0);
    BindAll(*plant, robot, motors);
    // The contract as the scripted shooter reads it (REQ-DEV-39): it throws
    // naming a missing or malformed element, and Attach refuses an exit
    // inside its inlet.
    shooters = MakeScriptedShooters(*plant->model());
    ASSERT_NE(shooters, nullptr);
    plant->AddRules(*shooters);
    ASSERT_EQ(plant->bindings().size(), motors.size());
    for (const MujocoPlant::Binding& binding : plant->bindings()) {
      const Motor& motor = robot.motors[binding.motor];
      SCOPED_TRACE(std::string(motor.name));
      EXPECT_FALSE(binding.light);
      const double hand = motor.joint_inertia_kg_m2;
      EXPECT_LE(binding.inertia_kg_m2, hand * (1 + 1e-9));
      EXPECT_GE(binding.inertia_kg_m2,
                hand * (1 - (robot.free_root ? kFreeChassisFraction : 1e-9)));
      EXPECT_NEAR(binding.rotor_inertia_kg_m2,
                  binding.inertia_kg_m2 / (motor.gear * motor.gear),
                  1e-12 * binding.inertia_kg_m2);
    }
    EXPECT_EQ(plant->chassis().has_value(), robot.free_root);
  }
}

// REQ-DEV-41: each motor's joint carries the inertia worked by hand from its
// parameter file (Motor): on the compiled robot alone, the joint-space
// inertia on the joint's own coordinate (the diagonal of MuJoCo's mass
// matrix, its subtree about its axis plus its armature) is that value, and
// the flywheel body's inertia about its joint's axis is
// flywheel.inertia_kg_m2. The generator's other principal value of the
// flywheel (inertia_kg_m2 / 2 + 0.001, 0.00225) about the joint's axis
// misses both by 10 %. On the welded rig, where nothing else moves with a
// joint, a torque of kAlphaRadPerS2 times that inertia on every motor's
// joint at once spins each up at kAlphaRadPerS2: after kSteps of the model's
// own step h, each joint turns at kAlphaRadPerS2 × kSteps × h.
TEST_P(RobotModelTest, JointInertiaIsThePartsAboutItsAxisPlusArmature) {
  constexpr double kAlphaRadPerS2 = 10.0;
  constexpr int kSteps = 100;
  const Robot& robot = GetParam();
  const Alone alone = CompileAlone(robot);
  const mjModel* m = alone.model.get();
  mjData* d = alone.data.get();
  mj_forward(m, d);
  std::vector<mjtNum> unit(static_cast<std::size_t>(m->nv), 0.0);
  std::vector<mjtNum> column(unit.size());
  std::vector<int> dofs;
  for (const Motor& motor : robot.motors) {
    SCOPED_TRACE(std::string(motor.name));
    const int joint = mj_name2id(m, mjOBJ_JOINT,
                                 (std::string(motor.name) + "_joint").c_str());
    ASSERT_GE(joint, 0);
    const int dof = m->jnt_dofadr[joint];
    dofs.push_back(dof);
    unit[dof] = 1.0;
    mj_mulM(m, d, column.data(), unit.data());
    unit[dof] = 0.0;
    EXPECT_NEAR(column[dof], motor.joint_inertia_kg_m2,
                1e-6 * motor.joint_inertia_kg_m2);
  }

  // The flywheel body's inertia about its joint's axis, from its principal
  // inertias and their frame, both in the body's frame as the joint's axis.
  const int flywheel = mj_name2id(m, mjOBJ_JOINT, "flywheel_joint");
  ASSERT_GE(flywheel, 0);
  const int body = m->jnt_bodyid[flywheel];
  std::array<mjtNum, 9> frame{};
  mju_quat2Mat(frame.data(), At(m->body_iquat, 4, body));
  const mjtNum* axis = At(m->jnt_axis, 3, flywheel);
  double spin_kg_m2 = 0.0;
  for (int k = 0; k < 3; ++k) {
    const double along =
        axis[0] * frame[k] + axis[1] * frame[3 + k] + axis[2] * frame[6 + k];
    spin_kg_m2 += At(m->body_inertia, 3, body)[k] * along * along;
  }
  EXPECT_NEAR(spin_kg_m2, kFlywheelSpinKgM2, 1e-6 * kFlywheelSpinKgM2);

  if (robot.free_root) return;  // a free chassis moves with every joint
  for (std::size_t i = 0; i < robot.motors.size(); ++i) {
    d->qfrc_applied[dofs[i]] =
        kAlphaRadPerS2 * robot.motors[i].joint_inertia_kg_m2;
  }
  for (int step = 0; step < kSteps; ++step) mj_step(m, d);
  const double expected = kAlphaRadPerS2 * kSteps * m->opt.timestep;
  for (std::size_t i = 0; i < robot.motors.size(); ++i) {
    EXPECT_NEAR(d->qvel[dofs[i]], expected, 1e-6 * expected)
        << robot.motors[i].name << " after " << kSteps << " steps of "
        << m->opt.timestep << " s";
  }
}

// REQ-DEV-41: the scripted-shooter trio is whole, and a piece launched from
// the exit clears every robot geom by its radius for 0.3 m along the launch
// axis; each preload site holds a piece clear of every robot geom. Distances
// are MuJoCo's, from a probe sphere of the piece's radius added to the robot
// alone.
TEST_P(RobotModelTest, ExitsAndPreloadsClearTheRobot) {
  const Robot& robot = GetParam();
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, void (*)(mjSpec*)> spec(
      mj_parseXML(Runfile(robot.xml_variable).c_str(), nullptr, error.data(),
                  static_cast<int>(error.size())),
      mj_deleteSpec);
  ASSERT_NE(spec, nullptr) << error.data();
  mjsBody* probe_body = mjs_addBody(mjs_findBody(spec.get(), "world"), nullptr);
  probe_body->mocap = 1;
  mjsGeom* probe = mjs_addGeom(probe_body, nullptr);
  probe->type = mjGEOM_SPHERE;
  probe->size[0] = kPieceRadiusM;
  probe->contype = 0;
  probe->conaffinity = 0;
  mjs_setName(probe->element, "probe");
  std::unique_ptr<mjModel, void (*)(mjModel*)> model(
      mj_compile(spec.get(), nullptr), mj_deleteModel);
  ASSERT_NE(model, nullptr) << mjs_getError(spec.get());
  const mjModel* m = model.get();
  std::unique_ptr<mjData, void (*)(mjData*)> data(mj_makeData(m),
                                                  mj_deleteData);
  mjData* d = data.get();
  mj_kinematics(m, d);
  const int probe_id = mj_name2id(m, mjOBJ_GEOM, "probe");
  const int root = m->body_rootid[mj_name2id(m, mjOBJ_BODY, "chassis")];

  // The nearest robot collision geom to a piece centred at `point`.
  auto clearance = [&](const mjtNum* point, std::string& nearest) {
    mju_copy3(d->mocap_pos, point);
    mj_kinematics(m, d);
    mjtNum least = 1.0;
    for (int g = 0; g < m->ngeom; ++g) {
      if (!IsRobotGeom(m, g, root) || m->geom_contype[g] == 0) continue;
      const mjtNum gap = mj_geomDistance(m, d, probe_id, g, 1.0, nullptr);
      if (gap < least) {
        least = gap;
        nearest = mj_id2name(m, mjOBJ_GEOM, g);
      }
    }
    return least;
  };

  int shooters = 0;
  for (int n = 0; n < m->nnumeric; ++n) {
    const std::string numeric = mj_id2name(m, mjOBJ_NUMERIC, n);
    constexpr std::string_view kSuffix = "_shooter";
    if (!numeric.ends_with(kSuffix)) continue;
    const std::string motor =
        numeric.substr(0, numeric.size() - kSuffix.size());
    SCOPED_TRACE(motor);
    ++shooters;
    EXPECT_GE(mj_name2id(m, mjOBJ_ACTUATOR, motor.c_str()), 0);
    EXPECT_EQ(m->numeric_size[n], 2);
    const int inlet = mj_name2id(m, mjOBJ_SITE, (motor + "_inlet").c_str());
    ASSERT_GE(inlet, 0);
    EXPECT_EQ(m->site_type[inlet], mjGEOM_BOX);
    const int exit = mj_name2id(m, mjOBJ_SITE, (motor + "_exit").c_str());
    ASSERT_GE(exit, 0);
    mj_kinematics(m, d);
    std::array<mjtNum, 3> origin{};
    mju_copy3(origin.data(), At(d->site_xpos, 3, exit));
    const mjtNum* frame = At(d->site_xmat, 9, exit);
    const std::array<mjtNum, 3> axis = {frame[0], frame[3], frame[6]};
    for (int step = 0; step <= 60; ++step) {
      const mjtNum s = kExitCheckM * step / 60;
      std::array<mjtNum, 3> point{};
      for (int k = 0; k < 3; ++k) point[k] = origin[k] + s * axis[k];
      std::string nearest;
      EXPECT_GE(clearance(point.data(), nearest), -1e-9)
          << nearest << " is within a piece's radius " << s
          << " m along the launch axis";
    }
  }
  EXPECT_EQ(shooters, 1);

  std::size_t preloads = 0;
  for (int site = 0; site < m->nsite; ++site) {
    const std::string name = mj_id2name(m, mjOBJ_SITE, site);
    if (!name.starts_with("preload_")) continue;
    ++preloads;
    std::string nearest;
    EXPECT_GE(clearance(At(d->site_xpos, 3, site), nearest), -1e-9)
        << name << " overlaps " << nearest;
  }
  EXPECT_EQ(preloads, robot.preloads);
}

// REQ-DEV-41: each beam break looks where its parameter file points it: a
// small sphere at the middle of the beam the file gives (position, direction
// and cutoff, not the model's site) closes the plant's digital input of its
// name. RestsStillOnTheCarpetOnItsWheels holds it open without one.
TEST_P(RobotModelTest, BeamBreaksCloseOnAPieceInTheirPath) {
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  // The plant puts the root's origin at the start pose; a free root's own
  // authored height lifts it, and its beams, 2 mm.
  const double lift_m = robot.free_root ? 0.002 : 0.0;
  for (std::size_t i = 0; i < robot.beams.size(); ++i) {
    const Beam& beam = robot.beams[i];
    SCOPED_TRACE(std::string(beam.name));
    std::array<mjtNum, 3> middle{};
    for (int k = 0; k < 3; ++k) {
      middle[k] = beam.position_m[k] + beam.cutoff_m / 2 * beam.direction[k];
    }
    middle[2] += lift_m;
    std::unique_ptr<MujocoPlant> plant = Make(
        robot,
        TestField(std::string(robot.name) + "_" + std::string(beam.name),
                  "<body name=\"beam_probe\" pos=\"" + Xyz(middle.data()) +
                      "\"><geom type=\"sphere\" size=\"0.02\" contype=\"0\" "
                      "conaffinity=\"0\"/></body>"),
        motors);
    BindAll(*plant, robot, motors);
    const std::vector<PlantDrive> drives(motors.size());
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    EXPECT_TRUE(plant->input_closed(i));
  }
}

// The game pieces of a test field, one at each of the robot's preload sites.
std::string PreloadPieces(const Robot& robot) {
  const Alone alone = CompileAlone(robot);
  std::string pieces;
  for (std::size_t k = 0; k < robot.preloads; ++k) {
    const int site = mj_name2id(alone.model.get(), mjOBJ_SITE,
                                ("preload_" + std::to_string(k)).c_str());
    if (site < 0) throw std::runtime_error("no preload_" + std::to_string(k));
    std::array<mjtNum, 3> centre{};
    mju_copy3(centre.data(), At(alone.data->site_xpos, 3, site));
    pieces += "<body name=\"piece_" + std::to_string(k) + "\" pos=\"" +
              Xyz(centre.data()) +
              "\"><freejoint/><geom type=\"sphere\" size=\"0.075\" "
              "mass=\"0.215\" contype=\"2\" conaffinity=\"15\" "
              "friction=\"0.7 0.005 0.0001\" solref=\"0.02 1\" "
              "solimp=\"0.9 0.95 0.001\"/></body>\n";
  }
  return pieces;
}

// REQ-DEV-41, REQ-DEV-39: from preloads to launches on a generated model,
// with the real scripted shooter (MakeScriptedShooters, AddRules). Both
// examples keep only a single layer of pieces over the gate (see README.md
// "Hopper and feeder", pinned on a strictly single-layer floor hopper in
// SingleLayerHopperFeedsEveryPiece below). A game piece at every preload site;
// the flywheel at kFlywheelVolts
// from the start (about 34 rps); 2 s to settle and kHoldS more with the
// feeder's motor neutral, in which nothing launches; then the feeder at each
// of kFeedVolts, in which all eight launch within kFeedS. Each launched piece
// leaves along the exit's x axis and touches no robot geom before it first
// meets the carpet. Measured: the last launch comes 0.77 to 0.95 s after
// the feeder starts, so kFeedS leaves a margin of about 3 times.
TEST_P(RobotModelTest, HopperHoldsThenFeedsEveryPreloadToALaunch) {
  constexpr std::array<double, 3> kFeedVolts = {2.5, 4.0, 6.0};
  constexpr double kFlywheelVolts = 4.3;
  constexpr double kHoldS = 5.0;
  constexpr double kFeedS = 3.0;
  constexpr double kFlightS = 1.0;  // how long a launched piece is watched
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  const std::string field =
      TestField(std::string(robot.name) + "_feed", PreloadPieces(robot));
  const double stator_nm = 80.0 * kKt;  // the config's stator limit, 80 A
  for (const double volts : kFeedVolts) {
    SCOPED_TRACE(std::to_string(volts) + " V");
    std::unique_ptr<WorldRules> rules;  // outlives the plant it is in
    std::unique_ptr<MujocoPlant> plant = Make(robot, field, motors);
    BindAll(*plant, robot, motors);
    const mjModel* m = plant->model();
    const mjData* d = plant->data();
    rules = MakeScriptedShooters(*m);
    ASSERT_NE(rules, nullptr);
    plant->AddRules(*rules);
    const auto& shooters = static_cast<const ScriptedShooters&>(*rules);
    const int exit = mj_name2id(m, mjOBJ_SITE, "flywheel_exit");
    const int root = m->body_rootid[mj_name2id(m, mjOBJ_BODY, "chassis")];
    std::vector<int> bodies;
    for (std::size_t k = 0; k < robot.preloads; ++k) {
      bodies.push_back(
          mj_name2id(m, mjOBJ_BODY, ("piece_" + std::to_string(k)).c_str()));
    }

    std::vector<PlantDrive> drives(motors.size());
    drives[robot.flywheel] =
        PlantDrive{kFlywheelVolts, true, -stator_nm, stator_nm};
    ASSERT_TRUE(plant->Step(StepsFor(m, 2.0 + kHoldS), drives))
        << plant->failure();
    EXPECT_EQ(shooters.shots(), 0U) << "launched with the feeder stopped";

    drives[robot.feeder] = PlantDrive{volts, true, -stator_nm, stator_nm};
    std::vector<double> launched_s(bodies.size(), -1.0);
    std::vector<bool> flying(bodies.size(), false);
    double last_s = 0.0;
    const double dt_s = m->opt.timestep;
    const int steps = StepsFor(m, kFeedS + kFlightS);
    for (int step = 1; step <= steps; ++step) {
      const uint64_t before = shooters.shots();
      ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
      const double t = step * dt_s;
      // Contacts come from inside the step, before the rule moved a piece
      // to the exit: a piece launched in this step is watched from the next.
      for (int c = 0; c < d->ncon; ++c) {
        for (std::size_t k = 0; k < bodies.size(); ++k) {
          if (!flying[k]) continue;
          const int g1 = d->contact[c].geom[0];
          const int g2 = d->contact[c].geom[1];
          const int own = m->geom_bodyid[g1] == bodies[k]   ? g1
                          : m->geom_bodyid[g2] == bodies[k] ? g2
                                                            : -1;
          if (own < 0) continue;
          const int other = own == g1 ? g2 : g1;
          if (IsRobotGeom(m, other, root)) {
            ADD_FAILURE() << "launched piece " << k << " touches "
                          << mj_id2name(m, mjOBJ_GEOM, other) << " at " << t
                          << " s";
            flying[k] = false;
          } else if (m->geom_bodyid[other] == 0) {
            flying[k] = false;  // on the carpet
          }
        }
      }
      if (shooters.shots() > before) {
        // The launched piece sits at the exit, moving along its x axis.
        for (std::size_t k = 0; k < bodies.size(); ++k) {
          const mjtNum* centre = At(d->xpos, 3, bodies[k]);
          if (launched_s[k] >= 0.0 ||
              mju_dist3(centre, At(d->site_xpos, 3, exit)) > 1e-6) {
            continue;
          }
          launched_s[k] = t;
          last_s = t;
          flying[k] = true;
          const mjtNum* frame = At(d->site_xmat, 9, exit);
          const std::array<mjtNum, 3> axis = {frame[0], frame[3], frame[6]};
          const mjtNum* v =
              At(d->qvel, 1, m->jnt_dofadr[m->body_jntadr[bodies[k]]]);
          EXPECT_GT(mju_dot3(v, axis.data()) / mju_norm3(v), 0.999)
              << "piece " << k << " leaves off the exit's axis";
        }
      }
      for (std::size_t k = 0; k < bodies.size(); ++k) {
        if (flying[k] && t - launched_s[k] > kFlightS) flying[k] = false;
      }
    }
    std::size_t launched = 0;
    for (const double s : launched_s) launched += s >= 0.0 ? 1 : 0;
    EXPECT_EQ(shooters.shots(), robot.preloads);
    EXPECT_EQ(launched, robot.preloads);
    EXPECT_LE(last_s, kFeedS);
    std::cout << robot.name << " at " << volts << " V: last launch at "
              << last_s << " s of " << kFeedS << " s, flywheel "
              << d->qvel[m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT,
                                                  "flywheel_joint")]] /
                     (2 * std::numbers::pi)
              << " rps\n";
  }
}

// REQ-DEV-41: pins talOS/simulation/mujoco/robots/README.md ("Hopper and
// feeder"): "Only a single layer of pieces over the gate is promised to feed:
// a hopper that stacks pieces above the feeder roller can arch and stop
// feeding, and the generator does not refuse that layout."
// Six pieces placed in a single layer on the sloped floor (the two floor rows
// preload_0..5, with no upper layer pushing down and staggered +/-2 cm in y
// to break lateral symmetry) all sit below the feeder roller's underside and
// feed to six launches within kFeedS at each of README.md's feed voltages.
TEST_P(RobotModelTest, SingleLayerHopperFeedsEveryPiece) {
  constexpr std::size_t kFloorPieces = 6;
  constexpr std::array<double, 3> kFeedVolts = {2.5, 4.0, 6.0};
  constexpr double kFlywheelVolts = 4.3;
  constexpr double kFeedS = 3.0;
  constexpr double kStaggerYM = 0.02;
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  const Alone alone = CompileAlone(robot);
  const int roller_geom =
      mj_name2id(alone.model.get(), mjOBJ_GEOM, "feeder_roller_geom");
  ASSERT_GE(roller_geom, 0);
  const double roller_bottom_z = At(alone.data->geom_xpos, 3, roller_geom)[2] -
                                 At(alone.model->geom_size, 3, roller_geom)[0];
  std::string pieces;
  std::vector<std::array<mjtNum, 3>> centres;
  for (std::size_t k = 0; k < kFloorPieces; ++k) {
    const int site = mj_name2id(alone.model.get(), mjOBJ_SITE,
                                ("preload_" + std::to_string(k)).c_str());
    ASSERT_GE(site, 0);
    std::array<mjtNum, 3> centre{};
    mju_copy3(centre.data(), At(alone.data->site_xpos, 3, site));
    // Stagger row 1 (+y) and row 2 (-y) to avoid relying on exact symmetry.
    centre[1] += (k < 3 ? kStaggerYM : -kStaggerYM);
    // Gate-row pieces sit below the roller's underside, and no piece overlaps
    // another in plan view (strictly one layer, no stacking).
    if (k < 3) {
      ASSERT_LT(centre[2], roller_bottom_z)
          << "preload_" << k << " is above the gate roller";
    }
    for (std::size_t prev = 0; prev < centres.size(); ++prev) {
      ASSERT_GE(std::hypot(centre[0] - centres[prev][0],
                           centre[1] - centres[prev][1]),
                2.0 * kPieceRadiusM - 1e-3)
          << "preload_" << k << " is stacked over preload_" << prev;
    }
    centres.push_back(centre);
    pieces += "<body name=\"piece_" + std::to_string(k) + "\" pos=\"" +
              Xyz(centre.data()) +
              "\"><freejoint/><geom type=\"sphere\" size=\"0.075\" "
              "mass=\"0.215\" contype=\"2\" conaffinity=\"15\" "
              "friction=\"0.7 0.005 0.0001\" solref=\"0.02 1\" "
              "solimp=\"0.9 0.95 0.001\"/></body>\n";
  }
  const std::string field =
      TestField(std::string(robot.name) + "_single_layer", pieces);
  const double stator_nm = 80.0 * kKt;
  for (const double volts : kFeedVolts) {
    SCOPED_TRACE(std::to_string(volts) + " V");
    std::unique_ptr<WorldRules> rules;  // outlives the plant it is in
    std::unique_ptr<MujocoPlant> plant = Make(robot, field, motors);
    BindAll(*plant, robot, motors);
    rules = MakeScriptedShooters(*plant->model());
    ASSERT_NE(rules, nullptr);
    plant->AddRules(*rules);
    const auto& shooters = static_cast<const ScriptedShooters&>(*rules);
    std::vector<PlantDrive> drives(motors.size());
    drives[robot.flywheel] =
        PlantDrive{kFlywheelVolts, true, -stator_nm, stator_nm};
    // Settle on the sloped floor for 1 s with the feeder stopped.
    ASSERT_TRUE(plant->Step(StepsFor(plant->model(), 1.0), drives))
        << plant->failure();
    EXPECT_EQ(shooters.shots(), 0U);
    drives[robot.feeder] = PlantDrive{volts, true, -stator_nm, stator_nm};
    ASSERT_TRUE(plant->Step(StepsFor(plant->model(), kFeedS), drives))
        << plant->failure();
    EXPECT_EQ(shooters.shots(), kFloorPieces);
  }
}

bool InsideSiteBox(const mjModel* m, const mjData* d, int site,
                   const mjtNum* point) {
  const mjtNum* origin = At(d->site_xpos, 3, site);
  const mjtNum* rotation = At(d->site_xmat, 9, site);
  const mjtNum* half = At(m->site_size, 3, site);
  const std::array<mjtNum, 3> delta = {
      point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
  for (int k = 0; k < 3; ++k) {
    const mjtNum local = rotation[k] * delta[0] + rotation[3 + k] * delta[1] +
                         rotation[6 + k] * delta[2];
    if (!(std::fabs(local) <= half[k])) return false;
  }
  return true;
}

// REQ-DEV-41, REQ-DEV-39: a piece held in the pocket for 0.5 s by the real
// scripted shooter (exit blocked while the flywheel spins at kFlywheelVolts)
// while the feeder keeps running at any feed voltage README.md states (2.5, 4,
// 6 V, plus 12 V stall) stays inside the pocket rather than riding up the back
// wall and leaving out the top, and launches as soon as the exit clears.
TEST_P(RobotModelTest, HeldPieceStaysInThePocketForHalfASecond) {
  constexpr std::array<double, 4> kFeedVolts = {2.5, 4.0, 6.0, 12.0};
  constexpr double kFlywheelVolts = 4.3;
  constexpr double kEnterTimeoutS = 2.0;
  constexpr double kHoldInPocketS = 0.5;
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  const Alone alone = CompileAlone(robot);
  const int site = mj_name2id(alone.model.get(), mjOBJ_SITE, "preload_4");
  const int exit_site =
      mj_name2id(alone.model.get(), mjOBJ_SITE, "flywheel_exit");
  ASSERT_GE(site, 0);
  ASSERT_GE(exit_site, 0);
  std::array<mjtNum, 3> start{};
  std::array<mjtNum, 3> exit_pos{};
  mju_copy3(start.data(), At(alone.data->site_xpos, 3, site));
  mju_copy3(exit_pos.data(), At(alone.data->site_xpos, 3, exit_site));
  const std::string bodies =
      "<body name=\"piece_0\" pos=\"" + Xyz(start.data()) +
      "\"><freejoint/><geom type=\"sphere\" size=\"0.075\" mass=\"0.215\" "
      "contype=\"2\" conaffinity=\"15\" friction=\"0.7 0.005 0.0001\" "
      "solref=\"0.02 1\" solimp=\"0.9 0.95 0.001\"/></body>\n"
      "<body name=\"exit_blocker\" mocap=\"true\" pos=\"" +
      Xyz(exit_pos.data()) +
      "\"><geom type=\"box\" size=\"0.05 0.05 0.05\" contype=\"1\" "
      "conaffinity=\"2\"/></body>\n";
  const std::string field =
      TestField(std::string(robot.name) + "_pocket_hold", bodies);
  const double stator_nm = 80.0 * kKt;
  for (const double volts : kFeedVolts) {
    SCOPED_TRACE(std::to_string(volts) + " V");
    std::unique_ptr<WorldRules> rules;  // outlives the plant it is in
    std::unique_ptr<MujocoPlant> plant = Make(robot, field, motors);
    BindAll(*plant, robot, motors);
    const mjModel* m = plant->model();
    mjData* d = const_cast<mjData*>(plant->data());
    rules = MakeScriptedShooters(*m);
    ASSERT_NE(rules, nullptr);
    plant->AddRules(*rules);
    const auto& shooters = static_cast<const ScriptedShooters&>(*rules);
    const int inlet = mj_name2id(m, mjOBJ_SITE, "flywheel_inlet");
    ASSERT_GE(inlet, 0);
    const int body = mj_name2id(m, mjOBJ_BODY, "piece_0");
    ASSERT_GE(body, 0);
    std::vector<PlantDrive> drives(motors.size());
    // Spin the flywheel and the feeder immediately while exit_blocker holds
    // the piece in the inlet once it arrives from up the hopper.
    drives[robot.flywheel] =
        PlantDrive{kFlywheelVolts, true, -stator_nm, stator_nm};
    drives[robot.feeder] = PlantDrive{volts, true, -stator_nm, stator_nm};
    double entered_s = -1.0;
    const double dt_s = m->opt.timestep;
    const int enter_steps = StepsFor(m, kEnterTimeoutS);
    for (int step = 1; step <= enter_steps && entered_s < 0.0; ++step) {
      ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
      if (InsideSiteBox(m, d, inlet, At(d->xpos, 3, body))) {
        entered_s = step * dt_s;
      }
    }
    ASSERT_GE(entered_s, 0.0) << "piece did not enter the pocket";
    double max_z = At(d->xpos, 3, body)[2];
    const int hold_steps = StepsFor(m, kHoldInPocketS);
    for (int step = 1; step <= hold_steps; ++step) {
      ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
      const mjtNum* pos = At(d->xpos, 3, body);
      max_z = std::max(max_z, pos[2]);
      const bool in_inlet = InsideSiteBox(m, d, inlet, pos);
      EXPECT_TRUE(in_inlet) << "piece left the pocket after " << step * dt_s
                            << " s of hold at " << Xyz(pos);
      if (!in_inlet) break;
    }
    EXPECT_EQ(shooters.shots(), 0U);
    EXPECT_GT(shooters.blocked_exits(), 0U);
    // Clear the exit blocker: the held piece launches on the next step.
    d->mocap_pos[2] = 5.0;
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    EXPECT_EQ(shooters.shots(), 1U)
        << "held piece did not launch when the exit cleared";
    std::cout << robot.name << " at " << volts << " V: entered at " << entered_s
              << " s, max z " << max_z << " m\n";
  }
}

// The pieces of `robot` (named piece_N) outside the swerve example's hopper:
// between its floor's front edge and the feeder, between its walls, below
// their top, in the chassis frame.
std::string OutsideTheHopper(const mjModel* m, const mjData* d,
                             const Robot& robot) {
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  std::string outside;
  for (std::size_t k = 0; k < robot.preloads; ++k) {
    const int body =
        mj_name2id(m, mjOBJ_BODY, ("piece_" + std::to_string(k)).c_str());
    std::array<mjtNum, 3> offset{};
    mju_sub3(offset.data(), At(d->xpos, 3, body), At(d->xpos, 3, chassis));
    std::array<mjtNum, 3> local{};
    mju_mulMatTVec3(local.data(), At(d->xmat, 9, chassis), offset.data());
    if (!(local[0] > -0.12 && local[0] < 0.33 && std::abs(local[1]) < 0.28 &&
          local[2] > 0.0 && local[2] < 0.52)) {
      outside += " piece " + std::to_string(k) + " at " + Xyz(local.data());
    }
  }
  return outside;
}

// REQ-DEV-41: the swerve example keeps its preloads through a stop at up to
// 8 m/s^2. Each drive motor's torque is limited to a quarter of the robot's
// weight times kDecelerationMPerS2 at the wheel (rotor torque = that / G),
// so its deceleration is bounded by that limit, not by traction: driven
// forward at 12 V to kSpeedMPerS, then reverse at 12 V until it stops, then
// 1 s on the brake, all eight pieces are still in the hopper. Measured:
// mean deceleration 6.9 m/s^2; over 25 ms it peaks at 9.8 m/s^2 as the
// torque reverses.
TEST(RobotModelSwerveTest,
     StopWithDriveTorqueCappedFor8MPerS2KeepsThePreloads) {
  constexpr double kSpeedMPerS = 4.0;
  constexpr double kDecelerationMPerS2 = 8.0;
  constexpr double kRobotMassKg = 60.0 + 8 * 0.215;
  constexpr double kWheelRadiusM = 0.0508;
  constexpr double kDriveGear = 6.75;
  const Robot& robot = Robots()[0];
  ASSERT_STREQ(robot.name, "swerve_robot");
  const std::vector<PlantMotor> motors = Motors(robot);
  std::unique_ptr<MujocoPlant> plant =
      Make(robot, TestField("brake", PreloadPieces(robot)), motors);
  BindAll(*plant, robot, motors);
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const double dt_s = m->opt.timestep;
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  ASSERT_TRUE(plant->Step(StepsFor(m, 2.0), drives)) << plant->failure();
  const double rotor_nm =
      kRobotMassKg * kDecelerationMPerS2 / 4 * kWheelRadiusM / kDriveGear;
  auto drive = [&](double volts) {
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (std::string_view(motors[i].name).ends_with("_drive")) {
        drives[i] = PlantDrive{volts, true, -rotor_nm, rotor_nm};
      }
    }
  };
  auto speed = [&] {
    std::array<mjtNum, 6> velocity{};
    mj_objectVelocity(m, d, mjOBJ_BODY, chassis, velocity.data(), 0);
    return velocity[3];
  };
  drive(12.0);
  const int max_phase_steps = StepsFor(m, 5.0);
  for (int step = 0; step < max_phase_steps && speed() < kSpeedMPerS; ++step) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
  }
  ASSERT_GE(speed(), kSpeedMPerS);
  const double from = speed();
  drive(-12.0);
  std::vector<double> speeds = {from};
  while (static_cast<int>(speeds.size()) < max_phase_steps && speed() > 0.0) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    speeds.push_back(speed());
  }
  const std::size_t window = static_cast<std::size_t>(StepsFor(m, 0.025));
  double peak = 0.0;
  for (std::size_t i = window; i < speeds.size(); ++i) {
    peak = std::max(peak, (speeds[i - window] - speeds[i]) /
                              (static_cast<double>(window) * dt_s));
  }
  drive(0.0);
  ASSERT_TRUE(plant->Step(StepsFor(m, 1.0), drives)) << plant->failure();
  std::cout << "stopped from " << from << " m/s: mean "
            << from / (static_cast<double>(speeds.size() - 1) * dt_s)
            << " m/s^2, peak over " << "25 ms " << peak << " m/s^2\n";
  EXPECT_EQ(OutsideTheHopper(m, d, robot), "");
}

// REQ-DEV-41: tilted 15 degrees nose down (gravity turned, the chassis held
// still), the swerve example keeps its preloads for 3 s.
TEST(RobotModelSwerveTest, NoseDownTiltKeepsThePreloads) {
  const Robot& robot = Robots()[0];
  ASSERT_STREQ(robot.name, "swerve_robot");
  const std::vector<PlantMotor> motors = Motors(robot);
  const double tilt = 15.0 * std::numbers::pi / 180.0;
  std::string field = TestField("tilt", PreloadPieces(robot));
  {
    std::ifstream in(field);
    std::string text((std::istreambuf_iterator<char>(in)),
                     std::istreambuf_iterator<char>());
    text.replace(text.find("<worldbody>"), 0,
                 "<option gravity=\"" + std::to_string(9.81 * std::sin(tilt)) +
                     " 0 " + std::to_string(-9.81 * std::cos(tilt)) + "\"/>");
    std::ofstream(field) << text;
  }
  std::unique_ptr<MujocoPlant> plant = Make(robot, field, motors);
  BindAll(*plant, robot, motors);
  const mjModel* m = plant->model();
  // The world as the test holds it between Steps (the plant's accessors are
  // const): the chassis's free joint stays still.
  mjData* d = const_cast<mjData*>(plant->data());
  const int dof =
      m->jnt_dofadr[m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "chassis")]];
  const std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  const int tilt_steps = StepsFor(m, 3.0);
  for (int step = 0; step < tilt_steps; ++step) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    mju_zero(At(d->qvel, 1, dof), 6);
  }
  EXPECT_EQ(OutsideTheHopper(m, d, robot), "");
}

// The heading of a body's +x axis in the world's x-y plane, CCW+ from above.
double Heading(const mjData* d, int body) {
  const mjtNum* frame = At(d->xmat, 9, body);
  return std::atan2(frame[3], frame[0]);
}

// REQ-DEV-41: a positive steer motor turns its module counter-clockwise seen
// from above, the convention the drivetrain code steers by: a module's
// azimuth is CCW+ from robot forward (talOS/msgs/geometry.fbs
// SwerveModulePosition) and OptimizeSwerveModule's steer_delta_rad is added
// to the steer motor's measured angle (talOS/geometry/swerve_module.h). On
// the flat carpet, every other motor neutral with back-EMF, kSteerVolts on
// one steer motor for kSteerSteps: its rotor's position rises, and its
// module's +x axis (the wheel's rolling direction at steer 0), read from the
// bodies' world orientation and not from the joint, turns CCW relative to the
// chassis's by more than kTurnRad (measured: 0.72 rad).
TEST(RobotModelSwerveTest, PositiveSteerTurnsTheModuleCounterClockwise) {
  constexpr double kSteerVolts = 2.0;
  constexpr double kSteerDurationS = 0.1;
  constexpr double kTurnRad = 0.1;
  const Robot& robot = Robots()[0];
  ASSERT_STREQ(robot.name, "swerve_robot");
  const std::vector<PlantMotor> motors = Motors(robot);
  std::unique_ptr<MujocoPlant> plant = Make(robot, "", motors);
  BindAll(*plant, robot, motors);
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const int steer_steps = StepsFor(m, kSteerDurationS);
  std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
  for (const std::string_view module : {"front_left", "back_right"}) {
    SCOPED_TRACE(std::string(module));
    std::size_t steer = motors.size();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (motors[i].name == std::string(module) + "_steer") steer = i;
    }
    ASSERT_LT(steer, motors.size());
    const int body =
        mj_name2id(m, mjOBJ_BODY, (std::string(module) + "_module").c_str());
    const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
    ASSERT_GE(body, 0);
    auto relative = [&] {
      return std::remainder(Heading(d, body) - Heading(d, chassis),
                            2 * std::numbers::pi);
    };
    const double from_rad = relative();
    const double from_rot = plant->rotor(steer).position_rot;
    drives[steer] = PlantDrive{kSteerVolts, true};
    ASSERT_TRUE(plant->Step(steer_steps, drives)) << plant->failure();
    drives[steer] = PlantDrive{0.0, true};
    EXPECT_GT(plant->rotor(steer).position_rot, from_rot);
    const double turned_rad = relative() - from_rad;
    EXPECT_GT(turned_rad, kTurnRad);
    std::cout << module << " turned " << turned_rad << " rad in "
              << kSteerDurationS << " s at " << kSteerVolts << " V\n";
  }
}

// REQ-DEV-53, REQ-CONTRACT-38: coaxial swerve bevel couple_ratio uses CTRE
// rotor-space units (drive-rotor rotations per module rotation with wheel
// held, signed; frc/kinematics/geometry.h). Steering a module +0.25 rot on
// carpet with couple_ratio = 3.571 and G_drive = 6.75 moves the raw drive
// reading positively by +(couple_ratio / G_drive) * steer_rot while
// WheelFromDrive(drive_rot, steer_rot, couple_ratio / G_drive) wheel travel
// stays below 1 mm.
TEST(RobotModelSwerveTest, CoaxialCoupleRatioMatchesWheelFromDriveOnCarpet) {
  constexpr double kDriveGear = 6.75;
  constexpr double kSteerGear = 12.8;
  constexpr double kCoupleRatio = 3.571;
  constexpr double kWheelRadiusM = 0.0508;
  constexpr double kTargetSteerRot = 0.25;
  constexpr double kSteerVolts = 0.8;
  constexpr double kMaxSteerTimeS = 1.5;
  constexpr double kSettleTimeS = 0.1;
  constexpr double kMaxWheelTravelM = 0.001;  // 1 mm ceiling
  constexpr double kMinRawCoupledDriveRot = 0.10;
  constexpr double kIdentityTolRot = 1e-6;
  constexpr double kTwoPi = 2.0 * std::numbers::pi;

  const Robot& robot = Robots()[0];
  ASSERT_STREQ(robot.name, "swerve_robot");
  const std::vector<PlantMotor> motors = Motors(robot);
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.robot_xml = Runfile("COUPLED_SWERVE_ROBOT_XML");
  std::unique_ptr<MujocoPlant> plant = MakePlant(model, motors);
  ASSERT_NE(plant, nullptr);
  BindAll(*plant, robot, motors);

  std::size_t fl_drive = motors.size();
  std::size_t fl_steer = motors.size();
  for (std::size_t i = 0; i < motors.size(); ++i) {
    if (motors[i].name == "front_left_drive") fl_drive = i;
    if (motors[i].name == "front_left_steer") fl_steer = i;
  }
  ASSERT_LT(fl_drive, motors.size());
  ASSERT_LT(fl_steer, motors.size());

  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const int drive_joint = mj_name2id(m, mjOBJ_JOINT, "front_left_drive_joint");
  ASSERT_GE(drive_joint, 0);
  const int drive_qpos_adr = m->jnt_qposadr[drive_joint];

  // Rest on carpet with all other modules braked so the chassis is anchored;
  // leave front_left_drive coasting (unpowered) so carpet holds the wheel
  // while front_left_steer turns +0.25 rot.
  std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  ASSERT_TRUE(plant->Step(StepsFor(m, kSettleTimeS), drives))
      << plant->failure();

  const double start_drive_mech_rot =
      plant->rotor(fl_drive).position_rot / kDriveGear;
  const double start_steer_mech_rot =
      plant->rotor(fl_steer).position_rot / kSteerGear;
  const double start_wheel_joint_rot = d->qpos[drive_qpos_adr] / kTwoPi;

  drives[fl_drive] = PlantDrive{0.0, false};
  drives[fl_steer] = PlantDrive{kSteerVolts, true};
  const int max_steps = StepsFor(m, kMaxSteerTimeS);
  for (int step = 0; step < max_steps; ++step) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    const double steered_rot =
        plant->rotor(fl_steer).position_rot / kSteerGear - start_steer_mech_rot;
    if (steered_rot >= kTargetSteerRot) break;
  }
  drives[fl_steer] = PlantDrive{0.0, true};
  ASSERT_TRUE(plant->Step(StepsFor(m, kSettleTimeS), drives))
      << plant->failure();

  const double drive_mech_rot =
      plant->rotor(fl_drive).position_rot / kDriveGear - start_drive_mech_rot;
  const double steer_mech_rot =
      plant->rotor(fl_steer).position_rot / kSteerGear - start_steer_mech_rot;
  const double wheel_joint_rot =
      d->qpos[drive_qpos_adr] / kTwoPi - start_wheel_joint_rot;
  const double drive_per_steer_rot = kCoupleRatio / kDriveGear;
  // Exact frc/kinematics/swerve.h WheelFromDrive formula:
  const double wheel_from_drive_rot =
      drive_mech_rot - drive_per_steer_rot * steer_mech_rot;
  const double wheel_travel_m = wheel_from_drive_rot * kTwoPi * kWheelRadiusM;

  EXPECT_GE(steer_mech_rot, kTargetSteerRot);
  EXPECT_GT(drive_mech_rot, kMinRawCoupledDriveRot)
      << "raw drive reading must move positively with positive steer";
  EXPECT_NEAR(wheel_from_drive_rot, wheel_joint_rot, kIdentityTolRot);
  EXPECT_LT(std::abs(wheel_travel_m), kMaxWheelTravelM)
      << "WheelFromDrive travel = " << wheel_travel_m
      << " m (drive_mech_rot=" << drive_mech_rot
      << ", steer_mech_rot=" << steer_mech_rot << ")";
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning " << w;
  }
}

// REQ-DEV-41: the swerve example passes under the test arena's overhead
// clearance bar (bottom z = 0.565 m). Placed 1.4 m before the bar, centred in
// its opening, it drives straight at kDriveVolts and within kDriveS its back
// bumper is beyond the bar, the robot having touched only its carpet: a start
// inside a field element would throw it past the bar without driving there.
TEST(RobotModelFieldTest, SwerveRobotPassesUnderAnOverheadClearance) {
  constexpr double kDriveVolts = 6.0;
  constexpr double kDriveS = 3.0;
  constexpr double kBarXM = 3.4;  // arena.xml overhead_bar
  constexpr double kBarYM = 3.36;
  constexpr double kBarFarXM = kBarXM + 0.08;
  constexpr double kStartXM = kBarXM - 1.4;
  constexpr double kBackBumperM = 0.34925 + 0.085;
  const Robot& robot = Robots()[0];
  ASSERT_STREQ(robot.name, "swerve_robot");
  const std::vector<PlantMotor> motors = Motors(robot);
  std::unique_ptr<MujocoPlant> plant =
      Make(robot, Runfile("FIELD_XML"), motors, kStartXM, kBarYM);
  BindAll(*plant, robot, motors);
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  const int root = m->body_rootid[chassis];
  std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  for (std::size_t i = 0; i < motors.size(); ++i) {
    if (std::string_view(motors[i].name).ends_with("_drive")) {
      drives[i].volts = kDriveVolts;
    }
  }
  double t = 0.0;
  const double dt_s = m->opt.timestep;
  for (; t < kDriveS && At(d->xpos, 3, chassis)[0] - kBackBumperM <= kBarFarXM;
       t += dt_s) {
    ASSERT_TRUE(plant->Step(1, drives)) << plant->failure();
    for (int c = 0; c < d->ncon; ++c) {
      const int g1 = d->contact[c].geom[0];
      const int g2 = d->contact[c].geom[1];
      for (const auto& [own, other] : {std::pair{g1, g2}, std::pair{g2, g1}}) {
        const char* name = mj_id2name(m, mjOBJ_GEOM, other);
        if (!IsRobotGeom(m, own, root) || IsRobotGeom(m, other, root)) {
          continue;
        }
        const std::string_view touched = name == nullptr ? "unnamed" : name;
        ASSERT_EQ(touched, "carpet_robot")
            << "robot geom " << own << " touches it at " << t << " s";
      }
    }
  }
  EXPECT_GT(At(d->xpos, 3, chassis)[0] - kBackBumperM, kBarFarXM)
      << "after " << t << " s";
  std::cout << "under the overhead bar in " << t << " s\n";
}

// REQ-DEV-41: on the flat carpet with no drive, 2 s from its authored pose
// the chassis is still (below 1e-3 m/s and 1e-3 rad/s, within 1 mm of where
// it started in x and y), MuJoCo warned nothing, its beam breaks read open,
// and only its wheels touch anything, each of them the robot carpet. Every
// mechanism joint stays below kResidualRadPerS (Newton + belted secondary
// roller armature/damping brings swerve_robot residual down to ~3.6e-7 rad/s
// and shooter_rig to ~2.4e-13 rad/s, keeping any spurious contact force from
// hiding inside the tolerance).
TEST_P(RobotModelTest, RestsStillOnTheCarpetOnItsWheels) {
  const Robot& robot = GetParam();
  const std::vector<PlantMotor> motors = Motors(robot);
  std::unique_ptr<MujocoPlant> plant = Make(robot, "", motors);
  BindAll(*plant, robot, motors);
  const std::vector<PlantDrive> drives(motors.size());
  ASSERT_TRUE(plant->Step(StepsFor(plant->model(), 2.0), drives))
      << plant->failure();

  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning " << w;
  }
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  std::array<mjtNum, 6> velocity{};  // angular, then linear; world frame
  mj_objectVelocity(m, d, mjOBJ_BODY, chassis, velocity.data(), 0);
  EXPECT_LT(mju_norm3(velocity.data() + 3), 1e-3) << "m/s";
  EXPECT_LT(mju_norm3(velocity.data()), 1e-3) << "rad/s";
  const mjtNum* position = At(d->xpos, 3, chassis);
  EXPECT_LT(std::hypot(position[0], position[1]), 1e-3);
  constexpr double kResidualRadPerS = 1e-5;
  double residual = 0.0;
  for (int dof = robot.free_root ? 6 : 0; dof < m->nv; ++dof) {
    residual = std::max(residual, std::abs(d->qvel[dof]));
  }
  EXPECT_LT(residual, kResidualRadPerS);
  std::cout << robot.name << ": mechanism residual " << residual << " rad/s\n";
  for (std::size_t i = 0; i < robot.beams.size(); ++i) {
    EXPECT_FALSE(plant->input_closed(i))
        << robot.beams[i].name << " reads closed";
  }

  const int root = m->body_rootid[chassis];
  const int carpet = mj_name2id(m, mjOBJ_GEOM, "carpet_robot");
  std::vector<int> wheel_contacts(m->ngeom, 0);
  for (int c = 0; c < d->ncon; ++c) {
    const int g1 = d->contact[c].geom[0];
    const int g2 = d->contact[c].geom[1];
    if (!IsRobotGeom(m, g1, root) && !IsRobotGeom(m, g2, root)) continue;
    const int own = IsRobotGeom(m, g1, root) ? g1 : g2;
    const int other = own == g1 ? g2 : g1;
    const std::string name = mj_id2name(m, mjOBJ_GEOM, own);
    EXPECT_TRUE(name.ends_with("_wheel_geom") && other == carpet)
        << name << " touches "
        << (mj_id2name(m, mjOBJ_GEOM, other) ? mj_id2name(m, mjOBJ_GEOM, other)
                                             : "?");
    ++wheel_contacts[own];
  }
  int wheels = 0;
  for (int g = 0; g < m->ngeom; ++g) {
    const char* name = mj_id2name(m, mjOBJ_GEOM, g);
    if (name == nullptr || !std::string_view(name).ends_with("_wheel_geom")) {
      continue;
    }
    ++wheels;
    EXPECT_GT(wheel_contacts[g], 0) << name << " is off the carpet";
  }
  EXPECT_EQ(wheels, robot.free_root ? 4 : 0);
}

std::vector<PlantMotor> ClimberRobotMotors() {
  constexpr double kDriveGear = 6.75;
  constexpr double kSteerGear = 12.8;
  constexpr double kClimberGear = 20.0;
  return {
      PlantMotor{"front_left_drive", kDriveGear, kKt, kKe, kR, kBm},
      PlantMotor{"front_left_steer", kSteerGear, kKt, kKe, kR, kBm},
      PlantMotor{"front_right_drive", kDriveGear, kKt, kKe, kR, kBm},
      PlantMotor{"front_right_steer", kSteerGear, kKt, kKe, kR, kBm},
      PlantMotor{"back_left_drive", kDriveGear, kKt, kKe, kR, kBm},
      PlantMotor{"back_left_steer", kSteerGear, kKt, kKe, kR, kBm},
      PlantMotor{"back_right_drive", kDriveGear, kKt, kKe, kR, kBm},
      PlantMotor{"back_right_steer", kSteerGear, kKt, kKe, kR, kBm},
      PlantMotor{"climber", kClimberGear, kKt, kKe, kR, kBm},
  };
}

// REQ-DEV-41, REQ-DEV-53: a generated robot with [climber] compiles cleanly in
// MujocoPlant, binds its winch actuator with the expected non-light reflected
// inertia, telescopes up to its stroke range limit under positive voltage, and
// retracts back down to its lower limit under negative voltage with finite
// states and zero MuJoCo warnings.
TEST(RobotModelClimberTest, TelescopesUpToStrokeLimitAndRetractsCleanly) {
  constexpr double kClimberGear = 20.0;
  constexpr double kSpoolRadiusM = 0.025;
  constexpr double kCarriageMassKg = 2.0;
  constexpr double kStrokeM = 0.85;
  constexpr double kExtendVolts = 10.0;
  constexpr double kStatorLimitA = 80.0;
  constexpr double kSettleS = 0.2;
  constexpr double kStrokeS = 2.0;
  constexpr double kLimitTolM = 0.015;
  constexpr double kFreeChassisFraction = 1e-2;
  constexpr double kRotorRotTol = 1e-6;

  InstallMujocoProcessHandlers();
  const std::vector<PlantMotor> motors = ClimberRobotMotors();
  const std::size_t climber_idx = motors.size() - 1;
  PlantModel model;
  model.robot_xml = Runfile("CLIMBER_ROBOT_XML");
  std::unique_ptr<MujocoPlant> plant = MakePlant(model, motors);
  ASSERT_NE(plant, nullptr);

  std::unique_ptr<bool[]> owned(new bool[motors.size()]());
  ConfigError error;
  ASSERT_TRUE(plant->Bind(motors, {},
                          std::span<bool>(owned.get(), motors.size()), error))
      << FormatConfigError(error);
  for (std::size_t i = 0; i < motors.size(); ++i) {
    EXPECT_TRUE(owned[i]) << motors[i].name << " has no actuator";
  }

  // Drum-side reflected inertia: r_spool^2 * m_carriage + G^2 * J_rotor.
  const double expected_j_act_kg_m2 =
      kSpoolRadiusM * kSpoolRadiusM * kCarriageMassKg +
      kClimberGear * kClimberGear * kRotorKgM2;
  bool found_climber_binding = false;
  for (const MujocoPlant::Binding& binding : plant->bindings()) {
    EXPECT_FALSE(binding.light) << motors[binding.motor].name;
    if (binding.motor == climber_idx) {
      found_climber_binding = true;
      EXPECT_LE(binding.inertia_kg_m2, expected_j_act_kg_m2 * (1.0 + 1e-6));
      EXPECT_GE(binding.inertia_kg_m2,
                expected_j_act_kg_m2 * (1.0 - kFreeChassisFraction));
      EXPECT_NEAR(binding.rotor_inertia_kg_m2,
                  binding.inertia_kg_m2 / (kClimberGear * kClimberGear),
                  1e-12 * binding.inertia_kg_m2);
    }
  }
  ASSERT_TRUE(found_climber_binding);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  const int joint = mj_name2id(m, mjOBJ_JOINT, "climber_joint");
  const int carriage = mj_name2id(m, mjOBJ_BODY, "climber_carriage");
  ASSERT_GE(joint, 0);
  ASSERT_GE(carriage, 0);
  const int qpos_adr = m->jnt_qposadr[joint];

  std::vector<PlantDrive> drives(motors.size(), PlantDrive{0.0, true});
  ASSERT_TRUE(plant->Step(StepsFor(m, kSettleS), drives)) << plant->failure();
  const double start_q_m = d->qpos[qpos_adr];
  const double start_z_m = At(d->xpos, 3, carriage)[2];
  ASSERT_TRUE(std::isfinite(start_q_m));
  ASSERT_TRUE(std::isfinite(start_z_m));
  EXPECT_NEAR(start_q_m, 0.0, kLimitTolM);

  const double stator_nm = kStatorLimitA * kKt;
  drives[climber_idx] = PlantDrive{kExtendVolts, true, -stator_nm, stator_nm};
  ASSERT_TRUE(plant->Step(StepsFor(m, kStrokeS), drives)) << plant->failure();
  const double extended_q_m = d->qpos[qpos_adr];
  const double extended_z_m = At(d->xpos, 3, carriage)[2];
  EXPECT_TRUE(std::isfinite(extended_q_m));
  EXPECT_TRUE(std::isfinite(extended_z_m));
  EXPECT_NEAR(extended_q_m, kStrokeM, kLimitTolM);
  EXPECT_NEAR(extended_z_m - start_z_m, kStrokeM, kLimitTolM);
  const double expected_rot =
      kClimberGear * (extended_q_m / kSpoolRadiusM) / (2.0 * std::numbers::pi);
  EXPECT_NEAR(plant->rotor(climber_idx).position_rot, expected_rot,
              kRotorRotTol * std::max(1.0, std::abs(expected_rot)));

  drives[climber_idx] = PlantDrive{-kExtendVolts, true, -stator_nm, stator_nm};
  ASSERT_TRUE(plant->Step(StepsFor(m, kStrokeS), drives)) << plant->failure();
  const double retracted_q_m = d->qpos[qpos_adr];
  const double retracted_z_m = At(d->xpos, 3, carriage)[2];
  EXPECT_TRUE(std::isfinite(retracted_q_m));
  EXPECT_TRUE(std::isfinite(retracted_z_m));
  EXPECT_NEAR(retracted_q_m, 0.0, kLimitTolM);
  EXPECT_NEAR(retracted_z_m, start_z_m, kLimitTolM);

  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning " << w;
  }
}

// REQ-DEV-41, REQ-DEV-54: IsRayClear with ignore_body_id = robot_root_body()
// skips child mechanism bodies (such as climber_carriage) so a chassis camera
// is not self-occluded by its own climber, while still reporting static field
// obstacles behind that child body.
TEST(RobotModelClimberTest, VisionRayIgnoresClimberChildBodyButSeesWallBehind) {
  constexpr double kBackingClearanceM = 0.02;
  InstallMujocoProcessHandlers();
  const std::vector<PlantMotor> motors = ClimberRobotMotors();
  const std::string field = TestField(
      "climber_vision_ray",
      "<geom name=\"rear_wall\" type=\"box\" pos=\"-2.5 0.0 0.35\" "
      "size=\"0.1 0.5 0.5\" contype=\"1\" conaffinity=\"0\" group=\"0\"/>\n");
  PlantModel model;
  model.field_xml = field;
  model.robot_xml = Runfile("CLIMBER_ROBOT_XML");
  std::unique_ptr<MujocoPlant> plant = MakePlant(model, motors);
  ASSERT_NE(plant, nullptr);
  const int root = plant->robot_root_body();

  // Origin at (-0.10, 0.0, 0.35) is clear of chassis geoms and directly in
  // front of climber_mast at x = -0.25, looking rearward toward rear_wall at
  // x in [-2.6, -2.4].
  const double cam[3] = {-0.10, 0.0, 0.35};
  const double before_wall[3] = {-1.50, 0.0, 0.35};
  const double behind_wall[3] = {-3.50, 0.0, 0.35};
  EXPECT_FALSE(plant->IsRayClear(cam, before_wall, kBackingClearanceM, -1));
  EXPECT_TRUE(plant->IsRayClear(cam, before_wall, kBackingClearanceM, root));
  EXPECT_FALSE(plant->IsRayClear(cam, behind_wall, kBackingClearanceM, root));
}

INSTANTIATE_TEST_SUITE_P(Examples, RobotModelTest,
                         ::testing::ValuesIn(Robots()),
                         [](const ::testing::TestParamInfo<Robot>& info) {
                           return std::string(info.param.name);
                         });

}  // namespace
}  // namespace talos::simulation::mujoco
