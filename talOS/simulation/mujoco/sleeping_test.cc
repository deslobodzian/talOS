// MuJoCo's sleeping on the synthetic test arena through MujocoPlant
// (REQ-DEV-37), as [simulation.mujoco] sleeping = true asks for it: resting
// game pieces fall asleep, no robot tree does (a free root's, or a welded
// root's passive child), and a sleeping piece the robot strikes wakes and
// moves. Asleep is MuJoCo's own state (mjData::tree_asleep), never a
// wall-clock time.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

std::string FieldXml() {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv("FIELD_XML");
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", FIELD_XML unset");
  }
  return runfiles->Rlocation(path);
}

// A free-root box robot with the robot collision bits and no actuator, so
// MuJoCo alone would let it sleep at rest; 30 kg, 0.6 m square.
constexpr const char* kRobot = R"(<mujoco><compiler angle="radian"/>
<default><geom contype="4" conaffinity="21"/></default>
<worldbody>
  <body name="box" pos="0 0 0.06">
    <freejoint name="box_root" align="false"/>
    <geom name="box_shell" type="box" size="0.3 0.3 0.05" mass="30"/>
  </body>
</worldbody></mujoco>)";

// The arena's reserve row (arena/arena.xml): piece_08 to piece_15 on the
// carpet outside the field at y = -2.0 m, from x = 1.0 m, 0.2 m apart.
constexpr int kFirstReserve = 8;
constexpr int kPieces = 16;
constexpr int kStruck = 15;  // at x = 2.4 m

int PieceBody(const mjModel* m, int k) {
  std::array<char, 16> name{};
  std::snprintf(name.data(), name.size(), "piece_%02d", k);
  const int body = mj_name2id(m, mjOBJ_BODY, name.data());
  if (body < 0)
    throw std::logic_error("no piece body " + std::string(name.data()));
  return body;
}

void WriteXml(const std::string& path, const char* xml) {
  std::ofstream out(path);
  out << xml;
  if (!out.good()) {
    throw std::runtime_error("failed to write " + path);
  }
}

bool Asleep(const mjModel* m, const mjData* d, int body) {
  const int tree = m->body_treeid[body];
  return tree >= 0 && d->tree_asleep[tree] >= 0;
}

// REQ-DEV-37: with sleeping on, after 2 s at rest every piece sleeps and the
// robot does not; the robot driven at 2 m/s into a sleeping piece wakes it
// and moves it.
TEST(MujocoSleeping, RestingPiecesSleepTheRobotNeverAndAStruckPieceWakes) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.field_xml = FieldXml();
  model.robot_xml = ::testing::TempDir() + "/sleeping_robot.xml";
  WriteXml(model.robot_xml, kRobot);
  // 0.6 m short of the struck piece's centre, in -y, facing nothing else.
  model.start_x_m = 2.4;
  model.start_y_m = -1.4;
  model.sleeping = true;
  auto plant = MakePlant(model, {});
  const mjModel* m = plant->model();
  ASSERT_NE(m->opt.enableflags & mjENBL_SLEEP, 0);
  // The test drives the robot by its root velocity between steps.
  auto* d = const_cast<mjData*>(plant->data());
  const int robot_tree = m->body_treeid[plant->robot_root_body()];
  ASSERT_GE(robot_tree, 0);

  for (int step = 0; step < 400; ++step) {
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  }
  EXPECT_LT(d->tree_asleep[robot_tree], 0) << "the robot fell asleep";
  int awake = 0;
  for (int k = 0; k < kPieces; ++k) awake += !Asleep(m, d, PieceBody(m, k));
  EXPECT_EQ(awake, 0) << "piece still awake after 2 s at rest";

  const int struck = PieceBody(m, kStruck);
  ASSERT_TRUE(Asleep(m, d, struck));
  const mjtNum* position = d->xpos + 3 * static_cast<std::ptrdiff_t>(struck);
  const std::array<double, 2> before = {position[0], position[1]};
  const int dof = m->jnt_dofadr[m->body_jntadr[plant->robot_root_body()]];
  // 0.4 s at 2 m/s in -y: the box's front edge travels 0.8 m, past the
  // piece's centre 0.3 m beyond it.
  bool struck_woke = false;
  for (int step = 0; step < 80; ++step) {
    d->qvel[dof + 0] = 0.0;
    d->qvel[dof + 1] = -2.0;
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
    if (!Asleep(m, d, struck)) struck_woke = true;
  }
  EXPECT_TRUE(struck_woke) << "the struck piece never woke in tree_asleep";
  const double moved =
      std::hypot(position[0] - before[0], position[1] - before[1]);
  EXPECT_GT(moved, 0.1) << "the struck piece stayed where it slept";
  // Waking is local: the row's far end (x = 1.0 m), untouched, still sleeps.
  EXPECT_TRUE(Asleep(m, d, PieceBody(m, kFirstReserve)));
}

// A welded robot (its root has no joint, so it is no tree) with a passive
// flap hanging at rest from a hinge: the flap is a tree of its own, which
// MuJoCo alone would let sleep.
constexpr const char* kWeldedRobot = R"(<mujoco><compiler angle="radian"/>
<default><geom contype="4" conaffinity="21"/></default>
<worldbody>
  <body name="frame" pos="0 0 0.5">
    <geom name="frame_post" type="box" size="0.05 0.05 0.45" pos="0 0 -0.05"/>
    <body name="flap" pos="0.2 0 0">
      <joint name="flap_hinge" type="hinge" axis="0 1 0" damping="0.01"/>
      <geom name="flap_plate" type="box" size="0.01 0.1 0.1" pos="0 0 -0.1"
            mass="0.5" contype="0" conaffinity="0"/>
    </body>
  </body>
</worldbody></mujoco>)";

// REQ-DEV-37: no robot tree sleeps, not only the root's: with a welded root,
// a passive flap at rest stays awake for 2 s while a piece beside it sleeps.
TEST(MujocoSleeping, AWeldedRobotsPassiveTreeNeverSleeps) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.field_xml = FieldXml();
  model.robot_xml = ::testing::TempDir() + "/sleeping_welded_robot.xml";
  WriteXml(model.robot_xml, kWeldedRobot);
  model.start_x_m = 2.4;  // 0.6 m from the reserve row's piece at x = 2.4 m
  model.start_y_m = -1.4;
  model.sleeping = true;
  auto plant = MakePlant(model, {});
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  ASSERT_LT(m->body_treeid[plant->robot_root_body()], 0) << "root not welded";
  const int flap = mj_name2id(m, mjOBJ_BODY, "flap");
  ASSERT_GE(flap, 0);
  ASSERT_GE(m->body_treeid[flap], 0);
  const int flap_dof = m->jnt_dofadr[m->body_jntadr[flap]];

  for (int step = 0; step < 400; ++step) {
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  }
  // Verify the flap is actually at rest below sleep_tolerance so staying awake
  // proves mjSLEEP_NEVER rather than ongoing motion.
  EXPECT_LT(std::abs(d->qvel[flap_dof]), m->opt.sleep_tolerance);
  EXPECT_FALSE(Asleep(m, d, flap)) << "the robot's passive flap fell asleep";
  EXPECT_TRUE(Asleep(m, d, PieceBody(m, kStruck)));
}

// REQ-DEV-37: with PlantModel::sleeping left at its default (false), sleeping
// stays disabled in the compiled world and resting pieces stay awake past
// MuJoCo's 10-step sleep window.
TEST(MujocoSleeping, DefaultSleepingOffKeepsPiecesAwake) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  ASSERT_FALSE(model.sleeping);
  model.field_xml = FieldXml();
  model.robot_xml = ::testing::TempDir() + "/sleeping_off_robot.xml";
  WriteXml(model.robot_xml, kRobot);
  model.start_x_m = 2.4;
  model.start_y_m = -1.4;
  auto plant = MakePlant(model, {});
  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  EXPECT_EQ(m->opt.enableflags & mjENBL_SLEEP, 0);

  for (int step = 0; step < 100; ++step) {
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  }
  int asleep = 0;
  for (int k = 0; k < kPieces; ++k) asleep += Asleep(m, d, PieceBody(m, k));
  EXPECT_EQ(asleep, 0) << "piece fell asleep with sleeping = false";
}

}  // namespace
}  // namespace talos::simulation::mujoco
