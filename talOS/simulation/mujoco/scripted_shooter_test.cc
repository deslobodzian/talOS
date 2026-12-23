// The scripted shooter (REQ-DEV-39) on MujocoPlant, on inline MJCF: where
// and how fast a launch leaves, what it takes from the flywheel, which
// bodies it launches and when, how far apart in flight and how long a body
// waits, that it waits while the exit would put the body inside the world,
// the contract's refusals, and that it is repeatable and allocates nothing.

#include "talOS/simulation/mujoco/scripted_shooter.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using hardware::ConfigError;
using hardware::sim::PlantDrive;
using hardware::sim::PlantMotor;
using Vec3 = std::array<double, 3>;

constexpr double kH = kDefaultTimestepS;  // the option table's step
// The contract's numbers in the robot below.
constexpr double kEfficiency = 0.5;
constexpr double kContactRadius = 0.0508;
constexpr double kExitPitch = 0.7;  // the exit's +x, pitched up from +x
// The flywheel: hinge about the root's z through its origin. Its inertia is
// the wheel's about the axis plus the joint's and the actuator's armature
// (gear 1).
struct Wheel {
  double inertia;
  double joint_armature;
  double actuator_armature;
  double total() const { return inertia + joint_armature + actuator_armature; }
};
constexpr Wheel kWheel{0.0025, 0.0005, 0.0003};
// A wheel as light as m·r_c² of the ball below: it slows a lot per launch.
constexpr Wheel kLightWheel{0.0003, 0.0, 0.0};
// A ball of radius 0.075 m, 0.2 kg, inertia 0.6·m·r² (beta 0.6, not a solid
// sphere's 0.4).
constexpr double kBallRadius = 0.075;
constexpr double kBallMass = 0.2;
constexpr double kBeta = 0.6;

// A Kraken X60's winding with no no-load drag, so a flywheel nothing drives
// keeps its speed exactly.
PlantMotor Motor(std::string_view name, bool inverted = false) {
  return PlantMotor{name, 1.0, 0.01937, 0.01899, 0.0328, 0.0, inverted};
}

std::unique_ptr<MujocoPlant> Make(const std::string& name,
                                  const std::string& robot_xml,
                                  const std::string& field_xml,
                                  bool sleeping = false) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.sleeping = sleeping;
  model.robot_xml = ::testing::TempDir() + "/" + name + "_robot.xml";
  model.field_xml = ::testing::TempDir() + "/" + name + "_field.xml";
  std::ofstream(model.robot_xml) << robot_xml;
  std::ofstream(model.field_xml) << field_xml;
  const std::vector<PlantMotor> motors = {Motor("flywheel")};
  return MakePlant(model, motors);
}

// A robot whose root, at height 0.5, holds the flywheel on its z axis
// through the root's origin, so the robot's centre of mass stays there and a
// free root's twist is constant; the inlet is a 0.2 m box at `inlet_pos`, the
// exit at (0.3, 0, 0.2) pitched up by `exit_pitch`.
// `geoms` are the root body's own geoms (none by default).
std::string Robot(bool free_root, std::string_view inlet_pos = "0 0 0.3",
                  const Wheel& wheel = kWheel, double exit_pitch = kExitPitch,
                  std::string_view geoms = "") {
  return std::string(R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="frame" pos="0 0 0.5">)") +
         (free_root ? R"(<freejoint name="root"/>)" : "") +
         R"(<inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>)" +
         std::string(geoms) + R"(
    <site name="flywheel_inlet" type="box" size="0.1 0.1 0.1" pos=")" +
         std::string(inlet_pos) + R"("/>
    <site name="flywheel_exit" pos="0.3 0 0.2" euler="0 )" +
         std::to_string(-exit_pitch) + R"( 0"/>
    <body name="wheel"><joint name="flywheel_joint" axis="0 0 1" armature=")" +
         std::to_string(wheel.joint_armature) + R"("/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 )" +
         std::to_string(wheel.inertia) + R"("/></body>
  </body>
</worldbody>
<custom><numeric name="flywheel_shooter" data="0.5 0.0508"/></custom>
<actuator><motor name="flywheel" joint="flywheel_joint" armature=")" +
         std::to_string(wheel.actuator_armature) + R"("/></actuator>
</mujoco>)";
}

// A ball that touches nothing unless `collides` (then the field's fuel bits).
std::string Ball(std::string_view name, const Vec3& at, bool collides = false) {
  return std::string(R"(<body name=")") + std::string(name) + R"(" pos=")" +
         std::to_string(at[0]) + " " + std::to_string(at[1]) + " " +
         std::to_string(at[2]) + R"("><freejoint/>
    <inertial pos="0 0 0" mass="0.2" diaginertia="0.000675 0.000675 0.000675"/>
    <geom type="sphere" size="0.075" )" +
         (collides ? R"(contype="2" conaffinity="15")"
                   : R"(contype="0" conaffinity="0")") +
         "/></body>";
}

std::string Field(const std::string& bodies, bool gravity = false) {
  return std::string("<mujoco>") +
         (gravity ? "" : R"(<option gravity="0 0 0"/>)") + R"(<worldbody>
  <geom name="carpet_robot" type="plane" size="5 5 0.1" contype="16" conaffinity="0"/>
  <geom name="carpet_piece" type="plane" size="5 5 0.1" contype="8" conaffinity="0"/>
)" + bodies +
         "</worldbody></mujoco>";
}

// The world as a test sets it up before the first Step (the plant's own
// accessors are const: outside Step nothing else writes it).
mjData* Writable(MujocoPlant& plant) {
  return const_cast<mjData*>(plant.data());
}

int Dof(const mjModel* m, const char* joint) {
  return m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, joint)];
}

// A body's free-joint position and world-frame linear and angular velocity.
struct BodyState {
  Vec3 position;
  Vec3 velocity;
  Vec3 spin;
};
BodyState StateOf(const MujocoPlant& plant, const char* body) {
  const mjModel* m = plant.model();
  const mjData* d = plant.data();
  const int joint = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, body)];
  const mjtNum* q = d->qpos + m->jnt_qposadr[joint];
  const mjtNum* v = d->qvel + m->jnt_dofadr[joint];
  BodyState state{{q[0], q[1], q[2]}, {v[0], v[1], v[2]}, {}};
  mju_rotVecQuat(state.spin.data(), v + 3, q + 3);  // local to world
  return state;
}

Vec3 RotateZ(double yaw, const Vec3& v) {
  return {std::cos(yaw) * v[0] - std::sin(yaw) * v[1],
          std::sin(yaw) * v[0] + std::cos(yaw) * v[1], v[2]};
}

void ExpectNear(const Vec3& actual, const Vec3& expected, const char* what) {
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(actual[k], expected[k], 1e-9) << what << "[" << k << "]";
  }
}

ScriptedShooters& Attach(MujocoPlant& plant, std::unique_ptr<WorldRules>& rules,
                         std::span<const PlantMotor> motors = {}) {
  rules = motors.empty() ? MakeScriptedShooters(*plant.model())
                         : MakeScriptedShooters(*plant.model(), motors);
  if (!rules) throw std::logic_error("the model carries no scripted shooter");
  plant.AddRules(*rules);
  return static_cast<ScriptedShooters&>(*rules);
}

// REQ-DEV-39: a body in the inlet leaves from the exit at the exit's own
// velocity plus, along the exit's +x, efficiency × contact radius × the speed
// the launch leaves the flywheel with, rolling about its +y; the flywheel
// loses exactly the launch's angular momentum, (1 + beta)/2·m·v·r_c, over its
// inertia with armature, and the launch adds no energy: on a robot at rest,
// on one moving at (1, 2) m/s and turning at 3 rad/s, whose exit has moved
// and turned by the end of the step, and with a light flywheel.
// REQ-DEV-37: the same with MuJoCo's sleeping on, the body asleep in the
// inlet when it is launched; the launch wakes it, so it flies on.
class LaunchesFromTheExit : public ::testing::TestWithParam<bool> {};

TEST_P(LaunchesFromTheExit, AndDebitsTheFlywheel) {
  const bool sleeping = GetParam();
  struct Case {
    const char* what;
    Vec3 velocity;
    double yaw_rate;
    Wheel wheel;
  };
  for (const Case& row :
       {Case{"at rest", {0, 0, 0}, 0.0, kWheel},
        Case{"moving and turning", {1.0, 2.0, 0.0}, 3.0, kWheel},
        Case{"light flywheel", {0, 0, 0}, 0.0, kLightWheel}}) {
    SCOPED_TRACE(row.what);
    auto plant = Make("launch", Robot(true, "0 0 0.3", row.wheel),
                      Field(Ball("ball", {0.0, 0.0, 0.8})), sleeping);
    std::unique_ptr<WorldRules> rules;
    ScriptedShooters& shooters = Attach(*plant, rules);
    const mjModel* m = plant->model();
    mjData* d = Writable(*plant);
    const int ball_tree = m->body_treeid[mj_name2id(m, mjOBJ_BODY, "ball")];
    if (sleeping) {
      // Robot and ball at rest, the flywheel stopped (nothing launches): the
      // ball falls asleep; nothing moves the robot's root from the origin.
      for (int step = 0; step < 20; ++step) ASSERT_TRUE(plant->Step(1, {}));
      ASSERT_GE(d->tree_asleep[ball_tree], 0) << "the ball never slept";
      ASSERT_EQ(shooters.shots(), 0u);
    }
    constexpr double kSpeed = 300.0;  // rad/s, before the launch
    const int root = Dof(m, "root");
    for (int k = 0; k < 3; ++k) d->qvel[root + k] = row.velocity[k];
    d->qvel[root + 5] = row.yaw_rate;  // local z is world z
    d->qvel[Dof(m, "flywheel_joint")] = kSpeed;

    ASSERT_TRUE(plant->Step(1, {}));
    ASSERT_EQ(shooters.shots(), 1u);
    // The exit at the end of the step.
    const double yaw = row.yaw_rate * kH;
    const Vec3 offset = RotateZ(yaw, {0.3, 0.0, 0.2});
    const Vec3 root_at = {row.velocity[0] * kH, row.velocity[1] * kH, 0.5};
    const Vec3 axis =
        RotateZ(yaw, {std::cos(kExitPitch), 0.0, std::sin(kExitPitch)});
    const Vec3 spin_axis = RotateZ(yaw, {0.0, 1.0, 0.0});
    const Vec3 exit_velocity = {row.velocity[0] - row.yaw_rate * offset[1],
                                row.velocity[1] + row.yaw_rate * offset[0],
                                0.0};
    // v = eta r_c (w - k v), k = (1 + beta)/2 m r_c / J.
    const double inertia = row.wheel.total();
    const double loss_per_mps =
        (1.0 + kBeta) / 2.0 * kBallMass * kContactRadius / inertia;
    const double launch = kEfficiency * kContactRadius * kSpeed /
                          (1.0 + kEfficiency * kContactRadius * loss_per_mps);

    const BodyState ball = StateOf(*plant, "ball");
    Vec3 position{};
    Vec3 velocity{};
    Vec3 spin{};
    for (int k = 0; k < 3; ++k) {
      position[k] = root_at[k] + offset[k];
      velocity[k] = exit_velocity[k] + launch * axis[k];
      spin[k] =
          (k == 2 ? row.yaw_rate : 0.0) + launch / kBallRadius * spin_axis[k];
    }
    ExpectNear(ball.position, position, "position");
    ExpectNear(ball.velocity, velocity, "velocity");
    ExpectNear(ball.spin, spin, "spin");

    const double after = plant->data()->qvel[Dof(m, "flywheel_joint")];
    EXPECT_NEAR(after, kSpeed - loss_per_mps * launch, 1e-9);
    EXPECT_NEAR(launch, kEfficiency * kContactRadius * after, 1e-9)
        << "the body did not leave at the speed the flywheel is left with";

    // Measured relative to the exit: the momentum the launch carries is what
    // the flywheel loses, and the body gains no more energy than it loses.
    Vec3 relative{};
    Vec3 rolling{};
    for (int k = 0; k < 3; ++k) {
      relative[k] = ball.velocity[k] - exit_velocity[k];
      rolling[k] = ball.spin[k] - (k == 2 ? row.yaw_rate : 0.0);
    }
    const auto norm = [](const Vec3& v) {
      return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    };
    const double speed = norm(relative);
    EXPECT_NEAR(inertia * (kSpeed - after),
                (1.0 + kBeta) / 2.0 * kBallMass * speed * kContactRadius, 1e-9)
        << "the flywheel did not lose the launch's angular momentum";
    const double gained = 0.5 * kBallMass * speed * speed +
                          0.5 * kBeta * kBallMass * kBallRadius * kBallRadius *
                              norm(rolling) * norm(rolling);
    EXPECT_LE(gained, 0.5 * inertia * (kSpeed * kSpeed - after * after));

    // Awake, it flies on: one more step moves it by its velocity times the
    // step (no gravity, no contact).
    EXPECT_LT(d->tree_asleep[ball_tree], 0) << "the launch left it asleep";
    ASSERT_TRUE(plant->Step(1, {}));
    const BodyState next = StateOf(*plant, "ball");
    for (int k = 0; k < 3; ++k) {
      position[k] += kH * ball.velocity[k];
    }
    ExpectNear(next.position, position, "position a step later");
  }
  if (sleeping) return;
  // The light flywheel by hand: v = 4.5138 m/s, the wheel left at 177.71
  // rad/s (the pre-launch speed would give 7.62 m/s).
  {
    auto plant = Make("light", Robot(false, "0 0 0.3", kLightWheel),
                      Field(Ball("ball", {0.0, 0.0, 0.8})));
    std::unique_ptr<WorldRules> rules;
    Attach(*plant, rules);
    const int wheel = Dof(plant->model(), "flywheel_joint");
    Writable(*plant)->qvel[wheel] = 300.0;
    ASSERT_TRUE(plant->Step(1, {}));
    const BodyState ball = StateOf(*plant, "ball");
    EXPECT_NEAR(
        std::hypot(ball.velocity[0], ball.velocity[1], ball.velocity[2]),
        4.51376, 1e-5);
    EXPECT_NEAR(plant->data()->qvel[wheel], 177.70715, 1e-5);
  }
}

INSTANTIATE_TEST_SUITE_P(ScriptedShooter, LaunchesFromTheExit,
                         ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool>& info) {
                           return info.param ? std::string("SleepingOn")
                                             : std::string("SleepingOff");
                         });

// REQ-DEV-39: the robot's own bodies are never launched: a free root whose
// origin sits inside its own inlet stays where it is.
TEST(ScriptedShooter, NeverLaunchesTheRobot) {
  auto plant = Make("robot_body", Robot(true, "0 0 0"), Field(""));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  Writable(*plant)->qvel[Dof(plant->model(), "flywheel_joint")] = 300.0;
  ASSERT_TRUE(plant->Step(10, {}));
  EXPECT_EQ(shooters.shots(), 0u);
  ExpectNear(StateOf(*plant, "frame").position, {0.0, 0.0, 0.5}, "root");
}

// A flywheel at rest or turning backward launches nothing; turning forward
// it launches one body at a time, the next only once the last is clear of the
// exit by their two radii (here, without gravity, by two radii and the
// spacing's 1 cm), and each body once.
TEST(ScriptedShooter, LaunchesOneBodyAtATimeOnlyWhenTurningForward) {
  auto plant = Make("one_at_a_time", Robot(false),
                    Field(Ball("first", {0.0, 0.0, 0.78}) +
                          Ball("second", {0.0, 0.0, 0.82})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  const int wheel = Dof(plant->model(), "flywheel_joint");
  mjData* d = Writable(*plant);
  for (const double speed : {0.0, -50.0}) {
    d->qvel[wheel] = speed;
    ASSERT_TRUE(plant->Step(1, {}));
    EXPECT_EQ(shooters.shots(), 0u) << "at " << speed << " rad/s";
  }
  ExpectNear(StateOf(*plant, "second").position, {0.0, 0.0, 0.82}, "second");

  d->qvel[wheel] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(), 1u);
  ExpectNear(StateOf(*plant, "second").position, {0.0, 0.0, 0.82},
             "second, while the first is at the exit");
  // The first leaves at 7.17 m/s: clears two radii + 1 cm (0.16 m) once
  // step * 7.17 * kH > 0.16 m (step 9 at 2.5 ms, step 5 at 5 ms).
  const int clear_steps =
      static_cast<int>(std::ceil((2.0 * kBallRadius + 0.01) / (7.17 * kH)));
  ASSERT_GE(clear_steps, 2);
  for (int step = 1; step < clear_steps; ++step) {
    ASSERT_TRUE(plant->Step(1, {}));
    EXPECT_EQ(shooters.shots(), 1u) << "step " << step;
  }
  ASSERT_TRUE(plant->Step(1, {}));
  EXPECT_EQ(shooters.shots(), 2u);
  ASSERT_TRUE(plant->Step(40, {}));
  EXPECT_EQ(shooters.shots(), 2u);
}

// REQ-DEV-39: two bodies in the inlet together leave far enough apart not
// to meet in flight. On one arc the two are closest near the apex, where the
// first moves at only v·cos(theta): at 60 degrees, launched as soon as the
// first is its two radii from the exit, the second comes within 0.08 m of it
// there. With gravity, a 60 degree exit and a flywheel heavy enough that both
// leave at one speed, their centres stay more than two radii plus 1 cm apart
// from the second's launch until the first has fallen back to the exit's
// height, and the second waits no more than the spacing needs.
TEST(ScriptedShooter, SecondLaunchDoesNotMeetTheFirstInFlight) {
  constexpr Wheel kHeavyWheel{0.0025, 1.0, 0.0};  // armature 1 kg·m²
  constexpr double kPitch = std::numbers::pi / 3.0;
  constexpr double kClearance = 2.0 * kBallRadius + 0.01;
  auto plant = Make(
      "in_flight", Robot(false, "0 0 0.3", kHeavyWheel, kPitch),
      Field(Ball("first", {0.0, 0.0, 0.78}) + Ball("second", {0.0, 0.0, 0.86}),
            true));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  Writable(*plant)->qvel[Dof(plant->model(), "flywheel_joint")] = 300.0;
  constexpr double kExitZ = 0.7;  // the exit's height, root at 0.5
  int second_at = 0;
  double closest = 1e9;
  for (int step = 1; step <= 400; ++step) {
    ASSERT_TRUE(plant->Step(1, {}));
    if (step == 1) {
      ASSERT_EQ(shooters.shots(), 1u);
    }
    if (second_at == 0 && shooters.shots() == 2) second_at = step;
    if (second_at == 0) continue;
    const BodyState first = StateOf(*plant, "first");
    const BodyState second = StateOf(*plant, "second");
    if (first.position[2] < kExitZ && first.velocity[2] < 0.0) break;
    closest =
        std::min(closest, std::hypot(first.position[0] - second.position[0],
                                     first.position[1] - second.position[1],
                                     first.position[2] - second.position[2]));
  }
  ASSERT_GT(second_at, 0) << "the second body was never launched";
  EXPECT_GT(closest, kClearance) << "the second launch, at step " << second_at
                                 << ", meets the first in flight";
  // Both leave at 7.6 m/s, 3.8 m/s across the ground: the spacing needs
  // 0.16 / 3.8 = 42 ms (<= 50 ms at any plant timestep).
  EXPECT_LE(second_at * kH, 0.050)
      << "the second waits longer than the spacing needs";
}

// REQ-DEV-39: the spacing never stalls a shooter: a body waits at most
// 0.5 s after the shooter's last launch, even while that body stands still
// in its path.
TEST(ScriptedShooter, WaitsAtMostHalfASecondForTheLastLaunch) {
  auto plant = Make("stalled", Robot(false),
                    Field(Ball("first", {0.0, 0.0, 0.78}) +
                          Ball("second", {0.0, 0.0, 0.82})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  const mjModel* m = plant->model();
  mjData* d = Writable(*plant);
  d->qvel[Dof(m, "flywheel_joint")] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(), 1u);
  // The first stops 0.2 m along the exit's axis from the exit (0.3, 0, 0.7):
  // clear of the exit by more than two radii, in the second's path.
  const int first = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "first")];
  mjtNum* at = d->qpos + m->jnt_qposadr[first];
  at[0] = 0.3 + 0.2 * std::cos(kExitPitch);
  at[2] = 0.7 + 0.2 * std::sin(kExitPitch);
  for (int k = 0; k < 6; ++k) d->qvel[m->jnt_dofadr[first] + k] = 0.0;
  const int before_half_s = static_cast<int>(std::llround(0.45 / kH));
  const int past_half_s = static_cast<int>(std::llround(0.055 / kH));
  ASSERT_TRUE(plant->Step(before_half_s, {}));  // 0.45 s after first's launch
  EXPECT_EQ(shooters.shots(), 1u) << "launched into the first";
  ASSERT_TRUE(plant->Step(past_half_s, {}));  // 0.505 s
  EXPECT_EQ(shooters.shots(), 2u) << "still waiting 0.5 s after the first";
}

// REQ-DEV-39: the spacing looks at the last launch only until it falls back
// to the exit's height: a leader parked below the exit, on the straight line
// of a launch pitched 0.3 rad down and 0.3 m from the exit (clear of it by
// more than two radii), does not delay the next launch, which leaves on the
// first step the exit is clear.
TEST(ScriptedShooter, ALeaderBelowTheExitDoesNotDelayTheNextLaunch) {
  constexpr double kPitch = -0.3;
  auto plant = Make(
      "below", Robot(false, "0 0 0.3", kWheel, kPitch),
      Field(Ball("first", {0.0, 0.0, 0.78}) + Ball("second", {0.0, 0.0, 0.86}),
            true));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  const mjModel* m = plant->model();
  mjData* d = Writable(*plant);
  d->qvel[Dof(m, "flywheel_joint")] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(),
            1u);  // the second waits: the first is at the exit
  const int first = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "first")];
  mjtNum* at = d->qpos + m->jnt_qposadr[first];
  at[0] = 0.3 + 0.3 * std::cos(kPitch);
  at[2] = 0.7 + 0.3 * std::sin(kPitch);
  for (int k = 0; k < 6; ++k) d->qvel[m->jnt_dofadr[first] + k] = 0.0;
  ASSERT_TRUE(plant->Step(1, {}));
  EXPECT_EQ(shooters.shots(), 2u)
      << "waited for a leader already below the exit's height";
}

// A number written in MJCF at full precision.
std::string Num(double value) {
  std::array<char, 32> text{};
  std::snprintf(text.data(), text.size(), "%.17g", value);
  return text.data();
}

// A box geom of the field, colliding with the game-piece bits as field
// static geoms do (contype 1), or with nothing (a visual).
std::string FieldBox(std::string_view name, const Vec3& centre,
                     const Vec3& half, bool collides = true) {
  return std::string(R"(<geom name=")") + std::string(name) +
         R"(" type="box" pos=")" + Num(centre[0]) + " " + Num(centre[1]) + " " +
         Num(centre[2]) + R"(" size=")" + Num(half[0]) + " " + Num(half[1]) +
         " " + Num(half[2]) + R"(" )" +
         (collides ? R"(contype="1" conaffinity="0")"
                   : R"(contype="0" conaffinity="0")") +
         "/>\n";
}

// The exit of Robot(false): root at 0.5, exit 0.3 ahead and 0.2 up.
constexpr Vec3 kExitAt = {0.3, 0.0, 0.7};

// REQ-DEV-39: a launch waits while the body's sphere at the exit overlaps a
// geom of the world it collides with. An overhead bar (4 in thick, 6 in deep)
// whose bottom is 48 mm below the exit, as the swerve example's exit
// (0.613 m) stands inside an overhead clearance bar (0.565 to 0.667 m) when
// driving under it: with the flywheel turning, the ball stays in the inlet at
// rest for 20 steps, nothing is launched or ejected, the flywheel keeps its
// speed, and every step's wait is counted. The query writes nothing: AfterStep
// on a blocked exit leaves positions, velocities and every geom's pose bit for
// bit. Once the bar is gone the ball launches at the next step.
TEST(ScriptedShooter, WaitsWhileTheExitIsInsideAnOverheadBar) {
  constexpr double kArmThickness = 4.0 * 0.0254;
  constexpr double kArmDepth = 6.0 * 0.0254;
  constexpr double kArmBelowExit = 0.613 - 0.565;
  const Vec3 arm_centre = {kExitAt[0], 0.0,
                           kExitAt[2] - kArmBelowExit + kArmThickness / 2.0};
  auto plant =
      Make("trench", Robot(false),
           Field(Ball("ball", {0.0, 0.0, 0.8}, true) +
                 FieldBox("trench_arm", arm_centre,
                          {kArmDepth / 2.0, 0.5, kArmThickness / 2.0})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  mjModel* m = const_cast<mjModel*>(plant->model());
  mjData* d = Writable(*plant);
  const int wheel = Dof(m, "flywheel_joint");
  d->qvel[wheel] = 300.0;

  ASSERT_TRUE(plant->Step(20, {})) << plant->failure();
  const BodyState ball = StateOf(*plant, "ball");
  EXPECT_EQ(shooters.shots(), 0u);
  EXPECT_EQ(shooters.blocked_exits(), 20u);
  ExpectNear(ball.position, {0.0, 0.0, 0.8}, "ball, held in the inlet");
  EXPECT_EQ(std::hypot(ball.velocity[0], ball.velocity[1], ball.velocity[2]),
            0.0)
      << "the ball moves at " << ball.velocity[0] << " " << ball.velocity[1]
      << " " << ball.velocity[2] << " m/s from " << ball.position[0] << " "
      << ball.position[1] << " " << ball.position[2];
  EXPECT_NEAR(d->qvel[wheel], 300.0, 1e-9) << "the flywheel paid for a launch";

  // The query leaves the world as it found it.
  const auto copy = [](const mjtNum* from, mjtSize count) {
    return std::vector<mjtNum>(from, from + count);
  };
  const auto same = [](const std::vector<mjtNum>& before, const mjtNum* now) {
    return std::memcmp(before.data(), now, before.size() * sizeof(mjtNum)) == 0;
  };
  const std::vector<mjtNum> qpos = copy(d->qpos, m->nq);
  const std::vector<mjtNum> qvel = copy(d->qvel, m->nv);
  const std::vector<mjtNum> geom_xpos = copy(d->geom_xpos, 3 * m->ngeom);
  const std::vector<mjtNum> geom_xmat = copy(d->geom_xmat, 9 * m->ngeom);
  const std::vector<mjtNum> xpos = copy(d->xpos, 3 * m->nbody);
  ASSERT_TRUE(shooters.AfterStep(*m, *d, 1000, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 0u);
  EXPECT_EQ(shooters.blocked_exits(), 21u);
  EXPECT_TRUE(same(qpos, d->qpos));
  EXPECT_TRUE(same(qvel, d->qvel));
  EXPECT_TRUE(same(geom_xpos, d->geom_xpos));
  EXPECT_TRUE(same(geom_xmat, d->geom_xmat));
  EXPECT_TRUE(same(xpos, d->xpos));

  // The arm lifted a metre clear: the ball goes at the next step.
  m->geom_pos[3 * mj_name2id(m, mjOBJ_GEOM, "trench_arm") + 2] += 1.0;
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  EXPECT_EQ(shooters.shots(), 1u);
  EXPECT_EQ(shooters.blocked_exits(), 21u);
}

// The lines of `log`, each without its newline.
std::vector<std::string> Lines(const std::string& log) {
  std::vector<std::string> lines;
  std::size_t start = 0;
  while (start < log.size()) {
    const std::size_t end = log.find('\n', start);
    if (end == std::string::npos) {
      lines.push_back(log.substr(start));
      break;
    }
    lines.push_back(log.substr(start, end - start));
    start = end + 1;
  }
  return lines;
}

std::vector<std::string> Report(ScriptedShooters& shooters,
                                const MujocoPlant& plant) {
  std::ostringstream log;
  shooters.ReportHolds(*plant.model(), log);
  return Lines(log.str());
}

// REQ-DEV-39: a launch the world holds at the exit is reported, once per
// hold however many ticks it lasts: the gateway's report after a tick names
// the shooter, the body, the geom and the step the hold began; later reports
// while it lasts write nothing; the one after the launch that ends it says
// it ended and launched. A second hold of the same body is reported again.
TEST(ScriptedShooter, ReportsEachHoldOnceAndItsEnd) {
  constexpr double kArmThickness = 4.0 * 0.0254;
  const Vec3 arm_centre = {kExitAt[0], 0.0,
                           kExitAt[2] - 0.048 + kArmThickness / 2.0};
  auto plant = Make("hold_report", Robot(false),
                    Field(Ball("ball", {0.0, 0.0, 0.8}, true) +
                          FieldBox("trench_arm", arm_centre,
                                   {0.08, 0.5, kArmThickness / 2.0})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  mjModel* m = const_cast<mjModel*>(plant->model());
  mjData* d = Writable(*plant);
  d->qvel[Dof(m, "flywheel_joint")] = 300.0;
  const int arm = mj_name2id(m, mjOBJ_GEOM, "trench_arm");

  ASSERT_TRUE(plant->Step(20, {})) << plant->failure();
  std::vector<std::string> lines = Report(shooters, *plant);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("scripted shooter 'flywheel'"), std::string::npos)
      << lines[0];
  EXPECT_NE(lines[0].find("'ball'"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("'trench_arm'"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("step 1"), std::string::npos) << lines[0];
  EXPECT_EQ(shooters.shots(), 0u);

  // Still held: nothing more, tick after tick.
  for (int tick = 0; tick < 3; ++tick) {
    ASSERT_TRUE(plant->Step(5, {})) << plant->failure();
    EXPECT_TRUE(Report(shooters, *plant).empty()) << "tick " << tick;
  }
  EXPECT_EQ(shooters.shots(), 0u);

  // The arm lifted clear: the ball goes, and the report says the hold ended.
  m->geom_pos[3 * arm + 2] += 1.0;
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  EXPECT_EQ(shooters.shots(), 1u);
  lines = Report(shooters, *plant);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("ended"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("launched"), std::string::npos) << lines[0];
  EXPECT_EQ(lines[0].find("not launched"), std::string::npos) << lines[0];
  EXPECT_TRUE(Report(shooters, *plant).empty());

  // The arm back and the ball back in the inlet at rest: a second hold.
  m->geom_pos[3 * arm + 2] -= 1.0;
  const int joint = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "ball")];
  mjtNum* q = d->qpos + m->jnt_qposadr[joint];
  q[0] = 0.0;
  q[1] = 0.0;
  q[2] = 0.8;
  std::fill_n(d->qvel + m->jnt_dofadr[joint], 6, 0.0);
  ASSERT_TRUE(plant->Step(3, {})) << plant->failure();
  EXPECT_EQ(shooters.shots(), 1u);
  lines = Report(shooters, *plant);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("'trench_arm'"), std::string::npos) << lines[0];
  EXPECT_TRUE(Report(shooters, *plant).empty());
}

// REQ-DEV-39: the boundary, on both sides, is the body's radius: a box whose
// top face is 1 um more than one radius below the exit lets the launch go; 1
// um less holds it. So is a floor: a plane 5 cm above the exit (the exit
// below the carpet) holds it, and a plane one radius and 1 um below lets it
// go.
TEST(ScriptedShooter, AnExitClearOfTheWorldByTheRadiusLaunches) {
  constexpr double kMicron = 1e-6;
  struct Case {
    const char* what;
    std::string inlet;
    std::string obstacle;
    bool launches;
  };
  const auto box_below = [](double gap) {
    // 0.2 m across x under the exit, clear of the ball in the inlet.
    return FieldBox("block",
                    {kExitAt[0], 0.0, kExitAt[2] - kBallRadius - gap - 0.05},
                    {0.1, 0.1, 0.05});
  };
  const auto plane_at = [](double z) {
    return R"(<geom name="floor" type="plane" size="5 5 0.1" pos="0 0 )" +
           Num(z) + R"(" contype="1" conaffinity="0"/>)";
  };
  const std::vector<Case> cases = {
      {"box a radius and 1 um below", "0 0 0.3", box_below(kMicron), true},
      {"box a radius less 1 um below", "0 0 0.3", box_below(-kMicron), false},
      // The inlet raised to 1.1 m, clear of the plane above the exit.
      {"exit under the floor", "0 0 0.6", plane_at(kExitAt[2] + 0.05), false},
      {"floor a radius and 1 um below", "0 0 0.6",
       plane_at(kExitAt[2] - kBallRadius - kMicron), true},
  };
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    const double inlet_z = row.inlet == "0 0 0.3" ? 0.8 : 1.1;
    auto plant =
        Make("boundary", Robot(false, row.inlet),
             Field(Ball("ball", {0.0, 0.0, inlet_z}, true) + row.obstacle));
    std::unique_ptr<WorldRules> rules;
    ScriptedShooters& shooters = Attach(*plant, rules);
    Writable(*plant)->qvel[Dof(plant->model(), "flywheel_joint")] = 300.0;
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
    EXPECT_EQ(shooters.shots(), row.launches ? 1u : 0u);
    EXPECT_EQ(shooters.blocked_exits(), row.launches ? 0u : 1u);
    if (!row.launches) {
      ExpectNear(StateOf(*plant, "ball").position, {0.0, 0.0, inlet_z},
                 "ball, held in the inlet");
    }
  }
}

// REQ-DEV-39: a launch also waits while the body's first step from the exit
// would cross a world geom: a plate across the path, from 10 um to 2 cm
// thick, whose near face is anywhere from one radius to one radius plus the
// step's travel beyond the exit, holds it (the ball would pass through the
// plate in one step, or end the step inside it), however thin; a plate
// farther than that lets it go. The ball leaves level along +x at about 72
// m/s, 0.36 m a step, with no gravity. The check writes nothing it does not
// restore, of the model or the data.
TEST(ScriptedShooter, WaitsWhileTheFirstStepWouldCrossAThinPlate) {
  constexpr double kSpeed = 3000.0;  // the flywheel's, rad/s
  const auto plate = [](double near_m, double thickness_m) {
    return FieldBox("plate",
                    {kExitAt[0] + near_m + thickness_m / 2.0, 0.0, kExitAt[2]},
                    {thickness_m / 2.0, 0.3, 0.3});
  };
  // One step's travel: the launch speed (README.md) times the step.
  double travel = 0.0;
  {
    auto plant = Make("plate_free", Robot(false, "0 0 0.3", kWheel, 0.0),
                      Field(Ball("ball", {0.0, 0.0, 0.8}, true)));
    const double inertia =
        plant->model()->dof_M0[Dof(plant->model(), "flywheel_joint")];
    const double k = (1.0 + kBeta) / 2.0 * kBallMass * kContactRadius / inertia;
    const double eta_r = kEfficiency * kContactRadius;
    travel = eta_r * kSpeed / (1.0 + eta_r * k) * kH;
    ASSERT_GT(travel, 0.15);
  }
  struct Case {
    double near_m;
    double thickness_m;
    bool launches;
  };
  std::vector<Case> cases = {
      // The boundary, 1 um either side of a radius plus one step's travel.
      {kBallRadius + travel - 1e-6, 0.001, false},
      {kBallRadius + travel + 1e-6, 0.001, true},
      // Just beyond the sphere at the exit, which the exit check alone
      // passed.
      {kBallRadius + 1e-6, 1e-5, false},
  };
  // Thickness log-uniform over [10 um, 2 cm], the near face uniform over
  // (r, r + travel) or over (r + travel, r + travel + 0.2 m), from a fixed
  // linear congruential sequence.
  uint64_t state = 0x5eed;
  const auto uniform = [&state] {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(state >> 11) * 0x1.0p-53;
  };
  for (int n = 0; n < 24; ++n) {
    const double thickness = 1e-5 * std::pow(2000.0, uniform());
    const bool beyond = n % 3 == 2;
    const double near = beyond
                            ? kBallRadius + travel + 1e-4 + 0.2 * uniform()
                            : kBallRadius + 1e-4 + (travel - 2e-4) * uniform();
    cases.push_back({near, thickness, beyond});
  }
  for (const Case& row : cases) {
    SCOPED_TRACE("plate " + Num(row.thickness_m) + " m thick, near face " +
                 Num(row.near_m) + " m beyond the exit");
    auto plant = Make("plate", Robot(false, "0 0 0.3", kWheel, 0.0),
                      Field(Ball("ball", {0.0, 0.0, 0.8}, true) +
                            plate(row.near_m, row.thickness_m)));
    std::unique_ptr<WorldRules> rules;
    ScriptedShooters& shooters = Attach(*plant, rules);
    mjModel* m = const_cast<mjModel*>(plant->model());
    mjData* d = Writable(*plant);
    d->qvel[Dof(m, "flywheel_joint")] = kSpeed;
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
    EXPECT_EQ(shooters.shots(), row.launches ? 1u : 0u);
    EXPECT_EQ(shooters.blocked_exits(), row.launches ? 0u : 1u);
    if (row.launches) continue;
    ExpectNear(StateOf(*plant, "ball").position, {0.0, 0.0, 0.8},
               "ball, held in the inlet");

    // A held query leaves the model and the data as it found them.
    const auto bytes = [](const auto* from, mjtSize count) {
      const auto* begin = reinterpret_cast<const unsigned char*>(from);
      return std::vector<unsigned char>(begin, begin + count * sizeof(*from));
    };
    const auto model_bytes = [&] {
      return std::vector<std::vector<unsigned char>>{
          bytes(m->geom_type, m->ngeom), bytes(m->geom_size, 3 * m->ngeom),
          bytes(m->geom_rbound, m->ngeom), bytes(m->geom_pos, 3 * m->ngeom)};
    };
    const auto data_bytes = [&] {
      return std::vector<std::vector<unsigned char>>{
          bytes(d->qpos, m->nq), bytes(d->qvel, m->nv),
          bytes(d->geom_xpos, 3 * m->ngeom), bytes(d->geom_xmat, 9 * m->ngeom),
          bytes(d->xpos, 3 * m->nbody)};
    };
    const auto model_before = model_bytes();
    const auto data_before = data_bytes();
    ASSERT_TRUE(shooters.AfterStep(*m, *d, 1000, MatchInput{}));
    EXPECT_EQ(shooters.blocked_exits(), 2u);
    EXPECT_TRUE(model_bytes() == model_before);
    EXPECT_TRUE(data_bytes() == data_before);
  }
}

// REQ-DEV-39: only a world geom the body collides with holds a launch: the
// robot's own geom over the exit (its barrel, which the contract keeps clear
// of the exit by a radius and the model may not) does not, nor does a field
// geom that collides with nothing (a visual).
TEST(ScriptedShooter, TheRobotsOwnGeomsAndVisualsDoNotHoldALaunch) {
  const std::string barrel =
      R"(<geom name="barrel" type="box" pos="0.3 0 0.2" size="0.05 0.05 0.05" contype="4" conaffinity="21"/>)";
  struct Case {
    const char* what;
    std::string robot;
    std::string field;
  };
  const std::vector<Case> cases = {
      {"robot's own geom", Robot(false, "0 0 0.3", kWheel, kExitPitch, barrel),
       ""},
      {"visual field geom", Robot(false),
       FieldBox("visual", kExitAt, {0.05, 0.05, 0.05}, false)},
  };
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    auto plant = Make("own_geoms", row.robot,
                      Field(Ball("ball", {0.0, 0.0, 0.8}, true) + row.field));
    std::unique_ptr<WorldRules> rules;
    ScriptedShooters& shooters = Attach(*plant, rules);
    Writable(*plant)->qvel[Dof(plant->model(), "flywheel_joint")] = 300.0;
    ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
    EXPECT_EQ(shooters.shots(), 1u);
    EXPECT_EQ(shooters.blocked_exits(), 0u);
  }
}

// REQ-DEV-39: a contract with a part missing or malformed is refused,
// naming the element.
TEST(ScriptedShooter, RefusesAPartialContractNamingTheElement) {
  const auto robot = [](std::string_view sites, std::string_view numeric,
                        std::string_view actuator) {
    return std::string(R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="frame" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>)") +
           std::string(sites) + R"(
    <body name="wheel"><joint name="flywheel_joint" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.0025"/></body>
    <body name="carriage"><joint name="carriage_slide" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body>
  </body>
</worldbody>
<tendon><fixed name="belt"><joint joint="flywheel_joint" coef="1"/></fixed></tendon>
<custom>)" +
           std::string(numeric) + "</custom><actuator>" +
           std::string(actuator) + "</actuator></mujoco>";
  };
  const std::string inlet =
      R"(<site name="flywheel_inlet" type="box" size="0.1 0.1 0.1" pos="0 0 0.3"/>)";
  const std::string exit = R"(<site name="flywheel_exit" pos="0.3 0 0.2"/>)";
  const std::string numeric =
      R"(<numeric name="flywheel_shooter" data="0.5 0.0508"/>)";
  const std::string motor =
      R"(<motor name="flywheel" joint="flywheel_joint"/>)";
  struct Case {
    const char* what;
    std::string xml;
    const char* names;
    std::string field;  // the field's worldbody
  };
  const std::vector<Case> cases = {
      {"inlet without exit", robot(inlet, numeric, motor), "'flywheel_exit'"},
      {"no numeric", robot(inlet + exit, "", motor), "'flywheel_shooter'"},
      {"numeric with one value",
       robot(inlet + exit, R"(<numeric name="flywheel_shooter" data="0.5"/>)",
             motor),
       "'flywheel_shooter' holds 1"},
      {"flywheel motor that is no actuator",
       robot(R"(<site name="ghost_inlet" type="box" size="0.1 0.1 0.1"/>
             <site name="ghost_exit" pos="0.3 0 0"/>)",
             R"(<numeric name="ghost_shooter" data="0.5 0.0508"/>)", motor),
       "'ghost'"},
      {"inlet not a box",
       robot(R"(<site name="flywheel_inlet" size="0.1" pos="0 0 0.3"/>)" + exit,
             numeric, motor),
       "'flywheel_inlet' is not a box"},
      {"slide flywheel",
       robot(inlet + exit, numeric,
             R"(<motor name="flywheel" joint="carriage_slide"/>)"),
       "'carriage_slide'"},
      {"tendon flywheel",
       robot(inlet + exit, numeric,
             R"(<motor name="flywheel" tendon="belt"/>)"),
       "drives a tendon"},
      {"efficiency above 1",
       robot(inlet + exit,
             R"(<numeric name="flywheel_shooter" data="1.5 0.0508"/>)", motor),
       "efficiency"},
      {"contact radius zero",
       robot(inlet + exit, R"(<numeric name="flywheel_shooter" data="0.5 0"/>)",
             motor),
       "contact radius"},
      {"negative gear",
       robot(inlet + exit, numeric,
             R"(<motor name="flywheel" joint="flywheel_joint" gear="-1"/>)"),
       "gear"},
      {"exit on the field, not the robot", robot(inlet, numeric, motor),
       "'flywheel_exit' is not on the robot",
       R"(<site name="flywheel_exit" pos="1 0 0.5"/>)"},
  };
  for (const Case& row : cases) {
    SCOPED_TRACE(row.what);
    auto plant = Make("partial", row.xml, Field(row.field));
    try {
      MakeScriptedShooters(*plant->model());
      ADD_FAILURE() << "not refused";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string_view(error.what()).find(row.names),
                std::string_view::npos)
          << error.what();
    }
  }
  // An exit inside its own inlet would launch every launched body again.
  auto plant = Make("exit_inside", Robot(true, "0.3 0 0.2"), Field(""));
  std::unique_ptr<WorldRules> rules = MakeScriptedShooters(*plant->model());
  ASSERT_NE(rules, nullptr);
  try {
    plant->AddRules(*rules);
    ADD_FAILURE() << "not refused";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string_view(error.what()).find("'flywheel_exit'"),
              std::string_view::npos)
        << error.what();
  }
}

// Five balls falling on contacts into the inlet of a welded robot whose
// flywheel is driven at 12 V: the plant after `ticks` Steps of two steps.
struct Scenario {
  std::unique_ptr<MujocoPlant> plant;
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters* shooters{};
};
Scenario Barrage(const std::string& name) {
  std::string balls;
  for (int i = 0; i < 5; ++i) {
    balls += Ball("ball_" + std::to_string(i), {0.0, 0.0, 1.0 + 0.2 * i}, true);
  }
  Scenario scenario;
  scenario.plant = Make(name, Robot(false), Field(balls, true));
  scenario.shooters = &Attach(*scenario.plant, scenario.rules);
  const std::vector<PlantMotor> motors = {Motor("flywheel")};
  std::array<bool, 1> owned{};
  ConfigError error;
  if (!scenario.plant->Bind(motors, {}, owned, error)) {
    throw std::logic_error(FormatConfigError(error));
  }
  return scenario;
}
constexpr PlantDrive kSpinUp{.volts = 12.0, .back_emf = true};

// REQ-DEV-39: the same model and commands give the same launches: two runs
// with several launches end with the same positions and velocities, bit for
// bit.
TEST(ScriptedShooter, RunsAreBitIdentical) {
  Scenario a = Barrage("identical_a");
  Scenario b = Barrage("identical_b");
  for (int tick = 0; tick < 150; ++tick) {
    ASSERT_TRUE(a.plant->Step(2, std::span(&kSpinUp, 1))) << a.plant->failure();
    ASSERT_TRUE(b.plant->Step(2, std::span(&kSpinUp, 1))) << b.plant->failure();
  }
  ASSERT_GE(a.shooters->shots(), 3u);
  EXPECT_EQ(a.shooters->shots(), b.shooters->shots());
  const mjModel* m = a.plant->model();
  const std::size_t qpos = sizeof(mjtNum) * static_cast<std::size_t>(m->nq);
  const std::size_t qvel = sizeof(mjtNum) * static_cast<std::size_t>(m->nv);
  EXPECT_EQ(std::memcmp(a.plant->data()->qpos, b.plant->data()->qpos, qpos), 0);
  EXPECT_EQ(std::memcmp(a.plant->data()->qvel, b.plant->data()->qvel, qvel), 0);
}

// Step with the shooter attached runs inside the gateway's tick: it
// allocates nothing, launches included.
TEST(ScriptedShooter, StepAllocatesNothing) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Scenario scenario = Barrage("allocation");
  ASSERT_TRUE(scenario.plant->Step(2, std::span(&kSpinUp, 1)));
  testing::AllocationProbe probe;
  probe.start();
  for (int tick = 0; tick < 150; ++tick) {
    scenario.plant->Step(2, std::span(&kSpinUp, 1));
  }
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_GE(scenario.shooters->shots(), 3u);
  EXPECT_TRUE(scenario.plant->failure().empty()) << scenario.plant->failure();
}

// REQ-DEV-39: non-finite positions, quaternions, or flywheel speeds never
// falsely trigger InsideBox or write NaN/inf into mjData, and step 0 is not
// confused with "never launched".
TEST(ScriptedShooter, IgnoresNonFiniteStateAndLaunchesAtStepZero) {
  auto plant =
      Make("nonfinite", Robot(false), Field(Ball("ball", {0.0, 0.0, 0.8})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  mjModel* m = const_cast<mjModel*>(plant->model());
  mjData* d = Writable(*plant);
  const int wheel = Dof(m, "flywheel_joint");
  const int ball_jnt = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "ball")];
  const int ball_qpos = m->jnt_qposadr[ball_jnt];
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  // NaN position must never be treated as inside the inlet box.
  d->qvel[wheel] = 300.0;
  d->qpos[ball_qpos] = nan;
  d->qpos[ball_qpos + 1] = nan;
  d->qpos[ball_qpos + 2] = nan;
  EXPECT_TRUE(shooters.AfterStep(*m, *d, 1, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 0u);
  EXPECT_EQ(d->qvel[wheel], 300.0);

  // Restore position inside inlet; +inf and NaN flywheel speed must not launch.
  d->qpos[ball_qpos] = 0.0;
  d->qpos[ball_qpos + 1] = 0.0;
  d->qpos[ball_qpos + 2] = 0.8;
  for (const double bad_speed : {inf, nan}) {
    d->qvel[wheel] = bad_speed;
    EXPECT_TRUE(shooters.AfterStep(*m, *d, 1, MatchInput{}));
    EXPECT_EQ(shooters.shots(), 0u);
    ExpectNear(StateOf(*plant, "ball").position, {0.0, 0.0, 0.8}, "unchanged");
  }

  // NaN quaternion on the body must abort launch before mutating state.
  d->qvel[wheel] = 300.0;
  d->qpos[ball_qpos + 3] = nan;
  EXPECT_TRUE(shooters.AfterStep(*m, *d, 1, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 0u);
  EXPECT_EQ(d->qvel[wheel], 300.0);

  // Valid state at step 0 must launch once (not be skipped as "never
  // launched"), and must not launch a second time in the same step 0.
  d->qpos[ball_qpos + 3] = 1.0;
  EXPECT_TRUE(shooters.AfterStep(*m, *d, 0, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 1u);
  d->qpos[ball_qpos] = 0.0;
  d->qpos[ball_qpos + 1] = 0.0;
  d->qpos[ball_qpos + 2] = 0.8;
  d->qvel[wheel] = 300.0;
  EXPECT_TRUE(shooters.AfterStep(*m, *d, 0, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 1u);
}

// REQ-DEV-39: re-attaching resets shots and per-body state, and Attach refuses
// out-of-bounds indices or non-positive/non-finite shooter parameters.
TEST(ScriptedShooter, ReAttachResetsStateAndValidatesShooterBounds) {
  auto plant =
      Make("reattach", Robot(false), Field(Ball("ball", {0.0, 0.0, 0.8})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  const mjModel* m = plant->model();
  mjData* d = Writable(*plant);
  const int wheel = Dof(m, "flywheel_joint");
  const int ball_jnt = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "ball")];
  const int ball_qpos = m->jnt_qposadr[ball_jnt];

  d->qvel[wheel] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(), 1u);

  // Place the ball back in the inlet and re-attach: shots_ resets to 0.
  d->qpos[ball_qpos] = 0.0;
  d->qpos[ball_qpos + 1] = 0.0;
  d->qpos[ball_qpos + 2] = 0.8;
  for (int k = 0; k < 6; ++k) d->qvel[m->jnt_dofadr[ball_jnt] + k] = 0.0;
  d->qvel[wheel] = 300.0;
  shooters.Attach(*m, *d);
  EXPECT_EQ(shooters.shots(), 0u);
  EXPECT_TRUE(
      shooters.AfterStep(*const_cast<mjModel*>(m), *d, 1, MatchInput{}));
  EXPECT_EQ(shooters.shots(), 1u);

  ASSERT_EQ(shooters.shooters().size(), 1u);
  const ScriptedShooters::Shooter valid = shooters.shooters()[0];
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto with = [&](auto mutate) {
    ScriptedShooters::Shooter s = valid;
    mutate(s);
    return s;
  };
  const std::vector<ScriptedShooters::Shooter> invalid = {
      with([](auto& s) { s.inlet = -1; }),
      with([m](auto& s) { s.inlet = static_cast<int>(m->nsite); }),
      with([m](auto& s) { s.exit = static_cast<int>(m->nsite); }),
      with([m](auto& s) { s.dof = static_cast<int>(m->nv); }),
      with([m](auto& s) { s.robot_root = static_cast<int>(m->nbody); }),
      with([](auto& s) { s.inertia_kg_m2 = 0.0; }),
      with([](auto& s) { s.inertia_kg_m2 = -0.1; }),
      with([nan](auto& s) { s.inertia_kg_m2 = nan; }),
      with([nan](auto& s) { s.efficiency = nan; }),
      with([inf](auto& s) { s.contact_radius_m = inf; }),
      with([](auto& s) { s.direction = 0.0; }),
      with([](auto& s) { s.direction = 2.0; }),
      with([nan](auto& s) { s.direction = nan; }),
  };
  for (std::size_t idx = 0; idx < invalid.size(); ++idx) {
    SCOPED_TRACE(idx);
    ScriptedShooters bad(std::vector<ScriptedShooters::Shooter>{invalid[idx]});
    EXPECT_THROW(bad.Attach(*m, *d), std::invalid_argument);
  }
}

// REQ-DEV-39: a body that re-enters its own shooter's inlet within 0.5 s is
// not spaced against itself in flight, even when the inlet lies along the
// exit's launch ray.
TEST(ScriptedShooter, SameBodyReenteringInletDoesNotBlockItself) {
  // Root at (0, 0, 0.5), exit at (0.3, 0, 0.7) pitched 0.7 rad; inlet at
  // (0.49, 0, 0.86) in world frame sits 0.25 m along the launch ray, outside
  // the exit clearance and outside the exit-in-inlet check.
  auto plant = Make("self_reenter", Robot(false, "0.49 0 0.36"),
                    Field(Ball("ball", {0.49, 0.0, 0.86})));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  const mjModel* m = plant->model();
  mjData* d = Writable(*plant);
  const int wheel = Dof(m, "flywheel_joint");
  const int ball_jnt = m->body_jntadr[mj_name2id(m, mjOBJ_BODY, "ball")];
  const int ball_qpos = m->jnt_qposadr[ball_jnt];
  const int ball_dof = m->jnt_dofadr[ball_jnt];

  d->qvel[wheel] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(), 1u);

  // Immediately place the same body back in the inlet along the launch ray.
  d->qpos[ball_qpos] = 0.49;
  d->qpos[ball_qpos + 1] = 0.0;
  d->qpos[ball_qpos + 2] = 0.86;
  for (int k = 0; k < 6; ++k) d->qvel[ball_dof + k] = 0.0;
  d->qvel[wheel] = 300.0;
  ASSERT_TRUE(plant->Step(1, {}));
  EXPECT_EQ(shooters.shots(), 2u);
}

// An inverted flywheel motor (`inverted = true`) drives its positive-gear
// hinge in the negative joint direction (`qvel < 0`) for forward commands. It
// launches along the exit's +x when `qvel < 0` and debits the flywheel toward
// zero in the negative direction; at rest or turning `qvel > 0` (wrong
// direction) it launches nothing.
TEST(ScriptedShooter, InvertedMotorLaunchesOnNegativeSpinAndRejectsPositive) {
  auto plant = Make(
      "inverted_motor", Robot(false),
      Field(Ball("ball", {0.0, 0.0, 0.8}) + Ball("second", {0.0, 0.0, 0.84})));
  const std::vector<PlantMotor> motors = {Motor("flywheel", true)};
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules, motors);
  ASSERT_EQ(shooters.shooters().size(), 1u);
  EXPECT_EQ(shooters.shooters()[0].direction, -1.0);

  const mjModel* m = plant->model();
  mjData* d = Writable(*plant);
  const int wheel = Dof(m, "flywheel_joint");

  // Rest and wrong-direction spin (qvel > 0) must NOT launch.
  for (const double wrong_speed : {0.0, 50.0, 300.0}) {
    d->qvel[wheel] = wrong_speed;
    ASSERT_TRUE(plant->Step(1, {}));
    EXPECT_EQ(shooters.shots(), 0u) << "at " << wrong_speed << " rad/s";
  }
  ExpectNear(StateOf(*plant, "ball").position, {0.0, 0.0, 0.8}, "ball");

  // Commanded forward spin on an inverted motor drives qvel < 0: launches
  // along the exit's +x and debits flywheel speed in the negative direction.
  constexpr double kSpeedMag = 300.0;
  d->qvel[wheel] = -kSpeedMag;
  ASSERT_TRUE(plant->Step(1, {}));
  ASSERT_EQ(shooters.shots(), 1u);

  const double inertia = kWheel.total();
  const double loss_per_mps =
      (1.0 + kBeta) / 2.0 * kBallMass * kContactRadius / inertia;
  const double launch = kEfficiency * kContactRadius * kSpeedMag /
                        (1.0 + kEfficiency * kContactRadius * loss_per_mps);
  const BodyState ball = StateOf(*plant, "ball");
  ExpectNear(ball.position, {0.3, 0.0, 0.7}, "position");
  ExpectNear(
      ball.velocity,
      {launch * std::cos(kExitPitch), 0.0, launch * std::sin(kExitPitch)},
      "velocity");
  ExpectNear(ball.spin, {0.0, launch / kBallRadius, 0.0}, "spin");

  const double after = plant->data()->qvel[wheel];
  EXPECT_LT(after, 0.0);
  EXPECT_NEAR(after, -(kSpeedMag - loss_per_mps * launch), 1e-9);
  EXPECT_NEAR(launch, kEfficiency * kContactRadius * (-after), 1e-9);
}

// Even when `inverted = true`, MJCF actuator gear <= 0 is still refused.
TEST(ScriptedShooter, InvertedMotorStillRefusesNonPositiveGear) {
  const std::string xml =
      R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="frame" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>
    <site name="flywheel_inlet" type="box" size="0.1 0.1 0.1" pos="0 0 0.3"/>
    <site name="flywheel_exit" pos="0.3 0 0.2"/>
    <body name="wheel"><joint name="flywheel_joint" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.0025"/></body>
  </body>
</worldbody>
<custom><numeric name="flywheel_shooter" data="0.5 0.0508"/></custom>
<actuator><motor name="flywheel" joint="flywheel_joint" gear="-1"/></actuator>
</mujoco>)";
  auto plant = Make("inverted_bad_gear", xml, Field(""));
  const std::vector<PlantMotor> motors = {Motor("flywheel", true)};
  EXPECT_THROW(MakeScriptedShooters(*plant->model(), motors),
               std::invalid_argument);
}

// Newton's 3rd-law launch recoil conserves linear momentum, Magnus lift curves
// spinning trajectories upward in air (density > 0) vs vacuum (density = 0),
// and mjModel bytes stay bit-identical across exit overlap checks and launches.
TEST(ScriptedShooter, RecoilMagnusLiftAndImmutableModel) {
  auto make_env = [](double density, double spin_y_sign) {
    // Launch at 30 deg elevation; spin_y_sign = -1 gives backspin (+Z Magnus
    // lift), +1 gives topspin (-Z Magnus dip).
    const double c = std::cos(0.5);
    const double s = std::sin(0.5);
    const std::string robot =
        std::string(R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="frame" pos="0 0 0.5">
    <freejoint name="root" align="false"/>
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>
    <site name="flywheel_inlet" type="box" size="0.1 0.1 0.1" pos="0 0 0.3"/>
    <site name="flywheel_exit" pos="0.3 0 0.2" xyaxes=")") +
        std::to_string(c) + " 0 " + std::to_string(s) + " 0 " +
        std::to_string(spin_y_sign) + R"( 0"/>
    <body name="wheel" pos="0 0 0">
      <joint name="flywheel_joint" type="hinge" axis="0 0 1" armature="0.002"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.003"/>
    </body>
  </body>
</worldbody>
<custom><numeric name="flywheel_shooter" data="0.5 0.0508"/></custom>
<actuator><motor name="flywheel" joint="flywheel_joint"/></actuator>
</mujoco>)";
    const std::string field =
        "<mujoco><option gravity=\"0 0 -9.81\" density=\"" +
        std::to_string(density) + "\" viscosity=\"0\"/><worldbody>" +
        Ball("ball", {0.0, 0.0, 0.8}) + "</worldbody></mujoco>";
    return Make(density > 0.0
                    ? (spin_y_sign < 0.0 ? "magnus_back" : "magnus_top")
                    : "magnus_vac",
                robot, field);
  };

  auto vac = make_env(0.0, -1.0);
  auto backspin_air = make_env(1.225, -1.0);
  auto topspin_air = make_env(1.225, 1.0);
  std::unique_ptr<WorldRules> vac_rules;
  std::unique_ptr<WorldRules> back_rules;
  std::unique_ptr<WorldRules> top_rules;
  ScriptedShooters& vac_s = Attach(*vac, vac_rules);
  ScriptedShooters& back_s = Attach(*backspin_air, back_rules);
  ScriptedShooters& top_s = Attach(*topspin_air, top_rules);

  const mjModel* m = backspin_air->model();
  std::vector<uint8_t> model_before(static_cast<std::size_t>(m->nbuffer));
  std::memcpy(model_before.data(), m->buffer, model_before.size());

  const int vac_wheel = Dof(vac->model(), "flywheel_joint");
  const int air_wheel = Dof(m, "flywheel_joint");
  const int air_root_dof = Dof(m, "root");
  Writable(*vac)->qvel[vac_wheel] = 400.0;
  Writable(*backspin_air)->qvel[air_wheel] = 400.0;
  Writable(*topspin_air)->qvel[Dof(topspin_air->model(), "flywheel_joint")] =
      400.0;

  ASSERT_TRUE(vac->Step(1, {}));
  ASSERT_TRUE(backspin_air->Step(1, {}));
  ASSERT_TRUE(topspin_air->Step(1, {}));
  ASSERT_EQ(vac_s.shots(), 1u);
  ASSERT_EQ(back_s.shots(), 1u);
  ASSERT_EQ(top_s.shots(), 1u);

  // Linear recoil impulse on free root matches -m_ball * dv_ball.
  const double robot_mass =
      m->body_subtreemass[backspin_air->robot_root_body()];
  const BodyState launched = StateOf(*backspin_air, "ball");
  const mjtNum* root_v = backspin_air->data()->qvel + air_root_dof;
  EXPECT_NEAR(robot_mass * root_v[0] + kBallMass * launched.velocity[0], 0.0,
              1e-6);
  EXPECT_LT(root_v[0], -0.05);

  // Step 0.20 s: aerodynamic drag reduces range vs vacuum, and backspin Magnus
  // lift curves higher in Z than topspin in the same air!
  const int flight_steps =
      std::max(1, static_cast<int>(std::llround(0.20 / kH)));
  ASSERT_TRUE(vac->Step(flight_steps, {}));
  ASSERT_TRUE(backspin_air->Step(flight_steps, {}));
  ASSERT_TRUE(topspin_air->Step(flight_steps, {}));
  EXPECT_LT(StateOf(*backspin_air, "ball").position[0],
            StateOf(*vac, "ball").position[0] - 0.02);
  EXPECT_GT(StateOf(*backspin_air, "ball").position[2],
            StateOf(*topspin_air, "ball").position[2] + 0.02);

  // mjModel buffer stayed strictly immutable.
  EXPECT_EQ(std::memcmp(model_before.data(), m->buffer, model_before.size()),
            0);

  // Reset restores shots() == 0 cleanly.
  ASSERT_TRUE(backspin_air->Reset());
  EXPECT_EQ(back_s.shots(), 0u);
}

// REQ-DEV-39: multi-geom game piece uses max(geom_rbound) across all geoms on
// the body (not just geom 0) for exit-clearance overlap checks.
TEST(ScriptedShooter, MultiGeomPieceUsesMaxBoundingRadiusAcrossAllGeoms) {
  // Piece has a tiny 0.02 m core as geom 0 and a 0.08 m outer shell as geom 1.
  // Place a thin wall 0.05 m past the exit: clear of 0.02 m, blocked for 0.08
  // m.
  const std::string multi_piece =
      R"(<body name="multi_ball" pos="0 0 0.8">
    <freejoint/>
    <geom name="core" type="sphere" size="0.02" mass="0.05"
          contype="0" conaffinity="0"/>
    <geom name="shell" type="sphere" size="0.08" mass="0.165"
          contype="2" conaffinity="15"/>
  </body>)";
  const std::string wall =
      R"(<geom name="blocker" type="box" pos="0.36 0 0.7" size="0.01 0.3 0.3"
               contype="1" conaffinity="0"/>)";
  auto plant = Make("multi_geom_piece", Robot(false, "0 0 0.3", kWheel, 0.0),
                    Field(multi_piece + wall, true));
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  Writable(*plant)->qvel[Dof(plant->model(), "flywheel_joint")] = 200.0;
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  EXPECT_EQ(shooters.shots(), 0u) << "multi-geom piece outer radius (0.08 m) "
                                     "must be held by blocker 0.05 m "
                                     "past exit";
  EXPECT_EQ(shooters.blocked_exits(), 1u);
}

// REQ-DEV-39, REQ-DEV-37: multi-episode MujocoPlant::Reset(seed) after a step
// aborted between BeforeStep (Magnus force applied) and AfterStep leaves
// xfrc_applied strictly zero with zero phantom acceleration in the next
// episode.
TEST(ScriptedShooter, MultiEpisodeResetAfterMagnusStepLeavesZeroPhantomForces) {
  struct AbortBeforeStepRule final : public WorldRules {
    bool fail_next = false;
    void Attach(const mjModel_&, mjData_&) override {}
    bool BeforeStep(mjModel_&, mjData_&, uint64_t, const MatchInput&) override {
      return !fail_next;
    }
    bool AfterStep(mjModel_&, mjData_&, uint64_t, const MatchInput&) override {
      return true;
    }
    std::string_view failure() const override { return "injected step abort"; }
  };

  const double c = std::cos(0.5);
  const double s = std::sin(0.5);
  const std::string robot =
      std::string(R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="frame" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 2"/>
    <site name="flywheel_inlet" type="box" size="0.1 0.1 0.1" pos="0 0 0.3"/>
    <site name="flywheel_exit" pos="0.3 0 0.2" xyaxes=")") +
      std::to_string(c) + " 0 " + std::to_string(s) + R"( 0 -1 0"/>
    <body name="wheel" pos="0 0 0">
      <joint name="flywheel_joint" type="hinge" axis="0 0 1" armature="0.002"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.003"/>
    </body>
  </body>
</worldbody>
<custom><numeric name="flywheel_shooter" data="0.5 0.0508"/></custom>
<actuator><motor name="flywheel" joint="flywheel_joint"/></actuator>
</mujoco>)";
  const std::string field =
      "<mujoco><option gravity=\"0 0 -9.81\" density=\"1.225\" "
      "viscosity=\"0\"/><worldbody>" +
      Ball("ball", {0.0, 0.0, 0.8}) + "</worldbody></mujoco>";

  auto plant = Make("reset_magnus_phantom", robot, field);
  std::unique_ptr<WorldRules> rules;
  ScriptedShooters& shooters = Attach(*plant, rules);
  AbortBeforeStepRule abort_rule;
  plant->AddRules(abort_rule);

  const mjModel* m = plant->model();
  const int wheel = Dof(m, "flywheel_joint");
  const int ball_body = mj_name2id(m, mjOBJ_BODY, "ball");
  ASSERT_GT(ball_body, 0);

  // Launch spinning ball in air so magnus_active_ is armed.
  Writable(*plant)->qvel[wheel] = 400.0;
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  ASSERT_EQ(shooters.shots(), 1u);

  // Abort during the next step's BeforeStep chain after ScriptedShooters
  // applies its Magnus force so last_magnus_force_ is non-zero at Reset().
  abort_rule.fail_next = true;
  EXPECT_FALSE(plant->Step(1, {}));
  const mjtNum* pre_reset_xfrc =
      plant->data()->xfrc_applied + 6 * static_cast<std::ptrdiff_t>(ball_body);
  ASSERT_GT(std::hypot(pre_reset_xfrc[0], pre_reset_xfrc[1], pre_reset_xfrc[2]),
            0.05);

  // Multi-episode Reset(seed) must clear last_magnus_force_ without subtracting
  // it from the already-zeroed xfrc_applied.
  abort_rule.fail_next = false;
  ASSERT_TRUE(plant->Reset(/*seed=*/42)) << plant->failure();
  EXPECT_EQ(shooters.shots(), 0u);
  for (int i = 0; i < 6 * m->nbody; ++i) {
    EXPECT_DOUBLE_EQ(plant->data()->xfrc_applied[i], 0.0)
        << "xfrc_applied[" << i << "]";
  }

  // With flywheel stopped, ball drops purely vertically (no phantom X/Y force).
  ASSERT_TRUE(plant->Step(20, {})) << plant->failure();
  const BodyState after = StateOf(*plant, "ball");
  EXPECT_NEAR(after.position[0], 0.0, 1e-9);
  EXPECT_NEAR(after.position[1], 0.0, 1e-9);
  EXPECT_NEAR(after.velocity[0], 0.0, 1e-9);
  EXPECT_NEAR(after.velocity[1], 0.0, 1e-9);
}

}  // namespace
}  // namespace talos::simulation::mujoco
