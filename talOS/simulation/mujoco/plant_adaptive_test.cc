// Regression tests for MujocoPlant adaptive large-island CG fallback,
// deterministic MuJoCo thread pool, and guarded longjmp error recovery.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/node/allocation_probe.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_test_support.h"

namespace talos::simulation::mujoco {
namespace {

using plant_test::Bind;
using plant_test::Make;
using testing::ThrowsContaining;

constexpr int kGridSide = 8;
constexpr int kSphereCount = kGridSide * kGridSide;
constexpr double kSphereRadiusM = 0.075;
constexpr double kTouchPitchM = 2.0 * kSphereRadiusM - 0.0004;
constexpr double kSeparatedPitchM = 0.50;
constexpr double kPileOriginM = 4.0;
constexpr double kSeparatedHeightM = 0.25;

std::string MakeSphereFieldXml(double pitch_m, double z_m) {
  std::string field_xml =
      R"(<mujoco model="pile_test"><compiler angle="radian"/><worldbody>
    <geom name="carpet_piece" type="plane" pos="6 6 0" size="12 12 0.1"
          contype="8" conaffinity="0" condim="6" friction="0.8 0.001 0.01"
          solref="0.02 1" solmix="1"/>
    <geom name="carpet_robot" type="plane" pos="6 6 0" size="12 12 0.1"
          contype="16" conaffinity="0" condim="3" friction="0.8 0.005 0.0001"
          solref="0.02 1" solmix="1" group="3"/>)";
  for (int i = 0; i < kSphereCount; ++i) {
    const int col = i % kGridSide;
    const int row = i / kGridSide;
    const double x_m = kPileOriginM + static_cast<double>(col) * pitch_m;
    const double y_m = kPileOriginM + static_cast<double>(row) * pitch_m;
    field_xml += "\n    <body name=\"ball_" + std::to_string(i) + "\" pos=\"" +
                 std::to_string(x_m) + " " + std::to_string(y_m) + " " +
                 std::to_string(z_m) + "\"><freejoint name=\"bj_" +
                 std::to_string(i) +
                 "\"/><geom type=\"sphere\" size=\"0.075\" mass=\"0.215\" "
                 "contype=\"2\" conaffinity=\"15\" condim=\"4\" "
                 "friction=\"0.65 0.005 0.0005\" solref=\"0.02 1\" "
                 "solimp=\"0.9 0.95 0.001\" solmix=\"1\"/></body>";
  }
  field_xml += "\n  </worldbody></mujoco>";
  return field_xml;
}

std::string MakeBoxRobotXml() {
  return R"(<mujoco><compiler angle="radian"/>
  <default><geom contype="4" conaffinity="21"/></default>
  <worldbody><body name="box" pos="0 0 0.06"><freejoint name="box_root" align="false"/>
    <geom name="box_shell" type="box" size="0.2 0.2 0.05" mass="10" solref="0.02 1"/>
  </body></worldbody></mujoco>)";
}

std::vector<uint8_t> SnapshotModel(const mjModel* m) {
  const mjtSize size = mj_sizeModel(m);
  std::vector<uint8_t> bytes(size > 0 ? static_cast<std::size_t>(size) : 0);
  if (size > 0) {
    mj_saveModel(m, nullptr, bytes.data(), size);
  }
  return bytes;
}

void PackSpheresTouching(const mjModel* m, mjData* d) {
  for (int i = 0; i < kSphereCount; ++i) {
    const std::string name = "ball_" + std::to_string(i);
    const int body = mj_name2id(m, mjOBJ_BODY, name.c_str());
    ASSERT_GE(body, 0);
    const int jnt = m->body_jntadr[body];
    const int qpos = m->jnt_qposadr[jnt];
    const int col = i % kGridSide;
    const int row = i / kGridSide;
    d->qpos[qpos + 0] = kPileOriginM + static_cast<double>(col) * kTouchPitchM;
    d->qpos[qpos + 1] = kPileOriginM + static_cast<double>(row) * kTouchPitchM;
    d->qpos[qpos + 2] = kSphereRadiusM;
  }
}

void VerifyCgFallbackSleepAndReset(MujocoPlant& plant, bool expect_threadpool) {
  constexpr int kWarmSteps = 40;
  const mjModel* m = plant.model();
  ASSERT_GT(m->ntree, kAdaptiveCgMaxIslandTrees);
  if (expect_threadpool) {
    EXPECT_NE(plant.data()->threadpool, 0u);
  } else {
    EXPECT_EQ(plant.data()->threadpool, 0u);
  }
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, kDefaultSolverIterations);
  const std::vector<uint8_t> model_bytes = SnapshotModel(m);

  if (testing::AllocationProbe::Unsupported().empty()) {
    testing::AllocationProbe probe;
    probe.start();
    ASSERT_TRUE(plant.Step(kWarmSteps, {})) << plant.failure();
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  } else {
    ASSERT_TRUE(plant.Step(kWarmSteps, {})) << plant.failure();
  }
  EXPECT_GT(plant.health_metrics().cg_fallback_steps, 0u);
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, kDefaultSolverIterations);
  EXPECT_DOUBLE_EQ(m->opt.impratio, kDefaultImpratio);
  EXPECT_EQ(SnapshotModel(m), model_bytes);

  // Let the pile settle and sleep; Newton resumes with zero extra CG fallbacks.
  bool all_balls_asleep = false;
  for (int chunk = 0; chunk < kWarmSteps; ++chunk) {
    ASSERT_TRUE(plant.Step(kWarmSteps, {})) << plant.failure();
    int awake_balls = 0;
    for (int b = 1; b < m->nbody; ++b) {
      if (m->body_rootid[b] != plant.robot_root_body() &&
          plant.data()->body_awake[b] == mjS_AWAKE) {
        ++awake_balls;
      }
    }
    if (awake_balls == 0) {
      all_balls_asleep = true;
      break;
    }
  }
  ASSERT_TRUE(all_balls_asleep) << "64-sphere pile did not sleep";
  const uint64_t cg_before = plant.health_metrics().cg_fallback_steps;
  ASSERT_TRUE(plant.Step(kWarmSteps, {})) << plant.failure();
  EXPECT_EQ(plant.health_metrics().cg_fallback_steps, cg_before);
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);

  // Reset() preserves thread-pool attachment without allocating and clears
  // metrics.
  if (testing::AllocationProbe::Unsupported().empty()) {
    testing::AllocationProbe probe;
    probe.start();
    ASSERT_TRUE(plant.Reset());
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  } else {
    ASSERT_TRUE(plant.Reset());
  }
  if (expect_threadpool) {
    EXPECT_NE(plant.data()->threadpool, 0u);
  } else {
    EXPECT_EQ(plant.data()->threadpool, 0u);
  }
  EXPECT_EQ(plant.health_metrics().cg_fallback_steps, 0u);
  EXPECT_EQ(SnapshotModel(m), model_bytes);
}

// REQ-DEV-37, REQ-RT-06, REQ-RT-07: default solver_threads (0) stays
// single-threaded even on large worlds (zero busy-spin thread pool), triggers
// adaptive CG fallback on dense contact islands, restores Newton once the pile
// sleeps, keeps m->opt and m->buffer immutable across Step()/Reset(), and
// performs zero heap allocations. Explicit opt-in solver_threads > 1 attaches a
// deterministic zero-alloc thread pool whose trajectory matches default 1t
// bit-for-bit.
TEST(MujocoPlantAdaptive,
     DefaultSingleThreadAndOptInThreadPoolAreDeterministicZeroAlloc) {
  const std::string field_xml =
      MakeSphereFieldXml(kTouchPitchM, kSphereRadiusM);
  const std::string robot_xml = MakeBoxRobotXml();

  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)Make("bad_threads_neg", robot_xml, {},
                   PlantModel{.solver_threads = -1}, field_xml);
      },
      "solver_threads"));
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] {
        (void)Make("bad_threads_hi", robot_xml, {},
                   PlantModel{.solver_threads = kMaxExplicitSolverThreads + 1},
                   field_xml);
      },
      "solver_threads"));

  constexpr int kMultiThreads = 4;
  PlantModel default_opts{.start_x_m = 1.0,
                          .start_y_m = 1.0,
                          .sleeping = true,
                          .solver = SolverType::kNewton,
                          .iterations = kDefaultSolverIterations,
                          .impratio = kDefaultImpratio};
  auto plant_default =
      Make("adaptive_default", robot_xml, {}, default_opts, field_xml);
  Bind(*plant_default, {});
  {
    SCOPED_TRACE("default solver_threads = 0 (single-threaded)");
    VerifyCgFallbackSleepAndReset(*plant_default, /*expect_threadpool=*/false);
  }

  PlantModel mt_opts = default_opts;
  mt_opts.solver_threads = kMultiThreads;
  auto plant_mt = Make("adaptive_mt", robot_xml, {}, mt_opts, field_xml);
  Bind(*plant_mt, {});
  {
    SCOPED_TRACE("explicit opt-in solver_threads = 4");
    VerifyCgFallbackSleepAndReset(*plant_mt, /*expect_threadpool=*/true);
  }

  // Bit-for-bit identical across default (0), explicit 1t, and explicit 4t.
  auto plant_mt2 = Make("adaptive_mt2", robot_xml, {}, mt_opts, field_xml);
  Bind(*plant_mt2, {});
  PlantModel st_opts = default_opts;
  st_opts.solver_threads = 1;
  auto plant_st = Make("adaptive_st", robot_xml, {}, st_opts, field_xml);
  Bind(*plant_st, {});
  EXPECT_EQ(plant_st->data()->threadpool, 0u);

  const mjModel* m = plant_mt->model();
  constexpr int kDeterminismSteps = 80;
  ASSERT_TRUE(plant_default->Step(kDeterminismSteps, {}))
      << plant_default->failure();
  ASSERT_TRUE(plant_mt->Step(kDeterminismSteps, {})) << plant_mt->failure();
  ASSERT_TRUE(plant_mt2->Step(kDeterminismSteps, {})) << plant_mt2->failure();
  ASSERT_TRUE(plant_st->Step(kDeterminismSteps, {})) << plant_st->failure();
  const std::size_t qpos_bytes =
      static_cast<std::size_t>(m->nq) * sizeof(mjtNum);
  const std::size_t qvel_bytes =
      static_cast<std::size_t>(m->nv) * sizeof(mjtNum);
  EXPECT_EQ(std::memcmp(plant_default->data()->qpos, plant_st->data()->qpos,
                        qpos_bytes),
            0);
  EXPECT_EQ(std::memcmp(plant_default->data()->qvel, plant_st->data()->qvel,
                        qvel_bytes),
            0);
  EXPECT_EQ(
      std::memcmp(plant_mt->data()->qpos, plant_mt2->data()->qpos, qpos_bytes),
      0);
  EXPECT_EQ(
      std::memcmp(plant_mt->data()->qvel, plant_mt2->data()->qvel, qvel_bytes),
      0);
  EXPECT_EQ(
      std::memcmp(plant_mt->data()->qpos, plant_st->data()->qpos, qpos_bytes),
      0);
  EXPECT_EQ(
      std::memcmp(plant_mt->data()->qvel, plant_st->data()->qvel, qvel_bytes),
      0);
  EXPECT_EQ(plant_default->health_metrics().cg_fallback_steps,
            plant_st->health_metrics().cg_fallback_steps);
  EXPECT_EQ(plant_mt->health_metrics().cg_fallback_steps,
            plant_st->health_metrics().cg_fallback_steps);
}

// REQ-DEV-37, REQ-RT-06: when a guarded MuJoCo engine error (longjmp) fires
// inside mj_step2 while ScopedSolverOverride has temporarily switched to CG,
// m->opt and m->buffer are unconditionally restored and Reset() recovers the
// plant cleanly.
TEST(MujocoPlantAdaptive,
     RestoresSolverOptionsAndRecoversAfterGuardedCgFallbackError) {
  const std::string field_xml =
      MakeSphereFieldXml(kSeparatedPitchM, kSeparatedHeightM);
  const std::string robot_xml = MakeBoxRobotXml();

  // Measure exact arena usage after mj_step1 vs after mj_step2 (with CG
  // fallback) on the packed 64-sphere cluster so we can size a single-threaded
  // arena that passes MakePlant and mj_step1 (> kAdaptiveCgMaxConstraints) and
  // deterministically overflows mj_stackAllocByte inside mj_step2.
  PlantModel ref_opts{
      .start_x_m = 1.0,
      .start_y_m = 1.0,
      .sleeping = false,
      .arena_bytes = std::size_t{4} << 20,
      .solver = SolverType::kNewton,
      .iterations = kDefaultSolverIterations,
      .impratio = kDefaultImpratio,
      .solver_threads = 1,
  };
  auto ref = Make("cg_err_ref", robot_xml, {}, ref_opts, field_xml);
  Bind(*ref, {});
  auto* ref_m = const_cast<mjModel*>(ref->model());
  auto* ref_d = const_cast<mjData*>(ref->data());
  PackSpheresTouching(ref_m, ref_d);
  mj_step1(ref_m, ref_d);
  ASSERT_GT(ref_d->nefc, kAdaptiveCgMaxConstraints);
  const std::size_t step1_arena_bytes =
      static_cast<std::size_t>(ref_d->maxuse_arena);
  ref_m->opt.solver = mjSOL_CG;
  ref_m->opt.iterations = kAdaptiveCgIterations;
  mj_step2(ref_m, ref_d);
  const std::size_t step2_arena_bytes =
      static_cast<std::size_t>(ref_d->maxuse_arena);
  ASSERT_GT(step2_arena_bytes, step1_arena_bytes);

  // Choose an arena strictly between mj_step1's peak and mj_step2's CG peak.
  constexpr std::size_t kArenaAlignBytes = 64;
  const std::size_t cramped_arena_bytes =
      ((step1_arena_bytes + (step2_arena_bytes - step1_arena_bytes) / 2) /
       kArenaAlignBytes) *
      kArenaAlignBytes;
  PlantModel cramped_opts = ref_opts;
  cramped_opts.arena_bytes = cramped_arena_bytes;
  auto cramped = Make("cg_err_cramped", robot_xml, {}, cramped_opts, field_xml);
  Bind(*cramped, {});
  const mjModel* m = cramped->model();
  auto* d = const_cast<mjData*>(cramped->data());

  const std::vector<uint8_t> model_bytes = SnapshotModel(m);

  // Pack spheres touching so mj_step1 enters adaptive CG fallback and mj_step2
  // traps on arena stack overflow.
  PackSpheresTouching(m, d);
  ASSERT_FALSE(cramped->Step(1, {}));
  EXPECT_FALSE(cramped->failure().empty());
  EXPECT_GT(d->nefc, kAdaptiveCgMaxConstraints)
      << "expected mj_step1 to succeed into CG fallback before mj_step2 "
         "trapped";
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, kDefaultSolverIterations);
  EXPECT_DOUBLE_EQ(m->opt.impratio, kDefaultImpratio);
  EXPECT_EQ(SnapshotModel(m), model_bytes);

  // Reset restores separated startup pose and recovers cleanly for stepping.
  ASSERT_TRUE(cramped->Reset()) << cramped->failure();
  EXPECT_TRUE(cramped->failure().empty());
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, kDefaultSolverIterations);
  EXPECT_EQ(SnapshotModel(m), model_bytes);
  ASSERT_TRUE(cramped->Step(4, {})) << cramped->failure();
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, kDefaultSolverIterations);
}

// REQ-DEV-37, REQ-RT-06: many disjoint small islands whose global constraint
// sum exceeds kAdaptiveCgMaxConstraints must stay on Newton (per-island
// island_nefc and island_ntree govern solver complexity, not global d->nefc),
// both in default single-threaded mode and with an explicit opt-in thread pool.
TEST(MujocoPlantAdaptive, DisjointSmallIslandsStayOnNewton) {
  const std::string field_xml =
      MakeSphereFieldXml(kSeparatedPitchM, kSphereRadiusM);
  const std::string robot_xml = MakeBoxRobotXml();
  PlantModel opts{
      .start_x_m = 1.0,
      .start_y_m = 1.0,
      .sleeping = false,
      .solver = SolverType::kNewton,
      .iterations = kDefaultSolverIterations,
      .impratio = kDefaultImpratio,
  };
  auto plant = Make("disjoint_islands", robot_xml, {}, opts, field_xml);
  Bind(*plant, {});
  EXPECT_EQ(plant->data()->threadpool, 0u);
  constexpr int kSteps = 10;
  ASSERT_TRUE(plant->Step(kSteps, {})) << plant->failure();
  EXPECT_GT(plant->health_metrics().peak_nefc, kAdaptiveCgMaxConstraints)
      << "64 resting spheres should exceed global constraint threshold";
  EXPECT_EQ(plant->health_metrics().cg_fallback_steps, 0u)
      << "disjoint 1-ball islands must not trigger adaptive CG fallback";

  // Also exercise opt-in multi-threaded multi-island Newton stepping (TSan).
  constexpr int kMultiThreads = 4;
  PlantModel mt_opts = opts;
  mt_opts.solver_threads = kMultiThreads;
  auto plant_mt =
      Make("disjoint_islands_mt", robot_xml, {}, mt_opts, field_xml);
  Bind(*plant_mt, {});
  EXPECT_NE(plant_mt->data()->threadpool, 0u);
  ASSERT_TRUE(plant_mt->Step(kSteps, {})) << plant_mt->failure();
  EXPECT_EQ(plant_mt->health_metrics().cg_fallback_steps, 0u);
  const mjModel* m = plant->model();
  const std::size_t qpos_bytes =
      static_cast<std::size_t>(m->nq) * sizeof(mjtNum);
  const std::size_t qvel_bytes =
      static_cast<std::size_t>(m->nv) * sizeof(mjtNum);
  EXPECT_EQ(
      std::memcmp(plant->data()->qpos, plant_mt->data()->qpos, qpos_bytes), 0);
  EXPECT_EQ(
      std::memcmp(plant->data()->qvel, plant_mt->data()->qvel, qvel_bytes), 0);
}

// REQ-DEV-37, REQ-RT-06: one body with many contacts, as a hollow game piece
// standing on the carpet has, exceeds kAdaptiveCgMaxConstraints by itself. Its
// few degrees of freedom are cheap for Newton, and one such piece must not move
// the whole world to iteration-capped CG.
TEST(MujocoPlantAdaptive, OneBodyWithManyContactsStaysOnNewton) {
  constexpr int kFeetPerSide = 7;
  constexpr double kFootPitchM = 0.05;
  constexpr double kFootRadiusM = 0.02;
  std::string field_xml =
      R"(<mujoco model="many_feet"><compiler angle="radian"/><worldbody>
    <geom name="carpet_piece" type="plane" pos="6 6 0" size="12 12 0.1"
          contype="8" conaffinity="0" condim="6" friction="0.8 0.001 0.01"/>
    <geom name="carpet_robot" type="plane" pos="6 6 0" size="12 12 0.1"
          contype="16" conaffinity="0" condim="3" friction="0.8 0.005 0.0001"
          group="3"/>
    <body name="piece" pos="4 4 0.02"><freejoint name="piece_joint"/>)";
  for (int i = 0; i < kFeetPerSide * kFeetPerSide; ++i) {
    field_xml += "\n      <geom type=\"sphere\" size=\"" +
                 std::to_string(kFootRadiusM) + "\" mass=\"0.01\" pos=\"" +
                 std::to_string((i % kFeetPerSide) * kFootPitchM) + " " +
                 std::to_string((i / kFeetPerSide) * kFootPitchM) +
                 " 0\" contype=\"2\" conaffinity=\"15\" condim=\"6\"/>";
  }
  field_xml += "\n    </body></worldbody></mujoco>";
  auto plant = Make("many_feet", MakeBoxRobotXml(), {},
                    PlantModel{.start_x_m = 1.0,
                               .start_y_m = 1.0,
                               .sleeping = false,
                               .solver = SolverType::kNewton,
                               .iterations = kDefaultSolverIterations,
                               .impratio = kDefaultImpratio},
                    field_xml);
  Bind(*plant, {});
  constexpr int kSteps = 40;
  ASSERT_TRUE(plant->Step(kSteps, {})) << plant->failure();
  const mjData* d = plant->data();
  int most_rows = 0;
  for (int island = 0; island < d->nisland; ++island) {
    most_rows = std::max(most_rows, d->island_nefc[island]);
  }
  ASSERT_GT(most_rows, kAdaptiveCgMaxConstraints);
  EXPECT_EQ(plant->health_metrics().cg_fallback_steps, 0u);
}

}  // namespace
}  // namespace talos::simulation::mujoco
