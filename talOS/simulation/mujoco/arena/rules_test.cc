// Component tier (REQ-DEV-40, REQ-DEV-43): ArenaRules on arena.xml attaches
// preloads, walks match periods on schedule_us, scores downward blue_goal
// crossings, parks scored pieces out of play and returns them at blue_goal_exit
// after 0.5 s, produces deterministic seeded FmsReport game messages, refuses
// malformed field models, and allocates nothing in ObserveMatch/AfterStep.

#include "talOS/simulation/mujoco/arena/rules.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/sim_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

constexpr uint64_t kSecondUs = 1'000'000;

std::string ArenaXml() {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv("ARENA_XML");
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", ARENA_XML unset");
  }
  return runfiles->Rlocation(path);
}

std::string WriteRobot(const std::string& name, int preloads) {
  const std::string path = ::testing::TempDir() + "/" + name + ".xml";
  std::ofstream out(path);
  out << R"(<mujoco><compiler angle="radian"/>
<default><geom contype="4" conaffinity="21"/></default>
<worldbody>
  <body name="stand" pos="0 0 0">
    <inertial pos="2 2 1" mass="10" diaginertia="1 1 1"/>
)";
  for (int i = 0; i < preloads; ++i) {
    out << "    <site name=\"preload_" << i << "\" pos=\"" << (1.0 + 0.25 * i)
        << " 2.0 1.0\"/>\n";
  }
  out << "  </body>\n</worldbody></mujoco>\n";
  return path;
}

// REQ-DEV-40, REQ-DEV-43: reserve pieces attach to preload_0..7 in order;
// unplaced reserves stay out of play.
TEST(ArenaRulesTest, AttachesPreloadsAndLeavesUnusedReservesOutOfPlay) {
  InstallMujocoProcessHandlers();
  auto plant = MakePlant(
      {.field_xml = ArenaXml(), .robot_xml = WriteRobot("two_preloads", 2)},
      {});
  auto rules = MakeArenaRules({.seed = 1});
  plant->AddRules(*rules);
  const mjModel* m = plant->model();
  const mjData* d = plant->data();

  ::sim::MatchState match{};
  rules->Report(match);
  EXPECT_EQ(match.pieces_in_play_count(), 10u);
  EXPECT_TRUE(rules->InPlay(mj_name2id(m, mjOBJ_BODY, "piece_00")));
  EXPECT_TRUE(rules->InPlay(mj_name2id(m, mjOBJ_BODY, "piece_08")));
  EXPECT_TRUE(rules->InPlay(mj_name2id(m, mjOBJ_BODY, "piece_09")));
  EXPECT_FALSE(rules->InPlay(mj_name2id(m, mjOBJ_BODY, "piece_10")));
  EXPECT_FALSE(rules->InPlay(mj_name2id(m, mjOBJ_BODY, "piece_15")));

  const int p8 = mj_name2id(m, mjOBJ_BODY, "piece_08");
  const int site0 = mj_name2id(m, mjOBJ_SITE, "preload_0");
  ASSERT_GE(p8, 0);
  ASSERT_GE(site0, 0);
  EXPECT_NEAR(d->xpos[3 * p8 + 0], d->site_xpos[3 * site0 + 0], 1e-6);
  EXPECT_NEAR(d->xpos[3 * p8 + 1], d->site_xpos[3 * site0 + 1], 1e-6);
  EXPECT_NEAR(d->xpos[3 * p8 + 2], d->site_xpos[3 * site0 + 2], 1e-6);
}

// REQ-DEV-40: periods walk None -> Autonomous (20 s) -> Teleop (140 s) -> Ended
// on schedule_us, and deterministic seeded game_specific_message flips by seed.
TEST(ArenaRulesTest, WalksPeriodsAndDrawsDeterministicSeededMessage) {
  InstallMujocoProcessHandlers();
  const std::string robot = WriteRobot("periods_robot", 0);
  auto run_seed = [&](uint64_t seed) -> FmsReport {
    auto plant = MakePlant({.field_xml = ArenaXml(), .robot_xml = robot}, {});
    auto rules = MakeArenaRules({.seed = seed});
    plant->AddRules(*rules);
    ::sim::MatchState match{};
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::None);
    EXPECT_EQ(rules->Fms().game_specific_message[0], '\0');

    // Start AUTO at t = 1 s (without stepping, via ObserveMatch).
    plant->SetMatchInput({.mode = MatchInput::Mode::kAutonomous,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = 1 * kSecondUs});
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::Autonomous);
    EXPECT_EQ(match.period_remaining_us(), 20 * kSecondUs);
    EXPECT_FLOAT_EQ(rules->Fms().match_time_s, 20.0F);

    // 5 s into AUTO.
    plant->SetMatchInput({.mode = MatchInput::Mode::kAutonomous,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = 6 * kSecondUs});
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::Autonomous);
    EXPECT_EQ(match.period_remaining_us(), 15 * kSecondUs);

    // AUTO expires at 21 s -> None until Teleop starts.
    plant->SetMatchInput({.mode = MatchInput::Mode::kAutonomous,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = 21 * kSecondUs});
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::None);
    EXPECT_EQ(match.period_remaining_us(), 0u);

    // Teleop starts at 23 s.
    plant->SetMatchInput({.mode = MatchInput::Mode::kTeleop,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = 23 * kSecondUs});
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::Teleop);
    EXPECT_EQ(match.period_remaining_us(), 140 * kSecondUs);
    const FmsReport teleop_fms = rules->Fms();
    EXPECT_FLOAT_EQ(teleop_fms.match_time_s, 140.0F);
    EXPECT_TRUE(teleop_fms.game_specific_message[0] == 'A' ||
                teleop_fms.game_specific_message[0] == 'B');

    // Teleop ends at 163 s -> Ended.
    plant->SetMatchInput({.mode = MatchInput::Mode::kTeleop,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = 163 * kSecondUs});
    rules->Report(match);
    EXPECT_EQ(match.period(), ::sim::MatchPeriod::Ended);
    EXPECT_EQ(match.period_remaining_us(), 0u);
    return teleop_fms;
  };
  const FmsReport seed1_a = run_seed(1);
  const FmsReport seed1_b = run_seed(1);
  const FmsReport seed3 = run_seed(3);
  EXPECT_EQ(seed1_a.game_specific_message[0], seed1_b.game_specific_message[0]);
  EXPECT_NE(seed1_a.game_specific_message[0], seed3.game_specific_message[0]);
}

// REQ-DEV-40, REQ-DEV-43: downward crossing of blue_goal scores, parks the
// piece out of play, and returns it at blue_goal_exit after 100 steps (0.5 s);
// ObserveMatch and AfterStep perform zero heap allocations.
TEST(ArenaRulesTest, ScoresDownwardCrossingParksAndReturnsWithoutAllocation) {
  InstallMujocoProcessHandlers();
  auto plant = MakePlant(
      {.field_xml = ArenaXml(), .robot_xml = WriteRobot("score_robot", 0)}, {});
  auto rules = MakeArenaRules({.seed = 1});
  plant->AddRules(*rules);
  const mjModel* m = plant->model();
  auto* d = const_cast<mjData*>(plant->data());
  const int p0 = mj_name2id(m, mjOBJ_BODY, "piece_00");
  ASSERT_GE(p0, 0);
  const int j0 = m->body_jntadr[p0];
  const int q0 = m->jnt_qposadr[j0];
  const int v0 = m->jnt_dofadr[j0];

  plant->SetMatchInput({.mode = MatchInput::Mode::kTeleop,
                        .enabled = true,
                        .scheduled = true,
                        .schedule_us = kSecondUs});

  // Upward pass inside blue_goal does not score.
  d->qpos[q0 + 0] = 4.6;
  d->qpos[q0 + 1] = 4.0;
  d->qpos[q0 + 2] = 1.36;
  d->qvel[v0 + 0] = 0.0;
  d->qvel[v0 + 1] = 0.0;
  d->qvel[v0 + 2] = 2.0;
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  ::sim::MatchState match{};
  rules->Report(match);
  EXPECT_EQ(match.blue_points_count(), 0u);
  EXPECT_TRUE(rules->InPlay(p0));

  // Downward pass scores and parks piece_00 out of play; probe allocations.
  d->qpos[q0 + 0] = 4.6;
  d->qpos[q0 + 1] = 4.0;
  d->qpos[q0 + 2] = 1.37;
  d->qvel[v0 + 0] = 0.0;
  d->qvel[v0 + 1] = 0.0;
  d->qvel[v0 + 2] = -2.0;
  {
    const bool can_probe =
        talos::testing::AllocationProbe::Unsupported().empty();
    talos::testing::AllocationProbe probe;
    if (can_probe) probe.start();
    plant->SetMatchInput({.mode = MatchInput::Mode::kTeleop,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = kSecondUs + 5000});
    const bool stepped = plant->Step(1, {});
    if (can_probe) {
      EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    }
    ASSERT_TRUE(stepped) << plant->failure();
  }
  rules->Report(match);
  EXPECT_EQ(match.blue_points_count(), 1u);
  EXPECT_EQ(match.pieces_in_play_count(), 7u);
  EXPECT_FALSE(rules->InPlay(p0));
  EXPECT_LT(d->qpos[q0 + 1], -2.0);

  // Still parked one step before return delay (0.5 s); returned on the next.
  constexpr double kReturnDelayS = 0.5;
  const int delay_steps =
      static_cast<int>(std::llround(kReturnDelayS / m->opt.timestep));
  ASSERT_GT(delay_steps, 1);
  ASSERT_TRUE(plant->Step(delay_steps - 1, {})) << plant->failure();
  EXPECT_FALSE(rules->InPlay(p0));
  ASSERT_TRUE(plant->Step(1, {})) << plant->failure();
  EXPECT_TRUE(rules->InPlay(p0));
  rules->Report(match);
  EXPECT_EQ(match.pieces_in_play_count(), 8u);
  EXPECT_NEAR(d->qpos[q0 + 0], 5.35, 1e-6);
  EXPECT_NEAR(d->qpos[q0 + 1], 4.0, 1e-6);
  EXPECT_GT(d->qvel[v0 + 0], 2.5);
}

// REQ-DEV-40, REQ-DEV-43, REQ-DEV-51: preflight negative and positive goal
// controls ensure scoring predicates are neither vacuous nor overly strict.
TEST(ArenaRulesTest, PreflightNegativeAndPositiveGoalControls) {
  InstallMujocoProcessHandlers();
  constexpr double kGoalCenterXM = 4.6;
  constexpr double kGoalCenterYM = 4.0;
  constexpr double kGoalCenterZM = 1.36;
  constexpr double kGoalRadiusM = 0.45;
  constexpr double kGoalHalfHeightM = 0.08;
  constexpr double kDropSettleS = 0.40;
  constexpr double kMaxGoalPenetrationM = 0.005;

  auto plant = MakePlant(
      {.field_xml = ArenaXml(), .robot_xml = WriteRobot("preflight_robot", 0)},
      {});
  auto rules = MakeArenaRules({.seed = 7});
  plant->AddRules(*rules);
  const mjModel* m = plant->model();
  auto* d = const_cast<mjData*>(plant->data());
  const int p0 = mj_name2id(m, mjOBJ_BODY, "piece_00");
  ASSERT_GE(p0, 0);
  const int j0 = m->body_jntadr[p0];
  const int q0 = m->jnt_qposadr[j0];
  const int v0 = m->jnt_dofadr[j0];

  const auto enter_teleop = [&]() {
    plant->SetMatchInput({.mode = MatchInput::Mode::kTeleop,
                          .enabled = true,
                          .scheduled = true,
                          .schedule_us = kSecondUs});
  };
  const auto blue_points = [&]() {
    ::sim::MatchState match{};
    rules->Report(match);
    return match.blue_points_count();
  };

  // Negative control 1: reset / idle arena never scores.
  enter_teleop();
  ASSERT_TRUE(plant->Step(20, {})) << plant->failure();
  EXPECT_EQ(blue_points(), 0u);

  // Negative control 2: piece falling far from blue_goal never scores.
  ASSERT_TRUE(plant->Reset());
  enter_teleop();
  d->qpos[q0 + 0] = 2.0;
  d->qpos[q0 + 1] = 2.0;
  d->qpos[q0 + 2] = kGoalCenterZM;
  d->qvel[v0 + 2] = -2.0;
  ASSERT_TRUE(plant->Step(5, {})) << plant->failure();
  EXPECT_EQ(blue_points(), 0u);

  // Negative control 3: piece hovering above blue_goal top never scores.
  ASSERT_TRUE(plant->Reset());
  enter_teleop();
  d->qpos[q0 + 0] = kGoalCenterXM;
  d->qpos[q0 + 1] = kGoalCenterYM;
  d->qpos[q0 + 2] = kGoalCenterZM + kGoalHalfHeightM + 0.20;
  d->qvel[v0 + 2] = 0.0;
  ASSERT_TRUE(plant->Step(10, {})) << plant->failure();
  EXPECT_EQ(blue_points(), 0u);

  // Negative control 4: piece falling just outside blue_goal radius never
  // scores.
  ASSERT_TRUE(plant->Reset());
  enter_teleop();
  d->qpos[q0 + 0] = kGoalCenterXM + kGoalRadiusM + 0.05;
  d->qpos[q0 + 1] = kGoalCenterYM;
  d->qpos[q0 + 2] = kGoalCenterZM + 0.01;
  d->qvel[v0 + 2] = -2.0;
  ASSERT_TRUE(plant->Step(5, {})) << plant->failure();
  EXPECT_EQ(blue_points(), 0u);

  // Positive control: piece dropped above blue_goal falls through under
  // gravity, scores exactly 1 point, and keeps contact penetration bounded.
  ASSERT_TRUE(plant->Reset());
  enter_teleop();
  d->qpos[q0 + 0] = kGoalCenterXM;
  d->qpos[q0 + 1] = kGoalCenterYM;
  d->qpos[q0 + 2] = kGoalCenterZM + kGoalHalfHeightM + 0.15;
  d->qvel[v0 + 0] = 0.0;
  d->qvel[v0 + 1] = 0.0;
  d->qvel[v0 + 2] = 0.0;
  const int drop_steps =
      static_cast<int>(std::ceil(kDropSettleS / m->opt.timestep));
  ASSERT_TRUE(plant->Step(drop_steps, {})) << plant->failure();
  EXPECT_EQ(blue_points(), 1u);
  EXPECT_FALSE(rules->InPlay(p0));
  EXPECT_LE(plant->health_metrics().max_penetration_m, kMaxGoalPenetrationM);
}

// REQ-DEV-40: Attach refuses a field missing the arena contract.
TEST(ArenaRulesTest, RefusesFieldWithoutArenaContract) {
  InstallMujocoProcessHandlers();
  auto plant = MakePlant({.robot_xml = WriteRobot("flat_robot", 0)}, {});
  auto rules = MakeArenaRules({.seed = 1});
  EXPECT_THROW(plant->AddRules(*rules), std::invalid_argument);
}

}  // namespace
}  // namespace talos::simulation::mujoco
