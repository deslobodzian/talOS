// Unit & component tests (REQ-DEV-40, REQ-DEV-43): FrcMatchClock FSM
// transitions and callbacks, FrcMatchRulesBase MatchState/FmsReport population
// and zero-allocation hot path, and MuJoCo piece/site/preload/parking helpers
// with fail-closed validation.

#include "talOS/simulation/mujoco/frc_match_rules.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "sim/sim_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

constexpr uint64_t kCustomAutoUs = 15 * kMicrosPerSecond;
constexpr uint64_t kCustomTeleopUs = 135 * kMicrosPerSecond;
constexpr double kTestDelayS = 0.25;
constexpr double kToleranceM = 1e-6;

std::string WriteTempXml(const std::string& name, std::string_view xml) {
  const std::string path = ::testing::TempDir() + "/" + name + ".xml";
  std::ofstream out(path);
  out << xml;
  return path;
}

class RecordingRules final : public FrcMatchRulesBase {
 public:
  explicit RecordingRules(const GameOptions& options,
                          MatchTimingConfig timing = {})
      : FrcMatchRulesBase(options, timing) {}

  void Attach(const mjModel& /*model*/, mjData& /*data*/) override {
    ResetRandom();
    ResetMatchState();
    events.clear();
    message_ = {};
  }

  bool AfterStep(mjModel& /*model*/, mjData& /*data*/, uint64_t /*step*/,
                 const MatchInput& input) override {
    AdvanceClock(input);
    return true;
  }

  void RecordBlueScore(uint32_t pts) {
    AddBlueScored(1);
    AddBluePoints(pts);
  }

  void RecordRedScore(uint32_t pts) {
    AddRedScored(1);
    AddRedPoints(pts);
  }

  void SetInPlay(uint16_t count) { SetPiecesInPlayCount(count); }
  void SetMessage(std::string_view msg) { message_ = msg; }

  MatchPhase CurrentPhase() const { return phase(); }
  uint64_t AutoEndUs() const { return auto_end_us(); }
  uint64_t TeleopEndUs() const { return teleop_end_us(); }
  uint32_t BlueScored() const { return blue_scored_count(); }
  uint32_t RedScored() const { return red_scored_count(); }
  double DrawUniform() { return random().Uniform(); }

  std::vector<std::string> events;
  MatchPhase phase_at_auto_end{MatchPhase::kBefore};
  MatchPhase phase_at_teleop_start{MatchPhase::kBefore};

 protected:
  void OnAutoStart() override { events.emplace_back("auto_start"); }
  void OnAutoEnd() override {
    phase_at_auto_end = phase();
    events.emplace_back("auto_end");
  }
  void OnTeleopStart() override {
    phase_at_teleop_start = phase();
    events.emplace_back("teleop_start");
  }
  void OnTeleopEnd() override { events.emplace_back("teleop_end"); }

  std::string_view GameSpecificMessage() const override { return message_; }

 private:
  std::string_view message_;
};

// REQ-DEV-40: standard period FSM walks Before -> Auto -> Between -> Teleop ->
// Ended, handles compound Auto -> Teleop transition with exact hook phase
// ordering, ignores non-monotonic clocks, and rejects zero durations.
TEST(FrcMatchRulesTest, ClockTransitionsHooksAndCustomTiming) {
  EXPECT_THROW(
      FrcMatchClock({.auto_duration_us = 0, .teleop_duration_us = 1000}),
      std::invalid_argument);
  EXPECT_THROW(
      FrcMatchClock({.auto_duration_us = 1000, .teleop_duration_us = 0}),
      std::invalid_argument);

  RecordingRules rules({.seed = 7}, {.auto_duration_us = kCustomAutoUs,
                                     .teleop_duration_us = kCustomTeleopUs});

  // Unscheduled / disabled inputs keep phase in kBefore.
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kAutonomous,
                                  .enabled = true,
                                  .scheduled = false,
                                  .schedule_us = 5 * kMicrosPerSecond}));
  EXPECT_EQ(rules.CurrentPhase(), MatchPhase::kBefore);
  EXPECT_TRUE(rules.events.empty());

  // Start AUTO at t = 2 s.
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kAutonomous,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = 2 * kMicrosPerSecond}));
  EXPECT_EQ(rules.CurrentPhase(), MatchPhase::kAuto);
  EXPECT_EQ(rules.events, (std::vector<std::string>{"auto_start"}));

  // Non-monotonic schedule_us never moves clock backwards.
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kAutonomous,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = 1 * kMicrosPerSecond}));
  ::sim::MatchState state{};
  state.mutate_sample_time_ns(999u);
  rules.Report(state);
  EXPECT_EQ(state.sample_time_ns(), 999u);
  EXPECT_EQ(state.schedule_time_us(), 2 * kMicrosPerSecond);
  EXPECT_EQ(state.period(), ::sim::MatchPeriod::Autonomous);
  EXPECT_EQ(state.period_remaining_us(), kCustomAutoUs);

  // Compound transition: AUTO expires and Teleop starts on the same input.
  // OnAutoEnd() must observe kBetween before OnTeleopStart() sees kTeleop.
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kTeleop,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = 20 * kMicrosPerSecond}));
  EXPECT_EQ(rules.CurrentPhase(), MatchPhase::kTeleop);
  EXPECT_EQ(rules.AutoEndUs(), 2 * kMicrosPerSecond + kCustomAutoUs);
  EXPECT_EQ(rules.phase_at_auto_end, MatchPhase::kBetween);
  EXPECT_EQ(rules.phase_at_teleop_start, MatchPhase::kTeleop);
  EXPECT_EQ(rules.events, (std::vector<std::string>{"auto_start", "auto_end",
                                                    "teleop_start"}));

  // Score tracking, MatchState population, and FmsReport formatting.
  rules.RecordBlueScore(2);
  rules.RecordRedScore(3);
  rules.SetInPlay(12);
  rules.SetMessage("BR");
  rules.Report(state);
  EXPECT_EQ(state.blue_points_count(), 2u);
  EXPECT_EQ(state.red_points_count(), 3u);
  EXPECT_EQ(state.shots_count(), 0u);
  EXPECT_EQ(state.pieces_in_play_count(), 12u);
  EXPECT_EQ(rules.BlueScored(), 1u);
  EXPECT_EQ(rules.RedScored(), 1u);
  const FmsReport fms = rules.Fms();
  EXPECT_FLOAT_EQ(fms.match_time_s, 135.0F);
  EXPECT_EQ(fms.game_specific_message[0], 'B');
  EXPECT_EQ(fms.game_specific_message[1], 'R');
  EXPECT_EQ(fms.game_specific_message[2], '\0');

  // Teleop expires -> Ended.
  EXPECT_TRUE(rules.ObserveMatch(
      {.mode = MatchInput::Mode::kTeleop,
       .enabled = true,
       .scheduled = true,
       .schedule_us = 20 * kMicrosPerSecond + kCustomTeleopUs}));
  EXPECT_EQ(rules.CurrentPhase(), MatchPhase::kEnded);
  EXPECT_EQ(rules.TeleopEndUs(), 20 * kMicrosPerSecond + kCustomTeleopUs);
  EXPECT_EQ(rules.events,
            (std::vector<std::string>{"auto_start", "auto_end", "teleop_start",
                                      "teleop_end"}));
  rules.Report(state);
  EXPECT_EQ(state.period(), ::sim::MatchPeriod::Ended);
  EXPECT_EQ(state.period_remaining_us(), 0u);
}

// REQ-DEV-40: ObserveMatch allocates zero heap memory.
TEST(FrcMatchRulesTest, ObserveMatchPerformsZeroHeapAllocations) {
  class QuietRules final : public FrcMatchRulesBase {
   public:
    explicit QuietRules(const GameOptions& options)
        : FrcMatchRulesBase(options) {}
    void Attach(const mjModel& /*model*/, mjData& /*data*/) override {}
    bool AfterStep(mjModel& /*model*/, mjData& /*data*/, uint64_t /*step*/,
                   const MatchInput& input) override {
      AdvanceClock(input);
      return true;
    }
  };
  QuietRules rules({.seed = 42});
  const bool can_probe = talos::testing::AllocationProbe::Unsupported().empty();
  talos::testing::AllocationProbe probe;
  if (can_probe) probe.start();
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kAutonomous,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = kMicrosPerSecond}));
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kTeleop,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = 25 * kMicrosPerSecond}));
  EXPECT_TRUE(rules.ObserveMatch({.mode = MatchInput::Mode::kTeleop,
                                  .enabled = true,
                                  .scheduled = true,
                                  .schedule_us = 200 * kMicrosPerSecond}));
  if (can_probe) {
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

// REQ-DEV-40, REQ-DEV-43: FindWorldSite, FindPieceBodies, PlacePreloads,
// ParkPiece, ComputeDelaySteps, and AllFinite succeed on valid models and
// fail closed on malformed inputs.
TEST(FrcMatchRulesTest, MujocoPieceAndSiteHelpersValidateAndOperate) {
  InstallMujocoProcessHandlers();
  const std::array<double, 3> finite_vals = {1.0, -2.5, 0.0};
  const std::array<double, 3> nan_vals = {
      1.0, std::numeric_limits<double>::quiet_NaN(), 0.0};
  EXPECT_TRUE(AllFinite(finite_vals.data(), finite_vals.size()));
  EXPECT_FALSE(AllFinite(nan_vals.data(), nan_vals.size()));
  EXPECT_FALSE(AllFinite(nullptr, 1));
  EXPECT_TRUE(AllFinite(nullptr, 0));

  const std::string field_xml = WriteTempXml("helpers_field", R"(<mujoco>
  <compiler angle="radian"/>
  <option timestep="0.005"/>
  <worldbody>
    <geom name="floor" type="plane" pos="0 0 0" size="10 10 0.1"/>
    <site name="field_centre" pos="4 2 0" size="0.05"/>
    <site name="world_goal" pos="2 2 1" size="0.3 0.1" type="cylinder"/>
    <body name="piece_00" pos="1 1 0.1">
      <freejoint/>
      <geom type="sphere" size="0.075" mass="0.2"/>
    </body>
    <body name="piece_01" pos="1.5 1 0.1">
      <freejoint/>
      <geom type="sphere" size="0.075" mass="0.2"/>
    </body>
    <body name="piece_02" pos="2.0 1 0.1">
      <freejoint/>
      <geom type="sphere" size="0.075" mass="0.2"/>
    </body>
    <body name="fixed_body" pos="3 3 0.5">
      <geom type="box" size="0.1 0.1 0.1"/>
      <site name="child_site" pos="0 0 0.1" size="0.02"/>
    </body>
  </worldbody>
</mujoco>)");
  const std::string robot_xml = WriteTempXml("helpers_robot", R"(<mujoco>
  <compiler angle="radian"/>
  <worldbody>
    <body name="stand" pos="0 0 0">
      <inertial pos="0 0 0.5" mass="10" diaginertia="1 1 1"/>
      <site name="preload_0" pos="3.5 2.5 0.9"/>
      <site name="preload_1" pos="3.7 2.5 0.9"/>
    </body>
  </worldbody>
</mujoco>)");

  auto plant = MakePlant({.field_xml = field_xml, .robot_xml = robot_xml}, {});
  const mjModel* m = plant->model();
  auto* d = const_cast<mjData*>(plant->data());

  EXPECT_GE(FindWorldSite(*m, "world_goal"), 0);
  EXPECT_THROW(FindWorldSite(*m, "no_such_site"), std::invalid_argument);
  EXPECT_THROW(FindWorldSite(*m, "child_site"), std::invalid_argument);

  const PieceBodies pieces = FindPieceBodies(*m, "piece_", 3, 2);
  ASSERT_EQ(pieces.pieces.size(), 3u);
  EXPECT_NEAR(pieces.radius_m, 0.075, kToleranceM);
  EXPECT_EQ(
      pieces.piece_of_body[static_cast<std::size_t>(pieces.pieces[0].body_id)],
      0);
  EXPECT_EQ(
      pieces.piece_of_body[static_cast<std::size_t>(pieces.pieces[2].body_id)],
      2);
  EXPECT_THROW(FindPieceBodies(*m, "piece_", 4, 2), std::invalid_argument);
  EXPECT_THROW(FindPieceBodies(*m, "piece_", -1, 2), std::invalid_argument);

  // Place 1 reserve piece (capped by reserve span size of 1 despite 2 sites).
  const std::size_t placed = PlacePreloads(
      *m, *d, std::span<const PieceBody>(pieces.pieces).subspan(2, 1));
  EXPECT_EQ(placed, 1u);
  const int q2 = pieces.pieces[2].qpos;
  EXPECT_NEAR(d->qpos[q2 + 0], 3.5, kToleranceM);
  EXPECT_NEAR(d->qpos[q2 + 1], 2.5, kToleranceM);
  EXPECT_NEAR(d->qpos[q2 + 2], 0.9, kToleranceM);
  EXPECT_DOUBLE_EQ(d->qpos[q2 + 3], 1.0);

  // ParkPiece resets pose and zeroes velocity; ignores non-finite coords.
  d->qvel[pieces.pieces[0].dof + 2] = -4.0;
  ParkPiece(*d, pieces.pieces[0].qpos, pieces.pieces[0].dof, 0.5, -2.6, 0.08);
  EXPECT_DOUBLE_EQ(d->qpos[pieces.pieces[0].qpos + 0], 0.5);
  EXPECT_DOUBLE_EQ(d->qpos[pieces.pieces[0].qpos + 1], -2.6);
  EXPECT_DOUBLE_EQ(d->qpos[pieces.pieces[0].qpos + 2], 0.08);
  EXPECT_DOUBLE_EQ(d->qvel[pieces.pieces[0].dof + 2], 0.0);

  ParkPiece(*d, pieces.pieces[0].qpos, pieces.pieces[0].dof,
            std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_DOUBLE_EQ(d->qpos[pieces.pieces[0].qpos + 0], 0.5);

  const uint64_t expected_delay_steps =
      static_cast<uint64_t>(std::llround(kTestDelayS / m->opt.timestep));
  EXPECT_EQ(ComputeDelaySteps(*m, kTestDelayS), expected_delay_steps);
  EXPECT_THROW(ComputeDelaySteps(*m, 0.0), std::invalid_argument);
  EXPECT_THROW(ComputeDelaySteps(*m, std::numeric_limits<double>::infinity()),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::simulation::mujoco
