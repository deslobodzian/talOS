#include "talOS/trajectory/routine_grammar.h"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/trajectory/choreo.h"

namespace talos::trajectory {
namespace {

// Guards: all 7 autonomous routine step verbs parse with whitespace tolerance,
// format canonically, and satisfy idempotent Format(Parse(Format(s))) ==
// Format(s).
// REQ-DEV-13
TEST(RoutineGrammarTest, ParsesFormatsAndRoundTripsAllVerbs) {
  const std::vector<std::pair<std::string, RoutineStep>> cases{
      {"mpcc score_left",
       RoutineStep{.kind = RoutineStepKind::kMpcc, .target = "score_left"}},
      {"  follow   two_piece  ",
       RoutineStep{.kind = RoutineStepKind::kFollow, .target = "two_piece"}},
      {"follow multi_part split 0",
       RoutineStep{.kind = RoutineStepKind::kFollow,
                   .target = "multi_part",
                   .split_index = 0U}},
      {"follow multi_part split 12",
       RoutineStep{.kind = RoutineStepKind::kFollow,
                   .target = "multi_part",
                   .split_index = 12U}},
      {"drive_to pose_a-1.0",
       RoutineStep{.kind = RoutineStepKind::kDriveTo, .target = "pose_a-1.0"}},
      {"wait 0.75",
       RoutineStep{.kind = RoutineStepKind::kWait, .wait_s = 0.75}},
      {"wait 1e-5",
       RoutineStep{.kind = RoutineStepKind::kWait, .wait_s = 1e-5}},
      {"wait 0.00001",
       RoutineStep{.kind = RoutineStepKind::kWait, .wait_s = 1e-5}},
      {"wait 3600",
       RoutineStep{.kind = RoutineStepKind::kWait, .wait_s = 3600.0}},
      {"do score_high",
       RoutineStep{.kind = RoutineStepKind::kDo, .target = "score_high"}},
      {"start intake_run",
       RoutineStep{.kind = RoutineStepKind::kStart, .target = "intake_run"}},
      {"stop intake",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "intake"}},
      {"stop arm_1:teleop", RoutineStep{.kind = RoutineStepKind::kStop,
                                        .target = "arm_1",
                                        .source = "teleop"}},
      {"stop abcdefghijklmnopqrstuvwx",
       RoutineStep{.kind = RoutineStepKind::kStop,
                   .target = "abcdefghijklmnopqrstuvwx"}},
      {"stop intake:auto", RoutineStep{.kind = RoutineStepKind::kStop,
                                       .target = "intake",
                                       .source = "auto"}},
  };

  for (const auto& [raw, expected] : cases) {
    SCOPED_TRACE(raw);
    const RoutineStepParseResult parsed = ParseRoutineStep(raw);
    ASSERT_TRUE(parsed) << parsed.error;
    EXPECT_EQ(*parsed.step, expected);

    const std::string canonical = FormatRoutineStep(*parsed.step);
    const RoutineStepParseResult reparsed = ParseRoutineStep(canonical);
    ASSERT_TRUE(reparsed) << reparsed.error;
    EXPECT_EQ(*reparsed.step, expected);
    EXPECT_EQ(FormatRoutineStep(*reparsed.step), canonical);
  }
}

// Guards: malformed routine steps, unknown verbs, invalid identifiers,
// leading '+', zero/negative/excessive/hex/trailing-junk wait durations,
// invalid split indices, and malformed stop targets are rejected without
// throwing, and FormatRoutineStep refuses invalid wait bounds.
// REQ-DEV-13
TEST(RoutineGrammarTest, RejectsMalformedStepsAndInvalidFormatting) {
  const std::vector<std::string> bad_lines{
      "",
      "   \t\r\n  ",
      "fly_to moon",
      "mpcc",
      "mpcc a b",
      "mpcc -bad_start",
      "mpcc bad:colon",
      "drive_to",
      "drive_to a/b",
      "do",
      "do a b",
      "start",
      "start a b",
      "follow",
      "follow traj extra",
      "follow traj part 1",
      "follow traj split",
      "follow traj split -1",
      "follow traj split 1.5",
      "follow traj split abc",
      "follow traj split 999999999999999999999999999",
      "follow traj split 1 extra",
      "wait",
      "wait 0",
      "wait -0",
      "wait 0.0",
      "wait 1e-300",
      "wait 1e-9",
      "wait 1e-7",
      "wait 1e-6",
      "wait 9.99e-6",
      "wait 0.000009",
      "wait +1.5",
      "wait -0.1",
      "wait 3600.1",
      "wait nan",
      "wait NaN",
      "wait inf",
      "wait -inf",
      "wait 0x10",
      "wait 0.5s",
      "wait 1e400",
      "wait 0.5 extra",
      "stop",
      "stop :auto",
      "stop intake:",
      "stop intake:auto:extra",
      "stop intake extra",
      "stop -bad:auto",
      "stop intake:-bad",
      "stop Arm-1:teleop",
      "stop Arm",
      "stop arm-1",
      "stop arm__1",
      "stop arm_",
      "stop _arm",
      "stop 1arm",
      "stop intake:Teleop",
      "stop intake:bad-src",
      "stop intake:a__b",
      "stop intake:a_",
      "stop abcdefghijklmnopqrstuvwxy",
      "stop intake:abcdefghijklmnopqrstuvwxy",
  };
  for (const std::string& line : bad_lines) {
    SCOPED_TRACE(line);
    const RoutineStepParseResult res = ParseRoutineStep(line);
    EXPECT_FALSE(res);
    EXPECT_FALSE(res.error.empty());
  }

  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kMpcc, .target = ""}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = 0.0}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = -0.0}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = -1.0}),
      std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kWait,
                                        .wait_s = kMaxTime_s + 1.0}),
               std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = 1e-9}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = 1e-7}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = 1e-6}),
      std::invalid_argument);
  EXPECT_EQ(FormatRoutineStep({.kind = RoutineStepKind::kWait, .wait_s = 1e-5}),
            "wait 0.00001");

  // Totality property: every wait string accepted by ParseRoutineStep must
  // format cleanly without throwing and re-parse to an accepted wait step.
  const std::vector<std::string> wait_probe{
      "wait 1e-12",     "wait 1e-7",      "wait 5e-7", "wait 1e-6",
      "wait 9e-6",      "wait 9.99e-6",   "wait 1e-5", "wait 1.000001e-5",
      "wait 0.001",     "wait 0.1234567", "wait 15.0", "wait 3600",
      "wait 3600.0001",
  };
  for (const std::string& raw : wait_probe) {
    SCOPED_TRACE(raw);
    const RoutineStepParseResult parsed = ParseRoutineStep(raw);
    if (!parsed) continue;
    std::string formatted;
    EXPECT_NO_THROW(formatted = FormatRoutineStep(*parsed.step));
    const RoutineStepParseResult reparsed = ParseRoutineStep(formatted);
    ASSERT_TRUE(reparsed) << reparsed.error;
    EXPECT_EQ(FormatRoutineStep(*reparsed.step), formatted);
  }
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kWait,
                    .wait_s = std::numeric_limits<double>::quiet_NaN()}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kWait,
                    .wait_s = std::numeric_limits<double>::infinity()}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kStop,
                                        .target = "intake",
                                        .source = "bad:src"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kStop,
                                        .target = "Arm-1",
                                        .source = "teleop"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kStop, .target = "arm__1"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kStop, .target = "arm_"}),
               std::invalid_argument);
}

}  // namespace
}  // namespace talos::trajectory
