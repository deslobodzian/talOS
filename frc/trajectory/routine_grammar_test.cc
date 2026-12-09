#include "frc/trajectory/routine_grammar.h"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "frc/trajectory/choreo.h"

namespace frc::trajectory {
namespace {

// Guards: all 10 autonomous routine step verbs (including `do ... timeout`,
// single-identifier and subsystem:source `stop`, and concurrent `parallel`,
// `deadline`, `race` compound steps) parse with whitespace tolerance, format
// canonically, and satisfy idempotent Format(Parse(Format(s))) == Format(s).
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
      {"do score_high timeout 1.5", RoutineStep{.kind = RoutineStepKind::kDo,
                                                .target = "score_high",
                                                .timeout_s = 1.5}},
      {"do aim timeout 1e-5",
       RoutineStep{
           .kind = RoutineStepKind::kDo, .target = "aim", .timeout_s = 1e-5}},
      {"do aim timeout 3600",
       RoutineStep{
           .kind = RoutineStepKind::kDo, .target = "aim", .timeout_s = 3600.0}},
      {"start intake_run",
       RoutineStep{.kind = RoutineStepKind::kStart, .target = "intake_run"}},
      {"stop intake",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "intake"}},
      {"stop SpinFlywheel",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "SpinFlywheel"}},
      {"stop arm-1.0",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "arm-1.0"}},
      {"stop _arm_2",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "_arm_2"}},
      {"stop 1arm",
       RoutineStep{.kind = RoutineStepKind::kStop, .target = "1arm"}},
      {"stop arm_1:teleop", RoutineStep{.kind = RoutineStepKind::kStop,
                                        .target = "arm_1",
                                        .source = "teleop"}},
      {"stop abcdefghijklmnopqrstuvwx",
       RoutineStep{.kind = RoutineStepKind::kStop,
                   .target = "abcdefghijklmnopqrstuvwx"}},
      {"stop abcdefghijklmnopqrstuvwxy",
       RoutineStep{.kind = RoutineStepKind::kStop,
                   .target = "abcdefghijklmnopqrstuvwxy"}},
      {"stop intake:auto", RoutineStep{.kind = RoutineStepKind::kStop,
                                       .target = "intake",
                                       .source = "auto"}},
      {"parallel mpcc path_a & do intake timeout 2.5",
       RoutineStep{.kind = RoutineStepKind::kParallel,
                   .branches = {RoutineStep{.kind = RoutineStepKind::kMpcc,
                                            .target = "path_a"},
                                RoutineStep{.kind = RoutineStepKind::kDo,
                                            .target = "intake",
                                            .timeout_s = 2.5}}}},
      {"  deadline   follow leg split 1  &  start rollers  &  wait 0.5  ",
       RoutineStep{.kind = RoutineStepKind::kDeadline,
                   .branches = {RoutineStep{.kind = RoutineStepKind::kFollow,
                                            .target = "leg",
                                            .split_index = 1U},
                                RoutineStep{.kind = RoutineStepKind::kStart,
                                            .target = "rollers"},
                                RoutineStep{.kind = RoutineStepKind::kWait,
                                            .wait_s = 0.5}}}},
      {"race drive_to goal & do align & stop SpinFlywheel & stop arm:auto",
       RoutineStep{.kind = RoutineStepKind::kRace,
                   .branches = {RoutineStep{.kind = RoutineStepKind::kDriveTo,
                                            .target = "goal"},
                                RoutineStep{.kind = RoutineStepKind::kDo,
                                            .target = "align"},
                                RoutineStep{.kind = RoutineStepKind::kStop,
                                            .target = "SpinFlywheel"},
                                RoutineStep{.kind = RoutineStepKind::kStop,
                                            .target = "arm",
                                            .source = "auto"}}}},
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
      "do a timeout",
      "do a timeout 0",
      "do a timeout -1",
      "do a timeout 1e-6",
      "do a timeout +1.0",
      "do a timeout nan",
      "do a timeout inf",
      "do a timeout 0x10",
      "do a timeout 3600.1",
      "do a timeout 1.0 extra",
      "do a limit 1.0",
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
      "stop -bad",
      "stop .bad",
      "stop a/b",
      "stop -bad:auto",
      "stop intake:-bad",
      "stop Arm-1:teleop",
      "stop intake:Teleop",
      "stop intake:bad-src",
      "stop intake:a__b",
      "stop intake:a_",
      "stop intake:abcdefghijklmnopqrstuvwxy",
      "parallel",
      "parallel mpcc a",
      "deadline do a",
      "race wait 1",
      "parallel & do a",
      "parallel do a &",
      "parallel do a && do b",
      "parallel do a &   & do b",
      "parallel do a & do b & do c & do d & do e",
      "parallel do a & wait 0",
      "deadline mpcc a & fly moon",
      "race do a & stop Arm-1:teleop",
      "parallel do a & race do b & do c",
      "deadline parallel do a & do b & do c",
      "race do a & deadline do b & do c",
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

  // Totality property: every wait and do-timeout string accepted by
  // ParseRoutineStep must format cleanly without throwing and re-parse to an
  // accepted step.
  const std::vector<std::string> duration_probe{
      "1e-12",       "1e-7",  "5e-7",      "1e-6", "9e-6", "9.99e-6",   "1e-5",
      "1.000001e-5", "0.001", "0.1234567", "15.0", "3600", "3600.0001",
  };
  for (const std::string& val : duration_probe) {
    for (const std::string& raw : {"wait " + val, "do aim timeout " + val}) {
      SCOPED_TRACE(raw);
      const RoutineStepParseResult parsed = ParseRoutineStep(raw);
      if (!parsed) continue;
      std::string formatted;
      EXPECT_NO_THROW(formatted = FormatRoutineStep(*parsed.step));
      const RoutineStepParseResult reparsed = ParseRoutineStep(formatted);
      ASSERT_TRUE(reparsed) << reparsed.error;
      EXPECT_EQ(FormatRoutineStep(*reparsed.step), formatted);
    }
  }
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kWait,
                    .wait_s = std::numeric_limits<double>::quiet_NaN()}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kWait,
                    .wait_s = std::numeric_limits<double>::infinity()}),
               std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep(
          {.kind = RoutineStepKind::kDo, .target = "aim", .timeout_s = 0.0}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep(
          {.kind = RoutineStepKind::kDo, .target = "aim", .timeout_s = 1e-6}),
      std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kDo,
                    .target = "aim",
                    .timeout_s = std::numeric_limits<double>::quiet_NaN()}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kDo,
                                        .target = "aim",
                                        .timeout_s = kMaxTime_s + 1.0}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kStop,
                                        .target = "intake",
                                        .source = "bad:src"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kStop,
                                        .target = "Arm-1",
                                        .source = "teleop"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kStop,
                                        .target = "arm__1",
                                        .source = "teleop"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kStop, .target = "-bad"}),
               std::invalid_argument);
  EXPECT_THROW((void)FormatRoutineStep(
                   {.kind = RoutineStepKind::kStop, .target = "bad:colon"}),
               std::invalid_argument);
  const RoutineStep valid_leaf{.kind = RoutineStepKind::kDo, .target = "aim"};
  EXPECT_THROW((void)FormatRoutineStep({.kind = RoutineStepKind::kParallel,
                                        .branches = {valid_leaf}}),
               std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kRace,
                               .branches = {valid_leaf, valid_leaf, valid_leaf,
                                            valid_leaf, valid_leaf}}),
      std::invalid_argument);
  const RoutineStep nested_compound{.kind = RoutineStepKind::kRace,
                                    .branches = {valid_leaf, valid_leaf}};
  EXPECT_THROW(
      (void)FormatRoutineStep({.kind = RoutineStepKind::kParallel,
                               .branches = {valid_leaf, nested_compound}}),
      std::invalid_argument);
  EXPECT_THROW(
      (void)FormatRoutineStep(
          {.kind = RoutineStepKind::kDeadline,
           .branches = {valid_leaf,
                        {.kind = RoutineStepKind::kWait, .wait_s = 0.0}}}),
      std::invalid_argument);
}

// Guards: routine steps are strictly single-line; embedded/leading/trailing
// newlines (`\n`, `\r`) and ASCII control characters (`< 0x20` except `\t`,
// and `0x7f`) are rejected fail-closed with descriptive errors.
// REQ-DEV-13
TEST(RoutineGrammarTest, RejectsNewlinesAndControlCharacters) {
  const std::vector<std::string> control_cases{
      "wait\n1.0",
      "wait\r1.0",
      "wait\r\n1.0",
      "wait 1.0\n",
      "\nwait 1.0",
      "mpcc path_a\nwait 0.5",
      "parallel mpcc a &\ndo b",
      "wait\v1.0",
      "wait\f1.0",
      std::string("wait\0", 5) + "1.0",
      std::string("wait ") + '\x01' + "1.0",
      std::string("wait 1.0") + '\x1f',
      std::string("wait 1.0") + '\x7f',
  };
  for (const std::string& raw : control_cases) {
    SCOPED_TRACE(raw);
    const RoutineStepParseResult res = ParseRoutineStep(raw);
    EXPECT_FALSE(res);
    EXPECT_FALSE(res.error.empty());
  }

  // Horizontal tabs remain accepted as single-line whitespace.
  const RoutineStepParseResult tabbed = ParseRoutineStep("\twait\t1.5\t");
  ASSERT_TRUE(tabbed) << tabbed.error;
  EXPECT_EQ(FormatRoutineStep(*tabbed.step), "wait 1.5");
}

}  // namespace
}  // namespace frc::trajectory
