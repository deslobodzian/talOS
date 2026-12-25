"""C++ mechanism BUILD, header, source, and GoogleTest templates."""

CC_BUILD = """\
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@TALOS@//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

@MESSAGES@
cc_library(
    name = "@NAME@",
    srcs = ["@NAME@.cc"],
    hdrs = ["@NAME@.h"],
    include_prefix = "@NAME@",
    strip_include_prefix = ".",
    visibility = ["//visibility:private"],
    deps = @LIB_DEPS@,
)

talos_cc_node(
    name = "node",
    srcs = ["@NAME@_main.cc"],
    node_name = "@NAME@",
    deps = [":@NAME@"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = @DATA@,
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = @TEST_DEPS@,
)
"""


def cc_header(body, std_includes=()):
    """Wrap a C++ node header body with `#pragma once`, includes, and namespace."""
    std_block = (
        "".join(f"#include <{inc}>\n" for inc in std_includes) + "\n"
        if std_includes else ""
    )
    return (
        "#pragma once\n\n"
        f"{std_block}@INCLUDES@\n\n"
        "namespace @NAME@ {\n\n"
        f"{body}\n\n"
        "}  // namespace @NAME@\n"
    )


def cc_impl(body, std_includes=(), *, leading_blank=True):
    """Wrap a C++ node implementation body with its header include and namespace."""
    std_block = (
        "\n" + "".join(f"#include <{inc}>\n" for inc in std_includes)
        if std_includes else ""
    )
    gap = "\n" if leading_blank else ""
    return (
        '#include "@NAME@/@NAME@.h"\n'
        f"{std_block}\n"
        "@INCLUDES@\n\n"
        f"namespace @NAME@ {{\n{gap}"
        f"{body}\n\n"
        "}  // namespace @NAME@\n"
    )


def cc_actuator_class(doc, *, extra_public="", private_body="",
                      extra_private=""):
    """Build a C++ actuator node header from its doc comment and members."""
    return cc_header(
        f"{doc}\n"
        "class @PASCAL@ {\n"
        " public:\n"
        f"{extra_public}"
        "  explicit @PASCAL@(talos::Node& node);\n\n"
        "  void update();\n\n"
        " private:\n"
        f"{private_body}"
        "  talos::Target<Target> target_;\n"
        "  talos::Publisher<State> state_;\n"
        f"{extra_private}"
        "};"
    )


_CC_TARGET_STATE_USINGS = (
    "  using Target = @PASCAL@Target;\n"
    "  using State = @PASCAL@State;\n"
)

CC_HEADER = cc_actuator_class(
    """\
// Drives the motor at the velocity its target asks for and reports what it
// did on /@NAME@/state. Gains live in the robot config, slot0 of
// [motors.@NAME@_motor]; the motor controller closes the velocity loop
// onboard. For at_speed readiness or spin-down limiting, see
// talOS/mechanisms/velocity_mechanism.h.
//
// Nothing asks yet. A teleop or autonomous producer writes its own lane,
// /@NAME@/target/<source>, with talos::TargetLane; talos::Target
// picks the live lane by the policy in [robot.targets] or the subsystem's
// [targets].""",
    extra_public=_CC_TARGET_STATE_USINGS + "\n",
    private_body="  talos::Motor motor_;\n",
)

CC_IMPL = cc_impl("""\
@PASCAL@::@PASCAL@(talos::Node& node)
    : motor_{node, "@NAME@_motor"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void @PASCAL@::update() {
  const Target* t = target_.get();  // null: disabled, stale or released
  const bool drive =
      t != nullptr && motor_.connected() && std::isfinite(t->velocity_rps());
  // Otherwise nothing is set and the flush sends neutral.
  if (drive) motor_.set_velocity(t->velocity_rps());
  state_.send(State{drive, motor_.velocity(), motor_.connected()});
}""", std_includes=("cmath",))

# The first paragraph of a position node's class comment, both kinds.
CC_POSITION_CLASS_DOC = """\
// Drives the mechanism to the position its target asks for and reports
// what it did on /@NAME@/state. Producers write lanes
// /@NAME@/target/<source> with talos::TargetLane; the
// policy comes from [robot.targets] or the subsystem's [targets].
//
"""

CC_POSITION_HEADER = cc_actuator_class(
    CC_POSITION_CLASS_DOC + """\
// The control is a talos::mechanisms::PositionMechanism, configured by the
// subsystem file: the motor [motors.@NAME@] and the
// parameter table [@NAME@] (keys and units in the talos repository's
// talOS/mechanisms/position_mechanism.h). It runs Motion Magic to the goal,
// clamped to min_rot..max_rot, and homes on the switch @NAME@_home:
// positions count from that switch, not from where the motor powered on.
// Until the switch has zeroed the motor, and again after a motor reset or a
// RoboRIO reboot drops that zero, a live goal drives toward the switch at
// homing_v instead. A homing timeout, a homing push that does not move, or
// the switch reading closed well into the travel (stuck) latches FAILED,
// neutral, until the Driver Station reports disabled.""",
    extra_public=_CC_TARGET_STATE_USINGS + "  using Homing = @PASCAL@Homing;\n\n",
    private_body=(
        "  Homing HomingState() const;\n\n"
        "  // A helper, not a requirement: it homes, clamps goals to the travel and\n"
        "  // latches faults. The node may drive its talos::Motor directly instead\n"
        "  // (or scaffold with --type position --raw; see BRINGUP.md in the\n"
        "  // talos repository's docs).\n"
        "  talos::mechanisms::PositionMechanism mechanism_;\n"
    ),
)

CC_POSITION_IMPL = cc_impl("""\
@PASCAL@::@PASCAL@(talos::Node& node)
    : mechanism_{node, "@NAME@"},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void @PASCAL@::update() {
  // The mechanism drives only on this tick's request. Without a live
  // target (disabled, stale, released, another mode's lane) stop(): the
  // motor goes neutral rather than holding an old goal.
  if (const Target* t = target_.get()) {
    mechanism_.set_goal(t->position_rot());  // homes first; NaN: neutral
  } else {
    mechanism_.stop();
  }
  mechanism_.update();
  state_.send(State{mechanism_.driving(), mechanism_.position_rot(),
                    mechanism_.connected(), mechanism_.at_goal(),
                    HomingState()});
}

@PASCAL@::Homing @PASCAL@::HomingState() const {
  using Phase = talos::mechanisms::PositionPhase;
  if (mechanism_.phase() == Phase::kFaulted) return Homing::FAILED;
  return mechanism_.homed() ? Homing::HOMED : Homing::HOMING;
}""")

# --type position --raw: the same mechanism with every homing and limit rule
# written out in the student's own file, no talOS/mechanisms. See
# talOS/mechanisms/position_mechanism.h for the shared library rules.
CC_POSITION_RAW_HEADER = cc_actuator_class(
    CC_POSITION_CLASS_DOC + """\
// Every line of the control is in @NAME@.cc: it homes on the switch
// @NAME@_home, then runs Motion Magic inside a fixed travel.
// Positions count from that switch, not from where the motor powered on.
// Until the switch has zeroed the motor, and again after a motor reset or a
// RoboRIO reboot drops that zero, a live goal pushes toward the switch at
// kHomingVolts instead. A push that runs past its bound, or the switch still
// reading closed after the first move off it, latches FAILED, neutral, until
// the Driver Station reports disabled. docs/BRINGUP.md in the talos
// repository covers bring-up and safety checks for the mechanism.""",
    extra_public=_CC_TARGET_STATE_USINGS + """\
  using Homing = @PASCAL@Homing;

  // PLACEHOLDER values, sized for the simulation new_subsystem's `Next:`
  // describes. Set each for your mechanism before the robot drives it.
  //
  // Travel above the switch, in rotations: goals clamp to 0..kMaxRot.
  // Measure it on the mechanism.
  static constexpr double kMaxRot = 2.0;
  // The homing push, in volts; negative drives toward the switch. Keep it
  // low: with the motor's stator_limit_a it bounds how hard the push meets
  // the stop. Check its direction before the first enable.
  static constexpr double kHomingVolts = -0.5;
  // The push bound, in ticks of the subsystem's period_us: time a push
  // across the full travel at kHomingVolts and allow about twice that.
  // 50 ticks is 1 s at period_us = 20000.
  static constexpr int kMaxPushTicks = 50;
  // The switch must read open by here after each zero, in rotations: the
  // distance from the zero at which it reliably opens, plus a little. Keep
  // it small: from a wrong zero the mechanism can still move this far.
  static constexpr double kHomeMarginRot = 0.15;
  // Within this of the goal, /@NAME@/state reports at_goal.
  static constexpr double kToleranceRot = 0.05;
  // Slower than this the motor is at rest, and the switch may zero it.
  static constexpr double kRestRps = 0.05;

""",
    private_body=(
        "  talos::Motor motor_;\n"
        "  talos::DigitalInput home_;\n"
        "  talos::DriverStation ds_;\n"
    ),
    extra_private=(
        "  bool failed_ = false;\n"
        "  bool left_switch_ = false;\n"
        "  int push_ticks_ = 0;\n"
    ),
)

CC_POSITION_RAW_IMPL = cc_impl("""\
@PASCAL@::@PASCAL@(talos::Node& node)
    : motor_{node, "@NAME@"},
      home_{node, "@NAME@_home"},
      ds_{node},
      target_{node},
      state_{node.publish<State>(topics::kState)} {}

void @PASCAL@::update() {
  // The switch reads false when closed, true when open.
  const bool on_switch = home_.connected() && !home_.get();
  const bool off_switch = home_.connected() && home_.get();
  // Zero on the switch once the motor is at rest, so the first move does
  // not start at homing speed.
  if (!motor_.zeroed() && on_switch && std::abs(motor_.velocity()) < kRestRps) {
    motor_.rezero(0.0);
  }
  if (motor_.zeroed()) {
    push_ticks_ = 0;  // homed: a later re-home pushes from zero
    if (off_switch) left_switch_ = true;
  } else {
    left_switch_ = false;  // a dropped zero homes and checks again
  }
  // Only a Driver Station that reports disabled clears a failure: not a
  // release, a stale lane or a feedback blip, any of which would otherwise
  // start another push into the stop.
  if (ds_.connected() && !ds_.enabled()) {
    failed_ = false;
    push_ticks_ = 0;
  }
  // Still closed after the first move off it: the switch is stuck, or the
  // zero is wrong. Stop before the move reaches kHomeMarginRot.
  if (motor_.zeroed() && !left_switch_ &&
      motor_.position() > kHomeMarginRot - kToleranceRot) {
    failed_ = true;
  }
  const Target* t = target_.get();  // null: disabled, stale or released
  const bool live = t != nullptr && motor_.connected() &&
                    std::isfinite(t->position_rot()) && !failed_;
  bool drove = false;
  double goal = 0.0;
  if (live && motor_.zeroed()) {
    // Until the switch has opened, no farther than kHomeMarginRot.
    const double top = left_switch_ ? kMaxRot : kHomeMarginRot;
    goal = std::clamp(t->position_rot(), 0.0, top);
    motor_.set_motion_magic(goal);
    drove = true;
  } else if (live && !on_switch) {
    // The push is bounded: a switch that never closes (a cut wire reads
    // open) would otherwise push into the stop while the button is held.
    // The bound counts every push since the last zero or disable, so
    // releasing and pressing again does not start a new one.
    if (++push_ticks_ > kMaxPushTicks) {
      failed_ = true;  // pushed long enough to cross the travel: no switch
    } else {
      motor_.set_voltage(kHomingVolts);  // toward the switch
      drove = true;
    }
  }
  // Otherwise nothing is set and the flush sends neutral.
  const bool at_goal = drove && motor_.zeroed() &&
                       std::abs(motor_.position() - goal) < kToleranceRot;
  Homing homing = motor_.zeroed() ? Homing::HOMED : Homing::HOMING;
  if (failed_) homing = Homing::FAILED;
  state_.send(
      State{drove, motor_.position(), motor_.connected(), at_goal, homing});
}""", std_includes=("algorithm", "cmath"))

CC_MAIN = """\
#include "@NAME@/@NAME@.h"

TALOS_NODE(@NAME@::@PASCAL@)
"""

# Fragments of every node_test.cc (CC_TEST, CC_ESTIMATOR_TEST): its first
# lines, its Runfile() and the end of its fixture.
CC_TEST_HEAD = """\
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

@INCLUDES@

namespace @NAME@ {
namespace {

using namespace std::chrono_literals;
"""

CC_TEST_RUNFILE = """\
std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}
"""

CC_TEST_FIXTURE_END = """\
  State Latest() const {
    const auto state = sim.latest<State>(topics::kState);
    EXPECT_TRUE(state.has_value());
    return state.value_or(State{});
  }

  Sim sim{Runfile("TALOS_TEST_CONFIG")};
  @PASCAL@& node = sim.add<@PASCAL@>("@NAME@");
  SimHardware hw{sim};
};
"""


def cc_update_does_not_allocate_test(comment, setup, post_assert):
    """Build the matrix case 12 UpdateDoesNotAllocate test block."""
    return (
        f"{comment}\n"
        "TEST_F(@PASCAL@Test, UpdateDoesNotAllocate) {\n"
        "  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {\n"
        "    GTEST_SKIP() << why;\n"
        "  }\n"
        f"{setup}"
        "  AllocationProbe probe;\n"
        "  probe.start();\n"
        "  sim.step(60ms);\n"
        "  EXPECT_EQ(probe.stop(), 0u) << probe.sites();\n"
        f"  {post_assert}\n"
        "}\n"
    )


def _cc_scalar_drives_test(motor_name, active_mode, state_field,
                           demand="30.0", pre_hold=""):
    return f"""\
// REQ-SAFE-07
TEST_F(@PASCAL@Test, DrivesAtALiveLane) {{
  hw.ideal_motors();
  Teleop();
{pre_hold}  Hold({demand}, 60ms);

  const auto request = hw.applied_motor("@NAME@", "{motor_name}");
  EXPECT_EQ(request.mode, {active_mode});
  EXPECT_DOUBLE_EQ(request.demand, {demand});
  const State state = Latest();
  EXPECT_TRUE(state.enabled());
  EXPECT_DOUBLE_EQ(state.{state_field}(), {demand});
  EXPECT_TRUE(state.connected());
}}
"""


def _cc_scalar_cases_8_9(active_mode, state_field, case_9):
    return f"""\
// REQ-SAFE-04: NaN and either infinity, each sent while driving, go neutral.
// The flush neutralizes a non-finite demand of any node, so `enabled` false
// is what shows this node refused it (a check for NaN alone would not), and
// the state it publishes stays finite.
TEST_F(@PASCAL@Test, NonFiniteDemandGoesNeutral) {{
  Teleop();
  for (const double bad : {{std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}}) {{
    SCOPED_TRACE(bad);
    Hold(30.0, 40ms);
    ASSERT_EQ(Applied(), {active_mode});  // driving before the bad demand
    Hold(bad, 40ms);
    EXPECT_EQ(Request(), Mode::kNeutral);
    EXPECT_EQ(Applied(), Mode::kNeutral);
    const State state = Latest();
    EXPECT_FALSE(state.enabled());
    EXPECT_TRUE(std::isfinite(state.{state_field}()));
  }}
}}

{case_9}"""


_CC_NO_PARAMS_CASE_9 = """\
// matrix: n/a 9 (the @NAME@ reads no parameters)
// Once this node calls node.param(...), replace the line above with a
// BadParameterFailsConstruction test.
"""

_CC_VELOCITY_DRIVES_TEST = _cc_scalar_drives_test(
    "@NAME@_motor", "Mode::kVelocity", "velocity_rps")
_CC_VELOCITY_CASES_8_9 = _cc_scalar_cases_8_9(
    "Mode::kVelocity", "velocity_rps", _CC_NO_PARAMS_CASE_9)

_CC_DEFAULT_COMMENTS = {
    2: "// REQ-CONTRACT-25: matrix case 2, `state` still published with\n"
       "// `enabled == false` while disabled. The neutral request is the\n"
       "// devices flush's (REQ-SAFE-02, proved in talOS/devices), not this\n"
       "// node's evidence.",
    3: "// REQ-CONTRACT-25: matrix case 3, the node's `state` still published, `enabled`\n"
       "// false, once its lane is stale. The neutral request is the devices flush's\n"
       "// (Target::get returns no target: REQ-SAFE-41, proved in talOS/devices), not\n"
       "// this node's evidence.",
    4: "// REQ-CONTRACT-25: matrix case 4, the node's `state` still published,\n"
       "// `enabled` false, once its lane is released. The neutral request is the\n"
       "// devices flush's (Target::get returns no target: REQ-SAFE-41, proved in\n"
       "// talOS/devices), not this node's evidence.",
    5: "// REQ-CONTRACT-25: matrix case 5, the node's `state` published, `enabled`\n"
       "// false, while no target was ever sent. The neutral request is the devices\n"
       "// flush's (Target::get returns no target: REQ-SAFE-41, proved in\n"
       "// talOS/devices), not this node's evidence.",
    6: "// REQ-CONTRACT-25: matrix case 6, the node's `state` still published,\n"
       "// `enabled` false, once the Driver Station view is stale. The neutral request\n"
       "// is the devices flush's (Target::get returns no target: REQ-SAFE-41, proved\n"
       "// in talOS/devices), not this node's evidence.",
    7: "// REQ-CONTRACT-25",
    10: "// REQ-SAFE-07: matrix case 10, the current mode's lane drives the node end to\n"
        "// end through its Target; the other mode's lane going neutral is the\n"
        "// flush's (REQ-SAFE-41).",
    12: "// REQ-RT-06: the steady-state tick (target read, request, flush, state\n"
        "// publish) allocates nothing. The target is published before the window and\n"
        "// stays fresh through it (60 ms < command_timeout_us).",
}


def build_cc_actuator_test(
    *,
    head=None,
    fixture_aliases="  using Target = @PASCAL@::Target;\n  using State = @PASCAL@::State;\n",
    teleop_step="    sim.step(10ms);  // the mode is current before any lane arrives\n",
    hold_param=("double", "demand"),
    motor_name="@NAME@_motor",
    active_mode="Mode::kVelocity",
    cmd="30.0",
    auto_cmd="20.0",
    auto_demand="20.0",
    drives_test=_CC_VELOCITY_DRIVES_TEST,
    cases_8_9=_CC_VELOCITY_CASES_8_9,
    comments=None,
    feedback_device="@NAME@_motor",
    feedback_field="connected",
    feedback_gate_comment="  // The neighbor's motor keeps the robot enabled (testdata/robot.toml), so\n"
                          "  // the node's own feedback gate is what stops it.\n",
    fixture_extra="",
    fixture_end=CC_TEST_FIXTURE_END,
    feedback_pre_assert="",
    other_mode_pre_hold="",
    verbose_notes=True,
    extra_tests="",
):
    """Build the C++ actuator node test matrix template (defaults to velocity)."""
    if head is None:
        head = CC_TEST_HEAD.replace("#include <chrono>\n", "#include <chrono>\n#include <cmath>\n")
    c = comments if comments is not None else _CC_DEFAULT_COMMENTS
    hold_type, hold_name = hold_param
    ds_hold = "         // past command_timeout_us: the DS is stale" if verbose_notes else ""
    rel_note = "  // The node's own evidence: it stopped driving the moment the lane went.\n" if verbose_notes else ""
    ds_note = "  // The node's own evidence: it does not keep driving on its last target.\n" if verbose_notes else ""
    reenable_note = (
        "  // Re-enabled. SimHardware publishes the packet at its next 20 ms hook,\n"
        "  // which the Sim runs after the node's tick at that instant, so the packet\n"
        "  // waits for the node's next drain; a target its producer queued under the\n"
        "  // earlier enable, published before that drain, arrives in the same one.\n"
        if verbose_notes else ""
    )
    current_note = (
        "  // The same target stamped with the current generation drives at once.\n"
        if verbose_notes else ""
    )
    alloc_test = cc_update_does_not_allocate_test(
        c[12],
        f"  Teleop();\n  Hold({cmd}, 40ms);\n"
        f'  PublishTarget(sim, "@NAME@", "teleop", Target{{{cmd}}});\n',
        f"EXPECT_EQ(Request(), {active_mode});",
    )
    return (
        head
        + """\
using talos::hardware::Mode;
using talos::testing::AllocationProbe;
using talos::testing::DriverStationGeneration;
using talos::testing::DsPacket;
using talos::testing::PublishTarget;
using talos::testing::ReleaseTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

"""
        + CC_TEST_RUNFILE
        + f"""
// The node test matrix (tools/check_node_matrix.py in the talos repository):
// the case names are the matrix's, which //tools:check_node_matrix checks.
class @PASCAL@Test : public ::testing::Test {{
 protected:
{fixture_aliases}
  // An enabled teleop robot: the default policy reads the teleop lane.
  void Teleop() {{
    hw.enable();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
{teleop_step}  }}
  // Holds a lane the way a producer does: republished every 20 ms.
  void Hold({hold_type} {hold_name}, std::chrono::milliseconds duration,
            const char* source = "teleop") {{
    for (auto t = 0ms; t < duration; t += 20ms) {{
      PublishTarget(sim, "@NAME@", source, Target{{{hold_name}}});
      sim.step(20ms);
    }}
  }}
{fixture_extra}  Mode Request() const {{
    // What the node asked for (the flush sends neutral for an unset motor).
    return hw.motor_request("@NAME@", "{motor_name}").mode;
  }}
  Mode Applied() const {{
    // What the gateway applies, after its enable and expiry gates.
    return hw.applied_motor("@NAME@", "{motor_name}").mode;
  }}
"""
        + fixture_end
        + f"""
{drives_test}
{c[2]}
TEST_F(@PASCAL@Test, DisabledRobotGoesNeutral) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Applied(), {active_mode});  // driving before the disable
  hw.enable(false);
  Hold({cmd}, 60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}}

{c[3]}
TEST_F(@PASCAL@Test, StaleLaneGoesNeutral) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Request(), {active_mode});

  sim.step(150ms);  // past command_timeout_us: the lane is stale
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());  // state keeps publishing
}}

{c[4]}
TEST_F(@PASCAL@Test, ReleasedLaneGoesNeutral) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Request(), {active_mode});

  ReleaseTarget<Target>(sim, "@NAME@", "teleop");
  sim.step(40ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
{rel_note}  EXPECT_FALSE(Latest().enabled());
}}

{c[5]}
TEST_F(@PASCAL@Test, NeverSentGoesNeutral) {{
  Teleop();
  sim.step(60ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_FALSE(Latest().enabled());
}}

{c[6]}
TEST_F(@PASCAL@Test, DriverStationLossGoesNeutral) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Request(), {active_mode});

  hw.stop_driver_station();  // the bridge stops forwarding DS packets
  Hold({cmd}, 160ms);{ds_hold}
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
{ds_note}  EXPECT_FALSE(Latest().enabled());
}}

{c[7]}
TEST_F(@PASCAL@Test, DisconnectedFeedbackGoesNeutral) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Request(), {active_mode});
{feedback_pre_assert}
  hw.set_connected("@NAME@", "{feedback_device}", false);
  Hold({cmd}, 40ms);
{feedback_gate_comment}  ASSERT_TRUE(talos::robot_enabled(sim.node("@NAME@")));
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Applied(), Mode::kNeutral);
  const State state = Latest();
  EXPECT_FALSE(state.{feedback_field}());
  EXPECT_FALSE(state.enabled());
}}

{cases_8_9}
{c[10]}
TEST_F(@PASCAL@Test, OtherModesLaneIsIgnored) {{
  Teleop();
{other_mode_pre_hold}  Hold({cmd}, 40ms, "auto");  // autonomous's lane, live, in teleop
  EXPECT_EQ(Request(), Mode::kNeutral);
  ReleaseTarget<Target>(sim, "@NAME@", "auto");
  Hold({cmd}, 40ms);  // teleop's lane drives in teleop
  ASSERT_EQ(Request(), {active_mode});

  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(10ms);
  Hold({cmd}, 40ms);  // teleop's lane, live, in autonomous
  EXPECT_EQ(Request(), Mode::kNeutral);
  Hold({auto_cmd}, 40ms, "auto");
  const auto request = hw.motor_request("@NAME@", "{motor_name}");
  EXPECT_EQ(request.mode, {active_mode});
  EXPECT_DOUBLE_EQ(request.demand, {auto_demand});
}}

// Matrix case 11: the node drives again on a target of the current generation.
// Refusing the earlier one is Target's and the flush's (REQ-SAFE-09 in
// talOS/devices/target_test.cc, and REQ-SAFE-41).
TEST_F(@PASCAL@Test, EarlierGenerationTargetIsIgnored) {{
  Teleop();
  Hold({cmd}, 40ms);
  ASSERT_EQ(Request(), {active_mode});
  const std::uint64_t before = DriverStationGeneration(sim);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
{reenable_note}  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(20ms);
  ASSERT_NE(DriverStationGeneration(sim), before);
  PublishTarget(sim, "@NAME@", "teleop", Target{{{cmd}}}, before);
  sim.step(20ms);
  EXPECT_EQ(Request(), Mode::kNeutral);
{current_note}  PublishTarget(sim, "@NAME@", "teleop", Target{{{cmd}}});
  sim.step(20ms);
  EXPECT_EQ(Request(), {active_mode});
}}

{alloc_test}{extra_tests}
}}  // namespace
}}  // namespace @NAME@
"""
    )


# std::isfinite, for the non-finite demand case. The comment inside
# Request() and Applied() keeps clang-format from joining either into one
# line for a short name (examples/wrist_repo), so the file is formatted
# whatever the name's length.
CC_TEST = build_cc_actuator_test()

# Inserted into CC_TEST for a position mechanism: its fixture starts on the
# home switch, and the homing tests start off it.
CC_POSITION_FIXTURE = """\
  SimHardware hw{sim};

  // Starts on its home switch, so the motor zeroes without moving.
  @PASCAL@Test() { SetHome(true); }
  // Normally open to ground behind the input's pull-up: closed reads false.
  void SetHome(bool closed) {
    hw.set_digital_input("@NAME@", "@NAME@_home", !closed);
  }
  // Powered on off the switch, unzeroed, and moving when pushed.
  void StartOffHome() {
    SetHome(false);
    hw.set_motor("@NAME@", "@NAME@", 0.0, -1.0);
  }
};
"""

# Replaces CC_TEST's case 9 for a position mechanism.
CC_POSITION_PARAMETERS = """\
// matrix: n/a 9 (PositionMechanism's parameters, tested in talos)
"""

# The node's own logic over the mechanism: the config homes it, and the
# mechanism's phase reaches /@NAME@/state. The homing rules themselves are
# talOS/mechanisms' and tested there.
CC_POSITION_TESTS = """\
// The mechanism library's behaviour. The tests from here to the end
// cover what talos::mechanisms::PositionMechanism does for this node: it
// homes on the switch before the first goal, counts positions from there,
// clamps goals to min_rot..max_rot and latches FAILED when homing does not
// move. If you drive the Motor yourself instead, replace them with tests of
// your own behaviour. The tests above are the node test matrix
// (tools/check_node_matrix.py in the talos repository) that every actuator
// node keeps; they expect Motion Magic requests (Mode::kMotionMagic),
// PositionMechanism's mode, so change that if your node drives another, and
// replace the matrix's n/a 9 with BadParameterFailsConstruction once the node
// reads parameters of its own.
//
// The values are testdata/@NAME@.toml's.
constexpr double kHomingVolts = -1.0;
constexpr double kMaxRot = 100.0;

// REQ-SAFE-36
TEST_F(@PASCAL@Test, HomesBeforeTheFirstGoal) {
  StartOffHome();
  hw.ideal_motors();
  Teleop();
  Hold(30.0, 60ms);  // toward the switch, not to 30 in the power-on frame
  auto request = hw.motor_request("@NAME@", "@NAME@");
  EXPECT_EQ(request.mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(request.demand, kHomingVolts);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::HOMING);

  // The switch closes 0.5 rotations below where the motor powered on: that
  // is position 0, and targets go out in that frame, clamped to the travel.
  hw.set_motor("@NAME@", "@NAME@", -0.5, 0.0);
  // It zeroes after home_samples (3) consecutive closed readings.
  SetHome(true);
  Hold(30.0, 60ms);
  SetHome(false);  // the motor leaves the switch
  Hold(30.0, 20ms);
  request = hw.motor_request("@NAME@", "@NAME@");
  EXPECT_EQ(request.mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(request.demand, 30.0 - 0.5);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::HOMED);
  Hold(1000.0, 40ms);
  request = hw.motor_request("@NAME@", "@NAME@");
  EXPECT_DOUBLE_EQ(request.demand, kMaxRot - 0.5);
  Hold(-5.0, 40ms);
  request = hw.motor_request("@NAME@", "@NAME@");
  EXPECT_DOUBLE_EQ(request.demand, -0.5);  // position 0
}

// REQ-SAFE-36
TEST_F(@PASCAL@Test, HomingThatDoesNotMoveFails) {
  SetHome(false);  // velocity stays 0
  Teleop();
  Hold(30.0, 100ms);
  ASSERT_EQ(Request(), Mode::kVoltage);
  Hold(30.0, 200ms);  // past homing_stall_us (200 ms)
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
}

"""

# Replaces CC_POSITION_TESTS for --raw: the node's own homing bounds.
CC_POSITION_RAW_TESTS = """\
// The node's own homing bounds. The tests above are the node test matrix
// (tools/check_node_matrix.py in the talos repository) that every actuator
// node keeps; these guard the rules this node adds. Their times and positions
// follow the constants in
// @NAME@.h: kMaxPushTicks (50 ticks, 1 s),
// kHomeMarginRot (0.15) and kMaxRot (2.0); change them together.

// REQ-DEV-01
TEST_F(@PASCAL@Test, HomingThatNeverReachesTheSwitchFails) {
  StartOffHome();  // the switch never closes, as with a cut wire
  Teleop();
  Hold(1.0, 900ms);
  ASSERT_EQ(Request(), Mode::kVoltage);  // still pushing toward the switch
  Hold(1.0, 200ms);                      // past the 1 s bound
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
}

// REQ-DEV-01
TEST_F(@PASCAL@Test, FailureLatchesUntilDisabled) {
  StartOffHome();
  Teleop();
  Hold(1.0, 1100ms);
  ASSERT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
  sim.step(150ms);   // the lane goes stale while the button is held
  Hold(1.0, 200ms);  // live again: no second push
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  Teleop();  // enabled again: a new homing run
  Hold(1.0, 40ms);
  EXPECT_EQ(Request(), Mode::kVoltage);
}

// REQ-DEV-01: the push bound counts every press since the last zero or
// disable. Short presses, each released before the bound, must not add up
// to more than kMaxPushTicks of pushing into the stop with a cut wire.
TEST_F(@PASCAL@Test, ShortPressesShareOnePushBound) {
  StartOffHome();  // the switch never closes, as with a cut wire
  Teleop();
  int pushing_ticks = 0;
  for (int press = 0; press < 5; ++press) {
    for (int tick = 0; tick < 15; ++tick) {  // a 0.3 s press
      Hold(1.0, 20ms);
      if (Request() == Mode::kVoltage) ++pushing_ticks;
    }
    ReleaseTarget<Target>(sim, "@NAME@", "teleop");
    sim.step(40ms);
  }
  EXPECT_LE(pushing_ticks, 50);  // kMaxPushTicks, across all five presses
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
}

// REQ-DEV-01
TEST_F(@PASCAL@Test, StuckSwitchStopsWithinTheMargin) {
  hw.ideal_motors();
  // Powered on near the top; the switch, stuck closed, zeroes it there.
  hw.set_motor("@NAME@", "@NAME@", 1.9, 0.0);
  Teleop();
  for (int tick = 0; tick < 10; ++tick) {
    Hold(1.5, 20ms);
    // Never more than kHomeMarginRot (0.15) above the false zero.
    EXPECT_LE(hw.motor_request("@NAME@", "@NAME@").demand,
              1.9 + 0.15 + 1e-9);
  }
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);

  // Recover by disabling, leave the switch and drive past kHomeMarginRot,
  // then drop the zero (motor reset) at a non-zero position with the
  // switch stuck closed: the second zero must enforce kHomeMarginRot again.
  SetHome(false);
  hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  sim.step(40ms);
  Teleop();
  Hold(1.0, 60ms);
  ASSERT_EQ(Request(), Mode::kMotionMagic);
  ASSERT_NEAR(Latest().position_rot(), 1.0, 1e-9);

  SetHome(true);
  hw.reset_device("@NAME@", "@NAME@");
  sim.step(80ms);  // past the masked reset states; re-zeroes on the switch
  ASSERT_EQ(Latest().homing(), @PASCAL@Homing::HOMED);
  for (int tick = 0; tick < 10; ++tick) {
    Hold(1.5, 20ms);
    EXPECT_LE(hw.motor_request("@NAME@", "@NAME@").demand,
              2.9 + 0.15 + 1e-9);
  }
  EXPECT_EQ(Request(), Mode::kNeutral);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::FAILED);
}

// REQ-DEV-01: off the switch, a goal past either end of the travel
// demands that end, kMaxRot (2.0) or 0.
TEST_F(@PASCAL@Test, GoalOutsideTheTravelClampsToIt) {
  hw.ideal_motors();
  Teleop();
  SetHome(false);  // zeroed on the switch, it leaves it
  Hold(5.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("@NAME@", "@NAME@").demand, 2.0);
  Hold(-1.0, 60ms);
  EXPECT_DOUBLE_EQ(
      hw.motor_request("@NAME@", "@NAME@").demand, 0.0);
}

// REQ-DEV-01: the switch zeroes the motor only once it moves slower than
// kRestRps (0.05).
TEST_F(@PASCAL@Test, ZeroWaitsForRest) {
  // On the switch, still moving.
  hw.set_motor("@NAME@", "@NAME@", 0.0, -1.0);
  Teleop();
  Hold(1.0, 60ms);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::HOMING);
  EXPECT_EQ(Request(), Mode::kNeutral);  // on the switch: no push
  hw.set_motor("@NAME@", "@NAME@", 0.0, 0.0);  // at rest
  Hold(1.0, 60ms);
  EXPECT_EQ(Latest().homing(), @PASCAL@Homing::HOMED);
  EXPECT_EQ(Request(), Mode::kMotionMagic);
}

"""

def _cc_position_test(*, raw):
    teleop_step = (
        "    // The mode is current before any lane arrives, and a motor at rest on\n"
        "    // its home switch has zeroed.\n"
        "    sim.step(60ms);\n"
        if raw else
        "    // The mode is current before any lane arrives, and a motor on its home\n"
        "    // switch has zeroed (home_samples ticks).\n"
        "    sim.step(60ms);\n"
    )
    auto_val = "1.0" if raw else "20.0"
    extra = CC_POSITION_RAW_TESTS if raw else CC_POSITION_TESTS
    return build_cc_actuator_test(
        teleop_step=teleop_step,
        motor_name="@NAME@",
        active_mode="Mode::kMotionMagic",
        auto_cmd=auto_val,
        auto_demand=auto_val,
        feedback_device="@NAME@",
        fixture_end=CC_TEST_FIXTURE_END.replace(
            "  SimHardware hw{sim};\n};\n", CC_POSITION_FIXTURE),
        drives_test=_cc_scalar_drives_test(
            "@NAME@", "Mode::kMotionMagic", "position_rot",
            demand="1.5" if raw else "30.0",
            pre_hold="  SetHome(false);  // zeroed on the switch, it leaves it\n"),
        cases_8_9=_cc_scalar_cases_8_9(
            "Mode::kMotionMagic", "position_rot",
            _CC_NO_PARAMS_CASE_9 if raw else CC_POSITION_PARAMETERS),
        other_mode_pre_hold=(
            "  // Until the switch opens, no farther than kHomeMarginRot.\n"
            "  SetHome(false);\n"
            if raw else ""
        ),
        extra_tests="\n" + extra.rstrip("\n") + "\n",
    )


CC_POSITION_TEST = _cc_position_test(raw=False)
CC_POSITION_RAW_TEST = _cc_position_test(raw=True)
