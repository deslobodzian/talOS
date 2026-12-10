#include "frc/autonomous/action.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/target.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"

namespace frc::autonomous {
namespace {

using namespace std::chrono_literals;
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr std::uint32_t kAutoEnabledFlags =
    ds::kDsAttached | ds::kEnabled | ds::kAutonomous;
constexpr double kRollerTargetRps = 50.0;
constexpr double kRollerFeedforwardV = 1.25;
constexpr double kRollerReadyThresholdRps = 45.0;
constexpr double kWristTargetRot = 0.75;
constexpr double kWristFeedforwardV = 0.4;
constexpr double kDefaultTimeoutS = 2.5;
constexpr double kTolerance = 1e-9;
constexpr std::size_t kLargeCaptureBytes = 128;
constexpr std::int64_t kTickPeriodNs = 10'000'000LL;
constexpr std::int64_t kStepDtNs = 20'000'000LL;
constexpr std::int64_t kNowBaseNs = 1'000'000'000LL;

constexpr const char* kSimToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.roller]
period_us = 10000

[subsystems.wrist]
period_us = 10000

[subsystems.planner]
period_us = 10000
)";

ds::DriverStationData MakeAutoEnabledDs() {
  ds::DriverStationData data{};
  data.fms.flags = kAutoEnabledFlags;
  return data;
}

ActionContext MakeContext(std::int64_t now_ns, std::int64_t elapsed_ns,
                          std::int64_t dt_ns, bool alliance_red = false) {
  return ActionContext{
      .now = talos::Time::from_nanos(now_ns),
      .elapsed = talos::Duration{elapsed_ns},
      .dt = talos::Duration{dt_ns},
      .alliance_red = alliance_red,
  };
}

// Stateful multi-phase AutoAction subclass representing a student-written
// mechanism action.
class CountingAction final : public AutoAction {
 public:
  explicit CountingAction(int steps_to_finish,
                          ActionStatus terminal = ActionStatus::kSucceeded)
      : steps_to_finish_(steps_to_finish), terminal_(terminal) {}

  void Start(const ActionContext& ctx) override {
    ++starts;
    steps_this_run = 0;
    last_start_alliance_red = ctx.alliance_red;
    last_start_now_ns = ctx.now.nanos();
  }

  ActionStatus Step(const ActionContext& ctx) override {
    ++total_steps;
    ++steps_this_run;
    last_elapsed_s = ctx.elapsed_s();
    last_dt_s = ctx.dt_s();
    return steps_this_run >= steps_to_finish_ ? terminal_
                                              : ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& ctx) override {
    ++cancels;
    last_cancel_elapsed_s = ctx.elapsed_s();
  }

  int starts = 0;
  int total_steps = 0;
  int steps_this_run = 0;
  int cancels = 0;
  bool last_start_alliance_red = false;
  std::int64_t last_start_now_ns = 0;
  double last_elapsed_s = 0.0;
  double last_dt_s = 0.0;
  double last_cancel_elapsed_s = 0.0;

 private:
  int steps_to_finish_;
  ActionStatus terminal_;
};

// Minimal subclass verifying AutoAction's default Start() and Cancel() no-ops.
class StepOnlyAction final : public AutoAction {
 public:
  ActionStatus Step(const ActionContext& /*ctx*/) override {
    return ActionStatus::kSucceeded;
  }
};

template <class TargetMsg, class StateMsg>
struct TestSubsystemNode {
  explicit TestSubsystemNode(talos::Node& node)
      : target(node), state_pub(node.publish<StateMsg>("state")) {}

  void update() {
    const TargetMsg* cmd = target.get();
    seen = cmd != nullptr ? std::optional<TargetMsg>{*cmd} : std::nullopt;
    source.assign(target.source());
    state_pub.send(state_to_publish);
  }

  talos::Target<TargetMsg> target;
  talos::Publisher<StateMsg> state_pub;
  std::optional<TargetMsg> seen;
  std::string source;
  StateMsg state_to_publish{};
};

talos::DynamicActionSpec MakeRollerSpec(
    std::string name, double velocity_rps,
    std::optional<talos::DynamicUntilSpec> until = std::nullopt) {
  talos::DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "roller";
  spec.source = "auto";
  spec.defaults = {{"feedforward_v", kRollerFeedforwardV}};
  spec.target = {{"velocity_rps", velocity_rps}};
  spec.until = std::move(until);
  return spec;
}

talos::DynamicActionSpec MakeWristSpec(
    std::string name, double position_rot,
    std::optional<talos::DynamicUntilSpec> until = std::nullopt) {
  talos::DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "wrist";
  spec.source = "auto";
  spec.defaults = {{"feedforward_v", kWristFeedforwardV}};
  spec.target = {{"position_rot", position_rot}};
  spec.until = std::move(until);
  return spec;
}

enum class PlannerOp : std::uint8_t {
  kIdle,
  kStart,
  kStep,
  kCancel,
};

struct DynamicPlannerNode {
  static inline std::vector<talos::DynamicActionSpec> next_specs;
  static inline bool use_register_all = true;

  explicit DynamicPlannerNode(talos::Node& node) : dynamic(node, next_specs) {
    if (use_register_all) {
      registry.RegisterAllDynamic(&dynamic, next_specs, kDefaultTimeoutS);
    } else if (!next_specs.empty()) {
      registry.RegisterDynamic(next_specs[0].name, "Spin roller via TOML",
                               &dynamic, 0, next_specs[0].subsystem,
                               kDefaultTimeoutS);
    }
  }

  void update() {
    if (!active_id.has_value()) {
      return;
    }
    const ActionContext ctx{
        .now = talos::Time::from_nanos(tick_count * kTickPeriodNs),
        .elapsed = talos::Duration{tick_count * kTickPeriodNs},
        .dt = talos::Duration{tick_count == 0 ? 0LL : kTickPeriodNs},
        .alliance_red = false,
    };
    ++tick_count;
    AutoAction& action = registry.Action(*active_id);
    switch (op) {
      case PlannerOp::kIdle:
        break;
      case PlannerOp::kStart:
        action.Start(ctx);
        op = PlannerOp::kStep;
        last_status = action.Step(ctx);
        break;
      case PlannerOp::kStep:
        last_status = action.Step(ctx);
        break;
      case PlannerOp::kCancel:
        action.Cancel(ctx);
        op = PlannerOp::kIdle;
        break;
    }
  }

  talos::DynamicActions dynamic;
  ActionRegistry registry;
  std::optional<ActionId> active_id;
  PlannerOp op = PlannerOp::kIdle;
  ActionStatus last_status = ActionStatus::kRunning;
  std::int64_t tick_count = 0;
};

// ---------------------------------------------------------------------------
// Name validation
// ---------------------------------------------------------------------------

TEST(ActionNameValidation, AcceptsValidAndRejectsInvalidNames) {
  EXPECT_TRUE(IsValidActionName("a"));
  EXPECT_TRUE(IsValidActionName("_"));
  EXPECT_TRUE(IsValidActionName("0"));
  EXPECT_TRUE(IsValidActionName("intake_start"));
  EXPECT_TRUE(IsValidActionName("Arm.To-Stow_2"));
  EXPECT_TRUE(IsValidActionName(std::string(kMaxActionNameBytes, 'a')));

  EXPECT_FALSE(IsValidActionName(""));
  EXPECT_FALSE(IsValidActionName(std::string(kMaxActionNameBytes + 1, 'a')));
  EXPECT_FALSE(IsValidActionName(".leading_dot"));
  EXPECT_FALSE(IsValidActionName("-leading_dash"));
  EXPECT_FALSE(IsValidActionName("has space"));
  EXPECT_FALSE(IsValidActionName("sub/action"));
  EXPECT_FALSE(IsValidActionName("sub:source"));
  EXPECT_FALSE(IsValidActionName("a&b"));
  EXPECT_FALSE(IsValidActionName(std::string_view{"nul\0char", 8}));
  EXPECT_FALSE(IsValidActionName("non_ascii_\xC3\xA9"));
}

// ---------------------------------------------------------------------------
// AutoAction subclass, LambdaAction, and factory helpers
// ---------------------------------------------------------------------------

TEST(AutoActionTest, SubclassLifecycleAndContextConversions) {
  CountingAction action(/*steps_to_finish=*/3);
  const ActionContext t0 =
      MakeContext(/*now_ns=*/1'000'000'000LL, /*elapsed_ns=*/0, /*dt_ns=*/0,
                  /*alliance_red=*/true);
  const ActionContext t1 = MakeContext(
      /*now_ns=*/1'020'000'000LL, /*elapsed_ns=*/20'000'000LL,
      /*dt_ns=*/20'000'000LL, /*alliance_red=*/true);
  const ActionContext t2 = MakeContext(
      /*now_ns=*/1'040'000'000LL, /*elapsed_ns=*/40'000'000LL,
      /*dt_ns=*/20'000'000LL, /*alliance_red=*/true);

  action.Start(t0);
  EXPECT_EQ(action.starts, 1);
  EXPECT_TRUE(action.last_start_alliance_red);
  EXPECT_EQ(action.last_start_now_ns, 1'000'000'000LL);

  EXPECT_EQ(action.Step(t0), ActionStatus::kRunning);
  EXPECT_NEAR(action.last_elapsed_s, 0.0, kTolerance);
  EXPECT_NEAR(action.last_dt_s, 0.0, kTolerance);

  EXPECT_EQ(action.Step(t1), ActionStatus::kRunning);
  EXPECT_NEAR(action.last_elapsed_s, 0.02, kTolerance);
  EXPECT_NEAR(action.last_dt_s, 0.02, kTolerance);

  EXPECT_EQ(action.Step(t2), ActionStatus::kSucceeded);
  EXPECT_NEAR(action.last_elapsed_s, 0.04, kTolerance);

  action.Cancel(t2);
  EXPECT_EQ(action.cancels, 1);
  EXPECT_NEAR(action.last_cancel_elapsed_s, 0.04, kTolerance);

  // Re-invocation resets per-run state via Start().
  action.Start(t0);
  EXPECT_EQ(action.starts, 2);
  EXPECT_EQ(action.Step(t0), ActionStatus::kRunning);

  StepOnlyAction step_only;
  step_only.Start(t0);
  EXPECT_EQ(step_only.Step(t0), ActionStatus::kSucceeded);
  step_only.Cancel(t0);
}

TEST(AutoActionTest, MakeInstantActionRunsOnStartAndSucceedsOnFirstStep) {
  int runs = 0;
  bool saw_red = false;
  auto ctx_action = MakeInstantAction([&](const ActionContext& ctx) {
    ++runs;
    saw_red = ctx.alliance_red;
  });

  const ActionContext ctx =
      MakeContext(500'000'000LL, 0, 0, /*alliance_red=*/true);
  ctx_action->Start(ctx);
  EXPECT_EQ(runs, 1);
  EXPECT_TRUE(saw_red);
  EXPECT_EQ(ctx_action->Step(ctx), ActionStatus::kSucceeded);
  EXPECT_EQ(runs, 1);
  ctx_action->Cancel(ctx);

  // Zero-argument overload works without boilerplate.
  int zero_arg_runs = 0;
  auto simple = MakeInstantAction([&] { ++zero_arg_runs; });
  simple->Start(ctx);
  EXPECT_EQ(zero_arg_runs, 1);
  EXPECT_EQ(simple->Step(ctx), ActionStatus::kSucceeded);

  // Rejects null function pointers and empty std::function.
  void (*null_fn)(const ActionContext&) = nullptr;
  EXPECT_THROW((void)MakeInstantAction(null_fn), std::invalid_argument);
  EXPECT_THROW((void)MakeInstantAction(ActionHook{}), std::invalid_argument);
}

TEST(AutoActionTest, MakeActionSingleAndFullLifecycle) {
  int step_count = 0;
  auto step_only = MakeAction([&](const ActionContext& ctx) {
    ++step_count;
    return ctx.elapsed_s() >= 0.05 ? ActionStatus::kSucceeded
                                   : ActionStatus::kRunning;
  });
  step_only->Start(MakeContext(0, 0, 0));
  EXPECT_EQ(
      step_only->Step(MakeContext(20'000'000LL, 20'000'000LL, 20'000'000LL)),
      ActionStatus::kRunning);
  EXPECT_EQ(
      step_only->Step(MakeContext(50'000'000LL, 50'000'000LL, 30'000'000LL)),
      ActionStatus::kSucceeded);
  EXPECT_EQ(step_count, 2);

  // Zero-argument step overload.
  bool ready = false;
  auto zero_arg_step = MakeAction([&] {
    return ready ? ActionStatus::kSucceeded : ActionStatus::kRunning;
  });
  EXPECT_EQ(zero_arg_step->Step(MakeContext(0, 0, 0)), ActionStatus::kRunning);
  ready = true;
  EXPECT_EQ(zero_arg_step->Step(MakeContext(0, 0, 0)),
            ActionStatus::kSucceeded);

  // Full 3-hook lifecycle (including nullptr optional hooks).
  int started = 0;
  int cancelled = 0;
  auto full =
      MakeAction([&] { ++started; },
                 [](const ActionContext&) { return ActionStatus::kFailed; },
                 [&](const ActionContext&) { ++cancelled; });
  const ActionContext ctx = MakeContext(0, 0, 0);
  full->Start(ctx);
  EXPECT_EQ(started, 1);
  EXPECT_EQ(full->Step(ctx), ActionStatus::kFailed);
  full->Cancel(ctx);
  EXPECT_EQ(cancelled, 1);

  auto null_hooks = MakeAction(
      nullptr, [](const ActionContext&) { return ActionStatus::kSucceeded; },
      nullptr);
  null_hooks->Start(ctx);
  EXPECT_EQ(null_hooks->Step(ctx), ActionStatus::kSucceeded);
  null_hooks->Cancel(ctx);

  // Null step callbacks are rejected fail-closed.
  ActionStatus (*null_step)(const ActionContext&) = nullptr;
  EXPECT_THROW((void)MakeAction(null_step), std::invalid_argument);
  EXPECT_THROW((void)MakeAction(ActionStepFn{}), std::invalid_argument);
  EXPECT_THROW((void)MakeAction(nullptr, ActionStepFn{}, nullptr),
               std::invalid_argument);
  EXPECT_THROW((void)LambdaAction(ActionStepFn{}), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// ActionRegistry registration, validation, O(1) lookup, and manifest export
// ---------------------------------------------------------------------------

TEST(ActionRegistryTest, RegistrationValidationAndO1Dispatch) {
  ActionRegistry registry;
  EXPECT_TRUE(registry.empty());
  EXPECT_EQ(registry.size(), 0u);
  EXPECT_EQ(registry.Find("missing"), std::nullopt);
  EXPECT_FALSE(registry.Contains("missing"));

  auto counter = std::make_unique<CountingAction>(2);
  auto* counter_ptr = counter.get();
  const ActionId id0 = registry.Register("intake_collect", "Run intake roller",
                                         std::move(counter), "intake", 1.5);

  int instant_calls = 0;
  const ActionId id1 = registry.RegisterInstant(
      "arm_stow", "Command arm to stow", [&] { ++instant_calls; }, "arm", 0.0);

  // 5-argument RegisterFn with 1-fn + subsystem + timeout (no ambiguity with
  // the 3-fn overload).
  const ActionId id2 = registry.RegisterFn(
      "flywheel_spin", "Wait for flywheel speed",
      [](const ActionContext& ctx) {
        return ctx.elapsed_s() >= 0.1 ? ActionStatus::kSucceeded
                                      : ActionStatus::kRunning;
      },
      "flywheel", 2.0);

  // 5-argument RegisterFn with 3 callbacks (start, step, cancel).
  int fn3_starts = 0;
  int fn3_cancels = 0;
  const ActionId id3 = registry.RegisterFn(
      "elevator_hold", "Hold elevator height", [&] { ++fn3_starts; },
      [] { return ActionStatus::kRunning; }, [&] { ++fn3_cancels; });

  // 7-argument RegisterFn with 3 callbacks + subsystem + timeout.
  const ActionId id4 = registry.RegisterFn(
      "climber_latch", "Engage climber latch", [] {},
      [] { return ActionStatus::kSucceeded; }, [] {}, "climber", 1.25);

  // -0.0 timeout normalizes cleanly to +0.0.
  const ActionId id5 = registry.RegisterInstant(
      "zero_norm", "Normalize negative zero", [] {}, "", -0.0);

  EXPECT_EQ(id0, 0u);
  EXPECT_EQ(id1, 1u);
  EXPECT_EQ(id2, 2u);
  EXPECT_EQ(id3, 3u);
  EXPECT_EQ(id4, 4u);
  EXPECT_EQ(id5, 5u);
  EXPECT_EQ(registry.size(), 6u);
  EXPECT_FALSE(registry.empty());

  EXPECT_EQ(registry.Find("intake_collect"), std::optional<ActionId>{id0});
  EXPECT_EQ(registry.Find("arm_stow"), std::optional<ActionId>{id1});
  EXPECT_EQ(registry.Find("flywheel_spin"), std::optional<ActionId>{id2});
  EXPECT_EQ(registry.Find("elevator_hold"), std::optional<ActionId>{id3});
  EXPECT_EQ(registry.Find("climber_latch"), std::optional<ActionId>{id4});
  EXPECT_TRUE(registry.Contains("zero_norm"));

  const ActionMetadata& m0 = registry.Metadata(id0);
  EXPECT_EQ(m0.name, "intake_collect");
  EXPECT_EQ(m0.summary, "Run intake roller");
  EXPECT_EQ(m0.source_kind, kActionSourceCpp);
  EXPECT_EQ(m0.subsystem, "intake");
  EXPECT_DOUBLE_EQ(m0.default_timeout_s, 1.5);

  EXPECT_EQ(registry.Metadata(id4).subsystem, "climber");
  EXPECT_DOUBLE_EQ(registry.Metadata(id4).default_timeout_s, 1.25);
  EXPECT_FALSE(std::signbit(registry.Metadata(id5).default_timeout_s));
  EXPECT_EQ(registry.Descriptors().size(), 6u);
  EXPECT_EQ(registry.Descriptors()[id2].name, "flywheel_spin");

  // Const Action(id) overload resolves to the exact same object.
  const ActionRegistry& const_ref = registry;
  EXPECT_EQ(&const_ref.Action(id0), counter_ptr);

  // Out-of-range Metadata throws std::out_of_range.
  EXPECT_THROW((void)registry.Metadata(registry.size()), std::out_of_range);
  EXPECT_THROW((void)registry.Metadata(kInvalidActionId), std::out_of_range);

  // O(1) dispatch through Action(id).
  const ActionContext ctx = MakeContext(kNowBaseNs, 0, 0);
  registry.Action(id0).Start(ctx);
  EXPECT_EQ(registry.Action(id0).Step(ctx), ActionStatus::kRunning);
  EXPECT_EQ(registry.Action(id0).Step(ctx), ActionStatus::kSucceeded);
  EXPECT_EQ(counter_ptr->total_steps, 2);

  registry.Action(id1).Start(ctx);
  EXPECT_EQ(registry.Action(id1).Step(ctx), ActionStatus::kSucceeded);
  EXPECT_EQ(instant_calls, 1);

  registry.Action(id3).Start(ctx);
  EXPECT_EQ(registry.Action(id3).Step(ctx), ActionStatus::kRunning);
  registry.Action(id3).Cancel(ctx);
  EXPECT_EQ(fn3_starts, 1);
  EXPECT_EQ(fn3_cancels, 1);

  // Move semantics preserve registry contents.
  ActionRegistry moved = std::move(registry);
  EXPECT_EQ(moved.size(), 6u);
  EXPECT_EQ(moved.Find("arm_stow"), std::optional<ActionId>{id1});
}

TEST(ActionRegistryTest, RejectsDuplicateBadNameNullActionAndBadTimeout) {
  ActionRegistry registry;
  registry.RegisterInstant("valid_action", "Valid", [] {});

  // Duplicate name.
  EXPECT_THROW(registry.RegisterInstant("valid_action", "Dup", [] {}),
               std::invalid_argument);
  // Invalid names.
  EXPECT_THROW(registry.RegisterInstant("", "Empty", [] {}),
               std::invalid_argument);
  EXPECT_THROW(registry.RegisterInstant("-bad", "Dash", [] {}),
               std::invalid_argument);
  EXPECT_THROW(registry.RegisterInstant(".bad", "Dot", [] {}),
               std::invalid_argument);
  EXPECT_THROW(registry.RegisterInstant("bad name", "Space", [] {}),
               std::invalid_argument);
  EXPECT_THROW(
      registry.RegisterInstant(std::string(kMaxActionNameBytes + 1, 'x'),
                               "Too long", [] {}),
      std::invalid_argument);
  // Null action.
  EXPECT_THROW(registry.Register("null_act", "Null", nullptr),
               std::invalid_argument);
  // Invalid timeouts (negative, NaN, +/-inf).
  EXPECT_THROW(registry.RegisterInstant(
                   "neg_t", "Neg", [] {}, "", -0.001),
               std::invalid_argument);
  EXPECT_THROW(
      registry.RegisterInstant(
          "nan_t", "NaN", [] {}, "", std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);
  EXPECT_THROW(
      registry.RegisterInstant(
          "inf_t", "Inf", [] {}, "", std::numeric_limits<double>::infinity()),
      std::invalid_argument);
  EXPECT_THROW(registry.RegisterInstant(
                   "ninf_t", "-Inf", [] {}, "",
                   -std::numeric_limits<double>::infinity()),
               std::invalid_argument);

  // Failed registrations never leave partial entries behind.
  EXPECT_EQ(registry.size(), 1u);
  EXPECT_FALSE(registry.Contains("null_act"));
  EXPECT_FALSE(registry.Contains("neg_t"));
}

TEST(ActionRegistryTest, ExportManifestJsonIsDeterministicAndMatchesSchema) {
  ActionRegistry empty_reg;
  const auto empty_parsed =
      nlohmann::json::parse(empty_reg.ExportManifestJson());
  EXPECT_EQ(empty_parsed.at("schema_version"), kActionManifestSchemaVersion);
  EXPECT_TRUE(empty_parsed.at("actions").is_array());
  EXPECT_TRUE(empty_parsed.at("actions").empty());

  // Build two registries with identical actions registered in opposite order.
  ActionRegistry reg_a;
  reg_a.RegisterInstant(
      "zeta_release", "Release \"piece\"\nnow", [] {}, "gripper", 0.5);
  reg_a.RegisterInstant(
      "alpha_prime", "Prime mechanism", [] {}, "flywheel", 2.0);
  reg_a.RegisterInstant("mid_stow", "Stow arm", [] {});

  ActionRegistry reg_b;
  reg_b.RegisterInstant("mid_stow", "Stow arm", [] {});
  reg_b.RegisterInstant(
      "alpha_prime", "Prime mechanism", [] {}, "flywheel", 2.0);
  reg_b.RegisterInstant(
      "zeta_release", "Release \"piece\"\nnow", [] {}, "gripper", 0.5);

  const std::string json_a = reg_a.ExportManifestJson();
  const std::string json_b = reg_b.ExportManifestJson();
  EXPECT_EQ(json_a, json_b);

  const auto parsed = nlohmann::json::parse(json_a);
  EXPECT_EQ(parsed.at("schema_version"), 1);
  ASSERT_EQ(parsed.at("actions").size(), 3u);

  EXPECT_EQ(parsed["actions"][0]["name"], "alpha_prime");
  EXPECT_EQ(parsed["actions"][0]["summary"], "Prime mechanism");
  EXPECT_EQ(parsed["actions"][0]["kind"], "cpp");
  EXPECT_EQ(parsed["actions"][0]["subsystem"], "flywheel");
  EXPECT_EQ(parsed["actions"][0]["requirements"],
            nlohmann::json::array({"flywheel"}));
  EXPECT_DOUBLE_EQ(parsed["actions"][0]["default_timeout_s"], 2.0);

  EXPECT_EQ(parsed["actions"][1]["name"], "mid_stow");
  EXPECT_EQ(parsed["actions"][1]["subsystem"], "");
  EXPECT_EQ(parsed["actions"][1]["requirements"], nlohmann::json::array());
  EXPECT_DOUBLE_EQ(parsed["actions"][1]["default_timeout_s"], 0.0);

  EXPECT_EQ(parsed["actions"][2]["name"], "zeta_release");
  EXPECT_EQ(parsed["actions"][2]["summary"], "Release \"piece\"\nnow");
  EXPECT_EQ(parsed["actions"][2]["kind"], "cpp");
  EXPECT_EQ(parsed["actions"][2]["subsystem"], "gripper");
  EXPECT_EQ(parsed["actions"][2]["requirements"],
            nlohmann::json::array({"gripper"}));
  EXPECT_DOUBLE_EQ(parsed["actions"][2]["default_timeout_s"], 0.5);
}

// REQ-CONTRACT-18
TEST(ActionRegistryTest, RequirementsAutoPopulationDeduplicationAndManifest) {
  ActionRegistry registry;
  const ActionId single_id = registry.RegisterInstant(
      "run_intake", "Spin intake", [] {}, "intake", 1.0);
  const ActionId empty_id =
      registry.RegisterInstant("log_mark", "Mark event", [] {});

  EXPECT_EQ(registry.Metadata(single_id).requirements,
            (std::vector<std::string>{"intake"}));
  EXPECT_TRUE(registry.Metadata(empty_id).requirements.empty());

  registry.SetRequirements(
      single_id, {"intake", "superstructure", "intake", "manipulator"});
  EXPECT_EQ(
      registry.Metadata(single_id).requirements,
      (std::vector<std::string>{"intake", "superstructure", "manipulator"}));
  // Primary `subsystem` field stays backwards-compatible.
  EXPECT_EQ(registry.Metadata(single_id).subsystem, "intake");

  const auto parsed = nlohmann::json::parse(registry.ExportManifestJson());
  ASSERT_EQ(parsed.at("actions").size(), 2u);
  EXPECT_EQ(parsed["actions"][0]["name"], "log_mark");
  EXPECT_EQ(parsed["actions"][0]["requirements"], nlohmann::json::array());
  EXPECT_EQ(parsed["actions"][1]["name"], "run_intake");
  EXPECT_EQ(parsed["actions"][1]["subsystem"], "intake");
  EXPECT_EQ(parsed["actions"][1]["requirements"],
            nlohmann::json::array({"intake", "superstructure", "manipulator"}));

  // Clearing requirements to empty is valid.
  registry.SetRequirements(single_id, {});
  EXPECT_TRUE(registry.Metadata(single_id).requirements.empty());

  // Fail closed on OOB ActionId or empty subsystem requirement.
  EXPECT_THROW(registry.SetRequirements(registry.size(), {"intake"}),
               std::out_of_range);
  EXPECT_THROW(registry.SetRequirements(kInvalidActionId, {"intake"}),
               std::out_of_range);
  EXPECT_THROW(registry.SetRequirements(single_id, {"intake", ""}),
               std::invalid_argument);
}

TEST(ActionRegistryTest, PhaseTagMetadataContextAndManifestSchemaUnchanged) {
  constexpr std::uint8_t kTagInitial = 3;
  constexpr std::uint8_t kTagUpdated = 7;
  constexpr std::uint8_t kTagDynamic = 11;

  ActionRegistry registry;
  const ActionId id = registry.RegisterInstant(
      "score_piece", "Score game piece", [] {}, "launcher", 1.5);

  EXPECT_EQ(registry.Metadata(id).phase_tag, std::nullopt);
  const std::string manifest_before = registry.ExportManifestJson();

  registry.SetPhaseTag(id, kTagInitial);
  EXPECT_EQ(registry.Metadata(id).phase_tag,
            std::optional<std::uint8_t>{kTagInitial});
  EXPECT_EQ(registry.Descriptors()[id].phase_tag,
            std::optional<std::uint8_t>{kTagInitial});

  registry.SetPhaseTag(id, kTagUpdated);
  EXPECT_EQ(registry.Metadata(id).phase_tag,
            std::optional<std::uint8_t>{kTagUpdated});

  // ExportManifestJson() schema v1 stays identical when phase tags are set.
  EXPECT_EQ(registry.ExportManifestJson(), manifest_before);
  const auto parsed = nlohmann::json::parse(registry.ExportManifestJson());
  EXPECT_EQ(parsed.at("schema_version"), kActionManifestSchemaVersion);
  ASSERT_EQ(parsed.at("actions").size(), 1u);
  EXPECT_FALSE(parsed["actions"][0].contains("phase_tag"));

  // Out-of-range ActionId fails closed with std::out_of_range.
  EXPECT_THROW(registry.SetPhaseTag(registry.size(), kTagInitial),
               std::out_of_range);
  EXPECT_THROW(registry.SetPhaseTag(kInvalidActionId, kTagInitial),
               std::out_of_range);

  // ActionContext defaults and SetPhaseTag null/non-null behavior.
  ActionContext default_ctx{};
  EXPECT_FALSE(default_ctx.motion_paused);
  EXPECT_EQ(default_ctx.phase_tag_out, nullptr);
  default_ctx.SetPhaseTag(
      kTagDynamic);  // Safe no-op when phase_tag_out == nullptr.

  std::optional<std::uint8_t> slot;
  const ActionContext tagged_ctx{
      .now = talos::Time::from_nanos(kNowBaseNs),
      .motion_paused = true,
      .phase_tag_out = &slot,
  };
  EXPECT_TRUE(tagged_ctx.motion_paused);
  tagged_ctx.SetPhaseTag(kTagDynamic);
  EXPECT_EQ(slot, std::optional<std::uint8_t>{kTagDynamic});
}

// ---------------------------------------------------------------------------
// DynamicActions integration under talos::testing::Sim
// ---------------------------------------------------------------------------

TEST(ActionRegistryDynamicTest, RegisterAllDynamicRunsUntilAndCancelsUnderSim) {
  Sim sim = Sim::FromToml(kSimToml);
  auto& roller = sim.add<
      TestSubsystemNode<control::VelocityTarget, control::VelocityState>>(
      "roller");
  auto& wrist = sim.add<
      TestSubsystemNode<control::PositionTarget, control::PositionState>>(
      "wrist");

  DynamicPlannerNode::use_register_all = true;
  DynamicPlannerNode::next_specs = {
      MakeRollerSpec("roller_spin", kRollerTargetRps),
      MakeRollerSpec("roller_to_speed", kRollerTargetRps,
                     talos::DynamicUntilSpec{
                         .topic = "",
                         .field = "velocity_rps",
                         .op = talos::DynamicCompareOp::kAtLeast,
                         .value = kRollerReadyThresholdRps,
                     }),
      MakeWristSpec("wrist_ready", kWristTargetRot,
                    talos::DynamicUntilSpec{
                        .topic = "",
                        .field = "at_goal",
                        .op = talos::DynamicCompareOp::kEquals,
                        .value = true,
                    }),
  };
  auto& planner = sim.add<DynamicPlannerNode>("planner");

  ASSERT_EQ(planner.registry.size(), 3u);
  const auto spin_id = planner.registry.Find("roller_spin");
  const auto speed_id = planner.registry.Find("roller_to_speed");
  const auto wrist_id = planner.registry.Find("wrist_ready");
  ASSERT_TRUE(spin_id.has_value());
  ASSERT_TRUE(speed_id.has_value());
  ASSERT_TRUE(wrist_id.has_value());

  EXPECT_EQ(planner.registry.Metadata(*spin_id).source_kind, kActionSourceToml);
  EXPECT_EQ(planner.registry.Metadata(*spin_id).subsystem, "roller");
  EXPECT_DOUBLE_EQ(planner.registry.Metadata(*spin_id).default_timeout_s,
                   kDefaultTimeoutS);
  EXPECT_EQ(planner.registry.Metadata(*wrist_id).subsystem, "wrist");

  // Manifest includes kind == "toml" and subsystem metadata.
  const auto manifest =
      nlohmann::json::parse(planner.registry.ExportManifestJson());
  EXPECT_EQ(manifest["schema_version"], 1);
  ASSERT_EQ(manifest["actions"].size(), 3u);
  EXPECT_EQ(manifest["actions"][0]["name"], "roller_spin");
  EXPECT_EQ(manifest["actions"][0]["kind"], "toml");
  EXPECT_EQ(manifest["actions"][0]["subsystem"], "roller");

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(MakeAutoEnabledDs());

  // 1. Action without `until`: sends target and succeeds on first Step().
  planner.active_id = spin_id;
  planner.op = PlannerOp::kStart;
  sim.step(30ms);
  EXPECT_EQ(planner.last_status, ActionStatus::kSucceeded);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_EQ(roller.source, "auto");
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), kRollerTargetRps);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), kRollerFeedforwardV);

  // Cancelling releases the target lane cleanly.
  planner.op = PlannerOp::kCancel;
  sim.step(30ms);
  EXPECT_FALSE(roller.seen.has_value());

  // 2. Action with `until`: stays kRunning until state satisfies condition.
  roller.state_to_publish = control::VelocityState(
      /*velocity_rps=*/20.0, /*requested_rps=*/kRollerTargetRps,
      /*current_a=*/10.0, /*enabled=*/true, /*connected=*/true);
  planner.active_id = speed_id;
  planner.op = PlannerOp::kStart;
  sim.step(40ms);
  EXPECT_EQ(planner.last_status, ActionStatus::kRunning);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), kRollerTargetRps);

  roller.state_to_publish = control::VelocityState(
      /*velocity_rps=*/48.0, /*requested_rps=*/kRollerTargetRps,
      /*current_a=*/12.0, /*enabled=*/true, /*connected=*/true);
  sim.step(40ms);
  EXPECT_EQ(planner.last_status, ActionStatus::kSucceeded);

  // 3. Wrist action with bool `until` cancelled mid-run releases its lane.
  wrist.state_to_publish = control::PositionState(
      /*position_rot=*/0.1, /*velocity_rps=*/1.0, /*goal_rot=*/kWristTargetRot,
      /*enabled=*/true, /*at_goal=*/false, /*connected=*/true);
  planner.active_id = wrist_id;
  planner.op = PlannerOp::kStart;
  sim.step(30ms);
  EXPECT_EQ(planner.last_status, ActionStatus::kRunning);
  ASSERT_TRUE(wrist.seen.has_value());
  EXPECT_DOUBLE_EQ(wrist.seen->position_rot(), kWristTargetRot);

  planner.op = PlannerOp::kCancel;
  sim.step(30ms);
  EXPECT_FALSE(wrist.seen.has_value());
}

TEST(ActionRegistryDynamicTest, RegisterDynamicValidationAndAtomicRollback) {
  Sim sim = Sim::FromToml(kSimToml);
  (void)sim
      .add<TestSubsystemNode<control::VelocityTarget, control::VelocityState>>(
          "roller");

  const std::vector<talos::DynamicActionSpec> specs = {
      MakeRollerSpec("spin_a", 30.0),
      MakeRollerSpec("spin_b", 60.0),
  };
  DynamicPlannerNode::use_register_all = false;
  DynamicPlannerNode::next_specs = specs;
  auto& planner = sim.add<DynamicPlannerNode>("planner");

  // Single RegisterDynamic succeeded in constructor.
  EXPECT_EQ(planner.registry.size(), 1u);
  EXPECT_TRUE(planner.registry.Contains("spin_a"));
  EXPECT_EQ(planner.registry.Metadata(0).source_kind, kActionSourceToml);

  // RegisterDynamic error checks.
  ActionRegistry reg;
  EXPECT_THROW((void)reg.RegisterDynamic("spin_a", "Null ptr", nullptr, 0),
               std::invalid_argument);
  EXPECT_THROW(
      (void)reg.RegisterDynamic("spin_oob", "OOB", &planner.dynamic, 2),
      std::invalid_argument);
  EXPECT_THROW(
      (void)reg.RegisterDynamic("bad name", "Bad", &planner.dynamic, 0),
      std::invalid_argument);
  EXPECT_THROW((void)reg.RegisterDynamic("spin_neg", "Neg", &planner.dynamic, 0,
                                         "", -1.0),
               std::invalid_argument);
  EXPECT_EQ(reg.size(), 0u);

  // RegisterAllDynamic fail-closed checks (atomic: never leaves partial state).
  reg.RegisterInstant("existing", "Existing C++ action", [] {});
  EXPECT_THROW(reg.RegisterAllDynamic(nullptr, specs), std::invalid_argument);
  EXPECT_THROW(reg.RegisterAllDynamic(&planner.dynamic, specs, -1.0),
               std::invalid_argument);

  // Spec count mismatch.
  const std::vector<talos::DynamicActionSpec> short_specs = {specs[0]};
  EXPECT_THROW(reg.RegisterAllDynamic(&planner.dynamic, short_specs),
               std::invalid_argument);

  // Reordered specs mismatch indices in DynamicActions.
  const std::vector<talos::DynamicActionSpec> swapped_specs = {specs[1],
                                                               specs[0]};
  EXPECT_THROW(reg.RegisterAllDynamic(&planner.dynamic, swapped_specs),
               std::invalid_argument);

  // Duplicate with already-registered C++ action rejects entire batch without
  // registering `spin_a`.
  ActionRegistry clash_reg;
  clash_reg.RegisterInstant("spin_b", "C++ action taking spin_b", [] {});
  EXPECT_THROW(clash_reg.RegisterAllDynamic(&planner.dynamic, specs),
               std::invalid_argument);
  EXPECT_EQ(clash_reg.size(), 1u);
  EXPECT_FALSE(clash_reg.Contains("spin_a"));

  // Mixed C++ + TOML manifest exports both kinds deterministically sorted.
  reg.RegisterAllDynamic(&planner.dynamic, specs, 1.0);
  const auto mixed_manifest = nlohmann::json::parse(reg.ExportManifestJson());
  ASSERT_EQ(mixed_manifest["actions"].size(), 3u);
  EXPECT_EQ(mixed_manifest["actions"][0]["name"], "existing");
  EXPECT_EQ(mixed_manifest["actions"][0]["kind"], "cpp");
  EXPECT_EQ(mixed_manifest["actions"][1]["name"], "spin_a");
  EXPECT_EQ(mixed_manifest["actions"][1]["kind"], "toml");
  EXPECT_EQ(mixed_manifest["actions"][2]["name"], "spin_b");
  EXPECT_EQ(mixed_manifest["actions"][2]["kind"], "toml");
}

TEST(ActionRegistryDynamicTest,
     RegisterAllDynamicEmptySpecsAndInvalidNameAtomic) {
  // Empty DynamicActions + empty specs succeeds with 0 additions, while invalid
  // timeout still fails closed.
  {
    Sim sim = Sim::FromToml(kSimToml);
    DynamicPlannerNode::use_register_all = true;
    DynamicPlannerNode::next_specs = {};
    auto& planner = sim.add<DynamicPlannerNode>("planner");
    EXPECT_TRUE(planner.registry.empty());
    EXPECT_THROW(
        planner.registry.RegisterAllDynamic(&planner.dynamic, {}, -0.5),
        std::invalid_argument);
  }

  // DynamicActions accepts any non-empty name, whereas ActionRegistry requires
  // IsValidActionName; invalid second entry rolls back entire batch.
  {
    Sim sim = Sim::FromToml(kSimToml);
    (void)sim.add<
        TestSubsystemNode<control::VelocityTarget, control::VelocityState>>(
        "roller");
    const std::vector<talos::DynamicActionSpec> bad_name_specs = {
        MakeRollerSpec("good_first", 20.0),
        MakeRollerSpec("invalid name", 40.0),
    };
    DynamicPlannerNode::use_register_all = false;
    DynamicPlannerNode::next_specs = bad_name_specs;
    auto& planner = sim.add<DynamicPlannerNode>("planner");

    ActionRegistry reg;
    EXPECT_THROW(reg.RegisterAllDynamic(&planner.dynamic, bad_name_specs),
                 std::invalid_argument);
    EXPECT_TRUE(reg.empty());
  }
}

// ---------------------------------------------------------------------------
// Zero heap allocations during per-tick execution and dispatch
// ---------------------------------------------------------------------------

// REQ-RT-06: ActionRegistry lookup/dispatch and AutoAction/LambdaAction
// Start/Step/Cancel allocate nothing on the calling thread after registration.
TEST(ActionAllocationTest, PerTickCppDispatchAllocatesNothing) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  ActionRegistry registry;
  const ActionId subclass_id = registry.Register(
      "sub_act", "Stateful action", std::make_unique<CountingAction>(3), "arm");

  int instant_count = 0;
  const ActionId instant_id = registry.RegisterInstant(
      "instant_act", "Instant action", [&] { ++instant_count; }, "intake");

  // Large capture forces std::function heap allocation at construction, proving
  // subsequent Start/Step/Cancel calls still allocate nothing.
  std::array<std::uint8_t, kLargeCaptureBytes> large_capture{};
  large_capture[0] = 1;
  int large_steps = 0;
  const ActionId lambda_id = registry.RegisterFn(
      "large_lambda", "Large capture lambda",
      [large_capture, &large_steps](const ActionContext&) {
        large_steps += large_capture[0];
      },
      [large_capture, &large_steps](const ActionContext&) {
        large_steps += large_capture[0];
        return ActionStatus::kRunning;
      },
      [large_capture, &large_steps](const ActionContext&) {
        large_steps += large_capture[0];
      },
      "shooter");

  std::optional<std::uint8_t> phase_slot;
  ActionContext ctx = MakeContext(kNowBaseNs, kStepDtNs, kTickPeriodNs,
                                  /*alliance_red=*/false);
  ctx.phase_tag_out = &phase_slot;

  AllocationProbe probe;
  probe.start();
  for (int i = 0; i < 10; ++i) {
    ctx.SetPhaseTag(static_cast<std::uint8_t>(i));
    const auto f0 = registry.Find("sub_act");
    const auto f1 = registry.Find("instant_act");
    const auto f2 = registry.Find("large_lambda");
    const bool has_missing = registry.Contains("no_such_action");
    const auto descs = registry.Descriptors();
    if (!f0 || !f1 || !f2 || has_missing || descs.size() != 3u) {
      break;
    }

    AutoAction& a0 = registry.Action(subclass_id);
    a0.Start(ctx);
    (void)a0.Step(ctx);
    (void)a0.Step(ctx);
    (void)a0.Step(ctx);
    a0.Cancel(ctx);

    AutoAction& a1 = registry.Action(instant_id);
    a1.Start(ctx);
    (void)a1.Step(ctx);
    a1.Cancel(ctx);

    AutoAction& a2 = registry.Action(lambda_id);
    a2.Start(ctx);
    (void)a2.Step(ctx);
    a2.Cancel(ctx);
  }
  const std::uint64_t allocs = probe.stop();
  EXPECT_EQ(allocs, 0u) << probe.sites();
  EXPECT_EQ(instant_count, 10);
  EXPECT_EQ(large_steps, 30);
}

// REQ-RT-06: DynamicActions bridged through ActionRegistry allocate nothing
// across Start, Step (running & succeeded), and Cancel in steady-state Sim.
TEST(ActionAllocationTest, PerTickDynamicActionDispatchAllocatesNothing) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }

  Sim sim = Sim::FromToml(kSimToml);
  auto& roller = sim.add<
      TestSubsystemNode<control::VelocityTarget, control::VelocityState>>(
      "roller");
  DynamicPlannerNode::use_register_all = true;
  DynamicPlannerNode::next_specs = {
      MakeRollerSpec("roller_to_speed", kRollerTargetRps,
                     talos::DynamicUntilSpec{
                         .topic = "",
                         .field = "velocity_rps",
                         .op = talos::DynamicCompareOp::kAtLeast,
                         .value = kRollerReadyThresholdRps,
                     }),
  };
  auto& planner = sim.add<DynamicPlannerNode>("planner");

  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(MakeAutoEnabledDs());

  // Warm up simulation channels and target lanes before probing.
  roller.state_to_publish = control::VelocityState(
      /*velocity_rps=*/10.0, /*requested_rps=*/kRollerTargetRps,
      /*current_a=*/5.0, /*enabled=*/true, /*connected=*/true);
  planner.active_id = planner.registry.Find("roller_to_speed");
  ASSERT_TRUE(planner.active_id.has_value());
  planner.op = PlannerOp::kStart;
  sim.step(30ms);
  ASSERT_EQ(planner.last_status, ActionStatus::kRunning);

  AllocationProbe probe;
  probe.start();
  // Steady-state Start -> Step(kRunning) -> Step(kSucceeded) -> Cancel.
  planner.op = PlannerOp::kStart;
  sim.step(30ms);
  roller.state_to_publish = control::VelocityState(
      /*velocity_rps=*/50.0, /*requested_rps=*/kRollerTargetRps,
      /*current_a=*/10.0, /*enabled=*/true, /*connected=*/true);
  sim.step(30ms);
  planner.op = PlannerOp::kCancel;
  sim.step(30ms);
  const std::uint64_t allocs = probe.stop();

  EXPECT_EQ(allocs, 0u) << probe.sites();
  EXPECT_EQ(planner.last_status, ActionStatus::kSucceeded);
  EXPECT_FALSE(roller.seen.has_value());
}

}  // namespace
}  // namespace frc::autonomous
